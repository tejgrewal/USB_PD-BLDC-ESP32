#include "motor.h"
#include "config.h"
#include "power.h"
#include <SPI.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include "drivers/drv8316/drv8316.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// The FOC loop runs in its own task so USB / serial / HID work can never slow it down
// (measured only ~200 loops/s when it shared the Arduino loop -> oscillation).
// One recursive mutex protects the motor, driver and SPI between that task and commands.
static SemaphoreHandle_t lockM = nullptr;
struct Guard {
  Guard()  { if (lockM) xSemaphoreTakeRecursive(lockM, portMAX_DELAY); }
  ~Guard() { if (lockM) xSemaphoreGiveRecursive(lockM); }
};
static volatile uint32_t focCount = 0, focHz = 0;

static int ns(int p) { return p >= 0 ? p : NOT_SET; }

// Phase resistance is NOT passed: with it, SimpleFOC treats torque targets as AMPS
// (Uq = I x R, saw `t 2` -> 15 V -> clamped 6 V). Without it, `t`/`k` units are VOLTS.
static BLDCMotor motor(MOTOR_POLE_PAIRS);
// nSLEEP is NOT passed as the library "enable" pin: toggling nSLEEP puts the DRV8316 to
// sleep, which resets its registers (back to 6x PWM). We keep nSLEEP high and switch the
// power stage with DRVOFF instead (registers are kept).
static DRV8316Driver3PWM driver(PIN_INHA, PIN_INHB, PIN_INHC, PIN_DRV_CS,
                                false, NOT_SET, ns(PIN_DRV_NFAULT));

// Raw DRV8316 SPI (mode 1): B15 read, B14..B9 addr, B8 even parity, B7..B0 data
static uint8_t drvRaw(bool rd, uint8_t a, uint8_t d) {
  uint16_t w = (rd ? 0x8000 : 0) | ((a & 0x3F) << 9) | d;
  if (__builtin_parity(w)) w |= 0x0100;
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_DRV_CS, LOW);
  uint16_t r = SPI.transfer16(w);
  digitalWrite(PIN_DRV_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(2);
  return r & 0xFF;
}

// Clear latched faults (incl. power-on-reset flag that holds nFAULT low).
// Same sequence as pwmtest (which works): fixed CTRL2 value, no read-modify-write.
// CTRL2 0x65 = reserved bits (0x40) | SDO push-pull (0x20) | 3x PWM (0x04) | CLR_FLT (0x01)
static void drvClearFaults() {
  drvRaw(false, 0x03, 0x03);                      // unlock
  drvRaw(false, 0x04, 0x65);
  delay(1);
  drvRaw(false, 0x04, 0x65);                      // twice, in case the first was ignored
  drvRaw(false, 0x03, 0x06);                      // lock
  delay(1);
}

static bool nFaultLow() { return PIN_DRV_NFAULT >= 0 && digitalRead(PIN_DRV_NFAULT) == LOW; }

// NOTE: while DRVOFF is HIGH the DRV8316 reports FAULT / holds nFAULT low (pwmtest showed
// IC_STATUS 0x09 -> 0x08 only after DRVOFF went low). So nFAULT is only meaningful with the
// outputs ON, and faults are cleared right after switching them on.
static bool outOn = false;
static uint32_t outOnMs = 0;
static void outputs(bool on) {           // DRVOFF: HIGH = all outputs Hi-Z
  if (PIN_DRV_DRVOFF >= 0) digitalWrite(PIN_DRV_DRVOFF, on ? LOW : HIGH);
  if (on && !outOn) { delay(1); drvClearFaults(); outOnMs = millis(); }
  outOn = on;
}
static bool realFault() { return outOn && millis() - outOnMs > 5 && nFaultLow(); }
static MagneticSensorSPI sensor(MA730_SPI, PIN_ENC_CS);

static bool spiUp = false, sensorUp = false, driverUp = false, focUp = false;
static MotorCmd cmd;
bool Motor::debug = false;
static float vLimit = MOTOR_VOLT_LIMIT;     // V phase amplitude cap (runtime, from settings)
static float rangeRad = 1e9f, wallKp = 0;   // virtual end stops (motor rad from centre)
static float lastU = 0;

static void spiBegin() {
  if (!spiUp) { SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI); spiUp = true; }
}

bool Motor::pinsOk(Stream &s) {
  struct { const char *n; int p; } req[] = {
    {"PIN_DRV_CS", PIN_DRV_CS}, {"PIN_ENC_CS", PIN_ENC_CS},
    {"PIN_INHA", PIN_INHA}, {"PIN_INHB", PIN_INHB}, {"PIN_INHC", PIN_INHC},
    {"PIN_VM_SENSE", PIN_VM_SENSE}};
  bool ok = true;
  for (auto &r : req) if (r.p < 0) { s.printf("  pin not set: %s\n", r.n); ok = false; }
  return ok;
}

bool Motor::initSensor(Stream &s) {
  if (PIN_ENC_CS < 0) { s.println("  PIN_ENC_CS not set"); return false; }
  spiBegin();
  sensor.init(&SPI);
  sensorUp = true;
  return true;
}

// Multi-turn shaft angle straight from the encoder, same sign/zero as the FOC shaft angle.
// Used for the joystick axis while the motor is not running (no supply / not started).
float Motor::sensorAngle(int dir) {
  if (focUp) return motor.shaft_angle;
  if (!sensorUp) return 0;
  Guard g;
  sensor.update();
  return (dir < 0 ? -1.0f : 1.0f) * sensor.getAngle();
}

float Motor::encoderRawDeg() {
  if (!sensorUp) return NAN;
  sensor.update();
  return sensor.getMechanicalAngle() * RAD_TO_DEG;
}

bool Motor::initDriver(Stream &s) {
  Guard g;
  if (!pinsOk(s)) return false;
  if (PIN_DRV_DRVOFF >= 0) { pinMode(PIN_DRV_DRVOFF, OUTPUT); outputs(false); }
  if (PIN_DRV_NSLEEP >= 0) { pinMode(PIN_DRV_NSLEEP, OUTPUT); digitalWrite(PIN_DRV_NSLEEP, HIGH); }
  if (PIN_DRV_NFAULT >= 0) pinMode(PIN_DRV_NFAULT, INPUT_PULLUP);   // make sure it is a readable input
  delay(5);                                // wake-up time
  spiBegin();
  driver.voltage_power_supply = Power::vm();
  // Driver limit = full bus. SimpleFOC centres the sine at driver.voltage_limit/2, so a
  // driver limit of 6 V only allowed ~3 V of real phase amplitude (that is why 6/8/10 V
  // settings gave just 3/5/7 W). The motor limit (motor.voltage_limit) is the real cap.
  driver.voltage_limit = driver.voltage_power_supply;
  driver.pwm_frequency = DRIVER_PWM_HZ;
  driver.init(&SPI);
  delay(5);
  driver.clearFault();
  motor.linkDriver(&driver);   // so stop()/disable() is always safe
  // CSA gain bits 0b10 = 0.6 V/A in the DRV8316 datasheet (library enum names differ)
  driver.setCurrentSenseGain((DRV8316_CSAGain)0b10);
  driver.setOCPMode(Latched_Fault);
  // Board ties INLA/B/C to 3V3, so the DRV8316 MUST be in 3x PWM mode. In 6x mode
  // (reset default) INL=1 holds every low-side on -> motor brakes ("feels heavy").
  for (int i = 0; i < 3 && driver.getPWMMode() != PWM3_Mode; i++) {
    driver.setPWMMode(PWM3_Mode);
    delay(2);
  }
  // MA730 pulls MISO low when deselected -> DRV8316 SDO must stay push-pull (CTRL2 bit5,
  // reset default). The library only read-modify-writes CTRL2, so it is kept.
  drvClearFaults();
  Serial.printf("  (outputs off, FAULT here is normal) IC_STATUS=0x%02X CTRL2=0x%02X nFAULT=%d\n", drvRaw(true, 0, 0),
                drvRaw(true, 4, 0), PIN_DRV_NFAULT >= 0 ? digitalRead(PIN_DRV_NFAULT) : -1);
  driverUp = true;
  s.printf("  PWM driver initialised: %s\n", driver.initialized ? "yes" : "NO (PWM pins not set up)");
  printDrvStatus(s);
  return driver.initialized;
}

bool Motor::initFoc(Stream &s, int savedDir, float savedZero) {
  Guard g;
  if (!driverUp && !initDriver(s)) return false;
  if (!sensorUp && !initSensor(s)) return false;
  if (driver.getPWMMode() != PWM3_Mode) { s.println("  DRV8316 not in 3x PWM mode - type di"); return false; }
  if (Power::vm() < VM_MIN_RUN_V) { s.printf("  VM %.1f V too low (< %.1f)\n", Power::vm(), VM_MIN_RUN_V); return false; }
  driver.voltage_power_supply = Power::vm();
  driver.voltage_limit = driver.voltage_power_supply;
  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = vLimit;
  motor.voltage_sensor_align = 4.0f;   // ~0.26 A in a 15 ohm gimbal motor
  motor.useMonitoring(s);
  motor.init();
  outputs(true);                         // alignment needs the power stage on
  if (savedDir == 1 || savedDir == -1) {           // stored calibration: no motion at boot
    motor.sensor_direction = savedDir == 1 ? Direction::CW : Direction::CCW;
    motor.zero_electric_angle = savedZero;
  } else {                                        // full alignment (motor moves)
    motor.sensor_direction = Direction::UNKNOWN;
    motor.zero_electric_angle = NOT_SET;
  }
  int r = motor.initFOC();
  focUp = (r == 1);
  s.printf("  initFOC %s  (dir=%d, zero=%.3f rad)\n", focUp ? "OK" : "FAILED",
           (int)motor.sensor_direction, motor.zero_electric_angle);
  motor.disable(); outputs(false);       // idle until a mode is commanded
  return focUp;
}

static float fcSaved = 0;
// Auto-settle: a slow integrator that only works close to centre. When the hand lets go,
// the spring brings the shaft near centre, then this pushes out the last few degrees left
// by cogging/friction. Outside the window it is reset, so the spring feel is unchanged.
static float settleKi = 30.0f;          // V per (rad*s)
static float settleWin = 0.10f;         // rad (~6 deg) - only active inside this
static float settleMax = 1.5f;          // V, cap on the extra push
static const float SETTLE_DONE = 0.003f; // rad (~0.17 deg) - stop integrating = settled
static float settleI = 0;
void Motor::setFc(float v) { fcSaved = v; cmd.fc = v; }
void Motor::setSettle(float ki, float winDeg, float maxV) {
  settleKi = ki; settleWin = winDeg * DEG_TO_RAD; settleMax = maxV; settleI = 0;
}
// Soft start: when the spring is switched on, its target walks from where the shaft is
// to the real centre at RAMP_RATE, and the force cap fades in over RAMP_FORCE_S.
// So power-up / spring-on glides to centre instead of snapping.
static const float RAMP_RATE = 0.8f;      // rad/s of motor (~45 deg/s)
static const float RAMP_FORCE_S = 0.8f;   // s to reach the full force cap
static float rampCentre = 0;
static bool  rampActive = false;
static uint32_t rampStartMs = 0;

void Motor::setCenter(float rad) { Guard g; cmd.center = rad; }

void Motor::set(const MotorCmd &c) {
  Guard g;
  bool startSpring = c.mode == CtrlMode::Spring && cmd.mode != CtrlMode::Spring;
  cmd = c; cmd.fc = fcSaved; settleI = 0;
  if (startSpring && focUp) {
    rampCentre = motor.shaft_angle;
    rampActive = true;
    rampStartMs = millis();
  }
}

void Motor::stop() {
  Guard g;
  cmd = MotorCmd();
  if (focUp || driverUp) { motor.target = 0; motor.disable(); }
  outputs(false);
}

bool  Motor::ready()    { return focUp; }
int   Motor::direction() { return (int)motor.sensor_direction; }
float Motor::zeroAngle() { return motor.zero_electric_angle; }
float Motor::uq()        { return lastU; }
float Motor::settleV()   { return settleI; }
float Motor::voltLimit() { return vLimit; }
void  Motor::setVoltLimit(float v) {
  Guard g;
  float maxV = Power::vm() * 0.5f;                // sine modulation: at most VM/2
  if (maxV < 1) maxV = 10;
  vLimit = _constrain(v, 0.5f, maxV);
  motor.voltage_limit = vLimit;
}
void  Motor::setEndStops(float rangeMotorRad, float wallVperRad) {
  rangeRad = rangeMotorRad > 0 ? rangeMotorRad : 1e9f; wallKp = wallVperRad;
}
float Motor::angle()    { return focUp ? motor.shaft_angle : 0; }
float Motor::velocity() { return focUp ? motor.shaft_velocity : 0; }

uint8_t Motor::flags() {
  uint8_t f = 0;
  if (focUp) f |= 1;
  if (focUp && motor.enabled) f |= 2;
  if (realFault()) f |= 4;
  if (Power::vm() < VM_MIN_RUN_V) f |= 8;
  return f;
}

static void loopBody();
void Motor::loop() { Guard g; loopBody(); }

static void loopBody() {
  // Safety: any fault or low bus -> off
  if (cmd.mode != CtrlMode::Off && realFault()) {   // try clearing once before giving up
    drvClearFaults();
    if (nFaultLow())
      Serial.printf("  DRV8316 fault persists: IC_STATUS=0x%02X STAT1=0x%02X STAT2=0x%02X\n",
                    drvRaw(true, 0, 0), drvRaw(true, 1, 0), drvRaw(true, 2, 0));
  }
  uint8_t f = Motor::flags();
  if ((f & 0x0C) && cmd.mode != CtrlMode::Off) {
    Serial.printf("  SAFETY STOP: %s%s\n", (f & 4) ? "DRV8316 nFAULT low (type d) " : "",
                  (f & 8) ? "VM below VM_MIN_RUN_V" : "");
    Motor::stop();
    return;
  }

  if (cmd.mode == CtrlMode::OpenLoop) {
    if (!driverUp) return;
    static bool olInit = false;
    if (!olInit) {
      motor.linkDriver(&driver);
      motor.controller = MotionControlType::velocity_openloop;
      motor.voltage_limit = 3.0f;           // gentle - open loop heats the motor
      motor.init();                          // returns void in SimpleFOC 2.3.3
      Serial.printf("  open-loop init done, PWM driver %s\n",
                    driver.initialized ? "ready" : "NOT ready");
      olInit = true;
    }
    if (!motor.enabled) { motor.enable(); outputs(true); }
    motor.move(cmd.olVel);
    return;
  }
  if (!focUp) return;

  motor.loopFOC();
  float u = 0;
  switch (cmd.mode) {
    case CtrlMode::Torque: u = cmd.uq; break;
    case CtrlMode::Spring: {
      static uint32_t tRamp = 0;
      uint32_t nowR = micros();
      float dtR = tRamp ? (nowR - tRamp) * 1e-6f : 0; tRamp = nowR;
      if (dtR > 0.01f) dtR = 0.01f;
      if (rampActive) {
        float d = cmd.center - rampCentre, step = RAMP_RATE * dtR;
        if (fabsf(d) <= step) { rampCentre = cmd.center; rampActive = false; }
        else rampCentre += d > 0 ? step : -step;
      } else rampCentre = cmd.center;
      float err = rampCentre - motor.shaft_angle;
      u = cmd.uq + cmd.kp * err - cmd.kd * motor.shaft_velocity;
      // cogging/stiction: extra push toward centre outside a 1 deg window, ONLY while
      // (almost) stopped. Applied while moving it acts like an on/off relay and pumps
      // energy into the swing -> sustained oscillation around centre (seen in the GUI).
      if (fabsf(err) > 0.017f && fabsf(motor.shaft_velocity) < 0.5f)
        u += (err > 0 ? cmd.fc : -cmd.fc);
      // auto-settle near centre
      static uint32_t tPrev = 0;
      uint32_t now = micros();
      float dt = tPrev ? (now - tPrev) * 1e-6f : 0; tPrev = now;
      if (dt > 0.01f) dt = 0.01f;
      if (fabsf(err) > settleWin) settleI = 0;                      // being held/moved: off
      else if (fabsf(err) > SETTLE_DONE) settleI += settleKi * err * dt;
      settleI = _constrain(settleI, -settleMax, settleMax);
      u += settleI;
      // virtual end stops: much stiffer past the end of travel
      float over = fabsf(err) - rangeRad;
      if (over > 0) u += (err > 0 ? wallKp * over : -wallKp * over);
      break;
    }
    default: break;
  }
  if (cmd.mode == CtrlMode::Off) {
    if (motor.enabled) { motor.disable(); outputs(false); }
    motor.shaft_angle = motor.shaftAngle();       // keep angle live for the axis while off
    motor.shaft_velocity = motor.shaftVelocity();
    lastU = 0;
    return;
  }
  if (!motor.enabled) { motor.enable(); outputs(true); }
  float cap = vLimit;
  if (cmd.mode == CtrlMode::Spring) {                     // fade the force in after spring-on
    float t = (millis() - rampStartMs) * 1e-3f / RAMP_FORCE_S;
    if (t < 1) cap = vLimit * (t > 0.1f ? t : 0.1f);
  }
  float uc = _constrain(u, -cap, cap);
  lastU = uc;
  motor.move(uc);

  // ---- debug: 3 lines/s while a mode is active (turn off with `dbg`) ----
  static uint32_t tDbg = 0;
  if (Motor::debug && millis() - tDbg > 333) {
    tDbg = millis();
    Serial.printf("DBG mode=%d en=%d DRVOFF=%d nFAULT=%d | cmd %.2fV  Uq %.2fV Ud %.2fV | "
                  "ang %.3f rad  vel %.2f | settle %.2fV | duty %.2f %.2f %.2f | Vbus %.1f\n",
                  (int)cmd.mode, motor.enabled,
                  PIN_DRV_DRVOFF >= 0 ? digitalRead(PIN_DRV_DRVOFF) : -1,
                  PIN_DRV_NFAULT >= 0 ? digitalRead(PIN_DRV_NFAULT) : -1,
                  uc, motor.voltage.q, motor.voltage.d, motor.shaft_angle, motor.shaft_velocity,
                  settleI, driver.dc_a, driver.dc_b, driver.dc_c, driver.voltage_power_supply);
  }
}

void Motor::printDrvStatus(Stream &s) {
  Guard g;
  if (!driverUp) { s.println("  DRV8316 not initialised (type di)"); return; }
  DRV8316Status st = driver.getStatus();
  s.printf("  DRV8316 fault=%d OC=%d OT=%d OV=%d SPIerr=%d buckErr=%d POR=%d\n",
           st.isFault(), st.isOverCurrent(), st.isOverTemperature(), st.isOverVoltage(),
           st.isSPIError(), st.isBuckError(), st.isPowerOnReset());
  s.printf("  CP_UV=%d OTwarn=%d  PWM mode=%d  CSA gain bits=%d\n",
           st.isChargePumpUnderVoltage(), st.isOverTemperatureWarning(),
           (int)driver.getPWMMode(), (int)driver.getCurrentSenseGain());
}

static void focTask(void *) {
  uint32_t t = millis();
  for (;;) {
    Motor::loop();
    focCount++;
    if (millis() - t >= 1000) { t = millis(); focHz = focCount; focCount = 0; }
  }
}

void Motor::startTask() {
  if (lockM) return;
  lockM = xSemaphoreCreateRecursiveMutex();
  // same core and priority as the Arduino loop; loop() sleeps 1 ms per pass so this task
  // gets nearly all of core 1
  xTaskCreatePinnedToCore(focTask, "foc", 6144, nullptr, 1, nullptr, 1);
}

uint32_t Motor::loopHz() { return focHz; }
