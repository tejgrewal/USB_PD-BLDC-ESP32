// Gimbal FOC board - basic example
//
// USB-C PD power-up, 14-bit magnetic encoder, field-oriented control (SimpleFOC) and a few
// motion modes you can drive from the serial console or the browser tool (web/index.html):
//
//   off       motor free
//   hold      position control: holds "target" degrees
//   spring    springs back to the zero point
//   velocity  turns continuously at "vel" degrees per second
//   detent    haptic knob: clicks into "detents" positions per turn
//
// First run: type `align` (THE MOTOR MOVES), then `save`. After that the board starts
// without the alignment move. Type `help` for all commands.
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "config.h"
#include "power.h"
#include "motor.h"

// ---------------------------------------------------------------- settings (saved in flash)
struct Params {
  float kp      = 20.0f;   // V per rad   - stiffness
  float kd      = 0.20f;   // V per rad/s - damping
  float vlim    = MOTOR_VOLT_LIMIT;   // V   - force limit (max VM/2)
  float target  = 0.0f;    // deg         - hold position
  float vel     = 90.0f;   // deg/s       - velocity mode speed
  float detents = 12;      // per turn    - detent mode
  int   dir     = 0;       // calibration (from `align`), 0 = not aligned
  float zero    = 0;       //   "
  float ref     = 0;       // rad, user zero point (from `zero`), 0..2pi
};
static Params P;
static Preferences prefs;
static const uint32_t MAGIC = 0xF0C00001;

static void load() {
  prefs.begin("foc", true);
  if (prefs.getUInt("magic", 0) == MAGIC && prefs.getBytesLength("p") == sizeof(Params))
    prefs.getBytes("p", &P, sizeof(Params));
  prefs.end();
}
static bool save() {
  prefs.begin("foc", false);
  bool ok = prefs.putBytes("p", &P, sizeof(Params)) == sizeof(Params);
  prefs.putUInt("magic", MAGIC);
  prefs.end();
  return ok;
}

struct Key { const char *name; float *f; };
static Key keys[] = {
  {"kp", &P.kp}, {"kd", &P.kd}, {"vlim", &P.vlim}, {"target", &P.target},
  {"vel", &P.vel}, {"detents", &P.detents},
};

// ---------------------------------------------------------------- motion modes
enum Mode { M_OFF, M_HOLD, M_SPRING, M_VELOCITY, M_DETENT };
static const char *MODE_NAMES[] = {"off", "hold", "spring", "velocity", "detent"};
static Mode mode = M_OFF;
static float refAbs = 0;        // user zero point in the motor's multi-turn angle (rad)
static float velCentre = 0;     // moving set-point in velocity mode

static float unwrapNear(float a, float near) {
  while (a - near > PI) a -= TWO_PI;
  while (a - near < -PI) a += TWO_PI;
  return a;
}

static void applyParams() {
  Motor::setVoltLimit(P.vlim);
  if (mode != M_OFF && Motor::ready()) {
    MotorCmd m; m.mode = CtrlMode::Spring; m.kp = P.kp; m.kd = P.kd; m.center = Motor::angle();
    Motor::set(m);
  }
}

static bool setMode(Mode m) {
  if (m != M_OFF && !Motor::ready()) { Serial.println("ERR,not aligned - type align"); return false; }
  mode = m;
  if (m == M_OFF) { Motor::stop(); return true; }
  velCentre = Motor::angle();
  MotorCmd c;                               // every mode is a spring with a moving centre
  c.mode = CtrlMode::Spring; c.kp = P.kp; c.kd = P.kd; c.center = Motor::angle();
  Motor::set(c);
  return true;
}

static void modeLoop() {                     // ~500 Hz: move the spring centre per mode
  static uint32_t tPrev = micros();
  uint32_t now = micros();
  float dt = (now - tPrev) * 1e-6f;
  if (dt < 0.002f) return;
  tPrev = now;
  if (mode == M_OFF || !Motor::ready()) return;
  float c = refAbs;
  switch (mode) {
    case M_HOLD:     c = refAbs + P.target * DEG_TO_RAD; break;
    case M_SPRING:   c = refAbs; break;
    case M_VELOCITY: velCentre += P.vel * DEG_TO_RAD * dt;
                     // don't run away from a blocked motor: stay within 1/4 turn of the shaft
                     velCentre = constrain(velCentre, Motor::angle() - 1.57f, Motor::angle() + 1.57f);
                     c = velCentre; break;
    case M_DETENT: {
      float step = TWO_PI / max(1.0f, P.detents);
      float rel = Motor::angle() - refAbs;
      c = refAbs + roundf(rel / step) * step;
      break;
    }
    default: break;
  }
  Motor::setCenter(c);
}

// ---------------------------------------------------------------- start-up
static void startMotor(bool alignNow) {
  if (!Motor::initFoc(Serial, alignNow ? 0 : P.dir, alignNow ? 0 : P.zero)) return;
  for (int i = 0; i < 5; i++) { Motor::loop(); delay(2); }
  if (alignNow) { P.dir = Motor::direction(); P.zero = Motor::zeroAngle(); P.ref = 0; }
  refAbs = unwrapNear(P.ref, Motor::angle());
  Motor::setSettle(0, 6, 1.5);              // auto-settle (slow pull to centre) off in this example
  applyParams();
}

// ---------------------------------------------------------------- serial commands
static uint16_t streamHz = 0;

static void printParams() {
  for (auto &k : keys) Serial.printf("P,%s,%.4f\n", k.name, *k.f);
  Serial.printf("P,mode,%d\nP,end\n", (int)mode);
  Serial.printf("S,%d,%s,%.2f,%.2f,%lu\n", Motor::ready(), MODE_NAMES[mode], Power::vm(),
                Motor::voltLimit(), (unsigned long)Motor::loopHz());
}

static void i2cScan() {
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("  0x%02X%s\n", a, a == 0x52 ? "  AP33772S" : ""); n++; }
  }
  Serial.printf("  %d device(s)\n", n);
}

static const char HELP[] = R"(
Commands:
  align              calibrate motor + encoder (MOTOR MOVES), then save
  mode <m>           off | hold | spring | velocity | detent
  target <deg>       hold position (mode hold)
  zero               current position becomes 0 deg (saved)
  set <key> <value>  kp kd vlim target vel detents     e.g. set kp 25
  get                print settings (P,key,value) and status (S,...)
  save / load / defaults
  stream <hz>        telemetry T,ms,angleDeg,velDegS,uq,vm,flags,mode  (0 = off)
  pd                 USB-C PD status and offered voltages
  scan               I2C scan
  drv                DRV8316 status registers
)";

static void handle(String line) {
  line.trim();
  if (!line.length()) return;
  if (line == "help" || line == "?") { Serial.print(HELP); return; }
  if (line == "info") { Serial.printf("I,gimbal-foc-board,%s %s\n", __DATE__, __TIME__); return; }
  if (line == "get") { printParams(); return; }
  if (line == "save") { Serial.println(save() ? "OK,save" : "ERR,save"); return; }
  if (line == "load") { load(); applyParams(); Serial.println("OK,load"); printParams(); return; }
  if (line == "defaults") {
    Params keep = P; P = Params(); P.dir = keep.dir; P.zero = keep.zero; P.ref = keep.ref;
    applyParams(); Serial.println("OK,defaults"); printParams(); return;
  }
  if (line == "align") {
    setMode(M_OFF);
    Serial.println("Aligning - the motor will move...");
    startMotor(true);
    Serial.println(Motor::ready() ? "OK,align (type save to keep it)" : "ERR,align failed (supply? wiring?)");
    return;
  }
  if (line == "zero") {
    if (!Motor::ready()) { Serial.println("ERR,not aligned"); return; }
    refAbs = Motor::angle();
    P.ref = fmodf(refAbs, TWO_PI); if (P.ref < 0) P.ref += TWO_PI;
    save(); Serial.println("OK,zero"); return;
  }
  if (line.startsWith("mode ")) {
    String m = line.substring(5);
    for (int i = 0; i < 5; i++)
      if (m == MODE_NAMES[i]) { if (setMode((Mode)i)) Serial.printf("OK,mode,%s\n", MODE_NAMES[i]); return; }
    Serial.println("ERR,mode: off|hold|spring|velocity|detent"); return;
  }
  if (line.startsWith("target ")) { P.target = line.substring(7).toFloat(); Serial.printf("OK,target,%.2f\n", P.target); return; }
  if (line.startsWith("set ")) {
    String r = line.substring(4); int sp = r.indexOf(' ');
    if (sp > 0) {
      String k = r.substring(0, sp); float v = r.substring(sp + 1).toFloat();
      for (auto &key : keys) if (k == key.name) {
        *key.f = v; applyParams(); Serial.printf("OK,set,%s,%.4f\n", key.name, v); return;
      }
    }
    Serial.println("ERR,set <kp|kd|vlim|target|vel|detents> <value>"); return;
  }
  if (line.startsWith("stream")) {
    streamHz = constrain(line.substring(6).toInt(), 0, 200);
    Serial.printf("OK,stream,%d\n", streamHz); return;
  }
  if (line == "pd") {
    Power::printStatus(Serial);
    if (Power::pd.readPdos() > 0) Power::pd.printPdos(Serial);
    return;
  }
  if (line == "scan") { i2cScan(); return; }
  if (line == "drv") { Motor::printDrvStatus(Serial); return; }
  Serial.println("ERR,unknown command - type help");
}

static void streamLoop() {
  if (!streamHz) return;
  static uint32_t t = 0;
  if (millis() - t < 1000u / streamHz) return;
  t = millis();
  char b[128];
  int n = snprintf(b, sizeof(b), "T,%lu,%.2f,%.1f,%.2f,%.2f,%u,%d\n", (unsigned long)millis(),
                   (Motor::angle() - refAbs) * RAD_TO_DEG, Motor::velocity() * RAD_TO_DEG,
                   Motor::uq(), Power::vm(), Motor::flags(), (int)mode);
  if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)b, n);  // never block
}

// ---------------------------------------------------------------- Arduino
void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);              // XIAO user LED is active low
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  load();

  Serial.println("\nGimbal FOC board - basic example (type help)");
  if (Power::begin()) {
    int idx = Power::pd.requestFixedUpTo(PD_DEFAULT_MV);   // the PD output starts switched off
    delay(300);
    Serial.printf("USB-C PD: requested PDO%d\n", idx);
    Power::calibrateVm(Serial);
  } else Serial.println("AP33772S not found (USB-C PD)");
  Power::printStatus(Serial);

  Motor::initSensor(Serial);                // encoder works even without motor power
  Motor::startTask();                       // FOC loop runs in its own task
  if (P.dir == 1 || P.dir == -1) startMotor(false);   // saved calibration: no movement
  else Serial.println("Not aligned yet: type align (motor moves), then save");
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handle(buf); buf = ""; }
    else if (buf.length() < 80) buf += ch;
  }
  modeLoop();
  streamLoop();
  static uint32_t blink = 0;                // heartbeat: slow = running, fast = not aligned
  if (millis() - blink > (Motor::ready() ? 1000u : 250u)) { blink = millis(); digitalWrite(PIN_LED, !digitalRead(PIN_LED)); }
  delay(1);                                 // leave the CPU to the FOC task
}
