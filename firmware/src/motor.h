#pragma once
#include <Arduino.h>

enum class CtrlMode : uint8_t { Off = 0, Torque = 1, Spring = 2, OpenLoop = 3 };

struct MotorCmd {
  CtrlMode mode = CtrlMode::Off;
  float uq      = 0;   // V, direct torque term
  float kp      = 0;   // V per rad, spring stiffness
  float kd      = 0;   // V per rad/s, damping
  float center  = 0;   // rad, spring centre
  float fc      = 0;   // V, friction/cogging compensation pushed toward centre
  float olVel   = 0;   // rad/s, open-loop test speed
};

namespace Motor {
  extern bool debug;                 // periodic DBG lines while a mode is active
  bool pinsOk(Stream &s);            // prints missing pins
  bool initDriver(Stream &s);        // SPI config of DRV8316 (no motion)
  bool initFoc(Stream &s, int savedDir = 0, float savedZero = 0);  // dir 0 = align (MOVES)
  void loop();                       // one FOC step (the FOC task calls it)
  void startTask();                  // run the FOC loop in its own task
  uint32_t loopHz();                 // FOC loop rate
  void set(const MotorCmd &c);
  void setCenter(float rad);         // move the spring centre only (thread safe, call often)
  void setFc(float v);
  void setSettle(float ki, float winDeg, float maxV);  // auto-settle to centre after release
  void setVoltLimit(float v);        // phase voltage cap, clamped to VM/2
  void setEndStops(float rangeMotorRad, float wallVperRad);  // virtual stops in spring mode
  int   direction();                 // after FOC init: +1 / -1
  float zeroAngle();                 // after FOC init
  float uq();                        // last applied Uq (V)
  float settleV();                   // current auto-settle term (V)
  float voltLimit();
  void stop();
  bool ready();
  float angle();
  float velocity();
  uint8_t flags();                   // bit0 ready, bit1 enabled, bit2 fault, bit3 VM low
  void printDrvStatus(Stream &s);
  float encoderRawDeg();             // works before FOC init (sensor only)
  float sensorAngle(int dir);        // shaft angle (rad), also without FOC / motor power
  bool initSensor(Stream &s);
}
