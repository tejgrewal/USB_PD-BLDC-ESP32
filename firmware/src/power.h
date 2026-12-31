#pragma once
#include <Arduino.h>
#include "AP33772S.h"

namespace Power {
  extern AP33772S pd;
  bool  begin();
  float vm();                     // bus voltage from VM_Sense (falls back to AP33772S VOUT)
  void  calibrateVm(Stream &s);   // call after the PD output is on
  void  printStatus(Stream &s);
}
