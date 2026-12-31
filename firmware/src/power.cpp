#include "power.h"
#include "config.h"
#include <Wire.h>

AP33772S Power::pd;
static bool pdOk = false;

bool Power::begin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  if (PIN_VM_SENSE >= 0) { analogReadResolution(12); analogSetPinAttenuation(PIN_VM_SENSE, ADC_11db); }
  pdOk = pd.begin(Wire);
  return pdOk;
}

// VM_SENSE divider ratio differs between boards (10.09 on some, ~20 on others), so it is
// auto-calibrated against the AP33772S VOUT reading once the output is on.
static float vmScale = VM_DIVIDER;
static bool  vmCal = false;

static float adcMv() {
  uint32_t mv = 0; for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_VM_SENSE);
  return mv / 8.0f;
}

void Power::calibrateVm(Stream &s) {
  if (PIN_VM_SENSE < 0 || !pdOk) return;
  float pdv = pd.voltageMv(), a = adcMv();
  if (pdv > 4500 && a > 50) {
    vmScale = pdv / a; vmCal = true;
    s.printf("  VM_SENSE calibrated: ratio %.2f (PD %.2f V / ADC %.0f mV)\n", vmScale, pdv * 1e-3f, a);
  } else s.println("  VM_SENSE not calibrated (output off) - using VM_DIVIDER");
}

static float readVm() {
  if (PIN_VM_SENSE >= 0) return adcMv() * 1e-3f * vmScale;
  if (pdOk) return Power::pd.voltageMv() * 1e-3f;
  return 0;
}

// Cached at 50 Hz so the FOC loop is not slowed by ADC/I2C reads
float Power::vm() {
  static float v = 0; static uint32_t t = 0;
  if (t == 0 || millis() - t >= 20) { v = readVm(); t = millis() | 1; }
  return v;
}

void Power::printStatus(Stream &s) {
  if (!pdOk) pdOk = pd.present();
  if (!pdOk) { s.println("  AP33772S not found at 0x52"); }
  else {
    s.printf("  PD status=0x%02X  VOUT=%lu mV  I=%lu mA  T=%d C\n", pd.status(),
             (unsigned long)pd.voltageMv(), (unsigned long)pd.currentMa(), pd.tempC());
    s.printf("  negotiated %lu mV / %lu mA\n", (unsigned long)pd.reqVoltageMv(),
             (unsigned long)pd.reqCurrentMa());
  }
  if (PIN_VM_SENSE >= 0) s.printf("  VM_Sense = %.2f V (ratio %.2f%s)\n", vm(), vmScale, vmCal ? ", auto-cal" : "");
  else s.println("  VM_Sense pin not set");
}
