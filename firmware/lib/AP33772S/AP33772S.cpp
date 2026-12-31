#include "AP33772S.h"

namespace {
constexpr uint8_t REG_STATUS    = 0x01;
constexpr uint8_t REG_VOLTAGE   = 0x11;  // 80 mV/LSB, 16-bit
constexpr uint8_t REG_CURRENT   = 0x12;  // 24 mA/LSB, 8-bit
constexpr uint8_t REG_TEMP      = 0x13;  // degC, int8
constexpr uint8_t REG_VREQ      = 0x14;  // 50 mV/LSB, 16-bit
constexpr uint8_t REG_IREQ      = 0x15;  // 10 mA/LSB, 16-bit
constexpr uint8_t REG_SRCPDO    = 0x20;  // 13 x 16-bit, little endian
constexpr uint8_t REG_PD_REQMSG = 0x31;
constexpr uint8_t REG_PD_MSGRLT = 0x33;

constexpr uint16_t PDO_DETECT = 0x8000;
constexpr uint16_t PDO_TYPE   = 0x4000;  // 1 = APDO
constexpr uint16_t PDO_IMASK  = 0x3C00;
constexpr uint16_t PDO_VMASK  = 0x00FF;
const uint16_t CUR_MA[16] = {1000,1250,1500,1750,2000,2250,2500,2750,
                             3000,3250,3500,3750,4000,4250,4500,5000};
}

bool AP33772S::begin(TwoWire &w) { wire = &w; return present(); }

bool AP33772S::present() {
  wire->beginTransmission(ADDR);
  return wire->endTransmission() == 0;
}

bool AP33772S::rd(uint8_t reg, uint8_t *buf, size_t n) {
  wire->beginTransmission(ADDR);
  wire->write(reg);
  if (wire->endTransmission(false) != 0) return false;
  if (wire->requestFrom((int)ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = wire->read();
  return true;
}

bool AP33772S::wr(uint8_t reg, const uint8_t *buf, size_t n) {
  wire->beginTransmission(ADDR);
  wire->write(reg);
  wire->write(buf, n);
  return wire->endTransmission() == 0;
}

uint16_t AP33772S::rd16(uint8_t reg) { uint8_t b[2] = {0, 0}; rd(reg, b, 2); return b[0] | (b[1] << 8); }
uint8_t  AP33772S::rd8(uint8_t reg)  { uint8_t b = 0; rd(reg, &b, 1); return b; }

uint8_t  AP33772S::status()       { return rd8(REG_STATUS); }
uint32_t AP33772S::voltageMv()    { return rd16(REG_VOLTAGE) * 80UL; }
uint32_t AP33772S::currentMa()    { return rd8(REG_CURRENT) * 24UL; }
int8_t   AP33772S::tempC()        { return (int8_t)rd8(REG_TEMP); }
uint32_t AP33772S::reqVoltageMv() { return rd16(REG_VREQ) * 50UL; }
uint32_t AP33772S::reqCurrentMa() { return rd16(REG_IREQ) * 10UL; }
uint8_t  AP33772S::lastResult()   { return rd8(REG_PD_MSGRLT); }

int AP33772S::readPdos() {
  uint8_t buf[PDO_COUNT * 2] = {0};
  if (!rd(REG_SRCPDO, buf, sizeof(buf))) return -1;
  int found = 0;
  for (uint8_t i = 0; i < PDO_COUNT; i++) {
    uint16_t w = buf[2 * i] | (buf[2 * i + 1] << 8);
    PdPdo &p = pdos[i];
    p = PdPdo();
    p.index = i + 1;
    p.isEpr = i >= 7;
    if (!(w & PDO_DETECT)) continue;
    p.present = true;
    p.isApdo  = w & PDO_TYPE;
    p.maxMv   = (w & PDO_VMASK) * (p.isEpr ? 200UL : 100UL);
    p.maxMa   = CUR_MA[(w & PDO_IMASK) >> 10];
    found++;
  }
  return found;
}

bool AP33772S::requestPdo(uint8_t index, uint8_t currentSel, uint8_t voltageSel) {
  uint16_t req = ((uint16_t)(index & 0x0F) << 12) |
                 ((uint16_t)(currentSel & 0x0F) << 8) | voltageSel;
  uint8_t b[2] = {(uint8_t)(req & 0xFF), (uint8_t)(req >> 8)};
  return wr(REG_PD_REQMSG, b, 2);
}

int AP33772S::requestFixedUpTo(uint32_t mv) {
  if (readPdos() <= 0) return -1;
  int best = -1; uint32_t bestMv = 0;
  for (auto &p : pdos)
    if (p.present && !p.isApdo && !p.isEpr && p.maxMv <= mv && p.maxMv > bestMv) {
      best = p.index; bestMv = p.maxMv;
    }
  if (best < 0) return -1;
  return requestPdo(best) ? best : -1;
}

void AP33772S::printPdos(Stream &s) {
  for (auto &p : pdos) {
    if (!p.present) continue;
    s.printf("  PDO%-2u %s %s %5lu mV  %4lu mA\n", p.index, p.isEpr ? "EPR" : "SPR",
             p.isApdo ? "APDO " : "FIXED", (unsigned long)p.maxMv, (unsigned long)p.maxMa);
  }
}
