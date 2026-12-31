#pragma once
// Minimal AP33772S USB-PD sink driver (I2C 0x52).
// Register map/scaling cross-checked against the ap33772s-driver crate (MIT)
// and the Diodes AP33772S datasheet - verify any change against the datasheet.
#include <Arduino.h>
#include <Wire.h>

struct PdPdo {
  bool    present = false;
  bool    isApdo  = false;   // PPS/AVS (variable)
  bool    isEpr   = false;   // index 8..13
  uint8_t index   = 0;       // 1..13 (value used in PD_REQMSG)
  uint32_t maxMv  = 0;
  uint32_t maxMa  = 0;
};

class AP33772S {
public:
  static constexpr uint8_t ADDR = 0x52;
  static constexpr uint8_t PDO_COUNT = 13;

  bool begin(TwoWire &w = Wire);
  bool present();

  uint8_t  status();          // REG_STATUS raw (reading clears it)
  uint32_t voltageMv();       // live VOUT
  uint32_t currentMa();
  int8_t   tempC();
  uint32_t reqVoltageMv();    // negotiated
  uint32_t reqCurrentMa();

  int  readPdos();            // fills pdos[], returns count found
  PdPdo pdos[PDO_COUNT];

  // Request best fixed PDO with voltage <= mv. Returns PDO index or -1.
  int  requestFixedUpTo(uint32_t mv);
  bool requestPdo(uint8_t index, uint8_t currentSel = 0x0F, uint8_t voltageSel = 0xFF);
  uint8_t lastResult();       // REG_PD_MSGRLT

  void printPdos(Stream &s);

private:
  TwoWire *wire = nullptr;
  bool rd(uint8_t reg, uint8_t *buf, size_t n);
  bool wr(uint8_t reg, const uint8_t *buf, size_t n);
  uint16_t rd16(uint8_t reg);
  uint8_t  rd8(uint8_t reg);
};
