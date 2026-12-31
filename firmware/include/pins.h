#pragma once
// ---------------------------------------------------------------------------
// Board pin map (XIAO ESP32-S3 Plus, U1) - see hardware/ for the schematic
// GPIO numbers per Seeed wiki "XIAO ESP32S3 Plus" pin map.
//
//   Pad  GPIO  Net            |  Pad  GPIO  Net
//   D0    1    SOA            |  D10   9    AUX_IN
//   D1    2    SOB            |  D11  38    SPI_SCLK
//   D2    3    DRV_nFAULT     |  D12  39    SPI_MOSI
//   D3    4    SOC            |  D13  40    SPI_MISO
//   D4    5    VM_SENSE       |  D14  41    DRV_CS
//   D5    6    INHA           |  D15  42    CAN_TX
//   D6   43    ENC_CS         |  D16  10    DRV_STOP (-> DRV8316 nSLEEP)
//   D7   44    CAN_RX         |  D17  13    I2C0_SDA
//   D8    7    INHB           |  D18  12    I2C0_SCL
//   D9    8    INHC           |  D19  11    DRV_OFF  (-> DRV8316 DRVOFF)
//
// ---------------------------------------------------------------------------

// I2C (AP33772S U3, Qwiic J6/J7) - 4.7k pull-ups R34/R35 to +3V3
#define PIN_I2C_SDA     13   // pad D17
#define PIN_I2C_SCL     12   // pad D18
#define PIN_PD_INT      -1   // AP33772S INT not routed to the XIAO

// SPI bus shared by DRV8316 (U6) + MA730 (U4)
#define PIN_SPI_SCK     38
#define PIN_SPI_MISO    40
#define PIN_SPI_MOSI    39
#define PIN_DRV_CS      41   // 10k pull-up R15
#define PIN_ENC_CS      43   // 10k pull-up R16 (also UART0 TX - boot log toggles it, harmless)

// DRV8316 power stage (3x PWM mode)
#define PIN_INHA         6
#define PIN_INHB         7
#define PIN_INHC         8
#define PIN_DRV_NSLEEP  10   // DRV_STOP, 10k pull-up R19 (awake by default)
#define PIN_DRV_NFAULT   3   // open drain, 10k pull-up (GPIO3 = strapping pin, input only here)
#define PIN_DRV_DRVOFF  11   // pad D19. DRV_OFF, 10k pull-up -> outputs OFF until firmware pulls low

// DRV8316 current-sense outputs (ADC1)
#define PIN_SOA          1
#define PIN_SOB          2
#define PIN_SOC          4

// Bus voltage sense: R4 100k / R10 11k divider
#define PIN_VM_SENSE     5

// CAN (SN65HVD230 U5)
#define PIN_CAN_TX      42
#define PIN_CAN_RX      44

// Spare input (analog or digital, ADC1), 10k pull-up R48 on the board
#define PIN_AUX_IN       9

// Status LED (XIAO user LED, active low)
#define PIN_LED         21
