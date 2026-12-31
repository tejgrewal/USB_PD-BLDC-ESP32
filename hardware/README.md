# Hardware

- **[`schematic.pdf`](schematic.pdf)** - full schematic

## Blocks

| Block | Part | Notes |
|---|---|---|
| MCU | Seeed XIAO ESP32-S3 Plus | USB-C to the PC (serial + flashing) |
| Motor driver | TI DRV8316R (SPI) | 3x PWM mode, integrated current sense (0.6 V/A) |
| Encoder | MPS MA730 | 14-bit, SPI, shares the bus with the DRV8316 (drawn with the pin-compatible MA702 symbol) |
| USB-C PD sink | Diodes AP33772S | I2C 0x52, output switched by Q1/Q2 |
| Regulators | 2x TI LMR36506 | **+5 V** (logic / XIAO) and **+5_LED** (separate LED / accessory output) |
| CAN | TI SN65HVD230 | 3.3 V transceiver |
| Power I/O | 2x XT30 | pass VM on to other boards |
| Expansion | 2x Micro-Fit 8-pin (J4, J5) | VM, GND and CAN to other boards |
| Qwiic | 2x JST-SH 4-pin (J6, J7) | I2C, with ESD diodes and series resistors |
| VM clamp | TL431 + DMP4065S + 2x 100 Ω (2512) | dumps regenerative energy when VM rises too high |
| Protection | SMAJ24A TVS on VM | limits the board to 20 V |

## Pin map (XIAO ESP32-S3 Plus)

| Function | Pad | GPIO | | Function | Pad | GPIO |
|---|---|---|---|---|---|---|
| SOA (current A) | D0 | 1 | | AUX_IN | D10 | 9 |
| SOB (current B) | D1 | 2 | | SPI SCK | D11 | 38 |
| DRV nFAULT | D2 | 3 | | SPI MOSI | D12 | 39 |
| SOC (current C) | D3 | 4 | | SPI MISO | D13 | 40 |
| VM_SENSE | D4 | 5 | | DRV CS | D14 | 41 |
| INHA | D5 | 6 | | CAN TX | D15 | 42 |
| ENC CS | D6 | 43 | | DRV nSLEEP | D16 | 10 |
| CAN RX | D7 | 44 | | I2C SDA | D17 | 13 |
| INHB | D8 | 7 | | I2C SCL | D18 | 12 |
| INHC | D9 | 8 | | DRV OFF | D19 | 11 |

## Build notes (learned the hard way)

- **Remove R8** (100 kΩ gate-source resistor on the PD output MOSFETs Q1/Q2). It is still drawn
  in the schematic, but fitted it held VM at about 16 V instead of 20 V. Leave it unfitted.
- **I2C TVS (D15/D16)**: use **PESD3V3S2UT** (common anode). The similar-looking PESD3V3S2UAT
  (common cathode) clamps the I2C lines to ~0.8 V.
- **R15** (DRV8316 chip-select pull-up) must be a **10 kΩ resistor** - a capacitor there slows
  the CS edge and breaks SPI to the driver. Check R16-R19 too.
- **I2C is on GPIO13/12**, not the XIAO default pins (GPIO5/6 are VM_SENSE and INHA on this
  board). Firmware must start the bus with `Wire.begin(13, 12)` - see the firmware notes in the
  main README.
- **VM_SENSE** divider tolerance varies between boards; the firmware calibrates it at boot
  against the AP33772S voltage reading.
- Use a USB-C cable that negotiates PD in **both orientations** - a faulty cable caused
  power drop-outs during testing.
