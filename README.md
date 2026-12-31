# Gimbal FOC Board

A small **USB-C powered brushless (gimbal) motor controller** built around the Seeed XIAO ESP32-S3.
Plug in a gimbal motor, power it from a USB-C charger, and control **position, speed or force**
from your PC - over the same cable.

Made for desktop robotics, haptic knobs and controls, camera rigs, turntables and anything
that needs smooth, quiet, precise motion.

## Features

- **USB-C Power Delivery** (AP33772S): negotiates up to **20 V**, up to **60 W** from a standard PD charger
- **DRV8316 three-phase driver**: 8 A peak, built-in current sensing, fault protection
- **14-bit absolute magnetic encoder** (MA730): knows its position at power-up, no homing
- **Field-oriented control** (SimpleFOC): smooth, near-silent motion down to very low speed
- **XT30 in / out**: pass power on to the next board - one supply for several motors
- **Two on-board 5 V buck regulators** (LMR36506): one for the logic, one dedicated to LEDs / accessories
- **Over-voltage clamp** on the motor supply: dumps braking energy into on-board power resistors
- **CAN bus** (SN65HVD230): link several boards
- **Qwiic / I2C** connector and a spare analog/digital input for sensors and buttons
- **Browser control tool** (Web Serial): no software to install

## Specifications

| | |
|---|---|
| Controller | Seeed XIAO ESP32-S3 Plus |
| Motor driver | TI DRV8316, 8 A peak, integrated current sense |
| Supply | 12-20 V via USB-C PD (board limit 20 V, set by the 24 V TVS) |
| Input power | up to 60 W (20 V / 3 A PD charger) |
| Phase voltage | up to ≈ VM/2 = 10 V (sine modulation at 20 V) |
| Motors | 3-phase gimbal motors, ~3.5-40 Ω per phase (≈ 7-80 Ω wire-to-wire); e.g. 2208…6208 size |
| Encoder | MA730, 14-bit absolute, diametric magnet on the shaft end |
| Interfaces | USB-C (power + serial), CAN, I2C/Qwiic, 1 spare input |

Tested with an iFlight **GM5208-12** (7 pole pairs, 15.2 Ω wire-to-wire): about 1.3 A / 18 W at the
10 V limit, runs cool. Low-resistance drone motors need a much lower force limit (this example
controls voltage, not current).

## Repository

```
hardware/   schematic (PDF), block list, pin map and board notes
firmware/   PlatformIO project - basic example with motion modes
web/        index.html - browser control tool (Chrome / Edge)
```

## How it works

```mermaid
flowchart LR
  PD[USB-C PD charger] -->|5-20 V| AP[AP33772S<br>PD sink]
  AP -->|VM up to 20 V| DRV[DRV8316<br>3-phase driver]
  AP --> XT[XT30 out<br>next board]
  AP --> BK[2x 5 V buck<br>logic + LED rail]
  DRV --> M((Gimbal<br>motor))
  M -. magnet .-> ENC[MA730<br>14-bit encoder]
  ENC -->|SPI| MCU[XIAO ESP32-S3]
  MCU -->|SPI config + 3x PWM| DRV
  MCU <-->|USB serial| PC[PC: browser tool<br>or terminal]
```

**1. Power.** At start-up the ESP32 asks the AP33772S, over I2C, for the highest fixed USB-C PD
voltage up to 20 V. The AP33772S negotiates with the charger and switches the motor supply (VM)
on. VM feeds the DRV8316, the two 5 V buck regulators (logic, and a separate LED / accessory
rail), and the XT30 output for the next board. If a spinning motor pushes energy back and VM
rises too far, a TL431-controlled clamp dumps it into two power resistors.
The firmware measures VM and keeps the motor disabled below 12 V.

**2. Position.** A diametric magnet on the motor shaft sits over the MA730. The ESP32 reads its
14-bit absolute angle over SPI, so the board knows where the shaft is from the moment it powers
up. `align` measures, once, how the encoder lines up with the motor's magnetic poles; the result
is saved, so later start-ups need no movement.

**3. Field-oriented control.** A dedicated FreeRTOS task runs the control loop at several kHz
(the browser tool shows the rate). Each cycle it reads the angle, works out the electrical angle
(shaft angle × pole pairs) and drives the three phases with sine PWM through the DRV8316 so the
magnetic field always pushes the rotor at right angles - that's what makes the motion smooth and
quiet. Using SimpleFOC, the output is a voltage (Uq), capped by the force limit `vlim`
(at most VM/2).

**4. Motion modes.** Every mode is a virtual spring: `Uq = kp × (set-point − angle) − kd × speed`.
The modes only move the set-point, about 500 times a second:

- `hold` - set-point = target angle → position control
- `spring` - set-point = zero → returns to centre
- `velocity` - set-point advances at the chosen speed → continuous rotation
- `detent` - set-point = nearest of N positions → the "clicks" of a haptic knob

**5. Protection.** The DRV8316 is configured over SPI and reports faults (over-current,
over-temperature, under-voltage) on nFAULT; the firmware switches the outputs off with DRVOFF
on a fault or when VM drops below 12 V.

**6. PC link.** The XIAO's USB-C port is a serial port. Commands are plain text lines
(`mode hold`, `set kp 25`); telemetry comes back as `T,...` lines. The browser tool talks to it
directly through the Web Serial API in Chrome / Edge - no drivers or install.

## Firmware notes

- **I2C pins:** on this board I2C is on **GPIO13 (SDA) / GPIO12 (SCL)**, not the XIAO's default
  pins (GPIO5/6 are VM_SENSE and INHA here). The firmware starts the bus explicitly with
  `Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000)` in `Power::begin()`, before anything else uses I2C.
  If you add your own I2C library, call it **after** that and make sure it doesn't call
  `Wire.begin()` with the default pins itself.
- **DRV8316:** configured for 3x PWM mode over SPI; the SPI data line is kept push-pull because
  it is shared with the encoder.
- Motor settings (pole pairs, start-up force limit) are in `firmware/include/config.h`.

## Quick start

1. **Build and flash** `firmware/` with [PlatformIO](https://platformio.org/) (VS Code extension).
   Set your motor's pole pairs in `firmware/include/config.h` first.
2. Connect a **USB-C PD charger** (20 V capable) to the board's PD port and the XIAO's USB-C to your PC.
3. Open **`web/index.html` in Chrome or Edge**, click **Connect** and pick the board's COM port.
4. Click **Align** (the motor moves a little), then **Save to board**. Calibration is remembered.
5. Try the modes: **hold**, **spring**, **velocity**, **detent**.

### Motion modes

| Mode | What it does |
|---|---|
| `off` | motor free |
| `hold` | position control - holds the **Target** angle |
| `spring` | springs back to the zero point (stiffness = kp) |
| `velocity` | turns continuously at **Speed** °/s |
| `detent` | haptic knob - clicks into **Detents** positions per turn |

### Serial commands (115200 baud, any terminal)

```
align              calibrate motor + encoder (MOTOR MOVES), then save
mode <m>           off | hold | spring | velocity | detent
target <deg>       hold position
zero               current position becomes 0 deg
set <key> <value>  kp kd vlim target vel detents      e.g. set kp 25
get / save / load / defaults
stream <hz>        telemetry: T,ms,angleDeg,velDegS,uq,vm,flags,mode
pd / scan / drv    USB-C PD info, I2C scan, driver status
```

## Roadmap

- Current (torque) control loop using the DRV8316 current sense
- CAN protocol for multi-board setups (the hardware is there; this example doesn't use it yet)
- Python library for scripting moves from the PC

## Safety

- The board runs at up to 20 V and the motor can move suddenly during **align** - keep it free to turn and clamp it down.
- Start with a low **force limit** (`vlim`) for a new motor and check that it stays cool.
- Use a USB-C PD charger that can supply 20 V; the motor stays disabled below 12 V.

## Licence

**CC BY-NC-SA 4.0** - free for personal, educational and non-commercial use, with credit, and
derivatives under the same licence. For commercial use, please get in touch. See [LICENSE](LICENSE).

Built on [SimpleFOC](https://simplefoc.com/) (MIT).
