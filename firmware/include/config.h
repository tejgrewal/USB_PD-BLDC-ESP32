#pragma once
#include "pins.h"

// ---- Power ----------------------------------------------------------------
// VM_SENSE divider: VM = Vadc * VM_DIVIDER. The firmware re-calibrates this at boot
// against the AP33772S voltage reading, so this is only the starting value.
#define VM_DIVIDER        10.09f  // R4 100k / R10 11k
#define VM_MIN_RUN_V      12.0f   // motor stays disabled below this bus voltage
#define PD_DEFAULT_MV     20000   // USB-C PD voltage requested at boot (board max 20 V)

// ---- Motor ------------------------------------------------------------------
// Set these for YOUR motor. Defaults: iFlight GM5208-12 (12N14P).
#define MOTOR_POLE_PAIRS  7       // magnets / 2  (12N14P -> 7, GM5208-24 -> 11)
#define MOTOR_PHASE_R     7.6f    // ohm per phase (= measured wire-to-wire / 2), info only
#define MOTOR_VOLT_LIMIT  6.0f    // V phase amplitude at boot (max useful = VM/2 = 10 V at 20 V)
#define DRIVER_PWM_HZ     25000

// DRV8316 current-sense amplifier: 0.6 V/A
#define CSA_MV_PER_A      600.0f
