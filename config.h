#pragma once

#include <Arduino.h>

// Central configuration for pins, timings, and BLE feature flags.
// Defaults reflect the Spec.md assumptions; adjust here before flashing to real hardware.
namespace cfg {
  // --------------------------------------------------
  // Hall sensors / GPIO
  // --------------------------------------------------
  static constexpr bool     ACTIVE_LOW           = true;   // hall switches pull line low when active
  static constexpr bool     USE_INTERNAL_PULLUP  = true;
  static constexpr uint8_t  WHEEL_PIN            = 4;      // wheel hall sensor
  static constexpr uint8_t  CRANK_PIN            = 16;     // crank hall sensor
  static constexpr uint8_t  HOME_PIN             = 23;     // knob endstop
  static constexpr uint8_t  RESET_BTN_PIN        = 19;     // calibration/control button
  static constexpr bool     ENABLE_RESET_BTN     = true;
  static constexpr bool     HOME_ACTIVE_LOW      = true;
  static constexpr bool     RESET_BTN_ACTIVE_LOW = true;
  static constexpr uint32_t HOME_STABLE_MS       = 20;
  static constexpr uint32_t RESET_BTN_STABLE_MS  = 50;

  // --------------------------------------------------
  // Wheel / crank pulse handling
  // --------------------------------------------------
  static constexpr uint16_t WHEEL_PULSES_PER_REV = 1;
  static constexpr uint16_t CRANK_PULSES_PER_REV = 1;
  static constexpr float    WHEEL_MAX_RPM_VALID  = 1200.0f;
  static constexpr float    CRANK_MAX_RPM_VALID  = 250.0f;
  static constexpr uint32_t WHEEL_DEBOUNCE_US    = 2500;
  static constexpr uint32_t CRANK_DEBOUNCE_US    = 4000;
  static constexpr uint32_t WHEEL_MIN_GAP_MS     = 10;
  static constexpr uint32_t CRANK_MIN_GAP_MS     = 80;
  static constexpr uint32_t STOP_TIMEOUT_MS      = 3000;
  static constexpr float    WHEEL_CIRC_M         = 2.10f; // used for speed (km/h)

  // --------------------------------------------------
  // Stepper / knob (DRV8825 open loop)
  // --------------------------------------------------
  static constexpr bool     ENABLE_STEPPER    = true;
  static constexpr uint8_t  STEP_PIN          = 26;
  static constexpr uint8_t  DIR_PIN           = 25;
  static constexpr uint8_t  EN_PIN            = 27;
  static constexpr uint8_t  WAKE_PIN          = 14;    // SLP/RST
  static constexpr uint8_t  M0_PIN            = 15;
  static constexpr uint8_t  M1_PIN            = 2;
  static constexpr uint8_t  M2_PIN            = 18;
  static constexpr bool     EN_ACTIVE_LOW     = true;
  static constexpr bool     WAKE_ACTIVE_HIGH  = true;
  static constexpr bool     STEPPER_INVERT_DIR = true;
  static constexpr uint16_t STEPS_PER_TICK    = 360;   // microsteps per mechanical tick
  static constexpr uint16_t MOTOR_STEPS_PER_REV = 48;  // for debug counters
  static constexpr uint16_t STEP_PULSE_US     = 5;
  static constexpr uint16_t STEP_GAP_US       = 2000;
  static constexpr uint32_t STEPPER_HOLD_MS   = 2000;

  // Knob logical range
  static constexpr int32_t  KNOB_TICKS_PER_REV    = 2;
  static constexpr int32_t  KNOB_TICKS_DEFAULT_MAX = KNOB_TICKS_PER_REV * 10; // coarse default until calibrated
  static constexpr uint32_t KNOB_PERSIST_DEFER_MS = 500;  // defer writes to flash

  // Legacy encoder (disabled but kept for completeness)
  static constexpr uint8_t  KNOB_A_PIN           = 32;
  static constexpr uint8_t  KNOB_B_PIN           = 33;
  static constexpr bool     KNOB_SWAP_AB         = false;
  static constexpr bool     KNOB_INVERT_DIR      = false;
  static constexpr uint32_t KNOB_SAMPLE_US       = 2000;
  static constexpr uint32_t KNOB_STABLE_US       = 500;
  static constexpr uint32_t KNOB_PULSE_MIN_GAP_US = 500;

  // --------------------------------------------------
  // Power / cadence estimation
  // --------------------------------------------------
  static constexpr float    POWER_ALPHA          = 0.20f;
  // Ajuste empírico para aproximar bikes smart: a ~70 rpm e ~25-30% de nível
  // entrega ~150-200W (sensação de “modo fácil” em trainers comerciais).
  static constexpr float    POWER_K_BASE         = 15.0f;
  static constexpr float    RATIO_PLAUSIBLE_MIN  = 2.0f;
  static constexpr float    RATIO_PLAUSIBLE_MAX  = 8.0f;
  static constexpr float    GEAR_ALPHA           = 0.08f;
  // Razão física aproximada roda/pedivela observada (~4-5); usado quando não há wheel pulses.
  static constexpr float    GEAR_RATIO_DEFAULT   = 4.5f;
  static constexpr float    POWER_MIN_RPM_FOR_RATIO = 8.0f;
  static constexpr float    POWER_MIN_RPM_FOR_POWER = 5.0f;
  static constexpr int      POWER_WATTS_MIN      = 0;
  static constexpr int      POWER_WATTS_MAX      = 1500;

  // Timings (loops / notifications)
  static constexpr uint32_t SEND_INTERVAL_MS     = 200;
  static constexpr uint32_t POWER_NOTIFY_MS      = 200;
  static constexpr uint32_t LEVEL_NOTIFY_MS      = 300;
  static constexpr uint32_t OLED_UPDATE_MS       = 300;
  static constexpr uint32_t ERG_UPDATE_MS        = 300;

  // --------------------------------------------------
  // BLE
  // --------------------------------------------------
  static constexpr const char* DEVICE_NAME   = "smartBiike";
  static constexpr uint16_t    MTU_SIZE      = 185;
  static constexpr bool        ENABLE_FTMS   = true;
  static constexpr bool        ENABLE_CPS_SERVICE = true;
  static constexpr bool        ADVERTISE_CPS = false; // segue referência: CPS só no GATT, não anunciado
  static constexpr bool        ADVERTISE_FTMS = true;

  // --------------------------------------------------
  // ERG PI controller
  // --------------------------------------------------
  static constexpr float    ERG_KP           = 0.08f;
  static constexpr float    ERG_KI           = 0.02f;
  static constexpr int      ERG_INTEGRAL_MIN = -400;
  static constexpr int      ERG_INTEGRAL_MAX = 400;
  static constexpr int      ERG_MAX_DELTA_LEVEL = 4; // max +/- levels per ERG update to avoid swings

  // --------------------------------------------------
  // Potentiometer control (disabled)
  // --------------------------------------------------
  static constexpr bool     ENABLE_POT_CONTROL = false;
  static constexpr uint8_t  POT_PIN            = 34;
  static constexpr int      POT_RAW_MIN        = 0;
  static constexpr int      POT_RAW_MAX        = 4095;
  static constexpr uint32_t POT_SAMPLE_MS      = 40;
  static constexpr uint8_t  POT_TICK_DEADBAND  = 1;
  static constexpr const char* POT_PREF_NS     = "potcal";

  // --------------------------------------------------
  // OLED / I2C
  // --------------------------------------------------
  static constexpr uint8_t  OLED_SDA      = 21;
  static constexpr uint8_t  OLED_SCL      = 22;
  static constexpr int      OLED_RST      = -1; // -1 = sem reset por GPIO (evita conflito com CRANK_PIN)
  static constexpr uint8_t  OLED_ADDR     = 0x3C;
  static constexpr uint32_t I2C_CLOCK_HZ  = 400000;
  static constexpr uint16_t I2C_TIMEOUT_MS = 50;
}
