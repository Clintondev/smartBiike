#include <stdint.h>

// Snapshot unificado para CPS/FTMS
struct TxSnapshot {
  float    wheelRpm = 0.0f;
  float    crankRpm = 0.0f;
  float    kmh = 0.0f;
  uint16_t speed_0p01 = 0;
  uint16_t cadence_0p5 = 0;
  int16_t  resistance_x10 = 0;
  uint8_t  resistanceLevel = 0;
  int16_t  powerW = 0;
};

// Snapshot agrupando leitura dos sensores de roda/pedivela.
struct MotionSample {
  float wheelRpm = 0.0f;
  float crankRpm = 0.0f;
  bool  wheelMoving = false;
  bool  crankMoving = false;
  uint32_t wheelRevs = 0;
  uint16_t wheelEventTime = 0;
  uint32_t crankRevs = 0;
  uint16_t crankEventTime = 0;
  uint32_t wheelLastMs = 0;
  uint32_t crankLastMs = 0;
};

struct KnobDebouncer;
    #include <Arduino.h>
    #include <string>
#include <algorithm>
#include <Preferences.h>
#include <math.h>
#include "config.h"

#include <Wire.h>
    #include <Adafruit_GFX.h>
    #include <Adafruit_SSD1306.h>

    #include <BLEDevice.h>
    #include <BLEServer.h>
    #include <BLEUtils.h>
    #include <BLE2902.h>

    #define DEBUG_SERIAL 1

    // ======================================================
    // LOGGING
    // ======================================================
    #define LOG_BLE_CONN   1   // connect/disconnect/MTU
    #define LOG_CCCD       1   // CCCD updates
    #define LOG_FTMS_RX    1   // FTMS Control Point writes
    #define LOG_SC_RX      1   // CSC Control Point writes
    #define LOG_RES_RX     1   // custom resistance writes
    #define LOG_TX_FTMS    1   // Indoor Bike Data notifications (throttled)
    #define LOG_TX_CSC     0   // CSC notifications (throttled)
    #define LOG_TX_CPS     1   // CPS Measurement notifications (throttled)
    static constexpr uint32_t LOG_THROTTLE_MS = 5000; // throttle for periodic debug prints

    // ======================================================
    // CONFIG
    // ======================================================
    // See config.h for pinout, timings and feature flags.

    // ======================================================
    // BLE UUIDs (padroes + custom)
    // ======================================================
    static BLEUUID CSC_SERVICE_UUID((uint16_t)0x1816);
    static BLEUUID CSC_MEAS_UUID((uint16_t)0x2A5B);
    static BLEUUID CSC_FEATURE_UUID((uint16_t)0x2A5C);
    static BLEUUID CSC_LOCATION_UUID((uint16_t)0x2A5D);
    static BLEUUID SC_CONTROL_POINT_UUID((uint16_t)0x2A55);

    static BLEUUID CPS_SERVICE_UUID((uint16_t)0x1818);
    static BLEUUID CPS_MEAS_UUID((uint16_t)0x2A63);
    static BLEUUID CPS_FEATURE_UUID((uint16_t)0x2A65);

    // FTMS Service UUIDs
    static BLEUUID FTMS_SERVICE_UUID((uint16_t)0x1826);
    static BLEUUID FTMS_FEATURE_UUID((uint16_t)0x2ACC);
static BLEUUID INDOOR_BIKE_DATA_UUID((uint16_t)0x2AD2);
static BLEUUID FTMS_CTRL_PT_UUID((uint16_t)0x2AD9);
static BLEUUID FITNESS_MACHINE_STATUS_UUID((uint16_t)0x2ADA);
static BLEUUID INCLINATION_RANGE_UUID((uint16_t)0x2AD5);
static BLEUUID SUPPORTED_RESISTANCE_RANGE_UUID((uint16_t)0x2AD6);
static BLEUUID SUPPORTED_POWER_RANGE_UUID((uint16_t)0x2AD8);

// Custom Resistance
static BLEUUID RES_SERVICE_UUID("12345678-1234-1234-1234-1234567890ab");
static BLEUUID RES_LEVEL_UUID ("12345678-1234-1234-1234-1234567890ac"); // notify current level
static BLEUUID RES_TGT_UUID   ("12345678-1234-1234-1234-1234567890ad"); // write target level (0..100)

// SmartSpin2k custom (inclinaÃ§Ã£o/multiplicador)
static BLEUUID SS2K_SERVICE_UUID("77776277-7877-7774-4466-896665500000");
static BLEUUID SS2K_CHAR_UUID   ("77776277-7877-7774-4466-896665500001");

// CCCD gates (sÃ³ notifica se o client habilitou)
static volatile bool g_cccdFtms2AD2 = false;
static volatile bool g_cccdFtms2ADA = false;
static volatile bool g_cccdCps2A63  = false;
static volatile bool g_cccdSs2k     = false;

    // ======================================================
    // OLED
    // ======================================================
    #define SCREEN_WIDTH 128
    #define SCREEN_HEIGHT 64
    Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, cfg::OLED_RST);
    static bool g_oledOk = false;

    // ======================================================
    // UTIL
    // ======================================================
    static inline uint16_t time1024_from_ms(uint32_t ms) {
      return (uint16_t)((ms * 1024UL) / 1000UL);
    }
    static inline uint32_t minPeriodUsFromMaxRpm(float maxRpm) {
      return (uint32_t)(60000000.0f / maxRpm);
    }
    static inline bool isMoving(uint32_t nowMs, uint32_t lastPulseMs) {
      return (lastPulseMs != 0 && (nowMs - lastPulseMs) <= cfg::STOP_TIMEOUT_MS);
    }
    static inline int clampi(int v, int lo, int hi) {
      if (v < lo) return lo;
      if (v > hi) return hi;
      return v;
    }
    static inline float calcRpmFromPulses(uint32_t prevUs, uint32_t lastUs) {
      if (prevUs == 0 || lastUs <= prevUs) return 0.0f;
      uint32_t periodUs = lastUs - prevUs;
      if (periodUs == 0) return 0.0f;
      return 60000000.0f / (float)periodUs;
    }
    static inline float omega_from_rpm(float rpm) {
      return (rpm * 2.0f * 3.1415926f) / 60.0f;
    }
    static inline bool pinIsActiveRaw(int raw) {
      return cfg::ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
    }

    static void dumpHex(const std::string& v) {
      Serial.print(" (len=");
      Serial.print(v.length());
      Serial.print("):");
      for (size_t i = 0; i < v.length(); i++) {
        Serial.print(" ");
        if ((uint8_t)v[i] < 0x10) Serial.print("0");
        Serial.print((uint8_t)v[i], HEX);
      }
      Serial.println();
    }

static inline void logPrefix(const char* tag) {
  Serial.print("["); Serial.print(millis()); Serial.print("] ");
  Serial.print(tag); Serial.print(" ");
}

// Forward decls (definidos apÃ³s estado global do knob)
static void applyInclineTargetToStepper();
static void setTargetIncline(int16_t incline_x10);

    static void dumpHexBuf2(const uint8_t* data, size_t len) {
      Serial.print("len="); Serial.print(len); Serial.print(" :");
      for (size_t i = 0; i < len; i++) {
        Serial.print(" ");
        if (data[i] < 0x10) Serial.print("0");
        Serial.print(data[i], HEX);
      }
      Serial.println();
    }

    // Map de grade (% subida) para nÃƒÂ­vel 0..100 usado em simulaÃƒÂ§ÃƒÂ£o/inclinaÃƒÂ§ÃƒÂ£o
static inline uint8_t levelFromGrade(float gradePercent) {
  int level = 0;
  if (gradePercent <= -5.0f) {
    level = 0;
  } else if (gradePercent >= 15.0f) {
        level = 100;
      } else {
        level = (int)lroundf((gradePercent + 5.0f) * (100.0f / 20.0f));
  }
  return (uint8_t)clampi(level, 0, 100);
}

// Converte inclinaÃ§Ã£o alvo e multiplicador em ticks relativos.
    class CccdLoggerCallbacks : public BLEDescriptorCallbacks {
    public:
      const char* label;
      explicit CccdLoggerCallbacks(const char* l) : label(l) {}
      void onWrite(BLEDescriptor* d) override {
    #if LOG_CCCD
        uint8_t* data = d->getValue();
        size_t len = d->getLength();
        logPrefix("CCCD");
        Serial.print(label); Serial.print(" ");
        dumpHexBuf2(data, len);
    #endif
        // Gate de CCCD (01 00 = notify/indicate ON)
        if (strcmp(label, "2AD2 IndoorBikeData") == 0) {
          g_cccdFtms2AD2 = (d->getLength() >= 2 && d->getValue()[0] == 0x01 && d->getValue()[1] == 0x00);
        } else if (strcmp(label, "2ADA Status") == 0) {
          g_cccdFtms2ADA = (d->getLength() >= 2 && d->getValue()[0] == 0x01 && d->getValue()[1] == 0x00);
        } else if (strcmp(label, "2A63 CPS Meas") == 0) {
          g_cccdCps2A63 = (d->getLength() >= 2 && d->getValue()[0] == 0x01 && d->getValue()[1] == 0x00);
        } else if (strcmp(label, "SS2K Custom") == 0) {
          g_cccdSs2k = (d->getLength() >= 2 && d->getValue()[0] == 0x01 && d->getValue()[1] == 0x00);
        }
      }
    };

    // ======================================================
    // ESTADO: WHEEL
    // ======================================================
    volatile uint32_t g_wheel_lastIsrUs      = 0;
    volatile uint32_t g_wheel_lastPulseUs    = 0;
    volatile uint32_t g_wheel_prevPulseUs    = 0;
    volatile uint32_t g_wheel_lastPulseMs    = 0;
    volatile uint32_t g_wheel_lastAcceptedMs = 0;
    volatile uint32_t g_wheelRevs            = 0;
    volatile uint16_t g_wheelEventTime       = 0;

    // ======================================================
    // ESTADO: CRANK
    // ======================================================
    volatile uint32_t g_crank_lastIsrUs      = 0;
    volatile uint32_t g_crank_lastPulseUs    = 0;
    volatile uint32_t g_crank_prevPulseUs    = 0;
    volatile uint32_t g_crank_lastPulseMs    = 0;
    volatile uint32_t g_crank_lastAcceptedMs = 0;
    volatile uint16_t g_crankRevs            = 0;
    volatile uint16_t g_crankEventTime       = 0;

    // ======================================================
// ESTADO: FTMS / ERG
// ======================================================
static BLECharacteristic* g_ftmsFeature = nullptr;
static BLECharacteristic* g_indoorBikeData = nullptr;
static BLECharacteristic* g_ftmsStatus = nullptr;
static BLECharacteristic* g_ftmsCtrlPt = nullptr;
static BLECharacteristic* g_ftmsInclRange = nullptr;
static BLECharacteristic* g_ss2kChar = nullptr;
static volatile bool g_ftmsControlGranted = false;
static bool g_ftmsRideStarted = false;
static bool g_ftmsSimPrimed = false;
enum class FtmsMode : uint8_t {
  None = 0x00,
  TargetResistance = 0x04,
  TargetPower = 0x05,
  TargetInclination = 0x03,
  IndoorBikeSimulation = 0x11
};
static FtmsMode g_ftmsMode = FtmsMode::None;
static bool g_ergEnabled = false;
static int  g_ergTargetWatts = 0;
static float g_ergIntegral = 0; // Usar float para o integral
static uint32_t g_lastFtmsNotifyMs = 0;
static uint32_t g_lastErgUpdateMs = 0;
static int16_t g_targetIncline_x10 = 0;      // dÃ©cimos de %
static int16_t g_inclineMultiplier_x10 = 30; // 3.0 padrÃ£o

    // ======================================================
    // ESTADO: KNOB
    // ======================================================
    static int32_t g_knobTicks = 0;  // 0..KNOB_TICKS_MAX
    static int8_t  g_knobDir   = 0;  // +1 / -1
    static uint8_t g_resLevel  = 0;  // 0..100

    // Debug knob
    static uint32_t g_dbgApulse = 0;
    static uint32_t g_dbgBpulse = 0;
    static uint32_t g_dbgSteps  = 0;
    static uint32_t g_dbgReset  = 0;
    static uint32_t g_dbgTout   = 0;

    // CalibraÃ§Ã£o do Knob (absoluto)
    static int32_t g_knobCalMin = 0;
    static int32_t g_knobCalMax = cfg::KNOB_TICKS_DEFAULT_MAX;

    struct KnobDebouncer {
      bool rawLast = false;
      bool stable  = false;
      uint32_t rawChangeUs = 0;

      bool armed = true;
      uint32_t lastPulseUs = 0;
    };

static KnobDebouncer g_kA;
static KnobDebouncer g_kB;
static uint32_t g_kNextSampleUs = 0;

static uint8_t  g_knobState = 0;
static uint32_t g_knobLastStepUs = 0;
static Preferences g_prefs;
static Preferences g_prefsPot;
static bool g_calibrated = false;
static uint8_t g_calVersion = 0;
static uint8_t g_lastLevelStored = 0;
static bool g_knobDirty = false;
static uint32_t g_knobDirtySinceMs = 0;
static int32_t g_knobTicksMax = cfg::KNOB_TICKS_DEFAULT_MAX;
static bool g_resetBtnStable = false;
static bool g_resetBtnLast = false;
    static uint32_t g_resetBtnChangeMs = 0;
    static uint32_t g_resetBtnPressedAtMs = 0;
    static bool g_homeStable = false;
    static bool g_homeLast = false;
    static uint32_t g_homeChangeMs      = 0;
    static int32_t  g_potLastTargetTicks  = -1;
    static uint32_t g_potNextReadMs       = 0;
    static bool     g_potCalibrated       = false;
    static int      g_potCalLo            = cfg::POT_RAW_MIN;
    static int      g_potCalHi            = cfg::POT_RAW_MAX;
    static int      g_potRawValue         = 0;
    static int32_t  g_potTargetTicksRel   = 0;

enum class PotCalState : uint8_t { Done, WaitMin, WaitMax }; static PotCalState g_potCalState = PotCalState::Done;

enum class CalState : uint8_t { Idle, DescendToLimit, AscendFromLimit, ReadySave };
static CalState g_calState = CalState::Idle;
static constexpr uint8_t CAL_VERSION = 1;
static constexpr int32_t INVALID_CAL_TICK = 999999;
static int32_t g_calTopTicks = INVALID_CAL_TICK;
static int32_t g_calBottomTicks = INVALID_CAL_TICK;
static uint32_t g_readySaveTimeoutMs = 0;
static bool g_potControlActive = false;
    static uint32_t g_lastClickMs = 0; // Para detectar double-click

    // ======================================================
    // ESTADO: POWER
    // ======================================================
    static uint32_t g_lastPowerNotifyMs = 0;
    static float    g_powerW_filt = 0.0f;
    static float    g_powerW_raw  = 0.0f;
    static int16_t  g_powerW_toSend = 0;
    static uint32_t g_lastLevelNotifyMs = 0;

    static float    g_gearRatio_filt = cfg::GEAR_RATIO_DEFAULT;
    static float    g_powerK_crank   = cfg::POWER_K_BASE;
    static uint32_t g_dbgCrankRejected = 0;

    // ======================================================
    // STEPPER CONTROL (non-blocking por steps no loop)
    // ======================================================
    static uint32_t g_dbgStepperPulses = 0;
    static float    g_motorTurns = 0.0f;
    static int8_t   g_motorDirLast = 0; // +1/-1/0

    // Forward declaration to resolve scope issue inside StepperCtrl
    static inline void knobRecalcLevel();

    struct StepperCtrl {
      bool enabled = cfg::ENABLE_STEPPER;

      int32_t posTicks = 0;         // posiÃ§Ã£o estimada em ticks
      int32_t targetTicks = 0;

      bool moving = false;
      bool dirPositive = true;

      uint32_t stepsRemaining = 0;
      uint32_t nextStepUs = 0;
      uint32_t holdDisableAtMs = 0;

      bool enState = false;

      void begin() {
        if (!enabled) return;

        pinMode(cfg::DIR_PIN, OUTPUT);
        pinMode(cfg::STEP_PIN, OUTPUT);
        pinMode(cfg::EN_PIN, OUTPUT);
        if (cfg::WAKE_PIN != 0xFF) pinMode(cfg::WAKE_PIN, OUTPUT);
        if (cfg::M0_PIN != 0xFF) pinMode(cfg::M0_PIN, OUTPUT);
        if (cfg::M1_PIN != 0xFF) pinMode(cfg::M1_PIN, OUTPUT);
        if (cfg::M2_PIN != 0xFF) pinMode(cfg::M2_PIN, OUTPUT);

        // Full step (M0/M1/M2 em LOW)
        applyFullStepMode();

        // WAKE HIGH (SLP/RST)
        setWake(true);

        // desabilita driver por padrÃ£o (EN ativo em LOW)
        setEnable(false);
        holdDisableAtMs = 0;

        digitalWrite(cfg::STEP_PIN, LOW);
        digitalWrite(cfg::DIR_PIN, LOW);

        moving = false;
        stepsRemaining = 0;
        nextStepUs = micros();
      }

      void setEnable(bool on) {
        if (!enabled) return;
        const bool level = cfg::EN_ACTIVE_LOW ? !on : on;
        digitalWrite(cfg::EN_PIN, level ? HIGH : LOW);
        enState = on;
      }

      void setWake(bool awake) {
        if (!enabled) return;
        if (cfg::WAKE_PIN == 0xFF) return;
        const bool level = cfg::WAKE_ACTIVE_HIGH ? awake : !awake;
        digitalWrite(cfg::WAKE_PIN, level ? HIGH : LOW);
      }

      void applyFullStepMode() {
        if (!enabled) return;
        if (cfg::M0_PIN != 0xFF) digitalWrite(cfg::M0_PIN, LOW);
        if (cfg::M1_PIN != 0xFF) digitalWrite(cfg::M1_PIN, LOW);
        if (cfg::M2_PIN != 0xFF) digitalWrite(cfg::M2_PIN, LOW);
      }

      void syncToKnobIfIdle(int32_t knobTicks) {
        if (!enabled) return;
        if (moving) return;
        posTicks = knobTicks + g_knobCalMin; // Converte para absoluto
        targetTicks = posTicks;
      }

      void requestTargetTicks(int32_t t) {
        if (!enabled) return;
        if (!g_calibrated && g_calState == CalState::Idle) {
            Serial.println("[MOTOR] Ignorado: calibracao ausente.");
            return;
        }


        if (g_calState != CalState::Idle && (t > 90000 || t < -90000)) {
            dirPositive = (t > 0);
            stepsRemaining = 999999; // Um nÃºmero bem grande para "infinito"
            // Adicionar limite de seguranÃ§a para calibraÃ§Ã£o, para nÃ£o andar "infinito"
            if (g_calState != CalState::Idle && stepsRemaining > 3000000) stepsRemaining = 3000000;
            targetTicks = t; // Guarda o alvo "infinito"
        } else {
            // t Ã© um valor relativo (0..g_knobTicksMax)
            t = clampi((int)t, 0, (int)g_knobTicksMax);
            targetTicks = t + g_knobCalMin;

            int32_t delta = targetTicks - posTicks;
            if (delta == 0) {
              moving = false;
              stepsRemaining = 0;
              return;
            }

            dirPositive = (delta > 0);
            stepsRemaining = (uint32_t)abs(delta) * (uint32_t)cfg::STEPS_PER_TICK;
        }

        // ProteÃ§Ã£o universal do Endstop: nÃ£o permite mover para "baixo" (direÃ§Ã£o negativa) se jÃ¡ estiver acionado.
        if (g_homeStable && !dirPositive) {
            Serial.println("[MOTOR] Bloqueado: Endstop ativo.");
            requestStop();
            // ForÃ§a a posiÃ§Ã£o para o mÃ­nimo calibrado para evitar dessincronizaÃ§Ã£o
            if (g_calState == CalState::Idle) {
                posTicks = g_knobCalMin;
                targetTicks = posTicks;
                g_knobTicks = posTicks - g_knobCalMin; // Atualiza o g_knobTicks
                knobRecalcLevel(); // Atualiza o level
            }
            return;
        }

        logPrefix("[STEPPER]");
        Serial.print("tgtAbs="); Serial.print(targetTicks);
        Serial.print(" dir+?="); Serial.print(dirPositive?1:0);
        Serial.print(" steps="); Serial.println(stepsRemaining);

        bool physicalDirIsPositive = dirPositive;
        if (cfg::STEPPER_INVERT_DIR) {
            physicalDirIsPositive = !physicalDirIsPositive;
        }
        digitalWrite(cfg::DIR_PIN, physicalDirIsPositive ? HIGH : LOW);
        setWake(true);
        setEnable(true);
        holdDisableAtMs = 0;

        moving = true;
        nextStepUs = micros();
      }

      void requestStop() {
        if (!moving) return;
        stepsRemaining = 0;
        moving = false;
        targetTicks = posTicks; // Sincroniza o alvo com a posiÃ§Ã£o atual

        if (cfg::STEPPER_HOLD_MS > 0) {
            holdDisableAtMs = millis() + cfg::STEPPER_HOLD_MS;
        } else {
            setEnable(false);
        }
      }

      void requestTargetLevel(uint8_t level0_100) {
        if (!enabled) return;
        int32_t targetAbs = levelToAbsTicks(level0_100);
        int32_t relTarget = targetAbs - g_knobCalMin;
        int32_t relCurrent = posTicks - g_knobCalMin;
        // Se o comando pedir mudanÃ‡ÃµÃ‡Å“a mas arredondar para o mesmo tick, force 1 tick na direÃ‡ÃµÃ‡Å“ desejada
        if ((level0_100 != g_resLevel) && (relTarget == relCurrent)) {
          relTarget += (level0_100 > g_resLevel) ? -1 : 1;
        }
        relTarget = clampi((int)relTarget, 0, (int)g_knobTicksMax);
        requestTargetTicks(relTarget);
      }

      void update() {
        if (!enabled || !moving) return;

        const uint32_t nowUs = micros();
        if ((int32_t)(nowUs - nextStepUs) < 0) return;

        digitalWrite(cfg::STEP_PIN, HIGH);
        delayMicroseconds(cfg::STEP_PULSE_US);
        digitalWrite(cfg::STEP_PIN, LOW);
        g_dbgStepperPulses++;
        g_motorDirLast = dirPositive ? 1 : -1;
        g_motorTurns += (dirPositive ? 1.0f : -1.0f) / (float)cfg::MOTOR_STEPS_PER_REV;

        nextStepUs = nowUs + cfg::STEP_GAP_US;

        if (stepsRemaining > 0) {
            stepsRemaining--;
            // LÃ³gica de malha aberta: atualiza a posiÃ§Ã£o estimada baseado nos passos enviados
            if ((stepsRemaining > 0) && (stepsRemaining % cfg::STEPS_PER_TICK == 0)) {
                posTicks += (dirPositive ? 1 : -1);
                // atualiza nÃ­vel "ao vivo" (sem persistir)
                int32_t rel = posTicks - g_knobCalMin;
                rel = clampi(rel, 0, (int)g_knobTicksMax);
                g_knobTicks = rel;
                knobRecalcLevel();
            }
        }

        if (stepsRemaining == 0) {
          // Malha aberta: ao final do movimento, assume que a posiÃ§Ã£o Ã© o alvo.
          if (targetTicks < 90000 && targetTicks > -90000) {
            posTicks = targetTicks;
            commitAbsTicks(posTicks); // Commita o estado (g_knobTicks, g_resLevel)
          }
          moving = false;

          // segura habilitado por um tempo (carga pesada)
          if (cfg::STEPPER_HOLD_MS > 0) {
            holdDisableAtMs = millis() + cfg::STEPPER_HOLD_MS;
          } else {
            setEnable(false);
          }
        }
      }

      void serviceHold() {
        if (!enabled) return;
        if (enState && !moving && holdDisableAtMs != 0 && cfg::STEPPER_HOLD_MS > 0) {
          const uint32_t nowMs = millis();
          if ((int32_t)(nowMs - holdDisableAtMs) >= 0) {
            setEnable(false);
            holdDisableAtMs = 0;
          }
        }
      }
    };

    static StepperCtrl g_stepper;

    // ======================================================
    // ISR Wheel / Crank
    // ======================================================
    void IRAM_ATTR onWheelPulse() {
      const uint32_t nowUs = micros();
      const uint32_t nowMs = millis();

      if (nowUs - g_wheel_lastIsrUs < cfg::WHEEL_DEBOUNCE_US) return;
      g_wheel_lastIsrUs = nowUs;

      if (g_wheel_lastAcceptedMs != 0 && (nowMs - g_wheel_lastAcceptedMs) < cfg::WHEEL_MIN_GAP_MS) return;

      const uint32_t minPeriodUs = minPeriodUsFromMaxRpm(cfg::WHEEL_MAX_RPM_VALID * cfg::WHEEL_PULSES_PER_REV);
      if (g_wheel_lastPulseUs != 0) {
        const uint32_t periodUs = nowUs - g_wheel_lastPulseUs;
        if (periodUs < minPeriodUs) return;
      }

      g_wheel_prevPulseUs = g_wheel_lastPulseUs;
      g_wheel_lastPulseUs = nowUs;
      g_wheel_lastPulseMs = nowMs;
      g_wheel_lastAcceptedMs = nowMs;

      g_wheelRevs++;
      g_wheelEventTime = time1024_from_ms(nowMs);
    }

    void IRAM_ATTR onCrankPulse() {
      const uint32_t nowUs = micros();
      const uint32_t nowMs = millis();

      if (nowUs - g_crank_lastIsrUs < cfg::CRANK_DEBOUNCE_US) return;
      g_crank_lastIsrUs = nowUs;

      if (g_crank_lastAcceptedMs != 0 && (nowMs - g_crank_lastAcceptedMs) < cfg::CRANK_MIN_GAP_MS) return;

      const uint32_t minPeriodUs = minPeriodUsFromMaxRpm(cfg::CRANK_MAX_RPM_VALID * cfg::CRANK_PULSES_PER_REV);
      if (g_crank_lastPulseUs != 0) {
        const uint32_t periodUs = nowUs - g_crank_lastPulseUs;
        if (periodUs < minPeriodUs) return;
      }

      g_crank_prevPulseUs = g_crank_lastPulseUs;
      g_crank_lastPulseUs = nowUs;
      g_crank_lastPulseMs = nowMs;
  g_crank_lastAcceptedMs = nowMs;

  g_crankRevs++;
  g_crankEventTime = time1024_from_ms(nowMs);
}

// ======================================================
// SENSORS: snapshot helper (copia seguro + calcula RPM)
// ======================================================
static MotionSample captureMotion(uint32_t nowMs) {
  MotionSample m;
  uint32_t wPrevUs, wLastUs, wLastMs;
  uint32_t cPrevUs, cLastUs, cLastMs;

  noInterrupts();
  wPrevUs          = g_wheel_prevPulseUs;
  wLastUs          = g_wheel_lastPulseUs;
  wLastMs          = g_wheel_lastPulseMs;
  m.wheelRevs      = g_wheelRevs;
  m.wheelEventTime = g_wheelEventTime;

  cPrevUs          = g_crank_prevPulseUs;
  cLastUs          = g_crank_lastPulseUs;
  cLastMs          = g_crank_lastPulseMs;
  m.crankRevs      = g_crankRevs;
  m.crankEventTime = g_crankEventTime;
  interrupts();

  m.wheelMoving = isMoving(nowMs, wLastMs);
  m.crankMoving = isMoving(nowMs, cLastMs);

  m.wheelRpm = m.wheelMoving ? (calcRpmFromPulses(wPrevUs, wLastUs) / (float)cfg::WHEEL_PULSES_PER_REV) : 0.0f;
  m.crankRpm = m.crankMoving ? (calcRpmFromPulses(cPrevUs, cLastUs) / (float)cfg::CRANK_PULSES_PER_REV) : 0.0f;

  m.wheelLastMs = wLastMs;
  m.crankLastMs = cLastMs;
  return m;
}

// ======================================================
// KNOB helpers
// ======================================================
static inline void knobRecalcLevel() {
      if (g_knobTicksMax <= 0) g_knobTicksMax = 1; // Evita divisÃ£o por zero
      g_knobTicks = clampi((int)g_knobTicks, 0, (int)g_knobTicksMax);
      const int32_t lvl = (g_knobTicksMax > 0) ? (((g_knobTicksMax - g_knobTicks) * 100 + (g_knobTicksMax / 2)) / g_knobTicksMax) : 100;
      g_resLevel = (uint8_t)clampi((int)lvl, 0, 100);
    }

static inline int32_t levelToAbsTicks(uint8_t level0_100) {
  level0_100 = (uint8_t)clampi((int)level0_100, 0, 100);
  const float ratio = (100.0f - (float)level0_100) / 100.0f;
  int32_t rel = (int32_t)lroundf(ratio * (float)g_knobTicksMax);
  rel = clampi((int)rel, 0, (int)g_knobTicksMax);
  return g_knobCalMin + rel;
}

// Converte inclinaÃ§Ã£o alvo e multiplicador em ticks relativos.
static void applyInclineTargetToStepper() {
  const float inclinePct = (float)g_targetIncline_x10 / 10.0f;
  const float mult = (float)g_inclineMultiplier_x10 / 10.0f;
  float steps = inclinePct * mult;
  // 0% = meio do range; +inclinaÃ§Ã£o => mais pesado (menos ticks)
  int32_t rel = (int32_t)lroundf(((float)g_knobTicksMax / 2.0f) - steps);
  rel = clampi((int)rel, 0, (int)g_knobTicksMax);
  if (g_calibrated) {
    g_stepper.requestTargetTicks(rel);
  }
}

static void setTargetIncline(int16_t incline_x10) {
  // Limita Ã  faixa tÃ­pica -20.0% .. 20.0%
  if (incline_x10 < -200) incline_x10 = -200;
  if (incline_x10 >  200) incline_x10 =  200;
  g_targetIncline_x10 = incline_x10;
  applyInclineTargetToStepper();
}

    static inline void knobApplyTicks(int deltaTicks, int8_t dir) {
      return; // Disabled: open-loop only
      if (deltaTicks == 0) return;
      g_stepper.posTicks += deltaTicks; // Atualiza a posiÃ§Ã£o absoluta do motor
      g_knobTicks = g_stepper.posTicks - g_knobCalMin; // Atualiza a posiÃ§Ã£o relativa do knob
      g_knobDir = dir;
      knobRecalcLevel();
      g_knobDirty = true;
      g_knobDirtySinceMs = millis();
    }

    static inline void knobResetToZero() {
      g_stepper.posTicks = 0; // O sensor de HOME define a posiÃ§Ã£o absoluta como 0
      g_knobTicks = g_stepper.posTicks - g_knobCalMin;
      g_knobDir = 0;
      knobRecalcLevel();
      g_knobDirty = true;
      g_knobDirtySinceMs = millis();
    }

    static void potLoadCalibration() {
      g_prefsPot.begin(cfg::POT_PREF_NS, false);
      g_potCalibrated = g_prefsPot.getBool("ok", false);
      g_potCalLo = g_prefsPot.getShort("lo", cfg::POT_RAW_MIN);
      g_potCalHi = g_prefsPot.getShort("hi", cfg::POT_RAW_MAX);
      if (g_potCalHi <= g_potCalLo) {
        g_potCalibrated = false;
        g_potCalLo = cfg::POT_RAW_MIN;
        g_potCalHi = cfg::POT_RAW_MAX;
      }
      g_potCalState = g_potCalibrated ? PotCalState::Done : PotCalState::WaitMin;
    }

    static void potSaveCalibration(int lo, int hi) {
      g_prefsPot.putBool("ok", true);
      g_prefsPot.putShort("lo", (int16_t)lo);
      g_prefsPot.putShort("hi", (int16_t)hi);
      g_potCalibrated = true;
      g_potCalLo = lo;
      g_potCalHi = hi;
      g_potCalState = PotCalState::Done;
      g_potControlActive = true;
    }

    static bool knobDebounceUpdate(KnobDebouncer &d, bool rawActive, uint32_t nowUs, uint32_t stableUs, bool &becameActivePulse) {
      becameActivePulse = false;

      if (rawActive != d.rawLast) {
        d.rawLast = rawActive;
        d.rawChangeUs = nowUs;
        return false;
      }

      if ((uint32_t)(nowUs - d.rawChangeUs) < stableUs) return false;
      if (rawActive == d.stable) return false;

      const bool prevStable = d.stable;
      d.stable = rawActive;

      if (prevStable && !d.stable) {
        d.armed = true;
      }

      if (!prevStable && d.stable) {
        const bool gapOk = (d.lastPulseUs == 0) || ((uint32_t)(nowUs - d.lastPulseUs) >= cfg::KNOB_PULSE_MIN_GAP_US);
        if (d.armed && gapOk) {
          d.armed = false;
          d.lastPulseUs = nowUs;
          becameActivePulse = true;
        }
      }

      return true;
    }

    static void knobPollUpdate() {
      return; // Disabled: open-loop only
      const uint32_t nowUs = micros();
      if ((int32_t)(nowUs - g_kNextSampleUs) < 0) return;
      g_kNextSampleUs = nowUs + cfg::KNOB_SAMPLE_US;

      bool aActive = pinIsActiveRaw(digitalRead(cfg::KNOB_A_PIN));
      bool bActive = pinIsActiveRaw(digitalRead(cfg::KNOB_B_PIN));

      if (cfg::KNOB_SWAP_AB) {
        bool t = aActive; aActive = bActive; bActive = t;
      }

      bool aPulse = false, bPulse = false;
      bool aChanged = knobDebounceUpdate(g_kA, aActive, nowUs, cfg::KNOB_STABLE_US, aPulse);
      bool bChanged = knobDebounceUpdate(g_kB, bActive, nowUs, cfg::KNOB_STABLE_US, bPulse);

      if (aPulse) g_dbgApulse++;
      if (bPulse) g_dbgBpulse++;
      if (!aChanged && !bChanged) return;

      uint8_t state = (g_kA.stable ? 0x01 : 0x00) | (g_kB.stable ? 0x02 : 0x00);
      if (state == g_knobState) return;

      uint8_t transition = (g_knobState << 2) | state;
      int8_t dir = 0;
      switch (transition) {
        case 0b0001: case 0b0111: case 0b1110: case 0b1000: dir = +1; break;
        case 0b0010: case 0b0100: case 0b1101: case 0b1011: dir = -1; break;
        default:
          g_dbgReset++;
          return;
      }

      if (cfg::KNOB_INVERT_DIR) dir = (int8_t)-dir;

      if (g_knobLastStepUs != 0 && (uint32_t)(nowUs - g_knobLastStepUs) < cfg::KNOB_PULSE_MIN_GAP_US) {
        return;
      }

      g_knobLastStepUs = nowUs;
      g_knobState = state;

      knobApplyTicks((int)dir, dir);
      g_dbgSteps++;
    }

    static void knobPollHomeSensor(uint32_t nowMs) {
      bool raw = digitalRead(cfg::HOME_PIN);
      bool active = cfg::HOME_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);

      if (active != g_homeLast) {
        g_homeLast = active;
        g_homeChangeMs = nowMs;
        return;
      }

      if ((uint32_t)(nowMs - g_homeChangeMs) < cfg::HOME_STABLE_MS) return;
      if (active == g_homeStable) return;

      g_homeStable = active;
      if (active) {
        if (g_calState == CalState::DescendToLimit) {
            g_stepper.requestStop(); // Para o motor
            g_calBottomTicks = g_stepper.posTicks;
            delay(200); // Pequena pausa para estabilizar
            g_calState = CalState::AscendFromLimit;
            g_stepper.requestTargetTicks(99999); // ComeÃ§a a subir
            Serial.print("[CAL] Fundo no switch em "); Serial.print(g_calBottomTicks);
            Serial.println(". Subindo. Clique para marcar o topo.");
        } else if (g_calState == CalState::Idle) {
            // Ancora a posiÃ§Ã£o absoluta para o mÃ­nimo calibrado
            commitAbsTicks(g_knobCalMin);
            Serial.println("[HOME] acionou: absTicks = calMin (ancora)");
        }
      }
    }

    static void commitAbsTicks(int32_t absTicks) {
      g_stepper.posTicks = absTicks;

      int32_t rel = absTicks - g_knobCalMin;
      rel = clampi(rel, 0, (int)g_knobTicksMax);

      g_knobTicks = rel;
      knobRecalcLevel(); // atualiza g_resLevel (100 pesado, 0 leve)

      g_knobDirty = true;
      g_knobDirtySinceMs = millis();
    }

    static void potPollControl(uint32_t nowMs) {
      if (!g_potControlActive) return; // SÃ³ controla via potenciÃ´metro apÃ³s calibrar tudo na sessÃ£o atual
      if ((int32_t)(nowMs - g_potNextReadMs) < 0) return;
      g_potNextReadMs = nowMs + cfg::POT_SAMPLE_MS;

      g_potRawValue = analogRead(cfg::POT_PIN);
      const int lo = g_potCalLo;
      const int hi = g_potCalHi;
      if (hi <= lo) return;

      int clamped = g_potRawValue;
      if (clamped < lo) clamped = lo;
      if (clamped > hi) clamped = hi;

      const float span = (float)(hi - lo);
      const float ratio = 1.0f - ((float)(clamped - lo) / span);
      g_potTargetTicksRel = (int32_t)lroundf(ratio * (float)g_knobTicksMax); // target relativo
      g_potTargetTicksRel = clampi((int)g_potTargetTicksRel, 0, (int)g_knobTicksMax);

      if (g_potLastTargetTicks >= 0) {
        if (abs(g_potTargetTicksRel - g_potLastTargetTicks) < cfg::POT_TICK_DEADBAND) return;
      }

      g_potLastTargetTicks = g_potTargetTicksRel;
      g_stepper.requestTargetTicks(g_potTargetTicksRel);
    }

    static void handleCalibrationAndResetButton(uint32_t nowMs) {
      if (!cfg::ENABLE_RESET_BTN) return;

      bool raw = digitalRead(cfg::RESET_BTN_PIN);
      bool active = cfg::RESET_BTN_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);

      // Debounce
      if (active != g_resetBtnLast) {
        g_resetBtnLast = active;
        g_resetBtnChangeMs = nowMs;
        return;
      }
      if ((nowMs - g_resetBtnChangeMs) < cfg::RESET_BTN_STABLE_MS) {
        return;
      }

      // Verifica mudanÃ§a de estado estÃ¡vel (pressionado/liberado)
      if (active != g_resetBtnStable) {
        g_resetBtnStable = active;
        if (g_resetBtnStable) { // BotÃ£o foi pressionado
          g_resetBtnPressedAtMs = nowMs;
        } else { // BotÃ£o foi liberado (clique curto)
          if (g_resetBtnPressedAtMs > 0) { // Foi um clique vÃ¡lido (nÃ£o um clique longo jÃ¡ tratado)
            
            // --- DetecÃ§Ã£o de Double-Click ---
            if ((nowMs - g_lastClickMs) < 400) { // Janela de 400ms para double-click
                g_lastClickMs = 0; // Consome o evento de double-click
                Serial.println("[BTN] Double-click: Parada de emergencia!");
                g_stepper.requestStop();

                // Aborta qualquer calibraÃ§Ã£o em andamento
                if (g_calState != CalState::Idle) {
                    g_calState = CalState::Idle;
                    g_readySaveTimeoutMs = 0;
                    Serial.println("[CAL] Calibracao do Knob abortada.");
                }
                if (g_potCalState != PotCalState::Done) {
                    g_potCalState = PotCalState::Done;
                    g_potControlActive = g_potCalibrated; // SÃ³ reativa se jÃ¡ estava calibrado antes
                    Serial.println("[POT-CAL] Calibracao do Potenciometro abortada.");
                }
            } else {
              // --- LÃ³gica de Single-Click ---
              g_lastClickMs = nowMs;

              if (g_calState == CalState::Idle) {
                Serial.println("[MOTOR] Movendo para a posicao 0% (solto).");
                g_stepper.requestTargetTicks(g_knobTicksMax); // Move para o tick relativo maximo (0% resistencia)
              } else if (g_calState == CalState::AscendFromLimit) {
                g_stepper.requestStop(); // Para o motor
                g_calTopTicks = g_stepper.posTicks;
                g_calState = CalState::ReadySave;
                g_readySaveTimeoutMs = nowMs + 5000; // Agenda o salvamento automÃ¡tico
                Serial.print("[CAL] Topo em "); Serial.print(g_calTopTicks);
                Serial.println(". Aguarde 5s para salvar ou clique para reiniciar.");
              } else if (g_calState == CalState::ReadySave) {
                // Reinicia a calibraÃ§Ã£o se o usuÃ¡rio clicar dentro da janela de 5s
                g_readySaveTimeoutMs = 0; // Cancela o salvamento automÃ¡tico
                g_stepper.posTicks = 0; // Reseta a referÃªncia de posiÃ§Ã£o para a calibraÃ§Ã£o
                g_stepper.targetTicks = 0;
                g_calState = CalState::DescendToLimit;
                g_calTopTicks = INVALID_CAL_TICK; g_calBottomTicks = INVALID_CAL_TICK;
                g_stepper.requestTargetTicks(-99999); // Move para baixo
                Serial.println("[CAL] Reiniciando... descendo para o switch.");
              }
            }
          }
          g_resetBtnPressedAtMs = 0;
        }
      }

      // Verifica clique longo (5s) - apenas para INICIAR a calibraÃ§Ã£o
      if (g_resetBtnStable && g_resetBtnPressedAtMs > 0 && (nowMs - g_resetBtnPressedAtMs >= 5000)) {
        g_resetBtnPressedAtMs = 0; // Consome o clique longo para nÃ£o repetir

        if (g_calState == CalState::Idle) {
          g_stepper.posTicks = 0; // Reseta a referÃªncia de posiÃ§Ã£o para a calibraÃ§Ã£o
          g_stepper.targetTicks = 0;
          g_calState = CalState::DescendToLimit;
          g_calTopTicks = INVALID_CAL_TICK; g_calBottomTicks = INVALID_CAL_TICK;
          g_stepper.requestTargetTicks(-99999); // Move para baixo
          Serial.println("[CAL] Iniciando... descendo para o switch.");
        }
      }

      // Verifica timeout para salvamento automÃ¡tico
      if (g_calState == CalState::ReadySave && g_readySaveTimeoutMs > 0 && nowMs >= g_readySaveTimeoutMs) {
        g_readySaveTimeoutMs = 0; // Consome o timeout

        if (g_calTopTicks != INVALID_CAL_TICK && g_calBottomTicks != INVALID_CAL_TICK) {
          g_knobCalMin = min(g_calBottomTicks, g_calTopTicks);
          g_knobCalMax = max(g_calBottomTicks, g_calTopTicks);
          g_knobTicksMax = std::max<int32_t>(1, g_knobCalMax - g_knobCalMin);
          g_prefs.putInt("calMin", g_knobCalMin);
          g_prefs.putInt("calMax", g_knobCalMax);
          g_prefs.putUChar("calVersion", CAL_VERSION);
          g_prefs.putFloat("powerKBase", g_powerK_crank);
          g_calVersion = CAL_VERSION;
          g_calibrated = true;
          commitAbsTicks(g_stepper.posTicks);
          Serial.print("\n[MOTOR-CAL] Salvo! Range: "); Serial.print(g_knobTicksMax);
          Serial.print(" ticks (abs "); Serial.print(g_knobCalMin); Serial.print(" a "); Serial.print(g_knobCalMax); Serial.println(")");

          if (cfg::ENABLE_POT_CONTROL) {
              g_potCalState = PotCalState::WaitMax; // Inicia com MAX
              g_potCalibrated = false;
              Serial.println("\n[POT-CAL] Iniciando calibracao do potenciometro...");
              Serial.println("[POT-CAL] 1. Gire para a posicao MAXIMA e clique no botao.");
          }
          // Move para a posiÃ§Ã£o mais frouxa (topo manual) apÃ³s salvar.
          // int32_t targetTicksAfterCal = (g_calTopTicks > g_calBottomTicks) ? g_knobTicksMax : 0;
          // g_stepper.requestTargetTicks(targetTicksAfterCal);
        } else {
          Serial.println("[CAL] Erro ao salvar, limites invalidos.");
          g_calibrated = false;
        }
        g_calState = CalState::Idle;
      }
    }

    // ======================================================
    // BLE
    // ======================================================
    static BLECharacteristic *g_cscMeasurement = nullptr;
    static BLECharacteristic *g_cscFeature     = nullptr;
    static BLECharacteristic *g_cscLocation    = nullptr;
    static BLECharacteristic *g_scControlPoint = nullptr;

    static BLECharacteristic *g_resLevelChar   = nullptr;
    static BLECharacteristic *g_resTargetChar  = nullptr;

    static BLECharacteristic *g_cpsMeasurement = nullptr;
    static BLECharacteristic *g_cpsFeature     = nullptr;

    static volatile bool g_connected = false;
    class ServerCallbacks : public BLEServerCallbacks {
      void onConnect(BLEServer* pServer) override {
        g_connected = true;
    #if LOG_BLE_CONN
        Serial.println("\n[BLE] Client Connected");
    #endif
      }
      void onDisconnect(BLEServer* pServer) override {
        g_connected = false;
        g_ftmsControlGranted = false; // Desconceder controle
        g_ergEnabled = false;         // Desabilitar ERG
        g_ftmsMode = FtmsMode::None;
#if LOG_BLE_CONN
        Serial.println("[BLE] Client Disconnected");
#endif
        BLEDevice::getAdvertising()->start();
        g_cccdFtms2AD2 = false;
        g_cccdFtms2ADA = false;
        g_cccdCps2A63  = false;
        g_ftmsRideStarted = false;
        g_ftmsSimPrimed = false;
      }
    };

    class SCControlPointCallbacks : public BLECharacteristicCallbacks {
      void onWrite(BLECharacteristic* c) override {
        uint8_t* p = c->getData();
        size_t n = c->getLength();
    #if LOG_SC_RX
        logPrefix("CSC-CP RX");
        dumpHexBuf2(p, n);
    #endif
        uint8_t reqOp = (n > 0) ? p[0] : 0x00;
        uint8_t resp[3] = { 0x10, reqOp, 0x02 }; // Op Code Not Supported
        c->setValue(resp, sizeof(resp));
        c->indicate();
      }
    };

    static void ftmsSendResponse(uint8_t reqOp, uint8_t result) {
      if (!g_ftmsCtrlPt) return;
      uint8_t resp[3] = { 0x80, reqOp, result };

    #if LOG_FTMS_RX // Reutilizando a flag de RX para o log de TX da resposta
      logPrefix("FTMS TX");
      dumpHexBuf2(resp, sizeof(resp));
    #endif

      g_ftmsCtrlPt->setValue(resp, sizeof(resp));
      g_ftmsCtrlPt->indicate();
    }

    static void ftmsNotifyStatus(uint8_t opcode, const uint8_t* payload = nullptr, size_t len = 0) {
      if (!g_ftmsStatus || !g_connected || !g_cccdFtms2ADA) return;
      uint8_t buf[10];
      size_t idx = 0;
      buf[idx++] = opcode;
      if (payload != nullptr && len > 0) {
        const size_t copyLen = (len > sizeof(buf) - 1) ? (sizeof(buf) - 1) : len;
        memcpy(&buf[idx], payload, copyLen);
        idx += copyLen;
      }
      g_ftmsStatus->setValue(buf, idx);
      g_ftmsStatus->notify();
    }

    // Snapshot rapido do estado FTMS para debug de controle
    static void logFtmsSnapshot(const char* label) {
      logPrefix("[FTMS]");
      Serial.print(label);
      Serial.print(" mode=");
      Serial.print((uint8_t)g_ftmsMode, HEX);
      Serial.print(" ctrl=");
      Serial.print(g_ftmsControlGranted ? 1 : 0);
      Serial.print(" erg=");
      Serial.print(g_ergEnabled ? 1 : 0);
      Serial.print(" lvl=");
      Serial.print((int)g_resLevel);
      Serial.print(" ticks=");
      Serial.print((int)g_knobTicks);
      Serial.print("/");
      Serial.println((int)g_knobTicksMax);
    }

class FtmsCtrlPointCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    const uint8_t* p = c->getData();
    size_t n = c->getLength();

    logPrefix("FTMS RX");
    dumpHexBuf2(p, n);
    // Log consolidado para telemetria de comunicaÃ§Ã£o
    Serial.print("[COMM RX FTMS] len="); Serial.print((unsigned)n);
    Serial.print(" op=0x"); Serial.print(n > 0 ? p[0] : 0, HEX);
    Serial.print(" grant="); Serial.println(g_ftmsControlGranted ? 1 : 0);

        if (n < 1) {
          ftmsSendResponse(0x00, 0x03); // Invalid Parameter
          return;
        }

        const uint8_t op = p[0];
        logPrefix("[FTMS]");
        Serial.print("OpCode=0x"); Serial.print(op, HEX);
        Serial.print(" controlGranted="); Serial.println(g_ftmsControlGranted ? 1 : 0);

        // Alguns clientes (Zwift em free ride, por exemplo) nÃâ€ o enviam Request Control (0x00)
        // antes de mandar outros comandos. Sem o grant, todos os opcodes abaixo eram
        // recusados e o knob sÃâ€  comeÃ“ÃŸava a responder depois que o app iniciava um workout
        // e finalmente fazia o Request Control. Para alinhar com o comportamento do
        // SmartSpin2k, concedemos controle automaticamente no primeiro opcode vâ€¡lido.
        if (!g_ftmsControlGranted && op != 0x00) {
          g_ftmsControlGranted = true;
          logPrefix("[FTMS]");
          Serial.println("Auto-granting control (implicit RequestControl)");
        }

        switch (op) {
          case 0x00: { // Request Control
            g_ftmsControlGranted = true;
            g_ergEnabled = false;
            g_ftmsMode = FtmsMode::None;
            g_ftmsRideStarted = false;
            g_ftmsSimPrimed = false;
            ftmsSendResponse(op, 0x01);
            logFtmsSnapshot("ReqCtrl");
            break;
          }

          case 0x01: { // Reset
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            g_ergEnabled = false;
            g_ergTargetWatts = 0;
            g_ergIntegral = 0;
            g_ftmsMode = FtmsMode::None;
            g_ftmsRideStarted = false;
            g_ftmsSimPrimed = false;
            g_stepper.requestStop();
            if (g_calibrated) {
              g_stepper.requestTargetLevel(0);
            }
            ftmsSendResponse(op, 0x01);
            uint8_t statusStop[2] = { 0x02, 0x01 }; // Stopped by user
            ftmsNotifyStatus(statusStop[0], &statusStop[1], 1);
            logFtmsSnapshot("Reset");
            break;
          }

          case 0x03: { // Set Target Inclination (0.1% units)
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            if (n < 3) { ftmsSendResponse(op, 0x03); break; }

            g_ergEnabled = false;
            g_ftmsMode = FtmsMode::TargetInclination;
            int16_t grade_x10 = (int16_t)(p[1] | (p[2] << 8));
            setTargetIncline(grade_x10);

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x03 grade="); Serial.print((float)grade_x10 / 10.0f, 1);
            Serial.print(" tgtInc_x10="); Serial.println((int)g_targetIncline_x10);

            ftmsSendResponse(op, 0x01);
            uint8_t statusIncl[2] = { (uint8_t)(grade_x10 & 0xFF), (uint8_t)((grade_x10 >> 8) & 0xFF) };
            ftmsNotifyStatus(0x06, statusIncl, sizeof(statusIncl)); // TargetInclineChanged
            logFtmsSnapshot("SetIncline");
            break;
          }

          case 0x04: { // Set Target Resistance Level
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            if (n < 3) { ftmsSendResponse(op, 0x03); break; }

            int16_t raw = (int16_t)(p[1] | (p[2] << 8));
            if (raw < 0 || raw > 1000) { ftmsSendResponse(op, 0x03); break; }

            uint8_t targetLevel = (uint8_t)clampi((int)lroundf((float)raw / 10.0f), 0, 100);
            g_ergEnabled = false;
            g_ftmsMode = FtmsMode::TargetResistance;

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x04 raw_x10="); Serial.print(raw);
            Serial.print(" targetLevel="); Serial.println((int)targetLevel);

            g_stepper.requestTargetLevel(targetLevel);
            ftmsSendResponse(op, 0x01);
            uint8_t statusRes[2] = { (uint8_t)(raw & 0xFF), (uint8_t)((raw >> 8) & 0xFF) };
            ftmsNotifyStatus(0x07, statusRes, sizeof(statusRes)); // TargetResistanceLevelChanged
            logFtmsSnapshot("SetRes");
            break;
          }

          case 0x05: { // Set Target Power (ERG)
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (n < 3) { ftmsSendResponse(op, 0x03); break; }
            int16_t target = (int16_t)(p[1] | (p[2] << 8));
            if (target < 50 || target > 800) { ftmsSendResponse(op, 0x03); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }

            g_ergEnabled = true;
            g_ftmsMode = FtmsMode::TargetPower;
            g_ergTargetWatts = target;
            g_ergIntegral = 0;

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x05 ergTarget="); Serial.println(target);

            ftmsSendResponse(op, 0x01);
            uint8_t statusPower[2] = { (uint8_t)(target & 0xFF), (uint8_t)((target >> 8) & 0xFF) };
            ftmsNotifyStatus(0x08, statusPower, sizeof(statusPower)); // TargetPowerChanged
            logFtmsSnapshot("SetPower");
            break;
          }

          case 0x07: { // Start/Resume
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            ftmsSendResponse(op, 0x01);
            g_ftmsRideStarted = true;
            // 0x04 = Started or Resumed by the User (Fitness Machine Status)
            ftmsNotifyStatus(0x04);
            logFtmsSnapshot("Start/Resume");
            break;
          }

          case 0x08: { // Stop/Pause
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            g_ergEnabled = false;
            g_ftmsMode = FtmsMode::None;
            g_ftmsRideStarted = false;
            g_ftmsSimPrimed = false;
            g_stepper.requestStop();
            ftmsSendResponse(op, 0x01);
            // 0x02 = Stopped or Paused by the User, control info 0x01 = Stop
            uint8_t statusStop[2] = { 0x02, 0x01 };
            ftmsNotifyStatus(statusStop[0], &statusStop[1], 1);
            logFtmsSnapshot("Stop/Pause");
            break;
          }

          case 0x11: { // Set Indoor Bike Simulation Parameters
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            if (n < 7) { ftmsSendResponse(op, 0x03); break; }

            g_ergEnabled = false;
            g_ftmsMode = FtmsMode::IndoorBikeSimulation;
            int16_t grade_x100 = (int16_t)(p[1] | (p[2] << 8));
            float grade = (float)grade_x100 / 100.0f;
            int16_t grade_x10 = (int16_t)lroundf(grade * 10.0f);
            int16_t wind_x100 = (int16_t)(p[3] | (p[4] << 8));
            int8_t rolling = (int8_t)p[5];
            int8_t windRes = (int8_t)p[6];

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x11 grade="); Serial.print(grade, 2);
            Serial.print(" tgtInc_x10="); Serial.println((int)grade_x10);
            logPrefix("FTMS SIM");
            Serial.print("wind_mps_x100="); Serial.print(wind_x100);
            Serial.print(" rollCoeff="); Serial.print((int)rolling);
            Serial.print(" windCoeff="); Serial.println((int)windRes);

            // Alguns apps enviam um pacote placeholder todo zerado no comeÃ§o; ignore apenas esse caso.
            const bool allZeroPlaceholder = (grade_x100 == 0 && wind_x100 == 0 && rolling == 0 && windRes == 0);
            const bool ignorePlaceholder = allZeroPlaceholder && !g_ftmsRideStarted && !g_ftmsSimPrimed;
            if (ignorePlaceholder) {
              logPrefix("[FTMS]");
              Serial.println("Sim params all zero (pre-start) -> ignoring placeholder");
              ftmsSendResponse(op, 0x01);
              logFtmsSnapshot("SimAllZeroIgnored");
            } else {
              if (!allZeroPlaceholder) {
                g_ftmsSimPrimed = true;
              }
              setTargetIncline(grade_x10);
              ftmsSendResponse(op, 0x01);
              uint8_t st[6] = { (uint8_t)(grade_x100 & 0xFF), (uint8_t)((grade_x100 >> 8) & 0xFF), (uint8_t)(wind_x100 & 0xFF), (uint8_t)((wind_x100 >> 8) & 0xFF), (uint8_t)rolling, (uint8_t)windRes };
              ftmsNotifyStatus(0x12, st, sizeof(st)); // IndoorBikeSimulationParametersChanged
              logFtmsSnapshot("SimParams");
            }
            break;
          }

          default:
            ftmsSendResponse(op, 0x02);
            break;
        }
      }
    };
    class ResTargetCallbacks : public BLECharacteristicCallbacks {
      void onWrite(BLECharacteristic* c) override {
        uint8_t* p = c->getData();
        size_t n = c->getLength();
#if LOG_RES_RX
        logPrefix("RES RX");
        dumpHexBuf2(p, n);
    #endif
        if (n < 1) return;

        uint8_t tgt = p[0];
        tgt = (uint8_t)clampi(tgt, 0, 100);

        // pede movimentaÃ§Ã£o
        g_stepper.requestTargetLevel(tgt);

    #if LOG_RES_RX
        logPrefix("RES");
        Serial.print("Target level = ");
        Serial.println((int)tgt);
    #endif
      }
    };

class Ss2kCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    const uint8_t* p = c->getData();
    size_t n = c->getLength();
    if (n < 2) return;

    const uint8_t op = p[0];
    const uint8_t var = p[1];
    auto respond = [&](bool ok, int16_t value = 0) {
      uint8_t resp[4];
      resp[0] = ok ? 0x80 : 0xFF;
      resp[1] = var;
      resp[2] = (uint8_t)(value & 0xFF);
      resp[3] = (uint8_t)((value >> 8) & 0xFF);
      c->setValue(resp, sizeof(resp));
      if (g_connected && g_cccdSs2k) {
        c->notify();
      }
    };

    if (op == 0x01) { // read
      switch (var) {
        case 0x02: // incline
          respond(true, g_targetIncline_x10);
          return;
        case 0x0B: // incline multiplier
          respond(true, g_inclineMultiplier_x10);
          return;
        default:
          respond(false);
          return;
      }
    }

    if (op != 0x02) { // only read/write supported
      respond(false);
      return;
    }
    if (n < 4) { respond(false); return; }

    int16_t val = (int16_t)(p[2] | (p[3] << 8));
    switch (var) {
      case 0x02: { // incline
        setTargetIncline(val);
        respond(true, g_targetIncline_x10);
        break;
      }
      case 0x0B: { // multiplier (0.0 .. 10.0)
        if (val < 0) val = 0;
        if (val > 100) val = 100;
        g_inclineMultiplier_x10 = val;
        respond(true, g_inclineMultiplier_x10);
        break;
      }
      default:
        respond(false);
        break;
    }
  }

};

    static void setupBle() {
      const char* deviceName = cfg::DEVICE_NAME;
      BLEDevice::init(deviceName);
#if LOG_BLE_CONN
  Serial.print("[BLE] setMTU="); Serial.println(cfg::MTU_SIZE);
#endif
      BLEDevice::setMTU(std::max<uint16_t>(cfg::MTU_SIZE, 515));

      BLEServer *server = BLEDevice::createServer();
      server->setCallbacks(new ServerCallbacks());
      
      if (cfg::ENABLE_FTMS) {
        // ======================================================
        // PERFIL FTMS (TRAINER) - MODO EXCLUSIVO
        // ======================================================
        // --- ServiÃ§o FTMS ---
        BLEService* ftms = server->createService(FTMS_SERVICE_UUID);

        // 0x2ACC - Feature (8 bytes)
        g_ftmsFeature = ftms->createCharacteristic(FTMS_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
        uint32_t machineFeatures = 0x00000200 | 0x00000002 | 0x00000020 | 0x00000100 | 0x00000080 | 0x00000040; // Speed|Cadence|Power|Resistance|IndoorBikeSim|Incline
        uint32_t targetFeatures  = 0x00000002 | 0x00000004 | 0x00000008 | 0x00000010; // Target Inclination|Resistance|Power|IndoorBikeSimulationParams
        uint8_t feat[8];
        memcpy(&feat[0], &machineFeatures, 4);
        memcpy(&feat[4], &targetFeatures,  4);
        g_ftmsFeature->setValue(feat, sizeof(feat));

        // 0x2AD2 - Indoor Bike Data (Notify)
        g_indoorBikeData = ftms->createCharacteristic(INDOOR_BIKE_DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
        auto* d1 = new BLE2902();
        d1->setCallbacks(new CccdLoggerCallbacks("2AD2 IndoorBikeData"));
        g_indoorBikeData->addDescriptor(d1);

        // 0x2ADA - Fitness Machine Status (Notify)
        g_ftmsStatus = ftms->createCharacteristic(FITNESS_MACHINE_STATUS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
        auto* dStatus = new BLE2902();
        dStatus->setCallbacks(new CccdLoggerCallbacks("2ADA Status"));
        g_ftmsStatus->addDescriptor(dStatus);

        // 0x2AD9 - Control Point (Write, Indicate)
        g_ftmsCtrlPt = ftms->createCharacteristic(FTMS_CTRL_PT_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_INDICATE);
        auto* d2 = new BLE2902();
        d2->setCallbacks(new CccdLoggerCallbacks("2AD9 CtrlPoint"));
        g_ftmsCtrlPt->addDescriptor(d2);
        g_ftmsCtrlPt->setCallbacks(new FtmsCtrlPointCallbacks());

        // 0x2AD6 - Supported Resistance Level Range (Read)
        BLECharacteristic* resRange = ftms->createCharacteristic(SUPPORTED_RESISTANCE_RANGE_UUID, BLECharacteristic::PROPERTY_READ);
        int16_t minRes = 0;    // 0.0
        int16_t maxRes = 1000; // 100.0 (0.1 units)
        uint16_t stepRes = 10; // 1.0 (0.1 units)
        uint8_t resRangeVal[6];
        memcpy(&resRangeVal[0], &minRes, 2);
        memcpy(&resRangeVal[2], &maxRes, 2);
        memcpy(&resRangeVal[4], &stepRes, 2);
        resRange->setValue(resRangeVal, sizeof(resRangeVal));

        // 0x2AD8 - Supported Power Range (Read)
        BLECharacteristic* pwrRange = ftms->createCharacteristic(SUPPORTED_POWER_RANGE_UUID, BLECharacteristic::PROPERTY_READ);
        int16_t minPwr = 50;
        int16_t maxPwr = 800;
        uint16_t stepPwr = 5;
        uint8_t pwrRangeVal[6];
        memcpy(&pwrRangeVal[0], &minPwr, 2);
        memcpy(&pwrRangeVal[2], &maxPwr, 2);
        memcpy(&pwrRangeVal[4], &stepPwr, 2);
        pwrRange->setValue(pwrRangeVal, sizeof(pwrRangeVal));

        // 0x2AD5 - Supported Inclination Range (Read)
        g_ftmsInclRange = ftms->createCharacteristic(INCLINATION_RANGE_UUID, BLECharacteristic::PROPERTY_READ);
        int16_t incMin = -200; // -20.0% (0.1% units)
        int16_t incMax =  200; // +20.0%
        uint16_t incStep = 1; // 0.1% (0.1 units)
        uint8_t incRangeVal[6];
        memcpy(&incRangeVal[0], &incMin, 2);
        memcpy(&incRangeVal[2], &incMax, 2);
        memcpy(&incRangeVal[4], &incStep, 2);
        g_ftmsInclRange->setValue(incRangeVal, sizeof(incRangeVal));

        ftms->start();

    // --- ServiÃ§o CPS (recomendado mesmo em modo FTMS) ---
    if (cfg::ENABLE_CPS_SERVICE) {
      BLEService *cps = server->createService(CPS_SERVICE_UUID);

      uint32_t cpsFeat = 0;
      g_cpsFeature = cps->createCharacteristic(CPS_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
      g_cpsFeature->setValue((uint8_t*)&cpsFeat, sizeof(cpsFeat));

      g_cpsMeasurement = cps->createCharacteristic(CPS_MEAS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
      auto* d5 = new BLE2902();
      d5->setCallbacks(new CccdLoggerCallbacks("2A63 CPS Meas"));
      g_cpsMeasurement->addDescriptor(d5);

      cps->start();
    }

      } else {
        // ======================================================
        // PERFIL CSC (SENSOR) - MODO LEGADO
        // ======================================================
        // --- ServiÃ§o CSC ---
        BLEService *csc = server->createService(CSC_SERVICE_UUID);
        uint16_t featureFlags = 0x0003; // Wheel + Crank suportados
        g_cscFeature = csc->createCharacteristic(CSC_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
        g_cscFeature->setValue((uint8_t*)&featureFlags, sizeof(featureFlags));
        uint8_t location = 0x04; // Front Wheel (aprox.)
        g_cscLocation = csc->createCharacteristic(CSC_LOCATION_UUID, BLECharacteristic::PROPERTY_READ);
        g_cscLocation->setValue(&location, 1);

        g_cscMeasurement = csc->createCharacteristic(CSC_MEAS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
        auto* d3 = new BLE2902();
        d3->setCallbacks(new CccdLoggerCallbacks("2A5B CSC Meas"));
        g_cscMeasurement->addDescriptor(d3);

        g_scControlPoint = csc->createCharacteristic(SC_CONTROL_POINT_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_INDICATE);
        auto* d4 = new BLE2902();
        d4->setCallbacks(new CccdLoggerCallbacks("2A55 SC CtrlPt"));
        g_scControlPoint->addDescriptor(d4);
        g_scControlPoint->setCallbacks(new SCControlPointCallbacks());
        csc->start();

        // --- ServiÃ§o CPS (opcional) ---
        if (cfg::ENABLE_CPS_SERVICE) {
          BLEService *cps = server->createService(CPS_SERVICE_UUID);
          uint32_t cpsFeat = 0;
          g_cpsFeature = cps->createCharacteristic(CPS_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
          g_cpsFeature->setValue((uint8_t*)&cpsFeat, sizeof(cpsFeat));

          g_cpsMeasurement = cps->createCharacteristic(CPS_MEAS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
          auto* d5 = new BLE2902();
          d5->setCallbacks(new CccdLoggerCallbacks("2A63 CPS Meas"));
          g_cpsMeasurement->addDescriptor(d5);
          cps->start();
        }
      }

      // --- ServiÃ§o custom SmartSpin2k (inclinaÃ§Ã£o/multiplicador) ---
      BLEService* ss2k = server->createService(SS2K_SERVICE_UUID);
      g_ss2kChar = ss2k->createCharacteristic(SS2K_CHAR_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
      auto* dSs = new BLE2902();
      dSs->setCallbacks(new CccdLoggerCallbacks("SS2K Custom"));
      g_ss2kChar->addDescriptor(dSs);
      g_ss2kChar->setCallbacks(new Ss2kCallbacks());
      ss2k->start();

      // --- Advertising Setup (FIXED) ---
      BLEAdvertising *adv = BLEDevice::getAdvertising();
      adv->stop();

      // Main Advertisement Packet
      BLEAdvertisementData advData;
      advData.setFlags(0x06); // LE General Discoverable + BR/EDR not supported
      advData.setName(deviceName);

      // Scan Response Packet
      BLEAdvertisementData srData;
      // Not setting name here since it's in the main packet

      if (cfg::ENABLE_FTMS && cfg::ADVERTISE_FTMS) {
        advData.setCompleteServices(FTMS_SERVICE_UUID);
        srData.setCompleteServices(FTMS_SERVICE_UUID); // Also add to scan response for robustness
        adv->addServiceUUID(FTMS_SERVICE_UUID);
        srData.setPartialServices(SS2K_SERVICE_UUID);
        adv->addServiceUUID(SS2K_SERVICE_UUID);
        if (cfg::ADVERTISE_CPS && cfg::ENABLE_CPS_SERVICE) {
          advData.setPartialServices(CPS_SERVICE_UUID);
          srData.setPartialServices(CPS_SERVICE_UUID);
          adv->addServiceUUID(CPS_SERVICE_UUID);
        }
        #if LOG_BLE_CONN
        Serial.println("[BLE] Advertising FTMS (0x1826)");
        if (cfg::ADVERTISE_CPS && cfg::ENABLE_CPS_SERVICE) {
          Serial.println("[BLE] Advertising CPS extra (0x1818)");
        }
        #endif
      } else {
        advData.setCompleteServices(CSC_SERVICE_UUID);
        srData.setCompleteServices(CSC_SERVICE_UUID);
        srData.setPartialServices(SS2K_SERVICE_UUID);
        adv->addServiceUUID(SS2K_SERVICE_UUID);
        #if LOG_BLE_CONN
        Serial.println("[BLE] Advertising CSC (0x1816)");
        #endif
      }

      adv->setAdvertisementData(advData);
      adv->setScanResponseData(srData);
      adv->setScanResponse(true);
      
      adv->setMinPreferred(0x06);
      adv->setMaxPreferred(0x12);
      adv->start();
      #if LOG_BLE_CONN
      Serial.println("[BLE] ADV started");
      #endif
    }

    // ======================================================
    // Notify helpers (CSC payload variÃ¡vel + flags dinÃ¢micos)
    // ======================================================
    static void sendCscMeasurementDynamic(bool includeWheel, uint32_t wheelRevs, uint16_t wheelEvt,
                                          bool includeCrank, uint16_t crankRevs, uint16_t crankEvt) {
      if (!g_cscMeasurement) return;

      uint8_t flags = 0x00;
      if (includeWheel) flags |= 0x01;
      if (includeCrank) flags |= 0x02;

      uint8_t data[11];
      uint8_t i = 0;

      data[i++] = flags;

      if (includeWheel) {
        data[i++] = (uint8_t)(wheelRevs & 0xFF);
        data[i++] = (uint8_t)((wheelRevs >> 8) & 0xFF);
        data[i++] = (uint8_t)((wheelRevs >> 16) & 0xFF);
        data[i++] = (uint8_t)((wheelRevs >> 24) & 0xFF);

        data[i++] = (uint8_t)(wheelEvt & 0xFF);
        data[i++] = (uint8_t)((wheelEvt >> 8) & 0xFF);
      }

      if (includeCrank) {
        data[i++] = (uint8_t)(crankRevs & 0xFF);
        data[i++] = (uint8_t)((crankRevs >> 8) & 0xFF);

        data[i++] = (uint8_t)(crankEvt & 0xFF);
        data[i++] = (uint8_t)((crankEvt >> 8) & 0xFF);
      }

      g_cscMeasurement->setValue(data, i);
      g_cscMeasurement->notify();

    #if LOG_TX_CSC
      static uint32_t last = 0;
      if (millis() - last > LOG_THROTTLE_MS) {
        last = millis();
        logPrefix("[CSC TX 2A5B]");
        dumpHexBuf2(data, i);
      }
    #endif
    }

static TxSnapshot buildTxSnapshot(const MotionSample& motion, int16_t powerW, uint8_t resistanceLevel0_100) {
  TxSnapshot snap;
  snap.wheelRpm = motion.wheelRpm;
  // CadÃªncia efetiva: usa crank se disponÃ­vel, senÃ£o calcula a partir da roda/razÃ£o.
  float cadRpm = motion.crankRpm;
  if (cadRpm <= 0.0f && motion.wheelRpm > 0.0f) {
    cadRpm = motion.wheelRpm / fmaxf(g_gearRatio_filt, 1e-3f);
  }
  snap.crankRpm = cadRpm;

  float wheelRpmForSpeed = (motion.wheelRpm > 1.0f) ? motion.wheelRpm : (motion.crankRpm * g_gearRatio_filt);
  if (wheelRpmForSpeed < 1.0f) wheelRpmForSpeed = 0.0f;
  snap.kmh = wheelRpmForSpeed * cfg::WHEEL_CIRC_M * 60.0f / 1000.0f;
  if (snap.kmh < 0.0f) snap.kmh = 0.0f;
  if (snap.kmh > 655.35f) snap.kmh = 655.35f;
  snap.speed_0p01 = (uint16_t)lroundf(snap.kmh * 100.0f);

  snap.cadence_0p5 = (uint16_t)lroundf(cadRpm * 2.0f);
  snap.resistanceLevel = resistanceLevel0_100;
  snap.resistance_x10 = (int16_t)lroundf((resistanceLevel0_100 / 100.0f) * 200.0f);
  snap.powerW = powerW;
  return snap;
}

static void sendCyclingPower(const TxSnapshot& snap) {
  if (!g_cpsMeasurement) return;
  if (!g_connected || !g_cccdCps2A63) return;

  uint8_t data[4];
  uint16_t flags = 0x0000;

  data[0] = (uint8_t)(flags & 0xFF);
  data[1] = (uint8_t)((flags >> 8) & 0xFF);
  data[2] = (uint8_t)(snap.powerW & 0xFF);
  data[3] = (uint8_t)((snap.powerW >> 8) & 0xFF);

  g_cpsMeasurement->setValue(data, sizeof(data));
  g_cpsMeasurement->notify();

#if LOG_TX_CPS
  static uint32_t last = 0;
  if (millis() - last > LOG_THROTTLE_MS) {
    last = millis();
    logPrefix("[COMM TX CPS]");
    Serial.print("watts="); Serial.println(snap.powerW);
  }
#endif
}

    // Helpers to write little-endian values
    static void write_u16_le(uint8_t* buf, int& offset, uint16_t value) {
        buf[offset++] = value & 0xFF;
        buf[offset++] = (value >> 8) & 0xFF;
    }
    static void write_s16_le(uint8_t* buf, int& offset, int16_t value) {
        buf[offset++] = value & 0xFF;
        buf[offset++] = (value >> 8) & 0xFF;
    }
    static void write_u8(uint8_t* buf, int& offset, uint8_t value) {
        buf[offset++] = value;
    }

    // Envia notificaÃ§Ã£o FTMS Indoor Bike Data (0x2AD2)
    static void sendIndoorBikeData(const TxSnapshot& snap) {
      if (!g_indoorBikeData) return;
      if (!g_connected || !g_cccdFtms2AD2) return;
      int16_t powerW = g_calibrated ? snap.powerW : 0;
      uint8_t resLevel = g_calibrated ? snap.resistanceLevel : 0;

      // Flags FTMS 2AD2: Cadence + Resistance + Power (speed é implícita)
      const uint16_t flags = (1u << 2) | (1u << 5) | (1u << 6);

      uint8_t data[11];
      int o = 0;
      write_u16_le(data, o, flags);
      write_u16_le(data, o, snap.speed_0p01);    // 0.01 km/h
      write_u16_le(data, o, snap.cadence_0p5);   // 0.5 rpm
      write_s16_le(data, o, snap.resistance_x10);// 0.1 units
      write_s16_le(data, o, powerW);             // watts

      g_indoorBikeData->setValue(data, o);
      g_indoorBikeData->notify();
      
#if LOG_TX_FTMS
  static uint32_t last = 0;
  if (millis() - last > LOG_THROTTLE_MS) {
    last = millis();
    logPrefix("[COMM TX FTMS]");
    Serial.print("spd_kmh="); Serial.print((float)snap.speed_0p01 / 100.0f, 1);
    Serial.print(" cad="); Serial.print(snap.crankRpm, 1);
    Serial.print(" res="); Serial.print((int)resLevel);
    Serial.print(" pwr="); Serial.println((int)powerW);
  }
#endif
    }

    // ======================================================
    // POWER: cÃ¡lculo robusto (anti-spike crank)
    // ======================================================
    static void updateAndNotifyPower(uint32_t nowMs, const MotionSample& motion) {
      if (nowMs - g_lastPowerNotifyMs < cfg::POWER_NOTIFY_MS) return;
      g_lastPowerNotifyMs = nowMs;

      if (!g_calibrated) {
        g_powerW_raw  = 0.0f;
        g_powerW_filt = 0.0f;
        g_powerW_toSend = 0;
        return;
      }

      const bool crankValid = motion.crankMoving && (motion.crankRpm >= cfg::POWER_MIN_RPM_FOR_POWER);
      const bool wheelValid = motion.wheelMoving && (motion.wheelRpm >= cfg::POWER_MIN_RPM_FOR_POWER);

      // Atualiza razÃ£o engrenagem somente quando ambos os sensores estÃ£o ativos e plausÃ­veis.
      if (wheelValid && crankValid &&
          motion.wheelRpm >= cfg::POWER_MIN_RPM_FOR_RATIO && motion.crankRpm >= cfg::POWER_MIN_RPM_FOR_RATIO) {
        const float ratioNow = motion.wheelRpm / motion.crankRpm;
        if (ratioNow >= cfg::RATIO_PLAUSIBLE_MIN && ratioNow <= cfg::RATIO_PLAUSIBLE_MAX) {
          g_gearRatio_filt = g_gearRatio_filt + cfg::GEAR_ALPHA * (ratioNow - g_gearRatio_filt);
        }
      }

      enum class RpmSource : uint8_t { Zero, Crank, Wheel };
      RpmSource rpmSrc = RpmSource::Zero;
      float rpmUsed = 0.0f;

      if (crankValid) {
        rpmUsed = motion.crankRpm;
        rpmSrc = RpmSource::Crank;
      } else if (wheelValid) {
        rpmUsed = motion.wheelRpm / fmaxf(g_gearRatio_filt, 1e-3f);
        rpmSrc = RpmSource::Wheel;
        // EstatÃ­stica antiga mantida para debug: usamos roda em vez de pedivela.
        g_dbgCrankRejected++;
      } else {
        rpmUsed = 0.0f;
        rpmSrc = RpmSource::Zero;
      }

      // Se o pedivela Ã© vÃ¡lido, nÃ£o aceite rpmUsed muito baixo.
      if (crankValid && rpmUsed < cfg::POWER_MIN_RPM_FOR_POWER) {
        rpmUsed = motion.crankRpm;
        rpmSrc = RpmSource::Crank;
      }

      // ====== ZERAR IMEDIATO QUANDO PARAR ======
      if (rpmUsed < cfg::POWER_MIN_RPM_FOR_POWER) {
        g_powerW_raw  = 0.0f;
        g_powerW_filt = 0.0f;
        g_powerW_toSend = 0;
        // NÃ£o precisa de `return` aqui, pois os cÃ¡lculos abaixo jÃ¡ resultarÃ£o em zero.
        // Apenas garantimos que o estado do filtro seja limpo.
      }
      // =========================================

      const float omega = omega_from_rpm(rpmUsed);

      const float r = (float)g_resLevel / 100.0f;
      float wRaw = 0.0f;
      if (rpmUsed >= cfg::POWER_MIN_RPM_FOR_POWER && r > 0.0f) {
        wRaw = g_powerK_crank * r * (omega * omega);
      }

      g_powerW_raw = wRaw;
      g_powerW_filt = g_powerW_filt + cfg::POWER_ALPHA * (wRaw - g_powerW_filt);

      int wSend = (int)lroundf(g_powerW_filt);
      wSend = clampi(wSend, cfg::POWER_WATTS_MIN, cfg::POWER_WATTS_MAX);
      g_powerW_toSend = (int16_t)wSend;

    #if DEBUG_SERIAL
      // Snapshot de estado reduzido (throttled) para evitar spam; foco na comunicaÃ§Ã£o BLE.
      static uint32_t lastDbg = 0;
      if (nowMs - lastDbg >= LOG_THROTTLE_MS) {
        lastDbg = nowMs;

        Serial.print("[STATE] knobTicks="); Serial.print((int)g_knobTicks);
        Serial.print(" lvl="); Serial.print((int)g_resLevel);
        Serial.print(" stpMov="); Serial.print(g_stepper.moving ? 1 : 0);
        Serial.print(" wheelRpm="); Serial.print(motion.wheelRpm, 1);
        Serial.print(" crankRpm="); Serial.print(motion.crankRpm, 1);
        Serial.print(" rpmUsed="); Serial.print(rpmUsed, 1);
        Serial.print(" src=");
        Serial.print(rpmSrc == RpmSource::Crank ? "CRANK" : (rpmSrc == RpmSource::Wheel ? "WHEEL" : "ZERO"));
        Serial.print(" K="); Serial.print(g_powerK_crank, 6);
        Serial.print(" W="); Serial.println((int)g_powerW_toSend);
      }
    #endif
    }

// ======================================================
// BLE notifications (CSC/CPS/FTMS) usando MotionSample centralizado
// ======================================================
static void serviceBleNotifications(uint32_t nowMs, const MotionSample& motion) {
  static uint32_t lastSendMs = 0;
  if (nowMs - lastSendMs < cfg::SEND_INTERVAL_MS) return;
  lastSendMs = nowMs;

  if (g_connected && !cfg::ENABLE_FTMS && g_cscMeasurement && (motion.wheelMoving || motion.crankMoving)) {
    sendCscMeasurementDynamic(
      motion.wheelMoving, motion.wheelRevs, motion.wheelEventTime,
      motion.crankMoving, motion.crankRevs, motion.crankEventTime
    );
  }

  if (!g_connected) return;

  TxSnapshot snap = buildTxSnapshot(motion, g_powerW_toSend, g_resLevel);

  if (cfg::ENABLE_CPS_SERVICE && g_cpsMeasurement) {
    sendCyclingPower(snap);
  }

  if (cfg::ENABLE_FTMS && g_cccdFtms2AD2 && nowMs - g_lastFtmsNotifyMs >= cfg::SEND_INTERVAL_MS) {
    g_lastFtmsNotifyMs = nowMs;
    sendIndoorBikeData(snap);
  }
}

    // ======================================================
    // Knob + Resistance notify
    // ======================================================
    static void updateAndNotifyKnob(uint32_t nowMs) {
      // No modo MOTOR+ENDSTOP, esta funÃ§Ã£o apenas lida com o sensor HOME e persistÃªncia.
      // A lÃ³gica de encoder/knob manual foi removida.
      knobPollHomeSensor(nowMs);

      // Persistencia
      if (g_calibrated && g_knobDirty && (uint32_t)(nowMs - g_knobDirtySinceMs) >= cfg::KNOB_PERSIST_DEFER_MS) {
        g_prefs.putInt("ticks", (int32_t)g_stepper.posTicks);
        g_prefs.putUChar("lastLevel", g_resLevel);
        g_lastLevelStored = g_resLevel;
        g_knobDirty = false;
      }

      // Notify level
      if (nowMs - g_lastLevelNotifyMs >= cfg::LEVEL_NOTIFY_MS) {
        g_lastLevelNotifyMs = nowMs;
        if (g_connected && g_resLevelChar) {
          uint8_t lvl = g_resLevel;
          g_resLevelChar->setValue(&lvl, 1);
          g_resLevelChar->notify();
        }
      }
    }

// ======================================================
// ERG controller (separado para clareza de componentes)
// ======================================================
static void serviceErgController(uint32_t nowMs, const MotionSample& motion) {
  if (!(cfg::ENABLE_FTMS && g_ergEnabled && g_ftmsControlGranted && g_ftmsMode == FtmsMode::TargetPower)) {
    return;
  }
  if (nowMs - g_lastErgUpdateMs < cfg::ERG_UPDATE_MS) return;
  g_lastErgUpdateMs = nowMs;

  if (motion.crankRpm > 5.0f) {
    int error = g_ergTargetWatts - g_powerW_toSend;

    // Integral com anti-windup
    g_ergIntegral += error * (cfg::ERG_UPDATE_MS / 1000.0f); // integral no tempo
    if (g_ergIntegral > cfg::ERG_INTEGRAL_MAX) g_ergIntegral = cfg::ERG_INTEGRAL_MAX;
    if (g_ergIntegral < cfg::ERG_INTEGRAL_MIN) g_ergIntegral = cfg::ERG_INTEGRAL_MIN;

    float p_term = cfg::ERG_KP * error;
    float i_term = cfg::ERG_KI * g_ergIntegral;

    float deltaLevel = p_term + i_term;
    int deltaLevelInt = (int)lroundf(deltaLevel);
    deltaLevelInt = clampi(deltaLevelInt, -cfg::ERG_MAX_DELTA_LEVEL, cfg::ERG_MAX_DELTA_LEVEL);

    // O novo nÃ­vel Ã© o nÃ­vel atual + o delta calculado (clampado para evitar saltos).
    int newLevel = clampi((int)g_resLevel + deltaLevelInt, 0, 100);

    if (!g_stepper.moving) {
      g_stepper.requestTargetLevel((uint8_t)newLevel);
    }

  #if DEBUG_SERIAL
    Serial.print("[ERG] Tgt:"); Serial.print(g_ergTargetWatts);
    Serial.print(" W, Meas:"); Serial.print(g_powerW_toSend);
    Serial.print(" W, Err:"); Serial.print(error);
    Serial.print(", P:"); Serial.print(p_term, 1);
    Serial.print(", I:"); Serial.print(i_term, 1);
    Serial.print(", CurLvl:"); Serial.print(g_resLevel);
    Serial.print(", NewLvl:"); Serial.println(newLevel);
  #endif
  }
}

    static void updateOledCalibrationStatus(uint32_t nowMs) {
      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(0, 0);
      display.println("--- CALIBRACAO ---");

      display.setTextSize(2); // Para a mensagem principal
      display.setCursor(0, 20);

      switch (g_calState) {
        case CalState::DescendToLimit:
          display.println("DESCE P/ HOME");
          display.setTextSize(1);
          display.setCursor(0, 40);
          display.println("Aguarde o switch");
          break;
        case CalState::AscendFromLimit:
          display.println("SOBE P/ TOPO");
          display.setTextSize(1);
          display.setCursor(0, 40);
          display.println("Clique p/ 0% Res");
          display.setCursor(0, 50);
          display.print("Ticks: "); display.println(g_stepper.posTicks);
          break;
        case CalState::ReadySave: {
          display.println("TOPO MARCADO!");
          display.setTextSize(1);
          display.setCursor(0, 40);
          display.println("Aguarde ou clique");
          display.setCursor(0, 50);
          uint32_t remaining = (g_readySaveTimeoutMs > nowMs) ? (g_readySaveTimeoutMs - nowMs) / 1000 + 1 : 0;
          display.print("Salvar em: "); display.print(remaining); display.println("s");
          break;
        }
        case CalState::Idle: // Should not happen if called correctly
        default:
          display.println("CAL OK/ERRO");
          break;
      }
      display.display();
    }

    // ======================================================
    // OLED update
    // ======================================================
    static void updateOled(uint32_t nowMs, const MotionSample& motion) {
      static uint32_t last = 0;
      if (!g_oledOk) return;
      if (nowMs - last < cfg::OLED_UPDATE_MS) return;
      last = nowMs;

      if (g_calState != CalState::Idle) { // Se estiver em calibraÃ§Ã£o, mostra o status da calibraÃ§Ã£o
        updateOledCalibrationStatus(nowMs);
        return;
      }

      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(1);

      const float ticksPerRev = fmaxf((float)cfg::KNOB_TICKS_PER_REV, 1.0f);
      const float knobTurns   = (float)g_knobTicks / ticksPerRev;
      const float knobTurnsMax = (g_knobTicksMax > 0) ? ((float)g_knobTicksMax / ticksPerRev) : 0.0f;

      display.setCursor(0, 0);
      display.print("Wheel RPM: "); display.println(motion.wheelRpm, 1);

      display.setCursor(0, 10);
      display.print("Crank RPM: "); display.println(motion.crankRpm, 1);

      display.setCursor(0, 20);
      display.print("Knob: "); display.print((int)g_resLevel); display.print("%  ");
      display.print("t="); display.println((int)g_knobTicks);

      display.setCursor(0, 30);
      display.print("Voltas: "); display.print(knobTurns, 2); display.print("/");
      display.println(knobTurnsMax, 1);

      display.setCursor(0, 40);
      display.print("Motor: "); display.print(g_motorTurns, 2);
      display.print(" dir="); display.println((int)g_motorDirLast);

      display.setCursor(0, 50);
      display.print("Power: "); display.print((int)g_powerW_toSend); display.println(" W");

      display.setCursor(0, 58);
      display.print("FTMS:");
      display.print(g_ftmsControlGranted ? "CTRL" : "FREE");
      display.print(" CAL:");
      display.print(g_calibrated ? "OK" : "NEED");

      display.display();
    }

    // ======================================================
    // Serial command: Lxx (0..100) ou Txx (0..KNOB_TICKS_MAX)
    // ======================================================
    static void handleSerialCommands() {
    #if DEBUG_SERIAL
      if (!Serial.available()) return;

      static String line;
      while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\n' || ch == '\r') {
          line.trim();
          if (line.length() > 0) {
            char cmd = line.charAt(0);
            int val = line.substring(1).toInt();

            if (cmd == 'L' || cmd == 'l') {
              val = clampi(val, 0, 100);
              g_stepper.requestTargetLevel((uint8_t)val);
              g_ftmsMode = FtmsMode::TargetResistance;
              Serial.print("[SER] Target level "); Serial.println(val);
            } else if (cmd == 'T' || cmd == 't') {
              if (!g_calibrated) {
                Serial.println("[SER] Calibracao pendente - nao foi possivel ativar ERG");
              } else {
                val = clampi(val, 0, cfg::POWER_WATTS_MAX);
                g_ergTargetWatts = val;
                g_ergIntegral = 0;
                g_ergEnabled = (val > 0);
                g_ftmsControlGranted = true; // permite loop ERG pelo serial
                g_ftmsMode = FtmsMode::TargetPower;
                Serial.print("[SER] ERG target "); Serial.print(val); Serial.println(" W");
              }
            } else {
              Serial.println("[SER] Use: L50 (level) ou T250 (target W)");
            }
          }
          line = "";
        } else {
          line += ch;
          if (line.length() > 32) line.remove(0, line.length() - 32);
        }
      }
    #endif
    }

    // ======================================================
    // Setup / Loop
    // ======================================================
    void setup() {
    #if DEBUG_SERIAL
      Serial.begin(115200);
      delay(200);
      Serial.println("Boot...");
    #endif

      // I2C robusto
      Wire.begin(cfg::OLED_SDA, cfg::OLED_SCL);
      Wire.setClock(cfg::I2C_CLOCK_HZ);
      Wire.setTimeOut(cfg::I2C_TIMEOUT_MS);

      g_oledOk = display.begin(SSD1306_SWITCHCAPVCC, cfg::OLED_ADDR);
      if (g_oledOk) {
        display.setRotation(2);
        display.invertDisplay(true);
      }

      // IO - sensores
      if (cfg::USE_INTERNAL_PULLUP) {
        pinMode(cfg::WHEEL_PIN,  INPUT_PULLUP);
        pinMode(cfg::CRANK_PIN,  INPUT_PULLUP);

        pinMode(cfg::HOME_PIN,   INPUT_PULLUP);
        if (cfg::ENABLE_RESET_BTN) pinMode(cfg::RESET_BTN_PIN, INPUT_PULLUP);
        
      } else {
        pinMode(cfg::WHEEL_PIN,  INPUT);
        pinMode(cfg::CRANK_PIN,  INPUT);

        pinMode(cfg::HOME_PIN,   INPUT);
        if (cfg::ENABLE_RESET_BTN) pinMode(cfg::RESET_BTN_PIN, INPUT);
        
      }

    #if DEBUG_SERIAL
      Serial.print("OLED: ");
      Serial.println(g_oledOk ? "OK" : "FAIL (tente 0x3D)");
      Serial.print("ADV CPS = ");
      Serial.println(cfg::ADVERTISE_CPS ? "ON" : "OFF");
      Serial.print("Stepper WAKE(GPIO14) + EN(GPIO27) = ");
      Serial.println(cfg::ENABLE_STEPPER ? "ON" : "OFF");
      Serial.print("DRV8825 M0/M1/M2 = ");
      Serial.print((int)cfg::M0_PIN); Serial.print("/");
      Serial.print((int)cfg::M1_PIN); Serial.print("/");
      Serial.print((int)cfg::M2_PIN); Serial.println(" (full step)");
    #endif

      // Preferencias (persistencia do knob e potencia)
      g_prefs.begin("smartBiike", false);
  g_calVersion = g_prefs.getUChar("calVersion", 0);
  g_knobCalMin = g_prefs.getInt("calMin", 0);
  g_knobCalMax = g_prefs.getInt("calMax", cfg::KNOB_TICKS_DEFAULT_MAX);
  g_knobTicksMax = g_knobCalMax - g_knobCalMin;
  if (g_knobTicksMax <= 0) { // Sanity check
          g_knobCalMin = 0;
          g_knobCalMax = cfg::KNOB_TICKS_DEFAULT_MAX;
          g_knobTicksMax = cfg::KNOB_TICKS_DEFAULT_MAX;
  }
  g_calibrated = (g_calVersion == CAL_VERSION) && (g_knobTicksMax > 0);
  g_lastLevelStored = g_prefs.getUChar("lastLevel", 0);
  g_powerK_crank = g_prefs.getFloat("powerKBase", cfg::POWER_K_BASE);
  // Persist only if missing to avoid clobbering calibrated/tuned values
  if (!g_prefs.isKey("powerKBase")) {
      g_prefs.putFloat("powerKBase", g_powerK_crank);
  }
  if (!g_calibrated) {
      Serial.println("[CAL] Calibracao pendente - execute long-press para iniciar.");
  }
      // Wheel/Crank por ISR
      const int edge = cfg::ACTIVE_LOW ? FALLING : RISING;
      attachInterrupt(digitalPinToInterrupt(cfg::WHEEL_PIN), onWheelPulse, edge);
      attachInterrupt(digitalPinToInterrupt(cfg::CRANK_PIN), onCrankPulse, edge);



            // A inicializaÃ§Ã£o do estado do Knob/Motor foi movida para o final do setup() para garantir consistÃªncia.        
          g_resetBtnStable = false;
          g_resetBtnLast = false;
          g_resetBtnChangeMs = millis();
        
          g_homeLast = cfg::HOME_ACTIVE_LOW ? (digitalRead(cfg::HOME_PIN) == LOW) : (digitalRead(cfg::HOME_PIN) == HIGH);
          g_homeStable = g_homeLast;
          g_homeChangeMs = millis();
        
            g_knobDir = 0;
            // A chamada a knobRecalcLevel() agora Ã© feita dentro de commitAbsTicks().
          
      g_potLastTargetTicks = g_knobTicks;
      g_potNextReadMs = millis();
      g_potControlActive = false; // Desativa controle por pot no boot

      g_dbgApulse = g_dbgBpulse = g_dbgSteps = g_dbgReset = g_dbgTout = 0;

      // Power init
      g_gearRatio_filt = cfg::GEAR_RATIO_DEFAULT;
      g_powerW_filt = 0.0f;
      g_powerW_raw = 0.0f;
      g_powerW_toSend = 0;
      g_dbgCrankRejected = 0;

      // Stepper init (DRV8825)
      g_stepper.begin();

      int32_t storedAbsTicks = g_prefs.getInt("ticks", g_knobCalMin);
      if (g_calibrated && storedAbsTicks == g_knobCalMin && g_lastLevelStored > 0) {
          storedAbsTicks = levelToAbsTicks(g_lastLevelStored);
      }
      if (!g_calibrated) {
          storedAbsTicks = g_knobCalMin;
      }
      commitAbsTicks(storedAbsTicks);

      g_stepper.targetTicks = g_stepper.posTicks; // coerencia

      setupBle();
    }
    void loop() {
      const uint32_t nowMs = millis();

      // Serial: Lxx / Txx
      if (g_calState == CalState::Idle) handleSerialCommands();

      // Atualiza stepper (gera steps sem travar o loop)
      g_stepper.update();
      g_stepper.serviceHold();

      handleCalibrationAndResetButton(nowMs);
      updateAndNotifyKnob(nowMs);

      // Snapshot único dos sensores de movimento
      MotionSample motion = captureMotion(nowMs);

#if DEBUG_SERIAL
      // Log leve para validar sensores (pulsos e movimento) a cada ~LOG_THROTTLE_MS
      {
        static uint32_t lastSenseLog = 0;
        if (nowMs - lastSenseLog >= LOG_THROTTLE_MS) {
          lastSenseLog = nowMs;
          Serial.print("[SENSE] wheelMoving="); Serial.print(motion.wheelMoving ? 1 : 0);
          Serial.print(" rpm="); Serial.print(motion.wheelRpm, 1);
          Serial.print(" lastMs="); Serial.print(motion.wheelLastMs);
          Serial.print(" crankMoving="); Serial.print(motion.crankMoving ? 1 : 0);
          Serial.print(" rpm="); Serial.print(motion.crankRpm, 1);
          Serial.print(" lastMs="); Serial.print(motion.crankLastMs);
          Serial.print(" home="); Serial.print(g_homeStable ? 1 : 0);
          Serial.print(" knobTicks="); Serial.print((int)g_knobTicks);
          Serial.print(" lvl="); Serial.print((int)g_resLevel);
          Serial.println();
        }
      }
#endif

      updateAndNotifyPower(nowMs, motion);
      updateOled(nowMs, motion);
      serviceBleNotifications(nowMs, motion);
      serviceErgController(nowMs, motion);

      delay(1);
    }



