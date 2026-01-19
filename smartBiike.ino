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
    static BLEUUID SUPPORTED_RESISTANCE_RANGE_UUID((uint16_t)0x2AD6);
    static BLEUUID SUPPORTED_POWER_RANGE_UUID((uint16_t)0x2AD8);

    // Custom Resistance
    static BLEUUID RES_SERVICE_UUID("12345678-1234-1234-1234-1234567890ab");
    static BLEUUID RES_LEVEL_UUID ("12345678-1234-1234-1234-1234567890ac"); // notify current level
    static BLEUUID RES_TGT_UUID   ("12345678-1234-1234-1234-1234567890ad"); // write target level (0..100)

    // CCCD gates (só notifica se o client habilitou)
    static volatile bool g_cccdFtms2AD2 = false;
    static volatile bool g_cccdCps2A63  = false;

    // ======================================================
    // OLED
    // ======================================================
    #define SCREEN_WIDTH 128
    #define SCREEN_HEIGHT 64
    Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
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

    static void dumpHexBuf2(const uint8_t* data, size_t len) {
      Serial.print("len="); Serial.print(len); Serial.print(" :");
      for (size_t i = 0; i < len; i++) {
        Serial.print(" ");
        if (data[i] < 0x10) Serial.print("0");
        Serial.print(data[i], HEX);
      }
      Serial.println();
    }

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
        } else if (strcmp(label, "2A63 CPS Meas") == 0) {
          g_cccdCps2A63 = (d->getLength() >= 2 && d->getValue()[0] == 0x01 && d->getValue()[1] == 0x00);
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
    static BLECharacteristic* g_ftmsCtrlPt = nullptr;
    static volatile bool g_ftmsControlGranted = false;
    static bool g_ergEnabled = false;
    static int  g_ergTargetWatts = 0;
    static float g_ergIntegral = 0; // Usar float para o integral
    static uint32_t g_lastFtmsNotifyMs = 0;
    static uint32_t g_lastErgUpdateMs = 0;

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

    // Calibração do Knob (absoluto)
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

      int32_t posTicks = 0;         // posição estimada em ticks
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

        // desabilita driver por padrão (EN ativo em LOW)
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
            stepsRemaining = 999999; // Um número bem grande para "infinito"
            // Adicionar limite de segurança para calibração, para não andar "infinito"
            if (g_calState != CalState::Idle && stepsRemaining > 3000000) stepsRemaining = 3000000;
            targetTicks = t; // Guarda o alvo "infinito"
        } else {
            // t é um valor relativo (0..g_knobTicksMax)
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

        // Proteção universal do Endstop: não permite mover para "baixo" (direção negativa) se já estiver acionado.
        if (g_homeStable && !dirPositive) {
            Serial.println("[MOTOR] Bloqueado: Endstop ativo.");
            requestStop();
            // Força a posição para o mínimo calibrado para evitar dessincronização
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
        targetTicks = posTicks; // Sincroniza o alvo com a posição atual

        if (cfg::STEPPER_HOLD_MS > 0) {
            holdDisableAtMs = millis() + cfg::STEPPER_HOLD_MS;
        } else {
            setEnable(false);
        }
      }

      void requestTargetLevel(uint8_t level0_100) {
        if (!enabled) return;
        int32_t targetAbs = levelToAbsTicks(level0_100);
        int32_t rel = targetAbs - g_knobCalMin;
        requestTargetTicks(rel);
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
            // Lógica de malha aberta: atualiza a posição estimada baseado nos passos enviados
            if ((stepsRemaining > 0) && (stepsRemaining % cfg::STEPS_PER_TICK == 0)) {
                posTicks += (dirPositive ? 1 : -1);
                // atualiza nível "ao vivo" (sem persistir)
                int32_t rel = posTicks - g_knobCalMin;
                rel = clampi(rel, 0, (int)g_knobTicksMax);
                g_knobTicks = rel;
                knobRecalcLevel();
            }
        }

        if (stepsRemaining == 0) {
          // Malha aberta: ao final do movimento, assume que a posição é o alvo.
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
    // KNOB helpers
    // ======================================================
    static inline void knobRecalcLevel() {
      if (g_knobTicksMax <= 0) g_knobTicksMax = 1; // Evita divisão por zero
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

    static inline void knobApplyTicks(int deltaTicks, int8_t dir) {
      return; // Disabled: open-loop only
      if (deltaTicks == 0) return;
      g_stepper.posTicks += deltaTicks; // Atualiza a posição absoluta do motor
      g_knobTicks = g_stepper.posTicks - g_knobCalMin; // Atualiza a posição relativa do knob
      g_knobDir = dir;
      knobRecalcLevel();
      g_knobDirty = true;
      g_knobDirtySinceMs = millis();
    }

    static inline void knobResetToZero() {
      g_stepper.posTicks = 0; // O sensor de HOME define a posição absoluta como 0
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
            g_stepper.requestTargetTicks(99999); // Começa a subir
            Serial.print("[CAL] Fundo no switch em "); Serial.print(g_calBottomTicks);
            Serial.println(". Subindo. Clique para marcar o topo.");
        } else if (g_calState == CalState::Idle) {
            // Ancora a posição absoluta para o mínimo calibrado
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
      if (!g_potControlActive) return; // Só controla via potenciômetro após calibrar tudo na sessão atual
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

      // Verifica mudança de estado estável (pressionado/liberado)
      if (active != g_resetBtnStable) {
        g_resetBtnStable = active;
        if (g_resetBtnStable) { // Botão foi pressionado
          g_resetBtnPressedAtMs = nowMs;
        } else { // Botão foi liberado (clique curto)
          if (g_resetBtnPressedAtMs > 0) { // Foi um clique válido (não um clique longo já tratado)
            
            // --- Detecção de Double-Click ---
            if ((nowMs - g_lastClickMs) < 400) { // Janela de 400ms para double-click
                g_lastClickMs = 0; // Consome o evento de double-click
                Serial.println("[BTN] Double-click: Parada de emergencia!");
                g_stepper.requestStop();

                // Aborta qualquer calibração em andamento
                if (g_calState != CalState::Idle) {
                    g_calState = CalState::Idle;
                    g_readySaveTimeoutMs = 0;
                    Serial.println("[CAL] Calibracao do Knob abortada.");
                }
                if (g_potCalState != PotCalState::Done) {
                    g_potCalState = PotCalState::Done;
                    g_potControlActive = g_potCalibrated; // Só reativa se já estava calibrado antes
                    Serial.println("[POT-CAL] Calibracao do Potenciometro abortada.");
                }
            } else {
              // --- Lógica de Single-Click ---
              g_lastClickMs = nowMs;

              if (g_calState == CalState::Idle) {
                Serial.println("[MOTOR] Movendo para a posicao 0% (solto).");
                g_stepper.requestTargetTicks(g_knobTicksMax); // Move para o tick relativo maximo (0% resistencia)
              } else if (g_calState == CalState::AscendFromLimit) {
                g_stepper.requestStop(); // Para o motor
                g_calTopTicks = g_stepper.posTicks;
                g_calState = CalState::ReadySave;
                g_readySaveTimeoutMs = nowMs + 5000; // Agenda o salvamento automático
                Serial.print("[CAL] Topo em "); Serial.print(g_calTopTicks);
                Serial.println(". Aguarde 5s para salvar ou clique para reiniciar.");
              } else if (g_calState == CalState::ReadySave) {
                // Reinicia a calibração se o usuário clicar dentro da janela de 5s
                g_readySaveTimeoutMs = 0; // Cancela o salvamento automático
                g_stepper.posTicks = 0; // Reseta a referência de posição para a calibração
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

      // Verifica clique longo (5s) - apenas para INICIAR a calibração
      if (g_resetBtnStable && g_resetBtnPressedAtMs > 0 && (nowMs - g_resetBtnPressedAtMs >= 5000)) {
        g_resetBtnPressedAtMs = 0; // Consome o clique longo para não repetir

        if (g_calState == CalState::Idle) {
          g_stepper.posTicks = 0; // Reseta a referência de posição para a calibração
          g_stepper.targetTicks = 0;
          g_calState = CalState::DescendToLimit;
          g_calTopTicks = INVALID_CAL_TICK; g_calBottomTicks = INVALID_CAL_TICK;
          g_stepper.requestTargetTicks(-99999); // Move para baixo
          Serial.println("[CAL] Iniciando... descendo para o switch.");
        }
      }

      // Verifica timeout para salvamento automático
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
          // Move para a posição mais frouxa (topo manual) após salvar.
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
    #if LOG_BLE_CONN
        Serial.println("[BLE] Client Disconnected");
    #endif
        BLEDevice::getAdvertising()->start();
        g_cccdFtms2AD2 = false;
        g_cccdCps2A63  = false;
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

class FtmsCtrlPointCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    const uint8_t* p = c->getData();
    size_t n = c->getLength();

    logPrefix("FTMS RX");
    dumpHexBuf2(p, n);
    // Log consolidado para telemetria de comunicação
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

        switch (op) {
          case 0x00: { // Request Control
            g_ftmsControlGranted = true;
            g_ergEnabled = false;
            ftmsSendResponse(op, 0x01);
            break;
          }

          case 0x01: { // Reset
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            g_ergEnabled = false;
            g_ergTargetWatts = 0;
            g_ergIntegral = 0;
            g_ftmsControlGranted = false;
            g_stepper.requestStop();
            if (g_calibrated) {
              g_stepper.requestTargetLevel(0);
            }
            ftmsSendResponse(op, 0x01);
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

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x04 raw_x10="); Serial.print(raw);
            Serial.print(" targetLevel="); Serial.println((int)targetLevel);

            g_stepper.requestTargetLevel(targetLevel);
            ftmsSendResponse(op, 0x01);
            break;
          }

          case 0x05: { // Set Target Power (ERG)
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (n < 3) { ftmsSendResponse(op, 0x03); break; }
            int16_t target = (int16_t)(p[1] | (p[2] << 8));
            if (target < 50 || target > 800) { ftmsSendResponse(op, 0x03); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }

            g_ergEnabled = true;
            g_ergTargetWatts = target;
            g_ergIntegral = 0;

            ftmsSendResponse(op, 0x01);
            break;
          }

          case 0x07: { // Start/Resume
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            ftmsSendResponse(op, 0x01);
            break;
          }

          case 0x08: { // Stop/Pause
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            g_ergEnabled = false;
            g_stepper.requestStop();
            ftmsSendResponse(op, 0x01);
            break;
          }

          case 0x11: { // Set Indoor Bike Simulation Parameters
            if (!g_ftmsControlGranted) { ftmsSendResponse(op, 0x05); break; }
            if (!g_calibrated) { ftmsSendResponse(op, 0x05); break; }
            if (n < 7) { ftmsSendResponse(op, 0x03); break; }

            g_ergEnabled = false;
            int16_t grade_x100 = (int16_t)(p[1] | (p[2] << 8));
            float grade = (float)grade_x100 / 100.0f;

            int level = 0;
            if (grade <= -5.0f) {
              level = 0;
            } else if (grade >= 15.0f) {
              level = 100;
            } else {
              level = (int)lroundf((grade + 5.0f) * (100.0f / 20.0f));
            }
            level = clampi(level, 0, 100);

            logPrefix("KNOB CMD");
            Serial.print("src=FTMS op=0x11 grade="); Serial.print(grade, 2);
            Serial.print(" targetLevel="); Serial.println(level);

            g_stepper.requestTargetLevel((uint8_t)level);
            ftmsSendResponse(op, 0x01);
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

        // pede movimentação
        g_stepper.requestTargetLevel(tgt);

    #if LOG_RES_RX
        logPrefix("RES");
        Serial.print("Target level = ");
        Serial.println((int)tgt);
    #endif
      }
    };

    static void setupBle() {
      const char* deviceName = cfg::DEVICE_NAME;
      BLEDevice::init(deviceName);
    #if LOG_BLE_CONN
      Serial.print("[BLE] setMTU="); Serial.println(cfg::MTU_SIZE);
    #endif
      BLEDevice::setMTU(cfg::MTU_SIZE);

      BLEServer *server = BLEDevice::createServer();
      server->setCallbacks(new ServerCallbacks());
      
      if (cfg::ENABLE_FTMS) {
        // ======================================================
        // PERFIL FTMS (TRAINER) - MODO EXCLUSIVO
        // ======================================================
        // --- Serviço FTMS ---
        BLEService* ftms = server->createService(FTMS_SERVICE_UUID);

        // 0x2ACC - Feature (8 bytes)
        g_ftmsFeature = ftms->createCharacteristic(FTMS_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
        uint32_t machineFeatures = 0x00000200 | 0x00000002 | 0x00000020 | 0x00000100 | 0x00000080; // Speed|Cadence|Power|Resistance|IndoorBikeSim
        uint32_t targetFeatures  = 0x00000004 | 0x00000008; // Target Resistance|Power
        uint8_t feat[8];
        memcpy(&feat[0], &machineFeatures, 4);
        memcpy(&feat[4], &targetFeatures,  4);
        g_ftmsFeature->setValue(feat, sizeof(feat));

        // 0x2AD2 - Indoor Bike Data (Notify)
        g_indoorBikeData = ftms->createCharacteristic(INDOOR_BIKE_DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
        auto* d1 = new BLE2902();
        d1->setCallbacks(new CccdLoggerCallbacks("2AD2 IndoorBikeData"));
        g_indoorBikeData->addDescriptor(d1);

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

        ftms->start();

    // --- Serviço CPS (recomendado mesmo em modo FTMS) ---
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
        // --- Serviço CSC ---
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

        // --- Serviço CPS (opcional) ---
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

      if (cfg::ENABLE_FTMS) {
        advData.setCompleteServices(FTMS_SERVICE_UUID);
        srData.setCompleteServices(FTMS_SERVICE_UUID); // Also add to scan response for robustness
        if (cfg::ADVERTISE_CPS && cfg::ENABLE_CPS_SERVICE) {
          advData.setPartialServices(CPS_SERVICE_UUID);
          srData.setPartialServices(CPS_SERVICE_UUID);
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
        #if LOG_BLE_CONN
        Serial.println("[BLE] Advertising CSC (0x1816)");
        #endif
      }

      adv->setAdvertisementData(advData);
      adv->setScanResponseData(srData);
      
      adv->setMinPreferred(0x06);
      adv->setMaxPreferred(0x12);
      adv->start();
      #if LOG_BLE_CONN
      Serial.println("[BLE] ADV started");
      #endif
    }

    // ======================================================
    // Notify helpers (CSC payload variável + flags dinâmicos)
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

    static void sendCyclingPower(int16_t watts) {
      if (!g_cpsMeasurement) return;
      if (!g_connected || !g_cccdCps2A63) return;

      uint8_t data[4];
      uint16_t flags = 0x0000;

      data[0] = (uint8_t)(flags & 0xFF);
      data[1] = (uint8_t)((flags >> 8) & 0xFF);
      data[2] = (uint8_t)(watts & 0xFF);
      data[3] = (uint8_t)((watts >> 8) & 0xFF);

      g_cpsMeasurement->setValue(data, sizeof(data));
      g_cpsMeasurement->notify();

#if LOG_TX_CPS
  static uint32_t last = 0;
  if (millis() - last > LOG_THROTTLE_MS) {
    last = millis();
    logPrefix("[COMM TX CPS]");
    Serial.print("watts="); Serial.println(watts);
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

    // Envia notificação FTMS Indoor Bike Data (0x2AD2)
    static void sendIndoorBikeData(float wheelRpm, float crankRpm, int16_t powerW, uint8_t resistanceLevel0_100) {
      if (!g_indoorBikeData) return;
      if (!g_connected || !g_cccdFtms2AD2) return;
      if (!g_calibrated) {
        powerW = 0;
        resistanceLevel0_100 = 0;
      }

      // Flags FTMS 2AD2: Cadence + Resistance + Power (Speed vem logo após flags e é tratado como "base")
      const uint16_t flags = (1u << 2) | (1u << 5) | (1u << 6);

      // Speed em 0.01 km/h (uint16)
      float wheelRpmForSpeed = (wheelRpm > 1.0f) ? wheelRpm : (crankRpm * g_gearRatio_filt);
      if (wheelRpmForSpeed < 1.0f) wheelRpmForSpeed = 0.0f;
      float kmh = wheelRpmForSpeed * cfg::WHEEL_CIRC_M * 60.0f / 1000.0f;
      if (kmh < 0.0f) kmh = 0.0f;
      if (kmh > 655.35f) kmh = 655.35f;
      uint16_t speed_0p01 = (uint16_t)lroundf(kmh * 100.0f);

      // Cadence em 0.5 rpm (uint16)
      uint16_t cad_0p5 = (uint16_t)lroundf(crankRpm * 2.0f);

      // Resistance em 0.1 (sint16): 0..100 -> 0..200 (0.0..20.0)
      int16_t res_x10 = (int16_t)lroundf((resistanceLevel0_100 / 100.0f) * 200.0f);

      uint8_t data[10];
      int o = 0;
      write_u16_le(data, o, flags);
      write_u16_le(data, o, speed_0p01);
      write_u16_le(data, o, cad_0p5);
      write_s16_le(data, o, res_x10);
      write_s16_le(data, o, powerW);

      g_indoorBikeData->setValue(data, o);
      g_indoorBikeData->notify();
      
#if LOG_TX_FTMS
  static uint32_t last = 0;
  if (millis() - last > LOG_THROTTLE_MS) {
    last = millis();
    logPrefix("[COMM TX FTMS]");
    Serial.print("spd_kmh="); Serial.print((float)speed_0p01 / 100.0f, 1);
    Serial.print(" cad="); Serial.print(crankRpm, 1);
    Serial.print(" res="); Serial.print((int)resistanceLevel0_100);
    Serial.print(" pwr="); Serial.println((int)powerW);
  }
#endif
    }

    // ======================================================
    // POWER: cálculo robusto (anti-spike crank)
    // ======================================================
    static void updateAndNotifyPower(uint32_t nowMs, float wheelRpm, float crankRpm) {
      if (nowMs - g_lastPowerNotifyMs < cfg::POWER_NOTIFY_MS) return;
      g_lastPowerNotifyMs = nowMs;

      if (!g_calibrated) {
        g_powerW_raw  = 0.0f;
        g_powerW_filt = 0.0f;
        g_powerW_toSend = 0;
        if (cfg::ENABLE_CPS_SERVICE && g_connected && g_cpsMeasurement) {
          sendCyclingPower(0);
        }
        return;
      }

      float ratioNow = 0.0f;
      if (wheelRpm >= cfg::POWER_MIN_RPM_FOR_RATIO && crankRpm >= cfg::POWER_MIN_RPM_FOR_RATIO) {
        ratioNow = wheelRpm / crankRpm;
        if (ratioNow >= cfg::RATIO_PLAUSIBLE_MIN && ratioNow <= cfg::RATIO_PLAUSIBLE_MAX) {
          g_gearRatio_filt = g_gearRatio_filt + cfg::GEAR_ALPHA * (ratioNow - g_gearRatio_filt);
        }
      }

      bool crankOkForPower = false;
      if (wheelRpm >= cfg::POWER_MIN_RPM_FOR_RATIO && crankRpm >= cfg::POWER_MIN_RPM_FOR_RATIO) {
        crankOkForPower = (ratioNow >= cfg::RATIO_PLAUSIBLE_MIN && ratioNow <= cfg::RATIO_PLAUSIBLE_MAX);
      }

      float rpmUsed = 0.0f;
      if (crankRpm >= cfg::POWER_MIN_RPM_FOR_POWER && (wheelRpm < cfg::POWER_MIN_RPM_FOR_RATIO || crankOkForPower)) {
        rpmUsed = crankRpm;
      } else if (wheelRpm >= cfg::POWER_MIN_RPM_FOR_POWER) {
        rpmUsed = wheelRpm / fmaxf(g_gearRatio_filt, 1e-3f);
        if (crankRpm >= cfg::POWER_MIN_RPM_FOR_POWER && !crankOkForPower) {
          g_dbgCrankRejected++;
        }
      } else {
        rpmUsed = 0.0f;
      }

      // ====== ZERAR IMEDIATO QUANDO PARAR ======
      if (rpmUsed < cfg::POWER_MIN_RPM_FOR_POWER) {
        g_powerW_raw  = 0.0f;
        g_powerW_filt = 0.0f;
        g_powerW_toSend = 0;

        if (cfg::ENABLE_CPS_SERVICE && g_connected && g_cpsMeasurement) {
          sendCyclingPower(0);
        }
        // Não precisa de `return` aqui, pois os cálculos abaixo já resultarão em zero.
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

      if (cfg::ENABLE_CPS_SERVICE && g_connected && g_cpsMeasurement) {
        sendCyclingPower(g_powerW_toSend);
      }

    #if DEBUG_SERIAL
      // Snapshot de estado reduzido (throttled) para evitar spam; foco na comunicação BLE.
      static uint32_t lastDbg = 0;
      if (nowMs - lastDbg >= LOG_THROTTLE_MS) {
        lastDbg = nowMs;

        Serial.print("[STATE] knobTicks="); Serial.print((int)g_knobTicks);
        Serial.print(" lvl="); Serial.print((int)g_resLevel);
        Serial.print(" stpMov="); Serial.print(g_stepper.moving ? 1 : 0);
        Serial.print(" wheelRpm="); Serial.print(wheelRpm, 1);
        Serial.print(" crankRpm="); Serial.print(crankRpm, 1);
        Serial.print(" rpmUsed="); Serial.print(rpmUsed, 1);
        Serial.print(" K="); Serial.print(g_powerK_crank, 6);
        Serial.print(" W="); Serial.println((int)g_powerW_toSend);
      }
    #endif
    }

    // ======================================================
    // Knob + Resistance notify
    // ======================================================
    static void updateAndNotifyKnob(uint32_t nowMs) {
      // No modo MOTOR+ENDSTOP, esta função apenas lida com o sensor HOME e persistência.
      // A lógica de encoder/knob manual foi removida.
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
    static void updateOled(uint32_t nowMs, float wheelRpm, float crankRpm) {
      static uint32_t last = 0;
      if (!g_oledOk) return;
      if (nowMs - last < cfg::OLED_UPDATE_MS) return;
      last = nowMs;

      if (g_calState != CalState::Idle) { // Se estiver em calibração, mostra o status da calibração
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
      display.print("Wheel RPM: "); display.println(wheelRpm, 1);

      display.setCursor(0, 10);
      display.print("Crank RPM: "); display.println(crankRpm, 1);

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
  // Use always the current compiled K and persist it to evitar valores antigos fracos.
  g_powerK_crank = cfg::POWER_K_BASE;
  g_prefs.putFloat("powerKBase", g_powerK_crank);
  if (!g_calibrated) {
      Serial.println("[CAL] Calibracao pendente - execute long-press para iniciar.");
  }
      // Wheel/Crank por ISR
      const int edge = cfg::ACTIVE_LOW ? FALLING : RISING;
      attachInterrupt(digitalPinToInterrupt(cfg::WHEEL_PIN), onWheelPulse, edge);
      attachInterrupt(digitalPinToInterrupt(cfg::CRANK_PIN), onCrankPulse, edge);



            // A inicialização do estado do Knob/Motor foi movida para o final do setup() para garantir consistência.        
          g_resetBtnStable = false;
          g_resetBtnLast = false;
          g_resetBtnChangeMs = millis();
        
          g_homeLast = cfg::HOME_ACTIVE_LOW ? (digitalRead(cfg::HOME_PIN) == LOW) : (digitalRead(cfg::HOME_PIN) == HIGH);
          g_homeStable = g_homeLast;
          g_homeChangeMs = millis();
        
            g_knobDir = 0;
            // A chamada a knobRecalcLevel() agora é feita dentro de commitAbsTicks().
          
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
      static uint32_t lastSendMs = 0;
      const uint32_t nowMs = millis();

      // Serial: Lxx / Txx
      if (g_calState == CalState::Idle) handleSerialCommands();

      // Atualiza stepper (gera steps sem travar o loop)
      g_stepper.update();
      g_stepper.serviceHold();

      handleCalibrationAndResetButton(nowMs);
      // 1) Atualiza knob e notifica level
      updateAndNotifyKnob(nowMs);

      // 2) Copia pulsos wheel/crank fora de interrupção
      uint32_t wPrevUs, wLastUs, wLastMs;
      uint32_t cPrevUs, cLastUs, cLastMs;

      noInterrupts();
      wPrevUs = g_wheel_prevPulseUs;
      wLastUs = g_wheel_lastPulseUs;
      wLastMs = g_wheel_lastPulseMs;

      cPrevUs = g_crank_prevPulseUs;
      cLastUs = g_crank_lastPulseUs;
      cLastMs = g_crank_lastPulseMs;
      interrupts();

  // 3) Calcula RPM já com PPR
  const bool wheelMoving = isMoving(nowMs, wLastMs);
  const bool crankMoving = isMoving(nowMs, cLastMs);

  float wheelRpm = wheelMoving ? (calcRpmFromPulses(wPrevUs, wLastUs) / (float)cfg::WHEEL_PULSES_PER_REV) : 0.0f;
  float crankRpm = crankMoving ? (calcRpmFromPulses(cPrevUs, cLastUs) / (float)cfg::CRANK_PULSES_PER_REV) : 0.0f;

#if DEBUG_SERIAL
  // Log leve para validar sensores (pulsos e movimento) a cada ~LOG_THROTTLE_MS
  {
    static uint32_t lastSenseLog = 0;
    if (nowMs - lastSenseLog >= LOG_THROTTLE_MS) {
      lastSenseLog = nowMs;
      Serial.print("[SENSE] wheelMoving="); Serial.print(wheelMoving ? 1 : 0);
      Serial.print(" rpm="); Serial.print(wheelRpm, 1);
      Serial.print(" lastMs="); Serial.print(wLastMs);
      Serial.print(" crankMoving="); Serial.print(crankMoving ? 1 : 0);
      Serial.print(" rpm="); Serial.print(crankRpm, 1);
      Serial.print(" lastMs="); Serial.print(cLastMs);
      Serial.print(" home="); Serial.print(g_homeStable ? 1 : 0);
      Serial.print(" knobTicks="); Serial.print((int)g_knobTicks);
      Serial.print(" lvl="); Serial.print((int)g_resLevel);
      Serial.println();
    }
  }
#endif

  // 4) Potência
  updateAndNotifyPower(nowMs, wheelRpm, crankRpm);

      // 5) OLED
      updateOled(nowMs, wheelRpm, crankRpm);

      // 6) CSC notify (payload variável)
      if (nowMs - lastSendMs >= cfg::SEND_INTERVAL_MS) {
        lastSendMs = nowMs;

        uint32_t wheelRevs;
        uint16_t wheelEvt;

        uint16_t crankRevs;
        uint16_t crankEvt;

        noInterrupts();
        wheelRevs   = g_wheelRevs;
        wheelEvt    = g_wheelEventTime;

        crankRevs   = g_crankRevs;
        crankEvt    = g_crankEventTime;
        interrupts();

        if (g_connected && !cfg::ENABLE_FTMS && g_cscMeasurement && (wheelMoving || crankMoving)) {
          sendCscMeasurementDynamic(
            wheelMoving, wheelRevs, wheelEvt,
            crankMoving, crankRevs, crankEvt
          );
        }

        // 7) FTMS notify (se habilitado) - só se CCCD 2AD2 estiver ON
        if (cfg::ENABLE_FTMS && g_connected && g_cccdFtms2AD2 && nowMs - g_lastFtmsNotifyMs >= cfg::SEND_INTERVAL_MS) {
          g_lastFtmsNotifyMs = nowMs;
          // FIX B & C: Notificar sempre o payload completo do Indoor Bike Data, incluindo Speed.
          sendIndoorBikeData(wheelRpm, crankRpm, g_powerW_toSend, g_resLevel);
        }
      }

      // 8) ERG Mode controller
      if (cfg::ENABLE_FTMS && g_ergEnabled && g_ftmsControlGranted && nowMs - g_lastErgUpdateMs >= cfg::ERG_UPDATE_MS) {
        g_lastErgUpdateMs = nowMs;

        // Só aplica ERG se estiver pedalando
        if (crankRpm > 5.0f) {
          int error = g_ergTargetWatts - g_powerW_toSend;
          
          // Integral com anti-windup
          g_ergIntegral += error * (cfg::ERG_UPDATE_MS / 1000.0f); // integral no tempo
          if (g_ergIntegral > cfg::ERG_INTEGRAL_MAX) g_ergIntegral = cfg::ERG_INTEGRAL_MAX;
          if (g_ergIntegral < cfg::ERG_INTEGRAL_MIN) g_ergIntegral = cfg::ERG_INTEGRAL_MIN;

          float p_term = cfg::ERG_KP * error;
          float i_term = cfg::ERG_KI * g_ergIntegral;

          float deltaLevel = p_term + i_term;

          // O novo nível é o nível atual + o delta calculado
          // g_resLevel é 0-100, onde 100 é mais pesado.
          int newLevel = lroundf((float)g_resLevel + deltaLevel);
          newLevel = clampi(newLevel, 0, 100);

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
        } else {
          // Se parar de pedalar, congela o integral para não explodir
          // e opcionalmente reduz a resistência para facilitar o reinício.
          // g_stepper.requestTargetLevel(g_resLevel - 5); // Exemplo de aliviar
        }
      }

      delay(1);
    }



