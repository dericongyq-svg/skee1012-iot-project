// src/main.cpp
// ESP32 Smart Rain-Sensing Laundry Cover — Hardware Firmware (UTM SKEE 1012)

// Blynk credentials MUST be included before BlynkSimpleEsp32.h
#include "secrets.h"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "laundry_logic.h"

// ============================================================================
// Pinout Contract (matches diagram.json)
// ============================================================================
constexpr uint8_t PIN_RAIN_POT   = 34; // ADC1 input (rain sensor potentiometer)
constexpr uint8_t PIN_LDR_AO     = 35; // ADC1 input (LDR analog output)
constexpr uint8_t PIN_DHT22      = 4;  // DHT22 temperature & humidity sensor
constexpr uint8_t PIN_SERVO      = 18; // SG90/MG996R cover servo (0° OPEN, 90° CLOSED)
constexpr uint8_t PIN_I2C_SDA    = 21; // I2C LCD SDA
constexpr uint8_t PIN_I2C_SCL    = 22; // I2C LCD SCL
constexpr uint8_t PIN_BTN_MODE   = 25; // AUTO/MANUAL toggle button (INPUT_PULLUP, active LOW)
constexpr uint8_t PIN_BTN_ACT    = 26; // Manual OPEN/CLOSE button (INPUT_PULLUP, active LOW)
constexpr uint8_t PIN_LED_GREEN  = 16; // Cover OPEN / dry indicator
constexpr uint8_t PIN_LED_RED    = 17; // Cover CLOSED / rain/alert indicator
constexpr uint8_t PIN_LED_YELLOW = 19; // MANUAL mode indicator
constexpr uint8_t PIN_BUZZER     = 27; // Piezo buzzer (LEDC channel 4 / Timer 2)

// ============================================================================
// Hardware & Timing Constants
// ============================================================================
constexpr uint32_t SERIAL_BAUD         = 115200UL;
constexpr uint8_t  LCD_I2C_ADDR        = 0x27;
constexpr uint8_t  LCD_COLS            = 16;
constexpr uint8_t  LCD_ROWS            = 2;

constexpr int      SERVO_FREQ_HZ       = 50;
constexpr int      SERVO_MIN_US        = 500;
constexpr int      SERVO_MAX_US        = 2400;

constexpr uint8_t  BUZZER_LEDC_CHANNEL = 4;    // LEDC Timer 2 (isolated from ESP32Servo Timer 0)
constexpr uint8_t  BUZZER_LEDC_RES_BIT = 8;
constexpr uint32_t BUZZER_BASE_FREQ_HZ = 2000;
constexpr uint32_t BEEP_AUTO_FREQ_HZ   = 2200;
constexpr uint32_t BEEP_WARN_FREQ_HZ   = 1800;
constexpr uint32_t BEEP_ON_MS          = 120UL;
constexpr uint32_t BEEP_GAP_MS         = 80UL;

constexpr uint8_t  ADC_SAMPLES         = 4;
constexpr int      POT_RAIN_DELTA_MIN  = 3;
constexpr uint32_t DEBOUNCE_MS         = 50UL;
constexpr uint32_t DHT_POLL_MS         = 2000UL;
constexpr uint32_t LCD_REFRESH_MS      = 250UL;
constexpr uint32_t TELEMETRY_MS        = 1000UL;
constexpr uint32_t BLYNK_SYNC_MS       = 2000UL;
constexpr uint32_t BLYNK_MIN_BURST_MS  = 350UL;

constexpr uint8_t  DHT_MAX_FAILS       = 3;
constexpr uint32_t SERVO_SETTLE_MS     = 800UL;
constexpr char     WIFI_SSID[]         = "Wokwi-GUEST";
constexpr char     WIFI_PASS[]         = "";
constexpr uint8_t  WIFI_CHANNEL        = 6;
constexpr uint32_t WIFI_RETRY_MS       = 10000UL;

// ============================================================================
// Non-Blocking Pushbutton Debouncer (INPUT_PULLUP, active LOW)
// ============================================================================
struct DebouncedButton {
  uint8_t  pin          = 0;
  bool     stableHigh   = true;
  bool     lastRawHigh  = true;
  uint32_t lastChangeMs = 0;

  void begin(uint8_t gpioPin) {
    pin = gpioPin;
    pinMode(pin, INPUT_PULLUP);
    const bool initialHigh = (digitalRead(pin) == HIGH);
    stableHigh   = initialHigh;
    lastRawHigh  = initialHigh;
    lastChangeMs = millis();
  }

  // Returns true once per confirmed HIGH -> LOW press edge.
  bool pollPressed(uint32_t nowMs) {
    const bool rawHigh = (digitalRead(pin) == HIGH);
    if (rawHigh != lastRawHigh) {
      lastRawHigh  = rawHigh;
      lastChangeMs = nowMs;
    }

    if (static_cast<uint32_t>(nowMs - lastChangeMs) >= DEBOUNCE_MS) {
      if (rawHigh != stableHigh) {
        const bool prevHigh = stableHigh;
        stableHigh = rawHigh;
        if (prevHigh && !stableHigh) {
          return true;
        }
      }
    }
    return false;
  }
};

// ============================================================================
// Non-Blocking Buzzer State Machine (LEDC Channel 4 / Timer 2)
// ============================================================================
class NonBlockingBuzzer {
public:
  void begin(uint8_t pin, uint8_t channel) {
    pin_     = pin;
    channel_ = channel;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(pin_, BUZZER_BASE_FREQ_HZ, BUZZER_LEDC_RES_BIT, channel_);
#else
    ledcSetup(channel_, BUZZER_BASE_FREQ_HZ, BUZZER_LEDC_RES_BIT);
    ledcAttachPin(pin_, channel_);
#endif
    writeTone(0);
    state_ = State::IDLE;
  }

  void trigger(BuzzerEvent event, uint32_t nowMs) {
    if (event == BuzzerEvent::AUTO_CLOSE_ALERT) {
      freqHz_      = BEEP_AUTO_FREQ_HZ;
      twoBeeps_    = true;
      state_       = State::BEEP1_ON;
      stepStartMs_ = nowMs;
      writeTone(freqHz_);
    } else if (event == BuzzerEvent::MANUAL_RAIN_WARN) {
      freqHz_      = BEEP_WARN_FREQ_HZ;
      twoBeeps_    = false;
      state_       = State::BEEP1_ON;
      stepStartMs_ = nowMs;
      writeTone(freqHz_);
    }
  }

  void update(uint32_t nowMs) {
    switch (state_) {
      case State::IDLE:
        break;

      case State::BEEP1_ON:
        if (static_cast<uint32_t>(nowMs - stepStartMs_) >= BEEP_ON_MS) {
          writeTone(0);
          if (twoBeeps_) {
            state_       = State::GAP_OFF;
            stepStartMs_ = nowMs;
          } else {
            state_ = State::IDLE;
          }
        }
        break;

      case State::GAP_OFF:
        if (static_cast<uint32_t>(nowMs - stepStartMs_) >= BEEP_GAP_MS) {
          writeTone(freqHz_);
          state_       = State::BEEP2_ON;
          stepStartMs_ = nowMs;
        }
        break;

      case State::BEEP2_ON:
        if (static_cast<uint32_t>(nowMs - stepStartMs_) >= BEEP_ON_MS) {
          writeTone(0);
          state_ = State::IDLE;
        }
        break;
    }
  }

private:
  enum class State { IDLE, BEEP1_ON, GAP_OFF, BEEP2_ON };

  void writeTone(uint32_t freqHz) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteTone(pin_, freqHz);
#else
    ledcWriteTone(channel_, static_cast<double>(freqHz));
#endif
  }

  uint8_t  pin_         = PIN_BUZZER;
  uint8_t  channel_     = BUZZER_LEDC_CHANNEL;
  State    state_       = State::IDLE;
  uint32_t freqHz_      = 0;
  bool     twoBeeps_    = false;
  uint32_t stepStartMs_ = 0;
};

// ============================================================================
// Global Hardware & Controller Instances
// ============================================================================
static Servo             coverServo;
static DHT               dht(PIN_DHT22, DHT22);
static LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
static DebouncedButton   btnMode;
static DebouncedButton   btnAct;
static NonBlockingBuzzer buzzer;
static LaundryController controller;

static SensorInput sensorInput = {0, 100, 25.0f, 50.0f, false};

static uint32_t lastDhtMs       = 0;
static uint32_t lastLcdMs       = 0;
static uint32_t lastTelemetryMs = 0;
static uint32_t lastBlynkSyncMs = 0;

static int      lastServoAngle    = -1;
static uint8_t  dhtFailCount      = 0;
static bool     servoAttached     = false;
static uint32_t servoMoveMs       = 0;
static uint32_t lastWifiTryMs     = 0;
static bool     wifiWasConnected  = false;
static bool     blynkInputPending = false;
static bool     blynkForceSync    = false;

static int      remoteRainPct     = 0;
static bool     remoteRainActive  = false;
static int      lastPotRainPct    = 0;
static bool     potRainDirty      = false;
static bool     hasSentInitialV2  = false;

static char prevLcdRow0[17] = "";
static char prevLcdRow1[17] = "";

static bool          hasTelemetry = false;
static ControlMode   lastMode     = ControlMode::AUTO;
static CoverState    lastCover    = CoverState::OPEN;
static WeatherReason lastReason   = WeatherReason::DRY;

// ============================================================================
// Blynk Virtual Pin Handlers (Phone -> ESP32)
// ============================================================================
// V0: Mode Switch (0 = AUTO, 1 = MANUAL)
BLYNK_WRITE(V0) {
  const ControlMode requested = (param.asInt() != 0) ? ControlMode::MANUAL : ControlMode::AUTO;
  if (requested != controller.mode()) {
    controller.onModeButton(millis());
    blynkInputPending = true;
    blynkForceSync    = true;
  }
}

// V1: Manual Cover Switch (0 = OPEN, 1 = CLOSED)
BLYNK_WRITE(V1) {
  const CoverState requested = (param.asInt() != 0) ? CoverState::CLOSED : CoverState::OPEN;
  if (controller.mode() == ControlMode::MANUAL) {
    if (requested != controller.cover()) {
      controller.onActButton(millis());
      blynkInputPending = true;
      blynkForceSync    = true;
    }
  } else {
    // In AUTO mode, show LCD hint and snap phone V1 switch back to real cover state
    controller.onActButton(millis());
    blynkInputPending = true;
    blynkForceSync    = true;
  }
}

// V2: Remote Rain % (0..100) from Godot / Blynk Cloud
BLYNK_WRITE(V2) {
  remoteRainPct     = laundry_detail::clampInt(param.asInt(), 0, 100);
  remoteRainActive  = true;
  blynkInputPending = true;
  blynkForceSync    = true;
}

BLYNK_CONNECTED() {
  Serial.println("[Blynk] Connected to Blynk.Cloud!");
  Blynk.syncVirtual(V2);
  blynkForceSync  = true;
  lastBlynkSyncMs = millis();
}

// ============================================================================
// Helper Functions
// ============================================================================
static int readSmoothedAdc(uint8_t pin) {
  int sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; ++i) {
    sum += analogRead(pin);
  }
  return sum / ADC_SAMPLES;
}

static void pollDht22(SensorInput& input) {
  const float humidity = dht.readHumidity();
  const float tempC    = dht.readTemperature();

  if (!std::isnan(tempC) && !std::isnan(humidity)) {
    input.tempC    = tempC;
    input.humidity = humidity;
    input.dhtValid = true;
    dhtFailCount   = 0;
  } else {
    if (dhtFailCount < DHT_MAX_FAILS) {
      ++dhtFailCount;
    }
    if (dhtFailCount >= DHT_MAX_FAILS) {
      input.dhtValid = false;
    }
  }
}

static const char* modeToStr(ControlMode mode) {
  return (mode == ControlMode::AUTO) ? "AUTO" : "MANUAL";
}

static const char* coverToStr(CoverState cover) {
  return (cover == CoverState::OPEN) ? "OPEN" : "CLOSED";
}

static const char* reasonToStr(WeatherReason reason) {
  switch (reason) {
    case WeatherReason::DRY:     return "DRY";
    case WeatherReason::RAIN:    return "RAIN";
    case WeatherReason::HUMID:   return "HUMID";
    case WeatherReason::DARK:    return "DARK";
    case WeatherReason::DHT_ERR: return "DHT_ERR";
  }
  return "UNKNOWN";
}

static void commandServo(int angleDeg, uint32_t nowMs) {
  if (!servoAttached) {
    coverServo.setPeriodHertz(SERVO_FREQ_HZ);
    coverServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
    servoAttached = coverServo.attached();
  }
  if (servoAttached) {
    coverServo.write(angleDeg);
    lastServoAngle = angleDeg;
    servoMoveMs    = nowMs;
  }
}

static void updateServoAutoDetach(uint32_t nowMs) {
  if (servoAttached &&
      static_cast<uint32_t>(nowMs - servoMoveMs) >= SERVO_SETTLE_MS) {
    coverServo.detach();
    pinMode(PIN_SERVO, OUTPUT);
    digitalWrite(PIN_SERVO, LOW);
    servoAttached = false;
  }
}

static void publishIoTAlert(const SensorInput& in,
                            const ControllerOutput& out,
                            uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  char tempBuf[12];
  char humBuf[12];
  if (in.dhtValid) {
    std::snprintf(tempBuf, sizeof(tempBuf), "%.1f", in.tempC);
    std::snprintf(humBuf, sizeof(humBuf), "%.1f", in.humidity);
  } else {
    std::strcpy(tempBuf, "null");
    std::strcpy(humBuf, "null");
  }
  Serial.printf(
      "{\"iot_alert\":true,\"t_ms\":%lu,\"mode\":\"%s\",\"cover\":\"%s\","
      "\"rain\":%d,\"light\":%d,\"temp\":%s,\"hum\":%s,\"reason\":\"%s\"}\n",
      static_cast<unsigned long>(nowMs),
      modeToStr(out.mode),
      coverToStr(out.cover),
      in.rainPct,
      in.lightPct,
      tempBuf,
      humBuf,
      reasonToStr(out.reason));
}

// Push live telemetry & switches to Blynk.Cloud (V0-V6), respecting rate limits.
static void syncBlynkIfNeeded(const SensorInput& in,
                              const ControllerOutput& out,
                              uint32_t nowMs,
                              bool stateChanged) {
  if (!Blynk.connected()) {
    return;
  }

  const uint32_t elapsed = static_cast<uint32_t>(nowMs - lastBlynkSyncMs);
  const bool periodicDue = (elapsed >= BLYNK_SYNC_MS);
  const bool eventDue    = (stateChanged || blynkForceSync) && (elapsed >= BLYNK_MIN_BURST_MS);

  if (!periodicDue && !eventDue) {
    return;
  }

  Blynk.virtualWrite(V0, (out.mode == ControlMode::MANUAL) ? 1 : 0);
  Blynk.virtualWrite(V1, (out.cover == CoverState::CLOSED) ? 1 : 0);
  if (!remoteRainActive && (potRainDirty || !hasSentInitialV2)) {
    Blynk.virtualWrite(V2, in.rainPct);
    potRainDirty     = false;
    hasSentInitialV2 = true;
  }
  if (in.dhtValid) {
    Blynk.virtualWrite(V3, in.tempC);
    Blynk.virtualWrite(V4, in.humidity);
  }
  Blynk.virtualWrite(V5, in.lightPct);

  char statusBuf[48];
  std::snprintf(statusBuf, sizeof(statusBuf), "%s | %s | %s",
                modeToStr(out.mode),
                coverToStr(out.cover),
                reasonToStr(out.reason));
  Blynk.virtualWrite(V6, statusBuf);

  blynkForceSync  = false;
  lastBlynkSyncMs = nowMs;
}

// Returns true on the single tick where Wi-Fi transitions to WL_CONNECTED.
static bool maintainWifiNonBlocking(const SensorInput& in,
                                    const ControllerOutput& out,
                                    uint32_t nowMs) {
  const wl_status_t status = WiFi.status();
  if (status == WL_CONNECTED) {
    if (!wifiWasConnected) {
      wifiWasConnected = true;
      Serial.printf("[WiFi] Connected! SSID=%s IP=%s\n",
                    WIFI_SSID,
                    WiFi.localIP().toString().c_str());
      publishIoTAlert(in, out, nowMs);
      return true;
    }
    return false;
  }

  if (wifiWasConnected) {
    wifiWasConnected = false;
    Serial.println("[WiFi] Disconnected — auto-reconnecting...");
    lastWifiTryMs = nowMs;
    return false;
  }

  if (static_cast<uint32_t>(nowMs - lastWifiTryMs) >= WIFI_RETRY_MS) {
    lastWifiTryMs = nowMs;
    if (status == WL_NO_SSID_AVAIL || status == WL_CONNECT_FAILED) {
      WiFi.disconnect(false);
      WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
    } else {
      WiFi.reconnect();
    }
  }
  return false;
}

static void updateLcdIfNeeded(const ControllerOutput& out, uint32_t nowMs, bool forceImmediate) {
  char row0[17];
  char row1[17];
  std::snprintf(row0, sizeof(row0), "%-16.16s", out.lcdRow0);
  std::snprintf(row1, sizeof(row1), "%-16.16s", out.lcdRow1);

  const bool row0Changed = (std::strcmp(row0, prevLcdRow0) != 0);
  const bool row1Changed = (std::strcmp(row1, prevLcdRow1) != 0);
  const bool timerDue    = (static_cast<uint32_t>(nowMs - lastLcdMs) >= LCD_REFRESH_MS);

  if (!row0Changed && !row1Changed) {
    return;
  }
  if (!forceImmediate && !timerDue) {
    return;
  }

  if (row0Changed) {
    lcd.setCursor(0, 0);
    lcd.print(row0);
    std::strncpy(prevLcdRow0, row0, sizeof(prevLcdRow0) - 1);
    prevLcdRow0[16] = '\0';
  }

  if (row1Changed) {
    lcd.setCursor(0, 1);
    lcd.print(row1);
    std::strncpy(prevLcdRow1, row1, sizeof(prevLcdRow1) - 1);
    prevLcdRow1[16] = '\0';
  }

  lastLcdMs = nowMs;
}

static void printTelemetryIfNeeded(const SensorInput& in,
                                   const ControllerOutput& out,
                                   uint32_t nowMs,
                                   bool wifiJustConnected) {
  const bool stateChanged =
      !hasTelemetry ||
      (out.mode != lastMode) ||
      (out.cover != lastCover) ||
      (out.reason != lastReason);
  const bool timerDue = (static_cast<uint32_t>(nowMs - lastTelemetryMs) >= TELEMETRY_MS);

  if (!stateChanged && !timerDue) {
    return;
  }

  const float timeSec = static_cast<float>(nowMs) / 1000.0f;
  if (in.dhtValid) {
    Serial.printf("[t=%.1fs] MODE=%s COVER=%s(%ddeg) RAIN=%d%% LIGHT=%d%% T=%.1fC H=%.1f%% REASON=%s\n",
                  timeSec,
                  modeToStr(out.mode),
                  coverToStr(out.cover),
                  out.servoAngle,
                  in.rainPct,
                  in.lightPct,
                  in.tempC,
                  in.humidity,
                  reasonToStr(out.reason));
  } else {
    Serial.printf("[t=%.1fs] MODE=%s COVER=%s(%ddeg) RAIN=%d%% LIGHT=%d%% T=ERR H=ERR REASON=%s\n",
                  timeSec,
                  modeToStr(out.mode),
                  coverToStr(out.cover),
                  out.servoAngle,
                  in.rainPct,
                  in.lightPct,
                  reasonToStr(out.reason));
  }

  if (stateChanged && !wifiJustConnected) {
    publishIoTAlert(in, out, nowMs);
  }

  hasTelemetry    = true;
  lastMode        = out.mode;
  lastCover       = out.cover;
  lastReason      = out.reason;
  lastTelemetryMs = nowMs;
}

// ============================================================================
// Arduino Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.println();
  Serial.println("============================================================");
  Serial.println("  ESP32 Smart Rain-Sensing Laundry Cover (UTM SKEE 1012)");
  Serial.println("  Mode: Non-Blocking FSM + Blynk IoT | Servo T0 | Buzzer Ch4");
  Serial.println("============================================================");

  // ADC configuration (12-bit, 0..3.3V full-scale attenuation)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_RAIN_POT, INPUT);
  pinMode(PIN_LDR_AO, INPUT);

  // Indicator LEDs
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_LED_YELLOW, LOW);

  // Debounced pushbuttons
  btnMode.begin(PIN_BTN_MODE);
  btnAct.begin(PIN_BTN_ACT);

  // Non-blocking Wi-Fi + Blynk configuration (never blocks local controls)
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
  lastWifiTryMs = millis();
  Blynk.config(BLYNK_AUTH_TOKEN);

  // Servo on LEDC Timer 0 ONLY (auto-detaches after SERVO_SETTLE_MS to save power)
  ESP32PWM::allocateTimer(0);
  coverServo.setPeriodHertz(SERVO_FREQ_HZ);

  // Buzzer on LEDC Channel 4 (Timer 2 — conflict-free with ESP32Servo Timer 0)
  buzzer.begin(PIN_BUZZER, BUZZER_LEDC_CHANNEL);

  // I2C 16x2 LCD
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  lcd.init();
  lcd.backlight();
  lcd.clear();

  // DHT22 initial read
  dht.begin();
  const uint32_t nowMs = millis();
  pollDht22(sensorInput);
  lastDhtMs = nowMs;

  // Initial analog readings & controller sync
  lastPotRainPct       = mapRainAdcToPct(readSmoothedAdc(PIN_RAIN_POT));
  sensorInput.rainPct  = lastPotRainPct;
  sensorInput.lightPct = mapLdrAdcToLightPct(readSmoothedAdc(PIN_LDR_AO));

  const ControllerOutput out = controller.update(sensorInput, nowMs);
  commandServo(out.servoAngle, nowMs);

  digitalWrite(PIN_LED_GREEN,  out.greenLed  ? HIGH : LOW);
  digitalWrite(PIN_LED_RED,    out.redLed    ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, out.yellowLed ? HIGH : LOW);

  updateLcdIfNeeded(out, nowMs, true);
  printTelemetryIfNeeded(sensorInput, out, nowMs, false);
}

void loop() {
  const uint32_t nowMs = millis();

  // 0. Service Blynk IoT when Wi-Fi is connected (non-blocking)
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  }

  // 1. Poll debounced pushbuttons (poll both first; prioritize MODE on simultaneous press)
  const bool modePressed = btnMode.pollPressed(nowMs);
  const bool actPressed  = btnAct.pollPressed(nowMs);
  if (modePressed) {
    controller.onModeButton(nowMs);
  } else if (actPressed) {
    controller.onActButton(nowMs);
  }

  // 2. Poll DHT22 every 2000 ms (non-blocking, tolerates up to 2 transient NaN reads)
  if (static_cast<uint32_t>(nowMs - lastDhtMs) >= DHT_POLL_MS) {
    lastDhtMs = nowMs;
    pollDht22(sensorInput);
  }

  // 3. Read smoothed 4-sample ADC inputs (local pot overrides remote V2 only when moved >= 3%)
  const int potRainPct = mapRainAdcToPct(readSmoothedAdc(PIN_RAIN_POT));
  if (std::abs(potRainPct - lastPotRainPct) >= POT_RAIN_DELTA_MIN) {
    lastPotRainPct   = potRainPct;
    remoteRainActive = false;
    potRainDirty     = true;
    blynkForceSync   = true;
  }
  sensorInput.rainPct  = remoteRainActive ? remoteRainPct : potRainPct;
  sensorInput.lightPct = mapLdrAdcToLightPct(readSmoothedAdc(PIN_LDR_AO));

  // 4. Advance pure laundry controller FSM
  const ControllerOutput out = controller.update(sensorInput, nowMs);
  const bool stateChanged =
      !hasTelemetry ||
      (out.mode != lastMode) ||
      (out.cover != lastCover) ||
      (out.reason != lastReason);

  // 5. Update servo only when target angle changes, auto-detach after settle, maintain Wi-Fi
  if (out.servoAngle != lastServoAngle) {
    commandServo(out.servoAngle, nowMs);
  }
  updateServoAutoDetach(nowMs);
  const bool wifiJustConnected = maintainWifiNonBlocking(sensorInput, out, nowMs);

  // 6. Update status LEDs
  digitalWrite(PIN_LED_GREEN,  out.greenLed  ? HIGH : LOW);
  digitalWrite(PIN_LED_RED,    out.redLed    ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, out.yellowLed ? HIGH : LOW);

  // 7. Trigger and advance non-blocking buzzer state machine
  if (out.buzzer != BuzzerEvent::NONE) {
    buzzer.trigger(out.buzzer, nowMs);
  }
  buzzer.update(nowMs);

  // 8. Flicker-free, rate-limited LCD update
  const bool forceLcd = modePressed || actPressed || blynkInputPending ||
                        (out.mode != lastMode) || (out.cover != lastCover);
  blynkInputPending = false;
  updateLcdIfNeeded(out, nowMs, forceLcd);

  // 9. Sync live telemetry & switches to Blynk.Cloud (V0-V6)
  syncBlynkIfNeeded(sensorInput, out, nowMs, stateChanged);

  // 10. Serial telemetry (every 1000 ms or immediately on mode/cover/reason change)
  printTelemetryIfNeeded(sensorInput, out, nowMs, wifiJustConnected);
}
