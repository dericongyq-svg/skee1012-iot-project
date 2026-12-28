#include "laundry_logic.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {

int g_totalTests = 0;
int g_failedTests = 0;
bool g_currentTestFailed = false;

#define EXPECT_TRUE(cond)                                                                      \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::printf("  [FAIL] %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond);     \
            g_currentTestFailed = true;                                                        \
        }                                                                                      \
    } while (0)

#define EXPECT_FALSE(cond) EXPECT_TRUE(!(cond))

#define EXPECT_EQ_INT(expected, actual)                                                        \
    do {                                                                                       \
        const int _e = (expected);                                                             \
        const int _a = (actual);                                                               \
        if (_e != _a) {                                                                        \
            std::printf("  [FAIL] %s:%d: expected %d, got %d (%s)\n",                          \
                        __FILE__, __LINE__, _e, _a, #actual);                                  \
            g_currentTestFailed = true;                                                        \
        }                                                                                      \
    } while (0)

#define EXPECT_STREQ(expected, actual)                                                         \
    do {                                                                                       \
        const char* _e = (expected);                                                           \
        const char* _a = (actual);                                                             \
        if (std::strcmp(_e, _a) != 0) {                                                        \
            std::printf("  [FAIL] %s:%d: expected \"%s\", got \"%s\"\n",                       \
                        __FILE__, __LINE__, _e, _a);                                           \
            g_currentTestFailed = true;                                                        \
        }                                                                                      \
    } while (0)

SensorInput makeDryInput() {
    SensorInput in;
    in.rainPct = 0;
    in.lightPct = 80;
    in.tempC = 30.0f;
    in.humidity = 60.0f;
    in.dhtValid = true;
    return in;
}

void test_ldr_polarity_mapping() {
    EXPECT_EQ_INT(100, mapLdrAdcToLightPct(0));
    EXPECT_EQ_INT(0, mapLdrAdcToLightPct(4095));
    EXPECT_EQ_INT(50, mapLdrAdcToLightPct(2048));
    EXPECT_EQ_INT(75, mapLdrAdcToLightPct(1024));
    EXPECT_EQ_INT(25, mapLdrAdcToLightPct(3071));
    EXPECT_EQ_INT(100, mapLdrAdcToLightPct(-500));
    EXPECT_EQ_INT(0, mapLdrAdcToLightPct(5000));
}

void test_rain_adc_mapping() {
    EXPECT_EQ_INT(0, mapRainAdcToPct(0));
    EXPECT_EQ_INT(100, mapRainAdcToPct(4095));
    EXPECT_EQ_INT(50, mapRainAdcToPct(2048));
    EXPECT_EQ_INT(25, mapRainAdcToPct(1024));
    EXPECT_EQ_INT(75, mapRainAdcToPct(3071));
    EXPECT_EQ_INT(0, mapRainAdcToPct(-100));
    EXPECT_EQ_INT(100, mapRainAdcToPct(9999));
}

void test_auto_close_on_rain_with_500ms_debounce() {
    LaundryController ctrl;
    EXPECT_TRUE(ctrl.mode() == ControlMode::AUTO);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);

    SensorInput dry = makeDryInput();
    ControllerOutput out = ctrl.update(dry, 0);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_EQ_INT(0, out.servoAngle);
    EXPECT_TRUE(out.greenLed);
    EXPECT_FALSE(out.redLed);
    EXPECT_FALSE(out.yellowLed);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);
    EXPECT_TRUE(out.reason == WeatherReason::DRY);

    // Brief rain spike (< 500 ms) should NOT close and should reset debounce timer.
    SensorInput rain = dry;
    rain.rainPct = 40;
    out = ctrl.update(rain, 100);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = ctrl.update(rain, 500);  // 400 ms elapsed
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = ctrl.update(dry, 550);   // Clears before 500 ms -> resets timer
    EXPECT_TRUE(out.cover == CoverState::OPEN);

    // Sustained rain for 500 ms closes cover with one-shot AUTO_CLOSE_ALERT.
    out = ctrl.update(rain, 1000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = ctrl.update(rain, 1499);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);

    out = ctrl.update(rain, 1500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_EQ_INT(90, out.servoAngle);
    EXPECT_FALSE(out.greenLed);
    EXPECT_TRUE(out.redLed);
    EXPECT_TRUE(out.reason == WeatherReason::RAIN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);

    // Next update must not re-emit the one-shot alert.
    out = ctrl.update(rain, 1550);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);

    // Verify uint32_t millis() wrap-around safety near UINT32_MAX.
    LaundryController wrapCtrl;
    const uint32_t start = 0xFFFFFF00u;
    out = wrapCtrl.update(rain, start);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = wrapCtrl.update(rain, static_cast<uint32_t>(start + 499u));
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = wrapCtrl.update(rain, static_cast<uint32_t>(start + 500u));
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);
}

void test_auto_close_on_high_humidity_and_darkness() {
    // High humidity trigger
    {
        LaundryController ctrl;
        SensorInput humid = makeDryInput();
        humid.humidity = 85.0f;

        ControllerOutput out = ctrl.update(humid, 100);
        EXPECT_TRUE(out.cover == CoverState::OPEN);
        EXPECT_TRUE(out.reason == WeatherReason::HUMID);

        out = ctrl.update(humid, 599);
        EXPECT_TRUE(out.cover == CoverState::OPEN);

        out = ctrl.update(humid, 600);
        EXPECT_TRUE(out.cover == CoverState::CLOSED);
        EXPECT_TRUE(out.reason == WeatherReason::HUMID);
        EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);
    }

    // Darkness trigger
    {
        LaundryController ctrl;
        SensorInput dark = makeDryInput();
        dark.lightPct = 20;

        ControllerOutput out = ctrl.update(dark, 200);
        EXPECT_TRUE(out.cover == CoverState::OPEN);
        EXPECT_TRUE(out.reason == WeatherReason::DARK);

        out = ctrl.update(dark, 700);
        EXPECT_TRUE(out.cover == CoverState::CLOSED);
        EXPECT_TRUE(out.reason == WeatherReason::DARK);
        EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);
    }

    // Reason priority: RAIN > HUMID > DARK
    {
        LaundryController ctrl;
        SensorInput allBad = makeDryInput();
        allBad.rainPct = 30;
        allBad.humidity = 90.0f;
        allBad.lightPct = 10;
        ControllerOutput out = ctrl.update(allBad, 0);
        EXPECT_TRUE(out.reason == WeatherReason::RAIN);

        allBad.rainPct = 10;
        out = ctrl.update(allBad, 100);
        EXPECT_TRUE(out.reason == WeatherReason::HUMID);

        allBad.humidity = 70.0f;
        out = ctrl.update(allBad, 200);
        EXPECT_TRUE(out.reason == WeatherReason::DARK);
    }
}

void test_hysteresis_prevents_chattering() {
    LaundryController ctrl;

    // Deadband while OPEN: rain=25 (20..30), humidity=80 (78..85), light=25 (20..30) -> stay OPEN
    SensorInput deadband = makeDryInput();
    deadband.rainPct = 25;
    deadband.humidity = 80.0f;
    deadband.lightPct = 25;

    ControllerOutput out = ctrl.update(deadband, 0);
    out = ctrl.update(deadband, 5000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.reason == WeatherReason::DRY);

    // Trigger close via rain
    SensorInput rain = makeDryInput();
    rain.rainPct = 35;
    ctrl.update(rain, 6000);
    out = ctrl.update(rain, 6500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    // Deadband while CLOSED: each individual sensor in deadband must prevent reopen
    SensorInput rainDeadband = makeDryInput();
    rainDeadband.rainPct = 25;
    ctrl.update(rainDeadband, 7000);
    out = ctrl.update(rainDeadband, 12000);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    SensorInput humDeadband = makeDryInput();
    humDeadband.humidity = 80.0f;
    ctrl.update(humDeadband, 13000);
    out = ctrl.update(humDeadband, 18000);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    SensorInput lightDeadband = makeDryInput();
    lightDeadband.lightPct = 25;
    ctrl.update(lightDeadband, 19000);
    out = ctrl.update(lightDeadband, 24000);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    // Exactly at reopen boundaries (rain=20, humidity=78, light=30) for 3000 ms -> reopens
    SensorInput clearBoundary = makeDryInput();
    clearBoundary.rainPct = 20;
    clearBoundary.humidity = 78.0f;
    clearBoundary.lightPct = 30;
    ctrl.update(clearBoundary, 25000);
    out = ctrl.update(clearBoundary, 27999);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    out = ctrl.update(clearBoundary, 28000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);
}

void test_reopen_timer_resets_on_weather_return() {
    LaundryController ctrl;
    SensorInput rain = makeDryInput();
    rain.rainPct = 50;
    SensorInput clear = makeDryInput();

    // Close cover
    ctrl.update(rain, 0);
    ControllerOutput out = ctrl.update(rain, 500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    // Clear for 2500 ms -> still CLOSED
    ctrl.update(clear, 1000);
    out = ctrl.update(clear, 3500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);

    // Weather returns briefly -> resets reopen timer
    ctrl.update(rain, 3600);
    EXPECT_TRUE(ctrl.cover() == CoverState::CLOSED);

    // Clear resumes at 3700 ms -> must wait full 3000 ms (until 6700 ms)
    ctrl.update(clear, 3700);
    out = ctrl.update(clear, 6699);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    out = ctrl.update(clear, 6700);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);
}

void test_dht_nan_handling() {
    LaundryController ctrl;
    SensorInput badDht;
    badDht.rainPct = 0;
    badDht.lightPct = 85;
    badDht.tempC = std::numeric_limits<float>::quiet_NaN();
    badDht.humidity = std::numeric_limits<float>::quiet_NaN();
    badDht.dhtValid = false;

    ControllerOutput out = ctrl.update(badDht, 0);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.reason == WeatherReason::DHT_ERR);
    EXPECT_STREQ("DHT ERR   L: 85%", out.lcdRow1);

    // Even if dhtValid is mistakenly true with NaN values, treat as invalid and do not close
    SensorInput nanWithTrue = badDht;
    nanWithTrue.dhtValid = true;
    out = ctrl.update(nanWithTrue, 1000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.reason == WeatherReason::DHT_ERR);
    EXPECT_STREQ("DHT ERR   L: 85%", out.lcdRow1);

    // High humidity value ignored when dhtValid == false
    SensorInput invalidHighHum = badDht;
    invalidHighHum.tempC = 30.0f;
    invalidHighHum.humidity = 99.0f;
    invalidHighHum.dhtValid = false;
    ctrl.update(invalidHighHum, 2000);
    out = ctrl.update(invalidHighHum, 3000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.reason == WeatherReason::DHT_ERR);

    // Rain still closes cover even when DHT is invalid (RAIN > DHT_ERR)
    SensorInput rainBadDht = badDht;
    rainBadDht.rainPct = 45;
    ctrl.update(rainBadDht, 4000);
    out = ctrl.update(rainBadDht, 4500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.reason == WeatherReason::RAIN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);

    // Cover still reopens when rain clears & light is bright despite !dhtValid
    ctrl.update(badDht, 5000);
    out = ctrl.update(badDht, 7999);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    out = ctrl.update(badDht, 8000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.reason == WeatherReason::DHT_ERR);
}

void test_manual_mode_toggle_and_act_control() {
    LaundryController ctrl;
    SensorInput rain = makeDryInput();
    rain.rainPct = 60;

    // Start pending AUTO close timer at t=0
    ctrl.update(rain, 0);

    // Switch to MANUAL preserves OPEN state
    ctrl.onModeButton(200);
    EXPECT_TRUE(ctrl.mode() == ControlMode::MANUAL);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);

    ControllerOutput out = ctrl.update(rain, 1000);
    EXPECT_TRUE(out.mode == ControlMode::MANUAL);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.yellowLed);
    EXPECT_TRUE(out.greenLed);
    EXPECT_FALSE(out.redLed);

    // ACT immediately toggles OPEN -> CLOSED -> OPEN
    ctrl.onActButton(1100);
    EXPECT_TRUE(ctrl.cover() == CoverState::CLOSED);
    out = ctrl.update(rain, 1100);
    EXPECT_EQ_INT(90, out.servoAngle);
    EXPECT_TRUE(out.redLed);
    EXPECT_FALSE(out.greenLed);

    ctrl.onActButton(1200);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);
    out = ctrl.update(rain, 1200);
    EXPECT_EQ_INT(0, out.servoAngle);

    // Switch back to AUTO preserves OPEN and resets pending timers
    ctrl.onModeButton(2000);
    EXPECT_TRUE(ctrl.mode() == ControlMode::AUTO);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);

    // Rain must sustain a full 500 ms from first AUTO update after switch
    out = ctrl.update(rain, 2000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_FALSE(out.yellowLed);
    out = ctrl.update(rain, 2499);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = ctrl.update(rain, 2500);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);
}

void test_act_button_in_auto_shows_hint() {
    LaundryController ctrl;
    SensorInput dry = makeDryInput();

    ctrl.onActButton(1000);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);

    ControllerOutput out = ctrl.update(dry, 1000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);

    out = ctrl.update(dry, 2499);
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);

    out = ctrl.update(dry, 2500);
    EXPECT_STREQ("AUTO OPEN R:  0%", out.lcdRow0);

    // Switching to MANUAL while hint is active clears the hint immediately
    ctrl.onActButton(3000);
    out = ctrl.update(dry, 3100);
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);

    ctrl.onModeButton(3200);
    out = ctrl.update(dry, 3200);
    EXPECT_STREQ("MAN  OPEN R:  0%", out.lcdRow0);
}

void test_manual_open_rain_warning() {
    LaundryController ctrl;
    ctrl.onModeButton(0);  // MANUAL + OPEN

    SensorInput dry = makeDryInput();
    SensorInput rain = makeDryInput();
    rain.rainPct = 30;

    // Dry in MANUAL + OPEN -> no warning
    ControllerOutput out = ctrl.update(dry, 100);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);

    // Rain detected -> immediate warning, cover stays OPEN
    out = ctrl.update(rain, 1000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);

    // No repeat before 5000 ms
    out = ctrl.update(rain, 5999);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);

    // Repeats at 5000 ms
    out = ctrl.update(rain, 6000);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);

    // Clearing rain resets warning timer so next rain warns immediately
    out = ctrl.update(dry, 6500);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);
    out = ctrl.update(rain, 7000);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);

    // Closing cover stops warning and resets timer
    ctrl.onActButton(7100);  // MANUAL + CLOSED
    out = ctrl.update(rain, 7200);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);

    // Reopening while raining warns immediately again
    ctrl.onActButton(7300);  // MANUAL + OPEN
    out = ctrl.update(rain, 7400);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);
}

void test_lcd_rows_never_exceed_16_chars() {
    const int rainVals[] = {-10, 0, 5, 30, 100, 150};
    const int lightVals[] = {-5, 0, 20, 100, 200};
    const float tempVals[] = {-500.0f, -99.0f, -40.0f, 0.0f, 30.4f, 125.0f, 9999.0f,
                              std::numeric_limits<float>::quiet_NaN()};
    const float humVals[] = {-10.0f, 0.0f, 62.3f, 85.0f, 100.0f, 500.0f,
                             std::numeric_limits<float>::quiet_NaN()};
    const bool validVals[] = {true, false};

    LaundryController ctrl;
    uint32_t t = 0;
    for (int m = 0; m < 2; ++m) {
        if (m == 1) {
            ctrl.onModeButton(t);
        }
        for (int r : rainVals) {
            for (int l : lightVals) {
                for (float tc : tempVals) {
                    for (float h : humVals) {
                        for (bool v : validVals) {
                            SensorInput in{r, l, tc, h, v};
                            ControllerOutput out = ctrl.update(in, t);
                            EXPECT_EQ_INT(16, static_cast<int>(std::strlen(out.lcdRow0)));
                            EXPECT_EQ_INT(16, static_cast<int>(std::strlen(out.lcdRow1)));
                            t += 10;
                        }
                    }
                }
            }
        }
    }

    // Also verify extreme formatted values explicitly
    LaundryController fmtCtrl;
    SensorInput extreme;
    extreme.rainPct = 100;
    extreme.lightPct = 0;
    extreme.tempC = -40.0f;
    extreme.humidity = 100.0f;
    extreme.dhtValid = true;
    ControllerOutput out = fmtCtrl.update(extreme, 0);
    EXPECT_STREQ("AUTO OPEN R:100%", out.lcdRow0);
    EXPECT_STREQ("T-40C H100% RAIN", out.lcdRow1);
    EXPECT_EQ_INT(16, static_cast<int>(std::strlen(out.lcdRow0)));
    EXPECT_EQ_INT(16, static_cast<int>(std::strlen(out.lcdRow1)));
}

void test_millis_wraparound_hint_and_reopen() {
    LaundryController ctrl;
    SensorInput dry = makeDryInput();
    SensorInput wet = dry;
    wet.rainPct = 45;

    // Close across wraparound
    const uint32_t t0 = 0xFFFFFE00u;
    ctrl.update(wet, t0);
    EXPECT_TRUE(ctrl.cover() == CoverState::OPEN);
    ControllerOutput out = ctrl.update(wet, static_cast<uint32_t>(t0 + 500u));
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::AUTO_CLOSE_ALERT);

    // ACT hint across wraparound
    const uint32_t h0 = 0xFFFFFF00u;
    ctrl.onActButton(h0);
    out = ctrl.update(wet, static_cast<uint32_t>(h0 + 1000u));
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);
    out = ctrl.update(wet, static_cast<uint32_t>(h0 + 1500u));
    EXPECT_STREQ("AUTO CLOS R: 45%", out.lcdRow0);
}

void test_act_spam_extends_hint_and_deadband_resets_close_timer() {
    LaundryController ctrl;
    SensorInput dry = makeDryInput();
    SensorInput wet = dry;
    wet.rainPct = 35;
    SensorInput deadband = dry;
    deadband.rainPct = 25;

    // Spamming ACT in AUTO extends 1500 ms hint cleanly without closing
    ctrl.onActButton(1000);
    ControllerOutput out = ctrl.update(dry, 2000);
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);
    ctrl.onActButton(2000);
    out = ctrl.update(dry, 3000);
    EXPECT_STREQ("AUTO: Press MODE", out.lcdRow0);
    out = ctrl.update(dry, 3500);
    EXPECT_STREQ("AUTO OPEN R:  0%", out.lcdRow0);

    // Dip into deadband (25%) resets 500 ms close debounce timer
    ctrl.update(wet, 4000);
    ctrl.update(wet, 4400);
    ctrl.update(deadband, 4450);
    ctrl.update(wet, 4500);
    out = ctrl.update(wet, 4900);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    out = ctrl.update(wet, 5000);
    EXPECT_TRUE(out.cover == CoverState::CLOSED);
}

void test_manual_rain_warn_immediate_at_t0_boot() {
    LaundryController ctrl;
    SensorInput wet = makeDryInput();
    wet.rainPct = 50;

    ctrl.onModeButton(0);
    ControllerOutput out = ctrl.update(wet, 0);
    EXPECT_TRUE(out.cover == CoverState::OPEN);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);
    out = ctrl.update(wet, 4999);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::NONE);
    out = ctrl.update(wet, 5000);
    EXPECT_TRUE(out.buzzer == BuzzerEvent::MANUAL_RAIN_WARN);
}

void runTest(const char* name, void (*fn)()) {
    ++g_totalTests;
    g_currentTestFailed = false;
    fn();
    if (g_currentTestFailed) {
        ++g_failedTests;
        std::printf("[FAIL] %s\n", name);
    } else {
        std::printf("[PASS] %s\n", name);
    }
}

}  // namespace

int main() {
    runTest("test_ldr_polarity_mapping", test_ldr_polarity_mapping);
    runTest("test_rain_adc_mapping", test_rain_adc_mapping);
    runTest("test_auto_close_on_rain_with_500ms_debounce", test_auto_close_on_rain_with_500ms_debounce);
    runTest("test_auto_close_on_high_humidity_and_darkness", test_auto_close_on_high_humidity_and_darkness);
    runTest("test_hysteresis_prevents_chattering", test_hysteresis_prevents_chattering);
    runTest("test_reopen_timer_resets_on_weather_return", test_reopen_timer_resets_on_weather_return);
    runTest("test_dht_nan_handling", test_dht_nan_handling);
    runTest("test_manual_mode_toggle_and_act_control", test_manual_mode_toggle_and_act_control);
    runTest("test_act_button_in_auto_shows_hint", test_act_button_in_auto_shows_hint);
    runTest("test_manual_open_rain_warning", test_manual_open_rain_warning);
    runTest("test_lcd_rows_never_exceed_16_chars", test_lcd_rows_never_exceed_16_chars);
    runTest("test_millis_wraparound_hint_and_reopen", test_millis_wraparound_hint_and_reopen);
    runTest("test_act_spam_extends_hint_and_deadband_resets_close_timer", test_act_spam_extends_hint_and_deadband_resets_close_timer);
    runTest("test_manual_rain_warn_immediate_at_t0_boot", test_manual_rain_warn_immediate_at_t0_boot);

    std::printf("\nSummary: %d/%d tests passed.\n", g_totalTests - g_failedTests, g_totalTests);
    return (g_failedTests == 0) ? 0 : 1;
}
