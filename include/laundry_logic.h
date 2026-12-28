#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum class ControlMode { AUTO, MANUAL };
enum class CoverState { OPEN, CLOSED };
enum class WeatherReason { DRY, RAIN, HUMID, DARK, DHT_ERR };
enum class BuzzerEvent { NONE, AUTO_CLOSE_ALERT, MANUAL_RAIN_WARN };

struct SensorInput {
    int rainPct;
    int lightPct;
    float tempC;
    float humidity;
    bool dhtValid;
};

struct ControllerOutput {
    ControlMode mode;
    CoverState cover;
    int servoAngle;
    bool greenLed;
    bool redLed;
    bool yellowLed;
    BuzzerEvent buzzer;
    char lcdRow0[17];
    char lcdRow1[17];
    WeatherReason reason;
};

namespace laundry_detail {

inline int clampInt(int value, int minVal, int maxVal) {
    if (value < minVal) {
        return minVal;
    }
    if (value > maxVal) {
        return maxVal;
    }
    return value;
}

inline int roundAndClampFloat(float value, int minVal, int maxVal) {
    if (value <= static_cast<float>(minVal)) {
        return minVal;
    }
    if (value >= static_cast<float>(maxVal)) {
        return maxVal;
    }
    return static_cast<int>(lroundf(value));
}

inline void formatExact16(char dest[17], const char* src) {
    int i = 0;
    for (; i < 16 && src[i] != '\0'; ++i) {
        dest[i] = src[i];
    }
    for (; i < 16; ++i) {
        dest[i] = ' ';
    }
    dest[16] = '\0';
}

}  // namespace laundry_detail

inline int mapRainAdcToPct(int rawAdc) {
    const int clamped = laundry_detail::clampInt(rawAdc, 0, 4095);
    return static_cast<int>((static_cast<int32_t>(clamped) * 100 + 2047) / 4095);
}

inline int mapLdrAdcToLightPct(int rawAdc) {
    return 100 - mapRainAdcToPct(rawAdc);
}

class LaundryController {
public:
    static constexpr int SERVO_OPEN_ANGLE = 0;
    static constexpr int SERVO_CLOSED_ANGLE = 90;

    static constexpr int RAIN_CLOSE_THRESHOLD = 30;
    static constexpr int RAIN_REOPEN_THRESHOLD = 20;
    static constexpr float HUMID_CLOSE_THRESHOLD = 85.0f;
    static constexpr float HUMID_REOPEN_THRESHOLD = 78.0f;
    static constexpr int LIGHT_CLOSE_THRESHOLD = 20;
    static constexpr int LIGHT_REOPEN_THRESHOLD = 30;

    static constexpr uint32_t AUTO_CLOSE_DEBOUNCE_MS = 500u;
    static constexpr uint32_t AUTO_REOPEN_DELAY_MS = 3000u;
    static constexpr uint32_t AUTO_HINT_DURATION_MS = 1500u;
    static constexpr uint32_t MANUAL_RAIN_WARN_INTERVAL_MS = 5000u;

    LaundryController()
        : mode_(ControlMode::AUTO),
          cover_(CoverState::OPEN),
          closeTimerActive_(false),
          closeStartMs_(0u),
          reopenTimerActive_(false),
          reopenStartMs_(0u),
          autoHintActive_(false),
          autoHintStartMs_(0u),
          manualRainWarnActive_(false),
          manualRainWarnLastMs_(0u) {}

    ControllerOutput update(const SensorInput& in, uint32_t nowMs) {
        const int rainPct = laundry_detail::clampInt(in.rainPct, 0, 100);
        const int lightPct = laundry_detail::clampInt(in.lightPct, 0, 100);
        const bool dhtOk = in.dhtValid && isfinite(in.tempC) && isfinite(in.humidity);

        const bool isRain = (rainPct >= RAIN_CLOSE_THRESHOLD);
        const bool isHumid = (dhtOk && in.humidity >= HUMID_CLOSE_THRESHOLD);
        const bool isDark = (lightPct <= LIGHT_CLOSE_THRESHOLD);

        WeatherReason reason = WeatherReason::DRY;
        if (isRain) {
            reason = WeatherReason::RAIN;
        } else if (isHumid) {
            reason = WeatherReason::HUMID;
        } else if (isDark) {
            reason = WeatherReason::DARK;
        } else if (!dhtOk) {
            reason = WeatherReason::DHT_ERR;
        }

        BuzzerEvent buzzer = BuzzerEvent::NONE;

        if (mode_ == ControlMode::AUTO) {
            manualRainWarnActive_ = false;

            if (autoHintActive_ &&
                static_cast<uint32_t>(nowMs - autoHintStartMs_) >= AUTO_HINT_DURATION_MS) {
                autoHintActive_ = false;
            }

            if (cover_ == CoverState::OPEN) {
                reopenTimerActive_ = false;
                if (isRain || isHumid || isDark) {
                    if (!closeTimerActive_) {
                        closeTimerActive_ = true;
                        closeStartMs_ = nowMs;
                    } else if (static_cast<uint32_t>(nowMs - closeStartMs_) >= AUTO_CLOSE_DEBOUNCE_MS) {
                        cover_ = CoverState::CLOSED;
                        closeTimerActive_ = false;
                        buzzer = BuzzerEvent::AUTO_CLOSE_ALERT;
                    }
                } else {
                    closeTimerActive_ = false;
                }
            } else {
                closeTimerActive_ = false;
                const bool isClear =
                    (rainPct <= RAIN_REOPEN_THRESHOLD) &&
                    (!dhtOk || in.humidity <= HUMID_REOPEN_THRESHOLD) &&
                    (lightPct >= LIGHT_REOPEN_THRESHOLD);
                if (isClear) {
                    if (!reopenTimerActive_) {
                        reopenTimerActive_ = true;
                        reopenStartMs_ = nowMs;
                    } else if (static_cast<uint32_t>(nowMs - reopenStartMs_) >= AUTO_REOPEN_DELAY_MS) {
                        cover_ = CoverState::OPEN;
                        reopenTimerActive_ = false;
                    }
                } else {
                    reopenTimerActive_ = false;
                }
            }
        } else {
            // MANUAL mode
            closeTimerActive_ = false;
            reopenTimerActive_ = false;
            autoHintActive_ = false;

            if (cover_ == CoverState::OPEN && isRain) {
                if (!manualRainWarnActive_) {
                    manualRainWarnActive_ = true;
                    manualRainWarnLastMs_ = nowMs;
                    buzzer = BuzzerEvent::MANUAL_RAIN_WARN;
                } else if (static_cast<uint32_t>(nowMs - manualRainWarnLastMs_) >= MANUAL_RAIN_WARN_INTERVAL_MS) {
                    manualRainWarnLastMs_ = nowMs;
                    buzzer = BuzzerEvent::MANUAL_RAIN_WARN;
                }
            } else {
                manualRainWarnActive_ = false;
            }
        }

        ControllerOutput out;
        memset(&out, 0, sizeof(out));
        out.mode = mode_;
        out.cover = cover_;
        out.servoAngle = (cover_ == CoverState::OPEN) ? SERVO_OPEN_ANGLE : SERVO_CLOSED_ANGLE;
        out.greenLed = (cover_ == CoverState::OPEN);
        out.redLed = (cover_ == CoverState::CLOSED);
        out.yellowLed = (mode_ == ControlMode::MANUAL);
        out.buzzer = buzzer;
        out.reason = reason;

        char row0Buf[32];
        if (mode_ == ControlMode::AUTO && autoHintActive_) {
            snprintf(row0Buf, sizeof(row0Buf), "AUTO: Press MODE");
        } else {
            const char* modeStr = (mode_ == ControlMode::AUTO) ? "AUTO" : "MAN ";
            const char* coverStr = (cover_ == CoverState::OPEN) ? "OPEN" : "CLOS";
            snprintf(row0Buf, sizeof(row0Buf), "%-4s %-4s R:%3d%%", modeStr, coverStr, rainPct);
        }
        laundry_detail::formatExact16(out.lcdRow0, row0Buf);

        char row1Buf[32];
        if (dhtOk) {
            const int tempDisp = laundry_detail::roundAndClampFloat(in.tempC, -99, 999);
            const int humDisp = laundry_detail::roundAndClampFloat(in.humidity, 0, 100);
            const char* tag = "DRY ";
            switch (reason) {
                case WeatherReason::RAIN:
                    tag = "RAIN";
                    break;
                case WeatherReason::HUMID:
                    tag = "HMD!";
                    break;
                case WeatherReason::DARK:
                    tag = "DARK";
                    break;
                case WeatherReason::DRY:
                case WeatherReason::DHT_ERR:
                default:
                    tag = "DRY ";
                    break;
            }
            snprintf(row1Buf, sizeof(row1Buf), "T%3dC H%3d%% %-4s", tempDisp, humDisp, tag);
        } else {
            snprintf(row1Buf, sizeof(row1Buf), "DHT ERR   L:%3d%%", lightPct);
        }
        laundry_detail::formatExact16(out.lcdRow1, row1Buf);

        return out;
    }

    void onModeButton(uint32_t nowMs) {
        (void)nowMs;
        if (mode_ == ControlMode::AUTO) {
            mode_ = ControlMode::MANUAL;
            autoHintActive_ = false;
            closeTimerActive_ = false;
            reopenTimerActive_ = false;
            manualRainWarnActive_ = false;
        } else {
            mode_ = ControlMode::AUTO;
            closeTimerActive_ = false;
            reopenTimerActive_ = false;
            manualRainWarnActive_ = false;
        }
    }

    void onActButton(uint32_t nowMs) {
        if (mode_ == ControlMode::MANUAL) {
            cover_ = (cover_ == CoverState::OPEN) ? CoverState::CLOSED : CoverState::OPEN;
            if (cover_ == CoverState::CLOSED) {
                manualRainWarnActive_ = false;
            }
        } else {
            autoHintActive_ = true;
            autoHintStartMs_ = nowMs;
        }
    }

    ControlMode mode() const { return mode_; }
    CoverState cover() const { return cover_; }

private:
    ControlMode mode_;
    CoverState cover_;

    bool closeTimerActive_;
    uint32_t closeStartMs_;

    bool reopenTimerActive_;
    uint32_t reopenStartMs_;

    bool autoHintActive_;
    uint32_t autoHintStartMs_;

    bool manualRainWarnActive_;
    uint32_t manualRainWarnLastMs_;
};
