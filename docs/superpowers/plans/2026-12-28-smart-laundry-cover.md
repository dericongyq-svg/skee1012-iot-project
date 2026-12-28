# ESP32 Smart Rain-Sensing Laundry Cover Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build, test, compile, and push to a Private GitHub repo (`skee1012-iot-project`) a local-only Wokwi + PlatformIO Arduino C++ simulation of an ESP32 Smart Rain-Sensing Laundry Cover with 3 sensors, 1 servo, 2-button manual override, I2C 16×2 LCD, status LEDs, and buzzer.

**Architecture:** Split pure control logic (`include/laundry_logic.h`) from ESP32 hardware I/O (`src/main.cpp`) so every state-machine rule, hysteresis timer, sensor scaling, and 16-char LCD formatter is verified by automated host unit tests before compiling for ESP32 (`firmware.bin` + `firmware.elf`) and wiring to Wokwi (`diagram.json` + `wokwi.toml`). Execution uses the user-requested multi-agent roles: Boss/Project Manager, Circuit & Mechanism Designer, Firmware Engineer, and Tricky QA / Edge-Case Tester.

**Tech Stack:** PlatformIO CLI, Arduino C++ (ESP32 DevKit C v4 / v1), `ESP32Servo`, `DHT sensor library`, `LiquidCrystal_I2C`, Unity test framework (or standalone C++ test runner), Wokwi for VS Code, Git + GitHub CLI (`gh`).

**Spec:** `c:\Users\User\OneDrive\Documents\ioT Project Y!S!\docs\superpowers\specs\2026-12-28-smart-laundry-cover-design.md`

## Global Constraints

- Target directory: `c:\Users\User\OneDrive\Documents\ioT Project Y!S!`
- Local-only simulation in Wokwi for VS Code (no Wi-Fi, MQTT, cloud, camera, or extra sensors).
- ESP32 DevKit pins: `GPIO 34` (Rain pot, ADC1), `GPIO 35` (LDR `AO`, ADC1), `GPIO 4` (DHT22 `SDA`), `GPIO 18` (Servo PWM), `GPIO 21` (LCD `SDA`), `GPIO 22` (LCD `SCL`), `GPIO 25` (`MODE` button, `INPUT_PULLUP`), `GPIO 26` (`ACT` button, `INPUT_PULLUP`), `GPIO 16` (Green LED + 220 Ω), `GPIO 17` (Red LED + 220 Ω), `GPIO 19` (Yellow LED + 220 Ω), `GPIO 27` (Buzzer).
- Never use blocking `delay()` in `loop()`; all timing uses unsigned `millis()` arithmetic.
- Servo angles: `0°` = OPEN (Drying), `90°` = CLOSED (Protected).
- LCD lines must never exceed 16 characters (padded/truncated cleanly so no stale characters remain).
- Compiled `.pio/build/esp32dev/firmware.bin` and `.elf` must exist on disk for Wokwi, while `.pio/` stays in `.gitignore`.
- Final GitHub repository: Private, named `skee1012-iot-project`.

## Review Focus

1. **Wokwi LDR `AO` polarity:** On Wokwi's `wokwi-photoresistor-sensor`, higher brightness produces *lower* `AO` voltage (closer to 0), while darkness produces *higher* `AO` voltage (closer to 4095); failing to invert `AO` makes the cover close in bright sunlight and open at night. *(Pinned by `test_ldr_polarity_mapping` in Task 2 and audited in Task 5.)*
2. **Threshold chattering & partial clear-timer resets:** Rain hovering between `21%` and `29%` or a brief `1 s` dry spell during a storm must never cause the servo to open/close rapidly; any return of bad weather must reset the `3000 ms` reopen timer. *(Pinned by `test_hysteresis_prevents_chattering` and `test_reopen_timer_resets_on_weather_return` in Task 2.)*
3. **DHT22 `NaN` read failures:** Invalid humidity/temperature readings must not trigger false closes, must not block reopening when rain & light are clear, and must render `DHT ERR` cleanly on Row 1 without overflowing 16 chars. *(Pinned by `test_dht_nan_handling` in Task 2.)*
4. **ESP32 LEDC timer conflict between `ESP32Servo` and Buzzer:** Calling Arduino `tone()` on ESP32 alongside `ESP32Servo` can steal the servo's LEDC timer channel unless timers are allocated cleanly or buzzer uses an explicit non-conflicting channel/pattern. *(Addressed in Task 4 and audited in Task 5.)*
5. **Wokwi pushbutton & LED pin wiring:** In Wokwi, `wokwi-pushbutton` pins `1.l`/`1.r` are internally shorted and `2.l`/`2.r` are shorted (wiring `1.l` to `1.r` shorts the button permanently; must wire `1.l` to GPIO and `2.l` to GND), and LED anode `A` / cathode `C` must match polarity. *(Pinned by Task 3 & Task 5 pin-for-pin audit.)*

---

## File Structure

- `.gitignore` — Ignores `.pio/`, editor caches, OS files.
- `platformio.ini` — Configures `[env:esp32dev]` (ESP32 Arduino + libraries) and test build settings.
- `wokwi.toml` — Points Wokwi for VS Code to `.pio/build/esp32dev/firmware.bin` and `.elf`.
- `diagram.json` — Clean, non-overlapping, color-coded Wokwi schematic.
- `include/laundry_logic.h` — Pure C++ sensor scaling, state machine, hysteresis/debounce logic, buzzer events, and 16×2 LCD formatter.
- `test/test_laundry_logic/test_main.cpp` — Automated unit tests covering all spec behaviors and Review Focus edge cases.
- `src/main.cpp` — Non-blocking ESP32 Arduino firmware integrating hardware peripherals with `LaundryController`.
- `README.md` — Project overview, pinout table, SKEE 1012 alignment, build/simulation instructions, and demo walkthrough.

---

### Task 1: Environment, PlatformIO CLI Setup & Repo Scaffold *(Boss / Project Manager)*

**Files:**
- Create: `.gitignore`
- Create: `platformio.ini`
- Create: `wokwi.toml`

**Interfaces:**
- Consumes: Target directory `c:\Users\User\OneDrive\Documents\ioT Project Y!S!` and spec.
- Produces: Initialized Git repo, working `pio` CLI, `platformio.ini` (`esp32dev` env with `ESP32Servo`, `DHT sensor library`, `Adafruit Unified Sensor`, `LiquidCrystal_I2C`), and `wokwi.toml` pointing to `.pio/build/esp32dev/firmware.bin` and `.elf`.

- [ ] **Step 1: Initialize Git repository in `c:\Users\User\OneDrive\Documents\ioT Project Y!S!`**

Run: `git init` (default branch `main`) in `c:\Users\User\OneDrive\Documents\ioT Project Y!S!`.
Expected: `.git/` created cleanly.

- [ ] **Step 2: Install PlatformIO CLI and verify `pio --version`**

Install PlatformIO CLI (via official Python/pip or PlatformIO installer script) and confirm `pio --version` outputs a valid version string.

- [ ] **Step 3: Create `.gitignore`, `platformio.ini`, and `wokwi.toml`**

  - `.gitignore`: ignore `.pio/`, `.vscode/.browse.c_cpp.db*`, `.vscode/ipch`, `*.pyc`, `__pycache__/`, `.DS_Store`, `Thumbs.db`.
  - `platformio.ini`:
    - `[env:esp32dev]` with `platform = espressif32`, `board = esp32dev`, `framework = arduino`, `monitor_speed = 115200`, and `lib_deps` for `madhephaestus/ESP32Servo`, `adafruit/DHT sensor library`, `adafruit/Adafruit Unified Sensor`, `marcoschwartz/LiquidCrystal_I2C`.
  - `wokwi.toml`:
    - `[wokwi]`, `version = 1`, `firmware = '.pio/build/esp32dev/firmware.bin'`, `elf = '.pio/build/esp32dev/firmware.elf'`.

- [ ] **Step 4: Commit scaffold and docs**

Run: `git add .gitignore platformio.ini wokwi.toml docs/` and `git commit -m "chore: scaffold PlatformIO + Wokwi project and design docs"`.
Expected: Clean commit on `main`.

---

### Task 2: Pure Control Logic & Automated Unit Tests *(Firmware Engineer)*

**Files:**
- Create: `include/laundry_logic.h`
- Create: `test/test_laundry_logic/test_main.cpp`

**Interfaces:**
- Consumes: Spec thresholds (`rainPct >= 30` close / `<= 20` open, `humidity >= 85.0` close / `<= 78.0` open, `lightPct <= 20` close / `>= 30` open, `500 ms` close debounce, `3000 ms` clear-weather reopen hold, `1500 ms` AUTO-hint duration, `5000 ms` manual rain warning interval).
- Produces:
  - `enum class ControlMode { AUTO, MANUAL };`
  - `enum class CoverState { OPEN, CLOSED };`
  - `enum class WeatherReason { DRY, RAIN, HUMID, DARK, DHT_ERR };`
  - `enum class BuzzerEvent { NONE, AUTO_CLOSE_ALERT, MANUAL_RAIN_WARN };`
  - `struct SensorInput { int rainPct; int lightPct; float tempC; float humidity; bool dhtValid; };`
  - `struct ControllerOutput { ControlMode mode; CoverState cover; int servoAngle; bool greenLed; bool redLed; bool yellowLed; BuzzerEvent buzzer; char lcdRow0[17]; char lcdRow1[17]; WeatherReason reason; };`
  - `int mapRainAdcToPct(int rawAdc);` (`0..4095` clamped → `0..100`)
  - `int mapLdrAdcToLightPct(int rawAdc);` (`0..4095` clamped, inverted: `0` → `100%` bright, `4095` → `0%` dark)
  - `class LaundryController` with:
    - `ControllerOutput update(const SensorInput& in, uint32_t nowMs);`
    - `void onModeButton(uint32_t nowMs);`
    - `void onActButton(uint32_t nowMs);`
    - `ControlMode mode() const;`
    - `CoverState cover() const;`

- [ ] **Step 1: Write failing automated tests in `test/test_laundry_logic/test_main.cpp`**

Include tests covering:
- `test_ldr_polarity_mapping`: `mapLdrAdcToLightPct(0) == 100`, `mapLdrAdcToLightPct(4095) == 0`, out-of-range clamped.
- `test_rain_adc_mapping`: `mapRainAdcToPct(0) == 0`, `mapRainAdcToPct(4095) == 100`, mid-value accurate.
- `test_auto_close_on_rain_with_500ms_debounce`: stays `OPEN` at `t=400 ms` of `rainPct=35`, closes (`90°`, `redLed=true`, `BuzzerEvent::AUTO_CLOSE_ALERT`) at `t=500 ms`.
- `test_auto_close_on_high_humidity_and_darkness`: closes after `500 ms` when `humidity=86.0` or `lightPct=15`.
- `test_hysteresis_prevents_chattering`: once closed by rain, dropping `rainPct` to `25%` (between `20%` and `30%`) keeps cover `CLOSED` even after `5000 ms`.
- `test_reopen_timer_resets_on_weather_return`: when all clear (`rain=10, hum=65, light=80`) for `2500 ms`, stays `CLOSED`; brief rain spike resets timer; requires full `3000 ms` continuous clear to reopen (`0°`, `greenLed=true`).
- `test_dht_nan_handling`: `dhtValid=false` does not false-close when dry & bright, allows reopen when rain & light clear, and formats Row 1 with `DHT ERR` (`strlen <= 16`).
- `test_manual_mode_toggle_and_act_control`: `onModeButton` switches to `MANUAL` preserving current cover position; `onActButton` toggles `OPEN`/`CLOSED`; `yellowLed=true`.
- `test_act_button_in_auto_shows_hint`: `onActButton` in `AUTO` does not move cover and sets Row 0 to `"AUTO: Press MODE"` for `1500 ms`, then restores normal Row 0.
- `test_manual_open_rain_warning`: in `MANUAL` + `OPEN` with `rainPct=50`, cover remains `OPEN`, emits `BuzzerEvent::MANUAL_RAIN_WARN` immediately and then every `5000 ms`, and shows `RAIN` on LCD.
- `test_lcd_rows_never_exceed_16_chars`: verifies `strlen(lcdRow0) == 16` and `strlen(lcdRow1) == 16` across extreme values (`-40.0°C`, `100%`, `DHT ERR`).

- [ ] **Step 2: Run tests to verify they fail**

Compile/run `test/test_laundry_logic/test_main.cpp` (using host C++ compiler or PlatformIO native) and confirm it fails because `include/laundry_logic.h` does not exist yet.

- [ ] **Step 3: Implement `include/laundry_logic.h`**

Header-only pure C++ implementation of `mapRainAdcToPct`, `mapLdrAdcToLightPct`, and `LaundryController` using unsigned `uint32_t` `millis()` deltas and `snprintf` padded to 16 characters.

- [ ] **Step 4: Run tests to verify all pass**

Execute the test binary and confirm 100% of test cases pass with exit code 0.

- [ ] **Step 5: Commit**

Run: `git add include/laundry_logic.h test/test_laundry_logic/test_main.cpp` and `git commit -m "feat: add pure laundry control logic with automated unit tests"`.

---

### Task 3: Wokwi Circuit Schematic & Hardware Documentation *(Circuit & Mechanism Designer)*

**Files:**
- Create: `diagram.json`
- Create: `README.md`

**Interfaces:**
- Consumes: Global Constraints pinout table (`board-esp32-devkit-c-v4` pins `34, 35, 4, 18, 21, 22, 25, 26, 16, 17, 19, 27`).
- Produces: Valid, neatly laid out Wokwi `diagram.json` and `README.md` with wiring table, SKEE 1012 alignment (SDGs, engineering trade-offs, failure modes), and Wokwi simulation guide.

- [ ] **Step 1: Author `diagram.json`**

Include all 12 parts with clean, non-overlapping coordinates, color-coded wires (`red` = 5V/3V3, `black` = GND, distinct signal colors), `220` Ω series resistors for all 3 LEDs, `wokwi-pushbutton` wired across opposite switch sides (`1.l` → GPIO, `2.l` → GND), `wokwi-photoresistor-sensor` powered by `3V3`/`GND` with `AO` → `GPIO 35`, `wokwi-potentiometer` (`VCC` → `3V3`, `GND` → `GND`, `SIG` → `GPIO 34`), `wokwi-dht22` (`VCC` → `3V3`, `SDA` → `GPIO 4`, `GND` → `GND`), `wokwi-servo` (`V+` → `5V`, `GND` → `GND`, `PWM` → `GPIO 18`), `wokwi-lcd1602` (`pins: "i2c"`, `VCC` → `5V`, `GND` → `GND`, `SDA` → `GPIO 21`, `SCL` → `GPIO 22`), and `wokwi-buzzer` (`1` → `GND`, `2` → `GPIO 27`).

- [ ] **Step 2: Validate `diagram.json` structure**

Parse `diagram.json` with Python/PowerShell `ConvertFrom-Json` and verify every connection endpoint references an existing part ID and valid pin, and no duplicate part IDs exist.

- [ ] **Step 3: Author `README.md`**

Document project overview, SKEE 1012 alignment (Theme 1 & 2, SDG 11 & 12, engineering trade-offs & hysteresis), full pinout table matching `diagram.json`, how to build (`pio run`) and run in VS Code Wokwi (`F1` → `Wokwi: Start Simulator`), and live presentation demo script.

- [ ] **Step 4: Commit**

Run: `git add diagram.json README.md` and `git commit -m "feat: add Wokwi circuit schematic and project documentation"`.

---

### Task 4: ESP32 Hardware Firmware & Compilation *(Firmware Engineer)*

**Files:**
- Create: `src/main.cpp`

**Interfaces:**
- Consumes: `include/laundry_logic.h` (`LaundryController`, `SensorInput`, `ControllerOutput`, `mapRainAdcToPct`, `mapLdrAdcToLightPct`) and `diagram.json` pinout.
- Produces: Compiled `.pio/build/esp32dev/firmware.bin` and `.pio/build/esp32dev/firmware.elf`.

- [ ] **Step 1: Implement `src/main.cpp`**

Wire all ESP32 peripherals cleanly:
- Non-blocking button debouncer (`50 ms`) for `MODE` (`GPIO 25`) and `ACT` (`GPIO 26`) calling `controller.onModeButton(now)` and `controller.onActButton(now)`.
- Non-blocking DHT22 poll every `2000 ms` with `isnan()` validation.
- ADC reads on `GPIO 34` (Rain) and `GPIO 35` (LDR) with light smoothing/averaging.
- `ESP32Servo` on `GPIO 18` using `ESP32PWM::allocateTimer(0)` and only calling `servo.write(angle)` when `angle` changes.
- Non-blocking buzzer state machine on `GPIO 27` using a dedicated LEDC channel/timer separate from `ESP32Servo` (or simple `digitalWrite` / `ledcSetup` on timer 1 / channel 4) so servo PWM never glitches when beeping: 2 short beeps (`120 ms` ON, `80 ms` OFF, `120 ms` ON) for `AUTO_CLOSE_ALERT` and 1 short beep (`120 ms`) for `MANUAL_RAIN_WARN`.
- `LiquidCrystal_I2C(0x27, 16, 2)` updated every `500 ms` or immediately when row text changes (only rewriting changed rows to avoid flicker).
- Formatted Serial Monitor telemetry every `1000 ms` (and immediately on state change).

- [ ] **Step 2: Compile firmware for ESP32 with PlatformIO**

Run: `pio run -e esp32dev`
Expected: `SUCCESS` and `.pio/build/esp32dev/firmware.bin` + `.pio/build/esp32dev/firmware.elf` created on disk.

- [ ] **Step 3: Commit**

Run: `git add src/main.cpp` and `git commit -m "feat: implement non-blocking ESP32 firmware for smart laundry cover"`.

---

### Task 5: Tricky QA / Edge-Case Audit & Enhancements *(Tricky QA / Edge-Case Tester)*

**Files:**
- Audit & modify if needed: `diagram.json`, `include/laundry_logic.h`, `src/main.cpp`, `test/test_laundry_logic/test_main.cpp`

**Interfaces:**
- Consumes: All files from Tasks 1–4.
- Produces: Verified pin-for-pin parity, stress-tested edge cases, any bug fixes/enhancements, and 100% passing unit tests + clean ESP32 build.

- [ ] **Step 1: Pin-for-pin hardware & schematic audit**

Cross-check every pin in `diagram.json` against `src/main.cpp` constants, verifying:
- `board-esp32-devkit-c-v4` pin names are exact Wokwi identifiers (`esp:34`, `esp:35`, `esp:4`, `esp:18`, `esp:21`, `esp:22`, `esp:25`, `esp:26`, `esp:16`, `esp:17`, `esp:19`, `esp:27`, `esp:3V3`, `esp:5V`, `esp:GND.1`/`.2`/`.3`).
- Pushbuttons wire across switch contacts (`1.l` ↔ `2.l`), LEDs have resistors and correct `A`/`C` polarity, LCD I2C pins are `SDA`/`SCL`, LDR uses `AO`.

- [ ] **Step 2: Tricky edge-case stress tests & code review**

Verify and add regression tests for:
- Simultaneous `MODE` + `ACT` button press.
- Unsigned `millis()` wraparound across `0xFFFFFFFF -> 0`.
- Buzzer + `ESP32Servo` LEDC timer isolation on ESP32 Arduino core.
- Rapid toggle spam on `ACT` while in `AUTO` mode.
- Fix any defects found and apply high-value polish enhancements.

- [ ] **Step 3: Re-run automated tests and `pio run -e esp32dev`**

Run unit tests and `pio run -e esp32dev`.
Expected: All tests PASS and ESP32 firmware builds with 0 errors.

- [ ] **Step 4: Commit QA fixes/tests (if any changes made)**

Run: `git add -A` and `git commit -m "test: add QA edge-case regression tests and polish"` (skip if no diff).

---

### Task 6: Final Verification & Private GitHub Push *(Boss / Project Manager)*

**Files:**
- Verify: All project files + `.pio/build/esp32dev/firmware.bin` + `.pio/build/esp32dev/firmware.elf`

**Interfaces:**
- Consumes: Verified local Git repo on `main`.
- Produces: Private GitHub repository `skee1012-iot-project` with all commits pushed.

- [ ] **Step 1: Verify build artifacts, Wokwi paths, and clean Git state**

Confirm `.pio/build/esp32dev/firmware.bin` and `.pio/build/esp32dev/firmware.elf` exist on disk, `wokwi.toml` matches those exact paths, all automated tests pass, and `git status` is clean (with `.pio/` ignored).

- [ ] **Step 2: Create Private GitHub repository `skee1012-iot-project` and push**

Run: `gh repo create skee1012-iot-project --private --source=. --remote=origin --push`
Expected: Remote repository created as Private and `main` pushed cleanly. Verify with `gh repo view --json name,isPrivate,url`.
