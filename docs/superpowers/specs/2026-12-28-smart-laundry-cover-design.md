# Design Specification: ESP32 Smart Rain-Sensing Laundry Cover

**Date:** 2026-12-28  
**Course:** UTM SKEE 1012 — Introduction to Electrical Engineering (Session 2026/2027)  
**Target Directory:** `c:\Users\User\OneDrive\Documents\ioT Project Y!S!`  
**Platform:** VS Code + Wokwi Simulator + PlatformIO (Arduino C++)

---

## 1. Intent & The Why

Sudden tropical rainstorms in Malaysia frequently soak laundry left outdoors to dry, wasting water, detergent, and time when clothes must be re-washed. This project is a proof-of-concept **ESP32 Smart Rain-Sensing Laundry Cover** simulated 100% locally in **Wokwi for VS Code**.

- **Course Alignment (SKEE 1012):** Addresses **Theme 1 (Environmental Sustainability and Safety)** and **Theme 2 (Assistive and Automation Technologies)**, aligning with **UN SDG 11** (Sustainable Cities & Communities) and **UN SDG 12** (Responsible Consumption & Production).
- **Why Local-Only:** Running the entire simulation locally inside Wokwi (with physical-style display, LEDs, buzzer, pushbuttons, and Serial Monitor telemetry) guarantees a 100% reliable live demonstration with zero Wi-Fi or cloud-outage risk during presentation week.

---

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
- Continuously sense outdoor weather conditions on an **ESP32 DevKit v1** using:
  1. **Potentiometer** (simulating analog rain intensity, `0–100%`)
  2. **DHT22** (ambient temperature in `°C` and relative humidity in `%`)
  3. **LDR Photoresistor Module** (ambient sunlight vs. storm darkness / night)
- Automatically actuate a **single Servo Motor** (`0°` = OPEN / Drying, `90°` = CLOSED / Protected) with **hysteresis and confirmation debounce** to prevent chattering.
- Provide full **manual override** via **2 pushbuttons**:
  - **Button 1 (`MODE`)**: Toggles between `AUTO` and `MANUAL` mode.
  - **Button 2 (`ACT`)**: Toggles the cover between `OPEN` and `CLOSE` while in `MANUAL` mode.
- Provide clear local user feedback via an **I2C 16×2 LCD**, **3 status LEDs**, a **buzzer**, and structured **Serial Monitor** output.
- Package the project cleanly using **PlatformIO + Wokwi for VS Code**, install **PlatformIO CLI**, compile `.pio/build/esp32dev/firmware.bin` (and `.elf`) so Wokwi runs immediately, and execute automated logic tests.
- Initialize Git, create a **Private** GitHub repository named `skee1012-iot-project`, and push the completed project.
- Execute the build using a **multi-agent team** (Boss/Manager, Circuit & Mechanism Designer, Firmware Engineer, and Tricky QA / Edge-Case Tester).

### Non-Goals
- No Wi-Fi, MQTT, Blynk, ThingSpeak, or external cloud dashboards.
- No camera or YOLO computer vision.
- No additional sensors beyond Rain Potentiometer, DHT22, LDR, and the 2 pushbuttons.
- No physical PCB layout or 3D CAD enclosure files.

### Anti-Goals (Failure even if it compiles)
- **Servo jitter/chattering** when sensor values hover near a threshold.
- **Unresponsive buttons** caused by blocking `delay()` calls in `loop()`.
- **Crash or freeze on DHT22 read errors (`NaN`)**.
- **Messy/overlapping Wokwi wiring** in `diagram.json` that is hard to read during the presentation.
- **Timer/LEDC channel conflict** between `ESP32Servo` and the buzzer.

---

## 3. Constraints

- **Project Path:** `c:\Users\User\OneDrive\Documents\ioT Project Y!S!` (currently empty).
- **Local Environment:** `wokwi.wokwi-vscode-5.0.1`, `git`, and `gh` are installed. **PlatformIO (`pio`) is not yet installed** on this machine; during implementation, the build will install PlatformIO CLI, compile `.pio/build/esp32dev/firmware.bin` and `.elf` for Wokwi, and run the automated native/unit tests.
- **GitHub Delivery:** Create a **Private** remote repository named `skee1012-iot-project` via `gh` and push the verified project commits.
- **ESP32 Pin Safety:**
  - Analog inputs must use **ADC1** pins (`GPIO 32–39`) only.
  - Input-only pins (`GPIO 34–39`) have no internal pull-ups and must not be used for `INPUT_PULLUP` buttons or outputs.
  - Avoid boot-strapping pins (`GPIO 0, 2, 12, 15`) for peripherals.

---

## 4. Approaches Considered

| Approach | Description | Trade-offs | Decision |
|---|---|---|---|
| **Approach 1: PlatformIO + Wokwi for VS Code** | Structured project (`platformio.ini`, `src/main.cpp`, `include/`, `wokwi.toml`, `diagram.json`). Automatically manages ESP32 toolchain and libraries (`ESP32Servo`, `DHT`, `LiquidCrystal_I2C`). | Requires one-time PlatformIO IDE extension/CLI install; first build downloads ESP32 core (~1–2 min). Best reproducibility for teammates and GitHub, and supports unit testing pure logic. | **Selected** (User confirmed) |
| **Approach 2: Arduino CLI / IDE + Wokwi** | Single `.ino` file + `wokwi.toml` + `diagram.json`. | Manual library and board package setup; harder to keep consistent across machines or run automated logic checks. | Not selected |

---

## 5. System Architecture & Specifications

### 5.1 Hardware & Pinout Map *(Designer Proposal)*

| Component | Wokwi Part Type | ESP32 Pin | Notes |
|---|---|---|---|
| Controller | `board-esp32-devkit-c-v4` (or `wokwi-esp32-devkit-v1`) | — | 3.3V logic, 5V VIN for servo & LCD |
| Rain Sensor (Sim) | `wokwi-potentiometer` | `GPIO 34` (ADC1) | `0–4095` → `0–100%` rain intensity |
| Light Sensor | `wokwi-photoresistor-sensor` | `GPIO 35` (ADC1, `AO`) | Verify Wokwi LDR `AO` polarity (higher voltage = darker on standard module; invert to `0–100%` brightness in firmware) |
| Temp & Humidity | `wokwi-dht22` | `GPIO 4` (`SDA`) | Polled every `2000 ms`; handle `NaN` gracefully |
| Canopy Actuator | `wokwi-servo` | `GPIO 18` (`PWM`) | `0°` = OPEN (Drying), `90°` = CLOSED (Protected) |
| Local Display | `wokwi-lcd1602` (`i2c`) | `GPIO 21` (`SDA`), `GPIO 22` (`SCL`) | I2C address `0x27`, 16 cols × 2 rows |
| Button 1 (`MODE`) | `wokwi-pushbutton` | `GPIO 25` | `INPUT_PULLUP`, active LOW; toggles `AUTO` ↔ `MANUAL` |
| Button 2 (`ACT`) | `wokwi-pushbutton` | `GPIO 26` | `INPUT_PULLUP`, active LOW; toggles `OPEN` ↔ `CLOSE` in `MANUAL` |
| Green LED | `wokwi-led` (green) + 220 Ω | `GPIO 16` | ON when cover is `OPEN` |
| Red LED | `wokwi-led` (red) + 220 Ω | `GPIO 17` | ON when cover is `CLOSED` |
| Yellow LED | `wokwi-led` (yellow) + 220 Ω | `GPIO 19` | ON when in `MANUAL` mode |
| Buzzer | `wokwi-buzzer` | `GPIO 27` | Short alert beep on rain-triggered auto-close / manual rain warning |

### 5.2 Control Logic & State Machine *(Designer Proposal)*

- **Non-Blocking Loop:** All timing uses `millis()`. Button debouncing uses a `50 ms` software debounce window; DHT22 reads every `2000 ms`; LCD updates every `500 ms` (or immediately on state change); Serial Monitor prints structured status every `1000 ms`.
- **AUTO Mode Thresholds (with Hysteresis):**
  - **Close Trigger** (when `OPEN`, triggers after `500 ms` sustained condition):
    - `rainPct >= 30` (Rain detected), **OR**
    - `humidity >= 85.0` (High pre-rain humidity, only if DHT22 reading is valid), **OR**
    - `lightPct <= 20` (Night / heavy storm darkness).
  - **Reopen Trigger** (when `CLOSED`, requires **all** clear conditions sustained continuously for `3000 ms`):
    - `rainPct <= 20` **AND** (`humidity <= 78.0` or DHT22 invalid) **AND** `lightPct >= 30`.
- **MANUAL Mode Behavior:**
  - Pressing **`MODE`** toggles `AUTO` ↔ `MANUAL`. Entering `MANUAL` preserves the current cover position.
  - Pressing **`ACT`** while in `MANUAL` immediately toggles `OPEN` ↔ `CLOSE`.
  - Pressing **`ACT`** while in `AUTO` does not move the servo and briefly flashes `"AUTO: Press MODE"` on Row 0 of the LCD (`1500 ms`).
  - **Safety Alert in Manual Mode:** If `rainPct >= 30` while in `MANUAL` + `OPEN`, the system respects the user's manual override (does not force-close) but pulses a periodic warning beep and displays `RAIN!` on the LCD.
- **Buzzer Feedback:**
  - `AUTO` weather-triggered close: 2 short beeps (`120 ms` ON, `80 ms` OFF, `120 ms` ON).
  - `MANUAL` rain warning: 1 short beep every `5000 ms` while rain persists and cover is left open.
- **16×2 LCD Display Format (strictly ≤ 16 chars per row):**
  - Row 0 (normal): `AUTO OPEN  R:12%` or `MAN  CLOS  R:65%`
  - Row 1 (normal): `T:30C H:62% DRY ` / `T:26C H:88% RAIN` / `T:24C H:70% DARK` / `T:28C H:86% HMD!` (if DHT error: `DHT ERR    L:80%`)

### 5.3 Multi-Agent Implementation Team (User Requested)

When implementation begins, work is coordinated across specialized roles:
1. **Boss / Project Manager (Main Coordinator):** Enforces the spec & pinout contract, installs PlatformIO CLI, sequences agent work, resolves conflicts, verifies final ESP32 compilation & automated tests, and creates/pushes the Private GitHub repo `skee1012-iot-project`.
2. **Circuit & Mechanism Designer Subagent:** Authors `diagram.json` with clean, non-overlapping layout and color-coded wiring, plus mechanical/electrical documentation (`README.md` hardware table & mechanism explanation).
3. **Firmware Engineer Subagent:** Authors `platformio.ini`, `wokwi.toml`, pure decision-logic module (`include/laundry_logic.h`), and ESP32 Arduino C++ sketch (`src/main.cpp`).
4. **Tricky QA / Edge-Case Tester Subagent:** Audits `diagram.json` vs `src/main.cpp` pin-for-pin, stress-tests edge cases (DHT22 `NaN`, threshold boundary oscillation, simultaneous button presses, LDR polarity in Wokwi, LCD 16-char clipping, ESP32 LEDC timer conflict between servo & buzzer), verifies logic tests, and applies or reports concrete enhancements.

---

## 6. Left to the Builder

- Exact `(top, left)` component coordinates and wire routing points in `diagram.json` (must remain neat and readable).
- Exact library version pins in `platformio.ini`.
- Exact non-conflicting PWM/tone implementation for `ESP32Servo` + buzzer on ESP32 Arduino core.
- Exact `README.md` layout and GitHub repository setup steps.
