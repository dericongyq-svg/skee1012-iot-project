# ESP32 Smart Rain-Sensing Laundry Cover — UTM SKEE 1012

An autonomous, locally controlled smart laundry cover prototype powered by the **ESP32 DevKit C v4** for **UTM SKEE 1012 (Introduction to Electrical Engineering)**. The system continuously fuses rain, ambient light, and relative humidity measurements to deploy a motorized retractable cover before laundry gets wet, while providing an intuitive two-button manual override, real-time 16×2 I2C LCD telemetry, status LEDs, and audible safety alerts.

---

## Course & SDG Alignment (UTM SKEE 1012)

### Project Theme Alignment
- **Theme 1 — Environmental Sustainability & Safety:** Encourages solar/natural outdoor air-drying instead of energy-intensive electric tumble dryers, while protecting garments from sudden tropical downpours and high-humidity mildew conditions.
- **Theme 2 — Assistive & Automation Technologies:** Automates a repetitive daily household chore for students, elderly residents, and working families who cannot monitor sudden Malaysian afternoon rainstorms.

### UN Sustainable Development Goals (SDGs)
- **SDG 11 (Sustainable Cities and Communities):** Resilient, low-cost domestic micro-automation suited for high-density apartments, hostels, and landed homes.
- **SDG 12 (Responsible Consumption and Production):** Reduces household electricity consumption and avoids unnecessary re-washing (saving water and detergent) caused by rained-on laundry.

### Key Engineering Trade-offs
| Design Decision | Chosen Approach | Alternative Considered | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| **Environmental Sensing** | **Multi-sensor fusion** (Rain sensor + LDR + DHT22) | Camera + edge vision (YOLO/CNN) | Sub-watt power draw, deterministic latency, zero privacy concerns, and low BOM cost (~RM 35 vs RM 250+). |
| **Actuator Stability** | **Dual-threshold hysteresis + temporal debounce** (500 ms close / 3000 ms reopen) | Single-threshold immediate switching | Eliminates servo chatter, mechanical wear, and false triggers from brief cloud shadows or stray water droplets. |
| **System Architecture** | **Local-only embedded control** | Cloud / Wi-Fi / IoT-dependent control | Guarantees 100% uptime during Wi-Fi outages or storms—when the cover is needed most. |
| **User Override Safety** | **Human-in-the-loop manual override + active rain warning** | Locked-out automatic mode or silent manual override | Preserves user agency (e.g., loading/unloading laundry) while sounding an audible + LCD warning if opened during active rain. |

---

## Hardware & Pinout Table

Controller: **ESP32 DevKit C v4** (`board-esp32-devkit-c-v4`, `id: "esp"`).

| # | Component | Wokwi Type (`id`) | Signal / Control Pin(s) | Power & GND | Notes |
| :-: | :--- | :--- | :--- | :--- | :--- |
| 1 | **Rain Sensor** *(simulated via Potentiometer)* | `wokwi-potentiometer` (`pot_rain`) | `SIG` → `GPIO 34` (`esp:34`) | `VCC` → `3V3`, `GND` → `GND.1` | ADC1 input-only pin; 0–100% rain intensity |
| 2 | **LDR Photoresistor Module** | `wokwi-photoresistor-sensor` (`ldr_light`) | `AO` → `GPIO 35` (`esp:35`) | `VCC` → `3V3`, `GND` → `GND.1` | ADC1 input-only pin; ambient light level (%) |
| 3 | **DHT22 Temp & Humidity** | `wokwi-dht22` (`dht_env`) | `SDA` → `GPIO 4` (`esp:4`) | `VCC` → `3V3`, `GND` → `GND.1` | Digital 1-wire humidity (%) & temperature (°C) |
| 4 | **Cover Servo Motor** | `wokwi-servo` (`servo_cover`) | `PWM` → `GPIO 18` (`esp:18`) | `V+` → `5V`, `GND` → `GND.2` | Retracts (`0°` OPEN) / deploys (`90°` CLOSED) |
| 5 | **16×2 I2C LCD Display** | `wokwi-lcd1602` (`lcd`, `pins: "i2c"`) | `SDA` → `GPIO 21` (`esp:21`)<br>`SCL` → `GPIO 22` (`esp:22`) | `VCC` → `5V`, `GND` → `GND.2` | Live mode, cover state, rain/humidity/light readout |
| 6 | **MODE Pushbutton** *(Blue)* | `wokwi-pushbutton` (`btn_mode`) | `1.l` → `GPIO 25` (`esp:25`) | `2.l` → `GND.3` | `INPUT_PULLUP` active-LOW; toggles `AUTO` / `MANUAL` |
| 7 | **ACT Pushbutton** *(Green)* | `wokwi-pushbutton` (`btn_act`) | `1.l` → `GPIO 26` (`esp:26`) | `2.l` → `GND.3` | `INPUT_PULLUP` active-LOW; toggles cover in `MANUAL` |
| 8 | **Green LED (OPEN)** + 220 Ω | `wokwi-led` (`led_green`) + `wokwi-resistor` (`r_green`) | `GPIO 16` → `r_green:1`, `r_green:2` → `led_green:A` | `led_green:C` → `GND.3` | Lit when cover is **OPEN** |
| 9 | **Red LED (CLOSED)** + 220 Ω | `wokwi-led` (`led_red`) + `wokwi-resistor` (`r_red`) | `GPIO 17` → `r_red:1`, `r_red:2` → `led_red:A` | `led_red:C` → `GND.3` | Lit when cover is **CLOSED** |
| 10 | **Yellow LED (MANUAL)** + 220 Ω | `wokwi-led` (`led_yellow`) + `wokwi-resistor` (`r_yellow`) | `GPIO 19` → `r_yellow:1`, `r_yellow:2` → `led_yellow:A` | `led_yellow:C` → `GND.3` | Lit when system is in **MANUAL** override mode |
| 11 | **Piezo Buzzer** | `wokwi-buzzer` (`buzzer`, `volume: "0.5"`) | `2` → `GPIO 27` (`esp:27`) | `1` → `GND.3` | State transition chimes & manual-open rain alarm |

---

## Control Logic & State Machine

### Operating Modes
- **`AUTO` Mode (Default):** Evaluates fused sensor conditions continuously using hysteresis bands and debounce timers. Yellow LED is **OFF**.
- **`MANUAL` Mode:** Entered by pressing **`MODE` (`GPIO 25`)**. Yellow LED turns **ON**. Automatic sensor triggers are suspended, and pressing **`ACT` (`GPIO 26`)** directly toggles the cover between **OPEN** and **CLOSED**. Pressing **`MODE`** again returns to **`AUTO`**.

### Hysteresis Thresholds (Anti-Chatter)
In **`AUTO`** mode, the cover **CLOSES** if **any** hazard condition is met (logical OR), and **REOPENS** only when **all three** environmental readings return inside their safe clear bands (logical AND):

| Sensor | Close Trigger (Hazard) | Reopen Threshold (Clear) | Hysteresis Band |
| :--- | :---: | :---: | :---: |
| **Rain** (`pot_rain`) | `≥ 30%` | `≤ 20%` | `10%` |
| **Humidity** (`dht_env`) | `≥ 85%` | `≤ 78%` | `7%` |
| **Ambient Light** (`ldr_light`) | `≤ 20%` | `≥ 30%` | `10%` |

### Timing & Safety Rules
1. **Fast Close Debounce (`500 ms`):** A close trigger must persist continuously for **500 ms** before deploying the cover—fast enough to catch sudden rain, yet immune to transient electrical glitches.
2. **Conservative Reopen Hold (`3000 ms`):** All three sensors must remain within their clear thresholds continuously for **3000 ms** before retracting the cover, preventing rapid cycling during intermittent drizzle or passing clouds.
3. **Human-in-the-Loop Rain Warning:** If the user switches to **`MANUAL`** mode and forces the cover **OPEN** via **`ACT`** while rain is detected (`Rain ≥ 30%`), the system honors the user's command but activates an audible **buzzer warning** and displays a **rain alert** on the LCD until the cover is closed or rain stops.

---

## Build & Simulation Guide (VS Code + PlatformIO + Wokwi)

### Prerequisites
- [Visual Studio Code](https://code.visualstudio.com/)
- **PlatformIO IDE** extension (`platformio.platformio-ide`)
- **Wokwi Simulator** extension (`wokwi.wokwi-vscode`)

### Steps to Build & Simulate
1. **Open the project folder** in VS Code.
2. **Compile the ESP32 firmware** using PlatformIO:
   ```bash
   pio run -e esp32dev
   ```
3. **Launch the Wokwi simulator:**
   - Press `F1` (or `Ctrl+Shift+P`) to open the Command Palette.
   - Run **`Wokwi: Start Simulator`**.
4. **Monitor live telemetry:** The Wokwi Serial Monitor opens automatically (`"display": "always"`), displaying sensor readings, state transitions, and mode changes alongside the 16×2 I2C LCD.

---

## Live Presentation Demo Walkthrough (5 Test Scenarios)

Use the following five scenarios to demonstrate all engineering features to the lecturer:

1. **Scenario 1 — Sunny Baseline (`AUTO` / `OPEN`)**
   - **Setup:** Set `pot_rain` to `0%`, `dht_env` humidity to `55%`, and `ldr_light` to bright daylight (`> 50%`).
   - **Expected Result:** Cover remains **OPEN** (`servo_cover` at `0°`), **Green LED** is ON, Red & Yellow LEDs are OFF, and LCD displays `AUTO` / `OPEN` with live sensor values.

2. **Scenario 2 — Sudden Rain Detection & Fast Close (`500 ms` Debounce)**
   - **Action:** Turn `pot_rain` above `30%` (e.g., `60%`).
   - **Expected Result:** After **500 ms**, the buzzer chirps, `servo_cover` deploys to **CLOSED**, **Red LED** turns ON, Green LED turns OFF, and LCD updates to `CLOSED` with the rain trigger reason.

3. **Scenario 3 — Hysteresis & Reopen Hold Verification (`3000 ms`)**
   - **Action:** Lower `pot_rain` to `25%` (inside the `20%–30%` hysteresis band). Confirm the cover stays **CLOSED** (no chatter). Then lower `pot_rain` below `20%` (e.g., `10%`).
   - **Expected Result:** Cover stays closed during the 3-second stability check, then smoothly reopens after **3000 ms** (`Green LED` ON, `Red LED` OFF).

4. **Scenario 4 — Secondary Environmental Triggers (Humidity & Dusk)**
   - **Action:** With `pot_rain` at `0%`, raise `dht_env` humidity to `≥ 85%` (e.g., `90%`). Observe cover closing after `500 ms`. Return humidity to `≤ 78%` and wait `3000 ms` to reopen. Next, drop `ldr_light` to `≤ 20%` (night/dusk).
   - **Expected Result:** Both high humidity and darkness independently close the cover to protect laundry from overnight dew and dampness.

5. **Scenario 5 — Manual Override & Active Rain Safety Warning**
   - **Action:** Set `pot_rain` to `50%` so the cover closes in `AUTO` mode. Press **`MODE`** (blue button) to enter `MANUAL` mode (**Yellow LED** turns ON). Press **`ACT`** (green button) to force the cover **OPEN** while rain is still `50%`.
   - **Expected Result:** Cover opens as commanded (`Green LED` + `Yellow LED` ON), while the **buzzer** sounds a rain warning and the **LCD** flashes a warning alert. Press **`MODE`** again to return to `AUTO`—the system immediately re-evaluates the rain sensor and safely closes the cover after `500 ms`.
