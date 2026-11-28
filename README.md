# 🚗 ESP32 Gas Sensing Roaming Car (Pro Mobile Edition)

An advanced IoT robotics project combining **real-time gas & smoke telemetry**, a **mobile-optimized cyber cockpit**, **haptic/vibrational touch control**, and an **obstacle-avoiding autonomous roaming mode with corner escape maneuvers** on an ESP32 microcontroller.

---

## 🌟 What's New & Upgraded (Pro Mobile Edition)

1. **📱 Mobile-First Cyber Cockpit**:
   - **Landscape & Portrait Auto-Adaptive**: Rotates into a dual-thumb RC flight-stick console in horizontal orientation or a stacked telemetry HUD vertically.
   - **Full-Screen Mode (⛶)**: Hides phone browser URL bars and toolbars for an authentic RC transmitter feel.
   - **Screen WakeLock (📱)**: Prevents the phone display from dimming or going to sleep while driving or tracking gas leaks.
   - **Haptic Vibration Feedback**: Provides tactile clicks on phone touch controls and pulses during obstacle proximity or gas warnings.
   - **Zero Latency & Ping Monitor**: Live millisecond ping counter (e.g. `14 ms`).

2. **🤖 Smart Autonomous Roaming, Dual-IR Fusion & Trap Escape**:
   - Combines **HC-SR04 Ultrasonic** (long-range front radar) with **Dual IR Obstacle Modules** (instant front-left & front-right corner detection).
   - **Directional Evasion**: Steers right when the left IR sensor triggers, left when the right IR sensor triggers, and reverses/escapes on front or corner traps.
   - **Manual Collision Guard**: Optional auto-brake in manual mode prevents driving forward into obstacles (toggleable in Settings).

3. **💡 Headlight & Horn Controls**:
   - **Headlight LED Toggle (GPIO 15)**: For inspecting dark spaces, under furniture, or inside conduits.
   - **Software Horn**: Honks the buzzer on command directly from the mobile HUD.

4. **🎯 On-the-Fly Calibration & Dynamic Thresholds**:
   - **Clean Air Zero Calibration Button**: Auto-samples ambient air and zeros out baseline sensor drift.
   - **In-App Threshold Sliders**: Adjust Warning and Hazard thresholds directly from the UI settings modal.

5. **📥 In-Browser CSV Telemetry Data Logger**:
   - Automatically logs timestamped gas PPM, obstacle distance, and vehicle state.
   - Download the full test log as a `.csv` spreadsheet file with a single tap.

---

## 🛠️ Complete Hardware Wiring Diagram

> **⚠️ CRITICAL NOTE:** Always connect all **GND** terminals together (ESP32 GND, L298N GND, and Battery GND) to ensure a shared common reference voltage.

### 1. ESP32 to L298N Motor Driver
| ESP32 Pin | L298N Board Pin | Description |
| :--- | :--- | :--- |
| **GPIO 14** | `ENA` | Left Motors PWM Speed Control |
| **GPIO 27** | `IN1` | Left Motors Direction 1 |
| **GPIO 26** | `IN2` | Left Motors Direction 2 |
| **GPIO 25** | `IN3` | Right Motors Direction 1 |
| **GPIO 33** | `IN4` | Right Motors Direction 2 |
| **GPIO 32** | `ENB` | Right Motors PWM Speed Control |

*(Remove the black jumpers on ENA and ENB on the L298N board so ESP32 can control speed via PWM).*

### 2. ESP32 to Sensors & Accessories
| ESP32 Pin | Peripheral Pin | Purpose |
| :--- | :--- | :--- |
| **GPIO 34** | MQ Sensor `A0` | Gas Concentration (ADC1_CH6, Wi-Fi safe input) |
| **GPIO 5**  | HC-SR04 `TRIG` | Ultrasonic Trigger Output Pulse |
| **GPIO 18** | HC-SR04 `ECHO` | Ultrasonic Echo Input Pulse |
| **GPIO 19** | Left IR `OUT` | Front-Left IR Obstacle Sensor (Active-LOW) |
| **GPIO 21** | Right IR `OUT` | Front-Right IR Obstacle Sensor (Active-LOW) |
| **GPIO 15** | Headlight LED `(+)` | Night Exploration Spotlight / LED |
| **GPIO 4**  | Active Buzzer `(+)` | Gas Leak Siren & Remote Horn |
| **GPIO 2**  | Built-in LED | Visual Telemetry & Alarm Status |

### 3. Power Supply
- **Battery Pack (2x 18650 Li-ion 7.4V or 3S 11.1V)** ➔ L298N `12V` input.
- **Battery (-)** ➔ L298N `GND` **AND** ESP32 `GND`.
- **L298N `5V` output** ➔ ESP32 `VIN` / `5V`, MQ Sensor `VCC`, and HC-SR04 `VCC`.

---

## 🚀 Quick Start Guide

### Step 1: Upload to ESP32
1. Open [`esp32_gas_car/esp32_gas_car.ino`](file:///d:/project/esp32_gas_car/esp32_gas_car.ino) in the Arduino IDE.
2. Select your board: **ESP32 Dev Module** (or your specific ESP32 variant).
3. Connect your ESP32 to your PC via micro-USB or USB-C.
4. Click **Upload**.

### Step 2: Connect Phone to Rover Wi-Fi
1. Turn on the car battery power.
2. On your mobile phone, open **Wi-Fi Settings** and connect to:
   - **SSID**: `ESP32-GasCar-AP`
   - **Password**: `12345678`
3. Open Chrome or Safari and go to:
   ```
   http://192.168.4.1
   ```

### Step 3: Test Controls on Mobile
- Tap **⛶** to go fullscreen.
- Tap **📱** to activate Screen WakeLock so your phone doesn't sleep.
- Use the touch D-pad to steer.
- Switch to **🤖 AUTO ROAM** to let the car patrol and avoid obstacles autonomously.
- Tap **💡** to turn on the headlight, and **📢** to honk the horn!

---

## 💻 Standalone Browser Preview & Simulator

You can test the entire mobile HUD on your computer or phone right now without connecting to the ESP32:
- Open [`web_app/index.html`](file:///d:/project/web_app/index.html) in any web browser.
- The built-in simulator mimics live gas fluctuations, obstacle distance changes, audio synthesizers, and driving feedback!
