/*
  =============================================================================
  PROJECT: ESP32 Gas Sensing Roaming Car - Mobile-Optimized Pro Cockpit
  AUTHOR:  Antigravity (Google DeepMind)
  
  ADVANCED FEATURES:
  - Mobile-Optimized Touch HUD (Landscape & Portrait auto-adaptive cockpit)
  - Fullscreen API, Screen WakeLock & Web Audio Synthesizer siren/horns
  - Dual Mode: Precision Manual Driving & Smart Autonomous Roaming (with Stuck Escape Logic)
  - Real-time Gas Sensor Telemetry (MQ-2 / MQ-135) with dynamic zero calibration
  - Live Rolling Graph & In-Browser CSV Data Logger Export
  - Ultrasonic Radar (HC-SR04) for collision prevention & auto evasion
  - Headlight LED toggle & Software Horn control
  - Dynamic threshold configuration right from web UI
  - Built-in Wi-Fi SoftAP ("ESP32-GasCar-AP") + Optional Router Wi-Fi Station
  - 100% Self-Hosted in ESP32 Flash Memory (Zero external internet dependencies)
  =============================================================================
*/

#include <WiFi.h>
#include <WebServer.h>

// =============================================================================
// 1. PIN DEFINITIONS
// =============================================================================
// Motor Driver Pins (L298N / TB6612 / L293D)
#define ENA_PIN        14   // PWM Enable Left Motors
#define IN1_PIN        27   // Left Motor Dir 1
#define IN2_PIN        26   // Left Motor Dir 2
#define IN3_PIN        25   // Right Motor Dir 1
#define IN4_PIN        33   // Right Motor Dir 2
#define ENB_PIN        32   // PWM Enable Right Motors

// Ultrasonic Sensor Pins (HC-SR04)
#define TRIG_PIN       5    // Ultrasonic Trigger
#define ECHO_PIN       18   // Ultrasonic Echo

// IR Obstacle Avoidance Modules (FC-51 / TCRT5000 / KY-032)
#define IR_LEFT_PIN    19   // Front-Left IR Sensor OUT
#define IR_RIGHT_PIN   21   // Front-Right IR Sensor OUT
#define IR_ACTIVE_LOW  true // Most IR modules output LOW when an obstacle is detected

// Gas Sensor (MQ-2 / MQ-135)
#define GAS_ANALOG_PIN 34   // ADC1 Channel 6 (Input Only - Safe from Wi-Fi)

// Buzzer, Headlight & Status LED
#define BUZZER_PIN     4    // Active Buzzer for Gas Alarm & Horn
#define HEADLIGHT_PIN  15   // Headlight LED / Flashlight (or GPIO 2)
#define STATUS_LED     2    // Onboard DevKit LED

// =============================================================================
// 2. CONFIGURATION CONSTANTS & DEFAULTS
// =============================================================================
// Wi-Fi Access Point Configuration
const char* AP_SSID = "ESP32-GasCar-AP";
const char* AP_PASS = "12345678"; // Min 8 characters

// Optional: Home / Router Wi-Fi (Leave empty if only using AP mode)
const char* STA_SSID = "";
const char* STA_PASS = "";

// Dynamic Thresholds (Can be modified via Web UI on the fly)
int gasWarningThreshold = 450;
int gasDangerThreshold  = 650;
int obstacleLimitCm     = 25;
int gasCalibrationZeroOffset = 0; // Clean air baseline calibration offset
bool collisionGuardEnabled = true; // Auto-brake in manual mode if obstacle detected

// PWM Motor Settings
const int PWM_FREQ = 1000;
const int PWM_RES  = 8;      // 8-bit resolution (0 - 255)
const int PWM_CH_A = 0;
const int PWM_CH_B = 1;

// =============================================================================
// 3. GLOBAL VARIABLES & STATE MACHINE
// =============================================================================
WebServer server(80);

enum CarDirection { STOP, FORWARD, BACKWARD, LEFT, RIGHT };
CarDirection currentDir = STOP;
int currentSpeed = 200; // Default speed PWM (100 - 255)
bool headlightState = false;
bool hornActive = false;

enum OperationMode { MODE_MANUAL, MODE_AUTO };
OperationMode currentMode = MODE_MANUAL;

// Smart Autonomous Roam State Machine with Escape Logic
enum AutoRoamState {
  ROAM_CRUISE_FORWARD,
  ROAM_OBSTACLE_CHECK,
  ROAM_REVERSING,
  ROAM_TURNING,
  ROAM_ESCAPE_MANEUVER
};
AutoRoamState roamState = ROAM_CRUISE_FORWARD;
unsigned long roamStateTimer = 0;
unsigned long roamReverseDuration = 350;
unsigned long roamTurnDuration = 420;
bool roamTurnRight = true;
int consecutiveTurns = 0;
unsigned long lastTurnTime = 0;

// Sensor Readings & Timing
int gasRawValue = 0;
float distanceCm = 0.0;
bool irLeftObstacle = false;
bool irRightObstacle = false;
bool gasHazardDetected = false;
unsigned long lastSensorReadTime = 0;
unsigned long lastBuzzerToggleTime = 0;
bool buzzerBeepState = false;

// Cross-version PWM Helpers for ESP32 Arduino Core 2.x and 3.x
void setupPWM() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA_PIN, PWM_CH_A);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENB_PIN, PWM_CH_B);
#endif
}

void setMotorPWM(int speedVal) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(ENA_PIN, speedVal);
  ledcWrite(ENB_PIN, speedVal);
#else
  ledcWrite(PWM_CH_A, speedVal);
  ledcWrite(PWM_CH_B, speedVal);
#endif
}

// =============================================================================
// 4. MOTOR CONTROL FUNCTIONS
// =============================================================================
void applyMotors(CarDirection dir, int speedVal) {
  currentDir = dir;
  setMotorPWM(speedVal);

  switch (dir) {
    case FORWARD:
      digitalWrite(IN1_PIN, HIGH);
      digitalWrite(IN2_PIN, LOW);
      digitalWrite(IN3_PIN, HIGH);
      digitalWrite(IN4_PIN, LOW);
      break;

    case BACKWARD:
      digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, HIGH);
      digitalWrite(IN3_PIN, LOW);
      digitalWrite(IN4_PIN, HIGH);
      break;

    case LEFT:
      // Counter-rotating spin turn
      digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, HIGH);
      digitalWrite(IN3_PIN, HIGH);
      digitalWrite(IN4_PIN, LOW);
      break;

    case RIGHT:
      // Counter-rotating spin turn
      digitalWrite(IN1_PIN, HIGH);
      digitalWrite(IN2_PIN, LOW);
      digitalWrite(IN3_PIN, LOW);
      digitalWrite(IN4_PIN, HIGH);
      break;

    case STOP:
    default:
      digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, LOW);
      digitalWrite(IN3_PIN, LOW);
      digitalWrite(IN4_PIN, LOW);
      break;
  }
}

const char* getCarActionString() {
  switch (currentDir) {
    case FORWARD:  return "FORWARD";
    case BACKWARD: return "BACKWARD";
    case LEFT:     return "TURNING LEFT";
    case RIGHT:    return "TURNING RIGHT";
    case STOP:     return "STOPPED";
    default:       return "IDLE";
  }
}

// =============================================================================
// 5. SENSOR SAMPLING ROUTINES
// =============================================================================
float readUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 22000); // 22ms timeout (~3.8 meters)
  if (duration == 0) return 999.0;
  return (duration * 0.0343) / 2.0;
}

void readIrSensors() {
  int leftRaw = digitalRead(IR_LEFT_PIN);
  int rightRaw = digitalRead(IR_RIGHT_PIN);
  if (IR_ACTIVE_LOW) {
    irLeftObstacle = (leftRaw == LOW);
    irRightObstacle = (rightRaw == LOW);
  } else {
    irLeftObstacle = (leftRaw == HIGH);
    irRightObstacle = (rightRaw == HIGH);
  }
}

bool isFrontObstacleBlocked() {
  return (distanceCm > 0.5 && distanceCm <= obstacleLimitCm) || irLeftObstacle || irRightObstacle;
}

void updateSensors() {
  unsigned long now = millis();
  readIrSensors(); // Instant digital check every loop

  if (now - lastSensorReadTime >= 70) { // Every 70ms
    lastSensorReadTime = now;

    // Multi-sample Gas Sensor
    long gasSum = 0;
    for (int i = 0; i < 4; i++) {
      gasSum += analogRead(GAS_ANALOG_PIN);
    }
    int rawCalculated = (gasSum / 4) / 4.095; // 0-1000 scale
    gasRawValue = max(0, rawCalculated - gasCalibrationZeroOffset);

    // Read Ultrasonic Distance (filter out spurious 0.0 spikes)
    float distReading = readUltrasonicDistance();
    if (distReading > 0.5) {
      distanceCm = distReading;
    }

    // Hazard evaluation
    gasHazardDetected = (gasRawValue > gasDangerThreshold);
  }

  // Handle Audible Alarms & Horn
  if (hornActive) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else if (gasHazardDetected) {
    // Pulsing siren during gas hazard
    if (now - lastBuzzerToggleTime > 120) {
      lastBuzzerToggleTime = now;
      buzzerBeepState = !buzzerBeepState;
      digitalWrite(BUZZER_PIN, buzzerBeepState ? HIGH : LOW);
      digitalWrite(STATUS_LED, buzzerBeepState ? HIGH : LOW);
    }
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(STATUS_LED, (currentMode == MODE_AUTO) ? HIGH : LOW);
  }
}

// =============================================================================
// 6. SMART AUTONOMOUS ROAMING ENGINE (ULTRASONIC + DUAL IR SENSOR FUSION)
// =============================================================================
void runAutonomousRoam() {
  unsigned long now = millis();
  readIrSensors();

  switch (roamState) {
    case ROAM_CRUISE_FORWARD: {
      bool frontUltraBlocked = (distanceCm > 0.5 && distanceCm <= obstacleLimitCm);
      bool anyIrBlocked = (irLeftObstacle || irRightObstacle);

      if (!frontUltraBlocked && !anyIrBlocked) {
        applyMotors(FORWARD, currentSpeed);
      } else {
        applyMotors(STOP, 0);
        roamState = ROAM_OBSTACLE_CHECK;
        roamStateTimer = now;

        // Check for stuck / repetitive trap
        if (now - lastTurnTime < 3500) {
          consecutiveTurns++;
        } else {
          consecutiveTurns = 1;
        }
        lastTurnTime = now;
      }
      break;
    }

    case ROAM_OBSTACLE_CHECK:
      applyMotors(STOP, 0);
      if (now - roamStateTimer > 80) {
        // If trapped in a corner (> 2 fast turns in tight space), execute escape maneuver
        if (consecutiveTurns >= 3) {
          roamState = ROAM_ESCAPE_MANEUVER;
          consecutiveTurns = 0;
        } else {
          roamState = ROAM_REVERSING;
          bool frontUltraBlocked = (distanceCm > 0.5 && distanceCm <= obstacleLimitCm);

          // Smart directional decision using Left/Right IR sensors
          if (irLeftObstacle && !irRightObstacle && !frontUltraBlocked) {
            // Side obstacle on left: brief reverse & turn right
            roamTurnRight = true;
            roamReverseDuration = 160;
            roamTurnDuration = 340;
          } else if (irRightObstacle && !irLeftObstacle && !frontUltraBlocked) {
            // Side obstacle on right: brief reverse & turn left
            roamTurnRight = false;
            roamReverseDuration = 160;
            roamTurnDuration = 340;
          } else if (irLeftObstacle && !irRightObstacle) {
            // Front + Left blocked: full reverse & turn toward clear right
            roamTurnRight = true;
            roamReverseDuration = 340;
            roamTurnDuration = 430;
          } else if (irRightObstacle && !irLeftObstacle) {
            // Front + Right blocked: full reverse & turn toward clear left
            roamTurnRight = false;
            roamReverseDuration = 340;
            roamTurnDuration = 430;
          } else {
            // Both IR or straight ultrasonic blocked: reverse & alternate turn direction
            roamTurnRight = !roamTurnRight;
            roamReverseDuration = 360;
            roamTurnDuration = 450;
          }
        }
        roamStateTimer = now;
      }
      break;

    case ROAM_REVERSING:
      applyMotors(BACKWARD, currentSpeed);
      if (now - roamStateTimer > roamReverseDuration) {
        applyMotors(STOP, 0);
        roamState = ROAM_TURNING;
        roamStateTimer = now;
      }
      break;

    case ROAM_TURNING:
      applyMotors(roamTurnRight ? RIGHT : LEFT, currentSpeed);
      if (now - roamStateTimer > roamTurnDuration) {
        applyMotors(STOP, 0);
        roamState = ROAM_CRUISE_FORWARD;
      }
      break;

    case ROAM_ESCAPE_MANEUVER:
      // Stuck escape sequence: Long reverse (650ms) then wide 180° spin (800ms)
      if (now - roamStateTimer < 650) {
        applyMotors(BACKWARD, currentSpeed);
      } else if (now - roamStateTimer < 1450) {
        applyMotors(roamTurnRight ? RIGHT : LEFT, currentSpeed);
      } else {
        applyMotors(STOP, 0);
        roamState = ROAM_CRUISE_FORWARD;
      }
      break;
  }
}

// =============================================================================
// 7. EMBEDDED MOBILE-FIRST WEB APP (HTML, CSS, JS in PROGMEM)
// =============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
  <meta name="theme-color" content="#070b14">
  <meta name="apple-mobile-web-app-capable" content="yes">
  <meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
  <title>ESP32 Gas Explorer Pro Cockpit</title>
  <style>
    :root {
      --bg: #070b14;
      --card-bg: rgba(15, 23, 42, 0.75);
      --card-border: rgba(30, 41, 59, 0.8);
      --card-glow: rgba(6, 182, 212, 0.15);
      --cyan: #06b6d4;
      --cyan-bright: #22d3ee;
      --cyan-glow: 0 0 16px rgba(6, 182, 212, 0.5);
      --danger: #ef4444;
      --danger-glow: 0 0 20px rgba(239, 68, 68, 0.6);
      --warning: #f59e0b;
      --success: #10b981;
      --purple: #a855f7;
      --purple-glow: 0 0 16px rgba(168, 85, 247, 0.5);
      --text: #f8fafc;
      --text-muted: #94a3b8;
      --safe-bottom: env(safe-area-inset-bottom, 0px);
    }

    * {
      box-sizing: border-box;
      margin: 0;
      padding: 0;
      -webkit-tap-highlight-color: transparent;
      user-select: none;
      -webkit-user-select: none;
      touch-action: manipulation;
    }

    html, body {
      width: 100%;
      height: 100%;
      overflow-x: hidden;
      overscroll-behavior: none;
      background: var(--bg);
      background-image: 
        radial-gradient(ellipse 80% 50% at 50% -20%, rgba(6, 182, 212, 0.15), transparent),
        radial-gradient(circle at 100% 100%, rgba(168, 85, 247, 0.08), transparent);
      color: var(--text);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, system-ui, sans-serif;
    }

    /* Main App Layout */
    .app-wrapper {
      display: flex;
      flex-direction: column;
      min-height: 100vh;
      min-height: 100dvh;
      padding: 8px 10px calc(8px + var(--safe-bottom));
      max-width: 1200px;
      margin: 0 auto;
      gap: 8px;
    }

    /* Header Nav */
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 8px 12px;
      background: var(--card-bg);
      border: 1px solid var(--card-border);
      border-radius: 12px;
      backdrop-filter: blur(16px);
      -webkit-backdrop-filter: blur(16px);
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 8px;
      font-size: 0.95rem;
      font-weight: 800;
      letter-spacing: 0.5px;
    }

    .badge-pill {
      font-size: 0.65rem;
      padding: 2px 7px;
      border-radius: 20px;
      background: rgba(6, 182, 212, 0.15);
      color: var(--cyan);
      border: 1px solid rgba(6, 182, 212, 0.4);
      font-weight: 700;
    }

    .header-actions {
      display: flex;
      align-items: center;
      gap: 6px;
    }

    .icon-btn {
      background: rgba(30, 41, 59, 0.6);
      border: 1px solid var(--card-border);
      color: var(--text-muted);
      border-radius: 8px;
      padding: 6px 9px;
      font-size: 0.8rem;
      font-weight: 600;
      cursor: pointer;
      display: flex;
      align-items: center;
      gap: 4px;
      transition: all 0.2s;
    }

    .icon-btn:active {
      transform: scale(0.94);
    }

    .icon-btn.active {
      background: rgba(6, 182, 212, 0.2);
      border-color: var(--cyan);
      color: var(--cyan-bright);
    }

    .ping-indicator {
      display: flex;
      align-items: center;
      gap: 5px;
      font-size: 0.72rem;
      font-weight: 700;
      padding: 4px 8px;
      border-radius: 6px;
      background: rgba(15, 23, 42, 0.8);
      border: 1px solid var(--card-border);
    }

    .status-dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--danger);
      box-shadow: 0 0 6px var(--danger);
      transition: all 0.3s;
    }

    .status-dot.online {
      background: var(--success);
      box-shadow: 0 0 8px var(--success);
    }

    /* Danger Banner */
    .danger-alert-banner {
      display: none;
      background: linear-gradient(90deg, #991b1b, #ef4444, #991b1b);
      color: #fff;
      padding: 8px 14px;
      border-radius: 10px;
      font-size: 0.85rem;
      font-weight: 800;
      text-align: center;
      text-transform: uppercase;
      letter-spacing: 1px;
      animation: alertPulse 1.2s infinite;
      box-shadow: var(--danger-glow);
    }

    @keyframes alertPulse {
      0%, 100% { transform: scale(1); opacity: 0.95; }
      50% { transform: scale(1.01); opacity: 1; }
    }

    /* Main Grid Layout */
    .cockpit-grid {
      display: grid;
      grid-template-columns: 1fr;
      gap: 8px;
      flex: 1;
    }

    @media (min-width: 900px) {
      .cockpit-grid {
        grid-template-columns: 1.15fr 1fr;
      }
    }

    /* Cards */
    .hud-card {
      background: var(--card-bg);
      border: 1px solid var(--card-border);
      border-radius: 14px;
      padding: 12px;
      display: flex;
      flex-direction: column;
      gap: 10px;
      backdrop-filter: blur(12px);
      -webkit-backdrop-filter: blur(12px);
      box-shadow: 0 4px 20px rgba(0, 0, 0, 0.25);
    }

    .hud-header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      border-bottom: 1px solid rgba(51, 65, 85, 0.4);
      padding-bottom: 6px;
    }

    .hud-title {
      font-size: 0.82rem;
      font-weight: 800;
      color: var(--cyan);
      letter-spacing: 0.5px;
      display: flex;
      align-items: center;
      gap: 6px;
    }

    /* Gauge & Gas Overview */
    .gas-stage {
      display: grid;
      grid-template-columns: 140px 1fr;
      gap: 10px;
      align-items: center;
      padding: 4px 0;
    }

    @media (max-width: 380px) {
      .gas-stage {
        grid-template-columns: 1fr;
        justify-items: center;
      }
    }

    .gauge-container {
      position: relative;
      width: 130px;
      height: 130px;
      display: flex;
      align-items: center;
      justify-content: center;
    }

    .gauge-svg {
      transform: rotate(-90deg);
      width: 130px;
      height: 130px;
    }

    .gauge-track {
      fill: none;
      stroke: #1e293b;
      stroke-width: 11;
    }

    .gauge-progress {
      fill: none;
      stroke: var(--cyan);
      stroke-width: 11;
      stroke-linecap: round;
      stroke-dasharray: 339;
      stroke-dashoffset: 339;
      transition: stroke-dashoffset 0.3s ease, stroke 0.3s ease;
    }

    .gauge-content {
      position: absolute;
      text-align: center;
    }

    .gauge-ppm {
      font-size: 1.85rem;
      font-weight: 900;
      line-height: 1;
      color: #fff;
    }

    .gauge-label {
      font-size: 0.65rem;
      color: var(--text-muted);
      text-transform: uppercase;
      font-weight: 700;
      margin-top: 3px;
    }

    .gas-metrics {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      width: 100%;
    }

    .metric-chip {
      background: rgba(15, 23, 42, 0.7);
      border: 1px solid var(--card-border);
      border-radius: 8px;
      padding: 6px 10px;
      display: flex;
      flex-direction: column;
    }

    .metric-name {
      font-size: 0.65rem;
      color: var(--text-muted);
      font-weight: 600;
      text-transform: uppercase;
    }

    .metric-value {
      font-size: 1rem;
      font-weight: 800;
      color: #fff;
    }

    /* Canvas Chart */
    .chart-box {
      width: 100%;
      height: 95px;
      background: rgba(10, 15, 29, 0.75);
      border-radius: 8px;
      border: 1px solid rgba(51, 65, 85, 0.4);
      position: relative;
      overflow: hidden;
    }

    canvas {
      width: 100%;
      height: 100%;
      display: block;
    }

    /* Radar & Obstacle Card */
    .radar-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
    }

    .radar-card {
      background: rgba(15, 23, 42, 0.6);
      border: 1px solid var(--card-border);
      border-radius: 8px;
      padding: 8px 10px;
      display: flex;
      flex-direction: column;
      gap: 4px;
    }

    .bar-shell {
      width: 100%;
      height: 6px;
      background: #1e293b;
      border-radius: 3px;
      overflow: hidden;
    }

    .bar-core {
      height: 100%;
      background: var(--cyan);
      width: 50%;
      transition: width 0.25s ease, background 0.25s ease;
    }

    .ir-indicators {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      margin-top: 4px;
    }

    .ir-badge {
      font-size: 0.65rem;
      font-weight: 800;
      text-align: center;
      padding: 3px 6px;
      border-radius: 6px;
      background: rgba(16, 185, 129, 0.12);
      border: 1px solid rgba(16, 185, 129, 0.35);
      color: var(--success);
      letter-spacing: 0.4px;
      transition: all 0.2s ease;
    }

    .ir-badge.blocked {
      background: rgba(239, 68, 68, 0.22);
      border-color: var(--danger);
      color: #fca5a5;
      box-shadow: var(--danger-glow);
    }

    /* Mode Switcher Tabs */
    .mode-tab-group {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      background: rgba(10, 15, 29, 0.8);
      padding: 4px;
      border-radius: 10px;
      border: 1px solid var(--card-border);
    }

    .mode-tab {
      padding: 10px;
      border: none;
      border-radius: 8px;
      background: transparent;
      color: var(--text-muted);
      font-size: 0.85rem;
      font-weight: 800;
      display: flex;
      align-items: center;
      justify-content: center;
      gap: 6px;
      cursor: pointer;
      transition: all 0.2s ease;
    }

    .mode-tab.active {
      background: linear-gradient(135deg, #0284c7, var(--cyan));
      color: #fff;
      box-shadow: var(--cyan-glow);
    }

    .mode-tab.active.auto-active {
      background: linear-gradient(135deg, #7c3aed, var(--purple));
      box-shadow: var(--purple-glow);
    }

    /* Roam Active Panel */
    .roam-panel {
      display: none;
      background: rgba(168, 85, 247, 0.12);
      border: 1px solid rgba(168, 85, 247, 0.4);
      border-radius: 10px;
      padding: 12px;
      text-align: center;
      font-size: 0.82rem;
      color: #e9d5ff;
      animation: pulseSoft 2.5s infinite;
    }

    @keyframes pulseSoft {
      0%, 100% { opacity: 0.85; }
      50% { opacity: 1; }
    }

    /* Quick Action Buttons (Headlight, Horn, Turbo, Brake) */
    .quick-bar {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 6px;
    }

    .action-btn {
      background: rgba(30, 41, 59, 0.7);
      border: 1px solid var(--card-border);
      color: var(--text);
      border-radius: 8px;
      padding: 8px 4px;
      font-size: 0.75rem;
      font-weight: 700;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 4px;
      cursor: pointer;
      transition: all 0.15s;
    }

    .action-btn:active {
      transform: scale(0.92);
    }

    .action-btn.active-light {
      background: rgba(245, 158, 11, 0.25);
      border-color: var(--warning);
      color: #fde047;
      box-shadow: 0 0 12px rgba(245, 158, 11, 0.4);
    }

    .action-btn.active-horn {
      background: rgba(239, 68, 68, 0.3);
      border-color: var(--danger);
      color: #fca5a5;
    }

    /* Touch Directional Controls */
    .flight-stick-area {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      padding: 4px 0;
      gap: 6px;
    }

    .dpad-matrix {
      display: grid;
      grid-template-columns: repeat(3, 80px);
      grid-template-rows: repeat(3, 76px);
      gap: 8px;
      justify-content: center;
    }

    @media (max-width: 360px) {
      .dpad-matrix {
        grid-template-columns: repeat(3, 72px);
        grid-template-rows: repeat(3, 70px);
        gap: 6px;
      }
    }

    .pad-btn {
      background: rgba(30, 41, 59, 0.85);
      border: 1px solid #334155;
      color: #fff;
      border-radius: 14px;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      font-size: 1.5rem;
      cursor: pointer;
      touch-action: manipulation;
      transition: all 0.1s ease;
      box-shadow: 0 4px 10px rgba(0, 0, 0, 0.35);
    }

    .pad-btn:active, .pad-btn.pressed {
      background: var(--cyan);
      color: #070b14;
      box-shadow: var(--cyan-glow);
      transform: scale(0.94);
    }

    .pad-btn span {
      font-size: 0.65rem;
      font-weight: 800;
      letter-spacing: 0.5px;
      margin-top: 2px;
      color: var(--text-muted);
    }

    .pad-btn:active span, .pad-btn.pressed span {
      color: #070b14;
    }

    .pad-btn.center-brake {
      background: rgba(239, 68, 68, 0.2);
      border-color: rgba(239, 68, 68, 0.5);
      color: #fca5a5;
      font-size: 0.95rem;
      font-weight: 900;
    }

    .pad-btn.center-brake:active, .pad-btn.center-brake.pressed {
      background: var(--danger);
      color: #fff;
      box-shadow: var(--danger-glow);
    }

    /* Speed Gears Bar */
    .speed-gear-container {
      display: flex;
      flex-direction: column;
      gap: 6px;
      background: rgba(15, 23, 42, 0.6);
      border: 1px solid var(--card-border);
      border-radius: 10px;
      padding: 8px 12px;
    }

    .speed-header {
      display: flex;
      justify-content: space-between;
      font-size: 0.75rem;
      color: var(--text-muted);
      font-weight: 700;
    }

    .gear-presets {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 6px;
    }

    .gear-btn {
      background: rgba(30, 41, 59, 0.6);
      border: 1px solid var(--card-border);
      color: var(--text-muted);
      border-radius: 6px;
      padding: 5px;
      font-size: 0.72rem;
      font-weight: 800;
      cursor: pointer;
    }

    .gear-btn.selected {
      background: var(--cyan);
      color: #070b14;
      border-color: var(--cyan);
      font-weight: 900;
    }

    .speed-slider {
      -webkit-appearance: none;
      width: 100%;
      height: 7px;
      background: #1e293b;
      border-radius: 4px;
      outline: none;
      margin-top: 4px;
    }

    .speed-slider::-webkit-slider-thumb {
      -webkit-appearance: none;
      width: 20px;
      height: 20px;
      border-radius: 50%;
      background: var(--cyan);
      box-shadow: var(--cyan-glow);
      cursor: pointer;
    }

    /* Modal for Config & Calibration */
    .modal-overlay {
      display: none;
      position: fixed;
      inset: 0;
      background: rgba(0, 0, 0, 0.75);
      backdrop-filter: blur(8px);
      z-index: 100;
      align-items: center;
      justify-content: center;
      padding: 16px;
    }

    .modal-card {
      background: #0f172a;
      border: 1px solid var(--cyan);
      box-shadow: 0 0 25px rgba(6, 182, 212, 0.3);
      border-radius: 16px;
      padding: 20px;
      width: 100%;
      max-width: 420px;
      display: flex;
      flex-direction: column;
      gap: 14px;
    }

    .modal-title {
      font-size: 1rem;
      font-weight: 800;
      color: var(--cyan-bright);
      display: flex;
      justify-content: space-between;
      align-items: center;
    }

    .field-group {
      display: flex;
      flex-direction: column;
      gap: 6px;
    }

    .field-label {
      font-size: 0.75rem;
      color: var(--text-muted);
      font-weight: 700;
    }

    .field-input {
      background: #1e293b;
      border: 1px solid #334155;
      color: #fff;
      padding: 8px 12px;
      border-radius: 8px;
      font-size: 0.9rem;
      outline: none;
    }

    .modal-btn-row {
      display: flex;
      gap: 10px;
      margin-top: 6px;
    }

    .primary-btn {
      flex: 1;
      background: var(--cyan);
      color: #070b14;
      border: none;
      padding: 10px;
      border-radius: 8px;
      font-weight: 800;
      cursor: pointer;
    }

    .secondary-btn {
      background: #334155;
      color: #fff;
      border: none;
      padding: 10px 16px;
      border-radius: 8px;
      font-weight: 700;
      cursor: pointer;
    }

    /* Landscape Mode Optimizations */
    @media (orientation: landscape) and (max-height: 550px) {
      .app-wrapper {
        padding: 4px 8px;
        gap: 6px;
      }
      header {
        padding: 4px 10px;
      }
      .cockpit-grid {
        grid-template-columns: 1fr 1fr;
      }
      .dpad-matrix {
        grid-template-columns: repeat(3, 62px);
        grid-template-rows: repeat(3, 58px);
        gap: 4px;
      }
      .pad-btn {
        font-size: 1.2rem;
      }
      .chart-box {
        height: 70px;
      }
      .gauge-container {
        width: 100px;
        height: 100px;
      }
      .gauge-svg {
        width: 100px;
        height: 100px;
      }
      .gauge-ppm {
        font-size: 1.4rem;
      }
    }
  </style>
</head>
<body>

  <div class="app-wrapper">
    <!-- Top Cockpit Header -->
    <header>
      <div class="brand">
        <span>🚗 GAS ROVER PRO</span>
        <span class="badge-pill" id="connPill">AP LINK</span>
      </div>

      <div class="header-actions">
        <!-- Fullscreen Button -->
        <button class="icon-btn" id="btnFullscreen" onclick="toggleFullscreen()" title="Toggle Fullscreen">⛶ FULL</button>
        <!-- Audio Alarm Toggle -->
        <button class="icon-btn active" id="btnSound" onclick="toggleSound()" title="Sound Alarm">🔊</button>
        <!-- Config Modal Trigger -->
        <button class="icon-btn" onclick="openConfigModal()" title="Settings & Calibration">⚙️</button>
        <!-- Ping Latency Indicator -->
        <div class="ping-indicator">
          <div class="status-dot" id="pingDot"></div>
          <span id="pingLabel">-- ms</span>
        </div>
      </div>
    </header>

    <!-- Hazard Alert Banner -->
    <div class="danger-alert-banner" id="dangerAlert">
      ⚠️ CRITICAL GAS / SMOKE LEAK DETECTED! TAKE IMMEDIATE ACTION!
    </div>

    <!-- Main Cockpit Grid -->
    <div class="cockpit-grid">
      
      <!-- LEFT HUD: Telemetry & Sensor Analytics -->
      <div class="hud-card">
        <div class="hud-header">
          <div class="hud-title">
            <span>📡 HAZMAT TELEMETRY (MQ SENSOR)</span>
          </div>
          <span id="gasStatusPill" style="font-size: 0.7rem; font-weight: 800; padding: 2px 8px; border-radius: 12px; background: rgba(16, 185, 129, 0.2); color: var(--success);">CLEAN AIR</span>
        </div>

        <!-- Gauge & Live Stats -->
        <div class="gas-stage">
          <div class="gauge-container">
            <svg class="gauge-svg">
              <circle class="gauge-track" cx="65" cy="65" r="54"></circle>
              <circle class="gauge-progress" id="gaugeRing" cx="65" cy="65" r="54"></circle>
            </svg>
            <div class="gauge-content">
              <div class="gauge-ppm" id="gasPpmText">--</div>
              <div class="gauge-label">PPM INDEX</div>
            </div>
          </div>

          <div class="gas-metrics">
            <div class="metric-chip">
              <span class="metric-name">PEAK RECORDED</span>
              <span class="metric-value" id="peakGasVal">-- PPM</span>
            </div>
            <div class="metric-chip">
              <span class="metric-name">ALARM TRIGGER</span>
              <span class="metric-value" id="dangerLimitVal">650 PPM</span>
            </div>
            <div class="metric-chip">
              <span class="metric-name">WARMING THRESHOLD</span>
              <span class="metric-value" id="warningLimitVal">450 PPM</span>
            </div>
            <div class="metric-chip">
              <span class="metric-name">TELEMETRY LOGS</span>
              <span class="metric-value" id="logCountVal">0 PTS</span>
            </div>
          </div>
        </div>

        <!-- Real-Time Trend Strip Chart -->
        <div class="hud-header" style="margin-top: 2px;">
          <span style="font-size: 0.72rem; font-weight: 700; color: var(--text-muted);">LIVE ROLLING GAS CONCENTRATION GRAPH</span>
          <button class="icon-btn" onclick="downloadCsvLog()" style="padding: 2px 6px; font-size: 0.68rem;">📥 EXPORT CSV</button>
        </div>
        <div class="chart-box">
          <canvas id="gasCanvas"></canvas>
        </div>

        <!-- Radar & Vehicle State -->
        <div class="radar-grid">
          <div class="radar-card">
            <div class="hud-title" style="justify-content: space-between;">
              <span>OBSTACLE RADAR</span>
              <span id="obstacleDistText" style="color: #fff; font-size: 0.95rem;">-- cm</span>
            </div>
            <div class="bar-shell">
              <div class="bar-core" id="radarBar"></div>
            </div>
            <div class="ir-indicators">
              <div class="ir-badge" id="irLeftBadge">IR-L: CLEAR</div>
              <div class="ir-badge" id="irRightBadge">IR-R: CLEAR</div>
            </div>
          </div>

          <div class="radar-card">
            <div class="hud-title" style="justify-content: space-between;">
              <span>MOTION STATE</span>
              <span id="carMotionText" style="color: var(--cyan); font-size: 0.85rem;">STOPPED</span>
            </div>
            <div class="bar-shell">
              <div class="bar-core" id="motionBar" style="width: 100%; background: #334155;"></div>
            </div>
          </div>
        </div>
      </div>

      <!-- RIGHT HUD: Vehicle Controls & Navigation -->
      <div class="hud-card">
        <div class="hud-header">
          <div class="hud-title">
            <span>🕹️ VEHICLE COMMAND CONSOLE</span>
          </div>
          <span id="modeStatusLabel" style="font-size: 0.7rem; font-weight: 800; color: var(--cyan);">MANUAL</span>
        </div>

        <!-- Mode Toggle Tabs -->
        <div class="mode-tab-group">
          <button class="mode-tab active" id="tabManual" onclick="switchMode('manual')">
            🎮 MANUAL DRIVE
          </button>
          <button class="mode-tab" id="tabAuto" onclick="switchMode('auto')">
            🤖 AUTO ROAM
          </button>
        </div>

        <!-- Auto Roaming Active Status Card -->
        <div class="roam-panel" id="roamPanel">
          <strong>🛰️ AUTONOMOUS ROAMING ACTIVE</strong>
          <p style="margin-top: 4px; font-size: 0.75rem; opacity: 0.85;">
            Ultrasonic + Dual IR sensor fusion, directional evasion, and corner-escape routines engaged. Manual controls are paused.
          </p>
        </div>

        <!-- Quick Cockpit Action Bar (Light, Horn, E-Brake, WakeLock) -->
        <div class="quick-bar">
          <button class="action-btn" id="btnLight" onclick="toggleLight()">
            <span>💡</span>
            <span>HEADLIGHT</span>
          </button>
          <button class="action-btn" id="btnHorn" onpointerdown="sendHorn(true)" onpointerup="sendHorn(false)">
            <span>📢</span>
            <span>HORN</span>
          </button>
          <button class="action-btn" id="btnWakeLock" onclick="toggleWakeLock()">
            <span>📱</span>
            <span id="wakeLockLabel">KEEP AWAKE</span>
          </button>
          <button class="action-btn" style="color: #f87171;" onclick="sendMove('S')">
            <span>🛑</span>
            <span>E-BRAKE</span>
          </button>
        </div>

        <!-- Touch D-Pad Matrix with Diagonal / Steering Support -->
        <div class="flight-stick-area" id="touchControlArea">
          <div class="dpad-matrix">
            <div></div>
            <button class="pad-btn" id="btnF" onpointerdown="sendMove('F')" onpointerup="sendMove('S')" onpointerleave="sendMove('S')">
              ▲<span>FWD</span>
            </button>
            <div></div>

            <button class="pad-btn" id="btnL" onpointerdown="sendMove('L')" onpointerup="sendMove('S')" onpointerleave="sendMove('S')">
              ◀<span>LEFT</span>
            </button>
            <button class="pad-btn center-brake" id="btnS" onclick="sendMove('S')">
              STOP<span>BRAKE</span>
            </button>
            <button class="pad-btn" id="btnR" onpointerdown="sendMove('R')" onpointerup="sendMove('S')" onpointerleave="sendMove('S')">
              ▶<span>RIGHT</span>
            </button>

            <div></div>
            <button class="pad-btn" id="btnB" onpointerdown="sendMove('B')" onpointerup="sendMove('S')" onpointerleave="sendMove('S')">
              ▼<span>REV</span>
            </button>
            <div></div>
          </div>
        </div>

        <!-- Speed Gears & PWM Slider -->
        <div class="speed-gear-container">
          <div class="speed-header">
            <span>THROTTLE SPEED CONTROL</span>
            <span id="throttleLabel">200 / 255 (78%)</span>
          </div>

          <div class="gear-presets">
            <button class="gear-btn" onclick="setGear(this, 140)">🐢 ECO (55%)</button>
            <button class="gear-btn selected" id="gearNorm" onclick="setGear(this, 200)">⚡ NORMAL (78%)</button>
            <button class="gear-btn" onclick="setGear(this, 255)">🚀 TURBO (100%)</button>
          </div>

          <input type="range" class="speed-slider" id="speedSlider" min="100" max="255" value="200" oninput="onSpeedSlider(this.value)">
        </div>

      </div>

    </div>
  </div>

  <!-- Settings & Calibration Modal -->
  <div class="modal-overlay" id="configModal">
    <div class="modal-card">
      <div class="modal-title">
        <span>⚙️ SYSTEM & SENSOR SETTINGS</span>
        <button onclick="closeConfigModal()" style="background:none; border:none; color:#fff; font-size:1.2rem; cursor:pointer;">✕</button>
      </div>

      <div class="field-group">
        <label class="field-label">GAS WARNING THRESHOLD (PPM / RAW)</label>
        <input type="number" class="field-input" id="cfgWarn" value="450">
      </div>

      <div class="field-group">
        <label class="field-label">GAS DANGER THRESHOLD (PPM / RAW)</label>
        <input type="number" class="field-input" id="cfgDanger" value="650">
      </div>

      <div class="field-group">
        <label class="field-label">OBSTACLE LIMIT (CM)</label>
        <input type="number" class="field-input" id="cfgObstacle" value="25">
      </div>

      <div class="field-group" style="display:flex; align-items:center; justify-content:space-between; padding: 6px 0;">
        <label class="field-label" style="margin:0;">MANUAL COLLISION GUARD (AUTO-BRAKE)</label>
        <input type="checkbox" id="cfgGuard" checked style="width:20px; height:20px; accent-color: var(--cyan); cursor:pointer;">
      </div>

      <div class="field-group" style="margin-top: 6px;">
        <button class="secondary-btn" onclick="calibrateBaseline()" style="background: rgba(6, 182, 212, 0.2); border: 1px solid var(--cyan); color: var(--cyan);">
          🎯 ZERO / CALIBRATE IN CLEAN AIR
        </button>
      </div>

      <div class="modal-btn-row">
        <button class="primary-btn" onclick="saveConfig()">SAVE & APPLY</button>
        <button class="secondary-btn" onclick="closeConfigModal()">CANCEL</button>
      </div>
    </div>
  </div>

  <script>
    // System State
    const state = {
      connected: false,
      mode: 'manual',
      gas: 120,
      peakGas: 120,
      distance: 50,
      irLeft: false,
      irRight: false,
      collisionGuard: true,
      speed: 200,
      action: 'STOPPED',
      light: false,
      sound: true,
      wakeLock: false,
      warnThreshold: 450,
      dangerThreshold: 650,
      obstacleLimit: 25,
      ping: 0
    };

    // Telemetry History Log for Live Chart & CSV Export
    const telemetryHistory = [];
    const chartWindow = 40;
    const historyChartData = new Array(chartWindow).fill(100);

    // Audio Synthesizer (Web Audio API)
    let audioCtx = null;
    function getAudioCtx() {
      if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
      if (audioCtx.state === 'suspended') audioCtx.resume();
      return audioCtx;
    }

    function playTone(freq, type = 'sine', duration = 0.15) {
      if (!state.sound) return;
      try {
        const ctx = getAudioCtx();
        const osc = ctx.createOscillator();
        const gain = ctx.createGain();
        osc.type = type;
        osc.frequency.setValueAtTime(freq, ctx.currentTime);
        gain.gain.setValueAtTime(0.12, ctx.currentTime);
        gain.gain.exponentialRampToValueAtTime(0.001, ctx.currentTime + duration);
        osc.connect(gain);
        gain.connect(ctx.destination);
        osc.start();
        osc.stop(ctx.currentTime + duration);
      } catch (e) {}
    }

    // Haptic Feedback for Mobile
    function triggerHaptic(ms = 25) {
      if ('vibrate' in navigator) {
        try { navigator.vibrate(ms); } catch (e) {}
      }
    }

    // Screen WakeLock API
    let wakeLockSentinel = null;
    async function toggleWakeLock() {
      if (!('wakeLock' in navigator)) {
        alert('Screen WakeLock is not supported by your browser.');
        return;
      }
      try {
        if (!state.wakeLock) {
          wakeLockSentinel = await navigator.wakeLock.request('screen');
          state.wakeLock = true;
          document.getElementById('wakeLockLabel').textContent = 'AWAKE: ON';
          document.getElementById('btnWakeLock').classList.add('active-light');
          triggerHaptic(40);
        } else {
          if (wakeLockSentinel) await wakeLockSentinel.release();
          wakeLockSentinel = null;
          state.wakeLock = false;
          document.getElementById('wakeLockLabel').textContent = 'KEEP AWAKE';
          document.getElementById('btnWakeLock').classList.remove('active-light');
        }
      } catch (err) {
        console.error('WakeLock error:', err);
      }
    }

    // Fullscreen Toggle
    function toggleFullscreen() {
      triggerHaptic(30);
      if (!document.fullscreenElement) {
        document.documentElement.requestFullscreen().catch(() => {});
      } else {
        document.exitFullscreen().catch(() => {});
      }
    }

    function toggleSound() {
      state.sound = !state.sound;
      const btn = document.getElementById('btnSound');
      btn.textContent = state.sound ? '🔊' : '🔇';
      btn.classList.toggle('active', state.sound);
      if (state.sound) playTone(587, 'sine', 0.1);
    }

    // Canvas Chart Rendering
    const canvas = document.getElementById('gasCanvas');
    const chartCtx = canvas.getContext('2d');

    function resizeChart() {
      canvas.width = canvas.parentElement.clientWidth * window.devicePixelRatio;
      canvas.height = canvas.parentElement.clientHeight * window.devicePixelRatio;
      chartCtx.scale(window.devicePixelRatio, window.devicePixelRatio);
    }
    window.addEventListener('resize', resizeChart);
    resizeChart();

    function renderChart() {
      const w = canvas.parentElement.clientWidth;
      const h = canvas.parentElement.clientHeight;
      chartCtx.clearRect(0, 0, w, h);

      // Grid lines
      chartCtx.strokeStyle = 'rgba(51, 65, 85, 0.35)';
      chartCtx.lineWidth = 1;
      chartCtx.beginPath();
      for (let y = 0; y < h; y += h / 3) {
        chartCtx.moveTo(0, y);
        chartCtx.lineTo(w, y);
      }
      chartCtx.stroke();

      const maxVal = Math.max(1000, ...historyChartData);
      const stepX = w / (chartWindow - 1);

      // Fill Gradient Area
      chartCtx.beginPath();
      historyChartData.forEach((val, i) => {
        const x = i * stepX;
        const y = h - (val / maxVal) * (h - 12) - 6;
        if (i === 0) chartCtx.moveTo(x, y);
        else chartCtx.lineTo(x, y);
      });
      chartCtx.lineTo(w, h);
      chartCtx.lineTo(0, h);
      chartCtx.closePath();

      const grad = chartCtx.createLinearGradient(0, 0, 0, h);
      if (state.gas > state.dangerThreshold) {
        grad.addColorStop(0, 'rgba(239, 68, 68, 0.45)');
        grad.addColorStop(1, 'rgba(239, 68, 68, 0.0)');
      } else {
        grad.addColorStop(0, 'rgba(6, 182, 212, 0.35)');
        grad.addColorStop(1, 'rgba(6, 182, 212, 0.0)');
      }
      chartCtx.fillStyle = grad;
      chartCtx.fill();

      // Stroke Line
      chartCtx.beginPath();
      historyChartData.forEach((val, i) => {
        const x = i * stepX;
        const y = h - (val / maxVal) * (h - 12) - 6;
        if (i === 0) chartCtx.moveTo(x, y);
        else chartCtx.lineTo(x, y);
      });
      chartCtx.strokeStyle = state.gas > state.dangerThreshold ? '#ef4444' : '#06b6d4';
      chartCtx.lineWidth = 2.5;
      chartCtx.stroke();
    }

    // UI Refresh Loop
    function updateCockpit() {
      // Ping & Status Dot
      const pingDot = document.getElementById('pingDot');
      const pingLabel = document.getElementById('pingLabel');
      if (state.connected) {
        pingDot.className = 'status-dot online';
        pingLabel.textContent = `${state.ping} ms`;
        pingLabel.style.color = '#10b981';
      } else {
        pingDot.className = 'status-dot';
        pingLabel.textContent = 'OFFLINE';
        pingLabel.style.color = '#ef4444';
      }

      // Gas Gauge
      const ring = document.getElementById('gaugeRing');
      const circumference = 2 * Math.PI * 54; // ~339
      const ratio = Math.min(Math.max(state.gas / 1000, 0), 1);
      ring.style.strokeDashoffset = circumference - (ratio * circumference);
      document.getElementById('gasPpmText').textContent = Math.round(state.gas);

      // Gas Thresholds & Alerts
      const statusPill = document.getElementById('gasStatusPill');
      const alertBanner = document.getElementById('dangerAlert');
      
      if (state.gas > state.peakGas) {
        state.peakGas = state.gas;
      }
      document.getElementById('peakGasVal').textContent = `${Math.round(state.peakGas)} PPM`;
      document.getElementById('dangerLimitVal').textContent = `${state.dangerThreshold} PPM`;
      document.getElementById('warningLimitVal').textContent = `${state.warnThreshold} PPM`;
      document.getElementById('logCountVal').textContent = `${telemetryHistory.length} PTS`;

      if (state.gas > state.dangerThreshold) {
        ring.style.stroke = 'var(--danger)';
        statusPill.textContent = 'CRITICAL HAZARD';
        statusPill.style.background = 'rgba(239, 68, 68, 0.25)';
        statusPill.style.color = 'var(--danger)';
        alertBanner.style.display = 'block';
        playTone(920, 'sawtooth', 0.2);
        triggerHaptic([80, 40, 80]);
      } else if (state.gas > state.warnThreshold) {
        ring.style.stroke = 'var(--warning)';
        statusPill.textContent = 'ELEVATED GAS';
        statusPill.style.background = 'rgba(245, 158, 11, 0.25)';
        statusPill.style.color = 'var(--warning)';
        alertBanner.style.display = 'none';
      } else {
        ring.style.stroke = 'var(--cyan)';
        statusPill.textContent = 'CLEAN AIR';
        statusPill.style.background = 'rgba(16, 185, 129, 0.2)';
        statusPill.style.color = 'var(--success)';
        alertBanner.style.display = 'none';
      }

      // Radar & Distance Bar
      const distText = document.getElementById('obstacleDistText');
      const radarBar = document.getElementById('radarBar');
      distText.textContent = state.distance > 0 ? `${Math.round(state.distance)} cm` : '--';
      const pct = Math.min(Math.max((state.distance / 100) * 100, 4), 100);
      radarBar.style.width = pct + '%';
      if (state.distance < 20 && state.distance > 0) {
        radarBar.style.background = 'var(--danger)';
      } else if (state.distance < 35 && state.distance > 0) {
        radarBar.style.background = 'var(--warning)';
      } else {
        radarBar.style.background = 'var(--cyan)';
      }

      // IR Left / Right Sensor Badges
      const irLBadge = document.getElementById('irLeftBadge');
      const irRBadge = document.getElementById('irRightBadge');
      if (irLBadge) {
        irLBadge.textContent = state.irLeft ? 'IR-L: BLOCKED' : 'IR-L: CLEAR';
        irLBadge.classList.toggle('blocked', state.irLeft);
      }
      if (irRBadge) {
        irRBadge.textContent = state.irRight ? 'IR-R: BLOCKED' : 'IR-R: CLEAR';
        irRBadge.classList.toggle('blocked', state.irRight);
      }

      // Vehicle Action Label
      document.getElementById('carMotionText').textContent = state.action || 'STOPPED';
      const btnLight = document.getElementById('btnLight');
      if (btnLight) btnLight.classList.toggle('active-light', state.light);

      // Mode Switch UI
      const isAuto = state.mode === 'auto';
      document.getElementById('tabAuto').classList.toggle('active', isAuto);
      document.getElementById('tabAuto').classList.toggle('auto-active', isAuto);
      document.getElementById('tabManual').classList.toggle('active', !isAuto);
      document.getElementById('roamPanel').style.display = isAuto ? 'block' : 'none';
      document.getElementById('touchControlArea').style.opacity = isAuto ? '0.35' : '1';
      document.getElementById('touchControlArea').style.pointerEvents = isAuto ? 'none' : 'auto';
      document.getElementById('modeStatusLabel').textContent = isAuto ? 'AUTONOMOUS ROAM' : 'MANUAL DRIVE';
      document.getElementById('modeStatusLabel').style.color = isAuto ? 'var(--purple)' : 'var(--cyan)';

      renderChart();
    }

    // High Speed Communication Loop
    async function pollTelemetry() {
      const t0 = performance.now();
      try {
        const res = await fetch('/data', { cache: 'no-store' });
        if (!res.ok) throw new Error('Bad response');
        const d = await res.json();
        state.ping = Math.round(performance.now() - t0);
        state.connected = true;
        state.gas = Number(d.gas) || 0;
        state.distance = Number(d.dist) || 0;
        if (d.irL !== undefined) state.irLeft = Boolean(d.irL);
        if (d.irR !== undefined) state.irRight = Boolean(d.irR);
        if (d.guard !== undefined) state.collisionGuard = Boolean(d.guard);
        state.mode = d.mode || state.mode;
        state.action = d.action || state.action;
        if (d.light !== undefined) state.light = Boolean(d.light);
        if (d.speed) state.speed = d.speed;

        // Log point
        const point = {
          time: new Date().toLocaleTimeString(),
          gas: state.gas,
          dist: state.distance,
          irL: state.irLeft ? 1 : 0,
          irR: state.irRight ? 1 : 0,
          action: state.action
        };
        telemetryHistory.push(point);
        if (telemetryHistory.length > 500) telemetryHistory.shift();

        historyChartData.push(state.gas);
        historyChartData.shift();
      } catch (err) {
        // Fallback simulation when running locally in browser
        if (window.location.protocol === 'file:' || window.location.hostname === 'localhost' || window.location.hostname === '127.0.0.1') {
          runLocalSimulator();
        } else {
          state.connected = false;
        }
      }
      updateCockpit();
    }

    // Standalone Simulator
    function runLocalSimulator() {
      state.connected = true;
      state.ping = Math.round(12 + Math.random() * 8);
      document.getElementById('connPill').textContent = 'SIMULATOR';
      
      // Organic fluctuation
      const noise = (Math.random() - 0.49) * 18;
      state.gas = Math.max(80, Math.min(950, state.gas + noise));
      historyChartData.push(state.gas);
      historyChartData.shift();

      telemetryHistory.push({
        time: new Date().toLocaleTimeString(),
        gas: state.gas,
        dist: state.distance,
        irL: state.irLeft ? 1 : 0,
        irR: state.irRight ? 1 : 0,
        action: state.action
      });
      if (telemetryHistory.length > 500) telemetryHistory.shift();

      if (state.mode === 'auto') {
        state.distance = Math.round(14 + Math.random() * 75);
        state.irLeft = Math.random() < 0.16;
        state.irRight = Math.random() < 0.16;
        if (state.distance < state.obstacleLimit || (state.irLeft && state.irRight)) {
          state.action = 'AVOIDING FRONT';
        } else if (state.irLeft) {
          state.action = 'TURNING RIGHT';
        } else if (state.irRight) {
          state.action = 'TURNING LEFT';
        } else {
          state.action = 'CRUISING FORWARD';
        }
      } else {
        state.irLeft = false;
        state.irRight = false;
      }
    }

    // Movement Dispatcher
    async function sendMove(dir) {
      if (state.mode === 'auto') return;
      triggerHaptic(dir === 'S' ? 40 : 20);
      highlightPad(dir);

      if (dir === 'F') playTone(440, 'triangle', 0.08);
      else if (dir === 'B') playTone(330, 'triangle', 0.08);
      else if (dir === 'L' || dir === 'R') playTone(500, 'triangle', 0.08);

      try {
        await fetch(`/move?dir=${dir}`);
      } catch (e) {
        const names = { F: 'FORWARD', B: 'BACKWARD', L: 'LEFT', R: 'RIGHT', S: 'STOPPED' };
        state.action = names[dir] || 'STOPPED';
        updateCockpit();
      }
    }

    function highlightPad(dir) {
      const map = { F: 'btnF', B: 'btnB', L: 'btnL', R: 'btnR', S: 'btnS' };
      const el = document.getElementById(map[dir]);
      if (el) {
        el.classList.add('pressed');
        if (dir === 'S') setTimeout(() => el.classList.remove('pressed'), 180);
      }
    }

    async function switchMode(m) {
      triggerHaptic(40);
      playTone(m === 'auto' ? 650 : 520, 'sine', 0.15);
      state.mode = m;
      state.action = m === 'auto' ? 'ROAMING' : 'STOPPED';
      updateCockpit();
      try {
        await fetch(`/mode?val=${m}`);
      } catch (e) {}
    }

    async function toggleLight() {
      state.light = !state.light;
      triggerHaptic(30);
      playTone(700, 'sine', 0.1);
      document.getElementById('btnLight').classList.toggle('active-light', state.light);
      try {
        await fetch(`/light?val=${state.light ? '1' : '0'}`);
      } catch (e) {}
    }

    async function sendHorn(on) {
      triggerHaptic(on ? 60 : 10);
      document.getElementById('btnHorn').classList.toggle('active-horn', on);
      if (on) playTone(820, 'square', 0.3);
      try {
        await fetch(`/horn?val=${on ? '1' : '0'}`);
      } catch (e) {}
    }

    // Speed Throttle
    function setGear(btn, pwm) {
      triggerHaptic(25);
      document.querySelectorAll('.gear-btn').forEach(b => b.classList.remove('selected'));
      if (btn) btn.classList.add('selected');
      document.getElementById('speedSlider').value = pwm;
      onSpeedSlider(pwm);
    }

    function onSpeedSlider(val) {
      const pct = Math.round((val / 255) * 100);
      document.getElementById('throttleLabel').textContent = `${val} / 255 (${pct}%)`;
      state.speed = val;
      fetch(`/speed?val=${val}`).catch(() => {});
    }

    // CSV Telemetry Export
    function downloadCsvLog() {
      triggerHaptic(35);
      if (telemetryHistory.length === 0) {
        alert('No telemetry collected yet.');
        return;
      }
      let csv = 'Timestamp,Gas_PPM,Obstacle_Distance_CM,IR_Left,IR_Right,Car_State\n';
      telemetryHistory.forEach(r => {
        csv += `${r.time},${r.gas},${r.dist},${r.irL ?? 0},${r.irR ?? 0},"${r.action}"\n`;
      });
      const blob = new Blob([csv], { type: 'text/csv;charset=utf-8;' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `esp32_gas_car_log_${Date.now()}.csv`;
      a.click();
      URL.revokeObjectURL(url);
    }

    // Configuration Modal
    function openConfigModal() {
      triggerHaptic(25);
      document.getElementById('cfgWarn').value = state.warnThreshold;
      document.getElementById('cfgDanger').value = state.dangerThreshold;
      document.getElementById('cfgObstacle').value = state.obstacleLimit;
      document.getElementById('cfgGuard').checked = state.collisionGuard;
      document.getElementById('configModal').style.display = 'flex';
    }

    function closeConfigModal() {
      document.getElementById('configModal').style.display = 'none';
    }

    async function saveConfig() {
      state.warnThreshold = Number(document.getElementById('cfgWarn').value) || 450;
      state.dangerThreshold = Number(document.getElementById('cfgDanger').value) || 650;
      state.obstacleLimit = Number(document.getElementById('cfgObstacle').value) || 25;
      state.collisionGuard = document.getElementById('cfgGuard').checked;
      closeConfigModal();
      triggerHaptic(40);
      playTone(800, 'sine', 0.15);
      try {
        await fetch(`/config?warn=${state.warnThreshold}&danger=${state.dangerThreshold}&obs=${state.obstacleLimit}&guard=${state.collisionGuard ? 1 : 0}`);
      } catch (e) {}
      updateCockpit();
    }

    async function calibrateBaseline() {
      triggerHaptic(60);
      playTone(1000, 'sine', 0.2);
      alert('Calibrating baseline zero for clean air...');
      try {
        await fetch('/calibrate');
      } catch (e) {}
    }

    // Cleanup pressed state on pointer release
    window.addEventListener('pointerup', () => {
      document.querySelectorAll('.pad-btn.pressed').forEach(b => b.classList.remove('pressed'));
    });
    window.addEventListener('pointercancel', () => {
      document.querySelectorAll('.pad-btn.pressed').forEach(b => b.classList.remove('pressed'));
    });

    // Keyboard support
    window.addEventListener('keydown', (e) => {
      if (e.repeat || state.mode === 'auto') return;
      if (['ArrowUp', 'w', 'W'].includes(e.key)) sendMove('F');
      else if (['ArrowDown', 's', 'S'].includes(e.key)) sendMove('B');
      else if (['ArrowLeft', 'a', 'A'].includes(e.key)) sendMove('L');
      else if (['ArrowRight', 'd', 'D'].includes(e.key)) sendMove('R');
      else if (e.key === ' ') sendMove('S');
    });

    window.addEventListener('keyup', (e) => {
      if (state.mode === 'auto') return;
      if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'w', 'a', 's', 'd', 'W', 'A', 'S', 'D'].includes(e.key)) {
        sendMove('S');
        document.querySelectorAll('.pad-btn').forEach(b => b.classList.remove('pressed'));
      }
    });

    // Start Telemetry
    setInterval(pollTelemetry, 220);
    updateCockpit();
  </script>
</body>
</html>
)rawliteral";

// =============================================================================
// 8. HTTP ROUTE HANDLERS
// =============================================================================
void handleRoot() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/html", INDEX_HTML);
}

void handleMove() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (currentMode == MODE_AUTO) {
    server.send(200, "application/json", "{\"status\":\"blocked_in_auto\"}");
    return;
  }

  if (server.hasArg("dir")) {
    String dirStr = server.arg("dir");
    char d = dirStr.charAt(0);
    if (d == 'F' && collisionGuardEnabled && isFrontObstacleBlocked()) {
      applyMotors(STOP, 0);
      server.send(200, "application/json", "{\"status\":\"obstacle_blocked\"}");
      return;
    }
    switch (d) {
      case 'F': applyMotors(FORWARD, currentSpeed); break;
      case 'B': applyMotors(BACKWARD, currentSpeed); break;
      case 'L': applyMotors(LEFT, currentSpeed); break;
      case 'R': applyMotors(RIGHT, currentSpeed); break;
      case 'S':
      default:  applyMotors(STOP, 0); break;
    }
  }
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleMode() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("val")) {
    String modeStr = server.arg("val");
    if (modeStr == "auto") {
      currentMode = MODE_AUTO;
      roamState = ROAM_CRUISE_FORWARD;
      consecutiveTurns = 0;
    } else {
      currentMode = MODE_MANUAL;
      applyMotors(STOP, 0);
    }
  }
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleSpeed() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("val")) {
    int s = server.arg("val").toInt();
    currentSpeed = constrain(s, 100, 255);
    if (currentDir != STOP) {
      setMotorPWM(currentSpeed);
    }
  }
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleLight() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("val")) {
    headlightState = (server.arg("val") == "1");
    digitalWrite(HEADLIGHT_PIN, headlightState ? HIGH : LOW);
  }
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleHorn() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("val")) {
    hornActive = (server.arg("val") == "1");
  }
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleConfig() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (server.hasArg("warn")) gasWarningThreshold = server.arg("warn").toInt();
  if (server.hasArg("danger")) gasDangerThreshold = server.arg("danger").toInt();
  if (server.hasArg("obs")) obstacleLimitCm = server.arg("obs").toInt();
  if (server.hasArg("guard")) collisionGuardEnabled = (server.arg("guard") == "1" || server.arg("guard") == "true");
  server.send(200, "application/json", "{\"status\":\"configured\"}");
}

void handleCalibrate() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  // Take 10 rapid samples and zero out baseline
  long sum = 0;
  for (int i = 0; i < 10; i++) {
    sum += analogRead(GAS_ANALOG_PIN);
    delay(10);
  }
  int baseline = (sum / 10) / 4.095;
  gasCalibrationZeroOffset = baseline;
  server.send(200, "application/json", "{\"status\":\"calibrated\",\"offset\":" + String(gasCalibrationZeroOffset) + "}");
}

void handleData() {
  server.sendHeader("Access-Control-Allow-Origin", "*");

  String json = "{";
  json += "\"gas\":" + String(gasRawValue) + ",";
  json += "\"dist\":" + String(distanceCm, 1) + ",";
  json += "\"irL\":" + String(irLeftObstacle ? "true" : "false") + ",";
  json += "\"irR\":" + String(irRightObstacle ? "true" : "false") + ",";
  json += "\"guard\":" + String(collisionGuardEnabled ? "true" : "false") + ",";
  json += "\"mode\":\"" + String(currentMode == MODE_AUTO ? "auto" : "manual") + "\",";
  json += "\"action\":\"" + String(getCarActionString()) + "\",";
  json += "\"speed\":" + String(currentSpeed) + ",";
  json += "\"light\":" + String(headlightState ? "true" : "false") + ",";
  json += "\"alert\":" + String(gasHazardDetected ? "true" : "false");
  json += "}";

  server.send(200, "application/json", json);
}

// =============================================================================
// 9. SETUP & MAIN LOOP
// =============================================================================
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n===========================================");
  Serial.println("  ESP32 GAS ROVER PRO - STARTING UP");
  Serial.println("===========================================");

  // Pin Configurations
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_LEFT_PIN, INPUT_PULLUP);
  pinMode(IR_RIGHT_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(HEADLIGHT_PIN, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);
  pinMode(GAS_ANALOG_PIN, INPUT);

  // Initialize Outputs
  applyMotors(STOP, 0);
  setupPWM();
  setMotorPWM(currentSpeed);
  digitalWrite(HEADLIGHT_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // Startup Sound Tone
  digitalWrite(BUZZER_PIN, HIGH);
  delay(120);
  digitalWrite(BUZZER_PIN, LOW);

  // Start Wi-Fi Soft Access Point
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);

  Serial.println("\n[Wi-Fi SoftAP Online]");
  Serial.print("SSID: ");
  Serial.println(AP_SSID);
  Serial.print("Password: ");
  Serial.println(AP_PASS);
  Serial.print("Rover Cockpit URL: http://");
  Serial.println(WiFi.softAPIP());

  // Connect to Router if configured
  if (strlen(STA_SSID) > 0) {
    WiFi.begin(STA_SSID, STA_PASS);
    Serial.print("Connecting to Local Wi-Fi Router...");
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 15) {
      delay(400);
      Serial.print(".");
      attempts++;
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\n[Connected to Local Wi-Fi!]");
      Serial.print("Local Network IP: http://");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("\n[Local Router unreachable, running in SoftAP mode only]");
    }
  }

  // Register HTTP Routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/light", HTTP_GET, handleLight);
  server.on("/horn", HTTP_GET, handleHorn);
  server.on("/config", HTTP_GET, handleConfig);
  server.on("/calibrate", HTTP_GET, handleCalibrate);
  server.on("/data", HTTP_GET, handleData);

  server.begin();
  Serial.println("[Web Server Started]");
  Serial.println("System Ready! Open http://192.168.4.1 in phone browser.\n");
}

void loop() {
  server.handleClient();
  updateSensors();

  if (currentMode == MODE_AUTO) {
    runAutonomousRoam();
  } else if (collisionGuardEnabled && currentDir == FORWARD && isFrontObstacleBlocked()) {
    applyMotors(STOP, 0);
  }
}
