// ==============================================================================
// Project: Vision-Guided-Intralogistics-AMR (Distributed Autonomous Mobile Robot)
// Course:  CSE435 - Robotics (Elective 4) | Dr. Elshaimaa Nabil Nada
// Team:    Vision-Guided-Intralogistics-AMR Team
// Platform: ESP32 DevKit V1 (240 MHz Dual-Core | Wi-Fi UDP Low-Latency IoT)
// File:    slave_amr_controller.ino
// Architecture: Fully Non-Blocking Subsumption State Machine with Hardware Watchdog
// Standard: Embedded IoT Architect Specification (Zero-Delay, Critical Concurrency)
// ==============================================================================

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>
#include <esp_task_wdt.h>
#if defined(__has_include)
  #if __has_include(<esp_idf_version.h>)
    #include <esp_idf_version.h>
  #endif
#endif

// --- Wi-Fi Network Credentials ---
// Default Mode: Standalone Access Point (No router, hotspot, or internet needed)
const bool CREATE_OWN_AP  = true;
const char* AP_SSID       = "Vision-AMR-Rover";
const char* AP_PASSWORD   = "12345678";

// Optional Station Mode (Connects to existing Wi-Fi LAN if CREATE_OWN_AP == false)
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// --- UDP Network Telemetry & Port Binding ---
WiFiUDP udp;
const unsigned int UDP_PORT = 8888;
char rxPacketBuffer[128];
char txTelemetryBuffer[96];
IPAddress lastMasterIP;
uint16_t  lastMasterPort = 0;

// --- ESP32 Hardware Pinout Mapping ---
// Servos are pinned to LEDC Timers 2 & 3 (50 Hz) so analogWrite() on motors
// safely owns LEDC Timers 0 & 1 (1 kHz) without frequency/channel collisions.
const int PIN_RADAR_SRV = 13;  // SG90 Sonar Pan Servo (LEDC Timer 2)
const int PIN_CARGO_SRV = 14;  // SG90 Payload Ejector Servo (LEDC Timer 3)

// L298N Dual H-Bridge Motor Driver (All 4 inputs PWM-capable via LEDC Timers 0/1)
const int PIN_MOT_L1    = 26;  // Left Motor Forward (PWM)
const int PIN_MOT_L2    = 27;  // Left Motor Reverse (PWM)
const int PIN_MOT_R1    = 32;  // Right Motor Forward (PWM)
const int PIN_MOT_R2    = 33;  // Right Motor Reverse (PWM)

// HC-SR04 Ultrasonic Rangefinder
const int PIN_US_TRIG   = 25;  // Sonar Trigger Output (3.3V)
const int PIN_US_ECHO   = 35;  // Sonar Echo Input (Direct 3.3V on wide-voltage HC-SR04; use 1k/2k divider on 5V-only modules)

// Optical Shaft Encoders (Active-Low Slotted Optical Interrupters)
const int PIN_ENC_L     = 18;  // Left Wheel Encoder Hardware Interrupt (FALLING)
const int PIN_ENC_R     = 19;  // Right Wheel Encoder Hardware Interrupt (FALLING)

// --- System Invariants & Motion Tuning (Compact 1m-2m Arena Profile) ---
const int SAFE_CLEARANCE_CM            = 18;   // Layer 0 Emergency Halt Trigger (< 18 cm)
const int SAFE_RELEASE_CM              = 28;   // Layer 0 Hysteresis Release (>= 28 cm)
const uint8_t SONAR_CLEAR_CONSECUTIVE  = 3;    // Consecutive clear pings required to reset EMA
const int PWM_DRIVE_SPEED              = 85;   // Gentle Compact-Arena Cruise Speed (0-255)
const int PWM_PIVOT_SPEED              = 92;   // Gentle Compact-Arena Pivot Speed (0-255)
const uint32_t DEADMAN_TIMEOUT_MS      = 400;  // Failsafe auto-stop if command stream drops
const uint32_t TELEMETRY_INTERVAL_MS   = 100;  // Uplink heartbeat broadcast rate (10 Hz)
const uint32_t SONAR_SAMPLE_RATE_MS    = 50;   // Ultrasonic polling frequency (20 Hz)
const uint32_t OBSTACLE_HOLD_MS        = 1000; // Persistent obstacle window before Layer 1 escape
const int RADAR_ANGLE_LEFT             = 155;  // Wide True Left on upright SG90 (CCW from top)
const int RADAR_ANGLE_RIGHT            = 25;   // Wide True Right on upright SG90 (CW from top)
const uint32_t SERVO_SETTLE_LEFT_MS    = 420;  // Full settle time for 90 -> 155 deg
const uint32_t SERVO_SETTLE_RIGHT_MS   = 560;  // Full settle time for 155 -> 25 deg full swing
const uint32_t RADAR_CENTER_SETTLE_MS  = 380;  // Full settle time for 25 -> 90 deg re-center
const uint32_t RADAR_REVERSE_MS        = 220;  // Compact gentle backup (~4-5 cm) off obstacle
const uint32_t RADAR_PIVOT_STEP_MS     = 220;  // Small controlled turn step (~30 deg) checked by sonar
const uint8_t  RADAR_PIVOT_MAX_STEPS   = 3;    // Max small turn steps before driving forward
const uint32_t RADAR_CLEAR_FWD_MS      = 450;  // Compact ~10-12 cm forward step past obstacle -> back to WMS!
const uint32_t ESCAPE_COMMIT_MS        = 6000; // Keep same escape side within 6s to prevent flip-flop
const uint32_t CARGO_EXTEND_MS         = 1200; // Pusher arm full extension hold
const uint32_t CARGO_RETRACT_MS        = 400;  // Pusher arm retraction settle
const uint32_t SERVO_RELEASE_MS        = 550;  // Idle PWM release window (eliminates SG90 buzzing)
const uint32_t WIFI_RECONNECT_MS       = 3000; // Non-blocking Wi-Fi auto-reconnect interval
const int CARGO_REST_DEG               = 10;   // Safe rest angle off SG90 plastic end-stop
const int CARGO_EJECT_DEG              = 100;  // Full 90-degree cargo push throw
const int MAX_UDP_PACKETS_PER_LOOP     = 8;    // Bounded packet drain to avoid stale queue lag
#define WDT_TIMEOUT_SECONDS            8       // Hardware Task Watchdog window (Law 8)

// --- Behavioral States (Finite State Machine) ---
enum RoverState {
  STATE_STANDBY,
  STATE_NAVIGATING,
  STATE_OBSTACLE_HALT,
  STATE_RADAR_SWEEP_LEFT,
  STATE_RADAR_SWEEP_RIGHT,
  STATE_RADAR_EVALUATE,
  STATE_RADAR_REVERSE,
  STATE_RADAR_PIVOT,
  STATE_RADAR_CLEAR_FWD,
  STATE_CARGO_EJECT_EXTEND,
  STATE_CARGO_EJECT_RETRACT
};

RoverState currentState = STATE_STANDBY;
char activeDriveCommand = 'S';
// Only arm autonomous Layer 1 radar escape when actively navigating (never on bench/E-Stop/docked)
bool obstacleAvoidanceArmed = false;

// Helper: Convert state enum to compact ASCII string
const char* stateToString(RoverState s) {
  switch (s) {
    case STATE_STANDBY:             return "STANDBY";
    case STATE_NAVIGATING:          return "NAVIGATING";
    case STATE_OBSTACLE_HALT:       return "OBSTACLE_HALT";
    case STATE_RADAR_SWEEP_LEFT:    return "RADAR_SWEEP_L";
    case STATE_RADAR_SWEEP_RIGHT:   return "RADAR_SWEEP_R";
    case STATE_RADAR_EVALUATE:      return "RADAR_EVAL";
    case STATE_RADAR_REVERSE:       return "RADAR_REVERSE";
    case STATE_RADAR_PIVOT:         return "RADAR_PIVOT";
    case STATE_RADAR_CLEAR_FWD:     return "RADAR_CLEAR_FWD";
    case STATE_CARGO_EJECT_EXTEND:  return "CARGO_EXTEND";
    case STATE_CARGO_EJECT_RETRACT: return "CARGO_RETRACT";
    default:                        return "UNKNOWN";
  }
}

bool isRadarManeuverState(RoverState s) {
  return s == STATE_RADAR_SWEEP_LEFT ||
         s == STATE_RADAR_SWEEP_RIGHT ||
         s == STATE_RADAR_EVALUATE ||
         s == STATE_RADAR_REVERSE ||
         s == STATE_RADAR_PIVOT ||
         s == STATE_RADAR_CLEAR_FWD;
}

bool isCargoState(RoverState s) {
  return s == STATE_CARGO_EJECT_EXTEND || s == STATE_CARGO_EJECT_RETRACT;
}

bool isValidCommandByte(char c) {
  return c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'S' || c == 'D' || c == 'P';
}

// --- Timing Variables (Rollover-Safe 32-bit Subtraction) ---
uint32_t lastSonarSampleTime  = 0;
uint32_t lastValidCommandTime = 0;
uint32_t lastTelemetryTime    = 0;
uint32_t obstacleDetectTime   = 0;
uint32_t stateTransitionTime  = 0;

// Dynamic Radar Memory & EMA Filter
long radarDistLeft  = 999;
long radarDistRight = 999;
bool pivotDirectionLeft = true;
bool     hasEscapeMemory = false;
bool     lastEscapeLeft  = true;
uint32_t lastEscapeTime  = 0;
uint8_t  pivotStepsDone  = 0;
float filteredSonarDistCM = 999.0f;
uint8_t consecutiveClearPings = 0;
const float SONAR_EMA_ALPHA = 0.70f; // Exponential Moving Average smoothing factor

// --- Encoder Pulse Counters (Interrupt Safe with Critical Sections) ---
volatile uint32_t leftEncoderTicks  = 0;
volatile uint32_t rightEncoderTicks = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR onLeftEncoderPulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  leftEncoderTicks = leftEncoderTicks + 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR onRightEncoderPulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  rightEncoderTicks = rightEncoderTicks + 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

uint32_t getLeftEncoderTicks() {
  portENTER_CRITICAL(&encoderMux);
  uint32_t t = leftEncoderTicks;
  portEXIT_CRITICAL(&encoderMux);
  return t;
}

uint32_t getRightEncoderTicks() {
  portENTER_CRITICAL(&encoderMux);
  uint32_t t = rightEncoderTicks;
  portEXIT_CRITICAL(&encoderMux);
  return t;
}

// Actuator Objects & Non-Blocking Idle Release Timers (prevents SG90 buzzing/heat)
Servo radarServo;
Servo cargoServo;
bool     radarServoActive   = false;
uint32_t radarServoMoveTime = 0;
bool     cargoServoActive   = false;
uint32_t cargoServoMoveTime = 0;

// Self-Healing Wi-Fi Link State (Station Mode Auto-Reconnect)
bool     usingStationMode         = false;
bool     wifiLinkWasDown          = false;
uint32_t lastWifiReconnectAttempt = 0;

void commandRadarServo(int degrees) {
  radarServo.write(degrees);
  radarServoActive   = true;
  radarServoMoveTime = millis();
}

void commandCargoServo(int degrees) {
  cargoServo.write(degrees);
  cargoServoActive   = true;
  cargoServoMoveTime = millis();
}

// ==============================================================================
// Motor Actuation Primitive: Pure PWM Direction & Velocity Control
// Uses analogWrite(pin, 0) exclusively to prevent LEDC/digitalWrite conflicts
// ==============================================================================
void setMotorVelocities(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Left Motor Drive
  if (leftPWM > 0) {
    analogWrite(PIN_MOT_L2, 0);
    analogWrite(PIN_MOT_L1, leftPWM);
  } else if (leftPWM < 0) {
    analogWrite(PIN_MOT_L1, 0);
    analogWrite(PIN_MOT_L2, -leftPWM);
  } else {
    analogWrite(PIN_MOT_L1, 0);
    analogWrite(PIN_MOT_L2, 0);
  }

  // Right Motor Drive
  if (rightPWM > 0) {
    analogWrite(PIN_MOT_R2, 0);
    analogWrite(PIN_MOT_R1, rightPWM);
  } else if (rightPWM < 0) {
    analogWrite(PIN_MOT_R1, 0);
    analogWrite(PIN_MOT_R2, -rightPWM);
  } else {
    analogWrite(PIN_MOT_R1, 0);
    analogWrite(PIN_MOT_R2, 0);
  }
}

void emergencyStopAll(bool abortCargo) {
  setMotorVelocities(0, 0);
  activeDriveCommand = 'S';
  obstacleAvoidanceArmed = false;
  commandRadarServo(90);
  if (abortCargo && isCargoState(currentState)) {
    commandCargoServo(CARGO_REST_DEG);
  }
  currentState = STATE_STANDBY;
}

// ==============================================================================
// Bounded Ultrasonic Sonar Trigger & Echo Measurement
// ==============================================================================
long readUltrasonicDistanceCM() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);

  // 18ms pulseIn timeout limits detection to ~3.0 meters (prevents watchdog hang)
  unsigned long duration = pulseIn(PIN_US_ECHO, HIGH, 18000UL);
  if (duration == 0) {
    return 999; // Open path / out of acoustic range
  }
  long cm = (long)(duration * 0.0343f / 2.0f);
  if (cm < 2) {
    return 2; // Clamp inside physical HC-SR04 minimum floor
  }
  if (cm > 400) {
    return 999;
  }
  return cm;
}

// Median-of-3 sonar probe for radar sweeps (rejects single-ping acoustic bounces)
long readUltrasonicMedian3() {
  long a = readUltrasonicDistanceCM();
  delay(15);
  long b = readUltrasonicDistanceCM();
  delay(15);
  long c = readUltrasonicDistanceCM();
  if (a > b) { long t = a; a = b; b = t; }
  if (b > c) { long t = b; b = c; c = t; }
  if (a > b) { long t = a; a = b; b = t; }
  return b;
}

// ==============================================================================
// Setup Routine: Hardware, Network, and Failsafe Watchdog Initialization
// ==============================================================================
void setup() {
  Serial.begin(115200);

  // 1. Hardware Pin Configurations
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_MOT_L1, OUTPUT);
  pinMode(PIN_MOT_L2, OUTPUT);
  pinMode(PIN_MOT_R1, OUTPUT);
  pinMode(PIN_MOT_R2, OUTPUT);

  // Initialize motor PWM pins FIRST so Arduino-ESP32 analogWrite() claims Timers 0/1 (1 kHz)
  setMotorVelocities(0, 0);

  // Optical Encoders with Internal Pull-Ups & Dedicated Interrupts
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), onLeftEncoderPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), onRightEncoderPulse, FALLING);

  // Allocate LEDC Timers 2 and 3 exclusively for 50 Hz Servos (isolated from motor PWM timers)
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  radarServo.setPeriodHertz(50);
  cargoServo.setPeriodHertz(50);
  radarServo.attach(PIN_RADAR_SRV, 600, 2400);
  cargoServo.attach(PIN_CARGO_SRV, 600, 2400);

  // Calibrate Home Servo Positions, settle briefly, then release PWM BEFORE Wi-Fi TX
  // (eliminates startup brownout, 78M05 thermal shutdown, and continuous SG90 buzzing)
  commandRadarServo(90);             // Forward facing
  commandCargoServo(CARGO_REST_DEG); // Safe rest position off hard-stop
  delay(450);
  radarServo.release();
  cargoServo.release();
  radarServoActive = false;
  cargoServoActive = false;

  // 2. Wi-Fi Stack Initialization (Modem sleep disabled + auto-reconnect enabled)
  WiFi.persistent(false);
  if (CREATE_OWN_AP) {
    usingStationMode = false;
    Serial.println("\n[WIFI] Initializing Soft-AP Mode...");
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.print("[WIFI] Access Point Created: ");
    Serial.println(AP_SSID);
    Serial.print("[WIFI] Gateway IP Address: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.printf("\n[WIFI] Connecting to Infrastructure SSID: %s\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t connStart = millis();
    while (WiFi.status() != WL_CONNECTED && (uint32_t)(millis() - connStart) < 10000UL) {
      delay(250);
      Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
      usingStationMode = true;
      wifiLinkWasDown  = false;
      WiFi.setSleep(false);
      Serial.println("\n[WIFI] Connected Successfully!");
      Serial.print("[WIFI] IP Address: ");
      Serial.println(WiFi.localIP());
    } else {
      usingStationMode = false;
      Serial.println("\n[WIFI WARNING] Station fallback to Soft-AP.");
      WiFi.mode(WIFI_AP);
      WiFi.setSleep(false);
      WiFi.softAP(AP_SSID, AP_PASSWORD);
    }
  }

  // 3. UDP Socket Listener Initialization
  udp.begin(UDP_PORT);
  Serial.printf("[UDP] Listening on Port: %u\n", UDP_PORT);

  // 4. Hardware Task Watchdog Timer (WDT) Setup (Compatible with ESP-IDF 4.x & 5.x)
  // Monitor Core 0 IDLE (Wi-Fi/LWIP stack) + loopTask explicitly via esp_task_wdt_add(NULL).
  // Core 1 IDLE1 is not forced to panic so continuous high-rate control loops never trip WDT.
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  esp_task_wdt_config_t wdt_config = {
      .timeout_ms = WDT_TIMEOUT_SECONDS * 1000U,
      .idle_core_mask = (1U << 0),
      .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&wdt_config) != ESP_OK) {
    esp_task_wdt_init(&wdt_config);
  }
  if (esp_task_wdt_status(NULL) != ESP_OK) {
    esp_task_wdt_add(NULL);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);
  esp_task_wdt_add(NULL);
#endif

  // Initialize Deadman's Timer & Safe Idle State
  lastValidCommandTime   = millis();
  lastSonarSampleTime    = lastValidCommandTime;
  lastTelemetryTime      = lastValidCommandTime;
  currentState           = STATE_STANDBY;
  obstacleAvoidanceArmed = false;

  Serial.println("[SYSTEM] Vision-Guided-Intralogistics-AMR Firmware Online!");
}

// ==============================================================================
// Asynchronous Finite State Machine: Non-Blocking Subsumption Arbiter
// ==============================================================================
void loop() {
  // Service Hardware Watchdog Timer (Law 8)
  esp_task_wdt_reset();

  uint32_t currentMillis = millis();

  // Auto-release idle SG90 PWM after settle (eliminates continuous buzz, heat & 5V rail sag)
  if (radarServoActive && (uint32_t)(currentMillis - radarServoMoveTime) >= SERVO_RELEASE_MS) {
    radarServo.release();
    radarServoActive = false;
  }
  if (cargoServoActive && (uint32_t)(currentMillis - cargoServoMoveTime) >= SERVO_RELEASE_MS) {
    cargoServo.release();
    cargoServoActive = false;
  }

  // Self-healing Station-mode Wi-Fi watchdog (auto-reconnects & rebinds UDP if router drops)
  if (usingStationMode) {
    if (WiFi.status() != WL_CONNECTED) {
      if (!wifiLinkWasDown) {
        wifiLinkWasDown = true;
        if (currentState == STATE_NAVIGATING) {
          emergencyStopAll(false);
        }
        Serial.println("[WIFI] Link lost — auto-reconnecting...");
      }
      if ((uint32_t)(currentMillis - lastWifiReconnectAttempt) >= WIFI_RECONNECT_MS) {
        lastWifiReconnectAttempt = currentMillis;
        WiFi.reconnect();
      }
    } else if (wifiLinkWasDown) {
      wifiLinkWasDown = false;
      WiFi.setSleep(false);
      udp.stop();
      udp.begin(UDP_PORT);
      Serial.print("[WIFI] Reconnected! IP: ");
      Serial.println(WiFi.localIP());
    }
  }

  // ----------------------------------------------------------------------------
  // 1. Sensory Subsumption Loop (HC-SR04 executed periodically at 20 Hz)
  // Paused during active pan-servo sweep/evaluate so side probes never corrupt EMA
  // ----------------------------------------------------------------------------
  const bool sonarOwnedByRadarSweep =
      (currentState == STATE_RADAR_SWEEP_LEFT) ||
      (currentState == STATE_RADAR_SWEEP_RIGHT) ||
      (currentState == STATE_RADAR_EVALUATE);

  if (!sonarOwnedByRadarSweep &&
      (uint32_t)(currentMillis - lastSonarSampleTime) >= SONAR_SAMPLE_RATE_MS) {
    lastSonarSampleTime = currentMillis;
    long rawDistance = readUltrasonicDistanceCM();

    // Exponential Moving Average (EMA) with consecutive-clear noise rejection
    if (rawDistance >= 999) {
      if (consecutiveClearPings < 255) {
        consecutiveClearPings++;
      }
      if (consecutiveClearPings >= SONAR_CLEAR_CONSECUTIVE) {
        filteredSonarDistCM = 999.0f;
      }
    } else {
      consecutiveClearPings = 0;
      if (filteredSonarDistCM >= 990.0f) {
        filteredSonarDistCM = (float)rawDistance;
      } else {
        filteredSonarDistCM =
            (SONAR_EMA_ALPHA * (float)rawDistance) +
            ((1.0f - SONAR_EMA_ALPHA) * filteredSonarDistCM);
      }
    }

    // Layer 0: Emergency Safety Invariant (< 18 cm)
    // Only transitions into OBSTACLE_HALT (and Layer 1 radar escape) when actively
    // navigating toward an obstacle (not while idle on bench, docked, or E-stopped).
    const bool activelyDrivingForwardOrTurn =
        (currentState == STATE_NAVIGATING && activeDriveCommand != 'B') ||
        (currentState == STATE_RADAR_CLEAR_FWD);

    if (filteredSonarDistCM < (float)SAFE_CLEARANCE_CM) {
      if (activelyDrivingForwardOrTurn) {
        setMotorVelocities(0, 0); // Hardware Inhibitor: Immediate active brake
        activeDriveCommand     = 'S';
        obstacleAvoidanceArmed = true;
        currentState           = STATE_OBSTACLE_HALT;
        obstacleDetectTime     = currentMillis;
      }
    } else if (filteredSonarDistCM >= (float)SAFE_RELEASE_CM) {
      // Hysteresis clearance restored (>= 28 cm)
      if (currentState == STATE_OBSTACLE_HALT) {
        obstacleAvoidanceArmed = false;
        currentState           = STATE_STANDBY;
      }
    }
  }

  // ----------------------------------------------------------------------------
  // 2. Non-Blocking Behavioral FSM Transitions (Zero Delay Invariant)
  // ----------------------------------------------------------------------------
  switch (currentState) {
    case STATE_STANDBY:
      // Safe idle: motors stay off regardless of nearby walls/objects
      break;

    case STATE_NAVIGATING:
      // Active navigation: enforce deadman's failsafe timeout (400 ms)
      if ((uint32_t)(currentMillis - lastValidCommandTime) > DEADMAN_TIMEOUT_MS) {
        setMotorVelocities(0, 0);
        activeDriveCommand     = 'S';
        obstacleAvoidanceArmed = false;
        currentState           = STATE_STANDBY;
      }
      break;

    case STATE_OBSTACLE_HALT:
      // Invoke Layer 1 Escape only when armed: ALWAYS back up first to clear obstacle safely
      if (obstacleAvoidanceArmed &&
          (uint32_t)(currentMillis - obstacleDetectTime) >= OBSTACLE_HOLD_MS) {
        setMotorVelocities(-PWM_DRIVE_SPEED, -PWM_DRIVE_SPEED); // Step 1: Controlled reverse clearance
        stateTransitionTime = currentMillis;
        currentState        = STATE_RADAR_REVERSE;
      }
      break;

    case STATE_RADAR_REVERSE:
      // Step 2: After backing clear of obstacle, stop & sweep true Left corridor (155 deg)
      if ((uint32_t)(currentMillis - stateTransitionTime) >= RADAR_REVERSE_MS) {
        setMotorVelocities(0, 0);
        commandRadarServo(RADAR_ANGLE_LEFT);
        stateTransitionTime = currentMillis;
        currentState        = STATE_RADAR_SWEEP_LEFT;
      }
      break;

    case STATE_RADAR_SWEEP_LEFT:
      // Step 3: Wait full settle at 155 deg, take median-of-3 Left sample, then sweep true Right (25 deg)
      if ((uint32_t)(currentMillis - stateTransitionTime) >= SERVO_SETTLE_LEFT_MS) {
        radarDistLeft = readUltrasonicMedian3();
        commandRadarServo(RADAR_ANGLE_RIGHT);
        stateTransitionTime = currentMillis;
        currentState        = STATE_RADAR_SWEEP_RIGHT;
      }
      break;

    case STATE_RADAR_SWEEP_RIGHT:
      // Step 4: Wait full settle at 25 deg, take median-of-3 Right sample, then re-center forward (90 deg)
      if ((uint32_t)(currentMillis - stateTransitionTime) >= SERVO_SETTLE_RIGHT_MS) {
        radarDistRight = readUltrasonicMedian3();
        commandRadarServo(90);
        stateTransitionTime = currentMillis;
        currentState        = STATE_RADAR_EVALUATE;
      }
      break;

    case STATE_RADAR_EVALUATE:
      // Step 5: Symmetric widest-corridor selection with commitment hysteresis (prevents flip-flop)
      if ((uint32_t)(currentMillis - stateTransitionTime) >= RADAR_CENTER_SETTLE_MS) {
        bool recentCommit = hasEscapeMemory &&
                            ((uint32_t)(currentMillis - lastEscapeTime) <= ESCAPE_COMMIT_MS);
        bool committedSideClear = lastEscapeLeft
                                  ? (radarDistLeft >= SAFE_RELEASE_CM)
                                  : (radarDistRight >= SAFE_RELEASE_CM);

        if (recentCommit && committedSideClear) {
          pivotDirectionLeft = lastEscapeLeft; // Stay committed to active escape side
        } else if (radarDistLeft != radarDistRight) {
          pivotDirectionLeft = (radarDistLeft > radarDistRight); // Choose widest open corridor
        } else {
          // Exact tie (e.g., both open at 999 cm): keep previous side or alternate cleanly
          pivotDirectionLeft = hasEscapeMemory ? !lastEscapeLeft : true;
        }

        hasEscapeMemory = true;
        lastEscapeLeft  = pivotDirectionLeft;
        lastEscapeTime  = currentMillis;
        pivotStepsDone  = 0;

        if (pivotDirectionLeft) {
          setMotorVelocities(-PWM_PIVOT_SPEED, PWM_PIVOT_SPEED); // Small step pivot Left
        } else {
          setMotorVelocities(PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED); // Small step pivot Right
        }
        stateTransitionTime = currentMillis;
        currentState        = STATE_RADAR_PIVOT;
      }
      break;

    case STATE_RADAR_PIVOT:
      // Step 6 (Closed-Loop Sonar Turn): Stop after small ~35 deg step & check if path ahead is clear!
      if ((uint32_t)(currentMillis - stateTransitionTime) >= RADAR_PIVOT_STEP_MS) {
        setMotorVelocities(0, 0);
        pivotStepsDone++;
        delay(80); // Brief chassis settle before clean forward sonar check
        long aheadCM = readUltrasonicMedian3();

        if (aheadCM >= SAFE_RELEASE_CM || pivotStepsDone >= RADAR_PIVOT_MAX_STEPS) {
          // Path ahead is clear -> stop turning immediately and drive cleanly past obstacle!
          filteredSonarDistCM = (float)aheadCM;
          setMotorVelocities(PWM_DRIVE_SPEED, PWM_DRIVE_SPEED);
          stateTransitionTime = millis();
          currentState        = STATE_RADAR_CLEAR_FWD;
        } else {
          // Still seeing edge of obstacle -> one more small step in same direction
          if (pivotDirectionLeft) {
            setMotorVelocities(-PWM_PIVOT_SPEED, PWM_PIVOT_SPEED);
          } else {
            setMotorVelocities(PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED);
          }
          stateTransitionTime = millis();
        }
      }
      break;

    case STATE_RADAR_CLEAR_FWD:
      // Step 7: Complete obstacle bypass arc cleanly and return to standby/WMS control
      if ((uint32_t)(currentMillis - stateTransitionTime) >= RADAR_CLEAR_FWD_MS) {
        setMotorVelocities(0, 0);
        activeDriveCommand     = 'S';
        obstacleAvoidanceArmed = false;
        lastSonarSampleTime    = currentMillis - SONAR_SAMPLE_RATE_MS;
        currentState           = STATE_STANDBY;
      }
      break;

    case STATE_CARGO_EJECT_EXTEND:
      // Hold 90 deg extension for 1200ms to ensure clean parcel drop
      if ((uint32_t)(currentMillis - stateTransitionTime) >= CARGO_EXTEND_MS) {
        commandCargoServo(CARGO_REST_DEG); // Retract pusher arm safely off hard-stop
        stateTransitionTime = currentMillis;
        currentState        = STATE_CARGO_EJECT_RETRACT;
      }
      break;

    case STATE_CARGO_EJECT_RETRACT:
      // Hold retract for 400ms before sending confirmation ACK
      if ((uint32_t)(currentMillis - stateTransitionTime) >= CARGO_RETRACT_MS) {
        if (lastMasterPort != 0) {
          udp.beginPacket(lastMasterIP, lastMasterPort);
          udp.print("ACK_PAYLOAD_DELIVERED\n");
          udp.endPacket();
        }
        currentState = STATE_STANDBY;
      }
      break;
  }

  // ----------------------------------------------------------------------------
  // 3. Layer 2: UDP Packet Processing (Bounded Queue Drain for Zero-Lag Control)
  // ----------------------------------------------------------------------------
  char latestCommand = '\0';
  for (int drained = 0; drained < MAX_UDP_PACKETS_PER_LOOP; drained++) {
    int packetSize = udp.parsePacket();
    if (packetSize <= 0) {
      break;
    }

    lastMasterIP   = udp.remoteIP();
    lastMasterPort = udp.remotePort();
    int len = udp.read(rxPacketBuffer, sizeof(rxPacketBuffer) - 1);
    if (len <= 0) {
      continue;
    }
    rxPacketBuffer[len] = '\0';

    // Extract first whitelisted command byte; never let 'P' or junk mask a real command
    for (int i = 0; i < len; i++) {
      char c = rxPacketBuffer[i];
      if (c == ' ' || c == '\r' || c == '\n' || c == '\t') {
        continue;
      }
      if (isValidCommandByte(c)) {
        if (c != 'P' || latestCommand == '\0') {
          latestCommand = c;
        }
      }
      break;
    }
  }

  if (latestCommand != '\0') {
    if (latestCommand == 'P') {
      // Keepalive telemetry registration ping only (no motor side effects)
    } else if (latestCommand == 'S') {
      // Emergency Stop ALWAYS overrides Layer 1 radar & Layer 2 navigation
      // Disarms obstacle avoidance so rover stays halted even next to an obstacle
      if (isCargoState(currentState)) {
        setMotorVelocities(0, 0);
        activeDriveCommand     = 'S';
        obstacleAvoidanceArmed = false;
      } else {
        emergencyStopAll(false);
      }
    } else if (latestCommand == 'B' &&
               (currentState == STATE_STANDBY ||
                currentState == STATE_NAVIGATING ||
                currentState == STATE_OBSTACLE_HALT)) {
      // Reverse retreat is permitted even when front obstacle is blocking forward travel
      setMotorVelocities(-PWM_DRIVE_SPEED, -PWM_DRIVE_SPEED);
      activeDriveCommand     = 'B';
      obstacleAvoidanceArmed = false;
      lastValidCommandTime   = currentMillis;
      currentState           = STATE_NAVIGATING;
    } else if (currentState == STATE_STANDBY || currentState == STATE_NAVIGATING) {
      // Layer 0 synchronous guard: prevent any 0-50 ms bypass window on F/L/R into a close obstacle
      const bool frontBlocked = (filteredSonarDistCM < (float)SAFE_CLEARANCE_CM);
      switch (latestCommand) {
        case 'F': // Drive Straight Forward
          if (frontBlocked) {
            setMotorVelocities(0, 0);
            activeDriveCommand     = 'S';
            obstacleAvoidanceArmed = true;
            obstacleDetectTime     = currentMillis;
            currentState           = STATE_OBSTACLE_HALT;
          } else {
            setMotorVelocities(PWM_DRIVE_SPEED, PWM_DRIVE_SPEED);
            activeDriveCommand     = 'F';
            obstacleAvoidanceArmed = true;
            lastValidCommandTime   = currentMillis;
            currentState           = STATE_NAVIGATING;
          }
          break;

        case 'L': // Pivot Left
          if (frontBlocked) {
            setMotorVelocities(0, 0);
            activeDriveCommand     = 'S';
            obstacleAvoidanceArmed = true;
            obstacleDetectTime     = currentMillis;
            currentState           = STATE_OBSTACLE_HALT;
          } else {
            setMotorVelocities(-PWM_PIVOT_SPEED, PWM_PIVOT_SPEED);
            activeDriveCommand     = 'L';
            obstacleAvoidanceArmed = true;
            lastValidCommandTime   = currentMillis;
            currentState           = STATE_NAVIGATING;
          }
          break;

        case 'R': // Pivot Right
          if (frontBlocked) {
            setMotorVelocities(0, 0);
            activeDriveCommand     = 'S';
            obstacleAvoidanceArmed = true;
            obstacleDetectTime     = currentMillis;
            currentState           = STATE_OBSTACLE_HALT;
          } else {
            setMotorVelocities(PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED);
            activeDriveCommand     = 'R';
            obstacleAvoidanceArmed = true;
            lastValidCommandTime   = currentMillis;
            currentState           = STATE_NAVIGATING;
          }
          break;

        case 'D': // Layer 3: Payload Ejection Trigger
          setMotorVelocities(0, 0);
          activeDriveCommand     = 'S';
          obstacleAvoidanceArmed = false;
          commandCargoServo(CARGO_EJECT_DEG); // Actuate pusher arm (+90 deg throw)
          stateTransitionTime    = currentMillis;
          currentState           = STATE_CARGO_EJECT_EXTEND;
          break;

        default:
          break;
      }
    }
  }

  // ----------------------------------------------------------------------------
  // 4. Periodic Uplink Telemetry Heartbeat (10 Hz) (Law 3: Zero Heap Allocation)
  // ----------------------------------------------------------------------------
  if ((uint32_t)(currentMillis - lastTelemetryTime) >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = currentMillis;

    if (lastMasterPort != 0) {
      // Telemetry Packet Format: TEL:<STATE>,<DIST_CM>,<ENC_L>,<ENC_R>,<HEAP_BYTES>\n
      snprintf(txTelemetryBuffer, sizeof(txTelemetryBuffer), "TEL:%s,%d,%lu,%lu,%lu\n",
               stateToString(currentState),
               (int)filteredSonarDistCM,
               (unsigned long)getLeftEncoderTicks(),
               (unsigned long)getRightEncoderTicks(),
               (unsigned long)ESP.getFreeHeap());

      udp.beginPacket(lastMasterIP, lastMasterPort);
      udp.write((const uint8_t*)txTelemetryBuffer, strlen(txTelemetryBuffer));
      udp.endPacket();
    }
  }

  // Yield 1 RTOS tick (1 ms) so FreeRTOS IDLE1 and background Wi-Fi/TCP timers stay serviced
  vTaskDelay(1);
}
