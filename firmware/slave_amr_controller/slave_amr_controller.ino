// ==============================================================================
// Project: Cyber-AMR (Distributed Vision-Guided Autonomous Mobile Robot)
// Course:  CSE435 - Robotics (Elective 4) | Dr. Elshaimaa Nabil Nada
// Team:    Cyber-AMR Team
// Platform: ESP32 DevKit V1 (240 MHz Dual-Core | Wi-Fi UDP Low-Latency IoT)
// File:    slave_amr_controller.ino
// Architecture: Fully Non-Blocking Subsumption State Machine with Hardware Watchdog
// Standard: Embedded IoT Architect Specification (Zero-Delay, Critical Concurrency)
// ==============================================================================

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>
#include <esp_task_wdt.h>

// --- Wi-Fi Network Credentials ---
// Default Mode: Standalone Access Point (No router, hot-spot, or internet needed)
const bool CREATE_OWN_AP  = true; 
const char* AP_SSID       = "Cyber-AMR-Rover";
const char* AP_PASSWORD   = "12345678";

// Optional Station Mode (Hotspot fallback if desired)
const char* WIFI_SSID     = "Cyber_AMR_Hotspot";
const char* WIFI_PASSWORD = "robotics_password";

// --- UDP Network Telemetry & Port Binding ---
WiFiUDP udp;
const unsigned int UDP_PORT = 8888;
char rxPacketBuffer[128];
char txTelemetryBuffer[96];
IPAddress lastMasterIP;
uint16_t  lastMasterPort = 0;

// --- ESP32 Hardware Pinout Mapping ---
const int PIN_RADAR_SRV = 13;  // SG90 Sonar Pan Servo
const int PIN_CARGO_SRV = 14;  // SG90 Payload Ejector Servo

// L298N Dual H-Bridge Motor Driver
const int PIN_MOT_L1    = 26;  // Left Motor Forward (PWM)
const int PIN_MOT_L2    = 27;  // Left Motor Reverse
const int PIN_MOT_R1    = 32;  // Right Motor Forward
const int PIN_MOT_R2    = 33;  // Right Motor Reverse (PWM)

// HC-SR04 Ultrasonic Rangefinder
const int PIN_US_TRIG   = 25;  // Sonar Trigger Output (3.3V)
const int PIN_US_ECHO   = 35;  // Sonar Echo Input (Protected via 1k/2k voltage divider)

// Optical Shaft Encoders
const int PIN_ENC_L     = 18;  // Left Wheel Encoder Hardware Interrupt
const int PIN_ENC_R     = 19;  // Right Wheel Encoder Hardware Interrupt

// --- System Invariants & Motion Tuning ---
const int SAFE_CLEARANCE_CM            = 15;   // Layer 0 Emergency Halt Limit
const int PWM_DRIVE_SPEED              = 190;  // Cruise Forward Speed (0-255)
const int PWM_PIVOT_SPEED              = 160;  // Steering Pivot Speed (0-255)
const unsigned long DEADMAN_TIMEOUT_MS = 400;  // Failsafe auto-stop if packet lost
const uint32_t TELEMETRY_INTERVAL_MS   = 100;  // Uplink heartbeat broadcast rate (10 Hz)
const uint32_t SONAR_SAMPLE_RATE_MS    = 50;   // Ultrasonic polling frequency (20 Hz)
#define WDT_TIMEOUT_SECONDS            8       // Hardware Task Watchdog window (Law 8)

// --- Behavioral States (Finite State Machine) ---
enum RoverState {
  STATE_STANDBY,
  STATE_NAVIGATING,
  STATE_OBSTACLE_HALT,
  STATE_RADAR_SWEEP_LEFT,
  STATE_RADAR_SWEEP_RIGHT,
  STATE_RADAR_EVALUATE,
  STATE_RADAR_PIVOT,
  STATE_CARGO_EJECT_EXTEND,
  STATE_CARGO_EJECT_RETRACT
};

RoverState currentState = STATE_STANDBY;

// Helper function: Convert state enum to compact ASCII string
const char* stateToString(RoverState s) {
  switch (s) {
    case STATE_STANDBY:              return "STANDBY";
    case STATE_NAVIGATING:            return "NAVIGATING";
    case STATE_OBSTACLE_HALT:         return "OBSTACLE_HALT";
    case STATE_RADAR_SWEEP_LEFT:      return "RADAR_SWEEP_L";
    case STATE_RADAR_SWEEP_RIGHT:     return "RADAR_SWEEP_R";
    case STATE_RADAR_EVALUATE:        return "RADAR_EVAL";
    case STATE_RADAR_PIVOT:           return "RADAR_PIVOT";
    case STATE_CARGO_EJECT_EXTEND:    return "CARGO_EXTEND";
    case STATE_CARGO_EJECT_RETRACT:   return "CARGO_RETRACT";
    default:                          return "UNKNOWN";
  }
}

// --- Timing Variables (Rollover-Safe 32-bit Subtraction) ---
uint32_t lastSonarSampleTime  = 0;
uint32_t lastValidCommandTime = 0;
uint32_t lastTelemetryTime    = 0;
uint32_t obstacleDetectTime   = 0;
uint32_t stateTransitionTime  = 0;

// Dynamic Radar Memory & Filter
long radarDistLeft  = 0;
long radarDistRight = 0;
bool pivotDirectionLeft = true;
float filteredSonarDistCM = 999.0f;
const float SONAR_EMA_ALPHA = 0.70f; // Exponential Moving Average smoothing factor

// --- Encoder Pulse Counters (Interrupt Safe with Critical Sections) ---
volatile uint32_t leftEncoderTicks  = 0;
volatile uint32_t rightEncoderTicks = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR onLeftEncoderPulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  leftEncoderTicks++;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR onRightEncoderPulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  rightEncoderTicks++;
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

// Actuator Objects
Servo radarServo;
Servo cargoServo;

// ==============================================================================
// Motor Actuation Primitive: Direction & PWM Velocity Control
// ==============================================================================
void setMotorVelocities(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Left Motor Drive
  if (leftPWM > 0) {
    analogWrite(PIN_MOT_L1, leftPWM);
    digitalWrite(PIN_MOT_L2, LOW);
  } else if (leftPWM < 0) {
    digitalWrite(PIN_MOT_L1, LOW);
    analogWrite(PIN_MOT_L2, -leftPWM);
  } else {
    digitalWrite(PIN_MOT_L1, LOW);
    digitalWrite(PIN_MOT_L2, LOW);
  }

  // Right Motor Drive
  if (rightPWM > 0) {
    analogWrite(PIN_MOT_R1, rightPWM);
    digitalWrite(PIN_MOT_R2, LOW);
  } else if (rightPWM < 0) {
    digitalWrite(PIN_MOT_R1, LOW);
    analogWrite(PIN_MOT_R2, -rightPWM);
  } else {
    digitalWrite(PIN_MOT_R1, LOW);
    digitalWrite(PIN_MOT_R2, LOW);
  }
}

// ==============================================================================
// Non-Blocking Ultrasonic Sonar Trigger & Echo Measurement with EMA Filter
// ==============================================================================
long readUltrasonicDistanceCM() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);

  // 18ms pulseIn timeout limits detection to ~3.0 meters (eliminates hanging)
  long duration = pulseIn(PIN_US_ECHO, HIGH, 18000);
  if (duration == 0) return 999; // Clear open path
  return (long)(duration * 0.0343 / 2.0);
}

// ==============================================================================
// Setup Routine: Hardware, Network, and Failsafe Watchdog Initialization
// ==============================================================================
void setup() {
  Serial.begin(115200);

  // 1. Hardware Pin Configurations
  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_MOT_L1, OUTPUT);
  pinMode(PIN_MOT_L2, OUTPUT);
  pinMode(PIN_MOT_R1, OUTPUT);
  pinMode(PIN_MOT_R2, OUTPUT);

  // Optical Encoders with Internal Pull-Ups & Dedicated Interrupts
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), onLeftEncoderPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), onRightEncoderPulse, FALLING);

  // Hardware Timers for ESP32 Servos (LEDC Channels)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  radarServo.setPeriodHertz(50);
  cargoServo.setPeriodHertz(50);
  radarServo.attach(PIN_RADAR_SRV, 500, 2400);
  cargoServo.attach(PIN_CARGO_SRV, 500, 2400);

  // Calibrate Home Servo Positions
  radarServo.write(90); // Forward facing
  cargoServo.write(0);  // Rest position

  setMotorVelocities(0, 0);

  // 2. Wi-Fi Stack Initialization
  if (CREATE_OWN_AP) {
    Serial.println("\n[WIFI] Initializing Soft-AP Mode...");
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.print("[WIFI] Access Point Created: ");
    Serial.println(AP_SSID);
    Serial.print("[WIFI] Gateway IP Address: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.printf("\n[WIFI] Connecting to Infrastructure SSID: %s\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t connStart = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - connStart < 8000)) {
      delay(250);
      Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\n[WIFI] Connected Successfully!");
      Serial.print("[WIFI] IP Address: ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("\n[WIFI WARNING] Station fallback to Soft-AP.");
      WiFi.softAP(AP_SSID, AP_PASSWORD);
    }
  }

  // 3. UDP Socket Listener Initialization
  udp.begin(UDP_PORT);
  Serial.printf("[UDP] Listening on Port: %d\n", UDP_PORT);

  // 4. Hardware Task Watchdog Timer (WDT) Setup (Law 8)
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  esp_task_wdt_config_t wdt_config = {
      .timeout_ms = WDT_TIMEOUT_SECONDS * 1000,
      .idle_core_mask = (1 << 0) | (1 << 1),
      .trigger_panic = true
  };
  esp_task_wdt_init(&wdt_config);
  esp_task_wdt_add(NULL);
#else
  esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);
  esp_task_wdt_add(NULL);
#endif

  // Initialize Deadman's Timer
  lastValidCommandTime = millis();
  currentState = STATE_STANDBY;

  Serial.println("[SYSTEM] Cyber-AMR Industrial Firmware Online!");
}

// ==============================================================================
// Asynchronous Finite State Machine: Non-Blocking Subsumption Arbiter
// ==============================================================================
void loop() {
  // Service Hardware Watchdog Timer (Law 8)
  esp_task_wdt_reset();

  uint32_t currentMillis = millis();

  // ----------------------------------------------------------------------------
  // 1. Sensory Subsumption Loop (HC-SR04 executed periodically at 20 Hz)
  // ----------------------------------------------------------------------------
  if ((uint32_t)(currentMillis - lastSonarSampleTime) >= SONAR_SAMPLE_RATE_MS) {
    lastSonarSampleTime = currentMillis;
    long rawDistance = readUltrasonicDistanceCM();

    // Exponential Moving Average (EMA) Noise Smoothing
    if (rawDistance == 999) {
      filteredSonarDistCM = 999.0f;
    } else {
      if (filteredSonarDistCM >= 990.0f) {
        filteredSonarDistCM = (float)rawDistance;
      } else {
        filteredSonarDistCM = (SONAR_EMA_ALPHA * (float)rawDistance) + ((1.0f - SONAR_EMA_ALPHA) * filteredSonarDistCM);
      }
    }

    // Layer 0: Emergency Safety Invariant (< 15 cm)
    if (filteredSonarDistCM < SAFE_CLEARANCE_CM) {
      setMotorVelocities(0, 0); // Hardware Inhibitor: Immediate active brake

      if (currentState != STATE_OBSTACLE_HALT && 
          currentState != STATE_RADAR_SWEEP_LEFT && 
          currentState != STATE_RADAR_SWEEP_RIGHT && 
          currentState != STATE_RADAR_PIVOT &&
          currentState != STATE_CARGO_EJECT_EXTEND && 
          currentState != STATE_CARGO_EJECT_RETRACT) {
        currentState = STATE_OBSTACLE_HALT;
        obstacleDetectTime = currentMillis;
      }
    } else {
      // Clearance restored
      if (currentState == STATE_OBSTACLE_HALT) {
        currentState = STATE_STANDBY;
      }
    }
  }

  // ----------------------------------------------------------------------------
  // 2. Non-Blocking Behavioral FSM Transitions (Zero Delay Invariant)
  // ----------------------------------------------------------------------------
  switch (currentState) {
    case STATE_STANDBY:
      // Awaiting incoming Wi-Fi commands
      break;

    case STATE_NAVIGATING:
      // Active navigation: enforce deadman's failsafe timeout (400ms)
      if ((uint32_t)(currentMillis - lastValidCommandTime) > DEADMAN_TIMEOUT_MS) {
        setMotorVelocities(0, 0); // Stop automatically if connection drops
        currentState = STATE_STANDBY;
      }
      break;

    case STATE_OBSTACLE_HALT:
      // If obstacle remains in front for > 2.0 seconds, invoke Layer 1 Radar Sweep
      if ((uint32_t)(currentMillis - obstacleDetectTime) > 2000) {
        radarServo.write(45); // Turn sonar Left
        stateTransitionTime = currentMillis;
        currentState = STATE_RADAR_SWEEP_LEFT;
      }
      break;

    case STATE_RADAR_SWEEP_LEFT:
      // Allow servo 250ms to reach 45° angle, then sample distance
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 250) {
        radarDistLeft = readUltrasonicDistanceCM();
        radarServo.write(135); // Turn sonar Right
        stateTransitionTime = currentMillis;
        currentState = STATE_RADAR_SWEEP_RIGHT;
      }
      break;

    case STATE_RADAR_SWEEP_RIGHT:
      // Allow servo 250ms to reach 135° angle, then sample distance
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 250) {
        radarDistRight = readUltrasonicDistanceCM();
        radarServo.write(90); // Re-center sensor forward
        stateTransitionTime = currentMillis;
        currentState = STATE_RADAR_EVALUATE;
      }
      break;

    case STATE_RADAR_EVALUATE:
      // Evaluate which corridor has more clearance
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 200) {
        pivotDirectionLeft = (radarDistLeft > radarDistRight);
        if (pivotDirectionLeft) {
          setMotorVelocities(-PWM_PIVOT_SPEED, PWM_PIVOT_SPEED); // Pivot Left
        } else {
          setMotorVelocities(PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED); // Pivot Right
        }
        stateTransitionTime = currentMillis;
        currentState = STATE_RADAR_PIVOT;
      }
      break;

    case STATE_RADAR_PIVOT:
      // Pivot for 400ms to open up a safe escape corridor
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 400) {
        setMotorVelocities(0, 0);
        currentState = STATE_STANDBY;
      }
      break;

    case STATE_CARGO_EJECT_EXTEND:
      // Hold 90° extension for 1200ms to ensure clean parcel drop
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 1200) {
        cargoServo.write(0); // Retract pusher arm
        stateTransitionTime = currentMillis;
        currentState = STATE_CARGO_EJECT_RETRACT;
      }
      break;

    case STATE_CARGO_EJECT_RETRACT:
      // Hold retract for 400ms before returning to standby
      if ((uint32_t)(currentMillis - stateTransitionTime) >= 400) {
        // Send UDP Telemetry Acknowledgment back to Master Station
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
  // 3. Layer 2: UDP Packet Processing (High-Speed Downlink Reception)
  // ----------------------------------------------------------------------------
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    lastMasterIP   = udp.remoteIP();
    lastMasterPort = udp.remotePort();
    int len = udp.read(rxPacketBuffer, sizeof(rxPacketBuffer) - 1);

    if (len > 0) {
      rxPacketBuffer[len] = '\0';
      char command = rxPacketBuffer[0];
      lastValidCommandTime = currentMillis;

      // Only execute Layer 2 navigation if NOT in a lower-layer safety lock
      if (currentState == STATE_STANDBY || currentState == STATE_NAVIGATING) {
        switch (command) {
          case 'F': // Drive Straight Forward
            setMotorVelocities(PWM_DRIVE_SPEED, PWM_DRIVE_SPEED);
            currentState = STATE_NAVIGATING;
            break;

          case 'L': // Pivot Left
            setMotorVelocities(-PWM_PIVOT_SPEED, PWM_PIVOT_SPEED);
            currentState = STATE_NAVIGATING;
            break;

          case 'R': // Pivot Right
            setMotorVelocities(PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED);
            currentState = STATE_NAVIGATING;
            break;

          case 'S': // Controlled Stop
            setMotorVelocities(0, 0);
            currentState = STATE_STANDBY;
            break;

          case 'D': // Layer 3: Payload Ejection Trigger
            setMotorVelocities(0, 0);
            cargoServo.write(90); // Actuate pusher arm
            stateTransitionTime = currentMillis;
            currentState = STATE_CARGO_EJECT_EXTEND;
            break;

          default:
            break;
        }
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
      snprintf(txTelemetryBuffer, sizeof(txTelemetryBuffer), "TEL:%s,%d,%u,%u,%u\n",
               stateToString(currentState),
               (int)filteredSonarDistCM,
               getLeftEncoderTicks(),
               getRightEncoderTicks(),
               (uint32_t)ESP.getFreeHeap());

      udp.beginPacket(lastMasterIP, lastMasterPort);
      udp.write((const uint8_t*)txTelemetryBuffer, strlen(txTelemetryBuffer));
      udp.endPacket();
    }
  }
}
