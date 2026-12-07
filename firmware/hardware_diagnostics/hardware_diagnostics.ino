// ==============================================================================
// Project: Vision-Guided-Intralogistics-AMR — Full Hardware Diagnostic Suite
// File:    firmware/hardware_diagnostics/hardware_diagnostics.ino
// Purpose: Safe, interactive bench test for EVERY hardware component on the rover:
//          Wi-Fi AP, HC-SR04 Sonar, SG90 Radar Pan, SG90 Cargo Ejector,
//          L298N Left & Right Motors (individual + paired), and Peak-Load Brownout.
//
// SAFETY BEFORE RUNNING:
//   1. Lift the rover onto a box/book so BOTH yellow wheels spin freely in the air!
//   2. While Micro-USB is plugged into your laptop, DISCONNECT the external 5V wire
//      from ESP32 VIN/5V (NEVER dual-power via VIN + USB; keep Common GND + 7.4V pack!).
//   3. Open Serial Monitor at 115200 baud (No line ending or Newline both work).
//   4. Motors NEVER spin automatically on boot — type a command key to start a test.
//   5. Re-flash slave_amr_controller.ino when hardware verification is complete!
// ==============================================================================

#include <WiFi.h>
#include <ESP32Servo.h>
#include <esp_system.h>

// --- Exact Production Pinout (matches slave_amr_controller.ino 1:1) ---
const int PIN_RADAR_SRV = 13;  // SG90 #1: Sonar Pan Servo (LEDC Timer 2)
const int PIN_CARGO_SRV = 14;  // SG90 #2: Cargo Ejector Servo (LEDC Timer 3)

const int PIN_MOT_L1    = 26;  // Left Motor Forward  (Firmware IN1)
const int PIN_MOT_L2    = 27;  // Left Motor Reverse  (Firmware IN2)
const int PIN_MOT_R1    = 32;  // Right Motor Forward (Firmware IN3)
const int PIN_MOT_R2    = 33;  // Right Motor Reverse (Firmware IN4)

const int PIN_US_TRIG   = 25;  // HC-SR04 TRIG
const int PIN_US_ECHO   = 35;  // HC-SR04 ECHO (input-only GPIO, 3.3V from VCC=3V3)

// --- Exact Production Motion Constants ---
const int PWM_DRIVE_SPEED   = 190;
const int PWM_PIVOT_SPEED   = 160;
const int SAFE_CLEARANCE_CM = 18;
const int RADAR_ANGLE_LEFT  = 155;
const int RADAR_ANGLE_RIGHT = 25;
const int CARGO_REST_DEG    = 10;
const int CARGO_EJECT_DEG   = 100;

const char* AP_SSID     = "Vision-AMR-Rover";
const char* AP_PASSWORD = "12345678";

Servo radarServo;
Servo cargoServo;

// ==============================================================================
// Helpers
// ==============================================================================
const char* resetReasonToString(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:   return "POWERON (Normal power-up)";
    case ESP_RST_EXT:       return "EXT (External EN reset)";
    case ESP_RST_SW:        return "SW (Software restart)";
    case ESP_RST_PANIC:     return "PANIC (Exception/crash!)";
    case ESP_RST_INT_WDT:   return "INT_WDT (Interrupt watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (Task watchdog)";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (VOLTAGE DROP! Check 5V rail/caps/batteries!)";
    default:                return "OTHER";
  }
}

void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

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

void emergencyStopAll() {
  setMotors(0, 0);
  radarServo.write(90);
  cargoServo.write(CARGO_REST_DEG);
}

// Interruptible wait: returns false immediately if user sends 's' (Emergency Stop)
bool safeWait(uint32_t ms) {
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < ms) {
    if (Serial.available() > 0) {
      char c = (char)Serial.peek();
      if (c == 's' || c == 'S') {
        Serial.read();
        emergencyStopAll();
        Serial.println("\n[E-STOP] Aborted immediately by user ('s')!");
        return false;
      }
    }
    delay(10);
  }
  return true;
}

void readSonarRaw(unsigned long &durationUs, long &cm, bool &valid) {
  durationUs = 0;
  cm = 999;
  valid = false;

  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);

  unsigned long dur = pulseIn(PIN_US_ECHO, HIGH, 20000UL); // 20ms (~3.4m max)
  durationUs = dur;
  if (dur == 0) {
    return;
  }
  long dist = (long)(dur * 0.0343f / 2.0f);
  if (dist < 2) dist = 2;
  if (dist > 400) {
    return;
  }
  cm = dist;
  valid = true;
}

// ==============================================================================
// Individual Diagnostic Tests
// ==============================================================================
void testWiFiAndSystem() {
  Serial.println("\n------------------------------------------------------------");
  Serial.println("[TEST 1] SYSTEM & WI-FI SOFT-AP DIAGNOSTIC");
  Serial.println("------------------------------------------------------------");
  esp_reset_reason_t reason = esp_reset_reason();
  Serial.printf("  Reset Reason : %s\n", resetReasonToString(reason));
  Serial.printf("  Chip / Clock : %s @ %lu MHz\n", ESP.getChipModel(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("  Free Heap    : %lu bytes\n", (unsigned long)ESP.getFreeHeap());
  Serial.printf("  AP SSID      : %s\n", AP_SSID);
  Serial.printf("  AP Gateway   : %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("  AP Clients   : %d\n", WiFi.softAPgetStationNum());
  if (reason == ESP_RST_BROWNOUT) {
    Serial.println("  [WARN] Last reboot was a BROWNOUT! Use a dedicated 5V 3A Buck Converter + 470uF 16V cap (not L298N 78M05).");
  } else if (WiFi.softAPIP() != IPAddress(0, 0, 0, 0)) {
    Serial.println("  [PASS] System & Soft-AP healthy.");
  } else {
    Serial.println("  [FAIL] Soft-AP did not obtain an IP!");
  }
}

void testUltrasonic(int samples) {
  Serial.println("\n------------------------------------------------------------");
  Serial.printf("[TEST 2] HC-SR04 ULTRASONIC (TRIG=IO%d, ECHO=IO%d, VCC=3V3)\n", PIN_US_TRIG, PIN_US_ECHO);
  Serial.println("  Tip: Wave your hand 5-15 cm in front of the sensor now!");
  Serial.println("------------------------------------------------------------");

  int validCount = 0;
  int obstacleHits = 0;
  long minCm = 999, maxCm = 0, sumCm = 0;

  for (int i = 1; i <= samples; i++) {
    unsigned long durUs = 0;
    long cm = 999;
    bool valid = false;
    readSonarRaw(durUs, cm, valid);
    if (valid) {
      validCount++;
      sumCm += cm;
      if (cm < minCm) minCm = cm;
      if (cm > maxCm) maxCm = cm;
      bool nearObs = (cm < SAFE_CLEARANCE_CM);
      if (nearObs) obstacleHits++;
      Serial.printf("  #%02d | echo=%5lu us | dist=%3ld cm %s\n",
                    i, durUs, cm,
                    nearObs ? "<-- [LAYER-0 OBSTACLE < 18cm!]" : "[CLEAR]");
    } else {
      Serial.printf("  #%02d | echo=    0 us | TIMEOUT / OUT-OF-RANGE (>3.4m or disconnected)\n", i);
    }
    if (!safeWait(180)) return;
  }

  Serial.println("  --- Sonar Summary ---");
  if (validCount == 0) {
    Serial.println("  [FAIL] 0 valid echoes! Check: VCC->3V3, GND->Blue rail, TRIG->IO25, ECHO->IO35.");
    Serial.println("         Also check TRIG & ECHO are not swapped!");
  } else {
    Serial.printf("  [PASS] Valid=%d/%d | Min=%ld cm | Max=%ld cm | Avg=%ld cm | <18cm hits=%d\n",
                  validCount, samples, minCm, maxCm, sumCm / validCount, obstacleHits);
  }
}

void testRadarServo() {
  Serial.println("\n------------------------------------------------------------");
  Serial.printf("[TEST 3] SG90 #1 RADAR PAN SERVO (PIN=IO%d) + SONAR SWEEP\n", PIN_RADAR_SRV);
  Serial.println("------------------------------------------------------------");

  const int angles[]      = {90, RADAR_ANGLE_LEFT, 90, RADAR_ANGLE_RIGHT, 90};
  const char* labels[]    = {"CENTER (90 deg - Forward)", "LEFT (155 deg)", "CENTER (90 deg)", "RIGHT (25 deg)", "CENTER (90 deg - Home)"};

  for (int i = 0; i < 5; i++) {
    Serial.printf("  Moving Radar -> %s ... ", labels[i]);
    radarServo.write(angles[i]);
    if (!safeWait(700)) return;
    unsigned long durUs = 0;
    long cm = 999;
    bool valid = false;
    readSonarRaw(durUs, cm, valid);
    if (valid) {
      Serial.printf("Sonar sees %ld cm (%lu us)\n", cm, durUs);
    } else {
      Serial.println("Sonar: CLEAR / >340cm");
    }
  }
  Serial.println("  [CHECK] Did the ultrasonic head sweep Smoothly: Center -> Left -> Center -> Right -> Center?");
}

void testCargoServo() {
  Serial.println("\n------------------------------------------------------------");
  Serial.printf("[TEST 4] SG90 #2 CARGO EJECTOR SERVO (PIN=IO%d)\n", PIN_CARGO_SRV);
  Serial.println("------------------------------------------------------------");

  Serial.printf("  Step A: Rest position (%d deg - off hard-stop)...\n", CARGO_REST_DEG);
  cargoServo.write(CARGO_REST_DEG);
  if (!safeWait(600)) return;

  Serial.printf("  Step B: EJECTING payload -> %d deg (holding 1.2s)...\n", CARGO_EJECT_DEG);
  cargoServo.write(CARGO_EJECT_DEG);
  if (!safeWait(1200)) return;

  Serial.printf("  Step C: Retracting arm -> %d deg...\n", CARGO_REST_DEG);
  cargoServo.write(CARGO_REST_DEG);
  if (!safeWait(600)) return;

  Serial.println("  [CHECK] Did the cargo arm push out +90 deg cleanly and return to rest?");
}

void testSingleMotor(const char* name, bool isLeft) {
  Serial.println("\n------------------------------------------------------------");
  Serial.printf("[TEST 5] %s MOTOR ISOLATION (%s)\n",
                name, isLeft ? "IO26/IO27 -> OUT1/OUT2" : "IO32/IO33 -> OUT3/OUT4");
  Serial.println("  Make sure wheels are LIFTED off the desk! Press 's' anytime to abort.");
  Serial.println("------------------------------------------------------------");

  Serial.printf("  1) %s FIRMWARE FORWARD (PWM %d) for 1.5s...\n", name, PWM_DRIVE_SPEED);
  if (isLeft) setMotors(PWM_DRIVE_SPEED, 0);
  else        setMotors(0, PWM_DRIVE_SPEED);
  if (!safeWait(1500)) return;

  setMotors(0, 0);
  Serial.println("     STOP (0.8s)...");
  if (!safeWait(800)) return;

  Serial.printf("  2) %s FIRMWARE REVERSE (PWM -%d) for 1.5s...\n", name, PWM_DRIVE_SPEED);
  if (isLeft) setMotors(-PWM_DRIVE_SPEED, 0);
  else        setMotors(0, -PWM_DRIVE_SPEED);
  if (!safeWait(1500)) return;

  setMotors(0, 0);
  Serial.printf("  [CHECK] Did ONLY the %s wheel spin? Did Step 1 spin FORWARD (not backward)?\n", name);
}

void testBothMotors(const char* label, int leftPWM, int rightPWM, uint32_t durationMs) {
  Serial.printf("\n[MOTION] %s (L=%d, R=%d) for %lu ms...\n", label, leftPWM, rightPWM, (unsigned long)durationMs);
  setMotors(leftPWM, rightPWM);
  if (!safeWait(durationMs)) return;
  setMotors(0, 0);
  Serial.println("[MOTION] Stopped.");
}

void testPeakLoadStress() {
  Serial.println("\n------------------------------------------------------------");
  Serial.println("[TEST 6] FULL-LOAD STRESS & BROWNOUT CHECK (3.0s)");
  Serial.println("  Running BOTH motors + BOTH servos + Sonar + Wi-Fi AP at once!");
  Serial.println("------------------------------------------------------------");

  uint32_t t0 = millis();
  setMotors(PWM_DRIVE_SPEED, PWM_DRIVE_SPEED);

  const int radarSteps[] = {RADAR_ANGLE_LEFT, RADAR_ANGLE_RIGHT, 90};
  const int cargoSteps[] = {CARGO_EJECT_DEG, CARGO_REST_DEG, CARGO_REST_DEG};

  for (int i = 0; i < 3; i++) {
    radarServo.write(radarSteps[i]);
    cargoServo.write(cargoSteps[i]);
    for (int k = 0; k < 4; k++) {
      unsigned long durUs = 0;
      long cm = 999;
      bool valid = false;
      readSonarRaw(durUs, cm, valid);
      Serial.printf("  t=%4lu ms | Motors=190/190 | Radar=%3d | Cargo=%2d | Sonar=%3ld cm\n",
                    (unsigned long)(millis() - t0),
                    radarSteps[i], cargoSteps[i], cm);
      if (!safeWait(230)) return;
    }
  }

  emergencyStopAll();
  Serial.printf("  [PASS] Completed 3.0s peak load with ZERO reboot! Free heap: %lu bytes.\n", (unsigned long)ESP.getFreeHeap());
}

void runFullAutoSuite() {
  Serial.println("\n============================================================");
  Serial.println("   STARTING FULL HARDWARE DIAGNOSTIC SUITE (Press 's' to abort)");
  Serial.println("============================================================");
  testWiFiAndSystem();
  if (!safeWait(500)) return;

  testUltrasonic(10);
  if (!safeWait(500)) return;

  testRadarServo();
  if (!safeWait(500)) return;

  testCargoServo();
  if (!safeWait(500)) return;

  testSingleMotor("LEFT", true);
  if (!safeWait(600)) return;

  testSingleMotor("RIGHT", false);
  if (!safeWait(600)) return;

  testBothMotors("BOTH FORWARD (Direction Verify)", PWM_DRIVE_SPEED, PWM_DRIVE_SPEED, 1500);
  if (!safeWait(600)) return;

  testPeakLoadStress();

  Serial.println("\n============================================================");
  Serial.println("   FULL DIAGNOSTIC SUITE FINISHED!");
  Serial.println("   - If a wheel spun BACKWARD on Forward: swap its OUT wires or IN pair.");
  Serial.println("   - When all checks look good, re-flash slave_amr_controller.ino!");
  Serial.println("============================================================\n");
}

void testSpeedRamp() {
  Serial.println("\n------------------------------------------------------------");
  Serial.println("[SPEED RAMP] Comparing 190 (75%) -> 225 (88%) -> 255 (100% MAX)");
  Serial.println("------------------------------------------------------------");
  const int speeds[] = {190, 225, 255};
  for (int i = 0; i < 3; i++) {
    Serial.printf("  >>> PWM = %d / 255 (%d%%) for 1.5s...\n", speeds[i], (speeds[i] * 100) / 255);
    setMotors(speeds[i], speeds[i]);
    if (!safeWait(1500)) return;
    setMotors(0, 0);
    if (!safeWait(500)) return;
  }
  Serial.println("  [DONE] Speed ramp finished.");
}

void printMenu() {
  Serial.println("\n============================================================");
  Serial.println("   VISION-AMR HARDWARE DIAGNOSTICS MENU (115200 baud)");
  Serial.println("============================================================");
  Serial.println("  [a] FULL AUTO SUITE (All 6 tests in order)");
  Serial.println("  [u] Ultrasonic HC-SR04 live stream (25 readings)");
  Serial.println("  [r] Radar Servo SG90 #1 sweep (IO13: 90->155->90->25->90)");
  Serial.println("  [c] Cargo Servo SG90 #2 cycle (IO14: 10->100->10)");
  Serial.println("  [l] LEFT Motor ONLY  (IO26/27 Fwd then Rev)");
  Serial.println("  [k] RIGHT Motor ONLY (IO32/33 Fwd then Rev)");
  Serial.println("  [w] Both Motors FORWARD (PWM 190 - 1.5s)");
  Serial.println("  [f] Both Motors FULL MAX SPEED (PWM 255 / 100% - 2.0s)");
  Serial.println("  [m] Speed Ramp Compare (190 -> 225 -> 255)");
  Serial.println("  [x] Both Motors REVERSE (PWM 190 - 1.5s)");
  Serial.println("  [1] Pivot LEFT  (1.2s)");
  Serial.println("  [2] Pivot RIGHT (1.2s)");
  Serial.println("  [b] Peak-Load Brownout Stress Test (3.0s all active)");
  Serial.println("  [s] EMERGENCY STOP ALL");
  Serial.println("  [h] Show this menu again");
  Serial.println("============================================================\n");
}

// ==============================================================================
// Setup & Loop
// ==============================================================================
void setup() {
  Serial.begin(115200);
  delay(400);

  // 1. Configure motor pins FIRST so analogWrite claims LEDC Timers 0/1
  pinMode(PIN_MOT_L1, OUTPUT);
  pinMode(PIN_MOT_L2, OUTPUT);
  pinMode(PIN_MOT_R1, OUTPUT);
  pinMode(PIN_MOT_R2, OUTPUT);
  setMotors(0, 0);

  // 2. Ultrasonic pins
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);

  // 3. Allocate isolated LEDC Timers 2 & 3 for 50 Hz servos
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  radarServo.setPeriodHertz(50);
  cargoServo.setPeriodHertz(50);
  radarServo.attach(PIN_RADAR_SRV, 600, 2400);
  cargoServo.attach(PIN_CARGO_SRV, 600, 2400);
  radarServo.write(90);
  cargoServo.write(CARGO_REST_DEG);

  // 4. Start Soft-AP (passive Wi-Fi radio check)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  Serial.println("\n\n*** VISION-AMR HARDWARE DIAGNOSTICS ONLINE ***");
  testWiFiAndSystem();

  // Passive 5-sample ultrasonic sanity check on boot (ZERO motor motion!)
  Serial.println("\n[BOOT CHECK] 5 passive HC-SR04 samples (no motor movement):");
  for (int i = 1; i <= 5; i++) {
    unsigned long durUs = 0;
    long cm = 999;
    bool valid = false;
    readSonarRaw(durUs, cm, valid);
    Serial.printf("  Boot Sonar #%d: %ld cm (%lu us)\n", i, cm, durUs);
    delay(80);
  }

  printMenu();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = (char)Serial.read();
    if (cmd == '\r' || cmd == '\n' || cmd == ' ') return;

    switch (cmd) {
      case 'a': case 'A': runFullAutoSuite(); break;
      case 'u': case 'U': testUltrasonic(25); break;
      case 'r': case 'R': testRadarServo(); break;
      case 'c': case 'C': testCargoServo(); break;
      case 'l': case 'L': testSingleMotor("LEFT", true); break;
      case 'k': case 'K': testSingleMotor("RIGHT", false); break;
      case 'w': case 'W': testBothMotors("BOTH FORWARD (190)", PWM_DRIVE_SPEED, PWM_DRIVE_SPEED, 1500); break;
      case 'f': case 'F': testBothMotors("BOTH FULL MAX SPEED (255 / 100%)", 255, 255, 2000); break;
      case 'm': case 'M': testSpeedRamp(); break;
      case 'x': case 'X': testBothMotors("BOTH REVERSE (190)", -PWM_DRIVE_SPEED, -PWM_DRIVE_SPEED, 1500); break;
      case '1':           testBothMotors("PIVOT LEFT", -PWM_PIVOT_SPEED, PWM_PIVOT_SPEED, 1200); break;
      case '2':           testBothMotors("PIVOT RIGHT", PWM_PIVOT_SPEED, -PWM_PIVOT_SPEED, 1200); break;
      case 'b': case 'B': testPeakLoadStress(); break;
      case 's': case 'S': emergencyStopAll(); Serial.println("[E-STOP] All outputs halted."); break;
      case 'h': case 'H': printMenu(); break;
      default:
        Serial.printf("[?] Unknown command '%c'. Send 'h' for menu.\n", cmd);
        break;
    }
  }
}
