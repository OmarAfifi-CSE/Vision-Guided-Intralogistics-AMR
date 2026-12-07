<div align="center">

# 🤖 Vision-Guided-Intralogistics-AMR

### *Distributed Vision-Guided Autonomous Mobile Robot for Smart Intralogistics*

[![Python](https://img.shields.io/badge/Python-3.9_|_3.10_|_3.11_|_3.12_|_3.13-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Backend](https://img.shields.io/badge/Backend-FastAPI_%2B_WebSockets-009688?style=flat-square&logo=fastapi&logoColor=white)](https://fastapi.tiangolo.com/)
[![Vision](https://img.shields.io/badge/Vision-OpenCV_ArUco_30FPS-5C3EE8?style=flat-square&logo=opencv&logoColor=white)](https://opencv.org/)
[![Firmware](https://img.shields.io/badge/Firmware-ESP32_Dual--Core_240MHz-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Architecture](https://img.shields.io/badge/Architecture-Brooks'_Subsumption_L0–L3-0F766E?style=flat-square)](#3-system-architecture--dataflow-pipeline)

[![Docking Accuracy](https://img.shields.io/badge/Docking_Precision-Sub--3cm-16A34A?style=flat-square)](#2-problem-vs-solution-the-industrial-contrast-matrix)
[![Reflex Safety](https://img.shields.io/badge/Layer_0_Reflex-<50ms_Hardware_Halt-DC2626?style=flat-square)](#3-system-architecture--dataflow-pipeline)
[![Power Design](https://img.shields.io/badge/Power-Dual--Rail_7.4V_%2B_5V_3A_Buck-EA580C?style=flat-square)](#6-electrical-power-budget-brownout-analysis--untethered-power)
[![Tests](https://img.shields.io/badge/Tests-15_Unit_%26_API_Passing-2563EB?style=flat-square)](#9-quickstart--verification)
[![License: MIT](https://img.shields.io/badge/License-MIT-334155?style=flat-square)](LICENSE)

<br/>

> *"Intelligence is determined by the dynamics of interaction with the world, not by internal symbolic manipulation."*  
> — **Rodney A. Brooks**, *Elephants Don't Play Chess (1990)*

<br/>

**Vision-Guided-Intralogistics-AMR** is a distributed cyber-physical Autonomous Mobile Robot (AMR) platform engineered for tape-free smart warehouse intralogistics. By offloading global spatial localization to an economical overhead *"Eye-in-the-Sky"* camera (`OpenCV ArUco @ 30 FPS`) while locking deterministic, sub-50 ms reflexive collision avoidance directly onto a bare-metal **ESP32** differential-drive rover via **Rodney Brooks' Subsumption Architecture**, the platform delivers sub-3 cm docking accuracy, sensor-fusion obstacle bypass, active 180° ultrasonic radar escape, and automated multi-bay cargo dispatch using 100% commercial off-the-shelf (COTS) hardware.

</div>

---

## 📑 Table of Contents

1. [Architectural Vision](#-1-architectural-vision)
2. [Problem vs. Solution: The Industrial Contrast Matrix](#️-2-problem-vs-solution-the-industrial-contrast-matrix)
3. [System Architecture & Dataflow Pipeline](#-3-system-architecture--dataflow-pipeline)
4. [Interactive SCADA Operations Console](#-4-interactive-scada-operations-console)
5. [Full Electrical Wiring Schematic & Pinout Specification](#-5-full-electrical-wiring-schematic--pinout-specification)
6. [Electrical Power Budget, Brownout Analysis & Untethered Power](#-6-electrical-power-budget-brownout-analysis--untethered-power)
7. [Hardware Bill of Materials (BOM) & Visual Component Gallery](#-7-hardware-bill-of-materials-bom--visual-component-gallery)
8. [Repository Structure](#-8-repository-structure)
9. [Quickstart & Verification](#-9-quickstart--verification)
10. [Robotics Theory & Engineering Principles](#-10-robotics-theory--engineering-principles)
11. [Contributing & License](#-11-contributing--license)

---

## 🌟 1. Architectural Vision

Modern fulfillment centers, pharmaceutical depots, and research labs face a sharp operational divide:

- **Legacy Magnetic-Tape AGVs** are cheap per vehicle, yet physically chained to painted lines or buried inductive wires—any warehouse layout change forces floor stripping and facility downtime.
- **Commercial Onboard-SLAM AMRs** navigate freely without tape, yet pack costly multi-layer 2D/3D LiDAR scanners, industrial IMUs, and power-hungry edge GPUs (e.g., Jetson Orin) onto every individual rover.

**Our Asymmetric Edge–Cloud Partitioning Approach** resolves this tradeoff cleanly:

- **Master Supervisory Station (PC — Global Perception & Fleet WMS):** A single elevated smartphone or USB camera running `OpenCV` tracks the entire floor at **30 FPS**, locking bay coordinates to a physical floor fiducial (`ArUco ID 0`) and tracking the rover's real-time pose $(x, y, \theta)$ via a dorsal fiducial (`ArUco ID 42`). A FastAPI + WebSocket SCADA console executes hysteresis heading control, symmetric minimum-cost sensor-fusion obstacle detouring, smart reverse docking, and automated multi-stop warehouse tours.
- **Slave Mobile Rover (ESP32 — Deterministic Reflexes & Actuation):** A dual-core 240 MHz ESP32 runs a strictly non-blocking 11-state **Brooks Subsumption FSM** with an 8-second hardware Task Watchdog, 400 ms deadman failsafe, 20 Hz EMA-filtered ultrasonic safety layer (`< 18 cm` hardware brake), symmetric widest-corridor 180° pan-radar escape, and servo-actuated cargo unloading with UDP delivery acknowledgment (`ACK_PAYLOAD_DELIVERED`).

---

## ⚖️ 2. Problem vs. Solution: The Industrial Contrast Matrix

<table width="100%">
<tr>
<td width="50%" valign="top">

### ⚠️ Industry Failure Modes & Embedded Traps

- **The Magnetic Floor-Tape Lock-In:**  
  Traditional AGVs follow rigid floor tracks. Adding a new storage bay requires halting operations and physically relaying floor infrastructure.
- **The Onboard LiDAR / GPU Cost Wall:**  
  Mounting expensive 360° LiDAR and high-wattage SBCs onto every light-duty rover balloons BOM cost, battery drain, and mechanical complexity.
- **The Network-Latency Collision Hazard:**  
  Centralized cloud/PC controllers cannot guarantee timely braking when Wi-Fi jitter spikes or an operator steps directly in front of the robot.
- **The Single-Cone Dead-End Trap:**  
  Fixed forward ultrasonic sensors cannot tell which side of an obstacle is open, leaving robots oscillating or stalled in tight corridors.
- **The L298N `78M05` Brownout Reset Trap:**  
  Powering an ESP32 and dual SG90 servos off an L298N's onboard 500 mA linear `78M05` causes sudden voltage collapse and MCU brownout reboots during motor/Wi-Fi/servo surges.

</td>
<td width="50%" valign="top">

### ✅ Architectural Antidotes Built Into This Platform

- **Tape-Free Optical Ground-Anchor Localization:**  
  `ArUco ID 0` anchors all storage bays in rigid-body world coordinates; operators add, drag, or delete stations live on the SCADA floor map in seconds.
- **100% COTS Asymmetric Hardware Democratization:**  
  Heavy vision runs once on a standard laptop; the rover requires only an ESP32, L298N, HC-SR04, two SG90 micro servos, and a 2WD chassis.
- **Bare-Metal Brooks Subsumption Invariance:**  
  Layer 0 ultrasonic inhibition (`< 18 cm`) executes directly on the ESP32 in `< 50 ms`, suppressing PC UDP vectors independently of Wi-Fi latency.
- **Symmetric Sensor-Fusion + Active 180° Radar Escape:**  
  Early sonar alerts (`<= 28 cm`) project obstacle zones onto the SCADA map for geometric shortest-path detours, backed up by ESP32's 155°/25° symmetric radar sweep.
- **Dual-Rail 7.4V / 5V 3A Buck Power + `470µF` Decoupling:**  
  Decouples motor current from the logic/servo rail via an isolated switching buck converter, bulk capacitance, and firmware servo PWM auto-release.

</td>
</tr>
</table>

### 🧭 Operational Scenarios & Enforced Invariants

| Operational Scenario | Real-World Physical Behavior | Enforced Control & Safety Invariants |
| :--- | :--- | :--- |
| **Normal Multi-Bay Transit** | Rover aligns heading smoothly and cruises straight to the selected storage bay. | Hysteresis steering (`> 22°` enter turn, `< 15°` exit) + pulse-and-settle anti-blur braking over 30 Hz UDP. |
| **Proactive Obstacle Detour** | Rover detects an obstacle early (`<= 28 cm`) or approaches an operator-marked floor hazard and smoothly arcs around it. | Sensor-fusion projects the sonar hit onto the arena map; WMS selects the symmetric minimum-cost Left/Right bypass (clearance + shortest total route + wall margin). |
| **Sudden Dynamic Intrusion** | A hand, box, or pedestrian appears directly ahead (`< 18 cm`); rover halts instantly. | Firmware Layer 0 inhibitor cuts L298N PWM in `< 50 ms`; if persistent for `1.0 s`, Layer 1 backs up, sweeps `155°` (L) & `25°` (R) with median-of-3 filtering, and pivots into the widest open corridor. |
| **Smart Reverse Docking & Cargo Eject** | If rover overshoots slightly past a bay (`<= 165 px` dead-behind), it backs straight in, verifies alignment (`1.0 s`), and ejects cargo. | Euclidean docking threshold (`< 52 px`), overshoot re-engagement guard (`> 85 px`), SG90 ejector `10° → 100°` (`1.2 s` hold) + `ACK_PAYLOAD_DELIVERED`. |
| **Multi-Stop Warehouse Tour** | Rover autonomously cycles `Loading Dock → Inspection → Bay 1 → Bay 2 → Loading Dock` with configurable dwell timers. | Idempotent route FSM, live canvas dwell countdown ring, safe mid-tour bay deletion without deadlocks, instant `Space` / `X` abort. |

---

## 📐 3. System Architecture & Dataflow Pipeline

```text
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                            MASTER SUPERVISORY STATION (PC)                               │
│                                                                                          │
│  ┌───────────────────┐     ┌──────────────────────────┐     ┌─────────────────────────┐  │
│  │ Overhead Camera   │────►│ OpenCV VisionEngine      │────►│ Rigid-Body Pose Tracker │  │
│  │ DroidCam MJPEG /  │     │ CLAHE Glare Fallback +   │     │ Anchor ID 0 (Origin) &  │  │
│  │ USB Webcam (30FPS)│     │ Sub-pixel Corner Refine  │     │ Rover ID 42 (X, Y, Yaw) │  │
│  └───────────────────┘     └──────────────────────────┘     └────────────┬────────────┘  │
│                                                                          │               │
│  ┌───────────────────┐     ┌──────────────────────────┐                  ▼               │
│  │ Web SCADA HUD     │◄───►│ FastAPI + WebSockets     │◄─── [30 Hz Pose & Telemetry]     │
│  │ HTML5 Canvas +    │     │ REST / WS / MJPEG Server │                  │               │
│  │ Keyboard Teleop   │     └────────────┬─────────────┘                  ▼               │
│  └───────────────────┘                  │                   ┌─────────────────────────┐  │
│                                         └──────────────────►│ WMSCoordinator (30 Hz)  │  │
│                                                             │ Hysteresis Steering +   │  │
│                                                             │ Min-Cost Obstacle Detour│  │
│                                                             └────────────┬────────────┘  │
└──────────────────────────────────────────────────────────────────────────┼───────────────┘
                                                                           │
                       UDP Port 8888 (30 Hz Commands / 10 Hz Telemetry)    │
                       Downlink: F | B | L | R | S | D | P                 │
                       Uplink:   TEL:<STATE>,<DIST>,<ENC_L>,<ENC_R>,<HEAP> │
                                 ACK_PAYLOAD_DELIVERED                     ▼
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                           SLAVE MOBILE ROVER (ESP32 240 MHz)                             │
│                                                                                          │
│  ┌────────────────────────────────────────────────────────────────────────────────────┐  │
│  │                  RODNEY BROOKS' SUBSUMPTION ARBITER (Non-Blocking FSM)             │  │
│  │                                                                                    │  │
│  │  [Layer 0: EMERGENCY REFLEX]  Sonar < 18 cm (20Hz EMA) ──► Active Brake (< 50 ms)  │  │
│  │               ▲ (Suppresses all higher layers)                                     │  │
│  │  [Layer 1: RADAR ESCAPE]      Blocked >= 1.0 s ──────────► Backup + 155°/25° Sweep │  │
│  │               ▲                                            + Widest-Corridor Arc   │  │
│  │  [Layer 2: GLOBAL GUIDANCE]   UDP Vectors (F/B/L/R/S) ───► L298N Differential PWM  │  │
│  │               ▲               (400 ms Deadman Failsafe + 8s Hardware Watchdog)     │  │
│  │  [Layer 3: TERMINAL DELIVERY] UDP 'D' Command ───────────► SG90 Cargo 10°→100° ACK │  │
│  └────────────────────────────────────────┬───────────────────────────────────────────┘  │
│                                           │                                              │
│                ┌──────────────────────────┴──────────────────────────┐                   │
│                ▼                                                     ▼                   │
│  ┌───────────────────────────┐                         ┌───────────────────────────┐     │
│  │ L298N Dual H-Bridge       │                         │ 2× SG90 180° Micro Servos │     │
│  │ LEDC Timers 0 & 1 (1 kHz) │                         │ LEDC Timers 2 & 3 (50 Hz) │     │
│  │ 2× TT DC Geared Motors    │                         │ Auto-Release PWM (550 ms) │     │
│  └───────────────────────────┘                         └───────────────────────────┘     │
└──────────────────────────────────────────────────────────────────────────────────────────┘
```

### Firmware Finite State Machine & UDP Protocol Summary

| Protocol / State Group | Specification |
| :--- | :--- |
| **Downlink Commands (PC → ESP32)** | Single ASCII byte on UDP `:8888` — `F` (Forward), `B` (Reverse, permitted even under front halt), `L` (Pivot Left), `R` (Pivot Right), `S` (Immediate E-Stop overriding Layer 1), `D` (Trigger Cargo Ejector), `P` (0.5 s keepalive registration ping). |
| **Uplink Telemetry (ESP32 → PC)** | `10 Hz` zero-heap `snprintf` packets: `TEL:<STATE>,<DIST_CM>,<ENC_L>,<ENC_R>,<HEAP_BYTES>\n`, plus asynchronous `ACK_PAYLOAD_DELIVERED\n` after cargo retraction finishes. |
| **11 Non-Blocking FSM States** | `STANDBY`, `NAVIGATING`, `OBSTACLE_HALT`, `RADAR_REVERSE`, `RADAR_SWEEP_L`, `RADAR_SWEEP_R`, `RADAR_EVAL`, `RADAR_PIVOT`, `RADAR_CLEAR_FWD`, `CARGO_EXTEND`, `CARGO_RETRACT`. |
| **Safety Watchdogs** | `8 s` ESP-IDF Task Watchdog (`esp_task_wdt`), `400 ms` Deadman auto-stop on UDP loss, bounded UDP drain (`max 8 pkts/loop`), self-healing Wi-Fi STA auto-reconnect & Windows UDP socket auto-refresh. |

---

## 📊 4. Interactive SCADA Operations Console

Launching `python software/main.py` starts the FastAPI backend and opens an isolated, chromeless desktop SCADA window at `http://127.0.0.1:8000` (with automatic clean rover halt and camera release when you close the window):

<div align="center">
  <img src="software/assets/scada_operations_console.png" alt="Vision-Guided-Intralogistics-AMR SCADA Operations Console" width="920"/>
  <p><i>Figure 1: Real-time SCADA Operations Console — live overhead ArUco localization, digital twin canvas, ultrasonic clearance gauge, Brooks Subsumption FSM state, and warehouse tour orchestrator.</i></p>
</div>

### Key Operator Capabilities

- **Live Digital Twin Floor Map:** Renders the live `960×640` overhead feed (or graphite simulator grid when offline), `Anchor 0` world axes, `Rover 42` pose + yaw heading cone, active vector distance, bypass detour legs, and dwell countdown rings.
- **Drag-and-Drop Station Management:** Drag any docking bay directly on the canvas to reposition it live, left-click open floor to set an ad-hoc waypoint (with one-click **Save bay** modal), or delete custom bays cleanly—persisted atomically to [`software/bays_config.json`](software/bays_config.json).
- **Interactive Sensor-Fusion Obstacle Mapping:** Right-click anywhere on the arena floor to place or remove persistent `OBS · MAP` no-go zones; live `OBS · SONAR` zones detected by the rover's ultrasonic sensor auto-appear on the HUD and expire automatically after `25 s`.
- **Keyboard & Pointer-Safe Teleoperation:** Press `1–4` to dispatch bays, `T` to start/abort the Warehouse Tour, `M` to toggle Auto/Manual mode, `W/A/S/D` or on-screen D-Pad (`10 Hz` hold loop) to drive manually, `E` to eject cargo, and `Space` / `X` / `Esc` for instant emergency halt.

---

## ⚡ 5. Full Electrical Wiring Schematic & Pinout Specification

The schematic below documents the complete, production-ready **Dual-Rail Untethered Wiring Architecture**—including the **400-point solderless breadboard**, **`470µF 16V` electrolytic decoupling capacitor**, **dedicated `5V 3A` DC-DC buck converter**, **L298N H-bridge**, **wide-voltage `3.3V–5V` HC-SR04**, and **both SG90 servos**:

<div align="center">
  <img src="docs/wiring_diagram.png" alt="Full Electrical and Breadboard Wiring Schematic for Vision-Guided-Intralogistics-AMR" width="980"/>
  <p><i>Figure 2: Full Electrical & Breadboard Wiring Schematic — dual-rail 7.4V motor supply + isolated 5.0V/3A buck logic/servo rail with 470µF 16V bulk capacitor and Common GND star bus.</i></p>
</div>

### ESP32 (38-Pin CP2102) Exact GPIO & LEDC Timer Pinout

| ESP32 Pin | Connected Module & Pin | Direction / Mode | Hardware Resource & Notes |
| :--- | :--- | :--- | :--- |
| **`VIN / 5V`** | Breadboard `+5.0V` Red Rail (from `5V 3A` Buck `OUT+`) | Power Input (`5.0V`) | **Use a removable jumper** — unplug before connecting Micro-USB! |
| **`GND`** | Breadboard `Common GND` Blue Rail | Star Ground | Tied directly to Battery `−`, Buck `OUT−`, L298N `GND`, HC-SR04 `GND`, and both SG90 `GND` leads. |
| **`3V3`** | HC-SR04 `VCC` *(wide-voltage `3.3V–5V` variant)* | Power Output (`3.3V`) | Safe direct 3.3V sensor drive (0 resistors needed). See note below for 5V-only HC-SR04 variants. |
| **`GPIO 25`** | HC-SR04 `TRIG` | Digital Output (`3.3V`) | `10 µs` ultrasonic trigger pulse at `20 Hz`. |
| **`GPIO 35`** | HC-SR04 `ECHO` | Digital Input-Only | Direct 3.3V-safe echo pulse (`18 ms` `pulseIn` cap ≈ 3 m max). |
| **`GPIO 13`** | SG90 #1 Radar Pan Servo (`Orange` signal) | PWM Output (`50 Hz`) | **LEDC Timer 2** (`600–2400 µs`). Sweeps `155°` (L) / `90°` (C) / `25°` (R); auto-released after `550 ms`. |
| **`GPIO 14`** | SG90 #2 Cargo Ejector Servo (`Orange` signal) | PWM Output (`50 Hz`) | **LEDC Timer 3** (`600–2400 µs`). Rest `10°` → Eject `100°` (`1.2 s` hold); auto-released after `550 ms`. |
| **`GPIO 26`** | L298N `IN1` (Left Motor Forward) | PWM Output (`1 kHz`) | **LEDC Timers 0/1** (`analogWrite`, `ENA` jumper fitted). |
| **`GPIO 27`** | L298N `IN2` (Left Motor Reverse) | PWM Output (`1 kHz`) | **LEDC Timers 0/1** (`analogWrite`, `ENA` jumper fitted). |
| **`GPIO 32`** | L298N `IN3` (Right Motor Forward) | PWM Output (`1 kHz`) | **LEDC Timers 0/1** (`analogWrite`, `ENB` jumper fitted). |
| **`GPIO 33`** | L298N `IN4` (Right Motor Reverse) | PWM Output (`1 kHz`) | **LEDC Timers 0/1** (`analogWrite`, `ENB` jumper fitted). |
| **`GPIO 18 / 19`** | *Reserved: Left / Right Optical Wheel Encoders* | `INPUT_PULLUP` (`FALLING` ISR) | Pre-wired in firmware with spinlock critical sections (`portMUX_TYPE`) for optional closed-loop odometry. |

> [!NOTE]
> **Using a Legacy 5V-Only HC-SR04?** If your HC-SR04 module does not support `3.3V` `VCC` operation, power its `VCC` from the `+5.0V` breadboard rail and place a **`1 kΩ` (series) / `2 kΩ` (to GND) resistor voltage divider** on `ECHO → GPIO 35` so the return pulse stays safely at `3.33V` (ESP32 GPIOs are **not** 5V tolerant).

---

## 🔋 6. Electrical Power Budget, Brownout Analysis & Untethered Power

One of the most common real-world failure modes in DIY ESP32 + L298N robotics projects is **random ESP32 resets (`ESP_RST_BROWNOUT`)** whenever motors accelerate, servos sweep, or Wi-Fi transmits. Below is the exact electrical analysis from our hardware bring-up and how to wire the rover for rock-solid, fully untethered operation.

### 6.1 Measured & Worst-Case Current Draw Budget

| Subsystem / Component | Supply Rail | Idle / Standby | Normal Cruise | Worst-Case Transient Peak | Engineering Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **ESP32-WROOM-32 (Wi-Fi AP + UDP)** | `5.0V → 3.3V` | `110 mA` | `180–240 mA` | **`350–400 mA`** | RF TX beacon bursts draw sharp millisecond current spikes; modem sleep is disabled (`WiFi.setSleep(false)`) for low UDP latency. |
| **SG90 #1 (Radar Pan Servo)** | `5.0V` | `~5 mA` *(released)* | `~10 mA` *(idle)* / `220 mA` *(sweep)* | **`450–550 mA`** | Startup/stall inrush lasts `50–150 ms`. Firmware detaches PWM after `550 ms` (`SERVO_RELEASE_MS`) to eliminate buzzing & heat. |
| **SG90 #2 (Cargo Ejector Servo)** | `5.0V` | `~5 mA` *(released)* | `~5 mA` *(released)* | **`450–550 mA`** | Actuates only at bay arrival (Layer 3), though bench peak-load tests actuate both servos together. |
| **HC-SR04 Ultrasonic (3.3V)** | `3.3V` *(via ESP32)* | `15 mA` | `15 mA` | **`20 mA`** | Polled at `20 Hz` (`50 ms` cycle). |
| **L298N Internal Logic (`VSS`)** | `7.4V` *(onboard 78M05)* | `36 mA` | `36 mA` | **`40 mA`** | `5V-EN` jumper kept ON solely for L298N's internal logic IC; external `+5V` screw terminal left **NC**. |
| **2× TT Geared DC Motors (65 mm wheels)** | `7.4V` *(L298N `VS`)* | `0 mA` | `400–550 mA` *(pair)* | **`1,600–1,800 mA`** *(dual stall)* | Free-run `~150 mA/motor`; loaded cruise `~250 mA/motor`; blocked stall `~800–900 mA/motor`. |
| **Subtotal — `5.0V` Logic & Servo Rail** | **`5.0V`** | **`~135 mA`** | **`~210–475 mA`** | **`~850–1,015 mA+`** | Exceeds L298N `78M05` `500 mA` rating by **> 2×** during concurrent Wi-Fi TX + servo actuation! |
| **Total — `2S 18650` Pack (`7.4V` Nom.)** | **`7.4V`** | **`~175 mA` (~1.3 W)** | **`~750–1,050 mA` (~6.5 W)** | **`~2.5A – 2.8A` (~18 W)** | `2× EVE ICR18650 (2550 mAh)` supports `5A–10A` continuous discharge comfortably (**~1.8–2.5 hr** typical cruise runtime). |

### 6.2 Root-Cause Analysis: Why the L298N Onboard `5V` Pin Fails

Never wire the L298N's `+5V` screw terminal to the ESP32 + SG90 servos on a `2S` (`7.4V`) Li-Ion pack. Three compounding electrical mechanisms guarantee brownout instability:

1. **Dropout Voltage Starvation ($V_{\text{dropout}} \approx 2.0\text{ V}$):**  
   Standard L298N boards use an old linear **`78M05`** regulator requiring at least:
   $$V_{\text{in, min}} = V_{\text{out}} + V_{\text{dropout}} \approx 5.0\text{ V} + 2.0\text{ V} = 7.0\text{ V}$$
   Although two fully charged 18650 cells start at `8.4V`, their nominal operating plateau is `7.2–7.4V`. Under a `~1.5–2.0A` motor acceleration pulse, pack + contact resistance ($\approx 0.35\ \Omega$) produces an immediate voltage sag of $\Delta V = I \cdot R \approx 0.6\text{–}0.7\text{ V}$, dragging the L298N input below `6.8V`—causing the `78M05` output to fall out of regulation (`< 4.5V`).
2. **Current & Thermal Limit (`500 mA` Max):**  
   The `78M05` is thermally constrained to `~500 mA` continuous. When an ESP32 Wi-Fi TX spike (`~350 mA`) overlaps with an SG90 servo movement (`~450 mA`) = **`~800+ mA`**, the regulator enters current/thermal foldback. The ESP32's onboard `AMS1117-3.3` LDO drops below `2.43V`, immediately triggering the hardware **Brownout Detector (`ESP_RST_BROWNOUT`)**.
3. **Motor Back-EMF Noise Injection:**  
   Brushed TT DC motors generate severe high-frequency commutation spikes across the L298N power plane. Sharing that unisolated linear regulator couples noise directly into the ESP32's 2.4 GHz Wi-Fi transceiver.

### 6.3 Comparing Power Architectures: Untethered Solutions vs. Bench USB Mode

During early indoor lab prototyping, powering the ESP32 via a laptop Micro-USB cable avoids `78M05` brownouts, **but a trailing USB cable is completely impractical for autonomous warehouse mobility** (cable weight and tension pull the lightweight 2WD chassis off-heading). Choose one of the untethered architectures below for production runs:

| Power Topology | How It Is Wired | Peak 5V Headroom | Mobility & Pros | Limitations / Notes |
| :--- | :--- | :---: | :--- | :--- |
| **1. Dedicated `5V 3A` Switching Buck Converter (`LM2596` / `MP1584EN`) *(Recommended)*** | Single `2S 18650` pack splits via `SW1` rocker switch to: (A) `L298N +12V`, and (B) `5V 3A Buck` → Breadboard `+5V` rail + `470µF 16V` cap → `ESP32 VIN` + `2× SG90`. Leave `L298N +5V` **NC**. | **`3,000 mA`** *(~92% eff., stays 5.00V down to 6.0V pack!)* | **100% Untethered**, single battery pack to charge, zero brownouts, `~2 hrs` runtime, costs `< $2`. | **Mandatory:** Calibrate adjustable buck trimpot to **`5.00V`** with a multimeter *before* attaching the ESP32! |
| **2. Dual-Battery Isolated Supply (`2S 18650` Motors + `5V Power Bank` Logic)** | `2S 18650` powers `L298N` exclusively. A compact `5V` USB power bank (or `1S 18650 + 5V Boost`) feeds ESP32 + Servos. Tie **Common GND** between both rails. | **`2,000–2,400 mA`** | **100% Untethered**, complete galvanic isolation from motor sag & EMI, zero multimeter adjustment needed. | Slightly heavier chassis; some power banks auto-sleep under `< 80 mA` load (ESP32 active Wi-Fi `~135 mA` usually keeps them awake). |
| **3. Bench USB-Tethered Dev Mode *(Lab Bring-Up Only)*** | Laptop Micro-USB powers `ESP32` + `HC-SR04 (3V3)`. `2S 18650` powers `L298N` motors. All `GND` tied together. **`VIN 5V` jumper REMOVED**. | `500–900 mA` *(USB host)* | Ideal for flashing firmware, running `hardware_diagnostics.ino`, and reading Serial Monitor (`115200`). | **Tethered only**—cable drag disturbs 2WD steering. Do not use for untethered floor missions. |

> [!CAUTION]
> **NEVER Dual-Power the ESP32 (`VIN 5V` + Micro-USB Simultaneously)!**  
> Always **unplug the removable orange `5V → ESP32 VIN` jumper** (or switch off `SW1` and disconnect the buck output) before plugging the Micro-USB cable into your PC. Most 38-pin CP2102 dev boards lack an ideal-diode OR-ing circuit—feeding `5V` into `VIN` while USB is attached can back-feed current into your laptop's USB controller and damage the board or host port.

### 6.4 Built-In Firmware Power-Hardening Invariants

Complementing the hardware rail design, [`slave_amr_controller.ino`](firmware/slave_amr_controller/slave_amr_controller.ino) enforces three software power protections:
- **Boot Sequencing:** Homes both SG90 servos (`90°` and `10°`) and detaches their PWM outputs *before* turning on the Wi-Fi radio, preventing boot-time current pile-up.
- **Idle Servo PWM Auto-Release (`SERVO_RELEASE_MS = 550 ms`):** Releases servo holding torque once a sweep or cargo push settles, cutting quiescent servo draw from `~120 mA` down to `~5 mA` and eliminating thermal hum.
- **Controlled Motor Duty Cycle (`PWM_DRIVE_SPEED = 85`, `PWM_PIVOT_SPEED = 92`):** Prevents unnecessary wheel spin and limits peak inductive battery sag in compact `1–2 m` arenas.

---

## 🧰 7. Hardware Bill of Materials (BOM) & Visual Component Gallery

### 7.1 Core Hardware Bill of Materials

| # | Component | Technical Specification | Qty | Architectural Role | Photo Ref |
| :-: | :--- | :--- | :-: | :--- | :---: |
| **01** | **ESP32 DevKit V1 (38-Pin, CP2102)** | Dual-Core 240 MHz, 4 MB Flash, 2.4 GHz Wi-Fi, Micro-USB | 1 | Edge MCU, Brooks Subsumption FSM & standalone Wi-Fi Soft-AP | [View](docs/components/01_esp32_38pin_cp2102.png) |
| **02** | **L298N Dual H-Bridge Module** | Dual Full-Bridge, 2A peak/channel, heatsunk IC (`+5V` left NC) | 1 | High-current differential PWM drive for Left & Right TT motors | [View](docs/components/02_l298n_motor_driver.png) |
| **03** | **2WD 2-Layer Wood Chassis Kit** | Dual laser-cut wood decks, 2× TT DC gearmotors, 65 mm wheels, caster | 1 | Lower deck houses electronics/batteries; flat upper deck carries `ArUco ID 42` | [View](docs/components/03_2wd_chassis_2layer_wood.png) |
| **04** | **HC-SR04 Ultrasonic (3.3V–5V)** | Wide-voltage `3.3V–5V` sonar (`2 cm – 400 cm`, direct 3.3V echo) | 1 | Layer 0 emergency reflex (`< 18 cm`) & Layer 1 radar distance probe | [View](docs/components/04_hc_sr04_ultrasonic_3v3_5v.png) |
| **05** | **HC-SR04 Mounting Bracket** | Black acrylic ultrasonic pan holder | 1 | Couples HC-SR04 transducer cleanly onto SG90 #1 pan horn | [View](docs/components/05_hc_sr04_holder_black.png) |
| **06** | **SG90 180° Micro Servo (9g)** | 4.8V–6.0V positional micro servo, `1.8 kg·cm` torque | 2 | `#1` Ultrasonic Radar Pan (`IO13`) + `#2` Cargo Ejector Arm (`IO14`) | [View](docs/components/06_sg90_micro_servo_180deg.png) |
| **07** | **EVE ICR18650 Li-Ion Cell** | `3.7V` nominal (`4.2V` full), `2550 mAh`, high-drain cylindrical cell | 2 | Wired in `2S` series (`7.4V` nominal / `8.4V` full) main energy store | [View](docs/components/07_eve_18650_2550mah_battery.png) |
| **08** | **18650 2-Slot Battery Holder** | Series-wired 2-cell 18650 sled with red/black leads | 1 | Secure mechanical mount & series interconnection for the `2S` pack | [View](docs/components/08_18650_battery_holder_2slot.png) |
| **09** | **GENPRO G86U2 Smart Charger** | 2-Slot CC/CV USB smart Li-Ion charger with LED status | 1 | Safe balanced off-board recharging for both 18650 cells | [View](docs/components/09_genpro_g86u2_18650_charger.png) |
| **10** | **400-Point Solderless Breadboard** | 30-column half-size breadboard with split `+`/`−` power rails | 1 | Central `+5V` distribution hub, Common GND star bus & cap mount | [View](docs/components/10_breadboard_400_points.png) |
| **11** | **Electrolytic Bulk Capacitor** | `470 µF`, `16V` polarized radial capacitor (`10×18 mm`) | 1 | Plugged across breadboard `+5V` / `GND` rail to absorb Wi-Fi & servo spikes | [View](docs/components/11_capacitor_470uf_16v.png) |
| **12** | **LM2596S DC-DC Buck Converter** | Adjustable switching step-down regulator, `3A` output (`~92%` eff.) | 1 | Dedicated untethered `5.00V` rail for ESP32 + both SG90 servos (eliminates `78M05` brownout) | [View](docs/components/12_lm2596s_buck_converter_3a.png) |
| **13** | **Rocker Power Switch (Red, ON–OFF)** | `SPDT` 2-position switch, `6A/250VAC` (`10A/125VAC`), 3-pin (`17×11.6 mm`) | 1 | Master inline power cut (`SW1`) on the `+7.4V` battery lead (use center + one outer pin) | [View](docs/components/13_rocker_switch_on_off_red.png) |

### 7.2 Essential Wiring & Lab Accessories

| Accessory | Specification | Purpose |
| :--- | :--- | :--- |
| **DuPont Jumper Wire Kit** | `M–M`, `M–F`, and `F–F` `20 cm` ribbon jumpers | Interconnects breadboard rails, ESP32 GPIOs, HC-SR04, servos, and L298N header. |
| **Micro-USB Data Cable** | Shielded USB-A to Micro-USB **data** cable *(not charge-only)* | Flashing ESP32 firmware & viewing `115200` baud diagnostic telemetry. |
| **Overhead Camera & Tripod** | Any Android/iOS phone running **DroidCam** (or USB webcam) | Streams `30 FPS` MJPEG overhead arena feed to `VisionEngine`. |
| **Printed ArUco Markers (Matte A4)** | [`software/assets/aruco_markers_printable_sheet.png`](software/assets/aruco_markers_printable_sheet.png) | Matte non-glare print of `Tag #42` (rover roof) and `Tag #0` (warehouse origin). |

### 7.3 Visual Component Gallery

<details open>
<summary><b>📸 Expand / Collapse Full Hardware Components Gallery (13 Verified Parts + Fiducials)</b></summary>
<br/>

<table width="100%">
  <tr>
    <td align="center" width="25%"><img src="docs/components/01_esp32_38pin_cp2102.png" width="190" alt="ESP32 38-Pin CP2102"/><br/><sub><b>01. ESP32 38-Pin (CP2102)</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/02_l298n_motor_driver.png" width="190" alt="L298N Dual H-Bridge"/><br/><sub><b>02. L298N Dual H-Bridge</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/03_2wd_chassis_2layer_wood.png" width="190" alt="2WD 2-Layer Wood Chassis"/><br/><sub><b>03. 2WD 2-Layer Wood Chassis</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/04_hc_sr04_ultrasonic_3v3_5v.png" width="190" alt="HC-SR04 3.3V-5V Ultrasonic"/><br/><sub><b>04. HC-SR04 (3.3V–5V)</b></sub></td>
  </tr>
  <tr>
    <td align="center" width="25%"><img src="docs/components/05_hc_sr04_holder_black.png" width="190" alt="HC-SR04 Holder"/><br/><sub><b>05. HC-SR04 Pan Bracket</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/06_sg90_micro_servo_180deg.png" width="190" alt="SG90 180 Degree Servo"/><br/><sub><b>06. 2× SG90 180° Servos</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/07_eve_18650_2550mah_battery.png" width="190" alt="EVE 18650 2550mAh Battery"/><br/><sub><b>07. 2× EVE 18650 (2550 mAh)</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/08_18650_battery_holder_2slot.png" width="190" alt="18650 2-Slot Battery Holder"/><br/><sub><b>08. 18650 2-Slot Holder</b></sub></td>
  </tr>
  <tr>
    <td align="center" width="25%"><img src="docs/components/09_genpro_g86u2_18650_charger.png" width="190" alt="GENPRO G86U2 Smart Charger"/><br/><sub><b>09. GENPRO G86U2 Charger</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/10_breadboard_400_points.png" width="190" alt="400-Point Breadboard"/><br/><sub><b>10. Breadboard (400-Point)</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/11_capacitor_470uf_16v.png" width="190" alt="470uF 16V Electrolytic Capacitor"/><br/><sub><b>11. 470µF 16V Bulk Cap</b></sub></td>
    <td align="center" width="25%"><img src="docs/components/12_lm2596s_buck_converter_3a.png" width="190" alt="LM2596S 3A DC-DC Buck Converter"/><br/><sub><b>12. LM2596S 3A Buck Converter</b></sub></td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="50%"><img src="docs/components/13_rocker_switch_on_off_red.png" width="210" alt="Red Rocker Power Switch ON-OFF"/><br/><sub><b>13. Master Power Rocker Switch (ON–OFF, 6A/10A)</b></sub></td>
    <td align="center" colspan="2" width="50%"><img src="software/assets/aruco_markers_printable_sheet.png" width="230" alt="ArUco Printable Markers"/><br/><sub><b>Printable ArUco Fiducial Sheet (ID 0 &amp; ID 42)</b></sub></td>
  </tr>
</table>

</details>

---

## 📁 8. Repository Structure

```text
Vision-Guided-Intralogistics-AMR/
├── docs/
│   ├── wiring_diagram.png                       # Full dual-rail electrical & breadboard schematic
│   └── components/                              # 13 verified hardware BOM photos (01..13)
├── firmware/
│   ├── slave_amr_controller/
│   │   └── slave_amr_controller.ino             # Production ESP32 Brooks Subsumption FSM (UDP :8888)
│   └── hardware_diagnostics/
│       └── hardware_diagnostics.ino             # Interactive serial bench test suite (115200 baud)
├── software/
│   ├── main.py                                  # Unified launcher (FastAPI + native desktop SCADA window)
│   ├── requirements.txt                         # Python dependencies (FastAPI, Uvicorn, OpenCV, NumPy)
│   ├── bays_config.json                         # Persisted warehouse docking bay coordinates
│   ├── camera_config.txt                        # Saved overhead camera URI (default: 192.168.4.2:4747)
│   ├── backend/
│   │   ├── server.py                            # FastAPI REST API, 30 Hz WebSocket & MJPEG gateway
│   │   ├── vision_engine.py                     # OpenCV ArUco tracker, CLAHE fallback & Anchor 0 transform
│   │   ├── wms_coordinator.py                   # Hysteresis pilot, symmetric obstacle detour & tour FSM
│   │   └── robot_comm.py                        # Non-blocking UDP client, keepalive & socket auto-heal
│   ├── frontend/
│   │   ├── index.html                           # SCADA Operations Console layout & accessible dialogs
│   │   ├── css/style.css                        # Industrial dark-mode instrumentation theme
│   │   └── js/
│   │       ├── app.js                           # WebSocket hydration, sonar gauge & tour stepper
│   │       ├── arena_canvas.js                  # 60 FPS HTML5 digital twin, drag-drop bays & obstacles
│   │       └── controls.js                      # 10 Hz deadman-safe WASD/D-Pad teleop & shortcuts
│   ├── assets/
│   │   ├── generate_aruco_tag.py                # Reproducible printable ArUco sheet generator
│   │   ├── aruco_markers_printable_sheet.png    # Ready-to-print A4 sheet (Tag #0 & Tag #42)
│   │   └── scada_operations_console.png         # SCADA UI preview screenshot
│   └── tests/
│       └── test_vision_amr.py                   # 15 unit & FastAPI integration regression tests
├── LICENSE                                      # MIT License
└── README.md
```

---

## 🚀 9. Quickstart & Verification

### Prerequisites

- **OS:** Windows 10/11, macOS, or Linux
- **Python:** `3.9` – `3.13`
- **Arduino IDE** (or `arduino-cli`) with:
  - Board package: **`esp32`** by Espressif Systems (`esp32:esp32:esp32`)
  - Library: **`ESP32Servo`** by Kevin Harrington / John K. Bennett

---

### Step 1: Bench Hardware Bring-Up *(Recommended First Run)*

> [!WARNING]
> Lift the rover so both wheels spin freely in the air, and **disconnect the orange `5V → ESP32 VIN` jumper** before plugging in Micro-USB!

1. Open [`firmware/hardware_diagnostics/hardware_diagnostics.ino`](firmware/hardware_diagnostics/hardware_diagnostics.ino) in Arduino IDE (`Board: ESP32 Dev Module`).
2. Upload and open **Serial Monitor at `115200` baud**.
3. Send `a` to run the full 6-part automated hardware check (or test subsystems individually: `u` ultrasonic, `r` radar servo, `c` cargo servo, `l`/`k` individual motors, `b` 3-second peak-load brownout stress test, `s` emergency stop).
4. If either wheel spins backward during the Forward test, swap its two motor wires on L298N `OUT1/OUT2` (Left) or `OUT3/OUT4` (Right).

---

### Step 2: Flash Production ESP32 Rover Firmware

1. Open [`firmware/slave_amr_controller/slave_amr_controller.ino`](firmware/slave_amr_controller/slave_amr_controller.ino).
2. **Wi-Fi Mode Selection:**
   - **Standalone Routerless Soft-AP *(Default: `CREATE_OWN_AP = true`)*:** The ESP32 creates its own isolated network **`Vision-AMR-Rover`** (Password: **`12345678`**, Rover IP: **`192.168.4.1`**). No router or internet needed.
   - **Existing Wi-Fi LAN *(Optional: `CREATE_OWN_AP = false`)*:** Fill in `WIFI_SSID` and `WIFI_PASSWORD`, upload, read the assigned IP from Serial Monitor, and set `AMR_ESP32_IP=<ROVER_IP>` on the PC before running the SCADA app.
3. Click **Upload**, unplug Micro-USB, then reconnect your calibrated `5.00V` buck jumper and turn on `SW1`.

---

### Step 3: Print & Mount ArUco Fiducial Markers

Print [`software/assets/aruco_markers_printable_sheet.png`](software/assets/aruco_markers_printable_sheet.png) on **matte A4 paper** (avoid glossy lamination to eliminate ceiling glare) and cut once down the center line, keeping a clean white border around each square:

- **`Tag #42` (Rover Marker):** Tape flat onto the **upper wood deck** of the 2-layer chassis, with the `FRONT ▲` arrow aligned to the ultrasonic radar nose.
- **`Tag #0` (Warehouse Origin):** Tape flat near a visible corner of the arena floor to lock all warehouse stations in world coordinates.

*(You can regenerate fresh markers anytime with `python software/assets/generate_aruco_tag.py`.)*

---

### Step 4: Install Dependencies, Verify Tests & Launch SCADA Station

1. Connect your **PC** and your **overhead DroidCam smartphone** to **`Vision-AMR-Rover`** (Password: `12345678`).
2. Install Python dependencies and run the full automated verification suite (`15/15` unit & FastAPI integration tests):

```bash
pip install -r software/requirements.txt
python -m unittest discover -s software/tests -v
```

3. Launch the SCADA Supervisory Console (pass your DroidCam stream URL or webcam index `0` once to persist it in `software/camera_config.txt`, or omit it to reuse the saved source):

```bash
# Default Soft-AP DroidCam URL (auto-saved to software/camera_config.txt)
python software/main.py http://192.168.4.2:4747/video

# Or use a local USB overhead webcam
python software/main.py 0

# Optional: override ESP32 IP when using Station Mode (LAN router)
# PowerShell: $env:AMR_ESP32_IP="192.168.1.50"; python software/main.py http://192.168.1.51:4747/video
# Bash/macOS: AMR_ESP32_IP=192.168.1.50 python software/main.py http://192.168.1.51:4747/video
```

> [!TIP]
> **No Camera or Rover Connected Yet?** Simply run `python software/main.py`—`VisionEngine` detects an unreachable camera non-blockingly and seamlessly boots into the **Arena Simulator** so you can explore the SCADA UI, drag bays, test right-click obstacle routing, and inspect WebSocket telemetry immediately.

---

## 🔬 10. Robotics Theory & Engineering Principles

| Robotics Concept | Theoretical Foundation | Concrete Implementation in This Repository |
| :--- | :--- | :--- |
| **Non-Holonomic Differential Drive** | Unicycle / Differential Kinematics $(v, \omega)$ | Hysteresis heading error controller (`> 22°` enter, `< 15°` exit) translating planar yaw error into discrete Left/Right L298N PWM vectors with pulse-and-settle anti-blur windows. |
| **Brooks' Subsumption Architecture** | Rodney A. Brooks (1986, 1990) | Four hardware-prioritized competence layers (`L0 Reflex Halt` > `L1 Radar Escape` > `L2 UDP Waypoint` > `L3 Terminal Delivery`) arbitrated in a zero-delay ESP32 FSM. |
| **2D Rigid-Body Ground Registration** | Planar Euclidean Transform $SE(2)$ | Floor fiducial `ArUco ID 0` defines world frame $(X_w, Y_w, \theta_0)$; all bay coordinates transform bidirectionally (`screen_to_world` / `world_to_screen`), surviving camera tripod bumps. |
| **Global + Local Sensor Fusion** | Hierarchical Multi-Modal Sensing | Onboard `HC-SR04` range telemetry projects local obstacles into the overhead camera's global arena frame (`_plan_detour_from_heading_unlocked`), enabling symmetric minimum-cost tangent bypasses. |
| **Embedded Real-Time Determinism** | Watchdogs, Rollover-Safe Timing & ISR Locking | Unsigned 32-bit `millis()` subtraction (immune to 49.7-day overflow), `esp_task_wdt` 8 s panic guard, `portMUX_TYPE` spinlocks on encoder ISRs, and zero dynamic heap allocation inside `loop()`. |

---

## 🤝 11. Contributing & License

Contributions, bug reports, and extensions (such as multi-rover fleet coordination with distinct ArUco IDs, optical encoder PID velocity loops on `GPIO 18/19`, or ROS 2 bridge adapters) are warmly welcome! Open an issue or submit a pull request.

<div align="center">
  <br/>
  <sub>Released under the <a href="LICENSE"><b>MIT License</b></a> · Engineered by the <b>Vision-Guided-Intralogistics-AMR</b> Team.</sub>
</div>
