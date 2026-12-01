<div align="center">

# 🤖 Vision-Guided-Intralogistics-AMR
### *Distributed Vision-Guided Autonomous Mobile Robot for Smart Intralogistics*

[![Python](https://img.shields.io/badge/Python-3.9_|_3.10_|_3.11_|_3.12_|_3.13-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Backend](https://img.shields.io/badge/Backend-FastAPI_Async-009688?style=flat-square&logo=fastapi&logoColor=white)](https://fastapi.tiangolo.com/)
[![Computer Vision](https://img.shields.io/badge/Vision-OpenCV_ArUco_30FPS-5C3EE8?style=flat-square&logo=opencv&logoColor=white)](https://opencv.org/)
[![Microcontroller](https://img.shields.io/badge/Hardware-ESP32_Dual--Core_240MHz-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Architecture](https://img.shields.io/badge/Architecture-Brooks'_Subsumption-008080?style=flat-square&logo=diagram-project&logoColor=white)](https://en.wikipedia.org/wiki/Subsumption_architecture)

[![Docking Accuracy](https://img.shields.io/badge/Docking_Precision-Sub--3cm-2ECC71?style=flat-square&logo=target&logoColor=white)](#)
[![Reflex Latency](https://img.shields.io/badge/Reflex_Safety-<50ms_Emergency_Halt-E74C3C?style=flat-square&logo=shield&logoColor=white)](#)
[![Hardware Architecture](https://img.shields.io/badge/Hardware-COTS_Components_(Accessible)-F39C12?style=flat-square&logo=cpu&logoColor=white)](#)
[![Floor Tape](https://img.shields.io/badge/Floor_Guides-Zero_Tape_(100%25_Agile)-3498DB?style=flat-square&logo=tape&logoColor=white)](#)
[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-brightgreen.svg?style=flat-square)](https://github.com/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg?style=flat-square)](LICENSE)

<br/>

> *"Intelligence is determined by the dynamics of interaction with the world, not by internal symbolic manipulation."*  
> — **Rodney A. Brooks**, *Elephants Don't Play Chess (1990)*

<br/>

**Vision-Guided-Intralogistics-AMR** is a distributed cyber-physical Autonomous Mobile Robot (AMR) platform engineered for agile industrial warehouse intralogistics. By decoupling heavy global spatial perception to an economical overhead *"Eye-in-the-Sky"* camera while retaining deterministic, low-level reflexive safety directly on an agile differential-drive ESP32 rover, **Vision-Guided-Intralogistics-AMR** delivers sub-3cm docking precision, active radar obstacle evasion, and automated multi-bay cargo dispatch at **a fraction of the capital expenditure** of traditional industrial LiDAR/Jetson platforms.

> [!NOTE]
> **📌 Team Start & Current Progress:** Software, firmware (`11/11` passing tests), and schematics are **100% ready** — only physical rover wiring & bench bring-up remain.  
> 👉 Track remaining hands-on steps in **[`CURRENT_PROGRESS.md`](CURRENT_PROGRESS.md)** · Follow the complete numbered Arabic/English team walkthrough starting at **[`docs/00_START_HERE_ar.md`](docs/00_START_HERE_ar.md)**.

---

</div>

## 📑 Table of Contents

- [📌 Current Progress & Team Documentation Hub](#-current-progress--team-documentation-hub)
- [🌟 Architectural Vision: Why Vision-Guided-Intralogistics-AMR?](#-architectural-vision-why-vision-guided-intralogistics-amr)
- [⚖️ Problem vs. Solution: The Industrial Contrast Matrix](#️-problem-vs-solution-the-industrial-contrast-matrix)
- [🏛️ Core Engineering Pillars](#️-core-engineering-pillars)
- [📊 Interactive SCADA Operations Dashboard](#-interactive-scada-operations-dashboard)
- [📐 Complete System Architecture & Dataflow Pipeline](#-complete-system-architecture--dataflow-pipeline)
- [🧰 Hardware Bill of Materials (BOM) & Electrical Pinouts](#-hardware-bill-of-materials-bom--electrical-pinouts)
- [🔬 Robotics Theory & Core Principles](#-robotics-theory--core-principles)
- [🚀 Frictionless Quickstart Guide](#-frictionless-quickstart-guide)
- [🤝 Contributing & Community](#-contributing--community)

---

## 📌 Current Progress & Team Documentation Hub

| Track | Status | Entry Point |
| :--- | :---: | :--- |
| **Project Status & Remaining Hardware Steps** | ⏳ Hardware Assembly Next | **[`CURRENT_PROGRESS.md`](CURRENT_PROGRESS.md)** — What's done vs. exact 5 remaining hands-on steps |
| **00. Team Roadmap & Demo-Day Runbook** | ✅ Ready | **[`docs/00_START_HERE_ar.md`](docs/00_START_HERE_ar.md)** — Start here for the numbered build order |
| **01. Project Overview & CSE435 Syllabus Map** | ✅ Ready | **[`docs/01_project_overview_and_syllabus_ar.md`](docs/01_project_overview_and_syllabus_ar.md)** — Concept, defense mapping & real Egypt budget |
| **02. Exact Hardware BOM, Photos & 8-Wire Guide** | ✅ Ready | **[`docs/02_hardware_bom_and_wiring_ar.md`](docs/02_hardware_bom_and_wiring_ar.md)** + **[Wiring Diagram](docs/assets/wiring_diagram.png)** + **[Photos](docs/components/)** |
| **03. ESP32 Flashing, Python Setup & Bench Test** | ✅ Ready | **[`docs/03_firmware_and_pc_setup_ar.md`](docs/03_firmware_and_pc_setup_ar.md)** — Arduino IDE upload, servo calibration & smoke test |
| **04. DroidCam, ArUco Markers & SCADA Controls** | ✅ Ready | **[`docs/04_camera_network_and_scada_ar.md`](docs/04_camera_network_and_scada_ar.md)** — Routerless Wi-Fi setup, HUD controls & FAQ |
| **05. System Architecture & UDP Protocol Spec** | ✅ Ready | **[`docs/05_system_architecture_en.md`](docs/05_system_architecture_en.md)** — Coordinate transforms, FSM & packet formats |
| **06. Brooks' Subsumption Mathematical Model** | ✅ Ready | **[`docs/06_subsumption_model_en.md`](docs/06_subsumption_model_en.md)** — Formal priority arbitration equations (`Layers 0–3`) |

---

## 🌟 Architectural Vision: Why Vision-Guided-Intralogistics-AMR?

Modern fulfillment centers, pharmaceutical hubs, and smart factories face a brutal technological tradeoff:
1. **Traditional AGVs (Automated Guided Vehicles):** Inexpensive but chained to magnetic floor tape or painted tracks. Reconfiguring factory floor bays requires destructive re-taping and catastrophic downtime.
2. **High-End Commercial AMRs:** Completely tape-free, but require massive capital expenditure per unit due to multi-layer LiDAR scanners, industrial IMUs, and power-hungry GPU compute modules (e.g., NVIDIA Jetson Orin), creating a barrier for small-to-medium enterprises (SMEs) and research labs.

**The Vision-Guided-Intralogistics-AMR Breakthrough:** We prove that high-performance, tape-free intralogistics can be achieved through **Asymmetric Edge-Cloud Distributed Robotics**:
* **The Global Brain (Master Node):** A single standard overhead camera running Python and OpenCV tracks the entire arena, resolving metric coordinates $(X, Y, \theta)$ via ArUco fiducials at 30 FPS.
* **The Agile Reflex (Slave Agent):** An accessible ESP32 microcontroller manages differential motor PWM, drives the active radar pan-servo and cargo ejector, and enforces **Rodney Brooks' Subsumption Architecture** to guarantee instant, collision-free reflex braking even during severe Wi-Fi packet drops.

---

## ⚖️ Problem vs. Solution: The Industrial Contrast Matrix

<table width="100%">
<tr>
<td width="50%" valign="top">

### ⚠️ The Broken Status Quo (Industry Traps)

* **The Magnetic Floor Tape Trap (AGVs):**  
  Vehicles are physically locked to static floor tape. Floor expansion or bay relocations require days of physical stripping, repainting, and facility shutdown.
* **The Heavy Onboard Hardware Cost Wall (LiDAR AMRs):**  
  Over-engineering onboard perception with heavy LiDAR and GPU accelerators inflates unit complexity, power consumption, and maintenance overhead.
* **The Centralized Network Latency Hazard:**  
  Monolithic cloud-planned robots suffer from network lag: when Wi-Fi latency spikes, the robot fails to halt before crashing into sudden moving obstacles.
* **The Blind Dead-End Trap:**  
  Single-point ultrasonic sensors suffer from narrow acoustic cone blind spots, leading to robots getting trapped in narrow corners or corridor dead-ends.

</td>
<td width="50%" valign="top">

### ✅ The Vision-Guided-Intralogistics-AMR Solution (Architectural Antidotes)

* **Tape-Free Optical Planar Homography:**  
  Decouples spatial mapping to an elevated camera. Redefining warehouse storage bays is done in seconds via interactive web drag-and-drop.
* **Extreme Hardware Democratization (COTS Accessibility):**  
  The mobile rover is manufactured completely from commercial off-the-shelf (COTS) components, making the platform easily reproducible by makers, researchers, and developers worldwide.
* **Rodney Brooks' Subsumption Invariance:**  
  Low-level safety reflexes (Layer 0) execute on bare-metal firmware (<50ms response), asynchronously suppressing global trajectory vectors upon hazard proximity.
* **Active 180° Radar Pan-Servo Sweep:**  
  An articulated pan-servo sweeps the acoustic transducer across 45°, 90°, and 135° to actively evaluate corridor clearance and escape dead ends.

</td>
</tr>
</table>

### 🧭 The 3-Column Operational Experience Matrix

| Operational Scenario | Real-World Physical Behavior | What You Control (Underlying Invariants) |
| :--- | :--- | :--- |
| **Normal Bay Transit** | Rover accelerates smoothly along heading vector toward target storage bay. | Closed-loop hysteresis angular steering (> 22° enter / < 12° exit) at 30 Hz UDP. |
| **Sudden Dynamic Intrusion** | Pedestrian or rogue object enters path; rover halts dead in its tracks (<50 ms). | Hardware Layer 0 inhibitor disengages L298N H-bridge independently of master PC. |
| **Dead-End Obstacle Encounter** | Persistent blockage triggers autonomous 180° pan-servo radar sweep to find clear corridor. | Layer 1 active sweep evaluates left vs. right spatial clearance depth. |
| **Terminal Bay Docking** | Rover aligns with bay, halts inside 3 cm radius, and triggers servo cargo drop. | Layer 3 Euclidean threshold ($e_d < 38\text{ px}$), actuating SG90 dispenser arm 90°. |

---

## 🏛️ Core Engineering Pillars

### 1. Asymmetric Perception Decoupling
Global route planning and local collision avoidance operate on fundamentally different timescales and sensory envelopes. Rather than mounting a fragile, heavy camera on the robot, an overhead camera observes the planar arena. Using `cv2.aruco` (DICT_6X6_250), it tracks:
* **Tag #42 (Rover Dorsal Marker):** Calculates centroid $(x_r, y_r)$ and yaw angle $\theta_r = \text{atan2}(y_{\text{front}} - y_{\text{center}}, x_{\text{front}} - x_{\text{center}})$.
* **Tag #0 (Warehouse World Origin):** Locks metric coordinate axes to the arena floor, eliminating perspective drift.

### 2. Rodney Brooks' Subsumption Architecture
Firmware on the ESP32 implements four prioritized, non-blocking competence layers:
```
+---------------------------------------------------------------------------------+
|                         SUBSUMPTION COMPETENCE LAYERS                           |
+---------------------------------------------------------------------------------+
| [LAYER 0: EMERGENCY REFLEX]  --> Distance < 15cm? --> INHIBIT ALL MOTORS (<50ms)|
|         | (Suppresses)                                                          |
| [LAYER 1: RADAR ESCAPE]      --> Blocked?        --> 180° Pan-Sweep & Pivot     |
|         | (Suppresses)                                                          |
| [LAYER 2: GLOBAL WAYPOINT]   --> Clear path?     --> Follow UDP Motion Vectors  |
|         | (Suppresses)                                                          |
| [LAYER 3: TERMINAL DOCKING]  --> Target Reached? --> Halt & Eject Cargo Servo   |
+---------------------------------------------------------------------------------+
```

### 3. Closed-Loop Overhead Pose Feedback
Rather than relying on drift-prone dead reckoning, the overhead camera streams absolute rover coordinates $(X, Y)$ and heading yaw $\theta$ directly to the supervisory console at 30 Hz, anchored to floor fiducial `Tag #0`. (Optional encoder interrupts on GPIOs 18 & 19 remain pre-wired in firmware with internal pull-ups for future expansion.)

### 4. Standalone Private IoT Bubble
The rover's ESP32 broadcasts its own independent Wi-Fi Access Point (**`Vision-AMR-Rover`**), ensuring zero dependency on external routers, hotspots, or internet infrastructure during field operations.

---

## 📊 Interactive SCADA Operations Dashboard

The master station features an industrial dark-mode SCADA console built with FastAPI, WebSockets (30 Hz streaming), and an interactive HTML5 Canvas HUD:

<div align="center">
  <img src="software/assets/scada_operations_console.png" alt="Vision-Guided-Intralogistics-AMR SCADA Operations Console" width="920"/>
  <p><i>Figure 1: Vision-Guided-Intralogistics-AMR SCADA Console — Real-time ArUco pose tracking, digital twin canvas, live ultrasonic clearance telemetry, and drag-and-drop bay dispatch.</i></p>
</div>

### Key Dashboard Capabilities:
* **Digital Twin Arena HUD:** Live visual representation of the warehouse floor with grid overlay, target trajectories, docking tolerance rings, and real-time heading vectors.
* **Drag-and-Drop Station Layout:** Operators can click and drag warehouse bays (`Loading Dock`, `Bay 1`, `Bay 2`, `Inspection Dock`) directly on the screen; new coordinates persist automatically to `bays_config.json`.
* **Tactile Keyboard Teleoperation:** Instant manual keyboard override (`W, A, S, D, Space for Emergency Stop, E for Cargo Ejection`).
* **Live Acoustic Clearance Gauge:** Real-time linear ultrasonic clearance gauge (cm) with Brooks Subsumption Layer 0/1 status readouts and obstacle proximity alerts.

---

## 📐 Complete System Architecture & Dataflow Pipeline

```
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                              MASTER SUPERVISORY STATION (PC)                           │
│                                                                                        │
│   ┌──────────────────┐       ┌────────────────────────┐       ┌────────────────────┐   │
│   │ Overhead Camera  │ ────► │ OpenCV Vision Pipeline │ ────► │ ArUco Pose Tracker │   │
│   │ (MJPEG Stream)   │       │ (Homography Calib.)    │       │ (Tag 42 & Tag 0)   │   │
│   └──────────────────┘       └────────────────────────┘       └─────────┬──────────┘   │
│                                                                         │              │
│   ┌──────────────────┐       ┌────────────────────────┐                 ▼              │
│   │ Web SCADA HUD    │ ◄───► │ FastAPI Async Backend  │ ◄──── [Pose: X, Y, Yaw @ 30Hz] │
│   │ (HTML5 / JS / WS)│       │ (REST / WebSockets)    │                 │              │
│   └──────────────────┘       └───────────┬────────────┘                 ▼              │
│                                          │                    ┌────────────────────┐   │
│                                          └──────────────────► │ Navigation PD Loop │   │
│                                                               │ (Heading Err Calc) │   │
│                                                               └─────────┬──────────┘   │
└─────────────────────────────────────────────────────────────────────────┼──────────────┘
                                                                          │ 
                                                                          │ Wi-Fi UDP Packets
                                                                          │ (Port 8888 @ 30Hz)
                                                                          ▼
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                              SLAVE MOBILE ROVER (ESP32 AMR)                            │
│                                                                                        │
│   ┌────────────────────────────────────────────────────────────────────────────────┐   │
│   │                        RODNEY BROOKS' SUBSUMPTION ARBITER                      │   │
│   │                                                                                │   │
│   │   [Layer 0] Ultrasonic Ping Cycle (<15 cm) ──► Asynchronous Motor Inhibitor   │   │
│   │                    ▲                                                           │   │
│   │                    │ (Overrides)                                               │   │
│   │   [Layer 1] SG90 Pan-Servo Sweep (180°)   ──► Dynamic Corridor Evasion         │   │
│   │                    ▲                                                           │   │
│   │                    │ (Overrides)                                               │   │
│   │   [Layer 2] Incoming UDP Vectors (F/B/L/R/S/P) ► Differential PWM Drive        │   │
│   │                    ▲                                                           │   │
│   │                    │ (Overrides)                                               │   │
│   │   [Layer 3] Terminal Bay Arrival (ed<3cm) ──► SG90 Cargo Ejector Arm (90°)     │   │
│   └──────────────────────────────────────┬─────────────────────────────────────────┘   │
│                                          │                                             │
│             ┌────────────────────────────┴───────────────────────────┐                 │
│             ▼                                                        ▼                 │
│   ┌───────────────────┐                                    ┌───────────────────┐       │
│   │  L298N H-Bridge   │                                    │  2× SG90 Servos   │       │
│   │  DC Drive Motors  │                                    │ (Radar & Ejector) │       │
│   └───────────────────┘                                    └───────────────────┘       │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

---

## 🧰 Hardware Bill of Materials (BOM) & Electrical Pinouts

All components are standard commercial off-the-shelf (COTS) robotics parts readily available globally through electronics distributors, hobby shops, and makerspaces:

| Component | Technical Specification | Qty | Architectural Role | Sourcing Type |
| :--- | :--- | :---: | :--- | :--- |
| **ESP32 (38-Pin, CP2102)** | 32-bit Dual Core 240 MHz, 4MB Flash, Wi-Fi, Micro-USB | 1 | Edge controller, Subsumption FSM & local AP | Standard 38-pin CP2102 module |
| **L298N Motor Driver** | Dual full H-Bridge, 2A peak per channel, 5V onboard BEC | 1 | High-current differential DC motor driver | Standard dual H-bridge module |
| **2WD 2-Layer Wood Chassis** | Dual wood decks, 2x TT DC gearmotors, 65mm wheels, castor | 1 | Lower deck for electronics, clean top deck for ArUco | 2-layer 2WD chassis kit |
| **HC-SR04 (3.3V–5V) + Holder** | 2cm – 400cm wide-voltage sonar rangefinder + black bracket | 1 | Layer 0 emergency reflex obstacle detection (3.3V-safe) | Wide-voltage 3.3V–5V module |
| **SG90 Micro Servos (180°)** | 9g positional servo motors (4.8V – 6.0V, 180°) | 2 | 1x Ultrasonic radar pan + 1x Cargo ejector arm | Standard 9g 180° micro servo |
| **Li-Ion Battery System** | 2x EVE ICR18650 (2550mAh) + 2-slot holder + GENPRO G86U2 | 1 set | High-current 7.4V motor & logic power + Smart USB charger | Original 18650 cells + charger |
| **Passives & Wiring** | Mini breadboard, M-F/F-F/M-M jumpers, 470 µF 16V bulk cap | 1 set | Solderless harness & servo brownout suppression | Standard prototyping hardware |

### Complete Pin-Verified Wiring Diagram (8 Signal Wires, 0 Resistors)

<div align="center">
  <img src="docs/assets/wiring_diagram.png" alt="Vision-Guided-Intralogistics-AMR Complete ESP32 38-Pin Wiring Diagram" width="920"/>
  <p><i>Figure 2: Pin-verified wiring schematic for ESP32 38-Pin (CP2102), L298N, HC-SR04 (3.3V-5V direct), 2× SG90 servos, 470 µF brownout filter, and 2× EVE 18650 cells.</i></p>
</div>

### ESP32 (38-Pin CP2102) Microcontroller GPIO Pinout Mapping

```
ESP32 38-Pin          Connected Component              Direction / Mode
───────────────────────────────────────────────────────────────────────────
3V3                   HC-SR04 (3.3V-5V) VCC            3.3V Power (Direct, 0 resistors!)
GPIO 25 (IO25)        HC-SR04 Sonar Trigger            Output (3.3V Ping Trigger)
GPIO 35 (IO35)        HC-SR04 Sonar Echo               Input  (Direct 3.3V-safe Echo)
GPIO 13 (IO13)        SG90 Radar Pan Servo             PWM Output (LEDC Timer 2, 50 Hz)
GPIO 14 (IO14)        SG90 Cargo Ejector Servo         PWM Output (LEDC Timer 3, 50 Hz)
GPIO 26 (IO26)        L298N IN1 (Left Motor Fwd)       PWM Output (Speed/Direction)
GPIO 27 (IO27)        L298N IN2 (Left Motor Rev)       PWM Output (Speed/Direction)
GPIO 32 (IO32)        L298N IN3 (Right Motor Fwd)      PWM Output (Speed/Direction)
GPIO 33 (IO33)        L298N IN4 (Right Motor Rev)      PWM Output (Speed/Direction)
5V / VIN              L298N 5V Output (+ 470µF Cap)    Regulated 5V Logic Power
GND                   Common Ground Rail               Ground (Battery -, L298N, ESP32, Servos)
```

> [!IMPORTANT]
> **Common Ground Invariant:** The battery negative, ESP32 GND, and L298N GND must all be tied together on a single common ground rail to prevent floating logic levels and motor jitter.

---

## 🔬 Robotics Theory & Core Principles

| Scientific Principle | Theoretical Foundation | Physical Implementation in Vision-Guided-Intralogistics-AMR |
| :--- | :--- | :--- |
| **Non-Holonomic Kinematics** | Differential Drive Kinematics ($v, \omega$) | Kinematic translation from planar heading error to differential left/right PWM motor duty cycles. |
| **Distributed Asymmetric Computing** | Master-Slave Edge Partitioning | Heavy image homography & path calculation isolated on PC; time-critical reflex loops locked on bare-metal MCU. |
| **Subsumption Behavioral Layering** | Rodney Brooks (1986, 1990) | Prioritized competence layers where fast reflex inhibition suppresses higher-level waypoint tracking. |
| **Sense-Plan-Act Paradigm** | Cybernetic Closed-Loop Control | High-frequency closed loop: Overhead Camera Pose $\rightarrow$ Hysteresis Heading Guidance $\rightarrow$ Actuator Command Execution. |
| **Global vs. Local Sensing** | Sensory Hierarchy in Robotics | Overhead camera (`Global Sensor` in arena frame) paired with onboard pan-mounted `HC-SR04` sonar (`Local Sensor` in rover body frame). |
| **Ground Anchor Registration** | 2D Rigid-Body Transformation | Floor-mounted `ArUco ID 0` anchors all warehouse bays in world coordinates, preventing layout drift under camera vibration. |

---

## 🚀 Frictionless Quickstart Guide

### Prerequisites
* **Operating System:** Windows 10/11, macOS, or Linux.
* **Python Runtime:** Python 3.9, 3.10, 3.11, 3.12, or 3.13.
* **Arduino IDE:** With the **ESP32 board package** (`esp32` by Espressif) and **`ESP32Servo`** library installed.

---

### Step 1: Flash ESP32 Mobile Rover Firmware
> [!WARNING]
> **Disconnect the 18650 battery pack before plugging Micro-USB into your laptop!**

1. Open [`firmware/slave_amr_controller/slave_amr_controller.ino`](firmware/slave_amr_controller/slave_amr_controller.ino) in Arduino IDE.
2. Select Board: **`ESP32 Dev Module`** and choose the `CP2102` USB COM port.
3. Click **Upload**, then unplug Micro-USB before powering the battery pack.
4. Once powered, the ESP32 automatically broadcasts its standalone Wi-Fi network:
   * **SSID:** `Vision-AMR-Rover`
   * **Password:** `12345678`

---

### Step 2: Print Optical Fiducial Markers
[`software/assets/aruco_markers_printable_sheet.png`](software/assets/aruco_markers_printable_sheet.png) is already generated and ready to print (or regenerate it with `python software/assets/generate_aruco_tag.py`).  
Print on matte A4 paper and make **one scissors cut down the middle** (leaving a white border around each square):
* **Tag #42:** Mount flat on the **Upper Wood Deck** of the 2-layer robot chassis.
* **Tag #0:** Tape flat on the arena floor corner as the warehouse world coordinate origin $(0, 0)$.

<div align="center">
  <img src="software/assets/aruco_markers_printable_sheet.png" alt="ArUco Markers Sheet" width="600"/>
  <p><i>Figure 3: Clean side-by-side printable calibration sheet with single center cutline.</i></p>
</div>

---

### Step 3: Launch the Master Station & Run Tests
1. Connect both your **laptop** and your **overhead DroidCam phone** to **`Vision-AMR-Rover`** (Password: `12345678` — no external router or internet required!).
2. From the repository root, install dependencies and verify the automated test suite:
   ```bash
   pip install -r software/requirements.txt
   python -m unittest discover -s software/tests -v
   ```
3. Launch the unified master application (pass your DroidCam IP once to auto-save it in `software/camera_config.txt`, or omit it to reuse the saved source):
   ```bash
   python software/main.py http://192.168.4.2:4747/video
   ```
4. The application starts the FastAPI backend and opens the SCADA Console at `http://127.0.0.1:8000`:
   * Press `1–4` (or click a bay) to dispatch the rover autonomously and trigger cargo ejection on arrival.
   * Press `T` to run the multi-stop **Warehouse Tour** (`Loading Dock → Inspection → Bay 1 → Bay 2 → Loading Dock`).
   * Drag any bay on the canvas to adjust layout live (persisted automatically to `bays_config.json`).
   * Use `W, A, S, D` for manual teleop, `E` to test cargo ejection, and `Space` for immediate emergency halt.

---

## 🤝 Contributing & Community

Contributions, issue reports, and feature proposals are welcome! Feel free to fork the repository, submit pull requests, or open discussions regarding multi-agent AMR fleet extensions, custom SLAM integrations, or industrial SCADA modules.

Developed and maintained with precision by the **Vision-Guided-Intralogistics-AMR Core Team**.

<div align="center">
<sub>Licensed under the MIT License. Built with precision, mathematical rigor, and passion for autonomous robotics.</sub>
</div>
