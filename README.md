# Cyber-AMR: Distributed Vision-Guided Autonomous Mobile Robot for Smart Intralogistics
### CSE435 - Robotics (Elective 4) | Dr. Elshaimaa Nabil Nada
**Team Name: Cyber-AMR Team**

---

## 🌟 Executive Summary & Concept Overview

**Cyber-AMR** is an enterprise-grade, distributed cyber-physical Autonomous Mobile Robot (AMR) designed for modern tape-free warehouse intralogistics and automated parcel dispatching.

Instead of relying on fragile floor-taped lines (which peel and wear) or prohibitive multi-thousand-dollar onboard LiDAR systems, **Cyber-AMR** decouples navigation into an asymmetric, distributed **Master-Slave Architecture**:

```
+-----------------------------------------------------------------------------------+
|                           MASTER SUPERVISORY NODE (PC)                           |
|  [Overhead Camera] ---> [OpenCV ArUco Engine] ---> [WMS Dashboard / Vector Path] |
+------------------------------------------+----------------------------------------+
                                           |  Wireless 2.4 GHz Wi-Fi UDP (Port 8888)
                                           v
+-----------------------------------------------------------------------------------+
|                             SLAVE MOBILE ROVER (AMR)                             |
|  [ESP32 Wi-Fi] ---> [Subsumption Arbiter] ---> [L298N Motors & Wheel Encoders]    |
|                       ^                  |                                        |
|  [Ultrasonic Radar] --+ (Layer 0 Override) ---> [Servo Cargo Ejector Arm]         |
+-----------------------------------------------------------------------------------+
```

1. **The Global Master ("Eye-in-the-Sky"):** A standard overhead camera streams a top-down view of the arena to a Python/OpenCV workstation. By detecting an ArUco fiducial tag (ID: 42) mounted on the rover's roof, it tracks the robot's real-time position $(X, Y)$ and orientation ($\theta$) with sub-centimeter accuracy. An interactive Warehouse Management System (WMS) GUI allows operators to assign target bays with a single click.
2. **The Local Slave (Mobile Rover):** An ESP32 dual-core 32-bit microcontroller running at 240 MHz controls the differential drive rover while enforcing **Rodney Brooks’ Subsumption Architecture**. If an unexpected obstacle crosses within 15 cm, the rover's on-board **Layer 0 safety reflex** instantly halts the motors, completely overriding the central computer's commands until clearance is restored.
3. **Active Mechanical Payloads:** An articulated pan-servo sweeps the acoustic transducer across 180° for active corridor evaluation, while a secondary servo executes autonomous cargo ejection upon docking.

---

## 📁 Repository Structure

```
Cyber-AMR/
├── README.md                           # System overview & quickstart guide
├── deliverables/                       # Official course submission deliverables
│   ├── Task1_Submission.md             # Formal Task 1 proposal (Markdown)
│   └── Task1_Cyber_AMR_Submission.docx # Ready-to-upload official Word document
├── docs/                               # Detailed engineering specifications
│   ├── project_master_guide_ar.md      # Comprehensive Arabic guide & synthesis matrix
│   ├── system_architecture.md          # Theoretical dataflow & Mermaid state diagrams
│   ├── hardware_and_wiring.md          # BOM, pinouts, and zero-failure electrical invariants
│   └── subsumption_behavior_model.md   # Mathematical breakdown of behavioral layers
├── firmware/                           # Embedded microcontroller source code
│   └── slave_amr_controller/
│       └── slave_amr_controller.ino    # Production-ready ESP32 Wi-Fi UDP firmware
└── software/                           # Clean Architecture WMS Platform
    ├── main.py                         # Master Entrypoint (starts FastAPI & launches browser)
    ├── backend/                        # Backend Domain & Vision Layer
    │   ├── robot_comm.py               # Thread-safe UDP client/server (ESP32 telemetry 10Hz)
    │   ├── vision_engine.py            # ArUco Vision (Rover ID:42, Ground Anchor ID:0)
    │   ├── wms_coordinator.py          # Navigation FSM, Station persistence & World transforms
    │   └── server.py                   # FastAPI REST API, WebSocket (30Hz) & MJPEG stream
    ├── frontend/                       # Modern SCADA Web Dashboard (HTML5 / Vanilla CSS / JS)
    │   ├── index.html                  # Cyberpunk dark mode SCADA layout
    │   ├── css/style.css               # Glassmorphism tokens & responsive grid
    │   └── js/                         # Canvas HUD, tactile controls & WebSocket sync
    ├── requirements.txt                # Python dependencies (FastAPI, OpenCV, Uvicorn, etc.)
    └── assets/                         # Vision marker generators & assets
        ├── generate_aruco_tag.py       # Generates markers (ID: 42 for Rover, ID: 0 for Ground)
        ├── aruco_marker_42.png         # Rover chassis roof tag
        └── aruco_marker_0.png          # Warehouse floor origin anchor tag
```

---

## 🚀 Quickstart Guide

### 1. Hardware Requirements & Assembly
- Refer to [hardware_and_wiring.md](docs/hardware_and_wiring.md) for the complete Bill of Materials (BOM) in Egyptian Pounds, electrical wiring schematics, and common-ground invariants.

### 2. Microcontroller Firmware Setup (ESP32)
1. In the Arduino IDE, ensure the **ESP32 board package** is installed (`esp32` by Espressif Systems).
2. Install the **ESP32Servo** library from Library Manager.
3. Open [slave_amr_controller.ino](firmware/slave_amr_controller/slave_amr_controller.ino).
4. Select board: `ESP32 Dev Module` and select the target USB COM port.
5. Upload the sketch.
6. The ESP32 will broadcast its own private Wi-Fi network: **`Cyber-AMR-Rover`** (Password: `12345678`).

### 3. Master Vision Station Setup (PC / Laptop)
1. Install Python 3.9+ on your computer.
2. Connect your laptop's Wi-Fi to: **`Cyber-AMR-Rover`** (Password: `12345678`).
3. Open terminal in `software/` directory and install dependencies:
   ```bash
   pip install -r requirements.txt
   ```
4. Generate and print the ArUco markers:
   ```bash
   python assets/generate_aruco_tag.py
   ```
   *(Print `aruco_marker_42.png` for the rover roof, and `aruco_marker_0.png` placed flat on the floor as world origin).*
5. Run the Cyber-AMR WMS Station:
   ```bash
   python main.py
   ```
   *(Automatically opens your browser at `http://127.0.0.1:8000` with high-density SCADA telemetry, live camera feed, drag-and-drop bay layout, and real-time Sonar obstacle radar).*

---

## 🎓 Academic Alignment (CSE435 Course Syllabus)

| Lecture Topic | Syllabus Reference | Implementation in Cyber-AMR |
| :--- | :--- | :--- |
| **Sense-Plan-Act Loop** | Lecture 3, Slide 2 | Closed-loop cycle: Global & Local Sensing $\rightarrow$ Waypoint Planning $\rightarrow$ PWM Motor / Servo Actuation. |
| **Local vs. Global Sensors** | Lecture 3, Slide 12 | Overhead Camera (Global Coordinate Frame) vs. Ultrasonic & Optical Encoders (Local Body Frame). |
| **Distributed Processing** | Lecture 2, Slides 23–24 | Master Workstation (heavy vision / route planning) paired with Slave Edge Controller (real-time motor reflexes). |
| **Subsumption Architecture** | Lecture 2, Slide 21 | Layer 0 (Reflexive brake) $\rightarrow$ Layer 1 (Radar scan) $\rightarrow$ Layer 2 (Waypoint follow) $\rightarrow$ Layer 3 (Dock & eject). |
| **Shaft Encoders & Odometry** | Lecture 3, Slides 17–24 | Optical incremental slotted disks measuring incremental wheel ticks for speed and odometry feedback. |
