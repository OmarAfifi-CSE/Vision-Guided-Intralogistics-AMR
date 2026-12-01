> ⬅️ Previous: [Camera, Network & SCADA (04)](04_camera_network_and_scada_ar.md) | 🏠 [Start Here (00)](00_START_HERE_ar.md) | ➡️ Next: [Subsumption Behavior Model (06)](06_subsumption_model_en.md)

# 05. System Architecture Specification (Technical Reference)
## Detailed Engineering Design, Coordinate Transforms & UDP Protocol

---

## 1. High-Level Architectural Block Diagram

The system operates across three distinct operational layers: Global Sensory Perception, Edge Supervisory Planning, and Local Subsumption Actuation:

```mermaid
graph TD
    subgraph "Layer 1: Global Sensory Perception (Eye-in-the-Sky)"
        CAM["Overhead Wide-Angle Camera (Phone/Webcam)"] -->|Video Feed @ 30 FPS| CV_ENGINE["OpenCV ArUco Pose Extractor"]
        ARENA["Operating Grid & Static Storage Bays"] -.->|Optical Field of View| CAM
    end

    subgraph "Layer 2: Edge Supervisory Planning (Master Station)"
        CV_ENGINE -->|Pose Vector: X, Y, Yaw| TRACKER["Pose Filter & Digital Twin Mapper"]
        UI["WMS SCADA Dashboard (Bays 1-4 & Tour)"] --> NAV_PLANNER["Global Waypoint Planner & Heading Hysteresis"]
        TRACKER --> NAV_PLANNER
        NAV_PLANNER -->|Packet Dispatch: F, B, L, R, S, D, P| UDP_MASTER["Wi-Fi UDP Socket Client"]
    end

    UDP_MASTER -.->|Wireless 2.4 GHz 802.11 b/g/n (Port: 8888)| UDP_SLAVE["ESP32 38-Pin Wi-Fi UDP Listener"]

    subgraph "Layer 3: Local Subsumption Actuation (Mobile Rover)"
        UDP_SLAVE --> SUBSUMPTION["Subsumption Behavior Arbiter"]
        
        subgraph "Local Reflex Sensory Feedback"
            RADAR_SRV["SG90 Pan-Servo (IO13)"] --> SONAR["HC-SR04 Ultrasonic 3.3V-5V (IO25/IO35)"]
            SONAR -->|Distance < 15cm| LAYER_0["Layer 0: Emergency Brake (Inhibitor)"]
            SONAR -->|Corridor Clearance| LAYER_1["Layer 1: Active Radar Sweep"]
        end
        
        LAYER_0 -->|Inhibits Motor PWM| SUBSUMPTION
        LAYER_1 --> SUBSUMPTION

        subgraph "Physical Actuation"
            SUBSUMPTION --> L298N["L298N Dual H-Bridge Driver"]
            L298N --> MOT_L["Left TT DC Gearbox Motor"]
            L298N --> MOT_R["Right TT DC Gearbox Motor"]
            SUBSUMPTION --> CARGO_SRV["SG90 Payload Ejector Servo (IO14)"]
        end
    end
```

---

## 2. Coordinate Frames & Differential Drive Kinematics

### A. Coordinate Transformation (Camera Viewport, Ground Anchor & Body Frames)
1. **Camera Screen Viewport Frame $\{S\}$:**
   - Raw pixel coordinates $(u, v)$ from the $960 \times 640$ optical image stream.
   - Subject to physical camera shake, perspective tilts, or lens translation.
2. **Ground Anchor Physical World Frame $\{A\}$ (ArUco ID: 0):**
   - Origin $(x_a, y_a)$ placed flat on the floor at the arena corner/entryway.
   - Eliminates camera drift: all warehouse docking bays and custom waypoints are expressed as immutable metric offsets $(\Delta x_w, \Delta y_w)$ relative to Anchor 0.
   - If the camera moves, the station positions dynamically re-project onto the floor via 2D rotation matrix:
     $$\begin{bmatrix} x_s \\ y_s \end{bmatrix} = \begin{bmatrix} x_a \\ y_a \end{bmatrix} + \begin{bmatrix} \cos\theta_a & -\sin\theta_a \\ \sin\theta_a & \cos\theta_a \end{bmatrix} \begin{bmatrix} \Delta x_w \\ \Delta y_w \end{bmatrix}$$
3. **Rover Body Frame $\{B\}$ (ArUco ID: 42):**
   - Origin $(x_r, y_r)$ at the geometric centroid of the rover upper-deck dorsal tag.
   - Heading vector $\theta_r$ determined from front marker corners $(c_0, c_1)$:
     $$\theta_r = \text{atan2}(y_{\text{front}} - y_r, x_{\text{front}} - x_r)$$

```text
      +----------------- Camera Viewport Frame {S} ---------------+
      | (0,0) ------> X_screen                                    |
      |   |                                                       |
      |   v Y_screen   [Ground Anchor ID: 0]                      |
      |                     (xa, ya) ----> {A} World Origin       |
      |                                \                          |
      |             Rover Body {B}      \ Physical Floor Offset   |
      |                  +---------+     v                        |
      |                  | [ID:42] |    [Target Bay Dock]         |
      |                  +---------+         (xg, yg)             |
      |                     (xr, yr) \                            |
      |                               \ Distance Error (e_d)      |
      |                                v                          |
      |                          Transit Vector                   |
      +-----------------------------------------------------------+
```

### B. Proportional Heading Control (Closed-Loop Differential Steering)
The Master station continuously computes the Euclidean distance error:
$$e_d = \sqrt{(x_g - x_r)^2 + (y_g - y_r)^2}$$

The desired heading angle $\theta_{\text{desired}}$ is:
$$\theta_{\text{desired}} = \text{atan2}(y_g - y_r, x_g - x_r)$$

The angular error $e_\theta$ is normalized to $[-\pi, \pi]$:
$$e_\theta = \text{atan2}(\sin(\theta_{\text{desired}} - \theta_r), \cos(\theta_{\text{desired}} - \theta_r))$$

- If $|e_\theta| > 22^\circ$ (hysteresis exit $< 12^\circ$): Rover executes a differential turn in place (`L` or `R`).
- If aligned within hysteresis band: Rover drives straight forward (`F`).
- If $e_d < \epsilon_d$ ($38\text{ pixels} \approx 3\text{ cm}$): Target is reached; rover halts (`S`), verifies alignment, and activates payload ejection (`D`).

---

## 3. Finite State Machine (AMR Operating States)

```mermaid
stateDiagram-v2
    [*] --> Standby: Power On & Hardware Self-Check
    Standby --> Navigating: Target Bay Assigned (WMS Command)
    
    state Navigating {
        [*] --> AlignHeading
        AlignHeading --> DriveForward: |e_theta| < 12 deg
        DriveForward --> AlignHeading: |e_theta| > 22 deg
    }

    Navigating --> EmergencyHalt: Obstacle Distance < 15cm (Layer 0)
    EmergencyHalt --> RadarSweep: Obstacle Persists > 2.0s (Layer 1)
    RadarSweep --> Navigating: Obstacle Cleared
    
    Navigating --> Docking: Distance to Bay < 3cm
    Docking --> EjectingPayload: Rover Halted at Dock
    EjectingPayload --> Standby: Payload Dropped & ACK Sent
```

---

## 4. End-to-End Mission Sequence Diagram

```mermaid
sequenceDiagram
    autonumber
    actor Operator as Operator (WMS UI)
    participant Master as Master Station (Python)
    participant Camera as Overhead Camera
    participant Rover as Rover Controller (ESP32)
    participant Motors as Differential Motors
    participant Cargo as Ejector Servo

    Operator->>Master: Select Mission: "Deliver to Bay 2"
    loop 30 Hz Vision Loop
        Camera->>Master: Stream Raw Frame
        Master->>Master: Extract ArUco Centroid & Heading
        Master->>Master: Compute Distance (e_d) & Angular Error (e_theta)
        Master->>Rover: Send Wireless Command ('F', 'L', or 'R')
        Rover->>Rover: Check Ultrasonic (Clearance > 15cm?)
        Rover->>Motors: Modulate L298N PWM Signals
        Rover-->>Master: Send Telemetry Packet ("TEL:<STATE>,<DIST>,0,0,<HEAP>")
    end
    Note over Master,Rover: Rover converges within 3 cm of Bay 2
    Master->>Rover: Send Halt Command ('S')
    Rover->>Motors: Stop Motors
    Master->>Rover: Send Drop Command ('D')
    Rover->>Cargo: Actuate Servo to 90°
    Rover->>Cargo: Retract Servo to 0°
    Rover-->>Master: Transmit "ACK_PAYLOAD_DELIVERED"
    Master->>Operator: Display "Mission Completed Successfully"
```

---

## 5. Wireless Wi-Fi UDP Protocol Specification

Communication between the Master Supervisor and the Slave Mobile Rover utilizes an asynchronous User Datagram Protocol (UDP) socket over standard 2.4 GHz 802.11 b/g/n Wi-Fi on port `8888`. UDP eliminates connection handshakes, yielding sub-2ms network latency.

### A. Downlink Packets (Master $\rightarrow$ Rover via UDP Port 8888):
| Command Byte | Mnemonic | Functional Execution |
| :---: | :--- | :--- |
| `'F'` | FORWARD | Drive both wheels forward (PWM: 190, 190). |
| `'B'` | REVERSE | Drive both wheels in reverse (PWM: -190, -190); permitted for manual retreat. |
| `'L'` | STEER_LEFT | Differential pivot left (Left: -160, Right: +160). |
| `'R'` | STEER_RIGHT | Differential pivot right (Left: +160, Right: -160). |
| `'S'` | STOP | Emergency active brake (Left: 0, Right: 0); overrides active navigation and radar sweeps. |
| `'D'` | DROP | Execute payload ejection stroke via SG90 servo (`IO14`). |
| `'P'` | PING | Lightweight keepalive to register Master IP/port for 10 Hz telemetry uplink. |

### B. Uplink Packets (Rover $\rightarrow$ Master via UDP Return):
| Telemetry String | Rate / Trigger | System Meaning |
| :---: | :--- | :--- |
| `TEL:<STATE>,<DIST>,<OPT_L>,<OPT_R>,<HEAP>` | 10 Hz (Every 100ms) | Real-time onboard health: FSM State, Sonar cm, optional expansion ticks (`0,0`), Free Heap bytes. |
| `ACK_PAYLOAD_DELIVERED` | On 90° ejection completion | Docking delivery verified; WMS logs mission success. |

---

> ⬅️ Previous: [Camera, Network & SCADA (04)](04_camera_network_and_scada_ar.md) | 🏠 [Start Here (00)](00_START_HERE_ar.md) | ➡️ Next: [Subsumption Behavior Model (06)](06_subsumption_model_en.md)
