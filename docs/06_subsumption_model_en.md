> ⬅️ Previous: [System Architecture (05)](05_system_architecture_en.md) | 🏠 [Start Here (00)](00_START_HERE_ar.md)

# 06. Subsumption Behavior Architecture (Academic Reference)
## Formal Behavioral Decomposition & Layered Priority Models
### Academic Reference: Rodney Brooks (1986) & CSE435 Lecture 2 (Slide 21)

---

## 1. Theoretical Foundation

Conventional classical AI robotics relied on a monolithic, sequential pipeline:
$$\text{Sensors} \longrightarrow \text{Perception} \longrightarrow \text{World Modeling} \longrightarrow \text{Planning} \longrightarrow \text{Task Execution} \longrightarrow \text{Actuators}$$

As highlighted in **Lecture 2 (Robot Behavior)**, this centralized sequential approach is fragile: if perception latency increases or an unexpected obstacle appears during execution, the robot fails to react in time.

**Vision-Guided-Intralogistics-AMR** directly implements **Rodney Brooks’ Subsumption Architecture**, where intelligence is partitioned into parallel, vertically organized competencies (behavior layers). Higher layers build upon and modulate lower layers, but lower layers maintain instantaneous reflexive priority.

```text
+-------------------------------------------------------------------------+
| Layer 3: Payload Docking & Ejection Behavior (Mission Goal Execution)   |
| "When at assigned bay threshold (e_d < 3cm), halt and trigger servo"    |
+------------------------------------+------------------------------------+
                                     | (Outputs to Layer 2)
                                     v
+-------------------------------------------------------------------------+
| Layer 2: Global Waypoint Navigation Behavior (Coordinated Tracking)     |
| "Modulate differential wheel PWM based on incoming Master vectors"      |
+------------------------------------+------------------------------------+
                                     | (Suppressed by Layer 1)
                                     v
+-------------------------------------------------------------------------+
| Layer 1: Active Radar Corridor Scanning (Dynamic Re-routing)            |
| "Sweep acoustic transducer across 45°-135° to evaluate clear escape"    |
+------------------------------------+------------------------------------+
                                     | (Inhibited by Layer 0)
                                     v
+-------------------------------------------------------------------------+
| Layer 0: Reflexive Obstacle Avoidance (Survival Invariant - Priority 1) |
| "If front acoustic clearance < 15cm, inject zero-velocity brake!"       |
+------------------------------------+------------------------------------+
                                     |
                                     v
                             [MOTOR ACTUATORS]
```

---

## 2. Mathematical Formalization of Competence Layers

Let $A(t)$ denote the motor actuation vector applied to the differential drive motors at time $t$:
$$A(t) = \begin{bmatrix} v_L(t) \\ v_R(t) \end{bmatrix}$$
where $v_L, v_R \in [-255, 255]$ represent PWM duty-cycle values.

### Layer 0: Emergency Reflex Invariant (Survival Competence)
- **Input:** $d_{\text{sonar}}(t)$ (EMA-filtered ultrasonic range measurement in cm).
- **Thresholds:** $\delta_{\text{halt}} = 15.0\text{ cm}$ (engage), $\delta_{\text{release}} = 19.0\text{ cm}$ (hysteresis release, or 3 consecutive open-path pings).
- **Output Function:**
  $$A_0(t) = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$$
- **Inhibition Gate:**
  $$I_0(t) = \begin{cases} 1 & \text{if } d_{\text{sonar}}(t) < \delta_{\text{halt}} \text{ while forward/turn drive is active} \\ 0 & \text{otherwise} \end{cases}$$
When $I_0(t) = 1$, forward/turn commands are suppressed and motors brake immediately. Safe manual retreat (`'B'`) and Emergency Stop (`'S'`) remain responsive.

---

### Layer 1: Active Radar Sweep (Corridor Exploration)
- **Trigger Condition:** Obstacle condition persists during armed navigation for $\Delta t_{\text{block}} \ge 2.0\text{ seconds}$.
- **Mechanics:**
  1. Pan-servo (`IO13`) rotates to $\theta_s = 45^\circ$ (Left probe); samples acoustic range $d_{\text{left}}$.
  2. Pan-servo rotates to $\theta_s = 135^\circ$ (Right probe); samples acoustic range $d_{\text{right}}$.
  3. Pan-servo re-centers to $\theta_s = 90^\circ$.
  4. **Double-Blocked Dead-End Guard:** If both $d_{\text{left}} < 15\text{ cm}$ and $d_{\text{right}} < 15\text{ cm}$, the rover executes a controlled `350 ms` reverse (`STATE_RADAR_REVERSE`) before pivoting out.
- **Steering Decision:**
  $$A_1(t) = \begin{cases} 
  \begin{bmatrix} -160 \\ +160 \end{bmatrix} & \text{if } d_{\text{left}} \ge d_{\text{right}} \text{ (Pivot Left)} \\
  \begin{bmatrix} +160 \\ -160 \end{bmatrix} & \text{otherwise (Pivot Right)}
  \end{cases}$$

---

### Layer 2: Waypoint Traversal Behavior (Global Objective)
- **Input:** Wireless Wi-Fi UDP command byte $C \in \{'F', 'B', 'L', 'R', 'S', 'P'\}$ received from Master station (Port 8888).
- **Output Function:**
  $$A_2(t) = \begin{cases}
  \begin{bmatrix} +190 \\ +190 \end{bmatrix} & \text{for } C = 'F' \text{ (Drive Forward)} \\
  \begin{bmatrix} -190 \\ -190 \end{bmatrix} & \text{for } C = 'B' \text{ (Drive Reverse / Manual Retreat)} \\
  \begin{bmatrix} -160 \\ +160 \end{bmatrix} & \text{for } C = 'L' \text{ (Pivot Left)} \\
  \begin{bmatrix} +160 \\ -160 \end{bmatrix} & \text{for } C = 'R' \text{ (Pivot Right)} \\
  \begin{bmatrix} 0 \\ 0 \end{bmatrix} & \text{for } C = 'S' \text{ (Emergency Halt)}
  \end{cases}$$

---

### Layer 3: Payload Docking & Delivery Behavior (Mission Execution)
- **Input:** Command byte $C = 'D'$ dispatched when Euclidean terminal error $e_d < 3\text{ cm}$.
- **Sequence:**
  1. $A_3(t) = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$ (Maintain static position).
  2. Cargo servo (`IO14`) angle $\phi_{\text{cargo}}$ actuated from $0^\circ \longrightarrow 90^\circ$ for $1200\text{ ms}$.
  3. Cargo servo retracted: $\phi_{\text{cargo}} \longrightarrow 0^\circ$ (held for $400\text{ ms}$ settle).
  4. Transmission of acknowledgment payload: `ACK_PAYLOAD_DELIVERED`.

---

## 3. Subsumption Arbitration Logic

The unified actuation vector $A_{\text{final}}(t)$ delivered to the L298N driver is governed by priority multiplexing:

$$A_{\text{final}}(t) = I_0(t) \cdot A_0(t) + (1 - I_0(t)) \cdot \Big[ I_1(t) \cdot A_1(t) + (1 - I_1(t)) \cdot A_2(t) \Big]$$

This mathematical guarantee ensures that under zero circumstances can a higher-level planning software error cause physical collision in the real world: the local hardware reflex permanently asserts primacy over remote commands.

---

> ⬅️ Previous: [System Architecture (05)](05_system_architecture_en.md) | 🏠 [Start Here (00)](00_START_HERE_ar.md)
