"""
==============================================================================
Module:  WMSCoordinator (Fleet Intralogistics & Closed-Loop Vector Controller)
Project: Vision-Guided-Intralogistics-AMR | Distributed Autonomous Intralogistics
Role:    Coordinates stations, missions, FSM, and sends vector navigation commands
==============================================================================
"""

import os
import json
import math
import time
import threading
from typing import Dict, Any, Optional, Tuple, List
from .robot_comm import RobotComm
from .vision_engine import VisionEngine

DOCKING_TOLERANCE_PX = 52
OVERSHOOT_REENGAGE_PX = 85      # Re-dock only if rover genuinely drifted well outside bay box
HEADING_ENTER_TURN_DEG = 22.0   # Enter pivot correction above 22 deg
HEADING_EXIT_TURN_DEG  = 15.0   # Hysteresis exit below 15 deg (eliminates oscillation)
TURN_PULSE_FINE_SEC    = 0.09   # Micro-nudge pulse when close to heading (< 50 deg)
TURN_PULSE_COARSE_SEC  = 0.16   # Slightly longer pulse for large heading turns (>= 50 deg)
TURN_SETTLE_SEC        = 0.24   # Brake & camera-settle window so DroidCam sees true angle
REVERSE_DOCK_DIST_PX   = 165.0  # If target is close & directly behind, back up instead of 180 spin
REVERSE_DOCK_ERR_DEG   = 145.0  # Within +/-35 deg of dead-behind triggers smooth reverse dock
APPROACH_SLOW_DIST_PX  = 135.0  # Use gentle pulse-approach near bay to prevent overshoot
APPROACH_PULSE_SEC     = 0.12
APPROACH_SETTLE_SEC    = 0.16
PROACTIVE_AVOID_CM     = 28     # Early Layer 2 avoidance BEFORE ESP32 18cm blind radar spin
PROACTIVE_CONFIRM_TICKS = 2     # Consecutive sonar readings (~66ms) to reject acoustic flicker
OBSTACLE_CLEARANCE_PX  = 95.0   # Path clearance radius around mapped obstacle zones
DETOUR_OFFSET_FWD_PX   = 115.0  # Forward reach past detected obstacle
DETOUR_OFFSET_SIDE_PX  = 165.0  # Symmetric lateral clearance around obstacle
DETOUR_ARRIVAL_PX      = 58.0   # Clear bypass detour once rover arrives within 58 px
DETOUR_TIMEOUT_SEC     = 10.0   # Safety cap so a detour never traps navigation
DETOUR_REPLAN_COOLDOWN_SEC = 1.0
SENSOR_OBSTACLE_TTL_SEC = 25.0  # Auto-expire ultrasonic-mapped obstacles after 25s
OBSTACLE_TOGGLE_HIT_PX = 55.0   # Right-click within 55 px removes an existing obstacle zone
VERIFY_HOLD_SEC        = 1.0
UNLOAD_FALLBACK_SEC    = 2.6    # Exceeds firmware 1.6s extend+retract so real hardware ACK wins
MIN_DWELL_SEC          = 1.0
MAX_DWELL_SEC          = 60.0
ARENA_MARGIN_PX        = 20
MAX_BAY_NAME_LEN       = 40

DEFAULT_BAYS: Dict[str, List[int]] = {
    "Loading Dock":        [140, 140],
    "Bay 1 (Electronics)": [820, 140],
    "Bay 2 (Pharma)":      [820, 500],
    "Inspection Dock":     [140, 500]
}

PREFERRED_TOUR_ORDER = [
    "Loading Dock",
    "Inspection Dock",
    "Bay 1 (Electronics)",
    "Bay 2 (Pharma)",
    "Loading Dock"
]

HARDWARE_SAFETY_STATES = frozenset({
    "OBSTACLE_HALT",
    "RADAR_SWEEP_L",
    "RADAR_SWEEP_R",
    "RADAR_EVAL",
    "RADAR_REVERSE",
    "RADAR_PIVOT",
    "RADAR_CLEAR_FWD"
})


class WMSCoordinator:
    def __init__(self, comm: RobotComm, vision: VisionEngine, config_path: str):
        self.comm = comm
        self.vision = vision
        self.config_path = config_path

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self.bays: Dict[str, List[int]] = self._load_bays()
        self.bay_world_offsets: Dict[str, Tuple[float, float]] = {}

        default_active = "Bay 1 (Electronics)" if "Bay 1 (Electronics)" in self.bays else next(iter(self.bays))
        self.active_station: str = default_active
        self.target_screen_coords: Optional[Tuple[int, int]] = tuple(self.bays[default_active])
        self.custom_waypoint: Optional[Tuple[int, int]] = None
        self.custom_waypoint_world: Optional[Tuple[float, float]] = None

        self.autonomous_mode: bool = True
        self.docking_phase: str = "IDLE"
        self.docking_timestamp: float = 0.0
        self.mission_status: str = "System online, standing by"
        self._is_turning: bool = False
        self._turn_cycle_start: float = 0.0
        self._motion_cycle_start: float = 0.0

        # Sensor-Fusion & Interactive Obstacle Avoidance State
        self._detour_coords: Optional[Tuple[int, int]] = None
        self._detour_timestamp: float = 0.0
        self._detour_cleared_at: float = 0.0
        self._proactive_hits: int = 0
        self._obstacles: List[Dict[str, Any]] = []

        # Multi-Stop Tour / Milk-Run State Machine
        self.is_route_active: bool = False
        self.route_queue: List[str] = []
        self.route_index: int = 0
        self.dwell_time_sec: float = 5.0
        self.dwell_remaining: float = 0.0

        # Register hardware payload acknowledgment callback
        self.comm.on_payload_delivered = self._on_hardware_delivered

    def _clamp_coords(self, x: int, y: int) -> Tuple[int, int]:
        cx = max(ARENA_MARGIN_PX, min(int(x), self.vision.arena_w - ARENA_MARGIN_PX))
        cy = max(ARENA_MARGIN_PX, min(int(y), self.vision.arena_h - ARENA_MARGIN_PX))
        return (cx, cy)

    def _clear_detour_unlocked(self, now: float = 0.0):
        self._detour_coords = None
        self._detour_timestamp = 0.0
        self._proactive_hits = 0
        if now > 0.0:
            self._detour_cleared_at = now

    def _prune_obstacles_unlocked(self, now: float):
        if not self._obstacles:
            return
        self._obstacles = [
            o for o in self._obstacles
            if o.get("expires_at") is None or now < o["expires_at"]
        ]

    def _register_sensor_obstacle_unlocked(self, ox: int, oy: int, now: float):
        self._prune_obstacles_unlocked(now)
        for obs in self._obstacles:
            if obs["source"] == "sensor" and math.hypot(obs["x"] - ox, obs["y"] - oy) <= 65.0:
                obs["x"] = ox
                obs["y"] = oy
                obs["expires_at"] = now + SENSOR_OBSTACLE_TTL_SEC
                return
        self._obstacles.append({
            "x": ox,
            "y": oy,
            "radius": 52,
            "source": "sensor",
            "expires_at": now + SENSOR_OBSTACLE_TTL_SEC,
        })
        sensor_obs = [o for o in self._obstacles if o["source"] == "sensor"]
        if len(sensor_obs) > 6:
            oldest = sensor_obs[0]
            self._obstacles.remove(oldest)

    @staticmethod
    def _segment_hits_obstacle(
        rx: float, ry: float, tx: float, ty: float,
        ox: float, oy: float, clearance_px: float
    ) -> Tuple[bool, float]:
        seg_dx = tx - rx
        seg_dy = ty - ry
        seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy
        if seg_len_sq < 1.0:
            return (False, 0.0)
        t = ((ox - rx) * seg_dx + (oy - ry) * seg_dy) / seg_len_sq
        if t < 0.05 or t > 0.92:
            return (False, t)
        proj_x = rx + t * seg_dx
        proj_y = ry + t * seg_dy
        perp_dist = math.hypot(ox - proj_x, oy - proj_y)
        return (perp_dist < clearance_px, t)

    def _score_detour_candidate_unlocked(
        self,
        cand: Tuple[int, int],
        rx: float,
        ry: float,
        tx: Optional[float],
        ty: Optional[float],
        ox: float,
        oy: float,
    ) -> float:
        """
        Symmetric geometric cost for a candidate bypass waypoint (lower is better):
          1. Penalizes wall-pinched candidates (< 115 px from primary obstacle)
          2. Penalizes proximity to any other mapped obstacle zone
          3. Minimizes total travel path: dist(rover -> cand) + dist(cand -> target)
          4. Mildly prefers higher arena-wall margin on equal-length ties
        """
        cx, cy = float(cand[0]), float(cand[1])
        penalty = 0.0

        primary_clear = math.hypot(cx - ox, cy - oy)
        if primary_clear < 115.0:
            penalty += 10000.0 + (115.0 - primary_clear) * 50.0

        for other in self._obstacles:
            if abs(other["x"] - ox) < 1.0 and abs(other["y"] - oy) < 1.0:
                continue
            d_other = math.hypot(cx - other["x"], cy - other["y"])
            if d_other < OBSTACLE_CLEARANCE_PX:
                penalty += 5000.0 + (OBSTACLE_CLEARANCE_PX - d_other) * 30.0

        path_cost = math.hypot(cx - rx, cy - ry)
        if tx is not None and ty is not None:
            path_cost += math.hypot(tx - cx, ty - cy)

        # Penalize wall-pinched corridors (< 75 px from arena edge) so clamping never lures rover into a wall
        wall_margin = min(cx, self.vision.arena_w - cx, cy, self.vision.arena_h - cy)
        if wall_margin < 75.0:
            penalty += (75.0 - wall_margin) * 15.0

        return penalty + path_cost - 0.15 * wall_margin

    def _select_optimal_detour_unlocked(
        self,
        rx: float,
        ry: float,
        tx: Optional[float],
        ty: Optional[float],
        ox: float,
        oy: float,
        left_cand: Tuple[int, int],
        right_cand: Tuple[int, int],
    ) -> Tuple[int, int]:
        left_cost = self._score_detour_candidate_unlocked(left_cand, rx, ry, tx, ty, ox, oy)
        right_cost = self._score_detour_candidate_unlocked(right_cand, rx, ry, tx, ty, ox, oy)
        return left_cand if left_cost <= right_cost else right_cand

    def _plan_detour_from_heading_unlocked(
        self, rover: Dict[str, Any], sonar_cm: int, now: float
    ) -> Tuple[int, int]:
        """Projects ultrasonic hit onto arena map and plans a symmetric minimum-cost bypass."""
        rx, ry, ryaw = float(rover["x"]), float(rover["y"]), float(rover["yaw"])
        fwd_x = math.cos(ryaw)
        fwd_y = math.sin(ryaw)
        # Unit normal pointing Left (CCW 90 deg in screen +X right / +Y down coordinates)
        left_x = math.sin(ryaw)
        left_y = -math.cos(ryaw)

        obs_ahead = max(60.0, min(125.0, float(sonar_cm) * 4.5)) if 2 <= sonar_cm <= 60 else 85.0
        ox, oy = self._clamp_coords(
            int(round(rx + fwd_x * obs_ahead)),
            int(round(ry + fwd_y * obs_ahead))
        )
        self._register_sensor_obstacle_unlocked(ox, oy, now)

        left_cand = self._clamp_coords(
            int(round(rx + fwd_x * DETOUR_OFFSET_FWD_PX + left_x * DETOUR_OFFSET_SIDE_PX)),
            int(round(ry + fwd_y * DETOUR_OFFSET_FWD_PX + left_y * DETOUR_OFFSET_SIDE_PX))
        )
        right_cand = self._clamp_coords(
            int(round(rx + fwd_x * DETOUR_OFFSET_FWD_PX - left_x * DETOUR_OFFSET_SIDE_PX)),
            int(round(ry + fwd_y * DETOUR_OFFSET_FWD_PX - left_y * DETOUR_OFFSET_SIDE_PX))
        )

        tx = float(self.target_screen_coords[0]) if self.target_screen_coords else None
        ty = float(self.target_screen_coords[1]) if self.target_screen_coords else None
        chosen = self._select_optimal_detour_unlocked(
            rx, ry, tx, ty, float(ox), float(oy), left_cand, right_cand
        )

        self._detour_coords = chosen
        self._detour_timestamp = now
        self._is_turning = False
        self._motion_cycle_start = 0.0
        return chosen

    def _plan_detour_around_obstacle_unlocked(
        self, rx: float, ry: float, tx: float, ty: float, obs: Dict[str, Any], now: float
    ) -> Tuple[int, int]:
        """Plans a symmetric minimum-cost tangent bypass around a mapped obstacle blocking the path."""
        seg_dx = tx - rx
        seg_dy = ty - ry
        seg_len = max(1.0, math.hypot(seg_dx, seg_dy))
        ux = seg_dx / seg_len
        uy = seg_dy / seg_len
        left_x = uy
        left_y = -ux

        ox, oy = float(obs["x"]), float(obs["y"])
        left_cand = self._clamp_coords(
            int(round(ox + ux * 55.0 + left_x * 145.0)),
            int(round(oy + uy * 55.0 + left_y * 145.0))
        )
        right_cand = self._clamp_coords(
            int(round(ox + ux * 55.0 - left_x * 145.0)),
            int(round(oy + uy * 55.0 - left_y * 145.0))
        )
        chosen = self._select_optimal_detour_unlocked(
            rx, ry, tx, ty, ox, oy, left_cand, right_cand
        )

        self._detour_coords = chosen
        self._detour_timestamp = now
        self._is_turning = False
        self._motion_cycle_start = 0.0
        return chosen

    def toggle_obstacle(self, x: int, y: int) -> Tuple[str, List[Dict[str, Any]]]:
        """Adds a mapped obstacle zone on the arena or removes one if clicked nearby."""
        cx, cy = self._clamp_coords(x, y)
        now = time.time()
        with self._lock:
            self._prune_obstacles_unlocked(now)
            for idx, obs in enumerate(self._obstacles):
                if math.hypot(obs["x"] - cx, obs["y"] - cy) <= OBSTACLE_TOGGLE_HIT_PX:
                    self._obstacles.pop(idx)
                    self._clear_detour_unlocked()
                    return ("removed", self._serialize_obstacles_unlocked())

            self._obstacles.append({
                "x": cx,
                "y": cy,
                "radius": 52,
                "source": "manual",
                "expires_at": None,
            })
            if len(self._obstacles) > 10:
                self._obstacles.pop(0)
            self._clear_detour_unlocked()
            return ("added", self._serialize_obstacles_unlocked())

    def clear_obstacles(self) -> int:
        """Clears all sensor-fused and operator-mapped obstacle zones."""
        with self._lock:
            removed = len(self._obstacles)
            self._obstacles.clear()
            self._clear_detour_unlocked()
            return removed

    def _serialize_obstacles_unlocked(self) -> List[Dict[str, Any]]:
        return [
            {"x": o["x"], "y": o["y"], "radius": o["radius"], "source": o["source"]}
            for o in self._obstacles
        ]

    def _default_tour_sequence_unlocked(self) -> List[str]:
        stations = [b for b in PREFERRED_TOUR_ORDER if b in self.bays]
        if not stations:
            stations = list(self.bays.keys())
            if len(stations) > 1:
                stations.append(stations[0])
        elif len(stations) == 1 and len(self.bays) > 1:
            stations = list(self.bays.keys())
            stations.append(stations[0])
        return stations

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def select_station(self, name: str) -> bool:
        """Dispatches rover to a predefined docking bay."""
        with self._lock:
            if name not in self.bays:
                return False
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.active_station = name
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self.target_screen_coords = (self.bays[name][0], self.bays[name][1])
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.mission_status = (
                f"Cruising to {name}" if self.autonomous_mode
                else f"Target queued (manual mode): {name}"
            )
            return True

    def set_custom_waypoint(self, x: int, y: int) -> Tuple[int, int]:
        """Sets an arbitrary clamped target destination on the arena floor."""
        cx, cy = self._clamp_coords(x, y)
        with self._lock:
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.custom_waypoint = (cx, cy)
            self.target_screen_coords = (cx, cy)
            self.active_station = f"Custom Waypoint ({cx}, {cy})"
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.mission_status = f"Waypoint designated at ({cx}, {cy})"
            self.custom_waypoint_world = self.vision.screen_to_world(cx, cy)
            return (cx, cy)

    def start_route(
        self,
        stations: Optional[List[str]] = None,
        dwell_sec: float = 5.0,
        restart: bool = False
    ) -> bool:
        """Initializes and begins autonomous multi-stop warehouse tour (Milk-Run)."""
        with self._lock:
            # Idempotency guard: prevent duplicate clicks from resetting mid-tour
            if self.is_route_active and not restart:
                return True

            if not isinstance(stations, (list, tuple)):
                stations = None

            if not stations:
                stations = self._default_tour_sequence_unlocked()

            valid = [s for s in stations if isinstance(s, str) and s in self.bays]
            if not valid:
                return False

            try:
                dwell_val = float(dwell_sec)
                if math.isnan(dwell_val) or math.isinf(dwell_val):
                    dwell_val = 5.0
            except (ValueError, TypeError):
                dwell_val = 5.0

            self.is_route_active = True
            self.route_queue = valid
            self.route_index = 0
            self.dwell_time_sec = max(MIN_DWELL_SEC, min(MAX_DWELL_SEC, dwell_val))
            self.dwell_remaining = 0.0
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self._is_turning = False
            self._clear_detour_unlocked()

            first_station = self.route_queue[0]
            self.active_station = first_station
            self.target_screen_coords = (self.bays[first_station][0], self.bays[first_station][1])
            self.docking_phase = "IDLE"
            self.autonomous_mode = True
            self.mission_status = f"Tour stop 1/{len(self.route_queue)}: cruising to {first_station}"
            return True

    def cancel_route(self):
        """Aborts active multi-stop tour immediately and halts the vehicle."""
        with self._lock:
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.target_screen_coords = None
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self.active_station = "None (Standby)"
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.comm.send_command("S")
            self.mission_status = "Warehouse tour aborted, standing by"

    def save_custom_bay(self, bay_name: Optional[str] = None) -> Tuple[bool, str]:
        """Converts active custom waypoint into a permanent docking station."""
        with self._lock:
            if not self.custom_waypoint:
                return (False, "No active custom waypoint to save.")

            cleaned = (bay_name or "").strip()
            if not cleaned:
                idx = len(self.bays) + 1
                while f"Bay {idx} (Custom)" in self.bays:
                    idx += 1
                cleaned = f"Bay {idx} (Custom)"
            elif len(cleaned) > MAX_BAY_NAME_LEN:
                return (False, f"Bay name must be {MAX_BAY_NAME_LEN} characters or fewer.")

            if cleaned in self.bays:
                return (False, f"A station named '{cleaned}' already exists.")

            wx, wy = self.custom_waypoint
            self.bays[cleaned] = [wx, wy]
            self.active_station = cleaned
            self.target_screen_coords = (wx, wy)
            wpt = self.vision.screen_to_world(wx, wy)
            if wpt:
                self.bay_world_offsets[cleaned] = wpt
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self.mission_status = f"Saved docking bay {cleaned}"
            self._save_bays_unlocked()
            return (True, cleaned)

    def delete_bay(self, name: str) -> Tuple[bool, str]:
        """Removes a docking bay while keeping at least one station defined."""
        with self._lock:
            if name not in self.bays:
                return (False, f"Station '{name}' was not found.")
            if len(self.bays) <= 1:
                return (False, "At least one docking station must remain.")

            del self.bays[name]
            self.bay_world_offsets.pop(name, None)

            if self.is_route_active:
                removed_before = sum(1 for i, s in enumerate(self.route_queue) if i < self.route_index and s == name)
                was_active_stop = (
                    self.route_index < len(self.route_queue) and
                    self.route_queue[self.route_index] == name
                )
                self.route_queue = [s for s in self.route_queue if s != name]
                self.route_index = max(0, self.route_index - removed_before)

                if not self.route_queue or self.route_index >= len(self.route_queue):
                    self.is_route_active = False
                    self.route_queue = []
                    self.route_index = 0
                    self.dwell_remaining = 0.0
                    self.target_screen_coords = None
                    self.active_station = "None (Standby)"
                    self.docking_phase = "IDLE"
                    self._is_turning = False
                    self._clear_detour_unlocked()
                    self.comm.send_command("S")
                elif was_active_stop:
                    next_station = self.route_queue[self.route_index]
                    self.active_station = next_station
                    self.target_screen_coords = (self.bays[next_station][0], self.bays[next_station][1])
                    self.docking_phase = "NAVIGATING"
                    self.dwell_remaining = 0.0
                    self._is_turning = False
                    self._clear_detour_unlocked()
                    self.comm.send_command("S")
                    self.mission_status = (
                        f"Removed {name}; retargeted to stop {self.route_index + 1}/{len(self.route_queue)} ({next_station})"
                    )
                    self._save_bays_unlocked()
                    return (True, name)
            elif self.active_station == name:
                self.target_screen_coords = None
                self.active_station = "None (Standby)"
                self.docking_phase = "IDLE"
                self._is_turning = False
                self._clear_detour_unlocked()
                self.comm.send_command("S")

            self.mission_status = f"Removed docking bay {name}"
            self._save_bays_unlocked()
            return (True, name)

    def reset_default_bays(self) -> Dict[str, List[int]]:
        """Restores the 4 default warehouse stations and persists them cleanly."""
        with self._lock:
            self.bays = {k: list(v) for k, v in DEFAULT_BAYS.items()}
            self.bay_world_offsets.clear()
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self.active_station = "Bay 1 (Electronics)"
            self.target_screen_coords = tuple(self.bays[self.active_station])
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.comm.send_command("S")
            self.mission_status = "Restored default bay coordinates"
            self._save_bays_unlocked()
            return {k: list(v) for k, v in self.bays.items()}

    def update_bay_position(self, name: str, x: int, y: int) -> Optional[List[int]]:
        """Called when operator drags and repositions a station on the interactive map."""
        cx, cy = self._clamp_coords(x, y)
        with self._lock:
            if name not in self.bays:
                return None
            self.bays[name] = [cx, cy]
            if (
                self.active_station == name and
                self.custom_waypoint is None and
                self.target_screen_coords is not None
            ):
                self.target_screen_coords = (cx, cy)
            wpt = self.vision.screen_to_world(cx, cy)
            if wpt:
                self.bay_world_offsets[name] = wpt
            else:
                self.bay_world_offsets.pop(name, None)
            self._save_bays_unlocked()
            return [cx, cy]

    def set_autonomous_mode(self, enabled: bool) -> bool:
        with self._lock:
            self.autonomous_mode = bool(enabled)
            if not self.autonomous_mode:
                self.is_route_active = False
                self.route_queue = []
                self.route_index = 0
                self.dwell_remaining = 0.0
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.comm.send_command("S")
            self.mission_status = (
                "Autonomous guidance active" if self.autonomous_mode
                else "Manual teleoperation active"
            )
            return self.autonomous_mode

    def toggle_autonomous_mode(self) -> bool:
        with self._lock:
            new_mode = not self.autonomous_mode
            self.autonomous_mode = new_mode
            if not self.autonomous_mode:
                self.is_route_active = False
                self.route_queue = []
                self.route_index = 0
                self.dwell_remaining = 0.0
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.comm.send_command("S")
            self.mission_status = (
                "Autonomous guidance active" if self.autonomous_mode
                else "Manual teleoperation active"
            )
            return self.autonomous_mode

    def handle_manual_command(self, cmd: str) -> bool:
        """Executes manual teleoperation command, disengaging autopilot on drive inputs."""
        if cmd not in {"F", "B", "L", "R", "S", "D"}:
            return False
        if cmd in {"F", "B", "L", "R"}:
            with self._lock:
                if self.autonomous_mode:
                    self.autonomous_mode = False
                    self.is_route_active = False
                    self.route_queue = []
                    self.route_index = 0
                    self.dwell_remaining = 0.0
                    self.docking_phase = "IDLE"
                    self._is_turning = False
                    self._clear_detour_unlocked()
                    self.mission_status = "Manual keyboard override engaged"
        return self.comm.send_command(cmd)

    def reset_goal(self):
        with self._lock:
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.target_screen_coords = None
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self.active_station = "None (Standby)"
            self.docking_phase = "IDLE"
            self._is_turning = False
            self._clear_detour_unlocked()
            self.comm.send_command("S")
            self.mission_status = "Emergency halt applied, rover in standby"

    def get_wms_state(self) -> Dict[str, Any]:
        """Provides a thread-safe deep-copied operational telemetry snapshot."""
        now = time.time()
        with self._lock:
            self._prune_obstacles_unlocked(now)
            return {
                "bays": {k: list(v) for k, v in self.bays.items()},
                "active_station": self.active_station,
                "target_coords": list(self.target_screen_coords) if self.target_screen_coords else None,
                "has_target": self.target_screen_coords is not None,
                "custom_waypoint": list(self.custom_waypoint) if self.custom_waypoint else None,
                "detour_coords": list(self._detour_coords) if self._detour_coords else None,
                "obstacles": self._serialize_obstacles_unlocked(),
                "autonomous_mode": self.autonomous_mode,
                "docking_phase": self.docking_phase,
                "mission_status": self.mission_status,
                "is_route_active": self.is_route_active,
                "route_queue": list(self.route_queue),
                "default_route_preview": self._default_tour_sequence_unlocked(),
                "route_index": self.route_index,
                "dwell_remaining": round(self.dwell_remaining, 1),
                "dwell_total": self.dwell_time_sec
            }

    def _control_loop(self):
        while self._running:
            now = time.time()
            tracking = self.vision.get_tracking_state()
            telem = self.comm.get_telemetry()

            with self._lock:
                self._prune_obstacles_unlocked(now)

                # 1. Update positions from Ground Anchor 0 if locked
                if tracking.get("anchor_locked"):
                    self._apply_anchor_transforms_unlocked()

                # 2. Autonomous Vector Navigation Pipeline
                rover = tracking.get("rover")
                hw_connected = telem.get("connected", False)
                hw_state = telem.get("state", "STANDBY")
                sonar_cm = int(telem.get("dist", 999))

                if self.autonomous_mode and self.target_screen_coords:
                    # Respect lower-layer Brooks Subsumption safety overrides cleanly
                    if hw_connected and hw_state in HARDWARE_SAFETY_STATES:
                        if (
                            rover
                            and self.docking_phase in ("IDLE", "NAVIGATING")
                            and (self._detour_coords is None or (now - self._detour_timestamp) >= 2.5)
                        ):
                            self._plan_detour_from_heading_unlocked(rover, sonar_cm, now)
                        if hw_state == "OBSTACLE_HALT":
                            self.mission_status = "Layer 0 reflex halt: obstacle mapped, bypass detour armed"
                        else:
                            self.mission_status = f"Layer 1 radar avoidance active ({hw_state}) — detour armed"
                    elif self.docking_phase in ("IDLE", "NAVIGATING"):
                        if not rover:
                            self.comm.send_command("S")
                            self._is_turning = False
                            self._proactive_hits = 0
                            self.mission_status = "Awaiting ArUco tag 42 pose lock"
                        else:
                            rx, ry, ryaw = rover["x"], rover["y"], rover["yaw"]
                            final_tx, final_ty = self.target_screen_coords
                            final_dist = math.hypot(final_tx - rx, final_ty - ry)

                            if self.docking_phase == "IDLE":
                                self.docking_phase = "NAVIGATING"

                            if final_dist < DOCKING_TOLERANCE_PX:
                                self.comm.send_command("S")
                                self._is_turning = False
                                self._clear_detour_unlocked(now)
                                self.docking_phase = "VERIFYING_ALIGNMENT"
                                self.docking_timestamp = now
                                self.mission_status = f"Verifying dock alignment at {self.active_station}"
                            else:
                                # Clear active detour once reached or timed out
                                if self._detour_coords is not None:
                                    det_dist = math.hypot(
                                        self._detour_coords[0] - rx,
                                        self._detour_coords[1] - ry
                                    )
                                    if (
                                        det_dist < DETOUR_ARRIVAL_PX
                                        or (now - self._detour_timestamp) > DETOUR_TIMEOUT_SEC
                                    ):
                                        self._clear_detour_unlocked(now)

                                # Proactive Layer 2 obstacle routing (mapped obstacles OR early sonar <= 28cm)
                                if (
                                    self._detour_coords is None
                                    and (now - self._detour_cleared_at) >= DETOUR_REPLAN_COOLDOWN_SEC
                                ):
                                    blocking_obs = None
                                    best_t = 2.0
                                    for obs in self._obstacles:
                                        hits, t_val = self._segment_hits_obstacle(
                                            rx, ry, final_tx, final_ty,
                                            obs["x"], obs["y"], OBSTACLE_CLEARANCE_PX
                                        )
                                        if hits and t_val < best_t:
                                            best_t = t_val
                                            blocking_obs = obs

                                    if blocking_obs is not None:
                                        self._plan_detour_around_obstacle_unlocked(
                                            rx, ry, final_tx, final_ty, blocking_obs, now
                                        )
                                    elif (
                                        hw_connected
                                        and hw_state in ("NAVIGATING", "STANDBY")
                                        and final_dist > DOCKING_TOLERANCE_PX + 40.0
                                        and 2 <= sonar_cm <= PROACTIVE_AVOID_CM
                                    ):
                                        direct_angle = math.atan2(final_ty - ry, final_tx - rx)
                                        direct_err_deg = math.degrees(math.atan2(
                                            math.sin(direct_angle - ryaw),
                                            math.cos(direct_angle - ryaw)
                                        ))
                                        if not self._is_turning and abs(direct_err_deg) <= HEADING_ENTER_TURN_DEG:
                                            self._proactive_hits += 1
                                            if self._proactive_hits >= PROACTIVE_CONFIRM_TICKS:
                                                self._proactive_hits = 0
                                                self._plan_detour_from_heading_unlocked(rover, sonar_cm, now)
                                        else:
                                            self._proactive_hits = 0
                                    else:
                                        self._proactive_hits = 0

                                navigating_detour = self._detour_coords is not None
                                tx, ty = self._detour_coords if navigating_detour else (final_tx, final_ty)

                                dx = tx - rx
                                dy = ty - ry
                                dist = math.hypot(dx, dy)
                                target_angle = math.atan2(dy, dx)
                                heading_err = math.atan2(
                                    math.sin(target_angle - ryaw),
                                    math.cos(target_angle - ryaw)
                                )
                                err_deg = math.degrees(heading_err)

                                if (
                                    not navigating_detour
                                    and dist <= REVERSE_DOCK_DIST_PX
                                    and abs(err_deg) >= REVERSE_DOCK_ERR_DEG
                                ):
                                    # Smart Reverse Docking: target is close & directly behind -> back straight in!
                                    self._is_turning = False
                                    if self._motion_cycle_start == 0.0:
                                        self._motion_cycle_start = now
                                    cycle_dur = APPROACH_PULSE_SEC + APPROACH_SETTLE_SEC
                                    if ((now - self._motion_cycle_start) % cycle_dur) < APPROACH_PULSE_SEC:
                                        self.comm.send_command("B")
                                    else:
                                        self.comm.send_command("S")
                                    self.mission_status = (
                                        f"Reverse-docking into {self.active_station} ({dist:.0f} px)"
                                    )
                                else:
                                    # Hysteresis + Pulse-and-Settle steering prevents camera-lag overshoot
                                    if self._is_turning:
                                        if abs(err_deg) < HEADING_EXIT_TURN_DEG:
                                            self._is_turning = False
                                            self._motion_cycle_start = now
                                    else:
                                        if abs(err_deg) > HEADING_ENTER_TURN_DEG:
                                            self._is_turning = True
                                            self._turn_cycle_start = now

                                    if self._is_turning:
                                        pulse_dur = TURN_PULSE_COARSE_SEC if abs(err_deg) >= 50.0 else TURN_PULSE_FINE_SEC
                                        cycle_dur = pulse_dur + TURN_SETTLE_SEC
                                        phase_t = (now - self._turn_cycle_start) % cycle_dur
                                        if phase_t < pulse_dur:
                                            cmd = "R" if err_deg > 0 else "L"
                                            self.comm.send_command(cmd)
                                        else:
                                            # Brief brake so motion blur clears & camera catches up
                                            self.comm.send_command("S")
                                        if navigating_detour:
                                            self.mission_status = (
                                                f"Bypassing obstacle (detour, err {err_deg:+.1f} deg)"
                                            )
                                        else:
                                            self.mission_status = (
                                                f"Aligning heading toward {self.active_station} (err {err_deg:+.1f} deg)"
                                            )
                                    else:
                                        if not navigating_detour and dist <= APPROACH_SLOW_DIST_PX:
                                            # Gentle stepped final approach prevents overshooting the bay
                                            if self._motion_cycle_start == 0.0:
                                                self._motion_cycle_start = now
                                            cycle_dur = APPROACH_PULSE_SEC + APPROACH_SETTLE_SEC
                                            if ((now - self._motion_cycle_start) % cycle_dur) < APPROACH_PULSE_SEC:
                                                self.comm.send_command("F")
                                            else:
                                                self.comm.send_command("S")
                                        else:
                                            self._motion_cycle_start = 0.0
                                            self.comm.send_command("F")
                                        if navigating_detour:
                                            self.mission_status = (
                                                f"Sensor-fusion bypass around obstacle ({dist:.0f} px)"
                                            )
                                        elif self.is_route_active:
                                            self.mission_status = (
                                                f"Tour {self.route_index + 1}/{len(self.route_queue)} "
                                                f"to {self.active_station} ({dist:.0f} px)"
                                            )
                                        else:
                                            self.mission_status = (
                                                f"Cruising to {self.active_station} ({dist:.0f} px, err {err_deg:+.1f} deg)"
                                            )

                    elif self.docking_phase == "VERIFYING_ALIGNMENT":
                        self.comm.send_command("S")
                        # Re-engage navigation if coasting momentum carried rover past dock ring
                        drifted_off = False
                        if rover:
                            tx, ty = self.target_screen_coords
                            drift_dist = math.hypot(tx - rover["x"], ty - rover["y"])
                            if drift_dist > OVERSHOOT_REENGAGE_PX:
                                self.docking_phase = "NAVIGATING"
                                self.mission_status = f"Re-aligning with {self.active_station}"
                                drifted_off = True

                        if not drifted_off and (now - self.docking_timestamp >= VERIFY_HOLD_SEC):
                            self.comm.send_command("D")
                            self.docking_phase = "UNLOADING"
                            self.docking_timestamp = now
                            self.mission_status = f"Actuating payload ejector at {self.active_station}"

                    elif self.docking_phase == "UNLOADING":
                        # Do NOT spam 'S' here so firmware finishes its 1.6s extend+retract stroke cleanly
                        if now - self.docking_timestamp >= UNLOAD_FALLBACK_SEC:
                            if self.is_route_active:
                                self.docking_phase = "DWELLING"
                                self.docking_timestamp = now
                                self.dwell_remaining = self.dwell_time_sec
                                self.mission_status = (
                                    f"Dwelling at {self.active_station} ({self.dwell_remaining:.1f} s left)"
                                )
                            else:
                                self.docking_phase = "COMPLETE"
                                self.mission_status = f"Payload delivered at {self.active_station}"
                                self.target_screen_coords = None
                                self.custom_waypoint = None
                                self.custom_waypoint_world = None

                    elif self.docking_phase == "DWELLING":
                        self.comm.send_command("S")
                        elapsed = now - self.docking_timestamp
                        remaining = max(0.0, self.dwell_time_sec - elapsed)
                        self.dwell_remaining = remaining
                        self.mission_status = (
                            f"Dwelling at {self.active_station} ({remaining:.1f} s left)"
                        )
                        if remaining <= 0.0:
                            self._advance_route_unlocked()

            time.sleep(0.033)  # 30 Hz control cycle

    def _advance_route_unlocked(self):
        """Advances route queue to next station or completes tour."""
        found_next = False
        while self.route_index + 1 < len(self.route_queue):
            self.route_index += 1
            next_station = self.route_queue[self.route_index]
            if next_station in self.bays:
                self.active_station = next_station
                self.target_screen_coords = (self.bays[next_station][0], self.bays[next_station][1])
                self.docking_phase = "NAVIGATING"
                self.docking_timestamp = 0.0
                self.dwell_remaining = 0.0
                self._is_turning = False
                self._clear_detour_unlocked()
                self.mission_status = (
                    f"Tour stop {self.route_index + 1}/{len(self.route_queue)}: cruising to {next_station}"
                )
                found_next = True
                break

        if not found_next:
            total_stops = len(self.route_queue)
            self.is_route_active = False
            self.docking_phase = "COMPLETE"
            self.mission_status = f"Warehouse tour complete ({total_stops} stops visited)"
            self.target_screen_coords = None
            self.dwell_remaining = 0.0
            self._is_turning = False
            self.comm.send_command("S")

    def _apply_anchor_transforms_unlocked(self):
        """Synchronizes stations and custom waypoint to Ground Anchor physical frame."""
        for b_name, coords in list(self.bays.items()):
            if b_name not in self.bay_world_offsets:
                wpt = self.vision.screen_to_world(coords[0], coords[1])
                if wpt:
                    self.bay_world_offsets[b_name] = wpt

        for b_name, (wx, wy) in list(self.bay_world_offsets.items()):
            spt = self.vision.world_to_screen(wx, wy)
            if spt and b_name in self.bays:
                self.bays[b_name] = [spt[0], spt[1]]

        if self.custom_waypoint_world:
            spt = self.vision.world_to_screen(
                self.custom_waypoint_world[0],
                self.custom_waypoint_world[1]
            )
            if spt:
                self.custom_waypoint = spt
                if self.active_station.startswith("Custom"):
                    self.target_screen_coords = spt

        if self.active_station in self.bays and self.custom_waypoint is None and self.target_screen_coords is not None:
            self.target_screen_coords = (self.bays[self.active_station][0], self.bays[self.active_station][1])

    def _on_hardware_delivered(self):
        with self._lock:
            if self.docking_phase not in ("VERIFYING_ALIGNMENT", "UNLOADING"):
                return
            if self.is_route_active:
                self.docking_phase = "DWELLING"
                self.docking_timestamp = time.time()
                self.dwell_remaining = self.dwell_time_sec
                self.mission_status = f"Payload ACK confirmed, dwelling at {self.active_station}"
            else:
                self.docking_phase = "COMPLETE"
                self.mission_status = f"Payload delivered at {self.active_station} (hardware ACK)"
                self.target_screen_coords = None
                self.custom_waypoint = None
                self.custom_waypoint_world = None

    def _load_bays(self) -> Dict[str, List[int]]:
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, dict):
                    cleaned: Dict[str, List[int]] = {}
                    for k, v in data.items():
                        if (
                            isinstance(k, str) and k.strip() and
                            isinstance(v, (list, tuple)) and len(v) == 2 and
                            not isinstance(v[0], bool) and not isinstance(v[1], bool) and
                            isinstance(v[0], (int, float)) and isinstance(v[1], (int, float)) and
                            math.isfinite(v[0]) and math.isfinite(v[1])
                        ):
                            cx, cy = self._clamp_coords(int(round(v[0])), int(round(v[1])))
                            cleaned[k.strip()] = [cx, cy]
                    if cleaned:
                        return cleaned
            except Exception:
                pass
        return {k: list(v) for k, v in DEFAULT_BAYS.items()}

    def _save_bays_unlocked(self):
        tmp_path = f"{self.config_path}.tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8") as f:
                json.dump(self.bays, f, indent=2)
            os.replace(tmp_path, self.config_path)
        except Exception as e:
            print(f"[WMS] Failed to save bays: {e}")
            if os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass
