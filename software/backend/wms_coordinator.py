"""
==============================================================================
Module:  WMSCoordinator (Fleet Intralogistics & Closed-Loop Vector Controller)
Project: Cyber-AMR | Distributed Autonomous Intralogistics
Role:    Coordinates stations, missions, FSM, and sends vector navigation commands
==============================================================================
"""

import os
import json
import math
import time
import threading
from typing import Dict, Any, Optional, Tuple
from .robot_comm import RobotComm
from .vision_engine import VisionEngine

DOCKING_TOLERANCE_PX = 38

DEFAULT_BAYS = {
    "Loading Dock":        [140, 140],
    "Bay 1 (Electronics)": [820, 140],
    "Bay 2 (Pharma)":      [820, 500],
    "Inspection Dock":     [140, 500]
}

class WMSCoordinator:
    def __init__(self, comm: RobotComm, vision: VisionEngine, config_path: str):
        self.comm = comm
        self.vision = vision
        self.config_path = config_path

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self.bays: Dict[str, list] = self._load_bays()
        self.bay_world_offsets: Dict[str, Tuple[float, float]] = {}

        self.active_station: str = "Bay 1 (Electronics)"
        self.target_screen_coords: Optional[Tuple[int, int]] = tuple(self.bays.get(self.active_station, [820, 140]))
        self.custom_waypoint: Optional[Tuple[int, int]] = None
        self.custom_waypoint_world: Optional[Tuple[float, float]] = None

        self.autonomous_mode: bool = True
        self.docking_phase: str = "IDLE"
        self.docking_timestamp: float = 0.0
        self.mission_status: str = "SYSTEM ONLINE | STANDING BY"

        # Multi-Stop Tour / Milk-Run State Machine
        self.is_route_active: bool = False
        self.route_queue: list = []
        self.route_index: int = 0
        self.dwell_time_sec: float = 5.0
        self.dwell_remaining: float = 0.0

        # Register hardware payload acknowledgment callback
        self.comm.on_payload_delivered = self._on_hardware_delivered

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)

    def select_station(self, name: str):
        """Dispatches rover to a predefined docking bay."""
        with self._lock:
            if name in self.bays:
                self.is_route_active = False
                self.route_queue = []
                self.route_index = 0
                self.dwell_remaining = 0.0
                self.active_station = name
                self.custom_waypoint = None
                self.custom_waypoint_world = None
                self.target_screen_coords = tuple(self.bays[name])
                self.docking_phase = "IDLE"
                self.mission_status = f"CRUISING TO: {name}"

    def set_custom_waypoint(self, x: int, y: int):
        """Sets an arbitrary target destination on the arena floor."""
        with self._lock:
            self.is_route_active = False
            self.route_queue = []
            self.route_index = 0
            self.dwell_remaining = 0.0
            self.custom_waypoint = (x, y)
            self.target_screen_coords = (x, y)
            self.active_station = f"Custom Waypoint ({x}, {y})"
            self.docking_phase = "IDLE"
            self.mission_status = f"WAYPOINT TARGET DESIGNATED: ({x}, {y})"

            # Calculate world coordinate relative to Anchor 0 if active
            world_pt = self.vision.screen_to_world(x, y)
            self.custom_waypoint_world = world_pt

    def start_route(self, stations: Optional[list] = None, dwell_sec: float = 5.0, restart: bool = False) -> bool:
        """Initializes and begins autonomous multi-stop warehouse tour (Milk-Run)."""
        with self._lock:
            # Idempotency guard: prevent duplicate API calls/double-clicks from resetting mid-tour
            if self.is_route_active and not restart:
                return True

            if not isinstance(stations, (list, tuple)):
                stations = None

            if not stations:
                # Default 4-corner balanced sequence: Loading Dock -> Inspection Dock -> Bay 1 -> Bay 2 -> Loading Dock
                preferred = [
                    "Loading Dock",
                    "Inspection Dock",
                    "Bay 1 (Electronics)",
                    "Bay 2 (Pharma)",
                    "Loading Dock"
                ]
                stations = [b for b in preferred if b in self.bays]
                if not stations:
                    stations = list(self.bays.keys())
                    if len(stations) > 1:
                        stations.append(stations[0])

            valid = [s for s in stations if s in self.bays]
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
            self.dwell_time_sec = max(1.0, dwell_val)
            self.dwell_remaining = 0.0
            self.custom_waypoint = None
            self.custom_waypoint_world = None

            first_station = self.route_queue[0]
            self.active_station = first_station
            self.target_screen_coords = tuple(self.bays[first_station])
            self.docking_phase = "IDLE"
            self.autonomous_mode = True
            self.mission_status = f"WAREHOUSE TOUR INITIALIZED: CRUISING TO STOP 1/{len(self.route_queue)} [{first_station}]"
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
            self.comm.send_command('S')
            self.mission_status = "WAREHOUSE TOUR CANCELLED | STANDING BY"

    def save_custom_bay(self, bay_name: Optional[str] = None):
        """Converts active custom waypoint into a permanent docking station."""
        with self._lock:
            if not self.custom_waypoint:
                return
            if not bay_name:
                bay_name = f"Bay {len(self.bays) + 1} (Custom)"
            self.bays[bay_name] = [self.custom_waypoint[0], self.custom_waypoint[1]]
            self.active_station = bay_name
            self.target_screen_coords = tuple(self.custom_waypoint)
            if self.vision.anchor_locked and self.vision.anchor_pose:
                wpt = self.vision.screen_to_world(self.custom_waypoint[0], self.custom_waypoint[1])
                if wpt:
                    self.bay_world_offsets[bay_name] = wpt
            self.custom_waypoint = None
            self.custom_waypoint_world = None
            self._save_bays_unlocked()

    def update_bay_position(self, name: str, x: int, y: int):
        """Called when user drags and repositions a station on the interactive map."""
        with self._lock:
            if name in self.bays:
                self.bays[name] = [x, y]
                if self.active_station == name and self.custom_waypoint is None:
                    self.target_screen_coords = (x, y)
                # Immediately recalculate anchor world offset for THIS bay
                if self.vision.anchor_locked and self.vision.anchor_pose:
                    wpt = self.vision.screen_to_world(x, y)
                    if wpt:
                        self.bay_world_offsets[name] = wpt
                else:
                    if name in self.bay_world_offsets:
                        del self.bay_world_offsets[name]
                self._save_bays_unlocked()

    def set_autonomous_mode(self, enabled: bool):
        with self._lock:
            self.autonomous_mode = enabled
            if not enabled:
                self.is_route_active = False
                self.route_queue = []
                self.route_index = 0
                self.dwell_remaining = 0.0
            self.docking_phase = "IDLE"
            self.comm.send_command('S')
            self.mission_status = "AUTONOMOUS NAVIGATION ACTIVE" if enabled else "MANUAL TELEOPERATION READY"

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
            self.comm.send_command('S')
            self.mission_status = "MISSION CANCELLED | ROVER IN STANDBY"

    def get_wms_state(self) -> Dict[str, Any]:
        """Provides full operational telemetry state for UI clients."""
        with self._lock:
            return {
                "bays": self.bays,
                "active_station": self.active_station,
                "target_coords": self.target_screen_coords,
                "has_target": self.target_screen_coords is not None,
                "custom_waypoint": self.custom_waypoint,
                "autonomous_mode": self.autonomous_mode,
                "docking_phase": self.docking_phase,
                "mission_status": self.mission_status,
                "is_route_active": self.is_route_active,
                "route_queue": list(self.route_queue),
                "route_index": self.route_index,
                "dwell_remaining": round(self.dwell_remaining, 1),
                "dwell_total": self.dwell_time_sec
            }

    def _control_loop(self):
        while self._running:
            now = time.time()

            with self._lock:
                # 1. Update positions from Ground Anchor 0 if locked
                if self.vision.anchor_locked:
                    self._apply_anchor_transforms_unlocked()

                # 2. Autonomous Vector Navigation Pipeline
                tracking = self.vision.get_tracking_state()
                rover = tracking.get("rover")

                if self.autonomous_mode and self.target_screen_coords:
                    if self.docking_phase in ["IDLE", "NAVIGATING"]:
                        if not rover:
                            # Vision tag temporarily lost: brake immediately to prevent runaway collisions
                            self.comm.send_command('S')
                            self.mission_status = "VISION SEARCHING: AWAITING ROVER POSE LOCK..."
                        else:
                            rx, ry, ryaw = rover["x"], rover["y"], rover["yaw"]
                            tx, ty = self.target_screen_coords

                            dx = tx - rx
                            dy = ty - ry
                            dist = math.hypot(dx, dy)
                            target_angle = math.atan2(dy, dx)
                            heading_err = target_angle - ryaw

                            while heading_err > math.pi:  heading_err -= 2 * math.pi
                            while heading_err < -math.pi: heading_err += 2 * math.pi

                            err_deg = math.degrees(heading_err)

                            if self.docking_phase == "IDLE":
                                self.docking_phase = "NAVIGATING"
                                if self.is_route_active:
                                    self.mission_status = f"TOUR STOP [{self.route_index + 1}/{len(self.route_queue)}]: CRUISING TO {self.active_station}"
                                else:
                                    self.mission_status = f"EN ROUTE: {self.active_station}"

                            if dist < DOCKING_TOLERANCE_PX:
                                self.comm.send_command('S')
                                self.docking_phase = "VERIFYING_ALIGNMENT"
                                self.docking_timestamp = now
                                self.mission_status = f"STATION REACHED: VERIFYING DOCK AT {self.active_station}"
                            else:
                                if abs(err_deg) > 22.0:
                                    cmd = 'R' if err_deg > 0 else 'L'
                                    self.comm.send_command(cmd)
                                    self.mission_status = f"STEERING ALIGNMENT (Heading Err: {err_deg:.1f}°)"
                                else:
                                    self.comm.send_command('F')
                                    self.mission_status = f"CRUISING TO TARGET (Dist: {dist:.0f} px | Err: {err_deg:.1f}°)"

                    elif self.docking_phase == "VERIFYING_ALIGNMENT":
                        self.comm.send_command('S')
                        if now - self.docking_timestamp > 1.0:
                            self.comm.send_command('D')
                            self.docking_phase = "UNLOADING"
                            self.docking_timestamp = now
                            self.mission_status = f"DOCK ACTION AT {self.active_station}: ACTUATING SERVO..."

                    elif self.docking_phase == "UNLOADING":
                        self.comm.send_command('S')
                        if now - self.docking_timestamp > 1.5:
                            if self.is_route_active:
                                self.docking_phase = "DWELLING"
                                self.docking_timestamp = now
                                self.dwell_remaining = self.dwell_time_sec
                                self.mission_status = f"STATION DWELL [{self.active_station}]: {self.dwell_remaining:.1f}s REMAINING"
                            else:
                                self.docking_phase = "COMPLETE"
                                self.mission_status = f"CARGO DELIVERED SUCCESSFULLY AT {self.active_station}"
                                self.target_screen_coords = None
                                self.custom_waypoint = None

                    elif self.docking_phase == "DWELLING":
                        self.comm.send_command('S')
                        elapsed = now - self.docking_timestamp
                        remaining = max(0.0, self.dwell_time_sec - elapsed)
                        self.dwell_remaining = remaining
                        self.mission_status = f"STATION DWELL [{self.active_station}]: {remaining:.1f}s REMAINING"
                        if remaining <= 0:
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
                self.target_screen_coords = tuple(self.bays[next_station])
                self.docking_phase = "NAVIGATING"
                self.docking_timestamp = 0.0
                self.dwell_remaining = 0.0
                self.mission_status = f"TOUR STOP [{self.route_index + 1}/{len(self.route_queue)}]: CRUISING TO {next_station}"
                found_next = True
                break

        if not found_next:
            total_stops = len(self.route_queue)
            self.is_route_active = False
            self.docking_phase = "COMPLETE"
            self.mission_status = f"WAREHOUSE TOUR COMPLETED SUCCESSFULLY ({total_stops} STATIONS VISITED)"
            self.target_screen_coords = None
            self.dwell_remaining = 0.0
            self.comm.send_command('S')

    def _apply_anchor_transforms_unlocked(self):
        """Synchronizes stations and custom waypoint to Ground Anchor physical frame."""
        if not self.vision.anchor_locked or not self.vision.anchor_pose:
            return

        # Ensure all bays have a valid world offset relative to Anchor 0
        for b_name, (bx, by) in self.bays.items():
            if b_name not in self.bay_world_offsets:
                wpt = self.vision.screen_to_world(bx, by)
                if wpt:
                    self.bay_world_offsets[b_name] = wpt

        # Re-project world offsets back to screen pixel coordinates
        for b_name, (wx, wy) in self.bay_world_offsets.items():
            spt = self.vision.world_to_screen(wx, wy)
            if spt and b_name in self.bays:
                self.bays[b_name] = [spt[0], spt[1]]

        # Custom waypoint
        if self.custom_waypoint_world:
            spt = self.vision.world_to_screen(self.custom_waypoint_world[0], self.custom_waypoint_world[1])
            if spt:
                self.custom_waypoint = spt
                if self.active_station.startswith("Custom"):
                    self.target_screen_coords = spt

        if self.active_station in self.bays and self.custom_waypoint is None:
            self.target_screen_coords = tuple(self.bays[self.active_station])

    def _update_anchor_offsets_unlocked(self):
        self.bay_world_offsets.clear()
        for b_name, (bx, by) in self.bays.items():
            wpt = self.vision.screen_to_world(bx, by)
            if wpt: self.bay_world_offsets[b_name] = wpt

    def _on_hardware_delivered(self):
        with self._lock:
            # Reject spurious sensor triggers during transit
            if self.docking_phase not in ["VERIFYING_ALIGNMENT", "UNLOADING"]:
                return
            if self.is_route_active:
                self.docking_phase = "DWELLING"
                self.docking_timestamp = time.time()
                self.dwell_remaining = self.dwell_time_sec
                self.mission_status = f"PAYLOAD CONFIRMED | DWELLING AT {self.active_station}"
            else:
                self.docking_phase = "COMPLETE"
                self.mission_status = "CARGO DELIVERED (CONFIRMED BY ON-BOARD SENSORS)"
                self.target_screen_coords = None
                self.custom_waypoint = None

    def _load_bays(self) -> Dict[str, list]:
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r") as f:
                    data = json.load(f)
                    if isinstance(data, dict) and len(data) >= 1:
                        return data
            except Exception:
                pass
        return DEFAULT_BAYS.copy()

    def _save_bays_unlocked(self):
        try:
            with open(self.config_path, "w") as f:
                json.dump(self.bays, f, indent=2)
        except Exception as e:
            print(f"[WMS] Failed to save bays: {e}")
