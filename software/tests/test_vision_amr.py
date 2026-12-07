"""
Comprehensive Unit & Integration Regression Suite for Vision-Guided-Intralogistics-AMR
Covers:
  - RobotComm UDP binding, command validation, telemetry & ACK parsing
  - VisionEngine coordinate transform round-trips, thread-safety & synthetic mode
  - WMSCoordinator bay CRUD, bounds clamping, steering hysteresis, overshoot guard,
    hardware subsumption awareness, unloading ACK/timeout, and multi-stop tour FSM
  - FastAPI REST endpoints & WebSocket telemetry contract (including invalid/edge inputs)
"""

import os
import sys
import json
import math
import time
import socket
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

SOFTWARE_DIR = Path(__file__).resolve().parents[1]
if str(SOFTWARE_DIR) not in sys.path:
    sys.path.insert(0, str(SOFTWARE_DIR))

from fastapi.testclient import TestClient

from backend.robot_comm import RobotComm
from backend.vision_engine import VisionEngine, is_source_reachable
from backend.wms_coordinator import (
    WMSCoordinator,
    DEFAULT_BAYS,
    DOCKING_TOLERANCE_PX,
    HEADING_ENTER_TURN_DEG,
    HEADING_EXIT_TURN_DEG,
)


class FakeComm:
    def __init__(self):
        self.commands = []
        self.on_payload_delivered = None
        self._telemetry = {
            "state": "STANDBY",
            "dist": 999,
            "enc_l": 0,
            "enc_r": 0,
            "heap": 240000,
            "last_seen": time.time(),
            "connected": False,
        }

    def send_command(self, cmd: str) -> bool:
        self.commands.append(cmd)
        return True

    def get_telemetry(self):
        return self._telemetry.copy()


class FakeVision:
    def __init__(self, arena_w=960, arena_h=640):
        self.arena_w = arena_w
        self.arena_h = arena_h
        self.anchor_locked = False
        self.anchor_pose = None
        self.rover_pose = None
        self.synthetic_mode = True

    def screen_to_world(self, sx, sy):
        if not self.anchor_locked or not self.anchor_pose:
            return None
        ax, ay, yaw = self.anchor_pose["x"], self.anchor_pose["y"], self.anchor_pose["yaw"]
        dx, dy = sx - ax, sy - ay
        return (dx * math.cos(-yaw) - dy * math.sin(-yaw), dx * math.sin(-yaw) + dy * math.cos(-yaw))

    def world_to_screen(self, wx, wy):
        if not self.anchor_locked or not self.anchor_pose:
            return None
        ax, ay, yaw = self.anchor_pose["x"], self.anchor_pose["y"], self.anchor_pose["yaw"]
        sx = int(round(ax + wx * math.cos(yaw) - wy * math.sin(yaw)))
        sy = int(round(ay + wx * math.sin(yaw) + wy * math.cos(yaw)))
        return (max(20, min(sx, self.arena_w - 20)), max(20, min(sy, self.arena_h - 20)))

    def get_tracking_state(self):
        return {
            "rover": self.rover_pose.copy() if self.rover_pose else None,
            "anchor": self.anchor_pose.copy() if self.anchor_pose else None,
            "anchor_locked": self.anchor_locked,
            "synthetic_mode": self.synthetic_mode,
            "camera_source": "sim",
            "arena_w": self.arena_w,
            "arena_h": self.arena_h,
        }


class TestRobotComm(unittest.TestCase):
    def test_command_validation_and_telemetry_parsing(self):
        comm = RobotComm(ip="127.0.0.1", port=8888)
        ack_received = []
        comm.on_payload_delivered = lambda: ack_received.append(True)
        try:
            self.assertGreater(comm.local_port, 0)
            self.assertTrue(comm.send_command("F"))
            self.assertTrue(comm.send_command("B"))
            self.assertTrue(comm.send_command("P"))
            self.assertFalse(comm.send_command("Z"))
            self.assertFalse(comm.send_command("FF"))
            self.assertFalse(comm.send_command(""))

            # Initially disconnected before any telemetry arrives
            self.assertFalse(comm.get_telemetry()["connected"])

            # Parse valid telemetry line & delivery ACK
            now = time.time()
            comm._parse_line("TEL:NAVIGATING,42,120,125,215040", now)
            comm._parse_line("ACK_PAYLOAD_DELIVERED", now)

            telem = comm.get_telemetry()
            self.assertTrue(telem["connected"])
            self.assertEqual(telem["state"], "NAVIGATING")
            self.assertEqual(telem["dist"], 42)
            self.assertEqual(telem["enc_l"], 120)
            self.assertEqual(telem["enc_r"], 125)
            self.assertEqual(telem["heap"], 215040)
            self.assertEqual(len(ack_received), 1)

            # Malformed telemetry line (including "--5") must never raise ValueError
            comm._parse_line("TEL:OBSTACLE_HALT,--5,nan,xyz,notnum", now)
            telem2 = comm.get_telemetry()
            self.assertEqual(telem2["state"], "OBSTACLE_HALT")
            self.assertEqual(telem2["dist"], 999)
            self.assertEqual(telem2["enc_l"], 0)
            self.assertEqual(telem2["enc_r"], 0)
            self.assertEqual(telem2["heap"], 0)

            # Stale telemetry transitions cleanly back to disconnected
            with comm._lock:
                comm.telemetry["last_seen"] = time.time() - 5.0
            self.assertFalse(comm.get_telemetry()["connected"])
        finally:
            comm.stop()


class TestVisionEngine(unittest.TestCase):
    def test_unreachable_network_falls_back_to_synthetic_mode(self):
        self.assertFalse(is_source_reachable("http://127.0.0.1:1/video"))
        vision = VisionEngine(source="http://127.0.0.1:1/video", arena_w=960, arena_h=640)
        self.assertTrue(vision.synthetic_mode)
        self.assertIsNotNone(vision.get_latest_jpeg())

        # Verify world<->screen round-trip under rotation
        with vision._lock:
            vision.anchor_locked = True
            vision.anchor_pose = {"x": 300, "y": 240, "yaw": math.radians(37.0), "last_seen": time.time()}

        wpt = vision.screen_to_world(640, 410)
        self.assertIsNotNone(wpt)
        spt = vision.world_to_screen(wpt[0], wpt[1])
        self.assertEqual(spt, (640, 410))


class TestWMSCoordinator(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.cfg = os.path.join(self.tmp.name, "bays_config.json")
        self.comm = FakeComm()
        self.vision = FakeVision()
        self.wms = WMSCoordinator(self.comm, self.vision, self.cfg)

    def tearDown(self):
        self.wms.stop()
        self.tmp.cleanup()

    def test_bay_crud_clamping_and_atomic_persistence(self):
        # Clamp extreme out-of-bounds coordinates
        cx, cy = self.wms.set_custom_waypoint(-500, 9999)
        self.assertEqual((cx, cy), (20, 620))

        # Save custom bay
        ok, saved_name = self.wms.save_custom_bay("Bay 3 (Cold)")
        self.assertTrue(ok)
        self.assertEqual(saved_name, "Bay 3 (Cold)")
        self.assertTrue(os.path.exists(self.cfg))

        # Reject duplicate name
        self.wms.set_custom_waypoint(300, 300)
        ok_dup, msg = self.wms.save_custom_bay("Bay 3 (Cold)")
        self.assertFalse(ok_dup)
        self.assertIn("already exists", msg)

        # Reject overly long name
        ok_long, _ = self.wms.save_custom_bay("X" * 50)
        self.assertFalse(ok_long)

        # Delete custom bay cleanly
        ok_del, _ = self.wms.delete_bay("Bay 3 (Cold)")
        self.assertTrue(ok_del)
        self.assertNotIn("Bay 3 (Cold)", self.wms.bays)

        # Prevent deleting the final remaining bay
        for name in list(self.wms.bays.keys())[1:]:
            self.wms.delete_bay(name)
        last_name = next(iter(self.wms.bays.keys()))
        ok_last, _ = self.wms.delete_bay(last_name)
        self.assertFalse(ok_last)

        # Reset restores all 4 defaults
        restored = self.wms.reset_default_bays()
        self.assertEqual(set(restored.keys()), set(DEFAULT_BAYS.keys()))

    def test_manual_override_disengages_autonomous_and_tour(self):
        self.assertTrue(self.wms.start_route(dwell_sec=3.0))
        self.assertTrue(self.wms.autonomous_mode)
        self.assertTrue(self.wms.is_route_active)

        self.assertTrue(self.wms.handle_manual_command("B"))
        self.assertFalse(self.wms.autonomous_mode)
        self.assertFalse(self.wms.is_route_active)
        self.assertEqual(self.comm.commands[-1], "B")

    def test_tour_idempotency_and_preview_match(self):
        state = self.wms.get_wms_state()
        preview = state["default_route_preview"]
        self.assertTrue(self.wms.start_route(dwell_sec=5.0))
        self.assertEqual(self.wms.route_queue, preview)
        self.wms.route_index = 2
        # Duplicate start without restart=True must NOT reset route_index
        self.assertTrue(self.wms.start_route(dwell_sec=5.0, restart=False))
        self.assertEqual(self.wms.route_index, 2)

    def test_hardware_ack_completes_unloading_and_advances_tour(self):
        self.wms.start_route(stations=["Loading Dock", "Bay 1 (Electronics)"], dwell_sec=2.0)
        self.wms.docking_phase = "UNLOADING"
        self.wms._on_hardware_delivered()
        self.assertEqual(self.wms.docking_phase, "DWELLING")
        self.assertEqual(self.wms.dwell_remaining, 2.0)

        # Spurious ACK outside VERIFYING/UNLOADING is ignored
        self.wms.docking_phase = "NAVIGATING"
        self.wms._on_hardware_delivered()
        self.assertEqual(self.wms.docking_phase, "NAVIGATING")

    def test_delete_bay_during_active_tour_never_deadlocks_or_skips(self):
        # Default tour: Loading Dock -> Inspection Dock -> Bay 1 -> Bay 2 -> Loading Dock
        self.assertTrue(self.wms.start_route(dwell_sec=3.0))
        self.wms.route_index = 1
        self.wms.active_station = "Inspection Dock"
        self.wms.target_screen_coords = tuple(self.wms.bays["Inspection Dock"])

        # Case 1: Deleting the currently active stop retargets cleanly to next stop (Bay 1)
        ok, _ = self.wms.delete_bay("Inspection Dock")
        self.assertTrue(ok)
        self.assertTrue(self.wms.is_route_active)
        self.assertEqual(self.wms.active_station, "Bay 1 (Electronics)")
        self.assertIsNotNone(self.wms.target_screen_coords)

        # Case 2: Deleting an earlier stop ("Loading Dock") shifts route_index so Bay 2 is never skipped
        self.wms.route_index = 1  # Now at Bay 1 (index 0 is Loading Dock, 1 is Bay 1, 2 is Bay 2, 3 is Loading Dock)
        ok2, _ = self.wms.delete_bay("Loading Dock")
        self.assertTrue(ok2)
        self.assertEqual(self.wms.route_queue, ["Bay 1 (Electronics)", "Bay 2 (Pharma)"])
        self.assertEqual(self.wms.route_index, 0)
        self.assertEqual(self.wms.active_station, "Bay 1 (Electronics)")

    def test_completed_custom_waypoint_not_resurrected_under_anchor_lock(self):
        self.vision.anchor_locked = True
        self.vision.anchor_pose = {"x": 200, "y": 200, "yaw": 0.0, "last_seen": time.time()}
        self.wms.set_custom_waypoint(500, 350)
        self.assertIsNotNone(self.wms.custom_waypoint_world)

        # Complete delivery via hardware ACK
        self.wms.docking_phase = "UNLOADING"
        self.wms._on_hardware_delivered()
        self.assertIsNone(self.wms.custom_waypoint_world)
        self.assertIsNone(self.wms.target_screen_coords)

        # Anchor transform tick must NOT resurrect custom_waypoint or target_screen_coords
        with self.wms._lock:
            self.wms._apply_anchor_transforms_unlocked()
        self.assertIsNone(self.wms.custom_waypoint)
        self.assertIsNone(self.wms.target_screen_coords)

    def test_update_bay_pos_after_complete_does_not_retarget_and_bad_json_survives(self):
        self.wms.docking_phase = "COMPLETE"
        self.wms.target_screen_coords = None
        pos = self.wms.update_bay_position("Bay 1 (Electronics)", 700, 200)
        self.assertEqual(pos, [700, 200])
        self.assertIsNone(self.wms.target_screen_coords)

        # Corrupt JSON with boolean/Infinity entries must fall back safely without raising
        with open(self.cfg, "w", encoding="utf-8") as f:
            f.write('{"Good": [100, 100], "BadBool": [true, 200], "BadInf": [1e500, 200]}')
        wms2 = WMSCoordinator(self.comm, self.vision, self.cfg)
        self.assertEqual(list(wms2.bays.keys()), ["Good"])

    def test_steering_hysteresis_and_subsumption_override_visibility(self):
        self.wms.select_station("Bay 1 (Electronics)")  # (820, 140)
        self.wms.start()
        try:
            # Place rover at (420, 140) facing +25 deg -> should enter turning ('L')
            self.vision.rover_pose = {"x": 420, "y": 140, "yaw": math.radians(-25.0)}
            time.sleep(0.08)
            self.assertIn("R", self.comm.commands)

            # Now simulate hardware Layer 0 obstacle halt
            self.comm._telemetry["connected"] = True
            self.comm._telemetry["state"] = "OBSTACLE_HALT"
            time.sleep(0.08)
            self.assertIn("Layer 0 reflex halt", self.wms.get_wms_state()["mission_status"])

            # Clear obstacle and test arrival inside DOCKING_TOLERANCE_PX
            self.comm._telemetry["state"] = "STANDBY"
            self.vision.rover_pose = {"x": 815, "y": 140, "yaw": 0.0}
            time.sleep(0.08)
            self.assertEqual(self.wms.get_wms_state()["docking_phase"], "VERIFYING_ALIGNMENT")
        finally:
            self.wms.stop()

    def test_smart_reverse_docking_on_close_overshoot(self):
        self.wms.select_station("Bay 1 (Electronics)")  # (820, 140)
        self.wms.start()
        try:
            # Rover overshot 90 px past Bay 1 facing away (yaw=0 -> target is dead behind at 180 deg)
            self.vision.rover_pose = {"x": 910, "y": 140, "yaw": 0.0}
            time.sleep(0.08)
            self.assertIn("B", self.comm.commands)
            self.assertIn("Reverse-docking", self.wms.get_wms_state()["mission_status"])
        finally:
            self.wms.stop()

    def test_sensor_fusion_obstacle_detour_bypasses_and_resumes_goal(self):
        self.wms.select_station("Bay 2 (Pharma)")  # (820, 500)
        self.wms.start()
        try:
            # Rover cruising Right (yaw=0) from (300, 400) hits an obstacle -> Layer 0 halt
            self.vision.rover_pose = {"x": 300, "y": 400, "yaw": 0.0}
            self.comm._telemetry["connected"] = True
            self.comm._telemetry["state"] = "OBSTACLE_HALT"
            time.sleep(0.08)
            self.assertIsNotNone(self.wms._detour_coords)
            # Symmetric cost chooses Right/lower bypass (y > 400) because Bay 2 is at y=500 (shorter path)
            self.assertGreater(self.wms._detour_coords[1], 400)

            # Once rover clears detour point, WMS resumes direct navigation to Bay 2
            dx, dy = self.wms._detour_coords
            self.comm._telemetry["state"] = "STANDBY"
            self.vision.rover_pose = {"x": dx, "y": dy, "yaw": 0.0}
            time.sleep(0.08)
            self.assertIsNone(self.wms._detour_coords)
        finally:
            self.wms.stop()

    def test_proactive_sonar_and_mapped_obstacle_avoidance(self):
        self.wms.select_station("Bay 2 (Pharma)")  # (820, 500)
        self.wms.start()
        try:
            # 1. Proactive early sonar detection (24 cm <= 28 cm) near bottom wall (y=500 -> wall at 640)
            self.vision.rover_pose = {"x": 300, "y": 500, "yaw": 0.0}
            self.comm._telemetry["connected"] = True
            self.comm._telemetry["state"] = "NAVIGATING"
            self.comm._telemetry["dist"] = 24
            time.sleep(0.14)
            state = self.wms.get_wms_state()
            self.assertIsNotNone(state["detour_coords"])
            self.assertEqual(len(state["obstacles"]), 1)
            self.assertEqual(state["obstacles"][0]["source"], "sensor")
            # Near bottom wall (y=500), open floor is above (smaller Y)
            self.assertLess(state["detour_coords"][1], 500)

            # 2. Clear and place a manual obstacle directly on the path (560, 500)
            self.wms.clear_obstacles()
            self.comm._telemetry["dist"] = 999
            action, obs_list = self.wms.toggle_obstacle(560, 500)
            self.assertEqual(action, "added")
            self.assertEqual(len(obs_list), 1)
            time.sleep(0.12)
            state2 = self.wms.get_wms_state()
            self.assertIsNotNone(state2["detour_coords"])
            self.assertLess(state2["detour_coords"][1], 500)

            # 3. Toggling near the same spot removes the obstacle
            action_rm, obs_after = self.wms.toggle_obstacle(565, 505)
            self.assertEqual(action_rm, "removed")
            self.assertEqual(len(obs_after), 0)
        finally:
            self.wms.stop()

    def test_symmetric_minimum_cost_detour_selection(self):
        # Case A: Near top wall (y=140 -> wall at 0), symmetric planner MUST bypass downward (Right of +X)
        self.wms.select_station("Bay 1 (Electronics)")  # (820, 140)
        with self.wms._lock:
            det_top = self.wms._plan_detour_around_obstacle_unlocked(
                300.0, 140.0, 820.0, 140.0, {"x": 560, "y": 140, "radius": 52, "source": "manual"}, time.time()
            )
        self.assertGreater(det_top[1], 140)

        # Case B: Center arena, target angled Left (upper Y) -> picks shorter upper bypass
        self.wms.set_custom_waypoint(820, 180)
        with self.wms._lock:
            det_left_goal = self.wms._plan_detour_from_heading_unlocked(
                {"x": 300, "y": 320, "yaw": 0.0}, 22, time.time()
            )
        self.assertLess(det_left_goal[1], 320)

        # Case C: Center arena, target angled Right (lower Y) -> picks shorter lower bypass (no Left bias!)
        self.wms.clear_obstacles()
        self.wms.set_custom_waypoint(820, 460)
        with self.wms._lock:
            det_right_goal = self.wms._plan_detour_from_heading_unlocked(
                {"x": 300, "y": 320, "yaw": 0.0}, 22, time.time()
            )
        self.assertGreater(det_right_goal[1], 320)


class TestFastAPIGateway(unittest.TestCase):
    def test_rest_validation_and_websocket_contract(self):
        import backend.server as srv

        # Isolate bays_config to a temp file so tests never touch repo config
        with tempfile.TemporaryDirectory() as tmpdir:
            orig_cfg = srv.wms.config_path
            orig_bays = {k: list(v) for k, v in srv.wms.bays.items()}
            srv.wms.config_path = os.path.join(tmpdir, "bays.json")
            try:
                with TestClient(srv.app) as client:
                    # Health & Snapshot endpoints
                    r = client.get("/api/health")
                    self.assertEqual(r.status_code, 200)
                    self.assertEqual(r.json()["status"], "ok")

                    r_snap = client.get("/api/snapshot")
                    self.assertEqual(r_snap.status_code, 200)
                    self.assertEqual(r_snap.headers["content-type"], "image/jpeg")

                    # Non-string bay name rejected cleanly with 400
                    r_bad_save = client.post("/api/save_bay", json={"name": 12345})
                    self.assertEqual(r_bad_save.status_code, 400)

                    # Invalid station returns 404
                    r_bad = client.post("/api/select_station?name=NonExistentBay")
                    self.assertEqual(r_bad.status_code, 404)

                    # NaN/invalid waypoint rejected cleanly with 400
                    r_nan = client.post("/api/custom_waypoint", json={"screen_x": "abc", "screen_y": 100})
                    self.assertEqual(r_nan.status_code, 400)

                    # Valid waypoint + save + delete lifecycle
                    r_wp = client.post("/api/custom_waypoint", json={"screen_x": 400, "screen_y": 300})
                    self.assertEqual(r_wp.status_code, 200)
                    r_save = client.post("/api/save_bay", json={"name": "Test Bay", "label": "QA"})
                    self.assertEqual(r_save.status_code, 200)
                    self.assertEqual(r_save.json()["bay"], "Test Bay (QA)")

                    r_del = client.post("/api/delete_bay", json={"name": "Test Bay (QA)"})
                    self.assertEqual(r_del.status_code, 200)

                    # Manual reverse command 'B' accepted & disengages autopilot
                    r_cmd = client.post("/api/command?cmd=B")
                    self.assertEqual(r_cmd.status_code, 200)
                    self.assertFalse(r_cmd.json()["autonomous"])

                    # Invalid command rejected with 400
                    r_bad_cmd = client.post("/api/command?cmd=Z")
                    self.assertEqual(r_bad_cmd.status_code, 400)

                    # Obstacle zone toggle add / remove / clear REST lifecycle
                    r_obs_add = client.post("/api/obstacle_zone", json={"screen_x": 480, "screen_y": 320})
                    self.assertEqual(r_obs_add.status_code, 200)
                    self.assertEqual(r_obs_add.json()["action"], "added")
                    self.assertEqual(len(r_obs_add.json()["obstacles"]), 1)

                    r_obs_clear = client.post("/api/obstacle_zone", json={"clear": True})
                    self.assertEqual(r_obs_clear.status_code, 200)
                    self.assertEqual(r_obs_clear.json()["action"], "cleared")
                    self.assertEqual(len(r_obs_clear.json()["obstacles"]), 0)

                    # WebSocket telemetry contract check
                    with client.websocket_connect("/ws/telemetry") as ws:
                        msg = json.loads(ws.receive_text())
                        for key in (
                            "bays",
                            "default_route_preview",
                            "synthetic_mode",
                            "hardware_telemetry",
                            "sonar_dist",
                            "nav_status",
                            "detour_coords",
                            "obstacles",
                        ):
                            self.assertIn(key, msg)
                        # When hardware is offline, sonar_dist must honestly be -1 (not 999!)
                        if not msg["hardware_telemetry"]["connected"]:
                            self.assertEqual(msg["sonar_dist"], -1)

                    # Root HTML served cleanly
                    r_home = client.get("/")
                    self.assertEqual(r_home.status_code, 200)
                    self.assertIn("Vision-Guided Intralogistics AMR", r_home.text)
            finally:
                srv.wms.config_path = orig_cfg
                srv.wms.bays = orig_bays


if __name__ == "__main__":
    unittest.main(verbosity=2)
