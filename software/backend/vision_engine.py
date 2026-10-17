"""
==============================================================================
Module:  VisionEngine (ArUco Optical Tracking & Ground Anchor World Lock)
Project: Cyber-AMR | Distributed Autonomous Intralogistics
Role:    Processes video frames, tracks Rover 42 and Anchor 0, generates MJPEG
==============================================================================
"""

import os
import sys

# Suppress FFmpeg C-level log spam completely
os.environ["OPENCV_FFMPEG_LOGLEVEL"] = "-8"
os.environ["OPENCV_LOG_LEVEL"] = "OFF"
os.environ["OPENCV_VIDEOIO_DEBUG"] = "0"

import cv2
import numpy as np
import time
import math
import socket
import threading
from urllib.parse import urlparse
from typing import Dict, Any, Optional, Tuple

ROVER_MARKER_ID  = 42
GROUND_ANCHOR_ID = 0

def is_source_reachable(source: Any) -> bool:
    """Non-blocking TCP socket check for network camera to avoid FFmpeg -138 error spam."""
    if isinstance(source, int):
        return True
    if not isinstance(source, str) or not source.startswith("http"):
        return True
    try:
        p = urlparse(source)
        host = p.hostname
        port = p.port or 80
        if not host:
            return True
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.25)
        res = s.connect_ex((host, port))
        s.close()
        return res == 0
    except Exception:
        return False

class VisionEngine:
    def __init__(self, source: Any = 0, arena_w: int = 960, arena_h: int = 640):
        self.source = source
        self.arena_w = arena_w
        self.arena_h = arena_h

        # Silence internal OpenCV logger
        try:
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)
        except Exception:
            pass

        # ArUco Detector Setup
        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            self.legacy_aruco = False
        except AttributeError:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.legacy_aruco = True

        # Check camera reachability before attempting VideoCapture
        if not is_source_reachable(self.source):
            self.cap = None
            self.synthetic_mode = True
            print(f"[VISION] Network camera '{self.source}' is offline. Active: Arena Simulator.")
        else:
            try:
                self.cap = cv2.VideoCapture(self.source)
                self.synthetic_mode = not self.cap.isOpened()
            except Exception:
                self.cap = None
                self.synthetic_mode = True

        if self.synthetic_mode and self.cap is not None:
            print(f"[VISION] Camera source '{self.source}' not ready. Initializing Arena Simulator.")

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # State outputs
        self.latest_raw_frame: Optional[np.ndarray] = None
        self.latest_jpeg_bytes: Optional[bytes] = None

        self.rover_pose: Optional[Dict[str, Any]] = None      # {"x": int, "y": int, "yaw": float}
        self.anchor_pose: Optional[Dict[str, Any]] = None     # {"x": int, "y": int, "yaw": float, "last_seen": float}
        self.anchor_locked: bool = False

    def start(self):
        """Starts background frame grabber and optical detector thread."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def stop(self):
        """Releases video capture and terminates thread."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        if self.cap and self.cap.isOpened():
            try:
                self.cap.release()
            except Exception:
                pass

    def screen_to_world(self, screen_x: int, screen_y: int) -> Optional[Tuple[float, float]]:
        """Converts screen pixel (x, y) into Anchor 0 physical world coordinates."""
        if not self.anchor_locked or not self.anchor_pose:
            return None
        ax = self.anchor_pose["x"]
        ay = self.anchor_pose["y"]
        yaw = self.anchor_pose["yaw"]
        dx = screen_x - ax
        dy = screen_y - ay
        cos_a = math.cos(-yaw)
        sin_a = math.sin(-yaw)
        return (dx * cos_a - dy * sin_a, dx * sin_a + dy * cos_a)

    def world_to_screen(self, world_x: float, world_y: float) -> Optional[Tuple[int, int]]:
        """Converts Anchor 0 physical world coordinate back to current screen pixel."""
        if not self.anchor_locked or not self.anchor_pose:
            return None
        ax = self.anchor_pose["x"]
        ay = self.anchor_pose["y"]
        yaw = self.anchor_pose["yaw"]
        cos_a = math.cos(yaw)
        sin_a = math.sin(yaw)
        sx = int(ax + world_x * cos_a - world_y * sin_a)
        sy = int(ay + world_x * sin_a + world_y * cos_a)
        return (max(10, min(sx, self.arena_w - 10)), max(10, min(sy, self.arena_h - 10)))

    def get_tracking_state(self) -> Dict[str, Any]:
        """Returns JSON-serializable tracking payload for WebSocket client."""
        with self._lock:
            return {
                "rover": self.rover_pose,
                "anchor": self.anchor_pose,
                "anchor_locked": self.anchor_locked,
                "arena_w": self.arena_w,
                "arena_h": self.arena_h
            }

    def _capture_loop(self):
        dropped_frames = 0
        reconnect_check_counter = 0

        while self._running:
            now = time.time()

            if self.synthetic_mode:
                reconnect_check_counter += 1
                # Check quietly every 3 seconds (90 frames) without triggering FFmpeg log spam
                if reconnect_check_counter % 90 == 0:
                    if is_source_reachable(self.source):
                        try:
                            test_cap = cv2.VideoCapture(self.source)
                            if test_cap.isOpened():
                                if self.cap:
                                    self.cap.release()
                                self.cap = test_cap
                                self.synthetic_mode = False
                                print(f"[VISION] Connected to camera source: {self.source}")
                        except Exception:
                            pass

                # Render smooth dark arena simulator grid
                frame = np.full((self.arena_h, self.arena_w, 3), (20, 24, 32), dtype=np.uint8)
                for gx in range(0, self.arena_w, 60):
                    cv2.line(frame, (gx, 0), (gx, self.arena_h), (30, 36, 48), 1)
                for gy in range(0, self.arena_h, 60):
                    cv2.line(frame, (0, gy), (self.arena_w, gy), (30, 36, 48), 1)
                time.sleep(0.033)
            else:
                ret, raw = False, None
                try:
                    if self.cap and self.cap.isOpened():
                        ret, raw = self.cap.read()
                except Exception:
                    ret = False

                if ret and raw is not None:
                    dropped_frames = 0
                    frame = cv2.resize(raw, (self.arena_w, self.arena_h))
                else:
                    dropped_frames += 1
                    frame = np.full((self.arena_h, self.arena_w, 3), (20, 24, 32), dtype=np.uint8)
                    if dropped_frames >= 20:
                        # Revert quietly to simulator mode without spamming logs
                        try:
                            if self.cap:
                                self.cap.release()
                        except Exception:
                            pass
                        self.synthetic_mode = True
                        print(f"[VISION] Camera signal dropped. Reverting to Arena Simulator.")
                    time.sleep(0.033)

            # Detect ArUco markers
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.legacy_aruco:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
            else:
                corners, ids, _ = self.detector.detectMarkers(gray)

            detected_rover = None
            detected_anchor = None

            if ids is not None:
                ids_flat = list(ids.flatten())

                # 1. Ground Anchor ID: 0
                if GROUND_ANCHOR_ID in ids_flat:
                    ia = ids_flat.index(GROUND_ANCHOR_ID)
                    ca = corners[ia][0]
                    ax = int(np.mean(ca[:, 0]))
                    ay = int(np.mean(ca[:, 1]))
                    afx = int((ca[0][0] + ca[1][0]) / 2.0)
                    afy = int((ca[0][1] + ca[1][1]) / 2.0)
                    ayaw = math.atan2(afy - ay, afx - ax)
                    detected_anchor = {
                        "x": ax, "y": ay,
                        "yaw": ayaw,
                        "last_seen": now
                    }

                # 2. Rover Tag ID: 42
                if ROVER_MARKER_ID in ids_flat:
                    ir = ids_flat.index(ROVER_MARKER_ID)
                    cr = corners[ir][0]
                    rx = int(np.mean(cr[:, 0]))
                    ry = int(np.mean(cr[:, 1]))
                    rfx = int((cr[0][0] + cr[1][0]) / 2.0)
                    rfy = int((cr[0][1] + cr[1][1]) / 2.0)
                    ryaw = math.atan2(rfx - rx, -(rfy - ry)) if False else math.atan2(rfy - ry, rfx - rx)
                    detected_rover = {
                        "x": rx, "y": ry,
                        "yaw": ryaw
                    }

            # Encode clean MJPEG frame for web streaming
            success, buffer = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            jpeg_bytes = buffer.tobytes() if success else None

            with self._lock:
                self.latest_raw_frame = frame
                self.latest_jpeg_bytes = jpeg_bytes
                self.rover_pose = detected_rover

                if detected_anchor:
                    self.anchor_pose = detected_anchor
                    self.anchor_locked = True
                elif self.anchor_pose and (now - self.anchor_pose["last_seen"] > 3.0):
                    self.anchor_locked = False
