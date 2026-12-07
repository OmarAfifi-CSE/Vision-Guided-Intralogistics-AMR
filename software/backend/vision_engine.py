"""
==============================================================================
Module:  VisionEngine (ArUco Optical Tracking & Ground Anchor World Lock)
Project: Vision-Guided-Intralogistics-AMR | Distributed Autonomous Intralogistics
Role:    Processes video frames, tracks Rover 42 and Anchor 0, generates MJPEG
==============================================================================
"""

import os

# Suppress FFmpeg C-level log spam completely before OpenCV import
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
ANCHOR_TIMEOUT_SEC = 3.0
ROVER_HOLD_SEC = 0.22  # Bridge brief motion-blur frames without feeding stale yaw during turns


def is_source_reachable(source: Any) -> bool:
    """Non-blocking TCP socket check for network camera to avoid FFmpeg -138 error spam."""
    if isinstance(source, int):
        return True
    if not isinstance(source, str):
        return False
    lowered = source.strip().lower()
    if not lowered.startswith(("http://", "https://", "rtsp://")):
        return True
    s: Optional[socket.socket] = None
    try:
        p = urlparse(source)
        host = p.hostname
        default_port = 443 if lowered.startswith("https://") else (554 if lowered.startswith("rtsp://") else 80)
        port = p.port or default_port
        if not host:
            return False
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.25)
        res = s.connect_ex((host, port))
        return res == 0
    except OSError:
        return False
    finally:
        if s is not None:
            try:
                s.close()
            except OSError:
                pass


class VisionEngine:
    def __init__(self, source: Any = 0, arena_w: int = 960, arena_h: int = 640):
        self.source = source
        self.arena_w = int(arena_w)
        self.arena_h = int(arena_h)

        # Silence internal OpenCV logger
        try:
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)
        except Exception:
            pass

        # ArUco Detector Setup (Tuned for real overhead DroidCam lighting, distance & motion blur)
        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
            self.aruco_params = cv2.aruco.DetectorParameters()
            self._tune_aruco_params(self.aruco_params)
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            self.legacy_aruco = False
        except AttributeError:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self._tune_aruco_params(self.aruco_params)
            self.detector = None
            self.legacy_aruco = True

        # Local contrast enhancer fallback for glare / low-contrast indoor lighting
        self._clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

        # Pre-build crisp graphite simulator backdrop once (avoids redundant 30 Hz CPU encoding)
        self._synthetic_frame = self._build_synthetic_backdrop()
        ok, buf = cv2.imencode(".jpg", self._synthetic_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        self._synthetic_jpeg: Optional[bytes] = buf.tobytes() if ok else None

        # Check camera reachability before attempting VideoCapture
        if not is_source_reachable(self.source):
            self.cap = None
            self.synthetic_mode = True
            print(f"[VISION] Network camera '{self.source}' is offline. Active: Arena Simulator.")
        else:
            try:
                self.cap = cv2.VideoCapture(self.source)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Minimize DroidCam MJPEG stream lag
                self.synthetic_mode = not self.cap.isOpened()
            except Exception:
                self.cap = None
                self.synthetic_mode = True

        if self.synthetic_mode and self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
            print(f"[VISION] Camera source '{self.source}' not ready. Initializing Arena Simulator.")

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # State outputs
        self.latest_raw_frame: Optional[np.ndarray] = self._synthetic_frame
        self.latest_jpeg_bytes: Optional[bytes] = self._synthetic_jpeg

        self.rover_pose: Optional[Dict[str, Any]] = None      # {"x": int, "y": int, "yaw": float}
        self._rover_last_seen: float = 0.0
        self.anchor_pose: Optional[Dict[str, Any]] = None     # {"x": int, "y": int, "yaw": float, "last_seen": float}
        self.anchor_locked: bool = False

    @staticmethod
    def _tune_aruco_params(params: Any):
        """Tolerant multi-scale ArUco thresholds for overhead smartphone cameras."""
        try:
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 35
            params.adaptiveThreshWinSizeStep = 8
            params.adaptiveThreshConstant = 7
            params.minMarkerPerimeterRate = 0.015
            params.maxMarkerPerimeterRate = 4.0
            params.polygonalApproxAccuracyRate = 0.05
            params.perspectiveRemoveIgnoredMarginPerCell = 0.2
            params.errorCorrectionRate = 0.8
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        except Exception:
            pass

    def _detect_markers(self, gray: np.ndarray):
        if self.legacy_aruco:
            return cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        return self.detector.detectMarkers(gray)

    @property
    def is_running(self) -> bool:
        return self._running

    def _build_synthetic_backdrop(self) -> np.ndarray:
        """Generates a clean technical coordinate grid for offline simulator mode."""
        # Stepped graphite matching Console --color-paper-3 (BGR: 24, 21, 19)
        frame = np.full((self.arena_h, self.arena_w, 3), (24, 21, 19), dtype=np.uint8)
        minor_color = (34, 31, 29)
        major_color = (46, 42, 39)

        for gx in range(0, self.arena_w, 40):
            col = major_color if (gx % 160 == 0) else minor_color
            cv2.line(frame, (gx, 0), (gx, self.arena_h), col, 1)
        for gy in range(0, self.arena_h, 40):
            col = major_color if (gy % 160 == 0) else minor_color
            cv2.line(frame, (0, gy), (self.arena_w, gy), col, 1)

        # Center alignment reticle ticks
        cx, cy = self.arena_w // 2, self.arena_h // 2
        cv2.line(frame, (cx - 14, cy), (cx + 14, cy), (70, 66, 62), 1)
        cv2.line(frame, (cx, cy - 14), (cx, cy + 14), (70, 66, 62), 1)
        return frame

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
            self._thread.join(timeout=1.0)
        if self.cap and self.cap.isOpened():
            try:
                self.cap.release()
            except Exception:
                pass
        self.cap = None

    def get_latest_jpeg(self) -> Optional[bytes]:
        """Returns the latest encoded MJPEG frame bytes safely."""
        with self._lock:
            return self.latest_jpeg_bytes

    def screen_to_world(self, screen_x: int, screen_y: int) -> Optional[Tuple[float, float]]:
        """Converts screen pixel (x, y) into Anchor 0 physical world coordinates."""
        with self._lock:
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
        with self._lock:
            if not self.anchor_locked or not self.anchor_pose:
                return None
            ax = self.anchor_pose["x"]
            ay = self.anchor_pose["y"]
            yaw = self.anchor_pose["yaw"]

        cos_a = math.cos(yaw)
        sin_a = math.sin(yaw)
        sx = int(round(ax + world_x * cos_a - world_y * sin_a))
        sy = int(round(ay + world_x * sin_a + world_y * cos_a))
        return (
            max(20, min(sx, self.arena_w - 20)),
            max(20, min(sy, self.arena_h - 20)),
        )

    def get_tracking_state(self) -> Dict[str, Any]:
        """Returns JSON-serializable tracking payload snapshot for WebSocket clients."""
        with self._lock:
            return {
                "rover": self.rover_pose.copy() if self.rover_pose else None,
                "anchor": self.anchor_pose.copy() if self.anchor_pose else None,
                "anchor_locked": self.anchor_locked,
                "synthetic_mode": self.synthetic_mode,
                "camera_source": str(self.source),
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
                # Quietly probe camera availability every ~3 seconds
                if reconnect_check_counter >= 90:
                    reconnect_check_counter = 0
                    if is_source_reachable(self.source):
                        try:
                            test_cap = cv2.VideoCapture(self.source)
                            test_cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                            if test_cap.isOpened():
                                if self.cap:
                                    self.cap.release()
                                self.cap = test_cap
                                dropped_frames = 0
                                with self._lock:
                                    self.synthetic_mode = False
                                print(f"[VISION] Connected to camera source: {self.source}")
                                continue
                            test_cap.release()
                        except Exception:
                            pass

                with self._lock:
                    self.latest_raw_frame = self._synthetic_frame
                    self.latest_jpeg_bytes = self._synthetic_jpeg
                    self.rover_pose = None
                    if self.anchor_pose and (now - self.anchor_pose["last_seen"] > ANCHOR_TIMEOUT_SEC):
                        self.anchor_locked = False
                        self.anchor_pose = None
                time.sleep(0.033)
                continue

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
                if dropped_frames >= 20:
                    try:
                        if self.cap:
                            self.cap.release()
                    except Exception:
                        pass
                    self.cap = None
                    dropped_frames = 0
                    with self._lock:
                        self.synthetic_mode = True
                        self.latest_raw_frame = self._synthetic_frame
                        self.latest_jpeg_bytes = self._synthetic_jpeg
                        self.rover_pose = None
                    print("[VISION] Camera signal dropped. Reverting to Arena Simulator.")
                time.sleep(0.033)
                continue

            # Detect ArUco markers on live optical frame (with fast CLAHE fallback for glare/shadows)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self._detect_markers(gray)
            ids_flat = [int(i) for i in ids.flatten()] if ids is not None else []

            if ROVER_MARKER_ID not in ids_flat:
                enhanced = self._clahe.apply(gray)
                c2, i2, _ = self._detect_markers(enhanced)
                if i2 is not None:
                    i2_flat = [int(i) for i in i2.flatten()]
                    if ROVER_MARKER_ID in i2_flat or (GROUND_ANCHOR_ID in i2_flat and GROUND_ANCHOR_ID not in ids_flat):
                        corners, ids, ids_flat = c2, i2, i2_flat

            detected_rover = None
            detected_anchor = None

            if ids_flat:

                # 1. Ground Anchor ID: 0
                if GROUND_ANCHOR_ID in ids_flat:
                    ia = ids_flat.index(GROUND_ANCHOR_ID)
                    ca = corners[ia][0]
                    ax = int(round(float(np.mean(ca[:, 0]))))
                    ay = int(round(float(np.mean(ca[:, 1]))))
                    afx = float((ca[0][0] + ca[1][0]) / 2.0)
                    afy = float((ca[0][1] + ca[1][1]) / 2.0)
                    ayaw = math.atan2(afy - ay, afx - ax)
                    detected_anchor = {
                        "x": ax,
                        "y": ay,
                        "yaw": ayaw,
                        "last_seen": now
                    }

                # 2. Rover Tag ID: 42
                if ROVER_MARKER_ID in ids_flat:
                    ir = ids_flat.index(ROVER_MARKER_ID)
                    cr = corners[ir][0]
                    rx = int(round(float(np.mean(cr[:, 0]))))
                    ry = int(round(float(np.mean(cr[:, 1]))))
                    rfx = float((cr[0][0] + cr[1][0]) / 2.0)
                    rfy = float((cr[0][1] + cr[1][1]) / 2.0)
                    ryaw = math.atan2(rfy - ry, rfx - rx)
                    detected_rover = {
                        "x": rx,
                        "y": ry,
                        "yaw": ryaw
                    }

            # Encode clean MJPEG frame for web streaming
            success, buffer = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            jpeg_bytes = buffer.tobytes() if success else None

            with self._lock:
                self.latest_raw_frame = frame
                if jpeg_bytes is not None:
                    self.latest_jpeg_bytes = jpeg_bytes
                if detected_rover is not None:
                    self.rover_pose = detected_rover
                    self._rover_last_seen = now
                elif self.rover_pose is not None and (now - self._rover_last_seen) > ROVER_HOLD_SEC:
                    self.rover_pose = None

                if detected_anchor:
                    self.anchor_pose = detected_anchor
                    self.anchor_locked = True
                elif self.anchor_pose and (now - self.anchor_pose["last_seen"] > ANCHOR_TIMEOUT_SEC):
                    self.anchor_locked = False
                    self.anchor_pose = None
