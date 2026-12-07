"""
==============================================================================
Module:  RobotComm (ESP32 Wi-Fi UDP Telemetry & Command Engine)
Project: Vision-Guided-Intralogistics-AMR | Distributed Autonomous Intralogistics
Role:    Thread-safe non-blocking communication interface to ESP32 Rover
==============================================================================
"""

import os
import sys
import socket
import time
import threading
from typing import Dict, Any, Callable, Optional

ESP32_DEFAULT_IP   = os.environ.get("AMR_ESP32_IP", "192.168.4.1")
ESP32_DEFAULT_PORT = int(os.environ.get("AMR_ESP32_PORT", "8888"))

VALID_COMMANDS = frozenset({"F", "B", "L", "R", "S", "D", "P"})
TELEMETRY_TIMEOUT_SEC = 2.5
KEEPALIVE_INTERVAL_SEC = 0.5
SOCKET_REFRESH_SEC = 5.0


class RobotComm:
    def __init__(self, ip: str = ESP32_DEFAULT_IP, port: int = ESP32_DEFAULT_PORT):
        self.ip = ip
        self.port = port
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self.sock = self._create_udp_socket()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._last_tx_time: float = 0.0
        self._last_socket_refresh: float = time.time()

        self.telemetry: Dict[str, Any] = {
            "state": "STANDBY",
            "dist": 999,
            "enc_l": 0,
            "enc_r": 0,
            "heap": 0,
            "last_seen": 0.0,
            "connected": False
        }

        self.on_payload_delivered: Optional[Callable[[], None]] = None

    @staticmethod
    def _create_udp_socket() -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        # Explicitly bind ephemeral local port so Windows recvfrom() never raises WinError 10022
        try:
            sock.bind(("0.0.0.0", 0))
        except OSError:
            pass
        return sock

    def _refresh_socket(self):
        """Rebuilds UDP socket when link stays offline so SCADA auto-heals after rover power-cycles."""
        with self._send_lock:
            old_sock = self.sock
            self.sock = self._create_udp_socket()
            self._last_socket_refresh = time.time()
            try:
                old_sock.close()
            except OSError:
                pass

    @property
    def local_port(self) -> int:
        try:
            return int(self.sock.getsockname()[1])
        except OSError:
            return 0

    def start(self):
        """Starts background listener thread for high-frequency telemetry."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._listen_loop, daemon=True)
        self._thread.start()

    def stop(self):
        """Stops background listener and dispatches emergency halt."""
        self.send_command("S")
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        try:
            self.sock.close()
        except OSError:
            pass

    def send_command(self, cmd: str) -> bool:
        """Dispatches an atomic single-byte control command to ESP32."""
        if not isinstance(cmd, str) or len(cmd) != 1 or cmd not in VALID_COMMANDS:
            return False
        with self._send_lock:
            try:
                self.sock.sendto(cmd.encode("ascii"), (self.ip, self.port))
                self._last_tx_time = time.time()
                return True
            except OSError:
                return False

    def get_telemetry(self) -> Dict[str, Any]:
        """Returns thread-safe snapshot of latest rover state."""
        with self._lock:
            data = self.telemetry.copy()
            data["connected"] = (
                data["last_seen"] > 0.0 and
                (time.time() - data["last_seen"]) < TELEMETRY_TIMEOUT_SEC
            )
            return data

    @staticmethod
    def _safe_int(raw: str, default: int, allow_negative: bool = False) -> int:
        try:
            val = int(raw)
            if not allow_negative and val < 0:
                return default
            return val
        except (ValueError, TypeError):
            return default

    def _parse_line(self, line: str, now: float):
        if line == "ACK_PAYLOAD_DELIVERED":
            cb = self.on_payload_delivered
            if cb:
                cb()
            return

        if line.startswith("TEL:"):
            parts = line[4:].split(",")
            if len(parts) >= 5:
                state_str = parts[0].strip() or "UNKNOWN"
                dist_val = self._safe_int(parts[1].strip(), 999, allow_negative=True)
                enc_l_val = self._safe_int(parts[2].strip(), 0)
                enc_r_val = self._safe_int(parts[3].strip(), 0)
                heap_val = self._safe_int(parts[4].strip(), 0)
                with self._lock:
                    self.telemetry["state"] = state_str
                    self.telemetry["dist"] = dist_val
                    self.telemetry["enc_l"] = enc_l_val
                    self.telemetry["enc_r"] = enc_r_val
                    self.telemetry["heap"] = heap_val
                    self.telemetry["last_seen"] = now

    def _listen_loop(self):
        while self._running:
            now = time.time()
            # Keep master IP/port registered on ESP32 even during Standby or Manual idle
            if now - self._last_tx_time >= KEEPALIVE_INTERVAL_SEC:
                self.send_command("P")

            # Auto-heal stale Windows UDP socket if rover has been offline > 5s (no SCADA restart needed)
            with self._lock:
                last_seen = self.telemetry["last_seen"]
            offline = (last_seen == 0.0) or ((now - last_seen) >= TELEMETRY_TIMEOUT_SEC)
            if offline and (now - self._last_socket_refresh) >= SOCKET_REFRESH_SEC:
                self._refresh_socket()
                self.send_command("P")

            try:
                raw_data, _ = self.sock.recvfrom(512)
                packet = raw_data.decode("ascii", errors="ignore").strip()
                if packet:
                    recv_time = time.time()
                    for line in packet.splitlines():
                        cleaned = line.strip()
                        if cleaned:
                            self._parse_line(cleaned, recv_time)
            except (BlockingIOError, OSError):
                time.sleep(0.01)  # Yield CPU (100 Hz poll)
            except Exception:
                time.sleep(0.01)
