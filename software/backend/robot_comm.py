"""
==============================================================================
Module:  RobotComm (ESP32 Wi-Fi UDP Telemetry & Command Engine)
Project: Cyber-AMR | Distributed Autonomous Intralogistics
Role:    Thread-safe non-blocking communication interface to ESP32 Rover
==============================================================================
"""

import socket
import time
import threading
from typing import Dict, Any, Callable, Optional

ESP32_DEFAULT_IP   = "192.168.4.1"
ESP32_DEFAULT_PORT = 8888

class RobotComm:
    def __init__(self, ip: str = ESP32_DEFAULT_IP, port: int = ESP32_DEFAULT_PORT):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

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

    def start(self):
        """Starts background listener thread for high-frequency telemetry."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._listen_loop, daemon=True)
        self._thread.start()

    def stop(self):
        """Stops background listener and dispatches emergency halt."""
        self.send_command('S')
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        try:
            self.sock.close()
        except Exception:
            pass

    def send_command(self, cmd: str) -> bool:
        """Dispatches an atomic single-byte control command to ESP32."""
        try:
            self.sock.sendto(cmd.encode(), (self.ip, self.port))
            return True
        except Exception:
            return False

    def get_telemetry(self) -> Dict[str, Any]:
        """Returns thread-safe snapshot of latest rover state."""
        with self._lock:
            data = self.telemetry.copy()
            data["connected"] = (time.time() - data["last_seen"]) < 1.0
            return data

    def _listen_loop(self):
        while self._running:
            try:
                raw_data, _ = self.sock.recvfrom(256)
                packet = raw_data.decode(errors='ignore').strip()
                now = time.time()

                if packet == "ACK_PAYLOAD_DELIVERED":
                    if self.on_payload_delivered:
                        self.on_payload_delivered()

                elif packet.startswith("TEL:"):
                    parts = packet[4:].split(',')
                    if len(parts) >= 5:
                        with self._lock:
                            self.telemetry["state"]     = parts[0]
                            self.telemetry["dist"]      = int(parts[1]) if parts[1].lstrip('-').isdigit() else 999
                            self.telemetry["enc_l"]     = int(parts[2]) if parts[2].isdigit() else 0
                            self.telemetry["enc_r"]     = int(parts[3]) if parts[3].isdigit() else 0
                            self.telemetry["heap"]      = int(parts[4]) if parts[4].isdigit() else 0
                            self.telemetry["last_seen"] = now

            except (BlockingIOError, socket.error):
                time.sleep(0.01)  # Yield CPU (100 Hz poll)
            except Exception:
                time.sleep(0.01)
