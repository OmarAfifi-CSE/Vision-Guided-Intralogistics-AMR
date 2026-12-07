"""
Vision-Guided-Intralogistics-AMR Supervisory Station
====================================================
Master Entrypoint: Launches FastAPI + Uvicorn server and automatically opens
the station as a Native Desktop Application (App-Mode Window).

Features:
  - Isolated Chromium Process: Clicking 'X' cleanly halts rover, releases camera, and stops server
  - Zero Browser Chrome (No URL bar, no tabs, native SCADA geometry)
  - Silent OpenCV logging (zero FFmpeg error spam)

Usage:
    python main.py
    python main.py http://192.168.4.2:4747/video
    python main.py 0
"""

import os
import sys

# Silence OpenCV FFmpeg logging before any imports
os.environ["OPENCV_FFMPEG_LOGLEVEL"] = "-8"
os.environ["OPENCV_LOG_LEVEL"] = "OFF"
os.environ["OPENCV_VIDEOIO_DEBUG"] = "0"

import time
import shutil
import tempfile
import subprocess
import webbrowser
import threading
import urllib.request
import urllib.error
import uvicorn

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CAM_CONFIG_PATH = os.path.join(BASE_DIR, "camera_config.txt")
HOST = "127.0.0.1"
PORT = int(os.environ.get("AMR_PORT", "8000"))


def _wait_for_server(base_url: str, timeout_sec: float = 8.0) -> bool:
    deadline = time.time() + timeout_sec
    health_url = f"{base_url}/api/health"
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(health_url, timeout=0.5) as resp:
                if resp.status == 200:
                    return True
        except Exception:
            time.sleep(0.15)
    return False


def _request_clean_shutdown(base_url: str):
    try:
        req = urllib.request.Request(f"{base_url}/api/shutdown", method="POST", data=b"")
        with urllib.request.urlopen(req, timeout=3.0):
            pass
    except Exception:
        pass


def launch_desktop_window(url: str = f"http://{HOST}:{PORT}"):
    """
    Launches a dedicated native desktop application window with zero browser
    chrome (no URL bar, no tabs, standalone window geometry).
    Monitors process: When the user clicks the 'X' button, cleanly halts the rover
    and terminates the backend server.
    """
    _wait_for_server(url)

    user_data_dir = os.path.join(tempfile.gettempdir(), "vision_amr_desktop_profile")
    os.makedirs(user_data_dir, exist_ok=True)
    # Clear stale Edge HTTP cache so CSS/JS updates always render immediately
    for cache_sub in ("Default/Cache", "Default/Code Cache"):
        shutil.rmtree(os.path.join(user_data_dir, cache_sub), ignore_errors=True)

    candidates = [
        os.path.expandvars(r"%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"),
        os.path.expandvars(r"%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"),
        os.path.expandvars(r"%ProgramFiles%\Google\Chrome\Application\chrome.exe"),
        os.path.expandvars(r"%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"),
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
        "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
        shutil.which("msedge"),
        shutil.which("google-chrome"),
        shutil.which("chromium"),
        shutil.which("chromium-browser"),
        shutil.which("chrome"),
    ]

    for exe in candidates:
        if exe and os.path.isfile(exe):
            print(f"\n[VISION-AMR] Launching Native Desktop App Window ({os.path.basename(exe)}) ...")
            try:
                proc = subprocess.Popen([
                    exe,
                    f"--app={url}",
                    f"--user-data-dir={user_data_dir}",
                    "--no-first-run",
                    "--no-default-browser-check",
                    "--disable-sync",
                    "--window-size=1440,790",
                    "--window-position=48,12"
                ])

                proc.wait()
                print("\n[VISION-AMR] Desktop window closed by operator.")
                print("[VISION-AMR] Stopping rover and shutting down backend cleanly...")
                _request_clean_shutdown(url)
                time.sleep(0.35)
                os._exit(0)
            except Exception as e:
                print(f"[VISION-AMR] App-mode launch warning: {e}")

    # Fallback if no Chromium browser found
    print(f"\n[VISION-AMR] Opening SCADA console in default browser at {url} ...")
    webbrowser.open(url)


def main():
    # Handle camera source passed via CLI
    if len(sys.argv) > 1:
        arg_src = sys.argv[1].strip()
        try:
            with open(CAM_CONFIG_PATH, "w", encoding="utf-8") as f:
                f.write(arg_src)
            print(f"[VISION-AMR] Configured camera source: {arg_src}")
        except Exception as e:
            print(f"[VISION-AMR] Could not save camera config: {e}")

    url = f"http://{HOST}:{PORT}"
    print("=" * 72)
    print("  VISION-GUIDED-INTRALOGISTICS-AMR | SUPERVISORY STATION")
    print("  Clean Architecture SCADA Operations Console")
    print("=" * 72)
    print(f"  [>] Operations Console URL: {url}")
    print("  [>] Background ArUco Vision Engine: Active")
    print("  [>] ESP32 UDP Telemetry Gateway (Port 8888): Active")
    print("  [>] Window 'X' button or Ctrl+C terminates server cleanly.")
    print("=" * 72)

    if os.environ.get("AMR_NO_BROWSER", "").lower() not in ("1", "true", "yes"):
        threading.Thread(target=launch_desktop_window, args=(url,), daemon=True).start()

    uvicorn.run("backend.server:app", host=HOST, port=PORT, log_level="info")


if __name__ == "__main__":
    main()
