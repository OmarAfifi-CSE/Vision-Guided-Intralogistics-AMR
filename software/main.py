"""
Cyber-AMR Autonomous Intralogistics Supervisory Station
======================================================
Master Entrypoint: Launches FastAPI + Uvicorn server and automatically opens
the station as a Native Desktop Application (App-Mode Window).

Features:
  - Isolated Chromium Process: Clicking 'X' immediately terminates both window and server
  - Zero Browser Chrome (No URL bar, no tabs, native SCADA geometry)
  - Silent OpenCV logging (zero FFmpeg error spam)

Usage:
    python main.py
    python main.py http://10.248.170.70:4747/video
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
import subprocess
import webbrowser
import threading
import uvicorn

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CAM_CONFIG_PATH = os.path.join(BASE_DIR, "camera_config.txt")

def launch_desktop_window(url: str = "http://127.0.0.1:8000"):
    """
    Launches a dedicated native desktop application window with zero browser
    chrome (no URL bar, no tabs, standalone window geometry).
    Monitors process: When the user clicks the 'X' button, cleanly terminates Python!
    """
    time.sleep(1.2)

    # Isolated temporary profile directory ensures Edge/Chrome spawns a dedicated process
    temp_root = os.environ.get("TEMP", os.environ.get("TMP", "C:\\Temp"))
    user_data_dir = os.path.join(temp_root, "cyber_amr_desktop_profile")
    os.makedirs(user_data_dir, exist_ok=True)

    candidates = [
        os.path.expandvars(r"%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"),
        os.path.expandvars(r"%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"),
        os.path.expandvars(r"%ProgramFiles%\Google\Chrome\Application\chrome.exe"),
        os.path.expandvars(r"%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"),
        shutil.which("msedge"),
        shutil.which("chrome")
    ]

    for exe in candidates:
        if exe and os.path.isfile(exe):
            print(f"\n[CYBER-AMR] Launching Native Desktop App Window ({os.path.basename(exe)}) ...")
            try:
                proc = subprocess.Popen([
                    exe,
                    f"--app={url}",
                    f"--user-data-dir={user_data_dir}",
                    "--no-first-run",
                    "--no-default-browser-check",
                    "--disable-sync",
                    "--window-size=1480,880",
                    "--window-position=60,40"
                ])

                # Block until user closes the window with the 'X' button
                proc.wait()
                print("\n[CYBER-AMR] Desktop window closed by user ('X' button clicked).")
                print("[CYBER-AMR] Shutting down backend server cleanly...")
                time.sleep(0.2)
                os._exit(0)
            except Exception as e:
                print(f"[CYBER-AMR] App-mode launch warning: {e}")

    # Fallback if no Chromium browser found
    print(f"\n[CYBER-AMR] Opening modern SCADA dashboard at {url} ...")
    webbrowser.open(url)

def main():
    # Handle camera source passed via CLI
    if len(sys.argv) > 1:
        arg_src = sys.argv[1].strip()
        try:
            with open(CAM_CONFIG_PATH, "w") as f:
                f.write(arg_src)
            print(f"[CYBER-AMR] Configured camera source: {arg_src}")
        except Exception as e:
            print(f"[CYBER-AMR] Could not save camera config: {e}")

    print("=" * 72)
    print("  CYBER-AMR | AUTONOMOUS INTRALOGISTICS SUPERVISORY STATION")
    print("  High-Performance Clean Architecture SCADA Desktop Station")
    print("=" * 72)
    print("  [>] Desktop App Gateway starting on: http://127.0.0.1:8000")
    print("  [>] Background ArUco Vision Engine: Active")
    print("  [>] ESP32 UDP Telemetry Gateway (Port 8888): Active")
    print("  [>] Window 'X' button or Ctrl+C terminates server cleanly.")
    print("=" * 72)

    # Launch desktop application window in background thread
    threading.Thread(target=launch_desktop_window, daemon=True).start()

    # Run Uvicorn backend server
    uvicorn.run("backend.server:app", host="127.0.0.1", port=8000, log_level="info")

if __name__ == "__main__":
    main()
