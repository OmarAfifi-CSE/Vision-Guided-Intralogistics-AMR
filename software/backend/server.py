"""
Cyber-AMR WMS Supervisory Station - FastAPI Application Server
=============================================================
Clean Architecture API Gateway, WebSockets Telemetry & Static Web Asset Host
"""

import os
import sys
import time
import json
import math
import asyncio
from typing import Optional, Dict, Any

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Query, Body, Request
from fastapi.responses import StreamingResponse
from fastapi.staticfiles import StaticFiles

from backend.robot_comm import RobotComm
from backend.vision_engine import VisionEngine
from backend.wms_coordinator import WMSCoordinator

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONTEND_DIR = os.path.join(BASE_DIR, "frontend")
CAM_CONFIG_PATH = os.path.join(BASE_DIR, "camera_config.txt")
CONFIG_PATH = os.path.join(BASE_DIR, "bays_config.json")

# Read camera source if configured
camera_source = 0
if os.path.exists(CAM_CONFIG_PATH):
    try:
        with open(CAM_CONFIG_PATH, "r") as f:
            saved = f.read().strip()
            if saved:
                camera_source = int(saved) if saved.isdigit() else saved
    except Exception:
        pass

# Initialize Core Domain Services
comm = RobotComm()
vision = VisionEngine(source=camera_source, arena_w=960, arena_h=640)
wms = WMSCoordinator(comm=comm, vision=vision, config_path=CONFIG_PATH)

app = FastAPI(title="Cyber-AMR WMS Supervisory Station")

@app.on_event("startup")
async def startup_event():
    comm.start()
    vision.start()
    wms.start()
    print("[SERVER] Cyber-AMR Core Robotics Engines Initialized.")

@app.on_event("shutdown")
async def shutdown_event():
    wms.stop()
    vision.stop()
    comm.stop()
    print("[SERVER] Cyber-AMR Closed Cleanly.")

# Video MJPEG Stream Endpoint
@app.get("/video_feed")
def video_feed():
    def frame_stream():
        while True:
            if vision.latest_jpeg_bytes is not None:
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + vision.latest_jpeg_bytes + b'\r\n')
            time.sleep(0.033)
    return StreamingResponse(frame_stream(), media_type="multipart/x-mixed-replace; boundary=frame")

# WebSocket Telemetry Stream (30 Hz)
@app.websocket("/ws/telemetry")
async def websocket_telemetry(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            telem = comm.get_telemetry()
            tracking = vision.get_tracking_state()
            wms_state = wms.get_wms_state()

            rover = tracking.get("rover")
            anchor = tracking.get("anchor")

            # Format bays dictionary for UI consumption
            bays_dict = {}
            for name, coords in wms_state.get("bays", {}).items():
                label = ""
                if "(" in name and ")" in name:
                    label = name.split("(")[1].split(")")[0]
                bays_dict[name] = {
                    "screen_pos": list(coords),
                    "label": label or "Warehouse Dock"
                }

            payload = {
                "rover_screen_pos": [rover["x"], rover["y"]] if rover else None,
                "rover_screen_angle": math.degrees(rover["yaw"]) if rover else 0.0,
                "anchor_screen_pos": [anchor["x"], anchor["y"]] if anchor else None,
                "anchor_screen_angle": math.degrees(anchor["yaw"]) if anchor else 0.0,
                "anchor_locked": tracking.get("anchor_locked", False),

                "active_station": wms_state.get("active_station"),
                "has_target": wms_state.get("has_target", False),
                "target_coords": list(wms_state.get("target_coords")) if wms_state.get("target_coords") else None,
                "custom_waypoint": list(wms_state.get("custom_waypoint")) if wms_state.get("custom_waypoint") else None,
                "bays": bays_dict,
                "nav_status": wms_state.get("mission_status"),
                "manual_mode": not wms_state.get("autonomous_mode", True),

                # Multi-Stop Tour Telemetry
                "is_route_active": wms_state.get("is_route_active", False),
                "route_queue": wms_state.get("route_queue", []),
                "route_index": wms_state.get("route_index", 0),
                "dwell_remaining": wms_state.get("dwell_remaining", 0.0),
                "dwell_total": wms_state.get("dwell_total", 5.0),
                "docking_phase": wms_state.get("docking_phase", "IDLE"),

                "sonar_dist": telem.get("dist", -1),
                "hardware_telemetry": telem,
                "timestamp": time.time()
            }

            await websocket.send_text(json.dumps(payload))
            await asyncio.sleep(0.033)
    except WebSocketDisconnect:
        pass
    except Exception as e:
        # Avoid crashing websocket on socket disconnects
        pass

# Flexible REST API Endpoints (Accept Query Params or JSON Body)
@app.post("/api/select_station")
async def api_select_station(request: Request, name: Optional[str] = Query(None)):
    if not name:
        try:
            body = await request.json()
            name = body.get("name")
        except Exception:
            pass
    if name:
        wms.select_station(name)
        return {"status": "ok", "active": name}
    return {"status": "error", "message": "Missing station name"}

@app.post("/api/custom_waypoint")
async def api_custom_waypoint(request: Request):
    try:
        body = await request.json()
        x = body.get("screen_x", body.get("x"))
        y = body.get("screen_y", body.get("y"))
        if x is not None and y is not None:
            wms.set_custom_waypoint(int(x), int(y))
            return {"status": "ok", "waypoint": [x, y]}
    except Exception as e:
        return {"status": "error", "message": str(e)}
    return {"status": "error", "message": "Invalid coordinates"}

@app.post("/api/save_bay")
async def api_save_bay(request: Request):
    try:
        body = await request.json()
        name = body.get("name")
        label = body.get("label")
        full_name = f"{name} ({label})" if label else name
        wms.save_custom_bay(full_name)
        return {"status": "ok", "bay": full_name}
    except Exception:
        wms.save_custom_bay()
        return {"status": "ok"}

@app.post("/api/update_bay_pos")
async def api_update_bay_pos(request: Request):
    try:
        body = await request.json()
        name = body.get("name")
        x = body.get("screen_x", body.get("x"))
        y = body.get("screen_y", body.get("y"))
        if name and x is not None and y is not None:
            wms.update_bay_position(name, int(x), int(y))
            return {"status": "ok", "name": name, "pos": [x, y]}
    except Exception as e:
        return {"status": "error", "message": str(e)}
    return {"status": "error", "message": "Invalid bay position payload"}

@app.post("/api/toggle_mode")
async def api_toggle_mode(request: Request):
    try:
        body = await request.json()
        if "autonomous" in body:
            wms.set_autonomous_mode(bool(body["autonomous"]))
        else:
            wms.set_autonomous_mode(not wms.autonomous_mode)
    except Exception:
        # Default: toggle current mode
        wms.set_autonomous_mode(not wms.autonomous_mode)
    return {"status": "ok", "autonomous": wms.autonomous_mode}

@app.post("/api/command")
async def api_command(request: Request, cmd: Optional[str] = Query(None)):
    if not cmd:
        try:
            body = await request.json()
            cmd = body.get("cmd")
        except Exception:
            pass
    if cmd in ['F', 'B', 'L', 'R', 'S', 'D']:
        comm.send_command(cmd)
        return {"status": "ok", "cmd": cmd}
    return {"status": "error", "message": f"Invalid command: {cmd}"}

@app.post("/api/reset_goal")
def api_reset_goal():
    wms.reset_goal()
    comm.send_command('S')
    return {"status": "ok"}

@app.post("/api/route/start")
async def api_route_start(request: Request):
    try:
        body = await request.json()
    except Exception:
        body = {}
    if not isinstance(body, dict):
        body = {}
    stations = body.get("stations")
    dwell = body.get("dwell_sec", 5.0)
    restart = body.get("restart", False)
    try:
        dwell_sec = float(dwell)
    except (ValueError, TypeError):
        dwell_sec = 5.0
    success = wms.start_route(stations=stations, dwell_sec=dwell_sec, restart=bool(restart))
    return {"status": "ok" if success else "error", "route_active": wms.is_route_active}

@app.post("/api/route/cancel")
def api_route_cancel():
    wms.cancel_route()
    comm.send_command('S')
    return {"status": "ok", "route_active": False}

@app.get("/favicon.ico", include_in_schema=False)
def favicon():
    """Provides a sleek cyan SVG robot icon to prevent 404 warnings."""
    from fastapi.responses import Response
    svg_icon = '''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32">
        <rect width="32" height="32" rx="6" fill="#080A0F"/>
        <rect x="9" y="9" width="14" height="14" rx="3" transform="rotate(45 16 16)" fill="#00F0FF"/>
    </svg>'''
    return Response(content=svg_icon, media_type="image/svg+xml")

@app.post("/api/shutdown")
def api_shutdown():
    """Handles graceful termination of the Python server and all background engines."""
    print("[SERVER] Shutdown signal received. Exiting gracefully...")
    def _delayed_exit():
        time.sleep(0.3)
        os._exit(0)
    import threading
    threading.Thread(target=_delayed_exit, daemon=True).start()
    return {"status": "shutting_down"}

# Mount Frontend Static Assets
if os.path.exists(FRONTEND_DIR):
    app.mount("/", StaticFiles(directory=FRONTEND_DIR, html=True), name="frontend")
