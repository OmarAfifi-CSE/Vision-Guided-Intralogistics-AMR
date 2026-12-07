"""
Vision-Guided-Intralogistics-AMR Supervisory Station - FastAPI Application Server
=================================================================================
Clean Architecture API Gateway, WebSockets Telemetry & Static Web Asset Host
"""

import os
import time
import json
import math
import asyncio
import threading
from contextlib import asynccontextmanager
from typing import Optional, Tuple

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Query, Request
from fastapi.responses import StreamingResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from backend.robot_comm import RobotComm
from backend.vision_engine import VisionEngine
from backend.wms_coordinator import WMSCoordinator

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONTEND_DIR = os.path.join(BASE_DIR, "frontend")
CAM_CONFIG_PATH = os.path.join(BASE_DIR, "camera_config.txt")
CONFIG_PATH = os.path.join(BASE_DIR, "bays_config.json")


def _load_camera_source() -> object:
    source: object = 0
    if os.path.exists(CAM_CONFIG_PATH):
        try:
            with open(CAM_CONFIG_PATH, "r", encoding="utf-8") as f:
                saved = f.read().strip()
                if saved:
                    source = int(saved) if saved.isdigit() else saved
        except Exception:
            pass
    return source


def _parse_int_coords(body: dict) -> Optional[Tuple[int, int]]:
    x_raw = body.get("screen_x", body.get("x"))
    y_raw = body.get("screen_y", body.get("y"))
    if x_raw is None or y_raw is None:
        return None
    if isinstance(x_raw, bool) or isinstance(y_raw, bool):
        return None
    try:
        xf = float(x_raw)
        yf = float(y_raw)
    except (ValueError, TypeError):
        return None
    if math.isnan(xf) or math.isnan(yf) or math.isinf(xf) or math.isinf(yf):
        return None
    return (int(round(xf)), int(round(yf)))


# Initialize Core Domain Services
camera_source = _load_camera_source()
comm = RobotComm()
vision = VisionEngine(source=camera_source, arena_w=960, arena_h=640)
wms = WMSCoordinator(comm=comm, vision=vision, config_path=CONFIG_PATH)


def stop_all_services():
    """Stops navigation, immediately halts rover via UDP 'S', then releases camera and socket."""
    wms.stop()
    comm.send_command("S")
    vision.stop()
    comm.stop()


@asynccontextmanager
async def lifespan(_app: FastAPI):
    comm.start()
    vision.start()
    wms.start()
    print("[SERVER] Vision-Guided-Intralogistics-AMR Core Robotics Engines Initialized.")
    try:
        yield
    finally:
        stop_all_services()
        print("[SERVER] Vision-Guided-Intralogistics-AMR Closed Cleanly.")


app = FastAPI(title="Vision-Guided-Intralogistics-AMR Supervisory Station", lifespan=lifespan)


@app.middleware("http")
async def disable_static_ui_cache(request: Request, call_next):
    response = await call_next(request)
    path = request.url.path
    if path == "/" or path.endswith((".html", ".css", ".js")):
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate"
    return response


@app.get("/api/health")
def api_health():
    return {
        "status": "ok",
        "rover_connected": comm.get_telemetry().get("connected", False),
        "synthetic_mode": vision.synthetic_mode
    }


@app.get("/api/snapshot")
def api_snapshot():
    """Returns a single current arena JPEG frame so initial page load finishes immediately."""
    jpeg = vision.get_latest_jpeg()
    if jpeg is None:
        return Response(status_code=503)
    return Response(
        content=jpeg,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"}
    )


# Async Video MJPEG Stream Endpoint (stops cleanly on disconnect or server shutdown)
@app.get("/video_feed")
async def video_feed(request: Request):
    async def frame_stream():
        while vision.is_running:
            if await request.is_disconnected():
                break
            jpeg = vision.get_latest_jpeg()
            if jpeg is not None:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                )
            await asyncio.sleep(0.033)

    return StreamingResponse(
        frame_stream(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"}
    )


# WebSocket Telemetry Stream (30 Hz)
@app.websocket("/ws/telemetry")
async def websocket_telemetry(websocket: WebSocket):
    await websocket.accept()
    try:
        while vision.is_running:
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
                    label = name.split("(", 1)[1].split(")", 1)[0].strip()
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
                "synthetic_mode": tracking.get("synthetic_mode", True),
                "camera_source": tracking.get("camera_source", "0"),
                "arena_w": tracking.get("arena_w", 960),
                "arena_h": tracking.get("arena_h", 640),

                "active_station": wms_state.get("active_station"),
                "has_target": wms_state.get("has_target", False),
                "target_coords": list(wms_state["target_coords"]) if wms_state.get("target_coords") else None,
                "custom_waypoint": list(wms_state["custom_waypoint"]) if wms_state.get("custom_waypoint") else None,
                "detour_coords": list(wms_state["detour_coords"]) if wms_state.get("detour_coords") else None,
                "obstacles": wms_state.get("obstacles", []),
                "bays": bays_dict,
                "nav_status": wms_state.get("mission_status"),
                "manual_mode": not wms_state.get("autonomous_mode", True),

                # Multi-Stop Tour Telemetry
                "is_route_active": wms_state.get("is_route_active", False),
                "route_queue": wms_state.get("route_queue", []),
                "default_route_preview": wms_state.get("default_route_preview", []),
                "route_index": wms_state.get("route_index", 0),
                "dwell_remaining": wms_state.get("dwell_remaining", 0.0),
                "dwell_total": wms_state.get("dwell_total", 5.0),
                "docking_phase": wms_state.get("docking_phase", "IDLE"),

                "sonar_dist": telem.get("dist", -1) if telem.get("connected") else -1,
                "hardware_telemetry": telem,
                "timestamp": time.time()
            }

            await websocket.send_text(json.dumps(payload))
            await asyncio.sleep(0.033)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


# REST API Endpoints
@app.post("/api/select_station")
async def api_select_station(request: Request, name: Optional[str] = Query(None)):
    if not name:
        try:
            body = await request.json()
            if isinstance(body, dict):
                name = body.get("name")
        except Exception:
            pass
    if not isinstance(name, str) or not name.strip():
        return JSONResponse({"status": "error", "message": "Missing station name."}, status_code=400)
    if not wms.select_station(name.strip()):
        return JSONResponse({"status": "error", "message": f"Unknown station '{name}'."}, status_code=404)
    return {"status": "ok", "active": name.strip()}


@app.post("/api/custom_waypoint")
async def api_custom_waypoint(request: Request):
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"status": "error", "message": "Invalid JSON body."}, status_code=400)
    if not isinstance(body, dict):
        return JSONResponse({"status": "error", "message": "Expected JSON object."}, status_code=400)

    coords = _parse_int_coords(body)
    if coords is None:
        return JSONResponse({"status": "error", "message": "Invalid waypoint coordinates."}, status_code=400)

    clamped = wms.set_custom_waypoint(coords[0], coords[1])
    return {"status": "ok", "waypoint": list(clamped)}


@app.post("/api/obstacle_zone")
async def api_obstacle_zone(request: Request):
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"status": "error", "message": "Invalid JSON body."}, status_code=400)
    if not isinstance(body, dict):
        return JSONResponse({"status": "error", "message": "Expected JSON object."}, status_code=400)

    if body.get("clear") is True:
        removed = wms.clear_obstacles()
        return {"status": "ok", "action": "cleared", "removed": removed, "obstacles": []}

    coords = _parse_int_coords(body)
    if coords is None:
        return JSONResponse({"status": "error", "message": "Invalid obstacle coordinates."}, status_code=400)

    action, obstacles = wms.toggle_obstacle(coords[0], coords[1])
    return {"status": "ok", "action": action, "obstacles": obstacles}


@app.post("/api/save_bay")
async def api_save_bay(request: Request):
    full_name: Optional[str] = None
    raw_bytes = await request.body()
    if raw_bytes.strip():
        try:
            body = json.loads(raw_bytes)
        except Exception:
            return JSONResponse({"status": "error", "message": "Invalid JSON body."}, status_code=400)
        if not isinstance(body, dict):
            return JSONResponse({"status": "error", "message": "Expected JSON object."}, status_code=400)

        name_val = body.get("name")
        label_val = body.get("label")
        if name_val is not None and not isinstance(name_val, str):
            return JSONResponse({"status": "error", "message": "Station name must be a string."}, status_code=400)
        if label_val is not None and not isinstance(label_val, str):
            return JSONResponse({"status": "error", "message": "Department label must be a string."}, status_code=400)

        raw_name = (name_val or "").strip()
        raw_label = (label_val or "").strip()
        if raw_name and raw_label and "(" not in raw_name:
            full_name = f"{raw_name} ({raw_label})"
        elif raw_name:
            full_name = raw_name

    ok, detail = wms.save_custom_bay(full_name)
    if not ok:
        return JSONResponse({"status": "error", "message": detail}, status_code=400)
    return {"status": "ok", "bay": detail}


@app.post("/api/delete_bay")
async def api_delete_bay(request: Request, name: Optional[str] = Query(None)):
    if not name:
        try:
            body = await request.json()
            if isinstance(body, dict):
                name = body.get("name")
        except Exception:
            pass
    if not isinstance(name, str) or not name.strip():
        return JSONResponse({"status": "error", "message": "Missing station name."}, status_code=400)

    ok, detail = wms.delete_bay(name.strip())
    if not ok:
        return JSONResponse({"status": "error", "message": detail}, status_code=400)
    return {"status": "ok", "deleted": detail}


@app.post("/api/reset_bays")
def api_reset_bays():
    bays = wms.reset_default_bays()
    return {"status": "ok", "bays": bays}


@app.post("/api/update_bay_pos")
async def api_update_bay_pos(request: Request):
    try:
        body = await request.json()
    except Exception:
        return JSONResponse({"status": "error", "message": "Invalid JSON body."}, status_code=400)
    if not isinstance(body, dict):
        return JSONResponse({"status": "error", "message": "Expected JSON object."}, status_code=400)

    name = body.get("name")
    coords = _parse_int_coords(body)
    if not isinstance(name, str) or not name.strip() or coords is None:
        return JSONResponse({"status": "error", "message": "Invalid bay position payload."}, status_code=400)

    clamped = wms.update_bay_position(name.strip(), coords[0], coords[1])
    if clamped is None:
        return JSONResponse({"status": "error", "message": f"Unknown station '{name}'."}, status_code=404)

    return {"status": "ok", "name": name.strip(), "pos": clamped}


@app.post("/api/toggle_mode")
async def api_toggle_mode(request: Request):
    try:
        body = await request.json()
        if isinstance(body, dict) and "autonomous" in body:
            autonomous = wms.set_autonomous_mode(bool(body["autonomous"]))
        else:
            autonomous = wms.toggle_autonomous_mode()
    except Exception:
        autonomous = wms.toggle_autonomous_mode()
    return {"status": "ok", "autonomous": autonomous}


@app.post("/api/command")
async def api_command(request: Request, cmd: Optional[str] = Query(None)):
    if not cmd:
        try:
            body = await request.json()
            if isinstance(body, dict):
                cmd = body.get("cmd")
        except Exception:
            pass
    if isinstance(cmd, str):
        cmd = cmd.strip().upper()
    if cmd in ("F", "B", "L", "R", "S", "D"):
        wms.handle_manual_command(cmd)
        return {"status": "ok", "cmd": cmd, "autonomous": wms.autonomous_mode}
    return JSONResponse({"status": "error", "message": f"Invalid command: {cmd}"}, status_code=400)


@app.post("/api/reset_goal")
def api_reset_goal():
    wms.reset_goal()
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
        if math.isnan(dwell_sec) or math.isinf(dwell_sec):
            dwell_sec = 5.0
    except (ValueError, TypeError):
        dwell_sec = 5.0

    success = wms.start_route(stations=stations, dwell_sec=dwell_sec, restart=bool(restart))
    if not success:
        return JSONResponse(
            {"status": "error", "message": "No valid stations available for tour.", "route_active": False},
            status_code=400
        )
    return {"status": "ok", "route_active": wms.is_route_active}


@app.post("/api/route/cancel")
def api_route_cancel():
    wms.cancel_route()
    return {"status": "ok", "route_active": False}


@app.get("/favicon.ico", include_in_schema=False)
def favicon():
    """Provides a crisp graphite and amber SVG icon to prevent 404 warnings."""
    svg_icon = (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32">'
        '<rect width="32" height="32" rx="6" fill="#181b20"/>'
        '<rect x="7" y="7" width="18" height="18" rx="3" fill="none" stroke="#474d56" stroke-width="1.5"/>'
        '<rect x="12" y="12" width="8" height="8" rx="1.5" fill="#e5b84b"/>'
        '</svg>'
    )
    return Response(content=svg_icon, media_type="image/svg+xml")


@app.post("/api/shutdown")
def api_shutdown():
    """Synchronously halts rover and releases camera before exiting process cleanly."""
    print("[SERVER] Shutdown signal received. Halting rover and releasing camera...")
    stop_all_services()

    def _delayed_exit():
        time.sleep(0.15)
        os._exit(0)

    threading.Thread(target=_delayed_exit, daemon=True).start()
    return {"status": "shutting_down"}


# Mount Frontend Static Assets
if os.path.exists(FRONTEND_DIR):
    app.mount("/", StaticFiles(directory=FRONTEND_DIR, html=True), name="frontend")
