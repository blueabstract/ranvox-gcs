"""
Drone Ground Control Station - FastAPI Backend
Uses MAVLink protocol via pymavlink to communicate with Pixhawk/ArduPilot
"""

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, BackgroundTasks
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
import asyncio
import json
import time
import math
import logging
from typing import Optional
from contextlib import asynccontextmanager
from pydantic import BaseModel

from drone_controller import DroneController
from models import (
    ArmRequest, ModeRequest, TakeoffRequest,
    GotoRequest, MissionRequest, VelocityRequest,
    WaypointItem, DroneStatus
)

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

# Global drone controller instance
drone: Optional[DroneController] = None
telemetry_clients: list[WebSocket] = []

@asynccontextmanager
async def lifespan(app: FastAPI):
    global drone
    drone = DroneController()
    logger.info("Drone Ground Control Station started")
    yield
    if drone:
        drone.disconnect()
    logger.info("GCS shutdown complete")

app = FastAPI(
    title="Drone Ground Control Station API",
    description="FastAPI backend for controlling drones via MAVLink (Pixhawk/ArduPilot)",
    version="1.0.0",
    lifespan=lifespan
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# ──────────────────────────────────────────────
# CONNECTION ENDPOINTS
# ──────────────────────────────────────────────

@app.post("/api/connect")
async def connect_drone(connection_string: str = "udp:127.0.0.1:14550"):
    """Connect to drone via MAVLink connection string.
    Examples:
      - UDP (SITL/simulator): udp:127.0.0.1:14550
      - Serial (USB/FTDI):    /dev/ttyUSB0,57600
      - TCP:                  tcp:192.168.1.1:5760
    """
    try:
        success = drone.connect(connection_string)
        if success:
            return {"status": "connected", "connection": connection_string}
        raise HTTPException(status_code=500, detail="Failed to connect to drone")
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/disconnect")
async def disconnect_drone():
    try:
        drone.disconnect()
        return {"status": "disconnected"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.get("/api/status")
async def get_status():
    """Get full drone status snapshot"""
    try:
        return drone.get_status()
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

# ──────────────────────────────────────────────
# FLIGHT CONTROL ENDPOINTS
# ──────────────────────────────────────────────

@app.post("/api/arm")
async def arm_drone(req: ArmRequest):
    """Arm or disarm the drone motors"""
    try:
        result = drone.arm(req.arm)
        return {"status": "armed" if req.arm else "disarmed", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/mode")
async def set_mode(req: ModeRequest):
    """Set flight mode: GUIDED, AUTO, LOITER, RTL, LAND, STABILIZE, etc."""
    try:
        result = drone.set_mode(req.mode)
        return {"status": "mode_set", "mode": req.mode, "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/takeoff")
async def takeoff(req: TakeoffRequest):
    """Command drone to take off to specified altitude (meters)"""
    try:
        result = drone.takeoff(req.altitude)
        return {"status": "taking_off", "target_altitude": req.altitude, "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/land")
async def land():
    """Command drone to land at current position"""
    try:
        result = drone.land()
        return {"status": "landing", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/rtl")
async def return_to_launch():
    """Return to launch location"""
    try:
        result = drone.set_mode("RTL")
        return {"status": "returning_to_launch", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/goto")
async def goto_location(req: GotoRequest):
    """Fly drone to specific GPS coordinate"""
    try:
        result = drone.goto(req.lat, req.lon, req.alt)
        return {
            "status": "navigating",
            "target": {"lat": req.lat, "lon": req.lon, "alt": req.alt},
            "success": result
        }
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/velocity")
async def set_velocity(req: VelocityRequest):
    """Set drone velocity in NED frame (m/s)"""
    try:
        result = drone.set_velocity(req.vx, req.vy, req.vz)
        return {"status": "velocity_set", "vx": req.vx, "vy": req.vy, "vz": req.vz, "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/emergency_stop")
async def emergency_stop():
    """EMERGENCY: Immediately disarm motors (USE WITH CAUTION)"""
    try:
        result = drone.emergency_stop()
        return {"status": "emergency_stop", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

# ──────────────────────────────────────────────
# MISSION PLANNING ENDPOINTS
# ──────────────────────────────────────────────

@app.post("/api/mission/upload")
async def upload_mission(req: MissionRequest):
    """Upload a waypoint mission to the drone"""
    try:
        result = drone.upload_mission(req.waypoints)
        return {"status": "mission_uploaded", "waypoint_count": len(req.waypoints), "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/mission/start")
async def start_mission():
    """Start the uploaded mission (AUTO mode)"""
    try:
        result = drone.start_mission()
        return {"status": "mission_started", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/mission/pause")
async def pause_mission():
    """Pause mission (switch to LOITER)"""
    try:
        result = drone.set_mode("LOITER")
        return {"status": "mission_paused", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/mission/clear")
async def clear_mission():
    """Clear all waypoints from drone"""
    try:
        result = drone.clear_mission()
        return {"status": "mission_cleared", "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.get("/api/mission/download")
async def download_mission():
    """Download current mission from drone"""
    try:
        waypoints = drone.download_mission()
        return {"waypoints": waypoints, "count": len(waypoints)}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

# ──────────────────────────────────────────────
# PARAMETER ENDPOINTS
# ──────────────────────────────────────────────

@app.get("/api/params")
async def get_params():
    """Get all drone parameters"""
    try:
        return drone.get_params()
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

@app.post("/api/params/{param_name}")
async def set_param(param_name: str, value: float):
    """Set a specific drone parameter (e.g., WPNAV_SPEED, PILOT_SPEED_UP)"""
    try:
        result = drone.set_param(param_name, value)
        return {"param": param_name, "value": value, "success": result}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

# ──────────────────────────────────────────────
# WEBSOCKET - REAL-TIME TELEMETRY
# ──────────────────────────────────────────────

@app.websocket("/ws/telemetry")
async def telemetry_websocket(websocket: WebSocket):
    """WebSocket endpoint for real-time drone telemetry streaming"""
    await websocket.accept()
    telemetry_clients.append(websocket)
    logger.info(f"Telemetry client connected. Total: {len(telemetry_clients)}")
    try:
        while True:
            telemetry = drone.get_telemetry()
            await websocket.send_json(telemetry)
            await asyncio.sleep(0.1)  # 10Hz telemetry rate
    except WebSocketDisconnect:
        telemetry_clients.remove(websocket)
        logger.info(f"Telemetry client disconnected. Total: {len(telemetry_clients)}")
    except Exception as e:
        if websocket in telemetry_clients:
            telemetry_clients.remove(websocket)
        logger.error(f"WebSocket error: {e}")

@app.get("/health")
async def health():
    return {"status": "ok", "drone_connected": drone.is_connected if drone else False}
