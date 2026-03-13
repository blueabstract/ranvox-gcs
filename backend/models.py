from pydantic import BaseModel, Field
from typing import List, Optional

class ArmRequest(BaseModel):
    arm: bool

class ModeRequest(BaseModel):
    mode: str = Field(..., example="GUIDED", description="ArduCopter flight mode")

class TakeoffRequest(BaseModel):
    altitude: float = Field(10.0, ge=1.0, le=100.0, description="Target altitude in meters")

class GotoRequest(BaseModel):
    lat: float = Field(..., ge=-90, le=90)
    lon: float = Field(..., ge=-180, le=180)
    alt: float = Field(10.0, ge=1.0, le=200.0, description="Relative altitude in meters")

class VelocityRequest(BaseModel):
    vx: float = Field(0.0, description="North velocity (m/s)")
    vy: float = Field(0.0, description="East velocity (m/s)")
    vz: float = Field(0.0, description="Down velocity (m/s), positive = down")

class WaypointItem(BaseModel):
    lat: float
    lon: float
    alt: float = 10.0
    hold: float = 0.0
    accept_radius: float = 2.0

class MissionRequest(BaseModel):
    waypoints: List[WaypointItem]

class DroneStatus(BaseModel):
    connected: bool
    armed: bool
    mode: str
    lat: float
    lon: float
    alt: float
    relative_alt: float
    battery_voltage: float
    battery_remaining: int
    gps_fix: int
    satellites: int
