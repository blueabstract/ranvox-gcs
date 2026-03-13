"""
DroneController - MAVLink wrapper for Pixhawk/ArduPilot via pymavlink
Supports: ArduCopter, Drone Dozo (Raspberry Pi drone), SITL simulator
"""

import time
import math
import logging
import threading
from typing import Optional, List, Dict, Any

logger = logging.getLogger(__name__)

# Try to import pymavlink; fall back to simulation mode if not installed
try:
    from pymavlink import mavutil, mavwp
    MAVLINK_AVAILABLE = True
    logger.info("pymavlink loaded successfully")
except ImportError:
    MAVLINK_AVAILABLE = False
    logger.warning("pymavlink not installed — running in SIMULATION mode")


class DroneController:
    """
    High-level drone controller using MAVLink protocol.
    
    Tested with:
      - Pixhawk 2.4.8 (ArduCopter firmware)
      - Drone Dozo (Raspberry Pi 4 companion computer)
      - ArduPilot SITL simulator
    """

    def __init__(self):
        self.vehicle = None
        self.is_connected = False
        self._telemetry = self._default_telemetry()
        self._params: Dict[str, float] = {}
        self._home_lat = 0.0
        self._home_lon = 0.0
        self._home_alt = 0.0
        self._sim_thread: Optional[threading.Thread] = None
        self._running = False

        # If no MAVLink, start simulation
        if not MAVLINK_AVAILABLE:
            self._start_simulation()

    # ──────────────────────────────────────────────
    # CONNECTION
    # ──────────────────────────────────────────────

    def connect(self, connection_string: str) -> bool:
        """
        Connect to drone via MAVLink.
        
        connection_string examples:
          udp:127.0.0.1:14550    ← SITL / Mission Planner UDP bridge
          /dev/ttyUSB0,57600     ← USB FTDI cable to Pixhawk
          /dev/ttyAMA0,57600     ← Raspberry Pi UART (Drone Dozo)
          tcp:192.168.1.1:5760   ← Telemetry radio TCP
        """
        if not MAVLINK_AVAILABLE:
            self.is_connected = True
            logger.info(f"[SIM] Simulated connection to: {connection_string}")
            return True

        try:
            logger.info(f"Connecting to: {connection_string}")
            self.vehicle = mavutil.mavlink_connection(
                connection_string,
                baud=57600,
                source_system=255,
                source_component=0
            )
            
            # Wait for heartbeat (timeout 15s)
            logger.info("Waiting for heartbeat...")
            self.vehicle.wait_heartbeat(timeout=15)
            logger.info(f"Heartbeat received from system {self.vehicle.target_system}")
            
            self.is_connected = True
            self._running = True
            
            # Request all data streams at 4Hz
            self._request_data_streams()
            
            # Start telemetry thread
            self._telemetry_thread = threading.Thread(
                target=self._update_telemetry_loop, daemon=True
            )
            self._telemetry_thread.start()
            
            return True
        except Exception as e:
            logger.error(f"Connection failed: {e}")
            self.is_connected = False
            return False

    def disconnect(self):
        self._running = False
        self.is_connected = False
        if self.vehicle:
            self.vehicle.close()
            self.vehicle = None
        logger.info("Disconnected from drone")

    def _request_data_streams(self):
        """Request MAVLink data streams from Pixhawk"""
        if not self.vehicle:
            return
        stream_rates = [
            (mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS, 4),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2),
            (mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 2),
            (mavutil.mavlink.MAV_DATA_STREAM_POSITION, 10),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 10),  # attitude
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA2, 2),
        ]
        for stream_id, rate in stream_rates:
            self.vehicle.mav.request_data_stream_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                stream_id, rate, 1
            )

    # ──────────────────────────────────────────────
    # TELEMETRY
    # ──────────────────────────────────────────────

    def _default_telemetry(self) -> dict:
        return {
            "connected": False,
            "armed": False,
            "mode": "UNKNOWN",
            "lat": 0.0, "lon": 0.0, "alt": 0.0,
            "relative_alt": 0.0,
            "vx": 0.0, "vy": 0.0, "vz": 0.0,
            "heading": 0.0,
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "battery_voltage": 0.0,
            "battery_current": 0.0,
            "battery_remaining": 0,
            "gps_fix": 0,
            "satellites": 0,
            "groundspeed": 0.0,
            "airspeed": 0.0,
            "throttle": 0,
            "ekf_ok": False,
            "pre_arm_check": False,
            "timestamp": time.time(),
            "lidar_distance": 0.0,
        }

    def _update_telemetry_loop(self):
        """Background thread: parse incoming MAVLink messages"""
        while self._running and self.vehicle:
            try:
                msg = self.vehicle.recv_match(blocking=True, timeout=1.0)
                if not msg:
                    continue
                mtype = msg.get_type()

                if mtype == "GLOBAL_POSITION_INT":
                    self._telemetry["lat"] = msg.lat / 1e7
                    self._telemetry["lon"] = msg.lon / 1e7
                    self._telemetry["alt"] = msg.alt / 1000.0
                    self._telemetry["relative_alt"] = msg.relative_alt / 1000.0
                    self._telemetry["vx"] = msg.vx / 100.0
                    self._telemetry["vy"] = msg.vy / 100.0
                    self._telemetry["vz"] = msg.vz / 100.0
                    self._telemetry["heading"] = msg.hdg / 100.0

                elif mtype == "ATTITUDE":
                    self._telemetry["roll"] = math.degrees(msg.roll)
                    self._telemetry["pitch"] = math.degrees(msg.pitch)
                    self._telemetry["yaw"] = math.degrees(msg.yaw)

                elif mtype == "SYS_STATUS":
                    self._telemetry["battery_voltage"] = msg.voltage_battery / 1000.0
                    self._telemetry["battery_current"] = msg.current_battery / 100.0
                    self._telemetry["battery_remaining"] = msg.battery_remaining

                elif mtype == "GPS_RAW_INT":
                    self._telemetry["gps_fix"] = msg.fix_type
                    self._telemetry["satellites"] = msg.satellites_visible

                elif mtype == "VFR_HUD":
                    self._telemetry["groundspeed"] = msg.groundspeed
                    self._telemetry["airspeed"] = msg.airspeed
                    self._telemetry["throttle"] = msg.throttle
                    self._telemetry["alt"] = msg.alt

                elif mtype == "HEARTBEAT":
                    armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self._telemetry["armed"] = armed
                    self._telemetry["mode"] = self.vehicle.flightmode
                    self._telemetry["connected"] = True

                elif mtype == "DISTANCE_SENSOR":
                    # TF-Mini LiDAR distance reading
                    self._telemetry["lidar_distance"] = msg.current_distance / 100.0

                self._telemetry["timestamp"] = time.time()

            except Exception as e:
                logger.debug(f"Telemetry parse error: {e}")

    def get_telemetry(self) -> dict:
        self._telemetry["connected"] = self.is_connected
        return self._telemetry.copy()

    def get_status(self) -> dict:
        return {
            "connected": self.is_connected,
            "mavlink_available": MAVLINK_AVAILABLE,
            **self._telemetry
        }

    # ──────────────────────────────────────────────
    # FLIGHT COMMANDS
    # ──────────────────────────────────────────────

    def arm(self, do_arm: bool) -> bool:
        if not MAVLINK_AVAILABLE:
            self._telemetry["armed"] = do_arm
            logger.info(f"[SIM] {'Armed' if do_arm else 'Disarmed'}")
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.command_long_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1 if do_arm else 0, 0, 0, 0, 0, 0, 0
            )
            # Wait for ack
            msg = self.vehicle.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
            self._telemetry["armed"] = do_arm
            return True
        except Exception as e:
            logger.error(f"Arm failed: {e}")
            return False

    def set_mode(self, mode: str) -> bool:
        if not MAVLINK_AVAILABLE:
            self._telemetry["mode"] = mode
            logger.info(f"[SIM] Mode: {mode}")
            return True
        if not self.vehicle:
            return False
        try:
            mode_id = self.vehicle.mode_mapping().get(mode)
            if mode_id is None:
                logger.error(f"Unknown mode: {mode}")
                return False
            self.vehicle.set_mode(mode_id)
            self._telemetry["mode"] = mode
            return True
        except Exception as e:
            logger.error(f"Set mode failed: {e}")
            return False

    def takeoff(self, altitude: float) -> bool:
        if not MAVLINK_AVAILABLE:
            self._telemetry["relative_alt"] = altitude
            self._telemetry["mode"] = "GUIDED"
            logger.info(f"[SIM] Takeoff to {altitude}m")
            return True
        if not self.vehicle:
            return False
        try:
            self.set_mode("GUIDED")
            self.vehicle.mav.command_long_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0, 0, 0, 0, 0, 0, 0, altitude
            )
            return True
        except Exception as e:
            logger.error(f"Takeoff failed: {e}")
            return False

    def land(self) -> bool:
        return self.set_mode("LAND")

    def goto(self, lat: float, lon: float, alt: float) -> bool:
        if not MAVLINK_AVAILABLE:
            self._telemetry["lat"] = lat
            self._telemetry["lon"] = lon
            self._telemetry["relative_alt"] = alt
            logger.info(f"[SIM] GoTo: {lat}, {lon}, {alt}m")
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.send(mavutil.mavlink.MAVLink_set_position_target_global_int_message(
                0,  # time_boot_ms
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                0b0000111111111000,  # pos mask (use position only)
                int(lat * 1e7),
                int(lon * 1e7),
                alt,
                0, 0, 0,   # vx, vy, vz
                0, 0, 0,   # afx, afy, afz
                0, 0       # yaw, yaw_rate
            ))
            return True
        except Exception as e:
            logger.error(f"GoTo failed: {e}")
            return False

    def set_velocity(self, vx: float, vy: float, vz: float) -> bool:
        if not MAVLINK_AVAILABLE:
            logger.info(f"[SIM] Velocity: vx={vx}, vy={vy}, vz={vz}")
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(
                0,
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_NED,
                0b0000111111000111,  # vel mask
                0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0
            ))
            return True
        except Exception as e:
            logger.error(f"Velocity command failed: {e}")
            return False

    def emergency_stop(self) -> bool:
        """Force disarm (dangerous - only for emergencies)"""
        if not MAVLINK_AVAILABLE:
            self._telemetry["armed"] = False
            logger.warning("[SIM] EMERGENCY STOP!")
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.command_long_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 0, 21196, 0, 0, 0, 0, 0  # magic number = force disarm
            )
            self._telemetry["armed"] = False
            return True
        except Exception as e:
            logger.error(f"Emergency stop failed: {e}")
            return False

    # ──────────────────────────────────────────────
    # MISSION
    # ──────────────────────────────────────────────

    def upload_mission(self, waypoints: list) -> bool:
        if not MAVLINK_AVAILABLE:
            logger.info(f"[SIM] Mission uploaded: {len(waypoints)} waypoints")
            return True
        if not self.vehicle:
            return False
        try:
            cmds = []
            for i, wp in enumerate(waypoints):
                cmd = mavutil.mavlink.MAVLink_mission_item_int_message(
                    self.vehicle.target_system,
                    self.vehicle.target_component,
                    i,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                    0, 1,
                    wp.get("hold", 0),
                    wp.get("accept_radius", 2),
                    0, 0,
                    int(wp["lat"] * 1e7),
                    int(wp["lon"] * 1e7),
                    wp.get("alt", 10)
                )
                cmds.append(cmd)
            
            self.vehicle.mav.mission_count_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                len(cmds)
            )
            for cmd in cmds:
                self.vehicle.mav.send(cmd)
            return True
        except Exception as e:
            logger.error(f"Mission upload failed: {e}")
            return False

    def start_mission(self) -> bool:
        if not self.set_mode("AUTO"):
            return False
        if not MAVLINK_AVAILABLE:
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.command_long_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                mavutil.mavlink.MAV_CMD_MISSION_START,
                0, 0, 0, 0, 0, 0, 0, 0
            )
            return True
        except Exception as e:
            logger.error(f"Mission start failed: {e}")
            return False

    def clear_mission(self) -> bool:
        if not MAVLINK_AVAILABLE:
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.mission_clear_all_send(
                self.vehicle.target_system,
                self.vehicle.target_component
            )
            return True
        except Exception as e:
            logger.error(f"Mission clear failed: {e}")
            return False

    def download_mission(self) -> list:
        if not MAVLINK_AVAILABLE:
            return []
        if not self.vehicle:
            return []
        # Simplified download
        return []

    # ──────────────────────────────────────────────
    # PARAMETERS
    # ──────────────────────────────────────────────

    def get_params(self) -> dict:
        if not MAVLINK_AVAILABLE:
            return {
                "WPNAV_SPEED": 500.0,
                "WPNAV_SPEED_UP": 250.0,
                "PILOT_SPEED_UP": 250.0,
                "LAND_SPEED": 50.0,
                "RTL_ALT": 1500.0,
                "FENCE_ENABLE": 0.0,
            }
        return self._params

    def set_param(self, name: str, value: float) -> bool:
        if not MAVLINK_AVAILABLE:
            self._params[name] = value
            return True
        if not self.vehicle:
            return False
        try:
            self.vehicle.mav.param_set_send(
                self.vehicle.target_system,
                self.vehicle.target_component,
                name.encode(),
                value,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32
            )
            self._params[name] = value
            return True
        except Exception as e:
            logger.error(f"Set param {name} failed: {e}")
            return False

    # ──────────────────────────────────────────────
    # SIMULATION MODE
    # ──────────────────────────────────────────────

    def _start_simulation(self):
        """Simulate a drone for UI testing without real hardware"""
        self.is_connected = True
        self._telemetry.update({
            "connected": True,
            "armed": False,
            "mode": "STABILIZE",
            "lat": 20.3542,   # Patia, Bhubaneswar
            "lon": 85.8179,
            "alt": 10.0,
            "relative_alt": 0.0,
            "battery_voltage": 12.4,
            "battery_remaining": 85,
            "gps_fix": 3,
            "satellites": 12,
        })
        self._running = True
        self._sim_thread = threading.Thread(target=self._sim_loop, daemon=True)
        self._sim_thread.start()
        logger.info("[SIM] Simulation mode started — Patia, Bhubaneswar")

    def _sim_loop(self):
        """Animate the simulated drone"""
        import math
        t = 0
        while self._running:
            t += 0.05
            if self._telemetry.get("armed") and self._telemetry.get("mode") != "LAND":
                # Gentle hover oscillation
                self._telemetry["roll"] = math.sin(t * 0.7) * 2
                self._telemetry["pitch"] = math.cos(t * 0.5) * 1.5
                self._telemetry["yaw"] = (self._telemetry["yaw"] + 0.1) % 360
                self._telemetry["heading"] = self._telemetry["yaw"]
                if self._telemetry["relative_alt"] < 30:
                    self._telemetry["relative_alt"] += 0.05
                self._telemetry["groundspeed"] = abs(math.sin(t * 0.3)) * 3
                self._telemetry["lidar_distance"] = max(0.3, self._telemetry["relative_alt"])
            self._telemetry["battery_voltage"] = max(10.0, 12.4 - t * 0.001)
            self._telemetry["battery_remaining"] = max(0, 85 - int(t * 0.05))
            self._telemetry["timestamp"] = time.time()
            time.sleep(0.05)
