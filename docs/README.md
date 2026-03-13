# Drone Ground Control Station (GCS) — Complete Documentation

## Tech Stack
| Layer | Technology |
|-------|-----------|
| Flight Controller | Pixhawk 2.4.8 (ArduCopter firmware) |
| Companion Computer | Raspberry Pi 4 (Drone Dozo) |
| Depth Sensor | TF-Mini LiDAR |
| Camera | Arducam UC-517 (12MP) |
| Protocol | MAVLink via pymavlink |
| Backend | FastAPI + WebSocket |
| Frontend | React + Leaflet Maps + Recharts |

---

## Project Structure

```
drone-gcs/
├── backend/
│   ├── main.py              # FastAPI app, all REST + WebSocket endpoints
│   ├── drone_controller.py  # MAVLink wrapper (DroneController class)
│   ├── models.py            # Pydantic request/response models
│   └── requirements.txt
└── frontend/
    ├── public/index.html
    └── src/
        ├── App.js                      # Main GCS layout
        ├── index.css                   # Military-tech UI styles
        ├── hooks/useDrone.js           # API + WebSocket hook
        └── components/
            ├── DroneMap.js             # Leaflet map + click-to-fly
            ├── AttitudeIndicator.js    # SVG artificial horizon
            ├── Compass.js             # SVG compass rose
            ├── ConnectModal.js        # Connection dialog
            └── Toast.js               # Notifications
```

---

## Quick Start

### 1. Backend Setup

```bash
cd drone-gcs/backend
python -m venv venv
source venv/bin/activate          # Windows: venv\Scripts\activate
pip install -r requirements.txt
uvicorn main:app --host 0.0.0.0 --port 8000 --reload
```

> **No drone?** The backend auto-detects missing pymavlink and runs in **simulation mode** with a virtual drone over Kolkata, India. The entire UI is usable without hardware.

### 2. Frontend Setup

```bash
cd drone-gcs/frontend
npm install
npm start
# Opens http://localhost:3000
```

---

## Connecting to Real Hardware

### A. Pixhawk via USB (FTDI Cable)

1. Connect Pixhawk USB-UART (TELEM2 port) to PC via FTDI adapter
2. Open GCS → Click **CONNECT**
3. Select preset: **USB (FTDI)** → `/dev/ttyUSB0,57600`
   - Windows: `COM3,57600` (check Device Manager)
   - Mac: `/dev/cu.usbserial-XXXX,57600`

```
Pixhawk TELEM2 → FTDI → USB → PC → GCS
```

### B. Drone Dozo (Raspberry Pi Companion Computer)

The Drone Dozo uses a Raspberry Pi 4 connected to the Pixhawk via UART.

**Raspberry Pi wiring (TELEM1):**
```
Pixhawk TELEM1 TX  →  Pi GPIO 15 (RX, pin 10)
Pixhawk TELEM1 RX  →  Pi GPIO 14 (TX, pin 8)
Pixhawk GND        →  Pi GND
```

**On the Raspberry Pi**, run the MAVLink UDP bridge:
```bash
pip install pymavlink
# Forward serial to UDP so the GCS can connect over WiFi
mavproxy.py --master=/dev/ttyAMA0 --baudrate=57600 \
            --out=udp:0.0.0.0:14550
```

**In GCS**, connect with: `udp:<raspberry_pi_ip>:14550`

**Pixhawk TELEM1 settings** (via Mission Planner or QGC):
```
SERIAL1_BAUD = 57   (57600 baud)
SERIAL1_PROTOCOL = 2  (MAVLink 2)
```

### C. ArduPilot SITL Simulator (Testing without hardware)

```bash
# Install ArduPilot SITL
pip install MAVProxy
sim_vehicle.py -v ArduCopter --map --console
# SITL broadcasts on udp:127.0.0.1:14550
```
Connect GCS: `udp:127.0.0.1:14550`

### D. Mission Planner UDP Bridge

If using Mission Planner alongside GCS:
- Mission Planner → Config → Planner → Enable UDP output on port 14551
- GCS connect: `udp:127.0.0.1:14551`

---

## API Reference

Base URL: `http://localhost:8000`
Interactive docs: `http://localhost:8000/docs`

### Connection
| Method | Endpoint | Description |
|--------|----------|-------------|
| POST | `/api/connect?connection_string=...` | Connect to drone |
| POST | `/api/disconnect` | Disconnect |
| GET  | `/api/status` | Full drone status snapshot |
| GET  | `/health` | Health check |

### Flight Control
| Method | Endpoint | Body | Description |
|--------|----------|------|-------------|
| POST | `/api/arm` | `{"arm": true}` | Arm/disarm motors |
| POST | `/api/mode` | `{"mode": "GUIDED"}` | Set flight mode |
| POST | `/api/takeoff` | `{"altitude": 10}` | Takeoff to altitude (m) |
| POST | `/api/land` | — | Land at current position |
| POST | `/api/rtl` | — | Return to launch |
| POST | `/api/goto` | `{"lat":0,"lon":0,"alt":10}` | Fly to GPS coordinate |
| POST | `/api/velocity` | `{"vx":0,"vy":0,"vz":0}` | Set NED velocity (m/s) |
| POST | `/api/emergency_stop` | — | Force disarm (⚠ DANGEROUS) |

### Mission Planning
| Method | Endpoint | Body | Description |
|--------|----------|------|-------------|
| POST | `/api/mission/upload` | `{"waypoints":[...]}` | Upload mission |
| POST | `/api/mission/start` | — | Start mission (AUTO mode) |
| POST | `/api/mission/pause` | — | Pause (LOITER) |
| POST | `/api/mission/clear` | — | Clear all waypoints |
| GET  | `/api/mission/download` | — | Download current mission |

### Parameters
| Method | Endpoint | Description |
|--------|----------|-------------|
| GET  | `/api/params` | Get all parameters |
| POST | `/api/params/{name}?value=500` | Set parameter |

### WebSocket Telemetry
```
ws://localhost:8000/ws/telemetry
```
Streams JSON at 10Hz:
```json
{
  "connected": true, "armed": false, "mode": "GUIDED",
  "lat": 22.5726, "lon": 88.3639,
  "alt": 15.2, "relative_alt": 15.2,
  "vx": 0.1, "vy": 0.2, "vz": -0.05,
  "heading": 245.0,
  "roll": 1.2, "pitch": -0.8, "yaw": 245.0,
  "battery_voltage": 12.4, "battery_remaining": 78,
  "gps_fix": 3, "satellites": 12,
  "groundspeed": 3.5, "throttle": 52,
  "lidar_distance": 14.8,
  "timestamp": 1710000000.0
}
```

---

## UI Features

### Map Modes
| Mode | Activation | Behavior |
|------|-----------|----------|
| View | Default | Pan/zoom only |
| GoTo | "SET TARGET" button | Click map → sets goto target → "FLY TO" sends drone |
| Mission | "PLAN MISSION" button | Each click adds a waypoint |

### Flight Controls (Left Panel)
- **ARM/DISARM** — pre-checks run automatically
- **E-STOP** — emergency force disarm (airborne = crash)
- **Takeoff** — set altitude (1–100m) and launch
- **LAND / RTL / LOITER / POSHOLD** — one-click actions
- **Mode buttons** — all ArduCopter modes

### Telemetry (Right Panel)
- **Artificial Horizon (ADI)** — real-time roll/pitch
- **Compass rose** — heading with animated needle
- **Battery bar** — color-coded (green/amber/red)
- **GPS fix status** — fix type + satellite count
- **Live charts** — altitude and groundspeed (60s window)

### Mission Planner (Bottom Panel)
- Add waypoints by clicking the map in Mission mode
- Edit altitude per waypoint
- Upload + start with single button press
- Log viewer with timestamps (last 100 entries)

---

## Pixhawk PID Tuning Notes

For Drone Dozo / custom builds, start with these conservative values:

```
ATC_RAT_RLL_P = 0.12
ATC_RAT_RLL_I = 0.12
ATC_RAT_RLL_D = 0.003
ATC_RAT_PIT_P = 0.12
ATC_RAT_PIT_I = 0.12
ATC_RAT_PIT_D = 0.003
ATC_RAT_YAW_P = 0.18
ATC_RAT_YAW_I = 0.018
WPNAV_SPEED    = 500  (5 m/s cruise)
WPNAV_SPEED_UP = 250  (2.5 m/s climb)
LAND_SPEED     = 50   (0.5 m/s land)
RTL_ALT        = 1500 (15m RTL altitude)
```

Use **Autotune** (AUTOTUNE flight mode) for optimal values for your frame.

---

## TF-Mini LiDAR Integration (Depth)

Wire TF-Mini to Pixhawk Serial4/5:
```
TF-Mini TX → Pixhawk Serial4 RX
TF-Mini RX → Pixhawk Serial4 TX
TF-Mini 5V → Pixhawk 5V
TF-Mini GND → GND
```

Pixhawk parameters:
```
RNGFND1_TYPE  = 20   (TFMini)
RNGFND1_MIN_CM = 30
RNGFND1_MAX_CM = 1200
SERIAL4_BAUD  = 115
SERIAL4_PROTOCOL = 9 (Rangefinder)
```

The GCS displays LiDAR distance in the Telemetry panel under "LiDAR".

---

## Arducam UC-517 Video Stream

The camera is handled separately — connect via Raspberry Pi:

```bash
# On Raspberry Pi (Drone Dozo)
# Stream MJPEG to GCS over WiFi
libcamera-vid -t 0 --codec mjpeg --width 1280 --height 720 \
  --framerate 30 -o - | nc -l 8554
```

Add a video panel to the GCS by opening `http://<pi-ip>:8554` in a browser tab.

---

## Safety Checklist (Pre-flight)

- [ ] Battery fully charged (>12.2V for 3S, >16.0V for 4S)
- [ ] GPS fix ≥ 3D, satellites ≥ 8
- [ ] Home position set (drone booted in position for 30s)
- [ ] All pre-arm checks passing (check GCS log for errors)
- [ ] Propellers tight and undamaged
- [ ] Test arm in STABILIZE, spin props briefly, disarm
- [ ] Clear area of people / obstacles within 15m
- [ ] Set RTL_ALT above all obstacles in area
- [ ] Verify telemetry link is active in GCS

---

## Troubleshooting

| Problem | Cause | Fix |
|---------|-------|-----|
| Cannot connect | Wrong port/baud | Check Device Manager / `ls /dev/tty*` |
| Heartbeat timeout | Flight controller off | Check Pixhawk power LEDs |
| Won't arm | Pre-arm checks failing | Check GCS logs for specific failure |
| GPS won't fix | Indoors | Move outside, wait 2–3 min |
| Mode set fails | Mode not configured | Enable in ArduCopter FLTMODE params |
| LiDAR shows 0 | Wiring / params | Verify RNGFND params and reboot |

---

## Environment Variables

Create `frontend/.env`:
```
REACT_APP_API_URL=http://localhost:8000
```

For remote GCS (Raspberry Pi host):
```
REACT_APP_API_URL=http://192.168.1.100:8000
```
