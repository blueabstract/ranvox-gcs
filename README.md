# Drone GCS — Ground Control Station

Full-stack drone ground control station built with **FastAPI** + **React** + **MAVLink**.

## Quick Start

```bash
# Backend
cd backend && pip install -r requirements.txt
uvicorn main:app --host 0.0.0.0 --port 8000

# Frontend
cd frontend && npm install && npm start
```

Open http://localhost:3000

> **No hardware?** Runs in simulation mode automatically.

See `docs/README.md` for full documentation including hardware wiring, PID tuning, and API reference.
