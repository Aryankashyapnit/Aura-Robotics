# Installation Guide

## Prerequisites
- **Node.js:** v20+ or v22/v24 (verified on Node `v24.16.0`)
- **Package Manager:** `pnpm` (verified on `11.2.2`)
- **Optional (Regenerating 3D Asset):** Blender 5.x (verified on Blender `5.3.1`)
- **Optional (Python / MuJoCo Bridge):** Python 3.10–3.12 (verified on `3.12.3`)

## Frontend Setup
```bash
pnpm install
pnpm run dev
```
Open the local Vite dev server URL shown in the terminal (typically `http://localhost:5173`).

## Regenerating the AURA MK-01 GLB (Optional)
If you modify `scripts/generate_aura_mk01.py`:
```bash
pnpm run generate:robot
```
This invokes headless Blender to rebuild `public/models/aura-mk01.glb` and update `public/models/asset-manifest.json`.

## Optional Python Simulation Bridge Setup
The browser application runs fully standalone without Python. To test the optional FastAPI/WebSocket server:
```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r backend/requirements.txt
python scripts/export_mjcf.py
uvicorn backend.api.server:app --host 0.0.0.0 --port 8765
```
Then open **Settings → Optional MuJoCo WebSocket Bridge** in the web app and connect to `ws://localhost:8765/ws/sim`.
