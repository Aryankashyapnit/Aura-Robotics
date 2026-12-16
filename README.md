# AURA Robotics — AURA MK-02 Engineering Workstation

**Engineering the Future of Physical Intelligence**

[![CI](https://github.com/Aryankashyapnit/Aura-Robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/Aryankashyapnit/Aura-Robotics/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-76E34D.svg)](LICENSE)
[![React](https://img.shields.io/badge/React-19-171B20?logo=react&logoColor=61DAFB)](package.json)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.9-171B20?logo=typescript&logoColor=3178C6)](tsconfig.json)
[![Three.js](https://img.shields.io/badge/Three.js-R3F%20%2B%20Rapier%203D-171B20?logo=threedotjs&logoColor=white)](package.json)

**AURA Robotics** is an interactive 3D humanoid robotics workstation built around **AURA MK-02** (*Autonomous Universal Robotic Assistant — Mark 02*), a conceptual `1.75 m`, `65.0 kg`, `35-DOF` sculpted industrial humanoid platform with rigid hierarchical articulation, grounded leg squat & bench sit kinematics, Rapier 3D physics, collision-aware Pick-and-Place manipulation, exploded 73-assembly CAD inspection, synthetic head-mounted vision, deterministic & queue-driven mission control, a MuJoCo/Gymnasium/Isaac Lab Python backend bridge, and a fullscreen cinematic Showcase Mode.

![AURA Robotics MK-02 Workstation Overview](docs/screenshots/workstation-overview.png)

> **Engineering Honesty Notice:** AURA MK-02 is a conceptual simulation model (`v0.2`). Dimensions, link masses, actuator gains, and PD torque estimates are simulation parameters rather than validated physical hardware specifications. Browser Rapier physics actuates **14 primary planar/hinge DOFs** (`35/35` DOFs require the optional MuJoCo backend). Autonomous dynamic bipedal walking and active GPU neural RL are not running in-browser: *Walking Preview* is keyframed kinematics, *Vision Lab* bounding boxes use *Simulated Ground-Truth Perception* (3D OBB projection), and *Training Lab* executes deterministic episode controllers and parameter grid searches. Unmodeled physical hardware telemetry (battery SOC, winding temperature) reports `N/A`.

---

## Workstation Preview

<table>
  <tr>
    <td width="50%">
      <strong>Robot Studio (Robotics Research Lab · Curved MK-02 Armor)</strong><br />
      <img src="docs/screenshots/robot-studio-whitelab.png" alt="Robot Studio MK-02 in Robotics Research Lab environment" />
    </td>
    <td width="50%">
      <strong>Anatomy Lab (75% Exploded Mechanical View · 73 Assemblies)</strong><br />
      <img src="docs/screenshots/anatomy-exploded-view.png" alt="Anatomy Lab 73-part exploded MK-02 assembly" />
    </td>
  </tr>
  <tr>
    <td width="50%">
      <strong>Motion Lab (Collision-Aware IK Pick &amp; Place into Container)</strong><br />
      <img src="docs/screenshots/motion-lab-ik.png" alt="Motion Lab MK-02 Pick and Place verification" />
    </td>
    <td width="50%">
      <strong>Physics Lab (Warehouse · Rapier Dynamics, KE/PE &amp; Support Hull)</strong><br />
      <img src="docs/screenshots/physics-lab-dynamic.png" alt="Physics Lab dynamic mode and COM stability hull" />
    </td>
  </tr>
  <tr>
    <td width="50%">
      <strong>Vision Lab (Head Optics · Ground-Truth 3D OBB Labels)</strong><br />
      <img src="docs/screenshots/vision-lab-hud.png" alt="Vision Lab head-mounted camera feed and OBB bounding boxes" />
    </td>
    <td width="50%">
      <strong>Fullscreen Showcase Mode (9-Chapter Choreography)</strong><br />
      <img src="docs/screenshots/showcase-mode.png" alt="Fullscreen Cinematic Showcase Mode for AURA MK-02" />
    </td>
  </tr>
</table>

---

## Key Capabilities (AURA MK-02)

| Module | Implemented Engineering Features |
| :--- | :--- |
| **AURA MK-02 CAD Asset** | Original 73-part sculptural humanoid (`public/models/aura-mk02.glb`, `~933 KB` Draco) generated via headless Blender 5.3.1 (`scripts/generate_aura_mk02.py`) featuring subsurface curved titanium-white shells, beveled shoulder/hip housings, rolling bearing cages, braided power/data wiring looms, dual stereo camera optics behind translucent smoked visor glass, M6 fasteners, and 15 separated collision proxy meshes (`col_link_*`). |
| **Robot Studio & Graphics** | 360° orbit/pan/zoom with smooth camera transitions, orthographic & perspective modes, Solid/Wireframe/X-Ray/Skeleton shading, toggleable wireframe collider proxies, procedural PBR brushed-metal/lab-floor textures, HDRI studio Lightformers, WebGL GPU capability detection (`Performance`, `Balanced`, `High Quality`, `Cinematic` quality presets), and three modular facilities: **Engineering Studio**, **Robotics Lab** (charging station, storage racks, optical partition, fiducial board), and **Warehouse** (trusses, bollards, pallet racks). |
| **Anatomy Lab** | 0%–100% smooth exploded view across all 73 named MK-02 mechanical components preserving local frames and restoring exact neutral alignment at 0%, pre-allocated 3D assembly vector guides, searchable hierarchical part tree, and conceptualized mass/material metadata. |
| **Motion Lab & Pick-and-Place** | Analytic FK, wrist-aligned DLS 3D arm IK (`error < 2 cm`), zero-lag ground-pinned Leg Squat IK (`Y = 0.000 m`), grounded **Seated Inspection** onto physical `Inspection Bench` geometry, collision-checked 5-waypoint **Pick-and-Place** (`pre_grasp → approach → grasp proximity check → finger closure → Rapier kinematic carry → hollow 5-wall bin drop & geometric containment verification`), keyframed motion timeline, and JSON clip import/export. |
| **Physics Lab & Stability** | Fixed `1/60s` manual Rapier stepper honoring simulation speed, live collision friction/restitution sync, spawnable playground objects (cubes, spheres, ramps, platforms, obstacles, composite tables, benches, hollow containers), E-stop, safe reset, live Center of Mass + 2D convex hull margin, mechanical KE/PE readouts, and fall monitor. |
| **Vision Lab** | Head-mounted first-person RGB camera and linearized perspective depth buffer with central metric distance sampling, active head gimbal target tracking (`Track Target`), and oriented 3D bounding box (OBB) projection explicitly labeled *Simulated Ground-Truth Perception*. |
| **AI Mission Control** | Natural-language command splitter → local intent parser → workspace/bench/object validator → queued task state machine (`IDLE → EXECUTING → VERIFYING → SUCCEEDED / FAILED / STOPPED`), Retry & Immediate Stop controls, and a Zod-guarded structured LLM action schema validator. |
| **Training Lab & MuJoCo Bridge** | Deterministic episode runner (`Standing Balance`, `Reach Target`, `Track Moving Target`, `Manipulate Object`) plus 12-trial IK parameter sweep (`Recharts` error bars), downloadable Isaac Lab configuration schema JSON, synced 35-DOF MJCF models (`backend/simulation/aura_mk02.xml` + `aura_mk01.xml`), `AuraHumanoidsGymEnv`, and bidirectional `60 Hz` FastAPI WebSocket bridge without conflicting local Rapier physics. |
| **Telemetry & Persistence** | `10 Hz` telemetry ring buffer (`N/A` for unavailable physical signals), CSV export, and Zod-validated v2 IndexedDB project save/load preserving backward compatibility with MK-01 schemas (`'aura-mk01' \| 'aura-mk02'`). |
| **Showcase Mode** | 9-chapter 36.5s fullscreen demonstration hiding workstation chrome seamlessly for unobstructed 3D viewport choreography (360° orbit, exploded 73-part inspection, articulation, grounded squat, live head-camera PiP optics, IK reach, pick-and-place, telemetry) with instant `ESC` exit. |

---

## Technology Stack

- **Frontend:** React 19, TypeScript 5.9, Vite 8, Tailwind CSS v4, Zustand 5, Framer Motion, Recharts, Lucide Icons, Zod
- **3D & Physics:** Three.js, `@react-three/fiber`, `@react-three/drei`, `@react-three/rapier` (Rapier 3D WASM), Google Draco WASM decoders (`public/draco/`)
- **Testing & Tooling:** Vitest (`24` unit & integration tests), Playwright (desktop E2E & WebGL/SwiftShader verification), ESLint, TypeScript (`tsc --noEmit`)
- **CAD & Optional Backend:** Blender 5.3.1 procedural builder (`scripts/generate_aura_mk02.py`), MJCF exporter (`scripts/export_mjcf.py`), FastAPI, Uvicorn, NumPy, MuJoCo, Gymnasium

---

## Quick Start

### Prerequisites

- **Node.js** 20+ (LTS 22 / 24 supported)
- **pnpm** (`npm install -g pnpm`)

### Run Locally

```bash
pnpm install
pnpm run dev
```

Open the local Vite dev server URL printed in the terminal (default: `http://localhost:5173`).

### Verification & Tests

```bash
pnpm exec tsc --noEmit   # Strict TypeScript check
pnpm run lint            # ESLint across codebase
pnpm run test            # Vitest unit & kinematics suite (24 tests)
pnpm run build           # Production Vite bundle -> dist/
pnpm run test:e2e        # Playwright browser E2E suite (4 workflows)
```

### Regenerating the Robot GLB (Optional)

Requires Blender 5.x (`scripts/generate_aura_mk02.py`):

```bash
pnpm run generate:robot
```

### Optional Python / MuJoCo Bridge

The browser workstation runs standalone without Python. To run the optional WebSocket bridge (`ws://localhost:8765/ws/sim`):

```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r backend/requirements.txt
python scripts/export_mjcf.py
uvicorn backend.api.server:app --host 0.0.0.0 --port 8765
```

Connect from **Settings → Optional MuJoCo WebSocket Bridge** inside the app.

---

## Repository Structure

```text
Aura-Robotics/
├── .github/workflows/ci.yml    # Automated typecheck, lint, unit tests, and build
├── backend/                    # Optional FastAPI + WebSocket + MuJoCo simulation bridge
│   ├── api/server.py           # REST reset/state + 60 Hz WebSocket server
│   ├── controllers/pd_controller.py
│   ├── simulation/
│   │   ├── aura_mk02.xml       # Generated 35-DOF MK-02 MJCF humanoid model
│   │   ├── aura_mk01.xml       # Legacy MK-01 MJCF model
│   │   └── mujoco_runner.py    # 35-DOF PD stepper (MuJoCo + kinematic fallback)
│   └── training/
│       ├── gym_env_stub.py     # AuraHumanoidsGymEnv Gymnasium interface
│       └── isaac_lab_config.py # Isaac Lab task & articulation schema export
├── docs/                       # Engineering documentation & workstation screenshots
├── public/
│   ├── draco/                  # Local Draco WASM/JS decoders
│   └── models/
│       ├── aura-mk02.glb       # Primary 73-part MK-02 sculpted humanoid GLB + 15 collider proxies
│       ├── aura-mk01.glb       # Baseline MK-01 archival model
│       └── asset-manifest.json # License, scale, mass, and node manifest
├── scripts/
│   ├── generate_aura_mk02.py   # Procedural Blender 5.3.1 MK-02 CAD builder
│   ├── generate_aura_mk01.py   # Baseline MK-01 procedural CAD builder
│   └── export_mjcf.py          # MJCF XML generator matching frontend joint IDs
├── src/
│   ├── app/                    # Workstation shell and module layout
│   ├── components/             # Reusable UI, top/side/bottom docks, inspector, R3F viewport
│   ├── modules/                # Overview, Studio, Anatomy, Motion, Physics, Vision, Mission, Training, Telemetry, Showcase, Settings
│   ├── robotics/               # Joint limits, FK/IK solvers, grounded squat/sit, pick-and-place, perception, mission queue, training runner
│   ├── services/               # IndexedDB persistence (Zod v2 schema), CSV export, WebSocket client
│   ├── stores/                 # Zustand stores decoupled from frame state
│   ├── tests/                  # Vitest unit & integration specs
│   └── types/                  # Domain TypeScript contracts
└── tests/e2e/                  # Playwright desktop workstation E2E suite
```

---

## Documentation Index

- [Architecture Overview](docs/ARCHITECTURE.md)
- [Asset Licenses & Provenance](docs/ASSET_LICENSES.md)
- [Installation Guide](docs/INSTALLATION.md)
- [Deployment Guide](docs/DEPLOYMENT.md)
- [Known Limitations & Roadmap](docs/LIMITATIONS_AND_ROADMAP.md)

---

## License

Released under the [MIT License](LICENSE). Third-party runtime decoders (`public/draco/`) are distributed under the Apache License 2.0 (Google Draco); see [Asset Licenses & Provenance](docs/ASSET_LICENSES.md).
