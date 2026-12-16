# AURA Robotics — AURA MK-03 Physical Intelligence Workstation

**Engineering the Future of Physical Intelligence**

[![CI](https://github.com/Aryankashyapnit/Aura-Robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/Aryankashyapnit/Aura-Robotics/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-76E34D.svg)](LICENSE)
[![React](https://img.shields.io/badge/React-19-171B20?logo=react&logoColor=61DAFB)](package.json)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.9-171B20?logo=typescript&logoColor=3178C6)](tsconfig.json)
[![Three.js](https://img.shields.io/badge/Three.js-R3F%20%2B%20Rapier%203D-171B20?logo=threedotjs&logoColor=white)](package.json)

**AURA Robotics** is an interactive 3D humanoid robotics workstation built around **AURA MK-02 / MK-03** (*Autonomous Universal Robotic Assistant*), a conceptual `1.75 m`, `65.0 kg`, `35-DOF` sculpted industrial humanoid platform with rigid hierarchical articulation, native MuJoCo `4.1.0` physics & contact force synchronization, controlled alternating-footstep locomotion, grounded leg squat & bench sit kinematics, Rapier 3D browser fallback physics, collision-aware Pick-and-Place manipulation with slip monitoring, exploded 73-assembly CAD inspection, head-mounted RGB/depth & pixel-segmentation vision, queued mission control with failure recovery, and a Gymnasium/PPO reinforcement learning pipeline.

![AURA Robotics MK-02 Workstation Overview](docs/screenshots/workstation-overview.png)

> **Engineering Honesty Notice:** AURA MK-02/MK-03 is a conceptual simulation model (`v0.3`). Dimensions, link masses, actuator gains, and PD torque estimates are simulation parameters rather than validated physical hardware specifications. Browser Rapier physics actuates **14 primary planar/hinge DOFs** (`35/35` DOFs + calibrated foot contact forces `~303.5 N` run in the native Python MuJoCo `4.1.0` backend). *Controlled Stepping* uses alternating stance/swing leg IK (`solveFootTargetLegIk`) with static balance trim rather than dynamic ZMP/MPC running. *Vision Lab* separates *Simulated Ground-Truth Perception* (3D OBB projection) from *Image Pixel CV* (chromatic connected-component segmentation on rendered RGB pixels, zero fabricated confidence scores). Unmodeled physical hardware telemetry (battery SOC, winding temperature) reports `N/A`.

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

## Key Capabilities (AURA MK-03 Physical Intelligence)

| Module | Implemented Engineering Features |
| :--- | :--- |
| **AURA MK-02/MK-03 CAD Asset** | Original 73-part sculptural humanoid (`public/models/aura-mk02.glb`, `~933 KB` Draco) generated via headless Blender 5.3.1 (`scripts/generate_aura_mk02.py`) featuring subsurface curved titanium-white shells, beveled shoulder/hip housings, rolling bearing cages, braided power/data wiring looms, dual stereo camera optics behind translucent smoked visor glass, M6 fasteners, and 15 separated collision proxy meshes (`col_link_*`). |
| **Robot Studio & Graphics** | 360° orbit/pan/zoom with smooth camera transitions, orthographic & perspective modes, Solid/Wireframe/X-Ray/Skeleton shading, toggleable wireframe collider proxies, procedural PBR brushed-metal/lab-floor textures, HDRI studio Lightformers, WebGL GPU capability detection (`Performance`, `Balanced`, `High Quality`, `Cinematic` quality presets), and three modular facilities: **Engineering Studio**, **Robotics Lab** (charging station, storage racks, optical partition, fiducial board), and **Warehouse** (trusses, bollards, pallet racks). |
| **Anatomy Lab** | 0%–100% smooth exploded view across all 73 named MK-02 mechanical components preserving local frames and restoring exact neutral alignment at 0%, pre-allocated 3D assembly vector guides, searchable hierarchical part tree, and conceptualized mass/material metadata. |
| **Motion Lab, Stepping & Pick-and-Place** | Analytic FK, wrist-aligned DLS 3D arm IK (`error < 2 cm`), zero-lag ground-pinned Leg Squat IK (`Y = 0.000 m`), grounded **Seated Inspection** onto physical `Inspection Bench` geometry, **Controlled Stepping & Balance** (alternating stance weight-shift + `solveFootTargetLegIk` swing trajectories + COM balance trim), collision-checked 5-waypoint **Pick-and-Place** with carry-drift slip monitoring (`pre_grasp → approach → grasp proximity check → finger closure → Rapier kinematic carry → hollow 5-wall bin drop & geometric containment verification`), keyframed motion timeline, and JSON clip import/export. |
| **Physics Lab & MuJoCo 4.1.0 Backend** | Optional native Python **MuJoCo 4.1.0** 35-DOF backend (`aura_mk02.xml`) streaming `60 Hz` root transforms, Z-up→Y-up quaternions, exact `mj_contactForce` foot normal forces (`~303.5 N`), cube tracking, and fall detection over FastAPI WebSocket; browser **Rapier 3D** fallback at fixed `1/60s` manual timestep with live friction/restitution sync, KE/PE readouts, and 2D convex hull COM stability margin. |
| **Vision Lab (Dual Perception)** | Head-mounted first-person RGB camera and linearized perspective depth buffer with central metric distance sampling, active head gimbal target tracking (`Track Target`), **Simulated Ground-Truth Perception** (3D OBB projection, green boxes), and **Image Pixel CV** (`detectObjectsFromRgbPixels` connected-component RGB segmentation on rendered camera pixels, cyan dashed boxes, zero fake confidence scores). |
| **AI Mission Control** | Natural-language command splitter → local intent parser → workspace/bench/object validator → queued task state machine (`IDLE → EXECUTING → VERIFYING → SUCCEEDED / FAILED / STOPPED`) supporting stepping (`"Move toward the target"`, `"Return to the starting position"`), fall-guard E-Stop, automatic 1× manipulation recovery retry, and Zod-guarded structured LLM action schema validation. |
| **Training Lab & PPO RL** | `AuraHumanoidsGymEnv` (`gymnasium.Env`) supporting 4 tasks (`standing_balance`, `arm_reaching`, `target_tracking`, `object_grasping`) with real reward functions and lightweight PPO-clip policy gradient trainers in both Python MuJoCo and browser FK (`Train Policy`), 12-trial IK parameter sweep (`Recharts`), and Isaac Lab config export. |
| **Telemetry & Persistence** | `10 Hz` telemetry ring buffer (`N/A` for unavailable physical signals), CSV export, and Zod-validated v2 IndexedDB project save/load preserving backward compatibility with MK-01 schemas (`'aura-mk01' \| 'aura-mk02'`). |
| **Showcase Mode** | 9-chapter 36.5s fullscreen demonstration hiding workstation chrome seamlessly for unobstructed 3D viewport choreography (360° orbit, exploded 73-part inspection, articulation, grounded squat, live head-camera PiP optics, IK reach, pick-and-place, telemetry) with instant `ESC` exit. |

---

## Technology Stack

- **Frontend:** React 19, TypeScript 5.9, Vite 8, Tailwind CSS v4, Zustand 5, Framer Motion, Recharts, Lucide Icons, Zod
- **3D & Physics:** Three.js, `@react-three/fiber`, `@react-three/drei`, `@react-three/rapier` (Rapier 3D WASM), Google Draco WASM decoders (`public/draco/`)
- **Testing & Tooling:** Vitest (`30` unit & integration tests), Playwright (`5` desktop & fallback E2E workflows), Pytest (`4` MuJoCo & Gymnasium backend tests), ESLint, TypeScript (`tsc --noEmit`)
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
