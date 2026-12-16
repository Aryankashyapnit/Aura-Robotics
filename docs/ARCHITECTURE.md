# Architecture Overview

AURA Robotics enforces strict separation between 3D scene rendering, robotic kinematics/control math, manipulation state machines, physics simulation, state management, persistence, and UI modules.

## Directory Structure

```text
aura-robotics/
├── public/
│   ├── draco/                  # Local Draco WASM/JS decoders (zero CDN dependency)
│   └── models/
│       ├── aura-mk02.glb       # Draco-compressed 73-part / 35-joint MK-02 humanoid GLB + 15 collider proxies
│       ├── aura-mk01.glb       # Baseline MK-01 archival asset
│       └── asset-manifest.json # Authoritative asset license, scale & node manifest
├── scripts/
│   ├── generate_aura_mk02.py   # Headless Blender 5.3.1 MK-02 sculpted humanoid builder
│   ├── generate_aura_mk01.py   # Legacy MK-01 procedural builder
│   └── export_mjcf.py          # Generates matching 35-DOF MuJoCo MJCF XML models
├── backend/                    # Optional FastAPI + WebSocket + MuJoCo bridge
│   ├── api/server.py
│   ├── controllers/pd_controller.py
│   ├── simulation/mujoco_runner.py
│   ├── simulation/aura_mk02.xml
│   ├── simulation/aura_mk01.xml
│   ├── tests/test_mujoco_backend.py # Pytest suite for MuJoCo physics & Gymnasium PPO
│   └── training/
│       ├── gym_env_stub.py     # AuraHumanoidsGymEnv (4 tasks) & PPO-clip trainer
│       └── isaac_lab_config.py
├── src/
│   ├── app/                    # WorkstationApp shell & module registry (hides chrome cleanly in Showcase Mode)
│   ├── components/
│   │   ├── inspector/          # RightInspector (component metadata, motor/joint tuning)
│   │   ├── layout/             # TopBar, LeftSidebar, BottomDock
│   │   ├── ui/                 # CompactSlider, ActionButton, SectionHeader, StatRow
│   │   └── viewport/           # RobotViewport (+ ViewportResizeSync & GPU prober), AuraRobotModel, DynamicPhysicsRobot, CameraRig, EnvironmentRig, StabilityOverlay, IkTargetGizmo, PlaygroundObjectsLayer
│   ├── modules/                # Lazy-loaded panels + ShowcaseController (Overview, Studio, Anatomy, Motion, Physics, Vision, Mission Control, Training, Telemetry, Settings)
│   ├── robotics/
│   │   ├── joints/jointConfig.ts       # 35-DOF limits, defaults, clamping, mirroring, presets
│   │   ├── kinematics/
│   │   │   ├── kinematics.ts           # Analytic FK, wrist-aligned DLS Arm IK, grounded Squat & Bench Sit, Balance Trim, COM Stability
│   │   │   └── steppingController.ts   # Alternating stance/swing leg IK controlled stepping controller
│   │   ├── manipulation/manipulationController.ts # Collision-checked 5-waypoint pick-and-place + slip monitor & bin bounds verification
│   │   ├── mission/
│   │   │   ├── commandPipeline.ts      # Deterministic NL parser -> scene validator -> Zod LLM schema guard
│   │   │   └── missionExecutor.ts      # Queued autonomous task state machine + fall-guard + 1x recovery retry
│   │   ├── model/                      # Robot specs (73 parts), procedural PBR maps, liveFrameState, RobotRigController
│   │   ├── motion/motionPresets.ts     # 10 keyframed motion clips & evaluator
│   │   ├── sensors/
│   │   │   ├── visionPerception.ts     # Frustum culling & oriented 3D bounding box (OBB) projection
│   │   │   └── imageObjectDetector.ts  # Chromatic connected-component RGB pixel segmentation detector
│   │   └── training/trainingRunner.ts  # Deterministic episode evaluation, PPO-clip rollout & Isaac Lab schema exporter
│   ├── services/               # IndexedDB persistence + Zod v2 validation, CSV export, WS bridge client
│   ├── stores/                 # Zustand stores decoupled from per-frame updates
│   ├── types/robotics.ts       # Domain TypeScript contracts
│   └── tests/                  # Vitest unit/integration suite
└── tests/e2e/                  # Playwright desktop workstation E2E suite
```

## Real-Time Frame Pipeline & Optimization

1. **High-Frequency Loop (`useFrame`):**
   - `RobotRigController` steps velocity-bounded joint targets in `kinematic` mode and locks foot soles flush at `Y = 0.000 m` during squats/poses (`solveGroundedRootPose`), seats the pelvis onto physical bench fixtures during sitting, or maps world link transforms from Rapier (`dynamic` mode) or WebSocket (`mujoco_ws` mode) without feedback echo loops.
   - `stepManipulationFrame` and `stepMissionQueueFrame` track elapsed timing in module memory and commit Zustand store updates strictly on phase transitions, preventing per-frame React re-render churn.
2. **Throttled Telemetry (`~10 Hz`):**
   - Raw frame intervals (`1 / rawDelta`) feed `liveFrameState.fps`; every 100 ms, telemetry appends to `useTelemetryStore`'s bounded 360-sample ring buffer for Recharts plots and CSV export.
3. **Physics Isolation & Fixed Stepping:**
   - `<Physics paused>` delegates advancing Rapier cleanly to `PhysicsManualStepper` at a fixed `1/60s` step honoring `simSpeed`, disabling browser Rapier dynamics automatically when the MuJoCo WebSocket backend assumes control.
