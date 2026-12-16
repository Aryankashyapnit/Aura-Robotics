# Architecture Overview

AURA Robotics enforces strict separation between 3D scene rendering, robotic kinematics/control math, physics simulation, state management, persistence, and UI modules.

## Directory Structure

```text
aura-robotics/
├── public/
│   ├── draco/                  # Local Draco WASM/JS decoders (zero CDN dependency)
│   └── models/
│       ├── aura-mk01.glb       # Draco-compressed 68-part / 35-joint humanoid GLB
│       └── asset-manifest.json # Authoritative asset license, scale & node manifest
├── scripts/
│   ├── generate_aura_mk01.py   # Headless Blender 5.3.1 procedural humanoid builder
│   └── export_mjcf.py          # Generates matching MuJoCo MJCF XML model
├── backend/                    # Optional FastAPI + WebSocket + MuJoCo bridge
│   ├── api/server.py
│   ├── controllers/pd_controller.py
│   ├── simulation/mujoco_runner.py
│   ├── simulation/aura_mk01.xml
│   └── training/gym_env_stub.py
├── src/
│   ├── app/                    # WorkstationApp shell & module registry
│   ├── components/
│   │   ├── inspector/          # RightInspector (component metadata, motor/joint tuning)
│   │   ├── layout/             # TopBar, LeftSidebar, BottomDock
│   │   ├── ui/                 # CompactSlider, ActionButton, SectionHeader, StatRow
│   │   └── viewport/           # RobotViewport, AuraRobotModel, DynamicPhysicsRobot, CameraRig, EnvironmentRig, StabilityOverlay, IkTargetGizmo, PlaygroundObjectsLayer
│   ├── modules/                # Lazy-loaded module panels (Overview, Studio, Anatomy, Motion, Physics, Vision, Mission Control, Training, Telemetry, Settings)
│   ├── robotics/
│   │   ├── joints/jointConfig.ts       # 35-DOF limits, defaults, clamping, mirroring, presets
│   │   ├── kinematics/kinematics.ts    # Analytic FK, DLS Arm IK, 2D Convex Hull, COM Stability
│   │   ├── mission/commandPipeline.ts  # Deterministic NL parser -> validator -> planner
│   │   ├── model/                      # Robot specs, liveFrameState, RobotRigController
│   │   ├── motion/motionPresets.ts     # 10 keyframed motion clips & evaluator
│   │   └── sensors/visionPerception.ts # Frustum culling & 2D ground-truth box projection
│   ├── services/               # IndexedDB persistence + Zod schema validation, CSV export, WS client
│   ├── stores/                 # Zustand stores (useRobotStore, useSimulationStore, useTelemetryStore, useProjectStore, useUiStore)
│   ├── types/robotics.ts       # Domain TypeScript contracts
│   └── tests/                  # Vitest unit/integration suite
└── tests/e2e/                  # Playwright browser E2E suite
```

## Real-Time Frame Pipeline (`60 Hz` vs `10 Hz` UI Telemetry)

1. **High-Frequency Loop (`useFrame`):**
   - `RobotRigController` steps joint rotations smoothly within configured `maxVelocity` and joint angle bounds (`kinematic` mode) or decomposes Rapier rigid-body matrices back onto GLB links (`dynamic` mode).
   - Writes instantaneous angles, velocities, end-effector coordinates, COM, and measured FPS into `liveFrameState` without triggering React state updates every frame.
2. **Throttled Telemetry (`~10 Hz`):**
   - Every 100 ms, a snapshot of `liveFrameState` is appended to `useTelemetryStore`'s bounded 360-sample ring buffer for live charts and CSV export.
3. **Mode Isolation:**
   - Switching between **Kinematic Mode** and **Dynamic Physics Mode** increments `physicsResetNonce`, remounting the Rapier `<Physics>` world cleanly and restoring GLB local link transforms when returning to kinematic mode.
