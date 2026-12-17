# AURA MK-09 — Canonical Engineering Digital Twin Specification

## 1. Coordinate & Unit Conventions
- **Physics (MJCF / URDF):** Right-handed Z-up (`+X` robot left, `-Y` robot forward, `+Z` up), meters, kilograms, radians.
- **Web Viewport (Three.js / glTF):** Right-handed Y-up (`+X` right/left mirrored via conversion, `+Y` up, `+Z` forward), meters.
- **Scale:** `1.0 unit = 1.0 meter`.

## 2. Nominal Physical Parameters (Conceptual Simulation Twin)
- **Target Standing Height:** `1.75 m`
- **Nominal Total Mass:** `~65.0 kg` (sum of rigid link masses in `aura_mk02.xml` & `robotSpec.ts`)
- **Total Articulated DOFs:** `35` revolute joints (`31` body DOFs + `4` hand/finger curl DOFs)

## 3. Redesigned Opposing-Finger Hand (MK-09)
- **Palm Chassis:** `0.128 m × 0.072 m × 0.028 m` (`0.55 kg`)
- **Finger Bank (`part_l/r_fingers_assembly`):** mounted at `x = -0.062 m`, `y = 0`, `z = -0.024 m`, range `[-0.45, +0.95] rad`, high-friction pad (`friction="1.8 0.04 0.004"`).
- **Opposable Thumb (`part_l/r_thumb_assembly`):** mounted at `x = +0.062 m`, `y = 0`, `z = -0.024 m`, range `[-0.45, +0.95] rad`, symmetric opposing pad.
- **Open Grasp Clearance:** `0.1575 m` (verified via `measure_hand_open_clearance()`), accommodating `0.080–0.095 m` test cubes with collision-free entry.

## 4. Asset Synchronization Pipeline
1. **MJCF Physics (`scripts/export_mjcf.py` -> `backend/simulation/aura_mk02.xml`):** Canonical link origins, joint axes, limits, masses, contact pads, and PD position actuators.
2. **URDF Interoperability (`scripts/export_urdf.py` -> `backend/simulation/aura_mk02.urdf`):** Parsed directly from `aura_mk02.xml` so all 35 revolute joint names, origins, axes, limits, and visual/collision boxes match 1:1.
3. **CAD Mesh Inspection (`scripts/export_hand_stl.py` -> `public/models/aura-hand-assembly.stl`):** Binary STL generated directly from the parametric opposing-hand dimensions. *Note: Native `.step` B-Rep solid export requires CadQuery/OpenCASCADE (not installed in this environment); polygon meshes are never renamed to `.step`.*
4. **Web Visual Twin (`public/models/aura-mk02.glb` + `src/robotics/model/robotSpec.ts`):** Preserved 73-part Draco-compressed glTF visual mesh with matching 35 joint IDs.
