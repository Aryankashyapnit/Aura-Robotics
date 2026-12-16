# Known Limitations & Future Development Roadmap

## Implemented vs. Conceptual / Unimplemented Capabilities

### Fully Implemented in Browser
- Interactive 35-DOF hierarchical humanoid (`AURA MK-01`) with strict joint clamping, mirroring, pose presets, and 3D part selection.
- 68-part procedural CAD GLB model with Draco compression and 0%–100% exploded mechanical view.
- Analytic Forward Kinematics (FK) and Damped Least Squares (DLS) 3D Arm Inverse Kinematics (IK) with draggable target gizmo.
- 10 keyframed motion clips, timeline scrubbing, keyframe editing, recording, and JSON import/export.
- Rapier 3D physics integration with Kinematic vs. Dynamic modes, playground object spawner, E-stop, and reset.
- Real Center of Mass (COM) + convex-hull support polygon static stability visualization.
- First-person head-mounted RGB & depth viewport with frame capture and projected ground-truth bounding boxes.
- Deterministic natural-language command parser, validator, planner, and execution log.
- Repeated IK reaching trial runner & parameter grid search with live telemetry, CSV export, and IndexedDB project persistence.

### Current Limitations (Honest Scope)
1. **Conceptual Physical Specs:** Mass (`65 kg`), dimensions (`1.75 m`), and motor gains are conceptual simulation figures, not certified physical hardware data.
2. **No Autonomous Bipedal Locomotion:** Dynamic mode uses motorized joint targets without a closed-loop ZMP/MPC walking controller; *Walking Preview* is a keyframed kinematic gait cycle.
3. **Static vs. Dynamic Stability:** Support-polygon containment measures static balance only, not dynamic momentum balance.
4. **Simulated Perception:** Vision Lab bounding boxes are computed from known 3D scene metadata (*Simulated Ground-Truth Perception*), not neural object detection inference.
5. **Unavailable Hardware Telemetry:** Battery SOC, pack voltage, and motor temperatures display `N/A` rather than fabricated numbers.
6. **External Reinforcement Learning:** Training Lab optimizes IK hyperparameters deterministically in-browser; MuJoCo/Gymnasium/Isaac Lab RL loops run externally via the optional backend scaffold.

## Future Roadmap
- **Phase A (Whole-Body Dynamics & Locomotion):** Integrate closed-loop MPC / ZMP balance stabilization and full-body operational-space control via the Python MuJoCo backend.
- **Phase B (URDF / ROS 2 / Isaac Sim Interop):** Add bidirectional URDF import/export and ROS 2 `sensor_msgs/JointState` bridge alongside `aura_mk01.xml`.
- **Phase C (Browser ML Vision):** Optional ONNX Runtime Web / WebGPU vision detector running on captured head-camera frames, clearly separated from ground-truth scene labels.
- **Phase D (RL Policy Rollouts):** Stream trained PyTorch / Isaac Lab policies from the backend over WebSocket for live policy evaluation in the 3D workstation.
