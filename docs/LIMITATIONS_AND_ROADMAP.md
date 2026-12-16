# Known Limitations & Future Development Roadmap

## Implemented vs. Conceptual / Unimplemented Capabilities

### Fully Implemented in Browser (AURA MK-02)
- Sculpted 73-part procedural CAD GLB model (`aura-mk02.glb`) with curved armor, rotary actuators, bearing cages, braided harnesses, translucent smoked visor with dual lenses, and 15 separated collision proxies (`col_link_*`) with toggleable wireframe inspection.
- Interactive 35-DOF hierarchical articulation with strict limit enforcement, `L ↔ R` mirroring, zero-lag ground-pinned Leg Squat IK (`Y = 0.000 m`), bench-supported **Seated Inspection** validation, and 0%–100% exploded anatomy inspection.
- Three industrial environments (**Engineering Studio**, **Robotics Research Lab**, **Warehouse**) with facility colliders, adaptive WebGL quality presets (`Performance`, `Balanced`, `High Quality`, `Cinematic`), and GPU tier probing.
- Wrist-aligned DLS arm IK + collision-aware 5-waypoint Pick-and-Place (`pre_grasp → approach → grasp proximity check → finger closure → Rapier kinematic carry → hollow 5-wall bin drop & geometric containment verification`).
- Fixed `1/60s` Rapier 3D rigid-body physics with live friction/restitution sync, KE/PE calculation, fall monitoring, Center of Mass + 2D convex hull polygon, and instant E-stop/reset.
- Head-mounted RGB & linearized depth feed with central metric distance readout, active head gimbal target tracking, and oriented 3D bounding box (*Simulated Ground-Truth Perception*).
- Natural-language multi-command Mission Control state machine (`IDLE → EXECUTING → VERIFYING → SUCCEEDED / FAILED / STOPPED`), Retry/Stop controls, and Zod-guarded LLM structured action schema validation.
- Deterministic Training Lab episode runner (`Standing Balance`, `Reach Target`, `Track Moving Target`, `Manipulate Object`), 12-trial IK parameter sweep, Isaac Lab JSON config export, telemetry CSV export, Zod v2 IndexedDB persistence, and 9-chapter fullscreen Showcase Mode.

### Current Limitations (Honest Scope)
1. **Conceptual Physical Specs:** Mass (`65.0 kg`), height (`1.75 m`), inertia approximations, and actuator gains are conceptual simulation figures, not certified physical hardware specifications.
2. **Browser Rapier Joint Coverage (`14 / 35` DOFs):** Dynamic Rapier mode actuates 14 primary sagittal/yaw motors across pelvis, waist, neck, shoulders, elbows, wrists, hips, knees, and ankles; the remaining 21 auxiliary/finger DOFs require connecting the optional 35-DOF MuJoCo Python backend (`aura_mk02.xml`).
3. **No Autonomous Bipedal Locomotion or Active In-Browser RL:** Dynamic mode uses PD joint stabilization without a closed-loop ZMP/MPC walking gait; *Walking Preview* is keyframed kinematics, and *Training Lab* executes deterministic episodes/sweeps rather than in-browser neural RL backpropagation.
4. **Static vs. Dynamic Stability:** Support-polygon containment measures static ground-projection balance only, not dynamic angular momentum capture.
5. **Simulated Perception:** Vision Lab bounding boxes project known 3D scene bounding corners (*Simulated Ground-Truth Perception*), not neural image-based inference (zero fabricated confidence scores).
6. **Unavailable Hardware Telemetry & Optional Native Python Wheels:** Unmodeled hardware sensors (battery SOC, winding temperature) report `N/A`. Running full native MuJoCo dynamics on the Python bridge requires installing the optional `mujoco` + `fastapi` wheel dependencies in Python; without them, the server runs safely in deterministic `python_kinematic` fallback.

## Future Roadmap
- **Phase A (Whole-Body MuJoCo Locomotion & RL Policy Rollouts):** Train PPO locomotion and whole-body mobile manipulation policies against `backend/simulation/aura_mk02.xml` using `AuraHumanoidsGymEnv` / NVIDIA Isaac Lab and stream rollouts over WebSocket.
- **Phase B (URDF / ROS 2 Interop):** Add bidirectional URDF import/export and ROS 2 `sensor_msgs/JointState` + `trajectory_msgs/JointTrajectory` bridges.
- **Phase C (Browser ML Vision):** Optional ONNX Runtime Web / WebGPU vision detector on captured head frames cleanly separated from ground-truth OBB diagnostics.
