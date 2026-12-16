# Known Limitations & Future Development Roadmap

## Implemented vs. Conceptual / Unimplemented Capabilities

### Fully Implemented (AURA MK-03 Physical Intelligence)
- Sculpted 73-part procedural CAD GLB model (`aura-mk02.glb`) with curved armor, rotary actuators, bearing cages, braided harnesses, translucent smoked visor with dual lenses, and 15 separated collision proxies (`col_link_*`) with toggleable wireframe inspection.
- Interactive 35-DOF hierarchical articulation with strict limit enforcement, `L ↔ R` mirroring, zero-lag ground-pinned Leg Squat IK (`Y = 0.000 m`), bench-supported **Seated Inspection** validation, **Controlled Stepping & Balance Trim** (`stepLocomotionFrame` + `solveFootTargetLegIk`), and 0%–100% exploded anatomy inspection.
- Three industrial environments (**Engineering Studio**, **Robotics Research Lab**, **Warehouse**) with facility colliders, adaptive WebGL quality presets (`Performance`, `Balanced`, `High Quality`, `Cinematic`), and GPU tier probing.
- Wrist-aligned DLS arm IK + collision-aware 5-waypoint Pick-and-Place with carry-drift slip detection (`pre_grasp → approach → grasp proximity check → finger closure → Rapier kinematic carry → hollow 5-wall bin drop & geometric containment verification`).
- Optional native **MuJoCo 4.1.0** 35-DOF physics backend streaming `60 Hz` root transforms, exact `mj_contactForce` foot normal forces, cube tracking, and fall detection over FastAPI WebSocket; browser **Rapier 3D** fallback at fixed `1/60s` manual timestep with live friction/restitution sync, KE/PE calculation, fall monitoring, Center of Mass + 2D convex hull polygon, and instant E-stop/reset.
- Head-mounted RGB & linearized depth feed with central metric distance readout, active head gimbal target tracking, *Simulated Ground-Truth Perception* (3D OBB projection), and *Image Pixel CV* (`detectObjectsFromRgbPixels` connected-component segmentation on rendered camera pixels).
- Natural-language multi-command Mission Control state machine (`IDLE → EXECUTING → VERIFYING → SUCCEEDED / FAILED / STOPPED`) supporting stepping commands, fall-guard E-Stop, automatic 1× manipulation recovery retry, and Zod-guarded LLM structured action schema validation.
- Gymnasium-compatible `AuraHumanoidsGymEnv` (`standing_balance`, `arm_reaching`, `target_tracking`, `object_grasping`) + lightweight PPO-clip policy gradient trainers (`train_ppo_clipped_episodes` in Python MuJoCo, `runPolicyGradientTrainingDemo` in browser FK), 12-trial IK parameter sweep, Isaac Lab JSON config export, telemetry CSV export, Zod v2 IndexedDB persistence, and 9-chapter fullscreen Showcase Mode.

### Current Limitations (Honest Scope)
1. **Conceptual Physical Specs:** Mass (`65.0 kg`), height (`1.75 m`), inertia approximations, and actuator gains are conceptual simulation figures, not certified physical hardware specifications.
2. **Browser Rapier Joint Coverage (`14 / 35` DOFs):** Dynamic Rapier mode actuates 14 primary sagittal/yaw motors across pelvis, waist, neck, shoulders, elbows, wrists, hips, knees, and ankles; the remaining 21 auxiliary/finger DOFs require connecting the optional 35-DOF MuJoCo Python backend (`aura_mk02.xml`).
3. **Controlled Stepping vs. Dynamic Running/ZMP MPC:** Browser *Controlled Stepping* uses alternating stance/swing leg IK (`solveFootTargetLegIk`) with static balance trim; full dynamic ZMP/MPC bipedal running and push-recovery require training whole-body RL policies in MuJoCo / Isaac Lab.
4. **Static vs. Dynamic Stability:** Support-polygon containment measures static ground-projection balance only, not dynamic angular momentum capture.
5. **Lightweight Vision & RL Scope:** Browser *Image Pixel CV* uses chromatic connected-component segmentation (`detectObjectsFromRgbPixels`) without neural weights, and the PPO-clip trainers use lightweight linear-Gaussian policies (60–200 episodes) rather than multi-million-step deep actor-critic networks (PyTorch/Isaac Lab GPU).
6. **Unavailable Hardware Telemetry & Optional Native Python Wheels:** Unmodeled hardware sensors (battery SOC, winding temperature) report `N/A`. Running full native MuJoCo dynamics requires installing `backend/requirements.txt` (`mujoco`, `fastapi`, `gymnasium`, `numpy`); without them, the server falls back to `python_kinematic` and the browser runs standalone with Rapier 3D.

## Future Roadmap
- **Phase A (Deep GPU PPO & Whole-Body Locomotion):** Train deep PyTorch/Isaac Lab actor-critic locomotion policies against `backend/simulation/aura_mk02.xml` and stream real-time rollouts over WebSocket.
- **Phase B (URDF / ROS 2 Interop):** Add bidirectional URDF import/export and ROS 2 `sensor_msgs/JointState` + `trajectory_msgs/JointTrajectory` bridges.
- **Phase C (Neural ONNX/WebGPU Vision):** Optional ONNX Runtime Web / WebGPU object detector on captured head frames alongside ground-truth OBB diagnostics.
