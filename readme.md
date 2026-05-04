RBE 521 Legged Robotics Final Project

# G1 Dev — Unitree G1 Walking Controller

ROS2 Humble controller for the Unitree G1 29-DOF humanoid robot, targeting MuJoCo simulation and real hardware.

---

# Documentation (Doxygen)
Generate or regenerate the HTML reference for the controller code:
```bash
cd ~/g1_dev/g1_controller && doxygen Doxyfile
xdg-open docs/html/index.html
```
The `Doxyfile` is checked in; output lands in `g1_controller/docs/html/` and is gitignored.

# Quick Start for Simulation 

```bash
# Terminal 1 — simulator (strips conflicting ROS2 library paths)
python3 ~/g1_dev/g1_controller/launch/launch_mujoco.py

# Terminal 2 — controller
bash -c 'source ~/unitree_ros2/setup_local.sh && exec zsh'
export ROS_DOMAIN_ID=1
ros2 launch g1_controller g1_controller.launch.py
```

# Quick Start for Real Robot 
 - Power Robot On
 - Point computer to robots ip address and netmask
 - 192.168.123.222 & 255.255.255.0
 - R2+L2 & L2+A for debug mode (idk if this is needed)
 - Once connected the sourcing and ros2 topic list
- bash -c 'source ~/unitree_ros2/setup.sh && exec zsh'
- or
- source ~/unitree_ros2/setup.sh
- To ssh into robot
- ssh unitree@192.168.123.164
- password: 123

# To view Lidar Point Cloud
- Set rviz fixed frame
- livox_frame

Rebuild after changes:

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select g1_controller
```

---

## Status

**Standing works under QPIK.** Robot self-balances on flat ground using a RoMoCo-style position-level Newton IK driving `qm_des`, with joint PD around `qm_des` and the whole-body QP supplying gravity-comp feedforward. Recovers from gentle disturbances; hard drops still cause falls (see "Hard-drop balance" under Next Steps).

**Walking is next.** See "Next Steps" below.

---

## Repository Structure

```
g1_dev/
├── setup_dev.sh
└── g1_controller/
    ├── CMakeLists.txt
    ├── package.xml
    ├── Doxyfile                    # Doxygen config (output → docs/html/)
    ├── config/
    │   ├── gains.yaml              # Stage 1–2 + Stage 3 per-joint PD; IK + balance params
    │   ├── qp_gains.yaml           # WholeBodyQP gains, weights, lambdas, torque limits
    │   ├── debug.yaml               # 1 Hz log toggles + Stage 3 behavior flags
    │   └── scene_29dof.xml         # Custom MuJoCo scene (friction, solver settings)
    ├── config_29dof/
    │   ├── g1_29dof.urdf           # Full 29-DOF URDF — loaded by Pinocchio
    │   ├── g1_29dof.xml            # Robot model (MuJoCo)
    │   └── meshes/
    ├── launch/
    │   ├── g1_controller.launch.py # Loads gains + qp_gains + debug yaml at startup
    │   └── launch_mujoco.py
    ├── include/g1_controller/
    │   ├── gait_controller.hpp     # State machine + ControllerGains/Stage3Behavior structs
    │   ├── posik.hpp               # PosIK: Newton IK with warm-start (drives qm_des)
    │   ├── gravity_comp.hpp        # Free functions: assumed_contact_force, analytical_u_legs
    │   ├── stage3_diagnostics.hpp  # 1 Hz log frame + Stage3Diagnostics
    │   ├── kinematics.hpp          # LegKinematics: PoE FK/IK (Stage 2)
    │   ├── robot_dynamics.hpp      # RobotDynamics: Pinocchio reduced-model wrapper
    │   ├── whole_body_qp.hpp       # WholeBodyQP: Clarabel QP for gravity-comp feedforward
    │   ├── robot_state.hpp
    │   ├── joint_commands.hpp
    │   ├── desired_command.hpp
    │   └── torque_solver.hpp
    └── src/
        ├── gait_controller.cpp     # Stage 1 / 2 / 3 dispatch — calls into PosIK + gravity_comp + diag
        ├── posik.cpp               # 18×18 Newton IK with stand_q anchor (or warm-start)
        ├── gravity_comp.cpp        # Static gravity-comp helpers
        ├── stage3_diagnostics.cpp  # Throttled 1 Hz status logger, gated by debug.yaml flags
        ├── kinematics.cpp
        ├── robot_dynamics.cpp      # Pinocchio FK/CRBA/RNEA + buildReducedModel
        ├── whole_body_qp.cpp       # Clarabel QP solve
        ├── g1_controller_node.cpp  # ROS2 node: param load, lowstate ↔ lowcmd bridge
        ├── robot_state.cpp
        ├── joint_commands.cpp
        └── common/
            └── motor_crc_hg.cpp    # Vendored CRC for Unitree LowCmd
```

---

## Data Flow

```
unitree_mujoco / hardware
    │  "lowstate" (500 Hz)
    ▼
RobotState::update()       [robot_state.cpp]
    │  2 ms timer
    ▼
GaitController::step()     [gait_controller.cpp]  ← edit this
    │
    ▼
build_low_cmd() + CRC      [joint_commands.cpp]
    │  "/lowcmd"
    ▼
unitree_mujoco / hardware
```

---

## Motor Control Interface

Motor command executed on hardware: `τ = kp*(q_des − q) + kd*(dq_des − dq) + tau`

| Field | Description |
|-------|-------------|
| `q`   | Desired position (rad) |
| `dq`  | Desired velocity (rad/s) |
| `kp`  | Position gain (N·m/rad) |
| `kd`  | Damping gain (N·m/(rad/s)) |
| `tau` | Feedforward torque (N·m) |

Stage 3 per-joint leg gains (per leg, hip_pitch → ankle_roll): `kp = [500, 500, 375, 375, 375, 375]`, `kd = [8, 8, 8, 8, 8, 8]`. Bumped 2.5× over RoMoCo's QPIK reference (200 / 150) so the IK's small `|qm-q|` step produces enough joint torque to carry body-pitch balance through joint PD alone — no analytical ankle hack required. All values live in `config/gains.yaml`.

Every `LowCmd` must have a valid CRC32 — `build_low_cmd()` handles this automatically.

---

## Controller Behaviour

`GaitController::step()` runs every 2 ms and dispatches by elapsed time:

| Stage | Time  | Behaviour |
|-------|-------|-----------|
| 1     | 0–3 s | Blend joint positions from current pose → zero |
| 2     | 3–6 s | Interpolate zero → IK stand pose; PoE per-leg gravity compensation |
| 3     | 6 s+  | **QPIK standing balance** — Newton IK → `qm_des`, joint PD around `qm_des`, QP gravity-comp feedforward |

### Stage 3 — Standing Controller (QPIK)

Each 2 ms tick `stage3_balance()` runs five layers:

1. **Pinocchio reduced full-body model** (`RobotDynamics`). Loads `g1_29dof.urdf` and locks the 17 upper-body joints at the standing arm pose via `buildReducedModel`. The reduced model has `NV=18` (free-flyer + 12 leg joints); upper-body mass is preserved on the pelvis as a rigid sub-tree. **Total mass: 35.12 kg.**
2. **WholeBodyQP** (`whole_body_qp.cpp`). Solves for `u` (joint torques) consistent with EOM, contact, friction cone, and torque limits. With B3-3 the cost reduces to `||ddy||²` (output PD law disabled in YAML); the QP is acting purely as a dynamics-feasible gravity-comp source. `u` is applied as the leg-joint feedforward when `apply_qp_u: true`.
3. **PosIK** (`posik.cpp`). Each tick iterates Newton steps on the 18×18 system `[Jh; Jya] · v = [0; yd − ya]` until `‖yd − ya‖ < 1e-3` or 5 iterations. Outputs `y = [com_relmid_xyz; pitch; roll; yaw]`. Newton legs anchor at `stand_q` each tick (or warm-start from previous `qm_des` when `use_warm_start_ik: true`). 6-DOF rigid contact in `Jh` keeps the system well-conditioned. Returns `qm_des`.
4. **Joint PD around `qm_des`** with per-joint gains from `gains.yaml`. The IK's typical `|qm_des − q|` of ~0.09 rad produces ~45 N·m on the most-deviated joint — the dominant balance feedback path.
5. **Optional analytical ankle PD** (`apply_ankle_balance_pd: false` by default). Legacy safety net that adds `+balance_kp·pitch + balance_kd·dpitch` directly to both ankle pitch joints. Off in QPIK mode because it's ankle-specific and can't extend to walking.

Final motor command per leg joint: `q_des = qm_des[i]`, `dq_des = qmdot_des[i]`, `tau = u_gcomp[i]`, plus per-leg `kp/kd` from `gains.yaml`.

**1 Hz status log** (every block toggleable in `debug.yaml`):
```
[gcomp] F_L=[...] F_R=[...]  base_resid=[...]
  g(q)_joints: hp[L,R] hr[L,R] hy[L,R] kn[L,R] ap[L,R] ar[L,R]
  u_gc:        hp[L,R] hr[L,R] hy[L,R] kn[L,R] ap[L,R] ar[L,R]
  mode: ankle_PD=OFF  qp_u=ON   posIK=ON   -> FULL QPIK
[QP t=Xs]  pitch=...  roll=...  com=[...]  FL=[...]  FR=[...]  u_max=...  ok=1
  u: ...
  ddy_des_pitch=...  ddq_pitch=...  ddq_z=...
  H_base=[...]  biasL=[...]  biasR=[...]
[B0] ok=1  |u_qp|_max=...  |u_qp-u_grav|_max=...  Fz_imbal=...%
  diff(u_qp - u_grav): ...
  L-R asym(u_qp): ...
  PosIK: |qm-q|_max=...  |qm-stand|_max=... rad (... deg)  pitch=...  iter=...  ||err||=...
```

---

## Joint Index Reference

| Index | Joint |
|-------|-------|
| 0–5   | Left leg: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll |
| 6–11  | Right leg (same order) |
| 12    | WAIST_YAW |
| 13–14 | WAIST_ROLL, WAIST_PITCH (locked at stand pose) |
| 15–19 | Left arm: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll |
| 20–21 | LEFT_WRIST_PITCH, LEFT_WRIST_YAW (locked) |
| 22–28 | Right arm (same order) |

---

## Tunable parameters

All Stage-1/2/3 PD gains, IK / balance parameters, QP gains, and debug toggles live in YAML — **no rebuild needed, just relaunch.**

| File | What's in it |
|------|--------------|
| `config/gains.yaml`     | Stage 1/2 leg + arm PD; Stage 3 per-joint PD (`stage3_kp_*`, `stage3_kd_*`); IK clip `ik_step_max`; analytical balance `balance_kp/kd`. |
| `config/qp_gains.yaml`  | WholeBodyQP output PD (`qp_kp_*`, `qp_kd_*`), tracking weights, regularization (`qp_lambda*`), torque limits, friction cone. |
| `config/debug.yaml`     | 1 Hz log block toggles (`debug_log_gcomp`, `_qp`, `_b0`, `_posik`, `_mode`); Stage 3 behavior flags (`use_pos_ik`, `apply_qp_u`, `apply_ankle_balance_pd`, `use_warm_start_ik`). |

A few hard-coded constants (live in code because they're geometric/IK setup, not runtime tunables):

| Constant | Value | Purpose |
|----------|-------|---------|
| `STAND_Z` | `-0.630 m` | Stand pose foot height below pelvis (light crouch, ~12° knee bend). |
| `kZeroDuration` / `kStandDuration` | `3.0 s` each | Stage 1 and Stage 2 ramp durations. |
| Newton IK `kMaxIter` / `kTol` | `5` / `1e-3` | PosIK convergence limits. |

---

## Next Steps — Walking (Phase 2)

QPIK is in place; walking now reduces to generating a moving `yd(t)` and updating the IK contact set per phase.

| Step | Task |
|------|------|
| P2-A | Walking state machine (DS / SS_left / SS_right) with phase variable τ ∈ [0,1]. Hardcoded timing: T_DS≈0.2 s, T_SS≈0.5 s. |
| P2-F | Lateral CoM shift (do this *before* P2-B/C/D). Set `yd[com_y]` to a sinusoid that moves COM over the upcoming stance foot. Required before lifting a swing foot, otherwise the robot tips toward swing-leg side. |
| P2-B | Swing foot trajectory — drop the swing foot's rows from `Jh` and add 6 swing-foot rows to `Jya`. Bezier z-lift ~3 cm, xy interpolate from current foot pose to footstep target. |
| P2-C | Per-leg motor commands — IK handles stance/swing routing once contacts change; bookkeeping is in the state machine telling the IK which feet are stance. |
| P2-D | In-place stepping verification — alternate support, no forward motion. Holds for 30 s = stepping kinematics + balance are sound. |
| P2-E | Forward stepping — LIPM-derived next-step target (`step_length·forward + step_width·lateral`) replaces the in-place pose. |

Reference: `~/RoMoCo/src/romoco_control/src/torque_solver_tscqp_ik.cpp` and `~/RoMoCo/TORQUE_SOLVER_EXPLANATION.md`.

### Hard-drop balance — deferred until walking is up

The pure position-feedback IK can't catch hard drops because the loop has no body-angular-velocity feedback path (kd is per-joint only). Three options for when we revisit:

- Add a `dyd_des` velocity-feedforward term to the IK rhs (will be needed during walking transients anyway, so this is the natural path).
- Re-enable the QP output PD law with proper posture regularization (the fix for the rank-deficient cost that caused asymmetric solutions earlier).
- Bring up a DCM / capture-point reactive layer.

---

## Dependencies

| Repo / Library | Location | Purpose |
|----------------|----------|---------|
| unitree_ros2 | `~/unitree_ros2` | ROS2 message types + CycloneDDS setup |
| unitree_sdk2 | `/opt/unitree_robotics` | Hardware SDK |
| unitree_mujoco | `~/unitree_mujoco` | MuJoCo simulator with DDS bridge |
| RoMoCo | `~/RoMoCo` | Reference QPIK / TSCQP implementation |
| Clarabel.cpp | `~/repos/Clarabel.cpp` | Interior-point QP solver |
| Pinocchio | `/opt/ros/humble` | Rigid-body dynamics (CRBA, RNEA, Jacobians, `buildReducedModel`) |
