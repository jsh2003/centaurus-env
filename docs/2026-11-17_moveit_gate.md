# MoveIt gate in the Digital Twin — 17 Nov 2026

- **Result:** passed in the sim. `arm.ik_backend = moveit`, `arm.ik_service = /r100_0000/compute_ik`.
- **Requirements:** FR-3 (split target, refuse with a reason), FR-6 (collision-aware arm goal), FR-7
  (arm goal from the measured base pose), VR-1.
- **Who / where:** Lartey, cloud VM `centaurus-poc`, sim already running since 12 Nov
  (`eps_bringup/eps_sim.launch.py`, RTF < 1, load 12–14 on 4 vCPU). Nothing was commanded to move:
  only FK, IK and state-validity queries.
- **Not covered:** the real robot (no MoveIt on R100-0135 yet, ADR-008), the mounting plate (not in the
  model), the arm path between start and goal (see "Open items").

## 1. How `move_group` was started

The sim launch starts no `move_group`. The generated
`~/clearpath/manipulators/launch/manipulators-service.launch.py` is empty, and it stays empty even with
`manipulators.moveit.enable: true`: `clearpath_generator_gz` (`launch/generator.py`,
`generate_manipulators`) writes the file without any include, and neither `clearpath_gz/simulation.launch.py`
nor `robot_spawn.launch.py` starts MoveIt (read 18 Nov). The flag is read only by the launch generator
for the real robot (`clearpath_generator_common/launch/generator.py`: `launch_moveit`). The Clearpath generator did write `~/clearpath/manipulators/config/moveit.yaml` (OMPL,
CHOMP, KDL, controller `arm_0_joint_trajectory_controller`) and `~/clearpath/robot.srdf`. Started by
hand, reading `~/clearpath/` only:

```bash
ros2 launch clearpath_manipulators moveit.launch.py setup_path:=$HOME/clearpath/ use_sim_time:=true
```

- Package `clearpath_manipulators` (apt, `/opt/ros/jazzy`); it starts `move_group` in the robot
  namespace (`/r100_0000`) with the robot URDF, the SRDF and `moveit.yaml`, joint states from
  `platform/joint_states`.
- Binary: the source overlay (MoveIt 2.14.1, `~/clearpath_ws/install/moveit_ros_move_group`). The
  ABI risk (overlay on apt 2.12.4, CLAUDE.md §4) did **not** show up: ready after about 5 s, FK, IK and
  state validity worked during the whole session.
- Log warnings: 11 Ridgeback links without collision geometry (known, CLAUDE.md §8); octomap without a
  3D sensor (harmless, we use no sensor).
- `allow_trajectory_execution: True` and the action `/r100_0000/execute_trajectory` exist. CENTAURUS
  never calls them: only `arm_interface` sends arm trajectories (design rule, CLAUDE.md §5).

## 2. Verified names (sim)

| Item | Value |
|---|---|
| IK service | `/r100_0000/compute_ik` (`moveit_msgs/srv/GetPositionIK`) |
| also available | `compute_fk`, `check_state_validity`, `plan_kinematic_path`, `get_planning_scene`, action `move_action` |
| Planning group | `arm_0` (SRDF; group states `home`, `zero`) |
| IK link / frame | `arm_0_end_effector_link` in `arm_0_base_link` |
| IK solver | `kdl_kinematics_plugin/KDLKinematicsPlugin` (only IK plugin installed; no TRAC-IK / pick_ik) |
| Joint limits (URDF) | joints 1, 3, 5, 7 continuous; joint 2 ±2.41, joint 4 ±2.66, joint 6 ±2.23 rad |

Tool axis = +z of `arm_0_end_effector_link`: all-zero joints give the tip at (0, −0.025, 1.187) m in
`arm_0_base_link` with z axis (0, 0, 1), the arm pointing straight up.

## 3. Method

A read-only probe (rclpy, not in the repository) drew random joint states within the URDF limits,
kept the collision-free ones (`check_state_validity`), and took their tip pose with `compute_fk` as a
target. Every target is therefore reachable without collision by construction. Then `compute_ik`
with `avoid_collisions = true` and the result checked again with `compute_fk`. Three random series of
40 targets (seeds 7, 11, 23).

The task fixes only the tool axis (rotation about it free, decided 10 Nov), but `GetPositionIK` needs
a full orientation. Compared:

| Strategy | Solved (3 × 40) |
|---|---|
| full pose of the sample (orientation known) | 34, 31, 37 |
| tool axis, one fixed roll, seed = current state (arm straight up, singular) | 33, 36, 34 |
| tool axis, one fixed roll, seed = SRDF `home` | 35, 30, 34 |
| tool axis, one fixed roll, seed = Retract of the real arm (13 Nov) | 35, 34, 36 |
| **tool axis, up to 8 roll angles (45° steps), seed `home`** | **40, 40, 40** |

With 8 roll angles: position error ≤ 0.01 mm, tool-axis error ≤ 0.001°, median 3–4 ms, maximum
0.11 s per target; 75 % of the targets were solved at the first roll, none needed more than 5.
KDL with a single orientation fails on 10–25 % of reachable targets, which would break VR-2
(≥ 8 of 10).

Path check (one series per seed): the straight joint-space line from `home` to each of the 120 IK
solutions, 30 samples, was collision-free in 120 of 120 cases.

Refusals:

| Target (arm base frame) | `avoid_collisions = true` | without collision check |
|---|---|---|
| 1.2 m in front (beyond the 0.902 m reach) | `NO_IK_SOLUTION` | `NO_IK_SOLUTION` |
| 0.3 m in front, 0.15 m below the arm base (inside the platform) | `NO_IK_SOLUTION` | `NO_IK_SOLUTION` |
| 0.35 m behind, 0.05 m below the arm base | `NO_IK_SOLUTION` | solution hits `chassis_link` and `riser_link` |

So the collision model contains the platform and the sim riser, and `avoid_collisions` refuses
solutions that hit them. MoveIt returns the same code for "out of reach" and "collides".

## 4. Consequences in the code (branch `sd5.2-moveit-ik`)

- `centaurus_arm/core/tool_axis.py` (new, pure Python): quaternion from tool axis + roll, roll
  candidates. L1 tests `test/test_tool_axis.py`.
- `MoveItIkBackend` implemented: tries `arm.ik_roll_samples` roll angles, `avoid_collisions = true`,
  returns only the 7 arm joints (the solution also lists the wheel joints). If every roll fails it
  solves once more **without** collision checking only to name the cause in the reason
  ("... collides with the robot, the plate or the planning scene" vs "... out of reach for this
  tool axis", FR-3); that solution is never returned. L2 tests `test/test_moveit_ik_backend.py`
  against a fake `GetPositionIK` server.
- Checked against the live `move_group`: 30 of 30 random reachable targets solved (≤ 0.004 mm,
  ≤ 0.001°, none in collision, median 4 ms); the two refusal cases give the two different reasons;
  a missing service is refused with its name.
- Config: `common.yaml` `arm.ik_backend: moveit`, `arm.ik_roll_samples: 8`, `arm.ik_timeout_s: 0.5`;
  `sim.yaml` `arm.ik_service: /r100_0000/compute_ik`. `real.yaml` stays `''` (TODO VERIFY).

## 5. Open items

1. **Who starts `move_group`.** Real robot (ADR-008 Route B): `manipulators.moveit.enable: true` in
   `/etc/clearpath/robot.yaml` on R100-0135, the robot bringup then starts it. Sim: the flag has no
   effect (section 1), so the sim needs its own start, e.g. `centaurus.launch.py target:=sim` includes
   `clearpath_manipulators/moveit.launch.py` (the same file the robot bringup uses, so the MoveIt
   settings stay identical, VR-1). Decision open.
2. **Path collisions (FR-6).** `avoid_collisions` checks the goal state only. `arm_interface` should
   check the joint path it sends (e.g. `check_state_validity` along the line, or plan with
   `plan_kinematic_path`). Free in this test, but the plate is not in the model yet.
3. **Mounting plate and riser.** The sim arm sits on `default_mount` with a 0.28 m riser
   (CLAUDE.md §8). The plate must be in the URDF (`robot.yaml`) before the collision result means
   anything for the real robot; then repeat this gate.
4. **Real robot.** IK service and group on R100-0135 (`real.yaml`), after ADR-008 step 4.
5. **Transport posture vs collision.** SRDF `home` and the real arm's Retract are both
   collision-free in the sim model; `named_poses.yaml` is still unverified (`named_poses_verified`).
6. **Re-run tool.** The probe is a scratch script with sim names hard-coded; if the gate must be
   repeated (plate, real robot), turn it into a `centaurus_tests` script with names from the target
   YAML.
