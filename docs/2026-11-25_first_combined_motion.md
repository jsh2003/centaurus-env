# First combined motion of arm and base on R100-0135 — procedure for team review

- **Status:** proposal, 25 Nov 2026 (Lartey, with Claude Code). **Nothing in this document has run yet**,
  not in the Digital Twin and not on the robot. It is written so the team can check *before* the session
  whether the motion is safe, and then run it step by step.
- **Goal:** one `ExecuteTask` with a near target: the arm stays folded close to its Retract / transport pose,
  the base drives **at most 0.40 m straight ahead**, no turn. It only shows that the three steps work together
  on the real robots (FR-7): arm → transport, base → goal, arm → goal recomputed from where the base stopped.
- **Requirements:** FR-1, FR-3, FR-4, FR-5, FR-7, FR-8, SR-3, SR-4, SR-6, VR-1.
- **Phase in the hardware test plan** (`docs/2026-11-24_hardware_test_plan.md`): stage C below (platform
  lifted) is **P3**, stage D (on the floor) is a single-target, single-trial **P4**. Their gates apply.
- **Code:** branch `d7-first-combined-motion` — overlay `config/test_short_reach.yaml` and launch argument
  `test_overlay:=short_reach` (stand-off 0.25 m instead of 0.5 m; nothing else changes),
  checked by `centaurus_bringup/test/test_short_reach_overlay.py`.

## 0. What is still blocking (read first)

The team's own safety documents do **not** allow stage D yet. This procedure does not change that.

| Item | Needed for | State on 25 Nov |
|---|---|---|
| `docs/SAFETY.md` section 0 signed (Louge, Benoussaad, Rico), mode M3 / M4 approved (SR-2) | C (M3), D (M4) | **not signed** |
| OPEN-1 zone Z3, OPEN-3 stop concept of the mounted system, OPEN-4 Kinova e-stop test | D | open |
| OPEN-5 arm speed limit in the Kortex Web App recorded | A–D | open |
| P1 arm alone (`test_arm_poses --target real`) and P2 base alone on blocks done | C, D | planned 25–26 Nov |
| S8b: base stops when `base_interface` is killed while the wheels turn (ADR-012, platform lifted) | D | not shown yet |
| Plate fitted and bolts checked (MR-4); arm on the plate, not tethered on the table | D | plate expected 26 Nov |
| Same commit with the same overlay ran in the Digital Twin (VR-1) | A–D | stage S below, not done yet |

If any line for a stage is not done, that stage is not run. Stages A–C can be done before the sign-off of
stage D; they already give most of the answer to "do both work together".

## 1. The target and what will move

Target (task frame, ADR-013: origin on the floor below `base_link` at the start pose, x forward, y left, z up):

| | Value |
|---|---|
| Flange centre (`arm_0_end_effector_link`) | x = **0.865 m**, y = **0.0 m**, z = **0.619 m** |
| Tool axis | straight **down** (0, 0, −1) → quaternion x = 1, y = 0, z = 0, w = 0 |
| Overlay | `splitter.standoff_m` = 0.25 m (`test_overlay:=short_reach`) |

Split with the R100-0135 geometry of `real.yaml` (arm axis 0.215 m forward of `base_link`, arm base
0.294 + 0.025 = 0.319 m above the floor):

| Step | What moves | Expected |
|---|---|---|
| 1 ARM_TRANSPORT | arm only, 10 s (`task.arm_transport_duration_s`) | Retract → `transport`: J4 −146° → −144°, the other joints about unchanged. Almost no visible motion. |
| 2 BASE_MOVE | base only, ≤ 0.1 m/s, arm must report the transport posture (SR-6) | Base goal **x = 0.40 m, y = 0, yaw = 0** (straight ahead, no turn). The controller stops once it is within 10 cm / 5° of the goal, so it normally stops after **about 0.30–0.35 m** (P-gain 0.5 /s: about 2 s at 0.1 m/s, then slowing down; 4–6 s in total). It does not aim beyond 0.40 m. |
| 3 ARM_REACH | arm only, 10 s (`task.arm_reach_duration_s`) | Goal recomputed from the **measured** stop pose (FR-7). Flange moves from 0.134 m in front / 0.338 m above the arm base to **0.25–0.35 m in front / 0.30 m above** it (12–22 cm forward, 4 cm down), tool axis stays down. |

Expected joint angles for step 3 (numeric IK, seed = transport, Gen3 chain; deg, J1 … J7):

| Base stopped at | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| transport (start) | 0 | −20 | 180 | −144 | 0 | −50 | 90 |
| x = 0.40 m (exactly at the goal) | −0.3 | 5.7 | 180.6 | −132.9 | −0.1 | −41.3 | 90.4 |
| x = 0.30 m (10 cm short) | −0.5 | 17.2 | 180.9 | −117.0 | −0.4 | −45.8 | 90.6 |

So: the shoulder (J2) tilts forward by 26–37°, the elbow (J4) opens by 11–27°, the wrist (J6) moves by < 10°;
J1, J3, J5 stay within about 1° when the base stops on the centre line. With a sideways stop error of up to
10 cm and 5° heading error J1 / J3 change by up to 12° / 29° and J7 (free rotation about the tool axis) up
to 37°. The unit test checks 150 possible stop poses: no joint changes by more than 45° from transport, the
IK never jumps to another arm configuration, and the flange stays above the arm base. **Any arm motion that
looks different from this table is a reason to stop** (section 5).

Where things end up, relative to the start position of `base_link` on the floor: base centre at about
0.30–0.40 m, flange at 0.865 m ahead and 0.62 m above the floor, i.e. 0.47–0.57 m ahead of the stopped base
centre, above the front part of the platform. Measure the platform length on site to see how far the
flange is beyond the front edge.

Not covered by the software in this run:

- **No collision check** (FR-6): MoveIt is off on R100-0135, `ik_backend: numeric`, so `MoveArm` reports
  `path_checked: false`. The motion is small and stays above the arm base, but the team checks it by eye
  and in the Digital Twin (stage S).
- The base controller gains are start values (sysid S1/S2 not done).

## 2. Preparation (before the session)

1. **Same commit everywhere.** Build branch `d7-first-combined-motion` (or `main` once merged) on the robot
   (`~/centaurus_ws`, five packages) and on the laptop VM (`centaurus_interfaces`, `centaurus_coordinator`,
   `centaurus_tests`), as in `docs/2026-11-24_lab_software_on_robot.md` steps 3 and 3b. Write the commit
   hash into the session record. The lab values that were changed on the robot's copy of `real.yaml` on
   24 Nov are all in `main` now; check with `diff` that the robot's `real.yaml` equals the repository file.
2. **Stage S — Digital Twin (VR-1), same commit, same overlay.** On this VM (ask the team first: Gazebo
   loads it heavily):

   ```bash
   ros2 launch centaurus_bringup centaurus_sim.launch.py nodes:=false        # terminal 1, wait for the spawn (~1 min)
   ros2 launch centaurus_bringup centaurus.launch.py target:=sim test_overlay:=short_reach   # terminal 2
   ```

   then the commands of section 4 (stage C, steps 4–7) without `operator_heartbeat` changes. In the sim the
   arm base sits on `base_link` (sim.yaml 0 / 0, D-14), so the **base drives about 0.6 m** there instead of
   0.4 m; the **arm motion relative to the arm base is the same** (0.25–0.35 m in front, 0.30 m above).
   Record: success, the joint angles of step 3, `position_error_m`. Shut the sim down and check with `ps`.
3. Roles (SAFETY.md §4): operator (types, reads every command aloud), checker (confirms before Enter),
   safety person at the **Ridgeback e-stop**, and a fourth person at the **Kinova e-stop** — remember it
   drops the arm (no brakes); folded over the plate the drop is short, but nobody's hand is under the arm.
4. Floor (stage D only): tape mark at the start position of `base_link` (task frame origin) and of the
   heading; marks at **0.40 m** (goal) and **0.45 m** (abort line) ahead of it; zone at least 1.5 m free in
   front and 1 m to the sides, people outside.

## 3. Checks at the robot, nothing moves (every stage)

Robot terminal (SSH, `source ~/centaurus_ws/install/setup.bash`), laptop terminal (`ROS_DOMAIN_ID=0`,
`rmw_fastrtps_cpp`, laptop workspace sourced):

| # | Where | Command | Expected |
|---|---|---|---|
| 1 | robot | `ping -c 100 -i 0.2 -q 192.168.131.40` | **0 % loss** (24 Nov finding 1), else stop |
| 2 | robot | `ros2 control list_controllers -c /r100_0135/manipulators/controller_manager` | `arm_0_joint_trajectory_controller` and `joint_state_broadcaster` `active` |
| 3 | Web App | joint positions | arm in Retract, J4 ≈ −146°, no warnings, speed limit set (OPEN-5) |
| 4 | robot | `ros2 topic echo /r100_0135/platform/emergency_stop --qos-reliability best_effort` | `true` while pressed, `false` after release + reset |
| 5 | robot | `ros2 topic info -v /r100_0135/centaurus/cmd_vel` | no publisher except, later, `base_interface` |
| 6 | robot | `ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached rviz:=false test_overlay:=short_reach` | three nodes start, no refusal |
| 7 | robot | `ros2 param get /task_server splitter.standoff_m` | **0.25** (overlay active) — if 0.5: stop, wrong launch |
| 8 | laptop | `ros2 run centaurus_coordinator operator_heartbeat --ros-args --params-file <repo>/packages/centaurus_bringup/config/common.yaml` | keeps running for the whole session |
| 9 | laptop | `ros2 topic echo /centaurus/task_status` (own terminal, keep open) | `state: IDLE`, `reset_required: false` |
| 10 | laptop | `ros2 topic echo /centaurus/base/status --once` | `moving: false`; note `header.frame_id`, `x`, `y`, `yaw` (start pose, for the way back) |
| 11 | laptop | `ros2 topic hz /r100_0135/centaurus/cmd_vel` | **no messages** while idle |

## 4. Procedure

Every command is read aloud, confirmed by the checker, then Enter (SAFETY.md §6.2). The `ExecuteTask` terminal
is the **software stop**: **Ctrl+C there cancels the task** (`ros2 action send_goal` cancels its goal on SIGINT;
task_server → STOP, both robots stop within 1 s, FR-8). The e-stops stay the first stop at any doubt.

### Stage A — arm to transport alone (Ridgeback e-stop pressed)

1. Ridgeback e-stop **pressed** (base cannot move).
2. Laptop:

   ```bash
   ros2 action send_goal --feedback /centaurus/arm/move_arm centaurus_interfaces/action/MoveArm \
     "{named_pose: transport, duration_s: 10.0}"
   ```

   Expected: 10 s, J4 −146° → −144°, `success: true`. Then `ros2 topic echo /centaurus/arm/status --once`:
   `in_transport_posture: true`.

### Stage B — dry run of the arm goal (IK only, nothing moves)

3. Ask `arm_interface` which joints it *would* command for the two ends of the expected range (arm base
   frame; read-only service, seeded with the current joints = transport):

   ```bash
   ros2 service call /centaurus/arm/compute_arm_goal centaurus_interfaces/srv/ComputeArmGoal \
     "{target: {header: {frame_id: arm_0_base_link}, pose: {position: {x: 0.25, y: 0.0, z: 0.30}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"
   ros2 service call /centaurus/arm/compute_arm_goal centaurus_interfaces/srv/ComputeArmGoal \
     "{target: {header: {frame_id: arm_0_base_link}, pose: {position: {x: 0.35, y: 0.0, z: 0.30}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"
   ```

   Compare `joint_positions` [rad] with the table in section 1 (0.40 m row ↔ x = 0.25, 0.30 m row ↔ x = 0.35;
   in degrees within about 2°). **A different configuration (e.g. J3 far from 180°, J2 beyond 30°) → stop**;
   the real robot description differs from the chain used here and the target must be reviewed.

### Stage C — complete task, platform lifted (P3, wheels free)

Ridgeback on blocks, wheels free, e-stop released and reset. Odometry counts the free-turning wheels, so the
base "arrives" while standing still; the arm then reaches from that pose. This shows the whole sequence
(FR-7), the SR-6 interlock and the cancel with nothing able to drive away.

4. Laptop, the task (one line for the target):

   ```bash
   ros2 action send_goal --feedback /centaurus/execute_task centaurus_interfaces/action/ExecuteTask \
     "{target: {header: {frame_id: centaurus_task}, pose: {position: {x: 0.865, y: 0.0, z: 0.619}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"
   ```

   Watch: `VALIDATE → ARM_TRANSPORT` (10 s, almost no motion) `→ BASE_MOVE` (wheels turn forward, all four the
   same way, `remaining_distance_m` falls from 0.40 to ≤ 0.10) `→ ARM_REACH` (10 s, motion as in section 1)
   `→ DONE`. Result: `success: true`, `position_error_m` (own estimate, not the acceptance value).
5. Cancel test (FR-8, SR-4): send the task of step 4 again (its ARM_TRANSPORT step folds the arm back first;
   the new task frame starts where odometry is now) and press **Ctrl+C during BASE_MOVE**. Expected: wheels stop within 1 s, `state: STOP`,
   `reset_required: true`, a new goal is rejected. Then:

   ```bash
   ros2 service call /centaurus/reset std_srvs/srv/Trigger
   ```

6. Repeat step 5 once with Ctrl+C during ARM_REACH: the arm stops, `STOP`, reset.
7. Back to the start posture: arm first, base second (SR-6: the base only moves in transport):

   ```bash
   ros2 action send_goal --feedback /centaurus/arm/move_arm centaurus_interfaces/action/MoveArm \
     "{named_pose: transport, duration_s: 10.0}"
   ```

   On blocks the base does not need to go back. On the floor (stage D) drive back with `MoveBase` to the start
   pose noted in section 3 #10 (`frame_id` = that `header.frame_id`, same `x`, `y`, `yaw`):

   ```bash
   ros2 action send_goal --feedback /centaurus/base/move_base centaurus_interfaces/action/MoveBase \
     "{frame_id: <frame from #10>, x: <x0>, y: <y0>, yaw: <yaw0>}"
   ```

### Stage D — same task on the floor (single trial, only after section 0 is cleared)

8. Arm on the plate, plate bolts checked, robot on its start mark, Ridgeback e-stop released + reset, section 3
   repeated (#10: new start pose). Send the goal of step 4 once. Safety person watches the **0.45 m line**.
9. After DONE, measure with tape (never from odometry, CLAUDE.md §6): base travel along the floor, sideways
   offset, flange centre position relative to the origin mark (x, y, height). Write the result and the
   `position_error_m` of the action result into the record. One trial is a demonstration, not the VR-2
   acceptance (10 trials).
10. Step 7 (arm to transport, then `MoveBase` back), then e-stop pressed.

## 5. Stop at once (e-stop, then Ctrl+C) if

- the base turns, drives sideways or backwards, drives faster than walking slowly, or passes the **0.45 m line**;
- the base moves while the arm moves, or the arm moves while the base drives (FR-7, SR-6);
- an arm joint moves in another way than in section 1 (J1 / J5 turning, the arm unfolding upwards, the flange
  going below the arm base or towards the plate);
- `task_status` stops updating (> 1 s) or shows a state not listed in step 4;
- any doubt of anyone in the room.

After a stop: SAFETY.md §5.3 (cause into the record, `/centaurus/reset` only when understood).

## 6. After the session

- Ctrl+C on the robot launch and on `operator_heartbeat`; on the robot `ps aux | grep -E
  "arm_interface|base_interface|task_server" | grep -v grep` empty; `ros2 topic info -v
  /r100_0135/centaurus/cmd_vel` shows no publisher.
- Arm to Retract in the Web App, supported before power off; e-stops checked again (SAFETY.md §6.3).
- Record into `docs/tests/` (or a results PR): commit, roles, stages run, each result, measured values,
  deviations. **Remove `test_overlay:=short_reach` again** for all other tests (the overlay is only for this
  target).

## 7. How the numbers were obtained

`centaurus_coordinator.core.target_splitter` with the `real.yaml` geometry gives the base goal (0.40, 0, 0);
`target_in_arm_base_frame` for every stop pose within the controller's stop criterion (x 0.28–0.45 m,
y ±0.10 m, heading ±5°) gives the arm target; `centaurus_arm.core.ik_backend.NumericIkBackend` with the Gen3
chain (`gen3_chain('arm_0_')`, kortex_description joint origins), seed = `transport`, the software joint limits
of `common.yaml` and the half-turn margin gives the joints. The same computation is the unit test
`test_short_reach_overlay.py`. On the robot `arm_interface` uses the chain of the robot description it receives
(`/r100_0135/manipulators/robot_description`), which is why stage B compares both before anything moves.
A stand-off of 0.20 m or a target 5 cm lower was rejected: there the IK jumps to another arm configuration
for some stop poses (J3 by 140°).
