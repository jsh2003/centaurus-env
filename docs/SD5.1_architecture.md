# SD5.1 — Architecture and interface specification of the CENTAURUS coordination software

Status: skeleton, 10 Nov 2026 (branch `sd5.1-skeleton`). Interfaces in this document are **frozen
once the team has confirmed them**; changes only via PR reviewed by all module owners.
Scope and requirements: Specification V1.3 (signed 23 Sep 2026) and CLAUDE.md. Code, comments and
docs in English (DR-2).

Contents: 1 Overview · 2 Nodes and communication · 3 Interfaces field by field · 4 State machine ·
5 Modules (owner / requirements / done when) · 6 Swappable seams · 7 Parameters · 8 Deviations from
CLAUDE.md §5 · 9 Testing strategy · 10 Open items (TODO VERIFY) · 11 File tree

## 1. Overview

A target pose for the end effector is given once (`ExecuteTask`). The coordinator moves the Kinova
Gen3 to a transport posture, drives the Ridgeback to a base goal, recomputes the arm goal from where
the base **actually** stopped and moves the arm to the target. The same code runs on the Digital Twin
(`target:=sim`) and on the real robots (`target:=real`) — only the parameter file differs (FR-2).

Design rules (CLAUDE.md §5):

- Core logic in plain Python modules **without ROS imports** (`*/core/`); ROS nodes are thin wrappers.
- No topic/action/frame names in code — everything comes from the target YAML.
- Only `arm_interface` sends arm trajectories; only `base_interface` sends base velocities; arm and
  base never talk to each other directly.
- Requests above a limit are **refused with a reason**, never silently clipped (SR-3).
- No dependency on Nav2/AMCL (out of scope, §6.3).

## 2. Nodes and communication

```
 Operator / test script
   │ ExecuteTask (action)          ▲ TaskStatus 2 Hz            │ reset (std_srvs/Trigger)
   ▼                               │                            ▼
┌────────────────────── task_server  (centaurus_coordinator) ──────────────────────┐
│ core: state_machine · task_runner · target_splitter · task_frame ·               │
│       safety_supervisor · config_schema          seams: ArmClient / BaseClient    │
└───────┬────────────────────┬───────────────────────────┬──────────────┬──────────┘
        │ MoveArm (action)   │ ComputeArmGoal (srv)      │ Heartbeat    │ MoveBase (action)
        │ ▲ ArmStatus        │                           │ 10 Hz        │ ▲ BaseStatus
        ▼ │                  ▼                           ▼              ▼ │
┌──── arm_interface (centaurus_arm) ────┐      ┌──── base_interface (centaurus_base) ─────┐
│ limits ≥ 8 s · named poses · transport│      │ P-controller ≤ 0.1 m/s · goal check      │
│ check · IkBackend (MoveIt | numeric)  │      │ 10 cm / 5° · latching watchdog           │
│                                       │◀─────│ subscribes ArmStatus (SR-6 interlock)    │
└──────────────┬────────────────────────┘      │ seams: PoseSource · MotionBackend        │
               │ FollowJointTrajectory         └───────┬──────────────────────▲───────────┘
               ▼                                       │ cmd_vel (TwistStamped)│ odom/filtered
   sim: /r100_0000/arm_0_joint_trajectory_controller   ▼ twist_mux INPUT       │ e-stop, Wi-Fi
   real: Kortex driver (TODO VERIFY)              sim /r100_0000 · real /r100_0135
```

`base_interface` subscribes to `ArmStatus` only to refuse motion (defence in depth); it never
commands the arm. `base_interface` may run on the Ridgeback PC so that the watchdog still stops the
base when the Wi-Fi to the coordinator fails (compute location is undecided, CLAUDE.md §4 — nodes make
no localhost or shared-file assumptions).

### Communication table

| From → To | Name | Kind | Type | QoS |
|---|---|---|---|---|
| operator → task_server | `/centaurus/execute_task` | action | `centaurus_interfaces/action/ExecuteTask` | action default |
| task_server → all | `/centaurus/task_status` (2 Hz) | topic | `centaurus_interfaces/msg/TaskStatus` | reliable, depth 10 |
| operator → task_server | `/centaurus/reset` (SR-4 manual reset; also clears a latched base watchdog, in IDLE too) | service | `std_srvs/srv/Trigger` | service default |
| task_server → base_interface | `/centaurus/base/reset` (clear the latched watchdog if every input is fresh and safe and no goal runs; added 25 Nov 2026) | service | `std_srvs/srv/Trigger` | service default |
| task_server → arm_interface | `/centaurus/arm/move_arm` | action | `centaurus_interfaces/action/MoveArm` | action default |
| task_server → arm_interface | `/centaurus/arm/compute_arm_goal` | service | `centaurus_interfaces/srv/ComputeArmGoal` | service default |
| arm_interface → all | `/centaurus/arm/status` | topic | `centaurus_interfaces/msg/ArmStatus` | reliable, depth 10 |
| task_server → base_interface | `/centaurus/base/move_base` | action | `centaurus_interfaces/action/MoveBase` | action default |
| base_interface → all | `/centaurus/base/status` | topic | `centaurus_interfaces/msg/BaseStatus` | reliable, depth 10 |
| task_server → base_interface | `/centaurus/heartbeat` (10 Hz) | topic | `centaurus_interfaces/msg/Heartbeat` | best effort, depth 1 |
| operator laptop (`operator_heartbeat`) → task_server | `/centaurus/operator_heartbeat` (10 Hz) | topic | `centaurus_interfaces/msg/Heartbeat` | best effort, depth 1; older than `task.operator_heartbeat_timeout_s` → STOP (SR-5, ADR-008) |
| arm_interface → robot | `<arm.trajectory_action>` | action | `control_msgs/action/FollowJointTrajectory` | action default |
| robot → arm_interface | `<arm.joint_states_topic>` (sim: `/r100_0000/platform/joint_states`, shared with the 4 wheel joints) | topic | `sensor_msgs/msg/JointState` | reliable, depth 10 |
| arm_interface → MoveIt | `<arm.ik_service>` (sim: `/r100_0000/compute_ik`, verified 17 Nov; group `arm_0`) | service | `moveit_msgs/srv/GetPositionIK` | service default |
| base_interface → robot | `<base.cmd_vel_topic>` = own twist_mux input `<ns>/centaurus/cmd_vel` (ADR-006, prio 5) | topic | `geometry_msgs/msg/TwistStamped`, frame `base_link` | reliable, depth 10 |
| robot → base_interface | `<base.odom_topic>` | topic | `nav_msgs/msg/Odometry` | reliable, depth 10 |
| robot → base_interface | `<base.estop_topic>` (`<ns>/platform/emergency_stop`; no publisher in sim, silence is not a stop) | topic | `std_msgs/msg/Bool` | **best effort**, depth 1 |
| robot → base_interface | `<base.wifi_topic>` (optional) | topic | `std_msgs/msg/Bool` | best effort, depth 1 |

All names are parameters (`centaurus.*`, `arm.*`, `base.*` in `centaurus_bringup/config`). Never
publish on `platform/cmd_vel` (that is the `twist_mux` output; `config_schema` refuses it).

## 3. Interfaces field by field (`centaurus_interfaces`)

Frames: **task frame** = origin on the floor below the Ridgeback rotation centre (`base_link`) at the
start pose, x forward, y left, z up, fixed at task start (ADR-013, 18 Nov; was the front tip). **Arm base frame** = frame
`arm.base_frame` (sim: `arm_0_base_link`, on `default_mount`). **Odometry frame** = frame of
`base.odom_topic` (sim: `odom`), reported in `BaseStatus.header.frame_id`. Tool axis = local +z
of a target quaternion; the rotation about it (joint 7) is free and not evaluated.

Who uses which frame (ADR-007): `ExecuteTask` targets are in the task frame. Only `task_server`
knows the task frame; it fixes it at task start from the base pose and converts in both directions
(`task_frame.task_to_odom` for the base goal, `odom_to_task` for the measured stop pose).
`MoveBase` goals, results and `BaseStatus` poses are in the odometry frame; `base_interface`
never converts.

### ExecuteTask.action (operator → task_server)

| Part | Field | Type | Unit / frame | Meaning |
|---|---|---|---|---|
| goal | `target` | `geometry_msgs/PoseStamped` | m, task frame | End-effector target; orientation gives the tool axis. Mode `base_only`: base_link goal on the floor (z = 0), orientation = heading about z (ADR-015) |
| goal | `mode` | string | – | `''` = full task (FR-7, default); `base_only` = transport, base, DONE, arm stays in transport (ADR-015, 2 Dec); other values refused with a reason |
| result | `success` | bool | – | True only if all steps completed: full task = three steps and the arm controller confirmed (FR-5, FR-7); `base_only` = transport confirmed and base arrived |
| result | `reason` | string | – | Refusal / failure reason (FR-3), empty on success |
| result | `position_error_m` | float64 | m | Self-estimate (odometry + FK), logged; not the acceptance measurement; NaN = no estimate. `base_only`: measured stop pose vs base goal (odometry) |
| result | `orientation_error_deg` | float64 | deg | Self-estimate of the tool-axis angle error; NaN = no estimate. `base_only`: heading error of the stop pose (odometry) |
| feedback | `state` | string | – | One of the 8 states (section 4) |
| feedback | `step` | string | – | Human-readable step text |
| feedback | `remaining_distance_m` | float64 | m | Remaining base distance during BASE_MOVE |

### MoveArm.action (task_server → arm_interface)

| Part | Field | Type | Unit | Meaning |
|---|---|---|---|---|
| goal | `named_pose` | string | – | Pose from `named_poses.yaml` (`transport`, `home`); empty = use joints |
| goal | `joint_positions` | float64[] | rad | 7 joint angles, joint_1 .. joint_7 |
| goal | `duration_s` | float64 | s | ≥ 8 s or refused with reason (SR-3) |
| result | `success` | bool | – | Only after the controller reported success (FR-5) |
| result | `reason` | string | – | Refusal / controller error |
| result | `end_effector_pose` | `geometry_msgs/PoseStamped` | m, `arm.base_frame` | Achieved tip pose from FK of the measured joints after success (tool axis = local +z); empty `frame_id` = not available, success unaffected. Feeds the `ExecuteTask` error estimate (added 18 Nov, all owners) |
| result | `path_checked` | bool | – | The joint path the controller drives (one sample per 0.05 rad) was checked collision-free with MoveIt `check_state_validity` before the move (FR-6); false = not checked (no service). Added 19 Nov (DECISIONS D-06, all owners) |
| feedback | `progress` | float64 | 0..1 | Elapsed / duration |

### MoveBase.action (task_server → base_interface)

| Part | Field | Type | Unit / frame | Meaning |
|---|---|---|---|---|
| goal | `frame_id` | string | – | Must equal `BaseStatus.header.frame_id` (odometry frame); any other frame is refused with a reason naming both frames (ADR-007) |
| goal | `x`, `y` | float64 | m, frame_id | Base reference point goal |
| goal | `yaw` | float64 | rad, frame_id | Base heading goal (wrapped internally) |
| result | `success` | bool | – | Only within 10 cm and 5° (FR-4) |
| result | `reason` | string | – | e.g. `time limit 42.0 s exceeded`, watchdog, wrong frame, SR-6 refusal; `task_server` passes it on unchanged |
| result | `final_x`, `final_y`, `final_yaw` | float64 | m, rad, frame_id | **Measured** stop pose from PoseSource (FR-7) |
| result | `error_m`, `error_deg` | float64 | m, deg | Remaining error at the stop |
| feedback | `remaining_distance_m`, `remaining_angle_deg` | float64 | m, deg | Current error |

### ComputeArmGoal.srv (task_server → arm_interface)

| Part | Field | Type | Unit / frame | Meaning |
|---|---|---|---|---|
| request | `target` | `geometry_msgs/PoseStamped` | m, arm base frame | Target already transformed with the measured base pose |
| response | `success` | bool | – | Solution within joint limits and collision-free (MoveIt backend, FR-6) |
| response | `reason` | string | – | e.g. out of reach |
| response | `joint_positions` | float64[] | rad | 7 joint angles; empty on failure |

### Messages

| Message | Fields (type, unit) | Publisher, rate |
|---|---|---|
| `TaskStatus` | `header` (std_msgs/Header), `state` (IDLE/VALIDATE/ARM_TRANSPORT/BASE_MOVE/ARM_REACH/DONE/FAILED/STOP), `step`, `task_id` (goal UUID hex), `message`, `reset_required` (bool, SR-4) | task_server, 2 Hz in every state (FR-8) |
| `ArmStatus` | `header`, `in_transport_posture` (bool, SR-6), `moving` (bool), `last_error` (string) | arm_interface, 5 Hz |
| `BaseStatus` | `header` (frame = odometry frame), `moving`, `estop`, `watchdog_tripped` (bool), `x`, `y` (m), `yaw` (rad) | base_interface, 5 Hz |
| `Heartbeat` | `header` (send time, only arrival time is evaluated), `seq` (uint32, wraps) | task_server, 10 Hz, best effort |

## 4. State machine (Intermediate Review slide 25)

`IDLE → VALIDATE → ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE → IDLE`, plus `FAILED` and `STOP`.
The table is implemented as data in `centaurus_coordinator/core/state_machine.py` (`TRANSITIONS`);
every pair not listed is refused with a reason and the state stays unchanged.

| From | Event | To | Triggered by |
|---|---|---|---|
| IDLE | TASK_ACCEPTED | VALIDATE | operator sends ExecuteTask; refused while reset is required or status is stale |
| VALIDATE | VALIDATION_PASSED | ARM_TRANSPORT | task_runner: target reachable, base goal computed (FR-3) |
| VALIDATE | VALIDATION_FAILED | FAILED | task_runner: target refused with reason (FR-3) |
| VALIDATE | CANCEL | FAILED | operator cancel before anything moved |
| ARM_TRANSPORT | STEP_SUCCEEDED | BASE_MOVE | MoveArm('transport') succeeded **and** SR-6 interlock OK |
| BASE_MOVE | STEP_SUCCEEDED | ARM_REACH | MoveBase succeeded (10 cm / 5°); arm goal recomputed from the measured stop pose (FR-7) |
| ARM_REACH | STEP_SUCCEEDED | DONE | ComputeArmGoal + MoveArm(joints) succeeded (FR-5) |
| BASE_MOVE | BASE_ONLY_SUCCEEDED | DONE | base-only task (ExecuteTask `mode: base_only`, ADR-015): MoveBase succeeded; no ARM_REACH, the arm stays in transport |
| ARM_TRANSPORT / BASE_MOVE / ARM_REACH | STEP_FAILED | FAILED | step failed, IK refused, base time limit reported by `base_interface`, arm or base fallback step timeout while that robot stands still |
| ARM_TRANSPORT / BASE_MOVE / ARM_REACH | CANCEL | STOP | operator cancel (FR-8: both robots stop within 1 s) |
| ARM_TRANSPORT / BASE_MOVE / ARM_REACH | SAFETY_STOP | STOP | safety_supervisor: e-stop, watchdog, status lost (SR-5), arm left transport during BASE_MOVE (SR-6); task_runner: base step fallback timeout while `BaseStatus.moving` (ADR-007), arm step timeout (`task.arm_step_timeout_s`) while `ArmStatus.moving` (same rule, Hof 18 Nov) |
| DONE | ACKNOWLEDGED | IDLE | task_runner right after the result was sent |
| FAILED | ACKNOWLEDGED | IDLE | task_runner right after the result — **by itself, no retry** |
| STOP | RESET | IDLE | operator `/centaurus/reset` (SR-4), only while both robots stand still; a latched base watchdog is cleared in the same call |

`STOP` is reached only from the three moving states; it discards pending goals and sets
`reset_required` until the reset.

Base watchdog latch (lab 25 Nov 2026): `base_interface` latches its watchdog at start-up (no input yet)
and after every e-stop or lost input (SR-4), and `task_server` refuses every task while
`BaseStatus.watchdog_tripped` is true (SR-5). Only a new MoveBase goal cleared the latch, which
`task_server` never sends while refusing — every task stayed refused. `/centaurus/reset` therefore
also calls `/centaurus/base/reset`, in STOP and in IDLE: the base clears the latch only when every
input is fresh and safe (no e-stop, heartbeat and odometry fresh, Wi-Fi up) and no goal runs, and
otherwise returns the reason, which the operator reset passes on. Never in a moving state.

## 5. Modules

| Package / module | WBS | Owner role | Requirements | Done when |
|---|---|---|---|---|
| `centaurus_interfaces` | SD5.1 | architecture (Lartey) | DR-2 | builds; team confirmed and froze the fields |
| `centaurus_arm` — `arm_interface` | SD5.2 | arm motion layer (Lartey) | FR-3, FR-5, FR-6, SR-3, SR-6 | (done 19 Nov) all xfail removed and green; `test_arm_poses` ≥ 10 trials ≥ 80 % in sim; 5 s request refused on the real arm |
| `centaurus_base` — `base_interface` | SD5.3 | base motion layer (Lartey; sysid with Hof) | FR-4, FR-7, FR-8, SR-3, SR-5, SR-6 | (done 19 Nov) all xfail removed and green; `test_base_goals` passes in sim; lifted-platform stop ≤ 1 s on R100-0135; odometry decision record |
| `centaurus_coordinator` — `target_splitter`, `task_frame` | SD5.4 | target decomposition (Lartey / Hof) | FR-3, FR-7 | splitter tests green; arm goal from measured pose verified in sim |
| `centaurus_coordinator` — `task_server`, `task_runner`, `state_machine`, `safety_supervisor`, `config_schema` | SD5.5 | coordinator / sequencer (Hof) | FR-1, FR-2, FR-7, FR-8, SR-4, SR-5, NFR-2 | `test_task` 8/10 within tolerance in sim; `test_cancel` ≤ 1 s; `test_soak` 30 min |
| `centaurus_bringup` | D4 / SD5.6 | bringup (Hof, Lartey for sim) | FR-1, FR-2, VR-1 | `target:=sim` and `target:=real` start the same nodes; all TODO VERIFY names filled |
| `centaurus_tests` | SD5.6, D6, SD5.3 | verification (Rico) | VR-1, VR-2, DR-1, NFR-2 | doubles green; scenarios write CSV + Markdown; sysid gap report |
| CI (`.github/workflows/ci.yml`) | SD5.6 | Hof / Rico | DR-2 | every push: build + linters + tests green; never deploys |

## 6. The two swappable seams (plus the IK and client seams)

1. **`PoseSource`** (`centaurus_base/pose_source.py`) — where is the base? First implementation
   `OdometryPoseSource` on `platform/odom/filtered` (EKF wheel odometry + IMU, decided). If the
   sim-to-real gap measurement shows too much drift, a corrected or external source replaces it
   behind the same interface; nothing else changes.
2. **`MotionBackend`** (`centaurus_base/motion_backend.py`) — how is the base moved? First
   implementation `CmdVelBackend` (own P-controller on the `twist_mux` input, publish function
   injected). `Nav2Backend` is a refusing placeholder: Nav2 is out of scope (§6.3) and is the
   recommendation for the next team.

Further seams, all abstract base classes with constructor injection (no monkeypatching):
`IkBackend` (`centaurus_arm/core/ik_backend.py`: MoveIt or numeric fallback) and
`ArmClient` / `BaseClient` (`centaurus_coordinator/core/clients.py`: ROS clients or test stubs).

## 7. Parameters (`centaurus_bringup/config`)

Load order: `common.yaml` → `sim.yaml` | `real.yaml` → `named_poses.yaml`; plus `target`, `mount`
from the launch arguments. Status: given / proposal / to confirm / TODO VERIFY.

| Key | Value | Unit | Status |
|---|---|---|---|
| `base.max_linear_speed_mps` | 0.1 | m/s (vector norm) | given (SR-3) |
| `base.max_angular_speed_radps` | 0.1 | rad/s | proposal (SR-2 extension) |
| `arm.min_move_duration_s` | 8.0 | s | given (SR-3) |
| `base.position_tolerance_m` / `base.yaw_tolerance_deg` | 0.10 / 5.0 | m / deg | given (FR-4) |
| `task.position_tolerance_m` / `task.tool_axis_tolerance_deg` | 0.10 (radius) / 5.0 | m / deg | given 10 Nov |
| `task.status_rate_hz` / `task.heartbeat_rate_hz` | 2.0 / 10.0 | Hz | given / proposal |
| `task.operator_heartbeat_timeout_s` | 0.5 | s | proposal (SR-5, ADR-008); must be in (0, 1); fix after the Wi-Fi measurement |
| `task.status_timeout_s` | 1.0 | s | proposal (SR-5) |
| `base.heartbeat_timeout_s` / `base.odom_timeout_s` | 0.5 / 0.5 | s | proposal (SR-5) |
| `base.arm_status_timeout_s` | 0.5 | s | proposal (SR-6 interlock; Kinova link loss, SR-5, ADR-008) |
| `base.k_p_linear` / `base.k_theta` | 0.5 / 0.5 | 1/s | proposal (from sysid) |
| `base.control_rate_hz` | 25.0 | Hz | decided 19 Nov (D-02): ≥ 20 enforced by `base_interface` and `config_schema` (wheel controller `reference_timeout` 0.1 s) |
| `base.time_limit_factor` / `base.time_limit_margin_s` | 2.0 / 10.0 | – / s | proposal; the base time limit, computed only in `base_interface` |
| `task.arm_step_timeout_s` / `task.base_step_timeout_s` | 60.0 / 300.0 | s | proposal; constant fallbacks of `task_server` if a layer never answers |
| `splitter.standoff_m` (d) | 0.5 | m | proposal (tune in sim) |
| `splitter.t_mount_m` | 0.025 | m | given (plate thickness, 10 Nov) |
| `splitter.arm_base_x_m` / `arm_base_y_m` (t) | 0.0 / 0.0 | m | to confirm (Jean's assembly Assem39) |
| `splitter.ridgeback_top_height_m` | 0.0 placeholder | m | TODO VERIFY (URDF) — refused while 0 |
| `splitter.reach_m` / `arm.reach_m` | 0.902 | m | given (Gen3) |
| `splitter.z_min_m` / `splitter.z_max_m` | 0.20 / 1.10 | m | proposal |
| `arm.transport_tolerance_rad` | 0.05 | rad | proposal |
| `arm.ik_backend` | moveit | – | proposal; MoveIt gate passed in the sim 17 Nov |
| `arm.ik_roll_samples` | 8 | – | proposal (gate 17 Nov: 120 of 120 targets) |
| `arm.ik_timeout_s` | 0.5 | s | proposal |
| `arm.half_turn_margin_rad` | 0.1 | rad | proposal (ADR-011: refuse a near half turn of a continuous joint) |
| `arm.soft_joint_lower_deg` / `arm.soft_joint_upper_deg` | J2 ±120, J4 ±145, J6 ±120, others ±inf | deg | decided 19 Nov (Kortex Web App, J4 145 instead of 148): targets inside; must lie inside the robot-description limits (start refused otherwise); start between software and description limit may move back inside |
| `arm.robot_description_topic` | sim `/r100_0000/robot_description` | – | verified 18 Nov; source of the joint limits (real: TODO VERIFY) |
| `arm.joint_state_timeout_s` | 0.3 | s | proposal (Kinova link loss: `ArmStatus` silent, SR-5, ADR-008); `config_schema` requires joint-state timeout + `base.arm_status_timeout_s` + 1 / `base.control_rate_hz` < 1 s |
| `arm.named_poses_verified` | false | – | TODO (VR-1) |

Robot names: see `sim.yaml` (verified 5 Nov) and `real.yaml` (Ridgeback verified 9 Nov; Kinova TODO
VERIFY). Base time limit = factor · (distance / v_max + |angle| / ω_max) + margin. It has one
owner: `base_interface` computes it per goal (`core.limits.base_time_limit_s`), aborts the drive
and reports the reason. `task_server` does not recompute it; `task.base_step_timeout_s` only
covers a `base_interface` that never answers and must be larger than the limit of the longest
lab drive (5 m + 180° → 2 · (50 s + 31.4 s) + 10 s = 172.8 s).

## 8. Deviations from CLAUDE.md §5

The skeleton refines CLAUDE.md §5; the team must confirm these points (CLAUDE.md §5 is updated in the
same PR):

1. **Own actions between the coordinator and the motion layers.** `task_server` talks to
   `arm_interface` via `MoveArm` and to `base_interface` via `MoveBase` (CLAUDE.md listed only
   `ExecuteTask` and `TaskStatus`). This gives every step a cancel path, so FR-8 is a chain of action
   cancels, and every step reports success only after the layer below confirmed it.
2. **IK lives in `centaurus_arm`** (`ComputeArmGoal` service, `IkBackend` seam). CLAUDE.md's diagram
   had the coordinator call `move_group` directly; now only one package depends on MoveIt and the
   numeric fallback is swapped inside `centaurus_arm`. MoveIt gate passed in the sim on 17 Nov
   (`docs/2026-11-17_moveit_gate.md`), so the default is `moveit`.
3. **Heartbeat** `task_server → base_interface` at 10 Hz plus a latching watchdog in
   `base_interface` (stale odometry, missing heartbeat, e-stop, Wi-Fi loss) for SR-5 — works even when
   the coordinator runs on another computer.
4. **Status messages** `ArmStatus` / `BaseStatus` and the `reset` service (`std_srvs/Trigger`).
5. **Task-runner split.** The coordinator's sequence logic is a non-blocking pure-Python
   `TaskRunner` behind `ArmClient` / `BaseClient`; `task_server` only adapts ROS.
6. **Geometry parameters** follow the 10 Nov decision: `t_mount_m` = plate thickness (height only),
   horizontal arm-base position `arm_base_x_m` / `arm_base_y_m` separate and still open.
7. **Own twist_mux input** (12 Nov, `docs/adr/ADR-006_twist_mux_input.md`): `base_interface`
   publishes on `<ns>/centaurus/cmd_vel` (priority 5, timeout 0.5 s) instead of the input
   `<ns>/cmd_vel`, which Nav2's `collision_monitor` and `docking_server` share. `config_schema`
   refuses the shared input. The twist_mux entry still has to be created (VM and R100-0135).
8. **Time base** (12 Nov): `use_sim_time` is true only for `target:=sim`; the watchdog and the time
   limits use the monotonic wall clock in both targets (safety holds in real time).
9. **MoveBase in the odometry frame** (12 Nov, `docs/adr/ADR-007_move_base_frame.md`): CLAUDE.md
   listed `MoveBase` goals in the task frame. `base_interface` only has odometry poses and no
   transform to the task frame, so the goal could never be reached as specified. Now `task_server`
   converts; `MoveBase.frame_id` must equal `BaseStatus.header.frame_id`. **Interface semantics
   change — needs the review of all interface owners.**
10. **One owner for the base time limit** (12 Nov): the skeleton computed the limit in
    `base_interface` and again in `task_server` (two copies of one formula, a race between two
    timers). Now only `base_interface` computes it; `task_server` keeps the constant fallback
    `task.base_step_timeout_s`.
11. **Implementation decisions of 19 Nov** (`docs/DECISIONS_2026-11-19.md`): software joint limits from the
    Kortex Web App (D-01); base commands at 25 Hz with explicit zero bursts on every stop and silence while
    idle (D-02, D-03); a new goal waits ≤ 0.5 s (base) / ≤ 2 s (arm) for inputs that are not fresh yet
    (D-04, D-10); FR-6 path check with `check_state_validity` and `MoveArm.Result.path_checked` (D-06, D-07);
    numeric IK on the kinematic chain of the robot description (`centaurus_arm/core/kinematics.py`, D-08);
    `in_transport_posture` only from verified poses (D-09); the Digital Twin is started by
    `centaurus_bringup/launch/centaurus_sim.launch.py` from a Clearpath setup versioned in the package
    (D-11, D-15, D-16).

## 9. Testing strategy

Test-driven development: the tests for every "done when" criterion are written **now**, before the
implementation, and run on every push.

| Level | Covers | Tools | Runs on | When |
|---|---|---|---|---|
| L1 Unit | pure-Python logic in `*/core/`, `TaskRunner`, `CmdVelBackend` | `pytest`, no ROS, L1 doubles | GitHub Actions, ROS 2 Jazzy container | every push |
| L2 Node | one node vs fake action servers / fake odometry (e.g. refuse a 5 s arm move, watchdog zero within 1 s) | `pytest` + in-process `RosHarness` (launch_testing-style, unique names) | GitHub Actions | every push / PR |
| L3 Scenario | headless Digital Twin: `test_task`, `test_cancel`, `test_soak` | `centaurus_tests/scenarios` | self-hosted runner on the VM (not yet verified) | nightly, before release tags |
| L4 Hardware | same scenario scripts with `target:=real` | manual, safety guidelines | lab | per session, **never from CI** |

### TDD markers

Every logic test is marked
`@pytest.mark.xfail(raises=NotImplementedError, strict=True, reason='TDD red - SDx.y: ...')`:

- today the stub raises `NotImplementedError` → *xfailed*, CI stays green;
- a wrong implementation fails with `AssertionError` → CI red;
- a correct implementation *XPASSes*, which `strict=True` turns into a failure → the owner removes the
  marker, sees green, refactors (red → green → refactor).

Linter tests (`test_flake8.py`, `test_pep257.py`, `test_copyright.py`) are active in every Python
package and must pass. Self-tests of the L1 doubles live in `test/doubles_test.py` (not `test_*.py`)
so they are clearly separate from the TDD logic tests; they must always pass.

### Test doubles and who uses them

| Double | Level | File | Replaces | Can simulate | Used by |
|---|---|---|---|---|---|
| `FakeIkBackend` | L1 | `centaurus_arm/test/doubles.py` | `IkBackend` (MoveIt / numeric) | scripted joints or refusal, queue, records requests | `doubles_test.py`, `test_arm_interface_node.py` |
| `FakeClock` | L1 | `centaurus_base/test/doubles.py`, `centaurus_coordinator/test/doubles.py` | `time.monotonic` | explicit time steps | `test_watchdog.py`, `test_task_runner.py`, conftests |
| `FakePoseSource` | L1 | `centaurus_base/test/doubles.py` | `OdometryPoseSource` (PoseSource) | scripted poses, stale stamps, no data | `test_motion_backend.py`, `doubles_test.py` |
| `RecordingMotionBackend` | L1 | `centaurus_base/test/doubles.py` | `CmdVelBackend` (MotionBackend) | scripted RUNNING/ARRIVED/FAILED, records commands, `assert_zero_velocity_sent()` | `doubles_test.py`, node tests with injected backend |
| `RecordingPublisher` | L1 | `centaurus_base/test/doubles.py` | TwistStamped publisher in `CmdVelBackend` | records every command | `test_motion_backend.py` |
| `StubStepHandle`, `StubArmClient`, `StubBaseClient` | L1 | `centaurus_coordinator/test/doubles.py` | `RosArmClient` / `RosBaseClient` | success / failure / hang, IK refusal, stop offset (FR-7), e-stop, stale status, records calls and cancels | `test_task_runner.py`, `doubles_test.py` |
| `RosHarness` | L2 infra | `centaurus_tests/doubles/harness.py` | launch files | isolated rclpy context + background executor, waits, unique names | all L2 node tests |
| `FakeTrajectoryServer` | L2 | `centaurus_tests/doubles/fake_trajectory_server.py` | arm trajectory controller | delay, success/failure, cancel, JointState | `test_arm_interface_node.py` |
| `FakeOdometry` | L2 | `centaurus_tests/doubles/fake_odometry.py` | Ridgeback driver + EKF | ideal motion from cmd_vel, stale odometry, teleport, command log | `test_base_interface_node.py` |
| `FakeEstop` | L2 | `centaurus_tests/doubles/fake_estop.py` | `platform/emergency_stop` | press / release, best-effort QoS | `test_base_interface_node.py` |
| `MockArmServer` | L2 | `centaurus_tests/doubles/mock_arm_server.py` | `arm_interface` | scripted moves and IK, transport flag, records cancels | `test_task_server_node.py`, `test_base_interface_node.py` (ArmStatus) |
| `MockBaseServer` | L2 | `centaurus_tests/doubles/mock_base_server.py` | `base_interface` | scripted drives in its odometry frame (`frame_id`, refuses other frames), stop offset, hang, records cancels and heartbeats | `test_task_server_node.py` |

`centaurus_tests/mocks/*.py` are aliases that re-export the `doubles/` modules (the spec lists both
folders; there is exactly one implementation). All L2 doubles are tested in
`centaurus_tests/test/test_doubles.py`.

Test conftests set the multiprocessing start method to `spawn`: the flake8 linter must not fork a
process that still runs DDS threads from the node tests (that deadlocked once on the VM).

### TDD workflow for module owners

1. Pick a test file of your module (e.g. `centaurus_base/test/test_watchdog.py`); read the stub's
   docstring and its numbered `TODO(SDx.y)` recipe.
2. Implement until the tests XPASS — CI now fails because of `strict=True`.
3. Remove the `tdd_red` marker from the now-passing tests, run
   `colcon test --packages-select <pkg>` and `colcon test-result --verbose`, refactor.
4. Small PR per work package, named after SD and requirement, e.g.
   `SD5.3: latching watchdog (SR-5)`; merge only with green CI.

## 10. Open items (TODO VERIFY)

Names are never invented (CLAUDE.md §2). Empty values block the start until verified.
Exception: `arm.joint_prefix` may legitimately be `''` (standalone real arm: `joint_1` … `joint_7`,
13 Nov), so its verification is the separate flag `arm.joint_prefix_verified`; the start is refused
while the flag is not `true`, whatever the prefix (`config_schema.VERIFIED_BY_FLAG`).

- Sim (verified 12 Nov, see `docs/2026-11-12_sim_checks.md`; `arm.ik_service` verified 17 Nov,
  `docs/2026-11-17_moveit_gate.md`; `arm.state_validity_service` and the ground truth 19 Nov): all names set.
  `centaurus_sim.launch.py` starts `move_group`; the own twist_mux input exists in the sim (ADR-012).
  `base.cmd_frame_id = base_link` is derived from the odometry, not checked in the twist_mux code.
- Real: all Kinova names (`arm.*`, check with `ros2 action list` / `ros2 topic list` on the lab
  machine), `base.cmd_frame_id`, the twist_mux input on R100-0135; e-stop behaviour and `twist_mux`
  timeouts on R100-0135.
- Geometry: per target since 19 Nov. Sim (`sim.yaml`): arm base at (0, 0) and 0.321 m above the floor
  (TF + Gazebo). Real (`real.yaml`): `splitter.arm_base_x_m` / `arm_base_y_m` / `ridgeback_top_height_m`
  from Jean's assembly (Assem39) — placeholders, start refused.
- Named poses `transport` / `home`: chosen and checked in the sim 19 Nov (D-12); `named_poses_verified`
  per target (sim true, real false until the lab check).
- RViz: robot model and TF displays (19 Nov).
- Headless Gazebo on the VM works (19 Nov, default of `centaurus_sim.launch.py`).
- **`ExecuteTask` error estimate** (decided 18 Nov, interface change for review by all owners):
  the `MoveArm` result carries `end_effector_pose` (FK of the measured joints, arm base frame);
  `task_runner` moves it into the task frame with the measured stop pose
  (`target_splitter.arm_base_to_task`) and logs position and tool-axis error; NaN without a pose.
  Not in `ArmStatus`: that message is the SR-6 / SR-5 safety signal of the base and must not depend
  on a MoveIt FK call at 5 Hz; a live pose for RViz comes from TF. FK in `arm_interface` implemented
  19 Nov (MoveIt via `arm.fk_service`, numeric on the URDF chain); VR-2 tool-axis procedure per CLAUDE.md §6.

## 11. File tree

```
packages/
  centaurus_interfaces/   action/ (ExecuteTask, MoveArm, MoveBase) · srv/ComputeArmGoal · msg/ (TaskStatus,
                          ArmStatus, BaseStatus, Heartbeat) · CMakeLists.txt · package.xml · README.md
  centaurus_arm/          centaurus_arm/core/{result,named_poses,limits,transport_check,ik_backend}.py ·
                          moveit_ik_backend.py · arm_interface_node.py · test/ · setup.py · README.md
  centaurus_base/         centaurus_base/core/{result,geometry,controller,goal_check,limits,watchdog}.py ·
                          pose_source.py · motion_backend.py · base_interface_node.py · test/ · README.md
  centaurus_coordinator/  centaurus_coordinator/core/{result,state_machine,task_frame,target_splitter,
                          safety_supervisor,config_schema,clients,task_runner}.py · task_server_node.py ·
                          test/ · README.md
  centaurus_bringup/      launch/centaurus.launch.py · config/{common,sim,real,named_poses}.yaml ·
                          rviz/centaurus.rviz · README.md
  centaurus_tests/        centaurus_tests/{doubles,mocks,scenarios,sysid}/ · report.py · test/ · README.md
docs/SD5.1_architecture.md
.github/workflows/ci.yml
```

Every file of a package is listed with its purpose in that package's `README.md`.
