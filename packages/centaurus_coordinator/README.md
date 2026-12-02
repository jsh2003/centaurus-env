# centaurus_coordinator (SD5.4 target decomposition, SD5.5 sequencer and status)

Owner role: coordinator / sequencer (Hof) with target decomposition (SD5.4).
Requirements: FR-1, FR-3, FR-7, FR-8, SR-4, SR-5, SR-6 (interlock), FR-2 (config validation).

`task_server` accepts one end-effector target (`ExecuteTask`), splits it into a base goal and an arm
target, and runs the agreed state machine
`IDLE → VALIDATE → ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE → IDLE` (FAILED → IDLE by itself,
STOP only from the moving states and only left by a manual reset). It publishes `TaskStatus` at 2 Hz in
every state and a 10 Hz heartbeat for the base watchdog. It **never** talks to the robots directly:
only to `arm_interface` and `base_interface`.

The sequence logic lives in pure Python (`core/task_runner.py`) behind the `ArmClient` / `BaseClient`
seams, so it is unit-tested with stubs; the node only adapts ROS.

## Interfaces (names from the target YAML)

| Direction | Name (config key) | Type | QoS |
|---|---|---|---|
| server | `/centaurus/execute_task` (`centaurus.execute_task_action`) | `centaurus_interfaces/action/ExecuteTask` | action default |
| pub | `/centaurus/task_status` (`centaurus.task_status_topic`) | `centaurus_interfaces/msg/TaskStatus` | reliable, depth 10, 2 Hz |
| service | `/centaurus/reset` (`centaurus.reset_service`) | `std_srvs/srv/Trigger` | service default |
| pub | `/centaurus/heartbeat` (`centaurus.heartbeat_topic`) | `centaurus_interfaces/msg/Heartbeat` | best effort, depth 1, 10 Hz |
| client | `/centaurus/arm/move_arm` | `centaurus_interfaces/action/MoveArm` | action default |
| client | `/centaurus/arm/compute_arm_goal` | `centaurus_interfaces/srv/ComputeArmGoal` | service default |
| sub | `/centaurus/arm/status` | `centaurus_interfaces/msg/ArmStatus` | reliable, depth 10 |
| client | `/centaurus/base/move_base` | `centaurus_interfaces/action/MoveBase` | action default |
| sub | `/centaurus/base/status` | `centaurus_interfaces/msg/BaseStatus` | reliable, depth 10 |

`std_srvs` comes from the apt underlay (`ros-jazzy-std-srvs`, `/opt/ros/jazzy`) — `<depend>std_srvs</depend>`.

## Files

| File | Kind | Content |
|---|---|---|
| `centaurus_coordinator/core/result.py` | core (implemented data type) | `Ok` / `Refused(reason)` |
| `centaurus_coordinator/core/state_machine.py` | core: table implemented, logic stub | `State`, `Event`, `TRANSITIONS` (agreed table), `TaskStateMachine.handle` |
| `centaurus_coordinator/core/task_frame.py` | core stub | `Pose2D`, `TaskFrame`, `fix_task_frame`, `odom_to_task`, `task_to_odom` |
| `centaurus_coordinator/core/target_splitter.py` | core stub | `TaskTarget`, `SplitterConfig`, reachability (FR-3), base goal, arm target from the measured pose (FR-7), error estimate |
| `centaurus_coordinator/core/safety_supervisor.py` | core | `SafetyInputs`, `SafetySupervisor` (SR-4, SR-5 incl. operator heartbeat, SR-6) |
| `centaurus_coordinator/core/config_schema.py` | core | `validate_config` (empty = TODO VERIFY names refused on real, hard limits, no `platform/cmd_vel`) |
| `centaurus_coordinator/core/clients.py` | seams (interfaces) | abstract `ArmClient`, `BaseClient`, `StepHandle`; `StepResult`, snapshots |
| `centaurus_coordinator/core/task_runner.py` | core | `TaskRunner` (non-blocking sequence), `RunnerConfig`, `TaskSnapshot` |
| `centaurus_coordinator/task_server_node.py` | ROS node | `TaskServerNode`, `RosArmClient`, `RosBaseClient`, `main` |
| `centaurus_coordinator/core/stations.py` | core (ADR-015) | stations file parsing, home frame, station → ExecuteTask goal in the task frame of the moment, base-area and "robot moved" checks, task readiness (never resets), route runner |
| `centaurus_coordinator/stations_tool.py` | operator tool (laptop) | `stations`: `home-set`, `where`, `list`, `go NAME`, `route A,B,home`; one ExecuteTask per station (base_only or full task) |
| `centaurus_coordinator/operator_heartbeat_node.py` | ROS node (operator laptop) | `OperatorHeartbeatNode`: Heartbeat on `centaurus.operator_heartbeat_topic` at `task.heartbeat_rate_hz`; without it `task_server` stops and accepts no task (SR-5, ADR-008) |
| `test/doubles.py` | L1 doubles (implemented) | `FakeClock`, `StubStepHandle`, `StubArmClient`, `StubBaseClient` |
| `test/conftest.py` | fixtures | doubles, splitter/runner config, `valid_params`, `ros`, `coordinator_params` |
| `test/doubles_test.py` | double self-tests (active) | Proves the stubs work; checks the agreed transition table |
| `test/test_state_machine.py` | L1 (green) | `test_failed_returns_to_idle_without_retry`, `test_stop_requires_manual_reset`, all transitions |
| `test/test_task_frame.py` | L1 (green) | origin at the start rotation centre (ADR-013), round trip, yaw wrap |
| `test/test_target_splitter.py` | L1 (green) | `test_unreachable_target_refused_with_reason`, boundaries, FR-7 measured pose |
| `test/test_safety_supervisor.py` | L1 (green) | e-stop, watchdog, lost status, lost operator heartbeat, SR-6 interlock, reset gate |
| `test/test_config_schema.py` | L1 (green) | TODO VERIFY names refused on real, limits, forbidden topic |
| `test/test_task_runner.py` | L1 (green) | step order, task ↔ odometry frame conversion (ADR-007), measured stop pose, cancel → STOP, base time limit passed on from `base_interface`, fallback step timeout, IK refusal, lost status |
| `test/test_stations.py` | L1 | stations parsing, conversions home → task frame, base-area and moved-robot refusals, routes stop at the first failure, no reset |
| `test/test_stations_tool.py` | L2 | `stations` tool → `task_server` → mocks: route table_a, side, home; VR-1 gate; typed yes; no home |
| `test/test_task_server_node.py` | L2 (green) | node vs `MockArmServer` / `MockBaseServer` + `OperatorHeartbeatNode`: status ≥ 1 Hz, heartbeat, full task, cancel ≤ 1 s, reset, lost operator heartbeat ≤ 1 s, no task without it |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament linters |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_coordinator` | packaging | console scripts `task_server`, `operator_heartbeat` and `stations`; pytest limited to `test/` |
| `README.md` | docs | This file |

## Done when (SD5.4 / SD5.5)

All xfail markers removed and green; `test_task` passes in the Digital Twin with ≥ 8 of 10 trials
within tolerance (VR-2); `test_cancel` shows both robots stopped ≤ 1 s and reset required;
`test_soak` runs 30 min (NFR-2); the lifted-platform connection-loss test passes on R100-0135.

## Operator heartbeat (SR-5, ADR-008)

`task_server` stops both robots (STOP, manual reset) when no operator heartbeat arrived for
`task.operator_heartbeat_timeout_s` (0.5 s), and it accepts no task while it is missing. Start it
on the operator machine, with the same parameter file and `ROS_DOMAIN_ID` as the robot session:

```bash
ros2 run centaurus_coordinator operator_heartbeat --ros-args \
  --params-file $(ros2 pkg prefix centaurus_bringup)/share/centaurus_bringup/config/common.yaml
```

Run it in the Digital Twin as well (same code, FR-2). Without it every task is refused with
"operator heartbeat lost".

## Home, stations and routes (ADR-015, proposed 2 Dec 2026)

The `stations` tool sends every motion as **one `ExecuteTask` goal** to `task_server`:

| Station kind | Goal | What moves |
|---|---|---|
| `home` (reserved) and `kind: base` | `mode: base_only` | arm to transport, base to the pose; the arm stays folded |
| `kind: reach` | full task | arm to transport, base (splitter), arm to the end-effector target |

The tool never sends `MoveArm` / `MoveBase`, never calls the reset service and never publishes the
operator heartbeat. Every leg is therefore covered by `task_server`'s stop chain: SR-6 interlock,
cancel ≤ 1 s, operator heartbeat and watchdogs, manual reset.

Stations are defined in `centaurus_bringup/config/stations.yaml` relative to **home**, the base pose stored by
`home-set` while the robot stands on the home floor marks.
- One file for the Digital Twin and the robot (VR-1).
- `stations.verified: false` refuses the real robot.
- `stations.base_area` must be the taped zone minus the arm margin of the extended guidelines v1.0.

Digital Twin (session script running, operator heartbeat in its tmux window):

```bash
ros2 run centaurus_coordinator stations --target sim home-set
```
```bash
ros2 run centaurus_coordinator stations --target sim list
```
```bash
ros2 run centaurus_coordinator stations --target sim route table_a,home,side,table_b,home
```

Safety rules built into the tool:

- **Ctrl-C** during a goal cancels it. `task_server` goes to STOP and needs a manual reset.
- **Stops are final:**
  - A route stops at the first FAILED or STOP and prints the restart command.
  - After a STOP every command is refused until the operator has checked the robot and called `/centaurus/reset` (SR-4).
- **Home is lost when the base moves** more than 5 cm / 3° between two commands, or when the odometry restarts:
  - every goal is refused;
  - stand the robot on the home marks and run `home-set` again.
- **Odometry only:** there is no localisation, so drift adds up over a route. Check home against the floor marks after every route.
- **On R100-0135:**
  - every goal needs a typed `yes` after the plan is shown;
  - run the tool on the operator laptop;
  - the usual session rules apply: zone marked and empty, one person only at the Ridgeback e-stop, two people present, all stops checked before and after.
