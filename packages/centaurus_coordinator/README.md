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
| `test/test_task_server_node.py` | L2 (green) | node vs `MockArmServer` / `MockBaseServer` + `OperatorHeartbeatNode`: status ≥ 1 Hz, heartbeat, full task, cancel ≤ 1 s, reset, lost operator heartbeat ≤ 1 s, no task without it |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament linters |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_coordinator` | packaging | console scripts `task_server` and `operator_heartbeat`; pytest limited to `test/` |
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
