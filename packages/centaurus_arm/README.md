# centaurus_arm (SD5.2 — arm motion layer)

Owner role: arm motion layer (Lartey). Requirements: FR-3, FR-5, FR-6, SR-3, SR-6.

`arm_interface` is the **only** node that sends trajectories to the Kinova Gen3. It accepts
`MoveArm` goals (named pose or 7 joint angles), refuses them **with a reason** when they break a limit
(duration < 8 s, joint limits, unverified poses), and reports success only after the arm controller
confirms. It answers `ComputeArmGoal` through a swappable `IkBackend` (MoveIt or numeric fallback) and
publishes `ArmStatus.in_transport_posture` for the SR-6 interlock.

## Interfaces (names from the target YAML)

| Direction | Name (config key) | Type | QoS |
|---|---|---|---|
| server | `/centaurus/arm/move_arm` (`centaurus.move_arm_action`) | `centaurus_interfaces/action/MoveArm` | action default |
| server | `/centaurus/arm/compute_arm_goal` (`centaurus.compute_arm_goal_service`) | `centaurus_interfaces/srv/ComputeArmGoal` | service default |
| pub | `/centaurus/arm/status` (`centaurus.arm_status_topic`) | `centaurus_interfaces/msg/ArmStatus` | reliable, depth 10 |
| sub | `arm.joint_states_topic` (TODO VERIFY) | `sensor_msgs/msg/JointState` | reliable, depth 10 |
| client | `arm.trajectory_action` (sim verified, real TODO VERIFY) | `control_msgs/action/FollowJointTrajectory` | action default |
| client | `arm.ik_service` (TODO VERIFY, only with `arm.ik_backend: moveit`) | `moveit_msgs/srv/GetPositionIK` | service default |
| client | `arm.fk_service` (optional) | `moveit_msgs/srv/GetPositionFK` | service default |
| client | `arm.state_validity_service` (optional, '' = path not checked) | `moveit_msgs/srv/GetStateValidity` | service default |
| sub | `arm.robot_description_topic` | `std_msgs/msg/String` | reliable, transient local, depth 1 |

Behaviour (19 Nov, `docs/DECISIONS_2026-11-19.md`): every move is checked in this order and refused with the
reason, nothing sent: duration ≥ 8 s → named pose verified for this target (VR-1) / 7 values → robot
description received and its limits contain the software limits → fresh complete arm joint state (SR-5; waits
≤ 2 s at start-up) → target inside the software limits, start inside the description → no near half turn of a
continuous joint (ADR-011) → path samples (one per 0.05 rad) collision-free with MoveIt (FR-6; without the
service the move runs and `path_checked` = false). One trajectory point; success only on the controller result
(FR-5); the result carries the FK pose of the first joint state after the controller confirmed. `ArmStatus`
reports `in_transport_posture` only from verified poses.

## Files

| File | Kind | Content |
|---|---|---|
| `centaurus_arm/core/result.py` | core (implemented data type) | `Ok` / `Refused(reason)` result types |
| `centaurus_arm/core/named_poses.py` | core (implemented) | `NamedPose`, `load_named_poses`, `select_pose` (VR-1 gate) |
| `centaurus_arm/core/limits.py` | core (implemented) | `check_move_duration` (≥ 8 s, SR-3), `check_joint_count`, `check_joint_limits`, `soft_limits_from_deg` (`arm.soft_joint_*_deg`, 19 Nov), `check_soft_inside_description`, `check_move_limits` (target inside the software limits, start may move back inside; 18 Nov) |
| `centaurus_arm/core/urdf_limits.py` | core (implemented) | `joint_limits_from_urdf`: limits of the robot description the arm runs with (top-level joints only) |
| `centaurus_arm/core/transport_check.py` | core (implemented) | `joint_deviation` (wrapped), `is_in_transport_posture` (SR-6) |
| `centaurus_arm/core/joint_path.py` | core (implemented) | continuous joints 1, 3, 5, 7: `effective_goal` / `interpolate` (short way across ±π, as the trajectory controller drives), `half_turn_problem` (ADR-011) |
| `centaurus_arm/core/link_check.py` | core (implemented) | `joint_state_problem`: last complete joint state older than `arm.joint_state_timeout_s` = Kinova link lost; `ArmStatus` goes silent (SR-5, ADR-008) |
| `centaurus_arm/core/ik_backend.py` | core seam (implemented) | abstract `IkBackend`, `IkRequest`, `NumericIkBackend` (damped least squares on the chain of the robot description, restarts, continuous joints near the seed, software limits) |
| `centaurus_arm/moveit_ik_backend.py` | ROS (implemented) | `MoveItIkBackend` via GetPositionIK, collision-aware (FR-6) |
| `centaurus_arm/core/kinematics.py` | core (implemented, 19 Nov) | `KinematicChain` (FK, geometric Jacobian), `chain_from_urdf` (arm base -> tip of the description in use), `gen3_chain` (kortex_description values), `quaternion_from_matrix` |
| `centaurus_arm/arm_interface_node.py` | ROS node (implemented) | `ArmInterfaceNode`, `ArmConfig`, `main`; FR-6 path check with `check_state_validity` |
| `test/doubles.py` | L1 double (implemented) | `FakeIkBackend` (scripted Ok/Refused, records requests), test poses |
| `test/conftest.py` | fixtures | `fake_ik`, `raw_poses`, `ros` (RosHarness), `arm_params` |
| `test/doubles_test.py` | double self-tests (active) | Proves `FakeIkBackend` works and is substitutable |
| `test/test_limits.py` | L1 (green) | 8 s boundary, joint count, limits; software limits of 19 Nov inside the URDF, Retract J4 −146° refused, real-arm start of 13 Nov, start outside the description |
| `test/test_urdf_limits.py` | L1 (green) | Clearpath-shaped URDF incl. the limit-less ros2_control duplicates, Route A value, bad descriptions |
| `test/test_named_poses.py` | L1 (green) | loading, unknown pose, unverified poses |
| `test/test_transport_check.py` | L1 (green) | tolerance boundary, angle wrap ±pi |
| `test/test_ik_backend.py` | L1 (green) | unreachable target refused with reason, FK round trip |
| `test/test_joint_path.py` | L1 (green) | short way as measured in the sim, real-arm Retract start, half-turn refusal, limited joints unwrapped |
| `test/test_link_check.py` | L1 (green) | fresh / boundary / stale joint state, NaN, invalid timeout |
| `test/test_kinematics.py` | L1 (green) | URDF chain = kortex chain, zero pose 1.187 m, Jacobian vs finite differences, quaternion, numeric IK with software limits and seed |
| `test/test_arm_interface_node.py` | L2 (green) | node vs `FakeTrajectoryServer` + `FakeRobotDescription`: 5 s refused, success only after controller, cancel, IK, status, software limits, half turn, limits outside the description, path collision refused / checked / not checked, FK pose |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament linters |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_arm` | packaging | console script `arm_interface`; pytest limited to `test/` |
| `README.md` | docs | This file |

## Done when (SD5.2)

All xfail markers in `test/` removed and green (done 19 Nov); `test_arm_poses` scenario passes in the Digital Twin
(≥ 10 trials, ≥ 80 %, VR-2); a 5 s request is refused on the real arm with the same reason.

## TDD workflow

Pick a test file, implement the stub until the test XPASSes (CI then fails because of `strict=True`),
remove the `tdd_red` marker from the now-passing tests, refactor, open a PR named e.g.
`SD5.2: refuse arm moves shorter than 8 s (SR-3)`.
