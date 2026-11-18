# centaurus_base (SD5.3 — base motion layer)

Owner role: base motion layer (Lartey per CLAUDE.md FR-4 ownership; system identification with Hof).
Requirements: FR-4, FR-7, FR-8, SR-3, SR-5, SR-6.

`base_interface` is the **only** node that publishes Ridgeback velocities (on the `twist_mux` input
`base.cmd_vel_topic`, **never** `platform/cmd_vel`). It drives the base to a `MoveBase` goal with a
saturated P-controller on the pose from the `PoseSource`, reports success only within 10 cm and 5°
and returns the **measured** stop pose. A latching watchdog stops the base within one control cycle
on cancel, stale odometry, missing heartbeat, e-stop or Wi-Fi loss. It refuses to move unless the arm
reports the transport posture (SR-6).

Frames (ADR-007): goals, results and `BaseStatus` are in the **odometry frame** (frame of the
`PoseSource` sample, sim: `odom`). `base_interface` does not know the task frame; a goal whose
`frame_id` differs from `BaseStatus.header.frame_id` is refused with a reason. It is also the only
owner of the base time limit (`core/limits.py`, `base.time_limit_factor`, `base.time_limit_margin_s`).

## Interfaces (names from the target YAML)

| Direction | Name (config key) | Type | QoS |
|---|---|---|---|
| server | `/centaurus/base/move_base` (`centaurus.move_base_action`) | `centaurus_interfaces/action/MoveBase` | action default |
| pub | `/centaurus/base/status` (`centaurus.base_status_topic`) | `centaurus_interfaces/msg/BaseStatus` | reliable, depth 10 |
| sub | `/centaurus/heartbeat` (`centaurus.heartbeat_topic`) | `centaurus_interfaces/msg/Heartbeat` | best effort, depth 1 |
| sub | `/centaurus/arm/status` (`centaurus.arm_status_topic`) | `centaurus_interfaces/msg/ArmStatus` | reliable, depth 10 |
| sub | `base.estop_topic` (real `/r100_0135/platform/emergency_stop`) | `std_msgs/msg/Bool` | **best effort**, depth 1 |
| sub | `base.wifi_topic` (optional, real `/r100_0135/platform/wifi_connected`) | `std_msgs/msg/Bool` | best effort, depth 1 |
| sub | `base.odom_topic` (`.../platform/odom/filtered`) | `nav_msgs/msg/Odometry` | reliable, depth 10 |
| pub | `base.cmd_vel_topic`: own twist_mux input `/r100_0000/centaurus/cmd_vel`, `/r100_0135/centaurus/cmd_vel` (ADR-006; shared `<ns>/cmd_vel` is refused) | `geometry_msgs/msg/TwistStamped`, frame `base_link` | reliable, depth 10 |

## Files

| File | Kind | Content |
|---|---|---|
| `centaurus_base/core/result.py` | core (implemented data type) | `Ok` / `Refused(reason)` (copy of the arm types) |
| `centaurus_base/core/geometry.py` | core stub | `Pose2D`, `wrap_angle` (−π, π], frame rotations, `pose_error`, `yaw_from_quaternion` |
| `centaurus_base/core/controller.py` | core stub | `Twist2D`, gains, limits, `saturate_linear`, `compute_command` (P-law) |
| `centaurus_base/core/goal_check.py` | core stub | `GoalTolerance`, `goal_error`, `is_goal_reached` (10 cm / 5°, inclusive) |
| `centaurus_base/core/limits.py` | core stub | `check_configured_limits`, `check_command` (refuse, never clip), `base_time_limit_s` |
| `centaurus_base/core/watchdog.py` | core stub | latching `Watchdog` (heartbeat, odometry, e-stop, link) |
| `centaurus_base/core/arm_interlock.py` | core (implemented) | `check_arm_interlock`: drive only with a fresh `ArmStatus` (≤ `base.arm_status_timeout_s`) in transport posture (SR-6; stale = Kinova link lost, SR-5, ADR-008) |
| `centaurus_base/pose_source.py` | seam 1 + stub | abstract `PoseSource`, `TimedPose`, `OdometryPoseSource` |
| `centaurus_base/motion_backend.py` | seam 2 + stub | abstract `MotionBackend`, `CmdVelBackend` (injected publisher), `Nav2Backend` (out of scope) |
| `centaurus_base/base_interface_node.py` | ROS node stub | `BaseInterfaceNode`, `BaseConfig`, `main` |
| `test/doubles.py` | L1 doubles (implemented) | `FakeClock`, `FakePoseSource`, `RecordingMotionBackend`, `RecordingPublisher` |
| `test/conftest.py` | fixtures | doubles, limits/gains/tolerance, `ros`, `base_params` |
| `test/doubles_test.py` | double self-tests (active) | Proves the L1 doubles work and are substitutable |
| `test/test_geometry.py` | L1 TDD (xfail) | wrap at ±π, body/world frames |
| `test/test_controller.py` | L1 TDD (xfail) | saturation by norm, body frame, short turn |
| `test/test_goal_check.py` | L1 TDD (xfail) | `test_reports_arrival_only_within_10cm_5deg`, boundaries, ±π |
| `test/test_arm_interlock.py` | L1 (green) | missing / stale / not-in-transport refused, boundary, base stop < 1 s after a lost Kinova link |
| `test/test_limits.py` | L1 TDD (xfail) | refuse above 0.1 m/s (norm), time-limit formula |
| `test/test_watchdog.py` | L1 TDD (xfail) | stale odometry, missing heartbeat, timeout boundary, latch |
| `test/test_motion_backend.py` | L1 TDD (xfail) | `CmdVelBackend` running/arrival/stop with `RecordingPublisher` |
| `test/test_base_interface_node.py` | L2 TDD (xfail) | `test_cancel_stops_base_within_1s`, arrival, SR-6, stale odometry, heartbeat, e-stop |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament linters |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_base` | packaging | console script `base_interface`; pytest limited to `test/` |
| `README.md` | docs | This file |

## Done when (SD5.3)

All xfail markers removed and green; `test_base_goals` passes in the Digital Twin (≥ 10 trials,
≥ 80 %); the lifted-platform test on R100-0135 shows zero velocity ≤ 1 s after cancel, e-stop and
Wi-Fi loss; the odometry decision record (sysid S1–S5) is written.
