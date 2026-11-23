# centaurus_base (SD5.3 — base motion layer)

Owner role: base motion layer (Lartey per CLAUDE.md FR-4 ownership; system identification with Hof).
Requirements: FR-4, FR-7, FR-8, SR-3, SR-5, SR-6.

`base_interface` is the **only** node that publishes Ridgeback velocities (on the `twist_mux` input
`base.cmd_vel_topic`, **never** `platform/cmd_vel`). It drives the base to a `MoveBase` goal with a
saturated P-controller on the pose from the `PoseSource`, reports success only within 10 cm and 5°
and returns the **measured** stop pose. A latching watchdog stops the base within one control cycle
on cancel, stale odometry, missing heartbeat, e-stop or Wi-Fi loss. It refuses to move unless the arm
reports the transport posture (SR-6).

Behaviour decided in the session of 19 Nov (`docs/DECISIONS_2026-11-19.md`):
- Commands are published every control cycle at `base.control_rate_hz` = **25 Hz** (≥ 20 Hz is enforced:
  the wheel controller drops commands older than its `reference_timeout` of 0.1 s) and stamped with the
  node clock (sim time in the sim).
- **Every stop sends explicit zeros**: in the same callback (cancel, e-stop) or control cycle (watchdog,
  interlock, time limit, arrival), then a 1 s burst of zeros (`STOP_HOLD_S`), and on shutdown. The sim
  base keeps its last velocity when commands simply cease (ADR-012). While idle the node is silent, so a
  joystick or other `twist_mux` input is not blocked.
- Speeds above the limits are refused (`core.limits.check_command`, final guard on every command) and the
  goal fails with the reason; the controller law itself saturates its output (translation by the norm,
  rotation separately, V1.4 SR-3).
- A new goal waits up to max(heartbeat, odometry, ArmStatus timeout) = 0.5 s for inputs that are not yet
  fresh (start-up race), then is refused with the reason; nothing moves while it waits.
- The `MoveBase` result always carries the measured stop pose and its remaining error (FR-4, FR-7); success
  only on arrival within the internal stop criterion 10 cm / 5°.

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
| `centaurus_base/core/geometry.py` | core (implemented) | `Pose2D`, `wrap_angle` (−π, π], frame rotations, `pose_error`, `yaw_from_quaternion` |
| `centaurus_base/core/controller.py` | core (implemented) | `Twist2D`, gains, limits, `saturate_linear`, `compute_command` (P-law) |
| `centaurus_base/core/goal_check.py` | core (implemented) | `GoalTolerance`, `goal_error`, `is_goal_reached` (10 cm / 5°, inclusive) |
| `centaurus_base/core/limits.py` | core (implemented) | `check_configured_limits`, `check_command` (refuse, never clip), `base_time_limit_s` |
| `centaurus_base/core/watchdog.py` | core (implemented) | latching `Watchdog` (heartbeat, odometry, e-stop, link) |
| `centaurus_base/core/arm_interlock.py` | core (implemented) | `check_arm_interlock`: drive only with a fresh `ArmStatus` (≤ `base.arm_status_timeout_s`) in transport posture (SR-6; stale = Kinova link lost, SR-5, ADR-008) |
| `centaurus_base/pose_source.py` | seam 1 (implemented) | abstract `PoseSource`, `TimedPose`, `OdometryPoseSource` |
| `centaurus_base/motion_backend.py` | seam 2 (implemented; Nav2 placeholder refuses) | abstract `MotionBackend`, `CmdVelBackend` (injected publisher), `Nav2Backend` (out of scope) |
| `centaurus_base/base_interface_node.py` | ROS node (implemented) | `BaseInterfaceNode`, `BaseConfig`, `main` |
| `test/doubles.py` | L1 doubles (implemented) | `FakeClock`, `FakePoseSource`, `RecordingMotionBackend`, `RecordingPublisher` |
| `test/conftest.py` | fixtures | doubles, limits/gains/tolerance, `ros`, `base_params` |
| `test/doubles_test.py` | double self-tests (active) | Proves the L1 doubles work and are substitutable |
| `test/test_geometry.py` | L1 (green) | wrap at ±π, body/world frames |
| `test/test_controller.py` | L1 (green) | saturation by norm, body frame, short turn |
| `test/test_goal_check.py` | L1 (green) | `test_reports_arrival_only_within_10cm_5deg`, boundaries, ±π |
| `test/test_arm_interlock.py` | L1 (green) | missing / stale / not-in-transport refused, boundary, base stop < 1 s after a lost Kinova link |
| `test/test_limits.py` | L1 (green) | refuse above 0.1 m/s (norm), time-limit formula |
| `test/test_watchdog.py` | L1 (green) | stale odometry, missing heartbeat, timeout boundary, latch |
| `test/test_motion_backend.py` | L1 (green) | `CmdVelBackend` running/arrival/stop with `RecordingPublisher` |
| `test/test_base_interface_node.py` | L2 (green) | `test_cancel_stops_base_within_1s`, arrival, SR-6, stale odometry, heartbeat, e-stop |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament linters |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_base` | packaging | console script `base_interface`; pytest limited to `test/` |
| `README.md` | docs | This file |

## Done when (SD5.3)

All xfail markers removed and green (done 19 Nov); `test_base_goals` passes in the Digital Twin (≥ 10 trials,
≥ 80 %); the lifted-platform test on R100-0135 shows zero velocity ≤ 1 s after cancel, e-stop and
Wi-Fi loss; the odometry decision record (sysid S1–S5) is written.
