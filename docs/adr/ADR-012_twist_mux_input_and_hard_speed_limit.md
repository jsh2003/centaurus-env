# ADR-012 — Create the own twist_mux input and add a hard speed limit in robot.yaml

- **Status:** accepted (18 Nov 2026, team decision: **option B**, per-axis limit 0.1 m/s and
  0.1 rad/s, plus the own input). Proposed by Lartey; decided by the team after the question from
  Test #4 ("Hard velocity limit in robot.yaml; own twist_mux input `centaurus/cmd_vel` (ADR-006)").
  **Applied in the sim 18 Nov 2026** (see "Sim application"); R100-0135 still open.
- **Requirements:** SR-3 (0.1 m/s, refuse above), SR-5 (stop chain), FR-8, VR-1 (same settings in the
  Digital Twin first), FR-2.
- **Builds on:** ADR-006 (own input `centaurus/cmd_vel`, priority 5, timeout 0.5 s — decided, never
  created), Test #4 (`docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md`),
  `docs/Ridgeback_R100-0135_ROS2_Interface.md` §2.1 and §3.1.

## Context

- **Input.** ADR-006 decided an own twist_mux input, but it exists neither in the sim nor on
  R100-0135. Until it does, `base_interface` publishes on a topic nobody reads (sim) or Test #4 tools
  use the shared input `external` (`cmd_vel`, priority 1, also written by Nav2's `collision_monitor`).
  `sim.yaml` and `real.yaml` already point `base.cmd_vel_topic` at `<ns>/centaurus/cmd_vel`.
- **Speed.** The wheel controller allows 1.3 m/s per linear axis and 4.0 rad/s (Test #4 on R100-0135;
  the sim has the same values). SR-3's 0.1 m/s is enforced only by our software. A bug or a wrong
  parameter in `base_interface`, and every other input (joystick, RC, interactive marker), can drive
  far faster.

## What was checked (18 Nov 2026, VM, sim only)

| Question | Evidence | Result |
|---|---|---|
| Does the Clearpath generator take an extra twist_mux input and controller limits from `robot.yaml`? | `clearpath_generator_gz generate_param` on a scratch copy of the sim configuration with `platform.extras.ros_parameters` (the mechanism the R100-0135 draft already uses for the joystick) | **Yes.** `twist_mux.yaml` gets `topics.centaurus.*` next to the default inputs; `control.yaml` gets the new limits instead of 1.3 / 4.0 |
| Which parameters limit the mecanum controller? | `mecanum_drive_controller` 4.42.1 parameters; sim `ros2 param get` | `linear.x`, `linear.y`, `angular.z` × `max_velocity` / `min_velocity` (sim: ±1.3, ±1.3, ±4.0) |
| Are they applied, or only declared? | ros2_controllers `jazzy` source: `control_toolbox::RateLimiter` per axis before the inverse kinematics, parameters reloaded at runtime | Applied |
| Measured in the sim (limit set at runtime, then restored to ±1.3) | 20 Hz `TwistStamped` on `/r100_0000/cmd_vel`, `platform/odom` | 0.3 m/s commanded with x limit 0.1 → **0.100 m/s**; diagonal (0.1, 0.1) with x and y limit 0.1 → **0.141 m/s** |

So the controller **clips per axis**. It does not refuse and does not limit the norm.

## Proposal

### 1. Create the input (ADR-006) through `robot.yaml`

```yaml
platform:
  extras:
    ros_parameters:
      twist_mux:
        topics.centaurus.topic: centaurus/cmd_vel
        topics.centaurus.timeout: 0.5
        topics.centaurus.priority: 5
```

In the sim configuration (`~/clearpath/robot.yaml`, repository copy `config/robot.yaml`) and on
R100-0135 (`/etc/clearpath/robot.yaml`, draft `config/robot_r100-0135_DRAFT.yaml`). The input
`external` (`cmd_vel`) stays for Nav2 and the lab tools of Test #4.

### 2. Add a hard per-axis limit of 0.1 m/s and 0.1 rad/s (option B, chosen)

```yaml
      platform_velocity_controller:
        linear.x.max_velocity: 0.1
        linear.x.min_velocity: -0.1
        linear.y.max_velocity: 0.1
        linear.y.min_velocity: -0.1
        angular.z.max_velocity: 0.1
        angular.z.min_velocity: -0.1
```

Both blocks are in the two repository files of this PR, so the review sees the exact YAML.

### Options for the speed limit

| | A. No hard limit (today) | **B. Per axis 0.1 m/s, 0.1 rad/s (chosen)** | C. Per axis 0.071 m/s (0.1 / √2) |
|---|---|---|---|
| Worst case if our software fails | 1.3 m/s per axis, 4.0 rad/s | **0.141 m/s** diagonal, 0.1 m/s on one axis | 0.1 m/s in every direction |
| SR-3 norm (0.1 m/s) guaranteed by the controller | no | no (41 % over, diagonal only) | yes |
| Effect on correct commands of `base_interface` (norm ≤ 0.1) | none | **none**: every axis of such a command is ≤ 0.1, nothing is clipped | commands along x or y above 0.071 m/s are **clipped silently**: slower driving, a clip we cannot see in our own logs |
| Joystick / RC / marker | 1.3 m/s possible (joystick configured to 0.1 m/s and 0.3 rad/s) | limited to 0.1 m/s and 0.1 rad/s | limited to 0.071 m/s |
| Effort | none | two `robot.yaml` blocks | same, plus our base limit and time limits re-tuned to 0.071 |

Why B: it removes the large failure modes (13× and 40× the limit) without ever touching a correct
command. Refusing above 0.1 m/s stays the job of `base_interface` (SR-3, "refuse with a reason,
never clip"); the controller only catches what got past it. C is the choice if the safety review
requires the norm to be guaranteed by hardware configuration.

**Rotation.** 0.1 rad/s matches `base.max_angular_speed_radps` today. Specification V1.4 is
binding since 18 Nov: SR-3 limits the tip of the extended arm to 0.1 m/s, i.e. ω ≤ 0.1 / (|t| + 0.90 m); `config_schema` now enforces it for `base.max_angular_speed_radps` (translation and rotation separate, 18 Nov)
(`docs/specification/README.md`, item 3): lower `angular.z.*` and our parameter together once the arm
position t on the plate is confirmed (preliminary |t| = 0.211 m → 0.09 rad/s).

## Consequences

- **Order (VR-1).** First the sim: change `~/clearpath/robot.yaml` (shared with Hof; agreed in this
  review), restart the sim (the generator runs at spawn), check `ros2 param get
  /r100_0000/twist_mux topics.centaurus.topic` and the controller limits, then a short drive through
  `/r100_0000/centaurus/cmd_vel`. Then R100-0135 together with ADR-008 step 2 (backup first, ADR-008
  step 5; same parameter checks; Hof).
- After the checks: remove the `TODO VERIFY` notes on `base.cmd_vel_topic` in `sim.yaml` / `real.yaml`
  and the "not yet created" notes in CLAUDE.md §4 / §8.
- **Joystick yaw** drops from 0.3 to 0.1 rad/s (all inputs pass the same controller). Fine for our
  sessions; tell the lab staff, because R100-0135 is shared with other users. The change is
  configuration only and reversible (`robot.yaml` + regeneration), not a permanent change to the
  robot (V1.4 §8.3), but the supervisors should know.
- The controller clips; it does not report. `base_interface` must keep refusing above 0.1 m/s itself
  (unchanged), so a clip would only ever show up as a too-slow base in the odometry.
- Accelerations stay at the controller values (1.0 m/s² linear, 2.0 rad/s² angular).

## Sim application (18 Nov 2026)

- `~/clearpath/robot.yaml` got the two blocks (identical to `config/robot.yaml`); backup
  `~/clearpath_backup_2026-11-18_before_ADR-012`. The sim was stopped (SIGINT; the three `gz sim`
  processes needed a second SIGINT) and restarted on display `:3`; controllers active after ~70 s.
- Checked: `twist_mux` has `topics.centaurus.topic = centaurus/cmd_vel`, priority 5, timeout 0.5;
  `external` unchanged (priority 1). Wheel controller ±0.1 m/s (x, y) and ±0.1 rad/s.
- Drive through `/r100_0000/centaurus/cmd_vel`: 0.3 m/s commanded → **0.100 m/s** measured.

### Finding: the base does not stop when commands stop (sim)

After the last command the sim base keeps moving (Gazebo pose, wheel velocities in
`platform_velocity_controller/controller_state`), whatever the stamp:

| `header.stamp` of the commands | Wheels after the last command | Moved in the next 3 s |
|---|---|---|
| 0 (controller uses the receive time) | never back to 0 within 3 s | 0.13 m |
| sim time (as `base_interface` will stamp with `use_sim_time`) | never back to 0 | 0.12 m |
| wall clock (other clock domain) | never back to 0 | 0.38 m |
| 0, with the old limits 1.3 / 4.0 restored for the test | never back to 0 | 0.15 m |

- Not caused by this ADR: the same with the old limits. Explicit zero commands stop the base at once.
- Source of the controller (ros2_controllers jazzy): the reference age is `now − header.stamp` in the
  controller's clock, and after a timeout all four wheels should be written to 0. The sim does not
  show that; the cause (e.g. the early return when a wheel state is not available) is not determined.
  Stamps from another clock domain are never "too old" (negative age), so the last command is held.
- **Consequence:** in the sim the twist_mux timeout (0.5 s) and `reference_timeout` (0.1 s) are **not**
  a second stale-command stop, as ADR-006 assumed. Stops rely on `base_interface` actively sending
  zero velocity (watchdog, cancel, shutdown). If `base_interface` itself dies while driving, the sim base
  keeps going. **On R100-0135 this must be tested before any CENTAURUS drive**: platform lifted, drive,
  kill `base_interface` → wheels must stop within 1 s (SR-5; ADR-008 step 9; Clearpath's MCU may have
  its own command timeout — unverified). Commands must carry the controller's clock or stamp 0.

## Open (checked on the VM only)

- R100-0135 runs Clearpath 2.9.8 with its own robot generator, not the sim generator used here:
  confirm on the robot that `platform.extras.ros_parameters` reaches `twist_mux` and
  `platform_velocity_controller`, and that the controller on the robot is the same mecanum controller
  version (`ros2 param get` after regeneration).

## Update 19 Nov 2026

The sim blocks now live in `packages/centaurus_bringup/clearpath/sim/robot.yaml` (versioned with the package and
generated into `~/.ros/centaurus/clearpath_sim/` at every start, DECISIONS 2026-11-19 D-11); the repository-root
`config/robot.yaml` and the use of `~/clearpath/` by CENTAURUS were removed (D-18). The R100-0135 part is unchanged.
