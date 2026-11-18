# ADR-010 — LiDAR proximity stop for the base (stop only, no avoidance)

- **Status:** proposed (18 Nov 2026, Rico). Disabled by default (`base.proximity.enabled: false`).
  Needs, before it is switched on: written confirmation by the technical supervisors (Louge,
  Benoussaad) that a LiDAR *stop* is acceptable under the scope exclusion below, the extended
  safety guidelines (SR-2), and the review of the base owner (Lartey, SD5.3) and of the stop chain
  (Hof, SR-5).
- **Scope:** Specification V1.3 §6.3 (signed 23 Sep) excludes "Navigation with Nav2 or LiDAR, and
  obstacle avoidance"; the V1.4 draft keeps that exclusion. This ADR adds no navigation and no
  avoidance: the LiDAR can only make the base **stop**. Whether that still counts as "LiDAR use"
  under §6.3 is the supervisors' decision, which is why the feature stays off until they decide.
- **Requirements:** SR-2 (extended guidelines), SR-4 (after a stop nothing moves until an operator
  restarts), SR-5 (stop within 1 s, missing input = stop), SR-3 (refuse, never clip), VR-1.
- **Evidence:** `docs/Ridgeback_R100-0135_ROS2_Interface.md` (scan topic
  `sensors/lidar2d_0/scan` ~40 Hz, Hokuyo UST-10LX, mount `[0.393, 0.0, 0.233]` rpy 0 on
  `base_link` in the deployed robot.yaml); Test #4 summary (LiDAR OK, distance vs tape still open);
  `config/robot.yaml` (lidar2d commented out in the sim).

## Context

The team wants the Ridgeback to stop when something or someone is in its way while it drives to a
station (ADR-009) or to a task base goal. The platform already has the hardware e-stop chain and
the e-stop person (`docs/SAFETY.md`). The LiDAR can add an earlier software stop, but:

- the Hokuyo UST-10LX is a measuring sensor, **not a safety-rated scanner**, and the stop runs in
  a ROS node that can fail. It is an additional measure, never a replacement for the e-stop chain,
  the e-stop person, the marked zone or the 0.1 m/s limit;
- it scans **one plane**, 0.233 m above `base_link`, from the **front** of the robot: it sees
  nothing above or below that plane (table tops, overhanging parts, the arm's working volume) and
  nothing behind the robot.

## Decision

A pure-Python guard `centaurus_base.core.proximity.ProximityGuard` (no ROS imports, CLAUDE.md §5)
checks the velocity that `base_interface` is about to publish against the latest scan:

| Motion | Check | Verdict |
|---|---|---|
| none (inside both deadbands) | none | Ok: people may walk around a robot that stands still |
| translation | corridor from the leading edge of the footprint to `stop_distance_m` beyond it, widened by `lateral_margin_m` | refused if the corridor is not completely inside the usable field of view and range (**blind sector**), or holds ≥ `min_hits` points |
| rotation | circle swept by the footprint corners + margin, points outside the footprint | refused if ≥ `min_hits` points; the rear part is never visible, so rotation is allowed only with `allow_unmonitored_rotation: true` |
| any motion | last scan ≤ `scan_timeout_s` old and valid | refused otherwise (fail-safe when the driver stops) |

- **Blind directions are refused, never allowed** (team decision 18 Nov). With the LiDAR at the
  front this refuses backward and pure sideways motion; the station tool (ADR-009) therefore turns
  to face the station before it drives.
- **Rotation is the one exception** (`allow_unmonitored_rotation: true`, proposal for SR-2):
  refusing every rotation would make the robot unable to turn at all while the guard is on. The
  visible part of the sweep is checked; the e-stop person watches the rear during rotations. With
  `false`, every rotation and every heading correction above the deadband is refused.
- **Latched stop, operator restart** (team decision 18 Nov, SR-4). The guard itself holds no
  latch. `base_interface` puts a refusal into its watchdog latch, stops in the same control cycle
  and fails the goal with the reason. A new goal (sent only after the operator restarted) is
  accepted only if the guard is Ok for its first command. Continuing the route after the restart
  is the job of the caller (ADR-009: the station tool replans from the measured pose).
- Readings follow REP 117: NaN and +inf are ignored; −inf and finite values below `range_min`
  count as hits when they point into the monitored area (conservative); only rays inside the
  usable field of view are used, so rays blocked by the robot itself can be excluded.

Parameters (all in the YAML, none in code):

| Key | File | Value | Status |
|---|---|---|---|
| `base.proximity.enabled` | common | false | off until supervisor confirmation and SR-2 |
| `base.proximity.footprint_{x,y}_{min,max}_m` | common | 0.0 | TODO VERIFY from the URDF collision model (placeholder refused) |
| `base.proximity.stop_distance_m` | common | 0.5 m | proposal for SR-2 |
| `base.proximity.lateral_margin_m` | common | 0.10 m | proposal |
| `base.proximity.min_hits` | common | 3 | proposal, check the false-stop rate |
| `base.proximity.scan_timeout_s` | common | 0.25 s | proposal |
| `base.proximity.{linear,angular}_deadband_*` | common | 0.01 m/s, 0.01 rad/s | proposal |
| `base.proximity.allow_unmonitored_rotation` | common | true | proposal for SR-2 |
| `base.scan_topic` | sim / real | `''` / `/r100_0135/sensors/lidar2d_0/scan` | real verified 9 Nov; sim has no LiDAR |
| `base.proximity.lidar_{x,y}_m`, `lidar_yaw_deg` | sim / real | real 0.393, 0.0, 0.0 from the deployed robot.yaml | TODO VERIFY with `tf2_echo` |
| `base.proximity.lidar_pose_verified` | sim / real | false | TODO VERIFY |
| `base.proximity.usable_angle_{min,max}_deg` | sim / real | 0.0 | TODO VERIFY in the lab (placeholder refused) |

## Integration (open, for the SD5.3 owner after M6)

This PR adds only the core module, its tests and the parameters. `base_interface_node.py` and
`core/watchdog.py` are stubs that the SD5.3 owner is implementing for M6, so they are not touched.
Proposed steps:

1. When `base.proximity.enabled` is true, refuse to start (ValueError naming the key) if
   `check_config` refuses, `base.scan_topic` is empty or `lidar_pose_verified` is not true.
2. Subscribe to `base.scan_topic` (`sensor_msgs/msg/LaserScan`; QoS of the Hokuyo driver to read
   with `ros2 topic info -v`), convert to `ScanSample`, `feed_scan(sample, monotonic now)`. Add
   `sensor_msgs` to `centaurus_base/package.xml`.
3. In `_control_step`, after the watchdog: `guard.check(command, now)` on the command about to be
   published; on refusal stop in the same cycle, set the watchdog latch, fail the goal with the
   reason (`MoveBase.result.reason`, `BaseStatus.watchdog_tripped = true`). The watchdog needs one
   more input for this (e.g. `set_proximity(reason)`); its form is the SD5.3 owner's choice.
4. At goal start, after `watchdog.reset`: refuse the goal if the guard refuses the first command.
5. Controller: command **no translation while the position error is inside the FR-4 tolerance**.
   Otherwise small backward corrections near a goal or during a turn on the spot point into the
   blind sector and trip the stop. To confirm in the Digital Twin.

## Verification plan

1. **L1** (done in this PR): `centaurus_base/test/test_proximity.py`, 29 active tests.
2. **L2**: node test with a fake LaserScan double in `centaurus_tests` (stop within one control
   cycle, goal refused while blocked, new goal accepted once clear).
3. **L3 / VR-1**: needs `lidar2d` enabled in the sim `robot.yaml` with the real mount pose. Nav2,
   AMCL and `collision_monitor` then receive data too; `collision_monitor` writes to `<ns>/cmd_vel`
   (input `external`, priority 1), below our own input (priority 5, ADR-006). Decision of the
   Digital Twin owner (Lartey), also because of the VM load.
4. **L4, in this order, under the safety guidelines**: (a) `tf2_echo base_link <scan frame>` and
   LiDAR distance vs tape (Test #4, item 4.4); (b) usable field of view with the robot standing
   still (rays that hit the robot itself); (c) footprint measured; (d) platform lifted, a box in
   front, forward command: zero velocity within one control cycle and the reason in the result;
   (e) on the floor at ≤ 0.1 m/s with a cardboard box, never a person first: stop distance and
   false stops over ≥ 10 runs; (f) rotation with an obstacle beside the robot.

## Alternatives considered

1. **Nav2 `collision_monitor`.** Needs the Nav2 stack (out of scope). Its output goes to
   `<ns>/cmd_vel` (priority 1), below our input (priority 5): it would not even stop CENTAURUS.
2. **Publish on `platform/safety_stop`** (twist_mux lock, priority 254). Its source and meaning are
   not verified (Test #4 open item); we do not write to a robot lock we do not understand.
3. **Pause and resume by itself when the path is clear.** Rejected: it is obstacle handling
   (excluded) and contradicts SR-4. The route continues only after an operator restart.
4. **Slow down near obstacles.** Speed scaling is clipping, which CLAUDE.md §2 forbids.

## Consequences

- Off by default: nothing changes for M6, M7 or the coordinated task until the team switches it on.
- With the guard on, backward and pure sideways drives are refused; drives must face forward.
  Stations and base goals need a clearance from walls of at least the sweep radius, or heading
  corrections stop the base.
- Limits to state in `docs/SAFETY.md` once approved: one plane only, front only, not
  safety-rated, rear of a rotation unmonitored.
