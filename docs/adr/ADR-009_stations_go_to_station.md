# ADR-009 — Named base stations and the go_to_station lab tool

- **Status:** proposed (18 Nov 2026, Rico). Needs the review of the base owner (Lartey, SD5.3) and
  of the bringup / sequencer owner (Hof).
- **Scope:** in scope. The base only drives to predefined poses in straight legs (FR-4); there is
  no path planning and no obstacle avoidance (Specification V1.3 §6.3).
- **Requirements:** FR-4 (base goal within 10 cm and 5°), SR-4 (after a stop nothing moves until an
  operator restarts), SR-6 (drive only in the transport posture), VR-1 (Digital Twin first),
  VR-2 and NFR-2 (repeated runs).
- **Related:** ADR-007 (MoveBase goals in the odometry frame), ADR-010 (LiDAR proximity stop,
  proposed).

## Context

The team wants to tell the Ridgeback where its loading zone (start and end of a session) and its
test zone are, and send it between them without typing coordinates. Three facts shape the design:

- The **task frame cannot hold stations**: it is fixed again at every `ExecuteTask` start, from
  wherever the robot stands (CLAUDE.md §6). A station needs a frame that lives for a whole session.
- `base_interface` only knows its odometry frame (ADR-007), which drifts with distance.
- `ExecuteTask` takes an end-effector target; a base-only drive would need a new interface and a
  new path through the state machine, both frozen until reviewed by all owners, with M6 on 20 Nov.

## Decision

A lab tool in `centaurus_tests` (verification), not part of the coordinator:

| Item | Rule |
|---|---|
| Session frame | Base pose when the tool starts, with the robot on the loading-zone floor marks; x forward, y left. Base reference point, no front-tip offset (so the open task-frame origin question does not affect it) |
| Stations | `centaurus_tests/config/stations.yaml`: x, y [m], yaw [deg] in the session frame; `loading_zone` required and equal to the origin; every station within `stations.max_distance_m` (5 m, proposal) |
| VR-1 gate | `stations.verified: false` → `--target real` is refused until every station was driven in the Digital Twin and marked on the lab floor inside the safety zone |
| Legs | turn on the spot to face the station, drive forward, turn to the station heading; legs already within the FR-4 tolerance are left out. Drives face forward so a front LiDAR sees the path (ADR-010) |
| Goals | one `MoveBase` goal per leg, converted to the odometry frame of `BaseStatus` (ADR-007) |
| After a failed leg | any reason (proximity stop, e-stop, watchdog, time limit, refusal): the tool prints it and waits. Only if the operator types `continue` does it plan again **from the measured pose** to the same station (team decision 18 Nov). `--max-restarts` (default 3) per station |
| Ctrl-C | cancels the active `MoveBase` goal (`base_interface` stops within 1 s, FR-8) |
| Arm | not commanded: `base_interface` refuses to drive unless `ArmStatus.in_transport_posture` (SR-6) |
| Names | `centaurus.move_base_action`, `centaurus.base_status_topic`, tolerances and `task.base_step_timeout_s` read from the installed `centaurus_bringup/config/common.yaml` |

The logic (`centaurus_tests/stations.py`) is pure Python and tested with a fake driver and a fake
operator; `centaurus_tests/tools/go_to_station.py` is the thin ROS adapter.

## Alternatives considered

1. **A new action in `task_server`** (e.g. a base-only task). Cleaner for operators, but it changes
   frozen interfaces and the state machine before M6. Possible later, reusing `stations.py`.
2. **Stations in the task frame.** Wrong: the task frame moves with every task start.
3. **Reset the odometry at the loading zone** (`set_pose`). Not verified on R100-0135 and changes
   robot state outside a task (rejected for the same reasons in ADR-007).
4. **Straight holonomic drive without turning.** Backward and sideways drives are blind for the
   front LiDAR and would be refused by ADR-010.

## Consequences

- Odometry drift adds up over legs and laps. Returning to the loading zone by odometry is a
  convenience, not a placement: **before every VR-2 trial, check the start pose against the floor
  marks** (and correct it by hand or teleop), because the task frame of the trial is fixed there.
- The tool talks to `base_interface` directly, like `test_base_goals`: do not run it during an
  `ExecuteTask` (`base_interface` rejects a second goal anyway). `task_server` must run, because
  its heartbeat keeps the base watchdog fresh.
- If the tool dies without cancelling, `base_interface` finishes the current leg; the e-stop
  person stays the primary stop.
- The straight path between stations must be kept clear by the operators; the proximity stop
  (ADR-010, off by default) is a backup, not a planner. With ADR-010 on, keep stations at least
  the rotation-sweep radius away from walls.
- Open: with `mount:=unattached` there is no arm, so whether the SR-6 interlock lets the base drive
  depends on how `base_interface` implements it (SD5.3).

## Verification plan

1. **L1** (done in this PR): `centaurus_tests/test/test_stations.py`, 24 active tests.
2. **L3 / VR-1**: in the Digital Twin, route `test_zone,loading_zone` for 10 laps: every leg
   reports FR-4 success; then set the real station values, drive them in sim, set
   `stations.verified: true`.
3. **L4**: same route on R100-0135 under `docs/SAFETY.md`; after each lap measure the distance
   between the robot and the loading-zone floor marks (odometry drift per lap, input to SD5.3).
