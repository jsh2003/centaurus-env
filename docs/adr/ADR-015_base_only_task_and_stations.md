# ADR-015 — Base-only task in task_server; home and stations as a client of ExecuteTask

- **Status:** proposed 2 Dec 2026 (Rico). **Interface change: needs review by all owners**
  (CLAUDE.md §5; FR-3/FR-4 Lartey, FR-7/FR-8/SR-5 Hof, SR-4/VR-1 Rico).
- **Requirements:** FR-7 (step order, transport before driving), FR-8 (cancel ≤ 1 s), SR-4 (operator
  restart), SR-5 (stop on link loss / software failure), SR-6 (drive only in transport), VR-1.
- **Replaces:** ADR-009 (PR #29, never merged: `go_to_station` sent `MoveBase` goals itself).
- **Scope note:** Specification V1.4 §4 asks for one target pose. Home, stations and routes go beyond
  it (they are not excluded by §6.3: no Nav2, no LiDAR, no obstacle avoidance). Present them to the
  supervisors as an extension before they are used in a demo.

## Context

The team wants to set a home pose inside the marked zone, send the robot to named places, move the
arm there, and come back or go on to another place. Two pieces existed:

- `ScenarioClient.return_to()` (`centaurus_tests`): arm to transport and `MoveBase` back to the start
  pose between scenario trials.
- PR #29 `go_to_station`: named stations in a session frame, one `MoveBase` goal per leg.

Both send `MoveBase` goals **past** `task_server`. Review of #29 (Lartey, 18 Nov) found two blocking
problems that apply to both:

1. **SR-5.** `base_interface` watches only the `task_server` heartbeat, which keeps flowing in IDLE.
   If the tool crashes or the operator laptop drops, the base finishes the leg. The operator
   heartbeat (ADR-008) is checked by `task_server` only in its moving states, so it does not help.
2. **SR-4.** A tool that sends goals itself is a second reset path that `task_server` does not know.

`ExecuteTask` always ends with `ARM_REACH`, so "drive back home with the arm folded" cannot be
expressed through `task_server` today.

## Decision

1. **`ExecuteTask.mode`** (new goal field, default `''` = unchanged full task):
   `base_only` = `VALIDATE → ARM_TRANSPORT → BASE_MOVE → DONE` (new event `BASE_ONLY_SUCCEEDED`).
   - `target.pose.position` x, y = base_link goal in the task frame; z must be 0 (|z| ≤ 1 mm).
   - `target.pose.orientation` = base heading, a rotation about z only (tilt ≤ 1°).
   - Height, tilt, NaN or an unknown mode are **refused with a reason**, never flattened.
   - Everything else is the existing runner: transport first, SR-6 interlock on the measured
     transport posture, base goal sent in the odometry frame (ADR-007), safety supervisor in every
     moving state, cancel → STOP within 1 s, manual reset (SR-4), fallback step timeouts.
   - Result: `position_error_m` / `orientation_error_deg` = measured stop pose vs base goal from
     odometry (logged only; drift is not visible in it, CLAUDE.md §6).
2. **Home and stations are a client of `ExecuteTask`** (`centaurus_coordinator`, tool `stations`):
   - `home` stores the base pose (odometry) while the robot stands on the floor marks. Stations are
     defined relative to it in a YAML file.
   - A *reach* station is a full task; a *base* station (and `home`) is a `base_only` task. The tool
     converts each station from the home frame into the task frame of the moment it sends the goal.
   - Before every goal: `TaskStatus` fresh, `IDLE`, `reset_required` false; otherwise it refuses.
     It **never** calls `/centaurus/reset` and never publishes the operator heartbeat.
   - A route stops at the first `FAILED` or `STOP`. The operator resets (if needed) and starts the
     rest again; every goal is computed from the measured pose at that moment.
   - It refuses goals whose base path leaves the marked base area, and it refuses to run when the
     robot was moved or the odometry was reset since the last command (re-home on the marks).
3. **Scenario scripts** (`return_to`) drive back through `base_only` too; they no longer reset by
   themselves on the real robot and no longer publish the operator heartbeat on the real robot.

## Consequences

- Interface change of a frozen interface (one optional field; old goals behave as before).
- `task_server` stays the only sender of motion goals during tasks, routes and returns; SR-4 and
  SR-5 hold for all of them with the existing tests.
- Odometry drift accumulates over a route. There is no localisation (SLAM/LiDAR excluded). The
  operator checks home against the floor marks and re-homes; the size of the drift is measured
  with Test #5 / the VR-2 floor trials.
- The base path is a straight line between two base poses (own controller, no avoidance). The base
  area in the stations file must be the taped zone minus the margin of the extended guidelines v1.0
  (1.65 m around every base_link position).
- On the real robot the tool runs on the operator laptop (VR-1: first in the Digital Twin, same
  settings).

## Alternatives considered

1. **Keep `MoveBase` in the tools and add a tool heartbeat to `base_interface`** (option b of the #29
   review). Second heartbeat path in the base and still a second reset path. Rejected.
2. **A separate `GoToPose` action in `task_server`.** Same state machine, more interface surface.
   Rejected in favour of one optional field.
3. **Return with a full task to an arm pose above home.** Leaves the arm extended at the end of a
   route and needs a reachable target at every station. Rejected.
