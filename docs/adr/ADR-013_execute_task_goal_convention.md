# ADR-013 — ExecuteTask goal convention: task frame at the rotation centre, flange centre as target point

- **Status:** decided by the software owner (18 Nov 2026, Lartey); **to be confirmed by all owners in the
  review of this PR** (interfaces are frozen: CLAUDE.md §5). Follows Specification V1.4 §5 (draft).
- **Requirements:** FR-3 (target pose in the task frame), FR-7 (arm goal from the measured stop pose),
  VR-2 (acceptance), FR-2.
- **Replaces:** the task frame origin "below the front tip" (agreed 9–10 Nov, CLAUDE.md §6,
  `splitter.front_tip_offset_m`).

## Context

`ExecuteTask` takes one end-effector target. The team agreed position + tool axis on 10 Nov, but three
things were still open or have changed: where the task frame origin is (V1.3 / code: below the front
tip; V1.4 draft: below the rotation centre), which physical point is "the end effector" (no gripper is
mounted), and how the orientation is read.

## Decision

| Item | Convention |
|---|---|
| Message | `ExecuteTask.Goal.target`, `geometry_msgs/PoseStamped` |
| Frame | `header.frame_id = centaurus.task_frame_id` (`centaurus_task`); other frames are refused |
| Task frame origin | **floor below the rotation centre of the Ridgeback at the start pose** = `base_link` projected to the floor (z = 0) |
| Task frame axes | x = start heading of the platform, y left, z up; fixed at task start, does not move with the robot |
| Target point | **centre of the tool flange face** = `arm.tip_link` (`arm_0_end_effector_link`), 61.5 mm beyond `arm_0_bracelet_link`; no gripper, no tool offset |
| Orientation | tool axis = local **+z** of the target quaternion = the axis pointing **out of the flange**; the rotation about it (joint 7) is free and not evaluated (10 Nov) |
| Quaternion | must be a unit quaternion (\|q\| within 1e-3 of 1); otherwise the goal is refused with a reason |
| Units | metres, radians in the message; degrees only in `*_deg` result fields |
| Result | `success`, `reason`, `position_error_m`, `orientation_error_deg` (self-estimate from odometry + FK, NaN when not available; PR #38); never the acceptance value |

**Rotation centre = `base_link`:** in the robot description the four mecanum wheels sit symmetrically at
x ±0.319 m, y ±0.2755 m around `base_link` (sim, 18 Nov). The task frame is therefore simply the start
pose of `base_link` (from `BaseStatus`, odometry frame) projected to the floor; no offset parameter.

**Acceptance measurement (VR-2):** the external measurement marks the floor point below the platform
centre at the start (mid-point between the four wheel hubs) and the start heading; the end-effector
point is the flange centre.

## Consequences

- Code: `task_frame.fix_task_frame(start_base_pose)` without offset; `splitter.front_tip_offset_m`,
  `RunnerConfig.front_tip_offset_m` and its config check removed. Tests recomputed (e.g. start odom
  (1, 2, 90°) → base goal odom (1, 3.5) instead of (1, 4)).
- `ExecuteTask.action` comment, `centaurus_interfaces/README.md`, CLAUDE.md §6,
  `docs/SD5.1_architecture.md`, `docs/specification/README.md` item 1 updated.
- Operators and test scripts give targets relative to the platform centre, not the front edge: a target
  1.0 m in front of the front bumper is now about x = 1.0 m + half the platform length.

## Alternatives considered

1. **Front tip (V1.3 / 9–10 Nov).** Easier to mark on the floor in front of the robot, but needs a
   measured offset from the URDF (`splitter.front_tip_offset_m`, still a placeholder) and differs from
   the V1.4 draft. Rejected.
2. **A pointer tool tip as target point.** Would need a tool-offset parameter and a mounted pointer;
   not needed while no tool is mounted. Can be added later as a fixed offset along the tool axis.
