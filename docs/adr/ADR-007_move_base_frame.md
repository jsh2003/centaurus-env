# ADR-007 — MoveBase goals in the odometry frame

- **Status:** accepted (17 Nov 2026, reviewed by Hof: FR-7, sequencer). Proposed 12 Nov 2026 by
  Lartey. Changes the meaning of a `centaurus_interfaces` field.
- **Requirements:** FR-7 (arm goal recomputed from where the base actually stopped), FR-4 (arrival
  within 10 cm and 5°), FR-3 (refuse with a reason), FR-2 (no frame name in code).
- **Evidence:** `docs/2026-11-12_sim_checks.md`, section 2 (odometry `frame_id: odom`,
  `child_frame_id: base_link`; no frame named after the task exists in TF).

## Context

The task frame (origin on the floor below the Ridgeback front tip at the start pose — since ADR-013 the
rotation centre — fixed at task
start) is the frame of the operator's `ExecuteTask` target and of the acceptance measurement. The
SD5.1 skeleton also required `MoveBase.frame_id` to be the task frame name. That could not work:

- `base_interface` only has poses from its `PoseSource` (odometry, frame `odom`). It never learns
  where the task frame is: the frame is fixed inside `task_server` at task start, it is not
  published on TF, and no interface carries the transform.
- The skeleton therefore had two different meanings behind one name. `base_interface` would have
  compared a goal in the task frame with a pose in the odometry frame. The two frames differ by the
  start pose and the front-tip offset, so the base would drive to the wrong place while every unit
  test of each package on its own passes.
- The measured stop pose in the `MoveBase` result (FR-7) had the same gap in the other direction.

## Decision

`base_interface` works in one frame only, the frame of its pose source. The coordinator owns the
task frame and converts.

| Item | Rule |
|---|---|
| `MoveBase` goal `frame_id`, `x`, `y`, `yaw` | odometry frame = frame of the `PoseSource` sample = `BaseStatus.header.frame_id` (sim: `odom`) |
| `MoveBase` result `final_x`, `final_y`, `final_yaw` | same frame as the goal |
| Frame name | learned at run time from `BaseStatus.header.frame_id`; **no new YAML name** |
| Wrong frame | `base_interface` refuses the goal; the reason names both frames; no velocity is sent |
| No pose yet | `base_interface` refuses (`no base pose yet`); `task_server` refuses the task while `BaseStatus` has no frame |
| Task start | `task_server` fixes the task frame from the `BaseStatus` pose (`task_frame.fix_task_frame`) and remembers the odometry frame name |
| Base goal | `task_frame.task_to_odom(base goal)` → `MoveBase` |
| Stop pose (FR-7) | `task_frame.odom_to_task(MoveBase result)` → `target_splitter.target_in_arm_base_frame` |
| `ExecuteTask` | unchanged: target in the task frame; `centaurus.task_frame_id` is used only for this check |

`base_interface` no longer has a `task_frame_id` setting.

## Alternatives considered

1. **`base_interface` learns the task frame** (TF broadcast of `odom → centaurus_task` by
   `task_server`, or the start pose as an extra `MoveBase` field). Rejected: two nodes would hold the
   same transform, TF over Wi-Fi adds a second timing dependency to a motion command, and
   `base_interface` would need task knowledge although its job is "drive to x, y, yaw".
2. **Keep the task frame name and treat the goal as an odometry pose.** Rejected: the label would
   be wrong; a goal sent in the real task frame could not be told apart from a converted one.
3. **Reset the odometry at task start** (`set_pose` to zero) so that both frames coincide up to the
   front-tip offset. Rejected: `set_pose` on R100-0135 is not verified, it changes robot state
   outside the task, and the front-tip offset would still need a conversion.

## Consequences

- `base_interface` stays independent of the task: a later `PoseSource` with an external reference
  only changes the frame name it reports, nothing else.
- A drive is only as good as the odometry frame is stable during the task. That is unchanged; the
  acceptance test still measures externally (CLAUDE.md §6).
- The same parameter values run on the Digital Twin and on the robot (FR-2): the frame name comes
  from the odometry message of the target.
- Guarding tests: `test_refuses_goal_in_other_frame`, `test_status_reports_odometry_frame`
  (`centaurus_base`, L2 TDD); `test_base_goal_and_stop_pose_converted_between_task_and_odometry_frame`,
  `test_submit_refused_while_base_pose_frame_unknown` (`centaurus_coordinator`, L1 TDD);
  `test_stub_base_reports_frame_and_refuses_other_frames` and
  `test_mock_base_server_refuses_goal_in_other_frame` (double self-tests, always active).

## Related change in the same PR: one owner for the base time limit

The skeleton computed the base time limit twice, in `base_interface` and in `task_server`
(`RunnerConfig.base_time_limit_s`). Two copies of one formula drift apart, and two timers race.
Now `base_interface` is the only owner (`core.limits.base_time_limit_s`); its reason (for example
`time limit 42.0 s exceeded`) reaches the operator unchanged. `task_server` keeps one constant
fallback, `task.base_step_timeout_s` (300 s, proposal), for a `base_interface` that never answers.

What happens at the fallback timeout depends on whether the base still drives (review Hof,
17 Nov). `task_runner` reads `BaseStatus.moving` before it cancels the step:

| `BaseStatus.moving` at the timeout | Result |
|---|---|
| false: the base stands still | cancel, `STEP_FAILED` → `FAILED` → `IDLE` by itself (FR-7) |
| true: `base_interface` does not answer but still commands velocity | cancel, `SAFETY_STOP` → `STOP`, manual reset required (SR-4, SR-5) |

A stale `BaseStatus` is already a `STOP` through the safety supervisor (SR-5), so `moving` is
only read from a fresh status.
Guarding tests: `test_base_time_limit_of_base_interface_fails_task`,
`test_base_step_timeout_fails_task`, `test_base_step_timeout_while_moving_stops_task`.
