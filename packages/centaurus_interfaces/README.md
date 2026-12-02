# centaurus_interfaces (SD5.1)

Message, service and action definitions of the CENTAURUS coordination software. **Build this first** —
every other `centaurus_*` package, every mock and every test depends on it. The contracts are frozen once
the team has confirmed them; changes only via PR reviewed by all module owners.

Owner role: architecture (SD5.1). Full description of every field, unit and frame:
`docs/SD5.1_architecture.md`.

## Files

| File | Used by | Purpose |
|---|---|---|
| `action/ExecuteTask.action` | operator → `task_server` | One end-effector target in the task frame; result with reason and estimated error (FR-3, FR-7, FR-8). `mode: base_only` = arm to transport, base to a pose, done (ADR-015) |
| `action/MoveArm.action` | `task_server` → `arm_interface` | Named pose or 7 joint angles + duration ≥ 8 s (FR-5, SR-3) |
| `action/MoveBase.action` | `task_server` → `base_interface` | Base goal x, y, yaw in the **odometry frame** (`frame_id` = `BaseStatus.header.frame_id`, ADR-007); result carries the measured stop pose (FR-4, FR-7) |
| `srv/ComputeArmGoal.srv` | `task_server` → `arm_interface` | IK for a target in the arm base frame (FR-3, FR-6) |
| `msg/TaskStatus.msg` | `task_server` → all | State machine state at 2 Hz (FR-8, SR-4) |
| `msg/ArmStatus.msg` | `arm_interface` → all | Transport posture flag for the SR-6 interlock |
| `msg/BaseStatus.msg` | `base_interface` → all | Pose, e-stop and watchdog state (FR-4, SR-5) |
| `msg/Heartbeat.msg` | `task_server` → `base_interface` | 10 Hz heartbeat; missing heartbeat stops the base (SR-5) |
| `CMakeLists.txt` | colcon | `rosidl_generate_interfaces` for the eight files above |
| `package.xml` | colcon / rosdep | Dependencies: `geometry_msgs`, `std_msgs`, `action_msgs` |
| `README.md` | humans | This file |

## Conventions

- Every field has a trailing comment with meaning, unit and frame.
- Units: metres, radians in data fields; `*_deg` fields are degrees (for humans and logs only).
- Task frame (ADR-013): origin on the floor below the Ridgeback rotation centre (`base_link`) at the start
  pose, x = start heading, y left, z up. Target point = centre of the tool flange face (`arm.tip_link`).
  Only `ExecuteTask` uses it. `MoveBase` and `BaseStatus` use the odometry frame; `task_server` converts
  (`docs/adr/ADR-007_move_base_frame.md`).
- Tool axis = local +z of the target quaternion; rotation about it (joint 7) is free (decided 10 Nov).

## Build and inspect

```bash
cd ~/clearpath_ws && colcon build --symlink-install --packages-select centaurus_interfaces
source install/setup.bash && ros2 interface show centaurus_interfaces/action/ExecuteTask
```
