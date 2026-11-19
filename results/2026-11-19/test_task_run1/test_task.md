# test_task

| Setting | Value |
|---|---|
| target | sim |
| trials | 10 |
| commit | 929b5ed |
| targets (task frame, ADR-013) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.2, 0.3, 0.5), (0.0, 0.0, -1.0)), ((1.0, 0.5, 0.7), (0.0, 0.0, -1.0)), ((1.4, 0.2, 0.4), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0)), ((1.1, 0.4, 0.6), (0.94, 0.34, 0.0)), ((1.5, 0.1, 0.55), (0.0, 0.0, -1.0)), ((1.0, 0.2, 0.45), (0.0, 0.0, -1.0)), ((1.2, 0.6, 0.65), (0.0, 0.0, -1.0)), ((1.3, 0.3, 0.75), (0.71, 0.0, -0.71))) |
| criterion | success, end-effector point within a 10 cm sphere and tool axis within 5 deg (angle to the XY plane and heading in it) - measured with the Gazebo pose in the sim, typed in by the operator on the robot (VR-2) |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0009 | 0 | 0 | 0 |
| 2 | yes | 1.2 | 0.3 | 0.5 | (0.00, 0.00, -1.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.008 | 0 | 0 | 0 |
| 3 | yes | 1 | 0.5 | 0.7 | (0.00, 0.00, -1.00) | 27.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0112 | 0 | 0 | 0 |
| 4 | yes | 1.4 | 0.2 | 0.4 | (0.00, 0.00, -1.00) | 31.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0057 | 0 | 0 | 0 |
| 5 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0015 | 0 | 0 | 0 |
| 6 | yes | 1.1 | 0.4 | 0.6 | (0.94, 0.34, 0.00) | 28.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0135 | 0 | 0.48 | 0.48 |
| 7 | yes | 1.5 | 0.1 | 0.55 | (0.00, 0.00, -1.00) | 32.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0037 | 0 | 0 | 0 |
| 8 | yes | 1 | 0.2 | 0.45 | (0.00, 0.00, -1.00) | 26.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0068 | 0 | 0 | 0 |
| 9 | yes | 1.2 | 0.6 | 0.65 | (0.00, 0.00, -1.00) | 29.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0159 | 0 | 0 | 0 |
| 10 | yes | 1.3 | 0.3 | 0.75 | (0.71, 0.00, -0.71) | 29.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0084 | 0 | 0.35 | 0.25 |

Pass rate: 10/10 (100 %) - VR-2 met: yes
