# test_task

| Setting | Value |
|---|---|
| target | sim |
| trials | 10 |
| commit | 3e77a62 |
| targets (task frame, ADR-013) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.2, 0.3, 0.5), (0.0, 0.0, -1.0)), ((1.0, 0.5, 0.7), (0.0, 0.0, -1.0)), ((1.4, 0.2, 0.4), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0)), ((1.1, 0.4, 0.6), (0.94, 0.34, 0.0)), ((1.5, 0.1, 0.55), (0.0, 0.0, -1.0)), ((1.0, 0.2, 0.45), (0.0, 0.0, -1.0)), ((1.2, 0.6, 0.65), (0.0, 0.0, -1.0)), ((1.3, 0.3, 0.75), (0.71, 0.0, -0.71))) |
| criterion | success, end-effector point within a 10 cm sphere and tool axis within 5 deg (angle to the XY plane and heading in it) - measured with the Gazebo pose in the sim, typed in by the operator on the robot (VR-2) |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0001 | 0 | 0 | 0 |
| 2 | yes | 1.2 | 0.3 | 0.5 | (0.00, 0.00, -1.00) | 28.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0091 | 0 | 0 | 0 |
| 3 | yes | 1 | 0.5 | 0.7 | (0.00, 0.00, -1.00) | 27.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.01 | 0 | 0 | 0 |
| 4 | yes | 1.4 | 0.2 | 0.4 | (0.00, 0.00, -1.00) | 31 | True | 0.0003 | 0.03 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0075 | 0.03 | 0 | 0.03 |
| 5 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0052 | 0 | 0 | 0.01 |
| 6 | yes | 1.1 | 0.4 | 0.6 | (0.94, 0.34, 0.00) | 28.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0103 | 0 | 0.49 | 0.49 |
| 7 | yes | 1.5 | 0.1 | 0.55 | (0.00, 0.00, -1.00) | 31.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0081 | 0 | 0 | 0 |
| 8 | yes | 1 | 0.2 | 0.45 | (0.00, 0.00, -1.00) | 26.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0095 | 0 | 0 | 0 |
| 9 | yes | 1.2 | 0.6 | 0.65 | (0.00, 0.00, -1.00) | 29.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0153 | 0 | 0 | 0 |
| 10 | yes | 1.3 | 0.3 | 0.75 | (0.71, 0.00, -0.71) | 29.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.009 | 0 | 0.37 | 0.26 |

Pass rate: 10/10 (100 %) - VR-2 met: yes
