# test_soak

| Setting | Value |
|---|---|
| target | sim |
| minutes | 30.0 |
| commit | 929b5ed |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 7.4 |
| memory_mb (t_min: arm, base, task) | [(0.0, (98.3, 81.0, 82.3)), (1.5, (98.3, 81.1, 82.6)), (2.3, (98.4, 81.1, 82.6)), (3.1, (98.4, 81.1, 82.7)), (4.4, (98.4, 81.1, 82.7)), (5.2, (98.5, 81.2, 82.7)), (6.7, (98.5, 81.2, 82.8)), (7.4, (98.5, 81.2, 82.8))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0001 | 0 | 0 | 0 | 0 | True | True |  |
| 2 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.5 | True | 0 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0072 | 0.01 | 0 | 0.01 | 0.74 | True | True |  |
| 3 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0023 | 0 | 0 | 0 | 1.53 | True | True |  |
| 4 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0016 | 0 | 0 | 0 | 2.28 | True | True |  |
| 5 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 29.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0042 | 0 | 0 | 0 | 3.07 | True | True |  |
| 6 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 18.9 | False | nan | nan | ARM_TRANSPORT>BASE_MOVE>ARM_REACH |  |  |  |  |  | 3.84 | True | False | arm reach failed: joint 5 would turn 3.14 rad, within 0.10 rad of a half turn: direction not determined; move in two steps (ADR-011) |
| 7 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0004 | 0 | 0 | 0 | 4.44 | True | True |  |
| 8 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30.1 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0028 | 0 | 0 | 0.01 | 5.19 | True | True |  |
| 9 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0037 | 0 | 0 | 0 | 6 | True | True |  |
| 10 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.008 | 0 | 0 | 0 | 6.74 | True | True |  |
| 11 | no |  |  |  |  |  |  |  |  |  |  |  |  |  |  | 7.43 |  |  | return to start failed: base to start: ArmStatus stale: 0.52 s > 0.50 s (arm link lost, SR-5) |

Pass rate: 10/11 (91 %) - NFR-2 met: no
