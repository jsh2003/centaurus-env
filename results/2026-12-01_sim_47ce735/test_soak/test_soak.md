# test_soak

| Setting | Value |
|---|---|
| target | sim |
| minutes | 30.0 |
| commit | 47ce735 |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 30.0 |
| memory_mb (t_min: arm, base, task) | [(0.0, (99.5, 82.5, 83.3)), (1.5, (99.5, 82.5, 83.3)), (2.2, (99.5, 82.5, 83.4)), (3.0, (99.5, 82.5, 83.4)), (4.5, (99.5, 82.5, 83.4)), (5.2, (99.5, 82.5, 83.4)), (6.7, (99.5, 82.5, 83.4)), (7.5, (99.6, 82.5, 83.4)), (8.2, (99.6, 82.5, 83.4)), (9.0, (99.6, 82.5, 83.4)), (10.5, (99.6, 82.5, 83.4)), (11.2, (99.6, 82.5, 83.4)), (12.0, (99.6, 82.5, 83.4)), (13.5, (99.6, 82.5, 83.4)), (14.2, (99.6, 82.5, 83.4)), (15.7, (99.6, 82.5, 83.4)), (16.5, (99.6, 82.5, 83.4)), (17.2, (99.6, 82.5, 83.4)), (18.0, (99.6, 82.5, 83.4)), (19.5, (99.6, 82.5, 83.4)), (20.2, (99.6, 82.5, 83.4)), (21.0, (99.6, 82.5, 83.4)), (22.5, (99.6, 82.5, 83.4)), (23.3, (99.6, 82.5, 83.4)), (24.0, (99.6, 82.5, 83.4)), (25.6, (99.6, 82.5, 83.4)), (26.3, (99.6, 82.5, 83.4)), (27.1, (99.6, 82.5, 83.4)), (28.5, (99.6, 82.5, 83.4)), (29.3, (99.6, 82.5, 83.4)), (30.0, (99.6, 82.5, 83.4))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.001 | 0 | 0 | 0 | 0 | True | True |
| 2 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0105 | 0 | 0 | 0 | 0.72 | True | True |
| 3 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0001 | 0 | 0 | 0 | 1.5 | True | True |
| 4 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0062 | 0 | 0 | 0 | 2.24 | True | True |
| 5 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0075 | 0 | 0 | 0 | 3.01 | True | True |
| 6 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.001 | 0 | 0 | 0 | 3.75 | True | True |
| 7 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0109 | 0 | 0 | 0 | 4.51 | True | True |
| 8 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0035 | 0 | 0 | 0 | 5.24 | True | True |
| 9 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0075 | 0 | 0 | 0 | 6 | True | True |
| 10 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0052 | 0.01 | 0.01 | 0.01 | 6.73 | True | True |
| 11 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0013 | 0 | 0 | 0 | 7.52 | True | True |
| 12 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.9 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0036 | 0.02 | 0 | 0.02 | 8.25 | True | True |
| 13 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0038 | 0 | 0 | 0 | 9.02 | True | True |
| 14 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0065 | 0 | 0 | 0 | 9.75 | True | True |
| 15 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.009 | 0 | 0 | 0 | 10.51 | True | True |
| 16 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0008 | 0 | 0 | 0 | 11.25 | True | True |
| 17 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0036 | 0 | 0 | 0 | 12.01 | True | True |
| 18 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.4 | True | 0 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0007 | 0.01 | 0 | 0.01 | 12.74 | True | True |
| 19 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0069 | 0 | 0 | 0 | 13.5 | True | True |
| 20 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0019 | 0 | 0 | 0 | 14.23 | True | True |
| 21 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.007 | 0 | 0 | 0 | 15 | True | True |
| 22 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0103 | 0 | 0 | 0 | 15.74 | True | True |
| 23 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0017 | 0 | 0 | 0 | 16.51 | True | True |
| 24 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.01 | 0 | 0 | 0 | 17.25 | True | True |
| 25 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0015 | 0 | 0 | 0 | 18.02 | True | True |
| 26 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0077 | 0 | 0 | 0 | 18.75 | True | True |
| 27 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0005 | 0 | 0 | 0 | 19.51 | True | True |
| 28 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0048 | 0 | 0 | 0 | 20.25 | True | True |
| 29 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0106 | 0 | 0 | 0 | 21.02 | True | True |
| 30 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0081 | 0 | 0 | 0 | 21.75 | True | True |
| 31 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0061 | 0 | 0 | 0 | 22.53 | True | True |
| 32 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0081 | 0 | 0 | 0 | 23.27 | True | True |
| 33 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0105 | 0 | 0 | 0 | 24.05 | True | True |
| 34 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0086 | 0 | 0 | 0 | 24.78 | True | True |
| 35 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0051 | 0 | 0 | 0 | 25.55 | True | True |
| 36 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.005 | 0 | 0 | 0 | 26.29 | True | True |
| 37 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0002 | 0 | 0 | 0 | 27.05 | True | True |
| 38 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.5 | True | 0 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0048 | 0.01 | 0 | 0.01 | 27.78 | True | True |
| 39 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 27.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0065 | 0 | 0 | 0 | 28.54 | True | True |
| 40 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.005 | 0 | 0 | 0 | 29.28 | True | True |

Pass rate: 40/40 (100 %) - NFR-2 met: yes
