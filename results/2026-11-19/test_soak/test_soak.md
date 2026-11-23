# test_soak

| Setting | Value |
|---|---|
| target | sim |
| minutes | 30.0 |
| commit | 3e77a62 |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 30.3 |
| memory_mb (t_min: arm, base, task) | [(0.0, (97.6, 81.1, 82.3)), (1.5, (97.6, 81.1, 82.3)), (2.3, (97.6, 81.1, 82.3)), (3.1, (97.6, 81.1, 82.4)), (4.6, (97.6, 81.2, 82.4)), (5.4, (97.6, 81.2, 82.4)), (6.2, (97.6, 81.2, 82.4)), (7.7, (97.7, 81.2, 82.4)), (8.5, (97.7, 81.2, 82.4)), (9.3, (97.7, 81.2, 82.4)), (10.0, (97.7, 81.2, 82.4)), (11.6, (97.7, 81.2, 82.4)), (12.4, (97.7, 81.2, 82.4)), (13.1, (97.7, 81.2, 82.4)), (14.7, (97.7, 81.2, 82.4)), (15.5, (97.7, 81.2, 82.4)), (16.2, (97.7, 81.2, 82.5)), (17.0, (97.7, 81.2, 82.5)), (18.6, (97.7, 81.2, 82.5)), (19.4, (97.7, 81.2, 82.5)), (20.2, (97.7, 81.2, 82.5)), (21.7, (97.7, 81.2, 82.5)), (22.5, (97.7, 81.2, 82.5)), (23.3, (97.7, 81.2, 82.5)), (24.1, (97.7, 81.2, 82.5)), (25.7, (97.7, 81.2, 82.5)), (26.4, (97.7, 81.2, 82.5)), (27.2, (97.7, 81.2, 82.5)), (28.7, (97.7, 81.2, 82.5)), (29.5, (97.7, 81.2, 82.5)), (30.3, (97.7, 81.2, 82.5))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0005 | 0 | 0 | 0 | 0 | True | True |
| 2 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0005 | 0 | 0 | 0 | 0.73 | True | True |
| 3 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 29.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0014 | 0 | 0 | 0 | 1.52 | True | True |
| 4 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0023 | 0 | 0 | 0 | 2.29 | True | True |
| 5 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0059 | 0 | 0 | 0 | 3.08 | True | True |
| 6 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0029 | 0 | 0 | 0 | 3.85 | True | True |
| 7 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0015 | 0 | 0 | 0 | 4.65 | True | True |
| 8 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0009 | 0 | 0 | 0 | 5.4 | True | True |
| 9 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0009 | 0 | 0 | 0 | 6.19 | True | True |
| 10 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0001 | 0 | 0 | 0 | 6.93 | True | True |
| 11 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0052 | 0 | 0 | 0 | 7.72 | True | True |
| 12 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0109 | 0 | 0.01 | 0.01 | 8.48 | True | True |
| 13 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0024 | 0 | 0 | 0 | 9.29 | True | True |
| 14 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0035 | 0 | 0 | 0 | 10.04 | True | True |
| 15 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0003 | 0 | 0 | 0 | 10.83 | True | True |
| 16 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0078 | 0 | 0 | 0 | 11.58 | True | True |
| 17 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0014 | 0 | 0 | 0 | 12.36 | True | True |
| 18 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0025 | 0 | 0 | 0 | 13.12 | True | True |
| 19 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 29.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0021 | 0 | 0 | 0 | 13.91 | True | True |
| 20 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0023 | 0 | 0 | 0 | 14.68 | True | True |
| 21 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0016 | 0 | 0 | 0 | 15.48 | True | True |
| 22 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0004 | 0 | 0 | 0 | 16.24 | True | True |
| 23 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.3 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0052 | 0 | 0 | 0 | 17.04 | True | True |
| 24 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30.1 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0049 | 0 | 0 | 0 | 17.8 | True | True |
| 25 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0138 | 0 | 0 | 0 | 18.61 | True | True |
| 26 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0017 | 0 | 0 | 0 | 19.37 | True | True |
| 27 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.5 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0045 | 0 | 0 | 0 | 20.18 | True | True |
| 28 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0019 | 0 | 0 | 0 | 20.94 | True | True |
| 29 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.7 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0012 | 0 | 0 | 0 | 21.73 | True | True |
| 30 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30.2 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0066 | 0 | 0 | 0 | 22.49 | True | True |
| 31 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0095 | 0 | 0 | 0 | 23.31 | True | True |
| 32 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 30.2 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0076 | 0 | 0 | 0 | 24.07 | True | True |
| 33 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 29.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0037 | 0 | 0 | 0 | 24.89 | True | True |
| 34 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0015 | 0 | 0 | 0 | 25.66 | True | True |
| 35 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0004 | 0 | 0 | 0 | 26.45 | True | True |
| 36 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.4 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0044 | 0 | 0 | 0 | 27.2 | True | True |
| 37 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 28.2 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0006 | 0 | 0 | 0 | 27.98 | True | True |
| 38 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 29.6 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0006 | 0 | 0 | 0 | 28.73 | True | True |
| 39 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 29 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | gazebo | 0.0009 | 0 | 0 | 0 | 29.52 | True | True |

Pass rate: 39/39 (100 %) - NFR-2 met: yes
