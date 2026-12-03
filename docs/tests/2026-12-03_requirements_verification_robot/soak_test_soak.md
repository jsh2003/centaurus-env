# test_soak

| Setting | Value |
|---|---|
| target | real |
| minutes | 30.0 |
| commit | unknown |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 30.3 |
| memory_mb (t_min: arm, base, task) | [(0.0, (105.0, 88.6, 89.0)), (1.3, (105.1, 88.6, 89.0)), (2.7, (105.1, 88.6, 89.1)), (3.3, (105.1, 88.6, 89.1)), (4.0, (105.1, 88.6, 89.1)), (5.4, (105.1, 88.6, 89.1)), (6.0, (105.1, 88.6, 89.2)), (7.4, (105.2, 88.7, 89.2)), (8.1, (105.2, 88.7, 89.2)), (9.4, (105.2, 88.7, 89.3)), (10.1, (105.2, 88.7, 89.3)), (11.4, (105.2, 88.7, 89.3)), (12.1, (105.3, 88.7, 89.4)), (13.5, (105.3, 88.7, 89.4)), (14.1, (105.3, 88.8, 89.4)), (15.5, (105.3, 88.8, 89.4)), (16.2, (105.3, 88.8, 89.4)), (17.5, (105.3, 88.8, 89.4)), (18.2, (105.3, 88.8, 89.4)), (19.5, (105.3, 88.8, 89.4)), (20.2, (105.3, 88.8, 89.4)), (21.6, (105.3, 88.8, 89.4)), (22.2, (105.3, 88.8, 89.4)), (23.6, (105.3, 88.8, 89.4)), (24.3, (105.3, 88.8, 89.4)), (25.6, (105.3, 88.8, 89.4)), (26.3, (105.3, 88.8, 89.4)), (27.6, (105.3, 88.8, 89.4)), (28.3, (105.3, 88.8, 89.4)), (29.7, (105.3, 88.8, 89.5)), (30.3, (105.4, 88.8, 89.5))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.7 | True | 0.0002 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 0 | True | False |
| 2 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.7 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 0.64 | True | False |
| 3 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 1.33 | True | False |
| 4 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.7 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 1.99 | True | False |
| 5 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 2.68 | True | False |
| 6 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.7 | True | 0.0002 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 3.33 | True | False |
| 7 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.7 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 4.02 | True | False |
| 8 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 4.68 | True | False |
| 9 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 5.37 | True | False |
| 10 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 6.03 | True | False |
| 11 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 25 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 6.72 | True | False |
| 12 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 7.38 | True | False |
| 13 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0002 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 8.07 | True | False |
| 14 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 8.73 | True | False |
| 15 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 9.42 | True | False |
| 16 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 10.08 | True | False |
| 17 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.7 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 10.77 | True | False |
| 18 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 11.43 | True | False |
| 19 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 12.12 | True | False |
| 20 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 12.78 | True | False |
| 21 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 13.47 | True | False |
| 22 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 14.13 | True | False |
| 23 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 14.82 | True | False |
| 24 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.7 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 15.48 | True | False |
| 25 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 16.17 | True | False |
| 26 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 16.83 | True | False |
| 27 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 17.52 | True | False |
| 28 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 18.18 | True | False |
| 29 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 18.87 | True | False |
| 30 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0002 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 19.53 | True | False |
| 31 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0002 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 20.22 | True | False |
| 32 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 20.87 | True | False |
| 33 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.7 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 21.56 | True | False |
| 34 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 22.22 | True | False |
| 35 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 22.91 | True | False |
| 36 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 23.57 | True | False |
| 37 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 24.26 | True | False |
| 38 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 24.92 | True | False |
| 39 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 25.62 | True | False |
| 40 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 26.27 | True | False |
| 41 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 26.96 | True | False |
| 42 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0 | 0 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 27.62 | True | False |
| 43 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 28.32 | True | False |
| 44 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 28.97 | True | False |
| 45 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 29.67 | True | False |

Pass rate: 45/45 (100 %) - NFR-2 met: yes