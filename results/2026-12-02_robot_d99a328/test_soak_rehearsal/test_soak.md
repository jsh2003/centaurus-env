# test_soak

| Setting | Value |
|---|---|
| target | real |
| minutes | 2.0 |
| commit | unknown |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 2.6 |
| memory_mb (t_min: arm, base, task) | [(0.0, (103.3, 86.8, 86.8)), (1.3, (103.7, 87.2, 87.6)), (2.6, (103.7, 87.2, 87.6))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.8 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 0 | True | False |
| 2 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0001 | 0.01 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 0.62 | True | False |
| 3 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.9 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 1.29 | True | False |
| 4 | yes | 1.3 | 0 | 0.8 | (1.00, 0.00, 0.00) | 25.9 | True | 0.0002 | 0.02 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 90 | 0 | 0 | 1.92 | True | False |

Pass rate: 4/4 (100 %) - NFR-2 met: yes
