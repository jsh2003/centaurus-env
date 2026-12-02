# test_soak

| Setting | Value |
|---|---|
| target | real |
| minutes | 30.0 |
| commit | unknown |
| targets (task frame) | (((1.2, 0.0, 0.6), (0.0, 0.0, -1.0)), ((1.3, 0.0, 0.8), (1.0, 0.0, 0.0))) |
| criterion | NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task stuck beyond its timeout; memory growth of the three nodes logged |
| elapsed_min | 0.6 |
| memory_mb (t_min: arm, base, task) | [(0.0, (103.8, 87.2, 87.6)), (0.6, (103.8, 87.2, 87.6))] |

## Trials

| index | passed | x_m | y_m | z_m | axis | duration_s | success | estimate_error_m | estimate_axis_deg | states | source | error_m | tilt_error_deg | heading_error_deg | axis_angle_deg | t_min | nodes_alive | task_passed | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | 1.2 | 0 | 0.6 | (0.00, 0.00, -1.00) | 24.7 | True | 0.3811 | 6.12 | ARM_TRANSPORT>BASE_MOVE>ARM_REACH | operator | nan | 180 | 0 | 0 | 0 | True | False |  |
| 2 | no |  |  |  |  |  |  |  |  |  |  |  |  |  |  | 0.57 |  |  | return to start failed: base to start: arm not in transport posture (SR-6) |

Pass rate: 1/2 (50 %) - NFR-2 met: no
