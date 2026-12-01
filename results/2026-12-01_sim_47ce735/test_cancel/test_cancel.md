# test_cancel

| Setting | Value |
|---|---|
| target | sim |
| trials | 10 |
| commit | 47ce735 |
| target (task frame) | ((1.3, 0.2, 0.6), (0.0, 0.0, -1.0)) |
| criterion | after cancel in BASE_MOVE (odd trials) / ARM_REACH (even): BaseStatus and ArmStatus not moving within 1 s, robot standing still (Gazebo, sim), STOP with reset_required, a new goal refused until /centaurus/reset (FR-8, SR-4) |

## Trials

| index | passed | cancel_in | moving_before | status_stop_s | base_speed_after_1s_mps | tip_speed_after_1s_mps | result_success | state_after | reset_required | new_goal_refused_before_reset | reset_ok | state_after_reset |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | BASE_MOVE | True | 0.073 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 2 | yes | ARM_REACH | True | 0.124 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 3 | yes | BASE_MOVE | True | 0.193 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 4 | yes | ARM_REACH | True | 0.087 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 5 | yes | BASE_MOVE | True | 0.084 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 6 | yes | ARM_REACH | True | 0.097 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 7 | yes | BASE_MOVE | True | 0.148 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 8 | yes | ARM_REACH | True | 0.148 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 9 | yes | BASE_MOVE | True | 0.123 | 0 | 0 | False | STOP | True | True | True | IDLE |
| 10 | yes | ARM_REACH | True | 0.109 | 0 | 0 | False | STOP | True | True | True | IDLE |

Pass rate: 10/10 (100 %) - VR-2 met: yes
