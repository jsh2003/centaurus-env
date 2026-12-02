# test_cancel

| Setting | Value |
|---|---|
| target | real |
| trials | 10 |
| commit | unknown |
| target (task frame) | ((1.3, 0.2, 0.6), (0.0, 0.0, -1.0)) |
| criterion | after cancel in BASE_MOVE (odd trials) / ARM_REACH (even): BaseStatus and ArmStatus not moving within 1 s, robot standing still (Gazebo, sim), STOP with reset_required, a new goal refused until /centaurus/reset (FR-8, SR-4) |

## Trials

| index | passed | cancel_in | moving_before | status_stop_s | result_success | state_after | reset_required | new_goal_refused_before_reset | reset_ok | state_after_reset |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | yes | BASE_MOVE | True | 0.051 | False | STOP | True | True | True | IDLE |
| 2 | yes | ARM_REACH | True | 0.251 | False | STOP | True | True | True | IDLE |
| 3 | yes | BASE_MOVE | True | 0.074 | False | STOP | True | True | True | IDLE |
| 4 | yes | ARM_REACH | True | 0.13 | False | STOP | True | True | True | IDLE |
| 5 | yes | BASE_MOVE | True | 0.197 | False | STOP | True | True | True | IDLE |
| 6 | yes | ARM_REACH | True | 0.306 | False | STOP | True | True | True | IDLE |
| 7 | yes | BASE_MOVE | True | 0.259 | False | STOP | True | True | True | IDLE |
| 8 | yes | ARM_REACH | True | 0.069 | False | STOP | True | True | True | IDLE |
| 9 | yes | BASE_MOVE | True | 0.131 | False | STOP | True | True | True | IDLE |
| 10 | yes | ARM_REACH | True | 0.133 | False | STOP | True | True | True | IDLE |

Pass rate: 10/10 (100 %) - VR-2 met: yes
