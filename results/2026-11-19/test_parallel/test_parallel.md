# test_parallel

| Setting | Value |
|---|---|
| target | sim |
| trials | 5 |
| commit | 929b5ed |
| criterion | (a) arm move that stays in the transport posture + base goal at the same time: both succeed; (b) arm to home + base goal at the same time: arm succeeds, base refuses or stops with the SR-6 reason; all nodes alive (FR-1, SR-6) |

## Trials

| index | passed | a_arm_ok | a_base_ok | b_arm_ok | b_base_refused | b_base_reason | nodes_alive |
|---|---|---|---|---|---|---|---|
| 1 | yes | True | True | True | True | arm not in transport posture (SR-6) | True |
| 2 | yes | True | True | True | True | arm not in transport posture (SR-6) | True |
| 3 | yes | True | True | True | True | arm not in transport posture (SR-6) | True |
| 4 | yes | True | True | True | True | arm not in transport posture (SR-6) | True |
| 5 | yes | True | True | True | True | arm not in transport posture (SR-6) | True |

Pass rate: 5/5 (100 %) - FR-1 met: yes
