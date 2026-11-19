# moveit_gate

| Setting | Value |
|---|---|
| target | sim |
| trials | 40 |
| seed | 7 |
| commit | 929b5ed |
| criterion | every collision-free target inside the software limits is solved by ComputeArmGoal within 1 mm and 0.1 deg (checked with MoveIt FK) |

## Trials

| index | passed | solve_s | success | error_m | axis_deg | reason |
|---|---|---|---|---|---|---|
| 1 | yes | 0.02 | True | 1e-06 | 0.0002 |  |
| 2 | yes | 0.012 | True | 2e-06 | 0.0001 |  |
| 3 | yes | 0.018 | True | 1e-06 | 0.0003 |  |
| 4 | yes | 0.105 | True | 0 | 0 |  |
| 5 | yes | 0.014 | True | 0 | 0 |  |
| 6 | yes | 0.011 | True | 1e-06 | 0 |  |
| 7 | yes | 0.042 | True | 2e-06 | 0.0001 |  |
| 8 | yes | 0.019 | True | 0 | 0 |  |
| 9 | yes | 0.013 | True | 0 | 0 |  |
| 10 | yes | 0.017 | True | 0 | 0 |  |
| 11 | yes | 0.017 | True | 0 | 0 |  |
| 12 | yes | 0.021 | True | 0 | 0 |  |
| 13 | yes | 0.011 | True | 0 | 0 |  |
| 14 | no | 0.163 | False |  |  | IK failed: IK failed for all 8 roll angles about the tool axis: NO_IK_SOLUTION; reachable without collision checking, so every solution collides with the robot, the plate or the planning scene (FR-6) |
| 15 | yes | 0.017 | True | 0 | 0 |  |
| 16 | yes | 0.015 | True | 4e-06 | 0.0005 |  |
| 17 | yes | 0.039 | True | 0 | 0 |  |
| 18 | yes | 0.073 | True | 3e-06 | 0.0004 |  |
| 19 | yes | 0.033 | True | 0 | 0 |  |
| 20 | yes | 0.012 | True | 1e-06 | 0.0001 |  |
| 21 | yes | 0.028 | True | 0 | 0 |  |
| 22 | yes | 0.03 | True | 1e-06 | 0.0002 |  |
| 23 | yes | 0.037 | True | 0 | 0 |  |
| 24 | yes | 0.035 | True | 5e-06 | 0.0001 |  |
| 25 | yes | 0.051 | True | 0 | 0 |  |
| 26 | yes | 0.018 | True | 2e-06 | 0.0004 |  |
| 27 | yes | 0.015 | True | 0 | 0 |  |
| 28 | yes | 0.02 | True | 1e-06 | 0 |  |
| 29 | yes | 0.031 | True | 0 | 0 |  |
| 30 | yes | 0.05 | True | 1e-06 | 0.0003 |  |
| 31 | yes | 0.024 | True | 1e-06 | 0.0002 |  |
| 32 | yes | 0.015 | True | 0 | 0 |  |
| 33 | yes | 0.014 | True | 0 | 0.0001 |  |
| 34 | yes | 0.008 | True | 0 | 0 |  |
| 35 | yes | 0.015 | True | 0 | 0 |  |
| 36 | yes | 0.022 | True | 0 | 0 |  |
| 37 | yes | 0.01 | True | 0 | 0 |  |
| 38 | yes | 0.009 | True | 0 | 0 |  |
| 39 | yes | 0.051 | True | 0 | 0 |  |
| 40 | yes | 0.023 | True | 0 | 0 |  |

Pass rate: 39/40 (98 %) - gate met: no
