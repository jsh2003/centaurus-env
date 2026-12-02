# centaurus_tests (SD5.6, D6, SD5.3 sysid)

Test doubles, operator scenario scripts, system-identification tools and the CSV/Markdown report
writer of the CENTAURUS coordination software. Owner role: verification (Rico); sysid with the base
owner (SD5.3) and Hof (real Ridgeback).

**Nothing in this package moves hardware by itself.** Scenario and sysid scripts are started by a
human, against the Digital Twin first (VR-1), and are never run from CI. `colcon test` only collects
`test/` (see `setup.cfg`).

## Files

| File | Kind | Purpose |
|---|---|---|
| `centaurus_tests/doubles/harness.py` | L2 infra (implemented) | `RosHarness`: in-process rclpy context + background executor, `wait_for`, `wait_future`; `unique_prefix()`, `flatten_parameters()`, `declare()` |
| `centaurus_tests/doubles/fake_trajectory_server.py` | L2 double (implemented) | Replaces the arm trajectory controller (FollowJointTrajectory); delay, success/failure, cancel; publishes JointState |
| `centaurus_tests/doubles/fake_odometry.py` | L2 double (implemented) | Replaces the Ridgeback: integrates TwistStamped from cmd_vel, publishes Odometry; `go_stale()`, `set_pose()`, command log |
| `centaurus_tests/doubles/fake_estop.py` | L2 double (implemented) | Publishes the e-stop Bool with best-effort QoS; `press()`, `release()` |
| `centaurus_tests/doubles/fake_robot_description.py` | L2 double (19 Nov) | Latched Gen3 URDF (kortex joint origins, Clearpath limits or any limits) for `arm_interface` tests; `gen3_urdf()` |
| `centaurus_tests/doubles/mock_arm_server.py` | L2 double (implemented) | Replaces `arm_interface`: MoveArm, ComputeArmGoal, ArmStatus; scripted outcomes, records cancels |
| `centaurus_tests/doubles/mock_base_server.py` | L2 double (implemented) | Replaces `base_interface`: MoveBase in its odometry frame (`frame_id`, default `odom`; other frames refused, ADR-007), BaseStatus, records heartbeats; scripted stop offset |
| `centaurus_tests/mocks/mock_arm_server.py` | alias | Re-exports `doubles/mock_arm_server.py` (the spec lists both folders; one implementation only) |
| `centaurus_tests/mocks/mock_base_server.py` | alias | Re-exports `doubles/mock_base_server.py` |
| `centaurus_tests/mocks/fake_odometry.py` | alias | Re-exports `doubles/fake_odometry.py` |
| `centaurus_tests/mocks/fake_trajectory_server.py` | alias | Re-exports `doubles/fake_trajectory_server.py` |
| `centaurus_tests/scenarios/common.py` | scenario infra | `ScenarioConfig` + common command-line options |
| `centaurus_tests/scenarios/client.py` | scenario infra (19 Nov) | `ScenarioClient`: names from the installed bringup YAML, operator heartbeat (sim only, 2 Dec), action/service clients, status recorder, Gazebo ground truth (`truth()`: model, `base_link`, end-effector point), `move_arm_two_steps`, `return_to`; VR-2 geometry helpers |
| `centaurus_tests/scenarios/test_arm_poses.py` | L3/L4 scenario | Named poses repeatedly (incl. the transport flag); one 5 s request must be refused (FR-5, SR-3, SR-6) |
| `centaurus_tests/scenarios/test_base_goals.py` | L3/L4 scenario | Base goals relative to the start, measured stop pose 10 cm / 5°, Gazebo stop error in the sim (FR-4) |
| `centaurus_tests/scenarios/test_task.py` | L3/L4 scenario | Full coordinated task, 10 targets, ≥ 8 of 10 inside the 10 cm sphere and 5° (Gazebo pose in the sim, operator input on the robot) (FR-7, VR-2) |
| `centaurus_tests/scenarios/test_cancel.py` | L3/L4 scenario | Cancel in BASE_MOVE / ARM_REACH → statuses not moving ≤ 1 s, robot still (Gazebo), STOP + reset required, new goal refused until reset (FR-8, SR-4) |
| `centaurus_tests/scenarios/test_parallel.py` | L3/L4 scenario | Arm and base commands at the same time, 5×: (a) arm stays in transport → both succeed; (b) arm leaves transport → base refused/stopped with SR-6 reason; nodes alive (FR-1, SR-6) |
| `centaurus_tests/scenarios/test_soak.py` | L3 scenario | `--minutes 30`: repeated tasks; verdict = no crash (same PIDs), no stuck task; memory of the three nodes logged (NFR-2) |
| `centaurus_tests/sysid/record_profiles.py` | sysid | S1/S2/S4 profiles at 50 Hz on the twist_mux input (≤ 0.1 m/s, refused above), only with the arm in transport (SR-6); writes a CSV (command, raw and EKF odometry, Gazebo pose); ends with explicit zeros |
| `centaurus_tests/sysid/analyse_steps.py` | sysid | Fit gain / time constant / dead time per step from the 5 % and 63 % crossings (first-order model, no 5 %-bias) |
| `centaurus_tests/sysid/gap_report.py` | sysid | Sim-vs-real comparison and drift per metre → Markdown for the SD5.3 decision record |
| `centaurus_tests/report.py` | tooling | `ScenarioReport`: CSV + Markdown in `results/<scenario>/`, VR-2 verdict |
| `test/test_doubles.py` | L2 self-tests (active) | Proves every double and the harness work (must stay green) |
| `test/conftest.py` | pytest config | Sets multiprocessing start method `spawn` (flake8 must not fork a process with DDS threads) |
| `test/test_report.py` | L1 (green) | Report writer behaviour |
| `test/test_sysid.py` | L1 (green) | Profiles inside the limits, refusals, step fit on a synthetic first-order step, gap comparison |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | linters (active) | ament flake8 / pep257 / copyright |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_tests` | packaging | Console scripts for every double, scenario and sysid tool; pytest limited to `test/` |
| `README.md` | docs | This file |

## Using the doubles in a node test

```python
from centaurus_tests.doubles.harness import RosHarness, unique_prefix
from centaurus_tests.doubles.fake_odometry import FakeOdometry

with RosHarness() as ros:
    prefix = unique_prefix()
    fake = ros.add(FakeOdometry(cmd_vel_topic=f'{prefix}/cmd_vel',
                                odom_topic=f'{prefix}/odom', context=ros.context))
    ...  # create the node under test with the same names, assert with ros.wait_for(...)
```

Always pass `context=ros.context` and use `unique_prefix()` names: the VM is shared and
`ROS_DOMAIN_ID` is 0.

## Running scenarios (humans only)

```bash
ros2 launch centaurus_bringup centaurus_sim.launch.py                 # Digital Twin first (VR-1)
ros2 run centaurus_tests test_arm_poses  --target sim --trials 10 --results-dir results/<date>
ros2 run centaurus_tests test_base_goals --target sim --trials 10 --results-dir results/<date>
ros2 run centaurus_tests test_task       --target sim --trials 10 --results-dir results/<date>
ros2 run centaurus_tests test_cancel     --target sim --trials 10 --results-dir results/<date>
ros2 run centaurus_tests test_parallel   --target sim --trials 5  --results-dir results/<date>
ros2 run centaurus_tests test_soak       --target sim --minutes 30 --results-dir results/<date>
ros2 run centaurus_tests record_profiles --target sim --profile S1 --output results/<date>/sysid/sim_S1.csv
ros2 run centaurus_tests analyse_steps results/<date>/sysid/sim_S1.csv
```

The scripts are the operator: they read every name from the installed `centaurus_bringup` configuration
of the target and bring the robot back to the start pose between trials with one `ExecuteTask` goal in
mode `base_only` through `task_server` (arm to transport, base to the start; not part of a trial; ADR-015,
2 Dec). `task_server` keeps its stop chain during the return; in the sim the first transport move of a
session still goes through the ADR-011 intermediate step. `test_arm_poses`, `test_base_goals` and
`test_parallel` still send `MoveArm` / `MoveBase` directly: they test the motion layers themselves. In the sim they also publish the operator heartbeat (`task_server` stops
without it, SR-5). **On the robot they do not** (`tests.publish_operator_heartbeat: false`, 2 Dec): the
`operator_heartbeat` node on the laptop must be the only source, otherwise a script running on the robot
hides a laptop drop. **On the robot they never reset after a STOP they did not cause** (SR-4): `return_to`
stops the run with "reset required" and the operator decides; only the sim resets automatically.
(`test_cancel` still resets right after its own cancel, because the reset is what it tests.)
The first arm move of a sim session goes through an intermediate pose: the sim arm starts at J3 = 0 and the
named poses use J3 = π (ADR-011, DECISIONS D-12). In the sim, VR-2 is measured against the Gazebo pose
(`tests.ground_truth_topic`), never against odometry; on the robot the scripts ask for the external
measurement. Exit code 0 = criterion met (VR-2: ≥ 10 trials, ≥ 80 %; test_parallel: 5 of 5; test_soak:
no crash).
