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
| `centaurus_tests/doubles/mock_arm_server.py` | L2 double (implemented) | Replaces `arm_interface`: MoveArm, ComputeArmGoal, ArmStatus; scripted outcomes, records cancels |
| `centaurus_tests/doubles/mock_base_server.py` | L2 double (implemented) | Replaces `base_interface`: MoveBase in its odometry frame (`frame_id`, default `odom`; other frames refused, ADR-007), BaseStatus, records heartbeats; scripted stop offset |
| `centaurus_tests/mocks/mock_arm_server.py` | alias | Re-exports `doubles/mock_arm_server.py` (the spec lists both folders; one implementation only) |
| `centaurus_tests/mocks/mock_base_server.py` | alias | Re-exports `doubles/mock_base_server.py` |
| `centaurus_tests/mocks/fake_odometry.py` | alias | Re-exports `doubles/fake_odometry.py` |
| `centaurus_tests/mocks/fake_trajectory_server.py` | alias | Re-exports `doubles/fake_trajectory_server.py` |
| `centaurus_tests/scenarios/common.py` | scenario infra | `ScenarioConfig` + common command-line options |
| `centaurus_tests/scenarios/test_arm_poses.py` | L3/L4 scenario (stub) | Named poses repeatedly; one 5 s request must be refused (FR-5, SR-3, VR-2) |
| `centaurus_tests/scenarios/test_base_goals.py` | L3/L4 scenario (stub) | Base goals, 10 cm / 5° (FR-4, VR-2) |
| `centaurus_tests/scenarios/test_task.py` | L3/L4 scenario (stub) | Full coordinated task, 8 of 10 within tolerance (FR-7, VR-2) |
| `centaurus_tests/scenarios/test_cancel.py` | L3/L4 scenario (stub) | Cancel → both robots stopped ≤ 1 s, reset required (FR-8, SR-4) |
| `centaurus_tests/scenarios/test_parallel.py` | L3/L4 scenario (stub) | Arm and base commands at the same time, 5× (FR-1) |
| `centaurus_tests/scenarios/test_soak.py` | L3 scenario (stub) | 30 min repeated tasks without crash (NFR-2) |
| `centaurus_tests/sysid/record_profiles.py` | sysid (stub) | S1–S5 command profiles on the twist_mux input, ≤ 0.1 m/s |
| `centaurus_tests/sysid/analyse_steps.py` | sysid (stub) | Fit gain / time constant / dead time per axis |
| `centaurus_tests/sysid/gap_report.py` | sysid (stub) | Sim-vs-real comparison and drift per metre → SD5.3 decision record |
| `centaurus_tests/stations.py` | lab tool logic (implemented) | Stations relative to the loading zone, session frame, turn-drive-turn legs, restart only after operator confirmation (ADR-009) |
| `centaurus_tests/tools/go_to_station.py` | lab tool (ROS adapter, not yet run) | `go_to_station`: MoveBase client that drives a route of stations; Ctrl-C cancels the goal |
| `config/stations.yaml` | lab config | Station poses (session frame), `stations.verified` gate for target real (VR-1) |
| `centaurus_tests/report.py` | tooling (stub) | `ScenarioReport`: CSV + Markdown in `results/<scenario>/`, VR-2 verdict |
| `test/test_doubles.py` | L2 self-tests (active) | Proves every double and the harness work (must stay green) |
| `test/conftest.py` | pytest config | Sets multiprocessing start method `spawn` (flake8 must not fork a process with DDS threads) |
| `test/test_stations.py` | L1 tests (active) | Station parsing, legs, odometry-frame goals, restart after a stop, abort, restart limit |
| `test/test_report.py` | L1 TDD tests (xfail) | Report writer behaviour, written before the implementation |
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
ros2 launch centaurus_bringup centaurus.launch.py target:=sim   # Digital Twin first (VR-1)
ros2 run centaurus_tests test_task --target sim --trials 10
```

## Driving to stations (humans only, ADR-009)

```bash
ros2 launch centaurus_bringup centaurus.launch.py target:=sim   # Digital Twin first (VR-1)
ros2 run centaurus_tests go_to_station --target sim --route test_zone,loading_zone --laps 3
```

Start with the robot on the loading-zone floor marks: that pose is the origin of every station in
`config/stations.yaml`. Each station is reached in straight legs (turn to face it, drive forward,
turn to its heading); there is no path planning, so keep the straight path clear. After any stop
the tool waits; it drives on to the same station, from where the base stopped, only when the
operator types `continue`. `--target real` is refused while `stations.verified` is false.
Base positions come from odometry and drift: for VR-2 trials check the start pose against the
floor marks before every trial.
