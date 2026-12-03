# Requirement verification on R100-0135 — one-run robot verification, 3 Dec 2026

| | |
|---|---|
| **Version** | 3 Dec 2026 |
| **WBS** | SD5.5 (coordinator), SD5.6 (lab tools), SD6 (verification) |
| **Requirements** | FR-2, FR-3, FR-5, FR-7, FR-8, SR-1, SR-3, SR-4, SR-5, SR-6, NFR-2, NFR-3, VR-1 |
| **Robots** | Ridgeback R100-0135 **on the floor** (see Deviation), Kinova Gen3 mounted on the plate |
| **Session** | 3 Dec 2026, 10:04–12:37 laptop time, ENIT LGP lab |
| **People** | operator Melanie Hof, safety person Manuel Rico, checker Jean Gielen (first names recorded by the script, SR-1) |
| **Procedure** | `scripts/session/centaurus.sh verify robot` (`scripts/session/verify_requirements.py`), after `setup` and `start robot` with its e-stop check |
| **Commit** | `fbc289a` in the repository, on the robot (`~/centaurus-fbc289a.tgz`) and on the laptop; checked by the preflight stage |
| **Digital Twin run of the same commit (VR-1)** | 2 Dec 2026, every stage PASS, NFR-3 not applicable in the Digital Twin; `~/centaurus-session-logs/verify_sim_2026-12-02_2054/` on the cloud VM |
| **Raw data** | `~/centaurus-session-logs/verify_real_2026-12-03_1004/` on the lab laptop (1.8 GB: rosbags, ping logs, launch logs, driver journals); goes to the team Drive, not to Git |

## Result

- **Pass:** every stage except one. FR-2, FR-3, FR-5, FR-7, FR-8, SR-1, SR-3, SR-4, SR-6, NFR-2 and NFR-3 are met
  on the robot.
- **Fail:** SR-5 R7a (laptop link cut while the base drives): 7 of 10 trials stopped within 1 s; VR-2 needs 8.
  R7b, R7c and R7d passed. SR-5 is **partly met**: every part of it worked in all 40 trials, but 3 of 10 R7a
  stops took 1.03–1.09 s. The team decided on 3 Dec to report it so, without a code change.
- The clean-up removed the temporary robot sudo rule and left 0 laptop iptables rules.

## Deviation

The Ridgeback stood **on the floor**, not on blocks, during the whole run. Every motion prompt of the script
asked for "Robot on blocks" and was answered `yes`. Nothing went wrong. The technical supervisors approved
the floor run orally (SR-2), and Mourad Benoussaad was present. SR-5 had first been tested with the platform
lifted on 2 Dec, as SR-5 asks. The arm stayed folded in transport during every base move (SR-6), so the
tipping case of MR-3 (arm extended while braking) never occurred. All robot values below (stop times, speeds)
are floor values.

The floor run is mode M4b of `docs/SAFETY.md` version 1.0, which allows it only after all M4b gates of section
10.2 are closed (§8.2). They were not all closed on 3 Dec (status in
[`docs/2026-12-03_lab_procedure_vr2_floor.md`](../2026-12-03_lab_procedure_vr2_floor.md)):

| Gate | Status on 3 Dec | Note |
|---|---|---|
| G1 VBAT stays on when a stop button is pressed | Partly | one press on 26 Nov |
| G2 rotation hard limit ±0.089 rad/s | Met | `angular.z` ±0.089 in [`robot_config/platform_control.yaml`](2026-12-03_requirements_verification_robot/robot_config/platform_control.yaml), read after the run |
| G3 battery power-up checks | Partly | battery 24.3–24.5 V; Anderson record missing |
| G4 Ridgeback stop during an arm motion stops the arm within 1 s | Open | no Ridgeback stop was pressed during an arm motion on 3 Dec |
| G5 connection-loss and cancel tests in M4a | Partly | tested on blocks on 2 Dec; commit `fbc289a` was not run on blocks before the floor run |
| G6 heartbeat timeout | Partly | 0.5 s kept (see V1) |
| G7 tipping analysis (MR-3) | Open | arm folded during every base move |
| G8 bolt torque (MR-4) | Open | |
| G9 cables, strain relief, Kinova box (MR-6) | Open | |
| G10 zone, marks, plate geometry | Partly | |

## Results per stage

| Stage | Requirements | Result | Evidence |
|---|---|---|---|
| preflight | FR-2, SR-1 | **Pass** | same commit on repository, robot and laptop; links and nodes ready; arm in transport |
| access | – | Pass | laptop iptables and robot driver stop and start available |
| sr3_refusal | SR-3 | **Pass** | 10/10 commands above the limits refused; limits on the robot 0.1 m/s, 0.089 rad/s, 8.0 s |
| fr3_unreachable | FR-3 | **Pass** | 10/10 unreachable targets refused without motion |
| fr8_status_rate | FR-8 | **Pass** | TaskStatus 2.00 Hz, longest gap 0.91 s (IDLE) |
| fr8_cancel | FR-8, SR-4 | **Pass** | 10/10 cancels; longest TaskStatus gap while moving 0.507 s |
| fr7_tasks | FR-7, FR-5 | **Pass** | 10/10 tasks completed in order, arrival checked by `arm_interface`; TaskStatus gap on the laptop 0.66 s |
| sr6_interlock | SR-6, FR-5 | **Pass** | MoveBase refused with the arm out of transport; base moved 0.0 cm; arm back to transport |
| sr5_r7a | SR-5 | **Fail** | 7/10; stops 0.94–1.09 s (trials 3, 6, 7: 1.031, 1.025, 1.091 s) |
| sr5_r7b | SR-5 | Pass | 9/10; stops 0.80–1.00 s (trial 1: 1.001 s) |
| sr5_r7c | SR-5 | Pass | 8/10; stops 0.83–1.04 s (trials 4, 5: 1.037, 1.001 s) |
| sr5_r7d | SR-5 | Pass | 10/10; stops 0.39–0.50 s |
| nfr2_soak | NFR-2, NFR-3 | **Pass** | 45/45 tasks in 30.3 min, same PIDs, memory flat (arm 105.0→105.4 MB); pings lost 0 of 9,018 (Kinova) and 0 of 9,110 (robot); longest operator heartbeat gap 0.375 s (timeout 0.5 s) |
| sr3_webapp | SR-3 | **Pass** | Kortex Web App: Cartesian linear speed set to 0.1 m/s on 3 Dec; Cartesian angular 20°/s and joint 50°/s unchanged; arm link 0 % loss after the driver restart |
| estop_end | SR-1, SR-4 | **Pass** | e-stop reached our software, released only with the robot reset |
| cleanup | – | Pass | robot sudo rule removed, 0 laptop iptables rules, robot logs copied |

Every SR-5 trial latched the stop, reported STOP with the reason, started no arm motion and needed the operator's
reset. Only the time to standstill failed. Per trial: `summary.json`.

## Findings

| ID | Finding | Effect, mitigation | Owner |
|---|---|---|---|
| V1 | SR-5 R7a: the stop takes detection 0.50–0.55 s (operator heartbeat timeout 0.5 s) plus 0.41–0.59 s from the first zero command to standstill in the odometry. R7b and R7c sit at the same limit | SR-5 partly met. The platform controller already allows −1.0 m/s² (`robot_config/platform_control.yaml`), about 0.1 s from 0.1 m/s, so the time after the zero command is not the deceleration limit. Decided 3 Dec: report as partly met with this cause. Later: shorten the timeout (the soak saw a 0.375 s gap, T4.2.e a 0.75 s stall) and rerun the Digital Twin and the SR-5 stages | Hof (team decision) |
| V2 | Kortex Web App: the joint accelerations of the Cartesian waypoint trajectory are empty, with "must be a valid number" | Left unchanged; factory value to be found before it is set. Photos with Hof | Hof |
| V3 | `test_task` rows show `passed=False`: no external end-effector measurement was entered (`nan`) | Not a failure of fr7_tasks (tasks completed in order). VR-2 is still not measured as in §6 | Rico (VR-2) |
| V4 | The run was on the floor, not on blocks, before all M4b gates were closed (G4 and G7–G9 open) | Approved orally by the technical supervisors; see Deviation. Close the gates before the next floor session | Hof; gates: Rico, Gielen |

## Files

- [`summary.md`](2026-12-03_requirements_verification_robot/summary.md), [`summary.json`](2026-12-03_requirements_verification_robot/summary.json): the script's report and every trial
- [`soak_test_soak.md`](2026-12-03_requirements_verification_robot/soak_test_soak.md): the 30-min soak
- [`test_cancel_console.log`](2026-12-03_requirements_verification_robot/test_cancel_console.log), [`test_task_console.log`](2026-12-03_requirements_verification_robot/test_task_console.log)
- [`robot_config/`](2026-12-03_requirements_verification_robot/robot_config/): `/etc/clearpath/robot.yaml` and the platform and arm controller configuration, read after the run
- [`speed_peaks.md`](2026-12-03_requirements_verification_robot/speed_peaks.md), [`speed_peaks.py`](2026-12-03_requirements_verification_robot/speed_peaks.py): odometry peaks up to 0.110 m/s explained (start overshoot; commands never above 0.100 m/s, SR-3)
