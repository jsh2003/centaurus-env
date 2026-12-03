# FR-1 individual commands on the mounted R100-0135 — 5 trials, 26 Nov 2026

| | |
|---|---|
| **Version** | 26 Nov 2026 |
| **WBS** | SD4.4 (common-environment check, FR-1 evidence), D7 (mounted robot) |
| **Requirements** | FR-1, FR-4, FR-5, SR-3, SR-4, SR-6 |
| **Robots** | Ridgeback R100-0135 on blocks (mode M4a), Kinova Gen3 mounted on the plate, powered from the Ridgeback VBAT port |
| **Session** | 26 Nov 2026, 10:41–12:15 UTC, ENIT LGP lab |
| **People** | Manuel Rico (test owner, safety owner, operator), Jean Gielen (Ridgeback e-stop), checker Melanie Hof (SR-1; checker added on 3 Dec by Hof) |
| **Full report** | [`2026-11-26_fr1_mounted_individual_trials.pdf`](2026-11-26_fr1_mounted_individual_trials.pdf) (11 pages) |
| **Command log** | [`2026-11-26_fr1_mounted_individual_trials_robot.log`](2026-11-26_fr1_mounted_individual_trials_robot.log) (`~/fr1_individual_2026-11-26.log` on the robot) |
| **Drive** | `D4-ROS2 MIGRATION`: same PDF and log |
| **Repository read** | main `92c8fc2` (25 Nov 2026); software on the robot `5b8cb26` + `d7-first-combined-motion` bringup files (`centaurus-5b8cb26-d7.tgz`) |

## Purpose

Record FR-1 evidence on the mounted robot: the Ridgeback onboard computer commands both robots, five times
in a row, without a node crash. Spec V1.4 O-2 defines the simultaneous trials "on the physical robots standing
apart"; with the arm on the plate, arm motion while the base drives would break SR-6, and the extended
guidelines v1.0 forbid CLI motion on the mounted robot. Each robot was therefore commanded on its own, through
the motion layers of the coordination software (`/centaurus/arm/move_arm`, `/centaurus/base/move_base`).
This does **not** replace Test #6 6.5 (23 Nov, robots apart, "Pass (reported)").

SR-2: Rico reports the extended Operation & Safety Guidelines v1.0 approved by the supervisors; `docs/SAFETY.md`
section 0 on main is still unsigned.

## Result: Pass with observations, 5 of 5 trials

Each trial: `MoveArm home` (10 s) → `MoveArm transport` (10 s) → `MoveBase` 0.30 m along the heading
(alternately forward and back) → status check.

| Trial | Arm → home (start UTC; end effector x / z, m) | Arm → transport (x / z, m) | Base (driven; stop error) | Result |
|---|---|---|---|---|
| 1 | 11:56:43; 0.457 / 0.434 | 0.134 / 0.338 | fwd 0.200 m; 0.0996 m / 0.01° | Pass |
| 2 | 12:00:54; 0.457 / 0.434 | 0.134 / 0.338 | back 0.200 m; 0.0999 m / 0.01° | Pass |
| 3 | 12:03:13; 0.456 / 0.416, tool axis 5.9° off at result time | 0.134 / 0.338 | fwd 0.201 m; 0.0989 m / 0.01° | Pass, observation |
| 4 | 12:05:22; 0.457 / 0.434 (joints = home within 6·10⁻⁵ rad) | 0.134 / 0.338 | back 0.203 m; 0.0975 m / 0.03° | Pass |
| 5 | 12:07:59; 0.457 / 0.434 (joints = home within 6·10⁻⁵ rad) | 0.134 / 0.338 | fwd 0.202 m; 0.0983 m / 0.04° | Pass |

- 10 of 10 MoveArm and 5 of 5 MoveBase goals SUCCEEDED, no refusal. The log counts 19 SUCCEEDED and
  1 ABORTED (the SR-6 refusal of the aborted first attempt).
- `arm_interface`, `base_interface`, `task_server` kept PIDs 10978–10980 from 10:53 to 12:09 UTC (1 h 16 min).
- Kinova ping from the robot 100/100, 0 % loss, before the session and after the recovery.
- Ridgeback e-stop check: pass (estop true, base watchdog latched, cleared only by `/centaurus/reset`).
- MoveBase stops at the 10 cm internal criterion (FR-4), so 0.20 of the 0.30 m were driven; odometry still
  changed by 0.7–1.5 cm after each result (on blocks).

## First attempt aborted (11:09–11:53 UTC)

The Ridgeback e-stop was pressed during the first `MoveArm home` (meant as the e-stop check). The arm stopped
part-way and held its pose (J2 7.9°, J4 −132.9°, J6 12.0°), stayed powered, and the Kinova went to
**'Joint Fault'** (red LED; Web App: only Arm > General 'Joint Fault' = Error, all actuators Normal, 'Arm in
fault'). The trajectory controller still logged 'Goal reached, success!' for that goal and for the following
`transport` goal, during which the arm did not move. The base was refused: 'arm not in transport posture (SR-6)'.
With the arm at rest, the same e-stop caused no fault (session close).

Recovery used: `sudo systemctl stop clearpath-manipulators` → laptop on the Ridgeback service port
(192.168.131.10/24), Kortex Web App `http://192.168.131.40`, record and clear the fault, no motion → laptop back
on a router LAN port → `sudo systemctl start clearpath-manipulators` → ping 0 %, controllers `active` →
`MoveArm transport` by ROS.

## Findings

| # | Finding | Owner, action |
|---|---|---|
| F1 | The arm reports success without checking where the arm is: the controller declares 'Goal reached' at the end of the trajectory time and `arm_interface` passes it on (FR-5). Seen twice with the Kinova in fault, and in trial 3 (1.7 cm / 5.9° off at result time) | Lartey: compare the measured joints with the target after the controller result, or set goal tolerances. Until then the operator checks `end_effector_pose` in every MoveArm result |
| F2 | The SR-6 interlock works on the measured joints | none |
| F3 | A Ridgeback e-stop during an arm move leaves the Kinova in 'Joint Fault' (arm powered, holding); cleared only in the Web App with the driver stopped. Evidence for v1.0 gate G1 (VBAT kept) | Rico: recovery into `docs/SAFETY.md` OPEN-3 and the v1.0 procedure; e-stop check only with the robot at rest; measure the stop time (G4) in M4a |
| F4 | First complete `home` move recorded on the mounted arm (the 24 Nov lab session moved nothing) | Hof, Lartey: note it at `named_poses_verified` in `real.yaml` |
| F5 | MoveBase drives 0.20 of a 0.30 m goal (10 cm stop criterion) and coasts 0.7–1.5 cm after the result | Lartey, Hof: SD5.3 decision record |
| F6 | Controller manager overruns about once per second at 1 kHz (write time 0.9–1.35 ms); two 'ArmStatus silent' gaps of 0.33–0.34 s | Hof: known since 19 Nov, no effect today |
| F7 | Rico's laptop VM has no `~/centaurus_lab_ws` (no `operator_heartbeat`, no VM terminals); after the Web App the laptop cable went to the wrong router port; the robot's own CLI needed about a minute to see our topics | Rico: add to `docs/ROBOT_LAB_GUIDE.md` |
| F8 | A keyboard teleop on the VM publishes 0.10 rad/s to `/r100_0135/cmd_vel` (above 0.089 rad/s with the arm mounted) and does not check SR-6 | Rico: keep it closed in M3/M4; find its owner |

## Deviations

| # | Deviation | Effect |
|---|---|---|
| D1 | E-stop check done at 11:11–11:12, after the first motions | All five counted trials ran after a passed e-stop check |
| D2 | Commands typed in an SSH session on the robot, not on the laptop VM; `operator_heartbeat` not running | MoveArm and MoveBase do not go through `task_server` |
| D3 | FR-1 simultaneity not tested (arm mounted, SR-6) | Test #6 6.5 (reported) remains the only simultaneous evidence |
| D4 | Kortex Web App used to read and clear the fault | Driver stopped, no motion from the Web App |

## Open

- [ ] F1 fix in `arm_interface` (Lartey)
- [ ] F3 recovery in `docs/SAFETY.md` OPEN-3 and the v1.0 procedure (Rico)
