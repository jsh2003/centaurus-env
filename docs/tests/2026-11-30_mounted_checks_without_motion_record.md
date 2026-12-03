# Mounted R100-0135, no motion — SR-4, SR-5, SR-6 checks, 30 Nov 2026

| | |
|---|---|
| **Version** | 3 Dec 2026 (record of the session of 30 Nov 2026) |
| **WBS** | SD8.3 input (T8.3.a); evidence for SD5.5 (SR-5 software-failure stop) and D7 |
| **Requirements** | SR-4, SR-5, SR-6, FR-1 (RViz shadow), NFR-3 (links) |
| **Robots** | Ridgeback R100-0135 with the Kinova Gen3 mounted on the plate, arm powered from the Ridgeback VBAT port; arm in the technician park pose all session |
| **Motion** | None. No arm or base motion was planned or sent; the one base command was refused by the software (SR-6 check) |
| **Session** | 30 Nov 2026, 08:35–09:13 UTC (robot clock), ENIT LGP lab |
| **People** | Manuel Rico (operator, test owner, safety owner), safety person at the e-stop Jean Gielen, checker Melanie Hof (SR-1; names added on 3 Dec by Hof) |
| **Procedure** | Fast lab runbook (Claude Doc, team), first full run; helper file `~/centaurus_helpers.sh` on the robot |
| **Software on the robot** | Archive `centaurus-5b8cb26-d7` (commit `5b8cb26` plus the bringup files of `d7-first-combined-motion`), the robot's build until 2 Dec; launched in tmux session `centaurus` |
| **Evidence** | Command output pasted during the session (chat transcript). No log file was saved on the robot or the VM |

## Purpose

First run of the fast runbook from power-on to the software checks, and three safety checks that need no
motion: the e-stop latch with the operator reset (SR-4), the platform interlock on the arm posture (SR-6) and
the stop after a software failure (SR-5, the "software failure" case of Specification V1.4). The arm stayed in
the park pose because the park steps had not run in the Digital Twin yet (they did on 30 Nov, PR #61, and on
the robot on 1 Dec, PR #64).

## Results

| # | Check (time UTC) | Result | Key data |
|---|---|---|---|
| 1 | Network, VM to router and robot | Pass (reported) | 0 % loss; output not pasted |
| 2 | Helper file on the robot | Pass | 12 functions, `bash -n` clean |
| 3 | No old processes (08:35:48) | Pass | |
| 4 | Preflight (08:35:48) | **Fail**, fixed | Robot to Kinova 9 % loss (91/100); only `joint_state_broadcaster`, unconfigured; no arm joint states |
| 4a | Fix | Pass | Ridgeback e-stop pressed, `sudo systemctl stop clearpath-robot`, Kinova switched off and on, ping 100/100 at 0 % loss, `sudo systemctl start clearpath-robot` |
| 4b | Preflight again (08:44:55) | Pass | 0 % loss (RTT 0.15/0.21/0.42 ms); `arm_0_joint_trajectory_controller` and `joint_state_broadcaster` active; all 7 joints in park |
| 5 | Arm pose rule | No ROS arm command | Park pose, J3 on the −180° side |
| 6 | Launch (08:47:01) | Pass | 3 nodes; `base_interface` 25 Hz, 0.1 m/s, 0.089 rad/s; `arm_interface` path check off; ArmStatus silent for the first 0.5 s, then published |
| 7 | E-stop latch and operator reset, SR-4 (08:49–08:51) | **Pass** | With the e-stop still active from the restart: BaseStatus `estop` and `watchdog_tripped` true. After release, robot reset button and `/centaurus/reset`: "reset: IDLE", both flags false |
| 8 | Platform interlock, SR-6 (08:54:30) | **Pass** | `MoveBase` 0.3 m forward accepted, then aborted: "arm not in transport posture (SR-6)"; pose unchanged; watchdog not tripped |
| 9 | Continuous joints, read-only (~08:57) | Information | J1, J3, J5, J7 continuous, J2, J4, J6 revolute in the robot description; the Jazzy trajectory controller wraps continuous joints itself (no parameter) |
| 10 | RViz shadow, static (~09:00) | Pass | Rico's VM: global status OK, arm drawn in park as on the robot, 6 fps; `tf_shadow_relay` did not crash |
| 11 | Software failure, SR-5 (09:05–09:13) | **Pass, with finding F1** | See below |

### Check 11: stop after a software failure (SR-5)

1. 09:05:18 baseline: `watchdog_tripped` false, `estop` false.
2. 09:05:24.682 `kill -9` of `task_server`; the launch reported "process has died, exit code -9".
3. 09:05:26.720: `arm_interface` and `base_interface` still running; `watchdog_tripped` **true**, base pose
   unchanged, ArmStatus still published.
4. Trip time: **not measurable**, because `base_interface` writes no log line at a trip. Bound from the check:
   at most 2.04 s. Expected from `config/common.yaml` (base heartbeat timeout 0.5 s, control rate 25 Hz):
   about 0.54 s after the last heartbeat.
5. ~09:07:36 `/centaurus/base/reset` refused: "heartbeat stale: 131.68 s > 0.50 s" (correct: the source of the
   heartbeat is gone).
6. `/centaurus/reset` gave no answer (expected, its server was killed; the name still showed in
   `ros2 service list` from the daemon cache).
7. `task_server` restarted alone with the same parameter files. 09:12:34 the watchdog was **still tripped** with
   the heartbeat back (latch holds); 09:12:42 `/centaurus/reset` → "reset: IDLE"; 09:12:43 flags false.

SR-5 behaviour (stop, latch, operator restart) is shown at rest. The 1 s limit is not evidenced here; the stop
times while the base drives were measured from bags on 2 Dec (`docs/2026-12-02_lab_log_requirements_closure.md`, R7).

## Findings

| ID | Finding | Owner | Status 3 Dec |
|---|---|---|---|
| F1 | `base_interface` does not log a watchdog trip (time and cause); the 1 s limit cannot be shown from the log | Lartey | Stop times now measured from bags (`scripts/session/verify_bag.py`, PR #76) |
| F2 | First preflight after power-up: 9 % loss to the Kinova and no arm controller. Fixed by stop, power cycle, start | Hof | Recovery automated in `start robot` (#73) |
| F3 | `/centaurus/reset` answered IDLE with no `operator_heartbeat` running; operator-link check applies only during a task? | Lartey, Hof | PR #76: `base_interface` watches the operator heartbeat while driving |
| F4 | A killed node's service still appears in `ros2 service list` (daemon cache) | — | Troubleshooting entry |
| F5 | ArmStatus not published for the first 0.5 s after the launch | Lartey | Open, low |

## Not covered

Stop time while the base drives, an arm goal discarded mid-move, loss of the Kinova link, loss of the
workstation link, and a fresh e-stop press with the software running. These were run on blocks on 2 Dec (R6, R7).

## Deviations from the procedure

- Outputs were pasted in the chat but not saved as a file.
- People present and the e-stop person were not recorded in the session; added on 3 Dec by Hof (see People).
- The runbook journal step after the restart (4a) was skipped.

## Sources

- Session notes of 30 Nov 2026 (times from the robot clock).
- `packages/centaurus_bringup/config/common.yaml` (timeouts), main `92c8fc2` (25 Nov 2026).
- Extended Operation & Safety Guidelines v1.0 (team Drive, `05_Documentation/D7`).
