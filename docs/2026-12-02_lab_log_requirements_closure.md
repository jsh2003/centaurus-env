# Lab log — requirements closure session on R100-0135, 2 Dec 2026

- **What:** the session of `docs/2026-12-01_lab_procedure_requirements_closure.md` (R1–R9) on the robot, on
  blocks, plus the supervisors' demo at 11:00.
- **Who:** operator Melanie Hof on site, with Claude Code on the laptop VM; safety person Manuel Rico; checker
  Jean Gielen (SR-1; names added on 3 Dec by Hof, the same roles as in the run of 3 Dec).
- **Times:** CET (UTC+1). Bag times are converted from the robot clock (UTC).
- **Software:** robot and laptop VM both on main **`d99a328`**, built and deployed at 09:25 (FR-2). The previous
  robot build is in `~/centaurus_ws_backup_20261202_0925`. The laptop session script ran from branch
  `sd5.6-rest-wake-arrival` (`57ca4c3`, PR #68: `rest` / `wake` / arrival check), because #69 was merged
  instead of #68 by mistake. #68's content reached main later through #73. The script change does not touch the
  packages, so the robot code was the same all day.
- **Data:** `~/centaurus-session-logs/robot_lab_2026-12-02/` on the laptop VM (about 1.75 GB, copy checked
  identical to the robot's `~/lab_2026-12-02/`). The small result files are in
  `results/2026-12-02_robot_d99a328/`. List under [Data](#data).

## Result per requirement

| Req | Step | Result 2 Dec | Verdict |
|---|---|---|---|
| FR-2 | R1 | Same commit `d99a328` on robot and laptop VM | **Pass** |
| FR-1, FR-7 | R4, R6, R7 | The 11:00 demo was not logged. Two complete `ExecuteTask` runs started from the laptop, both R7d attempts where the kill did not happen (15:32, 15:42): ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE. 18 more were started from the laptop and cancelled or cut on purpose (R6, R7). | **Partial** (two complete tasks in the bags) |
| FR-8 | R3, R6 | Status 1.90–2.14 Hz in IDLE. Cancel 10/10, `status_stop_s` 0.05–0.31 s, STOP + reset required + new goal refused + reset to IDLE in every trial. | **Pass** |
| SR-3 | R2, R9 | 5 s arm request refused (`duration 5.0 s < minimum 8.0 s (SR-3)`). Limits on the robot 0.1 m/s, 0.089 rad/s, 8.0 s. Measured base speed up to 0.108 m/s (raw and filtered odometry, on blocks): **to check** whether the commands stayed ≤ 0.1. R9 (Web App) not done. | **Partial** |
| SR-5 | R7 | R7a 1/2, R7b 1/2 and no latch, R7c 1/1 measured, R7d 2/2. Details below. | **Not met** (R7a, R7b) |
| NFR-2 | R5 | Both 30 min soaks stopped after 0.6 and 1.2 min on a Kinova fault. No node crashed, memory unchanged. | **Not met** (hardware) |
| NFR-3 | R5, R7a | No link drop during the soaks. Operator heartbeat gaps up to 0.75 s while connected (R7a bag). | **Open** |
| — | R8 | The arm ended the day in transport (after R7b). `rest` / pre-park was tested in the morning. | done |

## Timeline

| Time | Event |
|---|---|
| 09:20 | Robot on. `clearpath-robot` and `clearpath-manipulators` active, Kinova 0 % loss, 203 GB free. |
| 09:25 | Deploy of main `d99a328` on robot and laptop VM. The heartbeat window left from 1 Dec was stopped first, because it blocked the deploy. |
| 09:32 | `start robot` done (e-stop check, reset). **The arm was found in a park-like pose:** J1 −1.1, J2 −83.9, J3 177.9, J4 +101.0, J5 0, J6 −95.5, J7 90, with the wrist 1.6 cm above the plate in the model (finding 1). |
| 09:40–09:50 | Manual exit with Manuel's go-ahead: `MoveArm` J2 → 0 (15 s), J4 → −93.4 (20 s), then `run robot arm transport`. Arm exactly in transport. |
| 09:52–09:59 | `run robot rest` (transport → pre-park, two steps) and `run robot wake` (back): **both work on the robot**, `arrived` after every step. |
| 10:00 | Session bag `morning/session` and ping logs started. **R2** pass. **R3** 4 min. |
| 10:04–10:26 | **R6** `test cancel 10`: 10/10. |
| 11:00 | Demo for the technical supervisors (not logged here). |
| 13:23 | Robot on again. **Kinova 10 % loss** at start-up, arm controllers not activated (13:32), still 17.5 % with the driver stopped (finding 3). |
| 13:49–13:52 | Arm in rest on the pad, then: e-stop, `clearpath-robot` stopped, Kinova power cycle → 0 % without driver, `clearpath-robot` started → 0 %, both controllers active. |
| 13:53–14:05 | PR #73 written (merged later that day): `start robot` waits for the bringup; Kinova recovery; systemd drop-in (not installed yet). `wake` to transport. |
| 14:05–14:08 | Soak rehearsal on the robot: **4/4** tasks in 2.6 min, estimate error 0.1–0.2 mm. |
| 14:10 | **Soak 1** stopped after 0.6 min: arm stuck on the 8 s return to transport, red LED (finding 4). Driver restart cleared it; arm to transport. |
| 14:16 | **Soak 2** stopped after 1.2 min: arm stopped during ARM_REACH with green LED and then ignored goals (finding 5). |
| 14:26–14:57 | Recovery. Driver restart did not help (F12). Kinova power cycle with the driver still running → 15 % loss; again with everything stopped → 0 %. The unsupported arm collapsed to the technician park (finding 6); exit `park exit a`, `park exit b`, `arm transport`, reset. |
| 15:01 | SR-5 bag started. |
| 15:08, 15:14 | **R7a** trials 1 and 2. |
| 15:20, 15:26 | **R7c** trials 1 and 2. |
| 15:32 | R7d attempt: the `pkill` typed in a robot terminal had no effect; the task ran to DONE (finding 10). |
| 15:42 | R7d attempt with the helper script: the helper had timed out just before BASE_MOVE. |
| 15:47, 15:52 | **R7d** trials 1 and 2 (helper `r7d_watch.py`). |
| 15:57 | Stop for the day: data copied and checked, `rest` → pre-park. The robot was **not** switched off. |
| 17:41 | Conflict of PR #71 resolved (merge of main). |
| 17:45–17:52 | `stop robot` / `start robot` (base_interface was gone since R7d), `wake`, reset. |
| 17:55, 18:02 | **R7b** trials 1 and 2 (helper `r7b_watch.py`), with a driver restart after each; 0 % loss and both controllers active after both restarts. |
| 18:08 | PR #70 and #68 closed: their content was already on main (#72, #73). |

## R2, R3, R6

- **R2 (SR-3):** `MoveArm` transport with `duration_s` 5.0 was refused with `duration 5.0 s < minimum 8.0 s
  (SR-3)`. Nothing moved (the arm was already in transport). Limits read back on the robot: 0.1 m/s, 0.089
  rad/s, 8.0 s.
- **R3 (FR-8):** `/centaurus/task_status` 1.90–2.14 Hz over 4 min (mean 2.00 Hz, longest gap 0.62 s), in IDLE only.
  Log: `task_status_hz_2026-12-02.log`.
- **R6 (FR-8, SR-4):** `test_cancel` 10 trials to (1.3, 0.2, 0.6), cancel in BASE_MOVE (odd) and ARM_REACH
  (even). All 10 passed. `status_stop_s` 0.05–0.26 s in BASE_MOVE and 0.07–0.31 s in ARM_REACH. Every trial:
  STOP, `reset_required`, new goal refused, reset → IDLE. Result:
  `results/2026-12-02_robot_d99a328/test_cancel/`. The physical stop (odometry) is in bag `morning/session`; it
  was not analysed yet.

## R5 — soak (NFR-2, NFR-3)

| Run | Start | Length | Tasks | End |
|---|---|---|---|---|
| Rehearsal | 14:05 | 2.6 min | 4/4, 24.8–25.9 s each, estimate error ≤ 0.2 mm | complete |
| Soak 1 | 14:10:00 | 0.6 min | task 1 success, but **estimate error 0.38 m, axis 6.1°** | return to start refused: `arm not in transport posture (SR-6)` |
| Soak 2 | 14:16:36 | 1.2 min | task 1 OK; task 2 "success" with **estimate error 0.37 m, axis 55°** | same refusal |

Targets: (1.2, 0, 0.6) tool down and (1.3, 0, 0.8) tool forward, alternating. All three nodes kept their PIDs;
memory 103.8–105.5 MB (arm), 87.2–88.4 (base), 87.6–89.1 (task), with no growth. The software stopped correctly
both times (SR-6). **NFR-2 could not be shown, because the Kinova stopped working, not because the software
crashed.** `task_passed False` on blocks is expected (no external measurement, VR-2 is not measured).

## R7 — SR-5 while the base drives

Loss time:

- R7a: the last operator heartbeat;
- R7b: the last arm joint state;
- R7c: the last `task_server` heartbeat;
- R7d: the kill.

"Still" means the first odometry sample with |v| < 0.005 m/s that stays below it. The two values in each range
come from raw and from filtered odometry.

| Case | Trial | Loss (CET) | Software reaction | Base still | Task end | ≤ 1 s |
|---|---|---|---|---|---|---|
| R7a laptop link | 1 | 15:08:03.04 | STOP +0.52 s (`operator heartbeat lost for 0.5 s`) | +0.91–0.96 s | STOP, reset required | pass |
| | 2 | ~15:14 | STOP +0.58 s | **+1.02–1.07 s** | STOP, reset required | **fail** |
| R7b Kinova link | 1 | 17:55:31.39 | ArmStatus gone +0.29 s; zero command +0.85 s | **+1.16 s** | **FAILED → IDLE, no reset** | **fail** |
| | 2 | 18:02:24.14 | ArmStatus gone +0.23 s; zero command +0.75 s | +0.96–0.97 s | **FAILED → IDLE, no reset** | pass (time) |
| R7c `task_server` killed | 1 | 15:20:33.41 | watchdog `heartbeat stale: 0.54 s > 0.50 s` +0.50 s | +0.84–0.89 s | watchdog latched until reset | pass |
| | 2 | ~15:26 | watchdog +0.54 s, latched | **not recorded** (finding 11) | latched | — |
| R7d `base_interface` killed | 1 | 15:47:25.67 | last command was non-zero; nobody published after it | +0.43–0.48 s | STOP +0.95 s (BaseStatus stale) | pass |
| | 2 | ~15:52 | same | +0.49–0.54 s | STOP +0.95 s | pass |

No arm goal was sent in any case. Peak speed before the loss was 0.10–0.108 m/s.

- **R7d answers the open question of CLAUDE.md §8:** in the Digital Twin a stale command did not stop the base.
  On R100-0135 the base stops by itself within 0.54 s when commands stop: the twist_mux input timeout and the wheel
  controller `reference_timeout` work on the real robot.
- **R7a:** the chain is 0.5 s timeout + up to 0.1 s check period + about 0.45 s run-out, so it lands on 1 s.
- **R7b:** the chain is 0.3 s (`arm.joint_state_timeout_s`) + 0.5 s (`base.arm_status_timeout_s`) + about 0.25 s
  run-out, which is also about 1 s. In addition, `base_interface` aborts the move and `task_server` treats this
  as an ordinary failed step: `FAILED` with `base move failed: ArmStatus stale: 0.51 s > 0.50 s (arm link lost,
  SR-5)`, then IDLE **without** `reset_required`. SR-5 asks for a stop that needs an operator reset, as in R7a,
  R7c and R7d.

## Findings

1. **Arm found collapsed in the morning.** J1, J3, J5 and J7 were exactly at their transport values; only the
   gravity joints J2, J4 and J6 had moved. It was most likely powered off in transport without the pad and fell
   back onto the plate. The guard classed it "other" (the park rule wants J6 > 60) but refused every command
   through the path check (`wrist 0.016 m above the plate`). The manual exit worked. Check the wrist and the
   cables for damage.
2. **Session script `classify` uses 15°** (`NEAR_DEG`) and called the stalled pose of soak 1 (J2 −7.6, J4
   −129.5) "transport". `arm_interface` uses about 3° and was right. The arrival check of #68 uses 2°; `classify`
   should be tightened to match.
3. **Kinova packet loss after start-up** (also 23 and 30 Nov): 10–17.5 % to 192.168.131.40 with the driver
   stopped, while another device on the same switch had 0 %. Only a Kinova power cycle with **every** driver
   stopped cleared it. **Confirmed at 14:48:** a power cycle with `clearpath-manipulators` still running gave
   15 % loss, and the same with everything stopped gave 0 %. The Kinova is on VBAT since 25 Nov, so it boots with
   the Ridgeback and the driver connects too early. PR #73 adds a systemd drop-in that waits for the Kortex port.
   It is **not installed yet**; verify it at the next boot. The two driver restarts of R7b (arm already booted)
   gave 0 % loss both times.
4. **Soak 1, red LED (F11):** the 8 s return to transport (the minimum of SR-3; operator commands use 10 s) was
   reported "Goal reached, success!" at 14:10:45, but the arm stopped half-way. A driver restart cleared the
   fault. Task 1 before it had already ended 0.38 m off in the software's own estimate, yet reported success.
5. **Soak 2, green LED, goals ignored (F12):** reach goal received 14:17:42.3, arm stopped abruptly at 14:17:44.6,
   controller "success" at 14:17:52.3. The 8 s goal back to transport was then ignored, also reported as success.
   The estimate error was 0.37 m and 55°, yet the task was still reported as DONE (**F1**). Battery 24.3–24.5 V,
   24.42–24.48 V around the fault, no dip (bag `soak/power`). The motion before the stop (J1 +21°, J6 almost
   still) does not match any of seven IK solutions for this goal (J6 about 90°, J1 near 0). **The goal
   `arm_interface` really sent is not logged**, and ROS does not see the Kinova state. Both are needed to explain
   this. A driver restart did not help; a power cycle did.
6. **The unpowered arm falls to the technician park** (J1 −2.5, J2 −80.6, J4 +93.2, J6 +95.4) unless it rests
   on the pad. It happened twice today. Always `rest` and put the pad in place before a power cycle.
7. **Scenario return uses 8 s.** Both soak faults came after 8 s arm moves or during the reach. Consider 10 s or
   more for the return in `test_soak` on the robot.
8. **Operator heartbeat gaps up to 0.75 s with the link up** (six above 0.5 s in about 5 min, R7a bag), with the
   timeout at 0.5 s. Shortening the timeout gives false STOPs; lengthening it breaks the 1 s. The gaps
   themselves must shrink (laptop VM load, Wi-Fi). Owner decision for SR-5 / NFR-3.
9. **`ros2 action send_goal` ignores Ctrl+C after the link is lost** (R7a). It was killed by PID. The session
   script should put a timeout on the task command.
10. **A `pkill` typed in the operator's SSH terminal on the robot did not stop `base_interface`.** The cause is
    unknown: the same pattern finds the process when run over a fresh SSH command. R7d and R7b used helper
    scripts that act 4 s after BASE_MOVE (`r7d_watch.py`, `r7b_watch.py`; the latter uses `sudo -n` after the
    operator's `sudo -v`).
11. **`stop robot` also ends a bag that runs inside the `centaurus` tmux session**, so the stop time of R7c trial
    2 was lost. From then on the bag ran in its own tmux session `labbag`.
12. **R7b: arm link loss does not latch** (see R7). Proposal: make `task_server` treat "arm link lost" as an SR-5
    stop (STOP + `reset_required`), and lower `base.arm_status_timeout_s` to 0.3 s. Both need a Digital Twin run
    first (VR-1).
13. **SR-3 speed:** odometry showed 0.10–0.108 m/s (raw and filtered) on blocks. Check in the bags
    whether `platform/cmd_vel` stayed ≤ 0.1 m/s, which would make this run-out or measurement noise.

## Not done

- R9 (Kortex Web App speed limits, SR-3).
- R4 as a logged demo task (the 11:00 demo was not recorded).
- Physical stop times of R6 from `morning/session`.
- Installing the systemd drop-in of #73 and checking it over a reboot.
- The laptop checkout `~/centaurus-env` is still on `sd5.6-rest-wake-arrival`; switch it to main.

## State at the end of the session (18:10)

The robot is on. Arm in transport, task IDLE, base still, no e-stop, no watchdog trip. Kinova 0 % loss, both arm
controllers active. Robot code `d99a328`.

## Data

On the laptop VM, `~/centaurus-session-logs/robot_lab_2026-12-02/`:

| Path | Content |
|---|---|
| `morning/session` (122 MB), `morning/ping_kinova.log` | Bag 10:00–10:50 (R3, R6) and the Kinova ping |
| `soak/rehearsal`, `run30`, `run30b`, `*.log` | Soak results and console logs |
| `soak/session` (68 MB), `soak/power` (74 MB) | Soak bags; `power` has the battery voltage and the 1000 Hz arm joint states |
| `soak/ping_kinova.log` | Kinova ping 14:05–14:34; all 320 losses fall in 14:29–14:34 (recovery), none during the soaks |
| `sr5/sr5`, `sr5_b` … `sr5_h` | R7a, R7c, R7d bags (`bag*.log` per bag) |
| `sr5/r7b_1`, `sr5/r7b_2` | R7b bags (include `/centaurus/base/status`) |
| `sr5/r7d_watch*.log`, `r7b_watch.py`, `r7b_stop.py` | Helper logs and scripts |
| `journal/` | The 7 launch logs of the day and the journals of `clearpath-robot` and `clearpath-manipulators` |
| `laptop_results/test_cancel` | R6 result |
| `task_status_hz_2026-12-02.log` | R3 |
| `ping_robot_2026-12-02.log` | Laptop → robot ping 10:00–16:01 (includes the R7a cable pulls; not analysed) |
