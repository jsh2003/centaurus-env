# Mounted R100-0135 on blocks — deploy, R1, R2 and one task (demo time), 2 Dec 2026, 10:42–11:05 CET

| | |
|---|---|
| **Version** | 3 Dec 2026 |
| **WBS** | D7 (mounted robot), SD8.3 input (T8.3.a) |
| **Requirements** | FR-2, SR-3, FR-7, FR-5 |
| **Robots** | Ridgeback R100-0135 on blocks (mode M4a), Kinova Gen3 mounted, powered from the Ridgeback VBAT port |
| **Session** | 2 Dec 2026, 10:42–11:05 CET (09:42–10:05 UTC), ENIT LGP lab; the part of the day that is not in `docs/2026-12-02_lab_log_requirements_closure.md` |
| **People** | Manuel Rico (operator, safety owner), safety person Jean Gielen, checker Melanie Hof (SR-1; names added on 3 Dec by Hof) |
| **Procedure** | `docs/2026-12-01_lab_procedure_requirements_closure.md` (main `ca2114e`), steps R1, R2, R4; session script `scripts/session/centaurus.sh`, mode `robot` |
| **Laptop** | Lab VM `eps@eps-VirtualBox`, 192.168.4.196 |
| **Evidence** | Command output pasted during the session (chat transcript). Bag `~/lab_2026-12-02/session` on the robot: not confirmed that it ran |

## Purpose

Rico's part of the requirements closure session on 2 Dec: deploy main to robot and laptop with the session
script, repeat R1 (start-up, same software) and R2 (SR-3 refusal and limits), then one coordinated task (R4),
which was the task shown around the supervisors' demo at 11:00.

## Set-up

- The laptop repository was on `acdfb0d` (24 Nov); `git pull` brought it to `ca2114e`. New on the laptop: SSH
  key `~/.ssh/id_ed25519` copied to `robot@192.168.4.2`, `tmux` installed.
- On the robot `~/centaurus_ws` held `d99a328`, and our three nodes were running in tmux `centaurus` (task IDLE,
  base still). They were stopped with `stop robot`.
- `setup robot` deployed `ca2114e` to the robot (35 s) and to the laptop `~/centaurus_lab_ws` (52 s) at about
  10:52 CET. Robot backup: `~/centaurus_ws_backup_20261202_1052`. `d99a328` → `ca2114e` changes three
  documentation files only: no change in `packages/` or `scripts/`, so the robot code is the code that ran in the
  Digital Twin on `47ce735` (`results/2026-12-01_sim_47ce735/`).

## Results

| Step | Result | Key data |
|---|---|---|
| R1 start-up, same software (FR-2) | **Pass** | Commit `ca2114e` on robot and laptop; preflight 0 % loss, 2 of 2 arm controllers active, arm exactly in transport; software ready, laptop heartbeat running; e-stop check true → false, reset → IDLE; base odometry (2.951, −1.861) |
| R2.1 arm refusal (SR-3) | **Pass** | `MoveArm` 5 s → ABORTED "duration 5.0 s < minimum 8.0 s (SR-3)", no motion |
| R2.2 limits read back (SR-3) | **Pass** | 8.0 s, 0.1 m/s, 0.089 rad/s |
| R2.3 commanded speeds from the bag | Open | Bag not confirmed |
| R3 status rate | Not reported | |
| R4 `task 1.2 0 0.6` (~11:03 CET, FR-7) | **Fail** | States ARM_TRANSPORT (≈ 10 s) → BASE_MOVE (≈ 4–5 s, odometry +0.40 m on blocks) → ARM_REACH (≈ 10 s). Result `success: true` but `position_error_m` 0.379 and `orientation_error_deg` 4.8. Kinova LED **red** with no e-stop pressed (F11, third time). Joints at the stop 0, −6.9, 180, −128.8, 0, −53.3, 79.9 (from transport 0, −20, 180, −144, 0, −50, 90): the arm stopped part way. F1 again: controller, `arm_interface` and `task_server` all reported success |

The arm stopped in the same zone as on 1 Dec at 16:07 UTC (J2 about 0°, J4 about −130°).

## Recovery and deviations

- Stop rule §6 of the procedure triggered. Rico chose a driver restart without the Kortex Web App (option B), so
  the Kinova fault text was **not** read. The restart output was not pasted.
- `run robot arm transport` from pose "other" (path checked): joints exactly back in transport,
  `in_transport_posture: true`.
- Rico then chose to continue with R7 only; R7 was not run in this part. A stations route on the robot was
  refused (tool not deployed, no Digital Twin run, arm fault the same morning). The part ended here.

## Findings

| ID | Finding | Owner |
|---|---|---|
| F11 | Kinova fault in the reach with no e-stop, third occurrence, same joint zone | Hof, Lartey |
| F1 | Task DONE with `success: true` although the arm stopped 0.38 m short | Lartey (fixed in PR #76: arrival check within 2°) |
| P1 | Procedure R1: `ssh robot@192.168.4.2 cat ~/centaurus_ws/.centaurus_commit` without quotes expands `~` on the laptop; quote it | Hof |
| P2 | `stop robot` never prints "no CENTAURUS process left": `pgrep … \| cut … \|\| echo` takes the exit status of `cut` | Hof |
| P3 | `status robot` / `stop robot` end at the ROS status step when `~/centaurus_lab_ws` is not built yet (first run) | Hof |

## Note for the lab log of 2 Dec

`docs/2026-12-02_lab_log_requirements_closure.md` says robot and laptop ran `d99a328` all day and that the
11:00 demo was not logged. This part deployed `ca2114e` at 10:52 CET (packages identical, documentation only),
and R4 above is the task of that time. The log and this record should be reconciled by their authors (Hof, Rico):
which commit ran in the afternoon, and whether the afternoon results folder name stays `d99a328`.

Decided 3 Dec (Hof): the records and the verification report name `d99a328` for 2 Dec, and the afternoon
results folder keeps that name. `ca2114e` differs from it only in documentation, so the robot ran the same code
all day.

## Sources

- Session notes of 2 Dec 2026 (times CET as reported during the session).
- `docs/2026-12-01_lab_procedure_requirements_closure.md`; `docs/2026-12-02_lab_log_requirements_closure.md`.
- `docs/tests/2026-12-01_mounted_on_blocks_session_summary.md` (F1, F11).
