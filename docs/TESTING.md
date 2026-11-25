# Testing — the four test levels (L1–L4) and how to run L3

Agreed 13 Nov 2026 (CLAUDE.md §7); L3 set up 25 Nov 2026. Requirements: VR-1 (every command runs in the
Digital Twin with the same settings before it is used on hardware), VR-2 (written procedure, ≥ 10 trials,
≥ 80 %), NFR-2 (30 min without crash), FR-8 (cancel stops both robots within 1 s). Test records of the
physical tests: `docs/tests/`.

## 1. Levels and gates

| Level | What | Where | When | Gate |
|---|---|---|---|---|
| L1 Unit | Pure Python logic (`<pkg>/core/`), no ROS | GitHub-hosted CI (`.github/workflows/ci.yml`, `ros:jazzy` container) | every push to `main`, every PR | PR merges only with green CI |
| L2 Node | One node against fakes / mocks (`centaurus_tests.doubles`, `RosHarness`) | GitHub-hosted CI | every push to `main`, every PR | same |
| **L3 Scenario** | Full stack in **headless Gazebo**: `test_task`, `test_cancel`, `test_soak` from `centaurus_tests` | **self-hosted runner `l3-sim` on the simulation VM** (`.github/workflows/l3-sim.yml`) | nightly 01:00 Paris until 16 Dec 2026, by hand, or on a PR with the label `run-l3` | a commit (tag) goes to L4 only after a green L3 run of the **same commit and parameter files** |
| L4 Hardware | The same scenario scripts with `--target real`, written protocol | lab, three people | per session, by hand | never automated, never from CI |

- **GitHub-hosted CI never starts Gazebo and never touches a robot.** L3 is the only automated level that
  starts the simulation, and it runs only on the self-hosted runner. Nothing deploys to a robot
  automatically; deployment stays manual and belongs to L4 (`docs/2026-11-24_lab_software_on_robot.md`).
- Starting the simulation by hand on the VM still needs a question to the owner (CLAUDE.md §2); the
  automatic start is allowed for L3 only.

## 2. What one L3 run does (`scripts/l3/run_l3.sh`)

1. Takes the commit to test: a checkout (`--src`, used by the workflow) or a git worktree of `--ref`
   (default `main`) of the local repository.
2. Builds the six `centaurus_*` packages **from scratch** in a fresh temporary workspace on top of the fixed
   underlay `/home/eps/clearpath_ws/install` (Clearpath, Gazebo bridges, MoveIt 2.14.1 from source). The
   underlay is not rebuilt (that would take hours on 4 vCPU); the run checks with `ros2 pkg prefix` that every
   `centaurus_*` package comes from the fresh build.
3. Starts `centaurus_sim.launch.py headless:=true rviz:=false` in its own process group, isolated:
   `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and
   for Gazebo's own transport (which ignores the ROS domain) `GZ_PARTITION=l3_<sha>_<pid>`, `GZ_IP=127.0.0.1`.
   Waits until ready (checks, no fixed sleep; 15 min limit): `/clock` ticks, the three sim controllers are
   `active`, the arm trajectory action exists, `twist_mux` subscribes our base input, the MoveIt IK service
   exists, `TaskStatus` and `ArmStatus` arrive (`scripts/l3/l3_monitor.py ready`; all names from the installed
   `sim.yaml` / `common.yaml`).
4. Runs, always with `--target sim`: `test_task --trials 10`, `test_cancel --trials 10`,
   `test_soak --minutes 30`, each with a wall-clock limit (60 / 40 / soak + 15 min). The real-time factor is
   recorded all the time from `/clock` (`l3_monitor.py rtf`).
5. Stops the process group (SIGINT → SIGTERM → SIGKILL) in an EXIT trap, so also on failure and Ctrl+C,
   then looks for any process of the run (marked by an environment variable) that is still alive.
   Leftovers are killed and make the run **FAIL**.
6. Writes the report and exits 0 only for PASS.

Simulation only: the script refuses to run next to a Kortex / `eps_kinova` process, has no option for the
real target, and refuses ROS domain 0 (the robot's domain).

## 3. Starting L3

| How | Command / place |
|---|---|
| By hand on the VM (any user with read access to the underlay) | `scripts/l3/run_l3.sh --ref main` (options: `--src DIR`, `--task-trials`, `--cancel-trials`, `--soak-minutes`, `--scenarios task,cancel,soak`, `--out-base DIR`, `--domain N`; `--help`) |
| GitHub, by hand | Actions → **l3-sim** → *Run workflow* → ref (branch, tag or SHA), soak minutes |
| GitHub, on a pull request | add the label **`run-l3`** to the PR → the check *l3-sim / l3* appears on the PR (~60 min); to run it again, remove and add the label, or *Re-run* the job |
| Nightly | 01:00 Paris (00:00 UTC) on `main`; the guard step skips scheduled runs after 16 Dec 2026 (then disable the schedule) |

Only one L3 run is active at a time (`concurrency: l3-sim`); further runs queue.

By hand, `--ref X` fetches `origin` and tests `origin/X` if it exists (otherwise the local ref), in a
temporary git worktree; the L3 scripts themselves are the ones of the copy you start. The workflow and
`--src` use one checkout for both. `workflow_dispatch` and `schedule` work only once `l3-sim.yml` is on
`main`; before that, the PR label `run-l3` is the way to run L3 from GitHub.

## 4. Reading the result

- Folder and report name carry date, time (Europe/Paris), commit and verdict:
  `L3_2026-11-26_0100_46cc950_PASS/L3_2026-11-26_0100_46cc950_PASS.md`. While running: `…_RUNNING`.
- In GitHub: the job summary shows the report; the artifact with the same name holds the report,
  `results/<scenario>/<scenario>.csv` (+ the scripts' own `.md`), `rtf.csv`, `scenarios.tsv`, `meta.env` and
  `logs/` (build, sim, readiness, each scenario, ROS logs). On the VM the folders stay in
  `/home/l3runner/l3-results/`.
- Results are **not** committed on every run. Milestone runs (e.g. before a tag, M7) are copied into
  `results/<date>/` by hand, with a line in the PR.
- Report contents: commit, start time, duration, median real-time factor (whole run and per scenario),
  verdict per scenario; for `test_task` per trial the **true** end-effector error from the Gazebo pose next
  to the error the code estimates itself (`estimate_error_m`, odometry + forward kinematics).

Verdicts:

| Scenario | PASS when |
|---|---|
| `test_task` | ≥ 8 of 10 trials: end-effector point within a 10 cm sphere and tool axis within 5° of the target, measured against the Gazebo pose (VR-2) |
| `test_cancel` | ≥ 8 of 10 trials: both robots stopped within 1 s after the cancel (statuses, Gazebo speed < 5 mm/s after 1 s), STOP, reset required, new goal refused before the reset, reset back to IDLE (FR-8, SR-4). **If the median real-time factor during the scenario is below 0.8**, the 1 s timing is a wall-clock requirement that this run cannot judge: the report says *FR-8 timing not assessable* and the scenario is judged on the functional part only |
| `test_soak` | 30 min of alternating tasks without a node crash (same PIDs) or a stuck task (NFR-2) |
| Run | sim ready, every scenario PASS, nothing left after cleanup |

## 5. Runner maintenance

- Runner: user `l3runner` (no sudo), service `actions.runner.jsh2003-centaurus-env.centaurus-poc-l3`, label
  `l3-sim`, files in `/home/l3runner/actions-runner`. Set up once with
  `sudo bash scripts/l3/setup_runner_host.sh prepare`, registration by a person with a token from GitHub
  (Settings → Actions → Runners → New self-hosted runner; the token is typed with `read -rs`, never stored),
  then `sudo bash scripts/l3/setup_runner_host.sh service`.
- Read access: `l3runner` may traverse `/home/eps` and read `/home/eps/clearpath_ws` and
  `/home/eps/centaurus-env` (ACLs). If the underlay is rebuilt and the run fails with "underlay not
  readable", re-run `setup_runner_host.sh prepare`.
- Status: `sudo bash scripts/l3/setup_runner_host.sh status`; logs: `journalctl -u 'actions.runner.*'`.
- The VM has 4 vCPU and 7.6 GiB RAM and is shared with interactive sessions: keep other simulations and
  large desktop programs closed at night. The team does not use the VM for development any more (25 Nov).
- End of semester: disable the `schedule` trigger (or the workflow) after 16 Dec 2026; remove the runner
  (`./svc.sh uninstall`, `./config.sh remove`) before the VM is handed back.
