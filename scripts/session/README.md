# Session script — `centaurus.sh`

One entry point for a CENTAURUS session: the same four actions for every mode.

```bash
scripts/session/centaurus.sh setup  sim     # first time on a machine
scripts/session/centaurus.sh start  sim     # bring everything up
scripts/session/centaurus.sh run    sim CMD # one command through the pipeline
scripts/session/centaurus.sh stop   sim     # shut everything down cleanly
scripts/session/centaurus.sh status sim
```

| Mode | What | State |
|---|---|---|
| `sim` | Digital Twin only (Gazebo, Clearpath, MoveIt, our three nodes, operator heartbeat) | **works** (tested 1 Dec 2026 on the cloud VM) |
| `robot` | R100-0135 from the laptop VM on the lab router (domain 0), robot on blocks | **built, not yet run on the robot** (guards and refusals tested with a fake arm on an isolated domain, 1 Dec 2026) |
| `twin` | real robot in RViz on the laptop VM, commanded from RViz | refused with the open points: S3 (MoveIt execution on the robot), no RViz → action bridge yet, `kortex_description` missing on the laptop VM |

## Mode `sim`

- **setup** checks Ubuntu 24.04 and ROS 2 Jazzy, `tmux`, `colcon` and the sim packages; a missing
  apt package is installed only after you answer `y` (`apt install` of exactly those packages,
  **never `apt upgrade`**). It finds the workspace (`$CENTAURUS_WS`, `~/clearpath_ws`,
  `~/centaurus_lab_ws`), links missing package folders to this checkout (existing links are left
  alone), builds our six packages and generates the Clearpath sim setup. On a fresh machine without
  ROS or workspace it points to the full install, `./setup.sh` in the repository root.
- **start** runs `centaurus_sim.launch.py headless:=true` and `operator_heartbeat` in the tmux
  session `centaurus-sim`, on its **own ROS domain** (`CENTAURUS_SIM_DOMAIN`, default 11; 0 is
  refused) with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so the sim can never reach the robot. It
  waits until `arm_interface` and `base_interface` are ready (about 2 min), then resets the base
  watchdog, which latches at every start (SR-4).
- **run** commands:

  | Command | Does |
  |---|---|
  | `status` | task, arm and base status; arm joints in degrees |
  | `reset` | `/centaurus/reset` |
  | `prepare` | sim start pose (all joints 0) → transport via J3 90° (a direct goal is a J3 half turn, refused by ADR-011) |
  | `arm transport` / `arm home` | `MoveArm` named pose, 10 s |
  | `joints J1 … J7 [S]` | `MoveArm` joint goal in degrees (default 15 s) |
  | `base DX DY DYAW_DEG` | `MoveBase` relative to the current pose (forward, left [m]) |
  | `task X Y Z` | `ExecuteTask`, target in the task frame, tool axis down |
  | `test NAME [TRIALS]` | scenario `test_NAME --target sim` (default 10 trials; fewer never meet VR-2, so the script reports failure) |
  | `park SEQUENCE STEP` | one park-pose step (`scripts/lab/park_steps.py`) |

- **stop** sends Ctrl+C to the launch and the heartbeat, waits for the launch to end, and then
  stops sim processes of the current user that are left behind (Gazebo, bridges, `move_group`, our
  nodes, nodes in `/r100_0000`).

Logs: `~/centaurus-session-logs/` (`sim_latest.log`; scenario results under `results/<date>/`).

## Mode `robot` (laptop VM → R100-0135)

**Safety first.** `docs/SAFETY.md`, the lab runbook and `docs/ROBOT_LAB_GUIDE.md` apply: three roles,
zone marked, robot on blocks for the first motion, both e-stops staffed. The script adds guards; it
does not replace them.

- **setup robot**: bridged 192.168.4.x address, router and robot reachable, SSH login without
  password (`ssh-copy-id robot@192.168.4.2`), `tmux` on both sides (installs `tmux` on the laptop
  after `y`). Compares the commit in `~/centaurus_lab_ws` and on the robot (`~/centaurus_ws`,
  marker file `.centaurus_commit`) with this checkout and offers to **deploy** it: only after `y`,
  only from a clean checkout, only with our software stopped; the old workspaces are kept as
  `*_backup_<date>`. Robot and laptop must run the same commit (FR-2, VR-1).
  It also checks the **Kinova start-up wait** on the robot and offers to install it after `y` (sudo):
  the systemd drop-in `config/r100-0135_manipulators-wait-for-kinova.conf` makes `clearpath-manipulators`
  wait until the Kortex API port (TCP 10000) of the arm answers, plus 30 s, before the driver starts.
  Reason (2 Dec): after a reboot the driver met a Kinova that was still booting; the arm link then lost
  10–17 % of pings even with the driver stopped. Not yet verified over a reboot.
- **start robot**: first **waits for the robot bringup**: `clearpath-robot` must run (offers to start it,
  sudo) and both arm controllers must be `active` (at most 240 s, dots while waiting). Then the preflight:
  100 pings to the Kinova must show **0 % loss**. If the link is not ready it runs the **arm link
  recovery**, which tells the two known faults apart:
  1. stop `clearpath-manipulators` and ping without the driver. 0 % → the stuck session was in the driver
     (F8, 25 Nov / 1 Dec): start it again and wait for the controllers.
  2. still loss without any driver → the Kinova itself holds the session (23 / 30 Nov, 2 Dec): after you
     confirm the arm is supported (rest on the pad) and the e-stop is pressed, it stops `clearpath-robot`,
     asks you to switch the Kinova off and on, pings until 0 %, starts `clearpath-robot` and waits for
     the controllers. Loss after the power cycle → cable at the arm base / Netgear port (F9).
  `run robot driver-restart` runs the same recovery. Then it names the arm pose
  (transport / home / park / out_of_limits / other), starts our software in tmux session `centaurus`
  on the robot (or keeps it if it runs), starts the operator heartbeat in tmux session
  `centaurus-robot` on the laptop, runs the **mandatory e-stop check** with the safety person (press:
  `estop: true` must reach our software; release + reset button: `false`), and resets.
- **run robot** commands: `status`, `reset`, `arm transport|home`, `base DX DY DYAW_DEG`,
  `task X Y Z`, `rest`, `wake`, `park SEQUENCE STEP`, `test NAME [TRIALS]`, `driver-restart`.
  - Every motion is printed and needs a typed **`yes`** (operator reads aloud, checker confirms).
  - **Arrival check after `arm` (F1):** the script reads the joints 1 s after the result and needs
    every joint within 2° of the named pose (`arm_pose.py arrived`). On 26 Nov and 1 Dec the controller
    reported success while the Kinova was in fault (red LED) or ignored the goal; the script then says
    STOP whatever the action result was.
  - **`rest`** (transport → pre-park, the rest pose before power-off) and **`wake`** (pre-park, or the pose
    the arm settled into on the pad → transport) run the park steps of `scripts/lab/park_steps.py`
    (option A, PR #64), validated on R100-0135 on 1 Dec 2026 (6 of 6 steps arrived, 0.0° error).
    One `yes` covers the two 90° turns of the folded arm (J1 0 → 90 → 179 or back; one 180° goal is
    refused by ADR-011) and one the lift or fold near the plate. `park_steps.py` still checks the start
    pose and the arrival of every step; the first failed step stops the rest. `rest` only from transport;
    afterwards a pad under the wrist **without pushing the arm** (the wrist housing is 1–2 cm above the
    plate at pre-park), then `stop robot` and power off.
  - `scripts/session/arm_pose.py` (tested) refuses before anything is sent:

    | Arm pose | `arm NAME` | `task` | `base`, `test` | `park` |
    |---|---|---|---|---|
    | transport | yes | yes | yes | (`park_steps.py` checks the step start) |
    | home | yes | yes (the task moves the arm to transport first) | no: transport first (SR-6) | (same) |
    | park (either form, and pre-park) | **no**: a direct move drives the flange into the plate | no | no | yes (`wake` from pre-park) |
    | J2 / J4 / J6 beyond 120 / 145 / 120° | **no**: STOP, the arm owner moves it back | no | no | (same) |
    | anything else (`other`) | only if the direct path to NAME is safe | only if the direct path to transport is safe | no | (same) |

    "Direct path is safe" = the joint path the controller follows (continuous joints the short way),
    sampled 201 times through the Gen3 model of `arm_interface`: elbow, wrist and flange stay
    ≥ 0.15 m above the plate, nothing goes more than 0.30 m behind the arm base or above 1.0 m.
    A refusal names the part and where on the path (e.g. `wrist -0.084 m above the plate at 0 %`).
    For reference: home ↔ transport stays ≥ 0.338 m high; park → transport dips into the plate.
    This replaces the FR-6 path check, which is off on the robot. The check needs `centaurus_arm`
    (the lab workspace is sourced by the script); without it every `other` pose is refused.
  - No free `joints` goals on the robot (never run on hardware; the FR-6 path check is off there).
- **stop robot**: stops the laptop heartbeat and our software on the robot, checks the publisher count
  on the base input, prints the shutdown steps and offers `sudo systemctl stop clearpath-robot`
  (before the Kinova goes off).
- **status robot**: network, our processes on both sides, task / arm / base status, arm pose.
- **restart robot**: restarts only our three nodes on the robot (after R7c / R7d kill one of them) and
  calls the operator reset. No e-stop check: that stays in `start robot` and in `run robot
  estop-check` at the end of the session (agreed 2 Dec, SR-1).
- **run robot estop-check**: the e-stop check of `start robot` on its own (end of a session).
- `run robot arm|base|task` stop their action client on Ctrl+C or after a timeout (60 / 120 /
  180 s; `ARM_GOAL_TIMEOUT_S`, `BASE_GOAL_TIMEOUT_S`, `TASK_GOAL_TIMEOUT_S`). Stopping the client
  never moves or stops the robot: `run robot status` shows its state (lab 2 Dec, R7a).

## Verification run (`verify robot` / `verify sim`, 2 Dec 2026)

`centaurus.sh verify robot` runs `verify_requirements.py`: every open software requirement in one
run, with evidence per stage in `~/centaurus-session-logs/verify_<target>_<date>/` (`summary.json`
after every stage, `summary.md` at the end). `python3 scripts/session/verify_requirements.py
--list` prints the stages; `--resume DIR --from STAGE` continues a stopped run; `--only` runs a
subset; `--trials N` (default 10, VR-2).

- Every stage that moves shows what moves and needs a typed `yes`. A failed stage stops and asks:
  retry, continue (recorded) or abort; the fix is agreed with the requirements lead, then the
  stage runs again.
- Before it: `setup robot` (deploy of the commit, FR-2) and `start robot` (e-stop check).
- R7a cuts the laptop link with iptables on the laptop (laptop sudo, typed once). R7b stops
  `clearpath-manipulators` through a temporary `/etc/sudoers.d/centaurus-r7b` that allows only
  `systemctl stop|start clearpath-manipulators` (robot password typed once); stage `cleanup`
  removes it and checks that it is gone.
- After every R7 trial, once its 12 s analysis window has ended, the base drives back to where the
  series started: one `base_only` task through task_server (arm stays in transport), like the test
  scenarios do. Reason (Digital Twin run of 2 Dec): without it 20 cut trials left the base about 7 m
  further on, and in the soak that followed the arm reached into the warehouse.
- `verify_bag.py` evaluates the bags on the robot: loss time (last message before the cut), first
  zero command, first odometry sample still for 1 s, task states, peak speeds. Checked against the
  lab bags of 2 Dec (R7a 0.96 / 1.065 s, R7b 1.158 / 0.957 s, R7c 0.889 s).
- `verify sim` runs the same stages in the Digital Twin (R7a pauses the operator heartbeat node,
  R7b pauses `arm_interface`); robot-only stages are left out. Run it first (VR-1).

Environment: `CENTAURUS_ROBOT` (default `robot@192.168.4.2`), `CENTAURUS_LAB_WS` (default
`~/centaurus_lab_ws`).

## Tested (1 Dec 2026, cloud VM, `main` `38a1a50`)

`setup sim` → `start sim` (ready after about 105 s, reset OK) → `run sim prepare` → `run sim base 0.5 0 0`
(stopped at 0.40 m, inside the 10 cm stop criterion) → `run sim task 1.3 0 0.6` (SUCCEEDED) →
`run sim test cancel 1` (trial passed: STOP after 0.11 s, reset required) → `stop sim` (3 s, nothing left).

### Mode `robot` (1 Dec 2026, laptop VM, no robot)

Refusals without the lab network (`setup` / `start` / `status` stop at the network check with the fix),
usage errors, and `joints` refused. With a fake arm on an isolated domain (84, local only): park and
out-of-limit poses refuse `arm`, `base` and `task`; home refuses `base` / `task` (SR-6); transport and
home reach the confirmation, and anything but `yes` sends nothing; no base pose → no goal. `arm_pose.py`:
tests in `scripts/session/tests` (`python3 -m pytest scripts/session/tests`; the path-check tests skip without the sourced workspace). **Not yet run on the robot**: preflight, deploy,
start, e-stop check and stop need the next lab session.

### `rest`, `wake` and the arrival check (2 Dec 2026, laptop, no robot)

`arm_pose.py arrived`: tests in `scripts/session/tests` (the 1 Dec robot poses: interrupted move,
ignored goal, pre-park). `rest` / `wake` with stubbed ROS calls and a fake `park_steps.py`: all steps
in order with one `yes` per stage; `rest` refused from home; a failed step or a "no" stops the rest;
the arrival check says STOP for the 1 Dec interrupted pose and when no joint states arrive. The park
steps themselves ran on the robot on 1 Dec through `park_steps.py` and the lab helpers; `rest` / `wake`
through this script have **not yet run on the robot**.

Nothing here may run from CI (CLAUDE.md §2).
