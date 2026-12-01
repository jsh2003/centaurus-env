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
| `robot` | commands to R100-0135 only | refused with the open points: arm in park (team decision A–C), robot not on current `main`, runbook helpers not in the repo |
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

## Tested (1 Dec 2026, cloud VM, `main` `38a1a50`)

`setup sim` → `start sim` (ready after about 105 s, reset OK) → `run sim prepare` → `run sim base 0.5 0 0`
(stopped at 0.40 m, inside the 10 cm stop criterion) → `run sim task 1.3 0 0.6` (SUCCEEDED) →
`run sim test cancel 1` (trial passed: STOP after 0.11 s, reset required) → `stop sim` (3 s, nothing left).

Nothing here may run from CI (CLAUDE.md §2).
