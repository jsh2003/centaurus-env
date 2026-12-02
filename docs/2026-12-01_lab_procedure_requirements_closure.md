# Lab procedure — closing FR-1, FR-2, FR-7, FR-8, SR-3, SR-5, NFR-2, NFR-3 on R100-0135

- **Version:** draft of 1 Dec 2026, for the next lab session before M8 (8 Dec 2026).
- **Owner:** Melanie Hof (owner of these eight requirements, Specification V1.4). Safety owner: Manuel Rico.
- **WBS:** D7 (test records of the mounted robot), SD5.5 (sequencer: cancel, connection-loss stop).
- **Mode:** robot **on blocks** (M4a, extended guidelines v1.0, `docs/SAFETY.md`, `docs/ROBOT_LAB_GUIDE.md`).
  SR-5 says "first tested with the platform lifted off the ground": this session is that first test.
- **Length:** about 3 h on site, plus a 30 min Digital Twin run beforehand.

## 1. Why this session

Status on 1 Dec 2026 (evidence in the repository):

| Req | Digital Twin | Robot so far | What this session adds |
|---|---|---|---|
| FR-1 | `test_parallel` 5/5 (19 Nov) | Test #6 6.5 "Pass (reported)", 6.6 RViz (26 Nov); 26 Nov individual trials 5/5 | Logged evidence that the workstation sends the target (R4, R5); nothing new needed for simultaneity |
| FR-2 | `target:=sim` | robot ran `5b8cb26-d7` until 30 Nov, not main | Same commit in the Digital Twin (step 0) and on the robot (R1), recorded |
| FR-7 | `test_task` 10/10 | one `ExecuteTask` on 25 Nov | About 30 tasks on main (R4, R5) |
| FR-8 | `test_cancel` 10/10 | cancel not done (25 Nov) | `test_cancel` 10 trials (R6), status rate (R3) |
| SR-3 | 5 s arm request refused 10/10 | controller hard limits read back (24 Nov) | Refusal on the robot, measured speeds, Web App limits in every control mode (R2, R9) |
| SR-5 | soak, cancel | software failure at rest, 4/4 (30 Nov) | Workstation link loss, Kinova link loss, software failure **while the base drives**, with the stop time measured (R7) |
| NFR-2 | `test_soak` 39/39 in 30.3 min (19 Nov, old code) | not done | 30 min soak on the robot (R5) |
| NFR-3 | — | router in use since 17 Nov; T4.2.e (#47): no drop in 30 min, one 0.75 s stall | No drop during the soak, with ping logs (R5) |

VR-2 (end effector in a 10 cm sphere) is **not** measured on blocks: the wheels turn, but the platform does not
move. The floor run is a separate session (Rico, VR-2).

## 2. Decisions before the session

1. **Operator heartbeat timeout stays 0.5 s** (`task.operator_heartbeat_timeout_s`, `base.heartbeat_timeout_s`).
   T4.2.e saw one Wi-Fi stall of 0.75 s in 30 min. If a false STOP happens during the soak, record it as an NFR-3
   finding; do not change the value during the session.
2. **Software:** main from `e956bc8` onwards, the same commit on the cloud VM, the laptop VM and the robot. Do not
   use a lab-only overlay.
3. **Roles:**
   - operator: Hof;
   - safety person: at the Ridgeback e-stop for the whole session;
   - checker: reads every motion aloud before the typed `yes`.

   Write the names into the record (30 Nov had "not recorded").

## 3. Step 0 — Digital Twin on the same commit (VR-1, cloud VM, the day before)

```bash
cd ~/centaurus-env && git switch main && git pull && git rev-parse --short HEAD
```
```bash
scripts/session/centaurus.sh start sim
```
```bash
scripts/session/centaurus.sh run sim prepare
```
```bash
scripts/session/centaurus.sh run sim test cancel 10
```
```bash
scripts/session/centaurus.sh run sim test task 10
```
```bash
scripts/session/centaurus.sh run sim test soak 1
```
```bash
scripts/session/centaurus.sh stop sim
```

- **Pass:** cancel 10/10, task ≥ 8/10, soak 30 min without a crash.
- **Done 1 Dec 2026 on `47ce735`:** cancel 10/10, task 10/10 (largest error 1.35 cm), soak 40/40 in 30.0 min
  (`results/2026-12-01_sim_47ce735/`). The robot must run a commit with the same `packages/` (`038c02d` or later
  without package changes).
- Results land in `~/centaurus-session-logs/results/<date>/`. Copy them to `results/<date>_sim_<commit>/` in the
  repository.

## 4. Session on the robot

All motion goes through the session script or a scenario script, robot on blocks, safety person at the e-stop.
**No arm motion in the Kortex Web App while the driver runs.** Press the Ridgeback e-stop only with the arm at
rest (F3, 26 Nov: an e-stop during an arm move puts the Kinova in 'Joint Fault').

Times are written in UTC (robot clock). Every extra laptop terminal that runs a `ros2` command first needs:

```bash
source /opt/ros/jazzy/setup.bash && source ~/centaurus_lab_ws/install/setup.bash && export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

### R1 — Start-up and same software (FR-2, FR-1)

```bash
scripts/session/centaurus.sh setup robot
```
```bash
scripts/session/centaurus.sh start robot
```

- `setup` must report the same commit on the laptop and the robot (deploy if not). `start` runs the preflight
  (0 % loss to the Kinova, both controllers active), the e-stop check and the reset.
- **Record:**
  - the output of `cat ~/centaurus_lab_ws/.centaurus_commit`;
  - the output of `ssh robot@192.168.4.2 cat ~/centaurus_ws/.centaurus_commit`;
  - the arm pose named by `start`.
- **Pass (FR-2):** both commits equal the commit of step 0. Launch: `target:=real`, nothing else changed.

**Start the recordings.** Run them in a second window of tmux session `centaurus` on the robot, and leave them
running until the end of R6:

```bash
mkdir -p ~/lab_$(date +%F) && cd ~/lab_$(date +%F) && ros2 bag record -o session \
  /centaurus/task_status /centaurus/operator_heartbeat /centaurus/heartbeat /centaurus/arm/status \
  /centaurus/base/status /r100_0135/centaurus/cmd_vel /r100_0135/platform/odom/filtered \
  /r100_0135/platform/emergency_stop
```

Check first that `ros2 bag record --help` works on the robot. If it does not, tell the team and use the session
log plus the scenario CSVs only. Without the bag, the stop times of R7 cannot be measured.

Ping logs (NFR-3), each in its own window, until the end of R5:

- laptop → robot:

  ```bash
  ping -D -i 0.2 192.168.4.2 | tee ~/centaurus-session-logs/ping_robot_$(date +%F).log
  ```

- robot → Kinova, on the robot:

  ```bash
  ping -D -i 0.2 192.168.131.40 | tee ~/lab_$(date +%F)/ping_kinova.log
  ```

### R2 — SR-3 refusals and limits (no motion)

1. With the arm in transport, send an arm move of 5 s (below the 8 s minimum):

   ```bash
   ros2 action send_goal /centaurus/arm/move_arm centaurus_interfaces/action/MoveArm "{named_pose: transport, duration_s: 5.0}"
   ```

   **Pass:** `success: false` with a reason that names the 8 s minimum, and the arm does not move.
2. Read the limits the software runs with, on the robot:

   ```bash
   grep -E "max_linear_speed_mps|max_angular_speed_radps|min_move_duration_s" ~/centaurus_ws/install/centaurus_bringup/share/centaurus_bringup/config/common.yaml
   ```

   **Pass:** 0.1, 0.089 and 8.0.
3. The `MoveBase` goal has no speed field. Our software enforces the base speed limit itself, so it is verified
   from the measured speeds: in the bag (R4–R6), |v| of `platform/odom/filtered` must stay ≤ 0.1 m/s and |ω| ≤
   0.089 rad/s.

### R3 — Status rate (FR-8)

During the task of R4, in a second laptop terminal:

```bash
ros2 topic hz /centaurus/task_status
```

**Pass:** ≥ 1 Hz in every state; 2 Hz is configured.

### R4 — One coordinated task from the workstation (FR-7, FR-1)

```bash
scripts/session/centaurus.sh run robot task 1.2 0 0.6
```

- This is the first soak target, with the tool axis down. The base drives about 0.5 m by odometry (wheels on
  blocks).
- **Pass:**
  - states `ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE`, each starting after the previous one;
  - the arm goal is computed after the base stop. Read this in `task_server`'s log: the base stop pose is used
    for the arm goal.
- Check `end_effector_pose` in the result. This stays necessary until F1 (success without arrival) is fixed.

### R5 — 30 min soak (NFR-2, NFR-3, FR-7)

Run it **on the robot**: `test_soak` compares the PIDs of our nodes with `pgrep`, so it only sees them on the
computer they run on. Keep the operator heartbeat running on the laptop.

> **Changed 2 Dec (PR "scenario scripts never reset by themselves on the robot", SR-4, SR-5):** with
> `--target real` the scenario no longer publishes `/centaurus/operator_heartbeat` (`tests.publish_operator_heartbeat:
> false` in `real.yaml`). Before this, the script on the robot fed `task_server` itself, so a laptop drop was never
> detected during the soak and the NFR-3 heartbeat check below could not see laptop gaps. Now the laptop
> `operator_heartbeat` node is the only source: without it every task is refused. The scenario also no longer
> resets after a STOP it did not cause: a STOP ends the soak with "reset required" in the CSV. Record it as a
> finding (NFR-2/NFR-3), check the robot, reset and start a new run; do not change the timeout during the session.
> With ADR-015 (base_only mode, follow-up PR) the drive back to the start pose is itself an `ExecuteTask` goal, so
> `task_server` also supervises the return; only use a robot build that contains both PRs, or neither.

```bash
ssh -t robot@192.168.4.2 tmux new -A -s soak
```
In that window, on the robot:
```bash
source /opt/ros/jazzy/setup.bash && source ~/centaurus_ws/install/setup.bash && export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```
```bash
yes $'nan\nnan nan nan' | ros2 run centaurus_tests test_soak --target real --minutes 30 --results-dir ~/lab_$(date +%F)/results
```

- The scenario alternates between two targets (1.2, 0, 0.6, tool axis down; and 1.3, 0, 0.8, tool axis forward)
  and drives back to the start pose after each task.
- On the robot it asks for the externally measured error after every task. On blocks there is none, so `yes`
  answers `nan`. The VR-2 columns of this CSV are therefore **not valid**; write that in the record. The NFR-2
  verdict only counts crashes (PIDs changed) and stuck tasks.
- **Before the 30 min run:** do one rehearsal with `--minutes 2` and watch both targets once. The checker
  confirms that the arm motion is clear of the mast, the cables and the e-stop box (they are not in the model).
- **Pass (NFR-2):** 30 min, PIDs of `arm_interface`, `base_interface`, `task_server` unchanged, no task stuck.
- **Pass (NFR-3):** no drop.
  - The ping logs show no run of lost replies.
  - The bag shows no gap > 0.5 s in `/centaurus/operator_heartbeat`.
  - Note every gap that is shorter, but still visible, as an observation.
- **Copy back:**

  ```bash
  scp -r robot@192.168.4.2:~/lab_$(date +%F) ~/centaurus-session-logs/
  ```

### R6 — Cancel (FR-8, SR-4)

```bash
scripts/session/centaurus.sh run robot test cancel 10
```

- The cancel happens in `BASE_MOVE` in odd trials and in `ARM_REACH` in even trials.
- **Pass (FR-8):**
  - `status_stop_s` ≤ 1.0 s in 10/10;
  - after the cancel the state is `STOP` and a new goal is refused until reset;
  - the reset gives `IDLE`.
- On the robot, `status_stop_s` comes from the status flags. The bag gives the physical stop of the base:
  odometry speed < 0.005 m/s within 1 s of the cancel. For the arm, `ArmStatus.moving` in the bag is the evidence.

Then stop the session bag (Ctrl+C in its window). Start a new bag with the same topics plus
`/r100_0135/platform/joint_states`, named `sr5`, for R7.

### R7 — Connection loss and software failure while the base drives (SR-5)

Each case runs during the `BASE_MOVE` of a task. The arm is then in transport and does not move, so the
e-stop rule of F3 is not touched.

Start the task with:

```bash
scripts/session/centaurus.sh run robot task 1.3 0 0.6
```

The base drives about 0.6 m, which takes about 8 s at 0.1 m/s. Act about 3 s after `BASE_MOVE` appears. Write
down the UTC time of every action.

Run each case **twice**. After every case:

- reconnect or restart what was cut;
- run `centaurus.sh run robot status`: the arm must be in transport;
- run `centaurus.sh run robot reset`;
- note the state.

| Case | Action (at `BASE_MOVE`) | Expected | Restore |
|---|---|---|---|
| **R7a Workstation link lost** | Pull the laptop's network cable at the router | `task_server` misses the operator heartbeat (0.5 s) → `STOP`; the base stops; no arm goal is sent; reset required | Cable back. The heartbeat window reconnects by itself (check with `centaurus.sh status robot`). Then reset. |
| **R7b Kinova link lost** | On the robot, `sudo systemctl stop clearpath-manipulators` (type `sudo -v` beforehand, so that only Enter is needed) | Arm joint states stop → `arm_interface` goes silent after 0.3 s → `base_interface` stops after 0.5 s more (interlock) → `task_server` `STOP` | `sudo systemctl start clearpath-manipulators`, wait about 1 min, `centaurus.sh run robot driver-restart` only if the preflight is not 0 % / active, then reset |
| **R7c Software failure, coordinator** | On the robot, `pkill -9 -f lib/centaurus_coordinator/task_server` | `base_interface` misses the heartbeat (0.5 s) → the watchdog latches; the base stops; only reset clears it (30 Nov at rest: pass) | `centaurus.sh stop robot` (answer **no** to stopping `clearpath-robot`), `centaurus.sh start robot` |
| **R7d Software failure, base layer** | On the robot, `pkill -9 -f lib/centaurus_base/base_interface` | Nobody publishes on `centaurus/cmd_vel` → twist_mux input timeout (0.5 s) and wheel controller `reference_timeout` (0.1 s) → the base stops; `task_server` sees BaseStatus stale (1 s) → `STOP`. This case was asked for in CLAUDE.md §8 before any drive on the floor. | as R7c |

- **R7d risk:** in the Digital Twin a stale command did not stop the base (CLAUDE.md §8, ADR-012). If the wheels
  still turn 1 s after the kill, the safety person presses the e-stop at once. Record it as a failed case.
- **Pass (SR-5), per case:**
  - the platform stops within **1 s** of the loss;
  - no new arm goal is sent;
  - the task ends in `STOP` and needs an operator reset;
  - after the reset nothing moves until a new command.
- **How the stop time is measured:**
  - Loss time: R7a = the last operator heartbeat received in the bag; R7b = the last arm joint state; R7c / R7d =
    the last `/centaurus/heartbeat` or `BaseStatus` of the killed node.
  - Stop time: from the loss time to the first odometry sample with |v| < 0.005 m/s that stays below it.
  - 30 Nov could only bound the trip at ≤ 2.04 s because `base_interface` writes no log line when the watchdog
    trips (F2). The bag replaces that.
- **Stop the R7 bag** when the cases are done.

### R8 — Close the arm in transport

```bash
scripts/session/centaurus.sh run robot arm transport
```

### R9 — Kortex Web App speed limits (SR-3, at the end)

- **Get there:**
  - `centaurus.sh stop robot`;
  - `sudo systemctl stop clearpath-manipulators` (driver stopped, arm at rest in transport);
  - laptop on the Ridgeback service port (192.168.131.10/24);
  - open `http://192.168.131.40`.
- **Read:** the speed limits for **every** control mode (Test #6 6.3 read only one). Photograph each page.
  **Nothing is moved from the Web App.**
- **Afterwards:** laptop back on a router LAN port. If the robot stays on: `sudo systemctl start
  clearpath-manipulators`. Otherwise follow the shutdown order of the lab guide.
- **Pass:** every arm speed limit in the Web App is set and written in the record.

## 5. Evidence to bring back

| File | From | For |
|---|---|---|
| Commits of laptop and robot, launch line | R1 | FR-2 |
| `results/<date>/test_soak.*`, `test_cancel.*` | R5, R6 | NFR-2, FR-8, FR-7 |
| Bags `session` and `sr5` (`~/lab_<date>/`) | R1–R7 | SR-5 stop times, SR-3 speeds, NFR-3 heartbeat gaps |
| Ping logs (laptop → robot, robot → Kinova) | R1–R5 | NFR-3 |
| Session log `~/centaurus-session-logs/robot_latest.log`, `task_server` / `base_interface` log on the robot | all | FR-7 order, refusals |
| Photos of the Web App limits | R9 | SR-3 |
| Times (UTC) of every action in R7, names of the three roles | R1, R7 | record |

The record goes into `docs/tests/<date>_requirements_closure_summary.md`, in the layout of
`docs/tests/2026-11-26_fr1_mounted_individual_trials_summary.md`. Large bags are kept on the team drive, not in
Git.

## 6. Stop rules

Stop the session, press the e-stop with the arm at rest, and write it down when any of these happens:

- an arm move ends away from its goal (`end_effector_pose` or joints differ: F1);
- the Kinova LED turns red;
- ping loss to the Kinova appears;
- a base stop takes longer than 1 s in R7;
- anything moves without a typed `yes`.

Recovery: `docs/ROBOT_LAB_GUIDE.md` and runbook section 9.

## 7. Not covered here

- VR-2 on the floor (external measurement, Rico).
- FR-6 path check on the robot.
- MoveIt execution on the robot (S3).
- Robot Wi-Fi loss through `platform/wifi_connected`: optional input, not configured. R7a covers the
  workstation link.
- FR-1 simultaneity with the arm mounted: SR-6 forbids it. Test #6 6.5 stays the evidence.
