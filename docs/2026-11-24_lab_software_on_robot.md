# Lab session — coordination software on R100-0135 (no motion), ADR-012, S2, T4.2.e rerun

- **Status:** checklist, **not yet run** (written 23 Nov 2026, Hof). Planned for the next lab session.
- **Goal:** the CENTAURUS nodes run on the Ridgeback onboard computer with `target:=real`, see both robots,
  and are ready for the first motion tests — **nothing moves in this session**. Also: S2 (Kortex speed
  limit), ADR-012 on the robot, and the T4.2.e Wi-Fi measurement in the recommended set-up.
- **Why now:** go / no-go of ADR-008 on 27 Nov needs step 9 (lifted platform, SR-5 cases of S8b); step 9
  needs our nodes on the robot, the own twist_mux input (ADR-012) and S2.
- **Requirements:** FR-1, FR-2, SR-3, SR-5, NFR-3, VR-1. Safety review conditions: S1, S2, S8.
- **Previous session:** `docs/2026-11-19_kinova_on_ridgeback_network.md` (arm on the Netgear switch, driver
  on the onboard computer).

## Before the session (VM / laptop)

- [ ] Every PR needed is merged into `main` (operator stop budget, S8a); note the commit hash: ______.
- [ ] The same commit ran in the Digital Twin (VR-1).
- [ ] Make **one** source archive of exactly that commit, used for the robot **and** the laptop VM (same
      interfaces on both sides) — the robot cannot clone the private repository:
      ```bash
      git -C ~/centaurus-env archive --format=tar.gz -o ~/centaurus-<commit>.tgz <commit> \
        packages/centaurus_interfaces packages/centaurus_tests packages/centaurus_arm \
        packages/centaurus_base packages/centaurus_coordinator packages/centaurus_bringup
      ```
      **Prepared 23 Nov** on the cloud VM for `main` = `2f89cf1`: `~/centaurus-2f89cf1.tgz` (account
      `melanie`, 212 kB, sha256 `825ab5bba757b87a…`); copy it to the laptop with `scp`, then to the robot.
- [ ] Laptop VM on a **cable to the lab router** (bridged on the laptop's Ethernet, SD4.2), not on the laptop
      Wi-Fi (T4.2.e config A had two wireless hops).
- [ ] Safety: `docs/SAFETY.md` session checklist; two people, one only on the e-stops; Ridgeback on blocks,
      PS4 joystick off; arm at rest on its table (mode M1 / M2, nothing commanded).

## Step 1 — S2: Kortex Web App speed limit (before any arm motion)

Laptop on the Ridgeback's service port (`192.168.131.10/24`, set by hand), Web App `http://192.168.131.40`.

- [ ] Set the arm speed limits, read them back, record value, who, date in `docs/SAFETY.md` §2 (OPEN-5).
- [ ] Note the J4 position shown (19 Nov: −153.4°, outside the 145° software limit). Bringing J4 back is an
      arm motion and part of Rico's D4.4 procedure, not of this session.
- [ ] Laptop back to DHCP on the lab router.

## Step 2 — ADR-012 on the robot (own twist_mux input, hard speed limit)

Read first — it may already be there (on 19 Nov the robot's `robot.yaml` had the same line layout as the
DRAFT, which contains the ADR-012 block):

```bash
grep -n "topics.centaurus\|max_velocity\|min_velocity" /etc/clearpath/robot.yaml
source /opt/ros/jazzy/setup.bash
ros2 node list | grep -iE "twist_mux|velocity_controller"
ros2 param get <twist_mux node from the list> topics.centaurus.topic
ros2 param get <platform_velocity_controller node> linear.x.max_velocity
```

- **Already applied** (lines present and both `param get` answer): record it and go to step 3.
- **Not applied:** `sudo cp /etc/clearpath/robot.yaml ~/robot.yaml.before-adr012-$(date +%F_%H%M)`, add the
  `twist_mux` and `platform_velocity_controller` entries of `config/robot_r100-0135_DRAFT.yaml`
  (`platform.extras.ros_parameters`), check with `python3 -c "...ClearpathConfig(...)"` as on 19 Nov,
  `sudo systemctl restart clearpath-robot` (about 90 s generation, the 5 min timeout drop-in is in place),
  then the `param get` lines above again.
- [ ] Base unchanged afterwards: `ros2 topic list | grep -c r100_0135` (≈ 56 base topics plus the arm's).
- [ ] `ros2 topic info /r100_0135/centaurus/cmd_vel` shows twist_mux as a subscriber.

## Step 3 — Build the CENTAURUS packages on the robot

```bash
scp ~/centaurus-<commit>.tgz robot@192.168.4.2:~        # from the laptop VM
# on the robot:
mkdir -p ~/centaurus_ws/src && tar xzf ~/centaurus-<commit>.tgz -C ~/centaurus_ws/src --strip-components=1
cd ~/centaurus_ws && source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r --simulate --rosdistro jazzy --dependency-types build
```

- **Stop** if the dry run wants to install anything beyond small build tools; `centaurus_bringup`
  exec-depends on `rviz2`, which we do **not** install on the robot (start with `rviz:=false`).
- [ ] Build **all six** packages: `colcon build --packages-select centaurus_interfaces centaurus_tests
      centaurus_arm centaurus_base centaurus_coordinator centaurus_bringup --parallel-workers 2`.
      `centaurus_tests` is needed: `centaurus_arm`, `centaurus_base` and `centaurus_coordinator` declare it
      as `test_depend`, and colcon refuses to build them without it (found 23 Nov). It is pure Python, no
      apt packages. Checked 23 Nov in a clean workspace with only `/opt/ros/jazzy` (as on the robot):
      6 packages in 14 s, executables `arm_interface`, `base_interface`, `task_server`,
      `operator_heartbeat`, `clearpath_setup`; `centaurus.launch.py target:=real` parses.
- [ ] `source ~/centaurus_ws/install/setup.bash && ros2 pkg executables | grep centaurus` lists
      `arm_interface`, `base_interface`, `task_server`, `operator_heartbeat`.
- [ ] Robot description used by `arm_interface` contains the arm:
      `ros2 topic echo /r100_0135/manipulators/robot_description --once --field data | grep -c 'arm_0_joint'`
      (> 0; `real.yaml` names this topic, filled 23 Nov from the topic list of 19 Nov).

## Step 3b — Build the same packages on the laptop VM (operator side)

ROS 2 only exchanges our own message types (`ExecuteTask`, `MoveArm`, `TaskStatus`, `Heartbeat`, …) when
both sides know them, and Jazzy compares a **type hash**: an interface from another commit (for example
`MoveArm` without `path_checked`, #48) gives topics and actions that exist but deliver nothing. So the
laptop VM builds the **same commit** as the robot.

```bash
mkdir -p ~/centaurus_lab_ws/src && tar xzf ~/centaurus-<commit>.tgz -C ~/centaurus_lab_ws/src --strip-components=1
cd ~/centaurus_lab_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select centaurus_interfaces centaurus_coordinator centaurus_tests --parallel-workers 2
source install/setup.bash
ros2 interface show centaurus_interfaces/action/MoveArm | grep path_checked   # same as on the robot
```

- [ ] `centaurus_tests` also uses `moveit_msgs` (not in a plain ROS desktop): `ros2 pkg list | grep -x
      moveit_msgs` on the laptop VM; if missing, `sudo apt install ros-jazzy-moveit-msgs` there (laptop only,
      never on the robot without the team).
- [ ] On both machines `ros2 interface show centaurus_interfaces/action/MoveArm` prints the same fields.
- [ ] `operator_heartbeat` and the scenario scripts are started from this workspace.

## Step 4 — Start the nodes, nothing moves

1. Laptop VM: `ros2 run centaurus_coordinator operator_heartbeat --ros-args --params-file
   <repo>/packages/centaurus_bringup/config/common.yaml` (`ROS_DOMAIN_ID=0`, `rmw_fastrtps_cpp`).
2. Robot: `ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached rviz:=false`.

Expected:

| Node | Expected in this session |
|---|---|
| `arm_interface` | runs; `ArmStatus` at 10 Hz; `in_transport_posture` false (arm on the table); no goal sent |
| `base_interface` | runs; `BaseStatus` with `header.frame_id` = odometry frame; **publishes nothing on `centaurus/cmd_vel` while idle** (D-03) |
| `task_server` | **refuses to start**: `splitter.ridgeback_top_height_m = 0.0 is a placeholder` — correct until the plate value from `Assem39` is in `common.yaml` / `real.yaml` (Gielen) |

- [ ] `ros2 topic hz /centaurus/arm/status` ≈ 10 Hz, `/centaurus/base/status` ≈ 5 Hz.
- [ ] `ros2 topic echo /centaurus/base/status --once`: `moving: false`, `estop` and `watchdog_tripped` as
      expected for the e-stop state.
- [ ] `ros2 topic hz /r100_0135/centaurus/cmd_vel` → **no messages** (nothing commands the base).
- [ ] **From the laptop VM** (FR-1): `ros2 topic list --no-daemon --spin-time 5 | grep -E 'centaurus/|manipulators/'`
      shows our topics and the arm's; `ros2 topic echo /centaurus/arm/status --once` arrives.
- [ ] CPU on the robot with everything running: `top -b -n 1 | head -15`; overruns:
      `journalctl -u clearpath-manipulators --since "10 min ago" | grep -c "Overrun detected"`.
- [ ] Stop with Ctrl+C; `ps aux | grep -E "arm_interface|base_interface|task_server" | grep -v grep` empty.

## Step 5 — T4.2.e rerun in the recommended set-up

Laptop VM cabled to the router (one wireless hop). With Rico's tool from branch `t4.2e-link-stability`
(`scripts/lab/link_stability.py`, merge first or run from that branch), 30 min, nothing moving.

- [ ] Largest gap VM → robot on the operator-heartbeat path: ______ s (config A on 19 Nov: 0.754 s).
- [ ] Decision for `task.operator_heartbeat_timeout_s` (now 0.5 s, proposal): keep 0.5 s if no gap > 0.4 s;
      otherwise at most 0.85 s (stop chain timeout + 0.05 + 0.04 < 1 s, `config_schema` S8a) — by PR, with
      the measurement attached.

## Results

(to be filled in during the session)
