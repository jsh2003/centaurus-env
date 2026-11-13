# CENTAURUS environment inventory

> **Snapshot, not maintained.** Read-only inspection of the cloud VM on 5 Nov 2026, copied unchanged from the team Drive. Later findings: [`2026-11-12_sim_checks.md`](2026-11-12_sim_checks.md), [`2026-11-12_sim_topics.md`](2026-11-12_sim_topics.md) and `CLAUDE.md` §8. Paths such as `scripts/test3_*` and `results/test3/` refer to the VM's local branch `test3-cloud-baseline`, which is not on GitHub (checked 13 Nov 2026).

**Host:** `centaurus-poc` · **Date:** 2026-11-05, 17:28–17:40 (VM clock) · **Scope:** read-only inspection as user `eps`

## How to read this report

| Label | Meaning |
|---|---|
| **[V]** | Verified: observed directly on this machine during this inspection |
| **[C]** | Read from code or config on this machine; the behaviour was not run today |
| **[D]** | Claimed by a document or old log on this machine; not re-checked today |
| **[A]** | Assumption or inference; may be wrong |
| **≠ HANDOVER** | Reality differs from the June 2026 handover description |

**Simulation status:** with your approval, `eps_sim.launch.py` ran once on VNC display `:3`, 17:42:41–17:48:30, and was then shut down. The robot was not commanded and nothing was published by hand. Results are in section 8. `eps_kinova.launch.py`, RViz and MoveIt were not run.

**Limits of this inspection:**
- Workspace and repo searches covered `~/`, `/opt`, `/srv`, `/workspace`, `/ws` and `/root` (the last only if readable). There was no filesystem-wide search.
- `/home/melanie` is not readable by `eps` and was not inspected.
- `~/.vnc/passwd*` and the SSH private key were not opened.
- The GitHub remote could not be reached (section 4).

## Summary

- **The rebuild is present and built.** `~/clearpath_ws` has 72 packages. The last build had 72 of 72 succeed, and all 10 upstream repos match the commits pinned in `centaurus.repos`. **[V]**
- **The handover description is wrong or incomplete in four main ways:**
  - `eps_kinova.launch.py` targets the real arm, not the simulation.
  - Nav2 and AMCL are part of `eps_sim.launch.py`, so "no navigation" is out of date.
  - MoveIt is installed and has generated config, but it does not run in the simulation.
  - The mount link in `robot.yaml` is not the one used by the running robot model.
- **The simulation starts cleanly.** Base and arm controllers and Nav2 all reach `active`, about 2.6 minutes after launch. Motion was not tested today.
- **Navigation has no lidar data.** Nav2 is active, but `/r100_0000/sensors/lidar2d_0/scan` has 0 publishers and 4 subscribers.
- **Biggest open risk:** this clone's last-known remote state is 13 commits behind `test3-cloud-baseline`, including the Test #3 results, and the remote could not be checked.
- **No build failures or missing system dependencies** in the active workspace.

## Differences from the handover description

| Handover claim | Reality | Status |
|---|---|---|
| Workspace `~/clearpath_ws`, config `~/clearpath/robot.yaml` | Both exist. `robot.yaml` is identical to `centaurus-env/config/robot.yaml`. `CLEARPATH_CONFIG` is also set in `.bashrc`. | Matches **[V]** |
| `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` forced | Exported in `.bashrc` line 120 | Matches **[V]** |
| Gazebo warehouse world + RViz | Gazebo runs the `warehouse` world **[V]**. RViz is not started by `eps_sim`; it is a separate `rviz2` command in `.bash_history` **[V]**. | Gazebo matches; **RViz ≠ HANDOVER if read as part of the launch** |
| Both robots in one model | `~/clearpath/robot.urdf.xacro` includes the R100 and `kinova_gen3_7dof` as `arm_0` | Matches **[V]** |
| **Kinova mounted on Ridgeback** | Mounted, but `robot.yaml` says `parent_link: top_link` while the running model uses `default_mount` (`arm_0_base_joint`). `default_mount` is 0.075 m above `riser_link`; `top_link` is 0.205 m below it. | **≠ config [V]**; which link is physically right is unknown |
| Topics under `/r100_0000/...` | True for most nodes and topics. `/clock`, `/diagnostics` and three unnamespaced nodes (`/clock_bridge`, `/cmd_vel_relay`, `/map_to_odom`) are outside it. Namespace comes from the placeholder serial `r100-0000` **[D: README]**. | Mostly matches **[V]** |
| **Kinova launch: `ros2 launch eps_bringup eps_kinova.launch.py`** | The launch file exists, but it includes `kortex_bringup/gen3.launch.py` with `robot_ip` 192.168.1.10 and no fake-hardware option set, plus `mirror_node`. It drives the **real arm**, not the simulated one. | **≠ HANDOVER [C]** |
| **Controllers `joint_state_broadcaster` + `joint_trajectory_controller`** | In simulation the Clearpath stack spawns them, without `eps_kinova`. Active: `joint_state_broadcaster`, `arm_0_joint_trajectory_controller`, and also `platform_velocity_controller` | **≠ HANDOVER (name, origin, third controller) [V]** |
| Motion via FollowJointTrajectory | Action `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory` exists **[V]**; Test #3 reports 20/20 runs with `error_code` 0 **[D]** | Interface matches; motion not run today |
| **Ridgeback: `cmd_vel` only, no navigation** | Base velocity control exists, but Nav2 and AMCL also run and are `active`, with a `navigate_to_pose` action **[V]**. There is no lidar data **[V]**. The recovery log reports a successful `navigate_to_pose` on 2026-09-24 **[D]**. | **≠ HANDOVER** |
| **MoveIt not configured** | Partly out of date. MoveIt is built from source, and `robot.srdf` (group `arm_0`) and `manipulators/config/moveit.yaml` are generated **[V]**. But no `move_group` node or MoveIt action runs in the simulation, `launch_moveit` defaults to `false`, and `robot.yaml` has no MoveIt block **[V]**. | **≠ HANDOVER in part**: config generated, not running |

**Not in the handover description at all:**
- `moveit_display_bridge`, `eps_mirror` and `eps_sim.launch.py`
- `eps_kinova_connect.sh`
- The Robotiq and MoveIt Task Constructor sources

The list above covers only what you pasted; the handover documents themselves were not re-read.

## 1. System

| Item | Value | |
|---|---|---|
| OS | Ubuntu 24.04.5 LTS, kernel 6.8.0-138-generic, x86_64 | **[V]** |
| Host type | KVM guest, hostname `centaurus-poc`, up 54 days | **[V]** |
| Hetzner plan | CX33 | **[D]** |
| CPU | AMD EPYC-Rome, 4 vCPU (1 thread per core) | **[V]** |
| RAM | 7.6 GiB total, about 4.7 GiB available; swap 8 GiB, 1.5 GiB used | **[V]** |
| Disk | `/` 75 GB, 34 GB used, 38 GB free (48%) | **[V]** |
| GPU | Virtio 1.0 GPU only; `nvidia-smi` and `glxinfo` not installed | **[V]** |
| Rendering | Software rendering via llvmpipe | **[D: results/test3/environment.md]** |

**Display: no physical display, but not purely headless.** **[V]**
- Three TigerVNC servers run on `:1`, `:2` and `:3` (ports 5901–5903, localhost only, 1920x1200).
- `:1` is in active use: Firefox runs on it and its log was written today.
- This shell has `DISPLAY=:1.0` and `XDG_SESSION_TYPE=x11`.

## 2. ROS

| Item | Value | |
|---|---|---|
| Distros in `/opt/ros` | `jazzy` only | **[V]** |
| `ROS_DISTRO` | `jazzy` | **[V]** |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | **[V]** |
| `ROS_DOMAIN_ID` | Unset (defaults to 0) | **[V]** |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET`, set by the `ros_environment` package hook, not by `.bashrc` | **[V]** |

`.bashrc` lines 120–124, the only ROS-related additions: **[V]**

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CLEARPATH_CONFIG=$HOME/clearpath/robot.yaml
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
[ -f $HOME/clearpath_ws/install/setup.bash ] && source $HOME/clearpath_ws/install/setup.bash
export PATH="$HOME/.local/bin:$PATH"
```

## 3. Workspaces

### `~/clearpath_ws` (active, sourced by `.bashrc`)

| Item | Value | |
|---|---|---|
| Size | 1.4 GB; `build/`, `install/` and `log/` all exist | **[V]** |
| Packages | 72 per `colcon list`; 72 entries in `install/` match exactly | **[V]** |
| Last build | `build_2026-09-24_08-39-42`: 72 of 72 ended with rc 0 | **[V]** |
| Build flags | `--symlink-install --parallel-workers 2`, `-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF` | **[V]** |
| Earlier build | `build_2026-09-24_08-13-23` failed in `moveit_task_constructor_core` and was interrupted (SIGINT) in `moveit_ros_visualization`; superseded by the build above | **[V]** |
| Stderr in last build | 4 packages: `moveit2_tutorials`, `moveit_py`, `moveit_setup_srdf_plugins`, `moveit_task_constructor_core` **[V]**; described as warnings only **[D]** | |

**Is the build current? Yes, as far as can be checked.**
- The only source file newer than the build is `eps_sim.launch.py` (2026-09-24 15:03). It is symlinked into `install/`, so the change is already in effect. **[V]**
- No `ros-jazzy-*` package was installed, upgraded or removed by apt since the build. **[V]**
- `rosdep check` reports all system dependencies satisfied. **[V]** This does not catch the missing `eps_bringup` dependencies (section 6).

**`src/` contents:** **[V]**

| Entry | Packages or type |
|---|---|
| `eps_bringup`, `eps_mirror`, `moveit_display_bridge` | Symlinks into `~/centaurus-env/packages/` |
| `moveit2` | MoveIt core, planners, ROS, plugins, setup assistant, `moveit_py`, test configs |
| `moveit2_tutorials` | `moveit2_tutorials` |
| `moveit_msgs`, `moveit_visual_tools`, `rviz_visual_tools`, `serial` | One package each |
| `moveit_resources` | Panda, Fanuc, PR2 resources, `dual_arm_panda_moveit_config` |
| `moveit_task_constructor` | `core`, `capabilities`, `demo`, `msgs`, `visualization`, `rviz_marker_tools` |
| `ros2_kortex` | `kortex_api`, `kortex_bringup`, `kortex_description`, `kortex_driver`, 3 MoveIt configs |
| `ros2_robotiq_gripper` | `robotiq_controllers`, `_description`, `_driver`, `_hardware_tests` |

The three Kinova MoveIt configs are `kinova_gen3_6dof_robotiq_2f_85_moveit_config`, `kinova_gen3_7dof_robotiq_2f_85_moveit_config` and `kinova_gen3_lite_moveit_config`. None of them is for an arm without a gripper or for the combined mobile base. **[V, from the names]**

### `~/clearpath_ws_handover` (reference copy, not sourced)

- 2.0 GB, 72 packages, `build/` and `install/` exist; last build 2026-06-02 with 72 of 72 rc 0. **[V]**
- All 10 upstream repos are at the same commits as the active workspace. **[V]**
- The directory is world-writable (`drwxrwxrwx`). **[V]**
- Stray files in `src/`: `2.txt`, `3`, `3.txt`. **[V]**
- `eps_mirror` and `moveit_display_bridge` are identical to `centaurus-env`. `eps_bringup` differs only in `eps_sim.launch.py`, the post-handover Nav2 start fix. **[V; the reason is from git log]**

### Not workspaces

`packages/eps_bringup/launch/` contains stray `build/`, `install/` and `log/` folders committed to `centaurus-env`, dated 2025-11-26. They carry `COLCON_IGNORE`. **[V]** Because of the symlinked install, they also appear under `install/eps_bringup/share/eps_bringup/launch/`. **[V]**

## 4. Git

### `~/centaurus-env`

| Item | Value | |
|---|---|---|
| Remote | `git@github.com:jsh2003/centaurus-env.git` | **[V]** |
| Current branch | `test3-cloud-baseline`, **no upstream configured** | **[V]** |
| Last commit | `98d40ad`, 2026-10-20, "Record Test #3 cloud baseline: two series of 10 runs on CX33" | **[V]** |
| Working tree | Clean, no stash | **[V]** |
| `main` | `cb1cd76`, ahead of `origin/main` by 11 | **[V]** |
| `origin/main` (local ref) | `d580943`, 2026-09-12 | **[V]** |

**Does the local state match GitHub? Unknown.**
- `git ls-remote` failed with `Permission denied (publickey)`. The SSH agent holds no keys, `gh` is not installed, and `~/.ssh/config` points to `~/.ssh/github`. **[V]**
- The failure also tried `ssh_askpass`, which suggests a passphrase-protected key that needs a terminal. **[A]**
- This clone's last-known remote state is 11 commits behind `main` and 13 behind `test3-cloud-baseline`. **[V]** No push from this clone has updated that ref, so they are probably unpushed from here, but they may have reached GitHub another way. **[A]**

**Local match with the repo:**
- The `eps_*` and bridge packages in `src/` are symlinks into this repo. **[V]**
- `~/clearpath/robot.yaml` is identical to `config/robot.yaml`. **[V]**
- Other `~/clearpath` files are not in the repo. Generated by `clearpath_gz` **[D]**; the world and map copies are unused **[D]**.

### Upstream repos in `~/clearpath_ws/src`

All 10 are on a detached HEAD at the commit pinned in `centaurus.repos`, so "branch" is `HEAD` in every row. **[V]**

| Repo | Remote | Last commit | Uncommitted |
|---|---|---|---|
| `moveit2` | `moveit/moveit2` | `4cbeb9b97` 2025-10-21 | Untracked `moveit_ros/tests/COLCON_IGNORE` (intended) |
| `moveit2_tutorials` | `moveit/moveit2_tutorials` | `27b5ed0` 2025-06-30 | None; real-arm patch **not** applied (intended) |
| `moveit_msgs` | `moveit/moveit_msgs` | `a76e0d6` 2025-07-15 | None |
| `moveit_resources` | `moveit/moveit_resources` | `595f04e` 2025-06-11 | None |
| `moveit_task_constructor` | `moveit/moveit_task_constructor` | `44d6e1a1` 2025-10-15 | 3 files; same changes as `patches/moveit_task_constructor-158908ab-pybind11-order.patch` |
| `moveit_visual_tools` | `moveit/moveit_visual_tools` | `89aa0b6` 2025-02-01 | None |
| `ros2_kortex` | `Kinovarobotics/ros2_kortex` | `cafe348` 2025-11-04 | None |
| `ros2_robotiq_gripper` | `PickNikRobotics/ros2_robotiq_gripper` | `12e6232` 2025-03-14 | None |
| `rviz_visual_tools` | `PickNikRobotics/rviz_visual_tools` | `8ff8cf3` 2025-10-12 | None |
| `serial` | `tylerjw/serial` | `d8d1606` 2022-02-13 | None |

MTC submodules, both clean at a detached HEAD: `core/python/pybind11` (`f4bc71f9`) and `core/src/scope_guard` (`71a0452`).

### Repos in `~/clearpath_ws_handover/src`

The same 10 repos and 2 submodules at the same commits, on branches `main` or `ros2` that are level with their local upstream refs. **[V]**

`git status` shows many modified files, up to 21 per repo. Ignoring file-mode changes, the sampled repos show: **[V]**

| Repo | Remaining changes |
|---|---|
| `moveit2_tutorials` | `doc/tutorials/quickstart_in_rviz/launch/demo.launch.py` (the real-Kinova change) |
| `moveit2` | `moveit_ros/tests/COLCON_IGNORE` (untracked) |
| `moveit_task_constructor`, `ros2_kortex`, `serial`, `rviz_visual_tools` | None |

The other repos and submodules were not rechecked this way.

`~/clearpath` is not a git repo. **[V]**

## 5. Installed packages

532 `ros-jazzy-*` packages are installed. **[V]** Apt source: `ros2.sources`.

| Component | Installed | Where it resolves | |
|---|---|---|---|
| MoveIt | Apt **2.12.4** and source **2.14.1** (`main` at `4cbeb9b97`) | `moveit_core`, `moveit_ros_move_group`, `moveit_configs_utils` → workspace | **[V]** |
| `moveit_msgs` | Apt 2.6.0 and source 2.7.1 | Workspace | **[V]** |
| Nav2 | `navigation2` and related, 1.3.13 | `/opt/ros/jazzy` | **[V]** |
| ros2_control | `ros2-control` 4.48.0, `ros2-controllers` 4.42.1, `gz-ros2-control` 1.2.20 | `/opt/ros/jazzy` | **[V]** |
| Kortex/Kinova | **No apt package**; source `ros2_kortex` 0.2.3 | Workspace | **[V]** |
| Kinova in Clearpath | `kinova_gen3_7dof` URDF and SRDF xacro in `clearpath_manipulators_description` | `/opt/ros/jazzy` | **[V]** |
| Clearpath | `clearpath-simulator`, `-gz`, `-generator-gz` 2.9.4; `-common` and others 2.9.15; `-config` 2.9.6; `-nav2-demos` 2.8.1; `-viz` 2.9.1 | `/opt/ros/jazzy` | **[V]** |
| Ridgeback | **No package named `ridgeback`**; platform type `r100` comes from Clearpath packages | `/opt/ros/jazzy` | **[V]** |
| ros_gz | 1.0.24 | `/opt/ros/jazzy` | **[V]** |
| Gazebo | Gazebo Sim **8.15.0** (Harmonic), from ROS vendor packages | `/opt/ros/jazzy/opt/...` | **[V]** |
| Robotiq | Apt `robotiq-description` 0.0.1 and source | Workspace | **[V]** |
| RMW | `fastrtps` 8.4.4, `cyclonedds` 2.2.4, `zenoh` 0.2.10 | `/opt/ros/jazzy` | **[V]** |

## 6. Our own packages

All three have placeholder metadata (`TODO` descriptions and licences; maintainer `hyojun`). There are no YAML, RViz or URDF config files in any of them. **[V]**

### `eps_bringup` (ament_cmake, launch only)

The only install rule is `launch/`. **`package.xml` declares no run dependencies**, although the launch files need `clearpath_gz`, `clearpath_nav2_demos`, `kortex_bringup`, `tf2_ros`, `topic_tools` and `eps_mirror`. **[V]**

**`launch/eps_sim.launch.py`** **[C]** starts:
1. `clearpath_gz/simulation.launch.py` with `config: ~/clearpath/robot.yaml`
2. `clearpath_nav2_demos/localization.launch.py` (AMCL)
3. A static `map → odom` TF on `/r100_0000/tf`
4. `clearpath_nav2_demos/nav2.launch.py`, only after the `ros_gz_sim create` spawner exits successfully
5. A `topic_tools` relay from `/r100_0000/cmd_vel_smoothed` to `/r100_0000/platform/cmd_vel`

**`launch/eps_kinova.launch.py`** **[C]** starts:
1. `kortex_bringup/gen3.launch.py` with `robot_ip` 192.168.1.10, `dof` 7, `launch_rviz` true
2. `mirror_node`

It has **no launch argument for simulation mode or for the robot IP**.

### `eps_mirror` (ament_python)

Executable `mirror_node` **[V]**. Behaviour **[C]**:
- Subscribes to `/display_planned_path` (`DisplayTrajectory`) and `/eps_arm/cmd` (`JointTrajectory`). Takes the first trajectory from a `DisplayTrajectory`.
- Publishes every trajectory to **both** `/r100_0000/arm_0_joint_trajectory_controller/joint_trajectory` (names with `arm_0_`) and `/joint_trajectory_controller/joint_trajectory` (without the prefix).
- All four topics are parameters. There is no launch file of its own beyond `eps_kinova`.

### `moveit_display_bridge` (ament_python)

Executable `display_to_eps_cmd` **[V]**. Subscribes to `/display_planned_path`, adds the `arm_0_` prefix, and publishes to `/eps_arm/cmd`. Topics are hardcoded. **[C]** No launch file in the repo starts it. **[V]**

### Behaviour worth checking (from reading the code)

- **A plan may move the robot.** `mirror_node` turns `/display_planned_path` into commands. MoveIt publishes there when planning, so a plan could cause motion without an Execute step. **[C for the node; A for MoveIt timing]**
- **Double commands.** If `mirror_node` and `display_to_eps_cmd` run together, one MoveIt plan reaches `mirror_node` twice. **[C]**
- **No sim/real separation.** `mirror_node` always publishes to both targets, including the real-arm topic. **[C]**

### `centaurus-env` extras

| Path | Purpose |
|---|---|
| `setup.sh` | Environment setup; the logs in `~/centaurus-setup-logs/` show its steps finishing |
| `scripts/vnc.sh` | Starts or stops the VNC desktop on `:1`; its 1920x1080 setting differs from the running 1920x1200 |
| `scripts/eps_kinova_connect.sh` | Real-robot helper: disables `ufw`, reconfigures `enp0s3`, launches the arm. **This machine has `eth0`, and the repo README says not to run it as is.** |
| `scripts/test3_*` | Test #3 runner, series wrapper, analysis |
| `results/test3/` | Test #3 results; the report says 20/20 runs passed under proposed criteria not yet approved **[D]** |
| `patches/` | Two patches: real-arm tutorial (not applied), MTC pybind11 fix (applied) |

## 7. Docker, tmux, running processes

| Item | Finding | |
|---|---|---|
| Docker/Podman | **Not installed**; no containers or images | **[V]** |
| `~/ros1_ros2_bridge_docker/` | Contains only a `Dockerfile` (`FROM ubuntu:20.04`); no image is built on this machine | **[V]** |
| tmux (`eps`) | No sessions | **[V]** |
| tmux (other user) | `melanie` has session `build`, 2 days 8 hours old, running only `bash` at 0% CPU | **[V]** |
| ROS/Gazebo processes | **None running** before the simulation run or after it, no ROS 2 daemon | **[V]** |
| VNC | 3 servers, `:1`–`:3`, running about 42 days | **[V]** |
| Other | Firefox and 2 `claude` processes as `eps` | **[V]** |
| Stale data | `/dev/shm` had 198 entries (20 MB) before the run, the ones listed being leftover `fastrtps_*` files, and 185 after it; `~/.ros` is 5.9 GB | **[V]** |

## 8. Simulation runtime

Everything in this section is **[V]**, from one run of `ros2 launch eps_bringup eps_sim.launch.py` with `DISPLAY=:3`, unless labelled otherwise. The robot sat idle, and RViz was not running. The system is no longer running, so these lists are a snapshot.

### Startup and performance

| Item | Value |
|---|---|
| Launch to Nav2 "Managed nodes are active" | 156 s |
| Real-time factor | 0.89 (27.1 s simulated in 30.4 s wall time, robot idle) |
| Load average | 12.7 on 4 vCPU at the end of capture |
| Memory available during the run | About 2.8 GiB of 7.6 GiB |
| Top CPU users early in the run | `gz sim gui` 183%, `gz sim server` 58% (one `top` sample) |

The real-time factor is from one 30-second window, so treat it as indicative. It is not comparable with the Test #3 figures, which were measured during motion with RViz running.

### Controllers (`/r100_0000/controller_manager`)

| Controller | Type | State |
|---|---|---|
| `arm_0_joint_trajectory_controller` | `joint_trajectory_controller/JointTrajectoryController` | active |
| `platform_velocity_controller` | `mecanum_drive_controller/MecanumDriveController` | active |
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | active |

Arm joints `arm_0_joint_1` to `_7` have position and velocity command interfaces claimed. All four wheel velocity interfaces are claimed.

### Nav2 lifecycle

`amcl`, `map_server`, `controller_server`, `planner_server` and `bt_navigator` are all `active [3]`.

### Nodes (41)

| Group | Nodes |
|---|---|
| Not namespaced | `/clock_bridge`, `/cmd_vel_relay`, `/map_to_odom` |
| Control | `controller_manager`, `gz_ros_control`, `arm_0_joint_trajectory_controller`, `platform_velocity_controller`, `joint_state_broadcaster` |
| Platform | `robot_state_publisher`, `ekf_node`, `twist_mux`, `twist_server_node`, `joy_node`, `teleop_twist_joy_node`, `cmd_vel_bridge`, `odom_base_tf_bridge` |
| Sensors | `imu_0_gz_bridge`, `sensors/imu_1_gz_bridge`, `imu_1_static_tf`, `imu_filter_madgwick` |
| Localization | `amcl`, `map_server`, `lifecycle_manager_localization` |
| Nav2 | `bt_navigator`, `bt_navigator_navigate_through_poses_rclcpp_node`, `bt_navigator_navigate_to_pose_rclcpp_node`, `controller_server`, `planner_server`, `smoother_server`, `behavior_server`, `velocity_smoother`, `waypoint_follower`, `collision_monitor`, `docking_server`, `route_server`, `global_costmap/global_costmap`, `local_costmap/local_costmap`, `lifecycle_manager_navigation` |
| Helper | 3 `transform_listener_impl_*` |

All are under `/r100_0000/` except the first row.

**Not running:** `move_group`, `mirror_node`, `display_to_eps_cmd`, the Kortex driver, RViz.

### Actions (18), all under `/r100_0000/`

| Group | Actions |
|---|---|
| Arm | `arm_0_joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`) |
| Navigation | `navigate_to_pose`, `navigate_through_poses`, `follow_path`, `follow_waypoints`, `follow_gps_waypoints`, `compute_path_to_pose`, `compute_path_through_poses`, `smooth_path` |
| Route | `compute_route`, `compute_and_track_route` |
| Behaviours | `assisted_teleop`, `backup`, `drive_on_heading`, `spin`, `wait` |
| Docking | `dock_robot`, `undock_robot` |

### Topics (115)

The topic count also includes Nav2 costmap, lifecycle `transition_event` and statistics topics. The ones that matter for integration:

| Topic | Type | Publishers / subscribers |
|---|---|---|
| `/r100_0000/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 3 / 1 |
| `/r100_0000/platform/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 2 / 2 |
| `/r100_0000/cmd_vel_smoothed` | `geometry_msgs/msg/TwistStamped` | 1 / 2 |
| `/r100_0000/arm_0_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 0 / 1 |
| `/r100_0000/sensors/lidar2d_0/scan` | `sensor_msgs/msg/LaserScan` | **0 / 4** |

Other topics present (types as listed by ROS):
- **Motion and state:** `platform/odom`, `platform/odom/filtered`, `platform/joint_states`, `dynamic_joint_states`, `platform/emergency_stop`, `platform/safety_stop`
- **Frames and model:** `tf`, `tf_static`, `robot_description`
- **Sensors:** `sensors/imu_0/data`, `data_raw`, and the same for `imu_1`
- **Navigation:** `map`, `amcl_pose`, `particle_cloud`, `initialpose`, `goal_pose`, `plan`, `plan_smoothed`
- **Global:** `/clock`, `/diagnostics`, `/parameter_events`, `/rosout`, `/trajectories`

**Absent:** `/display_planned_path`, `/eps_arm/cmd`, `/joint_trajectory_controller/joint_trajectory`, `/r100_0000/scan`. These are expected to be missing, because `mirror_node` and MoveIt are not running.

### Log findings

| Message | Count | Note |
|---|---|---|
| `[ERROR] Couldn't open joystick /dev/input/ps4` | 1 distinct, retrying | Expected on a VM with no joystick **[A]** |
| `Error parsing the limits ... [min: '{-2*pi}' and max: '{2*pi}']` from ros2_control | Repeated | Also in the Test #3 logs. Controllers still activate; effect on joint limits unknown |
| `IMU sensor 'imu_0'/'imu_1' not found in hardware_info` | 2 each | |
| `The IMU seems to be in free fall` | 13 | Timing and cause not investigated |
| MoveIt `visual geometry but no collision geometry` for platform links | Several | From SRDF generation |
| Docking `Dock database filepath nor dock parameters set` | 1 | Docking is not configured |
| Deprecation warnings: `controller_manager` remapping, `static_transform_publisher` arguments | Some | |

There was no `process has died` before shutdown.

### Shutdown

- SIGINT to `ros2 launch` left 34 processes running after about 60 s. The cause was not determined; running it as a background job in a script may be a factor. **[A]**
- SIGTERM to the process session stopped all 34 within 10 s. SIGKILL was sent too, but nothing was left to kill.
- The ROS 2 daemon that the capture started was stopped. A check afterwards found no ROS or Gazebo processes left.

Raw captures, in the session scratchpad: `/tmp/claude-1000/-home-eps/679dd1c4-6198-4147-8db8-184e668037cb/scratchpad/sim/`. That location is temporary; ask if you want them kept.

## Open issues

### Broken or failed

No failed build or missing system dependency in the active workspace, and no node died during the simulation run. **[V]** Items that will not work as written:

1. **`eps_kinova.launch.py` cannot work on this machine.** It targets `192.168.1.10`, which this host is not expected to reach. **[C; A for reachability]** `.bash_history` passes `use_sim_time:=true`, but neither `eps_kinova.launch.py` nor `gen3.launch.py` declares it. **[V]**
2. **`eps_kinova_connect.sh` does not fit this host.** It names `enp0s3`, and the host has `eth0`. It would also disable the firewall. **[V]**

### To check or decide

3. **Unpushed work (highest priority).** Confirm `test3-cloud-baseline` and `main` are on GitHub. Run in this session: `! git -C ~/centaurus-env ls-remote origin`
4. **Mount link mismatch.** `robot.yaml` asks for `top_link`, but the running model mounts the arm on `default_mount`, 0.28 m higher. **[V]** The `parent_link` key is probably ignored by `clearpath_config`. **[A]** Decide which position matches the real robot, because it affects reach and collision checks.
5. **MoveIt does not run on the combined robot.** No `move_group` runs in the simulation **[V]**, so RViz's `/move_group` remap in `.bash_history` has no server behind it unless MoveIt is started separately **[A]**. Whether MoveIt can plan for this robot is untested.
6. **Two MoveIt versions.** Source 2.14.1 from `main` overlays apt 2.12.4, and binary Clearpath packages may expect the apt one. ABI compatibility is not established. The recovery log leaves this open too. **[D]**
7. **Navigation without lidar.** `lidar2d` is commented out in `robot.yaml`, and the scan topic has 0 publishers and 4 subscribers. **[V]** Without scans, AMCL cannot correct position and the costmaps get no live obstacles, so the base probably navigates on odometry and the static map alone. **[A]** AMCL normally also publishes `map → odom`, which `eps_sim` publishes statically too. **[A]** The 2026-09-24 navigation success should be read with this in mind.
8. **Possible collision-monitor bypass.** `/r100_0000/platform/cmd_vel` has 2 publishers. **[V]** They are probably `twist_mux` and `cmd_vel_relay`. If so, the relay sends Nav2 commands from `cmd_vel_smoothed` straight to the platform, skipping `collision_monitor` and `twist_mux`. **[A]** Publisher names were not captured.
8a. **Trajectory routing.** See "Behaviour worth checking" in section 6. Important before any real-arm use.
8b. **ros2_control limit parse errors** (`{-2*pi}`, section 8). Controllers activate, but the effect on arm joint limits is unknown.
8c. **Long startup.** Nav2 is ready 156 s after launch; the recovery log attributes most of it to SRDF regeneration on every launch. **[D]**
9. **Unpinned apt packages.** 404 ROS packages can be upgraded. They are not installed yet, but the overlay was built against the current versions, so a mass upgrade could break it. A rebuild from `setup.sh` today would also get newer versions than this machine has. **[V for count; A for effect]**
10. **Missing `eps_bringup` dependencies** in `package.xml` (section 6). `rosdep` cannot see them.
11. **Placeholder config in `robot.yaml`.** Serial `r100-0000` and a workspace path that does not exist; the README says the real unit is R100-0135. **[D]**
12. **Stale docs.** The README still says `setup.sh` has not completed a full run, but the recovery log and setup logs show its steps completing. **[D]**
13. **Cleanup candidates.** Committed `launch/build`, `install` and `log` folders; duplicate reports and guides in `~/Desktop` and `~/Downloads`; leftover `/dev/shm` files; 5.9 GB in `~/.ros`.

### Security and shared use

14. **`~/.vnc/passwd.txt` exists**, 9 bytes, mode 600. The `vnc.sh` comments describe it as the VNC password file. Not opened. **[V for the file]**
15. **Second user.** `melanie` is logged in with a tmux session called `build`. If that user runs ROS with the default domain 0, it would share discovery with this account. **[A]** Worth asking whether there is a workspace in `/home/melanie`, which this report could not see.
16. **`~/clearpath_ws_handover` is world-writable.** **[V]**

## Side effects of this inspection

The brief said to change nothing. These changes were caused by the inspection. No source, config, `.bashrc` or git content was edited, and no files were removed.

| Change | Cause |
|---|---|
| `~/clearpath_ws/log/`: new `list_2026-11-05_17-34-39`, `list_2026-11-05_17-34-39_2`, `list_2026-11-05_17-35-20`, new `latest_list`, `COLCON_IGNORE` timestamp | `colcon list` |
| `~/clearpath_ws/log/latest` now points to `latest_list` instead of `latest_build` | `colcon list` |
| `~/clearpath_ws_handover/log/`: new `list_2026-11-05_17-34-40`, new `latest_list`, `COLCON_IGNORE` timestamp; `latest` now points to `latest_list` | `colcon list` |
| `~/.ros/log/2026-11-05-17-36-50-238480-centaurus-poc-1330812/`; `~/.ros/log/latest` updated | `ros2 launch --show-args` |
| `~/clearpath_ws_handover/src/moveit2/.git/` directory timestamp; the index itself is unchanged | `git status` |
| `/tmp/tmux-1000/` directory timestamp | `tmux ls` |
| `~/inventory.md` | This report (requested) |
| Session scratch files | Checksums, a `~/clearpath` backup, working lists and sim captures in the session scratchpad |

**Caused by the approved simulation run:**

| Change | Detail |
|---|---|
| `~/clearpath` | 22 generated files rewritten with new timestamps, but **content is identical**: checksums and a full `diff -r` both show no difference, ignoring `__pycache__`. `robot.yaml` was not touched. |
| `~/.gz`, `~/.sdformat` | New Gazebo session log `~/.gz/sim/log/2026-11-05T17:42:43.392072043/`; `auto_default.log`, `ogre2.log`, `sdformat.log` updated |
| `~/.ros/locks/ros2-control-controller-spawner.lock` | Timestamp updated. ROS node logs went to the scratchpad, not `~/.ros/log` |
| `/tmp` | About 25 leftover files, such as `launch_params_*` |
| `/dev/shm` | 198 → 185 entries; 66 are from this run, and older ones were removed, probably by Fast DDS clean-up **[A]** |

No file in `~/centaurus-env`, `~/clearpath_ws/src` or `~/clearpath_ws/install` changed during the run, and `centaurus-env` is still clean. **[V]**

To undo the two `latest` links and remove the new log folders, ask for it or run:

```bash
cd ~/clearpath_ws/log && rm -r list_2026-11-05_* latest_list && ln -sfn latest_build latest
cd ~/clearpath_ws_handover/log && rm -r list_2026-11-05_* latest_list && ln -sfn latest_build latest
```

The original `latest` target in the handover workspace was not recorded before it changed, so `latest_build` there is an assumption. `latest_list` may also have existed before in that workspace; a pre-existing `list_*` folder was not seen. **[A]**
