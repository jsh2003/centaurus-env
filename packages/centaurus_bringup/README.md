# centaurus_bringup (SD5.1 / D4 — one launch, two targets, and the Digital Twin)

Owner role: bringup / common ROS 2 environment (Hof, with Lartey for the Digital Twin).
Requirements: FR-1, FR-2 (same code, one launch parameter selects the target), VR-1, DR-2.

```bash
# Digital Twin: Gazebo (headless) + Clearpath stack + move_group + our three nodes, no Nav2
ros2 launch centaurus_bringup centaurus_sim.launch.py                    # headless:=true default
ros2 launch centaurus_bringup centaurus_sim.launch.py headless:=false rviz:=true
# Our three nodes only (the robot, or a sim that is already running)
ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached   # lab, humans only
ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=unattached # Kinova on the bench
ros2 launch centaurus_bringup centaurus_sim.launch.py --show-args
```

**Never run any of these from CI.** Nothing here starts Nav2/AMCL or connects to the Kinova.

## Old command → new command (eps_bringup is retired)

| Before (until 19 Nov) | Now |
|---|---|
| `ros2 launch eps_bringup eps_sim.launch.py` (Gazebo GUI + Clearpath + **Nav2 + AMCL + map server + `cmd_vel_relay`**, setup `~/clearpath`) | `ros2 launch centaurus_bringup centaurus_sim.launch.py` (headless Gazebo + Clearpath + move_group + our nodes, setup from Git; no Nav2, no relay) |
| `ros2 launch clearpath_manipulators moveit.launch.py setup_path:=$HOME/clearpath/ use_sim_time:=true` by hand | started by `centaurus_sim.launch.py` after the spawn (`moveit:=true`, default) |
| `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` next to the sim | included by `centaurus_sim.launch.py` (`nodes:=true`, default) |
| `eps_kinova.launch.py`, `scripts/eps_kinova_connect.sh` (never to be run) | gone; the arm driver on the robot belongs to the Clearpath robot bringup (ADR-008 Route B); bench: `docs/2026-11-13_kinova-docker-real-arm.md` |

What `eps_sim.launch.py` had and the new launch deliberately does not: AMCL / map server / Nav2 /
the static `map → odom` (navigation is out of scope, §6.3) and the `cmd_vel_relay`, which forwarded Nav2
into `platform/cmd_vel` past `twist_mux` and its stop locks (ADR-006). The world (`warehouse`) and the
spawn pose (0, 0, 0) are the same; `x`, `y`, `yaw`, `world` are launch arguments.

## Clearpath setup (sim) — versioned in Git since 19 Nov

The Clearpath stack builds the robot from a *setup directory* (`robot.yaml` + files the Clearpath
generators write). Until 19 Nov the sim used `~/clearpath/`, shared with Melanie: `setup.sh` had copied
the repository's `config/robot.yaml` there once, and every launch regenerated the directory in place.

- **Source (in Git):** `clearpath/sim/robot.yaml` of this package (installed to
  `share/centaurus_bringup/clearpath/sim/`).
- **Setup directory (generated, per user):** `~/.ros/centaurus/clearpath_sim/`. `centaurus_sim.launch.py`
  copies `robot.yaml` there before every start (only if it changed) and the Clearpath spawn launch runs
  the four generators into it. Never edit files there; edit the source and relaunch.
- **Differences to the old `~/clearpath/robot.yaml` (= `config/robot.yaml`, now removed):** same content incl.
  the ADR-012 blocks (own `twist_mux` input `centaurus/cmd_vel`, priority 5; wheel controller limit ±0.1 per
  axis); the arm mount is written as `parent: default_mount` (what the sim always used — the old `parent_link: top_link` was ignored
  by `clearpath_config`, ADR-008); the commented lidar and the robot's workspace path were dropped. The
  resulting robot model is the same as the 18 Nov sim.

### Get the setup after a pull (Melanie's account on the VM, or a team laptop with ROS 2 Jazzy + Clearpath)

```bash
cd ~/centaurus-env && git pull
cd ~/clearpath_ws && colcon build --symlink-install --packages-up-to centaurus_bringup centaurus_tests
source install/setup.bash
ros2 run centaurus_bringup clearpath_setup --generate    # copy robot.yaml, run the generators, check
```

Expected output: `wrote: /home/<you>/.ros/centaurus/clearpath_sim/robot.yaml` (or `unchanged`) and
`OK: setup complete in ...`. The check looks for the generated URDF/SRDF/launch/parameter files and for
`centaurus/cmd_vel` in `platform/config/twist_mux.yaml` and `max_velocity: 0.1` in `control.yaml`. The
same happens automatically in `centaurus_sim.launch.py`, so this step is only needed to check a machine.
A laptop needs the packages `clearpath_gz`, `clearpath_generator_gz`, `clearpath_manipulators`,
`ros_gz_sim`, `ros_gz_bridge` (all from the Clearpath / ROS 2 Jazzy apt repositories).

`~/clearpath/` can still be used for experiments by hand, but nothing of CENTAURUS reads it any more;
`clearpath_setup` refuses to write into it.

## Files

| File | Content |
|---|---|
| `launch/centaurus_sim.launch.py` | The Digital Twin: setup preparation, Gazebo (`headless`), `/clock` and ground-truth bridges, Clearpath spawn, then `move_group` and `centaurus.launch.py target:=sim` |
| `launch/centaurus.launch.py` | Arguments `target` (sim/real), `mount` (attached/unattached; unattached only for real), `rviz`, `nodes`; starts the three nodes |
| `centaurus_bringup/clearpath_setup.py` | `prepare_setup`, `run_generators`, `check_setup`; console script `clearpath_setup` |
| `clearpath/sim/robot.yaml` | Source of the sim's Clearpath setup (see above) |
| `config/common.yaml` | Our interface names (`/centaurus/...`), limits (0.1 m/s, 8 s, 0.1 rad/s, software joint limits), tolerances, controller, watchdog, splitter values shared by both targets |
| `config/sim.yaml` | Verified Digital Twin names (`/r100_0000/...`), sim geometry (from TF and Gazebo, 19 Nov), `named_poses_verified: true`, ground-truth topic |
| `config/real.yaml` | Verified R100-0135 names; arm geometry `0.0` placeholders (Assem39, open) → start refused; `named_poses_verified: false` |
| `config/real_unattached.yaml` | Overlay for `mount:=unattached`: standalone Kortex names (13 Nov) |
| `config/mount_attached.yaml` | Empty overlay for `mount:=attached` |
| `config/named_poses.yaml` | `transport` (Retract with J4 = −144°) and `home` (Kinova Home), J3 = π |
| `rviz/centaurus.rviz` | Fixed frame `odom`, grid, robot model (base + arm), TF |
| `test/test_bringup_config.py` | Config tests: files load, sim/real have the same keys (FR-2), hard limits, cmd_vel is the twist_mux input, poses gated per target and inside the software limits, real geometry placeholder, launch arguments |

## Safety by configuration

- Empty names mean **TODO VERIFY** (CLAUDE.md §2: never invent a name). `task_server` validates the
  merged parameters with `centaurus_coordinator.core.config_schema` and **refuses to start** while a
  required name is empty or a geometry value is the `0.0` placeholder — so `target:=real` cannot run before
  the arm names and Jean's Assem39 geometry are in `real.yaml`.
- `arm_interface` refuses every named pose while `arm.named_poses_verified` is false for the target (VR-1),
  and then never reports the transport posture (SR-6).
- `base.cmd_vel_topic` is the `twist_mux` **input**; `.../platform/cmd_vel` is refused.

## Done when (D4 / SD5.6)

Done for the sim on 19 Nov: `centaurus_sim.launch.py` brings up the Digital Twin without Nav2 and the
scenario scripts of `centaurus_tests` pass against it. Open: `target:=real` once the TODO VERIFY names and
the geometry are filled in on the lab machine.
