# centaurus-env

Version-controlled rebuild of the CENTAURUS robot development environment:
the project-specific ROS 2 packages, configuration and scripts that exist
**only** in the spring 2026 handover VM, plus the pinned list of upstream
sources needed to reconstruct the rest.

**Platform:** Clearpath Ridgeback (R100) with a top-mounted Kinova Gen3 7-DOF arm
**ROS distribution:** ROS 2 Jazzy (Ubuntu 24.04, x86_64)
**Status:** work in progress — the environment rebuild is not yet validated end to end.

---

## Purpose

The project was handed over as a single 17 GB VirtualBox image
(`EPS_Robot_Simulator.ova`). That medium has three problems:

1. **It does not run on ARM hardware.** VirtualBox on Apple Silicon refuses x86
   guests outright (`VBOX_E_PLATFORM_ARCH_NOT_SUPPORTED`), so the environment is
   unusable for part of the team.
2. **It cannot be inspected, diffed or selectively reused.** There is no history,
   no way to see what the previous team changed, and no way to take one package
   without taking all 17 GB.
3. **It mixes irreplaceable work with reproducible work.** Roughly 2 GB of the
   image is upstream source and build output that anyone can fetch or regenerate;
   only a few megabytes are actually unique to this project.

This repository fixes all three. It contains **only what does not exist anywhere
else**, and records everything else as pinned upstream references. The handover
medium becomes a few megabytes of text that clones in seconds, instead of a disk
image that cannot be opened on half the team's machines.

The contents were extracted from the `.ova` read-only with `libguestfs`, without
ever booting it. The full recovery procedure, the findings that are not in the
handover documentation, and the defects found along the way are recorded in
[`docs/2026-09-12_handover-recovery-log.md`](docs/2026-09-12_handover-recovery-log.md).

---

## Contents

```
centaurus-env/
├── setup.sh                        # full environment setup (the deliverable)
├── Dockerfile.kinova               # real Kinova Gen3 driver in Docker (x86_64 / Apple Silicon)
├── centaurus.repos                 # pinned upstream sources (see below)
├── patches/                        # local changes found in the VM's upstream clones
├── config/
│   └── robot.yaml                  # Clearpath robot description
├── packages/
│   ├── eps_bringup/                # launch files: simulation and real-arm bringup
│   ├── eps_mirror/                 # trajectory mirroring, sim + real
│   └── moveit_display_bridge/      # MoveIt DisplayTrajectory → unified command topic
├── scripts/
│   ├── eps_kinova_connect.sh       # one-click network setup + real-robot bringup
│   └── vnc.sh                      # localhost-only VNC desktop for Gazebo/RViz
└── docs/
    ├── 2026-09-12_handover-recovery-log.md
    └── 2026-11-13_kinova-docker-real-arm.md
```

### `config/robot.yaml`

The Clearpath configuration that drives the whole simulation: platform type
(`r100`), hosts, ROS namespace, sensors and the mounted Kinova arm. Consumed via
the `CLEARPATH_CONFIG` environment variable and by `clearpath_gz`.

> **Caveat:** this file still carries template placeholders. `serial_number` is
> `r100-0000` while the actual unit is R100-0135, the `offboard-computer` IP
> matches no known host, and the listed workspace path does not exist. The
> namespace `/r100_0000/...` used throughout the launch files and nodes is derived
> from that placeholder serial, so renaming it is not a local change. The entire
> `lidar2d` sensor block is commented out — relevant to the Nav2 / LiDAR backlog
> item. See §2.7 of the recovery log.

### `packages/eps_bringup` (ament_cmake)

Launch-file-only package. Two entry points:

| Launch file | Brings up |
|---|---|
| `eps_sim.launch.py` | Clearpath Gazebo simulation, AMCL localization, static `map → odom` TF, the Nav2 stack, and a `cmd_vel` relay from `/r100_0000/cmd_vel_smoothed` to `/r100_0000/platform/cmd_vel` (without the relay the robot plans paths but never moves) |
| `eps_kinova.launch.py` | The **real** Kinova Gen3 via the Kortex driver at `192.168.1.10`, plus `mirror_node` |

Note that `eps_sim.launch.py` reads `robot.yaml` from `~/clearpath/robot.yaml`,
not from this repository — `config/robot.yaml` must be copied or linked there.

> The `launch/` directory also contains `build/`, `install/` and `log/`
> subdirectories: stray colcon artifacts that were committed as part of the
> initial import. They are inert (each carries a `COLCON_IGNORE` marker) and are
> kept for now only because they date the original build (2025-11-26).

### `packages/eps_mirror` (ament_python)

`mirror_node` — the abstraction layer between one command topic and two backends.
It subscribes to MoveIt's `/display_planned_path` **and** to a plain
`/eps_arm/cmd`, normalises joint names, and publishes the same trajectory to both
targets simultaneously:

* simulation: `/r100_0000/arm_0_joint_trajectory_controller/joint_trajectory` (names prefixed `arm_0_`)
* real arm: `/joint_trajectory_controller/joint_trajectory` (prefix stripped)

All four topics are ROS parameters, so the node can be retargeted without editing
code. This package is significant: it already implements the sim/real
command-routing pattern that the project backlog lists as an open objective.

### `packages/moveit_display_bridge` (ament_python)

`display_to_eps_cmd` — converts MoveIt's `moveit_msgs/DisplayTrajectory` on
`/display_planned_path` into a plain `trajectory_msgs/JointTrajectory` on
`/eps_arm/cmd`, applying the same `arm_0_` naming convention.

The two nodes overlap: `mirror_node` also subscribes to `/display_planned_path`
directly, so the bridge is only needed when something else should consume
`/eps_arm/cmd`. The intended pipeline is:

```
MoveIt (Plan / Plan+Execute)
        │
        ▼
/display_planned_path  (DisplayTrajectory)
        │
        ▼
[display_to_eps_cmd]  ──►  /eps_arm/cmd  (JointTrajectory)
        │
        ▼
   [mirror_node]
        │
   ┌────┴────┐
   ▼         ▼
Gazebo    real Kinova Gen3
```

### `scripts/eps_kinova_connect.sh`

Undocumented "one-click launch" recovered from the VM (it lived outside `src`, so
it is absent from every handover document). It configures the host interface for
the robot subnet, pings the controller, sources the ROS environments and launches
`eps_bringup/eps_kinova.launch.py`.

> **Do not run this as-is.** It disables `ufw` entirely, hardcodes the VirtualBox
> interface name `enp0s3`, and goes straight from a successful ping to powering
> up the physical arm with no operator confirmation. The Kinova Gen3 has no
> mechanical brakes — it drops on power loss. See §3.1–3.3 of the recovery log for
> the fixes required before this script is used on real hardware.

### `docs/`

`2026-09-12_handover-recovery-log.md` — the reproducible setup procedure, the
undocumented findings, the defect list, the options evaluated and rejected, and
the open questions for the supervisors. It is the reference for everything this
README summarises.

---

## `centaurus.repos` — purpose

> Generated 2026-09-24 from the clones in the recovered workspace, with full
> commit hashes. All ten commits were confirmed reachable upstream. Two local
> modifications in those clones are not covered by it — see
> [`patches/README.md`](patches/README.md).

`centaurus.repos` is a [vcstool](https://github.com/dirk-thomas/vcstool) manifest:
a plain YAML list of every **upstream** repository the workspace needs, each with
its remote URL and the exact commit the spring 2026 team was building against.

It exists to answer the question the `.ova` answered by brute force — *what source
was this environment actually built from?* — without shipping the source itself.
Ten upstream packages (`moveit2`, `moveit2_tutorials`, `moveit_msgs`,
`moveit_resources`, `moveit_task_constructor`, `moveit_visual_tools`,
`ros2_kortex`, `ros2_robotiq_gripper`, `rviz_visual_tools`, `serial`) account for
essentially all of the ~2 GB `clearpath_ws`, and all of them are public. Recording
ten commit hashes replaces gigabytes of vendored code.

Pinning commits rather than branches matters here: MoveIt and the Kortex driver
move continuously, and an environment that tracks `main` is not reproducible —
a rebuild six months from now would silently pick up different upstream behaviour
and there would be no way to tell whether a regression came from this project or
from upstream.

Intended use:

```bash
mkdir -p ~/clearpath_ws/src
vcs import --recursive --input centaurus.repos ~/clearpath_ws/src
```

(`--recursive` is required: `moveit_task_constructor` uses git submodules), which reconstructs `src/` exactly as it was in the VM, at which point the three
packages from `packages/` are added alongside and the workspace is built.

---

## Rebuilding the environment

> **Not yet validated end to end.** `setup.sh` is written and linted but has not
> yet completed a full run. Once it has, this note will be replaced by the
> measured run time.

Host requirements: **x86_64** Ubuntu 24.04, 4 vCPU, 8 GB RAM, at least 4 GB swap.

```bash
git clone git@github.com:jsh2003/centaurus-env.git ~/centaurus-env
cd ~/centaurus-env
./setup.sh            # all steps; ./setup.sh --list shows them
```

The script follows the current upstream ROS 2 Jazzy installation procedure
(`ros2-apt-source` package), not the manual keyring method of the June 2026
handover guide. It installs ROS 2 and the Clearpath simulation packages,
imports `centaurus.repos`, links `packages/*` into the workspace, builds with
limited parallelism (2 colcon workers x 2 make jobs), adds the environment
block to `~/.bashrc` and prepares an xfce4 desktop for VNC. Every run is logged
with per-step timings to `~/centaurus-setup-logs/`.

If `~/clearpath_ws` already exists and was not created by `setup.sh` (for
example the workspace recovered from the VM), it is moved to
`~/clearpath_ws_handover` and left untouched.

Environment (`CLEARPATH_CONFIG` is required and is **not** mentioned in the
handover documentation):

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CLEARPATH_CONFIG=$HOME/clearpath/robot.yaml
```

Desktop access, never exposed publicly:

```bash
# server
scripts/vnc.sh start
# client
ssh -N -L 5901:localhost:5901 eps@<server-ip>   # then VNC to localhost:5901
```

Then, for simulation:

```bash
ros2 launch eps_bringup eps_sim.launch.py
```

Real-hardware bringup requires a host on the robot's network and is subject to the
safety caveats above.

---

## Kinova on Apple Silicon (Docker)

`Dockerfile.kinova` builds a small ROS 2 Jazzy image with only the Kinova Gen3 driver
(`ros2_kortex` at the commit pinned in `centaurus.repos`) plus `eps_bringup` and `eps_mirror`.
It exists because the handover VM cannot run on Apple Silicon (problem 1 above). Validated on
13 Nov 2026 with mock hardware and on the real arm from a MacBook Air.

```bash
# build once, from the repository root (~43 min under Rosetta, needs Internet)
docker build --platform linux/amd64 -f Dockerfile.kinova -t centaurus-kinova .

# run (Mac Ethernet set to 192.168.1.12/24, robot at 192.168.1.10)
docker run -it --rm --platform linux/amd64 --name kinova centaurus-kinova
ros2 launch kortex_bringup gen3.launch.py robot_ip:=192.168.1.10 dof:=7 \
  use_internal_bus_gripper_comm:=false launch_rviz:=false
```

`--platform linux/amd64` is required (the Kortex API exists only for x86_64), and
`use_internal_bus_gripper_comm:=false` is required on the real arm. On Docker Desktop for Mac,
enable "Use Rosetta for x86_64/amd64 emulation on Apple Silicon" first.

> **Real hardware.** Starting the driver does not move the arm, but every motion command is
> subject to the Operation & Safety Guidelines. Full procedure, verified interfaces and the
> findings of the first session (J4 outside the URDF limit, J3 at ±π, overruns under emulation):
> [`docs/2026-11-13_kinova-docker-real-arm.md`](docs/2026-11-13_kinova-docker-real-arm.md).

---

## Known limitations

* **No GPU on cloud hosts.** Gazebo renders through `llvmpipe`; real-time factor
  will be below the 10–24 % measured on physical hardware.
* **Real hardware is not reachable from the cloud.** The Kinova (`192.168.1.10`)
  and the Ridgeback (`192.168.131.1` wired, or `192.168.4.2` via the ESP32 AP) are
  only reachable from a machine on the same network. Cloud hosts can validate the
  simulation side only.
* **No real-time scheduling.** `Could not enable FIFO RT scheduling policy` and
  1000 Hz controller-manager overruns were already present inside the VM and will
  not improve on a shared-vCPU instance. Real hardware control belongs on a
  dedicated machine.
* **ROS 1 bridge not included.** `ros1_ros2_bridge_docker` is only a Dockerfile
  (8 KB); the `ros1_ros2_bridge:noetic_foxy` image must be rebuilt (§2.8).
* **MoveIt configuration for the Kinova is missing.** MoveIt itself is present in
  the workspace and already wired to `mirror_node` — the open item is narrower
  than the backlog states (§2.3).

---

## Provenance and licensing

`eps_bringup`, `eps_mirror` and `moveit_display_bridge` have **no git history** and
exist only in the handover VM. Three authors appear in the inherited material:
`hyojun` (listed as maintainer of all three packages, with a Korean-language
comment in `robot.yaml`), `paula` (spring CENTAURUS team) and `eps` (the shared VM
account). The node headers credit "Team BOB", and `eps_bringup` predates the
MoveIt packages by two months — suggesting it did not originate with the spring
team at all.

All three `package.xml` files still read:

```xml
<description>TODO: Package description</description>
<maintainer email="hyojun@todo.todo">hyojun</maintainer>
<license>TODO: License declaration</license>
```

**Ownership and licensing must be clarified with the supervisors before this code
is published anywhere**, and the repository should stay private until they are.

---

*Maintained by Joshua Lartey, EPS autumn 2026 team (ENIT / LGP).*
