# centaurus-env

Version-controlled rebuild of the CENTAURUS robot development environment:
the project-specific ROS 2 packages, configuration and scripts that exist
**only** in the spring 2026 handover VM, plus the pinned list of upstream
sources needed to reconstruct the rest.

**Platform:** Clearpath Ridgeback (R100) with a top-mounted Kinova Gen3 7-DOF arm
**ROS distribution:** ROS 2 Jazzy (Ubuntu 24.04, x86_64)
**Status:** work in progress — the environment rebuild is not yet validated end to end.

> **Before touching real hardware, read [`docs/SAFETY.md`](docs/SAFETY.md).**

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
├── Dockerfile.kinova               # real Kinova Gen3 driver in Docker (x86_64 / Apple Silicon, bench)
├── centaurus.repos                 # pinned upstream sources (see below)
├── patches/                        # local changes found in the VM's upstream clones
├── config/                         # robot-side files (Wi-Fi power-save unit, R100-0135 draft)
├── packages/
│   ├── centaurus_interfaces/       # actions, services, messages (SD5.1)
│   ├── centaurus_arm/              # arm_interface: the only sender of arm trajectories (SD5.2)
│   ├── centaurus_base/             # base_interface: the only sender of base velocities (SD5.3)
│   ├── centaurus_coordinator/      # task_server: splitter, state machine, safety (SD5.4, SD5.5)
│   ├── centaurus_bringup/          # launch files, parameters, Clearpath sim setup (D4, SD5.6)
│   └── centaurus_tests/            # test doubles, scenario scripts, sysid (D6, SD5.6)
├── scripts/
│   ├── lab/                        # lab helpers
│   └── vnc.sh                      # localhost-only VNC desktop for Gazebo/RViz
└── docs/                           # specification, ADRs, test records, decisions
```

Each package has its own README. The architecture is in
[`docs/SD5.1_architecture.md`](docs/SD5.1_architecture.md), the binding requirements in
[`docs/specification/Specification_V1.4.md`](docs/specification/Specification_V1.4.md).

### Retired packages (removed 19 Nov 2026)

`eps_bringup` (`eps_sim.launch.py`, `eps_kinova.launch.py`), `eps_mirror`, `moveit_display_bridge`,
`scripts/eps_kinova_connect.sh` and the repository-root `config/robot.yaml` came from the spring 2026
handover. They are replaced as follows (details: `docs/DECISIONS_2026-11-19.md` D-18,
`packages/centaurus_bringup/README.md`):

| Retired | Replacement |
|---|---|
| `eps_sim.launch.py` (Gazebo + Clearpath + Nav2/AMCL + `cmd_vel_relay` past `twist_mux`) | `ros2 launch centaurus_bringup centaurus_sim.launch.py` (no Nav2, no relay; move_group and our nodes) |
| `config/robot.yaml` copied to `~/clearpath/` | `packages/centaurus_bringup/clearpath/sim/robot.yaml`, generated into `~/.ros/centaurus/clearpath_sim/` |
| `eps_kinova.launch.py` + `eps_mirror` (one trajectory to sim **and** real arm; a MoveIt *plan* could move the arm) | mounted arm: Clearpath robot bringup on R100-0135 (ADR-008); bench: `kortex_bringup gen3.launch.py ... use_internal_bus_gripper_comm:=false` (see below); motions only through `arm_interface` |
| `moveit_display_bridge` | none: MoveIt is used for IK, FK and collision checks only (`arm_interface`) |
| `scripts/eps_kinova_connect.sh` (rewrote the network, disabled the firewall) | none: network per `docs/2026-11-19_kinova_on_ridgeback_network.md` |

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

Environment (`CLEARPATH_CONFIG` is **not** mentioned in the handover documentation; it points to the
generated sim setup since 19 Nov):

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CLEARPATH_CONFIG=$HOME/.ros/centaurus/clearpath_sim/robot.yaml
```

Desktop access, never exposed publicly:

```bash
# server
scripts/vnc.sh start
# client
ssh -N -L 5901:localhost:5901 eps@<server-ip>   # then VNC to localhost:5901
```

Then, for simulation (the Digital Twin with our nodes; headless by default):

```bash
ros2 launch centaurus_bringup centaurus_sim.launch.py            # rviz:=true headless:=false for windows
ros2 run centaurus_tests test_task --target sim --trials 10      # scenario scripts, see centaurus_tests
```

Real-hardware bringup requires a host on the robot's network and is subject to the
safety caveats above.

---

## Kinova on Apple Silicon (Docker)

`Dockerfile.kinova` builds a small ROS 2 Jazzy image with only the Kinova Gen3 driver
(`ros2_kortex` at the commit pinned in `centaurus.repos`); the retired `eps_bringup` / `eps_mirror` are no
longer part of it (19 Nov, not rebuilt since: no Docker on the cloud VM).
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
* **MoveIt in the sim** runs from the Clearpath-generated configuration
  (`clearpath_manipulators/moveit.launch.py`, started by `centaurus_sim.launch.py`);
  gate passed 17 Nov (`docs/2026-11-17_moveit_gate.md`).

---

## Provenance and licensing

`eps_bringup`, `eps_mirror` and `moveit_display_bridge` (removed 19 Nov 2026, still in the Git history)
had **no git history** before this repository and existed only in the handover VM. Three authors appear in the inherited material:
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
