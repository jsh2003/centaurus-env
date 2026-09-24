# CENTAURUS — Handover Recovery Log

**Date:** 2026-09-12
**Author:** Joshua Lartey (EPS Autumn 2026 team)
**Status:** Work in progress — environment rebuild, not yet validated

---

## 0. Context and trigger

The handover VM `EPS_Robot_Simulator.ova` (17 GB, built June 2026 by the
spring CENTAURUS team) cannot be started on an Apple Silicon Mac.
VirtualBox on ARM refuses x86 guests:

```
Cannot run the machine because its platform architecture x86
is not supported on ARM.
VBOX_E_PLATFORM_ARCH_NOT_SUPPORTED (0x80bb0012)
```

This is a hard limitation, not a configuration problem. Docker with
Rosetta was evaluated as a workaround and rejected (see §4). The chosen
route is a native x86 Linux host in the cloud, used as a proof of
concept for renegotiating requirement ENV-01.

**Open with supervisors:** requirement ENV-01 ("The system must run in a
VirtualBox-based environment to ensure portability and reproducibility",
priority *Must*, verified by TT-04) conflicts with this approach. See §5.1.

---

## 1. Reproducible setup steps performed

### 1.1 Cloud host

| Item | Value |
|---|---|
| Provider | Hetzner Cloud |
| Instance type | CX33 (4 vCPU, 8 GB RAM, 80 GB disk) — shared vCPU, x86 |
| Image | Ubuntu 24.04.4 LTS |
| Kernel | 6.8.0-138-generic, x86_64 |
| Hostname | `centaurus-poc` |
| Cost | approx. EUR 29 gross for 15 weeks continuous operation |

Instance type matches the host spec required by the VM setup guide
(8192 MB RAM, 4 processors). Because no host OS runs underneath, the
full 8 GB are available to the workload rather than shared with a
desktop OS.

> **Note:** Hetzner CAX instances are ARM and must not be used.
> Hetzner Cloud does not support nested virtualisation, so VirtualBox
> cannot be run on this instance.

### 1.2 Access hardening

```bash
# Client side (macOS)
ssh-keygen -t ed25519 -C "<user>@eps-centaurus"

# Server side
mkdir -p ~/.ssh && chmod 700 ~/.ssh
echo "<public key>" >> ~/.ssh/authorized_keys
chmod 600 ~/.ssh/authorized_keys
```

Password authentication disabled. Note that on Ubuntu 24.04 the setting
in `/etc/ssh/sshd_config` is overridden by cloud-init:

```bash
sed -i 's/^#\?PasswordAuthentication.*/PasswordAuthentication no/' \
  /etc/ssh/sshd_config.d/50-cloud-init.conf
systemctl restart ssh
sshd -T | grep passwordauthentication   # must return "no"
```

Firewall: single inbound rule, TCP/22. All other services (VNC) are to
be tunnelled over SSH.

### 1.3 User and swap

```bash
adduser eps
usermod -aG sudo eps
rsync -a --chown=eps:eps ~/.ssh /home/eps/

fallocate -l 8G /swapfile
chmod 600 /swapfile && mkswap /swapfile && swapon /swapfile
echo '/swapfile none swap sw 0 0' >> /etc/fstab
```

Username `eps` chosen to match the handover VM, so inherited paths
resolve unchanged. Swap is required: `colcon build` on the full MoveIt
source tree exceeds 8 GB RAM with default parallelism.

### 1.4 Environment variables

Recovered from the handover VM's `.bashrc`:

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CLEARPATH_CONFIG=$HOME/clearpath/robot.yaml
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
[ -f $HOME/clearpath_ws/install/setup.bash ] && source $HOME/clearpath_ws/install/setup.bash
```

### 1.5 Extracting the handover VM without booting it

The `.ova` was uploaded to the server and opened read-only with
`libguestfs`. The image was **not** converted to raw format — the
virtual disk expands to 70–80 GB, which does not fit alongside the
`.ova` and `.vmdk` on an 80 GB volume. `libguestfs` reads `.vmdk`
directly and handles LVM.

```bash
# Upload (resumable)
rsync -avP --partial "<path>/EPS_Robot_Simulator.ova" root@<ip>:/root/

# Server side
apt install -y libguestfs-tools
tar -xvf EPS_Robot_Simulator.ova     # -> .ovf, .vmdk, .mf
mkdir -p /root/extracted
guestfish --ro -a EPS_Robot_Simulator-disk001.vmdk -i
```

Inside guestfish (one command per line — it does not accept
shell-style command chaining):

```
copy-out /home/eps/clearpath /root/extracted
copy-out /home/eps/clearpath_ws /root/extracted
copy-out /home/eps/ros1_ros2_bridge_docker /root/extracted
copy-out /home/eps/.bashrc /root/extracted
exit
```

Recovered sizes: `clearpath_ws` 2.0 GB (including `build`, `install`,
`log`), `clearpath` 1.8 MB, `ros1_ros2_bridge_docker` 8 KB.

### 1.6 Version control

A new repository `centaurus-env` was created containing only what does
not exist anywhere else:

```
centaurus-env/
├── centaurus.repos          # pinned upstream sources (see §2.6)
├── config/robot.yaml
├── packages/eps_bringup
├── packages/eps_mirror
├── packages/moveit_display_bridge
├── scripts/eps_kinova_connect.sh
└── docs/
```

Total size: a few megabytes, replacing a 17 GB `.ova` as the handover
medium.

---

## 2. Findings not present in the handover documentation

### 2.1 `CLEARPATH_CONFIG` is required

The documentation mentions only `RMW_IMPLEMENTATION`. A second variable,
`CLEARPATH_CONFIG=$HOME/clearpath/robot.yaml`, is set in the VM's
`.bashrc` and is required for the Clearpath simulation to locate its
configuration.

### 2.2 `eps_mirror` already implements topic mirroring

Package `eps_mirror` (`mirror_node.py`, ament_python) routes trajectory
commands to simulation and real hardware simultaneously. From a runtime
log recovered from the VM:

```
[mirror_node]: Display: /display_planned_path
[mirror_node]: CMD    : /eps_arm/cmd
[mirror_node]: SIM    : /r100_0000/arm_0_joint_trajectory_controller/joint_trajectory
[mirror_node]: REAL   : /joint_trajectory_controller/joint_trajectory
[mirror_node]: MirrorNode v2 started.
```

This is an abstraction layer between a command topic and two backends —
the same pattern Objective 4 requires, extended to the base. "v2"
indicates at least one revision. Not mentioned in any handover document.

### 2.3 MoveIt is present in the workspace

The backlog lists "configure MoveIt in the workspace" as an open item.
The workspace already contains `moveit2`, `moveit2_tutorials`,
`moveit_msgs`, `moveit_resources`, `moveit_task_constructor`,
`moveit_visual_tools` and a project-specific `moveit_display_bridge`.
`mirror_node` subscribes to `/display_planned_path`, MoveIt's output
topic, so the MoveIt → mirror → sim/real path is already wired.

The open item is therefore narrower than stated: a MoveIt **configuration
package for the Kinova** is missing, not MoveIt itself.

### 2.4 `eps_kinova_connect.sh` — undocumented one-click launch

Located at `~/clearpath_ws/eps_kinova_connect.sh` (4745 bytes), not in
`src`. It automates interface configuration, connectivity check,
environment sourcing and real-robot bringup. Relevant to TT-02
("One-Click Launch Program"). See §3.1 and §3.2 for defects.

Configuration block:

```bash
ROBOT_IP="192.168.1.10"
IFACE="enp0s3"
HOST_IP="192.168.1.11"
WS="$HOME/clearpath_ws"
```

### 2.5 Kortex driver parameters

From a recovered bringup log, not documented elsewhere:

| Parameter | Value |
|---|---|
| Username | `admin` |
| Port | 10000 |
| Realtime port | 10001 |
| Session inactivity timeout | 60000 ms |
| Connection inactivity timeout | 2000 ms |
| Gripper joint name | `robotiq_85_left_knuckle_joint` |
| Actuator count reported | 7 |
| Hardware plugin | `kortex_driver/KortexMultiInterfaceHardware` |
| `controller_manager` update rate | 1000 Hz |

### 2.6 Upstream sources and pinned commits

Ten packages in `clearpath_ws/src` are git clones. Recorded for
reproducibility:

| Package | Remote | Commit |
|---|---|---|
| moveit2 | github.com/moveit/moveit2 | `4cbeb9b97` |
| moveit2_tutorials | github.com/moveit/moveit2_tutorials | `27b5ed0` |
| moveit_msgs | github.com/moveit/moveit_msgs | `a76e0d6` |
| moveit_resources | github.com/moveit/moveit_resources | `595f04e` |
| moveit_task_constructor | github.com/moveit/moveit_task_constructor | `44d6e1a` |
| moveit_visual_tools | github.com/moveit/moveit_visual_tools | `89aa0b6` |
| ros2_kortex | github.com/Kinovarobotics/ros2_kortex | `cafe348` |
| ros2_robotiq_gripper | github.com/PickNikRobotics/ros2_robotiq_gripper | `12e6232` |
| rviz_visual_tools | github.com/PickNikRobotics/rviz_visual_tools | `8ff8cf3` |
| serial | github.com/tylerjw/serial | `d8d1606` |

Three packages have no git history and exist only in the handover VM:
`eps_bringup`, `eps_mirror`, `moveit_display_bridge`.

### 2.7 `robot.yaml` contains template placeholders

```yaml
serial_number: r100-0000          # actual unit is R100-0135
hosts:
  - hostname: cpr-r100-0000
    ip: 192.168.131.1
  - hostname: offboard-computer
    ip: 192.168.131.5             # does not correspond to any known host
workspaces:
  - /home/robot/colcon_ws/install/setup.bash   # path does not exist
```

The namespace `/r100_0000/...` derives from the placeholder serial.
The entire `lidar2d` sensor block is commented out — relevant for the
Nav2 / LiDAR navigation backlog item, where a template including IP
`192.168.131.20` is already present.

### 2.8 ROS 1 bridge exists only as a Dockerfile

`~/ros1_ros2_bridge_docker` is 8 KB — the image
`ros1_ros2_bridge:noetic_foxy` is not included and must be rebuilt:

```bash
cd ~/ros1_ros2_bridge_docker
docker build -t ros1_ros2_bridge:noetic_foxy .
docker run -it --rm --network host --name ros_bridge ros1_ros2_bridge:noetic_foxy
```

### 2.9 Mixed provenance

Three distinct authors appear in the inherited material: `hyojun`
(maintainer of `eps_bringup`, with a Korean-language comment in
`robot.yaml`), `paula` (spring CENTAURUS team), and `eps` (the shared VM
account). `eps_bringup` predates the MoveIt packages by two months
(March vs May directory timestamps), suggesting it originates from team
BOB or an external example rather than from the spring team.

---

## 3. Defects to be fixed

### 3.1 `eps_kinova_connect.sh` disables the firewall — **security**

```bash
echo "[EPS] 🔐 Disabling firewall (ufw)..."
sudo ufw disable || true
```

Disabling the host firewall entirely to allow Kortex UDP traffic is a
blunt workaround. Behind VirtualBox NAT the consequences were limited;
on any machine with a routable address it is a real exposure.

**Fix:** replace with targeted rules for the Kortex ports (10000/10001)
on the robot subnet only. Relevant to requirement category SAF.

### 3.2 `eps_kinova_connect.sh` starts real hardware without confirmation

The script proceeds directly from a successful ping to
`ros2 launch eps_bringup eps_kinova.launch.py`, bringing up the physical
arm with no operator prompt.

**Fix:** add an explicit confirmation step and a pre-flight checklist
reference before bringup, per the Operation & Safety Guidelines
(safety perimeter established, one person exclusively on the emergency
stop, two-person rule for command entry). The Kinova Gen3 has no
mechanical brakes — the arm drops on power loss.

### 3.3 `IFACE` is hardcoded to a VirtualBox interface name

`IFACE="enp0s3"` is VirtualBox-specific and will not match on other
hosts.

**Fix:** detect the interface, or at minimum fail with a clear message
listing available interfaces.

### 3.4 Permissions are world-writable throughout `src`

The entire source tree was `drwxrwxrwx`, consistent with a blanket
`chmod -R 777`. Corrected during recovery with:

```bash
chmod -R u=rwX,go=rX ~/clearpath_ws/src
```

Must not be reintroduced.

### 3.5 Stray files in `src`

`2.txt` (content: "test test"), `3` and `3.txt` (identical 26368-byte
terminal captures) are committed alongside ROS packages. `3.txt` turned
out to contain a useful bringup log, but such files belong in `docs/`,
not in a colcon source tree.

### 3.6 `eps_bringup/package.xml` is unfilled

```xml
<description>TODO: Package description</description>
<maintainer email="hyojun@todo.todo">hyojun</maintainer>
<license>TODO: License declaration</license>
```

Ownership and licensing of this package are unresolved. **Must be
clarified with the supervisors before the code is published anywhere.**

### 3.7 Documentation errors in the handover reports

OCR and transcription errors in the VM setup guide (Appendix K) that
break commands if copied verbatim:

| As printed | Correct |
|---|---|
| `ros-archivekeyring.gpg` | `ros-archive-keyring.gpg` |
| `rosjazzy-nav2-bringup` | `ros-jazzy-nav2-bringup` |
| `ros-jazzy-clearpathmsgs` | `ros-jazzy-clearpath-msgs` |
| `ros-jazzy-amentcmake-google-benchmark` | `ros-jazzy-ament-cmake-google-benchmark` |
| `ros-jazzy-py-bindingtools` | `ros-jazzy-py-binding-tools` |

The last three corrections were **verified on 2026-09-24** against the
ROS noble amd64 package index (§7.2). The consolidated
`apt install` command should be split so that one bad name does not
abort the whole installation.

The guide also states video memory is "usually 128 MB" while the
screenshot of the delivered VM shows 236 MB with a 256 MB maximum.

### 3.8 Real-time scheduling unavailable

From the bringup log, already in the VirtualBox environment:

```
Could not enable FIFO RT scheduling policy: Operation not permitted
Overrun detected! The controller manager missed its desired rate of 1000 Hz
```

On shared-vCPU cloud instances this will not improve. Relevant evidence
for the argument that real hardware control belongs on a dedicated
machine, not a virtualised or shared one.

### 3.9 No version control in the inherited project

The entire project was handed over as a 17 GB disk image. Contents could
not be inspected, diffed or selectively reused, and the image is
unusable on ARM hardware. Addressed by §1.6.

---

## 4. Options evaluated and rejected

| Option | Verdict |
|---|---|
| UTM / QEMU x86 emulation on the Mac | Full emulation without hardware acceleration; unusable for Gazebo |
| Docker Desktop + Rosetta, amd64 containers | Works (verified: `uname -m` → `x86_64`), but kernel stays ARM, no 3D acceleration, and networking to real robots is impractical on macOS. Removed again. |
| Hetzner dedicated server with VirtualBox | Satisfies ENV-01 literally; approx. EUR 167 for 15 weeks; still no GPU |
| **Hetzner CX33, native Ubuntu** | **Chosen for the proof of concept** |
| Lab workstation at ENIT | **Preferred long-term** — satisfies ENV-01, has a GPU, and sits on the correct network for both robots. Not yet requested. |

**Limitation common to all cloud options:** no GPU. Gazebo renders via
llvmpipe. The reference RTF from the handover report is 10–24 % on
physical hardware; the cloud figure is expected to be lower. Additional
vCPUs help the physics solver, not rendering.

**Limitation specific to cloud:** the Kinova (192.168.1.10, Ethernet)
and the Ridgeback (192.168.4.2 via ESP32 AP, or 192.168.131.1 wired)
are only reachable from a machine on the same network. The cloud host
can validate the simulation side only.

---

## 5. Open items

### 5.1 To clarify with Thierry Louge and Mourad Benoussaad

1. **Lab workstation** — is a native x86 Ubuntu machine available at
   LGP? This resolves the environment question at zero cost and is
   already on the backlog as a fix for the Kortex UDP timeouts.
2. **ENV-01** — proposed reformulation from "must run in a
   VirtualBox-based environment" to "must be reproducible from a
   versioned setup script, independent of the virtualisation method".
   Rationale: the original requirement exists because the previous team
   had no native workstation; it now works against the project. The
   proposed wording still admits a lab workstation, so it does not force
   a choice.
3. **Ownership and licensing** of `eps_bringup` and the other inherited
   packages, before anything is published.
4. **Scope** — official brief is full physical integration, while
   discussions have emphasised simulation / digital twin. Unresolved;
   affects how objectives 4 and 5 are written.

### 5.2 Technical next steps

- [x] Verify the current ROS 2 Jazzy installation method against
      upstream documentation (§7.1)
- [x] Install ROS 2 Jazzy (by running `setup.sh`) (§7.6)
- [x] Verify uncertain apt package names (§3.7, §7.2)
- [x] Write `setup.sh` capturing every step rather than typing commands
      interactively — the script *is* the deliverable (written and
      linted; first full run pending)
- [x] Generate `centaurus.repos` (§7.3)
- [x] `vcs import` from `centaurus.repos`, then
      `colcon build --parallel-workers 2` (§7.6)
- [ ] Read `mirror_node.py` and `moveit_display_bridge` in full
- [x] Launch the warehouse world, measure RTF, compare against 10–24 %
      (§7.7)
- [ ] Reproduce the setup on a second fresh instance — this is TT-04,
      satisfied literally
- [ ] Rebuild the ROS 1 bridge image from its Dockerfile

### 5.3 Housekeeping

- The cloud instance bills until it is **deleted**; shutting it down
  does not stop charges.
- Keep the original `.ova` — until the rebuild is validated it remains
  the only complete copy of the previous team's state.

---

## 6. Evidence to keep for the intermediate presentation

1. Screenshot of the VirtualBox ARM error — the strongest argument that
   the `.ova` is not portable.
2. Setup script plus the measured time to reproduce on a second host.
3. RTF comparison, including the negative result if rendering is worse.
4. Cost comparison: approx. EUR 29 (native) vs approx. EUR 167
   (VirtualBox on dedicated hardware) for the same 15 weeks — the
   difference is attributable to ENV-01 alone, not to compute.

---

## 7. Update 2026-09-24 — verification and setup script

### 7.1 ROS 2 Jazzy installation method has changed

The upstream Jazzy install page (source: `ros2/ros2_documentation`,
branch `jazzy`, `_Apt-Repositories.rst`) no longer uses the manual
keyring method of the handover guide (`curl … ros.key -o
/usr/share/keyrings/ros-archive-keyring.gpg` plus a hand-written
`sources.list` entry). It now installs the `ros2-apt-source` package
from `github.com/ros-infrastructure/ros-apt-source`, which provides the
key and the apt source and updates both itself.

Upstream fetches the `latest` release through the GitHub API.
`setup.sh` pins the version instead (`1.3.0`, latest on 2026-09-24) and
logs the `.deb` checksum, so two runs configure the same thing.
(docs.ros.org itself blocked automated fetching; the source
repository was read instead.)

### 7.2 Package names verified

Checked against `packages.ros.org/ros2/ubuntu/dists/noble/main/binary-amd64/Packages.gz`
(index dated 2026-09-23). All exist:

`ros-jazzy-clearpath-msgs`, `ros-jazzy-ament-cmake-google-benchmark`,
`ros-jazzy-py-binding-tools`, `ros-jazzy-nav2-bringup`,
`ros-jazzy-clearpath-simulator`, `ros-jazzy-clearpath-nav2-demos`,
`ros-jazzy-topic-tools`, `ros-jazzy-rmw-fastrtps-cpp`.

`eps_bringup/package.xml` declares **no run dependencies**, although
`eps_sim.launch.py` includes `clearpath_gz`, `clearpath_nav2_demos`,
`tf2_ros` and `topic_tools`. `rosdep` therefore cannot install them;
`setup.sh` lists them explicitly. Fixing `package.xml` is part of §3.6.

### 7.3 `centaurus.repos` and local modifications

Generated from the recovered clones with full commit hashes; all ten
commits confirmed reachable on GitHub. `moveit_task_constructor` has
git submodules (`pybind11`, `scope_guard`) at their recorded commits,
so the import must use `vcs import --recursive`.

Most `git status` entries in the clones are file-mode changes from the
`chmod -R 777` (§3.4). Two content changes remain:

1. `moveit2/moveit_ros/tests/COLCON_IGNORE` — excludes
   `moveit_ros_tests` from the build. Reproduced by `setup.sh`.
2. `moveit2_tutorials/doc/tutorials/quickstart_in_rviz/launch/demo.launch.py`
   — switched from fake hardware to the **real** Kinova
   (`robot_ip 192.168.1.10`, `use_fake_hardware false`). Undocumented.
   A tutorial launch file that commands real hardware is a safety
   hazard. Archived in `patches/` and deliberately **not** applied.

The spring team built `moveit2` from `main` (`2.14.1-4-g4cbeb9b97`),
not the Jazzy release, while the Clearpath binary packages pull in the
binary MoveIt from `/opt/ros/jazzy`. The source build overlays the
binary one. Whether that causes ABI trouble will only show at build or
run time; building MoveIt from source may not be necessary at all.
This is an open question.

### 7.4 Files in `~/clearpath` that are not used

`eps_sim.launch.py` does not pass a `world` or `map` argument, so the
upstream defaults apply: world `warehouse` from `clearpath_gz/worlds`
and map `clearpath_nav2_demos/maps/warehouse.yaml`. The copies in
`~/clearpath` are not on either lookup path:

- `warehouse.pgm` / `warehouse.yaml` are byte-identical to upstream
  `clearpath_nav2_demos` (jazzy branch).
- `warehouse.sdf` is an older variant: `ignition::gazebo` plugin
  names and `max_step_size` 0.001 instead of upstream's 0.003. It is
  unused by the current launch. **If it was used when the 10–24 % RTF
  was measured, that figure is not comparable**, because a 1 ms step
  costs about three times as much physics per simulated second.

Everything else in `~/clearpath` (`robot.urdf.xacro`, `platform/`,
`sensors/`, …) is generated by `clearpath_gz` from `robot.yaml`. Only
`robot.yaml` needs to be versioned. Correction to §1.5: `robot.yaml`
is 1 KB; the 1.8 MB is the whole `~/clearpath` directory, mostly the
map image.

### 7.5 Workspace handling

The recovered `~/clearpath_ws` contains a build and install tree from
the VM, and `~/.bashrc` sources that `install/setup.bash`. `setup.sh`
moves it to `~/clearpath_ws_handover` before creating a fresh workspace,
so no stale overlay is sourced and the reference copy stays intact.


### 7.6 First build result

First `setup.sh` run (2026-09-24, CX33): all steps up to `build`
succeeded; the build failed in `moveit_task_constructor_core` after
48 packages / 22 min 37 s (pybind11 conflict from apt version drift,
see `patches/README.md` §3). With the upstream fix applied,
`./setup.sh workspace build` completed: **72 packages, 0 failures,
13 min 21 s** (resumed build; a clean-build time from a fresh host is
still to be measured for TT-04). Remaining stderr output is warnings
only (a deprecation in `moveit2_tutorials`, LTO notes, a Qt moc note).
Peak memory was not recorded; no OOM occurred with 2 workers x 2 jobs.

Verified afterwards: `eps_bringup`, `eps_mirror` and
`moveit_display_bridge` resolve from the workspace, `clearpath_gz` and
`clearpath_nav2_demos` from `/opt/ros/jazzy`, and
`import moveit.task_constructor.core` succeeds.

`shell_env` had already been applied (block present in `~/.bashrc`).
`vnc` failed twice before completing:

- `apt_install` always called `sudo`, even when every package was
  installed, so the step could not run without a TTY. It now escalates
  only for packages that are missing.
- Password generation `tr </dev/urandom | head -c 8` exited 141:
  `tr` dies of SIGPIPE, and `pipefail` + `set -e` made that a silent
  exit, leaving an empty `~/.vnc`. It now reads a bounded 256 bytes.

After both fixes `./setup.sh vnc` completed, and `scripts/vnc.sh start`
brought up xfce4 on display :1, listening on 127.0.0.1/::1:5901 only.
RViz over VNC works: `rviz2` on `DISPLAY=:1` opened in about 1 s,
reported OpenGL 4.5, drew the default grid at ~31 fps and showed
"RViz is ready". The only warning was the expected "No tf data" for
fixed frame `map`. Gazebo over VNC: see §7.7.

The xfce session also brings up a polkit "Authentication is required to
create a color managed device" dialog. It comes from `colord` when the
session starts (it was running before RViz launched), not from RViz, and
Cancel dismisses it.

### 7.7 Simulation over VNC: RTF and Nav2 startup race

`ros2 launch eps_bringup eps_sim.launch.py` with `DISPLAY=:1`
(2026-09-24, CX33, 4 vCPU / 8 GB), upstream `warehouse` world. Gazebo
server and GUI came up in about 12 s, and the GUI renders over VNC.

**RTF 0.86** (51.6 s simulated in 60.2 s wall time), measured from the
`sim_time`/`real_time` deltas on `/world/warehouse/stats` once startup
had settled. The instantaneous `real_time_factor` field is too noisy
(0.13–4.1) to quote. This is well above the handover's 10–24 %, but the
conditions differ (world file and step size, §7.4; host), so it shows
the sim is usable here, not that anything was fixed. Load average was
about 12 on 4 vCPU. Most of the CPU went to `gz sim gui` (≈ 227 %,
software rendering), with the physics server at ≈ 45 %. A headless run
would likely do better, but `clearpath_gz/simulation.launch.py` exposes no
`gui`/`headless` argument, so it was not measured.

**Startup cost:** `clearpath_gz` runs `generate_semantic_description`
→ `moveit_collision_updater --trials 100000` to rebuild
`~/clearpath/robot.srdf` on every launch. It took about 2 min at
≈ 200 % CPU, and the robot is not spawned until it finishes.

**Nav2 fails to come up.** `lifecycle_manager_navigation` aborted
bringup ("Failed to activate local_costmap because transform from
base_link to odom did not become available before timeout") about
92 s *before* the robot entity was created. Afterwards
`odom → base_link` existed on `/r100_0000/tf` and `amcl` was active,
but `controller_server`, `planner_server` and `bt_navigator` stayed
`inactive`. So `eps_sim.launch.py` does not produce a working nav
stack on this host without intervention.

**Fix:** `eps_sim.launch.py` now includes Nav2 from an `OnProcessExit`
handler that fires when `ros_gz_sim create` (the spawner, inside the
included `clearpath_gz` launch) exits successfully. Re-run: robot
spawned about 155 s after launch, Nav2 reported "Managed nodes are
active" 9 s later, and `controller_server`, `planner_server` and
`bt_navigator` were `active`. With an initial pose at the origin, a
`navigate_to_pose` goal 1 m ahead returned `SUCCEEDED` and platform
odometry moved to x = 1.24 m, which confirms the `cmd_vel` relay path.
The roughly 2 min SRDF regeneration on every launch remains. Skipping
it when `robot.yaml` is unchanged would be an upstream `clearpath_gz`
change.

**Shutdown:** SIGINT to `ros2 launch` stopped the ROS nodes, but
`gz sim gui` and its wrapper ignored SIGINT and SIGTERM and had to be
killed with SIGKILL.
