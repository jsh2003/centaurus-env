# Kinova on the Ridgeback network — lab procedure (ADR-008 steps 4–6, before D4.4)

- **Status:** steps 1–6 **run on R100-0135 on 19 Nov 2026** (Hof), arm on the table (tethered,
  mode M1), no arm or base motion. Results: section "Results 19 Nov" at the end. Open for
  Manuel's test: FR-1 check from the workstation VM, Web App comparison, J4 position.
- **Goal:** the Kinova sits on the Ridgeback's Netgear switch at `192.168.131.40`, and the Ridgeback
  onboard computer starts the Kortex driver through the `manipulators` section of
  `/etc/clearpath/robot.yaml` (Route B, ADR-008). Afterwards Manuel runs the separate Kinova test
  (former Test 4.8, D4.4): one workstation sees both robots (FR-1).
- **Requirements:** FR-1, FR-2, NFR-3 (arm round trip < 2 ms, arm always on a cable), SR-5, VR-1.
- **Sources:** ADR-008 (incl. arm-owner review), SD4.2 network design, `docs/Ridgeback_R100-0135_ROS2_Interface.md`,
  `docs/2026-11-13_kinova-docker-real-arm.md`, Test #4 summary.

## What the VM already showed (ADR-008 step 2, 19 Nov)

`clearpath_generator_common generate_description` (2.9.15) on a scratch copy of
`config/robot_r100-0135_DRAFT.yaml` with the `manipulators` block below, expanded with `xacro`:

| Item | Expected on the robot | Source |
|---|---|---|
| Hardware plugin | `kortex_driver/KortexMultiInterfaceHardware` (ros2_control `arm_0_hardware`) | URDF with `use_manipulation_controllers:=true` |
| Driver settings | `robot_ip 192.168.131.40`, `port 10000`, `port_realtime 10001`, `use_internal_bus_gripper_comm False`, `tf_prefix ""` | idem |
| Joints | `arm_0_joint_1` … `arm_0_joint_7` (1, 3, 5, 7 continuous) | idem |
| Controllers | `joint_state_broadcaster`, `arm_0_joint_trajectory_controller` (position + velocity), controller manager **1000 Hz** | `clearpath_manipulators_description/config/arm/kinova_gen3_7dof/control.yaml` |
| Action, joint-states topic, controller-manager namespace | **unknown** — written by `clearpath_generator_robot`, which is not installed on the VM | check in step 6 |

Without `use_manipulation_controllers:=true` the URDF has no arm hardware at all; the robot
generator sets it. The real-robot launch files can only be generated on the robot.

## Before the session

- [ ] Supervisor approval of the IP change `192.168.1.10` → `192.168.131.40` recorded (Louge,
      Benoussaad; date: ______).
- [ ] Safety: `docs/SAFETY.md` session checklist; at least two people, one only on the e-stops.
      **Mode M1** (arm on the table, own power supply; Ridgeback on blocks, wheels free, **never
      commanded**, PS4 joystick off) — Rico confirms this counts as M1 (ADR-008 safety checklist 3).
- [ ] No arm motion is part of this procedure. The first motion belongs to Manuel's test.
- [ ] Never run `eps_kinova.launch.py` or `scripts/eps_kinova_connect.sh` (`ip addr flush`).
- [ ] Long Ethernet cable, taped to the floor, outside the reach of the arm.

## Step 1 — Back up the Ridgeback configuration (ADR-008 step 5)

On the robot (`ssh robot@192.168.4.2`):

```bash
sudo tar czf ~/clearpath_backup_$(date +%F_%H%M).tgz /etc/clearpath
ls -l ~/clearpath_backup_*.tgz
systemctl list-units 'clearpath*' --no-pager      # record the running units
```

Copy the archive to the laptop (`scp robot@192.168.4.2:~/clearpath_backup_*.tgz .`).
**Rollback** at any point: `sudo tar xzf <archive> -C /` and `sudo systemctl restart clearpath-robot`.

## Step 2 — Check the software on the robot (decision point)

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg list | grep -E 'kortex|clearpath_manipulators'
dpkg -l | grep -E 'ros-jazzy-(kortex|clearpath-manipulators)' | awk '{print $2, $3}'
```

Needed: `kortex_driver` (the hardware plugin), `kortex_description`, `clearpath_manipulators`,
`clearpath_manipulators_description`. **If any is missing: stop here** and decide with the team
whether to install them on the robot. Installing packages changes the migrated robot; record what
was installed and the versions.

**Found 19 Nov on R100-0135:** `clearpath_manipulators` and `clearpath_manipulators_description`
2.9.19 installed; `kortex_driver` and `kortex_description` **not** installed. `kortex_driver` has
**no apt release for Jazzy** (`Unable to locate package`, also on the VM); `kortex_description`
0.2.6 is available from packages.ros.org. Decision 19 Nov (Hof): build `ros2_kortex` from source on
the robot as an overlay workspace (option 2).

### Step 2b — Build ros2_kortex on the robot (overlay workspace)

Same version as the Docker driver that moved the real arm on 13 Nov: commit `cafe348` (pinned in
`centaurus.repos`). Only `kortex_api`, `kortex_driver` and `kortex_description` are built; `kortex_driver` depends on
`hardware_interface`, `pluginlib`, `rclcpp`, `kortex_api`. The build downloads the Kortex API 2.5.0
from `artifactory.kinovaapps.com`, so the robot needs Internet: plug the campus wall port into the
Ridgeback only for this step, unplug it afterwards (SD4.2, Test #4).

1. Internet: `curl -sI https://github.com | head -1`, `curl -sI https://artifactory.kinovaapps.com | head -1`.
2. Dry runs first (nothing installed): `apt-get install -s ros-jazzy-kortex-description
   python3-colcon-common-extensions git | grep -E '^Inst|^Remv|upgraded'` and
   `rosdep install --from-paths src/ros2_kortex/kortex_api src/ros2_kortex/kortex_driver
   --ignore-src -r --simulate --rosdistro jazzy`. **Stop if anything would be removed (`Remv`) or
   many packages upgraded.**
3. Source: `mkdir -p ~/kortex_ws/src && cd ~/kortex_ws/src && git clone
   https://github.com/Kinovarobotics/ros2_kortex.git && cd ros2_kortex && git checkout
   cafe348144f223cecbbaeee29f6ad38ade011336`.
4. Dry-run result 19 Nov: `rosdep` lists nothing (every dependency of `kortex_api` / `kortex_driver`
   is already installed; `git`, `colcon` present). `apt install ros-jazzy-kortex-description` would
   add **115 packages** (Gazebo vendors, `gz_ros2_control`, Qt/QML, OGRE, extra controllers; 0
   removed, 0 upgraded) because its `exec_depend`s name simulation and RViz tools, while the package
   itself only installs URDF / mesh files and builds with `ament_cmake` alone. **Decision: install
   nothing; build `kortex_description` from the same commit** (as in the sim workspace).
5. Build, two workers so the robot stays responsive (Internet still needed for the Kortex API):
   `df -h ~`, then `cd ~/kortex_ws && source /opt/ros/jazzy/setup.bash && colcon build
   --packages-select kortex_api kortex_driver kortex_description --parallel-workers 2
   --cmake-args -DCMAKE_BUILD_TYPE=Release`.
6. Check: `source ~/kortex_ws/install/setup.bash && ros2 pkg list | grep kortex` and
   `grep -rl KortexMultiInterfaceHardware ~/kortex_ws/install/kortex_driver/share/`.
7. Unplug the campus wall port.

`/etc/clearpath/robot.yaml` then needs `system.ros2.workspaces: [/home/robot/kortex_ws/install/setup.bash]`
(Clearpath sources it in its services; see the DRAFT), added in step 5 together with `manipulators`.

## Step 3 — Change the Kinova IP (in the Kortex Web App)

1. Laptop on a direct cable to the Kinova, laptop address `192.168.1.12/24` (as on 13 Nov), set by
   hand — not with `eps_kinova_connect.sh`. `ping -c 3 192.168.1.10`.
2. Kortex Web App `http://192.168.1.10` → network settings of the Ethernet interface:
   IP `192.168.131.40`, mask `255.255.255.0`, gateway `192.168.131.1`. Note the old values.
3. Restart the arm as the Web App asks. The arm is then **no longer** reachable at `192.168.1.10`.
4. Check: laptop to `192.168.131.10/24` (still the direct cable), `ping -c 3 192.168.131.40`, Web
   App at `http://192.168.131.40`.
5. Record the change in the team access inventory and in SD4.2. Every script and document that
   names `192.168.1.10` must follow in the same PR (ADR-008, SD4.2 risk "Kinova IP change").

## Step 4 — Cable to the Netgear switch (ADR-008 step 4)

1. Before plugging in, on the robot: `ping -c 2 -W 1 192.168.131.40` must **fail** (no other device
   uses the address).
2. Kinova Ethernet → a free port of the Netgear switch. Check the link LED.
3. On the robot:

   ```bash
   ping -c 50 -i 0.2 192.168.131.40          # record min/avg/max and loss; NFR-3: avg < 2 ms
   ip neigh show 192.168.131.40               # one MAC address = the arm
   ip -br addr show br0                       # 192.168.131.1 still there
   ```
4. Base still fine: `ros2 topic list | grep -c r100_0135` about as in Test #4 (56 robot topics).

## Step 5 — Add the arm to robot.yaml and regenerate (ADR-008 step 6)

1. Append the `manipulators` block of `config/robot_r100-0135_DRAFT.yaml` to
   `/etc/clearpath/robot.yaml` (`sudo nano`), and set `system.ros2.workspaces` to the kortex
   workspace (step 2b). Key is **`parent`**, not `parent_link` (ADR-008).
   `xyz` / `rpy` stay `0` in this tethered setup: the URDF then places the arm on the platform
   although it stands on the table — so **no `ExecuteTask`, no TF-based check** in this setup.
2. Optional, if the team decides so: the ADR-012 changes (own twist_mux input, hard speed limit)
   in the same edit, so the robot is regenerated only once. Then Test #4 base checks again.
3. `sudo systemctl restart clearpath-robot`, wait for the full bringup (topics appear late).
4. `systemctl list-units 'clearpath*' --no-pager` — expected: an additional manipulators unit;
   `ls -lt /etc/clearpath/manipulators/` — files with the new time stamp.
5. `journalctl -u 'clearpath*' -b --no-pager | grep -iE 'kortex|arm_0|error' | tail -40` — the
   driver connects to `192.168.131.40`; no `ERROR`.

## Step 6 — Verify and record the names (fills `real.yaml`)

```bash
ros2 node list | grep -iE 'arm|controller_manager'
ros2 control list_controllers -c <controller_manager from the node list>
ros2 action list -t | grep follow_joint_trajectory
ros2 topic list | grep joint_states
ros2 topic echo <arm joint states topic> --field name --once
ros2 topic hz <arm joint states topic>
top -b -n 1 | head -15                                   # CPU load with the 1 kHz loop
journalctl -u 'clearpath*' -b --no-pager | grep -ic overrun
```

| Item | Value found | `real.yaml` key |
|---|---|---|
| FollowJointTrajectory action | | `arm.trajectory_action` |
| Joint names (prefix) | | `arm.joint_prefix` + `arm.joint_prefix_verified: true` |
| Joint states topic (arm joints only, or with the wheels?) | | `arm.joint_states_topic` |
| Arm base frame | | `arm.base_frame` |
| End-effector link | | `arm.tip_link` |
| Controller manager (own or shared with the platform?) | | — (ADR-008 go / no-go) |
| CPU load, overruns | | — (ADR-008 go / no-go) |
| Joint values equal to the Web App | | — |

Put the values into `packages/centaurus_bringup/config/real.yaml` by PR, with this record attached.

## Hand-over to Manuel (D4.4)

Done when: arm pings < 2 ms from the onboard computer, the driver runs on the robot without errors,
the arm joint states are visible **from the workstation** next to the Ridgeback topics (FR-1), and
the table above is filled in. The first arm motion (Test #1 Zero / Retract, ≥ 8 s) is part of
Manuel's test, under his procedure.

## Results 19 Nov 2026 (Hof, R100-0135)

| Step | Result |
|---|---|
| 1 Backup | `~/clearpath_backup_2026-11-19_0928.tgz` (`/etc/clearpath`) and `~/robot.yaml.before-arm-*` on the robot |
| 2 Software | `clearpath_manipulators(_description)` 2.9.19 installed; `kortex_driver` has no Jazzy apt release; `apt install ros-jazzy-kortex-description` would pull 115 packages (Gazebo, Qt) — not done |
| 2b Build | `~/kortex_ws`: ros2_kortex `cafe348`, `kortex_api`, `kortex_driver`, `kortex_description` built in 31 s (warnings only); 0 apt packages installed; campus port unplugged afterwards |
| 3 IP change | Kinova `192.168.1.10` → `192.168.131.40`, mask `255.255.255.0`, gateway `192.168.131.1` (Kortex Web App) |
| 4 Network | ping onboard PC → arm 50/50, **rtt 0.217 / 0.294 / 0.579 ms** (NFR-3 < 2 ms); one MAC `b4:f8:1e:11:3c:e1`; `br0` unchanged; 56 base topics |
| 5 robot.yaml | `system.ros2.workspaces: [/home/robot/kortex_ws/install/setup.bash]` + `manipulators` block (as in the DRAFT). First restart **failed**: generation needs ~90 s with the arm (`moveit_collision_updater` self-collision matrix, ~85 s on the i3) and systemd's default start timeout is 90 s. **Fix:** drop-in `/etc/systemd/system/clearpath-robot.service.d/centaurus-timeout.conf` with `TimeoutStartSec=300` (undo: `sudo systemctl revert clearpath-robot`). Every boot now takes ~1.5 min longer. Then all units active, incl. the new `clearpath-manipulators` |
| 6 Names | see table below; both controllers `active`; `KortexMultiInterfaceHardware successfully activated` with `robot_ip 192.168.131.40` |

| Item | Found | `real.yaml` |
|---|---|---|
| Nodes | `/r100_0135/manipulators/{arm_0_hardware, arm_0_joint_trajectory_controller, controller_manager, joint_state_broadcaster, robot_state_publisher}` | — |
| Controller manager | **own one**, `/r100_0135/manipulators/controller_manager`, 1000 Hz (not shared with the platform) | — |
| Action | `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory` (sim: no `manipulators/`) | `arm.trajectory_action` |
| Joints | `arm_0_joint_1` … `arm_0_joint_7` | `arm.joint_prefix: arm_0_`, verified |
| Joint states | `/r100_0135/platform/joint_states` with **two publishers** (platform and manipulators `joint_state_broadcaster`): arm and wheel joints arrive in **separate messages** (sim: one message) | `arm.joint_states_topic` |
| Frames | `default_mount → arm_0_base_link … arm_0_end_effector_link` on **`/r100_0135/manipulators/tf_static`** (own TF topics, not `/r100_0135/tf`) | `arm.base_frame`, `arm.tip_link` |
| CPU | ~25 % used, load 2.7; `ros2_control_node` ~45 % of one core | — |
| Joints at rest | J1 0.0004, J2 −0.4661, J3 2.9561, **J4 −2.6771**, J5 0.0011, J6 −0.7337, J7 1.6943 rad | — |

### Findings for the team

1. **Controller-manager overruns** about once per second (loops 1.0–1.8 ms instead of < 1 ms); almost all of it is the hardware *write* (0.9–1.4 ms, Kortex API to the arm), read and update are small. The log also says `Could not enable FIFO RT scheduling policy (Operation not permitted)`: the controller manager runs without real-time priority. Giving the service real-time rights is a further robot change, not done; decide after Manuel's test whether the arm motion suffers (S5 commanded vs reached). The base is not affected (own controller manager).
2. **Arm and wheels on one joint-states topic, separate messages.** `arm_interface` must ignore messages without arm joints and must not treat them as stale arm data (`centaurus_arm.core.link_check`, Lartey).
3. **Arm TF on its own topics** (`/r100_0135/manipulators/tf`, `tf_static`). RViz / TF users must subscribe to both (FR-1).
4. **J4 is at −2.677 rad**, outside the URDF limit (±2.57) and the ros2_control limit (±2.66). Before the first ROS motion bring J4 inside the limit in the Web App (procedure of 13 Nov).
5. `Error parsing the limits ... {-2*pi}` also on the real robot (known, CLAUDE.md §8).
6. The laptop cannot reach the arm itself from the lab network (no routing between `192.168.4.0/24` and `192.168.131.0/24`, as designed); it only gets the arm's ROS topics through the onboard computer. Web App only through the Ridgeback's service port.

### Changes on R100-0135 (for the hand-over)

- `~/kortex_ws` (source overlay, ros2_kortex `cafe348`), sourced through `robot.yaml`.
- `/etc/clearpath/robot.yaml`: workspaces + manipulators block.
- `/etc/systemd/system/clearpath-robot.service.d/centaurus-timeout.conf` (`TimeoutStartSec=300`).
- Kinova IP `192.168.131.40`; cable to the Netgear switch.
