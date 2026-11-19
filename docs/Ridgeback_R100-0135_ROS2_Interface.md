# Ridgeback R100-0135 — ROS 2 Jazzy Interface (coding baseline)

**Project:** CENTAURUS, EPS Autumn 2026 (ENIT/UTTOP Tarbes, LGP)
**Status as of:** 9 Nov 2026, verified on the real robot after the ROS 2 migration; updated 17 Nov 2026 with the results of Test #4 (`docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md`) and 19 Nov 2026 with the Kinova on the robot network (`docs/2026-11-19_kinova_on_ridgeback_network.md`) and T4.2.e (`docs/tests/2026-11-19_t42e_link_stability_summary.md`)
**Purpose:** Single reference for writing our own nodes (O-3 *Enable coordinated operation*, FR-3/FR-4/FR-7) against the real Ridgeback and the simulation.

> Supersedes the ROS 1 / bridge / ESP32 descriptions in *Rigdeback report* and *Final Document Centaurus 2026* (`/cmd_vel` as `geometry_msgs/Twist`, `/scan`, `ROS_MASTER_URI`, `ros1_ros2_bridge`). Those are obsolete for R100-0135.

---

## 1. Verified system state (9 Nov 2026)

| Item | Value | Source |
|---|---|---|
| Onboard OS / ROS | Ubuntu 24.04, ROS 2 Jazzy | login banner, `/opt/ros/jazzy` |
| Hostname / user | `cpr-r100-0135` / `robot` | prompt |
| Namespace | `r100_0135` | `ros2 topic list` |
| ROS_DOMAIN_ID | `0` | `/etc/clearpath/robot.yaml` |
| RMW | `rmw_fastrtps_cpp` | `/etc/clearpath/robot.yaml` |
| IPs on `br0` | `192.168.131.1/24` (robot net; bridges `enp1s0` + `eno1`). On 9 Nov the banner also showed `172.27.161.34`; not present on 10 and 17 Nov. 172.27.160.0/21 is the school network (the router's WAN gets 172.27.161.41 there), so it was probably a DHCP lease over a cable — not confirmed | login banner, `ip -br a` (Test #4) |
| Wi-Fi | `wlp2s0` `192.168.4.2/24` on SSID `CENTAURUS-LAB` (static DHCP lease on the router), driver `iwlwifi` | Test #4, 17 Nov |
| ROS_AUTOMATIC_DISCOVERY_RANGE | `SUBNET` | `printenv` (Test #4.1) |
| Offboard computer (planned) | `192.168.131.5` | `robot.yaml` hosts |
| Lidar | Hokuyo UST-10LX at `192.168.131.20:10940`, ~39.9 Hz on `scan` | `ros2 topic hz` |

**Running systemd units:** `clearpath-robot`, `clearpath-platform`, `clearpath-sensors`, `clearpath-shutdown`, `clearpath-vcan`.

**Running nodes (all under `/r100_0135/`):**
`battery_state_control`, `battery_state_estimator`, `clearpath_diagnostic_updater`, `controller_manager`, `diagnostic_aggregator`, `ekf_node`, `foxglove_bridge`, `imu_filter_madgwick`, `joint_state_broadcaster`, `joy_node`, `lighting_node`, `platform_velocity_controller`, `puma_control`, `puma_hardware_interface`, `r100_hardware`, `robot_state_publisher`, `sensors/lidar2d_0/urg_node`, `teleop_twist_joy_node`, `twist_mux`, `twist_server_node`, `vcan0_socket_can_receiver`, `vcan0_socket_can_sender`, `wireless_watcher`.

### 1.1 Network with the router (17 Nov 2026, Test #4)

- Router: MikroTik hAP, RouterOS 7.23.4, LAN `192.168.4.1/24`, DHCP pool `.100`–`.199`, WAN by DHCP from the school network with NAT and firewall (to be confirmed with the tutors). Credentials are in the team access inventory (T8.4.d), **never in the repository**.
- SSID `CENTAURUS-LAB`, 5 GHz only. On 17 Nov the robot linked on channel 140 (5700 MHz), a DFS channel in Europe: radar detection can move the channel and drop the Wi-Fi for a minute or more. Proposal: fix a channel in 36–48 (postponed by the team).
- Robot `192.168.4.2` (static lease); lab VM adapter 1 bridged on the laptop's Ethernet port, laptop cabled to the router, VM `192.168.4.x` by DHCP. Keep the old ESP32 access point off (same 192.168.4.x range).
- ROS 2 discovery with the default `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` works over the router (VM on cable, robot on Wi-Fi): 56 robot topics, odometry at the robot's rate. No discovery server or static peers needed in this set-up. 19 Nov (T4.2.e): also works with the lab VM bridged on the laptop **Wi-Fi** (70 topics), but that set-up had one 0.75 s stall in 30 min (§1.2); SD4.2 keeps workstations on a cable.
- **Wi-Fi power save is switched off at every boot** by the systemd unit `/etc/systemd/system/wifi-powersave-off.service` (copy in `config/r100-0135_wifi-powersave-off.service`), installed and enabled on 17 Nov. With power save on, commands from the VM arrived bunched (gaps of ~0.2 s = two beacon intervals) and the base moved jerkily; with it off, ping VM → robot fell from 61 ms to 4.7 ms and the moves were smooth. The robot's network is netplan with `renderer: networkd` (NetworkManager inactive), so a plain `iw ... set power_save off` is lost at reboot. Check: `iw dev wlp2s0 get power_save` → `off`. Remove: `sudo systemctl disable --now wifi-powersave-off.service` and delete the file.
- The robot still has no internet access through the router (Ubuntu changelog check fails); not investigated.

Note: the first `ros2 topic list` right after `systemctl start` was missing `cmd_vel` and the Wi-Fi topics — the stack was still starting. After a few seconds everything was present. **Wait for the full bringup before testing.**

### 1.2 Kinova on the robot network and link stability (19 Nov 2026, T4.2.e)

Set-up and names: `docs/2026-11-19_kinova_on_ridgeback_network.md` (ADR-008 Route B, arm tethered on its table). Measurement: `docs/tests/2026-11-19_t42e_link_stability_summary.md` (30 min, nothing moving, VM on laptop Wi-Fi).

- **Units:** with the arm, `clearpath-manipulators` runs as well (boot ~1.5 min longer, `TimeoutStartSec=300` drop-in). Also running and not yet described here: `clearpath-discovery` (Fast DDS discovery server) and `clearpath-zenoh-router`. Role not checked; our set-up works with the default multicast discovery (§1.1).
- **Boot order (open, Hof):** on 19 Nov the Clearpath services started (11:20 UTC) before `wlp2s0` had 192.168.4.2 (11:22). The VM then saw **0** `/r100_0135` topics although ping worked; after `sudo systemctl restart clearpath-robot` it saw 70. **After every reboot:** wait until `ip -br a show wlp2s0` shows 192.168.4.2, restart `clearpath-robot`, then check the topic count from the workstation.
- **Arm dropped out after that boot** while `clearpath-manipulators` stayed `active running`: `BaseCyclicClient::Refresh` timeouts from 11:20:19, hardware and both arm controllers deactivated at 11:22:46. After the restart: stable for at least 1 h 15 min. Cause not shown (candidate: 1 kHz loop without real-time priority under boot load). **Check the controllers, not the unit:** `ros2 service call /r100_0135/manipulators/controller_manager/list_controllers controller_manager_msgs/srv/ListControllers` (the `ros2 control` CLI is not installed on the robot).
- **Kinova link (Ethernet):** ping robot → arm 0 % loss, RTT median 0.17 ms, max 0.47 ms (NFR-3 < 2 ms); arm joint states on the robot 999 Hz, largest gap 13.6 ms.
- **Workstation link (Wi-Fi, two wireless hops):** 0 % ping loss, median 4.3–4.4 ms; ROS 2 round trip median 6.5 ms. One stall of about 0.75 s in both directions at 14:21:57 UTC: longer than the proposed `task.operator_heartbeat_timeout_s` of 0.5 s. Repeat with the laptop on cable before that value is fixed (SR-5, Hof).

---

## 2. Topics relevant for our code

All names relative to `/r100_0135/`.

### 2.1 Commands we publish

| Topic | Type | Notes |
|---|---|---|
| `cmd_vel` | `geometry_msgs/msg/TwistStamped` | **Our input to the base.** Goes through `twist_mux`. `linear.x` forward, `linear.y` lateral (omni), `angular.z` yaw. |
| `set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Resets EKF pose. Probably useful to zero odometry before a test run (to verify). |
| `platform/cmd_lights` | `clearpath_platform_msgs/msg/Lights` | Optional: status indication. |

**Do NOT publish on `platform/cmd_vel`** — that is the `twist_mux` output to the controller; publishing there bypasses the mux and the e-stop/safety logic.

`twist_mux` configuration, read with `ros2 param dump /r100_0135/twist_mux` (17 Nov, Test #4 §12.3), `use_stamped: true`:

| Input / lock | Topic | Priority | Timeout (s) |
|---|---|---|---|
| Lock `e_stop` | `platform/emergency_stop` | 255 | 0.0 |
| Lock `safety_stop` | `platform/safety_stop` | 254 | 0.0 |
| Lock `bt_quality` | `joy_teleop/bt_quality_stop` | 253 | 0.0 |
| Input `rc` | `rc_teleop/cmd_vel` | 12 | 0.5 |
| Input `joy` (PS4) | `joy_teleop/cmd_vel` | 10 | 0.5 |
| Input `interactive_marker` | `twist_marker_server/cmd_vel` (RViz/Foxglove marker) | 8 | 0.5 |
| Input `external` (**ours today**) | `cmd_vel` | 1 | 0.5 |

- The joystick overrides our commands; keep it switched off during tests.
- Our own input `centaurus/cmd_vel` (priority 5, timeout 0.5 s, ADR-006) **does not exist on the robot yet**.
- The limiting timeout is not the mux (0.5 s) but the wheel controller (`reference_timeout` 0.1 s, §3.1): **publish base commands at 20 Hz or more.** At 10 Hz there is no margin; intervals above 0.1 s were measured over Ethernet and Wi-Fi (Test #4 §12.2).
- All Test #4 commands left `header.stamp` at zero and the robot accepted them. Whether the Jazzy mecanum controller judges command age from the stamp is not verified; a node that stamps commands on another computer needs synchronised clocks (offset well below 0.1 s).

### 2.2 State we subscribe to

| Topic | Type | Use |
|---|---|---|
| `platform/odom/filtered` | `nav_msgs/msg/Odometry` | **Base pose for FR-4** (wheel odom + IMU via `ekf_node`). ~50 Hz on the real robot; no drift at rest in 60 s (Test #4.4). |
| `platform/odom` | `nav_msgs/msg/Odometry` | Raw wheel odometry (fallback/comparison). ~20 Hz. |
| `tf`, `tf_static` | `tf2_msgs/msg/TFMessage` | Namespaced TF — remap `/tf`→`/r100_0135/tf` in our nodes/RViz. |
| `platform/emergency_stop` | `std_msgs/msg/Bool` | E-stop state. Clearpath documents Sensor-Data QoS → subscribe best-effort. Verified 16 Nov (Test #4.5): `true` while any of the 4 chassis buttons is pressed; after release the robot needs the reset button (see `platform/mcu/status/stop`). |
| `platform/safety_stop` | `std_msgs/msg/Bool` | `twist_mux` lock, priority 254 (§2.1). Source and meaning not yet checked (§6, check 5). |
| `platform/joint_states` | `sensor_msgs/msg/JointState` | Wheel joints (~20 Hz). With the arm (19 Nov) also `arm_0_joint_1..7` at **~1 kHz**, from a second publisher and in **separate messages** (sim: one message, ~16 Hz). Filter by joint name; a workstation subscriber pulls ~3 Mbit/s over the Wi-Fi (§1.2). |
| `platform_velocity_controller/controller_state` | `control_msgs/msg/MecanumDriveControllerState` | Controller feedback — the R100 uses a **mecanum drive controller**. |
| `sensors/lidar2d_0/scan` | `sensor_msgs/msg/LaserScan` | ~40 Hz. Not needed for O-3 (Nav2 out of scope, Spec 6.3). |
| `sensors/imu_0/data`, `data_raw` | `sensor_msgs/msg/Imu` | Built-in IMU, generated automatically (no `imu` entry needed in `robot.yaml`). |
| `platform/bms/state` | `sensor_msgs/msg/BatteryState` | Present although `battery` is not set. 10 Nov: 25.4 V, health good — use the voltage, the percentage is estimated. |
| `platform/mcu/status`, `.../power`, `.../stop`, `.../alerts` | `clearpath_platform_msgs/...`, `std_msgs/String` | Health / stop loop. `platform/mcu/status/stop` field `needs_reset` is `true` after an e-stop release until the reset button is pressed (Test #4.5). |
| `platform/motors/feedback`, `platform/motors/status` | `clearpath_motor_msgs/msg/PumaMultiFeedback`, `PumaMultiStatus` | Motor drivers. |
| `platform/wifi_connected`, `platform/wifi_status` | `std_msgs/Bool`, `wireless_msgs/msg/Connection` | Wi-Fi link (wireless watcher). `wifi_connected` is published at **1 Hz** (T4.2.e): it sees a Wi-Fi loss at least 1 s late, so it cannot meet the SR-5 1 s stop on its own (operator heartbeat, ADR-008). |
| `diagnostics`, `diagnostics_agg`, `diagnostics_toplevel_state` | `diagnostic_msgs/...` | System health. |
| `robot_description` | `std_msgs/msg/String` | URDF. |

Other topics present but irrelevant for us: `controller_manager/*`, `joy_teleop/joy`, `joy_teleop/bt_quality_stop`, `vcan0/*`, `*/transition_event`, `twist_marker_server/feedback|update`.

### 2.3 Simulation vs. real robot

| | Simulation (handover VM / Hetzner) | Real R100-0135 |
|---|---|---|
| Namespace | `r100_0000` | `r100_0135` |
| Base command | `/r100_0000/cmd_vel` `TwistStamped` | `/r100_0135/cmd_vel` `TwistStamped` |
| Kinova | inside robot namespace: `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory`, joints `arm_0_joint_1..7` | standalone arm (13 Nov): Kortex driver from Docker, no namespace, `/joint_trajectory_controller/follow_joint_trajectory`, joints `joint_1..7` (§4). **On the Ridgeback network** (19 Nov, ADR-008 Route B, arm on the table): `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`, joints `arm_0_joint_1..7`, joint states on `/r100_0135/platform/joint_states`, arm TF on `/r100_0135/manipulators/tf(_static)` (§1.2). Re-check once the arm is mounted on the plate |

→ **Namespace and every topic/action name must be ROS parameters in our nodes**, never hard-coded. Same code for sim and real.

---

## 3. Deployed `/etc/clearpath/robot.yaml` (summary)

- `serial_number: r100-0135`, `namespace: r100_0135`, `domain_id: 0`, `rmw_fastrtps_cpp`
- hosts: `cpr-r100-0135` → `192.168.131.1`, `offboard-computer` → `192.168.131.5`
- `controller: ps4`, `enable_wireless_watcher: true`, no `battery` entry
- `teleop_twist_joy_node`: linear x/y = 0.1 m/s (normal + turbo), yaw 0.3 rad/s
- lidar2d `hokuyo_ust`, parent `base_link`, xyz `[0.393, 0.0, 0.233]`, rpy `[0, 0, 0]`
- **`platform_velocity_controller` limit still commented out** → the controller's own values are in §3.1
- no `manipulators` section (Kinova not mounted). **Changed 19 Nov:** `manipulators` block (Kinova Gen3 at 192.168.131.40) and `system.ros2.workspaces: [/home/robot/kortex_ws/install/setup.bash]` added (`docs/2026-11-19_kinova_on_ridgeback_network.md`)

### 3.1 Wheel controller `platform_velocity_controller` (read 17 Nov, Test #4 §12.2 and §12.4)

Read with `ros2 param dump /r100_0135/platform_velocity_controller` (mecanum drive controller).

| Parameter | Value | Consequence |
|---|---|---|
| `reference_timeout` | 0.1 s | The wheel command is reset 0.1 s after the last reference. Publish at ≥ 20 Hz. |
| `update_rate` | 20 Hz | The controller runs every 0.05 s. |
| `max_velocity` (three limit blocks) | 4.0, 1.3, 1.3 (min −4.0, −1.3, −1.3) | Far above 0.1 m/s: **SR-3 is enforced only by our software**, which refuses commands above the limit with a reason. |
| `max_acceleration` | 2.0, 1.0, 1.0 | Deceleration and jerk unset (`.nan`). |

The axis names of the three limit blocks were filtered out of the dump; read them with `ros2 param list /r100_0135/platform_velocity_controller` before setting a hard limit in `robot.yaml` (team decision, `config/robot_r100-0135_DRAFT.yaml`).

---

## 4. Kinova Gen3 (standalone arm verified 13 Nov; see `docs/2026-11-13_kinova-docker-real-arm.md`)

- Ethernet: arm `192.168.1.10`; offboard `192.168.1.12` (Docker on the Mac, 13 Nov) or `192.168.1.11` (handover VM).
- Start: `kortex_bringup/gen3.launch.py ... use_internal_bus_gripper_comm:=false` from `Dockerfile.kinova` (the flag is mandatory on the real arm). **Never use `eps_kinova.launch.py`** (`CLAUDE.md` §2: it targets the real arm, rewrites the network configuration and disables the firewall).
- Controllers: `joint_state_broadcaster`, `joint_trajectory_controller` active; `twist_controller` inactive.
- Motion: action `/joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`), joints `joint_1..7`, no namespace — names of the **standalone** arm.
- Mounted arm: start through the Clearpath configuration on the Ridgeback PC (ADR-008 Route B). **Done 19 Nov with the arm on the table** (driver from `~/kortex_ws`, ros2_kortex `cafe348`; names in §2.3 and §1.2). Arm motion and the mounted arm still need the safety review (SR-2).
- Real hardware: `time_from_start` **≥ 8 s** (Safety Guidelines; handover used 6–10 s → use 8–10 s)
- Gripper not usable; MoveIt built, `move_group` not running yet
- **No mechanical brakes: arm drops on power loss**

---

## 5. Design rules for our nodes (O-3, FR-3/4/7)

Proposal — to be agreed in the team:

1. **Parameters, not constants:** namespace, all topic/action names, frames, tolerances, speed limits.
2. **Base interface abstracted** (backlog requirement): a `BaseMover` interface with a `cmd_vel` implementation now, replaceable by a Nav2 `NavigateToPose` action client later without touching the sequencer.
3. **FR-4 arrival check** from `platform/odom/filtered`: position error ≤ 0.10 m **and** yaw error ≤ 5°; only then report "arrived".
4. **FR-7 sequence:** arm → transport pose → base moves → read actual base pose → recompute arm goal (FR-3 split) → arm moves.
5. **Software speed limit in our own node** at 0.1 m/s linear (the only effective limit today: the controller allows 4.0/1.3/1.3, §3.1). Requests above it are **refused with a reason, never clipped** (`CLAUDE.md` §2, SR-3).
6. **Stop on e-stop:** subscribe `platform/emergency_stop` (best-effort QoS); abort sequence and stop publishing when `true`.
7. **Watchdog:** publish `cmd_vel` at a fixed rate of **≥ 20 Hz** (controller `reference_timeout` 0.1 s, §3.1); publish zero twist on cancel/abort/shutdown.
8. **Status feedback** to the caller (state machine state, errors) — FR requirement "Statusdaten zurückmelden".
9. Python (`rclpy`), ROS 2 Jazzy, English comments.

---

## 6. Open checks before the first real drive

Status after Test #4 (10, 16 and 17 Nov 2026; summary in `docs/tests/`).

| # | Check | Command / action | Status (19 Nov) |
|---|---|---|---|
| 1 | E-stop topic flips to `true` when pressed | `ros2 topic echo /r100_0135/platform/emergency_stop` | **Done** 16 Nov: 4 chassis buttons, `true`/`false`; reset button needed after release (Test #4.5) |
| 2 | Battery values plausible | `ros2 topic echo --once /r100_0135/platform/bms/state` | **Done** 10 Nov: 25.4 V, health good |
| 3 | **Hard velocity limit on the controller.** The controller is a *mecanum* drive controller; the commented keys `linear.x.max_velocity` come from the A300 (diff drive) example and may not exist here | `ros2 param list /r100_0135/platform_velocity_controller` → then set the correct keys in `robot.yaml` extras | **Partly**: values read (§3.1: 4.0/1.3/1.3, `reference_timeout` 0.1 s); axis names still to read; setting a limit is a team decision |
| 4 | `twist_mux` priorities and timeouts (joystick should override `cmd_vel`) | `ros2 param dump /r100_0135/twist_mux` | **Done** 17 Nov: §2.1 (joystick 10 > ours 1; locks 253–255) |
| 5 | Meaning/source of `platform/safety_stop` | `ros2 topic info -v /r100_0135/platform/safety_stop` | Open. Known only that it is a `twist_mux` lock (priority 254) |
| 6 | Disable Ubuntu release-upgrade prompt (26.04 offered — **never** `do-release-upgrade`, Jazzy needs 24.04) | `sudo sed -i 's/^Prompt=.*/Prompt=never/' /etc/update-manager/release-upgrades` | Open: 26.04 still offered on 17 Nov; prompt not disabled |
| 7 | Offboard computer sees robot topics (same domain 0, Fast DDS, network per router plan) | on offboard: `ros2 topic list` | **Done**: Ethernet 10 Nov, router Wi-Fi 17 Nov (56 topics, Test #4.3); with the arm 19 Nov (70 topics, VM on laptop Wi-Fi, T4.2.e). Only after the Clearpath restart that follows a cold boot (§1.2) |
| 8 | Network: role of `172.27.161.34` on `br0`, final router plan (Melanie) | — | **Router in use** (§1.1). `172.27.161.34` not seen since 9 Nov. Open: DFS channel, WAN on the school network, boot order Wi-Fi vs Clearpath services (§1.2) |
| 9 | Lidar mounting pose lines up in RViz/Foxglove | visual check | **Done** 10 Nov (room outline OK). Open: distance vs tape |
| 10 | Kinova action/namespace on real hardware | `ros2 action list` with the Kortex driver from Docker (§4) — **not** `eps_kinova.launch.py` | Standalone arm done 13 Nov (§4). Arm on the Ridgeback network done 19 Nov (§1.2, §2.3, arm on the table). Link stable for 30 min (T4.2.e, 19 Nov). Open: arm mounted on the plate; FR-1 command check (D4.4) |

---

## 7. Safety (Operation & Safety Guidelines)

- Safety perimeter set up before any motion
- Ridgeback **max 0.1 m/s**; with the arm mounted, the outermost point of the extended arm max 0.1 m/s while turning (Spec V1.4 SR-3)
- Kinova **min 8 s** per motion
- One person **only** at the emergency stop
- Two-person rule when entering commands
- All emergency stops checked before and after each session; PS4 joystick off during tests (it overrides `cmd_vel`, §2.1)
- Kinova has no mechanical brakes — arm sinks on power loss
- Both robots never move together until the extended guidelines are approved (SR-2)
