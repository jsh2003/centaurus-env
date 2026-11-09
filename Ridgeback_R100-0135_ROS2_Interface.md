# Ridgeback R100-0135 — ROS 2 Jazzy Interface (coding baseline)

**Project:** CENTAURUS, EPS Autumn 2026 (ENIT/UTTOP Tarbes, LGP)
**Status as of:** 9 Nov 2026, verified on the real robot after the ROS 2 migration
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
| IPs on `br0` | `192.168.131.1` (robot net) and `172.27.161.34` (probably DHCP from lab/router net) | login banner |
| Offboard computer (planned) | `192.168.131.5` | `robot.yaml` hosts |
| Lidar | Hokuyo UST-10LX at `192.168.131.20:10940`, ~39.9 Hz on `scan` | `ros2 topic hz` |

**Running systemd units:** `clearpath-robot`, `clearpath-platform`, `clearpath-sensors`, `clearpath-shutdown`, `clearpath-vcan`.

**Running nodes (all under `/r100_0135/`):**
`battery_state_control`, `battery_state_estimator`, `clearpath_diagnostic_updater`, `controller_manager`, `diagnostic_aggregator`, `ekf_node`, `foxglove_bridge`, `imu_filter_madgwick`, `joint_state_broadcaster`, `joy_node`, `lighting_node`, `platform_velocity_controller`, `puma_control`, `puma_hardware_interface`, `r100_hardware`, `robot_state_publisher`, `sensors/lidar2d_0/urg_node`, `teleop_twist_joy_node`, `twist_mux`, `twist_server_node`, `vcan0_socket_can_receiver`, `vcan0_socket_can_sender`, `wireless_watcher`.

Note: the first `ros2 topic list` right after `systemctl start` was missing `cmd_vel` and the Wi-Fi topics — the stack was still starting. After a few seconds everything was present. **Wait for the full bringup before testing.**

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

Other `twist_mux` inputs (same type): `joy_teleop/cmd_vel` (PS4), `rc_teleop/cmd_vel`, `twist_marker_server/cmd_vel` (RViz/Foxglove marker). Priorities are not yet checked → see §6.

### 2.2 State we subscribe to

| Topic | Type | Use |
|---|---|---|
| `platform/odom/filtered` | `nav_msgs/msg/Odometry` | **Base pose for FR-4** (wheel odom + IMU via `ekf_node`). |
| `platform/odom` | `nav_msgs/msg/Odometry` | Raw wheel odometry (fallback/comparison). |
| `tf`, `tf_static` | `tf2_msgs/msg/TFMessage` | Namespaced TF — remap `/tf`→`/r100_0135/tf` in our nodes/RViz. |
| `platform/emergency_stop` | `std_msgs/msg/Bool` | E-stop state. Clearpath documents Sensor-Data QoS → subscribe best-effort. |
| `platform/safety_stop` | `std_msgs/msg/Bool` | Meaning not yet checked. |
| `platform/joint_states` | `sensor_msgs/msg/JointState` | Wheel joints. |
| `platform_velocity_controller/controller_state` | `control_msgs/msg/MecanumDriveControllerState` | Controller feedback — the R100 uses a **mecanum drive controller**. |
| `sensors/lidar2d_0/scan` | `sensor_msgs/msg/LaserScan` | ~40 Hz. Not needed for O-3 (Nav2 out of scope, Spec 6.3). |
| `sensors/imu_0/data`, `data_raw` | `sensor_msgs/msg/Imu` | Built-in IMU, generated automatically (no `imu` entry needed in `robot.yaml`). |
| `platform/bms/state` | `sensor_msgs/msg/BatteryState` | Present although `battery` is not set — values still to check. |
| `platform/mcu/status`, `.../power`, `.../stop`, `.../alerts` | `clearpath_platform_msgs/...`, `std_msgs/String` | Health / stop loop. |
| `platform/motors/feedback`, `platform/motors/status` | `clearpath_motor_msgs/msg/PumaMultiFeedback`, `PumaMultiStatus` | Motor drivers. |
| `platform/wifi_connected`, `platform/wifi_status` | `std_msgs/Bool`, `wireless_msgs/msg/Connection` | Wi-Fi link (wireless watcher). |
| `diagnostics`, `diagnostics_agg`, `diagnostics_toplevel_state` | `diagnostic_msgs/...` | System health. |
| `robot_description` | `std_msgs/msg/String` | URDF. |

Other topics present but irrelevant for us: `controller_manager/*`, `joy_teleop/joy`, `joy_teleop/bt_quality_stop`, `vcan0/*`, `*/transition_event`, `twist_marker_server/feedback|update`.

### 2.3 Simulation vs. real robot

| | Simulation (handover VM / Hetzner) | Real R100-0135 |
|---|---|---|
| Namespace | `r100_0000` | `r100_0135` |
| Base command | `/r100_0000/cmd_vel` `TwistStamped` | `/r100_0135/cmd_vel` `TwistStamped` |
| Kinova | inside robot namespace: `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory`, joints `arm_0_joint_1..7` | separate launch `eps_kinova.launch.py`; **namespace/action name on hardware still to verify** |

→ **Namespace and every topic/action name must be ROS parameters in our nodes**, never hard-coded. Same code for sim and real.

---

## 3. Deployed `/etc/clearpath/robot.yaml` (summary)

- `serial_number: r100-0135`, `namespace: r100_0135`, `domain_id: 0`, `rmw_fastrtps_cpp`
- hosts: `cpr-r100-0135` → `192.168.131.1`, `offboard-computer` → `192.168.131.5`
- `controller: ps4`, `enable_wireless_watcher: true`, no `battery` entry
- `teleop_twist_joy_node`: linear x/y = 0.1 m/s (normal + turbo), yaw 0.3 rad/s
- lidar2d `hokuyo_ust`, parent `base_link`, xyz `[0.393, 0.0, 0.233]`, rpy `[0, 0, 0]`
- **`platform_velocity_controller` limit still commented out** → see §6
- no `manipulators` section (Kinova not mounted)

---

## 4. Kinova Gen3 (from project instructions / handover docs)

- Ethernet: robot `192.168.1.10`, offboard adapter `192.168.1.11`
- Start: `ros2 launch eps_bringup eps_kinova.launch.py`
- Controllers: `joint_state_broadcaster`, `joint_trajectory_controller`
- Motion: action `control_msgs/action/FollowJointTrajectory`, 7 joint angles in rad
- Real hardware: `time_from_start` **≥ 8 s** (Safety Guidelines; handover used 6–10 s → use 8–10 s)
- Gripper not usable; MoveIt not configured
- **No mechanical brakes: arm drops on power loss**

---

## 5. Design rules for our nodes (O-3, FR-3/4/7)

Proposal — to be agreed in the team:

1. **Parameters, not constants:** namespace, all topic/action names, frames, tolerances, speed limits.
2. **Base interface abstracted** (backlog requirement): a `BaseMover` interface with a `cmd_vel` implementation now, replaceable by a Nav2 `NavigateToPose` action client later without touching the sequencer.
3. **FR-4 arrival check** from `platform/odom/filtered`: position error ≤ 0.10 m **and** yaw error ≤ 5°; only then report "arrived".
4. **FR-7 sequence:** arm → transport pose → base moves → read actual base pose → recompute arm goal (FR-3 split) → arm moves.
5. **Software speed clamp in our own node** at 0.1 m/s linear (second safety layer, independent of the controller limit).
6. **Stop on e-stop:** subscribe `platform/emergency_stop` (best-effort QoS); abort sequence and stop publishing when `true`.
7. **Watchdog:** publish `cmd_vel` at a fixed rate (handover used 20 Hz); publish zero twist on cancel/abort/shutdown.
8. **Status feedback** to the caller (state machine state, errors) — FR requirement "Statusdaten zurückmelden".
9. Python (`rclpy`), ROS 2 Jazzy, English comments.

---

## 6. Open checks before the first real drive

| # | Check | Command / action |
|---|---|---|
| 1 | E-stop topic flips to `true` when pressed (not yet run — `topic hz` blocked the following lines) | `ros2 topic echo --once /r100_0135/platform/emergency_stop` |
| 2 | Battery values plausible | `ros2 topic echo --once /r100_0135/platform/bms/state` |
| 3 | **Hard velocity limit on the controller.** The controller is a *mecanum* drive controller; the commented keys `linear.x.max_velocity` come from the A300 (diff drive) example and may not exist here | `ros2 param list /r100_0135/platform_velocity_controller` → then set the correct keys in `robot.yaml` extras |
| 4 | `twist_mux` priorities and timeouts (joystick should override `cmd_vel`) | `ros2 param dump /r100_0135/twist_mux` |
| 5 | Meaning/source of `platform/safety_stop` | `ros2 topic info -v /r100_0135/platform/safety_stop` |
| 6 | Disable Ubuntu release-upgrade prompt (26.04 offered — **never** `do-release-upgrade`, Jazzy needs 24.04) | `sudo sed -i 's/^Prompt=.*/Prompt=never/' /etc/update-manager/release-upgrades` |
| 7 | Offboard computer sees robot topics (same domain 0, Fast DDS, network per router plan) | on offboard: `ros2 topic list` |
| 8 | Network: role of `172.27.161.34` on `br0`, final router plan (Melanie) | — |
| 9 | Lidar mounting pose lines up in RViz/Foxglove | visual check |
| 10 | Kinova action/namespace on real hardware | `ros2 action list` after `eps_kinova.launch.py` |

---

## 7. Safety (Operation & Safety Guidelines)

- Safety perimeter set up before any motion
- Ridgeback **max 0.1 m/s**
- Kinova **min 8 s** per motion
- One person **only** at the emergency stop
- Two-person rule when entering commands
- Kinova has no mechanical brakes — arm sinks on power loss
