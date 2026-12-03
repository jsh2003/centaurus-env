# CLAUDE.md — CENTAURUS software (EPS Autumn 2026, ENIT Tarbes, LGP)

This file gives a Claude Code session the project context it would otherwise lack.
Keep it in the repository root. Update it when a decision below changes.

## 1. Project in one paragraph

CENTAURUS integrates a **Kinova Gen3 7-DOF arm** and a **Clearpath Ridgeback R100-0135**
(omnidirectional, mecanum wheels) into one mobile manipulator under **ROS 2 Jazzy**.
Goal: a target position for the end effector is given once; the system moves the arm to a
transport posture, drives the base, then moves the arm until the end effector reaches the target.
**Plan A is the target**: it must work in the Digital Twin (Gazebo + RViz) *and* on the physical robot
with the arm mounted on the platform. Same code for both, selected by one launch argument.
**Specification V1.4 (16 Nov 2026) is the binding baseline** (`docs/specification/Specification_V1.4.md`).
It is not signed again: the supervisors agreed orally on 18 Nov 2026 that every change was discussed
beforehand and recorded in the meeting minutes, and treat V1.4 as binding. It replaces V1.3 (signed
23 Sep). Interpretations decided by the team and their effect on the code: `docs/specification/README.md`.

Team: Joshua Lartey (software, Digital Twin), Melanie Hof (Ridgeback ROS 2 migration, network,
sequencer), Jean Gielen (mounting plate), Manuel Rico (safety, verification, docs, PM).

### Deliverables (WBS) and milestones

| Deliverable | Objective | Milestone | Date |
|---|---|---|---|
| D4 Common ROS 2 environment | O-2 | M4 | 6 Nov 2026 |
| **D5 Coordination software** (SD5.1–SD5.6, 197 h) | O-3 | **M6 Software** | **20 Nov 2026** |
| D6 Digital Twin | O-4 | M7 | 27 Nov 2026 |
| D7 Physically integrated system (plate fitted week 48, expected 26 Nov) | O-5 | M5 released; **M8 Mounted robot** | 8 Dec 2026 |
| D8 Documentation and handover | O-6 | M9 | 10 Dec (report), 17 Dec (handover) |

D5 sub-deliverables: SD5.1 architecture and interface specification · SD5.2 arm motion layer ·
SD5.3 base motion layer (incl. odometry assessment + decision record) · SD5.4 target decomposition
module · SD5.5 sequencer and status reporting (incl. cancel, connection-loss stop, lifted-platform test) ·
SD5.6 coordination software repository (Git, READMEs, build instructions, CI).
Name commits/PRs after the SD and requirement, e.g. `SD5.3: limit base speed (SR-3)`.

## 2. Hard rules — never break these

- **Safety first.** Nothing in this repo may move real hardware without a human starting it.
  Software limits: Ridgeback **max 0.1 m/s**, Kinova **min 8 s per movement**. Requests above a limit
  are **refused with a reason**, never silently clipped. The Kinova has **no mechanical brakes**:
  on power loss the arm drops.
  Lab rules (zones, roles, stop concept, session checklist): `docs/SAFETY.md` (version 1.0, approved orally by both
  technical supervisors at the team meeting of 25 Nov 2026, reported 26 Nov; SR-2 needs no signature; modes
  M4a/M4b and gates G1–G10).
- **Never restore or run** `eps_kinova.launch.py` or `scripts/eps_kinova_connect.sh` (removed 19 Nov with
  `eps_bringup`; they targeted the real arm / rewrote the network config and disabled the firewall). This
  machine has no hardware access anyway.
- **Never deploy to a robot from CI.** CI only builds, tests and packages.
- **Do not invent** ROS topic, action, package or parameter names. Verify with `ros2 topic list`,
  `ros2 action list`, `ros2 pkg list`, or by reading the code. If unverifiable, say so and ask.
- **Do not** `apt upgrade` / install ROS packages (the workspace overlay is built against the current
  versions; ~400 packages are upgradable and a mass upgrade can break it). Ask first.
- **Ask before launching the simulation.** The VM is small (4 vCPU, 7.6 GiB); Gazebo loads it heavily.
  Shut the sim down cleanly afterwards (SIGINT may leave processes; check with `ps`).
- No `git push --force`, no rewriting published history. Work on branches, merge via PR.
- Code, comments, commit messages and docs in **English**.

## 3. Scope (Specification V1.4, binding since 18 Nov 2026)

The **Ridgeback onboard computer controls both robots**; an external workstation only sends the target and
shows RViz (FR-1, §6.1). Physical work and the mounting plate are in scope (Plan A).
Excluded (§6.3): **navigation with Nav2 or LiDAR, obstacle avoidance**, object detection, SLAM, grasping
(gripper unusable, no second Kinova), grasping while driving, repairing R100-0136, firmware changes (except
the ROS 2 migration), tests outside the lab, moving from the VM to native Ubuntu, buying an extra computer.
→ The coordinator must **not depend on Nav2/AMCL**; `centaurus_sim.launch.py` does not start them (19 Nov).
The base is positioned by our own controller on `cmd_vel`. Keep the motion backend swappable so a
Nav2 action client can replace it later (recommendation for the next team).

### Requirements the code must meet

| ID | Requirement (short) |
|---|---|
| FR-1 | The Ridgeback onboard computer controls both robots; an external workstation sends the target and shows both in one RViz; different commands at the same time 5× in a row, no node crash |
| FR-2 | Same coordination software on Digital Twin and physical robots, no code changes; one launch parameter selects the target |
| FR-3 | Accept an end-effector target pose (position + tool-axis orientation, task frame), split into base goal and arm goal; reject unreachable targets **with a reason** |
| FR-4 | Drive base to goal; report arrival **with the measured stop pose**. No separate base tolerance: acceptance only on the end effector (VR-2); 10 cm / 5° stays the controller's internal stop criterion |
| FR-5 | Move arm to goal; report completion only after the arm controller confirms |
| FR-6 | (Should) Collision-free arm planning vs platform, plate, known obstacles (e.g. MoveIt) |
| FR-7 | Step by step: arm → transport posture, base → goal, arm → goal. Each step starts only after the previous one completes. **Arm goal recomputed from where the base actually stopped** |
| FR-8 | Task status at least 1 Hz; operator can cancel any time; cancel stops both robots within **1 s** |
| SR-3 | Software refuses commands above the limits: translation ≤ 0.1 m/s (norm of x, y); rotation such that the tip of the fully extended arm moves ≤ 0.1 m/s; arm ≥ 8 s per move; arm speed also limited in the Kortex Web App. Translation and rotation limits apply **separately** (decided 18 Nov) |
| SR-4 | After a stop, discard pending commands; nothing moves until an operator restarts |
| SR-5 | On connection loss (onboard computer ↔ Kinova or ↔ workstation) or software failure: task aborted, platform stops within 1 s, no new arm moves, pending commands discarded, operator restarts; first tested with the platform lifted |
| SR-6 | Platform drives only when the arm is in the transport posture; no arm motion may hit platform/plate |
| NFR-2 | Repeated tasks for 30 min without crash; on the robots the connection does not drop |
| NFR-3 | One router-based local network for all computers and both robots (replaces the ESP32) |
| VR-1 | Every command runs in the Digital Twin with the same settings before it is used on hardware |
| VR-2 | Repeatable functions tested ≥ 10×, pass rate ≥ 80 %; coordinated task passes if, in ≥ 8 of 10 trials, the end-effector point is within a 10 cm sphere of the target and the tool axis within 5° of the target axis, both in its angle to the XY plane and to the YZ plane of the task frame (measured as in §6) |
| DR-2 | One repository, README per package, English comments |

Owners (V1.4): Lartey — FR-3, FR-4, FR-5, FR-6, SR-6, NFR-1, DR-2. Hof — FR-1, FR-2, FR-7, FR-8, SR-3,
SR-5, NFR-2, NFR-3. Rico — SR-1, SR-2, SR-4, VR-1, VR-2, DR-1, DR-3. Gielen — MR-1 … MR-6.
Priority if time is short: all Musts first; FR-6 (MoveIt collision planning) is a Should and may slip.

## 4. Environment (this machine: Hetzner cloud VM `centaurus-poc`, verified 5 Nov 2026)

- Ubuntu 24.04, x86_64, simulation only, **no access to the real robots**. VNC desktops on `:1`–`:3`.
- ROS 2 **Jazzy** only. `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (set in `.bashrc`; CycloneDDS breaks).
  `ROS_DOMAIN_ID` unset (0). A second user (`melanie`) exists on this machine — mind domain collisions.
- Workspace `~/clearpath_ws` (72 packages, built with `--symlink-install`), sourced by `.bashrc`.
  Clearpath setup of the sim: source in Git (`packages/centaurus_bringup/clearpath/sim/robot.yaml`), generated
  into `~/.ros/centaurus/clearpath_sim/` by `centaurus_sim.launch.py` / `ros2 run centaurus_bringup clearpath_setup`
  (19 Nov). The old shared `~/clearpath/` is no longer read by CENTAURUS. Reference copy `~/clearpath_ws_handover`
  (do not build or edit).
- Repo `~/centaurus-env` (`git@github.com:jsh2003/centaurus-env.git`); our packages are symlinked from
  `packages/` into `~/clearpath_ws/src`. SSH key needs `ssh-add ~/.ssh/github` (passphrase) before push.
- Session script (1 Dec): `scripts/session/centaurus.sh setup|start|run|stop sim` wraps the sim launch below on its
  own domain (default 11, local discovery only); mode `robot` (laptop VM → R100-0135, guards in `arm_pose.py`, every
  motion needs a typed `yes`) is built but not yet run on the robot (2 Dec: `run robot rest|wake` and a joint check
  after every arm move, #68); `twin` is refused until its open points are closed.
- Sim launch (19 Nov): `ros2 launch centaurus_bringup centaurus_sim.launch.py` — Gazebo warehouse world
  **headless by default** (server only, `headless:=false` for the GUI; verified 19 Nov: load ~5 instead of 15),
  Clearpath stack, `move_group`, ground-truth bridge, our three nodes; **no Nav2/AMCL, no `cmd_vel_relay`**.
  Robot spawned after ~1 min.
- MoveIt: built from source (2.14.1) **overlaying** apt 2.12.4 — known ABI risk, not seen so far.
  `clearpath_generator_gz` writes an empty `manipulators-service.launch.py` whatever `manipulators.moveit.enable`
  says (that flag only acts on the real robot), so `centaurus_sim.launch.py` starts
  `clearpath_manipulators/moveit.launch.py` itself after the spawn (MoveIt gate 17 Nov,
  `docs/2026-11-17_moveit_gate.md`). Services: `/r100_0000/compute_ik`, `compute_fk`, `check_state_validity`.

### Verified sim interfaces (namespace `/r100_0000/` in sim; 5 Nov, re-checked read-only 12 Nov)

Full records: `docs/2026-11-12_sim_topics.md` (110 topics, 41 nodes, 18 actions, rates) and
`docs/2026-11-12_sim_checks.md` (cmd_vel publishers, frames, MoveIt). Values used: `centaurus_bringup/config/sim.yaml`.

| Purpose | Name | Type / note |
|---|---|---|
| Arm motion | `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` (only arm interface; no gripper) |
| Arm IK | `/r100_0000/compute_ik` (with `move_group` started by hand, 17 Nov) | `moveit_msgs/srv/GetPositionIK`, group `arm_0`, KDL; tip `arm_0_end_effector_link`, +z = tool axis |
| Arm joints | `arm_0_joint_1` … `arm_0_joint_7` | position + velocity command interfaces |
| Joint states | `/r100_0000/platform/joint_states` (~16 Hz) | `sensor_msgs/msg/JointState`, **arm and 4 wheel joints on one topic** |
| Arm frames | `arm_0_base_link` (on `default_mount`) … `arm_0_end_effector_link` | no `tool_frame`; MoveIt group `arm_0` in the generated `robot.srdf` of the sim setup |
| Base command | own twist_mux input `/r100_0000/centaurus/cmd_vel` (ADR-006, created 18 Nov via ADR-012; wheel controller limited to ±0.1 m/s per linear axis and ±0.089 rad/s since 24 Nov, arm 0.215 m forward) | `geometry_msgs/msg/TwistStamped`, frame `base_link`. `/r100_0000/cmd_vel` is input `external` (prio 1), shared with Nav2 `collision_monitor`/`docking_server` |
| Base odometry | `/r100_0000/platform/odom/filtered` (~30 Hz; `platform/odom` ~16 Hz) | `nav_msgs/msg/Odometry`, `odom` → `base_link` |
| E-stop / safety stop | `/r100_0000/platform/emergency_stop`, `platform/safety_stop` | `std_msgs/msg/Bool`, **no publisher in sim** |
| Pose reset | `/r100_0000/set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| TF | `/r100_0000/tf`, `/r100_0000/tf_static` | **namespaced in sim too**; `map → odom` is a static identity (no AMCL without lidar) |
| Clock | `/clock` (~86 Hz under load) | sim time; `centaurus.launch.py` sets `use_sim_time` only for `target:=sim` |
| Controllers | `arm_0_joint_trajectory_controller`, `platform_velocity_controller` (mecanum), `joint_state_broadcaster` | all `active` |

### Real Ridgeback R100-0135 (migrated to ROS 2 Jazzy, verified on the robot 9 Nov 2026)

Source: `docs/Ridgeback_R100-0135_ROS2_Interface.md`.
Not reachable from this VM. Ubuntu 24.04, ROS 2 Jazzy, namespace `r100_0135`, `ROS_DOMAIN_ID=0`,
`rmw_fastrtps_cpp`, robot IP 192.168.131.1, planned offboard computer 192.168.131.5. No ROS 1, no bridge.

| Purpose | Name (relative to `/r100_0135/`) | Type | Notes |
|---|---|---|---|
| **Base command (ours)** | `cmd_vel` | `geometry_msgs/msg/TwistStamped` | Through `twist_mux`. `linear.x` forward, `linear.y` left, `angular.z` yaw |
| Reset EKF pose | `set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Possibly to zero odometry at task start — **to verify** |
| **Base pose (FR-4)** | `platform/odom/filtered` | `nav_msgs/msg/Odometry` | EKF of wheel odometry + IMU |
| Raw wheel odometry | `platform/odom` | `nav_msgs/msg/Odometry` | Comparison / system identification |
| E-stop state | `platform/emergency_stop` | `std_msgs/msg/Bool` | Subscribe **best-effort QoS**; abort task when true |
| Safety stop | `platform/safety_stop` | `std_msgs/msg/Bool` | `twist_mux` lock (prio 254); source/meaning not yet checked |
| Controller feedback | `platform_velocity_controller/controller_state` | `control_msgs/msg/MecanumDriveControllerState` | Mecanum drive controller |
| IMU | `sensors/imu_0/data`, `data_raw` | `sensor_msgs/msg/Imu` | |
| TF | `tf`, `tf_static` | `tf2_msgs/msg/TFMessage` | **Namespaced** — remap `/tf` → `/r100_0135/tf` |
| TF of the arm | `manipulators/tf`, `manipulators/tf_static` | `tf2_msgs/msg/TFMessage` | **Separate tree** (`default_mount` → `arm_0_base_link` …), verified 19 Nov. RViz reads one TF topic: use `shadow.launch.py target:=real`, which merges both into `/shadow/tf(_static)` (24 Nov; lab checks open, `docs/2026-11-24_rviz_shadow.md`) |
| Wi-Fi link | `platform/wifi_connected` | `std_msgs/msg/Bool` | Candidate input for the SR-5 watchdog |
| Lidar | `sensors/lidar2d_0/scan` | `sensor_msgs/msg/LaserScan` | ~40 Hz; not used (Nav2 out of scope) |

Rules for the real base:
- **Never publish on `platform/cmd_vel`** — it is the `twist_mux` output; publishing there bypasses the mux
  and the stop logic. (The retired `eps_sim.launch.py` relay did exactly that; never bring it back.)
- Wait for the full bringup: right after `systemctl start` some topics (`cmd_vel`, Wi-Fi) are missing.
- Checked in Test #4 (16–17 Nov, `docs/tests/`): e-stop topic `true` while a chassis button is pressed, reset
  button needed after release; `twist_mux` inputs `external` = our `cmd_vel` prio 1, PS4 `joy` 10, `rc` 12
  (timeouts 0.5 s), locks e_stop 255 / safety_stop 254 / bt_quality 253; wheel controller
  `reference_timeout` **0.1 s** → **publish base commands at ≥ 20 Hz**; controller `max_velocity` 4.0/1.3/1.3,
  so **0.1 m/s is enforced only by our software**. Robot Wi-Fi power save is off at boot
  (`config/r100-0135_wifi-powersave-off.service`).
- Not yet checked on the robot: axis names of the controller limits, `safety_stop` source, which inputs
  `ekf_node` fuses, whether the controller uses `header.stamp` for command age (Test #4 sent stamp 0;
  stamping on another computer needs synced clocks). Do not rely on any of these until checked.
- Sim namespace is `r100_0000`, real is `r100_0135`: every name is a parameter from the target YAML.

### Kinova Gen3 on hardware (standalone arm verified 13 Nov 2026)

Source: `docs/2026-11-13_kinova-docker-real-arm.md`. Robot IP 192.168.1.10. Driver started directly with
`kortex_bringup/gen3.launch.py ... use_internal_bus_gripper_comm:=false` (the flag is mandatory on the real
arm), from `Dockerfile.kinova` on an Apple Silicon Mac (offboard 192.168.1.12) — not via the removed `eps_kinova.launch.py`.

| Purpose | Name | Type / note |
|---|---|---|
| Arm motion | `/joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory`; Test #1 Zero/Retract executed |
| Joints | `joint_1` … `joint_7` | no prefix, no namespace |
| Joint states | `/joint_states` | `sensor_msgs/msg/JointState`, `frame_id: base_link`; matches the Kortex Web App |
| Controllers | `joint_trajectory_controller`, `joint_state_broadcaster` active; `twist_controller` inactive | |

- **Arm on the Ridgeback network (19 Nov 2026, ADR-008 Route B, tethered, no motion yet):** Kinova at
  `192.168.131.40` on the Netgear switch (ping 0.29 ms); driver started by `clearpath-manipulators` on the
  onboard computer from `~/kortex_ws` (ros2_kortex `cafe348` built from source — `kortex_driver` has no Jazzy apt
  release). Own controller manager `/r100_0135/manipulators/controller_manager` (1000 Hz, overruns ~1/s, no RT
  priority); action `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`; joints
  `arm_0_joint_1..7` on `/r100_0135/platform/joint_states` (separate messages from the wheels); arm TF on
  `/r100_0135/manipulators/tf(_static)`. `clearpath-robot` needs `TimeoutStartSec=300` (drop-in). Record:
  `docs/2026-11-19_kinova_on_ridgeback_network.md`; names now in `config/real.yaml`.
- These are the names of the **standalone** arm. Mounted and started through the Clearpath configuration, names
  may change (sim: `arm_0_` prefix, `/r100_0000/`). Mounted on R100-0135 (25 Nov) the names are the Clearpath ones
  (`arm_0_`, `/r100_0135/manipulators/`); MoveIt runs on the robot (`manipulators.moveit.enable: true`) and
  `config/real.yaml` uses `ik_backend: moveit` with `/r100_0135/compute_ik` and `compute_fk`. The FR-6 path check
  (`state_validity_service`) stays `''`: park is a contact pose in the model (`results/2026-11-30/`), team decision.
  `joint_prefix: ''` is a valid value, so its verification is the separate flag `arm.joint_prefix_verified`
  (false in `real.yaml` until checked on the mounted arm; `config_schema.VERIFIED_BY_FLAG`).
- Joint limits (decided 19 Nov from the Kortex Web App): software limits J2 ±120°, **J4 ±145°** (Web App
  shows ±148°), J6 ±120°; J1, J3, J5, J7 continuous (`arm.soft_joint_lower_deg` / `_upper_deg` in
  `common.yaml`). Targets must lie inside them. `arm_interface` reads the limits of the robot description it
  runs with (`arm.robot_description_topic`; Clearpath URDF J2 ±2.41, J4 ±2.66, J6 ±2.23 rad; `kortex_description`
  J4 ±2.57) and refuses to work unless every software limit lies inside them. A start outside the software
  limits but inside the description limits may move back inside (rule of 18 Nov); outside → Web App first.
  The real arm was found at J4 = −2.6514 rad (−151.9°). Kinova's Retract has J4 = −146.0°, **outside** ±145°:
  our `transport` pose uses J4 = −144°.
- J3 sits near ±π in the retract pose; a direct goal across ±π may turn almost a full revolution.
- **Kortex driver on R100-0135 (25 Nov):** packet loss to 192.168.131.40 with the driver running = a stuck driver
  session (0 % with the driver stopped): `systemctl stop`, then `start clearpath-manipulators`. Arm on before the
  driver starts; the Kortex Web App takes the arm from the driver. Session steps: `docs/ROBOT_LAB_GUIDE.md`.
- Under Rosetta emulation the 1 kHz controller manager overruns (1.0–1.3 ms steady state).
- **Test #6 (23 Nov, `docs/tests/2026-11-23_test6_common_environment_summary.md`), arm on the Ridgeback network:**
  the arm controller manager waited for `robot_description` for ever while `clearpath-manipulators` showed
  `active` when the Kinova came on long after the Ridgeback had booted (fix: `sudo systemctl restart clearpath-robot`
  after the arm is on). Since 25 Nov the Kinova is fed from the Ridgeback VBAT port, so it can only be switched on
  **after** the Ridgeback: switch it on within about 10 s. On 1 Dec all four starts then began with a stuck driver
  session (F8): stop and start `clearpath-manipulators` once the arm has booted (`start robot` of the session
  script offers it); burst loss with every driver stopped was cured by reseating the Ethernet cable at the arm
  base (F9, `docs/tests/2026-12-01_mounted_on_blocks_session_summary.md`). **Never move the arm in the Web App while the ROS driver runs**: the driver loses its cyclic link and
  deactivates. After such a drop-out or a Kinova e-stop the arm link lost 6–16 % of pings until the Kinova was
  power-cycled with `clearpath-robot` stopped. After a drop-out `joint_states` still delivers the last arm sample:
  check its age. The unpowered arm was found at J4 −153.4° (19 and 23 Nov), outside the URDF limit. In Jazzy
  `ros2 topic echo --filter` cannot be combined with `--field`.

### Network and compute

- Router installed (17 Nov): MikroTik hAP, LAN 192.168.4.0/24, SSID `CENTAURUS-LAB` (5 GHz), robot Wi-Fi
  192.168.4.2 (static lease); credentials only in the team access inventory, never in the repo.
  Default discovery (`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`) worked between a wired VM and the robot on
  Wi-Fi; unicast peers or a Fast DDS discovery server stay the fallback. Open: DFS channel 140, WAN on the
  school network. 172.27.161.34 on `br0` not seen since 9 Nov. The cloud VM can never reach the lab network.
- **Compute location decided (Specification V1.4, FR-1):** the Ridgeback onboard computer runs our nodes and
  controls both robots; the workstation only sends targets and shows RViz (deployment: ADR-008). Nodes still
  talk only via ROS 2 topics/actions/services, no shared files or localhost assumptions.

## 5. Target architecture

Full specification (all nodes, topics, actions, services, QoS, every interface field, state machine,
parameters, test doubles): **`docs/SD5.1_architecture.md`** (skeleton on branch `sd5.1-skeleton`,
10 Nov). Interfaces are frozen once the team confirmed them; change them only by PR reviewed by all owners.

```
Operator / test script ──ExecuteTask──▶ task_server (centaurus_coordinator) ──TaskStatus 2 Hz──▶
                          reset (Trigger) │ splits target, runs 3 steps, cancel ≤ 1 s, Heartbeat 10 Hz
            ┌─────────────────────────────┼──────────────────────────────────────┐
            ▼ MoveArm + ComputeArmGoal    ▲ ArmStatus / BaseStatus               ▼ MoveBase + Heartbeat
   arm_interface (centaurus_arm)                                   base_interface (centaurus_base)
   named poses, ≥ 8 s, transport posture,                          pose goal, ≤ 0.1 m/s, 10 cm / 5°,
   IkBackend: MoveIt GetPositionIK | numeric                       latching watchdog, PoseSource,
   (only package that depends on MoveIt)                           MotionBackend; refuses motion unless
            │                                                      ArmStatus.in_transport_posture (SR-6)
   target:=sim → arm_0_ controller                                 target:=sim → /r100_0000/centaurus/cmd_vel
   target:=real → Kortex driver (TODO VERIFY)                      target:=real → /r100_0135/centaurus/cmd_vel
```

Our interface names (all parameters in `centaurus_bringup/config/common.yaml`):
`/centaurus/execute_task` (ExecuteTask), `/centaurus/task_status` (TaskStatus), `/centaurus/reset`
(`std_srvs/srv/Trigger`, SR-4; leaves STOP and also clears a latched base watchdog, in IDLE too),
`/centaurus/base/reset` (`std_srvs/srv/Trigger`, base watchdog latch; called by `/centaurus/reset` only),
`/centaurus/arm/move_arm` (MoveArm), `/centaurus/arm/compute_arm_goal`
(ComputeArmGoal), `/centaurus/arm/status` (ArmStatus), `/centaurus/base/move_base` (MoveBase),
`/centaurus/base/status` (BaseStatus), `/centaurus/heartbeat` (Heartbeat, best effort),
`/centaurus/operator_heartbeat` (Heartbeat from the operator laptop, node `operator_heartbeat`; lost → STOP,
SR-5, ADR-008). The coordinator
talks to the motion layers only through these; arm and base never talk to each other directly.

Packages (names **decided 9 Nov**, Python/rclpy unless noted; team repository `jsh2003/centaurus-env`,
Melanie is a collaborator). `eps_bringup`, `eps_mirror` and `moveit_display_bridge` were removed on 19 Nov
(`centaurus_bringup/launch/centaurus_sim.launch.py` starts the sim). If you rename or add a package, tell the
user so the team is informed:

| Package | WBS | Content |
|---|---|---|
| `centaurus_interfaces` (ament_cmake) | SD5.1 | Actions `ExecuteTask` (goal: target `PoseStamped` in the task frame, tool axis = local +z, `mode` `''` or `base_only` (ADR-015); feedback: state, step, remaining distance; result: success, reason, estimated position / tool-axis error), `MoveArm` (named pose or 7 joints + duration ≥ 8 s; result carries the achieved end-effector pose from FK), `MoveBase` (x, y, yaw in the **odometry frame** = `BaseStatus.header.frame_id`; only `task_server` knows the task frame and converts, ADR-007; result carries the **measured** stop pose); service `ComputeArmGoal` (IK in the arm base frame); messages `TaskStatus`, `ArmStatus`, `BaseStatus`, `Heartbeat`. **Build this first** — all mocks and tests depend on it. |
| `centaurus_arm` | SD5.2 | `arm_interface` node: MoveArm + ComputeArmGoal servers, ArmStatus, FollowJointTrajectory client; joint prefix from config, named poses from YAML (gated by `named_poses_verified`), refuses < 8 s, success only on controller result; transport-posture check; `IkBackend` seam: MoveIt `GetPositionIK` (collision-aware) or numeric fallback if MoveIt is not running by 13 Nov |
| `centaurus_base` | SD5.3 | `base_interface` node: MoveBase server ("move base to x, y, yaw"); P-controller on the pose from `PoseSource`; success only within 10 cm / 5°; refuses commands above the limits; latching watchdog (zero velocity on cancel, stale odometry, missing heartbeat, e-stop, Wi-Fi loss, shutdown); SR-6 interlock on ArmStatus |
| `centaurus_coordinator` | SD5.4, SD5.5 | `task_server` node = thin ROS wrapper around the pure-Python `TaskRunner` (state machine + target splitter + task frame + safety supervisor + config validation) behind `ArmClient` / `BaseClient` seams; TaskStatus 2 Hz, Heartbeat 10 Hz, reset service; operator tool `stations` (home, named stations, routes; one ExecuteTask per station, never MoveArm/MoveBase, never resets; `config/stations.yaml`, ADR-015, 2 Dec) |
| `centaurus_bringup` | D4 / SD5.6 | one launch `centaurus.launch.py`: `target:=sim|real`, `mount:=attached|unattached`, `rviz`; `config/common.yaml` (our names, limits, gains, geometry), `config/sim.yaml`, `config/real.yaml` (robot names; unverified ones empty + TODO VERIFY → start refused), `config/named_poses.yaml`; RViz config (placeholder, sim only); **RViz digital shadow** `shadow.launch.py target:=sim|real` + node `tf_shadow_relay` (merges the TF trees, read-only, outputs `/shadow/*`; FR-1, 24 Nov) |
| `centaurus_tests` | D6, SD5.3, SD5.6 | L2 test doubles (`doubles/`: fake trajectory controller, fake odometry, fake e-stop, mock arm/base servers, `RosHarness`); scenario scripts `test_arm_poses`, `test_base_goals`, `test_task`, `test_cancel`, `test_parallel`, `test_soak`; sysid scripts (section 6); each writes CSV + Markdown summary like `results/test3/` |

### State machine (agreed names, Intermediate Review slide 25)

`IDLE → VALIDATE → ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE → IDLE`

- `FAILED` (target out of reach, base too slow / time limit, arm cannot reach from where the base stopped):
  robot already stands still → returns to `IDLE` **by itself**, no retry.
- `STOP` (operator cancel, safety limit exceeded, connection lost; only from the three moving states):
  both robots stop within 1 s, pending goals discarded, **manual reset required**.
- Fallback step timeout (`task.arm_step_timeout_s` / `task.base_step_timeout_s`, a layer never answers):
  `task_runner` reads `ArmStatus.moving` / `BaseStatus.moving` **before** cancelling — still moving →
  `STOP`, standing still → `FAILED` (ADR-007; arm rule added 18 Nov).
- Status (`TaskStatus`) published at ≥ 1 Hz (plan: 2 Hz) in every state.
- Base-only task (ADR-015, proposed 2 Dec, interface review by all owners): `ExecuteTask.mode = 'base_only'`
  runs `VALIDATE → ARM_TRANSPORT → BASE_MOVE → DONE` (event `BASE_ONLY_SUCCEEDED`); target = base_link pose on
  the floor (z = 0, heading about z). Used for home / stations and to drive back between trials, so that no
  tool sends `MoveBase` past `task_server` (SR-4, SR-5).

### Target splitter (geometric baseline, appendix B10)

- Reachability check first (height band and radius); refuse with a reason.
- Base heading θ_B = atan2(u_y, u_x), u = approach direction.
- Base goal p_B = p_T − d·u − R(θ_B)·t (d = stand-off, t = horizontal position of the arm base on the plate
  relative to the base centre). The plate lifts the arm base by t_mount = 25 mm (height only).
- Base control: e = R(θ)ᵀ(p_B − p), e_θ = wrap(θ_B − θ); v = sat(K_p·e, 0.1 m/s), ω = sat(K_θ·e_θ, ω_max);
  stop at ‖e‖ ≤ 10 cm and |e_θ| ≤ 5°.
- After the stop: arm goal = (T_map→base · T_base→arm)⁻¹ · p_T, using the **measured** base pose → IK → 7 joint
  angles → check joint limits and clearance to platform and plate.
- Parameters (all in the target YAML, never in code):

  | Parameter | Value | Status |
  |---|---|---|
  | t_mount, plate thickness (arm base height above the Ridgeback top surface) | 25 mm | decided 10 Nov |
  | t, arm base position on the plate (x, y from base centre) | **x = +0.215 m (forward), y = 0** from `base_link` (given 24 Nov 2026, `real.yaml`); sim keeps 0/0 (sim model, D-14) | decided 24 Nov; arm base height still open (`ridgeback_top_height_m`) |
  | d, stand-off arm base → target | 0.5 m start value, tune in sim (Gen3 reach 902 mm) | proposal |
  | u, approach direction | start pose → target floor projection | proposal |
  | ω_max, base rotation limit | ≤ 0.1 m/s / (horizontal distance arm axis–rotation centre + reach 0.902 m) = 0.1 / 1.117 = 0.0895 rad/s → **0.089 rad/s** in `common.yaml` (sim and real, VR-1) and as hard limit `angular.z` in both `robot.yaml`; checked by `config_schema` at start | SR-3 (V1.4), translation and rotation separate (18 Nov); value 24 Nov |
  | base time limit | 2·(dist / 0.1 m/s + angle / ω_max) + 10 s, computed only in `base_interface`; `task_server` keeps a constant fallback `task.base_step_timeout_s` (300 s) | proposal |
  | IK solver | MoveIt IK service (`moveit_msgs/srv/GetPositionIK`), KDL, 8 roll angles about the tool axis | gate passed in sim 17 Nov |
- Extension F2 (sample candidate base poses on a ring, minimise cost J) is research, **not** committed scope;
  only after M6.

### Two seams that must stay swappable

1. **`PoseSource`** — where is the base? First implementation: odometry. The sim-to-real gap
   measurement (below) may require replacing it (external reference / localization). The coordinator
   must only talk to the interface.
2. **`MotionBackend`** — first: `CmdVelBackend`, own controller on `cmd_vel`; later possibly a Nav2 action
   client (`Nav2Backend` placeholder refuses construction: out of scope).

Further seams (abstract base classes, constructor injection, no monkeypatching): `IkBackend` in
`centaurus_arm` (MoveIt / numeric) and `ArmClient` / `BaseClient` in `centaurus_coordinator` (ROS / stubs).

### Design rules

- **Core logic in plain Python modules without ROS imports** in `<pkg>/core/` (splitting, limit checks,
  state machine, controller law, config validation). ROS nodes are thin wrappers. This makes unit tests fast.
- No topic/action/frame names in code — all from the target YAML.
- Only `arm_interface` sends arm trajectories; only `base_interface` sends base velocities.
- `eps_mirror/mirror_node` and `moveit_display_bridge/display_to_eps_cmd` are removed (19 Nov): a MoveIt
  *plan* (not execute) could move the arm, one plan could arrive twice, and every trajectory went to the
  sim and real topics at once. MoveIt is used for IK, FK and collision checks only.

## 6. Odometry, sim-to-real gap, system identification, acceptance

**Decision:** the base controller closes the loop on `platform/odom/filtered` (EKF of wheel odometry + IMU).
Never "send `cmd_vel` for N seconds" — that was the old test style. The IMU mostly steadies heading;
position still integrates wheel speeds, so mecanum slip still drifts. Gazebo odometry is nearly perfect,
so the Digital Twin hides this.

**Gap measurement + system identification (running now):** same command profiles in sim and on R100-0135,
recorded with `ros2 bag` (`cmd_vel`, `platform/odom`, `platform/odom/filtered`, IMU, controller state):
S1 steps per axis (0.05 / 0.1 m/s in x, y; 0.05 / 0.1 rad/s yaw) → gain, time constant, dead time ·
S2 cross-coupling (pure x / y / yaw) · S3 odometry drift vs external measurement · S4 latency · S5 arm
commanded vs reached. The per-axis model sets the controller gains. Results → SD5.3 decision record.
If the measured error is too large, a correction is added behind `PoseSource` later; there is no separate
error budget — the acceptance test decides.

**Acceptance measurement (agreed 9–10 Nov):**
- Task frame (ADR-013, 18 Nov; replaces "front tip" of 9–10 Nov): origin on the **floor below the rotation
  centre of the Ridgeback (`base_link`) at the start pose**; x forward, y left, z up. Fixed at task start;
  it does not move with the robot. End-effector point = **centre of the tool flange face** (`arm.tip_link`).
- Target = x, y, z + direction of the tool axis. The rotation about the tool axis (joint 7) is **not
  specified and not measured** — the IK may leave it free.
- Position: end-effector centre inside a **sphere of 10 cm radius** around the target (same as VR-2),
  measured externally (floor marks / tape), **never from odometry**.
- Orientation (VR-2, two angles, procedure decided 18 Nov): the **angle to the XY plane** (tilt of the tool
  axis) depends only on the arm, which is precise, and the flat floor: taken from the arm's joint states
  (forward kinematics). The **angle within the XY plane** (heading of the tool axis) also carries the base
  heading error: measure the base heading change against the start with a phone compass/inclination app on
  the platform, add the tool-axis heading relative to the arm base (forward kinematics, logged by
  `task_server` at DONE), compare with the target. No two-plane computation in the coordinator.
- Base (FR-4, V1.4): no separate tolerance; the measured stop pose is reported. 10 cm / 5° is only the
  controller's internal stop criterion.
- The code logs its own estimate (odometry + forward kinematics) so it can be compared with the external
  measurement.

**Consequence for code:** `ExecuteTask` goals carry position + tool-axis direction in the task frame
(convention: ADR-013). The task frame = start pose of `base_link`, projected to the floor (z = 0). Only `task_server` knows the task frame; `MoveBase`
goals and stop poses are in the odometry frame and are converted by the coordinator (ADR-007).
Arm base height = Ridgeback top surface + 25 mm plate.
Measurement and sysid tooling belongs in `centaurus_tests`.

## 7. Test-driven development and CI

Workflow: write the test for the "done when" criterion first → red → green → refactor. PR to `main`
only with green CI. In the SD5.1 skeleton every logic test is already written and marked
`@pytest.mark.xfail(raises=NotImplementedError, strict=True)`: green while the stub raises, red for a
wrong implementation, and an XPASS (strict) forces the owner to remove the marker. Self-tests of the
test doubles live in `test/doubles_test.py` and `centaurus_tests/test/test_doubles.py` and must always
pass. L2 node tests run in-process with `centaurus_tests.doubles.harness.RosHarness` (unique names).
Docstrings use the numpy section layout that `ament_pep257` enforces (`Parameters` / `Returns` /
`Raises` with dashed underlines, summary on the second line).

| Level | Covers | Tools | Runs on | When |
|---|---|---|---|---|
| L1 Unit | pure-Python logic | `pytest`, no ROS | GitHub Actions, ROS 2 Jazzy container | every push |
| L2 Node | one node vs fake action servers / fake odometry (e.g. refuse a 5 s arm move, watchdog zero within 1 s) | `launch_testing` + `pytest` | GitHub Actions | every PR |
| L3 Scenario | headless Digital Twin: `test_task`, `test_cancel`, `test_soak` | `centaurus_tests`, Gazebo without GUI | self-hosted runner on this VM | nightly, before release tags |
| L4 Hardware | same scenario scripts with `target:=real` | manual, safety guidelines | lab | per session, **never from CI** |

Every CI run: `colcon build` of our packages + ament linters + tests. CD = on a version tag, build the
handover Docker image and publish it with a test summary. Headless Gazebo on this VM works (19 Nov,
`centaurus_sim.launch.py headless:=true`); ground truth for L3 is `/centaurus/sim/ground_truth` (Gazebo poses).

## 8. Known issues (`docs/2026-11-05_inventory.md`, updated by the sim checks of 12 Nov)

- Arm mount: the old `robot.yaml` said `parent_link: top_link`, but Clearpath reads the key `parent` and ignores
  `parent_link` (`clearpath_config` 2.9.6, read 17 Nov; ADR-008); the sim setup now says `parent: default_mount`
  (what the model always used). Sim TF: `default_mount` is 0.295 m above `chassis_link`, `top_link` 0.015 m.
  Sim geometry in `sim.yaml` (19 Nov: arm base 0.321 m above the floor, `ridgeback_top_height_m` 0.296 m);
  real: `ridgeback_top_height_m` 0.294 m measured 24 Nov (tape); arm x = 0.215 m, y = 0 (24 Nov); on R100-0135
  `robot.yaml` arm `xyz: [0.215, 0.0, 0.0]` (`base_link → default_mount` = (0, 0, 0.295) on the robot, 25 Nov).
- **Shared twist_mux input:** `<ns>/cmd_vel` (input `external`, prio 1) is also written by Nav2
  `collision_monitor` (zeros for 2 s after each Nav2 drive) and `docking_server`. Decision ADR-006: own
  input `centaurus/cmd_vel` (prio 5, timeout 0.5 s) — created in the sim 18 Nov (ADR-012, `robot.yaml`
  `platform.extras.ros_parameters`); on R100-0135 created 24 Nov with the ±0.1 limits
  (`docs/2026-11-24_lab_results_software_on_robot.md`).
- **Stale commands do not stop the sim base** (18 Nov, ADR-012): after the last `cmd_vel` the base keeps
  moving whatever the stamp; twist_mux and `reference_timeout` are no second stop there. Only explicit
  zero commands from `base_interface` stop it. Test on R100-0135 (lifted, kill `base_interface` while
  driving) before any CENTAURUS drive. Stamp commands with the controller's clock or 0, never wall time
  in the sim.
- ros2_control logs `Error parsing the limits ... {-2*pi}` (19 Nov: cause found): Clearpath's
  `kinova_gen3_7dof.urdf.xacro` (`ros-jazzy-clearpath-manipulators-description` 2.9.15) writes `{-2*pi}`
  without `$` for the position command interface of the continuous joints 1, 3, 5, 7. ros2_control skips
  only those command-interface limits; the URDF joints stay continuous, J2/J4/J6 have numeric limits, and our
  limits come from the URDF joints + `arm.soft_joint_*_deg`. No effect on CENTAURUS; report upstream.
- Lidar is commented out in `robot.yaml`, so AMCL and the costmaps get no data (fine: navigation is out
  of scope; do not enable it just for Nav2).
- VM load with Gazebo GUI + Nav2 (retired `eps_sim.launch.py`): load 14–15 on 4 vCPU. The headless
  `centaurus_sim.launch.py` runs at load ~5 (19 Nov); during scenario runs ~10, because each of our three
  Python nodes uses 40–50 % of a CPU for `/clock` (~325 Hz, `use_sim_time`). Harmless; not on the robot.
  `eps` has no GPU access (groups `render`/`video`), so Gazebo renders in software.
- 11 Ridgeback links (e.g. `front_cover_link`, `axle_link`, `imu_1_link`) have no collision geometry —
  matters for MoveIt collision checking (FR-6).
- **`ExecuteTask` error estimate:** the `MoveArm` result now carries `end_effector_pose` (FK, arm base
  frame); `task_server` turns it into `position_error_m` / `orientation_error_deg` (NaN = no estimate).
  Works end to end once `arm_interface` fills it (FK via `arm.fk_service`). `docs/SD5.1_architecture.md` §10.
- **Arm success without a position check (26 Nov, `docs/tests/2026-11-26_fr1_mounted_individual_trials_summary.md`):**
  on R100-0135 `arm_0_joint_trajectory_controller` logs 'Goal reached, success!' at the end of the trajectory
  time even when the Kinova is in fault and has not moved, and `arm_interface` passes it on (FR-5 gap, Lartey).
  Until fixed, check `end_effector_pose` in every MoveArm result (transport x 0.134 / z 0.338 m, home
  0.457 / 0.434 m in `arm_0_base_link`). A Ridgeback e-stop pressed **during** an arm move puts the Kinova in
  'Joint Fault' (red LED, arm holds, stays powered from VBAT); at rest it does not. Recovery: `systemctl stop
  clearpath-manipulators`, clear the fault in the Kortex Web App (laptop on the service port 192.168.131.10/24,
  `http://192.168.131.40`, no motion), laptop back on a router LAN port, `start clearpath-manipulators`, ping 0 %,
  then MoveArm `transport`.
- **1 Dec 2026 on the mounted robot (`docs/tests/2026-12-01_mounted_on_blocks_session_summary.md`):** F1 seen
  again three times. The Kinova faulted twice in home ↔ transport (10 s), both times near home and with **no**
  e-stop pressed (F11, cause open: battery voltage under load, J6 following error or driver timing); a stop and start
  of `clearpath-manipulators` cleared it without the Web App. Once the arm ignored goals with a green LED after
  another session; only a full power-off helped (F12). **Rest pose (option A) validated on the robot:**
  `scripts/lab/park_steps.py` shutdown t1 → t2 → prepark and back, 6 of 6 steps arrived; pre-park end effector
  (−0.279, −0.006, 0.044) m in `arm_0_base_link`; the wrist housing is only 1–2 cm above the plate there.

## 9. How to work in this repo

- Before coding: state which requirement/test you are addressing.
- Small PRs, one work package each, with tests in the same PR.
- When a fact above turns out wrong, fix this file in the same PR.
- When unsure about scope, safety or a real-robot name: stop and ask the user.
