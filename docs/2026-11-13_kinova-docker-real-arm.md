# Kinova Gen3 via Docker on Apple Silicon, mock and real arm (2026-11-13)

**Result:** the Kinova Gen3 ROS 2 driver runs in a Docker container (`Dockerfile.kinova`) on an
Apple Silicon Mac, without the handover VM. Validated on 13 Nov 2026 with mock hardware and on the
real arm: driver connected, both controllers active, `/joint_states` identical to the Kortex Web App,
and the arm was then moved successfully from the container (operator report; trial details not yet logged).

**Why:** the handover VM cannot run on Apple Silicon (VirtualBox refuses x86 guests,
`VBOX_E_PLATFORM_ARCH_NOT_SUPPORTED`). This contributes to D4 / O-2 (common environment) and is a
first building block of the Docker handover image.

**Not yet recorded:** a full 10-trial Test #1 log (C4 format) from the container. See "Open points".

---

## 1. Key facts

- **No SSH into the Kinova.** The arm has no user login. Access only via the Kortex Web App
  (`http://192.168.1.10`) and the Kortex API, which the ROS 2 driver uses.
- **ROS 2 topics come from the driver, not from the arm.** Without a running driver there are no topics.
- **Kortex API is Linux x86_64 only** ([kortex_api changelog](https://index.ros.org/p/kortex_api/)).
  On Apple Silicon the image runs as `linux/amd64` under Rosetta.
- **ros2_kortex for Jazzy is source-only** ([README](https://github.com/Kinovarobotics/ros2_kortex)).
  The image builds it at the commit pinned in `centaurus.repos`.
- **Real arm needs `use_internal_bus_gripper_comm:=false`.** Without it the hardware interface looks
  for `robotiq_85_left_knuckle_joint`, which is not in the URDF, and `controller_manager` never starts.
  Mock hardware does not show this. The previous team set the same flag in `eps_kinova.launch.py`.
- **Do not run `eps_kinova.launch.py` in the container:** it sets `launch_rviz: true` (no display)
  and starts the retired `mirror_node` (CLAUDE.md §5).

## 2. Verified interfaces (standalone arm, `kortex_bringup/gen3.launch.py`)

Read on the real arm and with mock hardware, 13 Nov 2026 (`ros2 topic list -t`, `ros2 action list -t`,
`ros2 control list_controllers`).

| Purpose | Name | Type / note |
|---|---|---|
| Arm motion | `/joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| Joint names | `joint_1` … `joint_7` | no prefix |
| Joint states | `/joint_states` | `sensor_msgs/msg/JointState`, `frame_id: base_link`, joints in order 1–7 |
| Trajectory topic | `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` |
| Speed scaling | `/joint_trajectory_controller/speed_scaling_input` | `control_msgs/msg/SpeedScalingFactor` |
| Cartesian twist | `/twist_controller/commands` | `geometry_msgs/msg/Twist`; `twist_controller` (picknik_twist_controller) **inactive** |
| Controllers | `joint_trajectory_controller`, `joint_state_broadcaster` | both `active` |
| Other | `/robot_description`, `/tf`, `/tf_static` | |

These names are for the arm **without** the Clearpath stack. Once the arm is mounted and started
through the Clearpath configuration, names and prefixes may change (in sim: `arm_0_` prefix,
`/r100_0000/...`). `config/real.yaml` is therefore left unchanged.

## 3. One-time setup on the Mac

1. Install Docker Desktop ("Mac with Apple Silicon"), start it, wait for "Engine running".
2. Settings → General: Virtual Machine Manager = **Apple Virtualization framework**; scroll down,
   tick **Use Rosetta for x86_64/amd64 emulation on Apple Silicon**; Apply & restart.
   ([Docker Desktop settings](https://docs.docker.com/desktop/settings/mac/))
3. Settings → Resources: Memory ≥ 8 GB, CPUs 4; Apply & restart.
4. Build from the repository root (needs Internet; kortex_driver downloads the Kortex API):

```bash
docker build --platform linux/amd64 -f Dockerfile.kinova -t centaurus-kinova .
```

Measured 13 Nov 2026 on a MacBook Air: 2,572 s (≈ 43 min), of which 2,370 s rosdep.
`--platform linux/amd64` is required: without it Docker builds arm64 and the Kortex API does not exist.

**Image contents:** `ros:jazzy-ros-base`; `ros2_kortex`, `ros2_robotiq_gripper`, `serial` from
`centaurus.repos`; `eps_bringup`, `eps_mirror` from `packages/`. No Gazebo, no Clearpath simulation,
no MoveIt build. No patch from `patches/` applies to `ros2_kortex`.

## 4. Mock-hardware validation

```bash
# Terminal 1 (Mac)
docker run -it --rm --platform linux/amd64 --name kinova centaurus-kinova
# then, at the root@...:/ws# prompt (pasting both lines at once loses the second one):
ros2 launch kortex_bringup gen3.launch.py robot_ip:=192.168.1.10 use_fake_hardware:=true launch_rviz:=false

# Terminal 2 (Mac)
docker exec -it kinova bash
```

| Check | Result |
|---|---|
| `ros2 action list -t` | `/joint_trajectory_controller/follow_joint_trajectory` present |
| C1 `ros2 topic echo /joint_states --once` | all joints 0.0 |
| C2 Zero, `time_from_start` 15 s | Goal accepted, SUCCEEDED, `error_code: 0` |
| C3 Retract, 15 s | Goal accepted, SUCCEEDED, `error_code: 0` |
| Pose after C3 | `0.0, -0.3491, 3.1416, -2.5482, 0.0, -0.8727, 1.5708` (exact target) |

## 5. Real-arm procedure

Operation & Safety Guidelines apply in full: safety perimeter, one person only at the e-stop,
two-person rule for every motion command, ≥ 8 s per movement, free space above the arm,
no mechanical brakes (support the arm before power-off).

**Gate 1 — network and driver (no motion)**

1. Ethernet from the Mac to the "Communication" port of the Kinova base; robot on, LED green.
2. Mac: System Settings → Network → Ethernet adapter → Details → TCP/IP → Manually:
   `192.168.1.12`, `255.255.255.0`, router empty. `ping -c 3 192.168.1.10`.
3. Terminal 1: `docker run -it --rm --platform linux/amd64 --name kinova centaurus-kinova`
4. In the container: `ping -c 3 192.168.1.10` (works with Docker's default network).
5. Start the driver:

```bash
ros2 launch kortex_bringup gen3.launch.py robot_ip:=192.168.1.10 dof:=7 use_internal_bus_gripper_comm:=false launch_rviz:=false
```

6. No `ERROR` in Terminal 1. Never command the arm from the Web App while the driver runs.

**Gate 2 — read-only check**

1. Terminal 2: `docker exec -it kinova bash`, `ros2 control list_controllers` → both active.
2. `ros2 topic echo /joint_states --once`, compare with the Web App (degrees > 180 → subtract 360, then to rad).
3. Watch Terminal 1 for 2–3 min for overruns.

**Gate 3 — motion (Test #1, C2 then C3)**

0. J4 must be within ±2.57 rad. If not: driver off (Ctrl+C), check Web App warnings,
   Web App → Actions → Retract (J4 ≈ 214° = −146°), driver on, read `/joint_states` again.
1. Zero, then Retract, each as **one line** (precaution for J3 near ±π, finding 4; ADR-011 shows the
   controller takes the short way, so the detour can be dropped after the hardware check):

```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7], points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 15, nanosec: 0}}]}}'
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7], points: [{positions: [0.0, -0.3491, 3.1416, -2.5482, 0.0, -0.8727, 1.5708], time_from_start: {sec: 15, nanosec: 0}}]}}'
```

**Shutdown:** arm in Retract → Ctrl+C in Terminal 1 → `exit` in both terminals (container is removed,
`--rm`) → unplug Ethernet → support the arm → power off.

## 6. Real-arm findings (13 Nov 2026)

**1. Gripper flag.** First launch: `Joint 'robotiq_85_left_knuckle_joint' not found in URDF`; Terminal 2
waited forever on `/controller_manager/list_controllers`. Fixed with `use_internal_bus_gripper_comm:=false`.

**2. Joint states match the Web App** (Web App → converted → ROS):

| Joint | Web App (°) | Converted (rad) | `/joint_states` (rad) |
|---|---|---|---|
| J1 | 354.448 | −0.0969 | −0.0969 |
| J2 | 335.92 | −0.4203 | −0.4203 |
| J3 | 181.257 | −3.1197 | −3.1197 |
| J4 | 208.087 | −2.6514 | −2.6514 |
| J5 | 0.046 | 0.0008 | 0.0008 |
| J6 | 315.604 | −0.7749 | −0.7749 |
| J7 | 89.971 | 1.5703 | 1.5703 |

Torques agree too (J4: −4.224 Nm Web App, −4.236 Nm ROS).

**3. J4 stood outside the URDF limit** (−151.9°, −2.6514 rad):

| Source | J4 limit |
|---|---|
| URDF, `kortex_description/arms/gen3/7dof/urdf/gen3_macro.xacro` l. 264 | ±2.57 rad (±147.3°) |
| ros2_control command limit, `kortex.ros2_control.xacro` l. 94–95 | ±2.66 rad (±152.4°) |
| Table F1 of the team's Kinova setup procedure | ±2.58 rad (±147.8°) |

The hardware allows the pose, the model does not. Whether the trajectory controller accepts a goal
from a start state outside the URDF limit was not tested; Gate 3 step 0 avoids the case.

**4. J3 at the ±π boundary.** J3 read −3.1197 rad; Retract targets +3.1416. Sent directly, Retract may
turn J3 almost a full revolution. Always Zero first, then Retract.
*Update 18 Nov (ADR-011):* J3 is a continuous joint and the Jazzy JointTrajectoryController takes the
short way across ±π (sim test: +3.0 → −3.0 moved 0.28 rad). A direct Retract from −3.12 is expected to
move J3 by 0.02 rad. The Zero detour stays in this manual procedure until that is confirmed on the
real arm.

**5. Control-loop overruns under emulation.** At startup up to 8.1 ms per cycle (target < 1 ms);
in steady state 1.0–1.3 ms about once per second (2 missed cycles), almost all write time to the arm.
`Could not enable FIFO RT scheduling policy` as in the VM. Motion worked in this session; continuous or longer overruns are a no-go for motion.

**6. Kortex Web App** showed a "Warning" and one notification during the session; content not recorded.

## 7. Troubleshooting

| Symptom | Cause / action |
|---|---|
| `Joint 'robotiq_85_left_knuckle_joint' not found in URDF` (real arm only) | Add `use_internal_bus_gripper_comm:=false` |
| `list_controllers` keeps "waiting for service /controller_manager/..." | Driver failed; the cause is in Terminal 1 |
| J4 outside ±2.57 rad | Gate 3 step 0 (Web App Retract with the driver off) |
| J3 near ±3.14 rad | Zero before Retract (precaution until the hardware check of ADR-011) |
| Empty `root@…:/ws#` prompt, nothing launched | Two lines pasted at once; type the launch command again |
| "A message was lost!!!" on `topic echo` | QoS notice, harmless |
| `Goal was rejected` / `arguments are required` | Comma instead of decimal point, or command split over lines |

## 8. Open points

- [ ] Run and log 10 trials of Test #1 from the container (C4 format) to compare with the VM (9/10).
- [ ] Record what the Web App "Warning" was.
- [x] J4 = −151.9°: inside the Clearpath URDF (±152.4°, Route B), outside `kortex_description` (±147.3°,
      Route A). Since 18 Nov `arm_interface` uses the limits of the description it runs with and allows a
      way back inside (`centaurus_arm/core/limits.py`). Still worth asking the supervisors which firmware
      limits the Web App shows (Actuators › Safety).
- [ ] Add the gripper flag and the J3/J4 notes to the team's Kinova setup & test procedure.
- [ ] Decide whether real-arm control from an emulated container is acceptable for later tests,
      or whether an x86 host is required (CLAUDE.md §4, compute location).
