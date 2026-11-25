# RViz digital shadow of base and arm — record and lab checklist (D4, AP-S1)

- **Status (24 Nov 2026):** code, configuration, RViz files and tests written (branch `d4-rviz-shadow`, based on
  `main` `46cc950` (PR #53), rebased 25 Nov). **Not yet run against the simulation or the robot**: the session that wrote
  it (Claude, cloud workspace) had no ROS 2 and no access to the lab network. Sections 4–6 are the lab
  procedure; their result tables are empty until someone runs them.
- **Requirements:** FR-1 (the workstation shows the live state of both robots in one RViz session), FR-2
  (same launch for sim and real, one argument), VR-1 (Digital Twin first). N-01 in the recommendations
  document (branch `d8-recommendations-next-team`).
- **Safety:** digital *shadow*: data flows robot → RViz only. Nothing in this work package commands a
  robot, starts a node on the robot or changes the robot.

## 1. What was built

`ros2 launch centaurus_bringup shadow.launch.py target:=sim|real [rviz:=true|false]` starts

1. `tf_shadow_relay` (`centaurus_bringup/tf_shadow_relay.py`, pure logic in `core/tf_merge.py` and
   `core/shadow_config.py`):
   - relays dynamic TF of every `shadow.tf_topics` entry unchanged to `/shadow/tf` (RELIABLE, VOLATILE,
     depth 100 = tf2 QoS), at most `shadow.max_dynamic_rate_hz` = 100 Hz per (input, set of child frames);
   - keeps one cumulative set of all static transforms of every `shadow.tf_static_topics` entry, keyed by
     child frame, and republishes the **whole** set as one message on `/shadow/tf_static` (RELIABLE +
     TRANSIENT_LOCAL, depth 1) whenever it changes. A transient_local publisher keeps only its last
     message, so republishing the inputs one by one would lose the other tree for RViz started late;
   - warns once per child frame that two inputs disagree about (other parent or value; latest wins, as
     in tf2);
   - every 10 s logs per input: messages received / relayed and the **median stamp age** (laptop receive
     time − robot stamp). With a few ms of Wi-Fi latency this is the robot/laptop clock offset; above
     `shadow.stamp_age_warn_s` = 0.1 s it warns (chrony, ADR-008).
2. `rviz2` with `rviz/shadow_<target>.rviz`, `/tf` → `/shadow/tf`, `/tf_static` → `/shadow/tf_static`, and
   the tool topics `/initialpose`, `/goal_pose`, `/clicked_point` remapped to `/shadow/rviz/...`.

| | sim (`config/sim.yaml`) | real (`config/real.yaml`) | Source |
|---|---|---|---|
| `shadow.tf_topics` | `/r100_0000/tf` | `/r100_0135/tf`, `/r100_0135/manipulators/tf` | CLAUDE.md §4 (12 Nov); interface doc §2.2 (9 Nov); record 19 Nov, finding 3 |
| `shadow.tf_static_topics` | `/r100_0000/tf_static` | `/r100_0135/tf_static`, `/r100_0135/manipulators/tf_static` | idem |
| `shadow.robot_description_topics` | `/r100_0000/robot_description` (base + arm) | `/r100_0135/robot_description`, `/r100_0135/manipulators/robot_description` | sim.yaml (18 Nov); interface doc §2.2 (9 Nov); record 19 Nov |
| `shadow.odom_topic` | `/r100_0000/platform/odom/filtered` | `/r100_0135/platform/odom/filtered` | = `base.odom_topic` |
| `shadow.fixed_frame` | `odom` | `odom` | header frame of the odometry |

Outputs, warning threshold, report period and rate cap are in `common.yaml` (same for both targets).

### Deviations from the task design, and why

- **Shared values in `common.yaml`**, not in sim/real: the outputs must be the same for both targets
  (FR-2); a test checks that sim.yaml and real.yaml do not override them.
- **Rate cap** (not in the design): the arm controller manager runs at 1 kHz (19 Nov) and the rate of
  `/r100_0135/manipulators/tf` is not measured. A Python relay at 1 kHz could saturate a VM core. 100 Hz
  leaves the normal 16–50 Hz streams untouched; 0 disables the cap. It does not reduce the Wi-Fi traffic
  (RViz directly would receive the same).
- **Stamp-age monitor** (not in the design): measures the clock offset continuously, from the data RViz
  actually uses, in addition to the one-off `date` comparison.
- **Explicit read-only tool list and tool remaps**: RViz's default tool set contains SetGoal and
  SetInitialPose, which publish. The shadow RViz files list only MoveCamera, Select, FocusCamera, Measure,
  and the launch remaps the tool topics into `/shadow/rviz`, so even a tool added by hand reaches no robot.
- **Per-target RViz files, checked twice**: a test and the launch itself compare each file with its YAML
  (every RobotModel description topic and every other topic must come from the YAML, same fixed frame,
  no publishing tool). The launch refuses on any difference.
- **Odometry display** (arrow, keep 1) next to the robot model: shows the base pose from
  `platform/odom/filtered` directly, so "base pose follows odometry" can be seen in RViz.
- `/tf` and `/tf_static` are refused as outputs: every TF user on domain 0 reads them without opting in.

## 2. Tests

| File | Level | Content | Run where |
|---|---|---|---|
| `test/test_tf_merge.py` | L1 | static set (both trees kept in any order, identical resend is no change, conflicts, order), stamp age (median, sign, window), rate cap | here: **pass** |
| `test/test_shadow_config.py` | L1 | both targets valid; **outputs outside `/r100_*` and `/centaurus`** (plain string test); inputs in the target namespace; sim one tree / real two; refusals (empty = TODO VERIFY, relative, duplicate, output = input, `/tf`, robot or `/centaurus` prefix, bad numbers); RViz files match the YAML, one RobotModel per description, no publishing tool | here: **pass** |
| `test/test_tf_shadow_relay_node.py` | L2 (`RosHarness`) | late subscriber gets both trees in ONE message; dynamic TF of both inputs relayed unchanged; changed static frame republishes the whole set; identical resend not republished; node publishes only its two outputs (+ `/rosout`, `/parameter_events`); refusal before any publisher exists | CI 25 Nov: **10 passed** |
| `test/test_shadow_launch.py` | launch | arguments; relay + rviz2 for both targets; `use_sim_time` only in sim; refusal of an empty name and of a non-matching RViz file; no namespace | CI 25 Nov: **10 passed** |
| `test/test_bringup_config.py` (existing) | config | sim/real same keys (now incl. `shadow.*`) | CI 25 Nov: passed |

Run here on 24 Nov (Python 3.13, pytest 9, no ROS): `test_tf_merge.py` + `test_shadow_config.py` **105 passed**;
flake8 with the `ament_flake8` settings (max line 99, google import order) and pydocstyle with the
`ament_pep257` ignores: no findings for the whole package. The relay node and the launch logic were
additionally exercised once with stub ROS modules (not committed): merge, conflict warning, rate cap,
+5 s offset warning, refusals.

CI on PR #56 (25 Nov, run 45586828919, ROS 2 Jazzy container): `colcon build` + `colcon test` green,
540 tests, 0 failures; `centaurus_bringup` 119 passed, including all L2 and launch tests above.

On the lab VM (same as CI, to have the package installed there):

```bash
cd ~/clearpath_ws && colcon build --symlink-install --packages-select centaurus_bringup centaurus_tests
source install/setup.bash
colcon test --packages-select centaurus_bringup --event-handlers console_direct+ && colcon test-result --verbose
```

## 3. Lab session: preconditions and safety

- Session rules of `docs/SAFETY.md` (draft) and the Operation & Safety Guidelines: two people, one only on the
  e-stops; Ridgeback **on blocks**; PS4 joystick **off**; arm at rest. **No motion is part of this procedure.**
- Nothing here publishes to the robot. Do not start `centaurus.launch.py` or any arm/base node. Never
  `eps_kinova.launch.py` or `scripts/eps_kinova_connect.sh`.
- No `apt install` and no change on the robot (files, services, chrony, packages) without asking Josh.
- No Gazebo on the lab network on domain 0 while the robot is up (`docs/SAFETY.md` §6.1): the sim check
  (section 5) runs on the cloud VM, or with the robot off the network, or with another `ROS_DOMAIN_ID`.
- Robot fully booted (Kinova powered **before** the Ridgeback, Test #6 finding 1); on the robot
  `ping -c 100 -i 0.2 -q 192.168.131.40` → 0 % loss (24 Nov finding 1).

## 4. Read-only checks on the robot (task step 2) — results: open

From the laptop VM on the lab network (or `ssh robot@192.168.4.2`), workspace sourced:

```bash
ros2 topic list --no-daemon | grep -E "tf|robot_description"
for t in /r100_0135/tf /r100_0135/tf_static /r100_0135/manipulators/tf /r100_0135/manipulators/tf_static \
         /r100_0135/robot_description /r100_0135/manipulators/robot_description; do
  ros2 topic info -v "$t"; done                                   # publishers and QoS
ros2 run tf2_ros tf2_echo base_link default_mount --ros-args -r /tf:=/r100_0135/tf -r /tf_static:=/r100_0135/tf_static
ros2 run tf2_ros tf2_echo odom base_link --ros-args -r /tf:=/r100_0135/tf -r /tf_static:=/r100_0135/tf_static
ros2 topic echo /r100_0135/robot_description --once --field data | grep -c 'arm_0_'      # does the platform URDF contain the arm?
ros2 topic hz /r100_0135/manipulators/tf      # ~10 s, Ctrl-C (rate cap is 100 Hz)
ros2 topic hz /r100_0135/tf
# meshes RViz must find on the laptop:
for t in /r100_0135/robot_description /r100_0135/manipulators/robot_description; do
  ros2 topic echo "$t" --once --field data | grep -o 'package://[A-Za-z0-9_]*' | sort -u; done
ros2 pkg prefix clearpath_platform_description clearpath_manipulators_description kortex_description
```

| Check | Expected | Found |
|---|---|---|
| TF / description topics exist | the six topics above | |
| Publishers, QoS of `*/tf_static` and descriptions | RELIABLE + TRANSIENT_LOCAL (robot_state_publisher) | |
| `base_link → default_mount` in the base tree | transform found (otherwise the arm tree is not connected) | |
| `odom → base_link` on `/r100_0135/tf` | transform found (EKF publishes TF) | |
| Platform URDF contains `arm_0_` links | 0 → keep two RobotModels; > 0 → arm drawn twice, decide config (section 7) | |
| Rate of `manipulators/tf`, `tf` | | |
| Mesh packages referenced / installed on the laptop | | |

## 5. Clock offset laptop vs robot — result: open

```bash
# on the laptop VM, in one line (offset = robot − laptop, uncertainty = half the ssh round trip):
t0=$(date +%s.%N); r=$(ssh robot@192.168.4.2 date +%s.%N); t1=$(date +%s.%N); \
python3 -c "print(f'robot - laptop = {$r - ($t0 + $t1) / 2:+.3f} s (+- {($t1 - $t0) / 2:.3f} s)')"
timedatectl                                   # laptop VM
ssh robot@192.168.4.2 timedatectl             # robot: 'System clock synchronized', 'NTP service'
ssh robot@192.168.4.2 'chronyc tracking || true'   # read only; may not be installed
```

The relay then logs the stamp age per input every 10 s (section 6). Both values go into the table.

| Measurement | Value |
|---|---|
| `date` offset robot − laptop (± uncertainty) | |
| `timedatectl` laptop / robot (synchronized? NTP?) | |
| Relay: median stamp age `/r100_0135/tf` / `/r100_0135/manipulators/tf` | |

## 6. Verification

### 6.1 Against the Digital Twin (VR-1, task step 4) — result: open

On the cloud VM `centaurus-poc` (VNC desktop, e.g. `DISPLAY=:1`); **ask Josh before starting the sim**:

```bash
ros2 launch centaurus_bringup centaurus_sim.launch.py               # headless; robot after ~1 min
ros2 launch centaurus_bringup shadow.launch.py target:=sim           # second terminal
# afterwards: Ctrl-C both, then check nothing is left:
ps aux | grep -E 'gz sim|ruby|rviz2|tf_shadow_relay|ros2 launch' | grep -v grep
```

Pass if: RViz shows the Ridgeback with the arm on the mount; RobotModel and TF status OK (no "No transform"
errors); relay log `static TF set: N frames`, no warnings after the spawn; screenshot saved to
`results/2026-11-xx_rviz_shadow/`.

### 6.2 Against R100-0135, read-only (FR-1, task step 5) — result: open

On the laptop VM on the lab network:

```bash
ros2 launch centaurus_bringup shadow.launch.py target:=real
# second terminal: the shadow carries both trees, connected through default_mount
ros2 run tf2_ros tf2_echo odom arm_0_end_effector_link --ros-args -r /tf:=/shadow/tf -r /tf_static:=/shadow/tf_static
ros2 run tf2_ros tf2_echo odom base_link --ros-args -r /tf:=/shadow/tf -r /tf_static:=/shadow/tf_static
ros2 topic echo /r100_0135/platform/odom/filtered --once --field pose.pose
ros2 topic echo /r100_0135/platform/joint_states --filter "'arm_0_joint_1' in m.name" --once   # arm joints
# read-only proof: what the shadow publishes
ros2 node info /tf_shadow_relay --no-daemon
ros2 node info /shadow_rviz --no-daemon
```

| Check | Pass if | Found |
|---|---|---|
| Base and arm in one RViz, arm on the mount | both RobotModels OK, arm not at the origin | |
| No TF errors | TF display and RobotModels without errors / warnings | |
| `odom → arm_0_end_effector_link` on the shadow | transform found | |
| Arm joints = Kortex Web App (J1…J7) | same values (Web App only through the Ridgeback service port, 19 Nov finding 6) | |
| Base pose = odometry | `tf2_echo odom base_link` = `odom/filtered` pose | |
| Relay publishes only `/shadow/tf`, `/shadow/tf_static` (+ `/rosout`, `/parameter_events`); RViz no tool topic | `ros2 node info` | |
| Screenshot | saved | |

"Base pose follows odometry" while the base moves is not part of this procedure (no motion). Keep the shadow
open during the next approved base session and note it there; it sends nothing.

## 7. Open points

1. All results of sections 4–6 (no lab access in the writing session).
2. If the platform URDF already contains the arm, the arm is drawn twice (same pose). Either keep it, or list
   only one description in `real.yaml` — a configuration change, no code change (FR-2).
3. If `default_mount` is not in the base tree, the arm tree hangs unconnected in RViz; the fix would be on
   the robot (`robot.yaml` manipulator `parent`), not in the shadow. Not expected (sim TF has it).
4. Mesh packages missing on the laptop VM → links without meshes. Installing them is an `apt install` on the
   VM: ask first.
5. Clock offset above 0.1 s → chrony between laptop and robot (ADR-008 step 4): a change on the robot, ask
   first.
6. Two shadows on one ROS domain (two laptops) both publish `/shadow/tf`; harmless (same data) but doubles the
   traffic between them. One shadow per lab network.
7. The shadow pose is the odometry estimate, not the true pose (N-01); acceptance stays external (VR-2).
8. Markers for the task target, base goal, measured stop pose and TaskStatus text (task item 4) not done.
