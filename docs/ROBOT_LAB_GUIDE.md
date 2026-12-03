# Robot lab guide — from the laptop VM to a moving R100-0135

Step by step: connect the laptop VM to the robot, put the coordination software on the robot, start it,
and move the arm and the base. Written after the first combined motion on 25 Nov 2026
(`docs/2026-11-25_lab_log_first_combined_motion.md`); every command below ran that day.

**Safety first.** This guide does not replace `docs/SAFETY.md`: roles (operator, checker, a safety person
at each e-stop), zone, e-stop checks and the hardware test plan (`docs/2026-11-24_hardware_test_plan.md`)
apply. Read every motion command aloud before Enter. First motion of the day with the Ridgeback **on
blocks**. Press the Kinova e-stop only in an emergency: the arm has no brakes and drops.

> **Arm in park → no named pose, no task.** Park is the power-off pose with the wrist on the plate
> (technician form J2 −84°, J4 +93°, J6 +92°; mirror form J1 179°, J2 83°, J4 −93°, J6 −92°). From
> there `MoveArm transport` / `home` and every `ExecuteTask` (which starts with the transport step)
> are **accepted by the software** — every joint stays inside its limits and the FR-6 path check is
> off on the robot — but the direct move drives the flange about 1.5 cm into the plate and swings it
> 0.82 m behind the arm base (3D model, 30 Nov). Leave park only with the validated steps of the lab
> runbook §8.1 (`scripts/lab/park_steps.py`), Digital Twin first.

## Machines and addresses

| Machine | Address | Notes |
|---|---|---|
| Lab router (MikroTik, `CENTAURUS-LAB`) | 192.168.4.1 | laptop on a **cable** to the router |
| Ridgeback onboard computer | 192.168.4.2 (Wi-Fi), user `robot` | runs Clearpath, the Kinova driver and our three nodes |
| Laptop VM (VirtualBox, Ubuntu 24.04, ROS 2 Jazzy) | 192.168.4.x (bridged) | sends goals, runs `operator_heartbeat`, checks |
| Kinova Gen3 | 192.168.131.40 | on the robot's own network behind the Netgear switch |

## 1. Once per laptop VM

1. **VirtualBox network:** adapter 1 = **Bridged Adapter** on the laptop's **Ethernet** card (not Wi-Fi);
   adapter 2 = NAT (internet, GitHub). Check in the VM: `ip -4 -br addr` shows a 192.168.4.x address.
2. **Repository:** `git clone git@github.com:jsh2003/centaurus-env.git ~/centaurus-env`.
3. **SSH key on the robot**, so no password is needed for copying (type the robot password once):
   ```bash
   ssh-copy-id robot@192.168.4.2
   ```
4. **Workspace** `~/centaurus_lab_ws` with the same commit as the robot (step 3 below makes the archive):
   ```bash
   mkdir -p ~/centaurus_lab_ws/src && tar xzf ~/centaurus-<commit>.tgz -C ~/centaurus_lab_ws/src --strip-components=1
   cd ~/centaurus_lab_ws && source /opt/ros/jazzy/setup.bash
   colcon build --packages-select centaurus_interfaces centaurus_tests centaurus_arm centaurus_base centaurus_coordinator centaurus_bringup
   ```
   Robot and VM must run **the same commit**: Jazzy silently ignores messages whose interface types differ.

## 2. Every session: switch on and check

1. **Ridgeback on, then the Kinova within about 10 s.** Since 25 Nov the arm is fed from the Ridgeback VBAT
   port, so it cannot be switched on first. Wait until it has booted (light steady): the Kortex driver on the
   robot only connects to an arm that is already up, which is why point 3 restarts the services. `start robot`
   of the session script (`scripts/session/README.md`) waits for the bringup and runs the recovery of point 4.
2. Wait until the Ridgeback Wi-Fi has 192.168.4.2 (`ping 192.168.4.2` from the VM answers).
3. **Restart the Clearpath services once** (boot order: Fast DDS must start after the Wi-Fi has its
   address, otherwise the VM sees no robot topics):
   ```bash
   ssh -t robot@192.168.4.2 sudo systemctl restart clearpath-robot
   ```
4. **Arm link, on the robot** (wait about 30 s after the restart):
   ```bash
   ssh robot@192.168.4.2 'ping -c 100 -i 0.2 -q 192.168.131.40'
   ```
   It must show **0 % packet loss**. Anything above 0 % is a stuck driver session (not the cable):
   ```bash
   ssh -t robot@192.168.4.2 sudo systemctl stop clearpath-manipulators
   ssh -t robot@192.168.4.2 sudo systemctl start clearpath-manipulators
   ```
   and measure again.
5. **Arm controllers active** (`ros2 control` is not installed on the robot):
   ```bash
   ssh robot@192.168.4.2 'source /etc/clearpath/setup.bash; ros2 service call /r100_0135/manipulators/controller_manager/list_controllers controller_manager_msgs/srv/ListControllers' | grep -oE "name='[a-z_0-9]+'|state='[a-z]+'"
   ```
   Both `arm_0_joint_trajectory_controller` and `joint_state_broadcaster` must be `active`.
6. **Arm pose:** read the joints (`/r100_0135/platform/joint_states`, or `pre` of the lab runbook). In
   **park** (see the box at the top): stop here, no named pose and no task.
7. **Kortex Web App:** no warning, speed limit set (SAFETY.md OPEN-5). If J4 is beyond ±145° (and the
   arm is **not in park**: Web App Home or Retract from park has the same collision as above), the
   arm owner moves it back with the driver stopped (`sudo systemctl stop clearpath-manipulators`), then
   restart it as in point 4. Do not use the Web App while the driver runs: it takes the arm away from
   the driver (driver logs `error code : 104`).

## 3. Only when the software changed: put a commit on the robot

On the VM (example: the current `main`):
```bash
cd ~/centaurus-env && git fetch && git checkout main && git pull
git archive --format=tar.gz -o ~/centaurus-$(git rev-parse --short HEAD).tgz HEAD packages
scp ~/centaurus-$(git rev-parse --short HEAD).tgz robot@192.168.4.2:~
```
On the robot (`ssh robot@192.168.4.2`), keep the old workspace as a backup:
```bash
mv ~/centaurus_ws ~/centaurus_ws_backup_$(date +%Y%m%d_%H%M)
mkdir -p ~/centaurus_ws/src && tar xzf ~/centaurus-<commit>.tgz -C ~/centaurus_ws/src --strip-components=1
cd ~/centaurus_ws && source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash
colcon build --packages-select centaurus_interfaces centaurus_tests centaurus_arm centaurus_base centaurus_coordinator centaurus_bringup --parallel-workers 2
```
Rebuild the VM workspace from the same archive (section 1, point 4). Lab values that are not in the
repository yet (see the latest lab log) must be set again in `~/centaurus_ws/src/centaurus_bringup/config/real.yaml`
before the build.

## 4. Start the coordination software on the robot

In a tmux session, so it keeps running when SSH drops:
```bash
ssh robot@192.168.4.2
tmux new -s centaurus
source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash && source ~/centaurus_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached rviz:=false
```
Expected: `base_interface ready ... limits 0.1 m/s, 0.089 rad/s` and `arm_interface ready ... IK numeric`
(`IK moveit` with the lab values of 25 Nov: MoveIt on in `/etc/clearpath/robot.yaml` and `ik_backend: moveit`).
Leave tmux with Ctrl+B then D; back in with `tmux attach -t centaurus`. For the first combined motion
procedure add `test_overlay:=short_reach` (branch `d7-first-combined-motion`).

## 5. Laptop VM terminals

**Every new terminal** first needs (otherwise `ros2: command not found`):
```bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; source /opt/ros/jazzy/setup.bash && source ~/centaurus_lab_ws/install/setup.bash
```

| Terminal | Command | |
|---|---|---|
| L1 | `ros2 run centaurus_coordinator operator_heartbeat --ros-args --params-file ~/centaurus_lab_ws/install/centaurus_bringup/share/centaurus_bringup/config/common.yaml` | runs all the time; without it every task stops (SR-5) |
| L2 | `ros2 topic echo /centaurus/task_status` | runs all the time, to watch |
| L3 | the commands of section 6 | |

Check in L3 before moving anything:
```bash
ros2 topic echo /centaurus/base/status --once     # estop, watchdog_tripped, moving, x, y, yaw
ros2 topic echo /centaurus/arm/status --once      # in_transport_posture, moving, last_error
```

## 6. Move

Copy the commands, do not retype them (a missing space after `:` breaks the goal).

**a. Reset once** after starting the software and after every e-stop (released and reset):
```bash
ros2 service call /centaurus/reset std_srvs/srv/Trigger
```
Expected `success=True`; `/centaurus/base/status` then shows `watchdog_tripped: false`. A refusal names
the reason (e.g. `e-stop active`, `heartbeat stale`).

**b. Arm to transport** (10 s, ≥ 8 s is the minimum, SR-3). **Only from home or near transport, never
from park** (box at the top):
```bash
ros2 action send_goal --feedback /centaurus/arm/move_arm centaurus_interfaces/action/MoveArm "{named_pose: transport, duration_s: 10.0}"
```
Expected `success: True` and `in_transport_posture: true`. The base refuses to drive otherwise (SR-6).

**c. Base only**, e.g. 0.30 m forward. The goal is in the `odom` frame, so add the distance to the
current `x`, `y` from `/centaurus/base/status` (after a restart of the robot it starts at 0, 0, 0):
```bash
ros2 action send_goal --feedback /centaurus/base/move_base centaurus_interfaces/action/MoveBase "{frame_id: odom, x: 0.30, y: 0.0, yaw: 0.0}"
```
The base stops as soon as it is within 10 cm / 5° of the goal, at ≤ 0.1 m/s.

**d. Full task** (arm → transport, base → goal, arm → target; **not from park**), target in the task frame (floor below
`base_link` at the start, x forward, y left, z up, tool axis down):
```bash
ros2 action send_goal --feedback /centaurus/execute_task centaurus_interfaces/action/ExecuteTask "{target: {header: {frame_id: centaurus_task}, pose: {position: {x: 0.865, y: 0.0, z: 0.619}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"
```
L2 shows `ARM_TRANSPORT` → `BASE_MOVE` → `ARM_REACH` → `DONE`.

**Stop:** Ctrl+C in L3 cancels the task; both robots stop within 1 s and the state becomes `STOP` →
reset (a) before the next task. In any doubt press the Ridgeback e-stop first.

## 7. End of the session

1. Arm to transport (6b), then press the Ridgeback e-stop.
2. Robot: `tmux attach -t centaurus`, Ctrl+C. VM: Ctrl+C in L1 and L2.
3. Check that nothing of ours publishes on the base input any more:
   ```bash
   ros2 topic info -v /r100_0135/centaurus/cmd_vel
   ```
4. Support the arm before the Kinova is switched off (no brakes).
5. Write the lab log (`docs/<date>_lab_log_....md`): what ran, what was changed on the robot, findings.

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `ros2: command not found` | new terminal without the ROS environment | the line at the top of section 5 |
| `yaml.parser.ParserError ... expected ',' or '}'` | typo in the goal | copy the command again |
| task fails with `base watchdog tripped` | base watchdog latched (start-up, e-stop) | reset (6a) |
| reset refused `e-stop active` / `heartbeat stale` | e-stop pressed, or L1 / robot software not running | release + reset button on the robot; start L1; check section 4 |
| `arm joint state stale ... Kinova link lost?` | Kortex driver lost the arm | section 2, points 4–7 |
| arm move refused, J4 beyond 145° | arm outside the software limit | Web App → Retract, then restart `clearpath-manipulators` |
| VM cannot ping 192.168.4.1 / .2, the laptop can | VirtualBox bridge lost the cable | VM menu Devices → Network → reconnect the cable, or `sudo nmcli connection up netplan-enp0s3` in the VM, or restart the VM |
| arm in park (wrist on the plate) | power-off pose | no `MoveArm transport` / `home`, no task: runbook §8.1 steps, `scripts/lab/park_steps.py` |
| VM sees no `/r100_0135/...` topics | Clearpath started before the robot Wi-Fi had its address | section 2, point 3 |
| `ros2 topic hz` on the robot shows nothing | known discovery problem of the robot's own CLI | check from the VM instead |
