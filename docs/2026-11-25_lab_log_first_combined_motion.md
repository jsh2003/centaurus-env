# Lab log — first motion of arm and base on R100-0135, 25 Nov 2026

- **What:** the coordination software moved the real robot for the first time: arm to `transport`, then
  one full `ExecuteTask` with the robot on blocks (arm → transport, base → goal, arm → reach). Procedure:
  `docs/2026-11-25_first_combined_motion.md` (branch `d7-first-combined-motion`, Lartey).
- **Who:** Hof on site (operator), with Claude Code on the laptop VM.
- **Times:** UTC (robot clock). Robot logs: `~/centaurus_launch_20261125_*.log` on the robot.
- **How to repeat it:** `docs/ROBOT_LAB_GUIDE.md`.

## Result

| Step (procedure) | Result |
|---|---|
| 0. Software on robot and laptop VM | `46cc950` (main), then bringup of `3d19d9e` (overlay `test_short_reach.yaml`), then `5b8cb26` + overlay |
| 1. Arm → `transport` (`MoveArm`, 10 s) | **Pass** (after two arm-driver drop-outs, findings 2 and 3) |
| 2. IK dry run, nothing moves | Pass: both targets solved, flange exactly on target, tool axis down (details below) |
| 3. `ExecuteTask` (0.865, 0, 0.619), robot on blocks | First **refused** ('base watchdog tripped', finding 4); after the workaround **Pass**: base stopped at x = 0.309 m in `odom` |
| 4. Cancel test | not done |
| 5. Floor | not done (SAFETY.md section 0 and the plate first) |

Nothing moved outside these commands. The e-stop was used between steps as the procedure says.

## What was changed on the robot

All changes have a backup in `/home/robot/`. None of them is a firmware change.

| Where | Change | Backup |
|---|---|---|
| `/etc/clearpath/robot.yaml` | `platform_velocity_controller` `angular.z` ±0.1 → **±0.089** rad/s (PR #53, SR-3) | `robot.yaml.before-46cc950-2026-11-25_0930` |
| `/etc/clearpath/robot.yaml` | arm `xyz: [0.0, 0.0, 0.0]` → **`[0.215, 0.0, 0.0]`** (see below) | same |
| `/etc/clearpath/robot.yaml` | `manipulators.moveit.enable: false` → **`true`** (finding 3) | `robot.yaml.before-moveit2-2026-11-25_1252` |
| `~/centaurus_ws` | `5b8cb26` (branch `sd5.5-reset-clears-base-watchdog`) + the 3 bringup files of `d7-first-combined-motion` | `~/centaurus_ws_3d19d9e_lab`, `~/centaurus_ws_2f89cf1_lab` |
| `~/centaurus_ws/src/centaurus_bringup/config/real.yaml` (robot copy only) | `ik_backend: moveit`, `ik_service: /r100_0135/compute_ik`, `fk_service: /r100_0135/compute_fk`, `moveit_group: arm_0`; `state_validity_service` stays `''` (FR-6 path check not tried yet) | `real.yaml.orig` next to it |
| tmux session `centaurus` | `centaurus.launch.py target:=real mount:=attached rviz:=false test_overlay:=short_reach` | — |

The laptop VM (`~/centaurus_lab_ws`) runs the same `5b8cb26` + overlay; the previous build is in
`~/centaurus_lab_ws_46cc950`.

**Not yet in `main`:** the reset service (PR of `sd5.5-reset-clears-base-watchdog`), the overlay (PR of
`d7-first-combined-motion`), MoveIt on and the arm `xyz` in `config/robot_r100-0135_DRAFT.yaml`, and the
MoveIt values in `real.yaml` (main still says `ik_backend: numeric`).

### Arm mount position in `robot.yaml`

`real.yaml` gives the arm axis relative to `base_link` (`splitter.arm_base_x_m: 0.215`); `robot.yaml`
gives it relative to `default_mount`. On R100-0135 the TF `base_link → default_mount` is
**(0, 0, 0.295)** (read on the robot), so x = 0.215, y = 0. Height: the R100 URDF puts `base_link`
0.0759 − 0.050 = **0.026 m** above the floor (wheel radius minus axle offset), so `default_mount` is at
0.321 m; the arm base was measured at 0.294 + 0.025 = 0.319 m → z = 0 (2 mm, within tape accuracy).
After the restart the arm TF shows `default_mount → arm_0_base_link` = (0.215, 0, 0).

## IK dry run (step 2)

Targets in `arm_0_base_link`, tool axis down; expected values from the Digital Twin (MoveIt, seed =
transport). All solutions put the flange on the target within 1 mm (checked with forward kinematics).

| Backend, start pose | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| expected (x = 0.25) | −0.01 | 0.10 | 3.15 | −2.32 | 0.00 | −0.72 | 1.58 |
| numeric IK, arm not in transport | −0.08 | 0.10 | −3.05 | −2.32 | −0.02 | −0.72 | 1.20 |
| MoveIt, arm after a task (not transport) | −0.32 | 0.10 | −2.79 | −2.33 | −0.05 | −0.72 | 0.07 |
| **MoveIt, arm in transport** | 0.01 | 0.10 | −3.14 | −2.32 | 0.00 | −0.72 | **0.01** |

From transport MoveIt matches the expected values except J7 (−3.14 is the same angle as +3.14). J7 is the
rotation about the tool axis, which is deliberately free (CLAUDE.md §6), so the flange ends about 90°
rotated compared with the sim. **Run step 2 only with the arm in transport**: from another pose the
7-DOF arm has other, equally correct solutions.

## Findings

1. **After a reboot the arm must be on before `clearpath-manipulators` starts.** With the Kinova still
   off the driver logs `not connected !!!`, the controller manager waits for ever, and `ros2 control`
   calls hang. Fix: Kinova on and booted, then `sudo systemctl restart clearpath-manipulators`.
2. **The Kortex Web App takes the arm away from the driver.** Moving the arm to Retract in the Web App
   (needed: J4 was −153.5°, outside the 145° limit) made the arm close the driver connection at
   10:20:38 (`recvfrom() failed with error code : 104`); hardware and both controllers were deactivated
   and `arm_interface` refused every move ('arm joint state stale'). Fix: Web App first, then restart
   `clearpath-manipulators`, and do not touch the Web App while the driver runs.
3. **The packet loss to the Kinova comes from a stuck driver session, not from the cable or MoveIt.**
   After a robot reboot (11:39) the driver dropped out again with 11–15 % ping loss to 192.168.131.40
   while the lidar on the same port had 0 %. Measured: driver stopped → **0 %**; driver started again
   (`stop`, then `start`) → 0 % and both controllers stayed `active`. This also explains 24 Nov: the
   drop-outs then were blamed on MoveIt (`docs/2026-11-24_lab_results_software_on_robot.md`, finding 2)
   but happened with the same loss. MoveIt is on again since 12:56 and the arm stayed stable.
   **Rule:** after every reboot check `ping -c 100 -i 0.2 -q 192.168.131.40` on the robot; anything
   above 0 % → `sudo systemctl stop clearpath-manipulators`, then `start`.
4. **Every task was refused with 'base watchdog tripped'.** `base_interface` latches its watchdog at
   start-up and after every e-stop (SR-4); only a new `MoveBase` goal cleared it, and `task_server` never
   sends one while it refuses tasks. Workaround used: a `MoveBase` goal to the pose where the base already
   stood (no motion). Fixed in `5b8cb26`: `/centaurus/reset` also clears the base watchdog, through the new
   service `/centaurus/base/reset`, only when every input is fresh and safe. Tested on the robot at
   12:49: `watchdog_tripped` true → false, no motion.
5. **New terminals on the VM need the ROS environment** (`ros2: command not found`), and a hand-typed goal
   failed to parse (`y:0.0`, `0.619)`, `y0.0`). Copy commands from the guide.
6. **The VM lost the robot network while the laptop still had it** (VirtualBox bridged adapter). Fixed by
   reconnecting the adapter / restarting the VM.
7. **On the robot itself `ros2 topic hz` / `ros2 node list` see almost nothing since the morning reboot**
   (6 nodes, also with UDP only), while the VM sees all 79 topics and our nodes talk to each other. Same
   boot-order symptom as 19 Nov finding 1; use the VM for checks, or restart `clearpath-robot` once the
   Wi-Fi has its address.

## Open

- Cancel test (step 4) and the floor run (step 5, needs SAFETY.md section 0 and the plate).
- PRs: `sd5.5-reset-clears-base-watchdog` (interface change, review by all owners), `d7-first-combined-motion`,
  and one for `robot_r100-0135_DRAFT.yaml` + `real.yaml` (MoveIt on, arm `xyz`).
- `state_validity_service` (FR-6 path check) with MoveIt on the robot: not tried.
- Joystick and RC are limited by the controller to 0.1 m/s and 0.089 rad/s: tell the lab staff.
