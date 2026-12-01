# Lab results — coordination software on R100-0135, 24 Nov 2026

- **Status:** results of the session planned in `docs/2026-11-24_lab_software_on_robot.md`
  (parts A–C of the hardware test plan, `docs/2026-11-24_hardware_test_plan.md`). Nothing moved.
- **Commit on the robot and the laptop VM:** `2f89cf1` (archive `centaurus-2f89cf1.tgz`), plus the lab
  values below in the robot's copy of `real.yaml`.
- **Who:** Hof (on site), with Claude Code on the laptop VM.
- **Requirements:** FR-1, FR-2, SR-3, SR-5, NFR-3, VR-1.

## Result

| Step | Result |
|---|---|
| A. Laptop VM: Jazzy, all six packages built, VM bridged on the robot network (192.168.4.193) | Pass |
| B1–B3. Source on the robot (`~/centaurus_ws`), `rosdep --simulate` empty, six packages built | Pass |
| B4. Own twist_mux input (ADR-012) | Created: `topics.centaurus.topic = centaurus/cmd_vel` (priority 5, timeout 0.5 s) |
| ADR-012 option B, hard limit | `platform_velocity_controller` ±0.1 m/s (x, y) and ±0.1 rad/s, read back at runtime |
| C1. `arm_interface`, `base_interface`, `task_server` on the robot (`target:=real mount:=attached`) | Pass, after the lab values below |
| C2. `operator_heartbeat` on the laptop VM | Pass, 10.0 Hz received on the robot |
| C3. `/centaurus/arm/status` 10 Hz, `/centaurus/base/status`, topics visible from the VM | Pass; `watchdog_tripped: true` while the e-stop is pressed (expected) |

`/etc/clearpath/robot.yaml` on the robot now matches `config/robot_r100-0135_DRAFT.yaml` for the
twist_mux input, the velocity limits and `manipulators.moveit.enable: false`. Backups on the robot:
`~/robot.yaml.before-adr012-2026-11-24_1521` and `~/robot.yaml.before-moveit-*`.

Note for the lab staff: the velocity limit applies to every input, so the joystick is now limited to
0.1 m/s and 0.1 rad/s (yaw was 0.3 rad/s).

## Lab values (this PR)

| Key in `real.yaml` | Was | Now | Source |
|---|---|---|---|
| `arm.ik_backend` | `moveit` (from `common.yaml`) | `numeric` | no MoveIt on the robot (see finding 2) |
| `base.cmd_frame_id` | `''` | `base_link` | `base_frame_id` of `platform_velocity_controller` |
| `splitter.ridgeback_top_height_m` | `0.0` | `0.294` | tape, floor to Ridgeback top, wheels on the floor; 25 mm plate on top. Clearpath URDF gives about 0.296 m |

Still open: `splitter.arm_base_x_m` / `arm_base_y_m` (0.0; Assem39 suggests about 0.211 m off centre,
direction unknown). With 0.0 `task_server` starts, but target splitting is wrong by that offset, so
D4–D6 wait for these values. Once they are set, check `base.max_angular_speed_radps` against the SR-3
rotation check (about 0.09 rad/s for |t| = 0.211 m).

## Findings

1. **Kinova dropped out of ROS several times (`BaseCyclicClient::Refresh` timeouts, hardware and both
   arm controllers deactivated).** The cause was packet loss on the arm's link only: 8–16 % ping loss to
   192.168.131.40, while the lidar on the same robot port had 0 %. After the arm and its cable were
   checked on site the loss was 0 % and the controllers stayed `active`. Check before each session:
   `ping -c 100 -i 0.2 -q 192.168.131.40` on the robot must show 0 % loss.
2. **MoveIt on the robot was blamed first, wrongly.** The arm dropped out at every start with MoveIt
   enabled (3 of 3), but also once without it, while the packet loss was present. MoveIt is switched off
   again and `ik_backend: numeric` is used; MoveIt on the robot can be retried now that the link is clean.
3. **After the arm itself is restarted, restart `clearpath-manipulators`** (sudo). Reactivating the
   hardware and controllers through the controller manager is refused ("prepare command mode switch was
   rejected"); the driver keeps its old session.
4. `ros2 node list` with the daemon sometimes misses our nodes on the robot; use `--no-daemon`.
5. Two single heartbeat gaps at `base_interface` start-up (`seq 17 -> 19`, `24 -> 26`), none after.

## Safety

Ridgeback on blocks with the e-stop pressed during parts A–C. No motion command was sent. The
Clearpath service restarts were done by Hof (sudo).
