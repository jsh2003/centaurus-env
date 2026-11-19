# Lab tools for the real Ridgeback R100-0135

Small tools used in Test #4 (ROS 2 migration verification, 10–17 Nov 2026; report
`docs/tests/2026-11-17_test4_ridgeback_ros2_verification.pdf`, summary
`docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md`) and in T4.2.e (link stability to both robots,
19 Nov 2026; summary `docs/tests/2026-11-19_t42e_link_stability_summary.md`).

These are **lab tools, not part of the coordination software**. They live outside the `centaurus_*`
packages, are not built or tested by CI and do not follow the package design rules of `CLAUDE.md` §5
(topic names are written in the scripts). Nothing here may be started from CI.

## Safety

The teleop and trial tools can move the real base (`link_stability.py` and `ping_stats.py` cannot, see
below). Before using any of them, follow the Operation & Safety
Guidelines (V0.1, in force until `docs/SAFETY.md` is approved, SR-2) and the session checklist:

- taped safety box, nobody inside while the robot is powered and the stop is released;
- one person whose only task is the emergency stop; two people agree on every command;
- all emergency stops checked before and after the session;
- Ridgeback max 0.1 m/s; the PS4 joystick off (it overrides `cmd_vel` in `twist_mux`);
- Kinova off and not on the base; both robots never move together until SR-2 is approved.

The tools that move the base publish on `/r100_0135/cmd_vel` (the `twist_mux` input `external`), never
on `platform/cmd_vel`.

## Files

| File | Runs on | Purpose |
|---|---|---|
| `teleop_arrows.py` | lab VM (or robot over SSH) | Arrow-key teleop, v2.2 (17 Nov 2026) |
| `ridgeback_bashrc.sh` | lab VM | Adds the short command `ridgeback manual` |
| `trial47.sh` | lab VM | Test 4.7, one reliability trial over direct Ethernet (robot 192.168.131.1) |
| `trial47_wifi.sh` | lab VM | Test 4.7, one reliability trial over the router Wi-Fi (robot 192.168.4.2) |
| `link_stability.py` | robot and lab VM | T4.2.e, v1.0 (19 Nov 2026): message gaps and ROS 2 round trip against our timeouts; read-only |
| `ping_stats.py` | anywhere | T4.2.e: summary of a `ping -D -O` log (loss, RTT percentiles, longest outage) |
| `tests/test_link_tools.py` | anywhere | pytest for the pure logic of the two tools above (no ROS needed) |

The robot-side service `config/r100-0135_wifi-powersave-off.service` is described in
`docs/Ridgeback_R100-0135_ROS2_Interface.md` §1.1.

## `teleop_arrows.py` and `ridgeback manual`

Install in the VM:

```bash
cp scripts/lab/teleop_arrows.py ~/teleop_arrows.py
grep -q "^ridgeback()" ~/.bashrc || cat scripts/lab/ridgeback_bashrc.sh >> ~/.bashrc
source ~/.bashrc
ridgeback manual                                   # arrow keys, 0.05 m/s, cruise 5 s
ridgeback manual -p speed:=0.08 -p cruise_max_s:=4.0
```

| Key | Action |
|---|---|
| ↑ / ↓ | forward / backward while held |
| ← / → | strafe left / right while held |
| Shift+→ or `d` / Shift+← or `a` | turn clockwise / counter-clockwise |
| Same key tapped twice | cruise: keeps moving until any key is pressed, at most `cruise_max_s` |
| Space | stop |
| `q` / Ctrl+C | stop and quit (three zero commands are sent) |

- Settings above the limits are **refused with a reason** and nothing is published: speed > 0.1 m/s,
  turn > 0.1 rad/s, cruise > 8 s (0.8 m at 0.1 m/s, inside the 0.87 m half-width of the measured
  3.36 × 1.74 m safety box). They are never clipped (`CLAUDE.md` §2, SR-3).
- Publishes `TwistStamped` at 20 Hz, because the wheel controller resets its command after
  `reference_timeout` = 0.1 s (Test #4 §12.2). The header stamp is left at zero (parameter `stamp_now`).
- Listens to `platform/emergency_stop` (best-effort QoS): while the stop is engaged, motion keys are
  ignored, and nothing is pending when it is released (SR-4).
- The 0.1 rad/s turn limit holds for the base **without** the arm. With the arm mounted, Spec V1.4 SR-3
  limits the outermost point of the extended arm to 0.1 m/s while turning: recompute the limit first.
- Prints only the key help; `-p show_status:=true` prints one line per state change.
- Known limitation: pressing Ctrl+C a second time while the final stop is sent can leave the terminal
  without echo; type `reset` and Enter.

Checked on R100-0135 on 17 Nov 2026 (v2): refusal of `speed:=0.2`, hold in all directions, cruise
stop after 5 s, Space, e-stop during a hold, `q`. Report §12.6.

## `trial47.sh` / `trial47_wifi.sh`

`bash trial47_wifi.sh <n>` (or `trial47.sh <n>` on direct Ethernet) checks ping and the robot topics,
waits for the operator to release the stop and press reset, asks for `GO`, sends one bounded move
(20 messages at 10 Hz = 2 s at 0.1 m/s; forward on odd trials, backward on even ones) and appends the
answers to `~/trials_47*.csv`. Anything other than `GO` sends nothing.

- These bounded, time-based moves are a verification tool only. The coordination software closes the
  loop on odometry and must not drive "for N seconds" (`CLAUDE.md` §6).
- 10 Hz has no margin against the 0.1 s controller timeout. For new runs use 20 Hz:
  `sed 's/-r 10 -t 20/-r 20 -t 40/' trial47_wifi.sh > trial47_wifi_20hz.sh`.
- `trial47.sh` sets `enp0s3` unmanaged and adds 192.168.131.5 by hand; use it only on the direct
  Ethernet set-up, never on the router network. It was transcribed from the VM on 16 Nov.

## `link_stability.py` and `ping_stats.py` (T4.2.e)

`link_stability.py` subscribes to robot topics with best-effort QoS, records the arrival time of every
message and reports the gaps against the timeouts of our software (0.1 s wheel controller
`reference_timeout`, 0.3 s `arm.joint_state_timeout_s`, 0.5 s `task.operator_heartbeat_timeout_s`, 1.0 s
SR-5 stop budget). Optionally it measures the ROS 2 round trip: the VM publishes a sequence number
(`--probe-rate`), the robot sends it back (`--echo`).

- **Never moves anything.** It publishes only on `/centaurus_test/` topics (probe and echo; any other
  topic is refused with a reason), and every run has a time limit (`--duration`, at most 4 h; probe at most
  50 Hz).
- Needs only `rclpy`, `rosidl_runtime_py` and the message packages that a sourced ROS 2 Jazzy shell already
  has. Copy the file to the robot (`scp`); nothing is installed.
- Output in `--out` (default `t42e_<label>_<time>`): `summary.md`, `summary.json`, `gaps.csv`, `minutes.csv`,
  `rtt.csv` (probe) / `probe_in.csv` (echo). Ctrl+C ends early and still writes them.
- Arrival times use `time.monotonic()` per computer; wall-clock times in the CSV files are only for
  correlating events (clocks of robot and VM are not synchronised).

Commands of the 19 Nov run (start the robot side first; the robot runs 2 min longer):

```bash
# robot (SSH session)
python3 link_stability.py --label robot --duration 1920 --echo \
  --topic arm /r100_0135/platform/joint_states sensor_msgs/msg/JointState \
  --require-joint arm arm_0_joint_1 \
  --topic wifi /r100_0135/platform/wifi_connected std_msgs/msg/Bool
# lab VM
python3 link_stability.py --label vm --duration 1800 --probe-rate 10 \
  --topic odom /r100_0135/platform/odom/filtered nav_msgs/msg/Odometry
```

- The script docstring also shows the arm topic on the VM side. On the robot network the arm publishes
  `platform/joint_states` at about 1 kHz, so a workstation subscriber pulls about 3 Mbit/s over the Wi-Fi
  (T4.2.e finding 3). The 19 Nov run left it out on the VM; add it only when that load is the thing measured.
- `--require-joint arm arm_0_joint_1` counts only the messages that contain that joint, because arm and
  wheels publish on the same topic in separate messages.

Pings in parallel (one log per link; `-D` timestamps, `-O` reports missing replies):

```bash
ping -D -O -i 0.2 -w 1800 192.168.131.40 > t42e_ping_robot_arm.log   # robot → Kinova
ping -D -O -i 0.2 -w 1800 <VM address>   > t42e_ping_robot_vm.log    # robot → VM
ping -D -O -i 0.2 -w 1800 192.168.4.2    > t42e_ping_vm_robot.log    # VM → robot
python3 ping_stats.py t42e_ping_robot_arm.log --label robot-arm        # Markdown; --json for JSON
```

The SHA-256 of the `link_stability.py` used on 19 Nov is in the full report; the file here is that version.
Tests: `python3 -m pytest -q scripts/lab/tests/` (not run by CI).
