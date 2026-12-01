# Lab tools for the real Ridgeback R100-0135

Small tools used in Test #4 (ROS 2 migration verification, 10–17 Nov 2026). Report:
`docs/tests/2026-11-17_test4_ridgeback_ros2_verification.pdf`, summary in
`docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md`.

These are **lab tools, not part of the coordination software**. They live outside the `centaurus_*`
packages, are not built or tested by CI and do not follow the package design rules of `CLAUDE.md` §5
(topic names are written in the scripts). Nothing here may be started from CI.

## Safety

Every tool here can move the real base. Before using any of them, follow the Operation & Safety
Guidelines (V0.1, in force until `docs/SAFETY.md` is approved, SR-2) and the session checklist:

- taped safety box, nobody inside while the robot is powered and the stop is released;
- one person whose only task is the emergency stop; two people agree on every command;
- all emergency stops checked before and after the session;
- Ridgeback max 0.1 m/s; the PS4 joystick off (it overrides `cmd_vel` in `twist_mux`);
- Kinova off and not on the base; both robots never move together until SR-2 is approved.

All tools publish on `/r100_0135/cmd_vel` (the `twist_mux` input `external`), never on
`platform/cmd_vel`.

## Files

| File | Runs on | Purpose |
|---|---|---|
| `teleop_arrows.py` | lab VM (or robot over SSH) | Arrow-key teleop, v2.2 (17 Nov 2026) |
| `ridgeback_bashrc.sh` | lab VM | Adds the short command `ridgeback manual` |
| `trial47.sh` | lab VM | Test 4.7, one reliability trial over direct Ethernet (robot 192.168.131.1) |
| `trial47_wifi.sh` | lab VM | Test 4.7, one reliability trial over the router Wi-Fi (robot 192.168.4.2) |
| `park_steps.py` | robot or lab VM (sourced workspace) | Runbook §8.1 park-pose steps as `MoveArm` joint goals: `--check` offline, `--send SEQUENCE STEP` one step after a start-pose check and a typed `yes`, then a joint check that the arm arrived (F1). `shutdown` ends at pre-park (option A, 1 Dec); `startup` also starts from the pose the arm settles into on the pad (**moves the arm**; Digital Twin first, then on blocks) |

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
