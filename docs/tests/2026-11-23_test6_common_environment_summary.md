# Test #6 – Common-environment check: both robots from the Ridgeback: Summary

| Item | Value |
|---|---|
| Version | Summary of V1.0 – 24 Nov 2026; 6.6 (RViz) added 26 Nov 2026 |
| WBS | SD4.4 Common-environment check record: T4.4.a (write and run the FR-1 procedure), T4.4.b (record the results) |
| Requirements | FR-1, M4 / O-2 (Spec V1.4), VR-1, SR-2, SR-3 |
| Robots | Ridgeback R100-0135 on the floor; Kinova Gen3 on its table, on the Ridgeback network (ADR-008 Route B), not mounted |
| Session | 23 Nov 2026, 14:37–17:25 UTC; concluded 24 Nov 2026 |
| Author | Manuel Rico (safety, verification and documentation) |
| Full report | [`2026-11-23_test6_common_environment_check.pdf`](2026-11-23_test6_common_environment_check.pdf) (procedure V0.3, results, findings, deviations, session log) |
| Sources | Editable report (Claude Doc) and PDF in the team Drive, `Centaurus2 › Robot › 04_Software › D4-ROS2 MIGRATION`; Melanie's plan file `2026-11-23_Test6_plan_for_Melanie.md` in the same folder |
| Repository at the session | `main` `0bc46b1` (PR #48 merged later the same day) |

## Purpose

FR-1 (Spec V1.4): the Ridgeback onboard computer controls both robots; an external workstation shows the live
state of both in one RViz session; met when both robots carry out different commands at the same time, five
times in a row, without any node crashing. The same check is the M4 criterion on the physical robots.

All commands were plain ROS 2 CLI calls typed in SSH sessions on the onboard computer, on verified interfaces.
The coordination software was not used: with `target:=real`, `arm_interface` could not start on 23 Nov and
`base_interface` has no own `twist_mux` input on R100-0135 yet.

## Results

| Sub-test | Result | Key data |
|---|---|---|
| 6.1 Digital Twin run (VR-1) | Deviation | Not re-run (the lab VM rebooted when Gazebo started); VR-1 evidence from PR #48: `test_arm_poses` 10/10, `test_parallel` 5/5 |
| 6.2 Environment and discovery | Pass, after a restart | Arm controllers stuck at boot (Kinova powered after the Ridgeback); after `sudo systemctl restart clearpath-robot`: both `active`, ping to the arm 0 % loss, workstation on cable sees 70 `/r100_0135` topics, no MoveIt, no foreign node |
| 6.3 Arm preparation | Pass with observations | Ridgeback e-stop: topic `true`, arm controllers stay `active`, `false` after reset. Kinova e-stop cuts arm power. Driver stable 5 min after a restart. S2: Web App speed limit read for one control mode only |
| 6.4 Single-robot checks | Pass | Arm: 6 `FollowJointTrajectory` goals executed from the onboard computer (J7 ±0.1 rad, J7 +1.0 rad, J1 +0.5 rad, return of J1 and J7, lift J2/J4/J6 to a home-like pose); `SUCCEEDED` shown for 4, the other 2 confirmed by the joint states; final error < 0.0001 rad, no unintended joint motion. One further goal was interrupted with Ctrl+C before acceptance (no motion). Base: 1 s check move, odometry 0 → 0.054 m |
| 6.5 FR-1, 5 simultaneous trials | Pass (reported) | Two attempts with arm and base typed in separate terminals did not overlap (base +0.404 / −0.406 m, arm `SUCCEEDED`) and were not counted. Then 5 of 5 consecutive trials with one combined command (arm J4/J6 goal in 10 s, base ±0.05 m/s for 8 s starting 2 s later) were reported successful by the test owner; their terminal outputs were not saved |
| 6.6 RViz with both robots | Pass (26 Nov) | Run on 26 Nov 2026, 12:34–13:02 UTC, with the RViz shadow of PR #56 (`shadow.launch.py target:=real`, laptop VM on the router, robot on blocks, arm mounted): base and arm in one RViz, all displays Ok; `odom → arm_0_end_effector_link` on `/shadow/tf` (2.798, 1.877, 0.633) m = odometry + arm mount + `transport` FK within 1 mm; `tf_shadow_relay` and RViz publish nothing to the robot; RViz followed two live motion runs (MoveArm home → transport, MoveBase 0.30 m). Digital Twin run of the shadow still open. Record: [`docs/2026-11-24_rviz_shadow.md`](../2026-11-24_rviz_shadow.md) §4–6 on branch `d4-rviz-shadow` (commit `c82a2d3`) |
| 6.7 After the session | Not recorded | Closing steps given (arm to `transport`, Kinova off, e-stop check, node list, journal); outputs not received |

**Overall: Pass with observations and deviations.** The Ridgeback onboard computer controls both robots, and both
carried out different commands at the same time five times in a row (reported). The live view of both robots in
one RViz session (rest of FR-1, sub-test 6.6) passed on 26 Nov with the RViz shadow of PR #56.

## Key findings and actions

| # | Finding | Owner |
|---|---|---|
| 1 | Kinova powered after the Ridgeback booted: the arm controller manager waits for `robot_description` for ever while `clearpath-manipulators` shows `active` (journal: "Waiting for data on 'robot_description' topic" every second). Power the Kinova first, or restart `clearpath-robot` after the arm is on; check the controllers, not the unit | Hof |
| 2 | Moving the arm in the Kortex Web App while the ROS driver runs makes the driver lose its cyclic link (`BaseCyclicClient::RefreshFeedback` timeout) and deactivate hardware and controllers (safe failure). Stop `clearpath-robot` before any Web App motion | Rico (SAFETY §6.4), Hof |
| 3 | After an abrupt end of a driver session (Web App crash, Kinova e-stop) the arm link lost 6–16 % of pings and the driver dropped again about 20 s after each restart. Only a Kinova power cycle with its switch, with `clearpath-robot` stopped, gave 0 % loss and a stable driver (16:28 to the end). Cause not proven | Hof, Lartey |
| 4 | After the driver deactivated, `joint_states` still delivered the last arm sample (16 min old): never use arm joint states without checking their age | Lartey (`link_check`) |
| 5 | The unpowered arm was moved by hand to J4 −153.4°, outside the URDF limit (2.66 rad) and the Web App limit (±148°), the same value as on 19 Nov | Rico |
| 6 | Kinova e-stop in a folded pose: power cut, no visible descent. Use a folded pose for the OPEN-4 test; the pad stays mandatory in extended poses | Rico |
| 7 | Web App speed limits read for the Angular Joystick mode only (50 °/s on all joints); whether they apply to the ROS driver is not verified (S2 / OPEN-5 partly closed) | Hof |
| 8 | Gazebo on the lab VM made the VM reboot: Digital Twin runs belong on `centaurus-poc` | Lartey |
| 9 | `ros2 topic pub` waits about 1 s for a subscriber, and two people pressing Enter do not give a reliable overlap: one combined command per trial. In Jazzy, `ros2 topic echo --filter` cannot be combined with `--field` | Rico |

## Deviations from the procedure

| # | Deviation | Decided by |
|---|---|---|
| D1 | 6.1 not re-run in the Digital Twin; VR-1 evidence from PR #48 | Rico (VR-1) |
| D2 | Arm moved twice in the Web App while the driver ran (15:16 UTC) | unplanned |
| D3 | First ROS arm moves (J7, J1) with J4 at −153.4°, before J4 was inside ±145° | Rico |
| D4 | J4 brought back inside by one ROS move (15 s) instead of the Web App | Rico |
| D5 | Ridgeback on the floor instead of blocks; first base motion of the day a 1 s check move | Rico |
| D6 | Arm moves changed from `transport`/`home` to J7, J1 and J4 + J6 moves; 10 s per move in 6.5 (≥ 8 s, SR-3) | Rico |
| D7 | Unpowered arm moved by hand | Rico |

## Working set-up

| Item | Used on 23 Nov |
|---|---|
| Arm action | `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`, joints `arm_0_joint_1..7` |
| Arm joint states | `/r100_0135/platform/joint_states` with `--filter "'arm_0_joint_1' in m.name"` (arm and wheels in separate messages) |
| Arm controllers | service `/r100_0135/manipulators/controller_manager/list_controllers` (no `ros2 control` CLI on the robot) |
| Base command | `/r100_0135/cmd_vel` (`TwistStamped`, `twist_mux` input `external`), 20 Hz, then 10 zero commands; never `platform/cmd_vel` |
| Base odometry | `/r100_0135/platform/odom` (wheel odometry, field `pose.pose.position.x`) |
| E-stop state | `/r100_0135/platform/emergency_stop`, best-effort QoS |
| 6.5 poses | H = `[-0.000378, 0.261799, -3.029770, -2.268928, 0.004579, 0.959931, 1.571448]` (J2 15°, J4 −130°, J6 55°); P = H with J4 −140° and J6 20°. J3 held at −173.6° (away from ±π) |
| 6.5 combined command | arm goal in the background, base command 2 s later, one Enter (full line in the report, section 6.5) |
| Workstation | lab VM on the laptop, laptop on a cable to the router (config B) |

## Safety

- Both robots moving together is mode M3. The supervisors' approval was reported by Rico on 23 Nov; the written
  reference and the signature of `docs/SAFETY.md` section 0 are still to be added (C1).
- Limits used: base 0.05 m/s (limit 0.1 m/s), arm 10–15 s per move (limit 8 s). Four roles; zones Z1 (arm) and
  Z2 (base) separate; Kinova cable (20 m) taped away from the wheels.
- Ridgeback e-stop and Kinova e-stop tested in the session (6.3).

## Confirmations still to record

| # | Confirmation | Owner |
|---|---|---|
| C1 | Written reference of the supervisors' M3 approval; `docs/SAFETY.md` section 0 signed | Rico |
| C2 | Agreement with D3 and D4 (J4 not corrected in the Web App first) | Hof |
| C3 | Names of the four roles (operator, checker, Kinova e-stop, Ridgeback e-stop) | Rico |
| C4 | Who stood at which e-stop during the two Web App moves (D2) | Hof |
| C5 | Time and pose of the manual move of the unpowered arm (D7) | Rico |
| C6 | Web App speed limits of the other control modes and the joint-limit screenshot (S2, OPEN-5) | Hof |
| C7 | 6.6 RViz with both robots: done 26 Nov, recorded here (record in PR #56, `docs/2026-11-24_rviz_shadow.md` §4–6) | Lartey, Hof |
| C8 | Optional: evidence of the five combined trials from the robot journal (`clearpath-manipulators`, 23 Nov 17:16–17:30 UTC) and the shell history | Rico |

## Recommendations: faster motion

| # | Recommendation | Owner |
|---|---|---|
| R1 | Ridgeback: raise the test speed from 0.05 m/s to the limit of 0.1 m/s; measure the stopping distance at 0.1 m/s once | Hof, Rico |
| R2 | Kinova: shorten moves to the minimum of 8 s per move; the software keeps refusing anything below 8 s | Lartey, Rico |
| R3 | Above the limits only after new values in `docs/SAFETY.md` §2 are approved in section 0 (SR-2), with evidence: stopping distance and e-stop reaction at the new speed, the Web App limit of the mode the driver uses (OPEN-5), tipping analysis of the mounted arm (MR-3), Digital Twin first (VR-1) | Rico (SR-2), Hof (SR-3) |
