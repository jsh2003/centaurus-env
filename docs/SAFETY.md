# CENTAURUS — Operation & Safety Guidelines (combined system)

| | |
|---|---|
| **Status** | **Approved orally** by the technical supervisors Thierry Louge and Mourad Benoussaad at the team meeting of Wednesday 25 Nov 2026 (SR-2, section 0); not signed. Text still version 0.2-draft. |
| **Version** | 0.2-draft, 13 Nov 2026 |
| **Based on** | Operation & Safety Guidelines V0.1 (Spring 2026 team, 19 Jun 2026), which stays binding (SR-1). This document extends it and never relaxes it. |
| **Owner** | Manuel Rico (SR-1, SR-2, SR-4). Draft by Joshua Lartey. |
| **Applies to** | Every session with a physical robot: Kinova Gen3, Ridgeback R100-0135, or both. |

Items marked **OPEN-n** are not decided yet. They are listed in section 9 and must be closed
before the operating mode they affect is used.

---

## 0. Approval (SR-2)

Required before the first session in mode M3 or M4 (section 1). SR-2 asks for the supervisors' approval, not a
signature; the team records the oral approval here. The side-by-side mode M3 of Test #6 (23 Nov) ran on an
approval reported by Rico that day (`docs/tests/2026-11-23_test6_common_environment_summary.md`).

| Role | Name | Date | Signature |
|---|---|---|---|
| Technical supervisor | Thierry Louge | 25 Nov 2026 | oral approval at the team meeting (reported by Hof, 3 Dec) |
| Technical supervisor | Mourad Benoussaad | 25 Nov 2026 | oral approval at the team meeting (reported by Hof, 3 Dec); present at the floor run of 3 Dec |
| Safety owner | Manuel Rico | | |

---

## 1. Operating modes

Each mode has its own zone and procedure. Never mix modes in one session without
stopping everything and re-doing the pre-session checklist.

| Mode | What moves | Zone (section 3) | Allowed now? |
|---|---|---|---|
| M0 | Simulation only (Digital Twin) | none | Yes |
| M1 | Kinova alone, fixed to the table | Z1 | Yes (V0.1 rules) |
| M2 | Ridgeback alone (on blocks, then on the floor) | Z2 | Yes (V0.1 rules + `Ridgeback_R100-0135_Drive_Test_Procedure`) |
| M3 | Both robots side by side, from one workstation (FR-1) | Z1 + Z2, separate | **No — needs section 0** |
| M4 | Arm mounted on the platform (Plan A) | Z3 | **No — needs section 0, OPEN-1, OPEN-3, OPEN-4** |

VR-1: every command used in M1–M4 must first have run successfully in M0 with the same
code version (git commit) and the same parameter files.

---

## 2. Hard limits

| Limit | Value | Enforced by |
|---|---|---|
| Ridgeback linear speed | **≤ 0.1 m/s** | `centaurus_base` refuses higher requests with a reason (SR-3); joystick `scale_linear.x` = 0.1 in `robot.yaml` (checked 9 Nov 2026). Controller hard limit: not verified (see `docs/Ridgeback_R100-0135_ROS2_Interface.md` §6). |
| Ridgeback rotation speed | **≤ 0.2 rad/s** in M2 (current Drive Test Procedure). **OPEN-2:** ≤ 0.1 rad/s proposed for M3/M4 (keeps any point within 1 m of the centre at ≤ 0.1 m/s). | `centaurus_base` (`omega_max`), sysid scripts (`HARD_MAX_ANGULAR_RADPS = 0.1`) |
| Kinova motion duration | **≥ 8 s per motion** (the team's procedures use 15 s) | `centaurus_arm` refuses shorter durations with a reason (SR-3) |
| Kinova speed in the Kortex Web App | **OPEN-5** (value not recorded) | Kortex Web App (SR-3) |
| Refusal, not clipping | A request above a limit is refused and reported, never silently reduced | SR-3 |

Do not use durations or speeds from older documents without checking them against this
table. Known wrong values:

- Kinova Report (Spring 2026): "keep `time_from_start` between 6 and 10 s". **6–7 s breaks
  the 8 s rule.** Use ≥ 8 s.
- VM setup guide and Test #3: base command `x: -0.25` m/s. **Simulation only.** Never on the
  real Ridgeback.

---

## 3. Safety zones

Mark every zone with yellow-black tape before the robots are switched on. Nobody is inside
the zone while anything can move.

| Zone | Mode | Size |
|---|---|---|
| Z1 | M1 | Circle around the arm base with the arm's maximum reach (Gen3: 902 mm) plus a margin. Free space also **above** the arm (Zero pose = arm straight up). |
| Z2 | M2 | Box 345 × 185 cm (V0.1), path inside it at least 1.5 m clear. People outside the box, at least 10 m away where possible (Clearpath recommendation). |
| Z3 | M4 | **OPEN-1.** Must contain the whole planned base path plus the arm's reach on every side. Dimensions to be measured and approved with section 0. |

---

## 4. Roles

At least **two** people for any session, **three** whenever something can move on the floor
or the arm moves (from the Ridgeback Drive Test Procedure, 9 Nov 2026).

| Role | Does | Never does |
|---|---|---|
| **Operator** | Types every command, reads it aloud before Enter | Leaves a command running unattended |
| **Checker** | Confirms each command (topic, speed, duration, direction) before Enter — two-person rule | Types commands |
| **Safety person** | Watches the robot only, hand on the emergency stop, presses it at the first doubt | Anything else (no typing, no phone, no measuring) |

Names for all three roles go into the session record before the first motion.

---

## 5. Stop concept (SR-4, SR-5)

### 5.1 What each stop does

| Stop | Effect | Caution |
|---|---|---|
| Ridgeback emergency stop (buttons on the chassis) | Stops the wheel drives. `platform/emergency_stop` reports `true`. | Release + **reset button at the rear** before the base moves again. Stops the base only, not the arm. |
| Kinova emergency stop (provided button, must be connected) | Cuts arm power. | **No mechanical brakes: the arm drops** (the actuators slow the descent). On a mounted arm it can fall onto the platform, the plate or a person. |
| Software cancel (`ExecuteTask` cancel) | Both robots stop within 1 s, pending goals discarded, manual reset (`/centaurus/reset`) required (FR-8, SR-4) | Only as good as the software and the network |
| Command timeout | Base stops 0.5 s after the last `cmd_vel` message (`twist_mux` timeout) | Relies on the command stopping; a forgotten publisher keeps the base driving |
| `base_interface` watchdog | Zero velocity on stale odometry, missing heartbeat, e-stop, Wi-Fi loss, shutdown (SR-5) | SR-5 test not done yet; first test with the platform lifted |

The safety person presses the emergency stop at the first doubt and does not wait for a
software stop. Software stops are an additional layer, never a replacement.

### 5.2 Mounted system (M4)

There is no shared stop chain yet: the Ridgeback stop does not stop the arm, and the Kinova
stop drops it. **OPEN-3:** which button the safety person presses for which hazard, and
whether a second safety person is needed, must be decided with the mounting plate and power
design and approved in section 0.

### 5.3 After any stop

1. Nothing moves until the cause is understood and written into the session record.
2. Pending commands are discarded (SR-4); restart the task from the beginning.
3. After an emergency stop of the arm: visual check of arm, plate and cables before power-on.

---

## 6. Session procedure (SR-1)

### 6.1 Before the session

- [ ] Same commit and parameters ran in the Digital Twin (VR-1)
- [ ] Zone marked and empty; roles assigned and recorded
- [ ] Ridgeback: corner lights not solid red; `platform/emergency_stop` goes `true` when pressed and `false` after release + reset (pre-check P4 of the Drive Test Procedure)
- [ ] Ridgeback: joystick limit still 0.1 m/s (pre-check P7)
- [ ] Ridgeback: first motion of the day on blocks, wheels free (Drive Test Procedure, Test A)
- [ ] Kinova: no active warnings in the Kortex Web App; base fixed to the table (M1) or plate bolts checked to the recorded torque (M4, MR-4)
- [ ] Kinova: emergency stop connected and tested (**OPEN-4:** test method that does not drop an extended arm)
- [ ] Kinova: read the joint positions first; if J1, J3, J5 or J7 is near ±6.28 rad, stop and check (a target of 0.0 could mean almost a full turn)
- [ ] Gazebo closed on every machine on the robot network, or a separate `ROS_DOMAIN_ID` (simulation and robot otherwise share domain 0)

### 6.2 During the session

- One command at a time. Read aloud, confirmed by the checker, then Enter.
- `ros2 topic pub` on a real robot only with a message limit (`-t`), never open-ended.
  (A forgotten publisher drove the simulated base for six days in October 2026.)
- Never publish on `platform/cmd_vel`. It is the `twist_mux` output and bypasses the stop logic.
- Never hold the arm to stop it, except in admittance mode.

### 6.3 After the session

- [ ] Arm in Retract or another resting pose; **support the arm before switching it off**
- [ ] All publishers stopped (`ros2 topic info -v` on the command topics shows none of ours)
- [ ] Emergency stops checked again (SR-1)
- [ ] Plate bolts checked (M4, MR-4)
- [ ] Session record completed (**OPEN-6:** confirm the "CENTAURUS – Session log" form in the team Drive is the SR-1 record)

### 6.4 Kinova start-up (DRAFT 19 Nov 2026, for review by Rico)

Proposed by the software owner from the arm findings of 13 Nov and the limits of 19 Nov; not part of the
approved procedure until reviewed (SR-2).

- [ ] Arm powered with the base fixed (M1) or the plate bolts checked (M4); zone empty; second person at the
      Kinova emergency stop.
- [ ] Kortex Web App: no warnings; arm in **Retract**. Read the joints: J4 is about −146° (Retract) — that is
      outside our software limit of ±145° but inside the description limit, so the first CENTAURUS move
      (to `transport`, J4 = −144°) is allowed as a way back inside. If |J4| > 152° (2.66 rad) or |J2| > 138°,
      |J6| > 128°: move the arm back in the Web App first; `arm_interface` refuses every move from there.
- [ ] J3 near ±180° in Retract is normal. A direct move of J1, J3, J5 or J7 by about half a turn is refused
      (ADR-011): command an intermediate pose first.
- [ ] Web App joint limits set to J2 ±120°, J4 ±148°, J6 ±120° (screenshot 19 Nov); our software limits
      (`arm.soft_joint_*_deg`) are J2 ±120°, **J4 ±145°**, J6 ±120°, so the software refuses before the Kortex
      limit trips. Web App arm speed limit set (SR-3).
- [ ] Driver: mounted arm through the Clearpath robot bringup (ADR-008 Route B); bench only with
      `kortex_bringup gen3.launch.py robot_ip:=192.168.1.10 dof:=7 use_internal_bus_gripper_comm:=false`
      (the gripper flag is **mandatory** on the real arm, 13 Nov). Never the removed `eps_kinova.launch.py`.
- [ ] `ros2 action list` shows the trajectory action of `real.yaml` (Route B:
      `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`); every arm motion goes
      through `arm_interface` (≥ 8 s, refused otherwise), never `ros2 action send_goal` by hand.
- [ ] First move: `transport` (named pose), 8 s or more, checker watching the arm; then `home`.

---

## 7. Mounted system (M4) — additional rules

- The platform drives only with the arm in the transport posture (SR-6). `centaurus_base`
  refuses motion unless `ArmStatus.in_transport_posture` is true.
- The arm never moves while the base moves (FR-7 sequence).
- First mounted arm motions with the platform on blocks and the Ridgeback emergency stop pressed,
  so the base cannot move while the arm is tested on the plate (proposal, part of OPEN-1).
- SR-5 (connection loss) is tested first with the platform lifted.
- Cables between arm and platform routed and fixed, not touching the floor, not in the arm's
  path (MR-6). Battery supply measured before the arm is connected for the first time.
- Tipping (MR-3): until the analysis is approved, no arm extension while the base is moving
  or braking.

---

## 8. Software and network hazards

| Hazard | Rule |
|---|---|
| `eps_kinova.launch.py` (started the **real** arm), `scripts/eps_kinova_connect.sh` (disabled the firewall, went straight from ping to arm power-up), `eps_mirror` (sent every trajectory to sim **and** real arm; a MoveIt *plan* could move the arm), `cmd_vel_relay` of `eps_sim.launch.py` (bypassed `twist_mux`) | **Removed from the repository on 19 Nov 2026** (DECISIONS D-18). Do not restore them from the history; the real arm is started per ADR-008, the sim with `centaurus_sim.launch.py`. |
| Kinova IP changed once by itself (found at .11 instead of .10, 19 Oct 2026) | Check with `ping` before every session. |
| Several machines on domain 0 | Close simulations or use separate domain IDs (section 6.1). |
| Credentials | No passwords or Wi-Fi keys in this repository or in shared documents. |

---

## 9. Open points

| ID | Open point | Needed before | Owner |
|---|---|---|---|
| OPEN-1 | Zone Z3 dimensions and first-motion procedure for the mounted arm | M4 | Rico |
| OPEN-2 | Platform rotation limit for M3/M4: 0.1 rad/s (code, sysid) or 0.2 rad/s (Drive Test Procedure) | M3 | Rico, Hof |
| OPEN-3 | Stop concept for the mounted system (which button, shared stop chain, second safety person) | M4 | Rico, Gielen |
| OPEN-4 | How to test the Kinova emergency stop without dropping an extended arm | next M1 | Rico |
| OPEN-5 | Arm speed limit set in the Kortex Web App (value, who set it, when) | next M1 | Hof |
| OPEN-6 | Session record: is the "CENTAURUS – Session log" form the SR-1 checklist? | next session | Rico |

---

## 10. Sources

- Operation & Safety Guidelines V0.1, Spring 2026 team (19 Jun 2026)
- Specification Document V1.3 (signed 23 Sep 2026) and draft V1.4: SR-1 … SR-6, MR-3, MR-4, MR-6, VR-1
- `Ridgeback_R100-0135_Drive_Test_Procedure` (M. Hof, 9 Nov 2026, team Drive): roles, pre-checks, blocks first, 0.2 rad/s
- `Kinova_setup_&_test` v5 (20 Oct 2026, team Drive): 15 s motions, ±6.28 rad check, joint limits
- `CENTAURUS_Network_Architecture_SD4.2` (M. Hof, 6 Nov 2026): Ridgeback stop resets the wheel drives only; stop chain deferred
- `docs/Ridgeback_R100-0135_ROS2_Interface.md`, `CLAUDE.md` §2 and §8
- Kinova Gen3 User Guide and Clearpath Ridgeback User Manual (links in V0.1)
