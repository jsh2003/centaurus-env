# CENTAURUS — Operation & Safety Guidelines, combined system (SD7.4)

| | |
|---|---|
| **Status** | **Version 1.0, 25 Nov 2026.** Approval by the technical supervisors reported by the safety owner on 26 Nov 2026 (SR-2), given orally at the team meeting of 25 Nov 2026 and recorded in section 0; SR-2 asks for approval, not signatures (see Notes after approval). Modes M3 and M4 are used under this version since 26 Nov 2026. |
| **Replaces** | `docs/SAFETY.md` 0.2-draft (13 Nov 2026) |
| **Based on** | Operation & Safety Guidelines V0.1 (Spring 2026 team, 19 Jun 2026), which stay binding (SR-1). This document extends them to the combined system and never relaxes them. |
| **Owner** | Manuel Rico (SR-1, SR-2, SR-4). Version 0.2 drafted by Joshua Lartey. |
| **Applies to** | Every session with a physical robot: Kinova Gen3, Ridgeback R100-0135, or both, side by side or mounted. |
| **Requirements** | Specification V1.4: SR-1 to SR-6, MR-3, MR-4, MR-6, FR-7, FR-8, VR-1 |
| **Editable source** | Team Drive, `05_Documentation/D7/SD7.4_Extended_Operation_Safety_Guidelines_v1.0_25Nov2026` |

Sections 0 to 10 and Annex A are the text of version 1.0 as submitted on 25 Nov 2026. Facts that changed after
the approval are listed at the end ("Notes after approval"); they do not change the rules until a new version
is approved.

## Changes since version 0.2

- OPEN-1 closed: zone Z3 sized from the arm position on the plate; mounted work split into M4a (platform on
  blocks) and M4b (on the floor).
- OPEN-2 closed: rotation limit 0.089 rad/s with the arm mounted (SR-3 of Specification V1.4).
- OPEN-3 closed: stop concept for the mounted system (section 5.2).
- OPEN-4 closed: the Kinova emergency stop is tested in a folded pose (Test #6, 23 Nov 2026).
- OPEN-5: Kortex Web App speed limits recorded (23 Nov 2026); their effect on the ROS driver is still to be
  verified.
- OPEN-6 closed: the session safety record is the checklist of Annex A, not the hours form.
- New rules from the lab sessions of 19, 23 and 24 Nov 2026: arm power from the Ridgeback battery, power-up
  order, Web App use, recovery after a driver crash, link check before each session, joystick in M3 and M4.

## 0. Approval (SR-2)

Signing approves modes M3 and M4 under the rules of this document. The gates in section 10 are then closed one
by one and recorded in the session record before the mode they affect is used.

| Role | Name | Date | Signature |
|---|---|---|---|
| Technical supervisor | Thierry Louge | 25 Nov 2026 | oral approval at the team meeting |
| Technical supervisor | Mourad Benoussaad | 25 Nov 2026 | oral approval at the team meeting |
| Safety owner | Manuel Rico | | |

## 1. Operating modes

Each mode has its own zone and procedure. Never change the mode within a session without stopping everything
and repeating the checklist of section 6.1.

| Mode | What moves | Zone | Allowed |
|---|---|---|---|
| M0 | Simulation only (Digital Twin) | none | Yes |
| M1 | Kinova alone, fixed to the table | Z1 | Yes (V0.1) |
| M2 | Ridgeback alone, on blocks, then on the floor | Z2 | Yes (V0.1 and Ridgeback Drive Test Procedure) |
| M3 | Both robots side by side, commanded from one workstation (FR-1) | Z1 and Z2, separate | After section 0 (section 7) |
| M4a | Arm mounted on the platform, platform on blocks with the wheels free | Z3 | After section 0 (section 8) |
| M4b | Arm mounted on the platform, platform on the floor (Plan A) | Z3 | After section 0 and the M4b gates (section 10) |

VR-1: every command used in M1 to M4 first runs successfully in M0 with the same code version (git commit) and
the same parameter files.

## 2. Hard limits

| Limit | Value | Enforced by |
|---|---|---|
| Ridgeback translation | 0.1 m/s or less, resultant of x and y (SR-3) | `base_interface` refuses higher requests with a reason. Wheel controller hard limit ±0.1 m/s per axis on R100-0135 since 24 Nov 2026, for every input including the joystick. Per axis means a diagonal joystick command can reach 0.14 m/s (see section 6.2). |
| Ridgeback rotation | M2: 0.1 rad/s or less. M3 and M4: **0.089 rad/s or less**, so that the tip of the fully extended arm moves at 0.1 m/s or less (SR-3; radius 0.215 m + 0.902 m = 1.117 m) | `base_interface` (`base.max_angular_speed_radps` 0.089 since 25 Nov 2026). Hard limit on R100-0135 still ±0.1 rad/s; ±0.089 rad/s is in the configuration draft and must be applied on the robot before M4b (gate G2). The 0.2 rad/s of the Drive Test Procedure no longer applies. |
| Kinova motion duration | 8 s or more per motion (the team uses 10 to 15 s) | `arm_interface` refuses shorter durations with a reason (SR-3) |
| Kinova joint limits | Software: J2 ±120°, J4 ±145°, J6 ±120°. Kortex Web App: J2 ±120°, J4 ±148°, J6 ±120°. J1, J3, J5, J7 continuous | `arm_interface` (refuses targets outside), Kortex Web App |
| Kinova speed in the Kortex Web App | Recorded 23 Nov 2026 (mode Angular Joystick): 50°/s on every joint; accelerations 57.3°/s² (J1 to J4) and 572.9°/s² (J5 to J7). Whether these limits act on the ROS driver is not verified; the team's moves run at about 7°/s | Kortex Web App (SR-3) |
| Refusal, not clipping | A request above a limit is refused and reported, never silently reduced | SR-3 |

Known wrong values in older documents: the Kinova Report (Spring 2026) allows 6 to 10 s per motion, which breaks
the 8 s rule; the VM setup guide and Test #3 use a base command of −0.25 m/s, which is for the simulation only.

## 3. Safety zones

Mark every zone with yellow and black tape before the robots are switched on. Nobody is inside a zone while
anything in it can move, except the safety person in M4 at the position defined in section 8.

| Zone | Mode | Size |
|---|---|---|
| Z1 | M1, M3 (arm) | Circle around the arm base with radius 1.4 m (reach 0.902 m plus 0.5 m). Free space above the arm (the Zero pose points straight up). |
| Z2 | M2, M3 (base) | Box 345 × 185 cm (V0.1), the path inside it at least 1.5 m clear. People outside the box, 10 m away where possible (Clearpath). |
| Z3 | M4a, M4b | Every point within **1.65 m** of any position the Ridgeback centre (`base_link`) takes during the session: arm reach from `base_link` 1.117 m (it covers the whole platform outline) plus 0.5 m. M4a: square of 3.3 × 3.3 m around the platform. M4b, straight path of length L: rectangle of (L + 3.3 m) × 3.3 m along the path. Start pose, goal pose and path are marked on the floor. |

Z1 and Z2 do not overlap in M3. The 0.5 m margin is a proposal of this version and is part of the approval.

## 4. Roles

| Role | Does | Never does |
|---|---|---|
| Operator | Types every command and reads it aloud before Enter | Leaves a command running unattended |
| Checker | Confirms each command (topic, speed, duration, direction) before Enter: two-person rule | Types commands |
| Safety person | Watches the robot only, hand on the emergency stop, presses it at the first doubt | Anything else: no typing, no phone, no measuring |

| Mode | People at least | Safety persons |
|---|---|---|
| M1, M2 | 2; 3 while something moves | 1 |
| M3 | 4 | 2, one per robot (the robots stand in separate zones, SR-4) |
| M4a, M4b | 3 | 1, with both stops within reach (section 5.2) |

Names and roles go into the session record before the first motion.

## 5. Stop concept (SR-4, SR-5)

### 5.1 What each stop does

| Stop | Effect | Caution |
|---|---|---|
| Ridgeback emergency stop (buttons on the chassis) | Resets the wheel drives; the wheels stop. `platform/emergency_stop` reports true, and the coordinator puts the task in STOP and cancels the arm motion. | Release, then press the reset button at the rear. The arm stop goes through the software (section 5.2). Whether the stop also switches off the arm power (VBAT) is to be checked (gate G1). |
| Kinova emergency stop (yellow box in the arm power cable) | Cuts the arm power. | No mechanical brakes: the arm sinks, slowed by the actuators. Mounted, it can fall onto the platform, the plate or a person. |
| Software cancel (`ExecuteTask` cancel) | Both robots stop within 1 s, pending goals discarded; restart only after `/centaurus/reset` by the operator (FR-8, SR-4) | Depends on the software and the network |
| Command timeouts | The twist_mux input stops after 0.5 s without commands; the wheel controller after 0.1 s (`reference_timeout` on R100-0135) | A forgotten publisher keeps the base driving |
| Software watchdogs | Lost operator heartbeat, stale arm or base status, or Ridgeback e-stop: task STOP. No fresh arm status for 0.5 s: `base_interface` stops the base (SR-5, SR-6) | Connection-loss tests first with the platform lifted (M4a) |

The safety person presses the emergency stop at the first doubt and does not wait for a software stop. Software
stops are an extra layer, never a replacement.

### 5.2 Mounted system (M3 and M4)

1. **First choice for every hazard, base or arm: the Ridgeback emergency stop.** The wheels stop in hardware; the
   coordinator cancels the arm motion and the arm keeps its power and holds its pose, so nothing falls.
2. **The Kinova emergency stop only when the arm keeps moving after the Ridgeback stop** and a person or the
   robot is at risk, or when the arm is moved without the coordinator (M1 tests). Pressing it accepts that the arm
   sinks onto the plate.
3. One safety person in M4. The Kinova box is fixed on the plate on the safety person's side; a Ridgeback stop
   button and the Kinova box are both within reach of that person (section 8).
4. Two safety persons in M3: one at each robot.
5. Conditions before M4b, recorded in the session record: gate G1 (VBAT stays on when a Ridgeback stop is
   pressed) and gate G4 (in M4a, a Ridgeback stop pressed during an arm motion stops the arm within 1 s, 10 of 10
   trials). If G1 fails, the Ridgeback stop also drops the arm and this section has to be revised before M4b.

### 5.3 After any stop

1. Nothing moves until the cause is understood and written into the session record.
2. Pending commands are discarded (SR-4); the task restarts from the beginning after `/centaurus/reset`.
3. After a Kinova emergency stop, a power cycle of the arm or a driver crash: support the arm, stop
   `clearpath-robot`, power-cycle the Kinova, ping the arm 100 times with 0 % loss, start `clearpath-robot`, wait
   5 minutes (both arm controllers active, no `BaseCyclic` errors), read the joints and check them against the
   limits before any motion. On 23 Nov 2026 the link lost packets after a driver crash until the arm was
   power-cycled with the driver stopped.
4. After an emergency stop of the arm: visual check of arm, plate and cables before power-on.

## 6. Session procedure (SR-1)

### 6.1 Before the session

- Same commit and parameters ran in the Digital Twin (VR-1); the commit hash goes into the session record.
- Zone marked and empty; names and roles recorded.
- Ridgeback: corner lights not solid red; `platform/emergency_stop` true when pressed, false after release and
  reset.
- Ridgeback: battery voltage on `platform/bms/state` recorded. Proposal: M4 is not started below 24.0 V.
- Ridgeback: first motion of the day on blocks, wheels free.
- Ridgeback: hard limits read back (0.1 m/s; for M4b 0.089 rad/s). Joystick off in M3 and M4.
- Arm power from the Ridgeback (M4): the checks of SD7.3 before the first power-up from the battery are recorded.
  The arm is not powered from the battery while the Ridgeback charges, until the port voltage during charging has
  been measured at 30 V or less.
- Power-up order: power the Kinova before the Ridgeback boots, or restart `clearpath-robot` after the arm is
  powered. Then check that both arm controllers are active; an active service alone is not enough (23 Nov 2026).
- Arm link: `ping -c 100 -i 0.2 -q 192.168.131.40` on the robot shows 0 % loss.
- Kinova: no active warnings in the Kortex Web App; base fixed to the table (M1) or plate bolts checked to the
  recorded torque (M4, MR-4).
- Kinova: emergency stop connected and tested in a folded pose (section 6.4).
- Kinova: joints read before the first move; J4 inside ±145° (section 6.4).
- Cables fixed, not touching the floor, not in the arm's path; Kinova box fixed and within reach (M4, MR-6).
- Laptop: `operator_heartbeat` running; laptop on a cable to the lab router where possible (one Wi-Fi stall of
  0.75 s was seen with the laptop itself on Wi-Fi, 19 Nov 2026).
- Gazebo closed on every machine on the lab network, or a separate `ROS_DOMAIN_ID`. No simulation on the lab VM
  during a robot session (it rebooted when Gazebo started on 23 Nov 2026).

### 6.2 During the session

- One command at a time: read aloud, confirmed by the checker, then Enter.
- `ros2 topic pub` on a real robot only with a message limit (`-t`), never open-ended. Never publish on
  `platform/cmd_vel`: it is the twist_mux output and bypasses the stop logic.
- Joystick (M2 only): one axis at a time, because the hard limit is per axis.
- M4: every motion goes through `task_server`, `arm_interface` and `base_interface`; no arm goals or base
  commands typed by hand on the mounted robot.
- Never move the arm in the Kortex Web App while the ROS driver runs. On 23 Nov 2026 this crashed the driver and
  disturbed the arm link. Web App moves only with `clearpath-robot` stopped.
- Never hold the arm to stop it, except in admittance mode. Do not move the unpowered arm by hand; if it happens,
  record it and read the joints again before the next move.
- Save the terminal output of every command that moves a robot, or use the scenario scripts that write their own
  results.
- A deviation from these rules is decided only by the safety owner, before it happens, and recorded with its
  reason.

### 6.3 After the session

- Arm in the transport or Retract pose; support the arm before switching it off.
- No publishers of ours left on the command topics (`ros2 topic info -v`).
- Emergency stops checked again (SR-1).
- Plate bolts checked (M4, MR-4).
- Session safety record (Annex A) completed and stored with the test record. Hours still go into the
  "CENTAURUS – Session log" form.

### 6.4 Kinova start-up

- Arm powered with the base fixed (M1) or the plate bolts checked (M4); zone empty; safety person at the stops.
- Only one Kortex driver connected: on the robot the Clearpath bringup (`clearpath-manipulators`, ADR-008
  Route B); the Docker driver on the Mac is off. Never the removed `eps_kinova.launch.py`. The arm's address is
  192.168.131.40 since 19 Nov 2026; documents with 192.168.1.10 are out of date.
- Emergency stop test: in a folded pose (as on 23 Nov 2026: J2 about −20°, J4 about −130°, J6 about −40°) the arm
  switches off without visible descent. Never test it in an extended pose without a pad under the arm. Then follow
  section 5.3, step 3.
- Read the joints. If J4 is outside ±145° (the arm was found at about −152° to −153° at start-up on 13, 19 and
  23 Nov 2026): bring it inside with the Web App with `clearpath-robot` stopped, then restart. J3 near ±180° is
  normal: goals keep the branch the arm is on (J3 = −3.141593 when it reads negative). A direct move of J1, J3, J5
  or J7 by about half a turn is refused; command an intermediate pose.
- Wait 5 minutes after the driver start: both controllers active, no `BaseCyclic` errors.
- First move: transport (named pose), 8 s or more, the checker watching the arm.

## 7. Side by side (M3)

- Arm on the table in Z1, base in Z2; the zones do not overlap.
- Two safety persons, one per robot.
- While the arm's Ethernet cable runs to the Ridgeback, the base stays on blocks (ADR-008): a driving base would
  pull the cable and the arm.
- The base drives only while the arm is in the transport posture (SR-6, enforced by `base_interface`).

## 8. Mounted system (M4)

### 8.1 M4a, platform on blocks

- First mounted arm motions, cancel tests and connection-loss tests (SR-5) run here, wheels free.
- Blocks under the chassis as in the Drive Test Procedure. The tipping analysis (MR-3) covers the arm extended
  with the platform on blocks.
- Gate tests in M4a: G4 (Ridgeback stop during an arm motion stops the arm within 1 s) and the connection-loss
  cases of the hardware test plan (operator link, operator node, Kinova link, `task_server`, `base_interface`,
  operator cancel): wheels at zero within 1 s, no new arm motion, STOP and reset needed.

### 8.2 M4b, platform on the floor

- Only after section 0 and all M4b gates of section 10.
- The platform drives only with the arm in the transport posture (SR-6); the arm never moves while the base moves
  (FR-7). Both are enforced by the coordinator.
- Rotation 0.089 rad/s or less (hard limit applied on the robot, gate G2); joystick off.
- Path, start pose and goal pose marked inside Z3. Nobody inside Z3 except the safety person.
- Safety person position: next to the chassis, at a rear corner on the side of the Kinova box, out of the planned
  arm path (the arm reaches forward, toward the target). A Ridgeback stop button and the Kinova box are within
  reach. While the base drives, the safety person walks beside it at that corner. No place next to the chassis is
  out of the arm's reach (with the platform 960 mm long, the arm reaches about 0.2 m past the rear edge and 0.5 m
  past the sides), so the planned arm motion is checked in the Digital Twin first (VR-1) and the person steps back
  if the arm moves toward them.
- No arm extension while the base moves or brakes until the tipping analysis (MR-3) is approved.
- Cables routed and fixed, not touching the floor, not in the arm's path (MR-6).

## 9. Software and network hazards

| Hazard | Rule |
|---|---|
| `eps_kinova.launch.py`, `scripts/eps_kinova_connect.sh`, `eps_mirror`, the `cmd_vel_relay` of `eps_sim.launch.py` | Removed from the repository on 19 Nov 2026. Never restore them from the history. |
| Stale arm data: after a driver drop-out, old arm joint states were still delivered 16 minutes later (23 Nov 2026) | Check the controllers and the age of the data, not only the values. |
| Kinova address changed once by itself (19 Oct 2026); changed on purpose to 192.168.131.40 (19 Nov 2026) | Ping before every session (section 6.1). |
| Several machines on domain 0 | Close simulations or use separate domain IDs. |
| Wi-Fi on DFS channel 140: a radar detection can drop the link for a minute or more | The robot stops (SR-5); fix a channel between 36 and 48 before the 30-minute run. |
| The laptop cannot reach the arm through the lab router | Kortex Web App only with the laptop on the Ridgeback's Ethernet port, and only with the driver stopped (section 6.2). |
| Credentials | No passwords or Wi-Fi keys in the repository or in shared documents. |

## 10. Open points and gates

### 10.1 Open points of version 0.2

| ID | Open point | Result in this version |
|---|---|---|
| OPEN-1 | Zone Z3 and first motion of the mounted arm | Closed: section 3 (Z3) and section 8 (M4a before M4b) |
| OPEN-2 | Rotation limit for M3 and M4 | Closed: 0.089 rad/s (SR-3, Specification V1.4); M2 0.1 rad/s |
| OPEN-3 | Stop concept for the mounted system | Closed: section 5.2, under gates G1 and G4 |
| OPEN-4 | Testing the Kinova emergency stop without dropping an extended arm | Closed: folded pose, section 6.4 (Test #6, 23 Nov 2026) |
| OPEN-5 | Kortex Web App speed limit | Values recorded (section 2). Still open: whether they act on the ROS driver (Hof) |
| OPEN-6 | Session record | Closed: Annex A |

### 10.2 Gates before M4b

| Gate | What | Owner |
|---|---|---|
| G1 | VBAT measured while each Ridgeback stop button is pressed: stays on, or section 5.2 is revised | Rico |
| G2 | Rotation hard limit ±0.089 rad/s applied on R100-0135 and read back | Hof |
| G3 | First power-up from the battery done after the SD7.3 checks (voltage 20 to 30 V, polarity, emergency stop on battery) | Rico, Gielen |
| G4 | M4a: Ridgeback stop during an arm motion stops the arm within 1 s, 10 of 10 | Rico |
| G5 | M4a: connection-loss and cancel tests passed (SR-5, FR-8) | Hof, Rico |
| G6 | Operator heartbeat timeout fixed from the repeated link test | Hof |
| G7 | Tipping analysis approved (MR-3) | Gielen |
| G8 | Bolt torque recorded and bolts secured (MR-4) | Gielen |
| G9 | Cables fixed with strain relief and edge protection; Kinova box fixed on the plate (MR-6) | Gielen |
| G10 | Zone Z3, start pose and targets marked; plate geometry in the configuration (`task_server` starts) | Rico, Lartey |

## Annex A. Session safety record

One record per session, stored with the test record in the team Drive.

| Field | Entry |
|---|---|
| Date, start and end time | |
| Mode (M1, M2, M3, M4a, M4b) | |
| Commit hash (same as in the Digital Twin, VR-1) | |
| Operator, checker, safety person(s) | |
| Zone marked and empty | |
| Emergency stops checked before (Ridgeback, Kinova) | |
| Battery voltage; arm link ping (loss %) | |
| Kinova joints at start (J4 inside ±145°) | |
| Gates of section 10 used in this session | |
| Stops, incidents and deviations (with reason and who decided) | |
| Emergency stops checked after; bolts checked (M4) | |
| Signature of the safety owner | |

## Notes after approval (3 Dec 2026, not part of the approved text)

Facts from the sessions of 25 Nov to 2 Dec 2026 that affect how the rules above are applied. They are proposals
for version 1.1, which needs a new approval.

| Rule | What changed | Source |
|---|---|---|
| 6.1 power-up order | The Kinova is fed from the Ridgeback VBAT port since 25 Nov, so it cannot be powered first: Ridgeback on, Kinova within about 10 s, then the second branch of the rule (restart, or the driver recovery of `start robot`). | `CLAUDE.md` §4; `scripts/session/README.md` (#73) |
| 2 rotation, gate G2 | ±0.089 rad/s applied in `/etc/clearpath/robot.yaml` on R100-0135 on 25 Nov 2026; limits read back 0.1 / 0.089 / 8.0 on 2 Dec 2026. | `docs/2026-11-25_lab_log_first_combined_motion.md`; `docs/tests/2026-12-02_morning_part_record.md` |
| 6.3 arm before power-off | Rest pose (option A, pre-park, wrist 1–2 cm above the plate) used on the robot since 1 Dec 2026 with `park_steps.py` / `run robot rest`; support under the wrist before power-off. | `docs/tests/2026-12-01_mounted_on_blocks_session_summary.md`; #64 |
| 5.1 software watchdogs | SR-5 stop times measured on blocks on 2 Dec 2026: operator link and Kinova link cases above 1 s in one trial each; fix in PR #76. | `docs/2026-12-02_lab_log_requirements_closure.md` |
| 5.3 recovery | Kinova faults with no e-stop in home ↔ transport and in the reach (F11, 1 and 2 Dec 2026), cleared by a driver stop and start; the fault list in the Web App (driver stopped) is still to be read. | `CLAUDE.md` §8 |
| G4 | A Ridgeback stop during an arm move put the Kinova in 'Joint Fault' on 26 Nov 2026 (arm held, stayed powered). G4 is still open. | `docs/tests/2026-11-26_fr1_mounted_individual_trials_summary.md` |
| 0 approval | Both technical supervisors approved version 1.0 orally at the team meeting of Wednesday 25 Nov 2026 (Hof, 3 Dec 2026). SR-2 asks for approval, not signatures; the team records the oral approval in section 0 instead of signatures. | this note |

## Sources

- Operation & Safety Guidelines V0.1, Spring 2026 team (19 Jun 2026).
- Specification V1.4 (16 Nov 2026): SR-1 to SR-6, MR-3, MR-4, MR-6, FR-7, FR-8, VR-1.
- Repository main at `23c486f` (25 Nov 2026): `docs/SAFETY.md` 0.2-draft, `docs/adr/ADR-008_mounted_arm_startup.md`,
  `docs/2026-11-19_kinova_on_ridgeback_network.md`, `docs/2026-11-24_lab_results_software_on_robot.md`,
  `docs/2026-11-24_hardware_test_plan.md`, `docs/hardware/README.md`, `docs/Ridgeback_R100-0135_ROS2_Interface.md`.
- SD7.3 Electrical and computing integration concept (25 Nov 2026), team Drive `05_Documentation/D7`.
- Test #6, common-environment check (23 Nov 2026) and T4.2.e link stability (19 Nov 2026).
- Ridgeback R100-0135 Drive Test Procedure (M. Hof, 9 Nov 2026); Kinova setup and test v5 (20 Oct 2026);
  CENTAURUS Network Architecture SD4.2 (M. Hof, 6 Nov 2026).
- Kinova Gen3 User Guide R07; Clearpath Ridgeback User Manual (platform 960 × 793 mm).
