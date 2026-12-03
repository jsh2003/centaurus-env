# Mounted R100-0135 on blocks — start-up, T2–T5, first rest-pose run, 1 Dec 2026

| | |
|---|---|
| **Version** | 2 Dec 2026 |
| **WBS** | D7 (mounted robot), SD5.6 (lab tools), SD4.4 (FR-1 evidence) |
| **Requirements** | FR-1, FR-5, SR-4, SR-5, SR-6, VR-1 |
| **Robots** | Ridgeback R100-0135 on blocks (mode M4a), Kinova Gen3 mounted on the plate, powered from the Ridgeback VBAT port |
| **Session** | 1 Dec 2026, 14:38–18:55 UTC, ENIT LGP lab; paused 16:17–16:55 for Hof's own tests |
| **People** | Manuel Rico (test owner, safety owner); operator Melanie Hof, safety person Manuel Rico, checker Jean Gielen (SR-1; names added on 3 Dec by Hof) |
| **Procedure** | Fast lab runbook and the start-up guide (team Drive / Claude docs, now "Quick start and shutdown" v3); terminals 1 (commands), 2 (tmux with our software), 3 (laptop VM) |
| **Command log** | `~/session_2026-12-01.log` on the robot (helper functions of the runbook, section 4) |
| **Repository read** | main `38a1a50` at the start, `e956bc8` in the evening; software on the robot `5b8cb26` (`task_server`, `arm_interface`, `base_interface` identical to main, checked 1 Dec); `~/park_steps.py` = main `c8489c7` (#64), sha256 prefix `fd4b561d0da6d90f` |

## Result

- **Pass:** T2 (SR-6 interlock), T3 (arm poses), T4 (base), e-stop check, and the **first run of the rest
  pose on the real arm**: transport → pre-park and back, 6 of 6 steps `arrived` (0.0° joint error), the
  same pose in the RViz digital shadow.
- **Fail:** T5 trial 1, series stopped. The Kinova faulted (red LED) halfway to home at 16:07; it faulted
  again in the same zone at 18:02 (home → transport). Both times `MoveArm` reported SUCCEEDED without the
  arm arriving (F1).
- **Start-up** took about an hour: stuck driver session, J4 beyond its limits after a hand move, burst
  packet loss on the arm link (fixed by reseating its Ethernet cable).
- The full task (`ExecuteTask`, one command for both robots) was **not** run on the robot.

All times UTC (robot clock).

## Results

| Time | Step | Result | Evidence |
|---|---|---|---|
| 14:38–15:42 | Power-on and preflight | Ready after four fixes | 14 % loss, broadcaster `unconfigured` → Kinova power cycle; J4 −153.4° (beyond every limit, left by the hand move out of the technician park) → elbow opened by hand to −133.6°; 10–19 % burst loss with every driver stopped, no errors on `br0`, `eno1`, `enp1s0`, no link-down → Ethernet reseated at the Kinova base, Netgear port changed; controllers not answering → `restart clearpath-robot` |
| 15:45 | E-stop check | Pass | `estop: true`, `watchdog_tripped: true`; after reset `reset: IDLE`, `false` |
| 15:46 | Arm to transport | Pass | end effector x 0.1342, z 0.3379 m |
| 15:47–16:00 | T2, attempt 1 | Not valid | the helper `fwd` read the line "A message was lost" as the start x; ros2 refused the broken goal, nothing moved; helper fixed |
| 16:02–16:03 | T2 SR-6 interlock | **Pass** | `fwd` with the arm at home: ABORTED "arm not in transport posture (SR-6)", base pose unchanged, watchdog not tripped |
| 16:04–16:05 | T3 arm poses | **Pass** | home joints 0, 15, −180, −130, 0, 55, 90 exactly; home x 0.4567, z 0.4337; transport 0.1342 / 0.3379 |
| 16:05–16:06 | T4 base | **Pass** | `fwd` 0.2008 m, `back` 0.2011 m, `error_m` 0.099, coast about 0.9 cm after the result |
| 16:07 | T5 trial 1 | **Fail, series stopped** | Kinova LED red at 76 % of the way to home (J2 6.6, J4 −133.4, J6 17.2; J6 at 64 %); `arm home` and `arm transport` both SUCCEEDED, end effector unchanged (0.3915 / 0.3715); controller log "Goal reached, success!" exactly 10.000 s after each goal; `fwd` refused by SR-6. Fault cleared by stop and start of `clearpath-manipulators` (16:12) |
| 16:41–16:48 | Hof's own tests | – | 7 arm goals, all "success" in the controller log |
| 16:57–17:04 | `arm transport` | **Fail** | SUCCEEDED, no motion (0.2719 / 0.3803 before and after), LED green, controllers active; a driver restart did not help; everything powered off |
| 17:43–17:59 | Second and third start | Ready | stuck session again; loss with the drivers stopped; cable checked; `arm transport` moved the arm |
| 18:02 | home → transport | **Fail** | Kinova fault near home (x 0.397, z 0.361); cleared by a driver restart (18:08), then `arm transport` reached 0.1342 / 0.3379, joints exact |
| about 18:12 | Rest pose: `park_steps.py --send shutdown t1`, `t2`, `prepark` | **Pass** | every step `arrived`, 0.0° error; end effector t1 (0.001, −0.134, 0.338), t2 (−0.134, −0.004, 0.338), pre-park (−0.279, −0.006, 0.044) m in `arm_0_base_link`, as in the Digital Twin (`results/2026-11-30/`) |
| about 18:14 | RViz shadow at pre-park | Pass | the model shows the robot's pose (screenshot, Rico) |
| 18:17–18:18 | Rest pose back (`wake` helper: `prepark-back`, `t2-back`, `t1-back`) | **Pass** | every step `arrived`; `in_transport_posture: true` |
| after 18:21 | Shutdown | to fill | arm pose at power-off and the copy of the log not reported |

## Findings

| ID | Finding | Effect, mitigation | Owner |
|---|---|---|---|
| F1 (again) | `arm_0_joint_trajectory_controller` logs "Goal reached, success!" at the end of the trajectory time and `arm_interface` passes it on, with the Kinova in fault (16:07, 18:02) or ignoring the goal (16:57) | A false success can start the next step from the wrong pose. Check x and z after every move; `park_steps.py` (#64) and the session script (#68) now read the joints after each move | Lartey (FR-5) |
| F8 | The Kinova is fed from VBAT, so it is switched on after the Ridgeback; the arm driver starts while the arm boots. All four starts began with a stuck session | About 5 min per start. Proposal: a fixed driver restart after power-on, or a delayed start of `clearpath-manipulators` | Hof |
| F9 | Burst packet loss (10–19 %) on the arm link with every driver stopped and no errors on the robot's ports; gone after reseating the Ethernet at the Kinova base and changing the Netgear port, both times after hand moves of the arm | Can drop the driver and fault the arm. Strain relief for the cable at the arm base | Gielen (MR-6) |
| F10 | The lab helper `getpose` took "A message was lost" as a number | Fixed on the robot and in the runbook | Rico |
| F11 | Two Kinova faults in home ↔ transport (10 s), both near home, after 5 good cycles; the rest-pose steps (15 s, arm mostly folded) all passed. Cause open: battery voltage under load, J6 following or torque error, or driver timing | home ↔ transport avoided in demonstrations; the final reach of the full task is also a 10 s move out in front. Read the fault list in the Web App (driver stopped), measure VBAT under load, try 15 s moves | Lartey, Hof; battery Rico |
| F12 | After another session the arm ignored goals with a green LED and active controllers; a driver restart did not help, a full power-off did. Possibly the Kortex Web App took the arm from the driver | Check x and z after every move; Web App closed while the driver runs | Hof |
| F13 | A hand move out of the technician park left J4 at −153.4°, beyond every limit (as on 19 and 23 Nov) | Hand moves keep J4 near −135° | Rico |
| F14 | At pre-park the wrist housing is only 1–2 cm above the plate; a 4 cm pad does not fit | Thickest pad that fits without pushing the arm | Rico |

## Actions

1. Kinova fault cause (F11): read the fault list in the Kortex Web App with the driver stopped. Hof, Rico.
2. VBAT voltage at rest and while the arm moves (F11, MR-6). Rico, Gielen.
3. home ↔ transport with 15 s instead of 10 s (F11). Lartey.
4. Arrival check in `arm_interface` (F1, FR-5). Lartey.
5. Cable strain relief at the Kinova base (F9). Gielen.
6. Driver start after power-on (F8). Hof.
7. First run of the full task on the robot (`run robot task 1.3 0 0.6`, same target as the Digital Twin
   run of `results/2026-12-01_sim_47ce735/`), after actions 1–3, with Lartey and Hof.
8. Fill in the people and the shutdown state of this record.
