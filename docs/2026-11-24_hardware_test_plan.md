# Hardware test plan — coordination software on the real robots (L4)

- **Status:** plan, proposal (23 Nov 2026, Hof). To be agreed with Lartey (arm / base layers) and Rico
  (safety, verification). Nothing below has run on the hardware yet.
- **Goal:** run the CENTAURUS coordination software on R100-0135 and the Kinova with the **same scenario
  scripts as in the Digital Twin** (`centaurus_tests`, `--target real`), phase by phase, each phase only
  after its gate. On the robot the scripts pause and ask the operator for the externally measured error
  (CLAUDE.md §6: position from floor marks / tape, never from odometry).
- **Requirements:** FR-1, FR-2, FR-4, FR-5, FR-7, FR-8, SR-3, SR-4, SR-5, SR-6, NFR-2, VR-1, VR-2.
- **Safety basis:** `docs/SAFETY.md` (modes M1–M4, section 0), ADR-008 safety review conditions S1–S10.
  Every motion is started by a human; one person only on the e-stops; L4 is never run from CI.
- **Sim reference:** `results/2026-11-19/` (test_task 10/10, test_cancel 10/10, soak 30 min). Every phase
  runs **the same commit** in the Digital Twin first (VR-1); the commit hash goes into each record.

## Why this order

- While the arm stands on its table on the long cable (tethered, ADR-008), **the base must not drive on
  the floor**: the cable ties both robots together. Base tests run **on blocks** until the arm is mounted.
- SR-6: `base_interface` drives only while `ArmStatus` reports the transport posture. So the arm phase
  (P1, brings the arm into transport) comes before any base motion (P2).
- Coordinated motion of both robots (P3) needs mode M3 approved in `docs/SAFETY.md` section 0.
- The full task on the floor (P4) needs the plate fitted and its geometry in the configuration.

## Phases

| Phase | What | Mode | Scripts / tests | Pass criterion | Owners | Proposed |
|---|---|---|---|---|---|---|
| **P0** | Software on the robot, **nothing moves** | M1 / M2 at rest | checklist `docs/2026-11-24_lab_software_on_robot.md` | nodes up with `target:=real`, statuses seen from the laptop (FR-1), `task_server` refuses only for the plate height | Hof | 24–25 Nov |
| **P1** | Arm alone through `arm_interface` | M1 (arm on the table, base on blocks, not started) | `test_arm_poses --target real --trials 10` (incl. the 5 s refusal) | ≥ 8 / 10 (VR-2), every move ≥ 8 s, 5 s request refused with reason (SR-3); success only after the controller confirms (FR-5) | Lartey, Rico | 25–26 Nov |
| **P2** | Base alone through `base_interface`, **on blocks** | M2 (wheels free, arm in transport posture from P1, arm not moving) | sysid `record_profiles --target real` S1 / S2 / S4; `test_base_goals --target real --trials 10` | sysid: gain, τ, dead time recorded → SD5.3 decision record; goals: stop criterion reached from odometry (10 cm / 5°, FR-4 internal), commands ≤ 0.1 m/s (SR-3), zero burst on stop | Lartey, Hof | 26 Nov |
| **P3** | Both together, **platform lifted** (ADR-008 step 9) | M3 (section 0) | `test_cancel --target real --trials 10`; S8b connection-loss cases (below); `test_parallel --target real --trials 5` | cancel: both stop ≤ 1 s, STOP + reset required (FR-8, SR-4); S8b: wheels at zero ≤ 1 s, no new arm move (SR-5), ≥ 8 / 10 per case; parallel 5 / 5 with SR-6 (FR-1) | Hof, Rico | 26–27 Nov (go / no-go) |
| **P4** | Mounted, **on the floor** (ADR-008 step 10) | M4 (section 0) | `test_task --target real --trials 10`; `test_soak --target real --minutes 30` | end effector within 10 cm in ≥ 8 / 10 and tool axis ≤ 5° (VR-2), measured externally; soak: no node crash, no stuck task (NFR-2) | Team | after the plate (week 48–49), before M8 (8 Dec) |

### S8b connection-loss cases (P3; Digital Twin first where it can show them, VR-1)

Each ≥ 10 trials, pass ≥ 80 %. Measured: time from the event to zero wheel speed on
`/r100_0135/platform_velocity_controller/controller_state` (≤ 1 s), no new arm motion, STOP + reset.

| Case | How | Also in the sim |
|---|---|---|
| Operator link lost | laptop Wi-Fi off during a base move | yes (stop the heartbeat node) |
| Operator node killed | `kill` the `operator_heartbeat` process | yes |
| Kinova link lost | unplug the Kinova Ethernet at the Netgear switch | no (no Kortex link in the sim) |
| `task_server` killed | `kill` the process during a base move | yes |
| `base_interface` killed while the wheels turn | `kill` the process | partly (the sim base keeps its last velocity, ADR-012; on the robot the wheel controller's 0.1 s `reference_timeout` should stop it — to show) |
| Operator cancel | cancel the `ExecuteTask` goal | yes (`test_cancel`) |

## Gates (all items of a phase before its first motion)

| Gate | P1 | P2 | P3 | P4 |
|---|---|---|---|---|
| P0 done, same commit ran in the Digital Twin (VR-1, S5) | ✔ | ✔ | ✔ | ✔ |
| S2 Kortex Web App speed limit set and recorded (SAFETY.md §2) | ✔ | ✔ | ✔ | ✔ |
| J4 inside the 145° software limit (Web App, Rico's D4.4 procedure) | ✔ | ✔ | ✔ | ✔ |
| S4 only one Kortex driver connected; S3 no MoveIt execution in domain 0 | ✔ | ✔ | ✔ | ✔ |
| S1 Ridgeback on blocks, e-stop pressed during arm motion, joystick off | ✔ | | ✔ | |
| ADR-012 own twist_mux input and hard limit on R100-0135 (checked in P0) | | ✔ | ✔ | ✔ |
| SR-6: arm in the transport posture (from P1) | | ✔ | ✔ | ✔ |
| Mode M3 approved in SAFETY.md section 0 (SR-2) | | | ✔ | |
| S6 / S7 stop concept and arm power (OPEN-3, MR-6) | | | ✔ | ✔ |
| S8a operator stop budget in `config_schema` (PR `sd5.5-operator-stop-budget`) | | | ✔ | ✔ |
| Operator heartbeat timeout fixed from the T4.2.e rerun | | | ✔ | ✔ |
| Plate fitted; `ridgeback_top_height_m`, arm base x / y from `Assem39` in the config (`task_server` starts) | | | | ✔ |
| S9 `base.max_angular_speed_radps` lowered for the arm radius, same hard limit in `robot.yaml` | | | | ✔ |
| S10 tipping analysis approved; Mode M4 approved (OPEN-1, OPEN-4) | | | | ✔ |
| Floor marks for the task frame origin below `base_link` at the start pose (ADR-013) and for the targets | | | | ✔ |

## Before the first session of each phase

- Session record: date, commit hash, people and roles, mode, e-stop checks before and after.
- Robot and laptop VM built from **the same commit** (`centaurus_interfaces` on both: Jazzy refuses
  mismatching type hashes silently); laptop VM with `centaurus_coordinator` and `centaurus_tests` (P0, step 3b).
- Laptop VM on a cable to the lab router, `ROS_DOMAIN_ID=0`, `operator_heartbeat` running.
- `ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached rviz:=false` on the robot.
- Results: each script writes CSV + Markdown into `results/<date>/`; commit them with the record.

## Open questions for the team

1. P2: does `record_profiles --target real` accept the arm in the transport posture while it stands on the
   table (tethered), or is a bench option needed (Lartey, D-27)?
2. P3: is "platform lifted, arm tethered on the table" acceptable as M3 for the coordinated cases, or does
   M3 require the arm on the platform (Rico, SR-2)?
3. P4: who makes the floor marks and measures the end effector (tape, plumb line) — and with which
   uncertainty, compared to the 10 cm sphere (Rico, VR-2)?
4. Which scenario targets of `test_task` fit the lab floor and the reach from the platform (the sim targets
   were chosen for the warehouse world)?
