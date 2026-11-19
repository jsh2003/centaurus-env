# Decisions of the Digital Twin session, 19 Nov 2026 (work branch `josh-work-2026-11-19`)

The session ran unattended (`docs/goals/2026-11-19_digital_twin_goal.md`). Every decision below is
**implemented on the work branch and accepted only with the PR work branch → main**, reviewed by
the owners named in "Area". Format: what was decided · alternatives · why · area · PR/merge.

## D-01 Software joint limits from the Kortex Web App replace the 0.05 rad margin (WP1)
- **Decided:** `arm.soft_joint_lower_deg` / `arm.soft_joint_upper_deg` in `common.yaml` (degrees, `.inf`
  for continuous joints): J2 ±120°, J4 ±145°, J6 ±120°, J1/3/5/7 continuous. `arm.joint_limit_margin_rad`
  is removed. `arm_interface` refuses to work unless every software limit lies inside the robot-description
  limits (`core.limits.check_soft_inside_description`). Targets must lie inside the software limits; the
  start rule of 18 Nov stays (start between software and description limit may move back inside; outside
  the description → Web App first). `config_schema` checks that both lists have 7 numbers with lower < upper;
  `task_server` passes them on (`LIST_PARAMETERS`).
- **Alternatives:** keep the margin rule (#43); take the Web App's ±148° for J4.
- **Why:** decided by Josh on 19 Nov from the Web App screenshot; ±145° keeps 3° below the Web App so the
  Kortex limit never trips first.
- **Consequence:** Kinova's Retract (J4 = −146.0°) is outside: the `transport` pose uses J4 = −144° (WP5).
- **Area:** Lartey (arm), Rico (limit values, SR-3), Hof (config_schema, task_server parameter list).
- **Merge:** `sd5.2-soft-joint-limits`.

## D-02 Base commands at 25 Hz, at least 20 Hz enforced (WP2)
- **Decided:** `base.control_rate_hz` = 25 Hz (was 20). `base_interface` refuses to start below 20 Hz;
  `config_schema.HARD_LIMITS` adds `base.control_rate_hz >= 20` so `task_server` refuses too.
- **Alternatives:** 20 Hz (exactly half the 0.1 s `reference_timeout`, no margin for executor jitter on a
  loaded onboard computer); 50 Hz (more DDS traffic over Wi-Fi for no gain).
- **Why:** Test #4 found the wheel controller's `reference_timeout` of 0.1 s; a Python timer on a loaded
  machine jitters by tens of ms. 25 Hz gives a 40 ms period, a 2.5x margin. The SR-5 stop chain
  (0.3 + 0.5 + 0.04 = 0.84 s) stays below 1 s.
- **Area:** Lartey (base), Hof (SR-5 stop chain, config_schema).
- **Merge:** `sd5.3-base-layer`.

## D-03 Every stop is a 1 s burst of explicit zeros; idle base_interface is silent (WP2)
- **Decided:** on cancel, e-stop, watchdog trip, interlock loss, time limit, arrival and shutdown,
  `base_interface` publishes zero velocity at once and then every control cycle for `STOP_HOLD_S` = 1 s.
  Without an active goal it publishes nothing.
- **Alternatives:** one zero message (lost or overtaken by a late non-zero message, the sim base keeps
  moving, ADR-012); zeros all the time while idle (holds the `twist_mux` input at priority 5 and blocks
  the `external` input and Nav2 for the whole session; the joystick at 10 would still win).
- **Why:** ADR-012 showed that only explicit zeros stop the sim base. A burst makes the stop robust
  against a lost message without blocking other inputs.
- **Area:** Lartey (base), Rico (stop concept, SAFETY.md), Hof (twist_mux on R100-0135).
- **Merge:** `sd5.3-base-layer`.

## D-04 A new MoveBase goal waits up to 0.5 s for inputs that are not fresh yet (WP2)
- **Decided:** a goal whose pose, ArmStatus or heartbeat is missing or stale is re-checked every 50 ms
  for max(heartbeat, odometry, ArmStatus timeout) = 0.5 s before it is refused with the reason. A goal in
  the wrong frame or with a non-finite value is refused at once. Nothing moves while it waits.
- **Alternatives:** refuse at once (the L2 tests showed a start-up race: the first goal arrives before the
  first ArmStatus, the coordinator would fail its first task after every start).
- **Why:** removes a spurious FAILED at start without weakening the interlock: after the grace period
  the same checks refuse.
- **Area:** Lartey (base); Hof (task_server sees the same reasons).
- **Merge:** `sd5.3-base-layer`.

## D-05 Test fix: `test_turn_takes_short_way_and_saturates` contradicted SR-3 (WP2)
- **Decided:** the test expected 0.142 rad/s for a 0.283 rad turn with K = 0.5, above the 0.1 rad/s
  limit, and named the turn "clockwise". Fixed: the short way across pi is counter-clockwise (+), the
  command saturates at 0.1 rad/s; an extra unsaturated case (3.1 -> -3.1, 0.042 rad/s) was added.
- **Why:** the goal file says a test that contradicts V1.4 is fixed, not the code loosened.
- **Area:** Lartey; Rico (verification).
- **Merge:** `sd5.3-base-layer`.

## D-06 Interface change: `MoveArm.Result.path_checked` (WP3) — centaurus_interfaces
- **Decided:** new field `bool path_checked` in the MoveArm result: true when every sample of the joint path
  was checked collision-free with MoveIt `check_state_validity` before the move.
- **Alternatives:** put "path not checked" into `reason` (but `reason` is empty on success by contract);
  refuse every move without MoveIt (FR-6 is a Should, the numeric fallback must keep working).
- **Why:** the caller (task_server, scenario logs) must be able to tell a checked from an unchecked path.
- **Area:** Lartey (arm), Hof (task_server consumes MoveArm), Rico (VR-1 evidence). **Interface change.**
- **Merge:** `sd5.2-arm-layer`.

## D-07 FR-6 path check: joint path sampled every 0.05 rad and checked with `check_state_validity` (WP3)
- **Decided:** `arm_interface` samples `core.joint_path.interpolate` (the path the controller really drives,
  ADR-011) with one sample per 0.05 rad of the largest joint change (2..200 samples) and calls MoveIt
  `GetStateValidity` (`is_diff`, group `arm.moveit_group`) for each; one invalid sample refuses the goal with the
  contact pairs. New parameter `arm.state_validity_service` ('' = not checked); sim value set only after it was
  seen in the running sim (WP4).
- **Alternatives:** plan with MoveIt and execute the plan (would replace our one-point trajectories and the
  8 s rule by MoveIt's time parametrisation; the retired eps_mirror path did that); no path check (FR-6 not met
  between start and goal).
- **Why:** keeps our controller path and timing (SR-3, ADR-011) and still covers the whole sweep.
- **Area:** Lartey (arm, FR-6), Rico (collision evidence for VR-1).
- **Merge:** `sd5.2-arm-layer`.

## D-08 Numeric IK on the kinematic chain of the robot description (WP3)
- **Decided:** new `core/kinematics.py`: `chain_from_urdf` builds the chain arm base -> tip from the URDF the arm
  runs with; `NumericIkBackend` uses it (damped least squares, 5 constraints, joint 7 free, deterministic restarts,
  continuous joints moved by whole turns next to the seed, software limits). `GEN3_CHAIN` (kortex_description
  joint origins) is the default before the description arrives and in tests. The stub recipe asked for DH
  parameters from the Kinova user guide.
- **Alternatives:** DH table copied from the user guide (a second, hand-typed model that can drift from the URDF
  MoveIt uses).
- **Why:** one source of truth with MoveIt and the sim; testable against the URDF.
- **Area:** Lartey.
- **Merge:** `sd5.2-arm-layer`.

## D-09 `ArmStatus.in_transport_posture` only from verified named poses (WP3)
- **Decided:** while `arm.named_poses_verified` is false the flag is always false, so placeholder poses can
  never release the SR-6 interlock of the base.
- **Why:** with placeholder zeros an arm standing at zero would have reported "transport" and the base would
  have been allowed to drive.
- **Area:** Lartey (arm), Rico (SR-6).
- **Merge:** `sd5.2-arm-layer`.

## D-10 arm_interface waits up to 2 s for the description and a fresh joint state; test values adapted (WP3)
- **Decided:** a MoveArm goal or ComputeArmGoal request waits up to 2 s for the robot description and a fresh
  complete arm joint state, then is refused with the reason (same start-up race as D-04). Test poses
  `TEST_TRANSPORT`/`TEST_HOME` changed (J4 −2.54 → −2.51 rad, inside ±145°; J3 3.14 → 3.0 rad, no near half turn
  from the fake's zero start); the arm L2 tests now publish a Gen3 robot description (`FakeRobotDescription`).
- **Why:** the old test values contradicted the WP1 limits and ADR-011, not the code.
- **Area:** Lartey; Rico (verification).
- **Merge:** `sd5.2-arm-layer`.

## Open: needs input
| Item | Needed from | Blocks |
|---|---|---|
| Arm base position x, y, height on the real robot (Assem39) | Gielen | `real.yaml` geometry; task_server refuses `target:=real` until set |
| `arm.state_validity_service`, `ik_service`, `fk_service`, `moveit_group`, `robot_description_topic` on R100-0135 | Lartey / Hof (robot) | `real.yaml` (MoveIt on the onboard computer, ADR-008) |
