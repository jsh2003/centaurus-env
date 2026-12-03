# Lab procedure — VR-2 coordinated task on the floor, mounted R100-0135 (SD7.7, M8)

- **Version:** draft of 3 Dec 2026 for the floor session before M8 (8 Dec 2026). Drafted 30 Nov as T7.7.a
  (define the coordinated task); gates and decisions updated with the sessions of 1 and 2 Dec.
- **Owner:** Manuel Rico (VR-1, VR-2, safety owner). Arm and base layers: Lartey; sequencer and session script:
  Hof.
- **WBS:** SD7.7 mounted system validation record (T7.7.a define, T7.7.b run, T7.7.c record).
- **Mode:** M4b, platform on the floor, arm mounted (`docs/SAFETY.md` v1.0, sections 3, 8.2, 10.2).
- **Length:** about 2.5 h on site for 10 trials (about 10 min per trial including the measurement).

## 1. Purpose and pass criterion

Ten trials of `ExecuteTask` on the mounted robot, on the floor. **The series passes when at least 8 of 10
trials meet VR-2** (Specification V1.4): the end-effector reference point (centre of the tool flange face) lies
inside a 10 cm sphere around the target, and the tool axis deviates at most 5° from the target axis, both in its
angle to the XY plane and in its angle to the YZ plane of the task frame.

- Forms: sheet B2 (VR-2 trial sheet) and sheet A (session sheet) of the *Requirements Verification Checklist*
  V0.1 (Lartey, 26 Nov), and Annex A of `docs/SAFETY.md`. This procedure fixes what those sheets leave open:
  targets, floor marks, how each column is measured.
- Script: `scripts/session/centaurus.sh run robot test task 10`, which runs
  `ros2 run centaurus_tests test_task --target real --trials 10`. On the robot `test_task` asks the operator,
  after each task, for the measured end-effector distance and the measured tool axis in the task frame.
- Not here: the blocks tests that must pass first (cancel, connection loss, G4; procedure of 1 Dec) and the
  30 min run (NFR-2).

## 2. Gates before the first floor trial

Every row is recorded in the session record before the first floor motion (`docs/SAFETY.md` §10.2).

| Gate | What | Status 3 Dec | Owner | Evidence / missing |
|---|---|---|---|---|
| SR-2 | Guidelines v1.0 approved | Partly | Rico | Approval reported 26 Nov; section 0 signatures missing (PR #78) |
| F11 | Kinova fault with no e-stop understood or ruled out (home ↔ transport and reach zone, 1 Dec ×2, 2 Dec ×1) | **Open, blocks** | Hof, Lartey | Web App fault list (driver stopped), battery under load; `docs/tests/2026-12-02_morning_part_record.md` |
| F1 | Arm success only after arrival (FR-5) | Open | Lartey | PR #76 (arrival check within 2°), merged and deployed |
| VR-1 | Same commit as the trials ran `test_task` 10/10 in the Digital Twin | Partly | Lartey, Rico | 10/10 on `47ce735` (`results/2026-12-01_sim_47ce735/`); re-run after #76; sim arm still on the platform centre (D-14) |
| Rest pose | Arm leaves and enters the rest pose without touching the plate | **Done** | Hof, Rico | `run robot rest` and `wake`, 1 and 2 Dec, every step arrived |
| G1 | VBAT stays on while each Ridgeback stop button is pressed | Partly | Rico | One press on 26 Nov; not measured per button |
| G2 | Rotation hard limit ±0.089 rad/s on R100-0135 | To verify | Hof | Applied 25 Nov in `robot.yaml`; software limits read back 2 Dec; controller read-back not recorded |
| G3 | Power from the battery after the SD7.3 checks | Partly | Rico, Gielen | Battery 24.3–24.5 V on 2 Dec; Anderson voltage record missing |
| G4 | Ridgeback stop during an arm motion stops the arm within 1 s, 10 of 10 (M4a) | Open | Rico | 26 Nov: one such stop faulted the Kinova (H1) |
| G5 | Cancel and connection-loss tests passed on blocks | Partly | Hof, Rico | Cancel 10/10 on 2 Dec; SR-5 R7a, R7b over 1 s, fix in PR #76, re-run |
| G6 | Operator heartbeat timeout fixed | Partly | Hof | 0.5 s kept (1 Dec procedure §2); gaps up to 0.75 s seen on 2 Dec |
| G7–G9 | Tipping analysis, bolt torque, cable strain relief and Kinova box fixed (MR-3, MR-4, MR-6) | Open | Gielen | Cable strain relief at the arm base also F9 |
| G10 | Zone, start pose and targets marked; plate geometry in the configuration | Partly | Rico, Lartey | `real.yaml` x 0.215 m, top 0.294 m; marks on the day (section 3) |

If F11 is not understood by the day, the floor series does not start; tell the supervisors that VR-2 on the
mounted robot is at risk (plan of 2 Dec).

## 3. Set-up

The task frame is fixed at each task start (ADR-013), and the return to the start stops only within the base's
internal 10 cm / 5° criterion. The frame is therefore **re-marked at the start of every trial** from where the
platform actually stands.

**Zone Z3** (`docs/SAFETY.md` §3): every point within 1.65 m of any position of `base_link` during the session.
With the targets below the base moves at most about 0.8 m forward and 0.3 m to the left, so the taped area is
about **4.1 × 3.6 m** around the start (estimate from the splitter rule, `CLAUDE.md` §5).

**People (at least 3).**

| Role | Task | Where |
|---|---|---|
| Operator | Types and reads each command aloud; enters the measured values | Outside Z3, laptop on a cable to the router |
| Checker | Confirms each command before Enter; fills sheet B2 | Outside Z3 |
| Safety person | Only the stops: a Ridgeback stop button and the Kinova box within reach | Rear corner on the Kinova-box side; walks beside the base while it drives |
| Measurer (can be the checker) | Floor marks and tape measurements | Enters Z3 only with the Ridgeback e-stop pressed and the arm still |

**Tools.** 5 m tape with mm marks; a self-levelling line laser with a vertical beam, or a plumb bob; masking tape
and a fine marker; a level for the plate; a phone compass (cross-check only); the evaluation sheet.

**Task-frame marks.** Two reference points on the chassis centre line, front and rear, at the same distance from
`base_link`, chosen once and taped on the chassis. At each trial start they are projected to the floor: marks F and
R. Origin O = midpoint of F and R (floor point below `base_link`); x from R to F, y to the left, z up.

## 4. Targets

The 10 targets of `test_task` (`packages/centaurus_tests/centaurus_tests/scenarios/test_task.py`), 10/10 in the
Digital Twin on 19 Nov and 1 Dec. All lie ahead and to the left of the start.

| # | Target x, y, z [m] | Tool axis | Angle to XY / YZ plane [°] | Est. base travel [m] | Est. base turn [°] |
|---|---|---|---|---|---|
| 1 | 1.20, 0.00, 0.60 | (0, 0, −1) | 90 / 0 | 0.48 | 0 |
| 2 | 1.20, 0.30, 0.50 | (0, 0, −1) | 90 / 0 | 0.52 | 14 |
| 3 | 1.00, 0.50, 0.70 | (0, 0, −1) | 90 / 0 | 0.40 | 27 |
| 4 | 1.40, 0.20, 0.40 | (0, 0, −1) | 90 / 0 | 0.70 | 8 |
| 5 | 1.30, 0.00, 0.80 | (1, 0, 0) | 0 / 90 | 0.59 | 0 |
| 6 | 1.10, 0.40, 0.60 | (0.94, 0.34, 0) | 0 / 70.1 | 0.46 | 20 |
| 7 | 1.50, 0.10, 0.55 | (0, 0, −1) | 90 / 0 | 0.79 | 4 |
| 8 | 1.00, 0.20, 0.45 | (0, 0, −1) | 90 / 0 | 0.30 | 11 |
| 9 | 1.20, 0.60, 0.65 | (0, 0, −1) | 90 / 0 | 0.63 | 27 |
| 10 | 1.30, 0.30, 0.75 | (0.71, 0, −0.71) | 45 / 45 | 0.62 | 13 |

Travel ≈ horizontal target distance − 0.715 m (stand-off 0.5 m plus arm axis 0.215 m forward of `base_link`);
turn = direction of the target. At 0.1 m/s and 0.089 rad/s the base needs at most about 8 s to drive and 5 s to
turn. If the lab cannot give the zone, repeat targets 1, 2, 5, 6 and 8 twice instead.

## 5. Procedure

Before trial 1:

1. Session sheet A and Annex A started; commit hash equal to the Digital Twin run (VR-1); gate table of section 2
   checked.
2. Before-session checks of `docs/SAFETY.md` §6.1, then `centaurus.sh start robot` (bringup wait, 0 % loss to the
   arm, both controllers active, e-stop check, reset).
3. `run robot wake` if the arm is in the rest pose; otherwise `run robot arm transport`.
4. `run robot test task 10` (typed `yes`).

Each trial:

1. **Mark.** Safety person presses the Ridgeback e-stop. The measurer projects the two chassis reference points to
   the floor (F, R, labelled with the trial number) and leaves Z3.
2. **Release.** E-stop released, reset button at the rear, `run robot reset`.
3. **Run.** The operator reads trial number and target aloud, the checker confirms. Task status shows
   ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE. The safety person walks beside the base at the rear corner.
4. **Freeze.** At DONE the script asks for the measured values. The safety person presses the Ridgeback e-stop;
   the arm keeps its power and holds the pose.
5. **Measure** (section 6): floor point P below the flange centre, height of the flange centre, end marks F′ and R′
   of the chassis reference points, tape distances from P, F′, R′ to F and R. Nobody puts a hand or the head under
   the arm.
6. **Evaluate.** The checker computes the deviations and fills the B2 row.
7. **Release again.** Measurer out of Z3; e-stop released, reset button, `run robot reset`.
8. **Continue.** The operator types the measured distance and tool axis into the script, which returns the arm to
   transport and the base to the start (`base_only` task, ADR-015).

**Pause between trials (decision 1).** `test_task` starts the next trial right after the return. Until a pause
is added for `--target real`, the safety person keeps the e-stop pressed from the end of the return until step 2 of
the next trial, and the task frame of that trial is fixed at the release (step 2), not before.

After trial 10: `run robot rest`, Ridgeback e-stop, `stop robot`, after-session checks of §6.3, sheet A and
Annex A completed, `results/<date>/test_task/` committed with the record (T7.7.c).

## 6. Measurement and evaluation

Every floor point is located by two tape distances to F and R, so no right angle has to be laid out. Expected
uncertainty: about 1 cm in position and 1° in the tool axis.

**Position.** With F = (a, 0) and R = (−a, 0) in the task frame (2a = spacing of the reference points) and a floor
point Q at distances d_F and d_R:

```math
x_Q = \frac{d_R^2 - d_F^2}{4a}, \qquad y_Q = \pm\sqrt{d_F^2 - (x_Q - a)^2}
```

y is positive when Q lies left of the line from R to F. The reached point is (x_P, y_P, h), with h the height of
the flange centre, and

```math
\Delta_{pos} = \sqrt{(x_P - x_T)^2 + (y_P - y_T)^2 + (h - z_T)^2}
```

**Tool axis.** Tilt t (angle to the horizontal) and heading h_arm relative to the arm base x axis come from forward
kinematics of the measured joints. The base heading change ψ comes from F′ and R′, located like Q:

```math
\psi = \operatorname{atan2}(y_{F'} - y_{R'},\ x_{F'} - x_{R'}), \qquad
\mathbf{a} = (\cos t \cos(\psi + h_{arm}),\ \cos t \sin(\psi + h_{arm}),\ \sin t)
```

```math
\angle XY = \arcsin|a_z|, \qquad \angle YZ = \arcsin|a_x|
```

Sheet B2 gets Δ∠XY and Δ∠YZ as the absolute differences to the target values of section 4. The script gets
Δpos and the vector **a** ("x y z") and checks tilt and heading, the team's reading of 18 Nov
(`docs/specification/README.md`, row 4). Both are recorded; each plane-angle deviation is at most the angle between
the two axes, so they cannot disagree by more than the measurement error.

| Source | Size | Effect |
|---|---|---|
| Tape reading | ±3 mm per distance | x, y of each mark |
| Projection to the floor (laser or plumb) | ±5 mm per point | x, y of P, F′, R′ |
| Height tape, from the side | ±5 mm | z of P |
| Combined position | about ±1 cm | against the 10 cm sphere |
| Base heading from F′, R′ (0.8 m apart) | about ±0.5° | heading of the axis |
| Plate or floor not level | read once with a level (proposal ±0.5°) | tilt of the axis |
| Combined tool axis | about ±1° | against the 5° limit |

The phone compass only cross-checks ψ: steel and motors near the platform can bend its reading by several degrees.

## 7. Stop rules

`docs/SAFETY.md` applies in full. The Ridgeback e-stop is the first stop for every hazard; the Kinova e-stop only if
the arm keeps moving (no brakes: never cut the arm power while it is away from a supported pose).

Press the Ridgeback e-stop at once when a person or object enters Z3 during a task; a robot moves in a way the step
does not explain or visibly faster than the limits; the arm approaches the platform, the plate or a cable; the task
status stops updating for more than about 1 s; or anyone calls stop.

After any stop (SR-4): nobody enters Z3 until the robot stands still and the cause is named and written on sheet A;
check the Kinova LED (F11, H1); release, reset button, `run robot reset`, base status flags false; restart the trial
from step 1.

**End the series** (not only the trial) when the Kinova faults (F11 or H1), the same software stop happens twice,
any motion cannot be explained, or the battery falls below 24.0 V. Trials already done stay valid.

## 8. Open decisions

| # | Decision | Proposal | Owner |
|---|---|---|---|
| 1 | Pause before each trial in `test_task --target real` | One prompt before every trial ("marks set, zone clear? [y/N]"); code change with a test | Rico, review Lartey |
| 2 | Lab space for Z3 (about 4.1 × 3.6 m) | Tape the zone once before the session; else shorten the longest targets and record it | Gielen, Rico |
| 3 | F and R bracket `base_link` | Check once that their midpoint lies below the rotation centre (drawing, then tape) | Rico |
| 4 | Measuring next to the holding arm | Only with the task DONE and the e-stop pressed, from outside the arm's swept volume; a safety-owner rule under v1.0 | Rico |
| 5 | Heading from F′, R′ instead of the phone compass of `CLAUDE.md` §6; plane angles recorded beside tilt and heading | Use the marks, keep the compass as a cross-check; update `CLAUDE.md` §6 after the decision | Rico, Lartey |
| 6 | Counting a trial stopped for safety | Failed, unless the cause was outside the robot (person in Z3); then repeated and both recorded | Rico, team |
| 7 | FK values at DONE | Confirm which log line gives tilt and heading of the tool axis relative to the arm base | Lartey |
| 8 | SR-2.2 dates | First combined motion on blocks 25 Nov, approval reported 26 Nov: state in the record which rules applied that day | Rico |

## Sources

- `packages/centaurus_tests/centaurus_tests/scenarios/test_task.py`, `client.py`; `scripts/session/README.md`,
  `robot_mode.sh` (`run robot test`); `packages/centaurus_bringup/config/common.yaml`, `real.yaml`.
- `docs/SAFETY.md` v1.0; `docs/2026-12-01_lab_procedure_requirements_closure.md`;
  `docs/2026-12-02_lab_log_requirements_closure.md`; `docs/tests/2026-12-01_mounted_on_blocks_session_summary.md`;
  `docs/tests/2026-12-02_morning_part_record.md`; `results/2026-12-01_sim_47ce735/`.
- Specification V1.4 (16 Nov 2026): §5 VR-2, SR-3, SR-4; §11.2 M8. `CLAUDE.md` §3, §5, §6.
- Requirements Verification Checklist V0.1 (Lartey, 26 Nov 2026): Appendix A, Appendix B2.
