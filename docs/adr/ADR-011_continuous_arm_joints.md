# ADR-011 — Continuous arm joints across ±π (joint 3 rule)

- **Status:** accepted (18 Nov 2026, Lartey, arm owner). Hardware confirmation open (see "Open").
- **Requirements:** SR-6 (no arm motion may hit platform or plate), FR-6 (collision-free arm motion),
  FR-5, VR-1.
- **Evidence:** sim test 18 Nov 2026 (below); `joint_trajectory_controller` 4.42.1 (Jazzy,
  `libjoint_trajectory_controller.so`: "joint '%s' is of type continuous, use angle_wraparound");
  `kortex_description/arms/gen3/7dof/urdf/gen3_macro.xacro` and Clearpath
  `kinova_gen3_7dof.urdf.xacro` (joints 1, 3, 5, 7 `continuous` unless `use_external_cable`, default
  `false`); `kortex_driver/src/hardware_interface.cpp` (states wrapped to [−π, π], commands sent as
  0–360°); real arm 13 Nov (`docs/2026-11-13_kinova-docker-real-arm.md`, finding 4).

## Context

On 13 Nov the real arm stood at J3 = −3.1197 rad; Retract asks for +3.1416. The finding said that a
direct Retract "may turn J3 almost a full revolution" and set the rule "always Zero first, then
Retract". That was a precaution; a full turn was not observed. Two routes are possible for the rule:
a fixed detour through Zero, or a check in `arm_interface`.

## What the controller does (sim test, 18 Nov 2026)

Arm straight up (all joints 0), only J3 moved, 10 s per move, `/r100_0000` sim only:

| Move | Commanded | Reported J3 at the end | Distance travelled |
|---|---|---|---|
| 0 → +3.0 | +3.000 | +2.999 | 2.999 rad |
| +3.0 → −3.0 | −3.000 | **+3.283** | **0.284 rad** (short way across +π; the long way would be 6.0 rad) |
| → 0 | 0.000 | **+6.282** | 2.999 rad (physically 0, reached the short way) |

1. For a continuous joint the controller shifts the current position by multiples of 2π towards
   the **first** trajectory point: it always takes the short way. A full turn does not happen with a
   one-point trajectory.
2. Reported positions of continuous joints are **not** confined to [−π, π]: the sim accumulates
   (+6.282 for a physical 0), the Kortex driver wraps to [−π, π]. Sim and real differ here.
3. A path check that interpolates naively from the reported value to the goal checks the **wrong**
   path (+3.283 → 0 naively is 3.28 rad the other way).

## Decision

1. **No Zero detour.** `arm_interface` sends Retract (or any goal) directly. One trajectory point per
   `MoveArm` goal, as already designed; the controller wraps only towards the first point.
2. **Never compare raw angles of continuous joints.** Differences of joints 1, 3, 5, 7 are wrapped
   to (−π, π] (transport check, goal checks, logging). Continuous = both limits infinite
   (`core.limits` convention).
3. **Check the path the controller drives.** Any path or collision check samples
   `core.joint_path.interpolate()`: start → start + wrap(goal − start) for continuous joints, straight
   line for limited joints.
4. **Refuse a near half turn.** If a continuous joint would turn within `arm.half_turn_margin_rad`
   (proposal 0.1 rad) of π, the direction depends on noise; `arm_interface` refuses with the reason
   and the caller moves in two steps. Named poses must not need such a move from the transport
   posture.

Implemented as pure code: `centaurus_arm/core/joint_path.py` (L1 tests reproduce the sim values and
the real-arm Retract start), recipe step 2b in `arm_interface_node._execute_move_arm`.

## Alternatives considered

1. **Always Zero, then Retract.** Rejected as a software rule: it adds a second ≥ 8 s move to every
   transport, sweeps the arm through the straight-up pose (higher, more space needed when mounted),
   and does not help any other goal or the path check. Kept only in the manual CLI procedure of the
   standalone arm until the hardware check below is done.
2. **Unwrap joint states inside `arm_interface`** so that everything is in [−π, π]. Rejected: the
   controller works with the raw reported values, so our model of its path must too.

## Consequences

- `docs/2026-11-13_kinova-docker-real-arm.md`: finding 4 and the procedure updated.
- `arm.half_turn_margin_rad` in `common.yaml`, field in `ArmConfig`.
- The path check of `arm_interface` (FR-6, open) uses `joint_path.interpolate`.
- Sim restarts reset the accumulated J3; after this test the running sim reports J3 ≈ 6.28 (physically 0).

## Open

- **Hardware confirmation** (VR-1: sim done): on the real arm, from J3 ≈ −3.12, send Retract directly
  with ≥ 15 s while one person holds the e-stop; expect a J3 change of about 0.02 rad. Until then keep
  "Zero first" in the manual CLI procedure. Owner: Lartey, with the Kinova test (former 4.8).
- `use_external_cable: true` would make joints 1, 3, 5, 7 limited (±π range) and this ADR obsolete;
  check that neither route sets it.
