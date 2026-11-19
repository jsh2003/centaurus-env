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

## Open: needs input
| Item | Needed from | Blocks |
|---|---|---|
| Arm base position x, y, height on the real robot (Assem39) | Gielen | `real.yaml` geometry; task_server refuses `target:=real` until set |
