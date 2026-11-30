# Park-pose steps (lab runbook §8.1) in the Digital Twin — 30 Nov 2026

- **What:** the §8.1 steps sent one by one with `scripts/lab/park_steps.py --send ... --target sim`
  (branch `d7-park-pose-steps`) and as `MoveArm` joint goals; FR-6 path check **on** (sim:
  `arm.state_validity_service: /r100_0000/check_state_validity`), IK MoveIt.
- **Where:** cloud VM `centaurus-poc`, user melanie, `ROS_DOMAIN_ID=11`, `centaurus_sim.launch.py`
  (headless), packages of `main` `92c8fc2` (the branch changes only docs and `scripts/lab`).
  Launch log `~/sim_20261130_1201.log` on the cloud VM. Run 12:01–12:09 CET.
- **Requirements:** VR-1 (Digital Twin first), SR-6, FR-6, ADR-011.

## Result

| Step | Goal (deg, J1…J7) | Result | End effector (m, `arm_0_base_link`) |
|---|---|---|---|
| sim start → transport (named) | 0 −20 180 −144 0 −50 90 | **refused**: J3 0 → 180 is a half turn (ADR-011); done via J3 90 first, then SUCCEEDED | (0.134, 0.001, 0.338) |
| shutdown t1 | 90 −20 180 −144 0 −50 90 | SUCCEEDED | (0.001, −0.134, 0.338) |
| shutdown t2 | 179 −20 180 −144 0 −50 90 | SUCCEEDED | (−0.134, −0.004, 0.338) |
| shutdown park (mirror) | 179 83 180 −93.4 0 −92.4 90 | **refused**: "path sample 35/36 in collision: arm_0_bracelet_link-riser_link, arm_0_bracelet_link-top_link (FR-6)" | — |
| startup t2-back, t1-back | back to transport | SUCCEEDED, `in_transport_posture: true` | (0.134, 0.001, 0.338) |
| pre-park 95 % (see below) | 179 77.8 180 −95.9 0 −90.3 90 | SUCCEEDED (path check on) | — |
| pre-park → t2 → t1 → transport | | SUCCEEDED | — |

The end-effector positions match the 3D model of `park_steps.py --check` (and the lab values of transport).

## Park is a contact pose in the model

`check_state_validity` on the fold-down step (linear from t2 to mirror park), fraction of the step:

| Fraction | J2 / J4 / J6 (deg) | Valid | Contacts |
|---|---|---|---|
| 0.80 – 0.96 | 62.4 / −103.5 / −83.9 … 78.9 / −95.4 / −90.7 | yes | — |
| 0.97 | 79.9 / −94.9 / −91.1 | no | bracelet – top_link |
| 0.98 | 80.9 / −94.4 / −91.6 | no | bracelet, spherical_wrist_2 – riser_link, top_link |
| 1.00 (mirror park) | 83.0 / −93.4 / −92.4 | no | bracelet, spherical_wrist_1/2 – riser_link, top_link |
| technician park | −84.3 / 93.4 / 92.4 (J1 0) | no | bracelet, spherical_wrist_1/2 – chassis_link, riser_link, top_link |

This is what park is meant to be (the wrist resting on the plate), but it means:

1. **With the FR-6 path check on, `arm_interface` can neither reach nor leave park** (the start or end
   sample is in collision). The one-time exit from the technician form (`exit`, `tech_enter`) could
   therefore not be rehearsed in the sim.
2. **On R100-0135 the path check is off** (`state_validity_service: ''`), so the same steps would run
   there: robot and Digital Twin behave differently for park (VR-1).
3. Neither model contains the 25 mm plate, but the model's deck is at plate height. Heights above
   `base_link` (0.026 m above the floor):

   | Surface | Model (R100 URDF) | Real R100-0135 |
   |---|---|---|
   | top of `top_link` (deck mesh `top.stl`, z 0.274–0.280 m on a link at 0.015 m) | **0.295 m** | — |
   | top of `riser_link` (box 0.493 × 0.493 × 0.070 m on a link at 0.220 m) | 0.290 m | — |
   | Ridgeback top surface (measured 24 Nov, 0.294 m above the floor) | — | 0.268 m |
   | plate top = arm base (0.268 + 0.025) | `default_mount` **0.295 m** | **0.293 m** |

   The model's deck is about 2.7 cm higher than the real Ridgeback top, about the plate thickness, so
   its top lies within 2 mm of the real plate surface, at the arm base. The collision check therefore
   sees the surface the wrist would really touch. The deck mesh spans x ±0.466 m, y ±0.395 m, flat,
   so the sim arm mount at the centre (sim.yaml, D-14) instead of 0.215 m forward does not change
   the height of the contact.

Wrist height (joint axes above the arm base, 3D model): pre-park 95–96 % → wrist joint 5.3 cm, J7 4.4 cm,
flange 3.9 cm; mirror park → 2.2 / 2.0 / 1.9 cm.

## Options for the team (decision: Rico as safety owner, Hof, Lartey)

- **A. Software ends at pre-park** (95 %, collision-free in the model, path check on). The arm is a few
  cm above the plate; the last few cm to rest on the plate stay a manual / supported step, or the arm
  is powered off there with a pad. Leaving: pre-park is a valid start.
- **B. Allow contact only for the final fold** (a named exception in `arm_interface` for the park
  goal and its reverse, with the path check on everywhere else). Code change, needs review.
- **C. Keep the path check off for park on the real robot** (today's state): steps run, but nothing
  checks them; not consistent with VR-1.

The one-time exit from the technician form on 27–30 Nov needs a decision anyway: in the model its first
sample is in collision, so only option B or C can drive it through our software.
