# PR text: `josh-work-2026-11-19` → `main`

Title: **D5/D6: coordination software complete in the Digital Twin (SD5.2, SD5.3, SD5.6, VR-1, VR-2)**

---

## Summary

One unattended session (goal: `docs/goals/2026-11-19_digital_twin_goal.md`) finished the coordination
software in the Digital Twin. Every stub of `centaurus_base`, `centaurus_arm` and `centaurus_tests` is
implemented (only the four Nav2 placeholders remain, out of scope), the sim starts from
`centaurus_bringup` without Nav2, and the coordinated task passes in the sim against the Gazebo pose.
`eps_bringup`, `eps_mirror` and `moveit_display_bridge` are removed. Every decision is in
`docs/DECISIONS_2026-11-19.md` (D-01 … D-31) with the owner it touches; each owner below approves
their part. The architecture-relevant ones (path check + `MoveArm.Result.path_checked`, sim setup in Git,
retired packages) are also in `docs/adr/ADR-014_digital_twin_completion.md` (Proposed, accepted with this PR).
Nothing here was run on a robot.

Merged into the work branch (each a branch + `--no-ff` merge; no PR tool was available in the session):
`sd5.2-soft-joint-limits` (WP1) · `sd5.3-base-layer` (WP2) · `sd5.2-arm-layer` (WP3) ·
`d4-sim-launch` (WP4, WP5) · `sd5.6-scenarios` (WP6) · `sd5.6-retire-eps-bringup` (WP7, WP8) ·
`d5-adr014-digital-twin` (ADR-014).

## Results in the Digital Twin (`results/2026-11-19/`)

| Scenario | Criterion | Result |
|---|---|---|
| `test_arm_poses` | ≥ 8/10 (VR-2) | 10/10, every path collision-checked, 5 s request refused (SR-3) |
| `test_base_goals` | ≥ 8/10, 10 cm / 5° | 10/10 (30 goals) |
| `test_task` | ≥ 8/10 inside 10 cm and 5°, Gazebo pose (VR-2, O-4) | **10/10**, max 1.5 cm, ≤ 0.49° |
| `test_cancel` | both stopped ≤ 1 s, reset required (FR-8, SR-4) | 10/10, 0.12–0.24 s |
| `test_parallel` | 5/5 (FR-1 with SR-6) | 5/5 |
| `test_soak` | 30 min, no crash (NFR-2) | 30.3 min, 39/39 tasks, memory flat (first run failed → D-30, D-31) |
| `moveit_gate` | 40 random reachable targets | 40/40 (after D-29) |
| sysid S1/S2 (sim) | reference for the real runs | gain 1.0, τ 0.01–0.07 s, dead time 0.06–0.10 s |

`colcon build` + `colcon test` of all six packages (clean rebuild): **412 tests, 0 failures, 0 skipped**; no
`xfail` left; the only stubs are the four `Nav2Backend` placeholders.

## Changes to `centaurus_interfaces` (all owners)

- [ ] `MoveArm.Result.path_checked` (bool, new): the joint path was checked collision-free with MoveIt
      before the move (D-06). No other interface changed.

## Review checklist — Melanie Hof (FR-1, FR-2, FR-7, FR-8, SR-3, SR-5, NFR-2, NFR-3)

- [ ] `config_schema`: software joint limits checked (D-01); `base.control_rate_hz >= 20` is a hard limit (D-02).
- [ ] `task_server` passes `arm.soft_joint_*_deg` to the validation (`LIST_PARAMETERS`, D-01).
- [ ] Base commands at 25 Hz, explicit zero burst on every stop, silent while idle (D-02, D-03) — matters for
      `twist_mux` on R100-0135.
- [ ] MoveBase waits ≤ 0.5 s for fresh inputs before refusing (D-04).
- [ ] ArmStatus now at 10 Hz; the SR-5 stop chain values are unchanged (D-31).
- [ ] Clearpath sim setup in Git and generated per user into `~/.ros/centaurus/clearpath_sim/`; your account on
      the VM: `ros2 run centaurus_bringup clearpath_setup --generate` (D-11); `~/clearpath/` is no longer read.
- [ ] `setup.sh`: `clearpath_setup` step, no Nav2 / topic_tools, `CLEARPATH_CONFIG` moved (D-18).
- [ ] `test_parallel` design (FR-1 together with SR-6, D-25); `test_soak` verdict = no crash (D-26).
- [ ] Sysid tools (D-27): run S1/S2/S4 on the lifted R100-0135 with `record_profiles --target real`.
- [ ] `eps_bringup` symlinks: remove `~/clearpath_ws/src/eps_*` and `moveit_display_bridge` in your workspace too.

## Review checklist — Manuel Rico (SR-1, SR-2, SR-4, VR-1, VR-2, DR-1, DR-3)

- [ ] SAFETY.md §6.4 **draft** Kinova start-up (D-22) and the updated §8 (removed packages, D-18).
- [ ] VR-2 in the sim against the Gazebo flange pose, heading only for non-vertical axes (D-24); on the robot the
      scripts ask for the external measurement.
- [ ] Scenario design: robot returned to the start between trials (D-23); `test_cancel` measurement (D-26).
- [ ] Named poses verified per target (sim true, real false, D-13); transport flag only from verified poses (D-09).
- [ ] Test fixes that contradicted V1.4 / ADR-011 / the WP1 limits (D-05, D-10).
- [ ] MoveIt gate script and the IK fallback grid (D-28, D-29).
- [ ] Still open with Josh at the end of the project: branches `sd5.3-lidar-proximity-guard` and
      `sd5.6-go-to-station` (not touched).

## Review checklist — Jean Gielen (MR-1 … MR-6)

- [ ] `real.yaml` keeps the arm geometry as 0.0 placeholders (start refused) until your Assem39 values
      (arm base x, y, Ridgeback top height, mount yaw) — see the request sent on 19 Nov (D-14).
- [ ] The plate and the parts on it are not in the robot model: collision shapes needed from your values (D-19).
- [ ] Sim geometry (arm base on the base centre, 0.321 m above the floor) is the sim's, not the robot's (D-14).

## Review checklist — Joshua Lartey (FR-3, FR-4, FR-5, FR-6, SR-6, NFR-1, DR-2)

- [ ] Software joint limits J2 ±120°, J4 ±145°, J6 ±120° (D-01); `transport` = Retract with J4 = −144° (D-12).
- [ ] Base layer (D-02 … D-05), arm layer (D-06 … D-10), numeric IK on the URDF chain (D-08), IK fallback (D-29),
      half-turn solutions skipped (D-30), ArmStatus at 10 Hz (D-31).
- [ ] FR-6 path check with `check_state_validity` (D-07); no extra collision shapes needed for the Ridgeback (D-19).
- [ ] `centaurus_sim.launch.py` (D-11, D-15 … D-17); `eps_*` removed (D-18); `{-2*pi}` cause (D-20); Dockerfile
      not built (D-21).

## Open: needs input (from DECISIONS)

Arm geometry and plate collision shapes (Gielen); MoveIt, description and validity service names on R100-0135,
`base.cmd_frame_id` (Lartey / Hof, on the robot); standalone-arm frames for `mount:=unattached`; build
`Dockerfile.kinova` once on a Mac.

🤖 Generated with [Claude Code](https://claude.com/claude-code)
