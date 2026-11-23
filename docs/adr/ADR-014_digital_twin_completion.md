# ADR-014 — Digital Twin completion: path check interface, sim setup in Git, retired packages

**Status:** Proposed: implemented on the work branch `josh-work-2026-11-19`, accepted with the PR into main
(review by all owners). Date: 19 Nov 2026. Details and alternatives: `docs/DECISIONS_2026-11-19.md`.

## Context
The session of 19 Nov (`docs/goals/2026-11-19_digital_twin_goal.md`) finished the coordination software in the
Digital Twin. Three of its decisions change the architecture of `docs/SD5.1_architecture.md` or an earlier ADR,
so they are recorded here as well.

## Decision
1. **FR-6 path check and interface change (D-06, D-07).** `arm_interface` samples the joint path the
   controller drives (`core.joint_path.interpolate`, one sample per 0.05 rad) and checks each sample with
   MoveIt `check_state_validity`; a colliding sample refuses the goal. New field
   `MoveArm.Result.path_checked` (bool). Supersedes the open item "path check" of ADR-011 (which only
   defined the path); the architecture stays "one-point trajectory, our own 8 s timing".
2. **Sim setup in Git (D-11, D-15, D-16).** The Clearpath setup of the sim is
   `packages/centaurus_bringup/clearpath/sim/robot.yaml`, generated per user into
   `~/.ros/centaurus/clearpath_sim/` by `centaurus_sim.launch.py` (headless by default), which also starts
   `move_group` and bridges the Gazebo ground truth. Amends ADR-012 ("Sim application" used `~/clearpath/`).
3. **Retired packages (D-18).** `eps_bringup` (with Nav2, AMCL and the `cmd_vel_relay` that bypassed
   `twist_mux`, ADR-006), `eps_mirror`, `moveit_display_bridge`, `eps_kinova_connect.sh` and the root
   `config/robot.yaml` are removed. Closes the "retire" design rule of CLAUDE.md §5 and the relay warning of
   ADR-006.

## Consequences
- Every MoveArm caller can tell a checked from an unchecked path; without MoveIt the arm still moves
  (FR-6 is a Should) and says so.
- Sim runs are reproducible from a commit (FR-2, VR-1); `~/clearpath/` is no longer read.
- One sim launch only; Nav2 can come back later only behind `MotionBackend` (out of scope, V1.4 §6.3).

## Owners to review
Lartey (arm, Digital Twin), Hof (task_server consumes MoveArm; her VM workspace and `setup.sh`), Rico (FR-6 /
VR-1 evidence, SAFETY.md §8), Gielen (plate collision shapes, open).
