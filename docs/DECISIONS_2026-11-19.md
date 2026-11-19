# Decisions of the Digital Twin session, 19 Nov 2026 (work branch `josh-work-2026-11-19`)

The session ran unattended (`docs/goals/2026-11-19_digital_twin_goal.md`). Every decision below is
**implemented on the work branch and accepted only with the PR work branch → main**, reviewed by
the owners named in "Area". Architecture-relevant decisions (D-06, D-07, D-11, D-15, D-16, D-18) are also
recorded in `docs/adr/ADR-014_digital_twin_completion.md` (status Proposed). Format: what was decided · alternatives · why · area · PR/merge.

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

## D-11 The sim's Clearpath setup is versioned in centaurus_bringup and generated per user (WP4)
- **Decided:** source `packages/centaurus_bringup/clearpath/sim/robot.yaml` (Git; it replaces the repository-root
  copy `config/robot.yaml` that `setup.sh` used to copy into `~/clearpath/`, removed in WP7); setup directory
  `~/.ros/centaurus/clearpath_sim/` generated by the Clearpath generators. `centaurus_sim.launch.py` copies the
  source there before every start; `ros2 run centaurus_bringup clearpath_setup --generate` does it by hand and
  checks the result. Generated files are not committed. `~/clearpath/` is no longer read and is refused as a target.
- **Alternatives:** keep editing `~/clearpath/` by hand (shared with Melanie, outside Git, no review); a top-level
  `clearpath/` directory (not installed, so launch files would need a repository path); committing the generated
  files (they depend on the installed Clearpath version and would drift).
- **Why:** FR-2 / VR-1 need the sim to run from exactly the committed setup: before, `config/robot.yaml` was
  copied once by `setup.sh` and `~/clearpath/` could drift from it unnoticed (and was regenerated by whoever
  launched last). Installed with the package, the launch finds the source without a repository path. One setup
  directory per user avoids two people regenerating the same files.
- **Area:** Lartey (Digital Twin), Hof (her account on the VM; the robot's own setup stays on the robot).
- **Merge:** `d4-sim-launch`.

## D-12 Named poses in Kinova's convention (J3 = π); sim sessions start with a two-step move (WP5)
- **Decided:** `transport` = Kinova Retract with J4 = −144° (`[0, −20, 180, −144, 0, −50, 90]` deg), `home` = Kinova
  Home (`[0, 15, 180, −130, 0, 55, 90]` deg); both inside the software limits, collision-free
  (`check_state_validity`) and driven in the sim (`test_arm_poses`). The sim arm starts at all zeros, so the first
  move to a named pose would turn J3 by π, which ADR-011 refuses; the scenario client then moves the turning joints
  half way first (`ScenarioClient.move_arm_two_steps`).
- **Alternatives:** poses with J3 = 0 (mirror images; collision-free too) — but the real arm starts in Retract with
  J3 = −3.12 rad (13 Nov), so every real session would start with the half-turn problem instead; letting
  `arm_interface` split half turns itself (hides a motion the operator did not ask for).
- **Why:** the poses must be what the real arm can reach from its start without surprises; the sim-only extra step
  is visible and logged.
- **Area:** Lartey (arm), Rico (VR-1 evidence, lab procedure: start the arm in Retract).
- **Merge:** `d4-sim-launch`.

## D-13 `arm.named_poses_verified` per target (sim true, real false) (WP5)
- **Decided:** the flag moved from `named_poses.yaml` (loaded last, so it overrode both targets) into `sim.yaml`
  (true, checked 19 Nov) and `real.yaml` (false until the lab check).
- **Why:** VR-1: verified in the Digital Twin does not mean verified on the mounted arm.
- **Area:** Lartey, Rico.
- **Merge:** `d4-sim-launch`.

## D-14 Sim geometry from TF and Gazebo; real geometry stays a refused placeholder (WP5)
- **Decided:** `splitter.arm_base_x_m`, `arm_base_y_m`, `ridgeback_top_height_m` moved from `common.yaml` into
  `sim.yaml` / `real.yaml`. Sim: x = y = 0 (TF `base_link → arm_0_base_link` = (0, 0, 0.295)),
  `ridgeback_top_height_m` = 0.0259 (Gazebo: `base_link` above the floor) + 0.295 − 0.025 = 0.296 m, so that
  top + `t_mount` is the arm base height of the model. Real: 0.0 (task_server refuses) until Assem39.
  `base.max_angular_speed_radps` stays 0.1 rad/s: with the arm on the rotation centre the extended tip moves
  0.1 × 0.902 = 0.09 m/s (SR-3); `config_schema` will name the lower value once the real offset is known.
- **Area:** Lartey, Gielen (real values), Hof (SR-3 rule).
- **Merge:** `d4-sim-launch`.

## D-15 Headless Gazebo is the default of the sim launch (WP4)
- **Decided:** `centaurus_sim.launch.py headless:=true` by default (Gazebo server only, `-s`); RViz shows both
  robots (FR-1). Verified 19 Nov: robot spawned after ~1 min, load ~5 on 4 vCPU (eps_sim with GUI and Nav2: 15).
- **Alternatives:** GUI by default (software rendering on the VM, no benefit for scenario runs).
- **Area:** Lartey; Rico (L3 runs).
- **Merge:** `d4-sim-launch`.

## D-16 Sim ground truth: the Gazebo pose publisher bridged to `/centaurus/sim/ground_truth` (WP4, WP6)
- **Decided:** `centaurus_sim.launch.py` bridges `/model/r100_0000/robot/pose` (gz `Pose_V`: model pose in the
  world, every link in the model frame) as `tf2_msgs/TFMessage`. The scenario client computes the world pose of
  `base_link` and of the end-effector point (`arm_0_bracelet_link` + the fixed transform from the robot
  description). Names in `sim.yaml` (`tests.ground_truth_topic`, `tests.ground_truth_model`).
- **Alternatives:** `gz model -m r100_0000/robot -p` per measurement (a subprocess per sample, slow, only the
  model pose); `/world/warehouse/dynamic_pose/info` (no arm links: they are not listed there).
- **Why:** one continuous source with base and arm, independent of odometry (O-4, CLAUDE.md §6).
- **Area:** Lartey (Digital Twin), Rico (VR-2 procedure in the sim).
- **Merge:** `d4-sim-launch`.

## D-17 `mount:=unattached` loads `config/real_unattached.yaml`; refused for the sim (WP4, ADR-008)
- **Decided:** `centaurus.launch.py` loads an overlay last: `real_unattached.yaml` (standalone Kortex names of
  13 Nov, unverified ones '' → start refused) for `mount:=unattached`, an empty `mount_attached.yaml` otherwise;
  `target:=sim mount:=unattached` stops the launch with a reason. New argument `nodes:=false` (RViz only).
- **Area:** Lartey, Hof (robot bringup).
- **Merge:** `d4-sim-launch`.

## D-18 eps_bringup, eps_mirror, moveit_display_bridge, eps_kinova_connect.sh and config/robot.yaml removed (WP7)
- **Decided:** removed in one PR after `centaurus_sim.launch.py` carried the WP6 scenario runs. What each provided
  and where it went: `eps_sim.launch.py` world/spawn/Clearpath includes → `centaurus_sim.launch.py` (same world
  and pose, as arguments); its Nav2, AMCL, map server, static `map → odom` and `cmd_vel_relay` → **dropped**
  (out of scope §6.3; the relay bypassed `twist_mux`, ADR-006). `eps_kinova.launch.py` (Kortex driver with
  `use_internal_bus_gripper_comm:=false` + `mirror_node`) → the driver command is documented in the README,
  `Dockerfile.kinova` and the draft Kinova start-up section of SAFETY.md; the mounted arm is started by the
  Clearpath robot bringup (ADR-008); the mirror is dropped (a MoveIt plan could move the real arm).
  `eps_kinova_connect.sh` (static IPs, firewall off, straight to arm power-up) → **dropped**; network per
  `docs/2026-11-19_kinova_on_ridgeback_network.md`. `moveit_display_bridge` → dropped (MoveIt is used for
  IK/FK/collision checks only). `config/robot.yaml` → `centaurus_bringup/clearpath/sim/robot.yaml` (D-11).
  `setup.sh`: step `clearpath_config` replaced by `clearpath_setup` (after the build), Nav2 and topic_tools no
  longer installed, `CLEARPATH_CONFIG` points to the generated setup. Symlinks and build/install directories of
  the three packages removed from `~/clearpath_ws` on this VM.
- **Alternatives:** keep `eps_bringup` as a fallback (two sim launches drifting apart; the unsafe relay and the
  real-arm launch stay one command away).
- **Area:** Lartey (Digital Twin), Hof (her `~/clearpath_ws` symlinks on the VM, setup.sh), Rico (SAFETY.md §8).
- **Merge:** `sd5.6-retire-eps-bringup`.

## D-19 No extra collision shapes for the Ridgeback links without collision geometry (WP8, FR-6)
- **Decided:** checked per link in the live robot description (19 Nov): side, front and rear covers, front/rear
  lights, axle, front/rear rockers, IMU links, `default_mount` and `base_link` (frames). Every one lies inside
  the collision envelope of `chassis_link` (`body-collision.stl`: x ±0.466, y ±0.395, z 0.004–0.276 m; the side
  covers reach y 0.397, 2 mm beyond) and below the `top_link` collision (z 0.274–0.28 m) and the riser box. The
  arm, mounted above the riser, touches chassis, top or riser first, which MoveIt checks. Nothing added.
- **Open for the real robot:** the mounting plate and any parts on it are not in the model at all; they need
  collision shapes once Jean's Assem39 values are in (see "Open: needs input").
- **Area:** Lartey (FR-6), Gielen (plate geometry).

## D-20 Cause of `Error parsing the limits ... {-2*pi}` (WP8)
- **Found:** `clearpath_manipulators_description/urdf/arm/kinova_gen3_7dof.urdf.xacro`
  (`ros-jazzy-clearpath-manipulators-description` 2.9.15, apt) writes `<param name="min">{-2*pi}</param>` (no `$`)
  for the position command interface of joints 1, 3, 5, 7. ros2_control skips these command-interface limits.
- **Effect:** none on CENTAURUS: those joints are continuous in the URDF anyway, J2/J4/J6 carry numeric limits
  (−2.41, −2.66, −2.23 rad), and our checks use the URDF joint limits and `arm.soft_joint_*_deg`. Not patched
  (it is an apt package outside the repository); to be reported to Clearpath.
- **Area:** Lartey.

## D-21 `.vscode/settings.json` removed and ignored; `Dockerfile.kinova` without the retired packages (WP8)
- **Decided:** the file held an absolute Mac path to `eps_bringup`; `.vscode/` is now in `.gitignore`.
  `Dockerfile.kinova` builds `kortex_bringup` only (no `moveit_msgs`, no eps packages). **Not built:** there is no
  Docker on the cloud VM; to be built once on a Mac before the next bench session.
- **Area:** Lartey.

## D-22 Draft Kinova start-up section in SAFETY.md (WP8)
- **Decided:** new §6.4 (marked DRAFT) with Retract/J4 = −146°, the software and Web App limits, half turns,
  the mandatory gripper flag, the Route B action name and "first move = transport". For Manuel's review; not part
  of the approved procedure until then.
- **Area:** Rico (owner of SAFETY.md), Lartey.

## D-23 Scenario scripts act as the operator and reset the robot between trials (WP6)
- **Decided:** `centaurus_tests/scenarios/client.py` (`ScenarioClient`) reads every name from the installed bringup
  YAML of the target, publishes the operator heartbeat (task_server stops without it, SR-5), and between two
  trials brings the robot back (arm to `transport`, base to the start pose with MoveBase); that is not part of
  the trial. Each `test_task` trial therefore starts at the same place, so the task frame (ADR-013, fixed at task
  start) is the same and the targets stay in the free area of the warehouse world.
- **Alternatives:** chain the tasks (the robot walks away 1 m per trial, into shelves and the standing person);
  a second "return" target per trial (a 180° turn at 0.1 rad/s per trial, and the return would be graded too).
- **Area:** Rico (scenario owner), Lartey.
- **Merge:** `sd5.6-scenarios`.

## D-24 VR-2 in the sim against the Gazebo pose of the flange; heading only for non-vertical axes (WP6)
- **Decided:** position error = distance between the target (task frame from the Gazebo `base_link` pose at the
  task start, ADR-013) and the Gazebo pose of `arm_0_bracelet_link` ∘ the fixed bracelet → end-effector transform
  of the URDF. Tool axis: angle to the XY plane and heading in it from the Gazebo flange orientation (in the sim
  Gazebo replaces the phone app of CLAUDE.md §6). For a target axis within 5° of vertical the heading is not
  defined and only the tilt counts. On the robot the script asks the operator for both measurements.
- **Area:** Rico (VR-2 procedure), Lartey.
- **Merge:** `sd5.6-scenarios`.

## D-25 test_parallel tests FR-1 together with SR-6 (WP6)
- **Decided:** per trial (a) an arm move that stays inside the transport tolerance (joint 7 + 0.03 rad) and a base
  goal at the same time → both must succeed; (b) arm to `home` and a base goal at the same time → the arm succeeds,
  the base must be refused or stopped with the SR-6 reason. All three nodes alive before and after. Verdict: 5 of 5.
- **Why:** the recipe asked for "two transport-safe poses" while the base drives; leaving the transport posture
  must stop the base (SR-6), so both cases are needed to test "different commands at the same time" without
  breaking SR-6.
- **Area:** Hof (FR-1), Rico (SR-6 evidence), Lartey.
- **Merge:** `sd5.6-scenarios`.

## D-26 test_cancel: stop measured from the statuses and checked against Gazebo; soak verdict = no crash (WP6)
- **Decided:** test_cancel cancels in BASE_MOVE (odd trials) and ARM_REACH (even), takes the first
  `BaseStatus`/`ArmStatus` with `moving` false after the cancel (≤ 1 s), checks in the sim that base and flange
  move < 5 mm/s one second after the cancel (Gazebo), STOP with `reset_required`, a new goal refused before
  `/centaurus/reset`, IDLE after it. test_soak (`--minutes 30`): verdict NFR-2 = no node crash (same PIDs) and no
  task stuck past its timeout; failed tasks are counted, not fatal; memory of the three nodes logged every minute.
  `ScenarioReport` takes the scenario's own criterion (VR-2 8/10, FR-1 5/5, NFR-2, gate) for the summary line.
- **Area:** Rico, Hof (NFR-2, FR-8), Lartey.
- **Merge:** `sd5.6-scenarios`.

## D-27 Sysid tools write their own CSV; step fit from the 5 % and 63 % crossings (WP6)
- **Decided:** `record_profiles` publishes S1/S2/S4 at 50 Hz on the twist_mux input, only while a fresh ArmStatus
  reports the transport posture (SR-6), refuses steps above the limits, ends with 1 s of explicit zeros (also on
  Ctrl-C), and samples command, raw odometry (`tests.raw_odom_topic`), EKF odometry and (sim) Gazebo into one CSV;
  a `ros2 bag record` line is printed for raw data. S2 steps are followed by their inverse so the base ends where
  it started. `analyse_steps` fits K, τ and T_d from the interpolated 5 % and 63 % crossings of a first-order model
  (the recipe's "5 % crossing = dead time" is biased by 0.05 τ). `gap_report` compares sim and real CSVs and S3
  drives.
- **Alternatives:** read rosbags in the analysis (needs rosbag2_py and a bag per run; the CSV is enough for S1/S2/S4).
- **Area:** Lartey (SD5.3), Hof (real Ridgeback runs).
- **Merge:** `sd5.6-scenarios`.

## D-28 MoveIt gate as a script (WP6)
- **Decided:** `ros2 run centaurus_tests moveit_gate --target sim --trials 40 --seed 7`: random collision-free joint
  states inside the software limits → MoveIt FK target → our `ComputeArmGoal` (the IK backend in use) → FK check
  (≤ 1 mm, ≤ 0.1°). Read-only. Names from the target YAML.
- **Area:** Lartey (FR-3, FR-6), Rico.
- **Merge:** `sd5.6-scenarios`.

## D-29 MoveIt IK: finer roll grid after the coarse one failed (WP6 finding, FR-3)
- **Found:** the gate script (D-28) solved 39 of 40 random reachable targets with 8 roll angles (45°): target 14
  (J2 = −119°, J6 = 109°) has collision-free solutions only in narrow roll bands, all between the 8 angles
  (checked with 72 angles: 8 solvable, none of them a multiple of 45°; other seeds did not help).
- **Decided:** `MoveItIkBackend` tries `arm.ik_fallback_roll_samples` = 36 further angles (10° grid, the coarse
  ones skipped) only after all coarse angles failed. Reachable targets cost the same as before; an unreachable
  target costs ≤ 36 more calls (fast NO_IK_SOLUTION answers). Gate after the change: 40 of 40 (target 14 in 0.55 s).
- **Alternatives:** 36 angles always (4.5× more calls for every task); more seeds (did not help).
- **Area:** Lartey (FR-3), Rico (gate evidence).
- **Merge:** `sd5.6-scenarios`.

## D-30 IK backends skip solutions that need a near half turn from the current joints (soak finding, ADR-011)
- **Found:** soak run 1 (19 Nov 16:35), task 6: the MoveIt IK returned a solution with joint 5 at π from the current
  value; `arm_interface` refused the reach (ADR-011) and the task FAILED although the target was reachable.
- **Decided:** `IkBackend.solution_problem` (software limits + half turn against the seed with
  `arm.half_turn_margin_rad`) is applied by both backends; such a solution is skipped and the next roll angle /
  start point is tried, like a solution outside the software limits (18 Nov). `arm_interface` sets the margin.
- **Area:** Lartey (FR-3, ADR-011).
- **Merge:** `sd5.6-scenarios`.

## D-31 `arm.status_rate_hz` 5 → 10 Hz (soak finding, SR-5 / SR-6)
- **Found:** soak run 1, after task 10: the base stopped with "ArmStatus stale: 0.52 s > 0.50 s" although the arm
  was fine — under sim load (load ~10, `/clock` at 325 Hz) one ArmStatus timer callback came ~0.3 s late.
- **Decided:** ArmStatus at 10 Hz, so a single late callback no longer exceeds `base.arm_status_timeout_s`. The
  safety values (0.3 s joint-state timeout, 0.5 s ArmStatus timeout, < 1 s stop chain) are unchanged.
- **Alternatives:** a longer `base.arm_status_timeout_s` (eats the SR-5 1 s budget).
- **Area:** Lartey (arm), Hof (SR-5 stop chain).
- **Merge:** `sd5.6-scenarios`.

## Finding: CPU load of our nodes in the sim (no decision needed)
- In the sim each of the three Python nodes uses 40–50 % of one CPU, mostly for `/clock` (~325 Hz with headless
  Gazebo) that every node with `use_sim_time` processes. Functionally harmless (all scenarios passed); on the
  robot there is no sim time. If the VM gets too slow, throttle the clock bridge or run the nodes in one
  process (component container) — not done.

## Open: needs input
| Item | Needed from | Blocks |
|---|---|---|
| Arm base position x, y, height on the real robot (Assem39) | Gielen | `real.yaml` geometry; task_server refuses `target:=real` until set |
| Collision shapes of the mounting plate and the parts on it (D-19) | Gielen | FR-6 on the real robot |
| Build `Dockerfile.kinova` once (no Docker on the VM, D-21) | Lartey (Mac) | bench sessions |
| `real_unattached.yaml`: `base_frame`, `robot_description_topic`, `tip_link` of the standalone arm | Lartey (bench) | `mount:=unattached` refused until set |
| `arm.state_validity_service`, `ik_service`, `fk_service`, `moveit_group`, `robot_description_topic` on R100-0135 | Lartey / Hof (robot) | `real.yaml` (MoveIt on the onboard computer, ADR-008) |
