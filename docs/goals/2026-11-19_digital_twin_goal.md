# Session goal: CENTAURUS coordination software in the Digital Twin (19 Nov 2026)

Finish the CENTAURUS coordination software in the Digital Twin: implement every remaining stub of
centaurus_base, centaurus_arm and centaurus_tests, start the sim from centaurus_bringup without Nav2,
and pass the coordinated task in the sim — all on a session work branch, never on main.

This file is the full task description for an unattended `/goal` session. The session is finished when
the "Definition of done" at the end holds.

## Who you work for and how to report
- Owner: Joshua Lartey (software owner, arm/base/Digital Twin). Talk to him in German; code, comments,
  commits, PRs and docs in English (DR-2).
- Read CLAUDE.md first and follow it (hard rules §2, design rules §5, TDD §7). It is up to date:
  Specification V1.4 is binding since 18 Nov (docs/specification/). Where CLAUDE.md says "ask the
  user", the section "How to decide" below is the answer for this session.

## How to decide
This runs unattended (/goal); nobody answers during the session. The team's consent comes once, at the
end: Josh opens the PR work branch → main, every team member reviews the parts they own, and their
approval is the agreement that it may ship. Nothing on the work branch is final before that review. So
you need nobody's consent during the session, and there is no reason to pick a weaker solution "to be
safe": a cautious half-solution only costs the team a second round.

- When a question comes up (design, parameter value, tool, where code belongs), choose the option you
  would recommend to the team as the best solution for the requirement and implement it completely.
  Not the smallest change, not a placeholder, not two variants behind a switch.
- This also holds for code and documents owned by other team members (Melanie: task_server,
  config_schema, sequencer, SR-3/SR-5; Manuel: test procedures, verification and safety documents) and
  for the "frozen" interfaces in centaurus_interfaces. If the best solution changes them, change them,
  with tests. The final PR into main is the "PR reviewed by all owners" that CLAUDE.md §5 asks for.
- Record every decision the team has to see in docs/DECISIONS_<date>.md, one entry each: what was
  decided, the alternatives, why this one, whose area it touches (Lartey / Hof / Rico / Gielen), the
  PR. A decision that changes the architecture or an earlier ADR also gets an ADR with status
  "Proposed: implemented on the work branch, accepted with the PR into main".
- The "ask" rules of CLAUDE.md are answered as follows: starting the simulation is allowed (see
  below); adding, renaming or removing a package and scope questions inside Specification V1.4 are
  yours to decide and to record in DECISIONS.
- The only thing you do not decide is a fact that does not exist on this VM (a measurement on the
  robot, Jean's Assem39 values, a Kortex Web App setting, a real-robot ROS name). Do not guess it.
  Build everything around it so that only the value is missing, list it under "Open: needs input" in
  the same file, and continue with the next task.

## Fixed boundaries
These are not caution. They are what a review at the end cannot undo, or what the team cannot decide
alone.
- No robot, no lab network (the VM cannot reach it anyway). Never run `eps_kinova.launch.py` or
  `scripts/eps_kinova_connect.sh`. Nothing may command real hardware. config/real.yaml gets no
  unverified value (empty + TODO VERIFY, start refused).
- Specification V1.4 and the safety limits (base ≤ 0.1 m/s, arm ≥ 8 s, refuse instead of clip,
  SR-4/SR-5/SR-6) are agreed with the supervisors; the team's review cannot change them. Implement them
  as written. If you think a requirement is wrong, implement it anyway and note it in DECISIONS.
- Never make a test pass by loosening a threshold, skipping it or re-adding xfail: find the cause. If
  a test itself contradicts V1.4 or an ADR, fix the test and record it in DECISIONS.
- Never push to or merge into `main`, never force-push, never rewrite pushed history.
- Do not touch the branches `sd5.3-lidar-proximity-guard`, `sd5.6-go-to-station` (to be judged with
  Manuel at the end, not in this session), `Jean_workbranch`, `sd5.1-adr008-safety-review`, or their
  content.
- Do not edit `~/clearpath/` in place (Melanie works with the same files, and they are outside Git, so
  no review covers a change there) and do not edit `~/clearpath_ws_handover`. See "Clearpath setup"
  for how to change the setup instead.
- No `apt` installs, no pip installs into the system Python.
- Do not invent ROS names: verify with `ros2 topic/action/service list` in the sim or read the code.

## Clearpath setup (allowed by Josh, 19 Nov)
If the best solution needs a Clearpath setup that differs from `~/clearpath/` (robot.yaml, generated
files, collision shapes, mount), do not change `~/clearpath/`. Keep our version of the setup **in the
repository** (a directory of centaurus_bringup or a top-level `clearpath/` directory; decide and record
it) and start the sim and MoveIt from it (the Clearpath launches take `setup_path`; verify). Commit
only the source files (robot.yaml and what we write by hand), not what the Clearpath generators
produce, unless a generated file has to be patched; then say which and why.

The team must be able to get the same setup. Deliver all of the following:
- a script or documented commands that turn a fresh checkout into a working setup directory on
  another machine (copy or symlink, generator call, expected result), written for Melanie's account on
  this VM and for a team laptop;
- a section in the centaurus_bringup README with these steps and the difference to the old
  `~/clearpath/` (what changed and why);
- a paragraph in the final report, in German, that Josh can forward to the team as it is: what
  changed in the Clearpath setup, how to get it after pulling, how to check it worked, and whether
  `~/clearpath/` may still be used.

## Progress file and resuming
The session may be interrupted (usage limit, restart, a new session). Keep
`docs/goals/2026-11-19_progress.md` on the work branch up to date and commit it with every merge into
the work branch: work packages done (with PR), the one in progress (branch, what is left), sim
state, test numbers so far. When you start, first check whether the work branch
`josh-work-2026-11-19` already exists on origin; if it does, do not create it again: switch to it,
read the progress file and DECISIONS, and continue where the work stopped. Long waits (sim start,
test_soak) cost time, not tokens: use them, do not poll at short intervals.

## Simulation
You may start, restart and stop the simulation whenever you need it, one instance at a time (the VM
has 4 vCPU / 7.6 GiB). Moving the sim robot and arm is allowed. Shut it down cleanly (SIGINT, then
check `ps` for leftover `gz sim` processes). Stop the sim base with explicit zero commands: it does
not stop when commands simply cease (ADR-012).

## Branch workflow (decided by Josh)
1. `git fetch origin && git switch -c josh-work-<YYYY-MM-DD> origin/main` (today's date) and push it.
   Treat this branch as your "main" for the whole session. Commit this goal file to the work branch
   with the first PR so the team can read what the session was asked to do.
2. For each work package: branch from the work branch (e.g. `sd5.3-base-core`), commit, push, open a PR
   **into the work branch** (not into main), and merge it yourself once `colcon build` + the package
   tests + linters are green. If no GitHub PR tool is available, merge locally with
   `git merge --no-ff` into the work branch and push. Commit/PR names: `SDx.y: what (requirement)`.
3. At the end Josh opens the PR work branch → main himself, with review by the team.
4. Commit messages end with the Co-Authored-By line from the system reminder; PR bodies with the
   Claude Code footer.

## Read before coding
CLAUDE.md · docs/SD5.1_architecture.md · docs/specification/README.md · ADR-006 … ADR-013 in
docs/adr/ (esp. ADR-008 Route B, ADR-011 continuous joints, ADR-012 incl. "Sim application",
ADR-013 goal convention) · docs/2026-11-17_moveit_gate.md · docs/2026-11-19_kinova_on_ridgeback_network.md
· the `# TODO(SDx.y)` recipes in every stub (they describe what each function has to do) · the xfail
tests (they are the acceptance criteria; remove the marker when a stub is implemented).
The recipes and tests were written before the implementation. Where a recipe turns out to be worse
than what you now know, implement the better solution, adapt the test and record it in DECISIONS.

## Work packages, in this order (the order is also the priority)

### WP1 — Joint limits from the Kortex Web App (SD5.2, SR-3; decided by Josh 19 Nov)
Replace the "description limits minus arm.joint_limit_margin_rad" rule by explicit software limits:
- J2 ±120°, J4 **±145°** (the Web App shows ±148°; Josh chose 145), J6 ±120°; J1, J3, J5, J7
  continuous (no limit). Put them in common.yaml as degrees (e.g. `arm.soft_joint_lower_deg` /
  `arm.soft_joint_upper_deg`, `.inf` for continuous joints); remove `arm.joint_limit_margin_rad`.
- At start (and whenever the robot description arrives) refuse unless every software limit lies inside
  the robot-description limits (core.urdf_limits; Clearpath URDF: J2 ±2.41, J4 ±2.66, J6 ±2.23 rad).
- Keep the start-state rule: a start between the software and the description limit may move back
  inside; outside the description limit → refuse ("move the arm back in the Web App first").
- MoveIt IK solutions outside the software limits are skipped (IkBackend.set_joint_limits).
- Note: Kinova's Retract has J4 = −146.0° and is therefore outside ±145°; the named poses must respect
  the software limits (see WP5). Update core/limits.py, tests, config_schema, CLAUDE.md (J4
  paragraph), docs/SD5.1_architecture.md, README.

### WP2 — centaurus_base (SD5.3): all 38 stubs (not the 4 Nav2Backend placeholders)
core/geometry, core/limits, core/controller, core/goal_check, core/watchdog, pose_source,
motion_backend (CmdVelBackend), base_interface_node. Must hold:
- Refuse (never clip) translation > 0.1 m/s (norm) and yaw rate > base.max_angular_speed_radps;
  translation and rotation limits are separate (V1.4 SR-3, decided 18 Nov).
- SR-6 interlock via core.arm_interlock (fresh ArmStatus in transport posture, base.arm_status_timeout_s).
- Latching watchdog (heartbeat, odometry age, e-stop, link); the SR-5 operator heartbeat is in
  task_server already (#44).
- Base time limit computed only here (ADR-007); MoveBase result carries the MEASURED stop pose (FR-4:
  no separate acceptance tolerance; 10 cm / 5° is the internal stop criterion).
- Commands at ≥ 20 Hz (controller reference_timeout 0.1 s) with a margin (e.g. 25–50 Hz); keep the
  SR-5 stop chain check in config_schema satisfied; stamp commands with the node clock (use_sim_time
  in the sim).
- **Every stop sends explicit zero velocity** (cancel, abort, watchdog, shutdown).
L1 and L2 tests green, xfail markers removed, README updated.

### WP3 — centaurus_arm (SD5.2): remaining stubs and the node
core/named_poses, core/transport_check, NumericIkBackend (incl. end_effector_pose), arm_interface_node:
config (incl. ik_roll_samples, ik_timeout_s, fk_service, robot_description_topic, joint_state_timeout_s,
half_turn_margin_rad, the WP1 limits), robot-description subscription (RELIABLE + TRANSIENT_LOCAL),
joint states (arm joints may arrive in separate messages from wheel joints: use only messages with all
7 arm joints), ArmStatus silent on stale joint states (core.link_check, SR-5), MoveArm with duration
≥ 8 s, limits (core.limits.check_move_limits), half-turn refusal and the controller path
(core.joint_path, ADR-011), one trajectory point per goal, success only after the controller confirms
(FR-5), end_effector_pose in the result via FK (#38), ComputeArmGoal via the IK backend.
Path collision check (FR-6): sample core.joint_path.interpolate between start and goal and check each
sample with MoveIt `check_state_validity`; refuse with the colliding links. Without a running MoveIt
the node still works (numeric backend) and states in the result that the path was not checked.
L1 and L2 tests green, xfail markers removed.

### WP4 — Simulation start in centaurus_bringup (D4, FR-2, FR-6)
A launch in centaurus_bringup that starts the Clearpath Gazebo sim WITHOUT Nav2/AMCL and WITHOUT the
`cmd_vel_relay` of eps_bringup, plus `move_group` via `clearpath_manipulators/moveit.launch.py
setup_path:=<setup> use_sim_time:=true` (the Clearpath `moveit.enable` flag has no effect in the sim,
ADR-012/gate record), plus our three nodes with `target:=sim`. The setup path is a launch argument;
see "Clearpath setup" for which directory it points to. Implement `mount:=attached|unattached` as in
ADR-008 and a minimal RViz config (both robots, fixed frame `odom`, namespaced TF). Find out whether
Gazebo runs headless on the VM (needed for L3), make headless the default for the scenario runs if it
does, and record the result.

### WP5 — Sim values: geometry and named poses (VR-1)
- Geometry: move the `splitter.*` geometry that differs between sim and robot (arm base x/y, arm base
  height / Ridgeback top height) from common.yaml into sim.yaml / real.yaml. Fill sim.yaml from the sim
  model (TF base_link → arm_0_base_link, verify with `ros2 run tf2_ros tf2_echo` in the sim). real.yaml
  keeps the 0.0 placeholders (task_server refuses to start) until Jean sends the Assem39 values.
  Then check the SR-3 rotation rule (config_schema) with the real arm offset in the sim values and set
  base.max_angular_speed_radps accordingly.
- Named poses: choose `transport` and `home` inside the WP1 software limits (|J4| ≤ 145°; e.g. a
  Retract-like pose with J4 = −144°), check them collision-free with MoveIt and by moving the sim arm
  (≥ 8 s per move), make the verified flag per target (sim verified, real not verified), and document
  the poses with the reason.
- Tune the splitter values (stand-off d, approach direction) in the sim until test_task passes
  reliably; the 0.5 m start value is a proposal, not a decision.

### WP6 — centaurus_tests (19 stubs) and the Digital Twin runs (VR-1, VR-2, O-4)
- report.py (ScenarioReport, CSV + Markdown, pass_rate, meets_vr2): VR-2 position = 10 cm sphere
  around the target; in the sim measured against the Gazebo pose (O-4: ground truth from Gazebo, e.g.
  `gz model -m r100_0000/robot -p` or a bridged pose topic; verify what exists and use the more
  reliable one), never from odometry. Tool axis: per CLAUDE.md §6 (tilt from FK; heading = measured
  base heading change + arm-relative heading; in the sim the Gazebo heading replaces the phone app).
- Scenario scripts test_arm_poses, test_base_goals, test_task, test_cancel, test_parallel, test_soak
  and sysid scripts (record_profiles, analyse_steps, gap_report). Write results to results/<date>/
  like results/test3/.
- Run in the sim: test_arm_poses ≥ 10 trials (≥ 80 %), test_base_goals, **test_task 10 trials with
  ≥ 8 inside the 10 cm sphere (Gazebo pose)**, test_cancel (both robots stop ≤ 1 s, nothing moves
  without reset), test_parallel (FR-1, 5×), and at the end test_soak 30 min (NFR-2). If a run fails,
  find and fix the cause in the software (also in task_server or the splitter) and run it again; a
  failed run stays in results/ with a note. Record the sim S1/S2 sysid profiles after the scenario
  runs (real profiles are a lab task).
- Turn the MoveIt gate probe into a reusable script with names from the target YAML (t-gate).

### WP7 — Retire eps_bringup (allowed by Josh, 19 Nov)
Only after the new launch of WP4 has carried the WP6 scenario runs: remove the package `eps_bringup`
in its own PR. Before removing it, check that nothing it provided is lost (launch arguments, world,
config files, scripts the team still uses; the Kinova launch and connect script are never run, but
say in DECISIONS whether their content moves somewhere or goes). Remove its symlink from
`~/clearpath_ws/src` and its build/install directories, rebuild, and update every reference
(CLAUDE.md §4/§5/§8, READMEs, Dockerfiles, CI, docs). `eps_mirror` and `moveit_display_bridge` are
already retired by decision; remove them in the same PR if nothing else needs them. Describe in the
README how the new launch replaces the old one (old command → new command).

### WP8 — Small items
- `.vscode/settings.json` (absolute Mac path): remove it from the repo and ignore it.
- `Dockerfile.kinova` without eps_bringup / eps_mirror. Build it if Docker is available; otherwise
  state in the report that it is untested.
- Find the cause of the ros2_control message `Error parsing the limits ... {-2*pi}` and document its
  effect on the joint limits; fix it from our side if it has one.
- The 11 Ridgeback links without collision shapes: decide per link whether the arm can reach it (links
  inside the chassis hull do not matter) and add simple collision shapes for those that matter, from
  our side (planning scene, URDF overlay, or our Clearpath setup in the repo).
- Draft a Kinova start-up section for the lab procedure (gripper flag, J3/J4 notes, software limits)
  for Manuel to review.
- Update docs/SD5.1_architecture.md and CLAUDE.md whenever a fact changes (CLAUDE.md §9).

## Out of scope for this session (leave them in the TODO list)
Anything on the robot or in the lab (real.yaml verification, Web App checks, J3 hardware check, real
sysid, lifted-platform test) · Jean's geometry for real.yaml · the LiDAR / go-to-station branches ·
self-hosted CI runner and CD image publishing (need repository admin tokens) · approval of
docs/SAFETY.md.

## Definition of done
1. On the work branch: `colcon build` of all our packages and `colcon test` green (linters included);
   no `xfail`/`tdd_red` marker left in centaurus_base, centaurus_arm, centaurus_tests except the Nav2
   placeholders.
2. The sim starts from centaurus_bringup without Nav2 and with move_group; one ExecuteTask runs end to
   end; test_task passes ≥ 8 of 10 against the Gazebo pose; test_cancel passes; test_soak ran 30 min
   (or the report says exactly why not, with what was tried).
3. eps_bringup is removed and nothing references it any more (or the report says what still needs it).
4. Every change documented (CLAUDE.md, architecture doc, READMEs, ADRs where a decision was made);
   docs/DECISIONS_<date>.md lists every decision by owner and every open input.
5. Final report for Josh in German: what was done (PR list into the work branch), test numbers, what
   is open and why, the paragraph for the team about the Clearpath setup (see "Clearpath setup"), and
   the exact PR text for work branch → main. That PR text contains one review checklist per team
   member (Melanie, Manuel, Jean, Josh): the decisions and changes in their area, taken from
   DECISIONS, so that each approval covers their ownership. Changes to centaurus_interfaces are listed
   first. Update the TODO artifact https://claude.ai/artifact/KN9tCbiijwqoLEfuatVoDe (read it first,
   keep its structure) if the Artifact tool is available; otherwise put the updated TODO state into
   the final report.
6. The sim is shut down cleanly at the end (or left running on purpose, stated in the report).
