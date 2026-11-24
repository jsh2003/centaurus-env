# Recommendations for the next team (living document)

- **Purpose:** collect every idea, analysis and proposal of the Fall 2026 team that is **not** done in this
  semester, so that nothing is lost. Source for the final report (14.2 Recommendations, 14.3 Vision,
  Appendix P Handover and backlog).
- **How to add an entry:** one section per recommendation with context, evidence (file, record or measured
  value), proposal, prerequisites, effort, status. Write `[CHECK]` for anything not verified. English only.
- **Status values:** `proposed` (idea, analysed), `deferred` (planned, no time), `in progress`, `done`
  (then link the PR and keep the entry as history).
- **Scope reminder:** Specification V1.4 §6.3 excludes Nav2/LiDAR navigation, obstacle avoidance, object
  detection, SLAM, grasping and buying an extra computer. Entries that touch these are recommendations for
  a re-scoped project, not open work of this one.

Started 24 Nov 2026 (Lartey). Owners in brackets are the people who know the topic best.

---

## Digital Model, Digital Shadow, Digital Twin

Terms (Kritzinger et al., draft report 3.6): **digital model** = no automatic data exchange; **digital
shadow** = automatic data flow physical → digital; **digital twin** = automatic flow in both directions.
Specification V1.4 §13 defines our "Digital Twin" as a digital model: the Gazebo/RViz simulation running the
same software with the same parameters, no live synchronisation. That is reached (results of 19 Nov,
`results/2026-11-19/`).

### N-01 Digital shadow in RViz — `in progress` this semester (work package AP-S1)

Not a recommendation but listed for completeness: FR-1 requires the workstation to show the live state of
both robots in one RViz session, so the RViz shadow is mandatory. Problems found on 24 Nov: the arm's TF is
on `/r100_0135/manipulators/tf(_static)`, separate from `/r100_0135/tf(_static)` (record of 19 Nov, finding 3);
two robot descriptions (platform and `/r100_0135/manipulators/robot_description`); the existing
`rviz/centaurus.rviz` is sim-only; laptop and robot clocks must be synchronised; the shadow pose is the
odometry estimate, not the true pose. Update this entry with the PR when done. (Lartey, Hof)

### N-02 Digital shadow in Gazebo — `deferred`

- **Idea:** show the real robot's state live in Gazebo, not only in RViz.
- **Problems:**
  1. *Shared ROS domain.* Our own topics `/centaurus/*` have no namespace. A simulation on domain 0 next to
     the real robot collides with them (e.g. a simulated heartbeat could feed the real watchdog);
     `docs/SAFETY.md` §6.1 already forbids it. Gazebo must run on its own domain with a **one-way** bridge
     (domain 0 → sim domain, joint states and odometry only), e.g. the `domain_bridge` package (apt candidate
     `ros-jazzy-domain-bridge` exists, not installed) or one process with two rclpy contexts. The shadow must
     never publish into domain 0 — the separation is the safety argument (lesson of the removed `eps_mirror`,
     which sent one trajectory to the simulated and the real arm, ADR-014).
  2. *Setting the state.* Kinematic: base pose via the Gazebo `set_pose` service, joints via a joint-position
     reset; gz-sim has no ready ROS service for the joints, so a small gz system plugin (C++) is likely
     needed [CHECK]. Driving the simulated controllers with the real joint values instead needs physics in
     real time (see N-03) and is the mirror pattern again.
  3. *Computer.* Gazebo must run on the lab network: the cloud VM can never reach it, the VirtualBox VM reached
     a real-time factor of only 0.10–0.24 (Spring 2026 Test #3) and has no GPU.
  4. *World.* The warehouse world is not the lab; the mounting plate is not a collision body (D-19); the sim
     model still has the arm on the rotation centre, the real arm axis is 0.215 m forward (24 Nov).
- **Proposal:** lab workstation with a GPU on the lab network, own ROS domain for the simulation, one-way
  bridge, kinematic state setting, simple lab world (floor, zone, tables), arm position as on the robot.
- **Effort:** about 4–6 days plus risk (plugin, computer, performance). (Lartey, Hof)

### N-03 Live bidirectional digital twin with Gazebo — `proposed` (not recommended as a near-term goal)

- **Real-time factor:** with RTF r the simulation falls behind by (1 − r) s per second. Measured: 0.86–0.89
  on the cloud VM with the robot idle (draft report 5.4) → about 7–8 s per minute; 0.10–0.24 in the
  VirtualBox VM → 45–54 s per minute. A physics simulation cannot follow the real robot live; keeping it in
  step means resetting it to the measured state all the time, which turns it into a shadow (N-02).
- **Safety:** a path model → robot is a new command path. It would have to respect the whole stop chain
  (SR-3 limits, SR-4 reset, SR-5 connection loss, SR-6 transport posture) and needs SR-2 approval.
- **What already closes the loop without Gazebo:** with MoveIt enabled on the onboard computer
  (ADR-008, Clearpath `manipulators.moveit.enable`), `move_group`'s planning scene is fed by the real joint
  states and `arm_interface` checks every joint path with `check_state_validity` before it moves the arm
  (D-07, ADR-014). The model can only **refuse**, never command. Same code and path in simulation and on the
  robot (FR-2). This is the defensible "twin element" for the report.
- **If pursued later:** keep the model as a gate (it may refuse, never command), lab computer with GPU
  (N-02), external pose reference (N-05).

### N-04 Offline shadow: record on the robot, replay into the simulation — `proposed`

`ros2 bag` of the real runs (commands, odometry, joint states, IMU), replayed against the simulation with the
same command profiles: quantifies the sim-to-real gap (system identification S1–S5, CLAUDE.md §6) and gives
side-by-side figures. Cheap, no live link, no safety impact. (Lartey)

---

## Positioning and motion

### N-05 External pose reference behind `PoseSource` — `proposed`

The base closes its loop on `platform/odom/filtered`; mecanum slip makes it drift (draft report 3.4). If the
physical VR-2 error is too large, add an external reference (e.g. motion capture or fiducial markers) or
localisation behind the `PoseSource` seam (`packages/centaurus_base/centaurus_base/pose_source.py`). No change
to the coordinator. (Lartey)

### N-06 Navigation through the `MotionBackend` seam — `proposed` (outside V1.4 scope)

Replace `CmdVelBackend` by a Nav2 action client (`Nav2Backend` placeholder in
`packages/centaurus_base/centaurus_base/motion_backend.py`). Needs the lidar enabled in `robot.yaml` and a
re-scoped specification. Never bring back the retired `cmd_vel_relay` that bypassed `twist_mux` (ADR-006).
(Lartey, Hof)

### N-07 LiDAR proximity guard — `proposed`

Branch `sd5.3-lidar-proximity-guard` (ADR-010, not on main): reduce or stop motion when an object is near.
Decide whether it is a safety extension under SR-2 or stays a recommendation (`docs/specification/README.md`
item 9). Builds on the team's side development "speed reduction when an object is detected" (Specification
V1.4, additional notes). (Rico, Lartey)

### N-08 Base placement extension F2 and whole-body control — `proposed`

F2: sample candidate base poses on a ring around the target and minimise a cost J (CLAUDE.md §5, not
committed scope). Later: whole-body (simultaneous) control of base and arm (draft report 3.5) once the
sequential system is validated. (Lartey)

---

## Software infrastructure

### N-09 Namespace or separate domain for the CENTAURUS topics — `proposed`

`/centaurus/*` names have no robot namespace, so one ROS domain can hold only one CENTAURUS system (sim or
robot). Either prefix them per target in `sim.yaml` / `real.yaml` or make a separate `ROS_DOMAIN_ID` per
system a rule. Prerequisite for N-02. (Hof)

### N-10 Real-time priority for the arm controller manager — `proposed`

On R100-0135 the arm's controller manager overruns about once per second without real-time priority
("Could not enable FIFO RT scheduling", record of 19 Nov, OI-22). Give the service real-time rights and
re-measure; consider a dedicated computer only if the onboard computer is insufficient (buying one was
excluded in V1.4). (Hof)

### N-11 Collision model completeness — `proposed`

Add collision shapes for the mounting plate and the parts on it (D-19) and for the 11 Ridgeback links without
collision geometry (CLAUDE.md §8), so that the FR-6 path check sees them. (Gielen, Lartey)

### N-12 L3 nightly runner and CD image — `deferred`

Self-hosted runner for the headless Digital Twin scenarios (`test_task`, `test_cancel`, `test_soak`) and a
handover Docker image built on version tags (CLAUDE.md §7; only L1/L2 run in CI today). (Lartey)

### N-13 Report the `{-2*pi}` URDF issue upstream — `proposed`

`kinova_gen3_7dof.urdf.xacro` (Clearpath manipulators description 2.9.15) writes `{-2*pi}` without `$`
(CLAUDE.md §8, D-20). Open an issue with Clearpath. (Lartey)

---

## Hardware and lab

### N-14 Hardware repairs and lab network — `proposed`

Kinova gripper (missing pin, OI-14); Ridgeback R100-0136 boot fault (OI-15); fixed Wi-Fi channel in 36–48
instead of DFS channel 140; decision whether the router moves with the robot (MR-6). (Gielen, Hof)
