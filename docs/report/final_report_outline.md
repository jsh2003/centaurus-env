# Final Report — detailed writing outline (CENTAURUS, EPS Fall 2026)

Working outline for the final report (internal deadline 10 Dec 2026, presentation 17 Dec 2026).
Built from the draft (`_inputs/Draft_final_report.md`, export of 23 Nov 2026, not in Git) and the
repository at `main` `2f89cf1`. Sources per section: `outline_sources.md`.

How to use it:
- Section headings are numbered and titled exactly as in the draft. Each section has the blocks
  Purpose, Must contain, Key facts with source, Figures and tables, Covers, [OPEN] data still needed and
  Writing notes (appendices: the first three only).
- Evidence labels: **[V]** verified on the system, **[C]** from code, **[D]** only in a document,
  **[A]** assumption. `[CHECK]` = verify before writing; `[OPEN]` = data that does not exist yet, with owner
  and date. Every [OPEN] item is repeated in "Open items by owner" at the end.
- Chapters 1, 2, 3 and 5 are written: they are not outlined again, only reviewed ("Review notes").
- Safety rules to repeat wherever real hardware moves: platform ≤ 0.1 m/s (resultant of x and y);
  outermost point of the extended arm ≤ 0.1 m/s during rotation; Kinova ≥ 8 s per motion; one person only
  on the emergency stop; two-person rule for commands; Digital Twin first (VR-1); SR-2 approval before the
  first combined motion; the Kinova has no mechanical brakes (it drops when its power is cut).
- ROS 1, the ROS 1–ROS 2 bridge and the ESP32 are retired. They appear only as the inherited state and as
  rejected options, never as part of the solution.

## Executive Summary
**Purpose**
- Lets a supervisor who reads one page know the problem, what was built, which plan level was reached and what is still open on 10 Dec.

**Must contain**
- Problem in two sentences: two working but separate robots (Kinova Gen3 7-DOF, Ridgeback R100-0135) after two EPS semesters; goal of one coordinated mobile manipulator, first in the Digital Twin, then mounted (Specification V1.4 §4).
- Approach: Ridgeback migrated to Ubuntu 24.04 / ROS 2 Jazzy (9 Nov), router network replacing the ESP32 (17 Nov), sequential coordination software of six ROS 2 packages, one launch argument `target:=sim|real` (FR-2).
- Digital Twin results of 19 Nov: coordinated task 10/10 inside the VR-2 tolerance (max 1.5 cm, tool axis ≤ 0.49°, against the Gazebo pose); cancel 10/10 with both robots stopped in 0.12–0.24 s; 30.3 min soak, 39/39 tasks, no crash; 412 automated tests green.
- Hardware state: base verified on ROS 2 (Test #4, 10/10 cable and Wi-Fi); Kinova driver running on the onboard computer at 192.168.131.40 (19 Nov, no motion); coordinated motion on hardware not yet done at the time of the outline.
- Plan level: on 23 Nov the O-3 and O-4 measures are met in the Digital Twin, but Plan B also needs O-1, O-2 and O-6, which are only partly met (see 11.2); A.1, A.2, A.3 depend on the lab sessions after 24 Nov and the plate (expected 26 Nov) — final level [OPEN].
- Main open items at the deadline: SR-2 approval of `docs/SAFETY.md`, arm geometry from Assem39, physical VR-2 run, NFR-1 rebuild by a non-author, Kinova 10-trial log.
- One sentence on the handover: repository `jsh2003/centaurus-env` with READMEs, CI, ADRs and results, plus guides and Docker image (D8).

**Key facts with source**
- 10/10 coordinated tasks in the Digital Twin, max position error 1.5 cm, tool axis ≤ 0.49° — src: results/2026-11-19/README.md@2f89cf1 [V]
- test_cancel 10/10, stopped 0.12–0.24 s after the cancel — src: results/2026-11-19/README.md@2f89cf1 [V]
- test_soak 30.3 min, 39/39 tasks, memory flat — src: results/2026-11-19/README.md@2f89cf1 [V]
- 412 tests, 0 failures, 0 skipped after a clean rebuild — src: docs/goals/2026-11-19_progress.md@2f89cf1 [V]
- Ridgeback on ROS 2 Jazzy since 9 Nov; Test #4 pass with observations — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md@2f89cf1 [V]
- Kinova at 192.168.131.40, driver on the onboard computer, no motion — src: docs/2026-11-19_kinova_on_ridgeback_network.md@2f89cf1 [V]
- Physical VR-2 result — src: [OPEN] (hardware test plan P4, not run)

**Figures and tables**
- Table "Objectives O-1 … O-6: target, result, status" (one line each), data from 11.2.
- Optional photo of the mounted robot [OPEN] (exists only after the plate is fitted).

**Covers**
- O-1 … O-6, M3 … M9, Plans A/B/C, VR-2, NFR-2, FR-1, FR-8

**[OPEN] data still needed**
- [OPEN] Final plan level reached (B, A.1, A.2 or A.3) and the physical VR-2 numbers — owner: Rico — by: 8 Dec (M8)
- [OPEN] Status of the NFR-1 rebuild by a non-author on two computers — owner: Lartey — by: 10 Dec

**Writing notes**
- 1 page. Write it last. Numbers only from 11.1 / 11.2; any number that depends on a future test stays [OPEN] until the test record exists. No ROS names.

## Glossary
**Purpose**
- Defines every acronym and project term used in chapters 1–14 so that a reader without ROS background can follow.

**Must contain**
- ADR: Architecture Decision Record; a short dated file in `docs/adr/` that states context, decision, alternatives and consequences.
- Action (ROS 2): goal–feedback–result pattern for long, cancellable tasks (e.g. FollowJointTrajectory, ExecuteTask).
- CI: continuous integration; GitHub Actions builds and tests every push to main and every pull request in a `ros:jazzy` container.
- Digital Twin: as defined in 2.1 and Specification V1.4 §13 — the Gazebo/RViz simulation of the Kinova mounted on the Ridgeback running the team's software with the same parameters; no live synchronisation (a "digital model" in the classification of 3.6).
- DDS: Data Distribution Service, the ROS 2 middleware standard that discovers nodes without a master.
- DOF: degree of freedom; the Kinova Gen3 has 7.
- EKF: extended Kalman filter; on the Ridgeback `ekf_node` fuses wheel odometry and IMU into `platform/odom/filtered`.
- End effector / tool flange: the tool end of the arm; in this project the target point is the centre of the tool flange face (`arm_0_end_effector_link`, ADR-013).
- ESP32: microcontroller board used as Wi-Fi access point until Nov 2026; retired.
- FK / IK: forward kinematics (joint angles → end-effector pose) / inverse kinematics (pose → joint angles).
- Gazebo: physics simulator used for the Digital Twin (headless by default since 19 Nov).
- Ground truth: the exact pose of a body known by Gazebo (`/centaurus/sim/ground_truth`), used for VR-2 in simulation only.
- Heartbeat: periodic message whose absence triggers a stop (`/centaurus/heartbeat` 10 Hz, `/centaurus/operator_heartbeat`).
- KDL: Kinematics and Dynamics Library, the numerical IK solver used by MoveIt in this project.
- L1–L4: test levels unit, node, scenario (headless Digital Twin), hardware (CLAUDE.md §7).
- MoveIt / move_group: ROS motion-planning framework; used here only for IK, FK and collision checks, never to execute motions.
- Namespace: prefix of all names of one robot, `/r100_0000` in simulation and `/r100_0135` on the real Ridgeback.
- Nav2 / AMCL: ROS 2 navigation stack and its localisation; out of scope (V1.4 §6.3) and removed from the simulation launch.
- Onboard computer: the computer inside the Ridgeback; runs the coordination software and the Kinova driver (FR-1, ADR-008).
- QoS: quality of service of a topic (reliable vs best effort).
- RMW: ROS middleware implementation; `rmw_fastrtps_cpp` (Fast DDS) everywhere in this project.
- ros2_control / controller manager: ROS 2 framework that runs hardware interfaces and controllers (1 kHz for the arm).
- RTF: real-time factor, simulated time divided by wall-clock time.
- Route A / Route B: start the Kinova driver directly with Kortex (A) or through the Clearpath configuration on the onboard computer (B, chosen in ADR-008).
- SRDF: semantic robot description used by MoveIt (planning groups, allowed collisions).
- Stop / STOP state: operator cancel, safety limit or connection loss; both robots stop within 1 s, a manual reset is required (SR-4).
- Sysid: system identification; step profiles S1–S5 that measure gain, time constant and dead time of the base.
- Task frame: frame of the target pose; origin on the floor below the Ridgeback rotation centre (`base_link`) at the start pose, x along the start heading, z up (V1.4 §5, ADR-013).
- TF: ROS library and topics that hold the tree of coordinate frames over time.
- Transport posture: the predefined folded arm pose (`transport`, Retract with J4 = −144°) required before the base drives (SR-6).
- twist_mux: multiplexer that forwards the highest-priority fresh velocity input to the wheel controller and blocks all inputs on an e-stop or safety-stop lock.
- URDF / xacro: robot description format (links, joints, limits) and its macro language.
- VM: virtual machine; the inherited VirtualBox image (17 GB) and the cloud VM `centaurus-poc` (Hetzner CX33).
- WBS / RACI / RAG: work breakdown structure; responsibility matrix; red–amber–green status of the weekly monitoring sheets.
- 5M: Man, Machine, Media, Management, Mission risk categories (V1.4 §9).

**Key facts with source**
- Digital Twin definition — src: docs/specification/Specification_V1.4.md §13@2f89cf1 and Draft §2.1 [D]
- Task frame convention — src: ADR-013 [D]
- Transport pose with J4 = −144° — src: docs/DECISIONS_2026-11-19.md D-12@2f89cf1 [C]
- Test levels L1–L4 — src: CLAUDE.md §7@2f89cf1 [D]

**Figures and tables**
- Glossary as a two-column table (term, definition), alphabetical; placed after the List of Tables as in the draft front matter.

**Covers**
- DR-1, DR-2 (readability of the handover), all chapters

**[OPEN] data still needed**
- [OPEN] Final pass over chapters 6–14 once written to add new terms — owner: Rico — by: 9 Dec

**Writing notes**
- 1.5–2 pages. Reuse V1.4 §13 definitions verbatim where they exist so report and specification agree. Do not define terms only used in appendices.

## Review notes – Chapter 1
- Duplicate heading: "## 1.2 Team" is followed by "### **1.2 Team**"; keep one. The chapter also contains seven empty "## " headings (one after 1.1, six after 1.3) that will appear in the table of contents.
- 1.2 has no team table: add name, home university, discipline and ownership from Specification V1.4 §1 (Lartey mechatronics and control, Gielen product development, Rico industrial engineering, Hof applied computer science) and §10 (home universities).
- Table "Overview of previous EPS teams" (1.5): the development-environment cell of this team is empty ("[ ]"); fill with "Repository with setup script and pinned upstream list (`centaurus.repos`), cloud VM (Hetzner CX33), Docker image for the Kinova driver on Apple Silicon; VirtualBox VM kept for lab laptops" (README.md, 3.1 table).
- Supervisor e-mail addresses are marked "[check]"; Beth Newick and Philippe Fillatreau have empty e-mail cells. Fill from the team contact list or drop the column [CHECK].
- Spelling of the supervisor's name differs: "BENOUSSAD" (Acknowledgements), "BENOUSSAAD" (tables), "Benoussaad" (Specification V1.4); use one spelling throughout [CHECK official spelling].
- Acknowledgements: French teacher and PhD candidates / lab researchers are "???"; the communication class teacher (Melanie Hills) has no sentence. [OPEN] names below.
- 1.6 last paragraph says the scope was redefined "in a new specification document (V1.3, signed by the clients)"; add that V1.4 (16 Nov) is binding since 18 Nov 2026 by oral agreement of the supervisors, not re-signed (`docs/specification/README.md`).
- 1.6 table: "R100-0136 … [check cause]" — no cause is recorded in the repository; V1.4 §7.1 says "Defective (boot fault)" and §7.2 that Clearpath support was used; keep "boot fault" and drop "[check cause]" unless the minutes give a cause.
- All table captions are "Table X": switch to numbered captions (Table 1.1 …) so that cross-references such as "Table 5.7" in chapter 5 work.
- [OPEN] Names of the French teacher and of the PhD candidates / lab researchers for the Acknowledgements — owner: Gielen — by: 5 Dec

## Review notes – Chapter 2
- The "[Check: state whether V1.4 has been signed]" note: answer is "V1.4 is not re-signed; it is binding since 18 Nov 2026 by oral agreement of the supervisors that every change had been discussed beforehand and recorded in the minutes; V1.3 (signed 23 Sep 2026) was the signed baseline" (`docs/specification/README.md`, V1.4 header).
- 2.7 says thresholds "became binding when the specification was signed"; V1.4 §5 says "become binding once this document is signed". Reword to "are binding since V1.4 was accepted on 18 Nov 2026" to avoid implying a signature.
- 2.7 counts are consistent with V1.4: 28 requirements (FR 8, MR 6, SR 6, NFR 3, VR 2, DR 3), 26 Must, Should = FR-6 and MR-5 — no change needed.
- 2.7 acceptance text: add the team interpretations of 18 Nov that the report later relies on — translation and rotation limits of SR-3 apply separately; VR-2 tilt from forward kinematics, heading from the phone-app base heading plus forward kinematics; no two-plane computation in software (`docs/specification/README.md` items 3–4).
- 2.6 Plan C wording differs from V1.4 §12 ("separate coordinated control" in V1.4, "separate control of each robot" in the draft); the draft wording is clearer — note the deviation or align [CHECK with Rico].
- The stakeholder table in 2.3 has no caption; captions elsewhere are "Table X".
- 2.5 states the final review moved from M3 (V1.3) to M9 (V1.4); make sure 12.4 lists the same change.

## Review notes – Chapter 3
- 3.8 is a level-3 heading ("### 3.8"); make it "## 3.8" like 3.1–3.7. Empty "## " headings after 3.1 and 3.6.
- 3.8 says "This project does not aim at certification (Specification V1.4, §6.3)"; V1.4 §6.3 lists no certification exclusion. Either cite a minute or remove the reference [CHECK].
- Typo in the caption "Comparison of development enviroments" (3.1); captions mix "Table x" and "Table X".
- 3.5 contains an image placeholder `![][image1]` for the frame chain; the figure must be redrawn (task frame → odom → base_link → default_mount → arm_0_base_link → arm_0_end_effector_link) and numbered.
- 3.3 cites "Kinova Gen3 User Guide R07" and 3.6 "Kritzinger et al."; both need Bibliography entries (Bibliography is still empty) [OPEN] below.
- 3.3 states the Clearpath model limits ±2.41, ±2.66, ±2.23 rad; consistent with CLAUDE.md §4. Point forward to 7.4 for the software limits (J2 ±120°, J4 ±145°, J6 ±120°, D-01) so that the reader does not take the model limits as operating limits.
- 3.7 test table "where it runs": the scenario level is planned as a nightly self-hosted runner, which is not set up (CLAUDE.md §7, SD5.1 §"not yet verified"); keep 3.7 generic and state the real state in 7.1 / 10.2.
- [OPEN] Bibliography entries for Kinova Gen3 User Guide, Clearpath Ridgeback manual, ISO 10218-1/-2, ISO/TS 15066, Kritzinger et al., ROS 2 / MoveIt documentation — owner: Rico — by: 8 Dec

# 4. Project Management

### 4.1 Work Breakdown Structure (WBS)
**Purpose**
- Shows how the work was divided into deliverables D1–D8 and sub-deliverables, so that later chapters map one-to-one to the WBS.

**Must contain**
- The WBS follows the intermediate report (Table 7) and Specification V1.4 §11.1: D1 project management documents, D2 EPS documents, D3–D8 technical deliverables, each closing one objective.
- D5 split into SD5.1 architecture and interface specification, SD5.2 arm motion layer, SD5.3 base motion layer (incl. odometry assessment and decision record), SD5.4 target decomposition, SD5.5 sequencer and status reporting (incl. cancel, connection-loss stop, lifted-platform test), SD5.6 repository (CLAUDE.md §1).
- The 197 h budgeted for D5 (CLAUDE.md §1) as the only work-package figure available in the repository; other package hours from the intermediate report [OPEN].
- Commits and pull requests are named after the SD and requirement (e.g. "SD5.3: …"), which makes the WBS traceable in `git log` (PR #4 … #50).
- Sub-deliverables named in records: SD4.2 network design (Hof), D4.4 Kinova test (former Test #4.8), T4.2.e link-stability run, T8.4.d access inventory (Test #4 summary, interface doc).
- Which WBS packages changed after the intermediate report (e.g. Test #4 replacing the re-test of Test #2; Kinova test moved out of Test #4) — reference 12.4.

**Key facts with source**
- D1–D8 with objectives and milestones — src: docs/specification/Specification_V1.4.md §11.1@2f89cf1 [D]
- D5 = SD5.1–SD5.6, 197 h — src: CLAUDE.md §1@2f89cf1 [D]
- Commit naming convention SD + requirement — src: CLAUDE.md §1, git log main@2f89cf1 [V]
- Hours per work package — src: [OPEN] (intermediate report Table 7, Drive)

**Figures and tables**
- Figure: WBS tree D1–D8 with SD/T-level packages (from the intermediate report; full version in Appendix D).
- Table: deliverable, owner, objective, milestone (from V1.4 §11.1).

**Covers**
- D1–D8, SD5.1–SD5.6, O-1 … O-6

**[OPEN] data still needed**
- [OPEN] Final WBS with hours per package (export of the planning sheet) — owner: Gielen — by: 5 Dec

**Writing notes**
- 1 page plus figure. Do not repeat the deliverable table of 2.4; reference it and show only the decomposition. Pitfall: the draft's 2.4 already lists D1–D8.

### 4.2 Roles, Responsibilities and Workload
**Purpose**
- Shows who owned what (technical areas, requirements, PM roles) and how the workload was planned.

**Must contain**
- Technical ownership from V1.4 §1: Lartey motion of base and arm, coordination software, Digital Twin, repository, team lead; Hof ROS 2 migration, network, router, Digital Twin, coordination software; Gielen mechanical and electrical integration, PM and monitoring, risk, communication; Rico safety, verification and testing, documentation, PM and monitoring, measurement tools.
- Requirement owners from V1.4 §5 (e.g. Hof FR-1, FR-2, FR-7, FR-8, SR-3, SR-5, NFR-2, NFR-3; Lartey FR-3 … FR-6, SR-6, NFR-1, DR-2; Rico SR-1, SR-2, SR-4, VR-1, VR-2, DR-1, DR-3; Gielen MR-1 … MR-6).
- Risk owner roles from V1.4 §9: project manager (Gielen, Rico), safety officer (Rico), software lead (Lartey), hardware and mechanical lead (Gielen), network and IT lead (Hof), simulation lead (Lartey, Hof).
- Planned workload: 4 students × about 21 h per week, about 924 h from 23 Sep to 17 Dec (V1.4 §7.2, §7.3).
- A RACI matrix per deliverable (D1–D8) [OPEN]: not in the repository.
- Review rule in the repository: interface changes reviewed by all owners; each owner approves their part of a PR (CLAUDE.md §5, PR #48 review checklists).

**Key facts with source**
- Ownership per member — src: docs/specification/Specification_V1.4.md §1@2f89cf1 [D]
- Requirement owners — src: docs/specification/Specification_V1.4.md §5.1–§5.4@2f89cf1 [D]
- 924 h planned, 21 h per student per week — src: docs/specification/Specification_V1.4.md §7.3@2f89cf1 [D]
- Per-owner review checklists in the D5/D6 PR — src: docs/goals/2026-11-19_pr_work_branch_to_main.md@2f89cf1 [D]
- RACI matrix — src: [OPEN]

**Figures and tables**
- Table: RACI matrix, rows D1–D8 (and SD5.x), columns Lartey, Hof, Gielen, Rico.
- Table: planned hours per member and per deliverable (Appendix E holds the full table).

**Covers**
- D1, O-6, NFR-1, DR-2

**[OPEN] data still needed**
- [OPEN] RACI matrix per deliverable — owner: Gielen — by: 5 Dec
- [OPEN] Planned hours per member and per deliverable (planning sheet) — owner: Gielen — by: 5 Dec

**Writing notes**
- 1–1.5 pages. Actual hours belong in 12.2, not here. Do not invent hours; if the sheet has none, write "not recorded".

### 4.3 Gantt Chart and Critical Path
**Purpose**
- Shows the baseline schedule and which chain of tasks decided the final date.

**Must contain**
- Fixed dates from V1.4 §8.1: kick-off 23 Sep (week 39), intermediate report internal deadline 8 Oct and presentation 15 Oct, holidays 24 Oct–1 Nov (week 44) and 11 Nov, final report internal deadline 10 Dec, presentation 17 Dec, semester end 18 Dec.
- Milestone dates M1 … M9 from V1.4 §11.2 (M3 23 Oct, M4 6 Nov, M5 6 Nov, M6 20 Nov, M7 27 Nov, M8 8 Dec, M9 10/17 Dec).
- Critical path of the software line: M3 → M4 → M6 → M7 → M8 (V1.4 §11.2 "depends on"); M8 also depends on M5 (plate and SR-2).
- Physical line on the critical path: plate manufactured (expected 26 Nov, V1.4 additional notes), fitting week 48, arm geometry into `real.yaml`, P4 floor test before M8 (hardware test plan).
- Go / no-go of ADR-008 Route B on 27 Nov and the ADR-008 plan dates (step 9 lifted platform 1 Dec, step 10 mounted on the floor 4 Dec).
- Baseline Gantt (intermediate report) vs current plan; the actual-vs-planned comparison is in 12.1.

**Key facts with source**
- Calendar constraints — src: docs/specification/Specification_V1.4.md §8.1@2f89cf1 [D]
- Milestones and dependencies — src: docs/specification/Specification_V1.4.md §11.2@2f89cf1 [D]
- ADR-008 plan dates (27 Nov, 1 Dec, 4 Dec) — src: ADR-008 §Plan [D]
- Phases P0–P4 with proposed dates 24 Nov – 8 Dec — src: docs/2026-11-24_hardware_test_plan.md@2f89cf1 [D]
- Baseline Gantt — src: [OPEN] (planning tool export, Drive)

**Figures and tables**
- Figure: Gantt chart (baseline) with the critical path highlighted; actual bars in Appendix F.

**Covers**
- M1 … M9, D1, O-1 … O-6

**[OPEN] data still needed**
- [OPEN] Baseline Gantt export and the tool used (MS Project / GanttProject / sheet) — owner: Gielen — by: 5 Dec

**Writing notes**
- 1 page plus figure. Name the critical path in one sentence; do not narrate every task. Pitfall: V1.3 had the final review as M3; use V1.4 numbering only.

### 4.4 Risk Management (5M)
**Purpose**
- Shows how risks were identified, rated and treated, using the 5M method of the Spring 2026 team.

**Must contain**
- Method: 5M categories (Man, Machine, Media, Management, Mission); severity, probability, detectability 1–5, score = product (1–125); levels low ≤ 15, medium 16–30, high 31–44, critical ≥ 45 (V1.4 §9).
- The 19 risks R-01 … R-19 of the review of 16 Nov with their scores; highest: R-10 arm collides with the Ridgeback (60, critical), R-12 lack of time (40), R-09 bridge (36), R-11 onboard computer (36), R-16 cables and power (36), R-05 Wi-Fi (32).
- For each high or critical risk: preventive and corrective actions from the risk and impact management table (Drive) [OPEN] — e.g. R-10 treated by the SR-6 interlock and the FR-6 path check (D-07), R-05 by the router and the power-save fix.
- Risks whose rating is outdated at the time of the report: R-05 router "not delivered" and R-11 computer decision "open" (V1.4 additional notes); R-09 bridge disappeared with the migration.
- How the risk table was reviewed (frequency, who) [OPEN].
- Pointer: risks that actually occurred and the responses are in 12.3; the full table is Appendix G.

**Key facts with source**
- 5M method, rating scale and the 16 Nov ratings — src: docs/specification/Specification_V1.4.md §9@2f89cf1 [D]
- R-05 and R-11 to be updated at the next review — src: docs/specification/Specification_V1.4.md "Additional notes"@2f89cf1 [D]
- Preventive / corrective actions per risk — src: [OPEN] (risk and impact management table, Drive)

**Figures and tables**
- Table: R-01 … R-19 with 5M, S, P, D, score, level, owner, preventive action, corrective action (short form; full in Appendix G).
- Figure: risk matrix (probability × severity) before and after measures [OPEN data for "after"].

**Covers**
- D1, R-01 … R-19, SR-6, FR-6, NFR-3

**[OPEN] data still needed**
- [OPEN] Preventive and corrective actions and expected rating after measures for R-01 … R-19 — owner: Gielen — by: 5 Dec
- [OPEN] Updated rating of R-05, R-09, R-11 after the router, the migration and the compute decision — owner: Gielen — by: 5 Dec

**Writing notes**
- 1.5 pages plus table. Keep the 16 Nov ratings as the baseline and show changes in 12.3. Pitfall: do not present R-09 (bridge) as current.

### 4.5 Budget and Resources
**Purpose**
- States what the project costs (estimate) and which material and human resources it used; the project has no budget of its own.

**Must contain**
- The project has no own budget: hardware, software and workshop time come from LGP and ENIT; the cost table is an estimate, not a spending limit (V1.4 §7.4, §8.2).
- Cost estimate total €33,835: team labour 924 h = €30,554; management supervision €710; technical supervision €568; reviews €1,420; AI assistant subscriptions €343; mounting plate ≈ €130; Wi-Fi router ≈ €90; cloud server ≈ €20 (V1.4 §7.4).
- Basis: employer cost per productive hour (€71 for supervisors), labour from the intermediate report Tables 15–16.
- Material resources and their status at handover vs at the end (V1.4 §7.1): Kinova (gripper unusable), R100-0135 working, R100-0136 defective, VM, ESP32 retired, router added, plate added.
- Actual spending: router purchase price, plate internal cost, cloud server months [OPEN].
- Facilities: LGP laboratory test area, ENIT workshop, Box 6 EPS (V1.4 §7.5).

**Key facts with source**
- Cost table and total €33,835 — src: docs/specification/Specification_V1.4.md §7.4@2f89cf1 [D]
- Material resources — src: docs/specification/Specification_V1.4.md §7.1@2f89cf1 [D]
- Router MikroTik hAP in use since 17 Nov — src: docs/Ridgeback_R100-0135_ROS2_Interface.md §1.1@2f89cf1 [V]
- Cloud host Hetzner CX33 chosen for the proof of concept — src: docs/2026-09-12_handover-recovery-log.md §4@2f89cf1 [D]
- Actual costs — src: [OPEN]

**Figures and tables**
- Table: cost item, basis, estimate (V1.4), actual [OPEN].

**Covers**
- D1, O-6

**[OPEN] data still needed**
- [OPEN] Actual costs (router invoice, plate internal cost, cloud server months, subscriptions) — owner: Gielen — by: 5 Dec

**Writing notes**
- 1 page; full table in Appendix H. Pitfall: the cloud server estimate (€20) and the "€167 for 15 weeks" dedicated-server option of the recovery log are different things; only the chosen CX33 counts.

### 4.6 Communication and Meeting Organisation
**Purpose**
- Shows how the team, the supervisors and the lab communicated and how decisions were recorded.

**Must contain**
- Meeting types and rhythm: internal team meetings, technical supervision every two weeks from mid-semester (V1.4 §7.4 basis: about 4 meetings), management supervision as needed [CHECK actual rhythm from the minutes].
- Minutes: written by Rico (role "minutes"); the supervisors' oral acceptance of V1.4 relies on changes "recorded in the meeting minutes" (V1.4 header).
- Written decision records in the repository: ADRs (ADR-006 … ADR-014), `docs/DECISIONS_2026-11-19.md` (D-01 … D-31), dated lab records in `docs/`.
- Tools: Google Drive (documents, CAD, minutes), GitHub repository with pull requests and per-owner review checklists, team chat [CHECK which].
- Rule that `main` is changed only by reviewed pull requests (CLAUDE.md §2, §9).
- External communication: workshop for the plate, Clearpath support, the previous team (Nathan Zandman) (V1.4 §7.2).

**Key facts with source**
- V1.4 accepted orally on the basis of the minutes — src: docs/specification/README.md@2f89cf1 [D]
- PR-based workflow, reviews by owners — src: CLAUDE.md §2, §9@2f89cf1; docs/goals/2026-11-19_pr_work_branch_to_main.md@2f89cf1 [D]
- Handover information from Nathan Zandman — src: docs/specification/Specification_V1.4.md §7.2@2f89cf1 [D]
- Number and dates of supervisor meetings — src: [OPEN] (minutes, Drive)

**Figures and tables**
- Table: meeting type, participants, frequency, output (minutes / decision record).

**Covers**
- D1, SR-2 (approvals), DR-3

**[OPEN] data still needed**
- [OPEN] List of supervisor meetings with dates and decisions (from the minutes) — owner: Rico — by: 5 Dec

**Writing notes**
- 0.5–1 page. Link each major decision once to its ADR; do not reprint the ADRs.

## Review notes – Chapter 5
- 5.5 refers to "register in Table 5.7", but no table in the chapter is numbered ("Table x"); number all tables of chapter 5 (the register becomes the last one) and fix the reference.
- 5.1 points the handover recovery log and the environment inventory to "Appendix G", but Appendix G is "Risk Analysis Tables"; they belong in Appendix P (handover package) or a new appendix [CHECK with Rico].
- 5.2 says the arm address is described in "chapter D4"; write "Chapter 6 (Section 6.3)".
- 5.4 says the simulation starts headless and without Nav2 "since 23 November"; the launch was changed on 19 Nov on the work branch and merged into main on 23 Nov (PR #48, `dc22886`). State "since 19 November (merged 23 November)", consistent with OI-02 … OI-05.
- Router date: 5.3 and OI-13 say 17 Nov, as `docs/Ridgeback_R100-0135_ROS2_Interface.md` §1.1 and CLAUDE.md §4. Test #4 sessions were 10, 16 and 17 Nov, so "16 Nov" must not appear as the router date anywhere (search the draft and SD4.2) [CHECK SD4.2].
- 5.2 J4 finding gives −2.6514 rad (13 Nov); on 19 Nov the onboard computer read J4 = −2.6771 rad (Web App −153.4°), outside both the description limit and the ±145° software limit, so `arm_interface` refuses every move until J4 is brought back in the Web App. Add this as a new register item (OI-23) or to OI-20 (`docs/2026-11-19_kinova_on_ridgeback_network.md` finding 4, `docs/2026-11-24_lab_software_on_robot.md` step 1).
- 5.2 "Joint 4 has two limits: ±2.57 rad in the Kinova description, ±2.66 rad in the command interface": on Route B the Clearpath description gives ±2.66 rad (ADR-008 arm-owner review row 4); state which description applies to which route.
- 5.3 says "odometry at 20 Hz"; that is the raw `platform/odom`; `platform/odom/filtered` (used by the controller) runs at about 50 Hz on the robot (interface doc §2.2). Name the topic.
- OI-21 says the Test #3 cloud results are on branch `test3-cloud-baseline` of the cloud VM; no such branch or `results/test3/` exists in the repository at `2f89cf1` — keep it open with an owner and a date.
- Several [OPEN] markers remain in 5.2, 5.3, 5.4 and 5.5; they are repeated in "Open items by owner".
- [OPEN] Kinova Test #1 re-test, 10 trials logged (VM or onboard computer) — owner: Rico — by: 27 Nov (ADR-008 step 7)
- [OPEN] Test #3 cloud baseline: RTF per run and criteria into `results/test3/` — owner: Lartey — by: 1 Dec
- [OPEN] Final M3 status and date — owner: Rico — by: 1 Dec
- [OPEN] T4.2.e rerun with the laptop on a cable (lab session of 24 Nov) — owner: Hof — by: 27 Nov

# 6. D4 – Common ROS 2 Environment (O-2)

### 6.1 Options Considered: ROS 1–ROS 2 Bridge vs. Migration
**Purpose**
- Explains why the Ridgeback was migrated to ROS 2 Jazzy instead of keeping the ROS 1–ROS 2 bridge.

**Must contain**
- Starting point: R100-0135 on Ubuntu 20.04 / ROS 1 Noetic, reached through a ROS 1–ROS 2 bridge in Docker over the ESP32 (draft 1.6, 2.1).
- The inherited bridge existed only as an 8 KB Dockerfile; the image `ros1_ros2_bridge:noetic_foxy` had to be rebuilt (recovery log §2.8).
- Option A, keep the bridge: no change on the robot, but a translation process per message type, extra latency, one more container and point of failure, and ROS 1 reaching end of life [CHECK EOL date source]; risk R-09 scored 36 (high).
- Option B, migrate the onboard computer to Ubuntu 24.04 / ROS 2 Jazzy: one middleware (Fast DDS), Clearpath's ROS 2 stack with `twist_mux` and namespaced topics, no bridge; costs a full reinstall and needs a backup of the ROS 1 disk.
- Decision: Option B, recommended by the Spring 2026 team and included in V1.4 §6.1; firmware changes are excluded except this migration (§6.3).
- Decision table criteria: latency, reliability, maintainability, effort, reversibility (backup), fit with FR-1 (onboard computer controls both robots).
- No ADR exists for this decision in `docs/adr/` (ADR-001 … ADR-005 are not in the repository); propose one (see Proposed Decision Log).

**Key facts with source**
- Bridge only as a Dockerfile, image to rebuild — src: docs/2026-09-12_handover-recovery-log.md §2.8@2f89cf1 [D]
- Migration in scope, firmware changes otherwise excluded — src: docs/specification/Specification_V1.4.md §6.1, §6.3@2f89cf1 [D]
- R-09 "ROS 1 / ROS 2 bridge limits coordination" score 36 — src: docs/specification/Specification_V1.4.md §9@2f89cf1 [D]
- Interface doc supersedes the bridge/ESP32 descriptions — src: docs/Ridgeback_R100-0135_ROS2_Interface.md header@2f89cf1 [D]
- Date and participants of the decision — src: [OPEN] (minutes)

**Figures and tables**
- Table: criterion × option (bridge / migration) with a short rating and the evidence.

**Covers**
- O-2, M4, D4, NFR-3, FR-1, R-09

**[OPEN] data still needed**
- [OPEN] Date, participants and written approval of the migration decision and of the migration plan with full backup (O-2 measure) — owner: Hof — by: 1 Dec
- [OPEN] Decision record (ADR) for bridge vs migration — owner: Hof — by: 5 Dec

**Writing notes**
- 1 page. Present the bridge only as the rejected option. Pitfall: do not copy bridge commands from the inherited reports.

### 6.2 Migration of the Ridgeback to Ubuntu 24.04 / ROS 2 Jazzy
**Purpose**
- Documents what was done to the onboard computer, what the robot looks like afterwards and what is still open (backup).

**Must contain**
- Preparation in the repository: draft `robot.yaml` for the migrated Ridgeback (commit `27aa3b2`, 3 Nov), updated version (`8882523`, 6 Nov), topic list from the robot (`b4044ce`, 9 Nov); current draft `config/robot_r100-0135_DRAFT.yaml`.
- Migration date 9 Nov 2026; verified state: Ubuntu 24.04, ROS 2 Jazzy, hostname `cpr-r100-0135`, user `robot`, namespace `r100_0135`, `ROS_DOMAIN_ID` 0, `rmw_fastrtps_cpp`, robot network `192.168.131.1/24` on `br0` (interface doc §1).
- Running systemd units after the migration: `clearpath-robot`, `clearpath-platform`, `clearpath-sensors`, `clearpath-shutdown`, `clearpath-vcan`; 23 nodes including `twist_mux`, `ekf_node`, `platform_velocity_controller` (interface doc §1).
- The individual installation steps of 9 Nov (installer, Clearpath packages, configuration) are not recorded in the repository [OPEN].
- Changes after the migration: Wi-Fi power-save service (17 Nov); Clearpath manipulators packages 2.9.19, `~/kortex_ws`, Kinova block in `/etc/clearpath/robot.yaml`, `TimeoutStartSec=300` drop-in (19 Nov).
- Backups: `/etc/clearpath` archived on 19 Nov (`~/clearpath_backup_2026-11-19_0928.tgz`); whether a backup of the old ROS 1 disk exists is unknown (OI-19, Test #4.1).
- Verification of the migrated robot is Test #4 (draft 5.3); refer to it, do not repeat.
- Still open on the robot: Ubuntu release-upgrade prompt not disabled (26.04 offered; never `do-release-upgrade`); ADR-012 own twist_mux input and hard limit not yet applied.

**Key facts with source**
- Verified state of 9 Nov — src: docs/Ridgeback_R100-0135_ROS2_Interface.md §1@2f89cf1 [V]
- robot.yaml drafts 3 Nov and 6 Nov, topic list 9 Nov — src: git log main (`27aa3b2`, `8882523`, `b4044ce`) [V]
- Backup of `/etc/clearpath` 19 Nov and the robot changes of 19 Nov — src: docs/2026-11-19_kinova_on_ridgeback_network.md "Results 19 Nov"@2f89cf1 [V]
- ROS 1 disk backup unknown — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md (4.1)@2f89cf1 [D]
- Release-upgrade prompt open — src: docs/Ridgeback_R100-0135_ROS2_Interface.md §6 row 6@2f89cf1 [V]
- Migration steps of 9 Nov — src: [OPEN] (Hof's notes)

**Figures and tables**
- Table: before (ROS 1 Noetic, Ubuntu 20.04, bridge, ESP32) vs after (ROS 2 Jazzy, Ubuntu 24.04, no bridge, router).
- Table: changes made on R100-0135 with date, who, how to undo (from the 19 Nov record).

**Covers**
- O-2, M4, D4, NFR-3, OI-12, OI-19

**[OPEN] data still needed**
- [OPEN] Migration procedure actually run on 9 Nov (steps, packages, time taken, problems) — owner: Hof — by: 1 Dec
- [OPEN] Whether a backup of the ROS 1 disk exists and where (OI-19) — owner: Hof — by: 1 Dec
- [OPEN] Disable the release-upgrade prompt on R100-0135 and record it — owner: Hof — by: 1 Dec

**Writing notes**
- 1.5 pages. Mention the safety-relevant rule: never `do-release-upgrade` (Jazzy needs 24.04). Commands only if quoted from a repository record.

### 6.3 Network Architecture (Router replacing the ESP32)
**Purpose**
- Describes the router-based network (NFR-3), why the arm is on a cable to the onboard computer, and the measured link quality.

**Must contain**
- Lab network: MikroTik hAP, RouterOS 7.23.4, LAN 192.168.4.0/24, DHCP pool .100–.199, SSID `CENTAURUS-LAB` 5 GHz, robot Wi-Fi 192.168.4.2 (static lease), WAN on the school network to confirm; credentials only in the access inventory (interface doc §1.1).
- Robot network: `br0` 192.168.131.1/24 with the Netgear switch; Kinova at 192.168.131.40 (since 19 Nov), lidar 192.168.131.20; no routing between 192.168.4.0/24 and 192.168.131.0/24 by design; the laptop sees the arm only through ROS topics of the onboard computer (19 Nov finding 6).
- Design rule from SD4.2: arm round trip below 2 ms, so the arm is always on a cable to the machine running its driver; measured 0.217 / 0.294 / 0.579 ms (min / avg / max) onboard computer → arm (19 Nov).
- Discovery: default `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` worked between a wired VM and the robot on Wi-Fi (56 topics); discovery server or static peers remain the fallback.
- Wi-Fi power-save fix: commands arrived in bursts with gaps of about 0.2 s; a systemd unit switches power save off at boot; ping VM → robot fell from 61 ms to 4.7 ms (Test #4).
- T4.2.e link stability (19 Nov, 30 min, nothing moving, VM on laptop Wi-Fi): Kinova link 0 % loss, median 0.17 ms; Wi-Fi never dropped but one 0.75 s stall, which would trigger one unnecessary stop with the 0.5 s operator-heartbeat timeout; rerun with the laptop on a cable planned for 24 Nov (draft 5.3, lab checklist).
- Open network items: DFS channel 140 (fix a channel in 36–48), WAN on the school network, new router admin password (Test #4 follow-ups); router on the robot or in the lab still undecided (MR-6).

**Key facts with source**
- Router configuration — src: docs/Ridgeback_R100-0135_ROS2_Interface.md §1.1@2f89cf1 [V]
- Arm round trip 0.217 / 0.294 / 0.579 ms — src: docs/2026-11-19_kinova_on_ridgeback_network.md "Results 19 Nov" step 4@2f89cf1 [V]
- Power-save fix 61 ms → 4.7 ms — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md finding 1@2f89cf1 [V]
- 0.75 s stall in T4.2.e — src: Draft §5.3 [D] (T4.2.e record not in the repository [CHECK])
- 2 ms design value of SD4.2, not a V1.4 requirement — src: ADR-008 header [D]
- Operator heartbeat timeout 0.5 s — src: packages/centaurus_bringup/config/common.yaml@2f89cf1 [C]

**Figures and tables**
- Figure: network diagram (lab router 192.168.4.0/24 — Wi-Fi — Ridgeback `br0` 192.168.131.0/24 — Netgear switch — Kinova .40, lidar .20; workstation on cable to the router).
- Table: device, network, address, link (cable / Wi-Fi), measured latency.

**Covers**
- NFR-3, NFR-2, FR-1, SR-5, O-2, M4, OI-13, OI-17

**[OPEN] data still needed**
- [OPEN] T4.2.e record into the repository and the rerun result with the laptop on a cable; final operator-heartbeat timeout — owner: Hof — by: 27 Nov
- [OPEN] SD4.2 network design document into the repository or appendix; confirm its date (6 Nov in SAFETY.md, 17 Nov in ADR-008) — owner: Hof — by: 1 Dec
- [OPEN] Fixed Wi-Fi channel, WAN confirmation with the tutors, router admin password changed — owner: Hof — by: 1 Dec

**Writing notes**
- 1.5–2 pages plus diagram. No passwords or credentials. Pitfall: do not present the 2 ms figure as NFR-3; NFR-3 is "one router-based network, no connection drop during the 30-min run".

### 6.4 Development Environment: VM, Repository, Cloud VM, Docker Image
**Purpose**
- Explains which development environments were used for what, building on the comparison in 3.1 without repeating it.

**Must contain**
- Reference Table 3.1 (VM image, container, repository with setup script) and only add what this project actually did.
- Repository `jsh2003/centaurus-env`: own packages in `packages/`, upstream sources pinned in `centaurus.repos` (10 repositories, e.g. `moveit2`, `ros2_kortex`), `setup.sh`, two patches in `patches/`, CI (README.md).
- Cloud VM `centaurus-poc` (Hetzner CX33, Ubuntu 24.04 native, 4 vCPU, about 8 GB, no GPU, VNC): chosen in the recovery log over UTM/QEMU, Docker Desktop and a dedicated server; simulation only, can never reach the lab network.
- Docker image `Dockerfile.kinova` for the real Kinova driver on Apple Silicon (Rosetta, about 43 min build), verified on 13 Nov; since 19 Nov the arm runs from the onboard computer, so the container is the bench option (Route A) [CHECK Dockerfile rebuilt after D-21].
- VirtualBox VM kept for the lab laptops (Test #4 used it); MoveIt 2.14.1 built from source over apt 2.12.4 (known ABI risk, not seen).
- Simulation load: headless launch since 19 Nov, load about 5 instead of 14–15 with the GUI and Nav2 (CLAUDE.md §4, §8).
- The handover Docker image of the whole development environment (D8, CD on a version tag) is not built yet [OPEN].

**Key facts with source**
- 10 pinned upstream repositories — src: centaurus.repos@2f89cf1 [C]
- Options evaluated (UTM, Docker Desktop, dedicated server, CX33, lab workstation) — src: docs/2026-09-12_handover-recovery-log.md §4@2f89cf1 [D]
- Docker Kinova build ~43 min under Rosetta — src: README.md "Kinova on Apple Silicon"@2f89cf1 [D]
- Headless sim load ~5 — src: CLAUDE.md §4@2f89cf1 [V]
- Dockerfile.kinova not built after the 19 Nov change — src: docs/DECISIONS_2026-11-19.md D-21@2f89cf1 [D]
- CD image on version tag — src: [OPEN] (CLAUDE.md §7 plan only)

**Figures and tables**
- Table: environment, where it runs, used for, who uses it (one row each: repository + setup.sh, cloud VM, lab VM, Kinova container, onboard computer overlay).

**Covers**
- O-6, NFR-1, DR-2, D8, OI-01

**[OPEN] data still needed**
- [OPEN] Handover Docker image of the development environment built and tested — owner: Lartey — by: 8 Dec
- [OPEN] `Dockerfile.kinova` rebuilt once after the 19 Nov change (D-21) — owner: Lartey — by: 5 Dec

**Writing notes**
- 1 page. Point to 10.2 for the handover form. Pitfall: the README "Known limitations" still mention the ESP32 address 192.168.4.2 via the ESP32 AP; do not copy, fix the README (10.2).

### 6.5 Validation (FR-1)
**Purpose**
- Shows the evidence that the onboard computer can control both robots with different commands at the same time, five times in a row (FR-1, O-2, M4).

**Must contain**
- FR-1 pass criterion (V1.4): both robots carry out different commands at the same time, five times in a row, without any node crashing; the workstation sends the target and shows both robots in one RViz session.
- Digital Twin evidence: `test_parallel` 5/5 on 19 Nov, FR-1 tested together with SR-6 (D-25), because SR-6 forbids base motion unless the arm is in the transport posture.
- Precondition on hardware: Kinova on the Ridgeback network, driver on the onboard computer, both robots' topics on one onboard computer (19 Nov); seeing them from the workstation was still open (handover to the D4.4 test).
- Hardware run: `test_parallel --target real --trials 5` in phase P3 with the platform lifted (hardware test plan) — result [OPEN].
- One RViz session: the arm TF is on `/r100_0135/manipulators/tf(_static)`, separate from `/r100_0135/tf`; RViz must subscribe to both (finding 3).
- M4 status: migration done, bridge gone; "migration plan approved in writing" and the physical 5× test not yet evidenced → M4 partly met [CHECK with Hof].

**Key facts with source**
- FR-1 criterion — src: docs/specification/Specification_V1.4.md §5.1@2f89cf1 [D]
- test_parallel 5/5 in the Digital Twin — src: results/2026-11-19/README.md@2f89cf1 [V]
- FR-1 with SR-6 design — src: docs/DECISIONS_2026-11-19.md D-25@2f89cf1 [D]
- Arm TF on its own topics — src: docs/2026-11-19_kinova_on_ridgeback_network.md finding 3@2f89cf1 [V]
- FR-1 on the physical robots — src: [OPEN] (hardware test plan P3)

**Figures and tables**
- Table: trial 1–5, sim (pass / fail, crash yes / no), real (pass / fail, crash yes / no) [real column OPEN].
- Screenshot: one RViz session with both robots from the workstation [OPEN].

**Covers**
- FR-1, O-2, M4, NFR-3, SR-6

**[OPEN] data still needed**
- [OPEN] FR-1 on the physical robots: test_parallel --target real, 5 trials, record with commit hash — owner: Hof — by: 1 Dec
- [OPEN] RViz screenshot showing both robots from the workstation — owner: Hof — by: 1 Dec

**Writing notes**
- 1 page. Safety box for the physical run: platform lifted (P3), mode M3 needs SR-2 approval of `docs/SAFETY.md` §0, one person only on the e-stop, two-person rule, Kinova ≥ 8 s, platform ≤ 0.1 m/s, no brakes on the Kinova.

# 7. D5 – Coordination Software (O-3)

### 7.1 Software Architecture and Interfaces
**Purpose**
- Gives the architecture derived from the code: nodes, interfaces, parameters, seams and test levels.

**Must contain**
- Six packages; four nodes in three of them: `task_server` and `operator_heartbeat` (`centaurus_coordinator`), `arm_interface` (`centaurus_arm`), `base_interface` (`centaurus_base`); launch and configuration in `centaurus_bringup`; interfaces in `centaurus_interfaces`; doubles, scenarios and sysid in `centaurus_tests` (console scripts in each `setup.py`).
- Own interfaces: actions ExecuteTask, MoveArm, MoveBase; service ComputeArmGoal; messages TaskStatus, ArmStatus, BaseStatus, Heartbeat (`centaurus_interfaces`).
- Names are parameters (`common.yaml`): `/centaurus/execute_task`, `/centaurus/task_status` (2 Hz), `/centaurus/reset` (Trigger), `/centaurus/arm/move_arm`, `/centaurus/arm/compute_arm_goal`, `/centaurus/arm/status` (10 Hz), `/centaurus/base/move_base`, `/centaurus/base/status` (5 Hz), `/centaurus/heartbeat` (10 Hz, best effort), `/centaurus/operator_heartbeat`.
- Robot-side names per target in `sim.yaml` (`/r100_0000/…`) and `real.yaml` (`/r100_0135/…`), e.g. arm action `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory` (FR-2).
- The coordinator talks to the motion layers only through these interfaces; only `arm_interface` sends arm trajectories, only `base_interface` sends base velocities; arm and base never talk to each other directly (except the SR-6 ArmStatus subscription of the base).
- Design rule: pure-Python core modules without ROS imports in `<pkg>/core/`, thin ROS nodes; seams `PoseSource`, `MotionBackend`, `IkBackend`, `ArmClient` / `BaseClient` (constructor injection).
- Test levels as in 3.7: L1 unit and L2 node tests in CI (GitHub Actions, `ros:jazzy`, every push to main and every PR); L3 scenarios in the headless Digital Twin run by hand on the cloud VM (nightly runner not set up); L4 the same scripts with `--target real`, never from CI.
- Numbers: 412 tests at the end of 19 Nov (arm 165, base 80, coordinator 118, bringup 15, tests 34), 0 failures; the only stubs left are the four `Nav2Backend` placeholders.
- MoveIt is used only for IK, FK and collision checks; the retired `eps_mirror` and `moveit_display_bridge` could move the arm from a plan and are gone (ADR-014).

**Key facts with source**
- Nodes and console scripts — src: packages/*/setup.py@2f89cf1 [C]
- Interface names and rates — src: packages/centaurus_bringup/config/common.yaml@2f89cf1 [C]
- Real arm action name — src: packages/centaurus_bringup/config/real.yaml@2f89cf1 and docs/2026-11-19_kinova_on_ridgeback_network.md@2f89cf1 [V]
- CI scope build + linters + L1/L2, never deploys — src: .github/workflows/ci.yml@2f89cf1 [C]
- 412 tests per package — src: docs/goals/2026-11-19_progress.md@2f89cf1 [V]
- CI status of the final commit — src: [CHECK] GitHub Actions run of `2f89cf1`
- Architecture specification — src: docs/SD5.1_architecture.md@2f89cf1 [D]

**Figures and tables**
- Figure: node graph (operator → ExecuteTask → task_server → MoveArm / ComputeArmGoal → arm_interface → FollowJointTrajectory; task_server → MoveBase → base_interface → `<ns>/centaurus/cmd_vel` → twist_mux), redrawn from CLAUDE.md §5.
- Table: interface, type, direction, rate / QoS, parameter key (full version Appendix N).
- Table: package, node, core modules, test files, number of tests.

**Covers**
- FR-2, DR-2, SD5.1, SD5.6, O-3, M6, VR-1

**[OPEN] data still needed**
- [OPEN] CI run status and link for the commit that is handed over (release tag) — owner: Lartey — by: 8 Dec

**Writing notes**
- 2–3 pages. Derive everything from code; do not invent topics. ROS 1, bridge and ESP32 do not appear. Forward-reference 7.2–7.7 for each requirement.

### 7.2 Target Decomposition into Base and Arm Goals (FR-3)
**Purpose**
- Shows how one end-effector target becomes a base goal and an arm goal, and how unreachable targets are refused with a reason.

**Must contain**
- Input: `ExecuteTask.Goal.target` (`PoseStamped`) in the task frame `centaurus_task` (origin on the floor below `base_link` at the start pose, x start heading, z up); target point = centre of the tool flange face; tool axis = local +z; rotation about the tool axis is free (ADR-013).
- Reachability check first: height band `z_min_m` 0.20 m … `z_max_m` 1.10 m and radius from `reach_m` 0.902 m; refused with a reason (`target_splitter.check_reachability`).
- Base goal: θ_B = atan2(u_y, u_x), p_B = p_T − d·u − R(θ_B)·t with stand-off d = `standoff_m` 0.5 m and arm position t on the plate (`approach_direction`, `compute_base_goal`).
- MoveBase goals are in the odometry frame; only `task_server` knows the task frame and converts (`core/task_frame.py`, ADR-007).
- After the base stops: target transformed into the arm base frame with the measured stop pose (`target_in_arm_base_frame`), then IK via `ComputeArmGoal`.
- IK: MoveIt `GetPositionIK` (KDL) with roll angles about the tool axis and a finer fallback grid (D-29), or numeric IK on the URDF chain (D-08); solutions needing a near half turn are skipped (D-30).
- Tests: `centaurus_coordinator/test/test_target_splitter.py`, `test_task_frame.py`; `centaurus_arm/test/test_ik_backend.py`, `test_moveit_ik_backend.py`; MoveIt gate 40/40 random reachable targets after D-29 (39/40 with 8 rolls only).
- On the real robot the arm position t and the Ridgeback top height are 0.0 placeholders, so `task_server` refuses to start until Assem39 values exist.

**Key facts with source**
- Task frame and target point convention — src: ADR-013 [D]
- Splitter parameters 0.5 m, 0.902 m, 0.20–1.10 m — src: packages/centaurus_bringup/config/common.yaml@2f89cf1 [C]
- Splitter functions — src: packages/centaurus_coordinator/centaurus_coordinator/core/target_splitter.py@2f89cf1 [C]
- MoveIt gate 40/40 — src: results/2026-11-19/README.md@2f89cf1 [V]
- IK fallback grid and half-turn rule — src: docs/DECISIONS_2026-11-19.md D-29, D-30@2f89cf1 [D]
- Real geometry placeholders refuse start — src: packages/centaurus_bringup/config/real.yaml@2f89cf1 [C]

**Figures and tables**
- Figure: top view with target p_T, approach direction u, stand-off d, base goal p_B and arm offset t.
- Table: refusal reasons the splitter and IK can return (from the code) and the test that covers each.

**Covers**
- FR-3, FR-7, VR-2, SD5.4, O-3, MR-3 (arm position)

**[OPEN] data still needed**
- [OPEN] Arm base x, y on the plate and the Ridgeback top height from Assem39 into `real.yaml` — owner: Gielen — by: 27 Nov
- [OPEN] Lab-floor targets for test_task on the real robot (the sim targets fit the warehouse world) — owner: Lartey — by: 1 Dec

**Writing notes**
- 1.5–2 pages. Reuse the equations of 3.5, do not derive again. Pitfall: the draft 3.5 uses p_B with the arm offset; keep the same symbols.

### 7.3 Base Motion and Arrival Criterion (FR-4)
**Purpose**
- Shows how the base reaches its goal on odometry and reports the pose where it actually stopped.

**Must contain**
- `base_interface` serves MoveBase (x, y, yaw in the odometry frame) and closes the loop on `platform/odom/filtered` through `PoseSource` (odometry implementation).
- Controller law of 3.5: proportional on the pose error, saturated at 0.1 m/s (norm of x, y) and `max_angular_speed_radps` 0.1 rad/s; internal stop criterion 10 cm / 5° (`core/controller.py`, `core/goal_check.py`).
- FR-4 (V1.4): no separate base tolerance; the result carries the measured stop pose, which the coordinator uses for the arm goal (FR-7).
- Commands on the own twist_mux input `<ns>/centaurus/cmd_vel` (priority 5, timeout 0.5 s, ADR-006), never `platform/cmd_vel`; at 25 Hz (≥ 20 Hz enforced, because the wheel controller drops commands older than 0.1 s), explicit 1 s burst of zeros on every stop, silent while idle (D-02, D-03).
- A new goal waits up to 0.5 s for fresh inputs before refusing (D-04); base time limit 2·(dist/0.1 + angle/ω_max) + 10 s computed only in `base_interface` (`core/limits.py:base_time_limit_s`).
- `MotionBackend` seam: `CmdVelBackend` now; `Nav2Backend` placeholder refuses construction (out of scope).
- Results: `test_base_goals` 10/10 (30 goals) in the Digital Twin; sysid S1/S2 in the sim gain 1.0, τ 0.01–0.07 s, dead time 0.06–0.10 s.
- On R100-0135: own twist_mux input and hard limit (ADR-012) not yet created; `base.cmd_frame_id` empty (TODO VERIFY); sysid S1/S2/S4 on the lifted robot planned in P2.

**Key facts with source**
- Own input, priority 5, timeout 0.5 s — src: ADR-006 [D]
- 25 Hz, zero burst, idle silent — src: docs/DECISIONS_2026-11-19.md D-02, D-03@2f89cf1 [C]
- Wheel controller reference_timeout 0.1 s, max_velocity 4.0/1.3/1.3 — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md findings 2–3@2f89cf1 [V]
- test_base_goals 10/10, sysid values — src: results/2026-11-19/README.md@2f89cf1 [V]
- `cmd_frame_id: ''` on the real robot — src: packages/centaurus_bringup/config/real.yaml@2f89cf1 [C]
- Real base sysid — src: [OPEN] (hardware test plan P2)

**Figures and tables**
- Figure: base trajectory and error over time from one test_base_goals trial (CSV in `results/2026-11-19/test_base_goals/`).
- Table: sysid S1/S2, sim vs real (gain, τ, dead time) [real column OPEN].

**Covers**
- FR-4, SR-3, SR-5, SD5.3, O-3, VR-1

**[OPEN] data still needed**
- [OPEN] ADR-012 applied on R100-0135 (own twist_mux input, hard limit) with a record — owner: Hof — by: 27 Nov
- [OPEN] `base.cmd_frame_id` verified on the robot and filled in `real.yaml` — owner: Lartey — by: 27 Nov
- [OPEN] Sysid S1/S2/S4 on the lifted R100-0135 and the SD5.3 odometry decision record — owner: Lartey — by: 1 Dec

**Writing notes**
- 2 pages. State clearly that 10 cm / 5° is only the controller's internal stop criterion. Safety: real base tests on blocks first, ≤ 0.1 m/s, joystick off, one person only on the e-stop.

### 7.4 Arm Motion and Collision Avoidance (FR-5, FR-6)
**Purpose**
- Shows how arm moves are timed, checked and confirmed, and how collision checking (FR-6, Should) is done.

**Must contain**
- `arm_interface` serves MoveArm (named pose or 7 joints + duration) and ComputeArmGoal, publishes ArmStatus at 10 Hz (D-31), and sends one-point FollowJointTrajectory goals; success only when the controller result confirms (FR-5).
- Duration below 8 s is refused with a reason (`core/limits.py:check_move_duration`, `min_move_duration_s` 8.0); a 5 s request was refused in the test_arm_poses run (results/2026-11-19).
- Joint limits: software limits J2 ±120°, J4 ±145°, J6 ±120° (D-01), checked to lie inside the limits of the robot description in use (`check_soft_inside_description`, PR #43); start outside the software limits refused unless the move returns inside.
- Named poses `transport` (Retract with J4 = −144°) and `home`, gated by `named_poses_verified` (sim true, real false, D-13); `in_transport_posture` only from verified poses (D-09).
- Continuous joints take the short way across ±π (ADR-011); IK solutions needing a near half turn are skipped (D-30).
- FR-6 path check: the joint path is sampled every 0.05 rad and each sample checked with MoveIt `check_state_validity`; a colliding sample refuses the goal; `MoveArm.Result.path_checked` (D-06, D-07, ADR-014).
- Limits of the collision model: 11 Ridgeback links without collision geometry; plate and parts on it not in the model (D-19); no extra collision shapes added.
- Results: test_arm_poses 10/10 with every path checked; MoveIt gate 40/40.
- On the robot: MoveIt is off (`manipulators.moveit.enable: false` in the robot draft), so `ik_service`, `fk_service`, `state_validity_service`, `moveit_group` are empty in `real.yaml`; options: enable MoveIt through the Clearpath configuration or use `arm.ik_backend: numeric` (no FR-6 path check then).

**Key facts with source**
- 8 s minimum, refuse with reason — src: packages/centaurus_arm/centaurus_arm/core/limits.py@2f89cf1 and common.yaml@2f89cf1 [C]
- Software joint limits — src: docs/DECISIONS_2026-11-19.md D-01@2f89cf1 [C]
- Path check every 0.05 rad, `path_checked` — src: ADR-014 §1 [C]
- test_arm_poses 10/10 — src: results/2026-11-19/README.md@2f89cf1 [V]
- MoveIt disabled on the robot draft; empty MoveIt names in real.yaml — src: config/robot_r100-0135_DRAFT.yaml@2f89cf1, packages/centaurus_bringup/config/real.yaml@2f89cf1 [C]
- J4 at −2.6771 rad on 19 Nov — src: docs/2026-11-19_kinova_on_ridgeback_network.md finding 4@2f89cf1 [V]
- Arm commanded vs reached on hardware (S5) — src: [OPEN]

**Figures and tables**
- Table: check, function, test file (duration, joint count, joint limits, description limits, transport posture, path check).
- Figure: sampled joint path with the collision check points (one example).

**Covers**
- FR-5, FR-6, SR-3, SR-6, SD5.2, O-3, R-10

**[OPEN] data still needed**
- [OPEN] Decision MoveIt on the onboard computer (enable, measure CPU) or numeric IK on the real robot; fill the MoveIt names in `real.yaml` — owner: Lartey — by: 27 Nov
- [OPEN] Collision shapes of the plate and the parts on it from the plate values — owner: Gielen — by: 1 Dec
- [OPEN] Kortex Web App speed limit set and recorded (S2, OPEN-5) — owner: Hof — by: 27 Nov

**Writing notes**
- 2 pages. FR-6 is a Should: state clearly what is checked (sampled path against the model) and what is not (plate, links without geometry). Safety: Kinova ≥ 8 s, no brakes, J4 back inside the limit in the Web App before the first ROS motion.

### 7.5 Task Sequencing and Status Reporting (FR-7, FR-8)
**Purpose**
- Shows the state machine, the step order, status reporting and cancel behaviour.

**Must contain**
- States IDLE → VALIDATE → ARM_TRANSPORT → BASE_MOVE → ARM_REACH → DONE → IDLE; FAILED (robot already still, back to IDLE by itself, no retry); STOP (only from the three moving states, both robots stop, manual reset via `/centaurus/reset`) (`core/state_machine.py`).
- `TaskRunner` (pure Python) runs the steps behind `ArmClient` / `BaseClient`; each step starts only after the previous one completed; the arm goal is recomputed from the measured stop pose (FR-7) (`core/task_runner.py`).
- Step timeouts: arm 60 s, base fallback 300 s; on a timeout the runner reads `ArmStatus.moving` / `BaseStatus.moving` before cancelling: still moving → STOP, standing still → FAILED (ADR-007, rule of 18 Nov).
- TaskStatus at 2 Hz in every state (≥ 1 Hz required); `task_server` logs its own end-effector estimate (odometry + FK) at DONE for comparison with the external measurement.
- Cancel: operator cancels the ExecuteTask goal; both robots stop, pending goals discarded, reset required (FR-8, SR-4).
- Results: test_cancel 10/10, both stopped 0.12–0.24 s after the cancel; test_task 10/10 (max 1.5 cm, ≤ 0.49°); test_soak 30.3 min, 39/39 tasks after two fixes (D-30, D-31).
- Tests: `test_state_machine.py`, `test_task_runner.py`, `test_task_server_node.py` in `centaurus_coordinator/test/`.

**Key facts with source**
- State machine and step timeouts — src: CLAUDE.md §5@2f89cf1; packages/centaurus_coordinator/centaurus_coordinator/core/state_machine.py@2f89cf1 [C]
- Status rate 2 Hz, timeouts 60 s / 300 s — src: packages/centaurus_bringup/config/common.yaml@2f89cf1 [C]
- test_cancel 10/10, 0.12–0.24 s — src: results/2026-11-19/README.md@2f89cf1 [V]
- First soak run failed after 7.4 min, causes fixed — src: results/2026-11-19/README.md@2f89cf1, docs/DECISIONS_2026-11-19.md D-30, D-31@2f89cf1 [V]
- Cancel on the physical robots — src: [OPEN] (hardware test plan P3)

**Figures and tables**
- Figure: state diagram with transitions and the events that cause them.
- Figure: timeline of one test_task trial (state, base speed, arm moving) from the CSV.

**Covers**
- FR-7, FR-8, SR-4, NFR-2, SD5.5, O-3, M6

**[OPEN] data still needed**
- [OPEN] test_cancel --target real, 10 trials with the platform lifted — owner: Hof — by: 1 Dec

**Writing notes**
- 1.5–2 pages. Use the agreed state names exactly. Pitfall: FAILED and STOP differ (no reset vs reset); explain once.

### 7.6 Safety Functions in Software (SR-3, SR-5, SR-6)
**Purpose**
- Shows each software safety function, where it is implemented, how it is tested and what remains to show on hardware.

**Must contain**
- SR-3 translation: base commands above 0.1 m/s (norm of x, y) refused with a reason (`centaurus_base/core/limits.py:check_command`); hard per-axis limit 0.1 m/s and 0.1 rad/s in the wheel controller via `robot.yaml` (ADR-012, applied in the sim, R100-0135 open).
- SR-3 rotation: translation and rotation limits apply separately (decided 18 Nov); `config_schema` refuses a start when ω_max × (distance arm axis–rotation centre + reach) > 0.1 m/s; ω_max to be lowered to about 0.09 rad/s once the arm position is confirmed (S9).
- SR-3 arm: moves under 8 s refused; Web App speed limit still to set (OPEN-5).
- SR-5: base watchdog latches on missing heartbeat (0.5 s), stale odometry (0.5 s), e-stop, Wi-Fi link loss, shutdown (`core/watchdog.py`); Kinova link check: ArmStatus goes silent when the last complete arm joint state is older than 0.3 s (`core/link_check.py`); operator heartbeat from the laptop, timeout 0.5 s (PR #44); stop budget of the operator chain checked to fit 1 s (PR #49, S8a).
- SR-6: `base_interface` refuses motion unless ArmStatus reports the transport posture and is fresh (0.5 s) (`core/arm_interlock.py`); transport check per joint ±0.05 rad (`core/transport_check.py`).
- SR-4: after STOP all pending goals are discarded and nothing moves until `/centaurus/reset` (coordinator, safety supervisor).
- Fail-safe rule from 3.8: a missing signal is a reason to stop; defence in depth: checks in coordinator and base layer.
- Evidence: L1/L2 tests (`test_limits.py`, `test_watchdog.py`, `test_arm_interlock.py`, `test_safety_supervisor.py`, `test_config_schema.py`), sim scenarios; hardware cases S8b (operator link lost, node killed, Kinova cable unplugged, task_server killed, base_interface killed) not yet run.
- Known sim limitation: stale commands do not stop the sim base; only explicit zeros do (ADR-012); on the robot the 0.1 s `reference_timeout` should stop it — to show on the lifted robot.

**Key facts with source**
- Refusal above 0.1 m/s — src: packages/centaurus_base/centaurus_base/core/limits.py@2f89cf1 [C]
- Translation and rotation separate; rotation start check — src: docs/specification/README.md item 3@2f89cf1 [D]
- Watchdog inputs and timeouts — src: packages/centaurus_base/centaurus_base/core/watchdog.py@2f89cf1, common.yaml@2f89cf1 [C]
- Operator stop chain fits 1 s — src: git log main `f178b47` (PR #49) [C]
- Hard limit applied in the sim only — src: ADR-012 status [D]
- S8b connection-loss cases — src: docs/2026-11-24_hardware_test_plan.md@2f89cf1 [D]
- S8b results — src: [OPEN]

**Figures and tables**
- Table: safety function, requirement, implementation (file:function), test (file), sim evidence, hardware evidence [OPEN].
- Figure: stop chain from each trigger to zero wheel speed with the time budget (≤ 1 s).

**Covers**
- SR-3, SR-4, SR-5, SR-6, FR-8, O-3, M6, R-10

**[OPEN] data still needed**
- [OPEN] S8b connection-loss cases on the lifted platform, ≥ 10 trials each, time to zero wheel speed — owner: Hof — by: 1 Dec
- [OPEN] Evidence for "commands above the safety limits refused in 10 of 10 trials" (O-3 / M6 measure) as a test record — owner: Rico — by: 1 Dec
- [OPEN] Lowered ω_max (S9) once the arm position is known, in `common.yaml` and the hard limit — owner: Hof — by: 1 Dec

**Writing notes**
- 2–2.5 pages. This section is read by the safety reviewers: every claim with a test file. Repeat the hardware safety rules. Pitfall: the hard limit on R100-0135 is not applied yet; do not claim it.

### 7.7 Simulation/Hardware Deployment Switch (FR-2)
**Purpose**
- Shows that one launch argument selects the target without code changes, and how the software is deployed to the onboard computer.

**Must contain**
- `centaurus.launch.py` arguments: `target` (sim / real), `mount` (attached / unattached; unattached only for real), `rviz`, `nodes`; loads `common.yaml` + `sim.yaml` or `real.yaml` (+ `real_unattached.yaml` / `mount_attached.yaml`); sets `use_sim_time` only for sim.
- `centaurus_sim.launch.py` starts the Digital Twin: headless Gazebo, Clearpath stack from the setup in Git, ground-truth bridge, `move_group`, then the nodes with `target:=sim`; no Nav2, no relay (D-11, D-15, D-16).
- `sim.yaml` and `real.yaml` have the same keys (bringup test, FR-2); empty names mean TODO VERIFY, and `config_schema` refuses to start with an empty required name or a 0.0 geometry placeholder.
- Real configuration still open: `ik_service`, `fk_service`, `state_validity_service`, `moveit_group`, `cmd_frame_id` empty; arm base x, y, Ridgeback top height 0.0; `named_poses_verified: false`.
- Deployment (ADR-008): build on the onboard computer from a commit that passed in the Digital Twin (VR-1); source archive made with `git archive` on the laptop VM because the robot cannot clone the private repository; overlay on the Clearpath / Kortex workspaces; started by a human with `target:=real mount:=attached rviz:=false`; never from CI.
- Robot and laptop built from the same commit (`centaurus_interfaces` type hashes must match).

**Key facts with source**
- Launch arguments and config loading — src: packages/centaurus_bringup/README.md@2f89cf1, launch/centaurus.launch.py@2f89cf1 [C]
- Same keys sim/real, refusal on placeholders — src: packages/centaurus_bringup/test/test_bringup_config.py@2f89cf1 [C]
- Open real.yaml entries — src: packages/centaurus_bringup/config/real.yaml@2f89cf1 [C]
- git archive deployment and launch command — src: docs/2026-11-24_lab_software_on_robot.md@2f89cf1 [D]
- First start of our nodes on R100-0135 — src: [OPEN] (lab checklist P0, not run)

**Figures and tables**
- Table: parameter file, loaded when, examples of keys that differ between sim and real.
- Figure: deployment path laptop VM → archive → onboard computer → overlay → launch.

**Covers**
- FR-2, VR-1, FR-1, SD5.6, D6, O-3, O-4

**[OPEN] data still needed**
- [OPEN] P0 record: nodes running on R100-0135 with `target:=real`, statuses seen from the laptop, commit hash — owner: Hof — by: 27 Nov

**Writing notes**
- 1.5 pages. Pitfall: the sim and real namespaces differ (`r100_0000` / `r100_0135`), and on the real robot the arm has its own controller manager under `manipulators/`; this is configuration, not code.

# 8. D6 – Simulation Validation of the Combined System (O-4)

### 8.1 Model of the Kinova Mounted on the Ridgeback
**Purpose**
- Describes the Digital Twin model (what is modelled, from which source) and where it differs from the real mounted robot.

**Must contain**
- Model source: Clearpath setup `packages/centaurus_bringup/clearpath/sim/robot.yaml` in Git, generated per user into `~/.ros/centaurus/clearpath_sim/` (D-11); Gazebo warehouse world, spawn at (0, 0, 0); namespace `/r100_0000`.
- Arm mounted with `parent: default_mount`; the inherited `parent_link: top_link` was ignored by `clearpath_config` 2.9.6 (ADR-008); `default_mount` is 0.295 m above `chassis_link`, `top_link` 0.015 m — the 0.28 m difference of OI-07.
- Sim geometry from TF and Gazebo (D-14): arm base on `base_link` (x = y = 0), arm base 0.321 m above the floor, `ridgeback_top_height_m` 0.296 m, plate thickness 25 mm (`t_mount_m`).
- Real geometry differs: Assem39 (preliminary, not confirmed) places the arm axis 211.25 mm from the Ridgeback model origin along one horizontal axis; the real values are 0.0 placeholders and the real configuration refuses to start (OI-07).
- Not in the model: the mounting plate as a collision body and the parts on it (D-19); 11 Ridgeback links without collision geometry; the Kinova gripper (not used).
- Own twist_mux input `centaurus/cmd_vel` (priority 5) and the wheel-controller limit ±0.1 per axis are part of the sim model (ADR-012).
- Known model behaviour: the sim base keeps its last velocity when commands stop (only explicit zeros stop it, ADR-012); Gazebo odometry is nearly perfect (sim-to-real gap, 3.6).

**Key facts with source**
- Sim setup in Git, generated per user — src: ADR-014 §2; packages/centaurus_bringup/README.md@2f89cf1 [C]
- `parent` vs `parent_link`, 0.28 m — src: ADR-008; CLAUDE.md §8@2f89cf1 [V]
- Sim geometry values 0.321 m, 0.296 m — src: docs/DECISIONS_2026-11-19.md D-14@2f89cf1 [V]
- Assem39 reading 211.25 mm, not confirmed — src: docs/hardware/README.md@2f89cf1 [D]
- Plate not in the collision model — src: docs/DECISIONS_2026-11-19.md D-19@2f89cf1 [D]
- Real mount offset and height — src: [OPEN] (Assem39 STEP export)

**Figures and tables**
- Figure: Gazebo / RViz screenshot of the mounted model with the frames `base_link`, `default_mount`, `arm_0_base_link`, `arm_0_end_effector_link`.
- Table: geometry item, sim value, real value [OPEN], source.

**Covers**
- O-4, D6, M7, FR-2, FR-6, VR-1, MR-3, OI-07

**[OPEN] data still needed**
- [OPEN] Assem39 STEP export into `docs/hardware/` and the confirmed mount x, y, yaw and top height — owner: Gielen — by: 27 Nov
- [OPEN] Digital Twin rerun with the real mount offset once known (VR-1: same settings as on the hardware) — owner: Lartey — by: 1 Dec

**Writing notes**
- 1.5 pages. Pitfall: the sim results of 19 Nov use the arm on the rotation centre; say so next to every sim number that depends on geometry.

### 8.2 Test Procedure
**Purpose**
- Describes how each scenario is run and judged in the Digital Twin, so that the same procedure can be repeated on the hardware.

**Must contain**
- Scenario scripts in `centaurus_tests/scenarios/`: `test_arm_poses`, `test_base_goals`, `test_task`, `test_cancel`, `test_parallel`, `test_soak`, plus `moveit_gate` and the sysid tools; each writes CSV + Markdown via `centaurus_tests.report.ScenarioReport`.
- The scripts act as the operator: they read all names from the installed bringup YAML of the target, publish the operator heartbeat, and return the robot to the start between trials, which is not graded (D-23).
- VR-2 in the sim: position error against the Gazebo pose of the flange; tool axis tilt and heading from the Gazebo orientation; heading not judged for target axes within 5° of vertical (D-24). On the robot the script asks for the external measurement.
- Pass criteria from V1.4: repeatable functions ≥ 10 trials, ≥ 80 %; coordinated task ≥ 8/10 inside a 10 cm sphere and ≤ 5° in its angle to the XY plane and to the YZ plane; NFR-2 30 min of repeated tasks without a crash.
- test_cancel: stop time measured from the statuses and checked against Gazebo; test_soak verdict "no crash" (D-26); test_parallel FR-1 with SR-6 (D-25).
- VR-1: every command runs in the Digital Twin with the same commit and parameter files before it is used on hardware; the commit hash goes into each record (hardware test plan).
- Written test procedure per requirement (VR-2 first sentence) — the procedures exist as scripts and READMEs; a written procedure document per test [OPEN].

**Key facts with source**
- Scenario list and report format — src: packages/centaurus_tests/README.md@2f89cf1, results/2026-11-19/README.md@2f89cf1 [C]
- Scripts act as operator, reset between trials — src: docs/DECISIONS_2026-11-19.md D-23@2f89cf1 [C]
- VR-2 against the Gazebo flange pose — src: docs/DECISIONS_2026-11-19.md D-24@2f89cf1 [C]
- VR-2 criterion — src: docs/specification/Specification_V1.4.md §5.4@2f89cf1 [D]
- Written test procedure documents — src: [OPEN]

**Figures and tables**
- Table: scenario, requirement, trials, criterion, measured quantity, source of truth (Gazebo / external).

**Covers**
- VR-1, VR-2, NFR-2, FR-1, FR-7, FR-8, O-4, D6

**[OPEN] data still needed**
- [OPEN] Written test procedures for test_task, test_cancel, test_soak, test_parallel (one page each, same as for the hardware runs) — owner: Rico — by: 1 Dec

**Writing notes**
- 1.5 pages. Keep the procedure target-neutral; the hardware differences (external measurement, phone-app heading) are stated once and reused in 9.5.

### 8.3 Results (VR-2, NFR-2)
**Purpose**
- Reports the Digital Twin results against O-4 and M7.

**Must contain**
- test_task: 10/10 inside the VR-2 tolerance (first run max 1.6 cm; final code max 1.5 cm, tool axis ≤ 0.49°), measured against the Gazebo pose.
- test_soak: first run failed after 7.4 min (a half-turn refusal, then a base stop on a late ArmStatus → D-30, D-31); final run 30.3 min, 39/39 tasks, no crash, memory flat (NFR-2 met in the sim).
- test_cancel 10/10, both stopped 0.12–0.24 s after the cancel, STOP + reset required.
- test_arm_poses 10/10, every path collision-checked, 5 s request refused; test_base_goals 10/10 (30 goals); test_parallel 5/5.
- MoveIt gate: 39/40 with 8 roll angles, 40/40 with the fallback grid (D-29); a first gate run stopped on a service timeout without a file.
- Sysid S1/S2 in the sim as the reference for the real runs: gain 1.0, τ 0.01–0.07 s, dead time 0.06–0.10 s.
- O-4 status: both measures met in the Digital Twin on 19 Nov (merged 23 Nov); formal M7 acceptance by the supervisors (27 Nov) [OPEN].
- Limitations: sim geometry (arm on the rotation centre), perfect odometry, CPU load of the sim VM (load ~10 during scenarios); a result in the Digital Twin proves the logic, not the real tolerance (3.6).

**Key facts with source**
- All scenario results — src: results/2026-11-19/README.md@2f89cf1 [V]
- Soak failure causes and fixes — src: docs/DECISIONS_2026-11-19.md D-30, D-31@2f89cf1 [V]
- MoveIt gate — src: results/2026-11-19/moveit_gate/moveit_gate.md@2f89cf1 [V]
- Sim load during scenarios ~10 — src: CLAUDE.md §8@2f89cf1 [V]
- M7 acceptance — src: [OPEN]

**Figures and tables**
- Table: scenario, criterion, result, pass (from results/2026-11-19/README.md).
- Figure: test_task position error per trial (bar chart, 10 trials, 10 cm line); data `results/2026-11-19/test_task/`.
- Figure: soak timeline (tasks completed over 30 min).

**Covers**
- O-4, M7, VR-2, NFR-2, FR-7, FR-8, FR-1, D6

**[OPEN] data still needed**
- [OPEN] L3 rerun of test_task, test_cancel, test_soak on the release commit (the 19 Nov runs predate PR #49 and #50) — owner: Lartey — by: 5 Dec
- [OPEN] M7 accepted by the supervisors (date, minutes) — owner: Rico — by: 27 Nov

**Writing notes**
- 1.5–2 pages. Report the failed first soak run; it shows the test found real bugs. Do not round 1.5 cm to "about 1 cm".

# 9. D7 – Physically Integrated System (O-5)

### 9.1 Mounting Plate: Concepts, Design and Calculations (MR-1 to MR-5)
**Purpose**
- Shows how the plate was designed and why it is strong, stiff and stable enough.

**Must contain**
- Starting point: the Spring 2026 plate concept and its modal analysis, which showed rigid-body modes near 0 Hz (OI-18) and is redone with fixed supports and 8.2 kg.
- Concepts considered and the selection criteria (MR-1 existing mounting points only, no drilling without written approval) [OPEN].
- Final design (5 Nov, SOLIDWORKS, Gielen): disc Ø 185 mm × 25 mm, 1 mm edge fillets; 2 × Ø 17.5 mm through holes with Ø 30.71 × 10 mm counterbores for M16 hex bolts at (0, ±68.75) mm, 137.5 mm apart; 4 × Ø 5.5 mm countersunk holes on a Ø 83.0 mm circle.
- MR-2 strength: load cases (arm weight 8.2 kg, arm fully extended, base braking), safety factor ≥ 2 for every part and bolt [OPEN].
- MR-3 position and tipping: arm as close to the platform centre as possible; Assem39 reading 211.25 mm from the model origin (not confirmed); tipping analysis with the arm extended while braking (ADR-008 S10) [OPEN].
- MR-4 bolts secured, torque recorded, checked after each session [OPEN values].
- MR-5 stiffness (Should): modal / stiffness result [OPEN].
- Material and manufacturing method [OPEN].

**Key facts with source**
- Plate geometry — src: docs/hardware/README.md "Plate geometry"@2f89cf1 (STEP read) [D]
- Drawing and STEP of 5 Nov — src: docs/hardware/2026-11-05_mounting_plate.pdf, .step@2f89cf1 [D]
- Assem39 reading 211.25 mm, arm model 6-DOF in the assembly — src: docs/hardware/README.md@2f89cf1 [D]
- Kinova 8.2 kg, reach 902 mm — src: Draft §3.3 (Kinova Gen3 User Guide R07) [D]
- OI-18 modal analysis issue — src: Draft §5.5 [D]
- Calculations, safety factors, torque values — src: [OPEN]

**Figures and tables**
- Figure: plate drawing (from the PDF) and the assembly view on the Ridgeback.
- Table: load case, load, stress / force, allowable, safety factor (MR-2).
- Table: MR-1 … MR-5, method (A / I), result, status.

**Covers**
- MR-1, MR-2, MR-3, MR-4, MR-5, O-5, D7, M5, OI-07, OI-18

**[OPEN] data still needed**
- [OPEN] Plate concepts considered and selection rationale — owner: Gielen — by: 1 Dec
- [OPEN] MR-2 strength calculation with safety factor ≥ 2 for every part and bolt — owner: Gielen — by: 1 Dec
- [OPEN] MR-3 tipping analysis (arm extended, platform braking) and approval (ADR-008 S10) — owner: Gielen — by: 1 Dec
- [OPEN] MR-5 modal analysis redone with fixed supports and 8.2 kg (OI-18) — owner: Gielen — by: 1 Dec
- [OPEN] Plate material and bolt torque values (MR-4) — owner: Gielen — by: 27 Nov

**Writing notes**
- 2–3 pages plus drawings. Calculations go in Appendix O; here only the results. Pitfall: the assembly contains the 6-DOF Gen3 model; do not take arm geometry from it.

### 9.2 Manufacturing and Fitting
**Purpose**
- Records how the plate was made and fitted, and the checks done at fitting.

**Must contain**
- M5: drawings and calculations released to the workshop (planned 6 Nov, drawing dated 5 Nov) and the release date [CHECK].
- Manufacturing in the ENIT workshop (conditional item: workshop capacity confirmed in writing, V1.4 §6.2); completion expected 26 Nov (V1.4 additional notes).
- Fitting in week 48: sequence, bolts, torque, photos; MR-1 inspection (no drilling, existing mounting points only); MR-4 torque record.
- Measured result after fitting: arm base position and height on the real robot, entered into `real.yaml` and the Clearpath `robot.yaml` (`xyz` / `rpy`) — same values in both (ADR-008 step 3).
- Problems found at fitting and their fixes [OPEN].
- Result slots: date fitted, who, torque per bolt [N·m], inspection pass / fail.

**Key facts with source**
- Workshop condition — src: docs/specification/Specification_V1.4.md §6.2@2f89cf1 [D]
- Completion expected 26 Nov — src: docs/specification/Specification_V1.4.md "Additional notes"@2f89cf1 [D]
- Same geometry in robot.yaml and common/real.yaml — src: ADR-008 plan step 3 [D]
- Fitting record — src: [OPEN]

**Figures and tables**
- Photo series: plate, plate on the Ridgeback, arm mounted.
- Table: bolt, size, torque [N·m], secured by, checked after session (MR-4).

**Covers**
- MR-1, MR-4, MR-6, M5, M8, O-5, D7

**[OPEN] data still needed**
- [OPEN] Written workshop capacity confirmation and M5 release date — owner: Gielen — by: 27 Nov
- [OPEN] Fitting record with photos, torques and measured mount position — owner: Gielen — by: 1 Dec

**Writing notes**
- 1 page plus photos. Safety: arm power off and arm supported during fitting (no brakes).

### 9.3 Electrical and Computing Concept (Power, Cabling, Control Computer)
**Purpose**
- Describes the power supply, the cabling between arm and platform and the computer that controls both robots (DR-3 content).

**Must contain**
- Control computer: the Ridgeback onboard computer runs the Kinova driver (Route B) and the coordination software; no extra computer (V1.4 §8.3, FR-1).
- Measured load on 19 Nov with the arm driver: about 25 % CPU, load 2.7, `ros2_control_node` about 45 % of one core; arm controller manager at 1000 Hz with about one overrun per second (hardware write 0.9–1.4 ms) and no real-time priority (OI-22).
- Boot time: Clearpath generation with the arm takes about 90 s (self-collision matrix ~85 s); `TimeoutStartSec=300` drop-in added; every boot about 1.5 min longer.
- Arm network: Ethernet cable to the Netgear switch on the robot network, arm at 192.168.131.40; tethered long cable until the plate is fitted (taped, outside the arm's reach).
- Power: on the table the arm has its own supply; supply from the platform battery must be measured before the first connection (MR-6); arm power and stop concept for the mounted system are OPEN-3 (no brakes: cutting power drops the arm).
- Cable routing on the plate: secured, not blocking the arm, not touching the floor (MR-6) [OPEN design].
- Router location (on the robot or in the lab) still undecided (MR-6, V1.4 §6.2 conditional item).
- Onboard computer model and CPU [CHECK: the 19 Nov record says "i3"].

**Key facts with source**
- CPU load, overruns, no RT priority — src: docs/2026-11-19_kinova_on_ridgeback_network.md "Results 19 Nov", finding 1@2f89cf1 [V]
- Start timeout drop-in and boot delay — src: docs/2026-11-19_kinova_on_ridgeback_network.md step 5@2f89cf1 [V]
- Onboard computer controls both robots — src: docs/specification/Specification_V1.4.md §8.3, additional notes@2f89cf1 [D]
- Power measurement before first connection — src: docs/specification/Specification_V1.4.md MR-6@2f89cf1 [D]
- Battery 25.4 V on 10 Nov — src: docs/Ridgeback_R100-0135_ROS2_Interface.md §6 row 2@2f89cf1 [V]
- Arm supply from the Ridgeback (voltage, current, connector) — src: [OPEN]

**Figures and tables**
- Figure: wiring diagram (battery → arm supply, Ethernet arm → Netgear switch → onboard computer, Wi-Fi → router, e-stop circuits).
- Table: computer load measured (idle, with arm driver, with our nodes [OPEN], with MoveIt [OPEN]).

**Covers**
- MR-6, FR-1, SR-4, SR-5, DR-3, NFR-3, O-5, D7, OI-22

**[OPEN] data still needed**
- [OPEN] Measurement of the platform battery supply for the arm and the power wiring design — owner: Gielen — by: 1 Dec
- [OPEN] Cable routing design on the plate (MR-6) — owner: Gielen — by: 1 Dec
- [OPEN] Onboard computer load with our nodes and with MoveIt running — owner: Hof — by: 27 Nov
- [OPEN] Decision on the router location (on the robot or in the lab) — owner: Hof — by: 1 Dec

**Writing notes**
- 1.5–2 pages. This section is part of the DR-3 handover; keep the "how to undo" of each robot change.

### 9.4 Extended Operation & Safety Guidelines (SR-2)
**Purpose**
- Presents the extended safety guidelines for the combined system and their approval status.

**Must contain**
- `docs/SAFETY.md` version 0.2-draft of 13 Nov 2026, status "DRAFT, not approved"; it extends V0.1 (Spring 2026, 19 Jun 2026), which stays binding (SR-1), and never relaxes it.
- Operating modes M0 simulation, M1 Kinova alone on the table, M2 Ridgeback alone, M3 both side by side, M4 arm mounted; M3 and M4 need the signed section 0.
- Hard limits: Ridgeback ≤ 0.1 m/s; rotation ≤ 0.2 rad/s in M2, 0.1 rad/s proposed for M3/M4 (OPEN-2); Kinova ≥ 8 s per motion (procedures use 15 s); Web App speed limit (OPEN-5); refuse, never clip.
- Zones: Z1 arm reach + margin, Z2 box 345 × 185 cm, Z3 for the mounted robot still to define (OPEN-1).
- Roles: operator, checker (two-person rule), safety person with the hand on the e-stop only; at least two people, three when anything moves on the floor or the arm moves.
- Stop concept: Ridgeback e-stop stops the wheels only; Kinova e-stop cuts arm power and the arm drops (no brakes); software cancel; no shared stop chain for the mounted system yet (OPEN-3).
- Session procedure before / during / after (SR-1); draft Kinova start-up §6.4 (19 Nov) for review; mounted-system rules §7 (SR-6, no extension while driving until the tipping analysis is approved).
- ADR-008 safety review checklist (stop concept, arm power, tethered set-up as M1, SR-5 timing, SR-3 with the arm mounted, Web App limit, `move_group` never executes) and conditions S1–S10 used as gates in the hardware test plan.
- Approval status: section 0 not signed by Louge, Benoussaad, Rico [OPEN]; open points OPEN-1 … OPEN-6.

**Key facts with source**
- Status, version, modes, limits, zones, roles — src: docs/SAFETY.md §0–§4@2f89cf1 [D]
- Stop concept and OPEN-3 — src: docs/SAFETY.md §5@2f89cf1 [D]
- Open points OPEN-1 … OPEN-6 — src: docs/SAFETY.md §9@2f89cf1 [D]
- Safety review checklist — src: ADR-008 "Safety review checklist" [D]
- Gates S1–S10 per phase — src: docs/2026-11-24_hardware_test_plan.md "Gates"@2f89cf1 [D]
- Supervisor approval — src: [OPEN]

**Figures and tables**
- Table: mode, what moves, zone, approval needed, status.
- Figure: zone layout Z1 / Z2 / Z3 on the lab floor.
- Table: OPEN-1 … OPEN-6 with decision and date.

**Covers**
- SR-1, SR-2, SR-3, SR-4, SR-5, SR-6, MR-3, MR-6, VR-1, O-5, M5, D7

**[OPEN] data still needed**
- [OPEN] Close OPEN-1 (Z3 and first mounted motion), OPEN-3 (stop concept), OPEN-4 (Kinova e-stop test), OPEN-6 (session record form) — owner: Rico — by: 27 Nov
- [OPEN] Close OPEN-2 (rotation limit for M3/M4) — owner: Rico — by: 27 Nov
- [OPEN] Section 0 signed by both technical supervisors and the safety owner (SR-2) before the first M3 session — owner: Rico — by: 27 Nov
- [OPEN] Review and accept the draft Kinova start-up §6.4 — owner: Rico — by: 27 Nov

**Writing notes**
- 2 pages; full guidelines in Appendix J. Update `docs/SAFETY.md` §10, which still calls V1.4 a "draft". Repeat: one person only on the e-stop, two-person rule, Digital Twin first, the Kinova has no brakes.

### 9.5 Unattached and Mounted Tests
**Purpose**
- Reports the hardware tests of the coordination software, from the arm alone to the mounted robot on the floor (L4).

**Must contain**
- Done so far: Kinova driver from Docker on the real arm (13 Nov, Zero and Retract, trials not logged); Kinova on the Ridgeback network with the driver on the onboard computer (19 Nov, no motion); Test #4 of the base.
- Plan with phases and gates (hardware test plan, 23 Nov): P0 software on the robot, nothing moves; P1 arm alone through `arm_interface` (M1); P2 base alone on blocks (M2); P3 both together with the platform lifted (M3); P4 mounted on the floor (M4).
- P1 criteria: test_arm_poses --target real, ≥ 8/10, every move ≥ 8 s, 5 s request refused with a reason, success only after controller confirmation. Result slots: trial 1–10 pass / fail, duration [s], reached vs commanded joints [rad].
- P2 criteria: sysid S1/S2/S4 recorded; test_base_goals --target real stop criterion reached from odometry, commands ≤ 0.1 m/s, zero burst on stop. Result slots: gain, τ, dead time per axis.
- P3 criteria: test_cancel both stop ≤ 1 s, STOP + reset (10 trials); S8b connection-loss cases ≥ 8/10 each; test_parallel 5/5 with SR-6. Result slots: time to zero wheel speed [s] per trial.
- P4 criteria: test_task --target real ≥ 8/10 with the end effector inside a 10 cm sphere and the tool axis ≤ 5° (tilt from FK, heading from the phone-app base heading + FK), measured externally from floor marks; test_soak 30 min without crash and without connection loss (NFR-2, NFR-3). Result slots: trials 1–10 pass / fail, EE position error [cm], tilt error [°], heading error [°]; soak duration, tasks, drops.
- Go / no-go for Route B on 27 Nov (ADR-008): fall back to Route A if steps 6–7 fail.
- Each session: record with date, commit hash, people and roles, mode, e-stop checks before and after (SR-1); results into `results/<date>/`.

**Key facts with source**
- Phases, criteria and gates — src: docs/2026-11-24_hardware_test_plan.md@2f89cf1 [D]
- 13 Nov container test — src: docs/2026-11-13_kinova-docker-real-arm.md@2f89cf1 [V]
- 19 Nov network and driver, no motion — src: docs/2026-11-19_kinova_on_ridgeback_network.md@2f89cf1 [V]
- Go / no-go rule — src: ADR-008 "Go / no-go (27 Nov)" [D]
- Any L4 result of the coordination software — src: [OPEN]

**Figures and tables**
- Table per phase: trial, result, measured values, notes (empty slots now).
- Table: VR-2 on the mounted robot, trials 1–10: EE position error [cm], tilt [°], heading [°], pass if ≥ 8/10 inside 10 cm and ≤ 5°.

**Covers**
- FR-1 … FR-8, SR-1 … SR-6, NFR-2, NFR-3, VR-1, VR-2, O-5, M8, D7

**[OPEN] data still needed**
- [OPEN] P1 results (arm through arm_interface, 10 trials) — owner: Lartey — by: 27 Nov
- [OPEN] P2 results (base on blocks, sysid and goals) — owner: Lartey — by: 1 Dec
- [OPEN] P4 results (mounted task 10 trials, external measurement, 30-min soak) — owner: Rico — by: 8 Dec
- [OPEN] Go / no-go decision of 27 Nov recorded in ADR-008 — owner: Hof — by: 27 Nov
- [OPEN] Floor-mark method and measurement uncertainty compared with the 10 cm sphere — owner: Rico — by: 1 Dec

**Writing notes**
- 2–3 pages. Every physical result with commit hash and session record. Safety box: platform ≤ 0.1 m/s (resultant), arm tip ≤ 0.1 m/s during rotation, Kinova ≥ 8 s, one person only on the e-stop, two-person rule, SR-2 approval before M3 / M4, no brakes on the Kinova, Digital Twin first (VR-1).

# 10. D8 – Documentation and Handover Package (O-6)

### 10.1 Setup Guide and Operator Guide
**Purpose**
- Describes the updated guides required by DR-1 and how they were checked.

**Must contain**
- DR-1: updated setup guide and operator guide covering start-up, shutdown and recovery after a failure; known errors of the old guides corrected; both checked by a team member who did not write them.
- Existing material the guides are built from: README.md "Rebuilding the environment", `setup.sh`, `packages/centaurus_bringup/README.md` (commands, Clearpath setup), `docs/2026-11-24_lab_software_on_robot.md` (deployment), `docs/SAFETY.md` §6 (session procedure), `scripts/lab/` (`ridgeback manual` tool).
- Errors of the inherited guides (draft 5.1, 13 entries) and where each is corrected (OI-10 partly: corrected in `setup.sh`).
- Recovery after a failure: STOP + `/centaurus/reset`, e-stop reset button at the rear of the Ridgeback, Clearpath services restart after the Wi-Fi gets its address (draft 5.3), restoring `/etc/clearpath` from the 19 Nov backup.
- Review by a non-author: who, date, findings [OPEN].

**Key facts with source**
- DR-1 wording — src: docs/specification/Specification_V1.4.md §5.4@2f89cf1 [D]
- Rebuild steps — src: README.md "Rebuilding the environment"@2f89cf1 [D]
- Deployment checklist — src: docs/2026-11-24_lab_software_on_robot.md@2f89cf1 [D]
- Manual driving tool — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md finding 5@2f89cf1 [V]
- Updated setup guide and operator guide documents — src: [OPEN]

**Figures and tables**
- Table: guide, content (start-up, shutdown, recovery), author, reviewer, date checked.

**Covers**
- DR-1, NFR-1, SR-1, O-6, D8, M9, OI-10

**[OPEN] data still needed**
- [OPEN] Updated setup guide and operator guide written — owner: Rico — by: 5 Dec
- [OPEN] Both guides checked by a non-author, findings recorded — owner: Rico — by: 8 Dec

**Writing notes**
- 1 page; full guides in Appendices K and L. Pitfall: inherited guides describe ROS 1 / ESP32; never copy their commands.

### 10.2 Repository and Docker Image
**Purpose**
- Shows what is handed over in the repository and the Docker image, and how a new team rebuilds the environment (DR-2, NFR-1).

**Must contain**
- One repository `jsh2003/centaurus-env` (private): `packages/` with six packages, each with a README in English (DR-2); `docs/` (ADRs, records, specification, tests, hardware); `results/`; `config/`; `scripts/`; `centaurus.repos`; `setup.sh`; `Dockerfile.kinova`; `CLAUDE.md` with the project context.
- CI on GitHub Actions (build, linters, L1/L2 tests, never deploys); planned L3 nightly runner and CD image on a version tag not set up.
- History: 79 commits on main since 12 Sep, pull requests #4 … #50, commit names after SD and requirement.
- NFR-1: a non-author sets up the environment from the repository and the guide on two different computers [OPEN].
- Docker image of the development environment (D8) [OPEN]; Kinova driver image `Dockerfile.kinova` (bench).
- Transfer to the LGP: owner of the repository after the semester, access for the next team [OPEN].
- Known inconsistencies to fix before handover: README "Known limitations" still mentions the ESP32 address; `centaurus_tests` has both `doubles/` and `mocks/` with the same module names [CHECK whether `mocks/` is obsolete].

**Key facts with source**
- Repository contents — src: README.md "Contents"@2f89cf1 [V]
- Six package READMEs — src: packages/*/README.md@2f89cf1 [V]
- CI scope — src: .github/workflows/ci.yml@2f89cf1 [C]
- 79 commits on main — src: git log main@2f89cf1 [V]
- Duplicate `doubles/` and `mocks/` modules — src: packages/centaurus_tests/centaurus_tests/@2f89cf1 [C]
- NFR-1 rebuild record — src: [OPEN]

**Figures and tables**
- Figure: repository tree (top two levels).
- Table: NFR-1 rebuild: computer, OS, who, date, time taken, problems.

**Covers**
- DR-2, NFR-1, DR-3, O-6, D8, M9, SD5.6

**[OPEN] data still needed**
- [OPEN] NFR-1 rebuild by a non-author on two different computers, with record — owner: Lartey — by: 8 Dec
- [OPEN] Repository transfer / access for the LGP and the next team decided — owner: Lartey — by: 10 Dec
- [OPEN] Fix README "Known limitations" (ESP32) and remove or document `centaurus_tests/mocks/` — owner: Lartey — by: 5 Dec

**Writing notes**
- 1.5 pages. Repository is private and contains team e-mails and a cost estimate (`docs/specification/README.md`); do not publish it.

### 10.3 Updated Test & Verification Report
**Purpose**
- Describes the updated Test & Verification Report that replaces V0.1 of the Spring 2026 team.

**Must contain**
- Inherited: Test & Verification Report V0.1 with Tests #1 (Kinova), #2 (Ridgeback, ROS 1), #3 (simulation).
- New records: Test #4 (Ridgeback on ROS 2, V1.1, concluded 18 Nov, pass with observations); Kinova container test (13 Nov); Kinova on the Ridgeback network (19 Nov); Test #3 cloud baseline (20 Oct, results not in the repository); Digital Twin scenarios (19 Nov); hardware phases P0–P4 [OPEN].
- Structure per test: purpose, set-up, procedure, criteria, results, deviations, evidence (as the Test #4 summary).
- Every "Must" requirement has a test record (O-6 measure) — use the verification matrix of 11.1 as the index.
- Location: Markdown summaries in `docs/tests/`, full reports as PDF, raw data in `results/`.

**Key facts with source**
- Test #4 summary and report V1.1 — src: docs/tests/README.md@2f89cf1 [V]
- Inherited Tests #1–#3 — src: docs/tests/README.md@2f89cf1 [D]
- Scenario results — src: results/2026-11-19/README.md@2f89cf1 [V]
- Updated T&V report document — src: [OPEN]

**Figures and tables**
- Table: test, date, requirement(s), result, record location.

**Covers**
- VR-2, DR-3, O-6, D8, M9, every Must requirement

**[OPEN] data still needed**
- [OPEN] Updated Test & Verification Report covering Tests #1–#4, scenarios and P0–P4 — owner: Rico — by: 8 Dec

**Writing notes**
- 1 page; full report in Appendix M.

### 10.4 Backlog and Known Issues
**Purpose**
- Lists what the next team inherits as known issues and unfinished work.

**Must contain**
- Open items of the register (draft 5.5): OI-07 mount link, OI-09 writable source tree, OI-10 guide errors, OI-14 gripper, OI-15 R100-0136, OI-18 modal analysis, OI-19 ROS 1 disk backup, OI-20 Kinova 10 trials, OI-21 Test #3 results, OI-22 no real-time scheduling.
- Known issues from CLAUDE.md §8: stale commands do not stop the sim base; `{-2*pi}` URDF error in a Clearpath package (report upstream); 11 links without collision geometry; MoveIt built from source over apt (ABI risk); shared twist_mux input on R100-0135 until ADR-012 is applied.
- Open inputs from the 19 Nov decisions: real geometry, plate collision shapes, `Dockerfile.kinova` build, standalone-arm names for `mount:=unattached`, MoveIt names on R100-0135.
- Not done by design: `Nav2Backend` placeholders (navigation out of scope); L3 nightly runner and CD image publishing.
- Unmerged branches with proposals: `sd5.3-lidar-proximity-guard` (ADR-010, safety extension or recommendation still to decide) and `sd5.6-go-to-station`.
- Each item with owner, next step and effort estimate [OPEN effort].

**Key facts with source**
- Register OI-01 … OI-22 — src: Draft §5.5 [D]
- Known issues — src: CLAUDE.md §8@2f89cf1 [D]
- Open inputs — src: docs/DECISIONS_2026-11-19.md "Open: needs input"@2f89cf1 [D]
- LiDAR guard decision open — src: docs/specification/README.md item 9@2f89cf1 [D]
- Effort estimates for the backlog — src: [OPEN]

**Figures and tables**
- Table: ID, issue, impact, next step, owner, effort.

**Covers**
- DR-3, O-6, D8, M9, OI-xx

**[OPEN] data still needed**
- [OPEN] Decision on the LiDAR proximity guard branch (safety extension under SR-2 or recommendation) — owner: Rico — by: 5 Dec
- [OPEN] Effort estimate per backlog item — owner: Lartey — by: 8 Dec

**Writing notes**
- 1.5 pages; full list in Appendix P. Keep the register IDs of 5.5 so the reader can follow an item through the report.

# 11. Overall Validation

### 11.1 Requirements Verification Matrix
**Purpose**
- Gives one table that shows, for every requirement of V1.4, how it was verified, the evidence and the status.

**Must contain**
- All 28 requirements of V1.4 (FR-1 … FR-8, MR-1 … MR-6, SR-1 … SR-6, NFR-1 … NFR-3, VR-1, VR-2, DR-1 … DR-3) with the method from V1.4 (T, D, A, I).
- Evidence column points to a record (test file, results folder, document, session record); no evidence → "none yet".
- Status values: Met (sim), Met (hardware), Partly, Open; a requirement counts as met only when both the Digital Twin and, where required, the physical robots pass (VR-1).
- State at the time of the outline (23 Nov): software requirements met in the Digital Twin; mechanical requirements and the hardware parts of the safety and non-functional requirements open.
- O-6 measure "every Must requirement has a test record": check against this matrix before 10 Dec.
- Matrix rows (outline state, to be updated after each session) are listed under "Figures and tables".

**Key facts with source**
- Requirement list, method, owner — src: docs/specification/Specification_V1.4.md §5@2f89cf1 [D]
- Digital Twin evidence — src: results/2026-11-19/README.md@2f89cf1 [V]
- Unit / node test evidence per requirement — src: packages/*/test/*.py@2f89cf1 (requirement IDs in docstrings) [C]
- Base hardware evidence — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md@2f89cf1 [V]
- Hardware evidence of the coordination software — src: [OPEN] (P0–P4)

**Figures and tables**
- Table 11.1 Verification matrix (requirement | method | evidence | status on 23 Nov):
  - FR-1 | T | test_parallel 5/5 (sim); real P3 not run | Partly
  - FR-2 | I, D | one launch argument, same keys in sim.yaml / real.yaml (test_bringup_config.py); real start not run | Partly
  - FR-3 | T | test_target_splitter.py, test_task_frame.py; MoveIt gate 40/40; test_task 10/10 (sim) | Met (sim)
  - FR-4 | T | test_base_goals 10/10, stop pose in the MoveBase result (sim) | Met (sim)
  - FR-5 | T | test_arm_poses 10/10, success only on controller result (sim) | Met (sim)
  - FR-6 (Should) | T | path check every 0.05 rad with check_state_validity; plate not modelled; MoveIt off on the robot | Partly
  - FR-7 | T | test_task 10/10, arm goal from the measured stop pose (sim) | Met (sim)
  - FR-8 | T | TaskStatus 2 Hz; test_cancel 10/10, 0.12–0.24 s (sim) | Met (sim)
  - MR-1 | I | none yet | Open
  - MR-2 | A | none yet | Open
  - MR-3 | A | none yet (tipping analysis) | Open
  - MR-4 | I | none yet (torque record) | Open
  - MR-5 (Should) | A | none yet (modal analysis, OI-18) | Open
  - MR-6 | I, T | none yet (cabling, battery measurement) | Open
  - SR-1 | I | Test #4 sessions under V0.1; session record form OPEN-6 | Partly
  - SR-2 | I | docs/SAFETY.md 0.2-draft, section 0 not signed | Open
  - SR-3 | T, I | refusal in code and tests; 5 s arm request refused (sim); hard limit sim only; Web App limit not set | Partly
  - SR-4 | T | STOP + reset in test_cancel (sim); base e-stop buttons Test #4.5 | Partly
  - SR-5 | T | watchdog / link-check / heartbeat tests (L1/L2); lifted-platform test not run | Partly
  - SR-6 | T | test_parallel case (b), test_arm_interlock.py (sim) | Met (sim)
  - NFR-1 | T | none yet | Open
  - NFR-2 | T | test_soak 30.3 min (sim); real 30-min run not done | Partly
  - NFR-3 | T | router in use, Test #4.7 Wi-Fi 10/10; 30-min run with both robots not done | Partly
  - VR-1 | I | same commit sim → hardware rule in the test plan; per-session evidence pending | Partly
  - VR-2 | I | test_task 10/10 vs Gazebo (sim); physical 10 trials not done | Partly
  - DR-1 | I | none yet | Open
  - DR-2 | I | one repository, six package READMEs, English; handover to the LGP pending | Partly
  - DR-3 | I | none yet (handover package) | Open

**Covers**
- All requirements; O-1 … O-6; M6, M7, M8, M9

**[OPEN] data still needed**
- [OPEN] Update every row after the lab sessions P0–P4 with record links — owner: Rico — by: 9 Dec
- [OPEN] Mechanical rows MR-1 … MR-6 with analysis / inspection records — owner: Gielen — by: 8 Dec

**Writing notes**
- 2 pages (landscape table). One row per requirement, no merged rows. Use "Met (sim)" honestly; do not write "Met" before the hardware run.

### 11.2 Comparison with Objectives and Plan Achieved
**Purpose**
- States which objectives were met and which plan level (A.1 / A.2 / A.3 / B / C) the project reached.

**Must contain**
- O-1: Ridgeback test met (Test #4, 10/10 cable and Wi-Fi); guide errors listed (13); Kinova 10 trials and Test #3 RTF figures open → partly met (draft 5.5).
- O-2: migration done (9 Nov), bridge gone, router network in use; written approval of the migration plan with backup and the physical 5× FR-1 test open → partly met.
- O-3: functions ≥ 8/10 in the Digital Twin, cancel ≤ 1 s; "commands above the safety limits refused in 10 of 10 trials" needs its own record [CHECK] → met in the Digital Twin subject to that record.
- O-4: coordinated task 10/10 against the Gazebo pose, 30-min soak without crash → met in the Digital Twin (sim geometry with the arm on the rotation centre).
- O-5: plate, SR-2 approval, physical VR-2 and 30-min run without connection loss → open at the time of the outline.
- O-6: rebuild by a non-author, guides checked, test records → open.
- Plan level: Plan B needs O-1, O-2, O-3, O-4 and O-6; at 23 Nov O-3 and O-4 are met in simulation, while O-1, O-2 and O-6 are partly met → Plan B in reach, A.1 depends on P3, A.2 on the plate, A.3 on P4 and SR-2. Final level [OPEN].
- Comparison with the Spring 2026 team: they reached Plan C (their Objectives 1–3); their Objective 4 corresponds to O-2 … O-4 here.

**Key facts with source**
- Objective measures — src: docs/specification/Specification_V1.4.md §4@2f89cf1 [D]
- Plan definitions — src: docs/specification/Specification_V1.4.md §12@2f89cf1 [D]
- O-1 status — src: Draft §5.5 [D]
- O-3 / O-4 sim results — src: results/2026-11-19/README.md@2f89cf1 [V]
- Final plan level — src: [OPEN]

**Figures and tables**
- Table: objective, measure, result, status, evidence.
- Figure: plan ladder C → B → A.1 → A.2 → A.3 with the level reached marked.

**Covers**
- O-1 … O-6, Plans A.1, A.2, A.3, B, C, M3 … M9

**[OPEN] data still needed**
- [OPEN] Final plan level and objective status after the last lab session — owner: Rico — by: 9 Dec

**Writing notes**
- 1.5 pages. Same numbers as 11.1 and the Executive Summary; write 11.1 first.

# 12. Project Monitoring and Evaluation

### 12.1 Planned vs. Actual Schedule
**Purpose**
- Compares the planned milestone dates with what actually happened and explains the deviations.

**Must contain**
- M1 signed specification: 23 Sep as planned (V1.3).
- M3 (planned 23 Oct): partly met at 23 Nov; Kinova trial log and Test #3 RTF still to file (draft 5.5).
- M4 (planned 6 Nov): Ridgeback migrated 9 Nov, router installed 17 Nov (delivered later than planned), Kinova on the robot network 19 Nov; physical FR-1 test open.
- M5 (planned 6 Nov): plate drawing dated 5 Nov; extended safety guidelines not approved (draft 0.2, 13 Nov).
- M6 (planned 20 Nov): coordination software complete in the Digital Twin on 19 Nov, merged into main on 23 Nov (PR #48).
- M7 (27 Nov), M8 (8 Dec; ADR-008 plans step 10 for 4 Dec), M9 (10 / 17 Dec): actual dates [OPEN].
- Activity on main by date (commits): 12 Sep 4, 24 Sep 11, 3–9 Nov 6, 10 Nov 18, 12–13 Nov 7, 17 Nov 5, 18 Nov 19, 19 Nov 6, 23 Nov 3 — shows the late concentration of the software work after the migration.
- Cause analysis of the slips: dependency of the software on the migrated base and the router, holidays in week 44, plate dependency for M8 [CHECK with monitoring sheets].

**Key facts with source**
- Planned dates — src: docs/specification/Specification_V1.4.md §11.2@2f89cf1 [D]
- Router delivered later than planned — src: docs/specification/Specification_V1.4.md "Additional notes"@2f89cf1 [D]
- PR #48 merged 23 Nov — src: git log main `dc22886` [V]
- Commits per day — src: git log main --format=%ad@2f89cf1 [V]
- ADR-008 step 10 on 4 Dec — src: ADR-008 §Plan [D]
- Actual M7–M9 dates — src: [OPEN]

**Figures and tables**
- Table: milestone, planned, actual, deviation [days], cause.
- Figure: Gantt baseline vs actual (Appendix F).

**Covers**
- M1 … M9, D1, O-1 … O-6

**[OPEN] data still needed**
- [OPEN] Actual dates of M7, M8, M9 and the cause of every slip from the monitoring sheets — owner: Gielen — by: 9 Dec

**Writing notes**
- 1–1.5 pages. Commit counts are activity indicators, not effort; say so.

### 12.2 Planned vs. Actual Workload
**Purpose**
- Compares planned and actual hours per member and per deliverable.

**Must contain**
- Planned: about 924 h in total (4 × 21 h per week from 23 Sep to 17 Dec); D5 planned at 197 h.
- Actual hours per member per week from the monitoring sheets [OPEN].
- Actual hours per deliverable (D3–D8) [OPEN].
- Deviations and causes (e.g. migration and network work, plate, report) [OPEN].
- Hours worked before the kick-off are tracked separately (V1.4 §7.3).
- Effect on the cost estimate of 4.5 (labour = 924 h × hourly cost) [OPEN].

**Key facts with source**
- 924 h, 21 h per week — src: docs/specification/Specification_V1.4.md §7.3@2f89cf1 [D]
- D5 197 h — src: CLAUDE.md §1@2f89cf1 [D]
- Actual hours — src: [OPEN] (monitoring sheets)

**Figures and tables**
- Table: member, planned h, actual h, deviation.
- Figure: cumulative planned vs actual hours per week.

**Covers**
- D1, O-6, R-12

**[OPEN] data still needed**
- [OPEN] Actual hours per member and per deliverable — owner: Gielen — by: 9 Dec

**Writing notes**
- 1 page. No invented hours; if a member did not record hours, say so.

### 12.3 Risks that Occurred and Responses
**Purpose**
- Shows which risks occurred, how the team responded and what was not foreseen.

**Must contain**
- R-05 unstable Wi-Fi: occurred as jerky motion (power save) → systemd service at boot; one 0.75 s stall in T4.2.e → rerun on cable, heartbeat timeout to tune.
- R-13 inaccurate inherited documentation: 13 errors in the guides, `eps_kinova.launch.py` started the real arm while documented as simulation, the connect script disabled the firewall → read-only review, packages removed (ADR-014).
- R-09 bridge limits coordination: removed by the migration (9 Nov).
- R-10 arm collides with the Ridgeback: not occurred; treated by SR-6 interlock, FR-6 path check and the transport posture.
- R-11 onboard computer insufficient: partly — controller-manager overruns about once per second without RT priority (OI-22); go / no-go on 27 Nov.
- R-07 computing power / R-17 VM corruption: simulation moved to a cloud host and the handover VM was never booted; headless launch lowered the load.
- Not foreseen: the Kinova changed its IP by itself (19 Oct); a forgotten publisher drove the simulated base for six days in October; the Ridgeback clock stood at 2023 until 3 Nov; the Clearpath service start timed out with the arm (90 s); J4 outside the limits on 19 Nov.
- R-15 plate delay and R-12 lack of time: outcome [OPEN].

**Key facts with source**
- Risk register 16 Nov — src: docs/specification/Specification_V1.4.md §9@2f89cf1 [D]
- Power-save fix — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md@2f89cf1 [V]
- Inherited script hazards — src: docs/2026-09-12_handover-recovery-log.md §3.1–§3.2@2f89cf1 [V]
- Forgotten publisher, IP change — src: docs/SAFETY.md §6.2, §8@2f89cf1 [D]
- Clock at 2023 until 3 Nov — src: ADR-008 "Risks" [D]
- Start timeout with the arm — src: docs/2026-11-19_kinova_on_ridgeback_network.md step 5@2f89cf1 [V]
- R-12 / R-15 outcome — src: [OPEN]

**Figures and tables**
- Table: risk ID, occurred (yes / no / partly), date, effect, response, residual risk.

**Covers**
- R-01 … R-19, NFR-3, SR-6, FR-6, D1

**[OPEN] data still needed**
- [OPEN] Final rating of R-12 (time) and R-15 (plate) and the response — owner: Gielen — by: 9 Dec

**Writing notes**
- 1.5 pages. Link each risk to the section where the fix is described.

### 12.4 Changes since the Specification Document
**Purpose**
- Lists every change from the signed V1.3 (23 Sep) to the binding V1.4 (16 Nov, binding since 18 Nov) and the team interpretations decided afterwards.

**Must contain**
- Status: V1.4 is binding since 18 Nov 2026 by oral agreement of the supervisors (every change discussed beforehand and recorded in the minutes); it is not re-signed. V1.3 (signed 23 Sep 2026) was the signed baseline.
- Scope: physical work, manufacture and fitting of the plate included as confirmed at the kick-off; structure aligned with the intermediate report; cost estimate added (V1.4 document history, §7.4).
- Milestones: final review moved from M3 (V1.3) to M9; M8 on 8 Dec; plate fitted in week 48 (V1.4 §11.2, README item 7).
- FR-4: V1.3 had a base tolerance of 10 cm / 5°; V1.4 has none — the base reports its measured stop pose and acceptance is only at the end effector (VR-2); 10 cm / 5° stays the controller's internal stop criterion.
- Task frame: origin below the front tip (V1.3 and the code until 18 Nov) → origin on the floor below the rotation centre at the start pose (V1.4 §5, ADR-013, `front_tip_offset_m` removed).
- SR-3: limit for the tip of the fully extended arm during rotation (≤ 0.1 m/s) added; team interpretation of 18 Nov: translation and rotation limits apply separately.
- VR-2: tool axis ≤ 5° in its angle to the XY plane and to the YZ plane of the task frame; team interpretation of 18 Nov: tilt from FK, heading from the phone-app base heading + FK, no two-plane computation in software.
- FR-1 / compute location: the Ridgeback onboard computer controls both robots; the workstation only sends targets and shows RViz.
- SR-5 trigger: loss of the link onboard computer ↔ Kinova or ↔ workstation, or software failure.
- NFR-3 router network; owners DR-2 → Lartey and MR-6 → Gielen; Plan A split into A.1–A.3 [CHECK against V1.3].
- The complete V1.3 → V1.4 diff needs the V1.3 text from the Drive [OPEN].

**Key facts with source**
- Binding status and oral agreement — src: docs/specification/README.md@2f89cf1 [D]
- Document history 1.3 → 1.4 — src: docs/specification/Specification_V1.4.md "Document history"@2f89cf1 [D]
- Software-relevant changes 1–10 — src: docs/specification/README.md "What V1.4 changes for the software"@2f89cf1 [D]
- Final review M3 → M9 — src: docs/specification/Specification_V1.4.md §11.2@2f89cf1 [D]
- Front tip → rotation centre — src: ADR-013 "Context" [D]
- Full V1.3 text — src: [OPEN] (Drive)

**Figures and tables**
- Table: item, V1.3, V1.4, reason, decided when / by, effect on the code.

**Covers**
- FR-1, FR-4, SR-3, SR-5, VR-2, NFR-3, DR-2, MR-6, M3, M8, M9, D1

**[OPEN] data still needed**
- [OPEN] Line-by-line comparison V1.3 vs V1.4 from the Drive copies (to confirm or complete the list) — owner: Lartey — by: 5 Dec

**Writing notes**
- 1.5 pages. Keep spec changes and team interpretations in separate table blocks. This answers the "[Check: V1.4 signed?]" note of chapter 2.

### 12.5 Team Organisation and Knowledge Transfer
**Purpose**
- Evaluates how the team organised itself and how knowledge was passed within the team and to the next team.

**Must contain**
- Ownership model: each member owns one technical area and a set of requirements; two members share PM (Gielen, Rico) and two share the coordination software and the Digital Twin (Lartey, Hof) (V1.4 §1).
- Knowledge in the repository: `CLAUDE.md` (compact project context, updated with every decision), ADRs, decision log of 19 Nov, dated records with commands actually run, package READMEs.
- Review practice: interface changes reviewed by all owners; per-owner review checklists in the D5/D6 PR; only reviewed PRs reach `main`.
- Knowledge from the previous team: handover documents (with errors, chapter 5) and answers from Nathan Zandman (Saxion).
- Use of AI assistants (Claude subscriptions in the cost estimate) for code and documents, and the rules the repository sets for them (no invented ROS names, never move hardware) [CHECK wording with the team].
- Internal knowledge transfer: who can deploy to the robot, who can run the Digital Twin (e.g. Melanie's account on the VM, `clearpath_setup --generate`) [OPEN].
- What worked and what did not (team reflection) [OPEN].

**Key facts with source**
- Ownership — src: docs/specification/Specification_V1.4.md §1@2f89cf1 [D]
- Review checklists per owner — src: docs/goals/2026-11-19_pr_work_branch_to_main.md@2f89cf1 [D]
- AI subscriptions in the cost estimate — src: docs/specification/Specification_V1.4.md §7.4@2f89cf1 [D]
- Rebuild of the sim setup for a second user — src: packages/centaurus_bringup/README.md@2f89cf1 [D]
- Team reflection — src: [OPEN]

**Figures and tables**
- Table: knowledge item, where it is recorded, who knows it, backup person.

**Covers**
- O-6, DR-2, NFR-1, D1, D8

**[OPEN] data still needed**
- [OPEN] Team reflection on organisation and knowledge transfer (one paragraph per member) — owner: Gielen — by: 8 Dec

**Writing notes**
- 1 page. Factual, no praise.

# 13. Discussion

### 13.1 Technical Achievements and Limitations
**Purpose**
- Weighs what the technical work achieved against its limits, honestly and with evidence.

**Must contain**
- Achievements: Ridgeback on ROS 2 Jazzy without the bridge; router network with measured latencies; Kinova driver on the onboard computer (Route B); coordination software with refusal-based safety, latching watchdog, SR-6 interlock and FR-6 path check; Digital Twin from one launch file, headless; 412 automated tests; VR-2 10/10 and 30-min soak in the Digital Twin.
- Safety improvements over the inherited state: removal of the script that disabled the firewall, of the launch file that started the real arm, of the mirror that commanded sim and real arm at once, and of the relay that bypassed `twist_mux` (ADR-014).
- Limitations: no physical VR-2 result at the time of the outline; sim geometry differs from the real mount; odometry-based base positioning (no external reference behind `PoseSource`); collision model without the plate; MoveIt not yet on the robot; no RT priority for the arm controller manager; L3 not automated.
- Design choices and their price: sequential control (FR-7) instead of whole-body control — simple and safe but slow; refusal instead of clipping — safer, but more refused tasks; one-point trajectories with own 8 s timing.
- Sim-to-real gap: sysid in the sim only; real values open (P2).

**Key facts with source**
- Results — src: results/2026-11-19/README.md@2f89cf1 [V]
- Retired hazards — src: ADR-014 §3; docs/2026-09-12_handover-recovery-log.md §3@2f89cf1 [V]
- Overruns without RT priority — src: docs/2026-11-19_kinova_on_ridgeback_network.md finding 1@2f89cf1 [V]
- Physical results — src: [OPEN]

**Figures and tables**
- Table: achievement / limitation, evidence, consequence for the next team.

**Covers**
- O-2 … O-5, FR-1 … FR-8, SR-3 … SR-6, VR-2, NFR-2

**[OPEN] data still needed**
- [OPEN] Physical results and their comparison with the Digital Twin (sim-to-real gap) — owner: Lartey — by: 9 Dec

**Writing notes**
- 1.5–2 pages. Each claim cites a section of chapters 6–9; no new facts here.

### 13.2 Lessons Learned
**Purpose**
- Records what the team would do again and what differently, for the next team.

**Must contain**
- Verify inherited material before using it: the handover described a real-arm launch as simulation, and printed commands that fail when copied (5.1).
- Record names on the system before coding (`ros2 topic list`, sim checks of 12 Nov); empty names refuse the start instead of guessing.
- Small hardware details decide behaviour: the 0.1 s wheel-controller timeout (→ ≥ 20 Hz), Wi-Fi power save (→ jerky motion), a 90 s service start timeout with the arm.
- Long runs find bugs that short tests miss: the first 30-min soak failed after 7.4 min (half-turn IK solution, late ArmStatus).
- Simulation geometry must follow the real mount; mechanical values (Assem39) are on the critical path of the software.
- A versioned repository with CI and decision records made it possible to continue across sessions and people; the VM image did not show what changed.
- Process lessons (meetings, planning, communication with the workshop and the lab) [OPEN].

**Key facts with source**
- Inherited documentation errors — src: Draft §5.1 [D]
- 0.1 s reference timeout, power save — src: docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md@2f89cf1 [V]
- Soak failure and fixes — src: docs/DECISIONS_2026-11-19.md D-30, D-31@2f89cf1 [V]
- Process lessons — src: [OPEN]

**Figures and tables**
- Table: lesson, what happened, what we would do next time.

**Covers**
- O-6, DR-3, VR-1, NFR-2

**[OPEN] data still needed**
- [OPEN] Process and teamwork lessons from each member — owner: Rico — by: 8 Dec

**Writing notes**
- 1 page. Concrete lessons with the event that caused them; no generic statements.

# 14. Conclusion and Future Work

### 14.1 Conclusion
**Purpose**
- Answers the problem statement of 2.1 in a few paragraphs.

**Must contain**
- Restate the problem (two separate robots → one coordinated mobile manipulator, safely, first in the Digital Twin, then mounted).
- What was achieved per objective, with the plan level reached (from 11.2).
- The key numbers: VR-2 10/10 in the Digital Twin (max 1.5 cm), cancel ≤ 0.24 s, 30.3-min soak; physical results [OPEN].
- What the next team receives (repository, guides, Docker image, register of open items).
- One sentence on the main remaining gap (physical validation / SR-2 / geometry, depending on the final state).

**Key facts with source**
- Problem statement — src: Draft §2.1 [D]
- Digital Twin numbers — src: results/2026-11-19/README.md@2f89cf1 [V]
- Plan level and physical numbers — src: [OPEN]

**Figures and tables**
- None (text only).

**Covers**
- O-1 … O-6, N1 … N7, Plans A/B/C

**[OPEN] data still needed**
- [OPEN] Final statement once the physical results exist — owner: Lartey — by: 9 Dec

**Writing notes**
- 0.5–1 page. No new facts; same numbers as the Executive Summary.

### 14.2 Recommendations for the Next Team
**Purpose**
- Gives concrete, prioritised next steps from the register of open items and the backlog.

**Must contain**
- Finish what blocks Plan A if not done: SR-2 approval, Assem39 geometry, MoveIt on the onboard computer (or numeric IK), ADR-012 on R100-0135, physical VR-2 with external measurement.
- Position accuracy: add an external reference or localisation behind the `PoseSource` seam if the physical VR-2 error is too large (sim-to-real gap, CLAUDE.md §6).
- Navigation: replace `CmdVelBackend` by a Nav2 action client through the `MotionBackend` seam (`Nav2Backend` placeholder) — only after re-scoping, Nav2 was excluded in V1.4.
- Safety extension: decide and possibly merge the LiDAR proximity guard (branch `sd5.3-lidar-proximity-guard`, ADR-010) under SR-2.
- Real-time: give the arm controller manager real-time priority and re-measure overruns (OI-22); consider a dedicated computer only if the onboard computer is insufficient (purchase was excluded in V1.4).
- Collision model: add plate and missing link geometry (D-19, CLAUDE.md §8).
- Tooling: self-hosted L3 nightly runner, CD image on version tags; report the `{-2*pi}` URDF issue upstream.
- Hardware: gripper pin (OI-14), R100-0136 boot fault (OI-15), fixed Wi-Fi channel 36–48.
- Research extension F2 (sample candidate base poses on a ring, minimise a cost) and later whole-body control (3.5).

**Key facts with source**
- Register of open items — src: Draft §5.5 [D]
- Backlog and open inputs — src: docs/DECISIONS_2026-11-19.md "Open: needs input"@2f89cf1; CLAUDE.md §8@2f89cf1 [D]
- Seams PoseSource / MotionBackend — src: packages/centaurus_base/centaurus_base/pose_source.py, motion_backend.py@2f89cf1 [C]
- Extension F2 not committed scope — src: CLAUDE.md §5@2f89cf1 [D]
- Priorities agreed by the team — src: [OPEN]

**Figures and tables**
- Table: recommendation, why (evidence), effort estimate, priority.

**Covers**
- DR-3, O-6, OI-07, OI-14, OI-15, OI-18, OI-19, OI-22, FR-6

**[OPEN] data still needed**
- [OPEN] Team agreement on the priority order of the recommendations — owner: Rico — by: 8 Dec

**Writing notes**
- 1.5 pages. Every recommendation names its evidence; nothing that contradicts V1.4 exclusions without saying so.

### 14.3 Project Vision
**Purpose**
- Places the result in the longer ECOSYSPRO / Industry 5.0 perspective for the supervisors and future teams.

**Must contain**
- The long-term goal: a mobile manipulator that brings manipulation to where it is needed on the shop floor, working safely next to people (draft 1.1).
- Where this semester leaves the project on that path (plan level, what is reusable).
- Next stages beyond the next team: navigation, perception (object detection, proximity-based speed reduction — side development of this team, V1.4 additional notes), grasping with a working gripper, collaborative modes of ISO/TS 15066.
- Conditions: certification is not a project goal; every new capability needs its own safety extension (SR-2 pattern).
- Supervisors' view of the vision [OPEN].

**Key facts with source**
- Industry 5.0 / ECOSYSPRO context — src: Draft §1.1 [D]
- Side developments odometry and object detection — src: docs/specification/Specification_V1.4.md "Additional notes"@2f89cf1 [D]
- Collaborative modes — src: Draft §3.8 [D]
- Supervisors' vision — src: [OPEN]

**Figures and tables**
- Figure: roadmap from BOB (2025) → CENTAURUS Spring 2026 → this team → next stages.

**Covers**
- N7, O-6, ECOSYSPRO

**[OPEN] data still needed**
- [OPEN] Short input from the supervisors on the intended next stage — owner: Lartey — by: 5 Dec

**Writing notes**
- 0.5–1 page. Keep it short; no promises beyond the evidence.

# Appendices

### Appendix A – Signed Specification Document V1.3 (front page and signatures)
**Purpose**
- Proves the signed baseline (M1) and documents the status of V1.4.

**Must contain**
- Front page and signature page of V1.3 (signed 23 Sep 2026) as scans.
- A note that V1.4 (16 Nov 2026) is binding since 18 Nov 2026 by oral agreement of the supervisors, not re-signed, and where the full V1.4 is (repository `docs/specification/Specification_V1.4.md`).
- Consider adding the V1.4 title page with that note, or renaming the appendix to "Specification Documents V1.3 and V1.4" [CHECK with Rico].

**Key facts with source**
- V1.3 signed 23 Sep 2026 — src: docs/specification/README.md@2f89cf1 [D]
- V1.4 binding since 18 Nov, not re-signed — src: docs/specification/README.md@2f89cf1 [D]
- V1.3 scan — src: [OPEN] (Drive)

### Appendix B – Detailed SMART Objectives
**Purpose**
- Gives the full SMART description of O-1 … O-6 referenced in 2.2.

**Must contain**
- One table per objective: specific, measurable, achievable, relevant, time-bound — from the intermediate report §2.1 Table 5.
- The measures as in V1.4 §4 (identical wording to 2.2).

**Key facts with source**
- SMART table location — src: docs/specification/Specification_V1.4.md §4 (refers to intermediate report §2.1, Table 5)@2f89cf1 [D]
- Measures and targets — src: docs/specification/Specification_V1.4.md §4@2f89cf1 [D]

### Appendix C – Complete Requirements Tables
**Purpose**
- Lists all 28 requirements with priority, owner, verification method and objective.

**Must contain**
- Tables of V1.4 §5.1–§5.4 (FR, MR, SR, NFR/VR/DR) copied without changes.
- The footnote of SR-3 (limits may be adjusted by the extended guidelines, SR-2) and the task-frame definition of §5.

**Key facts with source**
- Requirement tables — src: docs/specification/Specification_V1.4.md §5@2f89cf1 [D]
- 28 requirements, 26 Must — src: Draft §2.7 checked against V1.4 §5 [D]

### Appendix D – Work Breakdown Structure
**Purpose**
- Shows the full WBS down to task level.

**Must contain**
- WBS diagram and table from the intermediate report (Table 7), updated with the changes listed in 4.1.
- SD5.1 … SD5.6 and the sub-tasks named in records (SD4.2, D4.4, T4.2.e, T8.4.d).

**Key facts with source**
- WBS reference — src: docs/specification/Specification_V1.4.md §11.1 (intermediate report Table 7)@2f89cf1 [D]
- D5 sub-deliverables — src: CLAUDE.md §1@2f89cf1 [D]
- Updated WBS file — src: [OPEN] (Drive)

### Appendix E – Tasks, Resources and Workload Table
**Purpose**
- Gives tasks with owner, resources and planned / actual hours.

**Must contain**
- Task list with owner, resources (robot, lab, workshop, cloud VM), planned hours, actual hours.
- Totals per member against the 924 h plan.

**Key facts with source**
- 924 h plan — src: docs/specification/Specification_V1.4.md §7.3@2f89cf1 [D]
- Task and hours table — src: [OPEN] (planning sheet, Drive)

### Appendix F – Gantt Chart (baseline and actual)
**Purpose**
- Shows the baseline and the actual schedule side by side.

**Must contain**
- Baseline Gantt from the intermediate report and the actual Gantt at 10 Dec.
- Milestones M1 … M9 and the critical path marked.

**Key facts with source**
- Milestone dates — src: docs/specification/Specification_V1.4.md §11.2@2f89cf1 [D]
- Gantt exports — src: [OPEN] (Drive)

### Appendix G – Risk Analysis Tables
**Purpose**
- Gives the full 5M risk table with measures.

**Must contain**
- R-01 … R-19 with S, P, D, score, level, owner (V1.4 §9) and the preventive and corrective actions, early-warning indicators and expected rating after the measures (risk and impact management table).
- The reviews held (dates) and the final ratings.

**Key facts with source**
- Ratings of 16 Nov — src: docs/specification/Specification_V1.4.md §9@2f89cf1 [D]
- Measures table — src: [OPEN] (Drive)

### Appendix H – Budget Estimate
**Purpose**
- Gives the cost estimate and its basis.

**Must contain**
- The V1.4 §7.4 table (total €33,835) with the basis of the hourly costs (€71 per productive hour, intermediate report Tables 15–16).
- Actual costs next to the estimate where known (router, plate, cloud server, subscriptions).

**Key facts with source**
- Cost table — src: docs/specification/Specification_V1.4.md §7.4@2f89cf1 [D]
- Actual costs — src: [OPEN]

### Appendix I – Weekly Monitoring Sheets (RAG)
**Purpose**
- Documents the weekly monitoring.

**Must contain**
- One sheet per week (status red / amber / green per deliverable, issues, actions).
- Short legend of the RAG criteria.

**Key facts with source**
- Monitoring documents are part of D1 — src: docs/specification/Specification_V1.4.md §9, §11.1@2f89cf1 [D]
- Sheets — src: [OPEN] (Drive)

### Appendix J – Operation & Safety Guidelines (extended)
**Purpose**
- Contains the full extended safety guidelines (SR-2) with their approval page.

**Must contain**
- `docs/SAFETY.md` in its approved version (currently 0.2-draft of 13 Nov, not approved) with section 0 signed.
- Reference to V0.1 of the Spring 2026 team, which stays binding, and to the Drive procedures (Ridgeback Drive Test Procedure, Kinova setup & test v5).
- The ADR-008 safety review checklist and its answers.

**Key facts with source**
- Guidelines text — src: docs/SAFETY.md@2f89cf1 [D]
- Safety review checklist — src: ADR-008 [D]
- Approved version — src: [OPEN]

### Appendix K – Setup Guide
**Purpose**
- Contains the updated setup guide (DR-1, NFR-1).

**Must contain**
- Rebuild of the development environment from the repository (`centaurus.repos`, `setup.sh`, colcon build), the Digital Twin start, and the onboard-computer deployment.
- The list of corrected errors of the inherited VM setup guide (draft 5.1).

**Key facts with source**
- Rebuild steps — src: README.md "Rebuilding the environment"@2f89cf1 [D]
- Deployment steps — src: docs/2026-11-24_lab_software_on_robot.md@2f89cf1 [D]
- Final guide — src: [OPEN]

### Appendix L – Operator Guide
**Purpose**
- Contains the operator guide: start-up, running a task, shutdown, recovery (DR-1).

**Must contain**
- Start-up and shutdown of both robots and of the software, sending a target, reading TaskStatus, cancel and reset.
- Recovery after a stop or failure, linked to the session procedure of `docs/SAFETY.md` §6.

**Key facts with source**
- Session procedure — src: docs/SAFETY.md §6@2f89cf1 [D]
- Launch commands — src: packages/centaurus_bringup/README.md@2f89cf1 [D]
- Final guide — src: [OPEN]

### Appendix M – Test & Verification Report
**Purpose**
- Contains the updated Test & Verification Report (10.3).

**Must contain**
- Test #4 report V1.1 (PDF) and summary; Kinova tests; Digital Twin scenario summaries (`results/2026-11-19/*/*.md`); hardware phase records P0–P4.
- The verification matrix of 11.1 as its index.

**Key facts with source**
- Test #4 report — src: docs/tests/2026-11-17_test4_ridgeback_ros2_verification.pdf@2f89cf1 [V]
- Scenario summaries — src: results/2026-11-19/@2f89cf1 [V]
- Hardware records — src: [OPEN]

### Appendix N – Software Interface Specification
**Purpose**
- Gives the complete interface specification of the coordination software.

**Must contain**
- `docs/SD5.1_architecture.md` (nodes, topics, actions, services, QoS, interface fields, state machine, parameters, test doubles), updated to the final code.
- The `centaurus_interfaces` definitions (.action, .msg, .srv) and the verified robot-side names for sim and real (`sim.yaml`, `real.yaml`, `docs/Ridgeback_R100-0135_ROS2_Interface.md`).

**Key facts with source**
- Architecture document — src: docs/SD5.1_architecture.md@2f89cf1 [D]
- Interface definitions — src: packages/centaurus_interfaces/@2f89cf1 [C]
- Robot interfaces — src: docs/Ridgeback_R100-0135_ROS2_Interface.md@2f89cf1 [V]

### Appendix O – Mounting Plate Drawings and Calculations
**Purpose**
- Contains the plate drawings, the 3D model reference and all calculations (MR-1 … MR-5).

**Must contain**
- Manufacturing drawing (A2, 1:1, mm) and the STEP reference; the assembly view with the arm position.
- Strength, tipping and modal calculations with load cases and safety factors.

**Key facts with source**
- Drawing and STEP — src: docs/hardware/2026-11-05_mounting_plate.pdf, docs/hardware/2026-11-05_mounting_plate.step@2f89cf1 [D]
- Assembly Assem39 — src: Drive `03_CAD` (not in Git) [D]
- Calculations — src: [OPEN]

### Appendix P – Handover Package and Backlog
**Purpose**
- Lists everything handed over to the LGP and the backlog (DR-3).

**Must contain**
- Handover list: repository (with ADRs, records, results), guides, Docker image, CAD and calculations, electrical and computing concept, access inventory location (no credentials), changes made on R100-0135 with undo steps.
- Backlog table from 10.4 and the register of open items OI-01 … OI-22 (+ new items).
- The handover recovery log (12 Sep) and the environment inventory (5 Nov) as the inherited-state records (moved here from the "Appendix G" reference in 5.1).

**Key facts with source**
- DR-3 content — src: docs/specification/Specification_V1.4.md §5.4@2f89cf1 [D]
- Robot changes and undo steps — src: docs/2026-11-19_kinova_on_ridgeback_network.md "Changes on R100-0135"@2f89cf1 [V]
- Inherited-state records — src: docs/2026-09-12_handover-recovery-log.md, docs/2026-11-05_inventory.md@2f89cf1 [D]
- Final handover list — src: [OPEN]

## Open items by owner

Every [OPEN] item of the outline, grouped by owner (section in brackets). Dates are proposals against the
milestones (M7 27 Nov, M8 8 Dec, report 10 Dec).

### Lartey
22 items.
- [OPEN] (Executive Summary) Status of the NFR-1 rebuild by a non-author on two computers — owner: Lartey — by: 10 Dec
- [OPEN] (Review 5) Test #3 cloud baseline: RTF per run and criteria into `results/test3/` — owner: Lartey — by: 1 Dec
- [OPEN] (6.4) Handover Docker image of the development environment built and tested — owner: Lartey — by: 8 Dec
- [OPEN] (6.4) `Dockerfile.kinova` rebuilt once after the 19 Nov change (D-21) — owner: Lartey — by: 5 Dec
- [OPEN] (7.1) CI run status and link for the commit that is handed over (release tag) — owner: Lartey — by: 8 Dec
- [OPEN] (7.2) Lab-floor targets for test_task on the real robot (the sim targets fit the warehouse world) — owner: Lartey — by: 1 Dec
- [OPEN] (7.3) `base.cmd_frame_id` verified on the robot and filled in `real.yaml` — owner: Lartey — by: 27 Nov
- [OPEN] (7.3) Sysid S1/S2/S4 on the lifted R100-0135 and the SD5.3 odometry decision record — owner: Lartey — by: 1 Dec
- [OPEN] (7.4) Decision MoveIt on the onboard computer (enable, measure CPU) or numeric IK on the real robot; fill the MoveIt names in `real.yaml` — owner: Lartey — by: 27 Nov
- [OPEN] (8.1) Digital Twin rerun with the real mount offset once known (VR-1: same settings as on the hardware) — owner: Lartey — by: 1 Dec
- [OPEN] (8.3) L3 rerun of test_task, test_cancel, test_soak on the release commit (the 19 Nov runs predate PR #49 and #50) — owner: Lartey — by: 5 Dec
- [OPEN] (9.5) P1 results (arm through arm_interface, 10 trials) — owner: Lartey — by: 27 Nov
- [OPEN] (9.5) P2 results (base on blocks, sysid and goals) — owner: Lartey — by: 1 Dec
- [OPEN] (10.2) NFR-1 rebuild by a non-author on two different computers, with record — owner: Lartey — by: 8 Dec
- [OPEN] (10.2) Repository transfer / access for the LGP and the next team decided — owner: Lartey — by: 10 Dec
- [OPEN] (10.2) Fix README "Known limitations" (ESP32) and remove or document `centaurus_tests/mocks/` — owner: Lartey — by: 5 Dec
- [OPEN] (10.4) Effort estimate per backlog item — owner: Lartey — by: 8 Dec
- [OPEN] (12.4) Line-by-line comparison V1.3 vs V1.4 from the Drive copies (to confirm or complete the list) — owner: Lartey — by: 5 Dec
- [OPEN] (13.1) Physical results and their comparison with the Digital Twin (sim-to-real gap) — owner: Lartey — by: 9 Dec
- [OPEN] (14.1) Final statement once the physical results exist — owner: Lartey — by: 9 Dec
- [OPEN] (14.3) Short input from the supervisors on the intended next stage — owner: Lartey — by: 5 Dec
- [OPEN] (Appendix P) Final handover list (repository, guides, image, CAD, concept, robot changes) — owner: Lartey — by: 10 Dec

### Hof
20 items.
- [OPEN] (Review 5) T4.2.e rerun with the laptop on a cable (lab session of 24 Nov) — owner: Hof — by: 27 Nov
- [OPEN] (6.1) Date, participants and written approval of the migration decision and of the migration plan with full backup (O-2 measure) — owner: Hof — by: 1 Dec
- [OPEN] (6.1) Decision record (ADR) for bridge vs migration — owner: Hof — by: 5 Dec
- [OPEN] (6.2) Migration procedure actually run on 9 Nov (steps, packages, time taken, problems) — owner: Hof — by: 1 Dec
- [OPEN] (6.2) Whether a backup of the ROS 1 disk exists and where (OI-19) — owner: Hof — by: 1 Dec
- [OPEN] (6.2) Disable the release-upgrade prompt on R100-0135 and record it — owner: Hof — by: 1 Dec
- [OPEN] (6.3) T4.2.e record into the repository and the rerun result with the laptop on a cable; final operator-heartbeat timeout — owner: Hof — by: 27 Nov
- [OPEN] (6.3) SD4.2 network design document into the repository or appendix; confirm its date (6 Nov in SAFETY.md, 17 Nov in ADR-008) — owner: Hof — by: 1 Dec
- [OPEN] (6.3) Fixed Wi-Fi channel, WAN confirmation with the tutors, router admin password changed — owner: Hof — by: 1 Dec
- [OPEN] (6.5) FR-1 on the physical robots: test_parallel --target real, 5 trials, record with commit hash — owner: Hof — by: 1 Dec
- [OPEN] (6.5) RViz screenshot showing both robots from the workstation — owner: Hof — by: 1 Dec
- [OPEN] (7.3) ADR-012 applied on R100-0135 (own twist_mux input, hard limit) with a record — owner: Hof — by: 27 Nov
- [OPEN] (7.4) Kortex Web App speed limit set and recorded (S2, OPEN-5) — owner: Hof — by: 27 Nov
- [OPEN] (7.5) test_cancel --target real, 10 trials with the platform lifted — owner: Hof — by: 1 Dec
- [OPEN] (7.6) S8b connection-loss cases on the lifted platform, ≥ 10 trials each, time to zero wheel speed — owner: Hof — by: 1 Dec
- [OPEN] (7.6) Lowered ω_max (S9) once the arm position is known, in `common.yaml` and the hard limit — owner: Hof — by: 1 Dec
- [OPEN] (7.7) P0 record: nodes running on R100-0135 with `target:=real`, statuses seen from the laptop, commit hash — owner: Hof — by: 27 Nov
- [OPEN] (9.3) Onboard computer load with our nodes and with MoveIt running — owner: Hof — by: 27 Nov
- [OPEN] (9.3) Decision on the router location (on the robot or in the lab) — owner: Hof — by: 1 Dec
- [OPEN] (9.5) Go / no-go decision of 27 Nov recorded in ADR-008 — owner: Hof — by: 27 Nov

### Gielen
26 items.
- [OPEN] (Review 1) Names of the French teacher and of the PhD candidates / lab researchers for the Acknowledgements — owner: Gielen — by: 5 Dec
- [OPEN] (4.1) Final WBS with hours per package (export of the planning sheet) — owner: Gielen — by: 5 Dec
- [OPEN] (4.2) RACI matrix per deliverable — owner: Gielen — by: 5 Dec
- [OPEN] (4.2) Planned hours per member and per deliverable (planning sheet) — owner: Gielen — by: 5 Dec
- [OPEN] (4.3) Baseline Gantt export and the tool used (MS Project / GanttProject / sheet) — owner: Gielen — by: 5 Dec
- [OPEN] (4.4) Preventive and corrective actions and expected rating after measures for R-01 … R-19 — owner: Gielen — by: 5 Dec
- [OPEN] (4.4) Updated rating of R-05, R-09, R-11 after the router, the migration and the compute decision — owner: Gielen — by: 5 Dec
- [OPEN] (4.5) Actual costs (router invoice, plate internal cost, cloud server months, subscriptions) — owner: Gielen — by: 5 Dec
- [OPEN] (7.2) Arm base x, y on the plate and the Ridgeback top height from Assem39 into `real.yaml` — owner: Gielen — by: 27 Nov
- [OPEN] (7.4) Collision shapes of the plate and the parts on it from the plate values — owner: Gielen — by: 1 Dec
- [OPEN] (8.1) Assem39 STEP export into `docs/hardware/` and the confirmed mount x, y, yaw and top height — owner: Gielen — by: 27 Nov
- [OPEN] (9.1) Plate concepts considered and selection rationale — owner: Gielen — by: 1 Dec
- [OPEN] (9.1) MR-2 strength calculation with safety factor ≥ 2 for every part and bolt — owner: Gielen — by: 1 Dec
- [OPEN] (9.1) MR-3 tipping analysis (arm extended, platform braking) and approval (ADR-008 S10) — owner: Gielen — by: 1 Dec
- [OPEN] (9.1) MR-5 modal analysis redone with fixed supports and 8.2 kg (OI-18) — owner: Gielen — by: 1 Dec
- [OPEN] (9.1) Plate material and bolt torque values (MR-4) — owner: Gielen — by: 27 Nov
- [OPEN] (9.2) Written workshop capacity confirmation and M5 release date — owner: Gielen — by: 27 Nov
- [OPEN] (9.2) Fitting record with photos, torques and measured mount position — owner: Gielen — by: 1 Dec
- [OPEN] (9.3) Measurement of the platform battery supply for the arm and the power wiring design — owner: Gielen — by: 1 Dec
- [OPEN] (9.3) Cable routing design on the plate (MR-6) — owner: Gielen — by: 1 Dec
- [OPEN] (11.1) Mechanical rows MR-1 … MR-6 with analysis / inspection records — owner: Gielen — by: 8 Dec
- [OPEN] (12.1) Actual dates of M7, M8, M9 and the cause of every slip from the monitoring sheets — owner: Gielen — by: 9 Dec
- [OPEN] (12.2) Actual hours per member and per deliverable — owner: Gielen — by: 9 Dec
- [OPEN] (12.3) Final rating of R-12 (time) and R-15 (plate) and the response — owner: Gielen — by: 9 Dec
- [OPEN] (12.5) Team reflection on organisation and knowledge transfer (one paragraph per member) — owner: Gielen — by: 8 Dec
- [OPEN] (Appendix I) Weekly monitoring sheets (RAG) exported for the appendix — owner: Gielen — by: 8 Dec

### Rico
24 items.
- [OPEN] (Executive Summary) Final plan level reached (B, A.1, A.2 or A.3) and the physical VR-2 numbers — owner: Rico — by: 8 Dec (M8)
- [OPEN] (Glossary) Final pass over chapters 6–14 once written to add new terms — owner: Rico — by: 9 Dec
- [OPEN] (Review 3) Bibliography entries for Kinova Gen3 User Guide, Clearpath Ridgeback manual, ISO 10218-1/-2, ISO/TS 15066, Kritzinger et al., ROS 2 / MoveIt documentation — owner: Rico — by: 8 Dec
- [OPEN] (4.6) List of supervisor meetings with dates and decisions (from the minutes) — owner: Rico — by: 5 Dec
- [OPEN] (Review 5) Kinova Test #1 re-test, 10 trials logged (VM or onboard computer) — owner: Rico — by: 27 Nov (ADR-008 step 7)
- [OPEN] (Review 5) Final M3 status and date — owner: Rico — by: 1 Dec
- [OPEN] (7.6) Evidence for "commands above the safety limits refused in 10 of 10 trials" (O-3 / M6 measure) as a test record — owner: Rico — by: 1 Dec
- [OPEN] (8.2) Written test procedures for test_task, test_cancel, test_soak, test_parallel (one page each, same as for the hardware runs) — owner: Rico — by: 1 Dec
- [OPEN] (8.3) M7 accepted by the supervisors (date, minutes) — owner: Rico — by: 27 Nov
- [OPEN] (9.4) Close OPEN-1 (Z3 and first mounted motion), OPEN-3 (stop concept), OPEN-4 (Kinova e-stop test), OPEN-6 (session record form) — owner: Rico — by: 27 Nov
- [OPEN] (9.4) Close OPEN-2 (rotation limit for M3/M4) — owner: Rico — by: 27 Nov
- [OPEN] (9.4) Section 0 signed by both technical supervisors and the safety owner (SR-2) before the first M3 session — owner: Rico — by: 27 Nov
- [OPEN] (9.4) Review and accept the draft Kinova start-up §6.4 — owner: Rico — by: 27 Nov
- [OPEN] (9.5) P4 results (mounted task 10 trials, external measurement, 30-min soak) — owner: Rico — by: 8 Dec
- [OPEN] (9.5) Floor-mark method and measurement uncertainty compared with the 10 cm sphere — owner: Rico — by: 1 Dec
- [OPEN] (10.1) Updated setup guide and operator guide written — owner: Rico — by: 5 Dec
- [OPEN] (10.1) Both guides checked by a non-author, findings recorded — owner: Rico — by: 8 Dec
- [OPEN] (10.3) Updated Test & Verification Report covering Tests #1–#4, scenarios and P0–P4 — owner: Rico — by: 8 Dec
- [OPEN] (10.4) Decision on the LiDAR proximity guard branch (safety extension under SR-2 or recommendation) — owner: Rico — by: 5 Dec
- [OPEN] (11.1) Update every row after the lab sessions P0–P4 with record links — owner: Rico — by: 9 Dec
- [OPEN] (11.2) Final plan level and objective status after the last lab session — owner: Rico — by: 9 Dec
- [OPEN] (13.2) Process and teamwork lessons from each member — owner: Rico — by: 8 Dec
- [OPEN] (14.2) Team agreement on the priority order of the recommendations — owner: Rico — by: 8 Dec
- [OPEN] (Appendix A) Scan of the V1.3 front page and signature page; decide whether the appendix also carries the V1.4 title page — owner: Rico — by: 5 Dec

## Proposed Decision Log entries

Decisions found in commits, records and the specification that have no ADR in `docs/adr/` (ADR-001 … ADR-005,
ADR-009 and ADR-010 are not on `main`). Each could become a short ADR or a row in the report's decision log.

- Migrate R100-0135 to Ubuntu 24.04 / ROS 2 Jazzy instead of keeping the ROS 1–ROS 2 bridge (done 9 Nov) — evidence: Specification V1.4 §6.1, docs/Ridgeback_R100-0135_ROS2_Interface.md §1; decision date and approval of the migration plan not recorded — owner: Hof.
- Router-based lab network (MikroTik hAP, 192.168.4.0/24, SSID `CENTAURUS-LAB` 5 GHz, robot static lease 192.168.4.2) replacing the ESP32 — evidence: interface doc §1.1, SD4.2 (Drive only) — owner: Hof.
- Wi-Fi power save switched off at every boot by a systemd unit on the robot (17 Nov) — evidence: Test #4 finding 1, `config/r100-0135_wifi-powersave-off.service` — owner: Hof.
- Kinova address changed from 192.168.1.10 to 192.168.131.40 on the Ridgeback Netgear switch (19 Nov); supervisor approval of the IP change still to record — evidence: docs/2026-11-19_kinova_on_ridgeback_network.md step 3 — owner: Hof.
- Kortex driver built from source in `~/kortex_ws` on the robot (ros2_kortex `cafe348`; no Jazzy apt release) and `TimeoutStartSec=300` drop-in for `clearpath-robot` — evidence: 19 Nov record steps 2b and 5 — owner: Hof.
- Cloud VM (Hetzner CX33, native Ubuntu 24.04) as the simulation and development host instead of the VirtualBox image; Docker container for the real Kinova on Apple Silicon — evidence: docs/2026-09-12_handover-recovery-log.md §4, README.md — owner: Lartey.
- Test #4 on the migrated robot replaces the re-test of Test #2 (ROS 1) for O-1; Kinova regression 4.8 moved to a separate test (18 Nov) — evidence: docs/tests/README.md, Draft §5.3 — owner: Rico.
- SR-3 translation and rotation limits apply separately (18 Nov team decision) — evidence: docs/specification/README.md item 3 — owner: Hof.
- VR-2 orientation procedure: tilt from forward kinematics, heading from the phone-app base heading plus FK, no two-plane computation in software (18 Nov) — evidence: docs/specification/README.md item 4, CLAUDE.md §6 — owner: Rico.
- Software joint limits J2 ±120°, J4 ±145°, J6 ±120° and `transport` = Retract with J4 = −144° (19 Nov) — evidence: docs/DECISIONS_2026-11-19.md D-01, D-12 (decision log, no ADR) — owner: Lartey.
- Base commands at ≥ 20 Hz (25 Hz) because of the 0.1 s wheel-controller timeout — evidence: Test #4 finding 2, D-02 — owner: Lartey.
- Status updates needed on existing ADRs: ADR-008 is still "proposed" (safety review by Rico pending, go / no-go 27 Nov); ADR-014 says "Proposed … accepted with the PR into main" and PR #48 was merged on 23 Nov → mark accepted; ADR-013 "to be confirmed by all owners" → record the confirmation — owner: Lartey.
- LiDAR proximity guard (branch `sd5.3-lidar-proximity-guard`, ADR-010 not on main): safety extension under SR-2 or recommendation only — evidence: docs/specification/README.md item 9 — owner: Rico.
