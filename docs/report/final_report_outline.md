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
- Plan level reached: Plan B in the Digital Twin (O-3, O-4 measures met in simulation); A.1, A.2, A.3 depend on the lab sessions after 24 Nov and the plate (expected 26 Nov) — final level [OPEN].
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
- Duplicate heading: "## 1.2 Team" is followed by "### **1.2 Team**"; keep one. The draft also contains eight empty "## " headings (after 1.1, after 1.3 ×6) that will appear in the table of contents.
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
