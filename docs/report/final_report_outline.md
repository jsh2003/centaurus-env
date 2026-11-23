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
- Four nodes in five packages plus a test package: `task_server` and `operator_heartbeat` (`centaurus_coordinator`), `arm_interface` (`centaurus_arm`), `base_interface` (`centaurus_base`); launch and configuration in `centaurus_bringup`; interfaces in `centaurus_interfaces`; doubles, scenarios and sysid in `centaurus_tests` (console scripts in each `setup.py`).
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
- Duration below 8 s is refused with a reason (`core/limits.py:check_move_duration`, `min_move_duration_s` 8.0); the 5 s request is refused in every trial of test_arm_poses.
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
