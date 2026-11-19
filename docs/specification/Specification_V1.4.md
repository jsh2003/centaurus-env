# SPECIFICATION DOCUMENT

European Project Semester, Autumn 2026

**CENTAURUS** — \[Ridgeback - Kinova integration\]

École Nationale d'Ingénieurs de Tarbes

Joshua Lartey, Jean Gielen, Manuel Rico, Melanie Hof

joshua.lartey@etudiant.uttop.fr · jean.gielen@etudiant.uttop.fr ·
manuel.rico\_flores@etudiant.uttop.fr · melanie.hof@etudiant.uttop.fr

**V1.4 - internal Dokument - not signed**

Version 1.4 (draft, not signed) — 16 November 2026

> **Binding baseline since 18 Nov 2026.** The supervisors agreed orally that every change in V1.4 was
> discussed beforehand and recorded in the meeting minutes; they treat V1.4 as binding without a new
> signature. The "not signed" marks below are kept as in the original. Repository copy of the Google Doc
> `Specification_Document_V1.4_INTERNAL` (owner Lartey, last modified 17 Nov 2026), transcribed on
> 18 Nov 2026 without content changes. Team interpretations and the effect on the software:
> `README.md` in this folder.

**Document history**

| Version | Date | Change |
| :- | :- | :- |
| 1.3 | 23 September 2026 | Signed baseline (milestone M1) |
| 1.4 | 16 November 2026 | Draft: physical scope as confirmed at the kick-off, structure aligned with the intermediate report, updated requirements, cost estimate |

## Contents

0. Introduction · 1. The team · 2. Context · 3. Needs · 4. Objectives ·
5. Technical aspects and requirements (5.1 Functional, 5.2 Mechanical, 5.3 Safety, 5.4 Non-functional
and documentation) · 6. Inclusions and exclusions · 7. Resources · 8. Constraints · 9. Risks ·
10. Stakeholders · 11. Deliverables and milestones · 12. Plans A, B and C · 13. Glossary · Signatures ·
Additional notes

# 0. Introduction

This document contains the specifications of Centaurus, the EPS autumn 2026 project of the LGP at ENIT. It defines the needs, objectives, requirements, resources, deliverables and milestones of the project, and it is the baseline against which the results are validated. Version 1.4 updates the signed version 1.3 with the scope confirmed at the kick-off meeting and with the planning of the intermediate report.

# 1. The team

The CENTAURUS team of the Autumn 2026 European Project Semester consists of four students from four home universities and four engineering disciplines. Each member owns one technical area. Two members share the project management, and two members share the coordination software and the Digital Twin.

| Name | Discipline | Ownership in the project |
| :- | :- | :- |
| Joshua Lartey | Mechatronics and control | Motion of base and arm, coordination software, Digital Twin, repository, team lead |
| Jean Gielen | Product Development | Mechanical integration, electrical integration; project management and monitoring, risk, communication |
| Manuel Rico | Industrial Engineering | Safety, verification and testing; documentation; project management and monitoring; measurement tools (odometry, LiDAR, ROS 2 scripts) |
| Melanie Hof | Applied Computer Science | ROS 2 migration, network, router setup, Digital Twin, coordination software |

# 2. Context

This EPS project, "Fabrication and control of Collaborative Mobile-Manipulator Robot in Industry 5.0", is carried out at ENIT–LGP in autumn 2026 within the ECOSYSPRO project. It combines a Kinova Gen3 7-DOF arm with a Clearpath Ridgeback mobile platform, extending the arm's working area. The Digital Twin is the Gazebo/RViz simulation of the combined system running the team's software.

We are the third team. BOB (autumn 2025) worked mainly on the Kinova; CENTAURUS (spring 2026) validated both robots separately in simulation and on hardware. The Spring 2026 team defined coordinated control of both robots from one ROS 2 environment as their Objective \#4 and did not reach it. Our project starts at this point, first in simulation, and continues to their Objective \#5, the physical integration of the arm on the platform. At the kick-off meeting on 23 September 2026, the technical supervisors confirmed that physical work, including the manufacture and fitting of the mounting plate, is part of the scope.

At project start, the Ridgeback runs ROS 1 Noetic and talks to ROS 2 only through a ROS 1–ROS 2 bridge. It is reached over an ESP32 Wi-Fi access point, which caused both failed validation tests of the previous team. Following the recommendation of the Spring 2026 team, the Ridgeback is migrated to ROS 2 Jazzy, and the ESP32 is replaced by a router-based local network. The Ridgeback onboard computer then controls both robots; an external workstation only sends the target and shows the state of the system.

Our supervisors: Thierry Louge and Mourad Benoussaad (technical, clients), Beth Newick (management).

# 3. Needs

These needs follow from the current state of the system and the work of the previous teams.

- **N1 — One system:** The Kinova and the Ridgeback work as one robot, not as two separate ones.
- **N2 — Coordinated movement:** Base and arm move together to complete a task as one mobile manipulator.
- **N3 — Reliable communication:** All parts of the system communicate reliably during operation. At project start, this is limited by the mix of ROS 1 and ROS 2 and by the unstable ESP32 Wi-Fi access point.
- **N4 — Visible status:** The user can see whether a task has started, is running, is finished or has failed.
- **N5 — Safe operation:** The combined system is safe to test and demonstrate, and the safety rules of each robot still apply.
- **N6 — Reusable environment:** The existing development and test environment stays usable, so new work builds on it instead of starting over.
- **N7 — Path to the final system:** The project leaves a validated basis for the next steps, including the move from simulation to the physical robot with the arm mounted on the platform.

# 4. Objectives

The overall aim of the project is that, by the final report and presentation on 17 December 2026, the Kinova Gen3 and the Ridgeback operate as one coordinated mobile manipulator: a target pose is given once, and the platform and the arm move one after the other until the end effector (the tool end of the arm) has reached it. The system is validated first in the Digital Twin and then on the physical robot, with the arm mounted on the platform.

| ID | Objective | Measured by | Target |
| :- | :- | :- | :- |
| O-1 | Verify the inherited system | Kinova and Ridgeback tests of the previous team each pass in at least 8 of 10 trials; simulation test repeated 3 times with the real-time factor recorded; errors in the inherited guides listed | Week 43, 23 October 2026 |
| O-2 | Establish a common environment | Migration plan with full backup approved in writing; Ridgeback runs ROS 2 Jazzy without the bridge; both robots carry out different commands at the same time, 5 times in a row, without crash or connection loss, first in the Digital Twin, then on the physical robots standing apart | Week 45, 6 November 2026 |
| O-3 | Enable coordinated operation | Each function passes its test procedure in at least 8 of 10 trials in the Digital Twin; commands above the safety limits refused in 10 of 10 trials; a cancelled task stops both robots within 1 s | Week 47, 20 November 2026 |
| O-4 | Validate the combined system in simulation (Digital Twin) | Coordinated task meets the tolerance of VR-2 in at least 8 of 10 trials, measured against the pose given by Gazebo; 30 minutes of repeated tasks without a crash | Week 48, 27 November 2026 |
| O-5 | Validate the combined system physically | Mounting plate at least twice as strong as needed; extended safety guidelines approved before the first combined movement; coordinated task meets VR-2 in at least 8 of 10 trials within the safety limits; no connection loss during a 30-minute run | Plate fitted in week 48; validation by week 50, 8 December 2026 |
| O-6 | Document and prepare the system for future development | Environment rebuilt from repository and guide on two computers by a non-author; each guide checked by a non-author; every "Must" requirement has a test record | Week 50, 10 December 2026; handover on 17 December 2026 |

The full SMART description of each objective is given in the intermediate report (section 2.1, Table 5).

# 5. Technical aspects and requirements

This section turns the needs and objectives into requirements that can be checked. It builds on the requirements of the Spring 2026 team. Each requirement shows which objective it serves.

Requirements are verified by test (T), demonstration (D), analysis (A) or inspection (I). They are checked first in the Digital Twin and then on the physical robots. Each requirement has one team member as owner.

Thresholds not taken from existing documents or manufacturer data are team proposals and become binding once this document is signed.

Positions and orientations are given in the task frame. Its origin lies on the floor below the rotation centre of the platform at its start pose, its x axis points in the start heading of the platform, its XY plane is the laboratory floor and its z axis points up. The arm mount gets its own static frame.

## 5.1 Functional requirements

In this section, "the system" means the Kinova Gen3 and the Ridgeback operated together, with both robots controlled by the Ridgeback onboard computer, either in the Digital Twin or as physical robots.

| ID | Requirement | Prio | Owner | Verify | Objective |
| :- | :- | :- | :- | :- | :- |
| FR-1 | The Ridgeback onboard computer shall control both robots. An external workstation sends the target and shows the live state of both robots in one RViz session. Met when both robots carry out different commands at the same time, five times in a row, without any node crashing. | Must | Hof | T | O-2 |
| FR-2 | The same coordination software shall run on the Digital Twin and on the physical robots without code changes. One launch parameter selects the deployment target. | Must | Hof | I, D | O-3, O-4 |
| FR-3 | The system shall accept a target pose for the end effector (position and tool-axis orientation in the task frame) and split it into a goal for the base and a goal for the arm. Unreachable targets are rejected with a reason. | Must | Lartey | T | O-3 |
| FR-4 | The system shall drive the base to its goal and report arrival together with the pose where it actually stopped. The base has no separate tolerance: acceptance is judged only on the end effector of the combined system (VR-2). | Must | Lartey | T | O-3 |
| FR-5 | The system shall move the arm to its goal and report completion only after the arm controller confirms it. | Must | Lartey | T | O-3 |
| FR-6 | The system shall plan arm movements that avoid collisions with the platform, the mounting plate and known obstacles, for example using MoveIt. | Should | Lartey | T | O-3 |
| FR-7 | The system shall execute a task step by step: arm to transport position, base to goal, arm to goal. Each step starts only after the previous one is complete, and the arm goal is recalculated from where the base actually stopped. | Must | Hof | T | O-3 |
| FR-8 | The system shall report the task status at least once per second, and the operator shall be able to cancel a task at any time. Cancelling stops both robots within 1 s. | Must | Hof | T | O-3 |

## 5.2 Mechanical requirements

The goal is a mounting that is stable, works reliably and can be made in the ENIT workshop, not a fully optimised industrial design. The mounting concept of the Spring 2026 team is used as a starting point and will be checked against these requirements.

| ID | Requirement | Prio | Owner | Verify | Objective |
| :- | :- | :- | :- | :- | :- |
| MR-1 | The mounting plate shall use only the existing mounting points of both robots. No drilling or permanent changes without written approval of the technical supervisors. | Must | Gielen | I | O-5 |
| MR-2 | The mounting shall be at least twice as strong as needed in all typical load cases, for every part and every bolt. | Must | Gielen | A | O-5 |
| MR-3 | The arm shall be placed as close to the centre of the platform as possible. The robot shall be stable against tipping over as needed, even with the arm fully stretched out while the platform brakes. | Must | Gielen | A | O-5 |
| MR-4 | All bolts shall be secured against coming loose, tightened to a recorded torque and checked after every test session. | Must | Gielen | I | O-5 |
| MR-5 | The mounting shall be stiff enough that driving and arm movements do not cause strong vibrations. | Should | Gielen | A | O-5 |
| MR-6 | Cables between arm and platform shall be routed and secured neatly. They shall not block the arm and shall not touch the floor. The power supply from the platform battery shall be checked by measurement before the arm is connected for the first time. Any computer or network device added to the robot shall be firmly fixed. Whether the router is mounted on the robot or stays in the laboratory is not decided yet. | Must | Gielen | I, T | O-5 |

## 5.3 Safety requirements

The Operation & Safety Guidelines remain binding for every physical session and are not repeated here. The requirements below apply them to the combined system and never relax them.

| ID | Requirement | Prio | Owner | Verify | Objective |
| :- | :- | :- | :- | :- | :- |
| SR-1 | Every session with a physical robot shall follow the Operation & Safety Guidelines: marked safety zone, speed limits, one person only at the emergency stop, two people present when commands are entered, and all stop functions checked before and after the session. Each session is recorded with a short checklist. | Must | Rico | I | O-1, O-5 |
| SR-2 | Before both robots move together for the first time, the safety guidelines shall be extended to the combined system and approved by the technical supervisors. The extension covers at least the safety zone including the arm's reach, the stop concept (SR-4), the speed limits (SR-3), and separate procedures for operating the robots side by side and mounted together. | Must | Rico | I | O-5 |
| SR-3 | The software shall refuse any command above the safety limits\*: platform translation at most 0.1 m/s (resultant of x and y); during rotation, the outermost point of the fully extended arm at most 0.1 m/s; arm at least 8 s per movement. The arm speed shall also be limited in the Kortex Web App. | Must | Hof | T, I | O-3 |
| SR-4 | Each moving robot shall be stoppable at any time by a team member whose only task is the emergency stop. After a stop, all pending commands are discarded, and no robot moves again until an operator restarts the task. | Must | Rico | T | O-5 |
| SR-5 | If the connection between the onboard computer and the Kinova or the external workstation is lost, or the software fails, the task is aborted: the platform stops within 1 s, no new arm movements are sent, pending commands are discarded, and an operator must restart the task. This is first tested with the platform lifted off the ground. | Must | Hof | T | O-3 |
| SR-6 | The platform shall only drive when the arm is in a safe, folded transport position. No arm movement may hit the platform, the mounting plate or added equipment. | Must | Lartey | T | O-3 |

\* The speed limits may be adjusted by the extended safety guidelines (SR-2).

## 5.4 Non-functional and documentation requirements

These requirements cover reliability, the network, verification and documentation.

| ID | Requirement | Prio | Owner | Verify | Objective |
| :- | :- | :- | :- | :- | :- |
| NFR-1 | A team member who did not write the setup guide shall be able to set up the development environment from the repository and the guide on at least two different computers. | Must | Lartey | T | O-6 |
| NFR-2 | The software shall run repeated tasks for 30 minutes without crashing. On the physical robots, the connection to both robots shall not drop during this run. | Must | Hof | T | O-4, O-5 |
| NFR-3 | All computers and both robots shall communicate through one router-based local network that replaces the ESP32 access point. Met when the connection to both robots does not drop during the 30-minute run of NFR-2. | Must | Hof | T | O-2 |
| VR-1 | Every command shall first run successfully in the Digital Twin with the same settings before it is used on a physical robot. | Must | Rico | I | O-4 |
| VR-2 | Each requirement shall be verified with a written test procedure. Repeatable functions are tested at least 10 times, with a pass rate of at least 80 %. The coordinated task passes when, in at least 8 of 10 trials, the end-effector reference point lies inside a sphere of 10 cm radius around the target point, and the tool axis deviates by at most 5° from the target tool axis both in its angle to the XY plane and in its angle to the YZ plane of the task frame. | Must | Rico | I | O-4, O-5 |
| DR-1 | An updated setup guide and operator guide shall be delivered, covering start-up, shutdown and recovery after a failure. Known errors in the old guides are corrected, and both guides are checked by a team member who did not write them. | Must | Rico | I | O-6 |
| DR-2 | All code and configuration shall be kept in one repository with a README per package and English comments. The repository is handed over to the LGP. | Must | Lartey | I | O-6 |
| DR-3 | A handover package shall be delivered with the final report: test results, open issues with next steps, the CAD model and calculations of the mounting, and the electrical and computing concept (onboard computer controlling both robots, cabling, power supply). | Must | Rico | I | O-6 |

# 6. Inclusions and exclusions

This section shows what the project will do, what it will only do under certain conditions, and what it will not do.

## 6.1 Included

- Re-testing the inherited system: Kinova, Ridgeback R100-0135 and the simulation
- Migration of the Ridgeback onboard computer to ROS 2 Jazzy, replacing the ROS 1–ROS 2 bridge
- A router-based local network that replaces the ESP32 access point
- One common ROS 2 environment for both robots, controlled by the Ridgeback onboard computer
- Coordination software that splits a target into base and arm goals, runs the movements in order and reports their status
- Testing the coordinated task in the Digital Twin
- Design, manufacture and fitting of the mounting plate, including cable routing and the power supply of the arm
- Tests with both physical robots, first standing apart and then mounted together
- Safety measures that also apply to simulation work
- Handover of the repository, guides and documentation to the LGP
- EPS deliverables and project management

## 6.2 Conditionally included

These items are only done if the condition in the table is met. The technical supervisors confirm the condition in writing.

| Item | Condition |
| :- | :- |
| Manufacturing and fitting the mounting plate | The ENIT workshop confirms its capacity |
| Combined movement of both physical robots, side by side and mounted | The extended safety guidelines are approved by the technical supervisors (SR-2) |
| Mounting the router on the robot | The network concept shows that the router has to move with the robot; it is then fixed as required by MR-6 |

## 6.3 Excluded

- Repairing Ridgeback R100-0136
- Navigation with Nav2 or LiDAR, and obstacle avoidance
- Repairing the gripper or using a second Kinova, so no objects are grasped
- Grasping objects while the platform is moving
- Object detection and SLAM
- Changes to robot firmware, except the ROS 2 migration of the Ridgeback
- Testing outside the laboratory
- Moving from the virtual machine to a native Ubuntu computer
- Purchase of an extra computer to control the arm

# 7. Resources

## 7.1 Material resources

The status given below is the state handed over in June 2026 and is checked at milestone M3. Resources added by this project are listed with their planned use.

| Resource | Status |
| :- | :- |
| Kinova Gen3 robotic arm, 7 DoF | Working; gripper not usable (missing pin); MoveIt not configured |
| Clearpath Ridgeback mobile platform R100-0135 | Working |
| Clearpath Ridgeback mobile platform R100-0136 | Defective (boot fault) |
| Virtual machine | Working; slow simulation (real-time factor 10–24 % depending on hardware), not working on macOS |
| ROS 1–ROS 2 bridge | Working (Docker container) |
| Emergency stops | Working |
| Safety marking | Existing |
| Wireless access point (ESP32) | Working but unstable; caused both failed validation tests |
| Team laptops | Three x86 laptops (VM running), one macOS laptop (VM not running) |
| CAD software | Existing |
| Wi-Fi router | Planned purchase; replaces the ESP32 access point |
| Mounting plate | Designed by the team, manufactured in the ENIT workshop |

## 7.2 Human resources

- Clients and technical supervisors: Thierry Louge and Mourad Benoussaad.
- Management supervisor: Beth Newick.
- Project-management teaching staff of the EPS programme: Philippe Fillatreau.
- LGP laboratory and ENIT workshop technical staff.
- The Spring 2026 CENTAURUS team, as contact for questions on the inherited documents and software; Nathan Zandman (Saxion University) has already provided handover information to the team.
- Manufacturer support of Clearpath Robotics, already used for the Ridgeback boot fault, and of Kinova.
- The four team members, each working 21 hours per week on the project.

## 7.3 Non-material resources

### Duration

The project runs from the kick-off on 23 September to the final deadline on 17 December 2026. With 4 students working about 21 hours per week, this gives roughly 924 hours in total. Hours already worked before the kick-off are tracked in the team's internal planning.

### Inherited knowledge

Reports, guides, the virtual machine and the software from the teams BOB and CENTAURUS. They describe the state of June 2026 and contain some known errors.

## 7.4 Economic resources

The project has no budget of its own: hardware, software and workshop time are provided by the LGP and ENIT. The table lists the costs that were spent or are planned, as an estimate of what the project costs; it is not a spending limit.

| Item | Basis | Cost (€) |
| :- | :- | :- |
| Team labour | 924 h; employer cost per productive hour of a junior engineer (intermediate report, Tables 15–16) | 30,554 |
| Management supervision | 10 h as needed over the project × €71 | 710 |
| Technical supervision | Every two weeks from mid-semester, 1 h × 2 supervisors, about 4 meetings = 8 h × €71 | 568 |
| Intermediate and final review | 5 assessors × 2 h (preparation, presentation, evaluation) × 2 reviews = 20 h × €71 | 1,420 |
| AI assistant subscriptions (Claude Pro) | 4 persons × 4 months × approx. €21.42 | 343 |
| Mounting plate | ENIT workshop, internal cost, approx. | 130 |
| Wi-Fi router | Purchase, approx. | 90 |
| Cloud server for simulation | Approx. | 20 |
| **Total** |  | **33,835** |

Labour costs of the team are taken from the intermediate report (section 3.5). Supervisor costs are estimated in the same way: employer cost per productive hour (€71), based on a 40-hour week, 6 weeks of leave, public holidays and a 2.5 % sickness absence rate. If one team member needs higher usage limits, one month of a Claude Max 5x plan instead of Pro adds about €86. All figures are planning estimates.

## 7.5 Facilities

- The LGP laboratory test area with a safety perimeter marked on the floor. The robots and the test area are shared with other laboratory users, so sessions are planned in advance.
- The ENIT workshop, for the manufacture of the mounting plate.
- A team workspace for meetings and software work is Box 6 EPS. The physical robot workspace is at the LGP.

# 8. Constraints

## 8.1 Time

- The semester ends on 18 December 2026; no project work is planned after that date.
- Kick-off meeting on Wednesday, 23 September 2026 at 14:30 (week 39).
- Intermediate report and presentation: 15 October 2026 (week 42); internal deadline 8 October 2026.
- Final report and presentation: 17 December 2026 (week 51); internal deadline 10 December 2026.
- Holidays from 24 October to 1 November 2026, covering the whole of week 44, and the public holiday on 11 November 2026; no work is planned in these periods.
- Expected workload: according to the EPS time schedule, on average 21 hours per student per week.
- Availability of the supervisors for meetings.

## 8.2 Budget

The project has no budget of its own. Hardware, software and workshop time are provided by the LGP and ENIT; the costs are estimated in section 7.4.

## 8.3 Technical and organisational constraints

- At project start, the Ridgeback runs ROS 1 and can only talk to ROS 2 through the bridge, until it is migrated to ROS 2 Jazzy.
- Only one Ridgeback (R100-0135) works.
- The Kinova gripper cannot be used.
- The Kinova has no brakes and falls down if its power is cut.
- The safety limits are mandatory: Ridgeback translation at most 0.1 m/s, outermost point of the extended arm at most 0.1 m/s during rotation, Kinova at least 8 s per movement, plus the other safety rules (see section 5.3). Everything is tested in the Digital Twin first.
- The virtual machine makes the simulation slow and can cause communication timeouts with the Kinova.
- At project start, the Ridgeback is only reachable through the ESP32 Wi-Fi, until it is replaced by the router.
- The Ridgeback onboard computer runs the control of both robots; no extra computer is available.
- The robots may not be permanently changed without written approval of the supervisors.
- All documentation and code are in English.
- All results are handed over to the LGP at the end of the semester.

# 9. Risks

Risks are grouped with the 5M categories used by the Spring 2026 team: Man (people), Machine (hardware and software), Media (environment and external dependencies), Management (procedures and organisation) and Mission (objectives and scope). Severity (S), probability (P) and detectability (D) are rated from 1 to 5; the score is their product (1–125). Scores up to 15 are low, 16–30 medium, 31–44 high and 45 or more critical.

The table shows the ratings of the risk review on 16 November 2026. Preventive and corrective measures, early-warning indicators and the expected rating after the measures are kept in the risk and impact management table, which is part of the monitoring documents (D1). Owner roles: project manager (Gielen, Rico), safety officer (Rico), software lead (Lartey), hardware and mechanical lead (Gielen), network and IT lead (Hof), simulation lead (Lartey, Hof).

| ID | 5M | Risk | S | P | D | Score | Level | Owner |
| :- | :- | :- | :- | :- | :- | :- | :- | :- |
| R-01 | Man | Insufficient ROS 2 / robotics knowledge | 3 | 3 | 2 | 18 | Medium | Software |
| R-02 | Man | Injury during physical tests | 5 | 1 | 3 | 15 | Low | Safety |
| R-03 | Man | Execution of an incorrect command | 4 | 2 | 2 | 16 | Medium | Safety |
| R-04 | Man | Absence or long-term sickness | 2 | 3 | 1 | 6 | Low | PM |
| R-05 | Machine | Unstable Wi-Fi link to the Ridgeback | 4 | 4 | 2 | 32 | High | Network |
| R-06 | Machine | Kortex UDP timeouts in the virtual machine | 4 | 3 | 2 | 24 | Medium | Network |
| R-07 | Machine | Insufficient computing power | 3 | 4 | 1 | 12 | Low | Simulation |
| R-08 | Machine | Hardware failure of the Ridgeback | 5 | 2 | 3 | 30 | Medium | Hardware |
| R-09 | Machine | ROS 1 / ROS 2 bridge limits coordination | 4 | 3 | 3 | 36 | High | Software |
| R-10 | Machine | Arm collides with the Ridgeback | 5 | 4 | 3 | 60 | Critical | Simulation |
| R-11 | Machine | Onboard computer of the Ridgeback insufficient | 3 | 4 | 3 | 36 | High | Hardware |
| R-12 | Management | Lack of time | 4 | 5 | 2 | 40 | High | PM |
| R-13 | Management | Inaccurate inherited documentation | 2 | 3 | 2 | 12 | Low | PM |
| R-14 | Management | Slow communication with the lab / workshop | 3 | 4 | 2 | 24 | Medium | PM |
| R-15 | Media | Delay in manufacturing the mounting plate | 4 | 2 | 2 | 16 | Medium | Hardware |
| R-16 | Media | Cables and power of the arm on the base | 4 | 3 | 3 | 36 | High | Hardware |
| R-17 | Media | Virtual machine corruption or data loss | 4 | 2 | 3 | 24 | Medium | Network |
| R-18 | Mission | Simulation does not match reality | 3 | 3 | 3 | 27 | Medium | Simulation |
| R-19 | Mission | Objective O-3 not reached | 5 | 2 | 2 | 20 | Medium | Software |

# 10. Stakeholders

| Stakeholder | Interest and involvement |
| :- | :- |
| Clients UTTOP–LGP, represented by Thierry Louge and Mourad Benoussaad | Define the expectations, act as technical supervisors, confirmed the scope at the kick-off meeting (M1), approve conditional work and safety extensions, sign this document and accept the results |
| Management supervisor, Beth Newick | Supervises planning, documentation and organisation, signs this document, assesses the EPS deliverables |
| Project-management teacher, Philippe Fillatreau | Teaches the project-management methods applied in this document |
| CENTAURUS Autumn 2026 team (Lartey, Gielen, Rico, Hof) | Carries out the project and is assessed on its deliverables |
| ENIT, EPS programme | Hosts the programme, sets the calendar and the official deadlines |
| ENIT workshop | Manufactures the mounting plate; its capacity is a condition for the physical integration (section 6.2) |
| Home universities: Ostfalia University of Applied Sciences (Joshua Lartey), University of Antwerp (Jean Gielen), Instituto Tecnológico de Celaya, TecNM (Manuel Rico), Saxion (Melanie Hof) | Recognise the semester in the students' studies |
| LGP laboratory staff and other laboratory users | Provide access to the robots and the test area, share the robots with the team |
| Future EPS teams | Continue CENTAURUS from the handover package, repository and guides |
| Previous teams BOB (autumn 2025) and CENTAURUS (spring 2026) | Authors of the inherited software and documents; source of answers on inherited work |
| ECOSYSPRO project | The research context of which this work is part |
| Kinova and Clearpath Robotics | Manufacturers of the robots; provide documentation and technical support |

# 11. Deliverables and milestones

## 11.1 Deliverables

The deliverables follow the work breakdown structure of the intermediate report (Table 7). Each technical deliverable closes one objective.

| ID | Deliverable | What is handed over | Objective | Milestone |
| :- | :- | :- | :- | :- |
| D1 | Project management documents | Specification document, WBS, Gantt chart, 5M risk analysis with preventive and corrective actions, cost estimate, monitoring records | – | M1, M2 |
| D2 | EPS documents | Intermediate report and presentation, final report and presentation with demonstration | – | M2, M9 |
| D3 | Verified inherited system | Test records of the Kinova, Ridgeback and simulation tests; inherited-state assessment report with a register of open items | O-1 | M3 |
| D4 | Common ROS 2 environment | Ridgeback running on ROS 2 Jazzy, migration plan with backup, router-based laboratory network, common-environment check record | O-2 | M4 |
| D5 | Coordination software | ROS 2 packages, software architecture and interface specification, repository with build instructions | O-3 | M6 |
| D6 | Digital Twin | Simulation model of the Kinova mounted on the Ridgeback, sim/real launch configuration, simulation validation record | O-4 | M7 |
| D7 | Physically integrated system | Mounting plate design with calculations, extended Operation & Safety Guidelines, electrical and computing concept, mounted robot, test records | O-5 | M5, M8 |
| D8 | Documentation and handover package | Updated setup guide, operator guide, updated Test & Verification Report, VirtualBox virtual machine and Docker image of the development environment, backlog and known issues | O-6 | M9 |

## 11.2 Milestones

Each milestone closes when all its exit criteria are met. In version 1.3, the final review was milestone M3; it is now M9.

| ID | Milestone | Exit criteria | Depends on | Target |
| :- | :- | :- | :- | :- |
| M1 | Signed specification document | Signed by the team, the technical supervisors and the management supervisor; scope decision recorded (physical work and manufacture of the plate included) | – | Week 39, 23 September |
| M2 | Intermediate report and presentation | Report submitted before 8 October, 17:00; presentation given | M1 | Week 42, 15 October |
| M3 | Inherited system verified | Kinova and Ridgeback tests passed in at least 8 of 10 trials; simulation test repeated 3 times with the real-time factor recorded; inherited-state report filed | M1 | Week 43, 23 October |
| M4 | Common ROS 2 environment operational | Migration plan approved; Ridgeback running on ROS 2 Jazzy without the bridge; both robots, controlled by the Ridgeback onboard computer, execute different commands at the same time, 5 consecutive times without a crash, in the Digital Twin and on the physical robots | M3 | Week 45, 6 November |
| M5 | Physical integration released | Drawings and calculations released to the workshop; extended safety guidelines approved by the technical supervisors | M1 | Week 45, 6 November |
| M6 | Coordination software validated | All functions passed in at least 8 of 10 trials in the Digital Twin; commands above the safety limits refused in 10 of 10 trials; a cancel stops both robots within 1 s; code and READMEs in the repository | M4 | Week 47, 20 November |
| M7 | Digital Twin validated | Coordinated task meets the tolerance of VR-2 in at least 8 of 10 trials; 30-minute run without a crash | M6 | Week 48, 27 November |
| M8 | Physically integrated system validated | Unattached coordinated test done; plate fitted and arm mounted (week 48); coordinated task meets the tolerance of VR-2 in at least 8 of 10 trials on the mounted system, within the safety limits; 30-minute run without connection loss; every session checklist filed | M4, M5, M7 | Week 50, 8 December |
| M9 | Final review and handover | Final report submitted before 10 December; environment rebuilt on 2 computers by a non-author; presentation given; handover package received by the LGP | M7, M8 | Weeks 50–51, 10 and 17 December |

# 12. Plans A, B and C

The plans define what the project delivers at three levels of completion. Plan A is divided into three parts.

| Plan | Description | Delivers |
| :- | :- | :- |
| A – optimistic | Mechanical integration (plate + cable management + counterweight) and collaborative control | O-1 to O-6, arm mounted on the platform |
| A.1 – onboard control | The Ridgeback onboard computer controls both robots, standing apart; the target is sent from an external workstation | O-1 to O-4; coordinated task on the physical robots standing apart |
| A.2 – mechanical and electrical integration | Mounting plate fitted, cables routed, power supply checked, Kinova connected to the onboard computer | O-5 in part; MR-1 to MR-6 verified |
| A.3 – validation of the mounted system | Extended safety guidelines approved (SR-2); coordinated task passes VR-2 on the mounted robot | O-1 to O-6, arm mounted on the platform |
| B – realistic | Update to ROS 2, control from one computer, Wi-Fi router | O-1, O-2, O-3, O-4 and O-6; both robots controlled from one ROS 2 environment; coordinated task validated in the Digital Twin |
| C – minimum viable | Reproduce what the previous group did, separate coordinated control on the Digital Twin and in real life | O-1 and O-6; inherited system reproduced, each robot controlled separately in simulation and on hardware; SR-1, SR-3, SR-4 remain Must |

# 13. Glossary

| Term | Meaning |
| :- | :- |
| 5M | Risk categories used in section 9: Man, Machine, Media, Management, Mission |
| Action (ROS 2) | A ROS 2 communication pattern for long-running tasks: a goal is sent, feedback is received during execution and a result at the end |
| Bridge (ROS 1 – ROS 2) | Software that passes messages between ROS 1 and ROS 2; at project start it runs in a Docker container in the virtual machine |
| CAD | Computer-aided design; software for 3D models, drawings and calculations of mechanical parts |
| Digital Twin | In this document: the Gazebo and RViz simulation of the Kinova mounted on the Ridgeback, in which the team's coordination software runs with the same parameters as on the physical robots. Live synchronisation with the physical robots is not implied |
| Docker | Software that packages an application with everything it needs into an image that runs the same way on different computers; used to hand over the development environment |
| DoF | Degree of freedom: an independent direction of motion; the Kinova arm has 7 joints and therefore 7 DoF |
| ECOSYSPRO | The project of which this work is part; named as context only |
| End effector | The tool end of the robot arm, where a gripper or tool is attached |
| ESP32 | A small microcontroller board, used at project start as a Wi-Fi access point |
| Gazebo | Simulation software that computes the physical motion of robot models |
| Kortex Web App | The Kinova web interface for monitoring the arm, limiting its speed and running predefined actions such as Retract |
| LGP | Laboratoire de Génie de Production, the ENIT research laboratory that is the client |
| LiDAR | Laser sensor that measures distances to surrounding objects |
| MoveIt | ROS software for planning arm motions with collision checking |
| Namespace (ROS 2) | A prefix in front of node and topic names that keeps the names of one robot apart from those of another; for the Ridgeback it is based on its serial number |
| Nav2 | ROS 2 software for autonomous navigation of mobile robots |
| Node | A program in a ROS system that performs one function and communicates with other nodes |
| Onboard computer | The computer built into the Ridgeback; in this project it runs the control of both robots |
| Real-time factor (RTF) | Ratio of simulated time to real time; 100 % means the simulation runs in real time |
| ROS, ROS 1, ROS 2 | Robot Operating System, a software framework for robots; ROS 1 (here Noetic) is the older generation, ROS 2 (here Jazzy) the current one |
| Router | Network device that connects the computers and both robots in one local network; replaces the ESP32 access point |
| RViz | ROS visualisation tool that shows robot models, positions and planned motions without simulating physics |
| S, P, D | Risk ratings used in section 9: severity, probability and detectability |
| SLAM | Simultaneous localisation and mapping: building a map while locating the robot in it |
| T, D, A, I | Verification methods: test, demonstration, analysis, inspection |
| Task frame | Reference frame for target poses: origin on the floor below the rotation centre of the platform at its start pose, x axis along the start heading, XY plane on the laboratory floor (section 5) |
| Transport posture | A predefined, collision-free arm position held while the platform moves (SR-6) |

# Signatures

By signing, the parties agree that this document is the baseline of the CENTAURUS project for the Autumn 2026 semester; any change to scope, objectives or requirements needs a new version signed by the same parties.

### Project team

| Joshua Lartey | Jean Gielen | Manuel Rico | Melanie Hof |
| :- | :- | :- | :- |
| Date:    Place: | Date:    Place: | Date:    Place: | Date:    Place: |

### Supervisors and client

| Mourad Benoussaad | Thierry Louge | Beth Newick |
| :- | :- | :- |
| Date:    Place: | Date:    Place: | Date:    Place: |

Version 1.4 — written by team CENTAURUS — 16 November 2026

# Additional notes

This section is not part of the specification. It records the status on 17 November 2026 and developments outside the specification.

### Current status

- The Ridgeback R100-0135 runs Ubuntu 24.04 with ROS 2 Jazzy since 9 November 2026; the ROS 1–ROS 2 bridge is no longer used. The namespace of the Ridgeback is now r100\_0135.
- The router-based network is set up. The Kinova is not yet connected to the onboard computer of the Ridgeback by cable, so it is not yet part of the network.
- The mounting plate is being manufactured in the ENIT workshop; completion is expected on 26 November 2026.
- The onboard computer of the Ridgeback was chosen to control both robots; no extra computer is used.

### Side developments

- One team member runs the simulation on a cloud server and uses a Docker container on macOS for the physical Kinova, because the handover virtual machine does not run on his ARM laptop.
- The team has built up knowledge on odometry and object detection, including ideas for reducing the speed when an object is detected nearby. This is outside the scope and a recommendation for the next team.
- The router was delivered later than planned.
- The risk register of 16 November 2026 still lists the router as not delivered (risk 5) and the computer decision as open (risk 11); both are to be updated at the next risk review.
