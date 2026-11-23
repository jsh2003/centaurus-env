# Sources for the Final Report outline

Companion to `final_report_outline.md`. Lists every source the outline uses and the report sections it
feeds. Repository paths are given at commit `2f89cf1` (main, 23 Nov 2026) unless noted. "Drive" means the
team Google Drive (not in Git; content not verified by this outline unless the repository quotes it).

Evidence labels used in the outline (as in draft chapter 5): **[V]** verified on the system, **[C]** from
code, **[D]** only in a document, **[A]** assumption.

## 1. Report draft and external inputs

| Source | Where | Feeds sections | Notes |
|---|---|---|---|
| `Draft_final_report` (export of the Google Doc, Drive `D8_Final_report_and_handover/Final Report`) | local `_inputs/Draft_final_report.md`, not in Git | Review notes 1, 2, 3, 5; headings of every section; Executive Summary; Glossary; 5.5 register (OI-01 … OI-22) used by 10.4, 14.2 | Chapters 1, 2, 3, 5 written; 4, 6–14, appendices headings only |
| Final report of the Spring 2026 team (`Final Document Centaurus 2026`, Drive) | not in `_inputs/` for this run | 4.x (structure reference), 1.5, 5.x | [CHECK] structure of its chapter 4 against the draft before writing 4.1–4.6 |
| Intermediate report (Oct 2026), Drive | not in Git | 4.1 (WBS, Table 7), 4.2, 4.5 (Tables 15–16), Appendix B (Table 5), Appendix D | quoted by `Specification_V1.4.md` §4, §7.4, §11.1 |
| Weekly monitoring sheets (RAG), risk and impact management table, meeting minutes, Drive | not in Git | 4.3, 4.4, 4.6, 12.1–12.3, Appendix G, Appendix I | quoted by Specification V1.4 §9 |
| Specification V1.3 (signed 23 Sep 2026), PDF and Markdown, Drive | not in Git | 12.4, Appendix A | `docs/specification/README.md` names its location |
| `CENTAURUS_Network_Architecture_SD4.2` (Hof), Drive | not in Git | 6.3, 9.3 | quoted by ADR-008 (dated 17 Nov there) and `docs/SAFETY.md` §10 (dated 6 Nov there) |
| `Ridgeback_R100-0135_Drive_Test_Procedure` (Hof, 9 Nov), `Kinova_setup_&_test` v5 (20 Oct), Drive | not in Git | 5.2, 9.4, Appendix J, Appendix L | quoted by `docs/SAFETY.md` §10 |
| Operation & Safety Guidelines V0.1 (Spring 2026 team, 19 Jun 2026) | Drive / handover | 9.4, Appendix J | basis of `docs/SAFETY.md` |
| Test & Verification Report V0.1 (Spring 2026) | handover | 5.x, 10.3, Appendix M | Tests #1–#3 |
| Mounting plate SOLIDWORKS files, `Assem39.SLDASM`, Drive `03_CAD` | not in Git | 8.1, 9.1, Appendix O | only the plate STEP/PDF are in Git |

## 2. Repository: project baseline

| Source | Feeds sections |
|---|---|
| `CLAUDE.md` | every section (most compact current state); 7.x, 8.x, 13.1, Glossary |
| `docs/specification/Specification_V1.4.md` | 2.x review, 4.4 (§9 risk table), 4.5 (§7.4 cost table), 4.6, 11.1 (requirement list), 11.2 (§12 plans), 12.4, Glossary (§13), Appendices A, B, C, H |
| `docs/specification/README.md` | Review notes 2; 12.4 (V1.4 changes and software effect, items 1–10) |
| `README.md` (repository root) | 6.4, 10.1, 10.2 (rebuild steps, `centaurus.repos`, Docker on Apple Silicon, known limitations) |
| `centaurus.repos`, `setup.sh`, `patches/` | 6.4, 10.2, Appendix K |
| `Dockerfile.kinova` | 5.2, 6.4, 10.2 |
| `.github/workflows/ci.yml` | 7.1, 10.2, 11.1 (CI = build + linters + L1/L2 tests in `ros:jazzy`) |

## 3. Repository: decisions

| Source | Feeds sections |
|---|---|
| `docs/adr/ADR-006_twist_mux_input.md` | 7.3, 7.6, 13.1, Appendix N |
| `docs/adr/ADR-007_move_base_frame.md` | 7.1, 7.2, 7.3, 7.5 |
| `docs/adr/ADR-008_mounted_arm_startup.md` | 6.5, 7.6, 7.7, 8.1, 9.3, 9.4, 9.5, 10.1 (deployment, plan steps 1–10, go / no-go 27 Nov, safety review S1–S10) |
| `docs/adr/ADR-011_continuous_arm_joints.md` | 5.2 review, 7.4 |
| `docs/adr/ADR-012_twist_mux_input_and_hard_speed_limit.md` | 6.2, 7.3, 7.6, 9.4 |
| `docs/adr/ADR-013_execute_task_goal_convention.md` | 7.2, 8.2, 11.1 (task frame, flange centre) |
| `docs/adr/ADR-014_digital_twin_completion.md` | 7.4, 7.7, 8.1, 10.4 |
| `docs/DECISIONS_2026-11-19.md` (D-01 … D-31) | 7.2–7.7, 8.1–8.3, 12.3, Proposed Decision Log |
| Branches `sd5.3-lidar-proximity-guard` (ADR-010), `sd5.6-go-to-station` (remote, not merged) | 14.2, 14.3 (recommendations only; not read in this run) |

## 4. Repository: dated records

| Source | Feeds sections |
|---|---|
| `docs/2026-09-12_handover-recovery-log.md` | 5.1 review, 6.4 (options evaluated §4), 10.4, Appendix P |
| `docs/2026-11-05_inventory.md` | 5.1 review, 6.4, 10.4 |
| `docs/2026-11-12_sim_topics.md`, `docs/2026-11-12_sim_checks.md` | 7.1, 7.7, 8.1, Appendix N |
| `docs/2026-11-13_kinova-docker-real-arm.md` | 5.2 review, 6.4, 9.5 |
| `docs/2026-11-17_moveit_gate.md` | 7.4, 8.3 |
| `docs/2026-11-19_kinova_on_ridgeback_network.md` | 5.5 review, 6.3, 6.5, 9.3, 9.5, 10.1 |
| `docs/2026-11-24_hardware_test_plan.md` (plan, not run) | 8.2, 9.5, 11.1, 12.1 |
| `docs/2026-11-24_lab_software_on_robot.md` (checklist, not run) | 6.3 (T4.2.e rerun), 6.5, 9.5, 10.1 |
| `docs/Ridgeback_R100-0135_ROS2_Interface.md` | 6.2, 6.3, 7.3, 7.6, Appendix N |
| `docs/tests/2026-11-17_test4_ridgeback_ros2_summary.md` and PDF V1.1, `docs/tests/README.md` | 5.3 review, 6.2, 6.3, 10.3, Appendix M |
| `docs/SAFETY.md` (0.2-draft, not approved) | 9.4, 10.1, 11.1 (SR-1, SR-2), Appendix J |
| `docs/SD5.1_architecture.md` | 7.1, 7.5, Appendix N |
| `docs/hardware/README.md`, `docs/hardware/2026-11-05_mounting_plate.{pdf,step}` | 8.1, 9.1, Appendix O |
| `docs/goals/2026-11-19_digital_twin_goal.md`, `docs/goals/2026-11-19_progress.md`, `docs/goals/2026-11-19_pr_work_branch_to_main.md` | 7.x, 8.2, 8.3, 12.1, 12.5, 13.2 |

## 5. Repository: code, configuration and results

| Source | Feeds sections |
|---|---|
| `packages/centaurus_interfaces/{action,msg,srv}` (ExecuteTask, MoveArm, MoveBase, ComputeArmGoal, TaskStatus, ArmStatus, BaseStatus, Heartbeat) | 7.1, Appendix N |
| `packages/centaurus_coordinator/` (`task_server_node.py`, `operator_heartbeat_node.py`, `core/target_splitter.py`, `core/task_frame.py`, `core/state_machine.py`, `core/task_runner.py`, `core/safety_supervisor.py`, `core/config_schema.py`) and its `test/` | 7.1, 7.2, 7.5, 7.6, 7.7 |
| `packages/centaurus_arm/` (`arm_interface_node.py`, `moveit_ik_backend.py`, `core/*.py`) and its `test/` | 7.4, 7.6 |
| `packages/centaurus_base/` (`base_interface_node.py`, `pose_source.py`, `motion_backend.py`, `core/*.py`) and its `test/` | 7.3, 7.6 |
| `packages/centaurus_bringup/` (`launch/centaurus.launch.py`, `launch/centaurus_sim.launch.py`, `config/{common,sim,real,real_unattached,mount_attached,named_poses}.yaml`, `clearpath/sim/robot.yaml`, `centaurus_bringup/clearpath_setup.py`) | 7.7, 8.1, 10.2 |
| `packages/centaurus_tests/` (`doubles/`, `scenarios/`, `sysid/`, `report.py`) | 7.1, 8.2, 8.3, 9.5, 10.3 |
| Package READMEs `packages/*/README.md` | 7.x, 10.2 (DR-2) |
| `config/robot_r100-0135_DRAFT.yaml`, `config/r100-0135_wifi-powersave-off.service` | 6.2, 6.3, 7.4 (MoveIt off on the robot), 9.3 |
| `results/2026-11-19/` (README, CSV + Markdown per scenario, sysid S1/S2) | 7.x evidence, 8.3, 11.1, Executive Summary |
| `git log --since=2026-09-01` on `main` (79 commits, PR #4 … #50) | 12.1, 12.5, Proposed Decision Log |
