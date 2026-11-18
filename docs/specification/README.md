# Specification

| File | Version | Status |
|---|---|---|
| `Specification_V1.4_draft.md` | 1.4, 16 Nov 2026 | **Draft, not signed.** Repository copy of the Google Doc `Specification_Document_V1.4_INTERNAL` (master stays in Drive until signed), transcribed 18 Nov 2026 |
| — | 1.3, 23 Sep 2026 | **Signed baseline** (milestone M1). Not in the repository; PDF and Markdown in the team Drive |

Until V1.4 is signed, V1.3 is the baseline and V1.4 thresholds are team proposals (V1.4 §5:
"become binding once this document is signed"). This repository is private; the document lists
team e-mail addresses and a cost estimate, so do not copy it to a public place.

## What V1.4 changes for the software

Read against `main` on 18 Nov 2026 (`CLAUDE.md`, `docs/SD5.1_architecture.md`, `config/common.yaml`,
code). Nothing in the code is changed yet: each row is an open item for its owner.

| # | Topic | V1.4 | Repository today | Needed if V1.4 is signed | Owner |
|---|---|---|---|---|---|
| 1 | **Task frame origin** (§5, glossary) | floor below the **rotation centre of the platform** at the start pose | origin below the **front tip** (`task_frame.fix_task_frame(start, front_tip_offset_m)`, `splitter.front_tip_offset_m`, CLAUDE.md §6, agreed 9–10 Nov) | set the offset to 0 (base reference point = rotation centre) or drop the parameter; update CLAUDE.md §6, acceptance procedure (floor marks) and tests. Check that `base_link` is the rotation centre of the mecanum base | Lartey, Hof, Rico |
| 2 | **FR-4 base tolerance** | no separate base tolerance; report arrival **with the measured stop pose**; acceptance only on the end effector (VR-2) | `base_interface` succeeds only within 10 cm / 5° (`goal_check`, `base.position_tolerance_m`, `base.yaw_tolerance_deg`); `MoveBase` result already carries the measured stop pose | keep 10 cm / 5° as the controller's internal stop criterion (it is no longer a requirement), and say so in docs and test procedures; no interface change | Lartey |
| 3 | **SR-3 rotation limit** | during rotation the **outermost point of the fully extended arm** ≤ 0.1 m/s; arm speed also limited in the Kortex Web App | `base.max_angular_speed_radps: 0.1` ("0.1 m/s at 1 m radius") | ω_max = 0.1 m/s / r with r = horizontal distance from the rotation centre to the extended tip ≈ \|t\| + 0.90 m (Gen3: tip 1.187 m from `arm_0_base_link` when straight, shoulder 0.28 m above it; sim FK 17 Nov). 0.1 rad/s is inside the limit only while \|t\| ≤ 0.10 m. Derive ω_max from t in the config check instead of a constant. Open: does the limit apply to translation + rotation combined? | Hof (SR-3), Gielen (t) |
| 4 | **VR-2 tool axis** | ≤ 5° from the target axis **both in its angle to the XY plane and in its angle to the YZ plane** of the task frame | one angle between achieved and target axis (`task.tool_axis_tolerance_deg`, `ExecuteTask.orientation_error_deg`) | compute and log the two plane angles (and keep the total angle for information); the result is still 0.0 until the end-effector pose reaches `task_server` (CLAUDE.md §8) | Rico (VR-2), Lartey, Hof |
| 5 | **FR-1 / compute location** | the **Ridgeback onboard computer controls both robots**; the workstation only sends the target and shows RViz; no extra computer (§6.3) | CLAUDE.md §4: compute location undecided; ADR-008 (proposed) already deploys all nodes on the Ridgeback PC | record the decision (CLAUDE.md §4, ADR-008 status); connection-loss detection as in ADR-008 | Hof |
| 6 | **NFR-3** | router-based local network replacing the ESP32 | ADR-008 cites "NFR-3 (round trip to the arm below 2 ms)" | fix the reference in ADR-008 (the 2 ms figure is not in V1.4) | Hof |
| 7 | **Milestones** | M7 27 Nov; plate fitted week 48 (completion expected 26 Nov); **M8 8 Dec**; M9 10 / 17 Dec | CLAUDE.md §1: M8 4 Dec, plate week 47 | update the table in CLAUDE.md §1 once signed | Rico |
| 8 | **Owners** | DR-2 Lartey; MR-6 Gielen; VR-1, VR-2, DR-1, DR-3 Rico | CLAUDE.md §3: DR-2 Hof, MR-6 Lartey | update the owner line in CLAUDE.md §3 | Rico |
| 9 | **Scope** (§6.3) | excluded: Nav2 / LiDAR navigation and obstacle avoidance, object detection; speed reduction near objects is a recommendation for the next team | branch `sd5.3-lidar-proximity-guard` adds a LiDAR proximity stop (disabled by default) | decide before merging whether it is a safety extension (SR-2, supervisors) or stays a recommendation outside scope | Rico, Lartey |
| 10 | **SR-5 trigger** | connection loss between onboard computer and **Kinova or workstation**, or software failure | heartbeat `task_server` → `base_interface`; ADR-008 compares operator-side inputs | covered by the ADR-008 decision (operator heartbeat) | Hof |

Unchanged in substance: FR-2, FR-3, FR-5, FR-6 (Should), FR-7, FR-8, SR-4, SR-6, NFR-1, NFR-2, VR-1,
DR-1, DR-2, DR-3, the 0.1 m/s translation and 8 s arm limits, and the 10 cm sphere of VR-2.
