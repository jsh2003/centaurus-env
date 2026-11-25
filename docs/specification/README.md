# Specification

| File | Version | Status |
|---|---|---|
| `Specification_V1.4.md` | 1.4, 16 Nov 2026 | **Binding baseline since 18 Nov 2026.** Not signed again: the supervisors agreed orally that all changes had been discussed beforehand and recorded in the meeting minutes. Repository copy of the Google Doc `Specification_Document_V1.4_INTERNAL`, transcribed 18 Nov 2026 |
| — | 1.3, 23 Sep 2026 | Signed (milestone M1), **superseded** by V1.4. PDF and Markdown in the team Drive |

This repository is private; the document lists team e-mail addresses and a cost estimate, so do not
copy it to a public place.

## What V1.4 changes for the software

Read against `main` on 18 Nov 2026; status column updated 19 Nov 2026 after the team decisions.

| # | Topic | V1.4 | Decision / status (19 Nov) | Open | Owner |
|---|---|---|---|---|---|
| 1 | Task frame origin | floor below the rotation centre at the start pose | ADR-013: origin = start pose of `base_link` (wheels symmetric around it), `front_tip_offset_m` removed (merged, #41) | acceptance floor marks at the platform centre | Lartey, Rico |
| 2 | FR-4 base tolerance | none; report the measured stop pose | 10 cm / 5° stays the controller's internal stop criterion; CLAUDE.md §3 / §6 updated | test procedures | Lartey, Rico |
| 3 | SR-3 rotation | tip of the extended arm ≤ 0.1 m/s during rotation | **Translation and rotation limits apply separately** (18 Nov): combined motion may exceed 0.1 m/s at the tip, accepted as rare. `config_schema` refuses a start when ω_max × (distance arm axis–rotation centre + reach) > 0.1 m/s | done 24 Nov: arm axis 0.215 m forward → `base.max_angular_speed_radps` and the hard limit `angular.z` in both `robot.yaml` = 0.089 rad/s | Hof, Gielen |
| 4 | VR-2 tool axis | ≤ 5° to the target axis in its angle to the XY plane and to the YZ plane | **No two-plane computation in software** (18 Nov). Tilt (angle to XY) from the arm's joint states; heading: base heading change measured with a phone app + tool-axis heading relative to the arm base from FK, which `task_server` logs at DONE | written test procedure | Rico, Lartey |
| 5 | Compute location | onboard computer controls both robots | decided; CLAUDE.md §4, ADR-008 deployment | — | Hof |
| 6 | NFR-3 in ADR-008 | router network | reference fixed in the ADR-008 review | — | Hof |
| 7 | Milestones | M8 8 Dec, plate week 48 | CLAUDE.md §1 updated | — | Rico |
| 8 | Owners | DR-2 Lartey, MR-6 Gielen | CLAUDE.md §3 updated | — | Rico |
| 9 | Scope §6.3 | no LiDAR navigation / obstacle avoidance | — | decide whether branch `sd5.3-lidar-proximity-guard` (ADR-010) is a safety extension (SR-2) or stays a recommendation | Rico, Lartey |
| 10 | SR-5 trigger | link to the Kinova or the workstation, software failure | ADR-008: operator heartbeat chosen; Kinova link loss implemented (#34) | operator heartbeat implemented 19 Nov (`/centaurus/operator_heartbeat`, node `operator_heartbeat`); timeout after the Wi-Fi measurement | Hof |

Unchanged in substance: FR-2, FR-3, FR-5, FR-6 (Should), FR-7, FR-8, SR-4, SR-6, NFR-1, NFR-2, VR-1,
DR-1, DR-2, DR-3, the 0.1 m/s translation and 8 s arm limits, and the 10 cm sphere of VR-2.
