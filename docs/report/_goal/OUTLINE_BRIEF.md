# Brief: detailed writing outline for the CENTAURUS Final Report (EPS Fall 2026)

This brief is the full instruction set for the `/goal` run. Work autonomously; do not stop to
ask for approval. Where you are unsure, write `[CHECK] <what to verify>` and continue.

## Context
CENTAURUS team (EPS Fall 2026, ENIT/UTTOP Tarbes, LGP): Kinova Gen3 (7 DOF) + Clearpath
Ridgeback R100-0135 as one mobile manipulator under ROS 2 Jazzy.
Team and owner tags (use these exact surnames in [OPEN] items):
- Lartey: team lead, base/arm motion, coordination software, digital twin, repository
- Hof: ROS 2 migration, network/router, digital twin, coordination software
- Gielen: mounting plate, mechanical/electrical integration, PM/monitoring, risks, communication
- Rico: safety, verification/tests, documentation, PM/monitoring, measurement tools, minutes
Key dates: plate ready ~26 Nov, M7 27 Nov, M8 8 Dec, internal report deadline 10 Dec,
final presentation 17 Dec 2026.

## Inputs (read all before writing)
- `CLAUDE.md` first; follow its hard rules. It is the most compact current state of the project.
- `_inputs/Draft_final_report.*`: current draft (uploaded by Josh, not in git). Chapters 1, 2, 3
  and 5 are written. Executive Summary, Glossary, Chapter 4, Chapters 6–14 and Appendices A–P are
  headings only. If `_inputs/` is missing or empty, stop and say so.
- `docs/specification/Specification_V1.4.md` and `docs/specification/README.md`: V1.4 is binding
  since 18 Nov 2026 (oral agreement of the supervisors, not re-signed); it replaces V1.3 (signed
  23 Sep). Section 12.4 must list every V1.3 → V1.4 change (e.g. FR-4: V1.3 had a 10 cm / 5° base
  tolerance; V1.4 has none, acceptance only at the end effector, VR-2). Where the draft still says
  "[Check: state whether V1.4 has been signed]", the review note gives this answer.
- Other files in `_inputs/` if present (previous team's final report as structure reference,
  intermediate report, monitoring sheets).
- This repository is the single source of truth: `docs/adr/` (every ADR), `docs/DECISIONS_*.md`,
  `docs/goals/` (progress records), `docs/SD5.1_architecture.md`, `docs/SAFETY.md`,
  `docs/tests/`, `docs/hardware/`, the dated records in `docs/`, package READMEs, `config/`,
  launch files, `centaurus.repos`, CI config, `results/`, and `git log --since=2026-09-01 --stat`
  (fetch more history with `git fetch --depth=1000 origin main` if the clone is shallow).

## Branch and repository rules
- All work happens on branch `report/final-outline`, which was created from `main` and already
  contains this brief in `docs/report/_goal/`. Never commit to, merge into or push to `main`
  (main requires approval by another team member). Pushing `report/final-outline` is allowed.
- `_inputs/` must never be committed. Keep it out of git with `.git/info/exclude` (local only),
  not with `.gitignore`, so that no change to `.gitignore` reaches main.
- The scaffolding folder `docs/report/_goal/` (this brief, the checker, the goal text) must not
  end up on main. Remove it in the last commit (see "Done when").

## Deliverables
1. `docs/report/outline_sources.md`: which sources feed which section (written first, no waiting).
2. `docs/report/final_report_outline.md`: the outline (format below).
3. Commits on `report/final-outline` (conventional commit messages, one per chapter group).

## Format of `final_report_outline.md` (the checker `docs/report/_goal/check_outline.py` enforces this)
- One heading per section, numbered and titled exactly as in the draft, e.g.
  `### 6.1 Options Considered: ROS 1–ROS 2 Bridge vs. Migration`.
  Special headings: `## Executive Summary`, `## Glossary`, `### Appendix A – <title>` … `### Appendix P – <title>`.
- No other headings inside a section. The blocks are bold labels on their own line, followed by
  `- ` bullets:

```
### 7.3 Base Motion and Arrival Criterion (FR-4)
**Purpose**
- one line: which question this answers for the supervisors
**Must contain**
- 5–15 near-sentence bullets in reading order (facts, not topic words)
**Key facts with source**
- <fact> — src: <repo path@commit | ADR-xxx | doc name §x | Draft §x> [V|C|D|A]
**Figures and tables**
- <table/figure>: columns …; data from …
**Covers**
- FR/MR/SR/NFR/VR/DR IDs, O-x, M-x, D-x
**[OPEN] data still needed**
- <what> — owner: <Lartey|Hof|Gielen|Rico> — by: <date or milestone>
**Writing notes**
- length estimate in pages, cross-references, pitfalls
```

- Every bullet under **Key facts with source** contains `src:` (or `src: [OPEN]` if no source exists).
- Minimums: **Must contain** at least 5 bullets (Appendices: at least 2). Glossary: at least 25
  terms under **Must contain**, each `- TERM: one-line definition`.
- Appendices need only **Purpose**, **Must contain** and **Key facts with source**.
- Evidence labels as in draft chapter 5: [V] verified on the system, [C] from code, [D] only in a
  document, [A] assumption.
- For written chapters 1, 2, 3 and 5 do NOT rewrite. Add `## Review notes – Chapter N` (N = 1, 2, 3, 5)
  with at least 3 bullets each: inconsistencies, placeholders, facts the repo contradicts.
  Check at least: duplicate "1.2 Team" heading; empty development-environment cell in the
  Table of 1.5; "[check]" emails; "Table 5.7" reference without numbered tables; router date
  (16 vs 17 Nov); whether V1.4 is signed; missing French teacher / PhD names in Acknowledgements.
- End of file: `## Open items by owner` with `### Lartey`, `### Hof`, `### Gielen`, `### Rico`
  (every [OPEN] item from the whole outline, grouped), then `## Proposed Decision Log entries`
  (decisions found in commits/docs that have no ADR yet; at least the heading, bullets if any).

## Content guidance (minimum; extend from repo evidence)
- Executive Summary: problem, approach, plan level reached (A.1/A.2/A.3/B/C), key numbers, main
  open items. Numbers that depend on future tests are [OPEN].
- Glossary: every acronym and project term in chapters 1–14 (DDS, RMW, QoS, TF, IK/FK, RTF, ADR,
  Digital Twin as defined in 2.1, task frame, transport pose, …).
- Chapter 4: structure of V1.4 and of the previous team's report (WBS, roles/RACI, Gantt + critical
  path, 5M risk table with preventive/corrective actions, budget, communication/meetings). No
  invented hours or costs; mark them [OPEN].
- Chapter 6: 6.1 bridge vs migration as a decision table with its ADR; 6.2 migration steps actually
  done on 9 Nov, ROS 1 disk backup status (OI-19); 6.3 network from the Network Architecture doc,
  incl. Wi-Fi power-save fix and the 0.75 s stall (T4.2.e); 6.4 VM vs repo vs cloud VM vs Docker
  (reference Table in 3.1, don't repeat); 6.5 FR-1 evidence (5× simultaneous commands, sim and real).
- Chapter 7: derive the architecture strictly from the code: every node, its topics/services/actions,
  parameters (namespaces as parameters, FR-2) and tests (unit/node/scenario as in 3.7). For each
  FR/SR in 7.2–7.7: implementation (file/function), test (test file), current CI status.
  ROS 1, ros1_ros2_bridge and ESP32 are retired; never present them as part of the solution.
- Chapters 8–9: model of the mounted system (mount link OI-07), test procedure per VR-1/VR-2,
  NFR-2 30-min run; plate concepts, calculations (safety factor 2, MR-1–MR-6, OI-18 modal
  analysis), workshop fitting, power/cabling, extended safety guidelines (SR-2) and approval status.
- Work not done yet (e.g. 8.3, 9.2, 9.5, 11, 12.1–12.2): write the expected structure and the exact
  pass criteria from V1.4 with empty result slots, e.g. "Trials 1–10: pass/fail, EE position error
  [cm], tool-axis error [°]; pass if ≥ 8/10 inside 10 cm sphere and ≤ 5°".
- Chapters 10–14: map the handover to DR-1–DR-3; 11.1 as a full verification matrix (every
  requirement: method T/D/A/I, evidence, status); 12.4 every V1.3→V1.4 change; 14.2 concrete
  recommendations from the open-items register (draft 5.5) and the backlog.
- Appendices: what goes in and the exact source file.

## Hard rules
- Never invent ROS commands, package names, topics, paths, numbers or results. Not in repo or
  inputs → `[OPEN]` or `[CHECK]`.
- Handover documents contain OCR/typo errors and describe the ROS 1/ESP32 state: never copy
  commands from them without flagging.
- English, British spelling, short factual sentences as in the draft.
- Wherever something moves real hardware, name the safety rules: platform ≤ 0.1 m/s (resultant
  x/y), outermost arm point during rotation ≤ 0.1 m/s, Kinova ≥ 8 s per motion, one person only
  on the e-stop, two-person rule, Digital Twin first (VR-1), SR-2 approval before the first
  combined motion, the Kinova has no brakes.
- Do not move any robot, run hardware launch files or contact robot IPs. This is a writing task.
  Do not launch the simulation either; all evidence comes from files, commits and records.
- Do not modify anything in `docs/report/_goal/` (only delete it at the very end).

## Done when (in this order)
1. `python3 docs/report/_goal/check_outline.py docs/report/final_report_outline.md` prints
   `OUTLINE CHECK: PASS`.
2. Everything is committed on `report/final-outline`.
3. A last commit `chore(report): remove goal scaffolding` deletes `docs/report/_goal/`.
4. `git diff --name-only main...report/final-outline` lists only
   `docs/report/final_report_outline.md` and `docs/report/outline_sources.md`.
5. The branch is pushed (`git push -u origin report/final-outline`); no pull request is opened.
6. A final summary lists the [OPEN] count per owner and the top 5 risks for the 10 Dec deadline.
