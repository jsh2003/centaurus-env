# Digital Twin run on main `47ce735`, 1 Dec 2026 (VR-1 before the lab session)

Step 0 of `docs/2026-12-01_lab_procedure_requirements_closure.md`. Run on the cloud VM with the session script
(`scripts/session/centaurus.sh`, sim domain 11, headless Gazebo), 20:55–21:43 UTC.

- **Code:** main `47ce735`. No change under `packages/` since `038c02d`, the commit deployed on R100-0135, so the
  Digital Twin ran the same coordination software as the robot (FR-2, VR-1).
- **Commands:** `setup sim`, `start sim`, `run sim prepare`, `run sim test cancel 10`, `run sim test task 10`,
  `run sim test soak 1`, `stop sim` (no process left behind).
- **Measurement:** against the Gazebo pose (`/centaurus/sim/ground_truth`).

| Scenario | Requirement | Result | Key figures |
|---|---|---|---|
| `test_cancel` | FR-8, SR-4 | **10/10** | Both robots stopped 0.07–0.19 s after the cancel (limit 1 s), standing still after 1 s; `STOP` with reset required, new goal refused, reset → `IDLE` |
| `test_task` | VR-2, FR-3, FR-7 | **10/10** | Largest end-effector error 1.35 cm (limit 10 cm), tool axis at most 0.37° off (limit 5°); every task `ARM_TRANSPORT > BASE_MOVE > ARM_REACH`; 26.0–30.7 s per task |
| `test_soak` | NFR-2 | **40/40 in 30.0 min** | Same PIDs throughout, no task stuck; largest error 1.09 cm; memory of arm / base / task node 99.5 / 82.5 / 83.3 → 99.6 / 82.5 / 83.4 MB |

Compared with 19 Nov (`results/2026-11-19/`, code `929b5ed` / `3e77a62`): same pass rates on the current code,
which includes the rotation limit 0.089 rad/s and the reset service (#53, #57). It closes deviation 1 of the SD6.3
record for the Digital Twin side. Deviation 2 stays: the sim arm is still on the platform centre (D-14), the real
arm 0.215 m forward.

Open: the robot half of VR-1 is the lab session itself (R1–R9 of the procedure).
