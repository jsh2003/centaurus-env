# Digital Twin runs of 19 Nov 2026 (work branch `josh-work-2026-11-19`)

Sim: `ros2 launch centaurus_bringup centaurus_sim.launch.py` (headless, warehouse world, move_group).
VR-2 is measured against the Gazebo pose (`/centaurus/sim/ground_truth`), never odometry. Each folder has the
CSV and the Markdown summary written by `centaurus_tests.report.ScenarioReport`; the console logs are not committed.

| Folder | Code state | Result |
|---|---|---|
| `test_arm_poses/` | after WP6 | 10/10, every path collision-checked, 5 s request refused |
| `test_base_goals/` | after WP6 | 10/10 (3 goals per trial) |
| `test_task_run1/` | after WP6 | 10/10, max 1.6 cm |
| `test_task/` | final (after D-29 … D-31) | **10/10, max 1.5 cm, tool axis ≤ 0.49°** |
| `test_cancel/` | after WP6 | 10/10, both stopped 0.12–0.24 s after the cancel, STOP + reset |
| `test_parallel_run1/` | after WP6 | 5/5 (summary line still used the VR-2 rule: "VR-2 met: no" only because < 10 trials) |
| `test_parallel/` | after the report fix | 5/5, FR-1 met |
| `moveit_gate_run2_8rolls/` | 8 roll angles | 39/40 → finding D-29 (a first run stopped on a service timeout, no file) |
| `moveit_gate/` | with the fallback grid | 40/40 |
| `test_soak_run1/` | after D-29 | **failed** after 7.4 min: task 6 refused a half turn (→ D-30), then the base stopped on a late ArmStatus (→ D-31) |
| `test_soak/` | final | **30.3 min, 39/39 tasks, no crash, memory flat** (NFR-2 met) |
| `sysid/` | after WP6 | S1, S2 in the sim: gain 1.0, τ 0.01–0.07 s, dead time 0.06–0.10 s (raw and EKF odometry) |
