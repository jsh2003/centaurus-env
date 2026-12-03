# Test records (verification, VR-1 / VR-2)

Test reports of the physical and simulated tests, owned by verification (Rico). Each test has a full
report (PDF, with procedure, logs and screenshot evidence) and a short Markdown summary. The editable
sources (Word) are in the team Drive, folder `Centaurus2 › Robot › 04_Software › Test RIdgeback Ros2`.

| Date | Test | Result | Files |
|---|---|---|---|
| 10–17 Nov 2026, concluded 18 Nov | **Test #4** – Ridgeback R100-0135 ROS 2 Jazzy migration verification (sub-tests 4.1–4.7) | **Concluded: Pass with observations** (Ethernet and Wi-Fi). 4.8 Kinova moved out to a separate Kinova test (arm owners) | [summary](2026-11-17_test4_ridgeback_ros2_summary.md), [full report V1.1](2026-11-17_test4_ridgeback_ros2_verification.pdf) |
| 23 Nov 2026, concluded 24 Nov | **Test #6** – Common-environment check: both robots from the Ridgeback (SD4.4, FR-1, M4); arm on its table, base on the floor | **Pass with observations and deviations**: 7 arm goals and base moves sent from the onboard computer; 5 of 5 simultaneous trials reported by the test owner (outputs not saved); RViz part (6.6) passed 26 Nov with the RViz shadow of PR #56; 7 confirmations pending | [summary](2026-11-23_test6_common_environment_summary.md), [full report V1.0](2026-11-23_test6_common_environment_check.pdf) |
| 26 Nov 2026 | **FR-1 individual commands on the mounted robot** – onboard computer commands the mounted Kinova (home ↔ transport) and the base (±0.30 m goal), robot on blocks | **Pass with observations**: 5 of 5 trials, 15 goals SUCCEEDED, no node crash (1 h 16 min); one-robot-at-a-time, does not replace the simultaneous trials of Test #6 6.5. Findings: arm success without position check (FR-5), Kinova 'Joint Fault' after a Ridgeback e-stop during an arm move | [summary](2026-11-26_fr1_mounted_individual_trials_summary.md), [full report](2026-11-26_fr1_mounted_individual_trials.pdf), [command log](2026-11-26_fr1_mounted_individual_trials_robot.log) |
| 1 Dec 2026 | **Mounted robot on blocks: start-up, T2–T5, first rest-pose run** – onboard computer commands the mounted Kinova and the base; park steps of option A (#64) on the real arm | **Pass with observations, T5 failed**: T2 (SR-6), T3, T4 passed; rest pose transport ↔ pre-park 6 of 6 steps arrived; T5 stopped by a Kinova fault near home (twice in the day, cause open); F1 seen again; full task not run | [summary](2026-12-01_mounted_on_blocks_session_summary.md) |
| 3 Dec 2026 | **One-run requirement verification on R100-0135** – `centaurus.sh verify robot` at `fbc289a` (same commit as the Digital Twin run of 2 Dec, VR-1); robot **on the floor**, not on blocks (deviation) | **Pass except SR-5**: FR-2, FR-3, FR-5, FR-7, FR-8, SR-1, SR-3, SR-4, SR-6, NFR-2, NFR-3 met; SR-5 R7a (laptop link cut) 7 of 10 stops within 1 s, R7b–R7d passed; 45/45 tasks in the 30 min soak, 0 pings lost | [summary](2026-12-03_requirements_verification_robot_summary.md), [script report and data](2026-12-03_requirements_verification_robot/) |
| 19 Nov 2026 (record 30 Nov) | **SD6.3** – Simulation validation record (O-4), Digital Twin runs of `results/2026-11-19/` | **O-4 met**: VR-2 10/10 against Gazebo (max 1.53 cm, tool axis ≤ 0.49°), 30.3 min soak 39/39 tasks. VR-1 for the robot open: re-run on the robot's code with the real arm offset | [summary](2026-11-19_sd6.3_simulation_validation_summary.md), [record](2026-11-19_sd6.3_simulation_validation_record.pdf) |

Earlier tests (Spring 2026 team, ROS 1): Test #1 (Kinova) and Test #2 (Ridgeback) in the inherited
*Test and Verification Report* V0.1. Test #4 supersedes Test #2 for the base.

Tools used by these tests: [`scripts/lab/`](../../scripts/lab/README.md).
