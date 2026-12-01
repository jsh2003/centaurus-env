# Test records (verification, VR-1 / VR-2)

Test reports of the physical and simulated tests, owned by verification (Rico). Each test has a full
report (PDF, with procedure, logs and screenshot evidence) and a short Markdown summary. The editable
sources (Word) are in the team Drive, folder `Centaurus2 › Robot › 04_Software › Test RIdgeback Ros2`.

| Date | Test | Result | Files |
|---|---|---|---|
| 10–17 Nov 2026, concluded 18 Nov | **Test #4** – Ridgeback R100-0135 ROS 2 Jazzy migration verification (sub-tests 4.1–4.7) | **Concluded: Pass with observations** (Ethernet and Wi-Fi). 4.8 Kinova moved out to a separate Kinova test (arm owners) | [summary](2026-11-17_test4_ridgeback_ros2_summary.md), [full report V1.1](2026-11-17_test4_ridgeback_ros2_verification.pdf) |
| 19 Nov 2026 (record 30 Nov) | **SD6.3** – Simulation validation record (O-4), Digital Twin runs of `results/2026-11-19/` | **O-4 met**: VR-2 10/10 against Gazebo (max 1.53 cm, tool axis ≤ 0.49°), 30.3 min soak 39/39 tasks. VR-1 for the robot open: re-run on the robot's code with the real arm offset | [summary](2026-11-19_sd6.3_simulation_validation_summary.md), [record](2026-11-19_sd6.3_simulation_validation_record.pdf) |

Earlier tests (Spring 2026 team, ROS 1): Test #1 (Kinova) and Test #2 (Ridgeback) in the inherited
*Test and Verification Report* V0.1. Test #4 supersedes Test #2 for the base.

Tools used by these tests: [`scripts/lab/`](../../scripts/lab/README.md).
