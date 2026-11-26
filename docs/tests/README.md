# Test records (verification, VR-1 / VR-2)

Test reports of the physical and simulated tests, owned by verification (Rico). Each test has a full
report (PDF, with procedure, logs and screenshot evidence) and a short Markdown summary. The editable
sources (Word) are in the team Drive, folder `Centaurus2 › Robot › 04_Software › Test RIdgeback Ros2`.

| Date | Test | Result | Files |
|---|---|---|---|
| 10–17 Nov 2026, concluded 18 Nov | **Test #4** – Ridgeback R100-0135 ROS 2 Jazzy migration verification (sub-tests 4.1–4.7) | **Concluded: Pass with observations** (Ethernet and Wi-Fi). 4.8 Kinova moved out to a separate Kinova test (arm owners) | [summary](2026-11-17_test4_ridgeback_ros2_summary.md), [full report V1.1](2026-11-17_test4_ridgeback_ros2_verification.pdf) |
| 23 Nov 2026, concluded 24 Nov | **Test #6** – Common-environment check: both robots from the Ridgeback (SD4.4, FR-1, M4); arm on its table, base on the floor | **Pass with observations and deviations**: 7 arm goals and base moves sent from the onboard computer; 5 of 5 simultaneous trials reported by the test owner (outputs not saved); RViz part (6.6) passed 26 Nov with the RViz shadow of PR #56; 7 confirmations pending | [summary](2026-11-23_test6_common_environment_summary.md), [full report V1.0](2026-11-23_test6_common_environment_check.pdf) |

Earlier tests (Spring 2026 team, ROS 1): Test #1 (Kinova) and Test #2 (Ridgeback) in the inherited
*Test and Verification Report* V0.1. Test #4 supersedes Test #2 for the base.

Tools used by these tests: [`scripts/lab/`](../../scripts/lab/README.md).
