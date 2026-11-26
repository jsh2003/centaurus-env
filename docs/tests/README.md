# Test records (verification, VR-1 / VR-2)

Test reports of the physical and simulated tests, owned by verification (Rico). Each test has a full
report (PDF, with procedure, logs and screenshot evidence) and a short Markdown summary. The editable
sources (Word) are in the team Drive, folder `Centaurus2 › Robot › 04_Software › Test RIdgeback Ros2`.

| Date | Test | Result | Files |
|---|---|---|---|
| 10–17 Nov 2026, concluded 18 Nov | **Test #4** – Ridgeback R100-0135 ROS 2 Jazzy migration verification (sub-tests 4.1–4.7) | **Concluded: Pass with observations** (Ethernet and Wi-Fi). 4.8 Kinova moved out to a separate Kinova test (arm owners) | [summary](2026-11-17_test4_ridgeback_ros2_summary.md), [full report V1.1](2026-11-17_test4_ridgeback_ros2_verification.pdf) |
| 26 Nov 2026 | **FR-1 individual commands on the mounted robot** – onboard computer commands the mounted Kinova (home ↔ transport) and the base (±0.30 m goal), robot on blocks | **Pass with observations**: 5 of 5 trials, 15 goals SUCCEEDED, no node crash (1 h 16 min); one-robot-at-a-time, does not replace the simultaneous trials of Test #6 6.5. Findings: arm success without position check (FR-5), Kinova 'Joint Fault' after a Ridgeback e-stop during an arm move | [summary](2026-11-26_fr1_mounted_individual_trials_summary.md), [full report](2026-11-26_fr1_mounted_individual_trials.pdf), [command log](2026-11-26_fr1_mounted_individual_trials_robot.log) |

Earlier tests (Spring 2026 team, ROS 1): Test #1 (Kinova) and Test #2 (Ridgeback) in the inherited
*Test and Verification Report* V0.1. Test #4 supersedes Test #2 for the base.

Tools used by these tests: [`scripts/lab/`](../../scripts/lab/README.md).
