# Test #4 – Ridgeback ROS 2 Jazzy Migration Verification: Summary

| Item | Value |
|---|---|
| Version | Summary of V1.1 – 18 Nov 2026 |
| Robot | Clearpath Ridgeback R100-0135, Ubuntu 24.04.5, ROS 2 Jazzy |
| Sessions | 10, 16 and 17 Nov 2026; concluded 18 Nov 2026 |
| Author | Manuel Rico (safety, verification and documentation) |
| Full report | [`2026-11-17_test4_ridgeback_ros2_verification.pdf`](2026-11-17_test4_ridgeback_ros2_verification.pdf) (V1.1: procedures, scripts, logs, 84 screenshots) |
| Tools | [`scripts/lab/`](../../scripts/lab/README.md); robot service [`config/r100-0135_wifi-powersave-off.service`](../../config/r100-0135_wifi-powersave-off.service) |

## Purpose

Check that the Ridgeback works under ROS 2 Jazzy after the migration and that the VM commands it directly, without the ROS 1–ROS 2 bridge, over Ethernet and over the new Wi-Fi router.

## Results

| Sub-test | Result | Key data |
|---|---|---|
| 4.1 Onboard system | Pass (13/14) | Namespace `/r100_0135`, Fast DDS, domain 0. ROS 1 disk backup unknown |
| 4.2 Network | Pass | 0 % loss over Ethernet and Wi-Fi; Wi-Fi VM → robot 4.7 ms after the fix |
| 4.3 ROS 2 communication | Pass | 56 robot topics seen from the VM, odometry 20 Hz, messages arrive both ways |
| 4.4 Sensors and odometry | Pass | LiDAR, IMU and odometry OK; no drift at rest. LiDAR distance vs tape still to measure |
| 4.5 Emergency stop | Pass | 4 chassis buttons; reset button needed after release |
| 4.6 Single motions | Pass with observation | Translations within 0.2 cm of the tape; 90° turns OK after the first jerky ones |
| 4.7 Reliability | Pass | Ethernet 10/10, Wi-Fi 10/10 |
| 4.8 Kinova regression | Moved out | Moved to a separate Kinova test (arm owners), Docker driver method |

**Overall: Test #4 is concluded – Pass with observations (18 Nov 2026).** All seven Ridgeback sub-tests pass. 4.8 was moved to a separate Kinova test because the Kinova is not yet on the team network; until it passes, the precondition for FR-1 (one computer sees both robots) is not verified.

## Key findings and actions

1. **Jerky motion over Wi-Fi – solved.** The robot's Wi-Fi card was in power-save mode, so commands arrived in bursts with gaps of about 0.2 s (ping 61 ms on average). A service on the robot now turns power save off at every boot. After a reboot: ping 4.7 ms and smooth motion.
2. **The wheel controller stops the wheels if no command arrives within 0.1 s.** At 10 Hz there is no margin. **Rule: every program that drives the base publishes at 20 Hz or more** (teleop, coordination software SD5.3, test scripts). This is also the most likely cause of the occasional jerks over Ethernet (not yet demonstrated).
3. **The robot itself allows up to 1.3 and 4.0 in velocity.** The 0.1 m/s limit (SR-3) depends only on our software, which must refuse faster commands with a reason.
4. **Command priority (twist_mux):** our `cmd_vel` has the lowest priority (1) and the PS4 joystick overrides it (10). The emergency and safety stops have the highest priority. Keep the joystick off during tests.
5. **Manual driving is ready:** command `ridgeback manual` in the VM (arrow keys, 0.05 m/s by default, double tap = continuous move for at most 5 s, Space = stop, `q` = quit). It refuses settings above the limits and passed six checks on the robot. Tool and install steps: `scripts/lab/`.

## Working set-up

| Item | Value |
|---|---|
| Router | MikroTik hAP, network 192.168.4.1/24, SSID `CENTAURUS-LAB` (5 GHz). Credentials in the team access inventory |
| Robot | Wi-Fi 192.168.4.2 (`ssh robot@192.168.4.2`); cable 192.168.131.1 |
| VM | Adapter 1 bridged on the laptop's Ethernet port, laptop cabled to the router; gets 192.168.4.196 automatically |
| Velocity input | `/r100_0135/cmd_vel`, TwistStamped, frame `base_link`. Never `platform/cmd_vel` |
| Before every move | Release stop → press reset → check `needs_reset` is False → command → press stop |
| Never | `do-release-upgrade` on the robot; `eps_kinova.launch.py`; the ESP32 switched on (same 192.168.4.x network) |

## Safety (Operation & Safety Guidelines)

Taped safety box, nobody inside; Ridgeback max 0.1 m/s; one person only on the emergency stop; two people when commands are entered; all stops checked before and after each session; joystick off. Kinova: at least 8 s per movement, no mechanical brakes (the arm drops if power is cut). Both robots never move together until the extended guidelines (SR-2) are approved.

## Follow-ups (do not block the conclusion)

| Item | Owner / date |
|---|---|
| Separate Kinova test (former 4.8) with the Docker driver method | Melanie Hof, Joshua Lartey |
| Use ≥ 20 Hz in the coordination software and in Test #5 | Software team |
| LiDAR distance vs tape (4.4); ROS 1 disk backup (4.1) | Verification |
| Router: fixed Wi-Fi channel 36–48 (channel 140 can drop for radar); confirm the school-network WAN with the tutors; new admin password | Network |
| Hard velocity limit in robot.yaml; own twist_mux input `centaurus/cmd_vel` (ADR-006) | Team decision |
| Update the Ridgeback procedure, SD3.4, T&V report and access inventory (repo interface document updated 18 Nov, PR #20) | Documentation |
| Proposal: Kinova wired to the Ridgeback, driver on the onboard computer (Kinova at 192.168.131.40); see ADR-008 (proposed, safety review SR-2 pending) | To decide with the tutors |
