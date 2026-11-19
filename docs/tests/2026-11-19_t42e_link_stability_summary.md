# T4.2.e – Link stability to both robots: Summary

| Item | Value |
|---|---|
| Version | Summary of V1.0 – 19 Nov 2026 (draft for team review) |
| WBS | T4.2.e "Test the stability of the connection to both robots" (SD4.2); read-only part of D4.4 (former Test 4.8) |
| Robots | Ridgeback R100-0135 (Ubuntu 24.04, ROS 2 Jazzy) and Kinova Gen3 on the Ridgeback network (ADR-008 Route B, tethered on its table) |
| Session | 19 Nov 2026, 30 min run 14:10–14:42 UTC; nothing moved |
| Author | Manuel Rico (safety, verification and documentation) |
| Full report | [`2026-11-19_t42e_link_stability.pdf`](2026-11-19_t42e_link_stability.pdf) (set-up, procedure, results, event analysis, findings, session log) |
| Tools | [`scripts/lab/link_stability.py`, `scripts/lab/ping_stats.py`](../../scripts/lab/README.md) |
| Word source | team Drive, `Centaurus2 › Robot › 04_Software › D4-ROS2 MIGRATION` |
| Raw data | `t42e_*` output folders and three ping logs; on the test laptop, to be added to the same Drive folder |

## Purpose

Check that the connection to both robots stays up for 30 min with nothing moving, and measure the gaps that the
SR-5 timeouts of our software would see: `arm.joint_state_timeout_s` (0.3 s, Kinova link) and
`task.operator_heartbeat_timeout_s` (0.5 s, workstation link), both "proposal" in `common.yaml`.

Set-up of this run (config A): the lab VM was bridged on the **laptop Wi-Fi**, so the path VM → robot had two
wireless hops. Test #4 used a laptop cabled to the router.

## Results

| Check | Result | Key data |
|---|---|---|
| Ping robot → Kinova (Ethernet) | Pass | 8654 sent, 0 % loss, RTT median 0.17 ms, max 0.47 ms (NFR-3 < 2 ms) |
| Arm joint states on the robot | Pass | 999 Hz, largest gap 13.6 ms, none > 0.1 s; 0.3 s timeout has a margin of about 20× |
| Arm controllers, Kortex errors | Pass | both `active`; no `BaseCyclic` / `Deactivating` during the run |
| Controller-manager overruns | Pass | 0.61 per second during the run, 1.84 before: the tool did not load the robot |
| Ping VM ↔ robot (Wi-Fi) | Pass with observation | 0 % loss both ways, median 4.3–4.4 ms; one reply 547 ms late |
| ROS 2 round trip, 10 Hz best effort | – | 2 of 17,993 probes lost (0.01 %), RTT median 6.5 ms, max 165 ms |
| Probe gaps VM → robot (operator heartbeat path) | **Not met** | one gap of 0.754 s (> 0.5 s); 3 gaps > 0.3 s |
| Odometry on the VM | Pass | 50 Hz, largest gap 0.751 s (< 1 s) |
| `platform/wifi_connected` | Pass | `true` throughout (published at 1 Hz) |

**Overall (proposal): Pass with observations, one criterion not met.** The Kinova link is stable. The Wi-Fi link
did not drop, but one stall of about 0.75 s at 14:21:57 UTC froze both directions; with
`task.operator_heartbeat_timeout_s: 0.5` it would have caused one false STOP in 30 min.

## Key findings and actions

1. **After a cold boot the workstation sees no robot topics.** On 19 Nov the Clearpath services started at
   11:20 UTC and the Wi-Fi only got 192.168.4.2 at 11:22. The VM then saw 0 `/r100_0135` topics although ping
   worked; after `sudo systemctl restart clearpath-robot` it saw 70. Likely cause: Fast DDS participants created
   before `wlp2s0` had an address never announce on it. **Rule until fixed: after any robot reboot, wait until
   `wlp2s0` has 192.168.4.2, then restart the Clearpath services and check the topic count from the workstation.**
2. **The Kinova dropped out of ROS 2.5 min after that boot**, while `clearpath-manipulators` still showed
   `active running`: `BaseCyclicClient::Refresh` timeouts from 11:20:19, hardware and both controllers
   deactivated at 11:22:46. After the service restart it was stable for at least 1 h 15 min. Cause not shown
   (candidate: the 1 kHz loop without real-time priority under boot load). **Check the controllers, not the
   unit** (`ros2 service call /r100_0135/manipulators/controller_manager/list_controllers
   controller_manager_msgs/srv/ListControllers`; the `ros2 control` CLI is not installed on the robot).
3. **The arm publishes joint states at about 1 kHz** on `/r100_0135/platform/joint_states` (sim: ~16 Hz). Any
   workstation subscriber (RViz) pulls about 3 Mbit/s over the Wi-Fi.
4. **`platform/wifi_connected` is published at 1 Hz**, so on its own it sees a Wi-Fi loss at least 1 s late; this
   supports the operator heartbeat chosen in ADR-008.
5. **The operator heartbeat timeout of 0.5 s is too tight for a laptop on Wi-Fi.** The SR-5 chain caps it at about
   0.85 s; one run is too little evidence to raise it. Measure again with the laptop on cable first.
6. Services `clearpath-discovery` (Fast DDS discovery server) and `clearpath-zenoh-router` run on the robot.

## Follow-ups

| Item | Owner |
|---|---|
| Decide `task.operator_heartbeat_timeout_s` (SR-5) after a second run | Hof |
| Second 30 min run with the laptop on cable and pings to the router 192.168.4.1 (T4.2.d step 5) | Rico, Hof |
| Fix the boot order (finding 1) and check with a cold boot | Hof |
| Real-time priority for the arm controller manager; repeat finding 2 with a cold boot (ADR-008 go / no-go) | Hof, Lartey |
| Lower the rate of the arm `joint_state_broadcaster` before RViz runs on the workstation | Hof, Lartey |
| Router: fixed channel 36–48, DHCP reservations, one MAC per VM, laptops wired (T4.2.d) | Hof, Rico |

## Safety

Nothing moved. Ridgeback on blocks, e-stop pressed, joystick off; Kinova powered and at rest on its table (mode
M1). The tool publishes only on `/centaurus_test/` topics, with a time limit, and refuses any other topic.
