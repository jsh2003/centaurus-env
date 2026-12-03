# Requirement verification, real, 2026-12-03_1004

- Commit: repo fbc289a, robot fbc289a, laptop fbc289a
- Roles (SR-1): operator melanie, safety person manuel, checker jean

| Requirement | Stage | Result | Evidence |
|---|---|---|---|
| FR-2 | preflight | PASS | same commit, links and nodes ready, arm in transport |
| FR-3 | fr3_unreachable | PASS | 10/10 refused without motion |
| FR-5 | fr7_tasks | PASS | 10/10 tasks completed in order (arrival checked by arm_interface, FR-5); TaskStatus gap while moving on the laptop 0.66 s |
| FR-5 | sr6_interlock | PASS | MoveBase refused: arm not in transport posture (SR-6); base moved 0.0 cm; arm back to transport: True  |
| FR-7 | fr7_tasks | PASS | 10/10 tasks completed in order (arrival checked by arm_interface, FR-5); TaskStatus gap while moving on the laptop 0.66 s |
| FR-8 | fr8_status_rate | PASS | 2.00 Hz, longest gap 0.91 s (IDLE) |
| FR-8 | fr8_cancel | PASS | 10/10 trials passed; longest TaskStatus gap while moving 0.507 s (published on the robot, FR-8) |
| NFR-2 | nfr2_soak | PASS | NFR-2 met: True; pings {'kinova_lost': 0, 'kinova_sent': 9018, 'robot_lost': 0, 'robot_sent': 9110}; longest operator heartbeat gap 0.375 s (timeout 0.5 s) |
| NFR-3 | nfr2_soak | PASS | NFR-2 met: True; pings {'kinova_lost': 0, 'kinova_sent': 9018, 'robot_lost': 0, 'robot_sent': 9110}; longest operator heartbeat gap 0.375 s (timeout 0.5 s) |
| SR-1 | preflight | PASS | same commit, links and nodes ready, arm in transport |
| SR-1 | estop_end | PASS | e-stop latched and released with reset |
| SR-3 | sr3_refusal | PASS | 10/10 refused; limits {'base.max_linear_speed_mps': 0.1, 'base.max_angular_speed_radps': 0.089, 'arm.min_move_duration_s': 8.0} |
| SR-3 | sr3_webapp | PASS | Web App limits: Cartesian linear speed set to 0.1m/s; Cartesian angular 20deg/s, joint speed 50deg/s, unchanged; Cartesian waypoint trajectory joint accelarations empty in the Web App ("must be a valid number"), not changed; link after the driver restart 0% packet loss |
| SR-4 | fr8_cancel | PASS | 10/10 trials passed; longest TaskStatus gap while moving 0.507 s (published on the robot, FR-8) |
| SR-4 | estop_end | PASS | e-stop latched and released with reset |
| SR-5 | sr5_r7a | FAIL | 7/10 pass; stop 0.943-1.091 s |
| SR-5 | sr5_r7b | PASS | 9/10 pass; stop 0.797-1.001 s |
| SR-5 | sr5_r7c | PASS | 8/10 pass; stop 0.834-1.037 s |
| SR-5 | sr5_r7d | PASS | 10/10 pass; stop 0.386-0.499 s |
| SR-6 | sr6_interlock | PASS | MoveBase refused: arm not in transport posture (SR-6); base moved 0.0 cm; arm back to transport: True  |

## Not verifiable by this script

- **FR-1**: Mounted, SR-6 forbids arm and base moving together; evidence is Test #6 (side by side, 5/5) and the FR-1 individual trials of 26 Nov.
- **FR-6**: Should: path check off on R100-0135 (park is a contact pose in the model); the session guard checks the joint path with the Gen3 model instead.
- **SR-2**: Extended safety guidelines approved by the technical supervisors (signature).
- **MR-1..MR-6**: Mechanical analyses and inspections (Gielen): documents.
- **NFR-1**: Set-up from the guide by a team member who did not write it, on two computers.
- **DR-1..DR-3**: Guides reviewed by a non-author, repository handover, handover package.
- **VR-1**: Digital Twin run of the same commit before the robot: run this script with --target sim first and keep its summary.
- **VR-2**: End effector in a 10 cm sphere, 8/10, measured on the floor: needs SR-2 and the MR-3 tipping analysis first; not measurable on blocks.

Details per trial: /home/eps/centaurus-session-logs/verify_real_2026-12-03_1004/summary.json
