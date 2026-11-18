# ADR-008 — Start the mounted Kinova through the Clearpath configuration (Route B)

- **Status:** proposed (17 Nov 2026, Hof). Needs the review of the arm owner (Lartey) and a safety
  review (Rico, SR-2) before it is accepted. Nothing in this plan is verified on R100-0135 yet.
- **Requirements:** FR-1 (one RViz, one workstation), FR-2 (same code, one launch parameter),
  FR-6 (collision-aware arm planning), FR-8 / SR-5 (stop within 1 s, connection loss), SR-6,
  VR-1 (same settings in the Digital Twin first), NFR-2.
- **Evidence:** Clearpath packages on the VM (`clearpath_config` 2.9.6,
  `clearpath_manipulators_description`, read 17 Nov); sim checks `docs/2026-11-12_sim_checks.md`;
  standalone real arm `docs/2026-11-13_kinova-docker-real-arm.md`;
  `docs/Ridgeback_R100-0135_ROS2_Interface.md`; network design "CENTAURUS – Network Architecture
  (SD4.2)" (Hof, 17 Nov).
- **Also driven by:** NFR-3 (round trip to the arm below 2 ms, so the arm is always on a cable to
  the machine that runs its driver).

## Context

The mounted arm can be started in two ways:

- **Route A — Kortex only.** `kortex_bringup/gen3.launch.py ... use_internal_bus_gripper_comm:=false`
  as on 13 Nov, on a separate computer. Names without prefix or namespace (`joint_1` …,
  `/joint_trajectory_controller/...`, `/joint_states`). Verified on the standalone arm.
- **Route B — Clearpath configuration.** A `manipulators:` section in `robot.yaml` on R100-0135; the
  Clearpath generator adds the arm to the robot URDF and the robot bringup starts the Kortex driver
  on the Ridgeback PC. This is how the Digital Twin already starts the arm (`arm_0_` prefix,
  namespace `/r100_0000/`).

What the installed Clearpath packages show (VM, not the robot):

| Item | Clearpath default | Our arm today |
|---|---|---|
| Model | `kinova_gen3_7dof` supported | Gen3 7-DOF |
| Arm IP / port | `192.168.131.40` / `10000` (overridable with `ip:` / `port:`) | `192.168.1.10` |
| Gripper bus flag | `use_internal_bus_gripper_comm:=false` fixed in the URDF macro | mandatory `false` (13 Nov) |
| Names (expected, as in sim) | `/<ns>/arm_0_joint_trajectory_controller/follow_joint_trajectory`, `arm_0_joint_1..7`, joint states on `/<ns>/platform/joint_states` | — |
| Mount key | **`parent`** (default `default_mount`); `parent_link` is not read (`clearpath_config` 2.9.6 `Accessory.from_dict`) | our sim `robot.yaml` writes `parent_link: top_link`, which is ignored — this is why the sim model uses `default_mount` (CLAUDE.md §8) |
| Other keys | `ip`, `port`, `vision` per arm; `manipulators.moveit.enable` (default false) | — |

The robot runs Clearpath robot package 2.9.8 (`/etc/clearpath/robot.yaml`); the key names above
were read from 2.9.6 on the VM and must be re-checked on the robot in step 2.

## Decision (proposed)

Start the mounted arm through the Clearpath configuration on R100-0135 (Route B). Route A stays the
bench setup (`mount:=unattached`) and the fallback (see "Go / no-go").

### Deployment

| Where | What runs |
|---|---|
| Kinova (own controller), `192.168.131.40` | joint control; Ethernet to the Ridgeback's Netgear switch (robot network `192.168.131.0/24`), never Wi-Fi (NFR-3) |
| Ridgeback PC (i3-9100TE, 4 cores, 15 GiB; Ubuntu 24.04, Jazzy), `br0 192.168.131.1`, `wlp2s0 192.168.4.2` | Clearpath bringup (base + Kortex driver), `base_interface`, `arm_interface`, `task_server` |
| Team laptop, lab network `192.168.4.0/24` via the lab router `192.168.4.1` | operator only: `ExecuteTask` goals, cancel, `/centaurus/reset`, RViz |

The lab router does not route between the two subnets: the laptop never reaches the arm directly.
For the Kortex Web App or maintenance, plug the laptop into the Ridgeback's Ethernet port.
Robot sessions use `ROS_DOMAIN_ID=0` (as on the robot); simulations use a personal domain ID so the
two never mix.

Over Wi-Fi only: `ExecuteTask` goal / feedback / result, cancel, reset, `TaskStatus` (2 Hz) and,
for RViz, TF, joint states and the robot description. The arm control loop (1 kHz) and the cancel
path from `task_server` to both motion layers stay on the robot.

### What changes in the software

| Area | Change |
|---|---|
| `centaurus_interfaces`, nodes, seams, state machine | **none** |
| `config/real.yaml` | arm entries mirror `sim.yaml` with namespace `r100_0135`; stay `''` / `joint_prefix_verified: false` until verified on the robot (step 4) |
| `centaurus.launch.py` | `target:=real mount:=attached` starts only our three nodes (the arm driver belongs to the robot bringup); `mount:=unattached` = standalone Kortex arm on the bench |
| Deployment | our packages are built on the Ridgeback PC from a tagged commit (the same commit that passed in the sim, VR-1); started by a human, never from CI |
| Connection loss (SR-5) | **new need**, see below |
| Geometry | the mount lives in `robot.yaml` (URDF) and in `common.yaml` (`splitter.*`); a check must keep them equal |

### Consequence: connection loss must be detected differently (SR-5)

With all nodes on the Ridgeback PC, the `task_server` → `base_interface` heartbeat never crosses
Wi-Fi, so it does not notice that the operator laptop is gone. Options, to decide in step 1:

1. `platform/wifi_connected` (exists on R100-0135, behaviour not checked) as watchdog input.
2. An operator heartbeat from the laptop, watched by `task_server` (interface addition: PR reviewed by
   all owners).

Either way: losing the operator link stops the base within 1 s and starts no new arm motion.

**Comparison (Hof, 18 Nov; proposal, to discuss with Lartey):**

| | 1. `platform/wifi_connected` | 2. Operator heartbeat |
|---|---|---|
| What it measures | the Ridgeback's Wi-Fi association with the access point (robot ↔ router) | messages from the operator laptop actually arriving on the robot (laptop → Wi-Fi → router → DDS → robot) |
| Laptop crashes, laptop Wi-Fi drops, router ↔ laptop lost, DDS discovery fails | **not detected** (stays true) | detected |
| Interface change | none (`base.wifi_topic` is already in `real.yaml`) | new topic name in `common.yaml` (proposal `/centaurus/operator_heartbeat`), existing `Heartbeat` message type; PR reviewed by all owners |
| Digital Twin / L2 tests (VR-1, FR-2) | not available in sim (`wifi_topic: ''`) | same in sim and on the robot; test double possible |
| Behaviour known | no: rate, switching time and late appearance after bringup not checked | defined by us (rate, QoS best effort, timeout) |
| Clock dependency | none | none: `task_server` measures the age with its own receive time, like `ArmStatus` / `BaseStatus` |
| Operational cost | none | a small operator node must run on the laptop; without it nothing moves (fail-safe) |
| Main risk | silent miss of a lost operator link | false stops on Wi-Fi jitter if the timeout is too tight |

**Proposal:** option 2 as the primary SR-5 input; option 1 at most as an additional signal once its
behaviour was checked on R100-0135, never as the only one.

- `task_server` watches the operator heartbeat; loss → `SAFETY_STOP` → `STOP`, both robots
  cancelled, manual reset (SR-4). No task is accepted while it is missing.
- `base_interface` keeps its own watchdog on the `task_server` heartbeat, so the base also stops if
  `task_server` itself fails.
- Code impact: one field in `SafetyInputs` (operator heartbeat age), one rule in
  `SafetySupervisor._link_problems`, one parameter (operator heartbeat timeout), an operator node
  for the laptop, a test double.
- Timeout: detection plus cancel must stay below 1 s (SR-5). Starting value about 0.5 s at 10 Hz
  (about 5 missed messages); fixed only after the Wi-Fi round trip and loss measurement of step 4
  (T4.2.e).

## Plan

Owners follow CLAUDE.md §3. Every hardware step happens in the lab under `docs/SAFETY.md`, with a
human starting every motion. The VM never reaches the lab network.

| # | Step | Owner | Done when | Target date |
|---|---|---|---|---|
| 1 | **Decide.** Review this ADR; choose the SR-5 connection-loss option; Rico checks the safety impact (power, stop concept OPEN-3) | Hof, Lartey, Rico | ADR-008 accepted | 19 Nov |
| 2 | **Prepare offline (VM).** Draft the R100-0135 `robot.yaml` change (`/etc/clearpath/robot.yaml`): `manipulators:` (`model: kinova_gen3_7dof`, `parent` — not `parent_link` —, `xyz` / `rpy` from Jean's assembly (Assem39), `ip: 192.168.131.40`, `port: 10000`, `vision: false`, no gripper, `moveit.enable: false`) **and** the ADR-006 twist_mux input `centaurus/cmd_vel` in the same change. Run the generator on a scratch copy only (never on the shared `~/clearpath`) and record the generated arm names and controllers | Hof, Lartey | expected names listed in this ADR; draft reviewed | 21 Nov |
| 3 | **Geometry.** Settle `top_link` vs `default_mount` (0.28 m) and the arm position on the plate; same values in `robot.yaml` and `common.yaml`; consistency test (TF vs YAML) in `centaurus_tests` | Gielen, Lartey | test green in the sim | 24 Nov |
| 4 | **Network.** Supervisor approval (Louge, Benoussaad) for the Kinova IP change `192.168.1.10` → `192.168.131.40`; change it once in the Kortex Web App and update every script and document in the same step; free port on the Netgear switch identified; `ping` from the Ridgeback PC added to the session checklist; laptop ↔ Ridgeback over Wi-Fi: `ros2 topic list --no-daemon` shows `/r100_0135`, round trip recorded (T4.2.e); chrony between Ridgeback and laptop | Hof | arm reachable from the Ridgeback PC; ROS discovery over Wi-Fi works | 24 Nov |
| 5 | **Backup.** Commit the current R100-0135 configuration (`robot.yaml`, generated files) before any change, so the 9 Nov state can be restored | Hof | backup tag exists | before step 6 |
| 6 | **First start, tethered (see below): arm on the table, platform on blocks.** Apply the change, regenerate, restart the services. Re-check the base (9 Nov interface list). Then verify the arm: `ros2 action list`, `ros2 topic echo <joint_states> --field name`, `ros2 control list_controllers` (one or two controller managers?), CPU load and controller-manager overruns on the Ridgeback PC | Hof, Lartey | `real.yaml` filled, `joint_prefix_verified: true`; findings in a dated `docs/` record | 26 Nov |
| 7 | **Arm through the new route, still tethered.** Test #1 Zero / Retract ≥ 10× (VR-2); `arm_interface` refuses a 5 s move (SR-3); cancel stops the arm | Lartey | pass rate ≥ 80 % | 27 Nov |
| 8 | **Go / no-go** (below) | Team | decision recorded here | 27 Nov |
| 9 | **Mounted, platform lifted.** SR-6 interlock; connection-loss test (laptop Wi-Fi off → base stops ≤ 1 s, no new arm move); cancel stops both ≤ 1 s | Hof, Rico | lifted-platform test passed | 1 Dec |
| 10 | **Mounted, on the floor.** Same scenario scripts as in the sim (`target:=real`); acceptance 8 / 10 within 10 cm, measured externally | Team | M8 | 4 Dec |

## Tethered test setup (steps 6–7, before the mounting plate exists)

Route B is tested before the plate is fitted: the arm stays fixed to its table and is connected to
the Netgear switch of the Ridgeback PC by a long Ethernet cable (robot network, after the IP change
of step 4; not to the lab router, which does not route to `192.168.131.0/24`). This tests the software path (Clearpath config,
generator, Kortex driver on the Ridgeback PC, names, controllers, CPU load) without the mechanical
integration.

| Rule | Reason |
|---|---|
| The base **does not drive** while the cable is connected: platform on blocks, wheels free, no base commands (no `target:=real` task, no `base_interface` goals) | the cable tethers both robots; a driving base would pull the cable or the arm |
| Only joint-space arm moves (named poses, Test #1); no `ExecuteTask` | the URDF places the arm on the platform, but it stands on the table, so TF, the splitter and any MoveIt collision check describe a pose that does not exist |
| `robot.yaml` `xyz` / `rpy` of the arm are placeholders in this setup and are marked as such; they are replaced in step 3 before any mounted test | avoids carrying table-setup geometry into the mounted system |
| The arm keeps its own power supply on the table | the Ridgeback power path (OPEN-3) is not part of this test |
| Zone Z1 around the arm (mode M1); the Ridgeback is powered but stationary on blocks | SAFETY.md: M3 (both robots moving) is not approved; Rico confirms that this setup counts as M1 before the session |
| Cable routed on the floor and taped, away from the arm's reach | trip and snag hazard |

## Go / no-go (27 Nov)

Route B continues to M8 only if steps 6 and 7 passed: base unchanged after the regeneration, arm
names verified, Test #1 ≥ 80 %, no controller-manager overruns that affect the base. Otherwise:
restore the backup of step 5 and use Route A for M8; Route B goes to the handover as a
recommendation for the next team.

## Risks

| Risk | Effect | Mitigation |
|---|---|---|
| Regeneration breaks the migrated base | base tests from 9 Nov fail | backup (step 5), re-check before any arm step |
| Arm and base share one controller manager | a Kortex overrun or crash disturbs base control; an arm restart restarts the platform | check in step 6; go / no-go criterion |
| CPU load on the Ridgeback PC | 1 kHz loop overruns | measure in step 6 |
| Arm powered from the Ridgeback | power loss or e-stop drops the arm (no brakes) | Rico / Gielen in OPEN-3 before step 9 |
| Two copies of the mount geometry | splitter and URDF disagree | consistency test (step 3) |
| Time | plate in week 47, M8 on 4 Dec | go / no-go on 27 Nov, Route A ready as fallback |
| Clocks of laptop and Ridgeback differ (the Ridgeback stood at 2023 until 3 Nov) | stamp-based checks across machines (status age, `status_timeout_s` = 1 s) trip or never trip | chrony (step 4); keep the motion nodes on one machine; check `chronyc tracking` per session |
| Kinova IP change not approved | Route B cannot start | step 4 approval before step 6; Route A unchanged meanwhile |

## Alternatives considered

1. **Route A (Kortex only)** — verified on 13 Nov and independent of the Ridgeback configuration,
   but two TF trees (extra static transform for FR-1), a startup that differs from the Digital Twin
   (weaker VR-1), manual work for MoveIt collisions (FR-6) and an x86 machine needed for the driver
   (Rosetta overruns). Kept as bench setup and fallback.
2. **Route B with our nodes on the laptop** — rejected: FollowJointTrajectory goals and cancels
   would cross Wi-Fi; after a Wi-Fi loss a running arm move could not be cancelled.

## Open points

- SR-5 connection-loss input (step 1): proposal option 2, operator heartbeat (see comparison above).
- Ethernet for the arm: the Ridgeback PC has a Netgear switch on the robot network (presumably on
  `enp1s0`, part of `br0`; SD4.2). Still to check: which devices hang on it (LiDAR?) and a free port.
- Supervisor approval of the Kinova IP change (step 4).
- With Clearpath support / on the robot: confirm that the `manipulators` entry starts the Kortex
  driver on the robot computer, and that 2.9.8 reads `parent` like 2.9.6.
- Real joint-states rate and controller names under Clearpath (step 6).
- Stop concept and arm power for the mounted system (SAFETY.md OPEN-3).
- `docs/SAFETY.md` and CLAUDE.md §4 must be updated once this ADR is accepted.
