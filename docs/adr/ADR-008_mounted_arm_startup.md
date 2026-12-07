# ADR-008 — Start the mounted Kinova through the Clearpath configuration (Route B)

- **Status:** **accepted with conditions (19 Nov 2026).** Proposed 17 Nov 2026 (Hof). Arm-owner
  review done (18 Nov 2026, Lartey): agreed with the changes in "Arm-owner review" below; SR-5 input
  decided (operator heartbeat, Hof and Lartey). Safety review done (19 Nov 2026, Rico): accepted with
  conditions S1–S10, which gate steps 6, 9 and 10 ("Safety review" below). Nothing in this plan is
  verified on R100-0135 yet.
- **Requirements:** FR-1 (one RViz, one workstation), FR-2 (same code, one launch parameter),
  FR-6 (collision-aware arm planning), FR-8 / SR-5 (stop within 1 s, connection loss), SR-6,
  VR-1 (same settings in the Digital Twin first), NFR-2.
- **Evidence:** Clearpath packages on the VM (`clearpath_config` 2.9.6,
  `clearpath_manipulators_description`, read 17 Nov); sim checks `docs/2026-11-12_sim_checks.md`;
  standalone real arm `docs/2026-11-13_kinova-docker-real-arm.md`;
  `docs/Ridgeback_R100-0135_ROS2_Interface.md`; network design "CENTAURUS – Network Architecture
  (SD4.2)" (Hof, 17 Nov).
- **Also driven by:** the network design SD4.2 (round trip to the arm below 2 ms, so the arm is always
  on a cable to the machine that runs its driver) and NFR-3 of Specification V1.4 (one router-based
  network). The 2 ms figure is a design value of SD4.2, not a requirement of V1.4.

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
| Gripper bus flag | `use_internal_bus_gripper_comm` defaults to `false` in the URDF macro; the description generator sets it to `true` as soon as a gripper is configured (`clearpath_generator_common/description/manipulators.py`) | mandatory `false` (13 Nov) → configure **no gripper** |
| Controller manager (robot only) | a **separate** `ros2_control_node` for the arm in namespace `<ns>/manipulators`, 1 kHz (`clearpath_manipulators/control.launch.py`; `ManipulatorParam.Control` writes `control.yaml` for `<ns>/manipulators`). The sim instead runs all controllers in one Gazebo controller manager | — |
| Names (expected, **not** as in sim) | action `/<ns>/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`; joints `arm_0_joint_1..7`; joint states remapped to `/<ns>/platform/joint_states`, so the platform and the arm broadcaster publish on the same topic (two publishers, each with a subset of joints) | — |
| Joint limits (used by `arm_interface` via `arm.robot_description_topic` since 18 Nov) | Clearpath macro: joint 2 ±2.41, **joint 4 ±2.66**, joint 6 ±2.23 rad, others continuous (same as the sim URDF) | Route A (`kortex_description` `gen3_macro.xacro`) has joint 4 ±2.57; the real arm stood at −2.6514 rad (13 Nov), inside the Route B limit |
| Mount key | **`parent`** (default `default_mount`); `parent_link` is not read (`clearpath_config` 2.9.6 `Accessory.from_dict`) | our sim `robot.yaml` writes `parent_link: top_link`, which is ignored — this is why the sim model uses `default_mount` (CLAUDE.md §8) |
| Other keys | `ip`, `port`, `vision` per arm; `manipulators.moveit.enable` (default false). A custom `ip` is kept (checked 18 Nov with `clearpath_config` 2.9.6: `ip: 192.168.1.10` → `robot_ip: 192.168.1.10` in the URDF); without `ip` the arm gets `192.168.131.40` | — |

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

**Decision (18 Nov, Hof and Lartey):** option 2 as the primary SR-5 input; option 1 at most as an
additional signal once its behaviour was checked on R100-0135, never as the only one. The interface
addition (topic name in `common.yaml`) still needs the PR reviewed by all owners.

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

**Kinova link loss (added in the arm-owner review).** Specification V1.4 SR-5 also names the link
between the onboard computer and the Kinova. Today nobody notices it: `arm_interface` publishes
`ArmStatus` from its own timer, so a dead Kortex driver or cable leaves `ArmStatus` arriving with
old joint data. Proposal, no interface change:

- `arm_interface` publishes `ArmStatus` only while its last complete arm joint state is not older than
  `arm.joint_state_timeout_s` (proposal 0.3 s; `centaurus_arm.core.link_check`; the real joint-state
  rate is measured in step 6). While it is older, `ArmStatus` stays silent and new `MoveArm` goals
  are refused with the reason.
- Both consumers already treat a silent `ArmStatus` as a lost link: `base_interface` counts a stale
  `ArmStatus` as "not in transport posture" and stops (SR-6 interlock), `task_server` goes to `STOP`
  (`SafetySupervisor._link_problems`), so both robots are cancelled and a manual reset is needed.
- Timing: the base must stop within 1 s. With the 1 s `status_timeout_s` the chain is 0.3 + 1.0 s, so
  `base_interface` needs its own, shorter `ArmStatus` age limit (`base.arm_status_timeout_s`, proposal
  0.5 s, i.e. 2.5 periods at 5 Hz; `centaurus_base.core.arm_interlock`): base stop ≤ 0.8 s plus one
  control period (0.85 s at 20 Hz); `task_server` reaches `STOP` ≤ 1.3 s with the base already standing.
  `config_schema` refuses values whose sum reaches 1 s. Not in the 0.85 s: DDS latency, the wheel
  controller's response and the deceleration of the platform; the lifted-platform test (step 9)
  measures the real stop time.
- A running arm move cannot be cancelled over a dead link; the Kortex controller then holds its last
  command (powered arm). Power loss is a separate case (no brakes, OPEN-3).

## Plan

Owners follow CLAUDE.md §3. Every hardware step happens in the lab under `docs/SAFETY.md`, with a
human starting every motion. The VM never reaches the lab network.

| # | Step | Owner | Done when | Target date |
|---|---|---|---|---|
| 1 | **Decide.** Review this ADR; choose the SR-5 connection-loss option; Rico checks the safety impact (power, stop concept OPEN-3) | Hof, Lartey, Rico | ADR-008 accepted. Arm-owner review and SR-5 choice done 18 Nov; safety review done 19 Nov (conditions S1–S10) | 19 Nov |
| 2 | **Prepare offline (VM).** Draft the R100-0135 `robot.yaml` change (`/etc/clearpath/robot.yaml`): `manipulators:` (`model: kinova_gen3_7dof`, `parent` — not `parent_link` —, `xyz` / `rpy` from Jean's assembly (Assem39), `ip` (see step 4), `port: 10000`, `vision: false`, no gripper, `moveit.enable: true` — `arm_interface` uses
MoveIt only for IK (`arm.ik_backend: moveit`); MoveIt never executes) **and** the ADR-006 twist_mux input `centaurus/cmd_vel` in the same change. Run the generator on a scratch copy only (never on the shared `~/clearpath`) and record the generated arm names and controllers | Hof, Lartey | expected names listed in this ADR; draft reviewed | 21 Nov |
| 3 | **Geometry.** Settle `top_link` vs `default_mount` (0.28 m) and the arm position on the plate; same values in `robot.yaml` and `common.yaml`; consistency test (TF vs YAML) in `centaurus_tests` | Gielen, Lartey | test green in the sim | 24 Nov |
| 4 | **Network.** Choose the arm address. Either (a) keep `192.168.1.10` (`ip: 192.168.1.10` in `robot.yaml`, kept by the generator) and give the Ridgeback PC an address in `192.168.1.0/24` on the port the arm is plugged into — no change on the shared lab arm, scripts and Route A stay valid; or (b) supervisor approval (Louge, Benoussaad) for the Kinova IP change `192.168.1.10` → `192.168.131.40`, changed once in the Kortex Web App with every script and document updated in the same step. Arm owner prefers (a); network owner decides; free port on the Netgear switch identified; `ping` from the Ridgeback PC added to the session checklist; laptop ↔ Ridgeback over Wi-Fi: `ros2 topic list --no-daemon` shows `/r100_0135`, round trip recorded (T4.2.e); chrony between Ridgeback and laptop | Hof | arm reachable from the Ridgeback PC; ROS discovery over Wi-Fi works | 24 Nov |
| 5 | **Backup.** Commit the current R100-0135 configuration (`robot.yaml`, generated files) before any change, so the 9 Nov state can be restored | Hof | backup tag exists | before step 6 |
| 6 | **First start, tethered (see below): arm on the table, platform on blocks.** Apply the change, regenerate, restart the services. Re-check the base (9 Nov interface list). Then verify the arm: `ros2 action list` (expected `/r100_0135/manipulators/arm_0_joint_trajectory_controller/follow_joint_trajectory`), `ros2 topic echo <joint_states> --field name` and its rate, `ros2 control list_controllers -c /r100_0135/manipulators/controller_manager` (expected: a second controller manager), `move_group` and `/r100_0135/compute_ik` present, CPU load and controller-manager overruns on the Ridgeback PC | Hof, Lartey | `real.yaml` filled, `joint_prefix_verified: true`; findings in a dated `docs/` record | 26 Nov |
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
| Arm and base share one controller manager | a Kortex overrun or crash disturbs base control; an arm restart restarts the platform | probably not the case: the generator gives the arm its own controller manager in `<ns>/manipulators` (arm-owner review); confirm in step 6; CPU contention between the two stays a go / no-go criterion |
| MoveIt on the Ridgeback PC | `move_group` adds CPU and memory load next to the 1 kHz loops | IK only, on demand (KDL, ms per call, MoveIt gate 17 Nov); measure in step 6 |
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

## Arm-owner review (Lartey, 18 Nov 2026)

Read against the Clearpath packages on the VM (`clearpath_config` 2.9.6,
`clearpath_generator_common` 2.9.15, `clearpath_manipulators`, `clearpath_manipulators_description`),
the generator run on a scratch copy of the sim configuration (never on the shared `~/clearpath`), the
MoveIt gate `docs/2026-11-17_moveit_gate.md` and Specification V1.4 (draft).

| # | Finding | Change in this ADR |
|---|---|---|
| 1 | On the robot the arm gets its own controller manager in `<ns>/manipulators`; the action name differs from the sim | names table, step 6 checks, risk row |
| 2 | `moveit.enable: false` in step 2 contradicts `arm.ik_backend: moveit` | step 2: `moveit.enable: true` |
| 3 | The gripper flag is only a default; a configured gripper flips it to `true` | names table: configure no gripper |
| 4 | Route B uses joint 4 ±2.66 rad (as the sim); the ±2.57 rad of 13 Nov is Route A's description | names table; `arm_interface` checks against the limits of the description it runs with |
| 5 | A custom arm `ip` is kept by the generator | step 4 option (a) |
| 6 | V1.4 SR-5 also covers the onboard computer ↔ Kinova link; not detected today | "Kinova link loss" above |
| 7 | "NFR-3 = 2 ms" does not match V1.4 | header |

Agreed: Route B with Route A as bench setup and fallback, the deployment, the tethered test rules,
the go / no-go criteria and SR-5 option 2.

## Safety review checklist (for Rico, SR-2)

Not answered by this review; each point needs a decision before step 6 or step 9 as marked.

1. **Stop concept (before step 9).** The Ridgeback e-stop stops the wheels; does it stop the arm?
   With Route B the arm has its own controller manager and, on the table, its own power. Who presses
   which stop (SR-4: one person whose only task is the e-stop), and is the Kinova stop within reach?
2. **Arm power from the Ridgeback (OPEN-3, before step 9).** The arm has no brakes: an e-stop or
   battery cut-off that removes arm power drops the arm. Measure the supply first (V1.4 MR-6).
3. **Tethered setup (before step 6).** Confirm that "arm on the table, platform on blocks, base never
   commanded" counts as mode M1 in `docs/SAFETY.md`.
4. **SR-5 timing.** Operator heartbeat timeout and the Kinova-link chain above (base stop ≤ 1 s); test
   both in the lifted-platform test (step 9).
5. **SR-3 with the arm mounted.** V1.4 limits the tip of the extended arm to 0.1 m/s during rotation:
   ω_max = 0.1 / (|t| + 0.90 m); 0.1 rad/s holds only for |t| ≤ 0.10 m (`docs/specification/README.md`).
6. **Kortex Web App speed limit** (V1.4 SR-3) set before the first Route B session.
7. **`move_group` never executes.** `execute_trajectory` / `move_action` exist on the robot; only
   `arm_interface` may send arm trajectories (CLAUDE.md §5).

## Safety review (Rico, 19 Nov 2026)

Read against `main` at `0682f1f` (19 Nov 2026), `docs/SAFETY.md` 0.2-draft, Specification V1.4
(SR-1 … SR-6, MR-3, MR-6, VR-1, VR-2) and `docs/specification/README.md`.

**Verdict: Route B is accepted from the safety side, with conditions S1–S10.** Steps 2–5 move
nothing and need no further safety decision. Step 6 starts only when S1–S5 are met, step 9 only when
S6–S9 are met as well; S10 gates step 10. If Route A is used as the fallback for M8, S6–S10 apply to
it too.

Step 9 (arm mounted, platform lifted) is mode M4 in `docs/SAFETY.md`: it needs section 0 signed by
both technical supervisors and OPEN-1, OPEN-3 and OPEN-4 closed. With step 9 planned for 1 Dec, the
extended guidelines (SR-2) must be approved by the go / no-go of 27 Nov at the latest.

### Before step 6 (tethered: arm on the table, platform on blocks)

| # | Checklist point | Finding | Condition |
|---|---|---|---|
| S1 | 3. Tethered setup | Counts as **M1 only if the Ridgeback cannot move**. "Base never commanded" is a promise, not a barrier: the PS4 joystick (twist_mux priority 10) or any node on domain 0 can still drive it, and step 6 restarts the Ridgeback services. | Platform on blocks; Ridgeback e-stop **pressed** during every arm motion (check read-only, arm at rest, that the arm driver keeps running with it pressed; the result also feeds S6/S7); PS4 joystick off and out of the zone; `base_interface` not started, no `ExecuteTask`; Ridgeback outside zone Z1; cable taped on the floor outside Z1. A base check that drives the wheels is mode M2: arm cable unplugged and the pre-session checklist redone (SAFETY.md §1) |
| S2 | 6. Kortex Web App limit | OPEN-5 is open (value not recorded). It is the only arm speed limit that does not depend on our software or on the route (V1.4 SR-3) | Set, read back and recorded (value, who, date) in SAFETY.md §2 and in the session record before step 6 (Hof) |
| S3 | 7. `move_group` never executes | MoveIt gate (sim, 17 Nov): `allow_trajectory_execution: True`, actions `execute_trajectory` and `move_action` exist. Step 2 sets `moveit.enable: true` on R100-0135, so MoveIt there can probably execute too (not checked on the robot). An execute request bypasses `arm_interface`: no ≥ 8 s check (SR-3), no transport-posture logic (SR-6) | The step 2 draft shows how execution is switched off on R100-0135; step 6 checks it read-only and records the evidence. Until then: no RViz MotionPlanning panel and no MoveIt client on any machine in domain 0 during a Route B session |
| S4 | added: one driver per arm | Route A (Docker on the Mac) and Route B (Ridgeback PC) each start a Kortex driver for the same arm | Only one Kortex driver is connected to the arm at any time; the checker confirms it before arm power-up |
| S5 | added: arm software and e-stop | At `0682f1f` the SR-3 checks (`centaurus_arm.core.limits.check_move_duration`, `check_joint_limits`) and `arm_interface_node` are still stubs (`NotImplementedError`), so step 7's "refuses a 5 s move" cannot pass yet. OPEN-4 (Kinova e-stop test without dropping the arm) is open and is needed before the next M1 session | Arm moves in steps 6–7 go through `arm_interface` only after its SR-3 tests pass and the same commit ran in the Digital Twin (VR-1); until then only the Test #1 procedure (15 s per move, read aloud and confirmed by the checker). OPEN-4 closed before step 6 |

### Before step 9 (arm mounted, platform lifted) and every later step

| # | Checklist point | Finding | Condition |
|---|---|---|---|
| S6 | 1. Stop concept | The Ridgeback e-stop stops only the wheels; the Kinova e-stop cuts arm power and the arm drops (no brakes, SAFETY.md §5.1). One safety person cannot cover both, and the only hardware stop of the arm drops it. FR-7 never moves both robots at once, which limits the exposure | OPEN-3 closed with Gielen and approved in SAFETY.md section 0. Proposal for OPEN-3: two safety persons in M4, one per stop; the Kinova e-stop is pressed only when a person is at risk |
| S7 | 2. Arm power | Not measured yet (MR-6). Not known: whether the Ridgeback e-stop or the battery cut-off also removes the power the arm would get, i.e. whether a platform stop drops the arm | MR-6 measurement before the arm is connected to Ridgeback power, including which outputs stay powered with the Ridgeback e-stop pressed (dummy load, never the arm). Recommendation: step 9 with the arm on its own lab supply (platform lifted, nothing drives); Ridgeback power only from step 10, after the measurement |
| S8 | 4. SR-5 timing | Kinova link: 0.3 + 0.5 + 1/20 = 0.85 s < 1 s, enforced by `config_schema` (`ARM_LINK_STOP_CHAIN`). Operator heartbeat: decided, not implemented (no field in `SafetyInputs`, no interface PR). With `TICK_RATE_HZ = 20` in `task_server_node` and a 0.5 s timeout, the chain is about 0.6 s plus transport. The base watchdog (`centaurus_base.core.watchdog`) is still a stub. A crashed `base_interface` does not stop the sim base (ADR-012); on R100-0135 the wheel controller `reference_timeout` of 0.1 s should, not shown | (a) Operator heartbeat implemented with its own `config_schema` budget rule (timeout + task_server tick + base control period < 1 s); no task accepted without it. (b) Step 9 cases, each ≥ 10 trials, pass rate ≥ 80 % (VR-2): laptop Wi-Fi off; operator node killed; Kinova Ethernet unplugged; `task_server` killed; `base_interface` killed while the wheels turn; operator cancel. Time from the event to zero wheel speed (`platform_velocity_controller/controller_state`) ≤ 1 s. (c) The same cases first in the Digital Twin (VR-1), except those the sim cannot show |
| S9 | 5. SR-3 rotation | `config_schema` checks the tip speed (#42), but `splitter.arm_base_x_m` / `arm_base_y_m` are 0.0 placeholders, with which 0.1 rad/s passes (0.090 m/s). Preliminary Assem39 reading (`docs/hardware/README.md`): arm axis 0.21125 m from the Ridgeback origin → 0.1 × 1.113 = 0.111 m/s > 0.1; allowed ≤ 0.0898 rad/s. The refusal message rounds this to "use <= 0.090 rad/s", a value that is itself refused (0.1002 m/s; checked 19 Nov). A 0.0 placeholder cannot be told from a real 0.0 (as for `arm.joint_prefix`) | Arm base position from the Assem39 STEP export in `common.yaml`; `base.max_angular_speed_radps` lowered to what `config_schema` allows (e.g. 0.089 rad/s for 0.211 m), and the refusal message rounded down; and the same value as the hard limit in the R100-0135 `robot.yaml` (ADR-012). Proposal: a verification flag like `arm.joint_prefix_verified`, so the 0.0 placeholders refuse a `target:=real mount:=attached` start. This closes OPEN-2 for M4; for M3 (arm not mounted) 0.1 rad/s stays |

### Before step 10 (mounted, on the floor)

| # | Point | Finding | Condition |
|---|---|---|---|
| S10 | added: tipping (MR-3) | Preliminary Assem39 reading puts the arm 0.211 m off the platform centre; MR-3 asks for "as close to the centre as possible" and stability with the arm stretched out while braking | Tipping analysis approved before step 10; until then no arm extension while the base moves or brakes (SAFETY.md §7) |

### Residual risks accepted

- A running arm move is not cancelled when the Kinova link or `arm_interface` dies: the Kortex
  controller finishes or holds its last command (powered arm). SR-5 ("no new arm movements") is met;
  the safety person decides on the Kinova e-stop, which drops the arm.
- Software stops depend on DDS and Wi-Fi. They are an additional layer, never a replacement for the
  e-stop person (SAFETY.md §5.1).

### Other findings (not safety; for the ADR owner)

- The deployment table gives the Kinova `192.168.131.40`; step 4 still allows keeping `192.168.1.10`.
- Step 10 (4 Dec) and the "Time" risk (plate in week 47, M8 on 4 Dec) predate V1.4: M8 is 8 Dec,
  plate in week 48.
- The matching changes to `docs/SAFETY.md` (tethered M1 rules, one driver per arm, MoveIt execution
  rule, OPEN-2, OPEN-5) follow in a separate SD7.4 PR.

## Open points

- SR-5 connection-loss input: decided (option 2, operator heartbeat); implemented 19 Nov
  (`/centaurus/operator_heartbeat`, `task.operator_heartbeat_timeout_s` 0.5 s, node
  `operator_heartbeat`). Timeout still to fix after the Wi-Fi measurement (step 4).
- Kinova link loss: the decisions are in pure code and configuration (branch
  `sd5.2-kinova-link-loss`): `centaurus_arm.core.link_check`, `centaurus_base.core.arm_interlock`,
  `arm.joint_state_timeout_s: 0.3`, `base.arm_status_timeout_s: 0.5`, and a `config_schema` rule that
  keeps joint-state timeout + ArmStatus age limit + one base control period below 1 s. The node wiring
  follows with `arm_interface` / `base_interface` (recipe steps in both stubs); the real joint-state
  rate is measured in step 6.
- Safety review done 19 Nov (Rico); conditions S1–S10 open (owners and gates in "Safety review").
- Ethernet for the arm: the Ridgeback PC has a Netgear switch on the robot network (presumably on
  `enp1s0`, part of `br0`; SD4.2). Still to check: which devices hang on it (LiDAR?) and a free port.
- Supervisor approval of the Kinova IP change (step 4).
- With Clearpath support / on the robot: confirm that the `manipulators` entry starts the Kortex
  driver on the robot computer in `<ns>/manipulators`, that 2.9.8 reads `parent` and a custom `ip`
  like 2.9.6, and that `moveit.enable` starts `move_group` there.
- Real joint-states rate and controller names under Clearpath (step 6).
- Stop concept and arm power for the mounted system (SAFETY.md OPEN-3).
- `docs/SAFETY.md` and CLAUDE.md §4 must be updated once this ADR is accepted.
