# ADR-006 — Own twist_mux input for CENTAURUS

- **Status:** accepted (12 Nov 2026, Lartey). Implementation in the Clearpath configuration is still open;
  proposed in ADR-012 (`platform.extras.ros_parameters.twist_mux`, checked with the generator 18 Nov).
- **Requirements:** SR-5 (stop within 1 s, stop chain intact), FR-8 (cancel stops the base), FR-4.
- **Evidence:** `docs/2026-11-12_sim_checks.md`, section 1.

## Context

`base_interface` is the only CENTAURUS node that sends base velocities. Until 12 Nov it wrote to
`/r100_0000/cmd_vel` (sim) and `/r100_0135/cmd_vel` (real). The read-only sim check of 12 Nov shows:

- `<ns>/cmd_vel` is the twist_mux input `external` with the **lowest priority (1)**.
- Nav2's `collision_monitor` and `docking_server` publish on the **same topic**. `collision_monitor`
  sends while Nav2 drives and then zeros for 2 s (`stop_pub_timeout: 2.0`).
- twist_mux cannot separate two publishers on one input, so CENTAURUS commands and Nav2 commands or
  zeros would interleave. Idle at the time of the check (0 messages in 15 s), but not excluded.
- Separately, `/cmd_vel_relay` from `eps_bringup/launch/eps_sim.launch.py` forwards Nav2's
  `cmd_vel_smoothed` straight to `platform/cmd_vel`, bypassing twist_mux and its
  `emergency_stop` / `safety_stop` / `bt_quality_stop` locks.

## Decision

CENTAURUS publishes on its own twist_mux input:

| Field | Value | Reason |
|---|---|---|
| name | `centaurus` | |
| topic | `centaurus/cmd_vel` (resolved `/r100_0000/centaurus/cmd_vel`, `/r100_0135/centaurus/cmd_vel`) | relative to the robot namespace like the other inputs |
| priority | `5` | above `external` (1, Nav2); below interactive marker (8), joy (10) and RC (12), so a human with the gamepad always wins |
| timeout | `0.5` s | twist_mux drops the input after 0.5 s without commands: intended as a second stale-command stop next to the `base_interface` watchdog. **Not effective in the sim (ADR-012, 18 Nov): the base keeps moving after the last command; to be tested on R100-0135** |

`base.cmd_vel_topic` in `sim.yaml` and `real.yaml` points to this input. `config_schema` refuses a
`cmd_vel_topic` that is a shared input (`<ns>/cmd_vel`) or the twist_mux output
(`.../platform/cmd_vel`).

The input is created through the Clearpath configuration (`robot.yaml` → generator → generated
`twist_mux.yaml`), **not** by editing the generated file by hand. How the generator accepts extra
twist_mux topics is still to be checked on the VM (sim) and on R100-0135 (real, Hof). Until the input
exists, no node subscribes to `centaurus/cmd_vel` and the base does not move — the safe default.

## Alternatives considered

1. **Keep the shared `external` input and require Nav2 to be inactive** during CENTAURUS drives.
   Rejected: relies on a procedure instead of the configuration; the 2 s zero tail of
   `collision_monitor` and the docking server remain possible sources of mixed commands.
2. **Publish on `platform/cmd_vel` (twist_mux output).** Rejected: bypasses all twist_mux locks
   (e-stop, safety stop) — forbidden by CLAUDE.md §2.
3. **Disable Nav2 in the sim launch.** Desirable anyway (VM load 14–15 on 4 vCPU), but `eps_bringup`
   is not ours to change, and on the real robot Nav2 might still run. Kept as a separate D4 item.

## Consequences

- Sim and real need the twist_mux entry before the first CENTAURUS drive (open task; VM: Lartey,
  R100-0135: Hof).
- `/cmd_vel_relay` in `eps_sim.launch.py` still bypasses twist_mux for Nav2 commands. Do not let Nav2
  drive while CENTAURUS drives in the sim; remove or justify the relay when `centaurus_bringup` takes
  over the sim start.
- The bringup test `test_cmd_vel_is_twist_mux_input` and the TDD test
  `test_refuses_shared_external_cmd_vel` guard the decision.

## Update 19 Nov 2026

`eps_bringup` with `eps_sim.launch.py` and its `/cmd_vel_relay` was removed from the repository
(DECISIONS 2026-11-19 D-18). The sim is started with `centaurus_bringup/launch/centaurus_sim.launch.py`, which
starts neither Nav2 nor the relay, so `<ns>/centaurus/cmd_vel` is the only CENTAURUS path into `twist_mux` in the sim.
