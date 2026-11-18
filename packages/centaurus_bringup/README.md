# centaurus_bringup (SD5.1 / D4 — one launch, two targets)

Owner role: bringup / common ROS 2 environment (Hof, with Lartey for the Digital Twin).
Requirements: FR-1, FR-2 (same code, one launch parameter selects the target), VR-1, DR-2.

```bash
ros2 launch centaurus_bringup centaurus.launch.py target:=sim                # Digital Twin (default)
ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached  # lab, humans only
ros2 launch centaurus_bringup centaurus.launch.py --show-args
```

The launch file starts `arm_interface`, `base_interface` and `task_server` with
`common.yaml` → `<target>.yaml` → `named_poses.yaml` (later files override earlier ones) and the
parameters `target` and `mount`. It does **not** start Gazebo or the Clearpath stack — for the sim,
start `eps_bringup/eps_sim.launch.py` first (ask before launching on the small VM) — and it never
starts Nav2/AMCL or connects to the Kinova. **Never run it from CI.**

## Files

| File | Content |
|---|---|
| `launch/centaurus.launch.py` | Arguments `target` (sim/real), `mount` (attached/unattached), `rviz`; starts the three nodes |
| `config/common.yaml` | Our interface names (`/centaurus/...`), limits (0.1 m/s, 8 s, 0.1 rad/s), tolerances (10 cm, 5°), controller, watchdog, splitter geometry — each with status given / proposal / to confirm / TODO VERIFY |
| `config/sim.yaml` | Verified Digital Twin names (`/r100_0000/...`, 5 Nov); unverified ones empty + TODO VERIFY |
| `config/real.yaml` | Verified R100-0135 names (`/r100_0135/...`, 9 Nov); Kinova names empty + TODO VERIFY on the lab machine |
| `config/named_poses.yaml` | `transport` and `home` placeholders (TODO), `named_poses_verified: false` |
| `rviz/centaurus.rviz` | Minimal placeholder (grid + TF); robot models TODO once topics are verified |
| `test/test_bringup_config.py` | Active config tests: files load as ROS 2 parameter files, sim/real have the same keys (FR-2), hard limits, cmd_vel is the twist_mux input, named poses gated, launch declares target and mount |
| `test/test_flake8.py`, `test/test_pep257.py`, `test/test_copyright.py` | ament linters (active) |
| `test/conftest.py` | Sets multiprocessing start method `spawn` for the flake8 linter |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/centaurus_bringup` | Packaging: installs launch, config and rviz into `share/` |
| `README.md` | This file |

## Safety by configuration

- Empty names mean **TODO VERIFY** (CLAUDE.md §2: never invent a name). `task_server` validates the
  merged parameters with `centaurus_coordinator.core.config_schema` and **refuses to start** while a
  required name is empty — so `target:=real` cannot run before the Kinova names were checked with
  `ros2 action list` / `ros2 topic list` on the lab machine.
- The geometry placeholder `0.0` (`splitter.ridgeback_top_height_m`) is refused the same way until taken
  from the URDF. (`splitter.front_tip_offset_m` is gone: the task frame origin is the rotation centre,
  ADR-013.)
- `arm_interface` refuses every named pose while `named_poses_verified` is false (VR-1).
- `base.cmd_vel_topic` is the `twist_mux` **input**; `.../platform/cmd_vel` is refused (it bypasses
  the mux and the stop logic).

## Done when (D4 / SD5.6)

`--show-args` lists `target` and `mount`; with all TODO VERIFY names filled in, `target:=sim` brings up
the three nodes next to the running Digital Twin and `target:=real` on the lab machine with no code
change.
