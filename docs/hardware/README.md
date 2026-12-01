# Hardware documents

Mechanical records for D7 (physically integrated system). Code does not read these files: values
the software needs go into `packages/centaurus_bringup/config/common.yaml` (`splitter.*`).

| File | Content | Source |
|---|---|---|
| `2026-11-05_mounting_plate.pdf` | Manufacturing drawing of the mounting plate (A2, 1:1, mm) | Jean Gielen, SOLIDWORKS, 5 Nov 2026 |
| `2026-11-05_mounting_plate.step` | 3D model of the plate (STEP AP214, mm); machine-readable source of the geometry below, usable for a Digital Twin mesh | same, exported 5 Nov 2026 |

Both are identical to the files in the team Drive, folder `03_CAD`.

**Adding CAD files:** export to STEP (AP214, mm), name it `YYYY-MM-DD_<part>.step`, put it in
`docs/hardware/` and open a PR (no uploads straight to `main`). Native SOLIDWORKS files (`.SLDPRT`,
`.SLDDRW`, `.SLDASM`) stay in Drive `03_CAD`: they are binary, need SOLIDWORKS to open, cannot be
diffed, and an assembly does not contain its parts.

## Plate geometry (read from the STEP file)

Plate frame: origin at the plate centre on one flat face, z = plate normal, y = line through the two
large holes (part frame of the STEP model shifted by +211.25 mm in y).

| Feature | Value |
|---|---|
| Diameter × thickness | 185 mm × 25 mm, 1 mm edge fillets |
| 2 × through hole Ø 17.5 mm, counterbore Ø 30.71 mm × 10 mm (M16 hex head bolt) | (0, ±68.75) mm, i.e. 137.5 mm apart |
| 4 × through hole Ø 5.5 mm, 90° countersink Ø 10.4 mm on the face opposite the counterbores | (±38.744, +14.872) and (±32.252, −26.117) mm, all on a Ø 83.0 mm circle around the plate centre |

Used by the software: plate thickness 25 mm = `splitter.t_mount_m: 0.025`.

## Arm base position on the Ridgeback

**Given 24 Nov 2026 (team, entered by Lartey):** the arm axis lies **215 mm forward** of the Ridgeback
centre (`base_link`, +x) on the centre line (y = 0). Entered as `splitter.arm_base_x_m: 0.215`,
`arm_base_y_m: 0.0` in `packages/centaurus_bringup/config/real.yaml`. Consequence for SR-3: radius
0.215 + 0.902 m = 1.117 m, so the base turns at most 0.089 rad/s (`common.yaml`, hard limit in `robot.yaml`).
This is close to the preliminary Assem39 reading below (211.25 mm); the 3.75 mm difference is not explained
yet [CHECK with Gielen: measured or CAD value]. Still open: the **height** of the Ridgeback top surface
(`splitter.ridgeback_top_height_m`, `task_server` refuses until set), the plate rotation about z, and the
arm mount `xyz` in the Clearpath `robot.yaml` (relative to `default_mount`, see `config/robot_r100-0135_DRAFT.yaml`).

### Earlier reading (17 Nov)

`splitter.arm_base_x_m` / `arm_base_y_m` (and the `xyz` / `rpy` of the arm mount in `robot.yaml`,
ADR-008) are **not** in the plate drawing or the plate model. They are defined in Jean's assembly
`Assem39.SLDASM` (Drive `03_CAD`): Clearpath Ridgeback model, mounting plate, Kinova model.

Preliminary reading of `Assem39.SLDASM` (17 Nov 2026, component placements parsed from the binary
file without SOLIDWORKS, **not confirmed**):
- The arm axis and the plate centre coincide. They lie **211.25 mm** from the origin of the Ridgeback
  model along one horizontal axis and **0 mm** along the other. This matches the plate model, whose
  centre is 211.25 mm from its own origin.
- The arm base starts 25 mm above the height of the Ridgeback model origin, i.e. the plate seems to sit
  at that height.
- Not known: whether the Ridgeback model origin is the robot centre (`base_link`) and on which surface
  it lies, and whether the 211.25 mm point forward, backward or sideways.
- The arm in the assembly is Kinova's `GEN3_6DOF_VISION_V01` model; our arm is the 7-DOF Gen3. The
  base position is unaffected, but do not take arm geometry from this assembly.

**To do (Jean Gielen, 18 Nov 2026):** export `Assem39` as STEP and add it here as
`docs/hardware/2026-11-18_assem39.step` (via PR). The values below are then read from it and entered in
`common.yaml` and `robot.yaml`.

Needed from the assembly (the STEP export, or Jean measuring in SOLIDWORKS):
1. ~~x, y of the plate centre relative to the Ridgeback centre (`base_link`), x forward, y left.~~ Given 24 Nov: (+0.215, 0) m.
   Check: is it (±0.21125, 0) or (0, ±0.21125) m?
2. Rotation of the plate about z (direction of the arm's mounting pattern).
3. Height of the Ridgeback top surface under the plate above the floor (`splitter.ridgeback_top_height_m`).
