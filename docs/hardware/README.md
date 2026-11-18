# Hardware documents

Mechanical records for D7 (physically integrated system). Code does not read these files: values
the software needs go into `packages/centaurus_bringup/config/common.yaml` (`splitter.*`).

| File | Content | Source |
|---|---|---|
| `2026-11-05_mounting_plate.pdf` | Manufacturing drawing of the mounting plate (A2, 1:1, mm) | Jean Gielen, SOLIDWORKS, 5 Nov 2026 |
| `2026-11-05_mounting_plate.step` | 3D model of the plate (STEP AP214, mm); machine-readable source of the geometry below, usable for a Digital Twin mesh | same, exported 5 Nov 2026 |

Both are identical to the files in the team Drive, folder `03_CAD`. The native SOLIDWORKS files
(`Mounting plate.SLDPRT`, `.SLDDRW`, `Assem39.SLDASM`, the Clearpath Ridgeback assembly) stay in
Drive: they are binary, need SOLIDWORKS to open and cannot be diffed.

## Plate geometry (read from the STEP file)

Plate frame: origin at the plate centre on one flat face, z = plate normal, y = line through the two
large holes (part frame of the STEP model shifted by +211.25 mm in y).

| Feature | Value |
|---|---|
| Diameter × thickness | 185 mm × 25 mm, 1 mm edge fillets |
| 2 × through hole Ø 17.5 mm, counterbore Ø 30.71 mm × 10 mm (M16 hex head bolt) | (0, ±68.75) mm, i.e. 137.5 mm apart |
| 4 × through hole Ø 5.5 mm, 90° countersink Ø 10.4 mm on the face opposite the counterbores | (±38.744, +14.872) and (±32.252, −26.117) mm, all on a Ø 83.0 mm circle around the plate centre |

Used by the software: plate thickness 25 mm = `splitter.t_mount_m: 0.025`.

## Open: arm base position on the Ridgeback

`splitter.arm_base_x_m` / `arm_base_y_m` (and the `xyz` / `rpy` of the arm mount in `robot.yaml`,
ADR-008) are **not** in the plate drawing or the plate model. They are defined in Jean's assembly
`Assem39.SLDASM` (Drive `03_CAD`, 20 MB, could not be read here).

Lead, unconfirmed: the plate was modelled in the context of `Assem39`, and in its part frame the
plate centre lies 211.25 mm from the origin along −y. That may be the offset from the assembly
origin, but neither the assembly origin (Ridgeback centre? floor or top surface?) nor the axis
direction (forward, left?) is known.

**To do (Jean Gielen, 18 Nov 2026):** export `Assem39` as STEP and add it here as
`docs/hardware/2026-11-18_assem39.step` (via PR). The values below are then read from it and entered in
`common.yaml` and `robot.yaml`.

Needed from the assembly:
1. x, y of the plate centre relative to the Ridgeback centre (`base_link`), x forward, y left.
2. Rotation of the plate about z (direction of the arm's mounting pattern).
3. Height of the Ridgeback top surface under the plate above the floor (`splitter.ridgeback_top_height_m`).
