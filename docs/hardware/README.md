# Hardware documents

Mechanical drawings and other hardware records for D7 (physically integrated system).
Code and configuration do not read these files; parameters taken from them go into the target YAML.

| File | Content | Author | Date | Status |
|---|---|---|---|---|
| `2026-11-05_mounting_plate.pdf` | Manufacturing drawing of the mounting plate (SOLIDWORKS export, A2, scale 1:1, dimensions in mm) | Jean Gielen | 5 Nov 2026 | Title block not filled in (no revision, material, approvals). Being manufactured in the ENIT workshop (expected 26 Nov 2026) |

## Mounting plate (from the drawing)

- Round plate, Ø 185 mm, thickness 25 mm (matches `t_mount` = 25 mm in `CLAUDE.md`).
- Two through holes Ø 17.5 mm with counterbore Ø 30.71 mm × 10 mm deep, 137.5 mm apart on the centre line.
- Four holes Ø 5.5 mm with countersink Ø 10.4 mm (section B-B) in a pattern around the centre.

The drawing does not state where the plate sits on the Ridgeback, so the arm base position on the
platform (`t`, x/y from the base centre) is still open.

Source files (SLDPRT, SLDDRW, STEP) are in the team Google Drive, folder of Jean Gielen.
