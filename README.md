# Feit Electric OneSync Undercabinet Puck Light Mount (`BPUCL/PUCK/5CCT/3`)

Parametric, 3D-printable replica of the twist-lock mounting bracket for **Feit Electric OneSync 3" Undercabinet LED Puck Lights** (`ITEM # BPUCL/PUCK/5CCT/3`).

![Feit Electric OneSync Puck Light Mount Preview](preview.png)

## Generated Files

- [`feit_puck_light_mount.stl`](feit_puck_light_mount.stl) — High-resolution watertight STL mesh (`133,172` faces, `0.01 mm` chordal tolerance, tuned for a `0.2 mm` nozzle)
- [`feit_puck_light_mount.step`](feit_puck_light_mount.step) — Native B-rep STEP CAD model for editing in Fusion 360, Onshape, SolidWorks, or FreeCAD
- [`feit_puck_light_mount.3mf`](feit_puck_light_mount.3mf) — 3MF project mesh
- [`generate_mount.py`](generate_mount.py) — Parametric `build123d` CAD generator and automated mesh verifier

---

## Verified Dimensions

| Feature | Dimension | Notes |
| --- | --- | --- |
| Overall Footprint | `67.00 mm × 19.00 mm` | Circular `R = 33.5 mm` curved ends + `2.5 mm` corner fillets |
| Overall Height | `5.00 mm` | `2.00 mm` base + `1.50 mm` hook gap + `1.50 mm` cap |
| Base / Edge Thickness | `2.00 mm` | Full `2.00 mm` thickness at perimeter rim and central racetrack deck |
| Recessed Moat Pockets | `0.35 mm` deep (`Z = 1.65 mm`) | Top and bottom OEM-style pockets inside `1.35 mm` perimeter rim |
| Twist-Lock Post Spacing | `49.50 mm` center-to-center | Mirror-symmetric at `X = ±24.75 mm`, `Y = 0` |
| Post Cap Footprint | `5.00 mm (Y) × 4.00 mm (X)` | `Ø 5.0 mm` cylinder clipped flat on the outward end (`1.50 mm` overhang) |
| Post Stem Footprint | `5.00 mm (Y) × 2.50 mm (X)` | Inward half-cylinder with `0.35 mm` curved root fillet |
| Hook Undercut Gap | `1.50 mm` (`Z = 2.00 → 3.50 mm`) | Crisp `90°` cap underside and vertical stem wall |
| Hook Cap Thickness | `1.50 mm` (`Z = 3.50 → 5.00 mm`) | `0.25 mm` top edge fillet for smooth keyhole entry |
| Mold-Relief / Support Holes | `R = 2.70 mm` D-shaped | Centered directly beneath each `1.50 mm` hook overhang |
| Mounting Screw Slots | `2 × (5.20 × 3.50 mm)` on `30.00 mm` centers | `45°` countersink flare (`8.20 × 6.50 mm` at `Z = 2.00 mm`) |
| Solid Volume / Mass | `2.29 cm³` | `~2.91 g` in PETG or `~2.84 g` in PLA at `100%` infill |

---

## Recommended 3D Printing Settings (`0.2 mm` Nozzle)

Because the hook stems (`2.5 mm` thick) and overhangs (`1.5 mm` wide × `1.5 mm` thick) carry mechanical shear and twist loads, print the bracket solid and with strong interlayer adhesion:

- **Material:** **PETG** (recommended for heat resistance near the `5 W` LED puck housing and slight flex toughness on the twist-lock hooks), **ASA**, or **PLA+**
- **Orientation:** Flat on the build plate (`Z = 0` cabinet-facing base down, posts pointing up)
- **Nozzle / Line Width:** `0.20 mm` nozzle, `0.22 mm` line width
- **Layer Height:** `0.10 mm` (`15` layers across the `1.50 mm` hook gap and `15` layers across the `1.50 mm` cap)
- **Walls / Infill:** `6` walls (or `100%` infill / rectilinear solid) so the posts and countersinks are completely solid
- **Supports:** **On build plate only** (Normal/Snug style, `0.10–0.12 mm` top Z distance). Because the OEM D-shaped pass-through holes sit directly underneath each `1.50 mm` hook overhang, build-plate-only supports rise straight from the bed through the holes to support the `Z = 3.50 mm` cap undersides without touching the `Z = 2.00 mm` deck, and push out cleanly from underneath after printing.

---

## Mounting Hardware

- **Screws:** Two **`#6` flat-head wood/cabinet screws** (`Ø 3.5 mm` shank, `~6.6 mm` countersunk head) or **`M3.5` flat-head screws**. The `45°` countersunk slots seat `#6` heads flush below `Z = 2.0 mm` with `±0.85 mm` lateral alignment play.

---

## Customizing & Regenerating

Requires [`uv`](https://docs.astral.sh/uv/):

```bash
# Default OEM replica (with D-shaped mold-relief / support-access holes)
uv run --python 3.12 --with build123d --with trimesh --with networkx python generate_mount.py

# Adjust hook gap or post spacing for tighter/looser fit
uv run --python 3.12 --with build123d --with trimesh --with networkx python generate_mount.py \
  --hook-gap 1.45 --post-spacing 49.5

# Omit the D-shaped pass-through holes under the hook overhangs
uv run --python 3.12 --with build123d --with trimesh --with networkx python generate_mount.py \
  --no-mold-holes
```
