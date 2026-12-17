"""Parametric 3D-printable replica of the Feit Electric OneSync puck light mount.

Matches Feit Electric ITEM # BPUCL/PUCK/5CCT/3 undercabinet LED puck light
twist-lock bracket (67.0 x 19.0 mm plate, 2.0 mm edge thickness, 5.0 mm total
height at the two D-capped 5.0 x 4.0 mm hook posts with 1.5 mm hook gap and
1.5 mm cap thickness).

Generates watertight STL, native B-rep STEP, and 3MF meshes tuned for fine
nozzles (e.g. 0.2 mm extruder).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    GeomType,
    Locations,
    Mesher,
    Mode,
    Plane,
    Rectangle,
    SlotOverall,
    Solid,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    loft,
    offset,
)
import numpy as np
import trimesh


@dataclass
class MountConfig:
    """Dimensional configuration for the puck light mount (all values in mm)."""

    # Outer plate silhouette
    length: float = 67.0                 # X span [-33.5, +33.5]
    width: float = 19.0                  # Y span [-9.5, +9.5]
    end_curve_dia: float = 67.0          # Circular arc ends (R = 33.5 mm)
    corner_radius: float = 2.5           # 2D corner fillet radius
    base_thickness: float = 2.0          # Plate thickness at edges and central deck
    edge_chamfer: float = 0.15           # Subtle Z=0 / Z=2.0 perimeter chamfer

    # OEM-style recessed moat pockets (full 2.0 mm core retained at deck & rim)
    rim_width: float = 1.35              # Outer raised perimeter rim width
    inner_deck_width: float = 10.0       # Central racetrack plateau Y-width
    inner_deck_length: float = 65.5      # Racetrack plateau length (merges into rim)
    moat_depth: float = 0.35             # Pocket depth from Z=2.0 down to Z=1.65
    moat_corner_radius: float = 0.5      # Smooth 2D fillets in moat pockets

    # Two countersunk slotted mounting screw holes
    screw_spacing: float = 30.0          # Center-to-center distance (X = +-15.0)
    slot_length: float = 5.2             # Through-slot X length
    slot_width: float = 3.5              # Through-slot Y width (clears #6 / 3.5 mm)
    countersink_z_start: float = 0.5     # Bottom of 45 deg countersink bevel
    countersink_flare: float = 3.0       # Total expansion (1.5 mm/side -> 8.2 x 6.5)

    # Two mirror-symmetric twist-lock hook posts
    post_spacing: float = 49.5           # Cylinder axis spacing (X = +-24.75)
    post_dia: float = 5.0                # Post diameter in Y (R = 2.5 mm)
    post_depth: float = 4.0              # Post cap X depth (5.0 x 4.0 mm D-shape)
    hook_gap: float = 1.5                # Undercut gap between base (Z=2.0) and cap (Z=3.5)
    cap_thickness: float = 1.5           # Cap Z thickness (Z=3.5 to Z=5.0)
    stem_root_fillet: float = 0.35       # Fillet on curved inward stem root at Z=2.0
    cap_top_fillet: float = 0.25         # Fillet on top cap perimeter at Z=5.0

    # OEM mold-relief / support-access D-shaped pass-through holes
    include_mold_holes: bool = True
    mold_hole_radius: float = 2.70       # R = 2.70 mm (dia 5.4 mm) under overhang

    @property
    def total_height(self) -> float:
        return self.base_thickness + self.hook_gap + self.cap_thickness

    @property
    def post_center_x(self) -> float:
        return self.post_spacing / 2.0

    @property
    def post_radius(self) -> float:
        return self.post_dia / 2.0

    @property
    def hook_overhang(self) -> float:
        return self.post_depth - self.post_radius


def _unwrap_solid(shape: object) -> Solid:
    """Extract a single Solid from a BuildPart or Shape result."""
    if isinstance(shape, Solid):
        return shape
    solids = getattr(shape, "solids", None)
    if callable(solids):
        slist = solids()
        if len(slist) == 1:
            return slist[0]
        if len(slist) > 1:
            # Return the largest solid if multiple fragments exist
            return max(slist, key=lambda s: s.volume)
    raise RuntimeError(f"Expected a single Solid, got {type(shape)!r}")


def build_mount(cfg: MountConfig) -> Solid:
    """Build the Feit OneSync puck light mounting bracket Solid."""
    with BuildPart() as part:
        # 1. Outer base plate (Z = 0 .. base_thickness)
        with BuildSketch() as base_sk:
            _make_plate_sketch_inline(cfg)
        extrude(amount=cfg.base_thickness)

        # Subtle top and bottom outer perimeter chamfers
        if cfg.edge_chamfer > 0:
            bottom_edges = part.edges().filter_by(
                lambda e: abs(e.center().Z) < 1e-4
            )
            top_edges = part.edges().filter_by(
                lambda e: abs(e.center().Z - cfg.base_thickness) < 1e-4
            )
            chamfer(bottom_edges + top_edges, length=cfg.edge_chamfer)

        # 2. Cut two symmetric top & bottom OEM recessed moat pockets
        if cfg.moat_depth > 0:
            with BuildSketch(Plane.XY.offset(cfg.base_thickness)) as moat_sk:
                _make_plate_sketch_inline(cfg)
                offset(amount=-cfg.rim_width)
                SlotOverall(
                    cfg.inner_deck_length,
                    cfg.inner_deck_width,
                    mode=Mode.SUBTRACT,
                )
                if cfg.moat_corner_radius > 0:
                    sharp_verts = moat_sk.vertices().filter_by(
                        lambda v: abs(v.Y) < (cfg.inner_deck_width / 2.0 + 0.5)
                    )
                    if sharp_verts:
                        fillet(sharp_verts, radius=cfg.moat_corner_radius)
            extrude(amount=-cfg.moat_depth, mode=Mode.SUBTRACT)

        # 3. Cut two countersunk slotted mounting screw holes
        for sx in (-1.0, 1.0):
            cx = sx * (cfg.screw_spacing / 2.0)
            # Through-slot from Z=0 to Z=base_thickness
            with BuildSketch(Plane.XY.offset(-0.1)) as slot_sk:
                with Locations((cx, 0.0)):
                    SlotOverall(cfg.slot_length, cfg.slot_width)
            extrude(amount=cfg.base_thickness + 0.2, mode=Mode.SUBTRACT)

            # 45-degree countersink flare from countersink_z_start to base_thickness
            with BuildPart(mode=Mode.SUBTRACT) as cs_cut:
                with BuildSketch(Plane.XY.offset(cfg.countersink_z_start)):
                    with Locations((cx, 0.0)):
                        SlotOverall(cfg.slot_length, cfg.slot_width)
                with BuildSketch(Plane.XY.offset(cfg.base_thickness + 0.05)):
                    with Locations((cx, 0.0)):
                        extra = 0.10  # extend slightly past Z=base_thickness
                        SlotOverall(
                            cfg.slot_length + cfg.countersink_flare + extra,
                            cfg.slot_width + cfg.countersink_flare + extra,
                        )
                loft()

        # 4. Build the two mirror-symmetric twist-lock hook posts
        z_stem_bot = cfg.base_thickness - 0.5  # embed cleanly into base
        z_cap_bot = cfg.base_thickness + cfg.hook_gap
        z_cap_top = z_cap_bot + cfg.cap_thickness

        for side in (-1.0, 1.0):
            px = side * cfg.post_center_x
            r = cfg.post_radius
            # Inward half-circle stem (from Z=base_thickness to Z=z_cap_bot)
            # Outward is +side, inward is -side. Stem stops flat at X = px.
            with BuildSketch(Plane.XY.offset(z_stem_bot)) as stem_sk:
                with Locations((px, 0.0)):
                    Circle(r)
                # Clip outward side (beyond px in direction `side`)
                clip_x = px + side * (r + 1.0)
                align_x = Align.MIN if side > 0 else Align.MAX
                with Locations((px, 0.0)):
                    Rectangle(
                        r + 2.0,
                        cfg.post_dia + 2.0,
                        align=(align_x, Align.CENTER),
                        mode=Mode.SUBTRACT,
                    )
            extrude(amount=z_cap_bot - z_stem_bot)

            # Root fillet ONLY on the curved inward arc where stem meets Z=base_thickness
            if cfg.stem_root_fillet > 0:
                root_arcs = part.edges().filter_by(
                    lambda e, s=side, x0=px: (
                        abs(e.center().Z - cfg.base_thickness) < 0.05
                        and e.geom_type == GeomType.CIRCLE
                        and abs(e.center().X - x0) < cfg.post_dia
                        and abs(e.center().Y) < cfg.post_dia
                        and ((e.center().X - x0) * s) < -0.1
                    )
                )
                if root_arcs:
                    fillet(root_arcs, radius=cfg.stem_root_fillet)

            # Overhanging D-shaped cap (from Z=z_cap_bot to Z=z_cap_top)
            # Circle of dia=5.0 at px, clipped flat on outward side at px + side * hook_overhang
            with BuildSketch(Plane.XY.offset(z_cap_bot)) as cap_sk:
                with Locations((px, 0.0)):
                    Circle(r)
                flat_x = px + side * cfg.hook_overhang
                align_x = Align.MIN if side > 0 else Align.MAX
                with Locations((flat_x, 0.0)):
                    Rectangle(
                        cfg.post_dia + 2.0,
                        cfg.post_dia + 2.0,
                        align=(align_x, Align.CENTER),
                        mode=Mode.SUBTRACT,
                    )
            extrude(amount=cfg.cap_thickness)

            # Top cap perimeter fillet at Z = z_cap_top for smooth drop-in guidance
            if cfg.cap_top_fillet > 0:
                cap_top_edges = part.edges().filter_by(
                    lambda e, x0=px, zt=z_cap_top: (
                        abs(e.center().Z - zt) < 0.05
                        and abs(e.center().X - x0) < cfg.post_dia
                        and abs(e.center().Y) < cfg.post_dia
                    )
                )
                if cap_top_edges:
                    fillet(cap_top_edges, radius=cfg.cap_top_fillet)

            # 5. Cut OEM mold-relief / support-access pass-through D-hole
            # Occupies ONLY the outward half under the overhang (|X| > |px|), Z=0..base_thickness
            if cfg.include_mold_holes:
                hr = cfg.mold_hole_radius
                with BuildSketch(Plane.XY.offset(-0.1)) as hole_sk:
                    with Locations((px, 0.0)):
                        Circle(hr)
                    # Subtract inward side so straight wall aligns exactly at X = px
                    align_inward = Align.MAX if side > 0 else Align.MIN
                    with Locations((px, 0.0)):
                        Rectangle(
                            hr + 2.0,
                            2.0 * hr + 2.0,
                            align=(align_inward, Align.CENTER),
                            mode=Mode.SUBTRACT,
                        )
                extrude(amount=cfg.base_thickness + 0.2, mode=Mode.SUBTRACT)

    return _unwrap_solid(part.part)


def _make_plate_sketch_inline(cfg: MountConfig) -> None:
    """Populate the current active BuildSketch with the 67x19 curved-end silhouette."""
    Rectangle(cfg.length, cfg.width)
    Circle(cfg.end_curve_dia / 2.0, mode=Mode.INTERSECT)
    if cfg.corner_radius > 0:
        from build123d import BuildSketch as _BS
        sk = _BS._get_context()
        fillet(sk.vertices(), radius=cfg.corner_radius)


def export_shape_bundle(
    part: Solid,
    out_dir: Path,
    prefix: str,
    stl_tol: float = 0.01,
    stl_ang_tol: float = 0.05,
) -> tuple[Path, Path, Path]:
    """Export fine STL, native STEP, and 3MF for a single Solid."""
    out_dir.mkdir(parents=True, exist_ok=True)
    stl_path = out_dir / f"{prefix}.stl"
    step_path = out_dir / f"{prefix}.step"
    threemf_path = out_dir / f"{prefix}.3mf"

    export_stl(part, str(stl_path), tolerance=stl_tol, angular_tolerance=stl_ang_tol)
    export_step(part, str(step_path))

    mesher = Mesher()
    mesher.add_shape(part)
    mesher.write(str(threemf_path))

    for p in (stl_path, step_path, threemf_path):
        assert p.exists() and p.stat().st_size > 1000, f"Missing or empty export: {p}"

    return stl_path, step_path, threemf_path


def _ray_z_intervals(mesh: trimesh.Trimesh, x: float, y: float) -> list[tuple[float, float]]:
    """Return sorted solid Z-intervals along vertical ray at (x, y) using pure NumPy."""
    tris = mesh.triangles  # (N, 3, 3)
    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]

    # Quick 2D bounding-box filter in XY
    xmin = np.minimum(np.minimum(v0[:, 0], v1[:, 0]), v2[:, 0])
    xmax = np.maximum(np.maximum(v0[:, 0], v1[:, 0]), v2[:, 0])
    ymin = np.minimum(np.minimum(v0[:, 1], v1[:, 1]), v2[:, 1])
    ymax = np.maximum(np.maximum(v0[:, 1], v1[:, 1]), v2[:, 1])
    cand = (xmin <= x) & (x <= xmax) & (ymin <= y) & (y <= ymax)
    if not np.any(cand):
        return []

    v0, v1, v2 = v0[cand], v1[cand], v2[cand]
    # 2D barycentric coordinates of (x, y) in XY projection
    dx0, dy0 = v1[:, 0] - v0[:, 0], v1[:, 1] - v0[:, 1]
    dx1, dy1 = v2[:, 0] - v0[:, 0], v2[:, 1] - v0[:, 1]
    det = dx0 * dy1 - dx1 * dy0
    nondeg = np.abs(det) > 1e-12
    v0, v1, v2, det = v0[nondeg], v1[nondeg], v2[nondeg], det[nondeg]
    dx0, dy0 = dx0[nondeg], dy0[nondeg]
    dx1, dy1 = dx1[nondeg], dy1[nondeg]

    px, py = x - v0[:, 0], y - v0[:, 1]
    u = (px * dy1 - py * dx1) / det
    v = (dx0 * py - dy0 * px) / det
    eps = 1e-9
    hit = (u >= -eps) & (v >= -eps) & (u + v <= 1.0 + eps)
    if not np.any(hit):
        return []

    zs = v0[hit, 2] + u[hit] * (v1[hit, 2] - v0[hit, 2]) + v[hit] * (v2[hit, 2] - v0[hit, 2])
    zs = np.sort(zs)
    clean = [float(zs[0])]
    for z in zs[1:]:
        if z - clean[-1] > 1e-4:
            clean.append(float(z))
    return [(clean[i], clean[i + 1]) for i in range(0, len(clean) - 1, 2)]


def verify_mesh(stl_path: Path, cfg: MountConfig) -> trimesh.Trimesh:
    """Run watertightness, bounding-box, section, and hook-gap probes on the STL."""
    mesh = trimesh.load(str(stl_path), force="mesh")
    assert isinstance(mesh, trimesh.Trimesh), "Loaded geometry is not a single Trimesh"
    assert mesh.is_watertight, "Mesh is NOT watertight"
    assert mesh.is_winding_consistent, "Mesh winding is inconsistent"

    components = mesh.split(only_watertight=False)
    assert len(components) == 1, f"Expected 1 connected component, found {len(components)}"

    bmin, bmax = mesh.bounds
    dims = bmax - bmin
    expected = (cfg.length, cfg.width, cfg.total_height)
    for name, actual, target in zip(("X", "Y", "Z"), dims, expected):
        assert abs(actual - target) < 0.05, f"{name} dim {actual:.3f} != {target:.3f}"
    assert abs(bmin[2]) < 0.02, f"Min Z {bmin[2]:.4f} != 0.0"

    # Probe 1: Edge thickness at (0, 9.2) == base_thickness (2.00 mm)
    edge_iv = _ray_z_intervals(mesh, 0.0, cfg.width / 2.0 - 0.3)
    assert len(edge_iv) == 1 and abs(edge_iv[0][1] - cfg.base_thickness) < 0.03, (
        f"Unexpected edge Z intervals at (0, 9.2): {edge_iv}"
    )

    # Probe 2 & 3: Post total height and hook overhang cavity for both sides
    for side in (-1.0, 1.0):
        px = side * cfg.post_center_x
        # Inside stem + cap (slightly inward of px so ray hits solid stem + cap)
        stem_iv = _ray_z_intervals(mesh, px - side * 0.8, 0.0)
        assert len(stem_iv) == 1 and abs(stem_iv[0][1] - cfg.total_height) < 0.03, (
            f"Unexpected post stem+cap Z intervals at side={side}: {stem_iv}"
        )

        # Under overhang at px + side * 0.75 (halfway across 1.5 mm hook overhang)
        overhang_x = px + side * (cfg.hook_overhang * 0.5)
        ov_iv = _ray_z_intervals(mesh, overhang_x, 0.0)
        z_cap_bot = cfg.base_thickness + cfg.hook_gap
        if cfg.include_mold_holes:
            # Expect ONLY the cap [3.5, 5.0] because mold hole goes through base
            assert len(ov_iv) == 1, f"Expected 1 interval (cap only) under overhang, got {ov_iv}"
            assert abs(ov_iv[0][0] - z_cap_bot) < 0.03 and abs(ov_iv[0][1] - cfg.total_height) < 0.03, (
                f"Overhang cap interval mismatch: {ov_iv}"
            )
        else:
            # Expect base [0, 2.0] and cap [3.5, 5.0]
            assert len(ov_iv) == 2, f"Expected 2 intervals (base + cap) under overhang, got {ov_iv}"
            assert abs(ov_iv[0][1] - cfg.base_thickness) < 0.03
            assert abs(ov_iv[1][0] - z_cap_bot) < 0.03 and abs(ov_iv[1][1] - cfg.total_height) < 0.03

    # Probe 4: Post cap cross-section at Z = base + hook_gap + cap_thickness/2
    z_cap_mid = cfg.base_thickness + cfg.hook_gap + cfg.cap_thickness * 0.5
    sec_cap = mesh.section(plane_origin=[0, 0, z_cap_mid], plane_normal=[0, 0, 1])
    assert sec_cap is not None
    verts_cap = sec_cap.vertices
    for side in (-1.0, 1.0):
        mask = (verts_cap[:, 0] * side) > 10.0
        sub = verts_cap[mask]
        x_span = sub[:, 0].max() - sub[:, 0].min()
        y_span = sub[:, 1].max() - sub[:, 1].min()
        assert abs(x_span - cfg.post_depth) < 0.06, f"Cap X span {x_span:.3f} != {cfg.post_depth}"
        assert abs(y_span - cfg.post_dia) < 0.06, f"Cap Y span {y_span:.3f} != {cfg.post_dia}"

    # Probe 5: Stem cross-section at Z = base + hook_gap/2
    z_stem_mid = cfg.base_thickness + cfg.hook_gap * 0.5
    sec_stem = mesh.section(plane_origin=[0, 0, z_stem_mid], plane_normal=[0, 0, 1])
    assert sec_stem is not None
    verts_stem = sec_stem.vertices
    for side in (-1.0, 1.0):
        mask = (verts_stem[:, 0] * side) > 10.0
        sub = verts_stem[mask]
        x_span = sub[:, 0].max() - sub[:, 0].min()
        y_span = sub[:, 1].max() - sub[:, 1].min()
        assert abs(x_span - cfg.post_radius) < 0.06, f"Stem X span {x_span:.3f} != {cfg.post_radius}"
        assert abs(y_span - cfg.post_dia) < 0.06, f"Stem Y span {y_span:.3f} != {cfg.post_dia}"

    vol_cm3 = mesh.volume / 1000.0
    print(f"Mesh Verification PASSED: {stl_path.name}")
    print(f"  Watertight: {mesh.is_watertight}, Winding consistent: {mesh.is_winding_consistent}")
    print(f"  Components: {len(components)}, Faces: {len(mesh.faces):,}")
    print(f"  Bounds Z: [{bmin[2]:.3f}, {bmax[2]:.3f}] mm | Dims: {dims[0]:.2f} x {dims[1]:.2f} x {dims[2]:.2f} mm")
    print(f"  Solid Volume: {vol_cm3:.2f} cm^3 (~{vol_cm3 * 1.27:.2f} g PETG / ~{vol_cm3 * 1.24:.2f} g PLA at 100% infill)")
    print(f"  Probes PASSED: edge={edge_iv[0][1]:.2f} mm, hook gap={cfg.hook_gap:.2f} mm, cap={cfg.cap_thickness:.2f} mm")
    return mesh


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Generate Feit OneSync puck light mount CAD files.")
    p.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent)
    p.add_argument("--prefix", default="feit_puck_light_mount")
    p.add_argument("--post-spacing", type=float, default=49.5, help="Post cylinder center spacing in mm (default: 49.5)")
    p.add_argument("--hook-gap", type=float, default=1.5, help="Hook undercut gap between base and cap in mm (default: 1.5)")
    p.add_argument("--cap-thickness", type=float, default=1.5, help="Hook cap thickness in mm (default: 1.5)")
    p.add_argument("--base-thickness", type=float, default=2.0, help="Base plate thickness in mm (default: 2.0)")
    p.add_argument("--post-dia", type=float, default=5.0, help="Post diameter (Y width) in mm (default: 5.0)")
    p.add_argument("--post-depth", type=float, default=4.0, help="Post cap depth (X span) in mm (default: 4.0)")
    p.add_argument("--screw-spacing", type=float, default=30.0, help="Mounting screw center spacing in mm (default: 30.0)")
    p.add_argument("--no-mold-holes", action="store_true", help="Omit D-shaped pass-through holes under hook overhangs")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    cfg = MountConfig(
        post_spacing=args.post_spacing,
        hook_gap=args.hook_gap,
        cap_thickness=args.cap_thickness,
        base_thickness=args.base_thickness,
        post_dia=args.post_dia,
        post_depth=args.post_depth,
        screw_spacing=args.screw_spacing,
        include_mold_holes=not args.no_mold_holes,
    )

    mount = build_mount(cfg)
    stl_path, step_path, threemf_path = export_shape_bundle(
        mount,
        args.out_dir,
        args.prefix,
        stl_tol=0.01,
        stl_ang_tol=0.05,
    )
    verify_mesh(stl_path, cfg)
    print(f"Exported:\n  {stl_path}\n  {step_path}\n  {threemf_path}")


if __name__ == "__main__":
    main()
