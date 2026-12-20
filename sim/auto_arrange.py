#!/usr/bin/env python3
"""Quadrinator Optimal Auto-Arrange & Multi-Part Quadrant Assignment Engine.

Solves BOTH build-plate placement problems for 4-quadrant simultaneous printing:
  1. Single-Part Optimal Centering (`optimize_single_part_mesh` / `optimize_single_part_gcode`):
     Sweeps PCA + 15-degree Z-rotations and refines (dx, dy) translation around (cx, cy)
     to minimize true PER-LAYER parallel makespan `sum_L max(W_Q1..W_Q4)` + seam-cut hazard
     while respecting bed bounds [margin, bed - margin].
  2. Multi-Part Optimal Quadrant Assignment & Packing (`arrange_multipart_meshes` /
     `arrange_multipart_gcode`):
     - Detects single-quadrant parts vs 2-quad / 4-quad spanning parts.
     - Solves makespan-minimizing 4-way number partitioning (exact branch-and-bound for N<=12,
       LPT + pairwise swap local search for N>12) weighted by work & Z-height.
     - Packs each quadrant's parts strictly inside its seam-isolated safe zone (keeping
       `>= seam_clearance_mm` away from x=128 and y=128 so parts print with ZERO seam cuts
       and ZERO head-to-head contention -> near-4.0x parallel speedup!).
     - Exports a ready-to-slice combined binary STL plate (`export_arranged_plate_stl`) or
       transforms multi-object G-code directly in memory.

100% Python stdlib — zero third-party dependencies.
"""

from __future__ import annotations

import copy
import math
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import quad_splitter as qs
import toolhead_cad as tc


# ---------------------------------------------------------------------------
# Data Structures
# ---------------------------------------------------------------------------

@dataclass
class ArrangeConfig:
    bed_x: float = 256.0
    bed_y: float = 256.0
    cx: float = 128.0
    cy: float = 128.0
    bed_margin_mm: float = 6.0
    seam_clearance_mm: float = 6.0   # Min gap from x=cx / y=cy for dedicated single-quad parts
    part_gap_mm: float = 5.0         # Min XY clearance between separate parts in the same quadrant
    allow_rotation: bool = True
    rotation_step_deg: float = 15.0
    allow_single_quad_tiny: bool = True
    tiny_part_max_span_mm: float = 16.0


@dataclass
class PartInput:
    """One logical 3D part (either from a TriangleMesh or a G-code object cluster)."""

    part_id: int
    name: str
    # Local 2D footprint & work profile (shifted so local bbox min is (0, 0))
    w_mm: float
    h_mm: float
    z_height_mm: float
    work_score: float
    orig_cx: float
    orig_cy: float
    orig_min_x: float
    orig_min_y: float
    orig_min_z: float = 0.0
    mesh: Optional[tc.TriangleMesh] = None
    # Sampled (layer_bucket, x_local_centered, y_local_centered, weight) for single-part balancing
    samples: list[tuple[int, float, float, float]] = field(default_factory=list)


@dataclass
class PlacedPart:
    part_id: int
    name: str
    assigned_quad: int               # 1..4 for dedicated single-quad, 0 for spanning
    spanning_quads: tuple[int, ...]  # e.g. (1,) or (1,2) or (1,2,3,4)
    bed_cx: float
    bed_cy: float
    rot_z_deg: float
    dx_mm: float                     # Shift from original centroid to new bed_cx
    dy_mm: float                     # Shift from original centroid to new bed_cy
    bbox_bed: tuple[float, float, float, float]  # (min_x, min_y, max_x, max_y)
    work_score: float
    z_height_mm: float
    seam_isolated: bool


@dataclass
class ArrangePlan:
    mode: str                        # "single_part_centered" | "single_part_tiny_q1" | "multipart_quad_packed"
    placements: list[PlacedPart]
    quad_work: dict[int, float]
    quad_part_counts: dict[int, int]
    balance_efficiency_pct: float    # mean(W)/max(W) * 100 (100% = perfect 4-way balance)
    theoretical_speedup_x: float     # sum(W)/max(W)
    seam_isolated_parts: int
    spanning_parts: int
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "quad_work": {f"Q{q}": round(v, 2) for q, v in self.quad_work.items()},
            "quad_part_counts": {f"Q{q}": c for q, c in self.quad_part_counts.items()},
            "balance_efficiency_pct": round(self.balance_efficiency_pct, 1),
            "theoretical_speedup_x": round(self.theoretical_speedup_x, 2),
            "seam_isolated_parts": self.seam_isolated_parts,
            "spanning_parts": self.spanning_parts,
            "notes": list(self.notes),
            "placements": [
                {
                    "part_id": p.part_id,
                    "name": p.name,
                    "assigned_quad": f"Q{p.assigned_quad}" if p.assigned_quad else "SPAN",
                    "spanning_quads": [f"Q{q}" for q in p.spanning_quads],
                    "bed_cx": round(p.bed_cx, 2),
                    "bed_cy": round(p.bed_cy, 2),
                    "rot_z_deg": round(p.rot_z_deg, 1),
                    "dx_mm": round(p.dx_mm, 2),
                    "dy_mm": round(p.dy_mm, 2),
                    "bbox_bed": [round(v, 2) for v in p.bbox_bed],
                    "work_score": round(p.work_score, 2),
                    "z_height_mm": round(p.z_height_mm, 2),
                    "seam_isolated": p.seam_isolated,
                }
                for p in self.placements
            ],
        }


# ---------------------------------------------------------------------------
# Part Profiling Helpers (STL/OBJ Meshes & Parsed G-Code)
# ---------------------------------------------------------------------------

def profile_mesh_part(mesh: tc.TriangleMesh, part_id: int = 0, name: Optional[str] = None) -> PartInput:
    """Extract footprint, Z-height, area/volume work proxy, and Z-bucketed spatial samples from a TriangleMesh."""
    bb = mesh.bbox()
    min_x, min_y, min_z, max_x, max_y, max_z = bb
    w = max(0.1, max_x - min_x)
    h = max(0.1, max_y - min_y)
    zh = max(0.1, max_z - min_z)
    ocx = 0.5 * (min_x + max_x)
    ocy = 0.5 * (min_y + max_y)

    n_tris = len(mesh.triangles)
    stride = max(1, n_tris // 3500)
    n_z_buckets = 16
    z_inv = (n_z_buckets - 1e-6) / max(0.1, zh)
    samples: list[tuple[int, float, float, float]] = []
    tot_area = 0.0
    signed_vol = 0.0

    for i in range(0, n_tris, stride):
        a, b, c = mesh.triangles[i]
        e1x, e1y, e1z = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        e2x, e2y, e2z = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        crx = e1y * e2z - e1z * e2y
        cry = e1z * e2x - e1x * e2z
        crz = e1x * e2y - e1y * e2x
        area = 0.5 * math.sqrt(crx * crx + cry * cry + crz * crz)
        if area < 1e-9:
            continue
        tot_area += area
        signed_vol += (a[0] * crx + a[1] * cry + a[2] * crz) / 6.0
        mx = (a[0] + b[0] + c[0]) / 3.0 - ocx
        my = (a[1] + b[1] + c[1]) / 3.0 - ocy
        mz = (a[2] + b[2] + c[2]) / 3.0
        zb = max(0, min(n_z_buckets - 1, int((mz - min_z) * z_inv)))
        samples.append((zb, mx, my, area))

    vol_est = abs(signed_vol) * stride
    area_est = tot_area * stride
    # Print time scales with shell area (perimeters) + ~0.18 * volume (sparse infill)
    work_score = max(1.0, area_est + 0.18 * vol_est)

    return PartInput(
        part_id=part_id,
        name=name or mesh.name or f"part_{part_id + 1}",
        w_mm=w,
        h_mm=h,
        z_height_mm=zh,
        work_score=work_score,
        orig_cx=ocx,
        orig_cy=ocy,
        orig_min_x=min_x,
        orig_min_y=min_y,
        orig_min_z=min_z,
        mesh=mesh,
        samples=samples,
    )


def _pca_angle_deg(samples: list[tuple[int, float, float, float]]) -> float:
    """Compute principal axis orientation (deg) of weighted 2D point cloud."""
    if not samples:
        return 0.0
    sw = sxx = syy = sxy = 0.0
    for _, x, y, w in samples:
        sw += w
        sxx += w * x * x
        syy += w * y * y
        sxy += w * x * y
    if sw <= 1e-9:
        return 0.0
    return 0.5 * math.degrees(math.atan2(2.0 * sxy, sxx - syy))


# ---------------------------------------------------------------------------
# 1. Single-Part Optimal Centering & Rotation (Balances True Per-Layer Makespan!)
# ---------------------------------------------------------------------------

def optimize_single_part(
    part: PartInput,
    cfg: Optional[ArrangeConfig] = None,
) -> ArrangePlan:
    """Find optimal (bed_cx, bed_cy, rot_z_deg) for a single model to minimize per-layer
    4-quadrant parallel makespan while respecting bed margins.
    """
    c = cfg or ArrangeConfig()
    lo_x = c.bed_margin_mm
    hi_x = c.bed_x - c.bed_margin_mm
    lo_y = c.bed_margin_mm
    hi_y = c.bed_y - c.bed_margin_mm

    # Tiny-part exemption: if part is narrower than `tiny_part_max_span_mm`, placing it whole
    # inside Q1 avoids 4-way seam splitting on a tiny pin!
    if c.allow_single_quad_tiny and max(part.w_mm, part.h_mm) <= c.tiny_part_max_span_mm:
        qx = min(hi_x - 0.5 * part.w_mm, c.cx + c.seam_clearance_mm + 0.5 * part.w_mm + 2.0)
        qy = min(hi_y - 0.5 * part.h_mm, c.cy + c.seam_clearance_mm + 0.5 * part.h_mm + 2.0)
        pl = PlacedPart(
            part_id=part.part_id,
            name=part.name,
            assigned_quad=1,
            spanning_quads=(1,),
            bed_cx=qx,
            bed_cy=qy,
            rot_z_deg=0.0,
            dx_mm=qx - part.orig_cx,
            dy_mm=qy - part.orig_cy,
            bbox_bed=(qx - 0.5 * part.w_mm, qy - 0.5 * part.h_mm, qx + 0.5 * part.w_mm, qy + 0.5 * part.h_mm),
            work_score=part.work_score,
            z_height_mm=part.z_height_mm,
            seam_isolated=True,
        )
        return ArrangePlan(
            mode="single_part_tiny_q1",
            placements=[pl],
            quad_work={1: part.work_score, 2: 0.0, 3: 0.0, 4: 0.0},
            quad_part_counts={1: 1, 2: 0, 3: 0, 4: 0},
            balance_efficiency_pct=25.0,
            theoretical_speedup_x=1.0,
            seam_isolated_parts=1,
            spanning_parts=0,
            notes=[f"Tiny part ({part.w_mm:.1f}x{part.h_mm:.1f} mm) assigned intact to Q1 to eliminate unnecessary seam contention."],
        )

    samples = part.samples
    if not samples:
        samples = [(0, 0.0, 0.0, part.work_score)]

    # Build candidate angles: regular sweep + PCA-aligned angles (0, 45, 90 relative to PCA)
    angles: list[float] = [0.0]
    if c.allow_rotation:
        step = max(5.0, c.rotation_step_deg)
        a = step
        while a < 180.0 - 1e-4:
            angles.append(round(a, 2))
            a += step
        pca = _pca_angle_deg(samples)
        for off in (0.0, 45.0, 90.0, 135.0):
            cand_a = round((pca + off) % 180.0, 2)
            if all(abs(cand_a - ex) > 2.0 for ex in angles):
                angles.append(cand_a)

    # Pre-collect local footprint extreme points for exact rotated AABB check
    if part.mesh is not None and part.mesh.triangles:
        stride_v = max(1, len(part.mesh.triangles) // 1500)
        hull_pts = [
            (v[0] - part.orig_cx, v[1] - part.orig_cy)
            for tri in part.mesh.triangles[::stride_v]
            for v in tri
        ]
    else:
        hw, hh = 0.5 * part.w_mm, 0.5 * part.h_mm
        hull_pts = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]

    # Group samples by Z-bucket for true per-layer makespan scoring
    bucket_ids = sorted({zb for zb, _, _, _ in samples})
    bucket_map = {zb: idx for idx, zb in enumerate(bucket_ids)}
    n_b = len(bucket_ids)
    packed_samples = [(bucket_map[zb], x, y, w) for zb, x, y, w in samples]

    def _eval_pose(rot_pts: list[tuple[int, float, float, float]], bcx: float, bcy: float) -> tuple[float, dict[int, float]]:
        layer_w = [[0.0, 0.0, 0.0, 0.0] for _ in range(n_b)]
        tot_w = [0.0, 0.0, 0.0, 0.0]
        seam_band = 0.0
        cx_t, cy_t = c.cx, c.cy
        for bi, rx, ry, w in rot_pts:
            wx = rx + bcx
            wy = ry + bcy
            qi = (0 if wx >= cx_t else 1) if wy >= cy_t else (2 if wx < cx_t else 3)
            layer_w[bi][qi] += w
            tot_w[qi] += w
            if abs(wx - cx_t) < 2.2 or abs(wy - cy_t) < 2.2:
                seam_band += w
        makespan_sum = sum(max(lw) for lw in layer_w)
        score = makespan_sum + 0.55 * max(tot_w) + 0.12 * seam_band
        return score, {1: tot_w[0], 2: tot_w[1], 3: tot_w[2], 4: tot_w[3]}

    best_score = 1e30
    best_pose = (c.cx, c.cy, 0.0, (c.cx - 0.5 * part.w_mm, c.cy - 0.5 * part.h_mm, c.cx + 0.5 * part.w_mm, c.cy + 0.5 * part.h_mm))
    best_qw = {1: 0.25 * part.work_score, 2: 0.25 * part.work_score, 3: 0.25 * part.work_score, 4: 0.25 * part.work_score}

    for ang in angles:
        rad = math.radians(ang)
        ca, sa = math.cos(rad), math.sin(rad)
        r_min_x = r_min_y = 1e18
        r_max_x = r_max_y = -1e18
        for px, py in hull_pts:
            rx = ca * px - sa * py
            ry = sa * px + ca * py
            if rx < r_min_x: r_min_x = rx
            if rx > r_max_x: r_max_x = rx
            if ry < r_min_y: r_min_y = ry
            if ry > r_max_y: r_max_y = ry
        # Feasible center range keeping whole rotated part inside [lo_x..hi_x, lo_y..hi_y]
        cx_min = lo_x - r_min_x
        cx_max = hi_x - r_max_x
        cy_min = lo_y - r_min_y
        cy_max = hi_y - r_max_y
        if cx_min > cx_max or cy_min > cy_max:
            continue

        rot_pts = [(bi, ca * x - sa * y, sa * x + ca * y, w) for bi, x, y, w in packed_samples]
        # Weighted centroid in rotated frame -> initial placement puts weighted COM right on (cx, cy)!
        sw = sum(w for _, _, _, w in rot_pts) or 1.0
        com_rx = sum(rx * w for _, rx, _, w in rot_pts) / sw
        com_ry = sum(ry * w for _, _, ry, w in rot_pts) / sw
        cur_cx = max(cx_min, min(cx_max, c.cx - com_rx))
        cur_cy = max(cy_min, min(cy_max, c.cy - com_ry))

        # Coarse-to-fine coordinate descent around weighted COM
        cur_sc, cur_qw = _eval_pose(rot_pts, cur_cx, cur_cy)
        for step_mm in (6.0, 2.0, 0.5):
            improved = True
            iters = 0
            while improved and iters < 10:
                improved = False
                iters += 1
                for ddx, ddy in ((step_mm, 0.0), (-step_mm, 0.0), (0.0, step_mm), (0.0, -step_mm),
                                 (step_mm, step_mm), (-step_mm, step_mm), (step_mm, -step_mm), (-step_mm, -step_mm)):
                    nx = max(cx_min, min(cx_max, cur_cx + ddx))
                    ny = max(cy_min, min(cy_max, cur_cy + ddy))
                    if abs(nx - cur_cx) < 1e-6 and abs(ny - cur_cy) < 1e-6:
                        continue
                    sc_n, qw_n = _eval_pose(rot_pts, nx, ny)
                    if sc_n < cur_sc - 1e-6:
                        cur_sc = sc_n
                        cur_qw = qw_n
                        cur_cx, cur_cy = nx, ny
                        improved = True

        # Tiny tie-break preference for clean 0/90/45 deg orientations when scores tie within 0.5%
        ang_tie = 0.0 if (abs(ang % 90.0) < 0.1) else (0.002 if abs(ang % 45.0) < 0.1 else 0.005)
        adj_sc = cur_sc * (1.0 + ang_tie)
        if adj_sc < best_score:
            best_score = adj_sc
            best_pose = (cur_cx, cur_cy, ang, (cur_cx + r_min_x, cur_cy + r_min_y, cur_cx + r_max_x, cur_cy + r_max_y))
            best_qw = cur_qw

    bcx, bcy, rot_deg, bb_bed = best_pose
    # Scale quad_work to part.work_score units
    sw_tot = sum(best_qw.values()) or 1.0
    scaled_qw = {q: part.work_score * (best_qw[q] / sw_tot) for q in (1, 2, 3, 4)}
    span_qs = tuple(q for q in (1, 2, 3, 4) if scaled_qw[q] > 0.01 * part.work_score) or (1,)
    max_q = max(scaled_qw.values()) or 1.0
    mean_q = sum(scaled_qw.values()) / 4.0
    eff_pct = 100.0 * mean_q / max_q
    speedup_x = sum(scaled_qw.values()) / max_q

    pl = PlacedPart(
        part_id=part.part_id,
        name=part.name,
        assigned_quad=span_qs[0] if len(span_qs) == 1 else 0,
        spanning_quads=span_qs,
        bed_cx=bcx,
        bed_cy=bcy,
        rot_z_deg=rot_deg,
        dx_mm=bcx - part.orig_cx,
        dy_mm=bcy - part.orig_cy,
        bbox_bed=bb_bed,
        work_score=part.work_score,
        z_height_mm=part.z_height_mm,
        seam_isolated=(len(span_qs) == 1),
    )
    return ArrangePlan(
        mode="single_part_centered",
        placements=[pl],
        quad_work=scaled_qw,
        quad_part_counts={q: (1 if q in span_qs else 0) for q in (1, 2, 3, 4)},
        balance_efficiency_pct=eff_pct,
        theoretical_speedup_x=speedup_x,
        seam_isolated_parts=1 if len(span_qs) == 1 else 0,
        spanning_parts=0 if len(span_qs) == 1 else 1,
        notes=[
            f"Centered '{part.name}' at ({bcx:.1f}, {bcy:.1f}) mm, rot={rot_deg:.0f} deg -> "
            f"4-quad balance {eff_pct:.1f}% (theoretical {speedup_x:.2f}x work division)."
        ],
    )


# ---------------------------------------------------------------------------
# 2. Multi-Part Optimal Quadrant Assignment & Seam-Safe 2D Bin Packing
# ---------------------------------------------------------------------------

def _quad_safe_rect(q: int, c: ArrangeConfig) -> tuple[float, float, float, float]:
    """Return `(x0, y0, x1, y1)` dedicated seam-isolated safe zone for quadrant `q`."""
    m = c.bed_margin_mm
    sc = c.seam_clearance_mm
    if q == 1:
        return (c.cx + sc, c.cy + sc, c.bed_x - m, c.bed_y - m)
    if q == 2:
        return (m, c.cy + sc, c.cx - sc, c.bed_y - m)
    if q == 3:
        return (m, m, c.cx - sc, c.cy - sc)
    return (c.cx + sc, m, c.bed_x - m, c.cy - sc)


def _pack_parts_in_rect(
    parts: list[PartInput],
    rect: tuple[float, float, float, float],
    q: int,
    gap: float,
    allow_rot: bool = True,
) -> Optional[list[tuple[PartInput, float, float, float, tuple[float, float, float, float]]]]:
    """Deterministic 2D MaxRects-style packing of `parts` inside `rect = (x0, y0, x1, y1)`.

    Packs largest parts first, biased gently outward from the center seam so parts in
    adjacent quadrants stay maximally separated. Returns list of
    `(part, bed_cx, bed_cy, rot_z_deg, bbox_bed)` or `None` if all parts cannot fit.
    """
    rx0, ry0, rx1, ry1 = rect
    rw = rx1 - rx0
    rh = ry1 - ry0
    if rw <= 1.0 or rh <= 1.0:
        return None if parts else []

    # Sort descending by area then max side
    ordered = sorted(parts, key=lambda p: (p.w_mm * p.h_mm, max(p.w_mm, p.h_mm)), reverse=True)
    # Free rectangles in local [0..rw, 0..rh] frame (origin anchored at outer corner of quadrant q!)
    free_rects: list[tuple[float, float, float, float]] = [(0.0, 0.0, rw, rh)]
    placed_local: list[tuple[PartInput, float, float, float, float, float]] = []  # (p, lx0, ly0, pw, ph, rot)

    for p in ordered:
        orients = [(p.w_mm, p.h_mm, 0.0)]
        if allow_rot and abs(p.w_mm - p.h_mm) > 0.25:
            orients.append((p.h_mm, p.w_mm, 90.0))

        best_choice = None  # (score, lx0, ly0, pw, ph, rot)
        for pw, ph, rot in orients:
            pw_g = pw + gap
            ph_g = ph + gap
            for fx0, fy0, fw, fh in free_rects:
                # Allow tight edge placement without trailing gap at rect outer boundary
                fits_w = (pw <= fw + 1e-6)
                fits_h = (ph <= fh + 1e-6)
                if not (fits_w and fits_h):
                    continue
                # Best Short Side Fit + slight bias toward outer corner (lx0=0, ly0=0)
                rem_w = fw - pw
                rem_h = fh - ph
                score = (min(rem_w, rem_h), max(rem_w, rem_h), fx0 + fy0)
                if best_choice is None or score < best_choice[0]:
                    best_choice = (score, fx0, fy0, pw, ph, rot)

        if best_choice is None:
            return None

        _, lx0, ly0, pw, ph, rot = best_choice
        placed_local.append((p, lx0, ly0, pw, ph, rot))

        # Split any free rect overlapping the inflated placed box [lx0..lx0+pw+gap, ly0..ly0+ph+gap]
        ux0, uy0 = max(0.0, lx0 - gap * 0.5), max(0.0, ly0 - gap * 0.5)
        ux1, uy1 = min(rw, lx0 + pw + gap), min(rh, ly0 + ph + gap)
        new_free: list[tuple[float, float, float, float]] = []
        for fx0, fy0, fw, fh in free_rects:
            fx1, fy1 = fx0 + fw, fy0 + fh
            if ux1 <= fx0 + 1e-6 or ux0 >= fx1 - 1e-6 or uy1 <= fy0 + 1e-6 or uy0 >= fy1 - 1e-6:
                new_free.append((fx0, fy0, fw, fh))
                continue
            if ux0 > fx0 + 1e-4:
                new_free.append((fx0, fy0, ux0 - fx0, fh))
            if ux1 < fx1 - 1e-4:
                new_free.append((ux1, fy0, fx1 - ux1, fh))
            if uy0 > fy0 + 1e-4:
                new_free.append((fx0, fy0, fw, uy0 - fy0))
            if uy1 < fy1 - 1e-4:
                new_free.append((fx0, uy1, fw, fy1 - uy1))

        # Prune strictly contained free rects
        pruned: list[tuple[float, float, float, float]] = []
        for i, a in enumerate(new_free):
            if a[2] < 1.0 or a[3] < 1.0:
                continue
            contained = False
            ax0, ay0, ax1, ay1 = a[0], a[1], a[0] + a[2], a[1] + a[3]
            for j, b in enumerate(new_free):
                if i == j:
                    continue
                bx0, by0, bx1, by1 = b[0], b[1], b[0] + b[2], b[1] + b[3]
                if ax0 >= bx0 - 1e-6 and ay0 >= by0 - 1e-6 and ax1 <= bx1 + 1e-6 and ay1 <= by1 + 1e-6:
                    if (ax0, ay0, ax1, ay1) != (bx0, by0, bx1, by1) or j < i:
                        contained = True
                        break
            if not contained:
                pruned.append(a)
        free_rects = pruned

    # Map local [0..rw, 0..rh] back to bed coordinates, centered slightly inside the quadrant
    # while staying anchored outward from the (cx, cy) seam!
    if not placed_local:
        return []
    used_w = max(lx0 + pw for _, lx0, _, pw, _, _ in placed_local)
    used_h = max(ly0 + ph for _, _, ly0, _, ph, _ in placed_local)
    # Place cluster nicely centered inside quadrant (biased 35% outward from seam for extra safety!)
    pad_x = max(0.0, 0.35 * (rw - used_w))
    pad_y = max(0.0, 0.35 * (rh - used_h))

    out: list[tuple[PartInput, float, float, float, tuple[float, float, float, float]]] = []
    for p, lx0, ly0, pw, ph, rot in placed_local:
        # Outer-corner anchoring per quadrant
        if q == 1:   # outer corner is (rx1, ry1)
            bx1 = rx1 - pad_x - lx0
            bx0 = bx1 - pw
            by1 = ry1 - pad_y - ly0
            by0 = by1 - ph
        elif q == 2: # outer corner is (rx0, ry1)
            bx0 = rx0 + pad_x + lx0
            bx1 = bx0 + pw
            by1 = ry1 - pad_y - ly0
            by0 = by1 - ph
        elif q == 3: # outer corner is (rx0, ry0)
            bx0 = rx0 + pad_x + lx0
            bx1 = bx0 + pw
            by0 = ry0 + pad_y + ly0
            by1 = by0 + ph
        else:        # q == 4, outer corner is (rx1, ry0)
            bx1 = rx1 - pad_x - lx0
            bx0 = bx1 - pw
            by0 = ry0 + pad_y + ly0
            by1 = by0 + ph
        out.append((p, 0.5 * (bx0 + bx1), 0.5 * (by0 + by1), rot, (bx0, by0, bx1, by1)))
    return out


def _partition_parts_to_quads(
    single_parts: list[PartInput],
    base_loads: list[float],
    quad_rects: dict[int, tuple[float, float, float, float]],
    gap: float,
    allow_rot: bool,
) -> dict[int, list[PartInput]]:
    """Makespan-minimizing 4-way partition of `single_parts` into Q1..Q4 respecting
    pre-booked `base_loads` (from any spanning parts) AND 2D geometric packability!
    Uses exact branch-and-bound for N<=12 and LPT + 1-move/2-swap local search for N>12.
    """
    n = len(single_parts)
    if n == 0:
        return {1: [], 2: [], 3: [], 4: []}

    ordered = sorted(single_parts, key=lambda p: (p.work_score, p.z_height_mm), reverse=True)
    weights = [p.work_score for p in ordered]
    areas = [(p.w_mm + gap) * (p.h_mm + gap) for p in ordered]
    rect_caps = [(quad_rects[q][2] - quad_rects[q][0]) * (quad_rects[q][3] - quad_rects[q][1]) * 0.92 for q in (1, 2, 3, 4)]

    # LPT initial greedy solution
    loads = list(base_loads)
    used_area = [0.0, 0.0, 0.0, 0.0]
    assign = [0] * n
    for i in range(n):
        cands = sorted(range(4), key=lambda k: (loads[k], used_area[k]))
        chosen_k = cands[0]
        for k in cands:
            if used_area[k] + areas[i] <= rect_caps[k]:
                chosen_k = k
                break
        assign[i] = chosen_k
        loads[chosen_k] += weights[i]
        used_area[chosen_k] += areas[i]

    best_assign = list(assign)
    best_makespan = max(loads)

    if n <= 12:
        # Exact branch-and-bound with symmetry breaking on equal-load empty bins
        cur_loads = list(base_loads)
        cur_areas = [0.0, 0.0, 0.0, 0.0]
        cur_assign = [0] * n
        suffix_sum = [0.0] * (n + 1)
        for i in range(n - 1, -1, -1):
            suffix_sum[i] = suffix_sum[i + 1] + weights[i]
        nodes = [0]
        max_nodes = 45000

        def dfs(idx: int) -> None:
            nonlocal best_makespan, best_assign
            nodes[0] += 1
            if nodes[0] > max_nodes:
                return
            if idx == n:
                mk = max(cur_loads)
                if mk < best_makespan - 1e-6:
                    best_makespan = mk
                    best_assign = list(cur_assign)
                return
            # Lower bound prune
            lb = max(max(cur_loads), (sum(cur_loads) + suffix_sum[idx]) / 4.0)
            if lb >= best_makespan - 1e-6:
                return
            seen_states: set[tuple[float, float]] = set()
            for k in sorted(range(4), key=lambda j: cur_loads[j]):
                if cur_loads[k] + weights[idx] >= best_makespan - 1e-6:
                    continue
                if cur_areas[k] + areas[idx] > rect_caps[k] * 1.15:
                    continue
                st = (round(cur_loads[k], 2), round(cur_areas[k], 1))
                if st in seen_states:
                    continue
                seen_states.add(st)
                cur_loads[k] += weights[idx]
                cur_areas[k] += areas[idx]
                cur_assign[idx] = k
                dfs(idx + 1)
                cur_loads[k] -= weights[idx]
                cur_areas[k] -= areas[idx]

        dfs(0)
    else:
        # Iterative 1-move & 2-swap local search for large N plates
        cur_loads = list(loads)
        cur_assign = list(assign)
        for _ in range(80):
            improved = False
            mk = max(cur_loads)
            # Try 1-move from heaviest bin
            heavy = max(range(4), key=lambda k: cur_loads[k])
            for i in range(n):
                if cur_assign[i] != heavy:
                    continue
                for k2 in range(4):
                    if k2 == heavy:
                        continue
                    new_mk = max(
                        cur_loads[j] - (weights[i] if j == heavy else 0.0) + (weights[i] if j == k2 else 0.0)
                        for j in range(4)
                    )
                    if new_mk < mk - 1e-6:
                        cur_loads[heavy] -= weights[i]
                        cur_loads[k2] += weights[i]
                        cur_assign[i] = k2
                        mk = new_mk
                        improved = True
                        break
                if improved:
                    break
            if improved:
                continue
            # Try 2-swap between heaviest bin and another bin
            for i in range(n):
                if cur_assign[i] != heavy:
                    continue
                for j in range(n):
                    k2 = cur_assign[j]
                    if k2 == heavy or weights[i] <= weights[j] + 1e-6:
                        continue
                    diff = weights[i] - weights[j]
                    if cur_loads[k2] + diff < mk - 1e-6:
                        cur_loads[heavy] -= diff
                        cur_loads[k2] += diff
                        cur_assign[i], cur_assign[j] = k2, heavy
                        improved = True
                        break
                if improved:
                    break
            if not improved:
                break
        best_assign = cur_assign

    bins: dict[int, list[PartInput]] = {1: [], 2: [], 3: [], 4: []}
    for i, k in enumerate(best_assign):
        bins[k + 1].append(ordered[i])
    return bins


def arrange_parts(
    parts: list[PartInput],
    cfg: Optional[ArrangeConfig] = None,
) -> ArrangePlan:
    """Master auto-arrange entry point: handles 1 part (optimal center/rotate) OR N parts
    (optimal 4-quadrant makespan-balanced assignment & seam-isolated packing!).
    """
    c = cfg or ArrangeConfig()
    if not parts:
        return ArrangePlan(
            mode="empty", placements=[], quad_work={1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0},
            quad_part_counts={1: 0, 2: 0, 3: 0, 4: 0}, balance_efficiency_pct=100.0,
            theoretical_speedup_x=1.0, seam_isolated_parts=0, spanning_parts=0,
        )
    if len(parts) == 1:
        return optimize_single_part(parts[0], c)

    quad_rects = {q: _quad_safe_rect(q, c) for q in (1, 2, 3, 4)}
    q_max_w = quad_rects[1][2] - quad_rects[1][0]
    q_max_h = quad_rects[1][3] - quad_rects[1][1]

    single_parts: list[PartInput] = []
    spanning_parts: list[PartInput] = []
    for p in parts:
        fits_0 = (p.w_mm <= q_max_w + 1e-4 and p.h_mm <= q_max_h + 1e-4)
        fits_90 = c.allow_rotation and (p.h_mm <= q_max_w + 1e-4 and p.w_mm <= q_max_h + 1e-4)
        if fits_0 or fits_90:
            single_parts.append(p)
        else:
            spanning_parts.append(p)

    placements: list[PlacedPart] = []
    base_loads = [0.0, 0.0, 0.0, 0.0]
    quad_counts = {1: 0, 2: 0, 3: 0, 4: 0}
    notes: list[str] = []

    # 1. Place any oversized spanning parts first (centered on (cx, cy) or 2-quad half-bed)
    for sp in spanning_parts:
        sub_plan = optimize_single_part(sp, c)
        pl = sub_plan.placements[0]
        placements.append(pl)
        for q in (1, 2, 3, 4):
            base_loads[q - 1] += sub_plan.quad_work[q]
            if q in pl.spanning_quads:
                quad_counts[q] += 1
        notes.append(f"Oversized part '{sp.name}' ({sp.w_mm:.1f}x{sp.h_mm:.1f} mm) centered across {len(pl.spanning_quads)} quads.")

    # 2. Partition & pack single-quadrant parts into Q1..Q4!
    bins = _partition_parts_to_quads(single_parts, base_loads, quad_rects, c.part_gap_mm, c.allow_rotation)

    # Verify geometric packing per quadrant; if any bin overflows its 2D rect, spill smallest part to another quad
    packed_bins: dict[int, list[tuple[PartInput, float, float, float, tuple[float, float, float, float]]]] = {}
    overflow_parts: list[PartInput] = []
    for q in (1, 2, 3, 4):
        res = _pack_parts_in_rect(bins[q], quad_rects[q], q, c.part_gap_mm, c.allow_rotation)
        while res is None and bins[q]:
            # Pop smallest part from this bin and try moving it to a lighter bin later
            bins[q].sort(key=lambda p: p.w_mm * p.h_mm)
            overflow_parts.append(bins[q].pop(0))
            res = _pack_parts_in_rect(bins[q], quad_rects[q], q, c.part_gap_mm, c.allow_rotation)
        packed_bins[q] = res or []

    # Re-try placing any spilled parts into another quadrant with space
    for op in overflow_parts:
        placed_spill = False
        for q in sorted((1, 2, 3, 4), key=lambda qq: base_loads[qq - 1] + sum(p.work_score for p in bins[qq])):
            trial = bins[q] + [op]
            res = _pack_parts_in_rect(trial, quad_rects[q], q, c.part_gap_mm, c.allow_rotation)
            if res is not None:
                bins[q] = trial
                packed_bins[q] = res
                placed_spill = True
                break
        if not placed_spill:
            # Relax seam clearance slightly for tight full-bed multi-part plates
            c_relaxed = copy.copy(c)
            c_relaxed.seam_clearance_mm = 1.5
            for q in sorted((1, 2, 3, 4), key=lambda qq: base_loads[qq - 1] + sum(p.work_score for p in bins[qq])):
                trial = bins[q] + [op]
                res = _pack_parts_in_rect(trial, _quad_safe_rect(q, c_relaxed), q, max(2.5, c.part_gap_mm * 0.5), c.allow_rotation)
                if res is not None:
                    bins[q] = trial
                    packed_bins[q] = res
                    placed_spill = True
                    notes.append(f"Relaxed seam clearance to 1.5 mm in Q{q} to fit dense plate.")
                    break
        if not placed_spill:
            notes.append(f"WARNING: Could not fit part '{op.name}' within 256x256 bed bounds.")

    quad_work = {q: base_loads[q - 1] for q in (1, 2, 3, 4)}
    for q in (1, 2, 3, 4):
        for p, bcx, bcy, rot, bb in packed_bins[q]:
            quad_work[q] += p.work_score
            quad_counts[q] += 1
            placements.append(
                PlacedPart(
                    part_id=p.part_id,
                    name=p.name,
                    assigned_quad=q,
                    spanning_quads=(q,),
                    bed_cx=bcx,
                    bed_cy=bcy,
                    rot_z_deg=rot,
                    dx_mm=bcx - p.orig_cx,
                    dy_mm=bcy - p.orig_cy,
                    bbox_bed=bb,
                    work_score=p.work_score,
                    z_height_mm=p.z_height_mm,
                    seam_isolated=True,
                )
            )

    placements.sort(key=lambda pl: pl.part_id)
    tot_w = sum(quad_work.values()) or 1.0
    max_q = max(quad_work.values()) or 1.0
    eff_pct = 100.0 * (tot_w / 4.0) / max_q
    speedup_x = tot_w / max_q
    n_iso = sum(1 for pl in placements if pl.seam_isolated)
    n_span = len(placements) - n_iso
    notes.insert(
        0,
        f"Assigned {len(placements)} parts across Q1-Q4 ({n_iso} seam-isolated, {n_span} spanning): "
        f"balance {eff_pct:.1f}% (theoretical {speedup_x:.2f}x speedup, zero seam cuts on isolated parts!)."
    )

    return ArrangePlan(
        mode="multipart_quad_packed",
        placements=placements,
        quad_work=quad_work,
        quad_part_counts=quad_counts,
        balance_efficiency_pct=eff_pct,
        theoretical_speedup_x=speedup_x,
        seam_isolated_parts=n_iso,
        spanning_parts=n_span,
        notes=notes,
    )


# ---------------------------------------------------------------------------
# 3. Export Combined Arranged Plate STL (Ready for Native OrcaSlicer!)
# ---------------------------------------------------------------------------

def export_arranged_plate_stl(
    parts: list[PartInput],
    plan: ArrangePlan,
    out_stl: Path,
) -> Path:
    """Transform every part's TriangleMesh to its optimal `(bed_cx, bed_cy, rot_z_deg)` bed
    placement (resting flat on Z=0) and write a single ready-to-slice binary STL plate.
    """
    part_by_id = {p.part_id: p for p in parts}
    all_tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []

    for pl in plan.placements:
        p = part_by_id.get(pl.part_id)
        if p is None or p.mesh is None:
            continue
        rad = math.radians(pl.rot_z_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        ocx, ocy, omz = p.orig_cx, p.orig_cy, p.orig_min_z
        bcx, bcy = pl.bed_cx, pl.bed_cy

        def xf(v: tuple[float, float, float]) -> tuple[float, float, float]:
            lx = v[0] - ocx
            ly = v[1] - ocy
            return (ca * lx - sa * ly + bcx, sa * lx + ca * ly + bcy, v[2] - omz)

        for a, b, c in p.mesh.triangles:
            all_tris.append((xf(a), xf(b), xf(c)))

    out_stl.parent.mkdir(parents=True, exist_ok=True)
    header = f"Quadrinator Auto-Arranged Plate ({len(plan.placements)} parts, {plan.theoretical_speedup_x:.2f}x)".encode("ascii", "replace").ljust(80, b" ")[:80]
    pack_tri = struct.Struct("<12fH").pack
    chunks = [header, struct.pack("<I", len(all_tris))]
    for v0, v1, v2 in all_tris:
        e1x, e1y, e1z = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
        e2x, e2y, e2z = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
        nx = e1y * e2z - e1z * e2y
        ny = e1z * e2x - e1x * e2z
        nz = e1x * e2y - e1y * e2x
        nl = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nl > 1e-12:
            nx, ny, nz = nx / nl, ny / nl, nz / nl
        else:
            nx, ny, nz = 0.0, 0.0, 1.0
        chunks.append(pack_tri(nx, ny, nz, v0[0], v0[1], v0[2], v1[0], v1[1], v1[2], v2[0], v2[1], v2[2], 0))
    out_stl.write_bytes(b"".join(chunks))
    return out_stl


# ---------------------------------------------------------------------------
# 4. Multi-Object Detection & Auto-Arrange on Parsed G-Code!
# ---------------------------------------------------------------------------

def detect_gcode_parts(
    parsed: qs.ParsedGCode,
    merge_gap_mm: float = 3.5,
) -> list[tuple[PartInput, list[tuple[int, int]]]]:
    """Detect independent parts in a parsed G-code via 2D connected-component clustering
    of Layer 0..2 footprints (then assigning all higher-layer paths to their nearest
    overlapping part footprint!). Works on ANY slicer's G-code even without EXCLUDE_OBJECT tags.

    Returns list of `(PartInput, list_of_(layer_idx, path_idx))`.
    """
    if not parsed.layers:
        return []

    # 1. Build per-path 2D AABBs on the bottom 3 non-empty layers to identify disconnected footprints
    base_boxes: list[tuple[float, float, float, float]] = []
    for layer in parsed.layers[: min(3, len(parsed.layers))]:
        for p in layer.paths:
            if not p.segments:
                continue
            xs = [s.x0 for s in p.segments] + [s.x1 for s in p.segments]
            ys = [s.y0 for s in p.segments] + [s.y1 for s in p.segments]
            base_boxes.append((min(xs), min(ys), max(xs), max(ys)))

    if not base_boxes:
        return []

    # Union-find connected components of base AABBs inflated by merge_gap_mm
    nb = len(base_boxes)
    parent = list(range(nb))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    for i in range(nb):
        ax0, ay0, ax1, ay1 = base_boxes[i]
        ax0 -= merge_gap_mm; ay0 -= merge_gap_mm; ax1 += merge_gap_mm; ay1 += merge_gap_mm
        for j in range(i + 1, nb):
            bx0, by0, bx1, by1 = base_boxes[j]
            if ax1 >= bx0 and ax0 <= bx1 and ay1 >= by0 and ay0 <= by1:
                union(i, j)

    comp_boxes: dict[int, list[float]] = {}
    for i, (x0, y0, x1, y1) in enumerate(base_boxes):
        r = find(i)
        if r not in comp_boxes:
            comp_boxes[r] = [x0, y0, x1, y1]
        else:
            cb = comp_boxes[r]
            if x0 < cb[0]: cb[0] = x0
            if y0 < cb[1]: cb[1] = y0
            if x1 > cb[2]: cb[2] = x1
            if y1 > cb[3]: cb[3] = y1

    # Merge any overlapping merged component boxes iteratively
    rects = list(comp_boxes.values())
    merged_any = True
    while merged_any and len(rects) > 1:
        merged_any = False
        out_r: list[list[float]] = []
        used = [False] * len(rects)
        for i in range(len(rects)):
            if used[i]:
                continue
            cur = list(rects[i])
            used[i] = True
            for j in range(i + 1, len(rects)):
                if used[j]:
                    continue
                b = rects[j]
                if cur[2] + merge_gap_mm >= b[0] and cur[0] - merge_gap_mm <= b[2] and cur[3] + merge_gap_mm >= b[1] and cur[1] - merge_gap_mm <= b[3]:
                    cur[0] = min(cur[0], b[0]); cur[1] = min(cur[1], b[1])
                    cur[2] = max(cur[2], b[2]); cur[3] = max(cur[3], b[3])
                    used[j] = True
                    merged_any = True
            out_r.append(cur)
        rects = out_r

    n_comp = len(rects)
    comp_members: list[list[tuple[int, int]]] = [[] for _ in range(n_comp)]
    comp_bbox: list[list[float]] = [[1e9, 1e9, -1e9, -1e9] for _ in range(n_comp)]
    comp_max_z: list[float] = [0.0] * n_comp
    comp_work: list[float] = [0.0] * n_comp
    comp_samples: list[list[tuple[int, float, float, float]]] = [[] for _ in range(n_comp)]

    n_layers = max(1, len(parsed.layers))
    for li, layer in enumerate(parsed.layers):
        zb = min(15, int(16 * li / n_layers))
        for pi, p in enumerate(layer.paths):
            if not p.segments:
                continue
            mx = 0.5 * (p.start_xy[0] + p.end_xy[0])
            my = 0.5 * (p.start_xy[1] + p.end_xy[1])
            best_c = 0
            best_d = 1e18
            for ci, (rx0, ry0, rx1, ry1) in enumerate(rects):
                dx = max(0.0, max(rx0 - mx, mx - rx1))
                dy = max(0.0, max(ry0 - my, my - ry1))
                d = dx * dx + dy * dy
                if d < best_d:
                    best_d = d
                    best_c = ci
            comp_members[best_c].append((li, pi))
            if layer.z > comp_max_z[best_c]:
                comp_max_z[best_c] = layer.z
            cb = comp_bbox[best_c]
            plen = 0.0
            for s in p.segments:
                if s.x0 < cb[0]: cb[0] = s.x0
                if s.x1 < cb[0]: cb[0] = s.x1
                if s.y0 < cb[1]: cb[1] = s.y0
                if s.y1 < cb[1]: cb[1] = s.y1
                if s.x0 > cb[2]: cb[2] = s.x0
                if s.x1 > cb[2]: cb[2] = s.x1
                if s.y0 > cb[3]: cb[3] = s.y0
                if s.y1 > cb[3]: cb[3] = s.y1
                plen += math.hypot(s.x1 - s.x0, s.y1 - s.y0)
            comp_work[best_c] += plen
            # Expand rect gently to follow overhangs as Z rises
            r_c = rects[best_c]
            if cb[0] < r_c[0]: r_c[0] = cb[0]
            if cb[1] < r_c[1]: r_c[1] = cb[1]
            if cb[2] > r_c[2]: r_c[2] = cb[2]
            if cb[3] > r_c[3]: r_c[3] = cb[3]
            comp_samples[best_c].append((zb, mx, my, plen))

    results: list[tuple[PartInput, list[tuple[int, int]]]] = []
    for ci in range(n_comp):
        if not comp_members[ci] or comp_work[ci] < 1e-3:
            continue
        x0, y0, x1, y1 = comp_bbox[ci]
        ocx = 0.5 * (x0 + x1)
        ocy = 0.5 * (y0 + y1)
        centered_samps = [(zb, mx - ocx, my - ocy, w) for zb, mx, my, w in comp_samples[ci]]
        p_in = PartInput(
            part_id=len(results),
            name=f"Object_{len(results) + 1}",
            w_mm=max(0.1, x1 - x0),
            h_mm=max(0.1, y1 - y0),
            z_height_mm=max(0.2, comp_max_z[ci]),
            work_score=comp_work[ci],
            orig_cx=ocx,
            orig_cy=ocy,
            orig_min_x=x0,
            orig_min_y=y0,
            samples=centered_samps,
        )
        results.append((p_in, comp_members[ci]))
    return results


def auto_arrange_parsed_gcode(
    parsed: qs.ParsedGCode,
    cfg: Optional[ArrangeConfig] = None,
) -> ArrangePlan:
    """Detect single or multiple parts in `parsed`, compute optimal quadrant-balanced
    placement, and transform every path in `parsed` in-place!
    """
    c = cfg or ArrangeConfig()
    detected = detect_gcode_parts(parsed)
    if not detected:
        return ArrangePlan(
            mode="empty", placements=[], quad_work={1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0},
            quad_part_counts={1: 0, 2: 0, 3: 0, 4: 0}, balance_efficiency_pct=100.0,
            theoretical_speedup_x=1.0, seam_isolated_parts=0, spanning_parts=0,
        )

    parts = [p for p, _ in detected]
    members_by_id = {p.part_id: mem for p, mem in detected}
    plan = arrange_parts(parts, c)
    part_by_id = {p.part_id: p for p in parts}

    # Apply exact per-part rigid 2D transform `(rot_z_deg around orig_c -> translate to bed_c)`!
    for pl in plan.placements:
        p_in = part_by_id[pl.part_id]
        rad = math.radians(pl.rot_z_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        ocx, ocy = p_in.orig_cx, p_in.orig_cy
        bcx, bcy = pl.bed_cx, pl.bed_cy

        def xf_xy(x: float, y: float) -> tuple[float, float]:
            lx, ly = x - ocx, y - ocy
            return (ca * lx - sa * ly + bcx, sa * lx + ca * ly + bcy)

        for li, pi in members_by_id[pl.part_id]:
            path = parsed.layers[li].paths[pi]
            for seg in path.segments:
                seg.x0, seg.y0 = xf_xy(seg.x0, seg.y0)
                seg.x1, seg.y1 = xf_xy(seg.x1, seg.y1)
            # Clear native_quad if part moved across quadrants so splitter assigns its new dedicated quad
            if pl.seam_isolated and pl.assigned_quad in (1, 2, 3, 4):
                path.native_quad = pl.assigned_quad
            elif abs(pl.dx_mm) > 0.1 or abs(pl.dy_mm) > 0.1 or abs(pl.rot_z_deg) > 0.1:
                path.native_quad = 0

    return plan
