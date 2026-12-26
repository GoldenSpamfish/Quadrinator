"""Live CAD-to-PCB Mechanical Envelope, RPi4 Keepout & Screw Clearance Verifier.

Audits both Quadrinator KiCad PCBs (`Central_Spine_HAT` and `Toolhead_Breakout`) and
their exported STEP assemblies directly from disk:
  1. Board dimensions & mounting hole pitch parity vs SolidCraft CAD datum.
  2. Fail-closed per-footprint component Z-height ceiling audit (no silent default).
  3. Exported STEP 3D bounding-box ceiling enforcement (HAT <= 14.5 mm, Toolhead <= 12.0 mm).
  4. Strict HAT B.Cu RPi4 USB3/RJ45 keepout (`X=[12..68], Y=[2..31]`): zero B.Cu
     footprints, tracks, vias, or zone copper permitted.
  5. M2.5 mounting screw-head copper keepout (`R = 3.2 mm` around `H1..H4` / `H1..H2`).
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import re
import sys
import time
from typing import Any, Dict, Iterable, List, Optional, Tuple


_VERIMENT_ROOT = Path(__file__).resolve().parents[2] / "VeriMent"  # beside this project
if _VERIMENT_ROOT.exists() and str(_VERIMENT_ROOT) not in sys.path:
    sys.path.insert(0, str(_VERIMENT_ROOT))

from solvers.pcb_physics import PCBGeometry, extract_pcb_geometry  # noqa: E402


# Fail-closed case-insensitive footprint height map (mm above mounting PCB surface).
# Every F.Cu footprint must match a rule; B.Cu mating socket J_RPI is mapped explicitly too.
HEIGHT_RULES_MM: Tuple[Tuple[str, float], ...] = (
    ("fuseholder_littelfuse_nano2_154x", 3.81),
    ("keystone_3517", 8.71),
    ("molex_mini-fit_jr_5569-06a2", 12.80),
    ("5569-06a2", 12.80),
    ("molex_mini-fit_jr_5569-02a2", 12.80),
    ("5569-02a2", 12.80),
    ("43045-0612", 9.90),
    ("43045-0410", 9.90),
    ("43045-0400", 9.90),
    ("43045-04", 9.90),
    ("43045-0210", 9.90),
    ("43045-02", 9.90),
    ("43650-0215", 9.90),
    ("b2b-xh-a", 7.00),
    ("cp_elec_8x10.5", 10.50),
    ("pinsocket_2x20", 13.50),
    ("pinheader_1x04", 8.50),
    ("pinheader_1x02", 8.50),
    ("xt60pw-m", 8.40),
    ("srr1260", 6.50),
    ("d_smc", 2.62),
    ("d_smb", 2.44),
    ("d_sod-123", 1.35),
    ("d_sod-323", 1.15),
    ("sot-23-5", 1.45),
    ("sot-23", 1.45),
    ("hsop-8", 1.75),
    ("tssop-16", 1.20),
    ("r_2512", 0.70),
    ("r_0805", 0.65),
    ("r_0603", 0.55),
    ("c_1206", 1.90),
    ("c_0603", 0.95),
    ("led_0603", 0.80),
    ("fiducial", 0.05),
    ("mountinghole", 0.00),
    ("raspberrypi", 8.50),
)


def _resolve_footprint_height_mm(fp_id: str, value: str = "") -> Optional[float]:
    """Return mapped body height in mm using case-insensitive matching, or None if unmapped."""
    blob = f"{fp_id} {value}".lower()
    for pat, h_mm in HEIGHT_RULES_MM:
        if pat in blob:
            return h_mm
    return None


def _seg_to_point_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1)
    u = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + u * dx), py - (y1 + u * dy))


def _seg_hits_box(
    x1: float, y1: float, x2: float, y2: float, expand: float,
    bx0: float, bx1: float, by0: float, by1: float,
) -> bool:
    """Return True if segment extruded by `expand` intersects axis-aligned box."""
    ex0, ex1, ey0, ey1 = bx0 - expand, bx1 + expand, by0 - expand, by1 + expand
    if max(x1, x2) < ex0 or min(x1, x2) > ex1 or max(y1, y2) < ey0 or min(y1, y2) > ey1:
        return False
    # Sample densely enough for thin diagonal tracks crossing corners
    steps = max(2, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / 0.25)) + 1)
    for k in range(steps):
        t = k / (steps - 1)
        px = x1 + (x2 - x1) * t
        py = y1 + (y2 - y1) * t
        dx = max(bx0 - px, 0.0, px - bx1)
        dy = max(by0 - py, 0.0, py - by1)
        if math.hypot(dx, dy) <= expand + 1e-6:
            return True
    return False


def _step_bbox_mm(step_path: Path) -> Dict[str, Any]:
    """Parse exact min/max XYZ from CARTESIAN_POINT entities in exported KiCad STEP."""
    if not step_path.exists():
        return {"exists": False}
    txt = step_path.read_text(encoding="utf-8", errors="ignore")
    pts = re.findall(
        r"CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*"
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*,\s*"
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*,\s*"
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*\)\s*\)",
        txt,
    )
    if not pts:
        return {"exists": True, "point_count": 0}
    xs = [float(a) for a, _, _ in pts]
    ys = [float(b) for _, b, _ in pts]
    zs = [float(c) for _, _, c in pts]
    return {
        "exists": True,
        "point_count": len(pts),
        "x_min": round(min(xs), 3),
        "x_max": round(max(xs), 3),
        "y_min": round(min(ys), 3),
        "y_max": round(max(ys), 3),
        "z_min": round(min(zs), 3),
        "z_max": round(max(zs), 3),
    }


def _point_in_poly(px: float, py: float, poly: List[Tuple[float, float]]) -> bool:
    """Ray-casting point-in-polygon test."""
    n = len(poly)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def _resolve_kicad_3d_dir() -> Optional[Path]:
    """Locate KiCad 3dmodels root directory on disk, or return None if unavailable."""
    env_dir = os.environ.get("KICAD10_3DMODEL_DIR") or os.environ.get("KICAD9_3DMODEL_DIR")
    candidates: List[Path] = []
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.extend([
        Path(r"C:\Users\Fish\AppData\Local\Programs\KiCad\10.0\share\kicad\3dmodels"),
        Path(r"C:\Program Files\KiCad\10.0\share\kicad\3dmodels"),
        Path(r"C:\Program Files\KiCad\9.0\share\kicad\3dmodels"),
    ])
    for cand in candidates:
        if cand.exists() and cand.is_dir():
            return cand
    return None


def _audit_pcb_step_models(pcb_path: Path) -> Dict[str, Any]:
    """Audit on-disk `.step`/`.wrl` coverage for every real component footprint in `.kicad_pcb`."""
    if not pcb_path.exists():
        return {
            "total_real_footprints": 0,
            "with_model_tag_count": 0,
            "step_files_on_disk_count": 0,
            "wrl_only_on_disk_count": 0,
            "models_missing_on_disk": ["PCB missing"],
            "step_model_complete_on_disk": False,
            "envelope_governed_by": "datasheet_height_rules_and_step_max",
        }
    k3d = _resolve_kicad_3d_dir()
    txt = pcb_path.read_text(encoding="utf-8", errors="ignore")
    blocks = re.split(r"\n\t\(footprint ", txt)[1:]
    with_tag = 0
    step_on_disk = 0
    wrl_only = 0
    missing_on_disk: List[str] = []
    for blk in blocks:
        fp_id = blk.split('"', 2)[1] if '"' in blk else ""
        ref_m = re.search(r'\(property "Reference" "([^"]+)"', blk)
        ref = ref_m.group(1) if ref_m else "?"
        blob = f"{ref} {fp_id}".lower()
        if "mountinghole" in blob or "fiducial" in blob:
            continue
        m = re.search(r'\(model\s+"([^"]+)"', blk)
        if not m:
            missing_on_disk.append(f"{ref}:{fp_id} (no model tag)")
            continue
        with_tag += 1
        rel = re.sub(r"^\$\{KICAD\d+_3DMODEL_DIR\}[/\\]", "", m.group(1))
        if k3d is None:
            missing_on_disk.append(f"{ref}:{rel} (KiCad 3dmodels root not found)")
            continue
        p_stp = k3d / rel
        p_alt_stp = p_stp.with_suffix(".step")
        p_wrl = p_stp.with_suffix(".wrl")
        if p_stp.exists() or p_alt_stp.exists():
            step_on_disk += 1
        elif p_wrl.exists():
            wrl_only += 1
        else:
            missing_on_disk.append(f"{ref}:{rel}")
    total_real = step_on_disk + wrl_only + len(missing_on_disk)
    return {
        "total_real_footprints": total_real,
        "with_model_tag_count": with_tag,
        "step_files_on_disk_count": step_on_disk,
        "wrl_only_on_disk_count": wrl_only,
        "models_missing_on_disk_count": len(missing_on_disk),
        "models_missing_on_disk": missing_on_disk,
        "step_model_complete_on_disk": (len(missing_on_disk) == 0 and total_real > 0),
        "envelope_governed_by": "datasheet_height_rules_and_step_max",
    }


def _audit_screw_keepouts(
    geom: PCBGeometry,
    radius_mm: float = 3.20,
    exempt_gnd: bool = False,
) -> Tuple[float, List[str]]:
    """Audit M2.5 screw-head keepouts (`R = 3.2 mm`) around `H*` MountingHole footprints."""
    violations: List[str] = []
    min_clr = 999.0
    mhs = [fp for fp in geom.footprints if fp.ref.upper().startswith("H") and "mountinghole" in fp.fp_id.lower()]
    if not mhs:
        return 0.0, ["No MountingHole footprints found for screw keepout check"]

    tol = 1e-3  # 1 um numerical tolerance around nominal 3.20 mm boundary
    for mh in mhs:
        for trk in geom.tracks:
            if exempt_gnd and trk.net_name == "GND":
                continue
            clr = _seg_to_point_dist(mh.x, mh.y, trk.x1, trk.y1, trk.x2, trk.y2) - 0.5 * trk.width_mm
            min_clr = min(min_clr, clr)
            if clr < radius_mm - tol:
                violations.append(
                    f"{mh.ref} ({mh.x:.1f},{mh.y:.1f}): track [{trk.net_name}] on {trk.layer} clears {clr:.3f} mm < {radius_mm:.2f} mm"
                )
        for via in geom.vias:
            if exempt_gnd and via.net_name == "GND":
                continue
            clr = math.hypot(mh.x - via.x, mh.y - via.y) - 0.5 * via.size_mm
            min_clr = min(min_clr, clr)
            if clr < radius_mm - tol:
                violations.append(
                    f"{mh.ref}: via [{via.net_name}] at ({via.x:.2f},{via.y:.2f}) clears {clr:.3f} mm < {radius_mm:.2f} mm"
                )
        for fp in geom.footprints:
            if fp.ref == mh.ref:
                continue
            for pad in fp.pads:
                if exempt_gnd and pad.net_name == "GND":
                    continue
                clr = math.hypot(mh.x - pad.x, mh.y - pad.y) - 0.5 * max(pad.size_x, pad.size_y)
                min_clr = min(min_clr, clr)
                if clr < radius_mm - tol:
                    violations.append(
                        f"{mh.ref}: pad {fp.ref}.{pad.number}[{pad.net_name}] clears {clr:.3f} mm < {radius_mm:.2f} mm"
                    )
        for z in geom.zones:
            if exempt_gnd and z.net_name == "GND":
                continue
            for poly in z.filled_polygons.get(z.layer, []):
                if _point_in_poly(mh.x, mh.y, poly):
                    min_clr = 0.0
                    violations.append(
                        f"{mh.ref}: zone [{z.net_name}] on {z.layer} fills inside mounting hole"
                    )
                    continue
                edge_min = 999.0
                n = len(poly)
                for idx in range(n):
                    x1, y1 = poly[idx]
                    x2, y2 = poly[(idx + 1) % n]
                    edge_min = min(edge_min, _seg_to_point_dist(mh.x, mh.y, x1, y1, x2, y2))
                min_clr = min(min_clr, edge_min)
                if edge_min < radius_mm - tol:
                    violations.append(
                        f"{mh.ref}: zone [{z.net_name}] on {z.layer} edge inside R={radius_mm:.2f} mm ({edge_min:.3f} mm)"
                    )
    return round(min_clr, 3), violations


def _audit_rpi4_bcu_keepout(
    geom: PCBGeometry,
    x0: float = 12.0,
    x1: float = 68.0,
    y0: float = 2.0,
    y1: float = 31.0,
) -> Tuple[float, List[str]]:
    """Verify zero B.Cu footprints, tracks, vias, or zone copper inside RPi4 USB3/RJ45 bay."""
    violations: List[str] = []
    for fp in geom.footprints:
        if fp.layer == "B.Cu" and x0 <= fp.x <= x1 and y0 <= fp.y <= y1:
            violations.append(f"B.Cu footprint {fp.ref} at ({fp.x:.2f},{fp.y:.2f}) inside keepout")
        for pad in fp.pads:
            if "B.Cu" in pad.layers:
                dx = max(x0 - pad.x, 0.0, pad.x - x1)
                dy = max(y0 - pad.y, 0.0, pad.y - y1)
                if math.hypot(dx, dy) < 0.5 * max(pad.size_x, pad.size_y) - 1e-4:
                    violations.append(f"B.Cu pad {fp.ref}.{pad.number} at ({pad.x:.2f},{pad.y:.2f}) inside keepout")
    for trk in geom.tracks:
        if trk.layer == "B.Cu" and _seg_hits_box(trk.x1, trk.y1, trk.x2, trk.y2, 0.5 * trk.width_mm, x0, x1, y0, y1):
            violations.append(
                f"B.Cu track [{trk.net_name}] ({trk.x1:.2f},{trk.y1:.2f})->({trk.x2:.2f},{trk.y2:.2f}) enters keepout"
            )
    for via in geom.vias:
        dx = max(x0 - via.x, 0.0, via.x - x1)
        dy = max(y0 - via.y, 0.0, via.y - y1)
        if math.hypot(dx, dy) < 0.5 * via.size_mm - 1e-4:
            violations.append(f"Via [{via.net_name}] at ({via.x:.2f},{via.y:.2f}) intrudes into B.Cu keepout")
    for z in geom.zones:
        if z.layer == "B.Cu":
            for poly in z.filled_polygons.get("B.Cu", []):
                if any(x0 < px < x1 and y0 < py < y1 for px, py in poly):
                    violations.append(f"B.Cu zone [{z.net_name}] intrudes into RPi4 keepout")
                    break

    # Compute closest B.Cu copper distance North of Y=31.0 (south edge margin)
    min_south_gap = 999.0
    for trk in geom.tracks:
        if trk.layer == "B.Cu" and min(trk.x1, trk.x2) <= x1 and max(trk.x1, trk.x2) >= x0:
            edge_y = min(trk.y1, trk.y2) - 0.5 * trk.width_mm
            if edge_y >= y0:
                min_south_gap = min(min_south_gap, edge_y - y1)
    for via in geom.vias:
        if x0 <= via.x <= x1 and via.y >= y0:
            min_south_gap = min(min_south_gap, via.y - 0.5 * via.size_mm - y1)
    return round(min_south_gap, 3), violations


def _collect_heights(geom: PCBGeometry) -> Tuple[List[str], float, List[str]]:
    """Verify every F.Cu footprint has an explicit height mapping and compute tallest Z."""
    unmapped: List[str] = []
    tallest = 0.0
    tallest_refs: List[str] = []
    for fp in geom.footprints:
        h = _resolve_footprint_height_mm(fp.fp_id, fp.value)
        if h is None:
            unmapped.append(f"{fp.ref}:{fp.fp_id}")
            continue
        if fp.layer == "F.Cu":
            if h > tallest + 1e-4:
                tallest = h
                tallest_refs = [f"{fp.ref} ({h:.2f} mm)"]
            elif abs(h - tallest) <= 1e-4 and h > 0.0:
                tallest_refs.append(f"{fp.ref} ({h:.2f} mm)")
    return unmapped, round(tallest, 2), sorted(tallest_refs)


def run_mechanical_envelope_audit(repo_root: Optional[Path] = None, *, write_json: bool = True) -> Dict[str, Any]:
    """Run live geometric & STEP envelope verification across both Quadrinator PCBs."""
    root = (repo_root or Path(__file__).resolve().parents[1]).resolve()
    hat_pcb = root / "eda" / "central_spine_hat" / "central_spine_hat.kicad_pcb"
    hat_step = root / "eda" / "central_spine_hat" / "exports" / "central_spine_hat.step"
    th_pcb = root / "eda" / "toolhead_breakout" / "toolhead_breakout.kicad_pcb"
    th_step = root / "eda" / "toolhead_breakout" / "exports" / "toolhead_breakout.step"

    hat = extract_pcb_geometry(hat_pcb)
    th = extract_pcb_geometry(th_pcb)

    hat_w = round(hat.bbox_mm[2] - hat.bbox_mm[0], 2)
    hat_h = round(hat.bbox_mm[3] - hat.bbox_mm[1], 2)
    hat_holes = sorted([(round(fp.x, 2), round(fp.y, 2)) for fp in hat.footprints if fp.ref in {"H1", "H2", "H3", "H4"}])
    hat_unmapped, hat_tallest_mm, hat_tallest_refs = _collect_heights(hat)
    hat_ko_gap_mm, hat_ko_viol = _audit_rpi4_bcu_keepout(hat)
    hat_screw_clr_mm, hat_screw_viol = _audit_screw_keepouts(hat, radius_mm=3.20, exempt_gnd=True)
    hat_height_limit = 14.50
    hat_step_bb = _step_bbox_mm(hat_step)
    hat_models = _audit_pcb_step_models(hat_pcb)
    hat_rpi_fp = next((fp for fp in hat.footprints if fp.ref == "J_RPI"), None)
    hat_rpi_body_mm = _resolve_footprint_height_mm(hat_rpi_fp.fp_id, hat_rpi_fp.value) if hat_rpi_fp else 0.0
    hat_mated_rpi_spacing_mm = round((hat_rpi_body_mm or 0.0) + 2.54, 2)
    hat_eff_z = max(float(hat_step_bb.get("z_max", 999.0)), float(hat_tallest_mm))
    hat_step_ok = bool(hat_step_bb.get("exists")) and hat_step_bb.get("point_count", 0) > 100 and hat_eff_z <= hat_height_limit
    hat_z_min = float(hat_step_bb.get("z_min", 0.0))

    hat_checks = {
        "board_dims_85x145": abs(hat_w - 85.0) <= 0.1 and abs(hat_h - 145.0) <= 0.1,
        "mounting_holes_match_cad": hat_holes == [(5.0, 5.0), (5.0, 140.0), (80.0, 5.0), (80.0, 140.0)],
        "all_footprints_height_mapped": len(hat_unmapped) == 0,
        "component_height_within_14_5mm": hat_tallest_mm <= hat_height_limit,
        "step_z_within_14_5mm": hat_step_ok,
        "rpi_mated_stack_clears_16mm": hat_mated_rpi_spacing_mm >= 16.00,
        "rpi4_bcu_keepout_clean": len(hat_ko_viol) == 0,
        "m25_screw_keepout_non_gnd_clean": len(hat_screw_viol) == 0,
    }
    hat_audit = {
        "board": "central_spine_hat",
        "dims_mm": [hat_w, hat_h],
        "mounting_holes_mm": hat_holes,
        "tallest_top_component_mm": hat_tallest_mm,
        "tallest_refs": hat_tallest_refs,
        "unmapped_footprints": hat_unmapped,
        "step_model_audit": hat_models,
        "rpi_mated_stack_spacing_mm": hat_mated_rpi_spacing_mm,
        "rpi_stack_note": (
            f"KiCad stock PinSocket_2x20 lacks a 3D .step file on disk so STEP z_min ({hat_z_min:.3f} mm) "
            f"excludes J_RPI; mated PCB spacing ({hat_mated_rpi_spacing_mm:.2f} mm >= 16.00 mm over RPi4 USB3/RJ45) "
            "is governed by Adafruit 1979 13.50 mm body + 2.54 mm pin seat."
        ),
        "height_limit_mm": hat_height_limit,
        "effective_max_z_mm": round(hat_eff_z, 3),
        "z_headroom_mm": round(hat_height_limit - hat_eff_z, 2),
        "step_bbox_mm": hat_step_bb,
        "step_z_min_mm": hat_z_min,
        "rpi4_bcu_keepout_min_south_gap_mm": hat_ko_gap_mm,
        "rpi4_bcu_keepout_violations": hat_ko_viol,
        "m25_screw_min_non_gnd_clearance_mm": hat_screw_clr_mm,
        "m25_screw_violations": hat_screw_viol,
        "checks": hat_checks,
        "passed": all(hat_checks.values()),
    }

    th_w = round(th.bbox_mm[2] - th.bbox_mm[0], 2)
    th_h = round(th.bbox_mm[3] - th.bbox_mm[1], 2)
    th_holes = sorted([(round(fp.x, 2), round(fp.y, 2)) for fp in th.footprints if fp.ref in {"H1", "H2"}])
    th_unmapped, th_tallest_mm, th_tallest_refs = _collect_heights(th)
    th_screw_clr_mm, th_screw_viol = _audit_screw_keepouts(th, radius_mm=3.20, exempt_gnd=False)
    th_height_limit = 12.00
    th_step_bb = _step_bbox_mm(th_step)
    th_models = _audit_pcb_step_models(th_pcb)
    th_eff_z = max(float(th_step_bb.get("z_max", 999.0)), float(th_tallest_mm))
    th_step_ok = bool(th_step_bb.get("exists")) and th_step_bb.get("point_count", 0) > 50 and th_eff_z <= th_height_limit
    th_z_min = float(th_step_bb.get("z_min", 0.0))
    th_tht_below_bcu_mm = round(max(0.0, -th_z_min - 1.60), 3)

    th_checks = {
        "board_dims_32x22": abs(th_w - 32.0) <= 0.1 and abs(th_h - 22.0) <= 0.1,
        "mounting_holes_26mm_pitch": th_holes == [(3.0, 11.0), (29.0, 11.0)],
        "all_footprints_height_mapped": len(th_unmapped) == 0,
        "component_height_within_12mm": th_tallest_mm <= th_height_limit,
        "step_z_within_12mm": th_step_ok,
        "m25_screw_keepout_all_copper_clean": len(th_screw_viol) == 0,
    }
    th_audit = {
        "board": "toolhead_breakout",
        "dims_mm": [th_w, th_h],
        "mounting_holes_mm": th_holes,
        "tallest_top_component_mm": th_tallest_mm,
        "tallest_refs": th_tallest_refs,
        "unmapped_footprints": th_unmapped,
        "step_model_audit": th_models,
        "height_limit_mm": th_height_limit,
        "effective_max_z_mm": round(th_eff_z, 3),
        "z_headroom_mm": round(th_height_limit - th_eff_z, 2),
        "step_bbox_mm": th_step_bb,
        "step_z_min_mm": th_z_min,
        "tht_tail_protrusion_below_bcu_mm": th_tht_below_bcu_mm,
        "tht_tail_trim_note": (
            f"STEP z_min={th_z_min:.3f} mm ({th_tht_below_bcu_mm:.2f} mm THT lead protrusion below 1.6 mm B.Cu; "
            f"trim THT tails <= 1.2 mm before mounting against rear heatsink fan)."
        ),
        "m25_screw_min_clearance_mm": th_screw_clr_mm,
        "m25_screw_violations": th_screw_viol,
        "checks": th_checks,
        "passed": all(th_checks.values()),
    }

    report = {
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "passed": bool(hat_audit["passed"] and th_audit["passed"]),
        "central_spine_hat": hat_audit,
        "toolhead_breakout": th_audit,
    }
    if write_json:
        out_path = root / "eda" / "mechanical_envelope_audit.json"
        out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


if __name__ == "__main__":
    audit = run_mechanical_envelope_audit(Path(__file__).resolve().parents[1], write_json=True)
    print(json.dumps(audit, indent=2))
    sys.exit(0 if audit["passed"] else 1)
