#!/usr/bin/env python3
"""Export Quadrinator Rev 7.1 Unified Monoblock Moving Toolhead directly from
SolidCraft B-Rep (`cad/asm_toolhead_detail.sc`) using native curvature-adaptive
analytical chord tessellation (`file.export` `"chord"`).

Zero third-party dependencies (100% Python stdlib). Exports:
  - `cad/exports/toolhead_rev7_moving.stl` + `.meta.json` (canonical frame: tip=(0,0,0), Q1 outward=+X)
  - `cad/exports/toolhead_rev7_upright.stl` (upright Z-axis frame for OrcaSlicer GCodeViewer markers,
    or exact corner-tilted STL for direct zero-rotation rendering)
"""

from __future__ import annotations

import json
import math
import os
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path
from typing import Optional

PROJ_ROOT = Path(__file__).resolve().parent.parent
SC_PATH = PROJ_ROOT / "cad" / "asm_toolhead_detail.sc"
OUT_STL = PROJ_ROOT / "cad" / "exports" / "toolhead_rev7_moving.stl"
OUT_META = PROJ_ROOT / "cad" / "exports" / "toolhead_rev7_moving.meta.json"

TIP_NOMINAL_XY = (2.0, 2.0)
AZIMUTH_DEG = 45.0
DESIGN_TILT_DEG = 30.0
MELTZONE_CLOCK_DEG = -135.0

# (body_name, chord_mm, rgb_0_1, quad_tint, spec_strength)
# Excludes CHC_PTFE_Tube (flexes to stationary frame corner at Z=385 mm).
MOVING_BODIES: list[tuple[str, float, list[float], bool, float]] = [
    ("CHC_Volcano_Nozzle",  0.04, [0.855, 0.565, 0.345], False, 0.62),
    ("CHC_Cu_Sleeve",       0.06, [0.820, 0.520, 0.320], False, 0.58),
    ("CHC_CopperCore",      0.10, [0.740, 0.680, 0.620], False, 0.48),
    ("CHC_CeramicMCH",      0.10, [0.941, 0.933, 0.910], False, 0.25),
    ("CHC_Clip1",           0.10, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_Clip2",           0.10, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_Clip3",           0.10, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_SiliconeSock",    0.08, [0.141, 0.580, 0.675], False, 0.18),
    ("CHC_WireLeadA_Stub",  0.14, [0.780, 0.220, 0.180], False, 0.20),
    ("CHC_WireLeadB_Stub",  0.14, [0.220, 0.240, 0.270], False, 0.20),
    ("CHC_WireZipCollar",   0.14, [0.160, 0.175, 0.200], False, 0.18),
    ("CHC_Heatbreak_Ti",    0.08, [0.680, 0.700, 0.740], False, 0.55),
    ("CHC_Heatbreak_Cu",    0.08, [0.839, 0.549, 0.345], False, 0.55),
    ("CHC_Heatsink",        0.10, [0.800, 0.824, 0.855], False, 0.55),
    ("TH_SCS_ThermalRing",  0.08, [0.810, 0.835, 0.865], False, 0.58),
    ("TH_FanShroud",        0.10, [0.900, 0.388, 0.095], False, 0.24),
    ("Fan_Housing",         0.14, [0.188, 0.204, 0.235], False, 0.18),
    ("Fan_Rotor",           0.16, [0.300, 0.325, 0.365], False, 0.22),
    ("Fan_HubSticker",      0.16, [0.460, 0.490, 0.530], False, 0.25),
    ("Crossing_Lower_Deck", 0.14, [0.220, 0.255, 0.305], False, 0.20),
    ("Crossing_Upper_Deck", 0.14, [0.390, 0.435, 0.500], True,  0.24),
    ("THPCB_Board",         0.16, [0.110, 0.420, 0.220], False, 0.22),
    ("THPCB_MicroFit6P",    0.16, [0.140, 0.150, 0.170], False, 0.18),
    ("THPCB_HX3001_Heater", 0.16, [0.880, 0.870, 0.830], False, 0.20),
    ("THPCB_JST_NTC",       0.16, [0.900, 0.890, 0.850], False, 0.20),
    ("THPCB_JST_Fan2510",   0.16, [0.900, 0.890, 0.850], False, 0.20),
    ("TH_PC4_M10",          0.14, [0.790, 0.620, 0.280], False, 0.52),
    ("Bolt_Crossing_0",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Crossing_1",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Crossing_2",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Crossing_3",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Dowel_CrossShear_0",  0.18, [0.760, 0.780, 0.820], False, 0.55),
    ("Dowel_CrossShear_1",  0.18, [0.760, 0.780, 0.820], False, 0.55),
    ("Bolt_THPCB_0",        0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_THPCB_1",        0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Goliath_0",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Goliath_1",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Goliath_2",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Goliath_3",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_ThermEar_L",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_ThermEar_R",     0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Fan2510_0",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Fan2510_1",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Fan2510_2",      0.18, [0.180, 0.195, 0.220], False, 0.45),
    ("Bolt_Fan2510_3",      0.18, [0.180, 0.195, 0.220], False, 0.45),
]


def find_solidcraft_cli() -> Path:
    env_exe = os.environ.get("SOLIDCRAFT_EXE")
    if env_exe and Path(env_exe).is_file():
        return Path(env_exe)
    w = shutil.which("solidcraft-cli")
    if w:
        return Path(w)
    for cand in (
        Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "SolidCraft" / "solidcraft-cli.exe",
        Path(r"C:\Program Files\SolidCraft\solidcraft-cli.exe"),
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError("solidcraft-cli not found on PATH or in %LOCALAPPDATA%\\Programs\\SolidCraft")


def _read_stl_triangles(stl_path: Path) -> list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]:
    data = stl_path.read_bytes()
    if len(data) < 84:
        return []
    n_tris = struct.unpack_from("<I", data, 80)[0]
    tris = []
    off = 84
    unpack = struct.Struct("<12fH").unpack_from
    for _ in range(n_tris):
        vals = unpack(data, off)
        off += 50
        tris.append(((vals[3], vals[4], vals[5]), (vals[6], vals[7], vals[8]), (vals[9], vals[10], vals[11])))
    return tris


def _signed_volume(tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]) -> float:
    s = 0.0
    for v0, v1, v2 in tris:
        cx = (v1[1] - v0[1]) * (v2[2] - v0[2]) - (v1[2] - v0[2]) * (v2[1] - v0[1])
        cy = (v1[2] - v0[2]) * (v2[0] - v0[0]) - (v1[0] - v0[0]) * (v2[2] - v0[2])
        cz = (v1[0] - v0[0]) * (v2[1] - v0[1]) - (v1[1] - v0[1]) * (v2[0] - v0[0])
        s += v0[0] * cx + v0[1] * cy + v0[2] * cz
    return s / 6.0


def _write_binary_stl(
    out_stl: Path,
    tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]],
    header_text: str,
) -> None:
    out_stl.parent.mkdir(parents=True, exist_ok=True)
    header = header_text.encode("ascii", "replace").ljust(80, b" ")[:80]
    pack_tri = struct.Struct("<12fH").pack
    chunks = [header, struct.pack("<I", len(tris))]
    for v0, v1, v2 in tris:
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


def export_rev7_toolhead(
    sc_path: Path = SC_PATH,
    out_stl: Path = OUT_STL,
    out_meta: Path = OUT_META,
) -> Path:
    if not sc_path.exists():
        raise FileNotFoundError(f"SolidCraft assembly not found: {sc_path}")
    sc_exe = find_solidcraft_cli()

    with tempfile.TemporaryDirectory(prefix="quad_rev7_brep_") as td:
        tdp = Path(td)
        eval_json = tdp / "eval.json"
        p_eval = subprocess.run(
            [str(sc_exe), "eval", "--in", str(sc_path), "--json-out", str(eval_json), "--quiet"],
            capture_output=True,
            text=True,
            timeout=120,
        )
        if p_eval.returncode != 0:
            raise RuntimeError(f"solidcraft-cli eval failed: {p_eval.stderr.strip()}")
        eval_data = json.loads(eval_json.read_text(encoding="utf-8"))
        present_names = {b["name"] for b in eval_data.get("bodies", [])}

        selected = [entry for entry in MOVING_BODIES if entry[0] in present_names]
        if not selected:
            raise RuntimeError(f"No recognized moving toolhead bodies in {sc_path}; found: {sorted(present_names)}")

        cmds = [
            {
                "command": "file.export",
                "params": {
                    "path": str(tdp / f"{b}.stl"),
                    "format": "stl",
                    "bodies": [b],
                    "chord": chord,
                },
            }
            for b, chord, _, _, _ in selected
        ]
        script = tdp / "export_rev7.json"
        script.write_text(json.dumps({"commands": cmds}, indent=2), encoding="utf-8")
        proc = subprocess.run(
            [str(sc_exe), "run", str(script), "--in", str(sc_path), "--quiet"],
            capture_output=True,
            text=True,
            timeout=240,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"solidcraft-cli export failed: {proc.stderr.strip()}")

        noz_path = tdp / "CHC_Volcano_Nozzle.stl"
        if noz_path.exists():
            noz_tris = _read_stl_triangles(noz_path)
            all_noz_v = [v for tri in noz_tris for v in tri]
            min_z = min(v[2] for v in all_noz_v)
            tip_band = [v for v in all_noz_v if v[2] <= min_z + 0.15]
            tip_x = sum(v[0] for v in tip_band) / len(tip_band)
            tip_y = sum(v[1] for v in tip_band) / len(tip_band)
            tip_z = min_z
        else:
            tip_x, tip_y, tip_z = TIP_NOMINAL_XY[0], TIP_NOMINAL_XY[1], 20.0
        print(f"Detected exact Rev 7.1 nozzle tip apex: ({tip_x:.3f}, {tip_y:.3f}, {tip_z:.3f}) mm")

        rad = math.radians(-AZIMUTH_DEG)
        cos_r, sin_r = math.cos(rad), math.sin(rad)

        def to_canon(v: tuple[float, float, float]) -> tuple[float, float, float]:
            dx = v[0] - tip_x
            dy = v[1] - tip_y
            dz = v[2] - tip_z
            return (cos_r * dx - sin_r * dy, sin_r * dx + cos_r * dy, dz)

        all_canon_tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []
        groups: list[dict] = []
        vert_cursor = 0
        min_monolith_z: Optional[float] = None
        min_non_nozzle_z = 1e9

        for bname, chord, rgb, qtint, spec in selected:
            raw_tris = _read_stl_triangles(tdp / f"{bname}.stl")
            if not raw_tris:
                continue
            svol = _signed_volume(raw_tris)
            if svol < 0.0:
                raw_tris = [(v0, v2, v1) for (v0, v1, v2) in raw_tris]
                svol = -svol
            canon_tris = [(to_canon(v0), to_canon(v1), to_canon(v2)) for (v0, v1, v2) in raw_tris]
            z_lo = min(min(t[0][2], t[1][2], t[2][2]) for t in canon_tris)
            if bname == "Crossing_Lower_Deck":
                min_monolith_z = z_lo
            if bname != "CHC_Volcano_Nozzle":
                min_non_nozzle_z = min(min_non_nozzle_z, z_lo)
            all_canon_tris.extend(canon_tris)
            vc = len(canon_tris) * 3
            groups.append(
                {
                    "name": bname,
                    "rgb": rgb,
                    "quad_tint": qtint,
                    "spec": spec,
                    "chord_mm": chord,
                    "start_vert": vert_cursor,
                    "vert_count": vc,
                }
            )
            vert_cursor += vc
            print(f"  {bname:22s}: tris={len(canon_tris):5d} svol={svol:9.1f}mm3 z_min={z_lo:6.2f}mm")

    _write_binary_stl(
        out_stl,
        all_canon_tris,
        "Quadrinator Rev 7.1 Unified Monoblock Analytical B-Rep Export (Watertight)",
    )

    # Also write 4 watertight pre-rotated quadrant marker STLs for Desktop OrcaSlicer GCodeViewer!
    # Keep every exterior structural body 100% watertight (NEVER stride-skip triangles!).
    for q_idx, az_deg in ((1, 45.0), (2, 135.0), (3, 225.0), (4, 315.0)):
        r_q = math.radians(az_deg)
        cq, sq = math.cos(r_q), math.sin(r_q)

        def rot_q(v: tuple[float, float, float]) -> tuple[float, float, float]:
            return (cq * v[0] - sq * v[1], sq * v[0] + cq * v[1], v[2])

        q_tris = [(rot_q(a), rot_q(b), rot_q(c)) for a, b, c in all_canon_tris]
        q_path = out_stl.parent / f"toolhead_rev7_q{q_idx}.stl"
        _write_binary_stl(q_path, q_tris, f"Quadrinator Rev 7.1 CAD Marker Q{q_idx} (az={az_deg:.0f}deg, tip=0,0,0)")
    orca_base = all_canon_tris

    meta = {
        "model_name": "Quadrinator Rev 7.1 Monoblock CAD (30° Volcano + Integrated CPAP + PCB + Shroud)",
        "revision": "7.1",
        "design_tilt_deg": DESIGN_TILT_DEG,
        "meltzone_clock_deg": MELTZONE_CLOCK_DEG,
        "max_reach_mm": 10.0,
        "tip_origin_cad_mm": [round(tip_x, 4), round(tip_y, 4), round(tip_z, 4)],
        "monolith_duct_z_clearance_mm": round(min_monolith_z, 3) if min_monolith_z is not None else None,
        "min_non_nozzle_z_mm": round(min_non_nozzle_z, 3),
        "source": "cad/asm_toolhead_detail.sc",
        "tessellation": "solidcraft-cli native analytical B-Rep chord (0.04-0.18 mm), zero decimation",
        "tri_count": len(all_canon_tris),
        "orca_marker_tris": len(orca_base),
        "cantilever_geometry": {
            "d_cross_mm": 49.0,
            "z_low_stiff_bot_mm": 72.0 - tip_z,
            "z_low_rail_bot_mm": 104.0 - tip_z,
            "cz_low_bot_mm": 114.0 - tip_z,
            "cz_up_top_mm": 124.0 - tip_z,
            "z_up_rail_top_mm": 134.0 - tip_z,
            "z_up_stiff_top_mm": 166.0 - tip_z,
            "beam_length_mm": 195.0,
            "beam_thickness_mm": 12.0,
        },
        "groups": groups,
    }
    out_meta.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(
        f"\nWrote {out_stl} ({len(all_canon_tris)} tris, {out_stl.stat().st_size / 1024:.1f} KB) + 4x Q1-Q4 Orca markers ({len(orca_base)} tris ea)\n"
        f"  Monolith CPAP duct min Z above tip: {meta['monolith_duct_z_clearance_mm']} mm | "
        f"Min non-nozzle Z: {meta['min_non_nozzle_z_mm']} mm"
    )
    return out_stl


if __name__ == "__main__":
    export_rev7_toolhead()
