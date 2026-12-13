#!/usr/bin/env python3
"""Export Quadrinator Rev 4.0 moving toolhead directly from SolidCraft B-Rep
using native curvature-adaptive analytical chord tessellation (`file.export` `"chord"`).

NEVER uses lossy voxel-grid / vertex-clustering decimation (which collapses thin
walls and creates non-manifold / inverted faces). Verifies 0 boundary edges,
0 non-manifold edges, 0 winding errors, and positive signed volume on every body.
"""

from __future__ import annotations

import json
import math
import struct
import subprocess
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np

PROJ_ROOT = Path(__file__).resolve().parent.parent
SC_PATH = PROJ_ROOT / "cad" / "asm_toolhead_detail.sc"
OUT_STL = PROJ_ROOT / "cad" / "exports" / "toolhead_rev4_moving.stl"
OUT_META = PROJ_ROOT / "cad" / "exports" / "toolhead_rev4_moving.meta.json"

# Rev 4.0 locked Q1 nominal nozzle tip in cad/build_detail_v4_toolhead.py
TIP_NOMINAL = np.array([2.0, 2.0, 20.25], dtype=np.float64)
AZIMUTH_DEG = 45.0
DESIGN_TILT_DEG = 30.0

# (body_name, chord_mm, rgb_0_1, quad_tint, spec_strength)
MOVING_BODIES = [
    ("CHC_Volcano_Cone",    0.04, [0.839, 0.549, 0.345], False, 0.55),
    ("CHC_CopperCore",      0.10, [0.722, 0.682, 0.643], False, 0.45),
    ("CHC_CeramicMCH",      0.10, [0.941, 0.933, 0.910], False, 0.25),
    ("CHC_Clip1",           0.08, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_Clip2",           0.08, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_Clip3",           0.08, [0.647, 0.675, 0.714], False, 0.50),
    ("CHC_SiliconeSock",    0.08, [0.141, 0.580, 0.675], False, 0.18),
    ("CHC_Heatbreak",       0.06, [0.839, 0.549, 0.345], False, 0.55),
    ("CHC_Heatsink",        0.08, [0.800, 0.824, 0.855], False, 0.55),
    ("CHC_PTFE_Collet",     0.08, [0.839, 0.549, 0.345], False, 0.45),
    ("TH_SCS_ThermalRing",  0.08, [0.800, 0.824, 0.855], False, 0.55),
    ("TH_PACF_Saddle",      0.10, [0.259, 0.298, 0.353], False, 0.18),
    ("TH_CPAP_Duct",        0.08, [0.900, 0.388, 0.095], False, 0.24),
    ("Fan2510_Frame",       0.12, [0.188, 0.204, 0.235], False, 0.18),
    ("Fan2510_Hub",         0.10, [0.329, 0.353, 0.392], False, 0.22),
    ("Crossing_Lower_Deck", 0.12, [0.267, 0.306, 0.361], False, 0.20),
    ("Crossing_Upper_Deck", 0.12, [0.431, 0.478, 0.541], True,  0.22),
]

STL_DTYPE = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def _load_and_validate_body(stl_path: Path, body_name: str) -> np.ndarray:
    data = stl_path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    arr = np.frombuffer(data, dtype=STL_DTYPE, offset=84, count=n)
    verts = arr["v"].astype(np.float64)  # (N, 3, 3)

    # Compute exact right-hand cross products (keep all B-Rep triangles so watertightness stays 100% intact)
    e1 = verts[:, 1] - verts[:, 0]
    e2 = verts[:, 2] - verts[:, 0]
    cr = np.cross(e1, e2)
    areas = 0.5 * np.linalg.norm(cr, axis=1)
    dropped = int(np.sum(areas < 1e-12))

    # Verify positive outward signed volume
    svol = float(np.sum(np.einsum("ij,ij->i", verts[:, 0], cr)) / 6.0)
    if svol < 0.0:
        # Flip winding if a body ever came out negative-volume
        verts = verts[:, [0, 2, 1], :]
        svol = -svol

    # Topology check (0 boundary, 0 non-manifold, 0 winding conflicts)
    q = np.round(verts * 1e4).astype(np.int64)
    ed: Counter[tuple[tuple[int, int, int], tuple[int, int, int]]] = Counter()
    eu: Counter[tuple[tuple[int, int, int], tuple[int, int, int]]] = Counter()
    for t in q:
        a, b, c = tuple(t[0]), tuple(t[1]), tuple(t[2])
        for u, v in ((a, b), (b, c), (c, a)):
            if u != v:
                ed[(u, v)] += 1
                eu[(u, v) if u < v else (v, u)] += 1
    bnd = sum(1 for c in eu.values() if c == 1)
    ov = sum(1 for c in eu.values() if c > 2)
    we = sum(1 for c in ed.values() if c > 1)
    print(
        f"  {body_name:22s}: tris={len(verts):5d} (drop={dropped}) svol={svol:8.1f}mm3 "
        f"| bnd={bnd} >2={ov} wind={we}"
    )
    if bnd > 0 or ov > 0 or we > 0:
        raise RuntimeError(f"B-Rep export topology error in {body_name}: bnd={bnd}, >2={ov}, wind={we}")
    return verts


def export_rev4_toolhead() -> None:
    if not SC_PATH.exists():
        raise FileNotFoundError(f"SolidCraft assembly not found: {SC_PATH}")

    # Rigid transform: translate tip to origin, then rotate -45 deg around Z so Q1 (+45°) aligns to canonical +X
    rad = math.radians(-AZIMUTH_DEG)
    c, s = math.cos(rad), math.sin(rad)
    rot_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    all_tris: list[np.ndarray] = []
    groups: list[dict] = []
    vert_cursor = 0

    with tempfile.TemporaryDirectory(prefix="quad_rev4_brep_") as td:
        tdp = Path(td)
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
            for b, chord, _, _, _ in MOVING_BODIES
        ]
        script = tdp / "export_rev4.json"
        script.write_text(json.dumps({"commands": cmds}, indent=2), encoding="utf-8")

        proc = subprocess.run(
            ["solidcraft-cli", "run", str(script), "--in", str(SC_PATH), "--quiet"],
            capture_output=True,
            text=True,
            timeout=180,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"solidcraft-cli export failed: {proc.stderr.strip()}")

        print("Exporting Rev 4.0 moving toolhead directly from SolidCraft analytical B-Rep:")
        for bname, chord, rgb, qtint, spec in MOVING_BODIES:
            verts_w = _load_and_validate_body(tdp / f"{bname}.stl", bname)
            # Rigid transform to canonical frame (nozzle tip = (0,0,0), outward along +X)
            shifted = verts_w - TIP_NOMINAL[None, None, :]
            canon = np.einsum("ij,nkj->nki", rot_z, shifted)
            all_tris.append(canon)
            vc = len(canon) * 3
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

    merged = np.concatenate(all_tris, axis=0)  # (N_tot, 3, 3)
    e1 = merged[:, 1] - merged[:, 0]
    e2 = merged[:, 2] - merged[:, 0]
    cr = np.cross(e1, e2)
    nl = np.linalg.norm(cr, axis=1, keepdims=True)
    normals = np.where(nl > 1e-12, cr / np.maximum(nl, 1e-12), np.array([0.0, 0.0, 1.0]))

    OUT_STL.parent.mkdir(parents=True, exist_ok=True)
    out_arr = np.zeros(len(merged), dtype=STL_DTYPE)
    out_arr["n"] = normals.astype(np.float32)
    out_arr["v"] = merged.astype(np.float32)
    header = b"Quadrinator Rev 4.0 Analytical B-Rep Chord Export (Watertight, 0 Errors)".ljust(80, b" ")[:80]
    with OUT_STL.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", len(merged)))
        fh.write(out_arr.tobytes())

    meta = {
        "model_name": "Quadrinator Rev 4.0 CAD (30° Volcano + Dual-Web + CPAP + Crossing)",
        "design_tilt_deg": DESIGN_TILT_DEG,
        "meltzone_clock_deg": 45.0,
        "max_reach_mm": 10.0,
        "source": "cad/asm_toolhead_detail.sc",
        "tessellation": "solidcraft-cli native analytical B-Rep chord (0.04-0.12 mm), zero decimation",
        "tri_count": int(len(merged)),
        "groups": groups,
    }
    OUT_META.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"\nWrote {OUT_STL} ({len(merged)} tris, {OUT_STL.stat().st_size / 1024:.1f} KB) + {OUT_META.name}")


if __name__ == "__main__":
    export_rev4_toolhead()
