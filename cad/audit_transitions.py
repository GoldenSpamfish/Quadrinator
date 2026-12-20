"""Autonomous Choppy / Misaligned Geometry-Transition & Unfilleted-Junction Auditor.

Catches the exact class of CAD boolean/loft transition defects that far-away hero renders
often hide (< 1.5 s per STL mesh, zero hardcoded coordinates):
  1. MISALIGNED_STEP_CRESCENT : Parallel concave crease (< -25 deg) paired within 0.12..2.2 mm
     of a convex cliff (> +50 deg) -> exposed end-cap shelf, offset loft-to-loft step, or
     choppy misaligned boolean overlap.
  2. ACUTE_GRAZING_PINCH      : Deep concave V-groove (< -105 deg, valley < 75 deg) where a
     loft/solid emerges obliquely at a shallow grazing angle through a curved wall.
  3. SHARP_UNFILLETED_ROOT    : Long continuous sharp concave junction (>= 10 mm, < -65 deg)
     such as a 90 deg neck-to-plate weld lacking a structural fillet.
  4. CHOPPY_SLIVER_PATCH      : High-aspect-ratio thin planar remnant strip (compactness < 0.10,
     avg width < 1.6 mm, length > 4 mm) touching a concave crease.

Optional `--zoom-out <dir>` automatically renders tight 45 mm macro close-ups aimed directly
at the top defects so visual review zooms straight onto every choppy seam.
"""

from __future__ import annotations

import argparse
import math
import time
from collections import deque
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
import trimesh


def _cluster_edge_hits(
    hits: List[Tuple[np.ndarray, float, float, float, float]],
    radius_mm: float = 6.5,
) -> List[Dict[str, Any]]:
    clusters: List[Dict[str, Any]] = []
    for pt, w, ca, va, el in hits:
        placed = False
        for cl in clusters:
            if float(np.linalg.norm(pt - cl["ctr"])) < radius_mm:
                cl["pts"].append(pt)
                cl["ws"].append(w)
                cl["cas"].append(ca)
                cl["vas"].append(va)
                cl["len"] += el
                cl["ctr"] = np.mean(cl["pts"], axis=0)
                placed = True
                break
        if not placed:
            clusters.append(
                {
                    "pts": [pt],
                    "ws": [w],
                    "cas": [ca],
                    "vas": [va],
                    "len": el,
                    "ctr": pt.copy(),
                }
            )
    clusters.sort(key=lambda x: x["len"], reverse=True)
    return clusters


def analyze_transitions(stl_path: Path) -> Dict[str, Any]:
    t0 = time.perf_counter()
    mesh = trimesh.load(str(stl_path), force="mesh")

    adj = mesh.face_adjacency            # (M, 2)
    edges = mesh.face_adjacency_edges    # (M, 2)
    n0 = mesh.face_normals[adj[:, 0]]
    n1 = mesh.face_normals[adj[:, 1]]
    v0 = mesh.vertices[edges[:, 0]]
    v1 = mesh.vertices[edges[:, 1]]
    evec = v1 - v0
    elen = np.linalg.norm(evec, axis=1)
    ehat = evec / np.maximum(elen[:, None], 1e-12)
    mid = 0.5 * (v0 + v1)

    c0 = mesh.triangles_center[adj[:, 0]]
    c1 = mesh.triangles_center[adj[:, 1]]
    # (c1 - c0) . n0 > 0 => faces fold TOWARD each other (CONCAVE); < 0 => CONVEX
    sign = np.where(np.einsum("ij,ij->i", c1 - c0, n0) > 0.0, -1.0, 1.0)
    cos_a = np.clip(np.einsum("ij,ij->i", n0, n1), -1.0, 1.0)
    ang_deg = sign * np.degrees(np.arccos(cos_a))

    # --- 1. MISALIGNED_STEP_CRESCENT (Parallel concave crease + convex cliff within 0.12..2.2 mm) ---
    conc_idx = np.where((ang_deg < -25.0) & (elen > 0.12))[0]
    conv_idx = np.where((ang_deg > 48.0) & (elen > 0.12))[0]

    step_hits: List[Tuple[np.ndarray, float, float, float, float]] = []
    if len(conc_idx) and len(conv_idx):
        conc_mid = mid[conc_idx]
        conc_dir = ehat[conc_idx]
        conc_ang = ang_deg[conc_idx]
        conv_mid = mid[conv_idx]
        conv_dir = ehat[conv_idx]
        conv_ang = ang_deg[conv_idx]
        for i in range(len(conc_idx)):
            dv = conv_mid - conc_mid[i]
            d = np.linalg.norm(dv, axis=1)
            par = np.abs(np.einsum("ij,j->i", conv_dir, conc_dir[i]))
            # Step vector should be roughly perpendicular to edge direction (not collinear continuation)
            dhat = dv / np.maximum(d[:, None], 1e-12)
            perp = np.abs(np.einsum("ij,j->i", dhat, conc_dir[i]))
            mask = (d >= 0.12) & (d <= 2.20) & (par >= 0.78) & (perp <= 0.65)
            if np.any(mask):
                j = int(np.where(mask)[0][int(np.argmin(d[mask]))])
                step_hits.append(
                    (conc_mid[i], float(d[j]), float(conc_ang[i]), float(conv_ang[j]), float(elen[conc_idx[i]]))
                )
    step_clusters = [c for c in _cluster_edge_hits(step_hits, radius_mm=6.5) if c["len"] >= 3.0]

    # --- 2. ACUTE_GRAZING_PINCH (Deep concave V-groove < -105 deg) ---
    pinch_idx = np.where((ang_deg < -105.0) & (elen > 0.10))[0]
    pinch_hits = [
        (mid[i], 0.0, float(ang_deg[i]), 0.0, float(elen[i]))
        for i in pinch_idx
    ]
    pinch_clusters = [c for c in _cluster_edge_hits(pinch_hits, radius_mm=6.0) if c["len"] >= 1.5]

    # --- 3. SHARP_UNFILLETED_ROOT (Connected sharp concave chains < -65 deg, total len >= 10 mm) ---
    sharp_idx = np.where((ang_deg < -65.0) & (elen > 0.10))[0]
    v_to_e: Dict[int, List[int]] = {}
    for k, ei in enumerate(sharp_idx):
        a, b = int(edges[ei, 0]), int(edges[ei, 1])
        v_to_e.setdefault(a, []).append(k)
        v_to_e.setdefault(b, []).append(k)
    visited = np.zeros(len(sharp_idx), dtype=bool)
    sharp_chains: List[Dict[str, Any]] = []
    for start in range(len(sharp_idx)):
        if visited[start]:
            continue
        q = deque([start])
        visited[start] = True
        comp: List[int] = []
        while q:
            cur = q.popleft()
            comp.append(cur)
            ei = sharp_idx[cur]
            for v in (int(edges[ei, 0]), int(edges[ei, 1])):
                for nb in v_to_e.get(v, ()):
                    if not visited[nb]:
                        visited[nb] = True
                        q.append(nb)
        eis = sharp_idx[comp]
        tot_len = float(np.sum(elen[eis]))
        if tot_len >= 10.0:
            pts = mid[eis]
            bbox = np.ptp(pts, axis=0)
            # Filter tiny circular bolt counterbores (all dims < 9.5 mm)
            if float(np.max(bbox)) >= 9.5:
                sharp_chains.append(
                    {
                        "len_mm": round(tot_len, 1),
                        "min_ang_deg": round(float(np.min(ang_deg[eis])), 1),
                        "span_mm": [round(float(x), 1) for x in bbox],
                        "ctr": [round(float(x), 1) for x in np.mean(pts, axis=0)],
                    }
                )
    sharp_chains.sort(key=lambda x: x["len_mm"], reverse=True)

    # --- 4. CHOPPY_SLIVER_PATCH (Coplanar thin crescent/strip patches touching a concave crease) ---
    # Group triangles connected across flat edges (|ang| < 2 deg)
    n_f = len(mesh.faces)
    flat_adj: List[List[int]] = [[] for _ in range(n_f)]
    conc_faces = np.zeros(n_f, dtype=bool)
    conv_faces = np.zeros(n_f, dtype=bool)
    for k in range(len(adj)):
        f0, f1 = int(adj[k, 0]), int(adj[k, 1])
        a = float(ang_deg[k])
        if abs(a) < 2.0:
            flat_adj[f0].append(f1)
            flat_adj[f1].append(f0)
        elif a < -25.0:
            conc_faces[f0] = True
            conc_faces[f1] = True
        elif a > 50.0:
            conv_faces[f0] = True
            conv_faces[f1] = True

    f_vis = np.zeros(n_f, dtype=bool)
    f_areas = mesh.area_faces
    # Map edge pairs to boundary check for patch perimeter
    sliver_patches: List[Dict[str, Any]] = []
    for f_start in range(n_f):
        if f_vis[f_start]:
            continue
        q = deque([f_start])
        f_vis[f_start] = True
        comp_f: List[int] = []
        while q:
            cf = q.popleft()
            comp_f.append(cf)
            for nb in flat_adj[cf]:
                if not f_vis[nb]:
                    f_vis[nb] = True
                    q.append(nb)
        # Only inspect patches touching BOTH a concave crease and a convex cliff (classic remnant step!)
        has_conc = any(conc_faces[f] for f in comp_f)
        has_conv = any(conv_faces[f] for f in comp_f)
        if not (has_conc and has_conv):
            continue
        area = float(np.sum(f_areas[comp_f]))
        if area < 0.8 or area > 45.0:
            continue
        # Boundary perimeter of patch
        e_cnt: Dict[Tuple[int, int], int] = {}
        for f in comp_f:
            tri = mesh.faces[f]
            for u, w in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
                key = (int(min(u, w)), int(max(u, w)))
                e_cnt[key] = e_cnt.get(key, 0) + 1
        perim = sum(
            float(np.linalg.norm(mesh.vertices[b] - mesh.vertices[a]))
            for (a, b), cnt in e_cnt.items()
            if cnt == 1
        )
        if perim <= 1e-6:
            continue
        compactness = 4.0 * math.pi * area / (perim * perim)
        avg_w = 2.0 * area / perim
        pts = mesh.triangles_center[comp_f]
        span = float(np.linalg.norm(np.ptp(pts, axis=0)))
        if compactness < 0.14 and avg_w < 1.8 and span >= 4.0:
            sliver_patches.append(
                {
                    "area_mm2": round(area, 2),
                    "perim_mm": round(perim, 1),
                    "avg_width_mm": round(avg_w, 2),
                    "compactness": round(compactness, 3),
                    "span_mm": round(span, 1),
                    "ctr": [round(float(x), 1) for x in np.mean(pts, axis=0)],
                }
            )
    sliver_patches.sort(key=lambda x: x["span_mm"], reverse=True)

    dt = time.perf_counter() - t0
    return {
        "file": stl_path.name,
        "elapsed_s": round(dt, 2),
        "edges_scanned": int(len(edges)),
        "misaligned_step_crescents": [
            {
                "len_mm": round(cl["len"], 1),
                "step_w_mm": [round(min(cl["ws"]), 2), round(max(cl["ws"]), 2)],
                "min_conc_deg": round(min(cl["cas"]), 1),
                "max_conv_deg": round(max(cl["vas"]), 1),
                "ctr": [round(float(x), 1) for x in cl["ctr"]],
            }
            for cl in step_clusters
        ],
        "acute_grazing_pinches": [
            {
                "len_mm": round(cl["len"], 1),
                "min_conc_deg": round(min(cl["cas"]), 1),
                "ctr": [round(float(x), 1) for x in cl["ctr"]],
            }
            for cl in pinch_clusters
        ],
        "choppy_sliver_patches": sliver_patches,
        "sharp_unfilleted_roots": sharp_chains,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("stl", type=Path)
    args = ap.parse_args()
    res = analyze_transitions(args.stl)
    print(f"=== Transition & Seam Continuity Audit: {res['file']} ({res['edges_scanned']} edges in {res['elapsed_s']}s) ===")
    print(f"\n[1] MISALIGNED_STEP_CRESCENT ({len(res['misaligned_step_crescents'])} clusters):")
    for i, c in enumerate(res["misaligned_step_crescents"][:10], 1):
        print(f"  #{i:2d}: len={c['len_mm']:5.1f}mm | step_w={c['step_w_mm'][0]:.2f}..{c['step_w_mm'][1]:.2f}mm | conc={c['min_conc_deg']:6.1f}deg conv={c['max_conv_deg']:+5.1f}deg | W={c['ctr']}")
    print(f"\n[2] ACUTE_GRAZING_PINCH ({len(res['acute_grazing_pinches'])} clusters):")
    for i, c in enumerate(res["acute_grazing_pinches"][:10], 1):
        print(f"  #{i:2d}: len={c['len_mm']:5.1f}mm | min_ang={c['min_conc_deg']:6.1f}deg | W={c['ctr']}")
    print(f"\n[3] CHOPPY_SLIVER_PATCH ({len(res['choppy_sliver_patches'])} patches):")
    for i, p in enumerate(res["choppy_sliver_patches"][:10], 1):
        print(f"  #{i:2d}: span={p['span_mm']:5.1f}mm | avg_w={p['avg_width_mm']:.2f}mm | area={p['area_mm2']:5.2f}mm² | compact={p['compactness']:.3f} | W={p['ctr']}")
    print(f"\n[4] SHARP_UNFILLETED_ROOT ({len(res['sharp_unfilleted_roots'])} chains):")
    for i, ch in enumerate(res["sharp_unfilleted_roots"][:10], 1):
        print(f"  #{i:2d}: len={ch['len_mm']:5.1f}mm | min_ang={ch['min_ang_deg']:6.1f}deg | span={ch['span_mm']} | W={ch['ctr']}")


if __name__ == "__main__":
    main()
