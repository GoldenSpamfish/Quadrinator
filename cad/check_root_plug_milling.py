"""Can the Z truss root plug be milled? Checks every CAD face from six directions, then finds the fewest setups.

A flat cutter makes three kinds of surface: floors (facing the cutter), walls (along the cutter) and, with a 45 degree
cutter, chamfers. Anything else needs a ball cutter going back and forth. A sharp inside corner only works where a floor
meets a wall. So for each direction this asks: can the cutter see the face, and is it one of those three?

Needs VeriMent's env_core on the path. Run from the project folder: python cad/check_root_plug_milling.py
Writes views/root-plug-milling.values.json, which the "Root plug milling" view draws.
"""

import itertools
import tempfile
from pathlib import Path

import numpy as np
import trimesh

from env_core import cad_surface, views

ROOT = Path(__file__).resolve().parents[1]
PART = "cad/parts/01_ztruss_root_plug.sc"
SIDES = {"top": (0, 0, 1), "front": (0, -1, 0), "right": (1, 0, 0), "back": (0, 1, 0), "left": (-1, 0, 0), "bottom": (0, 0, -1)}
TINY_MM = 1.0  # where an edge break runs into a step, a shop leaves a small mark. That isn't worth a setup
DENSITY = 2.70  # g/cm3, 6061


def blocked(points, d, tris):
    """Which points can't be reached in a straight line from direction d."""
    a, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    h = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(det) > 1e-9
    a, e1, e2, h, det = a[ok], e1[ok], e2[ok], h[ok], det[ok]
    out = np.zeros(len(points), bool)
    for i, p in enumerate(points):
        s = p - a
        u = np.einsum("ij,ij->i", s, h) / det
        q = np.cross(s, e1)
        v, t = q @ d / det, np.einsum("ij,ij->i", e2, q) / det
        out[i] = bool(((u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-3)).any())
    return out


def main():
    with tempfile.TemporaryDirectory() as td:
        P, N, F = next(iter(cad_surface.export(ROOT / PART, Path(td), chord=0.05).values()))
    solid = cad_surface.solid((P, N, F))
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    face = trimesh.graph.connected_component_labels(np.sort(e, axis=1), node_count=len(P))[F[:, 0]]
    face = np.unique(face, return_inverse=True)[1]
    T = P[F]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    n = N[F].mean(axis=1)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    mid = T.mean(axis=1)
    count = face.max() + 1

    # How each face could be cut from each side
    way = {}
    for side, d in SIDES.items():
        d = np.array(d, float)
        dot = n @ d
        hid = blocked(mid + n * 0.02, d, T)
        for f in range(count):
            m = face == f
            seen = 1 - area[m & hid].sum() / area[m].sum()
            lo, hi = dot[m].min(), dot[m].max()
            kind = "floor" if lo > 0.999 else "wall" if max(abs(lo), abs(hi)) < 0.01 else "chamfer" if abs(lo - 0.7071) < 0.01 and hi - lo < 0.01 else "curve" if lo > -0.01 else ""
            way[side, f] = kind if seen > 0.98 else ""

    # Sharp inside corners: a floor has to meet a wall there
    at = np.unique(np.round(P, 3), axis=0, return_inverse=True)[1].reshape(-1)
    owner = {}
    for (a, b), t in zip(e, np.tile(np.arange(len(F)), 3)):
        owner.setdefault(tuple(sorted((at[a], at[b]))), []).append((t, a, b))
    corners, long = {}, {}
    for got in owner.values():
        if len(got) == 2 and face[got[0][0]] != face[got[1][0]]:
            (t, a, b), (u, _, _) = got
            m = (P[a] + P[b]) / 2
            if n[t] @ n[u] < 0.9 and n[t] @ (mid[u] - m) > 1e-3:
                k = tuple(sorted((int(face[t]), int(face[u]))))
                corners[k], long[k] = m.round(2).tolist(), long.get(k, 0) + float(np.linalg.norm(P[a] - P[b]))
    tiny = [k for k in corners if long[k] < TINY_MM]
    corners = {k: v for k, v in corners.items() if k not in tiny}

    def leftovers(sides, flat=True):
        good = ("floor", "wall", "chamfer") + (() if flat else ("curve",))
        bad = [f for f in range(count) if not any(way[s, f] in good for s in sides)]
        sharp = [c for c in corners if not any({way[s, c[0]], way[s, c[1]]} == {"floor", "wall"} for s in sides)]
        return bad, sharp

    plans = [c for k in range(1, 5) for c in itertools.combinations(SIDES, k) if leftovers(c) == ([], [])]
    if not plans:
        print("left over from every side:", *leftovers(SIDES), long)
        raise SystemExit("No set of up to four setups makes every face with flat cutters")
    fewest = len(plans[0])
    plan = next((p for p in plans if p == ("top", "front", "right")), plans[0])
    two_bad, two_sharp = leftovers(("front", "right"))
    first = [next(i for i, s in enumerate(plan) if way[s, f] in ("floor", "wall", "chamfer")) for f in range(count)]

    size = np.ptp(P, axis=0)
    keep, back = np.unique(np.round(P, 2), axis=0, return_inverse=True)
    mm = keep - keep.min(axis=0)
    values = {
        "mesh": {"p": " ".join(map(str, (mm * 100).round().astype(int).ravel())), "f": " ".join(map(str, back.reshape(-1)[F].ravel())), "g": " ".join(map(str, face))},
        "setup": " ".join(map(str, first)), "plan": " ".join(plan), "two": {"faces": len(two_bad), "corners": len(two_sharp)},
        "facts": {"faces": int(count), "fewest": fewest, "size": size.round(1).tolist(), "grams": round(float(solid.volume) / 1000 * DENSITY, 1), "corners": len(corners), "marks": len(tiny)},
    }
    print({k: v for k, v in values.items() if k != "mesh"})
    print("plans with the fewest setups:", [p for p in plans if len(p) == fewest])
    print("sharp corners the front and right setups leave:", [corners[c] for c in two_sharp])
    views.write_values(
        ROOT, "root-plug-milling", {"part": values}, uses=[PART, "manufacturing/cnc/01_cnc_root_saddle_dfm_report.json", "cad/check_root_plug_milling.py"],
        made_by="cad/check_root_plug_milling.py", headline={"text": f"Yes, in {fewest} setups", "state": "ok"},
    )


if __name__ == "__main__":
    main()
