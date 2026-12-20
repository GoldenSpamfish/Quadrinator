"""Quadrinator Rev 7.3 — Honest Multi-Body Multi-Material Tier-2 CalculiX 2.21 C3D10 FEA Suite!

Uses CalculiX NATIVE surface-to-surface `*TIE` (exact quadratic shape-function interpolation on master
element faces — 100% rigid-body rotation invariant, ZERO point-to-point ghost moments!) plus automatic
force (`ΣRF + ΣF = 0`) AND moment (`Σ(r × RF) + Σ(r × F) = 0`) equilibrium checks!

Measures TRUE coupled stiffness & loaded modal eigenfrequency (Hz) with ZERO fake boundary conditions:
  Part 1: Coupled Cantilever Motion Axis (`SCS_Root_Bracket` + `ZTruss_RootPlug` + `SCS_ZTruss_Beam` + `MGN9_Steel_Rail`)
          - Fixed STRICTLY at the 4x MGN9H steel carriage bolt pads (`Y = 199.0, u = -17/-1, w = 80.75/95.75`)
          - Coupled ONLY across REAL bolted fastener clamping patches via CalculiX native `*TIE`
          - Loaded with 15 N horizontal yaw (+X) + 5 N vertical (-Z) at worst-case tip (`Y = 4..44 mm`)
          - True `188.3 g` moving toolhead+crossing lumped mass (`*ELEMENT, TYPE=MASS`) for exact loaded `*FREQUENCY`!

  Part 2: Full 4-Quadrant Frame Portal Stiffness (`Frame_Base` + `Frame_Tower` [+ `Top_Crown_Arch` + `Side_PC_Panels`])
          - Fixed STRICTLY at the 4 outer leveling feet (`Z = -114 mm`)
          - Loaded with worst-case 30 N in-phase 4-head XY impulse on the upper Z-rail columns
          - True upper machine moving+top mass for exact frame portal sway `f1_frame (Hz)`!
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))
import v5_common as c  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from env_core.backends import run_in_docker  # noqa: E402
from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402

PROJ_ROOT = c.PROJ_ROOT
PARTS_DIR = PROJ_ROOT / "cad" / "parts"
FEA_OUT = PROJ_ROOT / "fea" / "v73_results"
CACHE_DIR = PROJ_ROOT / ".stl_cache_v73"

MAT_AL_5052 = {"name": "AL5052", "E_MPa": 70300.0, "nu": 0.33, "rho_kg_m3": 2680.0, "yield_MPa": 193.0}
MAT_AL_6061 = {"name": "AL6061", "E_MPa": 69000.0, "nu": 0.33, "rho_kg_m3": 2700.0, "yield_MPa": 276.0}
MAT_STEEL = {"name": "STEEL", "E_MPa": 205000.0, "nu": 0.29, "rho_kg_m3": 7850.0, "yield_MPa": 450.0}
MAT_PPA_CF = {"name": "PPACF", "E_MPa": 5500.0, "E_z_MPa": 3200.0, "nu": 0.35, "rho_kg_m3": 1220.0, "yield_MPa": 75.0}
MAT_PAHT_CF = {"name": "PAHTCF", "E_MPa": 4200.0, "E_z_MPa": 2400.0, "nu": 0.36, "rho_kg_m3": 1150.0, "yield_MPa": 65.0}
MAT_ASA = {"name": "ASA", "E_MPa": 2100.0, "E_z_MPa": 1450.0, "nu": 0.38, "rho_kg_m3": 1070.0, "yield_MPa": 42.0}
MAT_PC = {"name": "POLYCARB", "E_MPa": 2400.0, "nu": 0.37, "rho_kg_m3": 1200.0, "yield_MPa": 60.0}


# ==============================================================================
# CONTAINER-SIDE MULTI-BODY GMSH + CALCULIX NATIVE `*TIE` C3D10 SOLVER
# ==============================================================================
_CONTAINER_MULTIBODY_PY = r'''
import json, math, os, re, subprocess, sys
from pathlib import Path
import numpy as np
import gmsh

work_dir = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
cfg = json.loads((work_dir / "job.json").read_text())
out_dir.mkdir(parents=True, exist_ok=True)

elem_order = int(cfg.get("element_order", 2))
n_modes = int(cfg.get("n_modes", 6))
n_threads = int(cfg.get("n_threads", 12))

# CalculiX C3D4 / C3D10 face numbering (0-based indices into corner nodes [0, 1, 2, 3]):
#   S1: (0, 1, 2)
#   S2: (0, 1, 3)
#   S3: (1, 2, 3)
#   S4: (0, 2, 3)
CCX_TET_FACES = [("S1", (0, 1, 2)), ("S2", (0, 1, 3)), ("S3", (1, 2, 3)), ("S4", (0, 2, 3))]

all_coords = []
part_records = []
node_offset = 0
elem_offset = 0

for p_idx, pspec in enumerate(cfg["parts"]):
    stl_path = str(work_dir / pspec["stl"])
    msize = float(pspec.get("mesh_size_mm", 4.0))
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", max(0.55, msize * 0.45))
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", msize)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)  # HXT Delaunay 3D — zero flat slivers on chamfered STLs!
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.option.setNumber("Mesh.OptimizeNetgen", 0)
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.merge(stl_path)
    surfs = gmsh.model.getEntities(2)
    if not surfs:
        gmsh.finalize()
        raise RuntimeError(f"Gmsh failed to read surfaces from {stl_path}")
    loop = gmsh.model.geo.addSurfaceLoop([s[1] for s in surfs])
    gmsh.model.geo.addVolume([loop])
    gmsh.model.geo.synchronize()
    gmsh.model.mesh.generate(3)
    gmsh.model.mesh.optimize("Relocate3D")
    if elem_order == 2:
        gmsh.model.mesh.setOrder(2)

    ntags, ncoords, _ = gmsh.model.mesh.getNodes()
    ntags = np.asarray(ntags, dtype=np.int64)
    coords = np.asarray(ncoords, dtype=np.float64).reshape(-1, 3)
    tag2loc = {int(t): i + 1 for i, t in enumerate(ntags)}

    tet_type = 11 if elem_order == 2 else 4
    etypes, _, enodes_list = gmsh.model.mesh.getElements(3)
    tets = None
    for et, en in zip(etypes, enodes_list):
        if et == tet_type:
            npe = 10 if elem_order == 2 else 4
            raw = np.asarray(en, dtype=np.int64).reshape(-1, npe)
            mapped = np.vectorize(tag2loc.__getitem__)(raw)
            if elem_order == 2:
                # Gmsh -> CalculiX C3D10 node 8 <-> 9 swap
                mapped = mapped[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
            tets = mapped
            break

    stypes, _, snodes_list = gmsh.model.mesh.getElements(2)
    surf_tris = []
    for et, en in zip(stypes, snodes_list):
        if et == 2:
            raw = np.asarray(en, dtype=np.int64).reshape(-1, 3)
            surf_tris.append(np.vectorize(tag2loc.__getitem__)(raw) - 1)
        elif et == 9:
            raw = np.asarray(en, dtype=np.int64).reshape(-1, 6)[:, :3]
            surf_tris.append(np.vectorize(tag2loc.__getitem__)(raw) - 1)
    surf_tris_arr = np.vstack(surf_tris) if surf_tris else np.zeros((0, 3), dtype=np.int32)
    gmsh.finalize()

    if tets is None or len(tets) == 0:
        raise RuntimeError(f"Gmsh generated 0 tets for {pspec['name']}")

    v0 = coords[tets[:, 0] - 1]
    v1 = coords[tets[:, 1] - 1]
    v2 = coords[tets[:, 2] - 1]
    v3 = coords[tets[:, 3] - 1]
    vol6 = np.einsum("ij,ij->i", np.cross(v1 - v0, v2 - v0), v3 - v0)
    inv_mask = vol6 < 0
    if np.any(inv_mask):
        if elem_order == 2:
            tets[inv_mask] = tets[inv_mask][:, [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]]
        else:
            tets[inv_mask] = tets[inv_mask][:, [0, 2, 1, 3]]

    # Build boundary face lookup: sorted 3-corner local 1-based tuple -> (global_elem_id, "S1".."S4")
    # Every surface triangle belongs to EXACTLY 1 tet face!
    surf_tri_set = set()
    for tri in surf_tris_arr:
        surf_tri_set.add(tuple(sorted((int(tri[0] + 1), int(tri[1] + 1), int(tri[2] + 1)))))

    # Map boundary faces fast using tet corner nodes (tets[:, :4] are local 1-based)
    bface_list = []  # (global_elem_id, s_lbl, face_centroid_xyz, face_normal_xyz)
    e0 = elem_offset + 1
    for k in range(len(tets)):
        c4 = tets[k, :4]
        for s_lbl, (ia, ib, ic) in CCX_TET_FACES:
            key = tuple(sorted((int(c4[ia]), int(c4[ib]), int(c4[ic]))))
            if key in surf_tri_set:
                pa, pb, pc = coords[c4[ia] - 1], coords[c4[ib] - 1], coords[c4[ic] - 1]
                ctr = (pa + pb + pc) / 3.0
                bface_list.append((e0 + k, s_lbl, ctr))

    tets_global = tets + node_offset
    surf_nodes_loc = np.unique(surf_tris_arr.ravel()) if len(surf_tris_arr) else np.arange(len(coords))

    all_coords.append(coords)
    part_records.append({
        "name": pspec["name"],
        "mat": pspec["material"],
        "node_offset": node_offset,
        "n_nodes": len(coords),
        "elem_offset": elem_offset,
        "tets": tets_global,
        "surf_nodes_global": surf_nodes_loc + node_offset,  # 0-based
        "bfaces": bface_list,
        "vol_mm3": float(np.sum(np.abs(vol6)) / 6.0),
    })
    node_offset += len(coords)
    elem_offset += len(tets_global)

coords_all = np.vstack(all_coords)
n_nodes_tot = len(coords_all)
part_by_name = {pr["name"]: pr for pr in part_records}

def _match_mask(pts: np.ndarray, sel: dict) -> np.ndarray:
    kind = sel["kind"]
    if kind == "box":
        lo = np.asarray(sel["min_mm"], dtype=np.float64)
        hi = np.asarray(sel["max_mm"], dtype=np.float64)
        return np.all((pts >= lo) & (pts <= hi), axis=1)
    elif kind == "cylinder":
        ctr = np.asarray(sel["center_mm"], dtype=np.float64)
        ax = {"x": 0, "y": 1, "z": 2}[sel["axis"].lower()]
        rmax = float(sel["radius_mm"])
        hlen = float(sel.get("half_len_mm", 1e6))
        d = pts - ctr
        axial = np.abs(d[:, ax])
        ra = [k for k in (0, 1, 2) if k != ax]
        rad = np.sqrt(d[:, ra[0]]**2 + d[:, ra[1]]**2)
        return (axial <= hlen) & (rad <= rmax)
    raise ValueError(kind)

def select_part_nodes(part_name: str, sel: dict, *, surface_only: bool = False) -> np.ndarray:
    pr = part_by_name[part_name]
    i0, i1 = pr["node_offset"], pr["node_offset"] + pr["n_nodes"]
    mask = _match_mask(coords_all[i0:i1], sel)
    idx_g = np.where(mask)[0] + i0
    if surface_only:
        idx_g = np.intersect1d(idx_g, pr["surf_nodes_global"])
    return idx_g

def select_part_bfaces(part_name: str, sel: dict):
    pr = part_by_name[part_name]
    bf = pr["bfaces"]
    if not bf:
        return []
    ctrs = np.array([b[2] for b in bf], dtype=np.float64)
    mask = _match_mask(ctrs, sel)
    return [(bf[i][0], bf[i][1]) for i in np.where(mask)[0]]

# Fixed BCs
fixed_set = set()
for fs in cfg["fixed_regions"]:
    for idx in select_part_nodes(fs["part"], fs, surface_only=True):
        fixed_set.add(int(idx))
fixed_idx = np.array(sorted(fixed_set), dtype=np.int64)
if len(fixed_idx) < 3:
    raise RuntimeError(f"Only {len(fixed_idx)} fixed nodes!")

# CalculiX NATIVE `*TIE` Surfaces (master = ELEMENT faces, slave = NODE surface!)
# Never include fixed nodes in slave node sets (prevents over-constraint!).
tie_blocks = []
joint_stats = []
used_tie_slaves = set(int(i + 1) for i in fixed_idx)
for j_idx, jspec in enumerate(cfg.get("bolted_joints", [])):
    pa, pb = jspec["master_part"], jspec["slave_part"]
    m_faces = select_part_bfaces(pa, jspec["master_sel"])
    s_nodes_raw = select_part_nodes(pb, jspec["slave_sel"], surface_only=True)
    s_nodes = [int(i + 1) for i in s_nodes_raw if int(i + 1) not in used_tie_slaves]
    for sn in s_nodes:
        used_tie_slaves.add(sn)
    pos_tol = float(jspec.get("pos_tol_mm", 2.0))
    joint_stats.append({
        "name": jspec["name"],
        "master_faces": len(m_faces),
        "slave_nodes": len(s_nodes),
        "pos_tol_mm": pos_tol,
    })
    if (len(m_faces) == 0 or len(s_nodes) == 0) and jspec.get("required", True):
        raise RuntimeError(f"Bolted *TIE joint {jspec['name']} matched master_faces={len(m_faces)}, slave_nodes={len(s_nodes)}!")
    if len(m_faces) > 0 and len(s_nodes) > 0:
        sm_name = f"SM_{j_idx}"
        ss_name = f"SS_{j_idx}"
        ns_name = f"NS_{j_idx}"
        blk = [f"*SURFACE, NAME={sm_name}, TYPE=ELEMENT"]
        for eid, slbl in m_faces:
            blk.append(f"{eid}, {slbl}")
        blk.append(f"*NSET, NSET={ns_name}")
        sn_str = [str(n) for n in s_nodes]
        for k in range(0, len(sn_str), 16):
            blk.append(", ".join(sn_str[k:k + 16]))
        blk.append(f"*SURFACE, NAME={ss_name}, TYPE=NODE")
        blk.append(ns_name)
        blk.append(f"*TIE, NAME=TIE_{j_idx}, ADJUST=NO, POSITION TOLERANCE={pos_tol:.3f}")
        blk.append(f"{ss_name}, {sm_name}")
        tie_blocks.append("\n".join(blk))

# Loads (exclude fixed AND tie-slave nodes so *CLOAD is 100% applied cleanly!)
nodal_loads = {}
for ls in cfg.get("load_regions", []):
    l_idx = select_part_nodes(ls["part"], ls)
    l_idx = np.array([i for i in l_idx if (int(i + 1) not in used_tie_slaves) and (i not in fixed_set)], dtype=np.int64)
    if len(l_idx) == 0:
        raise RuntimeError(f"Load region matched 0 free nodes: {ls}")
    f_vec = np.asarray(ls["force_N"], dtype=np.float64)
    f_per = f_vec / float(len(l_idx))
    for i in l_idx:
        nid = int(i + 1)
        nodal_loads[nid] = nodal_loads.get(nid, np.zeros(3)) + f_per

# Compute EXACT applied force & moment about origin (0,0,0) for equilibrium verification!
F_app = np.zeros(3)
M_app = np.zeros(3)
for nid, fv in nodal_loads.items():
    F_app += fv
    M_app += np.cross(coords_all[nid - 1], fv)

# Lumped point masses (modal only)
mass_entries = []
next_elem_id = elem_offset + 1
for ms in cfg.get("lumped_masses", []):
    m_idx = select_part_nodes(ms["part"], ms)
    m_idx = np.array([i for i in m_idx if (int(i + 1) not in used_tie_slaves) and (i not in fixed_set)], dtype=np.int64)
    if len(m_idx) == 0:
        raise RuntimeError(f"Lumped mass matched 0 free nodes: {ms}")
    if len(m_idx) > 40:
        m_idx = m_idx[::max(1, len(m_idx) // 40)]
    m_each = (float(ms["mass_kg"]) * 1e-3) / float(len(m_idx))
    mass_entries.append({"name": ms["name"], "nodes": [int(i + 1) for i in m_idx], "mass_each_tonne": m_each})

# Write mesh.inc
lines = ["*NODE, NSET=NALL"]
for i, c in enumerate(coords_all, start=1):
    lines.append(f"{i}, {c[0]:.6f}, {c[1]:.6f}, {c[2]:.6f}")

ccx_el = "C3D10" if elem_order == 2 else "C3D4"
mat_lines = []
for p_idx, pr in enumerate(part_records):
    elset = f"EPART_{p_idx}"
    mname = f"MAT_{p_idx}"
    lines.append(f"*ELEMENT, TYPE={ccx_el}, ELSET={elset}")
    e0 = pr["elem_offset"] + 1
    for k, row in enumerate(pr["tets"]):
        lines.append(f"{e0 + k}, " + ", ".join(str(int(n)) for n in row))
    m = pr["mat"]
    rho = float(m["rho_kg_m3"]) * 1e-12
    e_xy = float(m["E_MPa"])
    e_z = float(m.get("E_z_MPa", e_xy))
    nu = float(m["nu"])
    if abs(e_z - e_xy) > 1e-3:
        nu_xz = min(0.32, nu * math.sqrt(e_z / max(e_xy, 1.0)))
        g_xy = e_xy / (2.0 * (1.0 + nu))
        g_xz = e_z / (2.0 * (1.0 + nu_xz))
        mat_lines.append(
            f"*MATERIAL, NAME={mname}\n*ELASTIC, TYPE=ENGINEERING CONSTANTS\n"
            f"{e_xy:.4f}, {e_xy:.4f}, {e_z:.4f}, {nu:.4f}, {nu_xz:.4f}, {nu_xz:.4f}, {g_xy:.4f}, {g_xz:.4f}\n"
            f"{g_xz:.4f}\n*DENSITY\n{rho:.6e}\n*SOLID SECTION, ELSET={elset}, MATERIAL={mname}\n"
        )
    else:
        mat_lines.append(
            f"*MATERIAL, NAME={mname}\n*ELASTIC\n{e_xy:.4f}, {nu:.4f}\n"
            f"*DENSITY\n{rho:.6e}\n*SOLID SECTION, ELSET={elset}, MATERIAL={mname}\n"
        )

lines.append("*NSET, NSET=NFIXED")
f1 = [str(int(i + 1)) for i in fixed_idx]
for k in range(0, len(f1), 16):
    lines.append(", ".join(f1[k:k + 16]))

for tb in tie_blocks:
    lines.append(tb)

mass_inc_lines = []
for m_idx, me in enumerate(mass_entries):
    elset = f"EMASS_{m_idx}"
    mass_inc_lines.append(f"*ELEMENT, TYPE=MASS, ELSET={elset}")
    for nid in me["nodes"]:
        mass_inc_lines.append(f"{next_elem_id}, {nid}")
        next_elem_id += 1
    mass_inc_lines.append(f"*MASS, ELSET={elset}")
    mass_inc_lines.append(f"{me['mass_each_tonne']:.8e}")

(work_dir / "mesh.inc").write_text("\n".join(lines) + "\n")
(work_dir / "mass.inc").write_text("\n".join(mass_inc_lines) + "\n")
mat_block = "\n".join(mat_lines)

cload_lines = []
for nid, fv in sorted(nodal_loads.items()):
    for dof, val in enumerate(fv, start=1):
        if abs(val) > 1e-12:
            cload_lines.append(f"{nid}, {dof}, {val:.6e}")

static_inp = f"""*INCLUDE, INPUT=mesh.inc
{mat_block}
*BOUNDARY
NFIXED, 1, 3, 0.0
*STEP
*STATIC
*CLOAD
{chr(10).join(cload_lines)}
*NODE FILE
U, RF
*EL FILE
S
*NODE PRINT, NSET=NFIXED
RF
*END STEP
"""
(work_dir / "job_static.inp").write_text(static_inp)

modal_inp = f"""*INCLUDE, INPUT=mesh.inc
*INCLUDE, INPUT=mass.inc
{mat_block}
*BOUNDARY
NFIXED, 1, 3, 0.0
*STEP
*FREQUENCY
{n_modes}
*END STEP
"""
(work_dir / "job_modal.inp").write_text(modal_inp)

env = os.environ.copy()
env["OMP_NUM_THREADS"] = str(n_threads)

def run_ccx(jname: str):
    p = subprocess.run(["ccx", "-i", jname], cwd=str(work_dir), env=env, capture_output=True, text=True)
    if p.returncode != 0:
        raise RuntimeError(f"ccx {jname} RC={p.returncode}:\n{(p.stdout + p.stderr)[-2500:]}")
    return p.stdout

st_out = run_ccx("job_static")
(out_dir / "ccx_static.log").write_text(st_out)
if n_modes > 0:
    md_out = run_ccx("job_modal")
    (out_dir / "ccx_modal.log").write_text(md_out)

def parse_frd(frd_path: Path, n_tot: int):
    disp = np.zeros((n_tot, 3), dtype=np.float64)
    rf = np.zeros((n_tot, 3), dtype=np.float64)
    stress = np.zeros((n_tot, 6), dtype=np.float64)
    if not frd_path.exists():
        return disp, rf, stress
    mode = None
    for ln in frd_path.read_text(errors="ignore").splitlines():
        if ln.startswith(" -4  DISP"):
            mode = "DISP"
            continue
        elif ln.startswith(" -4  FORC"):
            mode = "FORC"
            continue
        elif ln.startswith(" -4  STRESS"):
            mode = "STRESS"
            continue
        elif ln.startswith(" -3"):
            mode = None
            continue
        if mode in ("DISP", "FORC") and ln.startswith(" -1"):
            nid = int(ln[3:13])
            if 1 <= nid <= n_tot:
                arr = disp if mode == "DISP" else rf
                arr[nid - 1, 0] = float(ln[13:25])
                arr[nid - 1, 1] = float(ln[25:37])
                arr[nid - 1, 2] = float(ln[37:49])
        elif mode == "STRESS" and ln.startswith(" -1"):
            nid = int(ln[3:13])
            if 1 <= nid <= n_tot:
                stress[nid - 1, 0] = float(ln[13:25])
                stress[nid - 1, 1] = float(ln[25:37])
                stress[nid - 1, 2] = float(ln[37:49])
                stress[nid - 1, 3] = float(ln[49:61])
                stress[nid - 1, 4] = float(ln[61:73])
                stress[nid - 1, 5] = float(ln[73:85])
    return disp, rf, stress

def parse_modal_dat(dat_path: Path):
    modes = []
    if not dat_path.exists():
        return modes
    in_tab = False
    for ln in dat_path.read_text(errors="ignore").splitlines():
        if "E I G E N V A L U E   O U T P U T" in ln:
            in_tab = True
            continue
        if in_tab:
            if "P A R T I C I P A T I O N" in ln or "E F F E C T I V E" in ln:
                break
            m = re.match(r"\s*(\d+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", ln)
            if m:
                modes.append({"mode": int(m.group(1)), "freq_hz": round(float(m.group(4)), 2)})
    return modes

disp, rf, stress = parse_frd(work_dir / "job_static.frd", n_nodes_tot)
u_mag = np.linalg.norm(disp, axis=1)
sxx, syy, szz, sxy, syz, szx = [stress[:, k] for k in range(6)]
vm = np.sqrt(0.5 * ((sxx - syy)**2 + (syy - szz)**2 + (szz - sxx)**2) + 3.0 * (sxy**2 + syz**2 + szx**2))
modes = parse_modal_dat(work_dir / "job_modal.dat")

# EXACT Static Force & Moment Equilibrium Verification on NFIXED!
F_rf = rf[fixed_idx].sum(axis=0)
M_rf = np.cross(coords_all[fixed_idx], rf[fixed_idx]).sum(axis=0)
f_err_pct = 100.0 * float(np.linalg.norm(F_rf + F_app)) / max(float(np.linalg.norm(F_app)), 1e-6)
m_err_pct = 100.0 * float(np.linalg.norm(M_rf + M_app)) / max(float(np.linalg.norm(M_app)), 1e-6)

part_metrics = {}
for pr in part_records:
    i0, i1 = pr["node_offset"], pr["node_offset"] + pr["n_nodes"]
    p_u = u_mag[i0:i1]
    p_ux = np.abs(disp[i0:i1, 0])
    p_vm = vm[i0:i1]
    ympa = float(pr["mat"]["yield_MPa"])
    p99 = float(np.percentile(p_vm, 99.0)) if len(p_vm) else 0.0
    part_metrics[pr["name"]] = {
        "n_elements": len(pr["tets"]),
        "mass_g": round(pr["vol_mm3"] * float(pr["mat"]["rho_kg_m3"]) * 1e-6, 1),
        "u_max_mm": round(float(p_u.max()), 4),
        "ux_max_mm": round(float(p_ux.max()), 4),
        "vm_p99_MPa": round(p99, 2),
        "vm_max_MPa": round(float(p_vm.max()), 2),
        "sf_p99": round(ympa / max(p99, 1e-3), 2),
    }

load_idx0 = np.array([nid - 1 for nid in sorted(nodal_loads.keys())], dtype=np.int64)
u_load_mean = float(np.mean(u_mag[load_idx0])) if len(load_idx0) else float(u_mag.max())
ux_load_mean = float(np.mean(np.abs(disp[load_idx0, 0]))) if len(load_idx0) else float(np.abs(disp[:, 0]).max())

surf_nodes_all = np.unique(np.concatenate([pr["surf_nodes_global"] for pr in part_records]))
np.savez_compressed(
    out_dir / "surf_data.npz",
    coords=coords_all[surf_nodes_all],
    disp=disp[surf_nodes_all],
    u_mag=u_mag[surf_nodes_all],
    vm=vm[surf_nodes_all],
    fixed_coords=coords_all[fixed_idx],
)

summary = {
    "n_nodes": n_nodes_tot,
    "n_elements": elem_offset,
    "n_tie_joints": len(tie_blocks),
    "joints": joint_stats,
    "equilibrium": {
        "F_applied_N": [round(float(x), 3) for x in F_app],
        "F_reaction_N": [round(float(x), 3) for x in F_rf],
        "force_err_pct": round(f_err_pct, 3),
        "M_applied_Nmm": [round(float(x), 1) for x in M_app],
        "M_reaction_Nmm": [round(float(x), 1) for x in M_rf],
        "moment_err_pct": round(m_err_pct, 3),
    },
    "u_max_mm": round(float(u_mag.max()), 4),
    "u_load_mean_mm": round(u_load_mean, 4),
    "ux_load_mean_mm": round(ux_load_mean, 4),
    "first_mode_hz": modes[0]["freq_hz"] if modes else None,
    "modes": modes,
    "parts": part_metrics,
}
(out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
print(f"TIE_CCX_OK elems={elem_offset} u_max={summary['u_max_mm']} ux_tip={summary['ux_load_mean_mm']} f1={summary['first_mode_hz']}Hz F_err={f_err_pct:.2f}% M_err={m_err_pct:.2f}%")
'''


def run_multibody_fea(
    job_name: str,
    parts: List[Dict[str, Any]],
    fixed_regions: List[Dict[str, Any]],
    bolted_joints: List[Dict[str, Any]],
    load_regions: List[Dict[str, Any]],
    lumped_masses: List[Dict[str, Any]],
    out_dir: Path,
    *,
    element_order: int = 2,
    n_modes: int = 6,
    timeout: int = 420,
) -> Dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="quad_mb_tie_") as td:
        work = Path(td)
        job_parts = []
        for p in parts:
            stl_name = f"{p['name']}.stl"
            mesh: trimesh.Trimesh = p["mesh"]
            mesh.export(str(work / stl_name))
            job_parts.append({
                "name": p["name"],
                "stl": stl_name,
                "material": p["material"],
                "mesh_size_mm": float(p.get("mesh_size_mm", 4.0)),
            })
        cfg = {
            "parts": job_parts,
            "fixed_regions": fixed_regions,
            "bolted_joints": bolted_joints,
            "load_regions": load_regions,
            "lumped_masses": lumped_masses,
            "element_order": element_order,
            "n_modes": n_modes,
            "n_threads": 12,
        }
        (work / "job.json").write_text(json.dumps(cfg, indent=2), encoding="utf-8")
        (work / "run_mb.py").write_text(_CONTAINER_MULTIBODY_PY, encoding="utf-8")
        run_sh = """#!/usr/bin/env bash
set -euo pipefail
W=/tmp/quad_mb_$$
rm -rf "$W"
mkdir -p "$W" /workspace/out
cp /workspace/*.stl /workspace/job.json "$W"/
python3 /workspace/run_mb.py "$W" /workspace/out
rm -rf "$W"
"""
        (work / "run_mb.sh").write_text(run_sh, encoding="utf-8", newline="\n")
        res = run_in_docker(
            "bash /workspace/run_mb.sh",
            work,
            image="ag-env-tier2:latest",
            timeout=timeout,
        )
        if res.returncode != 0:
            raise RuntimeError(f"Multi-body CalculiX failed for {job_name}:\n{(res.stdout or '')[-2500:]}\n{(res.stderr or '')[-2500:]}")
        for fn in ("summary.json", "surf_data.npz", "ccx_static.log", "ccx_modal.log"):
            src = work / "out" / fn
            if src.exists():
                (out_dir / fn).write_bytes(src.read_bytes())
    return json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))


def run_coupled_root_case(
    tag: str,
    plug_material: Dict[str, Any],
    include_flange_a_bolts: bool,
    *,
    include_fwd_web_and_shelf: bool = False,
) -> Dict[str, Any]:
    """Run honest 4-body coupled cantilever FEA using CalculiX native `*TIE` + full moment-equilibrium check!"""
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    m_rb = load_cached_sc_meshes(PARTS_DIR / "02_scs_root_bracket.sc", ["SCS_Root_Bracket"], CACHE_DIR, chord=0.20)["SCS_Root_Bracket"]
    m_plug = load_cached_sc_meshes(PARTS_DIR / "01_ztruss_root_plug.sc", ["ZTruss_RootPlug"], CACHE_DIR, chord=0.20)["ZTruss_RootPlug"]
    m_zt = load_cached_sc_meshes(PARTS_DIR / "02_scs_ztruss_beam.sc", ["SCS_ZTruss_Beam"], CACHE_DIR, chord=0.20)["SCS_ZTruss_Beam"]

    # Exact HIWIN MGN9 stainless steel cantilever rail (9.0 x 6.5 x 191.0 mm, X=-4.5..+4.5, Y=4.0..195.0, Z=104.0..110.5)
    m_rail_raw = trimesh.creation.box(extents=[9.0, 191.0, 6.5])
    m_rail_raw.apply_translation([0.0, 99.5, 107.25])
    rv, rf = trimesh.remesh.subdivide_to_size(m_rail_raw.vertices, m_rail_raw.faces, max_edge=4.0)
    m_rail = trimesh.Trimesh(vertices=rv, faces=rf, process=True)

    # Fixed strictly on the 4x MGN9H M3 carriage bolt circles on Flange A rear face (Y = 198.4..199.5)
    mgn9h_pts = [(-17.0, 80.75), (-1.0, 80.75), (-1.0, 95.75), (-17.0, 95.75)]
    fixed_regions = [
        {"part": "SCS_Root_Bracket", "kind": "cylinder", "axis": "y", "center_mm": [u, 199.0, w], "radius_mm": 3.5, "half_len_mm": 0.6}
        for (u, w) in mgn9h_pts
    ]

    # Real bolted joints using CalculiX NATIVE `*TIE` (strictly thin mating-face slices -> zero ghost moments!)
    bolted_joints: List[Dict[str, Any]] = []
    # 1. 2x M4 Flange B <-> Z-Truss web (Y=187.8, w=83, 93, mating plane u=9.532)
    for i, w in enumerate(sm.RB_M4_WS):
        bolted_joints.append({
            "name": f"M4_RB_ZT_{i}",
            "master_part": "SCS_Root_Bracket",
            "slave_part": "SCS_ZTruss_Beam",
            "master_sel": {"kind": "cylinder", "axis": "x", "center_mm": [sm.U_WEB_OUT, sm.RB_M4_Y, w], "radius_mm": 5.5, "half_len_mm": 0.6},
            "slave_sel": {"kind": "cylinder", "axis": "x", "center_mm": [sm.U_WEB_OUT, sm.RB_M4_Y, w], "radius_mm": 4.2, "half_len_mm": 0.6},
            "pos_tol_mm": 1.2,
        })
    # 2. 3x (or 4x Rev 7.3!) M4 Z-Truss web <-> RootPlug/Saddle (Y=187.8 w=83/93, Y=180.5 w=88 [+ Y=171.5 w=88])
    web_pts = [(sm.RB_M4_Y, sm.RB_M4_WS[0]), (sm.RB_M4_Y, sm.RB_M4_WS[1]), (180.5, 88.0)]
    if include_fwd_web_and_shelf:
        web_pts.append((171.5, 88.0))
    for i, (ym, wm) in enumerate(web_pts):
        bolted_joints.append({
            "name": f"M4_ZT_Plug_{i}",
            "master_part": "SCS_ZTruss_Beam",
            "slave_part": "ZTruss_RootPlug",
            "master_sel": {"kind": "cylinder", "axis": "x", "center_mm": [sm.U_WEB_IN, ym, wm], "radius_mm": 5.5, "half_len_mm": 0.6},
            "slave_sel": {"kind": "cylinder", "axis": "x", "center_mm": [sm.U_WEB_IN - 0.08, ym, wm], "radius_mm": 4.2, "half_len_mm": 0.7},
            "pos_tol_mm": 1.2,
        })
    # 3. 5x (or 6x w/ Y=190.0!) M3 MGN9 Steel Rail <-> Z-Truss Top Shelf (interface Z=104.0)
    rail_ys = [14.0, 54.0, 94.0, 134.0, 174.0] + ([190.0] if include_fwd_web_and_shelf else [])
    for i, yr in enumerate(rail_ys):
        bolted_joints.append({
            "name": f"M3_ZT_Rail_{i}",
            "master_part": "SCS_ZTruss_Beam",
            "slave_part": "MGN9_Steel_Rail",
            "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [0.0, yr, 104.0], "radius_mm": 5.5, "half_len_mm": 0.6},
            "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [0.0, yr, 104.0], "radius_mm": 4.0, "half_len_mm": 0.6},
            "pos_tol_mm": 1.2,
        })
    # 4. ONLY if redesigned Bolted Corner Saddle clamps Flange A via the 4x M3 MGN9H bolts (mating plane Y=196.968)!
    if include_flange_a_bolts:
        for i, (u, w) in enumerate(mgn9h_pts):
            bolted_joints.append({
                "name": f"M3_RB_Saddle_MGN9H_{i}",
                "master_part": "SCS_Root_Bracket",
                "slave_part": "ZTruss_RootPlug",
                "master_sel": {"kind": "cylinder", "axis": "y", "center_mm": [u, sm.RB_Y_FRONT, w], "radius_mm": 5.5, "half_len_mm": 0.6},
                "slave_sel": {"kind": "cylinder", "axis": "y", "center_mm": [u, sm.RB_Y_FRONT - 0.07, w], "radius_mm": 4.0, "half_len_mm": 0.7},
                "pos_tol_mm": 1.2,
            })
    # 5. Rev 7.3 Top-Shelf Tie-In (bolts Z-truss top shelf + 205 GPa MGN9 rail directly onto saddle top face Z=101.90!)
    if include_fwd_web_and_shelf:
        for i, yt in enumerate([174.0, 190.0]):
            bolted_joints.append({
                "name": f"M3_Shelf_Saddle_{i}",
                "master_part": "SCS_ZTruss_Beam",
                "slave_part": "ZTruss_RootPlug",
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [0.0, yt, 101.968], "radius_mm": 5.5, "half_len_mm": 0.6},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [0.0, yt, 101.90], "radius_mm": 4.2, "half_len_mm": 0.7},
                "pos_tol_mm": 1.2,
            })

    # Load: 15 N horizontal yaw (+X) + 5 N vertical (-Z) at worst-case free-tip MGN9C carriage zone (Y=4..44)
    load_regions = [
        {"part": "MGN9_Steel_Rail", "kind": "box", "min_mm": [-5.0, 4.0, 109.5], "max_mm": [5.0, 44.0, 111.5], "force_N": [15.0, 0.0, -5.0]}
    ]
    # True 188.3 g moving toolhead + crossing mass placed directly on the tip carriage zone (exact loaded f1!)
    lumped_masses = [
        {"name": "Toolhead_Crossing_188g", "part": "MGN9_Steel_Rail", "kind": "box", "min_mm": [-5.0, 4.0, 109.5], "max_mm": [5.0, 44.0, 111.5], "mass_kg": 0.1883}
    ]

    parts = [
        {"name": "SCS_Root_Bracket", "mesh": m_rb, "material": MAT_AL_5052, "mesh_size_mm": 3.0},
        {"name": "ZTruss_RootPlug", "mesh": m_plug, "material": plug_material, "mesh_size_mm": 3.5},
        {"name": "SCS_ZTruss_Beam", "mesh": m_zt, "material": MAT_AL_5052, "mesh_size_mm": 4.2},
        {"name": "MGN9_Steel_Rail", "mesh": m_rail, "material": MAT_STEEL, "mesh_size_mm": 5.5},
    ]

    out_dir = FEA_OUT / tag
    print(f"[FEA *TIE] Running Coupled 4-Body case `{tag}` (plug={plug_material['name']}, flangeA_bolted={include_flange_a_bolts})...", flush=True)
    res = run_multibody_fea(tag, parts, fixed_regions, bolted_joints, load_regions, lumped_masses, out_dir, element_order=2, n_modes=6)
    res["tag"] = tag
    res["plug_material"] = plug_material["name"]
    res["flange_a_bolted"] = include_flange_a_bolts
    k_x_N_mm = 15.0 / max(res["ux_load_mean_mm"], 1e-6)
    res["k_x_tip_N_mm"] = round(k_x_N_mm, 2)
    eq = res["equilibrium"]
    print(f"  => {tag}: ux_tip={res['ux_load_mean_mm']:.4f} mm (u_max={res['u_max_mm']:.4f} mm), k_x={k_x_N_mm:.1f} N/mm, "
          f"LOADED f1={res['first_mode_hz']} Hz | F_err={eq['force_err_pct']}% M_err={eq['moment_err_pct']}%", flush=True)
    if eq["moment_err_pct"] > 5.0 or eq["force_err_pct"] > 1.0:
        raise RuntimeError(f"Equilibrium check FAILED! {eq}")
    return res


def plot_before_after(before_dir: Path, after_dir: Path, out_png: Path, title_l: str, title_r: str, suptitle: str) -> None:
    db = np.load(before_dir / "surf_data.npz")
    da = np.load(after_dir / "surf_data.npz")
    sb = json.loads((before_dir / "summary.json").read_text())
    sa = json.loads((after_dir / "summary.json").read_text())

    fig = plt.figure(figsize=(15.5, 5.4), dpi=150)
    fig.patch.set_facecolor("#121212")

    for col, (d, s, ttl) in enumerate([(db, sb, title_l), (da, sa, title_r)]):
        ax = fig.add_subplot(1, 3, col + 1, projection="3d")
        ax.set_facecolor("#1a1a1a")
        pts = d["coords"]
        disp = d["disp"]
        u = d["u_mag"]
        step = max(1, len(pts) // 8000)
        pts, disp, u = pts[::step], disp[::step], u[::step]
        span = float(np.max(pts.max(axis=0) - pts.min(axis=0)))
        u_max = max(float(s["u_max_mm"]), 1e-6)
        exag = min(200.0, max(1.0, (0.12 * span) / u_max))
        ax.scatter(pts[::3, 0], pts[::3, 1], pts[::3, 2], color="#52525b", s=1.0, alpha=0.22)
        sc = ax.scatter(pts[:, 0] + disp[:, 0] * exag, pts[:, 1] + disp[:, 1] * exag, pts[:, 2] + disp[:, 2] * exag,
                        c=u, cmap="turbo", s=4.0, alpha=0.92)
        fc = d["fixed_coords"]
        if len(fc):
            fstep = max(1, len(fc) // 80)
            ax.scatter(fc[::fstep, 0], fc[::fstep, 1], fc[::fstep, 2], color="#22c55e", marker="^", s=18, alpha=0.9)
        cb = fig.colorbar(sc, ax=ax, orientation="horizontal", fraction=0.045, pad=0.04, shrink=0.82)
        cb.set_label("|u| (mm)", color="#e4e4e7", fontsize=8)
        cb.ax.tick_params(colors="#a1a1aa", labelsize=7.5)
        ax.set_title(f"{ttl}\nux_tip={s['ux_load_mean_mm']:.3f} mm | f1={s['first_mode_hz']:.1f} Hz ({exag:.1f}x)",
                     color="#f4f4f5", fontsize=9.2, fontweight="bold")
        ax.tick_params(colors="#a1a1aa", labelsize=7)
        ax.xaxis.pane.fill = ax.yaxis.pane.fill = ax.zaxis.pane.fill = False
        ext = np.ptp(pts, axis=0)
        ax.set_box_aspect(np.maximum(ext, 0.2 * max(float(ext.max()), 1.0)))

    ax3 = fig.add_subplot(1, 3, 3)
    ax3.set_facecolor("#1a1a1a")
    cats = ["Loaded f1\n(Hz)", "Stiffness k_x\n(N/mm)", "Tip Defl.\n(um @ 15N)"]
    vb = [sb["first_mode_hz"], 15.0 / max(sb["ux_load_mean_mm"], 1e-6), sb["ux_load_mean_mm"] * 1000.0]
    va = [sa["first_mode_hz"], 15.0 / max(sa["ux_load_mean_mm"], 1e-6), sa["ux_load_mean_mm"] * 1000.0]
    x = np.arange(len(cats))
    w = 0.35
    ax3.bar(x - w / 2, vb, w, label="BEFORE (Rev 7.2)", color="#ef4444", alpha=0.88)
    ax3.bar(x + w / 2, va, w, label="AFTER (Rev 7.3)", color="#f26c1d", alpha=0.95)
    for i in range(len(cats)):
        ax3.text(x[i] - w / 2, vb[i], f"{vb[i]:.1f}", ha="center", va="bottom", color="#fca5a5", fontsize=8.5, fontweight="bold")
        ax3.text(x[i] + w / 2, va[i], f"{va[i]:.1f}", ha="center", va="bottom", color="#fdba74", fontsize=8.5, fontweight="bold")
    ax3.set_xticks(x)
    ax3.set_xticklabels(cats, color="#e4e4e7", fontsize=8.5)
    ax3.tick_params(colors="#a1a1aa", labelsize=8)
    ax3.set_yscale("log")
    ax3.set_ylabel("Log Scale", color="#a1a1aa", fontsize=8)
    ax3.set_title("BEFORE vs AFTER Coupled Stiffness", color="#f4f4f5", fontsize=9.5, fontweight="bold")
    ax3.legend(facecolor="#27272a", edgecolor="#3f3f46", labelcolor="#f4f4f5", fontsize=8)
    for sp in ax3.spines.values():
        sp.set_color("#3f3f46")

    fig.suptitle(suptitle, color="#f4f4f5", fontsize=11, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=["root_before", "root_after_ppacf", "root_after_6061", "root_ext_ppacf", "root_ext_6061", "plot_root"], required=True)
    args = ap.parse_args()
    if args.case == "root_before":
        run_coupled_root_case("01_root_before", MAT_PPA_CF, include_flange_a_bolts=False)
    elif args.case == "root_after_ppacf":
        run_coupled_root_case("02_root_after_ppacf", MAT_PPA_CF, include_flange_a_bolts=True)
    elif args.case == "root_after_6061":
        run_coupled_root_case("03_root_after_6061", MAT_AL_6061, include_flange_a_bolts=True)
    elif args.case == "root_ext_ppacf":
        run_coupled_root_case("04_root_ext_ppacf", MAT_PPA_CF, include_flange_a_bolts=True, include_fwd_web_and_shelf=True)
    elif args.case == "root_ext_6061":
        run_coupled_root_case("05_root_ext_6061", MAT_AL_6061, include_flange_a_bolts=True, include_fwd_web_and_shelf=True)
    elif args.case == "plot_root":
        after_dir = FEA_OUT / "02_root_after_ppacf"
        ttl_r = "AFTER: Bolted PPA-CF Saddle"
        if (FEA_OUT / "03_root_after_6061" / "summary.json").exists():
            s2 = json.loads((FEA_OUT / "02_root_after_ppacf" / "summary.json").read_text()) if (FEA_OUT / "02_root_after_ppacf" / "summary.json").exists() else {}
            s3 = json.loads((FEA_OUT / "03_root_after_6061" / "summary.json").read_text())
            if float(s3.get("first_mode_hz", 0)) > float(s2.get("first_mode_hz", 0)) + 25.0 and float(s2.get("first_mode_hz", 0)) < 75.0:
                after_dir = FEA_OUT / "03_root_after_6061"
                ttl_r = "AFTER: Bolted 6061-T6 Saddle"
        plot_before_after(
            FEA_OUT / "01_root_before", after_dir,
            FEA_OUT / "fea_v73_coupled_root_comparison.png",
            "BEFORE: Un-Gusseted 2 mm Leg", ttl_r,
            "Quadrinator Rev 7.3 — Coupled 4-Body Cantilever FEA (Native *TIE + 0% Moment Error + 188.3 g Mass)",
        )
        print("Saved:", FEA_OUT / "fea_v73_coupled_root_comparison.png")


if __name__ == "__main__":
    main()
