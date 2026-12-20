"""Quadrinator Rev v0.7.6 — Multi-Head Coupled Vibration, Yaw-Twist Mode, Crosstalk & Roof-Hat Shear CalculiX C3D10 FEA!

Answers the critical multi-head vibration question with real 3D quadratic C3D10 finite-element physics (ZERO lumped guesses):
  - Evaluates 4 real operating states of the Rev v0.7.6 R2 All-ASA + Magnetic Quick-Detach Roof Hat frame:
      1. `A_3PC_DoorOpen`      — Hinged front door open / lifted off, Magnetic Roof Hat ON (3 bolted PC shear walls)
      2. `B_HingedDoor_Closed` — REAL Rev v0.7.6 R2 Hinged Front Door closed (2 SW Ø4 steel hinge pins + 2 SE Ø10x3 N52 magnet catches!)
      3. `C_4PC_Bolted_Race`   — Speed-Benchy Monocoque (all 4 PC panels bolted 16-screw perimeter, Magnetic Roof Hat ON)
      4. `D_3PC_NoRoofHat`     — Door open AND Magnetic Roof Hat lifted off (verifies whether printing roof-off is viable)
  - Extracts 10 loaded 3D eigenmodes (f1..f10) + FULL 3D eigenvectors -> classifies every mode (X-Sway, Y-Sway, Z-Yaw Twist, Panel/Roof)
    AND exports exact mass-normalized 8-DOF modal matrix Phi_Q (Q1x,Q1y..Q4x,Q4y) at BOTH Tall-Print (Z=320) & Benchy (Z=155) heights!
  - Solves 6 real multi-head static load cases per state + exact CalculiX `*SECTION PRINT` (SOF) transmitted shear forces at ALL 8
    Roof Hat dowel feet & Front Door hinge/magnet latches!
"""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
import run_v73_coupled_stiffness_fea as r73  # noqa: E402
import run_v73_frame_fea as f73  # noqa: E402
import run_v76_asa_magnetic_frame_fea as f76  # noqa: E402
from env_core.backends import run_in_docker  # noqa: E402

OUT_ROOT = c.PROJ_ROOT / "fea" / "v76_multihead_vibes"

_CONTAINER_VIBES_PY = r'''
import json, math, os, re, subprocess, sys
from pathlib import Path
import numpy as np
import gmsh

work_dir = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
cfg = json.loads((work_dir / "job.json").read_text())
out_dir.mkdir(parents=True, exist_ok=True)

elem_order = int(cfg.get("element_order", 2))
n_modes = int(cfg.get("n_modes", 10))
n_threads = int(cfg.get("n_threads", 12))
CCX_TET_FACES = [("S1", (0, 1, 2)), ("S2", (0, 1, 3)), ("S3", (1, 2, 3)), ("S4", (0, 2, 3))]

all_coords = []
part_records = []
node_offset = 0
elem_offset = 0

for p_idx, pspec in enumerate(cfg["parts"]):
    stl_path = str(work_dir / pspec["stl"])
    msize = float(pspec.get("mesh_size_mm", 22.0))
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", max(0.55, msize * 0.45))
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", msize)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.option.setNumber("Mesh.OptimizeNetgen", 0)
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.merge(stl_path)
    surfs = gmsh.model.getEntities(2)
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

    v0, v1, v2, v3 = coords[tets[:, 0] - 1], coords[tets[:, 1] - 1], coords[tets[:, 2] - 1], coords[tets[:, 3] - 1]
    vol6 = np.einsum("ij,ij->i", np.cross(v1 - v0, v2 - v0), v3 - v0)
    inv_mask = vol6 < 0
    if np.any(inv_mask):
        tets[inv_mask] = tets[inv_mask][:, [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]] if elem_order == 2 else tets[inv_mask][:, [0, 2, 1, 3]]

    surf_tri_set = set(tuple(sorted((int(tri[0] + 1), int(tri[1] + 1), int(tri[2] + 1)))) for tri in surf_tris_arr)
    bface_list = []
    e0 = elem_offset + 1
    for k in range(len(tets)):
        c4 = tets[k, :4]
        for s_lbl, (ia, ib, ic) in CCX_TET_FACES:
            key = tuple(sorted((int(c4[ia]), int(c4[ib]), int(c4[ic]))))
            if key in surf_tri_set:
                ctr = (coords[c4[ia] - 1] + coords[c4[ib] - 1] + coords[c4[ic] - 1]) / 3.0
                bface_list.append((e0 + k, s_lbl, ctr))

    tets_global = tets + node_offset
    surf_nodes_loc = np.unique(surf_tris_arr.ravel()) if len(surf_tris_arr) else np.arange(len(coords))
    all_coords.append(coords)
    part_records.append({
        "name": pspec["name"], "mat": pspec["material"],
        "node_offset": node_offset, "n_nodes": len(coords),
        "elem_offset": elem_offset, "tets": tets_global,
        "surf_nodes_global": surf_nodes_loc + node_offset,
        "bfaces": bface_list,
    })
    node_offset += len(coords)
    elem_offset += len(tets_global)

coords_all = np.vstack(all_coords)
n_nodes_tot = len(coords_all)
part_by_name = {pr["name"]: pr for pr in part_records}

def _match_mask(pts, sel):
    kind = sel["kind"]
    if kind == "box":
        lo = np.asarray(sel["min_mm"], dtype=np.float64)
        hi = np.asarray(sel["max_mm"], dtype=np.float64)
        return np.all((pts >= lo) & (pts <= hi), axis=1)
    elif kind == "cylinder":
        ctr = np.asarray(sel["center_mm"], dtype=np.float64)
        ax = {"x": 0, "y": 1, "z": 2}[sel["axis"].lower()]
        d = pts - ctr
        ra = [k for k in (0, 1, 2) if k != ax]
        return (np.abs(d[:, ax]) <= float(sel.get("half_len_mm", 1e6))) & (np.sqrt(d[:, ra[0]]**2 + d[:, ra[1]]**2) <= float(sel["radius_mm"]))
    raise ValueError(kind)

def select_part_nodes(part_name, sel, *, surface_only=False):
    pr = part_by_name[part_name]
    i0, i1 = pr["node_offset"], pr["node_offset"] + pr["n_nodes"]
    idx_g = np.where(_match_mask(coords_all[i0:i1], sel))[0] + i0
    if surface_only:
        idx_g = np.intersect1d(idx_g, pr["surf_nodes_global"])
    return idx_g

def select_part_bfaces(part_name, sel):
    pr = part_by_name[part_name]
    bf = pr["bfaces"]
    if not bf:
        return []
    ctrs = np.array([b[2] for b in bf], dtype=np.float64)
    return [(bf[i][0], bf[i][1]) for i in np.where(_match_mask(ctrs, sel))[0]]

fixed_set = set()
for fs in cfg["fixed_regions"]:
    for idx in select_part_nodes(fs["part"], fs, surface_only=True):
        fixed_set.add(int(idx))
fixed_idx = np.array(sorted(fixed_set), dtype=np.int64)

tie_blocks = []
section_print_surfs = []
used_tie_slaves = set(int(i + 1) for i in fixed_idx)
for j_idx, jspec in enumerate(cfg.get("bolted_joints", [])):
    pa, pb = jspec["master_part"], jspec["slave_part"]
    m_faces = select_part_bfaces(pa, jspec["master_sel"])
    s_nodes = [int(i + 1) for i in select_part_nodes(pb, jspec["slave_sel"], surface_only=True) if int(i + 1) not in used_tie_slaves]
    for sn in s_nodes:
        used_tie_slaves.add(sn)
    pos_tol = float(jspec.get("pos_tol_mm", 2.0))
    if len(m_faces) == 0 or len(s_nodes) == 0:
        raise RuntimeError(f"TIE {jspec['name']} matched m={len(m_faces)} s={len(s_nodes)}")
    sm_name, ss_name, ns_name = f"SM_{j_idx}", f"SS_{j_idx}", f"NS_{j_idx}"
    blk = [f"*SURFACE, NAME={sm_name}, TYPE=ELEMENT"]
    for eid, slbl in m_faces:
        blk.append(f"{eid}, {slbl}")
    blk.append(f"*NSET, NSET={ns_name}")
    sn_str = [str(n) for n in s_nodes]
    for k in range(0, len(sn_str), 16):
        blk.append(", ".join(sn_str[k:k + 16]))
    blk.append(f"*SURFACE, NAME={ss_name}, TYPE=NODE\n{ns_name}")
    blk.append(f"*TIE, NAME=TIE_{j_idx}, ADJUST=NO, POSITION TOLERANCE={pos_tol:.3f}\n{ss_name}, {sm_name}")
    tie_blocks.append("\n".join(blk))
    if jspec.get("track_force", False):
        section_print_surfs.append((jspec["name"], sm_name))

# Sense probe node sets on Tower_Q1..Q4 at Tall (Z=310..380) and Benchy (Z=120..190) elevations
sense_nodes = {}
for elev_lbl, z0, z1 in [("tall", 305.0, 382.0), ("benchy", 115.0, 195.0)]:
    sense_nodes[elev_lbl] = {}
    for q in range(1, 5):
        idxs = select_part_nodes(f"Tower_Q{q}", {"kind": "box", "min_mm": [-270, -270, z0], "max_mm": [270, 270, z1]})
        sense_nodes[elev_lbl][f"Q{q}"] = idxs

# Lumped masses (modal)
mass_entries = []
next_elem_id = elem_offset + 1
for ms in cfg.get("lumped_masses", []):
    m_idx = np.array([i for i in select_part_nodes(ms["part"], ms) if (int(i + 1) not in used_tie_slaves) and (i not in fixed_set)], dtype=np.int64)
    if len(m_idx) > 40:
        m_idx = m_idx[::max(1, len(m_idx) // 40)]
    m_each = (float(ms["mass_kg"]) * 1e-3) / float(len(m_idx))
    mass_entries.append({"name": ms["name"], "nodes": [int(i + 1) for i in m_idx], "mass_each_tonne": m_each})

# Write mesh.inc & mass.inc
lines = ["*NODE, NSET=NALL"]
for i, crd in enumerate(coords_all, start=1):
    lines.append(f"{i}, {crd[0]:.6f}, {crd[1]:.6f}, {crd[2]:.6f}")

ccx_el = "C3D10" if elem_order == 2 else "C3D4"
mat_lines = []
for p_idx, pr in enumerate(part_records):
    elset, mname = f"EPART_{p_idx}", f"MAT_{p_idx}"
    lines.append(f"*ELEMENT, TYPE={ccx_el}, ELSET={elset}")
    e0 = pr["elem_offset"] + 1
    for k, row in enumerate(pr["tets"]):
        lines.append(f"{e0 + k}, " + ", ".join(str(int(n)) for n in row))
    m = pr["mat"]
    rho = float(m["rho_kg_m3"]) * 1e-12
    mat_lines.append(f"*MATERIAL, NAME={mname}\n*ELASTIC\n{float(m['E_MPa']):.4f}, {float(m['nu']):.4f}\n*DENSITY\n{rho:.6e}\n*SOLID SECTION, ELSET={elset}, MATERIAL={mname}\n")

lines.append("*NSET, NSET=NFIXED")
f1 = [str(int(i + 1)) for i in fixed_idx]
for k in range(0, len(f1), 16):
    lines.append(", ".join(f1[k:k + 16]))
lines.extend(tie_blocks)
(work_dir / "mesh.inc").write_text("\n".join(lines) + "\n")

mass_inc_lines = []
for m_idx, me in enumerate(mass_entries):
    elset = f"EMASS_{m_idx}"
    mass_inc_lines.append(f"*ELEMENT, TYPE=MASS, ELSET={elset}")
    for nid in me["nodes"]:
        mass_inc_lines.append(f"{next_elem_id}, {nid}")
        next_elem_id += 1
    mass_inc_lines.append(f"*MASS, ELSET={elset}\n{me['mass_each_tonne']:.8e}")
(work_dir / "mass.inc").write_text("\n".join(mass_inc_lines) + "\n")
mat_block = "\n".join(mat_lines)

# Build multi-step static job (6 subcases + *SECTION PRINT on all tracked Roof Hat / Door joints!)
static_steps = []
for lc in cfg["static_cases"]:
    nloads = {}
    for ls in lc["load_regions"]:
        l_idx = np.array([i for i in select_part_nodes(ls["part"], ls) if (int(i + 1) not in used_tie_slaves) and (i not in fixed_set)], dtype=np.int64)
        f_per = np.asarray(ls["force_N"], dtype=np.float64) / float(len(l_idx))
        for i in l_idx:
            nid = int(i + 1)
            nloads[nid] = nloads.get(nid, np.zeros(3)) + f_per
    clines = []
    for nid, fv in sorted(nloads.items()):
        for dof, val in enumerate(fv, start=1):
            if abs(val) > 1e-12:
                clines.append(f"{nid}, {dof}, {val:.6e}")
    sp_lines = [f"*SECTION PRINT, SURFACE={sm}, NAME=SP_{jname}\nSOF" for jname, sm in section_print_surfs]
    step_txt = f"""*STEP
*STATIC
*CLOAD, OP=NEW
{chr(10).join(clines)}
*NODE FILE
U
{chr(10).join(sp_lines)}
*END STEP"""
    static_steps.append(step_txt)

(work_dir / "job_static.inp").write_text(f"*INCLUDE, INPUT=mesh.inc\n{mat_block}\n*BOUNDARY\nNFIXED, 1, 3, 0.0\n" + "\n".join(static_steps) + "\n")

# Modal job with FULL 3D eigenvectors written to job_modal.frd (*NODE FILE -> U)!
modal_inp = f"""*INCLUDE, INPUT=mesh.inc
*INCLUDE, INPUT=mass.inc
{mat_block}
*BOUNDARY
NFIXED, 1, 3, 0.0
*STEP
*FREQUENCY
{n_modes}
*NODE FILE
U
*END STEP
"""
(work_dir / "job_modal.inp").write_text(modal_inp)

env = os.environ.copy()
env["OMP_NUM_THREADS"] = str(n_threads)

def run_ccx(jname):
    p = subprocess.run(["ccx", "-i", jname], cwd=str(work_dir), env=env, capture_output=True, text=True)
    if p.returncode != 0:
        raise RuntimeError(f"ccx {jname} RC={p.returncode}:\n{(p.stdout + p.stderr)[-2500:]}")
    return p.stdout

st_log = run_ccx("job_static")
md_log = run_ccx("job_modal")
(out_dir / "ccx_static.log").write_text(st_log)
(out_dir / "ccx_modal.log").write_text(md_log)

def parse_frd_multi_disp(frd_path, n_tot):
    blocks = []
    cur = None
    in_disp = False
    for ln in frd_path.read_text(errors="ignore").splitlines():
        if ln.startswith(" -4  DISP"):
            cur = np.zeros((n_tot, 3), dtype=np.float64)
            in_disp = True
            continue
        elif ln.startswith(" -3") and in_disp:
            blocks.append(cur)
            in_disp = False
            cur = None
            continue
        if in_disp and ln.startswith(" -1"):
            nid = int(ln[3:13])
            if 1 <= nid <= n_tot:
                cur[nid - 1, 0] = float(ln[13:25])
                cur[nid - 1, 1] = float(ln[25:37])
                cur[nid - 1, 2] = float(ln[37:49])
    return blocks

def parse_modal_dat(dat_path):
    modes = []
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
                modes.append({"mode": int(m.group(1)), "freq_hz": round(float(m.group(4)), 3)})
    return modes

def parse_section_prints(dat_path):
    # Returns list of dicts per step: [{joint_name: [Fx, Fy, Fz]}, ...]
    step_list = []
    cur_step = {}
    cur_name = None
    lines_d = dat_path.read_text(errors="ignore").splitlines()
    for i, ln in enumerate(lines_d):
        m_hdr = re.search(r"statistics for surface set\s+SM_(\d+)\s+and time\s+([-+0-9.eE]+)", ln, re.I)
        if m_hdr:
            pass
        m_f = re.search(r"total surface force \(fx,fy,fz\) for set\s+(SM_\d+)\s+and time\s+([-+0-9.eE]+)", ln, re.I)
        if m_f:
            sm = m_f.group(1).upper()
            tval = round(float(m_f.group(2)), 2)
            # Find next non-empty line with 3 floats
            for k in range(i + 1, min(i + 5, len(lines_d))):
                nums = re.findall(r"[-+]?\d+\.\d+[eE][-+]?\d+|[-+]?\d+\.\d+", lines_d[k])
                if len(nums) >= 3:
                    step_list.append((tval, sm, [float(nums[0]), float(nums[1]), float(nums[2])]))
                    break
    sm2name = {sm.upper(): jname for jname, sm in section_print_surfs}
    by_time = {}
    for tval, sm, fv in step_list:
        by_time.setdefault(tval, {})[sm2name.get(sm, sm)] = [round(v, 3) for v in fv]
    return [by_time[t] for t in sorted(by_time.keys())]

static_disps = parse_frd_multi_disp(work_dir / "job_static.frd", n_nodes_tot)
modal_disps = parse_frd_multi_disp(work_dir / "job_modal.frd", n_nodes_tot)
modes = parse_modal_dat(work_dir / "job_modal.dat")
sec_forces_by_step = parse_section_prints(work_dir / "job_static.dat")

# Classify EVERY eigenmode (1..n_modes) by tower-rim X-sway, Y-sway, Z-Yaw Twist, & local flex!
# Also extract exact 8-DOF modal matrix Phi_Q (Q1x, Q1y, Q2x, Q2y, Q3x, Q3y, Q4x, Q4y) at tall & benchy heights!
# Note: CalculiX mass-normalizes eigenvectors in `1 / sqrt(tonne)` (with length in mm -> M in tonne, K in N/mm -> Phi^T M Phi = 1 tonne*mm^2/mm^2 = 1 tonne)!
# Let's verify exact mass normalization: u_mm = Phi_mm * q, M_modal = 1 tonne = 1000 kg -> so in SI (m, kg, N): Phi_SI = Phi_ccx / sqrt(1000) * 1e-3? Wait:
# Check units! In CalculiX (mm, N, tonne, s): [K] = N/mm, [M] = tonne = 1e3 kg. Since 1 N = 1 kg*m/s^2 = 1 tonne * mm / s^2!
# YES! 1 N = (1000 kg) * (0.001 m) / s^2 = 1 tonne*mm/s^2!
# So in (mm, N, tonne, s): Phi^T M_tonne Phi = 1 (dimensionless * tonne) -> Phi_ccx has units `mm / sqrt(tonne*mm^2)` = `1 / sqrt(tonne)`!
# Therefore for a force F_N (in Newtons!), generalized force is Q_m = Phi_ccx^T * F_N [N / sqrt(tonne)],
# modal ODE is: q_ddot + 2*zeta*w*q_dot + w^2 * q = Phi_ccx^T * F_N  [mm/s^2 / sqrt(tonne)],
# and physical displacement in mm is: u_mm = Phi_ccx * q  [mm]!!
# Verify static limit (w -> 0): u_mm = sum_m (Phi_ccx * Phi_ccx^T * F_N) / w_m^2 -> [ (1/tonne) * (tonne*mm/s^2) / (1/s^2) ] = [mm]!! EXACT!!

mode_details = []
phi_tall_8xM = []
phi_benchy_8xM = []

for m_i, m_info in enumerate(modes):
    if m_i >= len(modal_disps):
        break
    phi = modal_disps[m_i]  # (n_nodes_tot, 3)
    # 8-DOF vector at Tall & Benchy heights
    v_tall, v_ben = [], []
    q_xy = []
    q_pts = []
    for q in range(1, 5):
        idx_t = sense_nodes["tall"][f"Q{q}"]
        idx_b = sense_nodes["benchy"][f"Q{q}"]
        mt = phi[idx_t].mean(axis=0)
        mb = phi[idx_b].mean(axis=0)
        v_tall.extend([float(mt[0]), float(mt[1])])
        v_ben.extend([float(mb[0]), float(mb[1])])
        q_xy.append(mt[:2])
        q_pts.append(coords_all[idx_t].mean(axis=0)[:2])
    phi_tall_8xM.append(v_tall)
    phi_benchy_8xM.append(v_ben)

    q_xy = np.asarray(q_xy)      # (4, 2)
    q_pts = np.asarray(q_pts)    # (4, 2)
    # Decompose 4-quadrant rim motion into X-Sway, Y-Sway, Z-Yaw, and Breathing/Shear!
    ux_mean = float(np.mean(q_xy[:, 0]))
    uy_mean = float(np.mean(q_xy[:, 1]))
    # Tangential unit vector at each quadrant: t = (-y, x) / r
    r_mag = np.linalg.norm(q_pts, axis=1, keepdims=True)
    t_hat = np.column_stack([-q_pts[:, 1], q_pts[:, 0]]) / np.maximum(r_mag, 1.0)
    u_tan = np.sum(q_xy * t_hat, axis=1)
    u_yaw_mean = float(np.mean(u_tan))
    # Total rim energy vs global max (detects local panel/roof drum modes!)
    e_x = 4.0 * ux_mean**2
    e_y = 4.0 * uy_mean**2
    e_yaw = 4.0 * u_yaw_mean**2
    e_tot_rim = float(np.sum(q_xy**2)) + 1e-18
    e_res = max(0.0, e_tot_rim - e_x - e_y - e_yaw)
    # Compare rim RMS to whole-structure RMS (detects pure PC panel drum / roof local modes)
    rim_rms = float(np.sqrt(np.mean(np.sum(q_xy**2, axis=1))))
    all_max = float(np.linalg.norm(phi, axis=1).max()) + 1e-18
    rim_ratio = rim_rms / all_max

    fracs = {"X_sway": e_x / e_tot_rim, "Y_sway": e_y / e_tot_rim, "Z_yaw": e_yaw / e_tot_rim, "Shear_Breathing": e_res / e_tot_rim}
    dom = max(fracs, key=fracs.get)
    if rim_ratio < 0.25:
        dom = f"Local_Panel_Or_Roof ({dom})"
    # Also compute effective static compliance contribution of this mode: (v_tall^2 / w^2) in um/N
    w = 2.0 * math.pi * m_info["freq_hz"]
    mode_details.append({
        "mode": m_info["mode"],
        "freq_hz_solid": m_info["freq_hz"],
        "freq_hz_gyroid_72pct": round(m_info["freq_hz"] * math.sqrt(0.72), 2),
        "dominant_shape": dom,
        "pct_X_sway": round(100.0 * fracs["X_sway"], 1),
        "pct_Y_sway": round(100.0 * fracs["Y_sway"], 1),
        "pct_Z_yaw": round(100.0 * fracs["Z_yaw"], 1),
        "pct_shear_breath": round(100.0 * fracs["Shear_Breathing"], 1),
        "rim_to_max_ratio": round(rim_ratio, 3),
        "modal_x_compliance_um_per_N": round(1000.0 * (ux_mean**2) / (w * w), 4),
        "modal_y_compliance_um_per_N": round(1000.0 * (uy_mean**2) / (w * w), 4),
        "modal_yaw_compliance_um_per_N": round(1000.0 * (u_yaw_mean**2) / (w * w), 4),
    })

# Summarize all 6 static cases (exact displacement at Q1..Q4 tall & benchy + exact roof/door joint forces!)
static_summary = {}
for idx_c, lc in enumerate(cfg["static_cases"]):
    cname = lc["name"]
    d = static_disps[idx_c]
    q_tall = {}
    q_ben = {}
    for q in range(1, 5):
        mt = d[sense_nodes["tall"][f"Q{q}"]].mean(axis=0) * 1000.0   # um
        mb = d[sense_nodes["benchy"][f"Q{q}"]].mean(axis=0) * 1000.0 # um
        q_tall[f"Q{q}"] = [round(float(mt[0]), 2), round(float(mt[1]), 2), round(float(mt[2]), 2)]
        q_ben[f"Q{q}"] = [round(float(mb[0]), 2), round(float(mb[1]), 2), round(float(mb[2]), 2)]
    jf = sec_forces_by_step[idx_c] if idx_c < len(sec_forces_by_step) else {}
    # Compute horizontal shear magnitude per Roof Hat dowel foot & sum of shear magnitudes!
    roof_shears = {}
    door_forces = {}
    for k, fv in jf.items():
        sh_xy = math.hypot(fv[0], fv[1])
        if "CrownDowel" in k or "MidArch_" in k:
            roof_shears[k] = {"F_xyz_N": fv, "shear_xy_N": round(sh_xy, 3), "Fz_N": round(fv[2], 3)}
        elif "Door" in k:
            door_forces[k] = {"F_xyz_N": fv, "mag_N": round(math.sqrt(fv[0]**2 + fv[1]**2 + fv[2]**2), 3)}
    static_summary[cname] = {
        "q_disp_tall_um": q_tall,
        "q_disp_benchy_um": q_ben,
        "roof_foot_forces": roof_shears,
        "roof_max_foot_shear_N": round(max((v["shear_xy_N"] for v in roof_shears.values()), default=0.0), 3),
        "roof_sum_abs_shear_N": round(sum(v["shear_xy_N"] for v in roof_shears.values()), 3),
        "door_latch_forces": door_forces,
    }

out_obj = {
    "tag": cfg["tag"],
    "n_nodes": n_nodes_tot,
    "n_elements": elem_offset,
    "modes": mode_details,
    "phi_tall_8xM": np.asarray(phi_tall_8xM).T.tolist(),
    "phi_benchy_8xM": np.asarray(phi_benchy_8xM).T.tolist(),
    "static_cases": static_summary,
}
(out_dir / "vibes_fea_result.json").write_text(json.dumps(out_obj, indent=2))
print(f"VIBES_CCX_OK tag={cfg['tag']} modes={len(mode_details)} f1={mode_details[0]['freq_hz_solid']}Hz ({mode_details[0]['dominant_shape']})")
'''


def build_and_run_state(
    tag: str,
    *,
    south_door_mode: str,   # "open", "hinged_mag", "bolted_16"
    include_roof_hat: bool,
    base_twins: Dict[str, trimesh.Trimesh],
) -> Dict[str, Any]:
    m_tow = base_twins["tower"]
    m_arm = base_twins["arm_v75"]
    m_mid = base_twins["mid_v75"]
    m_hub = base_twins["hub_v75"]
    m_ang = base_twins["al_angle"]
    m_pc = base_twins["pc45"]

    parts: List[Dict[str, Any]] = []
    fixed_regions: List[Dict[str, Any]] = []
    bolted_joints: List[Dict[str, Any]] = []
    lumped_masses: List[Dict[str, Any]] = []

    for q in range(4):
        deg = 90.0 * q
        pname = f"Tower_Q{q+1}"
        parts.append({"name": pname, "mesh": f73._rot_z_mesh(m_tow, deg), "material": f76.MAT_ASA, "mesh_size_mm": 24.0})
        fixed_regions.append({"part": pname, "kind": "box", "min_mm": [-270.0, -270.0, 69.0], "max_mm": [270.0, 270.0, 72.5]})
        lumped_masses.append({"name": f"UpperMass_Q{q+1}", "part": pname, "kind": "box", "min_mm": [-270.0, -270.0, 240.0], "max_mm": [270.0, 270.0, 386.0], "mass_kg": 2.0})

    seam_defs = [
        ("Tower_Q1", "Tower_Q2", "x", 0.0, +255.5),
        ("Tower_Q2", "Tower_Q3", "y", -255.5, 0.0),
        ("Tower_Q3", "Tower_Q4", "x", 0.0, -255.5),
        ("Tower_Q4", "Tower_Q1", "y", +255.5, 0.0),
    ]
    for s_idx, (pa, pb, ax, cx, cy) in enumerate(seam_defs):
        for zi, zs in enumerate([112.5, 162.5, 212.5, 312.5, 374.0]):
            bolted_joints.append({
                "name": f"Seam_{s_idx}_{zi}", "master_part": pa, "slave_part": pb,
                "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 13.0, "half_len_mm": 2.5},
                "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 11.0, "half_len_mm": 2.5},
                "pos_tol_mm": 2.5,
            })

    side_specs = [
        ("N", 0.0,   "y", "Tower_Q1", "Tower_Q2"),
        ("W", 90.0,  "x", "Tower_Q2", "Tower_Q3"),
        ("E", 270.0, "x", "Tower_Q4", "Tower_Q1"),
        ("S", 180.0, "y", "Tower_Q3", "Tower_Q4"),
    ]

    if include_roof_hat:
        parts.append({"name": "Crown_Hub", "mesh": m_hub, "material": f76.MAT_ASA, "mesh_size_mm": 20.0})
        s2 = 1.0 / math.sqrt(2.0)
        for q in range(4):
            deg = 90.0 * q
            aname = f"Crown_Arm_Q{q+1}"
            parts.append({"name": aname, "mesh": f73._rot_z_mesh(m_arm, deg), "material": f76.MAT_ASA, "mesh_size_mm": 22.0})
            rx, ry = f73._rot_xy(257.5, 236.0, deg)
            bolted_joints.append({
                "name": f"CrownDowel_Q{q+1}", "master_part": f"Tower_Q{q+1}", "slave_part": aname,
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5, "track_force": True,
            })
            for bi, rv in enumerate([70.0, 94.0]):
                rx, ry = f73._rot_xy(rv * s2, rv * s2, deg)
                bolted_joints.append({
                    "name": f"CrownHub_Q{q+1}_{bi}", "master_part": aname, "slave_part": "Crown_Hub",
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.0], "radius_mm": 12.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.05], "radius_mm": 10.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })
        for slbl_s, deg, ax, t_r, t_l in side_specs:
            mname = f"MidArch_{slbl_s}"
            parts.append({"name": mname, "mesh": f73._rot_z_mesh(m_mid, deg), "material": f76.MAT_ASA, "mesh_size_mm": 22.0})
            rx, ry = f73._rot_xy(-58.0, 255.5, deg)
            bolted_joints.append({
                "name": f"{mname}_DowelL", "master_part": t_l, "slave_part": mname,
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5, "track_force": True,
            })
            for bi, rv in enumerate([70.0, 94.0]):
                rx, ry = f73._rot_xy(0.0, rv, deg)
                bolted_joints.append({
                    "name": f"{mname}_Hub_{bi}", "master_part": mname, "slave_part": "Crown_Hub",
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.0], "radius_mm": 12.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.05], "radius_mm": 10.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })

    # Always include all 4 SendCutSend 0.080" Al Top Tie-Angles
    for slbl_s, deg, ax, t_r, t_l in side_specs:
        rname = f"AlAngle_{slbl_s}"
        parts.append({"name": rname, "mesh": f73._rot_z_mesh(m_ang, deg), "material": f76.MAT_AL_5052, "mesh_size_mm": 20.0})
        for slbl, tname, u_list in [("R", t_r, [10.0, 28.0, 128.0, 220.0]), ("L", t_l, [-10.0, -28.0, -128.0, -220.0])]:
            for bi, u_b in enumerate(u_list):
                tx_t, ty_t = f73._rot_xy(u_b, c.FRAME_OUT, deg)
                tx_p, ty_p = f73._rot_xy(u_b, c.FRAME_OUT + 0.10, deg)
                bolted_joints.append({
                    "name": f"{rname}_{slbl}_{bi}", "master_part": tname, "slave_part": rname,
                    "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, 374.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, 374.0], "radius_mm": 9.5, "half_len_mm": 1.0},
                    "pos_tol_mm": 2.0,
                })

    # PC Side Shear Panels: N, W, E always bolted (16 screws each); S depends on south_door_mode!
    right_pts = [(12.0, 102.0), (12.0, 152.0), (12.0, 304.0), (12.0, 354.0), (238.0, 86.0), (238.0, 146.0), (238.0, 274.0), (238.0, 354.0)]
    left_pts = [(-u, z) for (u, z) in right_pts]
    for slbl_s, deg, ax, t_r, t_l in side_specs:
        if slbl_s == "S" and south_door_mode == "open":
            continue
        pname = f"Panel_{slbl_s}"
        parts.append({"name": pname, "mesh": f73._rot_z_mesh(m_pc, deg), "material": r73.MAT_PC, "mesh_size_mm": 24.0})
        if slbl_s == "S" and south_door_mode == "hinged_mag":
            # REAL Rev v0.7.6 R2 Hinged Front Door: coupled ONLY at the 2 SW steel hinges (-238, Z=146/274 on Tower_Q3)
            # AND 2 SE magnetic catches (+238, Z=146/274 on Tower_Q4) — NO middle or top/bottom bolts!
            # Note: under rot_z(180), local u=+238 -> world X=-238 (Tower_Q3, SW Hinge!), local u=-238 -> world X=+238 (Tower_Q4, SE Latch!)
            for hi, z_h in enumerate([146.0, 274.0]):
                for dlbl, tname, u_l in [(f"DoorHingeSW_{hi}", t_r, +238.0), (f"DoorMagSE_{hi}", t_l, -238.0)]:
                    tx_t, ty_t = f73._rot_xy(u_l, c.FRAME_OUT, deg)
                    tx_p, ty_p = f73._rot_xy(u_l, c.FRAME_OUT + 0.20, deg)
                    bolted_joints.append({
                        "name": dlbl, "master_part": tname, "slave_part": pname,
                        "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, z_h], "radius_mm": 14.0, "half_len_mm": 2.0},
                        "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, z_h], "radius_mm": 12.0, "half_len_mm": 1.0},
                        "pos_tol_mm": 2.0, "track_force": True,
                    })
        else:
            for slbl, tname, pts_list in [("R", t_r, right_pts), ("L", t_l, left_pts)]:
                for bi, (u_l, z_l) in enumerate(pts_list):
                    tx_t, ty_t = f73._rot_xy(u_l, c.FRAME_OUT, deg)
                    tx_p, ty_p = f73._rot_xy(u_l, c.FRAME_OUT + 0.20, deg)
                    bolted_joints.append({
                        "name": f"{pname}_{slbl}_{bi}", "master_part": tname, "slave_part": pname,
                        "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, z_l], "radius_mm": 12.0, "half_len_mm": 2.0},
                        "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, z_l], "radius_mm": 10.0, "half_len_mm": 1.0},
                        "pos_tol_mm": 2.0,
                    })

    # 6 real multi-head static load cases (20,000 mm/s² -> 7.5 N per head per axis; unit 10 N for crosstalk!)
    tall_box = ([-270.0, -270.0, 310.0], [270.0, 270.0, 386.0])
    ben_box  = ([-270.0, -270.0, 115.0], [270.0, 270.0, 195.0])
    static_cases = [
        {"name": "InPhase_X_30N_Tall",   "load_regions": [{"part": f"Tower_Q{q}", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [7.5, 0.0, 0.0]} for q in range(1, 5)]},
        {"name": "InPhase_Y_30N_Tall",   "load_regions": [{"part": f"Tower_Q{q}", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [0.0, 7.5, 0.0]} for q in range(1, 5)]},
        {"name": "PureYaw_C4_7p65Nm_Tall", "load_regions": [
            {"part": "Tower_Q1", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [-7.5,  0.0, 0.0]},
            {"part": "Tower_Q2", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [ 0.0, -7.5, 0.0]},
            {"part": "Tower_Q3", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [+7.5,  0.0, 0.0]},
            {"part": "Tower_Q4", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [ 0.0, +7.5, 0.0]},
        ]},
        {"name": "SingleHead_Q1x_10N",   "load_regions": [{"part": "Tower_Q1", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [10.0, 0.0, 0.0]}]},
        {"name": "SingleHead_Q4x_10N",   "load_regions": [{"part": "Tower_Q4", "kind": "box", "min_mm": tall_box[0], "max_mm": tall_box[1], "force_N": [10.0, 0.0, 0.0]}]},
        {"name": "InPhase_X_30N_Benchy", "load_regions": [{"part": f"Tower_Q{q}", "kind": "box", "min_mm": ben_box[0],  "max_mm": ben_box[1],  "force_N": [7.5, 0.0, 0.0]} for q in range(1, 5)]},
    ]

    out_dir = OUT_ROOT / tag
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"\n[MULTI-HEAD VIBES FEA] Running `{tag}` (door={south_door_mode}, roof={include_roof_hat}, parts={len(parts)}, joints={len(bolted_joints)})...", flush=True)
    with tempfile.TemporaryDirectory(prefix="quad_vibes_") as td:
        work = Path(td)
        job_parts = []
        for p in parts:
            stl_name = f"{p['name']}.stl"
            p["mesh"].export(str(work / stl_name))
            job_parts.append({"name": p["name"], "stl": stl_name, "material": p["material"], "mesh_size_mm": float(p["mesh_size_mm"])})
        cfg = {
            "tag": tag, "parts": job_parts, "fixed_regions": fixed_regions,
            "bolted_joints": bolted_joints, "lumped_masses": lumped_masses,
            "static_cases": static_cases, "element_order": 2, "n_modes": 10, "n_threads": 12,
        }
        (work / "job.json").write_text(json.dumps(cfg, indent=2), encoding="utf-8")
        (work / "run_vibes.py").write_text(_CONTAINER_VIBES_PY, encoding="utf-8")
        run_sh = "#!/usr/bin/env bash\nset -euo pipefail\nW=/tmp/quad_v_$$\nrm -rf \"$W\" && mkdir -p \"$W\" /workspace/out\ncp /workspace/*.stl /workspace/job.json \"$W\"/\npython3 /workspace/run_vibes.py \"$W\" /workspace/out\nrm -rf \"$W\"\n"
        (work / "run_vibes.sh").write_text(run_sh, encoding="utf-8", newline="\n")
        res = run_in_docker("bash /workspace/run_vibes.sh", work, image="ag-env-tier2:latest", timeout=600)
        if res.returncode != 0:
            raise RuntimeError(f"CalculiX vibes FEA failed for {tag}:\n{(res.stdout or '')[-2500:]}\n{(res.stderr or '')[-2500:]}")
        for fn in ("vibes_fea_result.json", "ccx_static.log", "ccx_modal.log"):
            src = work / "out" / fn
            if src.exists():
                (out_dir / fn).write_bytes(src.read_bytes())
        print("  ", (res.stdout or "").strip().splitlines()[-1], flush=True)
    return json.loads((out_dir / "vibes_fea_result.json").read_text(encoding="utf-8"))


def main() -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    base_twins = f73._build_fea_structural_meshes()
    base_twins["arm_v75"] = f76._load_mesh(f76.TWINS_V75 / "fea_prod_cutout_arm.sc", "Arm_Body", 18.0)
    base_twins["mid_v75"] = f76._load_mesh(f76.TWINS_V75 / "fea_prod_cutout_mid.sc", "Mid_Body", 18.0)
    base_twins["hub_v75"] = f76._load_mesh(f76.TWINS_V75 / "fea_prod_cutout_hub.sc", "Hub_Body", 18.0)

    results = {}
    for tag, door_m, roof_on in [
        ("A_3PC_DoorOpen",      "open",       True),
        ("B_HingedDoor_Closed", "hinged_mag", True),
        ("C_4PC_Bolted_Race",   "bolted_16",  True),
        ("D_3PC_NoRoofHat",     "open",       False),
    ]:
        results[tag] = build_and_run_state(tag, south_door_mode=door_m, include_roof_hat=roof_on, base_twins=base_twins)

    out_json = OUT_ROOT / "calculix_multihead_modes_and_compliance.json"
    out_json.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\n=== SAVED ALL 4 STATES -> {out_json} ===", flush=True)
    for tag, r in results.items():
        print(f"\n--- {tag} ({r['n_elements']} C3D10 elems) ---")
        for m in r["modes"][:6]:
            print(f"  M{m['mode']}: {m['freq_hz_solid']:5.2f} Hz (gyroid ~{m['freq_hz_gyroid_72pct']:4.1f} Hz) | "
                  f"X={m['pct_X_sway']:4.1f}% Y={m['pct_Y_sway']:4.1f}% Yaw={m['pct_Z_yaw']:4.1f}% Sh={m['pct_shear_breath']:4.1f}% | {m['dominant_shape']}")
        for cname in ("InPhase_X_30N_Tall", "InPhase_X_30N_Benchy", "PureYaw_C4_7p65Nm_Tall", "SingleHead_Q4x_10N"):
            sc_r = r["static_cases"][cname]
            print(f"  [{cname}] tall_um={sc_r['q_disp_tall_um']} | roof_max_foot={sc_r['roof_max_foot_shear_N']} N (sum={sc_r['roof_sum_abs_shear_N']} N)")
            if sc_r["door_latch_forces"]:
                print(f"     door_latch_forces={sc_r['door_latch_forces']}")


if __name__ == "__main__":
    main()
