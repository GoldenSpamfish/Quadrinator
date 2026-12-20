"""Quadrinator Rev 7.3 — Final 1:1 CAD-Matched Whole-Frame 4-Quadrant Portal Stiffness CalculiX C3D10 FEA!

Proves BEFORE vs AFTER whole-frame portal racking stiffness & loaded sway eigenfrequency `f1_frame (Hz)`
using CalculiX native `*TIE, ADJUST=NO` + automatic force & moment equilibrium checks (`F_err <= 0.1%, M_err <= 0.1%`):
  1. `01_frame_before`:        Rev 7.2 Unbraced open-top 4Q ASA towers
  2. `02_frame_proto_open`:    Rev 7.3 Prototyping Mode (OPEN FRONT! PET-CF towers + 8-Spoke Crown Dome + 4x 0.080" 5052-Al Top Tie-Angles + 3x 4.5mm Clear PC)
  3. `03_frame_benchy_closed`: Rev 7.3 Speed-Benchy Monocoque (PET-CF towers + 8-Spoke Crown Dome + 4x 0.080" 5052-Al Top Tie-Angles + 4x 4.5mm Clear PC)
  4. `04_frame_asa_closed`:    Rev 7.3 Budget ASA-Tower Option (ASA towers + 8-Spoke PET-CF Crown Dome + 4x 0.080" 5052-Al Top Tie-Angles + 4x 4.5mm Clear PC)

Exact 1:1 Geometry Match to Production CAD:
  - 02_scs_frame_tie_plate.sc: 0.080" (2.032 mm) 5052-H32 Al L-angle (21.3 mm vertical web x 10.2 mm horizontal flange, 492 mm span, 8x M5 bolts)
  - 02_panel_side_pc.sc:       4.5 mm (3/16") Clear Polycarbonate (496 x 286.4 mm, Z = 76.0..362.4 mm, 16x M3 bolts)
  - 01_top_crown_arch.sc (x4) + 01_top_crown_mid_arch.sc (x4) + 01_crown_center_hub.sc (x1, 8-spoke star hub)
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
import run_v73_coupled_stiffness_fea as r73  # noqa: E402
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402

FEA_OUT = c.PROJ_ROOT / "fea" / "v73_frame_results"
CACHE_DIR = c.PROJ_ROOT / ".stl_cache_v73"

MAT_PET_CF = {"name": "PET_CF", "E_MPa": 5000.0, "nu": 0.35, "rho_kg_m3": 1290.0, "yield_MPa": 72.0}
MAT_AL_5052 = {"name": "AL5052_H32", "E_MPa": 70300.0, "nu": 0.33, "rho_kg_m3": 2680.0, "yield_MPa": 193.0}


def _rot_z_mesh(m: trimesh.Trimesh, deg: float) -> trimesh.Trimesh:
    out = m.copy()
    if abs(deg) > 1e-6:
        out.apply_transform(trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1]))
    return out


def _rot_xy(x: float, y: float, deg: float) -> tuple[float, float]:
    rad = math.radians(deg)
    ca, sa = math.cos(rad), math.sin(rad)
    return (x * ca - y * sa, x * sa + y * ca)


def _build_fea_structural_meshes() -> Dict[str, trimesh.Trimesh]:
    fea_sc_dir = FEA_OUT / "_fea_twins_v73"
    fea_sc_dir.mkdir(parents=True, exist_ok=True)
    zt, zb = c.TOWER_Z_TOP, c.TOWER_Z_BOT

    # 1. Tower Q1 structural twin
    p_tow = fea_sc_dir / "fea_tower_q1.sc"
    top_l_xy = [
        (0.0, c.ZPOST_IN), (228.0, c.ZPOST_IN), (228.0, 256.0), (256.0, 228.0), (c.ZPOST_IN, 228.0), (c.ZPOST_IN, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    tower_col_xy = [(c.FRAME_OUT, c.FRAME_OUT), (228.0, c.FRAME_OUT), (228.0, 256.0), (256.0, 228.0), (c.FRAME_OUT, 228.0)]
    sc.run_script([
        sc.new_component("FEA_Tower_Q1", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Tower_Body", top_l_xy, zt - 22.0, zt),
        *th.poly_z_cmds("Tow_Col", tower_col_xy, zb, zt - 21.5, op="join", target="Tower_Body"),
        *th.poly_y_cmds("Tow_KN", [(190.0, zt - 22.0), (230.0, zt - 22.0), (230.0, zt - 58.0), (221.0, zt - 58.0), (190.0, zt - 27.0)], c.ZPOST_IN, c.FRAME_OUT, op="join", target="Tower_Body"),
        *th.poly_x_cmds("Tow_KE", [(190.0, zt - 22.0), (230.0, zt - 22.0), (230.0, zt - 58.0), (221.0, zt - 58.0), (190.0, zt - 27.0)], c.ZPOST_IN, c.FRAME_OUT, op="join", target="Tower_Body"),
        *th.box_cmds("Tow_PN", 0.0, 32.0, c.ZPOST_IN, c.FRAME_OUT, zb, zt - 21.5, op="join", target="Tower_Body"),
        *th.poly_y_cmds("Tow_PKN", [(32.0, zt - 22.0), (58.0, zt - 22.0), (58.0, zt - 26.5), (36.5, zt - 48.0), (32.0, zt - 48.0)], c.ZPOST_IN, c.FRAME_OUT, op="join", target="Tower_Body"),
        *th.box_cmds("Tow_PE", c.ZPOST_IN, c.FRAME_OUT, 0.0, 32.0, zb, zt - 21.5, op="join", target="Tower_Body"),
        *th.poly_x_cmds("Tow_PKE", [(32.0, zt - 22.0), (58.0, zt - 22.0), (58.0, zt - 26.5), (36.5, zt - 48.0), (32.0, zt - 48.0)], c.ZPOST_IN, c.FRAME_OUT, op="join", target="Tower_Body"),
    ], save_file=p_tow, force_overwrite=True)

    # 2. Corner Crown Arch Arm twin
    p_arm = fea_sc_dir / "fea_crown_arm.sc"
    s2 = 1.0 / math.sqrt(2.0)
    def _dpt(r_val: float, v_val: float):
        return (r_val * s2 - v_val * s2, r_val * s2 + v_val * s2)
    riser_xy = [(c.FRAME_OUT, c.FRAME_OUT), (230.0, c.FRAME_OUT), (230.0, 252.0), (252.0, 230.0), (c.FRAME_OUT, 230.0)]
    spar_xy = [_dpt(59.4, -14.0), _dpt(357.8, -14.0), _dpt(357.8, +14.0), _dpt(59.4, +14.0)]
    sc.run_script([
        sc.new_component("FEA_Crown_Arm", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Arm_Body", riser_xy, zt + 0.05, 468.0),
        *th.poly_z_cmds("Arm_Spar", spar_xy, 450.0, 468.0, op="join", target="Arm_Body"),
    ], save_file=p_arm, force_overwrite=True)

    # 3. Mid-Post Straddling Crown Arch twin (1:1 match to 01_top_crown_mid_arch.sc!)
    p_mid = fea_sc_dir / "fea_crown_mid.sc"
    knee_yz = [(c.ZPOST_IN + 0.5, 434.0), (c.ZPOST_IN - 8.0, 434.0), (210.0, 446.0), (210.0, 451.0), (c.ZPOST_IN + 0.5, 451.0)]
    sc.run_script([
        sc.new_component("FEA_Crown_Mid", parent="root", activate=True, grounded=True),
        *th.box_cmds("Mid_Body", -68.0, -48.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0),
        *th.box_cmds("Mid_FootR", 48.0, 68.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Lintel", -68.0, 68.0, c.ZPOST_IN, c.FRAME_OUT, 434.0, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Spar", -14.0, 14.0, 59.4, c.FRAME_OUT, 450.0, 468.0, op="join", target="Mid_Body"),
        *th.poly_x_cmds("Mid_Knee", knee_yz, -9.0, 9.0, op="join", target="Mid_Body"),
    ], save_file=p_mid, force_overwrite=True)

    # 4. 8-Arm Octagonal Star Hub twin
    p_hub = fea_sc_dir / "fea_crown_hub8.sc"
    r_v = 59.30 / math.cos(math.radians(22.5))
    core_oct = [(r_v * math.cos(math.radians(22.5 + 45.0 * k)), r_v * math.sin(math.radians(22.5 + 45.0 * k))) for k in range(8)]
    h_cmds = [sc.new_component("FEA_Crown_Hub8", parent="root", activate=True, grounded=True),
              *th.poly_z_cmds("Hub_Body", core_oct, 450.0, 478.05)]
    for q in range(8):
        ang = math.radians(45.0 * q)
        ca, sa = math.cos(ang), math.sin(ang)
        arm_xy = [(r_ * ca - v_ * sa, r_ * sa + v_ * ca) for (r_, v_) in [(30, -14), (106, -14), (106, 14), (30, 14)]]
        h_cmds.extend(th.poly_z_cmds(f"Hub_A{q}", arm_xy, 468.05, 478.05, op="join", target="Hub_Body"))
    h_cmds.extend(th.cyl_z_cmds("Hub_Bore", 0.0, 0.0, 44.0, 449.0, 479.0, op="cut", target="Hub_Body"))
    sc.run_script(h_cmds, save_file=p_hub, force_overwrite=True)

    # 5. Exact 0.080" (2.032 mm) 5052-H32 Al Top Perimeter Tie-Angle (21.3 x 10.2 mm, 492 mm span — 1:1 to SendCutSend PASS part!)
    p_ang = fea_sc_dir / "fea_al_tie_angle.sc"
    t = c.SCS_080_T  # 2.032
    y0 = c.FRAME_OUT + 0.10
    z_ctr = zt - 11.0  # 374.0
    ang_yz = [
        (y0, z_ctr + 10.5), (y0 + t, z_ctr + 10.5),
        (y0 + t, z_ctr - 10.8 + t), (y0 + 10.2, z_ctr - 10.8 + t),
        (y0 + 10.2, z_ctr - 10.8), (y0, z_ctr - 10.8),
    ]
    sc.run_script([
        sc.new_component("FEA_Al_TieAngle", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("Al_TieAngle", ang_yz, -246.0, 246.0),
    ], save_file=p_ang, force_overwrite=True)

    # 6. Exact 4.5 mm (3/16") Clear PC Side Shear Panel (496 x 286.4 x 4.5 mm @ Z=76.0..362.4!)
    m_pc_raw = trimesh.creation.box(extents=[496.0, 4.5, 286.4])
    m_pc_raw.apply_translation([0.0, c.FRAME_OUT + 2.45, 219.2])
    pv, pf = trimesh.remesh.subdivide_to_size(m_pc_raw.vertices, m_pc_raw.faces, max_edge=24.0)

    def _sub(p_sc: Path, body: str, max_e: float) -> trimesh.Trimesh:
        m = load_cached_sc_meshes(p_sc, [body], CACHE_DIR, chord=0.5)[body]
        v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=max_e)
        return trimesh.Trimesh(vertices=v, faces=f, process=True)

    return {
        "tower": _sub(p_tow, "Tower_Body", 24.0),
        "arm": _sub(p_arm, "Arm_Body", 22.0),
        "mid": _sub(p_mid, "Mid_Body", 22.0),
        "hub": _sub(p_hub, "Hub_Body", 20.0),
        "al_angle": _sub(p_ang, "Al_TieAngle", 20.0),
        "pc45": trimesh.Trimesh(vertices=pv, faces=pf, process=True),
    }


_FEA_TWINS_CACHE: Dict[str, trimesh.Trimesh] = {}


def run_frame_case(tag: str, *, tower_mat: Dict[str, Any], include_stiffeners: bool, n_pc_panels: int) -> Dict[str, Any]:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    if not _FEA_TWINS_CACHE:
        _FEA_TWINS_CACHE.update(_build_fea_structural_meshes())
    m_tow = _FEA_TWINS_CACHE["tower"]

    parts: List[Dict[str, Any]] = []
    fixed_regions: List[Dict[str, Any]] = []
    bolted_joints: List[Dict[str, Any]] = []
    load_regions: List[Dict[str, Any]] = []
    lumped_masses: List[Dict[str, Any]] = []

    for q in range(4):
        deg = 90.0 * q
        pname = f"Tower_Q{q+1}"
        parts.append({"name": pname, "mesh": _rot_z_mesh(m_tow, deg), "material": tower_mat, "mesh_size_mm": 26.0})
        fixed_regions.append({"part": pname, "kind": "box", "min_mm": [-270.0, -270.0, 69.0], "max_mm": [270.0, 270.0, 72.5]})
        load_regions.append({"part": pname, "kind": "box", "min_mm": [-270.0, -270.0, 310.0], "max_mm": [270.0, 270.0, 386.0], "force_N": [7.5, 0.0, 0.0]})
        lumped_masses.append({"name": f"UpperMass_Q{q+1}", "part": pname, "kind": "box", "min_mm": [-270.0, -270.0, 240.0], "max_mm": [270.0, 270.0, 386.0], "mass_kg": 2.0})

    seam_defs = [
        ("Tower_Q1", "Tower_Q2", "x", 0.0, +255.5),
        ("Tower_Q2", "Tower_Q3", "y", -255.5, 0.0),
        ("Tower_Q3", "Tower_Q4", "x", 0.0, -255.5),
        ("Tower_Q4", "Tower_Q1", "y", +255.5, 0.0),
    ]
    for s_idx, (pa, pb, ax, cx, cy) in enumerate(seam_defs):
        for zi, zs in enumerate([115.0, 190.0, 265.0, 340.0, 374.0]):
            bolted_joints.append({
                "name": f"Seam_{s_idx}_{zi}", "master_part": pa, "slave_part": pb,
                "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 12.0, "half_len_mm": 2.5},
                "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 10.0, "half_len_mm": 2.5},
                "pos_tol_mm": 2.5,
            })

    if include_stiffeners:
        parts.append({"name": "Crown_Hub", "mesh": _FEA_TWINS_CACHE["hub"], "material": MAT_PET_CF, "mesh_size_mm": 22.0})
        s2 = 1.0 / math.sqrt(2.0)
        for q in range(4):
            deg = 90.0 * q
            aname = f"Crown_Arm_Q{q+1}"
            parts.append({"name": aname, "mesh": _rot_z_mesh(_FEA_TWINS_CACHE["arm"], deg), "material": MAT_PET_CF, "mesh_size_mm": 24.0})
            for bi, (bx, by) in enumerate([(236.0, 257.5), (257.5, 236.0)]):
                rx, ry = _rot_xy(bx, by, deg)
                bolted_joints.append({
                    "name": f"CrownBase_Q{q+1}_{bi}", "master_part": f"Tower_Q{q+1}", "slave_part": aname,
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })
            for bi, rv in enumerate([70.0, 94.0]):
                rx, ry = _rot_xy(rv * s2, rv * s2, deg)
                bolted_joints.append({
                    "name": f"CrownHub_Q{q+1}_{bi}", "master_part": aname, "slave_part": "Crown_Hub",
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })

        side_specs = [
            ("N", 0.0,   "y", "Tower_Q1", "Tower_Q2"),
            ("W", 90.0,  "x", "Tower_Q2", "Tower_Q3"),
            ("E", 270.0, "x", "Tower_Q4", "Tower_Q1"),
            ("S", 180.0, "y", "Tower_Q3", "Tower_Q4"),
        ]
        for slbl_s, deg, ax, t_r, t_l in side_specs:
            mname = f"MidArch_{slbl_s}"
            parts.append({"name": mname, "mesh": _rot_z_mesh(_FEA_TWINS_CACHE["mid"], deg), "material": MAT_PET_CF, "mesh_size_mm": 24.0})
            for slbl, tname, u_ft in [("R", t_r, +58.0), ("L", t_l, -58.0)]:
                rx, ry = _rot_xy(u_ft, 255.5, deg)
                bolted_joints.append({
                    "name": f"{mname}_Ft{slbl}", "master_part": tname, "slave_part": mname,
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })
            for bi, rv in enumerate([70.0, 94.0]):
                rx, ry = _rot_xy(0.0, rv, deg)
                bolted_joints.append({
                    "name": f"{mname}_Hub_{bi}", "master_part": mname, "slave_part": "Crown_Hub",
                    "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                    "pos_tol_mm": 2.5,
                })
            rname = f"AlAngle_{slbl_s}"
            parts.append({"name": rname, "mesh": _rot_z_mesh(_FEA_TWINS_CACHE["al_angle"], deg), "material": MAT_AL_5052, "mesh_size_mm": 20.0})
            for slbl, tname, u_list in [("R", t_r, [10.0, 28.0, 128.0, 220.0]), ("L", t_l, [-10.0, -28.0, -128.0, -220.0])]:
                for bi, u_b in enumerate(u_list):
                    tx_t, ty_t = _rot_xy(u_b, c.FRAME_OUT, deg)
                    tx_p, ty_p = _rot_xy(u_b, c.FRAME_OUT + 0.10, deg)
                    bolted_joints.append({
                        "name": f"{rname}_{slbl}_{bi}", "master_part": tname, "slave_part": rname,
                        "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, 374.0], "radius_mm": 10.0, "half_len_mm": 2.0},
                        "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, 374.0], "radius_mm": 9.0, "half_len_mm": 1.0},
                        "pos_tol_mm": 2.0,
                    })

        for slbl_s, deg, ax, t_r, t_l in side_specs[:n_pc_panels]:
            pname = f"Panel_{slbl_s}"
            parts.append({"name": pname, "mesh": _rot_z_mesh(_FEA_TWINS_CACHE["pc45"], deg), "material": r73.MAT_PC, "mesh_size_mm": 26.0})
            right_pts = [
                (12.0, 92.0), (12.0, 152.0), (12.0, 304.0), (12.0, 354.0),
                (238.0, 92.0), (238.0, 146.0), (238.0, 274.0), (238.0, 354.0),
            ]
            left_pts = [(-u, z) for (u, z) in right_pts]
            for slbl, tname, pts_list in [("R", t_r, right_pts), ("L", t_l, left_pts)]:
                for bi, (u_l, z_l) in enumerate(pts_list):
                    tx_t, ty_t = _rot_xy(u_l, c.FRAME_OUT, deg)
                    tx_p, ty_p = _rot_xy(u_l, c.FRAME_OUT + 0.20, deg)
                    bolted_joints.append({
                        "name": f"{pname}_{slbl}_{bi}", "master_part": tname, "slave_part": pname,
                        "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, z_l], "radius_mm": 12.0, "half_len_mm": 2.0},
                        "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, z_l], "radius_mm": 10.0, "half_len_mm": 1.0},
                        "pos_tol_mm": 2.0,
                    })

    out_dir = FEA_OUT / tag
    print(f"[FRAME FEA] Running `{tag}` (stiff={include_stiffeners}, pc={n_pc_panels}, parts={len(parts)}, joints={len(bolted_joints)})...", flush=True)
    res = r73.run_multibody_fea(tag, parts, fixed_regions, bolted_joints, load_regions, lumped_masses, out_dir, element_order=2, n_modes=4, timeout=480)
    k_frame = 30.0 / max(res["ux_load_mean_mm"], 1e-6)
    res["k_frame_N_mm"] = round(k_frame, 1)
    eq = res["equilibrium"]
    t_max = max(res["parts"][f"Tower_Q{q}"]["ux_max_mm"] for q in range(1, 5))
    print(f"  => {tag}: ux_top={res['ux_load_mean_mm']*1000:.1f} um (tow_max={t_max*1000:.1f} um), k={k_frame:.1f} N/mm, "
          f"LOADED f1={res['first_mode_hz']} Hz | F_err={eq['force_err_pct']}% M_err={eq['moment_err_pct']}%", flush=True)
    return res


def plot_frame_comparison() -> None:
    s0 = json.loads((FEA_OUT / "01_frame_before" / "summary.json").read_text())
    sa = json.loads((FEA_OUT / "04_frame_asa_closed" / "summary.json").read_text())
    sp = json.loads((FEA_OUT / "02_frame_proto_open" / "summary.json").read_text())
    sb = json.loads((FEA_OUT / "03_frame_benchy_closed" / "summary.json").read_text())
    d0 = np.load(FEA_OUT / "01_frame_before" / "surf_data.npz")
    db = np.load(FEA_OUT / "03_frame_benchy_closed" / "surf_data.npz")

    fig = plt.figure(figsize=(16.5, 5.6), dpi=160)
    fig.patch.set_facecolor("#121212")

    for col, (d, s, ttl) in enumerate([
        (d0, s0, "BEFORE (Rev 7.2): Unbraced Open-Top ASA Frame"),
        (db, sb, "AFTER (Rev 7.3): 8-Spoke Crown + Al Tie-Angles + 4x 4.5mm PC"),
    ]):
        ax = fig.add_subplot(1, 3, col + 1, projection="3d")
        ax.set_facecolor("#1a1a1a")
        pts, disp, u = d["coords"], d["disp"], d["u_mag"]
        step = max(1, len(pts) // 9500)
        pts, disp, u = pts[::step], disp[::step], u[::step]
        span = float(np.max(pts.max(axis=0) - pts.min(axis=0)))
        u_max = max(float(s["u_max_mm"]), 1e-6)
        exag = min(3500.0, max(1.0, (0.11 * span) / u_max))
        ax.scatter(pts[::5, 0], pts[::5, 1], pts[::5, 2], color="#52525b", s=0.7, alpha=0.16)
        sc_p = ax.scatter(pts[:, 0] + disp[:, 0] * exag, pts[:, 1] + disp[:, 1] * exag, pts[:, 2] + disp[:, 2] * exag,
                          c=u * 1000.0, cmap="turbo", s=3.0, alpha=0.90)
        cb = fig.colorbar(sc_p, ax=ax, orientation="horizontal", fraction=0.045, pad=0.04, shrink=0.82)
        cb.set_label("|u| (um)", color="#e4e4e7", fontsize=8)
        cb.ax.tick_params(colors="#a1a1aa", labelsize=7.5)
        ax.set_title(f"{ttl}\nux_top={s['ux_load_mean_mm']*1000:.1f} um | f1={s['first_mode_hz']:.1f} Hz ({exag:.0f}x)",
                     color="#f4f4f5", fontsize=8.6, fontweight="bold")
        ax.tick_params(colors="#a1a1aa", labelsize=7)
        ax.xaxis.pane.fill = ax.yaxis.pane.fill = ax.zaxis.pane.fill = False
        ext = np.ptp(pts, axis=0)
        ax.set_box_aspect(np.maximum(ext, 0.25 * max(float(ext.max()), 1.0)))

    ax3 = fig.add_subplot(1, 3, 3)
    ax3.set_facecolor("#1a1a1a")
    modes_lbl = ["Open Top\n(Rev 7.2\nASA)", "Rev 7.3\nProto Open\n(PET-CF)", "Rev 7.3\nBenchy 4PC\n(ASA)", "Rev 7.3\nBenchy 4PC\n(PET-CF)"]
    ss = [s0, sp, sa, sb]
    f1s = [s["first_mode_hz"] for s in ss]
    us = [s["ux_load_mean_mm"] * 1000.0 for s in ss]
    x = np.arange(4)
    w = 0.36
    ax3.bar(x - w / 2, f1s, w, label="Loaded f1 (Hz)", color="#f26c1d", alpha=0.95)
    ax3.bar(x + w / 2, us, w, label="Top Sway @ 30N (um)", color="#38bdf8", alpha=0.88)
    for i in range(4):
        ax3.text(x[i] - w / 2, f1s[i] * 1.04, f"{f1s[i]:.1f}\nHz", ha="center", va="bottom", color="#fdba74", fontsize=7.6, fontweight="bold")
        ax3.text(x[i] + w / 2, us[i] * 1.04, f"{us[i]:.1f}\num", ha="center", va="bottom", color="#7dd3fc", fontsize=7.6, fontweight="bold")
    ax3.set_xticks(x)
    ax3.set_xticklabels(modes_lbl, color="#e4e4e7", fontsize=7.6)
    ax3.tick_params(colors="#a1a1aa", labelsize=8)
    ax3.set_yscale("log")
    ax3.set_ylim(2.5, 160.0)
    ax3.set_ylabel("Log Scale (Hz / um)", color="#a1a1aa", fontsize=8)
    ax3.set_title("Whole-Frame Portal Stiffness (8 kg Loaded)", color="#f4f4f5", fontsize=9.2, fontweight="bold")
    ax3.legend(facecolor="#27272a", edgecolor="#3f3f46", labelcolor="#f4f4f5", fontsize=7.8, loc="upper right")
    for spn in ax3.spines.values():
        spn.set_color("#3f3f46")

    fig.suptitle("Quadrinator Rev 7.3 — 1:1 CAD-Matched 4-Quadrant Frame FEA (CalculiX C3D10 + Native *TIE, F_err <= 0.1%)",
                 color="#f4f4f5", fontsize=10.8, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = FEA_OUT / "fea_v73_whole_frame_comparison.png"
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print("Saved:", out_png)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    if args.all:
        run_frame_case("01_frame_before", tower_mat=r73.MAT_ASA, include_stiffeners=False, n_pc_panels=0)
        run_frame_case("02_frame_proto_open", tower_mat=MAT_PET_CF, include_stiffeners=True, n_pc_panels=3)
        run_frame_case("03_frame_benchy_closed", tower_mat=MAT_PET_CF, include_stiffeners=True, n_pc_panels=4)
        run_frame_case("04_frame_asa_closed", tower_mat=r73.MAT_ASA, include_stiffeners=True, n_pc_panels=4)
        plot_frame_comparison()
    elif args.plot:
        plot_frame_comparison()


if __name__ == "__main__":
    main()
