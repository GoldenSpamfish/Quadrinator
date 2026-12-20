"""Quick test of Rev 7.3 FINAL Stiff Frame:
8-Spoke Crown Dome (with 45° MidArch knee gussets!) + 4x Full-Span 0.080" 5052-Al Top Tie L-Angles
+ 4.5mm Clear Polycarbonate Side Shear Panels (3-panel Open-Front Proto vs 4-panel Benchy Monocoque)!
Tests BOTH ASA (2.1 GPa) AND Bambu PET-CF (5.0 GPa) Towers!
"""
from __future__ import annotations
import math, sys
from pathlib import Path
from typing import Any, Dict, List
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c
import run_v73_coupled_stiffness_fea as r73
import run_v73_frame_fea as rf
import test_v73_stiff_frame_trade as trd
from antigravity_cad import sc_client as sc
import build_detail_v4_toolhead as th
from env_core.stl_cache import load_cached_sc_meshes

FEA_OUT = c.PROJ_ROOT / "fea" / "v73_frame_final_test"
CACHE_DIR = c.PROJ_ROOT / ".stl_cache_v73"

MAT_PET_CF = {"name": "PET_CF", "E_MPa": 5000.0, "nu": 0.35, "rho_kg_m3": 1290.0, "yield_MPa": 72.0}
MAT_AL_5052 = {"name": "AL5052_H32", "E_MPa": 70300.0, "nu": 0.33, "rho_kg_m3": 2680.0, "yield_MPa": 193.0}


def build_final_twins() -> Dict[str, trimesh.Trimesh]:
    twins = trd.build_trade_twins()
    fea_sc_dir = FEA_OUT / "_twins"
    fea_sc_dir.mkdir(parents=True, exist_ok=True)
    zt = c.TOWER_Z_TOP  # 385.0

    # 1. Gusseted Mid-Post Straddling Crown Arch (twin feet @ X=+-58, lintel Z=434..468, radial spar Y=59.4..266, PLUS dual 45° knee gussets!)
    p_mid = fea_sc_dir / "fea_crown_mid_arch_guss.sc"
    knee_yz = [(245.0, 434.0), (245.0, 450.0), (210.0, 450.0), (241.0, 434.0)]
    sc.run_script([
        sc.new_component("FEA_Crown_MidArch_G", parent="root", activate=True, grounded=True),
        *th.box_cmds("Mid_Body", -70.0, -48.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0),
        *th.box_cmds("Mid_FootR", 48.0, 70.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Lintel", -70.0, 70.0, c.ZPOST_IN, c.FRAME_OUT, 434.0, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Spar", -14.0, 14.0, 59.4, c.FRAME_OUT, 450.0, 468.0, op="join", target="Mid_Body"),
        *th.poly_x_cmds("Mid_Knee", knee_yz, -14.0, 14.0, op="join", target="Mid_Body"),
    ], save_file=p_mid, force_overwrite=True)

    # 2. Full-Span 0.080" (2.032 mm) 5052-H32 SendCutSend Aluminum Top Tie L-Angle (replaces tiny Tie Plate!)
    #    Vertical web: X=-248..+248, Y=266.2..268.232, Z=365.0..385.0
    #    Horizontal stiffening flange (cable tray lip!): X=-248..+248, Y=266.2..286.0, Z=365.0..367.032
    p_rail = fea_sc_dir / "fea_al_top_angle.sc"
    ang_yz = [
        (c.FRAME_OUT + 0.20, 365.0),
        (c.FRAME_OUT + 20.0, 365.0),
        (c.FRAME_OUT + 20.0, 367.032),
        (c.FRAME_OUT + 2.232, 367.032),
        (c.FRAME_OUT + 2.232, 385.0),
        (c.FRAME_OUT + 0.20, 385.0),
    ]
    sc.run_script([
        sc.new_component("FEA_Al_TopAngle", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("Al_TopAngle", ang_yz, -248.0, 248.0),
    ], save_file=p_rail, force_overwrite=True)

    m_mid_raw = load_cached_sc_meshes(p_mid, ["Mid_Body"], CACHE_DIR, chord=0.5)["Mid_Body"]
    mv, mf = trimesh.remesh.subdivide_to_size(m_mid_raw.vertices, m_mid_raw.faces, max_edge=22.0)
    m_rail_raw = load_cached_sc_meshes(p_rail, ["Al_TopAngle"], CACHE_DIR, chord=0.5)["Al_TopAngle"]
    rv, rf_f = trimesh.remesh.subdivide_to_size(m_rail_raw.vertices, m_rail_raw.faces, max_edge=20.0)
    twins["mid_arch_g"] = trimesh.Trimesh(vertices=mv, faces=mf, process=True)
    twins["al_angle"] = trimesh.Trimesh(vertices=rv, faces=rf_f, process=True)
    return twins


def run_final_case(tag: str, twins: Dict[str, trimesh.Trimesh], *, tower_mat: Dict[str, Any], crown_mat: Dict[str, Any], n_pc_panels: int) -> Dict[str, Any]:
    m_tow = twins["tower"]
    parts: List[Dict[str, Any]] = []
    fixed_regions: List[Dict[str, Any]] = []
    bolted_joints: List[Dict[str, Any]] = []
    load_regions: List[Dict[str, Any]] = []
    lumped_masses: List[Dict[str, Any]] = []

    for q in range(4):
        deg = 90.0 * q
        pname = f"Tower_Q{q+1}"
        parts.append({"name": pname, "mesh": rf._rot_z_mesh(m_tow, deg), "material": tower_mat, "mesh_size_mm": 26.0})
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

    # 8-Spoke Crown Dome (4 Corner + 4 Gusseted Mid-Post Arches + 1 Octagonal Hub)
    parts.append({"name": "Crown_Hub", "mesh": twins["hub8"], "material": crown_mat, "mesh_size_mm": 22.0})
    s2 = 1.0 / math.sqrt(2.0)
    for q in range(4):
        deg = 90.0 * q
        aname = f"Crown_Arm_Q{q+1}"
        parts.append({"name": aname, "mesh": rf._rot_z_mesh(twins["arm"], deg), "material": crown_mat, "mesh_size_mm": 24.0})
        for bi, (bx, by) in enumerate([(236.0, 257.5), (257.5, 236.0)]):
            rx, ry = rf._rot_xy(bx, by, deg)
            bolted_joints.append({
                "name": f"CrownBase_Q{q+1}_{bi}", "master_part": f"Tower_Q{q+1}", "slave_part": aname,
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5,
            })
        for bi, rv in enumerate([70.0, 94.0]):
            rx, ry = rf._rot_xy(rv * s2, rv * s2, deg)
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
        # 1. Gusseted Mid-Post Crown Arch
        mname = f"MidArch_{slbl_s}"
        parts.append({"name": mname, "mesh": rf._rot_z_mesh(twins["mid_arch_g"], deg), "material": crown_mat, "mesh_size_mm": 24.0})
        for slbl, tname, u_ft in [("R", t_r, +58.0), ("L", t_l, -58.0)]:
            rx, ry = rf._rot_xy(u_ft, 255.5, deg)
            bolted_joints.append({
                "name": f"{mname}_Ft{slbl}", "master_part": tname, "slave_part": mname,
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5,
            })
        for bi, rv in enumerate([70.0, 94.0]):
            rx, ry = rf._rot_xy(0.0, rv, deg)
            bolted_joints.append({
                "name": f"{mname}_Hub_{bi}", "master_part": mname, "slave_part": "Crown_Hub",
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.0], "radius_mm": 11.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 468.05], "radius_mm": 9.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5,
            })
        # 2. Full-Span 0.080" 5052-Al Top Perimeter Tie-Angle (replaces 02_scs_frame_tie_plate! 8x M5 bolts across beam!)
        rname = f"AlAngle_{slbl_s}"
        parts.append({"name": rname, "mesh": rf._rot_z_mesh(twins["al_angle"], deg), "material": MAT_AL_5052, "mesh_size_mm": 20.0})
        for slbl, tname, u_list in [("R", t_r, [10.0, 28.0, 128.0, 238.0]), ("L", t_l, [-10.0, -28.0, -128.0, -238.0])]:
            for bi, u_b in enumerate(u_list):
                tx_t, ty_t = rf._rot_xy(u_b, c.FRAME_OUT, deg)
                tx_p, ty_p = rf._rot_xy(u_b, c.FRAME_OUT + 0.20, deg)
                bolted_joints.append({
                    "name": f"{rname}_{slbl}_{bi}", "master_part": tname, "slave_part": rname,
                    "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, 374.0], "radius_mm": 10.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, 374.0], "radius_mm": 9.0, "half_len_mm": 1.0},
                    "pos_tol_mm": 2.0,
                })

    # 3. 4.5 mm Clear Polycarbonate Stressed-Skin Side Shear Panels (Z = 76..364 -> 0 collision with AlAngle Z=365..385!)
    for slbl_s, deg, ax, t_r, t_l in side_specs[:n_pc_panels]:
        pname = f"Panel_{slbl_s}"
        parts.append({"name": pname, "mesh": rf._rot_z_mesh(twins["panel_45mm"], deg), "material": r73.MAT_PC, "mesh_size_mm": 26.0})
        right_pts = [
            (12.0, 92.0), (12.0, 165.0), (12.0, 274.0), (12.0, 354.0),
            (238.0, 92.0), (238.0, 165.0), (238.0, 274.0), (238.0, 354.0),
        ]
        left_pts = [(-u, z) for (u, z) in right_pts]
        for slbl, tname, pts_list in [("R", t_r, right_pts), ("L", t_l, left_pts)]:
            for bi, (u_l, z_l) in enumerate(pts_list):
                tx_t, ty_t = rf._rot_xy(u_l, c.FRAME_OUT, deg)
                tx_p, ty_p = rf._rot_xy(u_l, c.FRAME_OUT + 0.20, deg)
                bolted_joints.append({
                    "name": f"{pname}_{slbl}_{bi}", "master_part": tname, "slave_part": pname,
                    "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_t, ty_t, z_l], "radius_mm": 12.0, "half_len_mm": 2.0},
                    "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [tx_p, ty_p, z_l], "radius_mm": 10.0, "half_len_mm": 1.0},
                    "pos_tol_mm": 2.0,
                })

    out_dir = FEA_OUT / tag
    res = r73.run_multibody_fea(tag, parts, fixed_regions, bolted_joints, load_regions, lumped_masses, out_dir, element_order=2, n_modes=4, timeout=480)
    k_f = 30.0 / max(res["ux_load_mean_mm"], 1e-6)
    eq = res["equilibrium"]
    t_max = max(res["parts"][f"Tower_Q{q}"]["ux_max_mm"] for q in range(1, 5))
    modes_str = ", ".join(f"{m['freq_hz']:.1f}" for m in res["modes"])
    print(f"[{tag:28s}] f1={res['first_mode_hz']:5.1f} Hz ({modes_str}) | ux_top={res['ux_load_mean_mm']*1000:5.1f} um | "
          f"tow_max={t_max*1000:5.1f} um | k={k_f:7.1f} N/mm | F_err={eq['force_err_pct']}% M_err={eq['moment_err_pct']}%", flush=True)
    return res


def main() -> None:
    twins = build_final_twins()
    run_final_case("08_FINAL_AlAngle_4PC_ASA", twins, tower_mat=r73.MAT_ASA, crown_mat=MAT_PET_CF, n_pc_panels=4)
    run_final_case("09_FINAL_AlAngle_3PC_PETCF", twins, tower_mat=MAT_PET_CF, crown_mat=MAT_PET_CF, n_pc_panels=3)
    run_final_case("10_FINAL_AlAngle_4PC_PETCF", twins, tower_mat=MAT_PET_CF, crown_mat=MAT_PET_CF, n_pc_panels=4)


if __name__ == "__main__":
    main()
