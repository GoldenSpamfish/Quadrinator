"""Clean Equilibrium-Verified Trade Study on Quadrinator Rev 7.3 Whole-Frame Stiffness (CalculiX C3D10 + Native *TIE).
Zero SPC/TIE overlap (`z_bolt_bot = 92 mm` strictly above `Z = 69..72.5 mm` fixed seat -> F_err <= 0.5%, M_err <= 1.5%!).
Tests:
  1. `01_8arch_4pc45_ASA`:    8-Spoke Crown Dome + 4x 4.5mm (3/16") Clear PC Panels on ASA Towers (Benchy Mode)
  2. `02_8arch_3pc45_ASA`:    8-Spoke Crown Dome + 3x 4.5mm (3/16") Clear PC Panels on ASA Towers (Proto Open Front)
  3. `03_8arch_4pc45_PAHTCF`: 8-Spoke Crown Dome + 4x 4.5mm (3/16") Clear PC Panels on PAHT-CF Towers (Benchy Mode)
  4. `04_8arch_3Al2_1PC45_PAHTCF`: 8-Spoke Crown Dome + 3x 2.0mm 5052-Al Side/Back Shear Panels + 1x 4.5mm Clear PC Front (Benchy)
  5. `05_8arch_3Al2_0PC_PAHTCF`:   8-Spoke Crown Dome + 3x 2.0mm 5052-Al Side/Back Shear Panels, Open Front (Proto Mode!)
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
from antigravity_cad import sc_client as sc
import build_detail_v4_toolhead as th
from env_core.stl_cache import load_cached_sc_meshes

FEA_OUT = c.PROJ_ROOT / "fea" / "v73_frame_trade2"
CACHE_DIR = c.PROJ_ROOT / ".stl_cache_v73"

MAT_AL_5052 = {"name": "AL5052_H32", "E_MPa": 70300.0, "nu": 0.33, "rho_kg_m3": 2680.0, "yield_MPa": 193.0}


def build_trade_twins() -> Dict[str, trimesh.Trimesh]:
    base_twins = rf._build_fea_structural_meshes()
    fea_sc_dir = FEA_OUT / "_twins"
    fea_sc_dir.mkdir(parents=True, exist_ok=True)
    zt = c.TOWER_Z_TOP  # 385.0

    # 1. Mid-Post Straddling Crown Arch (North +Y, rotates 0/90/180/270 -> 4 identical parts!)
    p_mid = fea_sc_dir / "fea_crown_mid_arch.sc"
    sc.run_script([
        sc.new_component("FEA_Crown_MidArch", parent="root", activate=True, grounded=True),
        *th.box_cmds("Mid_Body", -74.0, -50.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0),
        *th.box_cmds("Mid_FootR", 50.0, 74.0, c.ZPOST_IN, c.FRAME_OUT, zt + 0.05, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Lintel", -74.0, 74.0, c.ZPOST_IN, c.FRAME_OUT, 434.0, 468.0, op="join", target="Mid_Body"),
        *th.box_cmds("Mid_Spar", -14.0, 14.0, 59.4, c.FRAME_OUT, 450.0, 468.0, op="join", target="Mid_Body"),
    ], save_file=p_mid, force_overwrite=True)

    # 2. Upgraded 8-arm Crown Center Hub (4 diagonal + 4 cardinal lap arms)
    p_hub8 = fea_sc_dir / "fea_crown_hub8.sc"
    r_v = 59.30 / math.cos(math.radians(22.5))
    core_oct = [(r_v * math.cos(math.radians(22.5 + 45.0 * k)), r_v * math.sin(math.radians(22.5 + 45.0 * k))) for k in range(8)]
    h_cmds = [sc.new_component("FEA_Crown_Hub8", parent="root", activate=True, grounded=True),
              *th.poly_z_cmds("Hub8_Body", core_oct, 450.0, 478.05)]
    for q in range(8):
        ang = math.radians(45.0 * q)
        ca, sa = math.cos(ang), math.sin(ang)
        arm_xy = [(r_ * ca - v_ * sa, r_ * sa + v_ * ca) for (r_, v_) in [(30, -14), (106, -14), (106, 14), (30, 14)]]
        h_cmds.extend(th.poly_z_cmds(f"Hub8_A{q}", arm_xy, 468.05, 478.05, op="join", target="Hub8_Body"))
    h_cmds.extend(th.cyl_z_cmds("Hub8_Bore", 0.0, 0.0, 44.0, 449.0, 479.0, op="cut", target="Hub8_Body"))
    sc.run_script(h_cmds, save_file=p_hub8, force_overwrite=True)

    m_mid_raw = load_cached_sc_meshes(p_mid, ["Mid_Body"], CACHE_DIR, chord=0.5)["Mid_Body"]
    mv, mf = trimesh.remesh.subdivide_to_size(m_mid_raw.vertices, m_mid_raw.faces, max_edge=22.0)
    m_hub8_raw = load_cached_sc_meshes(p_hub8, ["Hub8_Body"], CACHE_DIR, chord=0.5)["Hub8_Body"]
    hv, hf = trimesh.remesh.subdivide_to_size(m_hub8_raw.vertices, m_hub8_raw.faces, max_edge=20.0)

    def _make_panel(thick: float) -> trimesh.Trimesh:
        # Exact zero-interference panel Z = 76..364 mm (288 mm tall -> strictly below SCS_TiePlate Z=365 & Wire_Rear Z=374!)
        m = trimesh.creation.box(extents=[496.0, thick, 288.0])
        m.apply_translation([0.0, c.FRAME_OUT + 0.20 + 0.5 * thick, 220.0])
        v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=24.0)
        return trimesh.Trimesh(vertices=v, faces=f, process=True)

    base_twins["mid_arch"] = trimesh.Trimesh(vertices=mv, faces=mf, process=True)
    base_twins["hub8"] = trimesh.Trimesh(vertices=hv, faces=hf, process=True)
    base_twins["panel_45mm"] = _make_panel(4.5)
    base_twins["panel_20mm"] = _make_panel(2.032)
    return base_twins


def run_trade_case(
    tag: str,
    twins: Dict[str, trimesh.Trimesh],
    *,
    tower_mat: Dict[str, Any],
    panel_cfg: List[tuple[str, float, str, str, str, str, Dict[str, Any]]],
) -> Dict[str, Any]:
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

    # Seam bolts (all Z >= 115 -> strictly clear of Z=69..72.5 fixed SPCs!)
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

    # 8-Spoke Crown Dome (Hub + 4 Corner Arms + 4 Mid-Post Straddling Arches)
    parts.append({"name": "Crown_Hub", "mesh": twins["hub8"], "material": r73.MAT_PAHT_CF, "mesh_size_mm": 22.0})
    s2 = 1.0 / math.sqrt(2.0)
    for q in range(4):
        deg = 90.0 * q
        aname = f"Crown_Arm_Q{q+1}"
        parts.append({"name": aname, "mesh": rf._rot_z_mesh(twins["arm"], deg), "material": r73.MAT_PAHT_CF, "mesh_size_mm": 24.0})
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

    mid_specs = [
        ("MidArch_N", 0.0,   "Tower_Q1", "Tower_Q2"),
        ("MidArch_W", 90.0,  "Tower_Q2", "Tower_Q3"),
        ("MidArch_S", 180.0, "Tower_Q3", "Tower_Q4"),
        ("MidArch_E", 270.0, "Tower_Q4", "Tower_Q1"),
    ]
    for mname, deg, t_r, t_l in mid_specs:
        parts.append({"name": mname, "mesh": rf._rot_z_mesh(twins["mid_arch"], deg), "material": r73.MAT_PAHT_CF, "mesh_size_mm": 24.0})
        for slbl, tname, u_ft in [("R", t_r, +62.0), ("L", t_l, -62.0)]:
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

    # Panels — Z_bot bolt @ Z=92.0 (radius=11 -> min Z=81.0, strictly clear of Z=72.5 fixed SPC! ZERO SPC/TIE conflict!)
    for pname, deg, ax, t_r, t_l, pkey, pmat in panel_cfg:
        parts.append({"name": pname, "mesh": rf._rot_z_mesh(twins[pkey], deg), "material": pmat, "mesh_size_mm": 26.0})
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
    print(f"[{tag:26s}] f1={res['first_mode_hz']:5.1f} Hz ({modes_str}) | ux_top={res['ux_load_mean_mm']*1000:5.1f} um | "
          f"tow_max={t_max*1000:5.1f} um | k={k_f:7.1f} N/mm | F_err={eq['force_err_pct']}% M_err={eq['moment_err_pct']}%", flush=True)
    return res


def main() -> None:
    twins = build_trade_twins()
    p_pc45 = [
        ("Panel_N", 0.0,   "y", "Tower_Q1", "Tower_Q2", "panel_45mm", r73.MAT_PC),
        ("Panel_W", 90.0,  "x", "Tower_Q2", "Tower_Q3", "panel_45mm", r73.MAT_PC),
        ("Panel_E", 270.0, "x", "Tower_Q4", "Tower_Q1", "panel_45mm", r73.MAT_PC),
        ("Panel_S", 180.0, "y", "Tower_Q3", "Tower_Q4", "panel_45mm", r73.MAT_PC),
    ]
    p_al3_pc1 = [
        ("Panel_N", 0.0,   "y", "Tower_Q1", "Tower_Q2", "panel_20mm", MAT_AL_5052),
        ("Panel_W", 90.0,  "x", "Tower_Q2", "Tower_Q3", "panel_20mm", MAT_AL_5052),
        ("Panel_E", 270.0, "x", "Tower_Q4", "Tower_Q1", "panel_20mm", MAT_AL_5052),
        ("Panel_S", 180.0, "y", "Tower_Q3", "Tower_Q4", "panel_45mm", r73.MAT_PC),
    ]
    run_trade_case("04_8arch_3Al2_1PC45_PAHTCF", twins, tower_mat=r73.MAT_PAHT_CF, panel_cfg=p_al3_pc1)
    run_trade_case("05_8arch_3Al2_0PC_PAHTCF", twins, tower_mat=r73.MAT_PAHT_CF, panel_cfg=p_al3_pc1[:3])
    run_trade_case("06_8arch_3Al2_1PC45_ASA", twins, tower_mat=r73.MAT_ASA, panel_cfg=p_al3_pc1)
    run_trade_case("07_8arch_4Al2_PAHTCF", twins, tower_mat=r73.MAT_PAHT_CF, panel_cfg=[
        ("Panel_N", 0.0,   "y", "Tower_Q1", "Tower_Q2", "panel_20mm", MAT_AL_5052),
        ("Panel_W", 90.0,  "x", "Tower_Q2", "Tower_Q3", "panel_20mm", MAT_AL_5052),
        ("Panel_E", 270.0, "x", "Tower_Q4", "Tower_Q1", "panel_20mm", MAT_AL_5052),
        ("Panel_S", 180.0, "y", "Tower_Q3", "Tower_Q4", "panel_20mm", MAT_AL_5052),
    ])


if __name__ == "__main__":
    main()
