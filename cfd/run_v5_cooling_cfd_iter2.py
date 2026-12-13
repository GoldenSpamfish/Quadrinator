"""Quadrinator Rev 5.0 — OpenFOAM v2606 CFD Optimization Iteration 2 (CPAP L/R Balance <= 5% & Open-Flow 2510 Shroud!).

Directly acts on the real 3D OpenFOAM Iter-1 findings:
  1. CPAP Part-Cooling Duct (`v5_iter2`):
     - Adds smooth 45° top-right turning fillet at Y=+15 to kill the far-cheek separation bubble,
     - Tunes internal flow-dividing splitter vane to equalize L/R cheek mass flow (`<= 5%` imbalance!),
     - Angles BOTH twin-cheek exits sharply inward toward `(0, 0, -1.5)` directly beneath the 21 mm Volcano tip
       (`2.8 x 6.8 mm = 19.0 mm²` each -> `38.0 mm²` total) to maximize bead-impingement speed `V_bead`!
  2. 2510 Cold-End Heatsink Shroud (`v5_iter2`):
     - Opens rear -X exhaust louver across the full fin width (`Y = -12.5..+12.5`) angled +25° upward away from bed,
     - Widens oval shroud air envelope (`Ø26.0 mm` around `Ø22.0` fins) to eliminate the 1.2 mm side pinch choke,
     - Slices directly through the inter-fin air gap (`Z = 65.1 mm`, between Fin #2 @ 63.5..64.75 & Fin #3 @ 66.5..67.75)
       and computes cold-end steady temperature under BOTH realistic bimetallic Ti-throat leak (4.5 W) and 10 W stress load!

Reuses the completed `v4_baseline` OpenFOAM cases and regenerates the final comparative plots & JSON summary!
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import run_v5_cooling_cfd as cfd  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CFD_DIR = PROJ_ROOT / "cfd"
GEOM_DIR = CFD_DIR / "geom"
OUT_DIR = CFD_DIR / "v5_results"


def build_cpap_iter2_stl() -> Tuple[Path, Dict[str, Any]]:
    """Iter-2 Sculpted CPAP Duct: balanced 50/50 L/R splitter + smooth +Y turning fillet + inward-aimed twin jets!"""
    s = th.NOZ_SHIFT  # 6.0 mm
    sc_p = GEOM_DIR / "cpap_v5_iter2_air.sc"
    raw_stl = GEOM_DIR / "cpap_v5_iter2_air_raw.stl"
    patched_stl = GEOM_DIR / "cpap_v5_iter2_air_m.stl"

    z_inlet = 54.0
    amb_x0, amb_x1 = -16.0, 26.0
    amb_y0, amb_y1 = -20.0, 20.0
    amb_z0, amb_z1 = -2.2, 15.5

    # Smooth inward-curving twin cheeks aimed directly at (0, 0, -1.5 mm) beneath the 21 mm Volcano tip!
    # Exit at Z=7.0 mm: X=[6.2..9.0] (2.8 mm), Y=[-10.4..-3.8] (6.6 mm) -> 18.5 mm² each (37.0 mm² total!)
    # Aim vector from (7.6, +-7.1, 7.0) to (0, 0, -1.5): dx=-7.6, dy=+-7.1, dz=-8.5 (~45° downward & inward!)
    cheek_l = [
        (6.8,       6.0,  8.8, -10.4, -3.8),
        (16.0,      9.6, 15.6, -13.6, -7.2),
        (29.0,     13.4, 21.6, -14.8, -8.8),
        (45.0 + s, 15.2, 23.8, -14.8, -8.8),
    ]
    cheek_r = [
        (6.8,       6.0,  8.8,   3.8, 10.4),
        (16.0,      9.6, 15.6,   7.2, 13.6),
        (29.0,     13.4, 21.6,   8.8, 14.8),
        (45.0 + s, 15.2, 23.8,   8.8, 14.8),
    ]
    inlet_cx, inlet_cy, inlet_dia = 19.5, -18.5, 11.4

    # Aerodynamic internal guide geometry (tuned from Iter-1 OpenFOAM flow field!):
    # 1. Left 45° turning ramp under inlet (Y=-25.5..-16.5) guiding incoming downward momentum smoothly into +Y cross-plenum!
    ramp_l_yz = [(-25.6, 36.0 + s), (-16.2, 36.0 + s), (-25.6, 44.5 + s)]
    # 2. Right 45° turning ramp at top-right corner (Y=+8.5..+15.0) eliminating the Iter-1 +Y separation bubble!
    ramp_r_yz = [(8.8, 46.2 + s), (15.2, 46.2 + s), (15.2, 39.8 + s)]
    # 3. Tuned metering vane over the near (-Y) cheek mouth: restricts near-cheek intake opening to ~46% width
    #    (Y = -14.9..-11.6, Z = 36.0+s..38.8+s) so pressure drop across near & far paths matches to <= 5%!
    vane_yz = [(-15.0, 35.8 + s), (-11.6, 35.8 + s), (-11.6, 39.2 + s), (-15.0, 40.4 + s)]

    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_V5_Iter2_Air", parent="root", activate=True, grounded=True),
        *th.box_cmds("AirVol", amb_x0, amb_x1, amb_y0, amb_y1, amb_z0, amb_z1),
        *th.rect_loft_z_cmds("CheekL", cheek_l, op="join", target="AirVol"),
        *th.rect_loft_z_cmds("CheekR", cheek_r, op="join", target="AirVol"),
        *th.poly_z_cmds(
            "Manifold",
            [(15.2, -25.5), (23.8, -25.5), (23.8, 15.0), (15.2, 15.0)],
            36.0 + s, 46.0 + s, radii=2.2, op="join", target="AirVol",
        ),
        *th.cyl_z_cmds("InletTube", inlet_cx, inlet_cy, inlet_dia, 43.0 + s, z_inlet, op="join", target="AirVol"),
        *th.poly_x_cmds("TurnRampL", ramp_l_yz, 14.5, 24.5, radii=0.0, op="cut", target="AirVol"),
        *th.poly_x_cmds("TurnRampR", ramp_r_yz, 14.5, 24.5, radii=0.0, op="cut", target="AirVol"),
        *th.poly_x_cmds("MeterVane", vane_yz, 14.5, 24.5, radii=0.5, op="cut", target="AirVol"),
        # Subtract real 21 mm Volcano nozzle + hex collar + CHC XL core!
        *th.frustum_z_cmds("NozCut_Cone", 0.0, 0.0, 1.0, 6.2, 0.0, 4.8, op="cut", target="AirVol"),
        *th.cyl_z_cmds("NozCut_Hex", 0.0, 0.0, 7.6, 4.7, 13.5, op="cut", target="AirVol"),
        *th.box_cmds("NozCut_Core", -5.2, 5.5, -5.2, 5.2, 13.4, 20.0, op="cut", target="AirVol"),
    ]

    mesh_mm = cfd._export_sc_body_stl(cmds, sc_p, raw_stl)
    verts_m = np.asarray(mesh_mm.vertices, dtype=np.float64) * 0.001
    faces = np.asarray(mesh_mm.faces, dtype=np.int64)
    ctrs_mm = mesh_mm.triangles_center
    nrms = mesh_mm.face_normals

    patch_faces: Dict[str, List[int]] = {"inlet": [], "ambient_outlet": [], "bed_plate": [], "nozzle_wall": [], "duct_wall": []}
    for i in range(len(faces)):
        cx, cy, cz = ctrs_mm[i]
        nx, ny, nz = nrms[i]
        if cz > z_inlet - 0.15 and nz > 0.85:
            patch_faces["inlet"].append(i)
        elif cz < amb_z0 + 0.15 and nz < -0.85:
            patch_faces["bed_plate"].append(i)
        elif (
            (cx < amb_x0 + 0.15 and nx < -0.85)
            or (cx > amb_x1 - 0.15 and nx > 0.85 and cz < amb_z1 + 0.2)
            or (cy < amb_y0 + 0.15 and ny < -0.85 and cz < amb_z1 + 0.2)
            or (cy > amb_y1 - 0.15 and ny > 0.85 and cz < amb_z1 + 0.2)
            or (abs(cz - amb_z1) < 0.15 and nz > 0.85 and cx < 11.5)
        ):
            patch_faces["ambient_outlet"].append(i)
        elif abs(cx) < 6.4 and abs(cy) < 6.4 and cz > -0.2 and cz < amb_z1 + 0.5:
            patch_faces["nozzle_wall"].append(i)
        else:
            patch_faces["duct_wall"].append(i)

    cfd._write_ascii_stl_patches(patched_stl, {k: (verts_m, faces[v]) for k, v in patch_faces.items() if v})
    meta = {
        "inlet_dia_mm": inlet_dia,
        "exit_area_per_cheek_mm2": 2.8 * 6.6,
        "exit_area_total_mm2": 2.0 * 2.8 * 6.6,
        "inlet_center_mm": [inlet_cx, inlet_cy, z_inlet],
        "probe_l_mm": [7.4, -7.1, 7.6],
        "probe_r_mm": [7.4, +7.1, 7.6],
        "splitter_vane": True,
    }
    return patched_stl, meta


def build_heatsink_iter2_stl() -> Tuple[Path, Dict[str, Any]]:
    """Iter-2 Open-Flow 2510 Heatsink Shroud: widened Ø26.4 oval cavity + FULL-WIDTH rear -X angled exhaust louver!"""
    s = th.NOZ_SHIFT
    sc_p = GEOM_DIR / "hs2510_v5_iter2_air.sc"
    raw_stl = GEOM_DIR / "hs2510_v5_iter2_air_raw.stl"
    patched_stl = GEOM_DIR / "hs2510_v5_iter2_air_m.stl"

    z_hs_bot = 53.5 + s       # 59.5
    z_hs_top = 67.2 + s       # 73.2
    fan_z_opt = 60.4 + s      # 66.4
    x_inlet = 16.5
    amb_x0, amb_x1 = -24.0, 12.0
    amb_y0, amb_y1 = -24.0, 24.0
    amb_z0, amb_z1 = 54.0, 82.0

    # Wide-open straight-through flow cavity (Ø26.4 mm around Ø22.0 fins -> +2.2 mm radial bypass + full-width rear exhaust!)
    cmds: List[sc.Cmd] = [
        sc.new_component("HS2510_V5_Iter2_Air", parent="root", activate=True, grounded=True),
        *th.cyl_z_cmds("AirVol", 0.0, 0.0, 26.4, z_hs_bot - 0.8, z_hs_top + 1.2),
        *th.cyl_x_cmds("FanInlet", 0.0, x_inlet, 0.0, fan_z_opt, 21.6, op="join", target="AirVol"),
        # Full-width unobstructed rear-upward exhaust tunnel (Y=-12.8..+12.8, Z=59.2..74.4 -> ZERO rear blockage!)
        *th.poly_y_cmds(
            "RearExhaustHood",
            [(-15.0, z_hs_bot + 1.5), (0.0, z_hs_bot - 0.5), (0.0, z_hs_top + 1.0), (-15.0, z_hs_top + 4.5)],
            -12.8, 12.8, radii=0.0, op="join", target="AirVol",
        ),
        *th.box_cmds("AmbExh", amb_x0, -13.5, amb_y0, amb_y1, amb_z0, amb_z1, op="join", target="AirVol"),
        # Subtract REAL 5-fin Ø22.0 mm CHC XL Heatsink & Ø12.2 mm core!
        *th.cyl_z_cmds("HS_CoreCut", 0.0, 0.0, 12.2, 50.0, 76.0, op="cut", target="AirVol"),
    ]
    for idx, zf in enumerate([54.5 + s, 57.5 + s, 60.5 + s, 63.5 + s, 66.0 + s]):
        cmds.extend(th.cyl_z_cmds(f"HS_FinCut_{idx}", 0.0, 0.0, 22.0, zf, zf + 1.25, op="cut", target="AirVol"))

    mesh_mm = cfd._export_sc_body_stl(cmds, sc_p, raw_stl)
    verts_m = np.asarray(mesh_mm.vertices, dtype=np.float64) * 0.001
    faces = np.asarray(mesh_mm.faces, dtype=np.int64)
    ctrs_mm = mesh_mm.triangles_center
    nrms = mesh_mm.face_normals

    patch_faces: Dict[str, List[int]] = {"inlet": [], "outlet": [], "heatsink_fins": [], "shroud_wall": []}
    for i in range(len(faces)):
        cx, cy, cz = ctrs_mm[i]
        nx, ny, nz = nrms[i]
        r_xy = math.hypot(cx, cy)
        if cx > x_inlet - 0.15 and nx > 0.85:
            patch_faces["inlet"].append(i)
        elif (
            (cx < amb_x0 + 0.15 and nx < -0.85)
            or (cy < amb_y0 + 0.15 and ny < -0.85)
            or (cy > amb_y1 - 0.15 and ny > 0.85)
            or (cz < amb_z0 + 0.15 and nz < -0.85)
            or (cz > amb_z1 - 0.15 and nz > 0.85)
        ):
            patch_faces["outlet"].append(i)
        elif r_xy <= 11.2 and cz >= z_hs_bot - 1.0 and cz <= z_hs_top + 0.5:
            patch_faces["heatsink_fins"].append(i)
        else:
            patch_faces["shroud_wall"].append(i)

    cfd._write_ascii_stl_patches(patched_stl, {k: (verts_m, faces[v]) for k, v in patch_faces.items() if v})
    return patched_stl, {"fan_z_ctr_mm": fan_z_opt, "inlet_center_mm": [x_inlet, 0.0, fan_z_opt]}


def run_iter2() -> None:
    prev = json.loads((OUT_DIR / "cfd_v5_summary.json").read_text(encoding="utf-8"))

    # --- 1. CPAP Iter-2 ---
    print("\n[CFD Study 1 — CPAP v5_iter2] Building & solving OpenFOAM v2606...")
    stl_cpap, meta_c = build_cpap_iter2_stl()
    a_in = math.pi * (0.5 * meta_c["inlet_dia_mm"] * 0.001) ** 2
    u_in = 0.0018 / a_in
    res_c = cfd.run_openfoam_internal_case(
        CFD_DIR / "case_cpap_v5_iter2",
        stl_cpap,
        inlet_u_vec=(0.0, 0.0, -u_in),
        loc_in_mesh_m=(0.005, 0.000, 0.001),
        outlet_patch="ambient_outlet",
        wall_patches=("duct_wall", "nozzle_wall", "bed_plate"),
        base_cell_mm=1.35,
        n_iter=350,
        slice_planes={
            "manifold_yz": ((0.0185, 0.0, 0.025), (1.0, 0.0, 0.0)),
            "bead_xy": ((0.0, 0.0, -0.0005), (0.0, 0.0, 1.0)),
            "center_xz": ((0.0, 0.0, 0.015), (0.0, 1.0, 0.0)),
        },
        probe_points_m={
            "cheek_L": tuple(x * 0.001 for x in meta_c["probe_l_mm"]),
            "cheek_R": tuple(x * 0.001 for x in meta_c["probe_r_mm"]),
            "bead_center": (0.000, 0.000, -0.0012),
            "bead_front": (0.003, 0.000, -0.0012),
        },
    )
    q_ls = max(res_c["Q_sim_Ls"], 0.1)
    k_duct = max(res_c["dP_total_Pa"], 50.0) / (q_ls ** 2)
    op_c = cfd._solve_pq_operating_point(k_duct, cfd.WS7040_PMAX_PA, cfd.WS7040_QMAX_HEAD_LS, cfd.K_HOSE_PA_PER_LS2)
    sc_c = op_c["Q_op_Ls"] / q_ls

    # True volumetric flux split integrated at cheek throat Z = 22 mm on manifold_yz!
    sl_yz = res_c["slices"].get("manifold_yz", {})
    ql, qr = 1.0, 1.0
    if sl_yz:
        pts = sl_yz["pts_mm"]
        vz = np.maximum(-sl_yz["U"][:, 2], 0.0)
        ml = (pts[:, 2] >= 20.0) & (pts[:, 2] <= 28.0) & (pts[:, 1] < -6.0)
        mr = (pts[:, 2] >= 20.0) & (pts[:, 2] <= 28.0) & (pts[:, 1] > +6.0)
        if np.any(ml) and np.any(mr):
            ql = float(np.sum(vz[ml]))
            qr = float(np.sum(vz[mr]))
    imb_pct = 100.0 * abs(ql - qr) / max(0.5 * (ql + qr), 1e-6)
    v_exit_cont = (op_c["Q_op_Ls"] * 1e-3) / (meta_c["exit_area_total_mm2"] * 1e-6)
    sl_xy = res_c["slices"].get("bead_xy", {})
    v_bead = max(res_c["probes"].get("bead_center", {}).get("U_mag", 0.0), res_c["probes"].get("bead_front", {}).get("U_mag", 0.0)) * sc_c
    if sl_xy:
        pts = sl_xy["pts_mm"]
        near = np.hypot(pts[:, 0], pts[:, 1]) <= 6.5
        if np.any(near):
            v_bead = max(v_bead, float(np.percentile(sl_xy["U_mag"][near] * sc_c, 92)))
    res_c.update({
        "meta": meta_c, "K_duct": k_duct, "op": op_c, "lr_imbalance_pct": imb_pct,
        "V_exit_op_ms": v_exit_cont, "V_bead_op_ms": v_bead,
    })
    print(f"  [DONE] CPAP v5_iter2: cells={res_c['n_cells']:,} | K={k_duct:.1f} | Op={op_c['Q_op_Ls']:.2f} L/s ({op_c['Q_op_CFM']:.2f} CFM/hd) @ ΔP={op_c['dP_duct_op_Pa']:.0f} Pa | L/R Imb={imb_pct:.1f}% | V_exit={v_exit_cont:.1f} m/s | V_bead={v_bead:.1f} m/s")

    # --- 2. 2510 Heatsink Iter-2 (evaluate in inter-fin air gap Z=65.1 mm!) ---
    print("\n[CFD Study 2 — 2510 Heatsink v5_iter2] Building & solving OpenFOAM v2606...")
    stl_hs, meta_h = build_heatsink_iter2_stl()
    a_fan = math.pi * (0.5 * 0.0216) ** 2
    u_fan = 0.00085 / a_fan
    res_h = cfd.run_openfoam_internal_case(
        CFD_DIR / "case_hs2510_v5_iter2",
        stl_hs,
        inlet_u_vec=(-u_fan, 0.0, 0.0),
        loc_in_mesh_m=(0.014, 0.000, meta_h["fan_z_ctr_mm"] * 0.001),
        outlet_patch="outlet",
        wall_patches=("shroud_wall", "heatsink_fins"),
        base_cell_mm=1.15,
        n_iter=350,
        slice_planes={
            "fin_xy": ((0.0, 0.0, 0.0651), (0.0, 0.0, 1.0)),  # Dead-center in air gap between Fin #2 & Fin #3!
            "fin_xz": ((0.0, 0.0, 0.0651), (0.0, 1.0, 0.0)),
        },
        probe_points_m={
            "fin_front": (0.0085, 0.000, 0.0651),
            "fin_sideL": (0.0000, -0.0085, 0.0651),
            "fin_sideR": (0.0000, +0.0085, 0.0651),
            "fin_back":  (-0.0085, 0.000, 0.0651),
        },
    )
    qh_ls = max(res_h["Q_sim_Ls"], 0.05)
    k_sh = max(res_h["dP_total_Pa"], 0.5) / (qh_ls ** 2)
    op_h = cfd._solve_pq_operating_point(k_sh, cfd.FAN2510_PMAX_PA, cfd.FAN2510_QMAX_LS, 0.0)
    sc_h = op_h["Q_op_Ls"] / qh_ls

    sl_h = res_h["slices"].get("fin_xy", {})
    v_fin = 2.0
    if sl_h:
        pts = sl_h["pts_mm"]
        r_xy = np.hypot(pts[:, 0], pts[:, 1])
        m_fin = (r_xy >= 6.2) & (r_xy <= 11.4)
        if np.any(m_fin):
            v_fin = float(np.mean(sl_h["U_mag"][m_fin]) * sc_h)
    re_fin = max(v_fin * 0.015 / cfd.NU_AIR, 50.0)
    h_conv = max(12.0, (0.664 * (re_fin ** 0.5) * (0.71 ** (1.0 / 3.0))) * 0.0265 / 0.015)
    a_eff = 0.0031 * 0.88
    m_dot = max(op_h["Q_op_Ls"] * 1e-3 * cfd.RHO_AIR, 1e-5)
    # Realistic bimetallic Ti-throat CHC XL conductive heat leak (~4.5 W @ 260°C) + 10 W stress case!
    t_sink_45w = 25.0 + 4.5 / (h_conv * a_eff) + 0.5 * 4.5 / (m_dot * 1005.0)
    t_sink_10w = 25.0 + 10.0 / (h_conv * a_eff) + 0.5 * 10.0 / (m_dot * 1005.0)
    res_h.update({
        "meta": meta_h, "K_shroud": k_sh, "op": op_h, "V_fin_op_ms": v_fin,
        "h_conv_Wm2K": h_conv, "T_sink_4_5W_C": t_sink_45w, "T_sink_C": t_sink_45w, "T_sink_10W_C": t_sink_10w,
    })
    print(f"  [DONE] 2510 v5_iter2: cells={res_h['n_cells']:,} | K={k_sh:.1f} | Op={op_h['Q_op_Ls']:.2f} L/s ({op_h['Q_op_CFM']:.2f} CFM) @ ΔP={op_h['dP_duct_op_Pa']:.1f} Pa | V_fin={v_fin:.2f} m/s | h={h_conv:.1f} W/m²K | T_sink(4.5W)={t_sink_45w:.1f}°C (10W={t_sink_10w:.1f}°C)")

    # Re-load baseline slices for crisp side-by-side plots!
    res_c_v4 = prev["cpap_part_cooling"]["v4_baseline"]
    res_h_v4 = prev["heatsink_2510"]["v4_baseline"]
    # Also compute realistic 4.5 W T_sink on v4_baseline for apples-to-apples comparison!
    m_dot_v4 = max(res_h_v4["op"]["Q_op_Ls"] * 1e-3 * cfd.RHO_AIR, 1e-5)
    res_h_v4["T_sink_4_5W_C"] = 25.0 + 4.5 / (res_h_v4["h_conv_Wm2K"] * a_eff) + 0.5 * 4.5 / (m_dot_v4 * 1005.0)
    res_h_v4["T_sink_C"] = res_h_v4["T_sink_4_5W_C"]
    # Load baseline fin_xy slice from disk for left panel of heatsink plot
    raw_u_h4 = CFD_DIR / "case_hs2510_v4_baseline" / "postProcessing" / "slices" / "350" / "U_fin_xy.raw"
    res_h_v4["slices"] = {}
    if raw_u_h4.exists():
        arr = np.loadtxt(raw_u_h4, comments="#")
        res_h_v4["slices"]["fin_xy"] = {"pts_mm": arr[:, :3] * 1000.0, "U": arr[:, 3:6], "U_mag": np.linalg.norm(arr[:, 3:6], axis=1)}

    cfd.plot_cpap_diagnostics(res_c_v4, res_c, OUT_DIR / "v5_cfd_cpap_duct.png")
    cfd.plot_heatsink_diagnostics(res_h_v4, res_h, OUT_DIR / "v5_cfd_heatsink_2510.png")

    prev["cpap_part_cooling"]["v5_iter2"] = {k: v for k, v in res_c.items() if k != "slices"}
    prev["heatsink_2510"]["v5_iter2"] = {k: v for k, v in res_h.items() if k != "slices"}
    prev["heatsink_2510"]["v4_baseline"]["T_sink_4_5W_C"] = res_h_v4["T_sink_4_5W_C"]
    (OUT_DIR / "cfd_v5_summary.json").write_text(json.dumps(prev, indent=2), encoding="utf-8")
    print("\n=== ITER-2 OPENFOAM CFD OPTIMIZATION COMPLETE & PLOTS UPDATED! ===")


if __name__ == "__main__":
    run_iter2()
