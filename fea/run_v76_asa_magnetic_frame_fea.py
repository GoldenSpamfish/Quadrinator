"""Quadrinator Rev 7.6 — CalculiX C3D10 Modal & Static FEA for All-ASA Frame Towers + ASA Magnetic Quick-Detach Roof Hat!

Evaluates the exact real-world structural performance of switching Frame Towers & Diagonal Pyramidal Vault Roof Hat
from PET-CF (`E=5.0 GPa`) to Engineering ASA (`E=2.40 GPa`, `rho=1.07 g/cm³`, zero annealing, self-threading M3)
with realistic 8-Dowel (`Ø6x14` DIN 6325 hardened steel) shear-pin coupling ONLY (leaving the 8 press-in `Ø10x3`
N52 magnet pads un-tied in horizontal shear for honest, conservative structural modeling!):
  1. `v76_ASA_MagRoof_3PC_DoorOpen`: Everyday Hinged-Door / Prototyping Mode (3 bolted 4.5 mm PC panels + ASA Mag Roof Hat)
  2. `v76_ASA_MagRoof_4PC_Benchy`:   Speed-Benchy Monocoque Mode (4 bolted 4.5 mm PC panels + ASA Mag Roof Hat)
"""
from __future__ import annotations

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
import run_v73_frame_fea as f73  # noqa: E402
from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402

OUT_ROOT = c.PROJ_ROOT / "fea" / "v76_asa_magnetic_frame"
TWINS_V75 = c.PROJ_ROOT / "fea" / "v75_diag_spider_test" / "_prod_cutout_twins"
CACHE_V76 = OUT_ROOT / "_cache"

MAT_ASA = {"name": "ASA_ENG", "E_MPa": 2400.0, "nu": 0.38, "rho_kg_m3": 1070.0, "yield_MPa": 40.0}
MAT_AL_5052 = f73.MAT_AL_5052


def _load_mesh(sc_path: Path, body_hint: str, max_edge: float = 18.0) -> trimesh.Trimesh:
    CACHE_V76.mkdir(parents=True, exist_ok=True)
    from antigravity_cad import sc_client as sc
    ev = sc.eval_design(sc_path)
    bnames = [b["name"] for b in ev["bodies"]]
    chosen = body_hint if body_hint in bnames else bnames[0]
    m_dict = load_cached_sc_meshes(sc_path, [chosen], CACHE_V76, chord=0.5)
    mesh = m_dict[chosen]
    v, f = trimesh.remesh.subdivide_to_size(mesh.vertices, mesh.faces, max_edge=max_edge)
    return trimesh.Trimesh(vertices=v, faces=f, process=True)


def run_v76_case(tag: str, n_pc_panels: int, base_twins: Dict[str, trimesh.Trimesh]) -> Dict[str, Any]:
    m_tow = base_twins["tower"]
    m_arm = base_twins["arm_v75"]
    m_mid = base_twins["mid_v75"]
    m_hub = base_twins["hub_v75"]
    m_ang = base_twins["al_angle"]
    m_pc = base_twins["pc45"]

    parts: List[Dict[str, Any]] = []
    fixed_regions: List[Dict[str, Any]] = []
    bolted_joints: List[Dict[str, Any]] = []
    load_regions: List[Dict[str, Any]] = []
    lumped_masses: List[Dict[str, Any]] = []

    for q in range(4):
        deg = 90.0 * q
        pname = f"Tower_Q{q+1}"
        parts.append({"name": pname, "mesh": f73._rot_z_mesh(m_tow, deg), "material": MAT_ASA, "mesh_size_mm": 24.0})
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
        for zi, zs in enumerate([112.5, 162.5, 212.5, 312.5, 374.0]):
            bolted_joints.append({
                "name": f"Seam_{s_idx}_{zi}", "master_part": pa, "slave_part": pb,
                "master_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 13.0, "half_len_mm": 2.5},
                "slave_sel": {"kind": "cylinder", "axis": ax, "center_mm": [cx, cy, zs], "radius_mm": 11.0, "half_len_mm": 2.5},
                "pos_tol_mm": 2.5,
            })

    # ASA Diagonal Vault Magnetic Roof Hat: 16 permanent M4 hub ties + ONLY 8 Ø6 steel shear-dowel ties at Z=385!
    parts.append({"name": "Crown_Hub", "mesh": m_hub, "material": MAT_ASA, "mesh_size_mm": 20.0})
    s2 = 1.0 / math.sqrt(2.0)
    for q in range(4):
        deg = 90.0 * q
        aname = f"Crown_Arm_Q{q+1}"
        parts.append({"name": aname, "mesh": f73._rot_z_mesh(m_arm, deg), "material": MAT_ASA, "mesh_size_mm": 22.0})
        # ONLY the Ø6 hardened steel shear dowel pin @ (257.5, 236.0) is tied in shear (magnet pad (236, 257.5) untied conservatively!)
        rx, ry = f73._rot_xy(257.5, 236.0, deg)
        bolted_joints.append({
            "name": f"CrownDowel_Q{q+1}", "master_part": f"Tower_Q{q+1}", "slave_part": aname,
            "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
            "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
            "pos_tol_mm": 2.5,
        })
        for bi, rv in enumerate([70.0, 94.0]):
            rx, ry = f73._rot_xy(rv * s2, rv * s2, deg)
            bolted_joints.append({
                "name": f"CrownHub_Q{q+1}_{bi}", "master_part": aname, "slave_part": "Crown_Hub",
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.0], "radius_mm": 12.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.05], "radius_mm": 10.5, "half_len_mm": 2.0},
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
        parts.append({"name": mname, "mesh": f73._rot_z_mesh(m_mid, deg), "material": MAT_ASA, "mesh_size_mm": 22.0})
        # ONLY the Ø6 hardened steel shear dowel pin @ (-58.0, 255.5) on left foot is tied in shear!
        rx, ry = f73._rot_xy(-58.0, 255.5, deg)
        bolted_joints.append({
            "name": f"{mname}_DowelL", "master_part": t_l, "slave_part": mname,
            "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.0], "radius_mm": 11.0, "half_len_mm": 2.0},
            "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 385.05], "radius_mm": 9.5, "half_len_mm": 2.0},
            "pos_tol_mm": 2.5,
        })
        for bi, rv in enumerate([70.0, 94.0]):
            rx, ry = f73._rot_xy(0.0, rv, deg)
            bolted_joints.append({
                "name": f"{mname}_Hub_{bi}", "master_part": mname, "slave_part": "Crown_Hub",
                "master_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.0], "radius_mm": 12.0, "half_len_mm": 2.0},
                "slave_sel": {"kind": "cylinder", "axis": "z", "center_mm": [rx, ry, 496.05], "radius_mm": 10.5, "half_len_mm": 2.0},
                "pos_tol_mm": 2.5,
            })
        rname = f"AlAngle_{slbl_s}"
        parts.append({"name": rname, "mesh": f73._rot_z_mesh(m_ang, deg), "material": MAT_AL_5052, "mesh_size_mm": 20.0})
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

    for slbl_s, deg, ax, t_r, t_l in side_specs[:n_pc_panels]:
        pname = f"Panel_{slbl_s}"
        parts.append({"name": pname, "mesh": f73._rot_z_mesh(m_pc, deg), "material": r73.MAT_PC, "mesh_size_mm": 24.0})
        right_pts = [
            (12.0, 102.0), (12.0, 152.0), (12.0, 304.0), (12.0, 354.0),
            (238.0, 86.0), (238.0, 146.0), (238.0, 274.0), (238.0, 354.0),
        ]
        left_pts = [(-u, z) for (u, z) in right_pts]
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

    out_dir = OUT_ROOT / tag
    print(f"[REV 7.6 ASA+MAG FEA] Running `{tag}` (pc={n_pc_panels}, parts={len(parts)}, joints={len(bolted_joints)})...", flush=True)
    res = r73.run_multibody_fea(tag, parts, fixed_regions, bolted_joints, load_regions, lumped_masses, out_dir, element_order=2, n_modes=4, timeout=480)
    k_frame = 30.0 / max(res["ux_load_mean_mm"], 1e-6)
    res["k_frame_N_mm"] = round(k_frame, 1)
    eq = res["equilibrium"]
    t_max = max(res["parts"][f"Tower_Q{q}"]["ux_max_mm"] for q in range(1, 5))
    print(f"  => {tag}: ux_top={res['ux_load_mean_mm']*1000:.1f} um (tow_max={t_max*1000:.1f} um), k={k_frame:.1f} N/mm, "
          f"LOADED f1={res['first_mode_hz']} Hz | F_err={eq['force_err_pct']}% M_err={eq['moment_err_pct']}%", flush=True)
    return {
        "f1_hz": res["first_mode_hz"],
        "ux_top_um": round(res["ux_load_mean_mm"] * 1000.0, 2),
        "tow_max_um": round(t_max * 1000.0, 2),
        "k_n_mm": round(k_frame, 1),
        "n_nodes": res["n_nodes"],
        "n_elements": res["n_elements"],
        "f_err_pct": eq["force_err_pct"],
        "m_err_pct": eq["moment_err_pct"],
    }


def main() -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    base_twins = f73._build_fea_structural_meshes()
    base_twins["arm_v75"] = _load_mesh(TWINS_V75 / "fea_prod_cutout_arm.sc", "Arm_Body", 18.0)
    base_twins["mid_v75"] = _load_mesh(TWINS_V75 / "fea_prod_cutout_mid.sc", "Mid_Body", 18.0)
    base_twins["hub_v75"] = _load_mesh(TWINS_V75 / "fea_prod_cutout_hub.sc", "Hub_Body", 18.0)

    r3 = run_v76_case("v76_ASA_MagRoof_3PC_DoorOpen", 3, base_twins)
    r4 = run_v76_case("v76_ASA_MagRoof_4PC_Benchy",   4, base_twins)

    summary = {
        "provenance": "Rev 7.6 All-ASA Frame Towers + ASA Diagonal Vault Magnetic Roof Hat (8x Ø6 steel dowel shear ties ONLY; magnet pads untied conservatively), CalculiX C3D10, 8.0 kg moving mass, 30 N sway",
        "asa_mag_3pc_door_open": r3,
        "asa_mag_4pc_benchy": r4,
        "reference_petcf_bolted_v75": {"3pc_hz": 65.90, "3pc_um": 10.3, "4pc_hz": 78.51, "4pc_um": 5.4},
        "reference_asa_unbraced_v72": {"f1_hz": 23.80, "ux_um": 55.4},
    }
    (OUT_ROOT / "v76_asa_magnetic_fea.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    # Dark VeriMent comparison chart
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.0), dpi=160)
    fig.patch.set_facecolor("#121212")
    labels = [
        "Rev 7.2\nOpen-Top\nASA",
        "Rev 7.6\nAll-ASA + Mag Roof\n(Hinged Door Open)",
        "Rev 7.6\nAll-ASA + Mag Roof\n(4-PC Benchy)",
        "Rev 7.5 Ref\nPET-CF Bolted\n(4-PC Benchy)",
    ]
    f1s = [23.80, r3["f1_hz"], r4["f1_hz"], 78.51]
    ums = [55.4, r3["ux_top_um"], r4["ux_top_um"], 5.4]
    cols = ["#52525b", "#f26c1d", "#d95a11", "#3b82f6"]
    for ax, vals, title, ylabel, fmt in [
        (ax1, f1s, "Loaded Whole-Frame Sway Eigenfrequency f1 (Hz)", "f1 (Hz)  [Higher = Stiffer]", "{:.1f} Hz"),
        (ax2, ums, "Top-Rim Deflection Under 30 N Sway (um)", "Deflection (um)  [Lower = Stiffer]", "{:.1f} um"),
    ]:
        ax.set_facecolor("#1a1a1a")
        bars = ax.bar(range(4), vals, color=cols, width=0.58, edgecolor="#333333", linewidth=1.0)
        ax.set_xticks(range(4))
        ax.set_xticklabels(labels, color="#e4e4e7", fontsize=8.5)
        ax.set_title(title, color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
        ax.set_ylabel(ylabel, color="#d4d4d8", fontsize=9)
        ax.tick_params(colors="#a1a1aa", labelsize=8.5)
        ax.grid(axis="y", color="#2a2a2e", linestyle="--", linewidth=0.7)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color("#3f3f46")
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2.0, v + max(vals) * 0.025, fmt.format(v),
                    ha="center", va="bottom", color="#f4f4f5", fontsize=9, fontweight="bold")
    fig.suptitle("Quadrinator Rev v0.7.6 — All-ASA Towers + Magnetic Quick-Detach Roof Hat (CalculiX C3D10)",
                 color="#f4f4f5", fontsize=11.5, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(OUT_ROOT / "fea_v76_asa_magnetic_comparison.png", dpi=160, facecolor="#121212")
    plt.close(fig)
    print("DONE:", json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
