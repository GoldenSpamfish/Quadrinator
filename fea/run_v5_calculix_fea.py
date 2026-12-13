"""Quadrinator Rev 5.0 — Multi-Part Tier-2 CalculiX 2.21 C3D10 Static & Modal FEA Verification Suite.

Runs real quadratic 10-node tetrahedral (`C3D10`) CalculiX 2.21 + Gmsh 4.12 FEA inside `ag-env-tier2:latest`
across ALL 5 primary structural components of the Rev 5.0 machine:
  1. `02_scs_ztruss_beam.sc`       (0.080" 5052-H32 Al 32 mm deep Z-truss — +330% I_z vs Rev 4.0!)
  2. `01_toolhead_saddle_pacf.sc`  (Orthotropic PPA-CF dual-web saddle + CFD open-flow 2510 shroud)
  3. `01_crossing_lower_pacf.sc`   (Orthotropic PPA-CF interlocking lower crossing + Ø14.6 hollow CPAP plenum)
  4. `01_lgantry_box_q1.sc`        (Orthotropic PAHT-CF 94 mm aerospace diamond-truss L-gantry torsion box)
  5. `01_frame_tower_q1.sc`        (Orthotropic ASA 5-bay aerospace diamond-truss H2D corner tower)
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any, Dict

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))

from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402
from solvers.calculix_fea import run_calculix_fea  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
PARTS_DIR = PROJ_ROOT / "cad" / "parts"
FEA_OUT = PROJ_ROOT / "fea" / "v5_results"
CACHE_DIR = PROJ_ROOT / ".stl_cache_v5"

MAT_AL_5052 = {
    "id": "al_5052_h32",
    "name": "Aluminum 5052-H32 (SendCutSend 0.080 in)",
    "E_xy_MPa": 70300.0,
    "E_z_MPa": 70300.0,
    "nu": 0.33,
    "density_kg_m3": 2680.0,
    "yield_MPa": 193.0,
    "interlayer_yield_MPa": 193.0,
}

MAT_PPA_CF = {
    "id": "ppa_cf_fdm",
    "name": "Bambu PPA-CF FDM (Orthotropic)",
    "E_xy_MPa": 5500.0,
    "E_z_MPa": 3200.0,
    "nu": 0.35,
    "density_kg_m3": 1220.0,
    "yield_MPa": 75.0,
    "interlayer_yield_MPa": 42.0,
}

MAT_PAHT_CF = {
    "id": "paht_cf_fdm",
    "name": "Bambu PAHT-CF FDM (Orthotropic)",
    "E_xy_MPa": 4200.0,
    "E_z_MPa": 2400.0,
    "nu": 0.36,
    "density_kg_m3": 1150.0,
    "yield_MPa": 65.0,
    "interlayer_yield_MPa": 36.0,
}

MAT_ASA = {
    "id": "asa_fdm",
    "name": "Bambu ASA FDM (Orthotropic)",
    "E_xy_MPa": 2100.0,
    "E_z_MPa": 1550.0,
    "nu": 0.38,
    "density_kg_m3": 1050.0,
    "yield_MPa": 42.0,
    "interlayer_yield_MPa": 26.0,
}


def _pack(r: Dict[str, Any]) -> Dict[str, Any]:
    keys = (
        "element_type", "n_elements", "n_nodes", "u_max_mm",
        "vm_p99_MPa", "vm_max_MPa", "safety_factor_p99",
        "safety_factor_z_peel", "first_mode_hz", "modes", "plot_path",
    )
    return {k: r[k] for k in keys if k in r}


def run_all_v5_fea() -> None:
    FEA_OUT.mkdir(parents=True, exist_ok=True)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    # ------------------------------------------------------------------
    # 1. Rev 5.0 0.080" 5052 Al 32 mm Deep Z-Truss Cantilever
    # ------------------------------------------------------------------
    m_zt = load_cached_sc_meshes(PARTS_DIR / "02_scs_ztruss_beam.sc", ["SCS_ZTruss_Beam"], CACHE_DIR)["SCS_ZTruss_Beam"]
    bmin, bmax = m_zt.bounds
    print(f"[FEA 1/5] SCS_ZTruss_Beam: WT={m_zt.is_watertight}, bounds={bmin.round(1)}..{bmax.round(1)}")
    r_zt = run_calculix_fea(
        m_zt, FEA_OUT / "01_ztruss_5052",
        name="Rev 5.0 SCS Z-Truss (0.080\" 5052 Al, 32 mm Web)",
        material=MAT_AL_5052,
        # Clamped along the 3x M4 Root Bracket + PA-CF Root Shear Plug overlap zone (Y >= 166 mm!)
        fixed_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, 166.0, bmin[2] - 1], "max_mm": [bmax[0] + 1, bmax[1] + 1, bmax[2] + 1]}],
        load_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, bmin[1] - 1, 100.5], "max_mm": [bmax[0] + 1, bmin[1] + 40.0, bmax[2] + 1], "force_N": [15.0, 0.0, -5.0]}],
        mesh_size_mm=3.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.10, min_first_mode_hz=140.0,
    )
    u_zt = max(float(r_zt["u_max_mm"]), 1e-6)
    k_zt_3d = (math.hypot(15.0, 5.0) / u_zt) * 1000.0
    k_rail = 3.0 * 205e9 * (0.0065 * (0.009 ** 3) / 12.0) / (0.165 ** 3)
    k_comp = k_zt_3d + 1.25 * k_rail
    m_eff_worst = 0.095 + 0.236 * (0.068 + 0.070)
    f1_sys = (1.0 / (2.0 * math.pi)) * math.sqrt(k_comp / m_eff_worst)
    u_comp = (15.0 / k_comp) * 1000.0
    summary["ztruss_5052"] = _pack(r_zt)
    summary["ztruss_composite"] = {
        "k_ztruss_3d_N_mm": round(k_zt_3d / 1000.0, 1),
        "k_composite_N_mm": round(k_comp / 1000.0, 1),
        "u_tip_15N_mm": round(u_comp, 4),
        "f1_loaded_worst_hz": round(f1_sys, 1),
    }
    print(f"  -> Z-Truss bare u={r_zt['u_max_mm']:.4f} mm, f1={r_zt['first_mode_hz']:.1f} Hz, SF={r_zt['safety_factor_p99']:.2f}x | "
          f"Composite: k={k_comp/1000:.1f} N/mm, u@15N={u_comp:.4f} mm, f1_sys={f1_sys:.1f} Hz")

    # ------------------------------------------------------------------
    # 2. Rev 5.0 Orthotropic PPA-CF Dual-Web Toolhead Saddle
    # ------------------------------------------------------------------
    m_sad = load_cached_sc_meshes(PARTS_DIR / "01_toolhead_saddle_pacf.sc", ["TH_PACF_Saddle"], CACHE_DIR)["TH_PACF_Saddle"]
    print(f"\n[FEA 2/5] TH_PACF_Saddle: WT={m_sad.is_watertight}, bounds={m_sad.bounds[0].round(1)}..{m_sad.bounds[1].round(1)}")
    r_sad = run_calculix_fea(
        m_sad, FEA_OUT / "02_saddle_ppacf",
        name="Rev 5.0 Toolhead Saddle (Orthotropic PPA-CF + Open-Flow Shroud)",
        material=MAT_PPA_CF,
        fixed_regions=[{"kind": "plane", "axis": "z", "side": "max", "tol_mm": 6.0}],
        load_regions=[{"kind": "box", "min_mm": [-14.0, -13.0, 76.5], "max_mm": [16.5, 13.0, 82.5], "force_N": [10.0, 0.0, 20.0]}],
        mesh_size_mm=2.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.08, min_first_mode_hz=150.0,
    )
    summary["saddle_ppacf"] = _pack(r_sad)
    print(f"  -> Saddle u={r_sad['u_max_mm']:.4f} mm, f1={r_sad['first_mode_hz']:.1f} Hz, SF={r_sad['safety_factor_p99']:.2f}x")

    # ------------------------------------------------------------------
    # 3. Rev 5.0 Aerospace Diamond-Truss PAHT-CF L-Gantry (94 mm tall!)
    # ------------------------------------------------------------------
    m_lg = load_cached_sc_meshes(PARTS_DIR / "01_lgantry_box_q1.sc", ["Q1_LGantry_Box"], CACHE_DIR)["Q1_LGantry_Box"]
    print(f"\n[FEA 3/5] Q1_LGantry_Box: WT={m_lg.is_watertight}, bounds={m_lg.bounds[0].round(1)}..{m_lg.bounds[1].round(1)}")
    r_lg = run_calculix_fea(
        m_lg, FEA_OUT / "04_lgantry_pahtcf",
        name="Rev 5.0 94 mm Diamond-Truss L-Gantry (Orthotropic PAHT-CF)",
        material=MAT_PAHT_CF,
        # Fixed at N/E MGN12H Z-carriages & 45° NE corner compliance mount + dual POM leadscrew bosses
        fixed_regions=[
            {"kind": "box", "min_mm": [0.0, 224.0, 100.0], "max_mm": [30.0, 230.0, 138.0]},
            {"kind": "box", "min_mm": [224.0, 0.0, 100.0], "max_mm": [230.0, 30.0, 138.0]},
            {"kind": "box", "min_mm": [210.0, 210.0, 95.0], "max_mm": [230.0, 230.0, 145.0]},
        ],
        # 80 N GT2 belt tension + 35 N 50k mm/s² XY inertial reaction at midpoint of North & East rails!
        load_regions=[
            {"kind": "box", "min_mm": [10.0, 198.0, 140.0], "max_mm": [32.0, 220.0, 166.0], "force_N": [80.0, -20.0, 0.0]},
            {"kind": "box", "min_mm": [198.0, 10.0, 72.0], "max_mm": [220.0, 32.0, 98.0], "force_N": [-20.0, 80.0, 0.0]},
        ],
        mesh_size_mm=6.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.10, min_first_mode_hz=120.0,
    )
    summary["lgantry_pahtcf"] = _pack(r_lg)
    print(f"  -> L-Gantry u={r_lg['u_max_mm']:.4f} mm, f1={r_lg['first_mode_hz']:.1f} Hz, SF={r_lg['safety_factor_p99']:.2f}x")

    # ------------------------------------------------------------------
    # 4. Rev 5.0 Aerospace Diamond-Truss ASA H2D Corner Tower (315 mm!)
    # ------------------------------------------------------------------
    m_tw = load_cached_sc_meshes(PARTS_DIR / "01_frame_tower_q1.sc", ["Q1_Corner_Tower"], CACHE_DIR)["Q1_Corner_Tower"]
    print(f"\n[FEA 4/5] Q1_Corner_Tower: WT={m_tw.is_watertight}, bounds={m_tw.bounds[0].round(1)}..{m_tw.bounds[1].round(1)}")
    r_tw = run_calculix_fea(
        m_tw, FEA_OUT / "05_tower_asa",
        name="Rev 5.0 315 mm Diamond-Truss H2D Tower (Orthotropic ASA)",
        material=MAT_ASA,
        # Base mounting plane (Z=-5..5) + top seam tie-plates joined to Q2/Q4 (X <= 25 & Y <= 25 @ top!)
        fixed_regions=[
            {"kind": "plane", "axis": "z", "side": "min", "tol_mm": 6.0},
            {"kind": "box", "min_mm": [-1.0, 238.0, 288.0], "max_mm": [32.0, 258.0, 312.0]},
            {"kind": "box", "min_mm": [238.0, -1.0, 288.0], "max_mm": [258.0, 32.0, 312.0]},
        ],
        # Peak 50k mm/s² XY inertial reaction (40 N) transferred into NE corner & mid-wall Z-rails @ Z=100..150!
        load_regions=[
            {"kind": "box", "min_mm": [220.0, 220.0, 100.0], "max_mm": [258.0, 258.0, 150.0], "force_N": [-28.0, -28.0, -20.0]},
        ],
        mesh_size_mm=7.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.12, min_first_mode_hz=100.0,
    )
    summary["tower_asa"] = _pack(r_tw)
    print(f"  -> Tower u={r_tw['u_max_mm']:.4f} mm, f1={r_tw['first_mode_hz']:.1f} Hz, SF={r_tw['safety_factor_p99']:.2f}x")

    # ------------------------------------------------------------------
    # 5. Rev 5.0 Orthotropic PPA-CF Interlocking Lower Crossing
    # ------------------------------------------------------------------
    m_cr = load_cached_sc_meshes(PARTS_DIR / "01_crossing_lower_pacf.sc", ["Crossing_Lower_Deck"], CACHE_DIR)["Crossing_Lower_Deck"]
    cmin, cmax = m_cr.bounds
    print(f"\n[FEA 5/5] Crossing_Lower_Deck: WT={m_cr.is_watertight}, bounds={cmin.round(1)}..{cmax.round(1)}")
    r_cr = run_calculix_fea(
        m_cr, FEA_OUT / "03_crossing_ppacf",
        name="Rev 5.0 Interlocking Lower Crossing (Orthotropic PPA-CF)",
        material=MAT_PPA_CF,
        # Bolted to Lower MGN9C carriage centered at (51, 51, Z=114..119)
        fixed_regions=[{"kind": "box", "min_mm": [38.0, 38.0, 113.5], "max_mm": [64.0, 64.0, 119.5]}],
        # Toolhead saddle reaction at (23..33, 23..33, Z=113.5..119.5)
        load_regions=[{"kind": "box", "min_mm": [18.0, 18.0, 113.5], "max_mm": [36.0, 36.0, 119.5], "force_N": [15.0, 15.0, 20.0]}],
        mesh_size_mm=2.8, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.06, min_first_mode_hz=180.0,
    )
    summary["crossing_ppacf"] = _pack(r_cr)
    print(f"  -> Crossing u={r_cr['u_max_mm']:.4f} mm, f1={r_cr['first_mode_hz']:.1f} Hz, SF={r_cr['safety_factor_p99']:.2f}x")

    (FEA_OUT / "v5_fea_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\n=== ALL 5 REV 5.0 CALCULIX C3D10 FEA CASES COMPLETE -> {FEA_OUT / 'v5_fea_summary.json'} ===")


if __name__ == "__main__":
    run_all_v5_fea()
