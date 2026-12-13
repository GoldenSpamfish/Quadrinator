"""Quadrinator Rev 5.1 — Tier-2 CalculiX 2.21 C3D10 Static & Modal FEA Suite (Tapered Z-Truss, Monolithic Toolhead & 23 mm Warren-Truss L-Gantry).

Verifies all major Rev 5.1 structural upgrades with quadratic 10-node tetrahedral (`C3D10`) CalculiX FEA:
  1. `02_scs_ztruss_beam.sc`      — Rev 5.1 Linearly Tapered Z-Truss (32 -> 18 mm web, 13.8 -> 8.5 mm flange)
  2. `01_crossing_lower_pacf.sc`  — Rev 5.1 Monolithic Subtractively-Carved `PPA-CF` Toolhead Billet
  3. `01_lgantry_box_q1.sc`       — Rev 5.1 23 mm (+28%) Aerospace Warren-Truss PAHT-CF L-Gantry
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
FEA_OUT = PROJ_ROOT / "fea" / "v51_results"
CACHE_DIR = PROJ_ROOT / ".stl_cache_v51"

MAT_AL_5052 = {
    "id": "al_5052_h32", "name": "Aluminum 5052-H32 (SendCutSend 0.080 in)",
    "E_xy_MPa": 70300.0, "E_z_MPa": 70300.0, "nu": 0.33, "density_kg_m3": 2680.0,
    "yield_MPa": 193.0, "interlayer_yield_MPa": 193.0,
}
MAT_PPA_CF = {
    "id": "ppa_cf_fdm", "name": "Bambu PPA-CF FDM (Orthotropic)",
    "E_xy_MPa": 5500.0, "E_z_MPa": 3200.0, "nu": 0.35, "density_kg_m3": 1220.0,
    "yield_MPa": 75.0, "interlayer_yield_MPa": 42.0,
}
MAT_PAHT_CF = {
    "id": "paht_cf_fdm", "name": "Bambu PAHT-CF FDM (Orthotropic)",
    "E_xy_MPa": 4200.0, "E_z_MPa": 2400.0, "nu": 0.36, "density_kg_m3": 1150.0,
    "yield_MPa": 65.0, "interlayer_yield_MPa": 36.0,
}


def _pack(r: Dict[str, Any]) -> Dict[str, Any]:
    keys = ("element_type", "n_elements", "n_nodes", "u_max_mm", "vm_p99_MPa", "vm_max_MPa",
            "safety_factor_p99", "safety_factor_z_peel", "first_mode_hz", "modes", "plot_path")
    return {k: r[k] for k in keys if k in r}


def main() -> None:
    FEA_OUT.mkdir(parents=True, exist_ok=True)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    # 1. Rev 5.1 Tapered 0.080" 5052 Al Z-Truss Cantilever (32 -> 18 mm web!)
    m_zt = load_cached_sc_meshes(PARTS_DIR / "02_scs_ztruss_beam.sc", ["SCS_ZTruss_Beam"], CACHE_DIR)["SCS_ZTruss_Beam"]
    bmin, bmax = m_zt.bounds
    zt_mass_g = float(m_zt.volume) * 0.00268
    print(f"[FEA 1/3] Rev 5.1 Tapered SCS_ZTruss_Beam: mass={zt_mass_g:.1f} g, WT={m_zt.is_watertight}", flush=True)
    r_zt = run_calculix_fea(
        m_zt, FEA_OUT / "01_tapered_ztruss_5052",
        name="Rev 5.1 Tapered SCS Z-Truss (32->18 mm Web, 0.080 in 5052 Al)",
        material=MAT_AL_5052,
        fixed_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, 166.0, bmin[2] - 1], "max_mm": [bmax[0] + 1, bmax[1] + 1, bmax[2] + 1]}],
        load_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, bmin[1] - 1, 100.5], "max_mm": [bmax[0] + 1, bmin[1] + 40.0, bmax[2] + 1], "force_N": [15.0, 0.0, -5.0]}],
        mesh_size_mm=3.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.10, min_first_mode_hz=140.0,
    )
    u_zt = max(float(r_zt["u_max_mm"]), 1e-6)
    k_zt_3d = (math.hypot(15.0, 5.0) / u_zt) * 1000.0
    k_rail = 3.0 * 205e9 * (0.0065 * (0.009 ** 3) / 12.0) / (0.165 ** 3)
    k_comp = k_zt_3d + 1.25 * k_rail
    m_eff_worst = 0.095 + 0.210 * (zt_mass_g * 0.001 + 0.070)  # Lower effective tip mass from tapered web!
    f1_sys = (1.0 / (2.0 * math.pi)) * math.sqrt(k_comp / m_eff_worst)
    summary["tapered_ztruss_5052"] = _pack(r_zt)
    summary["tapered_ztruss_5052"]["mass_g"] = round(zt_mass_g, 1)
    summary["tapered_ztruss_composite"] = {
        "k_ztruss_3d_N_mm": round(k_zt_3d / 1000.0, 1),
        "k_composite_N_mm": round(k_comp / 1000.0, 1),
        "u_tip_15N_mm": round((15.0 / k_comp) * 1000.0, 4),
        "f1_loaded_worst_hz": round(f1_sys, 1),
    }

    # 2. Rev 5.1 Monolithic Subtractively-Carved `PPA-CF` Toolhead Billet (`01_crossing_lower_pacf.sc`)
    m_mono = load_cached_sc_meshes(PARTS_DIR / "01_crossing_lower_pacf.sc", ["Crossing_Lower_Deck"], CACHE_DIR)["Crossing_Lower_Deck"]
    bmin, bmax = m_mono.bounds
    mono_mass_g = float(m_mono.volume) * 0.00122
    print(f"[FEA 2/3] Rev 5.1 Monolithic PPA-CF Toolhead: mass={mono_mass_g:.1f} g, WT={m_mono.is_watertight}", flush=True)
    r_mono = run_calculix_fea(
        m_mono, FEA_OUT / "02_monolith_toolhead_pacf",
        name="Rev 5.1 Monolithic Subtractive PPA-CF Toolhead (5G + 15N)",
        material=MAT_PPA_CF,
        fixed_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, bmin[1] - 1, 113.5], "max_mm": [bmax[0] + 1, bmax[1] + 1, bmax[2] + 1]}],
        load_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, bmin[1] - 1, bmin[2] - 1], "max_mm": [bmax[0] + 1, bmax[1] + 1, bmin[2] + 24.0], "force_N": [-10.0, -10.0, -5.0]}],
        mesh_size_mm=3.2, element_order=2, n_modes=6,
        min_safety_factor=2.5, max_deflection_mm=0.10, min_first_mode_hz=180.0,
    )
    summary["monolith_toolhead_pacf"] = _pack(r_mono)
    summary["monolith_toolhead_pacf"]["mass_g"] = round(mono_mass_g, 1)

    # 3. Rev 5.1 23 mm (+28%) Aerospace Warren-Truss PAHT-CF L-Gantry (`01_lgantry_box_q1.sc`)
    m_lg = load_cached_sc_meshes(PARTS_DIR / "01_lgantry_box_q1.sc", ["Q1_LGantry_Box"], CACHE_DIR)["Q1_LGantry_Box"]
    bmin, bmax = m_lg.bounds
    lg_mass_g = float(m_lg.volume) * 0.00115
    print(f"[FEA 3/3] Rev 5.1 23 mm Warren-Truss L-Gantry: mass={lg_mass_g:.1f} g, WT={m_lg.is_watertight}", flush=True)
    r_lg = run_calculix_fea(
        m_lg, FEA_OUT / "03_warren_lgantry_pahtcf",
        name="Rev 5.1 23 mm Warren-Truss PAHT-CF L-Gantry (80 N Belt + Accel)",
        material=MAT_PAHT_CF,
        fixed_regions=[
            {"kind": "box", "min_mm": [0.0, 224.0, 100.0], "max_mm": [32.0, 234.0, 138.0]},
            {"kind": "box", "min_mm": [224.0, 0.0, 100.0], "max_mm": [234.0, 32.0, 138.0]},
            {"kind": "box", "min_mm": [216.0, 216.0, 92.0], "max_mm": [244.0, 244.0, 146.0]},
        ],
        load_regions=[{"kind": "box", "min_mm": [170.0, 182.0, 54.0], "max_mm": [218.0, 232.0, 64.0], "force_N": [-60.0, -25.0, -15.0]}],
        mesh_size_mm=7.5, element_order=2, n_modes=6,
        min_safety_factor=2.5, max_deflection_mm=0.15, min_first_mode_hz=120.0,
    )
    summary["warren_lgantry_pahtcf"] = _pack(r_lg)
    summary["warren_lgantry_pahtcf"]["mass_g"] = round(lg_mass_g, 1)

    (FEA_OUT / "fea_v51_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== REV 5.1 CALCULIX C3D10 FEA SUMMARY ===", flush=True)
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
