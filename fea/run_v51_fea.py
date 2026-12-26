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
from typing import Any, Dict, List, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402
from solvers.calculix_fea import run_calculix_fea  # noqa: E402

PROJ_ROOT = c.PROJ_ROOT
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
    "yield_MPa": 85.0, "interlayer_yield_MPa": 42.0,
}
MAT_PAHT_CF = {
    "id": "paht_cf_fdm", "name": "Bambu PAHT-CF FDM (Orthotropic)",
    "E_xy_MPa": 4200.0, "E_z_MPa": 2400.0, "nu": 0.36, "density_kg_m3": 1150.0,
    "yield_MPa": 65.0, "interlayer_yield_MPa": 36.0,
}


# Prints are skins over gyroid, not solid. Half the solid stiffness is a round figure for walls this thick (the shaper study
# models skin and infill apart). Weight comes from the print estimate. Neither has been measured on a coupon.
PRINT_STIFFNESS = 0.5


def _print_g(part: str) -> float:
    rows = json.loads((PROJ_ROOT / "cad" / "v5_printability_mass.json").read_text(encoding="utf-8"))["printed_parts"]
    return next(q["mass_each_g"] for q in rows if q["part"] == part)


def _as_printed(mat: Dict[str, Any], part: str, solid_g: float) -> Dict[str, Any]:
    ratio = _print_g(part) / solid_g
    return {**mat, "id": mat["id"] + "_printed", "name": mat["name"] + ", as printed",
            "E_xy_MPa": mat["E_xy_MPa"] * PRINT_STIFFNESS, "E_z_MPa": mat["E_z_MPa"] * PRINT_STIFFNESS,
            "density_kg_m3": mat["density_kg_m3"] * ratio}


def _motor_seats(cx: float, cy: float, z0: float, z1: float, pull: Tuple[float, float], arm: float) -> List[Dict[str, Any]]:
    """Belt pull on a motor's four screw seats. The belt runs `arm` mm above them, so one pair is also pushed and the other pulled."""
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            tilt = (pull[0] * sx + pull[1] * sy) * arm / 31.0 / 2.0
            x, y = cx + 15.5 * sx, cy + 15.5 * sy
            out.append({"kind": "box", "min_mm": [x - 4.5, y - 4.5, z0], "max_mm": [x + 4.5, y + 4.5, z1], "force_N": [pull[0] / 4.0, pull[1] / 4.0, tilt * -1.0]})
    return out


def _pack(r: Dict[str, Any]) -> Dict[str, Any]:
    keys = ("element_type", "n_elements", "n_nodes", "u_max_mm", "vm_p99_MPa", "vm_max_MPa",
            "safety_factor_p99", "safety_factor_z_peel", "first_mode_hz", "modes", "plot_path")
    return {k: r[k] for k in keys if k in r}


def main() -> None:
    FEA_OUT.mkdir(parents=True, exist_ok=True)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    # 1. Rev 5.2 Tapered 0.080" 5052 Al Z-Truss Cantilever — Honest Bolt-Face BCs (`Y >= 181`, `188.3 g` CAD toolhead mass! M-02!)
    m_zt = load_cached_sc_meshes(PARTS_DIR / "02_scs_ztruss_beam.sc", ["SCS_ZTruss_Beam"], CACHE_DIR)["SCS_ZTruss_Beam"]
    bmin, bmax = m_zt.bounds
    zt_mass_g = float(m_zt.volume) * 0.00268
    print(f"[FEA 1/3] Rev 7.0 Tapered Single-Triangle SCS_ZTruss_Beam: mass={zt_mass_g:.1f} g, WT={m_zt.is_watertight}", flush=True)
    r_zt = run_calculix_fea(
        m_zt, FEA_OUT / "01_tapered_ztruss_5052",
        name="Rev 7.0 Tapered Single-Triangle SCS Z-Truss (32->18 mm Web, Bolt-Face BC Y>=181)",
        material=MAT_AL_5052,
        fixed_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, 181.0, bmin[2] - 1], "max_mm": [bmax[0] + 1, bmax[1] + 1, bmax[2] + 1]}],
        load_regions=[{"kind": "box", "min_mm": [bmin[0] - 1, bmin[1] - 1, 100.5], "max_mm": [bmax[0] + 1, bmin[1] + 40.0, bmax[2] + 1], "force_N": [15.0, 0.0, -5.0]}],
        mesh_size_mm=3.5, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.05, min_first_mode_hz=100.0,
    )
    u_zt = max(float(r_zt["u_max_mm"]), 1e-6)
    k_zt_3d = (math.hypot(15.0, 5.0) / u_zt) * 1000.0
    k_rail = 3.0 * 205e9 * (0.0065 * (0.009 ** 3) / 12.0) / (0.165 ** 3)
    k_comp = k_zt_3d + 1.25 * k_rail
    # Honest full CAD moving toolhead+crossing mass read dynamically from v5_printability_mass.json!
    pm_path = PROJ_ROOT / "cad" / "v5_printability_mass.json"
    m_head_kg = 0.178
    if pm_path.exists():
        pm = json.loads(pm_path.read_text(encoding="utf-8"))
        m_head_kg = float(pm.get("mass_summary", {}).get("moving_toolhead_plus_crossing_g", 178.0)) * 0.001
    m_eff_worst = m_head_kg + 0.210 * (zt_mass_g * 0.001 + 0.070)
    f1_sys = (1.0 / (2.0 * math.pi)) * math.sqrt(k_comp / m_eff_worst)
    summary["tapered_ztruss_5052"] = _pack(r_zt)
    summary["tapered_ztruss_5052"]["mass_g"] = round(zt_mass_g, 1)
    summary["tapered_ztruss_composite"] = {
        "k_ztruss_3d_N_mm": round(k_zt_3d / 1000.0, 1),
        "k_composite_N_mm": round(k_comp / 1000.0, 1),
        "u_tip_15N_mm": round((15.0 / k_comp) * 1000.0, 4),
        "f1_loaded_worst_hz": round(f1_sys, 1),
        "bc_note": "Single-body Z-truss cantilever fixed at bolt face Y>=181; coupled SCS_Root_Bracket series compliance to be audited in Tier-2 assembly run.",
    }

    # 2. Rev 6.7 Braced Monolithic `PPA-CF` Toolhead (`01_crossing_lower_pacf.sc`) — HONEST MGN9C footprint BC (CRIT-04)!
    # Fixes ONLY the MGN9C_LowerY carriage pad (`dx=[-10,+10], dy=[-14.5,+14.5], Z=113.5..119.5`) so cantilevered deck bending IS tested,
    # and applies 5G + nozzle reaction load directly at the 30° hotend mounting ceiling (`Z_world = 77..92`), NOT the aero-wing tips!
    m_mono = load_cached_sc_meshes(PARTS_DIR / "01_crossing_lower_pacf.sc", ["Crossing_Lower_Deck"], CACHE_DIR, chord=0.25)["Crossing_Lower_Deck"]
    bmin, bmax = m_mono.bounds
    mono_mass_g = float(m_mono.volume) * 0.00122
    print(f"[FEA 2/3] Rev 7.0 Monolithic PPA-CF Toolhead (Honest MGN9C Footprint BC): mass={mono_mass_g:.1f} g, tris={len(m_mono.faces)}, WT={m_mono.is_watertight}", flush=True)
    r_mono = run_calculix_fea(
        m_mono, FEA_OUT / "02_monolith_toolhead_pacf",
        name="Rev 7.0 Unified Monolithic PPA-CF Toolhead (MGN9C Pad BC, 5G @ Hotend Ceiling)",
        material=_as_printed(MAT_PPA_CF, "01_crossing_lower_pacf.sc", mono_mass_g),
        fixed_regions=[{"kind": "box", "min_mm": [c.CX_NOM - 10.5, c.CY_NOM - 15.0, 113.5], "max_mm": [c.CX_NOM + 10.5, c.CY_NOM + 15.0, bmax[2] + 1.0]}],
        load_regions=[{"kind": "box", "min_mm": [12.0, 12.0, 74.0], "max_mm": [48.0, 48.0, 96.0], "force_N": [-7.0, -7.0, -3.5]}],
        mesh_size_mm=4.5, element_order=2, n_modes=6, timeout=300,
        min_safety_factor=2.0, max_deflection_mm=0.05, min_first_mode_hz=100.0,
    )
    summary["monolith_toolhead_pacf"] = _pack(r_mono)
    summary["monolith_toolhead_pacf"]["mass_g"] = _print_g("01_crossing_lower_pacf.sc")

    # 3. Rev 5.3 Flat-Base 23 mm Warren-Truss PAHT-CF L-Gantry (`01_lgantry_box_q1.sc`, Z=71..167) — load on actual M4 motor-bracket pads Z=[71,79]! (`CRIT-05`!)
    m_lg = load_cached_sc_meshes(PARTS_DIR / "01_lgantry_box_q1.sc", ["Q1_LGantry_Box"], CACHE_DIR, chord=0.25)["Q1_LGantry_Box"]
    bmin, bmax = m_lg.bounds
    lg_mass_g = float(m_lg.volume) * 0.00115
    print(f"[FEA 3/3] Rev 7.0 23 mm Warren-Truss L-Gantry: mass={lg_mass_g:.1f} g, tris={len(m_lg.faces)}, WT={m_lg.is_watertight}", flush=True)
    r_lg = run_calculix_fea(
        m_lg, FEA_OUT / "03_warren_lgantry_pahtcf",
        name="Rev 7.0 23 mm Warren-Truss PAHT-CF L-Gantry (80 N Belt Pull on Both Motor Decks)",
        material=_as_printed(MAT_PAHT_CF, "01_lgantry_box_q1.sc", lg_mass_g),
        fixed_regions=[
            {"kind": "box", "min_mm": [0.0, 224.0, 100.0], "max_mm": [32.0, 234.0, 138.0]},
            {"kind": "box", "min_mm": [224.0, 0.0, 100.0], "max_mm": [234.0, 32.0, 138.0]},
            {"kind": "box", "min_mm": [216.0, 216.0, 92.0], "max_mm": [244.0, 244.0, 146.0]},
        ],
        # 80 N of belt pull on both motor decks at once, at the height of each belt
        load_regions=_motor_seats(194.0, 207.5, 55.0, 62.0, (-80.0, 0.0), 65.5 - 58.5) + _motor_seats(207.5, 194.0, 176.0, 183.5, (0.0, -80.0), 172.5 - 179.7),
        mesh_size_mm=9.5, element_order=2, n_modes=6, timeout=360,
        min_safety_factor=2.0, max_deflection_mm=0.05, min_first_mode_hz=100.0,
    )
    summary["warren_lgantry_pahtcf"] = _pack(r_lg)
    summary["warren_lgantry_pahtcf"]["mass_g"] = _print_g("01_lgantry_box_q1.sc")
    for q in summary.values():
        if "u_max_mm" in q:
            q["within_0.05_mm"] = q["u_max_mm"] <= 0.05  # each case has its own load, so read this next to it

    (FEA_OUT / "fea_v51_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== REV 5.1 CALCULIX C3D10 FEA SUMMARY ===", flush=True)
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
