"""Run CalculiX 2.21 C3D10 FEA Case 5/5 (`03_crossing_ppacf`) on nominal (51,51) Crossing_Lower_Deck
and merge all 5 completed Rev 5.0 FEA reports into `fea/v5_results/v5_fea_summary.json`."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from env_core.stl_cache import load_cached_sc_meshes  # noqa: E402
from solvers.calculix_fea import run_calculix_fea  # noqa: E402
import run_v5_calculix_fea as f5  # noqa: E402


def main() -> None:
    m_cr = load_cached_sc_meshes(
        f5.PARTS_DIR / "01_crossing_lower_pacf.sc",
        ["Crossing_Lower_Deck"],
        f5.CACHE_DIR,
    )["Crossing_Lower_Deck"]
    print(f"[FEA 5/5] Crossing_Lower_Deck: WT={m_cr.is_watertight}, bounds={m_cr.bounds[0].round(1)}..{m_cr.bounds[1].round(1)}", flush=True)
    r_cr = run_calculix_fea(
        m_cr, f5.FEA_OUT / "03_crossing_ppacf",
        name="Rev 5.0 Interlocking Lower Crossing (Orthotropic PPA-CF)",
        material=f5.MAT_PPA_CF,
        fixed_regions=[{"kind": "box", "min_mm": [38.0, 38.0, 113.5], "max_mm": [64.0, 64.0, 119.5]}],
        load_regions=[{"kind": "box", "min_mm": [18.0, 18.0, 113.5], "max_mm": [36.0, 36.0, 119.5], "force_N": [15.0, 15.0, 20.0]}],
        mesh_size_mm=2.8, element_order=2, n_modes=6,
        min_safety_factor=2.0, max_deflection_mm=0.06, min_first_mode_hz=180.0,
    )
    print(
        f"  -> Crossing u={r_cr['u_max_mm']:.4f} mm, f1={r_cr['first_mode_hz']:.1f} Hz, "
        f"SF={r_cr['safety_factor_p99']:.2f}x, Z-peel SF={r_cr['safety_factor_z_peel']:.2f}x",
        flush=True,
    )

    summary = {}
    for key, sub in [
        ("ztruss_5052", "01_ztruss_5052"),
        ("saddle_ppacf", "02_saddle_ppacf"),
        ("crossing_ppacf", "03_crossing_ppacf"),
        ("lgantry_pahtcf", "04_lgantry_pahtcf"),
        ("tower_asa", "05_tower_asa"),
    ]:
        data = json.loads((f5.FEA_OUT / sub / "calculix_fea_report.json").read_text(encoding="utf-8"))
        summary[key] = f5._pack(data)

    u_zt = max(float(summary["ztruss_5052"]["u_max_mm"]), 1e-6)
    k_zt_3d = (math.hypot(15.0, 5.0) / u_zt) * 1000.0
    k_rail = 3.0 * 205e9 * (0.0065 * (0.009 ** 3) / 12.0) / (0.165 ** 3)
    k_comp = k_zt_3d + 1.25 * k_rail
    m_eff_worst = 0.095 + 0.236 * (0.068 + 0.070)
    f1_sys = (1.0 / (2.0 * math.pi)) * math.sqrt(k_comp / m_eff_worst)
    summary["ztruss_composite"] = {
        "k_ztruss_3d_N_mm": round(k_zt_3d / 1000.0, 1),
        "k_composite_N_mm": round(k_comp / 1000.0, 1),
        "u_tip_15N_mm": round((15.0 / k_comp) * 1000.0, 4),
        "f1_loaded_worst_hz": round(f1_sys, 1),
    }
    (f5.FEA_OUT / "v5_fea_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"=== ALL 5 REV 5.0 CALCULIX FEA CASES COMPLETE -> {f5.FEA_OUT / 'v5_fea_summary.json'} ===", flush=True)


if __name__ == "__main__":
    main()
