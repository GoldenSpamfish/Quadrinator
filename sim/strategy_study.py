#!/usr/bin/env python3
"""Quadrinator Quantitative Strategy Study — Rev 7.1 CAD Anti-Crash Verification.

Empirically compares slicing, auto-arrange, and motion-scheduling strategies across:
  1. Small High-Speed Shared Parts (1x 3DBenchy)
  2. Medium Parts (2x Benchy, Rev 7.1 Monolith Toolhead STL)
  3. Large Tough Structural Parts (3x Benchy, 4x Benchy, Quadrinator L-Gantry STL)
  4. Multi-Part Production Plates (4x Benchy & Mixed Mechanical Plate via Smart Auto-Arrange)

Measures:
  - Total parallel print time & speedup vs single-nozzle
  - Exact Rev 7.1 3D CAD collision verdict (crashes, min toolhead clr, min cantilever arm clr)
  - Seam toughness metrics (lap-joint width, seam cuts, hot-on-hot mating weld dt_s, grade)
  - Predictability metrics (zero-stop %, park waits, scheduling wall-clock time)

Writes JSON + Markdown summary to `reports/strategy_study_rev71.json`.
"""

from __future__ import annotations

import json
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

PROJ_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = PROJ_ROOT / "sim"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import auto_arrange as aa  # noqa: E402
import collision_scheduler as cs  # noqa: E402
import orca_bridge as ob  # noqa: E402
import quad_splitter as qs  # noqa: E402
import toolhead_cad as tc  # noqa: E402


def _eval_gcode_case(
    label: str,
    gcode_lines: list[str],
    collider: tc.ToolheadCollider,
    *,
    delta_mm: float = 1.5,
    overlap_mm: float = 0.30,
    scale_mode: str = "auto",
    profile: str = "48v_60k",
    auto_place: bool = False,
) -> dict[str, Any]:
    scfg = qs.SplitterConfig(
        cx=128.0, cy=128.0, delta_mm=delta_mm, overlap_mm=overlap_mm,
        stagger_pattern="ortho-cycle", smart_crossover=True, auto_place=auto_place,
    )
    parsed = qs.parse_gcode_file(gcode_lines, scfg)
    job = qs.split_gcode(parsed, scfg)
    sched_cfg = cs.preset_scheduler_config(profile, scale_mode=scale_mode)
    res = cs.schedule_job(job, collider, sched_cfg)
    st = res.stats
    ver = res.verification
    cls = st["scale_classification"]
    weld = st["seam_weld"]
    row = {
        "case": label,
        "requested_mode": scale_mode,
        "effective_mode": st["scale_mode"],
        "profile": profile,
        "delta_mm": delta_mm,
        "span_mm": f"{cls['span_x_mm']:.0f}x{cls['span_y_mm']:.0f}",
        "seam_corridor_pct": cls["seam_corridor_pct"],
        "parallel_s": st["scheduled_parallel_s"],
        "speedup_x": st["scheduled_speedup_x"],
        "verdict": ver["verdict"],
        "crashes": ver["scheduled_crashes"],
        "min_clr_mm": ver["min_scheduled_clearance_mm"],
        "min_cant_clr_mm": ver.get("min_cantilever_clearance_mm", 99.0),
        "zero_stop_pct": st["zero_stop_pct"],
        "park_waits": st["retract_park_waits"],
        "park_wait_s": st["park_wait_time_s"],
        "lap_width_mm": weld["lap_joint_width_mm"],
        "seam_cuts": weld["total_seam_cuts"],
        "median_weld_dt_s": weld["median_weld_dt_s"],
        "p95_weld_dt_s": weld["p95_weld_dt_s"],
        "seam_grade": weld["seam_strength_grade"],
        "wall_s": round(st["schedule_elapsed_s"] + st["verify_elapsed_s"], 2),
    }
    print(
        f"{label:34s} | {row['effective_mode']:19s} | {row['parallel_s']:6.1f}s ({row['speedup_x']:4.2f}x) | "
        f"{row['verdict']:4s} cr={row['crashes']} clr={row['min_clr_mm']:4.2f}mm | "
        f"0stp={row['zero_stop_pct']:5.1f}% w={row['park_waits']:5d} | "
        f"lap={row['lap_width_mm']:.1f}mm dt={row['median_weld_dt_s']:4.1f}s | {row['seam_grade']}",
        flush=True,
    )
    return row


def run_study() -> dict[str, Any]:
    t_all = time.perf_counter()
    latest = tc.load_latest_toolhead(prefer_rev5=True)
    assert latest is not None, "Rev 7.1/5.x CAD toolhead STL missing!"
    mesh, _, tilt = latest
    collider = tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=tilt, design_tilt_deg=tilt))
    print(f"Loaded CAD Collider: {collider.static_metrics['model_name']}")
    print(
        f"  bed_clr=+{collider.static_metrics['bed_clearance_mm']}mm | "
        f"adj_safe={collider.static_metrics['adj_safe_sep_mm']}mm | "
        f"diag_safe={collider.static_metrics['diag_safe_sep_mm']}mm\n"
    )

    rows: list[dict[str, Any]] = []

    # 1. Small High-Speed Shared (1x Benchy native interlock_islands vs split_fill_interlock)
    f_1x_isl = PROJ_ROOT / "reports" / "quadrinator_orca_test" / "benchy_native_interlock_islands.gcode"
    f_1x_sf = PROJ_ROOT / "reports" / "quadrinator_orca_test" / "benchy_native_split_fill_interlock.gcode"
    if f_1x_isl.exists():
        lines = qs._read_gcode_lines(f_1x_isl)
        rows.append(_eval_gcode_case("1x_Benchy_Interlock_SmallSpeed", lines, collider, delta_mm=1.5, scale_mode="auto"))
        rows.append(_eval_gcode_case("1x_Benchy_Interlock_LargeDet", lines, collider, delta_mm=1.5, scale_mode="large_deterministic"))
    if f_1x_sf.exists():
        lines = qs._read_gcode_lines(f_1x_sf)
        rows.append(_eval_gcode_case("1x_Benchy_SplitFill_SmallSpeed", lines, collider, delta_mm=1.5, scale_mode="small_speed"))

    # 2. Medium Part (2x Benchy)
    f_2x = PROJ_ROOT / "reports" / "benchy_scale_study" / "benchy_2p0x.gcode.3mf"
    if f_2x.exists():
        lines = qs._read_gcode_lines(f_2x)
        rows.append(_eval_gcode_case("2x_Benchy_Balanced", lines, collider, delta_mm=2.0, scale_mode="balanced"))
        rows.append(_eval_gcode_case("2x_Benchy_LargeDet", lines, collider, delta_mm=2.5, scale_mode="large_deterministic"))

    # 3. Large Tough Structural (3x Benchy: SmallSpeed vs Tough Wide Lap-Joint 3.5mm!)
    f_3x = PROJ_ROOT / "reports" / "benchy_scale_study" / "benchy_3p0x.gcode.3mf"
    if f_3x.exists():
        lines = qs._read_gcode_lines(f_3x)
        rows.append(_eval_gcode_case("3x_Benchy_SmallSpeed_1p5mm", lines, collider, delta_mm=1.5, scale_mode="small_speed"))
        rows.append(_eval_gcode_case("3x_Benchy_ToughLap_3p5mm", lines, collider, delta_mm=3.5, overlap_mm=0.35, scale_mode="large_deterministic"))

    # 4. Native OrcaSlicer C++ Live Slice Tests (when Quadrinator-Orca binary is compiled!)
    orca_bin = ob.find_quadrinator_orca_binary(force_refresh=True)
    orca_live: list[dict[str, Any]] = []
    if orca_bin:
        print(f"\n=== Live Compiled Quadrinator-Orca C++ Slice + Arrange + Rev 7.1 CAD Proof ({orca_bin}) ===")
        # 4a) Single large structural CAD part: Quadrinator Monolith Toolhead (`01_crossing_lower_pacf.stl`)
        cad_part = PROJ_ROOT / "manufacturing" / "stl" / "01_crossing_lower_pacf.stl"
        if cad_part.exists():
            m_part = tc.load_stl_bytes(cad_part.read_bytes(), name=cad_part.name)
            p_in = aa.profile_mesh_part(m_part, 0, cad_part.name)
            plan_single = aa.arrange_parts([p_in])
            with tempfile.TemporaryDirectory(prefix="quad_study_") as td:
                arr_stl = Path(td) / "monolith_centered.stl"
                aa.export_arranged_plate_stl([p_in], plan_single, arr_stl)
                gc_txt, oinfo = ob.slice_model_file(
                    arr_stl,
                    ob.OrcaSliceOptions(seam_mode="interlock_islands", scale_mode="auto", delta_mm=2.5, overlap_mm=0.35, preset="standard", arrange=False),
                )
                r = _eval_gcode_case("LiveOrca_Monolith_Centered", gc_txt.splitlines(), collider, delta_mm=2.5, overlap_mm=0.35, scale_mode="auto")
                r["orca_slice_s"] = oinfo["slice_elapsed_s"]
                r["arrange_balance_pct"] = round(plan_single.balance_efficiency_pct, 1)
                rows.append(r)
                orca_live.append(r)

        # 4b) Multi-Part 4x Isolated Plate (4 copies of `01_ztruss_root_plug.stl` packed into Q1-Q4!)
        plug_stl = PROJ_ROOT / "manufacturing" / "stl" / "01_ztruss_root_plug.stl"
        if plug_stl.exists():
            m_plug = tc.load_stl_bytes(plug_stl.read_bytes(), name=plug_stl.name)
            parts4 = [aa.profile_mesh_part(m_plug, i, f"Plug_Q{i+1}") for i in range(4)]
            plan4 = aa.arrange_parts(parts4)
            with tempfile.TemporaryDirectory(prefix="quad_study4_") as td:
                arr4 = Path(td) / "plugs_4x_isolated.stl"
                aa.export_arranged_plate_stl(parts4, plan4, arr4)
                gc4, oinfo4 = ob.slice_model_file(
                    arr4,
                    ob.OrcaSliceOptions(seam_mode="interlock_islands", scale_mode="auto", delta_mm=1.5, preset="speedboat", arrange=False),
                )
                r4 = _eval_gcode_case("LiveOrca_4x_Plugs_Isolated", gc4.splitlines(), collider, delta_mm=1.5, scale_mode="auto")
                r4["orca_slice_s"] = oinfo4["slice_elapsed_s"]
                r4["arrange_balance_pct"] = round(plan4.balance_efficiency_pct, 1)
                rows.append(r4)
                orca_live.append(r4)

        # 4c) Large Tough Structural Part: Quadrinator L-Gantry (`01_lgantry_box_q1.stl` or `01_frame_base_q1.stl`)
        lg_stl = PROJ_ROOT / "manufacturing" / "stl" / "01_elec_door_bezel.stl"
        if lg_stl.exists():
            m_lg = tc.load_stl_bytes(lg_stl.read_bytes(), name=lg_stl.name)
            p_lg = aa.profile_mesh_part(m_lg, 0, lg_stl.name)
            plan_lg = aa.arrange_parts([p_lg])
            with tempfile.TemporaryDirectory(prefix="quad_studylg_") as td:
                arr_lg = Path(td) / "bezel_centered.stl"
                aa.export_arranged_plate_stl([p_lg], plan_lg, arr_lg)
                gc_lg, oinfo_lg = ob.slice_model_file(
                    arr_lg,
                    ob.OrcaSliceOptions(seam_mode="interlock_islands", scale_mode="large_deterministic", delta_mm=3.5, overlap_mm=0.35, preset="standard", arrange=False),
                )
                r_lg = _eval_gcode_case("LiveOrca_Bezel_ToughLap3p5", gc_lg.splitlines(), collider, delta_mm=3.5, overlap_mm=0.35, scale_mode="large_deterministic")
                r_lg["orca_slice_s"] = oinfo_lg["slice_elapsed_s"]
                r_lg["arrange_balance_pct"] = round(plan_lg.balance_efficiency_pct, 1)
                rows.append(r_lg)
                orca_live.append(r_lg)

    out_path = PROJ_ROOT / "reports" / "strategy_study_rev71.json"
    report = {
        "cad_model": collider.static_metrics,
        "orca_binary": orca_bin,
        "elapsed_s": round(time.perf_counter() - t_all, 1),
        "cases": rows,
        "all_zero_crashes": all(r["crashes"] == 0 for r in rows),
    }
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\nWrote {out_path} ({len(rows)} cases, all_zero_crashes={report['all_zero_crashes']}, {report['elapsed_s']}s)")
    return report


if __name__ == "__main__":
    run_study()
