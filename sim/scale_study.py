#!/usr/bin/env python3
"""Quadrinator 1.0x -> 4.0x Build-Volume Scale Study (60 mm up to 240x124x192 mm Max Envelope).

Compares real Bambu-sliced 3DBenchys at 1.0x, 1.5x, 2.0x, 3.0x, and 4.0x (fitting inside
Quadrinator's 256x256x200 mm build volume) across:
  - Single-head Bambu P1S baseline (20k / 300 mm/s / SCV 8 / 24 mm^3/s),
  - Single-head 48V speed printer (45k / 800 / 75 mm^3/s & 60k / 950 / 90 mm^3/s),
  - Quadrinator 4-Head Zero-Ooze 3D CAD Collision Avoidance (Smart 10 mm Crossover +
    Layer-Synced vs +/-1-Layer Independent Corner-Z Async Z Pipelining) across:
      * 35 deg Slim (3.1 mm adj tip sep)
      * Rev-3.1 26 deg Trimmed (4.9 mm adj tip sep)
      * Rev-3.1 26 deg Uncut (7.3 mm adj tip sep)
"""

from __future__ import annotations

import copy
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import collision_scheduler as cs
import quad_splitter as qs
import quad_viz as qv
import speedboat_study as ss
import toolhead_cad as tc


def _subsampled_job(job: qs.SplitJobResult, stride: int) -> tuple[qs.SplitJobResult, float]:
    """Return a stratified every-`stride`-th layer sub-job + exact layer-count scale factor."""
    if stride <= 1 or len(job.layers) <= 220:
        return job, 1.0
    sub_layers = []
    sub_parsed_layers = []
    for new_i, orig_i in enumerate(range(0, len(job.layers), stride)):
        sl = copy.copy(job.layers[orig_i])
        sl.layer_idx = new_i
        sub_layers.append(sl)
        pl = copy.copy(job.parsed.layers[orig_i])
        pl.layer_idx = new_i
        sub_parsed_layers.append(pl)
    sub_parsed = copy.copy(job.parsed)
    sub_parsed.layers = sub_parsed_layers
    sub_job = qs.SplitJobResult(parsed=sub_parsed, config=job.config, layers=sub_layers, stats=dict(job.stats))
    scale_factor = len(job.layers) / max(1, len(sub_layers))
    return sub_job, scale_factor


def _run_one_scale(args: tuple[float, str, str, int]) -> dict[str, Any]:
    sc_val, fname, dims, stride = args
    in_dir = Path("reports/benchy_scale_study")
    fpath = in_dir / fname
    mesh = tc.generate_builtin_chc_xl_mesh()
    colliders = {
        "35deg_slim_3.1mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=35.0, pre_rot_deg=(0, 0, 0), safety_margin_mm=1.0)),
        "26deg_rev31_trim_4.9mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=26.0, pre_rot_deg=(0, 0, 45), safety_margin_mm=1.0)),
        "26deg_rev31_uncut_7.2mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=26.0, pre_rot_deg=(0, 0, 45), safety_margin_mm=2.1)),
    }
    p1s_cfg = cs.SchedulerConfig(
        profile_name="p1s_single",
        accel_mm_s2=20000.0, max_velocity_mm_s=300.0, travel_speed_mm_s=500.0,
        scv_mm_s=8.0, max_vol_flow_mm3_s=24.0, retract_overhead_s=0.025, layer_sync_overhead_s=0.0,
    )
    cfg_45k_sync = cs.preset_scheduler_config("48v_45k", async_z_pipeline=False)
    cfg_45k_async = cs.preset_scheduler_config("48v_45k", async_z_pipeline=True)
    cfg_60k_async = cs.preset_scheduler_config("48v_60k", async_z_pipeline=True)

    sess = qv.VizSession()
    sess.cfg.max_reach_mm = 10.0
    sess.cfg.smart_crossover = True
    sess.cfg.wipe_mm = 0.0
    sess.cfg.flow_fade = False
    sess.load_file(fpath)
    bb = sess.overview["part_bbox"]
    sess.cfg.cx = round(0.5 * (bb[0] + bb[2]), 2)
    sess.cfg.cy = round(0.5 * (bb[1] + bb[3]), 2)
    sess.job = qs.split_gcode(sess.parsed, sess.cfg)
    job = sess.job

    n_layers = len(job.layers)
    total_len_m = sum(p.total_length for l in job.parsed.layers for p in l.paths) / 1000.0
    vol_cm3 = total_len_m * 1000.0 * 0.50 * 0.25 / 1000.0
    mass_g = vol_cm3 * 1.24
    n_orig_p = sum(len(l.paths) for l in job.parsed.layers)
    n_split_p = sum(len(sl.quad_paths[q]) for sl in job.layers for q in (1, 2, 3, 4))

    id_p1s = ss.estimate_ideal_no_collision_time(job, p1s_cfg)
    id_45k = ss.estimate_ideal_no_collision_time(job, cfg_45k_sync)
    id_60k = ss.estimate_ideal_no_collision_time(job, cfg_60k_async)

    sub_job, _sf = _subsampled_job(job, stride)
    sub_id_45k = ss.estimate_ideal_no_collision_time(sub_job, cfg_45k_sync) if stride > 1 else id_45k
    sub_id_60k = ss.estimate_ideal_no_collision_time(sub_job, cfg_60k_async) if stride > 1 else id_60k

    scale_entry: dict[str, Any] = {
        "scale": sc_val,
        "dims_mm": dims,
        "layers": n_layers,
        "stride_used": stride,
        "path_length_m": round(total_len_m, 1),
        "volume_cm3": round(vol_cm3, 1),
        "mass_g": round(mass_g, 1),
        "unsplit_paths": n_orig_p,
        "split_paths": n_split_p,
        "p1s_1h_s": id_p1s["unsplit_1head_s"],
        "v48_45k_1h_s": id_45k["unsplit_1head_s"],
        "v48_45k_ideal_4q_s": id_45k["ideal_4quad_no_coll_s"],
        "v48_60k_1h_s": id_60k["unsplit_1head_s"],
        "v48_60k_ideal_4q_s": id_60k["ideal_4quad_no_coll_s"],
        "configs": {},
    }
    log_lines = [
        f"\n=== SCALE {sc_val:.1f}x ({dims}) | {n_layers}L (stride {stride}) | {total_len_m:.1f}m | {vol_cm3:.1f}cm3 ({mass_g:.0f}g) | paths {n_orig_p}->{n_split_p} ===",
        f"  Baselines: P1S 1H={id_p1s['unsplit_1head_s']/60:.2f}m | 48V-45k 1H={id_45k['unsplit_1head_s']/60:.2f}m (Ideal 4Q={id_45k['ideal_4quad_no_coll_s']/60:.2f}m, {id_45k['ideal_speedup_x']:.2f}x) | 48V-60k 1H={id_60k['unsplit_1head_s']/60:.2f}m (Ideal 4Q={id_60k['ideal_4quad_no_coll_s']/60:.2f}m, {id_60k['ideal_speedup_x']:.2f}x)",
    ]
    for cname, col in colliders.items():
        sc_sync = cs.schedule_job(sub_job, col, cfg_45k_sync)
        ratio_sync = sc_sync.total_duration_s / max(1.0, sub_id_45k["ideal_4quad_no_coll_s"])
        tot_45k_sync = id_45k["ideal_4quad_no_coll_s"] * ratio_sync
        tax_pct_sync = 100.0 * (ratio_sync - 1.0)

        sc_async = cs.schedule_job(sub_job, col, cfg_45k_async)
        ratio_async = sc_async.total_duration_s / max(1.0, sub_id_45k["ideal_4quad_no_coll_s"])
        tot_45k_async = id_45k["ideal_4quad_no_coll_s"] * ratio_async

        sc_60_async = cs.schedule_job(sub_job, col, cfg_60k_async)
        ratio_60 = sc_60_async.total_duration_s / max(1.0, sub_id_60k["ideal_4quad_no_coll_s"])
        tot_60k_async = id_60k["ideal_4quad_no_coll_s"] * ratio_60

        avg_flow_45 = (vol_cm3 * 1000.0) / max(1.0, tot_45k_async) / 4.0
        avg_flow_60 = (vol_cm3 * 1000.0) / max(1.0, tot_60k_async) / 4.0
        cool_w_60 = (vol_cm3 * 1000.0 / max(1.0, tot_60k_async)) * 0.35

        scale_entry["configs"][cname] = {
            "adj_safe_sep_mm": col.static_metrics["adj_safe_sep_mm"],
            "v48_45k_sync_s": round(tot_45k_sync, 1),
            "v48_45k_sync_tax_pct": round(tax_pct_sync, 1),
            "v48_45k_sync_speedup_vs_1h": round(id_45k["unsplit_1head_s"] / max(1.0, tot_45k_sync), 2),
            "v48_45k_sync_zero_stop_pct": sc_sync.stats["zero_stop_pct"],
            "v48_45k_sync_crashes": sc_sync.verification["scheduled_crashes"],
            "v48_45k_async_s": round(tot_45k_async, 1),
            "v48_45k_async_speedup_vs_1h": round(id_45k["unsplit_1head_s"] / max(1.0, tot_45k_async), 2),
            "v48_45k_async_speedup_vs_p1s": round(id_p1s["unsplit_1head_s"] / max(1.0, tot_45k_async), 2),
            "v48_45k_async_crashes": sc_async.verification["scheduled_crashes"],
            "v48_45k_avg_flow_per_head_mm3s": round(avg_flow_45, 1),
            "v48_60k_async_s": round(tot_60k_async, 1),
            "v48_60k_async_speedup_vs_1h": round(id_60k["unsplit_1head_s"] / max(1.0, tot_60k_async), 2),
            "v48_60k_async_speedup_vs_p1s": round(id_p1s["unsplit_1head_s"] / max(1.0, tot_60k_async), 2),
            "v48_60k_async_crashes": sc_60_async.verification["scheduled_crashes"],
            "v48_60k_avg_flow_per_head_mm3s": round(avg_flow_60, 1),
            "v48_60k_cooling_w": round(cool_w_60, 1),
        }
        log_lines.append(
            f"  {cname:23s} | 45k Sync={tot_45k_sync:6.1f}s ({id_45k['unsplit_1head_s']/tot_45k_sync:.2f}x, tax={tax_pct_sync:+4.1f}%, 0-stop={sc_sync.stats['zero_stop_pct']:5.1f}%, c={sc_sync.verification['scheduled_crashes']}) | "
            f"45k Async={tot_45k_async:6.1f}s ({id_45k['unsplit_1head_s']/tot_45k_async:.2f}x vs 1H, {id_p1s['unsplit_1head_s']/tot_45k_async:.1f}x vs P1S, c={sc_async.verification['scheduled_crashes']}) | "
            f"60k Async={tot_60k_async:6.1f}s ({id_60k['unsplit_1head_s']/tot_60k_async:.2f}x vs 1H, {id_p1s['unsplit_1head_s']/tot_60k_async:.1f}x vs P1S, flow={avg_flow_60:.1f}mm3/s/hd, cool={cool_w_60:.0f}W, c={sc_60_async.verification['scheduled_crashes']})"
        )
    scale_entry["_log"] = "\n".join(log_lines)
    return scale_entry


def run_scale_study() -> dict[str, Any]:
    t0 = time.perf_counter()
    in_dir = Path("reports/benchy_scale_study")
    scales = [
        (1.0, "benchy_1p0x.gcode.3mf", "60 x 31 x 48 mm",   1),
        (1.5, "benchy_1p5x.gcode.3mf", "90 x 47 x 72 mm",   2),
        (2.0, "benchy_2p0x.gcode.3mf", "120 x 62 x 96 mm",  3),
        (3.0, "benchy_3p0x.gcode.3mf", "180 x 93 x 144 mm", 5),
        (4.0, "benchy_4p0x.gcode.3mf", "240 x 124 x 192 mm", 7),
    ]
    tasks = [s for s in scales if (in_dir / s[1]).exists()]
    workers = min(len(tasks), max(1, (os.cpu_count() or 4)))
    print(f"Launching {len(tasks)} scale benchmarks across {workers} CPU workers...", flush=True)
    rows: list[dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=workers) as ex:
        futs = {ex.submit(_run_one_scale, t): t[0] for t in tasks}
        for fut in as_completed(futs):
            res = fut.result()
            print(res.pop("_log"), flush=True)
            rows.append(res)
    rows.sort(key=lambda r: r["scale"])
    out = {"scales": rows, "elapsed_s": round(time.perf_counter() - t0, 1)}
    out_p = in_dir / "benchy_scale_study.json"
    out_p.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"\nSAVED scale study -> {out_p} ({out['elapsed_s']}s)", flush=True)
    return out


if __name__ == "__main__":
    run_scale_study()
