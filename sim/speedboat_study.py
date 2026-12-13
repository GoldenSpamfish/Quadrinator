#!/usr/bin/env python3
"""Quadrinator Sub-2-Minute #SpeedBoatRace Mechanical Requirements Back-Out Study.

Uses the REAL Bambu-sliced official #SpeedBoatRace 3DBenchy (`3dbenchy_speedboat_025.gcode.3mf`,
192 layers @ 0.25 mm, 0.50 mm line width, 2 walls, 10% infill, 11.24 g / 8.92 cm^3 PLA) to:
  1. Optimize bed placement `(cx, cy)` to balance Q1..Q4 work (including cabin & chimney!),
  2. Sweep real Klipper kinematics (`accel`, `SCV`, `max_vel`, `vol_flow`, `retract`, `layer_sync`)
     COUPLED with the 4-tier Zero-Ooze 3D CAD Collision Avoidance Scheduler across:
       - `35° slim CHC XL` (`adj_safe = 3.13 mm`),
       - `20° Rev-3.0 bare` (`adj_safe = 6.10 mm`),
       - `20° Rev-3.0 PA-CF saddle + CPAP` (`adj_safe = 8.3 mm`, per `PROJECT_STATE.md`),
  3. Back out first-principles mechanical/electrical/thermal requirements (Cantilever f1 Hz,
     24V vs 48V stepper torque & back-EMF, CHC XL peak volumetric flow & melt W, CPAP cooling W
     & min layer times, Z-axis leadscrew accel, and exact collision-avoidance time tax!).
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path
from typing import Any

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import collision_scheduler as cs
import quad_splitter as qs
import quad_viz as qv
import toolhead_cad as tc


def estimate_ideal_no_collision_time(
    job: qs.SplitJobResult,
    cfg: cs.SchedulerConfig,
) -> dict[str, Any]:
    """Compute exact unsplit 1-head time AND ideal 4-quad parallel time (ignoring collisions)
    under the EXACT same Klipper lookahead + accel + volumetric-flow model!
    """
    def _time_path_list(paths: list[qs.ExtrusionPath], q: int) -> tuple[float, float]:
        ext_s = 0.0
        trv_s = 0.0
        cur = None
        for pi, p in enumerate(paths):
            if cur is not None:
                d = math.hypot(p.start_xy[0] - cur[0], p.start_xy[1] - cur[1])
                if d > 0.02:
                    v_t = cfg.travel_speed_mm_s
                    a = cfg.accel_mm_s2
                    if a and a > 0:
                        d_r = (v_t * v_t) / a
                        tm = (d / v_t + v_t / a) if d >= d_r else (2.0 * math.sqrt(d / a))
                    else:
                        tm = d / v_t
                    trv_s += max(0.004, tm + (cfg.retract_overhead_s if d > 1.5 else 0.0))
            _, t1 = cs._build_extrude_moves(q, 0.0, p, pi, 1.0, cfg)
            ext_s += t1
            cur = p.end_xy
        return ext_s, trv_s

    unsplit_ext = 0.0
    unsplit_trv = 0.0
    for pl in job.parsed.layers:
        e, tr = _time_path_list(pl.paths, 1)
        unsplit_ext += e
        unsplit_trv += tr

    ideal_par_s = 0.0
    q_totals = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
    sync_oh = cfg.layer_sync_overhead_s
    for sl in job.layers:
        qd = {}
        for q in (1, 2, 3, 4):
            e, tr = _time_path_list(sl.quad_paths[q], q)
            qd[q] = e + tr
            q_totals[q] += qd[q]
        ideal_par_s += max(qd.values()) + sync_oh

    unsplit_total = unsplit_ext + unsplit_trv
    return {
        "unsplit_1head_s": round(unsplit_total, 1),
        "unsplit_ext_s": round(unsplit_ext, 1),
        "unsplit_trv_s": round(unsplit_trv, 1),
        "ideal_4quad_no_coll_s": round(ideal_par_s, 1),
        "ideal_speedup_x": round(unsplit_total / max(1.0, ideal_par_s), 2),
        "q_totals_s": {f"Q{q}": round(q_totals[q], 1) for q in (1, 2, 3, 4)},
        "sync_total_s": round(len(job.layers) * sync_oh, 1),
    }


def backout_mechanical_specs(
    accel_mm_s2: float,
    max_vel_mm_s: float,
    travel_vel_mm_s: float,
    scv_mm_s: float,
    vol_flow_mm3_s: float,
    layer_sync_s: float,
    total_time_s: float,
    volume_cm3: float,
    layer_times_s: list[float],
    adj_safe_sep_mm: float,
    *,
    tip_mass_g: float = 90.0,
    outer_axis_mass_g: float = 205.0,  # ~90 g tip + 76 g MGN9 rail + 25 g CF tube + 16 g MGN9C
    pulley_pitch_r_mm: float = 6.366,  # 20T GT2 (40 mm/rev)
    belt_friction_n: float = 2.5,
    drive_efficiency: float = 0.85,
    motor_hold_nm: float = 0.45,       # StepperOnline 17HS16-2004S1
    motor_inductance_mh: float = 2.6,  # 2.6 mH
    motor_r_ohm: float = 1.1,
    motor_i_rms_a: float = 1.2,        # TMC2209 safe continuous RMS
) -> dict[str, Any]:
    """Back out first-principles hardware requirements tied directly to PROJECT_STATE.md BOM."""
    a_m_s2 = accel_mm_s2 / 1000.0
    m_outer_kg = outer_axis_mass_g / 1000.0

    # 1. Klipper Input Shaper minimum cantilever 1st natural frequency f1 (Hz)
    # Klipper MZV: max_accel ≈ 2.94 * f1^2; ZV: max_accel ≈ 4.0 * f1^2
    f1_mzv_hz = math.sqrt(accel_mm_s2 / 2.94)
    f1_zv_hz = math.sqrt(accel_mm_s2 / 4.0)

    # 2. Peak belt force & motor torque (outer heavier axis governs!)
    f_belt_n = m_outer_kg * a_m_s2 + belt_friction_n
    tau_req_nm = (f_belt_n * (pulley_pitch_r_mm / 1000.0)) / drive_efficiency
    tau_req_1p5sf = tau_req_nm * 1.5

    # 3. Stepper back-EMF + L*dI/dt voltage margin at peak cruise/travel velocity (24V vs 48V)
    v_peak = max(max_vel_mm_s, travel_vel_mm_s)
    rpm_peak = (v_peak / 40.0) * 60.0
    f_elec_hz = (rpm_peak / 60.0) * 50.0
    omega_e = 2.0 * math.pi * f_elec_hz
    omega_m = 2.0 * math.pi * (rpm_peak / 60.0)
    i_peak = motor_i_rms_a * math.sqrt(2.0)
    v_bemf = 0.09 * omega_m
    z_26mh = math.hypot(motor_r_ohm, omega_e * (motor_inductance_mh / 1000.0))
    # Compare stock 17HS16 (2.6 mH @ 24V) vs low-inductance high-speed stepper (1.4 mH @ 24V) vs 48V
    z_14mh = math.hypot(0.8, omega_e * 0.0014)
    tau_24v_stock = motor_hold_nm * 0.72 * min(1.0, max(0.05, (24.0 - v_bemf) / (z_26mh * i_peak)))
    tau_24v_lowL = 0.55 * 0.72 * min(1.0, max(0.05, (24.0 - v_bemf) / (z_14mh * (1.4 * math.sqrt(2.0)))))
    tau_48v_stock = motor_hold_nm * 0.72 * min(1.0, max(0.05, (48.0 - v_bemf) / (z_26mh * i_peak)))

    # 4. Hotend volumetric flow & heater melt power (PLA 0.515 J/mm^3 @ 70% thermal eff)
    avg_total_flow = (volume_cm3 * 1000.0) / max(1.0, total_time_s)
    avg_per_head_flow = avg_total_flow / 4.0
    peak_melt_w = vol_flow_mm3_s * 0.515 / 0.70

    # 5. Part cooling enthalpy rejection (PLA 220C -> 60C = 0.35 J/mm^3) & layer times
    cooling_heat_w = avg_total_flow * 0.35
    slt = sorted(t for t in layer_times_s if t > 0.01)
    min_lt = slt[0] if slt else 0.0
    p10_lt = slt[max(0, int(0.10 * len(slt)))] if slt else 0.0
    med_lt = slt[len(slt) // 2] if slt else 0.0

    # 6. Z-axis 0.25 mm step acceleration budget (leaving 5 ms for Klipper Unix-socket sync barrier)
    z_budget_s = max(0.006, layer_sync_s - 0.005)
    z_accel_req = 4.0 * 0.25 / (z_budget_s * z_budget_s)
    z_vpeak_req = 0.5 * z_accel_req * z_budget_s

    return {
        "cantilever_f1_mzv_hz": round(f1_mzv_hz, 1),
        "cantilever_f1_zv_hz": round(f1_zv_hz, 1),
        "peak_belt_force_n": round(f_belt_n, 2),
        "req_motor_torque_1p5sf_nm": round(tau_req_1p5sf, 3),
        "peak_motor_rpm": round(rpm_peak, 0),
        "avail_torque_24v_17hs16_nm": round(tau_24v_stock, 3),
        "avail_torque_24v_lowL_nm": round(tau_24v_lowL, 3),
        "avail_torque_48v_17hs16_nm": round(tau_48v_stock, 3),
        "stepper_24v_stock_pass": tau_24v_stock >= tau_req_1p5sf,
        "stepper_24v_lowL_pass": tau_24v_lowL >= tau_req_1p5sf,
        "stepper_48v_pass": tau_48v_stock >= tau_req_1p5sf,
        "avg_total_flow_mm3s": round(avg_total_flow, 1),
        "avg_per_head_flow_mm3s": round(avg_per_head_flow, 1),
        "peak_flow_cap_mm3s": vol_flow_mm3_s,
        "peak_melt_power_per_head_w": round(peak_melt_w, 1),
        "total_cooling_heat_w": round(cooling_heat_w, 1),
        "layer_time_min_p10_med_s": [round(min_lt, 2), round(p10_lt, 2), round(med_lt, 2)],
        "z_accel_req_mm_s2": round(z_accel_req, 0),
        "z_vpeak_req_mm_s": round(z_vpeak_req, 1),
        "scv_mm_s": scv_mm_s,
        "adj_safe_sep_mm": adj_safe_sep_mm,
    }


def run_study(gcode_path: Path) -> dict[str, Any]:
    t0 = time.perf_counter()
    raw = gcode_path.read_bytes()
    # 1. Placement / Center-Offset Optimization (find cx, cy minimizing ideal 4-quad print time!)
    ref_kin = cs.SchedulerConfig(
        accel_mm_s2=40000.0, max_velocity_mm_s=750.0, travel_speed_mm_s=950.0,
        scv_mm_s=25.0, max_vol_flow_mm3_s=75.0, retract_overhead_s=0.012, layer_sync_overhead_s=0.015,
    )
    placement_rows = []
    best_cx, best_cy, best_job, best_t = 128.0, 126.0, None, 1e9
    for cx_c in (122.0, 124.0, 126.0, 128.0):
        for cy_c in (126.0,):
            sess = qv.VizSession()
            sess.cfg.cx = cx_c
            sess.cfg.cy = cy_c
            sess.cfg.max_reach_mm = 10.0  # Rev-3.0 verified full 10.0 mm crossover stroke!
            sess.cfg.wipe_mm = 0.0        # SpeedBoatRace: no slow 40 mm/s cut-wipe
            sess.cfg.flow_fade = False    # SpeedBoatRace: skip 4x 0.075mm micro-step fade
            sess.load_bytes(raw, gcode_path.name)
            id_r = estimate_ideal_no_collision_time(sess.job, ref_kin)
            placement_rows.append({"cx": cx_c, "cy": cy_c, **id_r, "reach_viols": sess.job.stats["reach_violation_count"]})
            print(f"[Placement] cx={cx_c:5.1f} cy={cy_c:5.1f} -> Ideal 4Q={id_r['ideal_4quad_no_coll_s']:5.1f}s (1H={id_r['unsplit_1head_s']:5.1f}s, {id_r['ideal_speedup_x']:.2f}x) | Q={id_r['q_totals_s']}", flush=True)
            if id_r["ideal_4quad_no_coll_s"] < best_t:
                best_t = id_r["ideal_4quad_no_coll_s"]
                best_cx, best_cy = cx_c, cy_c
                best_job = sess.job

    assert best_job is not None
    vol_cm3 = 8.92  # Official sliced 3DBenchy PLA volume (11.24 g / 1.26 g/cm^3 = 8.92 cm^3)
    print(f"\n>>> Optimal cabin-balanced placement: (cx={best_cx}, cy={best_cy}) | Ideal 4Q={best_t:.1f}s | Layers={len(best_job.layers)}\n", flush=True)

    # 2. Build 3 Real 3D CAD Toolhead Colliders (Ref_CHC_XL @ 35°, 20° bare, 20° Rev-3.0 PA-CF saddle+CPAP)
    mesh = tc.generate_builtin_chc_xl_mesh()
    colliders = {
        "35deg_slim_3.1mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=35.0, pre_rot_deg=(0.0, 0.0, 0.0), safety_margin_mm=1.0)),
        "20deg_bare_6.1mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=20.0, pre_rot_deg=(0.0, 0.0, 45.0), safety_margin_mm=1.0)),
        "20deg_rev3_saddle_8.3mm": tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=20.0, pre_rot_deg=(0.0, 0.0, 45.0), safety_margin_mm=2.2)),
    }

    # 3. Hardware Tiers — covering realistic 24V stock -> 24V high-SCV -> Sub-2-min sweet spot -> 48V Race!
    tiers = [
        ("T1_24V_Safe_20k_SCV15", dict(accel_mm_s2=20000.0, max_velocity_mm_s=500.0, travel_speed_mm_s=650.0, retreat_speed_mm_s=700.0, scv_mm_s=15.0, max_vol_flow_mm3_s=55.0, retract_overhead_s=0.018, layer_sync_overhead_s=0.025)),
        ("T2_24V_Hot_30k_SCV25",  dict(accel_mm_s2=30000.0, max_velocity_mm_s=650.0, travel_speed_mm_s=850.0, retreat_speed_mm_s=900.0, scv_mm_s=25.0, max_vol_flow_mm3_s=65.0, retract_overhead_s=0.012, layer_sync_overhead_s=0.018)),
        ("T3_Sub2Min_40k_SCV32",  dict(accel_mm_s2=40000.0, max_velocity_mm_s=750.0, travel_speed_mm_s=1000.0, retreat_speed_mm_s=1050.0, scv_mm_s=32.0, max_vol_flow_mm3_s=75.0, retract_overhead_s=0.010, layer_sync_overhead_s=0.014)),
        ("T4_48V_Race_60k_SCV40", dict(accel_mm_s2=60000.0, max_velocity_mm_s=900.0, travel_speed_mm_s=1200.0, retreat_speed_mm_s=1250.0, scv_mm_s=40.0, max_vol_flow_mm3_s=90.0, retract_overhead_s=0.008, layer_sync_overhead_s=0.010)),
    ]

    matrix: list[dict[str, Any]] = []
    for tname, tparams in tiers:
        cfg_t = cs.SchedulerConfig(**tparams, escape_horizon_s=0.05, check_dt_s=0.015, check_ds_mm=1.2, verify_dt_s=0.02)
        ideal = estimate_ideal_no_collision_time(best_job, cfg_t)
        for cname, col in colliders.items():
            sched = cs.schedule_job(best_job, col, cfg_t)
            sync_s = len(sched.layers) * cfg_t.layer_sync_overhead_s
            total_s = sched.stats["scheduled_parallel_s"] + sync_s
            coll_tax_s = total_s - ideal["ideal_4quad_no_coll_s"]
            layer_ts = [l.duration_s + cfg_t.layer_sync_overhead_s for l in sched.layers]
            mech = backout_mechanical_specs(
                accel_mm_s2=tparams["accel_mm_s2"],
                max_vel_mm_s=tparams["max_velocity_mm_s"],
                travel_vel_mm_s=tparams["travel_speed_mm_s"],
                scv_mm_s=tparams["scv_mm_s"],
                vol_flow_mm3_s=tparams["max_vol_flow_mm3_s"],
                layer_sync_s=tparams["layer_sync_overhead_s"],
                total_time_s=total_s,
                volume_cm3=vol_cm3,
                layer_times_s=layer_ts,
                adj_safe_sep_mm=col.static_metrics["adj_safe_sep_mm"],
            )
            row = {
                "tier": tname,
                "head_geom": cname,
                "adj_safe_sep_mm": col.static_metrics["adj_safe_sep_mm"],
                "bed_clr_mm": col.static_metrics["bed_clearance_mm"],
                "unsplit_1head_s": ideal["unsplit_1head_s"],
                "ideal_4quad_s": ideal["ideal_4quad_no_coll_s"],
                "scheduled_total_s": round(total_s, 1),
                "collision_tax_s": round(coll_tax_s, 1),
                "sub_2min_pass": total_s <= 120.0,
                "speedup_vs_1head_x": round(ideal["unsplit_1head_s"] / max(1.0, total_s), 2),
                "zero_stop_pct": sched.stats["zero_stop_pct"],
                "retract_park_waits": sched.stats["retract_park_waits"],
                "park_wait_time_s": sched.stats["park_wait_time_s"],
                "tiny_consolidated": sched.stats["tiny_layers_consolidated"],
                "crashes": sched.verification["scheduled_crashes"],
                "margin_warns": sched.verification["scheduled_margin_warns"],
                "min_clr_mm": sched.verification["min_scheduled_clearance_mm"],
                "verdict": sched.verification["verdict"],
                "mech": mech,
            }
            matrix.append(row)
            sub_tag = "SUB-2MIN PASS" if total_s <= 120.0 else "OVER 120s"
            print(
                f"{tname:22s} | {cname:23s} | Total={total_s:5.1f}s ({sub_tag:13s}) | "
                f"ideal={ideal['ideal_4quad_no_coll_s']:5.1f}s tax={coll_tax_s:+5.1f}s | "
                f"1H={ideal['unsplit_1head_s']:5.1f}s ({row['speedup_vs_1head_x']:.2f}x) | "
                f"0-stop={sched.stats['zero_stop_pct']:5.1f}% | 3D={sched.verification['verdict']} (c={sched.verification['scheduled_crashes']}, min={sched.verification['min_scheduled_clearance_mm']}mm)",
                flush=True,
            )

    # 4. One-at-a-Time Sensitivity Sweep around T3 (40k / SCV 32 / 750 / 75 mm^3/s @ 35deg)
    print("\n--- Single-Knob Sensitivity around T3 (40k / SCV 32 / 750 / 75 mm^3/s, 35deg 3.1mm) ---", flush=True)
    base_kw = dict(tiers[2][1])
    base_col = colliders["35deg_slim_3.1mm"]
    sens: list[dict[str, Any]] = []
    for label, patch in [
        ("Baseline T3 (40k/SCV32/750/75)", {}),
        ("SCV 15 (vs 32)", {"scv_mm_s": 15.0}),
        ("SCV 25 (vs 32)", {"scv_mm_s": 25.0}),
        ("SCV 45 (vs 32)", {"scv_mm_s": 45.0}),
        ("Accel 20k (vs 40k)", {"accel_mm_s2": 20000.0}),
        ("Accel 30k (vs 40k)", {"accel_mm_s2": 30000.0}),
        ("Accel 60k (vs 40k)", {"accel_mm_s2": 60000.0}),
        ("Flow 50 mm3/s (vs 75)", {"max_vol_flow_mm3_s": 50.0}),
        ("Flow 95 mm3/s (vs 75)", {"max_vol_flow_mm3_s": 95.0}),
        ("Retract 0.025s (vs 0.010s)", {"retract_overhead_s": 0.025}),
        ("Layer Sync 0.050s (vs 0.014s)", {"layer_sync_overhead_s": 0.050}),
    ]:
        kw = {**base_kw, **patch}
        cfg_k = cs.SchedulerConfig(**kw, escape_horizon_s=0.05, check_dt_s=0.015, check_ds_mm=1.2, verify_dt_s=0.02)
        sc = cs.schedule_job(best_job, base_col, cfg_k)
        tot = round(sc.stats["scheduled_parallel_s"] + len(sc.layers) * cfg_k.layer_sync_overhead_s, 1)
        sens.append({"knob": label, "total_s": tot, "zero_stop_pct": sc.stats["zero_stop_pct"], "crashes": sc.verification["scheduled_crashes"]})
        print(f"  {label:32s} -> {tot:5.1f}s (0-stop={sc.stats['zero_stop_pct']:5.1f}%, crashes={sc.verification['scheduled_crashes']})", flush=True)

    return {
        "source": str(gcode_path),
        "optimal_center": [best_cx, best_cy],
        "volume_cm3": vol_cm3,
        "layers": len(best_job.layers),
        "placement_sweep": placement_rows,
        "hardware_matrix": matrix,
        "sensitivity": sens,
        "elapsed_s": round(time.perf_counter() - t0, 1),
    }


def main() -> int:
    in_p = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("reports/benchy_p1s_test/3dbenchy_speedboat_025.gcode.3mf")
    out = run_study(in_p)
    out_json = Path("reports/benchy_p1s_test/sub2min_mechanical_study.json")
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"\nSaved full sub-2-minute mechanical study -> {out_json} ({out['elapsed_s']}s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
