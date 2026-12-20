#!/usr/bin/env python3
"""Quadrinator-Orca Export Post-Processor & Rev 7.1 CAD Collision Certification Hook.

Can be configured directly in Desktop Quadrinator-Orca (`Process -> Others -> Post-processing Scripts`)
or run from the CLI on any OrcaSlicer / Quadrinator-Orca `.gcode` or `.gcode.3mf`:

  python3 slicer/quadrinator_postprocess.py /path/to/model.gcode [--profile 48v_45k] [--scale-mode auto] [--replay-html]

Outputs next to the exported G-code:
  1. `<stem>_quad_bundle/` (`q1.gcode..q4.gcode`, `manifest.json`, `summary.txt`)
  2. `<stem>_4d_cad_replay.html` (standalone interactive 4D Rev 7.1 CAD print replay)
  3. Prepends a clear `QUADRINATOR COLLISION TRUST CERTIFICATE` comment block to the G-code.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "sim"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import collision_scheduler as cs  # noqa: E402
import quad_splitter as qs  # noqa: E402
import quad_viz as qv  # noqa: E402
import toolhead_cad as tc  # noqa: E402


def certify_and_export(
    gcode_path: Path,
    *,
    profile: str = "48v_45k",
    scale_mode: str = "auto",
    delta_mm: float = 1.5,
    overlap_mm: float = 0.30,
    out_dir: Path | None = None,
    auto_arrange: bool = False,
    emit_replay_html: bool = True,
    emit_p1s_sim: bool = False,
) -> dict:
    if not gcode_path.exists():
        raise FileNotFoundError(f"G-code file not found: {gcode_path}")

    # Load newest CAD toolhead (Rev 7.1 -> Rev 5.x -> Rev 4.0)
    latest = tc.load_latest_toolhead(prefer_rev5=True)
    if latest is not None:
        mesh, groups, tilt = latest
        collider = tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=tilt, design_tilt_deg=tilt))
    else:
        mesh = tc.generate_builtin_chc_xl_mesh()
        groups = []
        collider = tc.ToolheadCollider(mesh, tc.ToolheadConfig(tilt_deg=35.0, design_tilt_deg=0.0))

    scfg = qs.SplitterConfig(
        cx=128.0, cy=128.0, delta_mm=delta_mm, overlap_mm=overlap_mm,
        stagger_pattern="ortho-cycle", smart_crossover=True,
        auto_place=auto_arrange,
    )
    lines = qs._read_gcode_lines(gcode_path)
    parsed = qs.parse_gcode_file(lines, scfg)
    job = qs.split_gcode(parsed, scfg)

    sched_cfg = cs.preset_scheduler_config(profile, scale_mode=scale_mode)
    sched = cs.schedule_job(job, collider, sched_cfg)
    cs.apply_schedule_to_job(job, sched)

    ver = sched.verification
    st = sched.stats
    brief = st.get("user_brief", {})
    weld = st.get("seam_weld", {})

    stem = gcode_path.stem.replace(".gcode", "")
    dest_dir = out_dir if out_dir is not None else gcode_path.parent
    dest_dir.mkdir(parents=True, exist_ok=True)
    bundle_dir = dest_dir / f"{stem}_quad_bundle"
    qs.generate_quad_bundle(job, bundle_dir, schedule=sched)

    replay_path = None
    if emit_replay_html:
        sess = qv.VizSession()
        sess.source_name = gcode_path.name
        sess.parsed = parsed
        sess.job = job
        sess.cfg = job.config
        sess.toolhead_mesh = mesh
        sess.toolhead_groups = groups
        sess.collider = collider
        sess.schedule = sched
        sess.mesh3d_bytes = qv.pack_mesh3d_binary(job)
        sess.fullsim_mesh_bytes = qv.pack_full_print_mesh4d_binary(job, sched)
        sess.fullsim_info = sess.build_fullsim_info()
        sess.overview = qv.build_job_overview(job, gcode_path.name, False, st.get("schedule_elapsed_s", 0.0), raw_parsed=parsed)
        sess.collision_audit = {
            "verdict": ver["verdict"],
            "bed_clearance_pass": ver["bed_clearance_pass"],
            "safety_margin_mm": ver["safety_margin_mm"],
            "interlocked_crashes": ver["scheduled_crashes"],
            "interlocked_margin_warns": ver["scheduled_margin_warns"],
            "blind_crashes": ver["scheduled_crashes"],
            "min_interlocked_clearance_mm": ver["min_scheduled_clearance_mm"],
            "min_blind_clearance_mm": ver["min_scheduled_clearance_mm"],
            "layers_audited": ver["layers_verified"],
            "events": ver["events"],
        }
        replay_path = dest_dir / f"{stem}_4d_cad_replay.html"
        qv.export_static_studio_html(sess, replay_path, max_2d_layers=24)

    p1s_path = None
    if emit_p1s_sim:
        p1s_path = dest_dir / f"{stem}_p1s_sim.gcode"
        p1s_path.write_text(qs.generate_single_nozzle_sim(job), encoding="utf-8")

    # Prepend clean trust certificate header to plain .gcode files
    if gcode_path.suffix.lower() == ".gcode":
        cert = "\n".join([
            "; ==========================================================================",
            f"; QUADRINATOR COLLISION TRUST CERTIFICATE: {brief.get('trust_badge', ver['verdict'])}",
            f"; CAD Model       : {collider.static_metrics.get('model_name')}",
            f"; Strategy        : {brief.get('strategy_title', st.get('scale_mode'))} [{profile}]",
            f"; Print Time      : {st['scheduled_parallel_s']:.1f}s ({st['scheduled_speedup_x']:.2f}x speedup)",
            f"; CAD Verification: {ver['scheduled_crashes']} crashes | min clr {ver['min_scheduled_clearance_mm']:.2f} mm | arms >= {ver.get('min_cantilever_clearance_mm', 99.0):.1f} mm",
            f"; Seam Toughness  : {weld.get('seam_strength_grade', 'N/A')} (lap {weld.get('lap_joint_width_mm', 0):.1f} mm, weld dt {weld.get('median_weld_dt_s', 0):.1f}s)",
            f"; 4-Klipper Bundle: {bundle_dir.name}/ (q1..q4.gcode + manifest.json)",
            "; ==========================================================================",
            "",
        ])
        orig = gcode_path.read_text(encoding="utf-8", errors="replace")
        if "QUADRINATOR COLLISION TRUST CERTIFICATE" not in orig[:600]:
            gcode_path.write_text(cert + orig, encoding="utf-8")

    summary = {
        "verdict": ver["verdict"],
        "trust_badge": brief.get("trust_badge"),
        "crashes": ver["scheduled_crashes"],
        "min_clr_mm": ver["min_scheduled_clearance_mm"],
        "scale_mode": st["scale_mode"],
        "parallel_s": st["scheduled_parallel_s"],
        "speedup_x": st["scheduled_speedup_x"],
        "seam_grade": weld.get("seam_strength_grade"),
        "bundle_dir": str(bundle_dir),
        "replay_html": str(replay_path) if replay_path else None,
        "p1s_sim": str(p1s_path) if p1s_path else None,
    }
    print(json.dumps(summary, indent=2))
    return summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Quadrinator-Orca Collision Certification & Bundle Post-Processor")
    ap.add_argument("gcode", type=Path, help="Exported .gcode or .gcode.3mf path")
    ap.add_argument("--profile", default="48v_45k", choices=("slicer", "24v_30k", "48v_45k", "48v_60k"))
    ap.add_argument("--scale-mode", default="auto", choices=("auto", "small_speed", "balanced", "large_deterministic"))
    ap.add_argument("--delta", type=float, default=1.5, help="Stagger half-amplitude ±delta (mm); use 3.5 for large tough lap-joints")
    ap.add_argument("--overlap", type=float, default=0.30, help="Seam bead overlap (mm)")
    ap.add_argument("--out-dir", type=Path, default=None, help="Optional output directory for bundle and 4D replay HTML")
    ap.add_argument("--auto-arrange", action="store_true")
    ap.add_argument("--no-replay", action="store_true")
    ap.add_argument("--p1s-sim", action="store_true")
    args = ap.parse_args(argv)
    res = certify_and_export(
        args.gcode,
        profile=args.profile,
        scale_mode=args.scale_mode,
        delta_mm=args.delta,
        overlap_mm=args.overlap,
        out_dir=args.out_dir,
        auto_arrange=args.auto_arrange,
        emit_replay_html=not args.no_replay,
        emit_p1s_sim=args.p1s_sim,
    )
    return 0 if res["crashes"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
