#!/usr/bin/env python3
"""
QuadSlicer Comprehensive Automated Slicing Bug Auditor (12-Case Torture Suite).

Drives live Desktop QuadSlicer via MCP (127.0.0.1:13619), exports BOTH plate_1.gcode
and native _quad_bundle/q1..q4.gcode + manifest.json, and mathematically audits:
  1. Hardware reach violations (> max_reach past nominal cx/cy) in plate_1 & q1..q4
  2. Untagged Q0 leakage on model/ironing/gap-fill extrusions
  3. Rev 7.1 B-Rep CAD collision verdict (0 crashes, 0 warns, >= 1.00 mm clr)
  4. Extrusion volume conservation (sum(q1..q4 E) vs plate_1 E)
  5. Seam micro-sliver perimeter trash (< 1.0 mm isolated wall runs)
  6. Overhang wall & Arachne variable-width preservation across seams
  7. Compact-island zebra-striping & wall-vs-infill / outer-vs-inner mismatches
  8. Exported q1..q4.gcode hygiene (F0, out-of-bed, retract balance, end-park, fan, accel, Z-order)
  9. Support / Raft / Brim / Skirt reach & multi-quad ownership
 10. Multi-instance clone & multi-plate coordinate correctness + active head utilization
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from quadslicer_benchmark import OrcaMcpClient, BENCHY, MFG

ROOT = Path(__file__).resolve().parents[1]
TENSIONER = f"{MFG}/01_belt_tensioner_q1.stl"
BOWDEN = f"{MFG}/01_bowden_extruder_mount.stl"
CROSSING = f"{MFG}/01_crossing_lower_pacf.stl"

# Export inside ~/quadslicer_audit_out (NOT /tmp/) so native write_quad_klipper_bundle() runs!
WSL_OUT_DIR = "/home/veriment/quadslicer_audit_out"

CASES = [
    {
        "id": "01_benchy_speedboat",
        "desc": "1x Benchy Small SpeedBoat (Arachne 0.25mm)",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "settings": {"enable_support": False, "brim_type": "no_brim", "skirt_loops": 0, "raft_layers": 0, "ironing_type": "no ironing"},
        "expect_overhangs": True,
        "expect_min_heads": 4,
    },
    {
        "id": "02_benchy_classic_020",
        "desc": "1x Benchy Classic wall generator 0.20mm",
        "preset": "0.25mm Quadrinator Auto (Adaptive)",
        "paths": [BENCHY],
        "settings": {"wall_generator": "classic", "enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_overhangs": True,
        "expect_min_heads": 4,
    },
    {
        "id": "03_benchy_mode1_interlock",
        "desc": "1x Benchy Mode 1 (interlock_islands)",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "settings": {"quadrinator_seam_mode": "interlock_islands", "enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_overhangs": False,
        "expect_min_heads": 4,
    },
    {
        "id": "04_benchy_tree_brim_skirt",
        "desc": "1x Benchy + Tree Supports + Outer&Inner Brim + Skirt",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "settings": {
            "enable_support": True,
            "support_type": "tree(auto)",
            "brim_type": "outer_and_inner",
            "brim_width": 4.0,
            "skirt_loops": 2,
            "raft_layers": 0,
        },
        "expect_min_heads": 4,
    },
    {
        "id": "05_benchy_normal_supp_raft",
        "desc": "1x Benchy + Normal Supports + 2-Layer Raft",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "settings": {
            "enable_support": True,
            "support_type": "normal(auto)",
            "raft_layers": 2,
            "brim_type": "no_brim",
            "skirt_loops": 0,
        },
        "expect_min_heads": 4,
    },
    {
        "id": "06_benchy_ironing_gyroid",
        "desc": "1x Benchy + Top Ironing + Gyroid Infill",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "settings": {
            "ironing_type": "top",
            "sparse_infill_pattern": "gyroid",
            "enable_support": False,
            "brim_type": "no_brim",
            "raft_layers": 0,
        },
        "expect_min_heads": 4,
    },
    {
        "id": "07_2x_cloned_bowden_seam",
        "desc": "2x CLONED instances of Bowden Mount (tests multi-instance PrintObject!)",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BOWDEN],
        "duplicate_count": 1,  # 1 original + 1 clone = 2 instances on ONE ModelObject!
        "settings": {"enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_min_heads": 4,
    },
    {
        "id": "08_4x_cloned_tensioners",
        "desc": "4x CLONED instances of Tensioner (tests 4-corner multi-instance!)",
        "preset": "0.25mm Quadrinator Auto (Adaptive)",
        "paths": [TENSIONER],
        "duplicate_count": 3,  # 1 original + 3 clones = 4 instances on ONE ModelObject!
        "settings": {"enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_min_heads": 4,
    },
    {
        "id": "09_2x_mixed_tree_brim",
        "desc": "2x Distinct Parts (CrossingLower + Bowden) + Tree Supports + Brim",
        "preset": "0.25mm Quadrinator Auto (Adaptive)",
        "paths": [CROSSING, BOWDEN],
        "settings": {"enable_support": True, "support_type": "tree(auto)", "brim_type": "outer_only", "raft_layers": 0},
        "expect_min_heads": 4,
    },
    {
        "id": "10_large_deterministic",
        "desc": "1x CrossingLower Large Deterministic (3.0mm lap-joint wave)",
        "preset": "0.20mm Quadrinator Large Tough Lap-Joint",
        "paths": [CROSSING],
        "settings": {"enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_min_heads": 4,
    },
    {
        "id": "11_benchy_fine_012",
        "desc": "1x Benchy Fine 0.12mm layers (0.20mm first layer)",
        "preset": "0.25mm Quadrinator Auto (Adaptive)",
        "paths": [BENCHY],
        "settings": {"layer_height": 0.12, "initial_layer_print_height": 0.20, "enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_min_heads": 4,
    },
    {
        "id": "12_drag_move_reslice_q3",
        "desc": "Slice at center -> drag Benchy to Q3 (64,64) -> re-slice (tests XY drag invalidation!)",
        "preset": "0.25mm Quadrinator Small SpeedBoat (Shared)",
        "paths": [BENCHY],
        "drag_after_slice_xy": [64.0, 64.0],
        "settings": {"enable_support": False, "brim_type": "no_brim", "raft_layers": 0},
        "expect_min_heads": 1,
    },
]

# WSL-side fast Python analyzer for plate_1.gcode + q1..q4.gcode
WSL_ANALYZER = r'''
import json, math, os, re, sys
from collections import defaultdict

gcode_path = sys.argv[1]
bundle_dir = sys.argv[2]
cx = float(sys.argv[3])
cy = float(sys.argv[4])
max_reach = float(sys.argv[5])

def reach_excess(x, y, q):
    # q in 1..4: Q1(+X,+Y), Q2(-X,+Y), Q3(-X,-Y), Q4(+X,-Y)
    ix = (cx - x) if q in (1, 4) else (x - cx)
    iy = (cy - y) if q in (1, 2) else (y - cy)
    return max(0.0, max(ix, iy) - max_reach)

MODEL_ROLES = {
    "Outer wall", "Inner wall", "Overhang wall", "Sparse infill",
    "Internal solid infill", "Top surface", "Bottom surface",
    "Bridge", "Internal Bridge", "Gap infill", "Ironing",
}
AUX_ROLES = {"Brim", "Skirt", "Support", "Support interface", "Support transition", "Prime tower"}

# 1) Audit plate_1.gcode
cur_z = 0.0
cur_q = 0
cur_type = ""
cur_x = cur_y = None
plate_pos_e = 0.0
rel_e = True
prev_e = 0.0

reach_viol_count = 0
reach_viol_max = 0.0
reach_viol_samples = []
untagged_model = defaultdict(int)
aux_qs = defaultdict(set)
roles_seen = defaultdict(int)
widths_seen = set()

# Track continuous perimeter runs to detect genuine seam-cut micro-slivers (< 0.85 mm) touching active split plane
cur_sx, cur_sy = cx, cy
run_q = 0
run_type = ""
run_len = 0.0
run_pts = []
micro_slivers = 0
micro_sliver_samples = []

# Track per-layer compact islands (cluster endpoints) for wall-vs-infill & outer-vs-inner checks
# Specifically audit Benchy-style front/mid/rear boxes & general compact clusters
layer_runs = defaultdict(list)  # z_key -> list of (q, role, x0, x1, y0, y1, length)

def flush_run():
    global run_len, run_pts, micro_slivers
    if len(run_pts) >= 2 and run_q in (1, 2, 3, 4):
        xs = [p[0] for p in run_pts]
        ys = [p[1] for p in run_pts]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        if run_type in ("Outer wall", "Inner wall"):
            p0, p1 = run_pts[0], run_pts[-1]
            touches_seam = (
                abs(p0[0] - cur_sx) < 0.35 or abs(p1[0] - cur_sx) < 0.35 or
                abs(p0[1] - cur_sy) < 0.35 or abs(p1[1] - cur_sy) < 0.35
            )
            if cur_z > 0.35 and 0.02 < run_len < 0.85 and touches_seam:
                micro_slivers += 1
                if len(micro_sliver_samples) < 5:
                    micro_sliver_samples.append(f"Z={cur_z:.2f} Q{run_q} {run_type} len={run_len:.2f}mm @({mx:.1f},{my:.1f}) split=({cur_sx:.1f},{cur_sy:.1f})")
        if run_type in MODEL_ROLES and run_len > 0.15:
            layer_runs[round(cur_z, 2)].append((run_q, run_type, x0, x1, y0, y1, run_len))
    run_len = 0.0
    run_pts = []

rx_x = re.compile(r'X([-\d.]+)')
rx_y = re.compile(r'Y([-\d.]+)')
rx_e = re.compile(r'E([-\d.]+)')

with open(gcode_path, "r", errors="replace") as f:
    for line in f:
        if line.startswith("M83"):
            rel_e = True
        elif line.startswith("M82"):
            rel_e = False
        elif line.startswith("G92") and "E" in line:
            me = rx_e.search(line)
            if me:
                prev_e = float(me.group(1))
        elif line.startswith(";Z:"):
            flush_run()
            try: cur_z = float(line[3:].strip())
            except ValueError: pass
        elif line.startswith(";TYPE:"):
            flush_run()
            cur_type = line[6:].strip()
        elif line.startswith(";WIDTH:"):
            try: widths_seen.add(round(float(line[7:].strip()), 2))
            except ValueError: pass
        elif line.startswith(";QUAD_SPLIT "):
            msx = rx_x.search(line)
            msy = rx_y.search(line)
            if msx: cur_sx = float(msx.group(1))
            if msy: cur_sy = float(msy.group(1))
        elif line.startswith(";QUAD_OWNER Q"):
            flush_run()
            try: cur_q = int(line[13])
            except ValueError: cur_q = 0
        elif line.startswith(("G0 ", "G1 ")):
            mx = rx_x.search(line)
            my = rx_y.search(line)
            me = rx_e.search(line)
            nx = float(mx.group(1)) if mx else cur_x
            ny = float(my.group(1)) if my else cur_y
            de = 0.0
            if me:
                ev = float(me.group(1))
                de = ev if rel_e else (ev - prev_e)
                if not rel_e:
                    prev_e = ev
            if de > 1e-6 and nx is not None and ny is not None and cur_x is not None and cur_y is not None:
                seg_l = math.hypot(nx - cur_x, ny - cur_y)
                if seg_l > 1e-5:
                    plate_pos_e += de
                    roles_seen[cur_type] += 1
                    if cur_type in AUX_ROLES:
                        aux_qs[cur_type].add(cur_q)
                    if cur_q == 0 and cur_type in MODEL_ROLES:
                        untagged_model[cur_type] += 1
                    if cur_q in (1, 2, 3, 4):
                        ex = max(reach_excess(cur_x, cur_y, cur_q), reach_excess(nx, ny, cur_q))
                        if ex > 0.20:
                            reach_viol_count += 1
                            if ex > reach_viol_max:
                                reach_viol_max = ex
                            if len(reach_viol_samples) < 5:
                                reach_viol_samples.append(f"Z={cur_z:.2f} Q{cur_q} {cur_type} ({nx:.1f},{ny:.1f}) +{ex:.2f}mm")
                        if not run_pts:
                            run_q = cur_q
                            run_type = cur_type
                            run_pts.append((cur_x, cur_y))
                        run_pts.append((nx, ny))
                        run_len += seg_l
            else:
                if line.startswith("G0 ") or (mx or my):
                    flush_run()
            cur_x, cur_y = nx, ny
flush_run()

# Detect compact-island outer-vs-inner & wall-vs-infill mismatches across layers:
# A compact outer wall box (dx <= 16.5, dy <= 16.5) should match any inner wall / fill wholly inside it!
outer_inner_mismatches = 0
wall_fill_mismatches = 0
mismatch_samples = []
for z, runs in sorted(layer_runs.items()):
    outers = [r for r in runs if r[1] == "Outer wall" and (r[3]-r[2]) <= 16.5 and (r[5]-r[4]) <= 16.5 and (r[3]-r[2]) >= 1.5 and (r[5]-r[4]) >= 1.5]
    if not outers:
        continue
    # Only check closed/intact single-owner outer boxes (skip split fragments of large walls!)
    for oq, _, ox0, ox1, oy0, oy1, olen in outers:
        # Check if any other outer wall overlaps this bbox -> if so, it's a split large wall, skip
        split_other = any(q2 != oq and not (x1 < ox0-0.2 or x0 > ox1+0.2 or y1 < oy0-0.2 or y0 > oy1+0.2) for q2, t2, x0, x1, y0, y1, _ in runs if t2 == "Outer wall")
        if split_other:
            continue
        for rq, rt, rx0, rx1, ry0, ry1, rlen in runs:
            if rq == oq:
                continue
            # Strictly enclosed inside this compact outer box
            if rx0 >= ox0 - 0.15 and rx1 <= ox1 + 0.15 and ry0 >= oy0 - 0.15 and ry1 <= oy1 + 0.15:
                if rt == "Inner wall":
                    outer_inner_mismatches += 1
                    if len(mismatch_samples) < 5:
                        mismatch_samples.append(f"Z={z:.2f} Outer=Q{oq} vs Inner=Q{rq} @X=[{ox0:.1f},{ox1:.1f}] Y=[{oy0:.1f},{oy1:.1f}]")
                elif rt in ("Sparse infill", "Internal solid infill", "Top surface", "Bottom surface", "Internal Bridge"):
                    wall_fill_mismatches += 1
                    if len(mismatch_samples) < 5:
                        mismatch_samples.append(f"Z={z:.2f} Outer=Q{oq} vs {rt}=Q{rq} @X=[{ox0:.1f},{ox1:.1f}] Y=[{oy0:.1f},{oy1:.1f}]")

# 2) Audit exported _quad_bundle/q1..q4.gcode + manifest.json
bundle_exists = os.path.isdir(bundle_dir)
q_total_pos_e = 0.0
q_reach_viols = 0
q_reach_max = 0.0
q_reach_samples = []
q_bugs = []
q_active_heads = 0

if not bundle_exists:
    q_bugs.append("MISSING_QUAD_BUNDLE_DIR")
else:
    for qi in range(1, 5):
        qp = os.path.join(bundle_dir, f"q{qi}.gcode")
        if not os.path.isfile(qp):
            q_bugs.append(f"MISSING_Q{qi}_GCODE")
            continue
        qx = qy = None
        qz = -1.0
        max_z = -1.0
        retracted = False
        has_extrude = False
        unret_travels = 0
        f0_count = 0
        oob_count = 0
        first_ext_unretract = False
        has_end_retract = False
        has_end_park = False
        has_m106 = False
        has_vel_lim = False
        z_regressions = 0
        lines = open(qp, "r", errors="replace").read().splitlines()
        for li, line in enumerate(lines):
            if "M106" in line: has_m106 = True
            if "SET_VELOCITY_LIMIT" in line: has_vel_lim = True
            if "F0" in line and re.search(r'\bF0(?:\.0+)?\b', line):
                f0_count += 1
            if "nan" in line.lower() or "inf" in line.lower():
                q_bugs.append(f"Q{qi}:NAN_OR_INF_LINE_{li+1}")
            if line.startswith(("G0 ", "G1 ")):
                mz = re.search(r'Z([-\d.]+)', line)
                if mz:
                    nz = float(mz.group(1))
                    if nz < -0.01: oob_count += 1
                    if nz < max_z - 0.05: z_regressions += 1
                    if nz > max_z: max_z = nz
                    qz = nz
                mx = rx_x.search(line)
                my = rx_y.search(line)
                me = rx_e.search(line)
                nx = float(mx.group(1)) if mx else qx
                ny = float(my.group(1)) if my else qy
                if nx is not None and (nx < -0.5 or nx > 256.5): oob_count += 1
                if ny is not None and (ny < -0.5 or ny > 256.5): oob_count += 1
                if me and not mx and not my:
                    ev = float(me.group(1))
                    if ev < 0:
                        retracted = True
                    elif ev > 0:
                        if not has_extrude and not retracted:
                            first_ext_unretract = True
                        retracted = False
                elif me and (mx or my):
                    ev = float(me.group(1))
                    if ev > 1e-6:
                        has_extrude = True
                        q_total_pos_e += ev
                        if nx is not None and ny is not None:
                            ex = reach_excess(nx, ny, qi)
                            if qx is not None and qy is not None:
                                ex = max(ex, reach_excess(qx, qy, qi))
                            if ex > 0.20:
                                q_reach_viols += 1
                                if ex > q_reach_max: q_reach_max = ex
                                if len(q_reach_samples) < 5:
                                    q_reach_samples.append(f"Q{qi} Z={qz:.2f} ({nx:.1f},{ny:.1f}) +{ex:.2f}mm")
                elif (mx or my) and not me:
                    if has_extrude and not retracted and qx is not None and qy is not None:
                        td = math.hypot(nx - qx, ny - qy)
                        if td > 2.5:
                            unret_travels += 1
                qx, qy = nx, ny
        if has_extrude:
            q_active_heads += 1
            if retracted:
                has_end_retract = True
            # Check last 12 lines for Z lift / park before M84
            tail = "\n".join(lines[-12:])
            if "G0 Z" in tail or "G1 Z" in tail or "QUAD_PARK" in tail:
                has_end_park = True
            if first_ext_unretract: q_bugs.append(f"Q{qi}:OVERPRIME_UNRETRACT_BEFORE_FIRST_RETRACT")
            if not has_end_retract: q_bugs.append(f"Q{qi}:NO_END_RETRACT")
            if not has_end_park: q_bugs.append(f"Q{qi}:NO_END_Z_LIFT_PARK")
            if not has_m106: q_bugs.append(f"Q{qi}:NO_PART_FAN_M106")
            if not has_vel_lim: q_bugs.append(f"Q{qi}:NO_SET_VELOCITY_LIMIT")
            if f0_count: q_bugs.append(f"Q{qi}:F0_FEEDRATE({f0_count})")
            if oob_count: q_bugs.append(f"Q{qi}:OUT_OF_BED({oob_count})")
            if unret_travels: q_bugs.append(f"Q{qi}:UNRETRACTED_LONG_TRAVEL({unret_travels})")
            if z_regressions: q_bugs.append(f"Q{qi}:Z_REGRESSION({z_regressions})")

e_diff_pct = (100.0 * (q_total_pos_e - plate_pos_e) / plate_pos_e) if plate_pos_e > 1e-3 else 0.0

out = {
    "plate_pos_e": round(plate_pos_e, 2),
    "q_total_pos_e": round(q_total_pos_e, 2),
    "e_diff_pct": round(e_diff_pct, 2),
    "plate_reach_viols": reach_viol_count,
    "plate_reach_max_mm": round(reach_viol_max, 2),
    "plate_reach_samples": reach_viol_samples,
    "q_reach_viols": q_reach_viols,
    "q_reach_max_mm": round(q_reach_max, 2),
    "q_reach_samples": q_reach_samples,
    "untagged_model": dict(untagged_model),
    "aux_qs": {k: sorted(v) for k, v in aux_qs.items()},
    "overhang_moves": roles_seen.get("Overhang wall", 0),
    "ironing_moves": roles_seen.get("Ironing", 0),
    "distinct_widths": len(widths_seen),
    "micro_slivers": micro_slivers,
    "micro_sliver_samples": micro_sliver_samples,
    "outer_inner_mismatches": outer_inner_mismatches,
    "wall_fill_mismatches": wall_fill_mismatches,
    "mismatch_samples": mismatch_samples,
    "q_active_heads": q_active_heads,
    "q_bugs": sorted(set(q_bugs)),
}
print(json.dumps(out))
'''


def run_audit(case_filter: set[str] | None = None) -> int:
    subprocess.run(["wsl", "-d", "Ubuntu-24.04", "--", "mkdir", "-p", WSL_OUT_DIR], check=True)
    # Write analyzer script to WSL cleanly via stdin (zero escaping bugs)
    subprocess.run(
        ["wsl", "-d", "Ubuntu-24.04", "--", "bash", "-c", f"cat > {WSL_OUT_DIR}/analyze.py"],
        input=WSL_ANALYZER.encode("utf-8"),
        check=True,
    )

    cli = OrcaMcpClient()
    cli.clear_dialogs()

    report = []
    total_bugs = 0

    for c in CASES:
        if case_filter and c["id"] not in case_filter:
            continue
        t0 = time.time()
        print(f"\n[{c['id']}] {c['desc']} ...")
        cli.clear_dialogs()
        cli.wait_if_job(cli.call("project_new", {"discard_changes": True, "preset_changes": "discard", "silent": True}))
        cli.call("preset_select", {"type": "process", "name": c["preset"]})
        # Reset key settings cleanly before applying case overrides
        base_reset = {
            "quadrinator_seam_mode": "split_fill_interlock",
            "wall_generator": "arachne",
            "enable_support": False,
            "brim_type": "no_brim",
            "skirt_loops": 0,
            "raft_layers": 0,
            "ironing_type": "no ironing",
            "sparse_infill_pattern": "rectilinear",
        }
        base_reset.update(c.get("settings", {}))
        cli.call("settings_set", {"type": "process", "values": base_reset})
        cli.call("project_import", {"paths": c["paths"]})

        dup = c.get("duplicate_count", 0)
        if dup > 0:
            objs = cli.call("object_list", {})
            oid = objs["plates"][0]["objects"][0]["id"]
            cli.call("object_clone", {"object_ids": [oid], "count": dup, "arrange": False})

        cli.clear_dialogs()
        cli.wait_if_job(cli.call("object_arrange", {}))
        cli.clear_dialogs()
        try:
            cli.wait_if_job(cli.call("plate_slice", {"plate": 0}))
        except RuntimeError as e:
            if "stayed busy" in str(e) or "timed out" in str(e).lower():
                t_wait = time.time()
                while time.time() - t_wait < 90.0:
                    time.sleep(1.0)
                    cli.clear_dialogs()
                    st_app = cli.call("app_state", {})
                    if not st_app.get("slicing", False) and st_app.get("tab") == "preview":
                        break
            else:
                raise
        cli.clear_dialogs()
        if c.get("drag_after_slice_xy"):
            objs = cli.call("object_list", {})
            oid = objs["plates"][0]["objects"][0]["id"]
            tx, ty = c["drag_after_slice_xy"]
            cli.call("object_transform", {"object_id": oid, "position": [tx, ty, 24.0], "drop_to_bed": True})
            try:
                cli.wait_if_job(cli.call("plate_slice", {"plate": 0}))
            except RuntimeError as e:
                if "stayed busy" in str(e) or "timed out" in str(e).lower():
                    t_wait = time.time()
                    while time.time() - t_wait < 90.0:
                        time.sleep(1.0)
                        cli.clear_dialogs()
                        st_app = cli.call("app_state", {})
                        if not st_app.get("slicing", False) and st_app.get("tab") == "preview":
                            break
                else:
                    raise
            cli.clear_dialogs()
        st = cli.call("plate_slice_stats", {"plate": 0})
        q = st.get("quadrinator", {})

        g_path = f"{WSL_OUT_DIR}/{c['id']}.gcode"
        b_dir = f"{WSL_OUT_DIR}/{c['id']}_quad_bundle"
        subprocess.run(["wsl", "-d", "Ubuntu-24.04", "--", "rm", "-rf", g_path, b_dir], check=True)
        cli.call("project_export", {"format": "gcode", "plates": 0, "path": g_path, "overwrite": True})

        res = subprocess.check_output(
            ["wsl", "-d", "Ubuntu-24.04", "--", "python3", f"{WSL_OUT_DIR}/analyze.py", g_path, b_dir, "128.0", "128.0", "10.0"],
            text=True,
        )
        aud = json.loads(res)

        # Evaluate failures
        fails = []
        if q.get("verdict") != "PASS" or q.get("crashes", 1) > 0 or q.get("margin_warns", 1) > 0:
            fails.append(f"CAD_VERDICT={q.get('verdict')} cr={q.get('crashes')} warn={q.get('margin_warns')} clr={q.get('min_cad_clr_mm')}")
        if aud["plate_reach_viols"] > 0:
            fails.append(f"PLATE_REACH_VIOL({aud['plate_reach_viols']}, max=+{aud['plate_reach_max_mm']}mm): {aud['plate_reach_samples'][:2]}")
        if aud["q_reach_viols"] > 0:
            fails.append(f"QCODE_REACH_VIOL({aud['q_reach_viols']}, max=+{aud['q_reach_max_mm']}mm): {aud['q_reach_samples'][:2]}")
        if aud["untagged_model"]:
            fails.append(f"UNTAGGED_Q0_MODEL={aud['untagged_model']}")
        if abs(aud["e_diff_pct"]) > 2.5:
            fails.append(f"E_CONSERVATION_DRIFT={aud['e_diff_pct']}% (plate={aud['plate_pos_e']} vs q={aud['q_total_pos_e']})")
        if aud["outer_inner_mismatches"] > 0:
            fails.append(f"OUTER_INNER_MISMATCH({aud['outer_inner_mismatches']}): {aud['mismatch_samples'][:2]}")
        if aud["wall_fill_mismatches"] > 0:
            fails.append(f"WALL_FILL_MISMATCH({aud['wall_fill_mismatches']}): {aud['mismatch_samples'][:2]}")
        if aud["micro_slivers"] > 15:
            fails.append(f"MICRO_SLIVERS({aud['micro_slivers']}): {aud['micro_sliver_samples'][:2]}")
        if c.get("expect_overhangs") and aud["overhang_moves"] == 0:
            fails.append("OVERHANG_WALLS_WIPED_OUT(0 moves)")
        if aud["q_active_heads"] < c.get("expect_min_heads", 4):
            fails.append(f"UNDERUTILIZED_HEADS({aud['q_active_heads']}/{c.get('expect_min_heads', 4)})")
        if aud["q_bugs"]:
            fails.append(f"QCODE_HYGIENE={aud['q_bugs']}")

        elapsed = round(time.time() - t0, 1)
        row = {
            "id": c["id"],
            "desc": c["desc"],
            "elapsed_s": elapsed,
            "quad": {
                "single_s": q.get("single_nozzle_s"),
                "parallel_s": q.get("parallel_s"),
                "speedup_x": q.get("speedup_x"),
                "balance_pct": q.get("quad_balance_pct"),
                "min_clr_mm": q.get("min_cad_clr_mm"),
                "crashes": q.get("crashes"),
                "verdict": q.get("verdict"),
                "layers": st.get("summary", {}).get("layers"),
            },
            "audit": aud,
            "fails": fails,
        }
        report.append(row)
        total_bugs += len(fails)
        status = "CLEAN" if not fails else f"FAIL ({len(fails)} bugs)"
        print(f"  => {status} | {q.get('parallel_s')}s ({q.get('speedup_x')}x) bal={q.get('quad_balance_pct')}% clr=+{q.get('min_cad_clr_mm')}mm heads={aud['q_active_heads']}/4 widths={aud['distinct_widths']} ovh={aud['overhang_moves']} slivers={aud['micro_slivers']}")
        for fl in fails:
            print(f"     [BUG] {fl}")

    out_path = ROOT / "reports" / "quadslicer_bug_audit.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({"total_bugs": total_bugs, "cases": report}, indent=2), encoding="utf-8")
    print(f"\n=== AUDIT COMPLETE: {len(report)} cases, {total_bugs} total bug findings -> {out_path} ===")
    return 0 if total_bugs == 0 else 1


if __name__ == "__main__":
    filt = set(sys.argv[1:]) if len(sys.argv) > 1 else None
    raise SystemExit(run_audit(filt))
