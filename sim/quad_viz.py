#!/usr/bin/env python3
"""Quadrinator Interactive 3D + 2D G-code Visualizer & Live Seam Studio.

A zero-dependency local web application (Python stdlib HTTP server + WebGL 3D +
HTML5 Canvas 2D + Live 4-Nozzle Parallel & P1S Single-Nozzle Playback) built
specifically to inspect Quadrinator `.gcode` / Bambu `.gcode.3mf` splits:
  - 60 FPS WebGL 3D full-part viewer across all layers (Q1-Q4 color, Feature/Wave-Pier,
    and Hardware Reach Audit heatmap) with real-time layer range scrubbing.
  - Precision 2D Layer Inspector with Layer L-1 ghost support overlay (verify Tier-1
    solid-rib bridge anchoring!), sinusoidal wave-support piers, staggered split planes,
    ±max_reach corridor, and live animated 4-nozzle parallel vs P1S single-nozzle playback.
  - Live sidebar parameter tuning (drag-and-drop upload, Re-Split in ~2-5s using cached
    ParsedGcode, one-click export of P1S-ready `.gcode.3mf` or 4-Klipper bundle `.zip`).

Usage:
    py sim/quad_viz.py reports/benchy_p1s_test/3dbenchy_input.gcode.3mf
    py sim/quad_viz.py --port 8765
"""

from __future__ import annotations

import argparse
import base64
import gc
import io
import json
import math
import struct
import sys
import tempfile
import threading
import time
import traceback
import urllib.parse
import webbrowser
import zipfile
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import collision_scheduler as cs
import quad_splitter as qs
import toolhead_cad as tc
try:
    import orca_bridge as ob
except Exception:
    ob = None  # type: ignore


# ---------------------------------------------------------------------------
# Kind Encoding for Compact GPU WebGL 3D Mesh Buffer
# ---------------------------------------------------------------------------
# Per vertex: float32 x, y, z, layer_f, meta_f  (5 float32 = 20 bytes/vertex, 40 bytes/segment)
# meta_f encodes: quad (1..4) + 8 * kind + 64 * violation (0 or 1)
#   kind: 0=Normal, 1=IntactBridge, 2=RibAnchoredBridge, 3=WavePierBridge/Midair,
#         4=Overhang, 5=WavePierSupport
KIND_NORMAL = 0
KIND_BRIDGE = 1
KIND_RIB_BRIDGE = 2
KIND_CHASM_BRIDGE = 3
KIND_OVERHANG = 4
KIND_WAVE_PIER = 5


def _path_kind_code(p: qs.ExtrusionPath) -> int:
    r = p.protection_reason
    if r == "WAVE_PIER":
        return KIND_WAVE_PIER
    if r in ("WAVE_PIER_BRIDGE", "MIDAIR_STITCH"):
        return KIND_CHASM_BRIDGE
    if r.startswith("RIB_ANCHORED"):
        return KIND_RIB_BRIDGE
    if r in ("BRIDGE", "INTERNAL_BRIDGE"):
        return KIND_BRIDGE
    if r == "OVERHANG_WALL":
        return KIND_OVERHANG
    return KIND_NORMAL


def pack_mesh3d_binary(job: qs.SplitJobResult) -> bytes:
    """Pack all 3D toolpath segments into a compact little-endian Float32 buffer for WebGL."""
    max_reach = job.config.max_reach_mm + 1e-4
    n_segs = sum(len(p.segments) for sl in job.layers for q in (1, 2, 3, 4) for p in sl.quad_paths[q])
    buf = bytearray(n_segs * 40)
    pack_into = struct.Struct("<ffffffffff").pack_into
    off = 0
    for sl in job.layers:
        lf = float(sl.layer_idx)
        for q in (1, 2, 3, 4):
            for p in sl.quad_paths[q]:
                kind = _path_kind_code(p)
                viol = 1 if p.max_intrusion_mm > max_reach else 0
                meta = float(q + 8 * kind + 64 * viol)
                for s in p.segments:
                    pack_into(buf, off, s.x0, s.y0, s.z, lf, meta, s.x1, s.y1, s.z, lf, meta)
                    off += 40
    return bytes(buf)


def pack_full_print_mesh4d_binary(job: qs.SplitJobResult, sched: cs.ScheduleJobResult) -> bytes:
    """Pack EVERY continuous global-clock extrusion segment `(x, y, z, t_start, meta)` across
    the full print (20 bytes/vertex, identical layout to `mesh3d`) for single-draw-call 60 FPS
    GPU Full-Print Simulation — supporting both Layer-Synced and ±1..3-Layer Async Corner-Z!
    """
    max_reach = job.config.max_reach_mm + 1e-4
    # Map (round(z, 3), q, path_idx) -> meta so Feature & Reach Audit color modes work in 4D too!
    meta_lookup: dict[tuple[float, int, int], float] = {}
    for sl in job.layers:
        zk = round(sl.z, 3)
        for q in (1, 2, 3, 4):
            for pi, p in enumerate(sl.quad_paths[q]):
                kind = _path_kind_code(p)
                viol = 1 if p.max_intrusion_mm > max_reach else 0
                meta_lookup[(zk, q, pi)] = float(q + 8 * kind + 64 * viol)

    n_segs = sum(1 for q in (1, 2, 3, 4) for m in sched.global_moves.get(q, ()) if m.extrude)
    buf = bytearray(n_segs * 40)
    pack_into = struct.Struct("<ffffffffff").pack_into
    off = 0
    for q in (1, 2, 3, 4):
        default_meta = float(q)
        for m in sched.global_moves.get(q, ()):
            if not m.extrude:
                continue
            meta = meta_lookup.get((round(m.z, 3), q, m.path_idx), default_meta)
            t_start = float(m.t0)
            t_end = float(max(m.t0, m.t1))
            pack_into(buf, off, m.x0, m.y0, m.z, t_start, meta, m.x1, m.y1, m.z, t_end, meta)
            off += 40
    return bytes(buf)


def build_layer_detail_json(
    job: qs.SplitJobResult,
    layer_idx: int,
    sched_layer: Optional[cs.ScheduledLayer] = None,
) -> dict[str, Any]:
    """Serialize full lossless 2D layer geometry + Layer L-1 ghost support + playback paths."""
    sl = job.layers[layer_idx]
    prev_sl = job.layers[layer_idx - 1] if layer_idx > 0 else None
    cfg = job.config

    paths_out: list[dict[str, Any]] = []
    all_x: list[float] = []
    all_y: list[float] = []

    for q in (1, 2, 3, 4):
        for p in sl.quad_paths[q]:
            pts = [[round(p.segments[0].x0, 3), round(p.segments[0].y0, 3)]]
            all_x.append(p.segments[0].x0)
            all_y.append(p.segments[0].y0)
            for s in p.segments:
                pts.append([round(s.x1, 3), round(s.y1, 3)])
                all_x.append(s.x1)
                all_y.append(s.y1)
            avg_f = sum(s.feedrate for s in p.segments) / max(1, len(p.segments))
            paths_out.append(
                {
                    "q": q,
                    "type": p.feature_type,
                    "kind": _path_kind_code(p),
                    "protected": p.is_protected,
                    "reason": p.protection_reason,
                    "yield_neighbors": p.yield_neighbors,
                    "yield_reason": p.yield_reason,
                    "intrusion_mm": round(p.max_intrusion_mm, 3),
                    "violation": p.max_intrusion_mm > cfg.max_reach_mm + 1e-4,
                    "start_cut": p.start_is_cut,
                    "end_cut": p.end_is_cut,
                    "e_mm": round(p.total_e, 4),
                    "len_mm": round(p.total_length, 3),
                    "feed_mm_s": round(max(1.0, avg_f / 60.0), 1),
                    "pts": pts,
                }
            )

    # Layer L-1 ghost support segments (so user can verify Tier-1 solid-rib landing!)
    prev_ghost: list[list[list[float]]] = []
    if layer_idx > 0:
        for pp in job.parsed.layers[layer_idx - 1].paths:
            gpts = [[round(pp.segments[0].x0, 2), round(pp.segments[0].y0, 2)]]
            for s in pp.segments:
                gpts.append([round(s.x1, 2), round(s.y1, 2)])
            prev_ghost.append(gpts)

    bbox = [min(all_x), min(all_y), max(all_x), max(all_y)] if all_x else [0.0, 0.0, 256.0, 256.0]
    out: dict[str, Any] = {
        "layer": sl.layer_idx,
        "z": round(sl.z, 3),
        "layer_height": round(sl.layer_height, 3),
        "x_split": round(sl.x_split, 3),
        "y_split": round(sl.y_split, 3),
        "dx_stagger": round(sl.dx_stagger, 3),
        "dy_stagger": round(sl.dy_stagger, 3),
        "prev_x_split": round(prev_sl.x_split, 3) if prev_sl else None,
        "prev_y_split": round(prev_sl.y_split, 3) if prev_sl else None,
        "seam_cuts": sl.seam_cuts,
        "bridges_protected": sl.bridges_protected,
        "internal_bridges_protected": sl.internal_bridges_protected,
        "overhangs_protected": sl.overhangs_protected,
        "bridges_rib_anchored": sl.bridges_rib_anchored,
        "bridges_wave_pier_split": sl.bridges_wave_pier_split,
        "bridges_midair_stitched": sl.bridges_midair_stitched,
        "wave_pier_paths": sl.wave_pier_paths,
        "cut_points": [[round(x, 3), round(y, 3), ax] for x, y, ax in sl.cut_points],
        "bbox": [round(v, 3) for v in bbox],
        "paths": paths_out,
        "prev_ghost": prev_ghost,
    }
    if sched_layer is not None:
        # Attach exact synchronized 4-head zero-ooze schedule for collision-free 3D/2D playback!
        q_idx_map: dict[int, int] = {1: 0, 2: 0, 3: 0, 4: 0}
        for po in paths_out:
            qq = po["q"]
            qi = q_idx_map[qq]
            q_idx_map[qq] += 1
            if qi < len(sched_layer.quad_path_times[qq]):
                ta, tb = sched_layer.quad_path_times[qq][qi]
                po["sched_t0"] = round(ta, 4)
                po["sched_t1"] = round(tb, 4)
                po["tactic"] = sched_layer.quad_path_tactics[qq][qi]
        out["sched_duration_s"] = round(sched_layer.duration_s, 4)
        out["sched_park_xy"] = {str(q): [round(sched_layer.park_xy[q][0], 2), round(sched_layer.park_xy[q][1], 2)] for q in (1, 2, 3, 4)}
        out["sched_moves"] = {
            str(q): [
                [round(m.t0, 4), round(m.t1, 4), round(m.x0, 2), round(m.y0, 2), round(m.x1, 2), round(m.y1, 2), 1 if m.extrude else 0, m.kind]
                for m in sched_layer.quad_moves[q]
            ]
            for q in (1, 2, 3, 4)
        }
    return out


def build_job_overview(
    job: qs.SplitJobResult,
    source_name: str,
    is_3mf: bool,
    elapsed_s: float,
    raw_parsed: Optional[qs.ParsedGcode] = None,
) -> dict[str, Any]:
    """Build lightweight metadata + per-layer table + interesting jump layers."""
    cfg = job.config
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    layers_meta: list[dict[str, Any]] = []

    first_rib: Optional[int] = None
    first_wave_split: Optional[int] = None
    first_wave_pier: Optional[int] = None
    first_bridge: Optional[int] = None
    worst_viol_layer: Optional[int] = None
    worst_viol_mm = 0.0

    for sl in job.layers:
        zs.append(sl.z)
        max_intr = 0.0
        n_viol = 0
        q_cnts = []
        for q in (1, 2, 3, 4):
            q_cnts.append(len(sl.quad_paths[q]))
            for p in sl.quad_paths[q]:
                b = p.bbox
                xs.extend((b[0], b[2]))
                ys.extend((b[1], b[3]))
                if p.max_intrusion_mm > max_intr:
                    max_intr = p.max_intrusion_mm
                if p.max_intrusion_mm > cfg.max_reach_mm + 1e-4:
                    n_viol += 1

        if first_bridge is None and (sl.bridges_protected > 0 or sl.internal_bridges_protected > 0):
            first_bridge = sl.layer_idx
        if first_rib is None and sl.bridges_rib_anchored > 0:
            first_rib = sl.layer_idx
        if first_wave_split is None and sl.bridges_wave_pier_split > 0:
            first_wave_split = sl.layer_idx
        if first_wave_pier is None and sl.wave_pier_paths > 0:
            first_wave_pier = sl.layer_idx
        if max_intr > worst_viol_mm and n_viol > 0:
            worst_viol_mm = max_intr
            worst_viol_layer = sl.layer_idx

        layers_meta.append(
            {
                "layer": sl.layer_idx,
                "z": round(sl.z, 3),
                "x_split": round(sl.x_split, 2),
                "y_split": round(sl.y_split, 2),
                "cuts": sl.seam_cuts,
                "bridges": sl.bridges_protected + sl.internal_bridges_protected,
                "rib": sl.bridges_rib_anchored,
                "wave_split": sl.bridges_wave_pier_split,
                "wave_piers": sl.wave_pier_paths,
                "midair": sl.bridges_midair_stitched,
                "overhangs": sl.overhangs_protected,
                "max_intr": round(max_intr, 2),
                "violations": n_viol,
                "q_counts": q_cnts,
            }
        )

    part_bbox = [
        round(min(xs), 2) if xs else 98.0,
        round(min(ys), 2) if ys else 110.0,
        round(max(xs), 2) if xs else 158.0,
        round(max(ys), 2) if ys else 142.0,
        round(min(zs), 2) if zs else 0.0,
        round(max(zs), 2) if zs else 20.0,
    ]
    part_center = [
        round(0.5 * (part_bbox[0] + part_bbox[2]), 2),
        round(0.5 * (part_bbox[1] + part_bbox[3]), 2),
    ]
    raw_part_center = list(part_center)
    if raw_parsed is not None and raw_parsed.layers:
        rxs: list[float] = []
        rys: list[float] = []
        for lyr in raw_parsed.layers:
            for pa in lyr.paths:
                b = pa.bbox
                rxs.extend((b[0], b[2]))
                rys.extend((b[1], b[3]))
        if rxs and rys:
            raw_part_center = [round(0.5 * (min(rxs) + max(rxs)), 2), round(0.5 * (min(rys) + max(rys)), 2)]

    jumps: list[dict[str, Any]] = [{"label": "L0 (Base)", "layer": 0}]
    if len(job.layers) > 1:
        jumps.append({"label": "L1 (Stagger)", "layer": 1})
    if first_bridge is not None and first_bridge not in (0, 1):
        jumps.append({"label": f"L{first_bridge} (Intact Bridge)", "layer": first_bridge})
    if first_rib is not None:
        jumps.append({"label": f"L{first_rib} (Rib Anchor)", "layer": first_rib})
    if first_wave_pier is not None:
        jumps.append({"label": f"L{first_wave_pier} (Wave Pier)", "layer": first_wave_pier})
    if first_wave_split is not None:
        jumps.append({"label": f"L{first_wave_split} (Chasm Bridge)", "layer": first_wave_split})
    if worst_viol_layer is not None:
        jumps.append({"label": f"L{worst_viol_layer} (Max Intrusion)", "layer": worst_viol_layer})
    # Also add the highest bridge layer (e.g. Benchy cabin roof!)
    last_bridge = next(
        (sl.layer_idx for sl in reversed(job.layers) if (sl.bridges_protected + sl.bridges_rib_anchored + sl.bridges_wave_pier_split) > 0),
        None,
    )
    if last_bridge is not None and all(j["layer"] != last_bridge for j in jumps):
        jumps.append({"label": f"L{last_bridge} (Top Bridge)", "layer": last_bridge})

    return {
        "source_name": source_name,
        "is_3mf": is_3mf,
        "split_elapsed_s": round(elapsed_s, 2),
        "config": {
            "cx": cfg.cx,
            "cy": cfg.cy,
            "delta_mm": cfg.delta_mm,
            "overlap_mm": cfg.overlap_mm,
            "flow_fade": cfg.flow_fade,
            "wipe_mm": cfg.wipe_mm,
            "max_reach_mm": cfg.max_reach_mm,
            "bridge_reach_policy": cfg.bridge_reach_policy,
            "unbacked_bridge_policy": cfg.unbacked_bridge_policy,
            "wave_amplitude_mm": cfg.wave_amplitude_mm,
            "wave_z_gap_mm": cfg.wave_z_gap_mm,
            "protect_internal_bridges": cfg.protect_internal_bridges,
            "protect_overhangs": cfg.protect_overhangs,
            "seam_delay_s": cfg.seam_delay_s,
            "stagger_pattern": cfg.stagger_pattern,
            "smart_crossover": cfg.smart_crossover,
            "auto_place": cfg.auto_place,
        },
        "part_bbox": part_bbox,
        "part_center": part_center,
        "raw_part_center": raw_part_center,
        "stats": job.stats,
        "jumps": jumps,
        "layers": layers_meta,
    }


# ---------------------------------------------------------------------------
# Stateful Server Session (Caches ParsedGcode for Fast Live Re-Splitting)
# ---------------------------------------------------------------------------

class VizSession:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.source_path: Optional[Path] = None
        self.source_name: str = ""
        self.source_bytes: Optional[bytes] = None
        self.is_3mf: bool = False
        self.raw_model_bytes: Optional[bytes] = None
        self.raw_model_name: str = ""
        self.orca_seam_mode: str = "interlock_islands"
        self.orca_preset: str = "speedboat"
        self.orca_info: Optional[dict[str, Any]] = None
        self.parsed: Optional[qs.ParsedGcode] = None
        self.job: Optional[qs.SplitJobResult] = None
        self.mesh3d_bytes: bytes = b""
        self.overview: Optional[dict[str, Any]] = None
        self.cfg: qs.SplitterConfig = qs.SplitterConfig(
            delta_mm=1.5,
            overlap_mm=0.3,
            flow_fade=True,
            wipe_mm=1.0,
            max_reach_mm=10.0,
            bridge_reach_policy="smart",
            unbacked_bridge_policy="midair-stitch",
            stagger_pattern="ortho-cycle",
            smart_crossover=True,
            auto_place=False,
        )
        # 3D Toolhead CAD & Collision State: auto-load live Mechanical Rev 5.x B-Rep export
        # (fallback to Rev 4.0 or built-in parametric CHC XL if export missing).
        latest_cad = tc.load_latest_toolhead(prefer_rev5=True)
        if latest_cad is not None:
            self.toolhead_mesh, self.toolhead_groups, cad_tilt = latest_cad
            self.toolhead_cfg = tc.ToolheadConfig(
                tilt_deg=cad_tilt, design_tilt_deg=cad_tilt, safety_margin_mm=1.0, num_z_slabs=32
            )
        else:
            self.toolhead_mesh = tc.generate_builtin_chc_xl_mesh()
            self.toolhead_groups: list[dict[str, Any]] = []
            self.toolhead_cfg = tc.ToolheadConfig(tilt_deg=35.0, design_tilt_deg=0.0, safety_margin_mm=1.0, num_z_slabs=32)
        self.collider: tc.ToolheadCollider = tc.ToolheadCollider(self.toolhead_mesh, self.toolhead_cfg)
        self.collision_audit: Optional[dict[str, Any]] = None
        self.schedule: Optional[cs.ScheduleJobResult] = None
        self.hardware_profile: str = "48v_45k"
        self.async_z_pipeline: bool = True
        self.scale_mode: str = "auto"
        self.fullsim_mesh_bytes: bytes = b""
        self.fullsim_info: Optional[dict[str, Any]] = None
        self.progress_msg: str = ""
        self.progress_state: dict[str, Any] = {"active": False, "pct": 0.0, "stage": "", "msg": "", "t0": 0.0}

    def _set_progress(self, msg: str, pct: float = 0.0, stage: str = "", t0: Optional[float] = None) -> None:
        self.progress_msg = msg
        if not msg:
            self.progress_state = {"active": False, "pct": 0.0, "stage": "", "msg": "", "t0": 0.0}
        else:
            prev_t0 = self.progress_state.get("t0", 0.0)
            st_t0 = t0 if t0 is not None else (prev_t0 if prev_t0 > 0.0 else time.perf_counter())
            self.progress_state = {
                "active": True,
                "pct": round(max(0.0, min(100.0, float(pct))), 1),
                "stage": stage,
                "msg": msg,
                "t0": st_t0,
            }

    def get_progress_json(self) -> dict[str, Any]:
        st = self.progress_state
        if not st.get("active"):
            return {"active": False, "pct": 0.0, "stage": "", "msg": "", "elapsed_s": 0.0}
        el = max(0.0, time.perf_counter() - float(st.get("t0") or time.perf_counter()))
        return {
            "active": True,
            "pct": st["pct"],
            "stage": st["stage"],
            "msg": st["msg"],
            "elapsed_s": round(el, 1),
        }

    def _apply_split_patch_unlocked(self, patch: dict[str, Any]) -> None:
        c = self.cfg
        if "cx" in patch: c.cx = float(patch["cx"])
        if "cy" in patch: c.cy = float(patch["cy"])
        if "delta_mm" in patch: c.delta_mm = max(0.0, float(patch["delta_mm"]))
        if "overlap_mm" in patch: c.overlap_mm = max(0.0, float(patch["overlap_mm"]))
        if "flow_fade" in patch: c.flow_fade = bool(patch["flow_fade"])
        if "wipe_mm" in patch: c.wipe_mm = max(0.0, float(patch["wipe_mm"]))
        if "max_reach_mm" in patch: c.max_reach_mm = max(0.5, float(patch["max_reach_mm"]))
        if "bridge_reach_policy" in patch: c.bridge_reach_policy = str(patch["bridge_reach_policy"])
        if "unbacked_bridge_policy" in patch: c.unbacked_bridge_policy = str(patch["unbacked_bridge_policy"])
        if "wave_amplitude_mm" in patch: c.wave_amplitude_mm = max(0.2, float(patch["wave_amplitude_mm"]))
        if "wave_z_gap_mm" in patch: c.wave_z_gap_mm = max(0.0, float(patch["wave_z_gap_mm"]))
        if "protect_internal_bridges" in patch: c.protect_internal_bridges = bool(patch["protect_internal_bridges"])
        if "protect_overhangs" in patch: c.protect_overhangs = bool(patch["protect_overhangs"])
        if "seam_delay_s" in patch: c.seam_delay_s = max(0.0, float(patch["seam_delay_s"]))
        if "stagger_pattern" in patch: c.stagger_pattern = str(patch["stagger_pattern"])
        if "smart_crossover" in patch: c.smart_crossover = bool(patch["smart_crossover"])
        if "auto_place" in patch: c.auto_place = bool(patch["auto_place"])
        if "orca_seam_mode" in patch: self.orca_seam_mode = str(patch["orca_seam_mode"])
        if "orca_preset" in patch: self.orca_preset = str(patch["orca_preset"])

    def _slice_raw_model_unlocked(self, t0: float, pct_start: float, pct_end: float, stage: str) -> list[str]:
        if ob is None or not ob.is_available():
            raise RuntimeError(
                "Quadrinator-Orca C++ binary not found in WSL2 Ubuntu-24.04. "
                "Drop a sliced .gcode / .gcode.3mf or build Quadrinator-Orca first."
            )
        assert self.raw_model_bytes is not None
        opts = ob.OrcaSliceOptions(
            seam_mode=self.orca_seam_mode,
            cx=self.cfg.cx,
            cy=self.cfg.cy,
            delta_mm=self.cfg.delta_mm,
            stagger_pattern=self.cfg.stagger_pattern,
            max_reach_mm=self.cfg.max_reach_mm,
            overlap_mm=self.cfg.overlap_mm,
            preset=self.orca_preset,
            arrange=True,
        )
        gcode_text, info = ob.slice_model_bytes(
            self.raw_model_bytes,
            self.raw_model_name,
            opts=opts,
            progress_cb=lambda m, f: self._set_progress(m, pct_start + (pct_end - pct_start) * f, stage, t0=t0),
        )
        self.orca_info = info
        return gcode_text.splitlines()

    def _apply_cad_patch_unlocked(self, patch: dict[str, Any]) -> None:
        rebuild = False
        if patch.get("reset_rev7"):
            rev7 = tc.load_actual_rev7_toolhead()
            if rev7 is not None:
                self.toolhead_mesh, self.toolhead_groups, rev7_tilt = rev7
                self.toolhead_cfg.design_tilt_deg = rev7_tilt
                self.toolhead_cfg.tilt_deg = rev7_tilt
                self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                self.toolhead_cfg.scale = 1.0
                rebuild = True
        elif patch.get("reset_rev5"):
            rev5 = tc.load_actual_rev5_toolhead()
            if rev5 is not None:
                self.toolhead_mesh, self.toolhead_groups, rev5_tilt = rev5
                self.toolhead_cfg.design_tilt_deg = rev5_tilt
                self.toolhead_cfg.tilt_deg = rev5_tilt
                self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                self.toolhead_cfg.scale = 1.0
                rebuild = True
        elif patch.get("reset_rev4"):
            rev4 = tc.load_actual_rev4_toolhead()
            if rev4 is not None:
                self.toolhead_mesh, self.toolhead_groups, rev4_tilt = rev4
                self.toolhead_cfg.design_tilt_deg = rev4_tilt
                self.toolhead_cfg.tilt_deg = rev4_tilt
                self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                self.toolhead_cfg.scale = 1.0
                rebuild = True
        elif patch.get("reset_builtin"):
            self.toolhead_mesh = tc.generate_builtin_chc_xl_mesh()
            self.toolhead_groups = []
            self.toolhead_cfg.design_tilt_deg = 0.0
            self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
            self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
            self.toolhead_cfg.scale = 1.0
            rebuild = True
        c = self.toolhead_cfg
        if "tilt_deg" in patch:
            nv = max(0.0, min(60.0, float(patch["tilt_deg"])))
            if abs(nv - c.tilt_deg) > 1e-4:
                c.tilt_deg = nv
                rebuild = True
        if "safety_margin_mm" in patch:
            nv = max(0.0, min(20.0, float(patch["safety_margin_mm"])))
            if abs(nv - c.safety_margin_mm) > 1e-4:
                c.safety_margin_mm = nv
                rebuild = True
        if "scale" in patch:
            nv = max(0.001, float(patch["scale"]))
            if abs(nv - c.scale) > 1e-4:
                c.scale = nv
                rebuild = True
        if "tip_offset_mm" in patch and len(patch["tip_offset_mm"]) == 3:
            nt = tuple(float(v) for v in patch["tip_offset_mm"])
            if nt != c.tip_offset_mm:
                c.tip_offset_mm = nt  # type: ignore
                rebuild = True
        if "pre_rot_deg" in patch and len(patch["pre_rot_deg"]) == 3:
            nr = tuple(float(v) for v in patch["pre_rot_deg"])
            if nr != c.pre_rot_deg:
                c.pre_rot_deg = nr  # type: ignore
                rebuild = True
        if "hardware_profile" in patch:
            self.hardware_profile = str(patch["hardware_profile"])
        if "async_z_pipeline" in patch:
            self.async_z_pipeline = bool(patch["async_z_pipeline"])
        if "scale_mode" in patch:
            self.scale_mode = str(patch["scale_mode"])
        if rebuild:
            self._set_progress("Rebuilding 3D Toolhead Z-Slab Collider...", 2.0, "CAD")
            self.collider = tc.ToolheadCollider(self.toolhead_mesh, c)

    def _run_avoidance_unlocked(self, t0: float, pct_start: float = 0.0, pct_end: float = 100.0, stage_sched: str = "SCHEDULE & VERIFY", stage_pack: str = "PACK 4D") -> dict[str, Any]:
        # Release previous schedule/mesh buffers before allocating (prevents OOM on 3x/4x models!)
        self.schedule = None
        self.fullsim_mesh_bytes = b""
        self.fullsim_info = None
        gc.collect()
        sched_cfg = cs.preset_scheduler_config(
            self.hardware_profile,
            async_z_pipeline=self.async_z_pipeline,
            scale_mode=self.scale_mode,
        )
        pack_cut = pct_start + 0.90 * (pct_end - pct_start)
        self._set_progress(f"Scheduling Zero-Ooze Avoidance [{self.hardware_profile}]...", pct_start, stage_sched, t0=t0)
        self.schedule = cs.schedule_job(
            self.job, self.collider, sched_cfg,
            progress_cb=lambda m, f: self._set_progress(m, pct_start + (pack_cut - pct_start) * f, stage_sched, t0=t0),
        )
        self._set_progress("Applying schedule & packing 3D / 4D WebGL buffers...", pack_cut, stage_pack, t0=t0)
        cs.apply_schedule_to_job(self.job, self.schedule)
        self.mesh3d_bytes = pack_mesh3d_binary(self.job)
        self._set_progress("Packing 4D Full-Print GPU mesh...", pack_cut + 0.5 * (pct_end - pack_cut), stage_pack, t0=t0)
        self.fullsim_mesh_bytes = pack_full_print_mesh4d_binary(self.job, self.schedule)
        self.fullsim_info = self.build_fullsim_info()
        v = self.schedule.verification
        self.collision_audit = {
            "verdict": v["verdict"],
            "bed_clearance_pass": v["bed_clearance_pass"],
            "safety_margin_mm": v["safety_margin_mm"],
            "interlocked_crashes": v["scheduled_crashes"],
            "interlocked_margin_warns": v["scheduled_margin_warns"],
            "blind_crashes": v["scheduled_crashes"],
            "min_interlocked_clearance_mm": v["min_scheduled_clearance_mm"],
            "min_blind_clearance_mm": v["min_scheduled_clearance_mm"],
            "layers_audited": v["layers_verified"],
            "events": v["events"],
        }
        self.overview = build_job_overview(self.job, self.source_name, self.is_3mf, time.perf_counter() - t0, raw_parsed=self.parsed)
        self._set_progress("Complete", 100.0, "DONE", t0=t0)
        return {"overview": self.overview, "toolhead": self.toolhead_info_json()}

    def build_fullsim_info(self) -> Optional[dict[str, Any]]:
        if self.schedule is None:
            return None
        payload = cs.pack_full_print_sim_payload(self.schedule, collider=self.collider)
        payload["verdict"] = self.schedule.verification["verdict"]
        payload["crashes"] = self.schedule.verification["scheduled_crashes"]
        payload["min_clr_mm"] = self.schedule.verification["min_scheduled_clearance_mm"]
        payload["stats"] = self.schedule.stats
        return payload

    def toolhead_info_json(self) -> dict[str, Any]:
        c = self.toolhead_cfg
        return {
            "metrics": self.collider.static_metrics,
            "footprints": self.collider.footprints_json(),
            "groups": self.toolhead_groups,
            "config": {
                "tilt_deg": c.tilt_deg,
                "design_tilt_deg": c.design_tilt_deg,
                "tip_offset_mm": list(c.tip_offset_mm),
                "pre_rot_deg": list(c.pre_rot_deg),
                "scale": c.scale,
                "safety_margin_mm": c.safety_margin_mm,
                "hardware_profile": self.hardware_profile,
                "async_z_pipeline": self.async_z_pipeline,
                "scale_mode": self.scale_mode,
            },
            "audit": self.collision_audit,
            "avoidance": (
                {**self.schedule.stats, "verdict": self.schedule.verification["verdict"], "crashes": self.schedule.verification["scheduled_crashes"], "min_clr_mm": self.schedule.verification["min_scheduled_clearance_mm"]}
                if self.schedule is not None else None
            ),
            "has_fullsim": self.fullsim_info is not None and len(self.fullsim_mesh_bytes) > 0,
        }

    def arrange_plate_models(
        self,
        items: list[tuple[str, bytes]],
        *,
        clone_count: int = 1,
        patch: Optional[dict[str, Any]] = None,
    ) -> dict[str, Any]:
        """Smart-arrange 1 or N raw STL/OBJ models (centering 1 part for Q1-Q4 balance OR
        assigning N parts to dedicated seam-isolated quadrants), export a combined plate STL,
        slice via Quadrinator-Orca C++ (`arrange=False` to preserve exact placement!), and run
        Rev 7.1 CAD collision avoidance + 4D sim.
        """
        import auto_arrange as aa
        with self.lock:
            t0 = time.perf_counter()
            if patch:
                self._apply_split_patch_unlocked(patch)
                self._apply_cad_patch_unlocked(patch)
            self._set_progress("Profiling parts for Smart Quadrant Arrange...", 4.0, "ARRANGE", t0=t0)
            parts: list[aa.PartInput] = []
            pid = 0
            for fname, raw_b in items:
                mesh = tc.load_cad_bytes(raw_b, fname)
                for ci in range(max(1, clone_count)):
                    nm = f"{Path(fname).stem}_{ci+1}" if clone_count > 1 else Path(fname).stem
                    parts.append(aa.profile_mesh_part(mesh, part_id=pid, name=nm))
                    pid += 1
            acfg = aa.ArrangeConfig(
                bed_x=self.cfg.bed_x, bed_y=self.cfg.bed_y,
                cx=self.cfg.cx, cy=self.cfg.cy,
                seam_clearance_mm=max(6.0, self.cfg.delta_mm + 4.5),
            )
            plan = aa.arrange_parts(parts, acfg)
            with tempfile.TemporaryDirectory(prefix="quad_plate_") as td:
                plate_stl = Path(td) / "arranged_plate.stl"
                aa.export_arranged_plate_stl(parts, plan, plate_stl)
                plate_bytes = plate_stl.read_bytes()
            self.raw_model_bytes = plate_bytes
            self.raw_model_name = f"arranged_{len(parts)}parts.stl"
            self.source_name = self.raw_model_name
            self.is_3mf = False
            if ob is not None and ob.is_available():
                opts = ob.OrcaSliceOptions(
                    seam_mode=self.orca_seam_mode,
                    scale_mode=self.scale_mode if self.scale_mode != "manual" else "auto",
                    cx=self.cfg.cx, cy=self.cfg.cy,
                    delta_mm=self.cfg.delta_mm,
                    stagger_pattern=self.cfg.stagger_pattern,
                    max_reach_mm=self.cfg.max_reach_mm,
                    overlap_mm=self.cfg.overlap_mm,
                    preset=self.orca_preset,
                    arrange=False,  # Preserve our exact Quadrinator quadrant packing!
                )
                gcode_text, info = ob.slice_model_bytes(
                    plate_bytes, self.raw_model_name, opts=opts,
                    progress_cb=lambda m, f: self._set_progress(m, 10.0 + 28.0 * f, "ORCA C++ SLICE", t0=t0),
                )
                self.orca_info = info
                lines = gcode_text.splitlines()
                self._set_progress("Parsing Native C++ Quad G-code...", 40.0, "PARSE", t0=t0)
                self.parsed = qs.parse_gcode_file(lines, self.cfg)
                self.job = qs.split_gcode(self.parsed, self.cfg)
                out = self._run_avoidance_unlocked(t0, pct_start=45.0, pct_end=100.0)
                out["arrange_plan"] = plan.to_dict()
                return out
            self._set_progress("", 0.0, "")
            return {"arrange_plan": plan.to_dict(), "sliced": False}

    def load_toolhead_bytes(self, data: bytes, filename: str, auto_tip: bool = True) -> dict[str, Any]:
        with self.lock:
            mesh = tc.load_cad_bytes(data, filename)
            self.toolhead_mesh = mesh
            self.toolhead_groups = []
            self.toolhead_cfg.design_tilt_deg = 0.0
            if auto_tip:
                self.toolhead_cfg.tip_offset_mm = tc.auto_detect_tip_offset(mesh)
            self.collider = tc.ToolheadCollider(self.toolhead_mesh, self.toolhead_cfg)
            self.collision_audit = None
            self.schedule = None
            self.fullsim_mesh_bytes = b""
            self.fullsim_info = None
            return self.toolhead_info_json()

    def update_toolhead_config(self, patch: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            if patch.get("reset_rev7"):
                rev7 = tc.load_actual_rev7_toolhead()
                if rev7 is not None:
                    self.toolhead_mesh, self.toolhead_groups, rev7_tilt = rev7
                    self.toolhead_cfg.design_tilt_deg = rev7_tilt
                    self.toolhead_cfg.tilt_deg = rev7_tilt
                    self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.scale = 1.0
            elif patch.get("reset_rev5"):
                rev5 = tc.load_actual_rev5_toolhead()
                if rev5 is not None:
                    self.toolhead_mesh, self.toolhead_groups, rev5_tilt = rev5
                    self.toolhead_cfg.design_tilt_deg = rev5_tilt
                    self.toolhead_cfg.tilt_deg = rev5_tilt
                    self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.scale = 1.0
            elif patch.get("reset_rev4"):
                rev4 = tc.load_actual_rev4_toolhead()
                if rev4 is not None:
                    self.toolhead_mesh, self.toolhead_groups, rev4_tilt = rev4
                    self.toolhead_cfg.design_tilt_deg = rev4_tilt
                    self.toolhead_cfg.tilt_deg = rev4_tilt
                    self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                    self.toolhead_cfg.scale = 1.0
            elif patch.get("reset_builtin"):
                self.toolhead_mesh = tc.generate_builtin_chc_xl_mesh()
                self.toolhead_groups = []
                self.toolhead_cfg.design_tilt_deg = 0.0
                self.toolhead_cfg.tip_offset_mm = (0.0, 0.0, 0.0)
                self.toolhead_cfg.pre_rot_deg = (0.0, 0.0, 0.0)
                self.toolhead_cfg.scale = 1.0
            c = self.toolhead_cfg
            if "tilt_deg" in patch:
                c.tilt_deg = max(0.0, min(60.0, float(patch["tilt_deg"])))
            if "safety_margin_mm" in patch:
                c.safety_margin_mm = max(0.0, min(20.0, float(patch["safety_margin_mm"])))
            if "scale" in patch:
                c.scale = max(0.001, float(patch["scale"]))
            if "tip_offset_mm" in patch and len(patch["tip_offset_mm"]) == 3:
                c.tip_offset_mm = tuple(float(v) for v in patch["tip_offset_mm"])  # type: ignore
            if "pre_rot_deg" in patch and len(patch["pre_rot_deg"]) == 3:
                c.pre_rot_deg = tuple(float(v) for v in patch["pre_rot_deg"])  # type: ignore
            if "hardware_profile" in patch:
                self.hardware_profile = str(patch["hardware_profile"])
            if "async_z_pipeline" in patch:
                self.async_z_pipeline = bool(patch["async_z_pipeline"])
            if "scale_mode" in patch:
                self.scale_mode = str(patch["scale_mode"])
            self.collider = tc.ToolheadCollider(self.toolhead_mesh, c)
            self.collision_audit = None
            self.schedule = None
            self.fullsim_mesh_bytes = b""
            self.fullsim_info = None
            return self.toolhead_info_json()

    def run_collision_audit(self) -> dict[str, Any]:
        with self.lock:
            if self.job is None:
                raise RuntimeError("No G-code loaded yet.")
            if self.schedule is not None:
                v = self.schedule.verification
                self.collision_audit = {
                    "verdict": v["verdict"],
                    "bed_clearance_pass": v["bed_clearance_pass"],
                    "safety_margin_mm": v["safety_margin_mm"],
                    "interlocked_crashes": v["scheduled_crashes"],
                    "interlocked_margin_warns": v["scheduled_margin_warns"],
                    "blind_crashes": v["scheduled_crashes"],
                    "min_interlocked_clearance_mm": v["min_scheduled_clearance_mm"],
                    "min_blind_clearance_mm": v["min_scheduled_clearance_mm"],
                    "layers_audited": v["layers_verified"],
                    "events": v["events"],
                }
            else:
                self.collision_audit = tc.audit_job_collisions(self.job, self.collider, sample_dt_s=0.10)
            return self.toolhead_info_json()

    def run_collision_avoidance(
        self,
        hardware_profile: Optional[str] = None,
        async_z_pipeline: Optional[bool] = None,
        smart_crossover: Optional[bool] = None,
    ) -> dict[str, Any]:
        with self.lock:
            if self.job is None or self.parsed is None:
                raise RuntimeError("No G-code loaded yet.")
            t0 = time.perf_counter()
            if hardware_profile is not None:
                self.hardware_profile = str(hardware_profile)
            if async_z_pipeline is not None:
                self.async_z_pipeline = bool(async_z_pipeline)
            if smart_crossover is not None and bool(smart_crossover) != self.cfg.smart_crossover:
                self.cfg.smart_crossover = bool(smart_crossover)
                self.job = None
                self.mesh3d_bytes = b""
                gc.collect()
                self._set_progress(f"Splitting {len(self.parsed.layers)} layers...", 2.0, "STAGE 1/3 · SPLIT", t0=t0)
                self.job = qs.split_gcode(
                    self.parsed, self.cfg,
                    progress_cb=lambda m, f: self._set_progress(m, 2.0 + 23.0 * f, "STAGE 1/3 · SPLIT", t0=t0),
                )
                pct0 = 25.0
            else:
                pct0 = 0.0
            try:
                return self._run_avoidance_unlocked(t0, pct_start=pct0, pct_end=100.0, stage_sched="AVOIDANCE & CAD PROOF", stage_pack="PACK 4D MESH")
            finally:
                self._set_progress("")

    def process_all(self, patch: dict[str, Any]) -> dict[str, Any]:
        """One-click combined post-processing: update all split + CAD params -> (re-slice if raw CAD) -> split -> zero-ooze avoid -> 4D sim."""
        with self.lock:
            if self.parsed is None and self.raw_model_bytes is None:
                raise RuntimeError("No G-code or CAD model loaded yet.")
            t0 = time.perf_counter()
            try:
                old_orca_key = (
                    self.orca_seam_mode, self.orca_preset,
                    self.cfg.cx, self.cfg.cy, self.cfg.delta_mm,
                    self.cfg.stagger_pattern, self.cfg.max_reach_mm, self.cfg.overlap_mm,
                )
                self._apply_split_patch_unlocked(patch)
                self._apply_cad_patch_unlocked(patch)
                new_orca_key = (
                    self.orca_seam_mode, self.orca_preset,
                    self.cfg.cx, self.cfg.cy, self.cfg.delta_mm,
                    self.cfg.stagger_pattern, self.cfg.max_reach_mm, self.cfg.overlap_mm,
                )
                self.job = None
                self.mesh3d_bytes = b""
                self.schedule = None
                self.fullsim_mesh_bytes = b""
                self.fullsim_info = None
                gc.collect()
                split_start = 1.0
                if self.raw_model_bytes is not None and (self.parsed is None or new_orca_key != old_orca_key):
                    self.parsed = None
                    lines = self._slice_raw_model_unlocked(t0, 1.0, 22.0, "STAGE 1/4 · ORCA C++ SLICE")
                    self._set_progress(f"Parsing {len(lines):,} native C++ G-code lines...", 22.0, "STAGE 2/4 · PARSE & SPLIT", t0=t0)
                    self.parsed = qs.parse_gcode_file(
                        lines, self.cfg,
                        progress_cb=lambda m, f: self._set_progress(m, 22.0 + 6.0 * f, "STAGE 2/4 · PARSE & SPLIT", t0=t0),
                    )
                    del lines
                    gc.collect()
                    split_start = 28.0
                self._set_progress(f"Splitting {len(self.parsed.layers)} layers (Q1–Q4)...", split_start, "STAGE 1/3 · SPLIT" if split_start < 5.0 else "STAGE 2/4 · PARSE & SPLIT", t0=t0)
                self.job = qs.split_gcode(
                    self.parsed, self.cfg,
                    progress_cb=lambda m, f: self._set_progress(
                        m, split_start + (36.0 - split_start) * f if split_start >= 5.0 else (1.0 + 24.0 * f),
                        "STAGE 2/4 · PARSE & SPLIT" if split_start >= 5.0 else "STAGE 1/3 · SPLIT", t0=t0,
                    ),
                )
                av_start = 36.0 if split_start >= 5.0 else 25.0
                return self._run_avoidance_unlocked(t0, pct_start=av_start, pct_end=100.0, stage_sched="STAGE 2/3 · AVOID & PROOF" if split_start < 5.0 else "STAGE 3/4 · AVOID & PROOF", stage_pack="STAGE 3/3 · PACK 4D" if split_start < 5.0 else "STAGE 4/4 · PACK 4D")
            finally:
                self._set_progress("")

    def load_file(self, path: Path, cfg: Optional[qs.SplitterConfig] = None) -> dict[str, Any]:
        raw = path.read_bytes()
        return self.load_bytes(raw, path.name, cfg=cfg, source_path=path)

    def load_bytes(
        self,
        raw: bytes,
        filename: str,
        cfg: Optional[qs.SplitterConfig] = None,
        source_path: Optional[Path] = None,
        run_avoidance: bool = False,
        patch: Optional[dict[str, Any]] = None,
    ) -> dict[str, Any]:
        with self.lock:
            t0 = time.perf_counter()
            try:
                # Explicitly free previous model buffers BEFORE decoding/parsing giant 3x/4x models!
                self.parsed = None
                self.job = None
                self.schedule = None
                self.mesh3d_bytes = b""
                self.fullsim_mesh_bytes = b""
                self.fullsim_info = None
                self.collision_audit = None
                self.source_bytes = None
                self.raw_model_bytes = None
                self.raw_model_name = ""
                self.orca_info = None
                gc.collect()

                if cfg is not None:
                    self.cfg = cfg
                if patch:
                    self._apply_split_patch_unlocked(patch)
                    self._apply_cad_patch_unlocked(patch)

                self.source_name = filename
                self.source_bytes = raw
                self.source_path = source_path
                fname_low = filename.lower()
                self.is_3mf = raw[:4] == b"PK\x03\x04" or fname_low.endswith(".3mf")
                is_raw_cad = fname_low.endswith((".stl", ".obj", ".step", ".stp"))

                self._set_progress(f"Reading {filename}...", 1.0, "STAGE 1/4 · PARSE", t0=t0)
                sliced_via_orca = False
                if is_raw_cad:
                    self.raw_model_bytes = raw
                    self.raw_model_name = filename
                    self.is_3mf = False
                    lines = self._slice_raw_model_unlocked(t0, 1.0, 26.0 if run_avoidance else 48.0, "STAGE 1/5 · ORCA C++ SLICE")
                    sliced_via_orca = True
                elif self.is_3mf:
                    with zipfile.ZipFile(io.BytesIO(raw), "r") as zf:
                        g_entries = sorted(n for n in zf.namelist() if n.lower().endswith(".gcode"))
                        if not g_entries:
                            # Un-sliced 3MF model -> slice natively with Quadrinator-Orca C++!
                            self.raw_model_bytes = raw
                            self.raw_model_name = filename
                            self.is_3mf = False
                            lines = self._slice_raw_model_unlocked(t0, 1.0, 26.0 if run_avoidance else 48.0, "STAGE 1/5 · ORCA C++ SLICE")
                            sliced_via_orca = True
                        else:
                            lines = zf.read(g_entries[0]).decode("utf-8", errors="replace").splitlines()
                else:
                    lines = raw.decode("utf-8", errors="replace").splitlines()

                parse_start = (26.0 if run_avoidance else 48.0) if sliced_via_orca else 2.0
                parse_end = (33.0 if run_avoidance else 65.0) if sliced_via_orca else (10.0 if run_avoidance else 30.0)
                split_end = (42.0 if run_avoidance else 92.0) if sliced_via_orca else (30.0 if run_avoidance else 90.0)
                st_parse = "STAGE 2/5 · PARSE" if sliced_via_orca else ("STAGE 1/4 · PARSE" if run_avoidance else "STAGE 1/2 · PARSE")
                st_split = "STAGE 3/5 · NATIVE QUADS" if sliced_via_orca else ("STAGE 2/4 · SPLIT" if run_avoidance else "STAGE 2/2 · SPLIT")
                self._set_progress(f"Parsing {len(lines):,} G-code lines...", parse_start, st_parse, t0=t0)
                self.parsed = qs.parse_gcode_file(
                    lines, self.cfg,
                    progress_cb=lambda m, f: self._set_progress(m, parse_start + (parse_end - parse_start) * f, st_parse, t0=t0),
                )
                del lines
                gc.collect()
                self._set_progress(f"Building Q1–Q4 toolpaths ({len(self.parsed.layers)} layers)...", parse_end, st_split, t0=t0)
                self.job = qs.split_gcode(
                    self.parsed, self.cfg,
                    progress_cb=lambda m, f: self._set_progress(m, parse_end + (split_end - parse_end) * f, st_split, t0=t0),
                )
                if self.orca_info is not None:
                    self.job.stats["orca_bridge"] = dict(self.orca_info)
                if run_avoidance:
                    return self._run_avoidance_unlocked(t0, pct_start=split_end, pct_end=100.0, stage_sched="STAGE 4/5 · AVOID & PROOF" if sliced_via_orca else "STAGE 3/4 · AVOID & PROOF", stage_pack="STAGE 5/5 · PACK 4D" if sliced_via_orca else "STAGE 4/4 · PACK 4D")
                self._set_progress("Packing 3D WebGL mesh...", 92.0, "PACK 3D", t0=t0)
                self.mesh3d_bytes = pack_mesh3d_binary(self.job)
                self.overview = build_job_overview(self.job, self.source_name, self.is_3mf, time.perf_counter() - t0, raw_parsed=self.parsed)
                return self.overview
            finally:
                self._set_progress("")

    def resplit(self, patch: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            if self.parsed is None and self.raw_model_bytes is None:
                raise RuntimeError("No G-code or CAD file loaded yet.")
            t0 = time.perf_counter()
            try:
                old_orca_key = (
                    self.orca_seam_mode, self.orca_preset,
                    self.cfg.cx, self.cfg.cy, self.cfg.delta_mm,
                    self.cfg.stagger_pattern, self.cfg.max_reach_mm, self.cfg.overlap_mm,
                )
                self._apply_split_patch_unlocked(patch)
                new_orca_key = (
                    self.orca_seam_mode, self.orca_preset,
                    self.cfg.cx, self.cfg.cy, self.cfg.delta_mm,
                    self.cfg.stagger_pattern, self.cfg.max_reach_mm, self.cfg.overlap_mm,
                )
                self.job = None
                self.mesh3d_bytes = b""
                self.collision_audit = None
                self.schedule = None
                self.fullsim_mesh_bytes = b""
                self.fullsim_info = None
                gc.collect()
                sp0 = 2.0
                if self.raw_model_bytes is not None and (self.parsed is None or new_orca_key != old_orca_key):
                    self.parsed = None
                    lines = self._slice_raw_model_unlocked(t0, 2.0, 50.0, "ORCA C++ SLICE")
                    self.parsed = qs.parse_gcode_file(
                        lines, self.cfg,
                        progress_cb=lambda m, f: self._set_progress(m, 50.0 + 18.0 * f, "PARSE", t0=t0),
                    )
                    del lines
                    gc.collect()
                    sp0 = 68.0
                self._set_progress(f"Splitting {len(self.parsed.layers)} layers...", sp0, "SPLIT ONLY", t0=t0)
                self.job = qs.split_gcode(
                    self.parsed, self.cfg,
                    progress_cb=lambda m, f: self._set_progress(m, sp0 + (88.0 - sp0) * f, "SPLIT ONLY", t0=t0),
                )
                if self.orca_info is not None:
                    self.job.stats["orca_bridge"] = dict(self.orca_info)
                self._set_progress("Packing 3D WebGL mesh...", 90.0, "PACK 3D", t0=t0)
                self.mesh3d_bytes = pack_mesh3d_binary(self.job)
                self.overview = build_job_overview(self.job, self.source_name, self.is_3mf, time.perf_counter() - t0, raw_parsed=self.parsed)
                return self.overview
            finally:
                self._set_progress("")

    def get_layer(self, idx: int) -> dict[str, Any]:
        with self.lock:
            if self.job is None:
                raise RuntimeError("No G-code file loaded.")
            idx = max(0, min(len(self.job.layers) - 1, idx))
            sc_l = self.schedule.layers[idx] if (self.schedule is not None and idx < len(self.schedule.layers)) else None
            return build_layer_detail_json(self.job, idx, sched_layer=sc_l)

    def export_p1s_bytes(self, force_plain_gcode: bool = False) -> tuple[bytes, str, str]:
        with self.lock:
            if self.job is None:
                raise RuntimeError("No G-code file loaded.")
            sim_text = qs.generate_single_nozzle_sim(self.job)
            stem = Path(self.source_name).stem
            if stem.lower().endswith(".gcode"):
                stem = stem[:-6]
            if self.is_3mf and self.source_bytes is not None and not force_plain_gcode:
                with tempfile.TemporaryDirectory() as td:
                    src_tmp = Path(td) / "src.gcode.3mf"
                    out_tmp = Path(td) / "out.gcode.3mf"
                    src_tmp.write_bytes(self.source_bytes)
                    qs.write_gcode_3mf(src_tmp, sim_text, out_tmp)
                    return out_tmp.read_bytes(), f"{stem}_quad_sim.gcode.3mf", "application/octet-stream"
            return sim_text.encode("utf-8"), f"{stem}_quad_sim.gcode", "text/plain; charset=utf-8"

    def export_bundle_zip(self) -> tuple[bytes, str]:
        with self.lock:
            if self.job is None:
                raise RuntimeError("No G-code file loaded.")
            stem = Path(self.source_name).stem
            if stem.lower().endswith(".gcode"):
                stem = stem[:-6]
            with tempfile.TemporaryDirectory() as td:
                bdir = Path(td) / "bundle"
                written = qs.generate_quad_bundle(self.job, bdir, schedule=self.schedule)
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                    for p in written.values():
                        zf.write(p, arcname=p.name)
                return buf.getvalue(), f"{stem}_quad_bundle.zip"


# ---------------------------------------------------------------------------
# Minimal Dark Engineering Web Application UI (Zero External Dependencies)
# ---------------------------------------------------------------------------

INDEX_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Quadrinator G-Code Visualizer & Seam Studio</title>
<style>
  :root {
    --bg: #121212;
    --panel: #1a1a1a;
    --header: #222222;
    --border: #333333;
    --text: #e4e4e4;
    --muted: #9a9a9a;
    --accent: #f26c1d;
    --accent-dim: #d95a11;
    --q1: #f26c1d;
    --q2: #2ec4b6;
    --q3: #e6b800;
    --q4: #a78bfa;
    --pier: #22c55e;
    --rib: #38bdf8;
    --err: #ef4444;
  }
  * { box-sizing: border-box; }
  html, body {
    margin: 0; height: 100%; background: var(--bg); color: var(--text);
    font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
    font-size: 12.5px; overflow: hidden;
  }
  body { display: flex; flex-direction: column; }

  /* Compact top bar */
  header {
    background: var(--header); border-bottom: 1px solid var(--border);
    padding: 0 12px; height: 42px; display: flex; align-items: center; gap: 14px;
    flex-shrink: 0;
  }
  .brand {
    font-weight: 700; letter-spacing: 0.5px; border-left: 3px solid var(--accent);
    padding-left: 8px; white-space: nowrap;
  }
  .tabs { display: flex; height: 100%; gap: 2px; }
  .tab {
    background: transparent; color: var(--muted); border: none; border-bottom: 2px solid transparent;
    padding: 0 12px; height: 100%; cursor: pointer; font-size: 12.5px; font-weight: 600;
  }
  .tab:hover { color: var(--text); }
  .tab.active { color: var(--text); border-bottom-color: var(--accent); background: #1c1c1c; }
  .hdr-right { margin-left: auto; display: flex; align-items: center; gap: 8px; }
  .file-chip {
    font-family: Consolas, monospace; font-size: 11.5px; color: var(--muted);
    background: #161616; border: 1px solid var(--border); border-radius: 2px;
    padding: 3px 8px; max-width: 260px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap;
  }

  button, select, input[type="number"] {
    background: var(--panel); color: var(--text); border: 1px solid var(--border);
    border-radius: 2px; padding: 4px 8px; font-size: 12px; font-family: inherit;
  }
  button { cursor: pointer; }
  button:hover { border-color: var(--accent); }
  button.primary { background: var(--accent-dim); border-color: var(--accent); color: #fff; font-weight: 600; }
  button.primary:hover { background: var(--accent); }
  button.sm { padding: 2px 7px; font-size: 11.5px; }
  select:focus, input:focus { outline: none; border-color: var(--accent); }
  input[type="range"] { accent-color: var(--accent); margin: 0; }
  input[type="checkbox"] { accent-color: var(--accent); margin: 0; }

  /* Main layout */
  .workspace {
    flex: 1; display: grid; grid-template-columns: 280px 1fr 270px;
    min-height: 0; overflow: hidden;
  }
  .sidebar {
    background: var(--panel); border-right: 1px solid var(--border);
    padding: 10px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px;
  }
  .sidebar-right { border-right: none; border-left: 1px solid var(--border); }

  .sec { border: 1px solid var(--border); border-radius: 2px; background: #151515; }
  .sec-h {
    background: var(--header); border-bottom: 1px solid var(--border);
    padding: 5px 8px; font-size: 11px; font-weight: 700; text-transform: uppercase;
    letter-spacing: 0.5px; color: var(--muted); display: flex; justify-content: space-between; align-items: center;
  }
  .sec-b { padding: 8px; display: flex; flex-direction: column; gap: 6px; }

  .row { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .row label { color: var(--muted); font-size: 12px; }
  .row input[type="number"] { width: 74px; text-align: right; font-family: Consolas, monospace; padding: 2px 5px; }
  .row select { width: 122px; font-size: 11.5px; padding: 2px 5px; }
  .chk { display: flex; align-items: center; gap: 6px; color: var(--muted); cursor: pointer; user-select: none; }

  .kv { display: grid; grid-template-columns: 1fr auto; gap: 3px 8px; line-height: 1.45; }
  .kv .k { color: var(--muted); }
  .kv .v { font-family: Consolas, monospace; text-align: right; }

  .badge {
    display: inline-block; padding: 1px 6px; border-radius: 2px;
    font-family: Consolas, monospace; font-size: 11px; font-weight: 600;
    border: 1px solid var(--border);
  }
  .badge.pass { border-color: var(--pier); color: var(--pier); }
  .badge.warn { border-color: var(--err); color: var(--err); }

  .swatch { display: inline-block; width: 11px; height: 3px; margin-right: 6px; vertical-align: middle; }

  /* Center viewport */
  .viewport {
    position: relative; background: var(--bg); display: flex; flex-direction: column;
    min-width: 0; min-height: 0; overflow: hidden;
  }
  .subbar {
    background: #181818; border-bottom: 1px solid var(--border);
    padding: 5px 10px; display: flex; align-items: center; gap: 8px; flex-wrap: wrap;
    flex-shrink: 0;
  }
  .canvas-stage { flex: 1; position: relative; min-height: 0; overflow: hidden; }
  canvas.view { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }
  .hidden { display: none !important; }

  /* Drop overlay */
  #dropOverlay {
    position: fixed; inset: 0; background: rgba(18, 18, 18, 0.88);
    border: 2px dashed var(--accent); z-index: 999; display: none;
    align-items: center; justify-content: center; flex-direction: column; gap: 8px;
    font-size: 16px; font-weight: 600; color: var(--accent);
  }
  #busyOverlay {
    position: absolute; inset: 0; background: rgba(18, 18, 18, 0.78);
    z-index: 40; display: none; align-items: center; justify-content: center;
  }
  .busy-card {
    width: 420px; max-width: 90%; background: #1a1a1a; border: 1px solid #333333;
    border-radius: 2px; padding: 14px 16px; display: flex; flex-direction: column; gap: 8px;
  }
  .busy-top {
    display: flex; align-items: center; justify-content: space-between; gap: 10px;
    font-family: Consolas, monospace; font-size: 11px; color: #9a9a9a; text-transform: uppercase;
  }
  .busy-pct { color: var(--accent); font-size: 13px; font-weight: 700; }
  .busy-msg {
    font-family: Consolas, monospace; font-size: 12px; color: #e5e5e5;
    white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
  }
  .busy-track {
    width: 100%; height: 6px; background: #262626; border: 1px solid #333333;
    border-radius: 1px; overflow: hidden;
  }
  .busy-fill {
    height: 100%; width: 0%; background: var(--accent);
    transition: width 180ms linear;
  }
  .busy-meta {
    display: flex; justify-content: space-between; font-family: Consolas, monospace;
    font-size: 11px; color: #8a8a8a;
  }

  /* Diagnostics table */
  #diagWrap { flex: 1; overflow: auto; padding: 10px; }
  table { width: 100%; border-collapse: collapse; font-family: Consolas, monospace; font-size: 11.5px; }
  th, td { border: 1px solid var(--border); padding: 4px 7px; text-align: right; }
  th { background: var(--header); color: var(--muted); position: sticky; top: 0; text-align: right; }
  th:first-child, td:first-child { text-align: left; }
  tbody tr { cursor: pointer; }
  tbody tr:hover { background: #222222; }
  tbody tr.viol { background: rgba(239, 68, 68, 0.12); }

  /* Bottom status strip */
  footer {
    background: var(--header); border-top: 1px solid var(--border);
    padding: 4px 12px; font-family: Consolas, monospace; font-size: 11.5px;
    color: var(--muted); display: flex; justify-content: space-between; align-items: center;
    flex-shrink: 0;
  }
  .jump-bar { display: flex; gap: 4px; flex-wrap: wrap; }
  .jump-btn {
    background: #1b1b1b; border: 1px solid var(--border); color: var(--text);
    padding: 2px 6px; font-size: 11px; border-radius: 2px; cursor: pointer;
    font-family: Consolas, monospace;
  }
  .jump-btn:hover { border-color: var(--accent); color: var(--accent); }
  .mono { font-family: Consolas, monospace; }
</style>
</head>
<body>
<div id="dropOverlay">
  <div>DROP .stl, .obj, .3mf, OR .gcode TO SLICE &amp; SIMULATE</div>
  <div style="font-size:12px;color:var(--muted)">Raw CAD models slice natively via Quadrinator-Orca C++ locally</div>
</div>

<header>
  <div class="brand">QUADRINATOR STUDIO</div>
  <div class="tabs">
    <button class="tab active" data-tab="3d">3D Full Part</button>
    <button class="tab" data-tab="2d">2D Layer + Live 4-Nozzle Sim</button>
    <button class="tab" data-tab="diag">Reach &amp; Bridge Audit</button>
  </div>
  <div class="hdr-right">
    <span class="badge pass" id="modeChip" title="Server connection status">LIVE</span>
    <span class="file-chip" id="fileChip">No file loaded</span>
    <input type="file" id="fileInput" accept=".stl,.obj,.step,.stp,.3mf,.gcode,.gco" multiple style="display:none" />
    <button id="btnUpload">Open .stl / .3mf / .gcode</button>
    <button id="btnExportP1S" class="primary">Export P1S Print</button>
    <button id="btnExportBundle">Export 4-Quad .zip</button>
  </div>
</header>

<div class="workspace">
  <!-- LEFT SIDEBAR: LIVE PARAMETERS -->
  <aside class="sidebar">
    <div class="sec">
      <div class="sec-h"><span>One-Click Pipeline</span><span class="badge pass" id="orcaChip" title="Tier-2 Native Quadrinator-Orca C++ Slicer">ORCA C++</span></div>
      <div class="sec-b">
        <button id="btnProcessAll" class="primary" style="width:100%;padding:7px 8px;font-weight:600;" title="Run Native C++ Slice (for .stl/.3mf) + Split + Zero-Ooze 3D CAD Avoidance + Full-Print 4D Sim in one click">Process &amp; Simulate</button>
        <div class="row">
          <label>Orca Seam Mode</label>
          <select id="pOrcaMode" title="Native C++ polygon decomposition mode when slicing raw .stl / .obj / un-sliced .3mf">
            <option value="interlock_islands" selected>Closed Quad Islands</option>
            <option value="split_fill_interlock">Monolithic + Quad Fill</option>
          </select>
        </div>
        <div class="row">
          <label>Orca Preset</label>
          <select id="pOrcaPreset">
            <option value="speedboat" selected>SpeedBoat (0.25mm)</option>
            <option value="standard">Standard (0.20mm)</option>
          </select>
        </div>
        <label class="chk" title="Automatically run Slice/Split + Zero-Ooze Collision Avoidance whenever you open or drop a file"><input type="checkbox" id="chkAutoProcess" checked />Auto-Process on File Load</label>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:4px;margin-top:2px;">
          <button id="btnSmartArrange" class="sm" title="Select 1 or more STLs/OBJs to Smart Center or Pack into Q1-Q4">Smart Arrange STLs</button>
          <button id="btnClone4" class="sm" title="Clone loaded STL x4 into Q1, Q2, Q3, Q4 (Zero-Seam 4x Speed!)">Clone ×4 → Q1–Q4</button>
        </div>
        <div class="mono" id="arrangeNote" style="font-size:10.5px;color:var(--muted);line-height:1.35;"></div>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h">
        <span>Bed &amp; Staggered Seam</span>
        <button id="btnAutoCenter" class="sm" title="Snap (cx,cy) to part centroid">Auto-Center</button>
      </div>
      <div class="sec-b">
        <div class="row"><label>Center X (mm)</label><input type="number" id="pCx" step="0.5" value="128" /></div>
        <div class="row"><label>Center Y (mm)</label><input type="number" id="pCy" step="0.5" value="128" /></div>
        <div class="row"><label>Stagger ±δ (mm)</label><input type="number" id="pDelta" step="0.25" min="0" max="5" value="1.5" /></div>
        <div class="row">
          <label>Stagger Pattern</label>
          <select id="pStaggerPattern">
            <option value="ortho-cycle" selected>ortho-cycle (4-Phase)</option>
            <option value="even-odd">even-odd (2-Phase)</option>
            <option value="quad-cycle">quad-cycle (4-Corner)</option>
          </select>
        </div>
        <div class="row"><label>Bead Overlap (mm)</label><input type="number" id="pOverlap" step="0.05" min="0" max="2" value="0.3" /></div>
        <div class="row"><label>Cut Wipe (mm)</label><input type="number" id="pWipe" step="0.2" min="0" max="4" value="1.0" /></div>
        <div class="row"><label>P1S Seam Delay (s)</label><input type="number" id="pDelay" step="0.5" min="0" max="10" value="0" /></div>
        <label class="chk"><input type="checkbox" id="pFlowFade" checked />Scarf Flow-Fade (100% E conserved)</label>
        <label class="chk"><input type="checkbox" id="pAutoPlace" />Auto-Place Bed Balance (Q1–Q4)</label>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>3-Tier Bridge Reach Engine</span></div>
      <div class="sec-b">
        <div class="row"><label>Hardware Reach (mm)</label><input type="number" id="pReach" step="0.5" min="1" max="60" value="10.0" /></div>
        <div class="row">
          <label>Reach Policy</label>
          <select id="pBridgePolicy">
            <option value="smart" selected>smart (3-Tier)</option>
            <option value="keep-whole">keep-whole</option>
          </select>
        </div>
        <div class="row">
          <label>Unbacked Chasms</label>
          <select id="pUnbackedPolicy">
            <option value="midair-stitch" selected>midair-stitch (No Supp)</option>
            <option value="wave-pier">wave-pier (Auto)</option>
            <option value="keep-whole">keep-whole</option>
          </select>
        </div>
        <div class="row"><label>Wave Amp (mm)</label><input type="number" id="pWaveAmp" step="0.1" min="0.3" max="3" value="1.2" /></div>
        <div class="row"><label>Wave Z-Gap (mm)</label><input type="number" id="pWaveGap" step="0.05" min="0" max="0.6" value="0.20" /></div>
        <label class="chk"><input type="checkbox" id="pSmartCross" checked />Smart Crossover (10mm Rev4)</label>
        <label class="chk"><input type="checkbox" id="pIntBridge" checked />Protect Internal Bridges</label>
        <label class="chk"><input type="checkbox" id="pOverhang" checked />Protect Overhang Walls</label>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h">
        <span>Toolhead CAD &amp; Collision</span>
        <div style="display:flex;gap:3px;">
          <button id="btnRev7Cad" class="sm primary" title="Load live Mechanical Rev 7.1 Monoblock B-Rep CAD (Volcano + Integrated CPAP + PCB + Shroud)">Rev7</button>
          <button id="btnRev5Cad" class="sm" title="Load Mechanical Rev 5.x B-Rep CAD">Rev5</button>
          <button id="btnRev4Cad" class="sm" title="Load Mechanical Rev 4.0 B-Rep CAD">Rev4</button>
          <button id="btnResetCad" class="sm" title="Load bare parametric 35° Ref_CHC_XL">35°</button>
        </div>
      </div>
      <div class="sec-b">
        <div class="mono" id="cadName" style="font-size:11px;color:var(--text);overflow:hidden;text-overflow:ellipsis;white-space:nowrap;">Quadrinator Rev 7.1 Monoblock CAD</div>
        <input type="file" id="cadFileInput" accept=".stl,.obj" style="display:none" />
        <button id="btnUploadCad" style="width:100%;">Upload Nozzle CAD (.stl / .obj)</button>
        <div class="row"><label>Outward Tilt (°)</label><input type="number" id="cTilt" step="1" min="0" max="55" value="30" /></div>
        <div class="row"><label>Safety Margin (mm)</label><input type="number" id="cMargin" step="0.2" min="0" max="10" value="1.0" /></div>
        <div class="row"><label>Pre-Rot Z (°)</label><input type="number" id="cRotZ" step="15" min="-180" max="180" value="0" /></div>
        <div class="row">
          <label>Scale Strategy</label>
          <select id="cScaleMode" title="Adaptive strategy: Small Speed (Async Corner-Z) vs Large Deterministic (Outer-to-Inner Wave)">
            <option value="auto" selected>Auto (Adaptive)</option>
            <option value="small_speed">Small · Max Speed</option>
            <option value="balanced">Medium · Balanced</option>
            <option value="large_deterministic">Large · Deterministic</option>
            <option value="manual">Manual Flags</option>
          </select>
        </div>
        <div class="row">
          <label>Speed Profile</label>
          <select id="cHwProfile">
            <option value="slicer">Slicer Feedrates</option>
            <option value="24v_30k">24V Tuned (30k)</option>
            <option value="48v_45k" selected>48V Sweet (45k)</option>
            <option value="48v_60k">48V Race (60k)</option>
          </select>
        </div>
        <label class="chk" title="Independent Corner-Z multi-layer asynchronous pipelining"><input type="checkbox" id="cAsyncZ" checked />Async Corner-Z Pipeline</label>
        <div style="display:grid;grid-template-columns:1fr 1fr 1fr;gap:4px;margin-top:2px;">
          <button id="btnResplit" class="sm" title="Fast split preview without collision scheduling">Split Only</button>
          <button id="btnApplyCad" class="sm" title="Update 3D toolhead collider only">CAD Only</button>
          <button id="btnRunAudit" class="sm" title="Run blind/interlocked diagnostic table">Audit</button>
        </div>
        <button id="btnRunAvoid" style="display:none;"></button>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Quick Jump Layers</span></div>
      <div class="sec-b">
        <div class="jump-bar" id="jumpBar"></div>
      </div>
    </div>
  </aside>

  <!-- CENTER VIEWPORT -->
  <section class="viewport">
    <div id="busyOverlay">
      <div class="busy-card">
        <div class="busy-top">
          <span id="busyStage">PROCESSING</span>
          <span class="busy-pct" id="busyPct">0%</span>
        </div>
        <div class="busy-msg" id="busyMsg">Initializing...</div>
        <div class="busy-track"><div class="busy-fill" id="busyFill"></div></div>
        <div class="busy-meta">
          <span id="busyElapsed">Elapsed: 0.0s</span>
          <span id="busyEta">ETA: --</span>
        </div>
      </div>
    </div>

    <!-- 3D Sub-toolbar -->
    <div class="subbar" id="bar3d">
      <span style="color:var(--muted)">Color:</span>
      <select id="colorMode3d">
        <option value="0">Quadrant (Q1–Q4)</option>
        <option value="1">Feature + Wave Piers</option>
        <option value="2">Reach Audit (≤Limit vs Viol)</option>
      </select>
      <span style="color:var(--muted)">Layers:</span>
      <input type="range" id="rngMinL" min="0" max="10" value="0" style="width:85px" />
      <input type="range" id="rngMaxL" min="0" max="10" value="10" style="width:130px" />
      <span class="mono" id="lblRange3d" style="min-width:110px">L0..0</span>
      <label class="chk" title="Render volumetric 3D shaded filament beads like Bambu Studio / OrcaSlicer"><input type="checkbox" id="chk3dThick" checked />Thick Beads</label>
      <select id="beadWidth3d" title="Extrusion bead width (mm)">
        <option value="0.42">0.42mm</option>
        <option value="0.48" selected>0.48mm</option>
        <option value="0.65">0.65mm</option>
        <option value="0.90">0.90mm</option>
      </select>
      <label class="chk"><input type="checkbox" id="chk3dSeam" checked />Seam</label>
      <label class="chk"><input type="checkbox" id="chk3dPiers" checked />Piers</label>
      <label class="chk"><input type="checkbox" id="chk3dHeads" checked />CAD Heads</label>
      <label class="chk" title="Show moving 1-DOF SendCutSend cantilever Z-truss arms"><input type="checkbox" id="chk3dArms" checked />Cantilevers</label>
      <label class="chk" title="Show live 3D CAD closest-approach clearance vector line"><input type="checkbox" id="chk3dLaser" checked />CAD Laser</label>
      <label class="chk" title="Show real CAD material colors vs solid Q1-Q4 tint"><input type="checkbox" id="chk3dMat" checked />CAD Colors</label>
      <label class="chk" title="Semi-transparent X-ray CAD heads (opaque solid by default)"><input type="checkbox" id="chk3dGhost" />Ghost</label>
      <button class="sm" id="btnJumpMinClr" title="Jump 4D playback directly to closest CAD approach">Min Clr</button>
      <span style="border-left:1px solid var(--border);height:16px;margin:0 2px"></span>
      <button class="sm primary" id="btnPlay3d" title="Spacebar to Play/Pause">▶ Play</button>
      <select id="simMode3d" title="Full-print global physics simulation vs single-layer inspection">
        <option value="fullsim">Full-Print Physics Sim</option>
        <option value="parallel">Layer 4-Quad Parallel</option>
        <option value="p1s">Layer Single-Nozzle P1S</option>
      </select>
      <select id="simSpeed3d" title="Playback speed (1x = real-world seconds)">
        <option value="0.25">0.25x</option>
        <option value="0.5">0.5x</option>
        <option value="1" selected>1x (Real)</option>
        <option value="2">2x</option>
        <option value="5">5x</option>
        <option value="15">15x</option>
        <option value="50">50x</option>
      </select>
      <input type="range" id="rngPlay3d" min="0" max="10000" value="10000" style="width:125px" title="Scrub full print or active layer progress (Left/Right arrow keys)" />
      <span class="mono" id="lblClock3d" style="min-width:106px;font-size:11px;color:var(--accent)">00:00.0 / 00:00.0</span>
      <label class="chk" title="Automatically advance to next layer"><input type="checkbox" id="chkAutoNext" checked />Auto-Next</label>
      <label class="chk" title="Loop playback"><input type="checkbox" id="chkLoop" checked />Loop</label>
      <button class="sm" id="camIso">Iso</button>
      <button class="sm" id="camTop">Top</button>
      <button class="sm" id="camFront">Front</button>
      <button class="sm" id="camSeam">Seam Close</button>
    </div>

    <!-- 2D Sub-toolbar -->
    <div class="subbar hidden" id="bar2d">
      <button class="sm" id="btnPrevL">&lt;</button>
      <input type="range" id="rngLayer2d" min="0" max="10" value="0" style="width:130px" />
      <button class="sm" id="btnNextL">&gt;</button>
      <span class="mono" id="lblLayer2d" style="min-width:105px">L0 (0.20mm)</span>
      <button class="sm" id="btnFit2d">Fit</button>
      <button class="sm primary" id="btnSeam2d">Zoom Seam</button>
      <span style="border-left:1px solid var(--border);height:16px;margin:0 2px"></span>
      <button class="sm primary" id="btnPlay">▶ Play</button>
      <select id="simMode2d">
        <option value="parallel">4-Quad Parallel</option>
        <option value="p1s">Single-Nozzle P1S</option>
      </select>
      <select id="simSpeed2d">
        <option value="0.25">0.25x</option>
        <option value="0.5">0.5x</option>
        <option value="1">1x</option>
        <option value="2" selected>2x</option>
        <option value="5">5x</option>
        <option value="15">15x</option>
        <option value="50">50x</option>
      </select>
      <input type="range" id="rngPlay2d" min="0" max="1000" value="1000" style="width:105px" />
      <span class="mono" id="lblClock2d" style="min-width:78px;font-size:11px;color:var(--muted)">100%</span>
      <label class="chk" title="Automatically advance to next layer"><input type="checkbox" id="chkAutoNext2d" checked />Auto-Next</label>
      <label class="chk" title="Loop playback"><input type="checkbox" id="chkLoop2d" checked />Loop</label>
      <label class="chk"><input type="checkbox" id="chk2dThick" checked />Thick Beads</label>
      <label class="chk"><input type="checkbox" id="chk2dGhost" checked />L-1 Ribs</label>
      <label class="chk"><input type="checkbox" id="chk2dCuts" checked />Cuts</label>
      <label class="chk"><input type="checkbox" id="chk2dBridges" checked />Bridges</label>
      <label class="chk"><input type="checkbox" id="chk2dCad" checked />CAD Footprints</label>
      <label class="chk"><input type="checkbox" id="chk2dTravels" />Travels</label>
    </div>

    <div class="canvas-stage" id="stageWrap">
      <canvas id="glCanvas" class="view"></canvas>
      <canvas id="c2dCanvas" class="view hidden"></canvas>
      <div id="diagWrap" class="hidden">
        <div style="margin-bottom:8px;display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap;">
          <span style="font-weight:700;color:var(--accent)">3D CAD TOOLHEAD COLLISION EVENTS (Click any row to freeze 4 CAD heads at exact moment in 3D!)</span>
          <span class="mono" id="auditSummaryLine" style="color:var(--muted)">Click "Collision Audit" in left sidebar to run full 3D scan</span>
        </div>
        <table style="margin-bottom:14px;">
          <thead>
            <tr>
              <th>Layer</th><th>Z (mm)</th><th>t (s)</th><th>Pair</th><th>Tip Dist</th>
              <th>3D Clearance</th><th>Contact Z</th><th>Yield Lock?</th><th>Severity</th>
            </tr>
          </thead>
          <tbody id="collBody"><tr><td colspan="9" style="text-align:center;color:var(--muted)">Not run yet</td></tr></tbody>
        </table>

        <div style="margin-bottom:8px;display:flex;justify-content:space-between;align-items:center;">
          <span style="color:var(--muted)">Layer Reach &amp; Bridge Table — click any row to inspect in 2D.</span>
          <label class="chk"><input type="checkbox" id="chkDiagOnlyInteresting" checked />Show only Bridge / Pier / Violation layers</label>
        </div>
        <table>
          <thead>
            <tr>
              <th>Layer</th><th>Z (mm)</th><th>Split (X,Y)</th><th>Cuts</th>
              <th>Intact Br</th><th>L-1 Rib Br</th><th>Wave Split</th><th>Wave Piers</th>
              <th>Overhang</th><th>Max Intr</th><th>Viol</th><th>Q1/Q2/Q3/Q4 Paths</th>
            </tr>
          </thead>
          <tbody id="diagBody"></tbody>
        </table>
      </div>
    </div>
  </section>

  <!-- RIGHT SIDEBAR: PRINT UNDERSTANDING, TRUST & METRICS -->
  <aside class="sidebar sidebar-right">
    <div class="sec">
      <div class="sec-h"><span>Print Trust &amp; Strategy</span><span id="trustBadge" class="badge pass">READY</span></div>
      <div class="sec-b" id="trustBody" style="gap:5px;font-size:11.5px;line-height:1.4;">
        <div style="color:var(--muted)">Load a model and click <b>Process &amp; Simulate</b> to certify 0 collisions and inspect seam strategy.</div>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Legend</span></div>
      <div class="sec-b" style="gap:3px;">
        <div><span class="swatch" style="background:var(--q1)"></span>Q1 (+X, +Y NE)</div>
        <div><span class="swatch" style="background:var(--q2)"></span>Q2 (-X, +Y NW)</div>
        <div><span class="swatch" style="background:var(--q3)"></span>Q3 (-X, -Y SW)</div>
        <div><span class="swatch" style="background:var(--q4)"></span>Q4 (+X, -Y SE)</div>
        <div style="margin-top:4px;padding-top:4px;border-top:1px solid var(--border);color:var(--muted);font-size:11.5px;">
          <div><span class="swatch" style="background:var(--pier);height:4px"></span>Sinusoidal Wave-Support Pier</div>
          <div><span class="swatch" style="background:#ffffff;height:4px"></span>White Halo = Intact Bridge</div>
          <div><span class="swatch" style="background:var(--rib);height:4px"></span>Cyan Diamond = L-1 Rib Anchor</div>
          <div><span class="swatch" style="background:#555555;height:2px"></span>Gray Underlay = Layer L-1 Plastic</div>
        </div>
      </div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Toolhead CAD Clearance</span><span id="cadBadge" class="badge pass">—</span></div>
      <div class="sec-b kv" id="cadStats"><span class="k">Status</span><span class="v">Loading CAD...</span></div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Quadrinator Reach &amp; Time</span><span id="reachBadge" class="badge pass">—</span></div>
      <div class="sec-b kv" id="jobStats"></div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Active Layer</span></div>
      <div class="sec-b kv" id="layerStats"><span class="k">Status</span><span class="v">Load file</span></div>
    </div>

    <div class="sec">
      <div class="sec-h"><span>Hovered Path (2D)</span></div>
      <div class="sec-b kv" id="hoverStats"><span class="k">Status</span><span class="v">Hover path in 2D</span></div>
    </div>
  </aside>
</div>

<footer>
  <span id="statusLeft">Ready — drop any OrcaSlicer / Bambu Studio .gcode or .gcode.3mf</span>
  <span id="statusRight">3D: Left-drag Orbit · Right/Shift-drag Pan · Wheel Zoom</span>
</footer>

<script>
// ==================== GLOBAL STATE ====================
let OVERVIEW = null;
let LAYER_CACHE = {};
let MESH_LAYER_INDEX = {}; // layerIdx -> [startFloatIdx, endFloatIdx] inside MESH_DATA
let CUR_LAYER = 0;
let ACTIVE_TAB = '3d';
let MESH_DATA = null; // Float32Array
let MESH_VERT_COUNT = 0;

// 3D Toolhead CAD & Collision State
let TOOLHEAD_INFO = null;
let HEAD_DATA = null; // Float32Array (x,y,z,nx,ny,nz per vertex)
let HEAD_VERT_COUNT = 0;
let ACTIVE_HEAD_POS = null; // {1:[x,y], 2:[x,y], 3:[x,y], 4:[x,y], z:float, colliding:[qA,qB]}
// 4D Continuous Full-Print Physics Simulation State
let FULLSIM_INFO = null; // {total_duration_s, async_z_pipeline, profile_name, trajectories, stats, verdict, crashes}
let FULLSIM_MESH = null; // Float32Array (x,y,z,t_start,meta per vertex)
let FULLSIM_VERT_COUNT = 0;
let fullSimTime = 0.0;
const QUAD_AZ_RAD = { 1: Math.PI * 0.25, 2: Math.PI * 0.75, 3: Math.PI * 1.25, 4: Math.PI * 1.75 };
const QUAD_RGB = {
  1: [0.95, 0.42, 0.11],
  2: [0.18, 0.77, 0.71],
  3: [0.90, 0.72, 0.00],
  4: [0.65, 0.55, 0.98],
};

// 2D camera & playback
let cam2d = { x: 128, y: 128, scale: 8 };
let drag2d = false, lastM2d = null, hover2d = null;
let playing = false, playFrac = 1.0, playLastTs = 0, playGen = 0;

// 3D camera
let cam3d = { yaw: -1.57, pitch: 0.48, dist: 195, tx: 128, ty: 128, tz: 34 };
let drag3dMode = null, lastM3d = null;

const COLORS_HEX = { 1: '#f26c1d', 2: '#2ec4b6', 3: '#e6b800', 4: '#a78bfa' };

// ==================== HELPERS ====================
let _busyPollTimer = null;
let _busyClientT0 = 0;
function _renderBusyBar(stage, msg, pct, elapsedS) {
  const p = Math.max(0, Math.min(100, Number(pct) || 0));
  document.getElementById('busyStage').textContent = stage || 'PROCESSING';
  document.getElementById('busyMsg').textContent = msg || 'Working...';
  document.getElementById('busyPct').textContent = `${Math.round(p)}%`;
  document.getElementById('busyFill').style.width = `${p.toFixed(1)}%`;
  const el = Math.max(0, Number(elapsedS) || 0);
  document.getElementById('busyElapsed').textContent = `Elapsed: ${el.toFixed(1)}s`;
  if (p >= 4 && p < 99.5 && el >= 0.8) {
    const rem = Math.max(0.5, el * (100.0 - p) / p);
    document.getElementById('busyEta').textContent = rem >= 60 ? `ETA: ~${Math.floor(rem/60)}m ${Math.round(rem%60)}s` : `ETA: ~${Math.round(rem)}s`;
  } else if (p >= 99.5) {
    document.getElementById('busyEta').textContent = 'Finalizing...';
  } else {
    document.getElementById('busyEta').textContent = 'ETA: --';
  }
}
function setBusy(on, msg) {
  const el = document.getElementById('busyOverlay');
  el.style.display = on ? 'flex' : 'none';
  if (_busyPollTimer) { clearInterval(_busyPollTimer); _busyPollTimer = null; }
  if (on) {
    _busyClientT0 = performance.now();
    _renderBusyBar('STARTING', msg || 'PROCESSING...', 2, 0.0);
    if (!window.__EMBEDDED__) {
      _busyPollTimer = setInterval(async () => {
        try {
          const r = await fetch('/api/progress');
          if (r.ok) {
            const j = await r.json();
            const clientEl = (performance.now() - _busyClientT0) / 1000.0;
            if (j && j.active && j.msg) {
              _renderBusyBar(j.stage || 'PROCESSING', j.msg, j.pct, j.elapsed_s || clientEl);
            } else {
              document.getElementById('busyElapsed').textContent = `Elapsed: ${clientEl.toFixed(1)}s`;
            }
          }
        } catch (_e) {}
      }, 350);
    }
  }
}

function showTab(tab) {
  ACTIVE_TAB = tab;
  document.querySelectorAll('.tab').forEach(b => b.classList.toggle('active', b.dataset.tab === tab));
  document.getElementById('bar3d').classList.toggle('hidden', tab !== '3d');
  document.getElementById('bar2d').classList.toggle('hidden', tab !== '2d');
  document.getElementById('glCanvas').classList.toggle('hidden', tab !== '3d');
  document.getElementById('c2dCanvas').classList.toggle('hidden', tab !== '2d');
  document.getElementById('diagWrap').classList.toggle('hidden', tab !== 'diag');

  if (tab === '3d') {
    document.getElementById('statusRight').textContent = '3D: Left-drag Orbit · Right/Shift-drag Pan · Wheel Zoom';
    resizeCanvases();
    draw3D();
  } else if (tab === '2d') {
    document.getElementById('statusRight').textContent = '2D: Drag Pan · Wheel Zoom · Play animates Q1–Q4 nozzles live';
    resizeCanvases();
    loadLayer2D(CUR_LAYER);
  } else {
    renderDiagTable();
  }
}

async function fetchInitial() {
  if (window.__EMBEDDED__) {
    const emb = window.__EMBEDDED__;
    if (emb.layers_detail) {
      for (const [k, v] of Object.entries(emb.layers_detail)) {
        LAYER_CACHE[parseInt(k, 10)] = v;
        buildPlaybackSchedule(v);
      }
    }
    if (emb.mesh_b64) {
      const bin = atob(emb.mesh_b64);
      const u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      MESH_DATA = new Float32Array(u8.buffer);
      MESH_VERT_COUNT = MESH_DATA.length / 5;
    }
    if (emb.toolhead_b64) {
      const bin = atob(emb.toolhead_b64);
      const u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      HEAD_DATA = new Float32Array(u8.buffer);
      HEAD_VERT_COUNT = HEAD_DATA.length / 6;
      uploadHeadToGL();
    }
    if (emb.toolhead_info) {
      applyToolheadInfo(emb.toolhead_info);
    }
    if (emb.fullsim_info && emb.fullsim_mesh_b64) {
      FULLSIM_INFO = emb.fullsim_info;
      const bin = atob(emb.fullsim_mesh_b64);
      const u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      FULLSIM_MESH = new Float32Array(u8.buffer);
      FULLSIM_VERT_COUNT = FULLSIM_MESH.length / 5;
      fullSimTime = FULLSIM_INFO.total_duration_s || 0.0;
      uploadFullSimToGL();
      document.getElementById('simMode3d').value = 'fullsim';
      document.getElementById('rngPlay3d').value = 10000;
      renderTrustCard(TOOLHEAD_INFO);
    } else {
      document.getElementById('simMode3d').value = 'parallel';
    }
    // Disable live-server-only buttons cleanly in offline HTML snapshot mode
    const mc = document.getElementById('modeChip');
    if (mc) {
      mc.className = 'badge warn';
      mc.textContent = 'OFFLINE HTML';
      mc.title = 'Static snapshot — run `py sim/quad_viz.py` for live Re-Split, STL upload & export';
    }
    ['btnProcessAll', 'btnResplit', 'btnUpload', 'btnExportP1S', 'btnExportBundle', 'btnAutoCenter', 'btnUploadCad', 'btnApplyCad', 'btnResetCad', 'btnRev4Cad', 'btnRunAudit', 'btnRunAvoid'].forEach(id => {
      const el = document.getElementById(id);
      if (el) { el.disabled = true; el.style.opacity = '0.45'; el.title = 'Run `py sim/quad_viz.py` locally for live re-splitting, STL upload & export'; }
    });
    await applyOverview(emb.overview, true);
    return;
  }
  await fetchToolhead();
  const res = await fetch('/api/overview');
  if (res.status === 200) {
    const ov = await res.json();
    await applyOverview(ov, false);
  }
  await fetchFullSim();
  renderTrustCard(TOOLHEAD_INFO);
}

function formatClockMMSS(sec) {
  const s = Math.max(0, sec || 0);
  const mins = Math.floor(s / 60);
  const rem = s - mins * 60;
  return `${String(mins).padStart(2, '0')}:${rem < 10 ? '0' : ''}${rem.toFixed(1)}`;
}

function isFullSimActive() {
  return ACTIVE_TAB === '3d' && document.getElementById('simMode3d').value === 'fullsim' && !!(FULLSIM_INFO && FULLSIM_VERT_COUNT > 0);
}

async function fetchFullSim() {
  if (window.__EMBEDDED__) return;
  const ires = await fetch('/api/fullsim/info');
  if (ires.status === 200) {
    FULLSIM_INFO = await ires.json();
    const mres = await fetch('/api/fullsim/mesh');
    if (mres.status === 200) {
      const ab = await mres.arrayBuffer();
      FULLSIM_MESH = new Float32Array(ab);
      FULLSIM_VERT_COUNT = FULLSIM_MESH.length / 5;
      fullSimTime = FULLSIM_INFO.total_duration_s || 0.0;
      uploadFullSimToGL();
      document.getElementById('simMode3d').value = 'fullsim';
      document.getElementById('rngPlay3d').value = 10000;
      draw3D();
      return;
    }
  }
  FULLSIM_INFO = null;
  FULLSIM_MESH = null;
  FULLSIM_VERT_COUNT = 0;
  if (document.getElementById('simMode3d').value === 'fullsim') {
    document.getElementById('simMode3d').value = 'parallel';
  }
  draw3D();
}

async function fetchToolhead() {
  const [ires, mres] = await Promise.all([fetch('/api/toolhead/info'), fetch('/api/toolhead/mesh')]);
  if (ires.ok) applyToolheadInfo(await ires.json());
  if (mres.ok) {
    const ab = await mres.arrayBuffer();
    HEAD_DATA = new Float32Array(ab);
    HEAD_VERT_COUNT = HEAD_DATA.length / 6;
    uploadHeadToGL();
    draw3D();
  }
}

function applyToolheadInfo(info) {
  TOOLHEAD_INFO = info;
  const m = info.metrics;
  const c = info.config;
  document.getElementById('cadName').textContent = `${m.model_name} (${m.tri_count} tris)`;
  document.getElementById('cTilt').value = c.tilt_deg;
  document.getElementById('cMargin').value = c.safety_margin_mm;
  document.getElementById('cRotZ').value = c.pre_rot_deg[2] || 0;
  if (c.hardware_profile) document.getElementById('cHwProfile').value = c.hardware_profile;
  if (c.async_z_pipeline !== undefined) document.getElementById('cAsyncZ').checked = !!c.async_z_pipeline;

  const badge = document.getElementById('cadBadge');
  const aud = info.audit;
  if (aud) {
    if (aud.verdict === 'PASS') { badge.className = 'badge pass'; badge.textContent = 'AUDIT PASS'; }
    else if (aud.verdict === 'MARGIN_WARN') { badge.className = 'badge warn'; badge.textContent = `MARGIN (${aud.interlocked_margin_warns})`; }
    else { badge.className = 'badge warn'; badge.textContent = `CRASH (${aud.interlocked_crashes})`; }
  } else if (m.bed_clearance_pass) {
    badge.className = 'badge pass'; badge.textContent = `BED +${m.bed_clearance_mm}mm`;
  } else {
    badge.className = 'badge warn'; badge.textContent = `BED ${m.bed_clearance_mm}mm!`;
  }

  const av = info.avoidance;
  document.getElementById('cadStats').innerHTML = `
    <span class="k">Tilt Angle</span><span class="v">${m.tilt_deg.toFixed(1)}°</span>
    <span class="k">Bed Z-Clear</span><span class="v" style="color:${m.bed_clearance_pass ? 'var(--pier)' : 'var(--err)'}">${m.bed_clearance_mm >= 0 ? '+' : ''}${m.bed_clearance_mm.toFixed(2)} mm</span>
    <span class="k">Adj Safe Tip</span><span class="v">${m.adj_safe_sep_mm.toFixed(2)} mm (@Z+${m.adj_contact_z_mm})</span>
    <span class="k">Diag Safe Tip</span><span class="v">${m.diag_safe_sep_mm.toFixed(2)} mm</span>
    <span class="k">CAD Keepout</span><span class="v" style="color:var(--accent)">±${m.recommended_seam_keepout_mm.toFixed(2)} mm</span>
    ${av ? `<span class="k">Zero-Ooze Plan</span><span class="v" style="color:var(--pier)">${av.zero_stop_pct}% 0-stop · 0 ooze</span>
    <span class="k">Physics Time</span><span class="v" style="color:var(--accent)">${formatClockMMSS(av.scheduled_parallel_s)} (${av.profile_name || 'slicer'}${av.async_z_pipeline ? ' ASYNC' : ''})</span>
    <span class="k">Park Waits</span><span class="v">${av.retract_park_waits} (${av.park_wait_time_s}s)</span>
    ${av.stolen_paths ? `<span class="k">Work-Stolen</span><span class="v" style="color:var(--rib)">${av.stolen_paths} crossover paths</span>` : ''}` : ''}
    ${aud ? `<span class="k">3D Crashes</span><span class="v" style="color:${aud.interlocked_crashes ? 'var(--err)' : 'var(--pier)'}">${aud.interlocked_crashes} (min ${aud.min_interlocked_clearance_mm}mm)</span>
    <span class="k">Blind Crashes</span><span class="v">${aud.blind_crashes} (min ${aud.min_blind_clearance_mm}mm)</span>` : ''}
  `;
  renderTrustCard(info);
  renderCollisionTable();
  draw3D();
  draw2D();
}

function renderTrustCard(info) {
  const tb = document.getElementById('trustBody');
  const badge = document.getElementById('trustBadge');
  if (!tb || !badge) return;
  const av = info && info.avoidance;
  const brief = av && av.user_brief;
  if (!brief) {
    badge.className = 'badge'; badge.textContent = 'UNVERIFIED';
    tb.innerHTML = '<div style="color:var(--muted)">Click <b>Process &amp; Simulate</b> to run Rev 7.1 CAD collision proof &amp; seam weld analysis.</div>';
    return;
  }
  badge.className = 'badge ' + (brief.trust_color === 'pass' ? 'pass' : 'warn');
  badge.textContent = brief.trust_badge;
  const weld = av.seam_weld || {};
  const tipsHtml = (brief.tips || []).map(t => `<div style="color:var(--muted);font-size:11px;">• ${t}</div>`).join('');
  tb.innerHTML = `
    <div style="font-weight:700;color:var(--accent)">${brief.strategy_title}</div>
    <div style="color:var(--text)">${brief.strategy_desc}</div>
    <div style="padding-top:4px;border-top:1px solid var(--border);color:${brief.trust_color === 'pass' ? 'var(--pier)' : 'var(--err)'}"><b>CAD Proof:</b> ${brief.trust_text}</div>
    <div style="padding-top:4px;border-top:1px solid var(--border);"><b>Seam Strength:</b> <span style="color:var(--rib)">${brief.seam_grade}</span><br/><span style="color:var(--muted)">${brief.seam_summary}</span></div>
    ${tipsHtml ? `<div style="padding-top:4px;border-top:1px solid var(--border);">${tipsHtml}</div>` : ''}
    <div id="trustMarkers" class="jump-bar" style="margin-top:4px;"></div>
  `;
  const mkWrap = document.getElementById('trustMarkers');
  if (mkWrap && FULLSIM_INFO && FULLSIM_INFO.clearance_timeline && FULLSIM_INFO.clearance_timeline.markers) {
    mkWrap.innerHTML = FULLSIM_INFO.clearance_timeline.markers.slice(0, 5).map((mk, idx) =>
      `<button class="jump-btn" data-ts="${mk.t_s}" style="${idx===0 ? 'border-color:var(--accent);color:var(--accent);' : ''}">${mk.type==='closest_approach' ? '★ Min Clr ' + mk.clr_mm + 'mm' : mk.label}</button>`
    ).join('');
    mkWrap.querySelectorAll('button').forEach((btn, idx) => {
      btn.onclick = () => {
        stopPlayback();
        fullSimTime = parseFloat(btn.dataset.ts) || 0;
        document.getElementById('simMode3d').value = 'fullsim';
        document.getElementById('rngPlay3d').value = Math.round((fullSimTime / Math.max(0.1, FULLSIM_INFO.total_duration_s)) * 10000);
        if (idx === 0) {
          const cs = sampleCadClearanceAt(fullSimTime);
          if (cs && cs[2] > 0) {
            cam3d.tx = 0.5 * (cs[4] + cs[7]);
            cam3d.ty = 0.5 * (cs[5] + cs[8]);
            cam3d.tz = 0.5 * (cs[6] + cs[9]);
            cam3d.dist = 115;
            cam3d.yaw = -1.15; cam3d.pitch = 0.42;
          }
        }
        showTab('3d');
        draw3D();
      };
    });
  }
}

function renderCollisionTable() {
  const body = document.getElementById('collBody');
  const line = document.getElementById('auditSummaryLine');
  if (!TOOLHEAD_INFO || !TOOLHEAD_INFO.audit) {
    body.innerHTML = '<tr><td colspan="9" style="text-align:center;color:var(--muted)">Click "Collision Audit" to scan all layers</td></tr>';
    return;
  }
  const aud = TOOLHEAD_INFO.audit;
  line.textContent = `Verdict: ${aud.verdict} · Interlocked crashes: ${aud.interlocked_crashes} · Blind crashes: ${aud.blind_crashes} · Min clr: ${aud.min_interlocked_clearance_mm}mm`;
  line.style.color = aud.verdict === 'PASS' ? 'var(--pier)' : 'var(--err)';
  if (!aud.events.length) {
    body.innerHTML = '<tr><td colspan="9" style="text-align:center;color:var(--pier)">ZERO head-to-head collisions detected across all layers!</td></tr>';
    return;
  }
  body.innerHTML = aud.events.map((ev, idx) => `
    <tr class="${ev.severity === 'CRASH' && !ev.yield_protected ? 'viol' : ''}" data-eidx="${idx}">
      <td>L${ev.layer}</td><td>${ev.z_mm.toFixed(2)}</td><td>${ev.t_s.toFixed(2)}s</td>
      <td>Q${ev.qA}↔Q${ev.qB}</td><td>${ev.tip_dist_mm.toFixed(2)} mm</td>
      <td style="color:${ev.clearance_mm < 0 ? 'var(--err)' : 'var(--accent)'}">${ev.clearance_mm.toFixed(2)} mm</td>
      <td>Z+${ev.worst_z_rel_mm.toFixed(1)}</td>
      <td>${ev.yield_protected ? 'YES (yield)' : 'NO (body!)'}</td>
      <td style="color:${ev.severity === 'CRASH' ? 'var(--err)' : 'var(--accent)'}">${ev.severity}</td>
    </tr>
  `).join('');
  body.querySelectorAll('tr').forEach(tr => {
    tr.onclick = async () => {
      stopPlayback();
      const ev = aud.events[parseInt(tr.dataset.eidx, 10)];
      CUR_LAYER = ev.layer;
      playFrac = ev.frac;
      document.getElementById('simMode3d').value = 'parallel';
      document.getElementById('rngLayer2d').value = CUR_LAYER;
      document.getElementById('rngMaxL').value = CUR_LAYER;
      document.getElementById('rngPlay2d').value = Math.round(playFrac * 1000);
      document.getElementById('rngPlay3d').value = Math.round(playFrac * 10000);
      updateRangeLabel();
      await loadLayer2D(CUR_LAYER, false);
      // Center 3D camera right on the exact collision midpoint!
      cam3d.tx = 0.5 * (ev.posA[0] + ev.posB[0]);
      cam3d.ty = 0.5 * (ev.posA[1] + ev.posB[1]);
      cam3d.tz = ev.z_mm + 12.0;
      cam3d.dist = 65;
      showTab('3d');
      draw3D();
    };
  });
}

async function applyOverview(ov, isEmbedded = false) {
  OVERVIEW = ov;
  if (!isEmbedded) LAYER_CACHE = {};
  document.getElementById('fileChip').textContent = ov.source_name;

  // Populate controls
  const c = ov.config;
  document.getElementById('pCx').value = c.cx;
  document.getElementById('pCy').value = c.cy;
  document.getElementById('pDelta').value = c.delta_mm;
  if (c.stagger_pattern) document.getElementById('pStaggerPattern').value = c.stagger_pattern;
  document.getElementById('pOverlap').value = c.overlap_mm;
  document.getElementById('pWipe').value = c.wipe_mm;
  document.getElementById('pDelay').value = c.seam_delay_s;
  document.getElementById('pFlowFade').checked = c.flow_fade;
  document.getElementById('pAutoPlace').checked = !!c.auto_place;
  document.getElementById('pReach').value = c.max_reach_mm;
  document.getElementById('pBridgePolicy').value = c.bridge_reach_policy;
  document.getElementById('pUnbackedPolicy').value = c.unbacked_bridge_policy;
  document.getElementById('pWaveAmp').value = c.wave_amplitude_mm;
  document.getElementById('pWaveGap').value = c.wave_z_gap_mm;
  document.getElementById('pSmartCross').checked = !!c.smart_crossover;
  document.getElementById('pIntBridge').checked = c.protect_internal_bridges;
  document.getElementById('pOverhang').checked = c.protect_overhangs;

  const maxL = Math.max(0, ov.layers.length - 1);
  const rMin = document.getElementById('rngMinL');
  const rMax = document.getElementById('rngMaxL');
  const r2d = document.getElementById('rngLayer2d');
  rMin.max = maxL; rMax.max = maxL; r2d.max = maxL;
  rMin.value = 0; rMax.value = maxL;
  if (CUR_LAYER > maxL) CUR_LAYER = 0;
  r2d.value = CUR_LAYER;
  updateRangeLabel();

  // Center 3D camera cleanly looking down the open South corridor (between Q3 -135° & Q4 -45°)
  // so all 4 Rev 4.0 toolheads + full part sit in hero frame with zero camera-inside-toolhead clipping!
  const b = ov.part_bbox;
  cam3d.tx = 0.5 * (b[0] + b[2]);
  cam3d.ty = 0.5 * (b[1] + b[3]);
  cam3d.tz = 0.5 * (b[4] + b[5]) + 14.0;
  const span = Math.max(b[2] - b[0], b[3] - b[1], b[5] - b[4], 30);
  cam3d.dist = Math.max(185, span * 2.75);
  cam3d.yaw = -1.57;
  cam3d.pitch = 0.46;

  renderStatsSidebar();
  renderJumps();
  renderDiagTable();

  // Fetch packed 3D mesh buffer (skip if already hydrated from offline embedded snapshot)
  if (!isEmbedded) {
    const mres = await fetch('/api/mesh3d');
    const ab = await mres.arrayBuffer();
    MESH_DATA = new Float32Array(ab);
    MESH_VERT_COUNT = MESH_DATA.length / 5;
  }
  indexMesh3DLayers();
  uploadMeshToGL();
  // Ensure top visible layer is loaded/reconstructed so 3D CAD toolheads sit at real coordinates immediately!
  const topL = parseInt(document.getElementById('rngMaxL').value, 10);
  await ensureLayerLoaded(topL);
  draw3D();

  if (ACTIVE_TAB === '2d') {
    await loadLayer2D(CUR_LAYER, true);
  }
  document.getElementById('statusLeft').textContent =
    `Loaded ${ov.source_name} · ${ov.layers.length} layers · ${(MESH_VERT_COUNT/2).toLocaleString()} segments · split in ${ov.split_elapsed_s}s`;
}

function renderStatsSidebar() {
  const s = OVERVIEW.stats;
  const badge = document.getElementById('reachBadge');
  if (s.reach_violation_count === 0) {
    badge.className = 'badge pass';
    badge.textContent = `PASS ≤${s.quadrant_max_reach_limit_mm}mm`;
  } else {
    badge.className = 'badge warn';
    badge.textContent = `${s.reach_violation_count} > ${s.quadrant_max_reach_limit_mm}mm`;
  }
  const mi = s.max_intrusion_mm_by_quad;
  const qt = s.est_quad_times_s;
  const natRow = s.native_orca_quad
    ? `<span class="k">Slicer Engine</span><span class="v" style="color:var(--pier)">Orca C++ (${s.native_orca_mode || 'native'})</span>`
    : `<span class="k">Slicer Engine</span><span class="v">Post-Split (${s.seam_cuts_total} cuts)</span>`;
  document.getElementById('jobStats').innerHTML = `
    ${natRow}
    <span class="k">Layers / Arcs</span><span class="v">${s.layer_count} / ${s.arcs_linearized}</span>
    <span class="k">Seam Cuts</span><span class="v">${s.seam_cuts_total}</span>
    <span class="k">Intact Bridges</span><span class="v">${s.bridges_protected_total + s.internal_bridges_protected_total}</span>
    <span class="k">L-1 Rib Anchors</span><span class="v" style="color:var(--rib)">${s.bridges_rib_anchored_total}</span>
    <span class="k">Wave-Pier Splits</span><span class="v" style="color:var(--pier)">${s.bridges_wave_pier_split_total} (${s.wave_pier_paths_total} paths)</span>
    <span class="k">Midair Stitch</span><span class="v">${s.bridges_midair_stitched_total}</span>
    <span class="k">E Delta</span><span class="v">${s.e_delta_pct >= 0 ? '+' : ''}${s.e_delta_pct.toFixed(2)}%</span>
    <span class="k">Max Intr Q1..Q4</span><span class="v">${mi.Q1.toFixed(1)}/${mi.Q2.toFixed(1)}/${mi.Q3.toFixed(1)}/${mi.Q4.toFixed(1)}</span>
    <span class="k">Orig Single-Head</span><span class="v">${(s.est_single_nozzle_orig_s/60).toFixed(1)} min</span>
    <span class="k">P1S Sim Print</span><span class="v">${(s.est_single_nozzle_sim_s/60).toFixed(1)} min</span>
    <span class="k">4-Quad Parallel</span><span class="v" style="color:var(--accent)">${(s.est_quad_parallel_s/60).toFixed(1)} min (${s.est_parallel_speedup_x.toFixed(2)}x)</span>
    <span class="k">Q1/Q2/Q3/Q4 (s)</span><span class="v">${qt.Q1.toFixed(0)}/${qt.Q2.toFixed(0)}/${qt.Q3.toFixed(0)}/${qt.Q4.toFixed(0)}</span>
  `;
}

function renderJumps() {
  const bar = document.getElementById('jumpBar');
  bar.innerHTML = '';
  OVERVIEW.jumps.forEach(j => {
    const b = document.createElement('button');
    b.className = 'jump-btn';
    b.textContent = j.label;
    b.onclick = () => {
      stopPlayback();
      playFrac = 1.0;
      document.getElementById('rngPlay2d').value = 1000;
      document.getElementById('rngPlay3d').value = 10000;
      CUR_LAYER = j.layer;
      document.getElementById('rngLayer2d').value = CUR_LAYER;
      if (ACTIVE_TAB !== '2d') showTab('2d');
      else loadLayer2D(CUR_LAYER, true);
    };
    bar.appendChild(b);
  });
}

function renderDiagTable() {
  if (!OVERVIEW) return;
  const onlyInt = document.getElementById('chkDiagOnlyInteresting').checked;
  const body = document.getElementById('diagBody');
  const rows = [];
  for (const l of OVERVIEW.layers) {
    const interesting = l.bridges > 0 || l.rib > 0 || l.wave_split > 0 || l.wave_piers > 0 || l.midair > 0 || l.violations > 0;
    if (onlyInt && !interesting && l.layer > 1) continue;
    rows.push(`<tr class="${l.violations > 0 ? 'viol' : ''}" data-layer="${l.layer}">
      <td>L${l.layer}</td><td>${l.z.toFixed(2)}</td><td>${l.x_split.toFixed(1)}, ${l.y_split.toFixed(1)}</td>
      <td>${l.cuts}</td><td>${l.bridges}</td><td style="color:var(--rib)">${l.rib}</td>
      <td style="color:var(--pier)">${l.wave_split}</td><td style="color:var(--pier)">${l.wave_piers}</td>
      <td>${l.overhangs}</td><td>${l.max_intr.toFixed(2)}</td>
      <td style="color:${l.violations ? 'var(--err)' : 'var(--muted)'}">${l.violations}</td>
      <td>${l.q_counts.join('/')}</td>
    </tr>`);
  }
  body.innerHTML = rows.join('');
  body.querySelectorAll('tr').forEach(tr => {
    tr.onclick = () => {
      CUR_LAYER = parseInt(tr.dataset.layer, 10);
      document.getElementById('rngLayer2d').value = CUR_LAYER;
      showTab('2d');
    };
  });
}

// ==================== WEBGL 3D ENGINE ====================
const glCanvas = document.getElementById('glCanvas');
let gl = null, glProg = null, glBeadProg = null, glHeadProg = null;
let glVbo = null, glFullSimVbo = null, glGridVbo = null, glHeadVbo = null, glActiveVbo = null, glGridCount = 0;
let glBeadChunks = null, glBeadKey = '';
let glFullBeadChunks = null, glFullBeadKey = '';
let glActBeadVbo = null, glActBeadIbo = null, glOverlayVbo = null;

function initGL() {
  gl = glCanvas.getContext('webgl', { antialias: true, preserveDrawingBuffer: false });
  if (!gl) return;
  const vsSrc = `
    precision highp float;
    attribute vec3 aPos;
    attribute float aLayer;
    attribute float aMeta;
    uniform mat4 uMVP;
    uniform float uMinL;
    uniform float uMaxL;
    uniform float uColorMode;
    uniform float uShowPiers;
    varying vec4 vCol;
    varying float vTime;
    void main() {
      float m = aMeta;
      float viol = floor(m / 64.0);
      m -= viol * 64.0;
      float kind = floor(m / 8.0);
      float quad = m - kind * 8.0;

      bool visible = (aLayer >= uMinL - 1.5 && aLayer <= uMaxL + 1.5);
      if (kind > 4.5 && uShowPiers < 0.5) visible = false;
      if (!visible) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        vCol = vec4(0.0);
        vTime = -99999.0;
        return;
      }
      vTime = aLayer;
      gl_Position = uMVP * vec4(aPos, 1.0);

      vec3 qCol = vec3(0.95, 0.42, 0.11); // Q1 orange
      if (quad > 1.5 && quad < 2.5) qCol = vec3(0.18, 0.77, 0.71);      // Q2 teal
      else if (quad > 2.5 && quad < 3.5) qCol = vec3(0.90, 0.72, 0.0);  // Q3 amber
      else if (quad > 3.5) qCol = vec3(0.65, 0.55, 0.98);               // Q4 violet

      if (uColorMode < 0.5) {
        // Mode 0: Quadrant Q1-Q4 (wave piers highlighted emerald)
        if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 0.95);
        else if (kind > 0.5 && kind < 4.5) vCol = vec4(mix(qCol, vec3(1.0), 0.35), 1.0);
        else vCol = vec4(qCol, 0.92);
      } else if (uColorMode < 1.5) {
        // Mode 1: Feature & Wave Piers
        if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 1.0);       // Wave pier green
        else if (kind > 2.5 && kind < 3.5) vCol = vec4(1.0, 0.85, 0.2, 1.0); // Chasm bridge gold
        else if (kind > 1.5 && kind < 2.5) vCol = vec4(0.22, 0.74, 0.97, 1.0); // L-1 rib bridge cyan
        else if (kind > 0.5 && kind < 1.5) vCol = vec4(1.0, 1.0, 1.0, 1.0);  // Intact bridge white
        else if (kind > 3.5 && kind < 4.5) vCol = vec4(0.96, 0.45, 0.71, 1.0); // Overhang pink
        else vCol = vec4(0.38, 0.38, 0.40, 0.65);                 // Normal dim gray
      } else {
        // Mode 2: Hardware Reach Audit
        if (viol > 0.5) vCol = vec4(0.94, 0.27, 0.27, 1.0);
        else if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 0.95);
        else vCol = vec4(0.20, 0.58, 0.50, 0.75);
      }
    }
  `;
  const fsSrc = `
    precision highp float;
    uniform float uMinL;
    uniform float uMaxL;
    varying vec4 vCol;
    varying float vTime;
    void main() {
      if (vCol.a < 0.01 || vTime < uMinL - 0.001 || vTime > uMaxL + 0.001) discard;
      gl_FragColor = vCol;
    }
  `;
  const compile = (type, src) => {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
      console.error('WebGL shader compile error:', gl.getShaderInfoLog(s));
    }
    return s;
  };
  const linkProg = (vs, fs, tag) => {
    const p = gl.createProgram();
    gl.attachShader(p, compile(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, compile(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
      console.error('WebGL link error (' + tag + '):', gl.getProgramInfoLog(p));
    }
    return p;
  };
  glProg = linkProg(vsSrc, fsSrc, 'glProg');
  glVbo = gl.createBuffer();
  glFullSimVbo = gl.createBuffer();
  glGridVbo = gl.createBuffer();
  glHeadVbo = gl.createBuffer();
  glActiveVbo = gl.createBuffer();
  glActBeadVbo = gl.createBuffer();
  glActBeadIbo = gl.createBuffer();
  glOverlayVbo = gl.createBuffer();

  // Dedicated Shaded 3D Volumetric Slicer-Bead shader (Bambu Studio / OrcaSlicer glossy extruded tubes!)
  const bVs = `
    precision highp float;
    attribute vec3 aPos;
    attribute vec3 aNorm;
    attribute float aLayer;
    attribute float aMeta;
    uniform mat4 uMVP;
    uniform float uMinL;
    uniform float uMaxL;
    uniform float uColorMode;
    uniform float uShowPiers;
    varying vec4 vCol;
    varying vec3 vNorm;
    varying float vTime;
    void main() {
      float m = aMeta;
      float viol = floor(m / 64.0);
      m -= viol * 64.0;
      float kind = floor(m / 8.0);
      float quad = m - kind * 8.0;

      bool visible = (aLayer >= uMinL - 1.5 && aLayer <= uMaxL + 1.5);
      if (kind > 4.5 && uShowPiers < 0.5) visible = false;
      if (!visible) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        vCol = vec4(0.0);
        vNorm = vec3(0.0, 0.0, 1.0);
        vTime = -99999.0;
        return;
      }
      vTime = aLayer;
      gl_Position = uMVP * vec4(aPos, 1.0);
      vNorm = aNorm;

      vec3 qCol = vec3(0.95, 0.42, 0.11);
      if (quad > 1.5 && quad < 2.5) qCol = vec3(0.18, 0.77, 0.71);
      else if (quad > 2.5 && quad < 3.5) qCol = vec3(0.90, 0.72, 0.0);
      else if (quad > 3.5) qCol = vec3(0.65, 0.55, 0.98);

      if (uColorMode < 0.5) {
        if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 1.0);
        else if (kind > 0.5 && kind < 4.5) vCol = vec4(mix(qCol, vec3(1.0), 0.32), 1.0);
        else vCol = vec4(qCol, 1.0);
      } else if (uColorMode < 1.5) {
        if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 1.0);
        else if (kind > 2.5 && kind < 3.5) vCol = vec4(1.0, 0.85, 0.2, 1.0);
        else if (kind > 1.5 && kind < 2.5) vCol = vec4(0.22, 0.74, 0.97, 1.0);
        else if (kind > 0.5 && kind < 1.5) vCol = vec4(0.96, 0.96, 0.98, 1.0);
        else if (kind > 3.5 && kind < 4.5) vCol = vec4(0.96, 0.45, 0.71, 1.0);
        else vCol = vec4(0.48, 0.49, 0.52, 1.0);
      } else {
        if (viol > 0.5) vCol = vec4(0.94, 0.27, 0.27, 1.0);
        else if (kind > 4.5) vCol = vec4(0.13, 0.77, 0.37, 1.0);
        else vCol = vec4(0.20, 0.58, 0.50, 1.0);
      }
    }
  `;
  const bFs = `
    precision highp float;
    uniform float uMinL;
    uniform float uMaxL;
    varying vec4 vCol;
    varying vec3 vNorm;
    varying float vTime;
    void main() {
      if (vCol.a < 0.01 || vTime < uMinL - 0.001 || vTime > uMaxL + 0.001) discard;
      vec3 n = normalize(vNorm);
      vec3 l1 = normalize(vec3(0.45, 0.35, 0.82));
      vec3 l2 = normalize(vec3(-0.65, -0.45, 0.32));
      vec3 h1 = normalize(l1 + vec3(0.0, -0.35, 0.94));
      float diff = 0.34 + 0.54 * max(dot(n, l1), 0.0) + 0.22 * max(dot(n, l2), 0.0);
      float spec = pow(max(dot(n, h1), 0.0), 22.0) * 0.20;
      gl_FragColor = vec4(vCol.rgb * min(diff, 1.15) + vec3(spec), 1.0);
    }
  `;
  glBeadProg = linkProg(bVs, bFs, 'glBeadProg');

  // Dedicated 3-Point Studio Blinn-Phong 3D Toolhead CAD shader (smooth crease normals + specular sheen)
  const hVs = `
    attribute vec3 aPos;
    attribute vec3 aNorm;
    uniform mat4 uMVP;
    uniform vec3 uTip;
    uniform float uAz;
    varying vec3 vNorm;
    varying vec3 vWorldPos;
    void main() {
      float c = cos(uAz), s = sin(uAz);
      vec3 rp = vec3(c * aPos.x - s * aPos.y, s * aPos.x + c * aPos.y, aPos.z) + uTip;
      vWorldPos = rp;
      vNorm = normalize(vec3(c * aNorm.x - s * aNorm.y, s * aNorm.x + c * aNorm.y, aNorm.z));
      gl_Position = uMVP * vec4(rp, 1.0);
    }
  `;
  const hFs = `
    precision mediump float;
    uniform vec3 uColor;
    uniform float uAlpha;
    uniform float uSpec;
    uniform vec3 uEye;
    varying vec3 vNorm;
    varying vec3 vWorldPos;
    void main() {
      vec3 n = normalize(vNorm);
      vec3 v = normalize(uEye - vWorldPos);
      // 3-point CAD studio lighting: warm key, cool fill, crisp overhead rim
      vec3 l1 = normalize(vec3(0.45, -0.52, 0.72));
      vec3 l2 = normalize(vec3(-0.68, 0.48, 0.55));
      vec3 l3 = normalize(vec3(0.0, 0.25, -0.96));
      float d1 = max(dot(n, l1), 0.0);
      float d2 = max(dot(n, l2), 0.0);
      float d3 = max(dot(n, l3), 0.0);
      vec3 h1 = normalize(l1 + v);
      vec3 h2 = normalize(l2 + v);
      float spec = (pow(max(dot(n, h1), 0.0), 34.0) * 0.85 + pow(max(dot(n, h2), 0.0), 22.0) * 0.28) * uSpec;
      float fresnel = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.10;
      float lit = 0.26 + 0.58 * d1 + 0.24 * d2 + 0.10 * d3;
      vec3 col = uColor * min(lit, 1.18) + vec3(spec + fresnel);
      gl_FragColor = vec4(col, uAlpha);
    }
  `;
  glHeadProg = gl.createProgram();
  gl.attachShader(glHeadProg, compile(gl.VERTEX_SHADER, hVs));
  gl.attachShader(glHeadProg, compile(gl.FRAGMENT_SHADER, hFs));
  gl.linkProgram(glHeadProg);
}

function uploadHeadToGL() {
  if (!gl || !HEAD_DATA || !glHeadVbo) return;
  gl.bindBuffer(gl.ARRAY_BUFFER, glHeadVbo);
  gl.bufferData(gl.ARRAY_BUFFER, HEAD_DATA, gl.STATIC_DRAW);
}

function uploadFullSimToGL() {
  if (!gl || !FULLSIM_MESH || !glFullSimVbo) return;
  gl.bindBuffer(gl.ARRAY_BUFFER, glFullSimVbo);
  gl.bufferData(gl.ARRAY_BUFFER, FULLSIM_MESH, gl.STATIC_DRAW);
  // Free static thick chunks when entering fullsim so 3x/4x Benchys never double-hold 200MB VRAM
  freeBeadChunks(glBeadChunks);
  glBeadChunks = null;
  glBeadKey = '';
  freeBeadChunks(glFullBeadChunks);
  glFullBeadChunks = null;
  glFullBeadKey = '';
}

function inferLayerHeightMm() {
  if (OVERVIEW && OVERVIEW.layers && OVERVIEW.layers.length >= 2) {
    const dz = OVERVIEW.layers[1].z - OVERVIEW.layers[0].z;
    if (dz >= 0.08 && dz <= 0.6) return dz;
  }
  return 0.22;
}

function freeBeadChunks(chunks) {
  if (!gl || !chunks) return;
  for (const c of chunks) {
    if (c.vbo) gl.deleteBuffer(c.vbo);
    if (c.ibo) gl.deleteBuffer(c.ibo);
  }
}

function buildBeadBuffersFromRaw(rawF32, segStart, segCount, widthMm, heightMm) {
  // Expand `segCount` line segments into shaded 3D beveled filament ribbons (8 verts, 18 indices per seg)
  const hw = widthMm * 0.5;
  const hwTop = hw * 0.66;
  const h = heightMm;
  const cap = hw * 0.14;
  const vArr = new Float32Array(segCount * 8 * 8); // 8 floats/vert: x,y,z,nx,ny,nz,layer,meta
  const iArr = new Uint16Array(segCount * 18);
  let vo = 0, io = 0, vBase = 0;

  for (let s = 0; s < segCount; s++) {
    const ri = (segStart + s) * 10;
    const x0 = rawF32[ri], y0 = rawF32[ri + 1], z = rawF32[ri + 2], lf0 = rawF32[ri + 3], meta = rawF32[ri + 4];
    const x1 = rawF32[ri + 5], y1 = rawF32[ri + 6], lf1 = rawF32[ri + 8];
    const dx = x1 - x0, dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 1e-4) continue;
    const tx = dx / len, ty = dy / len;
    const px = -ty, py = tx;
    const sx0 = x0 - tx * cap, sy0 = y0 - ty * cap;
    const sx1 = x1 + tx * cap, sy1 = y1 + ty * cap;
    const zb = z - h;
    // Outward beveled normals for crisp rounded slicer highlight
    const nlx = -px * 0.94, nly = -py * 0.94, nlz = 0.25;
    const ntlx = -px * 0.34, ntly = -py * 0.34, ntlz = 0.94;
    const ntrx = px * 0.34, ntry = py * 0.34, ntrz = 0.94;
    const nrx = px * 0.94, nry = py * 0.94, nrz = 0.25;

    // Start ring (0..3) stamped with t0 (lf0) -> smooth continuous extrusion under nozzle tip!
    vArr[vo++]=sx0-px*hw;    vArr[vo++]=sy0-py*hw;    vArr[vo++]=zb; vArr[vo++]=nlx;  vArr[vo++]=nly;  vArr[vo++]=nlz;  vArr[vo++]=lf0; vArr[vo++]=meta;
    vArr[vo++]=sx0-px*hwTop; vArr[vo++]=sy0-py*hwTop; vArr[vo++]=z;  vArr[vo++]=ntlx; vArr[vo++]=ntly; vArr[vo++]=ntlz; vArr[vo++]=lf0; vArr[vo++]=meta;
    vArr[vo++]=sx0+px*hwTop; vArr[vo++]=sy0+py*hwTop; vArr[vo++]=z;  vArr[vo++]=ntrx; vArr[vo++]=ntry; vArr[vo++]=ntrz; vArr[vo++]=lf0; vArr[vo++]=meta;
    vArr[vo++]=sx0+px*hw;    vArr[vo++]=sy0+py*hw;    vArr[vo++]=zb; vArr[vo++]=nrx;  vArr[vo++]=nry;  vArr[vo++]=nrz;  vArr[vo++]=lf0; vArr[vo++]=meta;
    // End ring (4..7) stamped with t1 (lf1)
    vArr[vo++]=sx1-px*hw;    vArr[vo++]=sy1-py*hw;    vArr[vo++]=zb; vArr[vo++]=nlx;  vArr[vo++]=nly;  vArr[vo++]=nlz;  vArr[vo++]=lf1; vArr[vo++]=meta;
    vArr[vo++]=sx1-px*hwTop; vArr[vo++]=sy1-py*hwTop; vArr[vo++]=z;  vArr[vo++]=ntlx; vArr[vo++]=ntly; vArr[vo++]=ntlz; vArr[vo++]=lf1; vArr[vo++]=meta;
    vArr[vo++]=sx1+px*hwTop; vArr[vo++]=sy1+py*hwTop; vArr[vo++]=z;  vArr[vo++]=ntrx; vArr[vo++]=ntry; vArr[vo++]=ntrz; vArr[vo++]=lf1; vArr[vo++]=meta;
    vArr[vo++]=sx1+px*hw;    vArr[vo++]=sy1+py*hw;    vArr[vo++]=zb; vArr[vo++]=nrx;  vArr[vo++]=nry;  vArr[vo++]=nrz;  vArr[vo++]=lf1; vArr[vo++]=meta;

    // 3 quads (Left bevel, Top flat, Right bevel) = 6 triangles
    iArr[io++]=vBase+0; iArr[io++]=vBase+4; iArr[io++]=vBase+5;
    iArr[io++]=vBase+0; iArr[io++]=vBase+5; iArr[io++]=vBase+1;
    iArr[io++]=vBase+1; iArr[io++]=vBase+5; iArr[io++]=vBase+6;
    iArr[io++]=vBase+1; iArr[io++]=vBase+6; iArr[io++]=vBase+2;
    iArr[io++]=vBase+2; iArr[io++]=vBase+6; iArr[io++]=vBase+7;
    iArr[io++]=vBase+2; iArr[io++]=vBase+7; iArr[io++]=vBase+3;
    vBase += 8;
  }
  return { vData: vArr.subarray(0, vo), iData: iArr.subarray(0, io), idxCount: io };
}

function buildThickBeadChunks(rawF32, widthMm, heightMm) {
  if (!gl || !rawF32 || rawF32.length < 10) return [];
  const totalSegs = Math.floor(rawF32.length / 10);
  const CHUNK_SEGS = 8000; // 8000 * 8 = 64000 verts < 65535 Uint16 limit!
  const chunks = [];
  for (let start = 0; start < totalSegs; start += CHUNK_SEGS) {
    const cnt = Math.min(CHUNK_SEGS, totalSegs - start);
    const built = buildBeadBuffersFromRaw(rawF32, start, cnt, widthMm, heightMm);
    if (built.idxCount === 0) continue;
    const vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, built.vData, gl.STATIC_DRAW);
    const ibo = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, built.iData, gl.STATIC_DRAW);
    chunks.push({ vbo, ibo, count: built.idxCount });
  }
  return chunks;
}

function drawThickBeadChunks(chunks, mvp, minL, maxL, colorM, showPiers) {
  if (!gl || !glBeadProg || !chunks || !chunks.length) return;
  gl.useProgram(glBeadProg);
  gl.uniformMatrix4fv(gl.getUniformLocation(glBeadProg, 'uMVP'), false, mvp);
  gl.uniform1f(gl.getUniformLocation(glBeadProg, 'uMinL'), minL);
  gl.uniform1f(gl.getUniformLocation(glBeadProg, 'uMaxL'), maxL);
  gl.uniform1f(gl.getUniformLocation(glBeadProg, 'uColorMode'), colorM);
  gl.uniform1f(gl.getUniformLocation(glBeadProg, 'uShowPiers'), showPiers);
  const baPos = gl.getAttribLocation(glBeadProg, 'aPos');
  const baNorm = gl.getAttribLocation(glBeadProg, 'aNorm');
  const baLayer = gl.getAttribLocation(glBeadProg, 'aLayer');
  const baMeta = gl.getAttribLocation(glBeadProg, 'aMeta');
  gl.enableVertexAttribArray(baPos);
  gl.enableVertexAttribArray(baNorm);
  gl.enableVertexAttribArray(baLayer);
  gl.enableVertexAttribArray(baMeta);
  for (const ch of chunks) {
    gl.bindBuffer(gl.ARRAY_BUFFER, ch.vbo);
    gl.vertexAttribPointer(baPos, 3, gl.FLOAT, false, 32, 0);
    gl.vertexAttribPointer(baNorm, 3, gl.FLOAT, false, 32, 12);
    gl.vertexAttribPointer(baLayer, 1, gl.FLOAT, false, 32, 24);
    gl.vertexAttribPointer(baMeta, 1, gl.FLOAT, false, 32, 28);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ch.ibo);
    gl.drawElements(gl.TRIANGLES, ch.count, gl.UNSIGNED_SHORT, 0);
  }
  gl.disableVertexAttribArray(baPos);
  gl.disableVertexAttribArray(baNorm);
  gl.disableVertexAttribArray(baLayer);
  gl.disableVertexAttribArray(baMeta);
}

function sampleFullSimHeadsAt(tNow) {
  const out = {};
  const cfg = OVERVIEW ? OVERVIEW.config : { cx: 128, cy: 128 };
  const defPark = { 1: [cfg.cx + 30, cfg.cy + 30], 2: [cfg.cx - 30, cfg.cy + 30], 3: [cfg.cx - 30, cfg.cy - 30], 4: [cfg.cx + 30, cfg.cy - 30] };
  for (const q of [1, 2, 3, 4]) {
    const pts = FULLSIM_INFO && FULLSIM_INFO.trajectories ? FULLSIM_INFO.trajectories[String(q)] : null;
    if (!pts || !pts.length) {
      out[q] = { xy: defPark[q], z: 0.25, zLayer: 0.25, state: 2, active: false, extruding: false, q };
      continue;
    }
    if (tNow <= pts[0][0]) {
      const p = pts[0];
      out[q] = { xy: [p[1], p[2]], z: p[3], zLayer: p[3], state: p[4], active: p[4] !== 2, extruding: p[4] === 1, q };
      continue;
    }
    const last = pts[pts.length - 1];
    if (tNow >= last[0]) {
      out[q] = { xy: [last[1], last[2]], z: last[3] + 0.6, zLayer: last[3], state: 2, active: false, extruding: false, q };
      continue;
    }
    let lo = 0, hi = pts.length - 1;
    while (lo < hi - 1) {
      const mid = (lo + hi) >> 1;
      if (pts[mid][0] <= tNow) lo = mid; else hi = mid;
    }
    const a = pts[lo], b = pts[hi];
    const dt = Math.max(1e-6, b[0] - a[0]);
    const u = Math.max(0, Math.min(1, (tNow - a[0]) / dt));
    const x = a[1] + (b[1] - a[1]) * u;
    const y = a[2] + (b[2] - a[2]) * u;
    const zL = a[3] + (b[3] - a[3]) * u;
    const st = b[4];
    const zHop = (st === 0 || st === 2) ? 0.6 : 0.0;
    out[q] = { xy: [x, y], z: zL + zHop, zLayer: zL, state: st, active: st !== 2, extruding: st === 1, q };
  }
  return out;
}

function indexMesh3DLayers() {
  MESH_LAYER_INDEX = {};
  if (!MESH_DATA || !MESH_DATA.length) return;
  let curL = -999, startI = 0;
  for (let i = 0; i < MESH_DATA.length; i += 10) {
    const l = Math.round(MESH_DATA[i + 3]);
    if (l !== curL) {
      if (curL >= 0) MESH_LAYER_INDEX[curL] = [startI, i];
      curL = l;
      startI = i;
    }
  }
  if (curL >= 0) MESH_LAYER_INDEX[curL] = [startI, MESH_DATA.length];
}

function reconstructLayerFromMesh3D(idx) {
  if (!OVERVIEW || !MESH_DATA) return null;
  const lm = OVERVIEW.layers[idx];
  if (!lm) return null;
  const rng = MESH_LAYER_INDEX[idx];
  const paths = [];
  let minX = 1e9, minY = 1e9, maxX = -1e9, maxY = -1e9;

  if (rng) {
    const [s0, s1] = rng;
    let cur = null;
    for (let i = s0; i < s1; i += 10) {
      const x0 = MESH_DATA[i], y0 = MESH_DATA[i+1], meta = MESH_DATA[i+4];
      const x1 = MESH_DATA[i+5], y1 = MESH_DATA[i+6];
      const viol = Math.floor(meta / 64);
      const rem = meta - viol * 64;
      const kind = Math.floor(rem / 8);
      const q = Math.round(rem - kind * 8);
      if (x0 < minX) minX = x0; if (x0 > maxX) maxX = x0;
      if (x1 < minX) minX = x1; if (x1 > maxX) maxX = x1;
      if (y0 < minY) minY = y0; if (y0 > maxY) maxY = y0;
      if (y1 < minY) minY = y1; if (y1 > maxY) maxY = y1;
      const d = Math.hypot(x1 - x0, y1 - y0);
      const cont = cur && cur.q === q && cur.kind === kind &&
        Math.hypot(cur.pts[cur.pts.length - 1][0] - x0, cur.pts[cur.pts.length - 1][1] - y0) < 0.06;
      if (cont) {
        cur.pts.push([x1, y1]);
        cur.len_mm += d;
      } else {
        const typeMap = {0:'Extrusion', 1:'Bridge', 2:'Rib-Anchored Bridge', 3:'Chasm Bridge', 4:'Overhang wall', 5:'Support'};
        const reasonMap = {0:'', 1:'BRIDGE', 2:'RIB_ANCHORED_BRIDGE', 3:'WAVE_PIER_BRIDGE', 4:'OVERHANG_WALL', 5:'WAVE_PIER'};
        cur = {
          q, kind, type: typeMap[kind] || 'Extrusion',
          protected: kind > 0, reason: reasonMap[kind] || '',
          yield_neighbors: [], yield_reason: '', intrusion_mm: 0,
          violation: viol > 0, start_cut: false, end_cut: false,
          e_mm: 0, len_mm: d, feed_mm_s: kind === 1 || kind === 5 ? 60 : 140,
          pts: [[x0, y0], [x1, y1]],
        };
        paths.push(cur);
      }
    }
  }
  // Reconstruct Layer L-1 ghost lines right from MESH_DATA too!
  const prev_ghost = [];
  if (idx > 0 && MESH_LAYER_INDEX[idx - 1]) {
    const [p0, p1] = MESH_LAYER_INDEX[idx - 1];
    let gp = null;
    for (let i = p0; i < p1; i += 10) {
      const x0 = MESH_DATA[i], y0 = MESH_DATA[i+1], x1 = MESH_DATA[i+5], y1 = MESH_DATA[i+6];
      if (gp && Math.hypot(gp[gp.length - 1][0] - x0, gp[gp.length - 1][1] - y0) < 0.08) {
        gp.push([x1, y1]);
      } else {
        gp = [[x0, y0], [x1, y1]];
        prev_ghost.push(gp);
      }
    }
  }
  const prevLm = idx > 0 ? OVERVIEW.layers[idx - 1] : null;
  const ld = {
    layer: idx, z: lm.z, layer_height: 0.2,
    x_split: lm.x_split, y_split: lm.y_split,
    dx_stagger: +(lm.x_split - OVERVIEW.config.cx).toFixed(3),
    dy_stagger: +(lm.y_split - OVERVIEW.config.cy).toFixed(3),
    prev_x_split: prevLm ? prevLm.x_split : null,
    prev_y_split: prevLm ? prevLm.y_split : null,
    seam_cuts: lm.cuts, bridges_protected: lm.bridges, internal_bridges_protected: 0,
    overhangs_protected: lm.overhangs, bridges_rib_anchored: lm.rib,
    bridges_wave_pier_split: lm.wave_split, bridges_midair_stitched: lm.midair,
    wave_pier_paths: lm.wave_piers, cut_points: [],
    bbox: minX < 1e8 ? [minX, minY, maxX, maxY] : [OVERVIEW.part_bbox[0], OVERVIEW.part_bbox[1], OVERVIEW.part_bbox[2], OVERVIEW.part_bbox[3]],
    paths, prev_ghost, _reconstructed: true,
  };
  buildPlaybackSchedule(ld);
  return ld;
}

function sampleMoveListAt(moves, tNow, parkXy) {
  if (!moves || !moves.length) {
    return { xy: parkXy, active: false, extruding: false, yield: false, q: 0, travelFrom: null };
  }
  if (tNow <= moves[0].t0) {
    return { xy: [moves[0].x0, moves[0].y0], active: true, extruding: false, yield: false, q: moves[0].q, travelFrom: null };
  }
  const last = moves[moves.length - 1];
  if (tNow >= last.t1) {
    return { xy: [last.x1, last.y1], active: false, extruding: false, yield: false, q: last.q, travelFrom: null };
  }
  let lo = 0, hi = moves.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (moves[mid].t1 < tNow) lo = mid + 1; else hi = mid;
  }
  const mv = moves[lo];
  const u = Math.max(0, Math.min(1, (tNow - mv.t0) / Math.max(1e-6, mv.t1 - mv.t0)));
  const x = mv.x0 + (mv.x1 - mv.x0) * u;
  const y = mv.y0 + (mv.y1 - mv.y0) * u;
  return {
    xy: [x, y], active: true, extruding: mv.extrude, yield: mv.yield, q: mv.q,
    travelFrom: mv.extrude ? null : [mv.x0, mv.y0],
  };
}

function sampleQuadPositionsAtFrac(ld, frac, mode = 'parallel') {
  const cfg = OVERVIEW.config;
  const park = {
    1: [cfg.cx + 36, cfg.cy + 36],
    2: [cfg.cx - 36, cfg.cy + 36],
    3: [cfg.cx - 36, cfg.cy - 36],
    4: [cfg.cx + 36, cfg.cy - 36],
  };
  const out = {};
  if (!ld || !ld._qMoves) {
    for (const q of [1, 2, 3, 4]) out[q] = { xy: park[q], active: false, extruding: false, yield: false, q, travelFrom: null };
    return out;
  }
  if (mode === 'p1s') {
    const tNow = frac * ld._seqTotal;
    const st = sampleMoveListAt(ld._seqMoves, tNow, park[1]);
    out[0] = st;
    for (const q of [1, 2, 3, 4]) out[q] = (q === st.q) ? st : { xy: park[q], active: false, extruding: false, yield: false, q, travelFrom: null };
    return out;
  }
  const tNow = frac * ld._parTotal;
  for (const q of [1, 2, 3, 4]) {
    out[q] = sampleMoveListAt(ld._qMoves[q], tNow, park[q]);
  }
  return out;
}

function buildActiveLayer3DBuffer(ld, frac, mode) {
  if (!ld || !ld.paths.length) return { data: null, count: 0 };
  const tNow = frac * (mode === 'parallel' ? ld._parTotal : ld._seqTotal);
  const z = ld.z;
  const lf = ld.layer;
  const arr = [];
  for (const p of ld.paths) {
    const t0 = mode === 'parallel' ? p._par0 : p._seq0;
    const t1 = mode === 'parallel' ? p._par1 : p._seq1;
    if (tNow <= t0) continue;
    const pf = Math.min(1.0, (tNow - t0) / Math.max(1e-6, t1 - t0));
    const meta = p.q + 8 * (p.kind || 0) + 64 * (p.violation ? 1 : 0);
    const pts = p.pts;
    if (pf >= 0.999) {
      for (let i = 0; i < pts.length - 1; i++) {
        arr.push(pts[i][0], pts[i][1], z, lf, meta, pts[i+1][0], pts[i+1][1], z, lf, meta);
      }
    } else {
      let tot = 0;
      for (let i = 0; i < pts.length - 1; i++) tot += Math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]);
      let tgt = tot * pf, acc = 0;
      for (let i = 0; i < pts.length - 1; i++) {
        const l = Math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]);
        if (acc + l >= tgt) {
          const k = l > 1e-9 ? (tgt - acc) / l : 0;
          const nx = pts[i][0] + (pts[i+1][0]-pts[i][0])*k;
          const ny = pts[i][1] + (pts[i+1][1]-pts[i][1])*k;
          arr.push(pts[i][0], pts[i][1], z, lf, meta, nx, ny, z, lf, meta);
          break;
        }
        arr.push(pts[i][0], pts[i][1], z, lf, meta, pts[i+1][0], pts[i+1][1], z, lf, meta);
        acc += l;
      }
    }
  }
  const f = new Float32Array(arr);
  return { data: f, count: f.length / 5 };
}

function sampleCadClearanceAt(tNow) {
  if (!FULLSIM_INFO || !FULLSIM_INFO.clearance_timeline || !FULLSIM_INFO.clearance_timeline.samples) return null;
  const arr = FULLSIM_INFO.clearance_timeline.samples;
  if (!arr.length) return null;
  if (tNow <= arr[0][0]) return arr[0];
  if (tNow >= arr[arr.length - 1][0]) return arr[arr.length - 1];
  let lo = 0, hi = arr.length - 1;
  while (lo < hi - 1) {
    const mid = (lo + hi) >> 1;
    if (arr[mid][0] <= tNow) lo = mid; else hi = mid;
  }
  return (Math.abs(arr[lo][0] - tNow) <= Math.abs(arr[hi][0] - tNow)) ? arr[lo] : arr[hi];
}

function checkLiveHeadCollisions(qPos, cadSample) {
  const colliding = new Set();
  let minTip = 999, worstPair = null;
  if (cadSample && cadSample[2] > 0) {
    const clr = cadSample[1];
    const qa = cadSample[2], qb = cadSample[3];
    const margin = (TOOLHEAD_INFO && TOOLHEAD_INFO.config) ? TOOLHEAD_INFO.config.safety_margin_mm : 1.0;
    if (clr < margin) { colliding.add(qa); colliding.add(qb); }
    return { colliding, minTip: clr, worstPair: [qa, qb, clr, margin], cadExact: true, cadSample };
  }
  if (!TOOLHEAD_INFO) return { colliding, minTip, worstPair, cadExact: false };
  const m = TOOLHEAD_INFO.metrics;
  const pairs = [[1,2,true],[2,3,true],[3,4,true],[4,1,true],[1,3,false],[2,4,false]];
  for (const [qa, qb, isAdj] of pairs) {
    const a = qPos[qa].xy, b = qPos[qb].xy;
    const d = Math.hypot(a[0] - b[0], a[1] - b[1]);
    const lim = isAdj ? m.adj_safe_sep_mm : m.diag_safe_sep_mm;
    if (d < minTip) { minTip = d; worstPair = [qa, qb, d, lim]; }
    if (d < lim) { colliding.add(qa); colliding.add(qb); }
  }
  return { colliding, minTip, worstPair, cadExact: false };
}

function uploadMeshToGL() {
  if (!gl || !MESH_DATA) return;
  gl.bindBuffer(gl.ARRAY_BUFFER, glVbo);
  gl.bufferData(gl.ARRAY_BUFFER, MESH_DATA, gl.STATIC_DRAW);
  freeBeadChunks(glBeadChunks);
  glBeadChunks = null;
  glBeadKey = '';
  rebuildGridBuffer();
}

function rebuildGridBuffer() {
  if (!gl || !OVERVIEW) return;
  const c = OVERVIEW.config;
  const maxZ = Math.max(10, OVERVIEW.part_bbox[5] + 4);
  const arr = [];
  const pushLine = (x0, y0, z0, x1, y1, z1, meta) => {
    arr.push(x0, y0, z0, -1, meta, x1, y1, z1, -1, meta);
  };
  // Bed grid 0..256 step 16mm (normal dim) + clean 256x256 Quadrinator outer perimeter
  for (let g = 0; g <= 256; g += 16) {
    pushLine(g, 0, 0, g, 256, 0, 1);
    pushLine(0, g, 0, 256, g, 0, 1);
  }
  pushLine(0, 0, 0.1, 256, 0, 0.1, 2);
  pushLine(256, 0, 0.1, 256, 256, 0.1, 2);
  pushLine(256, 256, 0.1, 0, 256, 0.1, 2);
  pushLine(0, 256, 0.1, 0, 0, 0.1, 2);
  // Vertical seam planes at (cx, cy) and ±delta
  if (document.getElementById('chk3dSeam').checked) {
    const b = OVERVIEW.part_bbox;
    const x0 = Math.max(0, b[0] - 8), x1 = Math.min(256, b[2] + 8);
    const y0 = Math.max(0, b[1] - 8), y1 = Math.min(256, b[3] + 8);
    // Nominal X=cx, Y=cy (orange)
    pushLine(c.cx, y0, 0, c.cx, y1, 0, 1);
    pushLine(c.cx, y0, maxZ, c.cx, y1, maxZ, 1);
    pushLine(c.cx, y0, 0, c.cx, y0, maxZ, 1);
    pushLine(c.cx, y1, 0, c.cx, y1, maxZ, 1);
    pushLine(x0, c.cy, 0, x1, c.cy, 0, 1);
    pushLine(x0, c.cy, maxZ, x1, c.cy, maxZ, 1);
    pushLine(x0, c.cy, 0, x0, c.cy, maxZ, 1);
    pushLine(x1, c.cy, 0, x1, c.cy, maxZ, 1);
    // ±max_reach corridor lines on bed (teal)
    const r = c.max_reach_mm;
    pushLine(c.cx - r, y0, 0.05, c.cx - r, y1, 0.05, 2);
    pushLine(c.cx + r, y0, 0.05, c.cx + r, y1, 0.05, 2);
    pushLine(x0, c.cy - r, 0.05, x1, c.cy - r, 0.05, 2);
    pushLine(x0, c.cy + r, 0.05, x1, c.cy + r, 0.05, 2);
  }
  const f = new Float32Array(arr);
  glGridCount = f.length / 5;
  gl.bindBuffer(gl.ARRAY_BUFFER, glGridVbo);
  gl.bufferData(gl.ARRAY_BUFFER, f, gl.STATIC_DRAW);
}

function mat4Mul(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
    }
  }
  return out;
}
function mat4Persp(fovy, aspect, near, far) {
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  const m = new Float32Array(16);
  m[0] = f / aspect; m[5] = f; m[10] = (far + near) * nf; m[11] = -1; m[14] = 2 * far * near * nf;
  return m;
}
function mat4LookAt(eye, tgt, up) {
  const sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
  const norm = v => { const l = Math.hypot(v[0], v[1], v[2]) || 1; return [v[0]/l, v[1]/l, v[2]/l]; };
  const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
  const z = norm(sub(eye, tgt));
  const x = norm(cross(up, z));
  const y = cross(z, x);
  return new Float32Array([
    x[0], y[0], z[0], 0,
    x[1], y[1], z[1], 0,
    x[2], y[2], z[2], 0,
    -dot(x, eye), -dot(y, eye), -dot(z, eye), 1
  ]);
}

function draw3D() {
  if (!gl || ACTIVE_TAB !== '3d') return;
  gl.viewport(0, 0, glCanvas.width, glCanvas.height);
  gl.clearColor(0.071, 0.071, 0.071, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.depthMask(true);
  gl.disable(gl.CULL_FACE);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

  const aspect = Math.max(0.1, glCanvas.width / Math.max(1, glCanvas.height));
  const ex = cam3d.tx + cam3d.dist * Math.cos(cam3d.pitch) * Math.cos(cam3d.yaw);
  const ey = cam3d.ty + cam3d.dist * Math.cos(cam3d.pitch) * Math.sin(cam3d.yaw);
  const ez = cam3d.tz + cam3d.dist * Math.sin(cam3d.pitch);
  const mvp = mat4Mul(mat4Persp(0.72, aspect, 0.5, 2000), mat4LookAt([ex, ey, ez], [cam3d.tx, cam3d.ty, cam3d.tz], [0, 0, 1]));

  gl.useProgram(glProg);
  gl.uniformMatrix4fv(gl.getUniformLocation(glProg, 'uMVP'), false, mvp);
  const aPos = gl.getAttribLocation(glProg, 'aPos');
  const aLayer = gl.getAttribLocation(glProg, 'aLayer');
  const aMeta = gl.getAttribLocation(glProg, 'aMeta');
  gl.enableVertexAttribArray(aPos);
  gl.enableVertexAttribArray(aLayer);
  gl.enableVertexAttribArray(aMeta);

  // 1) Draw bed grid & seam reference planes
  if (glGridCount > 0) {
    gl.uniform1f(gl.getUniformLocation(glProg, 'uMinL'), -2.0);
    gl.uniform1f(gl.getUniformLocation(glProg, 'uMaxL'), 0.0);
    gl.uniform1f(gl.getUniformLocation(glProg, 'uColorMode'), 2.0);
    gl.uniform1f(gl.getUniformLocation(glProg, 'uShowPiers'), 1.0);
    gl.bindBuffer(gl.ARRAY_BUFFER, glGridVbo);
    gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 20, 0);
    gl.vertexAttribPointer(aLayer, 1, gl.FLOAT, false, 20, 12);
    gl.vertexAttribPointer(aMeta, 1, gl.FLOAT, false, 20, 16);
    gl.drawArrays(gl.LINES, 0, glGridCount);
  }

  // 2) Draw completed layers OR Full-Print 4D Continuous Physics Simulation (Thick 3D Beads or Thin Lines)!
  const lo = Math.min(parseInt(document.getElementById('rngMinL').value, 10), parseInt(document.getElementById('rngMaxL').value, 10));
  const hiL = Math.max(parseInt(document.getElementById('rngMinL').value, 10), parseInt(document.getElementById('rngMaxL').value, 10));
  const simMode3d = document.getElementById('simMode3d').value;
  const fullSimOn = (simMode3d === 'fullsim' && FULLSIM_INFO && FULLSIM_VERT_COUNT > 0);
  const colorM = parseFloat(document.getElementById('colorMode3d').value);
  const showPiers = document.getElementById('chk3dPiers').checked ? 1.0 : 0.0;
  const useThick = document.getElementById('chk3dThick').checked;
  const beadW = parseFloat(document.getElementById('beadWidth3d').value) || 0.48;
  const beadH = inferLayerHeightMm();
  let ldTop = null;

  if (fullSimOn) {
    if (useThick && FULLSIM_MESH) {
      gl.disableVertexAttribArray(aPos); gl.disableVertexAttribArray(aLayer); gl.disableVertexAttribArray(aMeta);
      const wantKey = `${FULLSIM_MESH.length}_${beadW.toFixed(2)}_${beadH.toFixed(2)}`;
      if (!glFullBeadChunks || glFullBeadKey !== wantKey) {
        freeBeadChunks(glFullBeadChunks);
        glFullBeadChunks = buildThickBeadChunks(FULLSIM_MESH, beadW, beadH);
        glFullBeadKey = wantKey;
      }
      drawThickBeadChunks(glFullBeadChunks, mvp, 0.0, fullSimTime, colorM, showPiers);
    } else {
      gl.uniform1f(gl.getUniformLocation(glProg, 'uMinL'), 0.0);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uMaxL'), fullSimTime);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uColorMode'), colorM);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uShowPiers'), showPiers);
      gl.bindBuffer(gl.ARRAY_BUFFER, glFullSimVbo);
      gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 20, 0);
      gl.vertexAttribPointer(aLayer, 1, gl.FLOAT, false, 20, 12);
      gl.vertexAttribPointer(aMeta, 1, gl.FLOAT, false, 20, 16);
      gl.drawArrays(gl.LINES, 0, FULLSIM_VERT_COUNT);
      gl.disableVertexAttribArray(aPos); gl.disableVertexAttribArray(aLayer); gl.disableVertexAttribArray(aMeta);
    }
    document.getElementById('lblClock3d').textContent = `${formatClockMMSS(fullSimTime)} / ${formatClockMMSS(FULLSIM_INFO.total_duration_s)}`;
  } else {
    ldTop = LAYER_CACHE[hiL] || (OVERVIEW ? reconstructLayerFromMesh3D(hiL) : null);
    if (ldTop && !LAYER_CACHE[hiL]) LAYER_CACHE[hiL] = ldTop;

    if (MESH_VERT_COUNT > 0) {
      const isProgressive = (playFrac < 0.999 && ldTop);
      const staticMax = isProgressive ? (hiL - 1) : hiL;
      if (useThick && MESH_DATA) {
        gl.disableVertexAttribArray(aPos); gl.disableVertexAttribArray(aLayer); gl.disableVertexAttribArray(aMeta);
        const wantKey = `${MESH_DATA.length}_${beadW.toFixed(2)}_${beadH.toFixed(2)}`;
        if (!glBeadChunks || glBeadKey !== wantKey) {
          freeBeadChunks(glBeadChunks);
          glBeadChunks = buildThickBeadChunks(MESH_DATA, beadW, beadH);
          glBeadKey = wantKey;
        }
        if (staticMax >= lo) {
          drawThickBeadChunks(glBeadChunks, mvp, lo, staticMax, colorM, showPiers);
        }
        if (isProgressive) {
          const act = buildActiveLayer3DBuffer(ldTop, playFrac, simMode3d);
          if (act.count >= 2 && act.data) {
            const nSeg = Math.min(8000, Math.floor(act.data.length / 10));
            const built = buildBeadBuffersFromRaw(act.data, 0, nSeg, beadW, beadH);
            if (built.idxCount > 0) {
              gl.bindBuffer(gl.ARRAY_BUFFER, glActBeadVbo);
              gl.bufferData(gl.ARRAY_BUFFER, built.vData, gl.DYNAMIC_DRAW);
              gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, glActBeadIbo);
              gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, built.iData, gl.DYNAMIC_DRAW);
              drawThickBeadChunks([{ vbo: glActBeadVbo, ibo: glActBeadIbo, count: built.idxCount }], mvp, -1.0, 100000.0, colorM, showPiers);
            }
          }
        }
      } else {
        if (staticMax >= lo) {
          gl.uniform1f(gl.getUniformLocation(glProg, 'uMinL'), lo);
          gl.uniform1f(gl.getUniformLocation(glProg, 'uMaxL'), staticMax);
          gl.uniform1f(gl.getUniformLocation(glProg, 'uColorMode'), colorM);
          gl.uniform1f(gl.getUniformLocation(glProg, 'uShowPiers'), showPiers);
          gl.bindBuffer(gl.ARRAY_BUFFER, glVbo);
          gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 20, 0);
          gl.vertexAttribPointer(aLayer, 1, gl.FLOAT, false, 20, 12);
          gl.vertexAttribPointer(aMeta, 1, gl.FLOAT, false, 20, 16);
          gl.drawArrays(gl.LINES, 0, MESH_VERT_COUNT);
        }
        if (isProgressive) {
          const act = buildActiveLayer3DBuffer(ldTop, playFrac, simMode3d);
          if (act.count > 0) {
            gl.uniform1f(gl.getUniformLocation(glProg, 'uMinL'), -1.0);
            gl.uniform1f(gl.getUniformLocation(glProg, 'uMaxL'), 100000.0);
            gl.uniform1f(gl.getUniformLocation(glProg, 'uColorMode'), colorM);
            gl.uniform1f(gl.getUniformLocation(glProg, 'uShowPiers'), showPiers);
            gl.bindBuffer(gl.ARRAY_BUFFER, glActiveVbo);
            gl.bufferData(gl.ARRAY_BUFFER, act.data, gl.DYNAMIC_DRAW);
            gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 20, 0);
            gl.vertexAttribPointer(aLayer, 1, gl.FLOAT, false, 20, 12);
            gl.vertexAttribPointer(aMeta, 1, gl.FLOAT, false, 20, 16);
            gl.drawArrays(gl.LINES, 0, act.count);
          }
        }
        gl.disableVertexAttribArray(aPos); gl.disableVertexAttribArray(aLayer); gl.disableVertexAttribArray(aMeta);
      }
    } else {
      gl.disableVertexAttribArray(aPos); gl.disableVertexAttribArray(aLayer); gl.disableVertexAttribArray(aMeta);
    }
    if (ldTop) {
      const tot = simMode3d === 'parallel' ? ldTop._parTotal : ldTop._seqTotal;
      document.getElementById('lblClock3d').textContent = `${(playFrac * tot).toFixed(1)}s / ${tot.toFixed(1)}s`;
    }
  }

  // 3) Draw Shaded 3D CAD Toolheads + Moving 1-DOF Cantilever Z-Truss Arms + Live CAD Clearance Laser!
  if (glHeadProg && HEAD_VERT_COUNT > 0 && document.getElementById('chk3dHeads').checked && OVERVIEW) {
    const zBase = (OVERVIEW.layers[hiL] ? OVERVIEW.layers[hiL].z : 0.2);
    const qPos = fullSimOn ? sampleFullSimHeadsAt(fullSimTime) : sampleQuadPositionsAtFrac(ldTop, playFrac, simMode3d);
    const cadSample = fullSimOn ? sampleCadClearanceAt(fullSimTime) : null;
    const colInfo = (fullSimOn || simMode3d === 'parallel') ? checkLiveHeadCollisions(qPos, cadSample) : { colliding: new Set(), worstPair: null, cadExact: false };
    const useCadMat = !!(document.getElementById('chk3dMat').checked && TOOLHEAD_INFO && TOOLHEAD_INFO.groups && TOOLHEAD_INFO.groups.length);
    const ghostOn = !!document.getElementById('chk3dGhost').checked;

    gl.useProgram(glHeadProg);
    gl.uniformMatrix4fv(gl.getUniformLocation(glHeadProg, 'uMVP'), false, mvp);
    gl.uniform3f(gl.getUniformLocation(glHeadProg, 'uEye'), ex, ey, ez);
    const uTipLoc = gl.getUniformLocation(glHeadProg, 'uTip');
    const uAzLoc = gl.getUniformLocation(glHeadProg, 'uAz');
    const uColLoc = gl.getUniformLocation(glHeadProg, 'uColor');
    const uAlpLoc = gl.getUniformLocation(glHeadProg, 'uAlpha');
    const uSpecLoc = gl.getUniformLocation(glHeadProg, 'uSpec');

    // Watertight analytical B-Rep CAD has strict CCW outward winding: enable BACK culling & disable
    // alpha blending in solid mode so zero interior backfaces or Z-sorting artifacts ever bleed through!
    gl.enable(gl.CULL_FACE);
    gl.frontFace(gl.CCW);
    gl.cullFace(gl.BACK);
    if (ghostOn) {
      gl.enable(gl.BLEND);
    } else {
      gl.disable(gl.BLEND);
    }

    gl.bindBuffer(gl.ARRAY_BUFFER, glHeadVbo);
    const haPos = gl.getAttribLocation(glHeadProg, 'aPos');
    const haNorm = gl.getAttribLocation(glHeadProg, 'aNorm');
    gl.enableVertexAttribArray(haPos);
    gl.enableVertexAttribArray(haNorm);
    gl.vertexAttribPointer(haPos, 3, gl.FLOAT, false, 24, 0);
    gl.vertexAttribPointer(haNorm, 3, gl.FLOAT, false, 24, 12);

    const drawList = (!fullSimOn && simMode3d === 'p1s')
      ? (qPos[0] && qPos[0].q ? [qPos[0].q] : [1])
      : [1, 2, 3, 4];

    for (const q of drawList) {
      const st = (!fullSimOn && simMode3d === 'p1s') ? qPos[0] : qPos[q];
      const pt = st.xy;
      const zTip = fullSimOn ? st.z : (zBase + (st.active && !st.extruding ? 0.6 : 0.0));
      const isHit = colInfo.colliding.has(q);
      gl.uniform3f(uTipLoc, pt[0], pt[1], zTip);
      gl.uniform1f(uAzLoc, QUAD_AZ_RAD[q]);
      if (useCadMat && !isHit) {
        const qRgb = QUAD_RGB[q];
        for (const grp of TOOLHEAD_INFO.groups) {
          if (grp.start_vert + grp.vert_count > HEAD_VERT_COUNT) continue;
          let r = grp.rgb[0], g = grp.rgb[1], b = grp.rgb[2];
          if (grp.quad_tint) {
            r = r * 0.35 + qRgb[0] * 0.65;
            g = g * 0.35 + qRgb[1] * 0.65;
            b = b * 0.35 + qRgb[2] * 0.65;
          }
          gl.uniform3f(uColLoc, r, g, b);
          gl.uniform1f(uSpecLoc, grp.spec !== undefined ? grp.spec : 0.25);
          gl.uniform1f(uAlpLoc, ghostOn ? 0.42 : 1.0);
          gl.drawArrays(gl.TRIANGLES, grp.start_vert, grp.vert_count);
        }
      } else {
        const rgb = isHit ? [0.96, 0.18, 0.18] : QUAD_RGB[q];
        gl.uniform3f(uColLoc, rgb[0], rgb[1], rgb[2]);
        gl.uniform1f(uSpecLoc, 0.28);
        gl.uniform1f(uAlpLoc, ghostOn ? 0.42 : 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, HEAD_VERT_COUNT);
      }
    }
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.BLEND);
    gl.disableVertexAttribArray(haPos);
    gl.disableVertexAttribArray(haNorm);

    // 4) Draw 8 Moving 1-DOF SendCutSend Cantilever Z-Truss Arms + Exact 3D CAD Closest-Approach Laser Vector!
    const ovLines = [];
    const pushOv = (x0, y0, z0, x1, y1, z1, meta) => { ovLines.push(x0, y0, z0, 0, meta, x1, y1, z1, 0, meta); };
    if (document.getElementById('chk3dArms') && document.getElementById('chk3dArms').checked) {
      const signs = { 1: [1, 1], 2: [-1, 1], 3: [-1, -1], 4: [1, -1] };
      const c_ov = OVERVIEW.config;
      for (const q of drawList) {
        const st = (!fullSimOn && simMode3d === 'p1s') ? qPos[0] : qPos[q];
        const pt = st.xy;
        const zTip = fullSimOn ? st.z : (zBase + (st.active && !st.extruding ? 0.6 : 0.0));
        const [sx, sy] = signs[q];
        const xCross = pt[0] + sx * 49.0;
        const yCross = pt[1] + sy * 49.0;
        const xWall = c_ov.cx + sx * 195.0;
        const yWall = c_ov.cy + sy * 195.0;
        const xTipArm = pt[0] + sx * 4.0;
        const yTipArm = pt[1] + sy * 4.0;
        // Lower Y-moving Z-truss arm (Z = zTip + 52..94mm)
        const zl0 = zTip + 52.0, zl1 = zTip + 84.0;
        pushOv(xTipArm, yCross, zl0, xWall, yCross, zl0, q);
        pushOv(xTipArm, yCross, zl1, xWall, yCross, zl1, q);
        pushOv(xTipArm, yCross, zl0, xTipArm, yCross, zl1, q);
        pushOv(xCross, yCross, zl0, xCross, yCross, zl1, q);
        // Upper X-moving Z-truss arm (Z = zTip + 104..136mm)
        const zu0 = zTip + 104.0, zu1 = zTip + 136.0;
        pushOv(xCross, yTipArm, zu0, xCross, yWall, zu0, q);
        pushOv(xCross, yTipArm, zu1, xCross, yWall, zu1, q);
        pushOv(xCross, yTipArm, zu0, xCross, yTipArm, zu1, q);
        pushOv(xCross, yCross, zu0, xCross, yCross, zu1, q);
      }
    }
    const laserLines = [];
    const pushLaser = (x0, y0, z0, x1, y1, z1, meta) => { laserLines.push(x0, y0, z0, 0, meta, x1, y1, z1, 0, meta); };
    if (cadSample && cadSample[2] > 0 && document.getElementById('chk3dLaser') && document.getElementById('chk3dLaser').checked) {
      const clr = cadSample[1];
      // Meta color: red (<1.2mm warning), gold (1.2-4mm close), bright emerald (>4mm plenty)
      const lMeta = clr < 1.2 ? 65 : (clr < 4.0 ? (3 + 24) : (1 + 40));
      const [ax, ay, az, bx, by, bz] = [cadSample[4], cadSample[5], cadSample[6], cadSample[7], cadSample[8], cadSample[9]];
      // Multi-strand laser beam so it reads crisply at any DPI
      for (const d of [0, -0.14, 0.14]) {
        pushLaser(ax, ay, az + d, bx, by, bz + d, lMeta);
        pushLaser(ax + d, ay, az, bx + d, by, bz, lMeta);
      }
      // 3D diamond beacons at exact CAD witness points A and B
      const cr = 1.9;
      for (const [px, py, pz] of [[ax, ay, az], [bx, by, bz]]) {
        pushLaser(px - cr, py, pz, px + cr, py, pz, lMeta);
        pushLaser(px, py - cr, pz, px, py + cr, pz, lMeta);
        pushLaser(px, py, pz - cr, px, py, pz + cr, lMeta);
        pushLaser(px - cr, py, pz, px, py, pz + cr, lMeta);
        pushLaser(px + cr, py, pz, px, py, pz + cr, lMeta);
        pushLaser(px - cr, py, pz, px, py, pz - cr, lMeta);
        pushLaser(px + cr, py, pz, px, py, pz - cr, lMeta);
      }
      // Vertical sight-line beacon rising from midpoint so user spots exact gap even when zoomed out
      const mx = 0.5 * (ax + bx), my = 0.5 * (ay + by), mz = 0.5 * (az + bz);
      pushLaser(mx, my, mz, mx, my, mz + 32.0, lMeta);
      pushLaser(mx - 2.5, my, mz + 32.0, mx + 2.5, my, mz + 32.0, lMeta);
      pushLaser(mx, my - 2.5, mz + 32.0, mx, my + 2.5, mz + 32.0, lMeta);
    }
    if ((ovLines.length > 0 || laserLines.length > 0) && glOverlayVbo) {
      gl.useProgram(glProg);
      gl.uniformMatrix4fv(gl.getUniformLocation(glProg, 'uMVP'), false, mvp);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uMinL'), -1.0);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uMaxL'), 1.0);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uColorMode'), 1.0);
      gl.uniform1f(gl.getUniformLocation(glProg, 'uShowPiers'), 1.0);
      gl.bindBuffer(gl.ARRAY_BUFFER, glOverlayVbo);
      gl.enableVertexAttribArray(aPos);
      gl.enableVertexAttribArray(aLayer);
      gl.enableVertexAttribArray(aMeta);
      gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 20, 0);
      gl.vertexAttribPointer(aLayer, 1, gl.FLOAT, false, 20, 12);
      gl.vertexAttribPointer(aMeta, 1, gl.FLOAT, false, 20, 16);
      if (ovLines.length > 0) {
        const ovF = new Float32Array(ovLines);
        gl.bufferData(gl.ARRAY_BUFFER, ovF, gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, ovF.length / 5);
      }
      if (laserLines.length > 0) {
        // X-ray draw on top of opaque CAD heads so the exact closest-approach witness vector is never occluded!
        gl.disable(gl.DEPTH_TEST);
        const lzF = new Float32Array(laserLines);
        gl.bufferData(gl.ARRAY_BUFFER, lzF, gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, lzF.length / 5);
        gl.enable(gl.DEPTH_TEST);
      }
      gl.disableVertexAttribArray(aPos);
      gl.disableVertexAttribArray(aLayer);
      gl.disableVertexAttribArray(aMeta);
    }

    if (fullSimOn) {
      const prof = FULLSIM_INFO.profile_name || 'slicer';
      const sMode = FULLSIM_INFO.scale_mode || (FULLSIM_INFO.async_z_pipeline ? 'small_speed' : 'large_deterministic');
      const stNames = ['TRV', 'EXT', 'PRK', 'Z++'];
      const qHud = [1, 2, 3, 4].map(q => `Q${q}:${stNames[qPos[q].state] || 'IDL'}(Z${qPos[q].zLayer.toFixed(1)})`).join(' ');
      const clrHud = (cadSample && cadSample[2] > 0)
        ? ` · CAD Min Clr Q${cadSample[2]}↔Q${cadSample[3]}: ${cadSample[1].toFixed(2)}mm @ Z=${cadSample[6].toFixed(1)}mm`
        : ' · CAD Clr > 45mm (SAFE)';
      document.getElementById('statusLeft').textContent = `4D CAD REPLAY [${prof} · ${sMode}] · ${qHud}${clrHud}`;
    } else if (colInfo.worstPair) {
      const [qa, qb, d, lim] = colInfo.worstPair;
      const msg = d < lim
        ? `⚠ COLLISION ALERT: Q${qa}↔Q${qb} tip dist ${d.toFixed(2)}mm < CAD safe ${lim.toFixed(2)}mm (L${hiL})`
        : `L${hiL} (Z=${zBase.toFixed(2)}mm) · Min head sep Q${qa}↔Q${qb}: ${d.toFixed(2)}mm (safe ≥ ${lim.toFixed(2)}mm)`;
      document.getElementById('statusLeft').textContent = msg;
    }
  }
}

async function ensureLayerLoaded(idx) {
  if (!OVERVIEW) return null;
  const clamped = Math.max(0, Math.min(OVERVIEW.layers.length - 1, idx));
  if (!LAYER_CACHE[clamped]) {
    if (window.__EMBEDDED__) {
      LAYER_CACHE[clamped] = reconstructLayerFromMesh3D(clamped);
    } else {
      const res = await fetch(`/api/layer/${clamped}`);
      if (res.ok) {
        LAYER_CACHE[clamped] = await res.json();
        buildPlaybackSchedule(LAYER_CACHE[clamped]);
      } else {
        LAYER_CACHE[clamped] = reconstructLayerFromMesh3D(clamped);
      }
    }
  }
  return LAYER_CACHE[clamped];
}

// ==================== 2D LAYER VIEW + LIVE 4-NOZZLE PLAYBACK ====================
const c2d = document.getElementById('c2dCanvas');
const ctx2d = c2d.getContext('2d');

async function loadLayer2D(idx, autoFit = false) {
  if (!OVERVIEW) return;
  CUR_LAYER = Math.max(0, Math.min(OVERVIEW.layers.length - 1, idx));
  document.getElementById('rngLayer2d').value = CUR_LAYER;
  const ld = await ensureLayerLoaded(CUR_LAYER);
  if (!ld) return;
  document.getElementById('lblLayer2d').textContent = `L${ld.layer} (${ld.z.toFixed(2)}mm)`;
  document.getElementById('layerStats').innerHTML = `
    <span class="k">Layer / Z</span><span class="v">L${ld.layer} / ${ld.z.toFixed(2)} mm</span>
    <span class="k">Split (X, Y)</span><span class="v">${ld.x_split.toFixed(2)}, ${ld.y_split.toFixed(2)}</span>
    <span class="k">Stagger Δ</span><span class="v">${ld.dx_stagger >= 0 ? '+' : ''}${ld.dx_stagger.toFixed(2)} mm</span>
    <span class="k">Seam Cuts</span><span class="v">${ld.seam_cuts}</span>
    <span class="k">Intact Bridges</span><span class="v">${ld.bridges_protected + ld.internal_bridges_protected}</span>
    <span class="k">L-1 Rib Anchored</span><span class="v" style="color:var(--rib)">${ld.bridges_rib_anchored}</span>
    <span class="k">Wave-Pier Splits</span><span class="v" style="color:var(--pier)">${ld.bridges_wave_pier_split} (${ld.wave_pier_paths} piers)</span>
    <span class="k">Overhangs</span><span class="v">${ld.overhangs_protected}</span>
  `;
  if (autoFit) fit2D(ld);
  draw2D();
}

function buildPlaybackSchedule(ld) {
  // Build continuous zero-gap motion timelines (travel + per-segment extrusion)
  // for BOTH 4-Quad Parallel mode and Single-Nozzle P1S mode -> zero flicker/vanish!
  const qTimers = { 1: 0, 2: 0, 3: 0, 4: 0 };
  const qLast = {};
  const qMoves = { 1: [], 2: [], 3: [], 4: [] };
  let seqT = 0, seqLast = null;
  const seqMoves = [];
  const travelSpd = 260.0;

  const hasSched = !!(ld.sched_moves && ld.sched_duration_s);
  if (hasSched) {
    for (const q of [1, 2, 3, 4]) {
      const rawM = ld.sched_moves[String(q)] || [];
      for (const m of rawM) {
        qMoves[q].push({ t0: m[0], t1: m[1], x0: m[2], y0: m[3], x1: m[4], y1: m[5], extrude: m[6] === 1, yield: m[7] === 'park_wait' || m[7] === 'dogleg', q, kind: m[7] });
      }
      if (qMoves[q].length) qTimers[q] = qMoves[q][qMoves[q].length - 1].t1;
    }
  }
  for (const p of ld.paths) {
    const q = p.q;
    const pts = p.pts;
    if (!pts || pts.length < 2) continue;
    const p0 = pts[0], pEnd = pts[pts.length - 1];
    const isY = p.yield_neighbors && p.yield_neighbors.length > 0;
    const spd = Math.max(15.0, p.feed_mm_s || 100.0);

    if (hasSched && p.sched_t0 !== undefined) {
      p._par0 = p.sched_t0;
      p._par1 = Math.max(p.sched_t0 + 0.002, p.sched_t1);
    } else {
      // Parallel quadrant travel
      if (qLast[q]) {
        const td = Math.hypot(p0[0] - qLast[q][0], p0[1] - qLast[q][1]);
        if (td > 0.02) {
          const dt = Math.max(0.015, td / travelSpd + (td > 1.5 ? 0.03 : 0.0));
          qMoves[q].push({ t0: qTimers[q], t1: qTimers[q] + dt, x0: qLast[q][0], y0: qLast[q][1], x1: p0[0], y1: p0[1], extrude: false, yield: isY, q });
          qTimers[q] += dt;
        }
      }
      p._par0 = qTimers[q];
      for (let i = 0; i < pts.length - 1; i++) {
        const l = Math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]);
        if (l < 1e-5) continue;
        const dt = Math.max(0.002, l / spd);
        qMoves[q].push({ t0: qTimers[q], t1: qTimers[q] + dt, x0: pts[i][0], y0: pts[i][1], x1: pts[i+1][0], y1: pts[i+1][1], extrude: true, yield: isY, q });
        qTimers[q] += dt;
      }
      p._par1 = Math.max(p._par0 + 0.002, qTimers[q]);
      qLast[q] = pEnd;
    }

    // Sequential P1S travel + extrusion
    if (seqLast) {
      const td = Math.hypot(p0[0] - seqLast[0], p0[1] - seqLast[1]);
      if (td > 0.02) {
        const dt = Math.max(0.015, td / travelSpd + (td > 1.5 ? 0.03 : 0.0));
        seqMoves.push({ t0: seqT, t1: seqT + dt, x0: seqLast[0], y0: seqLast[1], x1: p0[0], y1: p0[1], extrude: false, yield: isY, q });
        seqT += dt;
      }
    }
    p._seq0 = seqT;
    for (let i = 0; i < pts.length - 1; i++) {
      const l = Math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]);
      if (l < 1e-5) continue;
      const dt = Math.max(0.002, l / spd);
      seqMoves.push({ t0: seqT, t1: seqT + dt, x0: pts[i][0], y0: pts[i][1], x1: pts[i+1][0], y1: pts[i+1][1], extrude: true, yield: isY, q });
      seqT += dt;
    }
    p._seq1 = Math.max(p._seq0 + 0.002, seqT);
    seqLast = pEnd;
  }
  ld._qMoves = qMoves;
  ld._seqMoves = seqMoves;
  ld._parTotal = Math.max(0.05, hasSched ? ld.sched_duration_s : 0, qTimers[1], qTimers[2], qTimers[3], qTimers[4]);
  ld._seqTotal = Math.max(0.05, seqT);
}

function w2s2d(wx, wy) {
  return [c2d.clientWidth * 0.5 + (wx - cam2d.x) * cam2d.scale, c2d.clientHeight * 0.5 - (wy - cam2d.y) * cam2d.scale];
}
function s2w2d(sx, sy) {
  return [cam2d.x + (sx - c2d.clientWidth * 0.5) / cam2d.scale, cam2d.y - (sy - c2d.clientHeight * 0.5) / cam2d.scale];
}

function fit2D(ld) {
  const [x0, y0, x1, y1] = ld.bbox;
  const pad = Math.max(5, (x1 - x0) * 0.14, (y1 - y0) * 0.14);
  cam2d.x = 0.5 * (x0 + x1);
  cam2d.y = 0.5 * (y0 + y1);
  cam2d.scale = Math.min(c2d.clientWidth / Math.max(8, x1 - x0 + 2 * pad), c2d.clientHeight / Math.max(8, y1 - y0 + 2 * pad));
}

function zoomSeam2D() {
  if (!OVERVIEW) return;
  const c = OVERVIEW.config;
  const span = Math.max(14, c.max_reach_mm * 3.2);
  cam2d.x = c.cx; cam2d.y = c.cy;
  cam2d.scale = Math.min(c2d.clientWidth / span, c2d.clientHeight / span);
  draw2D();
}

function drawPartialPolyline(ctx, pts, frac) {
  if (frac <= 0 || pts.length < 2) return pts[0];
  if (frac >= 1) {
    ctx.beginPath();
    pts.forEach((pt, i) => {
      const [sx, sy] = w2s2d(pt[0], pt[1]);
      if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
    return pts[pts.length - 1];
  }
  let total = 0;
  for (let i = 0; i < pts.length - 1; i++) total += Math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]);
  let target = total * frac, acc = 0, tip = pts[0];
  ctx.beginPath();
  const [s0x, s0y] = w2s2d(pts[0][0], pts[0][1]);
  ctx.moveTo(s0x, s0y);
  for (let i = 0; i < pts.length - 1; i++) {
    const l = Math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]);
    if (acc + l >= target) {
      const t = l > 1e-9 ? (target - acc) / l : 0;
      const nx = pts[i][0] + (pts[i+1][0] - pts[i][0]) * t;
      const ny = pts[i][1] + (pts[i+1][1] - pts[i][1]) * t;
      const [sx, sy] = w2s2d(nx, ny);
      ctx.lineTo(sx, sy);
      tip = [nx, ny];
      break;
    }
    const [sx, sy] = w2s2d(pts[i+1][0], pts[i+1][1]);
    ctx.lineTo(sx, sy);
    acc += l;
    tip = pts[i+1];
  }
  ctx.stroke();
  return tip;
}

function draw2D() {
  if (ACTIVE_TAB !== '2d' || !OVERVIEW || !LAYER_CACHE[CUR_LAYER]) return;
  const ld = LAYER_CACHE[CUR_LAYER];
  const cfg = OVERVIEW.config;
  const w = c2d.clientWidth, h = c2d.clientHeight;
  ctx2d.clearRect(0, 0, w, h);
  ctx2d.fillStyle = '#121212';
  ctx2d.fillRect(0, 0, w, h);

  // Grid
  const [vx0, vy1] = s2w2d(0, 0), [vx1, vy0] = s2w2d(w, h);
  const step = cam2d.scale > 15 ? 1 : (cam2d.scale > 5 ? 5 : 10);
  ctx2d.strokeStyle = '#1b1b1b'; ctx2d.lineWidth = 1;
  ctx2d.beginPath();
  for (let gx = Math.floor(vx0 / step) * step; gx <= vx1; gx += step) { const [sx] = w2s2d(gx, 0); ctx2d.moveTo(sx, 0); ctx2d.lineTo(sx, h); }
  for (let gy = Math.floor(vy0 / step) * step; gy <= vy1; gy += step) { const [, sy] = w2s2d(0, gy); ctx2d.moveTo(0, sy); ctx2d.lineTo(w, sy); }
  ctx2d.stroke();

  // ±max_reach corridor
  const r = cfg.max_reach_mm;
  const [rx0, ry1] = w2s2d(cfg.cx - r, cfg.cy + r);
  const [rx1, ry0] = w2s2d(cfg.cx + r, cfg.cy - r);
  ctx2d.fillStyle = 'rgba(242, 108, 29, 0.045)';
  ctx2d.fillRect(rx0, 0, rx1 - rx0, h);
  ctx2d.fillRect(0, ry1, w, ry0 - ry1);
  ctx2d.strokeStyle = 'rgba(242, 108, 29, 0.25)'; ctx2d.setLineDash([2, 4]);
  ctx2d.beginPath();
  ctx2d.moveTo(rx0, 0); ctx2d.lineTo(rx0, h); ctx2d.moveTo(rx1, 0); ctx2d.lineTo(rx1, h);
  ctx2d.moveTo(0, ry0); ctx2d.lineTo(w, ry0); ctx2d.moveTo(0, ry1); ctx2d.lineTo(w, ry1);
  ctx2d.stroke(); ctx2d.setLineDash([]);

  // Layer L-1 Ghost Support Underlay (verify solid-rib landing!)
  if (document.getElementById('chk2dGhost').checked && ld.prev_ghost && ld.prev_ghost.length) {
    ctx2d.strokeStyle = 'rgba(130, 138, 150, 0.24)';
    ctx2d.lineWidth = Math.max(1.0, Math.min(4.0, cam2d.scale * 0.35));
    ctx2d.lineCap = 'round';
    ctx2d.beginPath();
    for (const gp of ld.prev_ghost) {
      gp.forEach((pt, i) => {
        const [sx, sy] = w2s2d(pt[0], pt[1]);
        if (i === 0) ctx2d.moveTo(sx, sy); else ctx2d.lineTo(sx, sy);
      });
    }
    ctx2d.stroke();
  }

  // Nominal center + previous stagger + active stagger lines
  const [ncx, ncy] = w2s2d(cfg.cx, cfg.cy);
  ctx2d.strokeStyle = '#484848'; ctx2d.lineWidth = 1; ctx2d.setLineDash([2, 4]);
  ctx2d.beginPath(); ctx2d.moveTo(ncx, 0); ctx2d.lineTo(ncx, h); ctx2d.moveTo(0, ncy); ctx2d.lineTo(w, ncy); ctx2d.stroke();
  if (ld.prev_x_split !== null) {
    const [px, py] = w2s2d(ld.prev_x_split, ld.prev_y_split);
    ctx2d.strokeStyle = 'rgba(180,180,180,0.22)'; ctx2d.setLineDash([4, 4]);
    ctx2d.beginPath(); ctx2d.moveTo(px, 0); ctx2d.lineTo(px, h); ctx2d.moveTo(0, py); ctx2d.lineTo(w, py); ctx2d.stroke();
  }
  const [asx, asy] = w2s2d(ld.x_split, ld.y_split);
  ctx2d.strokeStyle = '#f26c1d'; ctx2d.lineWidth = 1.3; ctx2d.setLineDash([6, 4]);
  ctx2d.beginPath(); ctx2d.moveTo(asx, 0); ctx2d.lineTo(asx, h); ctx2d.moveTo(0, asy); ctx2d.lineTo(w, asy); ctx2d.stroke();
  ctx2d.setLineDash([]);

  // Optional travel lines
  if (document.getElementById('chk2dTravels').checked) {
    const lastByQ = {};
    ctx2d.strokeStyle = 'rgba(200,200,200,0.22)'; ctx2d.lineWidth = 0.8; ctx2d.setLineDash([2, 3]);
    ctx2d.beginPath();
    for (const p of ld.paths) {
      if (lastByQ[p.q]) {
        const [x0, y0] = w2s2d(lastByQ[p.q][0], lastByQ[p.q][1]);
        const [x1, y1] = w2s2d(p.pts[0][0], p.pts[0][1]);
        ctx2d.moveTo(x0, y0); ctx2d.lineTo(x1, y1);
      }
      lastByQ[p.q] = p.pts[p.pts.length - 1];
    }
    ctx2d.stroke(); ctx2d.setLineDash([]);
  }

  const simMode = document.getElementById('simMode2d').value;
  const tNow = playFrac * (simMode === 'parallel' ? ld._parTotal : ld._seqTotal);
  const emphBr = document.getElementById('chk2dBridges').checked;
  const thick2d = document.getElementById('chk2dThick').checked;
  const bw2d = parseFloat(document.getElementById('beadWidth3d').value) || 0.48;
  const baseLW = thick2d ? Math.max(1.4, cam2d.scale * bw2d) : Math.max(1.2, Math.min(4.8, cam2d.scale * 0.28));

  ctx2d.lineCap = 'round'; ctx2d.lineJoin = 'round';
  for (const p of ld.paths) {
    const t0 = simMode === 'parallel' ? p._par0 : p._seq0;
    const t1 = simMode === 'parallel' ? p._par1 : p._seq1;
    if (playFrac < 0.999 && tNow < t0) continue;
    const frac = playFrac >= 0.999 ? 1.0 : Math.min(1.0, (tNow - t0) / Math.max(1e-5, t1 - t0));

    const isWavePier = p.kind === 5;
    const col = isWavePier ? '#22c55e' : (p.violation ? '#ef4444' : COLORS_HEX[p.q]);

    if (emphBr && p.protected && !isWavePier) {
      ctx2d.strokeStyle = p.kind === 2 ? 'rgba(56, 189, 248, 0.72)' : 'rgba(255, 255, 255, 0.70)';
      ctx2d.lineWidth = baseLW * 2.3;
      drawPartialPolyline(ctx2d, p.pts, frac);
    }

    ctx2d.strokeStyle = col;
    ctx2d.globalAlpha = (p === hover2d) ? 1.0 : (isWavePier ? 0.98 : 0.88);
    ctx2d.lineWidth = (p === hover2d) ? baseLW * 2.1 : (isWavePier ? baseLW * 1.45 : baseLW);
    drawPartialPolyline(ctx2d, p.pts, frac);
  }
  ctx2d.globalAlpha = 1.0;

  // Seam cut markers (white circle=normal, cyan diamond=L-1 rib, green triangle=wave-pier)
  if (document.getElementById('chk2dCuts').checked) {
    for (const [cxp, cyp, tag] of ld.cut_points) {
      const [sx, sy] = w2s2d(cxp, cyp);
      ctx2d.strokeStyle = '#121212'; ctx2d.lineWidth = 1;
      if (tag === 'RIB') {
        ctx2d.fillStyle = '#38bdf8';
        ctx2d.beginPath();
        ctx2d.moveTo(sx, sy - 4); ctx2d.lineTo(sx + 4, sy); ctx2d.lineTo(sx, sy + 4); ctx2d.lineTo(sx - 4, sy);
        ctx2d.closePath(); ctx2d.fill(); ctx2d.stroke();
      } else if (tag === 'WAVE_PIER') {
        ctx2d.fillStyle = '#22c55e';
        ctx2d.beginPath();
        ctx2d.moveTo(sx, sy - 4.5); ctx2d.lineTo(sx + 4.5, sy + 3.5); ctx2d.lineTo(sx - 4.5, sy + 3.5);
        ctx2d.closePath(); ctx2d.fill(); ctx2d.stroke();
      } else {
        ctx2d.fillStyle = '#ffffff';
        ctx2d.beginPath(); ctx2d.arc(sx, sy, 2.3, 0, Math.PI * 2); ctx2d.fill(); ctx2d.stroke();
      }
    }
  }

  // Live nozzle cursors + smooth travel tails + 2D CAD projected footprints & collision halos!
  const drawCadFp = document.getElementById('chk2dCad').checked && TOOLHEAD_INFO;
  const qPos2d = sampleQuadPositionsAtFrac(ld, playFrac, simMode);
  const col2d = simMode === 'parallel' ? checkLiveHeadCollisions(qPos2d) : { colliding: new Set(), worstPair: null };
  const showHeads2d = (simMode === 'parallel') ? [1, 2, 3, 4] : [0];

  if (drawCadFp && simMode === 'parallel') {
    for (const q of [1, 2, 3, 4]) {
      const st = qPos2d[q];
      const [nx, ny] = st.xy;
      const isHit = col2d.colliding.has(q);
      const fullPoly = TOOLHEAD_INFO.footprints.full[String(q)];
      if (fullPoly && fullPoly.length >= 3) {
        ctx2d.strokeStyle = isHit ? '#ef4444' : COLORS_HEX[q];
        ctx2d.fillStyle = isHit ? 'rgba(239, 68, 68, 0.16)' : 'rgba(255,255,255,0.03)';
        ctx2d.lineWidth = isHit ? 1.8 : 1.0;
        ctx2d.setLineDash([4, 3]);
        ctx2d.beginPath();
        fullPoly.forEach((pt, idx) => {
          const [sx, sy] = w2s2d(nx + pt[0], ny + pt[1]);
          if (idx === 0) ctx2d.moveTo(sx, sy); else ctx2d.lineTo(sx, sy);
        });
        ctx2d.closePath(); ctx2d.fill(); ctx2d.stroke();
        ctx2d.setLineDash([]);
      }
      const lowPoly = TOOLHEAD_INFO.footprints.low20[String(q)];
      if (lowPoly && lowPoly.length >= 3) {
        ctx2d.strokeStyle = isHit ? '#ef4444' : COLORS_HEX[q];
        ctx2d.fillStyle = isHit ? 'rgba(239, 68, 68, 0.28)' : 'rgba(242, 108, 29, 0.10)';
        ctx2d.lineWidth = isHit ? 2.2 : 1.5;
        ctx2d.beginPath();
        lowPoly.forEach((pt, idx) => {
          const [sx, sy] = w2s2d(nx + pt[0], ny + pt[1]);
          if (idx === 0) ctx2d.moveTo(sx, sy); else ctx2d.lineTo(sx, sy);
        });
        ctx2d.closePath(); ctx2d.fill(); ctx2d.stroke();
      }
    }
  }

  for (const key of showHeads2d) {
    const st = qPos2d[key];
    if (!st) continue;
    const q = st.q || 1;
    const [nx, ny] = st.xy;
    const [sx, sy] = w2s2d(nx, ny);
    const isHit = simMode === 'parallel' && col2d.colliding.has(q);

    // Draw live travel tail whenever nozzle is currently traveling (no more vanishing cursors!)
    if (st.travelFrom && playFrac < 0.999) {
      const [tx, ty] = w2s2d(st.travelFrom[0], st.travelFrom[1]);
      ctx2d.strokeStyle = 'rgba(255, 255, 255, 0.55)';
      ctx2d.lineWidth = 1.2;
      ctx2d.setLineDash([3, 3]);
      ctx2d.beginPath(); ctx2d.moveTo(tx, ty); ctx2d.lineTo(sx, sy); ctx2d.stroke();
      ctx2d.setLineDash([]);
    }
    if (st.yield || isHit) {
      ctx2d.strokeStyle = isHit ? '#ef4444' : '#ffffff'; ctx2d.lineWidth = 2.2;
      ctx2d.beginPath(); ctx2d.arc(sx, sy, isHit ? 12 : 10, 0, Math.PI * 2); ctx2d.stroke();
    }
    ctx2d.fillStyle = isHit ? '#ef4444' : ((st.extruding || playFrac >= 0.999) ? COLORS_HEX[q] : '#444444');
    ctx2d.strokeStyle = '#ffffff'; ctx2d.lineWidth = 1.8;
    ctx2d.beginPath(); ctx2d.arc(sx, sy, st.extruding ? 5.5 : 4.5, 0, Math.PI * 2); ctx2d.fill(); ctx2d.stroke();
    ctx2d.fillStyle = '#ffffff'; ctx2d.font = 'bold 10px Consolas, monospace';
    const hasMoves = simMode === 'parallel' ? (ld._qMoves && ld._qMoves[q] && ld._qMoves[q].length > 0) : (ld._seqMoves && ld._seqMoves.length > 0);
    const stateTag = !hasMoves ? ' [idle]' : (playFrac >= 0.999 ? '' : (!st.active ? ' [done]' : (st.extruding ? '' : ' [travel]')));
    ctx2d.fillText((simMode === 'parallel' ? `Q${q}` : `P1S(Q${q})`) + stateTag, sx + 8, sy - 6);
  }

  // Split labels & live clock
  const tot2d = simMode === 'parallel' ? ld._parTotal : ld._seqTotal;
  document.getElementById('lblClock2d').textContent = `${(playFrac * tot2d).toFixed(1)}s / ${tot2d.toFixed(1)}s`;
  ctx2d.fillStyle = '#f26c1d'; ctx2d.font = '11px Consolas, monospace';
  ctx2d.fillText(`X_SPLIT=${ld.x_split.toFixed(2)}`, asx + 5, 14);
  ctx2d.fillText(`Y_SPLIT=${ld.y_split.toFixed(2)}`, 6, asy - 5);
  ctx2d.fillStyle = '#e4e4e4';
  ctx2d.fillText(`${simMode === 'parallel' ? '4-QUAD PARALLEL' : 'P1S SINGLE-NOZZLE'}  t=${(playFrac * tot2d).toFixed(2)}s / ${tot2d.toFixed(2)}s`, 8, h - 10);
}

function setPlayButtonLabels() {
  const txt = playing ? '⏸ Pause' : '▶ Play';
  document.getElementById('btnPlay').textContent = txt;
  document.getElementById('btnPlay3d').textContent = txt;
}

function stopPlayback() {
  playing = false;
  playGen++;
  setPlayButtonLabels();
}

async function togglePlayback() {
  if (!OVERVIEW) return;
  if (playing) {
    stopPlayback();
    return;
  }
  if (isFullSimActive()) {
    const tot = FULLSIM_INFO.total_duration_s || 1.0;
    if (fullSimTime >= tot - 0.02) fullSimTime = 0.0;
    playing = true;
    playLastTs = 0;
    const myGen = ++playGen;
    setPlayButtonLabels();
    requestAnimationFrame(ts => tickPlay(ts, myGen));
    return;
  }
  const maxLIdx = OVERVIEW.layers.length - 1;
  const autoNext = document.getElementById('chkAutoNext').checked;
  if (ACTIVE_TAB === '3d') {
    const lo = parseInt(document.getElementById('rngMinL').value, 10);
    const hi = parseInt(document.getElementById('rngMaxL').value, 10);
    // If the user hits Play right after loading the full 3D model (at top layer & 100%)
    // with Auto-Next enabled, immediately build up from the bottom visible layer!
    if (autoNext && hi >= maxLIdx && playFrac >= 0.995 && maxLIdx > lo) {
      document.getElementById('rngMaxL').value = lo;
      updateRangeLabel();
      await ensureLayerLoaded(lo);
      playFrac = 0.0;
    } else {
      await ensureLayerLoaded(Math.max(lo, hi));
      if (playFrac >= 0.995) playFrac = 0.0;
    }
  } else {
    if (autoNext && CUR_LAYER >= maxLIdx && playFrac >= 0.995 && maxLIdx > 0) {
      await loadLayer2D(0, false);
      playFrac = 0.0;
    } else {
      await ensureLayerLoaded(CUR_LAYER);
      if (playFrac >= 0.995) playFrac = 0.0;
    }
  }
  playing = true;
  playLastTs = 0;
  const myGen = ++playGen;
  setPlayButtonLabels();
  requestAnimationFrame(ts => tickPlay(ts, myGen));
}

async function tickPlay(ts, gen) {
  if (!playing || gen !== playGen) return;
  if (!playLastTs) playLastTs = ts;
  const dt = Math.min(0.08, (ts - playLastTs) / 1000.0);
  playLastTs = ts;

  if (isFullSimActive()) {
    const spd = parseFloat(document.getElementById('simSpeed3d').value);
    const tot = Math.max(0.1, FULLSIM_INFO.total_duration_s || 1.0);
    fullSimTime += dt * spd;
    if (fullSimTime >= tot) {
      if (document.getElementById('chkLoop').checked) {
        fullSimTime = 0.0;
      } else {
        fullSimTime = tot;
        stopPlayback();
      }
    }
    document.getElementById('rngPlay3d').value = Math.round((fullSimTime / tot) * 10000);
    draw3D();
    if (playing && gen === playGen) requestAnimationFrame(t => tickPlay(t, gen));
    return;
  }

  const maxLIdx = OVERVIEW ? OVERVIEW.layers.length - 1 : 0;
  const activeL = ACTIVE_TAB === '3d'
    ? Math.max(parseInt(document.getElementById('rngMinL').value, 10), parseInt(document.getElementById('rngMaxL').value, 10))
    : CUR_LAYER;
  const ld = LAYER_CACHE[activeL] || reconstructLayerFromMesh3D(activeL);
  if (ld) {
    if (!LAYER_CACHE[activeL]) LAYER_CACHE[activeL] = ld;
    const spd = parseFloat(ACTIVE_TAB === '3d' ? document.getElementById('simSpeed3d').value : document.getElementById('simSpeed2d').value);
    const mode = ACTIVE_TAB === '3d' ? document.getElementById('simMode3d').value : document.getElementById('simMode2d').value;
    const tot = mode === 'parallel' ? ld._parTotal : ld._seqTotal;
    playFrac += (dt * spd) / Math.max(0.15, tot);
    if (playFrac >= 1.0) {
      const autoNext = document.getElementById('chkAutoNext').checked;
      const loop = document.getElementById('chkLoop').checked;
      if (autoNext && activeL < maxLIdx) {
        const nextL = activeL + 1;
        playFrac = 0.0;
        if (ACTIVE_TAB === '3d') {
          document.getElementById('rngMaxL').value = nextL;
          updateRangeLabel();
          await ensureLayerLoaded(nextL);
        } else {
          await loadLayer2D(nextL, false);
        }
        if (!playing || gen !== playGen) return;
      } else if (autoNext && loop && maxLIdx > 0) {
        const startL = ACTIVE_TAB === '3d' ? parseInt(document.getElementById('rngMinL').value, 10) : 0;
        playFrac = 0.0;
        if (ACTIVE_TAB === '3d') {
          document.getElementById('rngMaxL').value = startL;
          updateRangeLabel();
          await ensureLayerLoaded(startL);
        } else {
          await loadLayer2D(startL, false);
        }
        if (!playing || gen !== playGen) return;
      } else if (loop) {
        playFrac = 0.0;
      } else {
        playFrac = 1.0;
        stopPlayback();
      }
    }
    const v2d = Math.round(playFrac * 1000);
    document.getElementById('rngPlay2d').value = v2d;
    document.getElementById('rngPlay3d').value = Math.round(playFrac * 10000);
    if (ACTIVE_TAB === '3d') draw3D(); else draw2D();
  }
  if (playing && gen === playGen) requestAnimationFrame(t => tickPlay(t, gen));
}

// ==================== EVENTS & WIRING ====================
function resizeCanvases() {
  const wrap = document.getElementById('stageWrap');
  const r = wrap.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  glCanvas.width = Math.max(1, Math.floor(r.width * dpr));
  glCanvas.height = Math.max(1, Math.floor(r.height * dpr));
  c2d.width = Math.max(1, Math.floor(r.width * dpr));
  c2d.height = Math.max(1, Math.floor(r.height * dpr));
  ctx2d.setTransform(dpr, 0, 0, dpr, 0, 0);
}

function updateRangeLabel() {
  const lo = parseInt(document.getElementById('rngMinL').value, 10);
  const hi = parseInt(document.getElementById('rngMaxL').value, 10);
  document.getElementById('lblRange3d').textContent = `L${Math.min(lo, hi)}..L${Math.max(lo, hi)}`;
}

// Tabs
document.querySelectorAll('.tab').forEach(b => b.onclick = () => showTab(b.dataset.tab));

// 3D mouse controls
glCanvas.addEventListener('contextmenu', e => e.preventDefault());
glCanvas.addEventListener('mousedown', e => {
  drag3dMode = (e.button === 2 || e.shiftKey) ? 'pan' : 'orbit';
  lastM3d = [e.clientX, e.clientY];
});
window.addEventListener('mouseup', () => { drag3dMode = null; drag2d = false; });
window.addEventListener('mousemove', e => {
  if (drag3dMode && lastM3d) {
    const dx = e.clientX - lastM3d[0], dy = e.clientY - lastM3d[1];
    lastM3d = [e.clientX, e.clientY];
    if (drag3dMode === 'orbit') {
      cam3d.yaw -= dx * 0.008;
      cam3d.pitch = Math.max(-1.45, Math.min(1.52, cam3d.pitch + dy * 0.008));
    } else {
      const s = cam3d.dist * 0.0018;
      const rx = -Math.sin(cam3d.yaw), ry = Math.cos(cam3d.yaw);
      cam3d.tx -= rx * dx * s; cam3d.ty -= ry * dx * s; cam3d.tz += dy * s;
    }
    draw3D();
  }
  if (drag2d && lastM2d) {
    cam2d.x -= (e.clientX - lastM2d[0]) / cam2d.scale;
    cam2d.y += (e.clientY - lastM2d[1]) / cam2d.scale;
    lastM2d = [e.clientX, e.clientY];
    draw2D();
  }
});
glCanvas.addEventListener('wheel', e => {
  e.preventDefault();
  cam3d.dist = Math.max(8, Math.min(900, cam3d.dist * (e.deltaY > 0 ? 1.12 : 1 / 1.12)));
  draw3D();
}, { passive: false });

// 3D UI buttons
['rngMinL', 'rngMaxL'].forEach(id => document.getElementById(id).oninput = async () => {
  stopPlayback();
  if (document.getElementById('simMode3d').value === 'fullsim') {
    document.getElementById('simMode3d').value = 'parallel';
  }
  playFrac = 1.0;
  document.getElementById('rngPlay2d').value = 1000;
  document.getElementById('rngPlay3d').value = 10000;
  updateRangeLabel();
  const hiL = Math.max(parseInt(document.getElementById('rngMinL').value, 10), parseInt(document.getElementById('rngMaxL').value, 10));
  CUR_LAYER = hiL;
  document.getElementById('rngLayer2d').value = hiL;
  await ensureLayerLoaded(hiL);
  draw3D();
});
document.getElementById('colorMode3d').onchange = draw3D;
document.getElementById('chk3dThick').onchange = e => { document.getElementById('chk2dThick').checked = e.target.checked; draw3D(); };
document.getElementById('beadWidth3d').onchange = () => { draw3D(); draw2D(); };
document.getElementById('chk3dPiers').onchange = draw3D;
document.getElementById('chk3dHeads').onchange = draw3D;
document.getElementById('chk3dMat').onchange = draw3D;
document.getElementById('chk3dGhost').onchange = draw3D;
document.getElementById('chk3dSeam').onchange = () => { rebuildGridBuffer(); draw3D(); };
document.getElementById('rngPlay3d').oninput = async e => {
  stopPlayback();
  const f = parseInt(e.target.value, 10) / 10000.0;
  if (isFullSimActive()) {
    fullSimTime = f * (FULLSIM_INFO.total_duration_s || 1.0);
    draw3D();
    return;
  }
  playFrac = f;
  document.getElementById('rngPlay2d').value = Math.round(f * 1000);
  const hiL = Math.max(parseInt(document.getElementById('rngMinL').value, 10), parseInt(document.getElementById('rngMaxL').value, 10));
  await ensureLayerLoaded(hiL);
  draw3D();
};
document.getElementById('btnPlay3d').onclick = togglePlayback;
document.getElementById('simMode3d').onchange = e => {
  stopPlayback();
  if (e.target.value === 'fullsim') {
    if (!FULLSIM_INFO || FULLSIM_VERT_COUNT === 0) {
      if (!window.__EMBEDDED__) {
        document.getElementById('btnRunAvoid').click();
      } else {
        e.target.value = 'parallel';
      }
      return;
    }
    document.getElementById('rngPlay3d').value = Math.round((fullSimTime / Math.max(0.1, FULLSIM_INFO.total_duration_s)) * 10000);
    draw3D();
    return;
  }
  document.getElementById('simMode2d').value = e.target.value;
  document.getElementById('rngPlay3d').value = Math.round(playFrac * 10000);
  draw3D();
};
document.getElementById('simSpeed3d').onchange = e => { document.getElementById('simSpeed2d').value = e.target.value; };
document.getElementById('chkAutoNext').onchange = e => { document.getElementById('chkAutoNext2d').checked = e.target.checked; };
document.getElementById('chkLoop').onchange = e => { document.getElementById('chkLoop2d').checked = e.target.checked; };
document.getElementById('camIso').onclick = () => { cam3d.yaw = -1.57; cam3d.pitch = 0.46; cam3d.dist = Math.max(185, cam3d.dist); draw3D(); };
document.getElementById('camTop').onclick = () => { cam3d.yaw = -1.57; cam3d.pitch = 1.50; draw3D(); };
document.getElementById('camFront').onclick = () => { cam3d.yaw = -1.57; cam3d.pitch = 0.14; draw3D(); };
document.getElementById('camSeam').onclick = () => {
  if (!OVERVIEW) return;
  cam3d.tx = OVERVIEW.config.cx; cam3d.ty = OVERVIEW.config.cy;
  cam3d.dist = Math.max(58, OVERVIEW.config.max_reach_mm * 5.8);
  cam3d.yaw = -1.57; cam3d.pitch = 0.36; draw3D();
};

// 2D mouse controls & hover
c2d.addEventListener('mousedown', e => { drag2d = true; lastM2d = [e.clientX, e.clientY]; });
c2d.addEventListener('wheel', e => {
  e.preventDefault();
  const r = c2d.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  const [wx, wy] = s2w2d(mx, my);
  cam2d.scale = Math.max(0.5, Math.min(220, cam2d.scale * (e.deltaY < 0 ? 1.18 : 1 / 1.18)));
  const [nx, ny] = s2w2d(mx, my);
  cam2d.x += wx - nx; cam2d.y += wy - ny;
  draw2D();
}, { passive: false });

function ptSegD(px, py, x0, y0, x1, y1) {
  const dx = x1 - x0, dy = y1 - y0, l2 = dx*dx + dy*dy;
  if (l2 < 1e-12) return Math.hypot(px - x0, py - y0);
  const t = Math.max(0, Math.min(1, ((px - x0)*dx + (py - y0)*dy) / l2));
  return Math.hypot(px - (x0 + t*dx), py - (y0 + t*dy));
}
c2d.addEventListener('mousemove', e => {
  if (drag2d || !OVERVIEW || !LAYER_CACHE[CUR_LAYER]) return;
  const r = c2d.getBoundingClientRect();
  const [wx, wy] = s2w2d(e.clientX - r.left, e.clientY - r.top);
  const c = OVERVIEW.config;
  document.getElementById('statusLeft').textContent =
    `X=${wx.toFixed(2)} Y=${wy.toFixed(2)} mm | u=${(wx-c.cx).toFixed(2)} v=${(wy-c.cy).toFixed(2)} mm`;
  const ld = LAYER_CACHE[CUR_LAYER];
  let best = null, bestD = 7.0 / cam2d.scale;
  for (const p of ld.paths) {
    for (let i = 0; i < p.pts.length - 1; i++) {
      const d = ptSegD(wx, wy, p.pts[i][0], p.pts[i][1], p.pts[i+1][0], p.pts[i+1][1]);
      if (d < bestD) { bestD = d; best = p; }
    }
  }
  if (best !== hover2d) {
    hover2d = best;
    const hs = document.getElementById('hoverStats');
    if (best) {
      const nb = best.yield_neighbors.length ? best.yield_neighbors.map(n => 'Q'+n).join(',') : 'None';
      hs.innerHTML = `
        <span class="k">Owner</span><span class="v" style="color:${COLORS_HEX[best.q]}">Q${best.q}</span>
        <span class="k">Feature</span><span class="v">${best.type}</span>
        <span class="k">Tier / Tag</span><span class="v">${best.reason || 'Normal split'}</span>
        <span class="k">Yield / Intr</span><span class="v">${nb} (${best.intrusion_mm.toFixed(2)}mm)</span>
        <span class="k">Len / E</span><span class="v">${best.len_mm.toFixed(2)}mm / ${best.e_mm.toFixed(4)}</span>
      `;
    } else {
      hs.innerHTML = `<span class="k">Status</span><span class="v">Hover path in 2D</span>`;
    }
    draw2D();
  }
});

// 2D buttons & playback
document.getElementById('rngLayer2d').oninput = e => { stopPlayback(); playFrac = 1.0; document.getElementById('rngPlay2d').value = 1000; document.getElementById('rngPlay3d').value = 10000; loadLayer2D(parseInt(e.target.value, 10)); };
document.getElementById('btnPrevL').onclick = () => { stopPlayback(); playFrac = 1.0; document.getElementById('rngPlay2d').value = 1000; document.getElementById('rngPlay3d').value = 10000; loadLayer2D(CUR_LAYER - 1); };
document.getElementById('btnNextL').onclick = () => { stopPlayback(); playFrac = 1.0; document.getElementById('rngPlay2d').value = 1000; document.getElementById('rngPlay3d').value = 10000; loadLayer2D(CUR_LAYER + 1); };
document.getElementById('btnFit2d').onclick = () => { if (LAYER_CACHE[CUR_LAYER]) { fit2D(LAYER_CACHE[CUR_LAYER]); draw2D(); } };
document.getElementById('btnSeam2d').onclick = zoomSeam2D;
['chk2dThick','chk2dGhost','chk2dCuts','chk2dBridges','chk2dCad','chk2dTravels'].forEach(id => document.getElementById(id).onchange = e => {
  if (id === 'chk2dThick') document.getElementById('chk3dThick').checked = e.target.checked;
  draw2D();
});
document.getElementById('simMode2d').onchange = e => { if (document.getElementById('simMode3d').value !== 'fullsim') document.getElementById('simMode3d').value = e.target.value; draw2D(); };
document.getElementById('simSpeed2d').onchange = e => { document.getElementById('simSpeed3d').value = e.target.value; };
document.getElementById('chkAutoNext2d').onchange = e => { document.getElementById('chkAutoNext').checked = e.target.checked; };
document.getElementById('chkLoop2d').onchange = e => { document.getElementById('chkLoop').checked = e.target.checked; };
document.getElementById('rngPlay2d').oninput = e => {
  stopPlayback();
  playFrac = parseInt(e.target.value, 10) / 1000.0;
  if (!isFullSimActive()) document.getElementById('rngPlay3d').value = Math.round(playFrac * 10000);
  draw2D();
};
document.getElementById('btnPlay').onclick = togglePlayback;

// Keyboard shortcuts: Space=Play/Pause, [ / ]=Prev/Next Layer, Left/Right=Scrub ±2%
window.addEventListener('keydown', async e => {
  if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT')) return;
  if (e.code === 'Space') { e.preventDefault(); togglePlayback(); }
  else if (e.key === '[' || e.key === ']') {
    const dir = e.key === ']' ? 1 : -1;
    if (ACTIVE_TAB === '3d') {
      if (document.getElementById('simMode3d').value === 'fullsim') document.getElementById('simMode3d').value = 'parallel';
      const r = document.getElementById('rngMaxL');
      const nxt = Math.max(0, Math.min(parseInt(r.max, 10), parseInt(r.value, 10) + dir));
      r.value = nxt; updateRangeLabel(); await ensureLayerLoaded(nxt); draw3D();
    } else if (ACTIVE_TAB === '2d') {
      await loadLayer2D(CUR_LAYER + dir);
    }
  } else if (e.code === 'ArrowLeft' || e.code === 'ArrowRight') {
    e.preventDefault();
    stopPlayback();
    if (isFullSimActive()) {
      const tot = Math.max(0.1, FULLSIM_INFO.total_duration_s || 1.0);
      fullSimTime = Math.max(0, Math.min(tot, fullSimTime + (e.code === 'ArrowRight' ? 0.01 * tot : -0.01 * tot)));
      document.getElementById('rngPlay3d').value = Math.round((fullSimTime / tot) * 10000);
      draw3D();
      return;
    }
    playFrac = Math.max(0, Math.min(1, playFrac + (e.code === 'ArrowRight' ? 0.02 : -0.02)));
    document.getElementById('rngPlay2d').value = Math.round(playFrac * 1000);
    document.getElementById('rngPlay3d').value = Math.round(playFrac * 10000);
    if (ACTIVE_TAB === '3d') draw3D(); else draw2D();
  }
});
document.getElementById('chkDiagOnlyInteresting').onchange = renderDiagTable;

// Auto-center & One-Click Process
document.getElementById('btnAutoCenter').onclick = () => {
  if (!OVERVIEW) return;
  const ctr = OVERVIEW.raw_part_center || OVERVIEW.part_center;
  document.getElementById('pCx').value = ctr[0];
  document.getElementById('pCy').value = ctr[1];
  document.getElementById('pAutoPlace').checked = false;
  if (document.getElementById('chkAutoProcess').checked) doProcessAll();
  else doResplit();
};

function collectAllParams() {
  return {
    cx: parseFloat(document.getElementById('pCx').value),
    cy: parseFloat(document.getElementById('pCy').value),
    delta_mm: parseFloat(document.getElementById('pDelta').value),
    stagger_pattern: document.getElementById('pStaggerPattern').value,
    overlap_mm: parseFloat(document.getElementById('pOverlap').value),
    wipe_mm: parseFloat(document.getElementById('pWipe').value),
    seam_delay_s: parseFloat(document.getElementById('pDelay').value),
    flow_fade: document.getElementById('pFlowFade').checked,
    auto_place: document.getElementById('pAutoPlace').checked,
    orca_seam_mode: document.getElementById('pOrcaMode').value,
    orca_preset: document.getElementById('pOrcaPreset').value,
    max_reach_mm: parseFloat(document.getElementById('pReach').value),
    bridge_reach_policy: document.getElementById('pBridgePolicy').value,
    unbacked_bridge_policy: document.getElementById('pUnbackedPolicy').value,
    wave_amplitude_mm: parseFloat(document.getElementById('pWaveAmp').value),
    wave_z_gap_mm: parseFloat(document.getElementById('pWaveGap').value),
    smart_crossover: document.getElementById('pSmartCross').checked,
    protect_internal_bridges: document.getElementById('pIntBridge').checked,
    protect_overhangs: document.getElementById('pOverhang').checked,
    tilt_deg: parseFloat(document.getElementById('cTilt').value),
    safety_margin_mm: parseFloat(document.getElementById('cMargin').value),
    pre_rot_deg: [0, 0, parseFloat(document.getElementById('cRotZ').value) || 0],
    hardware_profile: document.getElementById('cHwProfile').value,
    async_z_pipeline: document.getElementById('cAsyncZ').checked,
    scale_mode: document.getElementById('cScaleMode') ? document.getElementById('cScaleMode').value : 'auto',
  };
}

async function doProcessAll() {
  if (!OVERVIEW) return;
  stopPlayback();
  const body = collectAllParams();
  setBusy(true, `PROCESSING: SPLIT + ZERO-OOZE AVOID [${body.hardware_profile}${body.async_z_pipeline ? ' · ASYNC Z' : ' · SYNC'}]...`);
  try {
    const res = await fetch('/api/process', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    });
    if (!res.ok) throw new Error(await res.text());
    const data = await res.json();
    applyToolheadInfo(data.toolhead);
    await fetchToolhead();
    await applyOverview(data.overview, false);
    await fetchFullSim();
    renderTrustCard(TOOLHEAD_INFO);
    fullSimTime = 0.0;
    document.getElementById('rngPlay3d').value = 0;
    showTab('3d');
    draw3D();
  } catch (err) {
    alert('Processing failed: ' + err.message);
  } finally {
    setBusy(false);
  }
}
document.getElementById('btnProcessAll').onclick = doProcessAll;

async function doResplit() {
  if (!OVERVIEW) return;
  setBusy(true, 'SPLITTING WITH NEW SETTINGS...');
  try {
    const res = await fetch('/api/resplit', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(collectAllParams()),
    });
    if (!res.ok) throw new Error(await res.text());
    FULLSIM_INFO = null; FULLSIM_MESH = null; FULLSIM_VERT_COUNT = 0;
    if (document.getElementById('simMode3d').value === 'fullsim') document.getElementById('simMode3d').value = 'parallel';
    await applyOverview(await res.json());
  } catch (err) {
    alert('Re-split failed: ' + err.message);
  } finally {
    setBusy(false);
  }
}
document.getElementById('btnResplit').onclick = doResplit;

// Upload & Drag-and-Drop (One-Click Parse -> Split -> Zero-Ooze Avoid -> 4D Sim when Auto-Process is ON!)
async function uploadFile(file) {
  stopPlayback();
  const autoProc = document.getElementById('chkAutoProcess').checked;
  setBusy(true, autoProc ? `PROCESSING ${file.name} (PARSE + SPLIT + AVOID)...` : `PARSING & SPLITTING ${file.name}...`);
  try {
    const ab = await file.arrayBuffer();
    const hdrs = { 'X-Filename': encodeURIComponent(file.name) };
    if (autoProc) hdrs['X-Process-Config'] = JSON.stringify(collectAllParams());
    const res = await fetch(autoProc ? '/api/upload?process=1' : '/api/upload', {
      method: 'POST',
      headers: hdrs,
      body: ab,
    });
    if (!res.ok) throw new Error(await res.text());
    const data = await res.json();
    if (autoProc && data && data.overview && data.toolhead) {
      applyToolheadInfo(data.toolhead);
      await applyOverview(data.overview, false);
      await fetchFullSim();
      fullSimTime = 0.0;
      document.getElementById('rngPlay3d').value = 0;
      showTab('3d');
      draw3D();
    } else {
      FULLSIM_INFO = null; FULLSIM_MESH = null; FULLSIM_VERT_COUNT = 0;
      if (document.getElementById('simMode3d').value === 'fullsim') document.getElementById('simMode3d').value = 'parallel';
      await applyOverview(data);
    }
  } catch (err) {
    alert('Upload / processing failed: ' + err.message);
  } finally {
    setBusy(false);
  }
}
async function arrangePlateFiles(files, cloneCount = 1) {
  stopPlayback();
  setBusy(true, `SMART ARRANGING ${files.length * cloneCount} PART(S) INTO Q1–Q4 + SLICING...`);
  try {
    const items = [];
    for (const f of files) {
      const ab = await f.arrayBuffer();
      const bytes = new Uint8Array(ab);
      let bin = '';
      for (let i = 0; i < bytes.length; i += 8192) bin += String.fromCharCode(...bytes.subarray(i, i + 8192));
      items.push({ name: f.name, b64: btoa(bin) });
    }
    const res = await fetch('/api/arrange-plate', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ items, clone_count: cloneCount, patch: collectAllParams() }),
    });
    if (!res.ok) throw new Error(await res.text());
    const data = await res.json();
    if (data.arrange_plan) {
      const ap = data.arrange_plan;
      document.getElementById('arrangeNote').textContent =
        `${ap.mode}: ${ap.seam_isolated_parts} isolated, ${ap.spanning_parts} spanning · balance ${ap.balance_efficiency_pct}% (${ap.theoretical_speedup_x}x)`;
    }
    if (data.overview && data.toolhead) {
      applyToolheadInfo(data.toolhead);
      await applyOverview(data.overview, false);
      await fetchFullSim();
      renderTrustCard(TOOLHEAD_INFO);
      fullSimTime = 0.0;
      document.getElementById('rngPlay3d').value = 0;
      showTab('3d');
      draw3D();
    }
  } catch (err) {
    alert('Smart Arrange failed: ' + err.message);
  } finally { setBusy(false); }
}
document.getElementById('btnUpload').onclick = () => document.getElementById('fileInput').click();
document.getElementById('fileInput').onchange = e => {
  const fl = Array.from(e.target.files || []);
  if (fl.length > 1) arrangePlateFiles(fl, 1);
  else if (fl.length === 1) uploadFile(fl[0]);
};
if (document.getElementById('btnSmartArrange')) {
  document.getElementById('btnSmartArrange').onclick = () => document.getElementById('fileInput').click();
}
if (document.getElementById('btnClone4')) {
  document.getElementById('btnClone4').onclick = async () => {
    stopPlayback();
    setBusy(true, 'CLONING MODEL ×4 INTO DEDICATED Q1–Q4 QUADRANTS...');
    try {
      const res = await fetch('/api/arrange-plate', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ clone_current: 4, patch: collectAllParams() }),
      });
      if (!res.ok) throw new Error(await res.text());
      const data = await res.json();
      if (data.arrange_plan) {
        const ap = data.arrange_plan;
        document.getElementById('arrangeNote').textContent =
          `4× Isolated Plate: balance ${ap.balance_efficiency_pct}% (${ap.theoretical_speedup_x}x, 0 seam cuts!)`;
      }
      if (data.overview && data.toolhead) {
        applyToolheadInfo(data.toolhead);
        await applyOverview(data.overview, false);
        await fetchFullSim();
        renderTrustCard(TOOLHEAD_INFO);
        fullSimTime = 0.0;
        document.getElementById('rngPlay3d').value = 0;
        showTab('3d');
        draw3D();
      }
    } catch (err) {
      alert('Clone ×4 failed (load an STL/OBJ first): ' + err.message);
    } finally { setBusy(false); }
  };
}
window.addEventListener('dragover', e => { e.preventDefault(); document.getElementById('dropOverlay').style.display = 'flex'; });
window.addEventListener('dragleave', e => { if (e.target.id === 'dropOverlay') document.getElementById('dropOverlay').style.display = 'none'; });
window.addEventListener('drop', e => {
  e.preventDefault(); document.getElementById('dropOverlay').style.display = 'none';
  const fl = Array.from(e.dataTransfer.files || []);
  if (fl.length > 1) arrangePlateFiles(fl, 1);
  else if (fl.length === 1) uploadFile(fl[0]);
});

// Toolhead CAD upload, config & 3D collision audit buttons
document.getElementById('btnUploadCad').onclick = () => document.getElementById('cadFileInput').click();
document.getElementById('cadFileInput').onchange = async e => {
  const f = e.target.files[0];
  if (!f) return;
  setBusy(true, `LOADING CAD ${f.name} & COMPUTING Z-SLAB COLLIDER...`);
  try {
    const ab = await f.arrayBuffer();
    const res = await fetch('/api/toolhead/upload', {
      method: 'POST', headers: { 'X-Filename': encodeURIComponent(f.name) }, body: ab,
    });
    if (!res.ok) throw new Error(await res.text());
    applyToolheadInfo(await res.json());
    await fetchToolhead();
  } catch (err) {
    alert('CAD upload failed: ' + err.message);
  } finally { setBusy(false); }
};

async function applyCadConfig(opts = {}) {
  setBusy(true, 'UPDATING 3D TOOLHEAD COLLIDER...');
  try {
    const body = {
      reset_builtin: !!opts.resetBuiltin,
      reset_rev4: !!opts.resetRev4,
      reset_rev5: !!opts.resetRev5,
      reset_rev7: !!opts.resetRev7,
      tilt_deg: parseFloat(document.getElementById('cTilt').value),
      safety_margin_mm: parseFloat(document.getElementById('cMargin').value),
      pre_rot_deg: [0, 0, parseFloat(document.getElementById('cRotZ').value) || 0],
      hardware_profile: document.getElementById('cHwProfile').value,
      async_z_pipeline: document.getElementById('cAsyncZ').checked,
      scale_mode: document.getElementById('cScaleMode') ? document.getElementById('cScaleMode').value : 'auto',
    };
    const res = await fetch('/api/toolhead/config', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    });
    if (!res.ok) throw new Error(await res.text());
    FULLSIM_INFO = null; FULLSIM_MESH = null; FULLSIM_VERT_COUNT = 0;
    if (document.getElementById('simMode3d').value === 'fullsim') document.getElementById('simMode3d').value = 'parallel';
    applyToolheadInfo(await res.json());
    await fetchToolhead();
  } catch (err) {
    alert('CAD update failed: ' + err.message);
  } finally { setBusy(false); }
}
document.getElementById('btnApplyCad').onclick = () => applyCadConfig({});
if (document.getElementById('btnRev7Cad')) {
  document.getElementById('btnRev7Cad').onclick = () => {
    document.getElementById('cTilt').value = 30;
    document.getElementById('cRotZ').value = 0;
    document.getElementById('cMargin').value = 1.0;
    applyCadConfig({ resetRev7: true });
  };
}
if (document.getElementById('btnRev5Cad')) {
  document.getElementById('btnRev5Cad').onclick = () => {
    document.getElementById('cTilt').value = 30;
    document.getElementById('cRotZ').value = 0;
    document.getElementById('cMargin').value = 1.0;
    applyCadConfig({ resetRev5: true });
  };
}
document.getElementById('btnRev4Cad').onclick = () => {
  document.getElementById('cTilt').value = 30;
  document.getElementById('cRotZ').value = 0;
  document.getElementById('cMargin').value = 1.0;
  applyCadConfig({ resetRev4: true });
};
if (document.getElementById('chk3dArms')) document.getElementById('chk3dArms').onchange = draw3D;
if (document.getElementById('chk3dLaser')) document.getElementById('chk3dLaser').onchange = draw3D;
if (document.getElementById('btnJumpMinClr')) {
  document.getElementById('btnJumpMinClr').onclick = () => {
    if (!FULLSIM_INFO || !FULLSIM_INFO.clearance_timeline || !FULLSIM_INFO.clearance_timeline.markers || !FULLSIM_INFO.clearance_timeline.markers.length) return;
    stopPlayback();
    const m0 = FULLSIM_INFO.clearance_timeline.markers[0];
    fullSimTime = m0.t_s;
    document.getElementById('simMode3d').value = 'fullsim';
    document.getElementById('rngPlay3d').value = Math.round((fullSimTime / Math.max(0.1, FULLSIM_INFO.total_duration_s)) * 10000);
    const cs = sampleCadClearanceAt(fullSimTime);
    if (cs && cs[2] > 0) {
      cam3d.tx = 0.5 * (cs[4] + cs[7]);
      cam3d.ty = 0.5 * (cs[5] + cs[8]);
      cam3d.tz = 0.5 * (cs[6] + cs[9]);
      cam3d.dist = 115;
    } else {
      cam3d.tx = OVERVIEW.config.cx; cam3d.ty = OVERVIEW.config.cy;
      cam3d.tz = 22.0;
      cam3d.dist = 135;
    }
    cam3d.yaw = -1.15; cam3d.pitch = 0.42;
    draw3D();
  };
}
document.getElementById('btnResetCad').onclick = () => {
  document.getElementById('cTilt').value = 35;
  document.getElementById('cRotZ').value = 0;
  document.getElementById('cMargin').value = 1.0;
  applyCadConfig({ resetBuiltin: true });
};
document.getElementById('btnRunAudit').onclick = async () => {
  if (!OVERVIEW) return;
  setBusy(true, 'RUNNING FULL MULTI-LAYER 3D CAD COLLISION AUDIT...');
  try {
    const res = await fetch('/api/toolhead/audit', { method: 'POST' });
    if (!res.ok) throw new Error(await res.text());
    applyToolheadInfo(await res.json());
    showTab('diag');
  } catch (err) {
    alert('Collision audit failed: ' + err.message);
  } finally { setBusy(false); }
};
document.getElementById('btnRunAvoid').onclick = async () => {
  if (!OVERVIEW) return;
  stopPlayback();
  const prof = document.getElementById('cHwProfile').value;
  const asyncZ = document.getElementById('cAsyncZ').checked;
  const smartC = document.getElementById('pSmartCross').checked;
  setBusy(true, `RUNNING ZERO-OOZE COLLISION AVOID [${prof}${asyncZ ? ' · ASYNC ±1L' : ' · SYNC'}]...`);
  try {
    const res = await fetch('/api/toolhead/avoid', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ hardware_profile: prof, async_z_pipeline: asyncZ, smart_crossover: smartC }),
    });
    if (!res.ok) throw new Error(await res.text());
    const data = await res.json();
    applyToolheadInfo(data.toolhead);
    await applyOverview(data.overview, false);
    await fetchFullSim();
    renderTrustCard(TOOLHEAD_INFO);
    fullSimTime = 0.0;
    document.getElementById('rngPlay3d').value = 0;
    showTab('3d');
    draw3D();
  } catch (err) {
    alert('Collision avoidance failed: ' + err.message);
  } finally { setBusy(false); }
};

// Export buttons
document.getElementById('btnExportP1S').onclick = () => { if (OVERVIEW) window.location.href = '/api/export/p1s'; };
document.getElementById('btnExportBundle').onclick = () => { if (OVERVIEW) window.location.href = '/api/export/bundle'; };

window.addEventListener('resize', () => { resizeCanvases(); draw3D(); draw2D(); });
initGL();
resizeCanvases();
fetchInitial();
</script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# HTTP Request Handler & Server CLI
# ---------------------------------------------------------------------------

def make_handler(session: VizSession):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            # Keep console quiet unless error
            return

        def _send_bytes(self, data: bytes, content_type: str, status: int = 200, filename: Optional[str] = None) -> None:
            try:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                if filename:
                    self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
                self.end_headers()
                self.wfile.write(data)
            except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError):
                return

        def _send_json(self, obj: Any, status: int = 200) -> None:
            self._send_bytes(json.dumps(obj, separators=(",", ":")).encode("utf-8"), "application/json", status=status)

        def do_GET(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            try:
                if path == "/" or path == "/index.html":
                    self._send_bytes(INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
                elif path == "/api/progress":
                    self._send_json(session.get_progress_json())
                elif path == "/api/overview":
                    if session.overview is None:
                        self._send_bytes(b"No file loaded", "text/plain", status=HTTPStatus.NO_CONTENT)
                    else:
                        self._send_json(session.overview)
                elif path == "/api/mesh3d":
                    self._send_bytes(session.mesh3d_bytes, "application/octet-stream")
                elif path == "/api/fullsim/info":
                    if session.fullsim_info is None:
                        self._send_bytes(b"No collision-avoided full-print schedule yet", "text/plain", status=HTTPStatus.NO_CONTENT)
                    else:
                        self._send_json(session.fullsim_info)
                elif path == "/api/fullsim/mesh":
                    if not session.fullsim_mesh_bytes:
                        self._send_bytes(b"", "application/octet-stream", status=HTTPStatus.NO_CONTENT)
                    else:
                        self._send_bytes(session.fullsim_mesh_bytes, "application/octet-stream")
                elif path == "/api/toolhead/mesh":
                    self._send_bytes(session.collider.webgl_bytes, "application/octet-stream")
                elif path == "/api/toolhead/info":
                    self._send_json(session.toolhead_info_json())
                elif path.startswith("/api/layer/"):
                    idx = int(path.rsplit("/", 1)[1])
                    self._send_json(session.get_layer(idx))
                elif path == "/api/export/p1s":
                    qs_params = urllib.parse.parse_qs(parsed.query)
                    plain = qs_params.get("plain", ["0"])[0] == "1"
                    data, fname, ctype = session.export_p1s_bytes(force_plain_gcode=plain)
                    self._send_bytes(data, ctype, filename=fname)
                elif path == "/api/export/bundle":
                    data, fname = session.export_bundle_zip()
                    self._send_bytes(data, "application/zip", filename=fname)
                else:
                    self._send_bytes(b"Not found", "text/plain", status=404)
            except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError):
                return
            except Exception as exc:
                traceback.print_exc()
                self._send_bytes(f"{type(exc).__name__}: {exc}".encode("utf-8"), "text/plain", status=500)

        def do_POST(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b""
            try:
                if path == "/api/upload":
                    raw_name = self.headers.get("X-Filename", "upload.gcode")
                    fname = urllib.parse.unquote(raw_name)
                    qs_params = urllib.parse.parse_qs(parsed.query)
                    run_proc = qs_params.get("process", ["0"])[0] == "1"
                    cfg_hdr = self.headers.get("X-Process-Config")
                    patch = json.loads(cfg_hdr) if cfg_hdr else None
                    out = session.load_bytes(body, fname, run_avoidance=run_proc, patch=patch)
                    self._send_json(out)
                elif path == "/api/process":
                    patch = json.loads(body.decode("utf-8")) if body else {}
                    self._send_json(session.process_all(patch))
                elif path == "/api/resplit":
                    patch = json.loads(body.decode("utf-8"))
                    ov = session.resplit(patch)
                    self._send_json(ov)
                elif path == "/api/toolhead/upload":
                    raw_name = self.headers.get("X-Filename", "toolhead.stl")
                    fname = urllib.parse.unquote(raw_name)
                    self._send_json(session.load_toolhead_bytes(body, fname))
                elif path == "/api/toolhead/config":
                    patch = json.loads(body.decode("utf-8"))
                    self._send_json(session.update_toolhead_config(patch))
                elif path == "/api/toolhead/audit":
                    self._send_json(session.run_collision_audit())
                elif path == "/api/arrange-plate":
                    req_j = json.loads(body.decode("utf-8")) if body else {}
                    patch = req_j.get("patch")
                    clone_cur = int(req_j.get("clone_current", 0))
                    if clone_cur > 0:
                        if not session.raw_model_bytes or not session.raw_model_name.lower().endswith((".stl", ".obj")):
                            raise RuntimeError("Load an .stl or .obj model first to use Clone x4.")
                        items = [(session.raw_model_name, session.raw_model_bytes)]
                        out = session.arrange_plate_models(items, clone_count=clone_cur, patch=patch)
                    else:
                        raw_items = req_j.get("items", [])
                        if not raw_items:
                            raise RuntimeError("No STL/OBJ items provided for Smart Arrange.")
                        items = [(str(it["name"]), base64.b64decode(it["b64"])) for it in raw_items]
                        out = session.arrange_plate_models(items, clone_count=int(req_j.get("clone_count", 1)), patch=patch)
                    self._send_json(out)
                elif path == "/api/toolhead/avoid":
                    patch = json.loads(body.decode("utf-8")) if body else {}
                    self._send_json(
                        session.run_collision_avoidance(
                            hardware_profile=patch.get("hardware_profile"),
                            async_z_pipeline=patch.get("async_z_pipeline"),
                            smart_crossover=patch.get("smart_crossover"),
                        )
                    )
                else:
                    self._send_bytes(b"Not found", "text/plain", status=404)
            except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError):
                return
            except Exception as exc:
                traceback.print_exc()
                self._send_bytes(f"{type(exc).__name__}: {exc}".encode("utf-8"), "text/plain", status=500)

    return Handler


def export_static_studio_html(session: VizSession, out_html: Path, max_2d_layers: int = 36) -> Path:
    """Write a standalone zero-server HTML snapshot containing the full 60 FPS WebGL 3D mesh
    + embedded lossless 2D geometry (with Layer L-1 ghost ribs & playback) for key layers.
    """
    if session.job is None or session.overview is None:
        raise RuntimeError("No G-code loaded in session.")
    job = session.job
    # Pick key 2D layers: L0, L1, all bridge/rib/wave-pier/violation layers, plus evenly spaced slices
    picks: set[int] = {0}
    if len(job.layers) > 1:
        picks.add(1)
    interesting = [
        sl.layer_idx for sl in job.layers
        if (sl.bridges_protected + sl.internal_bridges_protected + sl.bridges_rib_anchored
            + sl.bridges_wave_pier_split + sl.bridges_midair_stitched + sl.wave_pier_paths) > 0
    ]
    if len(interesting) <= max_2d_layers - 2:
        picks.update(interesting)
    else:
        step = max(1, len(interesting) // max(1, max_2d_layers - 4))
        picks.update(interesting[::step])
        picks.add(interesting[-1])
    # Fill up to max_2d_layers with evenly spaced layers across height
    if len(picks) < min(max_2d_layers, len(job.layers)):
        stride = max(1, len(job.layers) // max(1, max_2d_layers - len(picks)))
        for idx in range(0, len(job.layers), stride):
            picks.add(idx)
            if len(picks) >= max_2d_layers:
                break

    # Run collision audit if not yet computed so offline HTML includes full 3D collision events!
    if session.collision_audit is None:
        session.run_collision_audit()
    if session.collision_audit:
        for ev in session.collision_audit.get("events", [])[:12]:
            picks.add(ev["layer"])

    layers_detail = {
        str(i): build_layer_detail_json(
            job, i,
            sched_layer=(session.schedule.layers[i] if (session.schedule is not None and i < len(session.schedule.layers)) else None),
        )
        for i in sorted(picks)
    }
    emb = {
        "overview": session.overview,
        "mesh_b64": base64.b64encode(session.mesh3d_bytes).decode("ascii"),
        "toolhead_b64": base64.b64encode(session.collider.webgl_bytes).decode("ascii"),
        "toolhead_info": session.toolhead_info_json(),
        "layers_detail": layers_detail,
        "fullsim_info": session.fullsim_info,
        "fullsim_mesh_b64": base64.b64encode(session.fullsim_mesh_bytes).decode("ascii") if session.fullsim_mesh_bytes else None,
    }
    inject = f"<script>window.__EMBEDDED__ = {json.dumps(emb, separators=(',', ':'))};</script>\n<script>"
    html = INDEX_HTML.replace("<script>", inject, 1)
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html, encoding="utf-8")
    return out_html


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Quadrinator Interactive 3D + 2D G-code Visualizer Web App")
    p.add_argument("input", nargs="?", type=Path, default=None, help="Optional .gcode or .gcode.3mf to pre-load")
    p.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    p.add_argument("--port", type=int, default=8765, help="Bind port (default: 8765)")
    p.add_argument("--no-browser", action="store_true", help="Do not auto-open browser tab")
    p.add_argument("--toolhead-stl", type=Path, default=None, help="Optional custom nozzle/toolhead CAD file (.stl or .obj)")
    p.add_argument("--parametric-chc", action="store_true", help="Use bare parametric Ref_CHC_XL instead of actual Rev 4.0 B-Rep CAD export")
    p.add_argument("--tilt-deg", type=float, default=None, help="Toolhead outward tilt angle in degrees (default: 30.0 for Rev 4.0 CAD, 35.0 for parametric)")
    p.add_argument("--toolhead-rot-z", type=float, default=0.0, help="Toolhead Z pre-rotation in degrees (0.0 for Rev 4.0 already-clocked CAD)")
    p.add_argument("--max-reach", type=float, default=10.0, help="Quadrant crossover max_reach_mm (default: 10.0 mm matching Rev 4.0 138 mm stroke)")
    p.add_argument("--stagger-pattern", choices=("even-odd", "ortho-cycle", "quad-cycle"), default="ortho-cycle", help="Layer-to-layer seam stagger pattern (default: ortho-cycle)")
    p.add_argument("--auto-place", action="store_true", help="Automatically optimize XY bed placement for balanced Q1-Q4 quadrant load")
    p.add_argument("--smart-crossover", action="store_true", default=True, help="Enable Smart Adaptive Seam + Crossover (default: on)")
    p.add_argument("--no-smart-crossover", dest="smart_crossover", action="store_false", help="Disable Smart Adaptive Seam + Crossover")
    p.add_argument("--avoid-collisions", action="store_true", help="Pre-run 4-tier zero-ooze 3D CAD collision avoidance on load")
    p.add_argument("--async-layers", action="store_true", help="Enable +/-1..3-layer independent Corner-Z async pipelining")
    p.add_argument("--hardware-profile", choices=("slicer", "24v_30k", "48v_45k", "48v_60k"), default="48v_45k", help="Hardware kinematics speed profile for collision avoidance & full-print simulation")
    p.add_argument("--static-html", type=Path, default=None, help="Export a self-contained offline 3D+2D HTML studio file and exit (no server needed)")
    args = p.parse_args(argv)

    session = VizSession()
    session.hardware_profile = args.hardware_profile
    session.async_z_pipeline = bool(args.async_layers)
    session.cfg.smart_crossover = bool(args.smart_crossover)
    session.cfg.stagger_pattern = str(args.stagger_pattern)
    session.cfg.auto_place = bool(args.auto_place)
    session.cfg.max_reach_mm = float(args.max_reach)
    if args.parametric_chc:
        session.update_toolhead_config({"reset_builtin": True, "tilt_deg": args.tilt_deg if args.tilt_deg is not None else 35.0})
    elif args.toolhead_stl is not None and args.toolhead_stl.exists():
        session.load_toolhead_bytes(args.toolhead_stl.read_bytes(), args.toolhead_stl.name)
    if args.tilt_deg is not None or abs(args.toolhead_rot_z) > 1e-4:
        patch_th: dict[str, Any] = {}
        if args.tilt_deg is not None:
            patch_th["tilt_deg"] = args.tilt_deg
        if abs(args.toolhead_rot_z) > 1e-4:
            patch_th["pre_rot_deg"] = [0.0, 0.0, args.toolhead_rot_z]
        session.update_toolhead_config(patch_th)
    initial_file = args.input
    if initial_file is None:
        default_benchy = Path("reports/benchy_p1s_test/3dbenchy_input.gcode.3mf")
        if default_benchy.exists():
            initial_file = default_benchy

    if initial_file is not None and initial_file.exists():
        print(f"Pre-loading {initial_file} ...")
        ov = session.load_file(initial_file)
        print(f"Loaded {ov['source_name']}: {ov['stats']['layer_count']} layers, "
              f"reach violations={ov['stats']['reach_violation_count']}, "
              f"wave piers={ov['stats']['wave_pier_paths_total']} ({ov['split_elapsed_s']}s)")
        if args.avoid_collisions:
            mode_tag = "ASYNC +/-1L" if session.async_z_pipeline else "SYNC"
            print(f"Running 4-tier zero-ooze 3D CAD collision avoidance [{session.hardware_profile} | {mode_tag}]...")
            res_av = session.run_collision_avoidance(
                hardware_profile=session.hardware_profile,
                async_z_pipeline=session.async_z_pipeline,
                smart_crossover=session.cfg.smart_crossover,
            )
            av = res_av["toolhead"]["avoidance"]
            print(f"Collision Avoidance: {av['verdict']} | T={av['scheduled_parallel_s']}s ({av['scheduled_speedup_x']}x) | crashes={av['crashes']} | min_clr={av['min_clr_mm']}mm | zero-stop={av['zero_stop_pct']}%")

    if args.static_html is not None:
        out_p = export_static_studio_html(session, args.static_html)
        print(f"Wrote standalone offline 3D+2D studio HTML: {out_p} ({out_p.stat().st_size / 1e6:.2f} MB)")
        return 0

    server = ThreadingHTTPServer((args.host, args.port), make_handler(session))
    server.daemon_threads = True
    url = f"http://{args.host}:{args.port}/"
    print(f"Quadrinator Studio running at {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Quadrinator Studio.")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
