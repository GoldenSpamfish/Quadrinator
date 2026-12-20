#!/usr/bin/env python3
"""Quadrinator 4-Quadrant G-code Post-Processor & Single-Nozzle Seam Simulator.

A `;TYPE:`-aware G-code post-processor for OrcaSlicer / Bambu Studio `.gcode` files
(Bambu Lab P1S / X1C / H2D `256 x 256 mm` format, `M83` relative or `M82` absolute E,
including automatic `G2`/`G3` arc linearization and `G91` Z-hop handling).

Capabilities:
  1. Staggered brick-wall quadrant splitting (`±delta_mm` alternating on even/odd layers)
     with exact proportional `E` interpolation, closed-loop wrap merging, tunable bead
     overlap (`--overlap-mm`), optional scarf `--flow-fade`, and cut-end `--wipe-mm`.
  2. Bridge, internal-bridge, and overhang-wall protection: never chops `;TYPE:Bridge`
     strands in mid-air; decomposes serpentine bridges at anchored turn-arounds,
     alternates consecutive seam-crossing strands across adjacent quadrants, and emits
     structured `;QUAD_YIELD` markers whenever a path crosses nominal `x=cx` or `y=cy`.
  3. Two output modes:
       --single-nozzle-sim : Single printable `.gcode` executing Q1->Q2->Q3->Q4 per layer
                             (with optional `--seam-delay-s`) for immediate P1S/H2D tests.
       --quad-bundle       : 4 synchronized Klipper files (`q1.gcode`..`q4.gcode`) with
                             `;SYNC_LAYER N` & `;QUAD_YIELD` markers + `manifest.json`
                             and parallel timing / reach summary.
  4. Visual layer inspector (`--plot-layer N`): Self-contained interactive Minimal Dark
     Engineering HTML plot (zero third-party dependencies) plus optional SVG or
     matplotlib PNG export.

Quadrant Convention (centered at bed center `cx, cy`, e.g. `128, 128`):
  Q2 (-X, +Y) | Q1 (+X, +Y)
  ------------+------------
  Q3 (-X, -Y) | Q4 (+X, -Y)
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import re
import statistics
import sys
import zipfile
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional

# ---------------------------------------------------------------------------
# Constants & Feature Classification
# ---------------------------------------------------------------------------

EPS = 1e-7

# Bambu P1S / X1C front-left mechanical filament cutter exclusion zone (mm)
BAMBU_CUTTER_MAX_X = 20.0
BAMBU_CUTTER_MAX_Y = 30.0

# Canonical normalized feature types
BRIDGE_TYPES = frozenset({"bridge", "bridge infill"})
INTERNAL_BRIDGE_TYPES = frozenset({"internal bridge", "internal bridge infill"})
OVERHANG_TYPES = frozenset({"overhang wall", "overhang perimeter"})

# Minimal Dark Engineering UI palette for Q1-Q4
QUAD_COLORS = {
    1: "#f26c1d",  # Signal Orange (NE: +X, +Y)
    2: "#2ec4b6",  # Teal Cyan     (NW: -X, +Y)
    3: "#e6b800",  # Amber Gold    (SW: -X, -Y)
    4: "#a78bfa",  # Violet        (SE: +X, -Y)
}
QUAD_LABELS = {
    1: "Q1 (+X,+Y NE)",
    2: "Q2 (-X,+Y NW)",
    3: "Q3 (-X,-Y SW)",
    4: "Q4 (+X,-Y SE)",
}

PARAM_RE = re.compile(r"([A-Za-z])([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)")
CMD_RE = re.compile(r"^\s*([GMgm])0*(\d+)\b")


# ---------------------------------------------------------------------------
# Configuration & Data Structures
# ---------------------------------------------------------------------------

@dataclass
class SplitterConfig:
    cx: float = 128.0
    cy: float = 128.0
    bed_x: float = 256.0
    bed_y: float = 256.0
    delta_mm: float = 1.5
    stagger_pattern: str = "even-odd"  # "even-odd" | "quad-cycle" | "ortho-cycle"
    overlap_mm: float = 0.3
    overlap_flow: float = 1.0          # used when flow_fade is False
    flow_fade: bool = False
    flow_fade_mm: Optional[float] = None  # defaults to overlap_mm if > 0 else 0.4
    flow_fade_min: float = 0.0
    flow_fade_steps: int = 4
    wipe_mm: float = 0.0
    wipe_retract_fraction: float = 0.7
    wipe_speed_mm_s: float = 40.0
    protect_internal_bridges: bool = True
    protect_overhangs: bool = True
    max_overhang_protect_mm: float = 35.0
    # 3-Tier Bridge Reach Engine (for unsupported parts under hardware max_reach_mm)
    bridge_reach_policy: str = "smart"         # "smart" | "keep-whole"
    unbacked_bridge_policy: str = "wave-pier"  # "wave-pier" | "midair-stitch" | "keep-whole"
    rib_support_tol_mm: float = 0.45           # Layer L-1 XY support match radius for bridges
    overhang_support_tol_mm: float = 0.65      # Layer L-1 XY support match radius for overhangs
    wave_amplitude_mm: float = 1.2             # Sinusoidal wave-pier lateral amplitude (mm)
    wave_wavelength_mm: float = 6.0            # Sinusoidal wave-pier wavelength (mm)
    wave_z_gap_mm: float = 0.20                # Breakaway vertical air gap below bridge (mm)
    wave_xy_clearance_mm: float = 0.65         # XY keepout clearance from lower part walls (mm)
    midair_overlap_mm: float = 0.60            # Nose-to-nose overlap for experimental midair-stitch
    midair_cool_dwell_s: float = 0.40          # Brief tip-freeze dwell in single-nozzle-sim midair-stitch
    # Seam simulation & motion parameters
    seam_delay_s: float = 0.0
    delay_park_xy: Optional[tuple[float, float]] = None
    quad_order: tuple[int, ...] = (1, 2, 3, 4)
    retract_mm: Optional[float] = None
    retract_speed_mm_s: Optional[float] = None
    unretract_speed_mm_s: Optional[float] = None
    z_hop_mm: Optional[float] = None
    travel_speed_mm_s: Optional[float] = None
    z_speed_mm_s: float = 20.0
    min_travel_retract_mm: float = 1.5
    # Output & kinematic estimation
    e_mode: str = "auto"  # "auto" | "relative" | "absolute"
    center_origin: bool = False
    klipper_sync_macro: Optional[str] = None
    max_reach_mm: float = 10.0         # Quadrinator Rev 4.0 full crossover stroke: 138 - 128 = 10.0 mm (-10..+128 mm)
    smart_crossover: bool = False      # Adaptive weighted-median split + intact bridges + keep small loops/crossers whole within max_reach_mm
    smart_crossover_max_len_mm: float = 24.0
    smart_crossover_closed_max_len_mm: float = 48.0
    shift_xy: tuple[float, float] = (0.0, 0.0)   # Optional part placement XY shift on bed (mm)
    rotate_deg: float = 0.0                      # Optional part placement rotation around (cx, cy) (deg)
    auto_place: bool = False                     # Auto-optimize rigid bed (shift_xy, rotate_deg) for 4-quadrant balance!
    est_accel_mm_s2: float = 20000.0   # Quadrinator system.yaml target accel
    est_sync_overhead_s: float = 0.05  # per-layer Unix socket sync overhead
    arc_max_chord_err_mm: float = 0.015
    arc_max_chord_len_mm: float = 0.35
    respect_native_quad_tags: bool = True  # Preserve native ;QUAD_OWNER Q1..Q4 tags from Quadrinator-Orca C++ fork


@dataclass
class ModalState:
    fan_cmds: dict[str, str] = field(default_factory=dict)
    accel_cmd: Optional[str] = None
    pa_cmd: Optional[str] = None
    feature_type: str = "Unknown"
    width_mm: Optional[float] = None
    height_mm: Optional[float] = None
    native_quad_owner: int = 0

    def clone(self) -> ModalState:
        return ModalState(
            fan_cmds=dict(self.fan_cmds),
            accel_cmd=self.accel_cmd,
            pa_cmd=self.pa_cmd,
            feature_type=self.feature_type,
            width_mm=self.width_mm,
            height_mm=self.height_mm,
            native_quad_owner=self.native_quad_owner,
        )


@dataclass(slots=True)
class Segment:
    x0: float
    y0: float
    x1: float
    y1: float
    z: float
    de: float
    feedrate: float
    flow_factor: float = 1.0
    is_overlap: bool = False

    @property
    def length(self) -> float:
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)


@dataclass
class ExtrusionPath:
    segments: list[Segment]
    feature_type: str
    modal: ModalState
    layer_idx: int
    z: float
    quadrant: int = 0
    is_protected: bool = False
    protection_reason: str = ""
    start_is_cut: bool = False
    end_is_cut: bool = False
    cut_axes: set[str] = field(default_factory=set)
    yield_neighbors: list[int] = field(default_factory=list)
    yield_axes: str = ""
    max_intrusion_mm: float = 0.0
    yield_reason: str = ""
    source_path_id: int = 0

    @property
    def start_xy(self) -> tuple[float, float]:
        s = self.segments[0]
        return (s.x0, s.y0)

    @property
    def end_xy(self) -> tuple[float, float]:
        s = self.segments[-1]
        return (s.x1, s.y1)

    @property
    def total_length(self) -> float:
        return sum(s.length for s in self.segments)

    @property
    def total_e(self) -> float:
        return sum(s.de for s in self.segments)

    @property
    def bbox(self) -> tuple[float, float, float, float]:
        xs = [self.segments[0].x0] + [s.x1 for s in self.segments]
        ys = [self.segments[0].y0] + [s.y1 for s in self.segments]
        return (min(xs), min(ys), max(xs), max(ys))


@dataclass
class LayerData:
    layer_idx: int
    z: float
    layer_height: float
    preamble_lines: list[str] = field(default_factory=list)
    paths: list[ExtrusionPath] = field(default_factory=list)
    epilogue_lines: list[str] = field(default_factory=list)
    native_quad_split: Optional[dict[str, Any]] = None


@dataclass
class ParsedGcode:
    preamble_lines: list[str]
    layers: list[LayerData]
    epilogue_lines: list[str]
    input_e_relative: bool
    detected_retract_mm: float
    detected_retract_speed_mm_s: float
    detected_z_hop_mm: float
    detected_travel_speed_mm_s: float
    input_total_e: float
    input_total_extrusion_len_mm: float
    input_arcs_linearized: int
    input_path_count: int
    layer0_initial_prime_mm: float = 0.0
    feature_tag_prefix: str = ";TYPE:"
    width_tag_prefix: str = ";WIDTH:"
    is_native_quad_gcode: bool = False
    native_quad_mode: str = ""
    native_quad_path_count: int = 0


@dataclass
class SplitLayerResult:
    layer_idx: int
    z: float
    layer_height: float
    x_split: float
    y_split: float
    dx_stagger: float
    dy_stagger: float
    preamble_lines: list[str]
    epilogue_lines: list[str]
    quad_paths: dict[int, list[ExtrusionPath]]  # 1..4 -> ordered paths
    cut_points: list[tuple[float, float, str]]  # (x, y, axis)
    seam_cuts: int = 0
    bridges_protected: int = 0
    internal_bridges_protected: int = 0
    overhangs_protected: int = 0
    bridges_rib_anchored: int = 0
    bridges_wave_pier_split: int = 0
    bridges_midair_stitched: int = 0
    wave_pier_paths: int = 0
    bridge_quad_counts: dict[int, int] = field(default_factory=lambda: {1: 0, 2: 0, 3: 0, 4: 0})
    yield_events: list[dict[str, Any]] = field(default_factory=list)


@dataclass
class SplitJobResult:
    parsed: ParsedGcode
    config: SplitterConfig
    layers: list[SplitLayerResult]
    stats: dict[str, Any]


# ---------------------------------------------------------------------------
# Geometry & G-code Helpers
# ---------------------------------------------------------------------------

def norm_type(feature_type: str) -> str:
    return " ".join(feature_type.strip().lower().split())


def parse_gcode_line(line: str) -> tuple[Optional[str], dict[str, float], str]:
    """Return (normalized_cmd, params_dict, comment_text)."""
    stripped = line.rstrip("\r\n")
    semi = stripped.find(";")
    if semi >= 0:
        code_part = stripped[:semi].strip()
        comment = stripped[semi + 1:].strip()
    else:
        code_part = stripped.strip()
        comment = ""

    if not code_part:
        return None, {}, comment

    m = CMD_RE.match(code_part)
    if not m:
        return None, {}, comment

    cmd = f"{m.group(1).upper()}{int(m.group(2))}"
    rest = code_part[m.end():]
    params: dict[str, float] = {}
    for k, v in PARAM_RE.findall(rest):
        try:
            params[k.upper()] = float(v)
        except ValueError:
            pass
    return cmd, params, comment


def quadrant_of_point(x: float, y: float, x_split: float, y_split: float) -> int:
    """Deterministic half-open quadrant assignment (1=NE, 2=NW, 3=SW, 4=SE)."""
    east = x >= x_split
    north = y >= y_split
    if east and north:
        return 1
    if (not east) and north:
        return 2
    if (not east) and (not north):
        return 3
    return 4


def split_plane_for_layer(layer_idx: int, cfg: SplitterConfig) -> tuple[float, float, float, float]:
    """Return (x_split, y_split, dx_stagger, dy_stagger) for layer_idx."""
    d = cfg.delta_mm
    if cfg.stagger_pattern == "quad-cycle":
        cycle = [(+d, +d), (-d, +d), (-d, -d), (+d, -d)]
        dx, dy = cycle[layer_idx % 4]
    elif cfg.stagger_pattern == "ortho-cycle":
        # 4-cycle orthogonal brick-wall stagger: BOTH X and Y jump by delta every single layer
        # (never stacking vertically) while keeping one axis centered -> halves per-layer corner skew!
        cycle = [(+d, 0.0), (0.0, +d), (-d, 0.0), (0.0, -d)]
        dx, dy = cycle[layer_idx % 4]
    else:
        # Default: alternate X and Y split planes by ±delta on even vs odd layers
        sign = 1.0 if (layer_idx % 2 == 0) else -1.0
        dx, dy = sign * d, sign * d
    return (cfg.cx + dx, cfg.cy + dy, dx, dy)


def linearize_arc(
    cmd: str,
    x0: float,
    y0: float,
    z0: float,
    x1: float,
    y1: float,
    z1: float,
    params: dict[str, float],
    de: float,
    feedrate: float,
    max_chord_err: float = 0.015,
    max_chord_len: float = 0.35,
) -> list[Segment]:
    """Convert G2 (CW) or G3 (CCW) arc into G1 chord segments conserving total E."""
    cw = cmd == "G2"
    if "I" in params or "J" in params:
        cx_a = x0 + params.get("I", 0.0)
        cy_a = y0 + params.get("J", 0.0)
        r = math.hypot(x0 - cx_a, y0 - cy_a)
    elif "R" in params:
        r_raw = params["R"]
        r = abs(r_raw)
        dx = x1 - x0
        dy = y1 - y0
        chord = math.hypot(dx, dy)
        if chord < EPS or r < chord / 2.0 - 1e-4:
            return [Segment(x0, y0, x1, y1, z1, de, feedrate)]
        h_sq = max(0.0, r * r - (chord * 0.5) ** 2)
        h = math.sqrt(h_sq)
        mx = 0.5 * (x0 + x1)
        my = 0.5 * (y0 + y1)
        # Left normal of chord
        nx = -dy / chord
        ny = dx / chord
        # CCW with R>0 takes center on left; CW with R>0 takes center on right; R<0 flips
        side = (-1.0 if cw else 1.0) * (1.0 if r_raw >= 0.0 else -1.0)
        cx_a = mx + side * h * nx
        cy_a = my + side * h * ny
    else:
        return [Segment(x0, y0, x1, y1, z1, de, feedrate)]

    if r < 1e-5:
        return [Segment(x0, y0, x1, y1, z1, de, feedrate)]

    a0 = math.atan2(y0 - cy_a, x0 - cx_a)
    a1 = math.atan2(y1 - cy_a, x1 - cx_a)
    two_pi = 2.0 * math.pi

    if cw:
        sweep = (a0 - a1) % two_pi
        if sweep <= 1e-9 and math.hypot(x1 - x0, y1 - y0) < 1e-4:
            sweep = two_pi
        dtheta = -sweep
    else:
        sweep = (a1 - a0) % two_pi
        if sweep <= 1e-9 and math.hypot(x1 - x0, y1 - y0) < 1e-4:
            sweep = two_pi
        dtheta = sweep

    arc_len = abs(dtheta) * r
    if arc_len < 1e-6:
        return []

    # Step count from sagitta tolerance & max chord length
    if r > max_chord_err:
        max_step_ang = 2.0 * math.acos(max(-1.0, min(1.0, 1.0 - max_chord_err / r)))
    else:
        max_step_ang = math.pi / 4.0
    n_err = math.ceil(abs(dtheta) / max(max_step_ang, 1e-3))
    n_len = math.ceil(arc_len / max(max_chord_len, 0.05))
    n_steps = max(2, min(256, max(n_err, n_len)))

    segs: list[Segment] = []
    px, py, pz = x0, y0, z0
    de_step = de / n_steps
    for i in range(1, n_steps + 1):
        frac = i / n_steps
        if i == n_steps:
            nx, ny, nz = x1, y1, z1
        else:
            ang = a0 + dtheta * frac
            nx = cx_a + r * math.cos(ang)
            ny = cy_a + r * math.sin(ang)
            nz = z0 + (z1 - z0) * frac
        segs.append(Segment(px, py, nx, ny, nz, de_step, feedrate))
        px, py, pz = nx, ny, nz
    return segs


# ---------------------------------------------------------------------------
# OrcaSlicer / Bambu Studio G-code Parser
# ---------------------------------------------------------------------------

def _is_layer_marker_comment(comment: str) -> bool:
    c = comment.strip()
    cu = c.upper()
    if cu in ("CHANGE_LAYER", "LAYER_CHANGE"):
        return True
    if cu.startswith("LAYER:") or cu.startswith("LAYER "):
        # Avoid matching "; LAYER_HEIGHT: 0.2"
        if not cu.startswith("LAYER_HEIGHT"):
            return True
    if c.lower().startswith("layer num/total_layer_count:"):
        return True
    return False


def _is_explicit_end_marker(comment: str, seen_body: bool) -> bool:
    if not seen_body:
        return False
    c = comment.strip()
    # Ignore slicer config key=value comments (e.g. "; machine_end_gcode = ...")
    if "=" in c:
        return False
    cu = c.upper()
    return (
        cu.startswith("EXECUTABLE_BLOCK_END")
        or cu.startswith("CONFIG_BLOCK_START")
        or cu.startswith("END_GCODE")
        or cu.startswith("END_OF_PRINT")
        or cu.startswith("MACHINE_END_GCODE")
        or cu.startswith("FILAMENT_END_GCODE")
        or cu.startswith("END GCODE")
        or cu.startswith("PRINT_END")
    )


def _parse_feature_comment(comment: str) -> Optional[tuple[str, str]]:
    """Return (feature_name, tag_prefix) for `;TYPE:...` or Bambu `; FEATURE: ...`."""
    c = comment.strip()
    cu = c.upper()
    if cu.startswith("TYPE:"):
        return c.split(":", 1)[1].strip(), ";TYPE:"
    if cu.startswith("FEATURE:"):
        return c.split(":", 1)[1].strip(), "; FEATURE: "
    return None


def _extract_comment_float(comment: str, prefixes: tuple[str, ...]) -> Optional[float]:
    c = comment.strip()
    cu = c.upper()
    for p in prefixes:
        if cu.startswith(p):
            rest = c[len(p):].strip().lstrip(":").strip()
            m = re.match(r"([+-]?(?:\d+\.?\d*|\.\d+))", rest)
            if m:
                try:
                    return float(m.group(1))
                except ValueError:
                    return None
    return None


def parse_gcode_file(lines: list[str], cfg: SplitterConfig, progress_cb: Optional[Any] = None) -> ParsedGcode:
    """Parse OrcaSlicer / Bambu Studio G-code into preamble, structured layers, and epilogue."""
    # First pass: locate end-of-printing boundary cleanly (ignoring header CONFIG_BLOCK_START)
    explicit_end_idx = len(lines)
    seen_body = False
    for idx, raw in enumerate(lines):
        _, _, comment = parse_gcode_line(raw)
        if not comment:
            continue
        cu = comment.strip().upper()
        if cu.startswith("EXECUTABLE_BLOCK_START") or _is_layer_marker_comment(comment):
            seen_body = True
            continue
        if _is_explicit_end_marker(comment, seen_body):
            explicit_end_idx = idx
            break

    # State variables for full parse up to explicit_end_idx
    x = 0.0
    y = 0.0
    z = 0.0
    e_abs = 0.0
    feedrate = 3000.0
    rel_xyz = False
    rel_e = False
    detected_e_mode: Optional[bool] = None

    modal = ModalState()
    in_layers = False
    preamble_lines: list[str] = []
    layers: list[LayerData] = []
    current_layer: Optional[LayerData] = None
    current_path: Optional[ExtrusionPath] = None
    path_counter = 0

    # Heuristic telemetry for retract / Z-hop / travel speeds
    # Accumulate consecutive negative dE (wipe-retract + standalone retract) so
    # Bambu Studio / OrcaSlicer "Wipe while retracting" (70% wipe + 30% retract)
    # reports the true full retraction length (e.g. 0.8 mm instead of 0.24 mm).
    retract_lens: list[float] = []
    retract_speeds: list[float] = []
    travel_speeds: list[float] = []
    z_hops: list[float] = []
    pending_retract_accum: float = 0.0
    last_print_z: Optional[float] = None
    in_z_hop = False
    z_hop_delta = 0.0

    arcs_linearized = 0
    input_total_e = 0.0
    input_total_len = 0.0
    layer0_net_e_before_first_ext = 0.0
    seen_any_layer_extrusion = False
    feature_tag_prefix: Optional[str] = None
    width_tag_prefix: Optional[str] = None
    is_native_quad_gcode = False
    native_quad_mode = ""

    # Lines captured after the last extrusion in the current layer (for end-gcode separation)
    layer_trailing_lines: list[tuple[int, str]] = []

    def flush_path() -> None:
        nonlocal current_path
        if current_path is not None and current_path.segments:
            assert current_layer is not None
            current_layer.paths.append(current_path)
        current_path = None

    def layer_has_extrusions() -> bool:
        return current_layer is not None and (bool(current_layer.paths) or current_path is not None)

    def start_new_layer(initial_line: str) -> None:
        nonlocal current_layer, in_layers
        flush_path()
        modal.native_quad_owner = 0
        in_layers = True
        # Coalesce consecutive layer markers if current layer has no extrusions yet
        if current_layer is not None and not current_layer.paths:
            current_layer.preamble_lines.append(initial_line)
            return
        idx_l = len(layers)
        current_layer = LayerData(
            layer_idx=idx_l,
            z=z,
            layer_height=modal.height_mm or 0.2,
            preamble_lines=[initial_line],
        )
        layers.append(current_layer)

    def append_extrusion_segments(segs: list[Segment]) -> None:
        nonlocal current_path, path_counter, input_total_e, input_total_len, last_print_z
        nonlocal current_layer, in_layers
        if not segs:
            return
        if not in_layers or current_layer is None:
            # Should only happen in preamble (purge line) -> ignore as layer geometry
            return

        # Any buffered post-extrusion lines on this layer were inter-path lines, not end-gcode
        layer_trailing_lines.clear()

        for seg in segs:
            input_total_e += seg.de
            input_total_len += seg.length
            last_print_z = seg.z
            if current_layer.z <= 0.0 and seg.z > 0.0:
                current_layer.z = seg.z

            # Check if continuous with current_path
            can_extend = (
                current_path is not None
                and current_path.feature_type == modal.feature_type
                and current_path.quadrant == modal.native_quad_owner
                and current_path.modal.fan_cmds == modal.fan_cmds
                and current_path.modal.accel_cmd == modal.accel_cmd
                and current_path.modal.pa_cmd == modal.pa_cmd
                and abs(current_path.z - seg.z) < 0.05
                and math.hypot(
                    current_path.segments[-1].x1 - seg.x0,
                    current_path.segments[-1].y1 - seg.y0,
                ) < 0.05
            )
            if can_extend:
                assert current_path is not None
                current_path.segments.append(seg)
            else:
                flush_path()
                path_counter += 1
                current_path = ExtrusionPath(
                    segments=[seg],
                    feature_type=modal.feature_type,
                    modal=modal.clone(),
                    layer_idx=current_layer.layer_idx,
                    z=seg.z,
                    quadrant=modal.native_quad_owner,
                    source_path_id=path_counter,
                )

    prog_step = max(1, explicit_end_idx // 20)
    for line_idx in range(explicit_end_idx):
        if progress_cb is not None and (line_idx % prog_step == 0):
            progress_cb(f"Parsing G-code ({line_idx:,} / {explicit_end_idx:,} lines)", line_idx / max(1, explicit_end_idx))
        raw = lines[line_idx].rstrip("\r\n")
        cmd, params, comment = parse_gcode_line(raw)

        # Parse comment metadata
        if comment:
            cu = comment.strip().upper()
            # Layer change detection
            if _is_layer_marker_comment(comment):
                start_new_layer(raw)
                continue

            # Native Quadrinator-Orca C++ tags (;QUAD_SPLIT & ;QUAD_OWNER Q1..Q4)
            if cu.startswith("QUAD_SPLIT"):
                is_native_quad_gcode = True
                kv: dict[str, Any] = {}
                for tok in comment.strip().split()[1:]:
                    if "=" in tok:
                        k_s, v_s = tok.split("=", 1)
                        ku = k_s.strip().upper()
                        if ku in ("X", "Y", "DX", "DY", "REACH"):
                            try:
                                kv[ku] = float(v_s)
                            except ValueError:
                                pass
                        elif ku == "MODE":
                            kv["MODE"] = v_s.strip()
                            native_quad_mode = v_s.strip()
                if in_layers and current_layer is not None:
                    current_layer.native_quad_split = kv
                continue

            if cu.startswith("QUAD_OWNER"):
                m_q = re.search(r"Q\s*([0-4])\b", cu)
                if m_q:
                    flush_path()
                    q_val = int(m_q.group(1))
                    modal.native_quad_owner = q_val
                    if q_val in (1, 2, 3, 4):
                        is_native_quad_gcode = True
                    continue

            # Feature type tag (supports both OrcaSlicer ;TYPE: and Bambu Studio ; FEATURE: )
            feat_parsed = _parse_feature_comment(comment)
            if feat_parsed is not None:
                ftype, tag_pfx = feat_parsed
                if feature_tag_prefix is None:
                    feature_tag_prefix = tag_pfx
                flush_path()
                # If file had no explicit CHANGE_LAYER markers, first real feature starts layer 0
                if not in_layers and norm_type(ftype) != "custom":
                    start_new_layer("; LAYER_CHANGE ; synthesized from first feature tag")
                modal.feature_type = ftype
                if not in_layers:
                    preamble_lines.append(raw)
                elif norm_type(ftype) == "custom" and current_layer is not None and current_layer.paths:
                    layer_trailing_lines.append((line_idx, raw))
                continue

            # Layer height / Z height metadata comments
            z_meta = _extract_comment_float(comment, ("Z_HEIGHT", "Z"))
            if z_meta is not None and in_layers and current_layer is not None and not layer_has_extrusions():
                current_layer.z = z_meta
                z = z_meta
                current_layer.preamble_lines.append(raw)
                continue

            h_meta = _extract_comment_float(comment, ("LAYER_HEIGHT", "HEIGHT"))
            if h_meta is not None:
                modal.height_mm = h_meta
                if in_layers and current_layer is not None and not layer_has_extrusions():
                    current_layer.layer_height = h_meta
                    current_layer.preamble_lines.append(raw)
                    continue

            w_meta = _extract_comment_float(comment, ("WIDTH", "LINE_WIDTH"))
            if w_meta is not None:
                if width_tag_prefix is None:
                    width_tag_prefix = "; LINE_WIDTH: " if cu.startswith("LINE_WIDTH") else ";WIDTH:"
                modal.width_mm = w_meta
                if not in_layers:
                    preamble_lines.append(raw)
                continue

        # Handle pure comments / blank lines
        if cmd is None:
            if not in_layers:
                preamble_lines.append(raw)
            elif current_layer is not None and not layer_has_extrusions():
                current_layer.preamble_lines.append(raw)
            elif current_layer is not None:
                layer_trailing_lines.append((line_idx, raw))
            continue

        # Coordinate & extruder mode switches
        if cmd == "G90":
            rel_xyz = False
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "G91":
            rel_xyz = True
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "M82":
            rel_e = False
            if detected_e_mode is None or not in_layers:
                detected_e_mode = False
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "M83":
            rel_e = True
            if detected_e_mode is None or not in_layers:
                detected_e_mode = True
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "G92":
            if "E" in params:
                e_abs = params["E"]
            if "X" in params:
                x = params["X"]
            if "Y" in params:
                y = params["Y"]
            if "Z" in params:
                z = params["Z"]
            if not in_layers:
                preamble_lines.append(raw)
            elif current_layer is not None and not layer_has_extrusions():
                current_layer.preamble_lines.append(raw)
            elif current_layer is not None:
                layer_trailing_lines.append((line_idx, raw))
            continue

        # Modal machine commands (fan, accel, pressure advance) — owned by sync_modal in layers
        if cmd == "M106":
            # Normalize Bambu/Marlin `M106 S...` (no P) and `M106 P1 S...` to the same part-fan key "P1"
            p_key = f"P{int(round(params['P']))}" if "P" in params else "P1"
            modal.fan_cmds[p_key] = raw.split(";")[0].strip()
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "M107":
            p_key = f"P{int(round(params['P']))}" if "P" in params else "P1"
            modal.fan_cmds[p_key] = raw.split(";")[0].strip()
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "M204":
            modal.accel_cmd = raw.split(";")[0].strip()
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue
        if cmd == "M900":
            modal.pa_cmd = raw.split(";")[0].strip()
            if not in_layers:
                preamble_lines.append(raw)
            elif layer_has_extrusions():
                layer_trailing_lines.append((line_idx, raw))
            continue

        # Motion commands: G0, G1, G2, G3
        if cmd in ("G0", "G1", "G2", "G3"):
            if "F" in params:
                feedrate = params["F"]

            nx = (x + params["X"]) if (rel_xyz and "X" in params) else params.get("X", x)
            ny = (y + params["Y"]) if (rel_xyz and "Y" in params) else params.get("Y", y)
            nz = (z + params["Z"]) if (rel_xyz and "Z" in params) else params.get("Z", z)

            if "E" in params:
                if rel_e:
                    de = params["E"]
                    e_abs += de
                else:
                    de = params["E"] - e_abs
                    e_abs = params["E"]
            else:
                de = 0.0

            if not in_layers:
                preamble_lines.append(raw)
                x, y, z = nx, ny, nz
                continue

            xy_dist = math.hypot(nx - x, ny - y)
            dz = nz - z

            # Track Z-hop heuristic (supports both pure vertical Z-hop and Bambu sloped XY+Z hop)
            if de <= 0.0 and abs(dz) > 0.05:
                if last_print_z is not None and nz > last_print_z + 0.05 and dz > 0:
                    in_z_hop = True
                    z_hop_delta = nz - last_print_z
                elif in_z_hop and last_print_z is not None and abs(nz - last_print_z) < 0.05:
                    if 0.05 <= z_hop_delta <= 3.0:
                        z_hops.append(z_hop_delta)
                    in_z_hop = False

            # Track retraction heuristic (accumulates wipe-while-retracting + standalone retract)
            if de < -EPS:
                pending_retract_accum += abs(de)
                if xy_dist < 1e-4 and abs(dz) < 1e-4 and feedrate > 0:
                    retract_speeds.append(feedrate / 60.0)
            elif de > EPS and pending_retract_accum > 0.0:
                if 0.15 <= pending_retract_accum <= 8.0:
                    retract_lens.append(pending_retract_accum)
                pending_retract_accum = 0.0

            # Track net standalone E-only retract/prime balance before first extrusion on Layer 0
            if (not seen_any_layer_extrusion) and abs(de) > 0.05 and xy_dist < 1e-4 and abs(dz) < 1e-4:
                if abs(de) <= 8.0:
                    layer0_net_e_before_first_ext += de

            # Extruding move
            if de > EPS and (xy_dist > EPS or cmd in ("G2", "G3")):
                seen_any_layer_extrusion = True
                if cmd in ("G2", "G3"):
                    arc_segs = linearize_arc(
                        cmd,
                        x, y, z,
                        nx, ny, nz,
                        params,
                        de,
                        feedrate,
                        max_chord_err=cfg.arc_max_chord_err_mm,
                        max_chord_len=cfg.arc_max_chord_len_mm,
                    )
                    arcs_linearized += 1
                    append_extrusion_segments(arc_segs)
                else:
                    append_extrusion_segments([Segment(x, y, nx, ny, nz, de, feedrate)])
                # Update layer Z if valid positive Z move occurred
                if current_layer is not None and nz > 0.0 and (current_layer.z <= 0.0 or abs(nz - current_layer.z) > 1e-4):
                    if last_print_z is not None:
                        current_layer.z = nz
            else:
                # Travel / retract / wipe / Z-move breaks continuous extrusion path
                if xy_dist > EPS or de < -EPS:
                    flush_path()
                if de == 0.0 and xy_dist > 5.0 and feedrate > 0:
                    travel_speeds.append(feedrate / 60.0)
                if current_layer is not None and current_layer.paths:
                    layer_trailing_lines.append((line_idx, raw))
                elif current_layer is not None and not current_layer.paths:
                    # Update layer Z from initial Z move
                    if abs(dz) > EPS and nz > 0 and current_layer.z <= 0.0:
                        current_layer.z = nz
                    # Keep non-motion setup only (not arbitrary initial travel which we regenerate)
            x, y, z = nx, ny, nz
            continue

        # Any other G/M command (M73, M104, M109, M140, M400, M624, M1002, etc.)
        if not in_layers:
            preamble_lines.append(raw)
        elif current_layer is not None and not layer_has_extrusions():
            current_layer.preamble_lines.append(raw)
        elif current_layer is not None:
            layer_trailing_lines.append((line_idx, raw))

    flush_path()

    # Build epilogue: anything from explicit_end_idx onward, PLUS any trailing
    # end-of-print shutdown lines captured after the last extrusion move.
    epilogue_prefix: list[str] = []
    if layer_trailing_lines:
        # Detect shutdown / end-gcode start inside trailing lines after last print extrusion
        end_cmds = {"M104", "M140", "M400", "M84", "M18", "G28", "M1002", "M107", "M106"}
        cut_pos: Optional[int] = None
        for i, (_, tline) in enumerate(layer_trailing_lines):
            tcmd, tparams, tcomment = parse_gcode_line(tline)
            if tcomment and (
                tcomment.strip().upper().startswith("TYPE:CUSTOM")
                or tcomment.strip().upper().startswith("FEATURE: CUSTOM")
                or tcomment.strip().upper().startswith("CLOSE POWERLOST")
                or _is_explicit_end_marker(tcomment, True)
            ):
                cut_pos = i
                break
            if tcmd in ("M104", "M140") and tparams.get("S", 1.0) == 0.0:
                cut_pos = i
                break
            if tcmd in ("M400", "M84", "M18", "G28", "M1003", "M981"):
                cut_pos = i
                break
            if tcmd in end_cmds and i > 0:
                # Only treat M106/M107 as end if S0
                if tcmd == "M107" or (tcmd == "M106" and tparams.get("S", 1.0) == 0.0):
                    cut_pos = i
                    break
        if cut_pos is not None:
            # Strip any stale last-path WIPE_START..WIPE_END / retract that occurred before
            # actual machine end G-code (e.g. Bambu emits M1003 S0 before the last path's wipe).
            cleaned_epi: list[str] = []
            in_stale_wipe = False
            reached_machine_end = False
            for _, ln in layer_trailing_lines[cut_pos:]:
                lcmd, lparams, lcomm = parse_gcode_line(ln)
                lcu = lcomm.strip().upper()
                if (
                    lcu.startswith("FEATURE: CUSTOM")
                    or lcu.startswith("TYPE:CUSTOM")
                    or lcu.startswith("MACHINE_END_GCODE")
                    or lcmd in ("M400", "G28", "M84", "M18", "M104", "M140")
                ):
                    reached_machine_end = True
                    in_stale_wipe = False
                if not reached_machine_end:
                    if lcu == "WIPE_START":
                        in_stale_wipe = True
                        continue
                    if lcu == "WIPE_END":
                        in_stale_wipe = False
                        continue
                    if in_stale_wipe:
                        continue
                    if lcmd in ("G0", "G1") and "E" in lparams and lparams["E"] < 0:
                        continue
                cleaned_epi.append(ln)
            epilogue_prefix = cleaned_epi

    # Remove empty trailing layers (e.g. stray ; LAYER_CHANGE right before end G-code)
    while layers and not layers[-1].paths:
        empty_layer = layers.pop()
        epilogue_prefix = empty_layer.preamble_lines + epilogue_prefix

    epilogue_lines = epilogue_prefix + [
        ln.rstrip("\r\n") for ln in lines[explicit_end_idx:]
    ]

    # Re-index layers cleanly 0..N-1 and infer missing layer heights
    prev_z = 0.0
    for idx, lyr in enumerate(layers):
        lyr.layer_idx = idx
        if lyr.z <= 0.0 and lyr.paths:
            lyr.z = lyr.paths[0].z
        if lyr.layer_height <= 0.0:
            lyr.layer_height = max(0.05, lyr.z - prev_z) if lyr.z > prev_z else 0.2
        prev_z = lyr.z

    det_retract = statistics.median(retract_lens) if retract_lens else 0.8
    det_retract_spd = statistics.median(retract_speeds) if retract_speeds else 30.0
    det_zhop = statistics.median(z_hops) if z_hops else 0.4
    det_travel_spd = statistics.median(travel_speeds) if travel_speeds else 300.0

    native_quad_path_count = sum(
        1 for lyr in layers for pa in lyr.paths if pa.quadrant in (1, 2, 3, 4)
    )
    return ParsedGcode(
        preamble_lines=preamble_lines,
        layers=layers,
        epilogue_lines=epilogue_lines,
        input_e_relative=(detected_e_mode if detected_e_mode is not None else True),
        detected_retract_mm=round(det_retract, 3),
        detected_retract_speed_mm_s=round(det_retract_spd, 1),
        detected_z_hop_mm=round(det_zhop, 3),
        detected_travel_speed_mm_s=round(det_travel_spd, 1),
        input_total_e=input_total_e,
        input_total_extrusion_len_mm=input_total_len,
        input_arcs_linearized=arcs_linearized,
        input_path_count=sum(len(lyr.paths) for lyr in layers),
        layer0_initial_prime_mm=round(max(0.0, layer0_net_e_before_first_ext), 4),
        feature_tag_prefix=feature_tag_prefix or ";TYPE:",
        width_tag_prefix=width_tag_prefix or ";WIDTH:",
        is_native_quad_gcode=(is_native_quad_gcode and native_quad_path_count > 0),
        native_quad_mode=native_quad_mode,
        native_quad_path_count=native_quad_path_count,
    )


# ---------------------------------------------------------------------------
# Polyline Arc-Length Slicing, Overlap, Flow-Fade & Bridge Decomposition
# ---------------------------------------------------------------------------

def _polyline_arc_lengths(segs: list[Segment]) -> list[float]:
    cum = [0.0]
    total = 0.0
    for s in segs:
        total += s.length
        cum.append(total)
    return cum


def _extract_arc_subpath(
    segs: list[Segment],
    cum: list[float],
    a_start: float,
    a_end: float,
    closed: bool = False,
) -> list[Segment]:
    """Extract exact sub-segments along polyline over arc-length [a_start, a_end].
    Supports wrap-around on closed loops when a_start < 0 or a_end > total_len.
    """
    total = cum[-1]
    if total < EPS or a_end <= a_start + EPS:
        return []

    if closed:
        # Handle arbitrary intervals possibly wrapping around [0, total]
        out: list[Segment] = []
        rem_start = a_start
        rem_len = min(a_end - a_start, total)
        while rem_len > EPS:
            s_mod = rem_start % total
            if s_mod >= total - EPS:
                s_mod = 0.0
            chunk = min(rem_len, total - s_mod)
            if chunk <= EPS:
                break
            out.extend(_extract_arc_subpath_linear(segs, cum, s_mod, s_mod + chunk))
            rem_start += chunk
            rem_len -= chunk
        return out
    else:
        s0 = max(0.0, a_start)
        s1 = min(total, a_end)
        if s1 <= s0 + EPS:
            return []
        return _extract_arc_subpath_linear(segs, cum, s0, s1)


def _extract_arc_subpath_linear(
    segs: list[Segment],
    cum: list[float],
    s0: float,
    s1: float,
) -> list[Segment]:
    out: list[Segment] = []
    for i, seg in enumerate(segs):
        a0 = cum[i]
        a1 = cum[i + 1]
        if a1 <= s0 + EPS:
            continue
        if a0 >= s1 - EPS:
            break
        seg_len = a1 - a0
        if seg_len < EPS:
            continue
        lo = max(a0, s0)
        hi = min(a1, s1)
        if hi <= lo + EPS:
            continue
        t0 = (lo - a0) / seg_len
        t1 = (hi - a0) / seg_len
        x0 = seg.x0 + (seg.x1 - seg.x0) * t0
        y0 = seg.y0 + (seg.y1 - seg.y0) * t0
        x1 = seg.x0 + (seg.x1 - seg.x0) * t1
        y1 = seg.y0 + (seg.y1 - seg.y0) * t1
        de = seg.de * (t1 - t0)
        out.append(Segment(x0, y0, x1, y1, seg.z, de, seg.feedrate))
    return out


def _apply_cut_flow_fade(
    segs: list[Segment],
    start_is_cut: bool,
    end_is_cut: bool,
    start_overlap_len: float,
    end_overlap_len: float,
    cfg: SplitterConfig,
) -> list[Segment]:
    """Apply overlap flow scaling or linear scarf flow-fade at cut ends."""
    if not segs:
        return segs
    cum = _polyline_arc_lengths(segs)
    total = cum[-1]
    if total < EPS:
        return segs

    if not cfg.flow_fade:
        # Flat overlap mode: mark overlap ends and apply overlap_flow if != 1.0
        if abs(cfg.overlap_flow - 1.0) < 1e-6 and start_overlap_len < EPS and end_overlap_len < EPS:
            return segs
        breaks = {0.0, total}
        if start_is_cut and start_overlap_len > EPS and start_overlap_len < total:
            breaks.add(start_overlap_len)
        if end_is_cut and end_overlap_len > EPS and total - end_overlap_len > 0.0:
            breaks.add(total - end_overlap_len)
        out: list[Segment] = []
        sorted_b = sorted(breaks)
        for a, b in zip(sorted_b[:-1], sorted_b[1:]):
            if b - a <= EPS:
                continue
            mid = 0.5 * (a + b)
            in_ov = (
                (start_is_cut and mid < start_overlap_len)
                or (end_is_cut and mid > total - end_overlap_len)
            )
            sub = _extract_arc_subpath_linear(segs, cum, a, b)
            for s in sub:
                if in_ov:
                    s.is_overlap = True
                    s.flow_factor = cfg.overlap_flow
                    s.de *= cfg.overlap_flow
                out.append(s)
        return out

    # Scarf linear flow-fade mode!
    # When flow_fade_mm is unset and overlap_mm > 0, each cut end fades over 2*overlap_ext
    # (normally equal to overlap_mm): exiting ramps 1->0 and entering ramps 0->1 across the
    # exact overlap span => 100% volumetric E conservation even on short sliver runs.
    start_fade_w = cfg.flow_fade_mm if cfg.flow_fade_mm is not None else (
        2.0 * start_overlap_len if start_overlap_len > EPS else 0.4
    )
    end_fade_w = cfg.flow_fade_mm if cfg.flow_fade_mm is not None else (
        2.0 * end_overlap_len if end_overlap_len > EPS else 0.4
    )
    start_fade_min = cfg.flow_fade_min if start_overlap_len > EPS else max(cfg.flow_fade_min, 0.5)
    end_fade_min = cfg.flow_fade_min if end_overlap_len > EPS else max(cfg.flow_fade_min, 0.5)
    steps = max(2, cfg.flow_fade_steps)

    eff_start_w = min(start_fade_w, total * 0.5 if end_is_cut else total) if (start_is_cut and start_fade_w > EPS) else 0.0
    eff_end_w = min(end_fade_w, total * 0.5 if start_is_cut else total) if (end_is_cut and end_fade_w > EPS) else 0.0

    breaks = {0.0, total}
    if eff_start_w > EPS:
        for k in range(1, steps + 1):
            breaks.add(eff_start_w * k / steps)
    if eff_end_w > EPS:
        for k in range(1, steps + 1):
            breaks.add(total - eff_end_w * k / steps)

    def factor_at(pos: float) -> float:
        f = 1.0
        if eff_start_w > EPS and pos < eff_start_w:
            u = max(0.0, min(1.0, pos / eff_start_w))
            f = min(f, start_fade_min + (1.0 - start_fade_min) * u)
        if eff_end_w > EPS:
            rem = total - pos
            if rem < eff_end_w:
                u = max(0.0, min(1.0, rem / eff_end_w))
                f = min(f, end_fade_min + (1.0 - end_fade_min) * u)
        return f

    sorted_b = sorted(b for b in breaks if -EPS <= b <= total + EPS)
    out = []
    for a, b in zip(sorted_b[:-1], sorted_b[1:]):
        if b - a <= EPS:
            continue
        f_avg = 0.5 * (factor_at(a) + factor_at(b))
        mid = 0.5 * (a + b)
        in_ov = (
            (start_is_cut and mid < start_overlap_len)
            or (end_is_cut and mid > total - end_overlap_len)
        )
        sub = _extract_arc_subpath_linear(segs, cum, a, b)
        for s in sub:
            s.de *= f_avg
            s.flow_factor = f_avg
            s.is_overlap = in_ov
            out.append(s)
    return out


def _split_segment_against_planes(
    seg: Segment,
    x_split: float,
    y_split: float,
) -> list[tuple[float, float, int, set[str]]]:
    """Return list of (t0, t1, quadrant, cut_axes_at_t1) partitioning [0, 1]."""
    ts: list[tuple[float, str]] = []
    dx = seg.x1 - seg.x0
    dy = seg.y1 - seg.y0

    if abs(dx) > EPS:
        tx = (x_split - seg.x0) / dx
        if EPS < tx < 1.0 - EPS:
            ts.append((tx, "X"))
    if abs(dy) > EPS:
        ty = (y_split - seg.y0) / dy
        if EPS < ty < 1.0 - EPS:
            ts.append((ty, "Y"))

    ts.sort(key=lambda pair: pair[0])

    # Merge coincident cuts (diagonal passing right through (x_split, y_split))
    merged: list[tuple[float, set[str]]] = []
    for t_val, ax in ts:
        if merged and abs(t_val - merged[-1][0]) < 1e-6:
            merged[-1][1].add(ax)
        else:
            merged.append((t_val, {ax}))

    points = [(0.0, set())] + merged + [(1.0, set())]
    pieces: list[tuple[float, float, int, set[str]]] = []
    for i in range(len(points) - 1):
        t0 = points[i][0]
        t1, axes_end = points[i + 1]
        if t1 - t0 <= 1e-9:
            continue
        tm = 0.5 * (t0 + t1)
        xm = seg.x0 + dx * tm
        ym = seg.y0 + dy * tm
        q = quadrant_of_point(xm, ym, x_split, y_split)
        pieces.append((t0, t1, q, axes_end))
    return pieces


def decompose_bridge_strands(path: ExtrusionPath) -> list[ExtrusionPath]:
    """Decompose serpentine zig-zag bridge polylines into individual intact bridge strands
    by splitting ONLY at short anchored U-turn connectors (single segment OR multi-segment
    curved wall/arc turn-arounds) between antiparallel bridge spans.
    """
    segs = path.segments
    if len(segs) <= 2:
        return [path]

    max_turn_len = max(3.5, 6.0 * (path.modal.width_mm or 0.42))
    min_span_len = 1.5

    # Step 1: Collapse consecutive collinear segments into straight "runs" (start_seg, end_seg, len, unit_dir)
    runs: list[dict[str, Any]] = []
    for idx, s in enumerate(segs):
        l = s.length
        if l <= EPS:
            if runs:
                runs[-1]["end"] = idx
            continue
        ux = (s.x1 - s.x0) / l
        uy = (s.y1 - s.y0) / l
        if runs and (runs[-1]["ux"] * ux + runs[-1]["uy"] * uy) > 0.985:
            runs[-1]["end"] = idx
            runs[-1]["len"] += l
        else:
            runs.append({"start": idx, "end": idx, "len": l, "ux": ux, "uy": uy})

    if len(runs) <= 2:
        return [path]

    # Step 2: Identify major bridge span runs (>= min_span_len) separated by short anchored
    # turn-around clusters (1..N runs whose total length <= max_turn_len) where adjacent
    # major spans are antiparallel (dot <= -0.75).
    split_after_seg_indices: list[int] = []
    i = 0
    while i < len(runs):
        if runs[i]["len"] < min_span_len:
            i += 1
            continue
        # Scan forward over a potential turn-around cluster until next major span
        j = i + 1
        turn_len = 0.0
        while j < len(runs) and runs[j]["len"] < min_span_len and (turn_len + runs[j]["len"]) <= max_turn_len:
            turn_len += runs[j]["len"]
            j += 1
        if j > i + 1 and j < len(runs) and runs[j]["len"] >= min_span_len and turn_len <= max_turn_len:
            dot = runs[i]["ux"] * runs[j]["ux"] + runs[i]["uy"] * runs[j]["uy"]
            if dot <= -0.75:
                # Split right after the anchored turn-around cluster (keeping connector on ending strand)
                split_after_seg_indices.append(runs[j - 1]["end"])
                i = j
                continue
        i += 1

    if not split_after_seg_indices:
        return [path]

    strands: list[ExtrusionPath] = []
    start = 0
    for cut_idx in split_after_seg_indices:
        sub_segs = segs[start : cut_idx + 1]
        if sub_segs:
            strands.append(
                ExtrusionPath(
                    segments=sub_segs,
                    feature_type=path.feature_type,
                    modal=path.modal.clone(),
                    layer_idx=path.layer_idx,
                    z=path.z,
                    source_path_id=path.source_path_id,
                )
            )
        start = cut_idx + 1
    if start < len(segs):
        strands.append(
            ExtrusionPath(
                segments=segs[start:],
                feature_type=path.feature_type,
                modal=path.modal.clone(),
                layer_idx=path.layer_idx,
                z=path.z,
                source_path_id=path.source_path_id,
            )
        )
    return strands


def annotate_yield_zone(path: ExtrusionPath, cfg: SplitterConfig) -> None:
    """Inspect every vertex of `path` against nominal (cx, cy) quadrant boundaries
    and populate yield_neighbors, yield_axes, max_intrusion_mm, yield_reason.
    """
    q = path.quadrant
    assert q in (1, 2, 3, 4)

    pts = [(path.segments[0].x0, path.segments[0].y0)] + [
        (s.x1, s.y1) for s in path.segments
    ]

    max_dx = 0.0
    max_dy = 0.0
    neighbors: set[int] = set()

    for px, py in pts:
        # Intrusion past nominal cx / cy
        dx = 0.0
        dy = 0.0
        if q in (1, 4):  # East quadrants (+X): crossing x < cx intrudes West
            if px < cfg.cx - 1e-4:
                dx = cfg.cx - px
        else:            # West quadrants (-X): crossing x > cx intrudes East
            if px > cfg.cx + 1e-4:
                dx = px - cfg.cx

        if q in (1, 2):  # North quadrants (+Y): crossing y < cy intrudes South
            if py < cfg.cy - 1e-4:
                dy = cfg.cy - py
        else:            # South quadrants (-Y): crossing y > cy intrudes North
            if py > cfg.cy + 1e-4:
                dy = py - cfg.cy

        if dx > 1e-4 or dy > 1e-4:
            max_dx = max(max_dx, dx)
            max_dy = max(max_dy, dy)
            nq = quadrant_of_point(px, py, cfg.cx, cfg.cy)
            if nq != q:
                neighbors.add(nq)
            else:
                # Edge case right on boundary: add axis-adjacent neighbor
                if dx > 1e-4:
                    neighbors.add({1: 2, 2: 1, 3: 4, 4: 3}[q])
                if dy > 1e-4:
                    neighbors.add({1: 4, 4: 1, 2: 3, 3: 2}[q])

    if neighbors:
        path.yield_neighbors = sorted(neighbors)
        if max_dx > 1e-4 and max_dy > 1e-4:
            path.yield_axes = "XY"
        elif max_dx > 1e-4:
            path.yield_axes = "X"
        else:
            path.yield_axes = "Y"
        path.max_intrusion_mm = max(max_dx, max_dy)
        path.yield_reason = path.protection_reason if path.is_protected else "SEAM_STAGGER"
    else:
        path.yield_neighbors = []
        path.yield_axes = ""
        path.max_intrusion_mm = 0.0
        path.yield_reason = ""


def _touched_quadrants(path: ExtrusionPath, x_split: float, y_split: float) -> list[int]:
    """Return ordered list of unique quadrants visited by `path` against (x_split, y_split)."""
    seen: list[int] = []
    for seg in path.segments:
        for _, _, q, _ in _split_segment_against_planes(seg, x_split, y_split):
            if q not in seen:
                seen.append(q)
    if not seen:
        s = path.segments[0]
        seen.append(quadrant_of_point(s.x0, s.y0, x_split, y_split))
    return seen


def _should_protect_path(path: ExtrusionPath, cfg: SplitterConfig) -> tuple[bool, str]:
    ft = norm_type(path.feature_type)
    if ft in BRIDGE_TYPES:
        return True, "BRIDGE"
    if ft in INTERNAL_BRIDGE_TYPES and cfg.protect_internal_bridges:
        return True, "INTERNAL_BRIDGE"
    if ft in OVERHANG_TYPES and cfg.protect_overhangs:
        # Avoid locking gigantic closed perimeter rings if max_overhang_protect_mm > 0
        is_closed = math.hypot(
            path.start_xy[0] - path.end_xy[0],
            path.start_xy[1] - path.end_xy[1],
        ) < 0.05
        if (
            cfg.max_overhang_protect_mm <= 0.0
            or (not is_closed)
            or path.total_length <= cfg.max_overhang_protect_mm
        ):
            return True, "OVERHANG_WALL"
    return False, ""


def _split_normal_path(
    path: ExtrusionPath,
    x_split: float,
    y_split: float,
    cfg: SplitterConfig,
) -> tuple[list[ExtrusionPath], list[tuple[float, float, str]]]:
    """Split a non-protected polyline at (x_split, y_split) with closed-loop wrap merging,
    exact arc-length overlap extension, and optional linear scarf flow-fade.
    """
    segs = path.segments
    cum = _polyline_arc_lengths(segs)
    total_len = cum[-1]
    if total_len < EPS:
        return [], []

    is_closed = (
        len(segs) >= 3
        and math.hypot(segs[0].x0 - segs[-1].x1, segs[0].y0 - segs[-1].y1) < 0.05
    )

    # Partition polyline into elementary runs: (quadrant, a_start, a_end, end_cut_axes, end_xy)
    elem_runs: list[dict[str, Any]] = []
    cut_points: list[tuple[float, float, str]] = []

    for i, seg in enumerate(segs):
        a0 = cum[i]
        seg_len = cum[i + 1] - a0
        if seg_len < EPS:
            continue
        pieces = _split_segment_against_planes(seg, x_split, y_split)
        for t0, t1, q, axes_end in pieces:
            pa0 = a0 + seg_len * t0
            pa1 = a0 + seg_len * t1
            px1 = seg.x0 + (seg.x1 - seg.x0) * t1
            py1 = seg.y0 + (seg.y1 - seg.y0) * t1
            if elem_runs and elem_runs[-1]["q"] == q:
                elem_runs[-1]["a1"] = pa1
                elem_runs[-1]["end_axes"] = set(axes_end)
                elem_runs[-1]["end_xy"] = (px1, py1)
            else:
                if elem_runs:
                    # Vertex itself sits on boundary even if axes_end was empty
                    prev_axes = elem_runs[-1]["end_axes"]
                    if not prev_axes:
                        prev_q = elem_runs[-1]["q"]
                        inferred = set()
                        if (prev_q in (1, 4)) != (q in (1, 4)):
                            inferred.add("X")
                        if (prev_q in (1, 2)) != (q in (1, 2)):
                            inferred.add("Y")
                        elem_runs[-1]["end_axes"] = inferred
                        prev_axes = inferred
                    ax_str = "".join(sorted(prev_axes)) or "XY"
                    cx_pt, cy_pt = elem_runs[-1]["end_xy"]
                    cut_points.append((cx_pt, cy_pt, ax_str))
                elem_runs.append(
                    {
                        "q": q,
                        "a0": pa0,
                        "a1": pa1,
                        "start_is_cut": bool(elem_runs),
                        "end_is_cut": False,
                        "start_axes": set(elem_runs[-1]["end_axes"]) if elem_runs else set(),
                        "end_axes": set(axes_end),
                        "end_xy": (px1, py1),
                    }
                )
                if len(elem_runs) >= 2:
                    elem_runs[-2]["end_is_cut"] = True

    if not elem_runs:
        return [], []

    # Whole path lies in one quadrant — zero cuts!
    if len(elem_runs) == 1:
        p_out = ExtrusionPath(
            segments=[copy.copy(s) for s in segs],
            feature_type=path.feature_type,
            modal=path.modal.clone(),
            layer_idx=path.layer_idx,
            z=path.z,
            quadrant=elem_runs[0]["q"],
            source_path_id=path.source_path_id,
        )
        annotate_yield_zone(p_out, cfg)
        return [p_out], []

    # Closed loop wrap-around handling!
    if is_closed:
        if elem_runs[0]["q"] == elem_runs[-1]["q"]:
            # Merge last run + first run into a single wrapped run [a0_last, total_len + a1_first]
            last_r = elem_runs.pop()
            first_r = elem_runs[0]
            first_r["a0"] = last_r["a0"]
            first_r["a1"] = total_len + first_r["a1"]
            first_r["start_is_cut"] = last_r["start_is_cut"]
            first_r["start_axes"] = set(last_r["start_axes"])
        else:
            # Loop closure itself crosses a split line -> mark closure as a cut too
            q_last = elem_runs[-1]["q"]
            q_first = elem_runs[0]["q"]
            inferred = set()
            if (q_last in (1, 4)) != (q_first in (1, 4)):
                inferred.add("X")
            if (q_last in (1, 2)) != (q_first in (1, 2)):
                inferred.add("Y")
            elem_runs[-1]["end_is_cut"] = True
            elem_runs[-1]["end_axes"] = inferred
            elem_runs[0]["start_is_cut"] = True
            elem_runs[0]["start_axes"] = set(inferred)
            cut_points.append((segs[0].x0, segs[0].y0, "".join(sorted(inferred)) or "XY"))

    # Smart Crossover sliver excursion absorption: eliminate tiny seam-grazing stubs & brief
    # curve dips across the split line (strictly within hardware max_reach_mm, 0% E delta!).
    if cfg.smart_crossover and len(elem_runs) >= 2:
        absorb_reach = max(0.0, cfg.max_reach_mm - max(0.75, cfg.overlap_mm) - 0.75)
        if absorb_reach > 0.5:
            def _run_fits_in_q(a_lo: float, a_hi: float, q_host: int) -> bool:
                sub = _extract_arc_subpath(segs, cum, a_lo, a_hi, closed=is_closed)
                if not sub:
                    return True
                pts = [(sub[0].x0, sub[0].y0)] + [(s.x1, s.y1) for s in sub]
                return _calc_points_intrusion_for_quad(pts, q_host, cfg.cx, cfg.cy) <= absorb_reach

            changed_merge = True
            while changed_merge and len(elem_runs) >= 2:
                changed_merge = False
                nr = len(elem_runs)
                # 1) Absorb sandwiched short dips: [Q_a] -> [short Q_b <= 7.5 mm] -> [Q_a]
                if nr >= 3:
                    for i in range(nr):
                        if (not is_closed) and (i == 0 or i == nr - 1):
                            continue
                        r_mid = elem_runs[i]
                        r_len = r_mid["a1"] - r_mid["a0"]
                        if r_len > 7.5:
                            continue
                        r_prev = elem_runs[(i - 1) % nr]
                        r_next = elem_runs[(i + 1) % nr]
                        if r_prev["q"] == r_next["q"] and _run_fits_in_q(r_mid["a0"], r_mid["a1"], r_prev["q"]):
                            if i == 0:
                                # Closed-loop wrap at index 0: merge last + 0 + 1 into last
                                r_prev["a1"] = total_len + r_next["a1"]
                                r_prev["end_is_cut"] = r_next["end_is_cut"]
                                r_prev["end_axes"] = set(r_next["end_axes"])
                                r_prev["end_xy"] = r_next["end_xy"]
                                del elem_runs[0:2]
                            elif i == nr - 1:
                                # Closed-loop wrap at last index: merge prev + last + 0 into prev
                                r_prev["a1"] = total_len + r_next["a1"]
                                r_prev["end_is_cut"] = r_next["end_is_cut"]
                                r_prev["end_axes"] = set(r_next["end_axes"])
                                r_prev["end_xy"] = r_next["end_xy"]
                                elem_runs.pop(nr - 1)
                                elem_runs.pop(0)
                            else:
                                r_prev["a1"] = r_next["a1"]
                                r_prev["end_is_cut"] = r_next["end_is_cut"]
                                r_prev["end_axes"] = set(r_next["end_axes"])
                                r_prev["end_xy"] = r_next["end_xy"]
                                del elem_runs[i : i + 2]
                            changed_merge = True
                            break
                    if changed_merge:
                        continue
                # 2) Absorb tiny open-path endpoint stubs <= 4.5 mm into adjacent run
                if not is_closed and len(elem_runs) >= 2:
                    r0 = elem_runs[0]
                    if (r0["a1"] - r0["a0"]) <= 4.5 and _run_fits_in_q(r0["a0"], r0["a1"], elem_runs[1]["q"]):
                        elem_runs[1]["a0"] = r0["a0"]
                        elem_runs[1]["start_is_cut"] = False
                        elem_runs[1]["start_axes"] = set()
                        elem_runs.pop(0)
                        changed_merge = True
                        continue
                    rn = elem_runs[-1]
                    if (rn["a1"] - rn["a0"]) <= 4.5 and _run_fits_in_q(rn["a0"], rn["a1"], elem_runs[-2]["q"]):
                        elem_runs[-2]["a1"] = rn["a1"]
                        elem_runs[-2]["end_is_cut"] = False
                        elem_runs[-2]["end_axes"] = set()
                        elem_runs[-2]["end_xy"] = rn["end_xy"]
                        elem_runs.pop()
                        changed_merge = True
                        continue

            # If all runs merged into a single unbroken run, return whole path cleanly!
            if len(elem_runs) == 1:
                p_out = ExtrusionPath(
                    segments=[copy.copy(s) for s in segs],
                    feature_type=path.feature_type,
                    modal=path.modal.clone(),
                    layer_idx=path.layer_idx,
                    z=path.z,
                    quadrant=elem_runs[0]["q"],
                    source_path_id=path.source_path_id,
                )
                annotate_yield_zone(p_out, cfg)
                return [p_out], []

            # Recompute accurate cut_points after sliver merges
            cut_points = []
            for idx_r, r_cur in enumerate(elem_runs):
                if r_cur["end_is_cut"]:
                    ax_s = "".join(sorted(r_cur["end_axes"])) or "XY"
                    cx_p, cy_p = r_cur["end_xy"]
                    cut_points.append((cx_p, cy_p, ax_s))

    # Apply overlap extension & optional flow-fade to each run
    half_ov = max(0.0, cfg.overlap_mm * 0.5)
    n_runs = len(elem_runs)
    out_paths: list[ExtrusionPath] = []

    for idx, r in enumerate(elem_runs):
        a0 = r["a0"]
        a1 = r["a1"]
        start_cut = r["start_is_cut"]
        end_cut = r["end_is_cut"]

        # Bound overlap extension to half of neighboring run length so tiny slivers never fold over
        start_ext = 0.0
        if start_cut and half_ov > EPS:
            if idx > 0 or is_closed:
                prev_r = elem_runs[(idx - 1) % n_runs]
                prev_len = prev_r["a1"] - prev_r["a0"]
                start_ext = min(half_ov, prev_len * 0.49)
            else:
                start_ext = min(half_ov, a0)

        end_ext = 0.0
        if end_cut and half_ov > EPS:
            if idx < n_runs - 1 or is_closed:
                next_r = elem_runs[(idx + 1) % n_runs]
                next_len = next_r["a1"] - next_r["a0"]
                end_ext = min(half_ov, next_len * 0.49)
            else:
                end_ext = min(half_ov, max(0.0, total_len - a1))

        sub_segs = _extract_arc_subpath(
            segs, cum, a0 - start_ext, a1 + end_ext, closed=is_closed
        )
        if not sub_segs:
            continue

        # In scarf flow-fade, fade spans 2*start_ext (or overlap_mm) centered on cut
        sub_segs = _apply_cut_flow_fade(
            sub_segs,
            start_is_cut=start_cut,
            end_is_cut=end_cut,
            start_overlap_len=start_ext,
            end_overlap_len=end_ext,
            cfg=cfg,
        )

        cut_axes = set(r["start_axes"]) | set(r["end_axes"])
        p_out = ExtrusionPath(
            segments=sub_segs,
            feature_type=path.feature_type,
            modal=path.modal.clone(),
            layer_idx=path.layer_idx,
            z=path.z,
            quadrant=r["q"],
            start_is_cut=start_cut,
            end_is_cut=end_cut,
            cut_axes=cut_axes,
            source_path_id=path.source_path_id,
        )
        annotate_yield_zone(p_out, cfg)
        out_paths.append(p_out)

    return out_paths, cut_points


# ---------------------------------------------------------------------------
# 3-Tier Reach-Aware Bridge Engine & Wave-Support Pier Synthesizer
# ---------------------------------------------------------------------------

def _point_to_seg_dist(px: float, py: float, s: Segment) -> float:
    dx = s.x1 - s.x0
    dy = s.y1 - s.y0
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - s.x0, py - s.y0)
    t = max(0.0, min(1.0, ((px - s.x0) * dx + (py - s.y0) * dy) / l2))
    return math.hypot(px - (s.x0 + t * dx), py - (s.y0 + t * dy))


class LayerSupportGrid:
    """Fast 2D spatial hash over a layer's extruded segments for O(1) support & clearance queries."""

    def __init__(self, layer: LayerData, cell_mm: float = 2.0, margin_mm: float = 0.85) -> None:
        self.cell = cell_mm
        self.cells: dict[tuple[int, int], list[Segment]] = defaultdict(list)
        inv = 1.0 / cell_mm
        for p in layer.paths:
            for s in p.segments:
                gx0 = int(math.floor((min(s.x0, s.x1) - margin_mm) * inv))
                gx1 = int(math.floor((max(s.x0, s.x1) + margin_mm) * inv))
                gy0 = int(math.floor((min(s.y0, s.y1) - margin_mm) * inv))
                gy1 = int(math.floor((max(s.y0, s.y1) + margin_mm) * inv))
                for gx in range(gx0, gx1 + 1):
                    for gy in range(gy0, gy1 + 1):
                        self.cells[(gx, gy)].append(s)

    def is_within(self, px: float, py: float, tol_mm: float) -> bool:
        gx = int(math.floor(px / self.cell))
        gy = int(math.floor(py / self.cell))
        segs = self.cells.get((gx, gy))
        if not segs:
            return False
        for s in segs:
            if (
                min(s.x0, s.x1) - tol_mm <= px <= max(s.x0, s.x1) + tol_mm
                and min(s.y0, s.y1) - tol_mm <= py <= max(s.y0, s.y1) + tol_mm
            ):
                if _point_to_seg_dist(px, py, s) <= tol_mm:
                    return True
        return False


def _calc_points_intrusion_axes(
    pts: list[tuple[float, float]],
    q: int,
    cx: float,
    cy: float,
) -> tuple[float, float]:
    """Return (max_dx_intrusion, max_dy_intrusion) past nominal (cx, cy) if printed by quadrant `q`."""
    mdx = 0.0
    mdy = 0.0
    for px, py in pts:
        if q in (1, 4):
            if px < cx and (cx - px) > mdx:
                mdx = cx - px
        else:
            if px > cx and (px - cx) > mdx:
                mdx = px - cx
        if q in (1, 2):
            if py < cy and (cy - py) > mdy:
                mdy = cy - py
        else:
            if py > cy and (py - cy) > mdy:
                mdy = py - cy
    return mdx, mdy


def _calc_points_intrusion_for_quad(
    pts: list[tuple[float, float]],
    q: int,
    cx: float,
    cy: float,
) -> float:
    """Maximum axial intrusion (mm) past nominal (cx, cy) if `pts` is printed by quadrant `q`."""
    mdx, mdy = _calc_points_intrusion_axes(pts, q, cx, cy)
    return max(mdx, mdy)


def _path_points(segs: list[Segment]) -> list[tuple[float, float]]:
    if not segs:
        return []
    return [(segs[0].x0, segs[0].y0)] + [(s.x1, s.y1) for s in segs]


def _point_at_arc_len(segs: list[Segment], cum: list[float], a: float) -> tuple[float, float]:
    total = cum[-1]
    if a <= 0.0 or not segs:
        return (segs[0].x0, segs[0].y0)
    if a >= total:
        return (segs[-1].x1, segs[-1].y1)
    # Binary search segment containing arc length a
    lo, hi = 0, len(segs) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid + 1] < a:
            lo = mid + 1
        else:
            hi = mid
    s = segs[lo]
    seg_l = cum[lo + 1] - cum[lo]
    t = ((a - cum[lo]) / seg_l) if seg_l > EPS else 0.0
    return (s.x0 + (s.x1 - s.x0) * t, s.y0 + (s.y1 - s.y0) * t)


def _subpath_intrusion_summary(
    segs: list[Segment],
    cum: list[float],
    a0: float,
    a1: float,
    cx: float,
    cy: float,
    max_reach: float,
) -> tuple[float, list[int]]:
    sub = _extract_arc_subpath_linear(segs, cum, a0, a1)
    pts = _path_points(sub)
    if not pts:
        return 0.0, [1]
    intrs = {q: _calc_points_intrusion_for_quad(pts, q, cx, cy) for q in (1, 2, 3, 4)}
    min_i = min(intrs.values())
    feasible = [q for q in (1, 2, 3, 4) if intrs[q] <= max_reach + 1e-4]
    return min_i, feasible


def _choose_reachable_owner(
    segs: list[Segment],
    cfg: SplitterConfig,
    alt_counters: dict[tuple[str, tuple[int, ...]], int],
    reason: str,
    quad_len_mm: Optional[dict[int, float]] = None,
) -> tuple[int, float, list[int]]:
    """Tier 0: Pick a quadrant that can print `segs` within cfg.max_reach_mm (0 intrusion preferred,
    preferring quadrants that avoid unnecessary cross-axis intrusion; load-balances using `quad_len_mm`
    when `cfg.smart_crossover` is enabled, else alternates round-robin). Returns (owner_q, owner_intr, feasible).
    """
    pts = _path_points(segs)
    axes_by_q = {q: _calc_points_intrusion_axes(pts, q, cfg.cx, cfg.cy) for q in (1, 2, 3, 4)}
    intrs = {q: max(axes_by_q[q][0], axes_by_q[q][1]) for q in (1, 2, 3, 4)}
    sums = {q: axes_by_q[q][0] + axes_by_q[q][1] for q in (1, 2, 3, 4)}
    zero_qs = [q for q in (1, 2, 3, 4) if intrs[q] <= 1e-4]
    feasible_all = [q for q in (1, 2, 3, 4) if intrs[q] <= cfg.max_reach_mm + 1e-4]
    if cfg.smart_crossover and quad_len_mm is not None and feasible_all:
        # Dynamic per-layer load balancing within hardware reach: keep zero-intrusion when balanced,
        # but seamlessly hand near-seam strands (<= max_reach_mm) to an under-loaded neighbor when
        # one quadrant gets overloaded (e.g., Benchy deck bridges!).
        q = min(feasible_all, key=lambda qc: (quad_len_mm[qc] + intrs[qc] * 4.5, qc))
        return q, intrs[q], feasible_all
    if zero_qs:
        return zero_qs[0], 0.0, zero_qs

    # Prefer quadrants on the same side(s) (minimal number of crossed axes: 1-axis beat 2-axis!)
    if feasible_all:
        min_axes = min((1 if axes_by_q[q][0] > 1e-4 else 0) + (1 if axes_by_q[q][1] > 1e-4 else 0) for q in feasible_all)
        feasible = [
            q for q in feasible_all
            if ((1 if axes_by_q[q][0] > 1e-4 else 0) + (1 if axes_by_q[q][1] > 1e-4 else 0)) == min_axes
        ]
        key = (reason, tuple(feasible))
        idx = alt_counters[key] % len(feasible)
        alt_counters[key] += 1
        q = feasible[idx]
        return q, intrs[q], feasible

    # No single quadrant can reach whole within max_reach_mm -> pick minimum (max_intr, sum_intr) quadrant(s)
    min_intr = min(intrs.values())
    near_min = [q for q in (1, 2, 3, 4) if intrs[q] <= min_intr + 0.15]
    min_sum = min(sums[q] for q in near_min)
    best_qs = [q for q in near_min if sums[q] <= min_sum + 0.15]
    key = (reason + "_MIN", tuple(best_qs))
    idx = alt_counters[key] % len(best_qs)
    alt_counters[key] += 1
    q = best_qs[idx]
    return q, intrs[q], []


def _reverse_segments(segs: list[Segment]) -> list[Segment]:
    return [
        Segment(s.x1, s.y1, s.x0, s.y0, s.z, s.de, s.feedrate, s.flow_factor, s.is_overlap)
        for s in reversed(segs)
    ]


def _greedy_reach_split(
    segs: list[Segment],
    cum: list[float],
    candidates: list[tuple[float, float, float, float]],  # (a_cut, px, py, bonus_score)
    x_split: float,
    y_split: float,
    cfg: SplitterConfig,
    reach_budget_mm: Optional[float] = None,
) -> Optional[list[tuple[float, float, float]]]:
    """Find minimal cut arc-lengths from `candidates` so every resulting piece has min_intrusion <= reach_budget_mm.
    Returns list of (a_cut, px, py) or None if candidates cannot achieve <= reach_budget_mm.
    """
    budget = cfg.max_reach_mm if reach_budget_mm is None else reach_budget_mm
    total = cum[-1]
    cursor = 0.0
    chosen: list[tuple[float, float, float]] = []

    for _ in range(6):  # at most 6 cuts even on extreme zigzag diagonals
        min_rem, _ = _subpath_intrusion_summary(segs, cum, cursor, total, cfg.cx, cfg.cy, budget)
        if min_rem <= budget + 1e-4:
            return chosen

        # First check if any SINGLE candidate finishes the remaining span in 1 cut!
        single_valid: list[tuple[float, float, float, float]] = []
        for a_c, px, py, bonus in candidates:
            if a_c <= cursor + 0.35 or a_c >= total - 0.35:
                continue
            m1, _ = _subpath_intrusion_summary(segs, cum, cursor, a_c, cfg.cx, cfg.cy, budget)
            if m1 > budget + 1e-4:
                continue
            m2, _ = _subpath_intrusion_summary(segs, cum, a_c, total, cfg.cx, cfg.cy, budget)
            if m2 <= budget + 1e-4:
                seam_dist = min(abs(px - x_split), abs(py - y_split))
                score = seam_dist - 0.15 * bonus
                single_valid.append((score, a_c, px, py))

        if single_valid:
            single_valid.sort(key=lambda item: item[0])
            _, a_c, px, py = single_valid[0]
            chosen.append((a_c, px, py))
            return chosen

        # Otherwise advance greedily to the furthest reachable valid candidate
        best_step: Optional[tuple[float, float, float]] = None
        for a_c, px, py, _ in candidates:
            if a_c <= cursor + 0.35 or a_c >= total - 0.35:
                continue
            m1, _ = _subpath_intrusion_summary(segs, cum, cursor, a_c, cfg.cx, cfg.cy, budget)
            if m1 <= budget + 1e-4:
                if best_step is None or a_c > best_step[0]:
                    best_step = (a_c, px, py)

        if best_step is None:
            return None
        chosen.append(best_step)
        cursor = best_step[0]

    return None


def _split_protected_on_l1_ribs(
    strand: ExtrusionPath,
    x_split: float,
    y_split: float,
    prev_grid: Optional[LayerSupportGrid],
    tol_mm: float,
    cfg: SplitterConfig,
    alt_counters: dict[tuple[str, tuple[int, ...]], int],
    base_reason: str,
) -> Optional[tuple[list[ExtrusionPath], list[tuple[float, float, str]]]]:
    """Tier 1: Anchor unreachable bridge/overhang cuts strictly onto solid Layer L-1 extrusions."""
    if prev_grid is None:
        return None
    segs = strand.segments
    cum = _polyline_arc_lengths(segs)
    total = cum[-1]
    if total < 0.8:
        return None

    # Sample every 0.25 mm along the strand and group contiguous Layer L-1 support pads
    step = 0.25
    n_samples = max(4, int(math.ceil(total / step)))
    samples: list[tuple[float, float, float, bool]] = []
    for i in range(n_samples + 1):
        a = total * i / n_samples
        px, py = _point_at_arc_len(segs, cum, a)
        samples.append((a, px, py, prev_grid.is_within(px, py, tol_mm)))

    candidates: list[tuple[float, float, float, float]] = []
    i = 0
    while i <= n_samples:
        if not samples[i][3]:
            i += 1
            continue
        j = i
        while j + 1 <= n_samples and samples[j + 1][3]:
            j += 1
        a_lo = samples[i][0]
        a_hi = samples[j][0]
        width = a_hi - a_lo
        if width >= 0.20 or (i == j and 0.35 < a_lo < total - 0.35):
            # Include pad midpoint plus interior points every 1.0 mm for wide solid areas
            if width <= 1.2:
                a_m = 0.5 * (a_lo + a_hi)
                px, py = _point_at_arc_len(segs, cum, a_m)
                candidates.append((a_m, px, py, min(width, 2.0)))
            else:
                k_pts = max(2, int(width / 0.75))
                for k in range(1, k_pts):
                    a_k = a_lo + width * k / k_pts
                    px, py = _point_at_arc_len(segs, cum, a_k)
                    edge_margin = min(a_k - a_lo, a_hi - a_k)
                    candidates.append((a_k, px, py, min(edge_margin * 2.0, 2.0)))
        i = j + 1

    if not candidates:
        return None

    half_ov = min(0.25, max(0.0, cfg.overlap_mm * 0.5))
    eff_budget = max(0.5, cfg.max_reach_mm - half_ov)
    cuts = _greedy_reach_split(segs, cum, candidates, x_split, y_split, cfg, reach_budget_mm=eff_budget)
    if not cuts:
        return None

    # Build solid-anchored sub-paths with small overlap centered on the solid L-1 rib
    bounds = [0.0] + [c[0] for c in cuts] + [total]
    out_paths: list[ExtrusionPath] = []
    cut_pts: list[tuple[float, float, str]] = [(px, py, "RIB") for _, px, py in cuts]

    for idx in range(len(bounds) - 1):
        a0 = bounds[idx]
        a1 = bounds[idx + 1]
        s_cut = idx > 0
        e_cut = idx < len(bounds) - 2
        s_ext = min(half_ov, a0) if s_cut else 0.0
        e_ext = min(half_ov, total - a1) if e_cut else 0.0
        sub_segs = _extract_arc_subpath_linear(segs, cum, a0 - s_ext, a1 + e_ext)
        if not sub_segs:
            continue
        sub_segs = _apply_cut_flow_fade(
            sub_segs,
            start_is_cut=s_cut,
            end_is_cut=e_cut,
            start_overlap_len=s_ext,
            end_overlap_len=e_ext,
            cfg=cfg,
        )
        owner_q, _, _ = _choose_reachable_owner(sub_segs, cfg, alt_counters, f"RIB_{base_reason}")
        p_out = ExtrusionPath(
            segments=sub_segs,
            feature_type=strand.feature_type,
            modal=strand.modal.clone(),
            layer_idx=strand.layer_idx,
            z=strand.z,
            quadrant=owner_q,
            is_protected=True,
            protection_reason=f"RIB_ANCHORED_{base_reason}",
            start_is_cut=s_cut,
            end_is_cut=e_cut,
            cut_axes={"RIB"},
            source_path_id=strand.source_path_id,
        )
        annotate_yield_zone(p_out, cfg)
        out_paths.append(p_out)

    return out_paths, cut_pts


@dataclass
class _WavePierNeed:
    layer_idx: int
    z_bridge: float
    layer_height: float
    x: float
    y: float
    axis: str  # "X" (pier runs along Y at constant X) or "Y" (pier runs along X at constant Y)


def _split_unbacked_chasm_bridge(
    strand: ExtrusionPath,
    x_split: float,
    y_split: float,
    cfg: SplitterConfig,
    alt_counters: dict[tuple[str, tuple[int, ...]], int],
    base_reason: str,
) -> Optional[tuple[list[ExtrusionPath], list[tuple[float, float, str]], list[_WavePierNeed]]]:
    """Tier 2: Split an unbacked mid-air bridge (> 2*max_reach_mm with zero Layer L-1 ribs)
    using either `wave-pier` (breakaway sinusoidal support pier below cut) or `midair-stitch`
    (zero-support wall-to-seam opposing cantilever + 100% cooling + nose overlap).
    """
    segs = strand.segments
    cum = _polyline_arc_lengths(segs)
    total = cum[-1]
    if total < 1.0:
        return None

    # Sample candidate cut locations every 0.4 mm, preferring cuts close to nominal (cx, cy)
    # so generated wave piers sit cleanly in the seam corridor well inside max_reach_mm.
    n_s = max(5, int(math.ceil(total / 0.4)))
    candidates: list[tuple[float, float, float, float]] = []
    for i in range(1, n_s):
        a = total * i / n_s
        px, py = _point_at_arc_len(segs, cum, a)
        # Prefer nominal seam center over staggered line for wave piers so pier stays central
        bonus = -min(abs(px - cfg.cx), abs(py - cfg.cy)) if cfg.unbacked_bridge_policy == "wave-pier" else 0.0
        candidates.append((a, px, py, bonus))

    policy = cfg.unbacked_bridge_policy
    half_ov = (
        0.35 if policy == "wave-pier"
        else max(0.25, cfg.midair_overlap_mm * 0.5)
    )
    eff_budget = max(0.5, cfg.max_reach_mm - half_ov)
    cuts = _greedy_reach_split(segs, cum, candidates, cfg.cx, cfg.cy, cfg, reach_budget_mm=eff_budget)
    if not cuts:
        return None

    bounds = [0.0] + [c[0] for c in cuts] + [total]
    out_paths: list[ExtrusionPath] = []
    cut_pts: list[tuple[float, float, str]] = []
    pier_needs: list[_WavePierNeed] = []

    for a_c, px, py in cuts:
        tag = "WAVE_PIER" if policy == "wave-pier" else "MIDAIR"
        cut_pts.append((px, py, tag))
        if policy == "wave-pier":
            # Determine which seam axis the cut crosses (X-seam if closer to cx, else Y-seam)
            axis = "X" if abs(px - cfg.cx) <= abs(py - cfg.cy) else "Y"
            pier_needs.append(
                _WavePierNeed(
                    layer_idx=strand.layer_idx,
                    z_bridge=strand.z,
                    layer_height=strand.modal.height_mm or 0.20,
                    x=px,
                    y=py,
                    axis=axis,
                )
            )

    for idx in range(len(bounds) - 1):
        a0 = bounds[idx]
        a1 = bounds[idx + 1]
        s_cut = idx > 0
        e_cut = idx < len(bounds) - 2
        s_ext = min(half_ov, a0) if s_cut else 0.0
        e_ext = min(half_ov, total - a1) if e_cut else 0.0
        sub_segs = _extract_arc_subpath_linear(segs, cum, a0 - s_ext, a1 + e_ext)
        if not sub_segs:
            continue

        # In midair-stitch mode, orient wall-to-seam so molten plastic always pulls from a solid wall!
        modal_copy = strand.modal.clone()
        if policy == "midair-stitch":
            if s_cut and (not e_cut):
                sub_segs = _reverse_segments(sub_segs)
                s_cut, e_cut = False, True
            # Force 100% part cooling fan for cantilevered mid-air stitch tip solidification
            fan_key = "P1" if "P1" in modal_copy.fan_cmds else "DEFAULT"
            modal_copy.fan_cmds[fan_key] = "M106 P1 S255" if fan_key == "P1" else "M106 S255"
        else:
            # Wave-pier mode: apply optional flow fade across the crest landing overlap
            sub_segs = _apply_cut_flow_fade(
                sub_segs,
                start_is_cut=s_cut,
                end_is_cut=e_cut,
                start_overlap_len=s_ext,
                end_overlap_len=e_ext,
                cfg=cfg,
            )

        owner_q, _, _ = _choose_reachable_owner(sub_segs, cfg, alt_counters, f"{policy.upper()}_{base_reason}")
        p_out = ExtrusionPath(
            segments=sub_segs,
            feature_type=strand.feature_type,
            modal=modal_copy,
            layer_idx=strand.layer_idx,
            z=strand.z,
            quadrant=owner_q,
            is_protected=True,
            protection_reason=("WAVE_PIER_BRIDGE" if policy == "wave-pier" else "MIDAIR_STITCH"),
            start_is_cut=s_cut,
            end_is_cut=e_cut,
            cut_axes={"WAVE" if policy == "wave-pier" else "MIDAIR"},
            source_path_id=strand.source_path_id,
        )
        annotate_yield_zone(p_out, cfg)
        out_paths.append(p_out)

    return out_paths, cut_pts, pier_needs


def _synthesize_wave_piers(
    pier_needs: list[_WavePierNeed],
    split_layers: list[SplitLayerResult],
    part_grids: list[LayerSupportGrid],
    parsed: ParsedGcode,
    cfg: SplitterConfig,
) -> int:
    """Cluster Tier-2 unbacked bridge cut points into slim, collision-free, self-stiffening
    sinusoidal breakaway wave-support piers on layers below each bridge (with Z breakaway gap).
    Returns total wave-pier paths inserted.
    """
    if not pier_needs or not split_layers:
        return 0

    # Infer nominal filament E per mm from parsed file
    base_e_per_mm = (
        parsed.input_total_e / parsed.input_total_extrusion_len_mm
        if parsed.input_total_extrusion_len_mm > 1.0
        else 0.0332
    )
    base_e_per_mm = max(0.020, min(0.060, base_e_per_mm))

    # Group needs by (layer_idx, axis) and cluster adjacent points along the wall
    by_la: dict[tuple[int, str], list[_WavePierNeed]] = defaultdict(list)
    for nd in pier_needs:
        by_la[(nd.layer_idx, nd.axis)].append(nd)

    clusters: list[dict[str, Any]] = []
    for (l_idx, axis), items in by_la.items():
        # Sort by seam coord then perpendicular span coord
        items.sort(key=lambda n: (n.x, n.y) if axis == "X" else (n.y, n.x))
        used = [False] * len(items)
        for i, root in enumerate(items):
            if used[i]:
                continue
            used[i] = True
            grp = [root]
            changed = True
            while changed:
                changed = False
                for j, cand in enumerate(items):
                    if used[j]:
                        continue
                    for g in grp:
                        d_seam = abs(cand.x - g.x) if axis == "X" else abs(cand.y - g.y)
                        d_span = abs(cand.y - g.y) if axis == "X" else abs(cand.x - g.x)
                        if d_seam <= 1.8 and d_span <= 3.0:
                            used[j] = True
                            grp.append(cand)
                            changed = True
                            break
            if axis == "X":
                seam_c = sum(g.x for g in grp) / len(grp)
                s_lo = min(g.y for g in grp) - 0.8
                s_hi = max(g.y for g in grp) + 0.8
            else:
                seam_c = sum(g.y for g in grp) / len(grp)
                s_lo = min(g.x for g in grp) - 0.8
                s_hi = max(g.x for g in grp) + 0.8
            # Enforce minimum 4.0 mm sinusoidal ribbon span for freestanding stability
            if s_hi - s_lo < 4.0:
                mid = 0.5 * (s_lo + s_hi)
                s_lo, s_hi = mid - 2.0, mid + 2.0
            clusters.append(
                {
                    "bridge_layer": l_idx,
                    "axis": axis,
                    "seam_c": seam_c,
                    "span_lo": s_lo,
                    "span_hi": s_hi,
                }
            )

    total_paths_added = 0
    wl = max(3.0, cfg.wave_wavelength_mm)
    xy_clr = max(0.35, cfg.wave_xy_clearance_mm)

    for cl in clusters:
        b_idx = cl["bridge_layer"]
        axis = cl["axis"]
        seam_c = cl["seam_c"]
        s_lo = cl["span_lo"]
        s_hi = cl["span_hi"]
        b_layer = split_layers[b_idx]

        # Find highest layer k < b_idx leaving exact breakaway Z air-gap below the bridge bead
        req_dz = b_layer.layer_height + cfg.wave_z_gap_mm - 0.04
        top_k = -1
        for k in range(b_idx - 1, -1, -1):
            if b_layer.z - split_layers[k].z >= req_dz:
                top_k = k
                break
        if top_k < 0:
            # Bridge is on layer 1 (only 1 layer above bed): place wave pier on layer 0 directly
            if b_idx >= 1:
                top_k = 0
            else:
                continue

        # Cap wave amplitude so every wave crest stays strictly within max_reach_mm of nominal seam!
        seam_offset = abs(seam_c - (cfg.cx if axis == "X" else cfg.cy))
        max_amp = max(0.25, min(cfg.wave_amplitude_mm, cfg.max_reach_mm - seam_offset - 0.15))

        # Descend from top_k down to 0, clipping against part_grids[k], stopping when hitting a solid floor
        per_layer_polylines: list[tuple[int, list[list[tuple[float, float]]]]] = []
        hit_part_floor = False
        for k in range(top_k, -1, -1):
            is_crest = (k == top_k)
            is_bed = (k == 0)
            amp = (0.25 if is_crest else (min(max_amp * 1.25, cfg.max_reach_mm - seam_offset - 0.1) if is_bed else max_amp))
            step = 0.55
            n_pts = max(6, int(math.ceil((s_hi - s_lo) / step)))

            raw_pts: list[tuple[float, float]] = []
            for i in range(n_pts + 1):
                u = s_lo + (s_hi - s_lo) * (i / n_pts)
                wave = amp * math.sin(2.0 * math.pi * (u - s_lo) / wl)
                if axis == "X":
                    raw_pts.append((seam_c + wave, u))
                else:
                    raw_pts.append((u, seam_c + wave))

            # Filter points for XY clearance against existing part geometry on layer k
            grid_k = part_grids[k]
            valid_chains: list[list[tuple[float, float]]] = []
            cur_chain: list[tuple[float, float]] = []
            for pt in raw_pts:
                if not grid_k.is_within(pt[0], pt[1], xy_clr):
                    cur_chain.append(pt)
                else:
                    if len(cur_chain) >= 2:
                        valid_chains.append(cur_chain)
                    cur_chain = []
            if len(cur_chain) >= 2:
                valid_chains.append(cur_chain)

            if not valid_chains:
                hit_part_floor = True
                break
            per_layer_polylines.append((k, valid_chains))

        # If pier landed on a lower solid part surface (not the bed), drop the bottom-most
        # layer of the pier when >= 3 layers tall to leave a bottom breakaway air gap too!
        if hit_part_floor and len(per_layer_polylines) >= 3:
            per_layer_polylines.pop()

        # Emit wave-pier paths into split_layers[k], splitting orthogonally if crossing nominal center
        for k, chains in per_layer_polylines:
            sl_k = split_layers[k]
            lh_scale = (sl_k.layer_height / 0.20) if sl_k.layer_height > 0 else 1.0
            e_rate = base_e_per_mm * lh_scale
            for chain in chains:
                # Split chain at orthogonal nominal center (cy if X-pier, cx if Y-pier) if needed
                # so every wave-pier piece stays strictly <= max_reach_mm!
                segs_raw: list[Segment] = []
                for p0, p1 in zip(chain[:-1], chain[1:]):
                    d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                    if d < EPS:
                        continue
                    segs_raw.append(Segment(p0[0], p0[1], p1[0], p1[1], sl_k.z, d * e_rate, 3600.0))
                if not segs_raw:
                    continue

                # Check if whole chain fits within max_reach_mm for some quadrant; if not, split at orth seam
                pts_all = _path_points(segs_raw)
                intrs = {q: _calc_points_intrusion_for_quad(pts_all, q, cfg.cx, cfg.cy) for q in (1, 2, 3, 4)}
                best_q = min(intrs, key=lambda q: intrs[q])
                sub_groups: list[tuple[int, list[Segment]]] = []
                if intrs[best_q] <= cfg.max_reach_mm + 1e-4:
                    sub_groups.append((best_q, segs_raw))
                else:
                    # Partition segments by orthogonal side of nominal center
                    by_side: dict[int, list[Segment]] = defaultdict(list)
                    for seg in segs_raw:
                        xm, ym = 0.5 * (seg.x0 + seg.x1), 0.5 * (seg.y0 + seg.y1)
                        # Assign east/west from seam_c, orth side from nominal center
                        if axis == "X":
                            q_s = 1 if (seam_c >= cfg.cx and ym >= cfg.cy) else (
                                4 if (seam_c >= cfg.cx and ym < cfg.cy) else (
                                    2 if ym >= cfg.cy else 3
                                )
                            )
                        else:
                            q_s = 1 if (xm >= cfg.cx and seam_c >= cfg.cy) else (
                                2 if (xm < cfg.cx and seam_c >= cfg.cy) else (
                                    4 if xm >= cfg.cx else 3
                                )
                            )
                        by_side[q_s].append(seg)
                    for q_s, s_list in by_side.items():
                        sub_groups.append((q_s, s_list))

                for q_owner, s_list in sub_groups:
                    # Inherit the layer's actual fan/accel/PA state (critical for ASA/ABS where Layer 0 fan MUST stay M106 S0!)
                    ref_modal = parsed.layers[k].paths[0].modal if parsed.layers[k].paths else ModalState()
                    w_modal = ModalState(
                        fan_cmds=dict(ref_modal.fan_cmds),
                        accel_cmd=ref_modal.accel_cmd,
                        pa_cmd=ref_modal.pa_cmd,
                        feature_type="Support",
                        width_mm=0.42,
                        height_mm=sl_k.layer_height,
                    )
                    w_path = ExtrusionPath(
                        segments=s_list,
                        feature_type="Support",
                        modal=w_modal,
                        layer_idx=k,
                        z=sl_k.z,
                        quadrant=q_owner,
                        is_protected=True,
                        protection_reason="WAVE_PIER",
                    )
                    annotate_yield_zone(w_path, cfg)
                    # Prepend support piers before bridge/overhang features on the layer
                    sl_k.quad_paths[q_owner].append(w_path)
                    sl_k.wave_pier_paths += 1
                    total_paths_added += 1
                    if w_path.yield_neighbors:
                        sl_k.yield_events.append(
                            {
                                "layer": k,
                                "owner": f"Q{q_owner}",
                                "neighbors": [f"Q{n}" for n in w_path.yield_neighbors],
                                "axis": w_path.yield_axes,
                                "max_intrusion_mm": round(w_path.max_intrusion_mm, 3),
                                "reason": w_path.yield_reason,
                                "feature_type": "Support (Wave Pier)",
                                "bbox": [round(v, 3) for v in w_path.bbox],
                            }
                        )

    return total_paths_added


# ---------------------------------------------------------------------------
# Layer & Job Splitting Engine
# ---------------------------------------------------------------------------

def find_optimal_bed_placement(
    parsed: ParsedGcode,
    cfg: SplitterConfig,
    bed_margin_mm: float = 10.0,
) -> tuple[tuple[float, float], float, dict[str, Any]]:
    """Fast (< 0.35s) pure-geometry optimizer for rigid bed placement `(shift_xy, rotate_deg)`.

    Finds the bed shift & rotation that stays strictly inside `[bed_margin, bed - bed_margin]`
    while minimizing per-layer 4-quadrant bottleneck length, global Q1..Q4 imbalance, and
    seam crossings (100% rigid transform, zero geometry/filament modification!).
    """
    cx, cy = cfg.cx, cfg.cy
    if not parsed.layers:
        return (0.0, 0.0), 0.0, {"enabled": True, "shift_xy": [0.0, 0.0], "rotate_deg": 0.0, "balance_ratio": 1.0}

    # Subsample evenly across layers & segments so even 1,000-layer giant prints run in < 0.3s
    raw_layers: list[tuple[int, list[tuple[float, float, float, float, float]]]] = []
    sum_wx = sum_wy = sum_w = 0.0
    p_min_x = p_min_y = 1e9
    p_max_x = p_max_y = -1e9
    total_segs = sum(len(p.segments) for lyr in parsed.layers for p in lyr.paths)
    seg_stride = max(1, total_segs // 6500)

    for lyr in parsed.layers:
        l_segs: list[tuple[float, float, float, float, float]] = []
        s_i = 0
        for pa in lyr.paths:
            for seg in pa.segments:
                x0, y0, x1, y1 = seg.x0, seg.y0, seg.x1, seg.y1
                if x0 < p_min_x: p_min_x = x0
                if x1 < p_min_x: p_min_x = x1
                if x0 > p_max_x: p_max_x = x0
                if x1 > p_max_x: p_max_x = x1
                if y0 < p_min_y: p_min_y = y0
                if y1 < p_min_y: p_min_y = y1
                if y0 > p_max_y: p_max_y = y0
                if y1 > p_max_y: p_max_y = y1
                if (s_i % seg_stride) == 0:
                    l = math.hypot(x1 - x0, y1 - y0)
                    if l > 1e-4:
                        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
                        sum_wx += mx * l
                        sum_wy += my * l
                        sum_w += l
                        l_segs.append((x0 - cx, y0 - cy, x1 - cx, y1 - cy, l))
                s_i += 1
        if l_segs:
            raw_layers.append((lyr.layer_idx, l_segs))

    if sum_w <= 1e-4 or not raw_layers:
        return (0.0, 0.0), 0.0, {"enabled": True, "shift_xy": [0.0, 0.0], "rotate_deg": 0.0, "balance_ratio": 1.0}

    # Exact 4 corners of part AABB for O(1) bed-bounds feasibility test
    corners_rel = [
        (p_min_x - cx, p_min_y - cy),
        (p_max_x - cx, p_min_y - cy),
        (p_max_x - cx, p_max_y - cy),
        (p_min_x - cx, p_max_y - cy),
    ]
    com_dx = cx - (sum_wx / sum_w)
    com_dy = cy - (sum_wy / sum_w)
    max_shift = max(0.0, min(6.5, cfg.max_reach_mm - cfg.delta_mm - 1.5)) if cfg.smart_crossover else 0.0
    delta = cfg.delta_mm

    def _fits_bed(sx: float, sy: float, c_r: float, s_r: float) -> bool:
        for dx0, dy0 in corners_rel:
            ax, ay = dx0 + sx, dy0 + sy
            rx = cx + c_r * ax - s_r * ay
            ry = cy + s_r * ax + c_r * ay
            if rx < bed_margin_mm or rx > cfg.bed_x - bed_margin_mm or ry < bed_margin_mm or ry > cfg.bed_y - bed_margin_mm:
                return False
        return True

    def _eval(sx: float, sy: float, rot_deg: float) -> Optional[tuple[float, float, float]]:
        rad = math.radians(rot_deg)
        c_r, s_r = math.cos(rad), math.sin(rad)
        if not _fits_bed(sx, sy, c_r, s_r):
            return None
        # Score against BOTH nominal (cx, cy) balance (critical so whole-loop/bridge crossover reach
        # and toolhead park clearance stay symmetric!) AND per-layer staggered split balance.
        sum_max_q = 0.0
        sum_tot = 0.0
        q_tot = [0.0, 0.0, 0.0, 0.0]
        q_nom = [0.0, 0.0, 0.0, 0.0]
        cuts = 0.0
        for l_idx, segs in raw_layers:
            ql = [0.0, 0.0, 0.0, 0.0]
            _, _, dx_st, dy_st = split_plane_for_layer(l_idx, cfg)
            xs = dx_st
            ys = dy_st
            for x0, y0, x1, y1, l in segs:
                ax0, ay0 = x0 + sx, y0 + sy
                ax1, ay1 = x1 + sx, y1 + sy
                rx0 = c_r * ax0 - s_r * ay0
                ry0 = s_r * ax0 + c_r * ay0
                rx1 = c_r * ax1 - s_r * ay1
                ry1 = s_r * ax1 + c_r * ay1
                mx = 0.5 * (rx0 + rx1)
                my = 0.5 * (ry0 + ry1)
                qi = (0 if my >= ys else 3) if mx >= xs else (1 if my >= ys else 2)
                qn = (0 if my >= 0.0 else 3) if mx >= 0.0 else (1 if my >= 0.0 else 2)
                ql[qi] += l
                q_nom[qn] += l
                if (rx0 - xs) * (rx1 - xs) < 0.0:
                    cuts += 1.0
                if (ry0 - ys) * (ry1 - ys) < 0.0:
                    cuts += 1.0
            sum_max_q += max(ql)
            for k in range(4):
                q_tot[k] += ql[k]
                sum_tot += ql[k]
        bal = max(q_nom) / max(1e-6, sum_tot * 0.25)
        score = sum_max_q + 0.65 * max(q_tot) + 0.65 * max(q_nom) + 0.25 * cuts * seg_stride
        return score, bal, sum_max_q

    # Always include untouched (0, 0, 0) as baseline (even if part sits close to bed edges)
    best_sc = 1e18
    best_sx, best_sy, best_rot = 0.0, 0.0, 0.0
    best_bal = 1.0
    base_res = _eval(0.0, 0.0, 0.0)
    if base_res is not None:
        best_sc, best_bal, _ = base_res

    # Stage 1: Coarse search over cardinal + diagonal rotations around COM-centering shift
    base_shifts = [
        (0.0, 0.0),
        (round(com_dx, 1), round(com_dy, 1)),
    ]
    for ddx in (-4.0, 0.0, 4.0):
        for ddy in (-4.0, 0.0, 4.0):
            base_shifts.append((round(com_dx + ddx, 1), round(com_dy + ddy, 1)))
    # Deduplicate shift candidates
    uniq_shifts = list(dict.fromkeys(base_shifts))

    for rot in (0.0, 90.0, 45.0, 15.0, 75.0):
        for sx, sy in uniq_shifts:
            res = _eval(sx, sy, rot)
            if res is not None and res[0] < best_sc - 1e-3:
                best_sc, best_bal, _ = res
                best_sx, best_sy, best_rot = sx, sy, rot

    # Stage 2: Fine 1.0 mm local refinement around best coarse candidate
    for ddx in (-2.0, -1.0, 0.0, 1.0, 2.0):
        for ddy in (-2.0, -1.0, 0.0, 1.0, 2.0):
            sx, sy = round(best_sx + ddx, 2), round(best_sy + ddy, 2)
            res = _eval(sx, sy, best_rot)
            if res is not None and res[0] < best_sc - 1e-3:
                best_sc, best_bal, _ = res
                best_sx, best_sy = sx, sy

    # Only adopt a non-trivial move if it actually improves score by >= 1.5%
    if base_res is not None and best_sc >= base_res[0] * 0.985:
        best_sx, best_sy, best_rot, best_bal = 0.0, 0.0, 0.0, base_res[1]

    meta = {
        "enabled": True,
        "shift_xy": [round(best_sx, 2), round(best_sy, 2)],
        "rotate_deg": round(best_rot, 1),
        "balance_ratio": round(best_bal, 3),
    }
    return (best_sx, best_sy), best_rot, meta


def _transform_parsed_placement(parsed: ParsedGcode, cfg: SplitterConfig) -> ParsedGcode:
    """Optionally shift/rotate parsed toolpaths on the bed around (cx, cy) — 100% rigid geometry transform."""
    sx, sy = cfg.shift_xy
    rot = cfg.rotate_deg
    if abs(sx) < 1e-6 and abs(sy) < 1e-6 and abs(rot) < 1e-6:
        return parsed
    rad = math.radians(rot)
    c, s = math.cos(rad), math.sin(rad)
    cx, cy = cfg.cx, cfg.cy
    out = copy.deepcopy(parsed)
    for lyr in out.layers:
        for pa in lyr.paths:
            for seg in pa.segments:
                dx0 = seg.x0 + sx - cx
                dy0 = seg.y0 + sy - cy
                dx1 = seg.x1 + sx - cx
                dy1 = seg.y1 + sy - cy
                seg.x0 = cx + c * dx0 - s * dy0
                seg.y0 = cy + s * dx0 + c * dy0
                seg.x1 = cx + c * dx1 - s * dy1
                seg.y1 = cy + s * dx1 + c * dy1
    return out


def split_gcode(parsed: ParsedGcode, cfg: SplitterConfig, progress_cb: Optional[Any] = None) -> SplitJobResult:
    """Split all parsed layers into 4 quadrants with staggered seams & 3-tier bridge reach engine.
    When input carries native Quadrinator-Orca C++ `;QUAD_OWNER Q1..Q4` tags and
    `cfg.respect_native_quad_tags` is True, preserves the C++ Clipper2 polygon assignments
    directly without heuristic re-splitting (while still annotating yield zones & splitting
    any untagged skirt/brim/support paths cleanly).
    """
    use_native_quads = bool(
        cfg.respect_native_quad_tags and parsed.is_native_quad_gcode and parsed.native_quad_path_count > 0
    )
    auto_place_meta: Optional[dict[str, Any]] = None
    eff_cfg = copy.copy(cfg)
    if use_native_quads:
        # Sync nominal seam (cx, cy) & reach from first layer's native ;QUAD_SPLIT header if present
        for lyr in parsed.layers:
            ns = lyr.native_quad_split
            if ns and "X" in ns and "Y" in ns:
                eff_cfg.cx = round(float(ns["X"]) - float(ns.get("DX", 0.0)), 4)
                eff_cfg.cy = round(float(ns["Y"]) - float(ns.get("DY", 0.0)), 4)
                if "REACH" in ns and float(ns["REACH"]) > 0.0:
                    eff_cfg.max_reach_mm = float(ns["REACH"])
                break
    elif cfg.auto_place and abs(cfg.shift_xy[0]) < 1e-6 and abs(cfg.shift_xy[1]) < 1e-6 and abs(cfg.rotate_deg) < 1e-6:
        if progress_cb is not None:
            progress_cb("Auto-arranging parts for Q1–Q4 balance...", 0.04)
        used_multipart = False
        try:
            import auto_arrange as _aa
            detected_parts = _aa.detect_gcode_parts(parsed)
            if len(detected_parts) >= 2:
                parsed = copy.deepcopy(parsed)
                mp_cfg = _aa.ArrangeConfig(
                    bed_x=cfg.bed_x, bed_y=cfg.bed_y, cx=cfg.cx, cy=cfg.cy,
                    seam_clearance_mm=max(5.5, cfg.delta_mm + 4.0),
                )
                mp_plan = _aa.auto_arrange_parsed_gcode(parsed, mp_cfg)
                auto_place_meta = {
                    "applied": True,
                    "mode": mp_plan.mode,
                    "shift_mm": [0.0, 0.0],
                    "rotate_deg": 0.0,
                    "multipart_plan": mp_plan.to_dict(),
                }
                used_multipart = True
        except Exception:
            used_multipart = False
        if not used_multipart:
            opt_shift, opt_rot, auto_place_meta = find_optimal_bed_placement(parsed, cfg)
            eff_cfg.shift_xy = opt_shift
            eff_cfg.rotate_deg = opt_rot
    if not use_native_quads:
        parsed = _transform_parsed_placement(parsed, eff_cfg)
    cfg = eff_cfg
    split_layers: list[SplitLayerResult] = []
    # Lazy per-layer spatial support grids: only build LayerSupportGrid on layers actually queried
    # by Tier-1 bridge/overhang rib anchoring or Tier-2 wave piers (~2x faster split_gcode!).
    part_grids_cache: list[Optional[LayerSupportGrid]] = [None] * len(parsed.layers)

    def get_part_grid(l_idx: int) -> Optional[LayerSupportGrid]:
        if l_idx < 0 or l_idx >= len(parsed.layers):
            return None
        g = part_grids_cache[l_idx]
        if g is None:
            g = LayerSupportGrid(parsed.layers[l_idx])
            part_grids_cache[l_idx] = g
        return g

    all_wave_pier_needs: list[_WavePierNeed] = []
    alt_counters: dict[tuple[str, tuple[int, ...]], int] = defaultdict(int)

    prev_sx_off = 0.0
    prev_sy_off = 0.0
    n_tot_l = max(1, len(parsed.layers))
    split_prog_step = max(1, n_tot_l // 25)
    for lyr in parsed.layers:
        if progress_cb is not None and (lyr.layer_idx % split_prog_step == 0 or lyr.layer_idx == n_tot_l - 1):
            progress_cb(
                f"Splitting Layer {lyr.layer_idx + 1} / {len(parsed.layers)} (Q1–Q4 + Bridges)",
                0.08 + 0.92 * ((lyr.layer_idx + 1) / n_tot_l),
            )
        if use_native_quads and lyr.native_quad_split and "X" in lyr.native_quad_split and "Y" in lyr.native_quad_split:
            x_split = float(lyr.native_quad_split["X"])
            y_split = float(lyr.native_quad_split["Y"])
            dx_st = float(lyr.native_quad_split.get("DX", x_split - cfg.cx))
            dy_st = float(lyr.native_quad_split.get("DY", y_split - cfg.cy))
        else:
            x_split, y_split, dx_st, dy_st = split_plane_for_layer(lyr.layer_idx, cfg)
        if (not use_native_quads) and cfg.smart_crossover and lyr.paths:
            # Extrusion-length-weighted median split origin (clamped strictly inside hardware reach margin
            # and smoothly rate-limited <= 3.0 mm/layer so brick-wall seams stack cleanly across layers!).
            max_shift = max(0.0, min(7.5, cfg.max_reach_mm - cfg.delta_mm - 1.0))
            if max_shift > 0.25:
                xs_w: list[tuple[float, float]] = []
                ys_w: list[tuple[float, float]] = []
                tot_w = 0.0
                for p in lyr.paths:
                    for seg in p.segments:
                        w = seg.length
                        if w > 1e-6:
                            xs_w.append((0.5 * (seg.x0 + seg.x1), w))
                            ys_w.append((0.5 * (seg.y0 + seg.y1), w))
                            tot_w += w
                if tot_w > 1e-6:
                    xs_w.sort(key=lambda t: t[0])
                    ys_w.sort(key=lambda t: t[0])
                    half_w = 0.5 * tot_w
                    acc = 0.0
                    med_x = cfg.cx
                    for xv, w in xs_w:
                        acc += w
                        if acc >= half_w:
                            med_x = xv
                            break
                    acc = 0.0
                    med_y = cfg.cy
                    for yv, w in ys_w:
                        acc += w
                        if acc >= half_w:
                            med_y = yv
                            break
                    tgt_x = max(-max_shift, min(max_shift, med_x - cfg.cx))
                    tgt_y = max(-max_shift, min(max_shift, med_y - cfg.cy))
                    if lyr.layer_idx > 0:
                        tgt_x = max(prev_sx_off - 3.0, min(prev_sx_off + 3.0, tgt_x))
                        tgt_y = max(prev_sy_off - 3.0, min(prev_sy_off + 3.0, tgt_y))
                    prev_sx_off, prev_sy_off = tgt_x, tgt_y
                    x_split = cfg.cx + tgt_x + dx_st
                    y_split = cfg.cy + tgt_y + dy_st
        prev_grid = None
        quad_paths: dict[int, list[ExtrusionPath]] = {1: [], 2: [], 3: [], 4: []}
        quad_len_mm: dict[int, float] = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        layer_total_len = sum(pa.total_length for pa in lyr.paths)
        layer_cuts: list[tuple[float, float, str]] = []
        bridges_prot = 0
        int_bridges_prot = 0
        overhangs_prot = 0
        bridges_rib_anc = 0
        bridges_wave_sp = 0
        bridges_midair_st = 0
        bridge_q_counts = {1: 0, 2: 0, 3: 0, 4: 0}
        yield_events: list[dict[str, Any]] = []

        def record_yield(p_item: ExtrusionPath) -> None:
            if p_item.yield_neighbors:
                yield_events.append(
                    {
                        "layer": lyr.layer_idx,
                        "owner": f"Q{p_item.quadrant}",
                        "neighbors": [f"Q{n}" for n in p_item.yield_neighbors],
                        "axis": p_item.yield_axes,
                        "max_intrusion_mm": round(p_item.max_intrusion_mm, 3),
                        "reason": p_item.yield_reason,
                        "feature_type": p_item.feature_type,
                        "bbox": [round(v, 3) for v in p_item.bbox],
                    }
                )

        def assign_protected_item(strand: ExtrusionPath, reason: str, tol_mm: float) -> None:
            nonlocal bridges_prot, int_bridges_prot, overhangs_prot
            nonlocal bridges_rib_anc, bridges_wave_sp, bridges_midair_st

            touched_stagger = _touched_quadrants(strand, x_split, y_split)
            touched_nominal = _touched_quadrants(strand, cfg.cx, cfg.cy)

            # Tier 0: Reach-aware whole-strand assignment (0 cuts if <= max_reach_mm on >= 1 quadrant!)
            owner_q, owner_intr, feasible = _choose_reachable_owner(
                strand.segments, cfg, alt_counters, reason, quad_len_mm=quad_len_mm
            )

            if feasible or cfg.bridge_reach_policy == "keep-whole":
                # Wholly reachable by `owner_q` (or keep-whole forced) -> keep 100% intact!
                strand.quadrant = owner_q
                is_seam_crossing = (len(touched_nominal) > 1 or len(touched_stagger) > 1)
                if is_seam_crossing:
                    strand.is_protected = True
                    strand.protection_reason = reason
                    if reason == "BRIDGE":
                        bridges_prot += 1
                        bridge_q_counts[owner_q] += 1
                    elif reason == "INTERNAL_BRIDGE":
                        int_bridges_prot += 1
                        bridge_q_counts[owner_q] += 1
                    elif reason == "OVERHANG_WALL":
                        overhangs_prot += 1
                annotate_yield_zone(strand, cfg)
                quad_paths[strand.quadrant].append(strand)
                quad_len_mm[strand.quadrant] += strand.total_length
                record_yield(strand)
                return

            # Tier 1: Strand exceeds max_reach_mm on ALL 4 quadrants -> anchor cuts onto Layer L-1 solid ribs!
            rib_res = _split_protected_on_l1_ribs(
                strand, x_split, y_split, get_part_grid(lyr.layer_idx - 1), tol_mm, cfg, alt_counters, reason
            )
            if rib_res is not None:
                rib_paths, rib_cuts = rib_res
                layer_cuts.extend(rib_cuts)
                bridges_rib_anc += 1
                for rp in rib_paths:
                    if reason in ("BRIDGE", "INTERNAL_BRIDGE"):
                        bridge_q_counts[rp.quadrant] += 1
                    quad_paths[rp.quadrant].append(rp)
                    quad_len_mm[rp.quadrant] += rp.total_length
                    record_yield(rp)
                return

            # Tier 2: True unbacked mid-air chasm (> 2*max_reach_mm with zero Layer L-1 plastic below)
            if cfg.unbacked_bridge_policy in ("wave-pier", "midair-stitch"):
                t2_res = _split_unbacked_chasm_bridge(
                    strand, x_split, y_split, cfg, alt_counters, reason
                )
                if t2_res is not None:
                    t2_paths, t2_cuts, t2_needs = t2_res
                    layer_cuts.extend(t2_cuts)
                    all_wave_pier_needs.extend(t2_needs)
                    if cfg.unbacked_bridge_policy == "wave-pier":
                        bridges_wave_sp += 1
                    else:
                        bridges_midair_st += 1
                    for tp in t2_paths:
                        if reason in ("BRIDGE", "INTERNAL_BRIDGE"):
                            bridge_q_counts[tp.quadrant] += 1
                        quad_paths[tp.quadrant].append(tp)
                        quad_len_mm[tp.quadrant] += tp.total_length
                        record_yield(tp)
                    return

            # Fallback (unbacked_bridge_policy == "keep-whole"): assign to minimum-intrusion quadrant
            strand.quadrant = owner_q
            strand.is_protected = True
            strand.protection_reason = reason
            if reason == "BRIDGE":
                bridges_prot += 1
                bridge_q_counts[owner_q] += 1
            elif reason == "INTERNAL_BRIDGE":
                int_bridges_prot += 1
                bridge_q_counts[owner_q] += 1
            elif reason == "OVERHANG_WALL":
                overhangs_prot += 1
            annotate_yield_zone(strand, cfg)
            quad_paths[strand.quadrant].append(strand)
            quad_len_mm[strand.quadrant] += strand.total_length
            record_yield(strand)

        for path in lyr.paths:
            if use_native_quads and path.quadrant in (1, 2, 3, 4):
                p_nat = ExtrusionPath(
                    segments=[copy.copy(s) for s in path.segments],
                    feature_type=path.feature_type,
                    modal=path.modal.clone(),
                    layer_idx=path.layer_idx,
                    z=path.z,
                    quadrant=path.quadrant,
                    source_path_id=path.source_path_id,
                )
                nt = norm_type(p_nat.feature_type)
                touched_nom = _touched_quadrants(p_nat, cfg.cx, cfg.cy)
                if len(touched_nom) > 1:
                    if nt in BRIDGE_TYPES:
                        p_nat.is_protected = True
                        p_nat.protection_reason = "NATIVE_ORCA_BRIDGE"
                        bridges_prot += 1
                        bridge_q_counts[p_nat.quadrant] += 1
                    elif nt in INTERNAL_BRIDGE_TYPES:
                        p_nat.is_protected = True
                        p_nat.protection_reason = "NATIVE_ORCA_INTERNAL_BRIDGE"
                        int_bridges_prot += 1
                        bridge_q_counts[p_nat.quadrant] += 1
                    elif nt in OVERHANG_TYPES:
                        p_nat.is_protected = True
                        p_nat.protection_reason = "NATIVE_ORCA_OVERHANG"
                        overhangs_prot += 1
                annotate_yield_zone(p_nat, cfg)
                quad_paths[p_nat.quadrant].append(p_nat)
                quad_len_mm[p_nat.quadrant] += p_nat.total_length
                record_yield(p_nat)
                continue

            protect, reason = _should_protect_path(path, cfg)

            if protect and reason in ("BRIDGE", "INTERNAL_BRIDGE"):
                # Smart Crossover: if the ENTIRE continuous bridge zig-zag fits within one quadrant's
                # hardware reach (`max_reach_mm`), keep it 100% intact instead of exploding into 15+
                # single-strand retracts! (Better real-world bridge quality + huge travel savings!)
                keep_bridge_whole = False
                if cfg.smart_crossover and path.segments:
                    _oq, _oi, _feas = _choose_reachable_owner(
                        path.segments, cfg, alt_counters, reason, quad_len_mm=quad_len_mm
                    )
                    if _feas:
                        p_br = ExtrusionPath(
                            segments=[copy.copy(s) for s in path.segments],
                            feature_type=path.feature_type,
                            modal=path.modal.clone(),
                            layer_idx=path.layer_idx,
                            z=path.z,
                            source_path_id=path.source_path_id,
                        )
                        assign_protected_item(p_br, reason, cfg.rib_support_tol_mm)
                        keep_bridge_whole = True
                if not keep_bridge_whole:
                    strands = decompose_bridge_strands(path)
                    for strand in strands:
                        assign_protected_item(strand, reason, cfg.rib_support_tol_mm)
            elif protect and reason == "OVERHANG_WALL":
                p_copy = ExtrusionPath(
                    segments=[copy.copy(s) for s in path.segments],
                    feature_type=path.feature_type,
                    modal=path.modal.clone(),
                    layer_idx=path.layer_idx,
                    z=path.z,
                    source_path_id=path.source_path_id,
                )
                assign_protected_item(p_copy, reason, cfg.overhang_support_tol_mm)
            else:
                # Smart Crossover: keep small closed loops & infill/patch clusters whole in the lightest
                # reachable quadrant instead of chopping them into dozens of tiny stubs & seam cuts!
                kept_whole = False
                is_closed_p = (
                    len(path.segments) >= 3
                    and math.hypot(path.segments[0].x0 - path.segments[-1].x1, path.segments[0].y0 - path.segments[-1].y1) < 0.15
                )
                base_cap = cfg.smart_crossover_closed_max_len_mm if is_closed_p else cfg.smart_crossover_max_len_mm
                ft_low = path.feature_type.lower()
                is_patch_feat = ("infill" in ft_low or "surface" in ft_low or "floating" in ft_low)
                # Allow larger whole infill/surface patches as long as they stay <= 32% of the layer
                # and don't overload the receiving quadrant past 38% of the layer!
                len_cap = max(base_cap, 0.32 * layer_total_len) if is_patch_feat else max(base_cap, 0.24 * layer_total_len)
                q_bal_cap = max(base_cap * 1.4, 0.36 * layer_total_len)
                p_len = path.total_length
                if cfg.smart_crossover and p_len <= len_cap:
                    reach_lim = max(0.0, cfg.max_reach_mm - 0.75)
                    b = path.bbox
                    legal: list[tuple[float, int]] = []
                    for qc in (1, 2, 3, 4):
                        ix = max(0.0, cfg.cx - b[0]) if qc in (1, 4) else max(0.0, b[2] - cfg.cx)
                        iy = max(0.0, cfg.cy - b[1]) if qc in (1, 2) else max(0.0, b[3] - cfg.cy)
                        intr = max(ix, iy)
                        if intr <= reach_lim and (quad_len_mm[qc] + p_len <= q_bal_cap or p_len <= base_cap):
                            legal.append((quad_len_mm[qc] + intr * 2.5, qc))
                    if legal:
                        legal.sort()
                        best_q = legal[0][1]
                        p_whole = ExtrusionPath(
                            segments=[copy.copy(s) for s in path.segments],
                            feature_type=path.feature_type,
                            modal=path.modal.clone(),
                            layer_idx=path.layer_idx,
                            z=path.z,
                            quadrant=best_q,
                            source_path_id=path.source_path_id,
                        )
                        annotate_yield_zone(p_whole, cfg)
                        quad_paths[best_q].append(p_whole)
                        quad_len_mm[best_q] += p_len
                        record_yield(p_whole)
                        kept_whole = True
                if not kept_whole:
                    pieces, cuts = _split_normal_path(path, x_split, y_split, cfg)
                    layer_cuts.extend(cuts)
                    for pc in pieces:
                        quad_paths[pc.quadrant].append(pc)
                        quad_len_mm[pc.quadrant] += pc.total_length
                        record_yield(pc)

        # Smart Crossover Per-Layer Reach-Bounded Load Rebalancing:
        # If one quadrant is significantly heavier than an adjacent quadrant on this layer (e.g., at 45°
        # diagonal placement or asymmetric hull/cabin slices), cleanly transfer near-seam paths whose
        # full bbox sits strictly within `max_reach_mm - 0.75 mm` of the lighter neighbor!
        if (not use_native_quads) and cfg.smart_crossover and cfg.max_reach_mm >= 4.0 and layer_total_len > 25.0:
            rebal_reach = max(0.0, cfg.max_reach_mm - 0.75)
            for _pass in range(24):
                q_heavy = max((1, 2, 3, 4), key=lambda qq: quad_len_mm[qq])
                q_light = min((1, 2, 3, 4), key=lambda qq: quad_len_mm[qq])
                gap = quad_len_mm[q_heavy] - quad_len_mm[q_light]
                if gap < max(12.0, 0.08 * layer_total_len):
                    break
                best_move: Optional[tuple[float, int, int, float]] = None  # (score, path_idx, dst_q, p_len)
                for idx_p, pc in enumerate(quad_paths[q_heavy]):
                    pl = pc.total_length
                    if pl <= 0.5 or pl > gap * 0.92:
                        continue
                    b = pc.bbox
                    for dst_q in (1, 2, 3, 4):
                        if dst_q == q_heavy:
                            continue
                        if quad_len_mm[dst_q] + pl >= quad_len_mm[q_heavy] - 3.0:
                            continue
                        ix = max(0.0, cfg.cx - b[0]) if dst_q in (1, 4) else max(0.0, b[2] - cfg.cx)
                        iy = max(0.0, cfg.cy - b[1]) if dst_q in (1, 2) else max(0.0, b[3] - cfg.cy)
                        intr = max(ix, iy)
                        if intr <= rebal_reach:
                            # Prefer smallest intrusion & largest reduction of max(quad_len)
                            new_diff = abs((quad_len_mm[q_heavy] - pl) - (quad_len_mm[dst_q] + pl))
                            sc_m = new_diff + intr * 2.2 - (pl * 0.15)
                            if best_move is None or sc_m < best_move[0]:
                                best_move = (sc_m, idx_p, dst_q, pl)
                if best_move is None:
                    break
                _, idx_p, dst_q, pl = best_move
                moved = quad_paths[q_heavy].pop(idx_p)
                moved.quadrant = dst_q
                annotate_yield_zone(moved, cfg)
                quad_paths[dst_q].append(moved)
                quad_len_mm[q_heavy] -= pl
                quad_len_mm[dst_q] += pl
                record_yield(moved)

        split_layers.append(
            SplitLayerResult(
                layer_idx=lyr.layer_idx,
                z=lyr.z,
                layer_height=lyr.layer_height,
                x_split=x_split,
                y_split=y_split,
                dx_stagger=dx_st,
                dy_stagger=dy_st,
                preamble_lines=list(lyr.preamble_lines),
                epilogue_lines=list(lyr.epilogue_lines),
                quad_paths=quad_paths,
                cut_points=layer_cuts,
                seam_cuts=len(layer_cuts),
                bridges_protected=bridges_prot,
                internal_bridges_protected=int_bridges_prot,
                overhangs_protected=overhangs_prot,
                bridges_rib_anchored=bridges_rib_anc,
                bridges_wave_pier_split=bridges_wave_sp,
                bridges_midair_stitched=bridges_midair_st,
                bridge_quad_counts=bridge_q_counts,
                yield_events=yield_events,
            )
        )

    # Post-pass: synthesize sinusoidal breakaway wave piers on layers below any Tier-2 chasms
    if all_wave_pier_needs:
        full_grids = [get_part_grid(i) for i in range(len(parsed.layers))]
        _synthesize_wave_piers(all_wave_pier_needs, split_layers, full_grids, parsed, cfg)  # type: ignore

    stats = compute_job_stats(parsed, split_layers, cfg)
    stats["native_orca_quad"] = use_native_quads
    if use_native_quads:
        stats["native_orca_mode"] = parsed.native_quad_mode or "interlock_islands"
        stats["native_orca_tagged_paths"] = parsed.native_quad_path_count
    if auto_place_meta is not None:
        stats["auto_placement"] = auto_place_meta
    elif abs(cfg.shift_xy[0]) > 1e-6 or abs(cfg.shift_xy[1]) > 1e-6 or abs(cfg.rotate_deg) > 1e-6:
        stats["auto_placement"] = {
            "enabled": False,
            "shift_xy": [round(cfg.shift_xy[0], 2), round(cfg.shift_xy[1], 2)],
            "rotate_deg": round(cfg.rotate_deg, 1),
        }
    return SplitJobResult(parsed=parsed, config=cfg, layers=split_layers, stats=stats)


# ---------------------------------------------------------------------------
# Kinematic Time Estimation & Statistics
# ---------------------------------------------------------------------------

def _trapezoid_time(dist: float, v_cruise: float, accel: float, v_entry: float = 0.0, v_exit: float = 0.0) -> float:
    """Time (s) to traverse distance `dist` (mm) with trapezoidal velocity profile."""
    if dist <= EPS:
        return 0.0
    v = max(v_cruise, 1.0)
    a = max(accel, 100.0)
    v0 = min(max(v_entry, 0.0), v)
    v1 = min(max(v_exit, 0.0), v)

    d_accel = max(0.0, (v * v - v0 * v0) / (2.0 * a))
    d_decel = max(0.0, (v * v - v1 * v1) / (2.0 * a))

    if d_accel + d_decel <= dist:
        t_acc = (v - v0) / a
        t_dec = (v - v1) / a
        t_cruise = (dist - d_accel - d_decel) / v
        return t_acc + t_cruise + t_dec

    # Triangular profile: compute peak speed reached
    v_peak_sq = max(v0 * v0, v1 * v1, a * dist + 0.5 * (v0 * v0 + v1 * v1))
    v_peak = math.sqrt(v_peak_sq)
    return max(0.0, (v_peak - v0) / a) + max(0.0, (v_peak - v1) / a)


def estimate_paths_time_s(
    paths: list[ExtrusionPath],
    cfg: SplitterConfig,
    retract_mm: float,
    retract_spd: float,
    z_hop_mm: float,
    travel_spd: float,
    start_xy: Optional[tuple[float, float]] = None,
) -> tuple[float, Optional[tuple[float, float]]]:
    """Estimate execution time (s) for an ordered sequence of paths on one nozzle."""
    if not paths:
        return 0.0, start_xy

    scv = 5.0  # Klipper square corner velocity (mm/s)
    total_t = 0.0
    pos = start_xy
    retract_cycle_t = (
        (2.0 * retract_mm / max(retract_spd, 1.0))
        + (2.0 * z_hop_mm / max(cfg.z_speed_mm_s, 1.0))
    )

    for path in paths:
        p_accel = cfg.est_accel_mm_s2
        if path.modal.accel_cmd:
            _, ap, _ = parse_gcode_line(path.modal.accel_cmd)
            if "S" in ap and ap["S"] > 0:
                p_accel = min(ap["S"], cfg.est_accel_mm_s2)

        # Travel from previous position to path start
        sx, sy = path.start_xy
        if pos is not None:
            tdist = math.hypot(sx - pos[0], sy - pos[1])
            if tdist > EPS:
                if tdist > cfg.min_travel_retract_mm:
                    total_t += retract_cycle_t
                total_t += _trapezoid_time(tdist, travel_spd, cfg.est_accel_mm_s2, 0.0, 0.0)

        # Extrusion segments with corner junction speed estimation
        segs = path.segments
        n = len(segs)
        dirs: list[tuple[float, float]] = []
        lens: list[float] = []
        speeds: list[float] = []
        for s in segs:
            l = s.length
            lens.append(l)
            speeds.append(max(s.feedrate / 60.0, 1.0))
            dirs.append(((s.x1 - s.x0) / l, (s.y1 - s.y0) / l) if l > EPS else (0.0, 0.0))

        v_junctions = [0.0] * (n + 1)
        for i in range(1, n):
            dot = dirs[i - 1][0] * dirs[i][0] + dirs[i - 1][1] * dirs[i][1]
            v_min = min(speeds[i - 1], speeds[i])
            if dot > 0.995:
                v_junctions[i] = v_min
            else:
                v_junctions[i] = min(v_min, scv / math.sqrt(max(1.0 - dot, 1e-3)))

        # Klipper-style forward + backward kinematic lookahead pass so micro-segments
        # (e.g. linearized G2/G3 arcs and scarf flow-fade steps) obey v^2 <= v0^2 + 2*a*d.
        for i in range(n):
            v_max_reach = math.sqrt(v_junctions[i] * v_junctions[i] + 2.0 * p_accel * lens[i])
            if v_junctions[i + 1] > v_max_reach:
                v_junctions[i + 1] = v_max_reach
        for i in range(n - 1, -1, -1):
            v_max_reach = math.sqrt(v_junctions[i + 1] * v_junctions[i + 1] + 2.0 * p_accel * lens[i])
            if v_junctions[i] > v_max_reach:
                v_junctions[i] = v_max_reach

        for i in range(n):
            total_t += _trapezoid_time(lens[i], speeds[i], p_accel, v_junctions[i], v_junctions[i + 1])

        if path.end_is_cut and cfg.wipe_mm > EPS:
            total_t += cfg.wipe_mm / max(cfg.wipe_speed_mm_s, 1.0)

        pos = path.end_xy

    return total_t, pos


def compute_job_stats(
    parsed: ParsedGcode,
    split_layers: list[SplitLayerResult],
    cfg: SplitterConfig,
) -> dict[str, Any]:
    """Compute comprehensive metrics, conservation checks, reach audits, and parallel speedup."""
    ret_mm = cfg.retract_mm if cfg.retract_mm is not None else parsed.detected_retract_mm
    ret_spd = cfg.retract_speed_mm_s if cfg.retract_speed_mm_s is not None else parsed.detected_retract_speed_mm_s
    zhop = cfg.z_hop_mm if cfg.z_hop_mm is not None else parsed.detected_z_hop_mm
    trav_spd = cfg.travel_speed_mm_s if cfg.travel_speed_mm_s is not None else parsed.detected_travel_speed_mm_s

    # Baseline single-nozzle time on original unsplit paths
    orig_time_s = 0.0
    orig_pos: Optional[tuple[float, float]] = (cfg.cx, cfg.cy)
    for lyr in parsed.layers:
        dt, orig_pos = estimate_paths_time_s(
            lyr.paths, cfg, ret_mm, ret_spd, zhop, trav_spd, orig_pos
        )
        orig_time_s += dt

    # Per-quadrant and single-nozzle-sim timing
    quad_total_s = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
    quad_pos: dict[int, Optional[tuple[float, float]]] = {
        1: (cfg.cx + 30.0, cfg.cy + 30.0),
        2: (cfg.cx - 30.0, cfg.cy + 30.0),
        3: (cfg.cx - 30.0, cfg.cy - 30.0),
        4: (cfg.cx + 30.0, cfg.cy - 30.0),
    }
    parallel_total_s = 0.0
    yield_wait_total_s = 0.0
    sim_total_s = 0.0
    sim_pos: Optional[tuple[float, float]] = (cfg.cx, cfg.cy)

    out_total_e = 0.0
    out_total_len = 0.0
    quad_e = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
    quad_paths_count = {1: 0, 2: 0, 3: 0, 4: 0}
    quad_max_intrusion = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
    bridge_quad_totals = {1: 0, 2: 0, 3: 0, 4: 0}
    yield_counts_by_reason: dict[str, int] = defaultdict(int)
    reach_violations: list[dict[str, Any]] = []

    total_cuts = 0
    total_bridges_prot = 0
    total_int_bridges_prot = 0
    total_overhangs_prot = 0
    total_bridges_rib_anc = 0
    total_bridges_wave_sp = 0
    total_bridges_midair_st = 0
    total_wave_pier_paths = 0

    for sl in split_layers:
        total_cuts += sl.seam_cuts
        total_bridges_prot += sl.bridges_protected
        total_int_bridges_prot += sl.internal_bridges_protected
        total_overhangs_prot += sl.overhangs_protected
        total_bridges_rib_anc += sl.bridges_rib_anchored
        total_bridges_wave_sp += sl.bridges_wave_pier_split
        total_bridges_midair_st += sl.bridges_midair_stitched
        total_wave_pier_paths += sl.wave_pier_paths
        for q in (1, 2, 3, 4):
            bridge_quad_totals[q] += sl.bridge_quad_counts[q]

        layer_q_times = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        layer_bridge_yield_t = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        active_quads_on_layer = 0

        for q in cfg.quad_order:
            qpaths = sl.quad_paths[q]
            if not qpaths:
                continue
            active_quads_on_layer += 1
            quad_paths_count[q] += len(qpaths)
            for p in qpaths:
                pe = p.total_e
                out_total_e += pe
                out_total_len += p.total_length
                quad_e[q] += pe
                if p.max_intrusion_mm > quad_max_intrusion[q]:
                    quad_max_intrusion[q] = p.max_intrusion_mm
                if p.yield_neighbors:
                    yield_counts_by_reason[p.yield_reason] += 1
                    if p.max_intrusion_mm > cfg.max_reach_mm + 1e-4:
                        reach_violations.append(
                            {
                                "layer": sl.layer_idx,
                                "quad": f"Q{q}",
                                "reason": p.yield_reason,
                                "feature_type": p.feature_type,
                                "intrusion_mm": round(p.max_intrusion_mm, 3),
                                "limit_mm": cfg.max_reach_mm,
                            }
                        )
                    if p.is_protected:
                        pt, _ = estimate_paths_time_s([p], cfg, ret_mm, ret_spd, zhop, trav_spd, None)
                        layer_bridge_yield_t[q] += pt

            qt, quad_pos[q] = estimate_paths_time_s(
                qpaths, cfg, ret_mm, ret_spd, zhop, trav_spd, quad_pos[q]
            )
            layer_q_times[q] = qt
            quad_total_s[q] += qt

            # Single-nozzle sequential simulation time
            st, sim_pos = estimate_paths_time_s(
                qpaths, cfg, ret_mm, ret_spd, zhop, trav_spd, sim_pos
            )
            sim_total_s += st

        if active_quads_on_layer > 1 and cfg.seam_delay_s > 0:
            sim_total_s += (active_quads_on_layer - 1) * cfg.seam_delay_s

        # Conservative estimate of bridge-yield serialization penalty on this layer
        active_yield_times = [t for t in layer_bridge_yield_t.values() if t > 0]
        layer_yield_penalty = (sum(active_yield_times) - max(active_yield_times)) if len(active_yield_times) > 1 else 0.0
        yield_wait_total_s += layer_yield_penalty
        parallel_total_s += max(layer_q_times.values()) + layer_yield_penalty + cfg.est_sync_overhead_s

    e_delta = out_total_e - parsed.input_total_e
    e_delta_pct = (100.0 * e_delta / parsed.input_total_e) if parsed.input_total_e > EPS else 0.0
    speedup = (orig_time_s / parallel_total_s) if parallel_total_s > EPS else 1.0

    return {
        "layer_count": len(split_layers),
        "bed_center_mm": [cfg.cx, cfg.cy],
        "stagger_delta_mm": cfg.delta_mm,
        "overlap_mm": cfg.overlap_mm,
        "flow_fade": cfg.flow_fade,
        "wipe_mm": cfg.wipe_mm,
        "protect_internal_bridges": cfg.protect_internal_bridges,
        "protect_overhangs": cfg.protect_overhangs,
        "input_e_mode": "M83 (relative)" if parsed.input_e_relative else "M82 (absolute)",
        "arcs_linearized": parsed.input_arcs_linearized,
        "input_total_e_mm": round(parsed.input_total_e, 4),
        "output_total_e_mm": round(out_total_e, 4),
        "e_delta_mm": round(e_delta, 4),
        "e_delta_pct": round(e_delta_pct, 3),
        "seam_cuts_total": total_cuts,
        "bridges_protected_total": total_bridges_prot,
        "internal_bridges_protected_total": total_int_bridges_prot,
        "overhangs_protected_total": total_overhangs_prot,
        "bridges_rib_anchored_total": total_bridges_rib_anc,
        "bridges_wave_pier_split_total": total_bridges_wave_sp,
        "bridges_midair_stitched_total": total_bridges_midair_st,
        "wave_pier_paths_total": total_wave_pier_paths,
        "bridge_reach_policy": cfg.bridge_reach_policy,
        "unbacked_bridge_policy": cfg.unbacked_bridge_policy,
        "bridge_assignments_by_quad": {f"Q{q}": bridge_quad_totals[q] for q in (1, 2, 3, 4)},
        "yield_counts_by_reason": dict(yield_counts_by_reason),
        "max_intrusion_mm_by_quad": {f"Q{q}": round(quad_max_intrusion[q], 3) for q in (1, 2, 3, 4)},
        "quadrant_max_reach_limit_mm": cfg.max_reach_mm,
        "reach_violation_count": len(reach_violations),
        "reach_violations_sample": reach_violations[:10],
        "quad_paths_count": {f"Q{q}": quad_paths_count[q] for q in (1, 2, 3, 4)},
        "quad_e_mm": {f"Q{q}": round(quad_e[q], 3) for q in (1, 2, 3, 4)},
        "est_single_nozzle_orig_s": round(orig_time_s, 2),
        "est_single_nozzle_sim_s": round(sim_total_s, 2),
        "est_quad_parallel_s": round(parallel_total_s, 2),
        "est_yield_wait_s": round(yield_wait_total_s, 2),
        "est_parallel_speedup_x": round(speedup, 2),
        "est_quad_times_s": {f"Q{q}": round(quad_total_s[q], 2) for q in (1, 2, 3, 4)},
        "detected_motion": {
            "retract_mm": ret_mm,
            "retract_speed_mm_s": ret_spd,
            "z_hop_mm": zhop,
            "travel_speed_mm_s": trav_spd,
        },
    }


# ---------------------------------------------------------------------------
# G-code Emitter (Safe for Bambu P1S / H2D & Klipper)
# ---------------------------------------------------------------------------

class _NozzleEmitter:
    """Stateful G-code writer tracking XYZ, E (M83 or M82), retraction, Z-hop, and modal state."""

    def __init__(
        self,
        cfg: SplitterConfig,
        use_relative_e: bool,
        retract_mm: float,
        retract_speed_mm_s: float,
        unretract_speed_mm_s: float,
        z_hop_mm: float,
        travel_speed_mm_s: float,
        origin_shift: tuple[float, float] = (0.0, 0.0),
        feature_tag_prefix: str = ";TYPE:",
        width_tag_prefix: str = ";WIDTH:",
    ) -> None:
        self.cfg = cfg
        self.use_relative_e = use_relative_e
        self.retract_mm = retract_mm
        self.retract_f = retract_speed_mm_s * 60.0
        self.unretract_f = unretract_speed_mm_s * 60.0
        self.z_hop_mm = z_hop_mm
        self.travel_f = travel_speed_mm_s * 60.0
        self.z_f = cfg.z_speed_mm_s * 60.0
        self.ox, self.oy = origin_shift
        self.feature_tag_prefix = feature_tag_prefix
        self.width_tag_prefix = width_tag_prefix

        self.lines: list[str] = []
        self.cur_x: Optional[float] = None
        self.cur_y: Optional[float] = None
        self.cur_z: Optional[float] = None
        self.cur_f: Optional[float] = None
        self.e_abs: float = 0.0
        self.retracted: bool = False
        self.z_hopped: bool = False
        self.base_z: Optional[float] = None
        self.active_modal = ModalState()

    def _fmt_xy(self, x: float, y: float) -> tuple[float, float]:
        return (x - self.ox, y - self.oy)

    def _emit_e_val(self, de: float) -> float:
        if self.use_relative_e:
            return de
        self.e_abs += de
        return self.e_abs

    def emit_comment(self, text: str) -> None:
        self.lines.append(text if text.startswith(";") else f"; {text}")

    def emit_raw(self, raw_lines: Iterable[str]) -> None:
        self.lines.extend(raw_lines)

    def ensure_modes(self) -> None:
        self.lines.append("G90")
        self.lines.append("M83" if self.use_relative_e else "M82")
        if not self.use_relative_e:
            self.lines.append("G92 E0")
            self.e_abs = 0.0

    def reset_e_zero(self) -> None:
        if not self.use_relative_e:
            self.lines.append("G92 E0")
            self.e_abs = 0.0

    def sync_modal(self, target: ModalState) -> None:
        # Feature type (preserves Bambu '; FEATURE: ' or OrcaSlicer ';TYPE:' style)
        if target.feature_type != self.active_modal.feature_type:
            self.lines.append(f"{self.feature_tag_prefix}{target.feature_type}")
            self.active_modal.feature_type = target.feature_type
        if target.width_mm is not None and target.width_mm != self.active_modal.width_mm:
            self.lines.append(f"{self.width_tag_prefix}{target.width_mm:.3f}")
            self.active_modal.width_mm = target.width_mm
        # Fan channels tracked independently (Bambu P1/P2/P3 safe!)
        for ch, cmd_str in target.fan_cmds.items():
            if self.active_modal.fan_cmds.get(ch) != cmd_str:
                self.lines.append(cmd_str)
                self.active_modal.fan_cmds[ch] = cmd_str
        # Acceleration
        if target.accel_cmd and target.accel_cmd != self.active_modal.accel_cmd:
            self.lines.append(target.accel_cmd)
            self.active_modal.accel_cmd = target.accel_cmd
        # Pressure advance
        if target.pa_cmd and target.pa_cmd != self.active_modal.pa_cmd:
            self.lines.append(target.pa_cmd)
            self.active_modal.pa_cmd = target.pa_cmd

    def _emit_wipe_back(self, path: ExtrusionPath, retract_portion: float) -> float:
        """Trace backward along freshly extruded path for cfg.wipe_mm while partially retracting."""
        wipe_rem = min(self.cfg.wipe_mm, path.total_length * 0.8)
        if wipe_rem <= EPS or retract_portion <= EPS:
            return 0.0
        wipe_f = self.cfg.wipe_speed_mm_s * 60.0
        pts: list[tuple[float, float, float]] = []
        accum = 0.0
        for seg in reversed(path.segments):
            sl = seg.length
            if sl <= EPS:
                continue
            if accum + sl >= wipe_rem:
                frac = (wipe_rem - accum) / sl
                tx = seg.x1 + (seg.x0 - seg.x1) * frac
                ty = seg.y1 + (seg.y0 - seg.y1) * frac
                pts.append((tx, ty, wipe_rem - accum))
                accum = wipe_rem
                break
            pts.append((seg.x0, seg.y0, sl))
            accum += sl
        if accum <= EPS:
            return 0.0
        self.lines.append(";WIPE_START")
        retracted_so_far = 0.0
        for tx, ty, step_d in pts:
            step_e = -retract_portion * (step_d / accum)
            retracted_so_far += -step_e
            ox, oy = self._fmt_xy(tx, ty)
            ev = self._emit_e_val(step_e)
            self.lines.append(f"G1 X{ox:.3f} Y{oy:.3f} E{ev:.5f} F{wipe_f:.0f}")
            self.cur_x, self.cur_y = tx, ty
            self.cur_f = wipe_f
        self.lines.append(";WIPE_END")
        return retracted_so_far

    def retract(self, path_for_wipe: Optional[ExtrusionPath] = None) -> None:
        if self.retracted or self.retract_mm <= EPS:
            return
        already = 0.0
        if path_for_wipe is not None and path_for_wipe.end_is_cut and self.cfg.wipe_mm > EPS:
            already = self._emit_wipe_back(
                path_for_wipe, self.retract_mm * self.cfg.wipe_retract_fraction
            )
        rem = self.retract_mm - already
        if rem > EPS:
            ev = self._emit_e_val(-rem)
            self.lines.append(f"G1 E{ev:.5f} F{self.retract_f:.0f}")
            self.cur_f = self.retract_f
        self.retracted = True

    def unretract(self) -> None:
        if not self.retracted or self.retract_mm <= EPS:
            return
        ev = self._emit_e_val(self.retract_mm)
        self.lines.append(f"G1 E{ev:.5f} F{self.unretract_f:.0f}")
        self.cur_f = self.unretract_f
        self.retracted = False

    def z_hop_up(self, target_z: float, min_hop: float = 0.0) -> None:
        hop = max(self.z_hop_mm, min_hop)
        if hop <= EPS:
            return
        hop_z = target_z + hop
        if self.cur_z is None or self.cur_z < hop_z - 1e-4:
            self.lines.append(f"G1 Z{hop_z:.3f} F{self.z_f:.0f}")
            self.cur_z = hop_z
            self.cur_f = self.z_f
        self.z_hopped = True
        self.base_z = target_z

    def z_hop_down(self, target_z: float) -> None:
        if self.cur_z is None or abs(self.cur_z - target_z) > 1e-4:
            self.lines.append(f"G1 Z{target_z:.3f} F{self.z_f:.0f}")
            self.cur_z = target_z
            self.cur_f = self.z_f
        self.z_hopped = False
        self.base_z = target_z

    def travel_to(self, x: float, y: float, z: float, force_retract: bool = False, prev_path: Optional[ExtrusionPath] = None) -> None:
        first_move = (self.cur_x is None or self.cur_y is None)
        dist = math.hypot(x - self.cur_x, y - self.cur_y) if not first_move else 999.0
        need_retract = (not self.retracted) and (
            first_move or force_retract or dist > self.cfg.min_travel_retract_mm
        )

        if need_retract:
            self.retract(path_for_wipe=prev_path)
            if self.z_hop_mm > EPS:
                ref_z = max(z, self.base_z if self.base_z is not None else z)
                self.z_hop_up(ref_z)
        elif first_move and self.z_hop_mm > EPS:
            self.z_hop_up(z)

        if dist > EPS:
            ox, oy = self._fmt_xy(x, y)
            f_part = f" F{self.travel_f:.0f}" if self.cur_f != self.travel_f else ""
            self.lines.append(f"G1 X{ox:.3f} Y{oy:.3f}{f_part}")
            self.cur_x, self.cur_y = x, y
            self.cur_f = self.travel_f

        self.z_hop_down(z)
        self.unretract()

    def emit_seam_delay(self, delay_s: float, next_xy: tuple[float, float], z: float, prev_path: Optional[ExtrusionPath] = None) -> None:
        if delay_s <= EPS:
            return
        self.retract(path_for_wipe=prev_path)
        # Lift >= 1.0 mm so nozzle never craters/melts the seam during cooling dwell
        self.z_hop_up(z, min_hop=1.0)
        if self.cfg.delay_park_xy is not None:
            px, py = self.cfg.delay_park_xy
            # Guard against Bambu P1S/X1C front-left filament cutter exclusion zone
            if px < BAMBU_CUTTER_MAX_X and py < BAMBU_CUTTER_MAX_Y:
                px = max(px, BAMBU_CUTTER_MAX_X + 5.0)
        else:
            px, py = next_xy
        ox, oy = self._fmt_xy(px, py)
        self.lines.append(f"G1 X{ox:.3f} Y{oy:.3f} F{self.travel_f:.0f}")
        self.cur_x, self.cur_y = px, py
        self.cur_f = self.travel_f
        ms = int(round(delay_s * 1000.0))
        self.lines.append(f";QUAD_SEAM_DELAY {delay_s:.2f}s")
        self.lines.append(f"G4 P{ms}")

    def emit_path(self, path: ExtrusionPath, prev_path: Optional[ExtrusionPath] = None) -> None:
        # Emit ;QUAD_YIELD before traveling into a neighbor's nominal zone so a real
        # 4-Klipper coordinator holds the interlock before any cross-seam approach move.
        if path.yield_neighbors:
            nb = ",".join(f"Q{n}" for n in path.yield_neighbors)
            bx0, by0, bx1, by1 = path.bbox
            self.lines.append(
                f";QUAD_YIELD OWNER=Q{path.quadrant} NEIGHBORS={nb} "
                f"AXIS={path.yield_axes} MAX_INTRUSION_MM={path.max_intrusion_mm:.3f} "
                f"REASON={path.yield_reason} TYPE={path.feature_type} "
                f"BBOX=[{bx0:.2f},{by0:.2f},{bx1:.2f},{by1:.2f}]"
            )

        sx, sy = path.start_xy
        self.travel_to(sx, sy, path.z, prev_path=prev_path)
        self.sync_modal(path.modal)
        if path.protection_reason == "WAVE_PIER":
            self.lines.append(f";QUAD_WAVE_PIER LAYER={path.layer_idx} QUAD=Q{path.quadrant}")
        elif path.protection_reason == "MIDAIR_STITCH":
            self.lines.append(f";QUAD_MIDAIR_STITCH LAYER={path.layer_idx} QUAD=Q{path.quadrant}")

        for seg in path.segments:
            if seg.length < 1e-4 and seg.de < 1e-6:
                continue
            ox, oy = self._fmt_xy(seg.x1, seg.y1)
            z_part = f" Z{seg.z:.3f}" if (self.cur_z is None or abs(seg.z - self.cur_z) > 1e-4) else ""
            f_part = f" F{seg.feedrate:.0f}" if (self.cur_f is None or abs(seg.feedrate - self.cur_f) > 0.5) else ""
            if seg.de >= 1e-5:
                ev = self._emit_e_val(seg.de)
                self.lines.append(f"G1 X{ox:.3f} Y{oy:.3f}{z_part} E{ev:.5f}{f_part}")
            else:
                # Zero-E scarf feather tip: emit clean travel-like coast without E0.00000
                self.lines.append(f"G1 X{ox:.3f} Y{oy:.3f}{z_part}{f_part}")
            self.cur_x, self.cur_y, self.cur_z = seg.x1, seg.y1, seg.z
            if f_part:
                self.cur_f = seg.feedrate

        if path.protection_reason == "MIDAIR_STITCH" and self.cfg.midair_cool_dwell_s > EPS:
            ms = int(round(self.cfg.midair_cool_dwell_s * 1000.0))
            self.lines.append(f";QUAD_STITCH_FREEZE {self.cfg.midair_cool_dwell_s:.2f}s")
            self.lines.append(f"G4 P{ms}")

        if path.yield_neighbors:
            nb = ",".join(f"Q{n}" for n in path.yield_neighbors)
            self.lines.append(f";QUAD_YIELD_END OWNER=Q{path.quadrant} NEIGHBORS={nb}")


def _resolve_e_mode(parsed: ParsedGcode, cfg: SplitterConfig) -> bool:
    if cfg.e_mode == "relative":
        return True
    if cfg.e_mode == "absolute":
        return False
    return parsed.input_e_relative


def _resolve_motion_params(parsed: ParsedGcode, cfg: SplitterConfig) -> tuple[float, float, float, float, float]:
    ret_mm = cfg.retract_mm if cfg.retract_mm is not None else parsed.detected_retract_mm
    ret_spd = cfg.retract_speed_mm_s if cfg.retract_speed_mm_s is not None else parsed.detected_retract_speed_mm_s
    unret_spd = cfg.unretract_speed_mm_s if cfg.unretract_speed_mm_s is not None else ret_spd
    zhop = cfg.z_hop_mm if cfg.z_hop_mm is not None else parsed.detected_z_hop_mm
    trav_spd = cfg.travel_speed_mm_s if cfg.travel_speed_mm_s is not None else parsed.detected_travel_speed_mm_s
    return ret_mm, ret_spd, unret_spd, zhop, trav_spd


def generate_single_nozzle_sim(job: SplitJobResult) -> str:
    """Emit ONE printable Bambu P1S / H2D `.gcode` executing Q1->Q2->Q3->Q4 per layer."""
    cfg = job.config
    parsed = job.parsed
    use_rel_e = _resolve_e_mode(parsed, cfg)
    ret_mm, ret_spd, unret_spd, zhop, trav_spd = _resolve_motion_params(parsed, cfg)

    em = _NozzleEmitter(
        cfg,
        use_rel_e,
        ret_mm,
        ret_spd,
        unret_spd,
        zhop,
        trav_spd,
        feature_tag_prefix=parsed.feature_tag_prefix,
        width_tag_prefix=parsed.width_tag_prefix,
    )

    # Preserve original header & machine start G-code verbatim
    em.emit_raw(parsed.preamble_lines)
    em.emit_comment("=== QUADRINATOR SINGLE-NOZZLE 4-QUADRANT SIMULATOR ===")
    em.emit_comment(
        f"CENTER=({cfg.cx:.2f},{cfg.cy:.2f}) DELTA=+/-{cfg.delta_mm:.2f}mm "
        f"OVERLAP={cfg.overlap_mm:.2f}mm FLOW_FADE={cfg.flow_fade} "
        f"WIPE={cfg.wipe_mm:.2f}mm SEAM_DELAY={cfg.seam_delay_s:.2f}s"
    )
    em.emit_comment(
        f"PROTECT_INTERNAL_BRIDGES={cfg.protect_internal_bridges} "
        f"PROTECT_OVERHANGS={cfg.protect_overhangs} "
        f"QUAD_ORDER={','.join('Q'+str(q) for q in cfg.quad_order)}"
    )
    em.ensure_modes()
    if parsed.layer0_initial_prime_mm > EPS:
        # Input preamble ended retracted and Layer 0 began with an explicit prime
        em.retracted = True
        em.retract_mm_initial_prime = parsed.layer0_initial_prime_mm  # diagnostic

    last_path: Optional[ExtrusionPath] = None
    primed_initial = (parsed.layer0_initial_prime_mm <= EPS)
    for sl in job.layers:
        em.emit_raw(sl.preamble_lines)
        em.emit_comment(
            f"QUAD_LAYER {sl.layer_idx} Z={sl.z:.3f} "
            f"X_SPLIT={sl.x_split:.3f} Y_SPLIT={sl.y_split:.3f} "
            f"STAGGER=({sl.dx_stagger:+.2f},{sl.dy_stagger:+.2f})"
        )
        em.reset_e_zero()

        first_quad_on_layer = True
        for q in cfg.quad_order:
            qpaths = sl.quad_paths[q]
            if not qpaths:
                continue
            if not first_quad_on_layer and cfg.seam_delay_s > EPS:
                em.emit_seam_delay(cfg.seam_delay_s, qpaths[0].start_xy, sl.z, prev_path=last_path)
            first_quad_on_layer = False

            em.emit_comment(f"QUAD_START Q{q} LAYER={sl.layer_idx} PATHS={len(qpaths)}")
            for p in qpaths:
                if not primed_initial:
                    # Input preamble ended retracted; travel to first start (skipping double retract)
                    # then apply exact initial prime from input Layer 0
                    sx, sy = p.start_xy
                    em.retracted = False
                    if em.z_hop_mm > EPS:
                        em.z_hop_up(p.z)
                    ox, oy = em._fmt_xy(sx, sy)
                    em.lines.append(f"G1 X{ox:.3f} Y{oy:.3f} F{em.travel_f:.0f}")
                    em.cur_x, em.cur_y, em.cur_f = sx, sy, em.travel_f
                    em.z_hop_down(p.z)
                    ev = em._emit_e_val(parsed.layer0_initial_prime_mm)
                    em.lines.append(f"G1 E{ev:.5f} F{em.unretract_f:.0f} ; initial prime")
                    primed_initial = True
                em.emit_path(p, prev_path=last_path)
                last_path = p
            em.emit_comment(f"QUAD_END Q{q} LAYER={sl.layer_idx}")

        if sl.epilogue_lines:
            em.emit_raw(sl.epilogue_lines)

    # Clean final retract before original end G-code
    em.retract(path_for_wipe=last_path)
    em.emit_comment("=== END QUADRINATOR PRINT BODY (ORIGINAL EPILOGUE FOLLOWS) ===")
    if not use_rel_e:
        em.lines.append("G92 E0")
    em.emit_raw(parsed.epilogue_lines)
    return "\n".join(em.lines) + "\n"


def generate_quad_bundle(
    job: SplitJobResult,
    out_dir: Path,
    schedule: Optional[Any] = None,
) -> dict[str, Path]:
    """Emit q1.gcode..q4.gcode with ;SYNC_LAYER N & ;QUAD_YIELD markers,
    plus manifest.json and summary.txt. When `schedule` (from collision_scheduler)
    is provided, emits exact synchronized zero-ooze dogleg travels, off-part
    safe-park retreats, timed waits, and feedrate-modulated extrusions.
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    cfg = job.config
    parsed = job.parsed
    use_rel_e = _resolve_e_mode(parsed, cfg)
    ret_mm, ret_spd, unret_spd, zhop, trav_spd = _resolve_motion_params(parsed, cfg)
    origin_shift = (cfg.cx, cfg.cy) if cfg.center_origin else (0.0, 0.0)

    written: dict[str, Path] = {}
    for q in (1, 2, 3, 4):
        em = _NozzleEmitter(
            cfg, use_rel_e, ret_mm, ret_spd, unret_spd, zhop, trav_spd, origin_shift=origin_shift
        )
        em.emit_comment(f"=== QUADRINATOR KLIPPER QUADRANT Q{q} ({QUAD_LABELS[q]}) ===")
        em.emit_comment(
            f"COORDINATE_FRAME={'BED_CENTERED' if cfg.center_origin else 'BED_NATIVE'} "
            f"CENTER=({cfg.cx:.2f},{cfg.cy:.2f}) DELTA=+/-{cfg.delta_mm:.2f}mm "
            f"OVERLAP={cfg.overlap_mm:.2f}mm MAX_REACH={cfg.max_reach_mm:.2f}mm"
        )
        em.emit_comment(f"LAYERS={len(job.layers)} QUAD_PATHS={job.stats['quad_paths_count'][f'Q{q}']}")
        em.ensure_modes()

        last_path: Optional[ExtrusionPath] = None
        for sl in job.layers:
            qpaths = sl.quad_paths[q]
            em.lines.append(
                f";SYNC_LAYER {sl.layer_idx} Z={sl.z:.3f} "
                f"X_SPLIT={sl.x_split - origin_shift[0]:.3f} "
                f"Y_SPLIT={sl.y_split - origin_shift[1]:.3f} "
                f"QUAD=Q{q} PATHS={len(qpaths)}"
            )
            if cfg.klipper_sync_macro:
                em.lines.append(
                    f"{cfg.klipper_sync_macro} LAYER={sl.layer_idx} Z={sl.z:.3f} QUAD={q}"
                )
            # Forward layer-level temp changes: M104/M109 to all quads; M140/M190 to Q1 only (bed SSR on Q1 HE0)
            for pl in sl.preamble_lines:
                pcmd, _, _ = parse_gcode_line(pl)
                if pcmd in ("M104", "M109"):
                    em.lines.append(pl.split(";")[0].strip())
                elif pcmd in ("M140", "M190") and q == 1:
                    em.lines.append(pl.split(";")[0].strip())
            em.reset_e_zero()
            if schedule is not None and sl.layer_idx < len(schedule.layers):
                sc_l = schedule.layers[sl.layer_idx]
                sc_paths = sc_l.quad_paths[q]
                sc_tactics = sc_l.quad_path_tactics[q]
                sc_times = sc_l.quad_path_times[q]
                sc_moves = sc_l.quad_moves[q]
                if not sc_paths and not sc_moves:
                    em.retract(path_for_wipe=last_path)
                    continue
                emitted_pi: set[int] = set()
                for mv in sc_moves:
                    if mv.kind == "extrude":
                        if mv.path_idx not in emitted_pi and 0 <= mv.path_idx < len(sc_paths):
                            emitted_pi.add(mv.path_idx)
                            p = sc_paths[mv.path_idx]
                            tac = sc_tactics[mv.path_idx] if mv.path_idx < len(sc_tactics) else "direct"
                            t_a, t_b = sc_times[mv.path_idx] if mv.path_idx < len(sc_times) else (mv.t0, mv.t1)
                            em.lines.append(f";CAD_PATH TACTIC={tac} T0={t_a:.3f} T1={t_b:.3f} FEED_SCALE={mv.feed_scale:.2f}")
                            em.emit_path(p, prev_path=last_path)
                            last_path = p
                    elif mv.kind in ("dogleg", "park_retreat", "layer_park"):
                        em.retract(path_for_wipe=last_path)
                        em.z_hop_up(sl.z)
                        ox, oy = em._fmt_xy(mv.x1, mv.y1)
                        spd_f = (math.hypot(mv.x1 - mv.x0, mv.y1 - mv.y0) / max(1e-3, mv.t1 - mv.t0)) * 60.0
                        spd_f = max(1200.0, min(em.travel_f * 1.5, spd_f))
                        em.lines.append(f";CAD_{mv.kind.upper()} {mv.note}")
                        em.lines.append(f"G1 X{ox:.3f} Y{oy:.3f} F{spd_f:.0f}")
                        em.cur_x, em.cur_y = mv.x1, mv.y1
                        em.cur_f = spd_f
                    elif mv.kind == "park_wait":
                        em.retract(path_for_wipe=last_path)
                        em.z_hop_up(sl.z)
                        dt_ms = max(1, int(round((mv.t1 - mv.t0) * 1000.0)))
                        em.lines.append(f";CAD_PARK_WAIT T0={mv.t0:.3f} T1={mv.t1:.3f} DUR={mv.t1 - mv.t0:.3f}s")
                        em.lines.append(f"G4 P{dt_ms}")
                continue
            if not qpaths:
                em.retract(path_for_wipe=last_path)
                continue
            for p in qpaths:
                em.emit_path(p, prev_path=last_path)
                last_path = p

        em.retract(path_for_wipe=last_path)
        em.emit_comment(f";SYNC_COMPLETE QUAD=Q{q}")
        q_path = out_dir / f"q{q}.gcode"
        q_path.write_text("\n".join(em.lines) + "\n", encoding="utf-8")
        written[f"q{q}"] = q_path

    # Per-layer manifest for Klipper sync daemon
    layer_manifest = []
    for sl in job.layers:
        layer_manifest.append(
            {
                "layer": sl.layer_idx,
                "z_mm": round(sl.z, 3),
                "x_split_mm": round(sl.x_split, 3),
                "y_split_mm": round(sl.y_split, 3),
                "seam_cuts": sl.seam_cuts,
                "bridges_protected": sl.bridges_protected,
                "internal_bridges_protected": sl.internal_bridges_protected,
                "overhangs_protected": sl.overhangs_protected,
                "quad_path_counts": {f"Q{q}": len(sl.quad_paths[q]) for q in (1, 2, 3, 4)},
                "yield_events": sl.yield_events,
            }
        )

    manifest = {
        "schema": "quadrinator.quad_bundle.v1",
        "summary": job.stats,
        "layers": layer_manifest,
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    written["manifest"] = manifest_path

    summary_path = out_dir / "summary.txt"
    summary_path.write_text(format_summary_text(job), encoding="utf-8")
    written["summary"] = summary_path
    return written


def format_summary_text(job: SplitJobResult) -> str:
    s = job.stats
    reach_status = "PASS" if s["reach_violation_count"] == 0 else f"WARN ({s['reach_violation_count']} > {s['quadrant_max_reach_limit_mm']} mm)"
    lines = [
        "=== Quadrinator 4-Quadrant G-code Split Summary ===",
        f"Layers: {s['layer_count']} | Input E-mode: {s['input_e_mode']} | Arcs linearized: {s['arcs_linearized']}",
        f"Center: ({s['bed_center_mm'][0]:.1f}, {s['bed_center_mm'][1]:.1f}) mm | Stagger: ±{s['stagger_delta_mm']:.2f} mm | Overlap: {s['overlap_mm']:.2f} mm | Flow-fade: {s['flow_fade']} | Wipe: {s['wipe_mm']:.2f} mm",
        f"Filament E: input={s['input_total_e_mm']:.3f} mm -> output={s['output_total_e_mm']:.3f} mm (delta {s['e_delta_mm']:+.4f} mm / {s['e_delta_pct']:+.2f}%)",
        f"Seam cuts: {s['seam_cuts_total']} | Intact Bridges: {s['bridges_protected_total']} | Internal Bridges: {s['internal_bridges_protected_total']} | Overhangs: {s['overhangs_protected_total']}",
        f"3-Tier Bridge Reach ({s['bridge_reach_policy']}/{s['unbacked_bridge_policy']}): L-1 rib-anchored={s['bridges_rib_anchored_total']} | Wave-pier splits={s['bridges_wave_pier_split_total']} ({s['wave_pier_paths_total']} pier paths) | Midair-stitch={s['bridges_midair_stitched_total']}",
        f"Bridge assignments: Q1={s['bridge_assignments_by_quad']['Q1']}, Q2={s['bridge_assignments_by_quad']['Q2']}, Q3={s['bridge_assignments_by_quad']['Q3']}, Q4={s['bridge_assignments_by_quad']['Q4']}",
        f"Yield events: {s['yield_counts_by_reason'] or 'none'}",
        f"Max seam intrusion: Q1={s['max_intrusion_mm_by_quad']['Q1']:.2f} mm, Q2={s['max_intrusion_mm_by_quad']['Q2']:.2f} mm, Q3={s['max_intrusion_mm_by_quad']['Q3']:.2f} mm, Q4={s['max_intrusion_mm_by_quad']['Q4']:.2f} mm (limit {s['quadrant_max_reach_limit_mm']:.1f} mm -> {reach_status})",
        f"Est. time (single-head orig): {s['est_single_nozzle_orig_s']:.1f} s ({s['est_single_nozzle_orig_s']/60:.2f} min)",
        f"Est. time (P1S single-nozzle-sim): {s['est_single_nozzle_sim_s']:.1f} s ({s['est_single_nozzle_sim_s']/60:.2f} min)",
        f"Est. time (4-quad parallel): {s['est_quad_parallel_s']:.1f} s ({s['est_quad_parallel_s']/60:.2f} min) -> {s['est_parallel_speedup_x']:.2f}x speedup (yield wait {s['est_yield_wait_s']:.1f} s)",
        f"Per-quad work time: Q1={s['est_quad_times_s']['Q1']:.1f}s | Q2={s['est_quad_times_s']['Q2']:.1f}s | Q3={s['est_quad_times_s']['Q3']:.1f}s | Q4={s['est_quad_times_s']['Q4']:.1f}s",
    ]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Layer Plot Visualization (Interactive Dark-Engineering HTML + SVG + Matplotlib)
# ---------------------------------------------------------------------------

def parse_layer_selection(spec: str, total_layers: int, split_layers: list[SplitLayerResult]) -> list[int]:
    """Parse --plot-layer argument: 'N', '0,1,12', '10-15', or 'auto'."""
    if total_layers == 0:
        return []
    raw = spec.strip().lower()
    if raw == "auto":
        # Pick up to 6 most interesting layers: layer 0, layer 1 (even/odd stagger),
        # plus layers with most bridges, internal bridges, overhangs, and seam cuts.
        picks: list[int] = [0]
        if total_layers > 1:
            picks.append(1)
        by_bridge = sorted(
            split_layers,
            key=lambda l: (l.bridges_protected, l.internal_bridges_protected, l.overhangs_protected, l.seam_cuts),
            reverse=True,
        )
        for sl in by_bridge[:4]:
            if sl.layer_idx not in picks:
                picks.append(sl.layer_idx)
        return sorted(picks)

    indices: list[int] = []
    for part in raw.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo_s, hi_s = part.split("-", 1)
            lo = max(0, int(lo_s))
            hi = min(total_layers - 1, int(hi_s))
            indices.extend(range(lo, hi + 1))
        else:
            idx = int(part)
            if idx < 0:
                idx = total_layers + idx
            if 0 <= idx < total_layers:
                indices.append(idx)
    # Deduplicate preserving order
    seen: set[int] = set()
    out: list[int] = []
    for i in indices:
        if i not in seen:
            seen.add(i)
            out.append(i)
    return out


def _serialize_layer_for_plot(sl: SplitLayerResult, prev_sl: Optional[SplitLayerResult]) -> dict[str, Any]:
    paths_json = []
    all_x: list[float] = []
    all_y: list[float] = []
    for q in (1, 2, 3, 4):
        for p in sl.quad_paths[q]:
            pts = [[round(p.segments[0].x0, 3), round(p.segments[0].y0, 3)]]
            all_x.append(p.segments[0].x0)
            all_y.append(p.segments[0].y0)
            for seg in p.segments:
                pts.append([round(seg.x1, 3), round(seg.y1, 3)])
                all_x.append(seg.x1)
                all_y.append(seg.y1)
            paths_json.append(
                {
                    "q": q,
                    "type": p.feature_type,
                    "protected": p.is_protected,
                    "reason": p.protection_reason,
                    "yield_neighbors": p.yield_neighbors,
                    "yield_reason": p.yield_reason,
                    "intrusion_mm": round(p.max_intrusion_mm, 3),
                    "start_cut": p.start_is_cut,
                    "end_cut": p.end_is_cut,
                    "e_mm": round(p.total_e, 4),
                    "len_mm": round(p.total_length, 3),
                    "pts": pts,
                }
            )

    bbox = [min(all_x), min(all_y), max(all_x), max(all_y)] if all_x else [0.0, 0.0, 256.0, 256.0]
    return {
        "layer": sl.layer_idx,
        "z": round(sl.z, 3),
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
        "cut_points": [[round(x, 3), round(y, 3), ax] for x, y, ax in sl.cut_points],
        "bbox": [round(v, 3) for v in bbox],
        "paths": paths_json,
    }


def write_html_layer_plot(
    job: SplitJobResult,
    layer_indices: list[int],
    out_path: Path,
    source_name: str = "input.gcode",
) -> Path:
    """Write a self-contained Minimal Dark Engineering interactive HTML layer inspector."""
    cfg = job.config
    payload_layers = []
    for idx in layer_indices:
        sl = job.layers[idx]
        prev_sl = job.layers[idx - 1] if idx > 0 else None
        payload_layers.append(_serialize_layer_for_plot(sl, prev_sl))

    payload = {
        "source": source_name,
        "cx": cfg.cx,
        "cy": cfg.cy,
        "delta_mm": cfg.delta_mm,
        "overlap_mm": cfg.overlap_mm,
        "flow_fade": cfg.flow_fade,
        "max_reach_mm": cfg.max_reach_mm,
        "colors": QUAD_COLORS,
        "stats": job.stats,
        "layers": payload_layers,
    }
    data_json = json.dumps(payload, separators=(",", ":"))

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Quadrinator Layer Inspector — {source_name}</title>
<style>
  :root {{
    --bg: #121212;
    --panel: #1a1a1a;
    --header: #222222;
    --border: #333333;
    --text: #e4e4e4;
    --muted: #9a9a9a;
    --accent: #f26c1d;
    --q1: #f26c1d;
    --q2: #2ec4b6;
    --q3: #e6b800;
    --q4: #a78bfa;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
    font-size: 12.5px;
    display: flex;
    flex-direction: column;
    height: 100vh;
    overflow: hidden;
  }}
  header {{
    background: var(--header);
    border-bottom: 1px solid var(--border);
    padding: 7px 12px;
    display: flex;
    align-items: center;
    gap: 14px;
    flex-wrap: wrap;
  }}
  .brand {{
    font-weight: 600;
    letter-spacing: 0.3px;
    color: var(--text);
    border-left: 3px solid var(--accent);
    padding-left: 8px;
  }}
  .mono {{ font-family: Consolas, "Courier New", monospace; }}
  .controls {{
    display: flex;
    align-items: center;
    gap: 8px;
    flex-wrap: wrap;
  }}
  select, button {{
    background: var(--panel);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 2px;
    padding: 4px 8px;
    font-size: 12px;
    cursor: pointer;
  }}
  select:focus, button:focus {{ outline: none; border-color: var(--accent); }}
  button.primary {{
    background: #d95a11;
    border-color: var(--accent);
    color: #fff;
    font-weight: 600;
  }}
  button:hover {{ border-color: var(--accent); }}
  label.chk {{
    display: inline-flex;
    align-items: center;
    gap: 4px;
    color: var(--muted);
    cursor: pointer;
    user-select: none;
  }}
  label.chk input {{ accent-color: var(--accent); margin: 0; }}
  main {{
    flex: 1;
    display: grid;
    grid-template-columns: 1fr 290px;
    min-height: 0;
  }}
  #canvas-wrap {{
    position: relative;
    background: var(--bg);
    overflow: hidden;
  }}
  canvas {{
    display: block;
    width: 100%;
    height: 100%;
    cursor: grab;
  }}
  canvas:active {{ cursor: grabbing; }}
  aside {{
    background: var(--panel);
    border-left: 1px solid var(--border);
    padding: 10px 12px;
    overflow-y: auto;
    display: flex;
    flex-direction: column;
    gap: 10px;
  }}
  .section {{
    border: 1px solid var(--border);
    border-radius: 2px;
    background: #161616;
  }}
  .section-hdr {{
    background: var(--header);
    border-bottom: 1px solid var(--border);
    padding: 5px 8px;
    font-weight: 600;
    font-size: 11.5px;
    text-transform: uppercase;
    letter-spacing: 0.4px;
    color: var(--muted);
  }}
  .section-body {{ padding: 7px 8px; }}
  .kv {{
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 3px 8px;
    line-height: 1.45;
  }}
  .kv .k {{ color: var(--muted); }}
  .kv .v {{ font-family: Consolas, monospace; text-align: right; }}
  .legend-row {{
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 2px 0;
  }}
  .swatch {{
    display: inline-block;
    width: 12px;
    height: 3px;
    margin-right: 6px;
    vertical-align: middle;
  }}
  .badge {{
    display: inline-block;
    padding: 1px 5px;
    border-radius: 2px;
    font-family: Consolas, monospace;
    font-size: 11px;
    border: 1px solid var(--border);
  }}
  .badge.ok {{ border-color: #2ec4b6; color: #2ec4b6; }}
  .badge.warn {{ border-color: var(--accent); color: var(--accent); }}
  #hover-bar {{
    background: var(--header);
    border-top: 1px solid var(--border);
    padding: 5px 12px;
    font-family: Consolas, monospace;
    font-size: 11.5px;
    color: var(--muted);
    display: flex;
    justify-content: space-between;
    gap: 12px;
  }}
</style>
</head>
<body>
<header>
  <div class="brand">QUADRINATOR LAYER INSPECTOR</div>
  <div class="controls">
    <span style="color:var(--muted)">Layer:</span>
    <select id="layerSel"></select>
    <button id="btnPrev" title="Previous plotted layer">&lt;</button>
    <button id="btnNext" title="Next plotted layer">&gt;</button>
    <button id="btnFit">Fit Part</button>
    <button id="btnSeam" class="primary">Zoom Seam</button>
    <label class="chk"><input type="checkbox" id="chkBridges" checked />Emphasize Bridges</label>
    <label class="chk"><input type="checkbox" id="chkCuts" checked />Seam Cuts</label>
    <label class="chk"><input type="checkbox" id="chkTravels" />Travels</label>
    <label class="chk"><input type="checkbox" id="chkPrevSeam" checked />Prev Stagger</label>
    <label class="chk"><input type="checkbox" id="chkReach" checked />±Reach Corridor</label>
  </div>
</header>
<main>
  <div id="canvas-wrap"><canvas id="cv"></canvas></div>
  <aside>
    <div class="section">
      <div class="section-hdr">Quadrant Legend</div>
      <div class="section-body">
        <div class="legend-row"><span><span class="swatch" style="background:var(--q1)"></span>Q1 (+X, +Y NE)</span><span class="mono" id="cntQ1">0</span></div>
        <div class="legend-row"><span><span class="swatch" style="background:var(--q2)"></span>Q2 (-X, +Y NW)</span><span class="mono" id="cntQ2">0</span></div>
        <div class="legend-row"><span><span class="swatch" style="background:var(--q3)"></span>Q3 (-X, -Y SW)</span><span class="mono" id="cntQ3">0</span></div>
        <div class="legend-row"><span><span class="swatch" style="background:var(--q4)"></span>Q4 (+X, -Y SE)</span><span class="mono" id="cntQ4">0</span></div>
        <div style="margin-top:6px;padding-top:5px;border-top:1px solid var(--border);color:var(--muted);font-size:11.5px;">
          <div><span class="swatch" style="background:#ffffff;height:4px"></span>Thick halo = Intact Bridge / Protected</div>
          <div><span class="swatch" style="background:var(--accent);height:2px"></span>Dashed = Active staggered split</div>
          <div><span class="swatch" style="background:#555555;height:1px"></span>Dotted = Nominal (cx, cy) &amp; prev split</div>
        </div>
      </div>
    </div>
    <div class="section">
      <div class="section-hdr">Active Layer Metrics</div>
      <div class="section-body kv" id="layerMetrics"></div>
    </div>
    <div class="section">
      <div class="section-hdr">Job Summary</div>
      <div class="section-body kv" id="jobMetrics"></div>
    </div>
    <div class="section">
      <div class="section-hdr">Hovered Path</div>
      <div class="section-body kv" id="hoverMetrics">
        <span class="k">Status</span><span class="v">Move cursor over path</span>
      </div>
    </div>
  </aside>
</main>
<div id="hover-bar">
  <span id="cursorCoord">X: —  Y: —  |  u: —  v: —</span>
  <span>Wheel = Zoom · Drag = Pan · Click Seam button to inspect brick-wall lap</span>
</div>

<script>
const DATA = {data_json};
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const sel = document.getElementById('layerSel');

let curIdx = 0;
let cam = {{ x: DATA.cx, y: DATA.cy, scale: 6.0 }};
let dragging = false, lastMouse = null;
let hoveredPath = null;

DATA.layers.forEach((l, i) => {{
  const opt = document.createElement('option');
  opt.value = i;
  opt.textContent = `L${{l.layer}} (Z=${{l.z.toFixed(2)}}mm, Δ=${{l.dx_stagger >= 0 ? '+' : ''}}${{l.dx_stagger.toFixed(2)}}, B=${{l.bridges_protected}}+${{l.internal_bridges_protected}})`;
  sel.appendChild(opt);
}});

function resize() {{
  const r = cv.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  cv.width = Math.max(1, Math.floor(r.width * dpr));
  cv.height = Math.max(1, Math.floor(r.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}}

function w2s(wx, wy) {{
  const w = cv.clientWidth, h = cv.clientHeight;
  return [w * 0.5 + (wx - cam.x) * cam.scale, h * 0.5 - (wy - cam.y) * cam.scale];
}}
function s2w(sx, sy) {{
  const w = cv.clientWidth, h = cv.clientHeight;
  return [cam.x + (sx - w * 0.5) / cam.scale, cam.y - (sy - h * 0.5) / cam.scale];
}}

function fitLayer() {{
  const l = DATA.layers[curIdx];
  const [x0, y0, x1, y1] = l.bbox;
  const pad = Math.max(6, (x1 - x0) * 0.12, (y1 - y0) * 0.12);
  const bw = Math.max(10, (x1 - x0) + 2 * pad);
  const bh = Math.max(10, (y1 - y0) + 2 * pad);
  cam.x = 0.5 * (x0 + x1);
  cam.y = 0.5 * (y0 + y1);
  cam.scale = Math.min(cv.clientWidth / bw, cv.clientHeight / bh);
  draw();
}}

function zoomSeam() {{
  const span = Math.max(16, DATA.delta_mm * 8, DATA.max_reach_mm * 3.5);
  cam.x = DATA.cx;
  cam.y = DATA.cy;
  cam.scale = Math.min(cv.clientWidth / span, cv.clientHeight / span);
  draw();
}}

function renderSidebar() {{
  const l = DATA.layers[curIdx];
  const qCounts = {{1:0, 2:0, 3:0, 4:0}};
  l.paths.forEach(p => qCounts[p.q]++);
  [1,2,3,4].forEach(q => document.getElementById('cntQ'+q).textContent = `${{qCounts[q]}} paths`);

  document.getElementById('layerMetrics').innerHTML = `
    <span class="k">Layer / Z</span><span class="v">L${{l.layer}} / ${{l.z.toFixed(2)}} mm</span>
    <span class="k">X / Y Split</span><span class="v">${{l.x_split.toFixed(2)}} / ${{l.y_split.toFixed(2)}}</span>
    <span class="k">Stagger Δ</span><span class="v">${{l.dx_stagger >= 0 ? '+' : ''}}${{l.dx_stagger.toFixed(2)}} mm</span>
    <span class="k">Seam Cuts</span><span class="v">${{l.seam_cuts}}</span>
    <span class="k">Bridges Intact</span><span class="v">${{l.bridges_protected}}</span>
    <span class="k">Int. Bridges Intact</span><span class="v">${{l.internal_bridges_protected}}</span>
    <span class="k">Overhangs Intact</span><span class="v">${{l.overhangs_protected}}</span>
  `;

  const st = DATA.stats;
  const reachCls = st.reach_violation_count === 0 ? 'ok' : 'warn';
  const reachTxt = st.reach_violation_count === 0 ? 'PASS' : `WARN (${{st.reach_violation_count}})`;
  document.getElementById('jobMetrics').innerHTML = `
    <span class="k">Total Layers</span><span class="v">${{st.layer_count}}</span>
    <span class="k">Overlap / Fade</span><span class="v">${{DATA.overlap_mm.toFixed(2)}}mm / ${{DATA.flow_fade ? 'ON' : 'OFF'}}</span>
    <span class="k">E Delta</span><span class="v">${{st.e_delta_pct >= 0 ? '+' : ''}}${{st.e_delta_pct.toFixed(2)}}%</span>
    <span class="k">Est. Parallel</span><span class="v">${{st.est_quad_parallel_s.toFixed(1)}} s (${{st.est_parallel_speedup_x.toFixed(2)}}x)</span>
    <span class="k">Est. P1S Sim</span><span class="v">${{st.est_single_nozzle_sim_s.toFixed(1)}} s</span>
    <span class="k">Reach ≤${{DATA.max_reach_mm}}mm</span><span class="v"><span class="badge ${{reachCls}}">${{reachTxt}}</span></span>
  `;
}}

function draw() {{
  const w = cv.clientWidth, h = cv.clientHeight;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#121212';
  ctx.fillRect(0, 0, w, h);

  const l = DATA.layers[curIdx];
  const [vx0, vy1] = s2w(0, 0);
  const [vx1, vy0] = s2w(w, h);

  // Subtle 5mm / 10mm grid
  const step = cam.scale > 14 ? 1 : (cam.scale > 5 ? 5 : 10);
  ctx.strokeStyle = '#1b1b1b';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let gx = Math.floor(vx0 / step) * step; gx <= vx1; gx += step) {{
    const [sx] = w2s(gx, 0);
    ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
  }}
  for (let gy = Math.floor(vy0 / step) * step; gy <= vy1; gy += step) {{
    const [, sy] = w2s(0, gy);
    ctx.moveTo(0, sy); ctx.lineTo(w, sy);
  }}
  ctx.stroke();

  // ±Max Reach Corridor around nominal center
  if (document.getElementById('chkReach').checked) {{
    const r = DATA.max_reach_mm;
    const [rx0, ry1] = w2s(DATA.cx - r, DATA.cy + r);
    const [rx1, ry0] = w2s(DATA.cx + r, DATA.cy - r);
    ctx.fillStyle = 'rgba(242, 108, 29, 0.04)';
    ctx.fillRect(rx0, 0, rx1 - rx0, h);
    ctx.fillRect(0, ry1, w, ry0 - ry1);
    ctx.strokeStyle = 'rgba(242, 108, 29, 0.25)';
    ctx.setLineDash([2, 4]);
    ctx.beginPath();
    ctx.moveTo(rx0, 0); ctx.lineTo(rx0, h);
    ctx.moveTo(rx1, 0); ctx.lineTo(rx1, h);
    ctx.moveTo(0, ry0); ctx.lineTo(w, ry0);
    ctx.moveTo(0, ry1); ctx.lineTo(w, ry1);
    ctx.stroke();
    ctx.setLineDash([]);
  }}

  // Nominal bed center lines x=cx, y=cy
  const [ncx, ncy] = w2s(DATA.cx, DATA.cy);
  ctx.strokeStyle = '#4a4a4a';
  ctx.lineWidth = 1;
  ctx.setLineDash([2, 4]);
  ctx.beginPath();
  ctx.moveTo(ncx, 0); ctx.lineTo(ncx, h);
  ctx.moveTo(0, ncy); ctx.lineTo(w, ncy);
  ctx.stroke();
  ctx.setLineDash([]);

  // Previous layer stagger split lines (ghost)
  if (document.getElementById('chkPrevSeam').checked && l.prev_x_split !== null) {{
    const [px, py] = w2s(l.prev_x_split, l.prev_y_split);
    ctx.strokeStyle = 'rgba(180, 180, 180, 0.28)';
    ctx.lineWidth = 1;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(px, 0); ctx.lineTo(px, h);
    ctx.moveTo(0, py); ctx.lineTo(w, py);
    ctx.stroke();
    ctx.setLineDash([]);
  }}

  // Active staggered split lines
  const [asx, asy] = w2s(l.x_split, l.y_split);
  ctx.strokeStyle = '#f26c1d';
  ctx.lineWidth = 1.4;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  ctx.moveTo(asx, 0); ctx.lineTo(asx, h);
  ctx.moveTo(0, asy); ctx.lineTo(w, asy);
  ctx.stroke();
  ctx.setLineDash([]);

  // Optional intra-quadrant travel lines
  if (document.getElementById('chkTravels').checked) {{
    const lastByQ = {{}};
    ctx.lineWidth = 0.8;
    ctx.setLineDash([2, 3]);
    ctx.strokeStyle = 'rgba(200,200,200,0.22)';
    ctx.beginPath();
    for (const p of l.paths) {{
      if (lastByQ[p.q]) {{
        const [x0, y0] = w2s(lastByQ[p.q][0], lastByQ[p.q][1]);
        const [x1, y1] = w2s(p.pts[0][0], p.pts[0][1]);
        ctx.moveTo(x0, y0); ctx.lineTo(x1, y1);
      }}
      lastByQ[p.q] = p.pts[p.pts.length - 1];
    }}
    ctx.stroke();
    ctx.setLineDash([]);
  }}

  const emphBridges = document.getElementById('chkBridges').checked;
  const baseLW = Math.max(1.1, Math.min(4.5, cam.scale * 0.28));

  // Pass 1: Normal extrusions
  for (const p of l.paths) {{
    if (p.protected && emphBridges) continue;
    ctx.strokeStyle = DATA.colors[p.q];
    ctx.globalAlpha = (p === hoveredPath) ? 1.0 : 0.84;
    ctx.lineWidth = (p === hoveredPath) ? baseLW * 2.0 : baseLW;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    p.pts.forEach((pt, idx) => {{
      const [sx, sy] = w2s(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    }});
    ctx.stroke();
  }}
  ctx.globalAlpha = 1.0;

  // Pass 2: Protected intact bridges / internal bridges / overhangs with white halo + anchor dots
  if (emphBridges) {{
    for (const p of l.paths) {{
      if (!p.protected) continue;
      // Halo
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.72)';
      ctx.lineWidth = baseLW * 2.5;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.beginPath();
      p.pts.forEach((pt, idx) => {{
        const [sx, sy] = w2s(pt[0], pt[1]);
        if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }});
      ctx.stroke();

      // Core owner quadrant color
      ctx.strokeStyle = DATA.colors[p.q];
      ctx.lineWidth = baseLW * 1.4;
      ctx.stroke();

      // Anchor endpoint markers
      const p0 = p.pts[0], p1 = p.pts[p.pts.length - 1];
      for (const ep of [p0, p1]) {{
        const [ex, ey] = w2s(ep[0], ep[1]);
        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(ex, ey, Math.max(2.2, baseLW * 0.8), 0, Math.PI * 2);
        ctx.fill();
      }}
    }}
  }}

  // Seam cut ticks
  if (document.getElementById('chkCuts').checked) {{
    ctx.fillStyle = '#ffffff';
    ctx.strokeStyle = '#121212';
    ctx.lineWidth = 1;
    for (const [cxp, cyp] of l.cut_points) {{
      const [sx, sy] = w2s(cxp, cyp);
      ctx.beginPath();
      ctx.arc(sx, sy, 2.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }}
  }}

  // Labels on active split axes
  ctx.fillStyle = '#f26c1d';
  ctx.font = '11px Consolas, monospace';
  ctx.fillText(`X_SPLIT=${{l.x_split.toFixed(2)}} (Δ${{l.dx_stagger>=0?'+':''}}${{l.dx_stagger.toFixed(2)}})`, asx + 6, 16);
  ctx.fillText(`Y_SPLIT=${{l.y_split.toFixed(2)}} (Δ${{l.dy_stagger>=0?'+':''}}${{l.dy_stagger.toFixed(2)}})`, 8, asy - 6);
}}

function pointSegDist(px, py, x0, y0, x1, y1) {{
  const dx = x1 - x0, dy = y1 - y0;
  const l2 = dx * dx + dy * dy;
  if (l2 < 1e-12) return Math.hypot(px - x0, py - y0);
  const t = Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / l2));
  return Math.hypot(px - (x0 + t * dx), py - (y0 + t * dy));
}}

function findHovered(wx, wy) {{
  const l = DATA.layers[curIdx];
  let best = null, bestD = 8.0 / cam.scale;
  for (const p of l.paths) {{
    for (let i = 0; i < p.pts.length - 1; i++) {{
      const d = pointSegDist(wx, wy, p.pts[i][0], p.pts[i][1], p.pts[i+1][0], p.pts[i+1][1]);
      if (d < bestD) {{ bestD = d; best = p; }}
    }}
  }}
  return best;
}}

cv.addEventListener('wheel', e => {{
  e.preventDefault();
  const r = cv.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  const [wx, wy] = s2w(mx, my);
  const factor = e.deltaY < 0 ? 1.18 : 1 / 1.18;
  cam.scale = Math.max(0.5, Math.min(180, cam.scale * factor));
  const [nx, ny] = s2w(mx, my);
  cam.x += wx - nx;
  cam.y += wy - ny;
  draw();
}}, {{ passive: false }});

cv.addEventListener('mousedown', e => {{ dragging = true; lastMouse = [e.clientX, e.clientY]; }});
window.addEventListener('mouseup', () => {{ dragging = false; }});
window.addEventListener('mousemove', e => {{
  const r = cv.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  if (dragging && lastMouse) {{
    cam.x -= (e.clientX - lastMouse[0]) / cam.scale;
    cam.y += (e.clientY - lastMouse[1]) / cam.scale;
    lastMouse = [e.clientX, e.clientY];
    draw();
    return;
  }}
  if (mx >= 0 && my >= 0 && mx <= r.width && my <= r.height) {{
    const [wx, wy] = s2w(mx, my);
    document.getElementById('cursorCoord').textContent =
      `X: ${{wx.toFixed(2)}} mm  Y: ${{wy.toFixed(2)}} mm  |  u: ${{(wx - DATA.cx).toFixed(2)}}  v: ${{(wy - DATA.cy).toFixed(2)}}`;
    const hp = findHovered(wx, wy);
    if (hp !== hoveredPath) {{
      hoveredPath = hp;
      const hm = document.getElementById('hoverMetrics');
      if (hp) {{
        const nb = hp.yield_neighbors.length ? hp.yield_neighbors.map(n => 'Q'+n).join(',') : 'None';
        hm.innerHTML = `
          <span class="k">Quadrant</span><span class="v" style="color:${{DATA.colors[hp.q]}}">Q${{hp.q}}</span>
          <span class="k">Feature</span><span class="v">${{hp.type}}</span>
          <span class="k">Protected</span><span class="v">${{hp.protected ? hp.reason : 'No (split)'}}</span>
          <span class="k">Yield</span><span class="v">${{nb}} (${{hp.intrusion_mm.toFixed(2)}}mm)</span>
          <span class="k">Length / E</span><span class="v">${{hp.len_mm.toFixed(2)}}mm / ${{hp.e_mm.toFixed(4)}}</span>
        `;
      }} else {{
        hm.innerHTML = `<span class="k">Status</span><span class="v">Move cursor over path</span>`;
      }}
      draw();
    }}
  }}
}});

sel.addEventListener('change', () => {{ curIdx = parseInt(sel.value, 10); renderSidebar(); draw(); }});
document.getElementById('btnPrev').addEventListener('click', () => {{
  curIdx = (curIdx - 1 + DATA.layers.length) % DATA.layers.length;
  sel.value = curIdx; renderSidebar(); draw();
}});
document.getElementById('btnNext').addEventListener('click', () => {{
  curIdx = (curIdx + 1) % DATA.layers.length;
  sel.value = curIdx; renderSidebar(); draw();
}});
document.getElementById('btnFit').addEventListener('click', fitLayer);
document.getElementById('btnSeam').addEventListener('click', zoomSeam);
['chkBridges','chkCuts','chkTravels','chkPrevSeam','chkReach'].forEach(id =>
  document.getElementById(id).addEventListener('change', draw)
);
window.addEventListener('resize', resize);

renderSidebar();
resize();
fitLayer();
</script>
</body>
</html>
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")
    return out_path


def write_svg_layer_plot(job: SplitJobResult, layer_idx: int, out_path: Path) -> Path:
    """Zero-dependency static SVG layer plot (Minimal Dark Engineering styling)."""
    cfg = job.config
    sl = job.layers[layer_idx]
    prev_sl = job.layers[layer_idx - 1] if layer_idx > 0 else None
    ser = _serialize_layer_for_plot(sl, prev_sl)
    x0, y0, x1, y1 = ser["bbox"]
    pad = max(6.0, (x1 - x0) * 0.14, (y1 - y0) * 0.14)
    min_x, max_x = min(x0, cfg.cx - cfg.max_reach_mm) - pad, max(x1, cfg.cx + cfg.max_reach_mm) + pad
    min_y, max_y = min(y0, cfg.cy - cfg.max_reach_mm) - pad, max(y1, cfg.cy + cfg.max_reach_mm) + pad

    w_px, h_px = 960.0, 720.0
    scale = min((w_px - 60) / max(1.0, max_x - min_x), (h_px - 80) / max(1.0, max_y - min_y))
    cx_w = 0.5 * (min_x + max_x)
    cy_w = 0.5 * (min_y + max_y)

    def sx(wx: float) -> float:
        return w_px * 0.5 + (wx - cx_w) * scale

    def sy(wy: float) -> float:
        return h_px * 0.52 - (wy - cy_w) * scale

    svg: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w_px:.0f}" height="{h_px:.0f}" viewBox="0 0 {w_px:.0f} {h_px:.0f}">',
        f'<rect width="100%" height="100%" fill="#121212"/>',
        f'<rect x="0" y="0" width="{w_px:.0f}" height="38" fill="#222222"/>',
        f'<line x1="0" y1="38" x2="{w_px:.0f}" y2="38" stroke="#333333" stroke-width="1"/>',
        f'<text x="14" y="24" fill="#e4e4e4" font-family="Segoe UI, sans-serif" font-size="13" font-weight="600">'
        f'Quadrinator Layer {sl.layer_idx} (Z={sl.z:.2f} mm) — Split=({sl.x_split:.2f}, {sl.y_split:.2f}) '
        f'| Cuts={sl.seam_cuts} | Bridges={sl.bridges_protected}+{sl.internal_bridges_protected}</text>',
    ]
    # Nominal center lines
    svg.append(f'<line x1="{sx(cfg.cx):.2f}" y1="38" x2="{sx(cfg.cx):.2f}" y2="{h_px:.0f}" stroke="#4a4a4a" stroke-dasharray="2,4" stroke-width="1"/>')
    svg.append(f'<line x1="0" y1="{sy(cfg.cy):.2f}" x2="{w_px:.0f}" y2="{sy(cfg.cy):.2f}" stroke="#4a4a4a" stroke-dasharray="2,4" stroke-width="1"/>')
    # Active staggered split lines
    svg.append(f'<line x1="{sx(sl.x_split):.2f}" y1="38" x2="{sx(sl.x_split):.2f}" y2="{h_px:.0f}" stroke="#f26c1d" stroke-dasharray="6,4" stroke-width="1.4"/>')
    svg.append(f'<line x1="0" y1="{sy(sl.y_split):.2f}" x2="{w_px:.0f}" y2="{sy(sl.y_split):.2f}" stroke="#f26c1d" stroke-dasharray="6,4" stroke-width="1.4"/>')

    # Normal paths
    for p in ser["paths"]:
        if p["protected"]:
            continue
        pts_str = " ".join(f"{sx(pt[0]):.2f},{sy(pt[1]):.2f}" for pt in p["pts"])
        svg.append(
            f'<polyline fill="none" stroke="{QUAD_COLORS[p["q"]]}" stroke-width="1.8" '
            f'stroke-linecap="round" stroke-linejoin="round" opacity="0.88" points="{pts_str}"/>'
        )
    # Protected bridges & overhangs
    for p in ser["paths"]:
        if not p["protected"]:
            continue
        pts_str = " ".join(f"{sx(pt[0]):.2f},{sy(pt[1]):.2f}" for pt in p["pts"])
        svg.append(
            f'<polyline fill="none" stroke="#ffffff" stroke-width="4.2" '
            f'stroke-linecap="round" stroke-linejoin="round" opacity="0.7" points="{pts_str}"/>'
        )
        svg.append(
            f'<polyline fill="none" stroke="{QUAD_COLORS[p["q"]]}" stroke-width="2.4" '
            f'stroke-linecap="round" stroke-linejoin="round" points="{pts_str}"/>'
        )
    # Cut markers
    for cxp, cyp, _ in sl.cut_points:
        svg.append(f'<circle cx="{sx(cxp):.2f}" cy="{sy(cyp):.2f}" r="2.6" fill="#ffffff" stroke="#121212" stroke-width="0.9"/>')

    svg.append("</svg>")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(svg) + "\n", encoding="utf-8")
    return out_path


def write_matplotlib_layer_plot(job: SplitJobResult, layer_indices: list[int], out_path: Path) -> Path:
    """Render static PNG/PDF via matplotlib in Minimal Dark Engineering theme."""
    try:
        import matplotlib  # type: ignore
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt  # type: ignore
        from matplotlib.lines import Line2D  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "matplotlib is not installed in the active Python environment. "
            "Use default HTML output (--plot-out layer.html) or SVG (--plot-out layer.svg)."
        ) from exc

    cfg = job.config
    n = len(layer_indices)
    cols = min(2, n)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(7.5 * cols, 6.2 * rows), facecolor="#121212")
    if n == 1:
        axes_list = [axes]
    else:
        axes_list = list(axes.flat)

    for ax, idx in zip(axes_list, layer_indices):
        sl = job.layers[idx]
        prev_sl = job.layers[idx - 1] if idx > 0 else None
        ax.set_facecolor("#121212")
        ax.tick_params(colors="#9a9a9a", labelsize=8)
        for sp in ax.spines.values():
            sp.set_color("#333333")

        ax.axvline(cfg.cx, color="#4a4a4a", linestyle=":", linewidth=0.9)
        ax.axhline(cfg.cy, color="#4a4a4a", linestyle=":", linewidth=0.9)
        if prev_sl is not None:
            ax.axvline(prev_sl.x_split, color="#777777", linestyle="--", linewidth=0.8, alpha=0.45)
            ax.axhline(prev_sl.y_split, color="#777777", linestyle="--", linewidth=0.8, alpha=0.45)
        ax.axvline(sl.x_split, color="#f26c1d", linestyle="--", linewidth=1.2)
        ax.axhline(sl.y_split, color="#f26c1d", linestyle="--", linewidth=1.2)

        for q in (1, 2, 3, 4):
            col = QUAD_COLORS[q]
            for p in sl.quad_paths[q]:
                xs = [p.segments[0].x0] + [s.x1 for s in p.segments]
                ys = [p.segments[0].y0] + [s.y1 for s in p.segments]
                if p.is_protected:
                    ax.plot(xs, ys, color="#ffffff", linewidth=3.4, alpha=0.65, solid_capstyle="round", zorder=4)
                    ax.plot(xs, ys, color=col, linewidth=1.9, solid_capstyle="round", zorder=5)
                else:
                    ax.plot(xs, ys, color=col, linewidth=1.2, alpha=0.88, solid_capstyle="round", zorder=2)

        if sl.cut_points:
            ax.scatter(
                [c[0] for c in sl.cut_points],
                [c[1] for c in sl.cut_points],
                s=14, c="#ffffff", edgecolors="#121212", linewidths=0.6, zorder=6,
            )

        ax.set_aspect("equal", adjustable="datalim")
        ax.set_title(
            f"Layer {sl.layer_idx} (Z={sl.z:.2f} mm) | Split ({sl.x_split:.2f}, {sl.y_split:.2f}) | "
            f"Cuts={sl.seam_cuts} | Bridges={sl.bridges_protected}+{sl.internal_bridges_protected}",
            color="#e4e4e4", fontsize=9.5, pad=8,
        )
        ax.set_xlabel("X (mm)", color="#9a9a9a", fontsize=8.5)
        ax.set_ylabel("Y (mm)", color="#9a9a9a", fontsize=8.5)

    for ax in axes_list[n:]:
        ax.set_visible(False)

    legend_handles = [
        Line2D([0], [0], color=QUAD_COLORS[q], lw=2.2, label=QUAD_LABELS[q])
        for q in (1, 2, 3, 4)
    ] + [
        Line2D([0], [0], color="#f26c1d", lw=1.2, ls="--", label=f"Active split (±{cfg.delta_mm:.2f}mm)"),
        Line2D([0], [0], color="#ffffff", lw=3.0, label="Intact Bridge / Protected"),
    ]
    fig.legend(
        handles=legend_handles,
        loc="lower center",
        ncol=min(6, len(legend_handles)),
        frameon=True,
        facecolor="#1a1a1a",
        edgecolor="#333333",
        labelcolor="#e4e4e4",
        fontsize=8,
    )
    plt.tight_layout(rect=(0.0, 0.05, 1.0, 1.0))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=160, facecolor="#121212")
    plt.close(fig)
    return out_path


# ---------------------------------------------------------------------------
# High-Level Processing API & CLI
# ---------------------------------------------------------------------------

def _read_gcode_lines(input_path: Path) -> list[str]:
    """Read plain `.gcode` or automatically extract `Metadata/plate_*.gcode` from Bambu `.gcode.3mf`."""
    raw_head = input_path.read_bytes()[:4]
    if raw_head == b"PK\x03\x04" or input_path.suffix.lower() == ".3mf":
        with zipfile.ZipFile(input_path, "r") as zf:
            gcode_entries = sorted(
                n for n in zf.namelist()
                if n.lower().endswith(".gcode")
            )
            if not gcode_entries:
                raise ValueError(
                    f"'{input_path}' is a .3mf archive with no sliced .gcode inside. "
                    "Slice the plate first or export plain .gcode from Bambu Studio / OrcaSlicer."
                )
            text = zf.read(gcode_entries[0]).decode("utf-8", errors="replace")
            return text.splitlines()
    return input_path.read_text(encoding="utf-8", errors="replace").splitlines()


def write_gcode_3mf(source_3mf: Path, gcode_text: str, out_3mf: Path) -> Path:
    """Repack a Bambu Studio `.gcode.3mf` with modified G-code and refreshed MD5 checksum."""
    out_3mf.parent.mkdir(parents=True, exist_ok=True)
    gcode_bytes = gcode_text.encode("utf-8")
    md5_bytes = hashlib.md5(gcode_bytes).hexdigest().upper().encode("ascii")

    with zipfile.ZipFile(source_3mf, "r") as zin, zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        gcode_entries = sorted(n for n in zin.namelist() if n.lower().endswith(".gcode"))
        if not gcode_entries:
            raise ValueError(f"Source 3MF '{source_3mf}' contains no .gcode entry.")
        target_gcode = gcode_entries[0]
        target_md5 = f"{target_gcode}.md5"
        wrote_md5 = False
        for item in zin.infolist():
            if item.filename == target_gcode:
                zout.writestr(item.filename, gcode_bytes)
            elif item.filename == target_md5:
                zout.writestr(item.filename, md5_bytes)
                wrote_md5 = True
            else:
                zout.writestr(item, zin.read(item.filename))
        if not wrote_md5:
            zout.writestr(target_md5, md5_bytes)
    return out_3mf


def process_file(input_path: Path, cfg: SplitterConfig) -> SplitJobResult:
    parsed = parse_gcode_file(_read_gcode_lines(input_path), cfg)
    return split_gcode(parsed, cfg)


def _parse_xy_pair(text: str) -> tuple[float, float]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("Expected X,Y pair (e.g. 128,20)")
    return (float(parts[0]), float(parts[1]))


def _parse_quad_order(text: str) -> tuple[int, ...]:
    vals = [int(p.strip().lstrip("Qq")) for p in text.split(",") if p.strip()]
    if sorted(vals) != [1, 2, 3, 4]:
        raise argparse.ArgumentTypeError("quad-order must be a permutation of 1,2,3,4")
    return tuple(vals)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="quad_splitter.py",
        description="Quadrinator 4-Quadrant ;TYPE:-aware G-code post-processor for OrcaSlicer / Bambu Studio.",
    )
    p.add_argument("input", type=Path, help="Input OrcaSlicer / Bambu Studio .gcode file")

    # Output modes
    mode_grp = p.add_argument_group("Output Modes")
    mode_grp.add_argument(
        "--single-nozzle-sim",
        action="store_true",
        help="Emit ONE printable .gcode executing Q1->Q2->Q3->Q4 per layer (for P1S/H2D tests today).",
    )
    mode_grp.add_argument(
        "--quad-bundle",
        action="store_true",
        help="Emit q1.gcode..q4.gcode + manifest.json + summary.txt with ;SYNC_LAYER & ;QUAD_YIELD.",
    )
    mode_grp.add_argument(
        "-o", "--output",
        type=Path,
        default=None,
        help="Output file path (--single-nozzle-sim) or directory (--quad-bundle). If both modes are set, treated as output directory.",
    )

    # Geometry & Seam Parameters
    geom_grp = p.add_argument_group("Bed & Staggered Seam Parameters")
    geom_grp.add_argument("--cx", type=float, default=128.0, help="Bed center X in mm (default: 128.0 for 256x256 P1S/H2D)")
    geom_grp.add_argument("--cy", type=float, default=128.0, help="Bed center Y in mm (default: 128.0 for 256x256 P1S/H2D)")
    geom_grp.add_argument("--delta-mm", type=float, default=1.5, help="Staggered split plane offset ±delta on even/odd layers (default: 1.5 mm)")
    geom_grp.add_argument(
        "--stagger-pattern",
        choices=("even-odd", "quad-cycle", "ortho-cycle"),
        default="even-odd",
        help="Stagger pattern across layers (default: even-odd; ortho-cycle halves per-layer corner skew)",
    )
    geom_grp.add_argument("--overlap-mm", type=float, default=0.3, help="Total bead overlap across seam cuts (default: 0.3 mm)")
    geom_grp.add_argument("--overlap-flow", type=float, default=1.0, help="Extrusion multiplier in overlap zone when --flow-fade is off (default: 1.0)")
    geom_grp.add_argument("--flow-fade", action="store_true", help="Enable linear scarf flow-fade across seam cut overlap (conserves 100%% filament volume)")
    geom_grp.add_argument("--flow-fade-mm", type=float, default=None, help="Optional explicit fade length in mm (defaults to --overlap-mm)")
    geom_grp.add_argument("--flow-fade-min", type=float, default=0.0, help="Minimum flow factor at cut tip during --flow-fade (default: 0.0)")
    geom_grp.add_argument("--wipe-mm", type=float, default=0.0, help="Optional reverse wipe length along freshly extruded bead at cut ends (default: 0.0)")

    # Bridge & Overhang Protection
    br_grp = p.add_argument_group("Bridge & Overhang Protection")
    br_grp.add_argument(
        "--protect-internal-bridges",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Keep ;TYPE:Internal bridge strands whole over sparse infill (default: ON; use --no-protect-internal-bridges to disable).",
    )
    br_grp.add_argument(
        "--protect-overhangs",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Keep seam-crossing ;TYPE:Overhang wall spans intact (default: ON; use --no-protect-overhangs to disable).",
    )
    br_grp.add_argument(
        "--max-overhang-protect-mm",
        type=float,
        default=35.0,
        help="Max closed-loop overhang perimeter length to keep whole in mm (0 = unlimited; default: 35.0).",
    )
    br_grp.add_argument(
        "--bridge-reach-policy",
        choices=("smart", "keep-whole"),
        default="smart",
        help="How to handle bridges exceeding --max-reach-mm: 'smart' (Tier 0 reach-aware -> Tier 1 Layer L-1 rib anchor -> Tier 2 unbacked policy) or 'keep-whole' (default: smart).",
    )
    br_grp.add_argument(
        "--unbacked-bridge-policy",
        choices=("wave-pier", "midair-stitch", "keep-whole"),
        default="wave-pier",
        help="Tier-2 policy for true mid-air chasms (> 2*max_reach with zero Layer L-1 support): auto sinusoidal 'wave-pier' (default), zero-support 'midair-stitch', or 'keep-whole'.",
    )
    br_grp.add_argument("--wave-amplitude-mm", type=float, default=1.2, help="Sinusoidal wave-support pier lateral amplitude in mm (default: 1.2).")
    br_grp.add_argument("--wave-z-gap-mm", type=float, default=0.20, help="Breakaway vertical Z air gap between wave pier top crest and bridge (default: 0.20 mm).")
    br_grp.add_argument("--midair-overlap-mm", type=float, default=0.60, help="Nose-to-nose overlap for experimental --unbacked-bridge-policy midair-stitch (default: 0.60 mm).")

    # Single-nozzle P1S simulation & Klipper motion options
    sim_grp = p.add_argument_group("Motion, P1S Seam-Cooling Sim & Klipper Options")
    sim_grp.add_argument("--seam-delay-s", type=float, default=0.0, help="Optional cooling dwell (s) between Q1->Q2->Q3->Q4 in --single-nozzle-sim (default: 0.0)")
    sim_grp.add_argument("--delay-park-xy", type=_parse_xy_pair, default=None, help="Optional safe park X,Y during --seam-delay-s (avoids P1S front-left cutter)")
    sim_grp.add_argument("--quad-order", type=_parse_quad_order, default=(1, 2, 3, 4), help="Quadrant execution order per layer (default: 1,2,3,4)")
    sim_grp.add_argument("--retract-mm", type=float, default=None, help="Override auto-detected retraction length (mm)")
    sim_grp.add_argument("--retract-speed", type=float, default=None, help="Override auto-detected retraction speed (mm/s)")
    sim_grp.add_argument("--z-hop-mm", type=float, default=None, help="Override auto-detected Z-hop height (mm)")
    sim_grp.add_argument("--travel-speed", type=float, default=None, help="Override auto-detected XY travel speed (mm/s)")
    sim_grp.add_argument("--e-mode", choices=("auto", "relative", "absolute"), default="auto", help="Output extrusion mode (default: auto matches input M83/M82)")
    sim_grp.add_argument("--center-origin", action="store_true", help="Shift --quad-bundle coordinates so bed center (cx, cy) becomes (0, 0)")
    sim_grp.add_argument("--klipper-sync-macro", type=str, default=None, help="Optional Klipper macro emitted at each ;SYNC_LAYER (e.g. QUAD_SYNC_LAYER)")
    sim_grp.add_argument("--max-reach-mm", type=float, default=10.0, help="Quadrinator Rev 4.0 hardware seam crossover budget past cx/cy in mm (default: 10.0)")
    sim_grp.add_argument("--est-accel", type=float, default=20000.0, help="Reference XY accel (mm/s^2) for parallel time estimate (system.yaml default: 20000)")

    # 3D CAD Zero-Ooze Collision Avoidance
    cad_grp = p.add_argument_group("3D CAD Zero-Ooze Collision Avoidance")
    cad_grp.add_argument(
        "--avoid-collisions",
        action="store_true",
        help="Run 4-tier zero-ooze 3D CAD collision avoidance scheduler (out-of-phase ordering, dogleg travels, travel pacing, continuous feed modulation, off-part safe-park retreats).",
    )
    cad_grp.add_argument("--toolhead-stl", type=Path, default=None, help="Optional custom nozzle/toolhead CAD (.stl/.obj) for --avoid-collisions (defaults to Rev 4.0 B-Rep CAD if exported, else Ref_CHC_XL).")
    cad_grp.add_argument("--tilt-deg", type=float, default=30.0, help="Toolhead outward tilt angle in degrees for --avoid-collisions (default: 30.0 for Rev 4.0).")
    cad_grp.add_argument("--toolhead-rot-z", type=float, default=0.0, help="Pre-tilt Z clocking angle in degrees (e.g. 45.0 for Rev-3.0 clocked CHC XL).")
    cad_grp.add_argument("--cad-margin-mm", type=float, default=1.0, help="3D CAD head-to-head safety clearance margin in mm (default: 1.0).")
    cad_grp.add_argument("--smart-crossover", action="store_true", help="Use adaptive per-layer split + keep short seam-crossers whole within --max-reach-mm to cut seam fragmentation.")
    cad_grp.add_argument("--auto-place", action="store_true", help="Auto-optimize rigid bed placement (shift XY + rotation) for balanced 4-quadrant throughput.")
    cad_grp.add_argument("--async-layers", action="store_true", help="Enable +/-1-layer independent Corner-Z async pipelining in --avoid-collisions.")
    cad_grp.add_argument(
        "--hardware-profile",
        choices=("slicer", "24v_30k", "48v_45k", "48v_60k"),
        default="slicer",
        help="Kinematics profile for --avoid-collisions timing & full-print simulation (default: slicer).",
    )

    # Visual Plotting
    vis_grp = p.add_argument_group("Visual Layer Plot")
    vis_grp.add_argument(
        "--plot-layer",
        type=str,
        default=None,
        help="Layer(s) to visualize: single int 'N', list '0,1,12', range '10-15', or 'auto'.",
    )
    vis_grp.add_argument(
        "--plot-neighbors",
        action="store_true",
        help="When plotting a single layer N, also include N-1 and N+1 to inspect even/odd brick-wall stagger.",
    )
    vis_grp.add_argument(
        "--plot-out",
        type=Path,
        default=None,
        help="Output plot path (.html interactive default, .svg zero-dep vector, or .png/.pdf via matplotlib).",
    )
    return p


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if not args.input.exists():
        print(f"ERROR: Input G-code file not found: {args.input}", file=sys.stderr)
        return 2

    if not (args.single_nozzle_sim or args.quad_bundle or args.plot_layer is not None):
        # Sensible default: run single-nozzle-sim if user passes only an input file
        args.single_nozzle_sim = True

    cfg = SplitterConfig(
        cx=args.cx,
        cy=args.cy,
        delta_mm=args.delta_mm,
        stagger_pattern=args.stagger_pattern,
        overlap_mm=args.overlap_mm,
        overlap_flow=args.overlap_flow,
        flow_fade=args.flow_fade,
        flow_fade_mm=args.flow_fade_mm,
        flow_fade_min=args.flow_fade_min,
        wipe_mm=args.wipe_mm,
        protect_internal_bridges=args.protect_internal_bridges,
        protect_overhangs=args.protect_overhangs,
        max_overhang_protect_mm=args.max_overhang_protect_mm,
        bridge_reach_policy=args.bridge_reach_policy,
        unbacked_bridge_policy=args.unbacked_bridge_policy,
        wave_amplitude_mm=args.wave_amplitude_mm,
        wave_z_gap_mm=args.wave_z_gap_mm,
        midair_overlap_mm=args.midair_overlap_mm,
        seam_delay_s=args.seam_delay_s,
        delay_park_xy=args.delay_park_xy,
        quad_order=args.quad_order,
        retract_mm=args.retract_mm,
        retract_speed_mm_s=args.retract_speed,
        z_hop_mm=args.z_hop_mm,
        travel_speed_mm_s=args.travel_speed,
        e_mode=args.e_mode,
        center_origin=args.center_origin,
        klipper_sync_macro=args.klipper_sync_macro,
        max_reach_mm=args.max_reach_mm,
        smart_crossover=args.smart_crossover,
        auto_place=args.auto_place,
        est_accel_mm_s2=args.est_accel,
    )

    job = process_file(args.input, cfg)

    sched = None
    if args.avoid_collisions:
        import collision_scheduler as cs
        import toolhead_cad as tc

        design_tilt = 0.0
        if args.toolhead_stl and args.toolhead_stl.exists():
            mesh = tc.load_cad_bytes(args.toolhead_stl.read_bytes(), args.toolhead_stl.name)
        else:
            rev4 = tc.load_actual_rev4_toolhead()
            if rev4 is not None and abs(args.tilt_deg - rev4[2]) <= 0.25 and abs(args.toolhead_rot_z) <= 0.25:
                mesh, _, design_tilt = rev4
            else:
                mesh = tc.generate_builtin_chc_xl_mesh()
        col = tc.ToolheadCollider(
            mesh,
            tc.ToolheadConfig(
                tilt_deg=args.tilt_deg,
                design_tilt_deg=design_tilt,
                pre_rot_deg=(0.0, 0.0, args.toolhead_rot_z),
                safety_margin_mm=args.cad_margin_mm,
            ),
        )
        sc_cfg = cs.preset_scheduler_config(args.hardware_profile, async_z_pipeline=args.async_layers)
        sched = cs.schedule_job(job, col, sc_cfg)
        cs.apply_schedule_to_job(job, sched)
        ca = job.stats["collision_avoidance"]
        print(
            f"[3D CAD Collision Avoidance] Verdict={ca['verdict']} | Crashes={ca['scheduled_crashes']} | "
            f"MinClr={ca['min_scheduled_clearance_mm']}mm | Zero-Stop={ca['zero_stop_pct']}% | "
            f"OozeStops=0 | ParkWaits={ca['retract_park_waits']} ({ca['park_wait_time_s']}s) | "
            f"Parallel={ca['scheduled_parallel_s']}s ({ca['scheduled_speedup_x']}x)"
        )

    print(format_summary_text(job), end="")

    stem = args.input.stem
    parent = args.input.parent

    if args.single_nozzle_sim:
        is_src_3mf = args.input.suffix.lower() == ".3mf" or args.input.read_bytes()[:4] == b"PK\x03\x04"
        if args.output is not None and not args.quad_bundle:
            sim_path = args.output
        elif args.output is not None and args.quad_bundle:
            ext = ".gcode.3mf" if is_src_3mf else ".gcode"
            base = stem[:-6] if stem.lower().endswith(".gcode") else stem
            sim_path = args.output / f"{base}_quad_sim{ext}"
        else:
            ext = ".gcode.3mf" if is_src_3mf else ".gcode"
            base = stem[:-6] if stem.lower().endswith(".gcode") else stem
            sim_path = parent / f"{base}_quad_sim{ext}"

        sim_gcode = generate_single_nozzle_sim(job)
        if sim_path.suffix.lower() == ".3mf" and is_src_3mf:
            write_gcode_3mf(args.input, sim_gcode, sim_path)
            # Also save companion plain .gcode next to the .3mf for easy text inspection
            plain_path = sim_path.with_suffix("") if sim_path.name.lower().endswith(".gcode.3mf") else sim_path.with_suffix(".gcode")
            plain_path.write_text(sim_gcode, encoding="utf-8")
            print(f"Wrote single-nozzle P1S/H2D sim 3MF + G-code: {sim_path} (and {plain_path.name})")
        else:
            sim_path.parent.mkdir(parents=True, exist_ok=True)
            sim_path.write_text(sim_gcode, encoding="utf-8")
            print(f"Wrote single-nozzle P1S/H2D sim G-code: {sim_path}")

    if args.quad_bundle:
        bundle_dir = args.output if args.output is not None else (parent / f"{stem}_quad_bundle")
        written = generate_quad_bundle(job, bundle_dir, schedule=sched)
        print(f"Wrote 4-quadrant Klipper bundle: {bundle_dir} ({', '.join(p.name for p in written.values())})")

    if args.plot_layer is not None:
        layer_idxs = parse_layer_selection(args.plot_layer, len(job.layers), job.layers)
        if args.plot_neighbors and len(layer_idxs) == 1:
            n0 = layer_idxs[0]
            expanded = [i for i in (n0 - 1, n0, n0 + 1) if 0 <= i < len(job.layers)]
            layer_idxs = expanded
        if not layer_idxs:
            print(f"WARNING: No valid layers matched --plot-layer '{args.plot_layer}' (file has {len(job.layers)} layers).", file=sys.stderr)
        else:
            if args.plot_out is not None:
                plot_path = args.plot_out
            else:
                tag = args.plot_layer.replace(",", "_").replace("-", "to")
                plot_path = parent / f"{stem}_layer_{tag}.html"

            ext = plot_path.suffix.lower()
            if ext in (".png", ".pdf", ".jpg", ".jpeg"):
                write_matplotlib_layer_plot(job, layer_idxs, plot_path)
            elif ext == ".svg":
                write_svg_layer_plot(job, layer_idxs[0], plot_path)
            else:
                write_html_layer_plot(job, layer_idxs, plot_path, source_name=args.input.name)
            print(f"Wrote layer plot (layers {layer_idxs}): {plot_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
