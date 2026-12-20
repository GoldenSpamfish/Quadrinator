#!/usr/bin/env python3
"""Quadrinator-Orca C++ Tier-2 Slicer Bridge (Windows -> WSL2 native libslic3r).

Wraps our compiled Tier-2 Quadrinator-Orca binary inside WSL2 (`Ubuntu-24.04`) so
raw CAD files (`.stl`, `.obj`, `.step`, or un-sliced `.3mf`) can be sliced natively
using Clipper2 2D polygon-level 4-quadrant decomposition (`interlock_islands` or
`split_fill_interlock`), emitting native `;QUAD_SPLIT` and `;QUAD_OWNER Q1..Q4` G-code
directly into `quad_splitter.py`, `collision_scheduler.py`, and `quad_viz.py`.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional

WSL_DISTROS = ("Ubuntu-24.04", "Ubuntu")
WSL_DISTRO = "Ubuntu-24.04"
WIN_ORCA_BIN_CANDIDATES = (
    Path(r"C:\Engineering\quadrinator-orca\build\src\Release\orca-slicer.exe"),
    Path(r"C:\Engineering\quadrinator-orca\build\package\orca-slicer.exe"),
    Path(os.environ.get("LOCALAPPDATA", "")) / "QuadrinatorOrca" / "orca-slicer.exe",
)
ORCA_BIN_CANDIDATES = (
    "$HOME/quadrinator-orca/build/src/Release/orca-slicer",
    "$HOME/quadrinator-orca/build/src/orca-slicer",
    "$HOME/quadrinator-orca/build/package/bin/orca-slicer",
)
ORCA_DATA_DIR_DEFAULT = "$HOME/quadrinator-orca/resources"

_CACHED_BIN: Optional[str] = None
_CACHED_IS_NATIVE_WIN: bool = False
_CACHED_WSL_DISTRO: str = "Ubuntu-24.04"
_CHECKED_BIN: bool = False


@dataclass
class OrcaSliceOptions:
    seam_mode: str = "interlock_islands"       # "interlock_islands" | "split_fill_interlock"
    scale_mode: str = "auto"                   # "auto" | "small_speed" | "balanced" | "large_deterministic"
    cx: float = 128.0
    cy: float = 128.0
    delta_mm: float = 1.5
    stagger_pattern: str = "ortho-cycle"       # "ortho-cycle" | "even-odd" | "quad-cycle"
    max_reach_mm: float = 10.0
    overlap_mm: float = 0.30
    infill_seam_keepout_mm: float = 0.0
    preset: str = "speedboat"                  # "speedboat" | "standard"
    layer_height_mm: Optional[float] = None
    wall_loops: Optional[int] = None
    infill_pct: Optional[int] = None
    infill_pattern: str = "grid"
    enable_support: bool = False
    scale: float = 1.0
    rotate_z_deg: float = 0.0
    arrange: bool = True


def win_to_wsl_path(p: Path) -> str:
    """Convert an absolute Windows path (e.g. C:\\foo\\bar) to a WSL2 /mnt/c/... path."""
    ap = str(p.resolve())
    if len(ap) >= 2 and ap[1] == ":":
        drive = ap[0].lower()
        rest = ap[2:].replace("\\", "/")
        return f"/mnt/{drive}{rest}"
    return ap.replace("\\", "/")


def find_quadrinator_orca_binary(force_refresh: bool = False) -> Optional[str]:
    """Return executable path for Quadrinator-Orca (prefers native Windows .exe, falls back to WSL2)."""
    global _CACHED_BIN, _CACHED_IS_NATIVE_WIN, _CACHED_WSL_DISTRO, _CHECKED_BIN
    if _CHECKED_BIN and not force_refresh:
        return _CACHED_BIN
    _CHECKED_BIN = True
    _CACHED_BIN = None
    _CACHED_IS_NATIVE_WIN = False

    # 1) Check explicit env var or native Windows build FIRST (zero WSL overhead!)
    env_bin = os.environ.get("QUADRINATOR_ORCA_BIN")
    if env_bin and Path(env_bin).is_file():
        _CACHED_BIN = str(Path(env_bin).resolve())
        _CACHED_IS_NATIVE_WIN = True
        return _CACHED_BIN
    for cand_w in WIN_ORCA_BIN_CANDIDATES:
        if cand_w.is_file():
            _CACHED_BIN = str(cand_w.resolve())
            _CACHED_IS_NATIVE_WIN = True
            return _CACHED_BIN

    # 2) Fallback: WSL2 Linux build (supports both Ubuntu-24.04 and Ubuntu)
    if shutil.which("wsl") is None:
        return None
    check_expr = " ; ".join(f'if [ -x "{cand}" ]; then echo "{cand}"; exit 0; fi' for cand in ORCA_BIN_CANDIDATES)
    for distro in WSL_DISTROS:
        try:
            res = subprocess.run(
                ["wsl", "-d", distro, "--", "bash", "-c", check_expr],
                capture_output=True,
                text=True,
                timeout=10,
            )
            found = res.stdout.strip()
            if res.returncode == 0 and found:
                _CACHED_BIN = found
                _CACHED_IS_NATIVE_WIN = False
                _CACHED_WSL_DISTRO = distro
                return _CACHED_BIN
        except Exception:
            continue
    return None


def is_available() -> bool:
    return find_quadrinator_orca_binary() is not None


def _map_stagger_pattern(pat: str) -> str:
    p = (pat or "ortho-cycle").strip().lower().replace("-", "_")
    if p in ("ortho_cycle", "even_odd", "quad_cycle"):
        return p
    return "ortho_cycle"


def _map_seam_mode(mode: str) -> str:
    m = (mode or "interlock_islands").strip().lower().replace("-", "_")
    if m in ("interlock_islands", "split_fill_interlock"):
        return m
    return "interlock_islands"


def build_orca_configs(opts: OrcaSliceOptions) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any]]:
    """Generate clean, self-contained machine, filament, and Quadrinator process JSON dicts."""
    is_sb = (opts.preset or "speedboat").strip().lower() == "speedboat"
    lh = opts.layer_height_mm if opts.layer_height_mm is not None else (0.25 if is_sb else 0.20)
    lw = 0.50 if is_sb else 0.42
    walls = opts.wall_loops if opts.wall_loops is not None else (2 if is_sb else 3)
    infill = opts.infill_pct if opts.infill_pct is not None else (10 if is_sb else 15)

    machine: dict[str, Any] = {
        "type": "machine",
        "name": "Quadrinator_256_0.4",
        "from": "User",
        "instantiation": "true",
        "printer_technology": "FFF",
        "gcode_flavor": "klipper",
        "printable_area": ["0x0", "256x0", "256x256", "0x256"],
        "printable_height": "200",
        "nozzle_diameter": ["0.4"],
        "extruder_offset": ["0x0"],
        "min_layer_height": ["0.08"],
        "max_layer_height": ["0.32"],
        "use_relative_e_distances": "1",
        "retraction_length": ["0.8"],
        "retraction_speed": ["35"],
        "deretraction_speed": ["35"],
        "z_hop": ["0.4"],
        "machine_max_acceleration_x": ["60000"],
        "machine_max_acceleration_y": ["60000"],
        "machine_max_acceleration_z": ["1500"],
        "machine_max_acceleration_extruding": ["45000"],
        "machine_max_acceleration_retracting": ["10000"],
        "machine_max_speed_x": ["950"],
        "machine_max_speed_y": ["950"],
        "machine_max_speed_z": ["40"],
        "machine_start_gcode": (
            "; QUADRINATOR-ORCA TIER-2 NATIVE 4-QUAD GCODE\n"
            "G90\nM83\nG28\n"
            "M140 S[bed_temperature_initial_layer_single]\n"
            "M104 S[nozzle_temperature_initial_layer]\n"
            "M190 S[bed_temperature_initial_layer_single]\n"
            "M109 S[nozzle_temperature_initial_layer]\n"
        ),
        "machine_end_gcode": "M400\nM104 S0\nM140 S0\nM106 S0\nM84\n",
        "layer_change_gcode": ";LAYER_CHANGE\n;Z:[layer_z]\n;HEIGHT:[layer_height]\n",
    }

    filament: dict[str, Any] = {
        "type": "filament",
        "name": "Quadrinator_PLA_HF",
        "from": "User",
        "instantiation": "true",
        "filament_type": ["PLA"],
        "filament_diameter": ["1.75"],
        "filament_density": ["1.24"],
        "filament_flow_ratio": ["0.98"],
        "filament_max_volumetric_speed": ["75" if is_sb else "28"],
        "nozzle_temperature": ["225" if is_sb else "220"],
        "nozzle_temperature_initial_layer": ["225" if is_sb else "220"],
        "hot_plate_temp": ["60"],
        "hot_plate_temp_initial_layer": ["60"],
        "fan_min_speed": ["100"],
        "fan_max_speed": ["100"],
        "overhang_fan_speed": ["100"],
        "slow_down_for_layer_cooling": ["0" if is_sb else "1"],
        "slow_down_layer_time": ["1" if is_sb else "6"],
    }

    process: dict[str, Any] = {
        "type": "process",
        "name": f"Quadrinator_{_map_seam_mode(opts.seam_mode)}",
        "from": "User",
        "instantiation": "true",
        "layer_height": f"{lh:.3f}",
        "initial_layer_print_height": f"{lh:.3f}",
        "line_width": f"{lw:.3f}",
        "initial_layer_line_width": f"{lw:.3f}",
        "outer_wall_line_width": f"{lw:.3f}",
        "inner_wall_line_width": f"{lw:.3f}",
        "sparse_infill_line_width": f"{lw:.3f}",
        "internal_solid_infill_line_width": f"{lw:.3f}",
        "top_surface_line_width": f"{lw:.3f}",
        "wall_loops": str(walls),
        "top_shell_layers": "3" if is_sb else "4",
        "bottom_shell_layers": "3" if is_sb else "4",
        "sparse_infill_density": f"{infill}%",
        "sparse_infill_pattern": opts.infill_pattern,
        "enable_support": "1" if opts.enable_support else "0",
        "enable_arc_fitting": "0",
        "skirt_loops": "0",
        "brim_type": "no_brim",
        "outer_wall_speed": "350" if is_sb else "200",
        "inner_wall_speed": "500" if is_sb else "300",
        "gap_infill_speed": "300" if is_sb else "250",
        "raft_first_layer_expansion": "2",
        "sparse_infill_speed": "550" if is_sb else "300",
        "internal_solid_infill_speed": "450" if is_sb else "250",
        "top_surface_speed": "300" if is_sb else "200",
        "bridge_speed": "80" if is_sb else "50",
        "initial_layer_speed": "120" if is_sb else "60",
        "initial_layer_infill_speed": "180" if is_sb else "105",
        "travel_speed": "800" if is_sb else "500",
        "default_acceleration": "20000" if is_sb else "10000",
        "outer_wall_acceleration": "15000" if is_sb else "5000",
        "inner_wall_acceleration": "20000" if is_sb else "10000",
        "travel_acceleration": "25000" if is_sb else "10000",
        # --- Native Tier-2 Quadrinator C++ Options ---
        "quadrinator_enable": "1",
        "quadrinator_seam_mode": _map_seam_mode(opts.seam_mode),
        "quadrinator_scale_mode": (opts.scale_mode or "auto").strip().lower(),
        "quadrinator_seam_cx": f"{opts.cx:.3f}",
        "quadrinator_seam_cy": f"{opts.cy:.3f}",
        "quadrinator_stagger_delta": f"{opts.delta_mm:.3f}",
        "quadrinator_stagger_pattern": _map_stagger_pattern(opts.stagger_pattern),
        "quadrinator_max_reach": f"{opts.max_reach_mm:.3f}",
        "quadrinator_seam_overlap": f"{opts.overlap_mm:.3f}",
        "quadrinator_infill_seam_keepout": f"{opts.infill_seam_keepout_mm:.3f}",
    }
    return machine, filament, process


def slice_model_file(
    model_path: Path,
    opts: Optional[OrcaSliceOptions] = None,
    *,
    output_gcode_path: Optional[Path] = None,
    progress_cb: Optional[Callable[[str, float], None]] = None,
    timeout_s: int = 300,
) -> tuple[str, dict[str, Any]]:
    """Slice a raw `.stl`, `.obj`, `.step`, or `.3mf` file using compiled Quadrinator-Orca C++.

    Returns `(gcode_text, info_dict)` where `gcode_text` natively contains `;QUAD_SPLIT`
    and `;QUAD_OWNER Q1..Q4` comments emitted directly from `libslic3r`.
    """
    orca_bin = find_quadrinator_orca_binary()
    if not orca_bin:
        raise RuntimeError(
            "Quadrinator-Orca C++ binary not found in WSL2 Ubuntu-24.04 "
            "(expected ~/quadrinator-orca/build/src/Release/orca-slicer — run slicer/quadrinator_orca/build_on_wsl.sh)."
        )
    if not model_path.exists():
        raise FileNotFoundError(f"Model file not found: {model_path}")

    o = opts or OrcaSliceOptions()
    t0 = time.perf_counter()

    if progress_cb:
        progress_cb(f"Preparing Quadrinator-Orca ({_map_seam_mode(o.seam_mode)})...", 0.05)

    with tempfile.TemporaryDirectory(prefix="quad_orca_") as td:
        td_p = Path(td)
        out_dir = td_p / "out"
        out_dir.mkdir(parents=True, exist_ok=True)
        m_cfg, f_cfg, p_cfg = build_orca_configs(o)

        m_json = td_p / "machine.json"
        f_json = td_p / "filament.json"
        p_json = td_p / "process.json"
        m_json.write_text(json.dumps(m_cfg, indent=2), encoding="utf-8")
        f_json.write_text(json.dumps(f_cfg, indent=2), encoding="utf-8")
        p_json.write_text(json.dumps(p_cfg, indent=2), encoding="utf-8")

        # Copy input into temp dir if path has odd characters or spaces
        src_copy = td_p / model_path.name
        shutil.copy2(model_path, src_copy)

        if _CACHED_IS_NATIVE_WIN:
            cmd = [
                orca_bin,
                "--slice", "0",
                "--no-check",
                "--load-settings", f"{m_json};{p_json}",
                "--load-filaments", str(f_json),
                "--outputdir", str(out_dir),
            ]
            target_src = str(src_copy)
        else:
            wsl_m = win_to_wsl_path(m_json)
            wsl_f = win_to_wsl_path(f_json)
            wsl_p = win_to_wsl_path(p_json)
            wsl_out = win_to_wsl_path(out_dir)
            target_src = win_to_wsl_path(src_copy)
            cmd = [
                "wsl", "-d", _CACHED_WSL_DISTRO, "-e",
                orca_bin,
                "--slice", "0",
                "--no-check",
                "--load-settings", f"{wsl_m};{wsl_p}",
                "--load-filaments", wsl_f,
                "--outputdir", wsl_out,
            ]
        if o.arrange:
            cmd.extend(["--arrange", "1"])
        if abs(o.scale - 1.0) > 1e-4:
            cmd.extend(["--scale", f"{o.scale:.5f}"])
        if abs(o.rotate_z_deg) > 1e-4:
            cmd.extend(["--rotate", f"{o.rotate_z_deg:.2f}"])
        cmd.append(target_src)

        if progress_cb:
            progress_cb(f"Slicing {model_path.name} with Quadrinator-Orca C++...", 0.15)

        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        log_lines: list[str] = []
        stage_map = (
            ("slicing", 0.30, "C++ Clipper2 Slicing layers..."),
            ("perimeters", 0.48, "C++ Perimeters & Quad Islands..."),
            ("infill", 0.66, "C++ Quad-Bounded Infill & Bridges..."),
            ("exporting g-code", 0.84, "C++ Emitting ;QUAD_OWNER G-code..."),
            ("g-code", 0.88, "C++ Finalizing Native Quad G-code..."),
        )
        cur_frac = 0.18
        assert proc.stdout is not None
        for ln in proc.stdout:
            s_ln = ln.strip()
            if s_ln:
                log_lines.append(s_ln)
                low = s_ln.lower()
                for key, frac, label in stage_map:
                    if key in low and frac > cur_frac:
                        cur_frac = frac
                        if progress_cb:
                            progress_cb(label, cur_frac)
        rc = proc.wait(timeout=timeout_s)
        elapsed_s = time.perf_counter() - t0

        gcodes = sorted(out_dir.glob("*.gcode"))
        if rc != 0 or not gcodes:
            tail = "\n".join(log_lines[-25:])
            raise RuntimeError(
                f"Quadrinator-Orca CLI failed (exit={rc}, gcodes={len(gcodes)}, {elapsed_s:.1f}s):\n{tail}"
            )

        gcode_path = gcodes[0]
        gcode_text = gcode_path.read_text(encoding="utf-8", errors="replace")
        if output_gcode_path is not None:
            output_gcode_path.parent.mkdir(parents=True, exist_ok=True)
            output_gcode_path.write_text(gcode_text, encoding="utf-8")

        split_cnt = len(re.findall(r"^;QUAD_SPLIT\b", gcode_text, flags=re.MULTILINE))
        q_counts = {
            f"Q{q}": len(re.findall(rf"^;QUAD_OWNER Q{q}\b", gcode_text, flags=re.MULTILINE))
            for q in (1, 2, 3, 4)
        }
        info = {
            "engine": "Quadrinator-Orca C++ (Tier-2 Native libslic3r)",
            "binary": orca_bin,
            "seam_mode": _map_seam_mode(o.seam_mode),
            "stagger_pattern": _map_stagger_pattern(o.stagger_pattern),
            "delta_mm": o.delta_mm,
            "max_reach_mm": o.max_reach_mm,
            "overlap_mm": o.overlap_mm,
            "cx": o.cx,
            "cy": o.cy,
            "slice_elapsed_s": round(elapsed_s, 2),
            "gcode_bytes": len(gcode_text.encode("utf-8")),
            "quad_split_layers": split_cnt,
            "quad_owner_tags": q_counts,
            "gcode_filename": gcode_path.name,
        }
        if progress_cb:
            progress_cb(f"Native C++ slice complete ({split_cnt} layers in {elapsed_s:.1f}s)", 1.0)
        return gcode_text, info


def slice_model_bytes(
    raw: bytes,
    filename: str,
    opts: Optional[OrcaSliceOptions] = None,
    *,
    progress_cb: Optional[Callable[[str, float], None]] = None,
    timeout_s: int = 300,
) -> tuple[str, dict[str, Any]]:
    """Slice raw uploaded model bytes (`.stl`, `.obj`, `.step`, or un-sliced `.3mf`)."""
    safe_name = re.sub(r"[^A-Za-z0-9._-]+", "_", Path(filename).name) or "model.stl"
    with tempfile.TemporaryDirectory(prefix="quad_orca_in_") as td:
        in_p = Path(td) / safe_name
        in_p.write_bytes(raw)
        return slice_model_file(in_p, opts=opts, progress_cb=progress_cb, timeout_s=timeout_s)


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Slice raw CAD (.stl/.obj/.3mf) natively with Quadrinator-Orca C++")
    ap.add_argument("input", type=Path, help="Input .stl / .obj / .step / .3mf model")
    ap.add_argument("--out", "-o", type=Path, default=None, help="Output .gcode path")
    ap.add_argument("--mode", choices=("interlock_islands", "split_fill_interlock"), default="interlock_islands")
    ap.add_argument("--preset", choices=("speedboat", "standard"), default="speedboat")
    ap.add_argument("--cx", type=float, default=128.0)
    ap.add_argument("--cy", type=float, default=128.0)
    ap.add_argument("--delta", type=float, default=1.5)
    ap.add_argument("--pattern", choices=("ortho-cycle", "even-odd", "quad-cycle"), default="ortho-cycle")
    ap.add_argument("--max-reach", type=float, default=10.0)
    ap.add_argument("--overlap", type=float, default=0.30)
    ap.add_argument("--infill-keepout", type=float, default=0.0)
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--rotate", type=float, default=0.0)
    ap.add_argument("--supports", action="store_true")
    args = ap.parse_args(argv)

    opts = OrcaSliceOptions(
        seam_mode=args.mode,
        cx=args.cx,
        cy=args.cy,
        delta_mm=args.delta,
        stagger_pattern=args.pattern,
        max_reach_mm=args.max_reach,
        overlap_mm=args.overlap,
        infill_seam_keepout_mm=args.infill_keepout,
        preset=args.preset,
        enable_support=args.supports,
        scale=args.scale,
        rotate_z_deg=args.rotate,
    )
    gcode, info = slice_model_file(
        args.input,
        opts=opts,
        output_gcode_path=args.out,
        progress_cb=lambda m, f: print(f"[{int(f*100):3d}%] {m}"),
    )
    print(json.dumps(info, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
