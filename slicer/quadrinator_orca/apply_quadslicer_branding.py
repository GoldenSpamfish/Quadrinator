#!/usr/bin/env python3
"""Apply QuadSlicer Signal-Orange Theme & 4x Branding onto an OrcaSlicer source tree.

Idempotent — safe to re-run before every build. Transforms OrcaSlicer's stock teal/green
accent (#009688 / #00675b / #00897b / #26a69a / #52c7b8 / #00AE42) into VeriMent /
Quadrinator Signal Engineering Orange (#F26C1D primary, #D95A11 deep/dark, #FF8533 hover)
across both C++ GUI sources and SVG UI icon resources, rebrands window display name to
QuadSlicer, and installs the custom 4x logo suite.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

from generate_quadslicer_logo import generate_all

# Exact color substitutions (case-insensitive hex + RGB tuples + ABGR packed uint)
HEX_MAP = [
    # Primary Orca teal -> Signal Orange
    (re.compile(r"#009688\b", re.IGNORECASE), "#F26C1D"),
    # Dark / pressed Orca teal -> Burnt Engineering Orange
    (re.compile(r"#00675[bB]\b"), "#C84B0A"),
    (re.compile(r"#00897[bB]\b"), "#D95A11"),
    (re.compile(r"#008172\b", re.IGNORECASE), "#D95A11"),
    (re.compile(r"#00796[bB]\b"), "#D95A11"),
    (re.compile(r"#009687\b", re.IGNORECASE), "#F26C1D"),
    # Light / hover Orca teal -> Warm Highlight Orange
    (re.compile(r"#26a69a\b", re.IGNORECASE), "#FF8533"),
    (re.compile(r"#52c7b8\b", re.IGNORECASE), "#FF944D"),
    (re.compile(r"#4db6ac\b", re.IGNORECASE), "#FF8533"),
    (re.compile(r"#80cbc4\b", re.IGNORECASE), "#FFB07A"),
    (re.compile(r"#b2dfdb\b", re.IGNORECASE), "#FFD1B3"),
    # Legacy Bambu Studio green -> Signal Orange
    (re.compile(r"#00AE42\b", re.IGNORECASE), "#F26C1D"),
    (re.compile(r"#0x00AE42\b", re.IGNORECASE), "#0x00AE42"),  # keep BitmapCache source key intact
]

CPP_EXTRA_MAP = [
    # RGB numeric tuples in wxColour / ImColor / IM_COL32
    (re.compile(r"\b0\s*,\s*150\s*,\s*136\b"), "242, 108, 29"),
    (re.compile(r"\b0\s*,\s*137\s*,\s*123\b"), "217, 90, 17"),
    (re.compile(r"\b0\s*,\s*103\s*,\s*91\b"),  "200, 75, 10"),
    (re.compile(r"\b38\s*,\s*166\s*,\s*154\b"), "255, 133, 51"),
    (re.compile(r"\b0\s*,\s*174\s*,\s*66\b"),  "242, 108, 29"),
    # Integer hex literals (wxColour(0x009688) / StateColor pairs in Button.cpp, SwitchButton.cpp, etc.)
    (re.compile(r"0x009688\b", re.IGNORECASE), "0xF26C1D"),
    (re.compile(r"0x00897b\b", re.IGNORECASE), "0xD95A11"),
    (re.compile(r"0x008172\b", re.IGNORECASE), "0xD95A11"),
    (re.compile(r"0x00675b\b", re.IGNORECASE), "0xC84B0A"),
    (re.compile(r"0x26a69a\b", re.IGNORECASE), "0xFF8533"),
    (re.compile(r"0x00ae42\b", re.IGNORECASE), "0xF26C1D"),
    # Float ImVec4 / ColorRGB Orca teal & Bambu green dropdown/header highlights -> Signal Orange
    (re.compile(r"0\.00f\s*,\s*0\.59f\s*,\s*0\.53f"), "0.949f, 0.424f, 0.114f"),
    (re.compile(r"0\.00f\s*,\s*0\.68f\s*,\s*0\.26f"), "0.949f, 0.424f, 0.114f"),
    (re.compile(r"0\.f\s*,\s*150\.f\s*/\s*255\.f\s*,\s*136\.f\s*/\s*255\.f"), "242.f / 255.f, 108.f / 255.f, 29.f / 255.f"),
    (re.compile(r"0\.f\s*,\s*103\s*/\s*255\.f\s*,\s*91\s*/\s*255\.f"), "200.f / 255.f, 75.f / 255.f, 10.f / 255.f"),
    (re.compile(r"38\s*/\s*255\.f\s*,\s*166\s*/\s*255\.f\s*,\s*154\s*/\s*255\.f"), "255.f / 255.f, 133.f / 255.f, 51.f / 255.f"),
    (re.compile(r"0\.f\s*,\s*129\s*/\s*255\.f\s*,\s*114\s*/\s*255\.f"), "217.f / 255.f, 90.f / 255.f, 17.f / 255.f"),
    (re.compile(r"to_ImVec4\(ColorRGBA::ORCA\(\)\)"), "ImVec4(0.949f, 0.424f, 0.114f, 1.0f)"),
    (re.compile(r"to_ImVec4\(to_rgba\(ColorRGB::ORCA\(\),\s*([0-9.]+f?)\)\)"), r"ImVec4(0.949f, 0.424f, 0.114f, \1)"),
    # Packed ABGR uint in BitmapCache.cpp (0xFF889600 = #009688 -> 0xFF1D6CF2 = #F26C1D)
    (re.compile(r"0xFF889600\b", re.IGNORECASE), "0xFF1D6CF2"),
]


def _rewrite_file(path: Path, rules: list[tuple[re.Pattern[str], str]]) -> bool:
    try:
        orig = path.read_text(encoding="utf-8")
    except Exception:
        return False
    cur = orig
    for pat, repl in rules:
        cur = pat.sub(repl, cur)
    if cur != orig:
        path.write_text(cur, encoding="utf-8")
        return True
    return False


def apply_branding(orca_root: Path) -> None:
    gui_dir = orca_root / "src" / "slic3r" / "GUI"
    img_dir = orca_root / "resources" / "images"

    # 1. Rebrand C++ GUI accent colors (keep BitmapCache's "#009688" SVG replace-key handling smart!)
    cpp_changed = 0
    for ext in ("*.cpp", "*.hpp", "*.h"):
        for f in gui_dir.rglob(ext):
            # Do NOT rewrite our own explicit quadrant palette in GCodeViewer or Mcp internals
            if f.name == "BitmapCache.cpp":
                # In BitmapCache.cpp, map incoming SVG #009688 / #00AE42 / #F26C1D cleanly to orange!
                orig = f.read_text(encoding="utf-8")
                cur = orig
                cur = cur.replace('replaces["\\"#0x00AE42\\""] = "\\"#009688\\"";', 'replaces["\\"#0x00AE42\\""] = "\\"#F26C1D\\"";')
                cur = cur.replace('replaces["\\"#00FF00\\""] = "\\"#52c7b8\\"";', 'replaces["\\"#00FF00\\""] = "\\"#FF8533\\"";')
                cur = cur.replace('replaces["\\"#009688\\""] = "\\"#00675b\\"";', 'replaces["\\"#009688\\""] = "\\"#D95A11\\"";\n        replaces["\\"#F26C1D\\""] = "\\"#D95A11\\"";')
                cur = cur.replace('replaces["#009688"] = "#00675b";', 'replaces["#009688"] = "#D95A11";\n        replaces["#F26C1D"] = "#D95A11";')
                cur = cur.replace('replaces["\\"#009688\\""] = "\\"" + new_color + "\\"";', 'replaces["\\"#009688\\""] = "\\"" + new_color + "\\"";\n        replaces["\\"#F26C1D\\""] = "\\"" + new_color + "\\"";')
                cur = cur.replace('0xFF889600', '0xFF1D6CF2')
                if cur != orig:
                    f.write_text(cur, encoding="utf-8")
                    cpp_changed += 1
                continue
            if _rewrite_file(f, HEX_MAP + CPP_EXTRA_MAP):
                cpp_changed += 1

    # 2. Rebrand UI icon SVGs in resources/images (teal/green accents -> Signal Orange)
    svg_changed = 0
    if img_dir.exists():
        for svg in img_dir.rglob("*.svg"):
            if _rewrite_file(svg, HEX_MAP):
                svg_changed += 1

    # 3. Rebrand Window / App Display Name to QuadSlicer (keep SLIC3R_APP_KEY / binary name stable)
    ver_inc = orca_root / "version.inc"
    if ver_inc.exists():
        vtxt = ver_inc.read_text(encoding="utf-8")
        vnew = vtxt.replace('set(SLIC3R_APP_NAME "OrcaSlicer")', 'set(SLIC3R_APP_NAME "QuadSlicer")')
        if vnew != vtxt:
            ver_inc.write_text(vnew, encoding="utf-8")
            print("  [BRAND] Updated SLIC3R_APP_NAME -> QuadSlicer in version.inc")

    # 4. Install custom 4x orange QuadSlicer logo PNGs, SVGs, and ICOs (reuse cached renders if already present!)
    brand_dir = Path(__file__).resolve().parent / "branding"
    if not (brand_dir / "QuadSlicer.ico").exists() or not (img_dir / "OrcaSlicer.ico").exists():
        generate_all(brand_dir, img_dir)
    else:
        print("  [SKIP] QuadSlicer 4x orange logo assets already generated & synced")

    print(f"QuadSlicer Orange Theme applied: {cpp_changed} C++ GUI files, {svg_changed} SVG UI icons.")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: apply_quadslicer_branding.py <orca_source_root>")
        raise SystemExit(2)
    apply_branding(Path(sys.argv[1]))
