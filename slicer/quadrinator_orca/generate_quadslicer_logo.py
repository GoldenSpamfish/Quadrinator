#!/usr/bin/env python3
"""Generate the custom orange 4x QuadSlicer vector SVG, PNGs, and Windows ICO assets.

100% Python stdlib (zero external deps). Renders with 4x4 supersampled anti-aliasing
for razor-sharp icons at 16px, 32px, 48px, 64px, 128px, 154px, 192px, and 256px.
"""

from __future__ import annotations

import math
import struct
import sys
import zlib
from pathlib import Path


def _write_png(path: Path, width: int, height: int, rgba: bytes) -> None:
    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    raw = bytearray()
    stride = width * 4
    for y in range(height):
        raw.append(0)
        raw.extend(rgba[y * stride : (y + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"IDAT", zlib.compress(bytes(raw), 9))
        + chunk(b"IEND", b"")
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)


def _write_ico(path: Path, png_frames: list[tuple[int, bytes]]) -> None:
    """Write a multi-resolution Windows .ico containing embedded PNG frames."""
    n = len(png_frames)
    header = struct.pack("<HHH", 0, 1, n)
    offset = 6 + 16 * n
    entries = bytearray()
    payload = bytearray()
    for sz, png_bytes in png_frames:
        dim = 0 if sz >= 256 else sz
        entries.extend(struct.pack("<BBBBHHII", dim, dim, 0, 0, 1, 32, len(png_bytes), offset))
        payload.extend(png_bytes)
        offset += len(png_bytes)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header + bytes(entries) + bytes(payload))


def _clamp(v: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    t = _clamp((x - edge0) / (edge1 - edge0))
    return t * t * (3.0 - 2.0 * t)


def _sd_round_box(x: float, y: float, bx: float, by: float, r: float) -> float:
    qx = abs(x) - bx + r
    qy = abs(y) - by + r
    return math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0) - r


def _sd_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    pax, pay = px - ax, py - ay
    bax, bay = bx - ax, by - ay
    denom = bax * bax + bay * bay
    h = _clamp((pax * bax + pay * bay) / denom) if denom > 1e-12 else 0.0
    return math.hypot(pax - bax * h, pay - bay * h)


def _sd_polygon_convex(px: float, py: float, pts: list[tuple[float, float]]) -> float:
    """Signed distance to a CCW convex polygon (negative inside)."""
    d2 = 1e9
    inside = True
    n = len(pts)
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        wx, wy = px - ax, py - ay
        if ex * wy - ey * wx < 0.0:
            inside = False
        seg_d = _sd_segment(px, py, ax, ay, bx, by)
        if seg_d * seg_d < d2:
            d2 = seg_d * seg_d
    d = math.sqrt(d2)
    return -d if inside else d


def _blend(dst: tuple[float, float, float, float], src: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    sa = src[3]
    da = dst[3]
    oa = sa + da * (1.0 - sa)
    if oa <= 1e-6:
        return (0.0, 0.0, 0.0, 0.0)
    r = (src[0] * sa + dst[0] * da * (1.0 - sa)) / oa
    g = (src[1] * sa + dst[1] * da * (1.0 - sa)) / oa
    b = (src[2] * sa + dst[2] * da * (1.0 - sa)) / oa
    return (r, g, b, oa)


def _sample_logo(nx: float, ny: float, *, transparent_bg: bool = False, grayscale: bool = False, show_badge: bool = True) -> tuple[float, float, float, float]:
    """Evaluate normalized coordinates nx, ny in [-1, 1] (y down)."""
    aa = 0.018
    col = (0.0, 0.0, 0.0, 0.0)

    # 1. Dark carbon rounded-square badge with subtle metallic orange rim
    d_outer = _sd_round_box(nx, ny, 0.90, 0.90, 0.24)
    if not transparent_bg:
        a_bg = 1.0 - _smoothstep(-aa, aa, d_outer)
        if a_bg > 0.0:
            # Subtle top-left studio highlight gradient on carbon #141418 -> #1e1e24
            g_t = _clamp(0.5 - 0.35 * nx - 0.45 * ny)
            r = 0.075 + 0.055 * g_t
            g = 0.075 + 0.052 * g_t
            b = 0.088 + 0.058 * g_t
            # Crisp orange metallic border ring inside outer edge
            ring = _smoothstep(-0.075, -0.055, d_outer) * (1.0 - _smoothstep(-0.018, 0.004, d_outer))
            col = _blend(col, (r, g, b, a_bg))
            if ring > 0.0:
                col = _blend(col, (0.88, 0.38, 0.08, ring * a_bg * 0.92))

            # Subtle precision cross-seam hairlines (X=0, Y=0) inside badge
            seam_mask = (1.0 - _smoothstep(-0.06, -0.03, d_outer))
            d_cross = min(abs(nx), abs(ny))
            a_cross = (1.0 - _smoothstep(0.004, 0.014, d_cross)) * seam_mask * 0.22
            if a_cross > 0.0:
                col = _blend(col, (0.95, 0.46, 0.14, a_cross))

    # 2. Four converging 45-deg QuadSlicer angled nozzle blades (Q1..Q4 symmetry!)
    # Shift slightly up-left when 4x badge is shown so composition stays balanced
    cx_off = -0.04 if show_badge else 0.0
    cy_off = -0.05 if show_badge else 0.0
    lx, ly = nx - cx_off, ny - cy_off

    # Build canonical nozzle blade along +X axis (pointing inward toward origin from outer corner)
    # Outer broad housing -> tapered hotend -> sharp nozzle tip at r = 0.14
    blade_poly = [
        (0.14,  0.00),  # sharp nozzle tip
        (0.32, -0.105), # nozzle cone bottom
        (0.70, -0.155), # shroud outer wing
        (0.79, -0.075), # chamfered corner
        (0.79,  0.075), # chamfered corner
        (0.70,  0.155), # shroud outer wing
        (0.32,  0.105), # nozzle cone top
    ]
    # Inner dark core cutout / heatbreak stripe on each blade for industrial depth
    stripe_poly = [
        (0.34, -0.042),
        (0.65, -0.062),
        (0.65,  0.062),
        (0.34,  0.042),
    ]

    # Four blades at 45, 135, 225, 315 deg
    inv_s2 = 0.7071067811865476
    quads = [
        ( inv_s2, -inv_s2, (0.97, 0.46, 0.13), (0.84, 0.32, 0.06)),  # Q1 NE (bright signal orange)
        (-inv_s2, -inv_s2, (1.00, 0.56, 0.19), (0.89, 0.37, 0.08)),  # Q2 NW (warm highlight orange)
        (-inv_s2,  inv_s2, (0.93, 0.40, 0.10), (0.76, 0.27, 0.05)),  # Q3 SW (deep engineering orange)
        ( inv_s2,  inv_s2, (0.95, 0.43, 0.11), (0.80, 0.30, 0.06)),  # Q4 SE (rich burnt orange)
    ]

    for ux, uy, c_hi, c_lo in quads:
        # Project (lx, ly) into blade local frame (rx along blade axis, ry perpendicular)
        rx = lx * ux + ly * uy
        ry = -lx * uy + ly * ux
        d_b = _sd_polygon_convex(rx, ry, blade_poly)
        a_b = 1.0 - _smoothstep(-aa, aa, d_b)
        if a_b > 0.0:
            # Radial gradient from glowing hot tip (rx=0.14) to deep orange body (rx=0.79)
            t_rad = _clamp((rx - 0.14) / 0.65)
            t_bev = _clamp(0.5 - ry * 2.5)
            br = c_hi[0] * (1.0 - t_rad * 0.35) + c_lo[0] * (t_rad * 0.35) + 0.08 * t_bev * (1.0 - t_rad)
            bg = c_hi[1] * (1.0 - t_rad * 0.42) + c_lo[1] * (t_rad * 0.42) + 0.07 * t_bev * (1.0 - t_rad)
            bb = c_hi[2] * (1.0 - t_rad * 0.40) + c_lo[2] * (t_rad * 0.40) + 0.04 * t_bev * (1.0 - t_rad)
            # Bright brass/white-hot tip highlight near nozzle orifice
            tip_glow = (1.0 - _smoothstep(0.14, 0.29, rx))
            br = _clamp(br + 0.28 * tip_glow)
            bg = _clamp(bg + 0.34 * tip_glow)
            bb = _clamp(bb + 0.25 * tip_glow)
            col = _blend(col, (br, bg, bb, a_b))

            # Dark machined slot accent on blade body
            d_st = _sd_polygon_convex(rx, ry, stripe_poly)
            a_st = (1.0 - _smoothstep(-aa, aa, d_st)) * a_b * 0.72
            if a_st > 0.0:
                col = _blend(col, (0.11, 0.11, 0.13, a_st))

    # 3. Glowing central interlocking diamond core (represents brick-wall fused center!)
    d_core = abs(lx) + abs(ly) - 0.135
    a_core = 1.0 - _smoothstep(-aa, aa, d_core)
    if a_core > 0.0:
        col = _blend(col, (1.00, 0.96, 0.90, a_core))
    # Subtle warm orange halo around center diamond
    r_c = math.hypot(lx, ly)
    halo = (1.0 - _smoothstep(0.08, 0.32, r_c)) * 0.25
    if halo > 0.0 and (not transparent_bg or col[3] > 0.05):
        col = _blend(col, (1.0, 0.58, 0.20, halo))

    # 4. Crisp "4x" badge pill in bottom-right corner
    if show_badge:
        bx, by = nx - 0.44, ny - 0.49
        d_pill = _sd_round_box(bx, by, 0.40, 0.27, 0.11)
        a_pill = 1.0 - _smoothstep(-aa, aa, d_pill)
        if a_pill > 0.0:
            col = _blend(col, (0.08, 0.08, 0.10, a_pill * 0.96))
            p_ring = _smoothstep(-0.055, -0.032, d_pill) * (1.0 - _smoothstep(-0.010, 0.008, d_pill))
            if p_ring > 0.0:
                col = _blend(col, (0.98, 0.48, 0.15, p_ring * a_pill))

        # Vector stroke glyph "4" (left half of pill) + "x" (right half of pill)
        sw = 0.044
        # "4": vertical stem, diagonal leg, horizontal crossbar
        d4 = min(
            _sd_segment(bx, by, -0.09, -0.14, -0.09,  0.14),
            _sd_segment(bx, by, -0.09, -0.14, -0.25,  0.04),
            _sd_segment(bx, by, -0.26,  0.04, -0.03,  0.04),
        ) - sw
        # "x": crisp diagonal cross
        dx = min(
            _sd_segment(bx, by,  0.07, -0.08,  0.24,  0.11),
            _sd_segment(bx, by,  0.24, -0.08,  0.07,  0.11),
        ) - (sw * 0.88)
        a_4 = 1.0 - _smoothstep(-aa, aa, d4)
        a_x = 1.0 - _smoothstep(-aa, aa, dx)
        if a_4 > 0.0:
            col = _blend(col, (1.00, 1.00, 1.00, a_4))
        if a_x > 0.0:
            col = _blend(col, (1.00, 0.56, 0.19, a_x))

    if grayscale and col[3] > 0.0:
        lum = 0.299 * col[0] + 0.587 * col[1] + 0.114 * col[2]
        col = (lum, lum, lum, col[3])
    return col


def render_icon_rgba(size: int, *, transparent_bg: bool = False, grayscale: bool = False, show_badge: bool = True, ss: int = 3) -> bytes:
    out = bytearray(size * size * 4)
    inv_ss2 = 1.0 / (ss * ss)
    for y in range(size):
        for x in range(size):
            ar = ag = ab = aa = 0.0
            for sy in range(ss):
                ny = ((y + (sy + 0.5) / ss) / size) * 2.0 - 1.0
                for sx in range(ss):
                    nx = ((x + (sx + 0.5) / ss) / size) * 2.0 - 1.0
                    r, g, b, a = _sample_logo(nx, ny, transparent_bg=transparent_bg, grayscale=grayscale, show_badge=show_badge)
                    ar += r * a
                    ag += g * a
                    ab += b * a
                    aa += a
            aa *= inv_ss2
            idx = (y * size + x) * 4
            if aa > 1e-6:
                out[idx]     = int(_clamp((ar * inv_ss2) / aa) * 255.0 + 0.5)
                out[idx + 1] = int(_clamp((ag * inv_ss2) / aa) * 255.0 + 0.5)
                out[idx + 2] = int(_clamp((ab * inv_ss2) / aa) * 255.0 + 0.5)
                out[idx + 3] = int(_clamp(aa) * 255.0 + 0.5)
    return bytes(out)


def build_logo_svg(*, horizontal: bool = False, dark_text: bool = False, grayscale: bool = False) -> str:
    c_main = "#9A9A9A" if grayscale else "#F26C1D"
    c_hi   = "#CFCFCF" if grayscale else "#FF8533"
    c_lo   = "#666666" if grayscale else "#D95A11"
    c_txt  = "#1E1E22" if dark_text else "#F4F4F5"
    c_sub  = "#55555C" if dark_text else "#A1A1AA"

    emblem = f"""
    <defs>
      <linearGradient id="qBg" x1="0%" y1="0%" x2="100%" y2="100%">
        <stop offset="0%" stop-color="#1E1E24"/>
        <stop offset="100%" stop-color="#111114"/>
      </linearGradient>
      <linearGradient id="qBlade" x1="0%" y1="0%" x2="100%" y2="0%">
        <stop offset="0%" stop-color="#FFE4C4"/>
        <stop offset="22%" stop-color="{c_hi}"/>
        <stop offset="100%" stop-color="{c_lo}"/>
      </linearGradient>
    </defs>
    <rect x="12" y="12" width="232" height="232" rx="48" fill="url(#qBg)" stroke="{c_main}" stroke-width="8"/>
    <line x1="24" y1="128" x2="232" y2="128" stroke="{c_main}" stroke-opacity="0.22" stroke-width="2"/>
    <line x1="128" y1="24" x2="128" y2="232" stroke="{c_main}" stroke-opacity="0.22" stroke-width="2"/>
    <g transform="translate(122,120)">
      <g transform="rotate(-45)">
        <polygon points="18,0 41,-13 90,-20 101,-10 101,10 90,20 41,13" fill="url(#qBlade)"/>
        <polygon points="44,-5 83,-8 83,8 44,5" fill="#18181C" fill-opacity="0.75"/>
      </g>
      <g transform="rotate(-135)">
        <polygon points="18,0 41,-13 90,-20 101,-10 101,10 90,20 41,13" fill="url(#qBlade)"/>
        <polygon points="44,-5 83,-8 83,8 44,5" fill="#18181C" fill-opacity="0.75"/>
      </g>
      <g transform="rotate(135)">
        <polygon points="18,0 41,-13 90,-20 101,-10 101,10 90,20 41,13" fill="url(#qBlade)"/>
        <polygon points="44,-5 83,-8 83,8 44,5" fill="#18181C" fill-opacity="0.75"/>
      </g>
      <g transform="rotate(45)">
        <polygon points="18,0 41,-13 90,-20 101,-10 101,10 90,20 41,13" fill="url(#qBlade)"/>
        <polygon points="44,-5 83,-8 83,8 44,5" fill="#18181C" fill-opacity="0.75"/>
      </g>
      <polygon points="0,-17 17,0 0,17 -17,0" fill="#FFF4E6"/>
    </g>
    <rect x="134" y="156" width="102" height="68" rx="16" fill="#141418" stroke="{c_hi}" stroke-width="5"/>
    <text x="151" y="207" font-family="Segoe UI, Arial, sans-serif" font-weight="800" font-size="48" fill="#FFFFFF">4</text>
    <text x="186" y="206" font-family="Segoe UI, Arial, sans-serif" font-weight="800" font-size="44" fill="{c_hi}">×</text>
    """

    if not horizontal:
        return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 256 256" width="256" height="256">{emblem}</svg>\n'

    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 780 256" width="780" height="256">'
        f'{emblem}'
        f'<text x="278" y="138" font-family="Segoe UI, Arial, sans-serif" font-weight="800" font-size="78" fill="{c_txt}">Quad<tspan fill="{c_main}">Slicer</tspan></text>'
        f'<text x="282" y="186" font-family="Segoe UI, Arial, sans-serif" font-weight="600" font-size="28" letter-spacing="2" fill="{c_sub}">4× PARALLEL CAD-PROOFED SLICER</text>'
        f'</svg>\n'
    )


def generate_all(out_dir: Path, orca_img_dir: Path | None = None) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    # Render high-quality PNG frames
    png_cache: dict[int, bytes] = {}
    for sz in (16, 32, 48, 64, 128, 154, 192, 256):
        ss = 4 if sz <= 64 else (3 if sz <= 192 else 2)
        rgba = render_icon_rgba(sz, show_badge=(sz >= 32), ss=ss)
        p = out_dir / f"quadslicer_{sz}px.png"
        _write_png(p, sz, sz, rgba)
        png_cache[sz] = p.read_bytes()

    # Special variants
    p_trans = out_dir / "quadslicer_192px_transparent.png"
    _write_png(p_trans, 192, 192, render_icon_rgba(192, transparent_bg=True, show_badge=True, ss=3))
    p_gray = out_dir / "quadslicer_192px_grayscale.png"
    _write_png(p_gray, 192, 192, render_icon_rgba(192, grayscale=True, show_badge=True, ss=3))

    # Multi-resolution Windows ICO
    ico_frames = [(sz, png_cache[sz]) for sz in (16, 32, 48, 64, 128, 256)]
    ico_path = out_dir / "QuadSlicer.ico"
    _write_ico(ico_path, ico_frames)

    # Vector SVGs
    svg_square = build_logo_svg(horizontal=False)
    svg_gray   = build_logo_svg(horizontal=False, grayscale=True)
    svg_h_dark = build_logo_svg(horizontal=True, dark_text=False)
    svg_h_lite = build_logo_svg(horizontal=True, dark_text=True)

    (out_dir / "quadslicer.svg").write_text(svg_square, encoding="utf-8")
    (out_dir / "quadslicer_horizontal_dark.svg").write_text(svg_h_dark, encoding="utf-8")
    (out_dir / "quadslicer_horizontal_light.svg").write_text(svg_h_lite, encoding="utf-8")

    # Also sync into slicer/ icons for Windows shortcuts
    repo_slicer = Path(__file__).resolve().parent.parent
    (repo_slicer / "QuadSlicer.ico").write_bytes(ico_path.read_bytes())
    (repo_slicer / "Quadrinator-Orca.ico").write_bytes(ico_path.read_bytes())

    if orca_img_dir is not None and orca_img_dir.exists():
        mapping_png = {
            "OrcaSlicer.png": png_cache[256],
            "OrcaSlicer_192px.png": png_cache[192],
            "OrcaSlicer_154.png": png_cache[154],
            "OrcaSlicer_154_title.png": png_cache[154],
            "OrcaSlicer_128px.png": png_cache[128],
            "OrcaSlicer-mac_128px.png": png_cache[128],
            "OrcaSlicer_64.png": png_cache[64],
            "OrcaSlicer_32px.png": png_cache[32],
            "OrcaSlicerTitle.png": png_cache[128],
            "OrcaSlicer_192px_transparent.png": p_trans.read_bytes(),
            "OrcaSlicer_192px_grayscale.png": p_gray.read_bytes(),
        }
        for name, data in mapping_png.items():
            (orca_img_dir / name).write_bytes(data)

        for name in ("OrcaSlicer.ico", "OrcaSlicerTitle.ico", "OrcaSlicer-mac_256px.ico"):
            (orca_img_dir / name).write_bytes(ico_path.read_bytes())

        mapping_svg = {
            "OrcaSlicer.svg": svg_square,
            "OrcaSlicer_about.svg": svg_h_lite,
            "OrcaSlicer_about_dark.svg": svg_h_dark,
            "OrcaSlicer_horizontal_dark.svg": svg_h_dark,
            "OrcaSlicer_horizontal_light.svg": svg_h_lite,
            "OrcaSlicer_gradient.svg": svg_square,
            "OrcaSlicer_gradient_circle.svg": svg_square,
            "OrcaSlicer_gradient_narrow.svg": svg_square,
            "OrcaSlicer_gray.svg": svg_gray,
        }
        for name, txt in mapping_svg.items():
            (orca_img_dir / name).write_text(txt, encoding="utf-8")

    print(f"Generated QuadSlicer 4x orange logo suite in {out_dir}" + (f" + synced to {orca_img_dir}" if orca_img_dir else ""))


if __name__ == "__main__":
    out_d = Path(__file__).resolve().parent / "branding"
    orca_imgs = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    generate_all(out_d, orca_imgs)
