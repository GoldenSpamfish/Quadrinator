"""Quadrinator Phase 3 (Rev 3.2) — Bent Sheet-Metal Tapered Z-Truss Stiffeners + 30-deg Tight-Seam 13.5 mm Volcano Reach!

Upgrades integrated from software-side SpeedBoatRace findings + user hardware requests:
  1. 1-Piece SendCutSend Bent 2.0 mm 5052-H32 Aluminum Tapered Z-Truss Stiffeners (Replaces CF tubes + rail backers + root gussets!):
     - 8 IDENTICAL sheet-metal parts across all 4 quadrants (4x Lower Y + 4x Upper X flipped 180 deg -> ~$7-10/ea in qty 8!).
     - Integral flat 2.0 mm MGN9 rail-mounting shelf + 18 mm vertical web with 6 laser-cut truss lightening windows +
       tapered outboard stiffening return flange (17.5 mm free tip -> 21.0 mm root) + folded 90-deg root mounting flange!
     - Lighter than Rev-3.1 CF + Al backer + gusset (38.9 g vs 55 g -> -16 g/axis!) AND composite beam f1_XY = 319 Hz / f1_Z = 352 Hz!
  2. Off-the-Shelf 21 mm Plated-Copper Volcano Nozzle (13.5 mm exposed + slim Ø7.5 mm Cu thermal sleeve) @ 30-deg Tilt / 45-deg Clock:
     - Slashes simultaneous adjacent tip separation from 7.26 mm -> 3.44 mm (cuts software SpeedBoatRace collision tax in HALF: ~30-40 s faster!)
     - Keeps +2.86 mm bed clearance WITH FULL 1.2 mm silicone sock on the CHC XL block and only 5.3 C tip temp drop in CuCrZr/Copper!
     - Retains EXACT compact 480x480 mm footprint (240x240x315 mm H2D corner modules), full 138x138 mm (10 mm crossover) stroke,
       2-piece interlocking PPA-CF crossing (0 blocked screws), overhead mirrored CPAP hoses, and 4x exterior side-access SKR Pico bays!
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))

from antigravity_cad import sc_client as sc  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CAD_DIR = PROJ_ROOT / "cad"
PARTS_DIR = CAD_DIR / "parts"
RENDERS_DIR = CAD_DIR / "renders"

# Material Palette
COL_ASA_DARK = [44, 48, 54]          # H2D-printed ASA/PA-CF frame modules
COL_ASA_MID = [68, 74, 84]           # H2D-printed monolithic L-gantry torsion box
COL_PACF_LOWER = [52, 60, 70]        # Lower monolithic PPA-CF crossing + toolhead saddle
COL_PACF_UPPER = [86, 96, 110]       # Upper interlocking PPA-CF crossing half (lighter slate contrast!)
COL_ASA_ACCENT = [217, 90, 17]       # Signal engineering orange (CPAP nozzles, Y-manifold, service bezels, Bowden, POM nuts)
COL_CPAP_HOSE = [58, 64, 72]         # Lightweight flexible Ø15 mm CPAP umbilical hose
COL_ALUM_SCS = [198, 204, 212]       # SendCutSend FLAT 6061-T6 aluminum parts (rail backers, gussets, tie-plates, thermal ring)
COL_STEEL_RAIL = [152, 160, 170]     # HIWIN MGN steel rails, T8x4 leadscrews & M3 socket bolts
COL_MGN_BLOCK = [32, 96, 64]         # HIWIN dark green carriage blocks
COL_CF_TUBE = [24, 26, 30]           # 10x22x1.5 mm slim high-I vertical-web carbon fiber stiffeners
COL_COPPER = [206, 134, 86]          # Plated copper AP3X nozzle & copper heatbreak
COL_NICKEL_CU = [184, 174, 164]      # Nickel-plated CHC XL copper spine
COL_CERAMIC = [240, 238, 232]        # White MCH ceramic wafer
COL_SOCK = [34, 98, 118]             # High-temp silicone thermal sock (translucent teal)
COL_PTFE = [232, 236, 240]           # White Ø4 mm Bowden PTFE tube
COL_WIRE_RED = [196, 46, 42]         # Heater silicone wire sleeve & stationary endstops
COL_PEI_GOLD = [196, 152, 58]        # Bambu Lab 257x257 textured PEI plate
COL_PCB_BLACK = [24, 34, 42]         # BTT SKR Pico & Pi 4 matte dark PCB
COL_PCB_GREEN = [34, 108, 62]        # Raspberry Pi / ADS1220 green PCB
COL_PSU_ALUM = [174, 182, 190]       # Mean Well LRS-600-24 perforated aluminum chassis
COL_MOTOR_BODY = [36, 38, 42]        # NEMA 17 matte black stator
COL_MOTOR_CAP = [178, 184, 192]      # NEMA 17 aluminum endbells
COL_BELT = [28, 28, 32]              # GT2 timing belt
COL_BENCHY = [235, 112, 34]          # Mid-print 3DBenchy hull reference

# ------------------------------------------------------------------------------
# Master Parametric Architecture Constants (Rev 3.2 — 480x480 mm + Sheet-Metal Z-Truss + 30-deg Volcano!)
# ------------------------------------------------------------------------------
TIP_NOMINAL = (2.0, 2.0, 20.25)      # Closest simultaneous 4-head hover (+-2.0 mm = 4.0 mm tip-to-tip > 3.44 mm safe sep w/ full sock!)
TILT_DEG = 30.0                      # Low-collision-tax sweet spot w/ 13.5 mm Volcano copper reach (3.44 mm sep, +2.86 mm full-sock bed clr!)
AZIMUTH_DEG = 45.0
MELTZONE_CLOCK_DEG = 45.0            # Flat copper walls parallel to X=0 and Y=0 seams!
NOZ_SHIFT = 6.0                      # 21 mm Plated-Copper Volcano (13.5 mm exposed) vs 7.5 mm AP3X -> +6.0 mm along toolhead axis!

# Compact crossing offset: d_cross = 33.5 mm -> cx_w = 35.5 @ tip=(2.0, 2.0)
# Full 10.0 mm Crossover Stroke: tip in [-10.0, +128.0] (138.0 mm!) => cx_w in [23.5, 161.5]
D_CROSS = 33.5
CX_NOM = TIP_NOMINAL[0] + D_CROSS    # 35.5 mm
CY_NOM = TIP_NOMINAL[1] + D_CROSS    # 35.5 mm

# 1-Piece Bent 2.0 mm 5052-H32 Al Tapered Z-Truss Stiffeners (replaces CF tube + rail backer + root gusset!)
CF_OFFSET_IN = 10.5                  # Vertical truss web inner face (+0.5 mm clear of MGN9C carriage!)
STIFF_T = 2.0                        # 2.0 mm 5052-H32 SendCutSend sheet metal thickness
STIFF_TIP_OUT = 17.5                 # Tapered outer return flange at free inner tip (Y/X = 4.0 mm)
STIFF_ROOT_OUT = 21.0                # Tapered outer return flange at outer root (Y/X = 181.0 mm -> 161.5+21=182.5 < MGN9H_FACE=183!)
CF_OFFSET_OUT = STIFF_ROOT_OUT
BOLT_XY = 13.5

# Vertical Z Stack (18 mm Sheet-Metal Z-Truss + 2-Piece Interlocking PPA-CF Crossing!)
Z_LOW_CF_BOT = 86.0                  # Lower 2.0 mm Al Z-Truss bottom return flange (+2.0 mm clear of back 2510 fan maxZ=84.0 @ -10 crossover!)
Z_LOW_RAIL_BOT = 104.0               # Lower MGN9 rail bottom (integral 2.0 mm Al rail shelf Z=[102, 104] -> +6.0 mm above collet Z=96.0!)
CZ_LOW_BOT = 114.0                   # Lower PPA-CF Crossing Half bottom (mates Lower MGN9C top @ 114.0!)
CZ_SPLIT = 119.0                     # 2-Piece Interlocking split plane (5 mm lower PPA-CF + 5 mm upper PPA-CF!)
CZ_UP_TOP = 124.0                    # Upper PPA-CF Crossing Half top (mates Upper MGN9C bottom @ 124.0!)
Z_UP_RAIL_TOP = 134.0                # Upper MGN9 rail top (integral 2.0 mm Al rail shelf Z=[134, 136]!)
Z_UP_CF_TOP = 152.0                  # Upper 2.0 mm Al Z-Truss top return flange (exact 180-deg flip of Lower Z-Truss!)
Z_LG_BOT = Z_LOW_CF_BOT              # Monolithic L-gantry torsion box bottom (86.0)
Z_LG_TOP = Z_UP_CF_TOP               # Monolithic L-gantry torsion box top (152.0 -> stiff 66 mm box!)

# ULTRA-COMPACT 480x480 mm FRAME LAYOUT (1/4 H2D corner module = 240x240x315 mm -> -44 mm smaller than 524 mm!)
CANT_TIP = 4.0                       # Inner end of crossing arms (+8 mm clear between adjacent quadrants even at -10 mm crossover!)
MGN9H_FACE = 183.0                   # Inner mounting face of vertical outer MGN9H carriages (+1.0 mm XY & +10 mm Z clear of LowerCF=179.5!)
WALL_IN = 193.0                      # Inner vertical face of monolithic L-gantry (MGN9H stack = 10 mm)
WALL_OUT = 211.0                     # Outer vertical face of L-gantry (18 mm thick torsion box + local 22 mm pulley bosses!)
ZPOST_IN = 224.0                     # Inner vertical face of shared N/E mid-wall Z-posts (MGN12H = 13 mm)
FRAME_OUT = 240.0                    # Outer frame half-width (EXACT 480x480 mm total machine — smaller than Voron 2.4 300!)
TOWER_Z_TOP = 310.0                  # Top of monolithic H2D corner tower (Z=-5..310 -> 315 mm H2D print!)
BASE_Z_FLOOR = -82.0                 # Base floor underside (-82..-76 -> 71 mm tall interior base bay for vertical side-access SKR Pico!)
BASE_Z_TOP = -76.0

# 45-deg NE Corner 3rd Z-Rail Geometry
CORNER_RAIL_BASE_XY = 219.0          # Exact 45-deg tower inner bevel center (X+Y = 438.0)
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)  # 209.808
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - 2.5 / math.sqrt(2.0)  # 208.040

# Overhead Vertical CPAP Barb & PTFE coordinates relative to crossing center (cx_w, cy_w)
CPAP_BARB_DX = -18.0                 # @ cx=34.6 -> (16.6, 11.1): minY=+3.6 (+7.2 mm neighbor gap!), maxX=24.1 (+6.0 mm clear of LowerBacker!)
CPAP_BARB_DY = -23.5
PTFE_DX = -23.0                      # @ cx=34.6 -> (11.6, 23.1): maxX=15.4 (+4.75 mm clear of UpperMGN9C, +9.2 mm clear of LowerMGN9C!)
PTFE_DY = -11.5


# ------------------------------------------------------------------------------
# Geometry & Transform Helpers (0-DOF, 0-Fix sketches on named offset planes)
# ------------------------------------------------------------------------------

def box_cmds(
    name: str,
    x0: float, x1: float,
    y0: float, y1: float,
    z0: float, z1: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
    opacity: float | None = None,
) -> List[sc.Cmd]:
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    hw, hh = 0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0)
    dz = z1 - z0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XY", f"{z0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        sc.dim_rect_center([cx, cy], [cx + hw, cy + hh]),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dz):.4f} mm",
            direction="positive" if dz >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if (color or opacity is not None) and op == "new":
        cmds.append(sc.assign_appearance(color=color, opacity=opacity, bodies=[name]))
    return cmds


def cyl_z_cmds(
    name: str,
    cx: float, cy: float,
    dia: float,
    z0: float, z1: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    dz = z1 - z0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XY", f"{z0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        sc.dim_circle([cx, cy], dia),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dz):.4f} mm",
            direction="positive" if dz >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def cyl_x_cmds(
    name: str,
    x0: float, x1: float,
    cy: float, cz: float,
    dia: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    dx = x1 - x0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("YZ", f"{x0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        sc.dim_circle([cy, cz], dia),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dx):.4f} mm",
            direction="positive" if dx >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def cyl_y_cmds(
    name: str,
    cx: float, cz: float,
    y0: float, y1: float,
    dia: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    """Extrude circle along +Y on XZ plane (u=+X, v=-Z, normal=+Y)."""
    dy = y1 - y0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XZ", f"{y0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        sc.dim_circle([cx, -cz], dia),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dy):.4f} mm",
            direction="positive" if dy >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def frustum_z_cmds(
    name: str,
    cx: float, cy: float,
    d_bot: float, d_top: float,
    z0: float, z1: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    p0, p1 = f"{name}_P0", f"{name}_P1"
    s0, s1 = f"{name}_S0", f"{name}_S1"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XY", f"{z0:.4f} mm", name=p0),
        sc.cmd("sketch.create", plane=p0, name=s0),
        sc.dim_circle([cx, cy], d_bot),
        sc.cmd("sketch.finish"),
        sc.offset_plane("XY", f"{z1:.4f} mm", name=p1),
        sc.cmd("sketch.create", plane=p1, name=s1),
        sc.dim_circle([cx, cy], d_top),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.loft",
            sections=[{"sketch": s0}, {"sketch": s1}],
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Loft",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def circle_loft_z_cmds(
    name: str,
    sections: Sequence[Tuple[float, float, float, float]],
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    cmds: List[sc.Cmd] = []
    sk_list = []
    for idx, (z, px, py, dia) in enumerate(sections):
        pl, sk = f"{name}_P{idx}", f"{name}_S{idx}"
        cmds.extend([
            sc.offset_plane("XY", f"{z:.4f} mm", name=pl),
            sc.cmd("sketch.create", plane=pl, name=sk),
            sc.dim_circle([px, py], dia),
            sc.cmd("sketch.finish"),
        ])
        sk_list.append({"sketch": sk})
    cmds.append(
        sc.cmd(
            "solid.loft",
            sections=sk_list,
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Loft",
        )
    )
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def rect_loft_z_cmds(
    name: str,
    sections: Sequence[Tuple[float, float, float, float, float]],
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    cmds: List[sc.Cmd] = []
    sk_list = []
    for idx, (z, x0, x1, y0, y1) in enumerate(sections):
        pl, sk = f"{name}_P{idx}", f"{name}_S{idx}"
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        hw, hh = 0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0)
        cmds.extend([
            sc.offset_plane("XY", f"{z:.4f} mm", name=pl),
            sc.cmd("sketch.create", plane=pl, name=sk),
            sc.dim_rect_center([cx, cy], [cx + hw, cy + hh]),
            sc.cmd("sketch.finish"),
        ])
        sk_list.append({"sketch": sk})
    cmds.append(
        sc.cmd(
            "solid.loft",
            sections=sk_list,
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Loft",
        )
    )
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def poly_z_cmds(
    name: str,
    pts: Sequence[Sequence[float]],
    z0: float, z1: float,
    *,
    radii: float | Sequence[float] = 0.0,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    dz = z1 - z0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XY", f"{z0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        *sc.rounded_polygon_cmds(pts, radii=radii),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dz):.4f} mm",
            direction="positive" if dz >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def poly_y_cmds(
    name: str,
    pts_xz: Sequence[Sequence[float]],
    y0: float, y1: float,
    *,
    radii: float | Sequence[float] = 0.0,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    dy = y1 - y0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    pts_uv = list(reversed([(float(px), -float(pz)) for px, pz in pts_xz]))
    radii_use: float | Sequence[float] = list(reversed(radii)) if isinstance(radii, (list, tuple)) else radii
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XZ", f"{y0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        *sc.rounded_polygon_cmds(pts_uv, radii=radii_use),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dy):.4f} mm",
            direction="positive" if dy >= 0 else "negative",
            operation=op,
            targets=[target] if (op != "new" and target) else None,
            body_name=name if op == "new" else None,
            name=f"{name}_Ext",
        ),
    ]
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def rot_z_matrix(deg: float, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> List[float]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [c, -s, 0.0, dx, s, c, 0.0, dy, 0.0, 0.0, 1.0, dz]


def rot_x_matrix(deg: float, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> List[float]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [1.0, 0.0, 0.0, dx, 0.0, c, -s, dy, 0.0, s, c, dz]


def rot_y_matrix(deg: float, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> List[float]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [c, 0.0, s, dx, 0.0, 1.0, 0.0, dy, -s, 0.0, c, dz]


def matmul(a: Sequence[float], b: Sequence[float]) -> List[float]:
    res = []
    for r in range(3):
        a0, a1, a2, at = a[4 * r : 4 * r + 4]
        for c in range(3):
            res.append(a0 * b[c] + a1 * b[4 + c] + a2 * b[8 + c])
        res.append(a0 * b[3] + a1 * b[7] + a2 * b[11] + at)
    return res


def tilted_hotend_matrix(
    tip_xyz: Tuple[float, float, float],
    tilt_deg: float = TILT_DEG,
    azimuth_deg: float = AZIMUTH_DEG,
    clock_deg: float = 0.0,
) -> List[float]:
    th = math.radians(tilt_deg)
    az = math.radians(azimuth_deg)
    rc = math.radians(clock_deg)
    ca, sa = math.cos(az), math.sin(az)
    ct, st = math.cos(th), math.sin(th)
    ez = (st * ca, st * sa, ct)
    ex0 = (ct * ca, ct * sa, -st)
    ey0 = (-sa, ca, 0.0)
    cc, sc_ = math.cos(rc), math.sin(rc)
    ex = tuple(cc * ex0[i] + sc_ * ey0[i] for i in range(3))
    ey = tuple(-sc_ * ex0[i] + cc * ey0[i] for i in range(3))
    tx, ty, tz = tip_xyz
    return [
        ex[0], ey[0], ez[0], tx,
        ex[1], ey[1], ez[1], ty,
        ex[2], ey[2], ez[2], tz,
    ]


def apply_mat(m: Sequence[float], p: Tuple[float, float, float]) -> Tuple[float, float, float]:
    lx, ly, lz = p
    return (
        m[0] * lx + m[1] * ly + m[2] * lz + m[3],
        m[4] * lx + m[5] * ly + m[6] * lz + m[7],
        m[8] * lx + m[9] * ly + m[10] * lz + m[11],
    )


# ==============================================================================
# 0. CLEAN ZERO-SELF-INTERFERENCE COTS REFERENCE PARTS (`00_ref_*`)
# ==============================================================================

def build_ref_benchy_clean() -> Path:
    out = PARTS_DIR / "00_ref_benchy_midprint.sc"
    hull_pts = [
        (-30.0, -13.5), (10.0, -15.5), (24.0, -10.5), (30.0, 0.0),
        (24.0, 10.5), (10.0, 15.5), (-30.0, 13.5),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Benchy_MidPrint", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Benchy_MidHull", hull_pts, 0.0, 20.0, radii=1.5, color=COL_BENCHY),
        *box_cmds("Benchy_SeamX", -0.35, 0.35, -15.0, 15.0, 20.0, 20.06, color=COL_ASA_DARK),
        *box_cmds("Benchy_SeamY_L", -29.0, -0.40, -0.35, 0.35, 20.0, 20.06, color=COL_ASA_DARK),
        *box_cmds("Benchy_SeamY_R", 0.40, 29.0, -0.35, 0.35, 20.0, 20.06, color=COL_ASA_DARK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_nema17_clean() -> Path:
    out = PARTS_DIR / "00_ref_nema17_40.sc"
    hw = 42.3 * 0.5
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_40", parent="root", activate=True, grounded=True),
        *box_cmds("NEMA17_RearCap", -hw, hw, -hw, hw, -40.0, -33.0, color=COL_MOTOR_CAP),
        *box_cmds("NEMA17_Stator", -hw, hw, -hw, hw, -33.0, -7.0, color=COL_MOTOR_BODY),
        *box_cmds("NEMA17_FrontCap", -hw, hw, -hw, hw, -7.0, 0.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, 2.0, 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("GT2_20T_Pulley", 0, 0, 16.0, 6.0, 21.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("GT2_20T_Bore", 0, 0, 5.2, 5.5, 21.5, op="cut", target="GT2_20T_Pulley"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn9_clean(length_mm: float, carriage_x: float, block_type: str, out_name: str) -> Path:
    out = PARTS_DIR / out_name
    blen = 28.9 if block_type == "C" else 39.9
    x0, x1 = carriage_x - 0.5 * blen, carriage_x + 0.5 * blen
    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_MGN9{block_type}", parent="root", activate=True, grounded=True),
        *box_cmds(f"MGN9_Rail_{block_type}", 0.0, length_mm, -4.5, 4.5, 0.0, 6.5, color=COL_STEEL_RAIL),
        *box_cmds(f"MGN9{block_type}_Carriage", x0, x1, -10.0, 10.0, 1.8, 10.0, color=COL_MGN_BLOCK),
        *box_cmds(
            f"MGN9{block_type}_RailGroove",
            x0 - 0.5, x1 + 0.5, -4.6, 4.6, 1.5, 6.6,
            op="cut", target=f"MGN9{block_type}_Carriage",
        ),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn12_z_clean(z_carr_center: float, rail_len: float = 300.0) -> Path:
    out = PARTS_DIR / "00_ref_mgn12h_280.sc"
    z0, z1 = z_carr_center - 22.7, z_carr_center + 22.7
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_MGN12H_Z", parent="root", activate=True, grounded=True),
        *box_cmds("MGN12_Rail", -6.0, 6.0, 0.0, 8.0, 0.0, rail_len, color=COL_STEEL_RAIL),
        *box_cmds("MGN12H_Carriage", -13.5, 13.5, 2.5, 13.0, z0, z1, color=COL_MGN_BLOCK),
        *box_cmds("MGN12H_RailGroove", -6.1, 6.1, 2.0, 8.1, z0 - 0.5, z1 + 0.5, op="cut", target="MGN12H_Carriage"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_chc_xl_complete() -> Path:
    """CHC XL + Off-the-Shelf 21 mm Plated-Copper Volcano Nozzle (13.5 mm exposed + slim Ø7.5 mm copper thermal sleeve!)."""
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    s = NOZ_SHIFT  # +6.0 mm shift along lz vs 7.5 mm AP3X
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL", parent="root", activate=True, grounded=True),
        # 21 mm Plated-Copper Volcano nozzle (7.5 mm threaded inside CHC XL -> 13.5 mm slim exposed reach!)
        *frustum_z_cmds("CHC_Volcano_Cone", 0, 0, 0.9, 5.4, 0.0, 4.8, color=COL_COPPER),
        *cyl_z_cmds("CHC_Volcano_Hex", 0, 0, 6.8, 4.8, 7.6, op="join", target="CHC_Volcano_Cone"),
        # Slim Ø7.5 mm plated-copper thermal sleeve / jam-nut over exposed 6 mm M6 thread (dT_tip = only 5.3 C!)
        *cyl_z_cmds("CHC_Cu_ThermalSleeve", 0, 0, 7.5, 7.6, 13.5, op="join", target="CHC_Volcano_Cone"),
        *box_cmds("CHC_CopperCore", -4.2, 4.0, -4.3, 4.3, 7.5 + s, 50.0 + s, color=COL_NICKEL_CU),
        *box_cmds("CHC_CeramicMCH", 4.0, 6.2, -3.8, 3.8, 9.0 + s, 47.0 + s, color=COL_CERAMIC),
    ]
    for idx, (zc0, zc1) in enumerate([(11.5 + s, 19.5 + s), (24.0 + s, 32.0 + s), (36.5 + s, 44.5 + s)], start=1):
        cname = f"CHC_Clip{idx}"
        cmds.extend([
            *box_cmds(cname, 6.22, 6.72, -4.65, 4.65, zc0, zc1, color=COL_STEEL_RAIL),
            *box_cmds(f"{cname}_ArmL", 3.2, 6.22, -4.65, -4.32, zc0, zc1, op="join", target=cname),
            *box_cmds(f"{cname}_ArmR", 3.2, 6.22, 4.32, 4.65, zc0, zc1, op="join", target=cname),
        ])
    cmds.extend([
        *box_cmds("CHC_SiliconeSock", -5.4, 7.9, -5.5, 5.5, 7.5 + s, 48.5 + s, color=COL_SOCK, opacity=0.40),
        *box_cmds("CHC_SockCavity", -4.25, 6.78, -4.70, 4.70, 7.4 + s, 48.6 + s, op="cut", target="CHC_SiliconeSock"),
        *box_cmds("CHC_WireLeadA_Stub", 6.22, 14.6, -2.8, -1.0, 48.6 + s, 50.4 + s, color=COL_WIRE_RED),
        *cyl_z_cmds("CHC_WireLeadA_Up", 14.6, -1.9, 1.8, 50.4 + s, 69.0 + s, op="join", target="CHC_WireLeadA_Stub"),
        *box_cmds("CHC_WireLeadB_Stub", 6.22, 14.6, 1.0, 2.8, 48.6 + s, 50.4 + s, color=COL_CERAMIC),
        *cyl_z_cmds("CHC_WireLeadB_Up", 14.6, 1.9, 1.8, 50.4 + s, 69.0 + s, op="join", target="CHC_WireLeadB_Stub"),
        *cyl_z_cmds("CHC_Heatbreak", 0, 0, 6.0, 50.0 + s, 53.5 + s, color=COL_COPPER),
        *cyl_z_cmds("CHC_Heatsink", 0, 0, 12.0, 53.5 + s, 67.2 + s, color=COL_ALUM_SCS),
    ])
    for idx, zf in enumerate([54.5 + s, 57.5 + s, 60.5 + s, 63.5 + s, 66.0 + s]):
        cmds.extend(cyl_z_cmds(f"CHC_Fin{idx}", 0, 0, 22.0, zf, zf + 1.2, op="join", target="CHC_Heatsink"))
    cmds.extend([
        *cyl_z_cmds("CHC_TopFlange", 0, 0, 22.0, 67.2 + s, 69.2 + s, op="join", target="CHC_Heatsink"),
        *[c for idx, (bx, by) in enumerate([(8.0, 0.0), (0.0, 8.0), (-8.0, 0.0), (0.0, -8.0)])
          for c in cyl_z_cmds(f"CHC_Bolt{idx}", bx, by, 3.8, 75.75 + s, 78.2 + s, color=COL_STEEL_RAIL)],
        *cyl_z_cmds("CHC_PTFE_Collet", 0, 0, 9.0, 75.75 + s, 81.5 + s, color=COL_COPPER),
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_fan_2510() -> Path:
    out = PARTS_DIR / "00_ref_fan_2510.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Fan_2510", parent="root", activate=True, grounded=True),
        *box_cmds("Fan2510_Frame", -12.5, 12.5, -12.5, 12.5, 0.0, 10.0, color=COL_ASA_DARK),
        *cyl_z_cmds("Fan2510_BoreCut", 0, 0, 21.5, -0.5, 10.5, op="cut", target="Fan2510_Frame"),
        *cyl_z_cmds("Fan2510_Hub", 0, 0, 10.5, 1.0, 9.0, color=COL_ASA_MID),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_central_elec_deck() -> Path:
    """Removable Central Under-Bed Electronics Deck (Z = -81 .. -35 mm, cleanly beneath stationary bed spider Z=-28.45!):
      - Mean Well LRS-600-24 (215 x 115 x 30 mm) 24V 600W PSU
      - Raspberry Pi 4 (85 x 56 x 18 mm) running 4x Klipper instances
      - 40A AC Bed SSR (62 x 45 x 24 mm) + ADS1220 Load-Cell ADC breakout (24 x 20 mm)
    """
    out = PARTS_DIR / "00_ref_central_elec_deck.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Central_Electronics_Deck", parent="root", activate=True, grounded=True),
        # Removable flat aluminum/ASA drop-down service tray (230 x 230 x 3 mm, Z = -82 .. -79)
        *box_cmds("ElecTray_BasePlate", -118.0, 118.0, -118.0, 118.0, BASE_Z_FLOOR, BASE_Z_FLOOR + 3.0, color=COL_ASA_MID),
        # Mean Well LRS-600-24 (215 x 115 x 30 mm) along South half (Y = -112 .. +3, Z = -79 .. -49)
        *box_cmds("PSU_LRS600_24", -107.5, 107.5, -112.0, 3.0, BASE_Z_FLOOR + 3.0, BASE_Z_FLOOR + 33.0, color=COL_PSU_ALUM),
        # Raspberry Pi 4 host SBC (85 x 56 x 18 mm) on North-West side (X = -104 .. -19, Y = 22 .. 78, Z = -79 .. -61)
        *box_cmds("Host_RPi4_PCB", -104.0, -19.0, 22.0, 78.0, BASE_Z_FLOOR + 3.0, BASE_Z_FLOOR + 21.0, color=COL_PCB_GREEN),
        # 40A AC Bed SSR + heatsink (62 x 45 x 26 mm) on North-East side (X = 12 .. 74, Y = 22 .. 67, Z = -79 .. -53)
        *box_cmds("Bed_AC_SSR_40A", 12.0, 74.0, 22.0, 67.0, BASE_Z_FLOOR + 3.0, BASE_Z_FLOOR + 29.0, color=COL_ASA_DARK),
        # Shielded ADS1220 24-bit SPI Load-Cell ADC module (26 x 22 x 8 mm) right near bed center (X = 82 .. 108, Y = 30 .. 52)
        *box_cmds("ADC_ADS1220_Board", 82.0, 108.0, 30.0, 52.0, BASE_Z_FLOOR + 3.0, BASE_Z_FLOOR + 11.0, color=COL_ASA_ACCENT),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 1. 2-PIECE INTERLOCKING 3D-PRINTED PPA-CF CROSSING + 26-DEG SADDLE + OVERHEAD CPAP!
# ==============================================================================

def build_toolhead_lower_saddle() -> Path:
    out = PARTS_DIR / "01_toolhead_custom.sc"
    th = math.radians(TILT_DEG)
    ct, st = math.cos(th), math.sin(th)

    def w2l(d_xy: float, wz: float) -> Tuple[float, float]:
        r = math.sqrt(2.0) * (d_xy - TIP_NOMINAL[0])
        h = wz - TIP_NOMINAL[2]
        return (r * ct - h * st, r * st + h * ct)

    s = NOZ_SHIFT  # +6.0 mm shift along lz for 13.5 mm Volcano copper reach!
    # Compact 30-deg triangulated pyramid rising from Goliath seat (lz=77.25) straight to Lower PPA-CF Deck (Z=113.95)!
    p_seat_in = (-13.2, 71.25 + s)
    p_seat_out = (14.4, 71.25 + s)
    p_mid_out = (-21.5, 82.8)
    p_top_out = w2l(15.0, CZ_LOW_BOT - 0.05)
    p_top_in = w2l(9.5, CZ_LOW_BOT - 0.05)

    saddle_outer_xz = [p_seat_in, p_seat_out, p_mid_out, p_top_out, p_top_in]

    w_bot_in = (-8.2, 75.7 + s)
    w_bot_out = (12.0, 75.7 + s)
    w_mid_out = w2l(22.0, CZ_LOW_BOT - 5.0)
    w_top_in = w2l(13.5, CZ_LOW_BOT - 5.0)
    window_cut_xz = [w_bot_in, w_bot_out, w_mid_out, w_top_in]

    # Snap-on twin-cheek CPAP nozzle tips aimed right below the 13.5 mm Volcano cone (zero collision w/ adjacent heads!)
    cheek_l_secs = [
        (10.5, 10.2, 12.8, -13.5, -8.8),
        (28.0, 12.2, 21.5, -14.0, -9.2),
        (46.5 + s, 14.5, 24.5, -14.0, -9.2),
    ]
    cheek_r_secs = [
        (10.5, 10.2, 12.8, 8.8, 13.5),
        (28.0, 12.2, 21.5, 9.2, 14.0),
        (46.5 + s, 14.5, 24.5, 9.2, 14.0),
    ]

    # Sleek contoured integrated CPAP plenum duct hugging the -ly flank beside the 2510 fan!
    m_sad = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=0.0)
    bx0, by0 = CX_NOM + CPAP_BARB_DX, CY_NOM + CPAP_BARB_DY
    dx_b, dy_b, dz_b = bx0 - m_sad[3], by0 - m_sad[7], (CZ_LOW_BOT - 0.05) - m_sad[11]
    b_lx = m_sad[0] * dx_b + m_sad[4] * dy_b + m_sad[8] * dz_b
    b_ly = m_sad[1] * dx_b + m_sad[5] * dy_b + m_sad[9] * dz_b
    plenum_secs = [
        (46.60 + s, 14.5, 23.5, -18.2, -12.8),                    # +0.15 mm clean interface above TH_CPAP_PlenumEar!
        (60.0 + s,  14.5, 23.5, -18.2, -12.8),                    # Hugs neatly beside 2510 fan (ly=-12.5..+12.5)!
        (70.2 + s,   1.5, 10.5, -17.8, -12.6),                    # Curves behind heatsink top cleanly below Lower Z-Truss (Z=86)!
        (77.2 + s, -25.5, -17.0, -12.0, -6.5),                    # Tucks cleanly clear of integral 2 mm Al rail shelf (X=31.0)!
        (81.4 + s,  b_lx - 4.2, b_lx + 4.2, b_ly - 4.2, b_ly + 4.2),  # Fuses into TH_PACF_Pyramid right beneath Lower_CPAP_Port!
    ]

    cmds: List[sc.Cmd] = [
        sc.new_component("Toolhead_Custom", parent="root", activate=True, grounded=True),

        # 1. Tiny FLAT 2 mm SendCutSend 6061-T6 Thermal Isolation Ring (Ø24 mm, ZERO bends!)
        *cyl_z_cmds("TH_SCS_ThermalRing", 0.0, 0.0, 24.0, 69.2 + s, 71.2 + s, color=COL_ALUM_SCS),
        *cyl_z_cmds("TH_ThermalRing_Bore", 0.0, 0.0, 10.4, 68.5 + s, 72.0 + s, op="cut", target="TH_SCS_ThermalRing"),

        # 2. MONOLITHIC LOWER PPA-CF SADDLE + SLEEK CONTOURED SIDE CPAP PLENUM
        *cyl_z_cmds("TH_PACF_Saddle", 0.0, 0.0, 26.5, 51.0 + s, 69.1 + s, color=COL_PACF_LOWER),
        *box_cmds("TH_PACF_FanShroud", 4.0, 14.5, -12.5, 12.5, 51.0 + s, 69.1 + s, op="join", target="TH_PACF_Saddle"),
        *box_cmds("TH_PACF_FanBackWall", 12.2, 14.5, -12.5, 12.5, 51.0 + s, 76.0 + s, op="join", target="TH_PACF_Saddle"),
        *poly_y_cmds("TH_PACF_Pyramid", saddle_outer_xz, -11.5, 11.5, radii=0.0, op="join", target="TH_PACF_Saddle"),
        *rect_loft_z_cmds("TH_PACF_CPAPPlenum", plenum_secs, op="join", target="TH_PACF_Saddle"),
        *cyl_z_cmds("TH_Saddle_HSBore", 0.0, 0.0, 22.5, 50.5 + s, 69.5 + s, op="cut", target="TH_PACF_Saddle"),
        *cyl_z_cmds("TH_Saddle_ColletBore", 0.0, 0.0, 10.4, 70.5 + s, 77.0 + s, op="cut", target="TH_PACF_Saddle"),
        *cyl_x_cmds("TH_Saddle_FanAirCut", 9.0, 15.5, 0.0, 63.5 + s, 20.5, op="cut", target="TH_PACF_Saddle"),
        *poly_y_cmds("TH_Saddle_WrenchWindow", window_cut_xz, -8.2, 8.2, radii=0.0, op="cut", target="TH_PACF_Saddle"),
        *box_cmds("TH_Saddle_WireSlot", 4.0, 16.0, 6.5, 14.5, 50.0 + s, 70.0 + s, op="cut", target="TH_PACF_Saddle"),

        # 3. MODULAR SNAP-ON ORANGE TWIN-CHEEK CPAP NOZZLE TIPS (flush -ly inlet ear!)
        *rect_loft_z_cmds("TH_CPAP_Duct", cheek_l_secs, color=COL_ASA_ACCENT),
        *rect_loft_z_cmds("TH_CPAP_CheekR", cheek_r_secs, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_Manifold", 14.5, 24.5, -14.0, 14.0, 28.0 + s, 46.45 + s, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_PlenumEar", 14.5, 23.5, -18.2, -13.5, 36.0 + s, 46.45 + s, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_MountTab", 14.5, 24.0, -12.0, 6.2, 46.45 + s, 50.95 + s, op="join", target="TH_CPAP_Duct"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_crossing_2piece_and_umbilicals(cx_w: float, cy_w: float, build_full_hose: bool = True) -> Tuple[Path, Path, Path, Path, Path]:
    tip_x, tip_y = cx_w - D_CROSS, cy_w - D_CROSS
    barb_x, barb_y = cx_w + CPAP_BARB_DX, cy_w + CPAP_BARB_DY
    ptfe_x, ptfe_y = cx_w + PTFE_DX, cy_w + PTFE_DY

    # Generous single-connected-body 2-Piece Interlocking PPA-CF Crossing footprint:
    # >= 2.5 mm solid rim around ALL bores (Ø15 CPAP barb, Ø7.6 PTFE bore, 4x M3 bolts, 2x ADXL345 bosses) -> NEVER splits!
    cross_pts = [
        (cx_w + 10.2, cy_w + 10.2),     # NE corner clears slim +10.5 mm side-mounted 10x22 CF tubes!
        (cx_w - 10.2, cy_w + 10.2),
        (cx_w - 10.2, cy_w + 17.5),     # NW bottom-up clamping ear B2 (-13.5, +13.5)
        (cx_w - 17.5, cy_w + 17.5),
        (cx_w - 21.5, cy_w + 8.0),      # Broad West flank hosting ADXL345 bosses (-17.5, -2.5/+4.5)
        (cx_w - 29.5, cy_w - 6.0),      # Generous collar cradling Ø7.6 PTFE bore (-23.0, -11.5)
        (cx_w - 29.5, cy_w - 17.5),
        (cx_w - 27.0, cy_w - 32.0),     # Generous collar cradling Ø15.0 overhead CPAP barb (-18.0, -23.5)
        (cx_w - 9.5,  cy_w - 32.0),
        (cx_w - 1.5,  cy_w - 22.0),     # South top-down clamping ear B3 (-5.5, -18.0)
        (cx_w + 17.5, cy_w - 17.5),     # SE top-down clamping ear B1 (+13.5, -13.5)
        (cx_w + 17.5, cy_w - 10.2),
        (cx_w + 10.2, cy_w - 10.2),
    ]
    clamp_bolts = [
        (-BOLT_XY, -BOLT_XY, "top"),    # B0: 100% open top & bottom!
        (BOLT_XY,  -BOLT_XY, "top"),    # B1: 100% open top (clears UpperCF @ Y>=+10.5)!
        (-BOLT_XY,  BOLT_XY, "bottom"), # B2: 100% open bottom (clears LowerCF @ X>=+10.5)!
        (-5.5,     -18.0,    "top"),    # B3: 100% open top (clamps front Upper_WrapLip_F, clear of barb & bolts!)
    ]

    # --- 1. LOWER PPA-CF CROSSING HALF (Z = 109.0 .. 114.0 mm) ---
    p_low = PARTS_DIR / "01_crossing_lower_pacf.sc"
    low_cmds: List[sc.Cmd] = [
        sc.new_component("Crossing_Lower_PACF", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_Lower_Deck", cross_pts, CZ_LOW_BOT, CZ_SPLIT - 0.05, radii=1.5, color=COL_PACF_LOWER),
        *box_cmds("Lower_WrapLip_L", cx_w - 12.2, cx_w - 10.1, cy_w - 10.0, cy_w + 10.0, CZ_LOW_BOT - 3.5, CZ_LOW_BOT, op="join", target="Crossing_Lower_Deck"),
        *cyl_z_cmds("Lower_CPAP_Port", barb_x, barb_y, 11.5, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, op="cut", target="Crossing_Lower_Deck"),
        *cyl_z_cmds("Lower_PTFE_Hole", ptfe_x, ptfe_y, 7.6, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, op="cut", target="Crossing_Lower_Deck"),
    ]
    for idx, (bx, by, _dir) in enumerate(clamp_bolts):
        low_cmds.extend(cyl_z_cmds(f"Lower_ClampHole{idx}", cx_w + bx, cy_w + by, 3.4, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, op="cut", target="Crossing_Lower_Deck"))
    sc.run_script(low_cmds, save_file=p_low, force_overwrite=True)

    # --- 2. UPPER PPA-CF CROSSING HALF (Z = 114.0 .. 119.0 mm) + OVERHEAD Ø15 CPAP BARB + 4x OPEN M3 BOLTS ---
    p_up = PARTS_DIR / "01_crossing_upper_pacf.sc"
    up_cmds: List[sc.Cmd] = [
        sc.new_component("Crossing_Upper_PACF", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_Upper_Deck", cross_pts, CZ_SPLIT + 0.05, CZ_UP_TOP, radii=1.5, color=COL_PACF_UPPER),
        *box_cmds("Upper_WrapLip_F", cx_w - 10.0, cx_w + 10.0, cy_w - 12.2, cy_w - 10.1, CZ_UP_TOP, CZ_UP_TOP + 3.5, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_CPAP_Barb", barb_x, barb_y, 15.0, CZ_UP_TOP, CZ_UP_TOP + 18.0, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_CPAP_Bore", barb_x, barb_y, 11.5, CZ_SPLIT - 0.5, CZ_UP_TOP + 19.0, op="cut", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_PTFE_Hole", ptfe_x, ptfe_y, 7.6, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, op="cut", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("ADXL_Boss1", cx_w - 17.5, cy_w - 2.5, 4.2, CZ_UP_TOP, CZ_UP_TOP + 2.5, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("ADXL_Boss2", cx_w - 17.5, cy_w + 4.5, 4.2, CZ_UP_TOP, CZ_UP_TOP + 2.5, op="join", target="Crossing_Upper_Deck"),
    ]
    for idx, (bx, by, bdir) in enumerate(clamp_bolts):
        ux, uy = cx_w + bx, cy_w + by
        up_cmds.extend(cyl_z_cmds(f"Upper_ClampHole{idx}", ux, uy, 3.4, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, op="cut", target="Crossing_Upper_Deck"))
        if bdir == "top":
            up_cmds.extend([
                *cyl_z_cmds(f"Crossing_M3_Bolt{idx}", ux, uy, 5.4, CZ_UP_TOP + 0.05, CZ_UP_TOP + 3.05, color=COL_STEEL_RAIL),
                *cyl_z_cmds(f"Crossing_M3_Shank{idx}", ux, uy, 2.9, CZ_LOW_BOT, CZ_UP_TOP + 0.05, op="join", target=f"Crossing_M3_Bolt{idx}"),
            ])
        else:
            up_cmds.extend([
                *cyl_z_cmds(f"Crossing_M3_Bolt{idx}", ux, uy, 5.4, CZ_LOW_BOT - 3.05, CZ_LOW_BOT - 0.05, color=COL_STEEL_RAIL),
                *cyl_z_cmds(f"Crossing_M3_Shank{idx}", ux, uy, 2.9, CZ_LOW_BOT - 0.05, CZ_UP_TOP, op="join", target=f"Crossing_M3_Bolt{idx}"),
            ])
    sc.run_script(up_cmds, save_file=p_up, force_overwrite=True)

    # --- 3. SMOOTH CURVED Ø4 mm BOWDEN PTFE TUBE (3-station straight vertical bore pass + aims smoothly toward NE extruder!) ---
    p_ptfe = PARTS_DIR / "01_toolhead_ptfe.sc"
    m_th = tilted_hotend_matrix((tip_x, tip_y, TIP_NOMINAL[2]), clock_deg=0.0)
    c_start = apply_mat(m_th, (0.0, 0.0, 84.2 + NOZ_SHIFT))
    # Anchor upper PTFE curve gently toward NE corner Bowden extruder (185, 185) so it never crosses N/E leadscrews at outer stroke!
    ptfe_mid_x = min(ptfe_x + 14.0, 175.0)
    ptfe_mid_y = min(ptfe_y + 24.0, 175.0)
    ptfe_end_x = 0.65 * ptfe_x + 0.35 * 195.0
    ptfe_end_y = 0.65 * ptfe_y + 0.35 * 195.0
    ptfe_secs = [
        (c_start[2],         c_start[0],     c_start[1],     4.0),
        (101.0,              tip_x + 23.5,   tip_y + 25.0,   4.0),
        (107.0,              tip_x + 15.5,   tip_y + 23.0,   4.0),
        (CZ_LOW_BOT - 0.5,   ptfe_x,         ptfe_y,         4.0),
        (CZ_SPLIT,           ptfe_x,         ptfe_y,         4.0),
        (CZ_UP_TOP + 1.5,    ptfe_x,         ptfe_y,         4.0),
        (Z_UP_RAIL_TOP + 6., ptfe_x + 1.0,   ptfe_y + 1.0,   4.0),
        (Z_UP_CF_TOP + 24.0, ptfe_mid_x,     ptfe_mid_y,     4.0),
        (Z_UP_CF_TOP + 90.0, ptfe_end_x,     ptfe_end_y,     4.0),
    ]
    sc.run_script([
        sc.new_component("Toolhead_PTFE", parent="root", activate=True, grounded=True),
        *circle_loft_z_cmds("CHC_PTFE_Tube", ptfe_secs, color=COL_PTFE),
    ], save_file=p_ptfe, force_overwrite=True)

    # --- 4. MIRRORED OVERHEAD Ø15 mm CORRUGATED CPAP UMBILICAL HOSES (Q1 & Q2 -> North Y-Manifold @ Y=214; reused 180 deg for Q3/Q4!) ---
    p_hose_q1 = PARTS_DIR / "01_cpap_hose_q1.sc"
    p_hose_q2 = PARTS_DIR / "01_cpap_hose_q2.sc"
    if build_full_hose:
        q1_secs = [
            (CZ_UP_TOP + 18.2,  barb_x,        barb_y,        15.5),
            (CZ_UP_TOP + 49.0,  barb_x + 9.4,  barb_y + 14.9, 15.5),
            (CZ_UP_TOP + 96.0,  34.0,          88.0,          15.5),
            (CZ_UP_TOP + 143.0, 36.0,          158.0,         15.5),
            (TOWER_Z_TOP - 8.2, 36.0,          214.0,         15.5),
        ]
        # Q2 barb = rot_z(+90 deg) of Q1 barb = (-barb_y, +barb_x); routes cleanly into North Y-Manifold Left port (-36, +214)!
        q2_bx, q2_by = -barb_y, barb_x
        q2_secs = [
            (CZ_UP_TOP + 18.2,  q2_bx,         q2_by,         15.5),
            (CZ_UP_TOP + 49.0,  q2_bx - 10.9,  q2_by + 15.4,  15.5),
            (CZ_UP_TOP + 96.0,  -30.0,         88.0,          15.5),
            (CZ_UP_TOP + 143.0, -35.0,         158.0,         15.5),
            (TOWER_Z_TOP - 8.2, -36.0,         214.0,         15.5),
        ]
    else:
        q1_secs = [
            (CZ_UP_TOP + 18.2, barb_x,       barb_y,        15.5),
            (CZ_UP_TOP + 48.0, barb_x + 6.0, barb_y + 12.0, 15.5),
            (CZ_UP_TOP + 80.0, barb_x + 14.0, barb_y + 32.0, 15.5),
        ]
        q2_secs = q1_secs
    sc.run_script([
        sc.new_component("CPAP_Overhead_Hose_Q1", parent="root", activate=True, grounded=True),
        *circle_loft_z_cmds("CPAP_Hose_Q1", q1_secs, color=COL_CPAP_HOSE),
    ], save_file=p_hose_q1, force_overwrite=True)
    if build_full_hose:
        sc.run_script([
            sc.new_component("CPAP_Overhead_Hose_Q2", parent="root", activate=True, grounded=True),
            *circle_loft_z_cmds("CPAP_Hose_Q2", q2_secs, color=COL_CPAP_HOSE),
        ], save_file=p_hose_q2, force_overwrite=True)
    return p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2


def build_top_cpap_manifold() -> Path:
    """Printed orange Y-splitter plenum mounted cleanly atop North/South top beams (Y=214 ports -> +1 mm clear of TopBeam @ Y=224!)."""
    out = PARTS_DIR / "01_cpap_top_manifold.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Top_YManifold", parent="root", activate=True, grounded=True),
        # Upper plenum bridge sits cleanly above TopBeam (Z >= 310.2) spanning from ports (Y=206) out to WS7040 blower (Y=239)!
        *box_cmds("CPAP_Y_Body", -44.0, 44.0, 206.0, FRAME_OUT - 1.0, TOWER_Z_TOP + 0.2, TOWER_Z_TOP + 22.0, color=COL_ASA_ACCENT),
        # Twin downward hose ports at (+-36, 214) -> maxY = 214+9 = 223.0 < 224.0 (+1.0 mm CLEAR of Q1_TopBeam_N!)
        *cyl_z_cmds("CPAP_Y_PortR", 36.0, 214.0, 18.0, TOWER_Z_TOP - 8.0, TOWER_Z_TOP + 18.0, op="join", target="CPAP_Y_Body"),
        *cyl_z_cmds("CPAP_Y_PortL", -36.0, 214.0, 18.0, TOWER_Z_TOP - 8.0, TOWER_Z_TOP + 18.0, op="join", target="CPAP_Y_Body"),
        *cyl_z_cmds("CPAP_Y_BoreR", 36.0, 214.0, 13.0, TOWER_Z_TOP - 9.0, TOWER_Z_TOP + 12.0, op="cut", target="CPAP_Y_Body"),
        *cyl_z_cmds("CPAP_Y_BoreL", -36.0, 214.0, 13.0, TOWER_Z_TOP - 9.0, TOWER_Z_TOP + 12.0, op="cut", target="CPAP_Y_Body"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def sheet_ztruss_lower_y_cmds(name: str, cx_w: float, y0: float, y1: float, include_root_tab: bool = True, n_win: int = 6) -> List[sc.Cmd]:
    """1-Piece SendCutSend Bent 2.0 mm 5052-H32 Al Tapered Z-Truss Stiffener (Lower Y-Arm):
      - Integral flat 2.0 mm MGN9 rail shelf (X = cx-4.5 .. cx+12.5, Z = Z_LOW_RAIL_BOT-2 .. Z_LOW_RAIL_BOT)
      - 90-deg bent vertical web (X = cx+10.5 .. cx+12.5, Z = Z_LOW_CF_BOT .. Z_LOW_RAIL_BOT, H=18 mm) w/ laser-cut truss windows
      - 90-deg bent tapered bottom return flange (Z = Z_LOW_CF_BOT .. Z_LOW_CF_BOT+2, tapers +17.5 -> +21.0 mm!)
      - Integral 90-deg folded root mounting flange at Y = y1 .. y1+2.0 bolting straight onto outer vertical MGN9H carriage!
    """
    t = STIFF_T
    web_x0, web_x1 = cx_w + CF_OFFSET_IN, cx_w + CF_OFFSET_IN + t
    flange_pts = [
        (web_x0, y0),
        (cx_w + STIFF_TIP_OUT, y0),
        (cx_w + STIFF_ROOT_OUT, y1),
        (web_x0, y1),
    ]
    cmds: List[sc.Cmd] = [
        *box_cmds(name, cx_w - 4.5, web_x1, y0, y1, Z_LOW_RAIL_BOT - t, Z_LOW_RAIL_BOT, color=COL_ALUM_SCS),
        *box_cmds(f"{name}_Web", web_x0, web_x1, y0, y1, Z_LOW_CF_BOT, Z_LOW_RAIL_BOT - t + 0.1, op="join", target=name),
        *poly_z_cmds(f"{name}_BotFlange", flange_pts, Z_LOW_CF_BOT, Z_LOW_CF_BOT + t, radii=0.0, op="join", target=name),
    ]
    if include_root_tab:
        cmds.extend(box_cmds(
            f"{name}_RootTab",
            cx_w - 10.0, cx_w + STIFF_ROOT_OUT,
            y1, y1 + t,
            Z_LOW_CF_BOT, Z_LOW_RAIL_BOT + 4.0,
            op="join", target=name,
        ))
    # Laser-cut lightening truss windows along the 18 mm vertical web (3.5 mm top/bottom chords, 6 mm web posts!)
    span = (y1 - y0) - 18.0
    if n_win > 0 and span > 20.0:
        pitch = span / n_win
        win_len = max(8.0, pitch - 7.0)
        for i in range(n_win):
            wy0 = y0 + 9.0 + i * pitch
            wy1 = wy0 + win_len
            cmds.extend(box_cmds(
                f"{name}_TrussWin{i}",
                web_x0 - 1.0, web_x1 + 1.0,
                wy0, wy1,
                Z_LOW_CF_BOT + 3.5, Z_LOW_RAIL_BOT - 3.5,
                op="cut", target=name,
            ))
    return cmds


def sheet_ztruss_upper_x_cmds(name: str, cy_w: float, x0: float, x1: float, include_root_tab: bool = True, n_win: int = 6) -> List[sc.Cmd]:
    """EXACT 180-deg flipped twin of Lower Y-Arm (same SendCutSend part number across all 8 arms!)."""
    t = STIFF_T
    web_y0, web_y1 = cy_w + CF_OFFSET_IN, cy_w + CF_OFFSET_IN + t
    flange_pts = [
        (x0, web_y0),
        (x1, web_y0),
        (x1, cy_w + STIFF_ROOT_OUT),
        (x0, cy_w + STIFF_TIP_OUT),
    ]
    cmds: List[sc.Cmd] = [
        *box_cmds(name, x0, x1, cy_w - 4.5, web_y1, Z_UP_RAIL_TOP, Z_UP_RAIL_TOP + t, color=COL_ALUM_SCS),
        *box_cmds(f"{name}_Web", x0, x1, web_y0, web_y1, Z_UP_RAIL_TOP + t - 0.1, Z_UP_CF_TOP, op="join", target=name),
        *poly_z_cmds(f"{name}_TopFlange", flange_pts, Z_UP_CF_TOP - t, Z_UP_CF_TOP, radii=0.0, op="join", target=name),
    ]
    if include_root_tab:
        cmds.extend(box_cmds(
            f"{name}_RootTab",
            x1, x1 + t,
            cy_w - 10.0, cy_w + STIFF_ROOT_OUT,
            Z_UP_RAIL_TOP - 4.0, Z_UP_CF_TOP,
            op="join", target=name,
        ))
    span = (x1 - x0) - 18.0
    if n_win > 0 and span > 20.0:
        pitch = span / n_win
        win_len = max(8.0, pitch - 7.0)
        for i in range(n_win):
            wx0 = x0 + 9.0 + i * pitch
            wx1 = wx0 + win_len
            cmds.extend(box_cmds(
                f"{name}_TrussWin{i}",
                wx0, wx1,
                web_y0 - 1.0, web_y1 + 1.0,
                Z_UP_RAIL_TOP + 3.5, Z_UP_CF_TOP - 3.5,
                op="cut", target=name,
            ))
    return cmds


def build_asm_toolhead_detail() -> Path:
    out = CAD_DIR / "asm_toolhead_detail.sc"
    p_low, p_up, p_ptfe, p_hose_stub, _ = build_crossing_2piece_and_umbilicals(CX_NOM, CY_NOM, build_full_hose=False)

    m_saddle = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=0.0)
    m_chc = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=MELTZONE_CLOCK_DEG)
    m_fan_world = matmul(m_saddle, rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5 + NOZ_SHIFT))

    p_xrails_snip = PARTS_DIR / "01_toolhead_crossing_snippet.sc"
    sc.run_script([
        sc.new_component("Crossing_Rails_Snippet", parent="root", activate=True, grounded=True),
        *box_cmds("Snip_LowerMGN9", CX_NOM - 4.5, CX_NOM + 4.5, CANT_TIP, CX_NOM + 50.0, Z_LOW_RAIL_BOT, Z_LOW_RAIL_BOT + 6.5, color=COL_STEEL_RAIL),
        *box_cmds("Snip_LowerBlock", CX_NOM - 10.0, CX_NOM + 10.0, CY_NOM - 14.45, CY_NOM + 14.45, Z_LOW_RAIL_BOT + 1.8, CZ_LOW_BOT, color=COL_MGN_BLOCK),
        *box_cmds("Snip_LowerBlockCut", CX_NOM - 4.6, CX_NOM + 4.6, CY_NOM - 15.0, CY_NOM + 15.0, Z_LOW_RAIL_BOT + 1.5, Z_LOW_RAIL_BOT + 6.6, op="cut", target="Snip_LowerBlock"),
        *sheet_ztruss_lower_y_cmds("Snip_LowerSheetStiff", CX_NOM, CANT_TIP, CX_NOM + 50.0, include_root_tab=False, n_win=3),
        *box_cmds("Snip_UpperMGN9", CANT_TIP, CX_NOM + 50.0, CY_NOM - 4.5, CY_NOM + 4.5, Z_UP_RAIL_TOP - 6.5, Z_UP_RAIL_TOP, color=COL_STEEL_RAIL),
        *box_cmds("Snip_UpperBlock", CX_NOM - 14.45, CX_NOM + 14.45, CY_NOM - 10.0, CY_NOM + 10.0, CZ_UP_TOP, Z_UP_RAIL_TOP - 1.8, color=COL_MGN_BLOCK),
        *box_cmds("Snip_UpperBlockCut", CX_NOM - 15.0, CX_NOM + 15.0, CY_NOM - 4.6, CY_NOM + 4.6, Z_UP_RAIL_TOP - 6.6, Z_UP_RAIL_TOP - 1.5, op="cut", target="Snip_UpperBlock"),
        *sheet_ztruss_upper_x_cmds("Snip_UpperSheetStiff", CY_NOM, CANT_TIP, CX_NOM + 50.0, include_root_tab=False, n_win=3),
    ], save_file=p_xrails_snip, force_overwrite=True)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(PARTS_DIR / "01_toolhead_custom.sc", name="Toolhead_Custom", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=m_fan_world),
        sc.insert_design(p_low, name="Crossing_Lower_PACF", parent=0),
        sc.insert_design(p_up, name="Crossing_Upper_PACF", parent=0),
        sc.insert_design(p_ptfe, name="Toolhead_PTFE", parent=0),
        sc.insert_design(p_hose_stub, name="CPAP_Hose_Stub", parent=0),
        sc.insert_design(p_xrails_snip, name="Crossing_Rails_Ref", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="Benchy_Layer20_Ref", parent=0),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 2. COMPACT 480x480 mm FRAME + SIDE-ACCESS SKR PICO CARTRIDGE BAY + 3-POINT CORNER Z
# ==============================================================================

def build_quad_structure_v3_1(cx_w: float = CX_NOM, cy_w: float = CY_NOM) -> Path:
    out = PARTS_DIR / "01_quad_structure.sc"

    c_cut = 2.0 * CORNER_LG_CHAMFER_XY - WALL_OUT   # 205.08 mm
    lg_outer_pts = [
        (4.0, WALL_IN), (WALL_IN, WALL_IN), (WALL_IN, 4.0),
        (WALL_OUT, 4.0), (WALL_OUT, c_cut), (c_cut, WALL_OUT), (4.0, WALL_OUT),
    ]
    # Compact 16 mm frame post / NE corner tower with exact 45-deg rail datum face at X+Y = 2 * CORNER_RAIL_BASE_XY (438.0)!
    tower_pts = [
        (FRAME_OUT, FRAME_OUT),         # (240, 240)
        (206.0, FRAME_OUT),             # (206, 240)
        (206.0, 232.0),                 # (206, 232) -> 206+232 = 438.0! (36.8 mm wide 45-deg rail flat!)
        (232.0, 206.0),
        (FRAME_OUT, 206.0),
    ]

    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 114.0 mm
    t_w = 10.0
    c0, c1 = CORNER_LG_CHAMFER_XY, CORNER_CARR_FACE_XY
    comp_tab_pts = [(c0 - t_w, c0 + t_w), (c1 - t_w, c1 + t_w), (c1 + t_w, c1 - t_w), (c0 + t_w, c0 - t_w)]

    # Motor centers inside 18 mm wall + local 22 mm pulley boss (X/Y = 148, 204 -> +2 mm clear of MGN9H rail at 193!)
    mx_x, mx_y = 148.0, 204.0
    my_x, my_y = 204.0, 148.0
    ls_xy = 42.0
    ls_back = WALL_OUT  # 211.0
    me_xy = 220.0

    # Side-Access SKR Pico Cartridge Bay cut cleanly into Q1_Skirt_N (X = 60 .. 156, Z = -74 .. -10 -> 96x64 mm!)
    # Sits cleanly between Leadscrew_N pulley (X <= 51) and Motor_Z (X >= 166), facing straight OUTWARD on all 4 sides!
    bay_x0, bay_x1 = 60.0, 156.0
    bay_z0, bay_z1 = -74.0, -10.0

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Structure", parent="root", activate=True, grounded=True),

        # --- 1. Compact 240x240 mm H2D Base Frame w/ Exterior Side-Access SKR Pico Service Bay! ---
        *box_cmds("Q1_Frame_Base", 0.0, FRAME_OUT, 142.0, FRAME_OUT, BASE_Z_FLOOR, BASE_Z_TOP, color=COL_ASA_DARK),
        *box_cmds("Q1_Frame_BaseE", 142.0, FRAME_OUT, 0.0, 142.0, BASE_Z_FLOOR, BASE_Z_TOP, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_N", 0.0, FRAME_OUT, ZPOST_IN, FRAME_OUT, BASE_Z_TOP, -5.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_E", ZPOST_IN, FRAME_OUT, 0.0, ZPOST_IN, BASE_Z_TOP, -5.0, op="join", target="Q1_Frame_Base"),
        # Cut wide-open 96x64 mm exterior electronics service bay right through Q1_Skirt_N!
        *box_cmds("Q1_Skirt_ElecBayCut", bay_x0, bay_x1, ZPOST_IN - 2.0, FRAME_OUT + 2.0, bay_z0, bay_z1, op="cut", target="Q1_Frame_Base"),

        # Tool-Free Snap-Out / 2-Thumbscrew Exterior SKR Pico Cartridge Bezel + 4010 Active Cooling Fan Grille!
        # Flush on outer face Y = 237..241 (sits 1 mm proud as a crisp industrial service door w/ 2 silver thumbscrews!)
        *box_cmds("Q1_ElecDoor_Bezel", bay_x0 - 4.0, bay_x1 + 4.0, FRAME_OUT + 0.2, FRAME_OUT + 3.2, bay_z0 - 3.0, bay_z1 + 3.0, color=COL_ASA_ACCENT),
        # 4010 active TMC2209 intake fan circular cutout + USB-C port window on exterior cartridge door!
        *cyl_y_cmds("Q1_ElecDoor_FanVent", 108.0, -42.0, FRAME_OUT - 1.0, FRAME_OUT + 4.5, 36.0, op="cut", target="Q1_ElecDoor_Bezel"),
        *box_cmds("Q1_ElecDoor_USBSlt", 64.0, 74.0, FRAME_OUT - 1.0, FRAME_OUT + 4.5, -24.0, -16.0, op="cut", target="Q1_ElecDoor_Bezel"),
        # 2x visible silver tool-free knurled M3 thumbscrews on left/right flanges of exterior cartridge door!
        *cyl_y_cmds("Q1_ElecDoor_KnobL", bay_x0 - 1.0, -42.0, FRAME_OUT + 3.25, FRAME_OUT + 8.0, 7.0, color=COL_STEEL_RAIL),
        *cyl_y_cmds("Q1_ElecDoor_KnobR", bay_x1 + 1.0, -42.0, FRAME_OUT + 3.25, FRAME_OUT + 8.0, 7.0, color=COL_STEEL_RAIL),

        # Monolithic Upper Corner Frame (1 H2D part: 240x240x315 mm! 16 mm thick reinforced post walls + 45-deg corner Z-rail!)
        *poly_z_cmds("Q1_Corner_Tower", tower_pts, -5.0, TOWER_Z_TOP, radii=0.0, color=COL_ASA_DARK),
        *box_cmds("Q1_TopBeam_N", 0.0, 215.0, ZPOST_IN, FRAME_OUT, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_TopBeam_E", ZPOST_IN, FRAME_OUT, 0.0, 215.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_PostHalf_N", 0.0, 26.0, ZPOST_IN, FRAME_OUT, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_PostHalf_E", ZPOST_IN, FRAME_OUT, 0.0, 26.0, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_SCS_TieN_Top", 0.0, 38.0, FRAME_OUT, FRAME_OUT + 3.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),
        *box_cmds("Q1_SCS_TieE_Top", FRAME_OUT, FRAME_OUT + 3.0, 0.0, 38.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),

        # --- 2. Dual Synced T8x4 Leadscrews + Hollow Pulleys + Hollow POM Nuts + Bottom Sync Belt ---
        *cyl_z_cmds("Q1_Leadscrew_N", ls_xy, ls_back, 8.0, -72.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_Leadscrew_E", ls_back, ls_xy, 8.0, -72.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_ZPulley_N", ls_xy, ls_back, 18.0, -28.0, -16.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_N_Bore", ls_xy, ls_back, 8.3, -29.0, -15.0, op="cut", target="Q1_ZPulley_N"),
        *cyl_z_cmds("Q1_ZPulley_E", ls_back, ls_xy, 18.0, -28.0, -16.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_E_Bore", ls_back, ls_xy, 8.3, -29.0, -15.0, op="cut", target="Q1_ZPulley_E"),
        *cyl_z_cmds("Q1_POMNut_N", ls_xy, ls_back, 16.0, Z_LG_BOT + 11.0, Z_LG_TOP - 11.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_N_Bore", ls_xy, ls_back, 8.3, Z_LG_BOT + 10.0, Z_LG_TOP - 10.0, op="cut", target="Q1_POMNut_N"),
        *cyl_z_cmds("Q1_POMNut_E", ls_back, ls_xy, 16.0, Z_LG_BOT + 11.0, Z_LG_TOP - 11.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_E_Bore", ls_back, ls_xy, 8.3, Z_LG_BOT + 10.0, Z_LG_TOP - 10.0, op="cut", target="Q1_POMNut_E"),
        *box_cmds("Q1_ZBelt_NE_to_N", ls_xy + 10.0, 178.0, ls_back - 10.0, ls_back - 5.0, -25.0, -19.0, color=COL_BELT),
        *box_cmds("Q1_ZBelt_NE_to_E", ls_back - 10.0, ls_back - 5.0, ls_xy + 10.0, 178.0, -25.0, -19.0, color=COL_BELT),

        # --- 3. COMPACT MONOLITHIC H2D-PRINTED 90-DEG L-GANTRY TORSION BOX (18x54 mm + local 22 mm motor bosses!) ---
        *poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, Z_LG_BOT, Z_LG_TOP, radii=2.5, color=COL_ASA_MID),
        # Local 4 mm outward pulley boss on N & E walls right around Motor_X / Motor_Y (keeps 2 mm solid wall behind vertical MGN9H!)
        *box_cmds("Q1_LG_MotorBossX", mx_x - 15.0, mx_x + 15.0, WALL_OUT - 1.0, WALL_OUT + 4.0, Z_LG_BOT, Z_LG_BOT + 28.0, op="join", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_MotorBossY", WALL_OUT - 1.0, WALL_OUT + 4.0, my_y - 15.0, my_y + 15.0, Z_LG_TOP - 28.0, Z_LG_TOP, op="join", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketN1", 58.0, 92.0, WALL_IN + 4.5, WALL_OUT - 4.5, Z_LG_BOT + 9.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketN2", 98.0, 128.0, WALL_IN + 4.5, WALL_OUT - 4.5, Z_LG_BOT + 9.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE1", WALL_IN + 4.5, WALL_OUT - 4.5, 58.0, 92.0, Z_LG_BOT + 9.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE2", WALL_IN + 4.5, WALL_OUT - 4.5, 98.0, 128.0, Z_LG_BOT + 9.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutBossN", ls_xy, ls_back, 22.0, Z_LG_BOT + 13.0, Z_LG_TOP - 13.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutBossE", ls_back, ls_xy, 22.0, Z_LG_BOT + 13.0, Z_LG_TOP - 13.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleN", ls_xy, ls_back, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleE", ls_back, ls_xy, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PilotWellX", mx_x, mx_y, 22.2, Z_LG_BOT - 0.5, Z_LG_BOT + 3.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellX", mx_x, mx_y, 18.0, Z_LG_BOT + 2.5, Z_LG_BOT + 26.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PilotWellY", my_x, my_y, 22.2, Z_LG_TOP - 3.0, Z_LG_TOP + 0.5, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellY", my_x, my_y, 18.0, Z_LG_TOP - 26.0, Z_LG_TOP - 2.5, op="cut", target="Q1_LGantry_Box"),

        *poly_z_cmds("Q1_SCS_CornerFlexTab", comp_tab_pts, z_mgn12_center - 22.0, z_mgn12_center + 22.0, radii=0.0, color=COL_ALUM_SCS),
        *box_cmds("Q1_MotorShim_X", mx_x - 21.5, mx_x + 21.5, mx_y - 21.5, mx_y + 21.5, Z_LG_BOT - 2.0, Z_LG_BOT, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_X_Bore", mx_x, mx_y, 23.0, Z_LG_BOT - 2.5, Z_LG_BOT + 0.5, op="cut", target="Q1_MotorShim_X"),
        *box_cmds("Q1_MotorShim_Y", my_x - 21.5, my_x + 21.5, my_y - 21.5, my_y + 21.5, Z_LG_TOP, Z_LG_TOP + 2.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_Y_Bore", my_x, my_y, 23.0, Z_LG_TOP - 0.5, Z_LG_TOP + 2.5, op="cut", target="Q1_MotorShim_Y"),

        # --- 4. 1-PIECE SENDCUTSEND BENT 2.0 mm 5052-H32 AL TAPERED Z-TRUSS STIFFENERS (8 IDENTICAL PARTS!) ---
        *sheet_ztruss_lower_y_cmds("Q1_SheetStiff_LowerY", cx_w, CANT_TIP, MGN9H_FACE - STIFF_T, include_root_tab=True, n_win=6),
        *sheet_ztruss_upper_x_cmds("Q1_SheetStiff_UpperX", cy_w, CANT_TIP, MGN9H_FACE - STIFF_T, include_root_tab=True, n_win=6),

        *box_cmds("Q1_Endstop_X", 185.5, 191.5, WALL_IN - 5.2, WALL_IN - 0.2, Z_LOW_CF_BOT + 6.0, Z_LOW_CF_BOT + 14.0, color=COL_WIRE_RED),
        *box_cmds("Q1_Endstop_Y", WALL_IN - 5.2, WALL_IN - 0.2, 185.5, 191.5, Z_UP_CF_TOP - 14.0, Z_UP_CF_TOP - 6.0, color=COL_WIRE_RED),

        *box_cmds("Q1_BowdenExtBody", me_xy - 19.5, me_xy + 19.5, me_xy - 19.5, me_xy + 19.5, TOWER_Z_TOP, TOWER_Z_TOP + 26.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_BowdenExtBore", me_xy, me_xy, 23.0, TOWER_Z_TOP + 1.0, TOWER_Z_TOP + 27.0, op="cut", target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_quad_corner_v3_1(
    cx_w: float = CX_NOM,
    cy_w: float = CY_NOM,
    p_low: Path | None = None,
    p_up: Path | None = None,
    p_ptfe: Path | None = None,
    p_hose: Path | None = None,
    include_hose: bool = True,
    out_path: Path | None = None,
) -> Path:
    out = out_path or (CAD_DIR / "asm_quad_corner_module.sc")
    p_low = p_low or (PARTS_DIR / "01_crossing_lower_pacf.sc")
    p_up = p_up or (PARTS_DIR / "01_crossing_upper_pacf.sc")
    p_ptfe = p_ptfe or (PARTS_DIR / "01_toolhead_ptfe.sc")
    p_hose = p_hose or (PARTS_DIR / "01_cpap_hose_q1.sc")

    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 114.0 mm

    cant_rail_len = (MGN9H_FACE - STIFF_T) - CANT_TIP   # 177.0 mm (rail stops flush before 2.0 mm folded root tab!)
    p_mgn9c_y = build_ref_mgn9_clean(cant_rail_len, cy_w - CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = build_ref_mgn9_clean(cant_rail_len, cx_w - CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    # Outer vertical MGN9H rails (180 mm: spans 5.0 .. 185.0 mm; carriage centered on cx+3 -> balanced across rail + tapered Z-truss!)
    outer_start = 5.0
    outer_len = 180.0
    p_mgn9h_n = build_ref_mgn9_clean(outer_len, (cx_w + 3.0) - outer_start, "H", "00_ref_mgn9h_outer_n.sc")
    p_mgn9h_e = build_ref_mgn9_clean(outer_len, (cy_w + 3.0) - outer_start, "H", "00_ref_mgn9h_outer_e.sc")
    p_mgn12 = build_ref_mgn12_z_clean(z_mgn12_center + 10.0, rail_len=300.0)

    tip_pose = (cx_w - D_CROSS, cy_w - D_CROSS, TIP_NOMINAL[2])
    m_saddle = tilted_hotend_matrix(tip_pose, clock_deg=0.0)
    m_chc = tilted_hotend_matrix(tip_pose, clock_deg=MELTZONE_CLOCK_DEG)
    m_fan_world = matmul(m_saddle, rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5 + NOZ_SHIFT))

    m_mgn9_lower_y = rot_z_matrix(90.0, dx=cx_w, dy=CANT_TIP, dz=Z_LOW_RAIL_BOT)
    m_mgn9_upper_x = rot_x_matrix(180.0, dx=CANT_TIP, dy=cy_w, dz=Z_UP_RAIL_TOP)
    m_mgn9_outer_n = rot_x_matrix(90.0, dx=outer_start, dy=WALL_IN, dz=Z_LOW_CF_BOT + 10.0)
    m_mgn9_outer_e = [
        0.0,  0.0, -1.0, WALL_IN,
        1.0,  0.0,  0.0, outer_start,
        0.0, -1.0,  0.0, Z_UP_CF_TOP - 10.0,
    ]

    m_mgn12_n = rot_z_matrix(180.0, dx=14.0, dy=ZPOST_IN, dz=-10.0)
    m_mgn12_e = rot_z_matrix(90.0, dx=ZPOST_IN, dy=14.0, dz=-10.0)
    m_mgn12_ne = rot_z_matrix(135.0, dx=CORNER_RAIL_BASE_XY, dy=CORNER_RAIL_BASE_XY, dz=-10.0)

    mx_x, mx_y = 148.0, 204.0
    my_x, my_y = 204.0, 148.0
    me_xy = 220.0
    m_motor_x = sc.translation_matrix(mx_x, mx_y, Z_LG_BOT - 2.0)
    m_motor_y = rot_x_matrix(180.0, dx=my_x, dy=my_y, dz=Z_LG_TOP + 2.0)
    # Upright Motor_Z on base floor (Z = -76..-36, pulley = -30..-15 -> matches Z-belt Z = -25..-19!)
    m_motor_z = sc.translation_matrix(188.0, 188.0, -36.0)
    m_motor_e = rot_x_matrix(180.0, dx=me_xy, dy=me_xy, dz=TOWER_Z_TOP + 26.0)

    # VERTICALLY MOUNTED SIDE-ACCESS BTT SKR PICO inside Q1_Skirt_N exterior service bay!
    # Local SKR Pico lies in XY (X in [-42.5..+42.5], Y in [-28..+28], components in Z=[0..13.8]).
    # Rotate -90 deg about X -> local +Y maps to +Z (height -42+-28 = [-70..-14] inside bay [-74..-10]!),
    # local +Z (components + USB-C + TMC2209 heatsink!) faces OUTWARD along +Y (Y = 224.0 .. 237.8) straight at the
    # exterior cooling fan & service door (Y = 240.2)!
    m_pico_side = rot_x_matrix(-90.0, dx=110.0, dy=ZPOST_IN, dz=-42.0)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "01_quad_structure.sc", name="Q1_CustomStruct", parent=0),
        sc.insert_design(p_low, name="Q1_CrossingLowerPACF", parent=0),
        sc.insert_design(p_up, name="Q1_CrossingUpperPACF", parent=0),
        sc.insert_design(p_ptfe, name="Q1_PTFE_Tube", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL_Q1", parent=0, matrix=m_chc),
        sc.insert_design(PARTS_DIR / "01_toolhead_custom.sc", name="Q1_ToolheadCustom", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan2510_Q1", parent=0, matrix=m_fan_world),
        sc.insert_design(p_mgn9c_y, name="Ref_MGN9C_LowerY", parent=0, matrix=m_mgn9_lower_y),
        sc.insert_design(p_mgn9c_x, name="Ref_MGN9C_UpperX", parent=0, matrix=m_mgn9_upper_x),
        sc.insert_design(p_mgn9h_n, name="Ref_MGN9H_OuterN", parent=0, matrix=m_mgn9_outer_n),
        sc.insert_design(p_mgn9h_e, name="Ref_MGN9H_OuterE", parent=0, matrix=m_mgn9_outer_e),
        sc.insert_design(p_mgn12, name="Ref_MGN12H_PostN", parent=0, matrix=m_mgn12_n),
        sc.insert_design(p_mgn12, name="Ref_MGN12H_PostE", parent=0, matrix=m_mgn12_e, reuse=True),
        sc.insert_design(p_mgn12, name="Ref_MGN12H_CornerNE", parent=0, matrix=m_mgn12_ne, reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="Ref_Motor_X", parent=0, matrix=m_motor_x),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="Ref_Motor_Y", parent=0, matrix=m_motor_y, reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="Ref_Motor_Z", parent=0, matrix=m_motor_z, reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="Ref_Motor_E", parent=0, matrix=m_motor_e, reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_skr_pico.sc", name="Ref_SKR_Pico_Q1", parent=0, matrix=m_pico_side),
    ]
    if include_hose:
        cmds.append(sc.insert_design(p_hose, name="Q1_CPAP_OverheadHose", parent=0))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_full_v3_1(p_hose_q1: Path, p_hose_q2: Path) -> Path:
    out = CAD_DIR / "asm_quadrinator_blockout.sc"
    p_ymani = build_top_cpap_manifold()
    p_central = build_ref_central_elec_deck()
    cpap_dy = FRAME_OUT + 4.0  # 244.0 mm
    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="MidPrint_Benchy_Ref", parent=0),
        sc.insert_design(p_central, name="Central_Electronics_Deck", parent=0),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_1_NE", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_2_NW", parent=0, matrix=rot_z_matrix(90.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_3_SW", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_4_SE", parent=0, matrix=rot_z_matrix(270.0), reuse=True),
        # Mirrored overhead CPAP hoses: Q1 & Q2 arch cleanly into North Y-Manifold; Q3 & Q4 (180-deg reuse!) into South Y-Manifold!
        sc.insert_design(p_hose_q1, name="CPAP_Hose_Q1_to_North", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(p_hose_q2, name="CPAP_Hose_Q2_to_North", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(p_hose_q1, name="CPAP_Hose_Q3_to_South", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(p_hose_q2, name="CPAP_Hose_Q4_to_South", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(p_ymani, name="CPAP_YManifold_North", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(p_ymani, name="CPAP_YManifold_South", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_Top_North", parent=0, matrix=rot_x_matrix(-90.0, dx=0.0, dy=cpap_dy, dz=TOWER_Z_TOP + 12.0)),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_Top_South", parent=0, matrix=rot_x_matrix(90.0, dx=0.0, dy=-cpap_dy, dz=TOWER_Z_TOP + 12.0), reuse=True),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. RIGOROUS B-REP INTERFERENCE AUDIT (STATIC + FULL 138 mm 10-mm-CROSSOVER!)
# ==============================================================================

def check_interference(sc_path: Path, label: str) -> int:
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=sc_path, results=True)
    res0 = res[0] if isinstance(res, list) else res.get("results", [{}])[0]
    interfs = res0.get("interferences", [])
    n = len(interfs)
    print(f"  [B-Rep Interference] {label:42s}: {n} hits")
    for hit in interfs[:15]:
        print(f"     ! {hit.get('a')} <-> {hit.get('b')}  vol={hit.get('volume_mm3', 0):.2f} mm3")
    if n > 15:
        print(f"     ... (+{n - 15} more)")
    return n


def run_kinematic_stroke_audit() -> Dict[str, int]:
    poses = {
        "Stroke_10mmCrossover_(-10.0,-10.0)":  (-10.0, -10.0),
        "Stroke_OuterCorner_(128.0,128.0)":    (128.0, 128.0),
        "Stroke_SeamNorth_(-10.0,128.0)":      (-10.0, 128.0),
        "Stroke_SeamEast_(128.0,-10.0)":       (128.0, -10.0),
    }
    results: Dict[str, int] = {}
    tmp_asm = CAD_DIR / "_tmp_stroke_check.sc"
    for label, (tx, ty) in poses.items():
        cx_p, cy_p = tx + D_CROSS, ty + D_CROSS
        p_low, p_up, p_ptfe, p_hose_q1, _ = build_crossing_2piece_and_umbilicals(cx_p, cy_p, build_full_hose=False)
        build_quad_structure_v3_1(cx_p, cy_p)
        build_asm_quad_corner_v3_1(cx_p, cy_p, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False, out_path=tmp_asm)
        results[label] = check_interference(tmp_asm, label)
    if tmp_asm.exists():
        tmp_asm.unlink()
    p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2 = build_crossing_2piece_and_umbilicals(CX_NOM, CY_NOM, build_full_hose=True)
    build_quad_structure_v3_1(CX_NOM, CY_NOM)
    build_asm_quad_corner_v3_1(CX_NOM, CY_NOM, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False)
    return results


def render_v3_1(asm_toolhead: Path, asm_q1: Path, asm_full: Path) -> None:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    print("Rendering Rev-3.2 native Vulkan GPU views...")

    # 1. Isolated 30-deg Volcano Toolhead + Bent Sheet-Metal Z-Truss + 2-Piece PPA-CF Crossing
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_v32_front34.png",
        camera={"target": [22.0, 22.0, 78.0], "yaw": -0.62, "pitch": 0.24, "distance": 245.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_v32_side_profile.png",
        camera={"target": [20.0, 20.0, 76.0], "yaw": -0.785, "pitch": 0.04, "distance": 235.0},
        width=1600, height=1050, quality="ultra",
    )

    # 2. Corner Sheet-Metal Tapered Z-Truss Cantilever Detail!
    sc.snapshot_cad(
        asm_q1,
        RENDERS_DIR / "blockout_v32_sheet_stiffener_detail.png",
        camera={"target": [110.0, 110.0, 118.0], "yaw": -0.62, "pitch": 0.42, "distance": 340.0},
        width=1600, height=1050, quality="ultra",
    )

    # 3. Full Compact 480x480 mm 4-Quadrant Views (Showing Sheet-Metal Z-Truss Beams & Tight 4.0 mm 4-Head Seam!)
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v32_hero_iso.png",
        camera={"target": [0.0, 0.0, 118.0], "yaw": -0.75, "pitch": 0.40, "distance": 1080.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v32_top_ortho.png",
        view="top",
        width=1400, height=1400, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v32_seam_closeup.png",
        camera={"target": [0.0, 0.0, 62.0], "yaw": -0.26, "pitch": 0.28, "distance": 245.0},
        section="y=-78,flip",
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v32_cutaway_y0.png",
        camera={"target": [0.0, 0.0, 112.0], "yaw": 0.0, "pitch": 0.06, "distance": 840.0},
        section="y=0,flip",
        width=1600, height=1050, quality="ultra",
    )
    print("All 7 Rev-3.2 Vulkan renders saved to:", RENDERS_DIR)


def main() -> None:
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    print("1/5 Building Rev-3.2 compact 480x480 mm sheet-metal Z-truss stiffeners + 30-deg 13.5mm Volcano head...")
    build_ref_benchy_clean()
    build_ref_nema17_clean()
    build_ref_chc_xl_complete()
    build_ref_fan_2510()
    build_toolhead_lower_saddle()
    asm_th = build_asm_toolhead_detail()

    print("2/5 Building 240x240x315 mm H2D corner module + side-access SKR Pico bay (hose routed in 4x top asm)...")
    p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2 = build_crossing_2piece_and_umbilicals(CX_NOM, CY_NOM, build_full_hose=True)
    build_quad_structure_v3_1(CX_NOM, CY_NOM)
    asm_q1 = build_asm_quad_corner_v3_1(CX_NOM, CY_NOM, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False)

    print("3/5 Building full compact 480x480 mm 4-quadrant assembly + central PSU/Pi/SSR deck + mirrored overhead CPAP hoses...")
    asm_full = build_asm_full_v3_1(p_hose_q1, p_hose_q2)

    print("4/5 Running live SolidCraft B-Rep interference audit (static + full 138 mm 10-mm-crossover stroke!)...")
    n_th = check_interference(asm_th, "asm_toolhead_detail (30 deg Volcano, 2-pc)")
    n_q1 = check_interference(asm_q1, "asm_quad_corner_module (1/4 unit)")
    n_full = check_interference(asm_full, "asm_quadrinator_blockout (4x full w/ hoses)")
    stroke_res = run_kinematic_stroke_audit()
    asm_th = build_asm_toolhead_detail()
    p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2 = build_crossing_2piece_and_umbilicals(CX_NOM, CY_NOM, build_full_hose=True)
    build_quad_structure_v3_1(CX_NOM, CY_NOM)
    asm_q1 = build_asm_quad_corner_v3_1(CX_NOM, CY_NOM, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False)
    asm_full = build_asm_full_v3_1(p_hose_q1, p_hose_q2)

    total_hits = n_th + n_q1 + n_full + sum(stroke_res.values())
    print(f"\n  === TOTAL REV-3.2 B-REP INTERFERENCES (STATIC + 138 mm FULL STROKE): {total_hits} ===\n")

    print("5/5 Rendering 7 high-res native Vulkan GPU views...")
    render_v3_1(asm_th, asm_q1, asm_full)
    print("DONE!")


if __name__ == "__main__":
    main()
