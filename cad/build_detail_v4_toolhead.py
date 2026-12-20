"""Quadrinator Phase 4 (Rev 4.0) — Production-Detail Toolhead, 2-Piece Interlocking PPA-CF Crossing,
Hollow CPAP Nozzle Duct & 1-Piece SendCutSend Bent 2.0 mm 5052-H32 Al Tapered Z-Truss Stiffeners.

Every custom part is exported to its own clean bottom-up `.sc` file under `cad/parts/` with:
  - Real HIWIN MGN9C (15x10 mm) & MGN9H (15x16 mm) M3 bolt patterns + counterbores,
  - Real 20 mm pitch M3 rail mounting hole arrays along the integral Z-truss rail shelf,
  - Real Goliath 4x M3 (Ø16 mm BCD) mounting holes + 2510 fan 4x M3 (20x20 mm) holes,
  - Real Voron-spec Ø4.7 mm M3 heat-set insert bosses & Ø3.4 mm M3 clearance holes,
  - Real hollow internal twin-cheek CPAP air channels & hollow monolithic CPAP plenum duct,
  - Rounded laser-cut truss lightening windows (R2.0 mm) + folded 90-deg root tab + belt-clamp arm,
  - Strictly 0-DOF, 0-Fix, 0-custom-plane associative sketches (`agcad-sketch-audit PASS`).
"""

from __future__ import annotations

import math
import os
import shutil
import sys
from pathlib import Path
from typing import List, Sequence, Tuple

PROJ_ROOT = Path(__file__).resolve().parent.parent
ENV_ROOT = Path(os.environ.get("VERIMENT_ROOT", "")) if os.environ.get("VERIMENT_ROOT") else next(
    (p for p in (PROJ_ROOT.parent / "VeriMent", PROJ_ROOT.parent / "Environment") if p.is_dir()),
    PROJ_ROOT.parent / "VeriMent",
)
if not os.environ.get("SOLIDCRAFT_EXE") and not shutil.which("solidcraft-cli"):
    _sc_local = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "SolidCraft" / "solidcraft-cli.exe"
    if _sc_local.is_file():
        os.environ["SOLIDCRAFT_EXE"] = str(_sc_local)
if str(ENV_ROOT) not in sys.path:
    sys.path.insert(0, str(ENV_ROOT))

from antigravity_cad import sc_client as sc  # noqa: E402

CAD_DIR = PROJ_ROOT / "cad"
PARTS_DIR = CAD_DIR / "parts"
RENDERS_DIR = CAD_DIR / "renders"

# ------------------------------------------------------------------------------
# Material Palette (Minimal Neutral Dark Engineering + Signal Orange Accent)
# ------------------------------------------------------------------------------
COL_ASA_DARK = [44, 48, 54]          # H2D-printed ASA frame modules
COL_ASA_MID = [68, 74, 84]           # H2D-printed monolithic L-gantry torsion box
COL_PACF_LOWER = [50, 58, 68]        # Lower PPA-CF crossing + monolithic dual-web saddle
COL_PACF_UPPER = [86, 96, 110]       # Upper interlocking PPA-CF crossing half
COL_ASA_ACCENT = [217, 90, 17]       # Signal engineering orange (CPAP duct, Y-manifold, service door, Bowden, POM nuts)
COL_CPAP_HOSE = [58, 64, 72]         # Lightweight Ø15 mm corrugated CPAP umbilical hose
COL_ALUM_SCS = [198, 204, 212]       # SendCutSend 5052-H32 / 6061-T6 aluminum sheet metal
COL_STEEL_RAIL = [152, 160, 170]     # HIWIN rails, T8x8 leadscrews, bearings, M3/M5 SHCS fasteners
COL_MGN_BLOCK = [32, 96, 64]         # HIWIN dark green carriage blocks
COL_COPPER = [206, 134, 86]          # Plated copper 21 mm Volcano nozzle, thermal sleeve & heatbreak
COL_NICKEL_CU = [184, 174, 164]      # Nickel-plated CHC XL copper spine
COL_CERAMIC = [240, 238, 232]        # White MCH ceramic wafer
COL_SOCK = [34, 98, 118]             # High-temp silicone thermal sock (translucent teal)
COL_PTFE = [232, 236, 240]           # White Ø4 mm Bowden PTFE tube
COL_WIRE_RED = [196, 46, 42]         # Heater silicone wire sleeve & stationary D2F-L endstops
COL_PEI_GOLD = [196, 152, 58]        # Bambu Lab 257x257 textured PEI plate
COL_PCB_BLACK = [24, 34, 42]         # MCU matte black PCB
COL_PCB_GREEN = [34, 108, 62]        # Raspberry Pi 4 green PCB
COL_PSU_ALUM = [174, 182, 190]       # Mean Well LRS-600-24 / LRS-350-48 aluminum PSU housings
COL_MOTOR_BODY = [36, 38, 42]        # NEMA 17 matte black stator
COL_MOTOR_CAP = [178, 184, 192]      # NEMA 17 aluminum endbells
COL_BELT = [28, 28, 32]              # GT2 6 mm timing belt
COL_BENCHY = [235, 112, 34]          # Mid-print 3DBenchy hull reference
COL_BRASS_INSERT = [214, 172, 68]    # Voron-spec M3x5x4 brass heat-set inserts

# ------------------------------------------------------------------------------
# Master Parametric Constants (Rev 4.0 — Locked from Rev 3.3 Zero-Hit Architecture)
# ------------------------------------------------------------------------------
TIP_NOMINAL = (2.0, 2.0, 20.25)      # Closest simultaneous 4-head hover (+-2.0 mm = 4.0 mm tip-to-tip > 3.44 mm safe sep!)
TILT_DEG = 30.0                      # Low-collision-tax sweet spot w/ 21 mm Plated-Copper Volcano (13.5 mm exposed!)
AZIMUTH_DEG = 45.0
MELTZONE_CLOCK_DEG = 45.0            # Flat copper walls parallel to X=0 and Y=0 seams
NOZ_SHIFT = 6.0                      # +6.0 mm along toolhead axis vs 7.5 mm AP3X

# Coaxial collet-clearing crossing offset: D_CROSS = 49.0 mm -> cx_w = 51.0 @ tip=(2.0, 2.0)
# Full 10.0 mm Crossover Stroke: tip in [-10.0, +128.0] (138.0 mm!) => cx_w in [39.0, 177.0]
D_CROSS = 49.0
CX_NOM = TIP_NOMINAL[0] + D_CROSS    # 51.0 mm
CY_NOM = TIP_NOMINAL[1] + D_CROSS    # 51.0 mm

# 1-Piece Bent 2.0 mm 5052-H32 Al Tapered Z-Truss Stiffeners (8 IDENTICAL SendCutSend parts!)
CF_OFFSET_IN = 10.5                  # Vertical truss web inner face (+0.5 mm clear of MGN9C carriage)
STIFF_T = 2.0                        # 2.0 mm 5052-H32 SendCutSend sheet metal thickness
STIFF_TIP_OUT = 17.5                 # Tapered outer return flange at free inner tip (Y/X = 4.0 mm)
STIFF_ROOT_OUT = 21.0                # Tapered outer return flange at outer root (177+21 = 198.0 < MGN9H_FACE=199.0)
BOLT_XY = 13.5

# Vertical Z Stack (18 mm Sheet-Metal Z-Truss + 2-Piece Interlocking PPA-CF Crossing!)
Z_LOW_STIFF_BOT = 86.0               # Lower 2.0 mm Al Z-Truss bottom flange (+2.0 mm above 2510 fan maxZ=84.0)
Z_LOW_RAIL_BOT = 104.0               # Lower MGN9 rail bottom (integral 2.0 mm Al rail shelf Z=[102, 104])
CZ_LOW_BOT = 114.0                   # Lower PPA-CF Crossing Half bottom (mates Lower MGN9C top @ 114.0)
CZ_SPLIT = 119.0                     # 2-Piece Interlocking split plane (5 mm lower + 5 mm upper)
CZ_UP_TOP = 124.0                    # Upper PPA-CF Crossing Half top (mates Upper MGN9C bottom @ 124.0)
Z_UP_RAIL_TOP = 134.0                # Upper MGN9 rail top (integral 2.0 mm Al rail shelf Z=[134, 136])
Z_UP_STIFF_TOP = 152.0               # Upper 2.0 mm Al Z-Truss top flange (exact 180-deg flip of Lower Z-Truss)
Z_LG_BOT = Z_LOW_STIFF_BOT           # Monolithic L-gantry torsion box bottom (86.0)
Z_LG_TOP = Z_UP_STIFF_TOP            # Monolithic L-gantry torsion box top (152.0 -> 66 mm stiff box)

# Exact 512x512 mm Frame Layout (1/4 H2D corner module = 256x256x315 mm -> fits H2D 325x320x325!)
CANT_TIP = 4.0                       # Inner end of crossing arms (+8 mm clear between adjacent quadrants)
MGN9H_FACE = 199.0                   # Inner mounting face of vertical outer MGN9H carriages
WALL_IN = 209.0                      # Inner vertical face of monolithic L-gantry (MGN9H stack = 10 mm)
WALL_OUT = 227.0                     # Outer vertical face of L-gantry (18 mm torsion wall)
ZPOST_IN = 240.0                     # Inner vertical face of shared N/E mid-wall Z-posts (MGN12H = 13 mm)
FRAME_OUT = 256.0                    # Outer frame half-width (EXACT 512x512 mm total machine)
TOWER_Z_TOP = 310.0                  # Top of monolithic H2D corner tower (Z=-5..310 -> 315 mm H2D print)
BASE_Z_FLOOR = -82.0                 # Base floor underside (-82..-76 -> 71 mm base skirt bay)
BASE_Z_TOP = -76.0

# 45-deg NE Corner 3rd Z-Rail Geometry
CORNER_RAIL_BASE_XY = 235.0          # Exact 45-deg tower inner bevel center (X+Y = 470.0)
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)  # 225.808
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - 2.5 / math.sqrt(2.0)  # 224.040

# Coaxial R=36 mm PTFE exit (dead on 45-deg diagonal!) & Directly-Overhead Vertical CPAP Barb
PTFE_ARC_R = 36.0
PTFE_DX = -14.65                     # @ cx=51.0 -> (36.35, 36.35)
PTFE_DY = -14.65
CPAP_BARB_DX = -12.0                 # @ cx=51.0 -> (39.0, 10.5)
CPAP_BARB_DY = -40.5

# Standard Fastener Diameters (Voron / Bambu H2D / SendCutSend Specs)
M3_CLEAR_DIA = 3.4                   # M3 clearance bore (printed & laser-cut)
M3_CB_DIA = 6.0                      # M3 SHCS counterbore diameter
M3_INSERT_DIA = 4.7                  # Voron-spec M3x5x4 brass heat-set insert bore
M5_CLEAR_DIA = 5.4                   # M5 structural frame-join clearance bore
M5_INSERT_DIA = 6.9                  # M5 heat-set insert bore
M2_PILOT_DIA = 2.1                   # M2 self-tap / endstop bore


# ------------------------------------------------------------------------------
# Geometry & Transform Helpers (0-DOF, 0-Fix, Named Offset Planes)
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


def multi_hole_z_cmds(
    name: str,
    centers: Sequence[Tuple[float, float]],
    dia: float,
    z0: float, z1: float,
    *,
    target: str,
) -> List[sc.Cmd]:
    """Cut multiple same-diameter Z holes in ONE single 0-DOF sketch + extrude (fast & clean timeline!)."""
    dz = z1 - z0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XY", f"{z0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
    ]
    for cx, cy in centers:
        cmds.append(sc.dim_circle([cx, cy], dia))
    cmds.extend([
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dz):.4f} mm",
            direction="positive" if dz >= 0 else "negative",
            operation="cut",
            targets=[target],
            name=f"{name}_Ext",
        ),
    ])
    return cmds


def multi_hole_x_cmds(
    name: str,
    x0: float, x1: float,
    centers_yz: Sequence[Tuple[float, float]],
    dia: float,
    *,
    target: str,
) -> List[sc.Cmd]:
    dx = x1 - x0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("YZ", f"{x0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
    ]
    for cy, cz in centers_yz:
        cmds.append(sc.dim_circle([cy, cz], dia))
    cmds.extend([
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dx):.4f} mm",
            direction="positive" if dx >= 0 else "negative",
            operation="cut",
            targets=[target],
            name=f"{name}_Ext",
        ),
    ])
    return cmds


def multi_hole_y_cmds(
    name: str,
    y0: float, y1: float,
    centers_xz: Sequence[Tuple[float, float]],
    dia: float,
    *,
    target: str,
) -> List[sc.Cmd]:
    dy = y1 - y0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("XZ", f"{y0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
    ]
    for cx, cz in centers_xz:
        cmds.append(sc.dim_circle([cx, -cz], dia))
    cmds.extend([
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{abs(dy):.4f} mm",
            direction="positive" if dy >= 0 else "negative",
            operation="cut",
            targets=[target],
            name=f"{name}_Ext",
        ),
    ])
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


def poly_x_cmds(
    name: str,
    pts_yz: Sequence[Sequence[float]],
    x0: float, x1: float,
    *,
    radii: float | Sequence[float] = 0.0,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    """Extrude rounded polygon along +X on YZ plane (u=+Y, v=+Z, normal=+X)."""
    dx = x1 - x0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    cmds: List[sc.Cmd] = [
        sc.offset_plane("YZ", f"{x0:.4f} mm", name=pl),
        sc.cmd("sketch.create", plane=pl, name=sk),
        *sc.rounded_polygon_cmds(pts_yz, radii=radii),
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
# PART A. DETAILED COTS REFERENCES WITH REAL BOLT PATTERNS
# ==============================================================================

def build_ref_chc_xl_detail() -> Path:
    """CHC XL + 21 mm Plated-Copper Volcano (13.5 mm exposed + Ø7.5 mm Cu thermal sleeve) + 4x Goliath M3x8 SHCS."""
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    s = NOZ_SHIFT
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL", parent="root", activate=True, grounded=True),
        *frustum_z_cmds("CHC_Volcano_Cone", 0, 0, 0.9, 5.4, 0.0, 4.8, color=COL_COPPER),
        *cyl_z_cmds("CHC_Volcano_Hex", 0, 0, 6.8, 4.8, 7.6, op="join", target="CHC_Volcano_Cone"),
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
        # 4x M3 Goliath mounting SHCS (Ø5.4 head @ lz=75.75+s..78.5+s, Ø2.9 shank threading through saddle & thermal ring!)
        *[c for idx, (bx, by) in enumerate([(8.0, 0.0), (0.0, 8.0), (-8.0, 0.0), (0.0, -8.0)])
          for c in (
              *cyl_z_cmds(f"CHC_Bolt{idx}", bx, by, 5.2, 75.75 + s, 78.5 + s, color=COL_STEEL_RAIL),
              *cyl_z_cmds(f"CHC_BoltShank{idx}", bx, by, 2.9, 69.25 + s, 75.75 + s, op="join", target=f"CHC_Bolt{idx}"),
          )],
        *cyl_z_cmds("CHC_PTFE_Collet", 0, 0, 9.0, 75.75 + s, 81.5 + s, color=COL_COPPER),
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_fan_2510_detail() -> Path:
    """25x25x10 mm axial fan with real 20x20 mm M3 mounting corner holes & hub."""
    out = PARTS_DIR / "00_ref_fan_2510.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Fan_2510", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Fan2510_Frame", [(-12.5, -12.5), (12.5, -12.5), (12.5, 12.5), (-12.5, 12.5)], 0.0, 10.0, radii=2.0, color=COL_ASA_DARK),
        *cyl_z_cmds("Fan2510_BoreCut", 0, 0, 21.5, -0.5, 10.5, op="cut", target="Fan2510_Frame"),
        *multi_hole_z_cmds("Fan2510_MountHoles", [(-10, -10), (10, -10), (10, 10), (-10, 10)], 2.8, -0.5, 10.5, target="Fan2510_Frame"),
        *cyl_z_cmds("Fan2510_Hub", 0, 0, 10.5, 1.0, 9.0, color=COL_ASA_MID),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_fan_4010() -> Path:
    """40x40x10 mm 24V active MCU cooling fan with real 32x32 mm M3 mounting holes."""
    out = PARTS_DIR / "00_ref_fan_4010.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Fan_4010", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Fan4010_Frame", [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)], 0.0, 10.0, radii=3.0, color=COL_ASA_DARK),
        *cyl_z_cmds("Fan4010_BoreCut", 0, 0, 36.5, -0.5, 10.5, op="cut", target="Fan4010_Frame"),
        *multi_hole_z_cmds("Fan4010_MountHoles", [(-16, -16), (16, -16), (16, 16), (-16, 16)], 3.4, -0.5, 10.5, target="Fan4010_Frame"),
        *cyl_z_cmds("Fan4010_Hub", 0, 0, 16.0, 1.0, 9.0, color=COL_ASA_MID),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# PART B. DETAILED TOOLHEAD SUBSYSTEM (SEPARATE MANUFACTURABLE `.sc` PARTS!)
# ==============================================================================

def build_scs_thermal_ring() -> Path:
    """02_scs_thermal_ring.sc — Flat 2.0 mm SendCutSend 6061-T6 Goliath thermal ring (4x Ø3.4 mm holes @ Ø16 BCD!)."""
    out = PARTS_DIR / "02_scs_thermal_ring.sc"
    s = NOZ_SHIFT
    # Rotated 45 deg to match MELTZONE_CLOCK_DEG=45 Goliath bolt pattern (+-5.657, +-5.657)!
    d45 = 8.0 / math.sqrt(2.0)
    goliath_pts = [(d45, d45), (-d45, d45), (-d45, -d45), (d45, -d45)]
    cmds: List[sc.Cmd] = [
        sc.new_component("TH_SCS_ThermalRing_Part", parent="root", activate=True, grounded=True),
        *cyl_z_cmds("TH_SCS_ThermalRing", 0.0, 0.0, 24.0, 69.2 + s, 71.2 + s, color=COL_ALUM_SCS),
        *cyl_z_cmds("TH_ThermalRing_Bore", 0.0, 0.0, 10.4, 68.5 + s, 72.0 + s, op="cut", target="TH_SCS_ThermalRing"),
        *multi_hole_z_cmds("TH_ThermalRing_M3Holes", goliath_pts, M3_CLEAR_DIA, 68.5 + s, 72.0 + s, target="TH_SCS_ThermalRing"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_toolhead_saddle_detail() -> Path:
    """01_toolhead_saddle_pacf.sc — Detailed Monolithic Dual-Web PPA-CF Saddle:
      - 4x Goliath M3 clearance holes (Ø3.4 @ Ø16 mm BCD clocked 45 deg),
      - 4x 2510 fan M3 heat-set/tap bosses (20x20 mm pitch on outward shroud face),
      - Twin solid convex 3.6 mm structural side webs outside all 4 Goliath bolts rising flush to Crossing_Lower_Deck,
      - 2x M3 CPAP duct mounting insert bosses beneath fan shroud.
    """
    out = PARTS_DIR / "01_toolhead_saddle_pacf.sc"
    s = NOZ_SHIFT
    th = math.radians(TILT_DEG)
    ct, st = math.cos(th), math.sin(th)

    def w2l(d_xy: float, wz: float) -> Tuple[float, float]:
        r = math.sqrt(2.0) * (d_xy - TIP_NOMINAL[0])
        h = wz - TIP_NOMINAL[2]
        return (r * ct - h * st, r * st + h * ct)

    p_seat_in = (-13.2, 71.25 + s)
    p_seat_out = (14.4, 71.25 + s)
    p_top_out = w2l(32.5, CZ_LOW_BOT - 0.05)
    p_top_in = w2l(23.5, CZ_LOW_BOT - 0.05)
    web_quad_xz = [p_seat_in, p_seat_out, p_top_out, p_top_in]

    d45 = 8.0 / math.sqrt(2.0)
    goliath_pts = [(d45, d45), (-d45, d45), (-d45, -d45), (d45, -d45)]
    fan_z_ctr = 63.5 + s
    fan_hole_yz = [(-10.0, fan_z_ctr - 10.0), (10.0, fan_z_ctr - 10.0), (10.0, fan_z_ctr + 10.0), (-10.0, fan_z_ctr + 10.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Toolhead_Saddle_PACF", parent="root", activate=True, grounded=True),
        *cyl_z_cmds("TH_PACF_Saddle", 0.0, 0.0, 27.0, 51.0 + s, 69.1 + s, color=COL_PACF_LOWER),
        *box_cmds("TH_PACF_FanShroud", 4.0, 14.5, -13.6, 13.6, 51.0 + s, 69.1 + s, op="join", target="TH_PACF_Saddle"),
        *box_cmds("TH_PACF_DuctEar", -4.5, 9.0, -17.8, -10.5, 51.0 + s, 57.5 + s, op="join", target="TH_PACF_Saddle"),
        *box_cmds("TH_PACF_FanBackWall", 11.2, 14.5, -13.6, 13.6, 51.0 + s, 77.25 + s, op="join", target="TH_PACF_Saddle"),
        *box_cmds("TH_PACF_GoliathDeck", -13.2, 14.4, -11.65, 11.65, 71.25 + s, 75.65 + s, op="join", target="TH_PACF_Saddle"),
        *poly_y_cmds("TH_PACF_WebL", web_quad_xz, -11.65, -8.55, radii=0.0, op="join", target="TH_PACF_Saddle"),
        *poly_y_cmds("TH_PACF_WebR", web_quad_xz, 8.55, 11.65, radii=0.0, op="join", target="TH_PACF_Saddle"),
        # Functional bores & real fastener hole patterns!
        *cyl_z_cmds("TH_Saddle_HSBore", 0.0, 0.0, 22.5, 50.5 + s, 69.5 + s, op="cut", target="TH_PACF_Saddle"),
        *cyl_z_cmds("TH_Saddle_ColletBore", 0.0, 0.0, 10.4, 70.5 + s, 77.0 + s, op="cut", target="TH_PACF_Saddle"),
        *multi_hole_z_cmds("TH_Saddle_GoliathM3", goliath_pts, M3_CLEAR_DIA, 70.5 + s, 76.5 + s, target="TH_PACF_Saddle"),
        *cyl_x_cmds("TH_Saddle_FanAirCut", 9.0, 15.5, 0.0, fan_z_ctr, 20.5, op="cut", target="TH_PACF_Saddle"),
        *multi_hole_x_cmds("TH_Saddle_FanM3", 11.5, 15.2, fan_hole_yz, 2.8, target="TH_PACF_Saddle"),
        *box_cmds("TH_Saddle_WireSlot", 4.0, 16.0, 6.5, 14.5, 50.0 + s, 70.0 + s, op="cut", target="TH_PACF_Saddle"),
        # 2x M3 heat-set bores on bottom DuctEar (>= 1.5 mm solid wall all around, 0 breach, clear of CPAP plenum!)
        *multi_hole_z_cmds("TH_Saddle_DuctM3", [(5.5, -14.8), (-1.5, -15.0)], M3_INSERT_DIA, 50.5 + s, 55.5 + s, target="TH_PACF_Saddle"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_cpap_nozzle_duct_detail() -> Path:
    """01_cpap_nozzle_duct.sc — Modular Snap-On Orange Twin-Cheek CPAP Nozzle with REAL HOLLOW AIR CHANNELS!"""
    out = PARTS_DIR / "01_cpap_nozzle_duct.sc"
    s = NOZ_SHIFT
    cheek_l_out = [
        (10.5,     10.2, 12.8, -13.5, -8.8),
        (28.0,     12.2, 21.5, -14.0, -9.2),
        (46.5 + s, 14.5, 24.5, -14.0, -9.2),
    ]
    cheek_r_out = [
        (10.5,     10.2, 12.8,   8.8, 13.5),
        (28.0,     12.2, 21.5,   9.2, 14.0),
        (46.5 + s, 14.5, 24.5,   9.2, 14.0),
    ]
    # Real hollow internal twin air ducts (1.2 mm walls -> open air jets aimed 2 mm below Volcano tip!)
    cheek_l_in = [
        (10.0,     11.0, 12.2, -12.6, -9.6),
        (28.0,     13.4, 20.3, -12.8, -10.4),
        (45.2 + s, 15.7, 23.3, -12.8, -10.4),
    ]
    cheek_r_in = [
        (10.0,     11.0, 12.2,   9.6, 12.6),
        (28.0,     13.4, 20.3,  10.4, 12.8),
        (45.2 + s, 15.7, 23.3,  10.4, 12.8),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Nozzle_Duct", parent="root", activate=True, grounded=True),
        *rect_loft_z_cmds("TH_CPAP_Duct", cheek_l_out, color=COL_ASA_ACCENT),
        *rect_loft_z_cmds("TH_CPAP_CheekR", cheek_r_out, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_Manifold", 14.5, 24.5, -14.0, 14.0, 28.0 + s, 46.45 + s, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_PlenumEar", 14.5, 24.5, -26.5, -13.0, 36.0 + s, 46.45 + s, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_MountTab", -4.5, 9.0, -17.8, -10.5, 46.45 + s, 50.95 + s, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_MountBridge", 8.5, 16.0, -13.6, -10.5, 46.45 + s, 50.95 + s, op="join", target="TH_CPAP_Duct"),
        # Hollow out the manifold plenum + inlet port + both cheek air exit jets!
        *box_cmds("TH_CPAP_PlenumCavity", 15.8, 23.2, -24.8, 12.6, 37.5 + s, 45.0 + s, op="cut", target="TH_CPAP_Duct"),
        *cyl_z_cmds("TH_CPAP_InletPort", 19.2, -19.5, 8.4, 44.0 + s, 47.0 + s, op="cut", target="TH_CPAP_Duct"),
        *rect_loft_z_cmds("TH_CPAP_JetCutL", cheek_l_in, op="cut", target="TH_CPAP_Duct"),
        *rect_loft_z_cmds("TH_CPAP_JetCutR", cheek_r_in, op="cut", target="TH_CPAP_Duct"),
        # 2x M3 mounting clearance holes in MountTab matching saddle bosses!
        *multi_hole_z_cmds("TH_CPAP_MountM3", [(5.5, -14.8), (-1.5, -15.0)], M3_CLEAR_DIA, 46.0 + s, 51.5 + s, target="TH_CPAP_Duct"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# PART C. DETAILED 2-PIECE INTERLOCKING PPA-CF CROSSING (WITH REAL MGN9C BOLT HOLES!)
# ==============================================================================

def build_crossing_2piece_detail(cx_w: float, cy_w: float, build_full_hose: bool = True) -> Tuple[Path, Path, Path, Path, Path]:
    tip_x, tip_y = cx_w - D_CROSS, cy_w - D_CROSS
    barb_x, barb_y = cx_w + CPAP_BARB_DX, cy_w + CPAP_BARB_DY
    ptfe_x, ptfe_y = cx_w + PTFE_DX, cy_w + PTFE_DY

    cross_pts = [
        (cx_w + 12.2, cy_w + 12.2),
        (cx_w - 10.2, cy_w + 12.2),
        (cx_w - 10.2, cy_w + 18.4),
        (cx_w - 18.4, cy_w + 18.4),
        (cx_w - 23.0, cy_w + 6.0),
        (cx_w - 37.5, cy_w - 15.0),
        (cx_w - 37.5, cy_w - 26.0),
        (cx_w - 22.0, cy_w - 48.0),
        (cx_w - 3.0,  cy_w - 48.0),
        (cx_w - 1.5,  cy_w - 28.0),
        (cx_w + 18.4, cy_w - 18.4),
        (cx_w + 18.4, cy_w - 10.2),
        (cx_w + 12.2, cy_w - 10.2),
    ]
    clamp_bolts = [
        (-24.5,    -13.5,    "top"),
        (BOLT_XY,  -BOLT_XY, "top"),
        (-BOLT_XY,  BOLT_XY, "bottom"),
        (-13.5,    -24.5,    "top"),
    ]

    # Real HIWIN MGN9C 4-bolt pattern (15 mm across width x 10 mm along rail travel):
    # Lower MGN9C runs along Y -> width along X (+-7.5), travel along Y (+-5.0)!
    low_mgn9c_holes = [(cx_w - 7.5, cy_w - 5.0), (cx_w + 7.5, cy_w - 5.0), (cx_w + 7.5, cy_w + 5.0), (cx_w - 7.5, cy_w + 5.0)]
    # Upper MGN9C runs along X -> travel along X (+-5.0), width along Y (+-7.5)!
    up_mgn9c_holes = [(cx_w - 5.0, cy_w - 7.5), (cx_w + 5.0, cy_w - 7.5), (cx_w + 5.0, cy_w + 7.5), (cx_w - 5.0, cy_w + 7.5)]

    dx_t, dy_t = tip_x - TIP_NOMINAL[0], tip_y - TIP_NOMINAL[1]
    plenum_outer = [
        (58.8,            46.8 + dx_t, 15.2 + dy_t, 11.0),
        (71.0,            47.8 + dx_t, 14.4 + dy_t, 11.6),
        (86.0,            44.5 + dx_t, 13.2 + dy_t, 12.4),
        (102.0,           39.4 + dx_t, 11.8 + dy_t, 13.0),
        (CZ_LOW_BOT + .5, barb_x,      barb_y,      14.8),
    ]
    # Real hollow internal air passage through the ENTIRE CPAP plenum duct (1.5 mm walls)!
    plenum_inner = [
        (58.0,            46.8 + dx_t, 15.2 + dy_t, 8.0),
        (71.0,            47.8 + dx_t, 14.4 + dy_t, 8.6),
        (86.0,            44.5 + dx_t, 13.2 + dy_t, 9.4),
        (102.0,           39.4 + dx_t, 11.8 + dy_t, 10.0),
        (CZ_SPLIT + 0.5,  barb_x,      barb_y,      11.2),
    ]

    # --- 1. LOWER PPA-CF CROSSING HALF + HOLLOW MONOLITHIC CPAP PLENUM + REAL MGN9C COUNTERBORES ---
    p_low = PARTS_DIR / "01_crossing_lower_pacf.sc"
    low_cmds: List[sc.Cmd] = [
        sc.new_component("Crossing_Lower_PACF", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_Lower_Deck", cross_pts, CZ_LOW_BOT, CZ_SPLIT - 0.05, radii=1.8, color=COL_PACF_LOWER),
        *box_cmds("Lower_WrapLip_L", cx_w - 12.2, cx_w - 10.1, cy_w - 10.0, cy_w + 10.0, CZ_LOW_BOT - 3.5, CZ_LOW_BOT, op="join", target="Crossing_Lower_Deck"),
        *circle_loft_z_cmds("Lower_CPAP_PlenumDuct", plenum_outer, op="join", target="Crossing_Lower_Deck"),
        *circle_loft_z_cmds("Lower_CPAP_PlenumBore", plenum_inner, op="cut", target="Crossing_Lower_Deck"),
        *cyl_z_cmds("Lower_PTFE_Hole", ptfe_x, ptfe_y, 7.2, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, op="cut", target="Crossing_Lower_Deck"),
        # Real 15x10 mm HIWIN MGN9C M3 bolts (100% open from top before upper half bolts on!) + counterbores
        *multi_hole_z_cmds("Lower_MGN9C_M3", low_mgn9c_holes, M3_CLEAR_DIA, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        *multi_hole_z_cmds("Lower_MGN9C_CB", low_mgn9c_holes, M3_CB_DIA, CZ_SPLIT - 2.4, CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        # 4x M3 clamping holes (3x Voron Ø4.7 heat-set bores for top-down bolts + 1x Ø3.4 clearance for bottom-up NW bolt!)
        *multi_hole_z_cmds("Lower_ClampInserts", [(cx_w + bx, cy_w + by) for bx, by, d in clamp_bolts if d == "top"], M3_INSERT_DIA, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        *multi_hole_z_cmds("Lower_ClampClear", [(cx_w + bx, cy_w + by) for bx, by, d in clamp_bolts if d == "bottom"], M3_CLEAR_DIA, CZ_LOW_BOT - 1.0, CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
    ]
    sc.run_script(low_cmds, save_file=p_low, force_overwrite=True)

    # --- 2. UPPER PPA-CF CROSSING HALF + REAL MGN9C COUNTERBORES + RIBBED Ø15 CPAP BARB + 4x M3 SHCS ---
    p_up = PARTS_DIR / "01_crossing_upper_pacf.sc"
    up_cmds: List[sc.Cmd] = [
        sc.new_component("Crossing_Upper_PACF", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_Upper_Deck", cross_pts, CZ_SPLIT + 0.05, CZ_UP_TOP, radii=1.8, color=COL_PACF_UPPER),
        *box_cmds("Upper_WrapLip_F", cx_w - 10.0, cx_w + 10.0, cy_w - 12.2, cy_w - 10.1, CZ_UP_TOP, CZ_UP_TOP + 3.5, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_CPAP_Barb", barb_x, barb_y, 15.0, CZ_UP_TOP, CZ_UP_TOP + 18.0, op="join", target="Crossing_Upper_Deck"),
        # Retention hose-barb rib rings so corrugated CPAP hose grips securely!
        *cyl_z_cmds("Upper_CPAP_Rib1", barb_x, barb_y, 15.8, CZ_UP_TOP + 6.0, CZ_UP_TOP + 8.0, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_CPAP_Rib2", barb_x, barb_y, 15.8, CZ_UP_TOP + 13.0, CZ_UP_TOP + 15.0, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_CPAP_Bore", barb_x, barb_y, 11.2, CZ_SPLIT - 0.5, CZ_UP_TOP + 19.0, op="cut", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("Upper_PTFE_Hole", ptfe_x, ptfe_y, 7.2, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, op="cut", target="Crossing_Upper_Deck"),
        # Real 15x10 mm HIWIN MGN9C M3 bolts (100% open from below before halves join!) + bottom counterbores
        *multi_hole_z_cmds("Upper_MGN9C_M3", up_mgn9c_holes, M3_CLEAR_DIA, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, target="Crossing_Upper_Deck"),
        *multi_hole_z_cmds("Upper_MGN9C_CB", up_mgn9c_holes, M3_CB_DIA, CZ_SPLIT - 0.5, CZ_SPLIT + 2.4, target="Crossing_Upper_Deck"),
        # Removable USB-C ADXL345 / KUSBA bosses (15 mm standard pitch!) w/ real M3 tap bores (>= 2.3 mm wall, +1.4 mm clear of UpperBlock!)
        *cyl_z_cmds("ADXL_Boss1", cx_w - 19.6, cy_w - 5.0, 7.4, CZ_UP_TOP, CZ_UP_TOP + 2.8, op="join", target="Crossing_Upper_Deck"),
        *cyl_z_cmds("ADXL_Boss2", cx_w - 19.6, cy_w + 10.0, 7.4, CZ_UP_TOP, CZ_UP_TOP + 2.8, op="join", target="Crossing_Upper_Deck"),
        *multi_hole_z_cmds("ADXL_M3Bores", [(cx_w - 19.6, cy_w - 5.0), (cx_w - 19.6, cy_w + 10.0)], 2.8, CZ_SPLIT + 1.0, CZ_UP_TOP + 3.5, target="Crossing_Upper_Deck"),
        # Clamping holes: 3x Ø3.4 clearance for top-down bolts, 1x Ø4.7 insert for bottom-up NW bolt!
        *multi_hole_z_cmds("Upper_ClampClear", [(cx_w + bx, cy_w + by) for bx, by, d in clamp_bolts if d == "top"], M3_CLEAR_DIA, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, target="Crossing_Upper_Deck"),
        *multi_hole_z_cmds("Upper_ClampInsert", [(cx_w + bx, cy_w + by) for bx, by, d in clamp_bolts if d == "bottom"], M3_INSERT_DIA, CZ_SPLIT - 0.5, CZ_UP_TOP + 1.0, target="Crossing_Upper_Deck"),
    ]
    for idx, (bx, by, bdir) in enumerate(clamp_bolts):
        ux, uy = cx_w + bx, cy_w + by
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

    # --- 3. COAXIAL R=36 mm CONSTANT-ROUNDNESS Ø4 mm BOWDEN PTFE ARC ---
    p_ptfe = PARTS_DIR / "01_toolhead_ptfe.sc"
    m_th = tilted_hotend_matrix((tip_x, tip_y, TIP_NOMINAL[2]), clock_deg=0.0)
    c_collet = apply_mat(m_th, (0.0, 0.0, 81.5 + NOZ_SHIFT))
    th_r = math.radians(TILT_DEG)
    ct_r, st_r = math.cos(th_r), math.sin(th_r)
    ptfe_secs: List[Tuple[float, float, float, float]] = []
    for deg in (26.0, 20.0, 14.0, 7.0, 0.0):
        a = math.radians(deg)
        dr = PTFE_ARC_R * (math.cos(a) - ct_r)
        dz = PTFE_ARC_R * (st_r - math.sin(a))
        wx = c_collet[0] + dr / math.sqrt(2.0)
        wy = c_collet[1] + dr / math.sqrt(2.0)
        wz = c_collet[2] + dz
        ptfe_secs.append((wz, wx, wy, 4.0 / math.sqrt(math.cos(a))))
    ptfe_mid_x = min(ptfe_x + 12.0, 190.0)
    ptfe_mid_y = min(ptfe_y + 12.0, 190.0)
    ptfe_end_x = 0.65 * ptfe_x + 0.35 * 212.0
    ptfe_end_y = 0.65 * ptfe_y + 0.35 * 212.0
    ptfe_secs.extend([
        (CZ_SPLIT,             ptfe_x,     ptfe_y,     4.0),
        (CZ_UP_TOP + 1.5,      ptfe_x,     ptfe_y,     4.0),
        (Z_UP_STIFF_TOP + 8.,  ptfe_x + 2, ptfe_y + 2, 4.0),
        (Z_UP_STIFF_TOP + 36., ptfe_mid_x, ptfe_mid_y, 4.0),
        (Z_UP_STIFF_TOP + 92., ptfe_end_x, ptfe_end_y, 4.0),
    ])
    sc.run_script([
        sc.new_component("Toolhead_PTFE", parent="root", activate=True, grounded=True),
        *circle_loft_z_cmds("CHC_PTFE_Tube", ptfe_secs, color=COL_PTFE),
    ], save_file=p_ptfe, force_overwrite=True)

    # --- 4. MIRRORED OVERHEAD Ø15 mm CORRUGATED CPAP UMBILICAL HOSES ---
    p_hose_q1 = PARTS_DIR / "01_cpap_hose_q1.sc"
    p_hose_q2 = PARTS_DIR / "01_cpap_hose_q2.sc"
    mani_y = ZPOST_IN - 10.0  # 230.0
    if build_full_hose:
        q1_secs = [
            (CZ_UP_TOP + 18.2,  barb_x,        barb_y,        15.5),
            (CZ_UP_TOP + 50.0,  22.0,          38.0,          15.5),
            (CZ_UP_TOP + 94.0,  26.0,          104.0,         15.5),
            (CZ_UP_TOP + 140.0, 32.0,          176.0,         15.5),
            (TOWER_Z_TOP - 8.2, 36.0,          mani_y,        15.5),
        ]
        q2_bx, q2_by = -barb_y, barb_x
        q2_secs = [
            (CZ_UP_TOP + 18.2,  q2_bx,         q2_by,         15.5),
            (CZ_UP_TOP + 48.0,  q2_bx - 16.0,  q2_by + 20.0,  15.5),
            (CZ_UP_TOP + 94.0,  -38.0,         112.0,         15.5),
            (CZ_UP_TOP + 140.0, -38.0,         178.0,         15.5),
            (TOWER_Z_TOP - 8.2, -36.0,         mani_y,        15.5),
        ]
    else:
        q1_secs = [
            (CZ_UP_TOP + 18.2, barb_x,        barb_y,        15.5),
            (CZ_UP_TOP + 48.0, barb_x + 12.0, barb_y + 14.0, 15.5),
            (CZ_UP_TOP + 80.0, barb_x + 18.0, barb_y + 32.0, 15.5),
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


# ==============================================================================
# PART D. DETAILED 1-PIECE SENDCUTSEND BENT 2.0 mm AL TAPERED Z-TRUSS STIFFENER
#         (1 SINGLE CANONICAL PART NUMBER INSTANCED 8x ACROSS ALL 4 QUADRANTS!)
# ==============================================================================

def sheet_ztruss_lower_y_detail_cmds(
    name: str,
    cx_w: float,
    y0: float,
    y1: float,
    include_root_tab: bool = True,
    n_win: int = 6,
) -> List[sc.Cmd]:
    """Production-detail 2.0 mm 5052-H32 Al Tapered Z-Truss (Lower Y-Arm):
      - Real 20 mm pitch HIWIN MGN9 M3 rail mounting holes (Ø3.4 mm) along the flat rail shelf,
      - 6 rounded-corner (R2.0 mm) laser-cut truss lightening windows along the 18 mm vertical web,
      - Tapered outboard stiffening flange (+17.5 tip -> +21.0 mm root),
      - Folded 90-deg root mounting flange with real HIWIN MGN9H (15x16 mm) M3 bolt pattern +
        integrated vertical GT2 belt-clamp ear reaching up to Z=144 (clamping X-drive front belt @ Z=139!).
    """
    t = STIFF_T
    web_x0, web_x1 = cx_w + CF_OFFSET_IN, cx_w + CF_OFFSET_IN + t
    flange_pts = [
        (web_x0, y0),
        (cx_w + STIFF_TIP_OUT, y0),
        (cx_w + STIFF_ROOT_OUT, y1),
        (web_x0, y1),
    ]
    # Real HIWIN MGN9 rail mounting holes every 20 mm along shelf centerline X = cx_w!
    rail_len = y1 - y0
    n_rail_holes = max(2, int((rail_len - 15.0) // 20.0) + 1)
    rail_hole_pts = [(cx_w, y0 + 7.5 + i * 20.0) for i in range(n_rail_holes) if (y0 + 7.5 + i * 20.0) < (y1 - 6.0)]

    cmds: List[sc.Cmd] = [
        *box_cmds(name, cx_w - 4.5, web_x1, y0, y1, Z_LOW_RAIL_BOT - t, Z_LOW_RAIL_BOT, color=COL_ALUM_SCS),
        *box_cmds(f"{name}_Web", web_x0, web_x1, y0, y1, Z_LOW_STIFF_BOT, Z_LOW_RAIL_BOT - t + 0.1, op="join", target=name),
        *poly_z_cmds(f"{name}_BotFlange", flange_pts, Z_LOW_STIFF_BOT, Z_LOW_STIFF_BOT + t, radii=0.0, op="join", target=name),
        *multi_hole_z_cmds(f"{name}_MGN9RailM3", rail_hole_pts, M3_CLEAR_DIA, Z_LOW_RAIL_BOT - t - 0.5, Z_LOW_RAIL_BOT + 0.5, target=name),
    ]
    if include_root_tab:
        # Folded 90-deg root mounting flange (mates outer vertical MGN9H carriage @ Y=MGN9H_FACE=199.0, Z=86..106!)
        # Plus integrated upper belt-clamp ear (X = cx-5..cx+8, Z = 108..146) gripping the North GT2 belt @ Z=139!
        root_pts_xz = [
            (cx_w - 10.0, Z_LOW_STIFF_BOT),
            (cx_w + STIFF_ROOT_OUT, Z_LOW_STIFF_BOT),
            (cx_w + STIFF_ROOT_OUT, Z_LOW_RAIL_BOT + 4.0),
            (cx_w + 8.0,  Z_LOW_RAIL_BOT + 4.0),
            (cx_w + 8.0,  Z_UP_STIFF_TOP - 6.0),   # Z = 146.0 (+4 mm clear under UpperX TopFlange @ Z=150!)
            (cx_w - 5.0,  Z_UP_STIFF_TOP - 6.0),
            (cx_w - 5.0,  Z_LOW_RAIL_BOT + 4.0),
            (cx_w - 10.0, Z_LOW_RAIL_BOT + 4.0),
        ]
        cmds.extend(poly_y_cmds(f"{name}_RootTab", root_pts_xz, y1, y1 + t, radii=1.5, op="join", target=name))
        # Real HIWIN MGN9H 4-bolt pattern (16 mm along X travel x 15 mm across Z height, centered on (cx+3, Z=97.0 -> 1.8 mm edge margin!))
        # + 2x M3 GT2 belt-clamp holes @ Z=139!
        mgn9h_x = cx_w + 3.0
        mgn9h_z = Z_LOW_STIFF_BOT + 11.0  # 97.0
        root_holes_xz = [
            (mgn9h_x - 8.0, mgn9h_z - 7.5), (mgn9h_x + 8.0, mgn9h_z - 7.5),
            (mgn9h_x + 8.0, mgn9h_z + 7.5), (mgn9h_x - 8.0, mgn9h_z + 7.5),
            (cx_w - 1.5, 139.0), (cx_w + 4.5, 139.0),
        ]
        cmds.extend(multi_hole_y_cmds(f"{name}_RootM3Holes", y1 - 0.5, y1 + t + 0.5, root_holes_xz, M3_CLEAR_DIA, target=name))

    # Rounded-corner (R2.0 mm) laser-cut truss lightening windows along the 18 mm vertical web!
    span = (y1 - y0) - 18.0
    if n_win > 0 and span > 20.0:
        pitch = span / n_win
        win_len = max(8.0, pitch - 7.0)
        z_lo, z_hi = Z_LOW_STIFF_BOT + 3.5, Z_LOW_RAIL_BOT - 3.5
        for i in range(n_win):
            wy0 = y0 + 9.0 + i * pitch
            wy1 = wy0 + win_len
            cmds.extend(poly_x_cmds(
                f"{name}_TrussWin{i}",
                [(wy0, z_lo), (wy1, z_lo), (wy1, z_hi), (wy0, z_hi)],
                web_x0 - 1.0, web_x1 + 1.0,
                radii=2.0,
                op="cut", target=name,
            ))
    return cmds


def sheet_ztruss_upper_x_detail_cmds(
    name: str,
    cy_w: float,
    x0: float,
    x1: float,
    include_root_tab: bool = True,
    n_win: int = 6,
) -> List[sc.Cmd]:
    """Exact 180-deg flipped production twin of Lower Y-Arm (8 IDENTICAL SendCutSend parts total!)."""
    t = STIFF_T
    web_y0, web_y1 = cy_w + CF_OFFSET_IN, cy_w + CF_OFFSET_IN + t
    flange_pts = [
        (x0, web_y0),
        (x1, web_y0),
        (x1, cy_w + STIFF_ROOT_OUT),
        (x0, cy_w + STIFF_TIP_OUT),
    ]
    rail_len = x1 - x0
    n_rail_holes = max(2, int((rail_len - 15.0) // 20.0) + 1)
    rail_hole_pts = [(x0 + 7.5 + i * 20.0, cy_w) for i in range(n_rail_holes) if (x0 + 7.5 + i * 20.0) < (x1 - 6.0)]

    cmds: List[sc.Cmd] = [
        *box_cmds(name, x0, x1, cy_w - 4.5, web_y1, Z_UP_RAIL_TOP, Z_UP_RAIL_TOP + t, color=COL_ALUM_SCS),
        *box_cmds(f"{name}_Web", x0, x1, web_y0, web_y1, Z_UP_RAIL_TOP + t - 0.1, Z_UP_STIFF_TOP, op="join", target=name),
        *poly_z_cmds(f"{name}_TopFlange", flange_pts, Z_UP_STIFF_TOP - t, Z_UP_STIFF_TOP, radii=0.0, op="join", target=name),
        *multi_hole_z_cmds(f"{name}_MGN9RailM3", rail_hole_pts, M3_CLEAR_DIA, Z_UP_RAIL_TOP - 0.5, Z_UP_RAIL_TOP + t + 0.5, target=name),
    ]
    if include_root_tab:
        # Folded 90-deg root tab (mates East outer vertical MGN9H @ X=199.0, Z=132..152) + lower belt-clamp ear to Z=92 (clamping East Y-belt @ Z=99!)
        root_pts_yz = [
            (cy_w - 10.0, Z_UP_RAIL_TOP - 4.0),
            (cy_w - 5.0,  Z_UP_RAIL_TOP - 4.0),
            (cy_w - 5.0,  Z_LOW_STIFF_BOT + 6.0),   # Z = 92.0 (+4 mm clear above LowerY BotFlange @ Z=88!)
            (cy_w + 8.0,  Z_LOW_STIFF_BOT + 6.0),
            (cy_w + 8.0,  Z_UP_RAIL_TOP - 4.0),
            (cy_w + STIFF_ROOT_OUT, Z_UP_RAIL_TOP - 4.0),
            (cy_w + STIFF_ROOT_OUT, Z_UP_STIFF_TOP),
            (cy_w - 10.0, Z_UP_STIFF_TOP),
        ]
        cmds.extend(poly_x_cmds(f"{name}_RootTab", root_pts_yz, x1, x1 + t, radii=1.5, op="join", target=name))
        mgn9h_y = cy_w + 3.0
        mgn9h_z = Z_UP_STIFF_TOP - 11.0  # 141.0 (1.8 mm solid aluminum edge margin!)
        root_holes_yz = [
            (mgn9h_y - 8.0, mgn9h_z - 7.5), (mgn9h_y + 8.0, mgn9h_z - 7.5),
            (mgn9h_y + 8.0, mgn9h_z + 7.5), (mgn9h_y - 8.0, mgn9h_z + 7.5),
            (cy_w - 1.5, 99.0), (cy_w + 4.5, 99.0),
        ]
        cmds.extend(multi_hole_x_cmds(f"{name}_RootM3Holes", x1 - 0.5, x1 + t + 0.5, root_holes_yz, M3_CLEAR_DIA, target=name))

    span = (x1 - x0) - 18.0
    if n_win > 0 and span > 20.0:
        pitch = span / n_win
        win_len = max(8.0, pitch - 7.0)
        z_lo, z_hi = Z_UP_RAIL_TOP + 3.5, Z_UP_STIFF_TOP - 3.5
        for i in range(n_win):
            wx0 = x0 + 9.0 + i * pitch
            wx1 = wx0 + win_len
            cmds.extend(poly_y_cmds(
                f"{name}_TrussWin{i}",
                [(wx0, z_lo), (wx1, z_lo), (wx1, z_hi), (wx0, z_hi)],
                web_y0 - 1.0, web_y1 + 1.0,
                radii=2.0,
                op="cut", target=name,
            ))
    return cmds


def build_scs_ztruss_parts(cx_w: float = CX_NOM, cy_w: float = CY_NOM) -> Tuple[Path, Path]:
    """Export standalone manufacturable SendCutSend Z-truss `.sc` files (Lower Y & Upper X)."""
    p_low = PARTS_DIR / "02_scs_ztruss_lower_y.sc"
    sc.run_script([
        sc.new_component("SCS_ZTruss_LowerY", parent="root", activate=True, grounded=True),
        *sheet_ztruss_lower_y_detail_cmds("Q1_SheetStiff_LowerY", cx_w, CANT_TIP, MGN9H_FACE - STIFF_T, include_root_tab=True, n_win=6),
    ], save_file=p_low, force_overwrite=True)

    p_up = PARTS_DIR / "02_scs_ztruss_upper_x.sc"
    sc.run_script([
        sc.new_component("SCS_ZTruss_UpperX", parent="root", activate=True, grounded=True),
        *sheet_ztruss_upper_x_detail_cmds("Q1_SheetStiff_UpperX", cy_w, CANT_TIP, MGN9H_FACE - STIFF_T, include_root_tab=True, n_win=6),
    ], save_file=p_up, force_overwrite=True)
    return p_low, p_up


def build_asm_toolhead_detail_v4() -> Path:
    """Detailed isolated toolhead + 2-piece PPA-CF crossing + hollow CPAP duct + detailed Z-truss snippets."""
    out = CAD_DIR / "asm_toolhead_detail.sc"
    p_chc = build_ref_chc_xl_detail()
    p_fan = build_ref_fan_2510_detail()
    p_ring = build_scs_thermal_ring()
    p_sad = build_toolhead_saddle_detail()
    p_duct = build_cpap_nozzle_duct_detail()
    p_low, p_up, p_ptfe, p_hose_stub, _ = build_crossing_2piece_detail(CX_NOM, CY_NOM, build_full_hose=False)

    m_saddle = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=0.0)
    m_chc = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=MELTZONE_CLOCK_DEG)
    m_fan_world = matmul(m_saddle, rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5 + NOZ_SHIFT))

    p_snip = PARTS_DIR / "01_toolhead_crossing_snippet.sc"
    sc.run_script([
        sc.new_component("Crossing_Rails_Snippet", parent="root", activate=True, grounded=True),
        *box_cmds("Snip_LowerMGN9", CX_NOM - 4.5, CX_NOM + 4.5, CANT_TIP, CX_NOM + 50.0, Z_LOW_RAIL_BOT, Z_LOW_RAIL_BOT + 6.5, color=COL_STEEL_RAIL),
        *box_cmds("Snip_LowerBlock", CX_NOM - 10.0, CX_NOM + 10.0, CY_NOM - 14.45, CY_NOM + 14.45, Z_LOW_RAIL_BOT + 1.8, CZ_LOW_BOT, color=COL_MGN_BLOCK),
        *box_cmds("Snip_LowerBlockCut", CX_NOM - 4.6, CX_NOM + 4.6, CY_NOM - 15.0, CY_NOM + 15.0, Z_LOW_RAIL_BOT + 1.5, Z_LOW_RAIL_BOT + 6.6, op="cut", target="Snip_LowerBlock"),
        *sheet_ztruss_lower_y_detail_cmds("Snip_LowerSheetStiff", CX_NOM, CANT_TIP, CX_NOM + 50.0, include_root_tab=False, n_win=3),
        *box_cmds("Snip_UpperMGN9", CANT_TIP, CX_NOM + 50.0, CY_NOM - 4.5, CY_NOM + 4.5, Z_UP_RAIL_TOP - 6.5, Z_UP_RAIL_TOP, color=COL_STEEL_RAIL),
        *box_cmds("Snip_UpperBlock", CX_NOM - 14.45, CX_NOM + 14.45, CY_NOM - 10.0, CY_NOM + 10.0, CZ_UP_TOP, Z_UP_RAIL_TOP - 1.8, color=COL_MGN_BLOCK),
        *box_cmds("Snip_UpperBlockCut", CX_NOM - 15.0, CX_NOM + 15.0, CY_NOM - 4.6, CY_NOM + 4.6, Z_UP_RAIL_TOP - 6.6, Z_UP_RAIL_TOP - 1.5, op="cut", target="Snip_UpperBlock"),
        *sheet_ztruss_upper_x_detail_cmds("Snip_UpperSheetStiff", CY_NOM, CANT_TIP, CX_NOM + 50.0, include_root_tab=False, n_win=3),
    ], save_file=p_snip, force_overwrite=True)

    cmds: List[sc.Cmd] = [
        sc.insert_design(p_chc, name="Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(p_ring, name="TH_SCS_ThermalRing", parent=0, matrix=m_saddle),
        sc.insert_design(p_sad, name="Toolhead_Saddle_PACF", parent=0, matrix=m_saddle),
        sc.insert_design(p_duct, name="CPAP_Nozzle_Duct", parent=0, matrix=m_saddle),
        sc.insert_design(p_fan, name="Ref_Fan_2510", parent=0, matrix=m_fan_world),
        sc.insert_design(p_low, name="Crossing_Lower_PACF", parent=0),
        sc.insert_design(p_up, name="Crossing_Upper_PACF", parent=0),
        sc.insert_design(p_ptfe, name="Toolhead_PTFE", parent=0),
        sc.insert_design(p_hose_stub, name="CPAP_Hose_Stub", parent=0),
        sc.insert_design(p_snip, name="Crossing_Rails_Ref", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="Benchy_Layer20_Ref", parent=0),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


if __name__ == "__main__":
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    build_ref_fan_4010()
    asm = build_asm_toolhead_detail_v4()
    build_scs_ztruss_parts(CX_NOM, CY_NOM)
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=asm, results=True)
    res0 = res[0] if isinstance(res, list) else res.get("results", [{}])[0]
    interfs = res0.get("interferences", [])
    print(f"V4 Toolhead Detail B-Rep Interferences: {len(interfs)}")
    for h in interfs:
        print(f"  ! {h.get('a')} <-> {h.get('b')} vol={h.get('volume_mm3', 0):.2f} mm3")
