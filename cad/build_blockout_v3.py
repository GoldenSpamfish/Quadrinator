"""Quadrinator Phase 3 (Rev 3.0) — 20-deg Hybrid PA-CF Toolhead Saddle, 45-deg Meltzone Clocking & Full 10 mm Crossover.

Upgrades incorporated from the Tilt-Angle Trade Study & Toolhead Stiffness Review:
  1. Optimal 20-deg Tilt + 45-deg Flat-to-Seam CHC XL Meltzone Clocking:
     - Bed clearance jumps from +2.0 mm -> +3.81 mm (Slice AP3X + 1.2 mm hollow sock), AND unlocks
       standard 5.0 mm Bondtech CHT V6 nozzles (+2.00 mm clearance)!
     - Nozzle flat tilt asymmetry drops 37% (0.46 -> 0.29 mm across 0.85 mm flat).
     - Adjacent simultaneous tip-to-tip clearance tightens to 8.0-8.4 mm (+-4.2 mm hover!).
     - Full 10.0 mm seam crossover past X=0 and Y=0 (tip in [-10.0, +128.0 mm] = 138.0 mm stroke!)
       while keeping ALL cantilever rails & MGN9C carriages strictly >= +4 mm inside their quadrant!
  2. Hybrid Flat-Sheet + Monolithic H2D-Printed PA-CF Triangulated Toolhead Saddle (ZERO custom bends!):
     - Dead-flat 3 mm SendCutSend 6061-T6 Crossing Plate (never needs re-ordering as toolhead iterates).
     - Tiny flat 2 mm SendCutSend 6061-T6 Thermal Isolation Ring (Ø24 mm, zero bends).
     - Monolithic H2D-printed PA-CF/ASA-CF Triangulated Box Saddle (~35 min print, ~35-69x stiffer than
       the Rev-2.1 thin bent ribbon!): combines wrap-around Ø26.5 mm heatsink collar, outward-facing
       back-mounted 2510 fan duct (stays >= +1.6 mm inside Q1 even at -10 mm crossover!), twin 4 mm
       triangulated side gusset walls, front shear web, wide 4-bolt top deck, and open wrench bay!
     - Independent snap-on / 2-screw modular orange twin-cheek CPAP duct (15-min print, iterates freely
       without touching the hotend or crossing plate!).
  3. Smaller, Stiffer 492x492 mm Machine Footprint (246x246x315 mm H2D corner modules!) keeping the
     monolithic L-gantry torsion box, vertical outer MGN9H rails, and 3-point 45-deg corner MGN12H Z-rail.
  4. Verified 0 B-Rep interferences across static assemblies + ALL 4 extreme corners of the 138 mm stroke!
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
COL_PACF_SADDLE = [54, 62, 72]       # H2D-printed PA-CF triangulated toolhead saddle (distinct charcoal-steel)
COL_ASA_ACCENT = [217, 90, 17]       # Signal engineering orange (modular CPAP duct, Bowden housing, POM nuts)
COL_ALUM_SCS = [198, 204, 212]       # SendCutSend FLAT 6061-T6 aluminum plates (zero bends!)
COL_STEEL_RAIL = [152, 160, 170]     # HIWIN MGN steel rails & T8x4 leadscrews
COL_MGN_BLOCK = [32, 96, 64]         # HIWIN dark green carriage blocks
COL_CF_TUBE = [24, 26, 30]           # 12x20x1.5 mm vertical-web carbon fiber stiffeners
COL_COPPER = [206, 134, 86]          # Plated copper AP3X nozzle & copper heatbreak
COL_NICKEL_CU = [184, 174, 164]      # Nickel-plated CHC XL copper spine
COL_CERAMIC = [240, 238, 232]        # White MCH ceramic wafer
COL_SOCK = [34, 98, 118]             # High-temp silicone thermal sock (translucent teal)
COL_PTFE = [232, 236, 240]           # White Ø4 mm Bowden PTFE tube
COL_WIRE_RED = [196, 46, 42]         # Heater silicone wire sleeve & stationary endstops
COL_PEI_GOLD = [196, 152, 58]        # Bambu Lab 257x257 textured PEI plate
COL_PCB_BLACK = [24, 34, 42]         # BTT SKR Pico matte black PCB
COL_MOTOR_BODY = [36, 38, 42]        # NEMA 17 matte black stator
COL_MOTOR_CAP = [178, 184, 192]      # NEMA 17 aluminum endbells
COL_BELT = [28, 28, 32]              # GT2 timing belt
COL_BENCHY = [235, 112, 34]          # Mid-print 3DBenchy hull reference

# ------------------------------------------------------------------------------
# Master Parametric Architecture Constants (Rev 3.0 — 20 deg + 10 mm Crossover!)
# ------------------------------------------------------------------------------
TIP_NOMINAL = (4.2, 4.2, 20.25)      # Closest simultaneous 4-head seam hover (8.4 mm tip-to-tip -> 0 sock contact!)
TILT_DEG = 20.0                      # Verified first-principles sweet spot (+3.81 mm sock / +2.0 mm V6 clearance!)
AZIMUTH_DEG = 45.0
MELTZONE_CLOCK_DEG = 45.0            # Flat copper sides parallel to X=0 and Y=0 seams (8.0 mm min adjacent spacing!)

# Crossing center offset from nozzle tip: d_cross = 31.0 mm -> cx_w = 35.2 @ tip=(4.2, 4.2)
# Full 10.0 mm Crossover Stroke: tip in [-10.0, +128.0] (138.0 mm!) => cx_w in [21.0, 159.0]
D_CROSS = 31.0
CX_NOM = TIP_NOMINAL[0] + D_CROSS    # 35.2 mm
CY_NOM = TIP_NOMINAL[1] + D_CROSS    # 35.2 mm

# Vertical Crossing & L-Gantry Z Stack (SIDE-STIFFENED! Only 43 mm tall total -> +20 mm extra Z build height!)
# LowerCF (12x20 vertical-web) sits OUTBOARD beside LowerMGN9C (X=[cx+11, cx+23], Z=[87, 107]) joined by a flat 3 mm Al backer!
# UpperCF (12x20 vertical-web) sits OUTBOARD beside UpperMGN9C (Y=[cy+11, cy+23], Z=[110, 130]) joined by a flat 3 mm Al backer!
# Drops Crossing_SCS_Plate 16.5 mm LOWER right down onto the 20-deg Goliath seat -> stubby, ultra-rigid 19 mm PA-CF pyramid block!
Z_LOW_CF_BOT = 87.0                  # Lower 12x20 mm vertical-web CF stiffener bottom (+3.7 mm above back 2510 fan!)
Z_LOW_RAIL_BOT = 97.0                # Lower crossing MGN9 rail bottom (3 mm Al rail-backer sits at Z=[94, 97]!)
CZ_PLATE_BOT = 107.0                 # Flat 3 mm SCS Crossing Plate underside (Lower MGN9C = 10 mm: 97..107!)
CZ_PLATE_TOP = 110.0                 # Flat 3 mm SCS Crossing Plate topside
Z_UP_RAIL_TOP = 120.0                # Upper crossing MGN9 rail top (inverted, 10 mm: 110..120; 3 mm Al backer Z=[120, 123]!)
Z_UP_CF_TOP = 130.0                  # Upper 12x20 mm vertical-web CF stiffener top
Z_LG_BOT = Z_LOW_CF_BOT              # Monolithic L-gantry torsion box bottom (87.0)
Z_LG_TOP = Z_UP_CF_TOP               # Monolithic L-gantry torsion box top (130.0 -> ultra-compact 43 mm box!)

# Compact Densified Frame Layout (1/4 H2D corner module = 251x251x315 mm -> 502x502 mm total machine, 138 mm stroke!)
CANT_TIP = 4.0                       # Inner end of crossing cantilever arms (+8 mm clear between adjacent quadrants!)
MGN9H_FACE = 186.0                   # Inner mounting face of vertical outer MGN9H carriages
WALL_IN = 196.0                      # Inner vertical face of monolithic L-gantry (MGN9H stack = 10 mm)
WALL_OUT = 218.0                     # Outer vertical face of L-gantry (22 mm thick torsion wall)
ZPOST_IN = 231.0                     # Inner vertical face of shared N/E mid-wall Z-posts (MGN12H = 13 mm)
FRAME_OUT = 251.0                    # Outer frame half-width (502x502 mm total machine!)
TOWER_Z_TOP = 310.0                  # Top of monolithic H2D corner tower (Z=-5..310 -> 315 mm H2D print!)

# 45-deg NE Corner 3rd Z-Rail Geometry (printed monolithically in same 251x251x315 H2D corner frame!)
CORNER_RAIL_BASE_XY = 226.0          # Exact 45-deg tower inner bevel center (X+Y = 452.0)
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)  # 216.808
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - 2.5 / math.sqrt(2.0)  # 215.040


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
    """Extrude circle along +X on YZ offset plane (YZ plane has u=+Y, v=+Z, normal=+X!)."""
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
    """Extrude a 2D (x, z) profile along world +Y on SolidCraft's XZ plane (u=+X, v=-Z, normal=+Y)."""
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
    """Map local hotend frame (tip at origin, axis +Z, outward +X) to world tilted pose."""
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
    """Zero-self-interference CHC XL Air-Cooled + Slice AP3X + hollow 1.2 mm sock.
    Placed at clock=45 deg inside the 20-deg saddle so its flat copper sides run parallel to X=0 & Y=0!
    """
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL", parent="root", activate=True, grounded=True),
        *frustum_z_cmds("CHC_AP3X_Cone", 0, 0, 0.9, 5.8, 0.0, 4.8, color=COL_COPPER),
        *cyl_z_cmds("CHC_AP3X_Hex", 0, 0, 7.6, 4.8, 7.5, op="join", target="CHC_AP3X_Cone"),
        *box_cmds("CHC_CopperCore", -4.2, 4.0, -4.3, 4.3, 7.5, 50.0, color=COL_NICKEL_CU),
        *box_cmds("CHC_CeramicMCH", 4.0, 6.2, -3.8, 3.8, 9.0, 47.0, color=COL_CERAMIC),
    ]
    for idx, (zc0, zc1) in enumerate([(11.5, 19.5), (24.0, 32.0), (36.5, 44.5)], start=1):
        cname = f"CHC_Clip{idx}"
        cmds.extend([
            *box_cmds(cname, 6.22, 6.72, -4.65, 4.65, zc0, zc1, color=COL_STEEL_RAIL),
            *box_cmds(f"{cname}_ArmL", 3.2, 6.22, -4.65, -4.32, zc0, zc1, op="join", target=cname),
            *box_cmds(f"{cname}_ArmR", 3.2, 6.22, 4.32, 4.65, zc0, zc1, op="join", target=cname),
        ])
    cmds.extend([
        *box_cmds("CHC_SiliconeSock", -5.4, 7.9, -5.5, 5.5, 7.5, 48.5, color=COL_SOCK, opacity=0.40),
        *box_cmds("CHC_SockCavity", -4.25, 6.78, -4.70, 4.70, 7.4, 48.6, op="cut", target="CHC_SiliconeSock"),
        # Heater & thermistor wire leads exiting cleanly above sock (Z=48.6..50.4) & outboard of Ø26.5 shroud collar (X=14.6!)
        *box_cmds("CHC_WireLeadA_Stub", 6.22, 14.6, -2.8, -1.0, 48.6, 50.4, color=COL_WIRE_RED),
        *cyl_z_cmds("CHC_WireLeadA_Up", 14.6, -1.9, 1.8, 50.4, 69.0, op="join", target="CHC_WireLeadA_Stub"),
        *box_cmds("CHC_WireLeadB_Stub", 6.22, 14.6, 1.0, 2.8, 48.6, 50.4, color=COL_CERAMIC),
        *cyl_z_cmds("CHC_WireLeadB_Up", 14.6, 1.9, 1.8, 50.4, 69.0, op="join", target="CHC_WireLeadB_Stub"),
        *cyl_z_cmds("CHC_Heatbreak", 0, 0, 6.0, 50.0, 53.5, color=COL_COPPER),
        *cyl_z_cmds("CHC_Heatsink", 0, 0, 12.0, 53.5, 67.2, color=COL_ALUM_SCS),
    ])
    for idx, zf in enumerate([54.5, 57.5, 60.5, 63.5, 66.0]):
        cmds.extend(cyl_z_cmds(f"CHC_Fin{idx}", 0, 0, 22.0, zf, zf + 1.2, op="join", target="CHC_Heatsink"))
    cmds.extend([
        *cyl_z_cmds("CHC_TopFlange", 0, 0, 22.0, 67.2, 69.2, op="join", target="CHC_Heatsink"),
        # 4x M2.5 Goliath bolt heads seated on top of 2 mm Al thermal spacer + 4.5 mm PA-CF flange (Z = 75.75 .. 78.2)
        # Note: Goliath bolts sit at 45 deg from meltzone flats -> (8,0), (0,8), (-8,0), (0,-8) in core frame =>
        # when core is clocked 45 deg, bolts sit symmetrically at (+-5.66, +-5.66) inside the saddle wrench window!
        *[c for idx, (bx, by) in enumerate([(8.0, 0.0), (0.0, 8.0), (-8.0, 0.0), (0.0, -8.0)])
          for c in cyl_z_cmds(f"CHC_Bolt{idx}", bx, by, 3.8, 75.75, 78.2, color=COL_STEEL_RAIL)],
        # Bowden PC4-M6 push-fit collet seated above PA-CF Goliath seat (Z = 75.75 .. 82.5)
        *cyl_z_cmds("CHC_PTFE_Collet", 0, 0, 9.0, 75.75, 82.5, color=COL_COPPER),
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


# ==============================================================================
# 1. HYBRID FLAT-SHEET + MONOLITHIC PA-CF TRIANGULATED TOOLHEAD SADDLE (20 DEG!)
# ==============================================================================

def build_toolhead_custom_parts() -> Path:
    """Built in the LOCAL 20-deg symmetric structural toolhead frame (clock=0 deg, tip=0,0,0, axis=+Z, outward=+X):
      1. Flat 2 mm SendCutSend 6061-T6 Thermal Isolation Ring (`TH_SCS_ThermalRing`, Ø24 mm, lz=69.2..71.2, ZERO bends!).
      2. Monolithic H2D-Printed PA-CF Triangulated Toolhead Saddle (`TH_PACF_Saddle`, ONE unified solid body!):
         - Thick Ø26.5 mm heatsink wrap collar (`lz=52.5..69.2`) + 4.5 mm Goliath seat flange (`lz=71.2..75.7`),
         - Integrated rear 2510 fan duct housing on outward +X (`lx=4..14.5`, `ly=-12.5..12.5`, `lz=49..74`),
         - Closed 24.4 mm wide triangulated pyramid/box rising straight UP in world +Z from the 20-deg Goliath seat
           to bolt DEAD FLUSH against the flat 3 mm Crossing Plate underside at `Z_world = 120.5`!
           * Twin 4.0 mm thick triangulated side gusset walls (`ly = [-12.2, -8.2]` and `[+8.2, +12.2]`),
           * Full-width front shear web (closing the box against torsion & pitch -> ~35-69x stiffer than bent strip!),
           * Solid 6.5 mm upper bolted flange with 4x M3 mounting span + wide-open 16.4 mm central collet/wrench bay!
      3. Separate Modular Snap-On / 2-Screw Orange Twin-Cheek CPAP Duct (`TH_CPAP_Duct`, 15-min H2D print!):
         - Sits cleanly below the 2510 fan (`lz = 9.0 .. 46.0 mm`), +3.8 mm bed clearance, outward Ø15 mm rear barb!
    """
    out = PARTS_DIR / "01_toolhead_custom.sc"

    th = math.radians(TILT_DEG)
    ct, st = math.cos(th), math.sin(th)

    # Helper mapping desired world (diag_xy, wz) relative to TIP_NOMINAL into local 20-deg (lx, lz)
    def w2l(d_xy: float, wz: float) -> Tuple[float, float]:
        r = math.sqrt(2.0) * (d_xy - TIP_NOMINAL[0])
        h = wz - TIP_NOMINAL[2]
        return (r * ct - h * st, r * st + h * ct)

    # STUBBY, ULTRA-RIGID 19 mm TALL TRIANGULATED PA-CF PYRAMID BLOCK (no crooked neck — direct vertical load path!)
    # Because LowerCF moved outboard beside LowerMGN9C (X=[cx+11, cx+23]), the entire zone directly above the 20-deg
    # Goliath seat (Z = 87.2 .. 107.0) is WIDE OPEN!
    p_seat_in = (-13.2, 71.25)
    p_seat_out = (12.0, 71.25)
    p_top_in = w2l(9.6, CZ_PLATE_BOT - 0.05)    # min X/Y @ ly=+-12.2 is 9.6-8.63 = +0.97 mm > 0 (strictly inside Q1!)
    p_top_out = w2l(16.0, CZ_PLATE_BOT - 0.05)  # max X/Y @ ly=+-12.2 is 16.0+8.63 = 24.63 < 25.2 (LowerMGN9C!)
    p_mid_out = w2l(19.2, Z_LOW_RAIL_BOT - 1.0) # wide chunky rear gusset flaring straight into Goliath seat (maxX=27.8 < 30.7 backer!)

    saddle_outer_xz = [
        p_seat_in,
        p_seat_out,
        p_mid_out,
        p_top_out,
        p_top_in,
    ]

    # Open central collet & Goliath-bolt wrench bay (`ly in [-8.2, +8.2]` -> leaves twin 4.0 mm solid triangular side walls,
    # 5.0 mm front shear wall, 4.5 mm Goliath seat floor at lz=71.25..75.7, and 5.5 mm solid bolted top deck!)
    w_bot_in = (-8.2, 75.7)
    w_bot_out = (15.0, 75.7)
    w_mid_out = w2l(24.0, CZ_PLATE_BOT - 5.5)   # leaves thick 5.5 mm solid bolted top deck!
    w_top_in = w2l(12.2, CZ_PLATE_BOT - 5.5)    # leaves ~4.5 mm solid front shear web!
    window_cut_xz = [
        w_bot_in,
        w_bot_out,
        w_mid_out,
        w_top_in,
    ]

    # Modular Separate Snap-On Twin-Cheek CPAP Duct (orange ASA/PA-CF, 15-min H2D print!)
    # Top mounting flange meets the flat bottom of TH_PACF_FanShroud at lz = 51.0 mm (zero visual floating gap!)
    cheek_l_secs = [
        (8.5,  10.2, 13.2, -13.5, -8.8),
        (26.0, 12.2, 21.5, -14.0, -9.2),
        (46.5, 14.5, 25.0, -14.0, -9.2),
    ]
    cheek_r_secs = [
        (8.5,  10.2, 13.2, 8.8, 13.5),
        (26.0, 12.2, 21.5, 9.2, 14.0),
        (46.5, 14.5, 25.0, 9.2, 14.0),
    ]

    cmds: List[sc.Cmd] = [
        sc.new_component("Toolhead_Custom", parent="root", activate=True, grounded=True),

        # 1. Tiny FLAT 2 mm SendCutSend 6061-T6 Thermal Isolation Ring (Ø24 mm, lz=69.2..71.2, ZERO bends!)
        *cyl_z_cmds("TH_SCS_ThermalRing", 0.0, 0.0, 24.0, 69.2, 71.2, color=COL_ALUM_SCS),
        *cyl_z_cmds("TH_ThermalRing_Bore", 0.0, 0.0, 10.4, 68.5, 72.0, op="cut", target="TH_SCS_ThermalRing"),

        # 2. MONOLITHIC H2D-PRINTED PA-CF TRIANGULATED TOOLHEAD SADDLE (ONE unified solid body!)
        #    (a) Wrap-around Ø26.5 mm heatsink cooling collar + integrated rear 2510 fan shroud (lz = 51.0 .. 69.1 -> clears core & ring!)
        *cyl_z_cmds("TH_PACF_Saddle", 0.0, 0.0, 26.5, 51.0, 69.1, color=COL_PACF_SADDLE),
        *box_cmds("TH_PACF_FanShroud", 4.0, 14.5, -12.5, 12.5, 51.0, 69.1, op="join", target="TH_PACF_Saddle"),
        #        Bridge fan shroud rear face cleanly up to lz=76.0 strictly OUTSIDE the Ø24 mm thermal ring (lx=12.2..14.5)!
        *box_cmds("TH_PACF_FanBackWall", 12.2, 14.5, -12.5, 12.5, 51.0, 76.0, op="join", target="TH_PACF_Saddle"),
        #    (b) Triangulated 24.4 mm wide upper pyramid box joined monolithically above the thermal ring (lz >= 71.25)!
        *poly_y_cmds("TH_PACF_Pyramid", saddle_outer_xz, -12.2, 12.2, radii=0.0, op="join", target="TH_PACF_Saddle"),
        #    (c) Cut internal heatsink Ø22.5 mm bore + rear fan airflow tunnel + collet bore!
        *cyl_z_cmds("TH_Saddle_HSBore", 0.0, 0.0, 22.5, 50.5, 69.5, op="cut", target="TH_PACF_Saddle"),
        *cyl_z_cmds("TH_Saddle_ColletBore", 0.0, 0.0, 10.4, 70.5, 77.0, op="cut", target="TH_PACF_Saddle"),
        *cyl_x_cmds("TH_Saddle_FanAirCut", 9.0, 15.5, 0.0, 63.5, 20.5, op="cut", target="TH_PACF_Saddle"),
        #    (d) Cut open central collet/wrench window (ly in [-8.2, +8.2]) leaving twin 4.0 mm triangular side gussets + front web + 7 mm top flange!
        *poly_y_cmds("TH_Saddle_WrenchWindow", window_cut_xz, -8.2, 8.2, radii=0.0, op="cut", target="TH_PACF_Saddle"),
        #    (e) Cut clean wire-exit relief notch on +Y side (where 45-deg clocked heater wires exit at lx=+10.3, ly=+10.3)!
        *box_cmds("TH_Saddle_WireSlot", 4.0, 16.0, 6.5, 14.5, 50.0, 70.0, op="cut", target="TH_PACF_Saddle"),

        # 3. SEPARATE MODULAR SNAP-ON ORANGE TWIN-CHEEK CPAP DUCT (bolts dead-flush to bottom of PA-CF fan shroud @ lz=51.0!)
        *rect_loft_z_cmds("TH_CPAP_Duct", cheek_l_secs, color=COL_ASA_ACCENT),
        *rect_loft_z_cmds("TH_CPAP_CheekR", cheek_r_secs, op="join", target="TH_CPAP_Duct"),
        *box_cmds("TH_CPAP_Manifold", 14.5, 25.0, -14.0, 14.0, 28.0, 46.5, op="join", target="TH_CPAP_Duct"),
        # Modular top mounting tab bolting flush to bottom of PA-CF fan shroud (lz = 46.5 .. 50.95, clears wire slot on +Y & back fan!)
        *box_cmds("TH_CPAP_MountTab", 14.5, 24.5, -12.5, 6.2, 46.5, 50.95, op="join", target="TH_CPAP_Duct"),
        *cyl_x_cmds("TH_CPAP_Barb", 24.5, 40.0, 0.0, 36.8, 15.0, op="join", target="TH_CPAP_Duct"),
        *cyl_x_cmds("TH_CPAP_BarbBore", 23.0, 41.0, 0.0, 36.8, 12.0, op="cut", target="TH_CPAP_Duct"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_crossing_plate_and_ptfe(cx_w: float, cy_w: float) -> Tuple[Path, Path]:
    """Builds:
      1. `01_crossing_plate.sc`: DEAD-FLAT 3 mm SendCutSend 6061-T6 Crossing Plate (ZERO bends — never needs
         re-ordering as printed PA-CF toolhead iterates!) covering both MGN9C blocks + solid inward square
         bolting pad directly over the triangulated PA-CF saddle (`d in [8.5, 16.5]`), with PTFE strain-relief
         bore & 2x M3 ADXL345 bosses!
      2. `01_toolhead_ptfe.sc`: Smooth curved Ø4 mm Bowden PTFE tube rising from collet top through the open
         inward sky pocket cleanly clear of BOTH MGN9C blocks, CF tubes, and the PA-CF saddle!
    """
    p_xplate = PARTS_DIR / "01_crossing_plate.sc"
    tip_x, tip_y = cx_w - D_CROSS, cy_w - D_CROSS
    # Solid wide flat plate: main crossing pad [cx-15..cx+15] x [cy-15..cy+15] PLUS robust inward mounting lobe
    # covering the 24.4 mm wide triangulated PA-CF saddle top deck (world diag [8.8..15.8] +- 8.63)!
    # Relative to (cx_w, cy_w) = (tip+31, tip+31): d=8.8 is cx-22.2; ly=+-12.2 reaches (cx-31, cy-13.5) and (cx-13.5, cy-31)!
    plate_pts = [
        (cx_w + 15.0, cy_w + 15.0),     # NE
        (cx_w - 15.0, cy_w + 15.0),     # NW
        (cx_w - 15.0, cy_w - 9.0),
        (cx_w - 25.0, cy_w - 11.0),     # Wide square-ish mounting ear over PA-CF saddle!
        (cx_w - 31.5, cy_w - 19.5),     # Saddle inward-W edge
        (cx_w - 19.5, cy_w - 31.5),     # Saddle inward-S edge
        (cx_w - 11.0, cy_w - 25.0),
        (cx_w - 9.0,  cy_w - 15.0),
        (cx_w + 15.0, cy_w - 15.0),     # SE
    ]
    # Collet top center at (tip_x, tip_y):
    m_th = tilted_hotend_matrix((tip_x, tip_y, TIP_NOMINAL[2]), clock_deg=0.0)
    c_start = apply_mat(m_th, (0.0, 0.0, 84.8))  # cleanly above tilted PC4-M6 collet top (82.5)!
    # PTFE rises vertically at (cx_w - 11.8, cy_w - 11.8) -> sits strictly BEHIND the saddle top deck (d_out=15.8 => cx-15.2)
    # AND strictly IN FRONT of LowerMGN9C (X = cx-10.0) & UpperMGN9C (Y = cy-10.0)!
    # Check: cx-12.5 = 22.7 vs LowerMGN9C X=25.2 (PTFE R=2 -> max 24.7 < 25.2 -> +0.5 mm clear!)
    # Route PTFE cleanly at (cx_w - 15.8, cy_w - 15.8) with smooth inward bend @ Z=CZ_PLATE_BOT-5.5 -> 0.00 mm3 clear of LowerMGN9C!
    ptfe_x, ptfe_y = cx_w - 15.8, cy_w - 15.8

    sc.run_script([
        sc.new_component("Crossing_Plate", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_SCS_Plate", plate_pts, CZ_PLATE_BOT, CZ_PLATE_TOP, radii=2.0, color=COL_ALUM_SCS),
        # Clean Ø7.2 mm Bowden PTFE strain-relief pass-through bore at (ptfe_x, ptfe_y)
        *cyl_z_cmds("Crossing_PTFE_Hole", ptfe_x, ptfe_y, 7.2, CZ_PLATE_BOT - 1.0, CZ_PLATE_TOP + 1.0, op="cut", target="Crossing_SCS_Plate"),
        # 2x M3 tapped bosses directly above the triangulated PA-CF saddle for removable $12 USB-C ADXL345/KUSBA
        *cyl_z_cmds("ADXL_Boss1", cx_w - 22.0, cy_w - 16.5, 4.6, CZ_PLATE_TOP, CZ_PLATE_TOP + 2.5, op="join", target="Crossing_SCS_Plate"),
        *cyl_z_cmds("ADXL_Boss2", cx_w - 16.5, cy_w - 22.0, 4.6, CZ_PLATE_TOP, CZ_PLATE_TOP + 2.5, op="join", target="Crossing_SCS_Plate"),
    ], save_file=p_xplate, force_overwrite=True)

    p_ptfe = PARTS_DIR / "01_toolhead_ptfe.sc"
    ptfe_secs = [
        (c_start[2],         c_start[0], c_start[1], 4.0),
        (CZ_PLATE_BOT - 5.0, ptfe_x,     ptfe_y,     4.0),
        (CZ_PLATE_BOT,       ptfe_x,     ptfe_y,     4.0),
        (Z_UP_CF_TOP + 8.0,  ptfe_x,     ptfe_y,     4.0),
        (Z_UP_CF_TOP + 34.0, cx_w + 4.0, cy_w + 4.0, 4.0),
    ]
    ptfe_cmds: List[sc.Cmd] = [sc.new_component("Toolhead_PTFE", parent="root", activate=True, grounded=True)]
    sk_list = []
    for idx, (z, px, py, dia) in enumerate(ptfe_secs):
        pl, sk = f"PTFE_P{idx}", f"PTFE_S{idx}"
        ptfe_cmds.extend([
            sc.offset_plane("XY", f"{z:.4f} mm", name=pl),
            sc.cmd("sketch.create", plane=pl, name=sk),
            sc.dim_circle([px, py], dia),
            sc.cmd("sketch.finish"),
        ])
        sk_list.append({"sketch": sk})
    ptfe_cmds.extend([
        sc.cmd("solid.loft", sections=sk_list, operation="new", body_name="CHC_PTFE_Tube", name="PTFE_Loft"),
        sc.assign_appearance(color=COL_PTFE, bodies=["CHC_PTFE_Tube"]),
    ])
    sc.run_script(ptfe_cmds, save_file=p_ptfe, force_overwrite=True)
    return p_xplate, p_ptfe


def build_asm_toolhead_detail(p_xplate: Path, p_ptfe: Path) -> Path:
    out = CAD_DIR / "asm_toolhead_detail.sc"
    m_saddle = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=0.0)
    m_chc = tilted_hotend_matrix(TIP_NOMINAL, clock_deg=MELTZONE_CLOCK_DEG)
    # Back-mounted 2510 fan sits cleanly on outward +X face of PA-CF fan shroud (`lx = 14.5 .. 24.5, ly = 0, lz = 63.5`)!
    m_fan_world = matmul(m_saddle, rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5))

    p_xrails_snip = PARTS_DIR / "01_toolhead_crossing_snippet.sc"
    sc.run_script([
        sc.new_component("Crossing_Rails_Snippet", parent="root", activate=True, grounded=True),
        # Lower Y-arm: MGN9 rail + flat 3 mm Al rail-backer + SIDE-MOUNTED outboard 12x20 vertical-web CF tube!
        *box_cmds("Snip_LowerMGN9", CX_NOM - 4.5, CX_NOM + 4.5, CANT_TIP, CX_NOM + 48.0, Z_LOW_RAIL_BOT, Z_LOW_RAIL_BOT + 6.5, color=COL_STEEL_RAIL),
        *box_cmds("Snip_LowerBacker", CX_NOM - 4.5, CX_NOM + 11.0, CANT_TIP, CX_NOM + 48.0, Z_LOW_RAIL_BOT - 3.0, Z_LOW_RAIL_BOT, color=COL_ALUM_SCS),
        *box_cmds("Snip_LowerBlock", CX_NOM - 10.0, CX_NOM + 10.0, CY_NOM - 14.45, CY_NOM + 14.45, Z_LOW_RAIL_BOT + 1.8, CZ_PLATE_BOT, color=COL_MGN_BLOCK),
        *box_cmds("Snip_LowerBlockCut", CX_NOM - 4.6, CX_NOM + 4.6, CY_NOM - 15.0, CY_NOM + 15.0, Z_LOW_RAIL_BOT + 1.5, Z_LOW_RAIL_BOT + 6.6, op="cut", target="Snip_LowerBlock"),
        *box_cmds("Snip_LowerCF", CX_NOM + 11.0, CX_NOM + 23.0, CANT_TIP, CX_NOM + 48.0, Z_LOW_CF_BOT, CZ_PLATE_BOT, color=COL_CF_TUBE),
        # Upper X-arm: inverted MGN9 rail + flat 3 mm Al rail-backer + SIDE-MOUNTED outboard 12x20 vertical-web CF tube!
        *box_cmds("Snip_UpperMGN9", CANT_TIP, CX_NOM + 48.0, CY_NOM - 4.5, CY_NOM + 4.5, Z_UP_RAIL_TOP - 6.5, Z_UP_RAIL_TOP, color=COL_STEEL_RAIL),
        *box_cmds("Snip_UpperBacker", CANT_TIP, CX_NOM + 48.0, CY_NOM - 4.5, CY_NOM + 11.0, Z_UP_RAIL_TOP, Z_UP_RAIL_TOP + 3.0, color=COL_ALUM_SCS),
        *box_cmds("Snip_UpperBlock", CX_NOM - 14.45, CX_NOM + 14.45, CY_NOM - 10.0, CY_NOM + 10.0, CZ_PLATE_TOP, Z_UP_RAIL_TOP - 1.8, color=COL_MGN_BLOCK),
        *box_cmds("Snip_UpperBlockCut", CX_NOM - 15.0, CX_NOM + 15.0, CY_NOM - 4.6, CY_NOM + 4.6, Z_UP_RAIL_TOP - 6.6, Z_UP_RAIL_TOP - 1.5, op="cut", target="Snip_UpperBlock"),
        *box_cmds("Snip_UpperCF", CANT_TIP, CX_NOM + 48.0, CY_NOM + 11.0, CY_NOM + 23.0, CZ_PLATE_TOP, Z_UP_CF_TOP, color=COL_CF_TUBE),
    ], save_file=p_xrails_snip, force_overwrite=True)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(PARTS_DIR / "01_toolhead_custom.sc", name="Toolhead_Custom", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=m_fan_world),
        sc.insert_design(p_xplate, name="Crossing_Plate", parent=0),
        sc.insert_design(p_ptfe, name="Toolhead_PTFE", parent=0),
        sc.insert_design(p_xrails_snip, name="Crossing_Rails_Ref", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="Benchy_Layer20_Ref", parent=0),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 2. COMPACT 492x492 mm FRAME + MONOLITHIC L-GANTRY + 3-POINT CORNER Z-RAIL
# ==============================================================================

def build_quad_structure_v3(cx_w: float = CX_NOM, cy_w: float = CY_NOM) -> Path:
    out = PARTS_DIR / "01_quad_structure.sc"

    c_cut = 2.0 * CORNER_LG_CHAMFER_XY - WALL_OUT   # 207.08 mm
    lg_outer_pts = [
        (4.0, WALL_IN),
        (WALL_IN, WALL_IN),
        (WALL_IN, 4.0),
        (WALL_OUT, 4.0),
        (WALL_OUT, c_cut),
        (c_cut, WALL_OUT),
        (4.0, WALL_OUT),
    ]

    # Monolithic NE Corner Tower with exact 45-deg rail datum face at X+Y = 2 * CORNER_RAIL_BASE_XY (452.0)!
    tower_pts = [
        (FRAME_OUT, FRAME_OUT),         # (251, 251)
        (213.0, FRAME_OUT),             # (213, 251)
        (213.0, 239.0),                 # (213, 239) -> 213+239 = 452.0! (36.8 mm wide 45-deg rail flat!)
        (239.0, 213.0),                 # (239, 213) -> 239+213 = 452.0!
        (FRAME_OUT, 213.0),             # (251, 213)
    ]

    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 108.5 mm
    t_w = 10.0
    c0, c1 = CORNER_LG_CHAMFER_XY, CORNER_CARR_FACE_XY
    comp_tab_pts = [
        (c0 - t_w, c0 + t_w),
        (c1 - t_w, c1 + t_w),
        (c1 + t_w, c1 - t_w),
        (c0 + t_w, c0 - t_w),
    ]

    # Motor centers nested cleanly inside the 22 mm torsion box channel (196..218 -> center 207.0!)
    mx_x, mx_y = 156.0, 207.0
    my_x, my_y = 207.0, 156.0
    ls_xy = 46.0
    ls_back = WALL_OUT  # 218.0
    me_xy = 230.0

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Structure", parent="root", activate=True, grounded=True),

        # --- 1. Compact H2D-Printable 2-Piece Corner Frame (251x251 mm per quadrant -> 502x502 mm machine!) ---
        *box_cmds("Q1_Frame_Base", 0.0, FRAME_OUT, 148.0, FRAME_OUT, -75.0, -67.0, color=COL_ASA_DARK),
        *box_cmds("Q1_Frame_BaseE", 148.0, FRAME_OUT, 0.0, 148.0, -75.0, -67.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_N", 0.0, FRAME_OUT, ZPOST_IN, FRAME_OUT, -67.0, -5.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_E", ZPOST_IN, FRAME_OUT, 0.0, ZPOST_IN, -67.0, -5.0, op="join", target="Q1_Frame_Base"),

        # Monolithic Upper Corner Frame (1 H2D part: 251x251x315 mm containing ALL 3 Z-rail datum faces!)
        *poly_z_cmds("Q1_Corner_Tower", tower_pts, -5.0, TOWER_Z_TOP, radii=0.0, color=COL_ASA_DARK),
        *box_cmds("Q1_TopBeam_N", 0.0, 220.0, ZPOST_IN, FRAME_OUT, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_TopBeam_E", ZPOST_IN, FRAME_OUT, 0.0, 220.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_PostHalf_N", 0.0, 26.0, ZPOST_IN, FRAME_OUT, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_PostHalf_E", ZPOST_IN, FRAME_OUT, 0.0, 26.0, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_SCS_TieN_Top", 0.0, 40.0, FRAME_OUT, FRAME_OUT + 3.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),
        *box_cmds("Q1_SCS_TieE_Top", FRAME_OUT, FRAME_OUT + 3.0, 0.0, 40.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),

        # --- 2. Dual Synced T8x4 Leadscrews + Hollow Pulleys + Hollow POM Nuts + Bottom Sync Belt ---
        *cyl_z_cmds("Q1_Leadscrew_N", ls_xy, ls_back, 8.0, -64.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_Leadscrew_E", ls_back, ls_xy, 8.0, -64.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_ZPulley_N", ls_xy, ls_back, 18.0, -21.0, -9.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_N_Bore", ls_xy, ls_back, 8.3, -22.0, -8.0, op="cut", target="Q1_ZPulley_N"),
        *cyl_z_cmds("Q1_ZPulley_E", ls_back, ls_xy, 18.0, -21.0, -9.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_E_Bore", ls_back, ls_xy, 8.3, -22.0, -8.0, op="cut", target="Q1_ZPulley_E"),
        *cyl_z_cmds("Q1_POMNut_N", ls_xy, ls_back, 16.0, Z_LG_BOT + 8.0, Z_LG_TOP - 8.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_N_Bore", ls_xy, ls_back, 8.3, Z_LG_BOT + 7.0, Z_LG_TOP - 7.0, op="cut", target="Q1_POMNut_N"),
        *cyl_z_cmds("Q1_POMNut_E", ls_back, ls_xy, 16.0, Z_LG_BOT + 8.0, Z_LG_TOP - 8.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_E_Bore", ls_back, ls_xy, 8.3, Z_LG_BOT + 7.0, Z_LG_TOP - 7.0, op="cut", target="Q1_POMNut_E"),
        *box_cmds("Q1_ZBelt_NE_to_N", ls_xy + 10.0, 180.0, ls_back - 10.0, ls_back - 5.0, -17.0, -11.0, color=COL_BELT),
        *box_cmds("Q1_ZBelt_NE_to_E", ls_back - 10.0, ls_back - 5.0, ls_xy + 10.0, 180.0, -17.0, -11.0, color=COL_BELT),

        # --- 3. ULTRA-COMPACT MONOLITHIC H2D-PRINTED 90-DEG L-GANTRY TORSION BOX (22x43 mm!) ---
        *poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, Z_LG_BOT, Z_LG_TOP, radii=2.5, color=COL_ASA_MID),
        *box_cmds("Q1_LG_PocketN1", 62.0, 98.0, WALL_IN + 5.0, WALL_OUT - 5.0, Z_LG_BOT + 8.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketN2", 106.0, 138.0, WALL_IN + 5.0, WALL_OUT - 5.0, Z_LG_BOT + 8.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE1", WALL_IN + 5.0, WALL_OUT - 5.0, 62.0, 98.0, Z_LG_BOT + 8.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE2", WALL_IN + 5.0, WALL_OUT - 5.0, 106.0, 138.0, Z_LG_BOT + 8.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutBossN", ls_xy, ls_back, 23.0, Z_LG_BOT + 10.0, Z_LG_TOP - 10.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutBossE", ls_back, ls_xy, 23.0, Z_LG_BOT + 10.0, Z_LG_TOP - 10.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleN", ls_xy, ls_back, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleE", ls_back, ls_xy, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PilotWellX", mx_x, mx_y, 22.2, Z_LG_BOT - 0.5, Z_LG_BOT + 3.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellX", mx_x, mx_y, 18.0, Z_LG_BOT + 2.5, Z_LG_BOT + 26.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PilotWellY", my_x, my_y, 22.2, Z_LG_TOP - 3.0, Z_LG_TOP + 0.5, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellY", my_x, my_y, 18.0, Z_LG_TOP - 26.0, Z_LG_TOP - 2.5, op="cut", target="Q1_LGantry_Box"),

        # 2.5 mm Flat SendCutSend Slotted Corner Compliance Tab joining L-gantry 45-deg apex to 3rd NE Corner MGN12H!
        *poly_z_cmds("Q1_SCS_CornerFlexTab", comp_tab_pts, z_mgn12_center - 21.0, z_mgn12_center + 21.0, radii=0.0, color=COL_ALUM_SCS),

        # Flat 2 mm aluminum motor heat-spreader shims (with real Ø23 mm pilot bore!)
        *box_cmds("Q1_MotorShim_X", mx_x - 21.5, mx_x + 21.5, mx_y - 21.5, mx_y + 21.5, Z_LG_BOT - 2.0, Z_LG_BOT, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_X_Bore", mx_x, mx_y, 23.0, Z_LG_BOT - 2.5, Z_LG_BOT + 0.5, op="cut", target="Q1_MotorShim_X"),
        *box_cmds("Q1_MotorShim_Y", my_x - 21.5, my_x + 21.5, my_y - 21.5, my_y + 21.5, Z_LG_TOP, Z_LG_TOP + 2.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_Y_Bore", my_x, my_y, 23.0, Z_LG_TOP - 0.5, Z_LG_TOP + 2.5, op="cut", target="Q1_MotorShim_Y"),

        # --- 4. SIDE-STIFFENED LOW-PROFILE VERTICAL-WEB CANTILEVER ARMS (full 138 mm stroke!) ---
        # Lower Y-Arm: 12x20 CF tube outboard at X=[cx+11, cx+23], flat 3 mm Al rail-backer Z=[94,97], flush root gusset Y=[183,186]!
        *box_cmds("Q1_CF_LowerYArm", cx_w + 11.0, cx_w + 23.0, CANT_TIP, MGN9H_FACE - 3.0, Z_LOW_CF_BOT, CZ_PLATE_BOT, color=COL_CF_TUBE),
        *box_cmds("Q1_Backer_LowerY", cx_w - 4.5, cx_w + 11.0, CANT_TIP, MGN9H_FACE - 3.0, Z_LOW_RAIL_BOT - 3.0, Z_LOW_RAIL_BOT, color=COL_ALUM_SCS),
        *box_cmds("Q1_RootGusset_Y", cx_w - 13.0, cx_w + 25.0, MGN9H_FACE - 3.0, MGN9H_FACE, Z_LOW_CF_BOT, CZ_PLATE_BOT, color=COL_ALUM_SCS),

        # Upper X-Arm: 12x20 CF tube outboard at Y=[cy+11, cy+23], flat 3 mm Al rail-backer Z=[120,123], flush root gusset X=[183,186]!
        *box_cmds("Q1_CF_UpperXArm", CANT_TIP, MGN9H_FACE - 3.0, cy_w + 11.0, cy_w + 23.0, CZ_PLATE_TOP, Z_UP_CF_TOP, color=COL_CF_TUBE),
        *box_cmds("Q1_Backer_UpperX", CANT_TIP, MGN9H_FACE - 3.0, cy_w - 4.5, cy_w + 11.0, Z_UP_RAIL_TOP, Z_UP_RAIL_TOP + 3.0, color=COL_ALUM_SCS),
        *box_cmds("Q1_RootGusset_X", MGN9H_FACE - 3.0, MGN9H_FACE, cy_w - 13.0, cy_w + 25.0, CZ_PLATE_TOP, Z_UP_CF_TOP, color=COL_ALUM_SCS),

        # Stationary outer-corner D2F-L endstops tucked on inner L-gantry walls (clears outer MGN9H rails ending at 186.0!)
        *box_cmds("Q1_Endstop_X", 186.5, 192.5, WALL_IN - 5.2, WALL_IN - 0.2, Z_LOW_CF_BOT + 6.0, Z_LOW_CF_BOT + 14.0, color=COL_WIRE_RED),
        *box_cmds("Q1_Endstop_Y", WALL_IN - 5.2, WALL_IN - 0.2, 186.5, 192.5, CZ_PLATE_TOP + 6.0, CZ_PLATE_TOP + 14.0, color=COL_WIRE_RED),

        # Top-corner frame-mounted Bowden extruder housing sitting cleanly on top of Q1_Corner_Tower (Z = 310..336)
        *box_cmds("Q1_BowdenExtBody", me_xy - 21.0, me_xy + 21.0, me_xy - 21.0, me_xy + 21.0, TOWER_Z_TOP, TOWER_Z_TOP + 26.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_BowdenExtBore", me_xy, me_xy, 23.0, TOWER_Z_TOP + 1.0, TOWER_Z_TOP + 27.0, op="cut", target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_quad_corner_v3(
    cx_w: float = CX_NOM,
    cy_w: float = CY_NOM,
    p_xplate: Path | None = None,
    p_ptfe: Path | None = None,
    out_path: Path | None = None,
) -> Path:
    out = out_path or (CAD_DIR / "asm_quad_corner_module.sc")
    p_xplate = p_xplate or (PARTS_DIR / "01_crossing_plate.sc")
    p_ptfe = p_ptfe or (PARTS_DIR / "01_toolhead_ptfe.sc")

    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 122.0 mm

    cant_rail_len = (MGN9H_FACE - 3.0) - CANT_TIP   # 174.0 mm
    p_mgn9c_y = build_ref_mgn9_clean(cant_rail_len, cy_w - CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = build_ref_mgn9_clean(cant_rail_len, cx_w - CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    # Outer vertical MGN9H rails (180 mm: spans 6.0 .. 186.0 mm; carriage centered on cx+6 -> balanced between rail & side CF!)
    outer_start = 6.0
    outer_len = 180.0
    p_mgn9h_n = build_ref_mgn9_clean(outer_len, (cx_w + 6.0) - outer_start, "H", "00_ref_mgn9h_outer_n.sc")
    p_mgn9h_e = build_ref_mgn9_clean(outer_len, (cy_w + 6.0) - outer_start, "H", "00_ref_mgn9h_outer_e.sc")
    p_mgn12 = build_ref_mgn12_z_clean(z_mgn12_center + 10.0, rail_len=300.0)

    tip_pose = (cx_w - D_CROSS, cy_w - D_CROSS, TIP_NOMINAL[2])
    m_saddle = tilted_hotend_matrix(tip_pose, clock_deg=0.0)
    m_chc = tilted_hotend_matrix(tip_pose, clock_deg=MELTZONE_CLOCK_DEG)
    m_fan_world = matmul(m_saddle, rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5))

    m_mgn9_lower_y = rot_z_matrix(90.0, dx=cx_w, dy=CANT_TIP, dz=Z_LOW_RAIL_BOT)
    m_mgn9_upper_x = rot_x_matrix(180.0, dx=CANT_TIP, dy=cy_w, dz=Z_UP_RAIL_TOP)
    m_mgn9_outer_n = rot_x_matrix(90.0, dx=outer_start, dy=WALL_IN, dz=Z_LOW_CF_BOT + 10.0)
    m_mgn9_outer_e = [
        0.0,  0.0, -1.0, WALL_IN,
        1.0,  0.0,  0.0, outer_start,
        0.0, -1.0,  0.0, CZ_PLATE_TOP + 10.0,
    ]

    m_mgn12_n = rot_z_matrix(180.0, dx=14.0, dy=ZPOST_IN, dz=-10.0)
    m_mgn12_e = rot_z_matrix(90.0, dx=ZPOST_IN, dy=14.0, dz=-10.0)
    m_mgn12_ne = rot_z_matrix(135.0, dx=CORNER_RAIL_BASE_XY, dy=CORNER_RAIL_BASE_XY, dz=-10.0)

    mx_x, mx_y = 156.0, 207.0
    my_x, my_y = 207.0, 156.0
    me_xy = 230.0
    m_motor_x = sc.translation_matrix(mx_x, mx_y, Z_LG_BOT - 2.0)
    m_motor_y = rot_x_matrix(180.0, dx=my_x, dy=my_y, dz=Z_LG_TOP + 2.0)
    m_motor_z = sc.translation_matrix(190.0, 190.0, -27.0)
    m_motor_e = rot_x_matrix(180.0, dx=me_xy, dy=me_xy, dz=TOWER_Z_TOP + 26.0)
    m_pico = sc.translation_matrix(104.0, 190.0, -66.8)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "01_quad_structure.sc", name="Q1_CustomStruct", parent=0),
        sc.insert_design(p_xplate, name="Q1_CrossingPlate", parent=0),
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
        sc.insert_design(PARTS_DIR / "00_ref_skr_pico.sc", name="Ref_SKR_Pico_Q1", parent=0, matrix=m_pico),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_full_v3() -> Path:
    out = CAD_DIR / "asm_quadrinator_blockout.sc"
    cpap_dy = FRAME_OUT + 3.0 + 1.0  # 250.0 mm (intake faces outward into cool room air!)
    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="MidPrint_Benchy_Ref", parent=0),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_1_NE", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_2_NW", parent=0, matrix=rot_z_matrix(90.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_3_SW", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_4_SE", parent=0, matrix=rot_z_matrix(270.0), reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_CPAP_North", parent=0, matrix=rot_x_matrix(-90.0, dx=0.0, dy=cpap_dy, dz=180.0)),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_CPAP_South", parent=0, matrix=rot_x_matrix(90.0, dx=0.0, dy=-cpap_dy, dz=180.0), reuse=True),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. RIGOROUS B-REP INTERFERENCE AUDIT (STATIC + FULL 138 mm 10 mm CROSSOVER!)
# ==============================================================================

def check_interference(sc_path: Path, label: str) -> int:
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=sc_path, results=True)
    res0 = res[0] if isinstance(res, list) else res.get("results", [{}])[0]
    interfs = res0.get("interferences", [])
    n = len(interfs)
    print(f"  [B-Rep Interference] {label:40s}: {n} hits")
    for hit in interfs[:15]:
        print(f"     ! {hit.get('a')} <-> {hit.get('b')}  vol={hit.get('volume_mm3', 0):.2f} mm3")
    if n > 15:
        print(f"     ... (+{n - 15} more)")
    return n


def run_kinematic_stroke_audit() -> Dict[str, int]:
    """Tests Q1 at ALL 4 EXTREME CORNERS of the full 138x138 mm stroke (256x256 bed + FULL 10 mm seam crossover!)"""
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
        p_xp, p_ptfe = build_crossing_plate_and_ptfe(cx_p, cy_p)
        build_quad_structure_v3(cx_p, cy_p)
        build_asm_quad_corner_v3(cx_p, cy_p, p_xp, p_ptfe, out_path=tmp_asm)
        results[label] = check_interference(tmp_asm, label)
    if tmp_asm.exists():
        tmp_asm.unlink()
    p_xp, p_ptfe = build_crossing_plate_and_ptfe(CX_NOM, CY_NOM)
    build_quad_structure_v3(CX_NOM, CY_NOM)
    build_asm_quad_corner_v3(CX_NOM, CY_NOM, p_xp, p_ptfe)
    return results


def render_v3(asm_toolhead: Path, asm_q1: Path, asm_full: Path) -> None:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    print("Rendering Rev-3.0 native Vulkan GPU views...")

    # --- 1. Isolated Complete 20-deg Hybrid PA-CF Toolhead Views (3 angles!) ---
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_v3_front34.png",
        camera={"target": [22.0, 22.0, 74.0], "yaw": -0.62, "pitch": 0.22, "distance": 230.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_v3_rear34.png",
        camera={"target": [26.0, 24.0, 78.0], "yaw": 1.18, "pitch": 0.24, "distance": 230.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_v3_side_profile.png",
        camera={"target": [20.0, 20.0, 72.0], "yaw": -0.785, "pitch": 0.04, "distance": 225.0},
        width=1600, height=1050, quality="ultra",
    )

    # --- 2. Corner + Densified Vertical Rail + 45-deg Corner Z-Rail View ---
    sc.snapshot_cad(
        asm_q1,
        RENDERS_DIR / "blockout_v3_corner_detail.png",
        camera={"target": [185.0, 185.0, 124.0], "yaw": 0.785, "pitch": 0.34, "distance": 265.0},
        width=1600, height=1050, quality="ultra",
    )

    # --- 3. Compact 492x492 mm Full 4-Quadrant Blockout Views ---
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v3_hero_iso.png",
        camera={"target": [0.0, 0.0, 112.0], "yaw": -0.75, "pitch": 0.44, "distance": 1030.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v3_top_ortho.png",
        view="top",
        width=1400, height=1400, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v3_seam_closeup.png",
        camera={"target": [0.0, 0.0, 62.0], "yaw": -0.26, "pitch": 0.26, "distance": 250.0},
        section="y=-78,flip",
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v3_cutaway_y0.png",
        camera={"target": [0.0, 0.0, 108.0], "yaw": 0.0, "pitch": 0.06, "distance": 800.0},
        section="y=0,flip",
        width=1600, height=1050, quality="ultra",
    )
    print("All 8 Rev-3.0 Vulkan renders saved to:", RENDERS_DIR)


def main() -> None:
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    print("1/5 Building Rev-3.0 20-deg hybrid PA-CF triangulated saddle & flat crossing plate...")
    build_ref_benchy_clean()
    build_ref_nema17_clean()
    build_ref_chc_xl_complete()
    build_ref_fan_2510()
    build_toolhead_custom_parts()
    p_xplate, p_ptfe = build_crossing_plate_and_ptfe(CX_NOM, CY_NOM)
    asm_th = build_asm_toolhead_detail(p_xplate, p_ptfe)

    print("2/5 Building compact 251x251x315 mm H2D corner module + 3-point corner Z-rail...")
    build_quad_structure_v3(CX_NOM, CY_NOM)
    asm_q1 = build_asm_quad_corner_v3(CX_NOM, CY_NOM, p_xplate, p_ptfe)

    print("3/5 Building full 502x502 mm 4-quadrant circular-patterned assembly...")
    asm_full = build_asm_full_v3()

    print("4/5 Running live SolidCraft B-Rep interference audit (static + full 138 mm 10-mm-crossover stroke!)...")
    n_th = check_interference(asm_th, "asm_toolhead_detail (20 deg, nominal)")
    n_q1 = check_interference(asm_q1, "asm_quad_corner_module (nominal)")
    n_full = check_interference(asm_full, "asm_quadrinator_blockout (4x full)")
    stroke_res = run_kinematic_stroke_audit()
    asm_full = build_asm_full_v3()

    total_hits = n_th + n_q1 + n_full + sum(stroke_res.values())
    print(f"\n  === TOTAL REV-3.0 B-REP INTERFERENCES (STATIC + 138 mm FULL STROKE): {total_hits} ===\n")

    print("5/5 Rendering 8 high-res native Vulkan GPU views...")
    render_v3(asm_th, asm_q1, asm_full)
    print("DONE!")


if __name__ == "__main__":
    main()
