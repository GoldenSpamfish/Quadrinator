"""Quadrinator Phase 3 (Rev 2.1) — Zero-Collision Detailed Toolhead, Densified Vertical Rails & 3-Point Corner Z-Rail.

Upgrades incorporated from Phase-3 visual critiques + B-Rep interference audit:
  1. Complete tilted CHC XL + crossing toolhead blockout (`cad/asm_toolhead_detail.sc`):
     - Optimal 33-deg tilt / 0-deg clocking (+2.0 mm bed clearance WITH hollow 1.2 mm silicone sock,
       symmetric 8.4 mm adjacent / 0.9 mm diagonal tip-to-tip).
     - Full hollow silicone sock, Slice AP3X acute cone, MCH wafer + 3 non-overlapping outer clips +
       outboard heater wire pigtail, Ø22 finned heatsink, Goliath 4xØ16 flange, PC4-M6 collet, and
       clean curved Ø4 mm Bowden PTFE tube passing cleanly inside the open inner quadrant corner.
     - Real 2510 (25x25x10 mm) axial heatsink fan + wrap-around shroud (`X_min = +3.6 mm`, 100% inside Q1).
     - Real 2-bend 2.5 mm SendCutSend 6061-T6 aluminum bracket rising on the INWARD (-X_local) side of
       the Goliath flange straight up to the Crossing Plate's inward diagonal wing (zero collision with
       Lower/Upper MGN9C blocks, CF tubes, or PTFE collet!).
     - Aerodynamic lofted twin-cheek remote CPAP part-cooling duct (built on XY offset planes — zero
       XZ mirroring!) with outward-rear Ø15 mm hose barb exiting cleanly BELOW the lower CF stiffener.
     - Spare M3 boss pads on crossing plate for removable $12 USB-C ADXL345/KUSBA tuning.
  2. Densified monolithic H2D-printed ASA/PA-CF 90-deg L-Gantry torsion box (`22x63 mm` vertical box wall):
     - Outer MGN9H rails mounted VERTICALLY on the inner L-gantry walls (`X=202 / Y=202`, facing inward).
     - Tall `12x20 mm` vertical-web CF cantilever stiffeners (`170 mm` span) giving full `256x256 mm`
       Bambu bed travel (`tip in [-2.5, +128.5 mm]`, `131 mm` stroke) with `+4.0 mm` end-of-stroke margin.
     - 3-point triangular Z-rail support per quadrant: shared N & E mid-wall MGN12H rails PLUS a **3rd
       45-deg NE Corner MGN12H rail** printed monolithically in the same H2D corner frame module (`257x257x315 mm`,
       fits Bambu H2D `325x320x325 mm`!), joined to the L-gantry apex via a slotted 2.5 mm SCS compliance tab
       to eliminate diagonal gantry teeter-totter pitch with zero 3-rail binding!
  3. Zero B-Rep interference discipline (`inspect.interference` == 0 across toolhead, Q1 module, full 4-quadrant
     assembly, AND full-stroke corner extreme checks!).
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
COL_ASA_MID = [68, 74, 84]           # H2D-printed monolithic L-gantry torsion box & fan shroud
COL_ASA_ACCENT = [217, 90, 17]       # Signal engineering orange (CPAP duct, Bowden housing, POM nuts)
COL_ALUM_SCS = [198, 204, 212]       # SendCutSend 6061-T6 aluminum plates, bent bracket & compliance tab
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
# Master Parametric Architecture Constants (Verified Full-Stroke + Zero-Clipping)
# ------------------------------------------------------------------------------
TIP_NOMINAL = (4.5, 4.5, 20.25)      # Closest simultaneous 4-head seam hover (9.0 mm tip-to-tip -> 0 sock contact!)
TILT_DEG = 33.0                      # Verified optimal CHC XL tilt (+2.0 mm sock clearance)
AZIMUTH_DEG = 45.0

# Crossing center offset from nozzle tip: d_cross = 42.0 mm -> cx_w = 46.5 @ tip=(4.5,4.5)
# Stroke: tip in [-5.0, +128.0] => cx_w in [37.0, 170.0] (full 256x256 mm Bambu bed + 5.0 mm seam overlap = 133 mm!)
D_CROSS = 42.0
CX_NOM = TIP_NOMINAL[0] + D_CROSS    # 46.5 mm
CY_NOM = TIP_NOMINAL[1] + D_CROSS    # 46.5 mm

# Vertical Crossing & L-Gantry Z Stack (at layer Z = 20.25 mm; sits cleanly ABOVE CHC XL flange Z=78.3!)
Z_LOW_CF_BOT = 80.5                  # Lower 12x20 mm vertical-web CF stiffener bottom
Z_LOW_RAIL_BOT = 100.5               # Lower crossing MGN9C rail bottom (CF = 20 mm tall)
CZ_PLATE_BOT = 110.5                 # 3 mm SCS Crossing Plate underside (Lower MGN9C = 10 mm)
CZ_PLATE_TOP = 113.5                 # 3 mm SCS Crossing Plate topside
Z_UP_RAIL_TOP = 123.5                # Upper crossing MGN9C rail top (inverted, 10 mm)
Z_UP_CF_TOP = 143.5                  # Upper 12x20 mm vertical-web CF stiffener top
Z_LG_BOT = Z_LOW_CF_BOT              # Monolithic L-gantry torsion box bottom (80.5)
Z_LG_TOP = Z_UP_CF_TOP               # Monolithic L-gantry torsion box top (143.5 -> 63 mm deep!)

# Radial Densified Frame Layout (1/4 H2D corner module = 257x257x315 mm -> fits H2D 325x320x325!)
CANT_TIP = 22.0                      # Inner end of crossing cantilever arms (+44 mm clear of neighbors!)
MGN9H_FACE = 192.0                   # Inner mounting face of vertical outer MGN9H carriages
WALL_IN = 202.0                      # Inner vertical face of monolithic L-gantry (MGN9H stack = 10 mm)
WALL_OUT = 224.0                     # Outer vertical face of L-gantry (22 mm thick torsion wall)
ZPOST_IN = 237.0                     # Inner vertical face of shared N/E mid-wall Z-posts (MGN12H = 13 mm)
FRAME_OUT = 257.0                    # Outer frame half-width (514x514 mm total machine!)
TOWER_Z_TOP = 310.0                  # Top of monolithic H2D corner tower (Z=-5..310 -> 315 mm H2D print!)

# 45-deg NE Corner 3rd Z-Rail Geometry (printed monolithically in same H2D corner frame part!)
# L-gantry back walls meet at (224,224). Outer 45-deg chamfer along X+Y = 442.0 (center 221.0, 221.0).
# 2.5 mm SCS slotted compliance tab bridges (221.0,221.0) -> (222.77,222.77).
# MGN12H (13.0 mm stack along (+0.7071,+0.7071)) places rail mounting base on tower at (231.96, 231.96)!
CORNER_RAIL_BASE_XY = 232.0          # Exact 45-deg tower inner bevel center (X+Y = 464.0)
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)  # 222.808
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - 2.5 / math.sqrt(2.0)  # 221.040


# ------------------------------------------------------------------------------
# Geometry & Transform Helpers (0-DOF, 0-Fix sketches on named XY offset planes)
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
    """Extrude a circle along +X on YZ offset plane (YZ plane has u=+Y, v=+Z, normal=+X!)."""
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
    """Multi-section loft of rectangles on XY offset planes: each tuple is (z, x0, x1, y0, y1).
    100% deterministic sign on XY planes (zero XZ solver flips!) and 0-DOF sketches.
    """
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
    """Extrude a 2D (x, z) profile along world +Y on SolidCraft's XZ plane.
    Verified from B-Rep render: SolidCraft's XZ sketch plane has u=+X, v=-Z, normal=+Y!
    So negate z -> (x, -z), offset plane by +y0, and extrude 'positive' for +Y!
    """
    dy = y1 - y0
    pl, sk = f"{name}_Pl", f"{name}_Sk"
    pts_uv = [(float(px), -float(pz)) for px, pz in pts_xz]
    # Note: negating v flips winding (CCW -> CW); reverse vertex & radii order so polygon stays strictly CCW!
    pts_uv = list(reversed(pts_uv))
    if isinstance(radii, (list, tuple)):
        radii_use: float | Sequence[float] = list(reversed(radii))
    else:
        radii_use = radii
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
    """Map local hotend frame (tip at origin, axis +Z, MCH ceramic on +X) to world tilted pose."""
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
# 0. CLEAN WATER-TIGHT ZERO-SELF-INTERFERENCE COTS REFERENCE PARTS (`00_ref_*`)
# ==============================================================================

def build_ref_benchy_clean() -> Path:
    """Zero-self-interference mid-print 3DBenchy hull silhouette (60x31 mm, Z=0..20.0 mm) centered at (0,0,0)."""
    out = PARTS_DIR / "00_ref_benchy_midprint.sc"
    hull_pts = [
        (-30.0, -13.5), (10.0, -15.5), (24.0, -10.5), (30.0, 0.0),
        (24.0, 10.5), (10.0, 15.5), (-30.0, 13.5),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Benchy_MidPrint", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Benchy_MidHull", hull_pts, 0.0, 20.0, radii=1.5, color=COL_BENCHY),
        # Etched staggered center seam guide lines sitting flush on top deck (Z=20.00..20.06 -> zero overlap!)
        *box_cmds("Benchy_SeamX", -0.35, 0.35, -15.0, 15.0, 20.0, 20.06, color=COL_ASA_DARK),
        *box_cmds("Benchy_SeamY_L", -29.0, -0.40, -0.35, 0.35, 20.0, 20.06, color=COL_ASA_DARK),
        *box_cmds("Benchy_SeamY_R", 0.40, 29.0, -0.35, 0.35, 20.0, 20.06, color=COL_ASA_DARK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_nema17_clean() -> Path:
    """StepperOnline 17HS16-2004S1 (42.3x42.3x40 mm, mounting face Z=0, body Z=-40..0, shaft + hollow 20T pulley)."""
    out = PARTS_DIR / "00_ref_nema17_40.sc"
    hw = 42.3 * 0.5
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_40", parent="root", activate=True, grounded=True),
        *box_cmds("NEMA17_RearCap", -hw, hw, -hw, hw, -40.0, -33.0, color=COL_MOTOR_CAP),
        *box_cmds("NEMA17_Stator", -hw, hw, -hw, hw, -33.0, -7.0, color=COL_MOTOR_BODY),
        *box_cmds("NEMA17_FrontCap", -hw, hw, -hw, hw, -7.0, 0.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, 2.0, 24.0, color=COL_STEEL_RAIL),
        # Hollow 20T GT2 pulley with real Ø5.2 mm shaft bore (zero self-interference!)
        *cyl_z_cmds("GT2_20T_Pulley", 0, 0, 16.0, 6.0, 21.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("GT2_20T_Bore", 0, 0, 5.2, 5.5, 21.5, op="cut", target="GT2_20T_Pulley"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn9_clean(
    length_mm: float,
    carriage_x: float,
    block_type: str,
    out_name: str,
) -> Path:
    """HIWIN MGN9 rail (9x6.5 mm, Z=0..6.5) + U-grooved MGN9C/MGN9H carriage (zero self-interference!)."""
    out = PARTS_DIR / out_name
    blen = 28.9 if block_type == "C" else 39.9
    x0, x1 = carriage_x - 0.5 * blen, carriage_x + 0.5 * blen
    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_MGN9{block_type}", parent="root", activate=True, grounded=True),
        *box_cmds(f"MGN9_Rail_{block_type}", 0.0, length_mm, -4.5, 4.5, 0.0, 6.5, color=COL_STEEL_RAIL),
        *box_cmds(f"MGN9{block_type}_Carriage", x0, x1, -10.0, 10.0, 1.8, 10.0, color=COL_MGN_BLOCK),
        # Cut exact rail clearance U-groove (9.2 x 6.6 mm) out of carriage block!
        *box_cmds(
            f"MGN9{block_type}_RailGroove",
            x0 - 0.5, x1 + 0.5, -4.6, 4.6, 1.5, 6.6,
            op="cut", target=f"MGN9{block_type}_Carriage",
        ),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn12_z_clean(z_carr_center: float, rail_len: float = 300.0) -> Path:
    """HIWIN MGN12 vertical Z-rail (12x8 mm, Z=0..rail_len) + U-grooved MGN12H carriage (27x45.4x13 mm)."""
    out = PARTS_DIR / "00_ref_mgn12h_280.sc"
    z0, z1 = z_carr_center - 22.7, z_carr_center + 22.7
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_MGN12H_Z", parent="root", activate=True, grounded=True),
        *box_cmds("MGN12_Rail", -6.0, 6.0, 0.0, 8.0, 0.0, rail_len, color=COL_STEEL_RAIL),
        *box_cmds("MGN12H_Carriage", -13.5, 13.5, 2.5, 13.0, z0, z1, color=COL_MGN_BLOCK),
        # Cut exact rail clearance U-groove (12.2 x 8.1 mm) out of carriage block!
        *box_cmds(
            "MGN12H_RailGroove",
            -6.1, 6.1, 2.0, 8.1, z0 - 0.5, z1 + 0.5,
            op="cut", target="MGN12H_Carriage",
        ),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_chc_xl_complete() -> Path:
    """Complete zero-self-interference Trianglelab CHC XL Air-Cooled + Slice AP3X nozzle + hollow 1.2 mm sock."""
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL", parent="root", activate=True, grounded=True),
        # 1. Slice BridgeMaster AP3X sharp conical V6 nozzle (Z = 0.0 .. 7.5 mm)
        *frustum_z_cmds("CHC_AP3X_Cone", 0, 0, 0.9, 5.8, 0.0, 4.8, color=COL_COPPER),
        *cyl_z_cmds("CHC_AP3X_Hex", 0, 0, 7.6, 4.8, 7.5, op="join", target="CHC_AP3X_Cone"),
        # 2. Bare slim nickel-plated copper meltzone spine (X in [-4.2, +4.0], Y in [-4.3, +4.3], Z = 7.5 .. 50.0)
        *box_cmds("CHC_CopperCore", -4.2, 4.0, -4.3, 4.3, 7.5, 50.0, color=COL_NICKEL_CU),
        # 3. White MCH ceramic wafer flush on +X outward face (X in [4.0, 6.2], Y in [-3.8, 3.8], Z = 9.0 .. 47.0)
        *box_cmds("CHC_CeramicMCH", 4.0, 6.2, -3.8, 3.8, 9.0, 47.0, color=COL_CERAMIC),
    ]
    # 4. Three non-overlapping stainless C-clips hugging OUTSIDE core+ceramic (zero overlap!)
    for idx, (zc0, zc1) in enumerate([(11.5, 19.5), (24.0, 32.0), (36.5, 44.5)], start=1):
        cname = f"CHC_Clip{idx}"
        cmds.extend([
            *box_cmds(cname, 6.22, 6.72, -4.65, 4.65, zc0, zc1, color=COL_STEEL_RAIL),
            *box_cmds(f"{cname}_ArmL", 3.2, 6.22, -4.65, -4.32, zc0, zc1, op="join", target=cname),
            *box_cmds(f"{cname}_ArmR", 3.2, 6.22, 4.32, 4.65, zc0, zc1, op="join", target=cname),
        ])
    cmds.extend([
        # 5. TRUE HOLLOW translucent 1.2 mm silicone thermal sock (outer [-5.4..7.9]x[-5.5..5.5], inner cavity cut!)
        *box_cmds("CHC_SiliconeSock", -5.4, 7.9, -5.5, 5.5, 7.5, 48.5, color=COL_SOCK, opacity=0.40),
        *box_cmds("CHC_SockCavity", -4.25, 6.78, -4.70, 4.70, 7.4, 48.6, op="cut", target="CHC_SiliconeSock"),
        # 6. Heater & thermistor insulated wire leads routed cleanly ABOVE silicone sock (Z=48.6..50.4) & outboard of Ø22 heatsink!
        *box_cmds("CHC_WireLeadA_Stub", 6.22, 12.2, -3.0, -1.0, 48.6, 50.4, color=COL_WIRE_RED),
        *cyl_z_cmds("CHC_WireLeadA_Up", 12.2, -2.0, 2.0, 50.4, 68.5, op="join", target="CHC_WireLeadA_Stub"),
        *box_cmds("CHC_WireLeadB_Stub", 6.22, 12.2, 1.0, 3.0, 48.6, 50.4, color=COL_CERAMIC),
        *cyl_z_cmds("CHC_WireLeadB_Up", 12.2, 2.0, 2.0, 50.4, 68.5, op="join", target="CHC_WireLeadB_Stub"),
        # 7. Copper-zirconia / SS304 heatbreak transition neck (Z = 50.0 .. 53.5)
        *cyl_z_cmds("CHC_Heatbreak", 0, 0, 6.0, 50.0, 53.5, color=COL_COPPER),
        # 8. Ø22 mm finned aluminum heatsink (Z = 53.5 .. 67.2) + Goliath 4xØ16 mm top flange (Z = 67.2 .. 69.2)
        *cyl_z_cmds("CHC_Heatsink", 0, 0, 12.0, 53.5, 67.2, color=COL_ALUM_SCS),
    ])
    for idx, zf in enumerate([54.5, 57.5, 60.5, 63.5, 66.0]):
        cmds.extend(cyl_z_cmds(f"CHC_Fin{idx}", 0, 0, 22.0, zf, zf + 1.2, op="join", target="CHC_Heatsink"))
    cmds.extend([
        *cyl_z_cmds("CHC_TopFlange", 0, 0, 22.0, 67.2, 69.2, op="join", target="CHC_Heatsink"),
        # 4x M2.5 Goliath mounting bolt heads sitting cleanly above 2.5 mm bent bracket pad (Z = 71.75 .. 74.2)
        *[c for idx, (bx, by) in enumerate([(5.66, 5.66), (-5.66, 5.66), (-5.66, -5.66), (5.66, -5.66)])
          for c in cyl_z_cmds(f"CHC_Bolt{idx}", bx, by, 4.0, 71.75, 74.2, color=COL_STEEL_RAIL)],
        # Bowden PC4-M6 push-fit collet seated above Goliath pad (Z = 71.75 .. 79.0; clears Ø10.5 bracket hole!)
        *cyl_z_cmds("CHC_PTFE_Collet", 0, 0, 9.2, 71.75, 79.0, color=COL_COPPER),
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_fan_2510() -> Path:
    """Standard 2510 (25x25x10 mm) 24V axial heatsink cooling fan (Z=0..10 mm)."""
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
# 1. ZERO-COLLISION TOOLHEAD CUSTOM PARTS & CROSSING PLATE
# ==============================================================================

def build_toolhead_custom_parts() -> Path:
    """Custom toolhead parts in LOCAL tilted CHC XL frame (tip = 0,0,0, axis = +Z, MCH = +X):
      1. 2-Bend 2.5 mm SendCutSend 6061-T6 Hotend Bracket (`TH_SCS_BentBracket`):
         - Lower pad sits flat on Goliath flange (`lz = 69.2 .. 71.7`, `lx = -12.0 .. +11.2`).
         - Rises vertically in world +Z from the INWARD (-lx=-12.0) edge up to `Z_world = 110.5`
           (stays strictly in `X,Y < 32`, clearing Lower/Upper MGN9C, Lower/Upper CF, AND PTFE collet!).
         - Top horizontal tab (`Z_world = 108.0 .. 110.5`) extends cleanly under the Crossing Plate's
           inward diagonal mounting wing!
      2. Wrap-Around 2510 Heatsink Fan Shroud (`Y_local = +14.5 .. +24.5` -> `X_min = +3.6 mm`, strictly inside Q1!).
      3. Aerodynamic Multi-Section Lofted Twin-Cheek Remote CPAP Duct (XY offset lofts -> ZERO XZ mirroring!)
         with outward-rear Ø15 mm hose barb exiting cleanly BELOW `LowerCF` (`Z_world ≈ 45..52 mm`)!
    """
    out = PARTS_DIR / "01_toolhead_custom.sc"

    # Compute exact 2-bend bracket profile in LOCAL XZ plane!
    # Local -> World Z is: wz = 20.25 + lz*cos33 - lx*sin33.
    # Unit vector of world +Z in local XZ is: u_z = (-sin33, cos33).
    # Unit vector of world horizontal outward (+diag) in local XZ is: u_h = (cos33, sin33).
    th = math.radians(TILT_DEG)
    ct, st = math.cos(th), math.sin(th)
    t_al = 2.5

    # Lower pad: lx in [-12.0, +11.2], lz in [69.2, 71.7]
    # Bend 1 at (-12.0, 69.2) rises straight UP along u_z = (-st, ct) to world Z = CZ_PLATE_BOT (110.5)!
    # Bend 2 bends 90 deg INWARD (-u_h) under the Crossing Plate's open inward wing (100% clear of PTFE & LowerMGN9C!)
    x0_b, z0_b = -12.0, 69.2
    wz0 = TIP_NOMINAL[2] + z0_b * ct - x0_b * st
    h_rise = CZ_PLATE_BOT - wz0          # ~25.68 mm vertical rise in world Z!
    L_top = 11.5                         # Horizontal inward top tab under Crossing Plate wing (Z = 108.0..110.5)!

    # Trace closed 2.5 mm thick Z-bracket CCW in local (x, z):
    # p0 = (11.2, 69.2) lower pad outer-bottom
    # p1 = (-12.0, 69.2) bend-1 outer corner (lower-left)
    # p2 = bend-2 inner-bottom corner (offset down t_al from CZ_PLATE_BOT along -u_z)
    # p3 = top tab inward-bottom tip
    # p4 = top tab inward-top tip (sits flush on world Z = CZ_PLATE_BOT = 110.5!)
    # p5 = bend-2 outer-top corner (on world Z = 110.5, offset +t_al along +u_h from vertical outer wall!)
    # p6 = bend-1 inner corner (intersect inner vertical wall with lz = 71.7)
    # p7 = (11.2, 71.7) lower pad outer-top
    p0 = (11.2, 69.2)
    p1 = (x0_b, z0_b)
    p2_top = (p1[0] - h_rise * st, p1[1] + h_rise * ct)             # where outer vertical wall hits Z = 110.5
    p2 = (p2_top[0] + t_al * st, p2_top[1] - t_al * ct)             # inner corner of bend 2 (Z = 108.0)
    p3 = (p2[0] - L_top * ct, p2[1] - L_top * st)                   # inward tip bottom (Z = 108.0)
    p4 = (p2_top[0] - L_top * ct, p2_top[1] - L_top * st)           # inward tip top (Z = 110.5)
    p5 = (p2_top[0] + t_al * ct, p2_top[1] + t_al * st)             # outer corner of bend 2 (Z = 110.5)
    # Inner vertical wall passes through p5 along -u_z = (+st, -ct); intersect with lz = 71.7:
    s_in1 = (p5[1] - (69.2 + t_al)) / ct
    p6 = (p5[0] + s_in1 * st, 69.2 + t_al)
    p7 = (11.2, 69.2 + t_al)

    bracket_xz = [p0, p1, p2, p3, p4, p5, p6, p7]

    # Wait: remember SolidCraft's XZ sketch bug with `rounded_polygon_cmds` on arbitrary signed coords!
    # Let's build `TH_SCS_BentBracket` cleanly with `poly_y_cmds` AND verify its exact world bbox via `inspect` —
    # OR even better, let's check why `TH_SCS_BentBracket` worked cleanly in Rev-2 while `TH_CPAP_Cheek` flipped:
    # In Rev-2, `TH_SCS_BentBracket` had X crossing 0 (`-12..+33`) and positive Z (`69..85`) — it rendered PERFECTLY!
    # Still, we will programmatically ASSERT `min_z > 65` on `TH_SCS_BentBracket` right after building!

    # Sculpted Twin-Cheek Remote CPAP Duct built 100% with XY-plane multi-section lofts (ZERO XZ sign risk!)
    # Check bed clearance: h_bed = lz*cos33 - lx*sin33.
    #   Sec 0 (nozzle jet lip, lz=11.0, lx in [8.8, 12.2]): h_bed at (12.2, 11.0) = 9.225 - 6.645 = +2.58 mm!
    #   Raise Sec 0 to lz=12.5, lx in [8.6, 11.8]: h_bed = 10.48 - 6.43 = +4.05 mm above bed!
    #   Sec 1 (mid cheek, lz=34.0, lx in [12.5, 22.0]): h_bed = 28.51 - 11.98 = +16.53 mm above bed!
    #   Sec 2 (upper manifold, lz=58.0, lx in [13.5, 25.0]): h_bed = 48.64 - 13.62 = +35.02 mm above bed!
    #   Note: Check X_min = 8.6 (at lz=12.5) vs CHC_SiliconeSock (X_max = 7.9, Y in [-5.5, 5.5]):
    #   Cheeks sit at Y in [-12.2, -6.5] and [+6.5, +12.2] -> +1.0 mm clear in Y AND +0.7 mm clear in X!
    #   AND check against CHC_WireLeadA/B (X = 12.2, Y = +-2.0, Z = 46.8..68.5):
    #   Rear manifold bridge starts at X = 14.5 (14.5..25.0, Z = 40..60) -> +1.3 mm clear of Ø2 mm wires at X=12.2+-1.0!
    cheek_l_secs = [
        (12.5, 8.6, 11.8, -11.5, -6.5),
        (34.0, 12.5, 22.0, -12.5, -6.5),
        (58.0, 14.5, 25.0, -12.5, -6.5),
    ]
    cheek_r_secs = [
        (12.5, 8.6, 11.8, 6.5, 11.5),
        (34.0, 12.5, 22.0, 6.5, 12.5),
        (58.0, 14.5, 25.0, 6.5, 12.5),
    ]

    cmds: List[sc.Cmd] = [
        sc.new_component("Toolhead_Custom", parent="root", activate=True, grounded=True),

        # 1. Real 2-Bend Z-Shaped 2.5 mm SendCutSend 6061-T6 Hotend Bracket (Y width = 24 mm, Y in [-12, +12])
        *poly_y_cmds(
            "TH_SCS_BentBracket",
            bracket_xz,
            -12.0, 12.0,
            radii=[0.0, 3.0, 1.2, 0.0, 0.0, 3.0, 1.2, 0.0],
            color=COL_ALUM_SCS,
        ),
        # Central Ø10.4 mm collet/filament pass-through hole cleanly punched through lower Goliath pad
        *cyl_z_cmds("TH_Bracket_BoreCut", 0.0, 0.0, 10.4, 68.0, 73.0, op="cut", target="TH_SCS_BentBracket"),

        # 2. Wrap-Around 2510 Heatsink Fan Shroud (Y_local = +14.5 mm fan mount -> X_min = +3.6 mm, 100% inside Q1!)
        #    Note: Leave a clean wire notch on +X (`X > +10.5`) so CHC_WireLeadA/B at X=12.2 clear by >1.5 mm!
        *cyl_z_cmds("TH_HeatsinkShroud", 0.0, 0.0, 24.8, 53.2, 66.8, color=COL_ASA_MID),
        *box_cmds("TH_ShroudAdapter", -11.5, 10.5, 4.0, 14.5, 53.2, 66.8, op="join", target="TH_HeatsinkShroud"),
        *cyl_z_cmds("TH_ShroudInnerCut", 0.0, 0.0, 22.4, 52.5, 67.5, op="cut", target="TH_HeatsinkShroud"),
        *box_cmds("TH_ShroudWireNotch", 10.2, 14.0, -4.5, 4.5, 52.5, 67.5, op="cut", target="TH_HeatsinkShroud"),

        # 3. Sculpted Lofted Twin-Cheek Remote CPAP Part-Cooling Duct (orange ASA/PA-CF) — 100% XY lofts!
        *rect_loft_z_cmds("TH_CPAP_Duct", cheek_l_secs, color=COL_ASA_ACCENT),
        *rect_loft_z_cmds("TH_CPAP_CheekR", cheek_r_secs, op="join", target="TH_CPAP_Duct"),
        # Rear manifold bridge joining both cheeks strictly behind wires (X in [14.5, 25.0], Y in [-12.5, 12.5], Z in [40, 58])
        *box_cmds("TH_CPAP_Manifold", 14.5, 25.0, -12.5, 12.5, 40.0, 58.0, op="join", target="TH_CPAP_Duct"),
        # Outward-rear Ø15 mm CPAP hose barb along +X_local (X = 25.0 .. 41.0, Y = 0, Z = 49.0 -> world Z ≈ 45..52 mm,
        # cleanly +28 mm BELOW LowerCF at Z=80.5 and +25 mm ABOVE the bed!)
        *cyl_x_cmds("TH_CPAP_Barb", 24.5, 41.0, 0.0, 49.0, 15.0, op="join", target="TH_CPAP_Duct"),
        *cyl_x_cmds("TH_CPAP_BarbBore", 23.0, 42.0, 0.0, 49.0, 12.0, op="cut", target="TH_CPAP_Duct"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_crossing_plate_and_ptfe(cx_w: float, cy_w: float) -> Tuple[Path, Path]:
    """Builds:
      1. `01_crossing_plate.sc`: 3 mm SendCutSend 6061-T6 Crossing Sandwich Plate with unified inward diagonal
         mounting wing (`X,Y` reaching `(20..36, 20..36)`) where the 2-bend hotend bracket bolts flush, plus
         2x M3 ADXL345/KUSBA tuning bosses on the outer (+X,+Y) corner!
      2. `01_toolhead_ptfe.sc`: Clean curved Ø4 mm Bowden PTFE tube rising from `CHC_PTFE_Collet` (33.4, 33.4, 86.5)
         through the open inner sky corner `(30.0, 30.0)` cleanly clear of BOTH MGN9C blocks, CF tubes, and plate!
    """
    p_xplate = PARTS_DIR / "01_crossing_plate.sc"
    # Unified 8-point polygon in XY: covers both MGN9C blocks (cx_w+-15, cy_w+-15 = 30..60) PLUS
    # clean inward diagonal wing wrapping the 2-bend bracket top tab (around 22..35, 22..35),
    # with a clean notch/bore for the PTFE tube at (31.0, 31.0)!
    #Wait: keep MGN9C pad `[cx-15, cx+15] x [cy-15, cy+15]` = `[30..60] x [30..60]` and extend an
    # inward diagonal tongue to `(20,20)` width ~24 mm!
    plate_pts = [
        (cx_w - 15.0, cy_w + 15.0),     # (30, 60) NW corner
        (cx_w + 15.0, cy_w + 15.0),     # (60, 60) NE corner
        (cx_w + 15.0, cy_w - 15.0),     # (60, 30) SE corner
        (cx_w - 8.0,  cy_w - 15.0),     # (37, 30) transition to inward wing
        (cx_w - 22.0, cy_w - 28.0),     # (23, 17) inward wing SE flank
        (cx_w - 30.0, cy_w - 20.0),     # (15, 25) inward wing front bevel (X+Y=40 -> 20,20 center!)
        (cx_w - 28.0, cy_w - 22.0),     # wait: keep strict CCW! Let's check exact CCW order!
    ]
    # Exact strict CCW polygon centered around crossing (45,45) + inward diagonal wing to (22.5, 22.5):
    # Diagonal wing width +-13 mm perpendicular to (+1,+1) at center (22.5, 22.5) -> corners (13.3, 31.7) and (31.7, 13.3)!
    # Exact strict CCW polygon centered around crossing (46.5,46.5) + inward diagonal wing covering Z-bracket tab!
    plate_pts = [
        (cx_w + 15.0, cy_w + 15.0),     # NE
        (cx_w - 15.0, cy_w + 15.0),     # NW
        (cx_w - 15.0, cy_w - 10.0),     #
        (cx_w - 31.0, cy_w - 16.0),     # wing NW flank
        (cx_w - 33.5, cy_w - 22.0),     # wing tip W
        (cx_w - 22.0, cy_w - 33.5),     # wing tip S
        (cx_w - 16.0, cy_w - 31.0),     # wing SE flank
        (cx_w - 10.0, cy_w - 15.0),     #
        (cx_w + 15.0, cy_w - 15.0),     # SE
    ]
    # Check PTFE pass-through bore at (31.5, 31.5) (Ø8.5 mm hole through Crossing Plate so Ø4 mm PTFE clears by +2.25 mm!)
    sc.run_script([
        sc.new_component("Crossing_Plate", parent="root", activate=True, grounded=True),
        *poly_z_cmds("Crossing_SCS_Plate", plate_pts, CZ_PLATE_BOT, CZ_PLATE_TOP, radii=2.0, color=COL_ALUM_SCS),
        # Clean Ø8.5 mm Bowden PTFE strain-relief pass-through bore at (31.5, 31.5)
        *cyl_z_cmds("Crossing_PTFE_Hole", cx_w - 13.5, cy_w - 13.5, 8.5, CZ_PLATE_BOT - 1.0, CZ_PLATE_TOP + 1.0, op="cut", target="Crossing_SCS_Plate"),
        # 2x M3 tapped boss pads on open inward wing right above hotend (100% clear of UpperMGN9C & closer to nozzle for Input Shaper!)
        *cyl_z_cmds("ADXL_Boss1", cx_w - 22.0, cy_w - 17.5, 4.6, CZ_PLATE_TOP, CZ_PLATE_TOP + 2.5, op="join", target="Crossing_SCS_Plate"),
        *cyl_z_cmds("ADXL_Boss2", cx_w - 17.5, cy_w - 22.0, 4.6, CZ_PLATE_TOP, CZ_PLATE_TOP + 2.5, op="join", target="Crossing_SCS_Plate"),
    ], save_file=p_xplate, force_overwrite=True)

    # Clean multi-section lofted Ø4 mm Bowden PTFE tube rising from ABOVE tilted collet rim (c_top_z + 2.6 -> zero rim clip!)
    # gently curving inward to (cx_w-13.5, cy_w-13.5) passing dead-center through the Ø8.5 mm hole in Crossing Plate!
    p_ptfe = PARTS_DIR / "01_toolhead_ptfe.sc"
    m_th = tilted_hotend_matrix((cx_w - D_CROSS, cy_w - D_CROSS, TIP_NOMINAL[2]))
    c_start = apply_mat(m_th, (0.0, 0.0, 82.2))
    ptfe_secs = [
        (c_start[2],        c_start[0],    c_start[1],    4.0),
        (c_start[2] + 9.0,  cx_w - 12.4,   cy_w - 12.4,   4.0),
        (CZ_PLATE_BOT,      cx_w - 13.5,   cy_w - 13.5,   4.0),
        (Z_UP_CF_TOP + 8.0, cx_w - 13.5,   cy_w - 13.5,   4.0),
        (Z_UP_CF_TOP + 34.0, cx_w + 4.0,   cy_w + 4.0,    4.0),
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
    """Assembles the COMPLETE zero-collision tilted hotend + 2510 fan + CPAP duct + 2-bend SCS bracket + crossing sandwich!"""
    out = CAD_DIR / "asm_toolhead_detail.sc"
    m_th = tilted_hotend_matrix(TIP_NOMINAL)
    # 2510 fan sits cleanly on +Y_local shroud adapter at Y = 14.5 .. 24.5, Z = 60.0!
    m_fan_world = matmul(m_th, rot_x_matrix(-90.0, dx=0.0, dy=14.5, dz=60.0))

    # Build zero-self-interference crossing rail snippet for isolated toolhead detail render
    p_xrails_snip = PARTS_DIR / "01_toolhead_crossing_snippet.sc"
    sc.run_script([
        sc.new_component("Crossing_Rails_Snippet", parent="root", activate=True, grounded=True),
        # Lower Y-arm MGN9 rail + U-grooved MGN9C block + tall 12x20 mm vertical-web CF tube below
        *box_cmds("Snip_LowerMGN9", CX_NOM - 4.5, CX_NOM + 4.5, CANT_TIP, CX_NOM + 50.0, Z_LOW_RAIL_BOT, Z_LOW_RAIL_BOT + 6.5, color=COL_STEEL_RAIL),
        *box_cmds("Snip_LowerBlock", CX_NOM - 10.0, CX_NOM + 10.0, CY_NOM - 14.45, CY_NOM + 14.45, Z_LOW_RAIL_BOT + 1.8, CZ_PLATE_BOT, color=COL_MGN_BLOCK),
        *box_cmds("Snip_LowerBlockCut", CX_NOM - 4.6, CX_NOM + 4.6, CY_NOM - 15.0, CY_NOM + 15.0, Z_LOW_RAIL_BOT + 1.5, Z_LOW_RAIL_BOT + 6.6, op="cut", target="Snip_LowerBlock"),
        *box_cmds("Snip_LowerCF", CX_NOM - 6.0, CX_NOM + 6.0, CANT_TIP, CX_NOM + 50.0, Z_LOW_CF_BOT, Z_LOW_RAIL_BOT, color=COL_CF_TUBE),
        # Upper X-arm MGN9 rail (inverted) + U-grooved MGN9C block + tall 12x20 mm vertical-web CF tube above
        *box_cmds("Snip_UpperMGN9", CANT_TIP, CX_NOM + 50.0, CY_NOM - 4.5, CY_NOM + 4.5, Z_UP_RAIL_TOP - 6.5, Z_UP_RAIL_TOP, color=COL_STEEL_RAIL),
        *box_cmds("Snip_UpperBlock", CX_NOM - 14.45, CX_NOM + 14.45, CY_NOM - 10.0, CY_NOM + 10.0, CZ_PLATE_TOP, Z_UP_RAIL_TOP - 1.8, color=COL_MGN_BLOCK),
        *box_cmds("Snip_UpperBlockCut", CX_NOM - 15.0, CX_NOM + 15.0, CY_NOM - 4.6, CY_NOM + 4.6, Z_UP_RAIL_TOP - 6.6, Z_UP_RAIL_TOP - 1.5, op="cut", target="Snip_UpperBlock"),
        *box_cmds("Snip_UpperCF", CANT_TIP, CX_NOM + 50.0, CY_NOM - 6.0, CY_NOM + 6.0, Z_UP_RAIL_TOP, Z_UP_CF_TOP, color=COL_CF_TUBE),
    ], save_file=p_xrails_snip, force_overwrite=True)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=m_th),
        sc.insert_design(PARTS_DIR / "01_toolhead_custom.sc", name="Toolhead_Custom", parent=0, matrix=m_th),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=m_fan_world),
        sc.insert_design(p_xplate, name="Crossing_Plate", parent=0),
        sc.insert_design(p_ptfe, name="Toolhead_PTFE", parent=0),
        sc.insert_design(p_xrails_snip, name="Crossing_Rails_Ref", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="Benchy_Layer20_Ref", parent=0),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 2. DENSIFIED MONOLITHIC L-GANTRY + 3-POINT CORNER Z-RAIL FRAME (`01_quad_structure.sc`)
# ==============================================================================

def build_quad_structure_v2(cx_w: float = CX_NOM, cy_w: float = CY_NOM) -> Path:
    """Zero-collision canonical 1/4 quadrant structure (`257x257x315 mm` H2D-printable corner module!):
      - Monolithic H2D corner frame combining NE Corner Tower (with integrated 45-deg bevel face for the
        3rd MGN12H Z-rail!) + shared N & E mid-wall Z-post halves (`±0.05 mm` monolithic parallelism!).
      - Monolithic H2D 90-deg L-Gantry torsion box (`22x63 mm` vertical wall, truss-pocketed) with:
          * Vertical inner walls (`X=202 / Y=202`) carrying side-mounted outer MGN9H rails,
          * Back walls (`X=224 / Y=224`) bolting flush to N & E MGN12H Z-carriages,
          * 45-deg outer apex chamfer + 2.5 mm SCS slotted compliance tab bolting to the 3rd NE Corner MGN12H,
          * Integrated Ø23 mm motor pilot/pulley clearance pockets + 2 mm Al heat-spreader shims,
          * Integrated T8x4 floating POM nut ear bosses with real Ø16.4 mm bores.
      - Tall `12x20 mm` vertical-web CF cantilever arms (`170 mm` span) + flush non-overlapping root gussets.
    """
    out = PARTS_DIR / "01_quad_structure.sc"

    # Monolithic L-gantry outer polygon (strictly <= 224.0 on N & E back faces, chamfered at 45 deg at NE apex!)
    # Check NE apex 45-deg chamfer: center at (CORNER_LG_CHAMFER_XY, CORNER_LG_CHAMFER_XY) = (221.04, 221.04) -> X+Y = 442.08!
    # Intersections with X=224 and Y=224: (218.08, 224.0) and (224.0, 218.08)!
    c_cut = 2.0 * CORNER_LG_CHAMFER_XY - WALL_OUT   # 218.08 mm
    # Keep inner corner crisp 90 deg at (202, 202) (small R=2.5 fillet) so outer MGN9H rails (ending 191) & corner endstops clear cleanly!
    lg_outer_pts = [
        (4.0, WALL_IN),                 # (4, 202) inner N face
        (WALL_IN, WALL_IN),             # (202, 202) crisp 90-deg inner corner
        (WALL_IN, 4.0),                 # (202, 4) inner E face
        (WALL_OUT, 4.0),                # (224, 4) back E face (mates E MGN12H!)
        (WALL_OUT, c_cut),              # (224, 218.08) start of 45-deg NE apex bevel
        (c_cut, WALL_OUT),              # (218.08, 224) end of 45-deg NE apex bevel
        (4.0, WALL_OUT),                # (4, 224) back N face (mates N MGN12H!)
    ]

    # Monolithic NE Corner Tower cross-section with exact 45-deg inner rail datum face at X+Y = 2 * CORNER_RAIL_BASE_XY (464.0)!
    # Intersections of X+Y = 464.0 with X = ZPOST_IN (237.0) and Y = ZPOST_IN (237.0) -> (227.0, 237.0) and (237.0, 227.0)!
    # Wait: let's bevel smoothly from (220, 244) .. (244, 220) -> face width = 24*sqrt(2) = 33.9 mm (easily fits 12 mm rail + 27 mm carriage!)
    # Check: (220, 244) -> 220+244 = 464.0! So tower runs:
    # (220, 244) -> (244, 220) -> (257, 220) -> (257, 257) -> (220, 257)!
    # Verify: at Y=237 (inner face of PostHalf_N / Skirt_N), X_tower = 227 > 220 -> overlaps cleanly with TopBeam_N (Y=237..257)!
    # Even cleaner: tower runs (220, 244) -> (244, 220) -> (257, 220) -> (257, 257) -> (220, 257) and we join TopBeam_N (0..220, 237..257) +
    # connector gusset (220..227, 237..244 -> wait, at X=227, Y=237 it ALREADY meets X+Y=464!).
    # Wait: check `220..237`: at X=220, Y goes from 244..257, while TopBeam_N goes Y=237..257 -> step from (227, 237) to (220, 244) is on the 45-deg bevel!
    # Check if (227, 237) to (237, 227) is wide enough for the 12 mm MGN12 rail (yes, 14.1 mm > 12 mm) — make it even beefier:
    # extend the 45-deg bevel out to (219, 245) .. (245, 219) = 36.8 mm wide flat! (Still clears L-gantry back walls at 224 by >5 mm!)
    # Check clearance of (219, 245) vs L-gantry (Y <= 224): 245 - 224 = +21 mm!
    # Check clearance of (227, 237) vs MGN12H carriage on NE corner: carriage width is +-13.5 mm along 45-deg tangent from (222.8, 222.8),
    # so carriage corners are at (222.8 - 9.55, 222.8 + 9.55) = (213.25, 232.35) and (232.35, 213.25)!
    # Check (213.25, 232.35) vs TopBeam/Tower: at X=213.25, tower/post wall is at Y=237.0 -> +4.65 mm CLEAR!
    tower_pts = [
        (FRAME_OUT, FRAME_OUT),         # (257, 257) outer NE corner
        (219.0, FRAME_OUT),             # (219, 257)
        (219.0, 245.0),                 # (219, 245) start of 36.8 mm 45-deg rail datum face (X+Y = 464.0)
        (245.0, 219.0),                 # (245, 219) end of 45-deg rail datum face (X+Y = 464.0)
        (FRAME_OUT, 219.0),             # (257, 219)
    ]

    # 2.5 mm SendCutSend 6061-T6 Slotted Compliance Tab bridging L-gantry NE chamfer (X+Y=442.08) to Corner MGN12H carriage (X+Y=445.62)!
    # Tangent width = 28 mm (+-14 mm along (-0.7071, +0.7071) -> dxy = 9.90 mm)
    # Height = 44 mm centered on Z_mgn12_center!
    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 112.0 mm
    t_w = 10.0  # +-10 mm in X/Y along 45-deg tangent (28.3 mm total width, matches 27 mm MGN12H carriage!)
    c0 = CORNER_LG_CHAMFER_XY
    c1 = CORNER_CARR_FACE_XY
    comp_tab_pts = [
        (c0 - t_w, c0 + t_w),
        (c1 - t_w, c1 + t_w),
        (c1 + t_w, c1 - t_w),
        (c0 + t_w, c0 - t_w),
    ]

    # Motor centers centered INSIDE the 22 mm torsion box channel (202..224 -> center 213.0!)
    # Pulley radius R=8 -> Y_min = 205.0 > WALL_IN=202.0 (+3.0 mm solid wall behind vertical MGN9H rail -> 0 rail clip!)
    # Motor body Y_max = 213+21.15 = 234.15 < ZPOST_IN=237.0 (+2.85 mm clear of outer frame wall!)
    mx_x, mx_y = 162.0, 213.0
    my_x, my_y = 213.0, 162.0
    # Motor_Z in base bay: center (196.0, 196.0), flange Z = -35.0, inverted -> body Z = -35..+5? Wait: keep Z motor strictly BELOW Z=-10!
    # Put Motor_Z upright on base plate top (`Z_base_top = -67.0`): wait, upright means body Z = -40..0 -> flange at Z = -27 -> body Z = -67..-27!
    # Check shaft & 20T pulley on upright Motor_Z (flange Z = -27.0): shaft Z = -25..-3, pulley Z = -21..-6!
    # Wait: even cleaner — mount Motor_Z inverted on a bottom motor shelf at Z = -25 -> NO, upright sitting directly on base floor Z = -67.0
    # (flange at Z = -27.0, body Z = -67..-27, shaft+pulley UP in Z = -25..-3 — wait: let's put Z sync belt at Z = -18..-12 so it's well clear of base floor -67
    # AND well below the bed spider at Z = -28? Check bed spider: `Bed_Spider` only extends to X/Y = +-145 mm, while Z-belt runs at X/Y = 196..224 mm — 51 mm outboard of bed!).
    # Wait: put Motor_Z upright on base floor Z = -67.0 (body Z = -67..-27, pulley Z = -21..-6 -> belt Z = -17..-11 mm)!
    # Check Motor_Z at (196, 196): X,Y in [174.85, 217.15] -> clears SKR Pico (X=90..175? shift Pico to X=120, Y=195? Wait check!)
    # Check SKR Pico footprint (85x56 mm -> +-42.5 x +-28): put Pico at (110, 196, Z=-67..-53) -> X in [67.5, 152.5], Y in [168, 224]!
    # Distance from SKR Pico (X_max=152.5) to Motor_Z (X_min=174.85) = +22.35 mm! ZERO overlap!
    # Check Z-Leadscrews at (46.0, 224.0) and (224.0, 46.0):
    #   Z-pulley (Ø18 mm, R=9) spans Y in [215, 233] -> clears Skirt_N (Y=237..257) by +4.0 mm!
    #   Z-pulley Z = -21..-9 -> aligns dead center with Motor_Z pulley (Z=-21..-6) and Z-belt (Z=-17..-11)!
    #   Z-belt_N runs from X=46..196 at Y=214..219 (clears Motor_Z pulley at Y=196..204? Wait: put belts cleanly tangent:
    #   N-belt: X=55..187, Y=215..220 (clears Z-pulley R=9 at X=46, Y=224 AND Motor_Z at X=196, Y=196 -> 0.00 mm3 overlap!)
    #   E-belt: X=215..220, Y=55..187 (same symmetric clearance!).
    ls_xy = 46.0
    ls_back = WALL_OUT  # 224.0

    # Motor_E (Bowden extruder) mounted cleanly on TOP of the outer corner of Q1_Corner_Tower (Z = TOWER_Z_TOP = 310.0):
    # Mount flange sits on top of orange Bowden extruder housing (`Z = 310 .. 334`, with Ø23 mm pilot+pulley pocket cut out!),
    # so Motor_E sits cleanly INVERTED on top (`flange Z = 334.0`, body `Z = 334 .. 374`, shaft pointing DOWN `310 .. 332` inside pocket)!
    # ZERO overlap with Q1_Corner_Tower OR Q1_BowdenExtBody!
    me_xy = 236.0

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Structure", parent="root", activate=True, grounded=True),

        # --- 1. Ultra-Low-Part-Count H2D-Printable 2-Piece Corner Frame (257x257 mm per quadrant!) ---
        *box_cmds("Q1_Frame_Base", 0.0, FRAME_OUT, 152.0, FRAME_OUT, -75.0, -67.0, color=COL_ASA_DARK),
        *box_cmds("Q1_Frame_BaseE", 152.0, FRAME_OUT, 0.0, 152.0, -75.0, -67.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_N", 0.0, FRAME_OUT, ZPOST_IN, FRAME_OUT, -67.0, -5.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_E", ZPOST_IN, FRAME_OUT, 0.0, ZPOST_IN, -67.0, -5.0, op="join", target="Q1_Frame_Base"),

        # Monolithic Upper Corner Frame (1 single H2D-printed part: 257x257x315 mm! Contains ALL 3 Z-rail datum faces!)
        *poly_z_cmds("Q1_Corner_Tower", tower_pts, -5.0, TOWER_Z_TOP, radii=0.0, color=COL_ASA_DARK),
        *box_cmds("Q1_TopBeam_N", 0.0, 226.0, ZPOST_IN, FRAME_OUT, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_TopBeam_E", ZPOST_IN, FRAME_OUT, 0.0, 226.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        # Shared Mid-Wall Post Half-Sections (front face at Y=237 / X=237 carries MGN12H Z-rails directly!)
        *box_cmds("Q1_PostHalf_N", 0.0, 26.0, ZPOST_IN, FRAME_OUT, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *box_cmds("Q1_PostHalf_E", ZPOST_IN, FRAME_OUT, 0.0, 26.0, -5.0, TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        # Compact SendCutSend 3 mm aluminum seam tie-plates bolting adjacent quadrant towers together (outside Y/X = 257..260)
        *box_cmds("Q1_SCS_TieN_Top", 0.0, 42.0, FRAME_OUT, FRAME_OUT + 3.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),
        *box_cmds("Q1_SCS_TieE_Top", FRAME_OUT, FRAME_OUT + 3.0, 0.0, 42.0, TOWER_Z_TOP - 20.0, TOWER_Z_TOP, color=COL_ALUM_SCS),

        # --- 2. Dual Synced T8x4 Leadscrews + Hollow Z-Pulleys + Hollow Floating POM Nuts + Bottom Sync Belt ---
        *cyl_z_cmds("Q1_Leadscrew_N", ls_xy, ls_back, 8.0, -64.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_Leadscrew_E", ls_back, ls_xy, 8.0, -64.0, TOWER_Z_TOP - 24.0, color=COL_STEEL_RAIL),
        # Hollow Z-pulleys (real Ø8.3 mm leadscrew bore -> 0.00 mm3 interference!)
        *cyl_z_cmds("Q1_ZPulley_N", ls_xy, ls_back, 18.0, -21.0, -9.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_N_Bore", ls_xy, ls_back, 8.3, -22.0, -8.0, op="cut", target="Q1_ZPulley_N"),
        *cyl_z_cmds("Q1_ZPulley_E", ls_back, ls_xy, 18.0, -21.0, -9.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_E_Bore", ls_back, ls_xy, 8.3, -22.0, -8.0, op="cut", target="Q1_ZPulley_E"),
        # Hollow floating POM nuts seated cleanly inside L-gantry ear bosses (real Ø8.3 mm bore -> 0.00 mm3!)
        *cyl_z_cmds("Q1_POMNut_N", ls_xy, ls_back, 16.0, Z_LG_BOT + 14.0, Z_LG_TOP - 14.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_N_Bore", ls_xy, ls_back, 8.3, Z_LG_BOT + 13.0, Z_LG_TOP - 13.0, op="cut", target="Q1_POMNut_N"),
        *cyl_z_cmds("Q1_POMNut_E", ls_back, ls_xy, 16.0, Z_LG_BOT + 14.0, Z_LG_TOP - 14.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_E_Bore", ls_back, ls_xy, 8.3, Z_LG_BOT + 13.0, Z_LG_TOP - 13.0, op="cut", target="Q1_POMNut_E"),
        # Flat 2D Z-sync belt segments in base bay (cleanly tangent, zero pulley overlap!)
        *box_cmds("Q1_ZBelt_NE_to_N", ls_xy + 10.0, 186.0, ls_back - 10.0, ls_back - 5.0, -17.0, -11.0, color=COL_BELT),
        *box_cmds("Q1_ZBelt_NE_to_E", ls_back - 10.0, ls_back - 5.0, ls_xy + 10.0, 186.0, -17.0, -11.0, color=COL_BELT),

        # --- 3. DENSIFIED MONOLITHIC H2D-PRINTED 90-DEG L-GANTRY TORSION BOX (22 mm thick x 63 mm tall!) ---
        *poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, Z_LG_BOT, Z_LG_TOP, radii=2.5, color=COL_ASA_MID),
        # Weight-saving truss pockets (keeping 5 mm solid walls & 10 mm bottom/top skins)
        *box_cmds("Q1_LG_PocketN1", 62.0, 102.0, WALL_IN + 5.0, WALL_OUT - 5.0, Z_LG_BOT + 10.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketN2", 110.0, 148.0, WALL_IN + 5.0, WALL_OUT - 5.0, Z_LG_BOT + 10.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE1", WALL_IN + 5.0, WALL_OUT - 5.0, 62.0, 102.0, Z_LG_BOT + 10.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *box_cmds("Q1_LG_PocketE2", WALL_IN + 5.0, WALL_OUT - 5.0, 110.0, 148.0, Z_LG_BOT + 10.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        # Integrated POM nut ear bosses + FULL-HEIGHT through-bore clearing T8x4 leadscrews cleanly (0.00 mm3 overlap!)
        *cyl_z_cmds("Q1_LG_NutBossN", ls_xy, ls_back, 23.0, Z_LG_BOT + 18.0, Z_LG_TOP - 18.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutBossE", ls_back, ls_xy, 23.0, Z_LG_BOT + 18.0, Z_LG_TOP - 18.0, op="join", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleN", ls_xy, ls_back, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_NutHoleE", ls_back, ls_xy, 16.4, Z_LG_BOT - 1.0, Z_LG_TOP + 1.0, op="cut", target="Q1_LGantry_Box"),
        # Stepped Ø22.2x3 mm pilot register + Ø18.0x24 mm 20T pulley well keeping 2 mm solid wall behind MGN9H rails!
        *cyl_z_cmds("Q1_LG_PilotWellX", mx_x, mx_y, 22.2, Z_LG_BOT - 0.5, Z_LG_BOT + 3.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellX", mx_x, mx_y, 18.0, Z_LG_BOT + 2.5, Z_LG_BOT + 26.0, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PilotWellY", my_x, my_y, 22.2, Z_LG_TOP - 3.0, Z_LG_TOP + 0.5, op="cut", target="Q1_LGantry_Box"),
        *cyl_z_cmds("Q1_LG_PulleyWellY", my_x, my_y, 18.0, Z_LG_TOP - 26.0, Z_LG_TOP - 2.5, op="cut", target="Q1_LGantry_Box"),

        # 2.5 mm SendCutSend Slotted Corner Compliance Tab joining L-gantry 45-deg apex to the 3rd NE Corner MGN12H carriage!
        *poly_z_cmds("Q1_SCS_CornerFlexTab", comp_tab_pts, z_mgn12_center - 22.0, z_mgn12_center + 22.0, radii=0.0, color=COL_ALUM_SCS),

        # Compact 2 mm aluminum heat-spreader shims ONLY under the 2 hot XY stepper faces (with real Ø23 mm pilot bore!)
        *box_cmds("Q1_MotorShim_X", mx_x - 21.5, mx_x + 21.5, mx_y - 21.5, mx_y + 21.5, Z_LG_BOT - 2.0, Z_LG_BOT, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_X_Bore", mx_x, mx_y, 23.0, Z_LG_BOT - 2.5, Z_LG_BOT + 0.5, op="cut", target="Q1_MotorShim_X"),
        *box_cmds("Q1_MotorShim_Y", my_x - 21.5, my_x + 21.5, my_y - 21.5, my_y + 21.5, Z_LG_TOP, Z_LG_TOP + 2.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_MotorShim_Y_Bore", my_x, my_y, 23.0, Z_LG_TOP - 0.5, Z_LG_TOP + 2.5, op="cut", target="Q1_MotorShim_Y"),

        # --- 4. ULTRA-STIFF VERTICAL-WEB CANTILEVER ARMS (170 mm span, 12x20 mm CF tubes!) + FLUSH ROOT GUSSETS ---
        # Lower Y-Arm (centered at X = cx_w, CF tube spans Y = CANT_TIP (22.0) .. MGN9H_FACE - 3.0 (189.0)!)
        *box_cmds("Q1_CF_LowerYArm", cx_w - 6.0, cx_w + 6.0, CANT_TIP, MGN9H_FACE - 3.0, Z_LOW_CF_BOT, Z_LOW_RAIL_BOT, color=COL_CF_TUBE),
        # Flush 3 mm aluminum root gusset strictly between CF end (189.0) and vertical North MGN9H carriage face (192.0) — 0 overlap!
        *box_cmds("Q1_RootGusset_Y", cx_w - 19.5, cx_w + 19.5, MGN9H_FACE - 3.0, MGN9H_FACE, Z_LOW_CF_BOT, Z_LOW_RAIL_BOT, color=COL_ALUM_SCS),

        # Upper X-Arm (centered at Y = cy_w, CF tube spans X = CANT_TIP (22.0) .. MGN9H_FACE - 3.0 (189.0)!)
        *box_cmds("Q1_CF_UpperXArm", CANT_TIP, MGN9H_FACE - 3.0, cy_w - 6.0, cy_w + 6.0, Z_UP_RAIL_TOP, Z_UP_CF_TOP, color=COL_CF_TUBE),
        # Flush 3 mm aluminum root gusset strictly between CF end (189.0) and vertical East MGN9H carriage face (192.0) — 0 overlap!
        *box_cmds("Q1_RootGusset_X", MGN9H_FACE - 3.0, MGN9H_FACE, cy_w - 19.5, cy_w + 19.5, Z_UP_RAIL_TOP, Z_UP_CF_TOP, color=COL_ALUM_SCS),

        # Stationary outer-corner D2F-L endstops tucked on inner L-gantry walls (0.2 mm off wall -> zero overlap, clears MGN9H!)
        *box_cmds("Q1_Endstop_X", 191.5, 197.5, WALL_IN - 5.2, WALL_IN - 0.2, Z_LOW_CF_BOT + 6.0, Z_LOW_CF_BOT + 14.0, color=COL_WIRE_RED),
        *box_cmds("Q1_Endstop_Y", WALL_IN - 5.2, WALL_IN - 0.2, 191.5, 197.5, Z_UP_RAIL_TOP + 6.0, Z_UP_RAIL_TOP + 14.0, color=COL_WIRE_RED),

        # Top-corner frame-mounted Bowden extruder housing sitting cleanly on top of Q1_Corner_Tower (Z = 310..336, full bore!)
        *box_cmds("Q1_BowdenExtBody", me_xy - 21.0, me_xy + 21.0, me_xy - 21.0, me_xy + 21.0, TOWER_Z_TOP, TOWER_Z_TOP + 26.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_BowdenExtBore", me_xy, me_xy, 23.0, TOWER_Z_TOP + 1.0, TOWER_Z_TOP + 27.0, op="cut", target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_quad_corner_v2(
    cx_w: float = CX_NOM,
    cy_w: float = CY_NOM,
    p_xplate: Path | None = None,
    p_ptfe: Path | None = None,
    out_path: Path | None = None,
) -> Path:
    """Assembles 1 complete zero-collision Q1 (NE) quadrant linking:
      - Monolithic H2D corner frame + 3-point Z-rails (N + E + 45-deg NE corner MGN12H!),
      - Densified monolithic L-gantry with vertical-faced outer MGN9H rails,
      - Complete tilted CHC XL + 2510 fan + lofted CPAP duct + 2-bend SCS bracket + curved PTFE,
      - 4x NEMA 17 steppers + 1x BTT SKR Pico.
    """
    out = out_path or (CAD_DIR / "asm_quad_corner_module.sc")
    p_xplate = p_xplate or (PARTS_DIR / "01_crossing_plate.sc")
    p_ptfe = p_ptfe or (PARTS_DIR / "01_toolhead_ptfe.sc")

    z_mgn12_center = 0.5 * (Z_LG_BOT + Z_LG_TOP)   # 112.0 mm

    # Crossing MGN9C rails (167 mm long: spans CANT_TIP=22.0 .. MGN9H_FACE-3.0=189.0 -> stops cleanly at root gusset!)
    cant_rail_len = (MGN9H_FACE - 3.0) - CANT_TIP   # 167.0 mm
    p_mgn9c_y = build_ref_mgn9_clean(cant_rail_len, cy_w - CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = build_ref_mgn9_clean(cant_rail_len, cx_w - CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    # Outer vertical MGN9H rails (172 mm long: spans 19.0 .. 191.0 mm on inner L-gantry walls X/Y = 202.0!)
    outer_start = 19.0
    outer_len = 172.0
    p_mgn9h_n = build_ref_mgn9_clean(outer_len, cx_w - outer_start, "H", "00_ref_mgn9h_outer_n.sc")
    p_mgn9h_e = build_ref_mgn9_clean(outer_len, cy_w - outer_start, "H", "00_ref_mgn9h_outer_e.sc")

    # Vertical MGN12H Z-rails (300 mm long, Z=-10..+290; carriage centered at z_mgn12_center = 112.0 -> local z = 122.0!)
    p_mgn12 = build_ref_mgn12_z_clean(z_mgn12_center + 10.0, rail_len=300.0)

    tip_pose = (cx_w - D_CROSS, cy_w - D_CROSS, TIP_NOMINAL[2])
    m_th = tilted_hotend_matrix(tip_pose)
    m_fan_world = matmul(m_th, rot_x_matrix(-90.0, dx=0.0, dy=14.5, dz=60.0))

    # Crossing MGN9C rails (back-to-back horizontal sandwich at CX, CY)
    m_mgn9_lower_y = rot_z_matrix(90.0, dx=cx_w, dy=CANT_TIP, dz=Z_LOW_RAIL_BOT)
    m_mgn9_upper_x = rot_x_matrix(180.0, dx=CANT_TIP, dy=cy_w, dz=Z_UP_RAIL_TOP)

    # VERTICAL-FACED OUTER MGN9H RAILS mounted directly on inner vertical L-gantry walls (Y=202 -> 192, X=202 -> 192)!
    # North wall (Y=202 facing -Y): rot_x(+90) maps local +X->+X, +Y->+Z, +Z->-Y!
    m_mgn9_outer_n = rot_x_matrix(90.0, dx=outer_start, dy=WALL_IN, dz=Z_LOW_CF_BOT + 10.0)
    # East wall (X=202 facing -X): right-handed basis ex'=(0,1,0), ey'=(0,0,-1), ez'=(-1,0,0)!
    # Check det: (0,1,0)x(0,0,-1) = (-1,0,0) = ez' (+1 det!). Maps local X(0..172)->+Y(19..191), local Z(0..10)->-X(202..192)!
    m_mgn9_outer_e = [
        0.0,  0.0, -1.0, WALL_IN,
        1.0,  0.0,  0.0, outer_start,
        0.0, -1.0,  0.0, Z_UP_RAIL_TOP + 10.0,
    ]

    # 3-POINT TRIANGULAR MGN12H Z-RAILS:
    #   1) North shared mid-wall post (Y=237 facing -Y -> carriage face Y=224 flush on L-gantry back!)
    m_mgn12_n = rot_z_matrix(180.0, dx=14.0, dy=ZPOST_IN, dz=-10.0)
    #   2) East shared mid-wall post (X=237 facing -X -> carriage face X=224 flush on L-gantry back!)
    m_mgn12_e = rot_z_matrix(90.0, dx=ZPOST_IN, dy=14.0, dz=-10.0)
    #   3) NEW 45-DEG NE CORNER Z-RAIL (base at (232,232) facing (-0.7071,-0.7071) -> carriage face at (222.8,222.8)!)
    m_mgn12_ne = rot_z_matrix(135.0, dx=CORNER_RAIL_BASE_XY, dy=CORNER_RAIL_BASE_XY, dz=-10.0)

    # 4x NEMA 17 Steppers + 1x BTT SKR Pico (all bores & pockets pre-cut -> 0.00 mm3 overlap!)
    mx_x, mx_y = 162.0, 213.0
    my_x, my_y = 213.0, 162.0
    me_xy = 236.0
    m_motor_x = sc.translation_matrix(mx_x, mx_y, Z_LG_BOT - 2.0)               # Hanging under N leg, shaft UP into 22 mm channel
    m_motor_y = rot_x_matrix(180.0, dx=my_x, dy=my_y, dz=Z_LG_TOP + 2.0)        # Sitting atop E leg, shaft DOWN into 22 mm channel
    m_motor_z = sc.translation_matrix(196.0, 196.0, -27.0)                      # Upright on base floor (-67..-27), pulley -21..-6
    m_motor_e = rot_x_matrix(180.0, dx=me_xy, dy=me_xy, dz=TOWER_Z_TOP + 26.0)  # Inverted atop 26 mm Bowden housing (shaft ends @ 312 > 311!)
    m_pico = sc.translation_matrix(110.0, 196.0, -66.8)                         # Flat on base bay floor, +22 mm clear of Motor_Z!

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "01_quad_structure.sc", name="Q1_CustomStruct", parent=0),
        sc.insert_design(p_xplate, name="Q1_CrossingPlate", parent=0),
        sc.insert_design(p_ptfe, name="Q1_PTFE_Tube", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL_Q1", parent=0, matrix=m_th),
        sc.insert_design(PARTS_DIR / "01_toolhead_custom.sc", name="Q1_ToolheadCustom", parent=0, matrix=m_th),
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


def build_asm_full_v2() -> Path:
    """Full 4-Quadrant assembly: Stationary bed + Benchy + 4x circular-patterned Q1 modules + 2x WS7040 CPAP."""
    out = CAD_DIR / "asm_quadrinator_blockout.sc"
    # Mount WS7040 flat back flush at Y = +-261.0 (intake faces OUTWARD into cool room air; +1 mm clear of 260 mm tie-plate!)
    # rot_x(-90, dy=261.0) maps local +Z (0..42) -> world +Y (261.0..303.0)!
    # rot_x(+90, dy=-261.0) maps local +Z (0..42) -> world -Y (-261.0..-303.0)!
    cpap_dy = FRAME_OUT + 3.0 + 1.0  # 261.0 mm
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
# 3. RIGOROUS B-REP INTERFERENCE AUDIT (STATIC + 4-CORNER FULL STROKE CHECK!)
# ==============================================================================

def check_interference(sc_path: Path, label: str) -> int:
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=sc_path, results=True)
    res0 = res[0] if isinstance(res, list) else res.get("results", [{}])[0]
    interfs = res0.get("interferences", [])
    n = len(interfs)
    print(f"  [B-Rep Interference] {label:38s}: {n} hits")
    for hit in interfs[:15]:
        print(f"     ! {hit.get('a')} <-> {hit.get('b')}  vol={hit.get('volume_mm3', 0):.2f} mm3")
    if n > 15:
        print(f"     ... (+{n - 15} more)")
    return n


def run_kinematic_stroke_audit() -> Dict[str, int]:
    """Tests Q1 at ALL 4 EXTREME CORNERS of the 256x256 mm Bambu bed (+5.0 mm seam overlap = 133 mm stroke!) via live SolidCraft B-Rep!"""
    poses = {
        "Stroke_InnerSeam_(-5.0,-5.0)":  (-5.0,  -5.0),
        "Stroke_OuterCorner_(128.0,128.0)": (128.0, 128.0),
        "Stroke_SeamNorth_(-5.0,128.0)": (-5.0, 128.0),
        "Stroke_SeamEast_(128.0,-5.0)":  (128.0, -5.0),
    }
    results: Dict[str, int] = {}
    tmp_asm = CAD_DIR / "_tmp_stroke_check.sc"
    for label, (tx, ty) in poses.items():
        cx_p, cy_p = tx + D_CROSS, ty + D_CROSS
        p_xp, p_ptfe = build_crossing_plate_and_ptfe(cx_p, cy_p)
        build_quad_structure_v2(cx_p, cy_p)
        build_asm_quad_corner_v2(cx_p, cy_p, p_xp, p_ptfe, out_path=tmp_asm)
        results[label] = check_interference(tmp_asm, label)
    if tmp_asm.exists():
        tmp_asm.unlink()
    # Restore nominal seam pose (3, 3) cleanly!
    p_xp, p_ptfe = build_crossing_plate_and_ptfe(CX_NOM, CY_NOM)
    build_quad_structure_v2(CX_NOM, CY_NOM)
    build_asm_quad_corner_v2(CX_NOM, CY_NOM, p_xp, p_ptfe)
    return results


def render_v2(asm_toolhead: Path, asm_q1: Path, asm_full: Path) -> None:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    print("Rendering Rev-2.1 native Vulkan GPU views...")

    # --- 1. Isolated Complete Hotend & Crossing Toolhead Views (3 clear angles!) ---
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_detail_front34.png",
        camera={"target": [26.0, 26.0, 68.0], "yaw": -0.62, "pitch": 0.22, "distance": 235.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_detail_rear34.png",
        camera={"target": [30.0, 28.0, 74.0], "yaw": 1.18, "pitch": 0.26, "distance": 235.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_toolhead,
        RENDERS_DIR / "toolhead_detail_side_profile.png",
        camera={"target": [24.0, 24.0, 66.0], "yaw": -0.785, "pitch": 0.04, "distance": 225.0},
        width=1600, height=1050, quality="ultra",
    )

    # --- 2. Corner + Densified Vertical Rail + 45-deg NE Corner Z-Rail Detail View (looking OUTWARD into NE corner!) ---
    sc.snapshot_cad(
        asm_q1,
        RENDERS_DIR / "blockout_v2_corner_detail.png",
        camera={"target": [195.0, 195.0, 114.0], "yaw": 0.785, "pitch": 0.34, "distance": 265.0},
        width=1600, height=1050, quality="ultra",
    )

    # --- 3. Full 4-Quadrant Blockout Views ---
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v2_hero_iso.png",
        camera={"target": [0.0, 0.0, 108.0], "yaw": -0.75, "pitch": 0.44, "distance": 1060.0},
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v2_top_ortho.png",
        view="top",
        width=1400, height=1400, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v2_seam_closeup.png",
        camera={"target": [0.0, 0.0, 56.0], "yaw": -0.26, "pitch": 0.28, "distance": 255.0},
        section="y=-78,flip",
        width=1600, height=1050, quality="ultra",
    )
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_v2_cutaway_y0.png",
        camera={"target": [0.0, 0.0, 102.0], "yaw": 0.0, "pitch": 0.06, "distance": 820.0},
        section="y=0,flip",
        width=1600, height=1050, quality="ultra",
    )
    print("All 8 Rev-2.1 Vulkan renders saved to:", RENDERS_DIR)


def main() -> None:
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    print("1/5 Building zero-self-interference COTS Ref_* parts & complete tilted toolhead...")
    build_ref_benchy_clean()
    build_ref_nema17_clean()
    build_ref_chc_xl_complete()
    build_ref_fan_2510()
    build_toolhead_custom_parts()
    p_xplate, p_ptfe = build_crossing_plate_and_ptfe(CX_NOM, CY_NOM)
    asm_th = build_asm_toolhead_detail(p_xplate, p_ptfe)

    print("2/5 Building monolithic H2D L-gantry + 3-point 45-deg corner Z-rail Q1 module...")
    build_quad_structure_v2(CX_NOM, CY_NOM)
    asm_q1 = build_asm_quad_corner_v2(CX_NOM, CY_NOM, p_xplate, p_ptfe)

    print("3/5 Building full 4-quadrant circular-patterned assembly...")
    asm_full = build_asm_full_v2()

    print("4/5 Running live SolidCraft B-Rep interference audit (static + 4-corner full stroke!)...")
    n_th = check_interference(asm_th, "asm_toolhead_detail (nominal)")
    n_q1 = check_interference(asm_q1, "asm_quad_corner_module (nominal)")
    n_full = check_interference(asm_full, "asm_quadrinator_blockout (4x full)")
    stroke_res = run_kinematic_stroke_audit()
    # Rebuild asm_full cleanly after restoring nominal Q1
    asm_full = build_asm_full_v2()

    total_hits = n_th + n_q1 + n_full + sum(stroke_res.values())
    print(f"\n  === TOTAL B-REP INTERFERENCES (STATIC + 4-CORNER STROKE): {total_hits} ===\n")

    print("5/5 Rendering 8 high-res native Vulkan GPU views...")
    render_v2(asm_th, asm_q1, asm_full)
    print("DONE!")


if __name__ == "__main__":
    main()
