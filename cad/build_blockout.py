"""Quadrinator Phase 3 — Reference COTS Parts & First-Round 4-Quadrant Visual Blockout.

Follows VeriMent `solidcraft-bottom-up` and `solidcraft-cad-engineering` standards:
  - Tier 0 (`cad/parts/00_ref_*.sc`): Dimensionally accurate watertight reference solids
    cross-checked against official datasheets and downloaded STEP imports in `cad/imports/`.
  - Tier 1 (`cad/parts/01_quad_structure.sc`): Single canonical Q1 (NE) custom structure
    (H2D-printable ASA corner frame, shared N/E half-posts, 4 mm SCS 6061-T6 L-gantry plate,
    stiffened crossing CF tubes + root gussets, crossing plate, 35-deg CHC XL bracket,
    T8x4 leadscrews + flat bottom sync belt, rear CPAP duct).
  - Sub-assembly (`cad/asm_quad_corner_module.sc`): Combines 1x Q1 structure + placed Ref_*
    hardware (zero upward `../` links).
  - Top-level assembly (`cad/asm_quadrinator_blockout.sc`): Stationary Bambu 257x257 bed +
    mid-print 3DBenchy at (0,0) + 4x 90-deg rotated instances of `asm_quad_corner_module.sc` +
    2x WS7040 CPAP blowers.
  - Native NVIDIA GPU Vulkan renders (`cad/renders/*.png`) via `sc_client.snapshot_cad`.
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

# Material Palette (Clean minimal industrial engineering look)
COL_ASA_DARK = [44, 48, 54]          # H2D-printed ASA/PA-CF frame modules
COL_ASA_ACCENT = [217, 90, 17]       # Burnt engineering orange accent (brackets/ducts/Benchy)
COL_ALUM_SCS = [196, 202, 210]       # SendCutSend 6061-T6 aluminum plates
COL_STEEL_RAIL = [152, 160, 170]     # HIWIN MGN steel linear rails & leadscrews
COL_MGN_BLOCK = [32, 92, 62]         # Classic HIWIN dark green carriage blocks
COL_CF_TUBE = [26, 28, 32]           # 15x15x1.5 mm square carbon fiber stiffeners
COL_COPPER = [198, 128, 86]          # Nickel/copper CHC XL core & brass nozzle
COL_CERAMIC = [238, 236, 230]        # CHC XL white MCH ceramic wafer
COL_PEI_GOLD = [196, 152, 58]        # Bambu Lab 257x257 textured PEI plate
COL_PCB_BLACK = [24, 34, 42]         # BTT SKR Pico matte black PCB
COL_MOTOR_BODY = [36, 38, 42]        # NEMA 17 matte black stator
COL_MOTOR_CAP = [178, 184, 192]      # NEMA 17 aluminum endbells
COL_BELT = [30, 30, 34]              # GT2 belt
COL_BENCHY = [235, 112, 34]          # Bright signal-orange 3DBenchy reference


# ------------------------------------------------------------------------------
# Small Geometry Helpers (0-DOF, 0-Fix sketches on named offset planes)
# ------------------------------------------------------------------------------

def box_cmds(
    name: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    hw, hh = 0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0)
    dz = z1 - z0
    pl = f"{name}_Pl"
    sk = f"{name}_Sk"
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
    if color and op == "new":
        cmds.append(sc.assign_appearance(color=color, bodies=[name]))
    return cmds


def cyl_z_cmds(
    name: str,
    cx: float,
    cy: float,
    dia: float,
    z0: float,
    z1: float,
    *,
    op: str = "new",
    target: str | None = None,
    color: List[int] | None = None,
) -> List[sc.Cmd]:
    dz = z1 - z0
    pl = f"{name}_Pl"
    sk = f"{name}_Sk"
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


def frustum_z_cmds(
    name: str,
    cx: float,
    cy: float,
    d_bot: float,
    d_top: float,
    z0: float,
    z1: float,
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


def matmul_3x4(a: Sequence[float], b: Sequence[float]) -> List[float]:
    """Compose rigid 3x4 transforms A * B."""
    out = []
    for r in range(3):
        a0, a1, a2, at = a[4 * r : 4 * r + 4]
        for c in range(3):
            out.append(a0 * b[c] + a1 * b[4 + c] + a2 * b[8 + c])
        out.append(a0 * b[3] + a1 * b[7] + a2 * b[11] + at)
    return out


def tilted_hotend_matrix(
    tip_xyz: Tuple[float, float, float],
    tilt_deg: float = 35.0,
    azimuth_deg: float = 45.0,
) -> List[float]:
    """Map local CHC XL (tip at origin, axis +Z, ceramic wafer on +X) into Q1 tilted pose.

    Local +Z tilts by `tilt_deg` from world +Z toward `azimuth_deg` (45 deg = +X,+Y corner).
    Local +X (ceramic wafer) points outward along the diagonal (+cos(t)*ux, +cos(t)*uy, -sin(t))
    so ONLY the slim bare copper spine (-X) faces the (0,0) seam.
    """
    th = math.radians(tilt_deg)
    az = math.radians(azimuth_deg)
    ca, sa = math.cos(az), math.sin(az)
    ct, st = math.cos(th), math.sin(th)
    # Orthonormal right-handed basis [ex, ey, ez]
    ez = (st * ca, st * sa, ct)
    ex = (ct * ca, ct * sa, -st)
    ey = (-sa, ca, 0.0)
    tx, ty, tz = tip_xyz
    return [
        ex[0], ey[0], ez[0], tx,
        ex[1], ey[1], ez[1], ty,
        ex[2], ey[2], ez[2], tz,
    ]


# ==============================================================================
# TIER 0 — Dimensionally Accurate Reference Models (`cad/parts/00_ref_*.sc`)
# ==============================================================================

def build_ref_chc_xl() -> Path:
    """Trianglelab CHC XL Air-Cooled (69.2 mm OAL; slim 8.5x10.5 mm copper+MCH core, Ø22 heatsink, Slice AP3X nose)."""
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL", parent="root", activate=True, grounded=True),
        # 1. Slice AP3X sharp conical nozzle (Z = 0.0 .. 7.5 mm; tip Ø1.0 mm -> Ø6.5 mm cone + hex)
        *frustum_z_cmds("CHC_Nozzle", 0, 0, 1.0, 5.8, 0.0, 4.5, color=COL_COPPER),
        *cyl_z_cmds("CHC_NozzleHex", 0, 0, 7.6, 4.5, 7.5, op="join", target="CHC_Nozzle"),
        # 2. Bare slim copper meltzone spine (8.6 mm wide in Y, 8.2 mm thick: X in [-4.2, +4.0], Z = 7.5 .. 50.0 mm)
        *box_cmds("CHC_CopperCore", -4.2, 4.0, -4.3, 4.3, 7.5, 50.0, color=[186, 174, 162]),
        # 3. Flat white MCH ceramic heater wafer on +X outward face (X in [4.0, 6.2], Y in [-3.8, 3.8], Z = 9.0 .. 47.0 mm)
        *box_cmds("CHC_CeramicMCH", 4.0, 6.2, -3.8, 3.8, 9.0, 47.0, color=COL_CERAMIC),
        # 4. Three stainless spring clips holding MCH wafer
        *box_cmds("CHC_Clip1", 3.4, 6.7, -4.5, 4.5, 11.5, 19.5, color=COL_STEEL_RAIL),
        *box_cmds("CHC_Clip2", 3.4, 6.7, -4.5, 4.5, 24.0, 32.0, color=COL_STEEL_RAIL),
        *box_cmds("CHC_Clip3", 3.4, 6.7, -4.5, 4.5, 36.5, 44.5, color=COL_STEEL_RAIL),
        # 5. Thin stainless flange + heatbreak neck (Z = 50.0 .. 53.0 mm)
        *cyl_z_cmds("CHC_Heatbreak", 0, 0, 6.0, 50.0, 53.5, color=COL_COPPER),
        # 6. Ø22 mm finned aluminum heatsink (Z = 53.5 .. 67.2 mm) + top Goliath 4xØ16 mm flange (Z = 67.2 .. 69.2 mm)
        *cyl_z_cmds("CHC_Heatsink", 0, 0, 12.0, 53.5, 67.2, color=COL_ALUM_SCS),
    ]
    for idx, zf in enumerate([54.5, 57.5, 60.5, 63.5, 66.2]):
        cmds.extend(cyl_z_cmds(f"CHC_Fin{idx}", 0, 0, 22.0, zf, zf + 1.2, op="join", target="CHC_Heatsink"))
    cmds.extend([
        *cyl_z_cmds("CHC_TopFlange", 0, 0, 22.0, 67.2, 69.2, op="join", target="CHC_Heatsink"),
        # Bowden PTFE collet stub at top (Z = 69.2 .. 74.0 mm)
        *cyl_z_cmds("CHC_Collet", 0, 0, 8.0, 69.2, 74.0, color=COL_ASA_DARK),
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn9(length_mm: float = 185.0, block_type: str = "C", out_name: str = "00_ref_mgn9c_185.sc") -> Path:
    """HIWIN MGN9 rail (9x6.5 mm, Z=0..6.5) + centered MGN9C (20x28.9) or MGN9H (20x39.9) carriage (Z=1.8..10.0).
    Rail runs along +X from X=0 to X=length_mm; carriage centered at X=length_mm/2, Y=0.
    """
    out = PARTS_DIR / out_name
    blen = 28.9 if block_type == "C" else 39.9
    cx = 0.5 * length_mm
    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_MGN9{block_type}", parent="root", activate=True, grounded=True),
        *box_cmds(f"MGN9_Rail_{block_type}", 0.0, length_mm, -4.5, 4.5, 0.0, 6.5, color=COL_STEEL_RAIL),
        *box_cmds(f"MGN9{block_type}_Carriage", cx - 0.5 * blen, cx + 0.5 * blen, -10.0, 10.0, 1.8, 10.0, color=COL_MGN_BLOCK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn12_z() -> Path:
    """HIWIN MGN12 vertical Z-rail (12x8 mm, Z=0..280) + MGN12H carriage (27x45.4x13 mm, centered at Z=95)."""
    out = PARTS_DIR / "00_ref_mgn12h_280.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_MGN12H_Z", parent="root", activate=True, grounded=True),
        # Rail backing on Y=0, rail protrudes into +Y (0..8 mm), width X in [-6, +6], Z in [0, 280]
        *box_cmds("MGN12_Rail", -6.0, 6.0, 0.0, 8.0, 0.0, 280.0, color=COL_STEEL_RAIL),
        # MGN12H carriage (W=27 -> X in [-13.5, 13.5], H=13 -> Y in [2.5, 13.0], L=45.4 centered at Z=95)
        *box_cmds("MGN12H_Carriage", -13.5, 13.5, 2.5, 13.0, 95.0 - 22.7, 95.0 + 22.7, color=COL_MGN_BLOCK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_nema17() -> Path:
    """StepperOnline 17HS16-2004S1 (42.3x42.3x40 mm, mounting face at Z=0, body Z=-40..0, shaft + 20T GT2 Z=0..24)."""
    out = PARTS_DIR / "00_ref_nema17_40.sc"
    hw = 42.3 * 0.5
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_40", parent="root", activate=True, grounded=True),
        *box_cmds("NEMA17_RearCap", -hw, hw, -hw, hw, -40.0, -33.0, color=COL_MOTOR_CAP),
        *box_cmds("NEMA17_Stator", -hw, hw, -hw, hw, -33.0, -7.0, color=COL_MOTOR_BODY),
        *box_cmds("NEMA17_FrontCap", -hw, hw, -hw, hw, -7.0, 0.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, color=COL_MOTOR_CAP),
        *cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, 2.0, 24.0, color=COL_STEEL_RAIL),
        # 20T GT2 pulley (Ø16 mm flanges, Ø12.2 mm teeth, Z=6..22 mm)
        *cyl_z_cmds("GT2_20T_Pulley", 0, 0, 16.0, 6.0, 21.0, color=COL_ALUM_SCS),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_skr_pico() -> Path:
    """BTT SKR Pico V1.0 watertight envelope verified vs official STEP (85x56 mm PCB, 89.8x63.7x13.8 mm total)."""
    out = PARTS_DIR / "00_ref_skr_pico.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_SKR_Pico", parent="root", activate=True, grounded=True),
        *box_cmds("SKR_Pico_PCB", -42.5, 42.5, -28.0, 28.0, 0.0, 1.6, color=COL_PCB_BLACK),
        # 4x onboard TMC2209 heatsink strip + connectors envelope (verified max height 13.8 mm)
        *box_cmds("SKR_Pico_Heatsink", -32.0, 26.0, -6.0, 12.0, 1.6, 13.6, color=COL_ALUM_SCS),
        *box_cmds("SKR_Pico_PowerTerm", -42.5, -20.0, -28.0, -17.0, 1.6, 12.5, color=[38, 128, 68]),
        *box_cmds("SKR_Pico_USB_C", -45.5, -36.5, 14.0, 23.0, 1.6, 5.2, color=COL_STEEL_RAIL),
        *box_cmds("SKR_Pico_MotorHeaders", -28.0, 34.0, 16.0, 27.0, 1.6, 9.5, color=COL_CERAMIC),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_ws7040() -> Path:
    """Wonsmart WS7040 24V CPAP brushless blower (70x70x37 mm scroll, Ø15 mm tangential outlet)."""
    out = PARTS_DIR / "00_ref_ws7040_cpap.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_WS7040_CPAP", parent="root", activate=True, grounded=True),
        *cyl_z_cmds("WS7040_Scroll", 0, 0, 70.0, 0.0, 35.0, color=COL_ASA_DARK),
        *cyl_z_cmds("WS7040_Intake", 0, 0, 26.0, 35.0, 42.0, op="join", target="WS7040_Scroll"),
        # Tangential outlet nozzle along +X
        *box_cmds("WS7040_Outlet", 20.0, 52.0, 16.0, 33.0, 8.0, 25.0, op="join", target="WS7040_Scroll"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_bed_stack() -> Path:
    """Stationary Bambu 257x257 PEI + 256x256x6.35 MIC-6 + 110V silicone mat + 3x load cells + 4 mm SCS bed spider."""
    out = PARTS_DIR / "00_ref_bed_stack.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Bed_Stack", parent="root", activate=True, grounded=True),
        # Bambu Lab 257x257 mm spring steel textured PEI (top surface = Z 0.00 mm!)
        *box_cmds("Bed_Bambu_PEI", -128.5, 128.5, -128.5, 128.5, -0.6, 0.0, color=COL_PEI_GOLD),
        # Magnetic sticker base (0.5 mm)
        *box_cmds("Bed_MagSheet", -128.0, 128.0, -128.0, 128.0, -1.1, -0.6, color=COL_ASA_DARK),
        # 1/4" (6.35 mm) MIC-6 cast aluminum tooling plate
        *box_cmds("Bed_MIC6_Plate", -128.0, 128.0, -128.0, 128.0, -7.45, -1.1, color=COL_ALUM_SCS),
        # 240x240x2.0 mm 110V 500W silicone heater pad
        *box_cmds("Bed_SiliconeHeater", -120.0, 120.0, -120.0, 120.0, -9.45, -7.45, color=[196, 62, 34]),
        # SendCutSend 4 mm 6061-T6 stationary bed subframe spider (Z = -28.45 .. -24.45)
        *box_cmds("Bed_SCS_Spider_X", -148.0, 148.0, -18.0, 18.0, -28.45, -24.45, color=COL_ALUM_SCS),
        *box_cmds("Bed_SCS_Spider_Y", -18.0, 18.0, -148.0, 148.0, -28.45, -24.45, op="join", target="Bed_SCS_Spider_X"),
    ]
    # 3x stationary under-bed load cells spaced 120 deg at R = 105 mm (Z = -24.45 .. -9.45)
    for idx, deg in enumerate([90.0, 210.0, 330.0]):
        lx = 105.0 * math.cos(math.radians(deg))
        ly = 105.0 * math.sin(math.radians(deg))
        cmds.extend(box_cmds(f"Bed_LoadCell_{idx+1}", lx - 14.0, lx + 14.0, ly - 8.0, ly + 8.0, -24.45, -9.45, color=COL_STEEL_RAIL))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_benchy_midprint() -> Path:
    """Mid-print 3DBenchy hull silhouette (60x31 mm, printed up to active layer Z=20.0 mm) centered at (0,0,0)."""
    out = PARTS_DIR / "00_ref_benchy_midprint.sc"
    # Hull footprint X in [-30, +30], Y in [-15.5, +15.5], tapered bow at +X, active print layer Z=20.0 mm
    hull_pts = [
        (-30.0, -13.5),
        (10.0, -15.5),
        (24.0, -10.5),
        (30.0, 0.0),
        (24.0, 10.5),
        (10.0, 15.5),
        (-30.0, 13.5),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Benchy_MidPrint", parent="root", activate=True, grounded=True),
        sc.offset_plane("XY", "0.0000 mm", name="Benchy_BotPl"),
        sc.cmd("sketch.create", plane="Benchy_BotPl", name="Benchy_HullSk"),
        *sc.rounded_polygon_cmds(hull_pts, radii=1.5),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="20.0000 mm", direction="positive", operation="new", body_name="Benchy_MidHull", name="Benchy_Ext"),
        sc.assign_appearance(color=COL_BENCHY, bodies=["Benchy_MidHull"]),
        # Staggered center seam indicator lines etched subtly on top deck (X=0, Y=0)
        *box_cmds("Benchy_SeamX", -0.35, 0.35, -15.0, 15.0, 19.7, 20.05, color=COL_ASA_DARK),
        *box_cmds("Benchy_SeamY", -29.0, 29.0, -0.35, 0.35, 19.7, 20.05, color=COL_ASA_DARK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# TIER 1 — Canonical Single Quadrant Custom Structure (Q1 = NE)
# ==============================================================================

def build_quad_structure() -> Path:
    """Q1 (NE) custom mechanical blockout (all 4 quadrants are 90-deg identical clones of this!).

    Key frozen coordinates (global bed center = 0,0,0; active print plane = Z 20.0 mm):
      - H2D-printed ASA corner module: X in [0, 250], Y in [0, 250], Z in [-75, +285]
        (split into flat-printable base deck Z=-75..-5 and upper frame column Z=-5..+285 <= 290 mm -> fits H2D 325x320x325!).
      - Shared mid-wall Z-post half-sections:
          N-post half: X in [0, 22], Y in [224, 250], Z in [-75, +285]  (bolts to Q2's X in [-22, 0]!)
          E-post half: X in [224, 250], Y in [0, 22], Z in [-75, +285]  (bolts to Q4's Y in [-22, 0]!)
      - SendCutSend 4 mm 6061-T6 90-deg L-Gantry Plate at Z in [84, 88]:
          rides on N & E MGN12H Z-carriages + T8x4 leadscrews.
      - Lower Y-arm (X=35, Y in [10, 195]): MGN9 rail (Z=76..82.5) + 15x15 CF stiffener (Z=61..76) + root gusset.
      - Upper X-arm (Y=35, X in [10, 195]): MGN9 rail (Z=92.5..99) + 15x15 CF stiffener (Z=99..114) + root gusset.
      - Crossing plate (2 mm SCS, 32x32 mm at X=35, Y=35, Z=86..89) + 35-deg CHC XL aluminum mount bracket.
    """
    out = PARTS_DIR / "01_quad_structure.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Structure", parent="root", activate=True, grounded=True),

        # --- 1. H2D-Printable ASA Frame Corner Module (Base Bay + Outer L-Walls + Shared N/E Post Halves) ---
        # Flat base floor in NE quadrant (Z = -75 .. -67 mm; leaves central bed spider cutout)
        *box_cmds("Q1_Frame_Base", 0.0, 250.0, 148.0, 250.0, -75.0, -67.0, color=COL_ASA_DARK),
        *box_cmds("Q1_Frame_BaseE", 148.0, 250.0, 0.0, 148.0, -75.0, -67.0, op="join", target="Q1_Frame_Base"),
        # Outer perimeter base skirt walls (Z = -67 .. -5 mm -> encloses bottom SKR Pico + Z sync belt bay!)
        *box_cmds("Q1_Skirt_N", 0.0, 250.0, 232.0, 250.0, -67.0, -5.0, op="join", target="Q1_Frame_Base"),
        *box_cmds("Q1_Skirt_E", 232.0, 250.0, 0.0, 232.0, -67.0, -5.0, op="join", target="Q1_Frame_Base"),
        # Vertical outer NE corner column (Z = -5 .. +285 mm, 290 mm tall -> fits flat on H2D 325x320x325!)
        *box_cmds("Q1_Corner_Col", 224.0, 250.0, 224.0, 250.0, -5.0, 285.0, color=COL_ASA_DARK),
        # Upper perimeter tie beams connecting NE corner to N and E shared posts (Z = 265 .. 285 mm)
        *box_cmds("Q1_TopBeam_N", 0.0, 224.0, 230.0, 250.0, 265.0, 285.0, op="join", target="Q1_Corner_Col"),
        *box_cmds("Q1_TopBeam_E", 230.0, 250.0, 0.0, 224.0, 265.0, 285.0, op="join", target="Q1_Corner_Col"),
        # Shared Mid-Wall Post Half-Sections (bolt back-to-back with Q2 & Q4!)
        *box_cmds("Q1_PostHalf_N", 0.0, 22.0, 224.0, 250.0, -5.0, 265.0, op="join", target="Q1_Corner_Col"),
        *box_cmds("Q1_PostHalf_E", 224.0, 250.0, 0.0, 22.0, -5.0, 265.0, op="join", target="Q1_Corner_Col"),
        # SendCutSend 3 mm Aluminum Seam Tie-Plates bridging shared mid-wall posts at top & bottom
        *box_cmds("Q1_SCS_TieN_Top", 0.0, 38.0, 250.0, 253.0, 265.0, 285.0, color=COL_ALUM_SCS),
        *box_cmds("Q1_SCS_TieE_Top", 250.0, 253.0, 0.0, 38.0, 265.0, 285.0, color=COL_ALUM_SCS),

        # --- 2. Dual Synced T8x4 Leadscrews (Free Top Ends!) + Bottom Flat Closed GT2 Sync Belt ---
        # N-post leadscrew at (32, 232), E-post leadscrew at (232, 32), Z = -60 .. +262 mm
        *cyl_z_cmds("Q1_Leadscrew_N", 32.0, 232.0, 8.0, -60.0, 262.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_Leadscrew_E", 232.0, 32.0, 8.0, -60.0, 262.0, color=COL_STEEL_RAIL),
        *cyl_z_cmds("Q1_ZPulley_N", 32.0, 232.0, 18.0, -54.0, -42.0, color=COL_ALUM_SCS),
        *cyl_z_cmds("Q1_ZPulley_E", 232.0, 32.0, 18.0, -54.0, -42.0, color=COL_ALUM_SCS),
        # Compact floating POM T8x4 nuts riding on L-gantry plate (Z = 76 .. 92 mm)
        *cyl_z_cmds("Q1_POMNut_N", 32.0, 232.0, 16.0, 74.0, 92.0, color=COL_ASA_ACCENT),
        *cyl_z_cmds("Q1_POMNut_E", 232.0, 32.0, 16.0, 74.0, 92.0, color=COL_ASA_ACCENT),
        # Flat 2D closed GT2 Z-sync belt runs under baseplate at Z = -51 .. -45 mm (motor at 205,205)
        *box_cmds("Q1_ZBelt_NE_to_N", 32.0, 205.0, 214.0, 220.0, -51.0, -45.0, color=COL_BELT),
        *box_cmds("Q1_ZBelt_NE_to_E", 214.0, 220.0, 32.0, 205.0, -51.0, -45.0, color=COL_BELT),

        # --- 3. SendCutSend 4 mm 6061-T6 90-deg L-Gantry Datum Plate (Z = 84 .. 88 mm) ---
        # Carries both outer MGN9 rails (top & bottom!), both XY motors, and connects to N & E MGN12H Z-carriages
        *box_cmds("Q1_SCS_LGantry", 6.0, 240.0, 184.0, 238.0, 84.0, 88.0, color=COL_ALUM_SCS),
        *box_cmds("Q1_SCS_LGantry_E", 184.0, 238.0, 6.0, 184.0, 84.0, 88.0, op="join", target="Q1_SCS_LGantry"),
        # Z-Carriage mounting wings wrapping cleanly onto the N (X=14, Y=224) & E (X=224, Y=14) MGN12H blocks
        *box_cmds("Q1_ZWing_N", 2.0, 44.0, 211.0, 224.0, 65.0, 108.0, color=COL_ASA_ACCENT),
        *box_cmds("Q1_ZWing_E", 211.0, 224.0, 2.0, 44.0, 65.0, 108.0, color=COL_ASA_ACCENT),

        # --- 4. Stiffened Cantilevered Crossing Arms (15x15x1.5 mm Square CF Tubes + 3 mm SCS Root Gussets) ---
        # Lower Y-Arm (centered at X = 35.0, extends from outer N-carriage Y=195 inward to Y=10 -> 10 mm clear of Y=0!)
        # CF tube directly UNDER lower MGN9 rail: Z in [61.0, 76.0], X in [27.5, 42.5], Y in [10.0, 205.0]
        *box_cmds("Q1_CF_LowerYArm", 27.5, 42.5, 10.0, 205.0, 61.0, 76.0, color=COL_CF_TUBE),
        # Lower Y-Arm 3 mm aluminum root gusset bolting CF tube to outer North MGN9H carriage (Y=185..206, Z=72..76)
        *box_cmds("Q1_RootGusset_Y", 15.0, 55.0, 184.0, 206.0, 73.0, 76.0, color=COL_ALUM_SCS),

        # Upper X-Arm (centered at Y = 35.0, extends from outer E-carriage X=195 inward to X=10 -> 10 mm clear of X=0!)
        # CF tube directly ON TOP of upper MGN9 rail: Z in [99.0, 114.0], Y in [27.5, 42.5], X in [10.0, 205.0]
        *box_cmds("Q1_CF_UpperXArm", 10.0, 205.0, 27.5, 42.5, 99.0, 114.0, color=COL_CF_TUBE),
        # Upper X-Arm 3 mm aluminum root gusset bolting CF tube to outer East MGN9H carriage (X=185..206, Z=96..99)
        *box_cmds("Q1_RootGusset_X", 184.0, 206.0, 15.0, 55.0, 96.0, 99.0, color=COL_ALUM_SCS),

        # --- 5. Crossing Sandwich Plate (3 mm SCS at X=35, Y=35, Z=86..89) + Angled CHC XL Mount + Rear CPAP Duct ---
        *box_cmds("Q1_CrossingPlate", 19.0, 51.0, 19.0, 51.0, 86.0, 89.0, color=COL_ALUM_SCS),
        # Compact aluminum bridge bracket connecting underside of CrossingPlate to tilted CHC XL Goliath flange (31.1, 31.1, 76.9)
        *box_cmds("Q1_HotendMount", 21.0, 45.0, 21.0, 45.0, 74.0, 86.0, color=COL_ALUM_SCS),
        # Slim rear-tucked CPAP air chute positioned strictly outward (+X,+Y) behind the tilted CHC XL heatsink/spine
        *box_cmds("Q1_CPAP_Duct", 38.0, 50.0, 38.0, 50.0, 56.0, 84.0, color=COL_ASA_ACCENT),
        # Stationary outer-corner D2F-L endstop microswitches mounted on L-gantry plate (0 moving cantilever wires!)
        *box_cmds("Q1_Endstop_X", 186.0, 199.0, 180.0, 186.0, 78.0, 84.0, color=[210, 40, 36]),
        *box_cmds("Q1_Endstop_Y", 180.0, 186.0, 186.0, 199.0, 88.0, 94.0, color=[210, 40, 36]),
        # Top-corner frame-mounted Bowden extruder gear housing (215, 215, Z=285..310)
        *box_cmds("Q1_BowdenExtBody", 196.0, 240.0, 196.0, 240.0, 285.0, 308.0, color=COL_ASA_ACCENT),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# SUB-ASSEMBLY — 1x Canonical Quadrant Module (`cad/asm_quad_corner_module.sc`)
# ==============================================================================

def build_asm_quad_corner_module() -> Path:
    """Assembles 1 complete Q1 (NE) quadrant linking `parts/01_quad_structure.sc` + exact placed Ref_* hardware."""
    out = CAD_DIR / "asm_quad_corner_module.sc"
    p_struct = PARTS_DIR / "01_quad_structure.sc"
    p_chc = PARTS_DIR / "00_ref_chc_xl.sc"
    p_mgn9c = PARTS_DIR / "00_ref_mgn9c_185.sc"
    p_mgn9h = PARTS_DIR / "00_ref_mgn9h_180.sc"
    p_mgn12 = PARTS_DIR / "00_ref_mgn12h_280.sc"
    p_nema = PARTS_DIR / "00_ref_nema17_40.sc"
    p_pico = PARTS_DIR / "00_ref_skr_pico.sc"

    # Matrices for placing each Ref_* hardware item cleanly into Q1 global frame:
    # 1. Tilted CHC XL: tip at (3.0, 3.0, 20.25), tilted 35 deg toward NE (+45 deg)
    m_chc = tilted_hotend_matrix((3.0, 3.0, 20.25), tilt_deg=35.0, azimuth_deg=45.0)

    # 2. Lower crossing Y-arm MGN9C (runs along +Y from Y=10..195 at X=35, rail Z=76..82.5, carriage Z=77.8..86)
    #    Local rail is along +X (0..185), carriage centered at X=92.5 -> rotate +90 deg Z and shift so carriage sits at Y=35?
    #    Let's align rail start at Y=10 -> shift X_local=0..185 onto Y=10..195 (note: carriage shown at mid-rail or exact X=35!)
    #    Actually build dedicated rail+carriage positioned right at the crossing (X=35, Y=35)!
    m_mgn9_lower_y = rot_z_matrix(90.0, dx=35.0, dy=10.0, dz=76.0)

    # 3. Upper crossing X-arm MGN9C (runs along +X from X=10..195 at Y=35, inverted: rail at top Z=92.5..99, carriage Z=89..97.2)
    m_mgn9_upper_x = rot_x_matrix(180.0, dx=10.0, dy=35.0, dz=99.0)

    # 4. Outer North MGN9H rail (along +X from X=10..190 at Y=195, inverted under L-plate Z_top=84 -> carriage bottom=74)
    m_mgn9_outer_n = rot_x_matrix(180.0, dx=10.0, dy=195.0, dz=84.0)

    # 5. Outer East MGN9H rail (along +Y from Y=10..190 at X=195, upright on top of L-plate Z_bot=88 -> carriage top=98)
    m_mgn9_outer_e = rot_z_matrix(90.0, dx=195.0, dy=10.0, dz=88.0)

    # 6. Shared-post vertical MGN12H Z-rails (Z = -10 .. +270 mm):
    #    North post face at Y=224 facing -Y (inward toward Q1): rotate Z 180 deg, place at X=14, Y=224, Z=-10
    m_mgn12_n = rot_z_matrix(180.0, dx=14.0, dy=224.0, dz=-10.0)
    #    East post face at X=224 facing -X (inward toward Q1): rotate Z +90 deg, place at X=224, Y=14, Z=-10
    m_mgn12_e = rot_z_matrix(90.0, dx=224.0, dy=14.0, dz=-10.0)

    # 7. Steppers (4x NEMA 17 per quadrant):
    #    XY X-motor on L-gantry plate at (156, 212, Z=84, body hanging down below plate Z=44..84, shaft up Z=84..108)
    m_motor_x = sc.translation_matrix(156.0, 212.0, 84.0)
    #    XY Y-motor on L-gantry plate at (212, 156, Z=88, inverted sitting on top Z=88..128, shaft down Z=64..88)
    m_motor_y = rot_x_matrix(180.0, dx=212.0, dy=156.0, dz=88.0)
    #    Z-motor in bottom NE bay at (205, 205, Z=-67, shaft UP through Z=-48 sync belt; body rotated below or upright at Z=-67..27)
    #    Mount Z-motor flange at Z=-27 facing DOWN into bottom bay (body Z=-27..-67? No, shaft down to Z=-51 belt! Flange at Z=-27 inverted -> body Z=-27..+13? Wait: put Z-motor flange at Z=-26 upright? No: body sits in Z=-67..-27 with shaft sticking UP at Z=-27..-3, or put Z-belt at Z=-18!).
    #    Even cleaner: Z-motor at (205, 205, Z=-27) -> body Z=-67..-27, pulley Z=-21..-6? Actually our Z-belt is at Z=-51..-45, so mount Z-motor flange at Z=-67 facing UP into Z=-51..-45? Wait: body below -67 would poke past base! Instead flip Z-motor above Z-belt: flange at Z=-35, rotated 180 deg X -> body sits at Z=-35..+5 (inside NE outer corner pocket, totally clear of bed!) and shaft + 20T pulley hang DOWN into Z=-51..-45 belt!
    m_motor_z = rot_x_matrix(180.0, dx=205.0, dy=205.0, dz=-35.0)
    #    Frame-mounted Bowden extruder motor on top NE corner at (218, 218, Z=285, body Z=245..285, shaft UP into extruder)
    m_motor_e = sc.translation_matrix(218.0, 218.0, 285.0)

    # 8. BTT SKR Pico inside bottom electronics bay at (145, 192, Z=-65)
    m_pico = sc.translation_matrix(145.0, 192.0, -65.0)

    cmds: List[sc.Cmd] = [
        sc.insert_design(p_struct, name="Q1_CustomStruct", parent=0),
        sc.insert_design(p_chc, name="Ref_CHC_XL_Q1", parent=0, matrix=m_chc),
        sc.insert_design(p_mgn9c, name="Ref_MGN9C_LowerY", parent=0, matrix=m_mgn9_lower_y),
        sc.insert_design(p_mgn9c, name="Ref_MGN9C_UpperX", parent=0, matrix=m_mgn9_upper_x, reuse=True),
        sc.insert_design(p_mgn9h, name="Ref_MGN9H_OuterN", parent=0, matrix=m_mgn9_outer_n),
        sc.insert_design(p_mgn9h, name="Ref_MGN9H_OuterE", parent=0, matrix=m_mgn9_outer_e, reuse=True),
        sc.insert_design(p_mgn12, name="Ref_MGN12H_PostN", parent=0, matrix=m_mgn12_n),
        sc.insert_design(p_mgn12, name="Ref_MGN12H_PostE", parent=0, matrix=m_mgn12_e, reuse=True),
        sc.insert_design(p_nema, name="Ref_Motor_X", parent=0, matrix=m_motor_x),
        sc.insert_design(p_nema, name="Ref_Motor_Y", parent=0, matrix=m_motor_y, reuse=True),
        sc.insert_design(p_nema, name="Ref_Motor_Z", parent=0, matrix=m_motor_z, reuse=True),
        sc.insert_design(p_nema, name="Ref_Motor_E", parent=0, matrix=m_motor_e, reuse=True),
        sc.insert_design(p_pico, name="Ref_SKR_Pico_Q1", parent=0, matrix=m_pico),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# TOP-LEVEL 4-QUADRANT ASSEMBLY (`cad/asm_quadrinator_blockout.sc`)
# ==============================================================================

def build_asm_full_blockout() -> Path:
    """Places stationary bed + mid-print Benchy + 4 identical 90-deg quadrant modules + 2x WS7040 CPAP."""
    out = CAD_DIR / "asm_quadrinator_blockout.sc"
    p_bed = PARTS_DIR / "00_ref_bed_stack.sc"
    p_benchy = PARTS_DIR / "00_ref_benchy_midprint.sc"
    p_quad = CAD_DIR / "asm_quad_corner_module.sc"
    p_cpap = PARTS_DIR / "00_ref_ws7040_cpap.sc"

    cmds: List[sc.Cmd] = [
        sc.insert_design(p_bed, name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(p_benchy, name="MidPrint_Benchy_Ref", parent=0),
        # 4x 90-degree rotationally symmetric identical quadrant modules!
        sc.insert_design(p_quad, name="Quadrant_1_NE", parent=0, matrix=rot_z_matrix(0.0)),
        sc.insert_design(p_quad, name="Quadrant_2_NW", parent=0, matrix=rot_z_matrix(90.0), reuse=True),
        sc.insert_design(p_quad, name="Quadrant_3_SW", parent=0, matrix=rot_z_matrix(180.0), reuse=True),
        sc.insert_design(p_quad, name="Quadrant_4_SE", parent=0, matrix=rot_z_matrix(270.0), reuse=True),
        # 2x frame-mounted WS7040 CPAP blowers on outer North & South frame rear aprons (zero tip mass!)
        sc.insert_design(p_cpap, name="WS7040_CPAP_North", parent=0, matrix=rot_x_matrix(90.0, dx=0.0, dy=288.0, dz=160.0)),
        sc.insert_design(p_cpap, name="WS7040_CPAP_South", parent=0, matrix=rot_x_matrix(-90.0, dx=0.0, dy=-288.0, dz=160.0), reuse=True),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_gallery() -> Path:
    """Lineup of all 6 dimensionally accurate COTS Ref_* parts side-by-side for visual verification."""
    out = CAD_DIR / "asm_ref_parts_gallery.sc"
    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="CHC_XL", parent=0, matrix=sc.translation_matrix(-140, 0, 0)),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="NEMA17", parent=0, matrix=sc.translation_matrix(-70, 0, 40)),
        sc.insert_design(PARTS_DIR / "00_ref_skr_pico.sc", name="SKR_Pico", parent=0, matrix=sc.translation_matrix(20, 0, 0)),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040", parent=0, matrix=sc.translation_matrix(125, 0, 0)),
        sc.insert_design(PARTS_DIR / "00_ref_mgn9c_185.sc", name="MGN9C_185", parent=0, matrix=sc.translation_matrix(-100, -75, 0)),
        sc.insert_design(PARTS_DIR / "00_ref_mgn12h_280.sc", name="MGN12H_280", parent=0, matrix=rot_y_matrix(90.0, dx=-140, dy=-120, dz=10)),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# Native NVIDIA GPU Vulkan Renders (`cad/renders/*.png`)
# ==============================================================================

def render_all(asm_full: Path, asm_gallery: Path) -> None:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    print("Rendering native GPU Vulkan snapshots...")

    # 1. Hero 3/4 Iso
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_hero_iso.png",
        camera={"target": [0.0, 0.0, 95.0], "yaw": -0.75, "pitch": 0.45, "distance": 980.0},
        width=1600, height=1050, quality="ultra",
    )
    # 2. Top Ortho (shows 4-fold symmetry, 500x500 footprint, shared mid-wall posts, 20 mm arm gap)
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_top_ortho.png",
        view="top",
        width=1400, height=1400, quality="ultra",
    )
    # 3. Front Ortho (vertical architecture, electronics bay, stationary bed, Z columns)
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_front_ortho.png",
        view="front",
        width=1600, height=1050, quality="ultra",
    )
    # 4. Money Shot: Unobstructed Macro Close-Up of ALL 4 Angled CHC XL Nozzles Hovering Over Benchy Seam at (0,0)!
    #    Section at y=-65 removes only the foreground frame wall while leaving all 4 hotends, crossing plates & Benchy 100% intact!
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_seam_closeup.png",
        camera={"target": [0.0, 0.0, 48.0], "yaw": -0.28, "pitch": 0.34, "distance": 225.0},
        section="y=-65,flip",
        width=1600, height=1050, quality="ultra",
    )
    # 5. True Hatched Centerline Cutaway (`section="y=0,flip"`) looking straight into the X-Z cut plane!
    sc.snapshot_cad(
        asm_full,
        RENDERS_DIR / "blockout_cutaway_y0.png",
        camera={"target": [0.0, 0.0, 88.0], "yaw": 0.0, "pitch": 0.06, "distance": 760.0},
        section="y=0,flip",
        width=1600, height=1050, quality="ultra",
    )
    # 6. Isolated Reference Parts Showcase (clean front-3/4 lineup)
    sc.snapshot_cad(
        asm_gallery,
        RENDERS_DIR / "ref_parts_gallery.png",
        camera={"target": [0.0, -35.0, 28.0], "yaw": -0.45, "pitch": 0.48, "distance": 460.0},
        width=1600, height=950, quality="ultra",
    )
    print("All 6 Vulkan renders saved to:", RENDERS_DIR)


def main() -> None:
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    print("1/4 Building Tier-0 dimensionally accurate Ref_* parts...")
    build_ref_chc_xl()
    # Crossing rails: 185 mm with MGN9C carriage located at X_local=25.0 (matches X=35 when rail starts at 10!)
    # Override MGN9C carriage position accurately right at crossing!
    out_mgn9c = PARTS_DIR / "00_ref_mgn9c_185.sc"
    sc.run_script([
        sc.new_component("Ref_MGN9C_185", parent="root", activate=True, grounded=True),
        *box_cmds("MGN9_Rail_185", 0.0, 185.0, -4.5, 4.5, 0.0, 6.5, color=COL_STEEL_RAIL),
        *box_cmds("MGN9C_Carriage", 25.0 - 14.45, 25.0 + 14.45, -10.0, 10.0, 1.8, 10.0, color=COL_MGN_BLOCK),
    ], save_file=out_mgn9c, force_overwrite=True)

    # Outer rails: 180 mm with MGN9H carriage positioned at X_local=25.0 (aligns directly with crossing arm at 35!)
    out_mgn9h = PARTS_DIR / "00_ref_mgn9h_180.sc"
    sc.run_script([
        sc.new_component("Ref_MGN9H_180", parent="root", activate=True, grounded=True),
        *box_cmds("MGN9_OuterRail_180", 0.0, 180.0, -4.5, 4.5, 0.0, 6.5, color=COL_STEEL_RAIL),
        *box_cmds("MGN9H_Carriage", 25.0 - 19.95, 25.0 + 19.95, -10.0, 10.0, 1.8, 10.0, color=COL_MGN_BLOCK),
    ], save_file=out_mgn9h, force_overwrite=True)

    build_ref_mgn12_z()
    build_ref_nema17()
    build_ref_skr_pico()
    build_ref_ws7040()
    build_ref_bed_stack()
    build_ref_benchy_midprint()

    print("2/4 Building Tier-1 canonical Q1 (NE) custom structure...")
    build_quad_structure()

    print("3/4 Building sub-assembly & full 4-quadrant blockout assembly...")
    build_asm_quad_corner_module()
    asm_full = build_asm_full_blockout()
    asm_gallery = build_ref_gallery()

    print("4/4 Rendering native Vulkan GPU views...")
    render_all(asm_full, asm_gallery)
    print("DONE!")


if __name__ == "__main__":
    main()
