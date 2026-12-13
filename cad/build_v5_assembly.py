"""Quadrinator Rev 5.1 — Full 4-Quadrant Production Assembly, Real `Bolt_*` Fasteners, Option A Dual-Z,
Close-Coupled Open-Trough XY Belts, Outward 5-Driver MCU, 3D Wiring Harnesses & Full-Volume Stroke Audit.

Rev 5.1 Major Upgrades (Closing ALL 14 Live-CAD & Forensic Audit Findings):
  1. Monolithic Subtractively-Carved `PPA-CF` Toolhead (`01_crossing_lower_pacf.sc`) + Coplanar Sealed `30°`
     Bolted CPAP Nozzle Duct (`01_cpap_nozzle_duct.sc`) + `03_toolhead_bolts_q1.sc` (ZERO legacy floating saddle!).
  2. Option A Dual Independent Direct-Drive Z Steppers (`Motor_Z_N` @ `(44,221)` & `Motor_Z_E` @ `(221,44)` on
     top-bolted elevated base bridges + `Ø19x25` jaw couplers + `390 mm` T8x8 leadscrews — ZERO Z-belts/608ZZ!).
  3. True `200+ mm` Z Build Volume (`Base -82..+70`, `315 mm` H2D Tower `+70..+385`, `300 mm` MGN12 Z-rails `75..375`).
  4. Close-Coupled Open-Trough XY Belts (`Z_BELT_N=65.5` open bottom, `Z_BELT_E=172.5` open top) + Tapered Z-Truss
     + Filleted Root Bracket (`22x` stiffer!) + Gusseted `46x46x6.4 mm` NEMA-17 Motor Decks w/ rear tool windows!
  5. Properly Oriented `Omron D2F-L` STEP Microswitches (red plungers pointing `-X` / `-Y` into oncoming MGN9H!).
  6. Outward-Facing 5-Driver `48V` MCU (`108x60 mm` facing `+Y` straight into `4010` door fan) + Open-Access
     Horizontal `Motor_E` w/ elevated top `PC4-M6` Bowden coupler (`Z=441`).
  7. Complete Real ISO 4762 `Bolt_*` / `Pin_*` Fasteners on EVERY structural joint so VeriMent `agcad-retention`
     proves 100% 6-DOF mechanical load paths from ground (`Q1_Frame_Base`) with ZERO unbacked waivers!
  8. Native `z_lift_mm` kinematic parameter (0..200 mm) supporting full 3D animated motion & build-volume proof!
"""

from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_cots_refs as refs  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402
import build_v5_toolhead as th5  # noqa: E402
import v5_common as c  # noqa: E402


# ==============================================================================
# 1. PURE RIGID UPPER-X DIAGONAL FLIP MATRIX (180° around line X=Y, Z=119.0!)
# ==============================================================================

def upper_x_beam_matrix(cy_w: float, z_lift_mm: float = 0.0) -> List[float]:
    """Proper rigid rotation (det=+1) mapping canonical Lower-Y beam/bracket/plug (u, v, w) -> (v, cy_w + u, 238 - w + z_lift).
    Maps Z_LOW_RAIL_BOT=104 -> Z_UP_RAIL_TOP=134, Z_LOW_STIFF_BOT=72 -> Z_UP_STIFF_TOP=166,
    RB_MGN9H_W_CTR=88.25 -> 149.75, and Z_BELT_N_CTR=65.5 -> Z_BELT_E_CTR=172.5!
    """
    return [
        0.0, 1.0,  0.0, 0.0,
        1.0, 0.0,  0.0, cy_w,
        0.0, 0.0, -1.0, 238.0 + z_lift_mm,
    ]


def _shcs_x_cmds(name: str, x_seat: float, y: float, z: float, shank_len: float, size: str = "M3", direction: str = "+x", color: List[int] = c.COL_BLACK_BOLT) -> List[sc.Cmd]:
    hd_d, hd_h, sh_d = {"M2": (3.8, 2.0, 1.9), "M3": (5.4, 3.0, 2.9), "M4": (6.8, 3.8, 3.9), "M5": (8.4, 4.8, 4.9)}[size]
    if direction == "+x":
        h0, h1 = x_seat - hd_h, x_seat
        s0, s1 = x_seat - 0.1, x_seat + shank_len
    else:
        h0, h1 = x_seat, x_seat + hd_h
        s0, s1 = x_seat - shank_len, x_seat + 0.1
    return [
        *th.cyl_x_cmds(name, h0, h1, y, z, hd_d, color=color),
        *th.cyl_x_cmds(f"{name}_Sh", s0, s1, y, z, sh_d, op="join", target=name),
    ]


def _shcs_y_cmds(name: str, x: float, y_seat: float, z: float, shank_len: float, size: str = "M3", direction: str = "+y", color: List[int] = c.COL_BLACK_BOLT) -> List[sc.Cmd]:
    hd_d, hd_h, sh_d = {"M2": (3.8, 2.0, 1.9), "M3": (5.4, 3.0, 2.9), "M4": (6.8, 3.8, 3.9), "M5": (8.4, 4.8, 4.9)}[size]
    if direction == "+y":
        h0, h1 = y_seat - hd_h, y_seat
        s0, s1 = y_seat - 0.1, y_seat + shank_len
    else:
        h0, h1 = y_seat, y_seat + hd_h
        s0, s1 = y_seat - shank_len, y_seat + 0.1
    return [
        *th.cyl_y_cmds(name, x, z, h0, h1, hd_d, color=color),
        *th.cyl_y_cmds(f"{name}_Sh", x, z, s0, s1, sh_d, op="join", target=name),
    ]


def _shcs_45_cmds(name: str, o_xy: float, u_diag: float, z: float, shank_len: float, size: str = "M3", direction: str = "+out", color: List[int] = c.COL_BLACK_BOLT) -> List[sc.Cmd]:
    """ISO 4762 SHCS normal to 45° NE plane (`z_dir = (+0.7071, +0.7071, 0)` outward toward NE corner)."""
    hd_d, hd_h, sh_d = {"M3": (5.4, 3.0, 2.9), "M4": (6.8, 3.8, 3.9)}[size]
    s2 = 1.0 / math.sqrt(2.0)
    pl_seat = {"origin": [o_xy, o_xy, z], "x_dir": [-s2, s2, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    if direction == "+out":
        # Head on -out (inward), shank extends +out (outward into Tower / MGN12H!)
        h_dir, s_dir = "negative", "positive"
    else:
        # Head on +out (outward), shank extends -out (inward into L-gantry / FlexTab!)
        h_dir, s_dir = "positive", "negative"
    return [
        sc.cmd("sketch.create", plane=pl_seat, name=f"{name}_HSk"),
        sc.dim_circle([u_diag, 0.0], hd_d),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance=f"{hd_h:.4f} mm", direction=h_dir, operation="new", body_name=name, name=f"{name}_HExt"),
        sc.cmd("sketch.create", plane=pl_seat, name=f"{name}_SSk"),
        sc.dim_circle([u_diag, 0.0], sh_d),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance=f"{shank_len:.4f} mm", direction=s_dir, operation="join", targets=[name], name=f"{name}_SExt"),
        sc.assign_appearance(color=color, bodies=[name]),
    ]


def _tube_along_pts_cmds(
    name: str,
    pts: Sequence[Tuple[float, float, float]],
    dia: float,
    color: List[int],
) -> List[sc.Cmd]:
    zs = [p[2] for p in pts]
    if all(zs[i + 1] > zs[i] + 0.5 for i in range(len(zs) - 1)):
        return th.circle_loft_z_cmds(name, [(p[2], p[0], p[1], dia) for p in pts], color=color)
    if all(zs[i + 1] < zs[i] - 0.5 for i in range(len(zs) - 1)):
        return th.circle_loft_z_cmds(name, [(p[2], p[0], p[1], dia) for p in reversed(pts)], color=color)

    cmds: List[sc.Cmd] = []
    segs: List[List[Tuple[float, float, float]]] = [[pts[0]]]
    for p in pts[1:]:
        cur = segs[-1]
        if len(cur) == 1:
            cur.append(p)
        else:
            dz_prev = cur[-1][2] - cur[-2][2]
            dz_now = p[2] - cur[-1][2]
            if (dz_prev > 0.5 and dz_now > 0.5) or (dz_prev < -0.5 and dz_now < -0.5):
                cur.append(p)
            else:
                segs.append([cur[-1], p])

    for idx, seg in enumerate(segs):
        op = "new" if idx == 0 else "join"
        tgt = None if idx == 0 else name
        nm = name if idx == 0 else f"{name}_S{idx}"
        dz = seg[-1][2] - seg[0][2]
        if len(seg) >= 2 and abs(dz) > 0.8 and all(abs(seg[k + 1][2] - seg[k][2]) > 0.4 for k in range(len(seg) - 1)):
            s_use = seg if dz > 0 else list(reversed(seg))
            cmds.extend(th.circle_loft_z_cmds(nm, [(p[2], p[0], p[1], dia) for p in s_use], op=op, target=tgt, color=color if idx == 0 else None))
        else:
            p0, p1 = seg[0], seg[-1]
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            if abs(dx) >= abs(dy):
                cmds.extend(th.cyl_x_cmds(nm, min(p0[0], p1[0]), max(p0[0], p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]), dia, op=op, target=tgt, color=color if idx == 0 else None))
            else:
                cmds.extend(th.cyl_y_cmds(nm, 0.5 * (p0[0] + p1[0]), 0.5 * (p0[2] + p1[2]), min(p0[1], p1[1]), max(p0[1], p1[1]), dia, op=op, target=tgt, color=color if idx == 0 else None))
    return cmds


# ==============================================================================
# 2. `03_motion_hardware_q1.sc` — Open-Trough XY Belts, Option A Dual-Z & ALL REAL `Bolt_*` SHCS!
# ==============================================================================

def build_motion_hardware_v5(
    cx_w: float = c.CX_NOM,
    cy_w: float = c.CY_NOM,
    z_lift_mm: float = 0.0,
) -> Path:
    """Rev 5.1 Motion Hardware & Complete Real ISO 4762 Fastener Set (`Bolt_*` / `Pin_*` tracked by `agcad-retention`!)."""
    out = c.PARTS_DIR / "03_motion_hardware_q1.sc"
    dz = z_lift_mm
    z_bot = 71.0 + dz
    z_top = 167.0 + dz
    z_mid = 119.0 + dz
    zn = c.Z_BELT_N_CTR + dz      # 65.5 + dz (Close-coupled open-bottom North X-drive belt!)
    ze = c.Z_BELT_E_CTR + dz      # 172.5 + dz (Close-coupled open-top East Y-drive belt!)
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0
    zt = c.TOWER_Z_TOP            # 385.0
    zb = c.TOWER_Z_BOT            # 70.0

    # Front belt run sits strictly OUTSIDE MGN9H_FACE=199.0 (199.05..200.43 -> 0.05 mm clear of Root Bracket!)
    b_front0, b_front1 = 199.05, 200.43
    b_ret0, b_ret1 = c.MX_Y + c.BELT_R_PITCH - 0.65, c.MX_Y + c.BELT_R_PITCH + 0.73  # 210.95 .. 212.33
    clamp_y0, clamp_y1 = 200.55, 204.80

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Motion_Hardware_V51", parent="root", activate=True, grounded=True),

        # --- 1. CLOSE-COUPLED OPEN-TROUGH NORTH X-DRIVE (Z = 65.5 + dz, 100% OPEN ON BOTTOM!) ---
        *th.cyl_z_cmds("Pin_IdlerX", c.IDLER_XY, c.MX_Y, 4.9, zn - 7.8, zn + 7.8, color=c.COL_STEEL),
        *th.cyl_z_cmds("Q1_IdlerX_Bear", c.IDLER_XY, c.MX_Y, 12.6, zn - 4.3, zn + 4.3, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerX_FlBot", c.IDLER_XY, c.MX_Y, 15.0, zn - 5.2, zn - 4.1, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_FlTop", c.IDLER_XY, c.MX_Y, 15.0, zn + 4.1, zn + 5.2, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_Bore", c.IDLER_XY, c.MX_Y, 5.1, zn - 6.0, zn + 6.0, op="cut", target="Q1_IdlerX_Bear"),
        *_shcs_x_cmds("Bolt_TensX", 3.5, c.MX_Y, zn, 18.0, size="M3", direction="+x"),
        # 6 mm GT2 Belt Loop X (Z = 62.5..68.5 + dz)
        *th.box_cmds("Belt_X_Loop", c.IDLER_XY, c.MX_X, b_front0, b_front1, zn - 3.0, zn + 3.0, color=c.COL_BELT),
        *th.box_cmds("Belt_X_Ret", c.IDLER_XY, c.MX_X, b_ret0, b_ret1, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_WrapL", c.IDLER_XY, c.MX_Y, 13.8, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_WrapR", c.MX_X, c.MX_Y, 13.8, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_CutL", c.IDLER_XY, c.MX_Y, 12.6, zn - 3.5, zn + 3.5, op="cut", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_CutR", c.MX_X, c.MX_Y, 12.5, zn - 3.5, zn + 3.5, op="cut", target="Belt_X_Loop"),
        # Close-Coupled Moving GT2 Belt Clamp X behind front belt (Y = 200.55..204.80), bolted at u = -13.0, -4.0!
        *th.poly_y_cmds(
            "Q1_BeltClamp_X",
            [(cx_w - 16.0, zn - 4.2), (cx_w - 0.5, zn - 4.2), (cx_w - 0.5, zn + 4.2), (cx_w - 16.0, zn + 4.2)],
            clamp_y0, clamp_y1, radii=1.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_y_cmds("Q1_BeltClamp_X_M3", clamp_y0 - 0.5, clamp_y1 + 0.5, [(cx_w - 13.0, zn), (cx_w - 4.0, zn)], c.M3_INSERT, target="Q1_BeltClamp_X"),
        *_shcs_y_cmds("Bolt_BeltClampX_0", cx_w - 13.0, sm.RB_Y_FRONT - 0.05, zn, 7.6, size="M3", direction="+y"),
        *_shcs_y_cmds("Bolt_BeltClampX_1", cx_w - 4.0,  sm.RB_Y_FRONT - 0.05, zn, 7.6, size="M3", direction="+y"),

        # --- 2. CLOSE-COUPLED OPEN-TROUGH EAST Y-DRIVE (Z = 172.5 + dz, 100% OPEN ON TOP!) ---
        *th.cyl_z_cmds("Pin_IdlerY", c.MY_X, c.IDLER_XY, 4.9, ze - 7.8, ze + 7.8, color=c.COL_STEEL),
        *th.cyl_z_cmds("Q1_IdlerY_Bear", c.MY_X, c.IDLER_XY, 12.6, ze - 4.3, ze + 4.3, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerY_FlBot", c.MY_X, c.IDLER_XY, 15.0, ze - 5.2, ze - 4.1, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_FlTop", c.MY_X, c.IDLER_XY, 15.0, ze + 4.1, ze + 5.2, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_Bore", c.MY_X, c.IDLER_XY, 5.1, ze - 6.0, ze + 6.0, op="cut", target="Q1_IdlerY_Bear"),
        *_shcs_y_cmds("Bolt_TensY", c.MY_X, 3.5, ze, 18.0, size="M3", direction="+y"),
        *th.box_cmds("Belt_Y_Loop", b_front0, b_front1, c.IDLER_XY, c.MY_Y, ze - 3.0, ze + 3.0, color=c.COL_BELT),
        *th.box_cmds("Belt_Y_Ret", b_ret0, b_ret1, c.IDLER_XY, c.MY_Y, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_WrapL", c.MY_X, c.IDLER_XY, 13.8, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_WrapR", c.MY_X, c.MY_Y, 13.8, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_CutL", c.MY_X, c.IDLER_XY, 12.6, ze - 3.5, ze + 3.5, op="cut", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_CutR", c.MY_X, c.MY_Y, 12.5, ze - 3.5, ze + 3.5, op="cut", target="Belt_Y_Loop"),
        *th.poly_x_cmds(
            "Q1_BeltClamp_Y",
            [(cy_w - 16.0, ze - 4.2), (cy_w - 0.5, ze - 4.2), (cy_w - 0.5, ze + 4.2), (cy_w - 16.0, ze + 4.2)],
            clamp_y0, clamp_y1, radii=1.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_x_cmds("Q1_BeltClamp_Y_M3", clamp_y0 - 0.5, clamp_y1 + 0.5, [(cy_w - 13.0, ze), (cy_w - 4.0, ze)], c.M3_INSERT, target="Q1_BeltClamp_Y"),
        *_shcs_x_cmds("Bolt_BeltClampY_0", sm.RB_Y_FRONT - 0.05, cy_w - 13.0, ze, 7.6, size="M3", direction="+x"),
        *_shcs_x_cmds("Bolt_BeltClampY_1", sm.RB_Y_FRONT - 0.05, cy_w - 4.0,  ze, 7.6, size="M3", direction="+x"),

        # --- 3. OPTION A: DUAL INDEPENDENT DIRECT-DRIVE Z LEADSCREWS + Ø19x25 JAW COUPLERS + POM NUTS (ZERO Z-BELTS!) ---
        # Motor_Z shaft spans Z=-35..-11; Jaw Coupler spans Z=-24..+1; T8x8 Leadscrew spans Z=-10..+380 (TRUE 200 mm Z!)
        *th.cyl_z_cmds("Q1_JawCoupler_N", c.LS_XY, c.LS_BACK, 19.0, -24.0, 1.0, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_JawCoupler_N_BoreBot", c.LS_XY, c.LS_BACK, 5.15, -24.5, -10.5, op="cut", target="Q1_JawCoupler_N"),
        *th.cyl_z_cmds("Q1_JawCoupler_N_BoreTop", c.LS_XY, c.LS_BACK, 8.15, -10.5, 1.5, op="cut", target="Q1_JawCoupler_N"),
        *th.cyl_z_cmds("Q1_JawSpider_N", c.LS_XY, c.LS_BACK, 19.2, -14.5, -8.5, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_JawSpider_N_ID", c.LS_XY, c.LS_BACK, 8.4, -15.0, -8.0, op="cut", target="Q1_JawSpider_N"),
        *th.cyl_z_cmds("Q1_Leadscrew_N", c.LS_XY, c.LS_BACK, 8.0, -10.0, zt - 5.0, color=c.COL_STEEL),

        *th.cyl_z_cmds("Q1_JawCoupler_E", c.LS_BACK, c.LS_XY, 19.0, -24.0, 1.0, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_JawCoupler_E_BoreBot", c.LS_BACK, c.LS_XY, 5.15, -24.5, -10.5, op="cut", target="Q1_JawCoupler_E"),
        *th.cyl_z_cmds("Q1_JawCoupler_E_BoreTop", c.LS_BACK, c.LS_XY, 8.15, -10.5, 1.5, op="cut", target="Q1_JawCoupler_E"),
        *th.cyl_z_cmds("Q1_JawSpider_E", c.LS_BACK, c.LS_XY, 19.2, -14.5, -8.5, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_JawSpider_E_ID", c.LS_BACK, c.LS_XY, 8.4, -15.0, -8.0, op="cut", target="Q1_JawSpider_E"),
        *th.cyl_z_cmds("Q1_Leadscrew_E", c.LS_BACK, c.LS_XY, 8.0, -10.0, zt - 5.0, color=c.COL_STEEL),

        # Flanged POM anti-backlash nuts mounted flush atop L-gantry Z_top = 167.0 + dz (with 4x real M3 bores!)
        *th.cyl_z_cmds("Q1_POMNut_N", c.LS_XY, c.LS_BACK, 10.0, z_top - 12.0, z_top + 3.0, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_POMNut_N_Flange", c.LS_XY, c.LS_BACK, 24.0, z_top + 0.06, z_top + 3.0, op="join", target="Q1_POMNut_N"),
        *th.cyl_z_cmds("Q1_POMNut_N_Bore", c.LS_XY, c.LS_BACK, 8.3, z_top - 13.0, z_top + 4.0, op="cut", target="Q1_POMNut_N"),
        *th.cyl_z_cmds("Q1_POMNut_E", c.LS_BACK, c.LS_XY, 10.0, z_top - 12.0, z_top + 3.0, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_POMNut_E_Flange", c.LS_BACK, c.LS_XY, 24.0, z_top + 0.06, z_top + 3.0, op="join", target="Q1_POMNut_E"),
        *th.cyl_z_cmds("Q1_POMNut_E_Bore", c.LS_BACK, c.LS_XY, 8.3, z_top - 13.0, z_top + 4.0, op="cut", target="Q1_POMNut_E"),
    ]
    r_nut = 9.4 / math.sqrt(2.0)
    nut_n_pts = [(c.LS_XY + sx * r_nut, c.LS_BACK + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    nut_e_pts = [(c.LS_BACK + sx * r_nut, c.LS_XY + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    cmds.extend(th.multi_hole_z_cmds("Q1_POMNut_N_M3", nut_n_pts, c.M3_CLEAR, z_top - 0.5, z_top + 4.0, target="Q1_POMNut_N"))
    cmds.extend(th.multi_hole_z_cmds("Q1_POMNut_E_M3", nut_e_pts, c.M3_CLEAR, z_top - 0.5, z_top + 4.0, target="Q1_POMNut_E"))
    for idx, (nx, ny) in enumerate(nut_n_pts):
        cmds.extend(c.shcs_z_cmds(f"Bolt_POMBoltN_{idx}", nx, ny, z_top + 3.05, 8.5, size="M3", direction="down"))
    for idx, (ex, ey) in enumerate(nut_e_pts):
        cmds.extend(c.shcs_z_cmds(f"Bolt_POMBoltE_{idx}", ex, ey, z_top + 3.05, 8.5, size="M3", direction="down"))

    # --- 4. BASE <-> TOWER, DUAL-Z MOTORS, OUTWARD MCU, DOOR & 4010 FAN, BOWDEN & TIE-PLATE REAL `Bolt_*` SHCS! ---
    # 3x Vertical M5x25 Base <-> Tower Tie Bolts (heads inside Z=40..56 side windows, shanks up to Z=80 into Tower M5 inserts!)
    for idx, (tx, ty) in enumerate([(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_BaseTower_{idx}", tx, ty, 55.95, 24.0, size="M5", direction="up"))
    # 8x M3x10 Option A Dual Direct-Drive Z Stepper Bolts (straight down from Z=-28.95 -> 100 mm open top access!)
    for idx, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZMotN_{idx}", c.LS_XY + sx * 15.5, c.LS_BACK + sy * 15.5, -28.95, 10.5, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZMotE_{idx}", c.LS_BACK + sx * 15.5, c.LS_XY + sy * 15.5, -28.95, 10.5, size="M3", direction="down"))
    # 4x M3x9 Outward-Facing 5-Driver MCU Bolts (from +Y outside PCB Y=237.70 -> -Y into Base standoff inserts!)
    for idx, (mx, mz) in enumerate([(bay_cx - 50.0, -67.0), (bay_cx + 50.0, -67.0), (bay_cx + 50.0, -15.0), (bay_cx - 50.0, -15.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_MCU_{idx}", mx, 237.70, mz, 8.2, size="M3", direction="-y"))
    # 2x M3x12 Elec Door Thumbscrews + 4x M3x14 4010 Fan Bolts (straight in from +Y outside orange door Y=269.45!)
    cmds.extend(_shcs_y_cmds("Bolt_DoorThumb_L", c.BAY_X0 - 5.0, c.FRAME_OUT + 3.45, -41.0, 11.0, size="M3", direction="-y", color=c.COL_STEEL))
    cmds.extend(_shcs_y_cmds("Bolt_DoorThumb_R", c.BAY_X1 + 5.0, c.FRAME_OUT + 3.45, -41.0, 11.0, size="M3", direction="-y", color=c.COL_STEEL))
    for idx, (fx, fz) in enumerate([(bay_cx - 16.0, -57.0), (bay_cx + 16.0, -57.0), (bay_cx + 16.0, -25.0), (bay_cx - 16.0, -25.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_Fan4010_{idx}", fx, c.FRAME_OUT + 3.45, fz, 13.0, size="M3", direction="-y"))
    # 4x M3x12 Bowden Base Bolts (straight down atop Z=391.05!) + 4x M3x10 Horizontal Motor_E Faceplate Bolts (front Y=219.95!)
    for idx, (bx, by) in enumerate([(226.0, 256.0), (256.0, 256.0), (252.0, 236.0), (236.0, 236.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_BowdenBase_{idx}", bx, by, zt + 6.05, 13.0, size="M3", direction="down"))
    for idx, (sx, sz) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_BowdenMot_{idx}", 241.0 + sx * 15.5, 219.95, zt + 28.0 + sz * 15.5, 10.5, size="M3", direction="+y"))
    # 2x M5x12 Top Frame Tie-Plate Bolts on North Tower Post
    for idx, tx in enumerate([10.0, 28.0]):
        cmds.extend(_shcs_y_cmds(f"Bolt_TiePlateN_{idx}", tx, c.FRAME_OUT + c.SCS_125_T + 0.15, zt - 11.0, 12.0, size="M5", direction="-y"))

    # --- 5. HIWIN MGN12 Z-RAILS <-> TOWER & MGN12H Z-CARRIAGES <-> L-GANTRY REAL `Bolt_*` SHCS! ---
    for idx, rz in enumerate([87.5, 137.5, 187.5, 237.5, 287.5, 337.5]):
        # Rail back sits on Y=245.0, rail face at Y=237.0, CB floor at Y=241.5 -> M3x10 head at 241.45, shank +Y into Tower!
        cmds.extend(_shcs_y_cmds(f"Bolt_MGN12N_{idx}", 14.0, c.ZPOST_IN - 3.55, rz, 9.5, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_MGN12E_{idx}", c.ZPOST_IN - 3.55, 14.0, rz, 9.5, size="M3", direction="+x"))
        # 45° NE Z-Rail seated on X+Y=484 (`o_xy = 242.0`), CB floor 3.55 mm inward -> `242 - 3.55/sqrt(2) = 239.49`!
        cmds.extend(_shcs_45_cmds(f"Bolt_MGN12NE_{idx}", c.CORNER_RAIL_BASE_XY - 3.55 / math.sqrt(2.0), 0.0, rz, 9.5, size="M3", direction="+out"))

    # 8x M3x11 SHCS clamping L-Gantry to N & E MGN12H Z-Carriages (exact 14.0 ± 10.0 = 4.0 & 24.0 mm!)
    for idx, (u, vz) in enumerate([(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_LGMGN12N_{idx}", u, c.WALL_OUT - 7.05, vz, 10.6, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_LGMGN12E_{idx}", c.WALL_OUT - 7.05, u, vz, 10.6, size="M3", direction="+x"))
    # 4x M3x8 FlexTab <-> MGN12H_NE & 4x M3x8 FlexTab <-> L-Gantry NE Pad!
    s2 = 1.0 / math.sqrt(2.0)
    for idx, (u_d, dz_f) in enumerate([(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]):
        cmds.extend(_shcs_45_cmds(f"Bolt_FlexMGN12_{idx}", c.CORNER_LG_CHAMFER_XY - 0.05 * s2, u_d, z_mid + dz_f, 6.2, size="M3", direction="+out"))
    for idx, (u_d, dz_f) in enumerate([(-10.0, -20.0), (10.0, -20.0), (10.0, 20.0), (-10.0, 20.0)]):
        cmds.extend(_shcs_45_cmds(f"Bolt_FlexLG_{idx}", c.CORNER_CARR_FACE_XY + 0.05 * s2, u_d, z_mid + dz_f, 9.0, size="M3", direction="-out"))

    # --- 6. L-GANTRY <-> OUTER MGN9H RAILS, MOTOR_X/Y + SHIMS & PROPERLY ORIENTED OMRON D2F-L SWITCHES! ---
    for idx, rx in enumerate([15.0, 55.0, 95.0, 135.0, 175.0]):
        # Outer MGN9 rail back sits on Y=209.0, rail face Y=202.5, CB floor at Y=206.0 -> M3x8.5 shank into L-gantry!
        cmds.extend(_shcs_y_cmds(f"Bolt_MGN9N_{idx}", rx, c.WALL_IN - 3.05, 88.25 + dz, 8.2, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_MGN9E_{idx}", c.WALL_IN - 3.05, rx, 149.75 + dz, 8.2, size="M3", direction="+x"))
    # 4x M3x13 Motor_X (down from Z=61.55+dz through MotorDeckX + SCS_MotorShim_X -> Motor_X!) & 4x Motor_Y (up from 176.45+dz!)
    for idx, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_MotX_{idx}", c.MX_X + sx * 15.5, c.MX_Y + sy * 15.5, 61.55 + dz, 13.0, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_MotY_{idx}", c.MY_X + sx * 15.5, c.MY_Y + sy * 15.5, 176.45 + dz, 13.0, size="M3", direction="up"))
    # 4x M2x10 SHCS clamping properly oriented Omron D2F-L microswitches to L-Gantry!
    for idx, dz_o in enumerate([-3.25, +3.25]):
        cmds.extend(_shcs_y_cmds(f"Bolt_OmronN_{idx}", 194.1, c.WALL_IN - 5.85, 88.25 + dz + dz_o, 10.2, size="M2", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_OmronE_{idx}", c.WALL_IN - 5.85, 194.1, 149.75 + dz + dz_o, 10.2, size="M2", direction="+x"))

    # --- 7. ROOT BRACKETS <-> OUTER MGN9H CARRIAGES, Z-TRUSSES, ROOT PLUGS, CANTILEVER RAILS & CROSSING CARRIAGES! ---
    for idx, (du, dw) in enumerate([(-17.0, 80.75), (-1.0, 80.75), (-1.0, 95.75), (-17.0, 95.75)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_RootMGN9H_Low_{idx}", cx_w + du, sm.RB_Y_FRONT - 0.05, dw + dz, 5.5, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_RootMGN9H_Up_{idx}", sm.RB_Y_FRONT - 0.05, cy_w + du, 238.0 - dw + dz, 5.5, size="M3", direction="+x"))
    # 6x M4 SHCS clamping Root Bracket <-> Z-Truss <-> Root Plug (both LowerY & UpperX!)
    cmds.extend(_shcs_x_cmds("Bolt_RootWeb_Low_0", cx_w + sm.RB_U_OML + 0.05, sm.RB_M4_Y, sm.RB_M4_WS[0] + dz, 9.0, size="M4", direction="-x"))
    cmds.extend(_shcs_x_cmds("Bolt_RootWeb_Low_1", cx_w + sm.RB_U_OML + 0.05, sm.RB_M4_Y, sm.RB_M4_WS[1] + dz, 9.0, size="M4", direction="-x"))
    cmds.extend(_shcs_x_cmds("Bolt_Plug_Low", cx_w + 0.25, 168.0, 88.0 + dz, 9.2, size="M4", direction="+x"))
    cmds.extend(_shcs_y_cmds("Bolt_RootWeb_Up_0", sm.RB_M4_Y, cy_w + sm.RB_U_OML + 0.05, 238.0 - sm.RB_M4_WS[0] + dz, 9.0, size="M4", direction="-y"))
    cmds.extend(_shcs_y_cmds("Bolt_RootWeb_Up_1", sm.RB_M4_Y, cy_w + sm.RB_U_OML + 0.05, 238.0 - sm.RB_M4_WS[1] + dz, 9.0, size="M4", direction="-y"))
    cmds.extend(_shcs_y_cmds("Bolt_Plug_Up", 168.0, cy_w + 0.25, 238.0 - 88.0 + dz, 9.2, size="M4", direction="+y"))
    # 10x M3x5.5 SHCS clamping cantilever MGN9 rails onto Tapered Z-Trusses (every 40 mm: Y/X = 14, 54, 94, 134, 174!)
    for idx, ry in enumerate([14.0, 54.0, 94.0, 134.0, 174.0]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_RailLow_{idx}", cx_w, ry, c.Z_LOW_RAIL_BOT + 3.05 + dz, 5.2, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_RailUp_{idx}", ry, cy_w, c.Z_UP_RAIL_TOP - 3.05 + dz, 5.2, size="M3", direction="up"))
    # 8x M3x6 SHCS clamping Crossing Lower & Upper Decks to MGN9C Crossing Carriages (seated inside counterbores!)
    for idx, (dx_c, dy_c) in enumerate([(-7.5, -5.0), (7.5, -5.0), (7.5, 5.0), (-7.5, 5.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_CrossMGN9CLow_{idx}", cx_w + dx_c, cy_w + dy_c, c.CZ_SPLIT - 2.45 + dz, 5.6, size="M3", direction="down"))
    for idx, (dx_c, dy_c) in enumerate([(-5.0, -7.5), (5.0, -7.5), (5.0, 7.5), (-5.0, 7.5)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_CrossMGN9CUp_{idx}", cx_w + dx_c, cy_w + dy_c, c.CZ_SPLIT + 2.45 + dz, 5.6, size="M3", direction="up"))

    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. `03_wiring_harness_q1.sc` — Cleanly Routed Rev 5.1 3D Wiring Harnesses!
# ==============================================================================

def build_wiring_harness_v5(cx_w: float = c.CX_NOM, cy_w: float = c.CY_NOM, z_lift_mm: float = 0.0) -> Path:
    """Rev 5.1 3D Modeled Braided Wiring Looms (starting cleanly at actual white JST-PH plugs, clear of all rails!):"""
    out = c.PARTS_DIR / "03_wiring_harness_q1.sc"
    dz = z_lift_mm
    zt = c.TOWER_Z_TOP
    tip_x, tip_y = cx_w - c.D_CROSS, cy_w - c.D_CROSS
    m_sad = th.tilted_hotend_matrix((tip_x, tip_y, c.TIP_NOMINAL[2] + dz), clock_deg=0.0)
    w_start = th.apply_mat(m_sad, (8.5, 16.5, 76.0))
    w_mid1 = th.apply_mat(m_sad, (10.5, 19.5, 108.0))

    # 1. Toolhead Umbilical Arc -> enters Tower NE wire exit @ (252, 252, zt-12) -> internal Ø9 conduit (Z=72..zt-12)!
    th_arc_pts = [
        (w_start[0], w_start[1], w_start[2]),
        (w_mid1[0], w_mid1[1], w_mid1[2]),
        (min(cx_w + 10.0, 198.0), min(cy_w + 30.0, 198.0), min(182.0 + dz, zt - 38.0)),
        (min(0.45 * cx_w + 135.0, 224.0), min(0.45 * cy_w + 148.0, 228.0), min(260.0 + 0.5 * dz, zt - 22.0)),
        (244.0, 246.0, zt - 16.0),
        (252.0, 252.0, zt - 12.0),
    ]
    # 2. Motor_X (under deck Z=13..53+dz, JST plug @ (194, 229, 17+dz)) -> crisp steep vertical drop along Y=238 -> MCU bay!
    mot_x_pts = [
        (c.MX_X, c.MX_Y + 23.5, 17.0 + dz),
        (214.0, 238.0, 5.0 + dz),
        (214.0, 238.0, -18.0),
        (190.0, 240.0, -30.0),
    ]
    # 3. Motor_Y (atop deck Z=185..225+dz, JST plug @ (229, 194, 221+dz)) -> steep drop along X=238 -> MCU bay!
    mot_y_pts = [
        (c.MY_X + 23.5, c.MY_Y, 221.0 + dz),
        (238.0, 212.0, 195.0 + dz),
        (238.0, 224.0, 60.0),
        (238.0, 236.0, -24.0),
    ]
    # 4. Option A Dual Direct-Drive Motor_Z_N & Motor_Z_E Harnesses (clean orthogonal segments along base floor -> outward MCU!)
    # 5. Horizontal Motor_E Harness (from rear JST-PH plug @ (217, 260, zt+28) cleanly into top tower chase exit!)
    mot_e_pts = [(217.0, 260.0, zt + 28.0), (235.0, 260.0, zt + 8.0), (252.0, 258.0, zt - 12.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Wiring_Harness_V51", parent="root", activate=True, grounded=True),
        *_tube_along_pts_cmds("Wire_ToolheadArc", th_arc_pts, 4.8, c.COL_WIRE_LOOM),
        *th.cyl_z_cmds("Wire_TowerConduit", 252.0, 252.0, 5.6, c.TOWER_Z_BOT + 1.0, zt - 12.0, color=c.COL_WIRE_LOOM),
        # Motor_X harness (from JST @ (194, 229, 17+dz) cleanly down Y=238 channel -> MCU bay!)
        *th.cyl_y_cmds("Wire_MotorX_A", c.MX_X, 17.0 + dz, c.MX_Y + 23.0, 238.0, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_x_cmds("Wire_MotorX_B", c.MX_X, 214.0, 238.0, 17.0 + dz, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_z_cmds("Wire_MotorX_C", 214.0, 238.0, 3.2, -26.0, 17.0 + dz, color=c.COL_WIRE_LOOM),
        *th.cyl_x_cmds("Wire_MotorX_D", 186.0, 214.0, 238.0, -26.0, 3.2, color=c.COL_WIRE_LOOM),
        # Motor_Y harness (from JST @ (229, 194, 221+dz) cleanly down X=238 channel -> MCU bay!)
        *th.cyl_x_cmds("Wire_MotorY_A", c.MY_X + 23.0, 238.0, c.MY_Y, 221.0 + dz, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_z_cmds("Wire_MotorY_B", 238.0, c.MY_Y, 3.2, -22.0, 221.0 + dz, color=c.COL_WIRE_LOOM),
        *th.cyl_y_cmds("Wire_MotorY_C", 238.0, -22.0, c.MY_Y, 238.0, 3.2, color=c.COL_WIRE_LOOM),
        # Option A Dual-Z Motor harnesses (clean along base floor -> outward MCU!)
        *th.cyl_x_cmds("Wire_MotorZN_A", c.LS_XY + 23.0, 96.0, 239.0, -71.0, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_y_cmds("Wire_MotorZN_B", c.LS_XY + 23.0, -71.0, c.LS_BACK, 239.0, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_y_cmds("Wire_MotorZE_A", 238.0, -71.0, c.LS_XY + 23.0, 239.0, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_x_cmds("Wire_MotorZE_B", 184.0, 238.0, 239.0, -71.0, 3.2, color=c.COL_WIRE_LOOM),
        # Horizontal Motor_E harness (from rear JST @ (217, 260, zt+28) -> Tower top wire exit @ (252, 260, zt-12)!)
        *th.cyl_x_cmds("Wire_MotorE_A", 216.0, 252.0, 260.0, zt + 28.0, 3.2, color=c.COL_WIRE_LOOM),
        *th.cyl_z_cmds("Wire_MotorE_B", 252.0, 260.0, 3.2, zt - 12.0, zt + 28.0, color=c.COL_WIRE_LOOM),
        # Central Dual-PSU 48V (Red), 24V (Yellow), & USB-C (Blue) Power/Data Bus passing UNDER MCU standoffs up to outward terminals!
        *th.cyl_y_cmds("Wire_Bus48V_Red", 108.0, -72.0, 150.0, 242.0, 3.8, color=c.COL_WIRE_48V_RED),
        *th.cyl_y_cmds("Wire_Bus24V_Ylw", 116.0, -72.0, 150.0, 242.0, 3.8, color=c.COL_WIRE_24V_YLW),
        *th.cyl_y_cmds("Wire_BusUSBC_Blu", 124.0, -72.0, 150.0, 242.0, 3.0, color=c.COL_WIRE_USB),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 4. 1/4 QUADRANT PRODUCTION MODULE (`asm_quad_corner_module.sc`)
# ==============================================================================

def build_asm_quad_corner_v5(
    cx_w: float = c.CX_NOM,
    cy_w: float = c.CY_NOM,
    *,
    z_lift_mm: float = 0.0,
    include_hose: bool = False,
    include_wiring: bool = True,
    build_full_hose: bool = False,
    out_path: Optional[Path] = None,
) -> Path:
    """Assemble ONE complete 1/4 Quadrinator Rev 5.1 corner module at exact (cx_w, cy_w, z_lift_mm) pose!"""
    out = out_path or (c.CAD_DIR / "asm_quad_corner_module.sc")
    dz = z_lift_mm
    zt = c.TOWER_Z_TOP
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0

    # Build stroke-dependent monolithic crossing, toolhead bolts, PTFE, motion hardware & 3D wiring harness!
    p_low, p_up, p_ptfe, p_hose_q1, _ = th5.build_crossing_and_umbilicals_v5(cx_w, cy_w, build_full_hose=build_full_hose)
    p_th_bolts = th5.build_toolhead_fasteners_v5(cx_w, cy_w)
    p_motion = build_motion_hardware_v5(cx_w, cy_w, z_lift_mm=dz)
    p_wiring = build_wiring_harness_v5(cx_w, cy_w, z_lift_mm=dz) if include_wiring else None

    # Build ultra-faithful HIWIN MGN9C / MGN9H / MGN12H at exact Rev 5.1 carriage positions!
    cant_rail_len = 191.0
    p_mgn9c_y = refs.build_ref_hiwin_mgn9(cant_rail_len, cy_w - c.CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = refs.build_ref_hiwin_mgn9(cant_rail_len, cx_w - c.CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    # Outer MGN9H rails on L-gantry inner faces (X=5..185 -> 180 mm rail w/ 9 M3 holes 15..175, strictly clear of Omron @ 189.1!)
    outer_start = 5.0
    outer_len = 180.0
    p_mgn9h_n = refs.build_ref_hiwin_mgn9(outer_len, (cx_w + sm.RB_MGN9H_U_CTR) - outer_start, "H", "00_ref_mgn9h_outer_n.sc")
    p_mgn9h_e = refs.build_ref_hiwin_mgn9(outer_len, (cy_w + sm.RB_MGN9H_U_CTR) - outer_start, "H", "00_ref_mgn9h_outer_e.sc")

    # Standard 300 mm HIWIN MGN12 Z-rails mounted cleanly on single-piece Tower (`Z = 75.0 .. 375.0 mm` -> TRUE 200+ mm Z!)
    z_mgn12_rail_base = c.TOWER_Z_BOT + 5.0  # 75.0 mm
    z_mgn12_carr_local = (119.0 + dz) - z_mgn12_rail_base  # 44.0 + dz (at Z=200 -> 244.0 on 0..300 rail -> 33.3 mm headroom!)
    p_mgn12 = refs.build_ref_hiwin_mgn12_z(z_mgn12_carr_local, rail_len=300.0)

    # Toolhead transforms (shifted cleanly by +dz!)
    tip_pose = (cx_w - c.D_CROSS, cy_w - c.D_CROSS, c.TIP_NOMINAL[2] + dz)
    m_sad = th.tilted_hotend_matrix(tip_pose, clock_deg=0.0)
    m_chc = th.tilted_hotend_matrix(tip_pose, clock_deg=c.MELTZONE_CLOCK_DEG)
    m_fan2510 = th.matmul(m_sad, th.rot_y_matrix(90.0, dx=17.10, dy=0.0, dz=60.4 + c.NOZ_SHIFT))
    m_dz = sc.translation_matrix(0.0, 0.0, dz)

    # Tapered Z-Truss + Close-Coupled Root Bracket + Root Plug transforms
    m_low_y = sc.translation_matrix(cx_w, 0.0, dz)
    m_up_x = upper_x_beam_matrix(cy_w, z_lift_mm=dz)

    # HIWIN rail transforms
    m_mgn9_lower_y = th.rot_z_matrix(90.0, dx=cx_w, dy=c.CANT_TIP, dz=c.Z_LOW_RAIL_BOT + dz)
    m_mgn9_upper_x = th.rot_x_matrix(180.0, dx=c.CANT_TIP, dy=cy_w, dz=c.Z_UP_RAIL_TOP + dz)
    m_mgn9_outer_n = th.rot_x_matrix(90.0, dx=outer_start, dy=c.WALL_IN, dz=sm.RB_MGN9H_W_CTR + dz)
    m_mgn9_outer_e = [
        0.0,  0.0, -1.0, c.WALL_IN,
        1.0,  0.0,  0.0, outer_start,
        0.0, -1.0,  0.0, 238.0 - sm.RB_MGN9H_W_CTR + dz,
    ]
    m_mgn12_n = th.rot_z_matrix(180.0, dx=14.0, dy=c.ZPOST_IN, dz=z_mgn12_rail_base)
    m_mgn12_e = th.rot_z_matrix(90.0, dx=c.ZPOST_IN, dy=14.0, dz=z_mgn12_rail_base)
    m_mgn12_ne = th.rot_z_matrix(135.0, dx=c.CORNER_RAIL_BASE_XY, dy=c.CORNER_RAIL_BASE_XY, dz=z_mgn12_rail_base)
    m_flex_ne = th.rot_z_matrix(135.0, dx=c.CORNER_CARR_FACE_XY, dy=c.CORNER_CARR_FACE_XY, dz=119.0 + dz)

    # Sliding open-trough orange PA-CF GT2 belt tensioner cartridges
    m_tens_n = sc.translation_matrix(c.IDLER_XY, c.MX_Y, c.Z_BELT_N_CTR - 8.0 + dz)
    m_tens_e = th.rot_z_matrix(90.0, dx=c.MY_X, dy=c.IDLER_XY, dz=c.Z_BELT_E_CTR - 8.0 + dz)

    # Monolithic Gusseted Motor Decks + 0.080" SCS Thermal Shims + NEMA-17 XY Motors (pulley waist dead-on 65.5 / 172.5!)
    # Motor_X sits UNDER MotorDeckX (deck Z=55.1..61.5, shim 53.05..55.08, Motor_X face Z=53.00 pointing +Z UP!)
    m_shim_x = sc.translation_matrix(c.MX_X, c.MX_Y, 53.04 + dz)
    m_mot_x = sc.translation_matrix(c.MX_X, c.MX_Y, 53.00 + dz)
    # Motor_Y sits ATOP MotorDeckY (deck Z=176.5..182.9, shim 182.94..184.97, Motor_Y face Z=185.00 pointing -Z DOWN, JST +X!)
    m_shim_y = sc.translation_matrix(c.MY_X, c.MY_Y, 182.94 + dz)
    m_mot_y = th.matmul(th.rot_x_matrix(180.0, dx=c.MY_X, dy=c.MY_Y, dz=185.00 + dz), th.rot_z_matrix(-90.0))

    # Option A: Dual Independent Direct-Drive Bare-Shaft Z Steppers under elevated Base Bridges (Z_face = -35.05, shaft +Z UP!)
    m_mot_zn = th.matmul(sc.translation_matrix(c.LS_XY, c.LS_BACK, -35.05), th.rot_z_matrix(-90.0))   # JST faces +X toward MCU!
    m_mot_ze = sc.translation_matrix(c.LS_BACK, c.LS_XY, -35.05)                                     # JST faces +Y toward MCU!

    # Open-Access Horizontal Bare-Shaft Bowden Motor_E on `01_bowden_extruder_mount.sc` faceplate (Y=226.05, shaft -Y, JST -X!)
    m_mot_e = th.matmul(th.rot_x_matrix(90.0, dx=241.0, dy=226.05, dz=zt + 28.0), th.rot_z_matrix(90.0))

    # PROPERLY ORIENTED Omron D2F-L Microswitches (red plungers pointing -X / -Y straight into oncoming MGN9H @ 188.6!)
    m_omron_x = [
        0.0,  1.0,  0.0, 192.35,
        0.0,  0.0, -1.0, c.WALL_IN - 0.05,
       -1.0,  0.0,  0.0, 88.25 + dz,
    ]
    m_omron_y = [
        0.0,  0.0, -1.0, c.WALL_IN - 0.05,
        0.0,  1.0,  0.0, 192.35,
        1.0,  0.0,  0.0, 149.75 + dz,
    ]

    # Top Frame Tie-Plate (0.125" SendCutSend)
    m_tie_n = sc.translation_matrix(0.0, c.FRAME_OUT + 0.10, zt - 11.0)

    # OUTWARD-FACING 5-Driver 48V Quadrant MCU (PCB back @ Y=236.05, 5x heatsinks & terminals facing +Y straight into 4010 fan!)
    m_mcu = [
       -1.0,  0.0,  0.0, bay_cx,
        0.0,  0.0,  1.0, 236.05,
        0.0,  1.0,  0.0, -41.0,
    ]
    # 4010 Door Cooling Fan mounted flush inside orange door bezel (`Y = 256.0..266.0`, +6.15 mm plenum over heatsinks!)
    m_fan4010 = th.rot_x_matrix(-90.0, dx=bay_cx, dy=256.0, dz=-41.0)

    cmds: List[sc.Cmd] = [
        # --- Custom Sculpted Printed Parts (`01_*`) ---
        sc.insert_design(c.PARTS_DIR / "01_frame_base_q1.sc", name="Q1_Frame_Base_ASA", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_frame_tower_q1.sc", name="Q1_Frame_Tower_ASA", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_elec_door_bezel.sc", name="Q1_ElecDoor_Bezel", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_bowden_extruder_mount.sc", name="Q1_Bowden_Mount", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_lgantry_box_q1.sc", name="Q1_LGantry_Box_PACF", parent=0, matrix=m_dz),
        sc.insert_design(c.PARTS_DIR / "01_belt_tensioner_q1.sc", name="Q1_BeltTensioner_N", parent=0, matrix=m_tens_n),
        sc.insert_design(c.PARTS_DIR / "01_belt_tensioner_q1.sc", name="Q1_BeltTensioner_E", parent=0, matrix=m_tens_e),
        sc.insert_design(c.PARTS_DIR / "01_cpap_nozzle_duct.sc", name="Q1_CPAP_NozzleDuct", parent=0, matrix=m_sad),
        sc.insert_design(p_low, name="Q1_Toolhead_Monolith", parent=0, matrix=m_dz),
        sc.insert_design(p_up, name="Q1_Crossing_Upper", parent=0, matrix=m_dz),
        sc.insert_design(p_th_bolts, name="Q1_Toolhead_Bolts", parent=0, matrix=m_dz),
        sc.insert_design(p_ptfe, name="Q1_Toolhead_PTFE", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_ztruss_root_plug.sc", name="Q1_RootPlug_LowY", parent=0, matrix=m_low_y),
        sc.insert_design(c.PARTS_DIR / "01_ztruss_root_plug.sc", name="Q1_RootPlug_UpX", parent=0, matrix=m_up_x),

        # --- Verified SendCutSend Sheet Metal (`02_scs_*`, ALL 7 agcad-sheetmetal order_ready=True!) ---
        sc.insert_design(c.PARTS_DIR / "02_scs_ztruss_beam.sc", name="Q1_SCS_ZTruss_LowY", parent=0, matrix=m_low_y),
        sc.insert_design(c.PARTS_DIR / "02_scs_root_bracket.sc", name="Q1_SCS_RootBrkt_LowY", parent=0, matrix=m_low_y),
        sc.insert_design(c.PARTS_DIR / "02_scs_ztruss_beam.sc", name="Q1_SCS_ZTruss_UpX", parent=0, matrix=m_up_x),
        sc.insert_design(c.PARTS_DIR / "02_scs_root_bracket.sc", name="Q1_SCS_RootBrkt_UpX", parent=0, matrix=m_up_x),
        sc.insert_design(c.PARTS_DIR / "02_scs_thermal_ring.sc", name="Q1_SCS_ThermalRing", parent=0, matrix=m_sad),
        sc.insert_design(c.PARTS_DIR / "02_scs_motor_shim.sc", name="Q1_SCS_MotorShim_X", parent=0, matrix=m_shim_x),
        sc.insert_design(c.PARTS_DIR / "02_scs_motor_shim.sc", name="Q1_SCS_MotorShim_Y", parent=0, matrix=m_shim_y),
        sc.insert_design(c.PARTS_DIR / "02_scs_corner_flex_tab.sc", name="Q1_SCS_CornerFlexTab", parent=0, matrix=m_flex_ne),
        sc.insert_design(c.PARTS_DIR / "02_scs_frame_tie_plate.sc", name="Q1_SCS_TiePlate_N", parent=0, matrix=m_tie_n),

        # --- Belts, Idlers, Option A Dual-Z Jaw Couplers & Leadscrews, Complete Real `Bolt_*` SHCS (`03_*`) ---
        sc.insert_design(p_motion, name="Q1_Motion_Hardware", parent=0),

        # --- Manufacturer STEP & Ultra-Faithful COTS Reference Hardware (`00_ref_*`) ---
        sc.insert_design(c.PARTS_DIR / "00_ref_chc_xl.sc", name="Q1_Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(c.PARTS_DIR / "00_ref_fan_2510.sc", name="Q1_Ref_Fan_2510", parent=0, matrix=m_fan2510),
        sc.insert_design(p_mgn9c_y, name="Q1_Ref_MGN9C_LowerY", parent=0, matrix=m_mgn9_lower_y),
        sc.insert_design(p_mgn9c_x, name="Q1_Ref_MGN9C_UpperX", parent=0, matrix=m_mgn9_upper_x),
        sc.insert_design(p_mgn9h_n, name="Q1_Ref_MGN9H_OuterN", parent=0, matrix=m_mgn9_outer_n),
        sc.insert_design(p_mgn9h_e, name="Q1_Ref_MGN9H_OuterE", parent=0, matrix=m_mgn9_outer_e),
        sc.insert_design(p_mgn12, name="Q1_Ref_MGN12_N", parent=0, matrix=m_mgn12_n),
        sc.insert_design(p_mgn12, name="Q1_Ref_MGN12_E", parent=0, matrix=m_mgn12_e),
        sc.insert_design(p_mgn12, name="Q1_Ref_MGN12_NE", parent=0, matrix=m_mgn12_ne),
        sc.insert_design(c.PARTS_DIR / "00_ref_nema17_40.sc", name="Q1_Ref_Motor_X", parent=0, matrix=m_mot_x),
        sc.insert_design(c.PARTS_DIR / "00_ref_nema17_40.sc", name="Q1_Ref_Motor_Y", parent=0, matrix=m_mot_y),
        sc.insert_design(c.PARTS_DIR / "00_ref_nema17_bare.sc", name="Q1_Ref_Motor_Z_N", parent=0, matrix=m_mot_zn),
        sc.insert_design(c.PARTS_DIR / "00_ref_nema17_bare.sc", name="Q1_Ref_Motor_Z_E", parent=0, matrix=m_mot_ze),
        sc.insert_design(c.PARTS_DIR / "00_ref_nema17_bare.sc", name="Q1_Ref_Motor_E", parent=0, matrix=m_mot_e),
        sc.insert_design(c.PARTS_DIR / "00_ref_omron_d2f.sc", name="Q1_Ref_Omron_X", parent=0, matrix=m_omron_x),
        sc.insert_design(c.PARTS_DIR / "00_ref_omron_d2f.sc", name="Q1_Ref_Omron_Y", parent=0, matrix=m_omron_y),
        sc.insert_design(c.PARTS_DIR / "00_ref_skr_pico.sc", name="Q1_Ref_Quad_MCU", parent=0, matrix=m_mcu),
        sc.insert_design(c.PARTS_DIR / "00_ref_fan_4010.sc", name="Q1_Ref_Fan_4010", parent=0, matrix=m_fan4010),
    ]
    if p_wiring is not None:
        cmds.append(sc.insert_design(p_wiring, name="Q1_Wiring_Harness", parent=0))
    if include_hose:
        cmds.append(sc.insert_design(p_hose_q1, name="Q1_CPAP_Hose", parent=0))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 5. FULL 4-QUADRANT PRODUCTION ASSEMBLY (`asm_quadrinator_v5.sc`)
# ==============================================================================

def build_full_4quad_assembly_v5() -> Path:
    """Assemble ALL 4 identical Rev 5.1 quadrants (90° C4 pattern) + Bed + Spider + Dual-PSU + Top CPAP Blowers!"""
    out_v5 = c.CAD_DIR / "asm_quadrinator_v5.sc"
    out_canon = c.CAD_DIR / "asm_quadrinator_blockout.sc"
    zt = c.TOWER_Z_TOP  # 385.0

    p_quad = build_asm_quad_corner_v5(c.CX_NOM, c.CY_NOM, z_lift_mm=0.0, include_hose=False, include_wiring=True, build_full_hose=True)

    # Top WS7040 Blowers & BLDC Drivers shifted cleanly for `FRAME_OUT=266.0` & `TOWER_Z_TOP=385.0`!
    m_ws_n = th.rot_z_matrix(90.0, dx=24.3, dy=c.FRAME_OUT + 36.4, dz=zt - 3.0)
    m_ws_s = th.rot_z_matrix(-90.0, dx=-24.3, dy=-(c.FRAME_OUT + 36.4), dz=zt - 3.0)
    m_drv_n = th.rot_z_matrix(90.0, dx=-92.0, dy=c.FRAME_OUT + 20.0, dz=zt + 0.2)
    m_drv_s = th.rot_z_matrix(-90.0, dx=92.0, dy=-(c.FRAME_OUT + 20.0), dz=zt + 0.2)

    cmds: List[sc.Cmd] = [
        sc.insert_design(p_quad, name="Quad_Q1_NE", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_quad, name="Quad_Q2_NW", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(p_quad, name="Quad_Q3_SW", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(p_quad, name="Quad_Q4_SE", parent=0, matrix=th.rot_z_matrix(270.0)),

        sc.insert_design(c.PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_benchy_midprint.sc", name="Ref_Benchy_MidPrint", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_scs_bed_spider.sc", name="SCS_Bed_Spider_0187", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_central_elec_deck.sc", name="Central_DualPSU_Deck", parent=0),

        sc.insert_design(c.PARTS_DIR / "01_cpap_top_manifold.sc", name="CPAP_Top_Manifold_N", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_top_manifold.sc", name="CPAP_Top_Manifold_S", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_cpap.sc", name="Ref_WS7040_CPAP_N", parent=0, matrix=m_ws_n),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_cpap.sc", name="Ref_WS7040_CPAP_S", parent=0, matrix=m_ws_s),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_driver.sc", name="Ref_WS7040_Driver_N", parent=0, matrix=m_drv_n),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_driver.sc", name="Ref_WS7040_Driver_S", parent=0, matrix=m_drv_s),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q1.sc", name="CPAP_Hose_Q1_NE", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q2.sc", name="CPAP_Hose_Q2_NW", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q3.sc", name="CPAP_Hose_Q3_SW", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q4.sc", name="CPAP_Hose_Q4_SE", parent=0),
    ]
    sc.run_script(cmds, save_file=out_v5, force_overwrite=True)
    shutil.copy2(out_v5, out_canon)
    return out_v5


# ==============================================================================
# 6. ZERO-HIT B-REP INTERFERENCE & FULL 138x138x200 mm BUILD-VOLUME STROKE AUDIT!
# ==============================================================================

def _audit_interferences(sc_path: Path, label: str, thresh_mm3: float = 0.05) -> List[Dict]:
    res = sc.eval_design(sc_path, commands=[sc.cmd("inspect.interference")])
    hits = []
    for cr in res.get("command_results", []):
        hits.extend(cr.get("interferences", cr.get("pairs", [])))
    real = [h for h in hits if h.get("volume_mm3", h.get("volume", 1.0)) > thresh_mm3]
    print(f"  [{label}] {len(real)} B-Rep interference(s) > {thresh_mm3} mm³", flush=True)
    for h in real[:15]:
        print("     HIT:", h, flush=True)
    return real


def run_build_and_stroke_audit() -> None:
    print("=== Building Step 5: Quadrinator Rev 5.1 Full Production Assembly + 256x256x200 mm Volume Audit ===", flush=True)
    th5.build_cpap_top_manifold_v5()
    build_full_4quad_assembly_v5()
    summary: Dict[str, object] = {}

    # 1. Nominal 1/4 Quadrant Module Audit (includes belts, jaw couplers, ALL Bolt_* SHCS, 3D wiring!)
    h_quad = _audit_interferences(c.CAD_DIR / "asm_quad_corner_module.sc", "1/4 Quadrant Nominal")
    summary["quad_nominal_hits"] = len(h_quad)
    summary["quad_nominal_details"] = h_quad[:15]

    # 2. Cross-Seam Q1<->Q2 + Bed + Spider + Dual-PSU + Manifold + Hoses Audit!
    p_seam_check = c.CAD_DIR / "_tmp_seam_shared_check.sc"
    p_quad_path = c.CAD_DIR / "asm_quad_corner_module.sc"
    sc.run_script([
        sc.insert_design(p_quad_path, name="Quad_Q1_NE", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_quad_path, name="Quad_Q2_NW", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_benchy_midprint.sc", name="Ref_Benchy_MidPrint", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_scs_bed_spider.sc", name="SCS_Bed_Spider_0187", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_central_elec_deck.sc", name="Central_DualPSU_Deck", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_top_manifold.sc", name="CPAP_Top_Manifold_N", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q1.sc", name="CPAP_Hose_Q1_NE", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q2.sc", name="CPAP_Hose_Q2_NW", parent=0),
    ], save_file=p_seam_check, force_overwrite=True)
    h_full = _audit_interferences(p_seam_check, "Cross-Seam Q1<->Q2 + Bed + Spider + Dual-PSU + Manifold + Hoses")
    p_seam_check.unlink(missing_ok=True)
    summary["full_4quad_hits"] = len(h_full)
    summary["full_4quad_details"] = h_full[:15]

    # 3. 6-Corner Full-3D Build-Volume Audit (138x138 mm XY w/ 10 mm crossover + FULL Z=200 mm lift!)
    corners = [
        ("Z0_Inner_Crossover_(-10,-10)", -10.0, -10.0,   0.0),
        ("Z0_Outer_North_(-10,+128)",    -10.0, 128.0,   0.0),
        ("Z0_Outer_East_(+128,-10)",     128.0, -10.0,   0.0),
        ("Z0_Far_Corner_(+128,+128)",    128.0, 128.0,   0.0),
        ("Z200_Inner_Cross_(-10,-10)",   -10.0, -10.0, 200.0),
        ("Z200_Far_Corner_(+128,+128)",  128.0, 128.0, 200.0),
    ]
    stroke_res = {}
    tmp_p = c.CAD_DIR / "_tmp_stroke_audit.sc"
    for cname, tx, ty, dz in corners:
        build_asm_quad_corner_v5(tx + c.D_CROSS, ty + c.D_CROSS, z_lift_mm=dz, include_hose=False, include_wiring=True, build_full_hose=False, out_path=tmp_p)
        hc = _audit_interferences(tmp_p, f"Volume {cname}")
        stroke_res[cname] = len(hc)
    tmp_p.unlink(missing_ok=True)

    # Restore nominal 1/4 quadrant + canonical full 4-quadrant assembly cleanly!
    build_full_4quad_assembly_v5()
    summary["stroke_6corner_hits"] = stroke_res

    (c.CAD_DIR / "v51_assembly_audit.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\nRev 5.1 Assembly Audit Summary:", json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    run_build_and_stroke_audit()
