"""Quadrinator Rev 5.1 — Full 4-Quadrant Production Assembly, Real `Bolt_*` Fasteners, Option A Dual-Z,
Close-Coupled Open-Trough XY Belts, Outward 5-Driver MCU, 3D Wiring Harnesses & Full-Volume Stroke Audit.

Rev 5.1 Major Upgrades (Closing ALL 14 Live-CAD & Forensic Audit Findings):
  1. Unified Tapered Monolithic `PPA-CF` Toolhead (`01_crossing_lower_pacf.sc`) with integrated converging-slot
     aero-wings + `03_toolhead_bolts_q1.sc` (Rev 6.5: eliminated separate bolted lower duct flange!).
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_cots_refs as refs  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402
import build_v5_toolhead as th5  # noqa: E402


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


def _shcs_x_cmds(name: str, x_seat: float, y: float, z: float, shank_len: float, size: str = "M3", direction: str = "+x", color: List[int] = c.COL_BLACK_BOLT, button_head: bool = False) -> List[sc.Cmd]:
    hd_d, hd_h, sh_d = {"M2": (3.8, 2.0, 1.70), "M3": (5.4, 1.65 if button_head else 3.0, 2.45), "M4": (6.8, 3.8, 3.30), "M5": (9.4 if button_head else 8.4, 2.75 if button_head else 4.8, 4.20)}[size]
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


def _shcs_y_cmds(name: str, x: float, y_seat: float, z: float, shank_len: float, size: str = "M3", direction: str = "+y", color: List[int] = c.COL_BLACK_BOLT, button_head: bool = False) -> List[sc.Cmd]:
    hd_d, hd_h, sh_d = {"M2": (3.8, 2.0, 1.70), "M3": (5.4, 1.65 if button_head else 3.0, 2.45), "M4": (6.8, 3.8, 3.30), "M5": (9.4 if button_head else 8.4, 2.75 if button_head else 4.8, 4.20)}[size]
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
    hd_d, hd_h, sh_d = {"M3": (5.4, 3.0, 2.45), "M4": (6.8, 3.8, 3.30)}[size]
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
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)  # -49.0 (deepened SKR 3 EZ V1.0 bay!)
    zt = c.TOWER_Z_TOP            # 385.0
    zb = c.TOWER_Z_BOT            # 70.0

    # Front belt run sits strictly OUTSIDE MGN9H_FACE=199.0 (`MX_Y=207.5` -> front 200.12..201.50, return 213.50..214.88! C-07!)
    b_front0, b_front1 = 200.12, 201.50
    b_ret0, b_ret1 = 213.50, 214.88
    clamp_y0, clamp_y1 = 201.60, 205.80
    z_pom = 156.5 + dz

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Motion_Hardware_V52", parent="root", activate=True, grounded=True),

        # --- 1. CLOSE-COUPLED OPEN-TROUGH NORTH X-DRIVE (`MX_Y=207.5`, `IDLER_XY=18.0`, FULL 4.0 mm take-up stroke + 6-flat M5 hex nut! CRIT-01!) ---
        *th.cyl_z_cmds("Pin_IdlerX", c.IDLER_XY, c.MX_Y, 5.0, zn - 10.5, zn + 10.5, color=c.COL_STEEL),
        *th.poly_z_cmds(
            "Pin_IdlerX_Nut",
            [(c.IDLER_XY + (8.0 / math.sqrt(3.0)) * math.cos(math.radians(60 * k)),
              c.MX_Y + (8.0 / math.sqrt(3.0)) * math.sin(math.radians(60 * k))) for k in range(6)],
            zn + 7.35, zn + 11.00, radii=0.0, op="join", target="Pin_IdlerX",
        ),
        *th.cyl_z_cmds("Pin_IdlerX_Head", c.IDLER_XY, c.MX_Y, 8.2, zn - 13.0, zn - 9.55, op="join", target="Pin_IdlerX"),
        *th.cyl_z_cmds("Q1_IdlerX_Bear", c.IDLER_XY, c.MX_Y, 12.6, zn - 4.1, zn + 4.1, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerX_FlBot", c.IDLER_XY, c.MX_Y, 15.0, zn - 5.0, zn - 3.9, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_FlTop", c.IDLER_XY, c.MX_Y, 15.0, zn + 3.9, zn + 5.0, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_Bore", c.IDLER_XY, c.MX_Y, 5.1, zn - 6.0, zn + 6.0, op="cut", target="Q1_IdlerX_Bear"),
        # Side-pull ISO 7380 M3x12 button-head @ Y=MX_Y+12.0 (219.5): engages 2.1mm housing + 3.4mm stroke + 5.7mm solid M3 insert!
        *_shcs_x_cmds("Bolt_TensX", 1.7, c.MX_Y + 12.0, zn, 11.2, size="M3", direction="+x", button_head=True),
        # 6 mm GT2 Belt Loop X (Z = 62.5..68.5 + dz, OD=15.0/ID=12.70 wraps cleanly around Ø12.6 idler & Ø12.22 pulley!)
        *th.box_cmds("Belt_X_Loop", c.IDLER_XY, c.MX_X, b_front0, b_front1, zn - 3.0, zn + 3.0, color=c.COL_BELT),
        *th.box_cmds("Belt_X_Ret", c.IDLER_XY, c.MX_X, b_ret0, b_ret1, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_WrapL", c.IDLER_XY, c.MX_Y, 14.8, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_WrapR", c.MX_X, c.MX_Y, 14.8, zn - 3.0, zn + 3.0, op="join", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_CutL", c.IDLER_XY, c.MX_Y, 12.70, zn - 3.5, zn + 3.5, op="cut", target="Belt_X_Loop"),
        *th.cyl_z_cmds("Belt_X_CutR", c.MX_X, c.MX_Y, 12.60, zn - 3.5, zn + 3.5, op="cut", target="Belt_X_Loop"),
        # Straddling GT2 Belt Clamp X behind front belt (`u=-13.2..-5.2`: 1.65 mm of plastic beside each insert, was 0.65; bolts at u=-9.2, Z=zn+-5.2!)
        *th.poly_y_cmds(
            "Q1_BeltClamp_X",
            [(cx_w - 13.2, zn - 9.2), (cx_w - 5.2, zn - 9.2), (cx_w - 5.2, zn + 9.2), (cx_w - 13.2, zn + 9.2)],
            clamp_y0, clamp_y1, radii=1.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_y_cmds("Q1_BeltClamp_X_M3", clamp_y0 - 0.5, clamp_y1 + 0.5, [(cx_w - 9.2, zn - 5.2), (cx_w - 9.2, zn + 5.2)], c.M3_INSERT, target="Q1_BeltClamp_X"),
        *_shcs_y_cmds("Bolt_BeltClampX_0", cx_w - 9.2, sm.RB_Y_FRONT - 0.05, zn - 5.2, 8.6, size="M3", direction="+y"),
        *_shcs_y_cmds("Bolt_BeltClampX_1", cx_w - 9.2, sm.RB_Y_FRONT - 0.05, zn + 5.2, 8.6, size="M3", direction="+y"),

        # --- 2. CLOSE-COUPLED OPEN-TROUGH EAST Y-DRIVE (`MY_X=207.5`, `IDLER_XY=18.0`, FULL 4.0 mm take-up stroke + 6-flat M5 hex nut! CRIT-01!) ---
        *th.cyl_z_cmds("Pin_IdlerY", c.MY_X, c.IDLER_XY, 5.0, ze - 10.5, ze + 10.5, color=c.COL_STEEL),
        *th.poly_z_cmds(
            "Pin_IdlerY_Nut",
            [(c.MY_X + (8.0 / math.sqrt(3.0)) * math.cos(math.radians(60 * k + 30)),
              c.IDLER_XY + (8.0 / math.sqrt(3.0)) * math.sin(math.radians(60 * k + 30))) for k in range(6)],
            ze - 11.00, ze - 7.35, radii=0.0, op="join", target="Pin_IdlerY",
        ),
        *th.cyl_z_cmds("Pin_IdlerY_Head", c.MY_X, c.IDLER_XY, 8.2, ze + 9.55, ze + 13.0, op="join", target="Pin_IdlerY"),
        *th.cyl_z_cmds("Q1_IdlerY_Bear", c.MY_X, c.IDLER_XY, 12.6, ze - 4.1, ze + 4.1, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerY_FlBot", c.MY_X, c.IDLER_XY, 15.0, ze - 5.0, ze - 3.9, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_FlTop", c.MY_X, c.IDLER_XY, 15.0, ze + 3.9, ze + 5.0, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_Bore", c.MY_X, c.IDLER_XY, 5.1, ze - 6.0, ze + 6.0, op="cut", target="Q1_IdlerY_Bear"),
        *_shcs_y_cmds("Bolt_TensY", c.MY_X + 12.0, 1.7, ze, 11.2, size="M3", direction="+y", button_head=True),
        *th.box_cmds("Belt_Y_Loop", b_front0, b_front1, c.IDLER_XY, c.MY_Y, ze - 3.0, ze + 3.0, color=c.COL_BELT),
        *th.box_cmds("Belt_Y_Ret", b_ret0, b_ret1, c.IDLER_XY, c.MY_Y, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_WrapL", c.MY_X, c.IDLER_XY, 14.8, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_WrapR", c.MY_X, c.MY_Y, 14.8, ze - 3.0, ze + 3.0, op="join", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_CutL", c.MY_X, c.IDLER_XY, 12.70, ze - 3.5, ze + 3.5, op="cut", target="Belt_Y_Loop"),
        *th.cyl_z_cmds("Belt_Y_CutR", c.MY_X, c.MY_Y, 12.60, ze - 3.5, ze + 3.5, op="cut", target="Belt_Y_Loop"),
        *th.poly_x_cmds(
            "Q1_BeltClamp_Y",
            [(cy_w - 13.2, ze - 9.2), (cy_w - 5.2, ze - 9.2), (cy_w - 5.2, ze + 9.2), (cy_w - 13.2, ze + 9.2)],
            clamp_y0, clamp_y1, radii=1.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_x_cmds("Q1_BeltClamp_Y_M3", clamp_y0 - 0.5, clamp_y1 + 0.5, [(cy_w - 9.2, ze - 5.2), (cy_w - 9.2, ze + 5.2)], c.M3_INSERT, target="Q1_BeltClamp_Y"),
        *_shcs_x_cmds("Bolt_BeltClampY_0", sm.RB_Y_FRONT - 0.05, cy_w - 9.2, ze - 5.2, 8.6, size="M3", direction="+x"),
        *_shcs_x_cmds("Bolt_BeltClampY_1", sm.RB_Y_FRONT - 0.05, cy_w - 9.2, ze + 5.2, 8.6, size="M3", direction="+x"),

        # --- 3. OPTION A: DUAL DIRECT-DRIVE Z LEADSCREWS + GROUNDED THRUST CAP (`CRIT-03` FIXED!) ---
        # Split Jaw Coupler hubs (-24..-14.6 & -8.4..+1.0) strictly clear of 98A spider (-14.5..-8.5) -> 0.00 mm³ overlap!
        *th.cyl_z_cmds("Q1_JawCoupler_N", c.LS_XY, c.LS_BACK, 19.0, -24.0, -14.6, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_JawCoupler_N_Top", c.LS_XY, c.LS_BACK, 19.0, -8.4, 1.0, op="join", target="Q1_JawCoupler_N"),
        *th.cyl_z_cmds("Q1_JawCoupler_N_BoreBot", c.LS_XY, c.LS_BACK, 5.15, -24.5, -14.0, op="cut", target="Q1_JawCoupler_N"),
        *th.cyl_z_cmds("Q1_JawCoupler_N_BoreTop", c.LS_XY, c.LS_BACK, 8.15, -9.0, 1.5, op="cut", target="Q1_JawCoupler_N"),
        *th.cyl_z_cmds("Q1_JawSpider_N", c.LS_XY, c.LS_BACK, 19.0, -14.5, -8.5, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_JawSpider_N_ID", c.LS_XY, c.LS_BACK, 8.4, -15.0, -8.0, op="cut", target="Q1_JawSpider_N"),
        *th.cyl_z_cmds("Q1_Leadscrew_N", c.LS_XY, c.LS_BACK, 8.0, -8.3, zt - 5.0, color=c.COL_STEEL),
        # 608ZZ captured vertically (Z=8.95..15.95) under bolted Q1_ZThrust_Cap (Z=16.05..20.05) + F8-16M on stationary cap seat (Z=19.10..24.10) + Lock Collar (Z=24.15..31.15)!
        *th.cyl_z_cmds("Q1_ZBear608_N", c.LS_XY, c.LS_BACK, 22.0, 8.95, 15.95, color=c.COL_STEEL),
        *th.cyl_z_cmds("Q1_ZBear608_N_ID", c.LS_XY, c.LS_BACK, 8.15, 8.5, 16.5, op="cut", target="Q1_ZBear608_N"),
        *th.cyl_z_cmds("Q1_ZThrustF8_N", c.LS_XY, c.LS_BACK, 16.0, 19.10, 24.10, color=[212, 174, 72]),
        *th.cyl_z_cmds("Q1_ZThrustF8_N_ID", c.LS_XY, c.LS_BACK, 8.15, 18.6, 24.6, op="cut", target="Q1_ZThrustF8_N"),
        *th.cyl_z_cmds("Q1_ZCollar_N", c.LS_XY, c.LS_BACK, 16.0, 24.15, 32.15, color=c.COL_BLACK_BOLT),
        *th.cyl_z_cmds("Q1_ZCollar_N_ID", c.LS_XY, c.LS_BACK, 8.15, 23.6, 32.6, op="cut", target="Q1_ZCollar_N"),

        *th.cyl_z_cmds("Q1_JawCoupler_E", c.LS_BACK, c.LS_XY, 19.0, -24.0, -14.6, color=c.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_JawCoupler_E_Top", c.LS_BACK, c.LS_XY, 19.0, -8.4, 1.0, op="join", target="Q1_JawCoupler_E"),
        *th.cyl_z_cmds("Q1_JawCoupler_E_BoreBot", c.LS_BACK, c.LS_XY, 5.15, -24.5, -14.0, op="cut", target="Q1_JawCoupler_E"),
        *th.cyl_z_cmds("Q1_JawCoupler_E_BoreTop", c.LS_BACK, c.LS_XY, 8.15, -9.0, 1.5, op="cut", target="Q1_JawCoupler_E"),
        *th.cyl_z_cmds("Q1_JawSpider_E", c.LS_BACK, c.LS_XY, 19.0, -14.5, -8.5, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Q1_JawSpider_E_ID", c.LS_BACK, c.LS_XY, 8.4, -15.0, -8.0, op="cut", target="Q1_JawSpider_E"),
        *th.cyl_z_cmds("Q1_Leadscrew_E", c.LS_BACK, c.LS_XY, 8.0, -8.3, zt - 5.0, color=c.COL_STEEL),
        *th.cyl_z_cmds("Q1_ZBear608_E", c.LS_BACK, c.LS_XY, 22.0, 8.95, 15.95, color=c.COL_STEEL),
        *th.cyl_z_cmds("Q1_ZBear608_E_ID", c.LS_BACK, c.LS_XY, 8.15, 8.5, 16.5, op="cut", target="Q1_ZBear608_E"),
        *th.cyl_z_cmds("Q1_ZThrustF8_E", c.LS_BACK, c.LS_XY, 16.0, 19.10, 24.10, color=[212, 174, 72]),
        *th.cyl_z_cmds("Q1_ZThrustF8_E_ID", c.LS_BACK, c.LS_XY, 8.15, 18.6, 24.6, op="cut", target="Q1_ZThrustF8_E"),
        *th.cyl_z_cmds("Q1_ZCollar_E", c.LS_BACK, c.LS_XY, 16.0, 24.15, 32.15, color=c.COL_BLACK_BOLT),
        *th.cyl_z_cmds("Q1_ZCollar_E_ID", c.LS_BACK, c.LS_XY, 8.15, 23.6, 32.6, op="cut", target="Q1_ZCollar_E"),

        # Exact off-the-shelf 2-flat T8x8 POM nut (Ø22 OD / 16 mm across flats, Ø16.0 mm PCD, 3.5 mm flange + 7.0 mm barrel-UP = 10.5 mm!)
        *th.cyl_z_cmds("Q1_POMNut_N", c.LS_XY, c.LS_BACK, 10.2, z_pom + 0.06, z_pom + 10.5, color=c.COL_ORANGE),
        *th.poly_z_cmds(
            "Q1_POMNut_N_Flange",
            [(c.LS_XY - 11.0, c.LS_BACK - 8.0), (c.LS_XY + 11.0, c.LS_BACK - 8.0),
             (c.LS_XY + 11.0, c.LS_BACK + 8.0), (c.LS_XY - 11.0, c.LS_BACK + 8.0)],
            z_pom + 0.06, z_pom + 3.56, radii=4.2, op="join", target="Q1_POMNut_N",
        ),
        *th.cyl_z_cmds("Q1_POMNut_N_Bore", c.LS_XY, c.LS_BACK, 8.3, z_pom - 0.5, z_pom + 11.0, op="cut", target="Q1_POMNut_N"),
        *th.cyl_z_cmds("Q1_POMNut_E", c.LS_BACK, c.LS_XY, 10.2, z_pom + 0.06, z_pom + 10.5, color=c.COL_ORANGE),
        *th.poly_z_cmds(
            "Q1_POMNut_E_Flange",
            [(c.LS_BACK - 8.0, c.LS_XY - 11.0), (c.LS_BACK + 8.0, c.LS_XY - 11.0),
             (c.LS_BACK + 8.0, c.LS_XY + 11.0), (c.LS_BACK - 8.0, c.LS_XY + 11.0)],
            z_pom + 0.06, z_pom + 3.56, radii=4.2, op="join", target="Q1_POMNut_E",
        ),
        *th.cyl_z_cmds("Q1_POMNut_E_Bore", c.LS_BACK, c.LS_XY, 8.3, z_pom - 0.5, z_pom + 11.0, op="cut", target="Q1_POMNut_E"),
    ]
    r_nut = 8.0 / math.sqrt(2.0)
    nut_n_pts = [(c.LS_XY + sx * r_nut, c.LS_BACK + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    nut_e_pts = [(c.LS_BACK + sx * r_nut, c.LS_XY + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    cmds.extend(th.multi_hole_z_cmds("Q1_POMNut_N_M3", nut_n_pts, c.M3_CLEAR, z_pom - 0.5, z_pom + 4.2, target="Q1_POMNut_N"))
    cmds.extend(th.multi_hole_z_cmds("Q1_POMNut_E_M3", nut_e_pts, c.M3_CLEAR, z_pom - 0.5, z_pom + 4.2, target="Q1_POMNut_E"))
    for idx, (nx, ny) in enumerate(nut_n_pts):
        cmds.extend(c.shcs_z_cmds(f"Bolt_POMBoltN_{idx}", nx, ny, z_pom + 3.60, 10.0, size="M3", direction="down"))
    for idx, (ex, ey) in enumerate(nut_e_pts):
        cmds.extend(c.shcs_z_cmds(f"Bolt_POMBoltE_{idx}", ex, ey, z_pom + 3.60, 10.0, size="M3", direction="down"))

    # --- 4. BASE <-> TOWER, DUAL-Z MOTORS, OUTWARD MCU, DOOR & 4010 FAN, BOWDEN & TIE-PLATE REAL `Bolt_*` SHCS! ---
    # 3x Vertical M5x25 Base <-> Tower Tie Bolts (seated w/ 1.0 mm DIN 125 washer @ Z=54.95 -> +1.05 mm blind insert bore clearance!)
    for idx, (tx, ty) in enumerate([(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_BaseTower_{idx}", tx, ty, 54.95, 25.0, size="M5", direction="up"))
        # M5 washer, 10 mm wide. Needed: the hole above it is 6.2 mm
        cmds.extend(th.cyl_z_cmds(f"Washer_BaseTower_{idx}", tx, ty, 10.0, 54.97, 55.97, color=c.COL_STEEL))
        cmds.extend(th.cyl_z_cmds(f"Washer_BaseTower_{idx}_Bore", tx, ty, 5.3, 54.5, 56.5, op="cut", target=f"Washer_BaseTower_{idx}"))
    # 8x M3x10 Option A Dual Direct-Drive Z Stepper Bolts (monolithic Base Z-motor shelves -> -8 plates & -32 M4 bolts eliminated!)
    for idx, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZMotN_{idx}", c.LS_XY + sx * 15.5, c.LS_BACK + sy * 15.5, -28.95, 10.5, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZMotE_{idx}", c.LS_BACK + sx * 15.5, c.LS_XY + sy * 15.5, -28.95, 10.5, size="M3", direction="down"))
    # 4x M3x16 Direct-Tapped Dual-Z 608ZZ Retainer Cap Bolts (11.7 mm = 3.90xD engagement in ASA, -16 inserts!)
    for idx, dx_cap in enumerate([-15.6, +15.6]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZCapN_{idx}", c.LS_XY + dx_cap, c.LS_BACK, 20.10, 15.8, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_ZCapE_{idx}", c.LS_BACK, c.LS_XY + dx_cap, 20.10, 15.8, size="M3", direction="down"))
    # 4x M3x12 Direct-Tapped BIGTREETECH SKR 3 EZ V1.0 Bolts (10.2 mm = 3.40xD engagement in ASA standoff rails, -16 inserts!)
    for idx, (mx, mz) in enumerate([(bay_cx - 51.0, bay_cz - 38.0), (bay_cx + 51.0, bay_cz - 38.0), (bay_cx + 51.0, bay_cz + 38.0), (bay_cx - 51.0, bay_cz + 38.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_MCU_{idx}", mx, 232.30, mz, 12.0, size="M3", direction="-y"))
    # 2x M3x12 Elec Door Thumbscrews + 4x M3x16 4010 Fan Bolts + M3 DIN 934 Hex Nuts (aligned to fan_x=155.0 over BOTH 48V EZ5160 Pro sinks!)
    fan_x = bay_cx + 22.0
    cmds.extend(_shcs_y_cmds("Bolt_DoorThumb_L", c.BAY_X0 - 5.5, c.FRAME_OUT + 3.45, bay_cz, 7.2, size="M3", direction="-y", color=c.COL_STEEL))
    cmds.extend(_shcs_y_cmds("Bolt_DoorThumb_R", c.BAY_X1 + 5.5, c.FRAME_OUT + 3.45, bay_cz, 7.2, size="M3", direction="-y", color=c.COL_STEEL))
    for idx, (fx, fz) in enumerate([(fan_x - 16.0, bay_cz - 16.0), (fan_x + 16.0, bay_cz - 16.0), (fan_x + 16.0, bay_cz + 16.0), (fan_x - 16.0, bay_cz + 16.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_Fan4010_{idx}", fx, c.FRAME_OUT + 3.45, fz, 16.0, size="M3", direction="-y"))
        cmds.extend(th.poly_y_cmds(
            f"Nut_Fan4010_{idx}",
            [(fx + (5.5 / math.sqrt(3.0)) * math.cos(math.radians(60 * k)),
              fz + (5.5 / math.sqrt(3.0)) * math.sin(math.radians(60 * k))) for k in range(6)],
            253.55, 255.95, radii=0.0, color=c.COL_STEEL,
        ))
        cmds.extend(th.cyl_y_cmds(f"Nut_Fan4010_{idx}_Bore", fx, fz, 253.0, 256.5, 3.15, op="cut", target=f"Nut_Fan4010_{idx}"))
    # 4x M3x16 Direct-Tapped North Top-Beam BMG Bowden Base Bolts (9.95 mm = 3.32xD engagement in Tower beam, -16 inserts!) + 4x M3x36 Thru-BMG Motor_E Bolts
    for idx, (bx, by) in enumerate([(84.0, 255.5), (92.0, 255.5), (175.0, 255.5), (185.0, 255.5)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_BowdenBase_{idx}", bx, by, zt + 6.05, 16.0, size="M3", direction="down"))
    for idx, (sy, sz) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(_shcs_x_cmds(f"Bolt_BowdenMot_{idx}", 167.10, 244.0 + sy * 15.5, zt + 30.0 + sz * 15.5, 36.0, size="M3", direction="-x"))
    # 4x M5x10 ISO 7380 Low-Profile BHCS clamping Full-Span 0.080" Al Top Tie-Angle (+X half; leaves Y=271..276.3 Al shelf 100% open for cables!)
    for idx, tx in enumerate([10.0, 28.0, 128.0, 220.0]):
        cmds.extend(_shcs_y_cmds(f"Bolt_TiePlateN_{idx}", tx, c.FRAME_OUT + c.SCS_080_T + 0.15, zt - 11.0, 10.0, size="M5", direction="-y", button_head=True))
    # Rev 7.6 Magnetic Quick-Detach Roof Hat Corner Foot Hardware (ZERO M5 bolts -> 2-second lift-off!):
    # - Wing N (236.0, 257.5): 2x Press-In Ø10x3 N52 Nickel Disc Magnets (recessed 0.15 mm -> 0.35 mm clean air gap!)
    # - Wing E (257.5, 236.0): 1x Hardened DIN 6325 Ø6x14 Steel Shear Alignment Dowel (Z=378.1..392.1!)
    cmds.extend(th.cyl_z_cmds("Mag_CrownCorner_Tower", 236.0, 257.5, 10.0, 381.85, 384.85, color=c.COL_MAGNET_NI))
    cmds.extend(th.cyl_z_cmds("Mag_CrownCorner_Arch",  236.0, 257.5, 10.0, 385.20, 388.20, color=c.COL_MAGNET_NI))
    cmds.extend(th.cyl_z_cmds("Dowel_CrownCorner",     257.5, 236.0,  6.0, 378.10, 392.10, color=c.COL_STEEL))

    # --- 5. HIWIN MGN12 Z-RAILS <-> TOWER (Rev 7.5: 7x EVERY-OTHER-HOLE DIRECT-TAPPED M3x14 INTO PET-CF! -60 screws & -144 inserts!) ---
    for idx, rz in enumerate([zb + 17.5 + 25.0 * i for i in (0, 2, 4, 6, 8, 10, 11)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_MGN12N_{idx}", 14.0, c.ZPOST_IN - 3.55, rz, 13.8, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_MGN12E_{idx}", c.ZPOST_IN - 3.55, 14.0, rz, 13.8, size="M3", direction="+x"))
        cmds.extend(_shcs_45_cmds(f"Bolt_MGN12NE_{idx}", c.CORNER_RAIL_BASE_XY - 3.55 / math.sqrt(2.0), 0.0, rz, 13.8, size="M3", direction="+out"))

    # 8x M3x11 SHCS clamping L-Gantry to N & E MGN12H Z-Carriages (exact 14.0 ± 10.0 = 4.0 & 24.0 mm!)
    for idx, (u, vz) in enumerate([(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_LGMGN12N_{idx}", u, c.WALL_OUT - 7.05, vz, 10.6, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_LGMGN12E_{idx}", c.WALL_OUT - 7.05, u, vz, 10.6, size="M3", direction="+x"))
    # 4x M3x8 FlexTab <-> MGN12H_NE & 4x M3x8 FlexTab <-> L-Gantry NE Pad!
    s2 = 1.0 / math.sqrt(2.0)
    for idx, (u_d, dz_f) in enumerate([(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]):
        cmds.extend(_shcs_45_cmds(f"Bolt_FlexMGN12_{idx}", c.CORNER_LG_CHAMFER_XY - 0.05 * s2, u_d, z_mid + dz_f, 6.2, size="M3", direction="+out"))
    for idx, (u_d, dz_f) in enumerate([(-10.0, -27.0), (10.0, -27.0), (10.0, 27.0), (-10.0, 27.0)]):
        cmds.extend(_shcs_45_cmds(f"Bolt_FlexLG_{idx}", c.CORNER_CARR_FACE_XY + 0.05 * s2, u_d, z_mid + dz_f, 9.0, size="M3", direction="-out"))

    # --- 6. L-GANTRY <-> 200 mm OUTER MGN9H RAILS (Rev 7.5: 6x EVERY-OTHER-HOLE DIRECT-TAPPED M3x12 INTO PAHT-CF! 9.0 mm = 3.0xD + 2.4 mm swarf pocket!) ---
    for idx, rx in enumerate([14.0, 54.0, 94.0, 134.0, 174.0, 194.0]):
        cmds.extend(_shcs_y_cmds(f"Bolt_MGN9N_{idx}", rx, c.WALL_IN - 3.05, 88.25 + dz, 12.0, size="M3", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_MGN9E_{idx}", c.WALL_IN - 3.05, rx, 149.75 + dz, 12.0, size="M3", direction="+x"))
    # 4x REAL M3x12 SHCS Motor_X & 4x Motor_Y (8.53 mm deck+shim -> 3.47 mm engagement into 4.5-5.0 mm NEMA17 blind tap -> ZERO bottom-out! `NEW-V75R2-02`!)
    for idx, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_MotX_{idx}", c.MX_X + sx * 15.5, c.MX_Y + sy * 15.5, 61.55 + dz, 12.0, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_MotY_{idx}", c.MY_X + sx * 15.5, c.MY_Y + sy * 15.5, 176.45 + dz, 12.0, size="M3", direction="up"))
    # 4x M2x10 SHCS clamping coplanar Omron D2F-L microswitches onto 6.8 mm bosses (`X/Y=192.0, Z=107.5` N / `130.5` E! `CRIT-02`!)
    for idx, dz_o in enumerate([-3.25, +3.25]):
        cmds.extend(_shcs_y_cmds(f"Bolt_OmronN_{idx}", 192.0, 196.30, 107.5 + dz + dz_o, 10.5, size="M2", direction="+y"))
        cmds.extend(_shcs_x_cmds(f"Bolt_OmronE_{idx}", 196.30, 192.0, 130.5 + dz + dz_o, 10.5, size="M2", direction="+x"))

    # --- 7. ROOT BRACKETS <-> OUTER MGN9H CARRIAGES, Z-TRUSSES, CNC 6061-T6 ROOT SADDLES, CANTILEVER RAILS & CROSSING CARRIAGES! ---
    # Rev 7.3: 4x M3x12 Low-Head SHCS (button_head=True, h=1.65 mm) clamp 7.8 mm CNC 6061-T6 Saddle + 2.03 mm Al Flange A into MGN9H (0.00 mm³ @ Outer_North/East!)
    for idx, (du, dw) in enumerate([(-17.0, 80.75), (-1.0, 80.75), (-1.0, 95.75), (-17.0, 95.75)]):
        cmds.extend(_shcs_y_cmds(f"Bolt_RootMGN9H_Low_{idx}", cx_w + du, 189.05, dw + dz, 12.4, size="M3", direction="+y", button_head=True))
        cmds.extend(_shcs_x_cmds(f"Bolt_RootMGN9H_Up_{idx}", 189.05, cy_w + du, 238.0 - dw + dz, 12.4, size="M3", direction="+x", button_head=True))
    # 8x M4 SHCS clamping Root Bracket <-> Z-Truss <-> CNC 6061-T6 Root Saddle across 16.3 mm moment span (M4x8 rear -> 5.4 mm combined Al thread, >=1.55 mm wall to InCB!)
    cmds.extend(_shcs_x_cmds("Bolt_RootWeb_Low_0", cx_w + sm.RB_U_OML + 0.05, sm.RB_M4_Y, sm.RB_M4_WS[0] + dz, 7.8, size="M4", direction="-x"))
    cmds.extend(_shcs_x_cmds("Bolt_RootWeb_Low_1", cx_w + sm.RB_U_OML + 0.05, sm.RB_M4_Y, sm.RB_M4_WS[1] + dz, 7.8, size="M4", direction="-x"))
    cmds.extend(_shcs_x_cmds("Bolt_Plug_Low", cx_w - 5.55, 180.5, 88.0 + dz, 15.0, size="M4", direction="+x"))
    cmds.extend(_shcs_x_cmds("Bolt_PlugFwd_Low", cx_w - 5.55, 171.5, 88.0 + dz, 15.0, size="M4", direction="+x"))
    cmds.extend(_shcs_y_cmds("Bolt_RootWeb_Up_0", sm.RB_M4_Y, cy_w + sm.RB_U_OML + 0.05, 238.0 - sm.RB_M4_WS[0] + dz, 7.8, size="M4", direction="-y"))
    cmds.extend(_shcs_y_cmds("Bolt_RootWeb_Up_1", sm.RB_M4_Y, cy_w + sm.RB_U_OML + 0.05, 238.0 - sm.RB_M4_WS[1] + dz, 7.8, size="M4", direction="-y"))
    cmds.extend(_shcs_y_cmds("Bolt_Plug_Up", 180.5, cy_w - 5.55, 238.0 - 88.0 + dz, 15.0, size="M4", direction="+y"))
    cmds.extend(_shcs_y_cmds("Bolt_PlugFwd_Up", 171.5, cy_w - 5.55, 238.0 - 88.0 + dz, 15.0, size="M4", direction="+y"))
    # 12x Unified M3x6 SHCS clamping 205 GPa cantilever MGN9 rails onto Tapered Z-Trusses (true 6.00 mm shank -> 100% 2.032 mm Al tap + 0.43 mm clear inside CNC saddle -Y relief!)
    for idx, ry in enumerate([10.0, 50.0, 90.0, 130.0, 170.0, 190.0]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_RailLow_{idx}", cx_w, ry, c.Z_LOW_RAIL_BOT + 3.05 + dz, 6.0, size="M3", direction="down"))
        cmds.extend(c.shcs_z_cmds(f"Bolt_RailUp_{idx}", ry, cy_w, c.Z_UP_RAIL_TOP - 3.05 + dz, 6.0, size="M3", direction="up"))
    # 8x ISO 7380 M3x6 Button-Head Cap Screws clamping Crossing Lower & Upper Decks to MGN9C Carriages (`hd_h=1.65` in `2.20` CB -> 0.50 mm split gap!)
    for idx, (dx_c, dy_c) in enumerate([(-7.5, -5.0), (7.5, -5.0), (7.5, 5.0), (-7.5, 5.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_CrossMGN9CLow_{idx}", cx_w + dx_c, cy_w + dy_c, c.CZ_SPLIT - 2.15 + dz, 5.6, size="M3", direction="down", button_head=True))
    for idx, (dx_c, dy_c) in enumerate([(-5.0, -7.5), (5.0, -7.5), (5.0, 7.5), (-5.0, 7.5)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_CrossMGN9CUp_{idx}", cx_w + dx_c, cy_w + dy_c, c.CZ_SPLIT + 2.15 + dz, 5.6, size="M3", direction="up", button_head=True))

    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. `03_wiring_harness_q1.sc` — Cleanly Routed Rev 5.1 3D Wiring Harnesses!
# ==============================================================================

def build_wiring_harness_v5(cx_w: float = c.CX_NOM, cy_w: float = c.CY_NOM, z_lift_mm: float = 0.0) -> Path:
    """Rev 7.5 Complete Zero-Collision Per-Quadrant 3D Wiring Harnesses (delegates to build_v75_wiring_cad.py!)."""
    import build_v75_wiring_cad as w75
    return w75.build_quad_wiring_v75(cx_w=cx_w, cy_w=cy_w, z_lift_mm=z_lift_mm)


# ==============================================================================
# 4. 1/4 QUADRANT PRODUCTION MODULE (`asm_quad_corner_module.sc`)
# ==============================================================================

def build_asm_quad_corner_v5(
    cx_w: float = c.CX_NOM,
    cy_w: float = c.CY_NOM,
    *,
    z_lift_mm: float = 0.0,
    include_hose: bool = False,
    include_wiring: bool = False,
    include_bed_cam: bool = False,
    build_full_hose: bool = False,
    only_q1_hose: bool = False,
    static_wiring_cache: Optional[Path] = None,
    out_path: Optional[Path] = None,
) -> Path:
    """Assemble ONE complete 1/4 Quadrinator Rev 6.2 corner module at exact (cx_w, cy_w, z_lift_mm) pose!"""
    out = out_path or (c.CAD_DIR / "asm_quad_corner_module.sc")
    dz = z_lift_mm
    zt = c.TOWER_Z_TOP
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)  # -49.0

    # Build stroke-dependent monolithic crossing, toolhead bolts, PTFE, motion hardware & 3D wiring harness!
    p_low, p_up, p_ptfe, p_hose_q1, _ = th5.build_crossing_and_umbilicals_v5(cx_w, cy_w, build_full_hose=build_full_hose, z_lift_mm=dz, only_q1_hose=only_q1_hose)
    p_th_bolts = th5.build_toolhead_fasteners_v5(cx_w, cy_w)
    p_motion = build_motion_hardware_v5(cx_w, cy_w, z_lift_mm=dz)
    p_wiring = None
    if include_wiring:
        if static_wiring_cache is not None:
            import build_v75_wiring_cad as w75
            p_wiring = w75.build_quad_wiring_v75(cx_w=cx_w, cy_w=cy_w, z_lift_mm=dz, out_path=c.PARTS_DIR / "03_wiring_moving_q1.sc", include_static=False, include_moving=True)
        else:
            p_wiring = build_wiring_harness_v5(cx_w, cy_w, z_lift_mm=dz)

    # Build ultra-faithful HIWIN MGN9C / MGN9H / MGN12H at exact Rev 5.1 carriage positions!
    cant_rail_len = 191.0
    p_mgn9c_y = refs.build_ref_hiwin_mgn9(cant_rail_len, cy_w - c.CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = refs.build_ref_hiwin_mgn9(cant_rail_len, cx_w - c.CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    # Outer 200 mm MGN9H rails on L-gantry inner faces (`X=4..204` -> MGN9H stays 100% on-rail at +128 mm! C-10!)
    outer_start = 4.0
    outer_len = 200.0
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
    m_fan2510 = th.matmul(m_sad, th.rot_y_matrix(90.0, dx=th5.FAN_2510_X_FACE + 0.10, dy=0.0, dz=th5.FAN_2510_Z_CTR))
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

    # Sliding side-pull open-trough orange PA-CF GT2 belt tensioner cartridges (pure rigid diagonal flip on East! CRIT-01!)
    m_tens_n = sc.translation_matrix(c.IDLER_XY, c.MX_Y, c.Z_BELT_N_CTR - 11.0 + dz)
    m_tens_e = [
        0.0, 1.0,  0.0, c.MY_X,
        1.0, 0.0,  0.0, c.IDLER_XY,
        0.0, 0.0, -1.0, c.Z_BELT_E_CTR + 11.0 + dz,
    ]

    # Monolithic Gusseted Motor Decks + 0.080" SCS Thermal Shims + NEMA-17 XY Motors (pulley waist dead-on 65.5 / 172.5!)
    # Motor_X sits UNDER MotorDeckX (deck Z=55.1..61.5, shim 53.05..55.08, Motor_X face Z=53.00 pointing +Z UP!)
    m_shim_x = sc.translation_matrix(c.MX_X, c.MX_Y, 53.04 + dz)
    m_mot_x = sc.translation_matrix(c.MX_X, c.MX_Y, 53.00 + dz)
    # Motor_Y sits ATOP MotorDeckY (deck Z=176.5..182.9, shim 182.94..184.97, Motor_Y face Z=185.00 pointing -Z DOWN, JST +X!)
    m_shim_y = sc.translation_matrix(c.MY_X, c.MY_Y, 182.94 + dz)
    m_mot_y = th.matmul(th.rot_x_matrix(180.0, dx=c.MY_X, dy=c.MY_Y, dz=185.00 + dz), th.rot_z_matrix(-90.0))

    # Option A: Dual Direct-Drive Bare-Shaft Z Steppers + Grounded 608ZZ Retainer Caps (`CRIT-03` FIXED!)
    m_zplate_n = sc.translation_matrix(c.LS_XY, c.LS_BACK, -35.0)
    m_zplate_e = th.rot_z_matrix(90.0, dx=c.LS_BACK, dy=c.LS_XY, dz=-35.0)
    m_zcap_n = sc.translation_matrix(c.LS_XY, c.LS_BACK, 16.05)
    m_zcap_e = th.rot_z_matrix(90.0, dx=c.LS_BACK, dy=c.LS_XY, dz=16.05)
    m_mot_zn = th.matmul(sc.translation_matrix(c.LS_XY, c.LS_BACK, -35.05), th.rot_z_matrix(180.0))    # JST faces -Y open interior bay!
    m_mot_ze = th.matmul(sc.translation_matrix(c.LS_BACK, c.LS_XY, -35.05), th.rot_z_matrix(90.0))     # JST faces -X open interior bay!

    # Real COTS BMG Geared Bowden Extruder (`X=142..167`) + Horizontal `Motor_E` (`X=96..136`, JST +Y) on North Top Beam (100% clear of Motor_Y @ Z=200! C-11!)
    m_mot_e = [
         0.0, 0.0, 1.0, 135.95,
         0.0, 1.0, 0.0, 244.0,
        -1.0, 0.0, 0.0, zt + 30.0,
    ]
    m_bmg = [
         0.0, 0.0, 1.0, 142.05,
         1.0, 0.0, 0.0, 244.0,
         0.0, 1.0, 0.0, zt + 30.0,
    ]

    # COPLANAR Omron D2F-L Microswitches w/ Stainless Lever on 6.8 mm bosses (`lever tip X=185.30`, body `X=187.0` +1.0mm clear at hardstop! CRIT-02!)
    m_omron_x = [
        0.0,  1.0,  0.0, 190.25,
        0.0,  0.0, -1.0, 202.15,
       -1.0,  0.0,  0.0, 107.5 + dz,
    ]
    m_omron_y = [
        0.0,  0.0, -1.0, 202.15,
        0.0,  1.0,  0.0, 190.25,
        1.0,  0.0,  0.0, 130.5 + dz,
    ]
    m_lg_flip = upper_x_beam_matrix(0.0, dz)

    # Top Frame Tie-Plate (0.125" SendCutSend)
    m_tie_n = sc.translation_matrix(0.0, c.FRAME_OUT + 0.10, zt - 11.0)

    # OUTWARD-FACING BIGTREETECH SKR 3 EZ V1.0 (PCB back @ Y=230.55 -> +2.45 mm open plenum to 4010 fan @ Y=256..266!)
    m_mcu = [
       -1.0,  0.0,  0.0, bay_cx,
        0.0,  0.0,  1.0, 230.55,
        0.0,  1.0,  0.0, bay_cz,
    ]
    # 4010 Door Cooling Fan mounted flush inside orange door bezel (`Y=256..266`, centered @ fan_x=155.0 directly over BOTH 48V EZ5160 sinks!)
    m_fan4010 = th.rot_x_matrix(-90.0, dx=bay_cx + 22.0, dy=256.0, dz=bay_cz)

    cmds: List[sc.Cmd] = [
        # --- Custom Sculpted Printed Parts (`01_*`, Monolithic L-Gantry & Base -> -24 printed parts eliminated!) ---
        sc.insert_design(c.PARTS_DIR / "01_frame_base_q1.sc", name="Q1_Frame_Base_ASA", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_frame_tower_q1.sc", name="Q1_Frame_Tower_ASA", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_arch.sc", name="Q1_Top_Crown_Arch", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_elec_door_bezel.sc", name="Q1_ElecDoor_Bezel", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_bowden_extruder_mount.sc", name="Q1_Bowden_Mount", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_z_thrust_cap.sc", name="Q1_ZThrust_Cap_N", parent=0, matrix=m_zcap_n),
        sc.insert_design(c.PARTS_DIR / "01_z_thrust_cap.sc", name="Q1_ZThrust_Cap_E", parent=0, matrix=m_zcap_e),
        sc.insert_design(c.PARTS_DIR / "01_lgantry_box_q1.sc", name="Q1_LGantry_Box_PACF", parent=0, matrix=m_dz),
        sc.insert_design(c.PARTS_DIR / "01_belt_tensioner_q1.sc", name="Q1_BeltTensioner_N", parent=0, matrix=m_tens_n),
        sc.insert_design(c.PARTS_DIR / "01_belt_tensioner_q1.sc", name="Q1_BeltTensioner_E", parent=0, matrix=m_tens_e),
        sc.insert_design(c.PARTS_DIR / "01_fan_shroud_2510.sc", name="Q1_FanShroud_2510", parent=0, matrix=m_sad),
        sc.insert_design(p_low, name="Q1_Toolhead_Monolith", parent=0, matrix=m_dz),
        sc.insert_design(p_up, name="Q1_Crossing_Upper", parent=0, matrix=m_dz),
        sc.insert_design(c.PARTS_DIR / "00_ref_toolhead_pcb.sc", name="Q1_Ref_Toolhead_PCB", parent=0, translate=[cx_w + th5.TH_PCB_DX, cy_w + th5.TH_PCB_DY, c.CZ_UP_TOP + 2.52 + dz]),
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
        sc.insert_design(c.PARTS_DIR / "00_ref_bmg_extruder.sc", name="Q1_Ref_BMG_Extruder", parent=0, matrix=m_bmg),
        sc.insert_design(c.PARTS_DIR / "00_ref_omron_d2f.sc", name="Q1_Ref_Omron_X", parent=0, matrix=m_omron_x),
        sc.insert_design(c.PARTS_DIR / "00_ref_omron_d2f.sc", name="Q1_Ref_Omron_Y", parent=0, matrix=m_omron_y),
        sc.insert_design(c.PARTS_DIR / "00_ref_skr_pico.sc", name="Q1_Ref_Quad_MCU", parent=0, matrix=m_mcu),
        sc.insert_design(c.PARTS_DIR / "00_ref_fan_4010.sc", name="Q1_Ref_Fan_4010", parent=0, matrix=m_fan4010),
    ]
    if p_wiring is not None:
        cmds.append(sc.insert_design(p_wiring, name="Q1_Wiring_Harness", parent=0))
        if static_wiring_cache is not None:
            cmds.append(sc.insert_design(static_wiring_cache, name="Q1_Wiring_Static", parent=0))
    if include_hose:
        cmds.append(sc.insert_design(p_hose_q1, name="Q1_CPAP_Hose", parent=0))
        if build_full_hose:
            m_clip_q1 = th5.compute_cpap_clip_matrices_v73(cx_w, cy_w, z_lift_mm=dz)[0]
            cmds.append(sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="Q1_CPAP_Clip", parent=0, matrix=m_clip_q1))
    if include_bed_cam:
        m_cam_q1 = _low_bedcam_matrix()
        cmds.append(sc.insert_design(c.PARTS_DIR / "01_bed_cam_mount.sc", name="Q1_BedCam_Mount", parent=0))
        cmds.append(sc.insert_design(c.PARTS_DIR / "00_ref_arducam_uvc.sc", name="Q1_Ref_Arducam_UVC", parent=0, matrix=m_cam_q1))

    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _low_bedcam_matrix() -> List[float]:
    """Rev 7.2 Low-Chamber Bed AI Camera 3x4 transform (`orig=[228.5,128.0,28.0]`, yaw=28° inward, pitch=0° upright!)."""
    yaw_c = math.radians(28.0)
    cy_c, sy_c = math.cos(yaw_c), math.sin(yaw_c)
    return [
         sy_c,  0.0, -cy_c, 228.5 - 0.10 * cy_c,
        -cy_c,  0.0, -sy_c, 128.0 - 0.10 * sy_c,
          0.0,  1.0,   0.0,  28.0,
    ]


def build_shared_fasteners_v5(
    *,
    quads: Tuple[int, ...] = (0, 1, 2, 3),
    seams: Tuple[int, ...] = (0, 1, 2, 3),
    include_south_mani: bool = True,
    out_path: Optional[Path] = None,
) -> Path:
    """03_shared_fasteners.sc — Real ISO 4762 Bolts for Shared Full-Machine Joints (`M-04` FIXED!):
      - 4x Bed Spider <-> Frame Base Pedestal M5x14 SHCS
      - 3x Load-Cell Bottom <-> Bed Spider M5x16 SHCS
      - 4x Central Dual-PSU Deck Tab <-> Frame Base M4x12 SHCS
      - 8x CPAP Top Manifold (N & S) <-> Frame Tower M3x14 SHCS
      - 12x Base Seam M5x25 + 16x Tower Post Seam M5x28 SHCS across all 4 quadrant seams!
    """
    out = out_path or (c.PARTS_DIR / "03_shared_fasteners.sc")
    zb = c.TOWER_Z_BOT
    z_mani_seat = th5.MANI_BASE_Z + th5.MANI_DECK_T + 2.05  # 391.55 (inside CPAP_Y_BeamM3_CB)
    seam_zs = [112.5, 162.5, 212.5, 312.5]
    base_seam_zs = [-60.0, -20.0, 22.0]

    cmds: List[sc.Cmd] = [
        sc.new_component("Shared_Machine_Fasteners_V52", parent="root", activate=True, grounded=True),
    ]
    # 1. Bed Spider <-> Frame Base Pedestals (4x M5x14 SHCS + 1.0 mm M5 DIN 125 washer -> +1.25 mm blind bore clear!)
    for idx, (px, py) in enumerate([(8.0, 141.0), (-141.0, 8.0), (-8.0, -141.0), (141.0, -8.0)]):
        if idx in quads:
            cmds.extend(c.shcs_z_cmds(f"Bolt_SpiderPed_{idx}", px, py, -22.70, 14.0, size="M5", direction="down"))
    # 2. Load-Cell Bottom <-> Bed Spider (3x REAL M5x16 through 4.75 spider + 5.0 spacer = 6.25 mm thread!) + Load-Cell Top <-> MIC-6 (3x REAL M5x35 BHCS through 12.7 LC + 18.0 standoff = 4.05 mm thread, +1.00 mm blind clear! `NEW-V75R2-02`!)
    for idx, (lx, ly) in enumerate([(-20.0, 90.0), (-92.0, -58.0), (52.0, -58.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_LoadCellBot_{idx}", lx, ly, -28.55, 16.0, size="M5", direction="up"))
    for idx, (lx, ly) in enumerate([(20.0, 90.0), (-52.0, -58.0), (92.0, -58.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_LoadCellTop_{idx}", lx, ly, -18.80, 35.0, size="M5", direction="up", button_head=True))
    # 3. Central Dual-PSU Deck Tabs <-> Frame Base (4x M4x9) + PSU24 (4x M4) + PSU48 (4x M4) + RPi4 (4x M2.5) + SSR (2x M4)! (`MAJ-05`!)
    tab_pts = [(132.0, 153.0), (-132.0, 153.0), (-132.0, -153.0), (132.0, -153.0)]
    for idx, (tx, ty) in enumerate(tab_pts):
        if idx in quads:
            cmds.extend(c.shcs_z_cmds(f"Bolt_DeckTab_{idx}", tx, ty, c.BASE_Z_FLOOR - 3.05, 9.0, size="M4", direction="up"))
    # Exact datasheet bottom M4 mounting holes (max 3.0 mm thread penetration -> M4x6 SHCS through 3 mm tray!)
    for idx, (px, py) in enumerate([(-105.0, -98.0), (55.0, -98.0), (55.0, -48.0), (-105.0, -48.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_PSU24_{idx}", px, py, c.BASE_Z_FLOOR - 0.05, 5.8, size="M4", direction="up"))
    for idx, (px, py) in enumerate([(-100.0, 46.5), (50.0, 46.5), (50.0, 96.5), (-100.0, 96.5)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_PSU48_{idx}", px, py, c.BASE_Z_FLOOR - 0.05, 5.8, size="M4", direction="up"))
    # Genuine Omron G3NB-210B-1 SSR direct-to-aluminum-tray M4x12 SHCS + M4 DIN 934 Hex Nuts (exact 47.6 mm pitch along Y @ X=110.5!)
    for idx, (sx, sy) in enumerate([(110.5, -120.8), (110.5, -73.2)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_SSR_{idx}", sx, sy, c.BASE_Z_FLOOR - 0.05, 12.0, size="M4", direction="up"))
        cmds.extend(th.poly_z_cmds(
            f"Nut_SSR_{idx}",
            [(sx + (7.0 / math.sqrt(3.0)) * math.cos(math.radians(60 * k)),
              sy + (7.0 / math.sqrt(3.0)) * math.sin(math.radians(60 * k))) for k in range(6)],
            c.BASE_Z_FLOOR + 6.05, c.BASE_Z_FLOOR + 9.25, radii=0.0, color=c.COL_STEEL,
        ))
        cmds.extend(th.cyl_z_cmds(f"Nut_SSR_{idx}_Bore", sx, sy, 4.15, c.BASE_Z_FLOOR + 5.5, c.BASE_Z_FLOOR + 9.8, op="cut", target=f"Nut_SSR_{idx}"))
    # Q1-Only Low-Chamber Bed AI Camera Direct-Tapped M3x16 SHCS (10.4 mm = 3.47xD into solid East Base Wall @ Y=96/160, Z=28!)
    if 0 in quads:
        for idx, cy_ in enumerate([96.0, 160.0]):
            cmds.extend(_shcs_x_cmds(f"Bolt_BedCam_{idx}", c.ZPOST_IN - 5.60, cy_, 28.0, 16.0, size="M3", direction="+x"))
    # 4. CPAP Top Manifolds <-> Frame Towers (4x M3x16 N + 4x S, 9.45 mm = 3.15xD direct-tapped!) + REAL Bolted WS7040 Blower Clamping Straps
    for idx, mx in enumerate([-40.0, -12.0, 12.0, 40.0]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_ManiN_{idx}", mx, 255.5, z_mani_seat, 16.0, size="M3", direction="down"))
        if include_south_mani:
            cmds.extend(c.shcs_z_cmds(f"Bolt_ManiS_{idx}", mx, -255.5, z_mani_seat, 16.0, size="M3", direction="down"))
    # Real molded over-housing PA-CF clamping bridges (`CPAP_BlowerStrap_N/S`) bolted into `CPAP_Y_BlowerM3` @ (-18.0, 302.4) & (+66.6, 302.4)
    strap_xz_n = [
        (-21.8, 389.6), (-11.0, 389.6), (-11.0, 427.9), (59.6, 427.9), (59.6, 389.6), (70.4, 389.6),
        (70.4, 394.6), (63.0, 394.6), (63.0, 431.4), (-14.4, 431.4), (-14.4, 394.6), (-21.8, 394.6),
    ]
    cmds.extend(th.poly_y_cmds("CPAP_BlowerStrap_N", strap_xz_n, 296.4, 308.4, radii=0.0, color=c.COL_ASA_DARK))
    cmds.extend(th.multi_hole_z_cmds("CPAP_BlowerStrap_N_M3", [(-18.0, 302.4), (66.6, 302.4)], c.M3_CLEAR, 389.0, 395.5, target="CPAP_BlowerStrap_N"))
    for idx, (bx, by) in enumerate([(-18.0, 302.4), (66.6, 302.4)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_WSBlowerN_{idx}", bx, by, 394.65, 9.2, size="M3", direction="down"))
    if include_south_mani:
        strap_xz_s = [(-x, z) for (x, z) in reversed(strap_xz_n)]
        cmds.extend(th.poly_y_cmds("CPAP_BlowerStrap_S", strap_xz_s, -308.4, -296.4, radii=0.0, color=c.COL_ASA_DARK))
        cmds.extend(th.multi_hole_z_cmds("CPAP_BlowerStrap_S_M3", [(18.0, -302.4), (-66.6, -302.4)], c.M3_CLEAR, 389.0, 395.5, target="CPAP_BlowerStrap_S"))
        for idx, (bx, by) in enumerate([(18.0, -302.4), (-66.6, -302.4)]):
            cmds.extend(c.shcs_z_cmds(f"Bolt_WSBlowerS_{idx}", bx, by, 394.65, 9.2, size="M3", direction="down"))
    # Real bolted PA-CF retention bridge (`CPAP_DriverStrap_N/S`) spanning component-free X=-96..-88 strip of hole-less BLDC Driver PCB! (`MAJ-05`!)
    drv_yz_n = [
        (256.4, 389.6), (265.7, 389.6), (265.7, 393.55), (306.3, 393.55), (306.3, 389.6), (315.6, 389.6),
        (315.6, 394.6), (308.5, 394.6), (308.5, 396.6), (263.5, 396.6), (263.5, 394.6), (256.4, 394.6),
    ]
    cmds.extend(th.poly_x_cmds("CPAP_DriverStrap_N", drv_yz_n, -96.0, -88.0, radii=0.0, color=c.COL_ASA_DARK))
    cmds.extend(th.multi_hole_z_cmds("CPAP_DriverStrap_N_M3", [(-92.0, 260.0), (-92.0, 312.0)], c.M3_CLEAR, 389.0, 395.5, target="CPAP_DriverStrap_N"))
    for idx, (dx_b, dy_b) in enumerate([(-92.0, 260.0), (-92.0, 312.0)]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_WSDriverN_{idx}", dx_b, dy_b, 394.65, 9.2, size="M3", direction="down"))
    if include_south_mani:
        drv_yz_s = [(-y, z) for (y, z) in reversed(drv_yz_n)]
        cmds.extend(th.poly_x_cmds("CPAP_DriverStrap_S", drv_yz_s, 88.0, 96.0, radii=0.0, color=c.COL_ASA_DARK))
        cmds.extend(th.multi_hole_z_cmds("CPAP_DriverStrap_S_M3", [(92.0, -260.0), (92.0, -312.0)], c.M3_CLEAR, 389.0, 395.5, target="CPAP_DriverStrap_S"))
        for idx, (dx_b, dy_b) in enumerate([(92.0, -260.0), (92.0, -312.0)]):
            cmds.extend(c.shcs_z_cmds(f"Bolt_WSDriverS_{idx}", dx_b, dy_b, 394.65, 9.2, size="M3", direction="down"))
    # 5. Quadrant Seam M5 Bolts + Real DIN 934 M5 Hex Nuts (`NEW-V75R2-01` FIXED: M5x40 Base [28 mm plastic + 2 mm washers + 4 mm nut = 34 mm!] & M5x45 Tower [36.8 mm plastic + 2 mm washers + 4 mm nut = 42.8 mm!])
    r_m5nut = 8.0 / math.sqrt(3.0)
    for s_idx in seams:
        for bi, bz in enumerate(base_seam_zs):
            if s_idx == 0:
                cmds.extend(_shcs_x_cmds(f"Bolt_BaseSeam{s_idx}_{bi}", +15.05, +255.5, bz, 40.0, size="M5", direction="-x"))
                cmds.extend(th.poly_x_cmds(f"Nut_BaseSeam{s_idx}_{bi}", [(255.5 + r_m5nut * math.cos(math.radians(60*k)), bz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], -19.05, -15.05, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_x_cmds(f"Nut_BaseSeam{s_idx}_{bi}_B", -19.5, -14.5, 255.5, bz, 5.2, op="cut", target=f"Nut_BaseSeam{s_idx}_{bi}"))
            elif s_idx == 1:
                cmds.extend(_shcs_y_cmds(f"Bolt_BaseSeam{s_idx}_{bi}", -255.5, +15.05, bz, 40.0, size="M5", direction="-y"))
                cmds.extend(th.poly_y_cmds(f"Nut_BaseSeam{s_idx}_{bi}", [(-255.5 + r_m5nut * math.cos(math.radians(60*k)), bz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], -19.05, -15.05, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_BaseSeam{s_idx}_{bi}_B", -255.5, bz, -19.5, -14.5, 5.2, op="cut", target=f"Nut_BaseSeam{s_idx}_{bi}"))
            elif s_idx == 2:
                cmds.extend(_shcs_x_cmds(f"Bolt_BaseSeam{s_idx}_{bi}", -15.05, -255.5, bz, 40.0, size="M5", direction="+x"))
                cmds.extend(th.poly_x_cmds(f"Nut_BaseSeam{s_idx}_{bi}", [(-255.5 + r_m5nut * math.cos(math.radians(60*k)), bz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], +15.05, +19.05, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_x_cmds(f"Nut_BaseSeam{s_idx}_{bi}_B", +14.5, +19.5, -255.5, bz, 5.2, op="cut", target=f"Nut_BaseSeam{s_idx}_{bi}"))
            elif s_idx == 3:
                cmds.extend(_shcs_y_cmds(f"Bolt_BaseSeam{s_idx}_{bi}", +255.5, -15.05, bz, 40.0, size="M5", direction="+y"))
                cmds.extend(th.poly_y_cmds(f"Nut_BaseSeam{s_idx}_{bi}", [(+255.5 + r_m5nut * math.cos(math.radians(60*k)), bz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], +15.05, +19.05, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_BaseSeam{s_idx}_{bi}_B", +255.5, bz, +14.5, +19.5, 5.2, op="cut", target=f"Nut_BaseSeam{s_idx}_{bi}"))
        for ti, tz in enumerate(seam_zs):
            if s_idx == 0:
                cmds.extend(_shcs_x_cmds(f"Bolt_TowerSeam{s_idx}_{ti}", +19.45, +258.5, tz, 45.0, size="M5", direction="-x"))
                cmds.extend(th.poly_x_cmds(f"Nut_TowerSeam{s_idx}_{ti}", [(258.5 + r_m5nut * math.cos(math.radians(60*k)), tz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], -23.45, -19.45, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_x_cmds(f"Nut_TowerSeam{s_idx}_{ti}_B", -24.0, -19.0, 258.5, tz, 5.2, op="cut", target=f"Nut_TowerSeam{s_idx}_{ti}"))
            elif s_idx == 1:
                cmds.extend(_shcs_y_cmds(f"Bolt_TowerSeam{s_idx}_{ti}", -258.5, +19.45, tz, 45.0, size="M5", direction="-y"))
                cmds.extend(th.poly_y_cmds(f"Nut_TowerSeam{s_idx}_{ti}", [(-258.5 + r_m5nut * math.cos(math.radians(60*k)), tz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], -23.45, -19.45, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_TowerSeam{s_idx}_{ti}_B", -258.5, tz, -24.0, -19.0, 5.2, op="cut", target=f"Nut_TowerSeam{s_idx}_{ti}"))
            elif s_idx == 2:
                cmds.extend(_shcs_x_cmds(f"Bolt_TowerSeam{s_idx}_{ti}", -19.45, -258.5, tz, 45.0, size="M5", direction="+x"))
                cmds.extend(th.poly_x_cmds(f"Nut_TowerSeam{s_idx}_{ti}", [(-258.5 + r_m5nut * math.cos(math.radians(60*k)), tz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], +19.45, +23.45, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_x_cmds(f"Nut_TowerSeam{s_idx}_{ti}_B", +19.0, +24.0, -258.5, tz, 5.2, op="cut", target=f"Nut_TowerSeam{s_idx}_{ti}"))
            elif s_idx == 3:
                cmds.extend(_shcs_y_cmds(f"Bolt_TowerSeam{s_idx}_{ti}", +258.5, -19.45, tz, 45.0, size="M5", direction="+y"))
                cmds.extend(th.poly_y_cmds(f"Nut_TowerSeam{s_idx}_{ti}", [(+258.5 + r_m5nut * math.cos(math.radians(60*k)), tz + r_m5nut * math.sin(math.radians(60*k))) for k in range(6)], +19.45, +23.45, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_TowerSeam{s_idx}_{ti}_B", +258.5, tz, +19.0, +24.0, 5.2, op="cut", target=f"Nut_TowerSeam{s_idx}_{ti}"))

    # 6. Rev 7.5 8-Spoke Vaulted Pyramidal Crown Dome (Z_hub=501.90, 16x M4x14 Hub + 8x M5x25 MidArch Feet), Al Tie-Angle, 4.5 mm PC Panels, & Spool Docks!
    for q in quads:
        deg_h = 45.0 + 90.0 * q
        ca_h, sa_h = math.cos(math.radians(deg_h)), math.sin(math.radians(deg_h))
        for ri, rv in enumerate([70.0, 94.0]):
            cmds.extend(c.shcs_z_cmds(f"Bolt_CrownHub_Q{q}_{ri}", rv * ca_h, rv * sa_h, 501.90, 13.8, size="M4", direction="down"))
    # Mid-Post Triangulated A-Frame Diagonal Vaults (per active seam: 0=North 0°, 1=West 90°, 2=South 180°, 3=East 270°)
    # Rev 7.6 Magnetic Quick-Detach Roof Hat Hardware: +58 = Ø10x3 N52 Magnet Pair; -58 = Ø6x14 Hardened Steel Shear Dowel!
    for s_idx in seams:
        deg_m = 90.0 * s_idx
        ca_m, sa_m = math.cos(math.radians(deg_m)), math.sin(math.radians(deg_m))
        mx_m = +58.0 * ca_m - 255.5 * sa_m
        my_m = +58.0 * sa_m + 255.5 * ca_m
        dx_m = -58.0 * ca_m - 255.5 * sa_m
        dy_m = -58.0 * sa_m + 255.5 * ca_m
        cmds.extend(th.cyl_z_cmds(f"Mag_CrownMid_Tower_S{s_idx}", mx_m, my_m, 10.0, 381.85, 384.85, color=c.COL_MAGNET_NI))
        cmds.extend(th.cyl_z_cmds(f"Mag_CrownMid_Arch_S{s_idx}",  mx_m, my_m, 10.0, 385.20, 388.20, color=c.COL_MAGNET_NI))
        cmds.extend(th.cyl_z_cmds(f"Dowel_CrownMid_S{s_idx}",     dx_m, dy_m,  6.0, 378.10, 392.10, color=c.COL_STEEL))
        for ri, rv in enumerate([70.0, 94.0]):
            hx = -rv * sa_m
            hy = +rv * ca_m
            cmds.extend(c.shcs_z_cmds(f"Bolt_CrownMidHub_S{s_idx}_{ri}", hx, hy, 501.90, 13.8, size="M4", direction="down"))
        # -u half of Full-Span 0.080" Al Top Tie-Angle M5x10 ISO 7380 BHCS (low-profile head leaves Y=271..276.3 shelf open!)
        for ti, u_t in enumerate([-10.0, -28.0, -128.0, -220.0]):
            if s_idx == 0:
                cmds.extend(_shcs_y_cmds(f"Bolt_TieAngleNegN_{ti}", u_t, c.FRAME_OUT + c.SCS_080_T + 0.15, c.TOWER_Z_TOP - 11.0, 10.0, size="M5", direction="-y", button_head=True))
            elif s_idx == 1:
                cmds.extend(_shcs_x_cmds(f"Bolt_TieAngleNegW_{ti}", -(c.FRAME_OUT + c.SCS_080_T + 0.15), u_t, c.TOWER_Z_TOP - 11.0, 10.0, size="M5", direction="+x", button_head=True))
            elif s_idx == 2:
                cmds.extend(_shcs_y_cmds(f"Bolt_TieAngleNegS_{ti}", -u_t, -(c.FRAME_OUT + c.SCS_080_T + 0.15), c.TOWER_Z_TOP - 11.0, 10.0, size="M5", direction="+y", button_head=True))
            elif s_idx == 3:
                cmds.extend(_shcs_x_cmds(f"Bolt_TieAngleNegE_{ti}", +(c.FRAME_OUT + c.SCS_080_T + 0.15), -u_t, c.TOWER_Z_TOP - 11.0, 10.0, size="M5", direction="-x", button_head=True))
    # Clear 4.5 mm Polycarbonate Side Shear Panels (N/W/E bolted direct-tap ASA; South = Rev 7.6 Lift-Off Hinged Magnetic Door!)
    pc_m3_pts = [
        (-238.0, 86.0), (-238.0, 146.0), (-238.0, 274.0), (-238.0, 354.0),
        ( -12.0, 102.0), ( -12.0, 152.0), ( -12.0, 304.0), ( -12.0, 354.0),
        ( +12.0, 102.0), ( +12.0, 152.0), ( +12.0, 304.0), ( +12.0, 354.0),
        (+238.0, 86.0), (+238.0, 146.0), (+238.0, 274.0), (+238.0, 354.0),
    ]
    r_m3nut = 5.5 / math.sqrt(3.0)
    for s_idx in seams:
        if s_idx == 2:
            # Rev 7.6 R2 Hinged Front PC Door Hardware @ Z=144.5 & 272.5 (-1.50 mm drop -> +2.30 mm clear under South Tie-Angle!):
            # Outboard hinge pin (-272.5,-280.5) + TRUE 12.00 mm M3x12 BHCS (+2.15 mm nominal / +1.50 mm worst-case clear of Tower!)
            for hi, z_h in enumerate([144.5, 272.5]):
                cmds.extend(th.cyl_z_cmds(f"Pin_FrontDoorHinge_{hi}", -272.5, -280.5, 4.0, z_h - 14.6, z_h + 9.4, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Mag_FrontDoorFrame_{hi}",  +258.5, z_h, -274.05, -271.05, 10.0, color=c.COL_MAGNET_NI))
                cmds.extend(th.cyl_y_cmds(f"Mag_FrontDoorHandle_{hi}", +258.5, z_h, -277.75, -274.75, 10.0, color=c.COL_MAGNET_NI))
                # Left Door Hinge Leaf bolt (TRUE 12.00 mm M3x12 BHCS @ Y=-280.15 -> tip -268.15 inside M3 nut -270.05..-267.65!)
                cmds.extend(_shcs_y_cmds(f"Bolt_FrontDoorLeaf_{hi}", -238.0, -280.15, z_h, 12.0, size="M3", direction="+y", button_head=True, color=c.COL_STEEL))
                cmds.extend(th.poly_y_cmds(f"Nut_FrontDoorLeaf_{hi}", [(-238.0 + r_m3nut * math.cos(math.radians(60*k)), z_h + r_m3nut * math.sin(math.radians(60*k))) for k in range(6)], -270.05, -267.65, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_FrontDoorLeaf_{hi}_B", -238.0, z_h, -270.5, -267.2, 3.15, op="cut", target=f"Nut_FrontDoorLeaf_{hi}"))
                # Right Door Magnetic Pull Handle bolt (TRUE 12.00 mm M3x12 BHCS @ Y=-280.15 -> tip -268.15 inside M3 nut!)
                cmds.extend(_shcs_y_cmds(f"Bolt_FrontDoorHandle_{hi}", +238.0, -280.15, z_h, 12.0, size="M3", direction="+y", button_head=True, color=c.COL_STEEL))
                cmds.extend(th.poly_y_cmds(f"Nut_FrontDoorHandle_{hi}", [(+238.0 + r_m3nut * math.cos(math.radians(60*k)), z_h + r_m3nut * math.sin(math.radians(60*k))) for k in range(6)], -270.05, -267.65, radii=0.0, color=c.COL_STEEL))
                cmds.extend(th.cyl_y_cmds(f"Nut_FrontDoorHandle_{hi}_B", +238.0, z_h, -270.5, -267.2, 3.15, op="cut", target=f"Nut_FrontDoorHandle_{hi}"))
            continue
        for pi, (u_p, z_p) in enumerate(pc_m3_pts):
            if s_idx == 0:
                cmds.extend(_shcs_y_cmds(f"Bolt_PCPanelN_{pi}", u_p, c.FRAME_OUT + 4.75, z_p, 15.8, size="M3", direction="-y", button_head=True, color=c.COL_STEEL))
            elif s_idx == 1:
                # West (-X): Y=-238.0 @ Z=146 & 274 clamp SW Frame Hinge Bracket (`X=-276.0`) via M3x20 BHCS!
                is_hinge = (abs(u_p - (-238.0)) < 0.5) and (z_p in (146.0, 274.0))
                if is_hinge and (2 in seams):
                    cmds.extend(_shcs_x_cmds(f"Bolt_DoorHingeFrameW_{pi}", -276.05, u_p, z_p, 20.0, size="M3", direction="+x", button_head=True, color=c.COL_STEEL))
                else:
                    cmds.extend(_shcs_x_cmds(f"Bolt_PCPanelW_{pi}", -(c.FRAME_OUT + 4.75), u_p, z_p, 15.8, size="M3", direction="+x", button_head=True, color=c.COL_STEEL))
            elif s_idx == 3:
                # East (+X): Y=-238.0 @ Z=146 & 274 (u_p=+238 -> -u_p=-238!) clamp SE Frame Magnetic Catch (`X=+276.0`) via M3x20 BHCS!
                is_latch = (abs(-u_p - (-238.0)) < 0.5) and (z_p in (146.0, 274.0))
                if is_latch and (2 in seams):
                    cmds.extend(_shcs_x_cmds(f"Bolt_DoorLatchFrameE_{pi}", +276.05, -u_p, z_p, 20.0, size="M3", direction="-x", button_head=True, color=c.COL_STEEL))
                else:
                    cmds.extend(_shcs_x_cmds(f"Bolt_PCPanelE_{pi}", +(c.FRAME_OUT + 4.75), -u_p, z_p, 15.8, size="M3", direction="-x", button_head=True, color=c.COL_STEEL))
    # 4x Low-CG Quick-Detach Spool Dock M4x10 SHCS (2x East +X on Q1/Q4, 2x West -X on Q2/Q3, Z=30 & 50!)
    dock_specs = [(0, +1, +133.0, "E1"), (3, +1, -133.0, "E2"), (1, -1, +133.0, "W1"), (2, -1, -133.0, "W2")]
    for q_req, sx_d, yc_d, dlbl in dock_specs:
        if q_req in quads:
            for bi, (dy_d, dz_d) in enumerate([(-25.0, -10.0), (25.0, -10.0), (25.0, 10.0), (-25.0, 10.0)]):
                x_seat = sx_d * (c.FRAME_OUT + 6.20)
                cmds.extend(_shcs_x_cmds(f"Bolt_SpoolDock_{dlbl}_{bi}", x_seat, yc_d + dy_d, 40.0 + dz_d, 10.0, size="M4", direction="-x" if sx_d > 0 else "+x"))

    # Rev 7.6 R3 Modular Skirt Accessory Plate M3x10 SHCS (16x self-threading ASA + 2x IEC C14 M3x10 SHCS + 2x USB-A M3x10 SHCS + 4x M3 DIN 934 Hex Nuts!)
    sk_pts = [(142.5, -78.0), (241.5, -78.0), (241.5, -42.0), (142.5, -42.0)]
    x_sk = c.FRAME_OUT + 3.30
    for q_sk in quads:
        for bi, (ys, zs) in enumerate(sk_pts):
            if q_sk == 0:
                cmds.extend(_shcs_x_cmds(f"Bolt_SkirtPl_Q1_{bi}", +x_sk, +ys, zs, 10.0, size="M3", direction="-x", button_head=False, color=c.COL_STEEL))
            elif q_sk == 1:
                cmds.extend(_shcs_y_cmds(f"Bolt_SkirtPl_Q2_{bi}", -ys, +x_sk, zs, 10.0, size="M3", direction="-y", button_head=False, color=c.COL_STEEL))
            elif q_sk == 2:
                cmds.extend(_shcs_x_cmds(f"Bolt_SkirtPl_Q3_{bi}", -x_sk, -ys, zs, 10.0, size="M3", direction="+x", button_head=False, color=c.COL_STEEL))
            elif q_sk == 3:
                cmds.extend(_shcs_y_cmds(f"Bolt_SkirtPl_Q4_{bi}", +ys, -x_sk, zs, 10.0, size="M3", direction="+y", button_head=False, color=c.COL_STEEL))
    # 2x IEC C14 Ear M3x10 SHCS + 2x M3 DIN 934 Hex Nuts (Q1 East-North @ Y=186 & 226, Z=-60; flange X=269.30..271.65)
    r_m3sk = 5.5 / math.sqrt(3.0)
    if 0 in quads:
        for ei, ye in enumerate([186.0, 226.0]):
            cmds.extend(_shcs_x_cmds(f"Bolt_IECEar_Q1_{ei}", c.FRAME_OUT + 5.70, ye, -60.0, 10.0, size="M3", direction="-x", button_head=False, color=c.COL_STEEL))
            cmds.extend(th.poly_x_cmds(f"Nut_IECEar_Q1_{ei}", [(ye + r_m3sk * math.cos(math.radians(60*k)), -60.0 + r_m3sk * math.sin(math.radians(60*k))) for k in range(6)], c.FRAME_OUT - 2.45, c.FRAME_OUT - 0.05, radii=0.0, color=c.COL_STEEL))
            cmds.extend(th.cyl_x_cmds(f"Nut_IECEar_Q1_{ei}_B", c.FRAME_OUT - 2.8, c.FRAME_OUT + 0.2, ye, -60.0, 3.15, op="cut", target=f"Nut_IECEar_Q1_{ei}"))
    # 2x Panel-Mount USB-A Bulkhead Ear M3x10 SHCS + 2x M3 DIN 934 Hex Nuts (Q4 Front-Right @ X=151.5 & 180.5, Z=-60; flange Y=-271.85..-269.30)
    if 3 in quads:
        for ui, xu in enumerate([151.5, 180.5]):
            cmds.extend(_shcs_y_cmds(f"Bolt_USBEar_Q4_{ui}", xu, -(c.FRAME_OUT + 5.90), -60.0, 10.0, size="M3", direction="+y", button_head=False, color=c.COL_STEEL))
            cmds.extend(th.poly_y_cmds(f"Nut_USBEar_Q4_{ui}", [(xu + r_m3sk * math.cos(math.radians(60*k)), -60.0 + r_m3sk * math.sin(math.radians(60*k))) for k in range(6)], -(c.FRAME_OUT - 0.05), -(c.FRAME_OUT - 2.45), radii=0.0, color=c.COL_STEEL))
            cmds.extend(th.cyl_y_cmds(f"Nut_USBEar_Q4_{ui}_B", xu, -60.0, -(c.FRAME_OUT + 0.2), -(c.FRAME_OUT - 2.8), 3.15, op="cut", target=f"Nut_USBEar_Q4_{ui}"))

    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 5. FULL 4-QUADRANT PRODUCTION ASSEMBLY (`asm_quadrinator_v5.sc`)
# ==============================================================================

def build_full_4quad_assembly_v5() -> Path:
    """Assemble ALL 4 identical Rev 5.2 quadrants (90° C4 pattern) + Bed + Spider + Dual-PSU + Top CPAP Blowers + Shared Bolts!"""
    out_v5 = c.CAD_DIR / "asm_quadrinator_v5.sc"
    out_canon = c.CAD_DIR / "asm_quadrinator_blockout.sc"
    zt = c.TOWER_Z_TOP  # 385.0

    import build_v75_wiring_cad as w75
    p_quad = build_asm_quad_corner_v5(c.CX_NOM, c.CY_NOM, z_lift_mm=0.0, include_hose=False, include_wiring=True, build_full_hose=True)
    p_shared_bolts = build_shared_fasteners_v5(seams=(0, 1, 2, 3), include_south_mani=True)
    p_central_wires = w75.build_central_wiring_v75()

    # Top WS7040 Blowers & BLDC Drivers seated cleanly on elevated Rev 5.2 flat manifold deck (`Z >= 389.6`, 0 Tie-Plate / Wire hits!)
    m_ws_n = th.rot_z_matrix(90.0, dx=24.3, dy=c.FRAME_OUT + 36.4, dz=th5.MANI_BLOWER_Z)
    m_ws_s = th.rot_z_matrix(-90.0, dx=-24.3, dy=-(c.FRAME_OUT + 36.4), dz=th5.MANI_BLOWER_Z)
    m_drv_n = th.rot_z_matrix(90.0, dx=-92.0, dy=c.FRAME_OUT + 20.0, dz=th5.MANI_DRIVER_Z)
    m_drv_s = th.rot_z_matrix(-90.0, dx=92.0, dy=-(c.FRAME_OUT + 20.0), dz=th5.MANI_DRIVER_Z)
    # Q1-Only Low-Chamber Arducam 1080p 120° USB UVC Bed AI Camera (Rev 7.2: Z=28 mm, +3.3 mm below LGantry@Z0, 100% unobstructed Layer 1!)
    m_arducam = _low_bedcam_matrix()
    clip_mats = th5.compute_cpap_clip_matrices_v73(c.CX_NOM, c.CY_NOM, z_lift_mm=0.0)

    # Rev 7.3 Dual-Mode Quick-Detach Spool System Transforms (2x East +X, 2x West -X -> 713x532 mm Prototyping Footprint!)
    spool_dock_cmds: List[sc.Cmd] = []
    for dlbl, sx_d, yc_d in [("E1", +1, +133.0), ("E2", +1, -133.0), ("W1", -1, +133.0), ("W2", -1, -133.0)]:
        deg_s = 0.0 if sx_d > 0 else 180.0
        m_dk = th.rot_z_matrix(deg_s, dx=sx_d * (c.FRAME_OUT + 0.05), dy=yc_d, dz=40.0)
        m_sp = th.rot_z_matrix(deg_s, dx=sx_d * (c.FRAME_OUT + 18.15), dy=yc_d, dz=40.0)
        spool_dock_cmds.extend([
            sc.insert_design(c.PARTS_DIR / "01_spool_dock_rail.sc", name=f"Spool_Dock_{dlbl}", parent=0, matrix=m_dk),
            sc.insert_design(c.PARTS_DIR / "01_spool_arm_qd.sc", name=f"Spool_Arm_QD_{dlbl}", parent=0, matrix=m_dk),
            sc.insert_design(c.PARTS_DIR / "00_ref_spool_1kg.sc", name=f"Ref_Spool_1kg_{dlbl}", parent=0, matrix=m_sp),
        ])

    cmds: List[sc.Cmd] = [
        sc.insert_design(p_quad, name="Quad_Q1_NE", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_quad, name="Quad_Q2_NW", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(p_quad, name="Quad_Q3_SW", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(p_quad, name="Quad_Q4_SE", parent=0, matrix=th.rot_z_matrix(270.0)),

        # Rev 7.3 8-Spoke Overhead Crown Dome (4 Corner + 4 Mid-Post Arches + Star Hub) + 4x Clear 4.5 mm PC Side Shear Panels!
        sc.insert_design(c.PARTS_DIR / "01_crown_center_hub.sc", name="Crown_Center_Hub", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_N", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_W", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_S", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_E", parent=0, matrix=th.rot_z_matrix(270.0)),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Side_Shear_Panel_N", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Side_Shear_Panel_W", parent=0, matrix=th.rot_z_matrix(90.0)),
        # Rev 7.6 R2 Hinged Lift-Off Front Clear PC Door (reuses IDENTICAL 02_panel_side_pc.sc SKU shifted dy=-3.90, dz=-1.50 -> +2.30 mm TieAngle & +2.15 mm M3x12 clear!)
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Front_Door_Panel_S", parent=0, matrix=th.rot_z_matrix(180.0, dy=-3.90, dz=-1.50)),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Side_Shear_Panel_E", parent=0, matrix=th.rot_z_matrix(270.0)),
        *[cmd for hi, z_h in enumerate([144.5, 272.5]) for cmd in [
            sc.insert_design(c.PARTS_DIR / "01_front_door_hinge_frame.sc", name=f"Front_Door_HingeFrame_{hi}", parent=0, matrix=th.rot_z_matrix(0.0, dz=z_h)),
            sc.insert_design(c.PARTS_DIR / "01_front_door_hinge_door.sc",  name=f"Front_Door_HingeLeaf_{hi}",  parent=0, matrix=th.rot_z_matrix(0.0, dz=z_h)),
            sc.insert_design(c.PARTS_DIR / "01_front_door_latch_frame.sc", name=f"Front_Door_LatchFrame_{hi}", parent=0, matrix=th.rot_z_matrix(0.0, dz=z_h)),
            sc.insert_design(c.PARTS_DIR / "01_front_door_handle.sc",      name=f"Front_Door_Handle_{hi}",     parent=0, matrix=th.rot_z_matrix(0.0, dz=z_h)),
        ]],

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
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q1", parent=0, matrix=clip_mats[0]),
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q2", parent=0, matrix=clip_mats[1]),
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q3", parent=0, matrix=clip_mats[2]),
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q4", parent=0, matrix=clip_mats[3]),
        sc.insert_design(c.PARTS_DIR / "01_bed_cam_mount.sc", name="Q1_BedCam_Mount", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_arducam_uvc.sc", name="Q1_Ref_Arducam_UVC", parent=0, matrix=m_arducam),
        # Rev 7.6 R3 Modular Skirt Accessory Plates (Q1 East-North IEC C14, Q4 South-East E-Stop + USB-A, Q2/Q3 Blanks) & Panel COTS HW!
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_iec_ac.sc",   name="Skirt_Plate_IEC_Q1",     parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_blank.sc",    name="Skirt_Plate_Blank_Q2",   parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_blank.sc",    name="Skirt_Plate_Blank_Q3",   parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_front_io.sc", name="Skirt_Plate_FrontIO_Q4", parent=0, matrix=th.rot_z_matrix(270.0)),
        sc.insert_design(c.PARTS_DIR / "00_ref_skirt_panel_hw.sc",   name="Ref_Skirt_Panel_HW",     parent=0),
        *spool_dock_cmds,
        sc.insert_design(p_central_wires, name="Central_Machine_Wiring", parent=0),
        sc.insert_design(p_shared_bolts, name="Shared_Machine_Fasteners", parent=0),
    ]
    sc.run_script(cmds, save_file=out_v5, force_overwrite=True)
    shutil.copy2(out_v5, out_canon)
    return out_v5


# ==============================================================================
# 6. ZERO-HIT B-REP INTERFERENCE & FULL 138x138x200 mm BUILD-VOLUME STROKE AUDIT!
# ==============================================================================

def _audit_interferences(sc_path: Path, label: str, thresh_mm3: float = 0.05) -> List[Dict]:
    real, checked = c.run_brep_interference(sc_path, thresh_mm3=thresh_mm3)
    print(f"  [{label}] {len(real)} B-Rep interference(s) > {thresh_mm3} mm³ (checked {checked} candidate pairs)", flush=True)
    for h in real[:15]:
        print(f"     HIT: {h.get('a')} <-> {h.get('b')} = {h.get('volume_mm3', 0):.2f} mm³ @ {h.get('center')}", flush=True)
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

    # 2. COMPLETE FULL 4-QUADRANT B-REP INTERFERENCE AUDIT ON ACTUAL `asm_quadrinator_v5.sc`!
    #    Audits ALL 4 Quadrants, ALL 4 PC Panels (N/E/S/W), ALL 4 QD Spool Arms + Spools, BOTH CPAP Manifolds/Blowers/Hoses/Clips,
    #    Bed Stack, Spider, Dual-PSU, Central Wiring, AND ALL Shared Bolts — ZERO omitted quadrants or panels! (`V75-CRIT-03` FIXED!)
    h_full_raw, checked_full = c.run_brep_interference(c.CAD_DIR / "asm_quadrinator_v5.sc", thresh_mm3=0.05)
    print(f"  [ACTUAL Full 4-Quadrant asm_quadrinator_v5.sc] {len(h_full_raw)} raw B-Rep interference(s) > 0.05 mm³ (checked {checked_full} candidate pairs)", flush=True)
    # Filter ONLY known Wonsmart vendor-STEP internal self-overlaps (both bodies carry vendor STEP `: 输入` suffix), NEVER cross-component hits!
    def _is_vendor_step_internal(h: Dict) -> bool:
        a, b = str(h.get("a", "")), str(h.get("b", ""))
        return (": 输入" in a) and (": 输入" in b)
    h_full = [h for h in h_full_raw if not _is_vendor_step_internal(h)]
    print(f"  [Full 4Q Cross-Component Hits] {len(h_full)} (excluded {len(h_full_raw) - len(h_full)} internal Wonsmart STEP self-overlaps)", flush=True)
    summary["full_4quad_hits"] = len(h_full)
    summary["full_4quad_details"] = h_full[:15]
    summary["full_4quad_checked_pairs"] = int(checked_full)
    summary["rev"] = "v0.7.6-R3"

    # 3. COMPLETE 10-POSE Full-3D Build-Volume Audit (ALL 8 Z=0/Z=200 Corners + 2x MID-STROKE Z=95 Poses!) in ISOLATED SCRATCH DIR!
    corners = [
        ("Z0_Inner_Crossover_(-10,-10)", -10.0, -10.0,   0.0),
        ("Z0_Outer_North_(-10,+128)",    -10.0, 128.0,   0.0),
        ("Z0_Outer_East_(+128,-10)",     128.0, -10.0,   0.0),
        ("Z0_Far_Corner_(+128,+128)",    128.0, 128.0,   0.0),
        ("Z95_MidStroke_Nominal_(51,51)", 51.0 - c.D_CROSS, 51.0 - c.D_CROSS, 95.0),
        ("Z95_MidStroke_Far_(+128,+128)",128.0, 128.0,  95.0),
        ("Z200_Inner_Cross_(-10,-10)",   -10.0, -10.0, 200.0),
        ("Z200_Outer_North_(-10,+128)",  -10.0, 128.0, 200.0),
        ("Z200_Outer_East_(+128,-10)",   128.0, -10.0, 200.0),
        ("Z200_Far_Corner_(+128,+128)",  128.0, 128.0, 200.0),
    ]
    stroke_res = {}
    tmp_p = c.CAD_DIR / "_tmp_stroke_audit.sc"
    orig_parts_dir = c.PARTS_DIR
    import tempfile
    scratch_parts = Path(tempfile.mkdtemp(prefix="_stroke_scratch_", dir=str(c.CAD_DIR)))
    shutil.copytree(orig_parts_dir, scratch_parts, dirs_exist_ok=True)
    try:
        c.PARTS_DIR = scratch_parts
        import build_v75_wiring_cad as w75
        p_wire_static = w75.build_quad_wiring_v75(out_path=scratch_parts / "03_wiring_static_q1.sc", include_static=True, include_moving=False)
        for cname, tx, ty, dz in corners:
            build_asm_quad_corner_v5(tx + c.D_CROSS, ty + c.D_CROSS, z_lift_mm=dz, include_hose=True, include_wiring=True, include_bed_cam=True, build_full_hose=True, only_q1_hose=True, static_wiring_cache=p_wire_static, out_path=tmp_p)
            hc = _audit_interferences(tmp_p, f"Volume+Hose+Wires {cname}")
            stroke_res[cname] = len(hc)
    finally:
        c.PARTS_DIR = orig_parts_dir
        tmp_p.unlink(missing_ok=True)
        shutil.rmtree(scratch_parts, ignore_errors=True)
    summary["stroke_6corner_hits"] = stroke_res

    (c.CAD_DIR / "v51_assembly_audit.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\nRev 5.1 Assembly Audit Summary:", json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    run_build_and_stroke_audit()
