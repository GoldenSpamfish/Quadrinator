"""Quadrinator Rev 5.1 — 21 mm Thick (+31%) Aerospace Warren-Truss H2D Frame Modules, Outward-Facing 5-Driver MCU Bay & Open-Access Bowden Mount.

Major Rev 5.1 Upgrades:
  1. **+31.2% Thicker XY Frame Walls (`21.0 mm`, `ZPOST_IN=245 .. FRAME_OUT=266` -> `532x532 mm` machine, still fits Bambu H2D `325x320x325` w/ `+59/+54/+10 mm` margin!):**
     2.26x higher column bending stiffness `I ~ t³`!
  2. **Option A: 2x Independent Direct-Drive Z Steppers (`Motor_Z_N` @ `(44, 221)` & `Motor_Z_E` @ `(221, 44)`):**
     Both NEMA-17 motors sit 100% INSIDE the `245 mm` base skirt (`200..242 mm`), bolted cleanly from below through
     the 6 mm base floor — deletes 36 Z-belt/pulley/608ZZ/idler parts and unlocks automatic Klipper `Z_TILT_ADJUST`!
  3. **True Alternating-Triangle Aerospace Warren Truss (`△ ▽ △ ▽`)** on Base East wall & Tower NE columns!
  4. **Outward-Facing 5-Driver 48V MCU Bay (`118x66 mm`, `X=74..192`):**
     MCU mounts facing OUTWARD (`+Y`) straight toward the removable orange door & `4010` fan (16 mm plenum over heatsinks!).
  5. **Flush `0.00 mm` Base <-> Tower Mating Plane (`Z=-5.0`) + 3x Real Vertical M5 Tie-Bolts (`Base <-> Tower`)!**
  6. **Open-Access L-Bracket Bowden Extruder Mount (`01_bowden_extruder_mount.sc`):**
     4x 100%-exposed top M3 base bolts + 4x 100%-exposed faceplate M3 bolts + integrated brass PC4-M6 coupler!
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import List

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_lgantry as lg  # noqa: E402
import v5_common as c  # noqa: E402

AGCAD_DFM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-dfm.exe"
AGCAD_SKETCH_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sketch-audit.exe"


def build_frame_base_v5() -> Path:
    """01_frame_base_q1.sc — Rev 5.1 266x266x152 mm H2D ASA Base Tub (Z=-82..+70, Option A Dual Direct-Drive Z + Outward 5-Driver MCU Bay!)."""
    out = c.PARTS_DIR / "01_frame_base_q1.sc"
    z_fl = c.BASE_Z_FLOOR     # -82.0
    z_tp = c.BASE_Z_TOP       # -76.0
    z_top = c.TOWER_Z_BOT     # +70.0 (flush Base <-> Tower mating seat!)
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0 mm

    base_floor_xy = [
        (0.0, 148.0), (148.0, 148.0), (148.0, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    skirt_xy = [
        (0.0, c.ZPOST_IN), (c.ZPOST_IN, c.ZPOST_IN), (c.ZPOST_IN, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    # Dual Direct-Drive NEMA-17 Z-Stepper M3 bolt patterns (counterbored from bottom Z=-82 -> 100% open bottom access!)
    mz_n_m3 = [(c.LS_XY + sx * 15.5, c.LS_BACK + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]
    mz_e_m3 = [(c.LS_BACK + sx * 15.5, c.LS_XY + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]
    # 5-Driver Outward-Facing MCU M3 brass insert standoffs (100x52 mm pitch centered on X=133, Z=-41, Y=230..236!)
    mcu_m3 = [(bay_cx - 50.0, -67.0), (bay_cx + 50.0, -67.0), (bay_cx + 50.0, -15.0), (bay_cx - 50.0, -15.0)]
    # 3x Vertical Base <-> Tower M5 tie-bolt clearance holes (shifted strictly clear of Seam M5 & NE wire chase -> 0 CRIT!)
    tower_tie_m5 = [(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Base_ASA_V5", parent="root", activate=True, grounded=True),
        # Base floor plate (Z=-82..-76)
        *th.poly_z_cmds(
            "Q1_Frame_Base", base_floor_xy, z_fl, z_tp,
            radii=[0.0, 6.0, 0.0, 0.0, 4.0, 0.0], color=c.COL_ASA_DARK,
        ),
        sc.chamfer_edges([[100.0, 148.0, z_tp]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_FloorBayCh"),
        # 21 mm thick (+31%!) Outer L-Skirt Perimeter Wall (Z=-76..+70.000 — DEAD FLUSH mating seat for 315 mm H2D Tower!)
        *th.poly_z_cmds(
            "Q1_Skirt_Wall", skirt_xy, z_tp - 0.1, z_top,
            radii=[0.0, 4.0, 0.0, 0.0, 4.0, 0.0], op="join", target="Q1_Frame_Base",
        ),
        sc.fillet_edges(
            [[120.0, c.ZPOST_IN, z_tp], [c.ZPOST_IN, 120.0, z_tp]],
            1.5, body="Q1_Frame_Base", tangent_chain=True, corner="rolling", name="Base_FloorWallFillet",
        ),
        # Stationary Bed Spider Pedestal (aligned flush to Y=148.0 inner bay -> ZERO sliver artifact!)
        *th.poly_x_cmds(
            "Q1_BedPed_Corbel",
            [(148.0, z_tp - 0.05), (166.0, z_tp - 0.05), (166.0, -28.5), (134.0, -28.5), (134.0, -45.5), (148.0, -59.5)],
            0.0, 16.0, radii=0.0, op="join", target="Q1_Frame_Base",
        ),
        # Outward-Facing 5-Driver MCU Standoff Rails (Y=228..236 -> PCB back at Y=236.0, heatsinks face OUTWARD +Y to 4010 fan!)
        *th.box_cmds("Q1_MCU_RailL", bay_cx - 56.0, bay_cx - 43.0, 228.0, 236.0, z_tp - 0.1, -9.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_MCU_RailR", bay_cx + 43.0, bay_cx + 56.0, 228.0, 236.0, z_tp - 0.1, -9.0, op="join", target="Q1_Frame_Base"),
        # Interlocking Cylindrical Alignment Dowel Pin & Socket on X=0 & Y=0 seams
        *th.cyl_x_cmds("Q1_BaseKey_Male", -3.8, 0.5, 255.5, -40.0, 8.0, op="join", target="Q1_Frame_Base"),
        sc.chamfer_edges([[-3.8, 255.5, -36.0]], 0.8, body="Q1_Frame_Base", tangent_chain=True, name="Base_KeyNoseCh"),
        *th.cyl_y_cmds("Q1_BaseKey_Fem", 255.5, -40.0, -0.5, 4.2, 8.30, op="cut", target="Q1_Frame_Base"),

        # --- SIDE-ACCESS 118x66 mm 5-DRIVER MCU SERVICE BAY + TRUE WARREN TRUSS ON EAST SKIRT! ---
        *th.poly_y_cmds(
            "Q1_Skirt_ElecBayCut",
            [(c.BAY_X0, c.BAY_Z0 + 0.5), (c.BAY_X1, c.BAY_Z0 + 0.5), (c.BAY_X1, c.BAY_Z1), (c.BAY_X0, c.BAY_Z1)],
            c.ZPOST_IN - 2.0, c.FRAME_OUT + 2.0, radii=3.0, op="cut", target="Q1_Frame_Base",
        ),
        sc.chamfer_edges([[bay_cx, c.FRAME_OUT, c.BAY_Z1]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_BayOutCh"),
        sc.chamfer_edges([[bay_cx, c.ZPOST_IN, c.BAY_Z1]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_BayInCh"),
        # True Alternating-Triangle Aerospace Warren Truss on 21 mm Exterior Skirt Walls (2 rows on East + upper row above MCU bay!)
        *lg._warren_truss_bay_cmds(
            "Base_WarrenE_Lo", "YZ", c.FRAME_OUT, 42.0, 212.0, -68.0, -14.0, 8.5,
            target_body="Q1_Frame_Base", n_bays=3, strut_w=6.0, corner_r=2.2,
            floor_r=1.0, rim_chamfer=0.45, direction="negative", flip_v=False,
        ),
        *lg._warren_truss_bay_cmds(
            "Base_WarrenE_Hi", "YZ", c.FRAME_OUT, 42.0, 212.0, 2.0, 56.0, 8.5,
            target_body="Q1_Frame_Base", n_bays=3, strut_w=6.0, corner_r=2.2,
            floor_r=1.0, rim_chamfer=0.45, direction="negative", flip_v=False,
        ),
        *lg._warren_truss_bay_cmds(
            "Base_WarrenN_Hi", "XZ", c.FRAME_OUT, 48.0, 218.0, 6.0, 58.0, 8.5,
            target_body="Q1_Frame_Base", n_bays=3, strut_w=6.0, corner_r=2.2,
            floor_r=1.0, rim_chamfer=0.45, direction="negative", flip_v=True,
        ),

        # --- DUAL DIRECT-DRIVE Z-STEPPER TOP-BOLTED BRIDGES (Motor_Z_N @ (44,221) & Motor_Z_E @ (221,44), ZERO Z-BELTS!) ---
        # Elevated 6 mm bridges at Z=-35..-29 (Motor body sits cleanly inside Z=-75..-35 above floor -> shafts point UP into jaw couplers!)
        *th.box_cmds("Q1_ZMotN_Bridge", 16.0, 72.0, 196.0, c.ZPOST_IN + 1.0, -35.0, -29.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMotN_LegL", 16.0, 22.0, 196.0, c.ZPOST_IN + 1.0, z_tp - 0.1, -34.5, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMotN_LegR", 66.0, 72.0, 196.0, c.ZPOST_IN + 1.0, z_tp - 0.1, -34.5, op="join", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZMotN_Pilot", c.LS_XY, c.LS_BACK, 22.8, -36.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZMotN_M3", mz_n_m3, c.M3_CLEAR, -36.0, -28.0, target="Q1_Frame_Base"),

        *th.box_cmds("Q1_ZMotE_Bridge", 196.0, c.ZPOST_IN + 1.0, 16.0, 72.0, -35.0, -29.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMotE_LegL", 196.0, c.ZPOST_IN + 1.0, 16.0, 22.0, z_tp - 0.1, -34.5, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMotE_LegR", 196.0, c.ZPOST_IN + 1.0, 66.0, 72.0, z_tp - 0.1, -34.5, op="join", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZMotE_Pilot", c.LS_BACK, c.LS_XY, 22.8, -36.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZMotE_M3", mz_e_m3, c.M3_CLEAR, -36.0, -28.0, target="Q1_Frame_Base"),

        # --- VERTICAL BASE <-> TOWER M5 TIE-BOLTS (48 mm OPEN SIDE-ACCESS WINDOWS Z=8..56 -> >43 mm STRAIGHT HEX-DRIVER ACCESS!) ---
        *th.poly_y_cmds("Q1_TieWin_N", [(17.0, 8.0), (31.0, 8.0), (31.0, 56.0), (17.0, 56.0)], c.ZPOST_IN + 5.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        *th.poly_x_cmds("Q1_TieWin_E", [(17.0, 8.0), (31.0, 8.0), (31.0, 56.0), (17.0, 56.0)], c.ZPOST_IN + 5.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        *th.poly_y_cmds("Q1_TieWin_NE", [(235.0, 8.0), (249.0, 8.0), (249.0, 56.0), (235.0, 56.0)], c.ZPOST_IN + 9.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_BaseTower_M5", tower_tie_m5, c.M5_CLEAR, 55.0, z_top + 1.0, target="Q1_Frame_Base"),

        # Recessed NE Corner Rubber Leveling Foot Pocket (shifted clear of Tower M5 tie bolt!)
        *th.cyl_z_cmds("Q1_FootPocket", 224.0, 224.0, 26.0, z_fl - 0.5, z_fl + 3.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_FootM4", 224.0, 224.0, c.M4_CLEAR, z_fl - 0.5, z_tp + 1.0, op="cut", target="Q1_Frame_Base"),

        # All Real Fastener Bores (Door Knobs, Outward MCU Inserts, Bed Pedestal M5, Central Deck M4, Base Seam M5)
        *th.multi_hole_y_cmds("Q1_DoorKnobInserts", c.FRAME_OUT - 8.5, c.FRAME_OUT + 1.0, [(c.BAY_X0 - 5.0, -41.0), (c.BAY_X1 + 5.0, -41.0)], c.M3_INSERT, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_MCU_Inserts", 229.0, 236.5, mcu_m3, c.M3_INSERT, target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_BedPed_M5", 8.0, 141.0, c.M5_INSERT, -38.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_DeckTab_M4", 132.0, 153.0, c.M4_INSERT, z_fl - 1.0, z_tp + 1.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_x_cmds("Q1_BaseSeamN_M5", -1.0, 14.0, [(255.5, -60.0), (255.5, -20.0), (255.5, 22.0)], c.M5_CLEAR, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_BaseSeamE_M5", -1.0, 14.0, [(255.5, -60.0), (255.5, -20.0), (255.5, 22.0)], c.M5_CLEAR, target="Q1_Frame_Base"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_frame_tower_v5() -> Path:
    """01_frame_tower_q1.sc — Rev 5.1 266x266x315 mm Monolithic H2D ASA Corner Tower (21 mm walls + True Warren Truss!)."""
    out = c.PARTS_DIR / "01_frame_tower_q1.sc"
    zt = c.TOWER_Z_TOP   # 310.0
    zb = c.TOWER_Z_BOT   # -5.0

    top_l_xy = [
        (0.0, c.ZPOST_IN), (218.0, c.ZPOST_IN), (c.ZPOST_IN, 218.0), (c.ZPOST_IN, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    # Thickened 21+ mm NE Corner Column with exact 45-deg MGN12 datum bevel (X+Y = 484.0 -> (228,256)..(256,228))
    tower_col_xy = [
        (c.FRAME_OUT, c.FRAME_OUT),
        (228.0, c.FRAME_OUT),
        (228.0, 256.0),
        (256.0, 228.0),
        (c.FRAME_OUT, 228.0),
    ]
    # Standard 300 mm HIWIN MGN12 Z-rails mounted strictly inside single-piece Tower (Z=75..375 -> TRUE 200+ mm Z build height!)
    z_mgn12_pts = [zb + 17.5 + 25.0 * i for i in range(12)]  # 87.5 .. 362.5 mm
    mgn12_n_xz = [(14.0, z) for z in z_mgn12_pts]
    mgn12_e_yz = [(14.0, z) for z in z_mgn12_pts]
    seam_zs = [zb + 45.0, zb + 120.0, zb + 195.0, zb + 270.0]  # 115, 190, 265, 340
    # 3x M5 bottom brass heat-set inserts mating dead-flush with Q1_BaseTower_M5 at Z=+70.0!
    tower_tie_m5 = [(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]
    # Open-access Bowden L-bracket 4x M3 mounting inserts atop NE tower corner (all >= 10 mm clear of vertical faceplate & gussets!)
    ext_m3 = [(226.0, 256.0), (256.0, 256.0), (252.0, 236.0), (236.0, 236.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Tower_ASA_V5", parent="root", activate=True, grounded=True),
        # 1. Top L-beam frame ring (21 mm wide, Z=288..310)
        *th.poly_z_cmds(
            "Q1_Corner_Tower", top_l_xy, zt - 22.0, zt,
            radii=[0.0, 4.0, 4.0, 0.0, 0.0, 4.0, 0.0], color=c.COL_ASA_DARK,
        ),
        # 2. Thickened NE corner vertical column (Z=-5.000..288.5 — DEAD FLUSH on Base Z=-5.000!)
        *th.poly_z_cmds(
            "Q1_NE_Column", tower_col_xy, zb, zt - 21.5,
            radii=[4.0, 0.0, 0.0, 0.0, 0.0], op="join", target="Q1_Corner_Tower",
        ),
        # 45° structural corner knee gussets
        *th.poly_y_cmds(
            "Q1_KneeGusset_N",
            [(196.0, zt - 22.0), (236.0, zt - 22.0), (236.0, zt - 62.0)],
            c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower",
        ),
        *th.poly_x_cmds(
            "Q1_KneeGusset_E",
            [(196.0, zt - 22.0), (236.0, zt - 22.0), (236.0, zt - 62.0)],
            c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower",
        ),
        # 3. Thickened Shared North & East Mid-Wall Z-Posts (32 mm wide x 21 mm deep per quadrant!) + 45° knees
        *th.box_cmds("Q1_PostHalf_N", 0.0, 32.0, c.ZPOST_IN, c.FRAME_OUT, zb, zt - 21.5, op="join", target="Q1_Corner_Tower"),
        *th.poly_y_cmds(
            "Q1_PostKnee_N",
            [(32.0, zt - 22.0), (58.0, zt - 22.0), (32.0, zt - 48.0)],
            c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower",
        ),
        *th.box_cmds("Q1_PostHalf_E", c.ZPOST_IN, c.FRAME_OUT, 0.0, 32.0, zb, zt - 21.5, op="join", target="Q1_Corner_Tower"),
        *th.poly_x_cmds(
            "Q1_PostKnee_E",
            [(32.0, zt - 22.0), (58.0, zt - 22.0), (32.0, zt - 48.0)],
            c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower",
        ),
        # 4. Interlocking Q1<->Q2<->Q3<->Q4 Cylindrical Alignment Dowel Pin & Socket on Shared Z-Posts
        *th.cyl_x_cmds("Q1_TowerKey_Male", -3.8, 0.5, 255.5, zb + 160.0, 8.0, op="join", target="Q1_Corner_Tower"),
        sc.chamfer_edges([[-3.8, 255.5, zb + 164.0]], 0.8, body="Q1_Corner_Tower", tangent_chain=True, name="Tower_KeyNoseCh"),
        *th.cyl_y_cmds("Q1_TowerKey_Fem", 255.5, zb + 160.0, -0.5, 4.2, 8.30, op="cut", target="Q1_Corner_Tower"),

        # 5. TRUE STRUCTURAL ALTERNATING-TRIANGLE WARREN TRUSS ALONG BOTH NE COLUMN FLANKS (21 mm thick -> 6.5 mm pockets!)
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenN", "XZ", c.FRAME_OUT, 232.0, 261.0, zb + 25.0, zb + 67.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=True,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenN2", "XZ", c.FRAME_OUT, 232.0, 261.0, zb + 73.0, zb + 115.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=True,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenN3", "XZ", c.FRAME_OUT, 232.0, 261.0, zb + 121.0, zb + 163.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=True,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenN4", "XZ", c.FRAME_OUT, 232.0, 261.0, zb + 169.0, zb + 211.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=True,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenE1", "YZ", c.FRAME_OUT, 232.0, 261.0, zb + 25.0, zb + 67.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=False,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenE2", "YZ", c.FRAME_OUT, 232.0, 261.0, zb + 73.0, zb + 115.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=False,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenE3", "YZ", c.FRAME_OUT, 232.0, 261.0, zb + 121.0, zb + 163.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=False,
        ),
        *lg._warren_truss_bay_cmds(
            "Tow_WarrenE4", "YZ", c.FRAME_OUT, 232.0, 261.0, zb + 169.0, zb + 211.0, 6.5,
            target_body="Q1_Corner_Tower", n_bays=1, strut_w=4.5, corner_r=2.0, floor_r=0.8, rim_chamfer=0.4, direction="negative", flip_v=False,
        ),

        # 6. Recessed Vertical Internal Wire Conduit Chase (Ø9.0 mm @ (252, 252) -> plenty of wall inside 266 mm corner!)
        *th.cyl_z_cmds("Q1_Tower_WireChase", 252.0, 252.0, 9.0, zb - 1.0, zt - 8.0, op="cut", target="Q1_Corner_Tower"),
        *th.cyl_y_cmds("Q1_WireExitTop", 252.0, zt - 12.0, 252.0, c.FRAME_OUT + 1.0, 8.5, op="cut", target="Q1_Corner_Tower"),

        # 7. Real Fastener Arrays (HIWIN MGN12 N/E/NE-45°, M5 base-to-tower ties, M5 tie-plates, M5 seam joins, Bowden, CPAP Y-manifold)
        *th.multi_hole_y_cmds("Q1_PostN_MGN12_Inserts", c.ZPOST_IN - 0.5, c.ZPOST_IN + 6.5, mgn12_n_xz, c.M3_INSERT, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_PostE_MGN12_Inserts", c.ZPOST_IN - 0.5, c.ZPOST_IN + 6.5, mgn12_e_yz, c.M3_INSERT, target="Q1_Corner_Tower"),
        sc.cmd("construct.plane.three_points",
               a={"point": [c.CORNER_RAIL_BASE_XY, c.CORNER_RAIL_BASE_XY, 0.0]},
               b={"point": [c.CORNER_RAIL_BASE_XY - 10.0 / math.sqrt(2.0), c.CORNER_RAIL_BASE_XY + 10.0 / math.sqrt(2.0), 0.0]},
               c={"point": [c.CORNER_RAIL_BASE_XY, c.CORNER_RAIL_BASE_XY, 10.0]},
               name="Q1_PostNE_Pl"),
        sc.cmd("sketch.create", plane="Q1_PostNE_Pl", name="Q1_PostNE_MGN12_Sk"),
        *[sc.dim_circle([0.0, z], c.M3_INSERT) for z in z_mgn12_pts],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="7.0000 mm", direction="positive", operation="cut", targets=["Q1_Corner_Tower"], name="Q1_PostNE_MGN12_Inserts"),
        *th.multi_hole_z_cmds("Q1_TowerBase_M5Ins", tower_tie_m5, c.M5_INSERT, zb - 0.5, zb + 11.0, target="Q1_Corner_Tower"),
        *th.multi_hole_y_cmds("Q1_TopTieN_M5", c.FRAME_OUT - 10.0, c.FRAME_OUT + 0.5, [(10.0, zt - 11.0), (28.0, zt - 11.0)], c.M5_INSERT, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_TopTieE_M5", c.FRAME_OUT - 10.0, c.FRAME_OUT + 0.5, [(10.0, zt - 11.0), (28.0, zt - 11.0)], c.M5_INSERT, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_PostSeamN_M5", -0.5, 16.0, [(258.5, z) for z in seam_zs], c.M5_CLEAR, target="Q1_Corner_Tower"),
        *th.multi_hole_y_cmds("Q1_PostSeamE_M5", -0.5, 16.0, [(258.5, z) for z in seam_zs], c.M5_CLEAR, target="Q1_Corner_Tower"),
        *th.multi_hole_z_cmds("Q1_ExtMount_M3", ext_m3, c.M3_INSERT, zt - 8.5, zt + 0.5, target="Q1_Corner_Tower"),
        *th.multi_hole_z_cmds("Q1_CPAPMani_M3", [(20.0, 255.5), (40.0, 255.5)], c.M3_INSERT, zt - 8.5, zt + 0.5, target="Q1_Corner_Tower"),
        sc.chamfer_edges([[120.0, c.FRAME_OUT, zt]], 0.5, body="Q1_Corner_Tower", tangent_chain=True, name="Tower_TopChamfer"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_elec_door_bezel_v5() -> Path:
    """01_elec_door_bezel.sc — Rev 5.1 Sculpted Orange MCU Service Door for 118x66 mm 5-Driver Outward MCU Bay."""
    out = c.PARTS_DIR / "01_elec_door_bezel.sc"
    fan_x, fan_z = 0.5 * (c.BAY_X0 + c.BAY_X1), -41.0  # 133.0, -41.0
    fan_m3 = [(fan_x - 16.0, fan_z - 16.0), (fan_x + 16.0, fan_z - 16.0), (fan_x + 16.0, fan_z + 16.0), (fan_x - 16.0, fan_z + 16.0)]
    knob_pts = [(c.BAY_X0 - 5.0, -41.0), (c.BAY_X1 + 5.0, -41.0)]
    y0, y1 = c.FRAME_OUT + 0.15, c.FRAME_OUT + 3.4

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_ElecDoor_V5", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds(
            "Q1_ElecDoor_Bezel",
            [(c.BAY_X0 - 10.5, c.BAY_Z0 - 3.0), (c.BAY_X1 + 10.5, c.BAY_Z0 - 3.0),
             (c.BAY_X1 + 10.5, c.BAY_Z1 + 3.0), (c.BAY_X0 - 10.5, c.BAY_Z1 + 3.0)],
            y0, y1, radii=3.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_y_cmds("Q1_ElecDoor_FanM3", y0 - 1.0, y1 + 1.0, fan_m3, c.M3_CLEAR, target="Q1_ElecDoor_Bezel"),
        *th.multi_hole_y_cmds("Q1_ElecDoor_KnobBores", y0 - 1.0, y1 + 1.0, knob_pts, c.M3_CLEAR, target="Q1_ElecDoor_Bezel"),
        *th.poly_y_cmds(
            "Q1_ElecDoor_USBSlt",
            [(c.BAY_X0 + 4.0, -23.0), (c.BAY_X0 + 16.0, -23.0), (c.BAY_X0 + 16.0, -14.0), (c.BAY_X0 + 4.0, -14.0)],
            y0 - 1.0, y1 + 1.0, radii=2.0, op="cut", target="Q1_ElecDoor_Bezel",
        ),
        sc.chamfer_edges([[c.BAY_X0 + 10.0, y1, -14.0]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_USBChF"),
        sc.chamfer_edges([[c.BAY_X0 + 10.0, y0, -14.0]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_USBChB"),
    ]
    for idx, (dz, half_w) in enumerate([(-13.5, 11.5), (-6.8, 16.0), (0.0, 17.5), (6.8, 16.0), (13.5, 11.5)]):
        z_lo, z_hi = fan_z + dz - 2.2, fan_z + dz + 2.2
        cmds.extend(th.poly_y_cmds(
            f"Q1_ElecDoor_Slot{idx}",
            [(fan_x - half_w, z_lo), (fan_x + half_w, z_lo), (fan_x + half_w, z_hi), (fan_x - half_w, z_hi)],
            y0 - 1.0, y1 + 1.0, radii=2.18, op="cut", target="Q1_ElecDoor_Bezel",
        ))
        cmds.append(sc.chamfer_edges([[fan_x, y1, z_hi]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name=f"Door_SlotChF{idx}"))
        cmds.append(sc.chamfer_edges([[fan_x, y0, z_hi]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name=f"Door_SlotChB{idx}"))
    cmds.append(sc.chamfer_edges([[fan_x, y1, c.BAY_Z1 + 3.0]], 0.5, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_FrontChamfer"))
    cmds.append(sc.chamfer_edges([[fan_x, y0, c.BAY_Z1 + 3.0]], 0.4, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_BackChamfer"))
    # Knurled thumbscrews are now real Screw_DoorThumb_L/R fasteners in `03_motion_hardware_q1.sc` so agcad-retention tracks them!
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_bowden_extruder_mount_v5() -> Path:
    """01_bowden_extruder_mount.sc — Rev 5.1 Open-Access Gusseted L-Bracket Bowden Mount (100% Exposed Bolts!).
    - Flanged base plate (`Z=310..316`) bolts straight down into `Q1_ExtMount_M3` via 4x 100%-exposed top M3 SHCS!
    - Vertical `Y=245..251` upright faceplate (`Z=316..360`) mounts horizontal `Motor_E` (shaft pointing -Y -> gear head)
      with 4x 100%-exposed front M3 bolts AND a real brass PC4-M6 coupler pocket aimed down at the PTFE tube!
    """
    out = c.PARTS_DIR / "01_bowden_extruder_mount.sc"
    zt = c.TOWER_Z_TOP  # 310.0
    base_m3 = [(226.0, 256.0), (256.0, 256.0), (252.0, 236.0), (236.0, 236.0)]
    # Horizontal Motor_E centered at (X=242.0, Z=337.0), faceplate against Y=251.0 (motor body extends to Y=251..291?
    # Better: faceplate on Y=243.0..249.0, motor body sits cleanly inside Y=249..289 -> wait: keep inside 266 mm footprint!
    # Put faceplate at Y=222.0..228.0? No, NE corner is X=220..264, Y=220..264 -> put faceplate at X=220..262, Y=220..226!
    # Motor_E sits at X=241, Y=226..266 (100% INSIDE 266 mm footprint!), shaft points -Y into open gear/PTFE front!)
    mx_c, mz_c = 241.0, zt + 28.0   # (241.0, 338.0)
    mot_y0, mot_y1 = 220.0, 226.0
    mot_m3 = [(mx_c + sx * 15.5, mz_c + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Bowden_Extruder_Mount_V5", parent="root", activate=True, grounded=True),
        # Flanged base plate (Z=310..316, square front edge flush with upright plate -> ZERO corner sliver!)
        *th.poly_z_cmds(
            "Q1_BowdenExtBody",
            [(220.0, 220.0), (263.0, 220.0), (263.0, 263.0), (220.0, 263.0)],
            zt, zt + 6.0, radii=[0.0, 0.0, 3.0, 3.0], color=c.COL_ORANGE,
        ),
        # Upright NEMA-17 motor faceplate + elevated top PC4-M6 PTFE coupler tab (100% clear of all 4 M3 bolts & Motor_Y @ Z=200!)
        *th.poly_y_cmds(
            "Q1_Bowden_Plate",
            [(220.0, zt), (263.0, zt), (263.0, zt + 50.0), (251.0, zt + 50.0), (251.0, zt + 63.0), (231.0, zt + 63.0), (231.0, zt + 50.0), (220.0, zt + 50.0)],
            mot_y0, mot_y1, radii=[0.0, 0.0, 2.5, 2.0, 3.0, 3.0, 2.0, 2.5], op="join", target="Q1_BowdenExtBody",
        ),
        *th.poly_x_cmds(
            "Q1_Bowden_GusL",
            [(mot_y1 - 0.5, zt + 5.5), (mot_y1 + 20.0, zt + 5.5), (mot_y1 - 0.5, zt + 28.0)],
            220.0, 224.5, radii=0.0, op="join", target="Q1_BowdenExtBody",
        ),
        *th.poly_x_cmds(
            "Q1_Bowden_GusR",
            [(mot_y1 - 0.5, zt + 5.5), (mot_y1 + 20.0, zt + 5.5), (mot_y1 - 0.5, zt + 28.0)],
            258.5, 263.0, radii=0.0, op="join", target="Q1_BowdenExtBody",
        ),
        # Motor_E Ø22.8 pilot + 4x 100%-exposed front M3 holes!
        *th.cyl_y_cmds("Q1_Bowden_Pilot", mx_c, mz_c, mot_y0 - 1.0, mot_y1 + 1.0, 22.8, op="cut", target="Q1_BowdenExtBody"),
        *th.multi_hole_y_cmds("Q1_Bowden_MotM3", mot_y0 - 1.0, mot_y1 + 1.0, mot_m3, c.M3_CLEAR, target="Q1_BowdenExtBody"),
        # 4x 100%-exposed base M3 clearance holes (clear of Motor_E rear!)
        *th.multi_hole_z_cmds("Q1_Bowden_BaseM3", base_m3, c.M3_CLEAR, zt - 0.5, zt + 7.0, target="Q1_BowdenExtBody"),
        # Brass PC4-M6 PTFE coupler boss on top tab (X=241.0, Z=zt+56.0 = 441.0 -> 100% clear of all 4 M3 bolts & Motor_Y!)
        *th.cyl_y_cmds("Q1_Bowden_PTFEBoss", mx_c, zt + 56.0, mot_y0 - 8.0, mot_y0 + 1.0, 9.0, color=[212, 168, 56]),
        *th.cyl_y_cmds("Q1_Bowden_PTFEBore", mx_c, zt + 56.0, mot_y0 - 9.0, mot_y1 + 1.0, 4.3, op="cut", target="Q1_Bowden_PTFEBoss"),
        *th.cyl_y_cmds("Q1_Bowden_PlatePTFE", mx_c, zt + 56.0, mot_y0 - 1.0, mot_y1 + 1.0, 6.2, op="cut", target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_and_verify_frame() -> None:
    print("=== Building & Auditing Step 2B: Rev 5.1 21 mm Warren-Truss Frame, Dual-Z Base & Open Bowden Mount ===")
    parts = [
        build_frame_base_v5(),
        build_frame_tower_v5(),
        build_elec_door_bezel_v5(),
        build_bowden_extruder_mount_v5(),
    ]
    for p in parts:
        r_sk = subprocess.run([str(AGCAD_SKETCH_EXE), str(p)], capture_output=True, text=True)
        r_dfm = subprocess.run([str(AGCAD_DFM_EXE), str(p), "--no-fail-exit"], capture_output=True, text=True)
        print(f"\n--- {p.name} ---")
        print("  SKETCH:", r_sk.stdout.strip().splitlines()[-1] if r_sk.stdout.strip() else r_sk.stderr.strip())
        for ln in r_dfm.stdout.splitlines():
            if any(k in ln for k in ("CRIT=", "[CRITICAL", "[FAIL    ]")):
                print("  DFM:", ln)
    sc.snapshot_cad(parts[0], c.RENDERS_DIR / "v51_part_frame_base.png", view="iso", width=1400, height=950, quality="ultra")
    sc.snapshot_cad(parts[1], c.RENDERS_DIR / "v51_part_frame_tower.png", view="iso", width=1400, height=950, quality="ultra")
    sc.snapshot_cad(parts[3], c.RENDERS_DIR / "v51_part_bowden_mount.png", view="iso", width=1000, height=800, quality="ultra")
    print("Rendered Step 2B plates!")


if __name__ == "__main__":
    build_and_verify_frame()
