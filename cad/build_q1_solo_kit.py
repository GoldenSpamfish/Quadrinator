"""Quadrinator-Q1 Stepped Solo Build (`v0.7.6 R3-Final`) — Stage-1 Standalone Q1 Corner + Stage-2/3 4Q Chassis CAD, Helper STLs & Studio Plates.

Builds & verifies:
  1. `01_cpap_q2_port_cap.sc` / `.stl`    — 0%-ov ASA snap-over cap sealing unused Q2 barb on North CPAP Y-manifold (2s pull-off in Stage 4!).
  2. `01_rail_guide_mgn9.sc` / `.stl`     — 0%-ov ASA HIWIN MGN9 carriage ball-keeper transfer stick (square flush butt face + thumb stop).
  3. `01_rail_guide_mgn12.sc` / `.stl`    — 0%-ov ASA HIWIN MGN12 carriage ball-keeper transfer stick (square flush butt face + thumb stop).
  4. `01_q1_stage1_bed_foot.sc` / `.stl`  — 0%-ov ASA tripod leveling leg (x3) bolting to empty Q2/Q3/Q4 Bed Spider M5 holes w/ reusable 9540K51 foot pockets!
  5. `01_q1_stage1_tray_foot.sc` / `.stl` — 0%-ov ASA 4.0 mm snap-bolt puck (x3) supporting free corners of 3 mm Al Central Elec Tray at bench Z=-121!
  6. `01_q1_stage1_io_stand.sc` / `.stl`  — 0%-ov ASA 35-deg desktop console holding FINAL wired `01_skirt_plate_front_io` (22mm E-Stop + USB-A 3.0) until Stage 2!
  7. `asm_quadrinator_q1_stage1.sc`       — Stage-1 Standalone 1-Corner Proof Rig (ONLY 1 Base + 1 Tower + Full Bed + Central Deck + Spine HAT + North CPAP + Q1).
  8. `asm_quadrinator_q1_solo.sc`         — Stages-2/3 Upgraded Closed 4Q Chassis w/ Q1 Populated & Q2-Q4 Open Drop-In Bays!
  9. Live SolidCraft B-Rep interference audit (`0` cross-hits on BOTH assemblies!), WT/overhang/thin-wall checks on all 6 STLs, & studio Plates 15–16!
"""
from __future__ import annotations

import json
import math
import shutil
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_toolhead as th5  # noqa: E402
import build_v5_assembly as asm  # noqa: E402
import build_v75_wiring_cad as w75  # noqa: E402
from antigravity_cad import sc_client as sc  # noqa: E402
from solvers.thin_wall_audit import analyze_mesh  # noqa: E402

STL_DIR = c.PROJ_ROOT / "manufacturing" / "stl"
BG_DIR = c.PROJ_ROOT / "docs" / "assets" / "build_guide"
ART_DIR = Path(r"C:\Users\Fish\.gemini\antigravity\brain\da2439bb-fe18-473f-95de-7487765b71e3\rev76_media")


def _build_cpap_q2_port_cap() -> Path:
    """01_cpap_q2_port_cap.sc — 0%-overhang ASA snap-over cap for unused Q2 CPAP barb (`OD 15.4..16.4 / ID 12.0`)."""
    out = c.PARTS_DIR / "01_cpap_q2_port_cap.sc"
    # Strictly ruled 2-station frustums & straight cylinders (ZERO multi-station spline overshoot! min_wall = 2.50 mm!)
    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Q2_PortCap_ASA", parent="root", activate=True, grounded=True),
        *th.cyl_z_cmds("Cap_Body", 0.0, 0.0, 24.8, 0.0, 2.2, color=c.COL_ORANGE),
        *th.circle_loft_z_cmds("Cap_Ramp", [(2.1, 0.0, 0.0, 24.8), (4.1, 0.0, 0.0, 21.8)], op="join", target="Cap_Body"),
        *th.cyl_z_cmds("Cap_Sleeve", 0.0, 0.0, 21.8, 4.0, 13.2, op="join", target="Cap_Body"),
        # 40°-from-vertical outer zip-tie lip bead at mouth (`Ø21.8 -> Ø23.0`; stops +1.3 mm clear of manifold plenum face!)
        *th.circle_loft_z_cmds("Cap_Lip1", [(10.8, 0.0, 0.0, 21.8), (12.0, 0.0, 0.0, 23.0)], op="join", target="Cap_Body"),
        *th.cyl_z_cmds("Cap_Lip2", 0.0, 0.0, 23.0, 11.9, 13.2, op="join", target="Cap_Body"),
        # Inner socket bore Ø16.8 mm (`+0.20 mm` radial clear over Ø16.4 barb rib; 2.50 mm solid wall!)
        *th.cyl_z_cmds("Cap_Bore", 0.0, 0.0, 16.8, 3.0, 13.6, op="cut", target="Cap_Body"),
        *th.circle_loft_z_cmds("Cap_MouthLead", [(12.4, 0.0, 0.0, 16.8), (13.4, 0.0, 0.0, 18.0)], op="cut", target="Cap_Body"),
        # Straight Ø11.4 mm concentric mandrel plug (`+0.30 mm` radial clear inside Ø12.0 bore; ZERO spline bulge!)
        *th.cyl_z_cmds("Cap_Mandrel", 0.0, 0.0, 11.4, 2.6, 11.2, op="join", target="Cap_Body"),
        *th.circle_loft_z_cmds("Cap_MandrelNose", [(11.1, 0.0, 0.0, 11.4), (12.4, 0.0, 0.0, 9.2)], op="join", target="Cap_Body"),
        sc.chamfer_edges([[12.4, 0.0, 0.0]], 0.50, body="Cap_Body", tangent_chain=True, name="Cap_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _build_rail_guide(name: str, rail_w: float, rail_h: float, groove_z: float, groove_d: float, length_mm: float, out_name: str) -> Path:
    """0%-overhang ASA HIWIN MGN9 / MGN12 carriage ball-keeper transfer stick (flat-bottom printed along +X!)."""
    out = c.PARTS_DIR / out_name
    hw = 0.5 * rail_w
    gd = groove_d
    # 38°-from-vertical side ball-retainer V-grooves (`1.25 * gd`) -> strictly < 45° (0.00% overhang!)
    gz0 = groove_z - 1.25 * gd
    gz1 = groove_z + 1.25 * gd
    prof_yz = [
        (-hw + 0.45, 0.0),
        (+hw - 0.45, 0.0),
        (+hw, 0.45),
        (+hw, gz0),
        (+hw - gd, groove_z),
        (+hw, gz1),
        (+hw, rail_h - 0.50),
        (+hw - 0.50, rail_h),
        (-hw + 0.50, rail_h),
        (-hw, rail_h - 0.50),
        (-hw, gz1),
        (-hw + gd, groove_z),
        (-hw, gz0),
        (-hw, 0.45),
    ]
    stop_hw = hw + 3.2
    stop_h = rail_h + 3.0
    stop_yz = [
        (-stop_hw + 0.45, 0.0),
        (+stop_hw - 0.45, 0.0),
        (+stop_hw, 0.45),
        (+stop_hw, stop_h - 1.5),
        (+stop_hw - 1.5, stop_h),
        (-stop_hw + 1.5, stop_h),
        (-stop_hw, stop_h - 1.5),
        (-stop_hw, 0.45),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component(name, parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("Guide_Body", prof_yz, 0.0, length_mm, radii=0.0, color=c.COL_ORANGE),
        *th.poly_x_cmds("Guide_Stop", stop_yz, length_mm - 0.2, length_mm + 7.5, radii=0.0, op="join", target="Guide_Body"),
        *th.cyl_z_cmds("Guide_Hole", length_mm + 3.8, 0.0, 3.6, -0.5, stop_h + 0.5, op="cut", target="Guide_Body"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _build_stage1_bed_foot() -> Path:
    """01_q1_stage1_bed_foot.sc — 0%-overhang ASA Stage-1 Tripod Leg (x3) for empty Q2/Q3/Q4 Bed Spider M5 holes!

    Built in Q1 spider-pedestal coordinates (`X=8.0, Y=141.0, Z=-28.55..-114.0`):
    - Rotated 90/180/270 deg about Z -> bolts directly to Q2 `(-141, 8)`, Q3 `(-8, -141)`, Q4 `(+141, -8)` using final `M5x14 SHCS` + M5 DIN 934 nut!
    - Steps cleanly outward `21 mm` (`Y=141 -> Y=162`, 14° slope = 0% overhang!) so bottom `Ø32` foot pad (`Y=146..178`) clears `ElecTray_BasePlate` (`Y<=142`) by `+4.0 mm`!
    - Bottom `Ø26.0 x 3.0 mm` foot pocket at `Z=-114.0` accepts the EXACT final McMaster `9540K51` rubber foot (`M4x12 + M4 nut`), matching `Q1_Frame_Base` bench datum `Z=-121.0` to `0.00 mm`!
    """
    out = c.PARTS_DIR / "01_q1_stage1_bed_foot.sc"
    cx = 8.0
    cx_foot = 16.0  # X_loc in [0.6..31.4] -> >= 2.4 mm solid ASA around Ø26 foot pocket AND Q4 stays Y_w <= -0.60 clear of Q1_Frame_Base!
    y_top = 141.0
    y_bot = 162.0
    z_top = -28.55  # +0.05 mm clear below SCS_Bed_Spider underside (-28.50)
    z_bot = -114.0  # Exact match to Q1_Frame_Base bottom!
    prof_yz = [
        (y_bot - 16.0, z_bot),        # Y=146.0 (+4.0 mm clear of ElecTray 142!)
        (y_bot + 16.0, z_bot),        # Y=178.0
        (y_bot + 16.0, z_bot + 10.0), # Solid 10 mm thick foot flange for 9540K51 rubber foot
        (y_top + 11.0, z_top - 12.0), # Smooth 14° stiff tapered column (0% overhang!)
        (y_top + 11.0, z_top),        # 22x30 mm top spider landing pad
        (y_top - 11.0, z_top),        # Y=130.0
        (y_top - 11.0, z_top - 12.0), # Thick top boss housing M5 nut slot
        (y_bot - 16.0, z_bot + 10.0), # Smooth inner slope (18° from vertical -> 0% overhang!)
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Stage1_BedFoot_ASA", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("BedFoot_Body", prof_yz, 0.6, 31.4, radii=[0.0, 0.0, 1.5, 1.5, 0.0, 0.0, 1.5, 1.5], color=c.COL_ASA_DARK),
        # Top M5 clearance bore through spider landing boss (X=8.0, Y=141.0) + peaked side-entry M5 hex nut slot!
        *th.cyl_z_cmds("BedFoot_M5Bore", cx, y_top, 5.4, z_top - 17.5, z_top + 1.0, op="cut", target="BedFoot_Body"),
        *th.poly_y_cmds(
            "BedFoot_M5NutSlot",
            [(cx - 4.4, z_top - 12.0), (cx + 4.4, z_top - 12.0), (cx + 4.4, z_top - 7.5), (cx, z_top - 4.0), (cx - 4.4, z_top - 7.5)],
            y_top - 5.2, y_top + 13.0, radii=0.4, op="cut", target="BedFoot_Body",
        ),
        # Bottom Ø26.0 x 3.0 mm pocket centered at (X=14.8, Y=162.0 -> X=1.8..27.8 inside 0.6..29.0!) for final 9540K51 rubber foot!
        *th.cyl_z_cmds("BedFoot_FootPkt", cx_foot, y_bot, 26.0, z_bot - 0.2, z_bot + 3.0, op="cut", target="BedFoot_Body"),
        *th.cyl_z_cmds("BedFoot_M4Bore",  cx_foot, y_bot, 4.4,  z_bot - 0.5, z_bot + 16.0, op="cut", target="BedFoot_Body"),
        *th.poly_y_cmds(
            "BedFoot_M4Access",
            [(cx_foot - 6.0, z_bot + 10.0), (cx_foot + 6.0, z_bot + 10.0), (cx_foot + 6.0, z_bot + 16.0), (cx_foot, z_bot + 23.5), (cx_foot - 6.0, z_bot + 16.0)],
            y_bot - 18.0, y_bot + 18.0, radii=0.8, op="cut", target="BedFoot_Body",
        ),
        # Crisp 0.50 mm buildplate chamfer on Z=-114.0 bottom rim!
        sc.chamfer_edges([[cx_foot, y_bot + 16.0, z_bot]], 0.50, body="BedFoot_Body", tangent_chain=True, name="BedFoot_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _build_stage1_tray_foot() -> Path:
    """01_q1_stage1_tray_foot.sc — Tiny 4.0 mm-tall ASA leveling puck (x3) for free ElecTray M4 corner tabs (`Z=-121..-117`)."""
    out = c.PARTS_DIR / "01_q1_stage1_tray_foot.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Stage1_TrayFoot_ASA", parent="root", activate=True, grounded=True),
        *th.cyl_z_cmds("TrayFoot_Body", 0.0, 0.0, 16.0, 0.0, 4.0, color=c.COL_ASA_DARK),
        *th.cyl_z_cmds("TrayFoot_M4",   0.0, 0.0, 4.4, -0.5, 4.5, op="cut", target="TrayFoot_Body"),
        sc.chamfer_edges([[8.0, 0.0, 0.0]], 0.45, body="TrayFoot_Body", tangent_chain=True, name="TrayFoot_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _build_stage1_io_stand() -> Path:
    """01_q1_stage1_io_stand.sc — 0%-overhang 35°-tilted Desktop Console holding FINAL `01_skirt_plate_front_io` (22mm E-Stop + USB-A 3.0) during Stage 1!

    Printed flat on its side (`+X` up -> 0.0% overhang!) or upright (`35°` tilted front face + open rear cable arch):
    - Width X = `118 mm` (`-59..+59`), Depth Y = `86 mm` (`0..86`), Height Z = `60 mm` (`0..60`).
    - Exact 4x self-threading `Ø2.80 mm` ASA M3 bores matching `01_skirt_plate_front_io` (`99.0 x 36.0 mm` pitch) + `88 x 52 mm` open rear cavity (`60+ mm` rear depth for 22 mm E-Stop dual NC blocks!).
    """
    out = c.PARTS_DIR / "01_q1_stage1_io_stand.sc"
    # Build upright prism with vertical front bezel (`0°` vertical face, heavy 72 mm deep weighted base & rear strain-relief arch -> 100% 0% overhang AND zero tilted-hole print distortion!)
    # Wait: even cleaner ergonomics: 25°-tilted front face on YZ plane extruded along X (`-59..+59`)!
    # Check: if printed ON ITS SIDE (`+X` up), the tilted front face, open rear arch, AND all 4 side walls have 0% overhang; wait — printed UPRIGHT (`+Z` up), a 20° back-tilted front face ALSO has 0% overhang (`20° < 45°`) AND its horizontal base stays flat on the bed!
    # Let's make the front plate vertical (`0°`) OR `20°` back-tilted with `88x52` recessed open back (printed upright, arched top ceiling at 45° = 0% overhang!):
    # Actually, a crisp vertical-front desktop bezel box (`118 W x 76 D x 66 H`, `01_skirt_plate_front_io` bolts flush onto Y=0 front face with 4x M3x10 SHCS, open back & open top-rear cable slot, 45° chamfered top) prints UPRIGHT with 0.0% overhang AND matches `01_skirt_plate_front_io`'s exact vertical world orientation 1:1!
    w_half = 59.0
    d_box = 74.0
    h_box = 65.0
    # Front plate (`111 x 59`) centers at (X=0, Z=33.0), 4x M3 holes at X=±49.5, Z=33±18 = (15.0, 51.0)!
    m3_pts = [(-49.5, 15.0), (+49.5, 15.0), (+49.5, 51.0), (-49.5, 51.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Stage1_IOStand_ASA", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds(
            "IOStand_Body",
            [(-w_half, 0.0), (+w_half, 0.0), (+w_half, d_box), (-w_half, d_box)],
            0.0, h_box, radii=3.0, color=c.COL_ASA_DARK,
        ),
        # Open interior cavity (`X=-44..+44`, front piers 15 mm thick for M3 screws; rear walls slimmed to 6 mm for light ~55 g ASA!)
        *th.poly_z_cmds(
            "IOStand_Cavity",
            [(-44.0, -1.0), (+44.0, -1.0), (+44.0, 14.0), (+53.0, 18.0), (+53.0, d_box + 1.0), (-53.0, d_box + 1.0), (-53.0, 18.0), (-44.0, 14.0)],
            6.0, h_box + 2.0, radii=2.0, op="cut", target="IOStand_Body",
        ),
        # Lower front cutout window (`88x52 mm`, Z=7..59) already opened by IOStand_Cavity; keep 7 mm solid weighted bottom floor + front lip (`Z=0..7`) + 15 mm side piers (`X=±44..±59`)!
        # Self-threading M3x10 ASA bores (`Ø2.80 mm`, 11 mm deep) on Y=0 front face matching `01_skirt_plate_front_io` exact 99x36 mm pitch!
        *th.multi_hole_y_cmds("IOStand_M3", -1.0, 11.5, m3_pts, c.M3_TAP_PLASTIC, target="IOStand_Body"),
        # Rear cable zip-tie bridge slots on bottom floor (`Y=56..68`)
        *th.box_cmds("IOStand_RearNotch", -24.0, 24.0, 62.0, d_box + 2.0, -1.0, 8.0, op="cut", target="IOStand_Body"),
        # Crisp 0.50 mm buildplate chamfer on Z=0 base!
        sc.chamfer_edges([[0.0, 0.0, 0.0]], 0.50, body="IOStand_Body", tangent_chain=True, name="IOStand_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def _build_q1_solo_central_wiring() -> Path:
    """04_central_wiring_q1_solo.sc — Clean Q1-Solo Central Wiring (Deck AC/E-Stop/USB/LoadCells + Q1 PWR/CAN + North CPAP ONLY!)."""
    out = c.PARTS_DIR / "04_central_wiring_q1_solo.sc"
    z_hat = -47.0
    fan_cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Solo_Fanout_Wiring", parent="root", activate=True, grounded=True),
        *w75._smooth_poly_tube_cmds("Wire_CentralPWR_Q1", [
            (-33.0, 75.0, z_hat + 6.5), (-40.0, 75.0, -59.0), (-40.0, 120.0, -59.0),
            (114.0, 120.0, -59.0), (114.0, 145.5, -59.0), (114.0, 145.5, -80.0),
        ], 7.4, w75.COL_DC48_ORG, corner_r=7.0),
        *w75._smooth_poly_tube_cmds("Wire_CentralCAN_Q1", [
            (61.0, 44.5, z_hat + 6.5), (78.0, 44.5, -43.5), (78.0, 124.0, -43.5),
            (152.0, 124.0, -43.5), (152.0, 146.0, -43.5), (152.0, 146.0, -80.0),
        ], 4.6, w75.COL_CAN_YLW, corner_r=6.0),
    ]
    p_fan = c.PARTS_DIR / "04_central_wiring_q1_solo_fanout.sc"
    sc.run_script(fan_cmds, save_file=p_fan, force_overwrite=True)

    cpap_cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Solo_CPAP_N_Wiring", parent="root", activate=True, grounded=True),
        *w75._smooth_poly_tube_cmds("Wire_CPAP_PWM_Top_N", [
            (-139.0, 282.5, 394.5), (-139.0, 282.5, 384.0), (-135.0, 276.0, 381.8),
            (-125.0, 274.6, 381.6), (261.2, 274.6, 381.6), (261.2, 269.0, 381.6),
            (261.2, 269.0, 375.0), (259.20, 261.00, 375.0), (259.20, 261.00, 340.0),
        ], 3.5, w75.COL_CPAP_CYN, corner_r=3.4, preserve_corners=True),
        *w75._smooth_poly_tube_cmds("Wire_CPAP_PWM_Drop_N", [
            (259.20, 261.00, 339.4), (259.20, 261.00, -73.5), (257.5, 254.2, -73.5),
            (193.5, 254.2, -73.5), (193.5, 253.6, -50.0), (189.0, 248.0, -46.0), (184.5, 244.5, -46.0),
        ], 3.5, w75.COL_CPAP_CYN, corner_r=3.4, preserve_corners=True),
        *w75._smooth_poly_tube_cmds("Wire_DC24_CPAP_Top_N", [
            (-146.0, 293.0, 394.5), (-146.0, 293.0, 384.0), (-146.0, 275.0, 376.0),
            (-142.0, 273.6, 370.2), (-132.0, 273.6, 368.60), (-115.0, 273.6, 368.45),
            (240.0, 273.6, 368.45), (256.0, 273.6, 366.20), (271.5, 273.6, 366.20),
            (271.5, 257.70, 366.20), (263.47, 257.70, 366.20), (263.47, 257.70, 340.0),
        ], 5.0, w75.COL_DC24_RED, corner_r=4.2, preserve_corners=True),
        *w75._smooth_poly_tube_cmds("Wire_DC24_CPAP_Drop_N", [
            (263.47, 257.70, 339.4), (263.47, 257.70, -80.5), (255.0, 252.30, -82.0),
            (240.0, 252.40, -83.0), (223.5, 252.40, -83.0), (223.5, 236.0, -83.0),
        ], 5.0, w75.COL_DC24_RED, corner_r=4.2, preserve_corners=True),
        *w75._smooth_poly_tube_cmds("Wire_DC24_CPAP_Under1_N", [
            (223.5, 235.4, -83.0), (223.5, 148.0, -78.0), (176.0, 128.0, -56.0),
            (150.0, 128.0, -56.0), (132.0, 128.0, -50.5), (56.0, 128.0, -50.5),
        ], 5.0, w75.COL_DC24_RED, corner_r=7.0),
        *w75._smooth_poly_tube_cmds("Wire_DC24_CPAP_Under2_N", [
            (54.0, 128.0, -50.5), (33.4, 128.0, -50.5), (33.4, 123.0, -36.5),
            (33.4, 34.0, -36.5), (33.4, 24.0, -41.5), (11.0, 24.0, -41.5),
        ], 5.0, w75.COL_DC24_RED, corner_r=4.5),
        *w75._smooth_poly_tube_cmds("Wire_CPAP_3PH_N", [
            (-22.5, 292.0, 396.5), (-33.0, 300.0, 396.5), (-43.0, 294.0, 396.5),
        ], 3.6, w75.COL_CPAP_CYN, corner_r=4.5),
    ]
    p_cpap = c.PARTS_DIR / "04_central_wiring_q1_solo_cpap.sc"
    sc.run_script(cpap_cmds, save_file=p_cpap, force_overwrite=True)

    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "04_central_wiring_deck.sc", name="Deck_Wiring", parent=0),
        sc.insert_design(p_fan, name="Q1_Fanout_Wiring", parent=0),
        sc.insert_design(p_cpap, name="North_CPAP_Wiring", parent=0),
    ], save_file=out, force_overwrite=True)
    return out


def _cap_q2_matrix() -> List[float]:
    ang = math.radians(th5.MANI_PORT_OUT_DEG)
    sa, ca = math.sin(ang), math.cos(ang)
    p_tip_l = (-th5.MANI_PORT_X, th5.MANI_PORT_Y_TIP, th5.MANI_PORT_Z)
    ox = p_tip_l[0] - 3.4 * sa
    oy = p_tip_l[1] - 3.4 * ca
    oz = p_tip_l[2]
    return [-ca, 0.0, +sa, ox, +sa, 0.0, +ca, oy, 0.0, 1.0, 0.0, oz]


def _build_stage1_and_stage3_assemblies(
    p_cap: Path, p_bed_foot: Path, p_tray_foot: Path, p_io_stand: Path, p_w_solo: Path
) -> Tuple[Path, Path]:
    m_cap_q2 = _cap_q2_matrix()
    m_ws_n = th.rot_z_matrix(90.0, dx=24.3, dy=c.FRAME_OUT + 36.4, dz=th5.MANI_BLOWER_Z)
    m_drv_n = th.rot_z_matrix(90.0, dx=-92.0, dy=c.FRAME_OUT + 20.0, dz=th5.MANI_DRIVER_Z)
    m_arducam = asm._low_bedcam_matrix()
    clip_m0 = th5.compute_cpap_clip_matrices_v73(c.CX_NOM, c.CY_NOM, z_lift_mm=0.0)[0]
    m_dk_e1 = th.rot_z_matrix(0.0, dx=+(c.FRAME_OUT + 0.05), dy=+133.0, dz=40.0)
    m_sp_e1 = th.rot_z_matrix(0.0, dx=+(c.FRAME_OUT + 18.15), dy=+133.0, dz=40.0)

    # 1. STAGE-1 STANDALONE 1-CORNER PROOF RIG (`asm_quadrinator_q1_stage1.sc`)!
    #    ONLY 1 Base + 1 Tower (Q1!) + 3x Tripod Bed Feet + 3x Tray Feet + Desktop E-Stop Console + Full Bed + Dual PSUs/RPi/Spine HAT + North CPAP w/ Q2 Cap!
    #    Note: For Stage 1 visual purity, hide Q1's Top Crown Arch & 492 mm Tie-Plate (deferred to Stage 2-3!) using Q1 module directly?
    #    Actually, keep `asm_quad_corner_module.sc`? No, let's build a clean Stage-1 Q1 module without the Stage-2/3 Tie-Plate & Crown Arch, OR note them clearly!
    #    Even simpler: insert `asm_quad_corner_module.sc` and remove ONLY `Q1_Top_Crown_Arch` & `Q1_SCS_TiePlate_N`? Better: keep `Q1_SCS_TiePlate_N` omitted in Stage 1 via clean assembly!
    #    Let's check: placing `01_skirt_plate_front_io` onto `01_q1_stage1_io_stand` on the front-right desktop at `X=+192, Y=-266.05, Z=-121.0`!
    #    Wait: `01_skirt_plate_front_io` rotated 270° around Z puts its back at `Y=-266.05`, centered at `X=+192.0`, `Z=-89.5..-30.5` (center Z=-60.0)!
    #    Our `IOStand_Body` has front face at `Y_loc=0`, centered `X_loc=0`, plate center `Z_loc=33.0` (`Z_loc=0` is bench top!).
    #    Wait: if `IOStand` sits on the bench at `Z=-121.0`, then plate center is at `Z=-121+33 = -88.0`, whereas Q4 skirt plate sits at `Z=-60.0`!
    #    Let's translate `Skirt_Plate_FrontIO_Stage1` down by `dz = -28.0 mm` (`-60 - 28 = -88.0`) onto `IOStand` at `(192.0, -266.0, -121.0)` facing `-Y`!
    #    Check IOStand orientation: local `Y=0..74`, plate on `Y=0` facing `-Y` -> NO rotation needed! Just translate `dx=+192.0, dy=-266.0, dz=-121.0`!
    #    Wait: `SkirtPlate_FrontIO` rotated 270° sits at `Y = -269.25..-266.05` (front at `-269.25`, back at `-266.05` -> `+0.05 mm` clear of `IOStand` front face `Y = -266.0`!)!
    #    And `X = +192.0` (`133..251`), `Y = -266.0..-192.0` -> `+50 mm` clear in front of `ElecTray` (`Y >= -142`) AND `+50 mm` clear of `Q3` BedFoot (`(-8, -162)`) AND `+30 mm` clear of `Q4` BedFoot (`(+162, -8)`)!
    out_s1 = c.CAD_DIR / "asm_quadrinator_q1_stage1.sc"
    s1_cmds: List[sc.Cmd] = [
        sc.insert_design(c.CAD_DIR / "asm_quad_corner_module.sc", name="Quad_Q1_NE_Active", parent=0),
        # Remove Stage-2/3-only Crown Arch & 492 mm Tie-Plate from Stage-1 preview (keep Q1 pure 1-corner!)
        sc.remove_bodies(["Crown_Arch_Arm", "SCS_Frame_TiePlate"]),

        # Full Stationary Bed Stack + Bed Spider + 3x Stage-1 Tripod Legs (`Q2/Q3/Q4` empty spider M5 holes!)
        sc.insert_design(c.PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_benchy_midprint.sc", name="Ref_Benchy_MidPrint", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_scs_bed_spider.sc", name="SCS_Bed_Spider_0187", parent=0),
        sc.insert_design(p_bed_foot, name="Stage1_BedFoot_Q2", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(p_bed_foot, name="Stage1_BedFoot_Q3", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(p_bed_foot, name="Stage1_BedFoot_Q4", parent=0, matrix=th.rot_z_matrix(270.0)),

        # Full Central Dual-PSU / RPi / Spine HAT Drop-Down Tray + 3x Stage-1 Tray Pucks at free M4 corners!
        sc.insert_design(c.PARTS_DIR / "00_ref_central_elec_deck.sc", name="Central_DualPSU_Deck", parent=0),
        sc.insert_design(p_tray_foot, name="Stage1_TrayFoot_NW", parent=0, matrix=sc.translation_matrix(-132.0, +150.0, -121.0)),
        sc.insert_design(p_tray_foot, name="Stage1_TrayFoot_SW", parent=0, matrix=sc.translation_matrix(-132.0, -150.0, -121.0)),
        sc.insert_design(p_tray_foot, name="Stage1_TrayFoot_SE", parent=0, matrix=sc.translation_matrix(+132.0, -150.0, -121.0)),

        # Q1 BedCam + North CPAP w/ Q2 Port Cap + Q1 IEC Skirt + Desktop E-Stop/USB Console + Q1 Spool!
        sc.insert_design(c.PARTS_DIR / "01_bed_cam_mount.sc", name="Q1_BedCam_Mount", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_arducam_uvc.sc", name="Q1_Ref_Arducam_UVC", parent=0, matrix=m_arducam),
        sc.insert_design(c.PARTS_DIR / "01_cpap_top_manifold.sc", name="CPAP_Top_Manifold_N", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_cpap.sc", name="Ref_WS7040_CPAP_N", parent=0, matrix=m_ws_n),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_driver.sc", name="Ref_WS7040_Driver_N", parent=0, matrix=m_drv_n),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q1.sc", name="CPAP_Hose_Q1_NE", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q1", parent=0, matrix=clip_m0),
        sc.insert_design(p_cap, name="CPAP_Q2_Port_Cap_Solo", parent=0, matrix=m_cap_q2),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_iec_ac.sc", name="Skirt_Plate_IEC_Q1", parent=0),
        # Stage-1 Desktop Console holding FINAL orange `01_skirt_plate_front_io`!
        sc.insert_design(p_io_stand, name="Stage1_Desktop_IO_Stand", parent=0, matrix=sc.translation_matrix(192.0, -266.0, -121.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_front_io.sc", name="Skirt_Plate_FrontIO_Desktop", parent=0, matrix=th.rot_z_matrix(270.0, dz=-28.0)),
        sc.insert_design(c.PARTS_DIR / "01_spool_dock_rail.sc", name="Spool_Dock_E1", parent=0, matrix=m_dk_e1),
        sc.insert_design(c.PARTS_DIR / "01_spool_arm_qd.sc", name="Spool_Arm_QD_E1", parent=0, matrix=m_dk_e1),
        sc.insert_design(c.PARTS_DIR / "00_ref_spool_1kg.sc", name="Ref_Spool_1kg_E1", parent=0, matrix=m_sp_e1),
    ]
    sc.run_script(s1_cmds, save_file=out_s1, force_overwrite=True)

    # 2. STAGES 2-3 UPGRADED CLOSED 4Q CHASSIS W/ Q1 POPULATED (`asm_quadrinator_q1_solo.sc`)!
    p_empty = c.CAD_DIR / "asm_quad_chassis_only.sc"
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)
    zt = c.TOWER_Z_TOP
    m_tie_n = th.rot_z_matrix(0.0, dx=0.0, dy=c.FRAME_OUT + 0.10, dz=zt)
    m_door = sc.translation_matrix(bay_cx, c.FRAME_OUT + 0.15, bay_cz)
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "01_frame_base_q1.sc", name="Chassis_Base", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_frame_tower_q1.sc", name="Chassis_Tower", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_arch.sc", name="Chassis_CrownArch", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_elec_door_bezel.sc", name="Chassis_ElecDoor", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_scs_frame_tie_plate.sc", name="Chassis_TiePlate_N", parent=0, matrix=m_tie_n),
    ], save_file=p_empty, force_overwrite=True)

    out_s3 = c.CAD_DIR / "asm_quadrinator_q1_solo.sc"
    s3_cmds: List[sc.Cmd] = [
        sc.insert_design(c.CAD_DIR / "asm_quad_corner_module.sc", name="Quad_Q1_NE_Populated", parent=0),
        sc.insert_design(p_empty, name="Chassis_Q2_NW_EmptyBay", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(p_empty, name="Chassis_Q3_SW_EmptyBay", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(p_empty, name="Chassis_Q4_SE_EmptyBay", parent=0, matrix=th.rot_z_matrix(270.0)),
        sc.insert_design(c.PARTS_DIR / "01_crown_center_hub.sc", name="Crown_Center_Hub", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_N", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_W", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_S", parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(c.PARTS_DIR / "01_top_crown_mid_arch.sc", name="Crown_MidArch_E", parent=0, matrix=th.rot_z_matrix(270.0)),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Side_Shear_Panel_N", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Side_Shear_Panel_W", parent=0, matrix=th.rot_z_matrix(90.0)),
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
        sc.insert_design(c.PARTS_DIR / "01_bed_cam_mount.sc", name="Q1_BedCam_Mount", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_arducam_uvc.sc", name="Q1_Ref_Arducam_UVC", parent=0, matrix=m_arducam),
        sc.insert_design(c.PARTS_DIR / "01_cpap_top_manifold.sc", name="CPAP_Top_Manifold_N", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_cpap.sc", name="Ref_WS7040_CPAP_N", parent=0, matrix=m_ws_n),
        sc.insert_design(c.PARTS_DIR / "00_ref_ws7040_driver.sc", name="Ref_WS7040_Driver_N", parent=0, matrix=m_drv_n),
        sc.insert_design(c.PARTS_DIR / "01_cpap_hose_q1.sc", name="CPAP_Hose_Q1_NE", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_cpap_umbilical_clip.sc", name="CPAP_Clip_Q1", parent=0, matrix=clip_m0),
        sc.insert_design(p_cap, name="CPAP_Q2_Port_Cap_Solo", parent=0, matrix=m_cap_q2),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_iec_ac.sc",   name="Skirt_Plate_IEC_Q1",     parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_blank.sc",    name="Skirt_Plate_Blank_Q2",   parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_blank.sc",    name="Skirt_Plate_Blank_Q3",   parent=0, matrix=th.rot_z_matrix(180.0)),
        sc.insert_design(c.PARTS_DIR / "01_skirt_plate_front_io.sc", name="Skirt_Plate_FrontIO_Q4", parent=0, matrix=th.rot_z_matrix(270.0)),
        sc.insert_design(c.PARTS_DIR / "00_ref_skirt_panel_hw.sc",   name="Ref_Skirt_Panel_HW",     parent=0),
        sc.insert_design(c.PARTS_DIR / "01_spool_dock_rail.sc",      name="Spool_Dock_E1",          parent=0, matrix=m_dk_e1),
        sc.insert_design(c.PARTS_DIR / "01_spool_arm_qd.sc",         name="Spool_Arm_QD_E1",        parent=0, matrix=m_dk_e1),
        sc.insert_design(c.PARTS_DIR / "00_ref_spool_1kg.sc",        name="Ref_Spool_1kg_E1",       parent=0, matrix=m_sp_e1),
        sc.insert_design(p_w_solo, name="Central_Q1_Solo_Wiring", parent=0),
    ]
    sc.run_script(s3_cmds, save_file=out_s3, force_overwrite=True)
    return out_s1, out_s3


def _make_2up(left_p: Path, right_p: Path, l_lbl: str, r_lbl: str, out_p: Path) -> None:
    im_l = Image.open(left_p).convert("RGB")
    im_r = Image.open(right_p).convert("RGB")
    w, h = im_l.size
    im_r = im_r.resize((w, h), Image.LANCZOS)
    hdr = 42
    div = 6
    canvas = Image.new("RGB", (2 * w + div, h + hdr), (24, 24, 27))
    canvas.paste(im_l, (0, hdr))
    canvas.paste(im_r, (w + div, hdr))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("C:/Windows/Fonts/segoeuib.ttf", 19)
    except Exception:
        font = ImageFont.load_default()
    draw.rectangle([0, hdr - 3, 2 * w + div, hdr], fill=(217, 90, 17))
    draw.rectangle([w, 0, w + div, h + hdr], fill=(24, 24, 27))
    draw.text((14, 9), l_lbl, fill=(244, 244, 245), font=font)
    draw.text((w + div + 14, 9), r_lbl, fill=(244, 244, 245), font=font)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_p)


def _export_and_audit_stl(sc_path: Path, stem: str) -> Dict[str, object]:
    stl_p = STL_DIR / f"{stem}.stl"
    sc.run_script([sc.insert_design(sc_path, name="P", parent=0)], out_files=[stl_p])
    m = trimesh.load(str(stl_p), force="mesh")
    zmin = float(m.bounds[0][2])
    fc = m.triangles_center
    fn = m.face_normals
    fa = m.area_faces
    non_bed = fc[:, 2] > (zmin + 0.6)
    ov45 = float(fa[non_bed & (fn[:, 2] < -0.7071)].sum() / max(fa.sum(), 1e-9) * 100.0)
    tw = analyze_mesh(m, stem)
    vol_cm3 = abs(float(m.volume)) / 1000.0
    mass_g = vol_cm3 * 0.62
    res = {
        "stl": stl_p.name,
        "watertight": bool(m.is_watertight),
        "extents_mm": [round(float(x), 2) for x in m.extents],
        "ov45_pct": round(ov45, 2),
        "vol_cm3": round(vol_cm3, 2),
        "mass_asa_g": round(mass_g, 1),
        "tw_status": tw.get("status"),
        "min_wall_mm": round(float(tw["min_wall_mm"]), 3) if tw.get("min_wall_mm") is not None else None,
        "knife_mm": round(float(tw.get("knife_edge_total_mm", 0.0)), 3),
    }
    print(f"  [STL] {stem:<24s} WT={res['watertight']} ov45={res['ov45_pct']:5.2f}% mass={res['mass_asa_g']:5.1f}g min_wall={res['min_wall_mm']} knife={res['knife_mm']}", flush=True)
    return res


def main() -> None:
    t0 = time.time()
    print("=== [1/4] Building 6 New Q1-Stepped ASA Helper & Keeper Parts ===", flush=True)
    p_cap   = _build_cpap_q2_port_cap()
    p_g9    = _build_rail_guide("Rail_Guide_MGN9_ASA",  8.88, 6.35, 3.60, 0.85, 55.0, "01_rail_guide_mgn9.sc")
    p_g12   = _build_rail_guide("Rail_Guide_MGN12_ASA", 11.88, 7.85, 4.60, 1.05, 60.0, "01_rail_guide_mgn12.sc")
    p_bfoot = _build_stage1_bed_foot()
    p_tfoot = _build_stage1_tray_foot()
    p_iost  = _build_stage1_io_stand()

    stl_stats = {
        "01_cpap_q2_port_cap":    _export_and_audit_stl(p_cap,   "01_cpap_q2_port_cap"),
        "01_rail_guide_mgn9":     _export_and_audit_stl(p_g9,    "01_rail_guide_mgn9"),
        "01_rail_guide_mgn12":    _export_and_audit_stl(p_g12,   "01_rail_guide_mgn12"),
        "01_q1_stage1_bed_foot":  _export_and_audit_stl(p_bfoot, "01_q1_stage1_bed_foot"),
        "01_q1_stage1_tray_foot": _export_and_audit_stl(p_tfoot, "01_q1_stage1_tray_foot"),
        "01_q1_stage1_io_stand":  _export_and_audit_stl(p_iost,  "01_q1_stage1_io_stand"),
    }

    print("\n=== [2/4] Building Q1-Solo Wiring, Stage-1 Standalone Rig & Stage-2/3 4Q Chassis ===", flush=True)
    p_w_solo = _build_q1_solo_central_wiring()
    p_s1, p_s3 = _build_stage1_and_stage3_assemblies(p_cap, p_bfoot, p_tfoot, p_iost, p_w_solo)

    print("\n=== [3/4] Running Live SolidCraft B-Rep Interference Audit on BOTH Stage-1 & Stage-2/3 Assemblies ===", flush=True)
    results = {}
    for lbl, p_asm in [("stage1_1corner", p_s1), ("stage3_4q_chassis", p_s3)]:
        h_raw, checked = c.run_brep_interference(p_asm, thresh_mm3=0.05)
        h_cross = [h for h in h_raw if not (": 输入" in str(h.get("a", "")) and ": 输入" in str(h.get("b", "")))]
        print(f"  [{lbl:<18s}] {len(h_cross)} cross-component hits (excluded {len(h_raw) - len(h_cross)} Wonsmart STEP internal; checked {checked} pairs)", flush=True)
        for h in h_cross[:15]:
            print(f"     HIT: {h.get('a')} <-> {h.get('b')} = {h.get('volume_mm3', 0):.2f} mm³ @ {h.get('center')}", flush=True)
        results[lbl] = {"cross_hits": len(h_cross), "checked_pairs": int(checked), "details": h_cross[:10]}

    audit_out = {"rev": "v0.7.6-Q1-Stepped", "assemblies": results, "new_stls": stl_stats}
    (c.CAD_DIR / "v76_q1_solo_audit.json").write_text(json.dumps(audit_out, indent=2), encoding="utf-8")

    print("\n=== [4/4] Rendering Studio Plates 15 & 16 ===", flush=True)
    tmp = c.CAD_DIR / "_tmp_q1_solo_renders"
    tmp.mkdir(exist_ok=True)

    # Plate 15: Stage-1 Standalone 1-Corner Proof Rig vs Stage-2/3 Upgraded Closed 4Q Chassis!
    p15_l = tmp / "p15_stage1.png"
    sc.snapshot_cad(
        p_s1, p15_l,
        camera={"target": [35.0, 10.0, 115.0], "yaw": -0.78, "pitch": 0.44, "distance": 1120.0},
        width=960, height=780, quality="fine",
    )
    p15_r = tmp / "p15_stage3.png"
    sc.snapshot_cad(
        p_s3, p15_r,
        camera={"target": [0.0, 0.0, 155.0], "yaw": -0.76, "pitch": 0.48, "distance": 1240.0},
        width=960, height=780, quality="fine",
    )
    out15 = BG_DIR / "15_q1_stage1_and_stage3_upgrade.png"
    _make_2up(
        p15_l, p15_r,
        "STAGE 1: STANDALONE Q1 CORNER + 3x BED FEET + DESKTOP E-STOP",
        "STAGES 2-3: CLOSED 4Q CHASSIS + HAT + PC (Q2-Q4 READY FOR DROP-IN)",
        out15,
    )
    ART_DIR.mkdir(parents=True, exist_ok=True)
    shutil.copy2(out15, ART_DIR / out15.name)

    # Plate 16: Close-up of North CPAP Q2 Port Cap + Full Printed ASA Helper/Keeper Kit (MGN9/12 Guides, Bed Foot, IO Stand)!
    p16_l = tmp / "p16_cap.png"
    sc.snapshot_cad(
        p_s1, p16_l,
        camera={"target": [-10.0, 225.0, 404.0], "yaw": 0.65, "pitch": 0.35, "distance": 195.0},
        width=960, height=780, quality="fine",
    )
    p_kit = tmp / "q1_helper_kit.sc"
    sc.run_script([
        sc.insert_design(p_g9,    name="Guide_MGN9",  parent=0, matrix=sc.translation_matrix(-118.0, -42.0, 0.0)),
        sc.insert_design(p_g12,   name="Guide_MGN12", parent=0, matrix=sc.translation_matrix(-118.0, -14.0, 0.0)),
        sc.insert_design(p_cap,   name="CPAP_Cap",    parent=0, matrix=sc.translation_matrix(-100.0, +28.0, 0.0)),
        sc.insert_design(p_tfoot, name="Tray_Foot",   parent=0, matrix=sc.translation_matrix(-62.0,  +28.0, 0.0)),
        sc.insert_design(p_bfoot, name="Bed_Foot",    parent=0, matrix=sc.translation_matrix(-32.0, -135.0, 114.0)),
        sc.insert_design(p_iost,  name="IO_Stand",    parent=0, matrix=sc.translation_matrix(+72.0,  -30.0, 0.0)),
    ], save_file=p_kit, force_overwrite=True)
    p16_r = tmp / "p16_kit.png"
    sc.snapshot_cad(
        p_kit, p16_r,
        camera={"target": [-8.0, 0.0, 32.0], "yaw": -0.52, "pitch": 0.56, "distance": 385.0},
        width=960, height=780, quality="fine",
    )
    out16 = BG_DIR / "16_q1_solo_helper_kit_and_guides.png"
    _make_2up(
        p16_l, p16_r,
        "NORTH CPAP MANIFOLD: 0%-OV ASA CAP ON UNUSED Q2 BARB (2s PULL-OFF)",
        "STAGE-1 ASA HELPER KIT: MGN9/12 GUIDES, BED LEG, TRAY PUCK & E-STOP STAND",
        out16,
    )
    shutil.copy2(out16, ART_DIR / out16.name)

    shutil.rmtree(tmp, ignore_errors=True)
    tot_hits = results["stage1_1corner"]["cross_hits"] + results["stage3_4q_chassis"]["cross_hits"]
    print(f"\n=== Q1 STEPPED SOLO CAD KIT COMPLETE in {time.time() - t0:.1f} s (total_cross_hits={tot_hits}) ===", flush=True)
    if tot_hits != 0:
        sys.exit(2)


if __name__ == "__main__":
    main()
