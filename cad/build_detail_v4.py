"""Quadrinator Phase 4 (Rev 4.0) — Full-Detail Modular Bottom-Up Production CAD Builder & Verification Suite.

Imports canonical constants, helpers, and toolhead/crossing/Z-truss builders from
`cad/build_detail_v4_toolhead.py`, and generates every remaining standalone manufacturable
`.sc` part + assemblies:
  - `00_ref_nema17_40.sc`         (NEMA-17 40 mm w/ real stepped 20T GT2 pulley & M3 face pattern)
  - `00_ref_skr_pico.sc`          (48V-ready Quadrant MCU cartridge envelope 92x60 mm + TMC5160 heatsinks)
  - `00_ref_central_elec_deck.sc` (284x284 drop-down deck: BOTH LRS-600-24 + LRS-350-48 + RPi 4 + 40A SSR + 5V Buck + ADS1220)
  - `01_frame_base_q1.sc`         (256x256x77 mm H2D ASA base skirt w/ 104x64 MCU bay, 608ZZ pockets, Z-motor cradle, bed pedestals)
  - `01_frame_tower_q1.sc`        (256x256x315 mm H2D ASA tower w/ 25 mm pitch MGN12 M3 insert arrays, M5 seam holes, extruder mount)
  - `01_elec_door_bezel.sc`       (112x70 mm orange side-access bezel w/ 32x32 mm 4010 fan holes, vent, USB-C slot, knurled thumbscrews)
  - `01_lgantry_box_q1.sc`        (Monolithic 90-deg PA-CF L-gantry w/ 20 mm MGN9 inserts, MGN12H bolt patterns, GT2 channels, idler clevises)
  - `01_cpap_top_manifold.sc`     (Hollow orange Y-splitter plenum w/ ribbed Ø15 ports & top-beam M3 ears)
  - `02_scs_flat_hardware_q1.sc`  (Motor shims X/Y w/ 31x31 M3 holes, top frame tie plates w/ M5 holes, Bowden mount)
  - `02_scs_corner_flex_tab.sc`   (Flat 2.5 mm slotted 45-deg compliance tab w/ 20x20 MGN12H M3 holes, inserted @ 135 deg -> 0 custom planes!)
  - `03_motion_hardware_q1.sc`    (Complete XY 6 mm GT2 loops + stacked F695-2RS idlers + belt clamps + dual T8x8 Z-leadscrews + 608ZZ + sync belt)
  - `asm_toolhead_exploded.sc`    (Exploded production toolhead stack for review visuals)
  - `asm_quad_corner_module.sc`   (1/4 Q1 production corner module)
  - `asm_quadrinator_blockout.sc` (Canonical 4-quadrant 512x512x392 mm full production assembly!)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402

# Re-export core constants for readability
PARTS_DIR = th.PARTS_DIR
CAD_DIR = th.CAD_DIR
RENDERS_DIR = th.RENDERS_DIR

# XY Drive Geometry (Zero slots through MGN9H rails! Straight-line GT2 loops clear across full 138 mm stroke!)
MX_X, MX_Y = 194.0, 208.5    # North X-drive: TOP-DOWN on Z=154.5, pulley belt zone Z=136..142
MY_X, MY_Y = 208.5, 194.0    # East Y-drive:  BOTTOM-UP on Z=83.5, pulley belt zone Z=96..102
IDLER_XY = 14.0              # F695-2RS stacked idler X (North) and Y (East)
BELT_R_PITCH = 6.1           # 20T GT2 pitch radius (Ø12.2 mm)
LS_XY = 44.0                 # Dual synced T8x8 Z-leadscrew center along arms
LS_BACK = th.WALL_OUT        # 227.0 mm
MZ_XY = 202.0                # Single Z-motor per quadrant (drives both T8x8 leadscrews via bottom GT2 sync belt)
ME_XY = 236.0                # Frame-mounted Bowden extruder motor on NE tower corner
BAY_X0, BAY_X1 = 64.0, 168.0
BAY_Z0, BAY_Z1 = -74.0, -10.0


# ==============================================================================
# 1. UPGRADED COTS REFERENCE HARDWARE (`00_ref_*`)
# ==============================================================================

def build_ref_nema17_v4() -> Path:
    """NEMA-17 42.3x42.3x40 mm stepper with real stepped 20T GT2 pulley (Ø16 flanges + Ø12.2 waist!)."""
    out = PARTS_DIR / "00_ref_nema17_40.sc"
    hw = 42.3 * 0.5
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_40", parent="root", activate=True, grounded=True),
        *th.box_cmds("NEMA17_RearCap", -hw, hw, -hw, hw, -40.0, -33.0, color=th.COL_MOTOR_CAP),
        *th.box_cmds("NEMA17_Stator", -hw, hw, -hw, hw, -33.0, -7.0, color=th.COL_MOTOR_BODY),
        *th.box_cmds("NEMA17_FrontCap", -hw, hw, -hw, hw, -7.0, 0.0, color=th.COL_MOTOR_CAP),
        *th.cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, color=th.COL_MOTOR_CAP),
        *th.cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, 2.0, 24.0, color=th.COL_STEEL_RAIL),
        # Real stepped 20T GT2 pulley (Z = 6.0..21.0; tooth waist Z = 8.0..19.0 @ Ø12.2 -> belt clears cleanly!)
        *th.cyl_z_cmds("GT2_20T_Pulley", 0, 0, 12.2, 6.0, 21.0, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("GT2_20T_FlangeBot", 0, 0, 16.0, 6.0, 7.6, op="join", target="GT2_20T_Pulley"),
        *th.cyl_z_cmds("GT2_20T_FlangeTop", 0, 0, 16.0, 19.4, 21.0, op="join", target="GT2_20T_Pulley"),
        *th.cyl_z_cmds("GT2_20T_Bore", 0, 0, 5.2, 5.5, 21.5, op="cut", target="GT2_20T_Pulley"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mcu_48v_cartridge() -> Path:
    """48V-Capable Quadrant MCU Envelope (92x60x14 mm: 2x 48V TMC5160 XY + 2x 24V Z/E + 10A CHC XL MOSFET + USB-C)."""
    out = PARTS_DIR / "00_ref_skr_pico.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_QuadMCU_48V", parent="root", activate=True, grounded=True),
        *th.box_cmds("QuadMCU_PCB", -46.0, 46.0, -30.0, 30.0, 0.0, 1.6, color=th.COL_PCB_BLACK),
        *th.multi_hole_z_cmds("QuadMCU_MountHoles", [(-42, -26), (42, -26), (42, 26), (-42, 26)], 3.2, -0.5, 2.5, target="QuadMCU_PCB"),
        # 2x Tall finned 48V TMC5160 XY driver heatsinks (13.8 mm max height -> +4 mm clear of 4010 fan!)
        *th.box_cmds("QuadMCU_TMC5160_X", -30.0, -10.0, -8.0, 14.0, 1.6, 13.8, color=th.COL_ALUM_SCS),
        *th.box_cmds("QuadMCU_TMC5160_Y", -6.0, 14.0, -8.0, 14.0, 1.6, 13.8, color=th.COL_ALUM_SCS),
        # 2x 24V Z/E driver heatsinks
        *th.box_cmds("QuadMCU_Drv_ZE", 18.0, 38.0, -6.0, 12.0, 1.6, 11.2, color=th.COL_ASA_ACCENT),
        # Dual 48V + 24V screw terminals & 10A CHC XL heater block
        *th.box_cmds("QuadMCU_48V_Term", -45.0, -24.0, -29.0, -17.0, 1.6, 12.5, color=[38, 128, 68]),
        *th.box_cmds("QuadMCU_24V_Term", -20.0, 14.0, -29.0, -17.0, 1.6, 12.5, color=[44, 96, 168]),
        *th.box_cmds("QuadMCU_USB_C", -47.0, -37.0, 16.0, 25.0, 1.6, 5.2, color=th.COL_STEEL_RAIL),
        *th.box_cmds("QuadMCU_MotorHdrs", -28.0, 38.0, 18.0, 28.0, 1.6, 9.5, color=th.COL_CERAMIC),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_central_elec_deck_v4() -> Path:
    """Drop-Down Dual-PSU Central Electronics Deck (284x284x3 mm, Z = -82..-49 mm, +20.5 mm below stationary bed spider!):
      - Mean Well LRS-600-24 (215x115x30 mm): 24V rail for 4x CHC XL, 2x WS7040 CPAP, 8x Z/E
      - Mean Well LRS-350-48 (215x115x30 mm): Dedicated 48V XY rail for 8x TMC5160 XY steppers (+18 mm airflow channel!)
      - Raspberry Pi 4 (56x85x18 mm): 4-instance Klipper host + layer-sync daemon
      - 40A AC Bed SSR + finned heatsink (45x62x26 mm)
      - Shielded ADS1220 24-bit SPI load-cell ADC (26x22x8 mm) + 5V 3A RPi Buck (43x21x14 mm)
    """
    out = PARTS_DIR / "00_ref_central_elec_deck.sc"
    z0 = th.BASE_Z_FLOOR          # -82.0
    zt = th.BASE_Z_FLOOR + 3.0    # -79.0
    ear_holes = [(-132.0, -153.0), (132.0, -153.0), (132.0, 153.0), (-132.0, 153.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Central_Electronics_Deck", parent="root", activate=True, grounded=True),
        *th.box_cmds("ElecTray_BasePlate", -142.0, 142.0, -142.0, 142.0, z0, zt, color=th.COL_ASA_MID),
        # 4x Drop-down retaining tabs tucking cleanly underneath Q1..Q4 base frames (Z=-85..-82.1 -> 0 hit!)
        *th.box_cmds("ElecTray_TabSW", -140.0, -124.0, -160.0, -138.0, z0 - 3.0, z0 - 0.1, color=th.COL_ALUM_SCS),
        *th.box_cmds("ElecTray_TabSE", 124.0, 140.0, -160.0, -138.0, z0 - 3.0, z0 - 0.1, op="join", target="ElecTray_TabSW"),
        *th.box_cmds("ElecTray_TabNE", 124.0, 140.0, 138.0, 160.0, z0 - 3.0, z0 - 0.1, op="join", target="ElecTray_TabSW"),
        *th.box_cmds("ElecTray_TabNW", -140.0, -124.0, 138.0, 160.0, z0 - 3.0, z0 - 0.1, op="join", target="ElecTray_TabSW"),
        *th.multi_hole_z_cmds("ElecTray_TabM4", ear_holes, 4.4, z0 - 4.0, z0 + 1.0, target="ElecTray_TabSW"),
        # Mean Well LRS-600-24 (215x115x30 mm) — South bay (X=-138..+77, Y=-126..-11)
        *th.box_cmds("PSU_LRS600_24V", -138.0, 77.0, -126.0, -11.0, zt, zt + 30.0, color=th.COL_PSU_ALUM),
        *th.box_cmds("PSU_24V_TermBlock", 68.0, 77.0, -118.0, -28.0, zt + 2.0, zt + 20.0, op="cut", target="PSU_LRS600_24V"),
        # Mean Well LRS-350-48 (215x115x30 mm) — North bay (X=-138..+77, Y=+7..+122 -> +18 mm cooling corridor!)
        *th.box_cmds("PSU_LRS350_48V", -138.0, 77.0, 7.0, 122.0, zt, zt + 30.0, color=[158, 174, 192]),
        *th.box_cmds("PSU_48V_TermBlock", 68.0, 77.0, 15.0, 105.0, zt + 2.0, zt + 20.0, op="cut", target="PSU_LRS350_48V"),
        # Raspberry Pi 4 host SBC (56x85x18 mm) — East-North strip (X=83..139, Y=46..131)
        *th.box_cmds("Host_RPi4_PCB", 83.0, 139.0, 46.0, 131.0, zt, zt + 18.0, color=th.COL_PCB_GREEN),
        # 40A AC Bed SSR + finned heatsink (45x62x26 mm) — East-Center strip (X=88..133, Y=-26..+36)
        *th.box_cmds("Bed_AC_SSR_40A", 88.0, 133.0, -26.0, 36.0, zt, zt + 26.0, color=th.COL_ASA_DARK),
        # Shielded ADS1220 24-bit SPI Load-Cell ADC (26x22x8 mm)
        *th.box_cmds("ADC_ADS1220_Board", 96.0, 122.0, -68.0, -46.0, zt, zt + 8.0, color=th.COL_ASA_ACCENT),
        # 24V -> 5V 3A Buck Converter for RPi 4 (43x21x14 mm)
        *th.box_cmds("Buck_5V_3A", 92.0, 135.0, -112.0, -91.0, zt, zt + 14.0, color=th.COL_PCB_BLACK),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_mgn9_clean(length_mm: float, carriage_x: float, block_type: str, out_name: str) -> Path:
    out = PARTS_DIR / out_name
    blen = 28.9 if block_type == "C" else 39.9
    x0, x1 = carriage_x - 0.5 * blen, carriage_x + 0.5 * blen
    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_MGN9{block_type}", parent="root", activate=True, grounded=True),
        *th.box_cmds(f"MGN9_Rail_{block_type}", 0.0, length_mm, -4.5, 4.5, 0.0, 6.5, color=th.COL_STEEL_RAIL),
        *th.box_cmds(f"MGN9{block_type}_Carriage", x0, x1, -10.0, 10.0, 1.8, 10.0, color=th.COL_MGN_BLOCK),
        *th.box_cmds(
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
        *th.box_cmds("MGN12_Rail", -6.0, 6.0, 0.0, 8.0, 0.0, rail_len, color=th.COL_STEEL_RAIL),
        *th.box_cmds("MGN12H_Carriage", -13.5, 13.5, 2.5, 13.0, z0, z1, color=th.COL_MGN_BLOCK),
        *th.box_cmds("MGN12H_RailGroove", -6.1, 6.1, 2.0, 8.1, z0 - 0.5, z1 + 0.5, op="cut", target="MGN12H_Carriage"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 2. DETAILED H2D-PRINTED FRAME MODULES & SERVICE BEZEL (`01_*`)
# ==============================================================================

def build_frame_base_q1() -> Path:
    """01_frame_base_q1.sc — 256x256x77 mm H2D ASA Base Skirt Module:
      - 104x64 mm side-access MCU service bay + 2x M3 thumbscrew heat-set bores,
      - Recessed 608ZZ leadscrew bottom bearing pockets (Ø22.15 x 7 mm) @ (44,227) & (227,44),
      - Integrated NEMA-17 Z-motor cradle @ (202,202) w/ Ø22.4 pilot + 31x31 M3 mount holes,
      - Stationary bed spider support pedestal (Z=-46..-28.5, +3 mm above LRS-350-48!) w/ M5 bolt bore,
      - M5 frame seam-join bores along X=0 & Y=0 split walls + M4 drop-down deck bores.
    """
    out = PARTS_DIR / "01_frame_base_q1.sc"
    z_fl = th.BASE_Z_FLOOR   # -82.0
    z_tp = th.BASE_Z_TOP     # -76.0
    mz_plate_bot = -35.6
    mz_plate_top = -32.6
    mz_holes = [(MZ_XY - 15.5, MZ_XY - 15.5), (MZ_XY + 15.5, MZ_XY - 15.5),
                (MZ_XY + 15.5, MZ_XY + 15.5), (MZ_XY - 15.5, MZ_XY + 15.5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Base_ASA", parent="root", activate=True, grounded=True),
        *th.box_cmds("Q1_Frame_Base", 0.0, th.FRAME_OUT, 148.0, th.FRAME_OUT, z_fl, z_tp, color=th.COL_ASA_DARK),
        *th.box_cmds("Q1_Frame_BaseE", 148.0, th.FRAME_OUT, 0.0, 148.0, z_fl, z_tp, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_Skirt_N", 0.0, th.FRAME_OUT, th.ZPOST_IN, th.FRAME_OUT, z_tp, -5.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_Skirt_E", th.ZPOST_IN, th.FRAME_OUT, 0.0, th.ZPOST_IN, z_tp, -5.0, op="join", target="Q1_Frame_Base"),
        # 608ZZ bottom bearing pedestals @ (44, 227) & (227, 44)
        *th.cyl_z_cmds("Q1_608Boss_N", LS_XY, LS_BACK, 28.0, z_tp, z_tp + 9.0, op="join", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_608Boss_E", LS_BACK, LS_XY, 28.0, z_tp, z_tp + 9.0, op="join", target="Q1_Frame_Base"),
        # Integrated Z-motor cradle (side ribs + top mounting plate @ Z=-35.6..-32.6 -> motor hangs freely inside Z=-75.8..-35.8!)
        *th.box_cmds("Q1_ZMot_RibN", 180.0, 224.0, 224.0, th.ZPOST_IN + 1.0, z_tp, mz_plate_top, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMot_RibE", 224.0, th.ZPOST_IN + 1.0, 180.0, 224.0, z_tp, mz_plate_top, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_ZMot_Plate", 180.0, 226.0, 180.0, 226.0, mz_plate_bot, mz_plate_top, op="join", target="Q1_Frame_Base"),
        # Stationary bed spider pedestal (steps inward at Z=-46..-28.5 -> +3 mm clear above 48V/24V PSUs!)
        *th.box_cmds("Q1_BedPed_Stem", 0.0, 16.0, 148.0, 164.0, z_tp, -28.5, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_BedPed_Shelf", 0.0, 16.0, 134.0, 148.5, -45.5, -28.5, op="join", target="Q1_Frame_Base"),
        # Internal MCU cartridge mounting rail @ Y=228.0 (leaves Y=242..256 wide open for 4010 fan!)
        *th.box_cmds("Q1_MCU_RailL", BAY_X0 + 2.0, BAY_X0 + 12.0, 223.5, 227.9, -74.0, -10.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_MCU_RailR", BAY_X1 - 12.0, BAY_X1 - 2.0, 223.5, 227.9, -74.0, -10.0, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_MCU_RailTieL", BAY_X0 + 2.0, BAY_X0 + 12.0, 223.5, th.ZPOST_IN + 1.0, -76.0, -72.2, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Q1_MCU_RailTieR", BAY_X1 - 12.0, BAY_X1 - 2.0, 223.5, th.ZPOST_IN + 1.0, -76.0, -72.2, op="join", target="Q1_Frame_Base"),
        # --- FUNCTIONAL CUTS & REAL FASTENER PATTERNS ---
        *th.box_cmds("Q1_Skirt_ElecBayCut", BAY_X0, BAY_X1, th.ZPOST_IN - 2.0, th.FRAME_OUT + 2.0, BAY_Z0, BAY_Z1, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_DoorKnobInserts", th.FRAME_OUT - 8.0, th.FRAME_OUT + 1.0, [(BAY_X0 - 2.0, -42.0), (BAY_X1 + 2.0, -42.0)], th.M3_INSERT_DIA, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_MCU_Inserts", 223.0, 228.5, [(74.0, -68.0), (158.0, -68.0), (158.0, -16.0), (74.0, -16.0)], th.M3_INSERT_DIA, target="Q1_Frame_Base"),
        # Recessed 608ZZ bearing pockets (Ø22.15 x 7.0 mm) + Ø10 through-relief
        *th.cyl_z_cmds("Q1_608Pocket_N", LS_XY, LS_BACK, 22.15, z_tp + 2.0, z_tp + 10.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_608Relief_N", LS_XY, LS_BACK, 11.0, z_fl - 1.0, z_tp + 3.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_608Pocket_E", LS_BACK, LS_XY, 22.15, z_tp + 2.0, z_tp + 10.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_608Relief_E", LS_BACK, LS_XY, 11.0, z_fl - 1.0, z_tp + 3.0, op="cut", target="Q1_Frame_Base"),
        # Z-motor pilot + 31x31 M3 holes
        *th.cyl_z_cmds("Q1_ZMot_PilotCut", MZ_XY, MZ_XY, 22.4, mz_plate_bot - 1.0, mz_plate_top + 1.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZMot_M3Holes", mz_holes, th.M3_CLEAR_DIA, mz_plate_bot - 1.0, mz_plate_top + 1.0, target="Q1_Frame_Base"),
        # Bed spider M5 heat-set bore & drop-down deck M4 bore
        *th.cyl_z_cmds("Q1_BedPed_M5", 8.0, 141.0, th.M5_INSERT_DIA, -38.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_DeckTab_M4", 132.0, 153.0, 5.6, z_fl - 1.0, z_tp + 1.0, op="cut", target="Q1_Frame_Base"),
        # M5 frame seam-join bores along X=0 & Y=0 split planes
        *th.multi_hole_x_cmds("Q1_BaseSeamN_M5", -1.0, 14.0, [(248.0, -60.0), (248.0, -20.0)], th.M5_CLEAR_DIA, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_BaseSeamE_M5", -1.0, 14.0, [(248.0, -60.0), (248.0, -20.0)], th.M5_CLEAR_DIA, target="Q1_Frame_Base"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_elec_door_bezel() -> Path:
    """01_elec_door_bezel.sc — Tool-free exterior orange MCU service door w/ 32x32 4010 fan holes & knurled thumbscrews."""
    out = PARTS_DIR / "01_elec_door_bezel.sc"
    fan_x, fan_z = 116.0, -42.0
    fan_m3 = [(fan_x - 16.0, fan_z - 16.0), (fan_x + 16.0, fan_z - 16.0),
              (fan_x + 16.0, fan_z + 16.0), (fan_x - 16.0, fan_z + 16.0)]
    knob_pts = [(BAY_X0 - 2.0, -42.0), (BAY_X1 + 2.0, -42.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_ElecDoor_Assembly", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds(
            "Q1_ElecDoor_Bezel",
            [(BAY_X0 - 6.0, BAY_Z0 - 3.0), (BAY_X1 + 6.0, BAY_Z0 - 3.0),
             (BAY_X1 + 6.0, BAY_Z1 + 3.0), (BAY_X0 - 6.0, BAY_Z1 + 3.0)],
            th.FRAME_OUT + 0.2, th.FRAME_OUT + 3.2,
            radii=2.5, color=th.COL_ASA_ACCENT,
        ),
        *th.cyl_y_cmds("Q1_ElecDoor_FanVent", fan_x, fan_z, th.FRAME_OUT - 1.0, th.FRAME_OUT + 4.5, 36.5, op="cut", target="Q1_ElecDoor_Bezel"),
        *th.multi_hole_y_cmds("Q1_ElecDoor_FanM3", th.FRAME_OUT - 1.0, th.FRAME_OUT + 4.5, fan_m3, th.M3_CLEAR_DIA, target="Q1_ElecDoor_Bezel"),
        *th.multi_hole_y_cmds("Q1_ElecDoor_KnobBores", th.FRAME_OUT - 1.0, th.FRAME_OUT + 4.5, knob_pts, th.M3_CLEAR_DIA, target="Q1_ElecDoor_Bezel"),
        *th.box_cmds("Q1_ElecDoor_USBSlt", 68.0, 80.0, th.FRAME_OUT - 1.0, th.FRAME_OUT + 4.5, -24.0, -15.0, op="cut", target="Q1_ElecDoor_Bezel"),
        # 2x Captive knurled stainless M3 thumbscrews
        *th.cyl_y_cmds("Q1_ElecDoor_KnobL", BAY_X0 - 2.0, -42.0, th.FRAME_OUT + 3.25, th.FRAME_OUT + 9.0, 7.5, color=th.COL_STEEL_RAIL),
        *th.cyl_y_cmds("Q1_ElecDoor_KnobR", BAY_X1 + 2.0, -42.0, th.FRAME_OUT + 3.25, th.FRAME_OUT + 9.0, 7.5, color=th.COL_STEEL_RAIL),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_frame_tower_q1() -> Path:
    """01_frame_tower_q1.sc — 256x256x315 mm Monolithic H2D ASA Upper Corner Tower:
      - Real 25 mm pitch HIWIN MGN12 M3 heat-set insert arrays (11x each on N & E shared Z-posts!),
      - M5 tie-plate bores on N & E top beams + M5 split-post join bores,
      - Real 31x31 mm NEMA-17 Bowden extruder M3 inserts + Ø23 mm pilot on NE corner top,
      - M3 top CPAP Y-manifold mounting bores on North top beam.
    """
    out = PARTS_DIR / "01_frame_tower_q1.sc"
    tower_pts = [
        (th.FRAME_OUT, th.FRAME_OUT),
        (222.0, th.FRAME_OUT),
        (222.0, 248.0),   # 222+248 = 470.0 -> exact 45-deg corner MGN12 datum face!
        (248.0, 222.0),
        (th.FRAME_OUT, 222.0),
    ]
    z_mgn12_pts = [15.0 + 25.0 * i for i in range(11)]  # 15 .. 265 mm (25 mm standard HIWIN MGN12 pitch!)
    mgn12_n_xz = [(14.0, z) for z in z_mgn12_pts]
    mgn12_e_yz = [(14.0, z) for z in z_mgn12_pts]
    seam_zs = [40.0, 115.0, 190.0, 265.0]
    ext_m3 = [(ME_XY - 15.5, ME_XY - 15.5), (ME_XY + 15.5, ME_XY - 15.5),
              (ME_XY + 15.5, ME_XY + 15.5), (ME_XY - 15.5, ME_XY + 15.5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Tower_ASA", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Q1_Corner_Tower", tower_pts, -5.0, th.TOWER_Z_TOP, radii=0.0, color=th.COL_ASA_DARK),
        *th.box_cmds("Q1_TopBeam_N", 0.0, 231.0, th.ZPOST_IN, th.FRAME_OUT, th.TOWER_Z_TOP - 20.0, th.TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Q1_TopBeam_E", th.ZPOST_IN, th.FRAME_OUT, 0.0, 231.0, th.TOWER_Z_TOP - 20.0, th.TOWER_Z_TOP, op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Q1_PostHalf_N", 0.0, 26.0, th.ZPOST_IN, th.FRAME_OUT, -5.0, th.TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Q1_PostHalf_E", th.ZPOST_IN, th.FRAME_OUT, 0.0, 26.0, -5.0, th.TOWER_Z_TOP - 20.0, op="join", target="Q1_Corner_Tower"),
        # Real 25 mm pitch HIWIN MGN12 M3 heat-set insert arrays on N & E shared Z-posts!
        *th.multi_hole_y_cmds("Q1_PostN_MGN12_Inserts", th.ZPOST_IN - 0.5, th.ZPOST_IN + 6.5, mgn12_n_xz, th.M3_INSERT_DIA, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_PostE_MGN12_Inserts", th.ZPOST_IN - 0.5, th.ZPOST_IN + 6.5, mgn12_e_yz, th.M3_INSERT_DIA, target="Q1_Corner_Tower"),
        # M5 SCS top tie-plate mounting bores (2x per beam)
        *th.multi_hole_y_cmds("Q1_TopTieN_M5", th.FRAME_OUT - 9.0, th.FRAME_OUT + 0.5, [(10.0, th.TOWER_Z_TOP - 10.0), (28.0, th.TOWER_Z_TOP - 10.0)], th.M5_INSERT_DIA, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_TopTieE_M5", th.FRAME_OUT - 9.0, th.FRAME_OUT + 0.5, [(10.0, th.TOWER_Z_TOP - 10.0), (28.0, th.TOWER_Z_TOP - 10.0)], th.M5_INSERT_DIA, target="Q1_Corner_Tower"),
        # M5 split-post join bores connecting adjacent corner modules across X=0 & Y=0
        *th.multi_hole_x_cmds("Q1_PostSeamN_M5", -0.5, 14.0, [(248.0, z) for z in seam_zs], th.M5_CLEAR_DIA, target="Q1_Corner_Tower"),
        *th.multi_hole_y_cmds("Q1_PostSeamE_M5", -0.5, 14.0, [(248.0, z) for z in seam_zs], th.M5_CLEAR_DIA, target="Q1_Corner_Tower"),
        # Top Bowden extruder M3 inserts & top CPAP Y-manifold M3 inserts
        *th.multi_hole_z_cmds("Q1_ExtMount_M3", ext_m3, th.M3_INSERT_DIA, th.TOWER_Z_TOP - 8.0, th.TOWER_Z_TOP + 0.5, target="Q1_Corner_Tower"),
        *th.multi_hole_z_cmds("Q1_CPAPMani_M3", [(20.0, 248.0), (40.0, 248.0)], th.M3_INSERT_DIA, th.TOWER_Z_TOP - 8.0, th.TOWER_Z_TOP + 0.5, target="Q1_Corner_Tower"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_lgantry_box_q1() -> Path:
    """01_lgantry_box_q1.sc — Monolithic 90-deg PA-CF/ASA-CF L-Gantry Torsion Box (227x227x66 mm):
      - Real 20 mm pitch HIWIN MGN9 M3 heat-set arrays (10x on North @ Z=96, 10x on East @ Z=142),
      - Real 20x20 mm HIWIN MGN12H carriage bolt patterns on N & E outer faces,
      - Continuous upper North (Z=132.5..145.5) & lower East (Z=92.5..105.5) GT2 return belt channels (0 slots through rails!),
      - Integrated F695-2RS idler clevis pockets + Ø5.2 mm vertical M5 shaft bores @ (14, 208.5) & (208.5, 14),
      - Motor_X (194, 208.5) & Motor_Y (208.5, 194) pulley wells + shim M3 mounting inserts,
      - Dual floating T8x8 POM nut bosses w/ 4x M3 flange insert bores (@ Ø19 mm BCD),
      - Rounded vertical lightening pockets + Omron D2F-L endstop M2 bores.
    """
    out = PARTS_DIR / "01_lgantry_box_q1.sc"
    c_cut = 2.0 * th.CORNER_LG_CHAMFER_XY - th.WALL_OUT  # 221.08 mm
    lg_outer_pts = [
        (0.6, th.WALL_IN), (th.WALL_IN, th.WALL_IN), (th.WALL_IN, 0.6),
        (th.WALL_OUT, 0.6), (th.WALL_OUT, c_cut), (c_cut, th.WALL_OUT), (0.6, th.WALL_OUT),
    ]
    z_bot, z_top = th.Z_LG_BOT, th.Z_LG_TOP
    z_mgn12 = 0.5 * (z_bot + z_top)  # 119.0

    # Real 20 mm pitch HIWIN MGN9 rail mounting holes (10x each wall, 100% solid behind rail @ Z=97 & Z=141!)
    mgn9_xs = [15.0 + 20.0 * i for i in range(10)]
    mgn9_n_xz = [(x, z_bot + 11.0) for x in mgn9_xs]     # Z = 97.0
    mgn9_e_yz = [(y, z_top - 11.0) for y in mgn9_xs]     # Z = 141.0

    # Real 20x20 mm MGN12H carriage mounting holes on N & E outer walls (>= 1.7 mm wall to X/Y=0.6 end!)
    mgn12_n_xz = [(4.0, z_mgn12 - 10.0), (24.0, z_mgn12 - 10.0), (24.0, z_mgn12 + 10.0), (4.0, z_mgn12 + 10.0)]
    mgn12_e_yz = [(4.0, z_mgn12 - 10.0), (24.0, z_mgn12 - 10.0), (24.0, z_mgn12 + 10.0), (4.0, z_mgn12 + 10.0)]

    # MotorShim mounting M3 inserts on L-gantry top (X) and bottom (Y) (>= 2.2 mm wall all around!)
    shim_x_m3 = [(MX_X - 15.5, MX_Y + 15.5), (MX_X + 15.5, MX_Y + 15.5),
                 (MX_X - 18.0, th.WALL_IN + 4.5), (MX_X + 18.0, th.WALL_IN + 4.5)]
    shim_y_m3 = [(MY_X + 15.5, MY_Y - 15.5), (MY_X + 15.5, MY_Y + 15.5),
                 (th.WALL_IN + 4.5, MY_Y - 18.0), (th.WALL_IN + 4.5, MY_Y + 18.0)]

    # Floating T8x8 POM nut 4x M3 flange holes (Ø18.8 mm BCD around Ø10.4 mm T8 barrel bore -> >= 1.5 mm wall EVERYWHERE!)
    r_nut = 9.4 / math.sqrt(2.0)
    nut_n_m3 = [(LS_XY + sx * r_nut, LS_BACK + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    nut_e_m3 = [(LS_BACK + sx * r_nut, LS_XY + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_LGantry_Box_PACF", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, z_bot, z_top, radii=2.5, color=th.COL_ASA_MID),
        # Local raised pads for Motor_X (+0.5 mm above Z=152) & Motor_Y (-0.5 mm below Z=86) + rear bolt ears
        *th.box_cmds("Q1_LG_MotorPadX", MX_X - 21.5, MX_X + 21.5, th.WALL_IN, th.WALL_OUT + 3.0, z_top - 8.5, z_top + 0.5, op="join", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_MotorPadY", th.WALL_IN, th.WALL_OUT + 3.0, MY_Y - 21.5, MY_Y + 21.5, z_bot - 0.5, z_bot + 8.5, op="join", target="Q1_LGantry_Box"),
        # Local F695-2RS Idler clevis bosses (protruding cleanly to Y/X = 200.5 -> +2.5 mm clear of cantilever at max stroke!)
        *th.box_cmds("Q1_LG_IdlerClevisX_Top", IDLER_XY - 8.0, IDLER_XY + 8.0, 200.5, th.WALL_IN + 1.0, 146.5, z_top, op="join", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_IdlerClevisX_Bot", IDLER_XY - 8.0, IDLER_XY + 8.0, 200.5, th.WALL_IN + 1.0, 126.0, 131.5, op="join", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_IdlerClevisY_Bot", 200.5, th.WALL_IN + 1.0, IDLER_XY - 8.0, IDLER_XY + 8.0, z_bot, 91.5, op="join", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_IdlerClevisY_Top", 200.5, th.WALL_IN + 1.0, IDLER_XY - 8.0, IDLER_XY + 8.0, 106.5, 112.0, op="join", target="Q1_LGantry_Box"),
        # Floating T8x8 POM nut housing bosses (Ø28 mm OD -> >= 2.25 mm wall outside Ø18.8 BCD M3 inserts!)
        *th.cyl_z_cmds("Q1_LG_NutBossN", LS_XY, LS_BACK, 28.0, z_bot + 13.0, z_top, op="join", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_NutBossE", LS_BACK, LS_XY, 28.0, z_bot + 13.0, z_top, op="join", target="Q1_LGantry_Box"),
        # --- FUNCTIONAL CHANNELS, POCKETS & FASTENER BORES ---
        # Straight-line GT2 return belt channels (North upper Z=132.5..145.5, East lower Z=92.5..105.5; Y/X=211.0..216.5 -> +1.5 mm wall to NutM3!)
        *th.box_cmds("Q1_LG_BeltChanN", IDLER_XY, MX_X, 211.0, 216.5, 132.5, 145.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_BeltChanE", 211.0, 216.5, IDLER_XY, MY_Y, 92.5, 105.5, op="cut", target="Q1_LGantry_Box"),
        # Idler pockets + Ø5.2 mm vertical M5 shaft bores
        *th.box_cmds("Q1_LG_IdlerSlotX", IDLER_XY - 9.0, IDLER_XY + 9.0, 199.5, 218.0, 131.5, 146.5, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_IdlerPinX", IDLER_XY, MX_Y, 5.2, 125.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_IdlerSlotY", 199.5, 218.0, IDLER_XY - 9.0, IDLER_XY + 9.0, 91.5, 106.5, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_IdlerPinY", MY_X, IDLER_XY, 5.2, z_bot - 1.0, 113.0, op="cut", target="Q1_LGantry_Box"),
        # Motor_X & Motor_Y 20T pulley wells (100% open to front belt run + Ø22.4 pilot relief!)
        *th.box_cmds("Q1_LG_PulleyWellX", MX_X - 9.2, MX_X + 9.2, 198.0, 218.0, 129.5, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_PilotWellX", MX_X, MX_Y, 22.6, z_top - 2.5, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_PulleyWellY", 198.0, 218.0, MY_Y - 9.2, MY_Y + 9.2, z_bot - 1.0, 108.5, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_PilotWellY", MY_X, MY_Y, 22.6, z_bot - 1.0, z_bot + 2.5, op="cut", target="Q1_LGantry_Box"),
        # POM nut barrel bores (standard Ø10.2 mm T8 POM barrel -> Ø10.4 mm bore -> 1.85 mm solid wall to M3 inserts!)
        *th.cyl_z_cmds("Q1_LG_NutHoleN", LS_XY, LS_BACK, 10.4, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_NutHoleE", LS_BACK, LS_XY, 10.4, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_NutM3N", nut_n_m3, th.M3_INSERT_DIA, z_top - 8.5, z_top + 0.5, target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_NutM3E", nut_e_m3, th.M3_INSERT_DIA, z_top - 8.5, z_top + 0.5, target="Q1_LGantry_Box"),
        # Rounded lightening pockets in quiet zones (strictly clear of MGN9 inserts, belt channels & bosses!)
        *th.poly_y_cmds("Q1_LG_PktN1", [(62.0, 94.0), (104.0, 94.0), (104.0, 126.0), (62.0, 126.0)], 217.5, 228.0, radii=3.0, op="cut", target="Q1_LGantry_Box"),
        *th.poly_y_cmds("Q1_LG_PktN2", [(114.0, 94.0), (156.0, 94.0), (156.0, 126.0), (114.0, 126.0)], 217.5, 228.0, radii=3.0, op="cut", target="Q1_LGantry_Box"),
        *th.poly_x_cmds("Q1_LG_PktE1", [(62.0, 112.0), (104.0, 112.0), (104.0, 144.0), (62.0, 144.0)], 217.5, 228.0, radii=3.0, op="cut", target="Q1_LGantry_Box"),
        *th.poly_x_cmds("Q1_LG_PktE2", [(114.0, 112.0), (156.0, 112.0), (156.0, 144.0), (114.0, 144.0)], 217.5, 228.0, radii=3.0, op="cut", target="Q1_LGantry_Box"),
        # Real 20 mm MGN9 M3 insert arrays + 20x20 MGN12H bolt patterns + MotorShim inserts + D2F-L M2 holes
        *th.multi_hole_y_cmds("Q1_LG_MGN9N_M3", th.WALL_IN - 0.5, th.WALL_IN + 6.0, mgn9_n_xz, th.M3_INSERT_DIA, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN9E_M3", th.WALL_IN - 0.5, th.WALL_IN + 6.0, mgn9_e_yz, th.M3_INSERT_DIA, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_MGN12N_M3", th.WALL_OUT - 7.0, th.WALL_OUT + 0.5, mgn12_n_xz, th.M3_CLEAR_DIA, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN12E_M3", th.WALL_OUT - 7.0, th.WALL_OUT + 0.5, mgn12_e_yz, th.M3_CLEAR_DIA, target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_ShimX_M3", shim_x_m3, th.M3_INSERT_DIA, z_top - 7.0, z_top + 1.0, target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_ShimY_M3", shim_y_m3, th.M3_INSERT_DIA, z_bot - 1.0, z_bot + 7.0, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_EndstopX_M2", th.WALL_IN - 0.5, th.WALL_IN + 5.0, [(186.5, 114.0), (196.0, 114.0)], th.M2_PILOT_DIA, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_EndstopY_M2", th.WALL_IN - 0.5, th.WALL_IN + 5.0, [(186.5, 124.0), (196.0, 124.0)], th.M2_PILOT_DIA, target="Q1_LGantry_Box"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_top_cpap_manifold_v4() -> Path:
    """01_cpap_top_manifold.sc — Hollow Orange Y-Splitter Plenum w/ Ribbed Ø15 Hose Barbs & Top-Beam M3 Ears."""
    out = PARTS_DIR / "01_cpap_top_manifold.sc"
    mani_y = th.ZPOST_IN - 10.0  # 230.0
    zt = th.TOWER_Z_TOP
    mount_m3 = [(-40.0, 248.0), (-20.0, 248.0), (20.0, 248.0), (40.0, 248.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Top_YManifold", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds(
            "CPAP_Y_Body",
            [(-46.0, mani_y - 9.0), (46.0, mani_y - 9.0), (46.0, th.FRAME_OUT - 1.0), (-46.0, th.FRAME_OUT - 1.0)],
            zt + 0.2, zt + 22.0, radii=3.0, color=th.COL_ASA_ACCENT,
        ),
        *th.cyl_z_cmds("CPAP_Y_PortR", 36.0, mani_y, 18.0, zt - 8.0, zt + 18.0, op="join", target="CPAP_Y_Body"),
        *th.cyl_z_cmds("CPAP_Y_PortL", -36.0, mani_y, 18.0, zt - 8.0, zt + 18.0, op="join", target="CPAP_Y_Body"),
        # Hollow internal Y-plenum + downward Ø13 bores + rear WS7040 intake bore + 4x top-beam M3 holes!
        *th.box_cmds("CPAP_Y_Chamber", -38.0, 38.0, mani_y - 5.5, mani_y + 7.5, zt + 3.0, zt + 19.0, op="cut", target="CPAP_Y_Body"),
        *th.cyl_z_cmds("CPAP_Y_BoreR", 36.0, mani_y, 13.0, zt - 9.0, zt + 12.0, op="cut", target="CPAP_Y_Body"),
        *th.cyl_z_cmds("CPAP_Y_BoreL", -36.0, mani_y, 13.0, zt - 9.0, zt + 12.0, op="cut", target="CPAP_Y_Body"),
        *th.cyl_y_cmds("CPAP_Y_InletCut", 0.0, zt + 11.0, mani_y + 4.0, th.FRAME_OUT + 1.0, 15.0, op="cut", target="CPAP_Y_Body"),
        *th.multi_hole_z_cmds("CPAP_Y_BeamM3", mount_m3, th.M3_CLEAR_DIA, zt - 0.5, zt + 23.0, target="CPAP_Y_Body"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. SENDCUTSEND FLAT 6061-T6 HARDWARE (`02_scs_*`)
# ==============================================================================

def build_scs_corner_flex_tab() -> Path:
    """02_scs_corner_flex_tab.sc — Flat 2.5 mm 6061-T6 Slotted Compliance Tab (built axis-aligned -> 0 custom planes!).
    Inserted at 135 deg between 45-deg Corner MGN12H carriage & L-gantry chamfer!
    """
    out = PARTS_DIR / "02_scs_corner_flex_tab.sc"
    mgn12_xz = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]
    mount_xz = [(-10.0, -19.0), (10.0, -19.0), (10.0, 19.0), (-10.0, 19.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_CornerFlexTab_6061", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds(
            "Q1_SCS_CornerFlexTab",
            [(-14.0, -23.0), (14.0, -23.0), (14.0, 23.0), (-14.0, 23.0)],
            0.05, 2.45, radii=2.0, color=th.COL_ALUM_SCS,
        ),
        # Real 20x20 mm MGN12H M3 holes + 4x outer L-gantry clamp M3 holes + twin flexural relief slots!
        *th.multi_hole_y_cmds("FlexTab_MGN12_M3", -0.5, 3.0, mgn12_xz, th.M3_CLEAR_DIA, target="Q1_SCS_CornerFlexTab"),
        *th.multi_hole_y_cmds("FlexTab_LG_M3", -0.5, 3.0, mount_xz, th.M3_CLEAR_DIA, target="Q1_SCS_CornerFlexTab"),
        *th.poly_y_cmds("FlexTab_SlotTop", [(-11.0, 13.5), (11.0, 13.5), (11.0, 15.5), (-11.0, 15.5)], -0.5, 3.0, radii=0.8, op="cut", target="Q1_SCS_CornerFlexTab"),
        *th.poly_y_cmds("FlexTab_SlotBot", [(-11.0, -15.5), (11.0, -15.5), (11.0, -13.5), (-11.0, -13.5)], -0.5, 3.0, radii=0.8, op="cut", target="Q1_SCS_CornerFlexTab"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_scs_flat_hardware_q1() -> Path:
    """02_scs_flat_hardware_q1.sc — Flat SendCutSend 6061-T6 Plates (Motor Shims X/Y, Top Seam Ties, Bowden Bracket)."""
    out = PARTS_DIR / "02_scs_flat_hardware_q1.sc"
    z_bot, z_top = th.Z_LG_BOT, th.Z_LG_TOP
    zt = th.TOWER_Z_TOP
    mx_holes = [(MX_X - 15.5, MX_Y - 15.5), (MX_X + 15.5, MX_Y - 15.5),
                (MX_X + 15.5, MX_Y + 15.5), (MX_X - 15.5, MX_Y + 15.5),
                (MX_X - 18.0, th.WALL_IN + 4.5), (MX_X + 18.0, th.WALL_IN + 4.5)]
    my_holes = [(MY_X - 15.5, MY_Y - 15.5), (MY_X + 15.5, MY_Y - 15.5),
                (MY_X + 15.5, MY_Y + 15.5), (MY_X - 15.5, MY_Y + 15.5),
                (th.WALL_IN + 4.5, MY_Y - 18.0), (th.WALL_IN + 4.5, MY_Y + 18.0)]
    ext_holes = [(ME_XY - 15.5, ME_XY - 15.5), (ME_XY + 15.5, ME_XY - 15.5),
                 (ME_XY + 15.5, ME_XY + 15.5), (ME_XY - 15.5, ME_XY + 15.5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_SCS_FlatHardware", parent="root", activate=True, grounded=True),
        # 2.0 mm 6061-T6 Motor_X heat-spreader shim (Z = 152.5..154.5 -> +0.5 mm clear above UpperX Z-truss!)
        *th.poly_z_cmds(
            "Q1_MotorShim_X",
            [(MX_X - 21.5, MX_Y - 21.5), (MX_X + 21.5, MX_Y - 21.5),
             (MX_X + 21.5, MX_Y + 21.5), (MX_X - 21.5, MX_Y + 21.5)],
            z_top + 0.5, z_top + 2.5, radii=2.5, color=th.COL_ALUM_SCS,
        ),
        *th.cyl_z_cmds("Q1_MotorShim_X_Bore", MX_X, MX_Y, 22.8, z_top, z_top + 3.0, op="cut", target="Q1_MotorShim_X"),
        *th.multi_hole_z_cmds("Q1_MotorShim_X_M3", mx_holes, th.M3_CLEAR_DIA, z_top, z_top + 3.0, target="Q1_MotorShim_X"),
        # 2.0 mm 6061-T6 Motor_Y heat-spreader shim (Z = 83.5..85.5 -> +0.5 mm clear below LowerY Z-truss!)
        *th.poly_z_cmds(
            "Q1_MotorShim_Y",
            [(MY_X - 21.5, MY_Y - 21.5), (MY_X + 21.5, MY_Y - 21.5),
             (MY_X + 21.5, MY_Y + 21.5), (MY_X - 21.5, MY_Y + 21.5)],
            z_bot - 2.5, z_bot - 0.5, radii=2.5, color=th.COL_ALUM_SCS,
        ),
        *th.cyl_z_cmds("Q1_MotorShim_Y_Bore", MY_X, MY_Y, 22.8, z_bot - 3.0, z_bot, op="cut", target="Q1_MotorShim_Y"),
        *th.multi_hole_z_cmds("Q1_MotorShim_Y_M3", my_holes, th.M3_CLEAR_DIA, z_bot - 3.0, z_bot, target="Q1_MotorShim_Y"),
        # 3.0 mm 6061-T6 Top Frame Seam Tie-Plates w/ M5 mounting bores
        *th.box_cmds("Q1_SCS_TieN_Top", 0.0, 38.0, th.FRAME_OUT, th.FRAME_OUT + 3.0, zt - 20.0, zt, color=th.COL_ALUM_SCS),
        *th.multi_hole_y_cmds("Q1_TieN_M5", th.FRAME_OUT - 0.5, th.FRAME_OUT + 3.5, [(10.0, zt - 10.0), (28.0, zt - 10.0)], th.M5_CLEAR_DIA, target="Q1_SCS_TieN_Top"),
        *th.box_cmds("Q1_SCS_TieE_Top", th.FRAME_OUT, th.FRAME_OUT + 3.0, 0.0, 38.0, zt - 20.0, zt, color=th.COL_ALUM_SCS),
        *th.multi_hole_x_cmds("Q1_TieE_M5", th.FRAME_OUT - 0.5, th.FRAME_OUT + 3.5, [(10.0, zt - 10.0), (28.0, zt - 10.0)], th.M5_CLEAR_DIA, target="Q1_SCS_TieE_Top"),
        # Frame-mounted Bowden extruder housing block (orange ASA) atop NE corner tower
        *th.poly_z_cmds(
            "Q1_BowdenExtBody",
            [(ME_XY - 19.5, ME_XY - 19.5), (ME_XY + 19.5, ME_XY - 19.5),
             (ME_XY + 19.5, ME_XY + 19.5), (ME_XY - 19.5, ME_XY + 19.5)],
            zt, zt + 26.0, radii=2.0, color=th.COL_ASA_ACCENT,
        ),
        *th.cyl_z_cmds("Q1_BowdenExtBore", ME_XY, ME_XY, 23.0, zt + 1.0, zt + 27.0, op="cut", target="Q1_BowdenExtBody"),
        *th.multi_hole_z_cmds("Q1_BowdenExtM3", ext_holes, th.M3_CLEAR_DIA, zt - 0.5, zt + 27.0, target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 4. COMPLETE XY & Z MOTION HARDWARE (`03_motion_hardware_q1.sc`)
# ==============================================================================

def build_motion_hardware_q1(cx_w: float = th.CX_NOM, cy_w: float = th.CY_NOM) -> Path:
    """03_motion_hardware_q1.sc — Production XY GT2 Belt Loops, Stacked F695-2RS Idlers, Belt Clamps,
    Dual T8x8 Z-Leadscrews, 608ZZ Bearings, Flanged POM Nuts, Bottom Z-Sync Belt & Omron D2F-L Endstops.
    """
    out = PARTS_DIR / "03_motion_hardware_q1.sc"
    z_bot, z_top = th.Z_LG_BOT, th.Z_LG_TOP
    z_tp = th.BASE_Z_TOP  # -76.0

    # North X-drive belt loop (Z = 136..142, front Y=201.7..203.1, return Y=213.9..215.3)
    # East Y-drive belt loop  (Z = 96..102,  front X=201.7..203.1, return X=213.9..215.3)
    b_front0, b_front1 = MX_Y - BELT_R_PITCH - 0.7, MX_Y - BELT_R_PITCH + 0.7   # 201.7 .. 203.1
    b_ret0, b_ret1 = MX_Y + BELT_R_PITCH - 0.7, MX_Y + BELT_R_PITCH + 0.7       # 213.9 .. 215.3

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Motion_Hardware", parent="root", activate=True, grounded=True),

        # --- 1. NORTH X-DRIVE: STACKED F695-2RS IDLER + M5 PIN + 6 mm GT2 BELT LOOP + MOVING BELT CLAMP ---
        *th.cyl_z_cmds("Q1_IdlerX_Pin", IDLER_XY, MX_Y, 4.9, 126.5, z_top - 0.5, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("Q1_IdlerX_Bear", IDLER_XY, MX_Y, 12.6, 133.2, 144.8, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerX_FlBot", IDLER_XY, MX_Y, 15.0, 132.2, 133.4, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_FlTop", IDLER_XY, MX_Y, 15.0, 144.6, 145.8, op="join", target="Q1_IdlerX_Bear"),
        *th.cyl_z_cmds("Q1_IdlerX_Bore", IDLER_XY, MX_Y, 5.1, 131.5, 146.5, op="cut", target="Q1_IdlerX_Bear"),
        # 6 mm GT2 Belt Loop X (front run + return run + idler/pulley semicircular wraps — 0 hit on pulleys/bearings!)
        *th.box_cmds("Q1_BeltX_Loop", IDLER_XY, MX_X, b_front0, b_front1, 136.0, 142.0, color=th.COL_BELT),
        *th.box_cmds("Q1_BeltX_Ret", IDLER_XY, MX_X, b_ret0, b_ret1, 136.0, 142.0, op="join", target="Q1_BeltX_Loop"),
        *th.cyl_z_cmds("Q1_BeltX_WrapL", IDLER_XY, MX_Y, 14.0, 136.0, 142.0, op="join", target="Q1_BeltX_Loop"),
        *th.cyl_z_cmds("Q1_BeltX_WrapR", MX_X, MX_Y, 14.0, 136.0, 142.0, op="join", target="Q1_BeltX_Loop"),
        *th.cyl_z_cmds("Q1_BeltX_CutL", IDLER_XY, MX_Y, 12.8, 135.5, 142.5, op="cut", target="Q1_BeltX_Loop"),
        *th.cyl_z_cmds("Q1_BeltX_CutR", MX_X, MX_Y, 12.5, 135.5, 142.5, op="cut", target="Q1_BeltX_Loop"),
        # Moving toothed GT2 belt clamp block bolted to LowerY RootTab ear (Y = 199.05 .. 201.65 -> 0 hit!)
        *th.box_cmds("Q1_BeltClamp_X", cx_w - 4.0, cx_w + 7.0, th.MGN9H_FACE + 0.05, b_front0 - 0.05, 135.0, 143.0, color=th.COL_ASA_ACCENT),
        *th.multi_hole_y_cmds("Q1_BeltClamp_X_M3", th.MGN9H_FACE - 0.5, b_front0 + 0.5, [(cx_w - 1.5, 139.0), (cx_w + 4.5, 139.0)], th.M3_CLEAR_DIA, target="Q1_BeltClamp_X"),

        # --- 2. EAST Y-DRIVE: EXACT MIRROR STACKED F695-2RS IDLER + 6 mm GT2 BELT LOOP + MOVING BELT CLAMP ---
        *th.cyl_z_cmds("Q1_IdlerY_Pin", MY_X, IDLER_XY, 4.9, z_bot + 0.5, 111.5, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("Q1_IdlerY_Bear", MY_X, IDLER_XY, 12.6, 93.2, 104.8, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_IdlerY_FlBot", MY_X, IDLER_XY, 15.0, 92.2, 93.4, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_FlTop", MY_X, IDLER_XY, 15.0, 104.6, 105.8, op="join", target="Q1_IdlerY_Bear"),
        *th.cyl_z_cmds("Q1_IdlerY_Bore", MY_X, IDLER_XY, 5.1, 91.5, 106.5, op="cut", target="Q1_IdlerY_Bear"),
        *th.box_cmds("Q1_BeltY_Loop", b_front0, b_front1, IDLER_XY, MY_Y, 96.0, 102.0, color=th.COL_BELT),
        *th.box_cmds("Q1_BeltY_Ret", b_ret0, b_ret1, IDLER_XY, MY_Y, 96.0, 102.0, op="join", target="Q1_BeltY_Loop"),
        *th.cyl_z_cmds("Q1_BeltY_WrapL", MY_X, IDLER_XY, 14.0, 96.0, 102.0, op="join", target="Q1_BeltY_Loop"),
        *th.cyl_z_cmds("Q1_BeltY_WrapR", MY_X, MY_Y, 14.0, 96.0, 102.0, op="join", target="Q1_BeltY_Loop"),
        *th.cyl_z_cmds("Q1_BeltY_CutL", MY_X, IDLER_XY, 12.8, 95.5, 102.5, op="cut", target="Q1_BeltY_Loop"),
        *th.cyl_z_cmds("Q1_BeltY_CutR", MY_X, MY_Y, 12.5, 95.5, 102.5, op="cut", target="Q1_BeltY_Loop"),
        *th.box_cmds("Q1_BeltClamp_Y", th.MGN9H_FACE + 0.05, b_front0 - 0.05, cy_w - 4.0, cy_w + 7.0, 95.0, 103.0, color=th.COL_ASA_ACCENT),
        *th.multi_hole_x_cmds("Q1_BeltClamp_Y_M3", th.MGN9H_FACE - 0.5, b_front0 + 0.5, [(cy_w - 1.5, 99.0), (cy_w + 4.5, 99.0)], th.M3_CLEAR_DIA, target="Q1_BeltClamp_Y"),

        # --- 3. DUAL SYNCED T8x8 Z-LEADSCREWS + 608ZZ BEARINGS + PULLEYS + FLANGED POM NUTS + BOTTOM SYNC BELT ---
        *th.cyl_z_cmds("Q1_Leadscrew_N", LS_XY, LS_BACK, 8.0, z_tp + 2.2, th.TOWER_Z_TOP - 24.0, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("Q1_Leadscrew_E", LS_BACK, LS_XY, 8.0, z_tp + 2.2, th.TOWER_Z_TOP - 24.0, color=th.COL_STEEL_RAIL),
        # 608ZZ bottom bearings seated cleanly in Q1_Frame_Base bearing pockets (Z = -73.8 .. -66.8)
        *th.cyl_z_cmds("Q1_608ZZ_N", LS_XY, LS_BACK, 21.9, z_tp + 2.2, z_tp + 9.2, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("Q1_608ZZ_N_Bore", LS_XY, LS_BACK, 8.3, z_tp + 1.5, z_tp + 10.0, op="cut", target="Q1_608ZZ_N"),
        *th.cyl_z_cmds("Q1_608ZZ_E", LS_BACK, LS_XY, 21.9, z_tp + 2.2, z_tp + 9.2, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("Q1_608ZZ_E_Bore", LS_BACK, LS_XY, 8.3, z_tp + 1.5, z_tp + 10.0, op="cut", target="Q1_608ZZ_E"),
        # 20T Bottom Z-Sync Pulleys (Z = -29.0 .. -16.0 -> aligned w/ Motor_Z pulley Z = -29.8 .. -14.8!)
        *th.cyl_z_cmds("Q1_ZPulley_N", LS_XY, LS_BACK, 18.0, -29.0, -16.0, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_ZPulley_N_Bore", LS_XY, LS_BACK, 8.3, -29.5, -15.5, op="cut", target="Q1_ZPulley_N"),
        *th.cyl_z_cmds("Q1_ZPulley_E", LS_BACK, LS_XY, 18.0, -29.0, -16.0, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("Q1_ZPulley_E_Bore", LS_BACK, LS_XY, 8.3, -29.5, -15.5, op="cut", target="Q1_ZPulley_E"),
        # Flanged floating POM anti-backlash nuts (real Ø10.0 mm T8 barrel + Ø25.0 mm flange bolting cleanly onto top face Z=152.05..155.0!)
        *th.cyl_z_cmds("Q1_POMNut_N", LS_XY, LS_BACK, 10.0, z_bot + 11.0, z_top + 3.0, color=th.COL_ASA_ACCENT),
        *th.cyl_z_cmds("Q1_POMNut_N_Flange", LS_XY, LS_BACK, 25.0, z_top + 0.05, z_top + 3.0, op="join", target="Q1_POMNut_N"),
        *th.cyl_z_cmds("Q1_POMNut_N_Bore", LS_XY, LS_BACK, 8.3, z_bot + 10.0, z_top + 4.0, op="cut", target="Q1_POMNut_N"),
        *th.cyl_z_cmds("Q1_POMNut_E", LS_BACK, LS_XY, 10.0, z_bot + 11.0, z_top + 3.0, color=th.COL_ASA_ACCENT),
        *th.cyl_z_cmds("Q1_POMNut_E_Flange", LS_BACK, LS_XY, 25.0, z_top + 0.05, z_top + 3.0, op="join", target="Q1_POMNut_E"),
        *th.cyl_z_cmds("Q1_POMNut_E_Bore", LS_BACK, LS_XY, 8.3, z_bot + 10.0, z_top + 4.0, op="cut", target="Q1_POMNut_E"),
        # Closed bottom Z-sync GT2 belt connecting Motor_Z stepped pulley (202,202) cleanly to N & E Z-pulleys (Z=-25.5..-19.5)!
        *th.poly_z_cmds(
            "Q1_ZBelt_Loop",
            [(LS_XY + 1.0, LS_BACK - 9.0), (MZ_XY - 2.0, MZ_XY + 6.8), (MZ_XY - 1.0, MZ_XY + 5.2), (LS_XY + 1.0, LS_BACK - 10.6)],
            -25.5, -19.5, radii=0.0, color=th.COL_BELT,
        ),
        *th.poly_z_cmds(
            "Q1_ZBelt_ArmN_In",
            [(LS_XY - 1.0, LS_BACK - 6.8), (MZ_XY - 5.5, MZ_XY - 3.5), (MZ_XY - 4.5, MZ_XY - 4.9), (LS_XY - 1.0, LS_BACK - 8.4)],
            -25.5, -19.5, radii=0.0, op="join", target="Q1_ZBelt_Loop",
        ),
        *th.poly_z_cmds(
            "Q1_ZBelt_ArmE_Out",
            [(LS_BACK - 9.0, LS_XY + 1.0), (MZ_XY + 6.8, MZ_XY - 2.0), (MZ_XY + 5.2, MZ_XY - 1.0), (LS_BACK - 10.6, LS_XY + 1.0)],
            -25.5, -19.5, radii=0.0, op="join", target="Q1_ZBelt_Loop",
        ),
        *th.poly_z_cmds(
            "Q1_ZBelt_ArmE_In",
            [(LS_BACK - 6.8, LS_XY - 1.0), (MZ_XY - 3.5, MZ_XY - 5.5), (MZ_XY - 4.9, MZ_XY - 4.5), (LS_BACK - 8.4, LS_XY - 1.0)],
            -25.5, -19.5, radii=0.0, op="join", target="Q1_ZBelt_Loop",
        ),
        *th.cyl_z_cmds("Q1_ZBelt_WrapZ", MZ_XY, MZ_XY, 14.2, -25.5, -19.5, op="join", target="Q1_ZBelt_Loop"),
        *th.cyl_z_cmds("Q1_ZBelt_WrapN", LS_XY, LS_BACK, 19.8, -25.5, -19.5, op="join", target="Q1_ZBelt_Loop"),
        *th.cyl_z_cmds("Q1_ZBelt_WrapE", LS_BACK, LS_XY, 19.8, -25.5, -19.5, op="join", target="Q1_ZBelt_Loop"),
        *th.cyl_z_cmds("Q1_ZBelt_CutZ", MZ_XY, MZ_XY, 12.6, -26.0, -19.0, op="cut", target="Q1_ZBelt_Loop"),
        *th.cyl_z_cmds("Q1_ZBelt_CutN", LS_XY, LS_BACK, 18.4, -26.0, -19.0, op="cut", target="Q1_ZBelt_Loop"),
        *th.cyl_z_cmds("Q1_ZBelt_CutE", LS_BACK, LS_XY, 18.4, -26.0, -19.0, op="cut", target="Q1_ZBelt_Loop"),

        # --- 4. STATIONARY OMRON D2F-L MICROSWITCH ENDSTOPS (CLEAR OF BOTH BELTS & MGN9H!) ---
        *th.box_cmds("Q1_Endstop_X", 185.0, 197.8, th.WALL_IN - 6.0, th.WALL_IN - 0.2, 110.5, 117.5, color=th.COL_WIRE_RED),
        *th.box_cmds("Q1_Endstop_Y", th.WALL_IN - 6.0, th.WALL_IN - 0.2, 185.0, 197.8, 120.5, 127.5, color=th.COL_WIRE_RED),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 5. ASSEMBLIES (`asm_toolhead_exploded`, `asm_quad_corner_module`, `asm_quadrinator_blockout`)
# ==============================================================================

def build_asm_toolhead_exploded_v4() -> Path:
    """Clean exploded view of all 8 modular production toolhead parts for engineering inspection!"""
    out = CAD_DIR / "asm_toolhead_exploded.sc"
    m_sad_base = th.tilted_hotend_matrix(th.TIP_NOMINAL, clock_deg=0.0)
    m_chc_base = th.tilted_hotend_matrix(th.TIP_NOMINAL, clock_deg=th.MELTZONE_CLOCK_DEG)

    # Explode offsets along toolhead axis (+ez) & vertical Z for crystal-clear bolt/hole visibility!
    def shift_along_toolhead(m: List[float], d_lx: float, d_ly: float, d_lz: float) -> List[float]:
        px, py, pz = th.apply_mat(m, (d_lx, d_ly, d_lz))
        res = list(m)
        res[3], res[7], res[11] = px, py, pz
        return res

    m_chc = shift_along_toolhead(m_chc_base, 0.0, 0.0, -26.0)
    m_ring = shift_along_toolhead(m_sad_base, 0.0, 0.0, -10.0)
    m_sad = shift_along_toolhead(m_sad_base, 0.0, 0.0, 4.0)
    m_duct = shift_along_toolhead(m_sad_base, 20.0, -14.0, -14.0)
    m_fan = th.matmul(shift_along_toolhead(m_sad_base, 20.0, 0.0, 4.0), th.rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5 + th.NOZ_SHIFT))

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(PARTS_DIR / "02_scs_thermal_ring.sc", name="TH_SCS_ThermalRing", parent=0, matrix=m_ring),
        sc.insert_design(PARTS_DIR / "01_toolhead_saddle_pacf.sc", name="Toolhead_Saddle_PACF", parent=0, matrix=m_sad),
        sc.insert_design(PARTS_DIR / "01_cpap_nozzle_duct.sc", name="CPAP_Nozzle_Duct", parent=0, matrix=m_duct),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=m_fan),
        sc.insert_design(PARTS_DIR / "01_crossing_lower_pacf.sc", name="Crossing_Lower_PACF", parent=0, matrix=sc.translation_matrix(0, 0, 16.0)),
        sc.insert_design(PARTS_DIR / "01_crossing_upper_pacf.sc", name="Crossing_Upper_PACF", parent=0, matrix=sc.translation_matrix(0, 0, 42.0)),
        sc.insert_design(PARTS_DIR / "01_toolhead_ptfe.sc", name="Toolhead_PTFE", parent=0, matrix=sc.translation_matrix(0, 0, 22.0)),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_quad_corner_v4(
    cx_w: float = th.CX_NOM,
    cy_w: float = th.CY_NOM,
    p_low: Path | None = None,
    p_up: Path | None = None,
    p_ptfe: Path | None = None,
    p_hose: Path | None = None,
    include_hose: bool = False,
    out_path: Path | None = None,
) -> Path:
    out = out_path or (CAD_DIR / "asm_quad_corner_module.sc")
    p_low = p_low or (PARTS_DIR / "01_crossing_lower_pacf.sc")
    p_up = p_up or (PARTS_DIR / "01_crossing_upper_pacf.sc")
    p_ptfe = p_ptfe or (PARTS_DIR / "01_toolhead_ptfe.sc")
    p_hose = p_hose or (PARTS_DIR / "01_cpap_hose_q1.sc")

    # Build stroke-dependent Z-trusses & motion hardware
    p_zt_low, p_zt_up = th.build_scs_ztruss_parts(cx_w, cy_w)
    p_motion = build_motion_hardware_q1(cx_w, cy_w)

    z_mgn12_center = 0.5 * (th.Z_LG_BOT + th.Z_LG_TOP)  # 119.0 mm
    cant_rail_len = (th.MGN9H_FACE - th.STIFF_T) - th.CANT_TIP  # 193.0 mm
    p_mgn9c_y = build_ref_mgn9_clean(cant_rail_len, cy_w - th.CANT_TIP, "C", "00_ref_mgn9c_lower_y.sc")
    p_mgn9c_x = build_ref_mgn9_clean(cant_rail_len, cx_w - th.CANT_TIP, "C", "00_ref_mgn9c_upper_x.sc")

    outer_start = 5.0
    outer_len = 196.0
    p_mgn9h_n = build_ref_mgn9_clean(outer_len, (cx_w + 3.0) - outer_start, "H", "00_ref_mgn9h_outer_n.sc")
    p_mgn9h_e = build_ref_mgn9_clean(outer_len, (cy_w + 3.0) - outer_start, "H", "00_ref_mgn9h_outer_e.sc")
    p_mgn12 = build_ref_mgn12_z_clean(z_mgn12_center + 10.0, rail_len=300.0)

    tip_pose = (cx_w - th.D_CROSS, cy_w - th.D_CROSS, th.TIP_NOMINAL[2])
    m_saddle = th.tilted_hotend_matrix(tip_pose, clock_deg=0.0)
    m_chc = th.tilted_hotend_matrix(tip_pose, clock_deg=th.MELTZONE_CLOCK_DEG)
    m_fan2510 = th.matmul(m_saddle, th.rot_y_matrix(90.0, dx=14.5, dy=0.0, dz=63.5 + th.NOZ_SHIFT))

    m_mgn9_lower_y = th.rot_z_matrix(90.0, dx=cx_w, dy=th.CANT_TIP, dz=th.Z_LOW_RAIL_BOT)
    m_mgn9_upper_x = th.rot_x_matrix(180.0, dx=th.CANT_TIP, dy=cy_w, dz=th.Z_UP_RAIL_TOP)
    m_mgn9_outer_n = th.rot_x_matrix(90.0, dx=outer_start, dy=th.WALL_IN, dz=th.Z_LOW_STIFF_BOT + 11.0)
    m_mgn9_outer_e = [
        0.0,  0.0, -1.0, th.WALL_IN,
        1.0,  0.0,  0.0, outer_start,
        0.0, -1.0,  0.0, th.Z_UP_STIFF_TOP - 11.0,
    ]

    m_mgn12_n = th.rot_z_matrix(180.0, dx=14.0, dy=th.ZPOST_IN, dz=-10.0)
    m_mgn12_e = th.rot_z_matrix(90.0, dx=th.ZPOST_IN, dy=14.0, dz=-10.0)
    m_mgn12_ne = th.rot_z_matrix(135.0, dx=th.CORNER_RAIL_BASE_XY, dy=th.CORNER_RAIL_BASE_XY, dz=-10.0)
    # 45-deg Corner Flex Tab (Y=0..2.5 mapped along (-1/sqrt2, -1/sqrt2) from CORNER_CARR_FACE_XY -> CORNER_LG_CHAMFER_XY!)
    m_flex_tab = th.rot_z_matrix(135.0, dx=th.CORNER_CARR_FACE_XY, dy=th.CORNER_CARR_FACE_XY, dz=z_mgn12_center)

    # Motors: Motor_X TOP-DOWN on Z=154.5, Motor_Y BOTTOM-UP on Z=83.5, Motor_Z inside base cradle @ Z=-35.8, Motor_E on tower @ Z=336
    m_motor_x = th.rot_x_matrix(180.0, dx=MX_X, dy=MX_Y, dz=th.Z_LG_TOP + 2.5)
    m_motor_y = sc.translation_matrix(MY_X, MY_Y, th.Z_LG_BOT - 2.5)
    m_motor_z = sc.translation_matrix(MZ_XY, MZ_XY, -35.8)
    m_motor_e = th.rot_x_matrix(180.0, dx=ME_XY, dy=ME_XY, dz=th.TOWER_Z_TOP + 26.0)

    # 48V MCU Cartridge @ Y=228.0 + 4010 Active Cooling Fan mounted directly inside orange bezel @ Y=246..256!
    m_mcu = th.rot_x_matrix(-90.0, dx=116.0, dy=228.0, dz=-42.0)
    m_fan4010 = th.rot_x_matrix(-90.0, dx=116.0, dy=th.FRAME_OUT - 10.0, dz=-42.0)

    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "01_frame_base_q1.sc", name="Q1_Frame_Base", parent=0),
        sc.insert_design(PARTS_DIR / "01_frame_tower_q1.sc", name="Q1_Frame_Tower", parent=0),
        sc.insert_design(PARTS_DIR / "01_elec_door_bezel.sc", name="Q1_ElecDoor_Bezel", parent=0),
        sc.insert_design(PARTS_DIR / "01_lgantry_box_q1.sc", name="Q1_LGantry_Box", parent=0),
        sc.insert_design(PARTS_DIR / "02_scs_flat_hardware_q1.sc", name="Q1_SCS_FlatHardware", parent=0),
        sc.insert_design(PARTS_DIR / "02_scs_corner_flex_tab.sc", name="Q1_SCS_CornerFlexTab", parent=0, matrix=m_flex_tab),
        sc.insert_design(p_zt_low, name="Q1_SCS_ZTruss_LowerY", parent=0),
        sc.insert_design(p_zt_up, name="Q1_SCS_ZTruss_UpperX", parent=0),
        sc.insert_design(p_motion, name="Q1_Motion_Hardware", parent=0),
        sc.insert_design(p_low, name="Q1_CrossingLowerPACF", parent=0),
        sc.insert_design(p_up, name="Q1_CrossingUpperPACF", parent=0),
        sc.insert_design(p_ptfe, name="Q1_PTFE_Tube", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL_Q1", parent=0, matrix=m_chc),
        sc.insert_design(PARTS_DIR / "02_scs_thermal_ring.sc", name="Q1_SCS_ThermalRing", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "01_toolhead_saddle_pacf.sc", name="Q1_ToolheadSaddle", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "01_cpap_nozzle_duct.sc", name="Q1_CPAP_NozzleDuct", parent=0, matrix=m_saddle),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan2510_Q1", parent=0, matrix=m_fan2510),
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
        sc.insert_design(PARTS_DIR / "00_ref_skr_pico.sc", name="Ref_QuadMCU_48V_Q1", parent=0, matrix=m_mcu),
        sc.insert_design(PARTS_DIR / "00_ref_fan_4010.sc", name="Ref_Fan4010_Q1", parent=0, matrix=m_fan4010),
    ]
    if include_hose:
        cmds.append(sc.insert_design(p_hose, name="Q1_CPAP_OverheadHose", parent=0))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_asm_full_v4(p_hose_q1: Path, p_hose_q2: Path) -> Path:
    out = CAD_DIR / "asm_quadrinator_blockout.sc"
    p_ymani = build_top_cpap_manifold_v4()
    p_central = build_ref_central_elec_deck_v4()
    cpap_dy = th.FRAME_OUT + 4.0  # 260.0
    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_bed_stack.sc", name="Stationary_Bed_Stack", parent=0),
        sc.insert_design(PARTS_DIR / "00_ref_benchy_midprint.sc", name="MidPrint_Benchy_Ref", parent=0),
        sc.insert_design(p_central, name="Central_Electronics_Deck", parent=0),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_1_NE", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_2_NW", parent=0, matrix=th.rot_z_matrix(90.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_3_SW", parent=0, matrix=th.rot_z_matrix(180.0), reuse=True),
        sc.insert_design(CAD_DIR / "asm_quad_corner_module.sc", name="Quadrant_4_SE", parent=0, matrix=th.rot_z_matrix(270.0), reuse=True),
        sc.insert_design(p_hose_q1, name="CPAP_Hose_Q1_to_North", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_hose_q2, name="CPAP_Hose_Q2_to_North", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_hose_q1, name="CPAP_Hose_Q3_to_South", parent=0, matrix=th.rot_z_matrix(180.0), reuse=True),
        sc.insert_design(p_hose_q2, name="CPAP_Hose_Q4_to_South", parent=0, matrix=th.rot_z_matrix(180.0), reuse=True),
        sc.insert_design(p_ymani, name="CPAP_YManifold_North", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_ymani, name="CPAP_YManifold_South", parent=0, matrix=th.rot_z_matrix(180.0), reuse=True),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_Top_North", parent=0, matrix=th.rot_x_matrix(-90.0, dx=0.0, dy=cpap_dy, dz=th.TOWER_Z_TOP + 12.0)),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="WS7040_Top_South", parent=0, matrix=th.rot_x_matrix(90.0, dx=0.0, dy=-cpap_dy, dz=th.TOWER_Z_TOP + 12.0), reuse=True),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 6. RIGOROUS B-REP INTERFERENCE AUDIT (STATIC + FULL 138 mm STROKE!)
# ==============================================================================

def check_interference(sc_path: Path, label: str) -> int:
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=sc_path, results=True)
    res0 = res[0] if isinstance(res, list) else res.get("results", [{}])[0]
    interfs = res0.get("interferences", [])
    n = len(interfs)
    print(f"  [B-Rep Interference] {label:44s}: {n} hits")
    for hit in interfs[:15]:
        bb = hit.get("bbox", {})
        ctr = hit.get("center", [])
        cstr = f"ctr=({ctr[0]:.1f},{ctr[1]:.1f},{ctr[2]:.1f})" if len(ctr) == 3 else ""
        print(f"     ! {hit.get('a')} <-> {hit.get('b')}  vol={hit.get('volume_mm3', 0):.2f} mm3  {cstr}")
    if n > 15:
        print(f"     ... (+{n - 15} more)")
    return n


def run_kinematic_stroke_audit_v4() -> Dict[str, int]:
    poses = {
        "Stroke_10mmCrossover_(-10.0,-10.0)": (-10.0, -10.0),
        "Stroke_OuterCorner_(128.0,128.0)":   (128.0, 128.0),
        "Stroke_SeamNorth_(-10.0,128.0)":     (-10.0, 128.0),
        "Stroke_SeamEast_(128.0,-10.0)":      (128.0, -10.0),
    }
    results: Dict[str, int] = {}
    tmp_asm = CAD_DIR / "_tmp_stroke_check_v4.sc"
    for label, (tx, ty) in poses.items():
        cx_p, cy_p = tx + th.D_CROSS, ty + th.D_CROSS
        p_low, p_up, p_ptfe, p_hose_q1, _ = th.build_crossing_2piece_detail(cx_p, cy_p, build_full_hose=False)
        build_asm_quad_corner_v4(cx_p, cy_p, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False, out_path=tmp_asm)
        results[label] = check_interference(tmp_asm, label)
    if tmp_asm.exists():
        tmp_asm.unlink()
    # Restore nominal canonical parts & assemblies
    p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2 = th.build_crossing_2piece_detail(th.CX_NOM, th.CY_NOM, build_full_hose=True)
    build_asm_quad_corner_v4(th.CX_NOM, th.CY_NOM, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False)
    build_asm_full_v4(p_hose_q1, p_hose_q2)
    return results


def main() -> None:
    PARTS_DIR.mkdir(parents=True, exist_ok=True)
    print("1/4 Building Phase-4 (Rev 4.0) detailed COTS refs & toolhead/crossing/Z-truss parts...")
    build_ref_nema17_v4()
    build_ref_mcu_48v_cartridge()
    th.build_ref_fan_4010()
    asm_th = th.build_asm_toolhead_detail_v4()
    asm_exp = build_asm_toolhead_exploded_v4()

    print("2/4 Building Phase-4 modular H2D frame, PA-CF L-gantry, SCS plates & full motion hardware...")
    build_frame_base_q1()
    build_elec_door_bezel()
    build_frame_tower_q1()
    build_lgantry_box_q1()
    build_scs_corner_flex_tab()
    build_scs_flat_hardware_q1()

    p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2 = th.build_crossing_2piece_detail(th.CX_NOM, th.CY_NOM, build_full_hose=True)
    asm_q1 = build_asm_quad_corner_v4(th.CX_NOM, th.CY_NOM, p_low, p_up, p_ptfe, p_hose_q1, include_hose=False)
    asm_full = build_asm_full_v4(p_hose_q1, p_hose_q2)

    print("3/4 Running Phase-4 B-Rep interference audit (static + 4x full + 138 mm stroke extremes!)...")
    n_th = check_interference(asm_th, "asm_toolhead_detail (V4 production)")
    n_q1 = check_interference(asm_q1, "asm_quad_corner_module (1/4 V4 unit)")
    n_full = check_interference(asm_full, "asm_quadrinator_blockout (4x V4 full)")
    stroke_res = run_kinematic_stroke_audit_v4()
    # Rebuild toolhead detail at nominal (crossing files were restored to nominal inside stroke audit)
    th.build_asm_toolhead_detail_v4()
    total_hits = n_th + n_q1 + n_full + sum(stroke_res.values())
    print(f"\n  === TOTAL PHASE-4 (REV 4.0) B-REP INTERFERENCES: {total_hits} ===\n")


if __name__ == "__main__":
    main()
