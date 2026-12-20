"""Quadrinator Rev 5.0 — Production Manufacturer-STEP & Ultra-Faithful COTS Reference Library.

Builds every COTS hardware reference `.sc` under `cad/parts/` with ZERO primitive proxy boxes:
  - `00_ref_ws7040_cpap.sc`      : REAL manufacturer STEP (`WS7040_24_v200N_CPAP.step`, 48 bodies)
  - `00_ref_ws7040_driver.sc`    : REAL manufacturer STEP (`WS7040_BLDC_Driver.step`, 46 bodies)
  - `00_ref_omron_d2f.sc`        : REAL manufacturer STEP (`Omron_D2F_Dock.step` -> stripped to genuine OMRON D2F)
  - `00_ref_chc_xl.sc`           : Exact Trianglelab CHC XL + 21 mm Plated-Copper Volcano matching user photo
                                   (6-fin Ø22 heatsink, Goliath Ø24 flange w/ eyelets, Cu heatbreak throat,
                                   nickel-Cu spine, white MCH ceramic, 3x stamped SS spring U-clips, PTFE wire
                                   exit w/ yellow zip-tie, translucent teal sock, Ø7.5 Cu sleeve, hex Volcano nozzle)
  - `00_ref_mgn9c_lower_y.sc`    : HIWIN MGN9C (191 mm) w/ Gothic raceway grooves, M3 rail CBs @ 20 mm pitch,
  - `00_ref_mgn9c_upper_x.sc`      3-piece steel core + green end-caps + black end-wipers + 15x10 M3 taps
  - `00_ref_mgn9h_outer_e.sc`    : HIWIN MGN9H (200 mm) w/ Gothic grooves, M3 rail CBs, steel core + green
  - `00_ref_mgn9h_outer_n.sc`      end-caps + black end-wipers + 15x16 M3 taps
  - `00_ref_mgn12h_280.sc`       : HIWIN MGN12H (300 mm Z) w/ Gothic grooves, M3 rail CBs @ 25 mm pitch,
                                   steel core + green end-caps + black wipers + 20x20 M3 taps
  - `00_ref_nema17_40.sc`        : StepperOnline 17HS16-2004S1 w/ octagonal chamfered endbells, ribbed black
                                   stator stack, JST-PH 6-pin rear connector, Ø22 pilot, 31x31 M3 taps, D-shaft,
                                   and true 20-tooth GT2 flanged aluminum pulley w/ dual M3 grub screws
  - `00_ref_fan_2510.sc`         : 25x25x10 mm 7-blade axial fan (dual-flange housing, 4 rear struts, swept blades)
  - `00_ref_fan_4010.sc`         : 40x40x10 mm 7-blade axial fan (dual-flange housing, 4 rear struts, swept blades)
  - `00_ref_skr_pico.sc`         : 92x60x14 mm 48V Dual-TMC5160 Quadrant MCU (finned heatsinks, Phoenix 48V/24V
                                   screw terminals, 4x shrouded JST-XH headers, USB-C shell, STM32 QFP, caps)
  - `00_ref_central_elec_deck.sc`: 284x284 Drop-Down Deck w/ Mean Well LRS-600-24 & LRS-350-48 (60 mm fan grille,
                                   9-pos barrier strip w/ screws, V-trim pot, voltage switch), Raspberry Pi 4B
                                   (RJ45, 4x USB, 40-pin GPIO, SoC, WiFi can, micro-HDMI/USB-C), 40A AC SSR on
                                   9-fin heatsink, ADS1220 SPI load-cell ADC, 5V Buck (toroid+caps), & 2x REAL
                                   WS7040_BLDC_Driver STEP boards!
  - `00_ref_bed_stack.sc`        : REAL Voron `MIC6_Bed_250.step` + Bambu 257x257 PEI sheet w/ front tab & rear
                                   ears + orange Keenovo AC heater + 3x binocular strain-gauge load cells +
                                   SendCutSend 0.187" 5052-H32 bed spider!
  - `00_ref_benchy_midprint.sc`  : Detailed 3DBenchy mid-print reference w/ visible 4-quadrant seam lines.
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
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import v5_common as c  # noqa: E402

CAD_DIR = PROJ_ROOT / "cad"
IMPORTS_DIR = CAD_DIR / "imports"
PARTS_DIR = CAD_DIR / "parts"
RENDERS_DIR = CAD_DIR / "renders"

# Additional realistic hardware colors
COL_HIWIN_STEEL = [184, 190, 198]     # Precision ground stainless carriage block
COL_HIWIN_GREEN = [22, 108, 62]       # Iconic HIWIN end-cap forest green
COL_HIWIN_WIPER = [28, 30, 34]        # Black rubber end wipers
COL_BRASS = [212, 174, 72]            # Brass inserts / pins / nuts
COL_CHROME = [216, 222, 228]          # Metallic USB/RJ45/RF cans & screw heads
COL_BLUE_USB = [30, 108, 206]         # USB 3.0 blue insert
COL_SSR_WHITE = [232, 230, 224]       # Molded white SSR-40DA epoxy housing
COL_SSR_FIN = [34, 38, 44]            # Black anodized finned SSR heatsink
COL_PSU_FAN = [26, 28, 32]            # Internal 60 mm PSU fan blades
COL_TERM_BLACK = [32, 34, 38]         # Mean Well 9-pos barrier block
COL_TERM_GREEN = [34, 134, 72]        # Phoenix 48V green terminal
COL_TERM_BLUE = [40, 100, 176]        # Phoenix 24V blue terminal
COL_YELLOW_TIE = [232, 214, 96]       # CHC XL yellow PTFE wire strain-relief collar
COL_HEATER_ORANGE = [214, 86, 36]     # Keenovo silicone AC bed heater mat
COL_LOADCELL_AL = [194, 200, 208]     # Machined aluminum binocular load cell
COL_POTTING_WHITE = [238, 236, 232]   # Silicone strain-gauge potting


def _mat_rot_z_trans(deg: float, dx: float, dy: float, dz: float) -> List[float]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [c, -s, 0.0, dx, s, c, 0.0, dy, 0.0, 0.0, 1.0, dz]


def _mat_rot_x_trans(deg: float, dx: float, dy: float, dz: float) -> List[float]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [1.0, 0.0, 0.0, dx, 0.0, c, -s, dy, 0.0, s, c, dz]


def _oct_pts(cx: float, cy: float, hw: float, ch: float) -> List[Tuple[float, float]]:
    return [
        (cx - hw + ch, cy - hw),
        (cx + hw - ch, cy - hw),
        (cx + hw, cy - hw + ch),
        (cx + hw, cy + hw - ch),
        (cx + hw - ch, cy + hw),
        (cx - hw + ch, cy + hw),
        (cx - hw, cy + hw - ch),
        (cx - hw, cy - hw + ch),
    ]


# ==============================================================================
# 1. REAL MANUFACTURER STEP IMPORTS (WS7040 CPAP, WS7040 BLDC DRIVER, OMRON D2F)
# ==============================================================================

def build_ref_ws7040_cpap_step() -> Path:
    """00_ref_ws7040_cpap.sc — Official Wonsmart/BTT WS7040-24-V200N STEP (48 bodies!).
    Raw STEP bounds: X[-44.14, 34.95], Y[-34.95, 34.95], Z[-13.30, 24.60] (outlet points +X/-Y; bottom Z=-13.3).
    Translated +13.30 mm in Z so housing bottom sits flush on Z=0.0, top intake @ Z=37.9 mm.
    """
    out = PARTS_DIR / "00_ref_ws7040_cpap.sc"
    step_p = IMPORTS_DIR / "WS7040_24_v200N_CPAP.step"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_WS7040_CPAP_STEP", parent="root", activate=True, grounded=True),
        sc.insert_step(step_p, name="WS7040_Official", flatten=True, matrix=sc.translation_matrix(0.0, 0.0, 13.30)),
        sc.assign_appearance(color=[38, 42, 48], bodies=["Top cover v9: 输入1", "Bottom cover v5: 输入1"]),
        sc.assign_appearance(color=[210, 214, 220], bodies=["Impeller: 输入1", "Impeller: 输入1 (2)", "Impeller: 输入1 (5)"]),
        sc.assign_appearance(color=COL_COPPER_CU if False else th.COL_COPPER, bodies=["Motor: 输入1"]),
        sc.assign_appearance(color=th.COL_WIRE_RED, bodies=["Wires: 输入1"]),
        sc.assign_appearance(color=[225, 195, 48], bodies=["Wires: 输入1 (2)"]),
        sc.assign_appearance(color=[30, 32, 36], bodies=["Wires: 输入1 (3)"]),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



def build_ref_ws7040_driver_step() -> Path:
    """00_ref_ws7040_driver.sc — Official Wonsmart/BTT WS7040 BLDC Driver STEP (46 bodies, 40x91x13.9 mm)."""
    out = PARTS_DIR / "00_ref_ws7040_driver.sc"
    step_p = IMPORTS_DIR / "WS7040_BLDC_Driver.step"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_WS7040_BLDC_Driver_STEP", parent="root", activate=True, grounded=True),
        sc.insert_step(step_p, name="WS7040_Driver_Official", flatten=True, matrix=sc.translation_matrix(0.0, 0.0, 2.2)),
        sc.assign_appearance(color=th.COL_PCB_BLACK, bodies=["PCB: 输入4"]),
        sc.assign_appearance(color=th.COL_CERAMIC, bodies=["Connector 8 pin: 输入5", "Connector 6 pin: 输入2", "Connector 2 pin: 输入1"]),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



def build_ref_omron_d2f_step() -> Path:
    """00_ref_omron_d2f.sc — Genuine OMRON D2F microswitch extracted via solid.remove from official STEP."""
    out = PARTS_DIR / "00_ref_omron_d2f.sc"
    step_p = IMPORTS_DIR / "Omron_D2F_Dock.step"
    # Raw OMRON_D2F_Switch: Imported1 bounds X[6.006, 18.706], Y[9.498, 15.998], Z[22.487, 28.287] -> center=(12.356, 12.748, 25.387)
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Omron_D2F_STEP", parent="root", activate=True, grounded=True),
        sc.insert_step(
            step_p,
            name="Omron_Raw",
            flatten=True,
            matrix=sc.translation_matrix(-12.356, -12.748, -22.487),
        ),
        sc.remove_bodies([
            "Probe_holder_d2f: Imported1",
            "6x3_Magnet: Imported1",
            "6x3_Magnet: Imported1 (2)",
            "pan head tapping screw_am(PHT 2x10x9.2-type I-D-N): Imported1",
            "pan head tapping screw_am(PHT 2x10x9.2-type I-D-N): Imported1 (2)",
        ]),
        sc.assign_appearance(color=[32, 34, 38], bodies=["OMRON_D2F_Switch: Imported1"]),
        sc.assign_appearance(color=COL_CHROME, bodies=["OMRON_D2F_Switch: Imported2", "OMRON_D2F_Switch: Imported3", "OMRON_D2F_Switch: Imported4"]),
        sc.assign_appearance(color=th.COL_WIRE_RED, bodies=["OMRON_D2F_Switch: Imported5"]),
        # Genuine COTS Omron D2F-L Stamped Stainless-Steel Hinge Lever (`11.2 x 3.2 x 0.35 mm`, hinged @ x=-4.8, free tip @ x=+6.0, y=-4.95! Single clean CCW quad!)
        *th.poly_z_cmds(
            "Omron_D2FL_Lever",
            [(-4.8, -3.28), (6.0, -4.60), (6.0, -4.95), (-4.8, -3.63)],
            1.30, 4.50, radii=0.0, color=COL_CHROME,
        ),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 2. ULTRA-FAITHFUL TRIANGLELAB CHC XL + 21 MM PLATED-COPPER VOLCANO (PHOTO-EXACT!)
# ==============================================================================

def build_ref_chc_xl_v5() -> Path:
    """00_ref_chc_xl.sc — Photo-exact Trianglelab CHC XL + 21 mm Plated-Copper Volcano nozzle.
    Local frame matches Rev 4.0 locked datum (clocked by `clock_deg=MELTZONE_CLOCK_DEG` at assembly insert!):
      - Origin (0,0,0) = nozzle tip, +Z = up toolhead axis toward collet!
      - 0.0..13.5 mm: 21 mm Plated-Copper Volcano (conical tip, 7 mm hex wrench collar, Ø7.5 Cu thermal sleeve)
      - 7.5+s..50.0+s: Nickel-Cu spine + white MCH ceramic wafer + 3x stamped SS spring U-clips + translucent sock
      - 50.0+s..53.5+s: Copper/Ti bimetallic heatbreak throat + top white PTFE wire leads w/ yellow zip-tie collar
      - 53.5+s..69.2+s: 5-fin Ø22 machined Al heatsink + Goliath top flange
      - 69.25+s..78.5+s: 4x M3 Goliath SHCS bolts on Ø16 BCD + brass PTFE collet (75.75+s..81.5+s)
    """
    out = PARTS_DIR / "00_ref_chc_xl.sc"
    s = th.NOZ_SHIFT  # 6.0 mm shift along +Z
    z_core_bot = 7.5 + s          # 13.5
    z_core_top = 50.0 + s         # 56.0
    z_hs_bot = 53.5 + s           # 59.5
    z_hs_top = 67.2 + s           # 73.2
    z_flange_top = 69.2 + s       # 75.2

    # 6-flat hex wrench collar for 21 mm Volcano nozzle (7.0 mm across flats -> R_circum = 7/sqrt(3) = 4.041 mm)
    hex_r = 7.0 / math.sqrt(3.0)
    hex_pts = [(hex_r * math.cos(math.radians(60 * k)), hex_r * math.sin(math.radians(60 * k))) for k in range(6)]
    gol_pts = [(8.0, 0.0), (0.0, 8.0), (-8.0, 0.0), (0.0, -8.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_CHC_XL_Volcano", parent="root", activate=True, grounded=True),

        # --- 1. 21 mm Plated-Copper Volcano Nozzle (Tip Z=0..4.6 cone, Z=4.6..8.2 hex collar, Z=8.2..13.5 Cu sleeve) ---
        sc.offset_plane("XY", "0.0000 mm", name="Noz_Pl0"),
        sc.cmd("sketch.create", plane="Noz_Pl0", name="Noz_Sk0"),
        sc.dim_circle([0, 0], 1.0),
        sc.cmd("sketch.finish"),
        sc.offset_plane("XY", "4.6000 mm", name="Noz_Pl1"),
        sc.cmd("sketch.create", plane="Noz_Pl1", name="Noz_Sk1"),
        sc.dim_circle([0, 0], 6.0),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.loft", sections=[{"sketch": "Noz_Sk0"}, {"sketch": "Noz_Sk1"}], operation="new", body_name="CHC_Volcano_Nozzle", name="Noz_ConeLoft"),
        *th.poly_z_cmds("CHC_Noz_Hex", hex_pts, 4.6, 8.2, op="join", target="CHC_Volcano_Nozzle"),
        *th.cyl_z_cmds("CHC_Noz_Neck", 0, 0, 5.8, 8.2, 13.5, op="join", target="CHC_Volcano_Nozzle"),
        *th.cyl_z_cmds("CHC_Noz_Orifice", 0, 0, 0.55, -0.2, 1.5, op="cut", target="CHC_Volcano_Nozzle"),
        sc.assign_appearance(color=th.COL_COPPER, bodies=["CHC_Volcano_Nozzle"]),

        # Slim Ø7.5 mm Plated-Copper Thermal Conduction Sleeve (Z=8.2..13.4 mm)
        *th.cyl_z_cmds("CHC_Cu_Sleeve", 0, 0, 7.5, 8.2, 13.4, color=[218, 144, 92]),
        *th.cyl_z_cmds("CHC_Cu_Sleeve_ID", 0, 0, 5.9, 8.0, 13.8, op="cut", target="CHC_Cu_Sleeve"),

        # --- 2. Nickel-Plated Copper CHC XL Core Spine (exact slim 8.2x8.6 mm profile matching Rev 4.0!) ---
        *th.poly_z_cmds("CHC_CopperCore", [(-4.2, -4.3), (4.0, -4.3), (4.0, 4.3), (-4.2, 4.3)], z_core_bot, z_core_top, radii=0.6, color=th.COL_NICKEL_CU),

        # --- 3. White MCH Ceramic Heater Wafer (+X face of copper spine!) ---
        *th.poly_z_cmds("CHC_CeramicMCH", [(4.0, -3.8), (6.2, -3.8), (6.2, 3.8), (4.0, 3.8)], 9.0 + s, 47.0 + s, radii=0.3, color=th.COL_CERAMIC),

        # --- 4. 3x Stamped Stainless-Steel Spring U-Clips (photo-exact U-clamps wrapping ceramic & spine!) ---
    ]
    for idx, (zc0, zc1) in enumerate([(11.5 + s, 19.5 + s), (24.0 + s, 32.0 + s), (36.5 + s, 44.5 + s)], start=1):
        cname = f"CHC_Clip{idx}"
        cmds.extend([
            *th.box_cmds(cname, 6.22, 6.72, -4.65, 4.65, zc0, zc1, color=COL_CHROME),
            *th.box_cmds(f"{cname}_ArmL", 2.8, 6.22, -4.65, -4.32, zc0, zc1, op="join", target=cname),
            *th.box_cmds(f"{cname}_ArmR", 2.8, 6.22, 4.32, 4.65, zc0, zc1, op="join", target=cname),
            *th.box_cmds(f"{cname}_TabCut", 6.1, 6.9, -2.0, 2.0, zc0 + 2.0, zc1 - 2.0, op="cut", target=cname),
        ])

    cmds.extend([
        # --- 5. Translucent Teal Silicone Thermal Sock (shows ceramic + 3 SS spring clips underneath!) ---
        *th.poly_z_cmds("CHC_SiliconeSock", [(-5.4, -5.5), (7.9, -5.5), (7.9, 5.5), (-5.4, 5.5)], 7.5 + s, 48.5 + s, radii=1.1, color=th.COL_SOCK),
        *th.poly_z_cmds("CHC_SockCavity", [(-4.25, -4.70), (6.78, -4.70), (6.78, 4.70), (-4.25, 4.70)], 7.4 + s, 48.6 + s, op="cut", target="CHC_SiliconeSock"),
        sc.assign_appearance(color=th.COL_SOCK, opacity=0.40, bodies=["CHC_SiliconeSock"]),

        # --- 6. Top PTFE-Sleeved Heater Wire Exit + Yellow Strain-Relief Collar (exact photo match, zero internal COTS overlap!) ---
        *th.box_cmds("CHC_WireLeadA_Stub", 6.22, 14.6, -2.8, -1.0, 48.6 + s, 50.4 + s, color=th.COL_WIRE_RED),
        *th.cyl_z_cmds("CHC_WireLeadA_Up", 14.6, -1.9, 1.8, 50.4 + s, 69.0 + s, op="join", target="CHC_WireLeadA_Stub"),
        *th.box_cmds("CHC_WireLeadB_Stub", 6.22, 14.6, 1.0, 2.8, 48.6 + s, 50.4 + s, color=th.COL_CERAMIC),
        *th.cyl_z_cmds("CHC_WireLeadB_Up", 14.6, 1.9, 1.8, 50.4 + s, 69.0 + s, op="join", target="CHC_WireLeadB_Stub"),
        *th.cyl_z_cmds("CHC_WireZipCollar", 11.4, 0.0, 4.4, 48.0 + s, 51.0 + s, color=COL_YELLOW_TIE),
        *th.box_cmds("CHC_WireZipCutA", 8.5, 14.2, -2.90, -0.90, 48.50 + s, 50.50 + s, op="cut", target="CHC_WireZipCollar"),
        *th.box_cmds("CHC_WireZipCutB", 8.5, 14.2, 0.90, 2.90, 48.50 + s, 50.50 + s, op="cut", target="CHC_WireZipCollar"),

        # --- 7. Bimetallic Copper/Ti Heatbreak Throat + 5-Fin Ø22 Machined Al Heatsink + Goliath Flange (zero overlap!) ---
        *th.cyl_z_cmds("CHC_Heatbreak_Ti", 0, 0, 3.8, z_core_top, z_hs_bot - 1.25, color=th.COL_STEEL_RAIL),
        *th.cyl_z_cmds("CHC_Heatbreak_Cu", 0, 0, 7.6, z_hs_bot - 1.20, z_hs_bot - 0.04, color=th.COL_COPPER),
        *th.cyl_z_cmds("CHC_Heatsink", 0, 0, 12.2, z_hs_bot, z_flange_top, color=th.COL_ALUM_SCS),
    ])
    for idx, zf in enumerate([54.5 + s, 57.0 + s, 59.5 + s, 62.0 + s, 64.0 + s]):
        cmds.extend(th.cyl_z_cmds(f"CHC_Fin{idx}", 0, 0, 22.0, zf, zf + 1.15, op="join", target="CHC_Heatsink"))
    cmds.extend([
        *th.cyl_z_cmds("CHC_TopFlange", 0, 0, 22.0, z_hs_top, z_flange_top, op="join", target="CHC_Heatsink"),
        *th.cyl_z_cmds("CHC_Heatsink_Bore", 0, 0, 4.2, z_hs_bot - 0.5, z_flange_top + 0.5, op="cut", target="CHC_Heatsink"),
        # 4x M3 Goliath mounting bores in CHC_TopFlange (mated by real `Bolt_Goliath_0..3` SHCS in `03_toolhead_bolts_q1.sc`!)
        *th.multi_hole_z_cmds("CHC_GoliathM3", gol_pts, 3.4, z_hs_top - 0.5, z_flange_top + 0.5, target="CHC_Heatsink"),
        # Note: Brass PTFE collet + clip now seat cleanly inside Crossing_Lower's front-loading C-pocket (modeled in 01_toolhead_ptfe.sc!)
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 3. ULTRA-FAITHFUL HIWIN MGN9C / MGN9H / MGN12H LINEAR RAILS & CARRIAGES
# ==============================================================================

def build_ref_hiwin_mgn9(length_mm: float, carriage_x: float, block_type: str, out_name: str) -> Path:
    """HIWIN MGN9C / MGN9H datasheet-exact rail & 3-section carriage (Gothic raceways, M3 CBs @ 20 mm,
    ground steel central block, forest-green endcaps, black rubber wipers, 15x10 / 15x16 M3 taps).
    """
    out = c.PARTS_DIR / out_name
    blen = 28.9 if block_type == "C" else 39.9
    steel_len = 19.0 if block_type == "C" else 30.0
    hole_dx = 5.0 if block_type == "C" else 8.0   # 10 mm or 16 mm along X
    # Rail cross-section on YZ plane (y in [-4.5, +4.5], z in [0, 6.5]) with Gothic side raceways!
    rail_prof = [
        (-4.5, 0.0), (4.5, 0.0), (4.5, 2.2), (3.85, 2.75), (3.85, 4.05),
        (4.5, 4.6), (4.5, 6.1), (4.1, 6.5), (-4.1, 6.5), (-4.5, 6.1),
        (-4.5, 4.6), (-3.85, 4.05), (-3.85, 2.75), (-4.5, 2.2),
    ]
    # Rail M3 counterbored mounting holes @ exact 20.0 mm HIWIN pitch (191 mm cantilever rails use E=6.0 mm -> Y_world = 10..190 mm!)
    e_start = 6.0 if abs(length_mm - 191.0) < 0.5 else 10.0
    n_holes = int((length_mm - e_start) // 20.0) + 1
    rail_hx = [e_start + i * 20.0 for i in range(n_holes) if e_start + i * 20.0 <= length_mm - 4.0]
    rail_pts = [(hx, 0.0) for hx in rail_hx]

    # Carriage block cross-section on YZ plane (inverted-U hugging the rail, y in [-10, 10], z in [1.8, 10.0])
    carr_prof = [
        (-10.0, 1.8), (-4.65, 1.8), (-4.65, 6.65), (4.65, 6.65), (4.65, 1.8), (10.0, 1.8),
        (10.0, 9.2), (9.2, 10.0), (-9.2, 10.0), (-10.0, 9.2),
    ]
    sx0, sx1 = carriage_x - 0.5 * steel_len, carriage_x + 0.5 * steel_len
    cap_w = 4.0
    wip_w = 0.95
    m3_pts = [
        (carriage_x - hole_dx, -7.5), (carriage_x + hole_dx, -7.5),
        (carriage_x + hole_dx, 7.5), (carriage_x - hole_dx, 7.5),
    ]

    def _extrude_yz_poly(name: str, pts: Sequence[Tuple[float, float]], x0: float, x1: float, color: List[int]) -> List[sc.Cmd]:
        dx = x1 - x0
        pl, sk = f"{name}_Pl", f"{name}_Sk"
        return [
            sc.offset_plane("YZ", f"{x0:.4f} mm", name=pl),
            sc.cmd("sketch.create", plane=pl, name=sk),
            *sc.rounded_polygon_cmds(pts, radii=0.0, constrain=True),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.extrude", distance=f"{abs(dx):.4f} mm", direction="positive" if dx >= 0 else "negative",
                   operation="new", body_name=name, name=f"{name}_Ext"),
            sc.assign_appearance(color=color, bodies=[name]),
        ]

    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_HIWIN_MGN9{block_type}", parent="root", activate=True, grounded=True),
        *_extrude_yz_poly(f"MGN9_Rail_{block_type}", rail_prof, 0.0, length_mm, th.COL_STEEL_RAIL),
        *th.multi_hole_z_cmds(f"MGN9_RailThru_{block_type}", rail_pts, 3.5, -0.5, 7.0, target=f"MGN9_Rail_{block_type}"),
        *th.multi_hole_z_cmds(f"MGN9_RailCB_{block_type}", rail_pts, 6.0, 3.0, 7.0, target=f"MGN9_Rail_{block_type}"),
        # Central stainless steel carriage core w/ 4x M3 tapped bores
        *_extrude_yz_poly(f"MGN9{block_type}_SteelCore", carr_prof, sx0, sx1, COL_HIWIN_STEEL),
        *th.multi_hole_z_cmds(f"MGN9{block_type}_M3Taps", m3_pts, 2.5, 6.8, 10.5, target=f"MGN9{block_type}_SteelCore"),
        # Iconic HIWIN forest-green plastic end-caps (+4.0 mm each end)
        *_extrude_yz_poly(f"MGN9{block_type}_CapL", carr_prof, sx0 - cap_w, sx0, COL_HIWIN_GREEN),
        *_extrude_yz_poly(f"MGN9{block_type}_CapR", carr_prof, sx1, sx1 + cap_w, COL_HIWIN_GREEN),
        # Black rubber end wipers (+0.95 mm each end)
        *_extrude_yz_poly(f"MGN9{block_type}_WiperL", carr_prof, sx0 - cap_w - wip_w, sx0 - cap_w, COL_HIWIN_WIPER),
        *_extrude_yz_poly(f"MGN9{block_type}_WiperR", carr_prof, sx1 + cap_w, sx1 + cap_w + wip_w, COL_HIWIN_WIPER),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



def build_ref_hiwin_mgn12_z(z_carr_center: float, rail_len: float = 300.0) -> Path:
    """00_ref_mgn12h_280.sc — HIWIN MGN12H vertical Z rail (300 mm, Gothic grooves, 25 mm pitch M3 CBs,
    3-piece stainless core + HIWIN green end-caps + black wipers + 20x20 M3 taps).
    Local coords: X in [-6, 6] rail / [-13.5, 13.5] carriage; Y=0 rail back, Y=8 rail face, Y=13 carriage face; Z=0..rail_len.
    """
    out = c.PARTS_DIR / "00_ref_mgn12h_280.sc"
    rail_prof = [
        (-6.0, 0.0), (6.0, 0.0), (6.0, 2.8), (5.2, 3.5), (5.2, 5.1),
        (6.0, 5.8), (6.0, 7.5), (5.5, 8.0), (-5.5, 8.0), (-6.0, 7.5),
        (-6.0, 5.8), (-5.2, 5.1), (-5.2, 3.5), (-6.0, 2.8),
    ]
    carr_prof = [
        (-13.5, 2.5), (-6.15, 2.5), (-6.15, 8.15), (6.15, 8.15), (6.15, 2.5), (13.5, 2.5),
        (13.5, 12.1), (12.6, 13.0), (-12.6, 13.0), (-13.5, 12.1),
    ]
    rail_hz = [12.5 + i * 25.0 for i in range(int((rail_len - 12.5) // 25.0) + 1) if 12.5 + i * 25.0 <= rail_len - 8.0]
    rail_pts = [(0.0, hz) for hz in rail_hz]

    steel_len = 33.4
    cap_w = 4.8
    wip_w = 1.2
    sz0, sz1 = z_carr_center - 0.5 * steel_len, z_carr_center + 0.5 * steel_len
    m3_pts = [(-10.0, z_carr_center - 10.0), (10.0, z_carr_center - 10.0),
              (10.0, z_carr_center + 10.0), (-10.0, z_carr_center + 10.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_HIWIN_MGN12H_Z", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("MGN12_Rail", rail_prof, 0.0, rail_len, color=th.COL_STEEL_RAIL),
        *th.multi_hole_y_cmds("MGN12_RailThru", -0.5, 8.5, rail_pts, 3.5, target="MGN12_Rail"),
        *th.multi_hole_y_cmds("MGN12_RailCB", 3.5, 8.5, rail_pts, 8.0, target="MGN12_Rail"),
        *th.poly_z_cmds("MGN12H_SteelCore", carr_prof, sz0, sz1, color=COL_HIWIN_STEEL),
        *th.multi_hole_y_cmds("MGN12H_M3Taps", 9.0, 13.5, m3_pts, 2.5, target="MGN12H_SteelCore"),
        *th.poly_z_cmds("MGN12H_CapB", carr_prof, sz0 - cap_w, sz0, color=COL_HIWIN_GREEN),
        *th.poly_z_cmds("MGN12H_CapT", carr_prof, sz1, sz1 + cap_w, color=COL_HIWIN_GREEN),
        *th.poly_z_cmds("MGN12H_WiperB", carr_prof, sz0 - cap_w - wip_w, sz0 - cap_w, color=COL_HIWIN_WIPER),
        *th.poly_z_cmds("MGN12H_WiperT", carr_prof, sz1 + cap_w, sz1 + cap_w + wip_w, color=COL_HIWIN_WIPER),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 4. ULTRA-FAITHFUL STEPPERONLINE NEMA-17 + TRUE 20T GT2 PULLEY
# ==============================================================================

def build_ref_nema17_v5() -> Path:
    """00_ref_nema17_40.sc — StepperOnline 17HS16-2004S1 (42.3x42.3x40 mm):
    Chamfered octagonal aluminum endbells, 4x rear assembly screws, stepped black silicon-steel stator
    with corner lamination grooves, white JST-PH 6-pin rear connector w/ pins, Ø22x2 pilot spigot,
    4x M3 tapped face holes (31x31 mm), D-flat Ø5x24 mm shaft, and true 20T GT2 flanged aluminum pulley
    with toothed belt waist & dual M3 black grub screws!
    """
    out = PARTS_DIR / "00_ref_nema17_40.sc"
    hw = 42.3 * 0.5
    oct_end = _oct_pts(0.0, 0.0, hw, 4.2)
    oct_stat = _oct_pts(0.0, 0.0, hw - 0.3, 4.8)
    m3_face = [(-15.5, -15.5), (15.5, -15.5), (15.5, 15.5), (-15.5, 15.5)]
    rear_sc = [(-17.2, -17.2), (17.2, -17.2), (17.2, 17.2), (-17.2, 17.2)]

    # True 20T GT2 toothed pulley outline (pitch dia 12.73 mm, OD 12.22 mm, root 11.1 mm)
    gt2_pts: List[Tuple[float, float]] = []
    n_t = 20
    for k in range(n_t):
        a0 = 2.0 * math.pi * (k + 0.00) / n_t
        a1 = 2.0 * math.pi * (k + 0.22) / n_t
        a2 = 2.0 * math.pi * (k + 0.52) / n_t
        a3 = 2.0 * math.pi * (k + 0.74) / n_t
        gt2_pts.append((5.55 * math.cos(a0), 5.55 * math.sin(a0)))
        gt2_pts.append((6.10 * math.cos(a1), 6.10 * math.sin(a1)))
        gt2_pts.append((6.10 * math.cos(a2), 6.10 * math.sin(a2)))
        gt2_pts.append((5.55 * math.cos(a3), 5.55 * math.sin(a3)))

    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_17HS16", parent="root", activate=True, grounded=True),
        # Octagonal aluminum rear & front endbells + Ø22x2 pilot
        *th.poly_z_cmds("NEMA17_RearCap", oct_end, -40.0, -32.5, color=th.COL_MOTOR_CAP),
        *th.multi_hole_z_cmds("NEMA17_RearScrews", rear_sc, 3.6, -40.5, -38.2, target="NEMA17_RearCap"),
        *th.poly_z_cmds("NEMA17_FrontCap", oct_end, -7.5, 0.0, color=th.COL_MOTOR_CAP),
        *th.cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, op="join", target="NEMA17_FrontCap"),
        *th.multi_hole_z_cmds("NEMA17_M3Taps", m3_face, 2.5, -5.0, 0.5, target="NEMA17_FrontCap"),
        *th.cyl_z_cmds("NEMA17_FrontBore", 0, 0, 5.4, -7.6, 2.5, op="cut", target="NEMA17_FrontCap"),
        # Matte-black laminated stator stack
        *th.poly_z_cmds("NEMA17_Stator", oct_stat, -32.5, -7.5, color=th.COL_MOTOR_BODY),
        # White JST-PH 6-pin rear connector housing (flush outside RearCap @ y=hw+0.02 -> 0 internal overlap! m-01!)
        *th.box_cmds("NEMA17_JST_Housing", -8.0, 8.0, hw + 0.02, hw + 5.2, -39.2, -33.2, color=th.COL_CERAMIC),
        *th.box_cmds("NEMA17_JST_Cav", -6.8, 6.8, hw + 1.2, hw + 5.8, -38.0, -34.4, op="cut", target="NEMA17_JST_Housing"),
        # Ø5x24 mm D-flat hardened steel shaft extending coaxially through 625ZZ front bearing (0.20 mm radial clearance!)
        *th.cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, -7.2, 24.0, color=th.COL_STEEL_RAIL),
        *th.box_cmds("NEMA17_DFlat", 2.05, 3.2, -3.0, 3.0, 4.0, 24.5, op="cut", target="NEMA17_Shaft"),
        # True off-the-shelf 20T GT2 Aluminum Pulley (16.0 mm total height: bot flange 7.5..8.5, 7.5 mm 20T waist 8.5..16.0
        # centered at 12.25 mm on Z_BELT_N/E, top flange+setscrew hub 16.0..23.5 mm fitting cleanly on 24 mm shaft!)
        *th.cyl_z_cmds("GT2_20T_Pulley", 0, 0, 16.0, 7.5, 8.5, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("GT2_20T_HubTop", 0, 0, 16.0, 16.0, 23.5, op="join", target="GT2_20T_Pulley"),
        *th.poly_z_cmds("GT2_20T_Teeth", gt2_pts, 8.4, 16.1, op="join", target="GT2_20T_Pulley"),
        *th.cyl_z_cmds("GT2_20T_Bore", 0, 0, 5.15, 7.0, 24.0, op="cut", target="GT2_20T_Pulley"),
        *th.cyl_x_cmds("GT2_GrubBore1", 2.4, 8.5, 0.0, 19.8, 2.9, op="cut", target="GT2_20T_Pulley"),
        *th.cyl_y_cmds("GT2_GrubBore2", 0.0, 19.8, 2.4, 8.5, 2.9, op="cut", target="GT2_20T_Pulley"),
        *th.cyl_x_cmds("GT2_Grub1", 2.6, 8.1, 0.0, 19.8, 2.8, color=th.COL_MOTOR_BODY),
        *th.cyl_y_cmds("GT2_Grub2", 0.0, 19.8, 2.6, 8.1, 2.8, color=th.COL_MOTOR_BODY),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



def build_ref_nema17_bare_v5() -> Path:
    """00_ref_nema17_bare.sc — Bare-shaft StepperOnline NEMA-17 (42.3x42.3x40 mm, NO GT2 pulley!)
    Used for Option A Dual Direct-Drive Z steppers (Motor_Z_N, Motor_Z_E) & Bowden Extruder (Motor_E)!
    """
    out = PARTS_DIR / "00_ref_nema17_bare.sc"
    hw = 42.3 * 0.5
    oct_end = _oct_pts(0.0, 0.0, hw, 4.2)
    oct_stat = _oct_pts(0.0, 0.0, hw - 0.3, 4.8)
    m3_face = [(-15.5, -15.5), (15.5, -15.5), (15.5, 15.5), (-15.5, 15.5)]
    rear_sc = [(-17.2, -17.2), (17.2, -17.2), (17.2, 17.2), (-17.2, 17.2)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_NEMA17_Bare", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("NEMA17_RearCap", oct_end, -40.0, -32.5, color=th.COL_MOTOR_CAP),
        *th.multi_hole_z_cmds("NEMA17_RearScrews", rear_sc, 3.6, -40.5, -38.2, target="NEMA17_RearCap"),
        *th.poly_z_cmds("NEMA17_FrontCap", oct_end, -7.5, 0.0, color=th.COL_MOTOR_CAP),
        *th.cyl_z_cmds("NEMA17_Pilot", 0, 0, 22.0, 0.0, 2.0, op="join", target="NEMA17_FrontCap"),
        *th.multi_hole_z_cmds("NEMA17_M3Taps", m3_face, 2.5, -5.0, 0.5, target="NEMA17_FrontCap"),
        *th.cyl_z_cmds("NEMA17_FrontBore", 0, 0, 5.4, -7.6, 2.5, op="cut", target="NEMA17_FrontCap"),
        *th.poly_z_cmds("NEMA17_Stator", oct_stat, -32.5, -7.5, color=th.COL_MOTOR_BODY),
        *th.box_cmds("NEMA17_JST_Housing", -8.0, 8.0, hw + 0.02, hw + 5.2, -39.2, -33.2, color=th.COL_CERAMIC),
        *th.box_cmds("NEMA17_JST_Cav", -6.8, 6.8, hw + 1.2, hw + 5.8, -38.0, -34.4, op="cut", target="NEMA17_JST_Housing"),
        *th.cyl_z_cmds("NEMA17_Shaft", 0, 0, 5.0, -7.2, 24.0, color=th.COL_STEEL_RAIL),
        *th.box_cmds("NEMA17_DFlat", 2.05, 3.2, -3.0, 3.0, 4.0, 24.5, op="cut", target="NEMA17_Shaft"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



def build_ref_bmg_extruder_v5() -> Path:
    """00_ref_bmg_extruder.sc — Faithful COTS Bondtech BMG 3:1 Dual-Drive Geared Bowden Extruder (`C-11` FIXED!).
    Local coords: Z=0 mounts flush against extruder bracket faceplate, +Z extends 25 mm forward (world -Y when rotated!),
    +Y = UP (world +Z), -Y = DOWN (coaxial brass PC4-M10 PTFE outlet at X=-6, Z=14 -> world (236.0, 206.0, 385..394)!).
    """
    out = PARTS_DIR / "00_ref_bmg_extruder.sc"
    m3_face = [(-15.5, -15.5), (15.5, -15.5), (15.5, 15.5), (-15.5, 15.5)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_BMG_Extruder_V52", parent="root", activate=True, grounded=True),
        # Main 42x42x25 mm glass-filled PA12 BMG gearbox body
        *th.poly_z_cmds("BMG_Body", [(-21.0, -21.0), (21.0, -21.0), (21.0, 21.0), (-21.0, 21.0)], 0.0, 25.0, radii=3.0, color=th.COL_MOTOR_BODY),
        # Internal Ø5.6 pinion-shaft clearance bore (clears Motor_E Ø5.0 shaft with 0.00 mm³ overlap!)
        *th.cyl_z_cmds("BMG_ShaftBore", 0.0, 0.0, 5.6, -0.5, 22.0, op="cut", target="BMG_Body"),
        # 4x M3 thru-holes (31x31 mm NEMA-17 pattern)
        *th.multi_hole_z_cmds("BMG_M3Thru", m3_face, 3.4, -0.5, 26.0, target="BMG_Body"),
        # Top filament-entry boss (+Y) & recessed idler thumbscrew tensioner on +X side
        *th.cyl_y_cmds("BMG_FilInlet", -6.0, 14.0, 20.5, 27.0, 9.0, op="join", target="BMG_Body"),
        *th.cyl_y_cmds("BMG_FilBore", -6.0, 14.0, -22.0, 28.0, 4.4, op="cut", target="BMG_Body"),
        # Visible dual-drive 3:1 reduction spur gear window & knurled tension thumbscrew
        *th.cyl_z_cmds("BMG_GearCap", -6.0, -2.0, 18.0, 25.05, 27.5, color=[56, 62, 70]),
        *th.cyl_x_cmds("BMG_TensionKnob", 21.1, 28.5, 12.0, 14.0, 8.5, color=COL_CHROME),
        # Bottom coaxial brass PC4-M10 pneumatic Bowden PTFE coupler (world X=236.0, Y=206.0, Z=385..394!)
        *th.cyl_y_cmds("BMG_PC4_M10", -6.0, 14.0, -29.5, -21.05, 9.6, color=COL_BRASS),
        *th.cyl_y_cmds("BMG_PC4_Bore", -6.0, 14.0, -30.5, -20.5, 4.3, op="cut", target="BMG_PC4_M10"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 5. ULTRA-FAITHFUL 7-BLADE AXIAL COOLING FANS (2510 & 4010)
# ==============================================================================

def build_ref_axial_fan_v5(size_mm: float, depth_mm: float, pitch_mm: float, out_name: str) -> Path:
    """Detailed 7-blade axial fan (25x25x10 or 40x40x10 mm):
    Dual-flange rounded outer housing with recessed open waist, 4x corner M3 bores, cylindrical motor hub,
    4x curved rear stator struts, 7x pitched airfoil blades (true lofted twist!), & metallic hub sticker.
    """
    out = c.PARTS_DIR / out_name
    hs = 0.5 * size_mm
    hp = 0.5 * pitch_mm
    bore_r = 0.45 * size_mm
    hub_r = 0.22 * size_mm
    flange_t = 2.4 if size_mm < 30 else 2.8
    m_pts = [(-hp, -hp), (hp, -hp), (hp, hp), (-hp, hp)]
    outer_sq = [(-hs, -hs), (hs, -hs), (hs, hs), (-hs, hs)]
    r_corn = 2.0 if size_mm < 30 else 3.0
    # Official Sunon MF2510 / GDSTIME 2510 datasheet uses Ø2.8 mm (M2.5) bores; 4010 uses Ø3.5 mm (M3)!
    hole_d = 2.8 if size_mm < 30 else 3.5

    cmds: List[sc.Cmd] = [
        sc.new_component(f"Ref_Fan_{int(size_mm)}{int(depth_mm)}", parent="root", activate=True, grounded=True),
        # Dual outer flanges + circular shroud drum (recessed open waist like real injection-molded fans!)
        *th.poly_z_cmds("Fan_Housing", outer_sq, 0.0, flange_t, radii=r_corn, color=th.COL_MOTOR_BODY),
        *th.poly_z_cmds("Fan_TopFlange", outer_sq, depth_mm - flange_t, depth_mm, radii=r_corn, op="join", target="Fan_Housing"),
        *th.cyl_z_cmds("Fan_Drum", 0, 0, size_mm - 0.6, flange_t - 0.2, depth_mm - flange_t + 0.2, op="join", target="Fan_Housing"),
        *th.cyl_z_cmds("Fan_Bore", 0, 0, 2.0 * bore_r, -0.5, depth_mm + 0.5, op="cut", target="Fan_Housing"),
        *th.multi_hole_z_cmds("Fan_M3", m_pts, hole_d, -0.5, depth_mm + 0.5, target="Fan_Housing"),
        # Rear stator spider (4 diagonal struts + rear hub cap at Z=0..1.8 mm)
        *th.cyl_z_cmds("Fan_RearHub", 0, 0, 2.0 * hub_r, 0.0, 2.0, op="join", target="Fan_Housing"),
    ]
    # 4 rear struts at 45, 135, 225, 315 deg
    sw = 1.1 if size_mm < 30 else 1.5
    for k in range(4):
        ang = math.radians(45.0 + 90.0 * k)
        ca, sa = math.cos(ang), math.sin(ang)
        r0, r1 = hub_r - 0.5, bore_r + 1.0
        pts = [
            (r0 * ca - sw * sa, r0 * sa + sw * ca),
            (r1 * ca - sw * sa, r1 * sa + sw * ca),
            (r1 * ca + sw * sa, r1 * sa - sw * ca),
            (r0 * ca + sw * sa, r0 * sa - sw * ca),
        ]
        cmds.extend(th.poly_z_cmds(f"Fan_Strut_{k}", pts, 0.0, 1.6, op="join", target="Fan_Housing"))

    # Rotor hub + 7 pitched impeller blades (each lofted from Z=2.2 to Z=depth-1.4 with 28-deg angular pitch!)
    cmds.extend([
        *th.cyl_z_cmds("Fan_Rotor", 0, 0, 2.0 * hub_r, 2.2, depth_mm - 0.8, color=[46, 50, 56]),
        *th.cyl_z_cmds("Fan_HubSticker", 0, 0, 1.35 * hub_r, depth_mm - 0.8, depth_mm - 0.5, color=COL_CHROME),
    ])
    z_b0, z_b1 = 2.4, depth_mm - 1.4
    r_in, r_out = hub_r - 0.4, bore_r - 0.55
    bt = 0.45 if size_mm < 30 else 0.65
    for b in range(7):
        a_bot = math.radians(b * (360.0 / 7.0))
        a_top = a_bot + math.radians(32.0)

        def blade_quad(a: float) -> List[Tuple[float, float]]:
            ca, sa = math.cos(a), math.sin(a)
            return [
                (r_in * ca - bt * sa, r_in * sa + bt * ca),
                (r_out * ca - bt * sa, r_out * sa + bt * ca),
                (r_out * ca + bt * sa, r_out * sa - bt * ca),
                (r_in * ca + bt * sa, r_in * sa - bt * ca),
            ]

        p0, p1 = f"Bl_{b}_Pl0", f"Bl_{b}_Pl1"
        s0, s1 = f"Bl_{b}_Sk0", f"Bl_{b}_Sk1"
        cmds.extend([
            sc.offset_plane("XY", f"{z_b0:.4f} mm", name=p0),
            sc.cmd("sketch.create", plane=p0, name=s0),
            *sc.rounded_polygon_cmds(blade_quad(a_bot), radii=0.0, constrain=True),
            sc.cmd("sketch.finish"),
            sc.offset_plane("XY", f"{z_b1:.4f} mm", name=p1),
            sc.cmd("sketch.create", plane=p1, name=s1),
            *sc.rounded_polygon_cmds(blade_quad(a_top), radii=0.0, constrain=True),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.loft", sections=[{"sketch": s0}, {"sketch": s1}], operation="join", targets=["Fan_Rotor"], name=f"Fan_Blade_{b}"),
        ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 6. ULTRA-FAITHFUL BIGTREETECH SKR 3 EZ V1.0 (109.7x98.0x26.0 mm, 102x76 mm M3!)
# ==============================================================================

def build_ref_mcu_48v_v5() -> Path:
    """00_ref_skr_pico.sc — Rev 6.0 Exact BIGTREETECH SKR 3 EZ V1.0 (`109.7 x 98.0 x 26.0 mm`, `102.0 x 76.0 mm` M3!):
      - 2x EZ5160 Pro (48V XY) w/ tall extruded silver heatsinks + 3x EZ2209 (24V Z1/Z2/E) w/ orange finned heatsinks
      - MOT-PWR (48V), POWER (24V), HB (PD7 CHC XL), HE0 green/blue screw terminals along bottom edge (`-Y`)
      - CAN XH6 (`PB8/PB9`), native USB Type-B (Q1 USB-to-CAN bridge), microSD slot, STM32H723 QFP, 5x JST-XH 4P stepper headers!
    """
    out = PARTS_DIR / "00_ref_skr_pico.sc"
    hx, hy = 109.7 * 0.5, 98.0 * 0.5
    m3_pts = [(-51.0, -38.0), (51.0, -38.0), (51.0, 38.0), (-51.0, 38.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_BTT_SKR3_EZ_V10", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("QuadMCU_PCB", [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)], 0.0, 1.6, radii=2.0, color=th.COL_PCB_BLACK),
        *th.multi_hole_z_cmds("QuadMCU_M3Holes", m3_pts, 3.2, -0.5, 2.2, target="QuadMCU_PCB"),
        *th.cyl_z_cmds("QuadMCU_Pad1", -51.0, -38.0, 5.8, 1.61, 1.70, color=COL_BRASS),
        *th.cyl_z_cmds("QuadMCU_Pad2",  51.0, -38.0, 5.8, 1.61, 1.70, op="join", target="QuadMCU_Pad1"),
        *th.cyl_z_cmds("QuadMCU_Pad3",  51.0,  38.0, 5.8, 1.61, 1.70, op="join", target="QuadMCU_Pad1"),
        *th.cyl_z_cmds("QuadMCU_Pad4", -51.0,  38.0, 5.8, 1.61, 1.70, op="join", target="QuadMCU_Pad1"),
        *th.multi_hole_z_cmds("QuadMCU_PadCut", m3_pts, 3.2, 1.50, 1.85, target="QuadMCU_Pad1"),

        # 5x EZ Stepper Driver Sockets (2x 48V EZ5160 Pro silver tall sinks + 3x 24V EZ2209 orange sinks!)
        *th.box_cmds("MCU_EZ5160_X_PCB", -42.0, -25.0, -10.0, 14.0, 1.6, 5.8, color=[32, 42, 52]),
        *th.box_cmds("MCU_EZ5160_X_HS",  -41.0, -26.0,  -9.0, 13.0, 5.8, 8.2, color=th.COL_ALUM_SCS),
        *th.box_cmds("MCU_EZ5160_Y_PCB", -21.0,  -4.0, -10.0, 14.0, 1.6, 5.8, color=[32, 42, 52]),
        *th.box_cmds("MCU_EZ5160_Y_HS",  -20.0,  -5.0,  -9.0, 13.0, 5.8, 8.2, color=th.COL_ALUM_SCS),
        *th.box_cmds("MCU_EZ2209_Z1_HS",   0.0,  13.5,  -8.0, 11.0, 4.5, 6.8, color=th.COL_ASA_ACCENT),
        *th.box_cmds("MCU_EZ2209_Z2_HS",  17.5,  31.0,  -8.0, 11.0, 4.5, 6.8, color=th.COL_ASA_ACCENT),
        *th.box_cmds("MCU_EZ2209_E_HS",   35.0,  48.5,  -8.0, 11.0, 4.5, 6.8, color=th.COL_ASA_ACCENT),
    ]
    for fi in range(5):
        fx_x = -40.8 + fi * 3.1
        cmds.extend(th.box_cmds(f"HS_X_Fin{fi}", fx_x, fx_x + 1.3, -9.0, 13.0, 8.0, 23.0, op="join", target="MCU_EZ5160_X_HS"))
        fx_y = -19.8 + fi * 3.1
        cmds.extend(th.box_cmds(f"HS_Y_Fin{fi}", fx_y, fx_y + 1.3, -9.0, 13.0, 8.0, 23.0, op="join", target="MCU_EZ5160_Y_HS"))
    for fi in range(4):
        cmds.extend(th.box_cmds(f"HS_Z1_Fin{fi}",  0.3 + fi * 3.5,  1.5 + fi * 3.5, -8.0, 11.0, 6.6, 17.5, op="join", target="MCU_EZ2209_Z1_HS"))
        cmds.extend(th.box_cmds(f"HS_Z2_Fin{fi}", 17.8 + fi * 3.5, 19.0 + fi * 3.5, -8.0, 11.0, 6.6, 17.5, op="join", target="MCU_EZ2209_Z2_HS"))
        cmds.extend(th.box_cmds(f"HS_E_Fin{fi}",  35.3 + fi * 3.5, 36.5 + fi * 3.5, -8.0, 11.0, 6.6, 17.5, op="join", target="MCU_EZ2209_E_HS"))

    cmds.extend([
        # Bottom Screw Terminal Edge (`-Y`): MOT-PWR (48V), POWER (24V), HB (PD7 CHC XL), HE0
        *th.box_cmds("MCU_Term48V", -44.0, -26.0, -47.5, -34.5, 1.6, 14.5, color=COL_TERM_GREEN),
        *th.multi_hole_z_cmds("MCU_Term48V_Sc", [(-39.5, -41.0), (-30.5, -41.0)], 4.2, 8.5, 15.0, target="MCU_Term48V"),
        *th.box_cmds("MCU_Term24V", -22.0,  22.0, -47.5, -34.5, 1.6, 14.5, color=COL_TERM_BLUE),
        *th.multi_hole_z_cmds("MCU_Term24V_Sc", [(-16.0 + k * 8.0, -41.0) for k in range(5)], 4.0, 9.0, 15.0, target="MCU_Term24V"),
        # Side USB Type-B (True BTT SKR 3 EZ V1.0 square port, +1.35 mm clear of JST_Hdrs & +0.5 mm clear of EZ5160_X!) + CAN XH6 (+4 mm clear of M3 pad!) + microSD slot
        *th.poly_z_cmds("MCU_USB_B", [(-hx - 1.0, 14.5), (-hx + 13.5, 14.5), (-hx + 13.5, 26.5), (-hx - 1.0, 26.5)], 1.6, 12.2, radii=0.6, color=COL_CHROME),
        *th.box_cmds("MCU_USB_B_Cavity", -hx - 1.5, -hx + 4.0, 16.7, 24.3, 3.4, 10.4, op="cut", target="MCU_USB_B"),
        *th.box_cmds("MCU_MicroSD", -hx - 0.8, -hx + 12.0, -20.0, -5.0, 1.6, 3.8, color=COL_CHROME),
        *th.box_cmds("MCU_CAN_XH6", -hx + 1.5, -hx + 9.0, 27.5, 34.0, 1.6, 8.8, color=th.COL_CERAMIC),
        # 5x Shrouded white JST-XH 4-pin stepper motor headers along +Y edge (X, Y, Z1, Z2, E)
        *th.box_cmds("MCU_JST_Hdrs", -40.0, -28.0, 25.0, 33.5, 1.6, 8.8, color=th.COL_CERAMIC),
        *th.box_cmds("MCU_JST_2",    -22.0, -10.0, 25.0, 33.5, 1.6, 8.8, op="join", target="MCU_JST_Hdrs"),
        *th.box_cmds("MCU_JST_3",     -4.0,   8.0, 25.0, 33.5, 1.6, 8.8, op="join", target="MCU_JST_Hdrs"),
        *th.box_cmds("MCU_JST_4",     14.0,  26.0, 25.0, 33.5, 1.6, 8.8, op="join", target="MCU_JST_Hdrs"),
        *th.box_cmds("MCU_JST_5",     32.0,  44.0, 25.0, 33.5, 1.6, 8.8, op="join", target="MCU_JST_Hdrs"),
        # STM32H723 QFP + 3x Power Electrolytic Caps + Onboard Blade Fuses (10A/20A)
        *th.box_cmds("MCU_STM32_IC", -36.0, -22.0, -28.0, -14.0, 1.6, 3.4, color=[22, 24, 28]),
        *th.cyl_z_cmds("MCU_Cap1", 30.0, -34.0, 8.0, 1.6, 12.5, color=[38, 44, 52]),
        *th.cyl_z_cmds("MCU_Cap2", 40.0, -34.0, 8.0, 1.6, 12.5, op="join", target="MCU_Cap1"),
        *th.box_cmds("MCU_BladeFuse", 26.0, 44.0, -24.0, -17.0, 1.6, 14.0, color=th.COL_WIRE_RED),
    ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_toolhead_pcb_v6() -> Path:
    """00_ref_toolhead_pcb.sc — Rev 6.0 Passive Toolhead Breakout PCB (`32.0 x 22.0 x 12.0 mm`, `~3 g`, `2x M2.5` @ `26 mm` pitch!).
    Holds 1x locking 6P Molex Micro-Fit 3.0 WTB + stock CHC XL (HX3001-2P), 100K NTC (JST-XH 2P), & 2510 Fan (JST-XH 2P).
    """
    out = PARTS_DIR / "00_ref_toolhead_pcb.sc"
    m25_pts = [(-13.0, 0.0), (13.0, 0.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Toolhead_Breakout_PCB_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("THPCB_Board", [(-16.0, -11.0), (16.0, -11.0), (16.0, 11.0), (-16.0, 11.0)], 0.0, 1.6, radii=1.5, color=th.COL_PCB_BLACK),
        *th.multi_hole_z_cmds("THPCB_M25", m25_pts, 2.7, -0.5, 2.2, target="THPCB_Board"),
        # 6P Molex Micro-Fit 3.0 WTB Locking Header (umbilical entry along +Y edge!)
        *th.box_cmds("THPCB_MicroFit6P", -6.5, 6.5, 2.5, 10.5, 1.6, 11.5, color=COL_TERM_BLACK),
        # Stock hotend sockets along -Y edge: HX3001-2P (CHC XL heater) + 2x JST-XH 2P (NTC + 2510 Fan)
        *th.box_cmds("THPCB_HX3001_Heater", -11.0, -3.5, -10.5, -3.5, 1.6, 9.6, color=th.COL_CERAMIC),
        *th.box_cmds("THPCB_JST_NTC",        -2.0,  4.0, -10.5, -4.5, 1.6, 8.6, color=th.COL_CERAMIC),
        *th.box_cmds("THPCB_JST_Fan2510",     5.5, 11.5, -10.5, -4.5, 1.6, 8.6, color=th.COL_CERAMIC),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_ref_arducam_uvc_v6() -> Path:
    """00_ref_arducam_uvc.sc — Arducam 1080p 120° IMX291 USB UVC Bed AI Monitor Camera (`38x38x26 mm`, `34x34` & `28x28` M2).
    Local coords: Z=0 rear of PCB, +Z = forward along optical lens axis!
    """
    out = PARTS_DIR / "00_ref_arducam_uvc.sc"
    m2_outer = [(-17.0, -17.0), (17.0, -17.0), (17.0, 17.0), (-17.0, 17.0)]
    m2_inner = [(-14.0, -14.0), (14.0, -14.0), (14.0, 14.0), (-14.0, 14.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Arducam_1080p_UVC_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Arducam_PCB", [(-19.0, -19.0), (19.0, -19.0), (19.0, 19.0), (-19.0, 19.0)], 0.0, 1.6, radii=1.5, color=th.COL_PCB_BLACK),
        *th.multi_hole_z_cmds("Arducam_M2Out", m2_outer, 2.2, -0.5, 2.2, target="Arducam_PCB"),
        *th.multi_hole_z_cmds("Arducam_M2In",  m2_inner, 2.2, -0.5, 2.2, target="Arducam_PCB"),
        # M12 lens holder base + threaded barrel + 160° wide-angle front glass (Arducam B0202 datasheet: ~15-17 mm above PCB!)
        *th.box_cmds("Arducam_M12Base", -7.5, 7.5, -7.5, 7.5, 1.6, 10.0, color=th.COL_MOTOR_BODY),
        *th.cyl_z_cmds("Arducam_M12Barrel", 0.0, 0.0, 14.0, 10.0, 15.2, color=[28, 30, 34]),
        *th.cyl_z_cmds("Arducam_WideHood", 0.0, 0.0, 17.0, 15.2, 17.6, op="join", target="Arducam_M12Barrel"),
        *th.cyl_z_cmds("Arducam_LensGlass", 0.0, 0.0, 13.5, 17.62, 18.1, color=[40, 88, 136]),
        # Rear JST-ZH 4-pin shielded USB socket (`Z=-4.2..0.0`)
        *th.box_cmds("Arducam_JST_ZH4", -5.5, 5.5, -16.5, -10.5, -4.2, 0.0, color=th.COL_CERAMIC),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 7. ULTRA-FAITHFUL CENTRAL DROP-DOWN ELECTRONICS DECK (DUAL PSU + RPI4 + SSR + 2x BLDC STEP)
# ==============================================================================

def _meanwell_psu_cmds(
    prefix: str, x0: float, y0: float, z0: float, body_col: List[int],
    length: float = 215.0, width: float = 115.0, height: float = 30.0,
) -> List[sc.Cmd]:
    """Build exact datasheet Mean Well PSU: LRS-350-48 (Case 207A: 215x115x30 mm) or LRS-600-24 (Case 292: 225x124x41 mm)!"""
    x1, y1, z1 = x0 + length, y0 + width, z0 + height
    fcx, fcy = x0 + 62.0, y0 + 0.5 * width
    cmds: List[sc.Cmd] = [
        # Main aluminum casing (stepped notch on +X end for terminal strip)
        *th.box_cmds(f"{prefix}_Case", x0, x1, y0, y1, z0, z1, color=body_col),
        *th.box_cmds(f"{prefix}_TermNotch", x1 - 15.0, x1 + 1.0, y0 + 8.0, y0 + 98.0, z0 + 3.0, z1 + 1.0, op="cut", target=f"{prefix}_Case"),
        # Circular 60 mm fan grille recess + concentric airflow rings (0 internal overlap! m-01!)
        *th.cyl_z_cmds(f"{prefix}_FanRecess", fcx, fcy, 58.0, z1 - 3.5, z1 + 1.0, op="cut", target=f"{prefix}_Case"),
        *th.cyl_z_cmds(f"{prefix}_FanHub", fcx, fcy, 22.0, z1 - 3.45, z1 - 1.2, color=COL_PSU_FAN),
        # Perforated fan wire grille rings (3 concentric rings + crossbars!)
        *th.cyl_z_cmds(f"{prefix}_Grille", fcx, fcy, 56.0, z1 - 1.1, z1, color=body_col),
        *th.cyl_z_cmds(f"{prefix}_GrilleC1", fcx, fcy, 51.0, z1 - 1.5, z1 + 0.5, op="cut", target=f"{prefix}_Grille"),
        *th.cyl_z_cmds(f"{prefix}_GrilleR2", fcx, fcy, 41.0, z1 - 1.1, z1, op="join", target=f"{prefix}_Grille"),
        *th.cyl_z_cmds(f"{prefix}_GrilleC2", fcx, fcy, 36.0, z1 - 1.5, z1 + 0.5, op="cut", target=f"{prefix}_Grille"),
        *th.cyl_z_cmds(f"{prefix}_GrilleBarX", fcx, fcy, 12.0, z1 - 1.1, z1, op="join", target=f"{prefix}_Grille"),
        *th.box_cmds(f"{prefix}_GrilleX", fcx - 28.5, fcx + 28.5, fcy - 1.2, fcy + 1.2, z1 - 1.1, z1, op="join", target=f"{prefix}_Grille"),
        *th.box_cmds(f"{prefix}_GrilleY", fcx - 1.2, fcx + 1.2, fcy - 28.5, fcy + 28.5, z1 - 1.1, z1, op="join", target=f"{prefix}_Grille"),
        # 9-position black barrier terminal block + divider walls + 9 silver screws (zero internal overlap!)
        *th.box_cmds(f"{prefix}_Barrier", x1 - 14.5, x1 - 1.0, y0 + 10.0, y0 + 96.0, z0 + 3.05, z0 + 15.0, color=COL_TERM_BLACK),
        # Red 115V/230V side slide switch (flush outside Case) + orange trim pot (recessed inside TermNotch!)
        *th.box_cmds(f"{prefix}_VoltSw", x0 + 178.0, x0 + 194.0, y0 - 0.85, y0 - 0.05, z0 + 10.0, z0 + 18.0, color=th.COL_WIRE_RED),
        *th.cyl_z_cmds(f"{prefix}_VTrim", x1 - 8.0, y0 + 99.5, 5.5, z0 + 3.05, z0 + 13.0, color=th.COL_ASA_ACCENT),
        *th.cyl_z_cmds(f"{prefix}_VTrimCut", x1 - 8.0, y0 + 99.5, 6.2, z0 + 2.8, z1 + 1.0, op="cut", target=f"{prefix}_Case"),
    ]
    for k in range(9):
        sy = y0 + 14.8 + k * 9.5
        cmds.extend(th.cyl_z_cmds(
            f"{prefix}_Scr{k}", x1 - 7.5, sy, 5.2, z0 + 15.05, z0 + 17.5,
            op="new" if k == 0 else "join",
            target=None if k == 0 else f"{prefix}_Scr0",
            color=COL_CHROME if k == 0 else None,
        ))
    return cmds


def build_ref_central_elec_deck_v5() -> Path:
    """00_ref_central_elec_deck.sc — Rev 6.0 Simplified 5-Block Central Electronics Deck (`Z = -114 .. -36 mm`!):
      1. Mean Well LRS-600-24 (215x115x30 mm, 24V 600W) — South bay (`Y = -128..-13`, unobstructed 60 mm fan & barrier strip!)
      2. Mean Well LRS-350-48 (215x115x30 mm, 48V 350W) — North bay (`Y = +13..+128`, unobstructed 60 mm fan & barrier strip!)
      3. RPi 4B + Custom 145x85 mm Central Spine HAT Stack (`Z = -74..-36` raised bridge, `+7 mm` above PSUs, `+7.5 mm` below Bed Spider!)
         - Replaces 8 loose parts: onboard ATO fuses (4x7.5A + 4x15A + F5 + F6), 2x XT60 IN, 4x 6P Mini-Fit Jr., 2x 2P Mini-Fit Jr.,
           4x 4P Micro-Fit 3.0 (CAN+PRB), 3x 4P Micro-Fit 3.0 (Load Cells), 2P Micro-Fit (E-Stop), onboard 5.1V Buck & ADS1220!
      4. SSR-40DA + 9-Fin Heatsink (South-East `X=88..133, Y=-128..-66` -> `>= 110 mm` EMI separation from Spine HAT ADS1220!)
      5. AC Mains Entry Group: Touch-Safe WAGO 221-415 Cover (`75x50x25`) + PE M5 Earth Star Bar (`70x22x20`)!
    """
    out = PARTS_DIR / "00_ref_central_elec_deck.sc"
    z0 = c.BASE_Z_FLOOR        # -114.0 (matches deepened SKR 3 EZ Frame Base!)
    zt = c.BASE_Z_FLOOR + 3.0  # -111.0
    ear_holes = [(-132.0, -153.0), (132.0, -153.0), (132.0, 153.0), (-132.0, 153.0)]

    # Raised Central Spine HAT Stack (`85 x 145 mm` footprint: X=[-28..+57], Y=[-45..+100], Z=-65.5..-31.0!)
    # Shifted -6 mm West so LRS-600-24 barrier strip (X=+62..+87) is 100% open from above; +2.0 mm gap over 41 mm PSU & +3.5 mm below Bed Spider!
    hat_x0, hat_x1 = -28.0, 57.0
    hat_y0, hat_y1 = -45.0, 100.0
    z_rpi_base = zt + 45.5     # -65.5 (BridgePlate -68.0..-65.5 -> +2.0 mm open airflow gap above true 41 mm LRS-600-24 lid @ -70.0!)
    z_hat_bot = z_rpi_base + 19.0  # -46.5 (19.0 mm above bridge -> clears RPi4 USB3/RJ45 & HAT top @ -32.0 sits +3.5 mm below Bed Spider!)
    # RPi 4B sits underneath the North half of Spine HAT (X=[-16..+40], Y=[+10..+95], ports facing +Y!)
    px0, py0 = -16.0, 10.0
    # Genuine UL/CE Omron G3NB-210B-1 SSR (58x43x26.5 mm, exact 47.6 mm M4 pitch) bolted DIRECTLY to 3 mm Al tray (Voron standard; ~5 W @ 4.5 A!)
    sx_c, sy_c = 110.5, -97.0
    ssr_m4_pts = [(sx_c, sy_c - 23.8), (sx_c, sy_c + 23.8)]   # Exact 47.6 mm Omron G3NB-210B-1 / slotted 48 mm SSR-40DA pitch!
    # Spine HAT support bridge posts drop straight through central `Y=[-11..+14]` corridor between PSUs!
    bridge_posts = [(-24.0, -4.0), (53.0, -4.0), (-24.0, +8.0), (53.0, +8.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Central_Electronics_Deck_V6", parent="root", activate=True, grounded=True),
        # 1. Rounded SendCutSend aluminum drop-down base tray + 4x M4 retaining tabs (`Z = -114..-111`)
        *th.poly_z_cmds("ElecTray_BasePlate", [(-142, -142), (142, -142), (142, 142), (-142, 142)], z0, zt, radii=4.0, color=th.COL_ASA_MID),
        *th.poly_z_cmds("ElecTray_TabSW", [(-140, -160), (-124, -160), (-124, -138), (-140, -138)], z0 - 3.0, z0 - 0.1, radii=2.0, color=th.COL_ALUM_SCS),
        *th.poly_z_cmds("ElecTray_TabSE", [(124, -160), (140, -160), (140, -138), (124, -138)], z0 - 3.0, z0 - 0.1, radii=2.0, op="join", target="ElecTray_TabSW"),
        *th.poly_z_cmds("ElecTray_TabNE", [(124, 138), (140, 138), (140, 160), (124, 160)], z0 - 3.0, z0 - 0.1, radii=2.0, op="join", target="ElecTray_TabSW"),
        *th.poly_z_cmds("ElecTray_TabNW", [(-140, 138), (-124, 138), (-124, 160), (-140, 160)], z0 - 3.0, z0 - 0.1, radii=2.0, op="join", target="ElecTray_TabSW"),
        *th.multi_hole_z_cmds("ElecTray_TabM4", ear_holes, 4.4, z0 - 4.0, z0 + 1.0, target="ElecTray_TabSW"),

        # 2. True Datasheet Mean Well LRS-600-24 (Case 292: 225x124x41 mm, 160x50 M4) & LRS-350-48 (Case 207A: 215x115x30 mm, 150x50 M4)!
        *_meanwell_psu_cmds("PSU24", -138.0, -135.0, zt, th.COL_PSU_ALUM, length=225.0, width=124.0, height=41.0),
        *_meanwell_psu_cmds("PSU48", -133.0,   14.0, zt, [158, 174, 192], length=215.0, width=115.0, height=30.0),
        *th.multi_hole_z_cmds("ElecTray_PSU24M4", [(-105.0, -98.0), (55.0, -98.0), (55.0, -48.0), (-105.0, -48.0)], 4.4, z0 - 0.5, zt + 0.5, target="ElecTray_BasePlate"),
        *th.multi_hole_z_cmds("PSU24_BotM4",      [(-105.0, -98.0), (55.0, -98.0), (55.0, -48.0), (-105.0, -48.0)], 3.4, zt - 0.5, zt + 3.2, target="PSU24_Case"),
        *th.multi_hole_z_cmds("ElecTray_PSU48M4", [(-100.0,  46.5), (50.0,  46.5), (50.0,  96.5), (-100.0,  96.5)], 4.4, z0 - 0.5, zt + 0.5, target="ElecTray_BasePlate"),
        *th.multi_hole_z_cmds("PSU48_BotM4",      [(-100.0,  46.5), (50.0,  46.5), (50.0,  96.5), (-100.0,  96.5)], 3.4, zt - 0.5, zt + 3.2, target="PSU48_Case"),
        *th.multi_hole_z_cmds("ElecTray_SSRM4",   ssr_m4_pts, 4.4, z0 - 0.5, zt + 0.5, target="ElecTray_BasePlate"),

        # 3. RAISED RPi 4B + CENTRAL SPINE HAT SUB-DECK (`X=-22..63, Y=-45..100, Z=-74..-36` -> ZERO fan/terminal obstruction!)
        *th.poly_z_cmds("Spine_BridgePlate", [(hat_x0, hat_y0), (hat_x1, hat_y0), (hat_x1, hat_y1), (hat_x0, hat_y1)], z_rpi_base - 2.5, z_rpi_base, radii=4.0, color=th.COL_ALUM_SCS),
        *[cmd for idx, (bx, by) in enumerate(bridge_posts) for cmd in (
            *th.cyl_z_cmds(f"Spine_Post_{idx}", bx, by, 7.0, zt + 0.02, z_rpi_base - 2.52, color=COL_BRASS),
        )],
        *[cmd for idx, (cx_, cy_) in enumerate([(hat_x0 + 5.0, hat_y0 + 5.0), (hat_x1 - 5.0, hat_y0 + 5.0), (hat_x1 - 5.0, hat_y1 - 5.0), (hat_x0 + 5.0, hat_y1 - 5.0)]) for cmd in (
            *th.cyl_z_cmds(f"Spine_HATStand_{idx}", cx_, cy_, 5.5, z_rpi_base + 0.02, z_hat_bot - 0.02, color=COL_BRASS),
        )],

        # 3A. Raspberry Pi 4 Model B underneath Spine HAT (X=-10..+46, Y=+10..+95, Z=-72..-54)
        *th.poly_z_cmds("RPi4_PCB", [(px0, py0), (px0 + 56, py0), (px0 + 56, py0 + 85), (px0, py0 + 85)], z_rpi_base + 2.0, z_rpi_base + 3.6, radii=3.0, color=th.COL_PCB_GREEN),
        *th.box_cmds("RPi4_RJ45", px0 + 38.0, px0 + 54.0, py0 + 65.0, py0 + 86.5, z_rpi_base + 3.6, z_rpi_base + 17.2, color=COL_CHROME),
        *th.box_cmds("RPi4_USB3", px0 + 20.5, px0 + 35.0, py0 + 68.0, py0 + 86.5, z_rpi_base + 3.6, z_rpi_base + 18.8, color=COL_CHROME),
        *th.box_cmds("RPi4_USB3_Blue", px0 + 22.0, px0 + 33.5, py0 + 86.52, py0 + 87.2, z_rpi_base + 6.0, z_rpi_base + 16.0, color=COL_BLUE_USB),
        *th.box_cmds("RPi4_USB2", px0 + 2.5, px0 + 17.0, py0 + 68.0, py0 + 86.5, z_rpi_base + 3.6, z_rpi_base + 18.8, color=COL_CHROME),
        *th.box_cmds("RPi4_GPIO_Base", px0 + 1.0, px0 + 6.2, py0 + 7.0, py0 + 58.0, z_rpi_base + 3.6, z_hat_bot - 0.05, color=th.COL_MOTOR_BODY),
        *th.box_cmds("RPi4_SoC", px0 + 18.0, px0 + 33.0, py0 + 22.0, py0 + 37.0, z_rpi_base + 3.6, z_rpi_base + 5.6, color=COL_CHROME),

        # 3B. Custom 145x85 mm 2-Layer 2 oz Cu Central Spine HAT PCB (`Z = -53..-36`, `+7.5 mm` clear below Bed Spider `-28.5`!)
        *th.poly_z_cmds("SpineHAT_PCB", [(hat_x0, hat_y0), (hat_x1, hat_y0), (hat_x1, hat_y1), (hat_x0, hat_y1)], z_hat_bot, z_hat_bot + 1.6, radii=3.0, color=[28, 34, 42]),
        # 2x Yellow XT60 Power Trunk Inputs along +X edge (48V + 24V directly opposite PSU barrier strips!)
        *th.box_cmds("Spine_XT60_24V", hat_x1 - 16.0, hat_x1 - 1.0, -34.0, -18.0, z_hat_bot + 1.6, z_hat_bot + 12.6, color=COL_YELLOW_TIE),
        *th.box_cmds("Spine_XT60_48V", hat_x1 - 16.0, hat_x1 - 1.0, -12.0,   4.0, z_hat_bot + 1.6, z_hat_bot + 12.6, color=COL_YELLOW_TIE),
        # 10x Onboard ATO Blade Fuses (4x 7.5A brown/orange + 4x 15A blue + F5 10A red + F6 3A violet)
        *[cmd for k in range(5) for cmd in th.box_cmds(f"Spine_Fuse48_{k}", hat_x0 + 10.0 + k * 12.0, hat_x0 + 18.0 + k * 12.0, -38.0, -19.0, z_hat_bot + 1.6, z_hat_bot + 14.5, color=th.COL_ASA_ACCENT if k < 4 else th.COL_WIRE_RED)],
        *[cmd for k in range(5) for cmd in th.box_cmds(f"Spine_Fuse24_{k}", hat_x0 + 10.0 + k * 12.0, hat_x0 + 18.0 + k * 12.0, -12.0,   7.0, z_hat_bot + 1.6, z_hat_bot + 14.5, color=COL_BLUE_USB if k < 4 else [136, 62, 168])],
        # 4x 6P Molex Mini-Fit Jr. (Q1-Q4 Dual-Rail Power) + 2x 2P Mini-Fit Jr. (CPAP) along -X edge!
        *[cmd for k in range(4) for cmd in th.box_cmds(f"Spine_MiniFit6P_{k}", hat_x0 + 2.0, hat_x0 + 12.0, 14.0 + k * 18.0, 28.0 + k * 18.0, z_hat_bot + 1.6, z_hat_bot + 14.4, color=th.COL_CERAMIC)],
        *th.box_cmds("Spine_MiniFit2P_CPAP", hat_x0 + 16.0, hat_x0 + 36.0, 16.0, 26.0, z_hat_bot + 1.6, z_hat_bot + 14.4, color=th.COL_CERAMIC),
        # 4x 4P Micro-Fit 3.0 (CAN+PRB) + 3x 4P Micro-Fit 3.0 (Load Cells) + 2P Micro-Fit (ESTOP2 on NW low-voltage edge!) + ADS1220 & 5.1V Buck!
        *[cmd for k in range(4) for cmd in th.box_cmds(f"Spine_MicroFitCAN_{k}", hat_x1 - 14.0, hat_x1 - 2.0, 14.0 + k * 13.0, 23.0 + k * 13.0, z_hat_bot + 1.6, z_hat_bot + 11.5, color=COL_TERM_BLACK)],
        *[cmd for k in range(3) for cmd in th.box_cmds(f"Spine_MicroFitLC_{k}",  hat_x0 + 16.0 + k * 14.0, hat_x0 + 26.0 + k * 14.0, hat_y1 - 12.0, hat_y1 - 2.0, z_hat_bot + 1.6, z_hat_bot + 11.5, color=COL_TERM_BLACK)],
        *th.box_cmds("Spine_MicroFit2P_ESTOP", hat_x0 + 2.0, hat_x0 + 12.0, hat_y1 - 12.0, hat_y1 - 4.0, z_hat_bot + 1.6, z_hat_bot + 11.5, color=COL_TERM_BLACK),
        *th.box_cmds("Spine_ADS1220_IC", hat_x0 + 28.0, hat_x0 + 38.0, hat_y1 - 28.0, hat_y1 - 18.0, z_hat_bot + 1.6, z_hat_bot + 4.0, color=[116, 48, 138]),
        *th.cyl_z_cmds("Spine_Buck5V_Ind", hat_x0 + 32.0, 50.0, 12.0, z_hat_bot + 1.6, z_hat_bot + 10.6, color=th.COL_COPPER),

        # 4. Genuine UL/CE Omron G3NB-210B-1 SSR (58x43x26.5 mm baseplate, 38 mm body between flanges, 47.6 mm M4 pitch -> +0.76 mm clear for M4 DIN 934 nut!)
        *th.poly_z_cmds("SSR_BasePlate", [(sx_c - 21.5, sy_c - 29.0), (sx_c + 21.5, sy_c - 29.0), (sx_c + 21.5, sy_c + 29.0), (sx_c - 21.5, sy_c + 29.0)], zt + 0.02, zt + 3.0, radii=2.5, color=COL_CHROME),
        *th.multi_hole_z_cmds("SSR_BotM4", ssr_m4_pts, 4.5, zt - 0.5, zt + 3.5, target="SSR_BasePlate"),
        *th.box_cmds("SSR_Body", sx_c - 21.0, sx_c + 21.0, sy_c - 19.0, sy_c + 19.0, zt + 3.02, zt + 26.5, color=COL_SSR_WHITE),
        *th.box_cmds("SSR_TermRecessS", sx_c - 18.0, sx_c + 18.0, sy_c - 19.0, sy_c - 9.0, zt + 20.5, zt + 27.0, op="cut", target="SSR_Body"),
        *th.box_cmds("SSR_TermRecessN", sx_c - 18.0, sx_c + 18.0, sy_c + 9.0,  sy_c + 19.0, zt + 20.5, zt + 27.0, op="cut", target="SSR_Body"),
        *th.cyl_z_cmds("SSR_LED", sx_c, sy_c, 3.6, zt + 26.55, zt + 27.4, color=th.COL_WIRE_RED),
        *th.cyl_z_cmds("SSR_Scr1", sx_c - 10.5, sy_c - 15.0, 5.8, zt + 20.55, zt + 24.0, color=COL_CHROME),
        *th.cyl_z_cmds("SSR_Scr2", sx_c + 10.5, sy_c - 15.0, 5.8, zt + 20.55, zt + 24.0, op="join", target="SSR_Scr1"),
        *th.cyl_z_cmds("SSR_Scr3", sx_c - 10.5, sy_c + 15.0, 5.8, zt + 20.55, zt + 24.0, op="join", target="SSR_Scr1"),
        *th.cyl_z_cmds("SSR_Scr4", sx_c + 10.5, sy_c + 15.0, 5.8, zt + 20.55, zt + 24.0, op="join", target="SSR_Scr1"),

        # 5. AC Mains Entry Group: Touch-Safe WAGO 221-415 Cover (`50x75x25 mm`) + PE M5 Earth Star Bar (`22x70x20 mm`)!
        *th.poly_z_cmds("AC_WAGO221_Cover", [(88.0, -52.0), (138.0, -52.0), (138.0, 23.0), (88.0, 23.0)], zt, zt + 25.0, radii=3.0, color=[218, 92, 24]),
        *th.box_cmds("AC_WAGO_Lever1", 96.0, 130.0, -38.0, -18.0, zt + 25.02, zt + 27.5, color=th.COL_ASA_ACCENT),
        *th.box_cmds("AC_WAGO_Lever2", 96.0, 130.0,  -8.0,  12.0, zt + 25.02, zt + 27.5, color=th.COL_ASA_ACCENT),
        *th.poly_z_cmds("PE_Earth_StarBar", [(106.0, 35.0), (128.0, 35.0), (128.0, 105.0), (106.0, 105.0)], zt, zt + 8.0, radii=2.0, color=[36, 136, 62]),
        *th.box_cmds("PE_Brass_Bus", 110.0, 124.0, 40.0, 100.0, zt + 8.02, zt + 16.0, color=COL_BRASS),
        *[cmd for k in range(5) for cmd in th.cyl_z_cmds(f"PE_M5_Stud_{k}", 117.0, 46.0 + k * 12.0, 5.0, zt + 16.02, zt + 20.0, color=COL_CHROME)],
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out



# ==============================================================================
# 8. ULTRA-FAITHFUL STATIONARY BED STACK (REAL MIC6 STEP + BAMBU PEI + LOAD CELLS)
# ==============================================================================

def build_ref_bed_stack_v5() -> Path:
    """00_ref_bed_stack.sc — Stationary 256x256 Bambu PEI Bed Stack:
      - REAL official Voron `MIC6_Bed_250.step` (254x254x6.35 mm) centered at (0,0), Z=12.15..18.50!
      - Authentic Bambu Lab 257x257 Textured PEI sheet (Z=19.0..20.0) w/ front grab tab & rear nozzle-wiper ears
      - Black magnetic sheet base (Z=18.5..19.0) + orange Keenovo 235x235 silicone AC heater mat (Z=10.15..12.15)
      - 3x Machined Aluminum Binocular Strain-Gauge Load Cells (55x12.7x12.7 mm, twin strain bridge holes + white potting!)
      - Contoured SendCutSend 0.187" (4.750 mm) 5052-H32 Bed Spider (Z = -28.5..-23.750)
    """
    out = PARTS_DIR / "00_ref_bed_stack.sc"
    mic6_step = IMPORTS_DIR / "MIC6_Bed_250.step"
    # Bambu PEI 257x257 sheet outline w/ authentic front grab tab & rear alignment ears
    pei_pts = [
        (-128.5, -128.5), (-32.0, -128.5), (-28.0, -139.0), (28.0, -139.0), (32.0, -128.5), (128.5, -128.5),
        (128.5, 128.5), (56.0, 128.5), (52.0, 134.5), (28.0, 134.5), (24.0, 128.5),
        (-24.0, 128.5), (-28.0, 134.5), (-52.0, 134.5), (-56.0, 128.5), (-128.5, 128.5),
    ]
    # 3x Binocular Load Cells positioned at (0, +90), (-72, -58), (+72, -58) -> left-end M5 spacers sit 100% on SOLID
    # aluminum of `02_scs_bed_spider.sc` (>= 22 mm clear of all spider lightening cutouts!)
    lc_centers = [(0.0, 90.0), (-72.0, -58.0), (72.0, -58.0)]
    z_sp0 = -28.5
    z_sp1 = -28.5 + 4.750   # exact SendCutSend 0.187" (4.750 mm) `02_scs_bed_spider.sc` top plane!

    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Bed_Stack_V5", parent="root", activate=True, grounded=True),
        # REAL Voron MIC-6 254x254x6.35 mm STEP centered at (0,0), Z=12.15..18.50! + 3x blind M5 mounting bores from below (`MAJ-05`!)
        sc.insert_step(mic6_step, name="MIC6_Official_STEP", flatten=True, matrix=sc.translation_matrix(-127.0, -127.0, 12.15)),
        sc.assign_appearance(color=th.COL_ALUM_SCS, bodies=["MIC6_Bed_250 v2"]),
        *th.multi_hole_z_cmds("MIC6_LoadCellM5", [(lx + 20.0, ly) for (lx, ly) in lc_centers], 4.4, 12.0, 17.2, target="MIC6_Bed_250 v2"),
        # Black magnetic base layer (Z=18.5..19.0) + Bambu Gold Textured PEI Sheet (Z=19.0..20.0)
        *th.poly_z_cmds("Bed_MagBase", [(-128, -128), (128, -128), (128, 128), (-128, 128)], 18.5, 19.0, radii=2.0, color=th.COL_MOTOR_BODY),
        *th.poly_z_cmds("Bed_Bambu_PEI", pei_pts, 19.0, 20.0, radii=2.0, color=th.COL_PEI_GOLD),
        # Orange Keenovo 235x235x2.0 mm Silicone AC Heater Mat beneath MIC-6 (w/ 3x Ø14 thermal-standoff cutouts!)
        *th.poly_z_cmds("Bed_AC_HeaterMat", [(-117.5, -117.5), (117.5, -117.5), (117.5, 117.5), (-117.5, 117.5)], 10.15, 12.10, radii=6.0, color=COL_HEATER_ORANGE),
        *th.multi_hole_z_cmds("Bed_Heater_LCCuts", [(lx + 20.0, ly) for (lx, ly) in lc_centers], 14.0, 9.5, 12.5, target="Bed_AC_HeaterMat"),
    ]
    # 3x Binocular aluminum strain-gauge load cells + M5 thermal isolation standoffs
    for idx, (lx, ly) in enumerate(lc_centers):
        lc_z0, lc_z1 = z_sp1 + 5.0, z_sp1 + 17.7   # 5.0 mm bottom SS spacer + 12.7 mm TAL220B + 18.0 mm top thermal standoff = exact 12.15 mm MIC-6 seat -> REAL M5x35 BHCS (+1.00 mm blind tap clearance!)
        cmds.extend([
            *th.box_cmds(f"LoadCell_{idx}", lx - 27.5, lx + 27.5, ly - 6.35, ly + 6.35, lc_z0, lc_z1, color=COL_LOADCELL_AL),
            # Twin machined binocular strain-gauge holes through Y!
            *th.cyl_y_cmds(f"LC_{idx}_HoleA", lx - 7.5, 0.5 * (lc_z0 + lc_z1), ly - 7.5, ly + 7.5, 8.2, op="cut", target=f"LoadCell_{idx}"),
            *th.cyl_y_cmds(f"LC_{idx}_HoleB", lx + 7.5, 0.5 * (lc_z0 + lc_z1), ly - 7.5, ly + 7.5, 8.2, op="cut", target=f"LoadCell_{idx}"),
            *th.box_cmds(f"LC_{idx}_Slot", lx - 7.5, lx + 7.5, ly - 7.5, ly + 7.5, 0.5 * (lc_z0 + lc_z1) - 1.4, 0.5 * (lc_z0 + lc_z1) + 1.4, op="cut", target=f"LoadCell_{idx}"),
            # White silicone strain-gauge potting strip on top
            *th.box_cmds(f"LC_{idx}_Pot", lx - 12.0, lx + 12.0, ly - 4.0, ly + 4.0, lc_z1, lc_z1 + 1.2, color=COL_POTTING_WHITE),
            # Bottom 5.0 mm spacer (spider -> left end of load cell) & Top 18.0 mm thermal standoff (right end -> MIC-6!)
            *th.cyl_z_cmds(f"LC_{idx}_BotSpc", lx - 20.0, ly, 11.0, z_sp1 + 0.05, lc_z0, color=th.COL_STEEL_RAIL),
            *th.cyl_z_cmds(f"LC_{idx}_BotSpc_M5", lx - 20.0, ly, 5.4, z_sp1 - 0.5, lc_z0 + 0.5, op="cut", target=f"LC_{idx}_BotSpc"),
            *th.cyl_z_cmds(f"LC_{idx}_LeftM5", lx - 20.0, ly, 4.4, lc_z0 - 0.5, lc_z1 + 0.5, op="cut", target=f"LoadCell_{idx}"),
            *th.cyl_z_cmds(f"LC_{idx}_RightM5", lx + 20.0, ly, 5.4, lc_z0 - 0.5, lc_z1 + 0.5, op="cut", target=f"LoadCell_{idx}"),
            *th.cyl_z_cmds(f"LC_{idx}_TopSpc", lx + 20.0, ly, 11.0, lc_z1 + 0.02, 12.10, color=th.COL_CERAMIC),
            *th.cyl_z_cmds(f"LC_{idx}_TopSpc_M5", lx + 20.0, ly, 5.4, lc_z1 - 0.5, 12.50, op="cut", target=f"LC_{idx}_TopSpc"),
        ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out




def build_ref_benchy_midprint_v5() -> Path:
    """00_ref_benchy_midprint.sc — Layer-1 3DBenchy hull footprint sitting cleanly atop Bambu PEI (`Z=20.02..20.22`, 0 clash!)."""
    out = PARTS_DIR / "00_ref_benchy_midprint.sc"
    hull_pts = [
        (-30.0, -13.0), (14.0, -15.5), (29.8, 0.0), (14.0, 15.5), (-30.0, 13.0),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Benchy_Layer1_V52", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Benchy_MidHull", hull_pts, 20.02, 20.12, radii=4.0, color=th.COL_ASA_ACCENT),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out

# ==============================================================================
# 9. BUILD ALL & RENDER ULTRA-RES COTS REFERENCE GALLERY PLATE!
# ==============================================================================

def build_ref_skirt_panel_hw_v76() -> Path:
    """00_ref_skirt_panel_hw.sc — Rev 7.6 R3 Panel-Mount Electrical Skirt COTS Hardware (World Coordinates!):
      1. IEC C14 10A Switched/Fused Mains Inlet on Q1 East-North skirt (`X=235..271.5, Y=206.0, Z=-64.0`, 34 mm rear depth w/ insulated spades!)
      2. 22 mm Mushroom E-Stop (2x NC contact blocks, 55 mm rear depth!) on Q4 South-East front skirt (`X=212.0, Y=-297..-211, Z=-60.0`)
      3. Panel-Mount USB-A Bulkhead (`Ø24` D-type flange + 35 mm rear cable boot!) on Q4 South-East front skirt (`X=166.0, Y=-271.5..-231, Z=-60.0`)
    """
    out = PARTS_DIR / "00_ref_skirt_panel_hw.sc"
    x_pl = c.FRAME_OUT + 3.25  # 269.25 (outer face of 3.2 mm ASA skirt plate)
    yc_i, zc_i = 206.0, -60.0
    xc_e, zc_e = 212.0, -60.0
    xc_u, zc_u = 166.0, -60.0
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Skirt_Panel_HW_V76", parent="root", activate=True, grounded=True),
        # 1. IEC C14 10A Switched/Fused Inlet (Q1 East-North, vertical 27.5x47.5 + 40 mm M3 ears, strictly East AC corridor — 1 joined body!)
        *th.poly_x_cmds("Ref_IEC_C14", [(yc_i - 24.5, zc_i - 25.0), (yc_i + 24.5, zc_i - 25.0), (yc_i + 24.5, zc_i + 25.0), (yc_i - 24.5, zc_i + 25.0)], x_pl + 0.05, x_pl + 2.4, radii=1.5, color=COL_TERM_BLACK),
        *th.box_cmds("IEC_C14_RockerSw", x_pl + 2.35, x_pl + 5.2, yc_i - 9.0, yc_i + 9.0, zc_i + 8.0, zc_i + 21.0, op="join", target="Ref_IEC_C14"),
        *th.poly_x_cmds("IEC_C14_RearBody", [(yc_i - 13.2, zc_i - 23.2), (yc_i + 13.2, zc_i - 23.2), (yc_i + 13.2, zc_i + 23.2), (yc_i - 13.2, zc_i + 23.2)], 236.0, x_pl + 0.15, radii=2.0, op="join", target="Ref_IEC_C14"),
        *th.multi_hole_x_cmds("IEC_C14_EarM3", x_pl - 0.5, x_pl + 3.0, [(yc_i - 20.0, zc_i), (yc_i + 20.0, zc_i)], c.M3_CLEAR, target="Ref_IEC_C14"),
        # 2. 22 mm Mushroom E-Stop (2x NC) on Q4 Front-Right South Skirt (Y=-297..-211, 55 mm rear clearance — 1 joined body!)
        *th.cyl_y_cmds("Ref_EStop_22mm", xc_e, zc_e, -(x_pl + 27.5), -(x_pl + 12.8), 40.0, color=th.COL_WIRE_RED),
        *th.cyl_y_cmds("EStop_Stem", xc_e, zc_e, -(x_pl + 13.2), -(x_pl + 2.4), 20.0, op="join", target="Ref_EStop_22mm"),
        *th.cyl_y_cmds("EStop_YellowCollar", xc_e, zc_e, -(x_pl + 2.6), -(x_pl + 0.05), 44.0, op="join", target="Ref_EStop_22mm"),
        *th.cyl_y_cmds("EStop_MountBushing", xc_e, zc_e, -(x_pl + 0.2), -251.8, 21.8, op="join", target="Ref_EStop_22mm"),
        *th.box_cmds("EStop_NC_Blocks", xc_e - 14.5, xc_e + 14.5, -252.2, -212.0, zc_e - 18.0, zc_e + 18.0, op="join", target="Ref_EStop_22mm"),
        # 3. Front Panel-Mount USB-A 3.0 Bulkhead (`H-CALIB-USB`, 29 mm M3 ear pitch, 16.6x9.6 mm overmolded rear boot!) on Q4 Front-Right South Skirt (1 joined body!)
        *th.poly_y_cmds("Ref_USBA_Bulkhead", [(xc_u - 18.0, zc_u - 8.5), (xc_u + 18.0, zc_u - 8.5), (xc_u + 18.0, zc_u + 8.5), (xc_u - 18.0, zc_u + 8.5)], -(x_pl + 2.6), -(x_pl + 0.05), radii=2.0, color=COL_TERM_BLACK),
        *th.box_cmds("USBA_Bulk_PortChrome", xc_u - 7.0, xc_u + 7.0, -(x_pl + 2.9), -(x_pl + 2.5), zc_u - 3.5, zc_u + 3.5, op="join", target="Ref_USBA_Bulkhead"),
        *th.poly_y_cmds("USBA_Bulk_RearBoot", [(xc_u - 8.3, zc_u - 4.8), (xc_u + 8.3, zc_u - 4.8), (xc_u + 8.3, zc_u + 4.8), (xc_u - 8.3, zc_u + 4.8)], -(x_pl + 0.2), -232.0, radii=1.5, op="join", target="Ref_USBA_Bulkhead"),
        *th.multi_hole_y_cmds("USBA_Bulk_EarM3", -(x_pl + 3.2), -(x_pl - 0.5), [(xc_u - 14.5, zc_u), (xc_u + 14.5, zc_u)], c.M3_CLEAR, target="Ref_USBA_Bulkhead"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_all_v5_cots() -> None:
    print("=== Building Rev 5.0 Manufacturer-STEP & Ultra-Faithful COTS Reference Library ===")
    builders = [
        ("WS7040 CPAP (Official STEP)", build_ref_ws7040_cpap_step),
        ("WS7040 BLDC Driver (Official STEP)", build_ref_ws7040_driver_step),
        ("Omron D2F Switch (Official STEP)", build_ref_omron_d2f_step),
        ("Trianglelab CHC XL + 21mm Volcano Cu", build_ref_chc_xl_v5),
        ("HIWIN MGN9C Lower Y (191 mm)", lambda: build_ref_hiwin_mgn9(191.0, 47.0, "C", "00_ref_mgn9c_lower_y.sc")),
        ("HIWIN MGN9C Upper X (191 mm)", lambda: build_ref_hiwin_mgn9(191.0, 47.0, "C", "00_ref_mgn9c_upper_x.sc")),
        ("HIWIN MGN9H Outer E (200 mm)", lambda: build_ref_hiwin_mgn9(200.0, 38.0, "H", "00_ref_mgn9h_outer_e.sc")),
        ("HIWIN MGN9H Outer N (200 mm)", lambda: build_ref_hiwin_mgn9(200.0, 38.0, "H", "00_ref_mgn9h_outer_n.sc")),
        ("HIWIN MGN12H Z Rail (300 mm, Z_nom=44)", lambda: build_ref_hiwin_mgn12_z(44.0, 300.0)),
        ("StepperOnline NEMA-17 + 20T GT2", build_ref_nema17_v5),
        ("StepperOnline NEMA-17 Bare (Z/E)", build_ref_nema17_bare_v5),
        ("Bondtech BMG 3:1 Geared Bowden Extruder", build_ref_bmg_extruder_v5),
        ("2510 7-Blade Axial Fan", lambda: build_ref_axial_fan_v5(25.0, 10.0, 20.0, "00_ref_fan_2510.sc")),
        ("4010 7-Blade Axial Fan", lambda: build_ref_axial_fan_v5(40.0, 10.0, 32.0, "00_ref_fan_4010.sc")),
        ("BIGTREETECH SKR 3 EZ V1.0 (109.7x98)", build_ref_mcu_48v_v5),
        ("Passive Toolhead Breakout PCB (32x22)", build_ref_toolhead_pcb_v6),
        ("Arducam 1080p 120deg USB UVC Camera", build_ref_arducam_uvc_v6),
        ("Central 5-Block Spine HAT + Dual-PSU Deck", build_ref_central_elec_deck_v5),
        ("Stationary MIC-6 STEP + PEI + Load Cells", build_ref_bed_stack_v5),
        ("Layer-1 3DBenchy Footprint (Z=20.02..20.22)", build_ref_benchy_midprint_v5),
    ]
    for label, fn in builders:
        p = fn()
        ev = sc.eval_design(p)
        print(f"  [OK] {label:<42s} -> {p.name:<30s} ({len(ev.get('bodies', [])):3d} bodies)")


def render_cots_gallery() -> None:
    """Render clean studio verification snapshots of every high-visibility COTS component."""
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    # Build a showcase tray placing key individual COTS items cleanly side-by-side for instant visual QA!
    tray = CAD_DIR / "asm_v5_cots_showcase.sc"
    cmds: List[sc.Cmd] = [
        sc.insert_design(PARTS_DIR / "00_ref_chc_xl.sc", name="Show_CHCXL", translate=[0.0, 0.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_cpap.sc", name="Show_WS7040", translate=[65.0, 0.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_ws7040_driver.sc", name="Show_WS7040Drv", translate=[140.0, 0.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_nema17_40.sc", name="Show_NEMA17", translate=[-65.0, 0.0, 40.0]),
        sc.insert_design(PARTS_DIR / "00_ref_fan_2510.sc", name="Show_Fan2510", translate=[-65.0, -55.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_fan_4010.sc", name="Show_Fan4010", translate=[-20.0, -55.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_omron_d2f.sc", name="Show_Omron", translate=[30.0, -55.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_skr_pico.sc", name="Show_MCU48V", translate=[95.0, -65.0, 0.0]),
        sc.insert_design(PARTS_DIR / "00_ref_mgn9c_lower_y.sc", name="Show_MGN9C", translate=[-90.0, 55.0, 0.0]),
    ]
    sc.run_script(cmds, save_file=tray, force_overwrite=True)

    # Render showcase + dedicated closeups of CHC XL, Central Elec Deck, and Bed Stack!
    sc.snapshot_cad(tray, RENDERS_DIR / "v5_cots_showcase.png", view="iso", width=1800, height=1100, quality="ultra")
    sc.snapshot_cad(PARTS_DIR / "00_ref_chc_xl.sc", RENDERS_DIR / "v5_cots_chc_xl.png", view="iso", width=1200, height=1400, quality="ultra")
    sc.snapshot_cad(PARTS_DIR / "00_ref_central_elec_deck.sc", RENDERS_DIR / "v5_cots_elec_deck.png", view="iso", width=1600, height=1100, quality="ultra")
    sc.snapshot_cad(PARTS_DIR / "00_ref_bed_stack.sc", RENDERS_DIR / "v5_cots_bed_stack.png", view="iso", width=1600, height=1100, quality="ultra")
    print("  [OK] Rendered 4 ultra-res COTS QA plates in cad/renders/")


if __name__ == "__main__":
    build_all_v5_cots()
    render_cots_gallery()
