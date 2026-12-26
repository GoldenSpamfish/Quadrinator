"""Quadrinator Rev 6.0 — Monolithic Onshape-`Lighten` Frame Base (`-8` Z-motor plates & `-32` M4 bolts!),
BTT SKR 3 EZ Corner Bay, Blade-Edge-Free Z-Thrust Cap, Continuous Vertical Warren-Truss Tower & Arducam Mount!

Major Rev 6.0 Upgrades:
  1. **True Onshape-`Lighten` Offset-Perimeter Warren-Truss Skeletonization:**
     - `Q1_Frame_Base` East skirt wall: 2 rows of full-span offset-perimeter Warren-truss pockets (`R3.0` corners,
       `R1.3` rolling floor fillets, `0.5 mm` outer rim chamfers!).
     - `Q1_Corner_Tower` NE columns: continuous vertical zig-zag Warren truss (`◁ ▷ ◁ ▷ ◁ ▷`, `R2.2` corners,
       `R1.2` floor fillets, `0.5 mm` rim chamfers — replaces lone floating triangles!).
  2. **Part-Count Reduction (`-8` Printed Parts, `-32` M4 Bolts & `-32` Inserts Across 4 Quads!):**
     - Integrates Z-motor mounting shelves directly into monolithic `01_frame_base_q1.sc` (`Z = -35..-29`)!
  3. **Zero Blade Edges & Smooth Global Fillets (Fixes User Screenshots 2, 5 & 6!):**
     - `Q1_ZThrustN/E_Deck` extended to `Y/X = 199.5` & `01_z_thrust_cap.sc` widened to `±20.5 mm` (`R4.0` corners)
       so ALL 4 `Ø6.8` `Motor_Z` driver bores are 100% enclosed full circles — ZERO grazing blade edge!
     - Replaced ALL sharp 45° V-gable cuts (`Q1_BaseSeamN/E_Win`, `Q1_PostSeamN/E_Win`, `Q1_Skirt_ElecBayCut`) with
       clean rounded-rectangle windows (`R4.0` corners + `0.5 mm` chamfers)!
     - Sculpted smooth concave-filleted knee haunches on `Q1_Corner_Tower` (zero jagged sharp steps beside MGN12!).
  4. **Electrical Packaging Integration (`docs/ELECTRICAL_PACKAGING_HANDOFF.md`):**
     - Deepened Base Tub (`Z = -114..+70` = `184 mm` H2D-fit) w/ `130 × 110 mm` outward bay & `102 × 76 mm` M3 inserts
       for locked **`BIGTREETECH SKR 3 EZ V1.0`** (`109.7 × 98.0 × 26 mm`) + matching `01_elec_door_bezel.sc` w/ `4010` fan!
     - Added **`01_bed_cam_mount.sc`** (`42°`-tilted filleted shroud/mount for `Arducam 1080p 120° USB UVC` on Q1 East Top Beam!).
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import List

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_lgantry as lg  # noqa: E402

AGCAD_DFM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-dfm.exe"
AGCAD_SKETCH_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sketch-audit.exe"


FLEX_DRIVER_BORE = 7.6  # mm


def _curved_chase_zip_cmds(prefix: str, z_center: float, target: str) -> List[sc.Cmd]:
    """Rev 7.6 Smooth Circular Crescent Zip-Tie Tunnel behind the 45° NE Corner Cable Chase (`X+Y=517.0`).
    Eliminates sharp 90° dead-end corners so a 2.5 mm zip tie glides smoothly around the `R7.2` outer arc with ZERO jamming,
    and opens BOTH mouths strictly inside the open corner notch (`+5.3 mm` clear of Clear PC panels `u <= 248.0`)!
      - Center `(258.85, 258.85)` (`n=+0.5 mm` into open chase), `r_in=4.0 mm` (solid rounded D-post `3.5 mm` thick), `r_out=7.2 mm` (`3.2 mm` radial slot x `4.8 mm` tall).
      - Deepest X/Y = `251.65 mm` (`+2.65 mm` solid ASA clear of `Q1_TieWin_NE` @ 249.0; `+5.7 mm` clear of NE MGN12 rail bores!).
    """
    cx_a, cy_a = 258.85, 258.85
    r_in, r_out = 4.0, 7.2
    s2 = 1.0 / math.sqrt(2.0)
    # Continuous smooth circular arc from 135° (North chase mouth) through 225° (deep apex) to 315° (East chase mouth)
    n_arc = 10
    outer_pts = []
    inner_pts = []
    for k in range(n_arc + 1):
        ang = math.radians(135.0 + 180.0 * (k / float(n_arc)))
        outer_pts.append((cx_a + r_out * math.cos(ang), cy_a + r_out * math.sin(ang)))
        inner_pts.append((cx_a + r_in * math.cos(ang), cy_a + r_in * math.sin(ang)))
    # Extend mouths +1.4 mm outward along (+s2, +s2) to cleanly pierce the X+Y=517.0 chase face with zero coplanar skin
    ext = 1.4
    p_n_out = (outer_pts[0][0] + ext * s2, outer_pts[0][1] + ext * s2)
    p_n_in  = (inner_pts[0][0] + ext * s2, inner_pts[0][1] + ext * s2)
    p_e_out = (outer_pts[-1][0] + ext * s2, outer_pts[-1][1] + ext * s2)
    p_e_in  = (inner_pts[-1][0] + ext * s2, inner_pts[-1][1] + ext * s2)
    crescent_xy = [p_n_out, *outer_pts, p_e_out, p_e_in, *reversed(inner_pts), p_n_in]
    return th.poly_z_cmds(prefix, crescent_xy, z_center - 2.4, z_center + 2.4, radii=0.0, op="cut", target=target)


def flex_driver_bore_cmds(target: str = "Q1_Corner_Tower", z_mid: float = 119.0) -> List[sc.Cmd]:
    """4x driver bores through the NE corner, in line with the flex tab's L-gantry screws (u = +/-10, z = z_mid +/- 27).

    The tab goes on the open carriage first, then the L-gantry goes in, and these screws are driven from outside.
    7.6 mm lets a 1/4 in hex bit through (7.3 mm across corners). Pull the corner harnesses after this.
    """
    s2 = 1.0 / math.sqrt(2.0)
    o = c.CORNER_CARR_FACE_XY
    return [
        sc.cmd("construct.plane.three_points",
               a={"point": [o, o, z_mid]}, b={"point": [o - 10.0 * s2, o + 10.0 * s2, z_mid]}, c={"point": [o, o, z_mid + 10.0]},
               name="Q1_FlexDrv_Pl"),
        sc.cmd("sketch.create", plane="Q1_FlexDrv_Pl", name="Q1_FlexDrv_Sk"),
        *[sc.dim_circle([u, v], FLEX_DRIVER_BORE) for u in (-10.0, 10.0) for v in (-27.0, 27.0)],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="42.0000 mm", direction="positive", operation="cut", targets=[target], name="Q1_FlexDrv_Bores"),
    ]


def build_frame_base_v5() -> Path:
    """01_frame_base_q1.sc — Rev 6.0 266x266x184 mm Monolithic H2D ASA Base Tub (`Z = -114..+70`):
      - Integrates Dual Direct-Drive Z-Motor mounting shelves (`-8` printed plates & `-32` M4 bolts/inserts!).
      - Resized `130 × 110 mm` outward-facing corner bay (`X=68..198, Z=-104..+6`) w/ exact `102 × 76 mm` M3 brass
        inserts for locked **`BIGTREETECH SKR 3 EZ V1.0`** (`109.7 × 98.0 × 26.0 mm`)!
      - Extended `Q1_ZThrustN/E_Deck` (`Y/X = 199.5..246`) cleanly encloses all 4 `Ø6.8` driver bores (ZERO blade edge!).
      - TRUE Onshape-`Lighten` Warren-truss skeletonization on East skirt wall + rounded windows everywhere!
    """
    out = c.PARTS_DIR / "01_frame_base_q1.sc"
    z_fl = c.BASE_Z_FLOOR     # -114.0
    z_tp = c.BASE_Z_TOP       # -108.0
    z_top = c.TOWER_Z_BOT     # +70.0
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0 mm
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)  # -49.0 mm

    base_floor_xy = [
        (0.0, 148.0), (148.0, 148.0), (148.0, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    skirt_xy = [
        (0.0, c.ZPOST_IN), (c.ZPOST_IN, c.ZPOST_IN), (c.ZPOST_IN, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    # Exact BIGTREETECH SKR 3 EZ V1.0 M3 mounting pattern (`102.0 × 76.0 mm` centered on `(133.0, -49.0)`!)
    mcu_m3 = [(bay_cx - 51.0, bay_cz - 38.0), (bay_cx + 51.0, bay_cz - 38.0),
              (bay_cx + 51.0, bay_cz + 38.0), (bay_cx - 51.0, bay_cz + 38.0)]
    # 3x Vertical Base <-> Tower M5 tie-bolt clearance holes
    tower_tie_m5 = [(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]
    # Integrated Motor_Z M3 mounting holes (exact NEMA-17 31x31 pattern @ Z=-35..-29!)
    zmot_n_m3 = [(c.LS_XY + sx * 15.5, c.LS_BACK + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]
    zmot_e_m3 = [(c.LS_BACK + sx * 15.5, c.LS_XY + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Base_ASA_V6", parent="root", activate=True, grounded=True),
        # 1. Base floor plate (Z=-114..-108)
        *th.poly_z_cmds(
            "Q1_Frame_Base", base_floor_xy, z_fl, z_tp,
            radii=[0.0, 8.0, 0.0, 0.0, 5.0, 0.0], color=c.COL_ASA_DARK,
        ),
        # 2. 21 mm thick Outer L-Skirt Perimeter Wall (Z=-108..+70.000)
        *th.poly_z_cmds(
            "Q1_Skirt_Wall", skirt_xy, z_tp - 0.1, z_top,
            radii=[0.0, 5.0, 0.0, 0.0, 5.0, 0.0], op="join", target="Q1_Frame_Base",
        ),
        sc.fillet_edges(
            [[120.0, c.ZPOST_IN, z_tp], [c.ZPOST_IN, 120.0, z_tp]],
            2.0, body="Q1_Frame_Base", tangent_chain=True, corner="rolling", name="Base_FloorWallFillet",
        ),
        # 3. Stationary Bed Spider Pedestal (clean corbel flush from floor Z=-108 up to spider seat Z=-28.5 — zero -135 deg chamfer pinch!)
        *th.poly_x_cmds(
            "Q1_BedPed_Corbel",
            [(148.0, z_tp - 0.05), (166.0, z_tp - 0.05), (166.0, -28.5), (134.0, -28.5), (134.0, -52.0), (148.0, -68.0)],
            0.0, 16.0, radii=[0.0, 0.0, 2.0, 2.0, 4.0, 0.0], op="join", target="Q1_Frame_Base",
        ),
        sc.chamfer_edges([[100.0, 148.0, z_tp]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_FloorBayCh"),
        # 4. Outward-Facing BTT SKR 3 EZ Standoff Rails (`Y=218.0..230.5`, 12.5 mm solid depth for 3.4xD direct-tapped M3!)
        *th.poly_y_cmds("Q1_MCU_RailL", [(bay_cx - 57.5, z_tp - 0.1), (bay_cx - 44.5, z_tp - 0.1), (bay_cx - 44.5, bay_cz + 45.0), (bay_cx - 57.5, bay_cz + 45.0)], 218.0, 230.5, radii=[0.0, 0.0, 2.5, 2.5], op="join", target="Q1_Frame_Base"),
        *th.poly_y_cmds("Q1_MCU_RailR", [(bay_cx + 44.5, z_tp - 0.1), (bay_cx + 57.5, z_tp - 0.1), (bay_cx + 57.5, bay_cz + 45.0), (bay_cx + 44.5, bay_cz + 45.0)], 218.0, 230.5, radii=[0.0, 0.0, 2.5, 2.5], op="join", target="Q1_Frame_Base"),
        # 5. Interlocking Cylindrical Alignment Dowel Pin & Socket on X=0 & Y=0 seams
        *th.cyl_x_cmds("Q1_BaseKey_Male", -3.8, 0.5, 255.5, -40.0, 8.0, op="join", target="Q1_Frame_Base"),
        sc.chamfer_edges([[-3.8, 255.5, -36.0]], 0.8, body="Q1_Frame_Base", tangent_chain=True, name="Base_KeyNoseCh"),
        *th.cyl_y_cmds("Q1_BaseKey_Fem", 255.5, -40.0, -0.5, 4.2, 8.30, op="cut", target="Q1_Frame_Base"),

        # 6. CLEAN ROUNDED-RECTANGLE 130x110 mm BTT SKR 3 EZ SERVICE BAY (ZERO jagged 45° gable roof!)
        *th.poly_y_cmds(
            "Q1_Skirt_ElecBayCut",
            [(c.BAY_X0, c.BAY_Z0), (c.BAY_X1, c.BAY_Z0), (c.BAY_X1, c.BAY_Z1), (c.BAY_X0, c.BAY_Z1)],
            c.ZPOST_IN - 2.0, c.FRAME_OUT + 2.0, radii=5.0, op="cut", target="Q1_Frame_Base",
        ),
        sc.chamfer_edges([[c.BAY_X0, c.FRAME_OUT, bay_cz]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_BayOutCh"),
        sc.chamfer_edges([[c.BAY_X0, c.ZPOST_IN, bay_cz]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_BayInCh"),

        # 7. BALANCED ONSHAPE-`LIGHTEN` WARREN TRUSS + C4-IDENTICAL MODULAR SKIRT ACCESSORY PORT (Rev 7.6 R3 Electrical Handoff!)
        #    - Trims East Warren truss to Y=76..134 (1 crisp bay, +8.5 mm solid pier to port M3 bores!)
        #    - Adds 88 x 52 mm rounded Accessory Port (Y=148..236, Z=-86..-34) w/ 4x self-threading M3 ears:
        #      * Q1 East-North -> IEC C14 10A Mains Inlet (strictly in East AC corridor, +12.6 mm clear of Spool E1!)
        #      * Q4 South-East -> 22 mm Mushroom E-Stop (2x NC) + Front Panel-Mount USB-A Bulkhead!
        #      * Q2 & Q3       -> Flush Dark ASA Blanking Plates (keeps ALL 4 Base prints 100% identical!)
        *lg.lighten_warren_bay_cmds(
            "Base_LightenE_Full", "YZ", c.FRAME_OUT, 76.0, 134.0, -98.0, 12.0, 10.5,
            target_body="Q1_Frame_Base", n_bays=2, strut_w=10.0, corner_r=5.0, vertical=True,
            floor_r=2.0, rim_chamfer=0.60, direction="negative", flip_v=False,
        ),
        *th.poly_x_cmds(
            "Base_AuxSkirtPort",
            [(148.0, -86.0), (236.0, -86.0), (236.0, -34.0), (148.0, -34.0)],
            c.ZPOST_IN - 2.0, c.FRAME_OUT + 2.0, radii=4.0, op="cut", target="Q1_Frame_Base",
        ),
        sc.chamfer_edges([[c.FRAME_OUT, 192.0, -86.0]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_AuxPortOutCh"),
        sc.chamfer_edges([[c.ZPOST_IN,  192.0, -86.0]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_AuxPortInCh"),
        *th.multi_hole_x_cmds(
            "Base_AuxSkirtPort_M3", c.FRAME_OUT - 10.5, c.FRAME_OUT + 0.5,
            [(142.5, -78.0), (241.5, -78.0), (241.5, -42.0), (142.5, -42.0)],
            c.M3_TAP_PLASTIC, target="Q1_Frame_Base",
        ),

        # 8. INTEGRATED MONOLITHIC DUAL-Z MOTOR SHELVES (`Z=-35..-29`, `-8` parts & `-32` M4 bolts!) + BLADE-EDGE-FREE Z-THRUST DECKS!
        # Each leg flares 3.5 mm where it meets the wall. Its inner face stays flat, because the motor has only 0.4 mm there.
        # North Z-Motor monolithic shelf + side piers (Z=-108..-29, 100% open below Z=-35 for Motor_Z!)
        *th.poly_z_cmds("Q1_ZMotN_LegL", [(13.5, 196.0), (22.4, 196.0), (22.4, c.ZPOST_IN + 1.0), (10.0, c.ZPOST_IN + 1.0), (10.0, c.ZPOST_IN), (13.5, c.ZPOST_IN - 3.5)], z_tp - 0.1, -29.0, radii=[2.5, 0.0, 0.0, 0.0, 0.0, 5.0], op="join", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Q1_ZMotN_LegR", [(74.5, 196.0), (65.6, 196.0), (65.6, c.ZPOST_IN + 1.0), (78.0, c.ZPOST_IN + 1.0), (78.0, c.ZPOST_IN), (74.5, c.ZPOST_IN - 3.5)], z_tp - 0.1, -29.0, radii=[2.5, 0.0, 0.0, 0.0, 0.0, 5.0], op="join", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Q1_ZMotN_Shelf", [(13.5, 196.0), (74.5, 196.0), (74.5, c.ZPOST_IN + 1.0), (13.5, c.ZPOST_IN + 1.0)], -35.0, -29.0, radii=2.5, op="join", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZMotN_Pilot", c.LS_XY, c.LS_BACK, 22.8, -36.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZMotN_M3", zmot_n_m3, c.M3_CLEAR, -36.0, -28.0, target="Q1_Frame_Base"),
        # Widened Z-Thrust Deck (`Y=198.0..246, X=22.0..66.0`, dropped bevel lip Z=-4.0 -> >= 2.6 mm wall around ALL Ø6.8 driver bores! Fixes 0.54 mm ligament!)
        *th.poly_x_cmds(
            "Q1_ZThrustN_Deck",
            [(198.0, 16.0), (c.ZPOST_IN + 1.0, 16.0), (c.ZPOST_IN + 1.0, -24.5), (235.5, -24.5), (198.0, -4.0)],
            22.0, 66.0, radii=[2.0, 0.0, 0.0, 0.0, 2.0], op="join", target="Q1_Frame_Base",
        ),
        *th.cyl_z_cmds("Q1_ZThrustN_CplClr", c.LS_XY, c.LS_BACK, 20.5, -26.0, 1.85, op="cut", target="Q1_Frame_Base"),
        # Front hex-key access window (15x16 mm) directly exposing UPPER D19L25 jaw coupler hub (Z=-8.4..+1.0) while keeping 608ZZ housing 360° solid! (`NEW-V75R2-03`!)
        *th.poly_y_cmds("Q1_ZThrustN_GrubWin", [(c.LS_XY - 7.5, -14.0), (c.LS_XY + 7.5, -14.0), (c.LS_XY + 7.5, 2.0), (c.LS_XY - 7.5, 2.0)], 196.0, c.LS_BACK, radii=3.0, op="cut", target="Q1_Frame_Base"),
        *th.circle_loft_z_cmds("Q1_ZThrustN_Cone", [(1.80, c.LS_XY, c.LS_BACK, 20.5), (6.05, c.LS_XY, c.LS_BACK, 12.0)], op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZThrustN_Thru", c.LS_XY, c.LS_BACK, 12.0, 5.95, 17.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZThrustN_608Seat", c.LS_XY, c.LS_BACK, 22.04, 8.90, 16.5, op="cut", target="Q1_Frame_Base"),
        # Direct-tapped M3x0.5 into plastic (Ø2.80 pilot, hand-tap, 12.5 mm bore -> 11.7 mm = 3.90xD engagement w/ M3x16 SHCS; 1-time assembly, -16 inserts!)
        *th.multi_hole_z_cmds("Q1_ZThrustN_CapM3", [(c.LS_XY - 15.6, c.LS_BACK), (c.LS_XY + 15.6, c.LS_BACK)], c.M3_TAP_PLASTIC, 3.5, 16.5, target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZThrustN_Drv", zmot_n_m3, 6.8, -26.0, 17.0, target="Q1_Frame_Base"),

        # Roots of the thrust deck
        sc.fillet_edges([[22.0, c.ZPOST_IN, 5.0], [66.0, c.ZPOST_IN, 5.0]], 3.0, body="Q1_Frame_Base", tangent_chain=False, corner="rolling", name="Base_ZThrustN_RootFil"),
        # Symmetric East Z-Motor monolithic shelf + Blade-Edge-Free Z-Thrust Deck!
        *th.poly_z_cmds("Q1_ZMotE_LegL", [(196.0, 13.5), (196.0, 22.4), (c.ZPOST_IN + 1.0, 22.4), (c.ZPOST_IN + 1.0, 10.0), (c.ZPOST_IN, 10.0), (c.ZPOST_IN - 3.5, 13.5)], z_tp - 0.1, -29.0, radii=[2.5, 0.0, 0.0, 0.0, 0.0, 5.0], op="join", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Q1_ZMotE_LegR", [(196.0, 74.5), (196.0, 65.6), (c.ZPOST_IN + 1.0, 65.6), (c.ZPOST_IN + 1.0, 78.0), (c.ZPOST_IN, 78.0), (c.ZPOST_IN - 3.5, 74.5)], z_tp - 0.1, -29.0, radii=[2.5, 0.0, 0.0, 0.0, 0.0, 5.0], op="join", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Q1_ZMotE_Shelf", [(196.0, 13.5), (c.ZPOST_IN + 1.0, 13.5), (c.ZPOST_IN + 1.0, 74.5), (196.0, 74.5)], -35.0, -29.0, radii=2.5, op="join", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZMotE_Pilot", c.LS_BACK, c.LS_XY, 22.8, -36.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZMotE_M3", zmot_e_m3, c.M3_CLEAR, -36.0, -28.0, target="Q1_Frame_Base"),
        *th.poly_y_cmds(
            "Q1_ZThrustE_Deck",
            [(198.0, 16.0), (c.ZPOST_IN + 1.0, 16.0), (c.ZPOST_IN + 1.0, -24.5), (235.5, -24.5), (198.0, -4.0)],
            22.0, 66.0, radii=[2.0, 0.0, 0.0, 0.0, 2.0], op="join", target="Q1_Frame_Base",
        ),
        *th.cyl_z_cmds("Q1_ZThrustE_CplClr", c.LS_BACK, c.LS_XY, 20.5, -26.0, 1.85, op="cut", target="Q1_Frame_Base"),
        # Symmetric East front hex-key access window exposing UPPER D19L25 jaw coupler hub (Z=-8.4..+1.0)! (`NEW-V75R2-03`!)
        *th.poly_x_cmds("Q1_ZThrustE_GrubWin", [(c.LS_XY - 7.5, -14.0), (c.LS_XY + 7.5, -14.0), (c.LS_XY + 7.5, 2.0), (c.LS_XY - 7.5, 2.0)], 196.0, c.LS_BACK, radii=3.0, op="cut", target="Q1_Frame_Base"),
        *th.circle_loft_z_cmds("Q1_ZThrustE_Cone", [(1.80, c.LS_BACK, c.LS_XY, 20.5), (6.05, c.LS_BACK, c.LS_XY, 12.0)], op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZThrustE_Thru", c.LS_BACK, c.LS_XY, 12.0, 5.95, 17.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_ZThrustE_608Seat", c.LS_BACK, c.LS_XY, 22.04, 8.90, 16.5, op="cut", target="Q1_Frame_Base"),
        # Direct-tapped M3x0.5 into plastic (Ø2.80 pilot, hand-tap, 12.5 mm bore -> 11.7 mm = 3.90xD engagement w/ M3x16 SHCS!)
        *th.multi_hole_z_cmds("Q1_ZThrustE_CapM3", [(c.LS_BACK, c.LS_XY - 15.6), (c.LS_BACK, c.LS_XY + 15.6)], c.M3_TAP_PLASTIC, 3.5, 16.5, target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_ZThrustE_Drv", zmot_e_m3, 6.8, -26.0, 17.0, target="Q1_Frame_Base"),

        sc.fillet_edges([[c.ZPOST_IN, 22.0, 5.0], [c.ZPOST_IN, 66.0, 5.0]], 3.0, body="Q1_Frame_Base", tangent_chain=False, corner="rolling", name="Base_ZThrustE_RootFil"),

        # 9. CLEAN ROUNDED-RECTANGLE BASE<->TOWER M5 TIE WINDOWS & BASE SEAM ACCESS POCKETS (ZERO 45° V-Gable Blade Edges!)
        *th.poly_y_cmds("Q1_TieWin_N", [(17.0, 2.0), (31.0, 2.0), (31.0, 56.0), (17.0, 56.0)], c.ZPOST_IN + 5.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        *th.poly_x_cmds("Q1_TieWin_E", [(17.0, 2.0), (31.0, 2.0), (31.0, 56.0), (17.0, 56.0)], c.ZPOST_IN + 5.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        *th.poly_y_cmds("Q1_TieWin_NE", [(235.0, 2.0), (249.0, 2.0), (249.0, 56.0), (235.0, 56.0)], c.ZPOST_IN + 9.0, c.FRAME_OUT + 1.0, radii=2.5, op="cut", target="Q1_Frame_Base"),
        # 6.2 mm holes under 10 mm washers. The screws are 230 mm apart and two ASA prints can shrink differently by 0.3 mm
        *th.multi_hole_z_cmds("Q1_BaseTower_M5", tower_tie_m5, 6.2, 55.0, z_top + 1.0, target="Q1_Frame_Base"),
        *th.poly_y_cmds("Q1_BaseSeamN_Win", [(14.0, -78.0), (61.5, -78.0), (61.5, 38.0), (14.0, 38.0)], c.ZPOST_IN + 2.5, 260.4, radii=4.0, op="cut", target="Q1_Frame_Base"),
        *th.poly_x_cmds("Q1_BaseSeamE_Win", [(14.0, -78.0), (61.5, -78.0), (61.5, 38.0), (14.0, 38.0)], c.ZPOST_IN + 2.5, 260.4, radii=4.0, op="cut", target="Q1_Frame_Base"),

        # 10. Recessed NE Corner Rubber Leveling Foot Pocket + All Real Fastener Bores
        *th.cyl_z_cmds("Q1_FootPocket", 224.0, 224.0, 26.0, z_fl - 0.5, z_fl + 3.0, op="cut", target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_FootM4", 224.0, 224.0, c.M4_CLEAR, z_fl - 0.5, z_tp + 1.0, op="cut", target="Q1_Frame_Base"),
        # High-cycle service door keeps brass M3x4 heat-set inserts; 1-time low-load SKR 3 EZ PCB uses direct-tapped M3 (Ø2.70, 10.2 mm = 3.40xD w/ M3x12!)
        *th.multi_hole_y_cmds("Q1_DoorKnobInserts", c.FRAME_OUT - 4.0, c.FRAME_OUT + 1.0, [(c.BAY_X0 - 5.5, bay_cz), (c.BAY_X1 + 5.5, bay_cz)], c.M3_INSERT, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_MCU_TapM3", 219.5, 231.0, mcu_m3, c.M3_TAP_PLASTIC, target="Q1_Frame_Base"),
        *th.cyl_z_cmds("Q1_BedPed_M5", 8.0, 141.0, c.M5_INSERT, -38.0, -28.0, op="cut", target="Q1_Frame_Base"),
        *th.multi_hole_z_cmds("Q1_DeckTab_M4", [(132.0, 153.0), (153.0, 132.0)], c.M4_INSERT, z_fl - 1.0, z_tp + 1.0, target="Q1_Frame_Base"),
        *th.multi_hole_x_cmds("Q1_BaseSeamN_M5", -1.0, 14.0, [(255.5, -60.0), (255.5, -20.0), (255.5, 22.0)], c.M5_CLEAR, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_BaseSeamE_M5", -1.0, 14.0, [(255.5, -60.0), (255.5, -20.0), (255.5, 22.0)], c.M5_CLEAR, target="Q1_Frame_Base"),
        # Rev 7.4 Low-Chamber Bed AI Camera direct-tapped M3 into solid East Base Wall (Ø2.70 pilot X=245..257 -> 10.4 mm = 3.47xD w/ M3x16, +3 mm to M4 dock!)
        *th.multi_hole_x_cmds("Q1_Base_BedCamM3", c.ZPOST_IN - 0.5, c.ZPOST_IN + 12.0, [(96.0, 28.0), (160.0, 28.0)], c.M3_TAP_PLASTIC, target="Q1_Frame_Base"),
        # Rev 7.3 Dual-Mode Quick-Detach Spool Dock M4x6 heat-set inserts on BOTH East & North upper solid bands (Z=+30 & +50, C4-symmetric!)
        # (East wall X=260..266 -> +10 mm solid wall to inner BedCam inserts; North wall Y=260..266 -> strictly ABOVE Elec Bay Z<=+6!)
        *th.multi_hole_x_cmds("Q1_Base_SpoolDockE_M4", c.FRAME_OUT - 6.0, c.FRAME_OUT + 0.5, [(108.0, 30.0), (158.0, 30.0), (158.0, 50.0), (108.0, 50.0)], c.M4_INSERT, target="Q1_Frame_Base"),
        *th.multi_hole_y_cmds("Q1_Base_SpoolDockN_M4", c.FRAME_OUT - 6.0, c.FRAME_OUT + 0.5, [(108.0, 30.0), (158.0, 30.0), (158.0, 50.0), (108.0, 50.0)], c.M4_INSERT, target="Q1_Frame_Base"),

        # 11. REV 7.5 INTEGRAL CABLE MANAGEMENT: Base Floor Zip-Tie Bridges (4x) + Open NE Corner Raceway + Bay Tunnel!
        #     Captures H-QUAD-PWR (Ø10.5), H-QUAD-CAN (Ø5.5), & Motor_Z_N/E cables cleanly with zero loose adhesive clips!
        *th.poly_z_cmds("Base_ZipTrunk0", [(106.0, 174.0), (122.0, 174.0), (122.0, 182.0), (106.0, 182.0)], z_tp - 0.1, z_tp + 5.5, radii=1.8, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Base_ZipTrunk0_Slot", 111.7, 116.3, 173.0, 183.0, z_tp, z_tp + 3.4, op="cut", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Base_ZipTrunk1", [(144.0, 194.0), (160.0, 194.0), (160.0, 202.0), (144.0, 202.0)], z_tp - 0.1, z_tp + 5.5, radii=1.8, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Base_ZipTrunk1_Slot", 149.7, 154.3, 193.0, 203.0, z_tp, z_tp + 3.4, op="cut", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Base_ZipMotZN", [(78.0, 224.0), (86.0, 224.0), (86.0, 240.0), (78.0, 240.0)], z_tp - 0.1, z_tp + 5.5, radii=1.8, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Base_ZipMotZN_Slot", 77.0, 87.0, 229.7, 234.3, z_tp, z_tp + 3.4, op="cut", target="Q1_Frame_Base"),
        *th.poly_z_cmds("Base_ZipMotZE", [(224.0, 96.0), (240.0, 96.0), (240.0, 104.0), (224.0, 104.0)], z_tp - 0.1, z_tp + 5.5, radii=1.8, op="join", target="Q1_Frame_Base"),
        *th.box_cmds("Base_ZipMotZE_Slot", 229.7, 234.3, 95.0, 105.0, z_tp, z_tp + 3.4, op="cut", target="Q1_Frame_Base"),
        # Recessed outer NE 45° corner cable channel (`X+Y >= 517.0`, Z=-90..+71 -> aligns 1:1 with Tower NE raceway, >=10 mm clear of TieWin_NE!)
        *th.poly_z_cmds(
            "Base_NECornerChase",
            [(250.5, 266.5), (266.5, 250.5), (268.0, 268.0)],
            -90.0, z_top + 1.0, radii=[2.5, 2.5, 0.0], op="cut", target="Q1_Frame_Base",
        ),
        # Internal concealed 45° self-supporting gable tunnel from NE Corner Chase into SKR Bay (`X=194..262.5, Y=249.5..262.0, Z=-88..-66.75`)!
        # Preserves BOTH exterior walls (`4.0 mm` solid North wall Y=262.0..266 & `3.5 mm` solid East corner pier X=262.5..266) AND `0.0 mm²` flat ceiling!
        *th.poly_x_cmds(
            "Base_CornerToBay",
            [(249.5, -88.0), (262.0, -88.0), (262.0, -73.0), (255.75, -66.75), (249.5, -73.0)],
            194.0, 262.5, radii=[1.5, 1.5, 0.0, 1.0, 0.0], op="cut", target="Q1_Frame_Base",
        ),
        # Rev 7.6 R3 Inner Pass-Through Mousehole (`12x12 mm` arched) exiting Base_CornerToBay straight inward to Central Spine HAT for H-DC24-CPAP (Ø5.0 mm)!
        *th.poly_y_cmds(
            "Base_CPAP_InPort",
            [(218.0, -88.0), (230.0, -88.0), (230.0, -76.0), (218.0, -76.0)],
            c.ZPOST_IN - 2.0, 252.0, radii=[1.5, 1.5, 3.0, 3.0], op="cut", target="Q1_Frame_Base",
        ),
        # Concealed floor-level under-PCB harness entry channel into SKR bay (X=90..172, Z=-108..-101.0 -> full 10 mm clearance below PCB Z=-98!)
        *th.poly_y_cmds("Base_BayFloorWireNotch", [(90.0, z_tp), (172.0, z_tp), (172.0, -101.0), (90.0, -101.0)], c.ZPOST_IN - 2.0, 256.0, radii=[0.0, 0.0, 2.5, 2.5], op="cut", target="Q1_Frame_Base"),
        # 2x Rev 7.6 Smooth Curved Jam-Free Circular Crescent Zip-Tie Bridges inside Base NE Corner Chase at Z=-45 & Z=+22 mm!
        *[cmd for idx, zz in enumerate([-45.0, 22.0]) for cmd in _curved_chase_zip_cmds(f"Base_ChaseZipCurve_{idx}", zz, "Q1_Frame_Base")],
        sc.chamfer_edges([[120.0, c.FRAME_OUT, z_fl]], 0.5, body="Q1_Frame_Base", tangent_chain=True, name="Base_BedCh"),
        sc.fillet_edges([[120.0, c.FRAME_OUT, z_top], [120.0, c.ZPOST_IN, z_top]], 1.0, body="Q1_Frame_Base", tangent_chain=True, name="Base_TopRimFil"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_frame_tower_v5() -> Path:
    """01_frame_tower_q1.sc — Rev 6.0 Monolithic H2D ASA Corner Tower w/ Continuous Vertical Onshape-`Lighten`
    Warren-Truss Columns, Smooth Filleted Knee Haunches, Rounded Seam Windows & Arducam East-Beam Inserts!
    """
    out = c.PARTS_DIR / "01_frame_tower_q1.sc"
    zt = c.TOWER_Z_TOP   # 385.0
    zb = c.TOWER_Z_BOT   # +70.0

    # Match 45° NE corner chamfer flush with tower_col_xy (228,256 -> 256,228) -> eliminates grazing step crease at (236, 248)!
    top_l_xy = [
        (0.0, c.ZPOST_IN), (228.0, c.ZPOST_IN), (228.0, 256.0), (256.0, 228.0), (c.ZPOST_IN, 228.0), (c.ZPOST_IN, 0.0),
        (c.FRAME_OUT, 0.0), (c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT),
    ]
    tower_col_xy = [
        (c.FRAME_OUT, c.FRAME_OUT), (228.0, c.FRAME_OUT), (228.0, 256.0), (256.0, 228.0), (c.FRAME_OUT, 228.0),
    ]
    # Rev 7.5 Direct-Tapped Every-Other-Hole MGN12H-300 Z-Rails (7 bolts/rail @ 87.5,137.5,187.5,237.5,287.5,337.5,362.5)
    # Tower Seam M5 bolts placed DEAD-CENTER between the 50 mm rail pitch (`112.5, 162.5, 212.5, 312.5` -> >= 18 mm clear of ALL MGN12 bores!)
    z_mgn12_pts = [zb + 17.5 + 25.0 * i for i in (0, 2, 4, 6, 8, 10, 11)]
    mgn12_n_xz = [(14.0, z) for z in z_mgn12_pts]
    mgn12_e_yz = [(14.0, z) for z in z_mgn12_pts]
    seam_zs = [112.5, 162.5, 212.5, 312.5]
    tower_tie_m5 = [(24.0, 255.5), (255.5, 24.0), (242.0, 260.0)]
    ext_m3 = [(84.0, 255.5), (92.0, 255.5), (175.0, 255.5), (185.0, 255.5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Frame_Tower_ASA_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Q1_Corner_Tower", top_l_xy, zt - 22.0, zt, radii=[0.0, 2.0, 0.0, 0.0, 2.0, 0.0, 0.0, 5.0, 0.0], color=c.COL_ASA_DARK),
        *th.poly_z_cmds("Q1_NE_Column", tower_col_xy, zb, zt - 21.5, radii=[5.0, 0.0, 0.0, 0.0, 0.0], op="join", target="Q1_Corner_Tower"),
        # Smoothly filleted knee gussets extended flush to u=230.0, bottom Z=zt-41 (344.0 -> +2.3 mm clear ABOVE MGN12H_NE @ Z=200!)
        *th.poly_y_cmds("Q1_KneeGusset_N", [(179.0, zt - 21.5), (230.0, zt - 21.5), (230.0, zt - 41.0), (221.0, zt - 41.0), (179.0, zt - 22.0)], c.ZPOST_IN, c.FRAME_OUT, radii=[0.0, 0.0, 0.0, 4.0, 0.0], op="join", target="Q1_Corner_Tower"),
        *th.poly_x_cmds("Q1_KneeGusset_E", [(179.0, zt - 21.5), (230.0, zt - 21.5), (230.0, zt - 41.0), (221.0, zt - 41.0), (179.0, zt - 22.0)], c.ZPOST_IN, c.FRAME_OUT, radii=[0.0, 0.0, 0.0, 4.0, 0.0], op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Q1_PostHalf_N", 0.0, 32.0, c.ZPOST_IN, c.FRAME_OUT, zb, zt - 21.5, op="join", target="Q1_Corner_Tower"),
        *th.poly_y_cmds("Q1_PostKnee_N", [(31.0, zt - 21.5), (62.5, zt - 21.5), (62.5, zt - 22.0), (32.0, zt - 52.5), (31.0, zt - 52.5)], c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Q1_PostHalf_E", c.ZPOST_IN, c.FRAME_OUT, 0.0, 32.0, zb, zt - 21.5, op="join", target="Q1_Corner_Tower"),
        *th.poly_x_cmds("Q1_PostKnee_E", [(31.0, zt - 21.5), (62.5, zt - 21.5), (62.5, zt - 22.0), (32.0, zt - 52.5), (31.0, zt - 52.5)], c.ZPOST_IN, c.FRAME_OUT, radii=0.0, op="join", target="Q1_Corner_Tower"),
        # The knees run out into the beam and posts. Rev 7.6 ended them in 4.5 mm steps, right where the bending is highest.
        sc.fillet_edges([[62.5, 255.0, zt - 22.0], [32.0, 255.0, zt - 52.5], [255.0, 62.5, zt - 22.0], [255.0, 32.0, zt - 52.5]], 8.0, body="Q1_Corner_Tower", tangent_chain=False, corner="rolling", name="Tower_PostKneeFil"),
        sc.fillet_edges([[179.0, 255.0, zt - 22.0], [255.0, 179.0, zt - 22.0]], 20.0, body="Q1_Corner_Tower", tangent_chain=False, corner="rolling", name="Tower_GussetRunFil"),
        *th.cyl_x_cmds("Q1_TowerKey_Male", -3.8, 0.5, 255.5, zb + 160.0, 8.0, op="join", target="Q1_Corner_Tower"),
        sc.chamfer_edges([[-3.8, 255.5, zb + 164.0]], 0.8, body="Q1_Corner_Tower", tangent_chain=True, name="Tower_KeyNoseCh"),
        *th.cyl_y_cmds("Q1_TowerKey_Fem", 255.5, zb + 160.0, -0.5, 4.2, 8.30, op="cut", target="Q1_Corner_Tower"),

        # Rev 7.3 STIFFENED AEROSPACE PILL-SLOT COLUMN LIGHTENING (Replaces needle-thin 2.0 mm Warren slivers!)
        # 4x bold vertical rounded pill slots (`u = 234.0..247.0` -> 6.0 mm solid inner rail & +5.6 mm clear above Z=86 PC insert!)
        *[cmd for idx, (z0_s, z1_s) in enumerate([(94.0, 140.0), (152.0, 204.0), (216.0, 268.0), (280.0, 332.0)]) for cmd in [
            *th.poly_y_cmds(f"Tow_SlotN_{idx}", [(234.0, z0_s), (247.0, z0_s), (247.0, z1_s), (234.0, z1_s)], c.FRAME_OUT - 4.5, c.FRAME_OUT + 0.5, radii=6.0, op="cut", target="Q1_Corner_Tower"),
            sc.fillet_edges([[240.5, c.FRAME_OUT - 4.5, z0_s]], 1.2, body="Q1_Corner_Tower", tangent_chain=True, corner="rolling", name=f"Tow_SlotN_{idx}_FlFil"),
            sc.chamfer_edges([[240.5, c.FRAME_OUT, z0_s]], 0.50, body="Q1_Corner_Tower", tangent_chain=True, name=f"Tow_SlotN_{idx}_RimCh"),
            *th.poly_x_cmds(f"Tow_SlotE_{idx}", [(234.0, z0_s), (247.0, z0_s), (247.0, z1_s), (234.0, z1_s)], c.FRAME_OUT - 4.5, c.FRAME_OUT + 0.5, radii=6.0, op="cut", target="Q1_Corner_Tower"),
            sc.fillet_edges([[c.FRAME_OUT - 4.5, 240.5, z0_s]], 1.2, body="Q1_Corner_Tower", tangent_chain=True, corner="rolling", name=f"Tow_SlotE_{idx}_FlFil"),
            sc.chamfer_edges([[c.FRAME_OUT, 240.5, z0_s]], 0.50, body="Q1_Corner_Tower", tangent_chain=True, name=f"Tow_SlotE_{idx}_RimCh"),
        ]],

        # Rev 7.5 Open-Access NE Corner Vertical Cable Raceway (`X+Y >= 517.0`, stops at zt-8.0=377.0 -> rock-solid 8.0 mm top cap supporting Crown Arch!)
        *th.poly_z_cmds(
            "Q1_Tower_CornerChase",
            [(250.5, 266.5), (266.5, 250.5), (268.0, 268.0)],
            zb - 1.0, zt - 8.0, radii=[2.5, 2.5, 0.0], op="cut", target="Q1_Corner_Tower",
        ),
        # 4x Rev 7.6 Smooth Curved Jam-Free Circular Crescent Zip-Tie Bridges inside NE Corner Raceway (Z=146, 210, 274, 342 mm)!
        # Both mouths open strictly inside open corner notch (+5.3 mm clear of PC panels <= 248.0) -> ZERO jamming & 100% accessible w/ panels installed!
        *[cmd for idx, zz in enumerate([146.0, 210.0, 274.0, 342.0]) for cmd in _curved_chase_zip_cmds(f"Tow_ChaseZipCurve_{idx}", zz, "Q1_Corner_Tower")],
        # Stationary mid-height Z-Flex anchor boss on -X flank of NE column (`X=216..230, Y=250..262, Z=195`, +11 mm clear of MGN12_Rail (3) & +18 mm clear of L-gantry!)
        *th.poly_z_cmds("Tow_ZFlexAnchor", [(216.0, 250.0), (230.0, 250.0), (230.0, 262.0), (216.0, 262.0)], 188.0, 202.0, radii=[2.0, 0.0, 0.0, 2.0], op="join", target="Q1_Corner_Tower"),
        *th.box_cmds("Tow_ZFlexAnchor_Slot", 219.5, 224.0, 253.5, 258.5, 187.0, 203.0, op="cut", target="Q1_Corner_Tower"),
        # Wide Plug-Pass Top Umbilical Grommet (`14.5 x 11.5 mm` rounded slot @ X=72, Z=374 -> passes premade LCSC 6P Micro-Fit 3.0 plug with ZERO de-pinning!)
        *th.poly_y_cmds(
            "Q1_WireGrommet_TH",
            [(64.75, zt - 16.75), (79.25, zt - 16.75), (79.25, zt - 5.25), (64.75, zt - 5.25)],
            c.ZPOST_IN - 1.0, c.FRAME_OUT + 1.0, radii=4.0, op="cut", target="Q1_Corner_Tower",
        ),
        # Rev 7.5 Direct-Tapped M3x0.5 into PET-CF for ALL 3 MGN12 Z-Rails (Ø2.80 hand-tapped pilot, 12.5 mm bore -> 10.5 mm = 3.50xD w/ M3x14 SHCS + 2.0 mm swarf pocket!)
        *th.multi_hole_y_cmds("Q1_PostN_MGN12_TapM3", c.ZPOST_IN - 0.5, c.ZPOST_IN + 12.5, mgn12_n_xz, c.M3_TAP_PLASTIC, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_PostE_MGN12_TapM3", c.ZPOST_IN - 0.5, c.ZPOST_IN + 12.5, mgn12_e_yz, c.M3_TAP_PLASTIC, target="Q1_Corner_Tower"),
        sc.cmd("construct.plane.three_points",
               a={"point": [c.CORNER_RAIL_BASE_XY, c.CORNER_RAIL_BASE_XY, 0.0]},
               b={"point": [c.CORNER_RAIL_BASE_XY - 10.0 / math.sqrt(2.0), c.CORNER_RAIL_BASE_XY + 10.0 / math.sqrt(2.0), 0.0]},
               c={"point": [c.CORNER_RAIL_BASE_XY, c.CORNER_RAIL_BASE_XY, 10.0]},
               name="Q1_PostNE_Pl"),
        sc.cmd("sketch.create", plane="Q1_PostNE_Pl", name="Q1_PostNE_MGN12_Sk"),
        *[sc.dim_circle([0.0, z], c.M3_TAP_PLASTIC) for z in z_mgn12_pts],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="12.5000 mm", direction="positive", operation="cut", targets=["Q1_Corner_Tower"], name="Q1_PostNE_MGN12_TapM3"),
        *flex_driver_bore_cmds(),
        *th.multi_hole_z_cmds("Q1_TowerBase_M5Ins", tower_tie_m5, c.M5_INSERT, zb - 0.5, zb + 11.0, target="Q1_Corner_Tower"),
        *th.multi_hole_y_cmds("Q1_TopTieN_M5", c.FRAME_OUT - 9.0, c.FRAME_OUT + 0.5, [(10.0, zt - 11.0), (28.0, zt - 11.0), (128.0, zt - 11.0), (220.0, zt - 11.0)], c.M5_INSERT, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_TopTieE_M5", c.FRAME_OUT - 9.0, c.FRAME_OUT + 0.5, [(10.0, zt - 11.0), (28.0, zt - 11.0), (128.0, zt - 11.0), (220.0, zt - 11.0)], c.M5_INSERT, target="Q1_Corner_Tower"),
        *th.multi_hole_x_cmds("Q1_PostSeamN_M5", -0.5, 18.9, [(258.5, z) for z in seam_zs], c.M5_CLEAR, target="Q1_Corner_Tower"),
        *th.multi_hole_y_cmds("Q1_PostSeamE_M5", -0.5, 18.9, [(258.5, z) for z in seam_zs], c.M5_CLEAR, target="Q1_Corner_Tower"),
        # Clean rounded-rectangle side hex-driver access windows (X/Y >= 18.4 -> >= 2.05 mm wall on all 8 MGN12 inserts! MAJ-02!)
        *[cmd for idx, sz in enumerate(seam_zs) for cmd in th.poly_y_cmds(
            f"Q1_PostSeamN_Win{idx}",
            [(18.4, sz - 8.5), (33.0, sz - 8.5), (33.0, sz + 8.5), (18.4, sz + 8.5)],
            c.ZPOST_IN - 1.0, 263.5, radii=3.0, op="cut", target="Q1_Corner_Tower",
        )],
        *[cmd for idx, sz in enumerate(seam_zs) for cmd in th.poly_x_cmds(
            f"Q1_PostSeamE_Win{idx}",
            [(18.4, sz - 8.5), (33.0, sz - 8.5), (33.0, sz + 8.5), (18.4, sz + 8.5)],
            c.ZPOST_IN - 1.0, 263.5, radii=3.0, op="cut", target="Q1_Corner_Tower",
        )],
        # Direct-tapped M3 into solid 22 mm top beam (Ø2.70 pilot, 12.5 mm bore -> 9.45-10.0 mm = 3.15-3.32xD w/ M3x16 SHCS; 1-time assembly, -24 inserts!)
        *th.multi_hole_z_cmds("Q1_ExtMount_M3", ext_m3, c.M3_TAP_PLASTIC, zt - 12.5, zt + 0.5, target="Q1_Corner_Tower"),
        *th.multi_hole_z_cmds("Q1_CPAPMani_M3", [(12.0, 255.5), (40.0, 255.5), (255.5, 12.0), (255.5, 40.0)], c.M3_TAP_PLASTIC, zt - 12.5, zt + 0.5, target="Q1_Corner_Tower"),
        # Rev 7.6 Quick-Detach Magnetic Roof Hat Rim Interface (DEAD-FLAT Z=385.00 for inverted H2D ASA printing!):
        # - 2x Press-In Ø10x3 N52 Magnet Pockets per tower (8 total around perimeter): (236.0, 257.5) & (58.0, 255.5) (+2.1 mm ABOVE grommet roof 379.75!)
        #   with 0.45 mm lead-in chamfer + Ø2.5 mm rear air-vent/glue-relief pocket (1.5 mm deeper so adhesive never traps air!).
        # - 2x Hardened Ø6x14 Steel Shear Dowel Funnel Sockets per tower (8 total around perimeter): (257.5, 236.0) & (255.5, 58.0)
        #   with 1.6 mm 45° self-centering conical entry funnel -> carries 100% horizontal XY shear w/ ZERO magnetic slip!
        *th.multi_hole_z_cmds("Q1_CrownMag_Pocket", [(236.0, 257.5), (58.0, 255.5)], c.MAG10_POCKET_DIA, zt - c.MAG10_DEPTH, zt + 0.5, target="Q1_Corner_Tower"),
        *th.multi_hole_z_cmds("Q1_CrownMag_Vent",   [(236.0, 257.5), (58.0, 255.5)], 2.5, zt - c.MAG10_DEPTH - 1.5, zt - c.MAG10_DEPTH + 0.5, target="Q1_Corner_Tower"),
        *[cmd for idx, (mx_p, my_p) in enumerate([(236.0, 257.5), (58.0, 255.5)]) for cmd in th.circle_loft_z_cmds(
            f"Q1_CrownMag_Ch_{idx}", [(zt - 0.45, mx_p, my_p, c.MAG10_POCKET_DIA), (zt + 0.10, mx_p, my_p, c.MAG10_POCKET_DIA + 1.10)], op="cut", target="Q1_Corner_Tower",
        )],
        *th.multi_hole_z_cmds("Q1_CrownDowel_Sock", [(257.5, 236.0), (255.5, 58.0)], c.DOWEL6_SLIP_DIA, zt - 8.5, zt + 0.5, target="Q1_Corner_Tower"),
        *[cmd for idx, (dx_p, dy_p) in enumerate([(257.5, 236.0), (255.5, 58.0)]) for cmd in th.circle_loft_z_cmds(
            f"Q1_CrownDowel_Funnel_{idx}", [(zt - 1.60, dx_p, dy_p, c.DOWEL6_SLIP_DIA), (zt + 0.10, dx_p, dy_p, c.DOWEL6_SLIP_DIA + 3.40)], op="cut", target="Q1_Corner_Tower",
        )],
        # Rev 7.5 Clear 4.5 mm PC Side Shear Panels — Direct-tapped M3 into 21 mm PET-CF posts (inner bottom shifted Z=86->102 -> 14.6 mm clear of MGN12 i=0 @ Z=87.5!)
        *th.multi_hole_y_cmds(
            "Q1_SidePanelN_M3", c.FRAME_OUT - 12.0, c.FRAME_OUT + 0.5,
            [(12.0, 102.0), (12.0, 152.0), (12.0, 304.0), (12.0, 354.0),
             (238.0, 86.0), (238.0, 146.0), (238.0, 274.0), (238.0, 354.0)],
            c.M3_TAP_PLASTIC, target="Q1_Corner_Tower",
        ),
        *th.multi_hole_x_cmds(
            "Q1_SidePanelE_M3", c.FRAME_OUT - 12.0, c.FRAME_OUT + 0.5,
            [(12.0, 102.0), (12.0, 152.0), (12.0, 304.0), (12.0, 354.0),
             (238.0, 86.0), (238.0, 146.0), (238.0, 274.0), (238.0, 354.0)],
            c.M3_TAP_PLASTIC, target="Q1_Corner_Tower",
        ),
        sc.chamfer_edges([[120.0, c.FRAME_OUT, zt], [120.0, c.ZPOST_IN, zt]], 0.5, body="Q1_Corner_Tower", tangent_chain=True, name="Tower_TopBedCh"),
        sc.fillet_edges([[120.0, c.FRAME_OUT, zt - 22.0], [120.0, c.ZPOST_IN, zt - 22.0]], 1.0, body="Q1_Corner_Tower", tangent_chain=True, name="Tower_BeamBotFil"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_elec_door_bezel_v5() -> Path:
    """01_elec_door_bezel.sc — Rev 7.5 Sculpted Orange Service Door for `130×110 mm` BTT SKR 3 EZ Bay + 4010 Fan!
    Aligned 1:1 with outward-facing SKR 3 EZ V1.0 orientation:
      - `Fan4010` centered at `fan_x = 155.0 mm` (`X=135..175`) -> 100% coverage directly over BOTH hot 48V EZ5160 Pro heatsinks (`138..174`)!
      - `Q1_ElecDoor_USBSlt` at `X=179..196, Z=-71..-24` -> aligned dead-on with real USB Type-B (`172..189, Z=-39..-27`) & MicroSD (`Z=-69..-54`)!
    """
    out = c.PARTS_DIR / "01_elec_door_bezel.sc"
    fan_x = 0.5 * (c.BAY_X0 + c.BAY_X1) + 22.0  # 155.0 mm -> aimed 100% over BOTH 48V EZ5160 Pro heatsinks (138..174)!
    fan_z = 0.5 * (c.BAY_Z0 + c.BAY_Z1)         # -49.0 mm
    fan_m3 = [(fan_x - 16.0, fan_z - 16.0), (fan_x + 16.0, fan_z - 16.0), (fan_x + 16.0, fan_z + 16.0), (fan_x - 16.0, fan_z + 16.0)]
    knob_pts = [(c.BAY_X0 - 5.5, fan_z), (c.BAY_X1 + 5.5, fan_z)]
    y0, y1 = c.FRAME_OUT + 0.15, c.FRAME_OUT + 3.4

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_ElecDoor_V6", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds(
            "Q1_ElecDoor_Bezel",
            [(c.BAY_X0 - 11.0, c.BAY_Z0 - 3.5), (c.BAY_X1 + 11.0, c.BAY_Z0 - 3.5),
             (c.BAY_X1 + 11.0, c.BAY_Z1 + 3.5), (c.BAY_X0 - 11.0, c.BAY_Z1 + 3.5)],
            y0, y1, radii=4.0, color=c.COL_ORANGE,
        ),
        *th.multi_hole_y_cmds("Q1_ElecDoor_FanM3", y0 - 1.0, y1 + 1.0, fan_m3, c.M3_CLEAR, target="Q1_ElecDoor_Bezel"),
        *th.multi_hole_y_cmds("Q1_ElecDoor_KnobBores", y0 - 1.0, y1 + 1.0, knob_pts, c.M3_CLEAR, target="Q1_ElecDoor_Bezel"),
        # Real USB Type-B & microSD service slot aligned dead-on with SKR 3 EZ V1.0 East edge (X=179..196, Z=-71..-24; 4 mm rib to fan, 7.5 mm to thumbscrew!)
        *th.poly_y_cmds(
            "Q1_ElecDoor_USBSlt",
            [(179.0, -71.0), (196.0, -71.0), (196.0, -24.0), (179.0, -24.0)],
            y0 - 1.0, y1 + 1.0, radii=3.0, op="cut", target="Q1_ElecDoor_Bezel",
        ),
        sc.chamfer_edges([[187.5, y1, -24.0]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_USBChF"),
    ]
    for idx, (dz, half_w) in enumerate([(-13.5, 9.0), (-6.8, 15.0), (0.0, 16.5), (6.8, 15.0), (13.5, 9.0)]):
        z_lo, z_hi = fan_z + dz - 2.1, fan_z + dz + 2.1
        cmds.extend(th.poly_y_cmds(
            f"Q1_ElecDoor_Slot{idx}",
            [(fan_x - half_w, z_lo), (fan_x + half_w, z_lo), (fan_x + half_w, z_hi), (fan_x - half_w, z_hi)],
            y0 - 1.0, y1 + 1.0, radii=2.08, op="cut", target="Q1_ElecDoor_Bezel",
        ))
        cmds.append(sc.chamfer_edges([[fan_x, y1, z_hi]], 0.35, body="Q1_ElecDoor_Bezel", tangent_chain=True, name=f"Door_Slot{idx}ChF"))
    cmds.append(sc.chamfer_edges([[fan_x, y0, c.BAY_Z1 + 3.5]], 0.50, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_BedCh"))
    cmds.append(sc.fillet_edges([[fan_x, y1, c.BAY_Z1 + 3.5]], 0.80, body="Q1_ElecDoor_Bezel", tangent_chain=True, name="Door_FrontFil"))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_z_thrust_cap_v5() -> Path:
    """01_z_thrust_cap.sc — Rev 6.0 Blade-Edge-Free Flat-Printable PA-CF 608ZZ Retainer Cap & Grounded F8-16M Seat!
    Widened to `±20.5 × ±20.5 mm` (`R4.0` outer corners) so ALL 4 `Ø6.8` `Motor_Z` driver bores are 100% enclosed
    with `>= 1.6 mm` solid wall all around — ZERO grazing blade edges (fixes User Screenshot 2!).
    """
    out = c.PARTS_DIR / "01_z_thrust_cap.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_ZThrust_Cap_PACF_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Q1_ZThrust_Cap", [(-21.8, -21.8), (21.8, -21.8), (21.8, 21.8), (-21.8, 21.8)], 0.0, 4.0, radii=2.6, color=c.COL_PACF_LOWER),
        *th.cyl_z_cmds("Q1_ZCap_Thru", 0.0, 0.0, 10.6, -0.5, 4.5, op="cut", target="Q1_ZThrust_Cap"),
        *th.cyl_z_cmds("Q1_ZCap_F8Seat", 0.0, 0.0, 16.3, 3.0, 4.5, op="cut", target="Q1_ZThrust_Cap"),
        *th.multi_hole_z_cmds("Q1_ZCap_M3", [(-15.6, 0.0), (15.6, 0.0)], c.M3_CLEAR, -0.5, 4.5, target="Q1_ZThrust_Cap"),
        # 4x 100%-enclosed Ø6.8 Motor_Z driver pass-through bores (`±15.5, ±15.5`, >= 2.45 mm solid surround -> ZERO thin walls!)
        *th.multi_hole_z_cmds("Q1_ZCap_DrvClr", [(-15.5, -15.5), (15.5, -15.5), (15.5, 15.5), (-15.5, 15.5)], 6.8, -0.5, 4.5, target="Q1_ZThrust_Cap"),
        sc.chamfer_edges([[0.0, 21.8, 0.0], [0.0, 21.8, 4.0]], 0.45, body="Q1_ZThrust_Cap", tangent_chain=True, name="ZCap_Ch"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_bowden_extruder_mount_v5() -> Path:
    """01_bowden_extruder_mount.sc — Rev 6.0 Filleted North Top-Beam Mount for Bondtech BMG 3:1 Extruder."""
    out = c.PARTS_DIR / "01_bowden_extruder_mount.sc"
    zt = c.TOWER_Z_TOP
    base_m3 = [(84.0, 255.5), (92.0, 255.5), (175.0, 255.5), (185.0, 255.5)]
    my_c, mz_c = 244.0, zt + 30.0
    px0, px1 = 136.0, 142.0
    mot_m3 = [(my_c + sy * 15.5, mz_c + sz * 15.5) for sy in (-1, 1) for sz in (-1, 1)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Bowden_Extruder_Mount_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Q1_BowdenExtBody", [(78.0, 245.5), (191.0, 245.5), (191.0, 265.0), (78.0, 265.0)], zt, zt + 6.0, radii=3.0, color=c.COL_ORANGE),
        *th.poly_x_cmds("Q1_Bowden_Plate", [(223.0, zt), (265.0, zt), (265.0, zt + 52.0), (223.0, zt + 52.0)], px0, px1, radii=[0.0, 0.0, 4.0, 4.0], op="join", target="Q1_BowdenExtBody"),
        # Double-sided R2.0 mm interior-first vertical T-junction & base root fillets (Z=391..393.0 -> +0.9 mm clear of NEMA-17 & BMG!)
        sc.fillet_edges([[px0, 245.5, zt + 3.0], [px1, 245.5, zt + 3.0]], 2.00, body="Q1_BowdenExtBody", tangent_chain=False, corner="rolling", name="Bowden_VertRootFil"),
        sc.fillet_edges([[px0, 255.0, zt + 6.0], [px1, 255.0, zt + 6.0]], 2.00, body="Q1_BowdenExtBody", tangent_chain=True, corner="rolling", name="Bowden_MotorRootFil"),
        sc.chamfer_edges([[100.0, 245.5, zt]], 0.50, body="Q1_BowdenExtBody", tangent_chain=True, name="Bowden_BedCh"),
        sc.fillet_edges([[100.0, 245.5, zt + 6.0], [170.0, 245.5, zt + 6.0]], 1.00, body="Q1_BowdenExtBody", tangent_chain=True, name="Bowden_BaseTopFil"),
        *th.cyl_x_cmds("Q1_Bowden_Pilot", px0 - 1.0, px1 + 1.0, my_c, mz_c, 22.8, op="cut", target="Q1_BowdenExtBody"),
        *th.multi_hole_x_cmds("Q1_Bowden_MotM3", px0 - 1.0, px1 + 1.0, mot_m3, c.M3_CLEAR, target="Q1_BowdenExtBody"),
        *th.multi_hole_z_cmds("Q1_Bowden_BaseM3", base_m3, c.M3_CLEAR, zt - 0.5, zt + 7.0, target="Q1_BowdenExtBody"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_bed_cam_mount_v6() -> Path:
    """01_bed_cam_mount.sc — Rev 7.2 LOW-CHAMBER 28°-Yawed Monolithic Wedge Mount for `Arducam 1080p 120° USB UVC`!
    Bolts cleanly onto Q1's solid inner East Base Wall (`X = 244.95`, `Y = 88..168`, `Z = 7.5..48.5 mm`):
      - Strictly BELOW `Q1_LGantry_Box @ Z=0` (`Z_min = 51.8 mm` -> `+3.3 mm` clear!), Z-truss (`72.2 mm`), & all CPAP hoses!
      - 100% unobstructed Layer-1 bed visibility (`169/169 = 100%` raycasted vs `69%` bare / `~50%` w/ hoses on top beam!)
      - 0.0% overhang flat-bed zero-support monolithic print (`-Z` flat bottom w/ `0.50 mm` 45° chamfer + `R1.2` top fillet!)
      - Bottom-exit recessed JST-ZH4 USB channel drops cleanly straight into the Base Electronics Cavity below `Z = 18 mm`!
    """
    out = c.PARTS_DIR / "01_bed_cam_mount.sc"
    z0, z1 = 7.5, 48.5                 # 41.0 mm tall, centered at Z = 28.0 mm (+3.3 mm below LGantry Z_min = 51.8!)
    zc = 28.0
    yc = 128.0
    x_wall = c.ZPOST_IN - 0.05         # 244.95 mm (0.05 mm flush mating gap to East Base inner wall X = 245.0)
    x_ear = x_wall - 5.50              # 239.45 mm (5.5 mm solid M3 mounting ears)
    yaw = math.radians(28.0)           # Yawed 28° inward toward -Y -> aims dead-center across 256x256 bed!
    cy, sy = math.cos(yaw), math.sin(yaw)

    # Camera PCB mount plane (`orig=[228.5, 128.0, 28.0]`), offset +0.50 mm proud along opt_dir for cut sketches so ZERO coplanar zero-thickness skins form!
    orig = [228.5, yc, zc]
    opt_dir = [-cy, -sy, 0.0]
    cut_orig = [orig[i] + 0.50 * opt_dir[i] for i in range(3)]
    u_dir = [sy, -cy, 0.0]             # +X_loc along horizontal PCB width
    v_dir = [0.0, 0.0, 1.0]            # +Y_loc world +Z UP (upright 1080p image!)
    p_a = cut_orig
    p_b = [cut_orig[i] + 10.0 * u_dir[i] for i in range(3)]
    p_c = [cut_orig[i] + 10.0 * v_dir[i] for i in range(3)]

    # Exact front wedge endpoints at u = +/-22.0 mm (44.0 mm wide PCB cradle -> >= 2.2 mm radial wall around all 4 M2 bores!)
    p_south_front = (orig[0] + 22.0 * sy, orig[1] - 22.0 * cy)  # (238.83, 108.58)
    p_north_front = (orig[0] - 22.0 * sy, orig[1] + 22.0 * cy)  # (218.17, 147.42)
    wedge_xy = [
        (x_wall, 88.0),
        (x_wall, 168.0),
        (x_ear, 168.0),
        (x_ear, 153.5),
        p_north_front,
        p_south_front,
        (x_ear, 102.5),
        (x_ear, 88.0),
    ]
    pcb_m2 = [(-17.0, -17.0), (17.0, -17.0), (17.0, 17.0), (-17.0, 17.0)]  # Exact 34×34 mm Arducam M2 pattern!

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_BedCam_Mount_V72", parent="root", activate=True, grounded=True),
        # 1. Single zero-overhang monolithic 28°-yawed wedge + side M3 ears (`Z = 7.5..48.5 mm`)
        #    Sharp back corners on +X wall (radii=0.0 on first two vertices) -> ZERO buildplate overhang whether printed on +X OR -Z!
        *th.poly_z_cmds(
            "Q1_BedCam_Mount", wedge_xy, z0, z1,
            radii=[0.0, 0.0, 2.0, 3.0, 2.0, 2.0, 3.0, 2.0], color=c.COL_ORANGE,
        ),
        # 2. Angled camera cuts BEFORE edge chamfers: 0.50 mm proud plane -> ZERO coplanar skins / ZERO detached shells!
        sc.cmd("construct.plane.three_points", a={"point": p_a}, b={"point": p_b}, c={"point": p_c}, name="Cam_FacePl"),
        sc.cmd("sketch.create", plane="Cam_FacePl", name="Cam_M2Sk"),
        *[sc.dim_circle([u, v], c.M2_PILOT) for (u, v) in pcb_m2],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="6.0000 mm", direction="negative", operation="cut", targets=["Q1_BedCam_Mount"], name="Cam_M2Cut"),
        sc.cmd("sketch.create", plane="Cam_FacePl", name="Cam_WireSk"),
        *sc.rounded_polygon_cmds([(-8.5, -22.5), (8.5, -22.5), (8.5, -4.5), (-8.5, -4.5)], radii=2.2, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="7.3000 mm", direction="negative", operation="cut", targets=["Q1_BedCam_Mount"], name="Cam_WireCut"),
        # 3. 2x M3 horizontal mounting bores strictly outside camera cradle (`Y=96 & 160, Z=28` -> 100+ mm unobstructed -X hex driver!)
        *th.multi_hole_x_cmds("Q1_BedCam_WallM3", x_ear - 1.0, x_wall + 1.0, [(96.0, zc), (160.0, zc)], c.M3_CLEAR, target="Q1_BedCam_Mount"),
        # Crisp 0.50 mm 45° FDM buildplate chamfers on +Z, -Z, AND +X back perimeter (0 buildplate fillets in ANY orientation!)
        sc.chamfer_edges([[x_wall, 128.0, z1], [x_wall, 128.0, z0], [x_wall, 88.0, zc], [x_wall, 168.0, zc]], 0.50, body="Q1_BedCam_Mount", tangent_chain=True, name="BedCam_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_top_crown_arch_v73() -> Path:
    """01_top_crown_arch.sc — Rev 7.5 FEA-PROVEN (`78.51 Hz` 4-PC / `65.90 Hz` 3-PC!) Diagonal Pyramidal Vault Corner Truss Strut (Qty 4 identical, H2D-fit!).
    Replaces the Rev 7.4 up-then-horizontal portal knee with a continuous 14.5° diagonal aerospace vaulted truss:
      - Eliminates 65 mm vertical cantilever leg bending -> boosts production cutout frame f1 from `69.51 -> 78.51 Hz` (+27.6% stiffness!)
        and Open-Front Prototyping Mode from `57.35 -> 65.90 Hz` (+32.0% stiffness!).
      - Outer corner clipped flush inside `X, Y <= 265.7 mm < 266.0 mm` (zero 532 mm frame envelope overhang!).
      - Raised swept lower clearance arch clears `Motor_Y @ Z=200` (`Z=425.0 mm` @ `r=313.6`) by `>= +8.0 mm` thermal/overtravel margin!
      - Ø10.6 mm M5 counterbores accept DIN 125 steel washers; 11.5 mm deep M4 hub insert bores leave +3.35 mm flash clearance!
      - Printed upright (+Z) on Bambu H2D using dual-nozzle breakaway/soluble interface support (axial PET-CF Z-stress < 0.1 MPa, SF > 300x!).
    """
    out = c.PARTS_DIR / "01_top_crown_arch.sc"
    z0 = c.TOWER_Z_TOP + 0.05   # 385.05 mm (flush mating gap atop Q1_Corner_Tower Z=385.00!)
    z_hub0 = 478.00             # Raised pyramidal vault hub underside (+28 mm vs Rev 7.4!)
    z_hub1 = 496.00             # Raised pyramidal vault hub lap top (vertical M4 hub bolts!)
    s2 = 1.0 / math.sqrt(2.0)

    # Sculpted corner base foot pad (Z=385.05..416.0) w/ R10.0 outer corner & R5.5 beam-end radii!
    # The foot is a flare, seen along the diagonal: 53 mm wide on the tower, easing into the 28 mm arm by Z=452.
    # Until Rev 7.7 it was a flat-topped block, and the arm's sharp corners stood on its rim.
    flare_vz = [(-26.5, z0), (26.5, z0), (26.5, 402.0), (14.0, 444.0), (14.0, 454.0), (-14.0, 454.0), (-14.0, 444.0), (-26.5, 402.0)]
    flare_radii = [0.0, 0.0, 60.0, 60.0, 0.0, 0.0, 60.0, 60.0]
    trim_xy = [(c.FRAME_OUT, c.FRAME_OUT), (0.0, c.FRAME_OUT), (0.0, 0.0), (c.FRAME_OUT, 0.0)]
    riser_m5 = [(236.0, 257.5), (257.5, 236.0)]

    def _dpt(r_val: float, v_val: float) -> tuple[float, float]:
        return (r_val * s2 - v_val * s2, r_val * s2 + v_val * s2)

    hub_m4_pts = [_dpt(70.0, 0.0), _dpt(94.0, 0.0)]  # 2x M4 inserts clamping into vaulted 01_crown_center_hub.sc!

    # 45° Diagonal Vault Side Plane: origin at r = 358.0 mm (253.14, 253.14, 0), +x_dir inward (-s2, -s2, 0), +y_dir = +Z!
    # s = -3.80 keeps max(X, Y) = (358 + 3.80 + 14.0)/sqrt(2) = 265.73 mm <= 266.00 mm (ZERO frame overhang!)
    p_orig = [253.14, 253.14, 0.0]
    p_b = [253.14 - 10.0 * s2, 253.14 - 10.0 * s2, 0.0]
    p_c = [253.14, 253.14, 10.0]
    diag_prof = [
        (-24.0, z0),         # Runs past the corner. Crown_CornerTrim then cuts it flush with the frame's own R10 corner
        (22.0,  z0),         # Solid bolted corner base pad (r=336..361.8)
        (36.0,  435.5),      # Raised steep swept arch clearing Motor_Y @ Z=200 (Z=425 @ s=44.4) by >= +8.0 mm!
        (254.0, z_hub0),     # Straight diagonal lower chord rising smoothly to hub lap (r=104)
        (298.6, z_hub0),     # Horizontal hub lap underside (r=59.4..104)
        (298.6, z_hub1),     # Horizontal hub lap top (Z=496.0 for vertical M4 bolts!)
        (254.0, z_hub1),     # Smooth knuckle into unbroken diagonal top spine
        (-24.0, 458.5 - (z_hub1 - 458.5) * 20.2 / 257.8),  # Same spine slope, carried past the corner
    ]
    # The hub end is rounded R3 on top, so the hub can carry an R2 fillet under its flange without touching the arm.
    diag_radii = [0.0, 4.0, 14.0, 12.0, 2.0, 3.0, 12.0, 0.0]

    def _z_lo(s_v: float) -> float:
        return 435.5 + (z_hub0 - 435.5) * ((s_v - 36.0) / (254.0 - 36.0))
    def _z_hi(s_v: float) -> float:
        return 458.5 + (z_hub1 - 458.5) * ((s_v + 3.8) / (254.0 + 3.8))

    # Five short windows, 27.4 mm long with 7 mm posts between. Three 50 mm ones let the thin chords bend. Each window adds
    # solid walls, so the arm is stiffer with them than without, for 13 g less.
    win_spans = [(66.0 + 34.4 * i, 93.4 + 34.4 * i) for i in range(5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Top_Crown_Arch_V75", parent="root", activate=True, grounded=True),
        # 1. Flared corner foot (Z=385.05, easing into the arm by Z=452)
        sc.cmd("construct.plane.three_points", a={"point": [*_dpt(341.2, 0.0), 0.0]}, b={"point": [*_dpt(341.2, -10.0), 0.0]}, c={"point": [*_dpt(341.2, 0.0), 10.0]}, name="Crown_FlarePl"),
        sc.cmd("sketch.create", plane="Crown_FlarePl", name="Crown_FlareSk"),
        *sc.rounded_polygon_cmds(flare_vz, radii=flare_radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="42.0000 mm", direction="negative", operation="new", body_name="Crown_Arch_Arm", name="Crown_FlareExt"),
        sc.assign_appearance(color=c.COL_ASA_DARK, bodies=["Crown_Arch_Arm"]),
        # 2. Continuous 28 mm Wide Tapered Diagonal Pyramidal Vault Strut (symmetric ±14 mm on 45° plane!)
        sc.cmd("construct.plane.three_points", a={"point": p_orig}, b={"point": p_b}, c={"point": p_c}, name="Crown_DiagPl"),
        sc.cmd("sketch.create", plane="Crown_DiagPl", name="Crown_DiagVaultSk"),
        *sc.rounded_polygon_cmds(diag_prof, radii=diag_radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="28.0000 mm", direction="symmetric", operation="join", targets=["Crown_Arch_Arm"], name="Crown_DiagVaultExt"),
        # Trim foot and arm together to the frame's outer corner, so one R10 corner runs from the tower to the spine
        *th.poly_z_cmds("Crown_CornerTrim", trim_xy, z0 - 1.0, z_hub1 + 5.0, radii=[10.0, 0.0, 0.0, 0.0], op="intersect", target="Crown_Arch_Arm"),
        # 3. 3x Aerospace Tapered Side Truss Windows through the 28 mm Diagonal Web
        *[cmd for idx, (s0_w, s1_w) in enumerate(win_spans) for cmd in [
            sc.cmd("sketch.create", plane="Crown_DiagPl", name=f"Crown_WebWinSk_{idx}"),
            *sc.rounded_polygon_cmds([
                (s0_w, _z_lo(s0_w) + 5.5),
                (s1_w, _z_lo(s1_w) + 5.5),
                (s1_w, _z_hi(s1_w) - 5.5),
                (s0_w, _z_hi(s0_w) - 5.5),
            ], radii=2.6, constrain=True),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.extrude", distance="32.0000 mm", direction="symmetric", operation="cut", targets=["Crown_Arch_Arm"], name=f"Crown_WebWinCut_{idx}"),
            sc.chamfer_edges(
                [[_dpt(358.0 - 0.5 * (s0_w + s1_w), -14.0)[0], _dpt(358.0 - 0.5 * (s0_w + s1_w), -14.0)[1], _z_lo(0.5 * (s0_w + s1_w)) + 5.5],
                 [_dpt(358.0 - 0.5 * (s0_w + s1_w), +14.0)[0], _dpt(358.0 - 0.5 * (s0_w + s1_w), +14.0)[1], _z_lo(0.5 * (s0_w + s1_w)) + 5.5]],
                0.50, body="Crown_Arch_Arm", tangent_chain=True, name=f"Crown_WebWinCh_{idx}",
            ),
        ]],
        # Round the inside corner behind each flare (R2, all the foot has room for), then every outside edge of the flares (R2)
        sc.fillet_edges([[*_dpt(341.2, -14.0), 415.0], [*_dpt(341.2, 14.0), 415.0]], 2.00, body="Crown_Arch_Arm", tangent_chain=False, corner="rolling", name="Crown_FlareRootFil"),
        sc.fillet_edges([[c.FRAME_OUT, c.FRAME_OUT - 53.0 * s2, 395.0], [c.FRAME_OUT - 53.0 * s2, c.FRAME_OUT, 395.0]], 2.00, body="Crown_Arch_Arm", tangent_chain=True, corner="rolling", name="Crown_FlareEdgeFil"),
        # 4. Rev 7.6 Magnetic Quick-Detach Roof Hat Corner Foot (ZERO deep M5 knee bores -> even stiffer unbroken corner strut!):
        #    - Wing N (236.0, 257.5): Press-In Ø10x3 N52 Magnet Pocket (3.20 mm deep, 0.15 mm recessed face + 0.45 mm chamfer + Ø2.5 air vent)
        #    - Wing E (257.5, 236.0): Tight Press-In Ø6x14 Hardened Steel Shear Alignment Dowel Bore (7.2 mm deep + Ø2.5 air vent)
        *th.cyl_z_cmds("Crown_CornerMag_Pkt",  236.0, 257.5, c.MAG10_POCKET_DIA, z0 - 0.5, z0 + c.MAG10_DEPTH, op="cut", target="Crown_Arch_Arm"),
        *th.cyl_z_cmds("Crown_CornerMag_Vent", 236.0, 257.5, 2.5, z0 + c.MAG10_DEPTH - 0.5, z0 + c.MAG10_DEPTH + 1.8, op="cut", target="Crown_Arch_Arm"),
        *th.circle_loft_z_cmds("Crown_CornerMag_Ch", [(z0 - 0.10, 236.0, 257.5, c.MAG10_POCKET_DIA + 1.10), (z0 + 0.45, 236.0, 257.5, c.MAG10_POCKET_DIA)], op="cut", target="Crown_Arch_Arm"),
        *th.cyl_z_cmds("Crown_CornerDowel_Pr", 257.5, 236.0, c.DOWEL6_PRESS_DIA, z0 - 0.5, z0 + 7.2, op="cut", target="Crown_Arch_Arm"),
        *th.cyl_z_cmds("Crown_CornerDowel_Vt", 257.5, 236.0, 2.5, z0 + 6.7, z0 + 9.0, op="cut", target="Crown_Arch_Arm"),
        *th.circle_loft_z_cmds("Crown_CornerDowel_Ch", [(z0 - 0.10, 257.5, 236.0, c.DOWEL6_PRESS_DIA + 0.90), (z0 + 0.35, 257.5, 236.0, c.DOWEL6_PRESS_DIA)], op="cut", target="Crown_Arch_Arm"),
        # 5. 2x M4 Hub Lap-Joint Heat-Set Inserts @ r=70 & r=94 mm (11.5 mm deep blind bore -> +3.35 mm flash clearance below M4x14!)
        *th.multi_hole_z_cmds("Crown_HubM4_Ins", hub_m4_pts, c.M4_INSERT, z_hub1 - 11.5, z_hub1 + 0.5, target="Crown_Arch_Arm"),
        # 6. Generous R2.0 mm rolling diagonal spine & underside fillets + crisp 0.50 mm 45° chamfer on Z=385.05 foot!
        sc.fillet_edges(
            [[_dpt(210.0, -14.0)[0], _dpt(210.0, -14.0)[1], _z_lo(148.0)],
             [_dpt(210.0, +14.0)[0], _dpt(210.0, +14.0)[1], _z_lo(148.0)],
             [_dpt(210.0, -14.0)[0], _dpt(210.0, -14.0)[1], _z_hi(148.0)],
             [_dpt(210.0, +14.0)[0], _dpt(210.0, +14.0)[1], _z_hi(148.0)]],
            2.00, body="Crown_Arch_Arm", tangent_chain=True, corner="rolling", name="Crown_DiagEdgeFil",
        ),
        sc.chamfer_edges([[248.0, c.FRAME_OUT, z0]], 0.50, body="Crown_Arch_Arm", tangent_chain=True, name="Crown_FootBedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_top_crown_mid_arch_v73() -> Path:
    """01_top_crown_mid_arch.sc — Rev 7.5 FEA-PROVEN (`78.51 Hz` 4-PC / `65.90 Hz` 3-PC!) Triangulated A-Frame Diagonal Vault Mid-Post Arch (Qty 4 identical, H2D-fit!).
    Replaces the boxy 90° vertical portal frame with a TRUE triangulated A-frame + continuous 16° diagonal vault spar:
      - Flat horizontal M5 bolt pads at Z=433.0 (`X=±51.8..±67.5`, Ø10.6 mm DIN 125 washer CB, >= 4.2 mm wall, +0.96 mm clear of CPAP_Y_Body fillet) transition into beefy >= 13.5 mm thick sloped A-frame legs!
      - Straddles the `WS7040` CPAP Manifold (`X=±46, Z<=419.1`) with +2.0 mm side and +19.0 mm peak clearance!
      - Continuous 16° diagonal radial box spar sweeps straight from the A-frame apex up to the vaulted central hub (`Z=478..496`) with 2x aerospace rounded side truss windows!
      - Printed upright (+Z) on Bambu H2D using dual-nozzle breakaway/soluble interface support.
    """
    out = c.PARTS_DIR / "01_top_crown_mid_arch.sc"
    z0 = c.TOWER_Z_TOP + 0.05   # 385.05 mm
    z_hub0 = 478.00
    z_hub1 = 496.00
    y_in, y_out = c.ZPOST_IN, c.FRAME_OUT  # 245.0..266.0

    # Triangulated A-Frame Portal Silhouette in XZ (`Y = 245..266`):
    # Raised flat M5 washer landing pads at Z=433.0 (`X=±51.8..±67.5`, >= 4.2 mm wall around Ø10.6 CB @ ±58.0, +0.96 mm clear of CPAP_Y_Body fillet!)
    # guarantees upper A-frame leg thickness >= 13.5 mm EVERYWHERE!
    aframe_xz = [
        (-67.5, z0), (-48.0, z0), (-48.0, 422.0), (-14.0, 438.0), (+14.0, 438.0), (+48.0, 422.0), (+48.0, z0), (+67.5, z0),
        (+67.5, 433.0), (+51.8, 433.0), (+26.0, 466.0), (-26.0, 466.0), (-51.8, 433.0), (-67.5, 433.0),
    ]
    aframe_radii = [0.0, 0.0, 10.0, 8.0, 8.0, 10.0, 0.0, 0.0, 2.0, 2.0, 10.0, 10.0, 2.0, 2.0]

    # Continuous Tapered Diagonal Vault Radial Rib in YZ (`X = -14..+14`, Z=440.8 > 438+2.5 portal fillet -> ZERO tangent grazing!)
    mid_diag_yz = [
        (y_out - 0.5, 440.8),
        (y_in - 3.0,  440.8),
        (104.0,       z_hub0),
        (59.4,        z_hub0),
        (59.4,        z_hub1),
        (104.0,       z_hub1),
        (y_in - 3.0,  465.0),
        (y_out - 0.5, 465.0),
    ]
    mid_diag_radii = [0.0, 10.0, 12.0, 2.0, 3.0, 12.0, 10.0, 0.0]  # R3 at the hub end clears the hub's R2 flange fillet

    def _mz_lo(yv: float) -> float:
        return z_hub0 + (440.8 - z_hub0) * ((yv - 104.0) / ((y_in - 3.0) - 104.0))
    def _mz_hi(yv: float) -> float:
        return z_hub1 + (465.0 - z_hub1) * ((yv - 104.0) / ((y_in - 3.0) - 104.0))

    foot_m5 = [(-58.0, 255.5), (+58.0, 255.5)]
    hub_m4 = [(0.0, 70.0), (0.0, 94.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Top_Crown_MidArch_V75", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds("Crown_Mid_Arch", aframe_xz, y_in, y_out, radii=aframe_radii, color=c.COL_ASA_DARK),
        sc.fillet_edges(
            [[-48.0, y_in, 405.0], [-48.0, y_out, 405.0], [+48.0, y_in, 405.0], [+48.0, y_out, 405.0]],
            2.50, body="Crown_Mid_Arch", tangent_chain=True, corner="rolling", name="Crown_MidPortalFil",
        ),
        *th.poly_x_cmds("Crown_Mid_DiagSpar", mid_diag_yz, -14.0, 14.0, radii=mid_diag_radii, op="join", target="Crown_Mid_Arch"),
        *[cmd for idx, (y0_w, y1_w) in enumerate([(122.0, 166.0), (176.0, 220.0)]) for cmd in [
            *th.poly_x_cmds(
                f"Crown_MidWin_{idx}",
                [(y0_w, _mz_lo(y0_w) + 5.5), (y1_w, _mz_lo(y1_w) + 5.5),
                 (y1_w, _mz_hi(y1_w) - 5.5), (y0_w, _mz_hi(y0_w) - 5.5)],
                -16.0, 16.0, radii=2.5, op="cut", target="Crown_Mid_Arch",
            ),
            sc.chamfer_edges(
                [[-14.0, 0.5 * (y0_w + y1_w), _mz_lo(0.5 * (y0_w + y1_w)) + 5.5],
                 [+14.0, 0.5 * (y0_w + y1_w), _mz_lo(0.5 * (y0_w + y1_w)) + 5.5]],
                0.50, body="Crown_Mid_Arch", tangent_chain=True, name=f"Crown_MidWinCh_{idx}",
            ),
        ]],
        # 4. Rev 7.6 Magnetic Quick-Detach Roof Hat Mid-Arch Feet (ZERO deep M5 bores -> rock-solid A-frame legs!):
        #    - Right Foot (+58.0, 255.5 -> mates Q1 North beam): Press-In Ø10x3 N52 Magnet Pocket + chamfer + Ø2.5 air vent
        #    - Left Foot  (-58.0, 255.5 -> mates Q2 East beam):  Tight Press-In Ø6x14 Steel Shear Dowel Bore + chamfer + Ø2.5 air vent
        *th.cyl_z_cmds("Crown_MidMag_Pkt",   +58.0, 255.5, c.MAG10_POCKET_DIA, z0 - 0.5, z0 + c.MAG10_DEPTH, op="cut", target="Crown_Mid_Arch"),
        *th.cyl_z_cmds("Crown_MidMag_Vent",  +58.0, 255.5, 2.5, z0 + c.MAG10_DEPTH - 0.5, z0 + c.MAG10_DEPTH + 1.8, op="cut", target="Crown_Mid_Arch"),
        *th.circle_loft_z_cmds("Crown_MidMag_Ch", [(z0 - 0.10, +58.0, 255.5, c.MAG10_POCKET_DIA + 1.10), (z0 + 0.45, +58.0, 255.5, c.MAG10_POCKET_DIA)], op="cut", target="Crown_Mid_Arch"),
        *th.cyl_z_cmds("Crown_MidDowel_Pr",  -58.0, 255.5, c.DOWEL6_PRESS_DIA, z0 - 0.5, z0 + 7.2, op="cut", target="Crown_Mid_Arch"),
        *th.cyl_z_cmds("Crown_MidDowel_Vt",  -58.0, 255.5, 2.5, z0 + 6.7, z0 + 9.0, op="cut", target="Crown_Mid_Arch"),
        *th.circle_loft_z_cmds("Crown_MidDowel_Ch", [(z0 - 0.10, -58.0, 255.5, c.DOWEL6_PRESS_DIA + 0.90), (z0 + 0.35, -58.0, 255.5, c.DOWEL6_PRESS_DIA)], op="cut", target="Crown_Mid_Arch"),
        # 5. 2x Top-Loading M4 Heat-Set Inserts @ Y=70 & Y=94 mm (11.5 mm deep blind bore -> +3.35 mm flash clearance below M4x14!)
        *th.multi_hole_z_cmds("Crown_MidM4_Ins", hub_m4, c.M4_INSERT, z_hub1 - 11.5, z_hub1 + 0.5, target="Crown_Mid_Arch"),
        sc.fillet_edges(
            [[-14.0, 150.0, _mz_lo(150.0)], [+14.0, 150.0, _mz_lo(150.0)],
             [-14.0, 150.0, _mz_hi(150.0)], [+14.0, 150.0, _mz_hi(150.0)]],
            2.00, body="Crown_Mid_Arch", tangent_chain=True, corner="rolling", name="Crown_MidDiagFil",
        ),
        sc.chamfer_edges([[-58.0, y_out, z0], [58.0, y_out, z0]], 0.50, body="Crown_Mid_Arch", tangent_chain=True, name="Crown_MidBedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_crown_center_hub_v73() -> Path:
    """01_crown_center_hub.sc — Rev 7.5 Sculpted 8-Spoke Vaulted Pyramidal Spider Star Hub (Qty 1, Z=478..506 mm, H2D-fit 215x215x28 mm!).
    Locks ALL 4 Corner Diagonal Struts (`45°/135°/225°/315°`) AND ALL 4 Triangulated A-Frame Mid-Arches (`0°/90°/180°/270°`)
    into ONE unified `78.51 Hz` (4-PC) / `65.90 Hz` (3-PC) pyramidal space-frame dome (`Z = 478..506 mm`)!
    """
    out = c.PARTS_DIR / "01_crown_center_hub.sc"
    z_core0 = 478.00
    z_flange0 = 496.05  # 0.05 mm flush mating gap atop Vaulted Crown Arms (Z=496.00)
    z_top = 506.05      # 10.0 mm thick high-stiffness 8-spoke spider lap flange!

    # Central regular octagon with flat facets normal to ALL 8 spokes (0°, 45°, ..., 315°) at r_flat = 59.30 mm!
    r_flat = 59.30
    r_v = r_flat / math.cos(math.radians(22.5))
    core_oct = [(r_v * math.cos(math.radians(22.5 + 45.0 * k)), r_v * math.sin(math.radians(22.5 + 45.0 * k))) for k in range(8)]

    # Continuous 24-vertex 8-spoke spider-star silhouette:
    # - Exact intersection of adjacent spoke side lines (hw=14.0 mm) sits at r_int = 14.0 / sin(22.5°) = 36.584 mm along 22.5°+45°*k!
    # - Applying R18.0 mm sweeping concave spider-web fillet pushes the valley floor smoothly out to r = 65.62 mm (> r_v=64.19 core -> ZERO pokethrough bumps!)
    #   and blends tangently into every spoke at r = 77.26 mm!
    # - Applying R10.5 mm rounded arm tips (r_arm = 107.0 mm) creates a sleek 7 mm rounded nose concentric around the r=94 M4 bolt with ZERO 1 mm flat sliver!
    hw = 14.0
    r_arm = 107.0
    r_int = hw / math.sin(math.radians(22.5))
    star_pts: List[tuple[float, float]] = []
    star_radii: List[float] = []
    hub_m4_all: List[tuple[float, float]] = []
    for q in range(8):
        ang = math.radians(45.0 * q)
        ca, sa = math.cos(ang), math.sin(ang)
        def _pt(r_v_: float, v_v_: float) -> tuple[float, float]:
            return (r_v_ * ca - v_v_ * sa, r_v_ * sa + v_v_ * ca)
        ang_c = math.radians(45.0 * q + 22.5)
        star_pts.extend([
            _pt(r_arm, -hw),
            _pt(r_arm, +hw),
            (r_int * math.cos(ang_c), r_int * math.sin(ang_c)),
        ])
        star_radii.extend([10.5, 10.5, 18.0])
        hub_m4_all.extend([_pt(70.0, 0.0), _pt(94.0, 0.0)])

    cmds: List[sc.Cmd] = [
        sc.new_component("Crown_Center_Hub_V73", parent="root", activate=True, grounded=True),
        # 1. Lower Octagonal Compression Core (Z=478..498.55, cleanly buried inside the spider flange -> ZERO pokethrough bumps!)
        *th.poly_z_cmds("Crown_Center_Hub", core_oct, z_core0, z_flange0 + 2.5, radii=8.0, color=c.COL_ORANGE),
        # 2. Monolithic 8-Spoke Sculpted Spider Star Lap Flange (Z=496.05..506.05, R10.5 rounded tips + R18.0 sweeping spider webs!)
        *th.poly_z_cmds("Hub_SpiderStar", star_pts, z_flange0, z_top, radii=star_radii, op="join", target="Crown_Center_Hub"),
        # 3. Center lightening & top-access ventilation bore (Ø44 mm clean chamfered ring!)
        *th.cyl_z_cmds("Hub_CenterBore", 0.0, 0.0, 44.0, z_core0 - 1.0, z_top + 1.0, op="cut", target="Crown_Center_Hub"),
        # 4. 16x M4 vertical clearance bores + Ø9.6 mm DIN 125 washer counterbores for M4x14 SHCS clamping ALL 8 crown arms!
        *th.multi_hole_z_cmds("Hub_ArmM4_Thru", hub_m4_all, c.M4_CLEAR, z_flange0 - 1.0, z_top + 1.0, target="Crown_Center_Hub"),
        *th.multi_hole_z_cmds("Hub_ArmM4_CB", hub_m4_all, 9.6, z_top - 4.2, z_top + 1.0, target="Crown_Center_Hub"),
        # 5. Generous rolling underside fillets on BOTH lower core (R2.5) & continuous 8-spoke spider flange underside (R1.8)!
        sc.fillet_edges([[r_flat, 0.0, z_core0]], 2.50, body="Crown_Center_Hub", tangent_chain=True, corner="rolling", name="Hub_CoreUnderFil"),
        sc.fillet_edges([[r_arm, 0.0, z_flange0]], 1.80, body="Crown_Center_Hub", tangent_chain=True, corner="rolling", name="Hub_FlangeUnderFil"),
        # Inside corner between core and flange. The arms' R3 ends leave room for it.
        sc.fillet_edges([[r_flat, 0.0, z_flange0]], 2.00, body="Crown_Center_Hub", tangent_chain=True, corner="rolling", name="Hub_CoreRootFil"),
        # 6. Crisp 0.50 mm 45° buildplate chamfer ONLY on +Z=478.05 print face & Ø44 center bore (0 bed fillets!)
        sc.chamfer_edges([[0.0, 22.0, z_top], [0.0, 22.0, z_core0]], 0.50, body="Crown_Center_Hub", tangent_chain=True, name="Hub_BoreCh"),
        sc.chamfer_edges([[r_arm, 0.0, z_top]], 0.50, body="Crown_Center_Hub", tangent_chain=True, name="Hub_TopBedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_side_shear_panel_pc_v73() -> Path:
    """02_panel_side_pc.sc — Rev 7.3 Clear 4.5 mm (3/16") Laser-Cut Polycarbonate Stressed-Skin Side Shear Panel (Qty 4 identical!).
    Spans `X = -248..+248 mm` (`496 mm`), `Z = 76..364 mm` (`288 mm`), `Y = 266.20..270.70 mm` (`4.5 mm` clear PC — zero drumming!):
      - Bridges the vertical quadrant seam in continuous shear (`16x M3x10 BHCS` into both left & right quadrant towers!),
        combining with the 8-Spoke Crown Dome & Full-Span Al Top Tie-Angles to push loaded frame f1 from `23.8 Hz -> 73.2 Hz` (`16.4x` stiffer!).
      - Clears `SCS_Frame_TieAngle` (`Z=365..384.5`) by `+1.0 mm`, `Frame_Base` (`Z<=70`) by `+6 mm`, & Spools by `+16 mm`!
    """
    out = c.PARTS_DIR / "02_panel_side_pc.sc"
    scs_dir = c.PROJ_ROOT / "manufacturing" / "sendcutsend"
    scs_dir.mkdir(parents=True, exist_ok=True)
    out_step = scs_dir / "02_panel_side_pc_45mm_qty4.step"

    y0, y1 = c.FRAME_OUT + 0.20, c.FRAME_OUT + 4.70   # 266.20..270.70 mm (4.5 mm / 3/16" standard polycarbonate sheet!)
    panel_xz = [(-248.0, 76.0), (248.0, 76.0), (248.0, 362.4), (-248.0, 362.4)]
    # Exact C4-symmetric 16x M3 mounting pattern matching Q1_SidePanelN_M3 (+X) & Q2 rotated Q1_SidePanelE_M3 (-X)!
    # Rev 7.5: inner bottom shifted Z=86->102 mm (+14.6 mm clear of direct-tapped MGN12 i=0 @ Z=87.5!)
    m3_pts = [
        (-238.0, 86.0), (-238.0, 146.0), (-238.0, 274.0), (-238.0, 354.0),
        ( -12.0, 102.0), ( -12.0, 152.0), ( -12.0, 304.0), ( -12.0, 354.0),
        ( +12.0, 102.0), ( +12.0, 152.0), ( +12.0, 304.0), ( +12.0, 354.0),
        (+238.0, 86.0), (+238.0, 146.0), (+238.0, 274.0), (+238.0, 354.0),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("Side_Shear_Panel_PC_3mm_V73", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds("Side_Shear_Panel_PC", panel_xz, y0, y1, radii=6.0, color=[175, 212, 232]),
        *th.multi_hole_y_cmds("Panel_M3_Clear", y0 - 1.0, y1 + 1.0, m3_pts, 3.5, target="Side_Shear_Panel_PC"),
    ]
    sc.run_script(cmds, save_file=out, out_files=[out_step], force_overwrite=True)
    return out


def build_and_verify_frame() -> None:
    print("=== Building & Auditing Rev 6.0 Onshape-Lighten Frame, SKR 3 EZ Bay, Blade-Free Thrust Cap & Arducam Mount ===")
    parts = [
        build_frame_base_v5(),
        build_frame_tower_v5(),
        build_elec_door_bezel_v5(),
        build_z_thrust_cap_v5(),
        build_bowden_extruder_mount_v5(),
        build_bed_cam_mount_v6(),
    ]
    for p in parts:
        r_sk = subprocess.run([str(AGCAD_SKETCH_EXE), str(p)], capture_output=True, text=True)
        print(f"  SKETCH {p.name}: {r_sk.stdout.strip().splitlines()[-1] if r_sk.stdout.strip() else r_sk.stderr.strip()}")
    sc.snapshot_cad(parts[0], c.RENDERS_DIR / "v6_part_frame_base.png", view="iso", width=1500, height=1000, quality="ultra")
    sc.snapshot_cad(parts[1], c.RENDERS_DIR / "v6_part_frame_tower.png", view="iso", width=1500, height=1000, quality="ultra")
    sc.snapshot_cad(parts[3], c.RENDERS_DIR / "v6_part_z_thrust_cap.png", view="iso", width=1000, height=800, quality="ultra")
    sc.snapshot_cad(parts[5], c.RENDERS_DIR / "v6_part_bed_cam_mount.png", view="iso", width=1100, height=850, quality="ultra")
    print("Rendered all Rev 6.0 frame plates!")


if __name__ == "__main__":
    build_and_verify_frame()
