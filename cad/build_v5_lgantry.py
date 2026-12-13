"""Quadrinator Rev 5.1 — 23 mm Thick (+28%) Aerospace Warren-Truss PAHT-CF L-Gantry & Open-Trough GT2 Tensioners.

Major Rev 5.1 Mechanical Upgrades (directly addressing every physical inspection & DFM catch!):
  1. **+27.8% Thicker XY Torsion Walls (`23.0 mm`, `WALL_IN=209 .. WALL_OUT=232` -> 2.09x bending inertia `I_z`!):**
     Leadscrews (`LS_BACK=221.0`) pass straight down the solid neutral axis of the L-gantry wall (no external blisters!).
  2. **True Structural Alternating-Triangle Aerospace Warren Truss (`△ ▽ △ ▽`):**
     Replaces isolated decorative diamonds with full-height 60° alternating triangular Warren shear ribs & chords!
  3. **Close-Coupled 100% OPEN-TROUGH XY Belt Routing (`Z_BELT_N=65.5` open bottom, `Z_BELT_E=172.5` open top!):**
     Zero buried blind tunnels, zero trapped belts! Belts & slide-out tensioners drop straight in/out in 5 seconds,
     with 2.8x shorter belt-to-rail moment arm (22.75 mm vs 63.75 mm -> 22x stiffer!).
  4. **Monolithic Gusseted `46x46x6.4 mm` NEMA-17 Motor Decks (`+ 0.080"` Al thermal spreader = `8.4 mm` composite!):**
     Zero cantilevered shim overhang! Braced by massive 45° gussets straight into the 23 mm L-gantry walls, with
     4x 100% unobstructed pulley-side M3 screw access (front 2 in open air, rear 2 via 43 mm open-backed tool window!).
  5. **Properly Oriented Integral Omron D2F Endstop Bosses:**
     M2 mounting bosses face `-Y` (North) & `-X` (East) at exact `Z = 88.25 / 149.75` so real STEP Omron plungers
     point squarely `-X / -Y` into the oncoming `02_scs_root_bracket` at full `+128 mm` home!
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import v5_common as c  # noqa: E402

AGCAD_DFM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-dfm.exe"
AGCAD_SKETCH_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sketch-audit.exe"


def _warren_truss_bay_cmds(
    prefix: str,
    plane_base: str,
    plane_offset_mm: float,
    u0: float, u1: float,
    v0: float, v1: float,
    depth: float,
    *,
    target_body: str,
    n_bays: int = 3,
    strut_w: float = 5.5,
    corner_r: float = 2.0,
    floor_r: float = 0.9,
    rim_chamfer: float = 0.45,
    direction: str = "negative",
    flip_v: bool = False,
) -> List[sc.Cmd]:
    """Cut a TRUE structural alternating-triangle aerospace Warren truss (`△ ▽ △ ▽`) into a vertical wall!
    Each bay holds 1 upward-pointing & 1 downward-pointing rounded equilateral-ish triangle separated by
    continuous diagonal shear struts of exact width `strut_w`, with rolling floor fillets & rim chamfers.
    """
    pl = f"{prefix}_Pl"
    cmds: List[sc.Cmd] = [sc.offset_plane(plane_base, f"{plane_offset_mm:.4f} mm", name=pl)]
    H = v1 - v0
    pitch = (u1 - u0) / float(n_bays)
    # Diagonal strut angle theta = atan2(H, 0.5*pitch); horizontal inset along base = strut_w / sin(theta)
    diag_len = math.hypot(0.5 * pitch, H)
    sin_th = H / max(diag_len, 1e-6)
    cos_th = (0.5 * pitch) / max(diag_len, 1e-6)
    du_side = 0.5 * strut_w / max(sin_th, 0.35)
    # Vertical apex inset so diagonal web thickness stays >= strut_w at apex!
    dv_apex = 0.5 * strut_w / max(cos_th, 0.35)

    def _pt(u: float, v: float) -> Tuple[float, float]:
        return (u, -v) if flip_v else (u, v)

    def _to_world(u: float, v: float, w_off: float) -> List[float]:
        if plane_base == "XZ":
            return [float(u), float(plane_offset_mm + w_off), float(v)]
        return [float(plane_offset_mm + w_off), float(u), float(v)]

    w_sign = -1.0 if direction == "negative" else 1.0
    tri_list: List[Tuple[str, List[Tuple[float, float]]]] = []

    for i in range(n_bays):
        ua = u0 + i * pitch
        um = ua + 0.5 * pitch
        ub = ua + pitch
        # Upward triangle `△`: base at v0, apex near v1
        u_bl = ua + du_side
        u_br = ub - du_side
        v_top = v1 - dv_apex
        if (u_br - u_bl) > 3.2 * corner_r and (v_top - v0) > 3.2 * corner_r:
            tri_list.append((f"{prefix}_U{i}", [(u_bl, v0), (u_br, v0), (um, v_top)]))
        # Downward triangle `▽` straddling boundary between bay i and bay i+1 (for i < n_bays - 1):
        if i < n_bays - 1:
            u_tl = um + du_side
            u_tr = um + pitch - du_side
            v_bot = v0 + dv_apex
            if (u_tr - u_tl) > 3.2 * corner_r and (v1 - v_bot) > 3.2 * corner_r:
                tri_list.append((f"{prefix}_D{i}", [(u_tl, v1), (ub, v_bot), (u_tr, v1)]))

    for nm, pts_raw in tri_list:
        pts = [_pt(u, v) for u, v in pts_raw]
        mu = 0.5 * (pts_raw[0][0] + pts_raw[1][0])
        mv = 0.5 * (pts_raw[0][1] + pts_raw[1][1])
        floor_pt = _to_world(mu, mv, w_sign * depth)
        rim_pt = _to_world(mu, mv, 0.0)
        cmds.extend([
            sc.cmd("sketch.create", plane=pl, name=f"{nm}_Sk"),
            *sc.rounded_polygon_cmds(pts, radii=corner_r, constrain=True),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.extrude", distance=f"{depth:.4f} mm", direction=direction,
                   operation="cut", targets=[target_body], name=f"{nm}_Cut"),
        ])
        if floor_r > 0.0:
            cmds.append(sc.fillet_edges([floor_pt], floor_r, body=target_body, tangent_chain=True, corner="rolling", name=f"{nm}_FlFil"))
        if rim_chamfer > 0.0:
            cmds.append(sc.chamfer_edges([rim_pt], rim_chamfer, body=target_body, tangent_chain=True, name=f"{nm}_RimCh"))
    return cmds


# Keep legacy alias pointing to true Warren truss so frame builders use the upgraded Warren truss!
_diamond_truss_bay_cmds = _warren_truss_bay_cmds


def build_belt_tensioner_v5() -> Path:
    """01_belt_tensioner_q1.sc — Slide-In Open-Trough Orange PA-CF GT2 Belt Tensioner Cartridge (Qty 2/quad!).
    Slides straight in/out of the open-trough tensioner pocket with stacked F695-2RS idler + M5 pin pre-assembled!
    Local coords: idler axis (0, 0), Z in [0, 16.0], -X toward exterior recessed M3 tension screw.
    """
    out = c.PARTS_DIR / "01_belt_tensioner_q1.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Belt_Tensioner_Cartridge", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds(
            "Tensioner_Cartridge_Body",
            [(-12.5, -8.1), (8.5, -8.1), (8.5, 8.1), (-12.5, 8.1)],
            0.0, 16.0, radii=2.0, color=c.COL_ORANGE,
        ),
        *th.poly_y_cmds(
            "Tensioner_IdlerClevisCut",
            [(-7.8, 2.6), (9.5, 2.6), (9.5, 13.4), (-7.8, 13.4)],
            -9.0, 9.0, radii=[2.2, 0.0, 0.0, 2.2], op="cut", target="Tensioner_Cartridge_Body",
        ),
        *th.cyl_z_cmds("Tensioner_M5Pin", 0.0, 0.0, 5.1, -0.5, 16.5, op="cut", target="Tensioner_Cartridge_Body"),
        *th.cyl_x_cmds("Tensioner_M3Insert", -13.0, -7.2, 0.0, 8.0, c.M3_INSERT, op="cut", target="Tensioner_Cartridge_Body"),
        sc.chamfer_edges([[-2.0, 8.1, 16.0]], 0.45, body="Tensioner_Cartridge_Body", tangent_chain=True, name="Tensioner_TopChamfer"),
        sc.chamfer_edges([[-2.0, 8.1, 0.0]], 0.45, body="Tensioner_Cartridge_Body", tangent_chain=True, name="Tensioner_BotChamfer"),
        sc.chamfer_edges([[0.0, 8.1, 13.4], [0.0, -8.1, 13.4]], 0.35, body="Tensioner_Cartridge_Body", tangent_chain=True, name="Tensioner_UCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_lgantry_box_v5() -> Path:
    """01_lgantry_box_q1.sc — Rev 5.1 23 mm Thick (+28%) Aerospace Warren-Truss PAHT-CF L-Gantry:
      - Main torsion walls: `WALL_IN=209 .. WALL_OUT=232` (`23 mm` thick!), `Z = 71.0 .. 167.0` (`96 mm` tall!).
      - Close-coupled 100% OPEN-TROUGH XY belts:
          * North X-drive: `Z_BELT_N_CTR = 65.5` (`62.5..68.5`), completely OPEN ON BOTTOM (`-Z`)!
          * East  Y-drive: `Z_BELT_E_CTR = 172.5` (`169.5..175.5`), completely OPEN ON TOP (`+Z`)!
      - Monolithic Gusseted NEMA-17 Motor Decks (`46x46x6.4 mm` PAHT-CF + `0.080"` Al shim = `8.4 mm` composite!):
          * Motor_X deck at `Z = 55.1..61.5` (`X=171..217, Y=182.5..228.5`), braced by massive 45° gussets up into
            the North L-gantry & corner! Open-backed 43 mm tool window (`Z=61.5..105`) gives straight M3 hex-key access
            to ALL 4 motor bolts (2 front in open air + 2 rear via window + through-bore)!
          * Motor_Y deck at `Z = 176.5..182.9` (`X=182.5..228.5, Y=171..217`) — exact `238 - w` symmetric mirror!
      - Dual Direct-Drive T8x8 Leadscrews @ `(44, 221)` & `(221, 44)` pass straight through the solid 23 mm wall!
      - Properly oriented Omron D2F M2 mounting holes @ `(192.3, 209, 88.25 ± 3.25)` & `(209, 192.3, 149.75 ± 3.25)`!
    """
    out = c.PARTS_DIR / "01_lgantry_box_q1.sc"
    z_bot, z_top = 71.0, 167.0                # 96.0 mm tall core torsion box (symmetric around Z=119.0!)
    z_mid = 119.0
    c_cut = 2.0 * c.CORNER_LG_CHAMFER_XY - c.WALL_OUT  # 229.88 mm -> clean 45° chamfer for Corner Flex Tab!

    # Clean, stout 23 mm L-gantry outer footprint (no external POM blisters needed — LS_BACK=221 sits dead-inside!)
    lg_outer_pts = [
        (0.6, c.WALL_IN),
        (c.WALL_IN, c.WALL_IN),
        (c.WALL_IN, 0.6),
        (c.WALL_OUT, 0.6),
        (c.WALL_OUT, c_cut),
        (c_cut, c.WALL_OUT),
        (0.6, c.WALL_OUT),
    ]
    lg_outer_radii = [0.0, 4.0, 0.0, 0.5, 3.0, 3.0, 0.5]

    # HIWIN MGN9H 20 mm pitch M3 heat-set arrays (9x per arm: 15..175 mm -> +17.3 mm solid wall clear of Omron @ 192.3!)
    mgn9_xs = [15.0 + 20.0 * i for i in range(9)]
    mgn9_n_xz = [(x, 88.25) for x in mgn9_xs]
    mgn9_e_yz = [(y, 149.75) for y in mgn9_xs]

    # HIWIN MGN12H 20x20 mm Z-carriage bolt arrays on N & E outer walls (exact 14.0 ± 10.0 = 4.0 & 24.0 mm!)
    mgn12_n_xz = [(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]
    mgn12_e_yz = [(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]

    # Motor_X (under North arm, deck Z=55.1..61.5, face Z=53.0) & Motor_Y (atop East arm, deck Z=176.5..182.9, face Z=185.0)
    mx_deck_z0, mx_deck_z1 = 55.1, 61.5
    my_deck_z0, my_deck_z1 = 176.5, 182.9
    mx_m3 = [(c.MX_X + sx * 15.5, c.MX_Y + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]
    my_m3 = [(c.MY_X + sx * 15.5, c.MY_Y + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]

    # Dual T8x8 POM nut 4x M3 heat-set inserts around (44, 221) & (221, 44) (mounted on Z_top = 167.0!)
    r_nut = 9.4 / math.sqrt(2.0)
    nut_n_m3 = [(c.LS_XY + sx * r_nut, c.LS_BACK + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    nut_e_m3 = [(c.LS_BACK + sx * r_nut, c.LS_XY + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]

    # Properly oriented Omron D2F-L M2 mounting bores (plunger tip @ 188.6 -> actuates right past +128 mm stroke, 0.65 mm clear!)
    omron_n_m2 = [(194.1, 88.25 - 3.25), (194.1, 88.25 + 3.25)]
    omron_e_m2 = [(194.1, 149.75 - 3.25), (194.1, 149.75 + 3.25)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_LGantry_Box_PACF_V5", parent="root", activate=True, grounded=True),

        # --- 1. MONOLITHIC 23 mm THICK (+28%) x 96 mm TALL L-GANTRY TORSION SHELL + 45° NE FLEX-TAB MOUNTING EAR ---
        *th.poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, z_bot, z_top, radii=lg_outer_radii, color=c.COL_ASA_MID),
        # Full-width 32.2 mm 45° diagonal mounting ear for `02_scs_corner_flex_tab.sc` (strictly <= 242.34 < ZPOST_IN=245!)
        *th.poly_z_cmds(
            "Q1_LG_NEFlexPad",
            [(219.54, 242.34), (242.34, 219.54), (229.0, 206.20), (206.20, 229.0)],
            92.0, 146.0, radii=1.5, op="join", target="Q1_LGantry_Box",
        ),

        # --- 2. MONOLITHIC GUSSETED MOTOR_X DECK (UNDER NORTH ARM: Z=55.1..61.5, 46x46 mm, ZERO CANTILEVER SHIM!) ---
        *th.poly_z_cmds(
            "Q1_LG_MotorDeckX",
            [(c.MX_X - 23.0, c.MX_Y - 23.0), (c.MX_X + 23.0, c.MX_Y - 23.0),
             (c.MX_X + 23.0, c.WALL_OUT),    (c.MX_X - 23.0, c.WALL_OUT)],
            mx_deck_z0, mx_deck_z1, radii=3.0, op="join", target="Q1_LGantry_Box",
        ),
        # Solid rear support piers connecting MotorDeckX cleanly UP into North L-gantry wall (Y=217.5..232 -> 0 clash with Ø23 pilot!)
        *th.box_cmds("Q1_LG_MotPierX_R", c.MX_X - 23.0, c.MX_X + 23.0, 217.5, c.WALL_OUT, mx_deck_z1 - 0.5, z_bot + 1.0, op="join", target="Q1_LGantry_Box"),
        # Massive 45° outer triangular gusset ribs strictly OUTSIDE ±15.5 motor bolt heads (+19.2..+23.0 -> 100% open hex-driver, 45° angle!)
        *th.poly_x_cmds(
            "Q1_LG_MotGusX_R",
            [(c.MX_Y - 23.0, mx_deck_z1 - 0.2), (c.WALL_IN + 2.0, mx_deck_z1 - 0.2), (c.WALL_IN + 2.0, z_bot + 22.0)],
            c.MX_X + 19.2, c.MX_X + 23.0, radii=0.0, op="join", target="Q1_LGantry_Box",
        ),
        *th.poly_x_cmds(
            "Q1_LG_MotGusX_L",
            [(c.MX_Y - 23.0, mx_deck_z1 - 0.2), (c.WALL_IN + 2.0, mx_deck_z1 - 0.2), (c.WALL_IN + 2.0, z_bot + 22.0)],
            c.MX_X - 23.0, c.MX_X - 19.2, radii=0.0, op="join", target="Q1_LGantry_Box",
        ),

        # --- 3. MONOLITHIC GUSSETED MOTOR_Y DECK (ATOP EAST ARM: Z=176.5..182.9, EXACT 238-w SYMMETRIC MIRROR!) ---
        *th.poly_z_cmds(
            "Q1_LG_MotorDeckY",
            [(c.MY_X - 23.0, c.MY_Y - 23.0), (c.WALL_OUT, c.MY_Y - 23.0),
             (c.WALL_OUT,    c.MY_Y + 23.0), (c.MY_X - 23.0, c.MY_Y + 23.0)],
            my_deck_z0, my_deck_z1, radii=3.0, op="join", target="Q1_LGantry_Box",
        ),
        *th.box_cmds("Q1_LG_MotPierY_R", 217.5, c.WALL_OUT, c.MY_Y - 23.0, c.MY_Y + 23.0, z_top - 1.0, my_deck_z0 + 0.5, op="join", target="Q1_LGantry_Box"),
        *th.poly_y_cmds(
            "Q1_LG_MotGusY_R",
            [(c.MY_X - 23.0, my_deck_z0 + 0.2), (c.WALL_IN + 2.0, my_deck_z0 + 0.2), (c.WALL_IN + 2.0, z_top - 22.0)],
            c.MY_Y + 19.2, c.MY_Y + 23.0, radii=0.0, op="join", target="Q1_LGantry_Box",
        ),
        *th.poly_y_cmds(
            "Q1_LG_MotGusY_L",
            [(c.MY_X - 23.0, my_deck_z0 + 0.2), (c.WALL_IN + 2.0, my_deck_z0 + 0.2), (c.WALL_IN + 2.0, z_top - 22.0)],
            c.MY_Y - 23.0, c.MY_Y - 19.2, radii=0.0, op="join", target="Q1_LGantry_Box",
        ),

        # --- 4. OPEN-TROUGH SLIDE-OUT TENSIONER HOUSINGS (beefy 4.7 mm front cheek -> zero thin fingers!) ---
        *th.box_cmds("Q1_LG_TensHouseN", 0.6, 29.5, 192.5, c.WALL_OUT, 56.5, z_bot + 1.0, op="join", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_TensHouseE", 192.5, c.WALL_OUT, 0.6, 29.5, z_top - 1.0, 181.5, op="join", target="Q1_LGantry_Box"),

        # --- 5. CUT OPEN-TROUGH TENSIONER POCKETS (100% OPEN ON BOTTOM FOR NORTH, 100% OPEN ON TOP FOR EAST!) ---
        *th.box_cmds("Q1_LG_TensCutN", 6.5, 30.5, 197.2, 214.0, 56.0, 73.8, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_x_cmds("Q1_LG_TensScrewN", -0.5, 7.5, c.MX_Y, c.Z_BELT_N_CTR, 3.6, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_x_cmds("Q1_LG_TensScrewN_CB", -0.5, 3.6, c.MX_Y, c.Z_BELT_N_CTR, 6.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_TensCutE", 197.2, 214.0, 6.5, 30.5, 164.2, 182.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_y_cmds("Q1_LG_TensScrewE", c.MY_X, c.Z_BELT_E_CTR, -0.5, 7.5, 3.6, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_y_cmds("Q1_LG_TensScrewE_CB", c.MY_X, c.Z_BELT_E_CTR, -0.5, 3.6, 6.0, op="cut", target="Q1_LGantry_Box"),

        # --- 6. OPEN-ACCESS MOTOR PULLEY PILOTS, 4x M3 BOLT HOLES & OPEN-BACKED REAR TOOL WINDOWS! ---
        # Stop pilot bore cleanly at Z=z_bot (pulley sits Z=61.5..70.5) & start tool window at Y=217.5 -> ZERO 32° wedge sliver!
        *th.cyl_z_cmds("Q1_LG_MotPilotX", c.MX_X, c.MX_Y, 23.0, mx_deck_z0 - 1.0, z_bot, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_MotM3X", mx_m3, c.M3_CLEAR, mx_deck_z0 - 1.0, mx_deck_z1 + 1.5, target="Q1_LGantry_Box"),
        *th.poly_y_cmds(
            "Q1_LG_MotToolWinX",
            [(c.MX_X - 20.5, mx_deck_z1), (c.MX_X + 20.5, mx_deck_z1),
             (c.MX_X + 20.5, 108.0),      (c.MX_X - 20.5, 108.0)],
            217.5, c.WALL_OUT + 1.5, radii=[0.0, 0.0, 3.0, 3.0], op="cut", target="Q1_LGantry_Box",
        ),
        *th.multi_hole_z_cmds("Q1_LG_MotRearDrvX", [(c.MX_X - 15.5, c.MX_Y + 15.5), (c.MX_X + 15.5, c.MX_Y + 15.5)], 6.8, 107.5, z_top + 1.0, target="Q1_LGantry_Box"),
        # Open vertical Ø6.8 hex-driver access flute up inner East wall corner for Bolt_MotX_1 @ (209.5, 190.0) (>48 mm clear!)
        *th.cyl_z_cmds("Q1_LG_MotCornerDrvX", c.MX_X + 15.5, c.MX_Y - 15.5, 6.8, mx_deck_z1 - 0.5, 115.0, op="cut", target="Q1_LGantry_Box"),

        *th.cyl_z_cmds("Q1_LG_MotPilotY", c.MY_X, c.MY_Y, 23.0, z_top, my_deck_z1 + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_MotM3Y", my_m3, c.M3_CLEAR, my_deck_z0 - 1.5, my_deck_z1 + 1.0, target="Q1_LGantry_Box"),
        *th.poly_x_cmds(
            "Q1_LG_MotToolWinY",
            [(c.MY_Y - 20.5, 130.0),      (c.MY_Y + 20.5, 130.0),
             (c.MY_Y + 20.5, my_deck_z0), (c.MY_Y - 20.5, my_deck_z0)],
            217.5, c.WALL_OUT + 1.5, radii=[3.0, 3.0, 0.0, 0.0], op="cut", target="Q1_LGantry_Box",
        ),
        *th.multi_hole_z_cmds("Q1_LG_MotRearDrvY", [(c.MY_X + 15.5, c.MY_Y - 15.5), (c.MY_X + 15.5, c.MY_Y + 15.5)], 6.8, z_bot - 1.0, 130.5, target="Q1_LGantry_Box"),
        # Open vertical Ø6.8 hex-driver access flute down inner North wall corner for Bolt_MotY_3 @ (190.0, 209.5) (>48 mm clear!)
        *th.cyl_z_cmds("Q1_LG_MotCornerDrvY", c.MY_X - 15.5, c.MY_Y + 15.5, 6.8, 123.0, my_deck_z0 + 0.5, op="cut", target="Q1_LGantry_Box"),

        # --- 7. TRUE STRUCTURAL ALTERNATING-TRIANGLE AEROSPACE WARREN TRUSS (`△ ▽ △ ▽ △`) ON NORTH & EAST 23 mm WALLS! ---
        *_warren_truss_bay_cmds(
            "LG_WarrenN", "XZ", c.WALL_OUT, 62.0, 168.0, 86.0, 152.0, 9.5,
            target_body="Q1_LGantry_Box", n_bays=3, strut_w=5.5, corner_r=2.0,
            floor_r=0.9, rim_chamfer=0.45, direction="negative", flip_v=True,
        ),
        *_warren_truss_bay_cmds(
            "LG_WarrenE", "YZ", c.WALL_OUT, 62.0, 168.0, 86.0, 152.0, 9.5,
            target_body="Q1_LGantry_Box", n_bays=3, strut_w=5.5, corner_r=2.0,
            floor_r=0.9, rim_chamfer=0.45, direction="negative", flip_v=False,
        ),

        # --- 8. REAL FASTENER ARRAYS (MGN9H, THROUGH-BOLTED MGN12H w/ INNER CB, 45° FLEX-TAB, DUAL POM NUTS, OMRON M2!) ---
        *th.multi_hole_y_cmds("Q1_LG_MGN9N_Inserts", c.WALL_IN - 0.5, c.WALL_IN + 5.8, mgn9_n_xz, c.M3_INSERT, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN9E_Inserts", c.WALL_IN - 0.5, c.WALL_IN + 5.8, mgn9_e_yz, c.M3_INSERT, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_MGN12N_Clear", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, mgn12_n_xz, c.M3_CLEAR, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_MGN12N_CB", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, mgn12_n_xz, c.M3_CB, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN12E_Clear", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, mgn12_e_yz, c.M3_CLEAR, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN12E_CB", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, mgn12_e_yz, c.M3_CB, target="Q1_LGantry_Box"),
        # 4x M3 brass heat-sets perpendicular to 45° NE bevel for `02_scs_corner_flex_tab.sc` @ (±10, 119±20)!
        sc.cmd("construct.plane.three_points",
               a={"point": [c.CORNER_LG_CHAMFER_XY, c.CORNER_LG_CHAMFER_XY, z_mid]},
               b={"point": [c.CORNER_LG_CHAMFER_XY - 10.0 / math.sqrt(2.0), c.CORNER_LG_CHAMFER_XY + 10.0 / math.sqrt(2.0), z_mid]},
               c={"point": [c.CORNER_LG_CHAMFER_XY, c.CORNER_LG_CHAMFER_XY, z_mid + 10.0]},
               name="LG_FlexNE_Pl"),
        sc.cmd("sketch.create", plane="LG_FlexNE_Pl", name="LG_FlexNE_Sk"),
        *[sc.dim_circle([u, v], c.M3_INSERT) for (u, v) in [(-10.0, -20.0), (10.0, -20.0), (10.0, 20.0), (-10.0, 20.0)]],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="7.5000 mm", direction="negative", operation="cut", targets=["Q1_LGantry_Box"], name="LG_FlexNE_Ins"),
        # Dual T8x8 Leadscrew bores passing cleanly through solid 23 mm neutral axis (44, 221) & (221, 44)!
        *th.cyl_z_cmds("Q1_LG_LeadBoreN", c.LS_XY, c.LS_BACK, 10.6, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_LeadBoreE", c.LS_BACK, c.LS_XY, 10.6, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_NutM3N", nut_n_m3, c.M3_INSERT, z_top - 6.0, z_top + 1.0, target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_NutM3E", nut_e_m3, c.M3_INSERT, z_top - 6.0, z_top + 1.0, target="Q1_LGantry_Box"),
        # Properly oriented Omron D2F-L M2 direct-tap mounting bores!
        *th.multi_hole_y_cmds("Q1_LG_OmronN_M2", c.WALL_IN - 0.5, c.WALL_IN + 5.0, omron_n_m2, c.M2_PILOT, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_OmronE_M2", c.WALL_IN - 0.5, c.WALL_IN + 5.0, omron_e_m2, c.M2_PILOT, target="Q1_LGantry_Box"),
        # Continuous crisp exterior perimeter chamfers
        sc.chamfer_edges([[120.0, c.WALL_OUT, z_top], [120.0, c.WALL_OUT, z_bot]], 0.45, body="Q1_LGantry_Box", tangent_chain=True, name="LG_PerimCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_and_verify_lgantry() -> None:
    print("=== Building & Auditing Step 2A: Rev 5.1 23 mm Warren-Truss L-Gantry & Open-Trough Tensioner ===")
    p_tens = build_belt_tensioner_v5()
    p_lg = build_lgantry_box_v5()
    for p in (p_tens, p_lg):
        r_sk = subprocess.run([str(AGCAD_SKETCH_EXE), str(p)], capture_output=True, text=True)
        r_dfm = subprocess.run([str(AGCAD_DFM_EXE), str(p), "--no-fail-exit"], capture_output=True, text=True)
        print(f"\n--- {p.name} ---")
        print("  SKETCH:", r_sk.stdout.strip().splitlines()[-1] if r_sk.stdout.strip() else r_sk.stderr.strip())
        for ln in r_dfm.stdout.splitlines():
            if any(k in ln for k in ("CRIT=", "[CRITICAL", "[FAIL    ]")):
                print("  DFM:", ln)
    sc.snapshot_cad(p_lg, c.RENDERS_DIR / "v51_part_lgantry.png", view="iso", width=1400, height=950, quality="ultra")
    print("Rendered v51_part_lgantry.png!")


if __name__ == "__main__":
    build_and_verify_lgantry()
