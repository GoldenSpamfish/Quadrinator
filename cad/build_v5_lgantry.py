"""Quadrinator Rev 6.0 — Monolithic PAHT-CF L-Gantry (`-16` parts, `-40` M4 bolts!) with True Onshape-`Lighten`
Warren-Truss Skeletonization, Closed-Bottom Captive GT2 Tensioner Channels & Heavy Filleting.

Major Rev 6.0 Upgrades:
  1. **True Onshape-`Lighten` Offset-Perimeter Warren-Truss Skeletonization (`lighten_warren_bay_cmds`):**
     - Ignores overhang checker on weight-reduction pockets (Bambu H2D dual-nozzle support!).
     - Offsets the real outer face boundary inward, divides with uniform `4.5 mm` Warren-truss bars across the FULL
       span (including flush left/right end half-triangles!), and applies 3-stage edge finishing:
       (a) `R2.8 mm` inner 2D corner fillets, (b) `R1.4 mm` rolling inner pocket floor fillets, (c) `0.5 mm` outer rim chamfers!
  2. **Part-Count Reduction (`-16` Printed Parts, `-40` M4 Bolts, `-40` Inserts Across 4 Quads!):**
     - Merges `01_lg_motor_bracket.sc` (`×8`) and `01_lg_tens_housing.sc` (`×8`) directly into monolithic `01_lgantry_box_q1.sc`!
     - Zero hanging bottom M4 bolts, zero bolted-joint pulley tolerance stackup, higher structural stiffness!
  3. **Closed-Bottom Captive Tensioner C-Channels (Fixes Open-Bottom Retention Bug!):**
     - `2.5 mm` solid bottom/top retaining floor (`Z=52.0..54.5` North; `Z=183.5..186.0` East) with an elongated
       `Ø10.0 mm` rounded M5-head slide slot (`X/Y = 14.0..22.0`) positively capturing the orange tensioner cartridge
       in `±Z` and `±Y` while sliding smoothly across its full `4.0 mm` tension stroke!
  4. **Zero Jagged 45° V-Gable Blade Edges & Global Filleting:**
     - Clean rounded-rectangle rear motor tool windows (`R4.0` corners, `0.5 mm` chamfers), rounded outer silhouettes,
       and crisp perimeter edge breaks everywhere!
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402

AGCAD_DFM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-dfm.exe"
AGCAD_SKETCH_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sketch-audit.exe"


# ==============================================================================
# TRUE ONSHAPE-`LIGHTEN` STYLE OFFSET-PERIMETER WARREN-TRUSS SKELETONIZER
# (Standard VeriMent Recipe: offset outer edge -> dividing bars -> cut spaces ->
#  fillet inner corners -> fillet blind inner floor -> 0.5 mm outer rim chamfer!)
# ==============================================================================

def lighten_warren_bay_cmds(
    prefix: str,
    plane_base: str,
    plane_offset_mm: float,
    u0: float, u1: float,
    v0: float, v1: float,
    depth: float,
    *,
    target_body: str,
    n_bays: int = 3,
    strut_w: float = 4.6,
    corner_r: float = 2.6,
    floor_r: float = 1.3,
    rim_chamfer: float = 0.50,
    direction: str = "negative",
    flip_v: bool = False,
    vertical: bool = False,
) -> List[sc.Cmd]:
    """Cut a TRUE Onshape-`Lighten` offset-perimeter Warren-truss pocket array into a structural wall!
    - Covers the ENTIRE offset rectangle `[u0, u1] x [v0, v1]` cleanly, INCLUDING flush left/right (or top/bottom)
      end half-triangles so EVERY pocket boundary hugs the uniform offset border!
    - Applies all 3 Onshape-Lighten edge finishes: inner 2D corner fillets (`corner_r`), rolling blind floor
      fillets (`floor_r`), and `0.5 mm` outer rim chamfers (`rim_chamfer`).
    - Set `vertical=True` on tall narrow columns (Tower NE flanks) for a continuous vertical zig-zag `◁ ▷ ◁ ▷`!
    """
    pl = f"{prefix}_Pl"
    cmds: List[sc.Cmd] = [sc.offset_plane(plane_base, f"{plane_offset_mm:.4f} mm", name=pl)]

    def _pt(u: float, v: float) -> Tuple[float, float]:
        return (u, -v) if flip_v else (u, v)

    def _to_world(u: float, v: float, w_off: float) -> List[float]:
        if plane_base == "XZ":
            return [float(u), float(plane_offset_mm + w_off), float(v)]
        return [float(plane_offset_mm + w_off), float(u), float(v)]

    w_sign = -1.0 if direction == "negative" else 1.0
    tri_list: List[Tuple[str, List[Tuple[float, float]]]] = []

    # Generate canonical horizontal pockets in (a0..a1) x (b0..b1), then map back to (u, v)!
    a0, a1, b0, b1 = (v0, v1, u0, u1) if vertical else (u0, u1, v0, v1)
    H = b1 - b0
    pitch = (a1 - a0) / float(n_bays)
    diag_len = math.hypot(0.5 * pitch, H)
    sin_th = H / max(diag_len, 1e-6)
    cos_th = (0.5 * pitch) / max(diag_len, 1e-6)
    # Exact perpendicular half-bar offsets so EVERY diagonal bar has exact uniform width `strut_w`!
    da_base = 0.5 * strut_w / max(sin_th, 0.35)
    db_apex = 0.5 * strut_w / max(cos_th, 0.35)

    def _uv(a: float, b: float) -> Tuple[float, float]:
        return (b, a) if vertical else (a, b)

    # 1. Left-end right-triangle hugging left edge `a = a0` and top edge `b = b1`!
    a_l_top = a0 + 0.5 * pitch - da_base
    b_l_bot = b0 + db_apex
    if (a_l_top - a0) > 2.8 * corner_r and (b1 - b_l_bot) > 2.8 * corner_r:
        tri_list.append((f"{prefix}_EL", [_uv(a0, b_l_bot), _uv(a_l_top, b1), _uv(a0, b1)]))

    # 2. Full alternating upward (`△`) and downward (`▽`) triangles spanning chord-to-chord!
    for i in range(n_bays):
        aa = a0 + i * pitch
        am = aa + 0.5 * pitch
        ab = aa + pitch
        # Upward triangle `△`: flat base along `b = b0`, apex at `b1 - db_apex`
        a_bl, a_br = aa + da_base, ab - da_base
        b_top = b1 - db_apex
        if (a_br - a_bl) > 3.0 * corner_r and (b_top - b0) > 3.0 * corner_r:
            tri_list.append((f"{prefix}_U{i}", [_uv(a_bl, b0), _uv(a_br, b0), _uv(am, b_top)]))
        # True clean downward triangle `▽`: flat top along `b = b1`, apex at `b0 + db_apex` (NO peaked chevron!)
        if i < n_bays - 1:
            a_tl, a_tr = am + da_base, am + pitch - da_base
            b_bot = b0 + db_apex
            if (a_tr - a_tl) > 3.0 * corner_r and (b1 - b_bot) > 3.0 * corner_r:
                tri_list.append((f"{prefix}_D{i}", [_uv(a_tl, b1), _uv(ab, b_bot), _uv(a_tr, b1)]))

    # 3. Right-end right-triangle hugging right edge `a = a1` and top edge `b = b1`!
    a_r_top = a1 - 0.5 * pitch + da_base
    b_r_bot = b0 + db_apex
    if (a1 - a_r_top) > 2.8 * corner_r and (b1 - b_r_bot) > 2.8 * corner_r:
        tri_list.append((f"{prefix}_ER", [_uv(a_r_top, b1), _uv(a1, b_r_bot), _uv(a1, b1)]))

    for nm, pts_raw in tri_list:
        pts = [_pt(u, v) for u, v in pts_raw]
        # Pick midpoint of the straightest long edge (p0 -> p1) for reliable floor fillet & rim chamfer edge-picks!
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


# Legacy aliases so any downstream callers automatically get the upgraded Onshape-Lighten Warren truss!
_warren_truss_bay_cmds = lighten_warren_bay_cmds
_diamond_truss_bay_cmds = lighten_warren_bay_cmds


def build_belt_tensioner_v5() -> Path:
    """01_belt_tensioner_q1.sc — Rev 6.0 Heavy-Duty Captive Side-Pull GT2 Tensioner (`R1.6` filleted block!).
      - Rides positively inside monolithic closed-bottom C-channel (`01_lgantry_box_q1.sc`) -> CANNOT drop out!
      - FULL 4.0 mm take-up stroke (`IDLER_XY=18.0`), 5.5 mm M3 insert + coaxial `Ø3.4 mm` relief bore + 4.9 mm backstop,
        and real 6-flat ISO 4032 M5 hex nut trap (`8.2 mm` AF)!
    """
    out = c.PARTS_DIR / "01_belt_tensioner_q1.sc"
    body_xy = [(-10.3, -8.1), (6.4, -8.1), (6.4, 16.0), (-10.3, 16.0)]
    m5_hex_r = 8.2 / math.sqrt(3.0)
    m5_hex_pts = [(m5_hex_r * math.cos(math.radians(60 * k)), m5_hex_r * math.sin(math.radians(60 * k))) for k in range(6)]
    cmds: List[sc.Cmd] = [
        sc.new_component("Belt_Tensioner_Cartridge", parent="root", activate=True, grounded=True),
        # Sharp +Y buildplate corners -> crisp 0.50 mm 45-deg bed chamfer; thickened 2.4 mm backwall & 1.65+ mm insert ligaments (MAJ-02!)
        *th.poly_z_cmds("Tensioner_Cartridge_Body", body_xy, 0.0, 22.0, radii=[1.5, 1.5, 0.0, 0.0], color=c.COL_ORANGE),
        *th.poly_y_cmds(
            "Tensioner_IdlerClevisCut",
            [(-7.7, 5.6), (7.5, 5.6), (7.5, 16.2), (-7.7, 16.2)],
            -9.0, 7.7, radii=[1.0, 0.0, 0.0, 1.0], op="cut", target="Tensioner_Cartridge_Body",
        ),
        sc.chamfer_edges([[-2.0, 16.0, 22.0]], 0.50, body="Tensioner_Cartridge_Body", tangent_chain=True, name="Tensioner_BedCh"),
        sc.fillet_edges([[-2.0, -8.1, 22.0], [-2.0, -8.1, 0.0]], 0.55, body="Tensioner_Cartridge_Body", tangent_chain=True, name="Tensioner_TopBotFil"),
        *th.cyl_z_cmds("Tensioner_M5Pin", 0.0, 0.0, 5.2, -0.5, 22.5, op="cut", target="Tensioner_Cartridge_Body"),
        *th.poly_z_cmds("Tensioner_M5HexTrap_Top", m5_hex_pts, 18.3, 22.5, radii=0.0, op="cut", target="Tensioner_Cartridge_Body"),
        *th.cyl_z_cmds("Tensioner_M5CB_Bot", 0.0, 0.0, 8.6, -0.5, 1.5, op="cut", target="Tensioner_Cartridge_Body"),
        *th.cyl_x_cmds("Tensioner_M3Insert", -10.5, -4.0, 12.0, 11.0, c.M3_INSERT, op="cut", target="Tensioner_Cartridge_Body"),
        *th.cyl_x_cmds("Tensioner_M3Relief", -4.2, 1.5, 12.0, 11.0, c.M3_CLEAR, op="cut", target="Tensioner_Cartridge_Body"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_lgantry_box_v5() -> Path:
    """01_lgantry_box_q1.sc — Rev 6.0 MONOLITHIC PAHT-CF L-Gantry (`-16` printed parts & `-40` M4 bolts eliminated!):
      - Integrates BOTH NEMA-17 XY Motor Decks (North `Z=55.1..71.0`, East `Z=167.0..182.9`) + BOTH Closed-Bottom
        Captive GT2 Tensioner C-Channels (North `Z=51.8..76.8`, East `Z=161.2..186.2` w/ elongated `Ø10.0 mm` M5 slide
        slots so the orange tensioner cartridges are 100% trapped vertically while sliding `4.0+ mm`!).
      - TRUE Onshape-`Lighten` Warren-Truss skeletonization filling BOTH `23 mm` outer walls (`R2.8` corners, `R1.4`
        inner floor fillets, `0.5 mm` outer rim chamfers!).
      - Clean rounded-rectangle rear motor tool windows (`R4.0` corners -> ZERO jagged 45° V-gable blade edges!).
      - Generous fillets & chamfers across every outer edge, deck corner, Omron boss, and hardstop!
    """
    out = c.PARTS_DIR / "01_lgantry_box_q1.sc"
    z_bot, z_top = 71.0, 167.0
    z_mid = 119.0
    c_cut = 2.0 * c.CORNER_LG_CHAMFER_XY - c.WALL_OUT  # 229.88 mm

    lg_outer_pts = [
        (0.6, c.WALL_IN),
        (c.WALL_IN, c.WALL_IN),
        (c.WALL_IN, 0.6),
        (c.WALL_OUT, 0.6),
        (c.WALL_OUT, c_cut),
        (c_cut, c.WALL_OUT),
        (0.6, c.WALL_OUT),
    ]
    lg_outer_radii = [1.0, 4.5, 1.0, 1.5, 3.5, 3.5, 1.5]

    # Rev 7.5 Direct-Tapped Every-Other-Hole Outer MGN9H-200 Rails (keeps BOTH ends i=0 & i=9 -> 6 bolts/rail -> -32 screws & -80 inserts!)
    mgn9_xs_blind = [14.0, 54.0, 94.0, 134.0]  # 11.4 mm blind tap (1.80 mm solid wall to 9.8 mm Warren pocket!)
    mgn9_xs_thru = [174.0, 194.0]              # 10.5 mm clean through-tap into empty rear motor tool window (3.50xD!)
    mgn9_n_blind_xz = [(x, 88.25) for x in mgn9_xs_blind]
    mgn9_e_blind_yz = [(y, 149.75) for y in mgn9_xs_blind]
    mgn9_n_thru_xz = [(x, 88.25) for x in mgn9_xs_thru]
    mgn9_e_thru_yz = [(y, 149.75) for y in mgn9_xs_thru]

    mgn12_n_xz = [(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]
    mgn12_e_yz = [(4.0, z_mid - 10.0), (24.0, z_mid - 10.0), (24.0, z_mid + 10.0), (4.0, z_mid + 10.0)]

    # Integrated NEMA-17 Motor Deck polygons (North Z=55.1..71.2, East Z=166.8..182.9 — ZERO bolted bracket seam!)
    mot_deck_n_xy = [
        (164.0, 209.0), (174.2, 209.0), (174.2, 184.5), (c.WALL_OUT, 184.5),
        (c.WALL_OUT, c_cut), (c_cut, c.WALL_OUT), (164.0, 232.0),
    ]
    mot_deck_radii = [3.0, 3.0, 3.0, 3.0, 3.5, 3.5, 3.0]  # deck, pier and wall share one outer face and one corner
    mot_deck_e_xy = [(y, x) for (x, y) in mot_deck_n_xy]
    # The pier that carries each deck follows the deck's outline, so every round runs from the deck down to the wall.
    # Its inner face lines up with the tool window's edge (214.5). At 216.5 the window left a 2 mm sliver standing.
    mot_pier_n_xy = [
        (164.0, 219.5), (214.5, 219.5), (214.5, 189.0), (c.WALL_OUT, 189.0), (c.WALL_OUT, c_cut), (c_cut, c.WALL_OUT), (164.0, 232.0),
    ]
    mot_pier_e_xy = [(y, x) for (x, y) in mot_pier_n_xy]
    # Across the corner (u) and up (z - z_mid): full 36 mm width for the tab's four screws, then 45 deg down to the wall corner
    flex_pad_uz = [(-5.0, -46.0), (5.0, -46.0), (18.0, -33.0), (18.0, 33.0), (5.0, 46.0), (-5.0, 46.0), (-18.0, 33.0), (-18.0, -33.0)]
    mot_pier_radii = [2.0, 0.0, 2.0, 2.0, 3.5, 3.5, 3.0]
    mx_m3 = [(c.MX_X + sx * 15.5, c.MX_Y + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]
    my_m3 = [(c.MY_X + sx * 15.5, c.MY_Y + sy * 15.5) for sx in (-1, 1) for sy in (-1, 1)]

    # Integrated Closed-Bottom Captive Tensioner Housing footprints (`Z=51.8..71.2` North; `Z=166.8..186.2` East!)
    # Includes a 2.7 mm solid bottom/top retaining floor w/ elongated Ø10.0 mm M5 slide slot -> cartridge CANNOT fall out!
    tens_n_xy = [(0.6, 194.5), (21.5, 194.5), (21.5, 223.8), (28.5, 223.8), (28.5, c.WALL_OUT), (0.6, c.WALL_OUT)]
    tens_e_xy = [(y, x) for (x, y) in tens_n_xy]
    tens_radii = [2.0, 2.0, 2.0, 2.0, 2.0, 1.5]  # R1.5 where it lines up with the wall's own R1.5 corner

    pom_z_seat = 156.5
    # Exact standard off-the-shelf T8x8 2-flat POM nut datasheet: Ø16.0 mm PCD (r=8.0), Ø22 OD / 16 mm across flats, barrel-UP!
    r_nut = 8.0 / math.sqrt(2.0)
    nut_n_m3 = [(c.LS_XY + sx * r_nut, c.LS_BACK + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    nut_e_m3 = [(c.LS_BACK + sx * r_nut, c.LS_XY + sy * r_nut) for sx in (-1, 1) for sy in (-1, 1)]
    omron_n_m2 = [(192.0, 107.5 - 3.25), (192.0, 107.5 + 3.25)]
    omron_e_m2 = [(192.0, 130.5 - 3.25), (192.0, 130.5 + 3.25)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_LGantry_Box_PACF_V6", parent="root", activate=True, grounded=True),

        # --- 1. MONOLITHIC 23 mm THICK x 96 mm TALL L-GANTRY TORSION SHELL + 45° NE FLEX-TAB PAD ---
        *th.poly_z_cmds("Q1_LGantry_Box", lg_outer_pts, z_bot, z_top, radii=lg_outer_radii, color=c.COL_ASA_MID),
        # The pad is drawn on its own 45 deg face so its ends can taper into the wall. Square ends left two 11 mm ledges.
        sc.cmd("construct.plane.three_points",
               a={"point": [c.CORNER_LG_CHAMFER_XY, c.CORNER_LG_CHAMFER_XY, z_mid]},
               b={"point": [c.CORNER_LG_CHAMFER_XY - 10.0 / math.sqrt(2.0), c.CORNER_LG_CHAMFER_XY + 10.0 / math.sqrt(2.0), z_mid]},
               c={"point": [c.CORNER_LG_CHAMFER_XY, c.CORNER_LG_CHAMFER_XY, z_mid + 10.0]},
               name="LG_FlexNE_Pl"),
        sc.cmd("sketch.create", plane="LG_FlexNE_Pl", name="Q1_LG_NEFlexPad_Sk"),
        *sc.rounded_polygon_cmds(flex_pad_uz, radii=[4.0, 4.0, 6.0, 6.0, 4.0, 4.0, 6.0, 6.0], constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="25.0000 mm", direction="negative", operation="join", targets=["Q1_LGantry_Box"], name="Q1_LG_NEFlexPad_Ext"),

        # --- 2. INTEGRATED MONOLITHIC XY MOTOR DECKS (North Z=55.1..71.2 & East Z=166.8..182.9 -> -8 parts & -24 M4 bolts!) ---
        *th.poly_z_cmds("Q1_LG_MotDeckN", mot_deck_n_xy, 55.1, 61.5, radii=mot_deck_radii, op="join", target="Q1_LGantry_Box"),
        # One L-shaped pier with the deck's own corner radii. Two square boxes left the deck's R3 corners hanging over square blocks.
        *th.poly_z_cmds("Q1_LG_MotPierN", mot_pier_n_xy, 61.0, z_bot + 0.5, radii=mot_pier_radii, op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_MotDeckE", mot_deck_e_xy, 176.5, 182.9, radii=mot_deck_radii, op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_MotPierE", mot_pier_e_xy, z_top - 0.5, 177.0, radii=mot_pier_radii, op="join", target="Q1_LGantry_Box"),

        # --- 3. INTEGRATED CLOSED-BOTTOM CAPTIVE TENSIONER C-CHANNELS (`-8` parts & `-16` M4 bolts! Zero hanging bolts!) ---
        *th.poly_z_cmds("Q1_LG_TensHsgN", tens_n_xy, 51.8, z_bot + 0.5, radii=tens_radii, op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_TensHsgE", tens_e_xy, z_top - 0.5, 186.2, radii=tens_radii, op="join", target="Q1_LGantry_Box"),
        # Extend the 2.5 mm bottom/top retention floors flush with housing side walls (ends cleanly at Y/X=223.8 -> 0 grazing crease!)
        *th.poly_z_cmds("Q1_LG_TensFloorExtN", [(12.0, 194.5), (26.0, 194.5), (26.0, 223.8), (12.0, 223.8)], 51.8, 54.3, radii=[0.0, 1.5, 0.0, 0.0], op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_TensFloorExtE", [(194.5, 12.0), (223.8, 12.0), (223.8, 26.0), (194.5, 26.0)], 183.7, 186.2, radii=[0.0, 0.0, 1.5, 0.0], op="join", target="Q1_LGantry_Box"),
        # Closed-bottom pocket stops at Z=54.3 (leaving 2.5 mm solid bottom retention floor Z=51.8..54.3!) + elongated M5 slide slot!
        *th.box_cmds("Q1_LG_TensCutN", 4.5, 26.5, c.MX_Y - 8.4, c.MX_Y + 16.3, 54.3, 76.8, op="cut", target="Q1_LGantry_Box"),
        *th.poly_z_cmds(
            "Q1_LG_TensSlotN",
            [(13.0, c.MX_Y - 5.1), (22.5, c.MX_Y - 5.1), (22.5, c.MX_Y + 5.1), (13.0, c.MX_Y + 5.1)],
            51.0, 55.0, radii=4.5, op="cut", target="Q1_LGantry_Box",
        ),
        # The button head sits only as deep as it needs, flush with the wall's end. That leaves 2.8 mm of plastic behind it, not 2.1.
        *th.cyl_x_cmds("Q1_LG_TensScrN", 1.0, 5.0, c.MX_Y + 12.0, c.Z_BELT_N_CTR, 3.25, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_x_cmds("Q1_LG_TensScrCBN", -0.5, 1.7, c.MX_Y + 12.0, c.Z_BELT_N_CTR, 5.8, op="cut", target="Q1_LGantry_Box"),
        # Symmetric East closed-top captive C-channel (2.5 mm solid top retaining cap Z=183.7..186.2 + elongated M5 slide slot!)
        *th.box_cmds("Q1_LG_TensCutE", c.MY_X - 8.4, c.MY_X + 16.3, 4.5, 26.5, 161.2, 183.7, op="cut", target="Q1_LGantry_Box"),
        *th.poly_z_cmds(
            "Q1_LG_TensSlotE",
            [(c.MY_X - 5.1, 13.0), (c.MY_X + 5.1, 13.0), (c.MY_X + 5.1, 22.5), (c.MY_X - 5.1, 22.5)],
            183.0, 187.0, radii=4.5, op="cut", target="Q1_LGantry_Box",
        ),
        *th.cyl_y_cmds("Q1_LG_TensScrE", c.MY_X + 12.0, c.Z_BELT_E_CTR, 1.0, 5.0, 3.25, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_y_cmds("Q1_LG_TensScrCBE", c.MY_X + 12.0, c.Z_BELT_E_CTR, -0.5, 1.7, 5.8, op="cut", target="Q1_LGantry_Box"),

        # --- 4. FILLETED OMRON D2F-L BOSSES + POSITIVE MGN9H HARD-STOP BUMPERS (`CRIT-02`!) ---
        *th.poly_z_cmds("Q1_LG_OmronBossN", [(187.0, 202.2), (196.0, 202.2), (196.0, c.WALL_IN + 1.0), (187.0, c.WALL_IN + 1.0)], 101.0, 114.0, radii=[1.5, 1.5, 0.0, 0.0], op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_OmronBossE", [(202.2, 187.0), (c.WALL_IN + 1.0, 187.0), (c.WALL_IN + 1.0, 196.0), (202.2, 196.0)], 124.0, 137.0, radii=[1.5, 0.0, 0.0, 1.5], op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_HardStopN", [(188.95, 199.5), (193.0, 199.5), (193.0, c.WALL_IN + 1.0), (188.95, c.WALL_IN + 1.0)], 93.2, 98.2, radii=[1.0, 1.0, 0.0, 0.0], op="join", target="Q1_LGantry_Box"),
        *th.poly_z_cmds("Q1_LG_HardStopE", [(199.5, 188.95), (c.WALL_IN + 1.0, 188.95), (c.WALL_IN + 1.0, 193.0), (199.5, 193.0)], 139.8, 144.8, radii=[1.0, 0.0, 0.0, 1.0], op="join", target="Q1_LGantry_Box"),

        # --- 5. CLEAN ROUNDED-RECTANGLE MOTOR TOOL WINDOWS (ZERO 45° V-Gable Blade Edges!), PILOTS & PULLEY HUB POCKETS ---
        # Stepped Ø23.0 motor pilot ONLY inside 6.4 mm motor deck + Ø18.6 pulley bore inside bay -> 2.70 mm solid wall to MotToolWin backplane (0 thin wall!)
        *th.cyl_z_cmds("Q1_LG_MotPilotX", c.MX_X, c.MX_Y, 23.0, 54.0, 61.6, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_MotPulleyX", c.MX_X, c.MX_Y, 18.6, 61.5, 78.5, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_MotM3X", mx_m3, c.M3_CLEAR, 54.0, 63.0, target="Q1_LGantry_Box"),
        *th.cyl_y_cmds("Q1_LG_MotGrubPortX", c.MX_X, 71.2, 190.0, c.MX_Y, 4.5, op="cut", target="Q1_LGantry_Box"),
        *th.poly_y_cmds(
            "Q1_LG_MotToolWinX",
            [(175.0, 61.5), (c.MX_X + 20.5, 61.5), (c.MX_X + 20.5, 102.0), (177.2, 102.0), (177.2, 76.0), (175.0, 74.0)],
            219.5, c.WALL_OUT + 14.0, radii=[0.0, 0.0, 4.5, 4.5, 1.5, 1.5], op="cut", target="Q1_LGantry_Box",
        ),
        # Roots of the two columns that carry the deck. These come after the window: made before it, the cut left them as thin fins.
        sc.fillet_edges([[169.0, 219.5, 61.5], [214.5, 204.0, 61.5], [169.0, 219.5, z_bot], [214.5, 200.0, z_bot]], 1.5, body="Q1_LGantry_Box", tangent_chain=True, corner="rolling", name="LG_DeckRootFilN"),
        sc.fillet_edges([[195.0, 219.5, 102.0]], 1.5, body="Q1_LGantry_Box", tangent_chain=True, corner="rolling", name="LG_ToolWinX_FlFil"),
        *th.multi_hole_z_cmds("Q1_LG_MotRearDrvX", [(c.MX_X - 15.5, c.MX_Y + 15.5), (c.MX_X + 15.5, c.MX_Y + 15.5)], 6.2, 61.5, z_top + 1.0, target="Q1_LGantry_Box"),
        # Clean open-sided rounded U-notch driver clearance (eliminates 0.81 mm thin lip, 12.3 mm knife-edge & HOLE_BREACHED!)
        *th.poly_z_cmds(
            "Q1_LG_MotCornerDrvX",
            [(c.MX_X + 11.5, c.MX_Y - 18.9), (c.MX_X + 18.9, c.MX_Y - 18.9),
             (c.MX_X + 18.9, c.MX_Y - 12.1), (c.MX_X + 11.5, c.MX_Y - 12.1)],
            61.6, 115.0, radii=[0.0, 3.3, 3.3, 0.0], op="cut", target="Q1_LGantry_Box",
        ),

        *th.cyl_z_cmds("Q1_LG_MotPilotY", c.MY_X, c.MY_Y, 23.0, 176.4, 184.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_MotPulleyY", c.MY_X, c.MY_Y, 18.6, 159.5, 176.5, op="cut", target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_MotM3Y", my_m3, c.M3_CLEAR, 175.0, 184.0, target="Q1_LGantry_Box"),
        *th.cyl_x_cmds("Q1_LG_MotGrubPortY", 190.0, c.MY_X, c.MY_Y, 166.8, 4.5, op="cut", target="Q1_LGantry_Box"),
        *th.poly_x_cmds(
            "Q1_LG_MotToolWinY",
            [(177.2, 136.0), (c.MY_Y + 20.5, 136.0), (c.MY_Y + 20.5, 176.5), (175.0, 176.5), (175.0, 164.0), (177.2, 162.0)],
            219.5, c.WALL_OUT + 14.0, radii=[4.5, 4.5, 0.0, 0.0, 1.5, 1.5], op="cut", target="Q1_LGantry_Box",
        ),
        sc.fillet_edges([[219.5, 169.0, 176.5], [204.0, 214.5, 176.5], [219.5, 169.0, z_top], [200.0, 214.5, z_top]], 1.5, body="Q1_LGantry_Box", tangent_chain=True, corner="rolling", name="LG_DeckRootFilE"),
        sc.fillet_edges([[219.5, 195.0, 136.0]], 1.5, body="Q1_LGantry_Box", tangent_chain=True, corner="rolling", name="LG_ToolWinY_FlFil"),
        *th.multi_hole_z_cmds("Q1_LG_MotRearDrvY", [(c.MY_X + 15.5, c.MY_Y - 15.5), (c.MY_X + 15.5, c.MY_Y + 15.5)], 6.2, z_bot - 1.0, 176.5, target="Q1_LGantry_Box"),
        *th.poly_z_cmds(
            "Q1_LG_MotCornerDrvY",
            [(c.MY_X - 18.9, c.MY_Y + 11.5), (c.MY_X - 12.1, c.MY_Y + 11.5),
             (c.MY_X - 12.1, c.MY_Y + 18.9), (c.MY_X - 18.9, c.MY_Y + 18.9)],
            123.0, 176.4, radii=[0.0, 0.0, 3.3, 3.3], op="cut", target="Q1_LGantry_Box",
        ),

        # --- 6. TRUE FULL-EDGE BALANCED ONSHAPE-`LIGHTEN` WARREN TRUSS ON NORTH & EAST 23 mm WALLS (Rev 7.5 direct-tap depth = 9.8 mm!) ---
        # Three near-equal triangles. Two bays gave five thin ones with 15 mm-wide slivers at the ends, for the same weight and stiffness.
        # Symmetrical borders: +8.6 mm from POM-nut boss (X=64.0), +9.5 mm solid pier before motor window (X=164.0),
        # 8.0 mm uniform top/bottom chords (Z=79.0..159.0), 9.8 mm depth -> 13.2 mm solid wall behind direct-tapped MGN9H (+1.80 mm wall past 11.4 mm bore)!
        *lighten_warren_bay_cmds(
            "LG_LightenN", "XZ", c.WALL_OUT, 64.0, 164.0, 79.0, 159.0, 9.8,
            target_body="Q1_LGantry_Box", n_bays=1, strut_w=9.0, corner_r=6.0,
            floor_r=2.0, rim_chamfer=0.60, direction="negative", flip_v=True,
        ),
        *lighten_warren_bay_cmds(
            "LG_LightenE", "YZ", c.WALL_OUT, 64.0, 164.0, 79.0, 159.0, 9.8,
            target_body="Q1_LGantry_Box", n_bays=1, strut_w=9.0, corner_r=6.0,
            floor_r=2.0, rim_chamfer=0.60, direction="negative", flip_v=False,
        ),

        # --- 6B. REV 7.5 INTEGRAL ZIP-TIE ANCHOR SLOTS FOR MOVING XY MOTORS & OMRON ENDSTOPS (4x ZERO-SUPPORT SADDLES!) ---
        # Captures H-Q-STEP-XY & H-Q-ENDSTOP cleanly along outer L-gantry walls to the NE Z-Flex loop takeoff!
        # North outer face (Y=227.5..232.0): X=166..170.5 @ Z=75 (near Motor_X) + X=202..206.2 @ Z=118 (corner Z-flex takeoff, clear of NEFlexPad!)
        *th.box_cmds("LG_ZipN_MotX_A", 166.5, 170.5, c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 72.5, 76.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipN_MotX_B", 166.5, 170.5, c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 81.0, 85.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipN_MotX_Br", 166.5, 170.5, c.WALL_OUT - 3.6, c.WALL_OUT - 1.6, 72.5, 85.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipN_Flex_A", 202.0, 206.2, c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 113.0, 117.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipN_Flex_B", 202.0, 206.2, c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 121.5, 125.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipN_Flex_Br", 202.0, 206.2, c.WALL_OUT - 3.6, c.WALL_OUT - 1.6, 113.0, 125.5, op="cut", target="Q1_LGantry_Box"),
        # East outer face (X=227.5..232.0): Y=166.5..170.5 @ Z=156 (near Motor_Y) + Y=202..206.2 @ Z=118 (SOLID PAHT-CF wall +10.5 mm below MotToolWinY & +13.3 mm clear of NEFlexPad!)
        *th.box_cmds("LG_ZipE_MotY_A", c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 166.5, 170.5, 153.0, 157.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipE_MotY_B", c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 166.5, 170.5, 161.5, 165.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipE_MotY_Br", c.WALL_OUT - 3.6, c.WALL_OUT - 1.6, 166.5, 170.5, 153.0, 165.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipE_Flex_A", c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 202.0, 206.2, 113.0, 117.0, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipE_Flex_B", c.WALL_OUT - 3.6, c.WALL_OUT + 0.5, 202.0, 206.2, 121.5, 125.5, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("LG_ZipE_Flex_Br", c.WALL_OUT - 3.6, c.WALL_OUT - 1.6, 202.0, 206.2, 113.0, 125.5, op="cut", target="Q1_LGantry_Box"),

        # --- 7. REAL FASTENER ARRAYS (Direct-Tap Every-Other-Hole MGN9H, MGN12H, 45° FLEX-TAB, RECESSED POM NUTS, OMRON M2) ---
        # 10.6 mm blind tap bore (Y=209..219.6) -> 9.0 mm (3.0xD) M3x12 engagement + 1.6 mm swarf pocket + >= 1.55 mm solid wall to MotRearDrv!
        *th.multi_hole_y_cmds("Q1_LG_MGN9N_TapBlind", c.WALL_IN - 0.5, c.WALL_IN + 10.6, mgn9_n_blind_xz, c.M3_TAP_PLASTIC, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_MGN9N_TapThru",  c.WALL_IN - 0.5, 220.2, mgn9_n_thru_xz, c.M3_TAP_PLASTIC, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN9E_TapBlind", c.WALL_IN - 0.5, c.WALL_IN + 10.6, mgn9_e_blind_yz, c.M3_TAP_PLASTIC, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN9E_TapThru",  c.WALL_IN - 0.5, 220.2, mgn9_e_thru_yz, c.M3_TAP_PLASTIC, target="Q1_LGantry_Box"),
        # Slots, 1 mm longer than wide. The two rails are 308 mm apart and the prints can shrink differently by 0.4 mm
        *[q for i, (u, w) in enumerate(mgn12_n_xz) for q in th.box_cmds(f"Q1_LG_MGN12N_Slot{i}", u - 0.5, u + 0.5, c.WALL_IN - 0.5, c.WALL_OUT + 1.0, w - 1.7, w + 1.7, op="cut", target="Q1_LGantry_Box")],
        *th.multi_hole_y_cmds("Q1_LG_MGN12N_ClearA", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, [(u - 0.5, w) for u, w in mgn12_n_xz], c.M3_CLEAR, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_MGN12N_ClearB", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, [(u + 0.5, w) for u, w in mgn12_n_xz], c.M3_CLEAR, target="Q1_LGantry_Box"),
        # The head recess is a slot too, or the head would stop the screw from moving
        *[q for i, (u, w) in enumerate(mgn12_n_xz) for q in th.box_cmds(f"Q1_LG_MGN12N_HeadSlot{i}", u - 0.5, u + 0.5, c.WALL_IN - 0.5, c.WALL_OUT - 7.0, w - 2.9, w + 2.9, op="cut", target="Q1_LGantry_Box")],
        *[q for k, d in enumerate((-0.5, 0.5)) for q in th.multi_hole_y_cmds(f"Q1_LG_MGN12N_CB{k}", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, [(u + d, w) for u, w in mgn12_n_xz], 5.8, target="Q1_LGantry_Box")],
        *th.box_cmds("Q1_LG_MGN12N_CBSlot0", 0.0, 4.0, c.WALL_IN - 0.5, c.WALL_OUT - 7.0, z_mid - 12.9, z_mid - 7.1, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_MGN12N_CBSlot1", 0.0, 4.0, c.WALL_IN - 0.5, c.WALL_OUT - 7.0, z_mid + 7.1, z_mid + 12.9, op="cut", target="Q1_LGantry_Box"),
        *[q for i, (u, w) in enumerate(mgn12_e_yz) for q in th.box_cmds(f"Q1_LG_MGN12E_Slot{i}", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, u - 0.5, u + 0.5, w - 1.7, w + 1.7, op="cut", target="Q1_LGantry_Box")],
        *th.multi_hole_x_cmds("Q1_LG_MGN12E_ClearA", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, [(u - 0.5, w) for u, w in mgn12_e_yz], c.M3_CLEAR, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_MGN12E_ClearB", c.WALL_IN - 0.5, c.WALL_OUT + 1.0, [(u + 0.5, w) for u, w in mgn12_e_yz], c.M3_CLEAR, target="Q1_LGantry_Box"),
        *[q for i, (u, w) in enumerate(mgn12_e_yz) for q in th.box_cmds(f"Q1_LG_MGN12E_HeadSlot{i}", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, u - 0.5, u + 0.5, w - 2.9, w + 2.9, op="cut", target="Q1_LGantry_Box")],
        *[q for k, d in enumerate((-0.5, 0.5)) for q in th.multi_hole_x_cmds(f"Q1_LG_MGN12E_CB{k}", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, [(u + d, w) for u, w in mgn12_e_yz], 5.8, target="Q1_LGantry_Box")],
        *th.box_cmds("Q1_LG_MGN12E_CBSlot0", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, 0.0, 4.0, z_mid - 12.9, z_mid - 7.1, op="cut", target="Q1_LGantry_Box"),
        *th.box_cmds("Q1_LG_MGN12E_CBSlot1", c.WALL_IN - 0.5, c.WALL_OUT - 7.0, 0.0, 4.0, z_mid + 7.1, z_mid + 12.9, op="cut", target="Q1_LGantry_Box"),
        sc.cmd("sketch.create", plane="LG_FlexNE_Pl", name="LG_FlexNE_Sk"),
        *[sc.dim_circle([u, v], c.M3_INSERT) for (u, v) in [(-10.0, -27.0), (10.0, -27.0), (10.0, 27.0), (-10.0, 27.0)]],
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="7.5000 mm", direction="negative", operation="cut", targets=["Q1_LGantry_Box"], name="LG_FlexNE_Ins"),
        sc.cmd("sketch.create", plane="LG_FlexNE_Pl", name="LG_FlexNE_HeadClrSk"),
        *sc.rounded_polygon_cmds([(-14.5, -15.5), (14.5, -15.5), (14.5, 15.5), (-14.5, 15.5)], radii=2.5, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance="4.5000 mm", direction="negative", operation="cut", targets=["Q1_LGantry_Box"], name="LG_FlexNE_HeadClr"),
        *th.cyl_z_cmds("Q1_LG_LeadBoreN", c.LS_XY, c.LS_BACK, 9.2, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.cyl_z_cmds("Q1_LG_LeadBoreE", c.LS_BACK, c.LS_XY, 9.2, z_bot - 1.0, z_top + 1.0, op="cut", target="Q1_LGantry_Box"),
        *th.poly_z_cmds(
            "Q1_LG_POMRecessN",
            [(c.LS_XY - 11.4, c.LS_BACK - 8.4), (c.LS_XY + 11.4, c.LS_BACK - 8.4),
             (c.LS_XY + 11.4, c.LS_BACK + 8.4), (c.LS_XY - 11.4, c.LS_BACK + 8.4)],
            pom_z_seat, z_top + 1.0, radii=4.5, op="cut", target="Q1_LGantry_Box",
        ),
        *th.poly_z_cmds(
            "Q1_LG_POMRecessE",
            [(c.LS_BACK - 8.4, c.LS_XY - 11.4), (c.LS_BACK + 8.4, c.LS_XY - 11.4),
             (c.LS_BACK + 8.4, c.LS_XY + 11.4), (c.LS_BACK - 8.4, c.LS_XY + 11.4)],
            pom_z_seat, z_top + 1.0, radii=4.5, op="cut", target="Q1_LGantry_Box",
        ),
        # 4x Ø2.85 mm direct-tap PAHT-CF M3 bores on exact Ø16.0 mm POM nut PCD (leaves 1.98 mm solid wall to Ø9.2 leadscrew bore!)
        *th.multi_hole_z_cmds("Q1_LG_NutM3N", nut_n_m3, 2.85, pom_z_seat - 8.0, pom_z_seat + 1.0, target="Q1_LGantry_Box"),
        *th.multi_hole_z_cmds("Q1_LG_NutM3E", nut_e_m3, 2.85, pom_z_seat - 8.0, pom_z_seat + 1.0, target="Q1_LGantry_Box"),
        *th.multi_hole_y_cmds("Q1_LG_OmronN_M2", 201.8, 208.5, omron_n_m2, c.M2_PILOT, target="Q1_LGantry_Box"),
        *th.multi_hole_x_cmds("Q1_LG_OmronE_M2", 201.8, 208.5, omron_e_m2, c.M2_PILOT, target="Q1_LGantry_Box"),
        # Crisp 0.50 mm chamfer on bottom & rolling R1.0 mm fillets on top perimeter of L-gantry!
        sc.chamfer_edges([[120.0, c.WALL_OUT, z_bot], [120.0, c.WALL_IN, z_bot]], 0.50, body="Q1_LGantry_Box", tangent_chain=True, name="LG_BotCh"),
        sc.fillet_edges([[120.0, c.WALL_OUT, z_top], [120.0, c.WALL_IN, z_top]], 1.00, body="Q1_LGantry_Box", tangent_chain=True, name="LG_TopFil"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_and_verify_lgantry() -> None:
    print("=== Building & Auditing Rev 6.0 Monolithic Onshape-Lighten L-Gantry & Captive Tensioner ===")
    p_tens = build_belt_tensioner_v5()
    p_lg = build_lgantry_box_v5()
    for p in (p_tens, p_lg):
        r_sk = subprocess.run([str(AGCAD_SKETCH_EXE), str(p)], capture_output=True, text=True)
        print(f"  SKETCH {p.name}: {r_sk.stdout.strip().splitlines()[-1] if r_sk.stdout.strip() else r_sk.stderr.strip()}")
    sc.snapshot_cad(p_lg, c.RENDERS_DIR / "v6_part_lgantry.png", view="iso", width=1500, height=1000, quality="ultra")
    sc.snapshot_cad(p_lg, c.RENDERS_DIR / "v6_lgantry_tens_close.png",
                    camera={"target": [18.0, 210.0, 62.0], "yaw": -2.2, "pitch": -0.35, "distance": 75.0}, width=1200, height=900, quality="ultra")
    print("Rendered v6_part_lgantry.png & v6_lgantry_tens_close.png!")


if __name__ == "__main__":
    build_and_verify_lgantry()
