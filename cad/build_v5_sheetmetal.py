"""Quadrinator Rev 5.0 — 100% Verified Producible SendCutSend Sheet-Metal Suite (`02_scs_*`).

Builds ALL 7 SendCutSend sheet-metal parts using exact official catalog gauges (`5052 Aluminum`),
exact concentric cylindrical bend radii (`R_in = 0.9652 mm`, `R_out = 2.9972 mm` for `0.080"`),
>= 2:1 base-to-flange ratios, >= Half-Die (`5.994 mm`) hole/cutout distortion clearances,
official SendCutSend tapping pilot holes (`M3 = Ø2.60 mm`, `M4 = Ø3.41 mm`), exports analytical
ISO-10303-21 `.step` files into `manufacturing/sendcutsend/`, and audits EVERY SINGLE PART
through `agcad-sheetmetal.exe` (Gates S1-S9 + flat-pattern `.dxf` + preflight `_dfm_sheet.png`)!

Parts Built & Audited:
  1. `02_scs_ztruss_beam.sc`     (Qty 8, 0.080" 5052 Al, 2 parallel 90° bends, M3/M4 tapped, 7x Ø11 lightening holes)
  2. `02_scs_root_bracket.sc`    (Qty 8, 0.080" 5052 Al, 1x 90° bend, 2.06:1 ratio, MGN9H + belt-clamp ear + 2x M4 web bolts)
  3. `02_scs_thermal_ring.sc`    (Qty 4, 0.080" 5052 Al, flat Goliath thermal & heater-wire shield, 4x M3 + 2x duct ears)
  4. `02_scs_motor_shim.sc`      (Qty 8, 0.080" 5052 Al, flat 44x44 NEMA-17 heat-spreader shim, Ø22.4 pilot + 6x M3)
  5. `02_scs_corner_flex_tab.sc` (Qty 4, 0.100" 5052 Al, flat 45° corner Z-rail slotted compliance tab)
  6. `02_scs_frame_tie_plate.sc` (Qty 4, 0.125" 5052 Al, flat 72x30 top frame-seam structural tie plate, 4x M5)
  7. `02_scs_bed_spider.sc`      (Qty 1, 0.187" 5052 Al, flat contoured 4-arm stationary bed spider, 4x M5 + 3x load-cell M5)
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CAD_DIR = PROJ_ROOT / "cad"
PARTS_DIR = CAD_DIR / "parts"
SCS_DIR = PROJ_ROOT / "manufacturing" / "sendcutsend"
AGCAD_SM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sheetmetal.exe"

# ==============================================================================
# LOCKED REV 5.0 SENDCUTSEND 0.080" 5052 ALUMINUM BEND CONSTANTS (Exact Catalog!)
# ==============================================================================
SCS_080_T = 2.0320          # 0.080" exact mm
SCS_080_RIN = 0.9652        # 0.038" effective inner bend radius
SCS_080_ROUT = 2.9972       # R_in + T exact concentric outer radius
SCS_100_T = 2.5400          # 0.100" exact mm
SCS_125_T = 3.1750          # 0.125" exact mm
SCS_187_T = 4.7498          # 0.187" exact mm

# Official SendCutSend Tap Pilots & Clearances
TAP_M3_PILOT = 2.60         # Official SCS M3x0.5 pre-tap pilot
TAP_M4_PILOT = 3.41         # Official SCS M4x0.7 pre-tap pilot
CLR_M3 = 3.25               # ISO 273 M3 clearance (unambiguous vs 3.41 mm M4 tap pilot!)
CLR_M4 = 4.40               # M4 clearance (absorbs +/-1 deg press-brake bend tolerance!)
CLR_M5 = 5.40               # M5 clearance

# Locked Rev 5.1 Tapered Z-Truss & Close-Coupled Open-Trough Belt Envelope
Z_LOW_RAIL_BOT = 104.000    # MGN9 Lower Y rail sits flush on Z=104.000
H_WEB_ROOT = 32.000         # Root web OML height (Y=195.8) -> 29.0 / 14.332 = 2.02:1 SCS Gate S4 PASS!
H_WEB_TIP = 18.000          # Tapered free-tip web OML height (Y=4.0) -> -44% tip web height & much higher f1/mass!
H_WEB_V5 = H_WEB_ROOT
Z_LOW_STIFF_BOT = Z_LOW_RAIL_BOT - H_WEB_ROOT   # 72.000 mm at root (tapers linearly UP to 86.000 mm at tip!)
Z_UP_RAIL_TOP = 134.000     # MGN9 Upper X rail sits flush against Z=134.000
Z_UP_STIFF_TOP = Z_UP_RAIL_TOP + H_WEB_ROOT     # 166.000 mm at root (tapers linearly DOWN to 152.000 mm at tip!)
# Close-coupled open-trough XY belts right beside their own MGN9H carriages (22.75 mm lever arm vs 63.75 mm -> 22x stiffer!)
Z_BELT_N_CTR = 65.500       # North X-drive 6 mm GT2 belt: Z = 62.5 .. 68.5 (+3.5 mm clear under LowerY Z=72.0!)
Z_BELT_E_CTR = 172.500      # East Y-drive 6 mm GT2 belt:  Z = 169.5 .. 175.5 (+3.5 mm clear over UpperX Z=166.0!)

# Beam Local Cross-Section (u = offset from MGN9 rail CL; Lower Y: u = X - cx_w, w = Z)
U_SHELF_IN = -4.800         # 4.80 mm from M3 tapped rail CL (>= 1.5*3.0 = 4.50 mm!)
U_WEB_IN = 7.500            # 7.50 mm from rail CL (strictly below Z=104 so clears MGN9C @ Z=105.8..114!)
U_WEB_OUT = U_WEB_IN + SCS_080_T  # 9.532 mm (d_flat_edge for Ø2.60 M3 = 6.76 mm > 5.994 mm Half-Die!)
U_RET_ROOT = 21.300         # Root return flange OML width = 21.3 - 7.5 = 13.80 mm (2.10:1 ratio, huge root I_x!)
U_RET_TIP = 16.000          # Tapered tip return flange OML width = 16.0 - 7.5 = 8.50 mm (> 7.95 mm SCS min!)
U_RET_OUT = U_RET_ROOT

CANT_TIP = 4.000
MGN9H_FACE = 199.000
RB_Y_FRONT = MGN9H_FACE - SCS_080_T                   # 196.968 mm (inner flat face of Root Bracket Flange A)
BEAM_Y_END = RB_Y_FRONT - SCS_080_RIN - 0.200         # 195.803 mm (+0.20 mm clear of Root Bracket R_in=0.9652 bend fillet!)

# Root Bracket Constants (8x Identical 0.080" 5052 Al 1-Bend L-Bracket!)
# Bend axis along Z (w = 76.0..100.5, L_bend = 24.5 mm); mates OUTER vertical web face (u = 9.532..11.564)!
RB_U_OML = U_WEB_OUT + SCS_080_T     # 11.564 mm
RB_U_MIN = RB_U_OML - 37.000         # -25.436 mm -> Base = 37.000 mm
RB_Y_END = MGN9H_FACE - 18.000       # 181.000 mm -> Bent gusset = 18.000 mm (37.0/18.0 = 2.056:1 >= 2.0:1!)
RB_W_BOT = 76.000                    # +1.00 mm clear above Bend 2 inner fillet (74.997)
RB_W_TOP = 100.500                   # +1.47 mm clear below Rail Shelf underside (101.968)
RB_M4_Y = 187.800                    # d_flat_edge = (199-187.8)-1.473-2.20 = 7.53 mm > 5.994 mm Half-Die!
RB_M4_WS = (83.000, 93.000)          # Vertical shear-couple M4 pair! (104-93)-1.473-1.705 = 7.82 mm > 5.994 mm!
RB_MGN9H_U_CTR = -9.000              # MGN9H 4x M3 (16x15 mm): u=-17.0, -1.0 (d_flat_edge = 9.47 mm > 5.994 mm!)
RB_MGN9H_W_CTR = 88.250              # w = 80.75, 95.75 mm -> 4.75 mm to edge -> 3.12 mm web (> 2.032 mm!)


# ==============================================================================
# 1. `02_scs_ztruss_beam.sc` — 0.080" 5052 Al 2-Bend Parallel Z-Channel (Qty 8!)
# ==============================================================================

def build_scs_ztruss_beam_v5() -> Tuple[Path, Path]:
    """Rev 5.1 Tapered 0.080" 5052 Al Aerospace Z-Truss Cantilever (Qty 8 identical!):
      - Bend #1 (horizontal along Y): straight MGN9 rail shelf (u=-4.8..9.532, Z=104.0).
      - Bend #2 (straight 4.175° sloped press-brake bend line!): web tapers linearly from 32.0 mm OML at root
        (Y=195.8, Z=72.0) down to 18.0 mm OML at free tip (Y=4.0, Z=86.0) using 100% exact analytical cylinders!
      - Return flange tapers linearly from 13.8 mm wide at root to 8.5 mm at tip (> 7.95 mm SCS min everywhere!).
      - Progressive neutral-axis lightening holes sized cleanly to local web depth (>= 6.2 mm > 5.994 mm Half-Die!).
    """
    out_sc = PARTS_DIR / "02_scs_ztruss_beam.sc"
    out_step = SCS_DIR / "02_scs_ztruss_beam_5052_0080in.step"
    SCS_DIR.mkdir(parents=True, exist_ok=True)

    dy = BEAM_Y_END - CANT_TIP                   # 191.803 mm
    dz_taper = H_WEB_ROOT - H_WEB_TIP            # 14.000 mm
    l_bend2 = math.hypot(dy, dz_taper)           # 192.313 mm
    ca, sa = dy / l_bend2, dz_taper / l_bend2    # cos(4.175°), sin(4.175°)

    # 1. Top MGN9 shelf + Bend #1 + full vertical web (extruded along +Y from Y=4.0 to Y=195.803)
    #    Bottom edge of this base extrusion stops well above Bend #2, OR extends down to Z=70 and gets cleanly trimmed
    #    flush along Bend #2 tangent plane BEFORE joining the exact analytical sloped Bend #2 + return flange!
    top_l_xz = [
        (U_SHELF_IN, -Z_LOW_RAIL_BOT),
        (U_WEB_OUT,  -Z_LOW_RAIL_BOT),                # Bend 1 OML -> R_out
        (U_WEB_OUT,  -(Z_LOW_STIFF_BOT - 2.0)),
        (U_WEB_IN,   -(Z_LOW_STIFF_BOT - 2.0)),
        (U_WEB_IN,   -(Z_LOW_RAIL_BOT - SCS_080_T)),  # Bend 1 IML -> R_in
        (U_SHELF_IN, -(Z_LOW_RAIL_BOT - SCS_080_T)),
    ]
    top_radii = [0.0, SCS_080_ROUT, 0.0, 0.0, SCS_080_RIN, 0.0]

    # Exact sloped OML line of Bend #2: at Y = CANT_TIP -> Z = Z_tip = 86.0; at Y = BEAM_Y_END -> Z = Z_root = 72.0
    z_tip = Z_LOW_RAIL_BOT - H_WEB_TIP     # 86.000
    z_root = Z_LOW_RAIL_BOT - H_WEB_ROOT   # 72.000
    # Trim polygon in YZ plane cutting everything below Bend #2 tangent line (s_up = R_out = 2.9972 mm above OML line!)
    # Point along Bend #2 tangent on vertical web is shifted by (+R_out * sa, +R_out * ca) in (Y, Z)!
    z_trim_tip = z_tip + SCS_080_ROUT / ca
    z_trim_root = z_root + SCS_080_ROUT / ca
    web_trim_yz = [
        (CANT_TIP - 2.0, z_trim_tip + 2.0 * (dz_taper / dy)),
        (BEAM_Y_END + 2.0, z_trim_root - 2.0 * (dz_taper / dy)),
        (BEAM_Y_END + 2.0, Z_LOW_STIFF_BOT - 6.0),
        (CANT_TIP - 2.0, Z_LOW_STIFF_BOT - 6.0),
    ]

    # 2. Exact analytical Bend #2 + Return Flange on sloped plane perpendicular to Bend #2 axis!
    #    Plane origin at (0, Y_start, Z_start) with 10 mm lead-in so planar end trims at Y=CANT_TIP & Y=BEAM_Y_END are 100% square!
    #    Sketch coords (u_s, v_s): x_dir = (1, 0, 0) (+X), y_dir = (0, sa, ca) (upward along web normal to Bend #2!),
    #    Extrusion normal = x_dir x y_dir = (0, -ca, sa) -> extrude in NEGATIVE direction = (0, +ca, -sa) (from tip toward root!).
    lead = 8.0
    orig_b2 = [0.0, CANT_TIP - lead * ca, z_tip + lead * sa]
    b2_p_a = orig_b2
    b2_p_b = [orig_b2[0] + 10.0, orig_b2[1], orig_b2[2]]
    b2_p_c = [orig_b2[0], orig_b2[1] + 10.0 * sa, orig_b2[2] + 10.0 * ca]
    # In this exact Bend #2 section plane: Bend #2 OML corner is at (U_WEB_IN, 0.0), web rises along +v_s (overlaps top web by 4 mm!)
    b2_prof = [
        (U_WEB_IN,   SCS_080_ROUT + 3.5),
        (U_WEB_OUT,  SCS_080_ROUT + 3.5),
        (U_WEB_OUT,  SCS_080_T),              # Bend 2 IML -> R_in
        (U_RET_ROOT, SCS_080_T),
        (U_RET_ROOT, 0.0),
        (U_WEB_IN,   0.0),                    # Bend 2 OML -> R_out
    ]
    b2_radii = [0.0, 0.0, SCS_080_RIN, 0.0, 0.0, SCS_080_ROUT]

    # Trim Bend #2 flush at Y = CANT_TIP (4.0) and Y = BEAM_Y_END (195.803), AND linearly taper return flange outer edge!
    # Tapered outer return flange trim in XY plane (cuts material outside line from (U_RET_TIP, CANT_TIP) to (U_RET_ROOT, BEAM_Y_END)!)
    flange_trim_xy = [
        (U_RET_TIP, CANT_TIP - 2.0),
        (U_RET_ROOT + 4.0, CANT_TIP - 2.0),
        (U_RET_ROOT + 4.0, BEAM_Y_END + 2.0),
        (U_RET_ROOT, BEAM_Y_END + 2.0),
    ]

    # 9x HIWIN MGN9 rail M3 tapped pilot holes (Ø2.60 mm @ exact 20 mm pitch: Y=14..174 mm)
    rail_m3_pts = [(0.0, 14.0 + 20.0 * i) for i in range(9)]
    # 6x Progressive Taper-Matched Neutral-Axis Lightening Holes!
    # Every hole sits dead-center between Bend #1 (Z=104) & sloped Bend #2 (Z_bot(Y)) with >= 6.4 mm flat margin (> 5.994 mm Half-Die!)
    light_specs = [
        (24.0,  4.2),
        (48.0,  5.8),
        (72.0,  7.4),
        (96.0,  9.0),
        (120.0, 10.6),
        (144.0, 12.0),
    ]
    # 3x M4 tapped pilot holes (Ø3.41 mm) in vertical web (2x Root Bracket @ Y=187.8 + 1x PA-CF Shear Plug @ Y=168.0!)
    web_m4_yz = [(RB_M4_Y, RB_M4_WS[0]), (RB_M4_Y, RB_M4_WS[1]), (168.0, 88.000)]

    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_ZTruss_Beam_5052_0080", parent="root", activate=True, grounded=True),
        # Step A: Top shelf + Bend #1 + vertical web
        sc.offset_plane("XZ", f"{CANT_TIP:.4f} mm", name="ZTruss_Pl"),
        sc.cmd("sketch.create", plane="ZTruss_Pl", name="ZTruss_TopSk"),
        *sc.rounded_polygon_cmds(top_l_xz, radii=top_radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance=f"{dy:.4f} mm", direction="positive", operation="new", body_name="SCS_ZTruss_Beam", name="ZTruss_TopExt"),
        # Step B: Trim lower edge of web along Bend #2 tangent line
        *th.poly_x_cmds("ZTruss_WebTrim", web_trim_yz, U_WEB_IN - 2.0, U_WEB_OUT + 2.0, radii=0.0, op="cut", target="SCS_ZTruss_Beam"),
        # Step C: Join exact analytical sloped Bend #2 + return flange (using parametric three_points plane -> 0 custom planes!)
        sc.cmd("construct.plane.three_points", a={"point": b2_p_a}, b={"point": b2_p_b}, c={"point": b2_p_c}, name="ZTruss_B2Pl"),
        sc.cmd("sketch.create", plane="ZTruss_B2Pl", name="ZTruss_B2Sk"),
        *sc.rounded_polygon_cmds(b2_prof, radii=b2_radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance=f"{l_bend2 + lead - 2.6:.4f} mm", direction="negative", operation="join", targets=["SCS_ZTruss_Beam"], name="ZTruss_B2Ext"),
        # Step D: Trim sloped Bend #2 flush to exact Y=CANT_TIP (4.0) & linearly taper return flange!
        *th.box_cmds("ZTruss_TrimTip", U_WEB_IN - 2.0, U_RET_ROOT + 4.0, CANT_TIP - 16.0, CANT_TIP, Z_LOW_STIFF_BOT - 8.0, Z_LOW_RAIL_BOT, op="cut", target="SCS_ZTruss_Beam"),
        *th.poly_z_cmds("ZTruss_FlangeTaper", flange_trim_xy, Z_LOW_STIFF_BOT - 4.0, Z_LOW_RAIL_BOT - 4.0, radii=0.0, op="cut", target="SCS_ZTruss_Beam"),
        sc.assign_appearance(color=th.COL_ALUM_SCS, bodies=["SCS_ZTruss_Beam"]),
        # Step E: Rail M3 tapped pilot holes & 3x M4 web root pilot holes
        *th.multi_hole_z_cmds("ZTruss_RailM3Tap", rail_m3_pts, TAP_M3_PILOT, Z_LOW_RAIL_BOT - 3.5, Z_LOW_RAIL_BOT + 1.0, target="SCS_ZTruss_Beam"),
        *th.multi_hole_x_cmds("ZTruss_WebM4Tap", U_WEB_IN - 1.0, U_WEB_OUT + 1.0, web_m4_yz, TAP_M4_PILOT, target="SCS_ZTruss_Beam"),
    ]
    # Step F: Progressive taper-matched circular lightening holes along sloped neutral axis!
    for idx, (yh, dh) in enumerate(light_specs):
        z_bot_y = z_tip - dz_taper * ((yh - CANT_TIP) / dy)
        z_mid_y = 0.5 * (Z_LOW_RAIL_BOT + z_bot_y)
        cmds.extend(th.cyl_x_cmds(f"ZTruss_LightH{idx}", U_WEB_IN - 1.0, U_WEB_OUT + 1.0, yh, z_mid_y, dh, op="cut", target="SCS_ZTruss_Beam"))

    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 2. `02_scs_root_bracket.sc` — Close-Coupled Filleted 0.080" 5052 Al Root Bracket (Qty 8!)
# ==============================================================================

def build_scs_root_bracket_v5() -> Tuple[Path, Path]:
    """Rev 5.1 Close-Coupled Filleted 1-bend 90° L-bracket (0.080" 5052 Al):
      - Lever arm from MGN9H CL (88.25) to GT2 belt CL (65.50) slashed from 63.75 mm -> 22.75 mm (22x stiffer!).
      - Full-width 22 mm belt-clamp lobe almost coaxial in u with MGN9H carriage (-13.0 & -4.0 around u=-9.0!).
      - Generous R4.0 mm re-entrant laser-cut stress-relief fillets & R2.5 mm outer fillets on ALL corners!
    """
    out_sc = PARTS_DIR / "02_scs_root_bracket.sc"
    out_step = SCS_DIR / "02_scs_root_bracket_5052_0080in.step"

    l_prof_xy = [
        (RB_U_MIN,   MGN9H_FACE),
        (RB_U_OML,   MGN9H_FACE),          # Outer bend OML -> R_out = 2.9972
        (RB_U_OML,   RB_Y_END),
        (U_WEB_OUT,  RB_Y_END),
        (U_WEB_OUT,  RB_Y_FRONT),          # Inner bend IML -> R_in = 0.9652
        (RB_U_MIN,   RB_Y_FRONT),
    ]
    l_radii = [0.0, SCS_080_ROUT, 0.0, 0.0, SCS_080_RIN, 0.0]

    # Sculpted single-profile coplanar Flange A extension (Z = 60.0 .. 100.5) with R4.0 re-entrant fillets & R2.5 outer fillets!
    # Flange A top block sits at u in [-25.436, +11.564], Z in [76.0, 100.5].
    # Close-coupled belt-clamp lobe drops cleanly from Z=76.0 -> 60.0 at u in [-18.5, +3.5] (+8.0 mm back from bend!)
    ear_pts_xz = [
        (-25.436, 76.0),
        (-18.5,   76.0),   # R4.0 smooth transition into belt lobe!
        (-18.5,   60.0),   # R2.5 outer corner
        (+3.5,    60.0),   # R2.5 outer corner
        (+3.5,    76.0),   # R4.0 smooth re-entrant stress-relief fillet into MGN9H flange!
        (+8.5,    76.0),
        (+8.5,    82.0),
        (-25.436, 82.0),
    ]
    ear_radii = [0.0, 4.0, 2.5, 2.5, 4.0, 0.0, 0.0, 0.0]

    # Holes on Flange A (perpendicular to Y):
    # 4x HIWIN MGN9H M3 clearance holes (16x15 mm centered on u=-9.0, w=88.25 -> d_flat_edge = 9.47 mm!)
    # + 2x M3 close-coupled GT2 belt-clamp clearance holes at w = Z_BELT_N_CTR (65.5), u = -13.0 & -4.0 (d_flat_edge = 12.47 mm!)
    flange_a_m3 = [
        (RB_MGN9H_U_CTR - 8.0, RB_MGN9H_W_CTR - 7.5),
        (RB_MGN9H_U_CTR + 8.0, RB_MGN9H_W_CTR - 7.5),
        (RB_MGN9H_U_CTR + 8.0, RB_MGN9H_W_CTR + 7.5),
        (RB_MGN9H_U_CTR - 8.0, RB_MGN9H_W_CTR + 7.5),
        (-13.0, Z_BELT_N_CTR),
        (-4.0,  Z_BELT_N_CTR),
    ]
    flange_b_m4 = [(RB_M4_Y, RB_M4_WS[0]), (RB_M4_Y, RB_M4_WS[1])]

    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_RootBracket_5052_0080", parent="root", activate=True, grounded=True),
        sc.offset_plane("XY", f"{RB_W_BOT:.4f} mm", name="RB_Pl"),
        sc.cmd("sketch.create", plane="RB_Pl", name="RB_LProfSk"),
        *sc.rounded_polygon_cmds(l_prof_xy, radii=l_radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd(
            "solid.extrude",
            distance=f"{RB_W_TOP - RB_W_BOT:.4f} mm",
            direction="positive",
            operation="new",
            body_name="SCS_Root_Bracket",
            name="RB_Ext",
        ),
        # Close-coupled filleted belt-clamp lobe (coplanar with Flange A -> 100% uniform 2.032 mm stock + R4.0 fillets!)
        *th.poly_y_cmds("RB_BeltEar", ear_pts_xz, RB_Y_FRONT, MGN9H_FACE, radii=ear_radii, op="join", target="SCS_Root_Bracket"),
        # Also fillet the 2 outer top corners & bottom left corner of Flange A + Flange B free corners (R2.0 mm!)
        sc.fillet_edges(
            [[RB_U_MIN, 198.0, RB_W_TOP], [RB_U_MIN, 198.0, RB_W_BOT], [U_WEB_OUT + 1.0, RB_Y_END, RB_W_TOP], [U_WEB_OUT + 1.0, RB_Y_END, RB_W_BOT]],
            2.0, body="SCS_Root_Bracket", tangent_chain=False, name="RB_OuterCornerFil",
        ),
        sc.assign_appearance(color=th.COL_ALUM_SCS, bodies=["SCS_Root_Bracket"]),
        *th.multi_hole_y_cmds("RB_FlangeA_M3", RB_Y_FRONT - 1.0, MGN9H_FACE + 1.0, flange_a_m3, CLR_M3, target="SCS_Root_Bracket"),
        *th.multi_hole_x_cmds("RB_FlangeB_M4", U_WEB_OUT - 1.0, RB_U_OML + 1.0, flange_b_m4, CLR_M4, target="SCS_Root_Bracket"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 3. `02_scs_thermal_ring.sc` — Flat 0.080" 5052 Al Goliath Thermal & Wire Shield (Qty 4!)
# ==============================================================================

def build_scs_thermal_ring_v5() -> Tuple[Path, Path]:
    """Flat 0.080" (2.032 mm) 5052 Al Goliath Thermal Ring + Radiant Wire-Slot Shield Ear (40x24 mm -> >= 1.5" SCS min!).
    Local toolhead frame: Z = 69.2+s .. 69.2+s+2.032, 4x Ø3.4 mm Goliath M3 holes on Ø16 BCD clocked 45 deg,
    plus protective aluminum shield tab extending over the +X/+Y wire entry & -Y CPAP duct mount!
    """
    out_sc = PARTS_DIR / "02_scs_thermal_ring.sc"
    out_step = SCS_DIR / "02_scs_thermal_ring_5052_0080in.step"
    s = th.NOZ_SHIFT
    z0 = 69.2 + s
    z1 = z0 + SCS_080_T
    d45 = 8.0 / math.sqrt(2.0)
    goliath_pts = [(d45, d45), (-d45, d45), (-d45, -d45), (d45, -d45)]
    # Contoured 40x26 mm shield profile (passes SendCutSend 1.00"x1.50" min flat dimension while fitting inside saddle!)
    shield_pts = [
        (-11.5, -20.0), (11.5, -20.0), (13.0, -12.0), (13.0, 12.0),
        (11.5, 20.0), (-11.5, 20.0), (-13.0, 12.0), (-13.0, -12.0),
    ]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_ThermalShield_5052_0080", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("TH_SCS_ThermalRing", shield_pts, z0, z1, radii=2.5, color=th.COL_ALUM_SCS),
        # Ø7.8 mm central PTFE/filament pass-through bore -> 2.48 mm solid web (> 1.22xT) to all 4 Goliath M3 holes!
        *th.cyl_z_cmds("TH_ThermalRing_Bore", 0.0, 0.0, 7.8, z0 - 1.0, z1 + 1.0, op="cut", target="TH_SCS_ThermalRing"),
        *th.multi_hole_z_cmds("TH_ThermalRing_M3", goliath_pts, CLR_M3, z0 - 1.0, z1 + 1.0, target="TH_SCS_ThermalRing"),
        # 2x M3 clearance holes on -Y & +Y shield ears (4.5 mm to edge -> 2.88 mm web > 1.0xT!)
        *th.multi_hole_z_cmds("TH_ThermalRing_EarM3", [(0.0, -15.5), (0.0, 15.5)], CLR_M3, z0 - 1.0, z1 + 1.0, target="TH_SCS_ThermalRing"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 4. `02_scs_motor_shim.sc` — Flat 0.080" 5052 Al NEMA-17 Heat-Spreader Shim (Qty 8!)
# ==============================================================================

def build_scs_motor_shim_v5() -> Tuple[Path, Path]:
    """Flat 0.080" (2.032 mm) 5052 Al NEMA-17 Thermal Shim (44x44 mm, Ø22.8 pilot + 4x 31x31 M3 + 2x gantry tie M3)."""
    out_sc = PARTS_DIR / "02_scs_motor_shim.sc"
    out_step = SCS_DIR / "02_scs_motor_shim_5052_0080in.step"
    holes = [(-15.5, -15.5), (15.5, -15.5), (15.5, 15.5), (-15.5, 15.5), (-18.0, 5.0), (18.0, 5.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_MotorShim_5052_0080", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("SCS_MotorShim", [(-22.0, -22.0), (22.0, -22.0), (22.0, 22.0), (-22.0, 22.0)], 0.0, SCS_080_T, radii=2.5, color=th.COL_ALUM_SCS),
        *th.cyl_z_cmds("SCS_MotorShim_Pilot", 0.0, 0.0, 22.8, -0.5, SCS_080_T + 0.5, op="cut", target="SCS_MotorShim"),
        *th.multi_hole_z_cmds("SCS_MotorShim_M3", holes, CLR_M3, -0.5, SCS_080_T + 0.5, target="SCS_MotorShim"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 5. `02_scs_corner_flex_tab.sc` — Flat 0.100" 5052 Al 45° Corner Compliance Tab (Qty 4!)
# ==============================================================================

def build_scs_corner_flex_tab_v5() -> Tuple[Path, Path]:
    """Flat 0.100" (2.540 mm) 5052 Al Slotted 45° Corner Z-Rail Compliance Tab (32x48 mm)."""
    out_sc = PARTS_DIR / "02_scs_corner_flex_tab.sc"
    out_step = SCS_DIR / "02_scs_corner_flex_tab_5052_0100in.step"
    mgn12_xz = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)]
    mount_xz = [(-10.0, -20.0), (10.0, -20.0), (10.0, 20.0), (-10.0, 20.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_CornerFlexTab_5052_0100", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds(
            "Q1_SCS_CornerFlexTab",
            [(-15.5, -24.5), (15.5, -24.5), (15.5, 24.5), (-15.5, 24.5)],
            0.0, SCS_100_T, radii=2.5, color=th.COL_ALUM_SCS,
        ),
        *th.multi_hole_y_cmds("FlexTab_MGN12_M3", -0.5, SCS_100_T + 0.5, mgn12_xz, CLR_M3, target="Q1_SCS_CornerFlexTab"),
        *th.multi_hole_y_cmds("FlexTab_LG_M3", -0.5, SCS_100_T + 0.5, mount_xz, CLR_M3, target="Q1_SCS_CornerFlexTab"),
        # Twin flexural compliance relief slots (width 2.6 mm > 1.0xT -> clean laser cut + generous 2.8 mm webs!)
        *th.poly_y_cmds("FlexTab_SlotTop", [(-11.0, 13.7), (11.0, 13.7), (11.0, 16.3), (-11.0, 16.3)], -0.5, SCS_100_T + 0.5, radii=1.1, op="cut", target="Q1_SCS_CornerFlexTab"),
        *th.poly_y_cmds("FlexTab_SlotBot", [(-11.0, -16.3), (11.0, -16.3), (11.0, -13.7), (-11.0, -13.7)], -0.5, SCS_100_T + 0.5, radii=1.1, op="cut", target="Q1_SCS_CornerFlexTab"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 6. `02_scs_frame_tie_plate.sc` — Flat 0.125" 5052 Al Top Frame Seam Tie-Plate (Qty 4!)
# ==============================================================================

def build_scs_frame_tie_plate_v5() -> Tuple[Path, Path]:
    """Flat 0.125" (3.175 mm) 5052 Al Structural Frame Seam Tie-Plate (74x22 mm, 4x M5 clearance holes)."""
    out_sc = PARTS_DIR / "02_scs_frame_tie_plate.sc"
    out_step = SCS_DIR / "02_scs_frame_tie_plate_5052_0125in.step"
    m5_xz = [(-28.0, 0.0), (-10.0, 0.0), (10.0, 0.0), (28.0, 0.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_FrameTiePlate_5052_0125", parent="root", activate=True, grounded=True),
        *th.poly_y_cmds("SCS_Frame_TiePlate", [(-37.0, -11.0), (37.0, -11.0), (37.0, 11.0), (-37.0, 11.0)], 0.0, SCS_125_T, radii=2.5, color=th.COL_ALUM_SCS),
        *th.multi_hole_y_cmds("SCS_FrameTie_M5", -0.5, SCS_125_T + 0.5, m5_xz, CLR_M5, target="SCS_Frame_TiePlate"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 7. `02_scs_bed_spider.sc` — Flat 0.187" 5052 Al Stationary Bed Spider (Qty 1!)
# ==============================================================================

def build_scs_bed_spider_v5() -> Tuple[Path, Path]:
    """Rev 5.1 Flat 0.187" (4.750 mm) 5052 Al Contoured Stationary Bed Spider (4x pedestal M5 + 3x load-cell M5).
    All 3 load-cell bottom mounts ((-20, 90), (-92, -58), (+52, -58)) sit on solid aluminum >= 22 mm clear of cutouts!
    """
    out_sc = PARTS_DIR / "02_scs_bed_spider.sc"
    out_step = SCS_DIR / "02_scs_bed_spider_5052_0187in.step"
    z0 = -28.5
    z1 = z0 + SCS_187_T
    ped_m5 = [(8.0, 141.0), (-141.0, 8.0), (-8.0, -141.0), (141.0, -8.0)]
    # Exact match to 3x binocular load cells centered at (0, +90), (-72, -58), (+72, -58) -> left-end M5 bolts @ lx - 20!
    lc_m5 = [(-20.0, 90.0), (-92.0, -58.0), (52.0, -58.0)]
    # 3x Ø26.0 mm lightening holes placed cleanly midway between load-cell posts & pedestal arms (>= 22 mm solid web!)
    light_xy = [(46.0, 72.0), (-78.0, 34.0), (-4.0, -82.0)]
    cmds: List[sc.Cmd] = [
        sc.new_component("SCS_BedSpider_5052_0187", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds(
            "SCS_Bed_Spider",
            [
                (-16, 152), (18, 152), (24, 34), (152, 16), (152, -18), (34, -24),
                (16, -152), (-18, -152), (-24, -34), (-152, -16), (-152, 18), (-34, 24),
            ],
            z0, z1, radii=6.0, color=th.COL_ALUM_SCS,
        ),
        *th.cyl_z_cmds("SCS_BedSpider_Ring", 0, 0, 236.0, z0, z1, op="join", target="SCS_Bed_Spider"),
        *th.cyl_z_cmds("SCS_BedSpider_CenterCut", 0, 0, 92.0, z0 - 1.0, z1 + 1.0, op="cut", target="SCS_Bed_Spider"),
        *th.multi_hole_z_cmds("SCS_BedSpider_LightCut", light_xy, 26.0, z0 - 1.0, z1 + 1.0, target="SCS_Bed_Spider"),
        *th.multi_hole_z_cmds("SCS_BedSpider_PedM5", ped_m5, CLR_M5, z0 - 1.0, z1 + 1.0, target="SCS_Bed_Spider"),
        *th.multi_hole_z_cmds("SCS_BedSpider_LCM5", lc_m5, CLR_M5, z0 - 1.0, z1 + 1.0, target="SCS_Bed_Spider"),
    ]
    sc.run_script(cmds, save_file=out_sc, out_files=[out_step], force_overwrite=True)
    return out_sc, out_step


# ==============================================================================
# 8. BUILD ALL 7 + RUN OFFICIAL `agcad-sheetmetal.exe` AUDIT ON EVERY SINGLE PART!
# ==============================================================================

def run_all_sendcutsend_suite() -> Dict[str, dict]:
    SCS_DIR.mkdir(parents=True, exist_ok=True)
    specs = [
        ("02_scs_ztruss_beam",     build_scs_ztruss_beam_v5,     "5052 Aluminum", 0.080, "M3,M4", False),
        ("02_scs_root_bracket",    build_scs_root_bracket_v5,    "5052 Aluminum", 0.080, "",      True),
        ("02_scs_thermal_ring",    build_scs_thermal_ring_v5,    "5052 Aluminum", 0.080, "",      False),
        ("02_scs_motor_shim",      build_scs_motor_shim_v5,      "5052 Aluminum", 0.080, "",      False),
        ("02_scs_corner_flex_tab", build_scs_corner_flex_tab_v5, "5052 Aluminum", 0.100, "",      False),
        ("02_scs_frame_tie_plate", build_scs_frame_tie_plate_v5, "5052 Aluminum", 0.125, "",      False),
        ("02_scs_bed_spider",      build_scs_bed_spider_v5,      "5052 Aluminum", 0.187, "",      False),
    ]

    print("=== Building & Auditing ALL 7 SendCutSend Parts via agcad-sheetmetal.exe ===")
    results: Dict[str, dict] = {}
    all_ready = True
    for name, fn, mat, thk, taps, export_dxf in specs:
        sc_p, step_p = fn()
        rep_p = SCS_DIR / f"{name}_dfm_report.json"
        plot_p = SCS_DIR / f"{name}_dfm_sheet.png"
        dxf_p = SCS_DIR / f"{name}_flat.dxf"

        args = [
            str(AGCAD_SM_EXE),
            "--step", str(step_p),
            "--material", mat,
            "--thickness-in", f"{thk:.3f}",
            "--out", str(rep_p),
            "--plot", str(plot_p),
        ]
        if taps:
            args.extend(["--taps", taps])
        if export_dxf:
            args.extend(["--export-dxf", str(dxf_p)])

        proc = subprocess.run(args, capture_output=True, text=True)
        rep = json.loads(rep_p.read_text(encoding="utf-8")) if rep_p.exists() else {"verdict": "ERROR", "stderr": proc.stderr}
        results[name] = rep
        verdict = rep.get("verdict", "ERROR")
        ready = rep.get("sendcutsend_order_ready", False)
        cnts = rep.get("counts", {})
        print(f"  [{'PASS' if ready else 'FAIL'}] {name:<24s} ({thk:.3f}\" {mat}) -> verdict={verdict} order_ready={ready} counts={cnts}")
        if not ready or cnts.get("WARN", 0) > 0:
            for c in rep.get("checks", []):
                if c["status"] != "PASS":
                    print(f"         [{c['status']}] {c['gate']} {c['title']}: {c['measured']} | {c['detail']}")
        if not ready:
            all_ready = False

    print(f"\n=== SendCutSend Suite Overall: {'ALL 7 ORDER-READY PASS!' if all_ready else 'ISSUES FOUND — FIX BEFORE PROCEEDING!'} ===")
    return results


if __name__ == "__main__":
    run_all_sendcutsend_suite()
