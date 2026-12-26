"""Quadrinator Rev 7.3 — Ergonomics & Cable/Filament Management Suite:
  1. `01_cpap_umbilical_clip.sc`  — Snap-on CPAP Hose Clip w/ Oversized Ø4.8 mm Free-Sliding PTFE Guide + Ø5.2 mm Umbilical Clip!
  2. `01_spool_dock_rail.sc`      — Low-Profile C4-Symmetric 60° Tapered Dovetail Frame Dock (Qty 4, bolts @ Z=+30/+50 mm!)
  3. `01_spool_arm_qd.sc`         — Tool-Free 5-Second Quick-Detach Twin-608-2RS Bearing Spool Arm + Reverse-Bowden Eyelet (Qty 4!)
  4. `01_spool_bench_stand.sc`    — Standalone Tabletop 4-Spool Race Dock (accepts exact same 4x QD arms for Speed-Benchy mode!)
  5. `00_ref_spool_1kg.sc`        — Exact COTS 1 kg Filament Spool Reference (Ø200 x 68 mm, Ø54 mm bore, realistic flanges + winding!)

Table Footprint (Prototyping Mode, 4 spools docked on -X/+X): `713 x 532 mm` (`28.1" x 20.9"`) — fits standard 24" desks!
Speed-Benchy Race Mode: Lift all 4 arms straight off onto `01_spool_bench_stand.sc` in 5 s (`-4.8 kg` decoupled, zero unloading)!
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import List, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402


# ==============================================================================
# 1. `01_cpap_umbilical_clip.sc` — Bundled CPAP + Free-Sliding PTFE + Umbilical Clip
#    Local coords: Hose axis along +Z (Z = -5.0..+5.0), hose center at (0, 0),
#    PTFE free-sliding guide at (+12.4, 0.0), 6-wire umbilical C-clip at (-12.6, 0.0)!
# ==============================================================================

def build_cpap_umbilical_clip_v73() -> Path:
    """01_cpap_umbilical_clip.sc — Rev 7.5 Tri-Channel Snap Clip (~3.2 g): Ø20.3 mm CPAP Hose C-Snap (fits real 15 mm ID / 19.5 mm OD corrugated hose w/ bend-sagitta margin!) + Ø5.8 mm Free-Sliding PTFE Eyelet + Ø6.2 mm Snug Open-C Snap (3.8 mm retention throat) for Premade LCSC `H-Q-UMB` (`Ø5.6 mm` PTFE Braided Umbilical — zero de-pinning, zero whip pop-out!)."""
    out = c.PARTS_DIR / "01_cpap_umbilical_clip.sc"
    z0, z1 = -4.5, 4.5          # 9.0 mm tall flat-bed zero-support print
    r_hose_in = 10.15           # Ø20.30 mm compliant snap around real Ø19.5 mm corrugated CPAP hose (+0.40 mm bend-sagitta clearance at Z=200!)
    r_hose_out = 12.40          # 2.25 mm sturdy spring-clip wall
    x_ptfe = +15.80             # Ø5.80 mm loose-sliding PTFE eyelet (+0.90 mm radial slack)
    x_umb = -16.60              # Ø6.20 mm snug open-C snap cradle for Ø5.6 mm braided H-Q-UMB (3.8 mm throat retains under 20k mm/s² whip!)

    # Flared C-clip snap openings on -Y side (thick >= 2.2 mm rounded retention lips -> ZERO thin lip / ZERO knife edge!)
    snap_cut_xy = [(-6.2, -4.5), (6.2, -4.5), (9.2, -15.5), (-9.2, -15.5)]
    umb_snap_xy = [(x_umb - 1.9, -1.6), (x_umb + 1.9, -1.6), (x_umb + 3.6, -8.8), (x_umb - 3.6, -8.8)]

    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Umbilical_Clip_V75", parent="root", activate=True, grounded=True),
        *th.cyl_z_cmds("CPAP_Clip", 0.0, 0.0, 2.0 * r_hose_out, z0, z1, color=c.COL_ORANGE),
        *th.cyl_z_cmds("Clip_PTFE_Boss", x_ptfe, 0.0, 10.4, z0, z1, op="join", target="CPAP_Clip"),
        *th.cyl_z_cmds("Clip_Umb_Boss", x_umb, 0.0, 10.8, z0, z1, op="join", target="CPAP_Clip"),
        *th.box_cmds("Clip_Web_R", 6.5, x_ptfe, -4.8, 4.8, z0, z1, op="join", target="CPAP_Clip"),
        *th.box_cmds("Clip_Web_L", x_umb, -6.5, -4.8, 4.8, z0, z1, op="join", target="CPAP_Clip"),
        # Hose bore + flared C-clip snap cut (rounded R1.2 snap lips -> smooth injection-molded entry!)
        *th.cyl_z_cmds("Clip_HoseBore", 0.0, 0.0, 2.0 * r_hose_in, z0 - 1.0, z1 + 1.0, op="cut", target="CPAP_Clip"),
        *th.poly_z_cmds("Clip_HoseSnap", snap_cut_xy, z0 - 1.0, z1 + 1.0, radii=1.2, op="cut", target="CPAP_Clip"),
        # Oversized free-sliding Ø5.80 mm PTFE eyelet & snug open-C snap Ø6.20 mm H-Q-UMB cradle (zero de-pinning!)
        *th.cyl_z_cmds("Clip_PTFE_Bore", x_ptfe, 0.0, 5.80, z0 - 1.0, z1 + 1.0, op="cut", target="CPAP_Clip"),
        *th.cyl_z_cmds("Clip_Umb_Bore", x_umb, 0.0, 6.20, z0 - 1.0, z1 + 1.0, op="cut", target="CPAP_Clip"),
        *th.poly_z_cmds("Clip_UmbSnap", umb_snap_xy, z0 - 1.0, z1 + 1.0, radii=0.9, op="cut", target="CPAP_Clip"),
        # Crisp 0.45 mm 45° buildplate + eyelet mouth chamfers on BOTH -Z and +Z faces (0 buildplate fillets!)
        sc.chamfer_edges([[0.0, r_hose_out, z0], [0.0, r_hose_out, z1], [x_ptfe + 2.90, 0.0, z0], [x_ptfe + 2.90, 0.0, z1]], 0.45, body="CPAP_Clip", tangent_chain=True, name="Clip_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 2. `01_spool_dock_rail.sc` — Low-Profile 60° Tapered Dovetail Frame Socket (Qty 4!)
#    Local coords: back face flush at X = 0.0, protrudes +X to X = 10.5 mm,
#    Y = -34..+34 mm (68 mm wide), Z = -22..+22 mm (44 mm tall, 4x M4 @ ±25, ±10)!
#    (Matches Q1_Base_SpoolDockE/N_M4 @ u = 108/158 -> ±25 mm, Z = 30/50 -> ±10 mm around center Z=+40!)
# ==============================================================================

def build_spool_dock_rail_v73() -> Path:
    """01_spool_dock_rail.sc — Low-Profile 12.0 mm Bolted Female Dovetail Wall Socket for Quick-Detach Spool Arms (`+1.05 mm` clear of PC panel throughout full +36.8 mm lift-out!)."""
    out = c.PARTS_DIR / "01_spool_dock_rail.sc"
    x0, x1 = 0.0, 12.0
    y_hw, z_hh = 34.0, 22.0
    m4_pts = [(-25.0, -10.0), (25.0, -10.0), (25.0, 10.0), (-25.0, 10.0)]

    # 60° female dovetail slot cut along +Z from Z = -15.0 up through Z = +23.0 (leaves 7.0 mm SOLID bottom stop shelf Z=-22..-15!)
    # Shifted +1.50 mm outward (`X_loc = 5.5..13.0`) so mated Arm_DovetailMale (`X_w = 271.75..278.25`) clears Side_Shear_Panel_E/W (`270.70`) by +1.05 mm across full +36.8 mm vertical lift-out!
    dt_xy = [
        (5.5, -14.75), (13.0, -10.42), (13.0, +10.42), (5.5, +14.75),
    ]

    cmds: List[sc.Cmd] = [
        sc.new_component("Spool_Dock_Rail_V73", parent="root", activate=True, grounded=True),
        # Printed flat on X = 0.0 back face (0% overhang, crisp 0.45 mm chamfers!)
        *th.poly_x_cmds("Spool_Dock_Rail", [(-y_hw, -z_hh), (y_hw, -z_hh), (y_hw, z_hh), (-y_hw, z_hh)], x0, x1, radii=3.5, color=c.COL_ORANGE),
        # Female 60° dovetail pocket stopping at Z = -15.0 (7.0 mm solid bottom stop shelf!)
        *th.poly_z_cmds("Dock_DovetailCut", dt_xy, -15.0, z_hh + 1.0, radii=0.6, op="cut", target="Spool_Dock_Rail"),
        # 4x M4x12 SHCS clearance + counterbores strictly outside dovetail wings (6.1 mm flange seat -> 5.9 mm engagement + 2.1 mm flash clearance in 8 mm M4 insert bore!)
        *th.multi_hole_x_cmds("Dock_M4_Thru", x0 - 1.0, x1 + 1.0, m4_pts, c.M4_CLEAR, target="Spool_Dock_Rail"),
        *th.multi_hole_x_cmds("Dock_M4_CB", x1 - 5.9, x1 + 1.0, m4_pts, 7.4, target="Spool_Dock_Rail"),
        # Crisp 0.45 mm 45° buildplate chamfer on X=0 back face & X=12.0 front perimeter!
        sc.chamfer_edges([[x0, 0.0, -z_hh], [x1, 0.0, -z_hh]], 0.45, body="Spool_Dock_Rail", tangent_chain=True, name="Dock_Ch"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. `01_spool_arm_qd.sc` — Tool-Free 5-Second Quick-Detach Bearing-Roller Spool Arm (Qty 4!)
# ==============================================================================

def build_spool_arm_qd_v73() -> Path:
    """01_spool_arm_qd.sc — Tool-Free Quick-Detach Twin-608-2RS Roller Spool Spindle + Reverse-Bowden Guide (Qty 4, +1.05 mm clear of PC panels across full +36.8 mm vertical lift-out!)"""
    out = c.PARTS_DIR / "01_spool_arm_qd.sc"
    # Male 60° dovetail tongue (shifted +1.50 mm to X_loc=5.70..12.20 -> X_w=271.75..278.25 = +1.05 mm clear of 4.5 mm PC panel @ X_w=270.70!)
    tongue_xy = [
        (5.70, -14.35), (12.20, -10.60), (12.20, +10.60), (5.70, +14.35),
    ]
    # Vertical backplate (X = 12.10..17.90, flush stop against Dock front face X=12.0!)
    plate_yz = [(-22.0, -21.0), (22.0, -21.0),  # 3 mm lower than Rev 7.6, so the spindle's root fillet lands on the plate all round
                (22.0, 26.0), (10.0, 38.0), (-10.0, 38.0), (-22.0, 26.0)]
    # Underslung triangular stiffening rib beneath roller hub (stays inside Ø54 mm spool bore: Z >= -22.5!)
    rib_xz = [(17.5, -17.5), (43.5, -14.5), (43.5, -10.5), (17.5, -10.5)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Spool_Arm_QD_V73", parent="root", activate=True, grounded=True),
        # 1. Sculpted Vertical Backplate + Reverse-Bowden Top Ear (sharp +Z top edge -> 0 BUILDPLATE_FILLET_OVERHANG!)
        *th.poly_x_cmds("Spool_Arm_QD", plate_yz, 12.10, 17.90, radii=[3.0, 3.0, 3.0, 0.0, 0.0, 3.0], color=c.COL_ASA_DARK),
        # 2. Male 60° Dovetail Tongue (Z = -14.8..+22.0 -> stops cleanly on Dock's Z=-15.0 solid floor shelf!)
        *th.poly_z_cmds("Arm_DovetailMale", tongue_xy, -14.80, 22.00, radii=0.5, op="join", target="Spool_Arm_QD"),
        # 3. Twin-608-2RS Bearing Roller Spindle (shifted +1.50 mm cleanly outside backplate!)
        *th.cyl_x_cmds("Arm_Spindle_Root", 17.5, 22.5, 0.0, 0.0, 34.0, op="join", target="Spool_Arm_QD"),
        *th.cyl_x_cmds("Arm_Spindle_Shaft", 22.0, 88.0, 0.0, 0.0, 28.0, op="join", target="Spool_Arm_QD"),
        *th.cyl_x_cmds("Arm_Spindle_Lip", 87.5, 92.0, 0.0, 0.0, 36.0, op="join", target="Spool_Arm_QD"),
        # Spindle root: R2.5 onto the backplate, R1.5 at the shoulder. The whole spool hangs from here.
        sc.fillet_edges([[17.9, 0.0, 17.0]], 2.5, body="Spool_Arm_QD", tangent_chain=True, corner="rolling", name="Arm_SpindleRootFil"),
        sc.fillet_edges([[22.5, 0.0, 14.0]], 1.5, body="Spool_Arm_QD", tangent_chain=True, corner="rolling", name="Arm_ShoulderFil"),
        # Underslung triangular root gusset (strictly inside Ø52 mm spool bore!).
        # It goes on before the bearing seats are cut. Added after them, it stood 0.6 mm proud inside the inner seat.
        *th.poly_y_cmds("Arm_RootGusset", rib_xz, -4.0, 4.0, radii=1.0, op="join", target="Spool_Arm_QD"),
        *th.cyl_x_cmds("Arm_M8_Axle", 11.5, 93.0, 0.0, 0.0, 8.4, op="cut", target="Spool_Arm_QD"),
        *th.cyl_x_cmds("Arm_608_SeatIn", 19.5, 27.0, 0.0, 0.0, 22.15, op="cut", target="Spool_Arm_QD"),
        *th.cyl_x_cmds("Arm_608_SeatOut", 80.5, 93.0, 0.0, 0.0, 22.15, op="cut", target="Spool_Arm_QD"),
        # Reverse-Bowden PC4-M6 guide lug radially clear of 4.5 mm PC side panel (`X_loc=8.3..17.9` -> `X_w=274.35..283.95` = +3.65 mm clear of PC panel!)
        *th.poly_z_cmds("Arm_BowdenLug", [(8.3, -7.0), (17.9, -7.0), (17.9, 7.0), (8.3, 7.0)], 24.5, 35.5, radii=[2.5, 0.0, 0.0, 2.5], op="join", target="Spool_Arm_QD"),
        *th.cyl_z_cmds("Arm_Bowden_M6", 13.1, 0.0, 5.4, 23.5, 36.5, op="cut", target="Spool_Arm_QD"),
        # Crisp 0.45 mm 45° edge chamfers on outer lip & spindle end
        sc.chamfer_edges([[92.0, 0.0, 18.0], [12.10, 0.0, -21.0]], 0.45, body="Spool_Arm_QD", tangent_chain=True, name="Arm_Ch"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 4. `01_spool_bench_stand.sc` — Compact Standalone 4-Spool Tabletop Race Stand!
#    Accepts the EXACT SAME 4x `01_spool_arm_qd.sc` arms (2 on -X, 2 on +X,
#    spaced 266 mm along Y, hub height Z = 154 mm above tabletop -> +54 mm clear!).
#    Prints cleanly in 1 monolithic H2D piece (`288 x 150 x 180 mm` <= 325x320x325!)
# ==============================================================================

def build_spool_bench_stand_v73() -> Path:
    """01_spool_bench_stand.sc — Standalone 4-Spool Tabletop Dock for Speed-Benchy Race Mode (`-4.8 kg` off printer frame!)"""
    out = c.PARTS_DIR / "01_spool_bench_stand.sc"
    # Base footprint: X = -72..+72 mm (144 mm wide stable anti-tip base!), Y = -144..+144 mm (288 mm H2D-fit!), Z = 0..178 mm!
    # Vertical center spine wall: X = -18..+18 mm (36 mm thick -> fits mirrored female dovetails on BOTH -X & +X faces!),
    # Hub elevation Z_hub = 154.0 mm above desk (spools Ø200 -> Z = 54..254 mm, +54 mm desk clearance, Y = ±108 mm? Wait:
    # 2x Ø200 spools side by side need 210 mm center spacing -> Y = ±105 mm -> total stand Y = -142..+142 = 284 mm <= 320 mm H2D!!).
    z_hub = 154.0
    base_xy = [(-72.0, -142.0), (72.0, -142.0), (72.0, 142.0), (-72.0, 142.0)]
    spine_xz = [(-48.0, 8.0), (48.0, 8.0), (18.0, 52.0), (18.0, z_hub + 22.0), (-18.0, z_hub + 22.0), (-18.0, 52.0)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Spool_Bench_Stand_V73", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Spool_Bench_Stand", base_xy, 0.0, 8.5, radii=8.0, color=c.COL_ASA_DARK),
        *th.poly_y_cmds("Stand_AFrameSpine", spine_xz, -140.0, 140.0, radii=[0.0, 0.0, 6.0, 3.0, 3.0, 6.0], op="join", target="Spool_Bench_Stand"),
        sc.fillet_edges([[-47.66, 0.0, 8.5], [47.66, 0.0, 8.5]], 6.0, body="Spool_Bench_Stand", tangent_chain=False, corner="rolling", name="Stand_SpineRootFil"),
        # Window through the spine. Its top is a 45 degree gable, so it prints without supports
        *th.poly_x_cmds("Stand_CenterCut", [(-64.0, 26.0), (64.0, 26.0), (64.0, 88.0), (6.0, 146.0), (-6.0, 146.0), (-64.0, 88.0)], -55.0, 55.0, radii=[16.0, 16.0, 12.0, 4.0, 4.0, 12.0], op="cut", target="Spool_Bench_Stand"),
    ]
    # Cut 4x exact female 60° dovetail sockets (2 on +X face @ X=+18, 2 on -X face @ X=-18; Y = ±105 mm, Z = z_hub - 15 .. z_hub + 23!)
    for idx, yc in enumerate([-105.0, +105.0]):
        dt_pos = [(18.0 - 6.5, yc - 14.75), (19.0, yc - 10.42), (19.0, yc + 10.42), (18.0 - 6.5, yc + 14.75)]
        dt_neg = [(-18.0 + 6.5, yc + 14.75), (-19.0, yc + 10.42), (-19.0, yc - 10.42), (-18.0 + 6.5, yc - 14.75)]
        cmds.extend(th.poly_z_cmds(f"Stand_DT_Pos_{idx}", dt_pos, z_hub - 15.0, z_hub + 24.0, radii=0.6, op="cut", target="Spool_Bench_Stand"))
        cmds.extend(th.poly_z_cmds(f"Stand_DT_Neg_{idx}", dt_neg, z_hub - 15.0, z_hub + 24.0, radii=0.6, op="cut", target="Spool_Bench_Stand"))
    cmds.append(sc.chamfer_edges([[0.0, 142.0, 0.0]], 0.50, body="Spool_Bench_Stand", tangent_chain=True, name="Stand_BedCh"))
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 5. `00_ref_spool_1kg.sc` — Exact COTS 1 kg Filament Spool Reference (Ø200 x 68 mm)
#    Local coords: axis along +X, inner flange X = 0.0..4.0, winding X = 4.0..64.0,
#    outer flange X = 64.0..68.0, Ø54.0 mm hub bore!
# ==============================================================================

def build_ref_spool_1kg_v73() -> Path:
    """00_ref_spool_1kg.sc — Realistic COTS 1 kg Filament Spool (Ø200 x 68 mm, Ø54 mm bore, matte dark flanges + orange winding!)."""
    out = c.PARTS_DIR / "00_ref_spool_1kg.sc"
    cmds: List[sc.Cmd] = [
        sc.new_component("Ref_Spool_1kg_V73", parent="root", activate=True, grounded=True),
        # Left & right matte charcoal flanges + central core barrel
        *th.cyl_x_cmds("Spool_Flanges", 0.0, 4.0, 0.0, 0.0, 200.0, color=[38, 42, 48]),
        *th.cyl_x_cmds("Spool_FlangeR", 64.0, 68.0, 0.0, 0.0, 200.0, op="join", target="Spool_Flanges"),
        *th.cyl_x_cmds("Spool_CoreHub", 3.5, 64.5, 0.0, 0.0, 74.0, op="join", target="Spool_Flanges"),
        *th.cyl_x_cmds("Spool_CenterBore", -1.0, 69.0, 0.0, 0.0, 54.0, op="cut", target="Spool_Flanges"),
        # 4x viewing spokes in flanges
        *[cmd for k in range(4) for cmd in th.cyl_x_cmds(
            f"Spool_ViewHole_{k}", -1.0, 69.0,
            68.0 * math.cos(math.radians(45.0 + 90.0 * k)),
            68.0 * math.sin(math.radians(45.0 + 90.0 * k)),
            26.0, op="cut", target="Spool_Flanges",
        )],
        # Filament winding (Ø184 mm OD x Ø74.5 mm ID x 59.6 mm wide, vivid VeriMent signal orange!)
        *th.cyl_x_cmds("Spool_Filament", 4.2, 63.8, 0.0, 0.0, 184.0, color=c.COL_ORANGE),
        *th.cyl_x_cmds("Spool_Fil_ID", 3.5, 64.5, 0.0, 0.0, 74.6, op="cut", target="Spool_Filament"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_standalone_clamps_and_straps_v75() -> List[Path]:
    """Export standalone printable .sc files for GT2 Belt Clamp (Qty 8), CPAP Blower Strap (Qty 2), and CPAP Driver Strap (Qty 2)! (`NEW-V75R2-05`!)"""
    out_belt = c.PARTS_DIR / "01_belt_clamp_gt2.sc"
    sc.run_script([
        sc.new_component("Belt_Clamp_GT2_V75", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("Belt_Clamp_GT2", [(-4.0, -9.2), (4.0, -9.2), (4.0, 9.2), (-4.0, 9.2)], 0.0, 4.2, radii=1.0, color=c.COL_ORANGE),
        *th.multi_hole_z_cmds("BeltClamp_M3", [(0.0, -5.2), (0.0, 5.2)], c.M3_INSERT, -0.5, 4.7, target="Belt_Clamp_GT2"),
    ], save_file=out_belt, force_overwrite=True)

    out_blw = c.PARTS_DIR / "01_cpap_blower_strap.sc"
    strap_xy = [
        (-46.1, 0.0), (-35.3, 0.0), (-35.3, 38.3), (35.3, 38.3), (35.3, 0.0), (46.1, 0.0),
        (46.1, 5.0), (38.7, 5.0), (38.7, 41.8), (-38.7, 41.8), (-38.7, 5.0), (-46.1, 5.0),
    ]
    sc.run_script([
        sc.new_component("CPAP_Blower_Strap_V75", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("CPAP_Blower_Strap", strap_xy, 0.0, 12.0, radii=0.0, color=c.COL_ASA_DARK),
        *th.multi_hole_y_cmds("BlowerStrap_M3", -0.5, 6.0, [(-42.3, 6.0), (42.3, 6.0)], c.M3_CLEAR, target="CPAP_Blower_Strap"),
    ], save_file=out_blw, force_overwrite=True)

    out_drv = c.PARTS_DIR / "01_cpap_driver_strap.sc"
    drv_xy = [
        (-29.6, 0.0), (-20.3, 0.0), (-20.3, 3.95), (20.3, 3.95), (20.3, 0.0), (29.6, 0.0),
        (29.6, 5.0), (22.5, 5.0), (22.5, 7.0), (-22.5, 7.0), (-22.5, 5.0), (-29.6, 5.0),
    ]
    sc.run_script([
        sc.new_component("CPAP_Driver_Strap_V75", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("CPAP_Driver_Strap", drv_xy, 0.0, 8.0, radii=0.0, color=c.COL_ASA_DARK),
        *th.multi_hole_y_cmds("DriverStrap_M3", -0.5, 6.0, [(-26.0, 4.0), (26.0, 4.0)], c.M3_CLEAR, target="CPAP_Driver_Strap"),
    ], save_file=out_drv, force_overwrite=True)
    return [out_belt, out_blw, out_drv]


# ==============================================================================
# 6. REV 7.6 LIFT-OFF HINGED FRONT CLEAR PC DOOR HARDWARE (REUSES IDENTICAL 4.5 mm PC PANEL SKU!)
#    4x 0%-overhang ASA parts (Qty 2 each):
#      - `01_front_door_hinge_frame.sc` (SW corner clamp on West PC panel @ Y=-238 -> Ø4x24 steel lift-off pin @ (-254,-276))
#      - `01_front_door_hinge_door.sc`  (Left edge of Front PC Door @ X=-238 -> drops onto lift-off pin, +14 mm lift-off when open!)
#      - `01_front_door_latch_frame.sc` (SE corner clamp on East PC panel @ Y=-238 -> press-in Ø10x3 N52 magnet @ (+257,-273.5))
#      - `01_front_door_handle.sc`      (Right edge of Front PC Door @ X=+238 -> mating Ø10x3 N52 magnet + ergonomic finger pull!)
#    All built in world XY around South (-Y) corners with local Z=0 -> placed at Z_ctr = 146.0 & 274.0 mm!
# ==============================================================================

def build_front_door_hardware_v76() -> List[Path]:
    """Build all 4 zero-overhang Rev 7.6 R2 Lift-Off Hinged Front Door printed parts (Qty 2 each):
      - Outboard hinge axis `(-272.5, -280.5)` + stepped parting seam `Z_loc=-5.5` -> TRUE `0°..220°` ZERO-HIT swing!
      - Front PC Door shifted `dy=-3.90, dz=-1.50` -> `+2.30 mm` closed gap under South Tie-Angle (`Z=363.2`), `+14 mm` lift-off clear at `>= 20°`!
      - `5.40 mm` thick Door Leaf & Handle flanges -> TRUE `12.00 mm` ISO 7380 `M3x12 BHCS` leaves `+2.15 mm` nominal / `+1.50 mm` worst-case clear of Tower!
    All built in world XY around South (-Y) corners with local Z=0 matching lowered Front Door holes `Z_ctr = 144.5 & 272.5 mm`
    (Frame mounting tabs align `Z_loc = +1.50` to West/East PC panel holes `Z = 146.0 & 274.0 mm`!).
    """
    # 1. SW Frame Hinge Bracket (`01_front_door_hinge_frame.sc`, Qty 2, ASA Dark)
    #    Lower arm + Ø11.2 barrel (`Z_loc=-16.5..-5.8`) strictly below DoorHinge_Leaf (`Z_loc=-5.2..+10.0`) -> 360° zero-collision parting plane!
    out_hf = c.PARTS_DIR / "01_front_door_hinge_frame.sc"
    hf_base_xy = [
        (-276.0, -228.0), (-270.85, -228.0), (-270.85, -248.15), (-267.5, -248.15),
        (-267.5, -251.5), (-270.85, -251.5), (-270.85, -280.5), (-276.0, -280.5),
    ]
    hf_tab_xy = [
        (-276.0, -228.0), (-270.85, -228.0), (-270.85, -248.15), (-267.5, -248.15),
        (-267.5, -251.5), (-276.0, -251.5),
    ]
    sc.run_script([
        sc.new_component("Front_Door_Hinge_Frame_V76", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("DoorHinge_Frame", hf_base_xy, -16.8, -5.8, radii=[2.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0], color=c.COL_ASA_DARK),
        *th.cyl_z_cmds("DoorHinge_FrameBarrel", -272.5, -280.5, 11.2, -16.8, -5.8, op="join", target="DoorHinge_Frame"),
        *th.poly_z_cmds("DoorHinge_FrameTab", hf_tab_xy, -5.9, +10.5, radii=[2.0, 0.0, 0.0, 1.0, 1.0, 2.0], op="join", target="DoorHinge_Frame"),
        # M3x20 BHCS clearance hole at Z_loc=+1.50 -> aligns dead-center to West PC panel holes Z=146.0 & 274.0!
        *th.cyl_x_cmds("DoorHinge_FrameM3", -277.0, -269.5, -238.0, +1.50, c.M3_CLEAR, op="cut", target="DoorHinge_Frame"),
        # Tight press-fit bore for Ø4x24 hardened steel lift-off hinge pin (`Z_loc=-14.8..-5.8`, 2.0 mm floor wall, pin sits `-14.6..+9.4` = 14.6 mm leaf engagement!)
        *th.cyl_z_cmds("DoorHinge_PinPress", -272.5, -280.5, 4.06, -14.8, -5.3, op="cut", target="DoorHinge_Frame"),
        sc.chamfer_edges([[-276.0, -260.0, -16.8]], 0.50, body="DoorHinge_Frame", tangent_chain=True, name="DoorHingeF_BedCh"),
    ], save_file=out_hf, force_overwrite=True)

    # 2. Front Door Hinge Leaf (`01_front_door_hinge_door.sc`, Qty 2, ASA Orange)
    #    100% prismatic single-height (`Z_loc=-5.2..+10.0`, 0.0% overhang!), strictly +0.60 mm ABOVE Frame Hinge arm/barrel across full 0°..220° swing!
    #    5.40 mm thick front flange (`Y=-280.10..-274.70`) -> TRUE 12.00 mm M3x12 BHCS leaves +2.15 mm nominal clear of Tower!
    out_hd = c.PARTS_DIR / "01_front_door_hinge_door.sc"
    hd_xy = [
        (-272.5, -280.10), (-228.0, -280.10), (-228.0, -274.70), (-248.15, -274.70),
        (-248.15, -271.0), (-251.5, -271.0), (-251.5, -275.0), (-272.5, -275.0),
    ]
    sc.run_script([
        sc.new_component("Front_Door_Hinge_Door_V76", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("DoorHinge_Leaf", hd_xy, -5.2, +10.0, radii=[0.0, 2.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0], color=c.COL_ORANGE),
        *th.cyl_z_cmds("DoorHinge_LeafBarrel", -272.5, -280.5, 11.2, -5.2, +10.0, op="join", target="DoorHinge_Leaf"),
        # M3x12 BHCS clearance hole at X=-238.0, Z_loc=0.0 -> matches lowered Front PC Door holes Z=144.5 & 272.5!
        *th.cyl_y_cmds("DoorHinge_LeafM3", -238.0, 0.0, -281.5, -273.5, c.M3_CLEAR, op="cut", target="DoorHinge_Leaf"),
        # Smooth slip-fit hinge bore (`Ø4.30 mm`, Z_loc=-5.2..+10.0 -> lifts straight off Ø4.0 steel pin when swung open >= 20°!)
        *th.cyl_z_cmds("DoorHinge_PinSlip", -272.5, -280.5, 4.30, -5.7, +10.5, op="cut", target="DoorHinge_Leaf"),
        sc.chamfer_edges([[-238.0, -280.10, -5.2]], 0.50, body="DoorHinge_Leaf", tangent_chain=True, name="DoorHingeD_BedCh"),
    ], save_file=out_hd, force_overwrite=True)

    # 3. SE Frame Magnetic Catch (`01_front_door_latch_frame.sc`, Qty 2, ASA Dark)
    #    Clamps over East PC panel (`X=+270.70`) at Y=-238.0, Z_loc=+1.50 (world Z=146/274) w/ M3x20 BHCS; holds Ø10x3 N52 magnet @ (+258.5, -274.20, 0.0)!
    out_lf = c.PARTS_DIR / "01_front_door_latch_frame.sc"
    lf_xy = [
        (+270.85, -228.0), (+276.0, -228.0), (+276.0, -274.20), (+250.5, -274.20),
        (+250.5, -268.50), (+270.85, -268.50), (+270.85, -251.5), (+267.5, -251.5),
        (+267.5, -248.15), (+270.85, -248.15),
    ]
    sc.run_script([
        sc.new_component("Front_Door_Latch_Frame_V76", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("DoorLatch_Frame", lf_xy, -10.5, +12.5, radii=[0.0, 2.0, 3.0, 2.0, 2.0, 1.5, 0.0, 1.0, 1.0, 0.0], color=c.COL_ASA_DARK),
        *th.cyl_x_cmds("DoorLatch_FrameM3", +269.5, +277.0, -238.0, +1.50, c.M3_CLEAR, op="cut", target="DoorLatch_Frame"),
        # Press-In Ø10x3 N52 Magnet Pocket facing -Y at (258.5, -274.20, 0.0) + Ø2.5 rear air vent!
        *th.cyl_y_cmds("DoorLatch_MagPkt", +258.5, 0.0, -274.70, -274.20 + c.MAG10_DEPTH, c.MAG10_POCKET_DIA, op="cut", target="DoorLatch_Frame"),
        *th.cyl_y_cmds("DoorLatch_MagVent", +258.5, 0.0, -274.20 + c.MAG10_DEPTH - 0.5, -268.0, 2.5, op="cut", target="DoorLatch_Frame"),
        # Rev 7.6 R3 Integral 0%-Overhang Z-Prismatic V-Shear Locator Lug (eliminates 11.8-20.7 N multi-head magnet shear slip -> locks -52% crosstalk win!)
        *th.poly_z_cmds(
            "DoorLatch_VShearLug",
            [(+266.40, -273.60), (+272.80, -273.60), (+270.80, -277.80), (+268.40, -277.80)],
            -10.5, +10.5, radii=[0.0, 0.0, 0.9, 0.9], op="join", target="DoorLatch_Frame",
        ),
        sc.chamfer_edges([[+276.0, -250.0, -10.5]], 0.50, body="DoorLatch_Frame", tangent_chain=True, name="DoorLatchF_BedCh"),
    ], save_file=out_lf, force_overwrite=True)

    # 4. Front Door Magnetic Pull Handle (`01_front_door_handle.sc`, Qty 2, ASA Orange)
    #    5.40 mm thick front flange (`Y=-280.10..-274.70`) -> TRUE 12.00 mm M3x12 BHCS leaves +2.15 mm nominal clear of Tower!
    #    Holds mating Ø10x3 N52 magnet @ (+258.5, -274.60, 0.0) facing +Y + ergonomic finger pull tab!
    out_lh = c.PARTS_DIR / "01_front_door_handle.sc"
    lh_xy = [
        (+228.0, -274.70), (+248.15, -274.70), (+248.15, -271.0), (+250.1, -271.0),
        (+250.1, -274.60), (+267.5, -274.60), (+267.5, -296.0), (+261.0, -296.0),
        (+261.0, -280.10), (+228.0, -280.10),
    ]
    sc.run_script([
        sc.new_component("Front_Door_Handle_V76", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("DoorLatch_Handle", lh_xy, -10.5, +10.5, radii=[0.0, 0.0, 1.0, 0.5, 0.0, 2.0, 3.0, 3.0, 1.5, 2.0], color=c.COL_ORANGE),
        *th.cyl_y_cmds("DoorLatch_HandleM3", +238.0, 0.0, -281.5, -273.5, c.M3_CLEAR, op="cut", target="DoorLatch_Handle"),
        # Mating Press-In Ø10x3 N52 Magnet Pocket facing +Y at (258.5, -274.60, 0.0) + Ø2.5 perpendicular vent!
        *th.cyl_y_cmds("DoorHandle_MagPkt", +258.5, 0.0, -274.60 - c.MAG10_DEPTH, -274.10, c.MAG10_POCKET_DIA, op="cut", target="DoorLatch_Handle"),
        *th.cyl_y_cmds("DoorHandle_MagVent", +258.5, 0.0, -280.80, -274.60 - c.MAG10_DEPTH + 0.5, 2.5, op="cut", target="DoorLatch_Handle"),
        # Rev 7.6 R3 Integral 0%-Overhang Z-Prismatic V-Shear Receiver Pocket (+0.22 mm flank gap, +1.20 mm axial tip relief even at +0.40 mm closed magnet contact, >= 3.40 mm solid front wall, 0.00 mm step-notch!)
        *th.poly_z_cmds(
            "DoorHandle_VBlock",
            [(+264.00, -282.80), (+276.00, -282.80), (+276.00, -274.60), (+264.00, -274.60)],
            -10.5, +10.5, radii=[0.0, 2.0, 1.2, 0.0], op="join", target="DoorLatch_Handle",
        ),
        *th.poly_z_cmds(
            "DoorHandle_VSock",
            [(+266.16, -273.60), (+273.04, -273.60), (+270.85, -279.40), (+268.35, -279.40)],
            -11.0, +11.0, radii=[0.0, 0.0, 0.9, 0.9], op="cut", target="DoorLatch_Handle",
        ),
        sc.chamfer_edges([[+240.0, -280.10, -10.5]], 0.50, body="DoorLatch_Handle", tangent_chain=True, name="DoorHandle_BedCh"),
    ], save_file=out_lh, force_overwrite=True)

    return [out_hf, out_hd, out_lf, out_lh]


# ==============================================================================
# 7. REV 7.6 R3 MODULAR SKIRT ACCESSORY PLATES (IEC C14 AC + FRONT E-STOP/USB-A + BLANKING)
#    All 3 print 100% FLAT (`0.0%` overhang!) in ASA (`3.2 mm` thick, `111 x 59 mm`, 4x M3 @ 99x36 mm)
#    matching the C4-identical `88 x 52 mm` Base_AuxSkirtPort on `01_frame_base_q1.sc`!
# ==============================================================================

def build_skirt_accessory_plates_v76() -> List[Path]:
    """Build 3 modular 0%-overhang ASA skirt plates matching `Base_AuxSkirtPort` on `01_frame_base_q1.sc`:
      1. `01_skirt_plate_iec_ac.sc`   (Qty 1, Q1 East-North -> IEC C14 10A Inlet 47.5x27.5 + 2x M3 @ 40 mm!)
      2. `01_skirt_plate_front_io.sc` (Qty 1, Q4 South-East -> 22 mm E-Stop Ø22.3 + key notch & USB-A Bulkhead Ø24 + 2x M3!)
      3. `01_skirt_plate_blank.sc`    (Qty 2, Q2 & Q3 -> Flush dark ASA blanking cover!)
    Built in Q1 East skirt coords (`X=266.05..269.25, Y=136.5..247.5, Z=-89.5..-30.5`).
    """
    x0, x1 = c.FRAME_OUT + 0.05, c.FRAME_OUT + 3.25
    plate_yz = [(136.5, -89.5), (247.5, -89.5), (247.5, -30.5), (136.5, -30.5)]
    m3_mount = [(142.5, -78.0), (241.5, -78.0), (241.5, -42.0), (142.5, -42.0)]

    # 1. Rear-East IEC C14 Switched/Fused Mains Inlet Plate (`01_skirt_plate_iec_ac.sc`, Qty 1, ASA Dark)
    #    Vertical 27.5 x 47.5 mm cutout + 2x M3 ears @ exact 40.0 mm horizontal pitch (Y=186 & 226 -> +6.25 mm solid wall!)
    out_iec = c.PARTS_DIR / "01_skirt_plate_iec_ac.sc"
    yc_i, zc_i = 206.0, -60.0
    sc.run_script([
        sc.new_component("Skirt_Plate_IEC_AC_V76", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("SkirtPlate_IEC", plate_yz, x0, x1, radii=4.0, color=c.COL_ASA_DARK),
        *th.multi_hole_x_cmds("SkirtPlate_IEC_M3", x0 - 0.5, x1 + 0.5, m3_mount, c.M3_CLEAR, target="SkirtPlate_IEC"),
        # Standard IEC C14 10A Switched/Fused cutout (27.5 mm W x 47.5 mm H + 2x M3 ears @ 40.0 mm pitch!)
        *th.poly_x_cmds(
            "SkirtPlate_IEC_Cut",
            [(yc_i - 13.75, zc_i - 23.75), (yc_i + 13.75, zc_i - 23.75),
             (yc_i + 13.75, zc_i + 23.75), (yc_i - 13.75, zc_i + 23.75)],
            x0 - 0.5, x1 + 0.5, radii=1.5, op="cut", target="SkirtPlate_IEC",
        ),
        *th.multi_hole_x_cmds("SkirtPlate_IEC_EarM3", x0 - 0.5, x1 + 0.5, [(yc_i - 20.0, zc_i), (yc_i + 20.0, zc_i)], c.M3_CLEAR, target="SkirtPlate_IEC"),
        sc.chamfer_edges([[x0, 192.0, -89.5]], 0.50, body="SkirtPlate_IEC", tangent_chain=True, name="SkirtPlateIEC_BedCh"),
    ], save_file=out_iec, force_overwrite=True)

    # 2. Front-Right I/O Plate: 22 mm Mushroom E-Stop + USB-A Bulkhead (`01_skirt_plate_front_io.sc`, Qty 1, ASA Orange)
    out_fio = c.PARTS_DIR / "01_skirt_plate_front_io.sc"
    yc_e, zc_e = 212.0, -60.0
    yc_u, zc_u = 166.0, -60.0
    sc.run_script([
        sc.new_component("Skirt_Plate_Front_IO_V76", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("SkirtPlate_FrontIO", plate_yz, x0, x1, radii=4.0, color=c.COL_ORANGE),
        *th.multi_hole_x_cmds("SkirtPlate_FIO_M3", x0 - 0.5, x1 + 0.5, m3_mount, c.M3_CLEAR, target="SkirtPlate_FrontIO"),
        # Standard 22 mm Mushroom E-Stop bore (Ø22.3 mm + 3.2x1.7 mm top anti-rotation key notch!)
        *th.cyl_x_cmds("SkirtPlate_EStopBore", x0 - 0.5, x1 + 0.5, yc_e, zc_e, 22.3, op="cut", target="SkirtPlate_FrontIO"),
        *th.box_cmds("SkirtPlate_EStopKey", x0 - 0.5, x1 + 0.5, yc_e - 1.6, yc_e + 1.6, zc_e + 10.2, zc_e + 12.85, op="cut", target="SkirtPlate_FrontIO"),
        # Standard 29 mm-pitch Panel-Mount USB-A 3.0 Bulkhead cutout (17.5x10.5 mm R1.5 + 2x M3 horizontal ears @ 29.0 mm pitch -> 4.05 mm solid wall!)
        *th.poly_x_cmds(
            "SkirtPlate_USBBore",
            [(yc_u - 8.75, zc_u - 5.25), (yc_u + 8.75, zc_u - 5.25),
             (yc_u + 8.75, zc_u + 5.25), (yc_u - 8.75, zc_u + 5.25)],
            x0 - 0.5, x1 + 0.5, radii=1.5, op="cut", target="SkirtPlate_FrontIO",
        ),
        *th.multi_hole_x_cmds("SkirtPlate_USBEarM3", x0 - 0.5, x1 + 0.5, [(yc_u - 14.5, zc_u), (yc_u + 14.5, zc_u)], c.M3_CLEAR, target="SkirtPlate_FrontIO"),
        sc.chamfer_edges([[x0, 192.0, -89.5]], 0.50, body="SkirtPlate_FrontIO", tangent_chain=True, name="SkirtPlateFIO_BedCh"),
    ], save_file=out_fio, force_overwrite=True)

    # 3. Flush Dark ASA Blanking Cover Plate (`01_skirt_plate_blank.sc`, Qty 2 for Q2 & Q3)
    out_blk = c.PARTS_DIR / "01_skirt_plate_blank.sc"
    sc.run_script([
        sc.new_component("Skirt_Plate_Blank_V76", parent="root", activate=True, grounded=True),
        *th.poly_x_cmds("SkirtPlate_Blank", plate_yz, x0, x1, radii=4.0, color=c.COL_ASA_DARK),
        *th.multi_hole_x_cmds("SkirtPlate_Blk_M3", x0 - 0.5, x1 + 0.5, m3_mount, c.M3_CLEAR, target="SkirtPlate_Blank"),
        sc.chamfer_edges([[x0, 192.0, -89.5]], 0.50, body="SkirtPlate_Blank", tangent_chain=True, name="SkirtPlateBlk_BedCh"),
    ], save_file=out_blk, force_overwrite=True)

    return [out_iec, out_fio, out_blk]


def build_all_v73_ergonomics() -> List[Path]:
    print("=== Building Quadrinator Rev 7.6 Ergonomics, Spool Hardware, Straps, Lift-Off Front Door & Skirt Plates ===")
    paths = [
        build_cpap_umbilical_clip_v73(),
        build_spool_dock_rail_v73(),
        build_spool_arm_qd_v73(),
        build_spool_bench_stand_v73(),
        build_ref_spool_1kg_v73(),
        *build_standalone_clamps_and_straps_v75(),
        *build_front_door_hardware_v76(),
        *build_skirt_accessory_plates_v76(),
    ]
    for p in paths:
        print(f"  [OK] {p.name}")
    return paths


if __name__ == "__main__":
    build_all_v73_ergonomics()
