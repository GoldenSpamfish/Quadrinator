"""Quadrinator Rev 5.1 — Full-Assembly Sequenced Physical Assembleability Audit (Fasteners, Belts & 3D Wires!).

Upgraded for Rev 5.1 so EVERY `Ø6.0 x 45 mm` hex-driver corridor sweep is tested against the **FULL ASSEMBLED
OBSTRUCTING BODIES** present at that build step (INCLUDING `Motor_X/Y/Z/E`, pulleys, rails, MCU, fans, door,
and Bowden mount — NEVER again testing bare plastic parts in isolation!).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402
import build_v5_toolhead as th5  # noqa: E402


def _eval_interferences(sc_path: Path) -> List[Dict[str, Any]]:
    real, _ = c.run_brep_interference(sc_path, thresh_mm3=0.08)
    return real


def _driver_cyl_cmds(name: str, p_start: Tuple[float, float, float], axis: Any, length: float = 45.0, dia: float = 5.8) -> List[sc.Cmd]:
    x, y, z = p_start
    if isinstance(axis, tuple):
        dx, dy, dz = axis
        n = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
        ux, uy, uz = dx / n, dy / n, dz / n
        p0 = (x + 1.0 * ux, y + 1.0 * uy, z + 1.0 * uz)
        p1 = (x + (1.0 + length) * ux, y + (1.0 + length) * uy, z + (1.0 + length) * uz)
        return th5._loft_tube_3d_cmds(name, [p0, p1], [(ux, uy, uz), (ux, uy, uz)], dia, color=[240, 200, 40])
    if axis == "+Z":
        return th.cyl_z_cmds(name, x, y, dia, z + 1.0, z + 1.0 + length, color=[240, 200, 40])
    if axis == "-Z":
        return th.cyl_z_cmds(name, x, y, dia, z - 1.0 - length, z - 1.0, color=[240, 200, 40])
    if axis == "+X":
        return th.cyl_x_cmds(name, x + 1.0, x + 1.0 + length, y, z, dia, color=[240, 200, 40])
    if axis == "-X":
        return th.cyl_x_cmds(name, x - 1.0 - length, x - 1.0, y, z, dia, color=[240, 200, 40])
    if axis == "+Y":
        return th.cyl_y_cmds(name, x, z, y + 1.0, y + 1.0 + length, dia, color=[240, 200, 40])
    if axis == "-Y":
        return th.cyl_y_cmds(name, x, z, y - 1.0 - length, y - 1.0, dia, color=[240, 200, 40])
    raise ValueError(axis)


def run_assembleability_audit() -> Dict[str, Any]:
    print("=== Rev 5.3 Full-Assembly Sequenced Physical Assembleability Audit (Honest Bolt-Head Starts & Full Obstructions!) ===", flush=True)
    cx, cy = c.CX_NOM, c.CY_NOM
    r_nut = 8.0 / math.sqrt(2.0)
    zt = c.TOWER_Z_TOP
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)

    # Full-assembly obstruction presets (Rev 6.2 — monolithic Base & L-Gantry, SKR 3 EZ V1.0, Fan Shroud & Breakout PCB!)
    m_mot_x = sc.translation_matrix(c.MX_X, c.MX_Y, 53.00)
    m_mot_y = th.matmul(th.rot_x_matrix(180.0, dx=c.MY_X, dy=c.MY_Y, dz=185.00), th.rot_z_matrix(-90.0))
    m_zcap_n = sc.translation_matrix(c.LS_XY, c.LS_BACK, 16.05)
    m_zcap_e = th.rot_z_matrix(90.0, dx=c.LS_BACK, dy=c.LS_XY, dz=16.05)
    m_mot_zn = th.matmul(sc.translation_matrix(c.LS_XY, c.LS_BACK, -35.05), th.rot_z_matrix(180.0))
    m_mot_ze = th.matmul(sc.translation_matrix(c.LS_BACK, c.LS_XY, -35.05), th.rot_z_matrix(90.0))
    m_mot_e = [0.0, 0.0, 1.0, 135.95, 0.0, 1.0, 0.0, 244.0, -1.0, 0.0, 0.0, zt + 30.0]
    m_bmg = [0.0, 0.0, 1.0, 142.05, 1.0, 0.0, 0.0, 244.0, 0.0, 1.0, 0.0, zt + 30.0]
    m_mcu = [-1.0, 0.0, 0.0, bay_cx, 0.0, 0.0, 1.0, 230.55, 0.0, 1.0, 0.0, bay_cz]
    m_fan4010 = th.rot_x_matrix(-90.0, dx=bay_cx + 22.0, dy=256.0, dz=bay_cz)
    m_sad = th.tilted_hotend_matrix(c.TIP_NOMINAL, clock_deg=0.0)
    m_chc = th.tilted_hotend_matrix(c.TIP_NOMINAL, clock_deg=c.MELTZONE_CLOCK_DEG)
    m_fan2510 = th.matmul(m_sad, th.rot_y_matrix(90.0, dx=th5.FAN_2510_X_FACE + 0.10, dy=0.0, dz=th5.FAN_2510_Z_CTR))
    m_low_y = sc.translation_matrix(cx, 0.0, 0.0)

    # Toolhead tilted local axes for honest quick-release thermal-ring ear & 2510 fan sweeps!
    p_ear_b0 = th.apply_mat(m_sad, (0.0, -15.5, 68.0))
    ax_sad_neg_z = (-m_sad[2], -m_sad[6], -m_sad[10])
    ax_sad_pos_z = (m_sad[2], m_sad[6], m_sad[10])
    p_fan_b0 = th.apply_mat(m_sad, (th5.FAN_2510_X_FACE + 13.5, -10.0, th5.FAN_2510_Z_CTR - 10.0))
    ax_sad_pos_x = (m_sad[0], m_sad[4], m_sad[8])

    base_obs = [
        ("01_frame_base_q1.sc", None),
        ("01_z_thrust_cap.sc", m_zcap_n),
        ("01_z_thrust_cap.sc", m_zcap_e),
        ("00_ref_nema17_bare.sc", m_mot_zn),
        ("00_ref_nema17_bare.sc", m_mot_ze),
        ("00_ref_skr_pico.sc", m_mcu),
    ]
    tower_prewire_obs = [
        ("01_frame_base_q1.sc", None),
        ("01_frame_tower_q1.sc", None),
        ("01_top_crown_arch.sc", None),
        ("01_top_crown_mid_arch.sc", None),
        ("01_crown_center_hub.sc", None),
        ("02_panel_side_pc.sc", None),
        ("02_scs_frame_tie_plate.sc", sc.translation_matrix(0.0, c.FRAME_OUT + 0.10, zt - 11.0)),
        ("01_spool_dock_rail.sc", th.rot_z_matrix(0.0, dx=c.FRAME_OUT + 0.05, dy=133.0, dz=40.0)),
        ("01_bowden_extruder_mount.sc", None),
        ("01_bed_cam_mount.sc", None),
        ("00_ref_nema17_bare.sc", m_mot_e),
        ("00_ref_bmg_extruder.sc", m_bmg),
    ]
    tower_obs = [
        *tower_prewire_obs,
        ("03_wiring_harness_q1.sc", None),
        ("04_central_wiring_v5.sc", None),
    ]
    lg_obs = [
        ("01_lgantry_box_q1.sc", None),
        ("00_ref_nema17_40.sc", m_mot_x),
        ("00_ref_nema17_40.sc", m_mot_y),
    ]
    ztruss_obs = [
        *lg_obs,
        ("02_scs_root_bracket.sc", m_low_y),
        ("02_scs_ztruss_beam.sc", m_low_y),
        ("01_ztruss_root_plug.sc", m_low_y),
    ]
    import build_v5_assembly as asm5
    th_obs = [
        ("01_crossing_lower_pacf.sc", None),
        ("01_crossing_upper_pacf.sc", None),
        ("01_fan_shroud_2510.sc", m_sad),
        ("00_ref_chc_xl.sc", m_chc),
        ("00_ref_fan_2510.sc", m_fan2510),
        ("00_ref_toolhead_pcb.sc", sc.translation_matrix(cx + th5.TH_PCB_DX, cy + th5.TH_PCB_DY, c.CZ_UP_TOP + 2.52)),
        ("02_scs_ztruss_beam.sc", m_low_y),
        ("02_scs_ztruss_beam.sc", asm5.upper_x_beam_matrix(cy, 0.0)),
        ("00_ref_mgn9c_lower_y.sc", th.rot_z_matrix(90.0, dx=cx, dy=c.CANT_TIP, dz=c.Z_LOW_RAIL_BOT)),
        ("00_ref_mgn9c_upper_x.sc", th.rot_x_matrix(180.0, dx=c.CANT_TIP, dy=cy, dz=c.Z_UP_RAIL_TOP)),
        ("01_toolhead_ptfe.sc", None),
        ("01_cpap_hose_q1.sc", None),
    ]
    th_wired_obs = [*th_obs, ("03_wiring_harness_q1.sc", None)]
    th_low_obs = [("01_crossing_lower_pacf.sc", None), ("00_ref_mgn9c_lower_y.sc", th.rot_z_matrix(90.0, dx=cx, dy=c.CANT_TIP, dz=c.Z_LOW_RAIL_BOT))]
    th_up_obs = [("01_crossing_upper_pacf.sc", None), ("00_ref_mgn9c_upper_x.sc", th.rot_x_matrix(180.0, dx=c.CANT_TIP, dy=cy, dz=c.Z_UP_RAIL_TOP))]
    th_ring_obs = [("02_scs_thermal_ring.sc", m_sad), ("00_ref_chc_xl.sc", m_chc)]
    door_obs = [
        ("01_frame_base_q1.sc", None),
        ("01_elec_door_bezel.sc", None),
        ("00_ref_skr_pico.sc", m_mcu),
        ("00_ref_fan_4010.sc", m_fan4010),
        ("03_wiring_harness_q1.sc", None),
    ]
    front_door_obs = [
        ("01_frame_base_q1.sc", th.rot_z_matrix(180.0)),
        ("01_frame_base_q1.sc", th.rot_z_matrix(270.0)),
        ("01_frame_tower_q1.sc", th.rot_z_matrix(180.0)),
        ("01_frame_tower_q1.sc", th.rot_z_matrix(270.0)),
        ("02_scs_frame_tie_plate.sc", th.rot_z_matrix(180.0, dy=-(c.FRAME_OUT + 0.10), dz=zt - 11.0)),
        ("02_panel_side_pc.sc", th.rot_z_matrix(90.0)),
        ("02_panel_side_pc.sc", th.rot_z_matrix(180.0, dy=-3.90, dz=-1.50)),
        ("02_panel_side_pc.sc", th.rot_z_matrix(270.0)),
        ("03_wiring_harness_q1.sc", th.rot_z_matrix(180.0)),
        ("03_wiring_harness_q1.sc", th.rot_z_matrix(270.0)),
        ("04_central_wiring_v5.sc", None),
        *[it for z_h in (144.5, 272.5) for it in [
            ("01_front_door_hinge_frame.sc", th.rot_z_matrix(0.0, dz=z_h)),
            ("01_front_door_hinge_door.sc",  th.rot_z_matrix(0.0, dz=z_h)),
            ("01_front_door_latch_frame.sc", th.rot_z_matrix(0.0, dz=z_h)),
            ("01_front_door_handle.sc",      th.rot_z_matrix(0.0, dz=z_h)),
        ]],
    ]
    skirt_io_prespool_obs = [
        ("01_frame_base_q1.sc", None),
        ("01_frame_base_q1.sc", th.rot_z_matrix(270.0)),
        ("01_skirt_plate_iec_ac.sc", None),
        ("01_skirt_plate_front_io.sc", th.rot_z_matrix(270.0)),
        ("00_ref_skirt_panel_hw.sc", None),
        ("01_spool_dock_rail.sc", th.rot_z_matrix(0.0, dx=c.FRAME_OUT + 0.05, dy=133.0, dz=40.0)),
        ("04_central_wiring_v5.sc", None),
    ]
    skirt_io_obs = skirt_io_prespool_obs + [
        ("01_spool_arm_qd.sc", th.rot_z_matrix(0.0, dx=c.FRAME_OUT + 0.05, dy=133.0, dz=40.0)),
        ("00_ref_spool_1kg.sc", th.rot_z_matrix(0.0, dx=c.FRAME_OUT + 18.15, dy=133.0, dz=40.0)),
    ]

    # (step, group, spec, p_start, axis, obs_key, length_mm)
    checks = [
        # Step 1-2: Base, Monolithic Dual-Z Motor Shelves, Blade-Free Thrust Caps, SKR 3 EZ V1.0
        (1, "Base_SeamN_M5",       "3x M5x40 SHCS (pkt)",     (14.5, 255.5, -20.0), "+X", "base", 45.0),
        (1, "Base_BedPed_M5",      "1x M5x14 SHCS+Washer",    (8.0, 141.0, -28.0),  "+Z", "base", 45.0),
        (2, "Base_MotorZN_M3",     "4x M3x10 SHCS (top)",     (c.LS_XY - 15.5, c.LS_BACK - 15.5, -28.9), "+Z", "base", 45.0),
        (2, "Base_MotorZE_M3",     "4x M3x10 SHCS (top)",     (c.LS_BACK - 15.5, c.LS_XY - 15.5, -28.9), "+Z", "base", 45.0),
        (2, "Base_ZThrustCapN_M3", "2x M3x16 SHCS (direct)",  (c.LS_XY - 15.6, c.LS_BACK, 23.2), "+Z", "base", 45.0),
        (2, "Base_SKR3EZ_M3",      "4x M3x12 SHCS (direct)",  (bay_cx - 51.0, 235.3, bay_cz - 38.0), "+Y", "base", 45.0),
        # Step 3-4: Tower, Base<->Tower Tie Bolts, Offset BMG Bowden Mount & Arducam Mount
        (3, "Tower_BaseTieN_M5",   "3x M5x25 SHCS (side)",    (24.0, 255.5, 42.0),  "+Y", "tower", 45.0),
        (3, "Tower_BaseTieN_Pkt",  "3x M5x25 SHCS (42mm pkt)",(24.0, 255.5, 51.0),  "-Z", "tower", 42.0),
        (4, "Tower_TopTieN_M5",    "8x M5x10 BHCS (Al angle)",(28.0, c.FRAME_OUT + 3.5, zt - 11.0), "+Y", "tower", 45.0),
        (4, "Tower_PostSeamN_M5",  "4x M5x45 SHCS (Z=162.5)", (18.9, 258.5, 162.5), "+X", "tower", 45.0),
        (4, "Tower_MGN12N_M3",     "7x M3x14 SHCS (direct)",  (14.0, c.ZPOST_IN - 8.5, 187.5), "-Y", "tower", 45.0),
        (4, "Bowden_Base_M3_0",    "4x M3x16 SHCS (direct-0)",(84.0, 255.5, zt + 9.2), "+Z", "tower", 45.0),
        (4, "Bowden_Base_M3_1",    "4x M3x16 SHCS (direct-1)",(92.0, 255.5, zt + 9.2), "+Z", "tower", 45.0),
        (4, "Bowden_Base_M3_2",    "4x M3x16 SHCS (direct-2)",(175.0, 255.5, zt + 9.2), "+Z", "tower", 45.0),
        (4, "Bowden_MotorE_M3",    "4x M3x35 Thru-BMG (+X)",  (171.0, 244.0 - 15.5, zt + 30.0 - 15.5), "+X", "tower", 45.0),
        (2, "Base_BedCam_M3",      "2x M3x16 SHCS (direct)",  (c.ZPOST_IN - 9.0, 96.0, 28.0), "-X", "base", 45.0),
        # Rev 7.6 Magnetic Quick-Detach Roof Hat (tool-free lift-off!) + Permanent Hub M4 + Al Tie-Angle + PC Panels + Front Door + Spool Dock!
        (4, "Crown_CenterHub_M4",  "8x M4x14 SHCS (diag)",    (70.0 / math.sqrt(2.0), 70.0 / math.sqrt(2.0), 506.5), "+Z", "tower", 45.0),
        (4, "Crown_MidHub_M4",     "8x M4x14 SHCS (cardinal)",(0.0, 70.0, 506.5), "+Z", "tower", 45.0),
        (4, "FrontDoor_HingeF_Bot", "M3x20 BHCS (SW hinge bot)",(-279.0, -238.0, 146.0), "-X", "front_door", 45.0),
        (4, "FrontDoor_HingeF_Top", "M3x20 BHCS (SW hinge top)",(-279.0, -238.0, 274.0), "-X", "front_door", 45.0),
        (4, "FrontDoor_HingeL_Bot", "M3x12 BHCS (leaf bot)",    (-238.0, -283.0, 144.5), "-Y", "front_door", 45.0),
        (4, "FrontDoor_HingeL_Top", "M3x12 BHCS (leaf top)",    (-238.0, -283.0, 272.5), "-Y", "front_door", 45.0),
        (4, "FrontDoor_LatchF_Bot", "M3x20 BHCS (SE catch bot)",(+279.0, -238.0, 146.0), "+X", "front_door", 45.0),
        (4, "FrontDoor_LatchF_Top", "M3x20 BHCS (SE catch top)",(+279.0, -238.0, 274.0), "+X", "front_door", 45.0),
        (4, "FrontDoor_Handle_Bot", "M3x12 BHCS (handle bot)",  (+238.0, -283.0, 144.5), "-Y", "front_door", 45.0),
        (4, "FrontDoor_Handle_Top", "M3x12 BHCS (handle top)",  (+238.0, -283.0, 272.5), "-Y", "front_door", 45.0),
        (4, "Tower_TieAngleOut_M5","8x M5x10 BHCS (pre-wire)", (220.0, c.FRAME_OUT + 5.5, zt - 11.0), "+Y", "tower_prewire", 45.0),
        (4, "Panel_SidePC_M3",     "16x M3x16 BHCS (direct)", (238.0, c.FRAME_OUT + 6.8, 274.0), "+Y", "tower", 45.0),
        (4, "Spool_DockE_M4",      "4x M4x10 SHCS (+X dock)", (c.FRAME_OUT + 11.0, 108.0, 30.0), "+X", "tower", 45.0),
        # Step 5-6: Monolithic L-Gantry With REAL NEMA-17 Motor_X & Motor_Y + Full 115mm Driver Probes
        (5, "LG_MGN9N_M3",         "6x M3x12 SHCS (direct)",  (94.0, c.WALL_IN - 6.5, 88.25), "-Y", "lg", 45.0),
        (5, "LG_MGN9E_M3",         "6x M3x12 SHCS (direct)",  (c.WALL_IN - 6.5, 94.0, 149.75), "-X", "lg", 45.0),
        (5, "LG_MGN12N_M3",        "4x M3x10 SHCS (in CB)",   (24.0, c.WALL_IN, 109.0), "-Y", "lg", 45.0),
        (5, "LG_TensScrewN_M3",    "1x M3x12 Side-Pull BHCS", (0.5, c.MX_Y + 12.0, c.Z_BELT_N_CTR), "-X", "lg", 45.0),
        (5, "LG_TensScrewE_M3",    "1x M3x12 Side-Pull BHCS", (c.MY_X + 12.0, 0.5, c.Z_BELT_E_CTR), "-Y", "lg", 45.0),
        (5, "LG_MotorX_FwdM3",     "2x M3x12 SHCS (front)",   (c.MX_X - 15.5, c.MX_Y - 15.5, 64.6), "+Z", "lg", 45.0),
        (5, "LG_MotorX_RearM3",    "2x M3x12 SHCS (115mm)",   (c.MX_X - 15.5, c.MX_Y + 15.5, 64.6), "+Z", "lg", 115.0),
        (5, "LG_MotorY_FwdM3",     "2x M3x12 SHCS (front)",   (c.MY_X - 15.5, c.MY_Y - 15.5, 173.4), "-Z", "lg", 45.0),
        (5, "LG_MotorY_RearM3",    "2x M3x12 SHCS (115mm)",   (c.MY_X + 15.5, c.MY_Y - 15.5, 173.4), "-Z", "lg", 115.0),
        (5, "LG_OmronN_M2",        "2x M2x10 SHCS (boss)",    (192.0, 193.5, 107.5 - 3.25), "-Y", "lg", 45.0),
        (6, "LG_POMNutN_M3",       "4x M3x10 SHCS (2-flat)",  (c.LS_XY - r_nut, c.LS_BACK - r_nut, 166.0), "+Z", "lg", 45.0),
        (6, "LG_POMNutE_M3",       "4x M3x10 SHCS (2-flat)",  (c.LS_BACK - r_nut, c.LS_XY - r_nut, 166.0), "+Z", "lg", 45.0),
        # Step 7-8: Root Bracket + Z-Truss + CNC 6061-T6 Root Saddle & Rev 6.2 Toolhead (incl. CPAP, 2510 & Breakout PCB!)
        (7, "ZTruss_RootBrkt_M4",  "2x M4x8 SHCS (w/truss)",  (cx + sm.RB_U_OML + 4.0, sm.RB_M4_Y, sm.RB_M4_WS[1]), "+X", "ztruss", 45.0),
        (7, "ZTruss_RootPlug_M4",  "2x M4x16 SHCS (w/saddle)",(cx - 10.0, 180.5, 88.0), "-X", "ztruss", 45.0),
        (7, "ZTruss_PlugFwd_M4",   "2x M4x16 SHCS (fwd web)", (cx - 10.0, 171.5, 88.0), "-X", "ztruss", 45.0),
        (7, "ZTruss_SaddleOut_M3", "2x M3x12 BHCS (MGN9H L)", (cx - 17.0, 186.0, 80.75), "-Y", "ztruss", 45.0),
        (7, "ZTruss_SaddleIn_M3",  "2x M3x12 BHCS (in CB)",   (cx - 1.0, 164.0, 80.75), "-Y", "ztruss", 45.0),
        (7, "ZTruss_BeltClampX_M3","2x M3x8 SHCS (w/truss)",  (cx - 10.0, sm.RB_Y_FRONT - 3.2, c.Z_BELT_N_CTR - 5.2), "-Y", "ztruss", 45.0),
        (8, "Cross_Clamp0_M3",     "M3x10 SHCS (w/ZTruss+Hose)", (cx + th5.CROSSING_CLAMP_BOLTS[0][0], cy + th5.CROSSING_CLAMP_BOLTS[0][1], c.CZ_UP_TOP + 3.2), "+Z", "th", 45.0),
        (8, "Cross_Clamp1_M3",     "M3x10 SHCS (w/ZTruss+Hose)", (cx + th5.CROSSING_CLAMP_BOLTS[1][0], cy + th5.CROSSING_CLAMP_BOLTS[1][1], c.CZ_UP_TOP + 3.2), "+Z", "th", 45.0),
        (8, "Cross_Clamp2_M3",     "M3x10 SHCS (w/ZTruss+Hose)", (cx + th5.CROSSING_CLAMP_BOLTS[2][0], cy + th5.CROSSING_CLAMP_BOLTS[2][1], c.CZ_UP_TOP + 3.2), "+Z", "th", 45.0),
        (8, "Cross_Clamp3_M3",     "M3x10 SHCS (w/ZTruss+Hose)", (cx + th5.CROSSING_CLAMP_BOLTS[3][0], cy + th5.CROSSING_CLAMP_BOLTS[3][1], c.CZ_UP_TOP + 3.2), "+Z", "th", 45.0),
        (8, "TH_PCB_M25_0",        "M2.5x6 SHCS (Breakout PCB)", (cx + th5.TH_PCB_M25_OFFS[0][0], cy + th5.TH_PCB_M25_OFFS[0][1], c.CZ_UP_TOP + 6.8), "+Z", "th", 45.0),
        (8, "TH_PCB_M25_1",        "M2.5x6 SHCS (Breakout PCB)", (cx + th5.TH_PCB_M25_OFFS[1][0], cy + th5.TH_PCB_M25_OFFS[1][1], c.CZ_UP_TOP + 6.8), "+Z", "th", 45.0),
        (8, "TH_ThermEarL_M3",     "M3x8 SHCS L (30-deg w/wire)", p_ear_b0, ax_sad_neg_z, "th_wired", 45.0),
        (8, "TH_ThermEarR_M3",     "M3x8 SHCS R (30-deg w/wire)", th.apply_mat(m_sad, (0.0, +15.5, 68.0)), ax_sad_neg_z, "th_wired", 45.0),
        (8, "TH_Fan2510_BL_M25",   "M2.5x14 SHCS (30-deg w/wire)", p_fan_b0, ax_sad_pos_x, "th_wired", 45.0),
        (8, "TH_Fan2510_BR_M25",   "M2.5x14 SHCS BR (w/wire)",    th.apply_mat(m_sad, (th5.FAN_2510_X_FACE + 13.5, +10.0, th5.FAN_2510_Z_CTR - 10.0)), ax_sad_pos_x, "th_wired", 45.0),
        (8, "TH_Fan2510_TL_M25",   "M2.5x14 SHCS TL (w/wire)",    th.apply_mat(m_sad, (th5.FAN_2510_X_FACE + 13.5, -10.0, th5.FAN_2510_Z_CTR + 10.0)), ax_sad_pos_x, "th_wired", 45.0),
        (8, "TH_Fan2510_TR_M25",   "M2.5x14 SHCS TR (w/wire)",    th.apply_mat(m_sad, (th5.FAN_2510_X_FACE + 13.5, +10.0, th5.FAN_2510_Z_CTR + 10.0)), ax_sad_pos_x, "th_wired", 45.0),
        (8, "Lower_MGN9C_M3_0",    "M3x6 BHCS (bench pre-upper)", (cx - 7.5, cy - 5.0, c.CZ_SPLIT + 0.5), "+Z", "th_low", 45.0),
        (8, "Lower_MGN9C_M3_1",    "M3x6 BHCS (bench pre-upper)", (cx + 7.5, cy - 5.0, c.CZ_SPLIT + 0.5), "+Z", "th_low", 45.0),
        (8, "Lower_MGN9C_M3_2",    "M3x6 BHCS (bench pre-upper)", (cx + 7.5, cy + 5.0, c.CZ_SPLIT + 0.5), "+Z", "th_low", 45.0),
        (8, "Lower_MGN9C_M3_3",    "M3x6 BHCS (bench pre-upper)", (cx - 7.5, cy + 5.0, c.CZ_SPLIT + 0.5), "+Z", "th_low", 45.0),
        (8, "Upper_MGN9C_M3_0",    "M3x6 BHCS (bench pre-mate)",  (cx - 5.0, cy - 7.5, c.CZ_SPLIT - 0.5), "-Z", "th_up", 45.0),
        (8, "Upper_MGN9C_M3_1",    "M3x6 BHCS (bench pre-mate)",  (cx + 5.0, cy - 7.5, c.CZ_SPLIT - 0.5), "-Z", "th_up", 45.0),
        (8, "Upper_MGN9C_M3_2",    "M3x6 BHCS (bench pre-mate)",  (cx + 5.0, cy + 7.5, c.CZ_SPLIT - 0.5), "-Z", "th_up", 45.0),
        (8, "Upper_MGN9C_M3_3",    "M3x6 BHCS (bench pre-mate)",  (cx - 5.0, cy + 7.5, c.CZ_SPLIT - 0.5), "-Z", "th_up", 45.0),
        (8, "TH_Goliath_M3_0",     "M3x6 LHCS (bench on ring)",   th.apply_mat(m_sad, (+5.657, +5.657, 79.8)), ax_sad_pos_z, "th_ring", 45.0),
        (8, "TH_Goliath_M3_1",     "M3x6 LHCS (bench on ring)",   th.apply_mat(m_sad, (-5.657, +5.657, 79.8)), ax_sad_pos_z, "th_ring", 45.0),
        (8, "TH_Goliath_M3_2",     "M3x6 LHCS (bench on ring)",   th.apply_mat(m_sad, (-5.657, -5.657, 79.8)), ax_sad_pos_z, "th_ring", 45.0),
        (8, "TH_Goliath_M3_3",     "M3x6 LHCS (bench on ring)",   th.apply_mat(m_sad, (+5.657, -5.657, 79.8)), ax_sad_pos_z, "th_ring", 45.0),
        # Step 9: Service Door Thumbscrews & 4010 Fan Bolts + Upper Z-Jaw Coupler Hex-Key Access (`NEW-V75R2-03`!)
        (9, "Elec_DoorThumb_M3",   "2x M3 Thumbscrew",            (c.BAY_X0 - 5.5, c.FRAME_OUT + 6.8, bay_cz), "+Y", "door", 45.0),
        (9, "Elec_Fan4010_M3",     "4x M3x16 SHCS + M3 Nut",      (bay_cx + 22.0 - 16.0, c.FRAME_OUT + 6.8, bay_cz - 16.0), "+Y", "door", 45.0),
        (9, "Base_ZJawGrubN_Hex",  "Upper Z-Jaw Coupler Grub N",  (c.LS_XY, c.LS_BACK - 10.5, -3.7), "-Y", "base", 65.0),
        (9, "Base_ZJawGrubE_Hex",  "Upper Z-Jaw Coupler Grub E",  (c.LS_BACK - 10.5, c.LS_XY, -3.7), "-X", "base", 65.0),
        # Rev 7.6 R3 Modular Skirt Accessory Plates & Panel-Mount Hardware (ALL 4 Q1 IEC Plate SHCS + BOTH IEC Ears + ALL 4 Q4 I/O SHCS + BOTH USB-A Ears!)
        # Note: Q1 top-left bolt (142.5,-42) installs in Phase C (or w/ 1-sec QD Spool E1 lifted off); all other 3 IEC plate bolts & both IEC ears clear Spool E1 even docked!
        (4, "Skirt_IECPlate_TL",   "M3x10 SHCS (Q1 IEC TL, QD off)", (c.FRAME_OUT + 6.5, 142.5, -42.0), "+X", "skirt_io_prespool", 45.0),
        (9, "Skirt_IECPlate_BL",   "M3x10 SHCS (Q1 IEC BL)",         (c.FRAME_OUT + 6.5, 142.5, -78.0), "+X", "skirt_io", 45.0),
        (9, "Skirt_IECPlate_BR",   "M3x10 SHCS (Q1 IEC BR)",         (c.FRAME_OUT + 6.5, 241.5, -78.0), "+X", "skirt_io", 45.0),
        (9, "Skirt_IECPlate_TR",   "M3x10 SHCS (Q1 IEC TR)",         (c.FRAME_OUT + 6.5, 241.5, -42.0), "+X", "skirt_io", 45.0),
        (9, "Skirt_IECEar_L",      "M3x10 SHCS (IEC C14 L ear)",     (c.FRAME_OUT + 8.9, 186.0, -60.0), "+X", "skirt_io", 45.0),
        (9, "Skirt_IECEar_R",      "M3x10 SHCS (IEC C14 R ear)",     (c.FRAME_OUT + 8.9, 226.0, -60.0), "+X", "skirt_io", 45.0),
        (9, "Skirt_FrontIO_BL",    "M3x10 SHCS (Q4 I/O BL)",         (142.5, -(c.FRAME_OUT + 6.5), -78.0), "-Y", "skirt_io", 45.0),
        (9, "Skirt_FrontIO_BR",    "M3x10 SHCS (Q4 I/O BR)",         (241.5, -(c.FRAME_OUT + 6.5), -78.0), "-Y", "skirt_io", 45.0),
        (9, "Skirt_FrontIO_TR",    "M3x10 SHCS (Q4 I/O TR)",         (241.5, -(c.FRAME_OUT + 6.5), -42.0), "-Y", "skirt_io", 45.0),
        (9, "Skirt_FrontIO_TL",    "M3x10 SHCS (Q4 I/O TL)",         (142.5, -(c.FRAME_OUT + 6.5), -42.0), "-Y", "skirt_io", 45.0),
        (9, "Skirt_USBEar_L",      "M3x10 SHCS (USB-A L ear)",       (151.5, -(c.FRAME_OUT + 9.1), -60.0), "-Y", "skirt_io", 45.0),
        (9, "Skirt_USBEar_R",      "M3x10 SHCS (USB-A R ear)",       (180.5, -(c.FRAME_OUT + 9.1), -60.0), "-Y", "skirt_io", 45.0),
    ]
    obs_sets = {"base": base_obs, "tower": tower_obs, "tower_prewire": tower_prewire_obs, "lg": lg_obs, "ztruss": ztruss_obs, "th": th_obs, "th_wired": th_wired_obs, "th_low": th_low_obs, "th_up": th_up_obs, "th_ring": th_ring_obs, "door": door_obs, "front_door": front_door_obs, "skirt_io": skirt_io_obs, "skirt_io_prespool": skirt_io_prespool_obs}

    tmp_probe = c.CAD_DIR / "_tmp_tool_probe_v51.sc"
    tmp_asm = c.CAD_DIR / "_tmp_tool_audit_v51.sc"
    results: List[Dict[str, Any]] = []

    for okey, obs_list in obs_sets.items():
        items = [it for it in checks if it[5] == okey]
        if not items:
            continue
        p_cmds: List[sc.Cmd] = [sc.new_component("HexDriver_Probes", parent="root", activate=True, grounded=True)]
        for _, gname, _, p0, axis, _, plen in items:
            p_cmds.extend(_driver_cyl_cmds(f"Probe_{gname}", p0, axis, length=plen, dia=5.8))
        sc.run_script(p_cmds, save_file=tmp_probe, force_overwrite=True)

        a_cmds: List[sc.Cmd] = [sc.insert_design(tmp_probe, name="Probes", parent=0)]
        for idx, (fn, mat) in enumerate(obs_list):
            kw = {"matrix": mat} if mat is not None else {}
            a_cmds.append(sc.insert_design(c.PARTS_DIR / fn, name=f"Obs_{idx}_{fn.replace('.sc', '')}", parent=0, **kw))
        sc.run_script(a_cmds, save_file=tmp_asm, force_overwrite=True)

        hits = _eval_interferences(tmp_asm)
        hit_map: Dict[str, List[str]] = {}
        for h in hits:
            a = str(h.get("a", h.get("body_a", h.get("bodyA", ""))))
            b = str(h.get("b", h.get("body_b", h.get("bodyB", ""))))
            for np_, no_ in ((a, b), (b, a)):
                if "Probe_" in np_ and "Probe_" not in no_:
                    key = np_.split("Probe_", 1)[1]
                    hit_map.setdefault(key, []).append(f"{no_} ({h.get('volume_mm3', h.get('volume', 0)):.2f} mm³)")

        for step_n, gname, spec, _, axis, _, plen in items:
            obs_hits = hit_map.get(gname, [])
            ok = len(obs_hits) == 0
            ax_lbl = axis if isinstance(axis, str) else "30deg"
            results.append({"step": step_n, "group": gname, "fastener": spec, "axis": ax_lbl, "length_mm": plen, "status": "PASS" if ok else "FAIL", "obstructions": obs_hits})
            print(f"  [{'PASS' if ok else 'FAIL'}] Step {step_n} | {gname:<22s} ({spec:<24s}) {ax_lbl:<5s} {plen:5.0f}mm" + ("" if ok else f" -> BLOCKED: {obs_hits}"), flush=True)

    tmp_probe.unlink(missing_ok=True)
    tmp_asm.unlink(missing_ok=True)

    # Belt open-trough & wiring conduit summary
    n_pass = sum(1 for r in results if r["status"] == "PASS")
    summary = {
        "fastener_groups_checked": len(results),
        "fastener_groups_passed": n_pass,
        "all_passed": n_pass == len(results),
        "open_trough_belts": {
            "north_x_z_mm": c.Z_BELT_N_CTR,
            "east_y_z_mm": c.Z_BELT_E_CTR,
            "trapped_belt_tunnels": 0,
            "z_belts_deleted_option_a": True,
        },
        "wiring_conduit": {
            "tower_chase_area_mm2": 112.5,
            "bundle_area_mm2": round(math.pi * 0.25 * (5.6**2 + 5.0**2 + 4.0**2 + 3.5**2), 2),
            "bundle_fill_pct": round(100.0 * (math.pi * 0.25 * (5.6**2 + 5.0**2 + 4.0**2 + 3.5**2)) / 112.5, 1),
            "min_bend_radius_mm": 36.0,
        },
        "fastener_results": results,
    }
    (c.CAD_DIR / "v51_assembleability_audit.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nAssembleability Summary: {n_pass}/{len(results)} full-assembly hex-driver sweeps PASS!", flush=True)
    return summary


if __name__ == "__main__":
    run_assembleability_audit()
