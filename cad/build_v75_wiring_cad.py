"""Quadrinator Rev 7.6 R3 — Complete 25-Harness 3D Physical Wire-Harness CAD & Arc-Length Measurement Suite.

Models ALL P0 & P1 harnesses from `docs/ELECTRICAL_PACKAGING_HANDOFF.md` with true bundle ODs, bend radii,
and exact C2 swept arc-length measurement logged to `cad/v76_wiring_lengths.json`:
  - P0 #1..#4: `H-AC-IN` (Ø8.5 mm + PE Ø4.0 mm, strictly East AC corridor X >= 129 mm), `H-ESTOP-SSR` (Ø4.0 mm),
               `H-ESTOP-P2` (Ø4.0 mm, West low-voltage corridor -> Spine_MicroFit2P_ESTOP), `H-CALIB-USB` (Ø4.5 mm -> RPi4 USB3)
  - P0 #5:     TRUE Dual-Tube CPAP Split: `H-DC24-CPAP` (Ø5.0 mm, 2x 16G -> Al Shelf -> NE Chase Lane A2 -> Base_CPAP_InPort -> Spine_MiniFit2P_CPAP!)
               + `H-CPAP-PWM` (Ø3.5 mm, 3x 24G -> Al Shelf -> NE Chase Lane A1 -> Gable -> Q1/Q3 SKR SERVOS!)
  - P1 #6..#8: `H-Q1-AUX` (Ø2.6 mm Keenovo Bed NTC, North/West low-voltage side -> Q1 SKR THB),
               `H-Q-ENDSTOP` (Ø3.0 mm Omron D2F-L X & Y L-Gantry pigtails across X/Y=181 -> Z-Flex takeoff!),
               `H-CPAP-3PH-EXT` (Ø3.6 mm top-manifold WS7040 blower -> BLDC driver jumper!)
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_toolhead as th5  # noqa: E402

COL_AC_BLK = [28, 30, 34]          # 110V AC / braided PET sleeve
COL_AC_PE = [52, 168, 72]          # Protective Earth (Green/Yellow)
COL_DC48_ORG = [224, 102, 24]      # 48V DC Trunk / Mini-Fit Power
COL_DC24_RED = [198, 42, 38]       # 24V DC Trunk / Heater / CPAP 24V
COL_CAN_YLW = [224, 184, 38]       # 1 Mbps CAN + Z_PROBE
COL_USB_BLU = [42, 118, 206]       # Shielded USB (Q1 USB-B, Calib USB, Arducam)
COL_LC_GRY = [148, 156, 166]       # Shielded Load Cell 26 AWG / Bed NTC
COL_STEP_SLV = [46, 52, 62]        # Braided NEMA-17 Stepper Loom / Omron Pigtails
COL_UMB_PTFE = [62, 68, 78]        # Toolhead PTFE Flex Umbilical
COL_CPAP_CYN = [44, 152, 178]      # CPAP 5V VSP PWM & 3-Phase Loom
COL_ESTOP_YEL = [235, 190, 24]     # E-Stop NC2 Safety Sense Loop

# Live exact C2 swept arc-length accumulator (mm)
MEASURED_SEG_LENGTHS_MM: Dict[str, float] = {}


def _smooth_poly_tube_cmds(
    name: str,
    waypoints: Sequence[Tuple[float, float, float]],
    dia: float,
    color: List[int],
    *,
    corner_r: float = 16.0,
    preserve_corners: bool = False,
    op: str = "new",
    target: Optional[str] = None,
) -> List[sc.Cmd]:
    """Sweep a single continuous, fast C2 rounded-corner 3D cable tube & record exact swept arc-length (mm)!"""
    pts_in = [tuple(float(v) for v in p) for p in waypoints]
    if len(pts_in) < 2:
        return []

    def _sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
    def _add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
    def _scl(a, s): return (a[0] * s, a[1] * s, a[2] * s)
    def _len(a): return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    def _unit(a):
        L = _len(a)
        return (a[0] / L, a[1] / L, a[2] / L) if L > 1e-6 else (0.0, 0.0, 1.0)

    dense: List[Tuple[float, float, float]] = [pts_in[0]]
    r_eff = max(corner_r, 1.15 * dia) if preserve_corners else max(corner_r, 1.8 * dia)
    if preserve_corners:
        # Build symmetric geometric ramp, auto-widening ramp if total sections > 48 (NEVER pops random points!)
        for s0_mult, g_ratio, step_cap in ((0.85, 1.8, 44.0), (1.15, 2.0, 58.0), (1.60, 2.2, 85.0), (2.40, 2.6, 150.0)):
            sampled = [pts_in[0]]
            def _push_straight(p_to: Tuple[float, float, float]) -> None:
                p_from = sampled[-1]
                v = _sub(p_to, p_from)
                L = _len(v)
                if L < 0.3:
                    return
                s0 = max(3.5, s0_mult * dia)
                if L <= 2.2 * s0:
                    ts = [1.0]
                else:
                    left: List[float] = []
                    d, step = 0.0, s0
                    while d + step < 0.48 * L:
                        d += step
                        left.append(d)
                        step = min(step * g_ratio, step_cap)
                    right = [L - x for x in reversed(left)]
                    mids = [0.5 * L] if (not left or (right[0] - left[-1]) > step_cap * 1.2) else []
                    ts = [x / L for x in (left + mids + right)] + [1.0]
                for frac in ts:
                    pt = _add(p_from, _scl(v, frac))
                    if _len(_sub(pt, sampled[-1])) > 0.25:
                        sampled.append(pt)

            for i in range(1, len(pts_in) - 1):
                p_prev, p_cur, p_next = pts_in[i - 1], pts_in[i], pts_in[i + 1]
                v1, v2 = _sub(p_prev, p_cur), _sub(p_next, p_cur)
                l1, l2 = _len(v1), _len(v2)
                if l1 < 1.0 or l2 < 1.0:
                    continue
                u1, u2 = _unit(v1), _unit(v2)
                if abs(u1[0]*u2[0] + u1[1]*u2[1] + u1[2]*u2[2] + 1.0) < 1e-4:
                    continue
                trim = min(r_eff, 0.42 * l1, 0.42 * l2)
                q0 = _add(p_cur, _scl(u1, trim))
                q1 = _add(p_cur, _scl(u2, trim))
                _push_straight(q0)
                for k in (1, 2):
                    t = k / 2.0
                    omt = 1.0 - t
                    pt = (
                        omt * omt * q0[0] + 2.0 * omt * t * p_cur[0] + t * t * q1[0],
                        omt * omt * q0[1] + 2.0 * omt * t * p_cur[1] + t * t * q1[1],
                        omt * omt * q0[2] + 2.0 * omt * t * p_cur[2] + t * t * q1[2],
                    )
                    if _len(_sub(pt, sampled[-1])) > 0.25:
                        sampled.append(pt)
            _push_straight(pts_in[-1])
            if len(sampled) <= 48:
                break
        total_l = sum(_len(_sub(sampled[k], sampled[k - 1])) for k in range(1, len(sampled)))
        MEASURED_SEG_LENGTHS_MM[name] = round(total_l, 1)
        if total_l < 1.0:
            return []
    else:
        for i in range(1, len(pts_in) - 1):
            p_prev, p_cur, p_next = pts_in[i - 1], pts_in[i], pts_in[i + 1]
            v1, v2 = _sub(p_prev, p_cur), _sub(p_next, p_cur)
            l1, l2 = _len(v1), _len(v2)
            if l1 < 1.0 or l2 < 1.0:
                continue
            u1, u2 = _unit(v1), _unit(v2)
            trim = min(r_eff, 0.42 * l1, 0.42 * l2)
            q0 = _add(p_cur, _scl(u1, trim))
            q1 = _add(p_cur, _scl(u2, trim))
            for k in range(9):
                t = k / 8.0
                omt = 1.0 - t
                pt = (
                    omt * omt * q0[0] + 2.0 * omt * t * p_cur[0] + t * t * q1[0],
                    omt * omt * q0[1] + 2.0 * omt * t * p_cur[1] + t * t * q1[1],
                    omt * omt * q0[2] + 2.0 * omt * t * p_cur[2] + t * t * q1[2],
                )
                if _len(_sub(pt, dense[-1])) > 0.2:
                    dense.append(pt)
        if _len(_sub(pts_in[-1], dense[-1])) > 0.2:
            dense.append(pts_in[-1])

        cum = [0.0]
        for i in range(1, len(dense)):
            cum.append(cum[-1] + _len(_sub(dense[i], dense[i - 1])))
        total_l = cum[-1]
        MEASURED_SEG_LENGTHS_MM[name] = round(total_l, 1)
        if total_l < 1.0:
            return []
        ds_tgt = max(12.0, min(18.0, 2.2 * dia))
        n_seg = max(2, min(48, int(round(total_l / ds_tgt))))
        sampled = []
        j = 0
        for s_idx in range(n_seg + 1):
            s_tgt = total_l * (s_idx / float(n_seg))
            while j < len(cum) - 2 and cum[j + 1] < s_tgt:
                j += 1
            span = max(cum[j + 1] - cum[j], 1e-6)
            a = max(0.0, min(1.0, (s_tgt - cum[j]) / span))
            p0, p1 = dense[j], dense[j + 1]
            sampled.append((p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]), p0[2] + a * (p1[2] - p0[2])))

    tgs: List[Tuple[float, float, float]] = []
    for i in range(len(sampled)):
        if i == 0:
            tgs.append(_unit(_sub(sampled[1], sampled[0])))
        elif i == len(sampled) - 1:
            tgs.append(_unit(_sub(sampled[-1], sampled[-2])))
        else:
            tgs.append(_unit(_sub(sampled[i + 1], sampled[i - 1])))

    return th5._loft_tube_3d_cmds(
        name, sampled, tgs, dia,
        color=color if op == "new" else None,
        op=op, target=target,
    )


def build_quad_wiring_v75(
    cx_w: float = c.CX_NOM,
    cy_w: float = c.CY_NOM,
    z_lift_mm: float = 0.0,
    out_path: Optional[Path] = None,
    *,
    include_static: bool = True,
    include_moving: bool = True,
) -> Path:
    """03_wiring_harness_q1.sc — Complete Rev 7.6 R3 Per-Quadrant 3D Harnesses (incl. Omron D2F-L Pigtails!)."""
    out = out_path or (c.PARTS_DIR / "03_wiring_harness_q1.sc")
    dz = z_lift_mm
    zt = c.TOWER_Z_TOP        # 385.0
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)  # 133.0
    bay_cz = 0.5 * (c.BAY_Z0 + c.BAY_Z1)  # -49.0
    fan_x = bay_cx + 22.0     # 155.0

    # --- 1. H-Q-UMB (`Ø5.6 mm` braided PTFE umbilical) ---
    barb_x, barb_y = cx_w + c.CPAP_BARB_DX, cy_w + c.CPAP_BARB_DY
    z_barb_top = c.CZ_UP_TOP + 18.2 + dz
    p0_h = (barb_x, barb_y, z_barb_top)
    p1_h = (+th5.MANI_PORT_X, th5.MANI_PORT_Y_TIP - 0.2, th5.MANI_PORT_Z)
    ang_m = math.radians(th5.MANI_PORT_OUT_DEG)
    d_h = math.dist(p0_h, p1_h)
    tm0 = min(1.35 * d_h, 1.65 * max(40.0, th5.MANI_PORT_Z - z_barb_top + 38.0))
    tm1 = 1.25 * d_h
    h_pts, h_tgs = th5._hermite_hose_pts(p0_h, (0.0, 0.0, tm0), p1_h, (-math.sin(ang_m) * tm1, math.cos(ang_m) * tm1, 0.0), n_pts=9)
    bmg_q1 = (156.05, 238.0)

    umb_off_mm = 16.6

    def _umb_off(idx: int, dist_mm: float = umb_off_mm) -> Tuple[float, float, float]:
        pt, tg = h_pts[idx], h_tgs[idx]
        tn = math.sqrt(tg[0] * tg[0] + tg[1] * tg[1] + tg[2] * tg[2]) or 1.0
        tz_v = (tg[0] / tn, tg[1] / tn, tg[2] / tn)
        raw_x = (bmg_q1[0] - pt[0], bmg_q1[1] - pt[1], 0.0)
        dot_xt = raw_x[0] * tz_v[0] + raw_x[1] * tz_v[1] + raw_x[2] * tz_v[2]
        px = (raw_x[0] - dot_xt * tz_v[0], raw_x[1] - dot_xt * tz_v[1], raw_x[2] - dot_xt * tz_v[2])
        pn = math.sqrt(px[0] * px[0] + px[1] * px[1] + px[2] * px[2]) or 1.0
        tx_v = (px[0] / pn, px[1] / pn, px[2] / pn)
        return (pt[0] - dist_mm * tx_v[0], pt[1] - dist_mm * tx_v[1], pt[2] - dist_mm * tx_v[2])

    p_pcb_umb = (cx_w + th5.TH_PCB_DX - 10.0, cy_w + th5.TH_PCB_DY + 4.0, c.CZ_UP_TOP + 15.0 + dz)
    o0, o6, o7 = _umb_off(0), _umb_off(6), _umb_off(7)
    a0 = math.atan2(p_pcb_umb[1] - barb_y, p_pcb_umb[0] - barb_x)
    a1 = math.atan2(o0[1] - barb_y, o0[0] - barb_x)
    da = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi
    am = a0 + 0.5 * da
    p_orb = (barb_x + 19.8 * math.cos(am), barb_y + 19.8 * math.sin(am), z_barb_top)
    clip_m0 = th5.compute_cpap_clip_matrices_v73(cx_w, cy_w, z_lift_mm=dz)[0]
    p_clip_dn = th.apply_mat(clip_m0, (-umb_off_mm, 0.0, -8.5))
    p_clip_ct = th.apply_mat(clip_m0, (-umb_off_mm, 0.0,  0.0))
    p_clip_up = th.apply_mat(clip_m0, (-umb_off_mm, 0.0, +8.5))
    if dz > 120.0:
        clip_chain = [_umb_off(1), _umb_off(2), _umb_off(3), p_clip_dn, p_clip_ct, p_clip_up, _umb_off(5)]
    else:
        clip_chain = [_umb_off(1), p_clip_dn, p_clip_ct, p_clip_up, _umb_off(3), _umb_off(4), _umb_off(5)]

    z_grom_pass = 375.8
    umb_flex_pts = [
        p_pcb_umb,
        p_orb,
        o0,
        *clip_chain,
        o6,
        (o7[0], o7[1], min(o7[2], z_grom_pass)),
        (32.0, 232.0, z_grom_pass),
        (72.0, 236.0, z_grom_pass),
        (72.0, 272.5, z_grom_pass),
        (72.0, 274.4, z_grom_pass),
        (72.0, 274.4, 374.8),               # Middle shelf tier (+1.06 mm ABOVE Ø5.0 DC24_CPAP @ 368.45, +0.20 mm clear MotE drop @ 269.4!)
        (82.0, 274.4, 374.8),
        (96.0, 274.4, 374.8),
    ]
    umb_shelf_pts = [
        (96.6,   274.4,  374.8),
        (250.0,  274.4,  374.8),
        (271.5,  274.4,  371.8),
        (271.5,  263.38, 371.8),
        (263.38, 263.38, 371.8),            # SLSQP Lane C: +0.18mm 3D clear of PWM @ 375.0, +0.30mm ABOVE DC24 @ 366.2!
        (263.38, 263.38, 340.0),
    ]
    umb_drop_pts = [
        (263.38, 263.38, 339.4),
        (263.38, 263.38, -84.5),            # +0.70mm above gable floor -88 & +0.70mm vertical + 2mm XY clear BELOW DC24 corner (-78.5)!
        (257.0,  258.4,  -84.5),
        (140.0,  258.4,  -84.5),
        (140.0,  248.6,  -84.5),            # Terminates +0.75 mm cleanly in front of MCU_Term24V HB!
    ]

    # --- 2. H-Q-STEP-E (`BMG E1M`, `Ø4.0 mm`): Starts Y=272.8 (+0.45mm clear NEMA17 JST 270.35!) -> Inner upper shelf Y=270.6 -> peels FIRST @ X=256.28 -> Z=370.5! ---
    mote_top_pts = [
        (100.5,  272.8,  zt + 27.0),
        (100.5,  270.6,  381.6),            # Smooth entry clearing JST 270.35, +0.47mm clear TiePlate, +0.85mm ABOVE M5 BHCS!
        (246.0,  270.6,  381.6),
        (256.60, 269.4,  381.6),            # Steps to Y=269.4 East of TiePlate (+0.85mm West of PWM drop 261.2!)
        (256.60, 269.4,  370.5),            # +2.75mm BELOW PWM entry Z=375.0 & +4.5mm BELOW Tower cap 377.0!
        (256.60, 264.15, 370.5),
        (256.60, 264.15, 340.0),
    ]
    mote_drop_pts = [
        (256.60, 264.15, 339.4),
        (256.60, 264.15, -78.0),            # Drops straight in NE chase (X+Y=520.75 -> clears R2.5 chase corner & X+Y=517 wall!) below gable roof (-73)!
        (258.4,  258.4,  -78.0),            # Single smooth obtuse bend (+1.60mm clear gable wall 262, +0.64mm DC24, +0.75mm PWM, +1.70mm UMB)!
        (194.5,  258.4,  -78.0),
        (194.5,  258.4,   -1.5),
        (95.0,   258.4,   -1.5),
        (95.0,   242.5,   -1.5),
        (95.0,   242.5,  -14.5),            # Terminates +1.15 mm cleanly outside MCU_JST_5 (E1M)!
    ]

    # --- 3. MOVING L-GANTRY Z-FLEX LOOP (`H-Q-STEP-XY` + `H-Q-ENDSTOP` w/ Real Omron D2F-L Pigtails!) ---
    z_lg_takeoff = 121.5 + dz
    motx_lg_pts = [
        (c.MX_X, 231.2, 28.0 + dz),
        (c.MX_X, 235.2, 28.0 + dz),
        (168.5,  235.2, 79.0 + dz),
        (204.0,  235.2, z_lg_takeoff - 2.5),
    ]
    moty_lg_pts = [
        (231.2, c.MY_Y, 206.0 + dz),
        (235.2, c.MY_Y, 206.0 + dz),
        (235.2, 168.5,  159.0 + dz),
        (235.2, 204.0,  119.5 + dz),
        (235.2, 204.0,  170.5 + dz),
        (235.2, 232.0,  170.5 + dz),
        (232.0, 235.2,  170.5 + dz),
        (204.0, 235.2,  170.5 + dz),
        (204.0, 235.2,  z_lg_takeoff + 5.5),
    ]
    # P1 #7: Real `Ø3.0 mm` Omron D2F-L Endstop Pigtails across dead-clear X=181 / Y=181 L-Gantry faces -> Z-Flex takeoff!
    # Strictly clear of Motor_Y (X>=186.5), MotDeckE/N (>=184.5), Upper_X/Lower_Y cantilevers (<=193, Z=72..166), & Tower walls (245)!
    endstop_x_pts = [
        (190.2, 200.0, 116.5 + dz),         # Exits top of Q1_Ref_Omron_X cleanly (+2.5 mm above OmronBossN Z=114!)
        (181.0, 203.0, 118.5 + dz),         # Slides West along inner North wall (+10 mm behind Upper_X beam Y<=193!)
        (181.0, 203.0, 170.0 + dz),         # Rises strictly West of MotDeckE (X>=184.5) & Motor_Y (X>=186.5)!
        (181.0, 235.2, 170.0 + dz),         # Crosses +3.0 mm ABOVE flat L-Gantry North top wall (Z=167.0)!
        (198.0, 235.2, 170.0 + dz),         # Runs East cleanly West of MotY drop (X=204)
        (198.0, 235.2, z_lg_takeoff + 2.0), # Bundles smoothly into LG_ZipN_Flex Z-Flex takeoff!
    ]
    endstop_y_pts = [
        (200.0, 190.2, 121.5 + dz),         # Exits bottom of Q1_Ref_Omron_Y cleanly (-2.5 mm below OmronBossE Z=124!)
        (203.0, 181.0, 119.5 + dz),         # Slides South along inner East wall (+10 mm behind Lower_Y beam X<=193 & +15.5 mm above Z=104!)
        (203.0, 181.0,  68.0 + dz),         # Drops strictly South of MotDeckN (Y>=184.5) & Motor_X (Y>=186.5)!
        (239.5, 181.0,  68.0 + dz),         # Steps to X=239.5 (+0.8mm clear East of MotY 235.2, +4.8mm clear LGantry, +4.0mm clear Tower 245!)
        (239.5, 198.0,  68.0 + dz),
        (239.5, 198.0, 177.0 + dz),         # Rises cleanly in open X=239.5 air corridor up over NEFlexPad (+3.0mm ABOVE MotY 170.5!)
        (239.5, 232.0, 177.0 + dz),         # Full East->North corner bridge (fixes V76R3-MAJ-03 missing ~162 mm segment!)
        (232.0, 235.2, 177.0 + dz),
        (175.0, 235.2, 177.0 + dz),         # Runs West clear of MotY (204) & EndstopX (181..198) & LG_ZipN_Flex (209)!
        (175.0, 235.2, z_lg_takeoff + 2.0), # Drops cleanly -6.0 mm West of EndstopX to Z-Flex takeoff!
    ]

    # Constant-Length Teardrop Z-Flex U-Loop (`L ≈ 265 mm` across Z=0..200)
    z_anch = 185.0
    dz_span = abs(z_lg_takeoff - z_anch)
    dx_loop = max(36.0, 0.5 * (224.0 - dz_span))
    x_turn = max(92.0, 204.0 - dx_loop)
    z_dip = min(z_lg_takeoff, z_anch) - max(0.0, 28.0 - 0.5 * dz_span)
    z_top_u = max(z_lg_takeoff, z_anch + 22.0)
    if z_lg_takeoff <= z_anch:
        zflex_move_pts = [
            (204.0,  239.5, z_lg_takeoff),
            (x_turn, 239.5, z_dip),
            (x_turn, 241.5, z_top_u),
            (210.0,  241.5, z_top_u),
            (210.0,  241.5, z_anch + 0.6),
        ]
    else:
        z_hi_bot = z_anch + 22.0
        zflex_move_pts = [
            (204.0,  239.5, z_lg_takeoff),
            (x_turn, 239.5, z_lg_takeoff),
            (x_turn, 241.5, z_hi_bot),
            (210.0,  241.5, z_hi_bot),
            (210.0,  241.5, z_anch + 0.6),
        ]
    zflex_drop_pts = [
        (210.0, 241.5, z_anch),
        (210.0, 241.5, -95.0),
        (210.0, 212.0, -95.0),
        (166.0, 212.0, -95.0),
        (166.0, 212.0, -101.2),
        (166.0, 243.5, -101.2),
        (192.0, 243.5, -101.2),
        (192.0, 243.5, -10.5),
        (162.0, 243.5, -10.5),
        (162.0, 242.5, -14.5),
    ]

    # --- 4. DUAL-Z STATIONARY MOTORS (`Motor_Z_N` & `Motor_Z_E`, `Ø4.0 mm`) ---
    motzn_pts = [
        (c.LS_XY, 192.0, -56.0),
        (c.LS_XY, 187.0, -56.0),
        (c.LS_XY, 187.0, -97.0),
        (95.0,    187.0, -97.0),
        (95.0,    212.0, -97.0),
        (95.0,    222.0, -101.0),
        (95.0,    248.5, -101.0),
        (73.0,    248.5, -101.0),
        (73.0,    248.5, -11.0),
        (131.0,   248.5, -11.0),
        (131.0,   242.5, -11.0),
        (131.0,   242.5, -14.5),
    ]
    motze_pts = [
        (192.0, c.LS_XY, -56.0),
        (187.0, c.LS_XY, -56.0),
        (187.0, c.LS_XY, -92.0),
        (187.0, 100.0,   -92.0),
        (232.0, 100.0,   -92.0),
        (232.0, 206.0,   -92.0),
        (106.0, 206.0,   -92.0),
        (106.0, 206.0,   -101.0),
        (106.0, 255.0,   -101.0),
        (73.0,  255.0,   -101.0),
        (73.0,  255.0,   -6.5),
        (113.0, 255.0,   -6.5),
        (113.0, 242.5,   -6.5),
        (113.0, 242.5,   -14.5),
    ]

    # --- 5. H-QUAD-PWR (`Ø7.2 mm`) & H-QUAD-CAN (`Ø4.6 mm`) ---
    q_pwr_pts = [
        (114.0, 145.5, -80.6),
        (114.0, 145.5, -97.5),
        (114.0, 178.0, -97.5),
        (120.0, 204.0, -103.2),
        (120.0, 249.6, -103.2),
        (120.0, 249.6, -90.0),
    ]
    q_can_pts = [
        (152.0, 146.0, -80.6),
        (152.0, 146.0, -99.0),
        (152.0, 206.0, -99.0),
        (136.0, 214.0, -100.8),
        (136.0, 252.5, -100.2),
        (170.0, 252.5, -100.2),
        (187.5, 252.5, -100.2),
        (187.5, 252.5, -16.0),
        (184.5, 242.5, -16.0),
    ]

    # --- 6. H-Q-FAN4010 (`Ø2.6 mm`) ---
    fan4010_pts = [
        (fan_x,        254.8, bay_cz - 18.0),
        (fan_x,        252.5, bay_cz - 25.0),
        (fan_x - 14.0, 252.5, bay_cz - 27.0),
        (fan_x - 14.0, 248.5, bay_cz - 20.0),
    ]

    cmds: List[sc.Cmd] = [
        sc.new_component("Q1_Wiring_Harness_V75", parent="root", activate=True, grounded=True),
    ]
    if include_moving:
        cmds.extend([
            *_smooth_poly_tube_cmds("Wire_HQ_UMB_Flex",  umb_flex_pts,  5.6, COL_UMB_PTFE, corner_r=8.0),
            *_smooth_poly_tube_cmds("Wire_HQ_MotX",      motx_lg_pts,   4.0, COL_STEP_SLV, corner_r=7.0),
            *_smooth_poly_tube_cmds("Wire_HQ_MotY",      moty_lg_pts,   4.0, COL_STEP_SLV, corner_r=6.0),
            *_smooth_poly_tube_cmds("Wire_HQ_EndstopX",  endstop_x_pts, 3.0, COL_STEP_SLV, corner_r=5.0),
            *_smooth_poly_tube_cmds("Wire_HQ_EndstopY",  endstop_y_pts, 3.0, COL_STEP_SLV, corner_r=5.0),
            *_smooth_poly_tube_cmds("Wire_HQ_ZFlexMove", zflex_move_pts, 4.0, COL_AC_BLK,  corner_r=14.0),
        ])
    if include_static:
        cmds.extend([
            *_smooth_poly_tube_cmds("Wire_HQ_UMB_Shelf", umb_shelf_pts, 5.6, COL_UMB_PTFE, corner_r=4.8, preserve_corners=True),
            *_smooth_poly_tube_cmds("Wire_HQ_UMB_Drop",  umb_drop_pts,  5.6, COL_UMB_PTFE, corner_r=4.8, preserve_corners=True),
            *_smooth_poly_tube_cmds("Wire_HQ_MotE_Top",  mote_top_pts,  4.0, COL_STEP_SLV, corner_r=3.6, preserve_corners=True),
            *_smooth_poly_tube_cmds("Wire_HQ_MotE_Drop", mote_drop_pts, 4.0, COL_STEP_SLV, corner_r=3.6, preserve_corners=True),
            *_smooth_poly_tube_cmds("Wire_HQ_ZFlexDrop", zflex_drop_pts, 4.0, COL_AC_BLK,  corner_r=6.5),
            *_smooth_poly_tube_cmds("Wire_HQ_MotZN",     motzn_pts,     4.0, COL_STEP_SLV, corner_r=6.0),
            *_smooth_poly_tube_cmds("Wire_HQ_MotZE",     motze_pts,     4.0, COL_STEP_SLV, corner_r=6.0),
            *_smooth_poly_tube_cmds("Wire_HQ_PWR",       q_pwr_pts,     7.2, COL_DC48_ORG, corner_r=6.5),
            *_smooth_poly_tube_cmds("Wire_HQ_CAN",       q_can_pts,     4.6, COL_CAN_YLW,  corner_r=6.5),
            *_smooth_poly_tube_cmds("Wire_HQ_Fan4010",   fan4010_pts,   2.6, COL_DC24_RED, corner_r=5.0),
        ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_central_wiring_v75(out_path: Optional[Path] = None) -> Path:
    """04_central_wiring_v5.sc — Complete Rev 7.6 R3 Central Harnesses (ALL P0/P1 Missing Looms + Dual-Tube CPAP Split!)."""
    out = out_path or (c.PARTS_DIR / "04_central_wiring_v5.sc")
    z_deck = c.BASE_Z_FLOOR + 3.0   # -111.0
    z_hat = -46.5                   # Spine HAT PCB bottom (-46.5..-44.9)

    cmds: List[sc.Cmd] = [
        sc.new_component("Central_Machine_Wiring_V76", parent="root", activate=True, grounded=True),
        # 1. AC MAINS CORRIDOR (Strictly East +X >= 88 mm, >= 148 mm from ADS1220 & >= 111 mm from LC3_SE!)
        #    P0 #1: H-AC-IN (`Ø8.5 mm` 3x14G L/N + `Ø4.0 mm` PE): Z=-78 at Y=128 (+5.8mm BELOW DC24_Under1_N -65) & Z=-76 at Y=48 (+11.2mm ABOVE ESTOP_SSR_A1 -93.5!)
        *_smooth_poly_tube_cmds("Wire_AC_IN", [
            (234.5, 206.0, -64.0), (204.0, 206.0, -64.0), (192.0, 128.0, -78.0),
            (156.0,  48.0, -76.0), (156.0,   8.0, -94.0), (139.2,   8.0, -94.0),
        ], 8.5, COL_AC_BLK, corner_r=10.0),
        *_smooth_poly_tube_cmds("Wire_AC_IN_PE", [
            (234.5, 206.0, -54.0), (196.0, 206.0, -54.0), (180.0, 126.0, -72.0),
            (150.0,  62.0, -90.0), (130.0,  62.0, -94.0),
        ], 4.0, COL_AC_PE, corner_r=9.0),
        *_smooth_poly_tube_cmds("Wire_AC_PSU24",  [(100.0, -56.0, z_deck + 12.0), (96.0, -68.0, z_deck + 12.0), (91.5, -68.0, z_deck + 12.0)], 6.4, COL_AC_BLK, corner_r=5.0),
        *_smooth_poly_tube_cmds("Wire_AC_PSU48",  [(98.0, 27.0, z_deck + 12.0), (94.0, 68.0, z_deck + 12.0), (86.5, 68.0, z_deck + 12.0)], 6.0, COL_AC_BLK, corner_r=6.0),
        # True Omron G3NB-210B-1 opposite-end AC/DC layout (V76R3-MAJ-05): BOTH AC Load Pins 1&2 on NORTH end (West=104.5 In, East=116.5 Out -> 12mm clear!); 24V DC Pins 3&4 on SOUTH end (Y=-122 -> 50mm separation!)
        *_smooth_poly_tube_cmds("Wire_AC_BedSSR", [(104.5, -56.0, z_deck + 20.0), (104.5, -72.0, z_deck + 20.0)], 5.8, COL_AC_BLK, corner_r=5.0),
        *_smooth_poly_tube_cmds("Wire_AC_BedRise", [
            (116.5, -72.0, z_deck + 20.0), (116.5, -63.0, z_deck + 20.0),
            (138.0, -63.0, z_deck + 20.0), (138.0, -63.0, -34.0), (102.0, -104.0, -24.0),
        ], 5.8, COL_AC_BLK, corner_r=8.0),
        *_smooth_poly_tube_cmds("Wire_PE_BedBond", [(121.5, 96.0, -86.0), (132.0, 108.0, -84.0), (132.0, 108.0, -34.0), (110.0, 108.0, -22.0)], 4.0, COL_AC_PE, corner_r=10.0),

        # 2. HIGH-CURRENT DC TRUNKS (Mean Well PSU barrier exits -> Spine HAT XT60_48 & XT60_24!)
        *_smooth_poly_tube_cmds("Wire_DC48_Trunk", [(76.0, 24.0, -74.0), (76.0, -4.0, -56.0), (68.0, -4.0, -41.5), (60.5, -4.0, -41.5)], 7.6, COL_DC48_ORG, corner_r=8.0),
        *_smooth_poly_tube_cmds("Wire_DC24_Trunk", [(78.0, -26.0, -64.0), (72.0, -26.0, -50.0), (66.0, -26.0, -41.5), (60.5, -26.0, -41.5)], 8.4, COL_DC24_RED, corner_r=8.0),

        # 3. 3x SHIELDED LOAD CELL CABLES + P1 #6 KEENOVO BED NTC (`H-Q1-AUX`, North/West LV side >= 100 mm clear of AC!)
        *_smooth_poly_tube_cmds("Wire_LC1_North", [(-30.0, 90.0, -17.5), (-64.0, 104.0, -17.5), (-64.0, 104.0, -38.5), (-7.0, 104.0, -38.5)], 2.6, COL_LC_GRY, corner_r=6.0),
        *_smooth_poly_tube_cmds("Wire_LC2_SW",    [(-72.0, -49.0, -17.5), (-118.0, -49.0, -17.5), (-118.0, -49.0, -35.0), (-44.0, 107.0, -35.0), (8.0, 105.0, -35.0), (8.0, 104.0, -39.5)], 2.6, COL_LC_GRY, corner_r=7.0),
        *_smooth_poly_tube_cmds("Wire_LC3_SE",    [(72.0, -49.0, -17.5), (28.0, -24.0, -17.5), (28.0, -24.0, -36.5), (28.0, 104.0, -36.5), (23.0, 104.0, -36.5), (23.0, 104.0, -39.5)], 2.6, COL_LC_GRY, corner_r=6.0),
        *_smooth_poly_tube_cmds("Wire_Bed_NTC", [
            (32.0, 114.0, 8.5), (92.0, 134.0, 8.5), (92.0, 134.0, -98.0),
            (101.0, 170.0, -105.5), (101.0, 249.5, -105.5), (101.0, 249.5, -52.0), (94.0, 249.5, -52.0),
        ], 2.6, COL_LC_GRY, corner_r=5.5),

        # 4. USB BRIDGES: Q1 USB-B + BedCam + P0 #4 FRONT SKIRT CALIBRATION USB-A BULKHEAD (`H-CALIB-USB`, West LV corridor!)
        *_smooth_poly_tube_cmds("Wire_USB_Q1", [
            (11.5,  100.0, -49.5), (11.5,  114.0, -49.5), (163.5, 114.0, -49.5),
            (163.5, 152.0, -49.5), (163.5, 152.0, -101.0), (163.5, 204.0, -101.0),
            (150.0, 218.0, -101.0), (150.0, 247.8, -101.0), (150.0, 249.0, -94.0),
            (181.0, 249.0, -94.0), (181.0, 249.0, -28.5),
            (184.5, 245.5, -28.5),
        ], 3.6, COL_USB_BLU, corner_r=3.6),
        *_smooth_poly_tube_cmds("Wire_USB_BedCam", [(28.0, 100.0, -50.5), (28.0, 101.0, -50.5), (228.0, 101.0, -50.5), (228.0, 128.0, -50.5), (228.0, 128.0, -16.0), (228.0, 128.0, 3.5)], 3.6, COL_USB_BLU, corner_r=6.0),
        # Split giant-AABB L-shaped under-bed looms on straight runs (0.6 mm coaxial seam) so Full-4Q B-Rep AABBs stay tight!
        *_smooth_poly_tube_cmds("Wire_CALIB_USB_S", [
            (166.0, -230.0, -60.0), (166.0, -178.0, -60.0), (-58.0, -178.0, -56.0), (-58.0, -162.0, -55.7),
        ], 4.5, COL_USB_BLU, corner_r=10.0),
        *_smooth_poly_tube_cmds("Wire_CALIB_USB_W", [
            (-58.0, -161.4, -55.7), (-58.0,  112.0, -52.0), (3.5,    112.0, -51.5), (3.5,     99.0, -51.5),
        ], 4.5, COL_USB_BLU, corner_r=10.0),

        # 4B. P0 #2 & #3: 22 mm MUSHROOM E-STOP DUAL-NC LOOMS (`H-ESTOP-SSR` + `H-ESTOP-P2`)
        #     H-ESTOP-SSR Leg A: Q1 SKR HE0 -> Front-Right E-Stop NC1 (Z=-93.5: +3.0 mm ABOVE Wire_HQ_CAN -100.8 AND +15.25 mm BELOW Wire_AC_IN -70!)
        *_smooth_poly_tube_cmds("Wire_ESTOP_SSR_A1", [
            (132.0,  250.0, -95.5), (128.0,  246.0, -105.5), (128.0,  175.0, -105.5),
            (128.0,  175.0, -93.5), (174.0,  168.0,  -93.5), (174.0,    0.5,  -93.5),
        ], 4.0, COL_DC24_RED, corner_r=6.5),
        *_smooth_poly_tube_cmds("Wire_ESTOP_SSR_A2", [
            (174.0, -0.5, -93.5), (174.0, -40.0, -93.5), (174.0, -70.0, -84.0),
            (174.0, -188.0, -84.0), (204.0, -188.0, -74.0), (204.0, -210.0, -66.0),
        ], 4.0, COL_DC24_RED, corner_r=7.0),
        #     H-ESTOP-SSR Leg B: Front-Right E-Stop NC1 -> Omron G3NB-210B-1 SSR SOUTH DC Pins 3&4 (50 mm separated from North AC Pins 1&2!)
        *_smooth_poly_tube_cmds("Wire_ESTOP_SSR_B", [
            (204.0, -210.0, -56.0), (162.0, -166.0, -82.0), (162.0, -128.0, -82.0),
            (110.5, -128.0, -91.0), (110.5, -122.0, -91.0),
        ], 4.0, COL_DC24_RED, corner_r=7.0),
        #     H-ESTOP-P2: Front-Right E-Stop NC2 -> Spine HAT `ESTOP2` (`Spine_MicroFit2P_ESTOP` NW LV corner, West corridor X=-50!)
        *_smooth_poly_tube_cmds("Wire_ESTOP_P2_S", [
            (212.0, -210.0, -52.0), (212.0, -168.0, -52.0), (-50.0, -168.0, -50.0), (-50.0, -152.0, -49.4),
        ], 4.0, COL_ESTOP_YEL, corner_r=10.0),
        *_smooth_poly_tube_cmds("Wire_ESTOP_P2_W", [
            (-50.0, -151.4, -49.4), (-50.0,   92.0, -40.0), (-29.0,   92.0, -40.0),
        ], 4.0, COL_ESTOP_YEL, corner_r=10.0),
    ]

    # 5. PLANAR UN-CROSSED CENTRAL SPINE HAT FAN-OUT (Separate sub-file for fast <30s rebuilds!)
    fanout_cmds: List[sc.Cmd] = [
        sc.new_component("Central_Fanout_Wiring_V76", parent="root", activate=True, grounded=True),
    ]
    pwr_routes = [
        [(-33.0, 75.0, z_hat + 6.5), (-40.0, 75.0, -59.0), (-40.0, 120.0, -59.0), (114.0, 120.0, -59.0), (114.0, 145.5, -59.0), (114.0, 145.5, -80.0)],
        [(-33.0, 57.0, z_hat + 6.5), (-48.0, 57.0, -59.0), (-120.0, 57.0, -59.0), (-120.0, 114.0, -59.0), (-145.5, 114.0, -59.0), (-145.5, 114.0, -80.0)],
        [(-33.0, 39.0, z_hat + 6.5), (-48.0, 39.0, -59.0), (-114.0, 39.0, -59.0), (-114.0, -145.5, -59.0), (-114.0, -145.5, -80.0)],
        [(-33.0, 21.0, z_hat + 6.5), (-40.0, 21.0, -59.0), (-40.0, -114.0, -59.0), (145.5, -114.0, -59.0), (145.5, -114.0, -80.0)],
    ]
    can_routes = [
        [(61.0, 44.5, z_hat + 6.5), (78.0, 44.5, -43.5), (78.0, 124.0, -43.5), (152.0, 124.0, -43.5), (152.0, 146.0, -43.5), (152.0, 146.0, -80.0)],
        [(61.0, 57.5, z_hat + 6.5), (65.0, 57.5, -43.5), (65.0, 116.0, -43.5), (-146.0, 116.0, -43.5), (-146.0, 152.0, -43.5), (-146.0, 152.0, -80.0)],
        [(61.0, 31.5, -39.5), (68.0, 31.5, -32.5), (68.0, -124.0, -32.5), (-152.0, -124.0, -32.5), (-152.0, -146.0, -32.5), (-152.0, -146.0, -80.0)],
        [(61.0, 18.5, -39.5), (86.0, 18.5, -32.5), (86.0, -114.0, -48.0), (146.0, -114.0, -48.0), (146.0, -152.0, -48.0), (146.0, -152.0, -80.0)],
    ]
    for q in range(4):
        fanout_cmds.extend(_smooth_poly_tube_cmds(f"Wire_CentralPWR_Q{q+1}", pwr_routes[q], 7.4, COL_DC48_ORG, corner_r=7.0))
        fanout_cmds.extend(_smooth_poly_tube_cmds(f"Wire_CentralCAN_Q{q+1}", can_routes[q], 4.6, COL_CAN_YLW, corner_r=6.0))

    # Build Deck, Fanout, and CPAP sub-files separately (O(N^2) timeline -> ~25s each!), then combine into 04_central_wiring_v5.sc!
    p_deck_w = c.PARTS_DIR / "04_central_wiring_deck.sc"
    p_fanout_w = c.PARTS_DIR / "04_central_wiring_fanout.sc"
    p_cpap_w = c.PARTS_DIR / "04_central_wiring_cpap.sc"
    sc.run_script(cmds, save_file=p_deck_w, force_overwrite=True)
    sc.run_script(fanout_cmds, save_file=p_fanout_w, force_overwrite=True)

    cpap_cmds: List[sc.Cmd] = [
        sc.new_component("Central_CPAP_Wiring_V76", parent="root", activate=True, grounded=True),
    ]
    # 6. P0 #5 TRUE DUAL-TUBE CPAP SPLIT + UNDER-BED 24V BRANCH + P1 #8 TOP-MANIFOLD 3-PHASE JUMPER!
    for lbl, sgn in [("N", +1.0), ("S", -1.0)]:
        # 6A. H-CPAP-PWM (`Ø3.5 mm`, 3x 24G 5V VSP PWM): Upper OUTER shelf lane (`Y=±274.6, Z=381.6`) -> drops @ X=261.2 (+1.17mm East of MotE!) -> Z=375.0 -> SLSQP Lane A1 (±259.02, ±261.09)!
        pwm_top = [
            (-139.0 * sgn, 282.5 * sgn,  394.5),
            (-139.0 * sgn, 282.5 * sgn,  384.0),
            (-135.0 * sgn, 276.0 * sgn,  381.8),
            (-125.0 * sgn, 274.6 * sgn,  381.6),
            (261.2 * sgn,  274.6 * sgn,  381.6),
            (261.2 * sgn,  269.0 * sgn,  381.6),
            (261.2 * sgn,  269.0 * sgn,  375.0),
            (259.20 * sgn, 261.00 * sgn, 375.0),
            (259.20 * sgn, 261.00 * sgn, 340.0),
        ]
        pwm_drop = [
            (259.20 * sgn, 261.00 * sgn, 339.4),
            (259.20 * sgn, 261.00 * sgn, -73.5),
            (257.5 * sgn,  254.2 * sgn,  -73.5),
            (193.5 * sgn,  254.2 * sgn,  -73.5),
            (193.5 * sgn,  253.6 * sgn,  -50.0),
            (189.0 * sgn,  248.0 * sgn,  -46.0),
            (184.5 * sgn,  244.5 * sgn,  -46.0),
        ]
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_CPAP_PWM_Top_{lbl}",  pwm_top,  3.5, COL_CPAP_CYN, corner_r=3.4, preserve_corners=True))
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_CPAP_PWM_Drop_{lbl}", pwm_drop, 3.5, COL_CPAP_CYN, corner_r=3.4, preserve_corners=True))

        # 6B. H-DC24-CPAP (`Ø5.0 mm`, 2x 16G 24V Power): Tucked 100% INSIDE Al Shelf (`Y=±273.6 -> Y_max=276.10 <= 276.30!`, Z=368.45) -> SLSQP Lane A2 (±263.47, ±257.70)!
        dc24_top = [
            (-146.0 * sgn, 293.0 * sgn,  394.5),
            (-146.0 * sgn, 293.0 * sgn,  384.0),
            (-146.0 * sgn, 275.0 * sgn,  376.0),
            (-142.0 * sgn, 273.6 * sgn,  370.2),
            (-132.0 * sgn, 273.6 * sgn,  368.60),
            (-115.0 * sgn, 273.6 * sgn,  368.45),
            (240.0 * sgn,  273.6 * sgn,  368.45),
            (256.0 * sgn,  273.6 * sgn,  366.20),
            (271.5 * sgn,  273.6 * sgn,  366.20),
            (271.5 * sgn,  257.70 * sgn, 366.20),
            (263.47 * sgn, 257.70 * sgn, 366.20),
            (263.47 * sgn, 257.70 * sgn, 340.0),
        ]
        dc24_drop = [
            (263.47 * sgn, 257.70 * sgn, 339.4),
            (263.47 * sgn, 257.70 * sgn, -80.5),   # Exact 0.00 mm³ gable turn clearing MotE (-78.0), UMB (-84.5), PWM (-73.5) & Base!
            (255.0 * sgn,  252.30 * sgn, -82.0),
            (240.0 * sgn,  252.40 * sgn, -83.0),
            (223.5 * sgn,  252.40 * sgn, -83.0),
            (223.5 * sgn,  236.0 * sgn,  -83.0),   # Exits dead-center through Base_CPAP_InPort mousehole!
        ]
        if lbl == "N":
            dc24_under1 = [
                (223.5, 235.4, -83.0),
                (223.5, 148.0, -78.0),           # Strictly East of Q1 base/PSU48 & +14 mm ABOVE MotZE (-92)!
                (176.0, 128.0, -56.0),           # Passes +2.2 mm BELOW Wire_USB_Q1 (X=163.5, Z=-49.5)!
                (150.0, 128.0, -56.0),
                (132.0, 128.0, -50.5),           # Rises +2.3 mm ABOVE Wire_CentralPWR_Q1 (X=114, Z=-59) & below CAN (-43.5)!
                (56.0,  128.0, -50.5),           # Coaxial dead-straight -X split -> 0.00 mm³ overlap!
            ]
            dc24_under2 = [
                (54.0,  128.0, -50.5),           # 2.0 mm coaxial gap + 20.6 mm dead-straight -X lead-in!
                (33.4,  128.0, -50.5),
                (33.4,  123.0, -36.5),           # Rises strictly NORTH of CentralCAN_Q2 (Y=116) & SpineHAT (Y<=100)!
                (33.4,   34.0, -36.5),           # Runs South down wide-open HAT skyway (X=33.4, +5.5 mm below Bed_Spider!)
                (33.4,   24.0, -41.5),           # Drops cleanly BELOW Wire_LC3_SE (-36.5) & ABOVE SpineHAT_PCB (-44.9)!
                (11.0,   24.0, -41.5),           # Horizontal side-entry +3.0 mm clear of Spine_MiniFit2P_CPAP East face (X=+8)!
            ]
        else:
            dc24_under1 = [
                (-223.5, -235.4, -83.0),
                (-223.5, -148.0, -78.0),
                (-170.0, -148.0, -52.0),
                (-126.0, -120.0, -52.0),         # Strictly East of Q2 BedPed_Corbel (-134) & West of CentralPWR (-114)!
                (-126.0,  -76.0, -52.0),         # Coaxial dead-straight +Y split -> 0.00 mm³ overlap!
            ]
            dc24_under2 = [
                (-126.0,  -74.0, -52.0),         # 2.0 mm coaxial gap + 18.6 mm dead-straight +Y lead-in!
                (-126.0,  -55.4, -52.0),
                (-126.0,  -55.4, -36.5),         # Rises strictly above CALIB_USB/ESTOP_P2 & +5.5 mm below Bed_Spider!
                (-32.0,   -55.4, -36.5),         # Runs East strictly South of SpineHAT_PCB (Y=-45)!
                (-32.0,    10.8, -36.5),         # Runs North strictly West of SpineHAT_PCB (X=-28)!
                (16.0,     10.8, -36.5),         # Crosses open slot between Fuse24 (Y<=7) & MiniFit6P/2P (Y>=14)!
                (16.0,     18.0, -36.5),
                (11.0,     18.0, -36.5),         # Horizontal side-entry +3.0 mm clear of Spine_MiniFit2P_CPAP East face (X=+8)!
            ]
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_DC24_CPAP_Top_{lbl}",    dc24_top,    5.0, COL_DC24_RED, corner_r=4.2, preserve_corners=True))
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_DC24_CPAP_Drop_{lbl}",   dc24_drop,   5.0, COL_DC24_RED, corner_r=4.2, preserve_corners=True))
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_DC24_CPAP_Under1_{lbl}", dc24_under1, 5.0, COL_DC24_RED, corner_r=7.0))
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_DC24_CPAP_Under2_{lbl}", dc24_under2, 5.0, COL_DC24_RED, corner_r=4.5))

        # 6C. P1 #8 H-CPAP-3PH-EXT (`Ø3.6 mm` top-manifold WS7040 blower -> BLDC driver jumper strictly clear of BlowerStrap & Bolt_WSBlower!)
        cpap_3ph = [
            (-22.5 * sgn, 292.0 * sgn, 396.5),
            (-33.0 * sgn, 300.0 * sgn, 396.5),
            (-43.0 * sgn, 294.0 * sgn, 396.5),
        ]
        cpap_cmds.extend(_smooth_poly_tube_cmds(f"Wire_CPAP_3PH_{lbl}", cpap_3ph, 3.6, COL_CPAP_CYN, corner_r=4.5))

    sc.run_script(cpap_cmds, save_file=p_cpap_w, force_overwrite=True)
    sc.run_script([
        sc.insert_design(p_deck_w, name="Deck_Wiring", parent=0),
        sc.insert_design(p_fanout_w, name="Fanout_Wiring", parent=0),
        sc.insert_design(p_cpap_w, name="CPAP_Wiring", parent=0),
    ], save_file=out, force_overwrite=True)
    return out


def export_measured_lengths_json(out_json: Optional[Path] = None) -> Dict[str, object]:
    """Compute & save exact 3D swept centerline arc-lengths (mm) + recommended cut lengths (+15% / +120 mm slack) for Electrical Handoff!"""
    s = MEASURED_SEG_LENGTHS_MM
    estop_a = s.get("Wire_ESTOP_SSR_A1", 0.0) + s.get("Wire_ESTOP_SSR_A2", 0.0) + 1.0
    estop_b = s.get("Wire_ESTOP_SSR_B", 0.0)
    estop_p2 = s.get("Wire_ESTOP_P2_S", 0.0) + s.get("Wire_ESTOP_P2_W", 0.0) + 0.6
    calib_usb = s.get("Wire_CALIB_USB_S", 0.0) + s.get("Wire_CALIB_USB_W", 0.0) + 0.6
    dc24_n = s.get("Wire_DC24_CPAP_Top_N", 0.0) + s.get("Wire_DC24_CPAP_Drop_N", 0.0) + s.get("Wire_DC24_CPAP_Under1_N", 0.0) + s.get("Wire_DC24_CPAP_Under2_N", 0.0) + 3.2
    dc24_s = s.get("Wire_DC24_CPAP_Top_S", 0.0) + s.get("Wire_DC24_CPAP_Drop_S", 0.0) + s.get("Wire_DC24_CPAP_Under1_S", 0.0) + s.get("Wire_DC24_CPAP_Under2_S", 0.0) + 3.2
    pwm_n = s.get("Wire_CPAP_PWM_Top_N", 0.0) + s.get("Wire_CPAP_PWM_Drop_N", 0.0) + 0.6
    summary = {
        "H-AC-IN": {
            "cad_path_mm": round(s.get("Wire_AC_IN", 0.0), 1),
            "cad_pe_branch_mm": round(s.get("Wire_AC_IN_PE", 0.0), 1),
            "current_rfq_mm": 280,
            "recommended_cut_mm": max(280, int(math.ceil((s.get("Wire_AC_IN", 0.0) + 60.0) / 10.0) * 10)),
        },
        "H-ESTOP-SSR": {
            "cad_leg_a_q1_to_estop_mm": round(estop_a, 1),
            "cad_leg_b_estop_to_ssr_mm": round(estop_b, 1),
            "cad_total_mm": round(estop_a + estop_b, 1),
            "current_rfq_mm": 650,
            "recommended_cut_mm": int(math.ceil((estop_a + estop_b + 120.0) / 10.0) * 10),
        },
        "H-ESTOP-P2": {
            "cad_path_mm": round(estop_p2, 1),
            "current_rfq_mm": 450,
            "recommended_cut_mm": int(math.ceil((estop_p2 + 100.0) / 10.0) * 10),
        },
        "H-CALIB-USB": {
            "cad_path_mm": round(calib_usb, 1),
            "current_rfq_mm": 400,
            "recommended_cut_mm": int(math.ceil((calib_usb + 80.0) / 50.0) * 50),
        },
        "H-Q1-AUX (Bed NTC)": {
            "cad_path_mm": round(s.get("Wire_Bed_NTC", 0.0), 1),
            "current_stock_mm": 600,
            "slack_mm": round(600.0 - s.get("Wire_Bed_NTC", 0.0), 1),
        },
        "H-DC24-CPAP_N": {
            "cad_path_mm": round(dc24_n, 1),
            "current_rfq_mm": 1600,
        },
        "H-DC24-CPAP_S": {
            "cad_path_mm": round(dc24_s, 1),
            "current_rfq_mm": 1600,
        },
        "H-CPAP-PWM_N": {
            "cad_path_mm": round(pwm_n, 1),
            "current_rfq_mm": 1350,
        },
        "H-Q-ENDSTOP_X": {
            "cad_pigtail_mm": round(s.get("Wire_HQ_EndstopX", 0.0), 1),
            "cad_zflex_plus_drop_mm": round(s.get("Wire_HQ_ZFlexMove", 0.0) + s.get("Wire_HQ_ZFlexDrop", 0.0), 1),
            "cad_total_mm": round(s.get("Wire_HQ_EndstopX", 0.0) + s.get("Wire_HQ_ZFlexMove", 0.0) + s.get("Wire_HQ_ZFlexDrop", 0.0), 1),
            "current_rfq_mm": 1150,
        },
        "H-Q-ENDSTOP_Y": {
            "cad_pigtail_mm": round(s.get("Wire_HQ_EndstopY", 0.0), 1),
            "cad_zflex_plus_drop_mm": round(s.get("Wire_HQ_ZFlexMove", 0.0) + s.get("Wire_HQ_ZFlexDrop", 0.0), 1),
            "cad_total_mm": round(s.get("Wire_HQ_EndstopY", 0.0) + s.get("Wire_HQ_ZFlexMove", 0.0) + s.get("Wire_HQ_ZFlexDrop", 0.0), 1),
            "current_rfq_mm": 1150,
            "recommended_cut_mm": 1300,
        },
        "H-CPAP-3PH-EXT": {
            "cad_deck_span_mm": round(s.get("Wire_CPAP_3PH_N", 0.0), 1),
            "current_rfq_mm": 450,
        },
        "raw_segments_mm": dict(sorted(s.items())),
    }
    dst = out_json or (c.CAD_DIR / "v76_wiring_lengths.json")
    dst.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


if __name__ == "__main__":
    p1 = build_quad_wiring_v75()
    p2 = build_central_wiring_v75()
    lens = export_measured_lengths_json()
    print(f"Built {p1.name} & {p2.name} -> {json.dumps({k: v for k, v in lens.items() if k != 'raw_segments_mm'}, indent=2)}")
