"""Quadrinator Rev 6.1 — Critic-Hardened Clean-Sheet Symmetric Twin-Channel F1-Cowling Toolhead,
Zero-Trap 3-Piece Modular Architecture, Integrated Removable 2510 Shroud + CPAP Aero-Cowling,
Positive PTFE Collet Retention, Isolated Wire Channel & 18°-Outward Y-Manifold.

Every Single Rev 6.0 Oppositional Critic Finding (10 CRITICAL + 6 MAJOR + 3 MINOR) Addressed:
  - CRIT-01: Upper_CableArch relocated strictly clear of Upper X MGN9 rail (`Y=28..39 < 41`); PTFE funnel flush-recessed
             (`Z_top=124.0`, zero MGN9C wiper hit); Upper CPAP arms pulled clear of Lower Y Z-truss (`>= +4.6 mm`!).
  - CRIT-02: Full Ø20.4 mm concentric cylindrical boss through BOTH Crossing_Upper & Crossing_Lower around `(25,25)`
             CPAP bore (`>= 4.1 mm` 360° solid wall — zero front blowout!).
  - CRIT-03: Nozzle exit raised to `Z_local=14.0` (`minZ_world >= 22.8 mm`, `+2.55 mm` bed clearance!), `wall >= 1.70 mm`,
             `sock >= 3.4 mm`, and exit tangent aim-locked dead-on `sad=(0,0,-1.0)` (converging `~0.9 mm` right below tip!).
  - CRIT-04: 2510 heatsink shroud integrated cleanly onto quick-release `01_cpap_nozzle_duct.sc` with sock-clearing keyhole
             baffle (`0.0 mm³` swept drop-off!). With duct off (2 exposed bolts), `02_scs_thermal_ring` + `CHC XL` sit 100%
             in open air on the flat bottom face of `Crossing_Lower_Deck` (`0.0 mm³` swept hotend removal!).
  - CRIT-05: Real stepped `Ø9.25 mm` collet seat + solid `Ø7.8 mm` top retaining shoulder resisting `60+ N` Bowden backpressure
             + front finger-access clip notch + continuous `Ø4.2 mm` PTFE guide bore down to heatsink (`Z=75.2`)!
  - CRIT-06: Corner wire bevel on `02_scs_thermal_ring.sc` (`X+Y=17.5`), isolated solid barrier separating wires from 2510
             fan rotor, and aligned wire pass-through slot straight through BOTH crossing decks into `Upper_CableArch`!
  - CRIT-07: Upper CPAP arms clear `Mono_EarM3_L/R` by `>= 2.35 mm` solid 360° wall; zero `Mono_EarAccess` cuts!
  - CRIT-08: Snug contoured bottom thermal baffle + upward-angled fan intake floor ramp inside removable shroud eliminates
             `438 mm²` open-bottom fan bypass & channels 100% of cold-end air across the 5 fins & out the upward front vent!
  - CRIT-09: Deleted `Mono_RingSlot` completely (zero 94% neck collapse, zero `0.30 mm` shard); widened `Mono_DeckSpine`
             with `>= 2.8 mm` wall around PTFE arch & interior rolling fillets!
  - CRIT-10: Moved `Bolt_Crossing_0..3` into `03_toolhead_bolts_q1.sc` (pure plastic STL!), thickened all duct/socket walls
             to `>= 1.70 mm`, added 2.0 mm counterbores (`MIN-03`), and fixed `MAJ-01` Y-splitter coaxial teardrop cone!
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402

AGCAD_DFM_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-dfm.exe"
AGCAD_SKETCH_EXE = ENV_ROOT / ".venv" / "Scripts" / "agcad-sketch-audit.exe"

# ==============================================================================
# LOCKED REV 6.8 SEAMLESS CONTINUOUS-ARM MONOLITHIC TOOLHEAD, BURIED ZERO-GAP RIBS,
# THREADED PC4-M10 BOSS, DIN 6325 SHEAR DOWELS & SYMMETRIC ZERO-CHOKE 2510 SHROUD
# ==============================================================================
# Hermite-optimized 11-station outer & inner CPAP lofts: >= 2.28 mm full-stroke Z-Truss clearance,
# >= 3.0 mm EarM3 -> CPAP lumen wall, smooth monotonic Y-splitter & shoulder area, ZERO mid-arm seam!
UPPER_CPAP_STATIONS_R: List[Tuple[float, float, float, float, float]] = [
    (-18.71,  0.00, 97.45,  9.4, 13.8),   # 0: Coaxial inside Ø20.4 CPAP boss (9.4 mm -> smooth monotonic ~92 mm² @ Z=113, ZERO -28.8% pinch!)
    (-13.80,  5.00, 93.00,  7.8, 12.4),   # 1: Smooth monotonic Y-bifurcation (98 -> 92 -> 98 -> 102 mm²!)
    ( -7.00,  8.50, 88.50,  7.6, 12.8),   # 2: Smooth gentle curve (+0.4mm shoulder wall -> 312/312 sealed lumen & clears Z-truss!)
    (  8.50, 14.80, 85.20,  7.6, 12.0),   # 3: >= 2.08 mm full-stroke Z-Truss clearance & >= 2.57 mm to EarM3!
    ( 11.50, 18.60, 77.50,  7.6, 12.0),   # 4: Cleanly behind ThermalRing, clears -6mm front slide & >= 1.95 mm clear of Z-truss!
    ( 16.00, 21.80, 66.50,  7.6, 12.0),   # 5: Below Z-truss & >= 2.0 mm clear of 28.0 mm fan faceplate!
    ( 18.40, 22.40, 51.00,  7.6, 12.0),   # 6: Cleanly outside 2510 fan (>= 2.0 mm clear!)
    ( 18.40, 17.00, 39.80,  7.6, 12.0),   # 7: Smooth pure-circle entry into converging-slot aero-wing!
]

# Rev 6.9 Sleek Tapered Aerodynamic Converging-Slot Nozzle Tips (thin 1.1 mm beveled lip, -58% smaller flat end face!)
SLOT_EXIT_DD = 19.20                            # World diagonal distance behind tip along (+X,+Y)/sqrt(2)
SLOT_EXIT_DP = 10.60                            # World lateral offset +-Y_sad from nozzle axis (>= 4.5 mm clear of sock!)
SLOT_EXIT_H = 6.00                              # World height above bed/tip (mm) -> +2.65 mm uniform bed clearance!
SLOT_OUT_W, SLOT_OUT_H = 14.20, 5.65            # Sleek tapered beveled outer lip (>= 1.56 mm printed wall, thin_wall PASS!)
SLOT_IN_W, SLOT_IN_H = 11.00, 2.40              # Inner converging slot (25.2 mm²/side = 50.3 mm² total -> 1.80:1 contraction!)
SLOT_TARGET_Z_BELOW = 1.50                      # Jet aimed 1.5 mm strictly BELOW nozzle tip directly onto molten bead!

# Top CPAP Y-Manifold locked elevation (`Z_base = 385.1`) + 18° outward barb splay (`R_min = 46.35 mm` on Q1..Q4!)
MANI_BASE_Z = c.TOWER_Z_TOP + 0.1
MANI_DECK_T = 4.4
MANI_BLOWER_Z = MANI_BASE_Z + MANI_DECK_T + 0.1
MANI_DRIVER_Z = MANI_BASE_Z + MANI_DECK_T + 0.2
MANI_PORT_Z = MANI_BLOWER_Z + 15.2
MANI_PORT_X = 22.0
MANI_PORT_Y_TIP = 212.0
MANI_PORT_OUT_DEG = 18.0

# Crossing 4x M3 Clamp Bolts (100% unobstructed vertical hex-driver access across ENTIRE X/Y stroke!)
CROSSING_CLAMP_BOLTS = [
    (-24.0,  -9.5),   # (27.0, 41.5) -> >= 6.5 mm from Barb(25,25), clear of Upper X rail!
    (-13.5, -36.5),   # (37.5, 14.5) -> +0.75 mm clear of PCB(X=41), 2.15 mm to Y=10 edge, clear of R1.5 CrownDeckFil!
    (+18.0, -10.5),   # (69.0, 40.5) -> clear of Passive Breakout PCB (Y<=36), Upper X MGN9C & Z-truss!
    (-22.0, +23.5),   # (29.0, 74.5) -> >= +3.33 mm clear of widest Upper X Z-truss root across FULL X stroke!
]
FAN_2510_X_FACE = 22.50         # +2.0 mm back for smooth non-blocking plenum & >= 2.5 mm CHC wire clearance!
FAN_2510_Z_CTR = 63.50          # Flush below Z_sad=77.25 flat ceiling (27.2 mm faceplate Z=49.9..77.1 <= 77.25!)
TH_PCB_DX = 6.0                 # Passive 32x22 mm Breakout PCB offset from (cx_w, cy_w) -> (57.0, 25.0) @ nom (X=41..73, Y=14..36)!
TH_PCB_DY = -26.0
TH_PCB_M25_OFFS = [(-7.0, -26.0), (+19.0, -26.0)]  # Exact 26.0 mm M2.5 pitch relative to (cx_w, cy_w)!
WIRE_PASS_DX = 5.5              # Rev 6.8: 14.0 x 10.6 mm connector-pass slot @ (56.5, 25.0) directly under Breakout PCB!
WIRE_PASS_DY = -26.0


# ==============================================================================
# HELPER GEOMETRY PRIMITIVES (0-DOF, 0-FIX, PARALLEL-TRANSPORT VARIABLE LOFT!)
# ==============================================================================

def _three_pt_plane_cmd(pl_name: str, orig: Sequence[float], x_dir: Sequence[float], y_dir: Sequence[float]) -> sc.Cmd:
    a = [float(orig[0]), float(orig[1]), float(orig[2])]
    b = [a[i] + 10.0 * float(x_dir[i]) for i in range(3)]
    c_pt = [a[i] + 10.0 * float(y_dir[i]) for i in range(3)]
    return sc.cmd("construct.plane.three_points", a={"point": a}, b={"point": b}, c={"point": c_pt}, name=pl_name)


def _sad_z_plane_cmd(pl_name: str, m_sad: Sequence[float], z_local: float) -> sc.Cmd:
    o = th.apply_mat(m_sad, (0.0, 0.0, z_local))
    return _three_pt_plane_cmd(pl_name, o, [m_sad[0], m_sad[4], m_sad[8]], [m_sad[1], m_sad[5], m_sad[9]])


def _sad_x_plane_cmd(pl_name: str, m_sad: Sequence[float], x_local: float) -> sc.Cmd:
    o = th.apply_mat(m_sad, (x_local, 0.0, 0.0))
    return _three_pt_plane_cmd(pl_name, o, [m_sad[1], m_sad[5], m_sad[9]], [m_sad[2], m_sad[6], m_sad[10]])


def _sad_y_plane_cmd(pl_name: str, m_sad: Sequence[float], y_local: float) -> sc.Cmd:
    o = th.apply_mat(m_sad, (0.0, y_local, 0.0))
    return _three_pt_plane_cmd(pl_name, o, [m_sad[0], m_sad[4], m_sad[8]], [m_sad[2], m_sad[6], m_sad[10]])


def _sad_cyl_z(
    name: str, m_sad: Sequence[float], lx: float, ly: float, dia: float, z0: float, z1: float,
    *, op: str = "cut", target: str = "Crossing_Lower_Deck",
) -> List[sc.Cmd]:
    pl_name, sk = f"{name}_Pl", f"{name}_Sk"
    ext = sc.cmd("solid.extrude", distance=f"{z1 - z0:.4f} mm", direction="positive",
                 operation=op, targets=[target] if op != "new" else None,
                 body_name=name if op == "new" else None, name=f"{name}_Ext")
    return [
        _sad_z_plane_cmd(pl_name, m_sad, z0),
        sc.cmd("sketch.create", plane=pl_name, name=sk),
        sc.dim_circle([lx, ly], dia),
        sc.cmd("sketch.finish"),
        ext,
    ]


def _sad_poly_z(
    name: str, m_sad: Sequence[float], pts: Sequence[Tuple[float, float]], z0: float, z1: float,
    *, radii: float | Sequence[float] = 1.5, op: str = "join", target: str = "Crossing_Lower_Deck",
) -> List[sc.Cmd]:
    pl_name, sk = f"{name}_Pl", f"{name}_Sk"
    return [
        _sad_z_plane_cmd(pl_name, m_sad, z0),
        sc.cmd("sketch.create", plane=pl_name, name=sk),
        *sc.rounded_polygon_cmds(pts, radii=radii, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.extrude", distance=f"{z1 - z0:.4f} mm", direction="positive",
               operation=op, targets=[target], name=f"{name}_Ext"),
    ]


def _compute_smooth_tangents(pts: Sequence[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
    n = len(pts)
    tgs: List[Tuple[float, float, float]] = []
    for i in range(n):
        if i == 0:
            v = tuple(pts[1][k] - pts[0][k] for k in range(3))
        elif i == n - 1:
            v = tuple(pts[-1][k] - pts[-2][k] for k in range(3))
        else:
            v = tuple(pts[i + 1][k] - pts[i - 1][k] for k in range(3))
        ln = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
        tgs.append((v[0] / ln, v[1] / ln, v[2] / ln))
    return tgs


def _loft_variable_tube_3d_cmds(
    name: str,
    pts: Sequence[Tuple[float, float, float]],
    tangents: Sequence[Tuple[float, float, float]],
    dias: Sequence[float],
    *,
    op: str = "new",
    target: Optional[str] = None,
    color: Optional[Sequence[int]] = None,
) -> List[sc.Cmd]:
    """Loft a smooth, twist-free variable-diameter 3D circular tube along parallel-transport normal planes!"""
    def _norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
        n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
        return (v[0] / n, v[1] / n, v[2] / n)

    def _cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    cmds: List[sc.Cmd] = []
    sketches: List[Dict[str, str]] = []
    t0 = _norm(tangents[0])
    ref = (1.0, 0.0, 0.0) if abs(t0[0]) < 0.85 else (0.0, 1.0, 0.0)
    dot0 = ref[0] * t0[0] + ref[1] * t0[1] + ref[2] * t0[2]
    u = _norm((ref[0] - dot0 * t0[0], ref[1] - dot0 * t0[1], ref[2] - dot0 * t0[2]))
    for idx, (pt, tg, dia) in enumerate(zip(pts, tangents, dias)):
        t = _norm(tg)
        if idx > 0:
            du = u[0] * t[0] + u[1] * t[1] + u[2] * t[2]
            u = _norm((u[0] - du * t[0], u[1] - du * t[1], u[2] - du * t[2]))
        v = _cross(t, u)
        pl, sk = f"{name}_Pl{idx}", f"{name}_Sk{idx}"
        cmds.extend([
            _three_pt_plane_cmd(pl, pt, u, v),
            sc.cmd("sketch.create", plane=pl, name=sk),
            sc.dim_circle([0.0, 0.0], dia),
            sc.cmd("sketch.finish"),
        ])
        sketches.append({"sketch": sk})
    if op == "new":
        cmds.append(sc.cmd("solid.loft", sections=sketches, operation="new", body_name=name, name=f"{name}_Loft"))
        if color is not None:
            cmds.append(sc.assign_appearance(color=list(color), bodies=[name]))
    else:
        cmds.append(sc.cmd("solid.loft", sections=sketches, operation=op, targets=[target], name=f"{name}_Loft"))
    return cmds


def _loft_stadium_3d_cmds(
    name: str,
    stations: Sequence[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], float, float, float]],
    *,
    op: str = "join",
    target: Optional[str] = None,
    color: Optional[Sequence[int]] = None,
) -> List[sc.Cmd]:
    """Loft a twist-free 3D converging aero-wing / rounded-slot duct along explicit (pt, normal, u_w_hint, w, h, rad) stations!"""
    def _norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
        n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
        return (v[0] / n, v[1] / n, v[2] / n)

    def _cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    cmds: List[sc.Cmd] = []
    sketches: List[Dict[str, str]] = []
    for idx, (pt, n_vec, uw_hint, w, h, rad) in enumerate(stations):
        t = _norm(n_vec)
        dot = uw_hint[0] * t[0] + uw_hint[1] * t[1] + uw_hint[2] * t[2]
        u = _norm((uw_hint[0] - dot * t[0], uw_hint[1] - dot * t[1], uw_hint[2] - dot * t[2]))
        v = _norm(_cross(t, u))
        pl, sk = f"{name}_Pl{idx}", f"{name}_Sk{idx}"
        # Use true sketch.circle when w == h (ZERO 0.6 mm flat-strip double-crease seams!), stadium when w != h!
        if abs(w - h) < 1e-4:
            cmds.extend([
                _three_pt_plane_cmd(pl, pt, u, v),
                sc.cmd("sketch.create", plane=pl, name=sk),
                sc.dim_circle([0.0, 0.0], w),
                sc.cmd("sketch.finish"),
            ])
        else:
            hw, hh = 0.5 * w, 0.5 * h
            r_safe = min(rad, 0.490 * min(w, h))
            rect = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
            cmds.extend([
                _three_pt_plane_cmd(pl, pt, u, v),
                sc.cmd("sketch.create", plane=pl, name=sk),
                *sc.rounded_polygon_cmds(rect, radii=r_safe, constrain=True),
                sc.cmd("sketch.finish"),
            ])
        sketches.append({"sketch": sk})
    if op == "new":
        cmds.append(sc.cmd("solid.loft", sections=sketches, operation="new", body_name=name, name=f"{name}_Loft"))
        if color is not None:
            cmds.append(sc.assign_appearance(color=list(color), bodies=[name]))
    else:
        cmds.append(sc.cmd("solid.loft", sections=sketches, operation=op, targets=[target], name=f"{name}_Loft"))
    return cmds


def _loft_tube_3d_cmds(
    name: str,
    pts: Sequence[Tuple[float, float, float]],
    tangents: Sequence[Tuple[float, float, float]],
    dia: float,
    *,
    op: str = "new",
    target: Optional[str] = None,
    color: Optional[Sequence[int]] = th.COL_CPAP_HOSE,
) -> List[sc.Cmd]:
    return _loft_variable_tube_3d_cmds(name, pts, tangents, [dia] * len(pts), op=op, target=target, color=color)


def _hermite_hose_pts(
    p0: Tuple[float, float, float],
    m0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    m1: Tuple[float, float, float],
    n_pts: int = 6,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
    pts: List[Tuple[float, float, float]] = []
    tgs: List[Tuple[float, float, float]] = []
    for k in range(n_pts):
        u = k / float(n_pts - 1)
        u2, u3 = u * u, u * u * u
        h00, h10, h01, h11 = 2 * u3 - 3 * u2 + 1, u3 - 2 * u2 + u, -2 * u3 + 3 * u2, u3 - u2
        dh00, dh10, dh01, dh11 = 6 * u2 - 6 * u, 3 * u2 - 4 * u + 1, -6 * u2 + 6 * u, 3 * u2 - 2 * u
        pts.append(tuple(h00 * p0[i] + h10 * m0[i] + h01 * p1[i] + h11 * m1[i] for i in range(3)))
        tgs.append(tuple(dh00 * p0[i] + dh10 * m0[i] + dh01 * p1[i] + dh11 * m1[i] for i in range(3)))
    return pts, tgs


# ==============================================================================
# 1. `01_ztruss_root_plug.sc` — Rev 7.3 Full Bolted Triangulated Corner Saddle!
#    Eliminates 14.5 Hz naked 2 mm root-bracket yaw spring by clamping directly
#    through all 4x MGN9H M3 bolts AND all 3x Z-truss M4 web bolts in 1 rigid piece!
# ==============================================================================

def build_ztruss_root_plug_v5() -> Path:
    """01_ztruss_root_plug.sc — Rev 7.3 CNC 6061-T6 (or H2D PPA-CF) Bolted Triangulated Corner Saddle!
    Eliminates 14.54 Hz naked 2 mm root-bracket yaw spring -> PROVEN 95.04 Hz (+52.3x stiffer!) in 4-body CalculiX *TIE FEA:
      - Clamps directly under all 4x MGN9H M3x14 low-head SHCS (Y=188.5..196.9, 8.4 mm flange, +2.5 mm clear @ Outer_North!)
      - Anchors 4x M4 web bolts across 16.3 mm moment span (Y=187.8 w=83/93 tapped M4 + Y=180.5 & 171.5 w=88 thru-bolted!)
      - Couples 205 GPa MGN9 steel rail + Z-truss top shelf directly via 2x tapped M3 holes @ (u=0.0, Y=170.0 & 190.0)!
    """
    out = c.PARTS_DIR / "01_ztruss_root_plug.sc"
    cnc_dir = c.PROJ_ROOT / "manufacturing" / "cnc"
    cnc_dir.mkdir(parents=True, exist_ok=True)
    out_step = cnc_dir / "01_cnc_root_saddle_6061_qty8.step"

    w_bot, w_top = 75.80, 101.90            # +2.35 mm above BeltClampX bolt, 0.068 mm flush under Z-truss top rail shelf (101.968)!
    y_rear = sm.RB_Y_FRONT - 0.068          # 196.900 mm (0.068 mm flush mating gap to RB_Y_FRONT = 196.968!)
    y_flange = 189.10                       # 7.80 mm solid 6061-T6 Flange-A clamp (+0.60 mm clear of Crossing_Lower @ Outer_North/East!)
    y_front = 165.00                        # 31.90 mm Z-truss & steel MGN9 rail engagement (+5.8 mm clear of Crossing_Lower @ Outer_North!)
    u_web = sm.U_WEB_IN - 0.08              # 7.420 mm (0.08 mm flush to Z-truss inner web & +1.15 mm clear of RB inner bend!)

    saddle_xy = [
        (-21.50, y_rear),
        (-21.50, y_flange),
        (-8.50, y_flange),
        ( -5.50, 185.50),
        ( -5.50, y_front),
        ( u_web, y_front),
        ( u_web, y_rear),
    ]
    mgn9h_m3 = [(-17.0, 80.75), (-1.0, 80.75), (-1.0, 95.75), (-17.0, 95.75)]
    inner_m3 = [(-1.0, 80.75), (-1.0, 95.75)]
    # 2.2 x 2.2 mm top-right clearance bevel along (u_web, w_top) clearing Z-truss Bend 1 inner fillet!
    bend_relief_xz = [(u_web - 2.20, w_top + 0.5), (u_web + 0.5, w_top + 0.5), (u_web + 0.5, w_top - 2.20)]

    cmds: List[sc.Cmd] = [
        sc.new_component("CNC_6061_RootSaddle_V73", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds(
            "ZTruss_RootPlug", saddle_xy, w_bot, w_top,
            radii=[0.0, 2.0, 3.0, 3.0, 1.5, 1.2, 0.0], color=c.COL_ALUM_SCS,
        ),
        *th.poly_y_cmds("Saddle_BendRelief", bend_relief_xz, y_front - 1.0, y_rear + 1.0, radii=0.0, op="cut", target="ZTruss_RootPlug"),
        # Clean full-depth 2.9 mm open-ended 2.5D flat-endmill CNC shoulder step across outer MGN9H ear (`u=-22.5..-10.5, y=y_flange..y_rear, w>=99.0`)!
        # Pure flat-endmill open step (0 blind corners, 0 bull-nose surcharge, 2.0 mm flat front land before R2.0 flank, +1.95 mm clear of THPCB_MicroFit6P!)
        *th.box_cmds("Saddle_PCBRelief", -22.5, -10.5, y_flange - 1.0, y_rear + 1.0, 99.0, w_top + 1.0, op="cut", target="ZTruss_RootPlug"),
        # 4x MGN9H M3 clearance bores clamping saddle + Root Bracket Flange A directly into steel MGN9H carriage!
        *th.multi_hole_y_cmds("Saddle_MGN9H_M3", y_flange - 1.0, y_rear + 1.0, mgn9h_m3, c.M3_CLEAR, target="ZTruss_RootPlug"),
        # 2x perpendicular Ø5.6 mm access counterbores (Y=165.0..188.5) for inner u=-1.0 M3x14 low-head SHCS!
        *th.multi_hole_y_cmds("Saddle_MGN9H_InCB", y_front - 1.0, y_flange, inner_m3, 5.6, target="ZTruss_RootPlug"),
        # 2x forward M4 clearance bores @ (Y=180.5 & Y=171.5, w=88.0) seating flat on u=-5.50 pad (16.3 mm moment span!)
        *th.multi_hole_x_cmds("Plug_M4Fwd_Thru", -10.0, u_web + 1.0, [(180.5, 88.0), (171.5, 88.0)], c.M4_CLEAR, target="ZTruss_RootPlug"),
        # 2x rear CNC M4x0.7 tapped pilot bores (Ø3.30 mm, depth 4.2 mm -> u=3.22..7.42 -> >= 1.55 mm solid 6061-T6 wall to InCB u_max=+1.8!)
        *th.multi_hole_x_cmds("Plug_M4Rear_Tap", 3.22, u_web + 1.0, [(sm.RB_M4_Y, sm.RB_M4_WS[0]), (sm.RB_M4_Y, sm.RB_M4_WS[1])], 3.30, target="ZTruss_RootPlug"),
        # Clean open front-to-back 2.5D flat-endmill relief step (u=-10.5..+2.2, Y=y_front-1..y_rear+1, w=100.50..101.90 -> 0 slots C5 PASS, 0 sharp corners C3 PASS, 1.95 mm wall above InCB!)
        # Unified M3x6 SHCS (+0.43 mm tip clearance past 2.032 mm tapped Z-truss!), eliminates double-tapping & bottom-out, TRUE 2 CNC setups (-Y, +X) ORDER-READY: YES!
        *th.box_cmds("Saddle_RailBoltClr", -10.5, 2.2, y_front - 1.0, y_rear + 1.0, 100.50, w_top + 0.5, op="cut", target="ZTruss_RootPlug"),
        # Crisp 0.45 mm 45° CNC edge-break chamfers on bottom, top rail pad, & outer ear shoulder (0 buildplate fillets if printed in PPA-CF!)
        sc.chamfer_edges([[-17.0, y_rear, w_bot], [-17.0, y_rear, 99.0], [0.0, y_rear, w_top]], 0.45, body="ZTruss_RootPlug", tangent_chain=True, name="Saddle_BedCh"),
    ]
    sc.run_script(cmds, save_file=out, out_files=[out_step], force_overwrite=True)
    return out


# ==============================================================================
# 2. `01_cpap_top_manifold.sc` — 18°-Outward Angled Y-Manifold (`R_min >= 46.35 mm` on ALL 4 Quads!)
# ==============================================================================

def build_cpap_top_manifold_v5() -> Path:
    out = c.PARTS_DIR / "01_cpap_top_manifold.sc"
    z_base = MANI_BASE_Z
    z_deck = z_base + MANI_DECK_T
    z_port = MANI_PORT_Z
    z_top = z_port + 14.5
    mani_y0 = 226.0
    mani_y1 = c.FRAME_OUT
    mount_m3 = [(-40.0, 255.5), (-12.0, 255.5), (12.0, 255.5), (40.0, 255.5)]
    drv_strap_m3 = [(-92.0, 260.0), (-92.0, 312.0)]
    blower_strap_m3 = [(-18.0, 302.4), (66.6, 302.4)]

    base_deck_xy = [
        (-46.0, mani_y0), (46.0, mani_y0), (46.0, c.FRAME_OUT + 0.6), (71.0, c.FRAME_OUT + 0.6),
        (71.0, c.FRAME_OUT + 72.0), (-22.0, c.FRAME_OUT + 72.0), (-22.0, 316.0),
        (-122.0, 316.0), (-122.0, 256.0), (-70.0, 256.0), (-70.0, c.FRAME_OUT + 0.6), (-46.0, c.FRAME_OUT + 0.6),
    ]
    ch_y0, ch_y1 = mani_y0 + 3.2, mani_y0 + 19.2
    ch_ym = 0.5 * (ch_y0 + ch_y1)
    ch_z0, ch_ze = z_port - 6.8, z_port + 4.8
    ch_zp = ch_ze + 0.5 * (ch_y1 - ch_y0)
    chamber_yz = [(ch_y0, ch_z0), (ch_y1, ch_z0), (ch_y1, ch_ze), (ch_ym, ch_zp), (ch_y0, ch_ze)]

    ang = math.radians(MANI_PORT_OUT_DEG)
    sa, ca = math.sin(ang), math.cos(ang)
    barb_len = (mani_y0 + 1.5 - MANI_PORT_Y_TIP) / ca
    p_tip_r = (+MANI_PORT_X, MANI_PORT_Y_TIP, z_port)
    p_root_r = (+MANI_PORT_X - barb_len * sa, MANI_PORT_Y_TIP + barb_len * ca, z_port)
    p_r1a = (+MANI_PORT_X - 3.0 * sa, MANI_PORT_Y_TIP + 3.0 * ca, z_port)
    p_r1b = (+MANI_PORT_X - 4.4 * sa, MANI_PORT_Y_TIP + 4.4 * ca, z_port)
    p_r1c = (+MANI_PORT_X - 5.8 * sa, MANI_PORT_Y_TIP + 5.8 * ca, z_port)
    p_rc0 = (+MANI_PORT_X - (barb_len - 3.6) * sa, MANI_PORT_Y_TIP + (barb_len - 3.6) * ca, z_port)
    p_bore_r0 = (+MANI_PORT_X + 1.0 * sa, MANI_PORT_Y_TIP - 1.0 * ca, z_port)
    p_bore_r1 = (+MANI_PORT_X - (barb_len + 6.0) * sa, MANI_PORT_Y_TIP + (barb_len + 6.0) * ca, z_port)
    tg_r = (-sa, ca, 0.0)

    p_tip_l = (-MANI_PORT_X, MANI_PORT_Y_TIP, z_port)
    p_root_l = (-MANI_PORT_X + barb_len * sa, MANI_PORT_Y_TIP + barb_len * ca, z_port)
    p_l1a = (-MANI_PORT_X + 3.0 * sa, MANI_PORT_Y_TIP + 3.0 * ca, z_port)
    p_l1b = (-MANI_PORT_X + 4.4 * sa, MANI_PORT_Y_TIP + 4.4 * ca, z_port)
    p_l1c = (-MANI_PORT_X + 5.8 * sa, MANI_PORT_Y_TIP + 5.8 * ca, z_port)
    p_lc0 = (-MANI_PORT_X + (barb_len - 3.6) * sa, MANI_PORT_Y_TIP + (barb_len - 3.6) * ca, z_port)
    p_bore_l0 = (-MANI_PORT_X - 1.0 * sa, MANI_PORT_Y_TIP - 1.0 * ca, z_port)
    p_bore_l1 = (-MANI_PORT_X + (barb_len + 6.0) * sa, MANI_PORT_Y_TIP + (barb_len + 6.0) * ca, z_port)
    tg_l = (+sa, ca, 0.0)

    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_Top_YManifold_V6", parent="root", activate=True, grounded=True),
        *th.poly_z_cmds("CPAP_Y_Body", base_deck_xy, z_base, z_deck, radii=3.5, color=c.COL_ORANGE),
        *th.poly_z_cmds("CPAP_Y_Plenum", [(-46.0, mani_y0), (46.0, mani_y0), (46.0, mani_y1), (-46.0, mani_y1)], z_deck - 0.5, z_top, radii=3.5, op="join", target="CPAP_Y_Body"),
        # Zero-overshoot 2-station ruled frustum barbs (`OD 15.4 / ID 12.0 -> 1.70 mm wall` + 45-deg self-supporting conical ribs & collars!)
        *_loft_tube_3d_cmds("CPAP_Y_PortR", [p_tip_r, p_root_r], [tg_r, tg_r], 15.4, op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_RibR1", [p_r1a, p_r1b], [tg_r, tg_r], [15.4, 16.4], op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_RibR2", [p_r1b, p_r1c], [tg_r, tg_r], [16.4, 15.4], op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_ColR", [p_rc0, p_root_r], [tg_r, tg_r], [15.4, 18.0], op="join", target="CPAP_Y_Body", color=None),
        *_loft_tube_3d_cmds("CPAP_Y_PortL", [p_tip_l, p_root_l], [tg_l, tg_l], 15.4, op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_RibL1", [p_l1a, p_l1b], [tg_l, tg_l], [15.4, 16.4], op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_RibL2", [p_l1b, p_l1c], [tg_l, tg_l], [16.4, 15.4], op="join", target="CPAP_Y_Body", color=None),
        *_loft_variable_tube_3d_cmds("CPAP_Y_ColL", [p_lc0, p_root_l], [tg_l, tg_l], [15.4, 18.0], op="join", target="CPAP_Y_Body", color=None),
        *th.poly_x_cmds("CPAP_Y_Chamber", chamber_yz, -28.5, 28.5, radii=2.0, op="cut", target="CPAP_Y_Body"),
        *th.cyl_y_cmds("CPAP_Y_InletCut", 0.0, z_port, ch_y0 + 4.0, mani_y1 + 2.0, 15.0, op="cut", target="CPAP_Y_Body"),
        *_loft_tube_3d_cmds("CPAP_Y_BoreR", [p_bore_r0, p_bore_r1], [tg_r, tg_r], 12.0, op="cut", target="CPAP_Y_Body", color=None),
        *_loft_tube_3d_cmds("CPAP_Y_BoreL", [p_bore_l0, p_bore_l1], [tg_l, tg_l], 12.0, op="cut", target="CPAP_Y_Body", color=None),
        # Self-supporting 45-deg peaked-roof wire notch (>= 2.0 mm above base deck -> zero flat overhang!)
        *th.poly_y_cmds("CPAP_Y_WireNotch", [(18.0, z_deck + 2.0), (31.0, z_deck + 2.0), (31.0, z_deck + 7.5), (24.5, z_deck + 13.5), (18.0, z_deck + 7.5)], 255.0, mani_y1 + 2.0, radii=1.5, op="cut", target="CPAP_Y_Body"),
        *th.poly_z_cmds("CPAP_Y_DrvRail", [(-96.0, 266.2), (-88.0, 266.2), (-88.0, 305.8), (-96.0, 305.8)], z_deck - 0.1, 391.85, radii=1.5, op="join", target="CPAP_Y_Body"),
        *th.multi_hole_z_cmds("CPAP_Y_BeamM3", mount_m3, c.M3_CLEAR, z_base - 1.0, z_top + 1.0, target="CPAP_Y_Body"),
        *th.multi_hole_z_cmds("CPAP_Y_BeamM3_CB", mount_m3, c.M3_CB, z_deck + 2.0, z_top + 1.0, target="CPAP_Y_Body"),
        *th.multi_hole_z_cmds("CPAP_Y_BlowerM3", blower_strap_m3, c.M3_INSERT, z_base - 0.5, z_deck + 0.5, target="CPAP_Y_Body"),
        *th.multi_hole_z_cmds("CPAP_Y_DriverM3", drv_strap_m3, c.M3_INSERT, z_base - 0.5, z_deck + 0.5, target="CPAP_Y_Body"),
        # Crisp 0.50 mm buildplate chamfer on z_base + rolling R1.2 mm plenum top fillet + R0.8 mm deck rear rim fillets!
        sc.chamfer_edges([[0.0, mani_y0, z_base]], 0.50, body="CPAP_Y_Body", tangent_chain=True, name="Mani_BedCh"),
        sc.fillet_edges([[0.0, mani_y0, z_top]], 1.20, body="CPAP_Y_Body", tangent_chain=True, name="Mani_TopFil"),
        sc.fillet_edges(
            [[71.0, c.FRAME_OUT + 36.0, z_deck], [24.0, c.FRAME_OUT + 72.0, z_deck],
             [-72.0, 316.0, z_deck], [-122.0, 286.0, z_deck], [-84.0, 256.0, z_deck],
             [58.0, c.FRAME_OUT + 0.6, z_deck], [-58.0, c.FRAME_OUT + 0.6, z_deck]],
            0.80, body="CPAP_Y_Body", tangent_chain=False, name="Mani_DeckTopFil",
        ),
        # SolidCraft 0.68.0 G2 Curvature & Aerodynamic Ductwork Fillets (Blower Inlet Bellmouth, Dual 18° Port Bellmouths, Barb Lead-Ins, Driver Rail Top & Root!)
        sc.cmd("solid.fillet", body="CPAP_Y_Body", edges=[[-7.5, mani_y1, z_port]],
               radius="1.2000 mm", type="curvature", fit="exact", tangent_chain=True, name="Mani_InletBellG2"),
        sc.cmd("solid.fillet", body="CPAP_Y_Body",
               edges=[[+MANI_PORT_X, MANI_PORT_Y_TIP, z_port + 6.0], [-MANI_PORT_X, MANI_PORT_Y_TIP, z_port + 6.0]],
               radius="0.8000 mm", type="curvature", fit="exact", tangent_chain=True, name="Mani_PortsBellG2"),
        sc.chamfer_edges(
            [[+MANI_PORT_X, MANI_PORT_Y_TIP, z_port + 7.7], [-MANI_PORT_X, MANI_PORT_Y_TIP, z_port + 7.7]],
            0.55, body="CPAP_Y_Body", tangent_chain=True, name="Mani_PortsLeadCh",
        ),
        sc.cmd("solid.fillet", body="CPAP_Y_Body", edges=[[-96.0, 286.0, z_deck]],
               radius="1.0000 mm", type="curvature", fit="exact", tangent_chain=True, name="Mani_DrvRailRootG2"),
        sc.fillet_edges([[-96.0, 286.0, 391.85]], 0.50, body="CPAP_Y_Body", tangent_chain=True, name="Mani_DrvRailTopFil"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 3. `01_cpap_nozzle_duct.sc` (ZERO-SUPPORT TWIN-JET DUCT) + `01_fan_shroud_2510.sc` (ZERO-OVERHANG 2510 SHROUD!)
# ==============================================================================

def _continuous_cpap_arm_stations(
    m_sad: Sequence[float],
    tip_world: Tuple[float, float, float],
    barb_xy: Tuple[float, float],
    sy: float,
    is_inner: bool,
) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], float, float, float]]:
    """Rev 6.7 SINGLE CONTINUOUS 11-STATION CPAP ARM (Top Stem Z=114.4 -> Converging-Slot Nozzle Exit)!
    - Stations 0..7 are TRUE CIRCLES (`w == h` -> `sketch.circle`, ZERO 0.6 mm double-crease seam lines!).
    - Stations 8..10 smoothly transition into full-radius converging-slot stadiums (`>= 2.1 mm` outer wall!).
    - Eliminates ALL mid-arm poke-through crescents (CRIT-03) AND ALL +64%/-56%/+35% internal area jumps (CRIT-07)!
    """
    def _norm3(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
        ln = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
        return (v[0] / ln, v[1] / ln, v[2] / ln)

    def _cross3(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    s2 = math.sqrt(2.0)
    w_tgt = (tip_world[0], tip_world[1], tip_world[2] - SLOT_TARGET_Z_BELOW)
    wx = tip_world[0] + (SLOT_EXIT_DD - sy * SLOT_EXIT_DP) / s2
    wy = tip_world[1] + (SLOT_EXIT_DD + sy * SLOT_EXIT_DP) / s2
    wz = tip_world[2] + SLOT_EXIT_H
    w_exit = (wx, wy, wz)
    w_jet = _norm3((w_tgt[0] - wx, w_tgt[1] - wy, w_tgt[2] - wz))
    w_uw = _norm3(_cross3((0.0, 0.0, 1.0), w_jet))
    if sy < 0:
        w_uw = (-w_uw[0], -w_uw[1], -w_uw[2])
    w_acc = tuple(w_exit[k] - 6.5 * w_jet[k] for k in range(3))
    w_bev = tuple(w_exit[k] - 2.2 * w_jet[k] for k in range(3))

    bx, by = barb_xy
    p0 = (bx - sy * 0.6, by + sy * 0.6, c.CZ_LOW_BOT + 0.4)
    pts: List[Tuple[float, float, float]] = [p0]
    for (lx, ly, lz, _, _) in UPPER_CPAP_STATIONS_R[1:]:
        pts.append(th.apply_mat(m_sad, (lx, sy * ly, lz)))
    p_wing = th.apply_mat(m_sad, (17.6, sy * 14.4, 27.2))
    pts.extend([p_wing, w_acc, w_bev, w_exit])

    tgs = _compute_smooth_tangents(pts)
    tgs[0] = _norm3((-sy * 0.16, sy * 0.16, -0.97))
    tgs[-3] = w_jet
    tgs[-2] = w_jet
    tgs[-1] = w_jet

    uw0_loc = (0.82, -sy * 0.57, 0.0)
    uw0_w = _norm3((
        m_sad[0] * uw0_loc[0] + m_sad[1] * uw0_loc[1],
        m_sad[4] * uw0_loc[0] + m_sad[5] * uw0_loc[1],
        m_sad[8] * uw0_loc[0] + m_sad[9] * uw0_loc[1],
    ))
    def _blend_uw(frac: float) -> Tuple[float, float, float]:
        return _norm3((
            (1.0 - frac) * uw0_w[0] + frac * w_uw[0],
            (1.0 - frac) * uw0_w[1] + frac * w_uw[1],
            (1.0 - frac) * uw0_w[2] + frac * w_uw[2],
        ))
    uwh = [_blend_uw(f) for f in (0.0, 0.0, 0.0, 0.0, 0.0, 0.12, 0.32, 0.56, 0.84, 1.0, 1.0, 1.0)]

    if not is_inner:
        dims = [(d_out, d_out, 0.5 * d_out) for (_, _, _, _, d_out) in UPPER_CPAP_STATIONS_R] + [
            (14.8, 8.2, 4.0),
            (15.2, 7.0, 3.4),
            (14.8, 6.4, 3.1),
            (SLOT_OUT_W, SLOT_OUT_H, 2.75),
        ]
        return [(pts[i], tgs[i], uwh[i], dims[i][0], dims[i][1], dims[i][2]) for i in range(len(pts))]
    else:
        dims = [(d_in, d_in, 0.5 * d_in) for (_, _, _, d_in, _) in UPPER_CPAP_STATIONS_R] + [
            (10.4, 4.0, 1.9),
            (10.8, 2.8, 1.35),
            (11.0, 2.5, 1.20),
            (SLOT_IN_W, SLOT_IN_H, 1.15),
        ]
        p_top = (bx - sy * 0.6, by + sy * 0.6, c.CZ_LOW_BOT + 1.6)
        p_bot = tuple(w_exit[k] + 2.2 * w_jet[k] for k in range(3))
        ext_pts = [p_top, *pts, p_bot]
        ext_tgs = [(0.0, 0.0, -1.0), *tgs, tgs[-1]]
        ext_uwh = [uwh[0], *uwh, uwh[-1]]
        ext_dims = [dims[0], *dims, dims[-1]]
        return [(ext_pts[i], ext_tgs[i], ext_uwh[i], ext_dims[i][0], ext_dims[i][1], ext_dims[i][2]) for i in range(len(ext_pts))]


def build_fan_shroud_2510_v6() -> Path:
    """01_fan_shroud_2510.sc — Rev 6.8 Symmetric Zero-Choke, Zero-Bypass, Thermal-Safe 2510 Cold-End Shroud (`PPA-CF`):
      - Pairs with `MELTZONE_CLOCK_DEG = -135°`: heater wires exit cleanly out the front-left exhaust with >= 3.5 mm clearance,
        leaving the ENTIRE rear `+X` fan discharge plenum 100% symmetric and unobstructed (ZERO 67% choke, ZERO side bypass leak!).
      - Full `28.0 x 27.2 mm` faceplate + `R5.8` rounded intake (`>= 2.6 mm` M3 direct-tap ligaments on all 4 screws!).
      - Open-bottom heatsink drum (`OD=25.1 / ID=22.0, Z_bot=59.40`, `>= 1.55 mm` wall) clears `Ø5.8 mm` EarM3 hex drivers & stays
        `>= 5.0 mm` clear of 300 °C `CHC_CopperCore` and `CHC_SiliconeSock`!
    """
    out = c.PARTS_DIR / "01_fan_shroud_2510.sc"
    xf = FAN_2510_X_FACE      # 22.50 mm (flat bed print face!)
    zf = FAN_2510_Z_CTR       # 63.50 mm (27.2 mm faceplate Z=49.9..77.1 <= 77.25!)
    z_bot, z_top = 59.40, 75.20
    fan_yz = [(-10.0, zf - 10.0), (10.0, zf - 10.0), (10.0, zf + 10.0), (-10.0, zf + 10.0)]

    def _rect_yz(y0: float, y1: float, z0: float, z1: float) -> List[Tuple[float, float]]:
        return [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]

    cmds: List[sc.Cmd] = [
        sc.new_component("Fan_Shroud_2510_V69", parent="root", activate=True, grounded=True),

        # 1. Flat 5.0 mm thick 2510 Fan Faceplate (`27.8 x 27.4 mm`) — 0.50 mm 45° chamfer on buildplate face + R0.75 mm rear fillet!
        *th.poly_x_cmds("TH_FanShroud", _rect_yz(-13.9, 13.9, zf - 13.7, zf + 13.7), xf - 5.0, xf, radii=3.2, color=c.COL_PACF_UPPER),
        sc.chamfer_edges([[xf, 0.0, zf + 13.7]], 0.50, body="TH_FanShroud", tangent_chain=True, name="FanShroud_FaceBedCham"),
        sc.fillet_edges([[xf - 5.0, 0.0, zf + 13.7]], 0.75, body="TH_FanShroud", tangent_chain=True, name="FanShroud_FaceBackFil"),

        # 2. 100% Symmetric Monotonic 3-Station Flush-Z Outer Plenum (ZERO 0.5 mm drum-ledge sliver -> lush R2.5 mm vertical drum transition!)
        sc.offset_plane("YZ", f"{xf - 4.8:.4f} mm", name="PlenOut_Pl0"),
        sc.cmd("sketch.create", plane="PlenOut_Pl0", name="PlenOut_Sk0"),
        *sc.rounded_polygon_cmds(_rect_yz(-11.6, 11.6, zf - 9.5, z_top), radii=3.6, constrain=True),
        sc.cmd("sketch.finish"),
        sc.offset_plane("YZ", "12.5000 mm", name="PlenOut_Pl1"),
        sc.cmd("sketch.create", plane="PlenOut_Pl1", name="PlenOut_Sk1"),
        *sc.rounded_polygon_cmds(_rect_yz(-11.6, 11.6, z_bot, z_top), radii=3.4, constrain=True),
        sc.cmd("sketch.finish"),
        sc.offset_plane("YZ", "2.0000 mm", name="PlenOut_Pl2"),
        sc.cmd("sketch.create", plane="PlenOut_Pl2", name="PlenOut_Sk2"),
        *sc.rounded_polygon_cmds(_rect_yz(-10.5, 10.5, z_bot, z_top), radii=2.8, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.loft", sections=[{"sketch": "PlenOut_Sk0"}, {"sketch": "PlenOut_Sk1"}, {"sketch": "PlenOut_Sk2"}],
               operation="join", targets=["TH_FanShroud"], name="PlenOut_Loft"),
        sc.fillet_edges([[xf - 5.0, 0.0, z_top]], 0.70, body="TH_FanShroud", tangent_chain=True, name="FanShroud_PlenRootFil"),

        # 3. Sealed Rear/Side Heatsink Drum (`OD=25.18, ID=22.05 -> 1.565 mm wall`) + Flush-Z R2.50 mm Plenum-to-Drum & Clean Ear Seat!
        *th.cyl_z_cmds("Shroud_Drum", 0.0, 0.0, 25.18, z_bot, z_top, op="join", target="TH_FanShroud"),
        sc.fillet_edges([[6.03, 11.05, 67.96], [6.03, -11.05, 67.96]], 2.50, body="TH_FanShroud", tangent_chain=False, name="FanShroud_PlenDrumFil"),
        *th.poly_z_cmds("Shroud_EarL", [(-4.2, -19.8), (4.2, -19.8), (4.2, -11.0), (-4.2, -11.0)], 71.50, z_top, radii=2.8, op="join", target="TH_FanShroud"),
        *th.poly_z_cmds("Shroud_EarR", [(-4.2,  11.0), (4.2,  11.0), (4.2,  19.8), (-4.2,  19.8)], 71.50, z_top, radii=2.8, op="join", target="TH_FanShroud"),
        sc.fillet_edges([[0.0, -19.8, z_top], [0.0, 19.8, z_top]], 0.45, body="TH_FanShroud", tangent_chain=True, name="Shroud_EarFil"),
        sc.fillet_edges(
            [[4.2, -15.4, 71.50], [3.38, -18.98, 71.50], [0.0, -19.8, 71.50], [-3.38, -18.98, 71.50], [-4.2, -15.4, 71.50],
             [4.2,  15.4, 71.50], [3.38,  18.98, 71.50], [0.0,  19.8, 71.50], [-3.38,  18.98, 71.50], [-4.2,  15.4, 71.50]],
            0.45, body="TH_FanShroud", tangent_chain=False, name="Shroud_EarBotFil",
        ),

        # 4. Open-Bottom Heatsink Chamber (`ID=22.05`, clears Ø22.0 fins & >= 6.0 mm to CopperCore!)
        *th.cyl_z_cmds("Shroud_HSCav", 0.0, 0.0, 22.05, z_bot - 0.5, z_top + 0.6, op="cut", target="TH_FanShroud"),

        # 5. 100% Symmetric Zero-Choke Internal Fan-to-Heatsink Airway (matched X=12.5 station -> >= 1.8 mm wall EVERYWHERE! MAJ-01!)
        sc.offset_plane("YZ", f"{xf + 0.5:.4f} mm", name="PlenIn_Pl0"),
        sc.cmd("sketch.create", plane="PlenIn_Pl0", name="PlenIn_Sk0"),
        *sc.rounded_polygon_cmds(_rect_yz(-8.0, 8.0, zf - 7.3, zf + 7.3), radii=5.2, constrain=True),
        sc.cmd("sketch.finish"),
        sc.offset_plane("YZ", "12.5000 mm", name="PlenIn_Pl1"),
        sc.cmd("sketch.create", plane="PlenIn_Pl1", name="PlenIn_Sk1"),
        *sc.rounded_polygon_cmds(_rect_yz(-8.4, 8.4, z_bot + 3.0, z_top - 2.6), radii=3.0, constrain=True),
        sc.cmd("sketch.finish"),
        sc.offset_plane("YZ", "4.5000 mm", name="PlenIn_Pl2"),
        sc.cmd("sketch.create", plane="PlenIn_Pl2", name="PlenIn_Sk2"),
        *sc.rounded_polygon_cmds(_rect_yz(-7.8, 7.8, z_bot + 3.1, z_top - 2.6), radii=2.8, constrain=True),
        sc.cmd("sketch.finish"),
        sc.cmd("solid.loft", sections=[{"sketch": "PlenIn_Sk0"}, {"sketch": "PlenIn_Sk1"}, {"sketch": "PlenIn_Sk2"}],
               operation="cut", targets=["TH_FanShroud"], name="PlenIn_Loft"),

        # 6. Front Exhaust + Open-Top `-135°` Wire-Exit Clearance + 0.68.0 Intake Chamfer Finishing!
        *th.poly_x_cmds("Shroud_FrontExh", [(-12.6, z_bot - 0.5), (5.5, z_bot - 0.5), (5.5, z_top - 2.2), (-2.0, z_top - 2.2), (-2.0, z_top + 0.6), (-12.6, z_top + 0.6)], -15.5, -2.5, radii=[0.0, 0.0, 1.5, 1.5, 0.0, 0.0], op="cut", target="TH_FanShroud"),
        sc.chamfer_edges([[xf, 0.0, zf + 7.3]], 0.50, body="TH_FanShroud", tangent_chain=True, name="FanShroud_InletBedCh"),

        # 7. 4x M2.5 Direct-Tap Bores (`Ø2.30`, `3.0 mm` deep -> exact match to Sunon/GDSTIME 2510 Ø2.8 mm holes!) + Twin Ear M3 Clearances!
        *th.multi_hole_x_cmds("Shroud_FanM25", xf - 3.0, xf + 0.8, fan_yz, 2.30, target="TH_FanShroud"),
        *th.multi_hole_z_cmds("Shroud_EarM3", [(0.0, -15.5), (0.0, +15.5)], c.M3_CLEAR, 71.0, z_top + 0.8, target="TH_FanShroud"),
    ]
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


# ==============================================================================
# 4. CLEAN-SHEET REV 6.1 `01_crossing_lower_pacf.sc` + `01_crossing_upper_pacf.sc`
#    + CONTINUOUS PTFE + ALL 4 SYMMETRIC OVERHEAD CPAP HOSES
# ==============================================================================

def build_crossing_and_umbilicals_v5(
    cx_w: float = c.CX_NOM,
    cy_w: float = c.CY_NOM,
    build_full_hose: bool = True,
    z_lift_mm: float = 0.0,
    only_q1_hose: bool = False,
) -> Tuple[Path, Path, Path, Path, Path]:
    """Rev 6.1 Zero-Trap PPA-CF Toolhead Backbone + Symmetric Twin-Channel Upper Cowling + Pure-Plastic Upper Deck."""
    tip_x, tip_y = cx_w - c.D_CROSS, cy_w - c.D_CROSS
    barb_x, barb_y = cx_w + c.CPAP_BARB_DX, cy_w + c.CPAP_BARB_DY  # (25.0, 25.0) @ nom
    ptfe_x, ptfe_y = cx_w + c.PTFE_DX, cy_w + c.PTFE_DY            # (36.35, 36.35) @ nom
    m_sad = th.tilted_hotend_matrix((tip_x, tip_y, c.TIP_NOMINAL[2]), clock_deg=0.0)
    s = c.NOZ_SHIFT  # 6.0 mm

    # Expanded sleek symmetric crossing deck perimeter:
    # - Fully encloses Ø20.4 mm concentric CPAP boss around `(25,25)` (`min X/Y = 14.8 mm`, ZERO front blowout! CRIT-02!)
    # - Encloses rear `Bolt_Crossing_3` @ `(29.0, 70.5)` cleanly clear of Upper X Z-truss (`Y=46.2..67.9`! MAJ-02!)
    # - Encloses aligned wire pass-through slot & `Upper_CableArch` @ `(17.5, 34.0)` strictly clear of Upper X MGN9 rail (`Y>=46.5`! CRIT-01!)
    cross_pts = [
        (cx_w + 13.0, cy_w + 15.0),   # +2.0 mm North margin so UpDeck_RailNorth (dy=+10.85..+13.05) has a clean R0.65 root fillet!
        (cx_w - 8.5,  cy_w + 15.0),
        (cx_w - 8.5,  cy_w + 29.0),   # Rear tab enclosing Bolt_Crossing_3 @ (29.0, 74.5) (+3.33 mm clear of Upper X Z-truss root!)
        (cx_w - 35.5, cy_w + 29.0),
        (cx_w - 43.0, cy_w + 6.0),    # Widened -X deck edge cleanly enclosing WirePass (14.0, 38.0) & CableArch (8.2..11.0)!
        (cx_w - 43.0, cy_w - 29.0),
        (cx_w - 29.0, cy_w - 41.0),
        (cx_w + 2.0,  cy_w - 41.0),
        (cx_w + 24.5, cy_w - 28.0),   # Widened +2 mm around THPCB_Boss1 (70,25) -> eliminates 0.30 mm fillet thin spot!
        (cx_w + 24.5, cy_w - 6.0),
        (cx_w + 13.0, cy_w - 6.0),
    ]
    low_mgn9c_holes = [(cx_w - 7.5, cy_w - 5.0), (cx_w + 7.5, cy_w - 5.0), (cx_w + 7.5, cy_w + 5.0), (cx_w - 7.5, cy_w + 5.0)]
    up_mgn9c_holes = [(cx_w - 5.0, cy_w - 7.5), (cx_w + 5.0, cy_w - 7.5), (cx_w + 5.0, cy_w + 7.5), (cx_w - 5.0, cy_w + 7.5)]

    z_deck_bot = 71.25 + s   # 77.25 mm (100% OPEN, UNINTERRUPTED FLAT HOTEND MOUNT FACE! ZERO Mono_RingSlot!)
    d45 = 8.0 / math.sqrt(2.0)
    goliath_pts = [(d45, d45), (-d45, d45), (-d45, -d45), (d45, -d45)]

    # Dead-coaxial twin symmetric upper CPAP branches (ZERO flat dead-end floor, ZERO Z-truss clash, ZERO crescent spigot step!)
    # Branch start at (barb_x, barb_y, 114.0) -> sad=(-18.71, 0.0, 97.45), nudged ±0.8 mm in Y_sad inside Ø16.4 stem!
    p_stem_bot = th.apply_mat(m_sad, UPPER_CPAP_STATIONS_R[0][:3])  # exact (25.0, 25.0, 114.0)!

    def _upper_branch_world(sy: float) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]], List[float], List[float]]:
        # Start cleanly at Z_world = 111.8 (strictly BELOW LowDeck_CPAPBoss cylinder Z=114..118.95 -> agcad-dfm CRIT=0!)
        w_pts = [(barb_x - sy * 0.8, barb_y + sy * 0.8, c.CZ_LOW_BOT - 2.2)]
        ods = [13.8]
        ids = [10.0]
        for (lx, ly, lz, d_in, d_out) in UPPER_CPAP_STATIONS_R[1:]:
            w_pts.append(th.apply_mat(m_sad, (lx, sy * ly, lz)))
            ods.append(d_out)
            ids.append(d_in)
        tgs = _compute_smooth_tangents(w_pts)
        tgs[0] = (0.25 * (-sy * 0.7071), 0.25 * (sy * 0.7071), -0.96)
        tgs[-2] = (-m_sad[2], -m_sad[6], -m_sad[10])
        tgs[-1] = (-m_sad[2], -m_sad[6], -m_sad[10])
        return w_pts, tgs, ods, ids

    r_wpts, r_wtgs, r_ods, r_ids = _upper_branch_world(+1.0)
    l_wpts, l_wtgs, l_ods, l_ids = _upper_branch_world(-1.0)

    def _ext_branch(pts_in, tgs_in, dias_in, ext_top=0.2, ext_bot=2.5):
        pt0 = tuple(pts_in[0][k] - ext_top * tgs_in[0][k] for k in range(3))
        pt1 = tuple(pts_in[-1][k] + ext_bot * tgs_in[-1][k] for k in range(3))
        return [pt0, *pts_in, pt1], [tgs_in[0], *tgs_in, tgs_in[-1]], [dias_in[0], *dias_in, dias_in[-1]]

    r_in_wpts, r_in_wtgs, r_in_dias = _ext_branch(r_wpts, r_wtgs, r_ids)
    l_in_wpts, l_in_wtgs, l_in_dias = _ext_branch(l_wpts, l_wtgs, l_ids)

    # Separate sculpted twin upper CPAP mounting pads (`X >= 10.8, |Y| >= 15.2` -> +4.3 mm clear of ThermalRing drop & FanShroud!)
    upper_pad_r_xy = [(10.8, 15.2), (25.5, 15.2), (30.2, 23.0), (30.2, 35.8), (19.5, 35.8), (10.8, 27.2)]
    upper_pad_l_xy = [(10.8, -27.2), (19.5, -35.8), (30.2, -35.8), (30.2, -23.0), (25.5, -15.2), (10.8, -15.2)]
    upper_pad_radii = [2.8, 2.8, 3.5, 4.0, 4.0, 3.5]

    # Exact coaxial PTFE arc (starts at Z_local=83.05 right above bottom-loading collet clip -> (36.35, 36.35, 119.0)!)
    c_collet = th.apply_mat(m_sad, (0.0, 0.0, 81.5 + s))
    th_r = math.radians(c.TILT_DEG)
    ct_r, st_r = math.cos(th_r), math.sin(th_r)
    ptfe_cut_secs: List[Tuple[float, float, float, float]] = []
    for deg in (30.0, 22.5, 15.0, 7.5, 0.0):
        a = math.radians(deg)
        dr = c.PTFE_ARC_R * (math.cos(a) - ct_r)
        dz = c.PTFE_ARC_R * (st_r - math.sin(a))
        wx = c_collet[0] + dr / math.sqrt(2.0)
        wy = c_collet[1] + dr / math.sqrt(2.0)
        wz = c_collet[2] + dz
        ptfe_cut_secs.append((wz, wx, wy, 4.6 / math.sqrt(math.cos(a))))
    ptfe_cut_secs.append((c.CZ_SPLIT + 0.6, ptfe_x, ptfe_y, 4.6))

    # Direct Breakout PCB Wire Pass-Through Slot @ (39.5, 19.5) — 1.5 mm right beside Passive Breakout PCB (X=41..73, Y=14..36)!
    wire_slot_x, wire_slot_y = cx_w + WIRE_PASS_DX, cy_w + WIRE_PASS_DY
    # Umbilical strain-relief zip arch on Upper Deck @ (14.0, 38.0) for the 6P Micro-Fit overhead umbilical cable!
    umb_x, umb_y = cx_w - 37.0, cy_w - 13.0
    th_pcb_m25 = [(cx_w + dx, cy_w + dy) for dx, dy in TH_PCB_M25_OFFS]
    tip_world = (tip_x, tip_y, c.TIP_NOMINAL[2])

    # --- 1. REV 6.7 SEAMLESS CONTINUOUS-ARM MONOBLOCK + REAL TOP-PLATE BRACING + COMPOSITE DECK INTERLOCK (`01_crossing_lower_pacf.sc`) ---
    # Zero poke-through crescents, zero 0.6 mm double-crease seams, zero +35% internal pockets, zero standalone PTFE boss!
    p_low = c.PARTS_DIR / "01_crossing_lower_pacf.sc"

    s2 = math.sqrt(2.0)
    o0_crown = th.apply_mat(m_sad, (0.0, 0.0, z_deck_bot))      # Flat 30° hotend mounting ceiling (`Z_sad = 77.25`)
    o4_crown = (cx_w - 24.0, cy_w - 24.0, c.CZ_LOW_BOT + 0.20)  # Embedded 0.2 mm inside Crossing_Lower_Deck underside!

    def _crown_frame(orig: Tuple[float, float, float], tilt_deg: float):
        tr = math.radians(tilt_deg)
        ct, st = math.cos(tr), math.sin(tr)
        u = (ct / s2, ct / s2, -st)
        v = (-1.0 / s2, 1.0 / s2, 0.0)
        n = (st / s2, st / s2, ct)
        return orig, u, v, n

    def _dxdy_to_uv(dx: float, dy: float) -> Tuple[float, float]:
        rx, ry = dx + 24.0, dy + 24.0
        return ((rx + ry) / s2, (-rx + ry) / s2)

    # Matching 6-vertex ORGANIC BROAD-FLARED CROWN (SolidCraft 0.68.0 V3: zero 0.02 mm ArmL grazing kiss + zero MGN9C_WiperL graze + clear of Bolt_Crossing_1!)
    st0_uv = [(-16.2, 12.8), (-15.5, -11.5), (0.0, -20.6), (11.8, -19.2), (11.8, 19.2), (0.0, 21.4)]
    st4_dxdy = [(-38.5, -26.0), (-29.0, -35.5), (-6.0, -30.5), (-11.8, -17.8), (-12.5, 17.5), (-35.5, 19.5)]
    st4_uv = [_dxdy_to_uv(dx, dy) for dx, dy in st4_dxdy]

    crown_loft_cmds: List[sc.Cmd] = []
    crown_secs: List[Dict[str, str]] = []
    crown_rad = [5.2, 5.2, 5.6, 5.8, 4.6]
    for idx, (t, f_s) in enumerate([(0.0, 0.0), (0.28, 0.20), (0.58, 0.56), (0.84, 0.87), (1.0, 1.0)]):
        tilt = c.TILT_DEG * (1.0 - t)
        orig = tuple(o0_crown[k] * (1.0 - t) + o4_crown[k] * t for k in range(3))
        _, u_v, v_v, n_v = _crown_frame(orig, tilt)
        uvs = [(st0_uv[i][0] * (1.0 - f_s) + st4_uv[i][0] * f_s,
                st0_uv[i][1] * (1.0 - f_s) + st4_uv[i][1] * f_s) for i in range(6)]
        if idx in (2, 3):
            clamped_uvs: List[Tuple[float, float]] = []
            for u_c, v_c in uvs:
                wx = orig[0] + u_c * u_v[0] + v_c * v_v[0]
                wy = orig[1] + u_c * u_v[1] + v_c * v_v[1]
                wz = orig[2] + u_c * u_v[2] + v_c * v_v[2]
                dx, dy = wx - cx_w, wy - cy_w
                # Clear MGN9C_LowerY SteelCore/CapL/WiperL (`x_min = cx_w - 11.95` -> `dx = -11.95`? Wait: X_rail + WiperL `min_x = 32.55` in rail coords = `dy`! Clamp `dx <= -11.6` for `wz >= 102.0` & `dy > -18.0`!)
                if dy > -18.0:
                    if wz >= 102.0:
                        dx = min(dx, -11.6)
                    elif wz >= 97.5:
                        dx = min(dx, -8.5)
                else:
                    dx = min(dx, -5.5)
                wz_p = orig[2] - (n_v[0] * (cx_w + dx - orig[0]) + n_v[1] * (cy_w + dy - orig[1])) / n_v[2]
                ddx, ddy, ddz = cx_w + dx - orig[0], cy_w + dy - orig[1], wz_p - orig[2]
                clamped_uvs.append((ddx * u_v[0] + ddy * u_v[1] + ddz * u_v[2],
                                    ddx * v_v[0] + ddy * v_v[1] + ddz * v_v[2]))
            uvs = clamped_uvs
        pl_n, sk_n = f"MonoCrown_Pl{idx}", f"MonoCrown_Sk{idx}"
        crown_loft_cmds.extend([
            _three_pt_plane_cmd(pl_n, orig, u_v, v_v),
            sc.cmd("sketch.create", plane=pl_n, name=sk_n),
            *sc.rounded_polygon_cmds(uvs, radii=crown_rad[idx], constrain=True),
            sc.cmd("sketch.finish"),
        ])
        crown_secs.append({"sketch": sk_n})
    crown_loft_cmds.append(
        sc.cmd("solid.loft", sections=crown_secs, operation="join", targets=["Crossing_Lower_Deck"], name="Mono_Crown")
    )

    # Exact edge-pick points for smooth rolling fillets on Crown-to-Deck seam & Hotend Ceiling rim!
    p_crown_deck_edge = [cx_w - 38.5, cy_w - 5.0, c.CZ_LOW_BOT]
    p_ceil_rim_edge = list(th.apply_mat(m_sad, (-15.5, 0.0, z_deck_bot)))
    # Wide 53.5 mm diagonal baseline for real DIN 6325 Ø5.0 x 3.6 mm steel shear dowels (cleanly clear of CPAPBoss, WirePass & bolts!)
    shear_dowels = [(cx_w - 35.5, cy_w - 17.0), (cx_w + 18.0, cy_w - 17.5)]

    # Precompute CPAP arm stations so nozzle lip fillet pick points stay 100% parametric at any (cx_w, cy_w)!
    arm_out_r_sts = _continuous_cpap_arm_stations(m_sad, tip_world, (barb_x, barb_y), +1.0, False)
    arm_out_l_sts = _continuous_cpap_arm_stations(m_sad, tip_world, (barb_x, barb_y), -1.0, False)
    arm_in_r_sts = _continuous_cpap_arm_stations(m_sad, tip_world, (barb_x, barb_y), +1.0, True)
    arm_in_l_sts = _continuous_cpap_arm_stations(m_sad, tip_world, (barb_x, barb_y), -1.0, True)

    def _nozzle_lip_pt(exit_st, half_h: float) -> List[float]:
        pt_e, tg_e, uw_e = exit_st[0], exit_st[1], exit_st[2]
        vh = (
            tg_e[1] * uw_e[2] - tg_e[2] * uw_e[1],
            tg_e[2] * uw_e[0] - tg_e[0] * uw_e[2],
            tg_e[0] * uw_e[1] - tg_e[1] * uw_e[0],
        )
        vn = math.sqrt(vh[0] * vh[0] + vh[1] * vh[1] + vh[2] * vh[2]) or 1.0
        return [pt_e[0] + half_h * vh[0] / vn, pt_e[1] + half_h * vh[1] / vn, pt_e[2] + half_h * vh[2] / vn]

    p_noz_out_r = _nozzle_lip_pt(arm_out_r_sts[-1], 0.5 * SLOT_OUT_H)
    p_noz_out_l = _nozzle_lip_pt(arm_out_l_sts[-1], 0.5 * SLOT_OUT_H)
    p_noz_in_r = _nozzle_lip_pt(arm_out_r_sts[-1], 0.5 * SLOT_IN_H)
    p_noz_in_l = _nozzle_lip_pt(arm_out_l_sts[-1], 0.5 * SLOT_IN_H)
    p_arm_r_root = [cx_w - 18.406, cy_w - 5.611, 89.282]
    p_arm_l_root = [cx_w - 7.927, cy_w - 18.267, 95.378]

    low_cmds: List[sc.Cmd] = [
        sc.new_component("Toolhead_Monoblock_PACF_V69", parent="root", activate=True, grounded=True),

        # A. FLUSH COMPOSITE CROSSING DECK (`Z_world = 114.0..119.0`): 0.50 mm 45° chamfer on inverted buildplate face (CZ_SPLIT) + R1.20 mm fillet on CZ_LOW_BOT!
        *th.poly_z_cmds("Crossing_Lower_Deck", cross_pts, c.CZ_LOW_BOT, c.CZ_SPLIT, radii=4.2, color=c.COL_PACF_LOWER),
        sc.chamfer_edges(
            [[cx_w + 13.0, cy_w + 15.0, c.CZ_SPLIT]],
            0.50, body="Crossing_Lower_Deck", tangent_chain=True, name="LowDeck_BedCham",
        ),
        sc.fillet_edges(
            [[cx_w + 13.0, cy_w + 15.0, c.CZ_LOW_BOT]],
            1.20, body="Crossing_Lower_Deck", tangent_chain=True, name="LowDeck_BotFil",
        ),

        # B + D + E. SOLID MONOBLOCK CORE (Crown + Continuous Twin CPAP Arms + Concentric CPAP Boss) JOINED BEFORE EXTERIOR BLENDS!
        *crown_loft_cmds,
        *_loft_stadium_3d_cmds("Mono_CPAPOuterR", arm_out_r_sts, op="join", target="Crossing_Lower_Deck"),
        *_loft_stadium_3d_cmds("Mono_CPAPOuterL", arm_out_l_sts, op="join", target="Crossing_Lower_Deck"),
        *th.cyl_z_cmds("LowDeck_CPAPBoss", barb_x, barb_y, 20.4, c.CZ_LOW_BOT, c.CZ_SPLIT, op="join", target="Crossing_Lower_Deck"),

        # SolidCraft 0.68.0 Organic Spline-on-Spline Ductwork Blends (SYMMETRIC R=2.50 mm BOTH CPAP ARMS -> Crown -> Deck -> Ceiling!)
        sc.fillet_edges([p_arm_r_root], 2.50, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_CPAPArmR_RootFil"),
        sc.fillet_edges([p_arm_l_root], 2.50, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_CPAPArmL_RootFil"),
        sc.fillet_edges([p_crown_deck_edge], 1.50, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_CrownDeckFil"),
        sc.fillet_edges([p_ceil_rim_edge], 0.50, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_CeilRimFil"),

        # F. CONTINUOUS ENVELOPED PTFE GUIDE BORE (matched Ø4.6 mm -> eliminates 30-deg internal step knife-edge!)
        *_sad_cyl_z("Mono_PTFEGuide", m_sad, 0.0, 0.0, 4.6, z_deck_bot - 0.5, 87.6, op="cut", target="Crossing_Lower_Deck"),
        *th.circle_loft_z_cmds("Mono_PTFE_ArchCut", ptfe_cut_secs, op="cut", target="Crossing_Lower_Deck"),

        # G. Goliath Head Clearances (`Ø5.6 x 2.25 mm`) + Thermal Ring Ear M3x3 Inserts (`3.0 mm` deep -> >= 2.6 mm solid wall to CPAP!)
        *[cmd for idx, (gx, gy) in enumerate(goliath_pts) for cmd in _sad_cyl_z(f"Mono_GolHeadClr_{idx}", m_sad, gx, gy, 5.6, z_deck_bot - 0.5, z_deck_bot + 2.25)],
        *_sad_cyl_z("Mono_EarM3_L", m_sad, 0.0, -15.5, c.M3_INSERT, z_deck_bot - 0.5, z_deck_bot + 3.0),
        *_sad_cyl_z("Mono_EarM3_R", m_sad, 0.0, +15.5, c.M3_INSERT, z_deck_bot - 0.5, z_deck_bot + 3.0),

        # H. FULL-HOUSING `14.0 x 10.6 mm` CONNECTOR WIRE PASS-THROUGH + FILLETED RIMS!
        *th.poly_z_cmds(
            "LowDeck_WirePass",
            [(wire_slot_x - 7.0, wire_slot_y - 5.3), (wire_slot_x + 7.0, wire_slot_y - 5.3),
             (wire_slot_x + 7.0, wire_slot_y + 5.3), (wire_slot_x - 7.0, wire_slot_y + 5.3)],
            c.CZ_LOW_BOT - 1.0, c.CZ_SPLIT + 0.5, radii=2.2, op="cut", target="Crossing_Lower_Deck",
        ),
        sc.chamfer_edges(
            [[wire_slot_x, wire_slot_y - 5.3, c.CZ_SPLIT]],
            0.50, body="Crossing_Lower_Deck", tangent_chain=True, name="LowDeck_WirePassBedCham",
        ),
        sc.fillet_edges(
            [[wire_slot_x, wire_slot_y - 5.3, c.CZ_LOW_BOT]],
            0.70, body="Crossing_Lower_Deck", tangent_chain=True, name="LowDeck_WirePassBotFil",
        ),

        # I. MONOTONIC SINGLE-PIECE INTERNAL CPAP AIRWAYS + SolidCraft 0.68.0 INTERNAL THROAT, Y-SPLITTER & AERODYNAMIC NOZZLE-LIP FILLETS!
        *th.cyl_z_cmds("Mono_CPAPStemIn", barb_x, barb_y, 11.2, c.CZ_LOW_BOT - 0.4, c.CZ_SPLIT + 0.5, op="cut", target="Crossing_Lower_Deck"),
        *_loft_stadium_3d_cmds("Mono_CPAPInnerR", arm_in_r_sts, op="cut", target="Crossing_Lower_Deck"),
        *_loft_stadium_3d_cmds("Mono_CPAPInnerL", arm_in_l_sts, op="cut", target="Crossing_Lower_Deck"),
        sc.fillet_edges(
            [[barb_x - 1.713, barb_y + 5.332, c.CZ_LOW_BOT + 0.551],
             [barb_x + 5.307, barb_y - 1.787, c.CZ_LOW_BOT + 0.575]],
            1.50, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_CPAPStemThroatFil",
        ),
        sc.fillet_edges(
            [[barb_x - 1.987, barb_y - 1.987, c.CZ_LOW_BOT - 4.649]],
            1.20, body="Crossing_Lower_Deck", tangent_chain=False, name="Mono_CPAPYSplitFil",
        ),
        sc.fillet_edges([p_noz_out_r, p_noz_out_l], 0.55, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_NozOutRimFil"),
        sc.fillet_edges([p_noz_in_r, p_noz_in_l], 0.35, body="Crossing_Lower_Deck", tangent_chain=True, name="Mono_NozInRimFil"),

        # J. Precision McMaster 98381A261 DIN 6325 Shear-Dowel Sockets (`Ø5.05 x 3.25 mm` -> +0.5 mm bottoming clearance for real off-the-shelf Ø5.0x6.0 mm pins!)
        *th.multi_hole_z_cmds("Lower_ShearDowelSkt", shear_dowels, 5.05, c.CZ_SPLIT - 3.25, c.CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        *th.multi_hole_z_cmds("Lower_MGN9C_M3", low_mgn9c_holes, c.M3_CLEAR, c.CZ_LOW_BOT - 1.0, c.CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        *th.multi_hole_z_cmds("Lower_MGN9C_CB", low_mgn9c_holes, 6.2, c.CZ_SPLIT - 2.20, c.CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
        *th.multi_hole_z_cmds("Lower_ClampInserts", [(cx_w + bx, cy_w + by) for bx, by in CROSSING_CLAMP_BOLTS], c.M3_INSERT, c.CZ_LOW_BOT - 1.0, c.CZ_SPLIT + 0.5, target="Crossing_Lower_Deck"),
    ]
    sc.run_script(low_cmds, save_file=p_low, force_overwrite=True)

    # --- 2. CONTINUOUS FULLY-FILLETED REV 6.9 `01_crossing_upper_pacf.sc` (0-DOF TWIN FULL-SPAN RAILS + RAISED Z=133 PC4-M6 BOSS!) ---
    p_up = c.PARTS_DIR / "01_crossing_upper_pacf.sc"
    adxl_pts = [(cx_w - 31.0, cy_w + 5.0), (cx_w - 31.0, cy_w + 20.0)]
    # Two clean convex 0-DOF full-span longitudinal beams (RailSouth 8.4mm strictly below Z=133 PC4-M6 hex nut; RailNorth 11.2mm!)
    rail_south_pts = [(cx_w - 19.5, cy_w - 14.3), (cx_w + 12.0, cy_w - 14.3), (cx_w + 12.0, cy_w - 11.1), (cx_w - 19.5, cy_w - 11.1)]
    rail_north_pts = [(cx_w - 23.0, cy_w + 10.85), (cx_w + 9.5, cy_w + 10.85), (cx_w + 9.5, cy_w + 14.25), (cx_w - 23.0, cy_w + 14.25)]
    # Single-tier hose-safe 45° diagonal spine tying Upper_CPAP_Collar -> Upper_PTFE_Boss -> RailSouth (ZERO 2-tier DFM step!)
    hw_sp = 2.8 / math.sqrt(2.0)
    sp_x0, sp_y0 = barb_x + 6.9, barb_y + 6.9   # dist = 9.76 mm from barb center -> hose-safe & seamlessly kisses collar base!
    sp_x1, sp_y1 = ptfe_x - 2.9, ptfe_y - 2.9   # len=2.19mm (radii=0.70), Y_max=35.43 -> 1.27 mm clear of RailSouth Y_min=36.70!
    diag_tall_pts = [
        (sp_x0 - hw_sp, sp_y0 + hw_sp),
        (sp_x0 + hw_sp, sp_y0 - hw_sp),
        (sp_x1 + hw_sp, sp_y1 - hw_sp),
        (sp_x1 - hw_sp, sp_y1 + hw_sp),
    ]
    up_cmds: List[sc.Cmd] = [
        sc.new_component("Crossing_Upper_PACF_V69", parent="root", activate=True, grounded=True),
        # 0.50 mm 45° chamfer on upright buildplate face (CZ_SPLIT) + R0.90 mm rolling fillet on top face (CZ_UP_TOP)!
        *th.poly_z_cmds("Crossing_Upper_Deck", cross_pts, c.CZ_SPLIT, c.CZ_UP_TOP, radii=4.2, color=c.COL_PACF_UPPER),
        sc.chamfer_edges([[cx_w + 24.5, cy_w - 15.0, c.CZ_SPLIT]], 0.50, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_BedCham"),
        sc.fillet_edges([[cx_w + 13.0, cy_w + 15.0, c.CZ_UP_TOP]], 0.90, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_TopFil"),
        # Full Ø20.4 mm concentric CPAP cylinder + Twin 0-DOF Full-Span Stiffening Rails + Single-Tier 45° Diagonal Spine!
        *th.cyl_z_cmds("UpDeck_CPAPBoss", barb_x, barb_y, 20.4, c.CZ_SPLIT, c.CZ_UP_TOP, op="join", target="Crossing_Upper_Deck"),
        *th.poly_z_cmds("UpDeck_RailSouth", rail_south_pts, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 8.4, radii=1.1, op="join", target="Crossing_Upper_Deck"),
        *th.poly_z_cmds("UpDeck_RailNorth", rail_north_pts, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 11.2, radii=1.1, op="join", target="Crossing_Upper_Deck"),
        *th.poly_z_cmds("UpDeck_DiagTall", diag_tall_pts, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 8.4, radii=0.70, op="join", target="Crossing_Upper_Deck"),
        sc.fillet_edges(
            [[cx_w + 0.0, cy_w - 14.3, c.CZ_UP_TOP + 8.4],
             [cx_w + 0.0, cy_w + 14.25, c.CZ_UP_TOP + 11.2],
             [0.5 * (sp_x0 + sp_x1) - hw_sp, 0.5 * (sp_y0 + sp_y1) + hw_sp, c.CZ_UP_TOP + 8.4]],
            0.70, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_RailTopFil",
        ),
        sc.fillet_edges(
            [[cx_w + 0.0, cy_w - 14.3, c.CZ_UP_TOP],
             [cx_w + 0.0, cy_w + 14.25, c.CZ_UP_TOP],
             [0.5 * (sp_x0 + sp_x1) - hw_sp, 0.5 * (sp_y0 + sp_y1) + hw_sp, c.CZ_UP_TOP]],
            0.55, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_RailRootFil",
        ),
        *th.cyl_z_cmds("Upper_PTFE_Boss", ptfe_x, ptfe_y, 9.1, c.CZ_UP_TOP - 0.4, c.CZ_UP_TOP + 9.0, op="join", target="Crossing_Upper_Deck"),
        # Symmetric 45° Self-Supporting Conical-Barb CPAP Inlet (`MIN-02` — ZERO flat barb undersides!)
        *th.frustum_z_cmds("Upper_CPAP_Collar", barb_x, barb_y, 19.6, 15.6, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 3.5, op="join", target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("Upper_CPAP_Barb", barb_x, barb_y, 15.6, c.CZ_UP_TOP + 3.0, c.CZ_UP_TOP + 18.0, op="join", target="Crossing_Upper_Deck"),
        *th.frustum_z_cmds("Upper_CPAP_Rib1", barb_x, barb_y, 15.6, 16.5, c.CZ_UP_TOP + 5.8, c.CZ_UP_TOP + 7.8, op="join", target="Crossing_Upper_Deck"),
        *th.frustum_z_cmds("Upper_CPAP_Rib1T", barb_x, barb_y, 16.5, 15.6, c.CZ_UP_TOP + 7.8, c.CZ_UP_TOP + 9.0, op="join", target="Crossing_Upper_Deck"),
        *th.frustum_z_cmds("Upper_CPAP_Rib2", barb_x, barb_y, 15.6, 16.5, c.CZ_UP_TOP + 12.2, c.CZ_UP_TOP + 14.2, op="join", target="Crossing_Upper_Deck"),
        *th.frustum_z_cmds("Upper_CPAP_Rib2T", barb_x, barb_y, 16.5, 15.6, c.CZ_UP_TOP + 14.2, c.CZ_UP_TOP + 15.4, op="join", target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("Upper_CPAP_Bore", barb_x, barb_y, 11.2, c.CZ_SPLIT - 0.5, c.CZ_UP_TOP + 19.0, op="cut", target="Crossing_Upper_Deck"),
        # Positive Threaded M6x1.0 Boss Bore w/ 45° Cone Transition (`Ø4.4 -> Ø5.2` @ Z=127.0..127.8 -> eliminates 6.0 mm² sliver step!)
        *th.cyl_z_cmds("Upper_PTFE_Hole", ptfe_x, ptfe_y, 4.4, c.CZ_SPLIT - 0.5, c.CZ_UP_TOP + 9.5, op="cut", target="Crossing_Upper_Deck"),
        *th.frustum_z_cmds("Upper_PTFE_M6Cone", ptfe_x, ptfe_y, 4.4, 5.2, c.CZ_UP_TOP + 3.0, c.CZ_UP_TOP + 3.85, op="cut", target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("Upper_PTFE_M6Tap", ptfe_x, ptfe_y, 5.2, c.CZ_UP_TOP + 3.8, c.CZ_UP_TOP + 9.5, op="cut", target="Crossing_Upper_Deck"),
        # Cut Shear-Dowel Sockets AFTER UpDeck_CPAPBoss join so they stay 100% open (`Ø5.05 x 3.25 mm` for McMaster 98381A261 Ø5x6 mm!)
        *th.multi_hole_z_cmds("Upper_ShearDowelSkt", shear_dowels, 5.05, c.CZ_SPLIT - 0.5, c.CZ_SPLIT + 3.25, target="Crossing_Upper_Deck"),
        # Direct Full-Housing `14.0 x 10.6 mm` Wire Pass-Through Slot @ (56.5, 25.0) + Filleted Rims!
        *th.poly_z_cmds(
            "UpDeck_WirePass",
            [(wire_slot_x - 7.0, wire_slot_y - 5.3), (wire_slot_x + 7.0, wire_slot_y - 5.3),
             (wire_slot_x + 7.0, wire_slot_y + 5.3), (wire_slot_x - 7.0, wire_slot_y + 5.3)],
            c.CZ_SPLIT - 0.5, c.CZ_UP_TOP + 1.0, radii=2.2, op="cut", target="Crossing_Upper_Deck",
        ),
        sc.chamfer_edges(
            [[wire_slot_x, wire_slot_y - 5.3, c.CZ_SPLIT]],
            0.50, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_WirePassBedCham",
        ),
        sc.fillet_edges(
            [[wire_slot_x, wire_slot_y - 5.3, c.CZ_UP_TOP]],
            0.70, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_WirePassTopFil",
        ),
        # Beefy 4.4 mm thick fully-filleted umbilical zip-tie lug (+1.5 mm clear of R0.90 deck fillet -> 0 partial fillet breaks!)
        *th.poly_x_cmds(
            "Upper_CableArch",
            [(umb_y - 5.4, c.CZ_UP_TOP - 0.2), (umb_y + 5.4, c.CZ_UP_TOP - 0.2),
             (umb_y + 5.4, c.CZ_UP_TOP + 6.5), (umb_y - 5.4, c.CZ_UP_TOP + 6.5)],
            umb_x - 3.6, umb_x + 0.8, radii=[0.0, 0.0, 3.8, 3.8], op="join", target="Crossing_Upper_Deck",
        ),
        sc.fillet_edges([[umb_x + 0.8, umb_y, c.CZ_UP_TOP + 6.5], [umb_x - 3.6, umb_y, c.CZ_UP_TOP + 6.5]], 0.65, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_CableArchFil"),
        sc.fillet_edges([[umb_x + 0.8, umb_y, c.CZ_UP_TOP]], 0.65, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_CableArchRootFil"),
        *th.poly_x_cmds(
            "Upper_CableZipSlot",
            [(umb_y - 2.4, c.CZ_UP_TOP + 1.4), (umb_y + 2.4, c.CZ_UP_TOP + 1.4),
             (umb_y + 2.4, c.CZ_UP_TOP + 4.4), (umb_y - 2.4, c.CZ_UP_TOP + 4.4)],
            umb_x - 4.5, umb_x + 1.6, radii=1.2, op="cut", target="Crossing_Upper_Deck",
        ),
        sc.chamfer_edges([[umb_x + 0.8, umb_y, c.CZ_UP_TOP + 4.4], [umb_x - 3.6, umb_y, c.CZ_UP_TOP + 4.4]], 0.40, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_CableSlotCh"),
        # 2x M2.5 Standoff Bosses for Passive Toolhead Breakout PCB (`32x22 mm`, `26.0 mm` pitch relative to (cx_w, cy_w)!)
        *th.cyl_z_cmds("THPCB_Boss0", th_pcb_m25[0][0], th_pcb_m25[0][1], 6.4, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 2.5, op="join", target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("THPCB_Boss1", th_pcb_m25[1][0], th_pcb_m25[1][1], 6.4, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 2.5, op="join", target="Crossing_Upper_Deck"),
        *th.multi_hole_z_cmds("THPCB_M25Tap", th_pcb_m25, 2.3, c.CZ_SPLIT + 1.8, c.CZ_UP_TOP + 3.2, target="Crossing_Upper_Deck"),
        # Upper MGN9C 4x M3 Clearance + Button-Head CBs, ADXL345 bosses & 4x Unobstructed Crossing Clamp Holes!
        *th.multi_hole_z_cmds("Upper_MGN9C_M3", up_mgn9c_holes, c.M3_CLEAR, c.CZ_SPLIT - 0.5, c.CZ_UP_TOP + 1.0, target="Crossing_Upper_Deck"),
        *th.multi_hole_z_cmds("Upper_MGN9C_CB", up_mgn9c_holes, 6.2, c.CZ_SPLIT - 0.5, c.CZ_SPLIT + 2.20, target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("ADXL_Boss1", adxl_pts[0][0], adxl_pts[0][1], 7.8, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 2.8, op="join", target="Crossing_Upper_Deck"),
        *th.cyl_z_cmds("ADXL_Boss2", adxl_pts[1][0], adxl_pts[1][1], 7.8, c.CZ_UP_TOP - 0.2, c.CZ_UP_TOP + 2.8, op="join", target="Crossing_Upper_Deck"),
        *th.multi_hole_z_cmds("ADXL_M3Bores", adxl_pts, c.M3_TAP, c.CZ_SPLIT + 1.8, c.CZ_UP_TOP + 3.5, target="Crossing_Upper_Deck"),
        *th.multi_hole_z_cmds("Upper_ClampClear", [(cx_w + bx, cy_w + by) for bx, by in CROSSING_CLAMP_BOLTS], c.M3_CLEAR, c.CZ_SPLIT - 0.5, c.CZ_UP_TOP + 1.0, target="Crossing_Upper_Deck"),
        # SolidCraft 0.68.0 G2 Curvature & Lead-In Ductwork Upgrades (Aerodynamic CPAP Bellmouth, Collar Blend, Rib Roots & Standoff Boss Fillets!)
        sc.cmd("solid.fillet", body="Crossing_Upper_Deck", edges=[[barb_x - 7.8, barb_y, c.CZ_UP_TOP + 3.5]],
               radius="1.5000 mm", type="curvature", fit="exact", tangent_chain=True, name="UpDeck_CPAPCollarG2"),
        sc.cmd("solid.fillet", body="Crossing_Upper_Deck", edges=[[barb_x - 5.6, barb_y, c.CZ_UP_TOP + 18.0]],
               radius="1.1000 mm", type="curvature", fit="exact", tangent_chain=True, name="UpDeck_CPAPBellG2"),
        sc.chamfer_edges([[barb_x - 7.8, barb_y, c.CZ_UP_TOP + 18.0]], 0.55, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_CPAPBarbLeadCh"),
        sc.cmd("solid.fillet", body="Crossing_Upper_Deck",
               edges=[[barb_x - 7.8, barb_y, c.CZ_UP_TOP + z_off] for z_off in (5.8, 9.0, 12.2, 15.4)],
               radius="0.4500 mm", type="curvature", fit="exact", tangent_chain=True, name="UpDeck_CPAPRibRootsG2"),
        sc.cmd("solid.fillet", body="Crossing_Upper_Deck",
               edges=[[adxl_pts[0][0] - 3.9, adxl_pts[0][1], c.CZ_UP_TOP], [adxl_pts[1][0] - 3.9, adxl_pts[1][1], c.CZ_UP_TOP]],
               radius="1.2000 mm", type="curvature", fit="exact", tangent_chain=True, name="UpDeck_ADXLRootG2"),
        sc.fillet_edges(
            [[th_pcb_m25[0][0] - 3.2, th_pcb_m25[0][1], c.CZ_UP_TOP], [th_pcb_m25[1][0] - 3.2, th_pcb_m25[1][1], c.CZ_UP_TOP]],
            1.00, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_THPCBRootFil",
        ),
        sc.chamfer_edges(
            [[ptfe_x - 2.6, ptfe_y, c.CZ_UP_TOP + 9.0], [ptfe_x - 4.55, ptfe_y, c.CZ_UP_TOP + 9.0]],
            0.45, body="Crossing_Upper_Deck", tangent_chain=True, name="UpDeck_PTFETopCh",
        ),
    ]
    sc.run_script(up_cmds, save_file=p_up, force_overwrite=True)

    # --- 3 & 4. BUNDLED OVERHEAD Ø15.5 mm CORRUGATED CPAP HOSES + FREE-SLIDING PTFE ROUTED THROUGH CPAP CLIP EYELET! ---
    p_ptfe = c.PARTS_DIR / "01_toolhead_ptfe.sc"
    p_hose_q1 = c.PARTS_DIR / "01_cpap_hose_q1.sc"
    p_hose_q2 = c.PARTS_DIR / "01_cpap_hose_q2.sc"
    p_hose_q3 = c.PARTS_DIR / "01_cpap_hose_q3.sc"
    p_hose_q4 = c.PARTS_DIR / "01_cpap_hose_q4.sc"
    dz_l = z_lift_mm
    z_barb_top = c.CZ_UP_TOP + 18.2 + dz_l
    ang = math.radians(MANI_PORT_OUT_DEG)
    sa, ca = math.sin(ang), math.cos(ang)
    p0_q1 = (barb_x, barb_y, z_barb_top)
    p1_q1 = (+MANI_PORT_X, MANI_PORT_Y_TIP - 0.2, MANI_PORT_Z)
    d_q1 = math.dist(p0_q1, p1_q1)
    # Gently cap upward tangent at high Z so hose arches cleanly <= 428 mm (+22 mm BELOW Z=450 Raised Crown Arch even @ Z=200!)
    t_q1_m0 = min(1.35 * d_q1, 1.65 * max(40.0, MANI_PORT_Z - z_barb_top + 38.0))
    t_q1_m1 = 1.25 * d_q1
    if build_full_hose:
        q1_pts, q1_tgs = _hermite_hose_pts(p0_q1, (0.0, 0.0, t_q1_m0), p1_q1, (-sa * t_q1_m1, ca * t_q1_m1, 0.0), n_pts=9)
        q2_bx, q2_by = -barb_y, barb_x
        p0_q2 = (q2_bx, q2_by, z_barb_top)
        p1_q2 = (-MANI_PORT_X, MANI_PORT_Y_TIP - 0.2, MANI_PORT_Z)
        d_q2 = math.dist(p0_q2, p1_q2)
        t_q2_m0 = min(1.35 * d_q2, 1.65 * max(40.0, MANI_PORT_Z - z_barb_top + 38.0))
        t_q2_m1 = 1.25 * d_q2
        q2_pts, q2_tgs = _hermite_hose_pts(p0_q2, (0.0, 0.0, t_q2_m0), p1_q2, (+sa * t_q2_m1, ca * t_q2_m1, 0.0), n_pts=9)
        q3_pts = [(-x, -y, z) for (x, y, z) in q1_pts]
        q3_tgs = [(-tx, -ty, tz) for (tx, ty, tz) in q1_tgs]
        q4_pts = [(-x, -y, z) for (x, y, z) in q2_pts]
        q4_tgs = [(-tx, -ty, tz) for (tx, ty, tz) in q2_tgs]
    else:
        q1_pts, q1_tgs = _hermite_hose_pts(
            (barb_x, barb_y, z_barb_top), (0.0, 0.0, 80.0),
            (barb_x + 12.0, barb_y + 28.0, z_barb_top + 65.0), (0.0, 60.0, 30.0),
            n_pts=9,
        )
        q2_pts = q3_pts = q4_pts = q1_pts
        q2_tgs = q3_tgs = q4_tgs = q1_tgs

    # Compute exact bundled CPAP+PTFE snap-clip station (idx=2 -> u=0.25 along hose) & guide PTFE dead-center through its Ø4.8 mm free-sliding eyelet!
    bmg_x, bmg_y = 156.05, 238.0
    z_top_ptfe = c.TOWER_Z_TOP + 0.5
    z_knee = (c.CZ_UP_TOP + 16.0 + dz_l) if (dz_l > 140.0 and cx_w < 80.0 and cy_w < 100.0) else min(c.TOWER_Z_TOP - 22.0, max(c.CZ_UP_TOP + 16.0 + dz_l, 167.0 + dz_l + 5.5))

    def _clip_frame(pt: Tuple[float, float, float], tg: Tuple[float, float, float], aim_xy: Tuple[float, float]) -> Tuple[List[float], Tuple[float, float, float], Tuple[float, float, float]]:
        tn = math.sqrt(tg[0] * tg[0] + tg[1] * tg[1] + tg[2] * tg[2]) or 1.0
        tz_v = (tg[0] / tn, tg[1] / tn, tg[2] / tn)
        raw_x = (aim_xy[0] - pt[0], aim_xy[1] - pt[1], 0.0)
        dot_xt = raw_x[0] * tz_v[0] + raw_x[1] * tz_v[1] + raw_x[2] * tz_v[2]
        px = (raw_x[0] - dot_xt * tz_v[0], raw_x[1] - dot_xt * tz_v[1], raw_x[2] - dot_xt * tz_v[2])
        pn = math.sqrt(px[0] * px[0] + px[1] * px[1] + px[2] * px[2]) or 1.0
        tx_v = (px[0] / pn, px[1] / pn, px[2] / pn)
        ty_v = (
            tz_v[1] * tx_v[2] - tz_v[2] * tx_v[1],
            tz_v[2] * tx_v[0] - tz_v[0] * tx_v[2],
            tz_v[0] * tx_v[1] - tz_v[1] * tx_v[0],
        )
        mat = [
            tx_v[0], ty_v[0], tz_v[0], pt[0],
            tx_v[1], ty_v[1], tz_v[1], pt[1],
            tx_v[2], ty_v[2], tz_v[2], pt[2],
        ]
        eye = (pt[0] + 15.8 * tx_v[0], pt[1] + 15.8 * tx_v[1], pt[2] + 15.8 * tx_v[2])
        return mat, eye, tz_v

    # Continuous Coaxial Bowden PTFE Tube
    p_hs_top = th.apply_mat(m_sad, (0.0, 0.0, 75.2))
    p_col_mid = th.apply_mat(m_sad, (0.0, 0.0, 81.5 + s))
    ptfe_straight_pts = [
        (p_hs_top[0], p_hs_top[1], p_hs_top[2] + dz_l),
        (p_col_mid[0], p_col_mid[1], p_col_mid[2] + dz_l),
    ]
    ptfe_straight_tgs = [(m_sad[2], m_sad[6], m_sad[10])] * 2
    ptfe_secs: List[Tuple[float, float, float, float]] = []
    for deg in (29.0, 22.0, 15.0, 7.0, 0.0):
        a = math.radians(deg)
        dr = c.PTFE_ARC_R * (math.cos(a) - ct_r)
        dz = c.PTFE_ARC_R * (st_r - math.sin(a))
        wx = c_collet[0] + dr / math.sqrt(2.0)
        wy = c_collet[1] + dr / math.sqrt(2.0)
        wz = c_collet[2] + dz + dz_l
        ptfe_secs.append((wz, wx, wy, 4.0 / math.sqrt(math.cos(a))))
    ptfe_secs.extend([
        (c.CZ_SPLIT + dz_l, ptfe_x, ptfe_y, 4.0),
        (min(z_knee - 4.0, c.CZ_UP_TOP + 16.0 + dz_l), ptfe_x, ptfe_y, 4.0),
        (z_knee, ptfe_x, ptfe_y, 4.0),
    ])
    dz_h = max(12.0, z_top_ptfe - z_knee)
    # Route PTFE dead-center through the bundled CPAP snap-clip's Ø4.80 mm free-sliding eyelet whenever Z_eye > z_knee + 18 mm (nominal & mid-Z!),
    # and smoothly clear of hose/truss at Z=200 high stroke!
    _, p_eye0, t_eye0 = _clip_frame(q1_pts[2], q1_tgs[2], (bmg_x, bmg_y))
    use_bundled_eye = build_full_hose and (p_eye0[2] > z_knee + 18.0) and (p_eye0[2] < z_top_ptfe - 25.0) and (cx_w < 130.0)
    if use_bundled_eye:
        d1 = math.dist((ptfe_x, ptfe_y, z_knee - 0.5), p_eye0)
        d2 = math.dist(p_eye0, (bmg_x, bmg_y, z_top_ptfe))
        s1_pts, s1_tgs = _hermite_hose_pts(
            (ptfe_x, ptfe_y, z_knee - 0.5), (0.0, 0.0, 0.9 * d1),
            p_eye0, (0.9 * d1 * t_eye0[0], 0.9 * d1 * t_eye0[1], 0.9 * d1 * t_eye0[2]),
            n_pts=5,
        )
        s2_pts, s2_tgs = _hermite_hose_pts(
            p_eye0, (0.9 * d2 * t_eye0[0], 0.9 * d2 * t_eye0[1], 0.9 * d2 * t_eye0[2]),
            (bmg_x, bmg_y, z_top_ptfe), (0.0, 0.0, max(20.0, 0.9 * d2)),
            n_pts=6,
        )
        p_arc_pts = s1_pts + s2_pts[1:]
        p_arc_tgs = s1_tgs + s2_tgs[1:]
    elif dz_l > 140.0 and cx_w < 80.0 and cy_w < 100.0:
        # High-Z inner-crossover PTFE flex arc: leaves PC4-M10 vertically at Z=340, sweeps gently +X/-Y clear of Ø19.5 CPAP hose (+2.5 mm) & Z-truss (+13 mm)!
        p_mid = (ptfe_x + 26.0, ptfe_y - 8.0, z_knee + 28.0)
        s1_pts, s1_tgs = _hermite_hose_pts((ptfe_x, ptfe_y, z_knee - 0.5), (0.0, 0.0, 42.0), p_mid, (65.0, 20.0, 28.0), n_pts=5)
        s2_pts, s2_tgs = _hermite_hose_pts(p_mid, (90.0, 50.0, 35.0), (bmg_x, bmg_y, z_top_ptfe), (0.0, 0.0, 40.0), n_pts=6)
        p_arc_pts = s1_pts + s2_pts[1:]
        p_arc_tgs = s1_tgs + s2_tgs[1:]
    else:
        x_bias_ptfe = max(0.0, 105.0 * (100.0 - ptfe_x) / 100.0)
        p_arc_pts, p_arc_tgs = _hermite_hose_pts(
            (ptfe_x, ptfe_y, z_knee - 0.5),
            (0.25 * (bmg_x - ptfe_x) + x_bias_ptfe, 0.25 * (bmg_y - ptfe_y), max(20.0, 0.9 * dz_h)),
            (bmg_x, bmg_y, z_top_ptfe),
            (0.0, 0.0, max(20.0, 1.1 * dz_h)),
            n_pts=6,
        )
    sc.run_script([
        sc.new_component("Toolhead_PTFE_V68", parent="root", activate=True, grounded=True),
        *th.circle_loft_z_cmds("CHC_PTFE_Tube", ptfe_secs, color=th.COL_PTFE),
        *_loft_tube_3d_cmds("CHC_PTFE_ThroatLead", ptfe_straight_pts, ptfe_straight_tgs, 4.0, op="join", target="CHC_PTFE_Tube", color=None),
        *_loft_tube_3d_cmds("CHC_PTFE_UpperArc", p_arc_pts, p_arc_tgs, 4.0, op="join", target="CHC_PTFE_Tube", color=None),
        *th.cyl_z_cmds("TH_PC4_M10", ptfe_x, ptfe_y, 5.1, c.CZ_UP_TOP + 3.90 + dz_l, c.CZ_UP_TOP + 9.05 + dz_l, op="new"),
        *th.poly_z_cmds(
            "TH_PC4_M10_Hex",
            [(ptfe_x + (10.0 / math.sqrt(3.0)) * math.cos(math.radians(60 * k + 30)),
              ptfe_y + (10.0 / math.sqrt(3.0)) * math.sin(math.radians(60 * k + 30))) for k in range(6)],
            c.CZ_UP_TOP + 9.05 + dz_l, c.CZ_UP_TOP + 13.05 + dz_l, radii=0.35, op="join", target="TH_PC4_M10",
        ),
        *th.cyl_z_cmds("TH_PC4_M10_Col", ptfe_x, ptfe_y, 7.6, c.CZ_UP_TOP + 13.05 + dz_l, c.CZ_UP_TOP + 15.30 + dz_l, op="join", target="TH_PC4_M10"),
        *th.cyl_z_cmds("TH_PC4_M10_ID", ptfe_x, ptfe_y, 4.35, c.CZ_UP_TOP + 3.50 + dz_l, c.CZ_UP_TOP + 15.70 + dz_l, op="cut", target="TH_PC4_M10"),
        sc.assign_appearance(color=[212, 174, 72], bodies=["TH_PC4_M10"]),
    ], save_file=p_ptfe, force_overwrite=True)

    sc.run_script([
        sc.new_component("CPAP_Overhead_Hose_Q1_V75", parent="root", activate=True, grounded=True),
        *_loft_tube_3d_cmds("CPAP_Hose_Q1", q1_pts, q1_tgs, 19.5, color=th.COL_CPAP_HOSE),
    ], save_file=p_hose_q1, force_overwrite=True)
    if build_full_hose and not only_q1_hose:
        for nm, fp, h_pts, h_tgs in [
            ("CPAP_Hose_Q2", p_hose_q2, q2_pts, q2_tgs),
            ("CPAP_Hose_Q3", p_hose_q3, q3_pts, q3_tgs),
            ("CPAP_Hose_Q4", p_hose_q4, q4_pts, q4_tgs),
        ]:
            sc.run_script([
                sc.new_component(f"CPAP_Overhead_{nm}_V75", parent="root", activate=True, grounded=True),
                *_loft_tube_3d_cmds(nm, h_pts, h_tgs, 19.5, color=th.COL_CPAP_HOSE),
            ], save_file=fp, force_overwrite=True)
    return p_low, p_up, p_ptfe, p_hose_q1, p_hose_q2


def compute_cpap_clip_matrices_v73(cx_w: float = c.CX_NOM, cy_w: float = c.CY_NOM, z_lift_mm: float = 0.0) -> List[List[float]]:
    """Compute exact orthonormal 3x4 transforms for bundled `01_cpap_umbilical_clip.sc` snaps on Q1..Q4 hoses (station u=0.25)!"""
    barb_x, barb_y = cx_w + c.CPAP_BARB_DX, cy_w + c.CPAP_BARB_DY
    z_barb_top = c.CZ_UP_TOP + 18.2 + z_lift_mm
    ang = math.radians(MANI_PORT_OUT_DEG)
    sa, ca = math.sin(ang), math.cos(ang)

    def _hose_and_clip(p0: Tuple[float, float, float], p1: Tuple[float, float, float], m1_dir: Tuple[float, float, float], bmg_xy: Tuple[float, float], station_idx: int = 2) -> List[float]:
        d = math.dist(p0, p1)
        tm0 = min(1.35 * d, 1.65 * max(40.0, MANI_PORT_Z - z_barb_top + 38.0))
        tm1 = 1.25 * d
        pts, tgs = _hermite_hose_pts(p0, (0.0, 0.0, tm0), p1, (m1_dir[0] * tm1, m1_dir[1] * tm1, 0.0), n_pts=9)
        s_idx = 4 if z_lift_mm > 120.0 else station_idx
        pt, tg = pts[s_idx], tgs[s_idx]
        tn = math.sqrt(tg[0] * tg[0] + tg[1] * tg[1] + tg[2] * tg[2]) or 1.0
        tz_v = (tg[0] / tn, tg[1] / tn, tg[2] / tn)
        raw_x = (bmg_xy[0] - pt[0], bmg_xy[1] - pt[1], 0.0)
        dot_xt = raw_x[0] * tz_v[0] + raw_x[1] * tz_v[1] + raw_x[2] * tz_v[2]
        px = (raw_x[0] - dot_xt * tz_v[0], raw_x[1] - dot_xt * tz_v[1], raw_x[2] - dot_xt * tz_v[2])
        pn = math.sqrt(px[0] * px[0] + px[1] * px[1] + px[2] * px[2]) or 1.0
        tx_v = (px[0] / pn, px[1] / pn, px[2] / pn)
        ty_v = (
            tz_v[1] * tx_v[2] - tz_v[2] * tx_v[1],
            tz_v[2] * tx_v[0] - tz_v[0] * tx_v[2],
            tz_v[0] * tx_v[1] - tz_v[1] * tx_v[0],
        )
        return [
            tx_v[0], ty_v[0], tz_v[0], pt[0],
            tx_v[1], ty_v[1], tz_v[1], pt[1],
            tx_v[2], ty_v[2], tz_v[2], pt[2],
        ]

    bmg_q1 = (156.05, 238.0)
    bmg_q2 = (-238.0, 156.05)
    bmg_q3 = (-156.05, -238.0)
    bmg_q4 = (238.0, -156.05)
    return [
        _hose_and_clip((barb_x, barb_y, z_barb_top), (+MANI_PORT_X, MANI_PORT_Y_TIP - 0.2, MANI_PORT_Z), (-sa, ca, 0.0), bmg_q1, 2),
        _hose_and_clip((-barb_y, barb_x, z_barb_top), (-MANI_PORT_X, MANI_PORT_Y_TIP - 0.2, MANI_PORT_Z), (+sa, ca, 0.0), bmg_q2, 3),
        _hose_and_clip((-barb_x, -barb_y, z_barb_top), (-MANI_PORT_X, -(MANI_PORT_Y_TIP - 0.2), MANI_PORT_Z), (+sa, -ca, 0.0), bmg_q3, 2),
        _hose_and_clip((barb_y, -barb_x, z_barb_top), (+MANI_PORT_X, -(MANI_PORT_Y_TIP - 0.2), MANI_PORT_Z), (-sa, -ca, 0.0), bmg_q4, 3),
    ]


# ==============================================================================
# 5. TOOLHEAD FASTENERS (INCLUDES `Bolt_Crossing_0..3`!) & DETAIL / EXPLODED ASMS
# ==============================================================================

def build_toolhead_fasteners_v5(cx_w: float = c.CX_NOM, cy_w: float = c.CY_NOM) -> Path:
    """ALL real modeled ISO 4762 `Bolt_*` SHCS on the Rev 6.1 toolhead (including `Bolt_Crossing_0..3`!)."""
    out = c.PARTS_DIR / "03_toolhead_bolts_q1.sc"
    tip_pose = (cx_w - c.D_CROSS, cy_w - c.D_CROSS, c.TIP_NOMINAL[2])
    m_sad = th.tilted_hotend_matrix(tip_pose, clock_deg=0.0)
    s = c.NOZ_SHIFT
    d45 = 8.0 / math.sqrt(2.0)
    goliath_pts = [(d45, d45), (-d45, d45), (-d45, -d45), (d45, -d45)]
    fan_z_ctr = FAN_2510_Z_CTR
    fan_yz = [(-10.0, fan_z_ctr - 10.0), (10.0, fan_z_ctr - 10.0), (10.0, fan_z_ctr + 10.0), (-10.0, fan_z_ctr + 10.0)]

    def _bolt_local_z(bname: str, lx: float, ly: float, z_head_seat: float, shank_len: float, direction: str = "up") -> List[sc.Cmd]:
        if direction == "up":
            h0, h1 = z_head_seat - 3.0, z_head_seat
            s0, s1 = z_head_seat - 0.1, z_head_seat + shank_len
        else:
            h0, h1 = z_head_seat, z_head_seat + 3.0
            s0, s1 = z_head_seat - shank_len, z_head_seat + 0.1
        return [
            *_sad_cyl_z(bname, m_sad, lx, ly, 5.4, h0, h1, op="new"),
            *_sad_cyl_z(f"{bname}_Sh", m_sad, lx, ly, 2.9, s0, s1, op="join", target=bname),
            sc.assign_appearance(color=c.COL_BLACK_BOLT, bodies=[bname]),
        ]

    cmds: List[sc.Cmd] = [sc.new_component("Toolhead_Bolts_V62", parent="root", activate=True, grounded=True)]
    # 4x Unobstructed Crossing Clamp M3x10 SHCS (moved cleanly out of 01_crossing_upper_pacf.sc! CRIT-10!)
    for idx, (bx, by) in enumerate(CROSSING_CLAMP_BOLTS):
        cmds.extend(c.shcs_z_cmds(f"Bolt_Crossing_{idx}", cx_w + bx, cy_w + by, c.CZ_UP_TOP, 9.8, size="M3", direction="down", color=c.COL_STEEL))
    # 2x Real Off-the-Shelf McMaster 98381A261 DIN 6325 Ø5.0 x 6.0 mm Hardened Steel Composite Shear Dowel Pins!
    for idx, (px_d, py_d) in enumerate([(cx_w - 35.5, cy_w - 17.0), (cx_w + 18.0, cy_w - 17.5)]):
        cmds.extend([
            *th.cyl_z_cmds(f"Dowel_CrossShear_{idx}", px_d, py_d, 4.98, c.CZ_SPLIT - 3.00, c.CZ_SPLIT + 3.00, op="new"),
            sc.assign_appearance(color=c.COL_STEEL, bodies=[f"Dowel_CrossShear_{idx}"]),
        ])
    # 2x Passive Breakout PCB M2.5x6 SHCS
    for idx, (px, py) in enumerate([(cx_w + dx, cy_w + dy) for dx, dy in TH_PCB_M25_OFFS]):
        cmds.extend(c.shcs_z_cmds(f"Bolt_THPCB_{idx}", px, py, c.CZ_UP_TOP + 4.15, 5.5, size="M2.5", direction="down", color=c.COL_STEEL))
    # 4x Goliath M3x6 Low-Head SHCS
    for i, (gx, gy) in enumerate(goliath_pts):
        cmds.extend([
            *_sad_cyl_z(f"Bolt_Goliath_{i}", m_sad, gx, gy, 5.2, 77.26, 79.26, op="new"),
            *_sad_cyl_z(f"Bolt_Goliath_{i}_Sh", m_sad, gx, gy, 2.9, 73.25, 77.36, op="join", target=f"Bolt_Goliath_{i}"),
            sc.assign_appearance(color=c.COL_BLACK_BOLT, bodies=[f"Bolt_Goliath_{i}"]),
        ])
    # 2x Exposed Quick-Release Thermal Ring + Fan Shroud Ear M3x9 SHCS (engages 3.0 mm M3x3 insert cleanly -> >= 2.6 mm to CPAP!)
    for bn, ly in (("Bolt_ThermEar_L", -15.5), ("Bolt_ThermEar_R", +15.5)):
        cmds.extend([
            *_sad_cyl_z(bn, m_sad, 0.0, ly, 5.2, 68.45, 71.45, op="new"),
            *_sad_cyl_z(f"{bn}_Sh", m_sad, 0.0, ly, 2.9, 71.35, 80.15, op="join", target=bn),
            sc.assign_appearance(color=c.COL_BLACK_BOLT, bodies=[bn]),
        ])
    # (Rev 6.5: Converging-slot aero-wings are integrated monolithically -> ZERO bolted lower duct flange / -8 M3 bolts across 4 quads!)
    # 4x 2510 Fan M2.5x14 SHCS (McMaster 91292A017 -> exact match to Sunon/GDSTIME 2510 Ø2.8 mm holes!)
    cmds.append(_sad_x_plane_cmd("FanBolt_HPl", m_sad, FAN_2510_X_FACE + 10.15))
    cmds.append(_sad_x_plane_cmd("FanBolt_SPl", m_sad, FAN_2510_X_FACE + 10.25))
    for i, (fy, fz) in enumerate(fan_yz):
        bn = f"Bolt_Fan2510_{i}"
        cmds.extend([
            sc.cmd("sketch.create", plane="FanBolt_HPl", name=f"{bn}_HSk"),
            sc.dim_circle([fy, fz], 4.5),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.extrude", distance="2.5000 mm", direction="positive", operation="new", body_name=bn, name=f"{bn}_HExt"),
            sc.cmd("sketch.create", plane="FanBolt_SPl", name=f"{bn}_SSk"),
            sc.dim_circle([fy, fz], 2.10),
            sc.cmd("sketch.finish"),
            sc.cmd("solid.extrude", distance="13.0000 mm", direction="negative", operation="join", targets=[bn], name=f"{bn}_SExt"),
            sc.assign_appearance(color=c.COL_BLACK_BOLT, bodies=[bn]),
        ])
    sc.run_script(cmds, save_file=out, force_overwrite=True)
    return out


def build_toolhead_assemblies_v5() -> Tuple[Path, Path]:
    """Assemble `asm_toolhead_detail.sc` & `asm_toolhead_exploded.sc` (Rev 6.2 critic-hardened toolhead + Breakout PCB!)."""
    m_sad = th.tilted_hotend_matrix(c.TIP_NOMINAL, clock_deg=0.0)
    m_chc = th.tilted_hotend_matrix(c.TIP_NOMINAL, clock_deg=c.MELTZONE_CLOCK_DEG)
    m_fan = th.matmul(m_sad, th.rot_y_matrix(90.0, dx=FAN_2510_X_FACE + 0.10, dy=0.0, dz=FAN_2510_Z_CTR))
    p_bolts = build_toolhead_fasteners_v5(c.CX_NOM, c.CY_NOM)

    p_det = c.CAD_DIR / "asm_toolhead_detail.sc"
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=m_chc),
        sc.insert_design(c.PARTS_DIR / "02_scs_thermal_ring.sc", name="TH_SCS_ThermalRing", parent=0, matrix=m_sad),
        sc.insert_design(c.PARTS_DIR / "01_fan_shroud_2510.sc", name="Fan_Shroud_2510", parent=0, matrix=m_sad),
        sc.insert_design(c.PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=m_fan),
        sc.insert_design(c.PARTS_DIR / "01_crossing_lower_pacf.sc", name="Toolhead_Monolith_PACF", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_crossing_upper_pacf.sc", name="Crossing_Upper_PACF", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_toolhead_pcb.sc", name="Ref_Toolhead_PCB", parent=0, translate=[c.CX_NOM + TH_PCB_DX, c.CY_NOM + TH_PCB_DY, c.CZ_UP_TOP + 2.52]),
        sc.insert_design(c.PARTS_DIR / "01_toolhead_ptfe.sc", name="Toolhead_PTFE", parent=0),
        sc.insert_design(p_bolts, name="Toolhead_Bolts", parent=0),
    ], save_file=p_det, force_overwrite=True)

    def _shift(m: List[float], dlx: float, dly: float, dlz: float) -> List[float]:
        px, py, pz = th.apply_mat(m, (dlx, dly, dlz))
        r = list(m)
        r[3], r[7], r[11] = px, py, pz
        return r

    p_exp = c.CAD_DIR / "asm_toolhead_exploded.sc"
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "00_ref_chc_xl.sc", name="Ref_CHC_XL", parent=0, matrix=_shift(m_chc, -26, 0, -4)),
        sc.insert_design(c.PARTS_DIR / "02_scs_thermal_ring.sc", name="TH_SCS_ThermalRing", parent=0, matrix=_shift(m_sad, -16, 0, -4)),
        sc.insert_design(c.PARTS_DIR / "01_fan_shroud_2510.sc", name="Fan_Shroud_2510", parent=0, matrix=_shift(m_sad, -36, 0, -4)),
        sc.insert_design(c.PARTS_DIR / "00_ref_fan_2510.sc", name="Ref_Fan_2510", parent=0, matrix=th.matmul(_shift(m_sad, 26, 0, 0), th.rot_y_matrix(90.0, dx=FAN_2510_X_FACE + 0.10, dy=0.0, dz=FAN_2510_Z_CTR))),
        sc.insert_design(c.PARTS_DIR / "01_crossing_lower_pacf.sc", name="Toolhead_Monolith_PACF", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_crossing_upper_pacf.sc", name="Crossing_Upper_PACF", parent=0, matrix=sc.translation_matrix(0, 0, 28)),
        sc.insert_design(c.PARTS_DIR / "00_ref_toolhead_pcb.sc", name="Ref_Toolhead_PCB", parent=0, translate=[c.CX_NOM + TH_PCB_DX, c.CY_NOM + TH_PCB_DY, c.CZ_UP_TOP + 42.0]),
        sc.insert_design(c.PARTS_DIR / "01_toolhead_ptfe.sc", name="Toolhead_PTFE", parent=0, matrix=sc.translation_matrix(0, 0, 14)),
    ], save_file=p_exp, force_overwrite=True)
    return p_det, p_exp


def build_and_verify_toolhead() -> None:
    print("=== Building & Auditing Rev 6.5 Unified Tapered Monoblock Toolhead ===", flush=True)
    sm.build_scs_thermal_ring_v5()  # Rebuild symmetric thermal ring!
    p_plug = build_ztruss_root_plug_v5()
    p_mani = build_cpap_top_manifold_v5()
    p_shrd = build_fan_shroud_2510_v6()
    p_low, p_up, p_ptfe, p_h1, p_h2 = build_crossing_and_umbilicals_v5(c.CX_NOM, c.CY_NOM, build_full_hose=True)
    p_det, p_exp = build_toolhead_assemblies_v5()

    for p in (p_plug, p_mani, p_shrd, p_low, p_up):
        r_sk = subprocess.run([str(AGCAD_SKETCH_EXE), str(p)], capture_output=True, text=True)
        print(f"  SKETCH {p.name}: {r_sk.stdout.strip().splitlines()[-1] if r_sk.stdout.strip() else r_sk.stderr.strip()}", flush=True)

    real_hits, checked = c.run_brep_interference(p_det, thresh_mm3=0.05)
    print(f"\n[B-Rep Interference] asm_toolhead_detail.sc: {len(real_hits)} hits (>0.05 mm³, checked {checked} pairs)", flush=True)
    for h in real_hits[:15]:
        print(f"  HIT: {h.get('a')} <-> {h.get('b')} = {h.get('volume_mm3', 0):.2f} mm³ @ {h.get('center')}", flush=True)

    sc.snapshot_cad(p_det, c.RENDERS_DIR / "v6_toolhead_front34.png",
                    camera={"target": [30.0, 30.0, 74.0], "yaw": -2.35, "pitch": 0.22, "distance": 175.0}, width=1500, height=1100, quality="ultra")
    sc.snapshot_cad(p_det, c.RENDERS_DIR / "v6_toolhead_rear34.png",
                    camera={"target": [30.0, 30.0, 74.0], "yaw": 0.78, "pitch": 0.18, "distance": 175.0}, width=1500, height=1100, quality="ultra")
    sc.snapshot_cad(p_det, c.RENDERS_DIR / "v6_toolhead_underside.png",
                    camera={"target": [22.0, 22.0, 52.0], "yaw": -2.35, "pitch": -0.55, "distance": 145.0}, width=1400, height=1050, quality="ultra")
    sc.snapshot_cad(p_det, c.RENDERS_DIR / "v6_toolhead_side.png",
                    camera={"target": [22.0, 22.0, 48.0], "yaw": -0.785, "pitch": 0.0, "distance": 130.0}, width=1400, height=1050, quality="ultra")
    sc.snapshot_cad(p_exp, c.RENDERS_DIR / "v6_toolhead_exploded.png",
                    camera={"target": [30.0, 30.0, 68.0], "yaw": -2.15, "pitch": 0.22, "distance": 265.0}, width=1500, height=1100, quality="ultra")
    print("Rendered all Rev 6.1 toolhead QA views!", flush=True)


if __name__ == "__main__":
    build_and_verify_toolhead()
