"""Quadrinator Rev 5.0 — Shared Locked Master Constants, Fillet/Chamfer Sculpting Helpers & Material Palette.

Single source of truth imported by ALL Rev 5.0 CAD builders:
  - `build_v5_cots_refs.py`   (Manufacturer STEP & ultra-faithful COTS reference hardware)
  - `build_v5_sheetmetal.py`  (7x agcad-sheetmetal order-ready SendCutSend 5052 Al parts)
  - `build_v5_toolhead.py`    (CFD-optimized CPAP duct, dual-louver 2510 saddle, 2-pc crossing, PA-CF root plug, Y-manifold)
  - `build_v5_lgantry.py`     (45° Aerospace Warren-Truss PA-CF L-gantry + integrated screw-actuated GT2 belt tensioners)
  - `build_v5_frame.py`       (45° Aerospace Warren-Truss H2D ASA base + tower + interlocking seam keys + louvered bezel)
  - `build_v5_assembly.py`    (Full 4-quadrant production assembly + fasteners + belts + 3D wiring harnesses + stroke audit)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CAD_DIR = PROJ_ROOT / "cad"
PARTS_DIR = CAD_DIR / "parts"
RENDERS_DIR = CAD_DIR / "renders"
SCS_DIR = PROJ_ROOT / "manufacturing" / "sendcutsend"

# ==============================================================================
# 1. LOCKED REV 5.0 KINEMATIC & STRUCTURAL ENVELOPE
# ==============================================================================
TIP_NOMINAL = th.TIP_NOMINAL              # (2.0, 2.0, 20.25)
TILT_DEG = th.TILT_DEG                    # 30.0 deg
AZIMUTH_DEG = th.AZIMUTH_DEG              # 45.0 deg
MELTZONE_CLOCK_DEG = th.MELTZONE_CLOCK_DEG  # 45.0 deg
NOZ_SHIFT = th.NOZ_SHIFT                  # 6.0 mm (21 mm Volcano Cu -> 13.5 mm exposed reach!)
D_CROSS = th.D_CROSS                      # 49.0 mm
CX_NOM = TIP_NOMINAL[0] + D_CROSS         # 51.0 mm
CY_NOM = TIP_NOMINAL[1] + D_CROSS         # 51.0 mm

# SendCutSend 0.080" (2.032 mm) 5052-H32 Z-Truss + Root Bracket Locked Coordinates
SCS_080_T = sm.SCS_080_T                  # 2.032 mm
SCS_100_T = sm.SCS_100_T                  # 2.540 mm
SCS_125_T = sm.SCS_125_T                  # 3.175 mm
SCS_187_T = sm.SCS_187_T                  # 4.750 mm

Z_LOW_STIFF_BOT = sm.Z_LOW_STIFF_BOT      # 72.000 mm (32 mm OML web -> 2.02:1 SCS ratio & +330% I_z!)
Z_LOW_RAIL_BOT = sm.Z_LOW_RAIL_BOT        # 104.000 mm
CZ_LOW_BOT = th.CZ_LOW_BOT                # 114.000 mm
CZ_SPLIT = th.CZ_SPLIT                    # 119.000 mm
CZ_UP_TOP = th.CZ_UP_TOP                  # 124.000 mm
Z_UP_RAIL_TOP = sm.Z_UP_RAIL_TOP          # 134.000 mm
Z_UP_STIFF_TOP = sm.Z_UP_STIFF_TOP        # 166.000 mm

Z_LG_BOT = Z_LOW_STIFF_BOT                # 72.000 mm (94.0 mm tall aerospace Warren-truss PA-CF L-gantry!)
Z_LG_TOP = Z_UP_STIFF_TOP                 # 166.000 mm
Z_BELT_N_CTR = sm.Z_BELT_N_CTR            # 65.500 mm (Close-coupled open-trough North X-drive GT2 belt!)
Z_BELT_E_CTR = sm.Z_BELT_E_CTR            # 172.500 mm (Close-coupled open-trough East Y-drive GT2 belt!)

# Frame & Wall Planes (532 x 532 x 467 mm frame — +28-31% thicker XY walls, TRUE 200 mm Z build height! Fits Bambu H2D 325x320x325!)
CANT_TIP = sm.CANT_TIP                    # 4.000 mm
MGN9H_FACE = sm.MGN9H_FACE                # 199.000 mm
WALL_IN = 209.000                         # Inner vertical face of monolithic L-gantry (MGN9H stack = 10 mm)
WALL_OUT = 232.000                        # Outer vertical face of L-gantry (23 mm torsion wall — +28% thicker!)
ZPOST_IN = 245.000                        # Inner vertical face of shared N/E mid-wall Z-posts (MGN12H = 13 mm)
FRAME_OUT = 266.000                       # Outer frame half-width (21 mm frame wall — +31% thicker! 532x532 mm machine)
TOWER_Z_BOT = 70.000                      # Base->Tower flush mating seat (+70 mm -> 152 mm stiff Base + 315 mm H2D Tower!)
TOWER_Z_TOP = 385.000                     # 315.0 mm tall single-piece H2D print -> 300 mm MGN12 rails (75..375) -> TRUE 200+ mm Z!
BASE_Z_FLOOR = -82.000                    # 152 mm tall H2D base tub (-82..+70)
BASE_Z_TOP = -76.000

# 45-deg NE Corner 3rd Z-Rail Geometry (0.100" = 2.540 mm SendCutSend compliance tab!)
CORNER_RAIL_BASE_XY = 242.000             # X + Y = 484.000
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)                 # 232.8076
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - (SCS_100_T + 0.10) / math.sqrt(2.0)  # 230.9408

# Close-Coupled Open-Trough XY Drive & Option A Dual Direct-Drive Z Steppers (ZERO Z-belts!)
MX_X, MX_Y = 194.0, 205.5                 # North X-drive stepper (mounted UNDER North L-gantry -> Z_BELT_N = 65.5!)
MY_X, MY_Y = 205.5, 194.0                 # East Y-drive stepper  (mounted ATOP East L-gantry  -> Z_BELT_E = 172.5!)
IDLER_XY = 14.0                           # Sliding open-trough F695-2RS belt tensioner cartridge center (+-4 mm)
BELT_R_PITCH = 6.1                        # 20T GT2 pitch radius (front = 199.4, return = 211.6!)
LS_XY = 44.0                              # Dual independent direct-drive T8x8 Z-leadscrews & NEMA-17 steppers!
LS_BACK = 221.0                           # Centered inside 23 mm L-gantry wall (209..232) & 100% inside base (<245)!
MZ_XY = 202.0                             # Legacy unused constant (Option A uses Motor_Z_N @ (44,221) & Motor_Z_E @ (221,44))
ME_XY = 242.0                             # Frame-mounted open-access Bowden extruder mount atop NE tower corner
BAY_X0, BAY_X1 = 74.0, 192.0              # Expanded 118x66 mm side-access bay for 5-driver 48V MCU facing OUTWARD!
BAY_Z0, BAY_Z1 = -74.0, -8.0

# Coaxial PTFE & Overhead CPAP Barb (shifted -2 mm in X -> +1.4 mm clear of Lower_Y tapered Z-truss!)
PTFE_ARC_R = th.PTFE_ARC_R                # 36.0 mm
PTFE_DX, PTFE_DY = th.PTFE_DX, th.PTFE_DY  # -14.65, -14.65
CPAP_BARB_DX, CPAP_BARB_DY = -14.0, -40.5

# Standard Fastener Diameters (DFM-safe walls: clearance >= 1.5 mm, direct tap >= 2.2 mm, heat-set >= 1.8 mm!)
M3_CLEAR = 3.4
M3_CB = 6.0
M3_INSERT = 4.7
M3_TAP = 2.8
M4_CLEAR = 4.4
M4_INSERT = 5.6
M5_CLEAR = 5.4
M5_INSERT = 6.9
M2_PILOT = 2.1

# Material & Visual Palette (Minimal Neutral Dark Engineering + Signal Orange Accent)
COL_ASA_DARK = [42, 46, 52]
COL_ASA_MID = [66, 72, 82]
COL_PACF_LOWER = [48, 56, 66]
COL_PACF_UPPER = [84, 94, 108]
COL_ORANGE = [217, 90, 17]
COL_ALUM_SCS = [198, 204, 212]
COL_STEEL = [152, 160, 170]
COL_BLACK_BOLT = [46, 50, 56]
COL_BELT = [26, 26, 30]
COL_WIRE_LOOM = [34, 38, 44]
COL_WIRE_48V_RED = [198, 42, 38]
COL_WIRE_24V_YLW = [224, 174, 42]
COL_WIRE_USB = [54, 114, 184]


# ==============================================================================
# 2. SCULPTING & DFM-SAFE FILLETING HELPERS
# ==============================================================================

def auto_fillet_chamfer_cmds(
    body: str,
    *,
    interior_pts: Sequence[Sequence[float]] = (),
    interior_r: float = 2.0,
    exterior_chamfer_pts: Sequence[Sequence[float]] = (),
    exterior_chamfer_d: float = 0.6,
    exterior_fillet_pts: Sequence[Sequence[float]] = (),
    exterior_fillet_r: float = 1.0,
    prefix: str = "Finish",
) -> List[sc.Cmd]:
    """Apply VeriMent Interior-First rolling fillets followed by continuous tangent-chain exterior edge breaks!"""
    cmds: List[sc.Cmd] = []
    if interior_pts:
        cmds.append(
            sc.fillet_edges(
                [list(p) for p in interior_pts],
                interior_r,
                body=body,
                tangent_chain=True,
                corner="rolling",
                name=f"{prefix}_IntFillet",
            )
        )
    if exterior_fillet_pts:
        cmds.append(
            sc.fillet_edges(
                [list(p) for p in exterior_fillet_pts],
                exterior_fillet_r,
                body=body,
                tangent_chain=True,
                corner="rolling",
                name=f"{prefix}_ExtFillet",
            )
        )
    if exterior_chamfer_pts:
        cmds.append(
            sc.chamfer_edges(
                [list(p) for p in exterior_chamfer_pts],
                exterior_chamfer_d,
                body=body,
                tangent_chain=True,
                name=f"{prefix}_ExtChamfer",
            )
        )
    return cmds


def shcs_z_cmds(
    name: str,
    x: float, y: float,
    z_seat: float,
    shank_len: float,
    *,
    size: str = "M3",
    direction: str = "down",
    color: Optional[List[int]] = None,
) -> List[sc.Cmd]:
    """Model a real ISO 4762 Socket-Head Cap Screw (cylindrical head + recessed hex socket + shank) along Z."""
    dims = {
        "M3": (5.5, 3.0, 2.9, 2.6),
        "M4": (7.0, 4.0, 3.9, 3.4),
        "M5": (8.5, 5.0, 4.9, 4.4),
    }
    hd_d, hd_h, sh_d, sock_d = dims[size]
    c = color or COL_BLACK_BOLT
    if direction == "down":
        # Head sits ABOVE z_seat (+Z), shank goes DOWN (-Z)
        return [
            *th.cyl_z_cmds(name, x, y, hd_d, z_seat + 0.05, z_seat + hd_h, color=c),
            *th.cyl_z_cmds(f"{name}_Sh", x, y, sh_d, z_seat - shank_len, z_seat + 0.1, op="join", target=name),
            *th.cyl_z_cmds(f"{name}_Hex", x, y, sock_d, z_seat + hd_h - 1.5, z_seat + hd_h + 0.3, op="cut", target=name),
        ]
    # Head sits BELOW z_seat (-Z), shank goes UP (+Z)
    return [
        *th.cyl_z_cmds(name, x, y, hd_d, z_seat - hd_h, z_seat - 0.05, color=c),
        *th.cyl_z_cmds(f"{name}_Sh", x, y, sh_d, z_seat - 0.1, z_seat + shank_len, op="join", target=name),
        *th.cyl_z_cmds(f"{name}_Hex", x, y, sock_d, z_seat - hd_h - 0.3, z_seat - hd_h + 1.5, op="cut", target=name),
    ]


def warren_truss_bay_cmds(
    prefix: str,
    plane: str,
    u0: float, u1: float,
    v0: float, v1: float,
    depth: float,
    *,
    target_body: str,
    n_pairs: int = 3,
    strut_w: float = 4.5,
    corner_r: float = 2.5,
    floor_r: float = 1.0,
    rim_chamfer: float = 0.5,
    direction: str = "negative",
) -> List[sc.Cmd]:
    """Cut a full aerospace 45° Warren-truss row of alternating upward & downward rounded triangles!
    Creates true diagonal load-path struts with CNC-style rounded corners, floor fillets & rim chamfers
    matching Squid's verified aerospace truss craftsmanship!
    """
    cmds: List[sc.Cmd] = []
    span_u = u1 - u0
    h_v = v1 - v0
    # Alternating right-side-up and inverted isosceles triangles separated by diagonal strut_w!
    # Total horizontal pitch per (up + down) pair:
    pitch = span_u / float(n_pairs)
    diag_half_u = 0.5 * strut_w * math.hypot(0.5 * pitch, h_v) / max(h_v, 1.0)
    k_idx = 0
    for i in range(n_pairs):
        pu0 = u0 + i * pitch
        pu_mid = pu0 + 0.5 * pitch
        pu1 = pu0 + pitch
        # Triangle A (base along v0, apex near v1)
        a_pts = [
            (pu0 + diag_half_u, v0),
            (pu1 - diag_half_u, v0),
            (pu_mid, v1 - strut_w * 0.55),
        ]
        if (a_pts[1][0] - a_pts[0][0]) > 2.8 * corner_r and (a_pts[2][1] - a_pts[0][1]) > 2.6 * corner_r:
            cmds.extend(sc.truss_pocket_cmds(
                f"{prefix}_TriA{k_idx}", plane, a_pts, depth,
                target_body=target_body, corner_r=corner_r,
                floor_r=floor_r, rim_chamfer=rim_chamfer, direction=direction,
            ))
            k_idx += 1
        # Triangle B (base along v1, apex near v0 — fits cleanly between pair i and pair i+1!)
        if i < n_pairs - 1:
            b_pts = [
                (pu_mid + diag_half_u, v1),
                (pu_mid + pitch - diag_half_u, v1),
                (pu1, v0 + strut_w * 0.55),
            ]
            if (b_pts[1][0] - b_pts[0][0]) > 2.8 * corner_r and (b_pts[0][1] - b_pts[2][1]) > 2.6 * corner_r:
                cmds.extend(sc.truss_pocket_cmds(
                    f"{prefix}_TriB{k_idx}", plane, b_pts, depth,
                    target_body=target_body, corner_r=corner_r,
                    floor_r=floor_r, rim_chamfer=rim_chamfer, direction=direction,
                ))
                k_idx += 1
    return cmds


def run_brep_interference(
    sc_path: Path,
    *,
    thresh_mm3: float = 0.05,
    timeout: int = 300,
) -> Tuple[List[Dict], int]:
    """FAIL-CLOSED SolidCraft B-Rep interference query (`solidcraft-cli run --in <file> --results`).

    NEVER uses `sc.eval_design(..., commands=...)`, which silently drops `command_results` and returns 0 hits!
    Raises RuntimeError if SolidCraft omits the `interferences` list or exceeds its boolean budget.
    Returns `(filtered_hits, pairs_checked)`.
    """
    res = sc.run_script([sc.cmd("inspect.interference")], in_file=sc_path, results=True, timeout=timeout)
    if not isinstance(res, list) or len(res) < 1 or not isinstance(res[0], dict) or "interferences" not in res[0]:
        raise RuntimeError(f"FAIL-CLOSED B-Rep audit error on {sc_path}: unexpected results payload: {str(res)[:300]}")
    payload = res[0]
    if payload.get("budget_exceeded", False):
        raise RuntimeError(f"FAIL-CLOSED B-Rep audit error on {sc_path}: boolean budget_exceeded=True!")
    checked = int(payload.get("checked", 0))
    raw_hits = payload.get("interferences", [])
    real = [h for h in raw_hits if float(h.get("volume_mm3", h.get("volume", 0.0))) > thresh_mm3]
    return real, checked
