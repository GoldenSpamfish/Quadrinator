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
import os
import shutil
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

PROJ_ROOT = Path(__file__).resolve().parent.parent


def _resolve_env_root() -> Path:
    env_var = os.environ.get("VERIMENT_ROOT")
    if env_var and Path(env_var).is_dir():
        return Path(env_var)
    for cand in (
        PROJ_ROOT.parent / "VeriMent",
        PROJ_ROOT.parent / "Environment",
        Path(r"C:\Engineering\VeriMent"),
        Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment"),
    ):
        if cand.is_dir():
            return cand
    return PROJ_ROOT.parent / "VeriMent"


def _ensure_solidcraft_exe() -> None:
    if os.environ.get("SOLIDCRAFT_EXE") or shutil.which("solidcraft-cli"):
        return
    for cand in (
        Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "SolidCraft" / "solidcraft-cli.exe",
        Path(r"C:\Program Files\SolidCraft\solidcraft-cli.exe"),
    ):
        if cand.is_file():
            os.environ["SOLIDCRAFT_EXE"] = str(cand)
            return


ENV_ROOT = _resolve_env_root()
_ensure_solidcraft_exe()
if str(ENV_ROOT) not in sys.path:
    sys.path.insert(0, str(ENV_ROOT))
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_sheetmetal as sm  # noqa: E402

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
MELTZONE_CLOCK_DEG = -135.0                 # Rev 6.8: 90° Goliath turn routes heater wires cleanly out front-left exhaust (ZERO 2510 fan choke, +0.89 mm extra bed clearance!)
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
TOWER_Z_BOT = 70.000                      # Base->Tower flush mating seat (+70 mm -> 184 mm Base + 315 mm H2D Tower!)
TOWER_Z_TOP = 385.000                     # 315.0 mm tall single-piece H2D print -> 300 mm MGN12 rails (75..375) -> TRUE 200+ mm Z!
BASE_Z_FLOOR = -114.000                   # 184 mm tall H2D base tub (-114..+70 -> fits BTT SKR 3 EZ 109.7x98 + full central fuse/busbar deck!)
BASE_Z_TOP = -108.000

# 45-deg NE Corner 3rd Z-Rail Geometry (0.100" = 2.540 mm SendCutSend compliance tab!)
CORNER_RAIL_BASE_XY = 242.000             # X + Y = 484.000
CORNER_CARR_FACE_XY = CORNER_RAIL_BASE_XY - 13.0 / math.sqrt(2.0)                 # 232.8076
CORNER_LG_CHAMFER_XY = CORNER_CARR_FACE_XY - (SCS_100_T + 0.10) / math.sqrt(2.0)  # 230.9408

# Close-Coupled Open-Trough XY Drive & Option A Dual Direct-Drive Z Steppers (ZERO Z-belts!)
MX_X, MX_Y = 194.0, 207.5                 # North X-drive stepper (+2 mm outward -> F695/belt >=1.0 mm clear of MGN9H_FACE=199! C-07!)
MY_X, MY_Y = 207.5, 194.0                 # East Y-drive stepper  (+2 mm outward -> F695/belt >=1.0 mm clear of MGN9H_FACE=199! C-07!)
IDLER_XY = 18.0                           # Sliding open-trough F695-2RS belt tensioner cartridge center (4.0 mm real take-up stroke! CRIT-01!)
BELT_R_PITCH = 6.35                       # 20T GT2 pitch radius (front = 200.12..201.50, return = 213.50..214.88!)
LS_XY = 44.0                              # Dual independent direct-drive T8x8 Z-leadscrews & NEMA-17 steppers!
LS_BACK = 221.0                           # Centered inside 23 mm L-gantry wall (209..232) & 100% inside base (<245)!
ME_XY = 242.0                             # Frame-mounted open-access Bowden extruder mount atop NE tower corner
BAY_X0, BAY_X1 = 68.0, 198.0              # 130x110 mm outward-facing bay for locked BTT SKR 3 EZ V1.0 (109.7x98x26 mm, 102x76 M3)!
BAY_Z0, BAY_Z1 = -104.0, 6.0

# Coaxial PTFE & Symmetric 45° Diagonal Overhead CPAP Barb (100% Q1/Q2/Q3/Q4 symmetric -> R_min >= 46.3 mm on ALL 4 quads!)
PTFE_ARC_R = th.PTFE_ARC_R                # 36.0 mm
PTFE_DX, PTFE_DY = th.PTFE_DX, th.PTFE_DY  # -14.65, -14.65
CPAP_BARB_DX, CPAP_BARB_DY = -26.0, -26.0

# Standard Fastener Diameters (explicitly split Plastic vs SendCutSend Aluminum tap pilots! M-05 / m-04!)
M3_CLEAR = 3.4
M3_CB = 6.0
M3_INSERT = 4.7
M3_TAP_PLASTIC = 2.80                # Direct-tapped M3x0.5 pilot in ASA/PET-CF/PAHT-CF (hand-tap first -> zero CF Z-layer cracking, 3.0-3.9xD!)
M3_TAP_ALUM = 2.60
M4_TAP_ALUM = 3.41
M3_TAP = M3_TAP_PLASTIC
M4_CLEAR = 4.4
M4_INSERT = 5.6
M5_CLEAR = 5.4
M5_INSERT = 6.9
M2_PILOT = 2.1
# Rev 7.6 Press-In Ø10x3 N52 Magnets (H2D ASA ~0.10-0.15 mm hole shrink -> 10.10 mm prints tight thumb-press w/ 0.05 mm CAD clear!)
# & DIN 6325 Ø6x14 Hardened Steel Shear Alignment Dowels for Magnetic Quick-Detach Roof Hat + Front PC Door!
MAG10_POCKET_DIA = 10.10
MAG10_DEPTH = 3.20
DOWEL6_PRESS_DIA = 6.06
DOWEL6_SLIP_DIA = 6.24
COL_MAGNET_NI = [212, 218, 226]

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
    button_head: bool = False,
) -> List[sc.Cmd]:
    """Model a real ISO 4762 Socket-Head Cap Screw (or ISO 7380 low-profile button-head) along Z."""
    # Use minor-thread core diameter for smooth B-Rep bolt shanks (M3=2.45 < 2.50 tap, M4=3.30 < 3.41 tap, M5=4.20 < 4.32 tap)
    # -> 0 false-positive thread-tooth B-Rep interference while keeping <0.15 mm radial proximity for agcad-retention!
    dims = {
        "M2": (3.8, 2.0, 1.70, 1.8),
        "M2.5": (4.5, 2.5, 2.10, 2.2),
        "M3": (5.5, 3.0, 2.45, 2.6),
        "M4": (7.0, 4.0, 3.30, 3.4),
        "M5": (8.5, 5.0, 4.20, 4.4),
    }
    hd_d, hd_h, sh_d, sock_d = dims[size]
    if button_head and size == "M3":
        hd_d, hd_h, sock_d = 5.6, 1.65, 2.1
    elif button_head and size == "M5":
        hd_d, hd_h, sock_d = 8.5, 2.50, 3.0
    c = color or COL_BLACK_BOLT
    sock_depth = min(1.5, hd_h * 0.65)
    if direction == "down":
        # Head sits ABOVE z_seat (+Z), shank goes DOWN (-Z)
        return [
            *th.cyl_z_cmds(name, x, y, hd_d, z_seat + 0.05, z_seat + hd_h, color=c),
            *th.cyl_z_cmds(f"{name}_Sh", x, y, sh_d, z_seat - shank_len, z_seat + 0.1, op="join", target=name),
            *th.cyl_z_cmds(f"{name}_Hex", x, y, sock_d, z_seat + hd_h - sock_depth, z_seat + hd_h + 0.3, op="cut", target=name),
        ]
    # Head sits BELOW z_seat (-Z), shank goes UP (+Z)
    return [
        *th.cyl_z_cmds(name, x, y, hd_d, z_seat - hd_h, z_seat - 0.05, color=c),
        *th.cyl_z_cmds(f"{name}_Sh", x, y, sh_d, z_seat - 0.1, z_seat + shank_len, op="join", target=name),
        *th.cyl_z_cmds(f"{name}_Hex", x, y, sock_d, z_seat - hd_h - 0.3, z_seat - hd_h + sock_depth, op="cut", target=name),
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
    skip_within: Optional[str] = None,
    budget_s: Optional[float] = None,
    bodies: Optional[Sequence[str]] = None,
    against: Optional[Union[Sequence[str], str]] = None,
    exclude_pairs: Optional[Sequence[Sequence[str]]] = None,
) -> Tuple[List[Dict], int]:
    """FAIL-CLOSED SolidCraft B-Rep interference query via upgraded `sc_client.check_interference`.

    NEVER uses `sc.eval_design(..., commands=...)`, which silently drops `command_results` and returns 0 hits!
    Raises RuntimeError if SolidCraft omits the `interferences` list or exceeds its boolean budget.
    Returns `(filtered_hits, pairs_checked)`.
    """
    res = sc.check_interference(
        sc_path,
        bodies=bodies,
        against=against,
        skip_within=skip_within,
        exclude_pairs=exclude_pairs,
        budget_s=budget_s,
        thresh_mm3=thresh_mm3,
        timeout=timeout,
    )
    checked = int(res.get("meta", {}).get("checked", 0))
    return list(res["interferences"]), checked
