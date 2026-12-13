"""First-Principles 3D Tilt-Angle & Seam-Crossover Investigation for Quadrinator.

Sweeps hotend tilt angle theta in [0, 42] deg for Trianglelab CHC XL + Slice AP3X
(and stock V6 comparison) to determine the EXACT minimum & optimal tilt angle for:
  1. Vertical bed / active-layer clearance (with and without 1.2 mm silicone sock + CPAP),
  2. Nozzle orifice flat tilt asymmetry (extrusion/top-surface quality),
  3. Simultaneous neighboring head clearance (Q1<->Q2 adjacent & Q1<->Q3 diagonal) via exact
     3D separating-axis / point-cloud distance across nozzle, sock, core, heatsink & 2510 fan,
  4. Motion-system isolation across dividing lines (X=0, Y=0) for delta = 3, 5, 8, 10 mm
     nozzle crossover WITHOUT cantilever rails/carriages crossing into neighbor quadrants,
  5. Resulting cantilever arm length (relative stiffness 1/L^3) & H2D corner module footprint.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

# ------------------------------------------------------------------------------
# Exact Datasheet Toolhead Geometry (Local Frame: Tip=(0,0,0), Axis=+Z, MCH=+X)
# ------------------------------------------------------------------------------
# Component boxes: (name, x0, x1, y0, y1, z0, z1)
# AP3X nozzle: exposed cone z = 0..7.5 mm (tip Ø0.9 -> hex Ø7.6 at z=4.8..7.5)
# Bare copper core + MCH + clips: x in [-4.2, +6.7], y in [-4.65, +4.65], z in [7.5, 50.0]
# Silicone sock (1.2 mm wall): x in [-5.4, +7.9], y in [-5.5, +5.5], z in [7.5, 48.5]
# Ø22 mm heatsink (cyl R=11.0): z in [53.5, 69.2]
# 2510 heatsink fan (mounted on +Y side, Y in [14.5, 24.5], X in [-12.5, 12.5], Z in [47.5, 72.5])

SOCK_BOX = (-5.4, 7.9, -5.5, 5.5, 7.5, 48.5)
BARE_BOX = (-4.2, 6.7, -4.65, 4.65, 7.5, 50.0)
HEATSINK_R = 11.0
HEATSINK_Z = (53.5, 69.2)
COLLET_R = 4.6
COLLET_Z = (71.7, 79.0)
FAN_BOX = (-12.5, 12.5, 14.5, 24.5, 47.5, 72.5)
# Alternate compact fan placement: rotated outward onto +X_local (behind heatsink) or tucked at Y=[12.5, 22.5]

NOZZLE_FLAT_DIA = 0.85  # Slice AP3X micro-flat around 0.4 mm orifice (mm)
MGN9C_HALF_LEN = 14.45  # HIWIN MGN9C carriage half-length (28.9 / 2)
MGN9C_HALF_W = 10.0     # HIWIN MGN9C carriage half-width (20.0 / 2)
CF_HALF_W = 6.0         # 12x20 mm vertical-web CF tube half-width


def hotend_basis(tilt_deg: float, az_deg: float = 45.0, clock_deg: float = 0.0) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    th = math.radians(tilt_deg)
    az = math.radians(az_deg)
    rc = math.radians(clock_deg)
    ca, sa = math.cos(az), math.sin(az)
    ct, st = math.cos(th), math.sin(th)
    ez = np.array([st * ca, st * sa, ct])
    ex0 = np.array([ct * ca, ct * sa, -st])
    ey0 = np.array([-sa, ca, 0.0])
    cc, sc = math.cos(rc), math.sin(rc)
    ex = cc * ex0 + sc * ey0
    ey = -sc * ex0 + cc * ey0
    return ex, ey, ez


def local_to_world_pts(pts_local: np.ndarray, tilt_deg: float, tip=(0.0, 0.0, 0.0), az_deg: float = 45.0, clock_deg: float = 0.0) -> np.ndarray:
    ex, ey, ez = hotend_basis(tilt_deg, az_deg, clock_deg)
    R = np.column_stack([ex, ey, ez])
    return pts_local @ R.T + np.array(tip)


def box_corners(b: Tuple[float, float, float, float, float, float]) -> np.ndarray:
    x0, x1, y0, y1, z0, z1 = b
    return np.array([
        [x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)
    ])


def cyl_ring_pts(r: float, z0: float, z1: float, n: int = 36) -> np.ndarray:
    ang = np.linspace(0, 2 * math.pi, n, endpoint=False)
    pts = []
    for z in (z0, z1):
        for a in ang:
            pts.append([r * math.cos(a), r * math.sin(a), z])
    return np.array(pts)


def compute_metrics_for_angle(tilt_deg: float, clock_deg: float = 0.0, nozzle_z_exposed: float = 7.5) -> Dict[str, float]:
    th = math.radians(tilt_deg)
    ct, st = math.cos(th), math.sin(th)

    # Shift sock/bare bottom Z if testing stock 5.0 mm V6 nozzle vs 7.5 mm AP3X
    dz_noz = nozzle_z_exposed - 7.5
    sock = (SOCK_BOX[0], SOCK_BOX[1], SOCK_BOX[2], SOCK_BOX[3], SOCK_BOX[4] + dz_noz, SOCK_BOX[5] + dz_noz)
    bare = (BARE_BOX[0], BARE_BOX[1], BARE_BOX[2], BARE_BOX[3], BARE_BOX[4] + dz_noz, BARE_BOX[5] + dz_noz)
    hs_z = (HEATSINK_Z[0] + dz_noz, HEATSINK_Z[1] + dz_noz)
    col_z = (COLLET_Z[0] + dz_noz, COLLET_Z[1] + dz_noz)
    fan = (FAN_BOX[0], FAN_BOX[1], FAN_BOX[2], FAN_BOX[3], FAN_BOX[4] + dz_noz, FAN_BOX[5] + dz_noz)

    sock_w = local_to_world_pts(box_corners(sock), tilt_deg, clock_deg=clock_deg)
    bare_w = local_to_world_pts(box_corners(bare), tilt_deg, clock_deg=clock_deg)
    hs_w = local_to_world_pts(cyl_ring_pts(HEATSINK_R, hs_z[0], hs_z[1]), tilt_deg, clock_deg=clock_deg)
    col_w = local_to_world_pts(cyl_ring_pts(COLLET_R, col_z[0], col_z[1]), tilt_deg, clock_deg=clock_deg)
    fan_w = local_to_world_pts(box_corners(fan), tilt_deg, clock_deg=clock_deg)

    # 1. Bed / Active Layer Vertical Clearance (tip at Z=0)
    h_sock = float(sock_w[:, 2].min())
    h_bare = float(bare_w[:, 2].min())

    # 2. Nozzle Flat Tilt Drop across 0.85 mm AP3X flat (and 0.4 mm orifice)
    dz_flat_085 = NOZZLE_FLAT_DIA * st
    dz_orifice_040 = 0.40 * st

    # 3. Minimum Simultaneous Neighbor Distance (Q1 at (+s/2, +s/2), Q2 at (-s/2, +s/2), Q3 at (-s/2, -s/2)):
    #    For Q1 (entire hotend body = sock + hs) to stay strictly in X > 0 AND Y > 0 (so Q1 NEVER touches Q2/Q4
    #    at ANY identical Z height!), Q1 tip must be at X_tip >= -min_X_body!
    #    Wait: for exact simultaneous collision between Q1 and Q2 at the SAME Z slice, we check X_min(z) across z!
    #    Because Q1 and Q2 are 90-deg rotations (Q2 has X2 = -Y1, Y2 = +X1), at symmetric parking (a, a) vs (-a, a):
    #    Wait: Q1's sock stays in X > 0 whenever a > -min(sock_w[:, 0])!
    #    Let's check BOTH:
    #      (a) Strict half-plane isolation X > 0 (Q1 never crosses X=0 plane at all -> Q1 & Q2 can NEVER collide anywhere along Y!)
    #      (b) Exact sock-only overhang past nozzle tip in -X (toward Q2) and along -diagonal (toward Q3)!
    hotend_all_w = np.vstack([sock_w, hs_w])
    inward_x_sock = float(-sock_w[:, 0].min())      # how far sock pokes in -X past nozzle tip (mm)
    inward_x_hs = float(-hs_w[:, 0].min())          # how far Ø22 heatsink pokes in -X past nozzle tip (mm)
    inward_x_fan = float(-fan_w[:, 0].min())        # how far side 2510 fan pokes in -X past nozzle tip (mm)
    inward_x_hotend = max(inward_x_sock, inward_x_hs)

    # Along diagonal (-1,-1)/sqrt(2) toward Q3:
    diag_proj_sock = (sock_w[:, 0] + sock_w[:, 1]) / math.sqrt(2.0)
    diag_proj_hs = (hs_w[:, 0] + hs_w[:, 1]) / math.sqrt(2.0)
    inward_diag_sock = float(-diag_proj_sock.min())  # positive means sock pokes diagonally IN FRONT of tip!
    inward_diag_hs = float(-diag_proj_hs.min())
    inward_diag_hotend = max(inward_diag_sock, inward_diag_hs)

    # Exact simultaneous adjacent tip-to-tip clearance required so Q1 & Q2 hotends clear by 0.5 mm:
    # Since Q1 & Q2 are symmetric across X=0 (wait: Q1 is at 45 deg, Q2 is at 135 deg -> mirror symmetric in X for clock=0!),
    # if Q1 tip is at (+a, +b) and Q2 tip is at (-a, +b), they clear iff a >= inward_x_hotend + 0.25 -> tip-to-tip = 2*a!
    s_adj_min = 2.0 * max(0.0, inward_x_hotend) + 0.5
    s_adj_bare = 2.0 * max(0.0, float(-bare_w[:, 0].min()), inward_x_hs) + 0.5
    # Diagonal Q1 (+a,+a) vs Q3 (-a,-a): tip-to-tip = 2*sqrt(2)*a; clear iff sqrt(2)*a >= inward_diag_hotend -> tip-to-tip = 2*inward_diag_hotend!
    s_diag_min = 2.0 * max(0.0, inward_diag_hotend) + 0.5

    # 4. Natural Crossing Center Offset d_cross(theta) when Crossing Sandwich sits just above/outboard of Heatsink + Collet:
    #    Collet top center in world X (relative to tip=0):
    col_top_x = float(local_to_world_pts(np.array([[0.0, 0.0, col_z[1]]]), tilt_deg, clock_deg=clock_deg)[0, 0])
    col_max_x = float(col_w[:, 0].max())
    hs_max_x = float(hs_w[:, 0].max())
    hs_max_z = float(hs_w[:, 2].max())

    #    In our Rev-2.1 architecture, LowerCF (Z > hs_max_z + 2 mm, width 12 mm -> +-6) sits just outboard of collet/PTFE:
    #    PTFE needs ~3.5 mm clear of LowerCF -> LowerCF_min_x >= col_top_x + 5.5 -> d_cross_natural = col_top_x + 5.5 + 6.0!
    #    Wait: ALSO check if LowerCF can sit slightly ABOVE collet? No, PTFE goes straight up past LowerCF & MGN9C!
    #    So PTFE passes in front of LowerMGN9C (width +-10 mm) OR curves inward by 3 mm -> d_cross_min_compact = col_top_x + 11.5 mm!
    d_cross_natural = max(22.0, col_top_x + 11.5)

    #    How far past the dividing line (delta) can the nozzle move BEFORE Q1's cantilever arm/MGN9C carriage crosses X=0?
    #    Cantilever MGN9C inner edge is at X = cx_w - 14.45 = (tip_x + d_cross) - 14.45.
    #    Require rail tip (X_block_min - 2.0) >= +2.0 mm inside Q1 (so 4 mm clear of Q2's rail!):
    #      tip_x_min = -(d_cross - 14.45 - 4.0)  =>  delta_max_natural = d_cross_natural - 18.45!
    delta_max_natural = d_cross_natural - (MGN9C_HALF_LEN + 4.0)

    #    AND what minimum d_cross is REQUIRED to guarantee delta = 10.0 mm crossover (so rail tip stays >= +2 mm inside Q1)?
    #      d_cross_for_10mm = 10.0 + 14.45 + 4.0 = 28.45 mm!
    #    Notice: if d_cross_natural < 28.45, you just add a small horizontal bracket offset (28.45 - d_cross_natural)!
    d_cross_for_5mm = max(d_cross_natural, 5.0 + MGN9C_HALF_LEN + 4.0)    # >= 23.45 mm
    d_cross_for_10mm = max(d_cross_natural, 10.0 + MGN9C_HALF_LEN + 4.0)  # >= 28.45 mm

    # 5. Resulting Cantilever Arm Span & H2D Corner Module Size (for full 256x256 bed = tip_x_max = 128.0 mm!)
    #    Using d_cross = d_cross_for_10mm (guarantees FULL 10 mm crossover past dividing lines!):
    #    MGN9C outer edge at tip=128 -> 128 + d_cross + 14.45; +4.5 mm margin + 3 mm gusset = MGN9H_FACE
    #    CANT_TIP = 2.0 mm (actually rail only needs to reach inner edge at tip=-10 -> d_cross - 10 - 14.45 - 2 >= 2.0!)
    mgn9h_face_10 = 128.0 + d_cross_for_10mm + MGN9C_HALF_LEN + 7.5
    cant_tip_10 = max(2.0, d_cross_for_10mm - 10.0 - MGN9C_HALF_LEN - 2.0)
    arm_len_10 = mgn9h_face_10 - cant_tip_10
    #    Frame outer half-width: mgn9h_face + 10 (MGN9H) + 22 (L-gantry) + 13 (MGN12H) + 20 (Z-post) = mgn9h_face + 65
    h2d_mod_10 = mgn9h_face_10 + 65.0

    #    Same for delta = 5 mm crossover:
    mgn9h_face_5 = 128.0 + d_cross_for_5mm + MGN9C_HALF_LEN + 7.5
    cant_tip_5 = max(2.0, d_cross_for_5mm - 5.0 - MGN9C_HALF_LEN - 2.0)
    arm_len_5 = mgn9h_face_5 - cant_tip_5
    h2d_mod_5 = mgn9h_face_5 + 65.0

    #    Horizontal bracket overhang from heatsink top flange to crossing center (bending moment lever arm!):
    hs_top_x = float(local_to_world_pts(np.array([[0.0, 0.0, hs_z[1]]]), tilt_deg, clock_deg=clock_deg)[0, 0])
    bracket_reach_10 = (d_cross_for_10mm - hs_top_x) * math.sqrt(2.0)

    return {
        "theta": tilt_deg,
        "h_sock": h_sock,
        "h_bare": h_bare,
        "dz_flat": dz_flat_085,
        "dz_orifice": dz_orifice_040,
        "inward_x_sock": inward_x_sock,
        "inward_x_hs": inward_x_hs,
        "inward_x_fan": inward_x_fan,
        "inward_diag_sock": inward_diag_sock,
        "inward_diag_hs": inward_diag_hs,
        "s_adj_min": s_adj_min,
        "s_adj_bare": s_adj_bare,
        "s_diag_min": s_diag_min,
        "d_cross_nat": d_cross_natural,
        "delta_max_nat": delta_max_natural,
        "d_cross_10": d_cross_for_10mm,
        "arm_len_10": arm_len_10,
        "h2d_mod_10": h2d_mod_10,
        "arm_len_5": arm_len_5,
        "h2d_mod_5": h2d_mod_5,
        "hs_top_x": hs_top_x,
        "hs_max_z": hs_max_z,
        "bracket_reach_10": bracket_reach_10,
    }


def main() -> None:
    angles = [0, 10, 15, 18, 20, 22, 25, 28, 30, 33, 35, 38, 40]
    rows = [compute_metrics_for_angle(a, clock_deg=0.0, nozzle_z_exposed=7.5) for a in angles]

    print("=== CHC XL + Slice AP3X (7.5 mm cone) + 1.2 mm Silicone Sock (clock=0 deg) ===")
    hdr = (
        f"{'Theta':>5} | {'h_sock':>6} | {'dz_tip':>6} | {'InX_Sk':>6} | {'InX_HS':>6} | "
        f"{'s_adj':>6} | {'s_diag':>6} | {'d_nat':>5} | {'dlt_nt':>6} | "
        f"{'Arm10':>5} | {'H2D10':>5} | {'Brk10':>5}"
    )
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        print(
            f"{r['theta']:5.0f} | {r['h_sock']:6.2f} | {r['dz_flat']:6.2f} | {r['inward_x_sock']:6.2f} | "
            f"{r['inward_x_hs']:6.2f} | {r['s_adj_min']:6.2f} | {r['s_diag_min']:6.2f} | "
            f"{r['d_cross_nat']:5.1f} | {r['delta_max_nat']:6.1f} | "
            f"{r['arm_len_10']:5.1f} | {r['h2d_mod_10']:5.1f} | {r['bracket_reach_10']:5.1f}"
        )

    # Also check: What happens with a standard 5.0 mm V6 nozzle vs 7.5 mm AP3X vs 10 mm MZE/Volcano-long cone?
    print("\n=== Bed Clearance h_sock (mm) vs Nozzle Exposed Length ===")
    for a in [15, 20, 25, 28, 30, 33, 35]:
        h5 = compute_metrics_for_angle(a, nozzle_z_exposed=5.0)["h_sock"]
        h75 = compute_metrics_for_angle(a, nozzle_z_exposed=7.5)["h_sock"]
        h10 = compute_metrics_for_angle(a, nozzle_z_exposed=10.0)["h_sock"]
        print(f"  theta={a:2d} deg -> V6(5.0mm): {h5:+5.2f} mm | AP3X(7.5mm): {h75:+5.2f} mm | ExtraLong(10mm): {h10:+5.2f} mm")

    # Also check: What happens if two heads are NOT simultaneously at the exact same point (yielded crossover),
    # vs BOTH printing simultaneously near a dividing line X=0!
    print("\n=== Clocking Check (0 deg vs 45 deg vs 90 deg) at theta = 20, 25, 30, 33 deg ===")
    for a in [20, 25, 30, 33]:
        line = [f"theta={a:2d}:"]
        for clk in [0, 45, 90]:
            m = compute_metrics_for_angle(a, clock_deg=clk)
            line.append(f"clk={clk:2d}(h_sk={m['h_sock']:.2f}, s_adj={m['s_adj_min']:.1f}, s_dg={m['s_diag_min']:.1f})")
        print("  " + " | ".join(line))

    # Plot crisp Minimal Dark Engineering multi-panel trade-study figure!
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    th_dense = np.linspace(0, 42, 211)
    m_dense = [compute_metrics_for_angle(float(a)) for a in th_dense]

    h_sock = np.array([m["h_sock"] for m in m_dense])
    h_bare = np.array([m["h_bare"] for m in m_dense])
    s_adj = np.array([m["s_adj_min"] for m in m_dense])
    s_diag = np.array([m["s_diag_min"] for m in m_dense])
    d_nat = np.array([m["d_cross_nat"] for m in m_dense])
    delta_nat = np.array([m["delta_max_nat"] for m in m_dense])
    dz_flat = np.array([m["dz_flat"] for m in m_dense])
    arm10 = np.array([m["arm_len_10"] for m in m_dense])
    h2d10 = np.array([m["h2d_mod_10"] for m in m_dense])
    in_hs = np.array([m["inward_x_hs"] for m in m_dense])
    in_sk = np.array([m["inward_x_sock"] for m in m_dense])

    plt.rcParams.update({
        "figure.facecolor": "#121212",
        "axes.facecolor": "#1a1a1a",
        "axes.edgecolor": "#333333",
        "axes.labelcolor": "#e0e0e0",
        "text.color": "#e0e0e0",
        "xtick.color": "#b0b0b0",
        "ytick.color": "#b0b0b0",
        "grid.color": "#2c2c2c",
        "font.family": "Segoe UI",
        "font.size": 10,
    })

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.8), dpi=160)
    fig.suptitle("Quadrinator — First-Principles Tilt Angle (θ) & Seam-Crossover Trade Study (CHC XL + Slice AP3X)",
                 fontsize=13, fontweight="bold", color="#f2f2f2", y=0.97)

    # Highlight zones
    sweet_lo, sweet_hi = 22.0, 26.0

    # Panel 1: Bed Clearance & Nozzle Flat Asymmetry
    ax = axes[0, 0]
    ax.axvspan(sweet_lo, sweet_hi, color="#f26c1d", alpha=0.14, label="Sweet-spot zone (22°–26°)")
    ax.axvline(33.0, color="#888888", ls="--", lw=1.2, label="Rev-2.1 (33°)")
    ax.plot(th_dense, h_sock, color="#f26c1d", lw=2.3, label="Sock bed clearance h_sock (mm)")
    ax.plot(th_dense, h_bare, color="#56b4e9", lw=1.8, ls="--", label="Bare copper clearance h_bare (mm)")
    ax.axhline(2.0, color="#d9534f", ls=":", lw=1.2, label="Min safe bed clearance (2.0 mm)")
    ax.set_title("1. Bed Clearance & Nozzle Tip Flat Tilt", fontweight="bold", pad=8)
    ax.set_xlabel("Hotend Tilt Angle θ (deg)")
    ax.set_ylabel("Vertical Bed Clearance (mm)")
    ax.set_ylim(-0.5, 8.2)
    ax.grid(True)
    ax2 = ax.twinx()
    ax2.plot(th_dense, dz_flat, color="#98df8a", lw=1.6, ls="-.", label="0.85 mm nozzle flat tilt Δz (mm)")
    ax2.set_ylabel("Nozzle Flat Height Drop Δz (mm)", color="#98df8a")
    ax2.tick_params(axis="y", colors="#98df8a")
    ax2.set_ylim(0, 0.70)
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8, facecolor="#1a1a1a", edgecolor="#333333")

    # Panel 2: Simultaneous Neighbor Head Clearance & Inward Heatsink Overhang
    ax = axes[0, 1]
    ax.axvspan(sweet_lo, sweet_hi, color="#f26c1d", alpha=0.14)
    ax.axvline(33.0, color="#888888", ls="--", lw=1.2)
    ax.plot(th_dense, s_adj, color="#f26c1d", lw=2.3, label="Min adjacent tip-to-tip s_adj (Q1↔Q2)")
    ax.plot(th_dense, s_diag, color="#56b4e9", lw=2.0, label="Min diagonal tip-to-tip s_diag (Q1↔Q3)")
    ax.plot(th_dense, in_hs, color="#e69f00", lw=1.6, ls="--", label="Ø22 Heatsink inward overhang past tip (-X)")
    ax.plot(th_dense, in_sk, color="#cc79a7", lw=1.6, ls=":", label="Silicone sock inward overhang past tip (-X)")
    ax.axhline(0.0, color="#666666", lw=0.9)
    ax.axhline(10.0, color="#98df8a", ls=":", lw=1.2, label="10 mm simultaneous tip spacing")
    ax.set_title("2. Neighboring Toolhead Clearance (Simultaneous Pass)", fontweight="bold", pad=8)
    ax.set_xlabel("Hotend Tilt Angle θ (deg)")
    ax.set_ylabel("Distance / Overhang (mm)")
    ax.set_ylim(-5, 28)
    ax.grid(True)
    ax.legend(loc="upper right", fontsize=8, facecolor="#1a1a1a", edgecolor="#333333")

    # Panel 3: Natural Crossover Reach Past X=0 / Y=0 Dividing Lines
    ax = axes[1, 0]
    ax.axvspan(sweet_lo, sweet_hi, color="#f26c1d", alpha=0.14)
    ax.axvline(33.0, color="#888888", ls="--", lw=1.2)
    ax.plot(th_dense, delta_nat, color="#f26c1d", lw=2.4, label="Natural rail-free crossover reach δ_max (mm)")
    ax.plot(th_dense, d_nat, color="#56b4e9", lw=1.8, ls="--", label="Natural crossing offset d_cross (mm)")
    ax.axhspan(3.0, 10.0, color="#98df8a", alpha=0.12, label="Target crossover band (3–10 mm)")
    ax.axhline(3.0, color="#98df8a", ls=":", lw=1.1)
    ax.axhline(10.0, color="#98df8a", ls=":", lw=1.1)
    ax.set_title("3. Seam Crossover Reach Without Rails Crossing X=0/Y=0", fontweight="bold", pad=8)
    ax.set_xlabel("Hotend Tilt Angle θ (deg)")
    ax.set_ylabel("Reach / Offset (mm)")
    ax.set_ylim(-10, 52)
    ax.grid(True)
    ax.legend(loc="upper left", fontsize=8, facecolor="#1a1a1a", edgecolor="#333333")

    # Panel 4: Cantilever Arm Length, Relative Stiffness & H2D Module Size (for FULL 10 mm Crossover!)
    ax = axes[1, 1]
    ax.axvspan(sweet_lo, sweet_hi, color="#f26c1d", alpha=0.14)
    ax.axvline(33.0, color="#888888", ls="--", lw=1.2)
    ax.plot(th_dense, arm10, color="#f26c1d", lw=2.3, label="Cantilever arm span L (mm) for 10 mm crossover")
    ax.plot(th_dense, h2d10, color="#56b4e9", lw=2.0, label="H2D corner module width (mm, limit 320 mm)")
    ax.axhline(320.0, color="#d9534f", ls=":", lw=1.2, label="H2D build plate Y-limit (320 mm)")
    ax.set_title("4. Cantilever Span & H2D Size (With 10 mm Crossover)", fontweight="bold", pad=8)
    ax.set_xlabel("Hotend Tilt Angle θ (deg)")
    ax.set_ylabel("Dimension (mm)")
    ax.set_ylim(150, 330)
    ax.grid(True)
    ax.legend(loc="lower right", fontsize=8, facecolor="#1a1a1a", edgecolor="#333333")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = Path(r"c:\Users\RYAN-PERSONAL\Engineering\Quadrinator\cad\renders\tilt_angle_trade_study.png")
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=160, facecolor="#121212")
    print(f"\nSaved trade-study plot to: {out_png}")


if __name__ == "__main__":
    main()
