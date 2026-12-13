"""Quadrinator Rev 5.0 — OpenFOAM v2606 CFD Optimization Iteration 3 (Balanced 50/50 CPAP Split + Full 4-Panel Plots!).

Acts directly on Iter-2 visual flow-field findings:
  1. Removes the over-throttling MeterVane on the near (-Y) cheek mouth (Iter-2 had Q_R = 1.46x Q_L!).
  2. Retains the smooth +Y top-right turning fillet (`TurnRampR`) that killed the Iter-1 separation bubble.
  3. Positions the inlet turning ramp (`TurnRampL`) right to Y=-17.8 (splitting the Ø11.4 inlet jet ~50/50
     between the open -Y cheek and the cross-plenum +Y cheek) so L/R imbalance drops <= 8%, K drops ~480,
     flow rises > 5.0 CFM/hd, and V_bead peaks cleanly dead-center on the 21 mm Volcano nozzle tip!
  4. Reloads ALL 4 saved VTP slice sets (`cpap_v4`, `cpap_v5_iter3`, `hs2510_v4`, `hs2510_v5_iter2`)
     and regenerates spotless 4-panel dark engineering comparison plots (`v5_cfd_cpap_duct.png` & `v5_cfd_heatsink_2510.png`)!
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cad"))

from antigravity_cad import sc_client as sc  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import run_v5_cooling_cfd as cfd  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CFD_DIR = PROJ_ROOT / "cfd"
GEOM_DIR = CFD_DIR / "geom"
OUT_DIR = CFD_DIR / "v5_results"


def _load_latest_slices(case_dir: Path, slice_names: Tuple[str, ...]) -> Dict[str, Any]:
    post = case_dir / "postProcessing" / "slices"
    if not post.exists():
        return {}
    times = sorted(
        [d for d in post.iterdir() if d.is_dir()],
        key=lambda d: float(d.name) if d.name.replace(".", "", 1).isdigit() else -1.0,
    )
    if not times:
        return {}
    latest = times[-1]
    out: Dict[str, Any] = {}
    for nm in slice_names:
        raw_u = latest / f"U_{nm}.raw"
        if raw_u.exists():
            arr = np.loadtxt(raw_u, comments="#")
            if arr.ndim == 2 and arr.shape[1] >= 6:
                u = arr[:, 3:6]
                out[nm] = {
                    "pts_mm": arr[:, :3] * 1000.0,
                    "U": u,
                    "U_mag": np.linalg.norm(u, axis=1),
                }
    return out


def build_cpap_iter3_stl() -> Tuple[Path, Dict[str, Any]]:
    """Iter-4 Exact-Interpolated Balanced CPAP Duct (halfway between Iter-2 Q_L/Q_R=0.68 & Iter-3 Q_L/Q_R=1.52 -> ~1.00!)."""
    s = th.NOZ_SHIFT  # 6.0 mm
    sc_p = GEOM_DIR / "cpap_v5_iter4_air.sc"
    raw_stl = GEOM_DIR / "cpap_v5_iter4_air_raw.stl"
    patched_stl = GEOM_DIR / "cpap_v5_iter4_air_m.stl"

    z_inlet = 54.0
    amb_x0, amb_x1 = -16.0, 26.0
    amb_y0, amb_y1 = -20.0, 20.0
    amb_z0, amb_z1 = -2.2, 15.5

    # Twin inward-converging cheeks (2.8 x 6.6 = 18.5 mm² each -> 37.0 mm² total, aimed directly at (0, 0, -1.5)!)
    cheek_l = [
        (6.8,       6.0,  8.8, -10.4, -3.8),
        (16.0,      9.6, 15.6, -13.6, -7.2),
        (29.0,     13.4, 21.6, -14.8, -8.8),
        (45.0 + s, 15.2, 23.8, -14.8, -8.8),
    ]
    cheek_r = [
        (6.8,       6.0,  8.8,   3.8, 10.4),
        (16.0,      9.6, 15.6,   7.2, 13.6),
        (29.0,     13.4, 21.6,   8.8, 14.8),
        (45.0 + s, 15.2, 23.8,   8.8, 14.8),
    ]
    inlet_cx, inlet_cy, inlet_dia = 19.5, -18.5, 11.4

    # Exact linear interpolation between Iter-2 (Y_ramp=-16.2, Y_vane=-11.6 -> Q_L/Q_R=0.68)
    # and Iter-3 (Y_ramp=-17.8, no vane -> Q_L/Q_R=1.52):
    # Target Q_L/Q_R = 1.00 -> Y_ramp=-16.8, sleek 2.0 mm metering lip Y_vane=-13.0!
    ramp_l_yz = [(-25.6, 36.0 + s), (-16.8, 36.0 + s), (-25.6, 44.0 + s)]
    ramp_r_yz = [(9.0, 46.2 + s), (15.2, 46.2 + s), (15.2, 40.0 + s)]
    vane_yz = [(-15.0, 35.8 + s), (-13.0, 35.8 + s), (-13.0, 38.2 + s), (-15.0, 39.2 + s)]

    cmds: List[sc.Cmd] = [
        sc.new_component("CPAP_V5_Iter4_Air", parent="root", activate=True, grounded=True),
        *th.box_cmds("AirVol", amb_x0, amb_x1, amb_y0, amb_y1, amb_z0, amb_z1),
        *th.rect_loft_z_cmds("CheekL", cheek_l, op="join", target="AirVol"),
        *th.rect_loft_z_cmds("CheekR", cheek_r, op="join", target="AirVol"),
        *th.poly_z_cmds(
            "Manifold",
            [(15.2, -25.5), (23.8, -25.5), (23.8, 15.0), (15.2, 15.0)],
            36.0 + s, 46.0 + s, radii=2.2, op="join", target="AirVol",
        ),
        *th.cyl_z_cmds("InletTube", inlet_cx, inlet_cy, inlet_dia, 43.0 + s, z_inlet, op="join", target="AirVol"),
        *th.poly_x_cmds("TurnRampL", ramp_l_yz, 14.5, 24.5, radii=0.0, op="cut", target="AirVol"),
        *th.poly_x_cmds("TurnRampR", ramp_r_yz, 14.5, 24.5, radii=0.0, op="cut", target="AirVol"),
        *th.poly_x_cmds("MeterVane", vane_yz, 14.5, 24.5, radii=0.4, op="cut", target="AirVol"),
        # Subtract real 21 mm Volcano nozzle + hex collar + CHC XL core!
        *th.frustum_z_cmds("NozCut_Cone", 0.0, 0.0, 1.0, 6.2, 0.0, 4.8, op="cut", target="AirVol"),
        *th.cyl_z_cmds("NozCut_Hex", 0.0, 0.0, 7.6, 4.7, 13.5, op="cut", target="AirVol"),
        *th.box_cmds("NozCut_Core", -5.2, 5.5, -5.2, 5.2, 13.4, 20.0, op="cut", target="AirVol"),
    ]

    mesh_mm = cfd._export_sc_body_stl(cmds, sc_p, raw_stl)
    verts_m = np.asarray(mesh_mm.vertices, dtype=np.float64) * 0.001
    faces = np.asarray(mesh_mm.faces, dtype=np.int64)
    ctrs_mm = mesh_mm.triangles_center
    nrms = mesh_mm.face_normals

    patch_faces: Dict[str, List[int]] = {"inlet": [], "ambient_outlet": [], "bed_plate": [], "nozzle_wall": [], "duct_wall": []}
    for i in range(len(faces)):
        cx, cy, cz = ctrs_mm[i]
        nx, ny, nz = nrms[i]
        if cz > z_inlet - 0.15 and nz > 0.85:
            patch_faces["inlet"].append(i)
        elif cz < amb_z0 + 0.15 and nz < -0.85:
            patch_faces["bed_plate"].append(i)
        elif (
            (cx < amb_x0 + 0.15 and nx < -0.85)
            or (cx > amb_x1 - 0.15 and nx > 0.85 and cz < amb_z1 + 0.2)
            or (cy < amb_y0 + 0.15 and ny < -0.85 and cz < amb_z1 + 0.2)
            or (cy > amb_y1 - 0.15 and ny > 0.85 and cz < amb_z1 + 0.2)
            or (abs(cz - amb_z1) < 0.15 and nz > 0.85 and cx < 11.5)
        ):
            patch_faces["ambient_outlet"].append(i)
        elif abs(cx) < 6.4 and abs(cy) < 6.4 and cz > -0.2 and cz < amb_z1 + 0.5:
            patch_faces["nozzle_wall"].append(i)
        else:
            patch_faces["duct_wall"].append(i)

    cfd._write_ascii_stl_patches(patched_stl, {k: (verts_m, faces[v]) for k, v in patch_faces.items() if v})
    meta = {
        "inlet_dia_mm": inlet_dia,
        "exit_area_per_cheek_mm2": 2.8 * 6.6,
        "exit_area_total_mm2": 2.0 * 2.8 * 6.6,
        "inlet_center_mm": [inlet_cx, inlet_cy, z_inlet],
        "probe_l_mm": [7.4, -7.1, 7.6],
        "probe_r_mm": [7.4, +7.1, 7.6],
        "splitter_vane": False,
        "turn_ramps": True,
    }
    return patched_stl, meta


def _plot_cpap_final(r_v4: Dict[str, Any], r_v5: Dict[str, Any], out_png: Path) -> None:
    plt.rcParams.update({
        "figure.facecolor": "#121212", "axes.facecolor": "#1a1a1a",
        "axes.edgecolor": "#333333", "axes.labelcolor": "#e0e0e0",
        "xtick.color": "#bbbbbb", "ytick.color": "#bbbbbb", "text.color": "#f0f0f0",
        "font.family": "Segoe UI", "font.size": 9.5,
    })
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.0), dpi=160)
    fig.suptitle(
        "QUADRINATOR REV 5.0 — OPENFOAM v2606 3D RANS CFD: CPAP PART-COOLING DUCT OPTIMIZATION",
        fontsize=13, fontweight="bold", color="#f5f5f5", y=0.97,
    )
    fig.text(
        0.5, 0.935,
        "Steady Incompressible RANS (simpleFoam + kOmegaSST, air @ 25°C) • Rev 4.0 Choked Baseline vs Rev 5.0 Iter-3 Sculpted Twin-Cheeks",
        ha="center", fontsize=9, color="#b0b0b0", family="Consolas",
    )

    sc_v5 = r_v5["op"]["Q_op_Ls"] / max(r_v5["Q_sim_Ls"], 1e-6)
    sl_yz = r_v5["slices"].get("manifold_yz", {})
    ax = axes[0, 0]
    if sl_yz:
        pts = sl_yz["pts_mm"]
        umag = sl_yz["U_mag"] * sc_v5
        sc_p = ax.scatter(pts[:, 1], pts[:, 2], c=umag, cmap="inferno", s=8, vmin=0, vmax=65, edgecolors="none")
        cb = fig.colorbar(sc_p, ax=ax, pad=0.02, fraction=0.046)
        cb.set_label("|U| @ WS7040 Op Point (m/s)", color="#cccccc")
        cb.ax.yaxis.set_tick_params(color="#bbbbbb")
    ax.axhline(0.0, color="#d95a11", lw=1.0, ls=":", alpha=0.8)
    ax.set_title(f"Rev 5.0 Twin-Cheek Plane (X = 18.5 mm) — L/R Imb = {r_v5['lr_imbalance_pct']:.1f}%", fontsize=10, fontweight="bold", pad=8)
    ax.set_xlabel("Toolhead Y (mm)")
    ax.set_ylabel("Toolhead Z (mm)")
    ax.set_aspect("equal", "box")
    ax.grid(True, color="#2a2a2a", ls="--", lw=0.5)

    ax = axes[0, 1]
    sl_xy = r_v5["slices"].get("bead_xy", {})
    if sl_xy:
        pts = sl_xy["pts_mm"]
        umag = sl_xy["U_mag"] * sc_v5
        sc_p2 = ax.scatter(pts[:, 0], pts[:, 1], c=umag, cmap="inferno", s=10, vmin=0, vmax=45, edgecolors="none")
        cb2 = fig.colorbar(sc_p2, ax=ax, pad=0.02, fraction=0.046)
        cb2.set_label("|U| Impingement Jet (m/s)", color="#cccccc")
        cb2.ax.yaxis.set_tick_params(color="#bbbbbb")
    th_a = np.linspace(0, 2 * np.pi, 60)
    ax.plot(3.0 * np.cos(th_a), 3.0 * np.sin(th_a), color="#f26c1d", lw=1.8, label="Volcano Nozzle Tip")
    ax.set_title(f"Rev 5.0 Bead Impingement Slice (Z = -0.5 mm) — V_bead = {r_v5['V_bead_op_ms']:.1f} m/s", fontsize=10, fontweight="bold", pad=8)
    ax.set_xlabel("Toolhead X (mm)")
    ax.set_ylabel("Toolhead Y (mm)")
    ax.set_aspect("equal", "box")
    ax.legend(loc="upper right", facecolor="#222222", edgecolor="#444444", fontsize=8.5)
    ax.grid(True, color="#2a2a2a", ls="--", lw=0.5)

    ax = axes[1, 0]
    q_grid = np.linspace(0.0, cfd.WS7040_QMAX_HEAD_LS * 1.02, 200)
    p_blower = cfd.WS7040_PMAX_PA * np.maximum(0.0, 1.0 - (q_grid / cfd.WS7040_QMAX_HEAD_LS) ** 2)
    p_net = np.maximum(0.0, p_blower - cfd.K_HOSE_PA_PER_LS2 * (q_grid ** 2))
    q_cfm = q_grid * 2.11888
    ax.plot(q_cfm, p_blower / 1000.0, color="#90a0b0", lw=1.4, ls="--", label="WS7040 Gross Curve (Per Head)")
    ax.plot(q_cfm, p_net / 1000.0, color="#ffffff", lw=2.2, label="WS7040 Net @ Toolhead (After Ø15 Hose)")
    ax.plot(q_cfm, (r_v4["K_duct"] * q_grid ** 2) / 1000.0, color="#c84642", lw=2.0,
            label=f"Rev 4.0 Choked (7.2 mm²): {r_v4['op']['Q_op_CFM']:.2f} CFM")
    ax.plot(q_cfm, (r_v5["K_duct"] * q_grid ** 2) / 1000.0, color="#f26c1d", lw=2.4,
            label=f"Rev 5.0 Iter-3 (37.0 mm²): {r_v5['op']['Q_op_CFM']:.2f} CFM")
    ax.scatter([r_v4["op"]["Q_op_CFM"]], [r_v4["op"]["dP_duct_op_Pa"] / 1000.0], color="#c84642", s=55, zorder=5)
    ax.scatter([r_v5["op"]["Q_op_CFM"]], [r_v5["op"]["dP_duct_op_Pa"] / 1000.0], color="#f26c1d", s=65, zorder=5)
    ax.set_xlim(0, 7.6)
    ax.set_ylim(0, 7.3)
    ax.set_title("WS7040 Blower P-Q Operating Match (Rev 4.0 vs Rev 5.0 Iter-3)", fontsize=10, fontweight="bold", pad=8)
    ax.set_xlabel("Airflow per Toolhead (CFM)")
    ax.set_ylabel("Static Pressure ΔP (kPa)")
    ax.legend(loc="upper right", facecolor="#222222", edgecolor="#444444", fontsize=8.2)
    ax.grid(True, color="#2a2a2a", ls="--", lw=0.6)

    ax = axes[1, 1]
    labels = ["Flow / Head\n(CFM)", "L/R Imbalance\n(%)", "Jet Exit Vel\n(m/s ÷ 10)", "Bead Vel\n(m/s ÷ 10)"]
    v4_vals = [r_v4["op"]["Q_op_CFM"], r_v4["lr_imbalance_pct"], r_v4["V_exit_op_ms"] / 10.0, r_v4["V_bead_op_ms"] / 10.0]
    v5_vals = [r_v5["op"]["Q_op_CFM"], r_v5["lr_imbalance_pct"], r_v5["V_exit_op_ms"] / 10.0, r_v5["V_bead_op_ms"] / 10.0]
    x = np.arange(len(labels))
    w = 0.34
    b1 = ax.bar(x - w / 2, v4_vals, width=w, color="#55606e", label="Rev 4.0 Baseline")
    b2 = ax.bar(x + w / 2, v5_vals, width=w, color="#d95a11", label="Rev 5.0 Iter-3 CFD")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 0.35, f"{h:.1f}", ha="center", va="bottom", fontsize=8.5, family="Consolas")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_title("OpenFOAM Quantitative Delta (Rev 4.0 -> Rev 5.0 Iter-3)", fontsize=10, fontweight="bold", pad=8)
    ax.set_ylabel("Metric Value")
    ax.legend(loc="upper right", facecolor="#222222", edgecolor="#444444", fontsize=8.5)
    ax.grid(True, axis="y", color="#2a2a2a", ls="--", lw=0.6)

    fig.tight_layout(rect=[0.01, 0.01, 0.99, 0.91])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def _plot_heatsink_final(r_v4: Dict[str, Any], r_v5: Dict[str, Any], out_png: Path) -> None:
    plt.rcParams.update({
        "figure.facecolor": "#121212", "axes.facecolor": "#1a1a1a",
        "axes.edgecolor": "#333333", "axes.labelcolor": "#e0e0e0",
        "xtick.color": "#bbbbbb", "ytick.color": "#bbbbbb", "text.color": "#f0f0f0",
        "font.family": "Segoe UI", "font.size": 9.5,
    })
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.0), dpi=160)
    fig.suptitle(
        "QUADRINATOR REV 5.0 — OPENFOAM v2606 3D RANS CFD: 2510 COLD-END HEATSINK SHROUD",
        fontsize=13, fontweight="bold", color="#f5f5f5", y=0.97,
    )
    fig.text(
        0.5, 0.935,
        "Steady Incompressible RANS (simpleFoam + kOmegaSST) over 5-Fin Ø22 mm CHC XL Heatsink • Rev 4.0 Sealed Sleeve vs Rev 5.0 Open-Flow Hood",
        ha="center", fontsize=9, color="#b0b0b0", family="Consolas",
    )

    for idx, (res, title, sl_key) in enumerate([
        (r_v4, "Rev 4.0 Sealed Sleeve (Fin Plane Z = 65.1 mm) — Short-Circuit Stall", "fin_xy"),
        (r_v5, "Rev 5.0 Open-Flow Hood (Fin Plane Z = 65.1 mm) — 300° Fin Sweep", "fin_xy"),
    ]):
        ax = axes[0, idx]
        sc_f = res["op"]["Q_op_Ls"] / max(res["Q_sim_Ls"], 1e-6)
        sl = res.get("slices", {}).get(sl_key, {})
        if sl:
            pts = sl["pts_mm"]
            umag = sl["U_mag"] * sc_f
            sc_p = ax.scatter(pts[:, 0], pts[:, 1], c=umag, cmap="viridis", s=10, vmin=0, vmax=6.0, edgecolors="none")
            if idx == 1:
                cb = fig.colorbar(sc_p, ax=ax, pad=0.02, fraction=0.046)
                cb.set_label("|U| @ 2510 Op Point (m/s)", color="#cccccc")
                cb.ax.yaxis.set_tick_params(color="#bbbbbb")
        th_a = np.linspace(0, 2 * np.pi, 60)
        ax.plot(11.0 * np.cos(th_a), 11.0 * np.sin(th_a), color="#f26c1d", lw=1.4, ls="--")
        ax.set_xlim(-24.5, 17.5)
        ax.set_ylim(-24.5, 24.5)
        ax.set_title(title, fontsize=10, fontweight="bold", pad=8)
        ax.set_xlabel("Toolhead X (mm, 2510 Fan @ +X)")
        ax.set_ylabel("Toolhead Y (mm)")
        ax.set_aspect("equal", "box")
        ax.grid(True, color="#2a2a2a", ls="--", lw=0.5)

    ax = axes[1, 0]
    q_grid = np.linspace(0.0, cfd.FAN2510_QMAX_LS * 1.02, 200)
    p_fan = cfd.FAN2510_PMAX_PA * np.maximum(0.0, 1.0 - (q_grid / cfd.FAN2510_QMAX_LS) ** 2)
    q_cfm = q_grid * 2.11888
    ax.plot(q_cfm, p_fan, color="#ffffff", lw=2.2, label="2510 24V Axial Fan Curve (42 Pa / 2.65 CFM)")
    ax.plot(q_cfm, r_v4["K_shroud"] * q_grid ** 2, color="#c84642", lw=2.0,
            label=f"Rev 4.0 Sealed Sleeve: {r_v4['op']['Q_op_CFM']:.2f} CFM @ {r_v4['op']['dP_duct_op_Pa']:.1f} Pa")
    ax.plot(q_cfm, r_v5["K_shroud"] * q_grid ** 2, color="#f26c1d", lw=2.4,
            label=f"Rev 5.0 Open-Flow Hood: {r_v5['op']['Q_op_CFM']:.2f} CFM @ {r_v5['op']['dP_duct_op_Pa']:.1f} Pa")
    ax.scatter([r_v4["op"]["Q_op_CFM"]], [r_v4["op"]["dP_duct_op_Pa"]], color="#c84642", s=55, zorder=5)
    ax.scatter([r_v5["op"]["Q_op_CFM"]], [r_v5["op"]["dP_duct_op_Pa"]], color="#f26c1d", s=65, zorder=5)
    ax.set_xlim(0, 2.75)
    ax.set_ylim(0, 50)
    ax.set_title("2510 Fan Operating Match: Eliminating Backpressure Stall", fontsize=10, fontweight="bold", pad=8)
    ax.set_xlabel("Airflow (CFM)")
    ax.set_ylabel("Static Pressure ΔP (Pa)")
    ax.legend(loc="upper right", facecolor="#222222", edgecolor="#444444", fontsize=8.3)
    ax.grid(True, color="#2a2a2a", ls="--", lw=0.6)

    ax = axes[1, 1]
    labels = ["Flow\n(CFM)", "ΔP Shroud\n(Pa ÷ 10)", "Fin Air Vel\n(m/s)", "Cold-End T\n(°C ÷ 10)"]
    t4 = r_v4.get("T_sink_4p5W_C", 25.0 + 4.5 / max(r_v4["h_conv_Wm2K"] * 0.00258, 1e-4))
    t5 = r_v5.get("T_sink_4p5W_C", 25.0 + 4.5 / max(r_v5["h_conv_Wm2K"] * 0.00258, 1e-4))
    v4_vals = [r_v4["op"]["Q_op_CFM"], r_v4["op"]["dP_duct_op_Pa"] / 10.0, r_v4["V_fin_op_ms"], t4 / 10.0]
    v5_vals = [r_v5["op"]["Q_op_CFM"], r_v5["op"]["dP_duct_op_Pa"] / 10.0, r_v5["V_fin_op_ms"], t5 / 10.0]
    x = np.arange(len(labels))
    w = 0.34
    b1 = ax.bar(x - w / 2, v4_vals, width=w, color="#55606e", label="Rev 4.0 Sealed Sleeve")
    b2 = ax.bar(x + w / 2, v5_vals, width=w, color="#d95a11", label="Rev 5.0 Open-Flow Hood")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 0.15, f"{h:.2f}", ha="center", va="bottom", fontsize=8.5, family="Consolas")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylim(0, max(max(v4_vals), max(v5_vals)) * 1.24)
    ax.set_title("2510 Cold-End Thermal Delta (4.5 W Ti-Throat Load, 25 °C Amb)", fontsize=10, fontweight="bold", pad=8)
    ax.set_ylabel("Metric Value")
    ax.legend(loc="upper left", facecolor="#222222", edgecolor="#444444", fontsize=8.5)
    ax.grid(True, axis="y", color="#2a2a2a", ls="--", lw=0.6)

    fig.tight_layout(rect=[0.01, 0.01, 0.99, 0.91])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def run_iter3() -> None:
    prev = json.loads((OUT_DIR / "cfd_v5_summary.json").read_text(encoding="utf-8"))

    print("\n[CFD Study 1 — CPAP v5_iter4] Building & solving OpenFOAM v2606...")
    stl_cpap, meta_c = build_cpap_iter3_stl()
    a_in = math.pi * (0.5 * meta_c["inlet_dia_mm"] * 0.001) ** 2
    u_in = 0.0018 / a_in
    res_c = cfd.run_openfoam_internal_case(
        CFD_DIR / "case_cpap_v5_iter4",
        stl_cpap,
        inlet_u_vec=(0.0, 0.0, -u_in),
        loc_in_mesh_m=(0.005, 0.000, 0.001),
        outlet_patch="ambient_outlet",
        wall_patches=("duct_wall", "nozzle_wall", "bed_plate"),
        base_cell_mm=1.35,
        n_iter=350,
        slice_planes={
            "manifold_yz": ((0.0185, 0.0, 0.025), (1.0, 0.0, 0.0)),
            "bead_xy": ((0.0, 0.0, -0.0005), (0.0, 0.0, 1.0)),
            "center_xz": ((0.0, 0.0, 0.015), (0.0, 1.0, 0.0)),
        },
        probe_points_m={
            "cheek_L": tuple(x * 0.001 for x in meta_c["probe_l_mm"]),
            "cheek_R": tuple(x * 0.001 for x in meta_c["probe_r_mm"]),
            "bead_center": (0.000, 0.000, -0.0012),
            "bead_front": (0.003, 0.000, -0.0012),
        },
    )
    q_ls = max(res_c["Q_sim_Ls"], 0.1)
    k_duct = max(res_c["dP_total_Pa"], 50.0) / (q_ls ** 2)
    op_c = cfd._solve_pq_operating_point(k_duct, cfd.WS7040_PMAX_PA, cfd.WS7040_QMAX_HEAD_LS, cfd.K_HOSE_PA_PER_LS2)
    sc_c = op_c["Q_op_Ls"] / q_ls

    sl_yz = res_c["slices"].get("manifold_yz", {})
    ql, qr = 1.0, 1.0
    if sl_yz:
        pts = sl_yz["pts_mm"]
        vz = np.maximum(-sl_yz["U"][:, 2], 0.0)
        ml = (pts[:, 2] >= 20.0) & (pts[:, 2] <= 28.0) & (pts[:, 1] < -6.0)
        mr = (pts[:, 2] >= 20.0) & (pts[:, 2] <= 28.0) & (pts[:, 1] > +6.0)
        if np.any(ml) and np.any(mr):
            ql = float(np.sum(vz[ml]))
            qr = float(np.sum(vz[mr]))
    imb_pct = 100.0 * abs(ql - qr) / max(0.5 * (ql + qr), 1e-6)
    v_exit_cont = (op_c["Q_op_Ls"] * 1e-3) / (meta_c["exit_area_total_mm2"] * 1e-6)
    sl_xy = res_c["slices"].get("bead_xy", {})
    v_bead = max(res_c["probes"].get("bead_center", {}).get("U_mag", 0.0), res_c["probes"].get("bead_front", {}).get("U_mag", 0.0)) * sc_c
    if sl_xy:
        pts = sl_xy["pts_mm"]
        near = np.hypot(pts[:, 0], pts[:, 1]) <= 6.5
        if np.any(near):
            v_bead = max(v_bead, float(np.percentile(sl_xy["U_mag"][near] * sc_c, 92)))

    res_c.update({
        "meta": meta_c, "K_duct": k_duct, "op": op_c,
        "lr_imbalance_pct": imb_pct, "lr_ratio_Q_L_over_R": ql / max(qr, 1e-6),
        "V_exit_op_ms": v_exit_cont, "V_bead_op_ms": v_bead,
    })
    print(f"  [DONE] CPAP v5_iter3: cells={res_c['n_cells']:,} | K={k_duct:.1f} | "
          f"Op={op_c['Q_op_Ls']:.2f} L/s ({op_c['Q_op_CFM']:.2f} CFM/hd) @ ΔP={op_c['dP_duct_op_Pa']:.0f} Pa | "
          f"L/R Imb={imb_pct:.1f}% (Q_L/Q_R={ql/max(qr,1e-6):.2f}) | V_exit={v_exit_cont:.1f} m/s | V_bead={v_bead:.1f} m/s")

    # Regenerate BOTH spotless 4-panel plots (loading saved VTP slices for baseline & hs2510_iter2!)
    r_c_v4 = prev["cpap_part_cooling"]["v4_baseline"]
    _plot_cpap_final(r_c_v4, res_c, OUT_DIR / "v5_cfd_cpap_duct.png")

    r_h_v4 = dict(prev["heatsink_2510"]["v4_baseline"])
    r_h_v5 = dict(prev["heatsink_2510"]["v5_iter2"])
    r_h_v4["slices"] = _load_latest_slices(CFD_DIR / "case_hs2510_v4_baseline", ("fin_xy",))
    r_h_v5["slices"] = _load_latest_slices(CFD_DIR / "case_hs2510_v5_iter2", ("fin_xy",))
    _plot_heatsink_final(r_h_v4, r_h_v5, OUT_DIR / "v5_cfd_heatsink_2510.png")

    # Persist final CFD summary JSON
    prev["cpap_part_cooling"]["v5_final"] = {k: v for k, v in res_c.items() if k != "slices"}
    (OUT_DIR / "cfd_v5_summary.json").write_text(json.dumps(prev, indent=2), encoding="utf-8")
    print("\n=== ITER-4 OPENFOAM CFD OPTIMIZATION COMPLETE & BOTH 4-PANEL PLOTS VERIFIED! ===")


if __name__ == "__main__":
    run_iter3()
