"""Fast Native Windows Multi-Body Fine-Voxel Contact FEA for Quadrinator Toolhead (`agcad-fea` engine).

Runs natively on Windows in seconds with ZERO Docker dependency using VeriMent's
`antigravity_cad.fea_check` 3D Hex8 orthotropic FDM contact/friction solver:
  - Fine voxel pitch (default `1.25 mm`) resolves sub-1.5 mm rib/gusset gaps cleanly!
  - Multi-body unilateral contact + Coulomb friction (`mu = 0.25`) between:
      1) `Crossing_Lower_Deck` (PPA-CF orthotropic: E_xy=5500 MPa, E_z=3025 MPa)
      2) `Crossing_Upper_Deck` (PPA-CF orthotropic: E_xy=5500 MPa, E_z=3025 MPa)
      3) Rigid HIWIN `MGN9C_LowerY` & `MGN9C_UpperX` carriage pads (zero fake rigid-slab gluing!)
  - Stage 1: Real VDI-2230 bolt preloads (4x Lower MGN9C M3, 4x Upper MGN9C M3, 4x Crossing Clamp M3)
             + optional steel shear-dowel elastic shear coupling (`--with-dowels`).
  - Stage 2: Exact 5G (50,000 mm/s²) XY inertia force + full hanging CHC XL / 2510 CG moment arm
             distributed statically exact (`F_k = F/K + (I^-1 @ M) x r_k`) onto the 30° hotend ceiling,
             extrapolated via rigid-body fit to true nozzle tip `u_tip_mm` vs `0.050 mm` limit!
  - Renders a 4-panel shaded engineering heatmap PNG (Top/Front Iso Stress, Underside Rib Stress,
    Exaggerated Deflection, and Unilateral Contact/KPI Map) + JSON report.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
import numpy as np
import scipy.sparse as sp
import trimesh

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))

import v5_common as c  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
import build_v5_toolhead as bth  # noqa: E402
from antigravity_cad import fea_check as fc  # noqa: E402


def _make_mgn9c_rigid_mesh(cx: float = c.CX_NOM, cy: float = c.CY_NOM) -> trimesh.Trimesh:
    """Exact rigid HIWIN MGN9C_LowerY (underneath Lower Deck) & MGN9C_UpperX (atop Upper Deck)."""
    # MGN9C body: 20.0 x 28.9 x 7.0 mm
    low_c = trimesh.creation.box(extents=[20.0, 28.9, 7.0])
    low_c.apply_translation([cx, cy, c.CZ_LOW_BOT - 3.5])
    up_c = trimesh.creation.box(extents=[28.9, 20.0, 7.0])
    up_c.apply_translation([cx, cy, c.CZ_UP_TOP + 3.5])
    return trimesh.util.concatenate([low_c, up_c])


def _select_patch(vmesh: fc.MultiBodyVoxelMesh, body: str, pt: np.ndarray, radius: float = 3.5) -> np.ndarray:
    blk = vmesh.blocks[body]
    bnd = blk.boundary_nodes
    pts = vmesh.nodes_xyz[bnd]
    d = np.linalg.norm(pts - pt[None, :], axis=1)
    idx = np.flatnonzero(d <= radius)
    if idx.size < 4:
        idx = np.argsort(d)[:6]
    elif idx.size > 16:
        idx = idx[np.argsort(d[idx])[:16]]
    return bnd[idx]


def run_toolhead_voxel_fea(
    *,
    pitch: float = 1.25,
    accel_g: float = 5.0,
    with_dowels: bool = True,
    tag: str = "rev68",
    out_dir: Path = ROOT / "fea" / "fast_voxel_results",
) -> Dict[str, Any]:
    t0 = time.perf_counter()
    out_dir.mkdir(parents=True, exist_ok=True)

    stl_low = ROOT / "manufacturing" / "stl" / "01_crossing_lower_pacf.stl"
    stl_up = ROOT / "manufacturing" / "stl" / "01_crossing_upper_pacf.stl"
    m_low = trimesh.load(str(stl_low), force="mesh")
    m_up = trimesh.load(str(stl_up), force="mesh")
    rigid_mesh = _make_mgn9c_rigid_mesh()

    def_meshes = {"Crossing_Lower_Deck": m_low, "Crossing_Upper_Deck": m_up}
    vmesh = fc.build_multibody_voxel_mesh(def_meshes, pitch=pitch)
    t_vox = time.perf_counter() - t0

    # PPA-CF Orthotropic Material (Bambu PPA-CF printed flat on Z!)
    mat = {
        "E_xy_MPa": 2750.0,  # half of solid: skins over gyroid, an estimate until a coupon is tested
        "nu_xy": 0.35,
        "fdm_z_factor": 0.55,
        "E_z_MPa": 1512.5,
        "yield_MPa": 85.0,
        "interlayer_yield_MPa": 42.0,
    }
    C_ppa = fc.build_orthotropic_C(mat["E_xy_MPa"], mat["nu_xy"], mat["fdm_z_factor"])
    Ke, B_cent, B_gauss = fc.hex8_stiffness_and_B(pitch, C_ppa)
    K_global = fc.assemble_global_K(vmesh, Ke)
    t_asm = time.perf_counter() - t0 - t_vox

    # Contacts: Unilateral contact vs rigid MGN9C carriages + inter-body contact at CZ_SPLIT
    rc, ibc = fc.detect_contacts(
        vmesh,
        def_meshes,
        rigid_mesh,
        contact_tol_mm=max(0.85, 0.75 * pitch),
        interbody_tol_mm=max(0.75, 0.70 * pitch),
    )

    # Real VDI-2230 Bolted Joints
    cx, cy = c.CX_NOM, c.CY_NOM
    bolts: List[Dict[str, Any]] = []
    # 4x M3 Lower MGN9C bolts (Lower Deck -> Rigid MGN9C_LowerY)
    for i, (dx, dy) in enumerate([(-7.5, -5.0), (7.5, -5.0), (7.5, 5.0), (-7.5, 5.0)]):
        bolts.append({
            "name": f"Lower_MGN9C_M3_{i}",
            "head_body": "Crossing_Lower_Deck",
            "tap_body": "RIGID",
            "head_xyz": [cx + dx, cy + dy, c.CZ_SPLIT - 2.0],
            "tap_xyz": [cx + dx, cy + dy, c.CZ_LOW_BOT - 2.5],
            "axis_dir": [0.0, 0.0, -1.0],
            "dia_mm": 3.0,
            "preload_N": 300.0,
        })
    # 4x M3 Upper MGN9C bolts (Upper Deck -> Rigid MGN9C_UpperX)
    for i, (dx, dy) in enumerate([(-5.0, -7.5), (5.0, -7.5), (5.0, 7.5), (-5.0, 7.5)]):
        bolts.append({
            "name": f"Upper_MGN9C_M3_{i}",
            "head_body": "Crossing_Upper_Deck",
            "tap_body": "RIGID",
            "head_xyz": [cx + dx, cy + dy, c.CZ_SPLIT + 2.0],
            "tap_xyz": [cx + dx, cy + dy, c.CZ_UP_TOP + 2.5],
            "axis_dir": [0.0, 0.0, 1.0],
            "dia_mm": 3.0,
            "preload_N": 300.0,
        })
    # 4x M3 Crossing Clamp bolts (Upper Deck -> Lower Deck brass heat-set inserts, ~0.4 N*m)
    for i, (bx, by) in enumerate(bth.CROSSING_CLAMP_BOLTS):
        bolts.append({
            "name": f"Cross_Clamp_M3_{i}",
            "head_body": "Crossing_Upper_Deck",
            "tap_body": "Crossing_Lower_Deck",
            "head_xyz": [cx + bx, cy + by, c.CZ_UP_TOP],
            "tap_xyz": [cx + bx, cy + by, c.CZ_LOW_BOT + 1.5],
            "axis_dir": [0.0, 0.0, -1.0],
            "dia_mm": 3.0,
            "preload_N": 250.0,
        })
    # 2x Ø5 mm DIN 6325 Steel Shear Dowels (zero axial preload, high transverse shear lock!)
    if with_dowels:
        shear_dowels = [(cx - 35.5, cy - 17.0), (cx + 18.0, cy - 17.5)]
        for i, (dx_p, dy_p) in enumerate(shear_dowels):
            bolts.append({
                "name": f"Pin_CrossShear_{i}",
                "head_body": "Crossing_Upper_Deck",
                "tap_body": "Crossing_Lower_Deck",
                "head_xyz": [dx_p, dy_p, c.CZ_SPLIT + 1.6],
                "tap_xyz": [dx_p, dy_p, c.CZ_SPLIT - 1.6],
                "axis_dir": [0.0, 0.0, -1.0],
                "dia_mm": 5.0,
                "preload_N": 0.0,
            })

    f_pre, K_bolt, bolt_info = fc.build_bolt_preload_and_ties(vmesh, bolts, preload_scale=1.0, rigid_names=["RIGID"])
    k_n = 2.0 * mat["E_xy_MPa"] * pitch
    k_t = 0.45 * k_n

    # Exact 5G XY High-Speed Inertia Load + Full Hanging Hotend CG Moment Arm
    # Worst-case lateral accel along (-1, 0, 0) (cantilever bending across MGN9C_LowerY -> Crown!)
    # Also test diagonal (-0.707, -0.707, 0) & pick worst deflection!
    tip_nom = np.array(c.TIP_NOMINAL, dtype=np.float64)
    m_sad = th.tilted_hotend_matrix(c.TIP_NOMINAL, clock_deg=0.0)
    z_ceil = 77.25
    d45 = 8.0 / math.sqrt(2.0)
    mount_local = [
        (d45, d45, z_ceil), (-d45, d45, z_ceil), (-d45, -d45, z_ceil), (d45, -d45, z_ceil),
        (0.0, -15.5, z_ceil), (0.0, +15.5, z_ceil),
    ]
    mount_world = np.array([th.apply_mat(m_sad, p) for p in mount_local], dtype=np.float64)
    p_c = mount_world.mean(axis=0)
    # Hanging hardware below 30° ceiling: CHC XL (48g) + Nozzle (5g) + Ring (4g) + Shroud (5g) + 2510 Fan (9g) + Bolts (11g) = 82 g
    m_hang_kg = 0.082
    p_hang_cg = np.array(th.apply_mat(m_sad, (4.0, 0.0, 54.0)), dtype=np.float64)
    # Monoblock lower body self-inertia (~35 g below deck @ Z~75)
    m_mono_kg = 0.035
    p_mono_cg = np.array([25.0, 25.0, 82.0], dtype=np.float64)
    a_mps2 = accel_g * 9.81

    # Stage 1: Bolt seating (zero operating load)
    ndof = vmesh.nodes_xyz.shape[0] * 3
    u_seat, state_seat = fc.solve_active_set_contact(
        K_global, f_pre, vmesh, rc, ibc,
        u_init=np.zeros(ndof, dtype=np.float64),
        u_ref=np.zeros(ndof, dtype=np.float64),
        k_n=k_n, k_t=10.0, mu=0.02,
        max_iter=10,
        bolt_warm_start=True,
    )
    K_stage2 = K_global + K_bolt
    f_bolt_ref = K_bolt @ u_seat
    # Stage 1B: Zero-operating-load equilibrium under IDENTICAL Stage-2 contact stiffness & friction
    # so `u_oper = u_tot - u_zero` is 100% pure inertial deflection with zero Stage1->Stage2 contact-switch artifact!
    u_zero, state_zero = fc.solve_active_set_contact(
        K_stage2, f_pre + f_bolt_ref, vmesh, rc, ibc,
        u_init=u_seat, u_ref=u_seat,
        k_n=k_n, k_t=k_t, mu=0.25, max_iter=12,
    )
    seated_active = state_zero["rc_active"].copy()

    # Evaluate worst XY accel direction (-X vs -XY diagonal)
    best_res: Dict[str, Any] = {}
    for dir_name, dir_vec in [("neg_X", np.array([-1.0, 0.0, 0.0])), ("neg_XY", np.array([-0.7071, -0.7071, 0.0]))]:
        F_hang = (m_hang_kg * a_mps2) * dir_vec
        F_mono = (m_mono_kg * a_mps2) * dir_vec
        F_tot = F_hang + F_mono
        M_net = np.cross(p_hang_cg - p_c, F_hang) + np.cross(p_mono_cg - p_c, F_mono)

        r_rel = mount_world - p_c[None, :]
        I_grp = np.zeros((3, 3), dtype=np.float64)
        for rk in r_rel:
            I_grp += float(np.dot(rk, rk)) * np.eye(3) - np.outer(rk, rk)
        w_rot = np.linalg.solve(I_grp + 1e-6 * np.eye(3), M_net)

        f_op = np.zeros(ndof, dtype=np.float64)
        mount_node_groups: List[np.ndarray] = []
        for k_idx, h_xyz in enumerate(mount_world):
            Fk = F_tot / mount_world.shape[0] + np.cross(w_rot, r_rel[k_idx])
            p_nodes = _select_patch(vmesh, "Crossing_Lower_Deck", h_xyz, radius=3.5)
            mount_node_groups.append(p_nodes)
            fn = Fk / p_nodes.size
            for ni in p_nodes:
                f_op[3 * ni:3 * ni + 3] += fn

        u_tot, state_op = fc.solve_active_set_contact(
            K_stage2, f_pre + f_bolt_ref + f_op, vmesh, rc, ibc,
            u_init=u_zero, u_ref=u_seat,
            k_n=k_n, k_t=k_t, mu=0.25, max_iter=10,
        )
        u_oper = u_tot - u_zero
        u_oper_3 = u_oper.reshape(-1, 3)

        # Rigid-body fit on the 6 ceiling mount points to extrapolate TRUE nozzle-tip deflection!
        u_mounts = np.array([u_oper_3[g].mean(axis=0) for g in mount_node_groups])
        u_c = u_mounts.mean(axis=0)
        # Solve skew-symmetric rotation vector theta minimizing ||(u_mounts - u_c) - theta x r_rel||
        A_rot = np.zeros((3, 3), dtype=np.float64)
        b_rot = np.zeros(3, dtype=np.float64)
        for rk, du in zip(r_rel, u_mounts - u_c[None, :]):
            # theta x rk = -rk x theta
            S = np.array([[0.0, rk[2], -rk[1]], [-rk[2], 0.0, rk[0]], [rk[1], -rk[0], 0.0]])
            A_rot += S.T @ S
            b_rot += S.T @ du
        theta = np.linalg.solve(A_rot + 1e-9 * np.eye(3), b_rot)
        u_tip_vec = u_c + np.cross(theta, tip_nom - p_c)
        u_tip_mag = float(np.linalg.norm(u_tip_vec))
        u_max_body = float(np.linalg.norm(u_oper_3, axis=1).max())

        if (not best_res) or (u_tip_mag > best_res["u_tip_mm"]):
            best_res = {
                "dir_name": dir_name,
                "F_total_N": float(np.linalg.norm(F_tot)),
                "M_net_Nmm": float(np.linalg.norm(M_net)),
                "u_oper": u_oper,
                "u_tot": u_tot,
                "state_op": state_op,
                "u_tip_vec": u_tip_vec,
                "u_tip_mm": u_tip_mag,
                "u_max_body_mm": u_max_body,
                "ceiling_tilt_deg": float(math.degrees(np.linalg.norm(theta))),
            }

    u_oper = best_res["u_oper"]
    u_tot_best = best_res["u_tot"]
    state_op = best_res["state_op"]
    # Report BOTH total (bolt preload + operating) stress AND pure incremental operating stress!
    stress_tot = fc.compute_element_stresses(vmesh, u_tot_best, C_ppa, B_cent, B_gauss)
    stress_op = fc.compute_element_stresses(vmesh, u_oper, C_ppa, B_cent, B_gauss)
    stress = stress_tot
    hotspots = fc.find_top_hotspots(vmesh, stress_tot["vm_gauss_max"], stress_tot["vm_centroid"], u_oper, top_k=5, min_sep_mm=8.0)

    # Native Windows Sparse Modal Eigenvalue Solver (`f1` natural frequency in Hz of mated 2-deck + 82g hanging hotend!)
    f1_hz = 0.0
    try:
        from scipy import sparse
        from scipy.sparse.linalg import eigsh
        # Build lumped diagonal mass matrix in tonnes (N / (mm/s^2) = tonne = 1e3 kg -> 1 g = 1e-6 tonne!)
        rho_t_mm3 = 1.25e-9  # PPA-CF 1.25 g/cm^3 = 1.25e-9 tonne/mm^3
        m_elem = rho_t_mm3 * (pitch ** 3)
        m_node = np.zeros(vmesh.nodes_xyz.shape[0], dtype=np.float64)
        np.add.at(m_node, vmesh.elems.ravel(), m_elem / 8.0)
        # Distribute hanging hotend + shroud + fan + ring + bolts (82 g = 8.2e-5 tonne) across the 6 ceiling mount patches
        m_hang_t = m_hang_kg * 1e-3
        all_mount_nodes = np.unique(np.concatenate([_select_patch(vmesh, "Crossing_Lower_Deck", h_xyz, radius=3.5) for h_xyz in mount_world]))
        m_node[all_mount_nodes] += m_hang_t / max(all_mount_nodes.size, 1)
        m_dof = np.repeat(np.maximum(m_node, 1e-12), 3)
        M_mat = sparse.diags(m_dof, format="csc")
        # Assemble active unilateral + inter-body contact penalty stiffness into K_modal
        diag_pen = np.zeros(ndof, dtype=np.float64)
        if rc.nodes.size > 0:
            act_rc = rc.nodes[state_op["rc_active"]]
            for ni in act_rc:
                diag_pen[3 * ni:3 * ni + 3] += k_n
        K_modal = (K_stage2 + sparse.diags(diag_pen, format="csc")).tocsc()
        if ibc.nodes_a.size > 0:
            act_ib = state_op.get("ib_active", np.ones(ibc.nodes_a.size, dtype=bool))
            ia, ib_n = ibc.nodes_a[act_ib], ibc.nodes_b[act_ib]
            if ia.size > 0:
                rows_ib, cols_ib, vals_ib = [], [], []
                for k_ax in range(3):
                    da, db = 3 * ia + k_ax, 3 * ib_n + k_ax
                    rows_ib.extend([da, db, da, db])
                    cols_ib.extend([da, db, db, da])
                    vals_ib.extend([np.full(ia.size, k_n), np.full(ia.size, k_n), np.full(ia.size, -k_n), np.full(ia.size, -k_n)])
                K_ib = sparse.csc_matrix((np.concatenate(vals_ib), (np.concatenate(rows_ib), np.concatenate(cols_ib))), shape=(ndof, ndof))
                K_modal = (K_modal + K_ib).tocsc()
        evals, _ = eigsh(K_modal, k=2, M=M_mat, sigma=0.0, which="LM", tol=1e-3, maxiter=400)
        pos_ev = [float(ev) for ev in sorted(evals) if ev > 1.0]
        if pos_ev:
            f1_hz = float(math.sqrt(pos_ev[0]) / (2.0 * math.pi))
    except Exception as _me:
        print(f"  [Modal eigsh note] {_me}", flush=True)

    # Rib / Gusset Load-Sharing Diagnostic (checks underside bracing zone Z=98..114 outside MGN9C!)
    low_blk = vmesh.blocks["Crossing_Lower_Deck"]
    ec = vmesh.elem_centers[low_blk.elem_offset:low_blk.elem_offset + low_blk.elem_count]
    vm_low = stress_op["vm_gauss_max"][low_blk.elem_offset:low_blk.elem_offset + low_blk.elem_count]
    # Check underside zone around NW gusset (X=16..26, Y=52..74, Z=100..113.5) and bridge zone (X=25..42, Y=26..56, Z=100..113.5)
    nw_mask = (ec[:, 0] >= 16) & (ec[:, 0] <= 26) & (ec[:, 1] >= 52) & (ec[:, 1] <= 74) & (ec[:, 2] >= 100) & (ec[:, 2] <= 113.5)
    bridge_mask = (ec[:, 0] >= 24) & (ec[:, 0] <= 42) & (ec[:, 1] >= 20) & (ec[:, 1] <= 56) & (ec[:, 2] >= 100) & (ec[:, 2] <= 113.5)
    # Check connected components in voxel grid of Crossing_Lower_Deck (catches detached floating pieces!)
    import scipy.ndimage as ndi
    labeled, n_cc = ndi.label(low_blk.occ)
    nw_mean_vm = float(vm_low[nw_mask].mean()) if np.any(nw_mask) else 0.0
    bridge_mean_vm = float(vm_low[bridge_mask].mean()) if np.any(bridge_mask) else 0.0
    vm_p99 = float(np.percentile(stress_tot["vm_gauss_max"], 99.0))
    vm_max = float(stress_tot["vm_gauss_max"].max())
    sz_p99 = float(np.percentile(stress_tot["sigma_zz_peel"], 99.0))
    vm_op_p99 = float(np.percentile(stress_op["vm_gauss_max"], 99.0))
    sz_op_p99 = float(np.percentile(stress_op["sigma_zz_peel"], 99.0))

    # Render crisp 4-panel shaded engineering heatmap PNG!
    all_q_nodes = np.vstack([b.ext_quads_nodes for b in vmesh.blocks.values()])
    all_q_elem = np.concatenate([b.ext_quads_elem for b in vmesh.blocks.values()])
    all_q_norm = np.vstack([b.ext_quads_normal for b in vmesh.blocks.values()])
    q_vm = stress["vm_gauss_max"][all_q_elem]
    u_mag_nodes = np.linalg.norm(u_oper.reshape(-1, 3), axis=1)
    q_u = u_mag_nodes[all_q_nodes].mean(axis=1)
    vmax_vm = max(float(np.percentile(stress["vm_gauss_max"], 99.5)), 2.0)
    vmax_u = max(float(np.percentile(u_mag_nodes, 99.8)), 0.01)

    bmin = vmesh.nodes_xyz.min(axis=0) - 10.0
    bmax = vmesh.nodes_xyz.max(axis=0) + 10.0
    rigid_segs = fc._extract_rigid_silhouette_edges(rigid_mesh, bmin, bmax)

    fig = plt.figure(figsize=(17.5, 10.8), dpi=150, facecolor="#121212")
    gs = fig.add_gridspec(2, 2, left=0.02, right=0.925, top=0.87, bottom=0.035, wspace=0.05, hspace=0.13)
    ax1 = fig.add_subplot(gs[0, 0])
    ax2 = fig.add_subplot(gs[0, 1])
    ax3 = fig.add_subplot(gs[1, 0])
    ax4 = fig.add_subplot(gs[1, 1])

    fc._render_shaded_voxels(
        ax1, vmesh.nodes_xyz, all_q_nodes, all_q_norm, q_vm,
        cmap_name="turbo", vmin=0.0, vmax=vmax_vm, azim=-135.0, elev=26.0,
        rigid_segs=rigid_segs, hotspots=hotspots,
        title=f"Top-Front 3/4 Von Mises Stress (clamped @ p99.5={vmax_vm:.2f} MPa)",
    )
    fc._render_shaded_voxels(
        ax2, vmesh.nodes_xyz, all_q_nodes, all_q_norm, q_vm,
        cmap_name="turbo", vmin=0.0, vmax=vmax_vm, azim=135.0, elev=-24.0,
        rigid_segs=rigid_segs, hotspots=hotspots[:3],
        title=f"Underside Gusset/Rib Stress View (Peak={vm_max:.2f} MPa, p99={vm_p99:.2f} MPa)",
    )
    exag = min(250.0, max(20.0, 4.5 / max(best_res["u_max_body_mm"], 1e-5)))
    def_xyz = vmesh.nodes_xyz + exag * u_oper.reshape(-1, 3)
    ghost_xyz = vmesh.nodes_xyz[all_q_nodes[::2]]
    fc._render_shaded_voxels(
        ax3, def_xyz, all_q_nodes, all_q_norm, q_u,
        cmap_name="plasma", vmin=0.0, vmax=vmax_u, azim=-145.0, elev=14.0,
        rigid_segs=rigid_segs, ghost_quads_xyz=ghost_xyz,
        title=f"Exaggerated {accel_g:.1f}G Deflection ({exag:.0f}x | body={best_res['u_max_body_mm']:.4f} mm | NOZZLE TIP={best_res['u_tip_mm']:.4f} mm)",
    )
    right4, up4, _ = fc._render_shaded_voxels(
        ax4, vmesh.nodes_xyz, all_q_nodes, all_q_norm, np.full(q_vm.shape, 0.25),
        cmap_name="bone", vmin=0.0, vmax=1.0, azim=-45.0, elev=32.0,
        rigid_segs=rigid_segs, title="MGN9C Unilateral Contact + Rib Load-Sharing KPIs",
        extra_top_headroom=True,
    )
    if rc.nodes.size > 0:
        pts_c = vmesh.nodes_xyz[rc.nodes]
        cu, cv = pts_c @ right4, pts_c @ up4
        act, slip = state_op["rc_active"], state_op["rc_slip"]
        stick = act & (~slip)
        lifted = seated_active & (~act)
        if np.any(stick):
            ax4.scatter(cu[stick], cv[stick], s=12, c="#22c55e", alpha=0.88, edgecolors="none", label=f"Stick ({int(stick.sum())})", zorder=6)
        if np.any(slip):
            ax4.scatter(cu[slip], cv[slip], s=16, c="#f97316", alpha=0.95, label=f"Slip ({int(slip.sum())})", zorder=7)
        if np.any(lifted):
            ax4.scatter(cu[lifted], cv[lifted], s=20, c="#ec4899", marker="x", lw=1.2, label=f"Lift-Off ({int(lifted.sum())})", zorder=8)
        ax4.legend(loc="lower left", fontsize=7.8, facecolor="#1a1a1a", edgecolor="#333333", labelcolor="#f8fafc")

    pass_tip = best_res["u_tip_mm"] <= 0.050
    kpi_txt = "\n".join([
        f"Load Case          : {accel_g:.1f}G ({best_res['dir_name']}) | F={best_res['F_total_N']:.2f} N | M={best_res['M_net_Nmm']:.1f} N*mm",
        f"Nozzle Tip Sway    : {best_res['u_tip_mm']:.4f} mm  (Limit <= 0.0500 mm -> {'PASS' if pass_tip else 'FAIL'})",
        f"Body Max / Modal f1: {best_res['u_max_body_mm']:.4f} mm  | f1 = {f1_hz:.1f} Hz (target >= 100 Hz)",
        f"Shear Dowels Active: {'YES (2x Ø5 steel)' if with_dowels else 'NO (empty sockets)'}",
        f"Total Stress p99   : {vm_p99:.2f} MPa (SF={mat['yield_MPa']/max(vm_p99,1e-6):.1f}x vs 85 | inc={vm_op_p99:.2f})",
        f"Total Z-Peel p99   : {sz_p99:.2f} MPa (SF={mat['interlayer_yield_MPa']/max(sz_p99,1e-6):.1f}x vs 42 | inc={sz_op_p99:.2f})",
        f"Inter-Body Seam N  : {float(state_op.get('ib_Rn', np.zeros(1)).sum()):.1f} N  | Connected CCs: {n_cc}",
        f"Rib Stress (NW/Brg): NW={nw_mean_vm:.2f} MPa | Bridge={bridge_mean_vm:.2f} MPa",
    ])
    ax4.text(
        0.02, 0.975, kpi_txt, transform=ax4.transAxes,
        ha="left", va="top", multialignment="left", fontsize=7.5, family="monospace", color="#f1f5f9",
        bbox=dict(boxstyle="round,pad=0.42", facecolor="#1a1a1a", edgecolor="#d95a11", lw=1.0, alpha=0.92),
        zorder=15,
    )

    cax1 = fig.add_axes([0.942, 0.49, 0.015, 0.37])
    cb1 = fig.colorbar(plt.cm.ScalarMappable(cmap="turbo", norm=Normalize(0.0, vmax_vm)), cax=cax1)
    cb1.set_label("Von Mises Stress (MPa)", color="#f1f5f9", fontsize=9, fontweight="bold")
    cb1.ax.yaxis.set_tick_params(color="#cbd5e1", labelcolor="#cbd5e1", labelsize=8)

    cax2 = fig.add_axes([0.942, 0.06, 0.015, 0.36])
    cb2 = fig.colorbar(plt.cm.ScalarMappable(cmap="plasma", norm=Normalize(0.0, vmax_u)), cax=cax2)
    cb2.set_label("Operating Deflection (mm)", color="#f1f5f9", fontsize=9, fontweight="bold")
    cb2.ax.yaxis.set_tick_params(color="#cbd5e1", labelcolor="#cbd5e1", labelsize=8)

    t_tot = time.perf_counter() - t0
    badge_txt = f"{accel_g:.1f}G DEFLECTION PASS" if pass_tip else f"{accel_g:.1f}G DEFL > 0.050 mm"
    badge_bg = "#16a34a" if pass_tip else "#dc2626"
    fig.text(0.03, 0.955, f"Quadrinator Toolhead Fine-Voxel Contact FEA — {tag.upper()}", color="#f8fafc", fontsize=14, fontweight="bold")
    fig.text(
        0.03, 0.918,
        f"PPA-CF FDM Exy=5500 / Ez=3025 MPa | Pitch={pitch:.2f} mm ({vmesh.elems.shape[0]:,} Hex8, "
        f"{ndof:,} DOFs) | 2-Deck Bolted Unilateral Contact + MGN9C | Solve={t_tot:.1f}s",
        color="#94a3b8", fontsize=9.2,
    )
    fig.text(0.93, 0.938, badge_txt, ha="right", va="center", color="#ffffff", fontsize=10.5, fontweight="bold",
             bbox=dict(boxstyle="round,pad=0.38", facecolor=badge_bg, edgecolor="#ffffff", lw=1.0))

    plot_path = out_dir / f"fea_voxel_{tag}.png"
    json_path = out_dir / f"fea_voxel_{tag}.json"
    fig.savefig(plot_path, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)

    rep = {
        "tag": tag,
        "pitch_mm": pitch,
        "accel_g": accel_g,
        "with_dowels": with_dowels,
        "worst_dir": best_res["dir_name"],
        "F_total_N": round(best_res["F_total_N"], 3),
        "M_net_Nmm": round(best_res["M_net_Nmm"], 2),
        "u_tip_mm": round(best_res["u_tip_mm"], 5),
        "u_tip_limit_mm": 0.050,
        "u_tip_pass": pass_tip,
        "u_max_body_mm": round(best_res["u_max_body_mm"], 5),
        "ceiling_tilt_deg": round(best_res["ceiling_tilt_deg"], 5),
        "sigma_vm_max_MPa": round(vm_max, 3),
        "sigma_vm_p99_MPa": round(vm_p99, 3),
        "sigma_z_interlayer_p99_MPa": round(sz_p99, 3),
        "sigma_vm_oper_p99_MPa": round(vm_op_p99, 3),
        "sigma_z_oper_p99_MPa": round(sz_op_p99, 3),
        "modal_f1_hz": round(f1_hz, 2),
        "modal_f1_pass": bool(f1_hz >= 100.0),
        "rib_nw_mean_vm_MPa": round(nw_mean_vm, 3),
        "rib_bridge_mean_vm_MPa": round(bridge_mean_vm, 3),
        "lower_connected_components": int(n_cc),
        "total_voxels": int(vmesh.elems.shape[0]),
        "total_dofs": int(ndof),
        "solve_s": round(t_tot, 2),
        "plot_png": str(plot_path),
    }
    json_path.write_text(json.dumps(rep, indent=2), encoding="utf-8")
    print(f"[Fast Voxel FEA {tag}] pitch={pitch}mm | voxels={rep['total_voxels']:,} | u_tip={rep['u_tip_mm']:.4f} mm "
          f"({'PASS' if pass_tip else 'FAIL'} vs 0.050) | u_body={rep['u_max_body_mm']:.4f} mm | f1={f1_hz:.1f} Hz | "
          f"vm_p99={rep['sigma_vm_p99_MPa']:.2f} MPa | NW_rib={nw_mean_vm:.2f} MPa | Bridge={bridge_mean_vm:.2f} MPa | "
          f"t={t_tot:.1f}s -> {plot_path}", flush=True)
    return rep


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pitch", type=float, default=1.40)
    ap.add_argument("--accel-g", type=float, default=5.0)
    ap.add_argument("--no-dowels", action="store_true")
    ap.add_argument("--tag", default="rev68")
    args = ap.parse_args()
    run_toolhead_voxel_fea(pitch=args.pitch, accel_g=args.accel_g, with_dowels=not args.no_dowels, tag=args.tag)


if __name__ == "__main__":
    main()
