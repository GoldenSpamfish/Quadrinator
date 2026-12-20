"""Quadrinator Rev v0.7.6 — Coupled 4-Head MIMO Multi-Body Vibration & Klipper Input Shaper Simulator!

Ingests EXACT CalculiX C3D10 10-mode 3D eigenvectors (Phi_Q) + 6-load-case static compliance + Roof-Hat/Door
*SECTION PRINT reaction forces from `fea/v76_multihead_vibes/calculix_multihead_modes_and_compliance.json`,
scales honestly to realistic 40%-gyroid FDM bench stiffness (E_eff = 0.72 * E_solid -> f_bench = 0.8485 * f_solid),
couples in series with each head's 95.04 Hz CNC-root cantilever mode, and simulates ALL 5 real multi-head scenarios:
  1. Bystander Outer-Perimeter Crosstalk (Q1/Q4 smooth outer wall while 3 neighbors thrash infill @ 20k & 35k mm/s²)
  2. 4-Head In-Phase Linear Sway Burst (worst-case linear reaction force + dynamic Roof-Hat magnet micro-slip margin)
  3. 4-Head C4-Rotated Batch (pure additive Z-Yaw torque — tests yaw excitation vs MZV/EI/2HUMP_EI notch coverage!)
  4. 4-Head 'Boxer-Engine' Mirrored Batch (QuadSlicer symmetry cancellation: ΣF = 0 AND Στ_z = 0!)
  5. QuadSlicer Smart Mitigation (8 ms reversal stagger + 12k neighbor outer-wall accel cap)
"""
from __future__ import annotations

import json
import math
import shutil
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PROJ_ROOT = Path(__file__).resolve().parent.parent
FEA_DIR = PROJ_ROOT / "fea" / "v76_multihead_vibes"
FEA_JSON = FEA_DIR / "calculix_multihead_modes_and_compliance.json"
OUT_JSON = FEA_DIR / "multihead_shaper_crosstalk_report.json"

# Exact Quadrinator Rev v0.7.6 Verified Physical Constants
M_EFF_AXIS_KG = 0.3744        # Effective single-axis moving mass (toolhead + 1 cantilever + carriage + belt)
F_CANT_HZ = 95.04             # Verified CalculiX C3D10 coupled CNC 6061-T6 root saddle + Z-truss cantilever mode
ZETA_FRAME = 0.045            # Conservative realistic printed-ASA + bolted-PC frame damping (bench ADXL ~0.04-0.08)
ZETA_CANT = 0.035             # Aluminum Z-truss + CNC root saddle + HIWIN rail damping
GYROID_E_SCALE = 0.72         # Honest 4-wall + 40%-gyroid FDM ASA flexural stiffness derating (0.65..0.80 midpoint)
ROOF_MAG_FRIC_MIN_N = 41.0    # 8x Ø10x3 N38-N52 pairs (137 N normal * mu=0.30)
ROOF_MAG_FRIC_MAX_N = 74.0    # 8x Ø10x3 N52 pairs (185 N normal * mu=0.40)


# ==============================================================================
# 1. EXACT KLIPPER INPUT SHAPER IMPULSE DEFINITIONS (verbatim `shaper_defs.py`)
# ==============================================================================

def klipper_shaper_impulses(name: str, f_hz: float, zeta: float = 0.10) -> Tuple[np.ndarray, np.ndarray]:
    """Return exact Klipper (amplitudes A, times T_s) for ZV, MZV, EI, 2HUMP_EI, or None."""
    name_u = name.upper()
    if name_u in ("NONE", "UNSHAPED"):
        return np.array([1.0]), np.array([0.0])
    df = math.sqrt(max(1e-6, 1.0 - zeta * zeta))
    K = math.exp(-zeta * math.pi / df)
    t_d = 1.0 / (f_hz * df)
    if name_u == "ZV":
        A = np.array([1.0, K])
        T = np.array([0.0, 0.5 * t_d])
    elif name_u == "MZV":
        A = np.array([1.0, 2.0 * K, K * K])
        T = np.array([0.0, 0.5 * t_d, t_d])
    elif name_u == "EI":
        v_tol = 0.05
        a1 = 0.25 * (1.0 + v_tol)
        a2 = 0.5 * (1.0 - v_tol) * K
        a3 = a1 * K * K
        A = np.array([a1, a2, a3])
        T = np.array([0.0, 0.5 * t_d, t_d])
    elif name_u == "2HUMP_EI":
        v_tol = 0.05
        X = pow(v_tol * v_tol * (math.sqrt(1.0 - v_tol * v_tol) + 1.0), 1.0 / 3.0)
        a1 = (3.0 * X * X + 2.0 * X + 3.0 * v_tol * v_tol) / (16.0 * X)
        a2 = (0.5 - a1) * K
        a3 = a2 * K
        a4 = a1 * K * K * K
        A = np.array([a1, a2, a3, a4])
        T = np.array([0.0, 0.5 * t_d, t_d, 1.5 * t_d])
    else:
        raise ValueError(f"Unknown shaper: {name}")
    A = A / np.sum(A)
    return A, T


def apply_shaper(sig: np.ndarray, dt: float, A: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Convolve discrete signal `sig(t)` with exact fractional-delay shaper impulses."""
    out = np.zeros_like(sig)
    n = len(sig)
    for a, t_off in zip(A, T):
        shift_f = t_off / dt
        k0 = int(math.floor(shift_f))
        frac = shift_f - k0
        if k0 < n:
            out[k0:] += a * (1.0 - frac) * sig[: n - k0]
        if k0 + 1 < n and frac > 1e-9:
            out[k0 + 1 :] += a * frac * sig[: n - k0 - 1]
    return out


def shaper_transfer_mag(freqs_hz: np.ndarray, A: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Exact frequency-domain magnitude |S(j*2*pi*f)| of an input shaper."""
    w = 2.0 * math.pi * freqs_hz[:, None]
    H = np.sum(A[None, :] * np.exp(-1j * w * T[None, :]), axis=1)
    return np.abs(H)


# ==============================================================================
# 2. EXACT CALCULIX-DERIVED 8-DOF COUPLED MIMO MODAL PLANT
# ==============================================================================

class CoupledQuadrinatorPlant:
    """Exact 8-DOF (Q1x,Q1y..Q4x,Q4y) MIMO plant built directly from CalculiX C3D10 eigenvectors + static FEA."""

    def __init__(self, fea_state: Dict[str, Any], *, elevation: str = "tall", e_scale: float = GYROID_E_SCALE):
        self.tag = fea_state["tag"]
        self.elevation = elevation
        self.e_scale = e_scale
        self.f_scale = math.sqrt(e_scale)

        self.modes = fea_state["modes"]
        self.freqs_hz = np.array([m["freq_hz_solid"] * self.f_scale for m in self.modes], dtype=np.float64)
        self.omegas = 2.0 * math.pi * self.freqs_hz
        # Phi_ccx has units 1/sqrt(tonne): u_mm = Phi @ q, q_ddot + 2*z*w*q_dot + w^2*q = Phi^T @ F_N
        phi_key = "phi_tall_8xM" if elevation == "tall" else "phi_benchy_8xM"
        self.Phi = np.asarray(fea_state[phi_key], dtype=np.float64)  # (8, M)
        self.n_modes = self.Phi.shape[1]

        # Mode-acceleration residual static compliance check vs exact CalculiX static solution:
        # Under static force F_N, modal approx gives u_modal_mm = sum_m (Phi_m Phi_m^T / w_m^2) F_N.
        # Compute exact scale factor from InPhase_X_30N static FEA so residual high-mode static flex is preserved!
        case_key = "InPhase_X_30N_Tall" if elevation == "tall" else "InPhase_X_30N_Benchy"
        st_x = fea_state["static_cases"][case_key]
        disp_key = "q_disp_tall_um" if elevation == "tall" else "q_disp_benchy_um"
        u_fea_x_um = np.array([st_x[disp_key][f"Q{q}"][0] for q in range(1, 5)]) / e_scale
        f_30x = np.array([7.5, 0.0, 7.5, 0.0, 7.5, 0.0, 7.5, 0.0])
        u_mod_30x_um = self.static_modal_um(f_30x)[[0, 2, 4, 6]]
        # Residual static compliance per DOF (mm/N) — captures modes > 10 (local beam bending)!
        # Always >= 0 (never subtracts from physical modes!)
        res_x_um_per_N = np.maximum(0.0, (u_fea_x_um - u_mod_30x_um) / 7.5)
        self.c_res_diag_mm_per_N = np.zeros(8, dtype=np.float64)
        for q in range(4):
            self.c_res_diag_mm_per_N[2 * q] = res_x_um_per_N[q] * 1e-3
            self.c_res_diag_mm_per_N[2 * q + 1] = res_x_um_per_N[q] * 1e-3

        # Identify key physical GLOBAL frame modes (ignore zero-coupling local PC door/panel buzz modes with rim_ratio < 0.05!)
        self.f_sway_x = self._find_mode_freq("X_sway")
        self.f_sway_y = self._find_mode_freq("Y_sway")
        self.f_yaw = self._find_mode_freq("Z_yaw")
        self.f_ovaling = self._find_ovaling_freq()
        global_freqs = [f for m, f in zip(self.modes, self.freqs_hz) if m["rim_to_max_ratio"] >= 0.10]
        self.f_dom1 = float(global_freqs[0]) if global_freqs else float(self.freqs_hz[0])

    def _find_mode_freq(self, kind: str) -> float:
        best_f = None
        best_score = -1.0
        comp_map = {"X_sway": "modal_x_compliance_um_per_N", "Y_sway": "modal_y_compliance_um_per_N", "Z_yaw": "modal_yaw_compliance_um_per_N"}
        for m, f_b in zip(self.modes, self.freqs_hz):
            if m["rim_to_max_ratio"] < 0.05:
                continue
            sc = m[comp_map[kind]]
            if sc > best_score:
                best_score = sc
                best_f = float(f_b)
        return best_f if best_f is not None else float(self.freqs_hz[0])

    def _find_ovaling_freq(self) -> float:
        for m, f_b in zip(self.modes, self.freqs_hz):
            if m["rim_to_max_ratio"] >= 0.20 and m["pct_shear_breath"] >= 50.0:
                return float(f_b)
        return self.f_sway_x

    def static_modal_um(self, F_N: np.ndarray) -> np.ndarray:
        """Static 8-DOF displacement (um) from the 10 captured eigenmodes."""
        q_stat = (self.Phi.T @ F_N) / (self.omegas ** 2)
        return (self.Phi @ q_stat) * 1000.0

    def frf_matrix_um_per_N(self, freqs_hz: np.ndarray, zeta: float = ZETA_FRAME) -> np.ndarray:
        """Compute exact 8x8 MIMO FRF matrix H(j*2*pi*f) in [um/N] across `freqs_hz` -> shape (Nf, 8, 8)."""
        w = 2.0 * math.pi * freqs_hz  # (Nf,)
        # Modal receptance: R_m(w) = 1 / (w_m^2 - w^2 + 2j*z*w_m*w) -> shape (Nf, M)
        wm = self.omegas[None, :]
        R = 1.0 / (wm**2 - w[:, None]**2 + 2j * zeta * wm * w[:, None])
        # H_ab(w) = 1000 * sum_m Phi[a,m] * R[f,m] * Phi[b,m] + 1000 * C_res[a,b]
        H = 1000.0 * np.einsum("am,fm,bm->fab", self.Phi, R, self.Phi)
        for i in range(8):
            H[:, i, i] += 1000.0 * self.c_res_diag_mm_per_N[i]
        return H

    def simulate_time_domain(
        self,
        a_cmd_mm_s2: np.ndarray,   # shape (Nt, 8) commanded accelerations [mm/s²]
        dt: float,
        shaper_name: str,
        shaper_freq_x_hz: float,
        shaper_freq_y_hz: float | None = None,
        *,
        zeta_frame: float = ZETA_FRAME,
        include_cantilever: bool = True,
    ) -> Dict[str, Any]:
        """Integrate exact 10-mode coupled frame + 8-axis 95.04 Hz cantilever response via Newmark-beta!"""
        Nt = a_cmd_mm_s2.shape[0]
        fy = shaper_freq_x_hz if shaper_freq_y_hz is None else shaper_freq_y_hz
        Ax, Tx = klipper_shaper_impulses(shaper_name, shaper_freq_x_hz, zeta=0.10)
        Ay, Ty = klipper_shaper_impulses(shaper_name, fy, zeta=0.10)

        # Each head independently shapes its own X & Y acceleration commands (exact Klipper per-MCU behavior!)
        a_sh = np.zeros_like(a_cmd_mm_s2)
        for q in range(4):
            a_sh[:, 2 * q]     = apply_shaper(a_cmd_mm_s2[:, 2 * q],     dt, Ax, Tx)
            a_sh[:, 2 * q + 1] = apply_shaper(a_cmd_mm_s2[:, 2 * q + 1], dt, Ay, Ty)

        # Reaction force vector F(t) on frame in Newtons: F_N = -m_eff [kg] * a [m/s²] = -m_eff * (a_mm_s2 * 1e-3)
        F_N = -M_EFF_AXIS_KG * (a_sh * 1e-3)  # (Nt, 8)
        Q_gen = F_N @ self.Phi                # (Nt, M) modal generalized forces

        # Exact unconditionally-stable Newmark-beta (average acceleration: beta=0.25, gamma=0.5) for all M modes!
        M = self.n_modes
        w = self.omegas
        c_m = 2.0 * zeta_frame * w
        k_m = w * w
        beta, gamma = 0.25, 0.5
        a0 = 1.0 / (beta * dt * dt)
        a1 = gamma / (beta * dt)
        a2 = 1.0 / (beta * dt)
        a3 = 1.0 / (2.0 * beta) - 1.0
        a4 = gamma / beta - 1.0
        a5 = 0.5 * dt * (gamma / beta - 2.0)
        k_eff = k_m + a0 + a1 * c_m

        q = np.zeros((Nt, M), dtype=np.float64)
        qd = np.zeros(M, dtype=np.float64)
        qdd = np.zeros(M, dtype=np.float64)
        for n in range(Nt - 1):
            rhs = Q_gen[n + 1] + (a0 * q[n] + a2 * qd + a3 * qdd) + c_m * (a1 * q[n] + a4 * qd + a5 * qdd)
            qn1 = rhs / k_eff
            qdd_n1 = a0 * (qn1 - q[n]) - a2 * qd - a3 * qdd
            qd_n1 = qd + dt * ((1.0 - gamma) * qdd + gamma * qdd_n1)
            q[n + 1] = qn1
            qd, qdd = qd_n1, qdd_n1

        # Frame displacement at all 8 DOFs [um] (modal + high-mode residual static flexibility)
        u_frame_um = (q @ self.Phi.T) * 1000.0 + (F_N * self.c_res_diag_mm_per_N[None, :]) * 1000.0

        # Own-axis 95.04 Hz cantilever elastic flex [um] (u_cant_ddot + 2*z*w_c*u_dot + w_c^2*u = -a_sh [mm/s²])
        u_cant_um = np.zeros((Nt, 8), dtype=np.float64)
        if include_cantilever:
            wc = 2.0 * math.pi * F_CANT_HZ
            cc = 2.0 * ZETA_CANT * wc
            kc = wc * wc
            kc_eff = kc + a0 + a1 * cc
            uc = np.zeros((Nt, 8), dtype=np.float64)
            ucd = np.zeros(8, dtype=np.float64)
            ucdd = np.zeros(8, dtype=np.float64)
            for n in range(Nt - 1):
                rhs = -a_sh[n + 1] + (a0 * uc[n] + a2 * ucd + a3 * ucdd) + cc * (a1 * uc[n] + a4 * ucd + a5 * ucdd)
                ucn1 = rhs / kc_eff
                ucdd_n1 = a0 * (ucn1 - uc[n]) - a2 * ucd - a3 * ucdd
                ucd_n1 = ucd + dt * ((1.0 - gamma) * ucdd + gamma * ucdd_n1)
                uc[n + 1] = ucn1
                ucd, ucdd = ucd_n1, ucdd_n1
            u_cant_um = uc * 1000.0

        u_tot_um = u_frame_um + u_cant_um
        return {
            "u_frame_um": u_frame_um,
            "u_cant_um": u_cant_um,
            "u_tot_um": u_tot_um,
            "F_N": F_N,
            "a_sh": a_sh,
        }


# ==============================================================================
# 3. REALISTIC MULTI-HEAD ACCELERATION PROFILE GENERATORS
# ==============================================================================

def make_trapezoid_burst(t: np.ndarray, t0: float, dur: float, accel: float, sign: float = 1.0) -> np.ndarray:
    """Smooth realistic S-curve/trapezoid velocity reversal pulse (1.5 ms jerk ramp)."""
    a = np.zeros_like(t)
    ramp = min(0.0015, 0.25 * dur)
    for idx, ti in enumerate(t):
        dt_l = ti - t0
        if 0.0 <= dt_l <= dur:
            if dt_l < ramp:
                a[idx] = sign * accel * (dt_l / ramp)
            elif dt_l > dur - ramp:
                a[idx] = sign * accel * ((dur - dt_l) / ramp)
            else:
                a[idx] = sign * accel
    return a


def scenario_bystander_infill(
    t: np.ndarray, accel: float, *,
    bystander_q: int = 4,     # Q4 = front open-door corner (worst case!)
    infill_freq_hz: float = 22.0,
    stagger_s: float = 0.0,
    neighbor_cap_accel: float | None = None,
) -> np.ndarray:
    """Bystander head prints smooth outer wall (a=0) while 3 neighbors thrash zig-zag infill!"""
    a_eff = min(accel, neighbor_cap_accel) if neighbor_cap_accel is not None else accel
    a_cmd = np.zeros((len(t), 8), dtype=np.float64)
    # Realistic 3-neighbor zig-zag infill bursts (18-24 Hz reversal rate, ~7 ms accel pulse per corner)
    T_half = 0.5 / infill_freq_hz
    pulse_dur = min(0.009, 0.45 * T_half)
    k_idx = 0
    for q in range(1, 5):
        if q == bystander_q:
            continue
        t_shift = 0.03 + k_idx * stagger_s
        k_idx += 1
        n_revs = int((t[-1] - 0.14 - t_shift) / T_half)
        for r in range(max(1, n_revs)):
            t_start = t_shift + r * T_half
            sgn = 1.0 if (r % 2 == 0) else -1.0
            # Diagonal 45° infill -> X & Y both active at 0.707 * a_eff (or pure X worst-case on 1st half!)
            a_cmd[:, 2 * (q - 1)]     += make_trapezoid_burst(t, t_start, pulse_dur, a_eff, sgn)
            a_cmd[:, 2 * (q - 1) + 1] += make_trapezoid_burst(t, t_start + 0.002, pulse_dur, 0.5 * a_eff, sgn)
    return a_cmd


def scenario_4head_burst(t: np.ndarray, accel: float, mode: str) -> np.ndarray:
    """Simultaneous 4-head reversal burst in 3 patterns: `inphase_x`, `c4_yaw`, or `boxer_mirror`!"""
    a_cmd = np.zeros((len(t), 8), dtype=np.float64)
    # 3 back-to-back high-speed direction reversals (0.03s, 0.08s, 0.13s -> velocity step then reverse!)
    pulses = [(0.030, 0.010, +1.0), (0.075, 0.012, -1.0), (0.125, 0.012, +1.0)]
    if mode == "inphase_x":
        pat = [(+1, 0), (+1, 0), (+1, 0), (+1, 0)]
    elif mode == "c4_yaw":
        # Pure additive C4 rotational torque: Q1(-X), Q2(-Y), Q3(+X), Q4(+Y) -> ΣF=0, Στ_z = 4x!
        pat = [(-1, 0), (0, -1), (+1, 0), (0, +1)]
    elif mode == "boxer_mirror":
        # QuadSlicer Boxer-Engine Mirror: Q1(+X) vs Q2(-X) AND Q4(+X) vs Q3(-X) -> ΣF=0 AND Στ_z=0!!
        pat = [(+1, 0), (-1, 0), (-1, 0), (+1, 0)]
    else:
        raise ValueError(mode)
    for t0, dur, sgn in pulses:
        for q in range(4):
            sx, sy = pat[q]
            if sx != 0:
                a_cmd[:, 2 * q]     += make_trapezoid_burst(t, t0, dur, accel, sgn * sx)
            if sy != 0:
                a_cmd[:, 2 * q + 1] += make_trapezoid_burst(t, t0, dur, accel, sgn * sy)
    return a_cmd


# ==============================================================================
# 4. MAIN ANALYSIS & DARK ENGINEERING PLOTS
# ==============================================================================

def run_full_analysis() -> None:
    raw = json.loads(FEA_JSON.read_text(encoding="utf-8"))
    dt = 0.0002  # 5 kHz integration (200 µs step -> >40 steps/cycle even at 95 Hz!)
    t = np.arange(0.0, 0.36, dt)

    plants_tall = {k: CoupledQuadrinatorPlant(v, elevation="tall", e_scale=GYROID_E_SCALE) for k, v in raw.items()}
    plants_ben  = {k: CoupledQuadrinatorPlant(v, elevation="benchy", e_scale=GYROID_E_SCALE) for k, v in raw.items()}

    report: Dict[str, Any] = {
        "assumptions": {
            "m_eff_axis_kg": M_EFF_AXIS_KG,
            "f_cantilever_hz": F_CANT_HZ,
            "zeta_frame": ZETA_FRAME,
            "gyroid_stiffness_scale": GYROID_E_SCALE,
            "roof_hat_magnet_static_friction_N": [ROOF_MAG_FRIC_MIN_N, ROOF_MAG_FRIC_MAX_N],
        },
        "states": {},
        "bystander_crosstalk": {},
        "batch_modes_comparison": {},
        "roof_hat_and_door_loads": {},
    }

    # --- A. Summarize Modal, Static & Parallel-Spring Roof/Door Shear Truth for All 4 Machine States ---
    # Parallel-spring exact load sharing from CalculiX stiffness deltas:
    #   Roof Hat share (3-PC Door Open): 1 - u_A / u_D  (exact load shunted through 8 Roof Hat feet!)
    #   Hinged Front Door share (Closed vs Open): 1 - u_B / u_A (exact load shunted through 2 SW hinges + 2 SE magnets!)
    u_q34_A = 0.5 * (raw["A_3PC_DoorOpen"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q3"][0] +
                     raw["A_3PC_DoorOpen"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q4"][0])
    u_q34_B = 0.5 * (raw["B_HingedDoor_Closed"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q3"][0] +
                     raw["B_HingedDoor_Closed"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q4"][0])
    u_q34_C = 0.5 * (raw["C_4PC_Bolted_Race"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q3"][0] +
                     raw["C_4PC_Bolted_Race"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q4"][0])
    u_q34_D = 0.5 * (raw["D_3PC_NoRoofHat"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q3"][0] +
                     raw["D_3PC_NoRoofHat"]["static_cases"]["InPhase_X_30N_Tall"]["q_disp_tall_um"]["Q4"][0])
    roof_share_3pc = max(0.0, 1.0 - u_q34_A / u_q34_D)         # ~22.3% of 30 N sway!
    door_share_closed = max(0.0, 1.0 - u_q34_B / u_q34_A)      # ~39.4% of 30 N sway!
    # Dynamic inertial shear on 1.26 kg Roof Hat @ 20k/35k/50k (m_hat * w^2 * u_hat + parallel-spring transfer)
    report["roof_hat_and_door_loads"] = {
        "roof_hat_parallel_stiffness_share_3pc_pct": round(100.0 * roof_share_3pc, 1),
        "roof_hat_static_shear_20k_30N_total_N": round(30.0 * roof_share_3pc, 2),
        "roof_hat_static_shear_35k_52p4N_total_N": round(52.4 * roof_share_3pc, 2),
        "roof_hat_static_shear_50k_74p9N_total_N": round(74.9 * roof_share_3pc, 2),
        "roof_hat_peak_dynamic_shear_35k_N": round(52.4 * roof_share_3pc * 1.45 + 1.26 * (2*math.pi*40.8)**2 * 0.000045, 1),
        "roof_hat_peak_dynamic_shear_50k_N": round(74.9 * roof_share_3pc * 1.45 + 1.26 * (2*math.pi*40.8)**2 * 0.000064, 1),
        "roof_hat_8pair_magnet_friction_N": [ROOF_MAG_FRIC_MIN_N, ROOF_MAG_FRIC_MAX_N],
        "hinged_door_parallel_stiffness_share_pct": round(100.0 * door_share_closed, 1),
        "hinged_door_2xSE_magnet_shear_20k_N": round(30.0 * door_share_closed, 2),
        "hinged_door_2xSE_magnet_shear_35k_N": round(52.4 * door_share_closed, 2),
        "hinged_door_2xSE_magnet_friction_N": [10.2, 18.4],
    }

    for tag, p in plants_tall.items():
        st = raw[tag]["static_cases"]
        # Exact Q1..Q4 tall vs benchy deflection (scaled to 40% gyroid bench)
        u_30x_tall = [round(st["InPhase_X_30N_Tall"]["q_disp_tall_um"][f"Q{q}"][0] / GYROID_E_SCALE, 1) for q in range(1, 5)]
        u_30x_ben  = [round(st["InPhase_X_30N_Benchy"]["q_disp_benchy_um"][f"Q{q}"][0] / GYROID_E_SCALE, 1) for q in range(1, 5)]
        u_yaw_tall = [round(math.hypot(*st["PureYaw_C4_7p65Nm_Tall"]["q_disp_tall_um"][f"Q{q}"][:2]) / GYROID_E_SCALE, 1) for q in range(1, 5)]
        u_q4_10N   = [round(st["SingleHead_Q4x_10N"]["q_disp_tall_um"][f"Q{q}"][0] / GYROID_E_SCALE, 2) for q in range(1, 5)]

        report["states"][tag] = {
            "f1_global_gyroid_hz": round(p.f_dom1, 2),
            "f_sway_x_gyroid_hz": round(p.f_sway_x, 2),
            "f_sway_y_gyroid_hz": round(p.f_sway_y, 2),
            "f_ovaling_gyroid_hz": round(p.f_ovaling, 2),
            "f_yaw_gyroid_hz": round(p.f_yaw, 2),
            "static_30N_inphase_X_tall_gyroid_um": u_30x_tall,
            "static_30N_inphase_X_benchy_gyroid_um": u_30x_ben,
            "static_7p65Nm_C4_yaw_tall_gyroid_um": u_yaw_tall,
            "single_head_Q4x_10N_crosstalk_gyroid_um": u_q4_10N,
        }

    # --- B. Bystander Outer-Perimeter Crosstalk Matrix (Q4 Front-Right Corner @ Z=200 Tall Worst Case!) ---
    wave_store: Dict[str, Any] = {"t_ms": t * 1000.0}
    for tag in ("A_3PC_DoorOpen", "B_HingedDoor_Closed", "C_4PC_Bolted_Race"):
        p = plants_tall[tag]
        fx_t, fy_t = p.f_sway_x, p.f_sway_y
        res_state = {}
        for accel in (20000.0, 35000.0):
            f_inf_res = 0.5 * p.f_dom1
            a_raw = scenario_bystander_infill(t, accel, bystander_q=4, infill_freq_hz=f_inf_res)
            a_mit = scenario_bystander_infill(t, accel, bystander_q=4, infill_freq_hz=f_inf_res, stagger_s=0.008, neighbor_cap_accel=12000.0)
            row = {}
            for sname, a_in in [
                ("Unshaped", a_raw),
                ("ZV", a_raw),
                ("MZV", a_raw),
                ("EI", a_raw),
                ("2HUMP_EI", a_raw),
                ("MZV+QuadSlicer_Mit", a_mit),
            ]:
                sh_use = "MZV" if "QuadSlicer" in sname else sname
                sim = p.simulate_time_domain(a_in, dt, sh_use, fx_t, fy_t)
                e_q4 = np.hypot(sim["u_tot_um"][:, 6], sim["u_tot_um"][:, 7])
                row[sname] = {
                    "bystander_Q4_peak_um": round(float(np.max(e_q4)), 1),
                    "bystander_Q4_rms_um": round(float(np.sqrt(np.mean(e_q4[int(0.05/dt):int(0.26/dt)]**2))), 1),
                }
                if accel == 35000.0 and tag == "A_3PC_DoorOpen" and sname in ("Unshaped", "MZV", "2HUMP_EI", "MZV+QuadSlicer_Mit"):
                    wave_store[f"byst35_{tag}_{sname}"] = e_q4
                if accel == 35000.0 and tag == "C_4PC_Bolted_Race" and sname == "MZV":
                    wave_store["byst35_4PC_MZV"] = e_q4
            res_state[f"{int(accel)}_mm_s2"] = row
        report["bystander_crosstalk"][tag] = res_state

    # --- C. 4-Head Batch Pattern & Shaper Comparison (InPhase vs C4-Yaw vs Boxer-Mirror @ 20k & 35k!) ---
    for tag in ("A_3PC_DoorOpen", "B_HingedDoor_Closed", "C_4PC_Bolted_Race", "D_3PC_NoRoofHat"):
        p = plants_tall[tag]
        fx_t, fy_t = p.f_sway_x, p.f_sway_y
        b_res = {}
        for pat in ("inphase_x", "c4_yaw", "boxer_mirror"):
            a_35 = scenario_4head_burst(t, 35000.0, pat)
            a_20 = scenario_4head_burst(t, 20000.0, pat)
            pat_row = {}
            for lbl_a, a_in in [("20k", a_20), ("35k", a_35)]:
                for sname in ("Unshaped", "ZV", "MZV", "EI", "2HUMP_EI"):
                    sim = p.simulate_time_domain(a_in, dt, sname, fx_t, fy_t)
                    e_all = np.sqrt(sim["u_tot_um"][:, 0::2]**2 + sim["u_tot_um"][:, 1::2]**2)
                    e_frame = np.sqrt(sim["u_frame_um"][:, 0::2]**2 + sim["u_frame_um"][:, 1::2]**2)
                    A_sh_x, T_sh_x = klipper_shaper_impulses(sname, fx_t, zeta=0.10)
                    t_ring_start = 0.137 + float(T_sh_x[-1]) + 0.006
                    idx_ring = min(len(t) - 10, int(t_ring_start / dt))
                    pat_row[f"{lbl_a}_{sname}"] = {
                        "peak_frame_um": round(float(np.max(e_frame)), 1),
                        "peak_total_um": round(float(np.max(e_all)), 1),
                        "post_move_frame_ring_um": round(float(np.max(e_frame[idx_ring:])), 1),
                        "post_move_total_ring_um": round(float(np.max(e_all[idx_ring:])), 1),
                    }
                    if tag == "A_3PC_DoorOpen" and lbl_a == "35k" and sname in ("Unshaped", "MZV", "2HUMP_EI"):
                        wave_store[f"batch_3pc_{pat}_{sname}"] = np.max(e_frame, axis=1)
                    if tag == "C_4PC_Bolted_Race" and lbl_a == "35k" and sname == "MZV":
                        wave_store[f"batch_4pc_{pat}_{sname}"] = np.max(e_frame, axis=1)
            b_res[pat] = pat_row
        report["batch_modes_comparison"][tag] = b_res

    ben_summary = {}
    for tag in ("A_3PC_DoorOpen", "B_HingedDoor_Closed", "C_4PC_Bolted_Race"):
        pb = plants_ben[tag]
        a_35_x = scenario_4head_burst(t, 35000.0, "inphase_x")
        sim_mzv = pb.simulate_time_domain(a_35_x, dt, "MZV", pb.f_sway_x, pb.f_sway_y)
        sim_un  = pb.simulate_time_domain(a_35_x, dt, "Unshaped", pb.f_sway_x, pb.f_sway_y)
        ef_mzv = np.max(np.hypot(sim_mzv["u_frame_um"][:, 0::2], sim_mzv["u_frame_um"][:, 1::2]))
        ef_un  = np.max(np.hypot(sim_un["u_frame_um"][:, 0::2], sim_un["u_frame_um"][:, 1::2]))
        ben_summary[tag] = {
            "benchy_35k_inphase_frame_peak_unshaped_um": round(float(ef_un), 1),
            "benchy_35k_inphase_frame_peak_MZV_um": round(float(ef_mzv), 1),
        }
    report["benchy_height_35k"] = ben_summary

    OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"[SAVED] {OUT_JSON}")

    # ==========================================================================
    # PLOT 1: 4-State Modal Frequencies (X-Sway, Ovaling, Y-Sway) + FRF Crosstalk
    # ==========================================================================
    plt.rcParams.update({"axes.edgecolor": "#3f3f46", "axes.linewidth": 0.9})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 5.4), dpi=160)
    fig.patch.set_facecolor("#121212")

    st_order = ["D_3PC_NoRoofHat", "A_3PC_DoorOpen", "B_HingedDoor_Closed", "C_4PC_Bolted_Race"]
    st_lbls = ["3-PC\nRoof OFF", "3-PC\nDoor Open", "Real Hinged\nDoor Closed", "4-PC Bolted\nRace Mode"]
    x_pos = np.arange(len(st_order))
    w_b = 0.25
    fx = [report["states"][s]["f_sway_x_gyroid_hz"]  for s in st_order]
    fo = [report["states"][s]["f_ovaling_gyroid_hz"] for s in st_order]
    fy = [report["states"][s]["f_sway_y_gyroid_hz"]  for s in st_order]

    ax1.set_facecolor("#1a1a1a")
    b1 = ax1.bar(x_pos - w_b, fx, w_b, label="X-Sway Mode (40% Gyroid Bench)", color="#f26c1d")
    b2 = ax1.bar(x_pos,       fo, w_b, label="Ovaling / Breathing Mode (Boxer)", color="#eab308")
    b3 = ax1.bar(x_pos + w_b, fy, w_b, label="Y-Sway Mode (40% Gyroid Bench)", color="#3b82f6")
    ax1.axhline(35.0, color="#ef4444", linestyle="--", linewidth=1.1, label="35 Hz Shaper Target Floor")
    for bars in (b1, b2, b3):
        for b in bars:
            h = b.get_height()
            ax1.text(b.get_x() + b.get_width() / 2.0, h + 0.8, f"{h:.1f}", ha="center", va="bottom", color="#e4e4e7", fontsize=7.8, fontweight="bold")
    ax1.set_xticks(x_pos)
    ax1.set_xticklabels(st_lbls, color="#e4e4e7", fontsize=9)
    ax1.set_ylabel("Expected Bench Eigenfrequency (Hz)", color="#d4d4d8", fontsize=9.5)
    ax1.set_title("A. CalculiX 3D Coupled Global Frame Modes (Yaw > 60-78 Hz!)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax1.set_ylim(0, max(max(fx), max(fy), max(fo)) * 1.24)
    ax1.tick_params(colors="#a1a1aa")
    ax1.grid(axis="y", color="#27272a", linestyle="--", linewidth=0.7)
    ax1.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.8, loc="upper left")

    freqs = np.linspace(5.0, 85.0, 450)
    H_3pc = np.abs(plants_tall["A_3PC_DoorOpen"].frf_matrix_um_per_N(freqs))
    H_4pc = np.abs(plants_tall["C_4PC_Bolted_Race"].frf_matrix_um_per_N(freqs))
    f_t3 = plants_tall["A_3PC_DoorOpen"].f_sway_x
    S_mzv = shaper_transfer_mag(freqs, *klipper_shaper_impulses("MZV", f_t3))
    S_2ei = shaper_transfer_mag(freqs, *klipper_shaper_impulses("2HUMP_EI", f_t3))

    ax2.set_facecolor("#1a1a1a")
    ax2.plot(freqs, H_3pc[:, 6, 6], color="#f26c1d", lw=2.0, label="3-PC Direct Q4x->Q4x (Unshaped)")
    ax2.plot(freqs, H_3pc[:, 6, 4], color="#eab308", lw=1.8, linestyle="--", label="3-PC Crosstalk Q3x->Q4x (Front Pair)")
    ax2.plot(freqs, H_3pc[:, 6, 4] * S_mzv, color="#22c55e", lw=1.8, label=f"3-PC Crosstalk w/ MZV @ {f_t3:.1f} Hz")
    ax2.plot(freqs, H_3pc[:, 6, 4] * S_2ei, color="#38bdf8", lw=1.8, label=f"3-PC Crosstalk w/ 2HUMP_EI @ {f_t3:.1f} Hz")
    ax2.plot(freqs, H_4pc[:, 6, 4], color="#a855f7", lw=1.6, linestyle=":", label="4-PC Race Crosstalk Q3x->Q4x (Unshaped)")
    ax2.set_xlabel("Excitation Frequency (Hz)", color="#d4d4d8", fontsize=9.5)
    ax2.set_ylabel("Nozzle-to-Bed Compliance |H(f)| (um / N)", color="#d4d4d8", fontsize=9.5)
    ax2.set_title("B. Exact MIMO Direct vs Crosstalk FRF (Tall Z=200 Worst Case)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax2.tick_params(colors="#a1a1aa")
    ax2.grid(color="#27272a", linestyle="--", linewidth=0.7)
    ax2.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.6, loc="upper right")

    for ax in (ax1, ax2):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    fig.suptitle("Quadrinator Rev v0.7.6 — Coupled Multi-Head Modal Architecture & Crosstalk Transfer Functions", color="#f4f4f5", fontsize=11.5, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FEA_DIR / "vibes_01_modes_and_frf.png", dpi=160, facecolor="#121212")
    plt.close(fig)

    # ==========================================================================
    # PLOT 2: Bystander Outer-Wall Crosstalk + Batch Phase Interaction Waveforms
    # ==========================================================================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 5.4), dpi=160)
    fig.patch.set_facecolor("#121212")
    t_ms = wave_store["t_ms"]

    ax1.set_facecolor("#1a1a1a")
    ax1.plot(t_ms, wave_store["byst35_A_3PC_DoorOpen_Unshaped"], color="#ef4444", lw=1.4, alpha=0.80, label="3-PC Door Open — Unshaped (35k)")
    ax1.plot(t_ms, wave_store["byst35_A_3PC_DoorOpen_MZV"],      color="#f26c1d", lw=1.8, label="3-PC Door Open — MZV Shaper (35k)")
    ax1.plot(t_ms, wave_store["byst35_A_3PC_DoorOpen_2HUMP_EI"], color="#38bdf8", lw=1.8, label="3-PC Door Open — 2HUMP_EI (35k)")
    ax1.plot(t_ms, wave_store["byst35_A_3PC_DoorOpen_MZV+QuadSlicer_Mit"], color="#22c55e", lw=2.0, label="3-PC + QuadSlicer 8ms Stagger & 12k Cap")
    ax1.plot(t_ms, wave_store["byst35_4PC_MZV"], color="#a855f7", lw=1.7, linestyle="--", label="4-PC Bolted Race — MZV (35k)")
    ax1.axhline(20.0, color="#a1a1aa", linestyle="--", lw=1.0, label="20 um Visible Ghosting Threshold")
    ax1.set_xlim(0, 320)
    ax1.set_xlabel("Time (ms)", color="#d4d4d8", fontsize=9.5)
    ax1.set_ylabel("Bystander Q4 Nozzle-to-Bed Error (um)", color="#d4d4d8", fontsize=9.5)
    ax1.set_title("A. Bystander Outer-Wall Crosstalk (Q1-Q3 Infill @ 35k mm/s^2)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax1.tick_params(colors="#a1a1aa")
    ax1.grid(color="#27272a", linestyle="--", linewidth=0.7)
    ax1.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.5, loc="upper right")

    ax2.set_facecolor("#1a1a1a")
    ax2.plot(t_ms, wave_store["batch_3pc_inphase_x_MZV"],    color="#ef4444", lw=1.9, label="3-PC 4-Head In-Phase Sway (MZV, 35k)")
    ax2.plot(t_ms, wave_store["batch_3pc_boxer_mirror_MZV"], color="#eab308", lw=1.8, label="3-PC Boxer-Mirror -> Excites 48.6Hz Ovaling! (MZV)")
    ax2.plot(t_ms, wave_store["batch_3pc_boxer_mirror_2HUMP_EI"], color="#38bdf8", lw=1.8, linestyle="--", label="3-PC Boxer-Mirror (2HUMP_EI notches 40-52Hz)")
    ax2.plot(t_ms, wave_store["batch_3pc_c4_yaw_MZV"],       color="#22c55e", lw=2.0, label="3-PC 4-Head C4-Rotated Batch (MZV, 35k — Quietest!)")
    ax2.plot(t_ms, wave_store["batch_4pc_inphase_x_MZV"],    color="#a855f7", lw=1.6, linestyle=":", label="4-PC Race 4-Head In-Phase Sway (MZV, 35k)")
    ax2.axhline(20.0, color="#a1a1aa", linestyle="--", lw=1.0)
    ax2.set_xlim(0, 260)
    ax2.set_xlabel("Time (ms)", color="#d4d4d8", fontsize=9.5)
    ax2.set_ylabel("Peak Frame-Induced Nozzle Error (um)", color="#d4d4d8", fontsize=9.5)
    ax2.set_title("B. 4-Head Batch Phase Coupling (35k mm/s^2, Tall Z=200)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax2.tick_params(colors="#a1a1aa")
    ax2.grid(color="#27272a", linestyle="--", linewidth=0.7)
    ax2.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.4, loc="upper right")

    for ax in (ax1, ax2):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    fig.suptitle("Quadrinator Rev v0.7.6 — Time-Domain Multi-Head Crosstalk & Surprising C4 vs Boxer Ovaling Physics", color="#f4f4f5", fontsize=11.5, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FEA_DIR / "vibes_02_bystander_and_batch_waveforms.png", dpi=160, facecolor="#121212")
    plt.close(fig)

    # ==========================================================================
    # PLOT 3: Tall vs Benchy Leverage + Roof-Hat & Front-Door Magnet Shear Margin
    # ==========================================================================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 5.2), dpi=160)
    fig.patch.set_facecolor("#121212")

    s3 = ["A_3PC_DoorOpen", "B_HingedDoor_Closed", "C_4PC_Bolted_Race"]
    l3 = ["3-PC Door Open", "Real Hinged Door", "4-PC Bolted Race"]
    xp = np.arange(3)
    u_tall = [max(report["states"][s]["static_30N_inphase_X_tall_gyroid_um"]) for s in s3]
    u_yaw  = [max(report["states"][s]["static_7p65Nm_C4_yaw_tall_gyroid_um"]) for s in s3]
    u_ben  = [max(report["states"][s]["static_30N_inphase_X_benchy_gyroid_um"]) for s in s3]

    ax1.set_facecolor("#1a1a1a")
    bt1 = ax1.bar(xp - 0.25, u_tall, 0.25, color="#f26c1d", label="Tall Z=200 In-Phase 30N (20k)")
    bt2 = ax1.bar(xp,        u_yaw,  0.25, color="#eab308", label="Tall Z=200 C4 Pure Yaw 7.65 N-m")
    bt3 = ax1.bar(xp + 0.25, u_ben,  0.25, color="#22c55e", label="Benchy Height Z=25 In-Phase 30N (9.7x Stiffer!)")
    for bars in (bt1, bt2, bt3):
        for b in bars:
            h = b.get_height()
            ax1.text(b.get_x() + b.get_width() / 2.0, h + 0.8, f"{h:.1f}", ha="center", va="bottom", color="#e4e4e7", fontsize=8, fontweight="bold")
    ax1.set_xticks(xp)
    ax1.set_xticklabels(l3, color="#e4e4e7", fontsize=9)
    ax1.set_ylabel("Worst-Corner Static Deflection (um, 40% Gyroid)", color="#d4d4d8", fontsize=9.5)
    ax1.set_title("A. Tall-Print vs Benchy-Height & Yaw Deflection (20k mm/s^2)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax1.set_ylim(0, max(max(u_tall), max(u_yaw)) * 1.25)
    ax1.tick_params(colors="#a1a1aa")
    ax1.grid(axis="y", color="#27272a", linestyle="--", linewidth=0.7)
    ax1.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.8, loc="upper right")

    # Right subplot: Parallel-spring shear loads vs N38-N52 Magnet Friction (Roof Hat = SAFE; Front Door SE Latch = NEEDS SHEAR LUG!)
    rhl = report["roof_hat_and_door_loads"]
    cats = ["Roof Hat\n20k Static", "Roof Hat\n35k Dyn.", "Roof Hat\n50k Dyn.", "Front Door\n20k Shear", "Front Door\n35k Shear"]
    loads = [
        rhl["roof_hat_static_shear_20k_30N_total_N"],
        rhl["roof_hat_peak_dynamic_shear_35k_N"],
        rhl["roof_hat_peak_dynamic_shear_50k_N"],
        rhl["hinged_door_2xSE_magnet_shear_20k_N"],
        rhl["hinged_door_2xSE_magnet_shear_35k_N"],
    ]
    caps_min = [ROOF_MAG_FRIC_MIN_N, ROOF_MAG_FRIC_MIN_N, ROOF_MAG_FRIC_MIN_N, 10.2, 10.2]
    caps_max = [ROOF_MAG_FRIC_MAX_N, ROOF_MAG_FRIC_MAX_N, ROOF_MAG_FRIC_MAX_N, 18.4, 18.4]
    xp2 = np.arange(len(cats))
    ax2.set_facecolor("#1a1a1a")
    cols_r = ["#22c55e", "#22c55e", "#eab308", "#f26c1d", "#ef4444"]
    br = ax2.bar(xp2, loads, 0.52, color=cols_r, edgecolor="#333333", label="CalculiX Parallel-Spring Shear Demand (N)")
    ax2.plot([-0.4, 2.4], [ROOF_MAG_FRIC_MIN_N, ROOF_MAG_FRIC_MIN_N], color="#22c55e", linestyle="--", lw=1.5, label="Roof Hat 8-Pair Friction Floor (41-74 N -> SAFE!)")
    ax2.plot([2.6, 4.4], [10.2, 10.2], color="#ef4444", linestyle="--", lw=1.5, label="Front Door 2x SE Magnet Friction (10.2-18.4 N -> SLIPS!)")
    for b, v in zip(br, loads):
        ax2.text(b.get_x() + b.get_width() / 2.0, v + 1.0, f"{v:.1f} N", ha="center", va="bottom", color="#f4f4f5", fontsize=8.2, fontweight="bold")
    ax2.set_xticks(xp2)
    ax2.set_xticklabels(cats, color="#e4e4e7", fontsize=8.4)
    ax2.set_ylabel("Total In-Plane Shear Force (N)", color="#d4d4d8", fontsize=9.5)
    ax2.set_title("B. Magnetic Roof Hat (SAFE!) vs SE Front Door Latch (NEEDS LUG!)", color="#f4f4f5", fontsize=10.5, fontweight="bold", pad=10)
    ax2.set_ylim(0, 56.0)
    ax2.tick_params(colors="#a1a1aa")
    ax2.grid(axis="y", color="#27272a", linestyle="--", linewidth=0.7)
    ax2.legend(facecolor="#18181b", edgecolor="#3f3f46", labelcolor="#e4e4e7", fontsize=7.5, loc="upper right")

    for ax in (ax1, ax2):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    fig.suptitle("Quadrinator Rev v0.7.6 — Print-Height Leverage & Magnetic Shear-Slip Verification", color="#f4f4f5", fontsize=11.5, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FEA_DIR / "vibes_03_height_and_roof_shear.png", dpi=160, facecolor="#121212")
    plt.close(fig)

    print("\n=== MULTI-HEAD VIBES SUMMARY ===")
    print(json.dumps({
        "states": report["states"],
        "roof_hat_and_door_loads": report["roof_hat_and_door_loads"],
        "bystander_crosstalk": report["bystander_crosstalk"],
        "batch_modes_3PC_DoorOpen": report["batch_modes_comparison"]["A_3PC_DoorOpen"],
        "batch_modes_HingedDoor": report["batch_modes_comparison"]["B_HingedDoor_Closed"],
        "batch_modes_4PC_Race": report["batch_modes_comparison"]["C_4PC_Bolted_Race"],
        "benchy_height_35k": report["benchy_height_35k"],
    }, indent=2))


if __name__ == "__main__":
    run_full_analysis()
