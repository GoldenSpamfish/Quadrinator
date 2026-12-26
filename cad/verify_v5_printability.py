"""Quadrinator Rev 5.0 — Watertight Fine STL Export, Bambu H2D Fit, Overhang Audit & Full-Machine Mass Budget.

Exports production manufacturing `.stl` files into `manufacturing/stl/` for ALL 12 custom printed parts,
verifies every mesh is strictly watertight (`is_watertight == True`), fits inside Bambu Lab H2D build volume
(`<= 325 x 320 x 325 mm`), measures exact >45° unsupported overhang percentage in its intended print orientation,
and computes the exact physical mass budget across all printed, SendCutSend sheet metal, and COTS components!
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402

STL_DIR = c.PROJ_ROOT / "manufacturing" / "stl"
H2D_ENVELOPE = (325.0, 320.0, 325.0)

# Material densities (g/cm³) for real Bambu Lab / PPA-CF / PAHT-CF / ASA filaments & SendCutSend 5052 Al
RHO_G_CM3 = {
    "ASA": 1.07,       # Bambu ASA @ 40% gyroid + 4 walls -> effective ~0.62 g/cm³
    "PET-CF": 1.29,    # Bambu PET-CF @ 45% gyroid + 5 walls -> effective ~0.84 g/cm³
    "PA-CF": 1.24,     # Bambu PAHT-CF @ 45% gyroid + 4 walls -> effective ~0.78 g/cm³
    "PPA-CF": 1.32,    # Bambu PPA-CF @ 55% gyroid + 5 walls -> effective ~0.92 g/cm³
    "Al-5052": 2.68,   # Solid 5052-H32 Aluminum
    "Al-6061": 2.70,   # Solid 6061-T6 CNC Aluminum
}
EFF_FILL = {
    "ASA": 0.62,
    "PET-CF": 0.84,
    "PA-CF": 0.78,
    "PPA-CF": 0.92,
    "Al-5052": 2.68,
    "Al-6061": 2.70,
}


def _overhang_pct(mesh: trimesh.Trimesh, up_vec: Tuple[float, float, float]) -> float:
    """Percentage of downward-facing surface area exceeding 45° overhang (excluding bed-contact faces)."""
    u = np.asarray(up_vec, dtype=np.float64)
    u = u / np.linalg.norm(u)
    nrms = mesh.face_normals
    areas = mesh.area_faces
    ctrs = mesh.triangles_center
    proj = ctrs @ u
    p_min = float(proj.min())
    dot = nrms @ u
    # Faces pointing downward steeper than 45° (dot < -cos(45°) = -0.7071) and > 0.6 mm off build plate
    ov_mask = (dot < -0.7071) & (proj > p_min + 0.6)
    tot_area = float(areas.sum())
    return 100.0 * float(areas[ov_mask].sum()) / max(tot_area, 1e-6)


def run_printability_and_mass_audit() -> Dict[str, Any]:
    print("=== Step 9B: Watertight STL Export, Bambu H2D Printability & Full-Machine Mass Budget ===")
    STL_DIR.mkdir(parents=True, exist_ok=True)

    # (sc_file, qty_per_machine, material, print_up_vec, body_filter_exclude)
    # Rev 7.5: Complete 22-part printed + 1 CNC metal manifest (incl. standalone Belt Clamps & CPAP Straps! `NEW-V75R2-05`!)
    printed_specs = [
        ("01_frame_base_q1.sc",          4, "ASA",    (0, 0, 1),  []),
        ("01_frame_tower_q1.sc",         4, "ASA",    (0, 0, -1), []),  # Rev 7.6 Engineering ASA (zero PET-CF, self-threading M3, prints INVERTED flat on Z=385!)
        ("01_elec_door_bezel.sc",        4, "ASA",    (0, 1, 0),  []),  # Prints flat on front bezel face!
        ("01_z_thrust_cap.sc",           8, "PA-CF",  (0, 0, 1),  []),  # Prints 100% flat on bed -> 0% overhang!
        ("01_bowden_extruder_mount.sc",  4, "PA-CF",  (0, 0, 1),  []),
        ("01_bed_cam_mount.sc",          1, "ASA",    (0, 0, -1), []),  # Q1-only 28° Low-Chamber Arducam mount!
        ("01_lgantry_box_q1.sc",         4, "PA-CF",  (0, 0, 1),  []),  # Monolithic L-gantry + direct-tap MGN9H + zip slots!
        ("01_belt_tensioner_q1.sc",      8, "PA-CF",  (0, -1, 0), []),  # Prints flat on +Y chamfered face (matches buildplate chamfer!)
        ("01_belt_clamp_gt2.sc",         8, "ASA",    (0, 0, 1),  []),  # Standalone GT2 Belt Clamp (2x M3x5x4 inserts)!
        ("01_ztruss_root_plug.sc",       8, "Al-6061",(0, 1, 0),  []),  # Flagship CNC 6061-T6 (TRUE 2 setups -Y/+X; tracked in cnc_metal_total_kg!)
        ("01_cpap_top_manifold.sc",      2, "ASA",    (0, 0, 1),  []),  # Prints flat-bottom on Z=385.1 w/ 45° vaulted chamber!
        ("01_cpap_blower_strap.sc",      2, "PA-CF",  (0, 0, 1),  []),  # Standalone WS7040 Blower Clamping Bridge (0% ov)!
        ("01_cpap_driver_strap.sc",      2, "PA-CF",  (0, 0, 1),  []),  # Standalone WS7040 BLDC Driver Clamping Bridge (0% ov)!
        ("01_fan_shroud_2510.sc",        4, "PPA-CF", (-1, 0, 0), []),  # Prints flat face-down on 2510 faceplate -> ~0% overhang!
        ("01_crossing_lower_pacf.sc",    4, "PPA-CF", (0, 0, -1), []),  # Unified tapered monoblock + integrated aero-wings!
        ("01_crossing_upper_pacf.sc",    4, "PPA-CF", (0, 0, 1),  []),  # Pure plastic STL (bolts in 03_toolhead_bolts_q1.sc!)
        ("01_top_crown_arch.sc",         4, "ASA",    (0, 0, 1),  []),  # Rev 7.6 ASA Magnetic Quick-Detach Roof Hat Corner Strut!
        ("01_top_crown_mid_arch.sc",     4, "ASA",    (0, -1, 0), []),  # On its leg face: 348 mm2 of short bridges instead of 7,525 mm2 of supports.  # Rev 7.6 ASA Magnetic Quick-Detach Roof Hat Mid-Arch!
        ("01_crown_center_hub.sc",       1, "ASA",    (0, 0, -1), []),  # Rev 7.6 ASA Raised Sculpted 8-Arm Star Hub (Z=478..506)!
        ("01_front_door_hinge_frame.sc", 2, "ASA",    (0, 0, 1),  []),  # Rev 7.6 Lift-Off Front Door SW Frame Hinge (0% ov)!
        ("01_front_door_hinge_door.sc",  2, "ASA",    (0, 0, 1),  []),  # Rev 7.6 R2 Lift-Off Front Door Left Hinge Leaf (0% ov, chamfer on Z=-5.2)!
        ("01_front_door_latch_frame.sc", 2, "ASA",    (0, 0, 1),  []),  # Rev 7.6 Front Door SE Magnetic Catch Frame (0% ov)!
        ("01_front_door_handle.sc",      2, "ASA",    (0, 0, 1),  []),  # Rev 7.6 Front Door Magnetic Pull Handle (0% ov)!
        ("01_skirt_plate_iec_ac.sc",     1, "ASA",    (1, 0, 0),  []),  # Rev 7.6 R3 Q1 East-North IEC C14 Mains Inlet Plate (0% ov)!
        ("01_skirt_plate_front_io.sc",   1, "ASA",    (1, 0, 0),  []),  # Rev 7.6 R3 Q4 Front-Right E-Stop + USB-A Bulkhead Plate (0% ov)!
        ("01_skirt_plate_blank.sc",      2, "ASA",    (1, 0, 0),  []),  # Rev 7.6 R3 Q2/Q3 Flush Skirt Accessory Blanking Plate (0% ov)!
        ("01_cpap_umbilical_clip.sc",    4, "ASA",    (0, 0, 1),  []),  # Rev 7.5 Tri-Channel Open-C Clip (1/quad, Ø20.3 mm hose bore!)
        ("01_spool_dock_rail.sc",        4, "ASA",    (1, 0, 0),  []),  # Low-CG Quick-Detach Frame Wall Socket!
        ("01_spool_arm_qd.sc",           4, "PA-CF",  (0, 0, 1),  []),  # Tool-Free QD Twin-608-2RS Spool Arm!
        ("01_spool_bench_stand.sc",      1, "ASA",    (0, 0, 1),  []),  # Standalone 4-Spool Tabletop Race Stand!
    ]

    printed_rows: List[Dict[str, Any]] = []
    tot_printed_g = 0.0
    tot_cnc_g = 0.0
    all_watertight = True
    all_h2d_fit = True

    for fn, qty, mat, up_vec, excl in printed_specs:
        src = c.PARTS_DIR / fn
        stl_out = STL_DIR / fn.replace(".sc", ".stl")
        cmds = [sc.insert_design(src, name="P", parent=0)]
        if excl:
            cmds.append(sc.remove_bodies(excl))
        sc.run_script(cmds, out_files=[stl_out])
        mesh = trimesh.load(str(stl_out), force="mesh")
        ext = sorted([float(x) for x in mesh.extents], reverse=True)
        # Check fit against H2D (325, 325, 320) sorted descending!
        h2d_sorted = sorted(H2D_ENVELOPE, reverse=True)
        fits = all(ext[i] <= h2d_sorted[i] for i in range(3))
        wt = bool(mesh.is_watertight)
        vol_cm3 = abs(float(mesh.volume)) / 1000.0
        mass_ea_g = vol_cm3 * EFF_FILL[mat]
        ov = _overhang_pct(mesh, up_vec)
        if mat == "Al-6061":
            tot_cnc_g += mass_ea_g * qty
        else:
            tot_printed_g += mass_ea_g * qty
        all_watertight = all_watertight and wt
        all_h2d_fit = all_h2d_fit and fits
        row = {
            "part": fn, "qty": qty, "material": mat,
            "bbox_mm": [round(float(x), 1) for x in mesh.extents],
            "h2d_fit": fits, "watertight": wt,
            "overhang_gt45_pct": round(ov, 2),
            "vol_cm3": round(vol_cm3, 1),
            "mass_each_g": round(mass_ea_g, 1),
            "mass_total_g": round(mass_ea_g * qty, 1),
        }
        printed_rows.append(row)
        print(f"  [{'PASS' if (wt and fits) else 'FAIL'}] {fn:<30s} | {mat:<6s} x{qty} | "
              f"{row['bbox_mm'][0]:5.1f}x{row['bbox_mm'][1]:5.1f}x{row['bbox_mm'][2]:5.1f} mm | "
              f"WT={wt} | ov45={ov:4.1f}% | {mass_ea_g:6.1f}g ea ({mass_ea_g*qty:7.1f}g)")

    # SendCutSend 5052 Al sheet metal mass rollup
    scs_specs = [
        ("02_scs_ztruss_beam.sc",     8),
        ("02_scs_root_bracket.sc",    8),
        ("02_scs_thermal_ring.sc",    4),
        ("02_scs_motor_shim.sc",      8),
        ("02_scs_corner_flex_tab.sc", 4),
        ("02_scs_frame_tie_plate.sc", 4),
        ("02_scs_bed_spider.sc",      1),
    ]
    scs_rows: List[Dict[str, Any]] = []
    tot_scs_g = 0.0
    for fn, qty in scs_specs:
        src_s = c.PARTS_DIR / fn
        d = sc.eval_design(src_s)
        vol_cm3 = sum(b.get("volume_mm3", 0.0) for b in d.get("bodies", [])) / 1000.0
        m_ea = vol_cm3 * RHO_G_CM3["Al-5052"]
        tot_scs_g += m_ea * qty
        scs_stl = STL_DIR / fn.replace(".sc", ".stl")
        if scs_stl.exists() or fn == "02_scs_ztruss_beam.sc":
            sc.run_script([sc.insert_design(src_s, name="P", parent=0)], out_files=[scs_stl])
        scs_rows.append({"part": fn, "qty": qty, "mass_each_g": round(m_ea, 1), "mass_total_g": round(m_ea * qty, 1)})

    # Verified Datasheet COTS Mass Rollup (Rev 5.1 Option A: 4 quadrants x 5 steppers + central bed & electronics)
    cots_g = {
        "nema17_steppers_20x": 20 * 280.0,            # 4x (X, Y, Z_N, Z_E, E) = 20x NEMA-17 (280 g ea)
        "hiwin_rails_carriages": 8 * 82.0 + 8 * 85.0 + 12 * 210.0,  # 16x MGN9 + 12x 300mm MGN12H
        "t8_leadscrews_jaw_couplers": 8 * 145.0 + 8 * 18.0 + 8 * 12.0,  # 8x 390mm T8x8 + 8x Ø19x25 jaw couplers + 8x POM nuts
        "chc_xl_hotends_fans_4x": 4 * (48.0 + 9.0 + 14.0),
        "ws7040_cpap_drivers_2x": 2 * (245.0 + 48.0),
        "bed_mic6_pei_heater_loadcells": 1240.0 + 285.0 + 140.0 + 3 * 28.0,
        "psus_mcus_rpi_ssr_wiring": 820.0 + 680.0 + 4 * 115.0 + 120.0 + 480.0,
        "fasteners_belts_hoses": 540.0,
    }
    tot_cots_g = sum(cots_g.values())
    tot_machine_kg = (tot_printed_g + tot_cnc_g + tot_scs_g + tot_cots_g) / 1000.0

    # Moving XY Mass Budget per Quadrant (critical for 50,000 mm/s² input-shaper target!)
    pmap = {r["part"]: r["mass_each_g"] for r in printed_rows}
    smap = {r["part"]: r["mass_each_g"] for r in scs_rows}
    moving_toolhead_g = (
        48.0                                  # CHC XL + Volcano Cu
        + 9.0                                 # 2510 fan
        + 3.0                                 # Passive 32x22 mm Toolhead Breakout PCB
        + smap["02_scs_thermal_ring.sc"]
        + pmap["01_fan_shroud_2510.sc"]
        + pmap["01_crossing_lower_pacf.sc"]   # Rev 6.5 unified tapered monoblock + integrated converging-slot aero-wings!
        + pmap["01_crossing_upper_pacf.sc"]
        + 2 * 16.0                            # 2x HIWIN MGN9C carriages
        + 12.0                                # 14x real M3 fasteners + partial umbilical (Rev 6.5: -2 bolts/quad!)
    )
    moving_arm_g = (
        smap["02_scs_ztruss_beam.sc"]
        + smap["02_scs_root_bracket.sc"]
        + pmap["01_ztruss_root_plug.sc"]
        + 66.0                                # 191 mm HIWIN MGN9 rail
        + 26.0                                # outer HIWIN MGN9H carriage
        + 18.0                                # belt clamp + M3/M4 fasteners
    )
    eff_xy_moving_g = moving_toolhead_g + moving_arm_g

    plastic = [r for r in printed_rows if r["material"] != "Al-6061"]
    report = {
        # What VeriMent's printability check reads. The overhang is counted from 45 degrees, which is stricter than its 48.
        "printability": {
            "parts": {r["part"]: {"qty": r["qty"], "fits_bed": r["h2d_fit"], "overhang_gt48_pct": r["overhang_gt45_pct"]} for r in plastic},
            "total_printed_mass_kg": round(tot_printed_g / 1000.0, 2),
            "total_printed_vol_L": round(sum(r["vol_cm3"] * r["qty"] for r in plastic) / 1000.0, 2),
        },
        "all_watertight": all_watertight,
        "all_h2d_fit": all_h2d_fit,
        "printed_parts": printed_rows,
        "scs_sheetmetal_parts": scs_rows,
        "mass_summary": {
            "printed_total_kg": round(tot_printed_g / 1000.0, 2),
            "cnc_metal_total_kg": round(tot_cnc_g / 1000.0, 2),
            "scs_sheetmetal_total_kg": round(tot_scs_g / 1000.0, 2),
            "cots_total_kg": round(tot_cots_g / 1000.0, 2),
            "full_machine_total_kg": round(tot_machine_kg, 2),
            "moving_toolhead_plus_crossing_g": round(moving_toolhead_g, 1),
            "moving_arm_per_axis_g": round(moving_arm_g, 1),
            "effective_single_axis_moving_mass_g": round(eff_xy_moving_g, 1),
        },
    }
    (c.CAD_DIR / "v5_printability_mass.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[Mass & Printability Summary] Watertight={all_watertight} | H2D Fit={all_h2d_fit}")
    print(f"  Printed={tot_printed_g/1000:.2f} kg | SCS Al={tot_scs_g/1000:.2f} kg | COTS={tot_cots_g/1000:.2f} kg | TOTAL={tot_machine_kg:.2f} kg")
    print(f"  Moving Toolhead+Crossing={moving_toolhead_g:.1f} g | 1x Arm={moving_arm_g:.1f} g | Eff Single-Axis XY Mass={eff_xy_moving_g:.1f} g")
    return report


if __name__ == "__main__":
    run_printability_and_mass_audit()
