"""Quadrinator Rev 5.1 — Dedicated Zoomed QA & Studio Plate Renderer (Covers ALL 14 Rev 5.1 Fixes!).

Renders high-res native Vulkan GPU plates for both primary engineering verification AND independent
adversarial critic inspection:
  1. `v51_hero_iso.png`                 — Full 4-quadrant 532x532x467 mm machine hero (Warren truss + top CPAP)
  2. `v51_top_ortho.png`                — Full 4-quadrant top orthographic plan view
  3. `v51_qa_monolith_duct_joint.png`   — Zoomed monolithic PPA-CF toolhead + coplanar sealed 30° CPAP flange
  4. `v51_qa_tapered_ztruss_root.png`   — Zoomed tapered Z-truss (32->18 mm) + close-coupled filleted root bracket
  5. `v51_qa_open_belt_tensioner.png`   — Zoomed close-coupled open-trough XY belt & slide-out orange tensioner
  6. `v51_qa_motor_deck_screws.png`     — Zoomed gusseted 46x46x6.4 mm NEMA-17 deck + open rear hex-driver window
  7. `v51_qa_omron_plunger.png`         — Zoomed properly oriented Omron D2F-L switch (red plunger facing -X into MGN9H!)
  8. `v51_qa_dual_z_outward_mcu.png`    — Zoomed Option A dual direct-drive Z steppers + jaw couplers + outward 5-driver MCU
  9. `v51_qa_bowden_open_mount.png`     — Zoomed open-access L-bracket Bowden mount + horizontal Motor_E + top PC4-M6
 10. `v51_qa_bed_spider_loadcells.png`  — Zoomed re-clocked 0.187" bed spider (>= 22 mm clear of all 3 load-cell posts!)
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402

ENV_ROOT = c.ENV_ROOT
from antigravity_cad import sc_client as sc  # noqa: E402


def render_all_v51_qa_plates() -> None:
    print("=== Rendering Rev 5.1 Studio & 14-Fix Zoomed QA Plates ===", flush=True)
    p_full = c.CAD_DIR / "asm_quadrinator_v5.sc"
    p_quad = c.CAD_DIR / "asm_quad_corner_module.sc"
    p_th = c.CAD_DIR / "asm_toolhead_detail.sc"
    zt = c.TOWER_Z_TOP
    bay_cx = 0.5 * (c.BAY_X0 + c.BAY_X1)

    # 1-2. Full 4-quadrant Hero + Top Ortho
    sc.snapshot_cad(p_full, c.RENDERS_DIR / "v51_hero_iso.png",
                    camera={"target": [0.0, 0.0, 165.0], "yaw": 0.68, "pitch": 0.44, "distance": 980.0},
                    width=1800, height=1250, quality="ultra")
    sc.snapshot_cad(p_full, c.RENDERS_DIR / "v51_top_ortho.png", view="top", width=1500, height=1500, quality="ultra")

    # 3. Monolithic Toolhead & Coplanar Sealed 30° CPAP Flange
    sc.snapshot_cad(p_th, c.RENDERS_DIR / "v51_qa_monolith_duct_joint.png",
                    camera={"target": [38.0, 22.0, 66.0], "yaw": -0.85, "pitch": 0.08, "distance": 120.0},
                    width=1400, height=1100, quality="ultra")

    # 4. Tapered Z-Truss + Close-Coupled Filleted Root Bracket + Belt Clamp
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_tapered_ztruss_root.png",
                    camera={"target": [52.0, 150.0, 88.0], "yaw": -0.65, "pitch": 0.25, "distance": 215.0},
                    width=1400, height=1000, quality="ultra")

    # 5. Close-Coupled Open-Trough XY Belt & Slide-Out Tensioner (viewed from INSIDE looking +Y at open bottom trough!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_open_belt_tensioner.png",
                    camera={"target": [30.0, 204.0, 66.0], "yaw": 2.25, "pitch": -0.32, "distance": 125.0},
                    width=1200, height=950, quality="ultra")

    # 6. Monolithic Gusseted Motor_X Deck + Open Rear Tool Window + Pulley Bay (viewed from INSIDE NE workspace!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_motor_deck_screws.png",
                    camera={"target": [194.0, 205.0, 62.0], "yaw": 2.45, "pitch": 0.25, "distance": 145.0},
                    width=1300, height=1000, quality="ultra")

    # 7. Unobstructed Isolated Omron D2F-L Lever + RootBracket Striker @ +128 mm + Hard-Stop Bumper (`MIN-01` + `CRIT-02`!)
    import build_detail_v4_toolhead as th
    p_omron_chk = c.CAD_DIR / "_tmp_omron_lever_view.sc"
    m_omron_x = [0.0, 1.0, 0.0, 190.25, 0.0, 0.0, -1.0, 202.15, -1.0, 0.0, 0.0, 107.5]
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "01_lgantry_box_q1.sc", name="LG", parent=0),
        sc.insert_design(c.PARTS_DIR / "00_ref_omron_d2f.sc", name="Omron", parent=0, matrix=m_omron_x),
        sc.insert_design(c.PARTS_DIR / "02_scs_root_bracket.sc", name="RB_128", parent=0, matrix=sc.translation_matrix(177.0, 0.0, 0.0)),
    ], save_file=p_omron_chk, force_overwrite=True)
    sc.snapshot_cad(p_omron_chk, c.RENDERS_DIR / "v51_qa_omron_plunger.png",
                    camera={"target": [185.0, 199.0, 106.0], "yaw": 0.785, "pitch": 0.18, "distance": 52.0},
                    width=1200, height=950, quality="ultra")
    p_omron_chk.unlink(missing_ok=True)

    # 8A. Dual Direct-Drive Z-Stepper Plate + Split Jaw Coupler + 608ZZ/F8-16M Axial Thrust Stack (`C-12`!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_dual_z_thrust.png",
                    camera={"target": [c.LS_XY, c.LS_BACK, -5.0], "yaw": -0.65, "pitch": 0.22, "distance": 135.0},
                    width=1300, height=950, quality="ultra")

    # 8B. Outward-Facing 5-Driver MCU Bay (door bezel & 4010 fan sliced away at y=254.0, viewing from +Y into outward heatsinks!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_mcu_outward_view.png",
                    camera={"target": [bay_cx, 240.0, -41.0], "yaw": 3.00, "pitch": 0.10, "distance": 145.0},
                    section="y=254.0", width=1300, height=950, quality="ultra")

    # 9. North Top-Beam BMG Geared Bowden Extruder + Horizontal Motor_E + Bottom Coaxial PC4-M10 (`C-11`!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v51_qa_bowden_open_mount.png",
                    camera={"target": [136.0, 244.0, zt + 26.0], "yaw": -0.78, "pitch": 0.28, "distance": 165.0},
                    width=1200, height=950, quality="ultra")

    # 10. Re-Clocked 0.187" SendCutSend Bed Spider + 3x Binocular Load Cells (underside view!)
    p_bed_chk = c.CAD_DIR / "_tmp_bed_spider_view.sc"
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "00_ref_bed_stack.sc", name="Bed", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_scs_bed_spider.sc", name="Spider", parent=0),
    ], save_file=p_bed_chk, force_overwrite=True)
    sc.snapshot_cad(p_bed_chk, c.RENDERS_DIR / "v51_qa_bed_spider_loadcells.png",
                    camera={"target": [0.0, 0.0, -4.0], "yaw": 0.65, "pitch": -0.68, "distance": 420.0},
                    width=1400, height=1000, quality="ultra")
    p_bed_chk.unlink(missing_ok=True)

    # 11-14. Rev 5.3 Orthogonal Section-Cut QA Plates (Tensioner CL, Pulley Hub, NE MGN12 Top, Unobstructed X=0 Dual-Head Seam! `MIN-01`!)
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v52_sec_tensioner_cl.png",
                    camera={"target": [16.0, c.MX_Y + 6.0, c.Z_BELT_N_CTR], "yaw": 3.14159, "pitch": 0.0, "distance": 65.0},
                    section=f"y={c.MX_Y + 12.3:.2f}", width=1200, height=900, quality="ultra")
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v52_sec_pulley_hub.png",
                    camera={"target": [c.MX_X, c.MX_Y, 68.0], "yaw": 0.0, "pitch": 0.0, "distance": 85.0},
                    section=f"y={c.MX_Y:.2f}", width=1200, height=900, quality="ultra")
    sc.snapshot_cad(p_quad, c.RENDERS_DIR / "v52_sec_ne_mgn12_top.png",
                    camera={"target": [242.0, 242.0, 368.0], "yaw": -0.785, "pitch": 0.15, "distance": 95.0},
                    section="z=370.0", width=1200, height=900, quality="ultra")
    p_seam_view = c.CAD_DIR / "_tmp_dual_head_seam_view.sc"
    sc.run_script([
        sc.insert_design(p_th, name="TH_Q1", parent=0, matrix=th.rot_z_matrix(0.0)),
        sc.insert_design(p_th, name="TH_Q2", parent=0, matrix=th.rot_z_matrix(90.0)),
        sc.insert_design(c.PARTS_DIR / "00_ref_bed_stack.sc", name="Bed", parent=0),
    ], save_file=p_seam_view, force_overwrite=True)
    sc.snapshot_cad(p_seam_view, c.RENDERS_DIR / "v52_sec_dual_head_seam.png",
                    camera={"target": [0.0, 8.0, 42.0], "yaw": 0.0, "pitch": 0.12, "distance": 130.0},
                    width=1300, height=950, quality="ultra")
    p_seam_view.unlink(missing_ok=True)
    print("Rendered ALL 15 Rev 5.3 Studio, Zoomed QA & Orthogonal Section Plates!", flush=True)


if __name__ == "__main__":
    render_all_v51_qa_plates()
