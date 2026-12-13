"""Phase-4 (Rev 4.0) Native Vulkan GPU Ultra-Res Production Renders (`cad/renders/v4_*.png`)."""

from __future__ import annotations

import sys
from pathlib import Path

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))

from antigravity_cad import sc_client as sc  # noqa: E402

PROJ_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Quadrinator")
CAD_DIR = PROJ_ROOT / "cad"
RENDERS_DIR = CAD_DIR / "renders"


def render_all_v4() -> None:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    asm_th = CAD_DIR / "asm_toolhead_detail.sc"
    asm_exp = CAD_DIR / "asm_toolhead_exploded.sc"
    asm_q1 = CAD_DIR / "asm_quad_corner_module.sc"
    asm_full = CAD_DIR / "asm_quadrinator_blockout.sc"

    jobs = [
        # 1. Full 4-quadrant production hero iso
        (asm_full, "v4_hero_iso.png",
         {"target": [0.0, 0.0, 118.0], "yaw": -0.75, "pitch": 0.40, "distance": 1120.0}, None),
        # 2. Exploded modular toolhead stack (all 8 custom + COTS parts w/ real bolt holes & counterbores!)
        (asm_exp, "v4_toolhead_exploded.png",
         {"target": [34.0, 34.0, 102.0], "yaw": -0.68, "pitch": 0.24, "distance": 265.0}, None),
        # 3. Underside collet arch & hollow CPAP nozzle jets close-up
        (asm_th, "v4_toolhead_underside_arch.png",
         {"target": [34.0, 32.0, 96.0], "yaw": 1.38, "pitch": -0.32, "distance": 122.0}, None),
        # 4. Bent Al Z-Truss + folded root tab + vertical GT2 belt-clamp arm + F695 idler + Motor_X belt loop!
        (asm_q1, "v4_ztruss_belt_detail.png",
         {"target": [112.0, 178.0, 122.0], "yaw": -1.12, "pitch": 0.34, "distance": 265.0}, None),
        # 5. NE corner L-gantry torsion box + 3-point MGN12H Z-rails + 45-deg slotted flex tab + POM nuts + D2F-L!
        (asm_q1, "v4_corner_gantry_detail.png",
         {"target": [188.0, 188.0, 118.0], "yaw": 0.78, "pitch": 0.38, "distance": 280.0}, None),
        # 6. Base corner electronics & Z-drive close-up (48V MCU bay, 608ZZ pocket, connected bottom Z-sync belt & Motor_Z cradle!)
        (asm_q1, "v4_elec_mcu_bay.png",
         {"target": [132.0, 212.0, -34.0], "yaw": 0.92, "pitch": 0.28, "distance": 265.0}, None),
        # 7. Top-down cutaway right under stationary bed showing BOTH LRS-600-24 & LRS-350-48 + RPi 4 + SSR + Z-belts!
        (asm_full, "v4_dual_psu_deck.png",
         {"target": [0.0, 0.0, -64.0], "yaw": -0.35, "pitch": 1.18, "distance": 660.0}, "z=-30"),
        # 8. Tight 4-head seam convergence closeup over mid-print Benchy (4.0 mm tip-to-tip!)
        (asm_full, "v4_seam_closeup.png",
         {"target": [0.0, 0.0, 62.0], "yaw": -0.26, "pitch": 0.28, "distance": 255.0}, "y=-78,flip"),
        # 9. Full-height centerline cutaway looking squarely into Y=0 section (Dual PSUs -> Load Cells -> Toolheads -> CPAP)
        (asm_full, "v4_cutaway_y0.png",
         {"target": [0.0, 40.0, 118.0], "yaw": -0.02, "pitch": 0.14, "distance": 960.0}, "y=0,flip"),
    ]

    for idx, (sc_path, fname, cam, sec) in enumerate(jobs, start=1):
        out_png = RENDERS_DIR / fname
        kwargs = dict(camera=cam, width=1600, height=1050, quality="ultra")
        if sec:
            kwargs["section"] = sec
        print(f"  [{idx}/{len(jobs)}] Rendering {fname} ...")
        sc.snapshot_cad(sc_path, out_png, **kwargs)
    print(f"All {len(jobs)} Phase-4 ultra-res Vulkan renders saved to {RENDERS_DIR}")


if __name__ == "__main__":
    render_all_v4()
