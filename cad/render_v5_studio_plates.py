"""Quadrinator Rev 5.0 — Native Vulkan GPU Production Studio Plates & Engineering Cutaway Renderer.

Renders ALL 9 ultra-resolution (`quality="ultra"`) engineering inspection plates via SolidCraft's
native Vulkan GPU renderer into `cad/renders/`:
  1. `v5_hero_iso.png`               — Full 4-Quadrant 512x512x392 mm Machine Hero ISO
  2. `v5_cutaway_y0.png`             — True Y=0 Full-Height Section Cutaway (Bed, Load Cells, PSUs, Toolheads, Z-Trusses, Blowers)
  3. `v5_seam_closeup.png`           — 4-Head Center Seam Hover Closeup over Mid-Print Benchy (4x 30° Volcano Tips + CFD Jets)
  4. `v5_ztruss_root_tensioner.png`  — SendCutSend 0.080" Z-Truss + Root Bracket + PA-CF Plug + Belt Tensioner + Diamond-Truss L-Gantry
  5. `v5_elec_wiring_bay.png`        — Side-Access 48V MCU Bay, Louvered Door Bezel, Mouse-Hole 48V/24V/USB Bus & Braided Looms
  6. `v5_dual_psu_deck.png`          — Central Dual-PSU Deck (LRS-600-24 + LRS-350-48 + RPi 4B + SSR) & 0.187" SCS Bed Spider
  7. `v5_quad_module_iso.png`        — Complete 1/4 Corner Module (with Fasteners, Belts & 3D Braided Wiring Harnesses!)
  8. `v5_top_cpap_blowers.png`       — Top CPAP Y-Manifold + REAL Manufacturer STEP WS7040 Blower & BLDC Driver Closeup!
  9. `v5_toolhead_underside.png`     — Tight Underside View of Open-Flow 2510 Shroud, CFD Twin-Cheeks, Goliath Ring & 3D Loom
"""

from __future__ import annotations

import sys
from pathlib import Path

ENV_ROOT = Path(r"C:\Users\RYAN-PERSONAL\Engineering\Environment")
sys.path.insert(0, str(ENV_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from antigravity_cad import sc_client as sc  # noqa: E402
import v5_common as c  # noqa: E402


def render_all_v5_plates() -> None:
    print("=== Step 10: Rendering Native Vulkan GPU Ultra-Res Production Studio Plates ===")
    full_asm = c.CAD_DIR / "asm_quadrinator_v5.sc"
    quad_asm = c.CAD_DIR / "asm_quad_corner_module.sc"
    th_asm = c.CAD_DIR / "asm_toolhead_detail.sc"

    jobs = [
        # 1. Full 4-Quadrant Hero ISO (elevated 32° pitch showcasing all 4 PTFE arcs, blowers, diamond-truss frame & PSUs)
        (full_asm, "v5_hero_iso.png",
         {"target": [0.0, 0.0, 118.0], "yaw": -0.58, "pitch": 0.56, "distance": 1120.0}, None),
        # 1b. True Top Orthographic Symmetry Plate (proves all 4 CPAP hoses, 4 PTFE arcs & 4 color-coded PSU buses!)
        (full_asm, "v5_top_ortho.png", None, None),
        # 2. Full-Height Y=0 Cross-Section Cutaway
        (full_asm, "v5_cutaway_y0.png",
         {"target": [0.0, 40.0, 118.0], "yaw": -0.02, "pitch": 0.14, "distance": 980.0}, "y=0,flip"),
        # 3. 4-Quadrant Center Seam Hover Closeup over Mid-Print Benchy
        (full_asm, "v5_seam_closeup.png",
         {"target": [0.0, 0.0, 56.0], "yaw": -0.26, "pitch": 0.28, "distance": 240.0}, "y=-78,flip"),
        # 4. Z-Truss Root + SendCutSend Root Bracket + PA-CF Plug + Sliding Belt Tensioner + Diamond-Truss L-Gantry
        (quad_asm, "v5_ztruss_root_tensioner.png",
         {"target": [112.0, 178.0, 122.0], "yaw": -1.12, "pitch": 0.34, "distance": 285.0}, None),
        # 5. Side-Access 48V MCU Bay, Louvered Bezel, Mouse-Hole 48V/24V/USB Bus & Braided Wiring Looms
        (quad_asm, "v5_elec_wiring_bay.png",
         {"target": [132.0, 212.0, -34.0], "yaw": 0.92, "pitch": 0.28, "distance": 280.0}, None),
        # 6. Central Dual-PSU Deck + 0.187" SendCutSend Bed Spider + 3x Binocular Load Cells
        (full_asm, "v5_dual_psu_deck.png",
         {"target": [0.0, 0.0, -64.0], "yaw": -0.35, "pitch": 1.18, "distance": 660.0}, "z=-28"),
        # 7. Complete 1/4 Corner Module ISO (Fasteners + Belts + 3D Braided Wiring Harnesses!)
        (quad_asm, "v5_quad_module_iso.png",
         {"target": [135.0, 135.0, 118.0], "yaw": -0.82, "pitch": 0.38, "distance": 740.0}, None),
        # 8. Top CPAP Y-Manifold + REAL Manufacturer STEP WS7040 Blower & BLDC Driver Closeup!
        (full_asm, "v5_top_cpap_blowers.png",
         {"target": [-18.0, 258.0, 322.0], "yaw": 2.45, "pitch": 0.42, "distance": 310.0}, None),
        # 9. Tight Underside Toolhead View (Open-Flow 2510 Shroud, CFD Twin-Cheeks, 0.080" SCS Shield)
        (th_asm, "v5_toolhead_underside.png",
         {"target": [34.0, 32.0, 92.0], "yaw": 1.38, "pitch": -0.32, "distance": 132.0}, None),
    ]

    for idx, (sc_path, fname, cam, sec) in enumerate(jobs, start=1):
        out_png = c.RENDERS_DIR / fname
        kwargs = dict(width=1600, height=1050, quality="ultra")
        if cam is not None:
            kwargs["camera"] = cam
        else:
            kwargs.update(view="top", width=1400, height=1400)
        if sec:
            kwargs["section"] = sec
        print(f"  [{idx}/{len(jobs)}] Rendering {fname} ...")
        sc.snapshot_cad(sc_path, out_png, **kwargs)
    print(f"=== ALL {len(jobs)} NATIVE VULKAN STUDIO PLATES RENDERED! ===")


if __name__ == "__main__":
    render_all_v5_plates()
