"""Quadrinator Rev v0.7.6 R3 — Native Vulkan Studio Verification Plates (Skirt I/O + 25-Harness Wiring + V-Shear Latch).

Renders 3 publication-grade verification plates into:
  - `docs/assets/build_guide/`
  - `<artifact_dir>/rev76_media/`
"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v5_common as c  # noqa: E402
import build_detail_v4_toolhead as th  # noqa: E402
from antigravity_cad import sc_client as sc  # noqa: E402

ARTIFACT_MEDIA = Path(r"C:\Users\Fish\.gemini\antigravity\brain\da2439bb-fe18-473f-95de-7487765b71e3\rev76_media")
GUIDE_MEDIA = c.PROJ_ROOT / "docs" / "assets" / "build_guide"
ARTIFACT_MEDIA.mkdir(parents=True, exist_ok=True)
GUIDE_MEDIA.mkdir(parents=True, exist_ok=True)


def _font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for p in (r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arialbd.ttf"):
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def _compose_2panel(left_png: Path, right_png: Path, out_png: Path, title_l: str, title_r: str) -> None:
    il = Image.open(left_png).convert("RGB")
    ir = Image.open(right_png).convert("RGB")
    w, h = il.size
    bar_h = 44
    gap = 6
    canvas = Image.new("RGB", (w * 2 + gap, h + bar_h), (24, 24, 27))
    canvas.paste(il, (0, bar_h))
    canvas.paste(ir, (w + gap, bar_h))
    draw = ImageDraw.Draw(canvas)
    f = _font(20)
    # Crisp dark-orange VeriMent header accent strip
    draw.rectangle([0, 0, w, bar_h], fill=(34, 34, 38))
    draw.rectangle([w + gap, 0, w * 2 + gap, bar_h], fill=(34, 34, 38))
    draw.rectangle([0, bar_h - 3, w, bar_h], fill=(217, 90, 17))
    draw.rectangle([w + gap, bar_h - 3, w * 2 + gap, bar_h], fill=(217, 90, 17))
    draw.text((16, 10), title_l, fill=(242, 242, 245), font=f)
    draw.text((w + gap + 16, 10), title_r, fill=(242, 242, 245), font=f)
    canvas.save(out_png)


def _publish(src: Path, name: str) -> None:
    shutil.copy2(src, GUIDE_MEDIA / name)
    shutil.copy2(src, ARTIFACT_MEDIA / name)
    print(f"  [SAVED] {name} -> docs/assets/build_guide/ & rev76_media/", flush=True)


def main() -> None:
    full_asm = c.CAD_DIR / "asm_quadrinator_v5.sc"
    tmp_dir = c.RENDERS_DIR / "_r3_tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)

    # 1. Plate 12: 2-Panel Modular Skirt Plates + COTS Hardware (Q4 Front-Right E-Stop/USB-A | Q1 Rear-East IEC C14)
    print("[1/3] Rendering Plate 12 (Q4 Front-Right E-Stop + USB-A & Q1 East-North IEC C14)...", flush=True)
    p12_l = tmp_dir / "12a_front_io.png"
    p12_r = tmp_dir / "12b_iec_ac.png"
    sc.snapshot_cad(
        full_asm, p12_l,
        camera={"target": [192.0, -255.0, -58.0], "yaw": -0.35, "pitch": 0.16, "distance": 260.0},
        width=920, height=760, quality="fine",
    )
    sc.snapshot_cad(
        full_asm, p12_r,
        camera={"target": [266.0, 204.0, -60.0], "yaw": -2.28, "pitch": -0.02, "distance": 255.0},
        width=920, height=760, quality="fine",
    )
    out12 = tmp_dir / "12_skirt_front_io_and_iec_ac.png"
    _compose_2panel(
        p12_l, p12_r, out12,
        "Q4 FRONT-RIGHT SKIRT: 22mm E-STOP + 29mm USB-A 3.0 BULKHEAD (0% OV)",
        "Q1 REAR-EAST SKIRT: IEC C14 (SOCKET-DOWN + 90° C13; QD SPOOL OFF FOR SWITCH)",
    )
    _publish(out12, "12_skirt_front_io_and_iec_ac.png")

    # 2. Plate 13: Full Under-Bed Cutaway (Z = -28 mm) showing Central Dual-PSU Deck + ALL 25-Harness 3D Wiring!
    print("[2/3] Rendering Plate 13 (Under-Bed Cutaway Z=-28: Central Dual-PSU Deck + 25-Harness 3D Wiring)...", flush=True)
    out13 = tmp_dir / "13_underbed_25harness_wiring_and_cpap.png"
    sc.snapshot_cad(
        full_asm, out13,
        camera={"target": [18.0, -14.0, -64.0], "yaw": -0.38, "pitch": 1.15, "distance": 640.0},
        section="z=-28",
        width=1600, height=1050, quality="fine",
    )
    _publish(out13, "13_underbed_25harness_wiring_and_cpap.png")

    # 3. Plate 14: 2-Panel SE Front Door Magnetic Catch + Molded 0%-Overhang V-Shear Locator Lug (3/4 + Z=0 Hatched Section!)
    print("[3/3] Rendering Plate 14 (SE Front Door V-Shear Locator Lug + Receiver Pocket 3/4 & Hatched Z=0 Section)...", flush=True)
    latch_asm = tmp_dir / "_tmp_vshear_closeup.sc"
    # Build ultra-clean focused sub-assembly at local Z=0 (mated LatchFrame + Handle + Magnet pair + local PC slices!)
    m_pc_e = th.rot_z_matrix(270.0, dz=-144.5)
    m_pc_s = th.rot_z_matrix(180.0, dy=-3.90, dz=-1.50 - 144.5)
    sc.run_script([
        sc.insert_design(c.PARTS_DIR / "01_front_door_latch_frame.sc", name="Latch_Frame", parent=0),
        sc.insert_design(c.PARTS_DIR / "01_front_door_handle.sc", name="Door_Handle", parent=0),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Panel_East", parent=0, matrix=m_pc_e),
        sc.insert_design(c.PARTS_DIR / "02_panel_side_pc.sc", name="Door_Front_PC", parent=0, matrix=m_pc_s),
        # Represent the two mated Ø10x3 N52 nickel magnets seated inside their Ø10.10 pockets (0.15 mm recessed!)
        *th.cyl_y_cmds("Mag_Catch_Frame", 258.5, 0.0, -274.05, -271.05, 10.0, color=[205, 212, 220]),
        *th.cyl_y_cmds("Mag_Catch_Door",  258.5, 0.0, -277.75, -274.75, 10.0, color=[205, 212, 220]),
    ], save_file=latch_asm, force_overwrite=True)

    p14_l = tmp_dir / "14a_vshear_34.png"
    p14_r = tmp_dir / "14b_vshear_sec.png"
    sc.snapshot_cad(
        latch_asm, p14_l,
        camera={"target": [256.0, -266.0, 0.0], "yaw": -0.68, "pitch": 0.34, "distance": 115.0},
        width=920, height=760, quality="fine",
    )
    sc.snapshot_cad(
        latch_asm, p14_r,
        camera={"target": [262.0, -273.5, 0.0], "yaw": -0.02, "pitch": 1.48, "distance": 62.0},
        section="z=0",
        width=920, height=760, quality="fine",
    )
    latch_asm.unlink(missing_ok=True)
    out14 = tmp_dir / "14_front_door_vshear_latch_closeup.png"
    _compose_2panel(
        p14_l, p14_r, out14,
        "SE FRONT DOOR CATCH + MOLDED V-SHEAR HANDLE (3/4 EXTERIOR)",
        "Z=0 HATCHED SECTION: V-SHEAR LUG + 0.22mm FLANK GAP + N52 MAGNETS",
    )
    _publish(out14, "14_front_door_vshear_latch_closeup.png")
    print("=== ALL 3 REV v0.7.6 R3 VERIFICATION PLATES COMPLETE! ===", flush=True)


if __name__ == "__main__":
    main()
