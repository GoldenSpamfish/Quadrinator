import re
from pathlib import Path

for name in ["n3d_main_reference.step", "WS7040_24_v200N_CPAP.step", "WS7040_BLDC_Driver.step", "Omron_D2F_Dock.step", "Goliath_Mockup_AIR.step", "MIC6_Bed_250.step", "BTT_SKR_Pico_V1.0.step"]:
    p = Path("cad/imports") / name
    txt = p.read_text(errors="ignore")
    prods = sorted(set(re.findall(r"PRODUCT\('([^']+)'", txt)))
    print(f"=== {name} ({p.stat().st_size/1024:.0f} KB): {len(prods)} PRODUCTs ===")
    for pr in prods[:25]:
        print("  -", pr)
    if len(prods) > 25:
        print(f"  ... (+{len(prods)-25} more)")
