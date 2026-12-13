import urllib.request, os

# Direct raw.githubusercontent.com checks for well-known public 3D printer COTS STEP files
urls = {
    "RPi4B_Step.step": [
        "https://raw.githubusercontent.com/NabuCasa/yellow-3dshapes/main/RaspberryPi4B.step",
        "https://raw.githubusercontent.com/VoronDesign/Voron-Parts/main/DIN_Mounts/Misc/_CAD/Raspberry_Pi.step",
    ],
    "T250_v1_final.step": [
        "https://raw.githubusercontent.com/MSzturc/T250/main/CAD/T250-v1.0-final.step",
    ],
    "A4T_HE_Duct_ReVolcano.step": [
        "https://raw.githubusercontent.com/Armchair-Heavy-Industries/A4T/main/CAD/Hotend%20Fan%20Ducts/A4T%20HE%20Duct%20-%20ReVolcano.step",
    ],
    "XolPAP_Ducts.step": [
        "https://raw.githubusercontent.com/Armchair-Heavy-Industries/Xol-Toolhead/main/CAD/parts/XolPAP_Ducts.step",
    ],
}

for fname, ulist in urls.items():
    out = os.path.join("cad/imports", fname)
    if os.path.exists(out) and os.path.getsize(out) > 1000:
        print(f"EXISTS {fname} ({os.path.getsize(out)/1024:.0f} KB)")
        continue
    for u in ulist:
        try:
            req = urllib.request.Request(u, headers={"User-Agent": "Quadrinator/5.0"})
            with urllib.request.urlopen(req, timeout=15) as r:
                data = r.read()
                if len(data) > 500 and b"ISO-10303-21" in data[:1000]:
                    with open(out, "wb") as f:
                        f.write(data)
                    print(f"OK {fname} ({len(data)/1024:.0f} KB) <- {u}")
                    break
        except Exception as e:
            print(f"FAIL {fname} <- {u}: {e}")
