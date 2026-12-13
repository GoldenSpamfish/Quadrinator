import urllib.request, json, os

# Query GitHub code/tree API for clean individual COTS STEP files across well-known 3D printer & hardware STEP libraries
repos = [
    ("VoronDesign/Voron-Trident", "main"),
    ("VoronDesign/Voron-2", "Voron2.4"),
    ("VoronDesign/Voron-0", "Voron0.2"),
    ("Rat-Rig/V-Core-3", "main"),
    ("Rat-Rig/V-Minion", "main"),
    ("VzBoT3D/VzBoT-Vz235", "main"),
    ("Armchair-Heavy-Industries/Archetype", "main"),
    ("bigtreetech/BIGTREETECH-TMC5160-V1.0", "master"),
    ("bigtreetech/EBB", "master"),
    ("mellow-3d/Fly-SHT", "main"),
    ("lhndo/LH-Stinger", "main"),
]

# Also try direct known raw URLs for common COTS CAD STEP libraries
cots_repos = [
    ("danzimmerman/3d-printer-cad", "main"),
    ("fysetc/FYSETC-STEP", "main"),
    ("GrabCAD", ""),
]

found = {}
for repo, branch in repos:
    url = f"https://api.github.com/repos/{repo}/git/trees/{branch}?recursive=1"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "Quadrinator-CAD/5.0"})
        with urllib.request.urlopen(req, timeout=10) as r:
            data = json.loads(r.read().decode())
            for item in data.get("tree", []):
                p = item["path"]
                pl = p.lower()
                if pl.endswith(".step") or pl.endswith(".stp"):
                    if any(k in pl for k in ["mgn", "nema", "lrs", "mean", "ssr", "rpi", "raspberry", "fan", "2510", "4010", "3010", "608", "f695", "pulley", "gt2", "t8", "leadscrew", "chc", "volcano", "hotend", "rapido", "dragon", "tmc", "5160", "octopus", "manta", "ebb", "extruder", "orbiter", "sherpa"]):
                        found[f"{repo}/{p}"] = (item.get("size", 0), f"https://raw.githubusercontent.com/{repo}/{branch}/{urllib.parse.quote(p)}")
    except Exception as e:
        print(f"Skip {repo}: {e}")

print(f"Found {len(found)} COTS STEP candidates:")
for k, (sz, u) in sorted(found.items())[:80]:
    print(f"  {sz/1024:7.1f} KB  {k}")
with open("cad/imports/_gh_cots_v5.json", "w") as f:
    json.dump({k: {"size": sz, "url": u} for k, (sz, u) in found.items()}, f, indent=2)
