"""Lists rounds that stop short, corners that miss each other, and sharp inside corners in every made part.

Needs VeriMent on the path. Run from the project folder: python cad/check_fillets.py [part name]
The same check runs with the others as `env-grade system.yaml --check mech.fillets`.
"""

import sys
import tempfile
from pathlib import Path

from env_core import cad_surface, fillet_audit

PARTS = Path(__file__).resolve().parent / "parts"

for f in sorted(PARTS.glob("01_*.sc")):
    if len(sys.argv) > 1 and sys.argv[1] not in f.stem:
        continue
    with tempfile.TemporaryDirectory() as td:
        for body, surface in cad_surface.export(f, Path(td), chord=0.05).items():
            found = fillet_audit.audit(surface)
            print(f"{f.stem}: {len(found) or 'clean'}")
            for q in found if len(sys.argv) > 1 else [q for q in found if q["kind"] != "inside"]:
                print(f"   {q['at']}  {q['text']}")
