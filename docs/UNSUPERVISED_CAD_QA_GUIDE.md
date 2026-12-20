# Unsupervised Multi-Hour CAD QA, Vision-Critic & Self-Healing Loop Guide

Reusable cross-project harness (`Quadrinator`, `Squid`, or any SolidCraft/VeriMent hardware repo) that pairs **zero-false-positive 3D geometry QA**, **hash-pinned Multimodal Aesthetic Vision Critics**, **regression blocking**, and **bounded retry escalation** so agents can iterate unsupervised for hours without drifting into ugly CAD or thrashing on false positives.

---

## Architecture (3 Files in `sim/`)

1. **[sim/visual_geometry_qa.py](file:///c:/Engineering/Quadrinator/sim/visual_geometry_qa.py) (v2.0 Engine):**
   - Runs `agcad-dfm`, `solvers/thin_wall_audit.py`, `solvers/seam_protrusion_audit.py` + 5 custom detectors (`BUILDPLATE_FILLET_OVERHANG`, `BORE_SIDEWALL_BLOWTHROUGH`, `FLOATING_OR_GAPPED_RIB_NUB`, `EXCESSIVE_SHARP_UNFILLETED_EDGES`, `SILLY_NOTCH_OR_CANTILEVER_NUB`).
   - **Precision Filters (Logged Transparently in `suppressed_false_positives`):**
     - `POCKET_CORNER_FILLET_FP`: Local concave cylinder arc-sweep `< 190°` suppresses fake `HOLE_BREACHED` on Warren-truss pocket corners (`~169°`) while preserving real breached bores (`~356°`, verified on Squid `04_tailboom_modules.sc`).
     - `WIRE_CHASE_TEE_FP`: Suppresses non-fastener large channel (`Ø >= 7.5 mm`) orthogonal T-junctions while keeping all fastener/heat-set bores (`<= 7.0 mm`) strict.
     - **Process-Aware Sheet-Metal/CNC Exemption:** Classifies `fdm | sheetmetal | cnc` from filename & `system.yaml` so bent aluminum (`02_scs_*`) never triggers FDM flat-ceiling or buildplate-fillet false alarms.
   - Renders **6-panel Pathology Macro Sheets** (`qa_<part>.png`) + optional **2×2 Studio-Clay Orthographic Silhouette Sheets** (`qa_ortho_<part>.png`).

2. **[sim/unsupervised_cad_gate.py](file:///c:/Engineering/Quadrinator/sim/unsupervised_cad_gate.py) (Stateful Commit Gate + Non-Blocking Steering):**
   - **Incremental SHA-256 Cache (`qa_state.json`):** Unchanged `.sc` files finish in `0.0 s`; editing a `.sc` file automatically invalidates its prior Vision Critic approval.
   - **Regression Blocker:** Flags `REGRESSION_DETECTED` if an edit drops `min_wall_mm` (`> 0.12 mm` below `1.55 mm`), introduces a new `CRITICAL` / `BUILDPLATE_FILLET_OVERHANG` / `DETACHED_FLOATING_BODY`, or spikes `pathology_score` by `+25`.
   - **Bounded Retry Budget (`--max-retries 3`):** Escalates non-converging parts to `ESCALATE_TO_HUMAN` (exit code `3`) instead of burning tokens forever.
   - **Non-Blocking Check-In & Steering (`steering_overrides.json`):**
     - `checkpoint`: stages latest studio-clay macro/ortho sheets + hero renders into `<artifact_dir>/checkpoints/round_N/` and publishes a skim-first `live_checkpoint.md` with trajectory tables & open engineering decisions (`auto_default` listed clearly!).
     - `steer`: freezes/unfreezes approved parts (`FROZEN_BY_HUMAN`), records human decisions (`DECIDED_BY_HUMAN`), and injects persistent `taste_notes` into BOTH Vision Critic & CAD Fixer prompts.
     - `decisions`: registers architectural trade-offs with safe `auto_default` choices (`--add`), or auto-applies defaults (`--apply-defaults` -> `AUTO_DEFAULTED`, reversible anytime!) once a grace window elapses while you're AFK.
   - **Exit Codes:** `0` = all active parts `APPROVED` / `FROZEN_BY_HUMAN` · `2` = `RETRY_FIX` or `DISPATCH_VISION_CRITIC` · `3` = `ESCALATE_TO_HUMAN`.

3. **[sim/workflow_unsupervised_cad_loop.py](file:///c:/Engineering/Quadrinator/sim/workflow_unsupervised_cad_loop.py) (Antigravity `run_workflow` Orchestrator):**
   - Automates up to `max_rounds` of: `check` → **parallel read-only Multimodal Vision Critics** (honoring `steering_overrides.json`) → hash-pinned `record-vision` → targeted CAD Fixer → **`checkpoint` screenshot publication** → final read-only Adversarial Auditor.
   - Supports **`single_round_mode=True`** so a `/goal` parent session can publish live screenshot check-ins and give you a non-blocking intervention window between rounds without ever stalling overnight!

---

## Two-Speed Non-Blocking "Check-In & Continue" Pattern (Zero-Lag Visual Loops!)

Instead of forcing you to open SolidCraft & reload from disk — or wasting 3 minutes idling on every routine update — check-ins run at **two speeds**:

```
Round N (run_workflow, single_round_mode=True)
   └─> Math QA + Parallel Vision Critics + CAD Fixer + `checkpoint` (stages fresh PNGs -> live_checkpoint.md)
         └─> Parent posts a crisp 3-line visual update + link to live_checkpoint.md in chat
               ├── ROUTINE PROGRESS UPDATE (0 open engineering forks, confident direction):
               │      Wait = 0s! Immediately launches Round N+1 while you browse screenshots in chat!
               │      (Any message you send mid-round is queued and absorbed via `steer` at the next boundary.)
               └── OPEN ENGINEERING DECISION (`pending_decisions > 0`):
                      Parent waits 60s via `schedule(DurationSeconds=60, TimerCondition="any")`!
                        ├── Reply within 60s -> timer cancels immediately -> `steer` applies your choice!
                        └── AFK / no reply  -> 60s elapses -> `decisions --apply-defaults` logs reversible choice & continues!
```

Every `AUTO_DEFAULTED` choice is flagged in the final walkthrough so if you step away, you come back to both converged CAD AND a crisp list of any reversible forks taken while you were away.

---

## Quick-Start Commands

### 1. Fast Incremental Per-Part Commit Check (After Any CAD Edit)
```powershell
$env:SOLIDCRAFT_EXE = "C:\Users\Fish\AppData\Local\Programs\SolidCraft\solidcraft-cli.exe"
$PY = "C:\Engineering\VeriMent\.venv\Scripts\python.exe"
& $PY sim/unsupervised_cad_gate.py check `
  --project c:\Engineering\Quadrinator `
  --out-dir reports\unsupervised_qa `
  --waive-flat-ceilings --aesthetic-sheet --max-retries 3
```

### 2. Live Steering, Trade-Off Decisions & Visual Check-In
```powershell
# Register an architectural trade-off with a safe AFK auto-default:
& $PY sim/unsupervised_cad_gate.py decisions --out-dir reports\unsupervised_qa `
  --add --id DEC-01 --part 02_scs_ztruss_beam `
  --question "Keep single tapered triangle (119 Hz) or restore Warren web (135 Hz)?" `
  --options "single_triangle,warren_web" --auto-default "single_triangle"

# Publish staged visual check-in artifact (`live_checkpoint.md` + thumbnails; 0s wait if no pending decisions, 60s if pending):
& $PY sim/unsupervised_cad_gate.py checkpoint --out-dir reports\unsupervised_qa `
  --artifact-dir <ArtifactDir> --round 1 --grace-seconds 60

# Steer live anytime (freeze parts, decide trade-offs, inject taste directives):
& $PY sim/unsupervised_cad_gate.py steer --out-dir reports\unsupervised_qa `
  --freeze 02_scs_ztruss_beam --decide "DEC-01=single_triangle" `
  --note "Never fillet FDM buildplate edges; always use 0.5mm chamfers"

# Or auto-apply safe defaults after 60s if AFK:
& $PY sim/unsupervised_cad_gate.py decisions --out-dir reports\unsupervised_qa --apply-defaults
```

### 3. Launch a Multi-Hour Unsupervised Run with Live Visual Updates (`/goal`)
Start a `/goal` prompt in chat with:
> *"Run `sim/workflow_unsupervised_cad_loop.py` via `run_workflow` on `c:\Engineering\Quadrinator` in **Check-In & Continue** mode (`single_round_mode=True`, `max_rounds=4`, `aesthetic_sheet=True`, `waive_flat_ceilings=True`, `grace_seconds=60`). After each round, publish `live_checkpoint.md` with fresh renders and send me a short chat update so I can inspect the CAD without opening SolidCraft. If there are no open engineering decisions and you're confident in the direction, **don't wait (`0s`)** — launch the next round right away (and absorb any chat message I send at the next boundary via `steer`). Only if there is a genuine open architectural decision, wait `60s` with `schedule(DurationSeconds=60, TimerCondition='any')`, then `decisions --apply-defaults` and continue autonomously until converged."*
