# VeriMent Promotion Queue — Quadrinator

Reusable solver/linter/workflow improvements built and verified in Quadrinator, formatted for VeriMent's automated promotion evaluator.

---

## 1. `[PROMOTED -> VeriMent v0.9.3]` Autonomous CAD Pathology Scanner v2.0 & Vulkan Auto-Macro / Ortho Silhouette Engine (`env-visual-qa`)
- **Source:** `c:\Engineering\Quadrinator\sim\visual_geometry_qa.py`
- **Target in VeriMent:** `solvers/visual_geometry_qa.py` + CLI entry point `env-visual-qa`
- **Purpose:** Closes the exact gap between deterministic CAD linters and human visual inspection so agents can run unsupervised for hours across ANY hardware project (3D printers, ROVs, drones, robotics) and catch weird/ugly geometry defects before a human ever opens the viewport.
- **Unified Engine + Precision Filters + Studio-Clay Sheets:**
  - Integrates `agcad-dfm`, `solvers.thin_wall_audit`, and `solvers.seam_protrusion_audit.audit_mesh_transitions` with **5 zero-hardcoding detectors**:
    1. `BUILDPLATE_FILLET_OVERHANG`: Detects curved overhang fillets touching the FDM buildplate plane (`std(slope) >= 5.5°`, overhang `>= 58°` within `h <= 0.45 mm` of bed) instead of a crisp `0.4–0.6 mm` 45° chamfer.
    2. `BORE_SIDEWALL_BLOWTHROUGH` (`CRITICAL`): Escalates `HOLE_FILLET_COLLISION` / `HOLE_BREACHED` + pure-mesh non-planar cylindrical bore-to-fillet intersections (`nonplanarity >= 0.22 mm`, `Ø2.2–12.5 mm`).
    3. `FLOATING_OR_GAPPED_RIB_NUB`: Multi-body shell count check (`shells > expected_bodies`) + X/Y/Z multi-slice narrow air-gap detector (`0.04–1.45 mm` gap between a thin rib/fin and parent wall).
    4. `EXCESSIVE_SHARP_UNFILLETED_EDGES`: Quantifies raw 90° exterior edge ratio above the buildplate chamfer band to catch unfilleted blocky FDM parts.
    5. `SILLY_NOTCH_OR_CANTILEVER_NUB`: Detects compact sharp-edged protruding box nubs / stepped cut-ins (`span 2.5–12 mm`, `>= 4` clustered unfilleted 90° tip edges around a concave root).
  - **Transparent False-Positive Filtering (`suppressed_false_positives`):**
    - `POCKET_CORNER_FILLET_FP`: Local concave cylinder arc-sweep measurement (`_measure_local_bore_arc_sweep`) filters open pocket-corner fillets (`arc_sweep < 190°`, e.g., Warren-truss `R4.5 mm` corners at `169.2°`) while preserving real breached circular bores (`356.4°` on Squid `04_tailboom_modules.sc`).
    - `WIRE_CHASE_TEE_FP`: Filters large non-fastener channel T-junctions (`Ø >= 7.5 mm`, multi-axis `ortho < 68%`) while keeping all fastener/heat-set bores strict.
    - **Process-Aware Classification (`classify_part_process`):** Auto-detects `fdm | sheetmetal | cnc` from filename & `system.yaml` and disables FDM flat-ceiling/buildplate checks on metal parts (plus `--waive-flat-ceilings` for dual-extruder H2D prints).
  - Renders **6-panel Minimal Dark Engineering studio-clay Pathology Macro Contact Sheets** (`qa_<part>.png`) + optional **2×2 Orthographic Silhouette Sheets** (`qa_ortho_<part>.png`) for aesthetic Vision Critic evaluation.
- **Test Evidence (Verified Cross-Project Across BOTH Quadrinator & Squid):**
  - **Quadrinator v2.0 Live Test (`6` representative parts + `20`-part sweep):** Caught severed floating barb on `01_cpap_top_manifold.sc` (`0.34 mm` / `135.9 mm` knife-edge → fixed to `1.67 mm` / `0.0 mm`); filtered `2/2` `POCKET_CORNER_FILLET_FP` on `01_frame_base_q1.sc` (`CRITICAL → DISPATCH_VISION_CRITIC`); exempted bent aluminum `02_scs_ztruss_beam.sc` (`APPROVED`, `score=0`, `0` flat-ceiling FPs); still caught real `1.500 mm` thin web on `01_belt_tensioner_q1.sc` (`RETRY_FIX`) and `4.6 mm` knife-edge on `01_crossing_lower_pacf.sc`.
  - **Squid Underwater ROV Recall Canary (read-only, zero code changes):** Immediately caught `[CRITICAL] BORE_SIDEWALL_BLOWTHROUGH @ [-692.8, 4.3, 3.0]` (`Ø10.5 mm`, `arc_sweep = 356.4°`, `RETRY_FIX`) on `04_tailboom_modules.sc` (`100%` precision on Quadrinator + `100%` recall on Squid!).

---

## 2. `[PROMOTED -> VeriMent v0.9.3]` Stateful Unsupervised CAD Commit Gate, Non-Blocking Human Check-Ins & `run_workflow` Loop (`env-cad-gate`)
- **Source:** `c:\Engineering\Quadrinator\sim\unsupervised_cad_gate.py`, `c:\Engineering\Quadrinator\sim\workflow_unsupervised_cad_loop.py`, `c:\Engineering\Quadrinator\docs\UNSUPERVISED_CAD_QA_GUIDE.md`
- **Target in VeriMent:** `solvers/unsupervised_cad_gate.py` + `workflows/unsupervised_cad_loop.py` + CLI `env-cad-gate`
- **Purpose:** Enables long-running unsupervised CAD iteration (`/goal` or `run_workflow`) with incremental SHA-256 caching, automatic regression blocking, hash-pinned Multimodal Aesthetic & Mechanical Vision Critic approvals, bounded retry escalation (`max_retries = 3` → `ESCALATE_TO_HUMAN`), AND **Two-Speed Non-Blocking "Check-In & Continue" Human Steering** (`checkpoint`, `steer`, `decisions --auto-default`, `single_round_mode`): publishes fresh in-chat renders (`live_checkpoint.md`) with **`0s` wait** (immediate continuation!) on routine confident progress updates so the user stays looped in without reopening SolidCraft, and a brief **`60s` grace window** (`schedule(DurationSeconds=60, TimerCondition="any")`) ONLY when an open engineering trade-off exists (auto-applying reversible defaults if AFK!).
- **Test Evidence:**
  - Live Quadrinator 6-part check (`333.7 s` cold → **`0.0 s`** warm `6/6` cached), live Squid canary (`RETRY_FIX` exit code `2`), `vision-prompt` generation, hash-pinned `record-vision` (`01_crossing_upper_pacf` → `APPROVED`), unit tests verifying **4/4 synthetic regressions caught** + `ESCALATE_TO_HUMAN` at attempt `3/3`, live CLI verification of `decisions --add`, `steer --freeze --note`, `checkpoint` (`live_checkpoint.md` + staged thumbnails), and `decisions --apply-defaults`, plus AST compile check on `workflow_unsupervised_cad_loop.py` (`PASS`).

---

## 3. `[PROMOTED -> VeriMent v0.9.3]` Fix `agcad-dfm` False-Positive `HOLE_BREACHED` on Acute Warren-Truss Pocket Corners
- **Source:** `_measure_local_bore_arc_sweep()` in `c:\Engineering\Quadrinator\sim\visual_geometry_qa.py`
- **Target in VeriMent:** `cad_adapters/solidcraft/engine/dfm_lint.py` (Check 1 `HOLE_BREACHED` around lines 835–861)
- **Root Cause & Verified Fix Spec:** Acute rounded triangle vertices (`R2.6–R4.5 mm`) inside Onshape-`Lighten` Warren-truss lightening pockets (`01_frame_base_q1`, `01_frame_tower_q1`, `01_lgantry_box_q1`) have concave cylindrical arc sweep `~169°` (`ortho ~ 35%`), whereas real breached fastener/counterbore holes (e.g., Squid `04_tailboom_modules.sc` `Ø10.5 mm`) have `arc_sweep = 356°` (`ortho = 69%`). Check `arc_sweep >= 190°` (or closed 360° cylinder) before emitting `CRITICAL HOLE_BREACHED`, while keeping `HOLE_FILLET_COLLISION` / non-planar bore blowthroughs `CRITICAL`.
- **Test Evidence:** Measured `169.2° / 169.4°` on `01_frame_base_q1.stl` vs `356.4°` on Squid `04_tailboom_modules.stl`; `0` false positives on Quadrinator Frame Base and `100%` recall on Squid Tailboom.

---

## 4. `[PROMOTED -> VeriMent v0.9.3]` Exempt Sheet-Metal & CNC Parts from FDM Flat-Ceiling Checks in `thin_wall_audit.py`
- **Source:** `classify_part_process()` in `c:\Engineering\Quadrinator\sim\visual_geometry_qa.py`
- **Target in VeriMent:** `solvers/thin_wall_audit.py` (lines 645–685)
- **Root Cause & Verified Fix Spec:** `solvers/thin_wall_audit.py` currently evaluates `flat_ceiling_area_mm2 >= 2000 mm²` unconditionally on ALL meshes in `manufacturing/stl/`, falsely failing bent aluminum sheet-metal parts (e.g. `02_scs_ztruss_beam.stl` `4,001 mm²`). Auto-detect `sheetmetal`/`cnc` parts from filename (`02_scs_*`) or `system.yaml` `manufacturing` metadata and pass `check_flat_ceilings=False` for non-FDM parts (plus respect project-level dual-extruder support waivers).
- **Test Evidence:** Live test on `02_scs_ztruss_beam.sc` cleanly classified `process=sheetmetal` and passed with `score=0`, `min_wall=2.02 mm`, `0` flat-ceiling false alarms.

---

## 5. `[PROMOTED -> VeriMent v0.9.3]` Standardize Buildplate Chamfer Rule & Onshape-Lighten Warren-Truss Style in `solidcraft-cad-engineering/SKILL.md`
- **Target in VeriMent:** `skills/solidcraft-cad-engineering/SKILL.md`
- **Rules to Codify:**
  1. **Zero Buildplate Fillets:** Never place fillets on edges bordering an FDM part's buildplate face (causes 70–85° first-layer overhang curling & elephant's foot). Always use a crisp `0.4–0.6 mm` 45° chamfer (`tangent_chain=True`) on buildplate-touching edges, reserving rolling fillets for non-buildplate edges.
  2. **Onshape-Lighten Warren-Truss Pocket Standard:** Offset the outer perimeter of the structural face cleanly toward the edges, divide the cutout region with Warren-truss diagonal struts (generous strut spacing & depth, low triangle density), cut-extrude the pockets, fillet all sharp interior corners + pocket inner floor/walls, and finish outer pocket rims with a crisp `0.50 mm` chamfer.

---

## 6. `[PROMOTED -> VeriMent v0.9.3]` 3D Camera Line-of-Sight & FOV Occlusion Raycast Gate (`env-camera-fov`)
- **Source:** Verified raycast & Vulkan POV probe pattern tested on `Quadrinator` `01_bed_cam_mount.sc` (`asm_quadrinator_v5.sc`, `254k` occluder tris)
- **Target in VeriMent:** `solvers/camera_fov_audit.py` (reusable for 3D printer bed cams, ROV optical/sonar domes, drone gimbals)
- **Purpose:** Catches cameras that pass static collision checks (`0` B-Rep hits) yet miss their target or get heavily occluded by gantries/hoses/arms.
- **Test Evidence:** Immediately revealed that Quadrinator's top-beam `42°` Bed AI Camera (`[222.7, 88.0, 394.6]`) aims past the bed at `X = -195.6 mm` and loses `31%` of Layer 1 visibility (`117/169 = 69%` unobstructed bare, `~50%` with hoses) to `Z ~ 104 mm` Z-truss arms & gantries, while proving a low-chamber mount at `Z = 25–45 mm` sits strictly below `Q1_LGantry_Box` (`Z_min = 51.8 mm`) with **`100%` (`169/169`) unobstructed Layer-1 FOV**.

---

## 7. `[PROMOTED -> VeriMent v0.9.3]` 1:1 Vendor-Datasheet BOM-to-CAD Reference Parity Gate & Supplier Consolidation Playbook
- **Source:** `c:\Engineering\Quadrinator\docs\HARDWARE_BOM.md`, `c:\Engineering\Quadrinator\docs\hardware_bom.csv` (verified against `cad/parts/00_ref_*.sc`, `cad/parts/03_*.sc`, and real vendor datasheets)
- **Target in VeriMent:** `skills/veriment-design-playbook/SKILL.md` + `skills/adversarial-hardware-critic/SKILL.md` (mandatory Gate-1 pre-spend check)
- **Purpose:** Prevents ordering hardware that silently mismatches placeholder CAD references (e.g., wrong PSU case size, wrong POM nut bolt circle, wrong collar width, non-standard dowel pin length, wrong fan screw size, or fictional custom heatsinks) while keeping carts consolidated to minimal suppliers (McMaster-Carr + Amazon + 1 consolidated specialty vendor).
- **Test Evidence:** Live audit on Quadrinator Rev `v0.7.2` programmatically extracted exact CAD bolt/insert totals and caught **8 real-world COTS-vs-CAD mismatches** before spend (`Mean Well LRS-600-24` Case 292 `225×124×41`, `LRS-350-48` `150×50` M4, T8×8 2-flat POM nut `Ø16 mm` PCD, McMaster `6436K11` `Ø16×8` collar, McMaster `98381A261` `Ø5×6` dowels, `GT2 20T` `16 mm` pulley / `10 mm` idler, `2510` fan `Ø2.8 mm` / `M2.5×14`, and direct-to-aluminum `Omron G3NB-210B-1` `47.6 mm` M4 pitch) — all 8 fixed in CAD and verified with **`0` B-Rep hits across `1,998` pairs** & **`57/57` assembleability PASS**.

---

## 8. `[PROMOTED -> VeriMent v0.9.4]` Hybrid SolidCraft `0.68.0` Warm HTTP MCP + TypeScript Code Mode, `body_topology` Discovery & Native Cutout Pipeline
- **Source & Target in VeriMent (Already Integrated Live):**
  - `cad_adapters/solidcraft/engine/sc_client.py` + `__init__.py` (version `0.3.0`)
  - `cad_adapters/solidcraft/engine/wiring_cutout.py` (`render_transparent_cutout` + `crop_alpha_png` + `cutout` CLI)
  - `cad_adapters/solidcraft/engine/part_gallery.py` (warm MCP multi-view session + `--cold` fallback)
  - `env_core/backends.py` + `templates/project.gitattributes` (`diff=solidcraft` for `solidcraft-cli textconv`)
  - `plugin/skills/{solidcraft-cad-engineering,wiring-diagram-workbench}/SKILL.md` + synced `.claude/skills/` & installed Antigravity plugin
  - `tests/test_solidcraft_068_hybrid.py`
- **Architecture & Capabilities Added:**
  - Zero-dependency persistent Streamable HTTP MCP client (`SolidCraftSession` / `warm_session`) supporting headless (`--headless`) and live desktop app (`--connect 127.0.0.1:27878`) sessions with full `agcad-collab` `HumanEditConflictError` & `.sc_backups/` protection on save (`relative` package import fix eliminating dual `antigravity_cad` vs `cad_adapters.solidcraft.engine` exception aliasing).
  - Live `body_topology` & `find_edges` spatial filtering, atomic `run_script(dry_run=True)` Code Mode (`run_ts`, `probe_fillets`), warm GPU `screenshot()`, `doc.open`, `file.save` (`linked_bodies=False`), `textconv`, full `0.68.0` `fillet_edges`/`chamfer_edges` kwargs (`type="curvature"`, `turn="swept"`, `two_distance`, `distance2`, `angle`, `flip`), `save_design_cmd`, `print_face_cmd`, `intended_contact_cmd`, and scoped fail-closed `check_interference(..., against, skip_within, exclude_pairs, budget_s, ignore_thread_engagement, fail_on_unchecked)`.
  - Preserves deterministic Python CAD generators (`sc_client.run_script`), `agcad-collab`, `agcad-dfm`, `agcad-sketch-audit`, and exhaustive `thin_wall_audit.py` as the fail-closed build & QA layer after observing `0.68.0` `inspect.thickness` self-throttling (`96 / 18,646` points) and `inspect.overhang.report` stalls (`78.2 s`) on complex spline lofts.
- **Test & Benchmark Evidence:**
  - **Pytest + Backends:** `12/12` passed (`tests/test_solidcraft_068_hybrid.py`, `tests/test_solidcraft_cad.py`, `tests/test_wiring_cutout.py` in `175.09 s`), and `env-backends.exe` reports `[READY] SolidCraft CLI | SolidCraft 0.68.0 — Warm HTTP MCP, Code Mode, G2 Fillets & --transparent`.
  - **Side-by-Side Toolhead Benchmark (`183`-feature `01_crossing_lower_pacf.sc`):** `inspect_design` `21.0 ms` vs `12,099 ms` (`576×`), `measure` `1,056.6 ms` (`11.5×`), `body_topology` `824.5 ms` (exposed the `0.19 mm`/`0.02 mm` `ArmL` sliver), warm GPU `screenshot` `79–1,328 ms` (`9×–55×`), 4-part sweep `28.0 s` vs `69.0 s` (`2.47×`), 5-probe `probe_fillets(dry_run=True)` `5,697.6 ms` vs `63,825.7 ms` cold CLI (**`11.2×`**), `textconv` `885 ms`.
  - **Live Quadrinator Dogfooding:** Unlocked symmetric `R=2.50 mm` CPAP arm blends, `R=1.50/1.20 mm` internal Y-splitter fillets, G2 bellmouths, and `0`-hit clearance across `audit_v6_toolhead.py` (`0` gantry/swept hits, `320/320` sealed lumen), `asm_toolhead_detail.sc` (`0` hits / 46), `asm_quadrinator_q1_stage1.sc` (`0` hits / 608), and `asm_quadrinator_v5.sc` (`0` hits across 14 changed ductwork bodies).

---

## 9. `[READY / TESTED]` Default Bundled Pin-Mapped All-CAD Wiring Standard + Browser-Exact `getBBox()` Obstruction Linter (`wiring_lint.py`)
- **Submitted to Central Queue:** `C:\Engineering\VeriMent\PROMOTION_QUEUE.md` (Open Items — `[READY / TESTED]`)
- **Source & Staged Targets in VeriMent:**
  - `cad_adapters/solidcraft/engine/wiring_lint.py` + `tests/test_wiring_lint.py` + `cad_adapters/solidcraft/engine/__init__.py`
  - `plugin/skills/wiring-diagram-workbench/SKILL.md` + `.claude/skills/wiring-diagram-workbench/SKILL.md` (unified with SolidCraft `0.68.0` `--transparent` cutout step)
  - `AGENTS.md` + `plugin/rules/AGENTS.md` (promotes Hybrid Bundled Mode B + mandatory `0`-error `wiring_lint.py` gate as VeriMent default; optional `agcad-wiring-lint` CLI entry in `pyproject.toml` + `CLAUDE.md` item `#5` left for promotion agent merge)
  - Reference HTML workbench: `c:\Engineering\Quadrinator\docs\quadrinator_wiring_allcad.html` (`477.1 KB`, `sha256=09a7502183bcaaae`)
- **Capabilities:**
  - Pure-stdlib headless Edge/Chromium SVG `getBBox()` + `2 px` polyline linter enforcing `0` errors across **10 defect classes** (`TRUNK_OVERLAP`, `DOUBLE_CROSSING`, `FANOUT_THROUGH_BOOT`, `WIRE_OVERLAP`, `BOOT_OVERLAP`, `LABEL_OVERLAP`, `LABEL_ON_CAD`, `LABEL_OBSTRUCTS_TRUNK`, `LABEL_OBSTRUCTS_WIRE`, `UNCLICKABLE_PATH`).
  - Standardizes **Bundled Pin-Mapped All-CAD (Hybrid Mode B)** as the default VeriMent wiring standard whenever CAD exists: 7 muted wire-bundling styles, straight pin-to-pin exits into boots (`400%` `#zoompins`), uncluttered inline terminal pin labels (`class="conn-tag"`), clickable `0 mm` board-to-board stack mates, human-readable default build guide (zero internal JSON/revision jargon), and Mode A fallback before CAD exists.
- **Test Evidence:**
  - `pytest tests/test_wiring_lint.py -v` -> **`2 / 2` PASS (`1.02 s`)**.
  - `python -m cad_adapters.solidcraft.engine.wiring_lint c:\Engineering\Quadrinator\docs\quadrinator_wiring_allcad.html` -> **exit code `0`**, **`0` errors across all 5 sheets** (`313` labels, `797` wire/fanout paths, `66` trunks; `53 → 0` obstructions resolved; `0` wire crossings on Sheets 1, 2, and 4; headless Edge `1920×1080` visual QA spotless across all 6 tabs + `#s0pilot` + PSU inline pin close-up + `400%` zooms).

