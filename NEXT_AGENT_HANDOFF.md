# Quadrinator — Complete Next-Agent Handoff & PC Migration Guide

> **Start here on the new computer.** This file condenses the entire 57-turn engineering history, every locked user preference, the exact repository layout, the **Rev 5.1 Independent Adversarial Critic findings**, and the exact ordered **Rev 5.2 Remediation Plan** so a fresh agent can pick up seamlessly with zero lost context.

---

## 1. Project Goal & Locked User Decisions (DO NOT Re-Litigate!)

**Project:** **Quadrinator** — 4-quadrant simultaneous crossed-cantilever FDM speed printer targeting a **sub-2-minute `#SpeedBoatRace` 3DBenchy** (`>= 3×` speedup over single-head printers by parallelizing cooling & melt flow across 4 quadrants joined by a staggered overlapping center seam).

Every decision below was explicitly approved by the user across Phases 1–4:
1. **Build Volume & Bed:** Stationary Bambu-sized **`256 × 256 × 200 mm`** usable volume (`257 × 257 mm` Bambu PEI + `1/4"` Voron `MIC-6` Al plate + 110V 500W Keenovo silicone heater + 40A SSR + thermal fuse + earth ground). Each quadrant covers `128 × 128 mm` plus **`3–10 mm` (`10 mm` design target) nozzle overlap past `X=0` / `Y=0`** (`[-10..+128] mm`, `138 × 138 mm` per quadrant).
2. **Z-Probing & XY Nozzle Registration (`0 g` on toolheads):**
   - **Z-Probing / Bed Mesh:** `3×` stationary under-bed binocular aluminum load cells + `ADS1220` 24-bit SPI ADC fanned to all 4 quadrant MCUs (sequential heated-nozzle tapping).
   - **XY Calibration:** DIY removable magnetic upward USB nozzle camera puck (`Axiscope`) placed near `(0,0)` after nozzle swaps (`<= 0.05 mm`).
3. **Motion Architecture:**
   - **XY:** 4 identical **stiffened crossed-cantilever** modules (inspired by `n3d-crossed-cantilever-3d-printer`, substantially stiffened), HIWIN `MGN9` rails (`MGN9C` crossing, `MGN9H` outer), **SendCutSend `0.080"` `5052-H32` Al tapered Z-truss stiffeners (`32 → 18 mm` web)** + close-coupled filleted root bracket + PA-CF internal shear plug (`det = +1` 3D rotation maps Lower-Y ↔ Upper-X with ONE part number!).
   - **Z-Axis — Option A (USER EXPLICITLY SELECTED):** **2× independent direct-drive Z steppers per quadrant** (`T8×8` leadscrews, **zero Z-sync belts**!) + **3-point Z linear guides** (`2×` `300 mm` `MGN12H` on shared mid-wall posts + `1×` `45°` NE corner `MGN12H` with `0.100"` SendCutSend compliance flex tab). Total steppers = **20** (`5/quad`: `X, Y, Z_N, Z_E, E`).
   - **Endstops:** Physical stationary corner microswitches (`Omron D2F-L`) for reliable outer-corner XY homing (user prefers simple wiring — sensorless XY was investigated, Omron corner switches kept for deterministic seam-safe outer homing).
4. **Toolhead & Cooling:**
   - **Short-Bowden, Air-Cooled:** `Trianglelab CHC XL` (24V 128W, 5.3A inrush — MUST run on `>= 10 A` HB MOSFET, never 70W HE port!) + off-the-shelf **`21 mm` plated-copper Volcano nozzle** (`Bondtech CHT Volcano` / `Trianglelab Cu` + slim `Ø7.5 mm` Cu thermal sleeve → `13.5 mm` slim exposed reach).
   - **Tilt Angle:** **`30°` from vertical** at `45°` quadrant azimuth (software/slicer studies confirmed nozzle tip MUST be the **strictly lowest and strictly furthest-inward** feature of the entire toolhead to minimize seam-yield dwell time!).
   - **Structure:** **Monolithic subtractively-carved `PPA-CF` toolhead billet** (NOT fragile sheet-metal toolhead, NOT separate floating saddle), with a **coplanar `30°` bolted sealing-spigot CPAP nozzle duct** (replaceable orange `PPA-CF`) and a `2510` axial cold-end fan.
   - **Part Cooling:** **`2×` remote `WS7040` 24V brushless CPAP blowers** mounted on top N/S frame manifolds feeding 4 overhead corrugated hoses (`0 g` blower mass on moving XY).
5. **Frame & Manufacturing:**
   - **Printed Frame on Bambu Lab H2D (`<= 325 × 320 × 325 mm` single-nozzle envelope, target `<= 315 mm`):** Printed ASA base (`Z = -82..+70`, `152 mm`) + tower (`Z = +70..+385`, `315 mm`) + PAHT-CF L-gantry, **`+28–31%` thicker in XY** (`23 mm` L-gantry wall, `21 mm` frame wall → `532 × 532 × 467 mm` footprint), skeletonized exclusively with **structural Warren truss (`△ ▽ △`) or isogrid** (user explicitly stated *"I don't mind the supports"* for structural trussing, though eliminating gratuitous flat horizontal ceilings is still high value).
   - **Sheet Metal:** Targeted SendCutSend `5052-H32` Al parts (`agcad-sheetmetal` `order_ready=True`).
   - **Electronics Accessibility:** Outward-facing side-access bay per quadrant with louvered orange thumbscrew bezel + `4010` fan (`5-driver 48V MCU`: `2× 48V TMC5160` XY + `3× 24V TMC2209` `Z_N/Z_E/E`) + drop-down central Dual-PSU deck (`LRS-600-24` + `LRS-350-48` + RPi 4B + 40A SSR + ADS1220).
6. **Slicer Fork (ALREADY BUILT & VERIFIED IN SEPARATE CHAT):**
   - Native C++ OrcaSlicer (`libslic3r` Clipper2) fork + Python studio under `slicer/` and `sim/` (`25/25` unit + `14/14` stress tests PASS, `1.81–1.89 s` Benchy slicing, `0` reach violations, `interlock_islands` & `split_fill_interlock` modes).
7. **Mandatory Process Rule (USER EXPLICITLY REQUESTED AS VERIMENT DEFAULT):**
   - **Before declaring any major revision done, ALWAYS launch a completely independent read-only Adversarial Hardware Critic subagent** (`invoke_subagent`, `TypeName: "self"`, fresh context) to red-team all CAD, renders, B-Rep collisions, kinematics, CFD, FEA, printability, and spec parity. Logged for default VeriMent promotion in `Environment/PROMOTION_QUEUE.md`.

---

## 2. What Happened in Rev 5.1 (Honest Post-Mortem — READ THIS FIRST!)

Rev 5.1 implemented all 14 visual-review fixes from Rev 5.0 (tapered Z-truss, 23 mm Warren-truss L-gantry, `Z=200 mm` Base/Tower split, Option A dual direct-drive Z, outward 5-driver MCU, monolithic `PPA-CF` toolhead, coplanar `30°` duct, `270/270` 0-custom-plane sketches, `0.0 mm` acute knife-edges & `>= 1.59 mm` walls on all 13 parts, `64/64` grounded 6-DOF retention).

**THEN our Independent Adversarial Hardware Critic caught a massive systemic bug (`C-01`) + 14 real physical defects (`C-02`..`C-15`) + 8 major engineering issues (`M-01`..`M-08`):**
- **Root Cause (`C-01`, NOW FIXED IN REPO):** Every Rev 5.1 B-Rep interference check called `sc.eval_design(path, commands=[sc.cmd("inspect.interference")])` and read `res.get("command_results", [])` — which `solidcraft-cli eval` NEVER returns! That silently produced fake `0`-hit passes across `asm_toolhead_detail.sc` (**18 real hits**), `asm_quad_corner_module.sc` (**221 real hits**), Q1↔Q2+Shared (**8 real cross-component hits**), and `verify_v5_assembleability.py` (**5/33 blocked hex drivers**).
- **Immediate Fixes Applied Before Migration:**
  1. Added strictly **fail-closed** `cad/v5_common.py::run_brep_interference()` using `sc.run_script([sc.cmd("inspect.interference")], in_file=..., results=True)` (raises `RuntimeError` on missing payload or `budget_exceeded`) and wired it into `build_v5_assembly.py`, `build_v5_toolhead.py`, `verify_v5_assembleability.py`, and `animate_v51_motion.py`.
  2. Stopped `animate_v51_motion.py` from overwriting `cad/parts/01_cpap_hose_q1.sc`, restored full CPAP hoses, deleted obsolete `manufacturing/stl/01_toolhead_saddle_pacf.stl`, and overwrote `cad/v51_assembly_audit.json` & `cad/v51_assembleability_audit.json` with **honest fail-closed baseline counts**.
  3. Saved the complete unvarnished audit in **`reports/REV51_ADVERSARIAL_CRITIC_LEDGER.md`** and logged 3 VeriMent core upgrades in `Environment/PROMOTION_QUEUE.md`.

---

## 3. Ordered Rev 5.2 Remediation Roadmap (Pick Up Here!)

Execute these 5 sprints in exact dependency order. **Verify `c.run_brep_interference()` = `0` hits after EVERY sprint** (never defer collision checking to the end!).

### Sprint 1 — Toolhead Monolith, Coplanar Duct, Top Manifold & CPAP Hoses (`C-02`, `C-09`, `C-03`, `C-04`)
- **Files:** `cad/build_v5_toolhead.py`, `cad/build_v5_sheetmetal.py`, `cad/build_v5_assembly.py`.
- **`C-02` (Nozzle clearance & seam envelope):** Raise `TH_CPAP_Duct` cheek exits to `Z_world >= 22.0 mm` (`>= 1.75 mm` above `TIP_NOMINAL = 20.25`, `>= 2.0 mm` above bed!), pull cheek walls `>= 3.0 mm` radially from `300 °C` Volcano/sock (currently `0.49 mm`!), and clip BOTH `TH_CPAP_Duct` and `Crossing_Lower_Deck` strictly inside **`X_world >= +2.5 mm, Y_world >= +2.5 mm`** at nominal `(+2, +2)` so Q1↔Q2/Q4 seams have `>= 5 mm` clearance!
- **`C-09` (6 toolhead internal hits):**
  1. Widen `Mono_RingSeat` to `X = ±13.3 mm` (currently `±11.8` vs `±13.0` ring → `145 mm³` hit) and shift `fan_x_face` `+1.5 mm` so fan M3 taps keep `>= 1.6 mm` solid wall.
  2. Carve `Ø10.0 mm` collet cavity (`Z_local = 81.5..88.5`) for `CHC_PTFE_Collet`/`Clip` (`191 mm³` hit) and align `Mono_PTFE_ArchCut` start to `Z_local = 87.5` (`75 mm³` hit).
  3. Extend `Mono_ClearLowerZTruss` down to `Z = 71.0` and shift CPAP conduit `-3.5 mm` in X so `SCS_ZTruss_Beam` never hits the conduit (`57.5 mm³` hit).
  4. Widen `Mono_WirePass` for `CHC_WireLeadA_Stub` (`11.6 mm³` hit).
  5. Move `ADXL_Boss` clear of `MGN9C_WiperL (2)` & `Bolt_Crossing_2`; switch `Bolt_CrossMGN9CLow/Up_0..3` to low-profile ISO 7380 button-heads (`1.65 mm` head height) or thicken crossing decks `+1.0 mm` with `3.2 mm` CBs so opposing bolts don't crash head-to-head.
- **`C-03` (Top manifold):** Seat `CPAP_Y_TopBridge` strictly above `Z >= 385.1 mm` (or pocket `Y=[266,276], Z=[362,385]` clear of `SCS_Frame_TiePlate` & `Bolt_TiePlateN_0/1`) and add wire relief notch for WS7040 blower cable exit.
- **`C-04` (CPAP hoses):** Route hoses strictly inside `|X|, |Y| <= 195 mm` (clear of `LS_BACK = 221 mm` Z-leadscrews!) and raise/angle manifold outlet ports to `Z >= 425 mm` (or `45°` inward) so `Z = 200` has `>= 80 mm` bend headroom.
- **Gate:** `c.run_brep_interference(asm_toolhead_detail.sc)` = **`0` real hits** (excluding `m-01` COTS internals, which should also be cleaned!).

### Sprint 2 — L-Gantry, XY Belt Drive, Pulleys & Endstops (`C-06`, `C-07`, `C-08`, `C-10`)
- **Files:** `cad/v5_common.py`, `cad/build_v5_lgantry.py`, `cad/build_v5_sheetmetal.py`, `cad/build_v5_cots_refs.py`, `cad/build_v5_assembly.py`.
- **`C-06` (Restore full `128 mm` XY stroke):** Terminate `Q1_LG_MotGusX/Y` strictly outside the moving MGN9H / belt / rail corridor (`Z <= 61.5` on X, `Z >= 176.5` on Y, or behind return belt `Y/X >= 213.5`).
- **`C-08` (Unfreeze XY pulleys):** Bore `Ø20 mm` hub/grub clearance pockets into `Q1_LGantry_Box` to `Z = 78` (X) / `Z = 160` (Y) with hex-key access (or flip pulleys collar-down toward motor flange).
- **`C-07` (Fix all 5 XY belt defects):**
  1. Shift `MX_Y / MY_X` outward from `205.5` → **`207.5 mm`** so real 20T GT2 belt back (`R=7.0`) and F695-2RS flange (`R=7.5`) stay strictly clear of `MGN9H_FACE = 199.0 mm`.
  2. Deepen tensioner pocket to `X = [4.5, 31.0]` so `Tensioner_Cartridge_Body` has real `±4 mm` slide travel (`0` wall overlap), and anchor `Bolt_TensX/Y` into a captive M3 nut strictly behind the idler (`>= 2 mm` clear of bearing/pin/belt).
  3. Replace headless `Pin_IdlerX/Y` with retained **M5 shoulder bolts + captive locknuts** (positive retention above open-bottom trough!).
  4. Move `Bolt_BeltClampX/Y_0..1` to **`Z_belt ± 5.2 mm`** straddling the 6 mm belt (zero cord piercing!).
  5. Recess `Q1_POMNut_E` flange below `Z = 166.0` (or raise `Z_BELT_E_CTR` to `177.0`) so `Belt_Y_Loop` clears the East POM nut & bolts completely.
- **`C-10` (Endstops & 200 mm outer rails):** Upgrade outer MGN9 rails from `180 mm` → **`200 mm` (`X = [0, 200]`)** so `MGN9H` stays 100% on-rail at `+128 mm`; add a rigid striker tab on `SCS_Root_Bracket`, use a **lever-actuated Omron D2F-L** (`>= 2.5 mm` overtravel) triggering cleanly at `+128.0 mm`, plus a positive hard-stop bumper before switch body contact.

### Sprint 3 — Frame Tower, Dual-Z Thrust, Real Bowden Extruder, MCU & Wiring (`C-05`, `C-11`, `C-12`, `C-13`, `C-14`, `M-07`)
- **Files:** `cad/build_v5_frame.py`, `cad/build_v5_cots_refs.py`, `cad/build_v5_assembly.py`, `cad/verify_v5_assembleability.py`.
- **`C-05`:** Push `top_l_xy` NE inner corner bevel outward to `X + Y >= 484.2` (`(239.2, 245)–(245, 239.2)`) so `300 mm` `MGN12_Rail (3)` mounts flush all the way to `Z = 375`.
- **`C-11`:** Replace bare-shaft `Motor_E` mount with a faithful COTS geared Bowden extruder envelope (**BMG / Sherpa Mini / Orbiter Bowden**) on an offset flange whose 4 M3 base bolts sit strictly outside the extruder footprint (`+Z` hex-driver clear) with a coaxial vertical PC4-M10 port.
- **`C-12`:** Rotate `Motor_Z_N/E` `90°` so JST-PH connectors face the open interior bay (zero leg collision!), AND add **rigid `F8-16M` / `608ZZ` axial thrust bearings + lock collars** seated on the base bridge (or spec integrated-leadscrew NEMA-17s) so Z-mass never rides on rubber jaw spiders!
- **`C-13`:** Open Base/Tower seam hex-driver access pockets (`Base_SeamN`, `Tower_PostSeamN`, `Tower_BaseTieN`), move `MCU_USB_C` clear of `Bolt_MCU_2` at `(183, -15)`, spread `Bolt_FlexLG` Z-pitch past `±25 mm` (clearing `MGN12H` endcaps) + pocket `Q1_LGantry_Box` for `Bolt_FlexMGN12` heads, and recess `ZTruss_RootPlug` around `Bolt_RootMGN9H_1/2` heads.
- **`C-14` & `M-07`:** Carve real wire grommets/channels and route all harness splines at **`0.0 mm³` interference**; shift `LRS-350-48` `+3 mm` inward on the central deck (`M-07`).

### Sprint 4 — FDM Flat-Ceiling DFM, SendCutSend Aluminum Taps & COTS Cleanup (`M-03`, `M-05`, `m-01`..`m-05`)
- **`M-03`:** Redesign `01_lgantry_box_q1` bottom flush (bolted `MotorDeckX` plate or flush-bottom datum), replace `01_frame_base_q1` floating Z-motor bridges with bolted Al/PA-CF plates or 45° corbels, print `01_cpap_top_manifold` inverted flat, and add 45° internal gable roof to `01_cpap_nozzle_duct`.
- **`M-05`:** Split `M3_TAP_PLASTIC = 2.8` vs `M3_TAP_ALUM = 2.50` / `M4_TAP_ALUM = 3.30` in `build_v5_sheetmetal.py`, re-run `agcad-sheetmetal` on all 7 SendCutSend parts (verify taps recognized, `order_ready=True`, fresh timestamps, flat DXFs for all bent parts).
- **`m-01`..`m-05`:** Clean COTS internal overlaps (`JawCoupler` split hubs, `Fan_M3 = 3.2`, etc.) so `run_brep_interference()` hits literal **`0`** with zero allowlist noise; sync comments/filenames (`00_ref_mgn12h_300.sc`, `00_ref_quad_mcu_48v.sc`).

### Sprint 5 — Full Fail-Closed Verification, Fresh CFD/FEA, `system.yaml` Sync & 2nd Adversarial Critic (`C-15`, `M-01`, `M-02`, `M-04`, `M-06`)
1. **Deterministic Build Order:** `parts → sendcutsend STEPs/DXFs → watertight H2D STLs → assemblies → fail-closed B-Rep + 4-quadrant 256×256×200 mm motion proof (ALL hardware + hoses + transformed PTFE, 0 hits!) → assembleability (100% PASS) → full-assembly agcad-retention (including Bed/Spider/PSU/Manifolds/Seam bolts & top MGN12 bolts!)`.
2. **Fresh OpenFOAM CFD (`M-01`):** Re-run on final Rev 5.2 toolhead + curved hose; assert `checkMesh` **`0` failed checks** (`maxSkewness < 4.0`, `>= 6` cells across cheek exits, zero hose pinch).
3. **Honest CalculiX `C3D10` FEA (`M-02`):** Bolt-face BCs (`Y >= 181` on Z-truss), coupled rail+bracket+truss, actual printed mass (`~188 g` toolhead), honest `system.yaml` deflection check (either stiffen arm to `<= 0.05 mm` or let user formally approve updated spec via `env-reqs`).
4. **Sync `system.yaml` + Lock Requirements (`M-06`):** Update BOM (`20` steppers, `48V` 5-driver MCUs, `LRS-350-48` + `48V` harness branch, `T8×8` 390 mm, `300 mm` MGN12, `200 mm` outer MGN9, `21 mm` Volcano Cu, all 18 custom parts), run `env-reqs system.yaml` for user **Save & Lock** (`requirements.lock.json`), run `env-tolerance` + full `env-grade --live-cad --force` (clear all 10/10 Gate-1 checks!).
5. **Mandatory 2nd Independent Adversarial Critic Pass:** Spawn a fresh read-only critic subagent (`invoke_subagent`) to audit Rev 5.2; **require `0 CRITICAL` before recommending hardware purchase!**

---

## 4. Repository Map & New-Computer Setup

### Key Directories (All Pushed to `https://github.com/GoldenSpamfish/Quadrinator`)
- `cad/` — Parametric SolidCraft Python builders (`v5_common.py`, `build_v5_cots_refs.py`, `build_v5_sheetmetal.py`, `build_v5_toolhead.py`, `build_v5_lgantry.py`, `build_v5_frame.py`, `build_v5_assembly.py`), `verify_v5_assembleability.py`, `verify_v5_printability.py`, `animate_v51_motion.py`, `render_v51_qa_plates.py`, `retention_config.json`, `parts/*.sc`, `renders/v51_*.png`.
- `cfd/` — `run_v51_cad_hose_cfd.py` + `v51_results/` (Docker OpenFOAM v2606 6-core MPI pipeline; large polyMesh `case_*/` gitignored).
- `fea/` — `run_v51_fea.py` + `v51_results/` (Docker CalculiX 2.21 `C3D10` quadratic static + modal FEA).
- `manufacturing/` — `sendcutsend/` (7× `5052-H32` Al STEPs, DXF, DFM reports) + `stl/` (11 watertight Bambu H2D STLs).
- `sim/` & `slicer/` — Verified Tier-2 Quadrinator-Orca C++ fork patches, Python bridge (`orca_bridge.py`, `quad_splitter.py`, `collision_scheduler.py`, `quad_viz.py`, 25/25 unit + 14/14 stress tests).
- `reports/` — `REV51_ADVERSARIAL_CRITIC_LEDGER.md`, `env_dossier/` (latest mechanical grade + charts).
- Root files — `system.yaml`, `PROJECT_STATE.md`, `NEXT_AGENT_HANDOFF.md`.

### Setup Checklist on the New PC
1. Clone `https://github.com/GoldenSpamfish/Quadrinator` into your Engineering workspace (e.g., `C:\Users\<USER>\Engineering\Quadrinator`).
2. Ensure **VeriMent (`Environment/`)** is installed with its `.venv`, `solidcraft-cli`, and WSL2 Docker image `ag-env-tier2:latest` (OpenFOAM v2606 + CalculiX 2.21 + Gmsh). If the repo path differs from `C:\Users\RYAN-PERSONAL\Engineering\Environment`, update `ENV_ROOT` in `cad/*.py`, `cfd/*.py`, `fea/*.py` (or parameterize via `os.environ.get("VERIMENT_ROOT", ...)`!).
3. Verify the fail-closed baseline immediately:
   ```powershell
   & "<ENV_ROOT>\.venv\Scripts\python.exe" -u -c "import sys; sys.path.insert(0, 'cad'); import v5_common as c; print(len(c.run_brep_interference(c.CAD_DIR/'asm_toolhead_detail.sc')[0]), 'toolhead hits')"
   ```

### Copy-Paste Starter Prompt for the Next Agent on the New Computer
```text
We just migrated Quadrinator to this machine. Read `NEXT_AGENT_HANDOFF.md`, `PROJECT_STATE.md`, and `reports/REV51_ADVERSARIAL_CRITIC_LEDGER.md` first (do not re-ask settled design decisions). Note that `C-01` (fail-closed `c.run_brep_interference()`) is already fixed in `cad/v5_common.py`. Let's start executing the Rev 5.2 Remediation Roadmap (Sprints 1–5) to eliminate all 14 remaining CRITICAL physical collisions (`C-02`..`C-15`) and 7 MAJOR items (`M-01`..`M-07`), verifying `0` fail-closed B-Rep hits after every sprint, re-running OpenFOAM CFD / CalculiX FEA / `env-grade`, and finishing with a fresh independent read-only Adversarial Hardware Critic review (`0 CRITICAL` required).
```
