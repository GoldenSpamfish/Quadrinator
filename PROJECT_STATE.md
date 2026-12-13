# Project State & Interface Ledger — `Quadrinator`

> **Single-page handoff sheet** shared across Mechanical, Electrical, and Software chats.
> For full condensed decision history & Rev 5.2 remediation plan (PC migration), read **`NEXT_AGENT_HANDOFF.md`** and **`reports/REV51_ADVERSARIAL_CRITIC_LEDGER.md`**.

- **Rev / Phase:** `v0.5.1` · **`HARD NO-GO FOR HARDWARE SPEND — Pre-Gate-1 Adversarial Critic Audit Complete (C-01 Fail-Closed Harness Fixed; 14 Physical CRITICALs Queued for Rev 5.2)`**
- **Spec Manifest:** `system.yaml` *(needs Rev 5.1/5.2 BOM & 48V harness sync + `requirements.lock.json` via `env-reqs`)*
- **Key Reports:** `reports/REV51_ADVERSARIAL_CRITIC_LEDGER.md`, `reports/env_dossier/subsystem_mechanical.html`, `NEXT_AGENT_HANDOFF.md`
- **Concept:** 4-quadrant simultaneous FDM 3D printer combining 4 identical `532 × 532 × 467 mm` Bambu H2D Warren-truss crossed-cantilever XYZ corner modules (`256 × 256 × 200 mm` target build volume, Option A dual direct-drive independent Z steppers per quadrant, 4 shared mid-wall Z-posts) around a **stationary `256 × 256 mm` under-bed load-cell bed**, angled `30°` `CHC XL` + `21 mm` plated-copper Volcano short-Bowden toolheads, `2× WS7040` CPAP blowers, `48V` XY steppers, staggered overlapping center seam, and sub-2-minute 3DBenchy target.

## 1. Researched Core Components & Target Rev 5.1/5.2 Architecture
| Part | Qty | Envelope / Mounting | Mass | Electrical / Bus | Status / Rev 5.2 Action |
|---|---:|---|---|---|---|
| **Trianglelab CHC XL (Air-Cooled)** | 4 | Bare Cu core ~8.5×8.6×45 mm meltzone; Ø22 mm 5-fin heatsink; Goliath M3 flange (`00_ref_chc_xl.sc`) | 48 g ea | 24V DC, 128 W (5.3 A inrush < 5 s), 330 °C max, PT1000/NTC100K | Verified datasheet; fix `Mono_RingSeat` & collet pocket (`C-09`) |
| **21 mm Plated-Copper Volcano Nozzle** | 4 | Off-the-shelf `21 mm` Cu Volcano (`Bondtech CHT` / `Trianglelab`) + slim `Ø7.5 mm` Cu sleeve → `13.5 mm` slim exposed reach | ~5 g ea | `50–80+ mm³/s` PLA | Raise CPAP duct `Z >= 22.0 mm` & `>= 3.0 mm` radial gap (`C-02`) |
| **HIWIN MGN9 Rails + Carriages** | 16 rails (8H+8C) | Cantilevers `191 mm` (`MGN9C`); **upgrade outer L-gantry rails to `200 mm`** (`MGN9H`, `C-10`) | Rail `380 g/m`; `MGN9H` 26 g; `MGN9C` 16 g | — | Fix motor gusset stroke clash (`C-06`) & 200 mm rail (`C-10`) |
| **SendCutSend Tapered Z-Truss + Root Bracket + PA-CF Plug** | **8 identical sets** | `0.080"` (`2.032 mm`) `5052-H32` Al tapered beam (`32→18 mm` web, `44.2 g`) + close-coupled filleted root bracket (`8.4 g`, `R4/R2.5`) + PA-CF shear plug (`7.2 g`); `det=+1` rotation maps Y↔X | `59.8 g` Al+plug / arm | — | Fix M3/M4 Al tap drills to `2.50/3.30 mm` (`M-05`), re-run FEA w/ true `188 g` mass (`M-02`) |
| **WS7040 Remote CPAP Blower + Driver** | 2 + 2 | Real Wonsmart STEP imports (`00_ref_ws7040_cpap.sc` + `00_ref_ws7040_driver.sc`) on N/S top manifolds | `245 g + 48 g` ea | 24V DC, 0.8–2.7 A | Fix tie-plate & wire clash (`C-03`), hose/leadscrew clash (`C-04`), re-run CFD (`M-01`) |
| **2510 Cold-End Fan + Monolithic `PPA-CF` Toolhead** | 4 | Single subtractively-carved `PPA-CF` billet (`01_crossing_lower_pacf.sc`) + coplanar `30°` bolted CPAP duct (`01_cpap_nozzle_duct.sc`) | `188.3 g` total moving head+crossing | 24V DC | Fix seam overlap/thermal gap (`C-02`) & 6 internal hits (`C-09`) |
| **Option A Dual Direct-Drive Z + 3-Pt `MGN12H`** | **12× 300 mm Z-rails + 8× T8×8 (390 mm) + 8× Z motors** | 2× shared mid-wall `MGN12H` + 1× `45°` NE corner `MGN12H` w/ `0.100"` flex tab; **2× independent direct-drive NEMA-17 Z steppers per quadrant** (zero Z-belts!) | `20` steppers total (`5/quad`) | 24V Z/E; **48V XY** (`LRS-350-48` + `LRS-600-24`) | Fix Tower NE rail hit (`C-05`), Z-motor JST pocket & **add F8-16M/608ZZ axial thrust bearings** (`C-12`), NE flex-tab bolts (`C-13`) |
| **Geared Short-Bowden Extruder (`Motor_E`)** | 4 | Top-corner frame-mounted Bowden extruder | ~280 g + extruder | 24V DC | **Replace bare-shaft placeholder with real BMG/Sherpa/Orbiter envelope (`C-11`)** |
| **Outward-Facing 5-Driver `48V` Quadrant MCU** | 4 | `108 × 60 × 14 mm` (`2× 48V TMC5160` XY + `3× 24V TMC2209` `Z_N/Z_E/E`) facing `+Y` inside exterior `118 × 66 mm` bay w/ `4010` fan door | ~115 g ea | `48V` + `24V` + `USB-C` | Move `MCU_USB_C` off `Bolt_MCU_2` (`C-13`), sync `system.yaml` (`M-06`) |
| **Stationary Bed + `0.187"` SCS Spider + Dual-PSU Deck** | 1 set | Voron `MIC6_Bed_250.step` + Bambu `257×257` PEI + 110V 500W heater/SSR + 3× load cells/ADS1220 + `515 g` re-clocked spider + `LRS-600-24` + `LRS-350-48` + RPi 4B | `~4.1 kg` | 110V AC + 24V + 48V | Shift `LRS-350-48` `+3 mm` (`M-07`), model deck/bed/spider bolts (`M-04`) |

## 2. Frozen Dimensions & Verified Tooling Status (`v0.5.1`)
- **Frame Footprint:** `532 × 532 × 467 mm` (`WALL_IN=209, WALL_OUT=232` 23 mm Warren-truss L-gantry; `ZPOST_IN=245, FRAME_OUT=266` 21 mm Warren-truss frame; Base `Z=-82..+70` = `152 mm`, Tower `Z=+70..+385` = `315 mm`, fits Bambu H2D `325×320×325 mm`).
- **Fail-Closed Verification Harness (`C-01` FIXED):** `cad/v5_common.py::run_brep_interference()` now uses `sc.run_script([sc.cmd("inspect.interference")], in_file=..., results=True)` with strict payload & budget assertions (wired into `build_v5_assembly.py`, `build_v5_toolhead.py`, `verify_v5_assembleability.py`, `animate_v51_motion.py`).
- **Honest Rev 5.1 Gate Status:**
  - `mech.sketch_hygiene`: **PASS** (`270/270` sketches, `Fix=0, DOF=0, custom_planes=0`).
  - `mech.thin_wall_sharp_edges`: **0 FAIL** across 13 bodies (`min_wall >= 1.59 mm`, `0.0 mm` acute knife-edges).
  - `mech.retention_graph` (1/4 quad): **0 FAIL** (`64/64` grounded, `151` bolts, `21/21` B-Rep declared joints) — needs expansion to shared bed/manifold/seam bolts (`M-04`).
  - **Fail-Closed B-Rep Interference & Assembleability:** **FAIL** (`18` toolhead hits, `221` Q1 hits, `8` cross-seam hits, `5/33` blocked hex drivers — tracked verbatim in `reports/REV51_ADVERSARIAL_CRITIC_LEDGER.md` as `C-02..C-15`).
  - **Printability (`manufacturing/stl/`):** `11/11` watertight H2D-fit STLs (`27.44 kg` machine, `358.1 g` eff. XY mass), obsolete `01_toolhead_saddle_pacf.stl` removed; flat-ceiling FDM overhangs (`M-03`) queued for Rev 5.2.

## 3. Subsystem Ownership & Open Handoffs
| Subsystem | Scope / Files | Latest Status | Next Action (Rev 5.2 on New PC) |
|---|---|---|---|
| **Mechanical** | `cad/`, `cfd/`, `fea/`, `manufacturing/` | **Rev 5.1 Red-Team Audited (`HARD NO-GO`); `C-01` fail-closed harness fixed.** | Execute **Rev 5.2 Sprints 1–5** in `NEXT_AGENT_HANDOFF.md` (`C-02..C-15`, `M-01..M-07`), re-run CFD/FEA/tolerance/`env-grade`, then run 2nd Independent Adversarial Critic (`0 CRITICAL` required!). |
| **Slicing / Risk Burn** | `slicer/quadrinator_orca/`, `sim/` | **Tier-2 Native OrcaSlicer C++ Fork + Studio VERIFIED (`25/25` unit + `14/14` stress PASS):** `interlock_islands` `0` cut walls, `1.89 s`/Benchy; `split_fill_interlock` `1.81 s`/Benchy; `0` reach violations. | Re-export Rev 5.2 moving toolhead STL to `sim/` once `C-02` seam envelope is fixed. |
| **Electrical** | `eda/` (pending), `system.yaml` | Option A (`20` steppers, `48V` XY `LRS-350-48` + `24V` `LRS-600-24`, `4×` 5-driver `48V` MCUs + `4010` bay fans + `ADS1220` + 40A SSR). | Sync `system.yaml` BOM/harness (`M-06`), confirm exact COTS 5-driver 48V MCU board (e.g., BTT Manta M5P / Octopus / SKR 3 EZ) inside `118×66 mm` bay, create KiCad schematic. |
| **Software** | `slicer/`, `sim/`, `firmware/` (pending) | Slicer fork & 4D collision simulator complete. | Build 4-instance Klipper coordinator daemon (`klipper-q1..q4` Unix socket sync + `;ASYNC_CORNER_Z` / `;CAD_PARK_WAIT`). |
