# Quadrinator Rev 5.1 — Independent Adversarial Red-Team Audit Ledger

- **Audit Date:** `2026-12-13`
- **Auditor:** Independent Read-Only Adversarial Hardware Critic (`conversation://41147578-66f3-42b4-ad74-83117180c2d0`)
- **Pre-Gate-1 Verdict:** **`HARD NO-GO FOR HARDWARE SPEND`** (15 CRITICAL · 8 MAJOR · 5 MINOR)
- **Root-Cause Highlight:** Finding **C-01** discovered a systemic fail-open test-harness bug (`sc.eval_design(..., commands=[sc.cmd("inspect.interference")])` silently drops `command_results` and returns `0` hits), which masked **221** single-quadrant B-Rep collisions, **18** toolhead collisions, **8** cross-seam/shared collisions, and **5/33** blocked hex-driver probes.
- **Immediate Status Before PC Migration:**
  - **C-01 FIXED IN REPO** (`cad/v5_common.py::run_brep_interference()` now uses fail-closed `sc.run_script(..., in_file=..., results=True)` with payload/budget assertions, wired into `build_v5_assembly.py`, `build_v5_toolhead.py`, `verify_v5_assembleability.py`, and `animate_v51_motion.py`).
  - **M-08 PARTIALLY CLEANED** (`manufacturing/stl/01_toolhead_saddle_pacf.stl` deleted, `animate_v51_motion.py` no longer overwrites `cad/parts/01_cpap_hose_q1.sc`, full hose restored).
  - **C-02 through C-15 & M-01 through M-07:** OPEN — queued as the exact ordered **Rev 5.2 Remediation Sprint** in `NEXT_AGENT_HANDOFF.md`.

---

## CRITICAL Defects (15 Total — MUST Fix Before Gate-1 GO / Hardware Spend)

### C-01 — [FIXED IN REPO] ALL Rev 5.1 B-Rep Interference, Motion & Assembleability Proofs Were Silently Vacuous (`0`-Hit Bug)
- **Location:** `cad/build_v5_assembly.py:634–643`, `cad/animate_v51_motion.py:237–244`, `cad/build_v5_toolhead.py:689–695`, `cad/verify_v5_assembleability.py:26–32`.
- **Evidence:** `sc.eval_design(sc_path, commands=[sc.cmd("inspect.interference")])` runs `solidcraft-cli eval`, whose JSON never includes `command_results` (`res.get("command_results", [])` silently returned `[]` → `0` hits!).
- **Real Fail-Closed Counts (`solidcraft-cli run --in <file.sc> --results`, `> 0.05 mm³`):**
  - `asm_toolhead_detail.sc`: **18 hits** (previously reported `0`)
  - `asm_quad_corner_module.sc`: **221 hits** (previously reported `0`)
  - Cross-seam `Q1↔Q2 + Bed + Spider + PSU + Manifold + Hoses`: **8 cross-component hits** (previously reported `0`)
  - `verify_v5_assembleability.py`: **5/33 hex-driver probes BLOCKED** (previously reported `28/28 PASS`)
  - `Z=200, (+128,+128)` kinematic pose: **97 hits** (previously reported `0`)
- **Resolution:** Replaced all 4 sites with fail-closed `c.run_brep_interference()` in `cad/v5_common.py`; logged core `sc_client.py` fix in `Environment/PROMOTION_QUEUE.md`.

### C-02 — Orange CPAP Duct Sits LOWER Than Nozzle Tip (`-0.09 mm`), `0.49 mm` From `300 °C` Volcano, & Toolheads Crash Across All 4 Quadrant Seams
- **Location:** `cad/build_v5_toolhead.py:216–229, 247–254, 375–380, 392–395`.
- **Evidence:**
  - `TIP_NOMINAL = (2.0, 2.0, 20.25)` (`CHC_Volcano_Nozzle` tip `Z_min = 20.00`). `TH_CPAP_Duct` lowest vertex = `(2.817, 21.767, 20.160)` — **`0.09 mm` BELOW `TIP_NOMINAL`** (`0.16 mm` above bed vs `system.yaml` `>= 1.0 mm` requirement!).
  - Both `TH_CPAP_Duct` (`X_min = -1.47, Y_min = -1.47`) and `Crossing_Lower_Deck` (`X_min = -1.47, Y_min = -1.47`) protrude `3.47 mm` further inward than the `(+2,+2)` nozzle tip → real Q1↔Q2 collisions: **`Crossing_Lower_Deck ↔ Crossing_Lower_Deck (2) = 18.37 mm³`** @ `[0.0, 25.6, 74.0]` & **`TH_CPAP_Duct ↔ TH_CPAP_Duct (2) = 9.63 mm³`** @ `[0.0, 18.3, 24.5]`.
  - Exact 3D surface clearance (`cKDTree`) from `PPA-CF` `TH_CPAP_Duct` (`HDT 227 °C`) to `300 °C` bare copper Volcano hex/sleeve = **`0.492 mm`** @ `[7.93, 14.30, 28.82]` → melt/warp hazard on first layer/ABS fan-off.
- **Required Rev 5.2 Fix:** Raise duct exits to `Z_world >= 22.0 mm` (`>= 1.75 mm` above nozzle tip), enforce `>= 3.0 mm` radial clearance to Volcano/sock, and clip both `TH_CPAP_Duct` and `Crossing_Lower_Deck` strictly to `X_world >= +2.5 mm, Y_world >= +2.5 mm` at `(+2,+2)`.

### C-03 — North/South CPAP Top Manifolds Smash Directly Into Frame Tie-Plates & M5 Bolts (`3,687.9 mm³`) + WS7040 Blower Wires (`170.3 mm³`)
- **Location:** `cad/build_v5_toolhead.py:170`, `cad/build_v5_assembly.py:284–285, 515, 614–617`.
- **Evidence:** `SCS_Frame_TiePlate ↔ CPAP_Y_Body = 3,111.94 mm³` @ `[5.7, 267.7, 377.1]`; `Bolt_TiePlateN_0/1 ↔ CPAP_Y_Body = 287.96 mm³ × 2`; `WSN:Wires (8) ↔ CPAP_Y_Body = 170.3 mm³` @ `[19.5..29.3, 265.0, 385.8]`.
- **Required Rev 5.2 Fix:** Seat `CPAP_Y_TopBridge` strictly atop `Z >= 385.1 mm` (or pocket `Y=[266,276], Z=[362,385]` clear of tie-plate + M5 heads/hex driver) and notch under the WS7040 wire exit.

### C-04 — Overhead CPAP Hoses Pass Through Vertical T8×8 Z-Leadscrews (`331.52 mm³`) & Kink at `Z = 200` (`33.5 mm` Gap)
- **Location:** `cad/build_v5_toolhead.py:518–560`.
- **Evidence:** `Quad_Q2_NW:Q1_Leadscrew_E (2) ↔ CPAP_Hose_Q2 = 331.52 mm³` @ `[-41.7, 221.0, 311.5]` (4-fold symmetric). At `Z=200, (+128,+128)`, `Upper_CPAP_Barb` top (`Z=342.0`) vs downward manifold barb (`Z=375.5`) leaves only **`33.5 mm`** vertical clearance for a `Ø15.5 mm` hose (`R_min >= 45 mm`).
- **Required Rev 5.2 Fix:** Route hoses strictly inside `|X|,|Y| <= 195 mm` clear of `LS_BACK=221 mm` leadscrews and raise/angle manifold outlet ports to `Z >= 425 mm` (or `45°` inward).

### C-05 — Frame Tower Top L-Beam Smashes Through Top 12 mm of 45° NE `MGN12_Rail (3)` (`1,043.86 mm³`)
- **Location:** `cad/build_v5_frame.py:160–163, 185–188`.
- **Evidence:** `top_l_xy` inner bevel `X+Y = 463.0` (`Z=363..385`) projects `14.85 mm` inward past the NE rail face (`X+Y = 484.0`) → `1,043.86 mm³` solid hit into `MGN12_Rail (3)` (`Z=75..375`).
- **Required Rev 5.2 Fix:** Move `top_l_xy` NE inner diagonal outward to `X+Y >= 484.2` (`(239.2,245)–(245,239.2)`).

### C-06 — L-Gantry Motor Gussets Slice Through Outer MGN9 Rails (`65.47 mm³ × 2`), GT2 Belts (`32.60 mm³ × 2`), Bolts (`6.79 mm³ × 2`) & Chop `17 mm` Off XY Stroke (`111 mm` vs `128 mm`!)
- **Location:** `cad/build_v5_lgantry.py:235–239, 254–258`.
- **Evidence:** `Q1_LG_MotGusX_L` / `MotGusY_L` intersect `MGN9_Rail_H` (`65.47 mm³ × 2`), `Belt_X/Y_Loop` (`32.60 mm³ × 2`), and `Bolt_MGN9N/E_4` (`6.79 mm³ × 2`), crashing `MGN9H` + `SCS_Root_Bracket` at **`tip_x/y = 111.05 mm`** (`140.95 mm³ × 2` collision at `+128 mm`).
- **Required Rev 5.2 Fix:** Keep motor gussets strictly outside moving carriage/belt/rail corridor (`Z <= 61.5` on X, `Z >= 176.5` on Y, or behind return belt `Y/X >= 213.5`).

### C-07 — XY Belt Drive Broken in 5 Independent Ways
- **Location:** `cad/build_v5_lgantry.py:135, 265–269`; `cad/build_v5_assembly.py:175–226, 248–260`; `cad/v5_common.py:82–85`.
- **Evidence:**
  1. `Tensioner_Cartridge_Body` buried `5.0 mm` solid inside `Q1_LG_TensHouseN/E` (**`1,035.52 mm³ × 2`**, zero travel).
  2. `Bolt_TensX/Y` drives straight through `Q1_IdlerX/Y_Bear` (**`50.41 mm³ × 2`**), `Pin_IdlerX/Y` (**`30.88 mm³ × 2`**), cartridge (**`11.11 mm³ × 2`**), and belt (**`7.98 mm³ × 2`**).
  3. `Pin_IdlerX/Y` are headless vertical pins (`0%` seat support) over an open-bottom trough (gravity drop-out).
  4. `Bolt_BeltClampX/Y_0..1` pierce dead-center through the 6 mm GT2 belt (**`9.12 mm³ × 4`**).
  5. At `MX_Y = 205.5`, real 20T GT2 belt back (`Y=198.50`) and F695-2RS flange (`Y=198.00`) clash `0.50–1.38 mm` into `MGN9H_FACE = 199.00`; meanwhile `Belt_Y_Loop` return run slices into `Q1_POMNut_E` (**`10.33 mm³`**) & `Bolt_POMBoltE_0/1` (**`5.48 mm³ × 2`**).
- **Required Rev 5.2 Fix:** Shift `MX_Y/MY_X` outward to `207.5 mm`, redesign tensioner pocket `X=[4.5,31.0]` with captive M3 nut clear of bearing, use M5 shoulder bolts + captive nuts for idlers, straddle belt clamp bolts at `Z_belt ± 5.2 mm`, and recess `Q1_POMNut_E` below `Z=166.0` (or raise `Z_BELT_E_CTR` to `177.0`).

### C-08 — XY Drive Pulleys & Grub Screws Embedded `4.5 mm` Solid Inside `Q1_LGantry_Box` (`133.0 mm³ × 2`)
- **Location:** `cad/build_v5_lgantry.py:274–280`, `cad/build_v5_cots_refs.py:425–430`.
- **Evidence:** `GT2_20T_HubTop` (`Z=73.5 / 164.5`) & `GT2_Grub2` fused solid inside `Q1_LGantry_Box` (**`115.93 + 17.09 = 133.02 mm³ × 2`**) after `MotPilotX/Y` was truncated at `Z=71/167`.
- **Required Rev 5.2 Fix:** Bore `Ø20 mm` hub pocket to `Z=78 / 160` (with grub-screw hex access) or flip pulley hub toward motor flange.

### C-09 — Monolithic Toolhead & Upper Crossing Deck Have 6 Solid Collisions
- **Location:** `cad/build_v5_toolhead.py:404–476`, `cad/build_v5_sheetmetal.py:321`, `cad/build_v5_assembly.py:336–339`.
- **Evidence:**
  1. `TH_SCS_ThermalRing` (`X=±13.0`) ↔ `Crossing_Lower_Deck` (`Mono_RingSeat X=±11.8`): **`145.11 mm³`**.
  2. `CHC_PTFE_Collet` (`144.13 mm³`) & `CHC_Collet_Clip` (`46.56 mm³`) ↔ `Crossing_Lower_Deck` (`Mono_PTFEThroat Ø5.6`).
  3. `CHC_PTFE_Tube` ↔ `Crossing_Lower_Deck`: **`74.91 mm³`** (`Mono_PTFE_ArchCut` started at `81.5` vs `87.5`).
  4. `SCS_ZTruss_Beam` ↔ `Crossing_Lower_Deck`: **`57.53 mm³`** @ `[59.3, 32.7, 97.9]` (`Mono_ClearLowerZTruss` stopped at `Z=101`).
  5. `CHC_WireLeadA_Stub` ↔ `Crossing_Lower_Deck`: **`11.64 mm³`**.
  6. `ADXL_Boss` ↔ `MGN9C_WiperL (2)` (`13.86 mm³`) & `Bolt_Crossing_2` (`3.23 mm³`); `Bolt_CrossMGN9CLow/Up_0..3` (`3.0 mm` heads in `2.4 mm` CBs) smash into opposing deck (`6.30 mm³ × 8`) and head-to-head into each other (`4.93 mm³ × 4`).
- **Required Rev 5.2 Fix:** Widen `Mono_RingSeat` to `X=±13.3` (shift `fan_x_face` `+1.5 mm` to keep `>= 1.6 mm` fan-tap wall), bore `Ø10.0` collet pocket to `Z_local=88.5`, align `Mono_PTFE_ArchCut` to `87.5`, clear Lower-Y Z-truss down to `Z=71` & shift CPAP conduit `-3.5 mm` in X, relocate ADXL bosses, and use ISO 7380 button-heads (`1.65 mm`) or `3.2 mm` CBs for crossing MGN9C bolts.

### C-10 — Outer MGN9H Carriages Overhang Rail Ends by `2.95 mm` at `+128 mm` & Omron D2F Switches NEVER Actuate
- **Location:** `cad/build_v5_assembly.py:472–477, 502–512`.
- **Evidence:** `MGN9_Rail_H` spans `X=[5,185]` (`180 mm`); at `+128 mm`, `MGN9H` wiper reaches `187.95 mm` (`2.95 mm` off rail!). `Omron_X` plunger sits at `188.60 mm` (`+0.65 mm` gap — never triggers!) with only `0.50 mm` overtravel before body crush at `189.10 mm`, and `SCS_Root_Bracket` misses the plunger by `5.55 mm`.
- **Required Rev 5.2 Fix:** Upgrade to `200 mm` outer MGN9 rails (`X=[0,200]`), add a rigid striker tab on `SCS_Root_Bracket`, use lever-actuated Omron D2F-L (`>= 2.5 mm` overtravel), and add a positive hard-stop bumper before switch body contact.

### C-11 — Bowden Mount Smashes Into `Motor_E` (`1,312.3 mm³`), Blocks Base Bolts, & Has ZERO Extruder Mechanism
- **Location:** `cad/build_v5_frame.py:359–368`, `cad/build_v5_assembly.py:279–282, 500`.
- **Evidence:** `Q1_Bowden_GusL/R ↔ NEMA17_FrontCap/Stator (5) = 1,175.34 mm³`; `Bolt_BowdenBase_0..3 ↔ Motor_E = 138.7 mm³`; hex drivers `Bowden_Base_M3_0/2` blocked (`1,015.8 / 1,021.5 mm³`); mount holds bare spinning shaft with zero gear/idler/filament path.
- **Required Rev 5.2 Fix:** Model real COTS geared Bowden extruder envelope (BMG / Sherpa Mini / Orbiter Bowden) on an offset flange with all 4 base bolts outside the extruder footprint and coaxial PC4-M10 port.

### C-12 — Dual Z-Stepper JST-PH Connectors Buried `4.35 mm` Inside Base Legs (`221.76 mm³ × 2`) + ZERO Axial Thrust Bearings on Z Leadscrews
- **Location:** `cad/build_v5_frame.py:92–112`, `cad/build_v5_assembly.py:229–243, 496–497`.
- **Evidence:** `NEMA17_JST_Housing (3)/(4) ↔ Q1_ZMotN/E_LegR = 221.76 mm³ × 2`. No 608ZZ / F8-16M thrust bearings — entire moving Z mass rests on compliant 98A jaw spiders + NEMA-17 wave washers (`0.5–1.0 mm` axial lash).
- **Required Rev 5.2 Fix:** Rotate Z-motors 90° so JST faces interior (or notch legs) and add rigid F8-16M / 608ZZ axial thrust bearings + lock collars (or integrated-leadscrew NEMA-17s).

### C-13 — 5/33 Hex-Driver Probes Blocked + 13 Buried Bolt Collisions (MCU USB-C, NE Flex-Tab, Root Plug)
- **Location:** `cad/verify_v5_assembleability.py:42–96`, `cad/build_v5_assembly.py:271–323`.
- **Evidence:** Blocked drivers: `Base_SeamN_M5` (`1,188.9 mm³`), `Tower_PostSeamN_M5` (`396.3 mm³`), `Tower_BaseTieN_Z` (`81.9 mm³`), `Bowden_Base_M3_0/2` (`1,015.8 / 1,021.5 mm³`). Buried bolts: `Bolt_MCU_2 ↔ MCU_USB_C` (`26.39 mm³`), `Bolt_FlexMGN12_0..3 ↔ Q1_LGantry_Box` (`69.03 mm³ × 4`), `Bolt_FlexLG_0..3 ↔ MGN12H_Cap/Wiper (3)` (`69.04 mm³ × 4`), `Bolt_RootMGN9H_1/2 ↔ ZTruss_RootPlug` (`40.79 mm³ × 4`).
- **Required Rev 5.2 Fix:** Open Base/Tower seam tool windows, relocate USB-C away from `(183,-15)` standoff, spread `Bolt_FlexLG` pitch outside `±25 mm` & pocket L-gantry for `Bolt_FlexMGN12` heads, and recess `ZTruss_RootPlug` around MGN9H bolt heads.

### C-14 — Wiring Harnesses Cut Straight Through Solid Parts (`> 1,700 mm³` Total)
- **Location:** `cad/build_v5_assembly.py:345–450`.
- **Evidence:** `Wire_ToolheadArc` cuts `Crossing_Lower_Deck` (`550 mm³`), `Q1_Corner_Tower` (`152 mm³`), `Bolt_Crossing_2` (`78 mm³`), `MGN12_Rail (3)` (`64 mm³`), `Crossing_Upper_Deck` (`46 mm³`), `TH_SCS_ThermalRing` (`17 mm³`); `Wire_MotorE` cuts `Motor_E` (`421 mm³`), `Tower` (`63 mm³`), `Bowden` (`48 mm³`); `Wire_MotorZN/ZE` cuts `Base` (`206 mm³`).
- **Required Rev 5.2 Fix:** Carve explicit wire grommets/channels and verify `0.0 mm³` interference on all harness splines.

### C-15 — `animate_v51_motion.py` Omitted Hardware/Umbilicals/Q3-Q4 & `build_v5_assembly.py` Froze PTFE at `Z=0`
- **Location:** `cad/animate_v51_motion.py:95–133`, `cad/build_v5_assembly.py:539`.
- **Evidence:** Motion script omitted belts, clamps, idlers, leadscrews, POM nuts, all bolts, wiring, PTFE, hoses, tie-plates, 4010 fans, and Q3/Q4; `build_v5_assembly.py:539` omitted `matrix=m_dz` on `p_ptfe`.
- **Required Rev 5.2 Fix:** Include all hardware & 4 quadrants in fail-closed kinematic collision sweeps and re-loft/transform PTFE & CPAP hoses at `Z=200`.

---

## MAJOR Defects (8 Total — SHOULD Fix in Rev 5.2)

- **M-01 — Stale OpenFOAM CFD + Failed `checkMesh`:** CFD predates final duct (`+27.2%` vol) & monolith (`+22.6%` vol) edits; `log.checkMesh` FAILED (`maxSkewness = 5.738`, 5 skew faces, multiply-connected point `246932`); `hose_mid` static pressure `-264.7 Pa` @ `44.73 m/s` (pinch artifact). Re-mesh & re-run after C-02/C-04 fixes with `checkMesh` 0 failures.
- **M-02 — CalculiX FEA Exceeds `system.yaml` Deflection (`2.34×`), Understates Toolhead Mass (`~2×`), & Over-Constrains BCs:** `u_tip_15N = 0.1172 mm` vs `0.05 mm` limit (locally loosened to `0.10/0.15 mm`); `m_eff_worst` used `95 g` instead of `188.3 g` CAD toolhead mass (real `f1 ≈ 107–123 Hz`, not `165.1 Hz`); Z-truss fixed `Y >= 166` (15 mm ahead of root bracket `Y=181`); `vm_max/vm_p99 = 11.5×` monolith / `7.2×` L-gantry. Re-run with true bolt-face BCs + coupled rail/bracket + `188.3 g` tip mass.
- **M-03 — Massive Unsupported Flat Horizontal Ceilings Across FDM Prints:** `01_cpap_top_manifold.stl` (`10,021 mm²` flat ceilings, `22.6%` ov45), `01_lgantry_box_q1.stl` (`12,858 mm²` flat ceilings — `8,364 mm²` underside floating `15.9 mm` above `MotorDeckX`!), `01_frame_base_q1.stl` (`8,646 mm²` flat ceilings on Z-motor bridges & MCU roof), `01_cpap_nozzle_duct.stl` (`1,013 mm²` flat internal ceilings). Redesign flush/bolted/45°-gabled in Rev 5.2.
- **M-04 — Retention Audit Scope & Missing Bolts:** Shared components (Bed, Spider, Dual-PSU Deck, Top Manifolds, WS7040 Blowers/Drivers) have zero modeled bolts; top MGN12 rail holes (`Z=362.5`) and frame-seam M5 holes are unpopulated (`71` orphan-hole warnings).
- **M-05 — Stale SendCutSend Z-Truss DFM Report (`+83.8 min`) + `0` Recognized Taps + Oversized `2.8 mm` Al Tap Drill:** Use `2.50 mm` (M3) / `3.30 mm` (M4) aluminum tap drills in `build_v5_sheetmetal.py`, re-run `agcad-sheetmetal` on all 7 parts, and export flat DXFs for all bent parts.
- **M-06 — `system.yaml` & `PROJECT_STATE.md` Divergence + Missing `requirements.lock.json` + 5/10 Unverified Gate-1 Checks:** Sync `system.yaml` BOM/48V harness/20 steppers/5-driver MCU/T8×8/300 mm MGN12/all 18 parts, pin `requirements.lock.json` via `env-reqs`, and run the 5 unverified Gate-1 checks (`dfm_lint`, `mate_continuity`, `assembly_sequence`, `tolerance_stackup`, `fea_static_contact`).
- **M-07 — `PSU48_Case` Clips `Q2_Frame_Base` (`1.12 mm³`):** Shift `LRS-350-48` inward `+3 mm` on the central deck.
- **M-08 — [CLEANED] Post-Build Timestamp Drift & Obsolete `01_toolhead_saddle_pacf.stl`:** Deleted obsolete STL and removed `cad/parts/` mutation from `animate_v51_motion.py`; enforce deterministic build order in Rev 5.2.

---

## MINOR Defects (5 Total)

- **m-01:** Benign COTS-internal overlaps (`JawCoupler↔Spider 1,369 mm³`, `NEMA17_RearCap↔JST 48 mm³`, `Pulley↔Grub 33.5 mm³`, `CHC_Heatbreak_Ti↔Cu↔Heatsink`, `MCU_Term48V↔Met1`, `WS7040_Driver` pins, `Bolt_Fan2510↔Fan_Housing` `2.8` vs `2.9 mm`) — clean up COTS pockets so clean builds produce `0` noise.
- **m-02:** Add orthogonal section-cut QA plates through tensioner CL, pulley hubs, NE MGN12 top, and `X=0` dual-head seam.
- **m-03:** Sync stale comments (`Z=310/-5`) and COTS filenames (`00_ref_mgn12h_280.sc` is 300 mm; `00_ref_skr_pico.sc` is 108×60 5-driver 48V MCU).
- **m-04:** Remove unused `MZ_XY = 202.0` and split `M3_TAP_PLASTIC = 2.8` vs `M3_TAP_ALUM = 2.50`.
- **m-05:** Eliminate duplicate `01_toolhead_monolith_pacf.sc` write (keep single canonical `01_crossing_lower_pacf.sc`).
