# Quadrinator `v0.7.6 R3` — Production Mechanical & Electrical Build Guide

> **VeriMent Build-Ready Assembly Standard** · Complete step-by-step build, fastener, magnet/dowel, torque, wire-routing, and commissioning manual for the **4-Quadrant C4-Symmetric Crossed-Cantilever Speed Printer** (`cad/asm_quadrinator_v5.sc`).
> **Companion Documents:** [HARDWARE_BOM.md](file:///c:/Engineering/Quadrinator/docs/HARDWARE_BOM.md) | [hardware_bom.csv](file:///c:/Engineering/Quadrinator/docs/hardware_bom.csv) | [LCSC_WIRE_HARNESS_RFQ.md](file:///c:/Engineering/Quadrinator/docs/LCSC_WIRE_HARNESS_RFQ.md) | [quadrinator_wiring_diagram.html](file:///c:/Engineering/Quadrinator/docs/quadrinator_wiring_diagram.html)

![Quadrinator v0.7.6 Full 4-Quadrant Production Machine Overview](assets/build_guide/01_hero_full_machine.png)

### Architecture Quick-Specs (`v0.7.6` Verified)
| Metric | Verified Value | Notes |
|---|---|---|
| **Footprint (Bare / w/ QD Spools)** | **`532 × 535 × 506 mm`** / `716 × 535 × 506 mm` | All **29** printed parts fit Bambu Lab H2D (`<= 325×320×325 mm`), **ZERO PET-CF!** |
| **Build Volume & Print Removal** | **`256 × 256 × 200 mm`** | Lift Magnetic Roof Hat (`1.18 kg` ASA / `1.26 kg` assembled, 2s tool-free!) & park heads at `(+128,+128,Z200)` → **`344×344 mm` beam-clear / `250.2×250.2 mm` vertical nozzle-clear** top removal + **V-Shear Lift-Off Front PC Door (`0°..218°` w/ spools [hit `220°`] / `0°..260°` Race Mode; `>= 25°` lift-off!)** |
| **Machine Mass (On-Frame / w/ Stand)** | **`30.07 kg`** / `31.17 kg` | `181.1 g` moving toolhead+crossing · `374.4 g` effective single-axis XY (`12.98 kg` pure plastic) |
| **Structural Eigenfrequencies (CalculiX)** | **`48.07 Hz`** (Door Open) · **`55.88 Hz`** (4-PC Benchy) *(bulk-solid FEA)* | Real 40% gyroid FDM bench expectation: **`~38–44 Hz`** / **`~46–51 Hz`** (closed Front Door cuts tall multi-head crosstalk **`-51.6%` Q3 single / `-42.2%–42.6%` bystander / `-37.6%` Q4 direct**; **molded V-shear lugs** act as positive anti-walk/overload shear stops alongside N52 friction!) + **`95.04 Hz`** CNC `6061-T6` Saddles |
| **Fastener, Magnet & Insert Simplification** | **`72`** `M3×5×4`, **`48`** `M5` inserts · **`20`** `Ø10×3` N52 magnets (1-pk!) | **`206 / 286` ASA bores self-thread w/ ZERO tapping!** Tap ONLY `48` horizontal `PAHT-CF` gantry rail holes! |
| **3D CAD & Wiring Verification** | **`0` Full-4Q (`2,168` pairs) & `10/10` Stroke Hits** · **`87/87`** tool access | **ALL 25 real harnesses** routed through `R7.2` curved zip bridges (`59.1%` 4-cable NE chase fill) & `8× 1/2"` M5 P-clamps (`3225T15`); **untruncated `0°..218°/260°` 3D STL Door Kinematics PASS (`17°` lift-off)!** |

---

## 1. Printed & Custom-Fabricated Parts Manifest

### 1A. Bambu Lab H2D Printed Parts (29 Standalone Printable STLs — `100%` Watertight, ZERO PET-CF!)
> **Print Settings:** `0.4 mm` hardened nozzle, `0.20 mm` layer height. **ASA:** `4` walls, `40%` gyroid (NO oven annealing!). **PAHT-CF:** `4` walls, `45%` gyroid. **PPA-CF:** `5` walls, `55%` gyroid.
> **H2D Dual-Nozzle Support Policy (`CRIT-06` Authorized):** Monolithic `Frame_Base`, `LGantry_Box`, `Spool_Arm_QD`, and the upright `Top_Crown_Arch` struts use Bambu H2D dual-extruder breakaway/soluble interface support on horizontal ledges. **Zero buildplate fillets** — every bed-contact edge carries a crisp `0.45–0.50 mm` 45° chamfer.

| Group | Qty | Part STL (`manufacturing/stl/`) | Material | H2D Print Orientation (`+Z` Up) | Anneal? | Net Mass (Total) | Role & Notes |
|---|---:|---|---|---|:---:|---:|---|
| **Frame (4Q)** | **4** | `01_frame_base_q1.stl` | **ASA** | Upright (`+Z` up) | No | `4,674 g` | Monolithic base tub w/ dual-Z shelves, Z-jaw grub windows, SKR bay, 45° gable tunnel, curved `R7.2` corner zip loops |
| | **4** | `01_frame_tower_q1.stl` | **ASA** | **INVERTED** (`Z=385` on bed!) | No | `2,168 g` | `315 mm` H2D ASA tower w/ self-threading MGN12/PC bores, Magnetic Roof Hat pockets & funnel sockets, curved `R7.2` corner zip loops |
| | **4** | `01_elec_door_bezel.stl` | **ASA (Org)** | Flat front-face down (`+Y` up) | No | `132 g` | SKR service door w/ `fan_x=155` 4010 grille & aligned USB-B/MicroSD window |
| | **8** | `01_z_thrust_cap.stl` | **PAHT-CF** | Flat bottom down (`+Z` up) | Rec. | `40 g` | Captures `608-2Z` & seats `F8-16M` axial thrust bearing (`0%` overhang) |
| | **4** | `01_bowden_extruder_mount.stl` | **PAHT-CF** | Flat base down (`+Z` up) | Rec. | `70 g` | Top-beam BMG + horizontal `Motor_E` bracket |
| | **1** | `01_bed_cam_mount.stl` | **ASA** | Inverted (`-Z` up) | No | `22 g` | **Q1 ONLY** — Low-Chamber `Z=28 mm` 28°-inward Arducam B0202 wedge |
| **Skirt I/O Plates** | **1** | `01_skirt_plate_iec_ac.stl` | **ASA** | Flat back down (`+X` up, `0%` ov) | No | `10.2 g` | **Q1 Rear-East** — Switched IEC C14 inlet (`27.5×47.5 mm` + `40 mm` M3 ears; mount **socket-DOWN + 90° downward/rear C13 cord**!) |
| | **1** | `01_skirt_plate_front_io.stl` | **ASA (Org)** | Flat back down (`+X` up, `0%` ov) | No | `11.7 g` | **Q4 Front-Right** — `Ø22.3` keyed 22 mm E-Stop + `29 mm`-pitch USB-A 3.0 bulkhead (`>= 4.05 mm` wall!) |
| | **2** | `01_skirt_plate_blank.stl` | **ASA** | Flat back down (`+X` up, `0%` ov) | No | `25.7 g` | **Q2 & Q3** — Flush blanking covers over identical C4 `88×52 mm` skirt accessory ports |
| **Magnetic Roof Hat** | **4** | `01_top_crown_arch.stl` | **ASA** | Upright (`+Z` up, H2D supp.) | No | `504 g` | Quick-detach vault corner strut (`1× Ø10×3` N52 magnet + `1× Ø6×14` steel shear dowel, `+10.61 mm` clear `Motor_Y @ Z200`) |
| | **4** | `01_top_crown_mid_arch.stl` | **ASA** | On its leg face (`-Y` up, no supports) | No | `432 g` | Triangulated A-frame mid-arch (`1× Ø10×3` N52 magnet + `1× Ø6×14` steel shear dowel, `>= 12.98 mm` upper legs) |
| | **1** | `01_crown_center_hub.stl` | **ASA** | **INVERTED** (`-Z` up, `1.4%` ov) | No | `242 g` | Sculpted 8-arm star hub locking all 8 struts into one `1.18 kg` ASA / `1.26 kg` assembled lift-off roof hat |
| **Front PC Door** | **2** | `01_front_door_hinge_frame.stl` | **ASA** | Flat bottom down (`+Z` up, `0.4%` ov) | No | `7.2 g` | Outboard SW corner clamp (`(-272.5,-280.5)` pin, `M3×20`) w/ stepped parting seam & `Ø4×24` lift-off pin |
| | **2** | `01_front_door_hinge_door.stl` | **ASA (Org)** | Flat bottom down (`+Z` up, `0.5%` ov) | No | `5.7 g` | Prismatic `5.4 mm` left door leaf (`M3×12` + M3 nut + Loctite 243) — swings `0°..218°` w/ spools (`0°..260°` Race Mode)! |
| | **2** | `01_front_door_latch_frame.stl` | **ASA** | Flat bottom down (`+Z` up, `1.0%` ov) | No | `10.3 g` | SE corner clamp over East PC panel (`M3×20`) w/ `Ø10×3` N52 magnet & **molded `0%`-ov V-shear overload locator lug** |
| | **2** | `01_front_door_handle.stl` | **ASA (Org)** | Flat bottom down (`+Z` up, `1.1%` ov) | No | `9.2 g` | Flush `5.4 mm` right door handle (`M3×12` + nut + Loctite 243) w/ N52 magnet & **V-shear receiver pocket** (`+1.20 mm` closed tip relief, `min_wall=1.824 mm`) |
| **Gantry & Motion** | **4** | `01_lgantry_box_q1.stl` | **PAHT-CF** | Upright (`+Z` up, H2D supp.) | **YES** | `2,725 g` | Monolithic L-gantry w/ Warren trusses, direct-tap MGN9H + POM bores, 4× zip slots (`0` thin walls!) |
| | **8** | `01_belt_tensioner_q1.stl` | **PAHT-CF** | Flat on `+Y` chamfer (`-Y` up) | Rec. | `37 g` | Sliding open-trough GT2 belt tensioner cartridge (`4.0 mm` take-up stroke) |
| | **8** | `01_belt_clamp_gt2.stl` | **ASA (Org)** | Flat bottom down (`+Z` up, `0%` ov) | No | `1.3 g` | Standalone `8 × 18.4 × 4.2 mm` straddling GT2 belt clamps (`2× M3×5×4` inserts each) |
| **Toolhead & CPAP** | **4** | `01_crossing_lower_pacf.stl` | **PPA-CF** | **INVERTED** (`Z=119` on bed!) | **YES** | `194 g` | Unified tapered monoblock w/ integrated aero-wings (`5.75 CFM`, `43.8 m/s` bead) |
| | **4** | `01_crossing_upper_pacf.stl` | **PPA-CF** | Flat split face down (`+Z` up) | **YES** | `78 g` | Upper crossing deck w/ `M6×1.0` PC4-M6 boss, cable arch & Breakout PCB bosses |
| | **4** | `01_fan_shroud_2510.stl` | **PPA-CF** | Flat fan face down (`-X` up) | **YES** | `21 g` | `2510` cold-end shroud (`5.23 mm` clear of CHC XL hotzone!) |
| | **2** | `01_cpap_top_manifold.stl` | **ASA (Org)** | Flat bottom down (`+Z` up) | No | `197 g` | North & South 18°-angled Y-manifold + WS7040 blower & driver deck |
| | **2+2** | `01_cpap_blower_strap.stl` & `01_cpap_driver_strap.stl` | **PAHT-CF** | Flat side down (`+Z` up, `0%` ov) | No | `13.9 g` | Standalone over-housing clamping bridges for WS7040 blower & BLDC driver PCB |
| | **4** | `01_cpap_umbilical_clip.stl` | **ASA (Org)** | Flat (`+Z` up, `0%` ov) | No | `5 g` | Tri-channel open-C clip (`Ø20.3` hose snap + `Ø5.8` PTFE + `Ø6.2` snug `H-Q-UMB` cradle) |
| **Spools** | **4** | `01_spool_dock_rail.stl` | **ASA** | Flat back down (`+X` up) | No | `70 g` | Low-CG Quick-Detach dovetail wall socket (2× East + 2× West) |
| | **4** | `01_spool_arm_qd.stl` | **PAHT-CF** | Upright (`+Z` up, H2D supp.) | Rec. | `181 g` | Tool-free QD spool arm w/ twin `608-2Z` bearings & cleared `PC4-M6` Bowden lug |
| | **1** | `01_spool_bench_stand.stl` | **ASA** | Upright (`+Z` up) | No | `1,098 g` | Optional standalone 4-spool tabletop rack for Speed-Benchy Race Mode (`-4.8 kg` off frame!) |

### 1B. Custom CNC & SendCutSend Sheet-Metal / Polycarbonate Parts
| Qty | File (`manufacturing/`) | Process & Material | Notes |
|---:|---|---|---|
| **8** | `cnc/01_cnc_root_saddle_6061_qty8.step` | **CNC `6061-T6` Al** *(2 setups `-Y/+X`)* | **`agcad-cnc` `CNC ORDER-READY: YES`** (`CostIdx=1.00×`, `0.0%` undercut, `1.55 mm` min bridge). *Budget alt: print `01_ztruss_root_plug.stl` in PPA-CF (`61.6 Hz` vs `95.0 Hz`).* |
| **8** | `sendcutsend/02_scs_ztruss_beam_5052_0080in.step` | **`0.080"` `5052-H32` Al** (2 bends) | **`6×` every-other-hole M3 + `4×` M4 taps.** *`CRIT-05` `WAIVED_BY_HUMAN` (`2026-12-17`): user approved tapered triangle bend-zone relief!* |
| **8** | `sendcutsend/02_scs_root_bracket_5052_0080in.step` | **`0.080"` `5052-H32` Al** (1 bend) | `9/9` SCS `ORDER-READY: YES` |
| **4** | `sendcutsend/02_scs_thermal_ring_5052_0080in.step` | **`0.080"` `5052-H32` Al** (flat) | `9/9` SCS `ORDER-READY: YES` — isolates 300°C CHC XL from PPA-CF monoblock |
| **8** | `sendcutsend/02_scs_motor_shim_5052_0080in.step` | **`0.080"` `5052-H32` Al** (flat) | `9/9` SCS `ORDER-READY: YES` — thermal spreader under `Motor_X/Y` |
| **4** | `sendcutsend/02_scs_corner_flex_tab_5052_0100in.step` | **`0.100"` `5052-H32` Al** (flat) | `9/9` SCS `ORDER-READY: YES` — kinematic compliance link for 3rd Z-rail |
| **4** | `sendcutsend/02_scs_frame_tie_plate_5052_0080in.step` | **`0.080"` `5052-H32` Al** (1 bend) | **`10/10` SCS `ORDER-READY: YES`** — `492 mm` top rail stiffener + `10.2 mm` cable shelf + Micro-Fit U-slot |
| **1** | `sendcutsend/02_scs_bed_spider_5052_0187in.step` | **`0.187"` `5052-H32` Al** (flat) | `9/9` SCS `ORDER-READY: YES` — central `Ø92 mm` cutout routes `LC3_SE` cleanly clear of AC! |
| **4** | `sendcutsend/02_panel_side_pc_45mm_qty4.step` | **`0.177"` (`4.5 mm`) Clear PC** | Stressed-skin side panels (`3` Open-Front / `4` Benchy; inner bottom hole at `Z=102 mm`) |
| **1+1** | Central Elec Drop-Down Tray + Spine Bridge Plate | **`0.125"` + `0.100"` `5052-H32` Al** | `284×284×3.0 mm` PSU/SSR drop-down tray + `145×85×2.5 mm` RPi/HAT bridge |

---

## 2. Master Fastener, Washer & Heat-Set Insert Schedule (100% CAD-Verified)

> [!CAUTION]
> **FOUR CRITICAL FASTENER & TORQUE RULES — READ BEFORE TURNING A SINGLE SCREW:**
> 1. **Direct-Tap Plastic Bores (`286` Total) — All-ASA Zero-Tap Advantage (`Rev v0.7.6`):**
>    - **`ASA` (`206 / 286` bores = `72%` — ALL Frame Bases, ALL Frame Towers, BedCam):** Ductile (`15–25%` elongation) — **NO steel tap needed!** Drive standard M3 screws cleanly straight into `Ø2.80 mm` ASA bores (`0.5–0.7 N·m` two-finger stop!).
>    - **`PAHT-CF` (`80` bores — L-Gantries: `48` horizontal MGN9H rails + `32` vertical POM nuts):** Tap ONLY the **`48` horizontal MGN9H rail bores** using an `M3×0.5` HSS tap in a low-clutch cordless drill (~3 min total!) so annealed bone-dry Z-layers never split; the `32` vertical `Ø2.85 mm` POM-nut bores can be lightly chased or self-threaded.
>    - **`PPA-CF` (Toolhead):** **0 direct-tapped M3 bores** (uses brass inserts everywhere; tap only the `4× M6×1.0` PC4-M6 PTFE bosses!).
> 2. **`0.080"` (`2.032 mm`) `5052-H32` Al Z-Truss Taps (`48× M3×6`):** Soft `5052` aluminum has ~4 full M3 threads. **Apply 1 tiny drop of Loctite 243 (blue) and torque STRICTLY to `0.5–0.7 N·m` — NEVER overtighten!**
> 3. **Mean Well PSU Bottom Holes (`8× M4×6`):** Mean Well limits internal screw penetration to **`3.0 mm` max** (`3.0 mm` Al tray + `3.0 mm` PSU = `M4×6 SHCS` ONLY! Longer screws short mains internals!).
> 4. **Toolhead Thermal-Ring Ears (`8× M3×5×3`):** Use **ONLY `3.0 mm` short brass inserts** in `Mono_EarM3_L/R` (a standard `4.0 mm` insert will melt too close to the internal CPAP airway!).

### 2A. Brass Heat-Set Inserts, Press-In Magnets & Hardened Dowels (`72` M3×4 + `8` M3×3 + `36` M4 + `48` M5 + `20` Magnets + `18` Dowels)
| Insert Size (CAD Bore) | Req Qty | Part & Exact Hole Location | Purpose |
|---|---:|---|---|
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **8** | `01_frame_base_q1` (`Q1_DoorKnobInserts`, 2/quad) | High-cycle SKR service door thumbscrews |
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **16** | `01_lgantry_box_q1` (`LG_FlexNE_Ins`, 4/quad on 45° corner) | `02_scs_corner_flex_tab` bolts |
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **8** | `01_belt_tensioner_q1` (`Tensioner_M3Insert`, 1/cartridge) | High-tension side-pull GT2 belt adjuster |
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **16** | `Q1_BeltClamp_X/Y` (2/clamp × 8) | Straddling GT2 belt clamp blocks |
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **8** | `01_cpap_top_manifold` (`CPAP_Y_BlowerM3` + `DriverM3`, 4/mani) | Thin `4.4 mm` deck WS7040 blower & driver straps |
| **`M3 × 5 × 4 mm`** (`Ø4.7 mm`) | **16** | `01_crossing_lower_pacf` (`Lower_ClampInserts`, 4/quad) | Clamps Upper & Lower Crossing Decks across shear dowels |
| **`M3 × 5 × 3 mm` SHORT!** (`Ø4.7 mm`) | **8** | `01_crossing_lower_pacf` (`Mono_EarM3_L/R`, 2/quad) | Quick-release Thermal Ring + 2510 shroud ears (**3.0 mm ONLY!**) |
| **`M4 × 6 × 6 mm`** (`Ø5.6 mm`) | **4** | `01_frame_base_q1` (`Q1_DeckTab_M4`, 1 active/quad on floor) | Central Electronics drop-down tray corner tabs |
| **`M4 × 6 × 6 mm`** (`Ø5.6 mm`) | **16** | `01_frame_base_q1` (`Q1_Base_SpoolDockE/N_M4`, 4/dock E & W) | Quick-Detach Spool Dock wall sockets *(+16 optional on N/S)* |
| **`M4 × 6 × 6 mm`** (`Ø5.6 mm`) | **16** | `01_top_crown_arch` (8) + `01_top_crown_mid_arch` (8) (`11.5 mm` bore) | Diagonal Pyramidal Vault Spider Star Hub clamping |
| **`M5 × 7 × 8 mm`** (`Ø6.9 mm`) | **4** | `01_frame_base_q1` (`Q1_BedPed_M5`, 1/quad @ `(8,141)`) | Stationary Bed Spider pedestals |
| **`M5 × 7 × 8 mm`** (`Ø6.9 mm`) | **12** | `01_frame_tower_q1` (`Q1_TowerBase_M5Ins`, 3/quad bottom) | Vertical Base↔Tower structural tie bolts |
| **`M5 × 7 × 8 mm`** (`Ø6.9 mm`) | **32** | `01_frame_tower_q1` (`Q1_TopTieN/E_M5`, 8/quad outer top) | Full-Span `0.080"` Al Top Perimeter Tie-Angles |
| **`Ø10 × 3 mm` N52 Magnet** (`Ø10.10`) | **20** | `8` Tower rim + `8` Roof Hat feet + `2` SE Catch + `2` Door Handle | **1 single 20-pk!** Press flush (`0.15 mm` recessed) w/ 1 drop CA; check matching polarity! |
| **`Ø6 × 14 mm` Steel Dowel** (`98381A275`) | **8** | `4` Corner Arch + `4` Mid-Arch feet (`Ø6.06` press bore) | Engages Tower 45° `Ø6.24` funnel sockets for positive C4 alignment & overload XY shear stop (`41–74 N` magnet friction holds micro-sway!) |
| **`Ø4 × 24 mm` Steel Dowel** (`98381A237`) | **2** | `2` SW Front Door Frame Hinges (`Ø4.06` press bore) | Smooth mirror-finish lift-off hinge axles for Front Clear PC Door! |

### 2B. Complete Screw, Washer & Pin Location Table (All 4 Quadrants)
| Fastener (McMaster SKU) | Qty | Joint & Phase | Engagement / Critical Note |
|---|---:|---|---|
| **M2×6 SHCS** (`91292A831`) | **4** | Arducam B0202 → `01_bed_cam_mount` **(Phase D)** | `34×34 mm` PCB corners |
| **M2×10 SHCS** (`91292A833`) | **16** | `8× Omron D2F-L` → `01_lgantry_box_q1` **(Phase E)** | Direct-tap `Ø2.1 mm` bosses |
| **M2.5×6 SHCS** (`91292A027`) | **16** | `4×` Toolhead PCB (8) + RPi 4B (4) + Spine HAT (4) **(Phases A, F)** | Into standoffs / `Ø2.3 mm` PCB bosses |
| **M2.5×14 SHCS** (`91292A017`) | **16** | `4×` 2510 Cold-End Fans → `01_fan_shroud_2510` **(Phase F)** | Matches Sunon/GDSTIME `Ø2.8 mm` fan bores |
| **M3×5 Low-Head SHCS** (`93070A057`) | **16** | `4×` CHC XL Goliath flange → `02_scs_thermal_ring` **(Phase F)** | **`2.0 mm` head ONLY**; `3.0 mm` thread engagement |
| **M3×6 SHCS** (`91290A111`) | **64** | `48×` Cantilever MGN9R→`02_scs_ztruss_beam` **(Phase F)** + `16×` FlexTab→MGN12H **(Phase E)** | **Unified length!** `6/beam` every-other-hole (`0.5–0.7 N·m` + Loctite 243!) |
| **M3×6 BHCS** (`94500A221`) | **32** | `4×` Crossing Lower & Upper Decks → `8×` MGN9C **(Phase F)** | **`1.65 mm` button head** keeps `0.50 mm` split gap inside `2.20 mm` CB |
| **M3×8 SHCS** (`91290A113`) | **32** | `16×` Belt Clamps **(Phase F)** + `8×` Door Thumbscrews **(Phase G)** + `8×` Thermal Ring Ears **(Phase F)** | Thermal Ears engage `3.0 mm` short brass inserts |
| **M3×10 SHCS** (`91290A115`) | **156** | `32×` LG↔MGN12H + `32×` Z-Motors + `32×` POM Nuts + `16×` FlexTab↔LG + `16×` Crossing Clamps + `8×` CPAP Straps + **`16×` Skirt Plates + `2×` IEC C14 + `2×` USB-A** | Fits inside `2× 100-pk` (`44` spares!); skirt plates self-thread into ASA |
| **M3×12 SHCS** (`91290A117`) | **96** | `48×` Outer MGN9H→L-Gantry **(Phase E)** + `16×` SKR 3 EZ→Base **(Phase B)** + **`32×` XY Motors (Phase E)** | Every-other-hole `6/rail` hand-tapped (`3.0×Ø`); `3.47 mm` NEMA-17 depth (`0` bottom-out!) |
| **M3×12 BHCS** (`94500A264`) | **44** | `32×` CNC Root Saddle→MGN9H + `8×` Belt Tensioners + **`4×` Front Door Leaves & Handles (Phase H)** | Low-profile head clears Z-truss flange; `5.4 mm` door flanges + Loctite 243 leave **`+2.15 mm` shank / `+1.65 mm` nut clear of Tower!** |
| **M3×14 SHCS** (`91290A119`) | **84** | `84×` Tower MGN12 Z-Rails **(Phase C)** | Every-other-hole `7/rail` self-threading directly into ASA (`3.5×Ø` + `2.0 mm` swarf pocket!) |
| **M3×16 SHCS** (`91290A120`) + `24× M3 Nuts` (`91828A211`) | **58** | `16×` Z-Caps + `16×` Bowden + `8×` CPAP Mani + `2×` BedCam + **`16×` 4010 Door Fans w/ M3 Nuts** (`+4` nuts on Front Door + **`+4` nuts behind IEC C14 / USB-A bulkhead ears!**) | Self-threading ASA; 4010 fans, Front Door leaves & IEC/USB ears thru-bolted w/ M3 DIN 934 nuts! |
| **M3×16 BHCS** (`94500A265`) | **44** | `3×` Bolted `4.5 mm` PC Side Shear Panels (N/W/E) → ASA Towers **(Phase H)** | Self-threading `3.68×Ø` into ASA (`+56` spares in 100-pk for optional 4-PC Benchy lock!) |
| **M3×20 BHCS** (`94500A266`) | **4** | `2×` SW Door Frame Hinges + `2×` SE Magnetic Catches → West/East PC Panels **(Phase H)** | Clamps cleanly through `4.5 mm` West/East PC panels into existing ASA Tower bores! |
| **M3×35 SHCS** (`91290A135`) | **16** | `4×` Thru-BMG → `Motor_E` **(Phase E Step 6 — AFTER L-Gantry drop-in!)** | Clamps BMG + bracket directly to NEMA-17 face |
| **M4×6 SHCS** (`91290A139`) | **8** | Mean Well `LRS-600-24` (4) + `LRS-350-48` (4) → Al Tray **(Phase A)** | **STRICT `3.0 mm` max PSU penetration!** |
| **M4×8 SHCS** (`91290A140`) | **16** | `16×` Root Bracket→Z-Truss→CNC Saddle rear taps **(Phase F)** | `5.4 mm` combined Al thread into CNC saddle rear taps |
| **M4×10 SHCS** (`91290A144`) | **20** | `4×` Central Elec Drop-Down Tray tabs **(Phase C)** + **`16×` Spool Dock Wall Sockets (Phase H)** | `3.9 mm` brass insert engagement on Spool Docks (**`+2.15 mm` blind flash clear!**) |
| **M4×12 SHCS** (`91290A148`) + `6× M4 Nuts` (`91828A231`) | **6** | **`2×` Omron SSR w/ M4 Nuts (Phase A)** + **`4×` Rubber Feet w/ M4 Nuts (Phase B)** | Full M4 DIN 934 hex nut engagement on SSR & feet! |
| **M4×14 SHCS + M4 Washer** (`91290A150` + `98035A102`) | **16** | `01_crown_center_hub` → `8×` Diagonal Vault Arches **(Phase H)** | **ALWAYS use `M4 DIN 125` flat washers** inside `Ø9.6 mm` CBs! |
| **M4×16 SHCS** (`91290A154`) | **16** | `8×` CNC Root Saddle forward web thru-bolts → Z-Truss **(Phase F)** | `16.3 mm` moment span locking saddle + Z-truss |
| **M5×10 BHCS** (`94500A297`) | **32** | `4×` Full-Span `0.080"` Al Top Tie-Angles → Towers **(Phases C, G)** | **ISO 7380 low-profile head (`2.75 mm`)** keeps `10.2 mm` shelf open; 8 clamp M5 P-clamps! |
| **M5×14 SHCS + M5 Washer** (`91290A230` + `98035A103`) | **4** | `02_scs_bed_spider` → `4×` Frame Base Pedestals **(Phase D)** | Into 4× `M5×7×8` brass inserts (`+1.25 mm` blind flash clear w/ M5 washer!) |
| **M5×16 SHCS** (`91290A232`) | **3** | `02_scs_bed_spider` → `3×` TAL220B Load Cells **(Phase D)** | Through **`5.0 mm` SS base spacers** (`LC_BotSpc`, `6.25 mm` engagement!) |
| **M5×20 SHCS + M5 Nut** (`91290A242` + `91828A241`) | **8** | `8×` GT2 Toothed Idler Axle Pins in Belt Tensioners **(Phase E)** | Hex nut seats in `Tensioner_M5HexTrap_Top` |
| **M5×25 SHCS + M5 Washer** (`91290A252` + `98035A103`) | **12** | `12×` Base↔Tower vertical ties (`+12` M5 washers → `+1.05 mm` blind clear!) | Roof Hat `16× M5` bolts eliminated by press-in magnets + steel dowels! |
| **M5×35 BHCS** (`94500A340`) | **3** | TAL220B Load Cells → **`18 mm` SS Thermal Standoffs** → MIC-6 Bed **(Phase D)** | **`4.05 mm` into `5.0 mm` blind MIC-6 tap (`+1.00 mm` clear, `+2.20 mm` spider head clear!)** |
| **M5×40 SHCS + Nut + 2× Wash.** (`91290A258`) | **12** | `4×` Base Quadrant Seams (`Z=-60, -20, +22 mm`) **(Phase C)** | Passes cleanly through `28.0 mm` mated ASA walls + `2×` washers + M5 DIN 934 nut! |
| **M5×45 SHCS + Nut + 2× Wash.** (`91290A260`) | **16** | `4×` Tower Quadrant Seams (`Z=112.5, 162.5, 212.5, 312.5`) **(Phase C)** | Passes cleanly through `36.8 mm` mated ASA walls + `2×` washers + M5 nut (`25 mm` clear of MGN12!) |
| **M8×90 Hex + Nyloc** (`91287A355`) | **4** | `4×` QD Spool Arm twin-`608-2Z` roller axles **(Phase H)** | Snug without binding bearings |
| **DIN 6325 `Ø5×6` Dowels** (`98381A261`) | **8** | `4×` Crossing Lower↔Upper shear lock **(Phase F)** | 2/quad; light press fit into `Ø5.05 × 3.25 mm` pockets |
| **`8 mm` Shaft Collars** (`6436K11`) | **8** | `8×` T8×8 Z-Leadscrews atop `F8-16M` thrust bearings **(Phase B)** | Locks axial Z weight off NEMA-17 motor bearings |

---

## 3. Step 0 — Pre-Assembly Bench Prep (DO THIS FIRST!)

Complete ALL 5 bench-prep steps before assembling any quadrant. Doing this on an open workbench saves 3+ hours and eliminates every known bring-up hazard.

1. **Anneal CF Motion Parts & Tap ONLY `48` Horizontal PAHT-CF Rail Holes (ZERO Frame Tapping!):**
   - **No annealing needed on ASA Frame Bases, Towers, Magnetic Roof Hat, or Front Door hardware!** Anneal ONLY the `PAHT-CF` (`4×` L-Gantries) and `PPA-CF` (`4×` Toolhead decks & shrouds) parts per Bambu Lab TDS.
   - Using an **`M3×0.5` HSS spiral-point tap** (in a low-clutch cordless drill), tap ONLY the **`48` horizontal `PAHT-CF` L-Gantry MGN9H bores** (plus `4× M6×1.0` `PPA-CF` toolhead PTFE ports; optional light chase on `32` vertical `Ø2.85 mm` POM-nut bores). Blow out swarf cleanly. **Skip tapping on ALL `206` ASA Frame Base/Tower bores** — ductile ASA self-threads cleanly directly with M3 screws!
2. **Press Brass Heat-Set Inserts (`164` Total), `20× Ø10×3` N52 Magnets & `10×` Steel Alignment/Hinge Dowels:**
   - Press `72× M3×5×4`, `8× M3×5×3` SHORT (ONLY in `Mono_EarM3_L/R`!), `36× M4×6×6`, and `48× M5×7×8` brass inserts flush (`-0.1 mm`) with a soldering iron (`240°C` ASA, `275°C` PAHT-CF, `290°C` PPA-CF).
   - **Press-In `20× Ø10×3 mm` N52 Magnets (CHECK POLARITY WITH A MARKED MASTER MAGNET FIRST!):** Apply 1 tiny drop of thin CA/epoxy in each `Ø10.10 × 3.20 mm` pocket (the rear `Ø2.5 mm` air-vent prevents hydraulic bounce-back!) and thumb-press flush (`0.15 mm` recessed below mating plane):
     - `8×` **NORTH-pole UP** in `01_frame_tower_q1` top rim (`(236, 257.5)` & `(58, 255.5)` on all 4 towers).
     - `8×` **SOUTH-pole DOWN** (attracting!) in `01_top_crown_arch` `(236, 257.5)` & `01_top_crown_mid_arch` `(+58, 255.5)`.
     - `2×` + `2×` attracting pairs in `01_front_door_latch_frame` & `01_front_door_handle`.
   - **Press `8× Ø6×14 mm` Steel Roof Hat Dowels** (`7.0 mm` deep into `01_top_crown_arch` `(257.5, 236)` & `01_top_crown_mid_arch` `(-58, 255.5)`) and **`2× Ø4×24 mm` Steel Door Hinge Pins** (`9.0 mm` deep into `01_front_door_hinge_frame` leaving a `2.0 mm` solid floor and `14.6 mm` leaf engagement!).
3. **Cut Linear Hardware & Prep Stationary MIC-6 Bed:**
   - **Leadscrews (`8×`):** Trim `400 mm` T8×8 rods down by `10 mm` to **`390.0 mm`**; chamfer cut ends so `POM` nuts and `608-2Z` bearings slide cleanly.
   - **Cantilever MGN9C Rails (`8×`):** Trim `200 mm` HIWIN MGN9 rails by `9 mm` from one end to **`191.0 mm`** (`e_start = 6.0 mm` on the trimmed end so rail holes align to `Y = 10, 30, 50, 70, 90, 110, 130, 150, 170, 190 mm`). Keep plastic rail keepers on all carriages until mounted!
   - **MIC-6 Cast Al Bed (`254×254×6.35 mm`):** On the underside, drill and blind-tap `3× M5×0.8` (`5.0 mm` deep — do NOT break through top!) at `(+20, +90)`, `(-52, -58)`, and `(+92, -58) mm` relative to bed center, plus `1× M4×0.7` (`4.5 mm` deep) near `(+110, +108) mm` for the green/yellow PE earth ring terminal. Adhere the Keenovo 500W silicone heater mat cleanly centered over the `3× Ø14 mm` bolt cutouts. **Crimp (NEVER solder!)** the `125°C` thermal cutoff in series with the AC Live lead using bare high-temp metal crimp barrels + fiberglass sleeve.
4. **BIGTREETECH SKR 3 EZ V1.0 Electrical Safety Prep (ALL 4 BOARDS!):**
   - **Verify & Remove `120 Ω` CAN Termination on `Q1, Q2, Q3`:** With power OFF, measure resistance between `CAN-H` (`PB9`) and `CAN-L` (`PB8`) on each SKR 3 EZ board. Remove/desolder the onboard `120 Ω` SMD terminator on **`Q1`, `Q2`, and `Q3`** (measuring `> 10 kΩ` open). Leave `120 Ω` populated **ONLY on `Q4`** — paired with the `120 Ω` terminator on the **Central Spine HAT**, total bus impedance will be **`60 Ω`**!
   - **Set Power Selection Jumpers on ALL 4 Boards:**
     - Slots `X` & `Y` (`BTT EZ5160 Pro`): Jumper to **`MOT-PWR` (`48V` — label RED)**.
     - Slots `Z` (`Z_N`), `E0` (`Z_E`), & `E1` (`BMG`): Jumper to **`POWER` (`24V` — label BLUE)**.
   - **Flash Firmware & Label Boards (`Q1_NE`, `Q2_NW`, `Q3_SW`, `Q4_SE`):** Plug each SKR 3 EZ one at a time via USB Type-B, flash Katapult/Klipper (`STM32H723` / `H743`, `1 Mbps` CAN on `PB8/PB9`), record each board's CAN UUID, and stick a label on each PCB!
   - **Mean Well `115V / 230V` Switch Check:** Confirm the recessed red voltage switch on BOTH `LRS-600-24` and `LRS-350-48` matches your mains (`115V` for North America!).
5. **Harness Pinout Visual Safety Check (Especially Premade LCSC Harnesses!):**
   - Inspect all `8× H-Q-ENDSTOP` and `4× H-QUAD-CAN` (`Z_PROBE` leg B2) `JST XHP-3` plugs against official SKR 3 EZ V1.0 silkscreen (`Pin 1 = +5V | Pin 2 = GND | Pin 3 = SIG`; MCU `X=PC1`, `Y=PC3`, `Z=PC0`): **confirm Pin 1 is EMPTY on every single one!**
   - **`2× H-CPAP-PWM` (`SERVOS` `PE5`):** BTT SKR 3 EZ `SERVOS` places **`+5V` at center Pin 2** (`GND` & `PE5` outer). Order the `XHP-3` housing **uninserted (loose-in-bag)**, verify your physical SKR 3 EZ V1.0 silkscreen & DMM continuity first, then snap `RED (+5V → center Pin 2)`, `BLK (GND)`, `YLW (PE5)` into `XHP-3` feeding the `2×` inline **`3.3V→5V` BSS138 level-shifter modules** (`LV1 ← PE5`, `HV ← +5V`, `HV1 → WS7040 VSP`) wrapped cleanly in heatshrink.

---

## 4. Phased Mechanical & Wiring Assembly (`Phases A–H`)

### Phase A — Central Electronics Drop-Down Deck, Dual PSUs & EMI-Isolated Central Wiring

![Phase A — Central Electronics Drop-Down Deck, Dual Mean Well PSUs, Spine HAT & 4-Layer Central Wiring](assets/build_guide/02_central_deck_wiring.png)

#### Hardware Needed
`00_ref_central_elec_deck` (`3 mm` Al tray + `2.5 mm` bridge plate), `LRS-600-24`, `LRS-350-48`, `Omron G3NB-210B-1` SSR + thermal paste, `RPi 4B`, `Central Spine HAT`, WAGO 221-415 blocks, IEC C14 fused inlet, 5-stud PE Star Bar, `8× M4×6 SHCS` (**STRICT MAX!**), **`2× M4×12 SHCS` + `2× M4 DIN 934 Hex Nuts`**, `4×` `42 mm` bridge standoffs, `4×` `20 mm` M2.5 HAT standoffs, `8× M2.5×6 SHCS`.

#### Step-by-Step Assembly & Wiring
1. **Mount PSUs & SSR onto the `3.0 mm` Al Tray:**
   - Bolt `Mean Well LRS-600-24` (South half, `Y < 0`, Case 292) and `Mean Well LRS-350-48` (North half, `Y > 0`, Case 207A) from underneath using **`8× M4×6 SHCS` ONLY** (terminal barrier strips facing East `+X` toward the AC corridor!).
   - Apply a thin film of thermal compound under `Omron G3NB-210B-1` SSR (`X = +110.5, Y = -120.8..-73.2`) and bolt directly to the `3 mm` Al tray with **`2× M4×12 SHCS` + `2× M4 DIN 934 Hex Nuts`**.
   - Mount the WAGO 221-415 Live/Neutral blocks and 5-stud M5 PE Star Bus Bar strictly on the **East `+X` corridor (`X = +89..+136 mm`)**. Pre-attach the IEC C14 switched inlet onto `01_skirt_plate_iec_ac` (**`2× M3×10 SHCS` + `2× M3 DIN 934 Hex Nuts`**; **ORIENT SOCKET-DOWN** so the bottom C13 receptacle clears Spool E1 by `+18.3 mm` using a **downward/rear-exit 90° C13 mains cord** — lift tool-free QD Spool E1 off in 1 second to flip the upper rocker switch or drive the top-left skirt bolt in Phase C!) and mount the `22 mm` 2×NC Mushroom E-Stop + `0.75–1.0 m` `29 mm`-pitch USB-A 3.0 bulkhead onto the orange `01_skirt_plate_front_io` (**`2× M3×10 SHCS` + `2× M3 DIN 934 Hex Nuts`**, installed onto Q4 Front-Right skirt in Phase C!).
2. **Wire the 110V AC East Corridor & High-Current DC Trunks:**
   - Connect `H-AC-IN` (14 AWG, **bump cut to `320 mm`** for `6.3 mm` insulated spades; `251.1 mm` CAD path) from Q1 East IEC C14 → WAGO Live/Neutral + PE Star Bar (`X >= 139 mm`, `>= 119 mm` from `ADS1220`, **`+10.24 mm` air gap** from `H-ESTOP-SSR` — dress with 600V UL3135 insulation + PET split sleeve!).
   - Connect `H-AC-PSU24` (14 AWG) & `H-AC-PSU48` (16 AWG) from WAGO/PE → Mean Well `L / N / FG` barrier terminals (`M4` fork/ring terminals `<= 8.0 mm` wide).
   - Connect `H-AC-BedSSR` (14 AWG) from WAGO Live → **Omron SSR NORTH end AC Load Pin 1** (keep BOTH AC Load Pins 1 & 2 on the North end `Y = -72` and 24V DC Input Pins 3 & 4 on the OPPOSITE South end `Y = -122` for **`+45.46 mm` AC↔DC separation**; leave Pin 2 + Neutral ready for Keenovo bed leads in Phase D!).
   - Bolt `H-DC48-TRUNK` (`12 AWG` ORG/BLK, `260 mm`, label **`48V ONLY`**) to `LRS-350-48` `+V/-V`, and `H-DC24-TRUNK` (`10 AWG` RED/BLK, `260 mm`, label **`24V ONLY`**) to `LRS-600-24` `+V/-V`. **Do NOT plug XT60s into the Spine HAT yet!**
3. **Install RPi 4B + Central Spine HAT Bridge:**
   - Install `4×` `42 mm` brass standoffs onto the Al tray, bolt the `145×85×2.5 mm` Al Bridge Plate (`+3.5 mm` clear above `41 mm` tall `LRS-600-24`), mount `RPi 4B` with `4× M2.5×6 SHCS`, install `4×` `20 mm` M2.5 standoffs, and seat the **Central Spine HAT** with `4× M2.5×6 SHCS`.
   - Plug the Spine end of `4× H-QUAD-PWR` (Mini-Fit Jr. 6P, West edge `X = -33`), `4× H-QUAD-CAN` (Micro-Fit 4P, East edge `X = +61`), `H-ESTOP-P2` (Micro-Fit 2P, **`680–700 mm` cut**, West LV corridor `X=-50` → Q4 E-Stop `NC2`!), `H-CALIB-USB` (**`0.75–1.0 m`**, West LV corridor `X=-58` → RPi4 USB3), **`H-USB-Q1`** (`0.60 m` USB-A end into RPi 4B), and **`H-AI-CAM`** (Arducam USB-A into RPi 4B). Route `H-ESTOP-SSR` (**`820 mm` cut**, `698.8 mm` CAD path) from `Q1 SKR HE0` → Q4 E-Stop `NC1` → **Omron SSR South end DC Pins 3 & 4** (`+45.46 mm` clear of North AC Pins 1&2!). Bundle each quadrant's PWR + CAN pair neatly toward its corresponding corner (`Q1 NE`, `Q2 NW`, `Q3 SW`, `Q4 SE`).

![Phase A2 — Modular Skirt I/O Plates (Q4 Front-Right 22mm E-Stop + 29mm USB-A 3.0 | Q1 Rear-East Switched IEC C14)](assets/build_guide/12_skirt_front_io_and_iec_ac.png)

![Phase A3 — Full Under-Bed Cutaway (Z = -28 mm): Complete 25-Harness 3D Wiring, East AC / West LV Separation & Dual-Tube CPAP Branch](assets/build_guide/13_underbed_25harness_wiring_and_cpap.png)

---

### Phase B — 4× Quadrant Frame Bases, Dual-Z Drives & SKR 3 EZ V1.0 Bays (Repeat ×4!)

![Phase B — Quadrant Frame Base, Dual-Z Steppers, Concealed 45° Gable Tunnel, Floor Zip Bridges & SKR 3 EZ V1.0 Bay](assets/build_guide/03_base_skr_wiring.png)

> [!IMPORTANT]
> **CRITICAL WIRING ORDERING RULE (DO NOT BOLT SKR DOWN FIRST!):**
> Before bolting the SKR 3 EZ PCB into the base bay, pre-lay `H-Q-STEP-ZN`, `H-Q-STEP-ZE`, and the SKR bay slack of `H-QUAD-PWR` & `H-QUAD-CAN` (plus `H-USB-Q1` on `Q1` only!) cleanly through `Base_BayFloorWireNotch` (`Z = -101 mm`) and secure them to the 4 integral base floor zip-tie bridges (`Base_ZipTrunk0`, `Base_ZipTrunk1`, `Base_ZipMotZN`, `Base_ZipMotZE`). Trying to fish 6P Mini-Fit ferrules under an already-bolted SKR wastes 20 minutes per quadrant!

#### Hardware Needed (Per Quadrant · Multiply ×4 for Full Machine)
`1× 01_frame_base_q1`, `2× 17HS4401` Z-steppers, `2× D19L25` jaw couplers, `2× 608-2Z` bearings, `2× 01_z_thrust_cap`, `2× F8-16M` thrust bearings, `2× 8 mm` shaft collars (`6436K11`), `1×` Rubber Foot + **`1× M4×12 SHCS` + `1× M4 Hex Nut`**, `8× M3×10 SHCS`, `4× M3×16 SHCS`, `1× BTT SKR 3 EZ V1.0` (w/ `2× EZ5160 Pro` + `3× EZ2209` seated), `4× M3×12 SHCS`.

#### Step-by-Step Assembly & Base Pre-Wiring
1. **Install Corner Foot:** Bolt `1×` Ø25 mm rubber foot into `Q1_FootPocket` under the outer NE corner (**`M4×12 SHCS` + `M4 DIN 934 Hex Nut`** inside base floor).
2. **Mount Dual Direct-Drive Z-Steppers (`Motor_Z_N` & `Motor_Z_E`):**
   - Lift `Motor_Z_N` (`(44, 221)`) under the monolithic North Z-shelf with its **JST-PH6 connector facing `-Y` (inward into open interior!)** and fasten top-down through the Z-thrust deck access bores using **`4× M3×10 SHCS`**.
   - Repeat for `Motor_Z_E` (`(221, 44)`) with its **JST-PH6 connector facing `-X` (inward!)** using **`4× M3×10 SHCS`**.
   - Slip `2× D19L25` `5×8 mm` flexible jaw couplers (w/ 98A orange spiders) onto the `5 mm` motor shafts and tighten the lower grub screws onto the shaft flats; rotate the upper coupler hub so its grub screw faces the **`15 × 16 mm` front hex-key access window (`Q1_ZThrustN/E_GrubWin`)** ready for Phase E!
3. **Install Dual-Z Bearing & Thrust Stack:**
   - Drop `2× 608-2Z` bearings into `Q1_ZThrustN/E_608Seat` (`Z = 8.95..15.95 mm`).
   - Bolt `2× 01_z_thrust_cap` down over the `608-2Z` bearings using **`4× M3×16 SHCS`** into the pre-tapped `Ø2.80 mm` ASA bores (`3.90×Ø`, `0.5–0.7 N·m`!).
   - Place `2× F8-16M` axial thrust bearings (grooved washer faces facing balls, light PTFE grease!) and `2×` `8 mm` shaft collars (`6436K11`, loose for now) atop the caps ready for leadscrews in Phase E.
4. **Pre-Lay Base Floor Harnesses (Zero Crossings!):**
   - Plug `H-Q-STEP-ZN` (**`460 mm`**) into `Motor_Z_N`, clip to **`Base_ZipMotZN`** (`(82, 232)`), and pass along Floor Lane #1 (`X = 95, Z = -101`) into the West SKR bay gutter (`X = 73, Y = 248.5`).
   - Plug `H-Q-STEP-ZE` (**`720 mm`**) into `Motor_Z_E`, clip to **`Base_ZipMotZE`** (`(232, 100)`), route across at `Z = -92` (strictly above floor power/CAN lanes!), and drop into Floor Lane #2 (`X = 106, Z = -101`) into the outer West SKR gutter (`X = 73, Y = 255.0`).
   - Leave `Base_ZipTrunk0` (`(114, 178)`) and `Base_ZipTrunk1` (`(152, 198)`) with loose `2.5×100 mm` zip loops ready to capture `H-QUAD-PWR` (Lane #3 `X = 120`) and `H-QUAD-CAN` (Lane #4 `X = 136`) once the 4 bases mate around the Central Deck.
5. **Mount Outward-Facing `BTT SKR 3 EZ V1.0`:**
   - Orient the SKR 3 EZ PCB facing **outward (`+Y`)** with its **USB Type-B & MicroSD edge on the East (`+X`, `X = 179..196`)** and **`EZ5160 Pro` `X/Y` drivers on the East half (`X = 138..174`)** directly behind the door 4010 fan!
   - Fasten with **`4× M3×12 SHCS`** into the pre-tapped `Ø2.80 mm` ASA standoff rails (`Q1_MCU_RailL/R`, `3.40×Ø`).

---

### Phase C — 4-Quadrant Frame Joinery, Towers, Direct-Tap MGN12 Z-Rails & Al Tie-Angles

![Phase C — Frame Tower, Every-Other-Hole Direct-Tap MGN12 Z-Rails, True Thru-Pass NE Corner Raceway & BMG Mount](assets/build_guide/04_tower_rails_raceway.png)

> [!WARNING]
> **TWO CRITICAL BUILD SEQUENCE RULES:**
> 1. Bolt all `4× 02_scs_frame_tie_plate` Full-Span Aluminum Top Tie-Angles onto the towers **NOW** (before wiring in Phase G!), leaving the 8 P-clamp bolt locations (`X = ±128, ±220`) backed out 2 turns ready for the **`8× 1/2"` (`3225T15`)** EPDM M5 cable P-clamps in Phase G!
> 2. **DO NOT bolt the top-beam `BMG` Bowden Extruders (`01_bowden_extruder_mount`) on yet!** Wait until **Phase E Step 6 (AFTER dropping the L-Gantries straight down into the Towers)** — `BMG` overhangs `Y = 222.85 mm` inside the `Y = 232.0 mm` L-Gantry drop-in corridor!

#### Step-by-Step Frame & Z-Rail Assembly
1. **Mate All 4 Frame Bases Around the Central Electronics Deck:**
   - Interlock the 4 Bases using their molded `Ø8 mm` alignment keys (`Q1_BaseKey_Male/Fem`) on a flat workbench.
   - Install **`12× M5×40 SHCS` + `24× M5 DIN 125 Washers` + `12× M5 DIN 934 Hex Nuts`** across all 4 base seams (`3/seam` at `Z = -60, -20, +22 mm` through `28.0 mm` mated walls). Check squareness diagonally (`<= 0.5 mm` delta) before final snugging.
   - Lift the Phase A **Central Electronics Drop-Down Deck** into the underside recess and fasten the 4 corner tabs with **`4× M4×10 SHCS`** into the `4×` base floor `M4×6×6` inserts.
   - Route each quadrant's `H-QUAD-PWR` (`680 mm`) and `H-QUAD-CAN` (**`880 mm`**) from the Spine HAT through its Base floor notch (`Base_ZipTrunk0/1`), plus `Q1`'s `H-USB-Q1` (`0.60 m` right-angle USB-B end down `X = 163.5 → 150 →` riser `(181, 249)` straight into `Q1` SKR USB Type-B!).
   - Fasten all **`4×` Modular ASA Skirt Accessory Plates** (`01_skirt_plate_iec_ac` on Q1 Rear-East — install BEFORE docking Spool E1 so the top-left bolt has straight hex-driver access!, `01_skirt_plate_front_io` on Q4 Front-Right, `2× 01_skirt_plate_blank` on Q2 & Q3) onto the base `88×52 mm` ports using **`16× M3×10 SHCS`** self-threading into ASA (`0.5–0.7 N·m`!).
2. **Bolt All 4 ASA Frame Towers onto Bases & Join Tower Seams:**
   - Seat each `01_frame_tower_q1` flush atop its Base (`Z = +70 mm`), engaging the `Ø8 mm` seam alignment keys.
   - Drive **`12× M5×25 SHCS` + `12× M5 DIN 125 Washers`** (`3/quad`) upward through the Base side pockets (`Z = 40..56 mm`) into the Tower bottom `M5×7×8` brass inserts (`+1.05 mm` blind clearance!).
   - Fasten all 4 vertical Tower seams with **`16× M5×45 SHCS` + `32× M5 Washers` + `16× M5 Hex Nuts`** (`4/seam` at `Z = 112.5, 162.5, 212.5, 312.5 mm` through `36.8 mm` mated walls — guaranteed **`25.0 mm` clear** of every MGN12 rail bolt!).
3. **Bolt Full-Span `0.080"` Al Top Perimeter Tie-Angles (`4× 02_scs_frame_tie_plate`):**
   - Seat all 4 bent aluminum tie-angles across the top outer perimeter (`Z = 363.2..384.5 mm`, `10.2 mm` horizontal cable shelf facing outward at the bottom, drop-in Micro-Fit U-slot aligned over `Q1_WireGrommet_TH` at `u = +72 mm`!).
   - Fasten with **`32× M5×10 ISO 7380 BHCS`** (`8/side` low-profile button heads into Tower `M5×7×8` inserts, keeping `Y = 271..276.3` open for cables!). Leave the 8 P-clamp locations (`u = +128, +220` on all 4 sides) backed out 2 turns for Phase G!
4. **Install All `12×` `HIWIN MGN12H-300` Z-Rails (Every-Other-Hole Direct-Tapped!):**
   - On each Tower's `3` vertical rail beds (`North`, `East`, and `45° NE Corner`, `Z = 75..375 mm`), align each `300 mm` MGN12H rail (`12` factory holes @ `25 mm` pitch) and bolt **EVERY OTHER HOLE + BOTH ENDS (`i = 0, 2, 4, 6, 8, 10, 11` = `7` bolts/rail)** using **`84× M3×14 SHCS`** self-threading directly into the `Ø2.80 × 12.5 mm` ASA bores (`3.50×Ø` engagement + `2.0 mm` swarf pocket — NO steel tap needed!). Torque evenly center-out to **`0.5–0.7 N·m`**.
   - Slide every carriage full travel (`Z = 75..375 mm`) by hand to verify silky, bind-free motion.

---

### Phase D — Stationary Bed Stack, 3× TAL220B Load Cells & Low-Chamber Arducam (`Z = 28 mm`)

![Phase D — Stationary MIC-6 Bed Stack, 3× TAL220B Load Cells, Central Ø92 mm EMI Routing & Low-Chamber Arducam B0202](assets/build_guide/08_bed_stack_cam.png)

#### Step-by-Step Stationary Bed & Camera Assembly
1. **Bolt `02_scs_bed_spider` (`0.187"` Al):** Fasten to the 4 Frame Base pedestals (`(8,141), (-141,8), (-8,-141), (141,-8)`) using **`4× M5×14 SHCS` + `4× M5 DIN 125 Washers`** into the `4×` `M5×7×8` brass inserts (`+1.25 mm` blind flash clearance!).
2. **Mount `3× TAL220B` (`55 mm`) Load Cells & Route EMI-Isolated Shielded Leads:**
   - Mount each load cell's fixed end onto `02_scs_bed_spider` at `(-20,+90)`, `(-92,-58)`, and `(+52,-58)` with **`3× M5×16 SHCS`** through **`3× 5.0 mm` SS base spacers** (`LC_BotSpc`, directional arrow pointing DOWN toward spider!).
   - **CRITICAL EMI ROUTING (`>= 62.8 mm` FROM 110V AC!):** Route `Wire_LC1_North` and `Wire_LC2_SW` around the West perimeter to Spine HAT `ADS1220` headers; route **`Wire_LC3_SE`** inward and **straight down through the giant `Ø92 mm` Bed Spider center cutout (`(28, -24)`)**, then forward at `Z = -36.5` strictly West of the AC corridor (`>= 62.8 mm` clear of `110V AC`!). Crimp `3×` Micro-Fit 3.0 4P receptacles (`43025-0400`) onto the 3 stock shielded pigtails and plug into Spine HAT `LC1/LC2/LC3`.
3. **Bolt Prepped MIC-6 Bed + Keenovo Heater Stack:**
   - Place **`3× 18.0 mm` SS thermal standoffs** (`LC_TopSpc`, `10 mm` OD) atop the load-cell free ends at `(+20,+90)`, `(-52,-58)`, `(+92,-58)` and fasten upward through load cell + standoff into the MIC-6 blind M5 taps using **`3× M5×35 BHCS`** (`4.05 mm` engagement, `+1.00 mm` blind tap clearance, `+2.20 mm` head clearance above Bed Spider!).
   - Route Keenovo AC leads (w/ crimped `125°C` cutoff!) down the East corridor to **Omron SSR North AC Load Pin 2** (`Y = -72`) & WAGO Neutral; connect the MIC-6 `M4` green/yellow PE earth bond (`Wire_PE_BedBond`) directly to the PE Star Bar; route Keenovo's built-in 100K NTC (`H-Q1-AUX`, `600 mm` stock / `340.6 mm` CAD path) out the **North-East side** (`+61.71 mm` clear of `AC_PSU48`, `+88.12 mm` from `AC_IN`, `+194.33 mm` from `AC_BedRise`) into **`Q1` SKR `THB`**.
   - Lay the `257×257 mm` Bambu Gold Textured PEI spring-steel plate on the magnetic sheet.
4. **Install `Q1`-Only Low-Chamber Bed AI Camera (`Z = 28 mm`):**
   - Bolt `Arducam B0202` onto `01_bed_cam_mount` (`4× M2×6 SHCS`), plug in `H-AI-CAM` (`JST-ZH4`), and bolt the wedge onto `Q1`'s inner East base wall (`Y = 96 & 160, Z = 28 mm`) using **`2× M3×16 SHCS`** (direct-tapped `3.47×Ø`). Route `Wire_USB_BedCam` down `(228, 128)` to RPi 4B USB!

---

### Phase E — 4× Monolithic L-Gantries, Direct-Tap MGN9H Rails, XY Drives & Z-Flex Loops (Repeat ×4!)

![Phase E — Monolithic PAHT-CF L-Gantry, Direct-Tap MGN9H Rails, XY Motors, 4× Integral Zip Slots & Constant-Length Z-Flex Loop](assets/build_guide/05_lgantry_zflex_wiring.png)

#### Step-by-Step L-Gantry Bench Sub-Assembly & Z-Installation (Per Quadrant)
1. **Bolt Outer `200 mm` `HIWIN MGN9H` Rails (Every-Other-Hole Direct-Tapped!):**
   - Mount `MGN9H_OuterN` (`Z = 88.25 mm`) and `MGN9H_OuterE` (`Z = 149.75 mm`) starting at `u = 4.0 mm` using **EVERY OTHER HOLE + FAR END (`u = 14, 54, 94, 134, 174, 194 mm` = `6` bolts/rail)** with **`12× M3×12 SHCS`** into pre-tapped `Ø2.80 × 10.6 mm` PAHT-CF bores (`3.00×Ø` + `1.6 mm` swarf pocket, `0.5–0.7 N·m`!).
2. **Install Dual `2-Flat T8×8 POM Nuts` & `Omron D2F-L` Endstops:**
   - Drop `2×` 2-flat POM nuts (**barrel pointing UP!**) into `Q1_LG_POMRecessN/E` (`(44, 221)` & `(221, 44)`) and fasten with **`8× M3×10 SHCS`** into the pre-tapped `Ø2.85 mm` PAHT-CF bores.
   - Fasten `2× Omron D2F-L` microswitches onto `Q1_LG_OmronBossN/E` (`(192, 202.15, 107.5)` & `(202.15, 192, 130.5)`) with **red plungers facing `-X` / `-Y` toward oncoming MGN9H carriages** using **`4× M2×10 SHCS`**.
3. **Install Side-Pull GT2 Belt Tensioners & `48V` XY Steppers (`Motor_X` & `Motor_Y`):**
   - Assemble `2× 01_belt_tensioner_q1` cartridges with `2×` `GT2 20T` toothed idlers, `2× M5×20 SHCS`, and `2× M5 Hex Nuts` in top hex traps. Slide into North & East tensioner pockets and thread `2× M3×12 BHCS` into the tensioner M3 inserts (mid-stroke!).
   - Place `2× 02_scs_motor_shim` (`0.080"` Al thermal spreaders) against the monolithic motor decks (`Motor_X` underside `Z = 53`, `Motor_Y` topside `Z = 185`). Bolt `2× StepperOnline 17HS16-2004S1` (`48V` XY steppers w/ `16 mm` tall `GT2 20T` pulleys pre-fitted!) using **`8× M3×12 SHCS`** (`3.47 mm` NEMA-17 tap engagement -> zero bottom-out! Use a `115 mm` long 2.5 mm hex driver through the straight `Ø6.2 mm` rear access bores `Q1_LG_MotRearDrvX/Y`!). Verify pulley grub screws align with `Q1_LG_MotGrubPortX/Y`.
4. **Pre-Zip Moving L-Gantry Harnesses (`H-Q-STEP-XY` ×2 + `H-Q-ENDSTOP` ×2):**
   - Plug `H-Q-STEP-XY` (**`1,200 mm`**) into `Motor_X` (JST `+Y`) and zip-tie to **`LG_ZipN_MotX`** (`(168.5, 231, 79)`) → **`LG_ZipN_Flex`** (`(204, 231, 119)`), joining `H-Q-ENDSTOP` (**`1,150 mm`**, `X-STOP`) along the way.
   - Plug `H-Q-STEP-XY` (**`1,200 mm`**) into `Motor_Y` (JST `+X`) and zip-tie to **`LG_ZipE_MotY`** (`(231, 168.5, 159)`) → **`LG_ZipE_Flex`** (`(231, 204, 119)`), then sweep up & around above `NEFlexPad` (`Z = 170.5`, `+15 mm` clear of `FlexTab` bolts!) to join the common Z-Flex takeoff bundle at **`LG_ZipN_Flex` (`(204, 235, 121.5)`)**!
5. **Drop L-Gantry into Tower, Thread Leadscrews & Anchor Constant-Length Z-Flex U-Loop:**
   - Lower the L-Gantry cleanly straight down into the open Tower top (**BEFORE mounting BMG extruders!**). **First** bolt `02_scs_corner_flex_tab` (`0.100"` Al) to the open 45° `MGN12H_NE` carriage (**`4× M3×6 SHCS`**): the gantry covers these screws once it is in. Lower the gantry about `5 mm` toward the machine center, then push it outward so the tab's screw heads drop into the gantry's pocket. Drive the **`4× M3×10 SHCS`** into the L-Gantry NE inserts **from outside, through the four `Ø7.6 mm` driver holes in the tower's NE corner**, before any wire goes in the NE raceway. Then bolt the L-Gantry to the North & East `MGN12H` carriages (**`8× M3×10 SHCS`** through inner CBs).
   - **Gantry to MGN12H screws (`32× M3×10`): `0.25 N·m`, no more.** The holes are slots, so the head presses on about 11 mm² of plastic. Leave all eight per gantry loose, slide the gantry through its full Z travel, then tighten.
   - Thread both `390 mm` T8×8 leadscrews down through the POM nuts, `8 mm` shaft collars, `F8-16M` thrust bearings, `608-2Z` bearings, and into the `D19L25` jaw couplers. Push each leadscrew down firmly against the `F8-16M` thrust stack, lock the `8 mm` shaft collar set screw (carrying 100% of Z gravity load!), and reach straight through the **`15 × 16 mm` front Base hex-key window (`Q1_ZThrustN/E_GrubWin`)** to tighten the upper jaw coupler grub screw!
   - Form the **`~255 mm` constant-length teardrop Z-Flex U-loop** (`R_bend >= 25 mm`) from `LG_ZipN_Flex` to **`Tow_ZFlexAnchor`** (`(222, 256, 185)` on Tower NE column), zip-tie firmly, and route the stationary `Wire_HQ_ZFlexDrop` tail straight down `(210, 241.5)` into Base Floor Lane #6 (`X = 166, Z = -101.2`) → East SKR riser `(192, 243.5)`! Move the gantry manually from `Z = 0` to `Z = 200` to confirm zero snagging or tension at `Z = 0`, `95`, and `200 mm`!
6. **Install `4×` Top-Beam BMG Bowden Extruders (NOW That All 4 L-Gantries Are Seated!):**
   - Bolt each `01_bowden_extruder_mount` atop each quadrant's North top beam (`X = 84..185, Y = 255.5`) using **`16× M3×16 SHCS`** (`4/quad` self-threading `3.32×Ø` into ASA).
   - Sandwich `00_ref_bmg_extruder` and `17HS4401` (`Motor_E`, **JST-PH6 facing `+Y` outward!**) through the mount using **`16× M3×35 SHCS`** (`4/quad`). Screw `1× PC4-M6` brass coupler into each BMG exit port.

---

### Phase F — 8× Tapered Z-Truss Cantilevers, CNC `6061-T6` Root Saddles, GT2 Belts & 4× Monoblock Toolheads (Repeat ×4!)

![Phase F — Tapered Z-Trusses, CNC 6061-T6 Root Saddles, Monoblock Toolhead, Breakout PCB & Ø20.3 mm Open-C CPAP/PTFE/UMB Clip](assets/build_guide/06_cantilever_toolhead_umb.png)

#### Step-by-Step Cantilever & Monoblock Toolhead Assembly (Per Quadrant)
1. **Assemble Both Cantilever Beams (`Lower_Y` & `Upper_X` — 2/quad):**
   - Mate `01_cnc_root_saddle_6061` (`CNC 6061-T6`, open `-Y` rail-bolt relief step facing UP toward rail flange!), `02_scs_ztruss_beam` (`0.080"` Al), and `02_scs_root_bracket` (`0.080"` Al):
     - Drive **`2× M4×16 SHCS`** through the saddle forward web bores (`Y = 180.5, 171.5`) into the Z-truss web taps.
     - Drive **`2× M4×8 SHCS`** through the Root Bracket rear web into the Z-truss & CNC Saddle rear `M4` taps (`5.4 mm` combined Al thread!).
   - Mount each trimmed `191 mm` `HIWIN MGN9C` rail atop its Z-truss using **EVERY OTHER HOLE + ROOT (`Y = 10, 50, 90, 130, 170, 190 mm` = `6` bolts/rail)** with **`6×` unified `M3×6 SHCS` + 1 drop Loctite 243**, torqued STRICTLY to **`0.5–0.7 N·m`**! Visually confirm all bolt tips sit cleanly inside the CNC saddle's open `-Y` relief trough with `+0.43 mm` free air clearance (zero bottom-out!).
2. **Bolt Cantilevers onto Outer MGN9H Carriages & Loop GT2 Belts:**
   - Clamp each Root Saddle + Root Bracket Flange A directly into its outer `MGN9H` steel carriage using **`4× M3×12 BHCS`** (two inner screws pass cleanly through the saddle's `Ø5.6 mm` perpendicular access counterbores!).
   - Loop `~410 mm` of `6 mm` Gates `2GT` belt around the `20T` motor pulley and `20T` tensioner idler, capture both toothed ends against the Z-truss root tab using `Q1_BeltClamp_X/Y` + **`2× M3×8 SHCS`** (per axis), and tension via the side-pull `M3×12 BHCS` to `~110 Hz` pluck frequency over a `150 mm` span.
3. **Bench-Assemble the Unified `PPA-CF` Monoblock Toolhead (100% Zero-Trap!):**
   - **Pre-bolt MGN9C Carriages (BEFORE mating decks!):** Fasten `01_crossing_lower_pacf` onto the `Lower_Y` MGN9C carriage using **`4× M3×6 BHCS`** (`1.65 mm` head recessed cleanly in `2.20 mm` CB!). Fasten `01_crossing_upper_pacf` onto the `Upper_X` MGN9C carriage using **`4× M3×6 BHCS`**.
   - **Clock & Bolt CHC XL Hotend onto Thermal Ring (BEFORE installing into toolhead!):** Orient the `Trianglelab CHC XL` heater wires clocked **`-135°`** (pointing straight toward the rear-right `WirePass` slot — guarantees **`5.23 mm`** thermal clearance to the 2510 fan shroud!). Fasten CHC XL to `02_scs_thermal_ring` using **`4× M3×5 Low-Head SHCS` (`DIN 7984`)**.
   - **Install `2510` Cold-End Fan & Shroud:** Bolt `2510` fan (blowing air INWARD onto CHC heatsink fins!) onto `01_fan_shroud_2510` with **`4× M2.5×14 SHCS`**, slide the pre-assembled Hotend+Ring+Shroud onto the 30° monoblock ceiling, and lock with **`2× M3×8 SHCS`** into the `3.0 mm` short ear inserts (`Mono_EarM3_L/R`)! Route CHC heater (`HX3001-2P`), NTC (`XH2`), and `2510` fan (`XH2`) straight up through the `14.0×10.6 mm` `WirePass` slot!
   - **Mate Crossing Decks & Install Breakout PCB:** Drop **`2× DIN 6325 Ø5×6 mm` steel shear dowels** into `Crossing_Lower_Deck`, lower `Crossing_Upper_Deck` onto the dowels, and clamp with **`4× M3×10 SHCS`** (`Bolt_Crossing_0..3`).
   - Bolt the `32×22 mm` **Passive Toolhead Breakout PCB** onto Upper Deck bosses (**`2× M2.5×6 SHCS`**), plug CHC XL, NTC, and `2510` fan directly into the PCB (zero splicing!), and thread `1× PC4-M6` coupler into the Upper Deck `M6×1.0` PTFE boss.

---

### Phase G — CPAP Manifolds + Complete 25-Harness Final Wire Routing, Concealed Gable Entry & SKR Termination

> [!IMPORTANT]
> **CRITICAL ORDERING RULE:**
> 1. Mount both `WS7040` **CPAP Top Manifolds, Blowers, and BLDC Drivers FIRST** (Step G1 below) so `H-DC24-CPAP` and `H-CPAP-PWM` terminate cleanly at real mounted drivers!
> 2. Route `H-Q-UMB` (`1,500 mm` `18G/24G` PTFE umbilical) through the Tower top plug-pass grommet (`Q1_WireGrommet_TH` @ `X = 72, Z = 375.8 mm`) and the Aluminum Tie-Angle drop-in U-slot **BEFORE** bolting down `01_top_crown_mid_arch` in Phase H!

#### Step G1 — Mount Both `WS7040` CPAP Top Manifolds, Blowers & Drivers (North & South)
- Bolt `2× 01_cpap_top_manifold` onto the North & South Tower top beams (`X = ±40, ±12, Y = ±255.5`) using **`8× M3×16 SHCS`** (self-threading `3.15×Ø` into ASA).
- Seat `2× Wonsmart WS7040-24-V200` blowers (outlets pressed into manifold `Ø15 mm` inlets w/ thin silicone wrap) and `2×` BLDC driver PCBs, then clamp down `2× 01_cpap_blower_strap` + `2× 01_cpap_driver_strap` with **`8× M3×10 SHCS`** into the manifold's `M3×5×4` brass inserts.
- Connect `4×` `15 mm ID / 19.5 mm OD` corrugated CPAP hoses (`~550 mm` each) between the 18°-angled manifold barbs and each toolhead's top CPAP barb; route `4×` `4 mm` OD PTFE tubes (`~750 mm` each) from BMG `PC4-M6` → `01_cpap_umbilical_clip` (`Ø5.8 mm` free-sliding eyelet) → Toolhead `PC4-M6`; snap the `4×` orange `01_cpap_umbilical_clip` brackets onto each hose at ~25% height from the toolhead (capturing `H-Q-UMB` in the snug `Ø6.2 mm` open-C cradle!).

#### Step G2 — Exact Per-Quadrant Zero-Collision Wire-Lane Map (Matches 0-Hit 3D CAD 1:1!)
| Harness ID | Qty | Length | Exact Physical Path & Retention Hardware | SKR 3 EZ V1.0 Termination |
|---|---:|---|---|---|
| **`H-DC24-CPAP`** + **`H-CPAP-PWM`** *(Q1 & Q3 ONLY)* | 2+2 | **`1,600` / `1,350 mm`** *(CAD: `1,385/1,449` & `981 mm`)* | **True Dual-Tube Split:** `Ø5.0 mm` 2×16G `H-DC24-CPAP` (tucked `100%` inside `276.30` Al Shelf @ `Y=±273.6, Z=368.45`) + `Ø3.5 mm` 3×24G `H-CPAP-PWM` (`Y=±274.6, Z=381.6`, clamped inside **`1/2"` `3225T15` M5 P-clamps!**) → flush NE Chase Lanes A2/A1 (`(263.47, 257.70)` / `(259.20, 261.00)`, `59.1%` 4-cable fill) → `H-DC24-CPAP` exits `Base_CPAP_InPort` (`12×12 mm` mousehole) to Spine HAT `2P Mini-Fit`; `H-CPAP-PWM` routes via gable (`Z=-73.5`) to `Q1`/`Q3` SKR `SERVOS` (`Z=-46`) | `H-CPAP-PWM` **`XHP-3` loose-in-bag**: DMM-verify center **`+5V` (Pin 2)** & outer `GND`/`PE5` before snap-in → **`SERVOS`** |
| **`H-Q-UMB`** | 4 | **`1,500 mm`** | Toolhead Breakout `6P Micro-Fit` → **`01_cpap_umbilical_clip`** (`Ø6.2 mm` open-C snap beside `Ø19.5 mm` CPAP hose) → **`Q1_WireGrommet_TH`** (`X=72, Z=375.8`) → Al Top Cable Shelf **Tier 2 (`Y=274.4, Z=374.8`, nested in shelf & clamped under `M5 P-clamps` @ `X=128, 220`!)** → flush NE Corner Raceway **Lane C (`(263.38, 263.38)`)** zip-tied at all **6× smooth `R7.2` curved crescent bridges** → **Concealed 45° Gable Tunnel** (`Z=-84.5`) → Lower Bay outer lane (`Y=258.4`) | `RED/ORG` (`18G` ferrules) → **`HB 24V`** · `WHT/GRY` (`XH2`) → **`TH0`** · `YLW/BLK` (`XH2`) → **`FAN0`** |
| **`H-Q-STEP-E`** | 4 | **`1,080 mm`** | BMG `Motor_E` (`PHR-6`) → Al Top Cable Shelf **Tier 3 (`Y=270.6, Z=381.6`, 100% INSIDE shelf & `M5 P-clamps`!)** → flush NE Corner Raceway **Lane B (`(256.60, 264.15)`)** → **Concealed 45° Gable** (`Z=-78.0`) → Eastmost SKR Bay Riser `(194.5, 258.4)` → Topmost Bay Lane (`Z=-1.5`) | `XHP-4` → **`E1M`** (24V BLUE `EZ2209`) |
| **`H-Q-STEP-XY`** + **`H-Q-ENDSTOP`** | 8+8 | **`1,200` / `1,300 mm`** *(bump Y from `1,150`! CAD Y=`1,149.3 mm`)* | `LG_ZipN_MotX` / `LG_ZipE_MotY` / `LG_ZipE_Flex` → over `NEFlexPad` → `LG_ZipN_Flex` → Constant-Length Z-Flex U-Loop → **`Tow_ZFlexAnchor`** (`Z=185`) → Vertical drop `(210, 241.5)` → Floor Lane #6 (`X=166, Z=-101.2`) → East Bay Riser `(192.0, 243.5)` | `XHP-4` → **`XM`, `YM`** (48V RED `EZ5160`); `XHP-3` (**Pin 1 EMPTY!**) → **`X-STOP`, `Y-STOP`** |
| **`H-Q-STEP-ZN`** / **`ZE`** | 4+4 | **`460` / `720 mm`** | `Base_ZipMotZN/ZE` → Floor Lanes #1/#2 (`X=95 / 106, Z=-101.0`) → West Bay Risers `(73, 248.5)` & `(73, 255.0)` | `XHP-4` → **`ZMA`** (`Z_N`) & **`E0M`** (`Z_E`, independent 24V BLUE `EZ2209`!) |
| **`H-QUAD-PWR`** | 4 | **`680 mm`** | Spine HAT `6P Mini-Fit` → `Base_ZipTrunk0` → Floor Lane #3 (`X=120, Z=-103.2`) → straight up `(120, 249.6)` | `ORG/BLK` → **`MOT-PWR 48V`** · Twin `RED/BLK` → **`POWER 24V`** |
| **`H-QUAD-CAN`** | 4 | **`880 mm`** | Spine HAT `4P Micro-Fit` → `Base_ZipTrunk1` → Floor Lane #4 (`X=136, Z=-100.8`) → East Riser `(187.5, 252.5)` | `XHP-6` (`Pins 3,4,5`) → **`CAN`** · `XHP-3` (**Pin 3 ONLY!**) → **`Z-STOP`** |
| **`H-USB-Q1`** *(Q1 ONLY)* | 1 | **`600 mm`** | RPi 4B USB-A → `X=163.5` (East of `ZipTrunk1`) → Floor Lane #5 (`X=150`) → Ramp `(150, 249.0, -94.0)` → Riser `(181, 249.0)` | Right-Angle **USB Type-B** → `Q1` SKR native USB-B port! |
| **`H-Q-FAN4010`** | 4 | **`100 mm`** | Mount `4010` fan inside `01_elec_door_bezel` (**blowing INWARD onto `EZ5160 Pro` heatsinks at `fan_x = 155 mm`!**) w/ **`4× M3×16 SHCS` + `4× M3 DIN 934 Hex Nuts`** | `XH2` → **`FAN1`** (`24V` always-on / temp-controlled); close door w/ **`2× M3×8`** thumbscrews! |

- **Snug All 8 M5 P-Clamps (`1/2"` `3225T15`):** Slide `8× 1/2"` (`12.7 mm` ID, upgraded from `3/8"` to fit the real `~10.84 mm` 4-cable North/South pack!) EPDM-cushioned M5 loop P-clamps over the top-shelf harness bundles at `u = +128 & +220 mm` on all 4 Al Top Tie-Angles and tighten the **`M5×10 BHCS`** cleanly!

---

### Phase H — Magnetic Quick-Detach Roof Hat (`48.1 / 55.9 Hz`), Lift-Off Hinged Front PC Door & Quick-Detach Spools

![Phase H1 — Magnetic Quick-Detach Roof Hat Rim Interface (Press-In Ø10x3 N52 Magnets + Ø6x14 Steel Shear Dowels + Funnel Sockets)](assets/build_guide/10_magnetic_roof_hat_closeup.png)

![Phase H2 — Lift-Off Hinged Front Clear PC Door (SW Barrel Hinges + SE Magnetic Catches & Pull Handles)](assets/build_guide/11_front_door_hinge_and_latch.png)

![Phase H3 — Molded 0%-Overhang V-Shear Locator Lug & Receiver Pocket (3/4 View & Z=0 Hatched Section)](assets/build_guide/14_front_door_vshear_latch_closeup.png)

#### Step-by-Step Roof Hat, Door & Spool Assembly
1. **Assemble the Monocoque ASA Magnetic Quick-Detach Roof Hat (Bench Assembly — ONE Lift-Off Unit!):**
   - On a flat workbench, drop `1× 01_crown_center_hub` onto all `4× 01_top_crown_arch` and `4× 01_top_crown_mid_arch` spoke tips (magnets and `Ø6×14` steel shear dowels already pressed in Step 0!) and tighten all **`16× M4×14 SHCS` + `16× M4 DIN 125 Flat Washers`** evenly in a star pattern.
   - **Snap onto the Machine (`2-Second Tool-Free Drop-In!`):** Lower the entire **`1.18 kg` ASA / `1.26 kg` assembled** monocoque Roof Hat straight down (`-Z`) onto the `Z = 385` Tower rim. All `8×` `Ø6×14` hardened steel dowels self-center cleanly into the `45°` `Ø6.24` funnel sockets while all `8×` `Ø10×3` N52 magnet pairs snap shut with **`137–185 N`** (`11–15G`) hold-down (`41–74 N` static friction holds micro-sway, dowels act as positive alignment & overload shear stops; `0` wires or hoses pass through the Roof Hat!).
2. **Bolt `3×` Stationary `4.5 mm` Clear PC Shear Panels (North, West, East) & Install Lift-Off Hinged Front PC Door (South):**
   - Bolt the **North** (`+Y`), **West** (`-X`), and **East** (`+X`) `4.5 mm` Clear PC panels straight onto the ASA Towers using **`44× M3×16 BHCS`** (self-threading directly into ASA, `0.5–0.7 N·m`!), leaving ONLY the 4 front-most holes on West & East (`Y = -238, Z = 146 & 274`) open for the door brackets.
   - Clamp `2× 01_front_door_hinge_frame` (outboard SW corner `(-272.5, -280.5)`, `Ø4×24` steel pins pressed `9.0 mm` pointing UP!) and `2× 01_front_door_latch_frame` (SE corner) over the West & East PC panels at `Y = -238, Z = 146 & 274` using **`4× M3×20 BHCS`** (`0.15 mm` edge-hugging lips eliminate twist!).
   - Bolt `2× 01_front_door_hinge_door` (left edge `X = -238`) and `2× 01_front_door_handle` (right edge `X = +238`) onto the 4th identical `4.5 mm` Clear PC panel at `Z = 144.5 & 272.5` (panel sits `-1.50 mm` lower!) using **`4× M3×12 BHCS` + `4× M3 DIN 934 Hex Nuts` + 1 drop Loctite 243** (`5.40 mm` flanges guarantee **`+2.15 mm` nominal** shank / **`+1.65 mm`** nut clearance to Tower!).
   - **Mount, V-Shear Lock & Silicone Bumper Dots:** Hold the Front PC Door open **`>= 25°`**, drop its two hinge leaves straight down onto the `Ø4` steel hinge pins (`14.6 mm` engagement), and swing shut — the **molded `0%`-overhang V-shear locator lugs** engage cleanly inside the handle receiver pockets (`+1.20 mm` closed tip relief so ASA variance can never prop magnets open; `±0.05 mm` closed X-play acts as a positive **anti-walk / overload shear stop** alongside N52 magnet friction!) while the dual N52 catches snap shut, cutting tall multi-head crosstalk **`-51.6%` (Q3 single) / `-42.2%–42.6%` (bystander) / `-37.6%` (Q4 direct)** (**`+2.30 mm`** closed gap below `02_scs_frame_tie_plate` and **`0` hits across `0°..218°` w/ West spools docked [first hit `220°`] or `0°..260°` Race Mode!**). Stick **`2×` clear silicone bumper dots** (`Ø6–8×2 mm`) at the Front PC Door's center `X = 0` top & bottom contact edge to damp zero-coupling `15.2 Hz` local PC door buzz. To lift the door off completely, swing open **`>= 25°`** (untruncated 3D STL sweep clears South Tie-Angle, South Dual CPAP, SE Deck & South UMB Shelf at `17°` — `+8°` margin!) and lift `+16 mm` straight up.
3. **Full-Bed Print Removal & Maintenance Workflow:**
   - **Small prints (`< 175 mm`) or quick nozzle checks:** Swing open the Front PC Door (`0°..218°` w/ West spools docked, or `0°..260°` flat along the West side in Race Mode with spools lifted off!).
   - **Full-bed prints (`175–256 mm`), `257×257` PEI sheet removal, or 360° toolhead servicing:** Run Klipper `PRINT_REMOVAL_PARK` (`X = +128, Y = +128, Z = +200 mm` → spreads opposing cantilevers to **`344.4 × 344.4 mm`** beam-clear and **`250.2 × 250.2 mm`** dead-vertical clear inside the 4 parked tilted nozzles/socks!), lift the Magnetic Roof Hat straight off in 2 seconds, and lift medium/large prints (`<= 250 mm`) straight up or flex/tilt the `257×257` Bambu PEI spring-steel plate `~3–5°` cleanly out the top past the 4 parked nozzles!
4. **Install Low-CG Quick-Detach Side Spools (Dual-Mode Prototyping / Race):**
   - Bolt `4× 01_spool_dock_rail` sockets to the East (`Q1, Q4`) and West (`Q2, Q3`) Frame Base walls (`Z = 30, 50 mm`) using **`16× M4×10 SHCS`** (`3.9 mm` brass insert engagement, `+2.15 mm` blind flash clearance!).
   - Assemble `4× 01_spool_arm_qd` roller arms with `8× 608-2Z` bearings, `4× M8×90 Hex Bolts + Nyloc Nuts`, and `4× PC4-M6` couplers (`+1.05 mm` clear of PC panels across the entire `+36.8 mm` vertical lift-out!). Drop into the wall docks for compact prototyping (`716×535 mm`), or lift tool-free into `01_spool_bench_stand` (`-4.8 kg` off frame!) for Speed-Benchy runs!

---

## 5. Phase I — Pre-Power Smoke Test & Commissioning Checklist

> [!CAUTION]
> **DO NOT PLUG IN AC MAINS UNTIL EVERY UNPOWERED DMM CHECK PASSES 100%!**

### Step I1 — Unpowered DMM Continuity & Resistance Verification (Mains Unplugged!)
- [ ] **Protective Earth (PE) Bonding (`< 0.2 Ω`):** Verify `< 0.2 Ω` from IEC C14 Earth pin to: (1) `MIC-6` cast Al bed plate, (2) both Mean Well PSU metal chassis, (3) `3 mm` Al Electronics Drop-Down Tray, and (4) `02_scs_bed_spider`.
- [ ] **AC Live/Neutral Isolation (`> 1 MΩ`):** Verify open circuit (`> 1 MΩ`) between IEC C14 Live/Neutral and PE Earth, and between AC Live and DC `0V`.
- [ ] **CAN Bus Impedance (`60 Ω ± 2 Ω`):** Measure across `CAN-H` (`PB9`) and `CAN-L` (`PB8`) at the Spine HAT. Confirm **`~60 Ω`** (proves ONLY `Q4 + Spine HAT` carry `120 Ω` terminators; `Q1–Q3` removed!).
- [ ] **Zero `+5V` Endstop Short & Zero `48V↔24V` Cross-Short:** Measure resistance between `+5V` & `GND` on all 4 SKR 3 EZ boards (must NOT be `< 10 Ω`!), and confirm `MOT-PWR 48V` is isolated from `POWER 24V`.
- [ ] **Mechanical Hand-Sweep (Power OFF!):** Push every cantilever full X/Y stroke (`-10..+128 mm`), spin Z leadscrews by hand, and confirm `0` binding, `0` belt rub, and smooth Z-Flex U-loop movement.

### Step I2 — Isolated PSU Bring-Up & Interlock Checks
- [ ] **Unplug BOTH XT60 DC Trunks from Spine HAT** and confirm Mean Well `115V` switches match mains.
- [ ] Flip IEC C14 power ON and verify with DMM: **`LRS-350-48` = `48.0 V ± 0.2 V`** and **`LRS-600-24` = `24.0 V ± 0.1 V`**. Power OFF, wait 15s for capacitor bleed, then plug `48V` & `24V` XT60s into Spine HAT (`ORG → 48V`, `RED → 24V`!).
- [ ] Power ON with E-Stop released: verify RPi 4B boots, all 4 SKR 3 EZ MCUs report online over `1 Mbps` CAN (`~/klippy-env/bin/python ~/klipper/scripts/canbus_query.py can0`), and all `4×` `4010` door fans blow inward over the `EZ5160 Pro` heatsinks.
- [ ] **E-Stop Hardware Cut Test:** Command low bed heat (`40°C` briefly) and press physical **E-Stop**: verify Omron `G3NB` SSR LED extinguishes instantaneously (`NC1` hard cut!) AND Klipper enters `SHUTDOWN` (`NC2` Spine HAT signal!).
- [ ] **WS7040 `0–5V` Level-Shifter Check:** Ramp `M106 S255` (`100%` PWM on `PE5`) and measure **`5.0 V ± 0.15 V`** at `WS7040` driver `VSP` input (confirming full `2.80 kPa` / `5.64 CFM` airflow!).

### Step I3 — First Motion, Thermal Soak Re-Torque & Calibration
- [ ] **Endstop Logic (`QUERY_ENDSTOPS`):** Verify all `8× Omron D2F-L` report `open` unpressed and `TRIGGERED` when clicked (and verify unplugging one immediately reads `TRIGGERED` = NC fail-safe!).
- [ ] **Single-Quadrant Homing & `Z_TILT_ADJUST`:** Home `Q1`, `Q2`, `Q3`, `Q4` **one at a time** (X/Y outward toward `±128 mm` corners first, then sequential load-cell Z-tap with single-tap mutex!). Verify `<= 0.03 mm` Z-step repeatability.
- [ ] **Mandatory Post-55°C Chamber Thermal Soak Rail Re-Torque (`V75-MAJ-07`):** Heat the stationary bed to `100°C` (chamber `~50–55°C`) for **45 minutes**, let cool to room temperature, and **verify `0.5–0.7 N·m` snugness on all direct-tapped `MGN12` (`84× M3×14`) and `MGN9H` (`48× M3×12`) rail screws** to lock out any initial post-cure settling from steel-vs-CF differential CTE!
- [ ] **4-Nozzle XY Calibration & Input Shaper:** Place the magnetic upward Axiscope camera puck near `(0, 0)` to align all 4 tilted CHC XL orifices to `<= 0.05 mm`, then bolt the removable USB ADXL345/KUSBA onto each Upper Crossing Deck (`ADXL_M3Bores`) to run `SHAPER_CALIBRATE` (target `ZV / EI >= 38–51 Hz` All-ASA Magnetic Roof Hat bench / `48–56 Hz` solid-ASA FEA / `95 Hz` CNC cantilevers!).
