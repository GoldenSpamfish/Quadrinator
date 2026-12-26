# Quadrinator-Q1 Solo — Stepped 4-Stage Build & Zero-Teardown Upgrade Guide

> **Revision:** `v0.7.6 R3-Final · Q1-Solo Stepped Kit` | **B-Rep Interference:** `0 / 0` hits (`608` Stage-1 pairs · `671` Stage-2/3 pairs)  
> **Companion Files:**  
> - **Interactive Drone-Style Wiring Workbench:** [quadrinator_q1_solo_wiring_allcad.html](file:///c:/Engineering/Quadrinator/docs/quadrinator_q1_solo_wiring_allcad.html)  
> - **Stepped 4-Stage BOM & JLC One-Stop Manifest:** [HARDWARE_BOM_Q1_SOLO.md](file:///c:/Engineering/Quadrinator/docs/HARDWARE_BOM_Q1_SOLO.md) · [hardware_bom_q1_solo.csv](file:///c:/Engineering/Quadrinator/docs/hardware_bom_q1_solo.csv)  
> - **CAD Assemblies:** [asm_quadrinator_q1_stage1.sc](file:///c:/Engineering/Quadrinator/cad/asm_quadrinator_q1_stage1.sc) (Stage 1) · [asm_quadrinator_q1_solo.sc](file:///c:/Engineering/Quadrinator/cad/asm_quadrinator_q1_solo.sc) (Stages 2–3)

![Stage 1 Standalone Q1 Corner vs Stages 2-3 Closed 4Q Upgrade](assets/build_guide/15_q1_stage1_and_stage3_upgrade.png)

---

## Why This Stepped 4-Stage Build Exists

Instead of spending `\$4,884` and printing all 4 corners blind, **Quadrinator-Q1 Solo** lets you validate every mechanical, thermal, probing, and kinematic decision incrementally with **zero throwaway electronics or motion hardware**:

| Build Stage | What You Assemble | Stage Spend | Validation Gate Before Spending More |
| :--- | :--- | :---: | :--- |
| **Stage 1: Q1 Solo Corner Rig** | `1×` Q1 Base + `1×` Q1 Tower + full stationary bed (`3×` ASA tripod legs) + central elec tray (`3×` pucks) + Desktop E-Stop/USB console + final Spine HAT & Toolhead PCBs + North CPAP w/ Q2 cap + Q1 motion/hotend | **\$1,974.31** | Prove smooth XY/Z motion, `50+ mm³/s` CHC XL flow, North CPAP cooling, load-cell Z-probe repeatability, and clean `138×138 mm` test prints! |
| **Stage 2: Closed 4Q Frame** | Print Q2–Q4 Bases & Towers (`6×` ASA spools) + bolt `4×` `2.0 mm` Al Top Tie-Angles; transfer `3×` rubber feet & wired Front IO plate onto Q2–Q4 (**zero Q1 teardown!**) | **\$231.00** | Confirm square closed `539.6 × 532.0 mm` perimeter frame & rigid top tie-angle tie-in. |
| **Stage 3: Enclosed Shaper Rig** | Print `9-pc` Magnetic Roof Hat + `8×` V-Shear Door brackets + install `4×` `4.5 mm` Clear PC panels + `20×` N52 magnets | **\$195.48** | Run true enclosed ADXL345 Input Shaper (`38–51 Hz` ASA / `48–56 Hz` PAHT-CF) & single-head Speed-Benchy benchmarks! |
| **Stage 4: Full 4-Quadrant** | Drop in Q2–Q4 SKR/HIWIN/Value-Z/SLS/CNC kits + South CPAP; pull Q2 CPAP cap off; remove Q1–Q3 `120 Ω` CAN resistors; plug straight into waiting Spine HAT ports! | **\$2,270.00** | Synchronized 4-head production printing (**\$4,670.79** total — `\$213.25` less than the baseline 4Q BOM!). |

---

## Phase 0 — Print First & Receiving Inspection (BEFORE Opening Any Rail Bag!)

> [!CAUTION]
> ### PRINT YOUR LINEAR RAIL CARRIAGE INSTALLATION GUIDES FIRST (`Plate 0`)!
> **DO NOT open your Genuine HIWIN `MGN9H`/`MGN9C` or Value `MGN12H` rail bags until these 4 bright orange keeper sticks are sitting on your desk!**
> 1. Print **`2× manufacturing/stl/01_rail_guide_mgn9.stl`** (`2.5 g` ea, `0%` overhang) and **`2× manufacturing/stl/01_rail_guide_mgn12.stl`** (`4.2 g` ea, `0%` overhang) in Signal Orange ASA (`0.16 mm` layers, `4` walls).
> 2. **How to transfer a carriage without dropping a single ball bearing:**
>    - Butt the **flat square end** of the orange guide dead-flush against the square cut end of the metal rail (aligning the stepped ball-track grooves visually).
>    - Slide the carriage smoothly straight across the seam onto the printed guide until it hits the finger-grip stop tab.
>    - Wrap a rubber band or strip of painter's tape over the open nose of the guide while the carriage is parked!
> 3. **NEVER attempt to push a bare carriage directly onto a metal rail end** — linear rail ball retainers do NOT catch loose balls at high angle and you will spill 40+ microscopic steel balls across the floor.

![North CPAP Q2 Cap and Stage-1 ASA Helper & Rail Guide Kit](assets/build_guide/16_q1_solo_helper_kit_and_guides.png)

### 0.1 Print the Rest of Stage-1 In-House ASA (`2.66 kg` net -> `4× 1 kg` Spools)
Print all `16` STL files listed in [HARDWARE_BOM_Q1_SOLO.md §3](file:///c:/Engineering/Quadrinator/docs/HARDWARE_BOM_Q1_SOLO.md) on your Bambu H2D (`0.20 mm` layers, `4` walls, `25%` gyroid infill, `105°C` bed, closed chamber):
- **Stage-1 Helpers (`Plate 1`, ~`210 g`):** `1× 01_cpap_q2_port_cap.stl` (Orange), `3× 01_q1_stage1_bed_foot.stl` (Black), `3× 01_q1_stage1_tray_foot.stl` (Black), `1× 01_q1_stage1_io_stand.stl` (Black).
- **Permanent Q1 Structure (`Plates 2–4`, ~`2.45 kg`):** `1× 01_frame_base_q1.stl`, `1× 01_frame_tower_q1.stl`, `1× 01_lgantry_box_q1.stl` (ASA — zero tapping required! Optional `+\$75` PAHT-CF spool if desired), `1× 01_cpap_top_manifold.stl` (Orange), `1× 01_elec_door_bezel.stl` (Orange), `1× 01_bed_cam_mount.stl`, `1× 01_spool_dock_rail.stl`, `1× 01_skirt_plate_iec_ac.stl` (Orange), `1× 01_skirt_plate_front_io.stl` (Orange), `1× 01_cpap_umbilical_clip.stl` (Orange), `2× 01_belt_clamp_gt2.stl` (Orange).

### 0.2 Incoming JLC One-Stop & Split-Grade Linear Rail Prep
1. **JLCCNC Metric `5052 Al` & `6061-T6` CNC Check:** Confirm `2×` `2.0 mm` Z-Truss beams (`6× M3 + 4× M4` tapped cleanly), `2×` `2.0 mm` Root Brackets, `1×` `2.0 mm` Thermal Ring, `2×` `2.0 mm` Motor Shims, `1×` `2.5 mm` Corner Flex Tab, `1×` `5.0 mm` Bed Spider, `3.0 mm` Elec Tray + `2.5 mm` Bridge Plate, and `2×` `6061-T6` CNC Root Saddles.
2. **JLC3DP SLS `PA12-GF` Prep (`11` parts):** Blow residual nylon powder out of the CPAP duct inside `01_crossing_lower_pacf` with compressed air. Chase the `M6×1.0` Bowden coupler port on `01_crossing_upper_pacf` and `01_spool_arm_qd` cleanly with a tap or sacrificial brass PC4-M6 fitting.
3. **Linear Rail Prep (USE YOUR ORANGE GUIDES!):**
   - **Trim `2×` Genuine HIWIN `MGN9C-200` -> `191.0 mm` (`-9.0 mm`):** Slide each carriage safely onto `01_rail_guide_mgn9.stl` and set it aside away from metal dust! Cut `9.0 mm` off **one end** (`e_start = 6.0 mm` to first hole on the cut end; verify `191.0 ± 0.3 mm` overall length), deburr the cut face with a fine diamond file, flush the rail in IPA, light-oil, and transfer the carriage smoothly back off the orange guide!
   - **Flush & Grease `3×` Value `MGN12H-300` Z-Rails:** Slide each carriage onto `01_rail_guide_mgn12.stl`, flush sticky shipping oil from the bare rails with IPA, pack NLGI EP2 synthetic grease into the carriage ball return channels using a blunt syringe, and transfer smoothly back onto the rails.
4. **Stage-1 Heat-Set Insert Installation (`37` Total Inserts — Iron @ `245°C` ASA / `265°C` SLS PA12-GF):**
   - **CRITICAL SHORT `M3 × 5 × 3 mm` (`2×`):** Press ONLY the `3.0 mm`-short inserts into the two front thermal-ring mounting ears on SLS `01_crossing_lower_pacf`! (Standard `4.0 mm` inserts risk piercing the CPAP duct wall.)
   - **Standard `M3 × 5 × 4 mm` (`18×`):** `2×` Q1 Base Elec Door ears, `4×` Q1 L-Gantry Corner Flex Tab pad, `2×` SLS Belt Tensioners, `4×` GT2 Belt Clamps, `2×` North CPAP Manifold straps, `4×` SLS `01_crossing_lower_pacf` vertical clamp bores.
   - **`M4 × 6 × 6 mm` (`5×`):** `1×` Q1 Base ElecTray tab ear, `4×` Q1 Base East Spool Dock sockets.
   - **`M5 × 7 × 8 mm` (`12×`):** `1×` Q1 Base Bed Spider pedestal, `3×` Q1 Base vertical Tower tie pockets, AND **`8×` pre-installed into Q1 Tower's top beam** so Stage 2's Al Top Tie-Angles bolt right on with zero teardown!

---

## Stage 1 Build — Standalone 1-Corner `Quadrinator-Q1 Solo` Rig

### Phase A — Central Electronics Drop-Down Deck (Build Once!)

![Central Electronics Deck and Under-Bed Layout](assets/build_guide/02_central_deck_wiring.png)

1. **Mean Well PSUs (`STRICT M4×6 MAX!`):** Flip both red voltage selector switches on **LRS-600-24** and **LRS-350-48** to **`115V`** (for North America). Bolt both PSUs from underneath the `3.0 mm` Al Central Elec Tray using **`8× M4×6 SHCS`** (never longer than `6 mm` — `> 3.0 mm` penetration damages internal PSU windings!).
2. **Opposite-End Omron `G3NB-210B-1` SSR:** Apply a razor-thin film of heatsink compound to the aluminum baseplate of the genuine Omron SSR and bolt it directly to the `3.0 mm` Al tray using **`2× M4×12 SHCS + 2× M4 DIN 934 hex nuts`**, oriented with **AC load terminals (`1/2`) facing NORTH** and **DC control terminals (`3/4`) facing SOUTH** (`+45.46 mm` physical creepage separation!).
3. **Stage-1 Leveling Pucks:** Bolt **`3× 01_q1_stage1_tray_foot.stl`** underneath the three empty corner mounting tabs (Q2, Q3, Q4 corners) of the `3.0 mm` Al tray using **`3× M4×10 SHCS + 3× M4 DIN 934 hex nuts`**. This holds the tray rock-solid at its exact final `Z = -114 mm` height (`+7 mm` above bench).
4. **WAGO 221-415 Blocks & M5 PE Star Bar:** Mount the Line WAGO, Neutral WAGO, and 5-stud M5 Protective Earth bar (`S5` bonded directly to the `3.0 mm` Al tray with a toothed star washer).
5. **Raised Spine Bridge + RPi 4B + Final Central Spine HAT:** Bolt the `4× 42 mm` brass bridge standoffs to the tray, mount the `2.5 mm` Al Bridge Plate (`+3.5 mm` clear above the `41 mm` LRS-600-24!), mount **Raspberry Pi 4B** (`4× M2.5×6 SHCS`), install `4× 20 mm` M2.5 brass standoffs, and press the **Final JLCPCB Central Spine RPi HAT** straight down onto the RPi 4B's 40-pin GPIO header (`4× M2.5×6 SHCS` — **ZERO USB-C brick or jumper wires!**).
6. **Stage-1 Fuse Loading (`CRITICAL`):** Install **ONLY `4` ATO fuses** on the Spine HAT:
   - **`F1-48V`** (`7.5A` Brown) — Q1 48V motion
   - **`F1-24V`** (`15A` Blue) — Q1 24V logic + CHC XL hotend
   - **`F5`** (`10A` Red) — North CPAP blower
   - **`F6`** (`3A` Violet) — Onboard `5.1V 5A` RPi buck
   - **LEAVE `F2`, `F3`, and `F4` (both 48V & 24V) COMPLETELY EMPTY UNTIL STAGE 4!**

---

### Phase B — Q1 Frame Base, Desktop E-Stop Console & Full Stationary Bed Tripod

![Skirt Plates, Front IO Console, and Socket-Down IEC C14](assets/build_guide/12_skirt_front_io_and_iec_ac.png)

1. **Rubber Feet (`4×` Bought Once, `100%` Reused in Stage 2!):** Bolt **`1× 9540K51`** rubber leveling foot into `Q1_Frame_Base`'s bottom corner pocket (`M4×12 SHCS + M4 nut`), and bolt the other **`3× 9540K51`** rubber feet into the bottom pockets of the **`3× 01_q1_stage1_bed_foot.stl`** tripod legs (`3× M4×12 SHCS + 3× M4 nuts`).
2. **Mate Q1 Base to Central Elec Tray:** Slide Q1's corner tab of the Central Elec Tray underneath `Q1_Frame_Base` and secure with **`1× M4×10 SHCS`** into the brass M4 insert.
3. **Socket-DOWN IEC C14 Skirt Plate:** Snap the fused 10A switched IEC C14 inlet into **`01_skirt_plate_iec_ac.stl`** with the **C14 plug cavity at the BOTTOM (Socket DOWN)** and rocker switch on top (`2× M3×10 + 2× M3 nuts`), and bolt the plate into Q1's Rear-East skirt recess (`4× M3×10 SHCS`, self-threading into ASA). Use a downward/rear-exiting `90°` C13 power cord for clean clearance under Q1's East Spool!
4. **Stage-1 Desktop E-Stop & Calib USB Console (Zero-Rewire Transfer in Stage 2!):**
   - Mount the `22 mm` latching 2×NC mushroom E-Stop and the `0.75 m` (`29 mm` pitch) USB 3.0 bulkhead cable (`2× M3×10 + 2× M3 nuts`) into **`01_skirt_plate_front_io.stl`**.
   - Bolt that wired plate onto the printed **`01_q1_stage1_io_stand.stl`** desktop console using **`4× M3×10 SHCS`** and set it cleanly in front of the Central Elec Tray. *(In Stage 2 you simply remove those 4 M3 screws and bolt the exact same wired plate onto `Q4_Frame_Base`!)*
5. **Stationary Bed Spider & `3×` Stage-1 Tripod Legs:**
   - Drop **`3× M5 DIN 934 hex nuts`** into the side-entry nut traps near the top of the `3× 01_q1_stage1_bed_foot.stl` legs.
   - Set the **`5.0 mm` Al Bed Spider** atop `Q1_Frame_Base`'s pedestal (`1× M5×14 SHCS + M5 washer`) and secure the other three spider arms to the three tripod legs using **`3× M5×20 SHCS + 3× M5 washers`**. Confirm the spider sits dead-level and zero-wobble on the bench!
6. **MIC-6 Bed + `3× 55 mm TAL220B` Load Cells + Keenovo 500W + Low-Chamber Cam:**
   ![Stationary Bed Stack and Low-Chamber Camera](assets/build_guide/08_bed_stack_cam.png)
   - Bolt the `3× 55 mm TAL220B` load cells (arrow pointing DOWN at the free end!) to the Bed Spider through the **`3× 5 mm` SS base spacers** (`3× M5×16 SHCS`). Route `LC3_SE`'s stock cable straight down through the Bed Spider's central `Ø92 mm` bore (`>= 62.8 mm` clear of 110V AC!).
   - Stick the **Keenovo 500W 110V** silicone heater onto the underside of the blind-tapped **MIC-6** plate (aligning the `3× Ø14 mm` cutouts, **100K NTC exiting North-East**, and **CRIMP — NEVER SOLDER — the 125°C thermal cutoff** in series with Neutral!). Bolt a toothed M4 PE earth ring lug to the MIC-6 perimeter earth tap.
   - Bolt the MIC-6 plate onto the load cells through the **`3× 18 mm` SS thermal standoffs** using **`3× M5×35 BHCS`**. Apply the magnetic sheet & drop the **Bambu `257×257 mm` Gold Textured PEI** plate on top.
   - Bolt the **Arducam B0202** PCB (`4× M2×6 SHCS`) onto `01_bed_cam_mount.stl` and mount the wedge onto Q1 Base's East inner wall at `Z = 28 mm` (`2× M3×16 SHCS` self-threading into ASA).
7. **Q1 Electronics Bay (`SKR 3 EZ V1.0`):**
   ![Q1 Base SKR 3 EZ Bay](assets/build_guide/03_base_skr_wiring.png)
   - **SET VOLTAGE JUMPERS BEFORE MOUNTING THE BOARD:** Set **`X` & `Y`** motor-power jumpers to **RED (`MOT-PWR 48V`)**; set **`Z`, `E0`, & `E1`** to **BLUE (`MAIN 24V`)**; remove/confirm **`USB-PWR` jumper is OFF**!
   - **STAGE 1–3 CAN RESISTOR CHECK:** **KEEP Q1 SKR 3 EZ's onboard `120 Ω` CAN termination resistor INSTALLED** during Stages 1–3 (do NOT desolder it yet!).
   - Insert `2× BTT EZ5160 Pro` (`XM`, `YM`) and `3× BTT EZ2209` (`ZMA`, `E0M`, `E1M`), mount the board outward-facing inside `Q1_Frame_Base` (`4× M3×12 SHCS` self-threading into ASA), and mount the `4010` fan inside `01_elec_door_bezel.stl` blowing **INWARD** over the two EZ5160 heatsinks (`4× M3×16 + 4× M3 nuts`).

---

### Phase C — Q1 Tower, Triple Value `MGN12H-300` Z-Rails & Dual-Z Drive

![Q1 Tower Triple Z-Rails and Cable Raceway](assets/build_guide/04_tower_rails_raceway.png)

1. **Bolt Q1 Tower to Q1 Base:** Seat `01_frame_tower_q1` squarely onto `01_frame_base_q1` and torque **`3× M5×25 SHCS + 3× M5 washers`** into the brass M5 inserts (`+1.05 mm` blind clearance).
2. **Mount `3×` Value `MGN12H-300` Z-Rails (`ZERO` Tapping!):** Align each rail at `Z = 75..375 mm` against the tower datum ledges and bolt **every other hole** (`7× M3×14 SHCS` per rail = `21` total) self-threading directly into the ductile ASA tower (`~0.8–1.0 N·m` snug — do not strip!). Keep the carriages captured mid-rail with painter's tape while bolting!
3. **Dual-Z Motors & Leadscrews:**
   - Trim both `400 mm` `T8×8` leadscrews by `10 mm` -> **`390.0 mm`**.
   - Bolt `2× 17HS4401` Z-motors into Q1 Base's North and East bottom pockets (`8× M3×10 SHCS`), install `2× D19L25` jaw couplers (upper grub screw aligns directly with Q1 Base's front hex access window!), and bolt the `2×` SLS `01_z_thrust_cap` caps + `608-2Z` + `F8-16M` thrust bearings atop Q1 Tower (`4× M3×16 SHCS` self-tap ASA). Wait to lock the `2× 6436K11` shaft collars until the L-Gantry is threaded onto the screws in Phase D!

---

### Phase D — Q1 ASA L-Gantry, Genuine HIWIN `MGN9H-200` & XY Belt Drive

![Q1 L-Gantry and Z-Flex Loop](assets/build_guide/05_lgantry_zflex_wiring.png)

1. **Mount `2×` Genuine HIWIN `MGN9H-200` Outer Rails:** Bolt both rails to the inner X and Y walls of `01_lgantry_box_q1` **every other hole** (`6× M3×12 SHCS` per rail = `12` total, self-threading cleanly into ASA — or hand-tap `M3×0.5` first if you chose the optional PAHT-CF gantry!).
2. **XY 48V Steppers, Tensioners & Omron D2F-L Endstops:**
   - Mount `2× 17HS16-2004S1` 48V steppers onto the L-Gantry outer pockets with `2×` `2.0 mm` Al Motor Shims (`8× M3×12 SHCS` -> `3.47 mm` engagement, zero bottom-out!) and fit the `2× GT2 20T` drive pulleys.
   - Assemble the `2×` SLS `01_belt_tensioner_q1` clevises with `2× GT2 20T` toothed idlers (`2× M5×20 SHCS + 2× M5 nuts` in hex traps) and tensioning bolts (`2× M3×12 BHCS`).
   - Mount the `2×` genuine **Omron D2F-L** microswitches (`4× M2×10 SHCS`) at the X and Y home stops.
   - Mount `2×` barrel-UP T8×8 POM nuts (`8× M3×10 SHCS`).
3. **Drop L-Gantry Onto Q1 Z-Rails & Thread Leadscrews:** **First** bolt the **`2.5 mm` Al Corner Flex Tab** to the open corner carriage (`4× M3×6 SHCS`): the gantry covers these screws once it is in. Lower the L-Gantry about `5 mm` toward the machine center, then push it outward so the tab's screw heads drop into the gantry's pocket. Bolt it to the North/East carriages (`8× M3×10 SHCS`), then drive the `4× M3×10 SHCS` that join the tab and gantry **from outside, through the four `Ø7.6 mm` driver holes in the tower's NE corner**, before any wire goes in the raceway. Thread the `2× 390 mm` `T8×8` leadscrews down through the top thrust caps and POM nuts into the `D19L25` couplers, seat the `2× 6436K11` shaft collars firmly down onto the `F8-16M` thrust bearings with slight downward preload, and lock the collar & coupler grub screws!

---

### Phase E — Q1 Cantilever Beams, CNC `6061-T6` Root Saddles & SLS `PA12-GF` Toolhead

![Cantilever Z-Truss Beams, CNC Root Saddles and SLS Toolhead](assets/build_guide/06_cantilever_toolhead_umb.png)

1. **Assemble the `2×` Cantilever Arms (X & Y):**
   - Sandwich each `2.0 mm` Al `02_scs_ztruss_beam` + `2.0 mm` `02_scs_root_bracket` + `6061-T6` CNC Root Saddle (`01_ztruss_root_plug`) using **`2× M4×8 SHCS`** (rear taps) and **`2× M4×16 SHCS`** (forward web thru-bolts).
   - Bolt each trimmed **`191.0 mm` Genuine HIWIN `MGN9C`** rail onto its Z-Truss beam **every other hole** (`6× M3×6 SHCS` per beam = `12` total). **TORQUE STRICTLY TO `0.5–0.7 N·m` WITH BLUE LOCTITE 243** (never over-torque into `2.0 mm` 5052 Al!).
   - Bolt both completed arms onto the outer `MGN9H` carriages using **`8× M3×12 BHCS`** (4 per CNC Root Saddle).
2. **GT2 Timing Belts:** Cut `2× ~410 mm` lengths from your `5 m` Gates 2GT roll, loop around the drive pulleys and toothed idlers, lock ends under the `2×` ASA `01_belt_clamp_gt2` tooth clamps (`4× M3×8 SHCS`), and tension evenly (`~110 Hz` pluck across the free span).
3. **SLS `PA12-GF` Monoblock Toolhead & CHC XL:**
   - Bolt SLS `01_crossing_lower_pacf` to the lower `MGN9C` carriage (`4× M3×6 BHCS`) and SLS `01_crossing_upper_pacf` to the upper `MGN9C` carriage (`4× M3×6 BHCS`).
   - Drop the **`2× Ø5.0 × 6.0 mm` hardened shear dowels** into the Lower Deck pockets, slide the two decks together over the crossing, and clamp tightly with **`4× M3×10 SHCS`**.
   - Bolt the `2.0 mm` Al `02_scs_thermal_ring` onto the Lower Deck front ears using **`2× M3×8 SHCS`** into the **short `3.0 mm` brass inserts**.
   - Clock the **Trianglelab CHC XL** heater block **`-135°`** (pointing away from the 2510 fan shroud -> `5.23 mm` thermal air gap!), fit the `21 mm` Cu Volcano `0.4 mm` nozzle, and bolt the Goliath flange to the Thermal Ring using **`4× M3×5` low-profile DIN 7984 SHCS**.
   - Bolt the SLS `01_fan_shroud_2510` + `2510` fan (`4× M2.5×14 SHCS`), mount the **`~3 g` JLCPCB Passive Toolhead Breakout PCB** (`2× M2.5×6 SHCS`), and plug the CHC XL heater, PT1000/NTC, and `2510` fan straight into the board!

---

### Phase F — North CPAP (Q2 Capped!), BMG Extruder, Spool E1 & Drone-Style Wiring

![Q1-Solo Drone-Style All-CAD Wiring Overview](assets/build_guide/17_q1_solo_wiring_overview.png)

1. **Top-Beam BMG Extruder & North CPAP Manifold (Zero Extra Stage-1 Brackets!):**
   - Bolt SLS `01_bowden_extruder_mount` onto Q1 Tower's North top beam (`4× M3×16 SHCS` self-tap ASA), mount the BMG + `17HS4401` Motor_E (`4× M3×35 SHCS`), and thread a `PC4-M6` coupler into the outlet.
   - Bolt `01_cpap_top_manifold` directly atop Q1 Tower's North beam (`4× M3×16 SHCS` self-tap ASA — the `210 g` WS7040 blower sits centered at `X = +24.3 mm` straight over Q1's beam, so it is rock-solid with zero Stage-1 cantilever support!).
   - Strap the **North WS7040** blower and its BLDC driver onto the manifold using the `2×` SLS `PA12-GF` straps (`2× M3×10 SHCS`).
   - **SEAL THE UNUSED Q2 BARB:** Push **`01_cpap_q2_port_cap.stl`** firmly onto the unused Q2 outlet barb of the North CPAP manifold! Cut `1× 550 mm` length of `Ø15 mm` corrugated CPAP hose, connect Barb 1 -> Q1 Toolhead inlet, and snap `01_cpap_umbilical_clip.stl` around the hose + `4 mm` PTFE Bowden tube + `1,500 mm` PTFE toolhead umbilical.
   - Bolt `01_spool_dock_rail` to Q1 Base's East wall (`4× M4×10 SHCS`), assemble the SLS `01_spool_arm_qd` (`M8×90` axle + `2× 608-2Z` bearings + `PC4-M6`), and slide it into the dock!
2. **Wire All `29` Stage-1 Harnesses (`56%` Less Work Than Full 4Q!):**
   - Open the interactive **[Drone-Style Q1-Solo Wiring Workbench](file:///c:/Engineering/Quadrinator/docs/quadrinator_q1_solo_wiring_allcad.html)** on your bench laptop/tablet.
   - Follow **Sheet 5 (Q1 Cut Schedule)** for exact Stage-1 cut lengths and **Sheets 1–4 (`400% Pin Proof`)** for exact pin-by-pin crimps.
   - Route the `1,300 mm` Y-endstop loom cleanly across the `NEFlexPad` Z-flex bridge, bundle the `1,500 mm` PTFE umbilical inside `<= Ø5.8 mm` smooth nylon multifilament jacket, and wire the inline **BSS138 3.3V->5V shifter** between Q1 SKR `SERVOS (PE5)` and North WS7040 `VSP`.

---

### Phase G — Pre-Power DMM Sign-Off & Stage-1 Validation Tests

> [!IMPORTANT]
> **DO NOT FLIP THE IEC ROCKER UNTIL ALL 6 DMM CHECKS PASS!**
> 1. **115V Switches & Socket Orientation:** Confirm BOTH Mean Well red switches = `115V` and IEC C14 is socket-DOWN with `10A` slow-blow fuse installed.
> 2. **Protective Earth Continuity:** DMM continuity from IEC PE pin -> `3.0 mm` Al ElecTray -> `MIC-6` bed plate reads **`< 0.1 Ω`**.
> 3. **Standalone PSU Voltage & Polarity:** With BOTH XT60 trunks **unplugged** from Spine HAT, power on briefly and verify **`+48.0 V`** (`XT60_48`) and **`+24.0 V`** (`XT60_24`) polarity. Power off & let caps discharge 30s before mating XT60s!
> 4. **Spine HAT Fuses & Q1 Jumpers:** Only **`F1` (`7.5A` / `15A`), `F5` (`10A`), `F6` (`3A`)** installed (`F2–F4` EMPTY!). On Q1 SKR 3 EZ: `X/Y` = **RED (48V)**, `Z/E0/E1` = **BLUE (24V)**, `USB-PWR` = **OFF**, Endstop `X/Y/Z-STOP` **Pin 1 (+5V) EMPTY**!
> 5. **Stage 1–3 CAN Termination:** Measure unpowered resistance across `CAN-H` / `CAN-L` = **`60 Ω`** (`120 Ω` Spine HAT + `120 Ω` Q1 SKR **KEPT INSTALLED**!).
> 6. **E-Stop Failsafe Check:** Verify pressing the Desktop E-Stop opens BOTH Pole 1 (`SSR DC+` dead) AND Pole 2 (`Klipper M112` instant halt).

**Stage-1 Go/No-Go Validation Checklist (Before Printing Q2–Q4!):**
- [ ] **Kinematics & Homing:** Verify `X`, `Y`, `Z_N`, `Z_E` directions, `Omron D2F-L` endstop triggers, and smooth `Z_TILT_ADJUST` across `200 mm` Z travel with zero binding.
- [ ] **Load-Cell Nozzle Probing:** Verify `3× TAL220B` -> ADS1220 nozzle tap repeatability `< 0.015 mm` across Q1's `138×138 mm` bed quadrant.
- [ ] **Thermal & High-Flow Extrusion:** PID tune Keenovo 500W (`100°C`) & CHC XL (`260°C`); run a volumetric flow tower up to `50+ mm³/s` and confirm `2510` cold-end shroud stays cool with zero heat creep.
- [ ] **North CPAP Cooling:** Sweep `M106 S0..S255` through the BSS138 `5V` shifter and confirm zero leak at the orange `01_cpap_q2_port_cap` plug + crisp overhang bridges.
- [ ] **First Precision Prints:** Print a `20 mm` calibration cube + `120 mm` skew square + `1×` benchmark part in Q1's `138×138 mm` zone. Fix any tuning tweaks now while the rig is wide open!

---

## Stage 2 -> Stage 3 -> Stage 4 Zero-Teardown Upgrade Playbook

### Stage 2 — Add Q2–Q4 Frame Corners & Al Top Tie-Angles (`\$231.00`, Zero Q1 Teardown!)
1. Print `3× 01_frame_base_q1.stl`, `3× 01_frame_tower_q1.stl`, `2× 01_skirt_plate_blank.stl`, and `3× 01_elec_door_bezel.stl` (`6× 1 kg` ASA spools) and install brass inserts (`3×` M4 ElecTray, `3×` M5 Bed Ped, `9×` M5 Base-Tower, `24×` M5 Top Tie-Angle, `6×` M3 Elec Door). Order `4× 2.0 mm` Al `02_scs_frame_tie_plate.step` from JLCCNC + Stage-2 McMaster seam bolts.
2. **Swap `3×` Feet & Unbolt Helpers (10 minutes):** Lift one corner at a time — unbolt the `3×` Stage-1 Bed Tripod Legs (`3× M5×20`) and `3×` Tray Support Pucks (`3× M4×10`), move the `3× 9540K51` rubber feet straight onto `Q2`, `Q3`, `Q4` Frame Bases, and slide Q2–Q4 Bases around the untouched running Q1 corner!
3. **Bolt Closed Perimeter:** Bolt the Bed Spider onto Q2–Q4 pedestals (`3× M5×14` + washers), bolt Central Elec Tray tabs (`3× M4×10`), torque the `12× M5×40` Base seam bolts + `24` washers + `12` nuts, bolt Q2–Q4 Towers onto Bases (`9× M5×25`), torque the `16× M5×45` Tower seam bolts, and bolt the `4× 2.0 mm` Al Top Tie-Angles (`32× M5×10 BHCS` + `8× 1/2"` P-clamps) — Q1's top beam already has its `8× M5` inserts waiting!
4. **Transfer Wired Front IO Plate (`0` Wires Unplugged!):** Unbolt `01_skirt_plate_front_io` (`4× M3×10`) from your Stage-1 Desktop Console Stand and bolt it directly into `Q4_Frame_Base`'s front-right skirt recess!

### Stage 3 — Magnetic Roof Hat, `4×` Clear PC Panels & True `48–56 Hz` Shaper (`\$195.48`)
![Magnetic Roof Hat and V-Shear Front Door Latches](assets/build_guide/10_magnetic_roof_hat_closeup.png)
1. Print the `9-pc` Magnetic Roof Hat (`4×` corner arches, `4×` mid-arches, `1×` star hub) and `8×` V-Shear Front Door brackets (`2× 1 kg` ASA spools). Assemble the Roof Hat Star Hub (`16× M4×14 SHCS` + `16× M4` washers into M4 inserts), press `8× Ø6×14` dowels (`7 mm` deep) into the 8 hat feet, and press `16× Ø10×3` N52 magnets (check matching polarity!) into the hat + tower pockets.
2. Bolt the `3×` fixed N/W/E `4.5 mm` Clear PC shear panels directly into the ASA Towers (`44× M3×16 BHCS`).
3. Assemble the lift-off South Front Door (`2× Ø4×24` hinge pins, `4× Ø10×3` N52 magnets, `4× M3×20 BHCS` frame mounts, `4× M3×12 BHCS + M3 nuts + Loctite 243` door leaves, plus `2×` clear silicone bumper dots at `X=0` top/bottom rim to silence the `15.2 Hz` local PC hum!).
4. **Run Your Enclosed Speed Gate:** Drop the Magnetic Roof Hat straight onto the 8 funnel sockets, plug an ADXL345 into your Front Console USB-A 3.0 port, and run **`SHAPER_CALIBRATE`** + a single-head Speed-Benchy! Once shaper peaks (`38–51 Hz` ASA / `48–56 Hz` PAHT-CF) and print quality pass your bar, pull the trigger on Stage 4!

### Stage 4 — Scale to Full 4-Quadrant (`\$2,270.00`, Plug-and-Play Drop-In!)
1. Order Q2–Q4 hardware from [HARDWARE_BOM_Q1_SOLO.md §7](file:///c:/Engineering/Quadrinator/docs/HARDWARE_BOM_Q1_SOLO.md) (JLC3DP SLS `PA12-GF`, JLCCNC `6061-T6` + metric `5052 Al`, West3D HIWIN XY + SKRs + CHC XLs + South CPAP, Amazon Value MGN12 Z-rails + steppers).
2. **Reuse your Stage-1 orange `01_rail_guide_mgn9.stl` & `01_rail_guide_mgn12.stl` keepers** to prep Q2–Q4 rails with zero dropped balls!
3. Drop Q2, Q3, and Q4 motion stacks, toolheads, and SKR 3 EZ boards into their waiting bays (identical to Phases C–F!). Mount the South CPAP manifold + WS7040 blower on Q3/Q4's South top beam.
4. **THREE CRITICAL STAGE-4 SWITCH-OVER STEPS (DON'T SKIP!):**
   - **CAN Termination (`60 Ω`):** Desolder/remove the onboard `120 Ω` CAN resistor on **Q1, Q2, AND Q3** so ONLY the **Central Spine HAT (`120 Ω`)** and **Q4 SKR (`120 Ω`)** terminate the 4-node bus (`60 Ω` unpowered!). Flash Q1 as Klipper `USB-to-CAN bridge @ 1 Mbps` and Q2–Q4 as `CAN nodes`.
   - **Uncap North CPAP Q2 Barb:** Pull the orange **`01_cpap_q2_port_cap.stl`** off the North CPAP manifold (takes 2 seconds!) and slide Q2's `550 mm` Ø15 mm hose onto the barb!
   - **Populate Spine HAT Fuses & Plug In:** Insert **`F2`, `F3`, `F4`** (`3× 7.5A` 48V + `3× 15A` 24V ATO fuses) into the Central Spine HAT, plug `PWR_Q2..Q4`, `CAN_Q2..Q4`, and `CPAP_S` straight into their waiting Molex sockets — **ZERO Q1 rewiring required!**
