# Quadrinator `v0.7.6 R3-Final` — LCSC Custom Wire Harness RFQ Specification Sheet

> **Target Vendor:** **LCSC Cable** ([lcsccable.com](https://www.lcsccable.com/) / `cable@lcsc.com`) — MOQ 1 pc, 24-hr binding quote, 5–7 business day build.
> **Machine-Readable Attachment:** [lcsc_wire_harness_bom.csv](file:///c:/Engineering/Quadrinator/docs/lcsc_wire_harness_bom.csv)
> **Companion Build Guide:** [QUADRINATOR_BUILD_GUIDE.md](file:///c:/Engineering/Quadrinator/docs/QUADRINATOR_BUILD_GUIDE.md)
> **Build-Time Impact:** Ordering these **12 custom harness SKUs (38 assemblies total)** premade from LCSC eliminates **~160+ manual crimps** and cuts bench wiring time from **~10–15 hrs → ~2–3 hrs** (plug-and-play + AC WAGO snap-in).
> **Rev `v0.7.6 R3-Final` Safety, Jacketing & 3D-CAD Length Verification:** ALL lengths reconciled identically across Sections 2, 3, CSV, `cad/v76_wiring_lengths.json`, and both HTML wiring workbenches (incl. all 5 R3-Final bumps: `H-Q-ENDSTOP` `1,150→1,300 mm`, `H-ESTOP-SSR` `650→820 mm`, `H-ESTOP-P2` `450→680 mm`, `H-CALIB-USB` `400→750 mm`, `H-AC-IN` `280→320 mm`); **`H-Q-UMB` upgraded to smooth jacketed flex construction** (tight-weave soft nylon multifilament sleeve or thin-wall `Ø5×6 mm` soft silicone tube, `<= Ø5.8 mm` finished OD for `Ø6.2 mm` umbilical clips); **IEC C14 built-in 10A slow-blow fuse** protects all AC branches (redundant inline 10A AC fuse removed; keep crimp-only 125°C thermal cutoff on bed!); ALL `XHP-3` endstop/probe/servo plugs verified against official **BIGTREETECH SKR 3 EZ V1.0** silkscreen (`Pin 1 = +5V | Pin 2 = GND | Pin 3 = SIGNAL`).

---

## 1. General Manufacturing & QA Requirements (Send to LCSC With CSV)

| Requirement | Specification |
|---|---|
| **Workmanship Standard** | **IPC/WHMA-A-620 Class 2** (verified crimp height & pull-force on all Molex/JST/ferrule terminations) |
| **Length Tolerance** | `±10 mm` for harnesses `<= 1.0 m`, `±15 mm` for `> 1.0 m` (overall tip-to-tip finished length unless breakout legs specified) |
| **Wire Insulation Grades** | **JST XH, JST PH and Micro-Fit contacts:** `UL1332` FEP thin wall only. The contacts hold insulation up to 1.9, 1.5 and 1.85 mm; `UL3135` silicone is about 2.2 mm at 24 AWG and 2.3 mm at 22 AWG, so it can't be crimped properly.<br>**Power & Stationary Trunks:** `UL3135` 200°C Silicone Stranded Tinned Copper (super-flexible, 600V rated)<br>**Moving Toolhead Umbilical (`H-Q-UMB`):** `UL1332` / `UL1330` 200°C **FEP/PTFE** Stranded Silver/Tinned Copper (low-friction, high flex-life alongside CPAP hose)<br>**AC Mains (`H-AC-*`):** `UL1015` 105°C 600V PVC or `UL3135` 600V Silicone |
| **Sleeving & Bundling** | **Stationary & Signal Harnesses:** Black expandable PET braided sleeve (`Ø4–10 mm` sized per bundle) terminated with `3:1` black adhesive-lined heatshrink boots (`20 mm` length) at each breakout/connector end.<br>**Moving Toolhead Umbilical (`H-Q-UMB` — Smooth Jacketed!):** **Tight-weave soft nylon multifilament flex sleeve** (preferred — smooth snag-free cloth feel, e.g. Techflex Nylon Multifilament / Clean Cut equivalent) OR **thin-wall `Ø5.0×6.0 mm` soft silicone tube jacket** over the 6 PTFE cores, terminated with `3:1` adhesive heatshrink strain-relief boots (`20 mm`) at both ends. **Strict finished OD `<= 5.8 mm`** (snaps into `Ø6.2 mm` umbilical clips); **NO coarse/stiff PET monofilament or rigid polyolefin heat-shrink along the moving flex span!** |
| **Cable Labeling** | Printed white wrap-around thermal labels at **both ends** (`30 mm` back from connector) showing exact **Harness ID** (e.g., `H-QUAD-PWR`, `H-Q-UMB`) + end label (`SPINE` / `SKR` / `TOOLHEAD`) |
| **Testing (Mandatory)** | **100% electrical continuity & short-circuit (pin-to-pin) test** prior to shipment; zero bridged pins, zero reversed polarities |
| **Brand Substitution Policy** | **Genuine Molex required** on `H-QUAD-PWR` (Mini-Fit Jr. 16G power) and `H-Q-UMB` (Micro-Fit 3.0 18G flex umbilical). On signal harnesses (`H-QUAD-CAN`, `H-Q-ENDSTOP`, `H-ESTOP-*`, `H-Q-STEP-*`), LCSC may quote **both** Genuine Molex/JST AND UL-listed **CJT / LCSC in-stock equivalents** for comparison. |
| **Target Quantities** | Quote **Qty Set = 1 Full Machine** (exact quantities listed below; includes `4×` identical quadrant repeats + optional `1×` spare column for critical flex cables `H-Q-UMB` & `H-Q-ENDSTOP`). |

> [!CAUTION]
> **CRITICAL BTT SKR 3 EZ V1.0 SILKSCREEN VERIFICATION (BEFORE FIRST POWER-ON!):**
> 1. **Endstops (`X-STOP`, `Y-STOP`, `Z-STOP`):** Official BTT SKR 3 EZ V1.0 silkscreen is **`Pin 1 = +5V` | `Pin 2 = GND` | `Pin 3 = SIGNAL`** (`PC1`, **`PC3`** [`Y-STOP`; `PC2` is `E0-DET`], `PC0`). On `H-Q-ENDSTOP` and `H-QUAD-CAN` Leg B2 (`Z_PROBE`), **Pin 1 (`+5V`) MUST REMAIN EMPTY** — never populate Pin 1 on a mechanical NC switch or it will dead-short `+5V` to `GND`!
> 2. **`SERVOS` (`PE5`) Header Pin Order:** BTT SKR 3 / SKR 3 EZ documentation puts **`+5V` at center Pin 2** with `GND` and `PE5` on outer pins (e.g., `GND / +5V / PE5`). **Order `H-CPAP-PWM` End A `XHP-3` UNINSERTED (`SXH-001T-P0.6` pre-crimped, housing loose in bag)** and verify your physical SKR 3 EZ V1.0 silkscreen & DMM continuity before snapping the 3 crimps home!
> 3. **CAN Bus `120 Ω` Termination:** Inspect the CAN `120 Ω` jumper/SMD resistor on all 4 SKR 3 EZ boards with a DMM **before wiring**. Leave `120 Ω` active **ONLY on `Q4` + Central Spine HAT** (`60 Ω` parallel across `CAN-H/CAN-L`); **remove/desolder `120 Ω` on `Q1, Q2, Q3`** so bus resistance never collapses to `24 Ω`!

---

## 2. Master LCSC Custom Harness Schedule (12 Custom SKUs — 38 Assemblies + 20 Stepper Cables)

### Tier A — Core Custom DC, Toolhead, CAN & Sensor Harnesses (Highest Value to Order Premade!)

| # | Harness ID | Qty (1 Machine) | Spare Rec. | Finished Length | Wire Spec (UL / AWG / Colors) | End A Connector (MPN / LCSC C-Code) | End B Connector (MPN / LCSC C-Code) | Sleeving & Special Notes | Est. LCSC Unit* |
|---:|---|---:|---:|---|---|---|---|---|---:|
| **1** | **`H-QUAD-PWR`** | **4** | +1 | **`680 mm`** *(3D CAD to SKR terminals + drop-deck slack)* | `6× 16 AWG` `UL3135` Silicone (`1× ORG, 2× RED, 3× BLK`) | **Molex Mini-Fit Jr. 6P Receptacle** `39-01-2060` (`5557-06R`) + `6×` 16G Female Crimp `39-00-0077` (`5556`) | **Breakout `90 mm`:**<br>• `1× ORG + 1× BLK` → `2×` Insulated Single 16G Bootlace Ferrules (`10 mm` barrel, label `MOT-PWR 48V`)<br>• `2× RED` paired → `1×` **Twin-16G (`2×1.5 mm²`) Ferrule** (`+24V`)<br>• `2× BLK` paired → `1×` **Twin-16G (`2×1.5 mm²`) Ferrule** (`24V 0V`) | Black `Ø8 mm` PET sleeve; **DOUBLED 2×16G on 24V carries 15A cleanly (`0.18 V` drop @ 10A)!** | `\$6.50–\$9.50` |
| **2** | **`H-QUAD-CAN`** | **4** | +1 | **`880 mm`** *(3D CAD worst-case 736 mm + 144 mm slack)* | `4× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`YLW, GRN` **twisted pair ≥ 1 twist/25 mm** + `BLU, BLK`) | **Molex Micro-Fit 3.0 4P Dual-Row Receptacle** `43025-0400` (**LCSC `C122417`**) + `4×` 20–24G Female Crimp `43030-0007` (**`C293530`**) | **Y-Breakout `120 mm`:**<br>• **Leg B1 (`YLW, GRN, BLK`):** **JST `XHP-6`** (**`C144405`**) + `3×` `SXH-001T-P0.6` (**`C140573`**) loaded in **Pins 4 (`CAN-H`), 3 (`CAN-L`), 5 (`GND`) ONLY** (Pins 1, 2, 6 EMPTY!)<br>• **Leg B2 (`BLU`):** **JST `XHP-3`** (**`C144402`**) + `1×` `SXH-001T-P0.6` loaded in **Pin 3 (`PC0` `Z-STOP` SIG) ONLY** (**Pins 1 `+5V` & 2 `GND` EMPTY!**) | Twist `YLW`/`GRN` for 1 Mbps EMI immunity; black `Ø4 mm` PET sleeve; reaches SKR East gutter cleanly | `\$5.50–\$8.00` |
| **3** | **`H-Q-UMB`** | **4** | +1 | **`1,500 mm`** *(3D CAD worst-case 1,367 mm + 133 mm slack)* | **HYBRID FLEX:** `2× 18 AWG` (`RED, ORG`) + `4× 24 AWG` (`WHT, GRY, YLW, BLK`) — **ALL `UL1332` FEP/PTFE!** | **3-Way Breakout `140 mm` (SKR 3 EZ End):**<br>• `RED, ORG` (`18G`) → `2×` Insulated 18G Ferrules (`10 mm` pin, label `HB 24V`)<br>• `WHT, GRY` (`24G`) → **JST `XHP-2`** (**`C144401`**, label `TH0`)<br>• `YLW, BLK` (`24G`) → **JST `XHP-2`** (**`C144401`**, label `FAN0`) | **Molex Micro-Fit 3.0 6P Dual-Row Receptacle** `43025-0600` (**LCSC `C293525`**)<br>• Pins 1–2 (`18G`): **Genuine Molex `43030-0038`** (18G High-Current Female!)<br>• Pins 3–6 (`24G`): Molex `43030-0007` (**`C293530`**) | **SMOOTH JACKETED FLEX (`<= Ø5.8 mm` OD!):** Tight-weave **soft nylon multifilament sleeve** (or thin-wall `Ø5×6 mm` soft silicone tube) w/ `20 mm` adhesive boots; fits `Ø6.2 mm` umbilical clip cleanly! `18G` PTFE drops only `0.28 V` (`1.16%`) @ 3.5A cruise / `0.42 V` (`1.75%`) @ 5.3A inrush (`55°C`) | `\$11.00–\$16.00` |
| **4** | **`H-Q-ENDSTOP`** | **8** | +2 | **`1,300 mm`** *(R3-Final 3D CAD Y-axis 1,149.3 mm incl. `NEFlexPad` bridge + 150.7 mm slack!)* | `2× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`GRN, BLK`, twisted) | **JST `XHP-3`** (**`C144402`**) + `2×` `SXH-001T-P0.6` (**`C140573`**) in **Pin 2 (`BLK` `GND`) & Pin 3 (`GRN` `SIG`)** (**Pin 1 `+5V` EMPTY — CRITICAL!**) | **Bare Tinned (`4 mm` strip)** OR pre-soldered to **Omron `D2F-L`** COM/NC tabs w/ `2:1` heatshrink | Black `Ø3 mm` PET sleeve; NC fail-safe wiring; **Pin 1 EMPTY prevents +5V-to-GND dead short!** | `\$2.70–\$4.20` |
| **5** | **`H-DC48-TRUNK`** | **1** | 0 | **`260 mm`** | `2× 12 AWG` `UL3135` Silicone (`ORG, BLK`) | `2×` Insulated **M4 Ring Terminals** (`12–10 AWG`, `Ø4.3 mm` stud, max `8.0 mm` width for Mean Well barrier strip!) | **Amass `XT60-F`** Female Plug (**LCSC `C98734`**) soldered + heatshrink boots (`+` = `ORG`, `-` = `BLK`) | Label clearly **`48V ONLY — DO NOT SWAP`** | `\$4.50–\$6.50` |
| **6** | **`H-DC24-TRUNK`** | **1** | 0 | **`260 mm`** | `2× 10 AWG` `UL3135` Silicone (`RED, BLK`) | `2×` Insulated **M4 Ring Terminals** (`12–10 AWG`, `Ø4.3 mm` stud, max `8.0 mm` width for Mean Well `LRS-600-24`!) | **Amass `XT60-F`** Female Plug (**LCSC `C98734`**) soldered + heatshrink boots (`+` = `RED`, `-` = `BLK`) | Label clearly **`24V ONLY (600W)`** | `\$5.00–\$7.00` |
| **7** | **`H-DC24-CPAP`** | **2** | 0 | **`1,600 mm`** *(3D CAD verified South worst-case 1,431 mm + 169 mm slack!)* | `2× 16 AWG` `UL3135` Silicone (`RED, BLK`) | **Molex Mini-Fit Jr. 2P Receptacle** `39-01-2020` (`5557-02R`) + `2×` 16G Female Crimp `39-00-0077` | **Bare Stripped & Tinned `6 mm`** *(verify exact WS7040 driver 2P power jack on delivery)* | Black `Ø5 mm` PET sleeve (`0.15 V` @ 3.5A cruise / `0.32 V` @ 5.5A peak @ `55°C`!) | `\$5.20–\$7.20` |
| **8** | **`H-CPAP-3PH-EXT`** | **2** | 0 | **`450 mm`** | `3× 20 AWG` `UL1332` FEP, thin wall (≤ 1.8 mm OD) (`RED, YLW, BLK`) | **Molex Micro-Fit 3.0 3P Single-Row Receptacle** `43645-0300` (**`C131932`**) + `3×` Female `43030-0007` (**`C293530`**) | **Molex Micro-Fit 3.0 3P Single-Row Plug** `43640-0300` + `3×` Male `43031-0007` *(mid-tower WTW service break pigtails)* | Black `Ø5 mm` PET sleeve; enables clean top-beam blower swap | `\$4.50–\$6.50` |
| **9** | **`H-ESTOP-SSR`** | **1** | 0 | **`820 mm`** *(R3-Final 3D CAD 698.8 mm [540.9 + 157.9] + 121.2 mm slack!)* | `2× 22 AWG` `UL3135` Silicone (`RED, BLK`) | `2×` Insulated 22G Bootlace Ferrules (`SKR Q1 HE0`) | **Split Loop:** `RED` breaks through `2×` Insulated **M3.5/M4 Fork Terminals** (E-Stop `NC1-1`/`NC1-2`) → `2×` **M4 Fork Terminals** (Omron `G3NB` South DC+ Pin 3 / DC- Pin 4) | Hardware failsafe loop; label `E-STOP NC1 → SSR` | `\$3.80–\$5.50` |
| **10** | **`H-ESTOP-P2`** | **1** | 0 | **`680 mm`** *(R3-Final 3D CAD 575.5 mm West LV corridor + 104.5 mm slack!)* | `2× 22 AWG` `UL1332` FEP, thin wall (≤ 1.8 mm OD) (`VIO, BLK`) | `2×` Insulated **M3.5/M4 Fork Terminals** (E-Stop `NC2-1`/`NC2-2`) | **Molex Micro-Fit 3.0 2P Dual-Row Receptacle** `43025-0200` (**LCSC `C293523`**) + `2×` Female `43030-0007` (**`C293530`**) | Label `E-STOP NC2 → SPINE` | `\$3.50–\$5.00` |
| **11** | **`H-CPAP-PWM`** | **2** | 0 | **`1,350 mm`** *(3D CAD Q1/Q3 raceway + SKR SERVOS + 130 mm slack)* | `3× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`RED, BLK, YLW`) | **JST `XHP-3` (`C144402`) LOOSE IN BAG** + `3× SXH-001T-P0.6` pre-crimped on leads *(DMM-verify SKR `SERVOS` silkscreen: `+5V` center Pin 2, `GND`/`PE5` outer before snap-in!)* | Bare Stripped & Tinned `5 mm` → feeds inline **`3.3V→5V` BSS138/2N7000 shifter** at WS7040 driver `VSP` (`0–5V` full 100% speed!) | **CRITICAL:** 5V level-shifter unlocks full `2.80 kPa` / `5.64 CFM` CPAP pressure! | `\$3.80–\$5.00` |
| **12** | **`H-AC-JUMPER-KIT`** *(Optional)* | **1 kit** *(3 cables)* | 0 | **`320 / 320 / 300 mm`** | **A (`H-AC-IN`):** `3× 14G` (**`320 mm`**, `251.1 mm` CAD + `68.9 mm` slack)<br>**B (`H-AC-PSU48`):** `3× 16G` (`320 mm`)<br>**C (`H-AC-PSU24`):** `3× 14G` (`300 mm`) | **A:** `3×` Fully Insulated `6.3 mm` Female Spades (Fused 10A IEC C14)<br>**B & C:** `2×` Stripped `11 mm` (WAGO 221-415) + `1×` **M5 Ring Terminal** (PE Star Bar) | **A:** `2×` Stripped `11 mm` (WAGO) + `1×` **M5 Ring Terminal** (PE)<br>**B & C:** `3×` Insulated **M4 Fork/Ring Terminals** (max `8 mm` W for Mean Well T7/T8/T9!) | `UL1015` 600V rated (`BLK`=Line, `WHT`=Neutral, `GRN/YLW`=PE); protected by IEC C14 built-in 10A slow-blow fuse (no extra inline AC fuse needed!) | `\$12.00–\$18.00` *(all 3)* |

### Tier B — Exact-Length Pre-Made Stepper Cables (Optional LCSC Add-On vs Amazon 1 m Packs)

| # | Harness ID | Qty | Finished Length | Wire Spec | End A (SKR 3 EZ) | End B (NEMA-17 Motor) | Pinout (Middle Pair Crossed!) | Est. LCSC Unit* |
|---:|---|---:|---|---|---|---|---|---:|
| **13** | **`H-Q-STEP-XY`** | **8** | **`1,200 mm`** *(3D CAD worst-case MotY 1,067 mm w/ Z-Flex U-loop + 133 mm slack!)* | `4× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`BLK, GRN, RED, BLU`) + black `Ø4 mm` PET sleeve | **JST `XHP-4`** (**`C144403`**) + `4×` `SXH-001T-P0.6` (**`C140573`**) (`XM`, `YM`) | **JST `PHR-6`** (**`C157952`**) + `4×` `SPH-002T-P0.5S` | **XH Pin 1→PH 1 (`BLK`) · XH 2→PH 4 (`GRN`) · XH 3→PH 3 (`RED`) · XH 4→PH 6 (`BLU`)** *(PH Pins 2 & 5 EMPTY!)* | `\$3.10–\$4.20` |
| **14a** | **`H-Q-STEP-E`** *(BMG → `E1M`)* | **4** | **`1,080 mm`** *(3D CAD 918 mm NE raceway + East SKR gutter + 162 mm slack!)* | `4× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`BLK, GRN, RED, BLU`) + black `Ø4 mm` PET sleeve | **JST `XHP-4`** (**`C144403`**) + `4×` `SXH-001T-P0.6` (**`C140573`**) (**`E1M`**!) | **JST `PHR-6`** (**`C157952`**) + `4×` `SPH-002T-P0.5S` | **XH Pin 1→PH 1 (`BLK`) · XH 2→PH 4 (`GRN`) · XH 3→PH 3 (`RED`) · XH 4→PH 6 (`BLU`)** | `\$2.90–\$4.00` |
| **14b** | **`H-Q-STEP-ZE`** *(East Z → `E0M`!)* | **4** | **`720 mm`** *(3D CAD 594 mm East skirt + West SKR gutter + 126 mm slack!)* | `4× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`BLK, GRN, RED, BLU`) + black `Ø4 mm` PET sleeve | **JST `XHP-4`** (**`C144403`**) + `4×` `SXH-001T-P0.6` (**`C140573`**) (**`E0M`** — independent EZ2209 for `Z_TILT_ADJUST`!) | **JST `PHR-6`** (**`C157952`**) + `4×` `SPH-002T-P0.5S` | **XH Pin 1→PH 1 (`BLK`) · XH 2→PH 4 (`GRN`) · XH 3→PH 3 (`RED`) · XH 4→PH 6 (`BLU`)** | `\$2.40–\$3.40` |
| **14c** | **`H-Q-STEP-ZN`** *(North Z → `ZMA`)* | **4** | **`460 mm`** *(3D CAD 323 mm Base floor + West SKR gutter + 137 mm slack!)* | `4× 24 AWG` `UL1332` FEP, thin wall (≤ 1.5 mm OD) (`BLK, GRN, RED, BLU`) + black `Ø4 mm` PET sleeve | **JST `XHP-4`** (**`C144403`**) + `4×` `SXH-001T-P0.6` (**`C140573`**) (**`ZMA`**!) | **JST `PHR-6`** (**`C157952`**) + `4×` `SPH-002T-P0.5S` | **XH Pin 1→PH 1 (`BLK`) · XH 2→PH 4 (`GRN`) · XH 3→PH 3 (`RED`) · XH 4→PH 6 (`BLU`)** | `\$2.10–\$3.00` |

*\*Estimated LCSC unit prices are engineering planning ranges prior to receiving LCSC's 24-hour binding quote. Expected total for Tier A (`38` custom assemblies) is **~\$175–\$255** (plus `~\$58–\$75` if bundling Tier B's `20×` exact-length sleeved stepper cables, plus `~\$25–\$40` DHL/FedEx shipping).*

---

## 3. Exact Pin-to-Pin Tables (Zero Ambiguity for LCSC Assembly Techs)

### `H-QUAD-PWR` (Qty 4 + 1 Spare · `680 mm` · `6× 16 AWG UL3135`)
| Mini-Fit Jr. 6P (`39-01-2060`) | Wire Color | Gauge | Signal | End B Termination (`SKR 3 EZ`) |
|---:|---|---|---|---|
| **Pin 1** | Orange | 16 AWG | `+48V` (7A Nano2) | Single Insulated 16G Ferrule (`MOT-PWR +`) |
| **Pin 2** | Black | 16 AWG | `48V 0V` | Single Insulated 16G Ferrule (`MOT-PWR -`) |
| **Pin 3** | Red | 16 AWG | `+24V` (15A 5x20mm) | **Paired w/ Pin 4** into `1×` Twin-16G Ferrule (`POWER +`) |
| **Pin 4** | Red | 16 AWG | `+24V` (15A 5x20mm) | **Paired w/ Pin 3** into `1×` Twin-16G Ferrule (`POWER +`) |
| **Pin 5** | Black | 16 AWG | `24V 0V` | **Paired w/ Pin 6** into `1×` Twin-16G Ferrule (`POWER -`) |
| **Pin 6** | Black | 16 AWG | `24V 0V` | **Paired w/ Pin 5** into `1×` Twin-16G Ferrule (`POWER -`) |

### `H-QUAD-CAN` (Qty 4 + 1 Spare · `880 mm` · `4× 24 AWG UL1332`)
| Micro-Fit 3.0 4P (`43025-0400` / `C122417`) | Wire Color | Gauge | Signal | End B Termination (`SKR 3 EZ`) |
|---:|---|---|---|---|
| **Pin 1** | Yellow *(Twisted w/ Pin 2)* | 24 AWG | `CAN-H` (`PB9`) | **JST `XHP-6` (`C144405`) Pin 4** |
| **Pin 2** | Green *(Twisted w/ Pin 1)* | 24 AWG | `CAN-L` (`PB8`) | **JST `XHP-6` (`C144405`) Pin 3** |
| **Pin 3** | Blue | 24 AWG | `Z_PROBE` (`PC0`) | **JST `XHP-3` (`C144402`) Pin 3** *(Pins 1 `+5V` & 2 `GND` EMPTY!)* |
| **Pin 4** | Black | 24 AWG | `GND Ref` | **JST `XHP-6` (`C144405`) Pin 5** *(Pins 1, 2, 6 EMPTY)* |

### `H-Q-UMB` (Qty 4 + 1 Spare · `1,500 mm` · HYBRID `UL1332` FEP/PTFE · Smooth Nylon Multifilament / Soft Silicone Tube Jacket `<= Ø5.8 mm`!)
| Micro-Fit 3.0 6P (`43025-0600` / `C293525`) | Terminal MPN | Wire Color | Gauge | Signal | End A Termination (`SKR 3 EZ`) |
|---:|---|---|---|---|---|
| **Pin 1** | **Molex `43030-0038`** *(18G!)* | Red | **18 AWG PTFE** | `HEATER +24V` | Single Insulated 18G Ferrule (`SKR HB +`) |
| **Pin 2** | **Molex `43030-0038`** *(18G!)* | Orange | **18 AWG PTFE** | `HEATER PD7-` | Single Insulated 18G Ferrule (`SKR HB -`) |
| **Pin 3** | Molex `43030-0007` (`C293530`) | White | **24 AWG PTFE** | `TH0 PA2` | **JST `XHP-2` (`C144401`) Pin 1** (`TH0`) |
| **Pin 4** | Molex `43030-0007` (`C293530`) | Gray | **24 AWG PTFE** | `TH0 GND` | **JST `XHP-2` (`C144401`) Pin 2** (`TH0`) |
| **Pin 5** | Molex `43030-0007` (`C293530`) | Yellow | **24 AWG PTFE** | `FAN0 +24V` | **JST `XHP-2` (`C144401`) Pin 1** (`FAN0`) |
| **Pin 6** | Molex `43030-0007` (`C293530`) | Black | **24 AWG PTFE** | `FAN0 PB7-` | **JST `XHP-2` (`C144401`) Pin 2** (`FAN0`) |

### `H-Q-ENDSTOP` (Qty 8 + 2 Spares · `1,300 mm` · `2× 24 AWG UL1332`)
| SKR 3 EZ `X-STOP`/`Y-STOP` `XHP-3` (`C144402`) | Wire Color | Gauge | Signal | End B (`Omron D2F-L`) |
|---:|---|---|---|---|
| **Pin 1** | *EMPTY (NO WIRE!)* | — | `+5V` *(Unused!)* | **DO NOT POPULATE** *(prevents +5V-to-GND dead short!)* |
| **Pin 2** | Black | 24 AWG | `GND` | `D2F-L` `COM` tab |
| **Pin 3** | Green | 24 AWG | `PC1` / `PC3` Signal | `D2F-L` `NC` tab (fail-safe open-wire detect) |

### `H-CPAP-PWM` (Qty 2 · `1,350 mm` · `3× 24 AWG UL1332`)
| SKR 3 EZ `SERVOS` (`XHP-3` `C144402` Loose-In-Bag!) | Wire Color | Gauge | Signal | End B (`3.3V→5V` Inline BSS138 Shifter → `WS7040`) |
|---:|---|---|---|---|
| **Outer GND Pin** *(Verify w/ DMM!)* | Black | 24 AWG | `GND` | Level Shifter `GND` + `WS7040` Driver `GND` |
| **Center Pin 2** | Red | 24 AWG | `+5V` | Level Shifter `HV` (`5V` pull-up rail) |
| **Outer `PE5` Pin** *(Verify w/ DMM!)* | Yellow | 24 AWG | `PE5` (`3.3V` PWM) | Level Shifter `LV1` → `HV1` (`0–5V` PWM) → `WS7040` `VSP` |

---

## 4. What Does NOT Need Custom LCSC Manufacturing (Buy Stock / Bench Only)

| Category | Harness IDs | Qty | How to Source (Zero Custom Crimping!) |
|---|---|---:|---|
| **Stock COTS Plugs** | **`H-USB-Q1` (`0.60 m` USB-A → Right-Angle USB Type-B for BTT SKR 3 EZ V1.0!)**, `H-AI-CAM` (Arducam stock USB), **`H-CALIB-USB` (`0.75 m` / `1.0 m` 29 mm-pitch USB-A 3.0 bulkhead — `628.4 mm` CAD!)**, `H-Q-FAN4010` (stock 4010 XH2) | 7 cables | Already included with components or `\$6–\$10` off Amazon (`0` crimps!) |
| **Stock Toolhead Leads** | CHC XL heater (`HX3001-2P`), CHC PT1000/NTC (`XH2`), 2510 fan (`XH2`) | 12 leads | Plug **straight into** our `32 × 22 mm` Passive Toolhead Breakout PCB — **zero splicing!** |
| **Bench-Only (15 min)** | `H-LC-CELL` (`3×` TAL220B load-cell stock leads) | 3 plugs | Order `5×` loose `43025-0400` (`C122417`) + `20×` `43030-0007` (`C293530`) from LCSC (`~\$2` total) and crimp onto the `3×` TAL220B stock shielded pigtails after routing along the West/Center bed-spider spine (`>= 52 mm` clear of 110V AC!) |
| **Bench-Only (15 min)** | `H-AC-BED` (`1×` Keenovo 500W + 125°C thermal cutoff + MIC-6 M4 PE lug) | 1 assembly | Protected by IEC C14 built-in 10A slow-blow fuse (no extra inline AC fuse needed!). **NEVER solder the 125°C thermal cutoff** — install with bare high-temp metal crimp barrels + high-temp fiberglass sleeve on the bed spider during final assembly |
| **Bench-Only (2 min)** | `H-Q1-AUX` Bed NTC (`1×`) | 1 stock lead | Keenovo's built-in 100K NTC lead plugs directly into Q1 SKR `THB` (`XH2`) |
