# Quadrinator Electrical & 3D Wire-Harness CAD Handoff (`Rev v0.7.6 R3-Final`)

> **Audience:** Mechanical CAD agent (`cad/`).
> **Synced Interactive Wiring Guides:**
> - **Primary (Pin-Mapped All-CAD, 25 Harnesses):** [docs/quadrinator_wiring_allcad.html](quadrinator_wiring_allcad.html)
> - **Companion (Mode A Illustrated Block Workbench):** [docs/quadrinator_wiring_diagram.html](quadrinator_wiring_diagram.html)
> - **LCSC Harness Spec & CSV:** [docs/LCSC_WIRE_HARNESS_RFQ.md](LCSC_WIRE_HARNESS_RFQ.md) · [docs/lcsc_wire_harness_bom.csv](lcsc_wire_harness_bom.csv)
> **Audit Scope:** Full read-only reconciliation of `cad/build_v75_wiring_cad.py` (`03_wiring_harness_q1.sc`, `04_central_wiring_v5.sc`), `cad/build_v5_cots_refs.py`, `cad/build_v5_frame.py`, and `cad/build_v5_assembly.py` against all **25 electrical harnesses** (all lengths in both HTML workbenches are now 100% reconciled to 3D CAD + LCSC RFQ).

---

## 1. Open CAD Action Items (Missing Looms, Skirt Cutouts & Undersized Proxies)

Please address these **3 prioritized groups** in `cad/` (`01_frame_base_q1.sc` / skirt panel, `00_ref_central_elec_deck.sc`, `03_wiring_harness_q1.sc`, `04_central_wiring_v5.sc`) and re-run B-Rep interference + assembleability audits:

### P0 — Missing Skirt Panel Hardware Cutouts & 4 Central Looms
Neither the panel-mount hardware bodies nor their cables are modeled in CAD yet:

| # | Harness ID | Cut Length | Missing Hardware & Cutout | Missing 3D Cable Route & Clearances |
|---:|---|---|---|---|
| **1** | **`H-AC-IN`** (`1×`) | `280 mm` (`3× 14 AWG`, `Ø8.5 mm`) | **IEC C14 10A Switched/Fused Inlet** (`27.5 × 47.5 mm` rectangular cutout + `2× M3` ears @ `40 mm` pitch; reserve `>= 32 mm` rear depth for insulated `6.3 mm` spades!) | Route rear skirt IEC → `AC_WAGO221_Cover` (`(88..138, -52..23)`) + `PE_Earth_StarBar` (`(106..128, 35..105)`). Keep strictly in the East AC corridor (`X >= 88 mm`, `>= 60 mm` from Spine HAT `ADS1220` & `LC3_SE`). |
| **2** | **`H-ESTOP-SSR`** (`1×`) | `650 mm` (`2× 22 AWG`, `Ø4.0 mm`) | **22 mm Mushroom E-Stop (2× NC)** (`Ø22.3 mm` bore w/ anti-rotation notch on accessible front/side skirt; reserve `~55 mm` rear depth for dual NC contact blocks + fork lugs!) | Route `Q1` SKR `HE0` (`+24V / PB3-`) → E-Stop `NC1` → `SSR_Body` (`Omron G3NB-210B-1` DC+ Pin 3 / DC- Pin 4 at `(110.5, -97.0)`). |
| **3** | **`H-ESTOP-P2`** (`1×`) | `450 mm` (`2× 22 AWG`, `Ø4.0 mm`) | Same `22 mm` Mushroom E-Stop (`NC2` contact block) | Route E-Stop `NC2` → Spine HAT `ESTOP2` (`2P Micro-Fit 3.0`, West/North low-voltage side of Spine HAT — stay away from East AC zone). |
| **4** | **`H-CALIB-USB`** (`1×`) | `400 mm` (`Ø4.5 mm`) | **Front Skirt Panel-Mount USB-A Bulkhead** (standard `D-type` or `2× M3` flange cutout on front/side skirt) | Route RPi 4B native `USB3 #1` (`(12, 96, -50)`) → Front Skirt USB-A Bulkhead (allows plugging temporary USB ADXL345 / Axiscope without dropping `ElecTray_BasePlate`). |

### P0 — Undersized Single-Tube CPAP Proxy & Missing Under-Bed 24V Power Branch
| # | Harness IDs | Cut Length | Current CAD Gap (`build_v75_wiring_cad.py` L430–452) | Required Mechanical CAD Fix |
|---:|---|---|---|---|
| **5** | **`H-DC24-CPAP`** (`2×`, `16G`) + **`H-CPAP-PWM`** (`2×`, `24G`) | `1,600 mm` / `1,350 mm` | `Wire_CPAP_Top_N/S` & `Wire_CPAP_Drop_N/S` currently model **one single `Ø4.2 mm` cyan tube** terminating at `Q1`/`Q3` SKR `SERVOS` (`(184.5, 244.5, -46.0)`).<br>1. The **`16 AWG` 24V power leg (`H-DC24-CPAP`)** never splits off at the base to reach **`Spine_MiniFit2P_CPAP`** on the Central Spine HAT!<br>2. A real `2× 16G` (`Ø5.0 mm`) + `3× 24G` (`Ø3.5 mm`) combined bundle on **Al Top Cable Shelf Tier 1 (`Z=368.2`)** & **NE Chase Lane A (`(258.2, 264.5)`)** is **`~Ø6.8–7.2 mm`** (or two side-by-side tubes), NOT `Ø4.2 mm`! | 1. Split into **two real tubes** (or true **`Ø7.0 mm`** upper trunk): `H-DC24-CPAP` (`Ø5.0 mm`) + `H-CPAP-PWM` (`Ø3.5 mm`) along Shelf Tier 1 & NE Chase Lane A.<br>2. Verify **Al Top Cable Shelf depth (`Y=268.1..276.3`)**, **NE Chase Lane A**, **Concealed 45° Gable (`Z=-73.2`)**, and **`3/8"` vs `1/2"` M5 P-clamp ID** clear the real combined OD (`Ø5.6 UMB + Ø4.0 MotE + Ø5.0 CPAP_24V + Ø3.5 CPAP_PWM`).<br>3. Add the **under-bed `Wire_DC24_CPAP_N/S` branch (`Ø5.0 mm`)** from the concealed gable / base trunk floor over to **`Spine_MiniFit2P_CPAP`** (`(-12..+8, 16..26, -40)`), and confirm actual CAD length matches `1,600 mm` (update LCSC RFQ if longer!). |

### P1 — Missing Low-Voltage Bed NTC, Endstop L-Gantry Pigtails & Local Stubs
| # | Harness ID | Cut Length | Current CAD Gap | Required Mechanical CAD Fix |
|---:|---|---|---|---|
| **6** | **`H-Q1-AUX`** (`1×` Bed NTC) | `~600 mm` (Keenovo stock) | `Wire_AC_BedRise` & `Wire_PE_BedBond` are modeled on the East bed edge, but the **Keenovo 100K NTC thermistor cable** (`Ø2.6 mm`) down to **`Q1` SKR `THB`** is missing. | Model `Wire_Bed_NTC` (`Ø2.6 mm`) exiting Keenovo on the **North/West low-voltage side** (keep `>= 50 mm` clear of `Wire_AC_BedRise`!) → through the Q1 base floor lane → `Q1` SKR `THB`. Verify `~600 mm` stock lead reaches with slack! |
| **7** | **`H-Q-ENDSTOP`** (`8×` Omron pigtails) | `1,150 mm` | `Q1_Ref_Omron_X` & `Y` exist and share `Wire_HQ_ZFlexMove`/`Drop`, but **no pigtail wires (`Ø3.0 mm`)** are swept from the two Omron switch tabs along the L-Gantry into the Z-Flex takeoff (`(204, 239.5)`). | Sweep short `Ø3.0 mm` pigtails from `Q1_Ref_Omron_X` and `Q1_Ref_Omron_Y` along the L-Gantry zip bridges to `(204, 239.5)` and verify `0` hits across the `10`-pose stroke sweep & confirm `1,150 mm` total length still has `>= 120 mm` slack. |
| **8** | **`H-CPAP-3PH-EXT`** (`2×`, Top Manifold) | `450 mm` | Only vendor STEP stubs inside `00_ref_ws7040_cpap.sc` exist; the `3P Micro-Fit 3.0` WTW coupler + jumper to the co-mounted `WS7040` BLDC driver & inline **`3.3→5V` BSS138 shifter** shrink module aren't routed on `01_cpap_top_manifold`. | Low risk — confirm tie-down spot / clearance on `01_cpap_top_manifold` for the `3P Micro-Fit 3.0` WTW plug (`~11×17×30 mm`) and optional inline `BSS138` shifter (note: if `2× BSS138` shifters move onto the Central Spine HAT PCB in `eda/central_spine_hat/`, the top manifold stays even cleaner!). |
| **9** | **Toolhead Local Leads** (`×4`) | Stock short | `Wire_HQ_UMB_Flex` terminates cleanly at `Q1_Ref_Toolhead_PCB`, but the 3 short stock leads (`CHC XL`, `NTC`, `2510 Fan`) passing through the `14.0×10.6 mm` `WirePass` slot aren't swept. | Low risk (optional) — `WirePass` slot (`14.0×10.6 mm`) already has generous cross-section; keep `CHC XL` wires clocked `-135°` (`5.23 mm` thermal clearance to `2510` shroud). |

---

## 2. Already Fully Modeled & 0-Hit Verified in CAD (`14` Harnesses + `8` Tubes)
No changes needed on these — all lengths are already reconciled across `docs/quadrinator_wiring_allcad.html`, `docs/quadrinator_wiring_diagram.html`, `docs/LCSC_WIRE_HARNESS_RFQ.md`, and `docs/QUADRINATOR_BUILD_GUIDE.md`:

| Harness ID | Qty | Verified Cut Length | 3D CAD Bodies (`0` B-Rep Hits) |
|---|---:|---|---|
| **`H-Q-UMB`** | `4×` | `1,500 mm` | `Wire_HQ_UMB_Flex` + `UMB_Shelf` + `UMB_Drop` (`Ø5.6 mm`) |
| **`H-Q-STEP-XY`** | `8×` | `1,200 mm` | `Wire_HQ_MotX` + `MotY` + `ZFlexMove` + `ZFlexDrop` (`Ø4.0 mm`) |
| **`H-Q-STEP-E`** | `4×` | `1,080 mm` | `Wire_HQ_MotE_Top` + `MotE_Drop` (`Ø4.0 mm`) |
| **`H-QUAD-CAN`** | `4×` | `880 mm` | `Wire_CentralCAN_Q1..Q4` + `Wire_HQ_CAN` (`Ø4.6 mm`) |
| **`H-Q-STEP-ZE`** | `4×` | `720 mm` | `Wire_HQ_MotZE` (`Ø4.0 mm`) |
| **`H-QUAD-PWR`** | `4×` | `680 mm` | `Wire_CentralPWR_Q1..Q4` (`Ø7.4 mm`) + `Wire_HQ_PWR` (`Ø7.2 mm`) |
| **`H-USB-Q1`** | `1×` | `600 mm` (USB-A → RA USB-B) | `Wire_USB_Q1` (`Ø3.6 mm`) |
| **`H-Q-STEP-ZN`** | `4×` | `460 mm` | `Wire_HQ_MotZN` (`Ø4.0 mm`) |
| **`H-LC-CELL`** | `3×` | `420 mm` stock | `Wire_LC1_North`, `Wire_LC2_SW`, `Wire_LC3_SE` (`Ø2.6 mm`, `>= 62.8 mm` to AC) |
| **`H-AI-CAM`** | `1×` | `450 mm` min (`1.0 m` stock) | `Wire_USB_BedCam` (`Ø3.6 mm`, `282 mm` CAD path) |
| **`H-Q-FAN4010`** | `4×` | `100 mm` | `Wire_HQ_Fan4010` (`Ø2.6 mm`) |
| **`H-DC48/24-TRUNK`** | `2×` | `260 mm` ea | `Wire_DC48_Trunk` (`Ø7.6 mm`), `Wire_DC24_Trunk` (`Ø8.4 mm`) |
| **`H-AC-PSU48/24/BED`** | `3×` | `320 / 300 / 550 mm` | `Wire_AC_PSU48`, `Wire_AC_PSU24`, `Wire_AC_BedSSR`, `Wire_AC_BedRise`, `Wire_PE_BedBond` |
| **CPAP Hoses & PTFE** | `4×` + `4×` | `~550 mm` / `~750 mm` | `CPAP_Hose_Q1..Q4` (`Ø19.5 mm`) + `Toolhead_PTFE` (`Ø4.0 mm`) |

---

## 3. Handoff Close-Out Status (`Rev v0.7.6 R3-Final` — 100% RESOLVED IN MECHANICAL CAD!)
> **Closed by Mechanical CAD Agent (`Rev v0.7.6 R3-Final`, `2026-12-18`):** All P0/P1 items (`#1–#9`) are modeled in `cad/`, verified **`0` Q1 (`379` pairs) / `0` Full-4Q (`2,168` pairs) / `10/10` stroke (`3,870` pairs incl. full `EndstopY` `NEFlexPad` bridge) B-Rep hits**, **`87/87` tool-access PASS (`59.1%` 4-cable NE chase fill)**, **`30/30` monotonic WT STLs**, and **untruncated `0°..218°/260°` 3D STL door swing + `17°` lift-off (`>= 25°` doc) PASS**. Exact C2 centerline arc-lengths (`cad/v76_wiring_lengths.json`) are reported below & in `PROJECT_STATE.md` Section 1:

| Harness ID | Measured 3D CAD Centerline | Previous RFQ / Stock | Delta | Action Required in Electrical Chat |
|---|---:|---:|---:|---|
| **`H-AC-IN`** | **`251.1 mm`** (`210.9 mm` PE) | `280 mm` | `+28.9 mm` (tight) | **Bump cut to `320 mm`** (`+68.9 mm` slack for `6.3 mm` spades; East AC corridor `X >= 139 mm`, `>= 119 mm` from `ADS1220`, `+10.24 mm` air gap to `H-ESTOP-SSR` + 600V sleeve!) |
| **`H-ESTOP-SSR`** | **`698.8 mm`** (`540.9` + `157.9`) | `650 mm` | **`-48.8 mm` SHORT!** | **Bump LCSC RFQ to `820 mm`** (`+121.2 mm` slack; Q1 `HE0` → Q4 E-Stop `NC1` → Omron SSR South DC Pins 3&4, `+45.46 mm` from North AC Pins 1&2!) |
| **`H-ESTOP-P2`** | **`575.5 mm`** | `450 mm` | **`-125.5 mm` SHORT!** | **Bump LCSC RFQ to `680–700 mm`** (`+104.5–124.5 mm` slack; West LV corridor `X=-50` → `Spine_MicroFit2P_ESTOP`) |
| **`H-CALIB-USB`** | **`628.4 mm`** | `400 mm` | **`-228.4 mm` SHORT!** | **Bump to `0.75 m` (`750 mm`) or `1.0 m`** standard `29 mm`-pitch USB-A 3.0 panel bulkhead cable |
| **`H-Q-ENDSTOP` (X / Y)** | **`934.8` / `1,149.3 mm`** (`149.7/364.2` incl. `NEFlexPad` Y-bridge + `785.1` ZFlex) | `1,150 mm` | **`+215.2` (X) / `+0.7 mm` (Y — FAILS `>= 120 mm`!)** | **Bump LCSC RFQ `1,150 → 1,300 mm`** (`+150.7 mm` slack on Y; bump all `8×` or `4×` Y-axis; verified `0` hits across `10/10` stroke poses!) |
| **`H-Q1-AUX` (Bed NTC)** | **`340.6 mm`** | `600 mm` stock | **`+259.4 mm` — PASS** | Keep Keenovo stock `600 mm` (**North-East exit**: `+61.71 mm` from `AC_PSU48`, `+88.12 mm` from `AC_IN`, `+194.33 mm` from `AC_BedRise`, clearing `>= 50 mm` spec!) |
| **`H-DC24-CPAP` (N / S)** | **`1,384.9` / `1,449.4 mm`** | `1,600 mm` | **`+215.1 / +150.6 mm` — PASS** | Keep `1,600 mm` (tucked `100%` inside `276.30` Al shelf); top-shelf M5 P-clamps upgraded `3/8"` → **`1/2"` (`3225T15`)** for `~10.84 mm` 4-cable pack! |
| **`H-CPAP-PWM` (N / S)** | **`981.4 mm`** | `1,350 mm` | **`+368.6 mm` — PASS** | Keep `1,350 mm` (`Ø3.5 mm` split tube alongside `Ø5.0 mm` `H-DC24-CPAP`) |
| **`H-CPAP-3PH-EXT`** | **`23.8 mm`** deck span | `450 mm` | Ample — **PASS** | `25.5 mm` clear deck (`X=-46.5..-21.0`) fits `3P Micro-Fit` WTW; moving `2× BSS138` to Spine HAT PCB recommended! |
