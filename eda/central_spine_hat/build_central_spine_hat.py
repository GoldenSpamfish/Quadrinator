"""Quadrinator Central Spine RPi HAT PCB Generator & Multi-Physics Verifier.

Synced 1:1 with locked mechanical CAD (`cad/parts/00_ref_central_elec_deck.sc`,
`cad/build_v5_cots_refs.py`) and LCSC Harness RFQ (`docs/LCSC_WIRE_HARNESS_RFQ.md`):
  - Outline: 85.0 x 145.0 mm, R=3.0 mm corners, 4-Layer 2oz/1oz/1oz/2oz (`JLC_4L_7628_2OZ`)
  - Mounting: 4x M2.5 at (5,5), (80,5), (5,140), (80,140) + FID1..3 panel fiducials
  - J_RPI: B.Cu Adafruit 1979 (13.5 mm body / 16.04 mm mated stack) at (16.77, 81.63), rot=180 deg so
      Pin 1 (3V3)=(16.77, 81.63), Pin 2 (5V)=(14.23, 81.63), Pin 39=(16.77, 33.37), Pin 40=(14.23, 33.37)
  - Strict B.Cu RPi4 USB3/RJ45 0.2 mm Clearance Keepout: X=[12.0..68.0], Y=[2.0..31.0]
      (keepout_copper/tracks/vias/pads/footprints + no_tht_protrusion; 100% F.Cu north bay)
  - Max F.Cu Height: 14.5 mm below MIC-6 bed spider (8.71 mm Keystone 3517 + 3.81 mm Nano2 fuses)
  - Power: 48V XT60 (Pin1=GND, Pin2=+48V) -> 4x 7.5A Nano2 154x; 24V XT60 (Pin1=GND, Pin2=+24V) ->
      4x 15A 5x20mm ceramic (Keystone 3517) + F5 10A Nano2 CPAP + F10 3A Nano2 Buck
  - 24V EMI/Surge + 5.1V Buck: SMBJ28A TVS + C_X0 10uF + L_EMI_24 10uH + R_DAMP_24 0.47R 1W +
      C_DAMP_24 100uF 50V + TPS54560BDDA + B560C-13-F (60V 5A) -> +5V1 -> RPi GPIO
  - Precision Analog: AP2112K-3.3 -> ADS1220 24-bit SPI0 ADC + 3x 4P Micro-Fit 3.0 SMD LC1..3
      w/ 100 ohm filters, C0G 10nF diff + 2x 1nF CM caps, AGND star tie, PESD5V0S1BA ESD
  - Field Bus & Safety: 4x CAN_Q1..4, NUP2105LT1G, 120R split termination, ESTOP2 -> GPIO17,
      C_5V_HF7/8 +5V1 decoupling (CPAP 5V PWM driven from SKR Q1/Q3 SERVOS PE5 + inline BSS138 shifters per RFQ)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

VERIMENT_ROOT = Path(__file__).resolve().parents[3] / "VeriMent"  # beside this project, when it isn't installed
if VERIMENT_ROOT.is_dir() and str(VERIMENT_ROOT) not in sys.path:
    sys.path.insert(0, str(VERIMENT_ROOT))

from cad_adapters.kicad import (
    CustomDRCRule,
    NetClassSpec,
    PCBBuilder,
    RouteRule,
    SchematicBuilder,
    ZoneSpec,
)
from solvers.eda_kicad import run_live_ngspice_emi_suite
from solvers.pcb_em_si import (
    audit_pcb_high_speed,
    audit_pdn_impedance,
    plot_pcb_em_si_dashboard,
)
from solvers.pcb_extractor import extract_pcb_geometry
from solvers.pcb_physics import (
    audit_hv_clearance_creepage,
    plot_pcb_power_thermal_dashboard,
    solve_coupled_electro_thermal,
)


def build_central_spine_hat(
    out_dir: Path,
    *,
    export_renders: bool = True,
    export_manufacturing: bool = True,
) -> dict:
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()

    # ------------------------------------------------------------------
    # 1. Schematic & Design Rules
    # ------------------------------------------------------------------
    sch = SchematicBuilder(
        "central_spine_hat",
        title="Quadrinator Central Spine RPi HAT (Rev 1.1)",
        rev="1.1",
        company="Quadrinator Hardware",
        paper="A2",
        comments=[
            "85.0 x 145.0 mm 4L 2oz/1oz/1oz/2oz (JLC_4L_7628_2OZ) — Synced to 00_ref_central_elec_deck.sc",
            "J_RPI B.Cu Adafruit 1979 (16.04mm stack) @ (16.77, 81.63) rot=180; B.Cu USB3/RJ45 keepout X=[12..68], Y=[2..31] + Kapton pad",
            "XT60PW-M Pin 1 = GND (-), Pin 2 = +V (+); Nano2 154x + Keystone 3517 5x20mm <= 8.71 mm tall; 5569-06A2 South",
        ],
    )

    sch.add_netclass(NetClassSpec(
        "HV_48V", clearance=0.70, track_width=2.00, via_diameter=0.85, via_drill=0.45,
        patterns=["+48V_IN", "+48V_Q*"], priority=1,
    ))
    sch.add_netclass(NetClassSpec(
        "PWR_24V", clearance=0.30, track_width=2.20, via_diameter=0.85, via_drill=0.45,
        patterns=["+24V_IN", "+24V_Q*", "+24V_CPAP", "+24V_BUCK", "+24V_F10", "BUCK_SW", "BUCK_DAMP_MID"], priority=2,
    ))
    sch.add_netclass(NetClassSpec(
        "PWR_5V_3V3", clearance=0.18, track_width=1.00, via_diameter=0.65, via_drill=0.30,
        patterns=["+5V1", "+3V3_RPI", "+3V3_ANA", "GND", "AGND"], priority=3,
    ))
    sch.add_netclass(NetClassSpec(
        "CAN_DIFF", clearance=0.18, track_width=0.24, via_diameter=0.60, via_drill=0.30,
        diff_pair_width=0.24, diff_pair_gap=0.40,
        patterns=["CAN_H", "CAN_L", "CAN_L_SW", "CAN_SPLIT*"], priority=4,
    ))
    sch.design_rules.update({
        "min_clearance": 0.16,
        "min_copper_edge_clearance": 0.45,
        "min_hole_clearance": 0.25,
        "min_track_width": 0.16,
        "min_via_diameter": 0.50,
        "min_via_drill": 0.25,
    })
    sch.add_drc_rule(CustomDRCRule(
        "HV48V_to_LowVoltage_Clearance",
        "A.NetClass == 'HV_48V' && B.NetClass != 'HV_48V'",
        ["clearance (min 0.70mm)"],
    ))

    sch.add_section_box(15.24, 15.24, 147.32, 198.12, "RPi 4B 40P STACKING HEADER, ESTOP2 & Z-PROBE")
    sch.add_section_box(152.40, 15.24, 381.00, 142.24, "24V TVS/EMI + 5.10V 5A BUCK (TPS54560 + B560C) & OUTPUT FILTER BANK")
    sch.add_section_box(152.40, 147.32, 381.00, 264.16, "+3V3 ANALOG LDO, ADS1220 24-BIT ADC & C0G ANALOG FILTERS")
    sch.add_section_box(15.24, 203.20, 381.00, 299.72, "48V/24V XT60 INPUTS, NANO2 & 5x20MM FUSES & 4x MINI-FIT JR POWER")
    sch.add_section_box(15.24, 304.80, 560.00, 400.00, "3x LOAD CELL SUMMING/PESD5V0S1BA & 4x CAN BUS INTERCONNECTS")

    # ------------------------------------------------------------------
    # Section 1: 4x M2.5 Holes + 3x Fiducials + RPi4 Header + E-Stop + +5V1 HF Caps
    # ------------------------------------------------------------------
    for i, hx in enumerate([25.40, 45.72, 66.04, 86.36], start=1):
        ref = f"H{i}"
        sch.place("Mechanical:MountingHole_Pad", ref, "M2.5_Mount", "MountingHole:MountingHole_2.7mm_M2.5_Pad", hx, 25.40)
        sch.auto_stub_label(ref, "1", "GND", 3.81)
    for fi, fx in enumerate([106.68, 119.38, 132.08], start=1):
        sch.place("Mechanical:Fiducial", f"FID{fi}", f"FID_{fi}", "Fiducial:Fiducial_1mm_Mask2mm", fx, 25.40)

    sch.place(
        "Connector:Raspberry_Pi_4", "J_RPI", "RPi_4B_GPIO_40P",
        "Connector_PinSocket_2.54mm:PinSocket_2x20_P2.54mm_Vertical",
        68.58, 91.44, mpn="Adafruit_1979", desc="Adafruit 1979 Extra-Tall 13.5 mm 2x20 stacking socket (16.04 mm mated clearance over RPi4 USB3/RJ45)",
    )
    rpi_map = {
        "1": "+3V3_RPI", "17": "+3V3_RPI",
        "2": "+5V1", "4": "+5V1",
        "6": "GND", "9": "GND", "14": "GND", "20": "GND",
        "25": "GND", "30": "GND", "34": "GND", "39": "GND",
        "7": "LED_STAT",
        "11": "ESTOP_GPIO17",
        "19": "SPI0_MOSI", "21": "SPI0_MISO", "22": "ADC_DRDY",
        "23": "SPI0_SCLK", "24": "ADC_CS",
        "37": "Z_PROBE_RPI",
    }
    for pnum, net in rpi_map.items():
        sch.auto_stub_label("J_RPI", pnum, net, 7.62)
    sch.auto_nc_unused("J_RPI")

    # E-Stop Pole 2 -> GPIO17
    sch.place(
        "Connector_Generic_MountingPin:Conn_01x02_MountingPin", "J_ESTOP2", "ESTOP_NC2",
        "Connector_Molex:Molex_Micro-Fit_3.0_43045-0210_2x01-1MP_P3.00mm_Horizontal",
        33.02, 154.94, mpn="43045-0210", lcsc="C587560",
    )
    sch.auto_stub_label("J_ESTOP2", "1", "ESTOP_PAD", 5.08)
    sch.auto_stub_label("J_ESTOP2", "2", "GND", 5.08)
    sch.auto_stub_label("J_ESTOP2", "MP", "GND", 5.08)

    sch.place("Device:R", "R_ESTOP_S", "100R", "Resistor_SMD:R_0603_1608Metric", 58.42, 154.94, rot=90, mpn="0603WAF1000T5E", lcsc="C22775")
    sch.auto_stub_label("R_ESTOP_S", "1", "ESTOP_PAD", 3.81)
    sch.auto_stub_label("R_ESTOP_S", "2", "ESTOP_GPIO17", 3.81)
    sch.place("Device:R", "R_ESTOP_PU", "10k", "Resistor_SMD:R_0603_1608Metric", 81.28, 154.94, mpn="0603WAF1002T5E", lcsc="C25804")
    sch.auto_stub_label("R_ESTOP_PU", "1", "+3V3_RPI", 3.81)
    sch.auto_stub_label("R_ESTOP_PU", "2", "ESTOP_GPIO17", 3.81)
    sch.place("Device:C", "C_ESTOP", "100nF", "Capacitor_SMD:C_0603_1608Metric", 99.06, 154.94, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_ESTOP", "1", "ESTOP_GPIO17", 3.81)
    sch.auto_stub_label("C_ESTOP", "2", "GND", 3.81)
    sch.place("Device:D_TVS", "D_ESTOP", "PESD5V0S1BA", "Diode_SMD:D_SOD-323", 116.84, 154.94, rot=90, mpn="PESD5V0S1BA,115", lcsc="C19224")
    sch.auto_stub_label("D_ESTOP", "1", "ESTOP_PAD", 3.81)
    sch.auto_stub_label("D_ESTOP", "2", "GND", 3.81)

    # Local +5V1 HF decoupling along West pocket (CPAP PWM driven from SKR SERVOS PE5)
    for hfi, sx, sy in [(7, 27.94, 180.34), (8, 81.28, 180.34)]:
        ccp = f"C_5V_HF{hfi}"
        sch.place("Device:C", ccp, "100nF", "Capacitor_SMD:C_0603_1608Metric", sx, sy, mpn="CC0603KRX7R9BB104", lcsc="C14663")
        sch.auto_stub_label(ccp, "1", "+5V1", 3.81)
        sch.auto_stub_label(ccp, "2", "GND", 3.81)

    sch.place("Device:R", "R_LED_STAT", "1k", "Resistor_SMD:R_0603_1608Metric", 116.84, 129.54, rot=90, mpn="0603WAF1001T5E", lcsc="C21190")
    sch.auto_stub_label("R_LED_STAT", "1", "LED_STAT", 3.81)
    sch.auto_stub_label("R_LED_STAT", "2", "LED_STAT_A", 3.81)
    sch.place("Device:LED", "D_STAT", "LED_GRN", "LED_SMD:LED_0603_1608Metric", 134.62, 129.54, mpn="19-217/GHC-YR1S2/3T", lcsc="C72043")
    sch.auto_stub_label("D_STAT", "1", "GND", 3.81)
    sch.auto_stub_label("D_STAT", "2", "LED_STAT_A", 3.81)

    # ------------------------------------------------------------------
    # Section 2: 24V TVS/EMI + 5.10V 5A Buck + RC Damper
    # ------------------------------------------------------------------
    sch.place(
        "Regulator_Switching:TPS54560BDDA", "U_BUCK", "TPS54560BDDA",
        "Package_SO:HSOP-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.1mm",
        243.84, 60.96, mpn="TPS54560BDDAR", lcsc="C1850354",
        desc="24V->5.10V 5A high-efficiency buck for RPi 4B",
    )
    sch.place("Device:D_Zener", "D_TVS_24", "SMBJ28A", "Diode_SMD:D_SMB", 157.48, 33.02, mpn="SMBJ28A", lcsc="C113997")
    sch.auto_stub_label("D_TVS_24", "1", "+24V_F10", 3.81)
    sch.auto_stub_label("D_TVS_24", "2", "GND", 3.81)
    sch.place("Device:C", "C_X0", "10uF_50V", "Capacitor_SMD:C_1206_3216Metric", 172.72, 20.32, mpn="CL31A106KBHNNNE", lcsc="C13585")
    sch.auto_stub_label("C_X0", "1", "+24V_F10", 3.81)
    sch.auto_stub_label("C_X0", "2", "GND", 3.81)
    sch.place("Device:L", "L_EMI_24", "10uH_5.5A", "Inductor_SMD:L_Bourns_SRR1260", 175.26, 35.56, mpn="SRR1260-100M", lcsc="C3221699")
    sch.auto_stub_label("L_EMI_24", "1", "+24V_F10", 3.81)
    sch.auto_stub_label("L_EMI_24", "2", "+24V_BUCK", 3.81)
    sch.add_pwr("PWR_FLAG", *sch.auto_stub_label("U_BUCK", "2", "+24V_BUCK", 5.08))

    sch.place("Device:R", "R_DAMP_24", "0.47R_1W", "Resistor_SMD:R_2512_6332Metric", 162.56, 53.34, mpn="RL2512FK-070R47L", lcsc="C876481")
    sch.auto_stub_label("R_DAMP_24", "1", "+24V_BUCK", 3.81)
    sch.auto_stub_label("R_DAMP_24", "2", "BUCK_DAMP_MID", 3.81)
    sch.place("Device:C_Polarized", "C_DAMP_24", "100uF_50V", "Capacitor_SMD:CP_Elec_8x10.5", 162.56, 71.12, mpn="50SGV100M8X10.5", lcsc="C700843")
    sch.auto_stub_label("C_DAMP_24", "1", "BUCK_DAMP_MID", 3.81)
    sch.auto_stub_label("C_DAMP_24", "2", "GND", 3.81)

    sch.place("Device:C", "C_IN1", "10uF_50V", "Capacitor_SMD:C_1206_3216Metric", 187.96, 58.42, mpn="CL31A106KBHNNNE", lcsc="C13585")
    sch.auto_stub_label("C_IN1", "1", "+24V_BUCK", 3.81)
    sch.auto_stub_label("C_IN1", "2", "GND", 3.81)
    sch.place("Device:C", "C_IN2", "100nF_50V", "Capacitor_SMD:C_0603_1608Metric", 205.74, 58.42, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_IN2", "1", "+24V_BUCK", 3.81)
    sch.auto_stub_label("C_IN2", "2", "GND", 3.81)

    sch.place("Device:R", "R_EN_T", "330k", "Resistor_SMD:R_0603_1608Metric", 167.64, 88.90, mpn="0603WAF3303T5E", lcsc="C23137")
    sch.auto_stub_label("R_EN_T", "1", "+24V_BUCK", 3.81)
    sch.auto_stub_label("R_EN_T", "2", "BUCK_EN", 3.81)
    sch.place("Device:R", "R_EN_B", "33k", "Resistor_SMD:R_0603_1608Metric", 187.96, 88.90, mpn="0603WAF3302T5E", lcsc="C4216")
    sch.auto_stub_label("R_EN_B", "1", "BUCK_EN", 3.81)
    sch.auto_stub_label("R_EN_B", "2", "GND", 3.81)
    sch.auto_stub_label("U_BUCK", "3", "BUCK_EN", 5.08)

    sch.place("Device:R", "R_RT", "180k", "Resistor_SMD:R_0603_1608Metric", 205.74, 88.90, mpn="0603WAF1803T5E", lcsc="C22827")
    sch.auto_stub_label("R_RT", "1", "BUCK_RT", 3.81)
    sch.auto_stub_label("R_RT", "2", "GND", 3.81)
    sch.auto_stub_label("U_BUCK", "4", "BUCK_RT", 5.08)

    sch.place("Device:R", "R_COMP", "22k", "Resistor_SMD:R_0603_1608Metric", 223.52, 88.90, mpn="0603WAF2202T5E", lcsc="C31850")
    sch.auto_stub_label("R_COMP", "1", "BUCK_COMP", 3.81)
    sch.auto_stub_label("R_COMP", "2", "BUCK_COMP_M", 3.81)
    sch.place("Device:C", "C_COMP", "2.2nF", "Capacitor_SMD:C_0603_1608Metric", 243.84, 88.90, mpn="0603B222K500NT", lcsc="C1604")
    sch.auto_stub_label("C_COMP", "1", "BUCK_COMP_M", 3.81)
    sch.auto_stub_label("C_COMP", "2", "GND", 3.81)
    sch.auto_stub_label("U_BUCK", "6", "BUCK_COMP", 5.08)

    sch.auto_stub_label("U_BUCK", "7", "GND", 5.08)
    sch.auto_stub_label("U_BUCK", "9", "GND", 5.08)
    sch.auto_stub_label("U_BUCK", "1", "BUCK_BOOT", 5.08)
    sch.auto_stub_label("U_BUCK", "8", "BUCK_SW", 5.08)
    sch.place("Device:C", "C_BOOT", "100nF", "Capacitor_SMD:C_0603_1608Metric", 274.32, 33.02, rot=90, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_BOOT", "1", "BUCK_BOOT", 3.81)
    sch.auto_stub_label("C_BOOT", "2", "BUCK_SW", 3.81)

    sch.place("Device:D_Schottky", "D_CATCH", "B560C_5A_60V", "Diode_SMD:D_SMC", 274.32, 58.42, mpn="B560C-13-F", lcsc="C85100")
    sch.auto_stub_label("D_CATCH", "1", "BUCK_SW", 3.81)
    sch.auto_stub_label("D_CATCH", "2", "GND", 3.81)

    sch.place("Device:L", "L_BUCK", "10uH_5.5A", "Inductor_SMD:L_Bourns_SRR1260", 304.80, 58.42, rot=90, mpn="SRR1260-100M", lcsc="C3221699")
    sch.auto_stub_label("L_BUCK", "1", "BUCK_SW", 3.81)
    sch.auto_stub_label("L_BUCK", "2", "+5V1", 3.81)

    sch.place("Device:R", "R_FB1", "54.9k_1%", "Resistor_SMD:R_0603_1608Metric", 335.28, 58.42, mpn="0603WAF5492T5E", lcsc="C23077")
    sch.auto_stub_label("R_FB1", "1", "+5V1", 3.81)
    sch.auto_stub_label("R_FB1", "2", "BUCK_FB", 3.81)
    sch.place("Device:R", "R_FB2", "10.2k_1%", "Resistor_SMD:R_0603_1608Metric", 355.60, 58.42, mpn="0603WAF1022T5E", lcsc="C22772")
    sch.auto_stub_label("R_FB2", "1", "BUCK_FB", 3.81)
    sch.auto_stub_label("R_FB2", "2", "GND", 3.81)
    sch.auto_stub_label("U_BUCK", "5", "BUCK_FB", 5.08)

    sch.place("Device:C_Polarized", "C_BULK_5V", "220uF_35V", "Capacitor_SMD:CP_Elec_8x10.5", 274.32, 114.30, mpn="RVT1V221M0810", lcsc="C72498")
    sch.auto_stub_label("C_BULK_5V", "1", "+5V1", 3.81)
    sch.auto_stub_label("C_BULK_5V", "2", "GND", 3.81)
    for idx, (cx, cap_val, fp, mpn, lcsc) in enumerate([
        (304.80, "22uF_25V", "Capacitor_SMD:C_1206_3216Metric", "CL31A226KAHNNNE", "C12891"),
        (332.74, "22uF_25V", "Capacitor_SMD:C_1206_3216Metric", "CL31A226KAHNNNE", "C12891"),
        (360.68, "100nF_50V", "Capacitor_SMD:C_0603_1608Metric", "CC0603KRX7R9BB104", "C14663"),
    ], start=1):
        ref = f"C_OUT{idx}"
        sch.place("Device:C", ref, cap_val, fp, cx, 114.30, mpn=mpn, lcsc=lcsc)
        sch.auto_stub_label(ref, "1", "+5V1", 3.81)
        sch.auto_stub_label(ref, "2", "GND", 3.81)
    for hfi, (hx_s, hy_s, hval, hmpn, hlcsc) in enumerate([
        (264.16, 134.62, "1uF", "CL10A105KO8NNNC", "C1592"),
        (284.48, 134.62, "1uF", "CL10A105KO8NNNC", "C1592"),
        (304.80, 134.62, "1uF", "CL10A105KO8NNNC", "C1592"),
        (325.12, 134.62, "1uF", "CL10A105KO8NNNC", "C1592"),
        (345.44, 134.62, "100nF", "CC0603KRX7R9BB104", "C14663"),
        (365.76, 134.62, "100nF", "CC0603KRX7R9BB104", "C14663"),
    ], start=1):
        href = f"C_5V_HF{hfi}"
        sch.place("Device:C", href, hval, "Capacitor_SMD:C_0603_1608Metric", hx_s, hy_s, mpn=hmpn, lcsc=hlcsc)
        sch.auto_stub_label(href, "1", "+5V1", 3.81)
        sch.auto_stub_label(href, "2", "GND", 3.81)

    # ------------------------------------------------------------------
    # Section 3: Analog LDO + ADS1220 24-bit ADC + C0G Diff/CM Filters
    # ------------------------------------------------------------------
    sch.place("Regulator_Linear:AP2112K-3.3", "U_LDO", "AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5", 215.90, 175.26, mpn="AP2112K-3.3TRG1", lcsc="C51118")
    sch.auto_stub_label("U_LDO", "1", "+5V1", 5.08)
    sch.auto_stub_label("U_LDO", "3", "+5V1", 5.08)
    sch.add_pwr("PWR_FLAG", *sch.auto_stub_label("U_LDO", "2", "AGND", 5.08))
    sch.auto_stub_label("U_LDO", "5", "+3V3_ANA", 5.08)
    sch.auto_nc_unused("U_LDO")

    sch.place("Device:R", "R_AGND_TIE", "0R_StarTie", "Resistor_SMD:R_0805_2012Metric", 167.64, 175.26, mpn="RC0805JR-070RL", lcsc="C96345")
    sch.auto_stub_label("R_AGND_TIE", "1", "AGND", 3.81)
    sch.auto_stub_label("R_AGND_TIE", "2", "GND", 3.81)
    sch.place("Device:C", "C_LDO_IN", "1uF", "Capacitor_SMD:C_0603_1608Metric", 167.64, 213.36, mpn="CL10A105KO8NNNC", lcsc="C1592")
    sch.auto_stub_label("C_LDO_IN", "1", "+5V1", 3.81)
    sch.auto_stub_label("C_LDO_IN", "2", "GND", 3.81)
    sch.place("Device:C", "C_LDO_OUT", "10uF_50V", "Capacitor_SMD:C_1206_3216Metric", 187.96, 213.36, mpn="CL31A106KBHNNNE", lcsc="C13585")
    sch.auto_stub_label("C_LDO_OUT", "1", "+3V3_ANA", 3.81)
    sch.auto_stub_label("C_LDO_OUT", "2", "AGND", 3.81)
    sch.place("Device:C", "C_AVDD_HF", "100nF", "Capacitor_SMD:C_0603_1608Metric", 254.00, 218.44, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_AVDD_HF", "1", "+3V3_ANA", 3.81)
    sch.auto_stub_label("C_AVDD_HF", "2", "AGND", 3.81)

    sch.place("Analog_ADC:ADS1220xPW", "U_ADC", "ADS1220IPWR", "Package_SO:TSSOP-16_4.4x5mm_P0.65mm", 304.80, 177.80, mpn="ADS1220IPWR", lcsc="C48263")
    adc_map = {
        "1": "SPI0_SCLK", "2": "ADC_CS", "3": "GND", "4": "GND", "5": "AGND",
        "6": "AGND", "7": "AGND", "8": "AGND", "9": "+3V3_ANA",
        "10": "LC_SIG_N", "11": "LC_SIG_P",
        "12": "+3V3_ANA", "13": "+3V3_RPI",
        "14": "ADC_DRDY", "15": "SPI0_MISO", "16": "SPI0_MOSI",
    }
    for pnum, net in adc_map.items():
        sch.auto_stub_label("U_ADC", pnum, net, 5.08)

    sch.place("Device:C", "C_AVDD", "100nF", "Capacitor_SMD:C_0603_1608Metric", 274.32, 218.44, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_AVDD", "1", "+3V3_ANA", 3.81)
    sch.auto_stub_label("C_AVDD", "2", "AGND", 3.81)
    sch.place("Device:C", "C_DVDD", "100nF", "Capacitor_SMD:C_0603_1608Metric", 294.64, 218.44, mpn="CC0603KRX7R9BB104", lcsc="C14663")
    sch.auto_stub_label("C_DVDD", "1", "+3V3_RPI", 3.81)
    sch.auto_stub_label("C_DVDD", "2", "GND", 3.81)
    sch.place("Device:C", "C_ADC_DIFF", "10nF_C0G", "Capacitor_SMD:C_0603_1608Metric", 314.96, 218.44, mpn="C0603X103F3GACAUTO", lcsc="C3863450")
    sch.auto_stub_label("C_ADC_DIFF", "1", "LC_SIG_P", 3.81)
    sch.auto_stub_label("C_ADC_DIFF", "2", "LC_SIG_N", 3.81)
    sch.place("Device:C", "C_ADC_CM_P", "1nF_C0G", "Capacitor_SMD:C_0603_1608Metric", 335.28, 241.30, mpn="C0603C102J5GAC7867", lcsc="C140950")
    sch.auto_stub_label("C_ADC_CM_P", "1", "LC_SIG_P", 3.81)
    sch.auto_stub_label("C_ADC_CM_P", "2", "AGND", 3.81)
    sch.place("Device:C", "C_ADC_CM_N", "1nF_C0G", "Capacitor_SMD:C_0603_1608Metric", 355.60, 241.30, mpn="C0603C102J5GAC7867", lcsc="C140950")
    sch.auto_stub_label("C_ADC_CM_N", "1", "LC_SIG_N", 3.81)
    sch.auto_stub_label("C_ADC_CM_N", "2", "AGND", 3.81)

    sch.place("Device:R", "R_AA_P", "1k", "Resistor_SMD:R_0603_1608Metric", 335.28, 218.44, mpn="0603WAF1001T5E", lcsc="C21190")
    sch.auto_stub_label("R_AA_P", "1", "LC_SUM_P", 3.81)
    sch.auto_stub_label("R_AA_P", "2", "LC_SIG_P", 3.81)
    sch.place("Device:R", "R_AA_N", "1k", "Resistor_SMD:R_0603_1608Metric", 355.60, 218.44, mpn="0603WAF1001T5E", lcsc="C21190")
    sch.auto_stub_label("R_AA_N", "1", "LC_SUM_N", 3.81)
    sch.auto_stub_label("R_AA_N", "2", "LC_SIG_N", 3.81)

    # ------------------------------------------------------------------
    # Section 4: 3x Load Cell + 4x CAN Connectors
    # ------------------------------------------------------------------
    for lc_i, lx in enumerate([35.56, 86.36, 137.16], start=1):
        jref = f"J_LC{lc_i}"
        sch.place(
            "Connector_Generic_MountingPin:Conn_02x02_Odd_Even_MountingPin", jref, f"TAL220B_LC{lc_i}",
            "Connector_Molex:Molex_Micro-Fit_3.0_43045-0410_2x02-1MP_P3.00mm_Horizontal",
            lx, 327.66, mpn="43045-0410", lcsc="C17648102",
        )
        sch.auto_stub_label(jref, "1", "+3V3_ANA", 3.81)
        sch.auto_stub_label(jref, "2", "AGND", 3.81)
        sch.auto_stub_label(jref, "3", f"LC{lc_i}_SN", 3.81)
        sch.auto_stub_label(jref, "4", f"LC{lc_i}_SP", 3.81)
        sch.auto_stub_label(jref, "MP", "GND", 3.81)

        sch.place("Device:R", f"R_LCS{lc_i}N", "100R", "Resistor_SMD:R_0603_1608Metric", lx - 7.62, 353.06, mpn="0603WAF1000T5E", lcsc="C22775")
        sch.auto_stub_label(f"R_LCS{lc_i}N", "1", f"LC{lc_i}_SN", 3.81)
        sch.auto_stub_label(f"R_LCS{lc_i}N", "2", "LC_SUM_N", 3.81)
        sch.place("Device:R", f"R_LCS{lc_i}P", "100R", "Resistor_SMD:R_0603_1608Metric", lx + 12.70, 353.06, mpn="0603WAF1000T5E", lcsc="C22775")
        sch.auto_stub_label(f"R_LCS{lc_i}P", "1", f"LC{lc_i}_SP", 3.81)
        sch.auto_stub_label(f"R_LCS{lc_i}P", "2", "LC_SUM_P", 3.81)
        sch.place("Device:D_TVS", f"D_LC{lc_i}N", "PESD5V0S1BA", "Diode_SMD:D_SOD-323", lx - 7.62, 381.00, mpn="PESD5V0S1BA,115", lcsc="C19224")
        sch.auto_stub_label(f"D_LC{lc_i}N", "1", f"LC{lc_i}_SN", 3.81)
        sch.auto_stub_label(f"D_LC{lc_i}N", "2", "AGND", 3.81)
        sch.place("Device:D_TVS", f"D_LC{lc_i}P", "PESD5V0S1BA", "Diode_SMD:D_SOD-323", lx + 12.70, 381.00, mpn="PESD5V0S1BA,115", lcsc="C19224")
        sch.auto_stub_label(f"D_LC{lc_i}P", "1", f"LC{lc_i}_SP", 3.81)
        sch.auto_stub_label(f"D_LC{lc_i}P", "2", "AGND", 3.81)

    for qi, qx in enumerate([198.12, 236.22, 274.32, 312.42], start=1):
        cref = f"J_CAN_Q{qi}"
        sch.place(
            "Connector_Generic:Conn_02x02_Top_Bottom", cref, f"CAN_ZPROBE_Q{qi}",
            "Connector_Molex:Molex_Micro-Fit_3.0_43045-0400_2x02_P3.00mm_Horizontal",
            qx, 327.66, mpn="43045-0400", lcsc="C122413",
        )
        sch.auto_stub_label(cref, "1", "CAN_H", 3.81)
        sch.auto_stub_label(cref, "2", "CAN_L", 3.81)
        sch.auto_stub_label(cref, "3", f"Z_PROBE_Q{qi}", 3.81)
        sch.auto_stub_label(cref, "4", "GND", 3.81)
        r_zp = f"R_ZP{qi}"
        sch.place("Device:R", r_zp, "1k_Iso", "Resistor_SMD:R_0603_1608Metric", qx, 355.60, mpn="0603WAF1001T5E", lcsc="C21190")
        sch.auto_stub_label(r_zp, "1", f"Z_PROBE_Q{qi}", 3.81)
        sch.auto_stub_label(r_zp, "2", "Z_PROBE_RPI", 3.81)

    sch.place("Device:R", "R_ZP_PU", "10k", "Resistor_SMD:R_0603_1608Metric", 198.12, 383.54, mpn="0603WAF1002T5E", lcsc="C25804")
    sch.auto_stub_label("R_ZP_PU", "1", "+3V3_RPI", 3.81)
    sch.auto_stub_label("R_ZP_PU", "2", "Z_PROBE_RPI", 3.81)
    sch.place("Device:D_TVS", "D_ZP_ESD", "PESD5V0S1BA", "Diode_SMD:D_SOD-323", 236.22, 383.54, mpn="PESD5V0S1BA,115", lcsc="C19224")
    sch.auto_stub_label("D_ZP_ESD", "1", "Z_PROBE_RPI", 3.81)
    sch.auto_stub_label("D_ZP_ESD", "2", "GND", 3.81)

    sch.place("Power_Protection:NUP2105L", "D_CAN_ESD", "NUP2105LT1G", "Package_TO_SOT_SMD:SOT-23", 365.76, 330.20, mpn="NUP2105LT1G", lcsc="C2890118")
    sch.auto_stub_label("D_CAN_ESD", "1", "CAN_H", 3.81)
    sch.auto_stub_label("D_CAN_ESD", "2", "CAN_L", 3.81)
    sch.auto_stub_label("D_CAN_ESD", "3", "GND", 3.81)

    sch.place("Device:R", "R_CAN_H", "60.4R_1%", "Resistor_SMD:R_0603_1608Metric", 406.40, 327.66, mpn="0603WAF60R4T5E", lcsc="C23090")
    sch.auto_stub_label("R_CAN_H", "1", "CAN_H", 3.81)
    sch.auto_stub_label("R_CAN_H", "2", "CAN_SPLIT", 3.81)
    sch.place("Device:R", "R_CAN_L", "60.4R_1%", "Resistor_SMD:R_0603_1608Metric", 436.88, 327.66, mpn="0603WAF60R4T5E", lcsc="C23090")
    sch.auto_stub_label("R_CAN_L", "1", "CAN_SPLIT", 3.81)
    sch.auto_stub_label("R_CAN_L", "2", "CAN_L_SW", 3.81)
    sch.place("Device:C", "C_CAN_SPLIT", "4.7nF_50V", "Capacitor_SMD:C_0603_1608Metric", 406.40, 360.68, mpn="CL10B472KB8NNNC", lcsc="C1621")
    sch.auto_stub_label("C_CAN_SPLIT", "1", "CAN_SPLIT", 3.81)
    sch.auto_stub_label("C_CAN_SPLIT", "2", "GND", 3.81)
    sch.place("Connector_Generic:Conn_01x02", "JP_CAN_TERM", "120R_TERM", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", 441.96, 360.68, mpn="PH1x02_2.54", lcsc="")
    sch.auto_stub_label("JP_CAN_TERM", "1", "CAN_L_SW", 3.81)
    sch.auto_stub_label("JP_CAN_TERM", "2", "CAN_L", 3.81)

    # ------------------------------------------------------------------
    # Section 5: XT60 Inputs, Low-Profile 125-250V Fuses & 4x Mini-Fit Jr Power
    # ------------------------------------------------------------------
    sch.place("Connector_Generic:Conn_01x02", "J_48V_IN", "XT60PW_48V_IN", "Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal", 35.56, 226.06, mpn="XT60PW-M", lcsc="C98732")
    sch.auto_stub_label("J_48V_IN", "1", "GND", 3.81)
    sch.add_pwr("PWR_FLAG", *sch.auto_stub_label("J_48V_IN", "2", "+48V_IN", 3.81))

    sch.place("Connector_Generic:Conn_01x02", "J_24V_IN", "XT60PW_24V_IN", "Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal", 35.56, 251.46, mpn="XT60PW-M", lcsc="C98732")
    sch.auto_stub_label("J_24V_IN", "1", "GND", 3.81)
    sch.add_pwr("PWR_FLAG", *sch.auto_stub_label("J_24V_IN", "2", "+24V_IN", 3.81))

    # F1..F5, F10 on Nano2 154x (125V SMD field-replaceable, 3.81 mm tall); F6..F9 on Keystone 3517 + 5x20mm 15A 250V ceramic (8.71 mm tall)
    nano2_fp = "Fuse:Fuseholder_Littelfuse_Nano2_154x"
    k3517_fp = "Fuse:Fuseholder_Clip-5x20mm_Keystone_3517_Inline_P23.11x6.76mm_D1.70mm_Horizontal"
    fuse_specs = [
        ("F1", "7A_Nano2_48V_Q1", "+48V_IN", "+48V_Q1", nano2_fp, "0154007.DR", "C206918"),
        ("F2", "7A_Nano2_48V_Q2", "+48V_IN", "+48V_Q2", nano2_fp, "0154007.DR", "C206918"),
        ("F3", "7A_Nano2_48V_Q3", "+48V_IN", "+48V_Q3", nano2_fp, "0154007.DR", "C206918"),
        ("F4", "7A_Nano2_48V_Q4", "+48V_IN", "+48V_Q4", nano2_fp, "0154007.DR", "C206918"),
        ("F5", "10A_Nano2_CPAP", "+24V_IN", "+24V_CPAP", nano2_fp, "0154010.DR", "C206921"),
        ("F6", "15A_5x20_24V_Q1", "+24V_IN", "+24V_Q1", k3517_fp, "Keystone_3517 + 0216015.MXP", ""),
        ("F7", "15A_5x20_24V_Q2", "+24V_IN", "+24V_Q2", k3517_fp, "Keystone_3517 + 0216015.MXP", ""),
        ("F8", "15A_5x20_24V_Q3", "+24V_IN", "+24V_Q3", k3517_fp, "Keystone_3517 + 0216015.MXP", ""),
        ("F9", "15A_5x20_24V_Q4", "+24V_IN", "+24V_Q4", k3517_fp, "Keystone_3517 + 0216015.MXP", ""),
        ("F10", "3A_Nano2_BUCK", "+24V_IN", "+24V_F10", nano2_fp, "0154003.DR", "C206912"),
    ]
    for idx, (fref, fval, net_in, net_out, fp_fuse, fmpn, flcsc) in enumerate(fuse_specs):
        row = idx // 5
        col = idx % 5
        sch.place("Device:Fuse", fref, fval, fp_fuse, 66.04 + col * 20.32, 223.52 + row * 27.94, mpn=fmpn, lcsc=flcsc)
        sch.auto_stub_label(fref, "1", net_in, 3.81)
        sch.auto_stub_label(fref, "2", net_out, 3.81)

    for cname, cy in [("J_CPAP_N", 274.32), ("J_CPAP_S", 289.56)]:
        sch.place("Connector_Generic:Conn_01x02", cname, "MiniFit_2P_CPAP24V", "Connector_Molex:Molex_Mini-Fit_Jr_5569-02A2_2x01_P4.20mm_Horizontal", 35.56, cy, mpn="39-30-1020", lcsc="C240832")
        sch.auto_stub_label(cname, "1", "+24V_CPAP", 3.81)
        sch.auto_stub_label(cname, "2", "GND", 3.81)

    for qi, qx in enumerate([198.12, 241.30, 284.48, 327.66], start=1):
        jref = f"J_PWR_Q{qi}"
        sch.place("Connector_Generic:Conn_02x03_Top_Bottom", jref, f"MiniFit_6P_Q{qi}", "Connector_Molex:Molex_Mini-Fit_Jr_5569-06A2_2x03_P4.20mm_Horizontal", qx, 266.70, mpn="39-30-1060", lcsc="C114098")
        sch.auto_stub_label(jref, "1", f"+48V_Q{qi}", 3.81)
        sch.auto_stub_label(jref, "2", "GND", 3.81)
        sch.auto_stub_label(jref, "3", f"+24V_Q{qi}", 3.81)
        sch.auto_stub_label(jref, "4", f"+24V_Q{qi}", 3.81)
        sch.auto_stub_label(jref, "5", "GND", 3.81)
        sch.auto_stub_label(jref, "6", "GND", 3.81)

    pre_erc = sch.pre_erc_check()
    assert not pre_erc, f"Central Spine HAT pre-ERC failed: {pre_erc}"

    # ------------------------------------------------------------------
    # 2. PCB Layout (`85.0 x 145.0 mm`, JLC_4L_7628_2OZ)
    # ------------------------------------------------------------------
    pcb = PCBBuilder(
        "central_spine_hat", 85.0, 145.0, corner_r_mm=3.0,
        stackup="JLC_4L_7628_2OZ",
        routable_layers=["F.Cu", "B.Cu"],
        grid_mm=0.25,
        max_height_f_mm=14.5,
    )

    # 4x M2.5 Standoff Holes + 3x Panel Fiducials (all outside B.Cu keepout!)
    pcb.place("H1", 5.0, 5.0, 0.0)
    pcb.place("H2", 80.0, 5.0, 0.0)
    pcb.place("H3", 5.0, 140.0, 0.0)
    pcb.place("H4", 80.0, 140.0, 0.0)
    pcb.place("FID1", 3.2, 42.0, 0.0)
    pcb.place("FID2", 77.0, 14.0, 0.0)
    pcb.place("FID3", 3.2, 133.0, 0.0)

    # B.Cu RPi 4B 40-Pin GPIO Header
    pcb.place("J_RPI", 16.77, 81.63, 180.0, side="B")

    # Strict RPi4 USB3/RJ45 Keepout on B.Cu: X=[12.0..68.0], Y=[2.0..31.0] (ZERO B.Cu copper, tracks, vias, pads, or THT!)
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="",
        poly_mm=[(12.0, 2.0), (68.0, 2.0), (68.0, 31.0), (12.0, 31.0)],
        is_keepout=True, keepout_copper=True, keepout_tracks=True,
        keepout_vias=True, keepout_pads=True, keepout_footprints=True, no_tht_protrusion=True,
    ))

    # North SMD-Only Bay (100% F.Cu routed)
    pcb.place("J_ESTOP2", 13.5, 14.5, 90.0)
    pcb.place("J_LC1", 28.0, 13.5, 0.0)
    pcb.place("J_LC2", 44.0, 13.5, 0.0)
    pcb.place("J_LC3", 60.0, 13.5, 0.0)

    # East Perimeter: 4x CAN + 2x XT60PW-M Inputs
    pcb.place("J_CAN_Q1", 75.0, 33.0, 270.0)
    pcb.place("J_CAN_Q2", 75.0, 46.0, 270.0)
    pcb.place("J_CAN_Q3", 75.0, 59.0, 270.0)
    pcb.place("J_CAN_Q4", 75.0, 72.0, 270.0)
    pcb.place("J_48V_IN", 67.8, 86.5, 270.0)
    pcb.place("J_24V_IN", 67.8, 105.0, 270.0)

    # West Perimeter: Dual CPAP 24V
    pcb.place("J_CPAP_N", 14.5, 98.0, 90.0)
    pcb.place("J_CPAP_S", 14.5, 112.0, 90.0)

    # West Pocket above J_CPAP_N: Local +5V1 HF decoupling (CPAP PWM via SKR Q1/Q3 PE5)
    pcb.place("C_5V_HF7", 9.6, 81.0, 270.0)
    pcb.place("C_5V_HF8", 9.6, 88.0, 270.0)

    # West Alley (X=6.5, outside X=[12..68]): E-Stop RC + ESD; East of J_RPI: Status LED
    pcb.place("R_ESTOP_S", 6.5, 23.0, 0.0)
    pcb.place("R_ESTOP_PU", 6.5, 26.0, 0.0)
    pcb.place("C_ESTOP", 6.5, 29.0, 0.0)
    pcb.place("D_ESTOP", 6.5, 32.0, 0.0)
    pcb.place("R_LED_STAT", 20.4, 74.6, 270.0)
    pcb.place("D_STAT", 20.4, 77.8, 90.0)

    # Load Cell Filters in North F.Cu Bay (zero vias/B.Cu inside Y=[2..31], X=[12..68]!)
    for idx, x0 in enumerate([28.0, 44.0, 60.0], start=1):
        pcb.place(f"D_LC{idx}N", x0 - 2.2, 20.5, 0.0)
        pcb.place(f"D_LC{idx}P", x0 + 2.2, 20.5, 180.0)
        pcb.place(f"R_LCS{idx}N", x0 - 2.6, 24.8, 270.0)
        pcb.place(f"R_LCS{idx}P", x0 + 2.6, 24.8, 270.0)

    # Analog Bay shifted strictly South of Y=31.0 (Y=32.5..43.0)
    pcb.place("U_LDO", 26.0, 35.5, 0.0)
    pcb.place("C_LDO_IN", 22.0, 33.5, 90.0)
    pcb.place("C_LDO_OUT", 22.0, 38.0, 90.0)
    pcb.place("R_AGND_TIE", 27.0, 39.5, 0.0)
    pcb.place("R_AA_N", 32.5, 34.8, 0.0)
    pcb.place("R_AA_P", 32.5, 37.4, 0.0)
    pcb.place("C_ADC_CM_N", 35.2, 34.4, 270.0)
    pcb.place("C_ADC_CM_P", 35.2, 38.2, 270.0)
    pcb.place("C_ADC_DIFF", 37.4, 35.6, 90.0)
    pcb.place("U_ADC", 43.5, 36.5, 180.0)
    pcb.place("C_AVDD", 42.5, 41.8, 0.0)
    pcb.place("C_AVDD_HF", 46.5, 41.8, 0.0)
    pcb.place("C_DVDD", 51.4, 38.5, 90.0)

    # CAN Termination & Z_PROBE Resistors: strictly East of X=68.0 or South of Y=31.0!
    pcb.place("R_ZP1", 68.8, 33.0, 180.0)
    pcb.place("R_ZP2", 68.8, 46.0, 180.0)
    pcb.place("R_ZP3", 68.8, 59.0, 180.0)
    pcb.place("R_ZP4", 68.8, 72.0, 180.0)
    pcb.place("R_ZP_PU", 71.5, 21.0, 0.0)
    pcb.place("D_ZP_ESD", 76.0, 21.0, 0.0)
    pcb.place("D_CAN_ESD", 77.5, 25.0, 0.0)
    pcb.place("R_CAN_H", 63.0, 34.0, 180.0)
    pcb.place("R_CAN_L", 63.0, 36.6, 0.0)
    pcb.place("JP_CAN_TERM", 63.0, 39.8, 0.0)
    pcb.place("C_CAN_SPLIT", 58.0, 34.0, 0.0)

    # Buck & 24V EMI/Surge Bay (Y=44.5..68.8)
    pcb.place("C_DAMP_24", 27.5, 50.0, 0.0)
    pcb.place("R_DAMP_24", 27.5, 57.5, 180.0)
    pcb.place("C_BULK_5V", 27.5, 65.0, 0.0)
    pcb.place("L_EMI_24", 40.3, 50.5, 0.0)
    pcb.place("C_IN1", 37.5, 58.8, 0.0)
    pcb.place("C_IN2", 43.2, 59.5, 0.0)
    pcb.place("D_TVS_24", 40.5, 63.2, 0.0)
    pcb.place("C_X0", 41.0, 67.4, 0.0)
    pcb.place("U_BUCK", 52.5, 51.0, 0.0)
    pcb.place("C_BOOT", 52.5, 47.0, 0.0)
    pcb.place("R_EN_T", 50.0, 44.3, 0.0)
    pcb.place("R_EN_B", 54.5, 44.3, 0.0)
    pcb.place("R_RT", 59.0, 44.3, 0.0)
    pcb.place("R_COMP", 60.5, 51.0, 0.0)
    pcb.place("C_COMP", 60.5, 53.3, 0.0)
    pcb.place("R_FB1", 64.8, 49.2, 0.0)
    pcb.place("R_FB2", 64.8, 52.5, 180.0)
    pcb.place("D_CATCH", 49.7, 62.5, 270.0)
    pcb.place("L_BUCK", 60.0, 60.8, 0.0)
    pcb.place("C_OUT1", 35.5, 62.9, 90.0)
    pcb.place("C_OUT2", 35.5, 67.8, 90.0)
    pcb.place("C_OUT3", 45.4, 65.2, 90.0)
    pcb.place("C_5V_HF1", 19.2, 60.5, 90.0)
    pcb.place("C_5V_HF2", 19.2, 63.8, 90.0)
    pcb.place("C_5V_HF3", 19.2, 67.1, 90.0)
    pcb.place("C_5V_HF4", 19.2, 70.4, 90.0)
    pcb.place("C_5V_HF5", 21.2, 56.2, 90.0)
    pcb.place("C_5V_HF6", 20.4, 81.5, 90.0)

    # Center Fuse Bay: F10 (Buck) & F5 (CPAP) West + F1..F4 (48V Q1..4) East @ Y=76.0; F6..F9 (5x20mm) @ Y=88.0
    pcb.place("F10", 25.0, 76.0, 90.0)
    pcb.place("F5", 32.0, 76.0, 90.0)
    for idx, fref in enumerate(["F1", "F2", "F3", "F4"]):
        pcb.place(fref, 39.0 + idx * 7.0, 76.0, 270.0)
    for idx, fref in enumerate(["F6", "F7", "F8", "F9"]):
        pcb.place(fref, 27.0 + idx * 8.5, 88.0, 270.0)

    # South Edge: 4x Mini-Fit Jr 6P
    for qi, fx in enumerate([21.2, 36.8, 52.4, 68.0], start=1):
        pcb.place(f"J_PWR_Q{qi}", fx, 130.0, 180.0)

    for f_idx in range(1, 11):
        pcb.set_full_connect(f"F{f_idx}", ["1", "2"])
    for qi in range(1, 5):
        pcb.set_full_connect(f"J_PWR_Q{qi}", ["1", "2", "3", "4", "5", "6"])
    pcb.set_full_connect("J_48V_IN", ["1", "2"])
    pcb.set_full_connect("J_24V_IN", ["1", "2"])
    pcb.set_full_connect("J_CPAP_N", ["1", "2"])
    pcb.set_full_connect("J_CPAP_S", ["1", "2"])

    # Heavy Power & Ground Copper Zones (4-Layer)
    # 1. Solid unbroken In1.Cu GND Reference Plane across virtually the entire board
    pcb.add_zone(ZoneSpec(
        layer="In1.Cu", net="GND",
        poly_mm=[(1.5, 1.5), (83.5, 1.5), (83.5, 143.5), (1.5, 143.5)],
        clearance_mm=0.22, min_width_mm=0.18, thermal_relief=False, priority=1,
    ))
    # 2. Tight-clearance pads
    pcb.tight_clearance_refs.update({
        "U_ADC": 0.02, "U_LDO": 0.02, "U_BUCK": 0.02,
        "D_CAN_ESD": 0.03,
        "C_AVDD": 0.03, "C_DVDD": 0.03, "R_AA_N": 0.03, "R_AA_P": 0.03,
        "C_ADC_CM_P": 0.03, "C_ADC_CM_N": 0.03,
    })
    # 3. In2.Cu Power Planes (+48V_IN, +24V_IN, +5V1, +3V3_RPI) — strictly disjoint polygons
    pcb.add_zone(ZoneSpec(
        layer="In2.Cu", net="+48V_IN",
        poly_mm=[(37.0, 70.0), (66.5, 70.0), (66.5, 80.2), (73.6, 80.2), (73.6, 95.8), (65.1, 95.8), (65.1, 77.5), (37.0, 77.5)],
        clearance_mm=0.68, min_width_mm=0.30, thermal_relief=False, priority=4,
    ))
    pcb.add_zone(ZoneSpec(
        layer="In2.Cu", net="+24V_IN",
        poly_mm=[(24.0, 80.0), (34.5, 80.0), (34.5, 85.0), (65.0, 85.0), (65.0, 96.5), (73.0, 96.5), (73.0, 115.2), (62.5, 115.2), (55.0, 104.0), (24.0, 104.0)],
        clearance_mm=0.35, min_width_mm=0.20, thermal_relief=False, priority=3,
    ))
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="+24V_IN",
        poly_mm=[(58.2, 86.2), (65.0, 86.2), (65.0, 96.5), (72.2, 96.5), (72.2, 114.8), (58.2, 102.0), (58.2, 96.0)],
        clearance_mm=0.35, min_width_mm=0.20, thermal_relief=False, priority=3,
    ))
    pcb.add_zone(ZoneSpec(
        layer="In2.Cu", net="+5V1",
        poly_mm=[(11.5, 42.0), (20.2, 42.0), (20.2, 33.4), (24.6, 33.4), (24.6, 42.0), (66.5, 42.0), (66.5, 68.5), (22.0, 68.5), (22.0, 92.0), (3.5, 92.0), (3.5, 65.0), (11.5, 65.0)],
        clearance_mm=0.25, min_width_mm=0.16, thermal_relief=False, priority=2,
    ))
    pcb.add_zone(ZoneSpec(
        layer="In2.Cu", net="+3V3_RPI",
        poly_mm=[(2.5, 19.5), (73.5, 19.5), (73.5, 40.5), (25.2, 40.5), (25.2, 32.8), (19.6, 32.8), (19.6, 40.5), (2.5, 40.5)],
        clearance_mm=0.35, min_width_mm=0.20, thermal_relief=True, priority=1,
    ))
    # B.Cu GND plane strictly South of B.Cu RPi keepout (Y >= 32.0!)
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="GND",
        poly_mm=[(2.0, 32.0), (83.0, 32.0), (83.0, 143.0), (2.0, 143.0)],
        clearance_mm=0.50, min_width_mm=0.22, thermal_relief=False, priority=1,
    ))
    # Local low-inductance +3V3_ANA & AGND analog bypass pours (zero In1.Cu splits!)
    pcb.add_zone(ZoneSpec(
        layer="F.Cu", net="+3V3_ANA",
        poly_mm=[(21.2, 39.0), (24.5, 39.0), (24.5, 40.2), (46.4, 40.2), (46.4, 42.5), (40.8, 42.5), (40.8, 41.0), (21.2, 41.0)],
        clearance_mm=0.20, min_width_mm=0.16, thermal_relief=False, priority=2,
    ))
    pcb.add_zone(ZoneSpec(
        layer="F.Cu", net="AGND",
        poly_mm=[(21.0, 35.2), (24.0, 35.2), (24.0, 37.2), (21.0, 37.2)],
        clearance_mm=0.20, min_width_mm=0.16, thermal_relief=False, priority=2,
    ))
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="AGND",
        poly_mm=[(24.8, 39.2), (50.6, 39.2), (50.6, 43.0), (24.8, 43.0)],
        clearance_mm=0.22, min_width_mm=0.16, thermal_relief=False, priority=3,
    ))

    pcb.add_route_rule(RouteRule("+48V_*", width_mm=1.80, clearance_mm=0.70, via_dia_mm=0.85, via_drill_mm=0.45, priority=1))
    pcb.add_route_rule(RouteRule("+24V_*", width_mm=1.80, clearance_mm=0.30, via_dia_mm=0.85, via_drill_mm=0.45, priority=2))
    pcb.add_route_rule(RouteRule("BUCK_SW", width_mm=1.20, clearance_mm=0.22, via_dia_mm=0.80, via_drill_mm=0.40, priority=2))
    pcb.add_route_rule(RouteRule("BUCK_DAMP_MID", width_mm=0.80, clearance_mm=0.22, priority=2))
    pcb.add_route_rule(RouteRule("+5V1", width_mm=0.30, clearance_mm=0.18, priority=3))
    pcb.add_route_rule(RouteRule("+3V3_*", width_mm=0.22, clearance_mm=0.16, priority=4))
    pcb.add_route_rule(RouteRule("CAN_*", width_mm=0.24, clearance_mm=0.18, priority=5))
    pcb.add_route_rule(RouteRule("SPI0_*", width_mm=0.34, clearance_mm=0.16, priority=6))
    pcb.add_route_rule(RouteRule("BUCK_*", width_mm=0.20, clearance_mm=0.16, priority=7))

    def _custom_routes(router, ctx):
        nc = ctx["net_codes"]
        li_f = router.layer_to_idx["F.Cu"]
        li_b = router.layer_to_idx["B.Cu"]

        # ------------------------------------------------------------------
        # 1. Buck Bay & 24V EMI/Surge Front-End (Y=44.5..68.8)
        # ------------------------------------------------------------------
        for dx, dy in [(-0.7, -0.8), (0.7, -0.8), (-0.7, 0.8), (0.7, 0.8)]:
            router.add_via_and_mark("GND", nc["GND"], 52.5 + dx, 51.0 + dy, 0.60, 0.30)
        b_p7 = ctx["pad_lookup"][("U_BUCK", "7")]
        router.add_track_and_mark("GND", nc["GND"], li_f, b_p7.x, b_p7.y, b_p7.x + 1.45, b_p7.y, 0.28)
        router.add_via_and_mark("GND", nc["GND"], b_p7.x + 1.45, b_p7.y, 0.55, 0.25)

        b_sw = ctx["pad_lookup"][("U_BUCK", "8")]
        b_en = ctx["pad_lookup"][("U_BUCK", "3")]
        b_rt = ctx["pad_lookup"][("U_BUCK", "4")]
        b_vin = ctx["pad_lookup"][("U_BUCK", "2")]
        b_boot = ctx["pad_lookup"][("U_BUCK", "1")]
        b_comp = ctx["pad_lookup"][("U_BUCK", "6")]
        b_fb = ctx["pad_lookup"][("U_BUCK", "5")]
        r_ent1 = ctx["pad_lookup"][("R_EN_T", "1")]
        r_ent2 = ctx["pad_lookup"][("R_EN_T", "2")]
        r_enb1 = ctx["pad_lookup"][("R_EN_B", "1")]
        r_enb2 = ctx["pad_lookup"][("R_EN_B", "2")]
        r_rt1 = ctx["pad_lookup"][("R_RT", "1")]
        r_rt2 = ctx["pad_lookup"][("R_RT", "2")]
        l_emi1 = ctx["pad_lookup"][("L_EMI_24", "1")]
        l_emi2 = ctx["pad_lookup"][("L_EMI_24", "2")]
        tvs1 = ctx["pad_lookup"][("D_TVS_24", "1")]
        tvs2 = ctx["pad_lookup"][("D_TVS_24", "2")]
        cx01 = ctx["pad_lookup"][("C_X0", "1")]
        cx02 = ctx["pad_lookup"][("C_X0", "2")]
        rd1 = ctx["pad_lookup"][("R_DAMP_24", "1")]
        rd2 = ctx["pad_lookup"][("R_DAMP_24", "2")]
        cd1 = ctx["pad_lookup"][("C_DAMP_24", "1")]
        cd2 = ctx["pad_lookup"][("C_DAMP_24", "2")]
        c_in1 = ctx["pad_lookup"][("C_IN1", "1")]
        c_in1g = ctx["pad_lookup"][("C_IN1", "2")]
        c_in2 = ctx["pad_lookup"][("C_IN2", "1")]
        c_in2g = ctx["pad_lookup"][("C_IN2", "2")]
        l_sw1 = ctx["pad_lookup"][("L_BUCK", "1")]
        d_sw1 = ctx["pad_lookup"][("D_CATCH", "1")]
        d_gnd = ctx["pad_lookup"][("D_CATCH", "2")]
        c_bt1 = ctx["pad_lookup"][("C_BOOT", "1")]
        c_bt2 = ctx["pad_lookup"][("C_BOOT", "2")]

        # GND vias for R_EN_B & R_RT North @ Y=43.1 (clear of Z_PROBE_RPI Y=44.6!)
        router.add_track_and_mark("GND", nc["GND"], li_f, r_enb2.x, r_enb2.y, r_enb2.x, 43.1, 0.22)
        router.add_via_and_mark("GND", nc["GND"], r_enb2.x, 43.1, 0.55, 0.25)
        router.add_track_and_mark("GND", nc["GND"], li_f, r_rt2.x, r_rt2.y, r_rt2.x, 43.1, 0.22)
        router.add_via_and_mark("GND", nc["GND"], r_rt2.x, 43.1, 0.55, 0.25)

        # BUCK_EN (X=47.5 -> 50.83 @ Y=45.7) & BUCK_RT (X=48.6 -> 58.17 @ Y=47.4) completely disjoint!
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_f, b_en.x, b_en.y, 47.5, b_en.y, 0.20)
        router.add_via_and_mark("BUCK_EN", nc["BUCK_EN"], 47.5, b_en.y, 0.55, 0.25)
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_b, 47.5, b_en.y, 47.5, 45.7, 0.20)
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_b, 47.5, 45.7, r_ent2.x, 45.7, 0.20)
        router.add_via_and_mark("BUCK_EN", nc["BUCK_EN"], r_ent2.x, 45.7, 0.55, 0.25)
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_f, r_ent2.x, 45.7, r_ent2.x, r_ent2.y, 0.20)
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_f, r_ent2.x, 45.7, r_enb1.x, 45.7, 0.20)
        router.add_track_and_mark("BUCK_EN", nc["BUCK_EN"], li_f, r_enb1.x, 45.7, r_enb1.x, r_enb1.y, 0.20)

        router.add_track_and_mark("BUCK_RT", nc["BUCK_RT"], li_f, b_rt.x, b_rt.y, 48.6, b_rt.y, 0.20)
        router.add_via_and_mark("BUCK_RT", nc["BUCK_RT"], 48.6, b_rt.y, 0.55, 0.25)
        router.add_track_and_mark("BUCK_RT", nc["BUCK_RT"], li_b, 48.6, b_rt.y, 48.6, 47.4, 0.20)
        router.add_track_and_mark("BUCK_RT", nc["BUCK_RT"], li_b, 48.6, 47.4, r_rt1.x, 47.4, 0.20)
        router.add_via_and_mark("BUCK_RT", nc["BUCK_RT"], r_rt1.x, 47.4, 0.55, 0.25)
        router.add_track_and_mark("BUCK_RT", nc["BUCK_RT"], li_f, r_rt1.x, 47.4, r_rt1.x, r_rt1.y, 0.20)

        # +24V_F10: F10.2 -> (25.0, 69.2) -> via -> B.Cu @ Y=69.2 -> (38.0, 67.4) -> C_X0.1 -> D_TVS_24.1 -> via (38.35, 61.0) -> B.Cu X=36.8 North -> (35.45, 47.5) -> L_EMI_24.1!
        f10_2 = ctx["pad_lookup"][("F10", "2")]
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_f, f10_2.x, f10_2.y, f10_2.x, 69.2, 1.00)
        router.add_via_and_mark("+24V_F10", nc["+24V_F10"], f10_2.x, 69.2, 0.75, 0.35)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_b, f10_2.x, 69.2, 38.0, 69.2, 0.90)
        router.add_via_and_mark("+24V_F10", nc["+24V_F10"], 38.0, 67.4, 0.75, 0.35)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_b, 38.0, 69.2, 38.0, 67.4, 0.90)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_f, 38.0, 67.4, cx01.x, cx01.y, 1.00)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_f, cx01.x, cx01.y, tvs1.x, tvs1.y, 1.00)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_f, tvs1.x, tvs1.y, 38.35, 61.0, 0.90)
        router.add_via_and_mark("+24V_F10", nc["+24V_F10"], 38.35, 61.0, 0.75, 0.35)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_b, 38.35, 61.0, 36.8, 61.0, 0.90)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_b, 36.8, 61.0, 36.8, 47.5, 0.90)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_b, 36.8, 47.5, l_emi1.x, 47.5, 0.90)
        router.add_via_and_mark("+24V_F10", nc["+24V_F10"], l_emi1.x, 47.5, 0.75, 0.35)
        router.add_track_and_mark("+24V_F10", nc["+24V_F10"], li_f, l_emi1.x, 47.5, l_emi1.x, l_emi1.y, 0.90)

        # +24V_BUCK: L_EMI_24.2 -> U_BUCK.2, R_EN_T.1, C_IN1/2.1, R_DAMP_24.1; BUCK_DAMP_MID: R_DAMP_24.2 -> C_DAMP_24.1
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, l_emi2.x, l_emi2.y, 47.4, b_vin.y, 0.45)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, 47.4, b_vin.y, b_vin.x, b_vin.y, 0.45)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, l_emi2.x, l_emi2.y, l_emi2.x, 46.5, 0.40)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, l_emi2.x, 46.5, r_ent1.x, 46.5, 0.30)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, r_ent1.x, 46.5, r_ent1.x, r_ent1.y, 0.30)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, l_emi2.x, l_emi2.y, 45.2, 56.2, 0.65)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, 45.2, 56.2, c_in2.x, 56.2, 0.65)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, c_in2.x, 56.2, c_in2.x, c_in2.y, 0.55)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, c_in2.x, 56.2, c_in1.x, 56.2, 0.65)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, c_in1.x, 56.2, c_in1.x, c_in1.y, 0.65)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, c_in1.x, 56.2, 34.4, 55.2, 0.65)
        router.add_track_and_mark("+24V_BUCK", nc["+24V_BUCK"], li_f, 34.4, 55.2, rd1.x, rd1.y, 0.65)
        router.add_track_and_mark("BUCK_DAMP_MID", nc["BUCK_DAMP_MID"], li_f, rd2.x, rd2.y, cd1.x, rd2.y, 0.80)
        router.add_track_and_mark("BUCK_DAMP_MID", nc["BUCK_DAMP_MID"], li_f, cd1.x, rd2.y, cd1.x, cd1.y, 0.80)
        # GND vias in Buck bay (well separated!)
        router.add_track_and_mark("GND", nc["GND"], li_f, cd2.x, cd2.y, cd2.x + 1.5, cd2.y, 0.80)
        router.add_via_and_mark("GND", nc["GND"], cd2.x + 1.5, cd2.y, 0.75, 0.35)
        router.add_track_and_mark("GND", nc["GND"], li_f, c_in1g.x, c_in1g.y, c_in1g.x, 57.3, 0.45)
        router.add_via_and_mark("GND", nc["GND"], c_in1g.x, 57.3, 0.60, 0.30)
        router.add_track_and_mark("GND", nc["GND"], li_f, c_in2g.x, c_in2g.y, c_in2g.x + 0.8, 57.8, 0.40)
        router.add_via_and_mark("GND", nc["GND"], c_in2g.x + 0.8, 57.8, 0.60, 0.30)
        router.add_track_and_mark("GND", nc["GND"], li_f, tvs2.x, tvs2.y, tvs2.x + 0.8, 61.5, 0.65)
        router.add_via_and_mark("GND", nc["GND"], tvs2.x + 0.8, 61.5, 0.70, 0.30)
        router.add_track_and_mark("GND", nc["GND"], li_f, cx02.x, cx02.y, cx02.x + 0.8, 66.2, 0.65)
        router.add_via_and_mark("GND", nc["GND"], cx02.x + 0.8, 66.2, 0.70, 0.30)
        router.add_track_and_mark("GND", nc["GND"], li_f, d_gnd.x, d_gnd.y, d_gnd.x + 1.4, d_gnd.y, 0.80)
        router.add_via_and_mark("GND", nc["GND"], d_gnd.x + 1.4, d_gnd.y, 0.75, 0.35)
        router.add_track_and_mark("GND", nc["GND"], li_f, d_gnd.x, d_gnd.y, d_gnd.x, 67.6, 0.80)
        router.add_via_and_mark("GND", nc["GND"], d_gnd.x, 67.6, 0.75, 0.35)

        # BUCK_BOOT on North side of U_BUCK; BUCK_SW cleanly @ X=58.4; BUCK_FB via @ (56.2, 53.8)
        router.add_track_and_mark("BUCK_BOOT", nc["BUCK_BOOT"], li_f, b_boot.x, b_boot.y, b_boot.x, c_bt1.y, 0.22)
        router.add_track_and_mark("BUCK_BOOT", nc["BUCK_BOOT"], li_f, b_boot.x, c_bt1.y, c_bt1.x, c_bt1.y, 0.22)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, b_sw.x, b_sw.y, b_sw.x, c_bt2.y, 0.45)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, b_sw.x, c_bt2.y, c_bt2.x, c_bt2.y, 0.45)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, b_sw.x, b_sw.y, 57.65, b_sw.y, 0.60)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, 57.65, b_sw.y, 57.65, 56.2, 0.90)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, 57.65, 56.2, l_sw1.x, 56.2, 1.10)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, l_sw1.x, 56.2, l_sw1.x, l_sw1.y, 1.10)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, l_sw1.x, 56.2, d_sw1.x, 56.2, 1.10)
        router.add_track_and_mark("BUCK_SW", nc["BUCK_SW"], li_f, d_sw1.x, 56.2, d_sw1.x, d_sw1.y, 1.10)

        # Compensation & Feedback (inline R_COMP @ 51.5 -> C_COMP @ 54.0, aligned R_FB2 @ 52.5)
        rcp1 = ctx["pad_lookup"][("R_COMP", "1")]
        rcp2 = ctx["pad_lookup"][("R_COMP", "2")]
        ccp1 = ctx["pad_lookup"][("C_COMP", "1")]
        ccp2 = ctx["pad_lookup"][("C_COMP", "2")]
        rfb1_1 = ctx["pad_lookup"][("R_FB1", "1")]
        rfb1_2 = ctx["pad_lookup"][("R_FB1", "2")]
        rfb2_1 = ctx["pad_lookup"][("R_FB2", "1")]
        rfb2_2 = ctx["pad_lookup"][("R_FB2", "2")]
        router.add_track_and_mark("BUCK_COMP", nc["BUCK_COMP"], li_f, b_comp.x, b_comp.y, 56.5, b_comp.y, 0.20)
        router.add_via_and_mark("BUCK_COMP", nc["BUCK_COMP"], 56.5, b_comp.y, 0.55, 0.25)
        router.add_track_and_mark("BUCK_COMP", nc["BUCK_COMP"], li_b, 56.5, b_comp.y, 56.5, rcp1.y, 0.20)
        router.add_track_and_mark("BUCK_COMP", nc["BUCK_COMP"], li_b, 56.5, rcp1.y, 58.95, rcp1.y, 0.20)
        router.add_via_and_mark("BUCK_COMP", nc["BUCK_COMP"], 58.95, rcp1.y, 0.55, 0.25)
        router.add_track_and_mark("BUCK_COMP", nc["BUCK_COMP"], li_f, 58.95, rcp1.y, rcp1.x, rcp1.y, 0.20)
        router.add_track_and_mark("BUCK_COMP_M", nc["BUCK_COMP_M"], li_f, rcp2.x, rcp2.y, rcp2.x, 52.15, 0.20)
        router.add_track_and_mark("BUCK_COMP_M", nc["BUCK_COMP_M"], li_f, rcp2.x, 52.15, ccp1.x, 52.15, 0.20)
        router.add_track_and_mark("BUCK_COMP_M", nc["BUCK_COMP_M"], li_f, ccp1.x, 52.15, ccp1.x, ccp1.y, 0.20)
        router.add_track_and_mark("GND", nc["GND"], li_f, ccp2.x, ccp2.y, 62.6, ccp2.y, 0.24)
        router.add_track_and_mark("GND", nc["GND"], li_f, 62.6, ccp2.y, 62.6, rfb2_2.y, 0.24)
        router.add_track_and_mark("GND", nc["GND"], li_f, 62.6, rfb2_2.y, rfb2_2.x, rfb2_2.y, 0.24)
        router.add_via_and_mark("GND", nc["GND"], 62.6, rfb2_2.y, 0.55, 0.25)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, rfb1_1.x, rfb1_1.y, rfb1_1.x - 1.1, rfb1_1.y, 0.24)
        router.add_via_and_mark("+5V1", nc["+5V1"], rfb1_1.x - 1.1, rfb1_1.y, 0.55, 0.25)
        router.add_track_and_mark("BUCK_FB", nc["BUCK_FB"], li_f, b_fb.x, b_fb.y, 56.2, 53.8, 0.20)
        router.add_via_and_mark("BUCK_FB", nc["BUCK_FB"], 56.2, 53.8, 0.55, 0.25)
        router.add_track_and_mark("BUCK_FB", nc["BUCK_FB"], li_b, 56.2, 53.8, rfb2_1.x, 53.8, 0.20)
        router.add_via_and_mark("BUCK_FB", nc["BUCK_FB"], rfb2_1.x, 53.8, 0.55, 0.25)
        router.add_track_and_mark("BUCK_FB", nc["BUCK_FB"], li_f, rfb2_1.x, 53.8, rfb2_1.x, rfb2_1.y, 0.20)
        router.add_track_and_mark("BUCK_FB", nc["BUCK_FB"], li_f, rfb2_1.x, rfb2_1.y, rfb1_2.x, rfb1_2.y, 0.20)

        # Bridge BOTH lugs on F6..F9 (Keystone 3517 THT): Pin 1 on F.Cu+B.Cu, Pin 2 strictly on B.Cu!
        for fref, n_in, n_out in [
            ("F6", "+24V_IN", "+24V_Q1"), ("F7", "+24V_IN", "+24V_Q2"),
            ("F8", "+24V_IN", "+24V_Q3"), ("F9", "+24V_IN", "+24V_Q4"),
        ]:
            pads1 = ctx["pad_lookup_all"].get((fref, "1"), [])
            if len(pads1) >= 2:
                for ly in (li_f, li_b):
                    router.add_track_and_mark(n_in, nc[n_in], ly, pads1[0].x, pads1[0].y, pads1[1].x, pads1[1].y, 1.80)
            pads2 = ctx["pad_lookup_all"].get((fref, "2"), [])
            if len(pads2) >= 2:
                router.add_track_and_mark(n_out, nc[n_out], li_b, pads2[0].x, pads2[0].y, pads2[1].x, pads2[1].y, 1.80)

        # ------------------------------------------------------------------
        # 2. North Bay J_LC1..3 & J_ESTOP2 100% F.Cu (0 vias/B.Cu inside X=[12..68], Y=[2..31]!)
        # ------------------------------------------------------------------
        # GND mounting-pin strap across Y=5.71 exiting West (10.5, 5.71) & East (71.5, 5.71)
        mp_pts = []
        for jref in ("J_LC1", "J_LC2", "J_LC3"):
            for mp in ctx["pad_lookup_all"].get((jref, "MP"), []):
                mp_pts.append((mp.x, mp.y))
        if mp_pts:
            y_mp = mp_pts[0][1]
            router.add_track_and_mark("GND", nc["GND"], li_f, 10.5, y_mp, 71.5, y_mp, 0.35)
            for px, py in mp_pts:
                router.add_track_and_mark("GND", nc["GND"], li_f, px, py, px, y_mp, 0.30)
            router.add_via_and_mark("GND", nc["GND"], 10.5, y_mp, 0.60, 0.30)
            router.add_via_and_mark("GND", nc["GND"], 71.5, y_mp, 0.60, 0.30)
        emp_n = min(ctx["pad_lookup_all"].get(("J_ESTOP2", "MP"), []), key=lambda p: p.y)
        emp_s = max(ctx["pad_lookup_all"].get(("J_ESTOP2", "MP"), []), key=lambda p: p.y)
        router.add_track_and_mark("GND", nc["GND"], li_f, emp_n.x, emp_n.y, emp_s.x, emp_s.y, 0.35)
        router.add_via_and_mark("GND", nc["GND"], emp_n.x, emp_n.y, 0.60, 0.30)

        # J_ESTOP2.2 GND goes North & West around Pin 1 -> J_ESTOP2.MP; ESTOP_PAD goes down X=3.6 to D_ESTOP.1
        ep1 = ctx["pad_lookup"][("J_ESTOP2", "1")]
        ep2 = ctx["pad_lookup"][("J_ESTOP2", "2")]
        es_s1 = ctx["pad_lookup"][("R_ESTOP_S", "1")]
        es_d1 = ctx["pad_lookup"][("D_ESTOP", "1")]
        es_d2 = ctx["pad_lookup"][("D_ESTOP", "2")]
        router.add_track_and_mark("GND", nc["GND"], li_f, ep2.x, ep2.y, ep2.x, emp_n.y, 0.30)
        router.add_track_and_mark("GND", nc["GND"], li_f, ep2.x, emp_n.y, emp_n.x, emp_n.y, 0.30)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, ep1.x, ep1.y, 8.8, 17.5, 0.22)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, 8.8, 17.5, 8.8, 21.0, 0.22)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, 8.8, 21.0, 3.6, 21.0, 0.22)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, 3.6, 21.0, 3.6, es_d1.y, 0.22)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, 3.6, es_s1.y, es_s1.x, es_s1.y, 0.22)
        router.add_track_and_mark("ESTOP_PAD", nc["ESTOP_PAD"], li_f, 3.6, es_d1.y, es_d1.x, es_d1.y, 0.22)
        router.add_track_and_mark("GND", nc["GND"], li_f, es_d2.x, es_d2.y, 9.0, es_d2.y, 0.25)
        router.add_via_and_mark("GND", nc["GND"], 9.0, es_d2.y, 0.55, 0.25)
        router.add_track_and_mark("GND", nc["GND"], li_f, ctx["pad_lookup"][("C_ESTOP", "2")].x, 29.0, 8.6, 29.0, 0.22)
        router.add_via_and_mark("GND", nc["GND"], 8.6, 29.0, 0.55, 0.25)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_f, ctx["pad_lookup"][("R_ESTOP_PU", "1")].x, 26.0, 4.7, 26.0, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], 4.7, 26.0, 0.55, 0.25)

        # J_LC1..3 +3V3_ANA on F.Cu along Y=8.8 -> West X=18.8 -> South to Y=40.8 (0 vias in keepout!)
        lc1_1 = ctx["pad_lookup"][("J_LC1", "1")]
        lc2_1 = ctx["pad_lookup"][("J_LC2", "1")]
        lc3_1 = ctx["pad_lookup"][("J_LC3", "1")]
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 18.8, 8.8, lc3_1.x, 8.8, 0.25)
        for p_lc in (lc1_1, lc2_1, lc3_1):
            router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, p_lc.x, p_lc.y, p_lc.x, 8.8, 0.25)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 18.8, 8.8, 18.8, 40.8, 0.25)

        # J_LC1..3 AGND bus on F.Cu @ Y=13.5 -> X=20.2 South -> Y=35.55 channel between C_LDO_IN & C_LDO_OUT -> U_LDO.2 -> U_LDO belly -> R_AGND_TIE.1!
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 20.2, 13.5, 61.5, 13.5, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 20.2, 13.5, 20.2, 35.55, 0.25)

        lc_p_vias = []
        lc_n_pts = []
        for lc_i, x0 in enumerate([28.0, 44.0, 60.0], start=1):
            lc_ag = ctx["pad_lookup"][(f"J_LC{lc_i}", "2")]
            lc_sn = ctx["pad_lookup"][(f"J_LC{lc_i}", "3")]
            lc_sp = ctx["pad_lookup"][(f"J_LC{lc_i}", "4")]
            dn1 = ctx["pad_lookup"][(f"D_LC{lc_i}N", "1")]
            dn2 = ctx["pad_lookup"][(f"D_LC{lc_i}N", "2")]
            dp1 = ctx["pad_lookup"][(f"D_LC{lc_i}P", "1")]
            dp2 = ctx["pad_lookup"][(f"D_LC{lc_i}P", "2")]
            rn1 = ctx["pad_lookup"][(f"R_LCS{lc_i}N", "1")]
            rn2 = ctx["pad_lookup"][(f"R_LCS{lc_i}N", "2")]
            rp1 = ctx["pad_lookup"][(f"R_LCS{lc_i}P", "1")]
            rp2 = ctx["pad_lookup"][(f"R_LCS{lc_i}P", "2")]
            router.add_track_and_mark("AGND", nc["AGND"], li_f, lc_ag.x, lc_ag.y, lc_ag.x, 13.5, 0.22)
            router.add_track_and_mark("AGND", nc["AGND"], li_f, x0, 13.5, x0, dn2.y, 0.22)
            router.add_track_and_mark("AGND", nc["AGND"], li_f, dn2.x, dn2.y, dp2.x, dp2.y, 0.22)
            router.add_track_and_mark(f"LC{lc_i}_SN", nc[f"LC{lc_i}_SN"], li_f, lc_sn.x, lc_sn.y, rn1.x, lc_sn.y, 0.18)
            router.add_track_and_mark(f"LC{lc_i}_SN", nc[f"LC{lc_i}_SN"], li_f, rn1.x, lc_sn.y, rn1.x, rn1.y, 0.18)
            router.add_track_and_mark(f"LC{lc_i}_SN", nc[f"LC{lc_i}_SN"], li_f, rn1.x, dn1.y, dn1.x, dn1.y, 0.18)
            router.add_track_and_mark(f"LC{lc_i}_SP", nc[f"LC{lc_i}_SP"], li_f, lc_sp.x, lc_sp.y, rp1.x, lc_sp.y, 0.18)
            router.add_track_and_mark(f"LC{lc_i}_SP", nc[f"LC{lc_i}_SP"], li_f, rp1.x, lc_sp.y, rp1.x, rp1.y, 0.18)
            router.add_track_and_mark(f"LC{lc_i}_SP", nc[f"LC{lc_i}_SP"], li_f, rp1.x, dp1.y, dp1.x, dp1.y, 0.18)
            # LC_SUM_P drops via @ Y=32.0 (strictly SOUTH of ADC_CS @ Y=31.25!); LC_SUM_N stays F.Cu @ Y=32.70!
            router.add_track_and_mark("LC_SUM_N", nc["LC_SUM_N"], li_f, rn2.x, rn2.y, rn2.x, 32.70, 0.20)
            router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_f, rp2.x, rp2.y, rp2.x, 32.0, 0.20)
            router.add_via_and_mark("LC_SUM_P", nc["LC_SUM_P"], rp2.x, 32.0, 0.55, 0.25)
            lc_n_pts.append(rn2.x)
            lc_p_vias.append(rp2.x)

        aa_n1 = ctx["pad_lookup"][("R_AA_N", "1")]
        aa_p1 = ctx["pad_lookup"][("R_AA_P", "1")]
        router.add_track_and_mark("LC_SUM_N", nc["LC_SUM_N"], li_f, min(lc_n_pts), 32.70, max(lc_n_pts), 32.70, 0.20)
        router.add_track_and_mark("LC_SUM_N", nc["LC_SUM_N"], li_f, aa_n1.x, 32.70, aa_n1.x, aa_n1.y, 0.20)
        router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_b, min(lc_p_vias), 32.0, max(lc_p_vias), 32.0, 0.20)
        router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_b, aa_p1.x - 1.3, 32.0, min(lc_p_vias), 32.0, 0.20)
        router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_b, aa_p1.x - 1.3, 32.0, aa_p1.x - 1.3, 36.6, 0.20)
        router.add_via_and_mark("LC_SUM_P", nc["LC_SUM_P"], aa_p1.x - 1.3, 36.6, 0.55, 0.25)
        router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_f, aa_p1.x - 1.3, 36.6, aa_p1.x - 1.3, aa_p1.y, 0.20)
        router.add_track_and_mark("LC_SUM_P", nc["LC_SUM_P"], li_f, aa_p1.x - 1.3, aa_p1.y, aa_p1.x, aa_p1.y, 0.20)

        # ------------------------------------------------------------------
        # 3. Analog Bay (Y=32.5..43.0) & Zero-Crossing SPI0 / +3V3_RPI Bus
        # ------------------------------------------------------------------
        u_p1 = ctx["pad_lookup"][("U_ADC", "1")]
        u_p2 = ctx["pad_lookup"][("U_ADC", "2")]
        u_p3 = ctx["pad_lookup"][("U_ADC", "3")]
        u_p4 = ctx["pad_lookup"][("U_ADC", "4")]
        u_p5 = ctx["pad_lookup"][("U_ADC", "5")]
        u_p8 = ctx["pad_lookup"][("U_ADC", "8")]
        u_p9 = ctx["pad_lookup"][("U_ADC", "9")]
        u_p10 = ctx["pad_lookup"][("U_ADC", "10")]
        u_p11 = ctx["pad_lookup"][("U_ADC", "11")]
        u_p12 = ctx["pad_lookup"][("U_ADC", "12")]
        u_p13 = ctx["pad_lookup"][("U_ADC", "13")]
        u_p14 = ctx["pad_lookup"][("U_ADC", "14")]
        u_p15 = ctx["pad_lookup"][("U_ADC", "15")]
        u_p16 = ctx["pad_lookup"][("U_ADC", "16")]

        # U_ADC GND (3,4 @ 47.4, 37.1) & AGND (5..8 -> F.Cu East @ 50.2, 34.225 -> via -> B.Cu X=50.2, strictly East of ADC_CS 48.6!)
        router.add_track_and_mark("GND", nc["GND"], li_f, u_p3.x, u_p3.y, 47.4, u_p3.y, 0.20)
        router.add_track_and_mark("GND", nc["GND"], li_f, u_p4.x, u_p4.y, 47.4, u_p4.y, 0.20)
        router.add_track_and_mark("GND", nc["GND"], li_f, 47.4, u_p3.y, 47.4, u_p4.y, 0.20)
        router.add_via_and_mark("GND", nc["GND"], 47.4, u_p4.y - 0.1, 0.55, 0.25)

        router.add_track_and_mark("AGND", nc["AGND"], li_f, 47.2, u_p8.y, 47.2, u_p5.y, 0.22)
        for upa in (u_p5, ctx["pad_lookup"][("U_ADC", "6")], ctx["pad_lookup"][("U_ADC", "7")], u_p8):
            router.add_track_and_mark("AGND", nc["AGND"], li_f, upa.x, upa.y, 47.2, upa.y, 0.20)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 47.2, u_p8.y, 50.2, u_p8.y, 0.20)
        router.add_via_and_mark("AGND", nc["AGND"], 50.2, u_p8.y, 0.55, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 50.2, u_p8.y, 50.2, 42.6, 0.22)

        # U_LDO +5V1 drops DIRECTLY into dedicated In2.Cu +5V1 island [20.2..24.6]x[33.4..42.0] (ZERO B.Cu tracks!)
        ldo_1 = ctx["pad_lookup"][("U_LDO", "1")]
        ldo_2 = ctx["pad_lookup"][("U_LDO", "2")]
        ldo_3 = ctx["pad_lookup"][("U_LDO", "3")]
        ldo_5 = ctx["pad_lookup"][("U_LDO", "5")]
        c_li1 = ctx["pad_lookup"][("C_LDO_IN", "1")]
        c_li2 = ctx["pad_lookup"][("C_LDO_IN", "2")]
        c_lo1 = ctx["pad_lookup"][("C_LDO_OUT", "1")]
        c_lo2 = ctx["pad_lookup"][("C_LDO_OUT", "2")]
        r_tie1 = ctx["pad_lookup"][("R_AGND_TIE", "1")]
        r_tie2 = ctx["pad_lookup"][("R_AGND_TIE", "2")]
        c_av1 = ctx["pad_lookup"][("C_AVDD", "1")]
        c_av2 = ctx["pad_lookup"][("C_AVDD", "2")]
        cav_hf1 = ctx["pad_lookup"][("C_AVDD_HF", "1")]
        cav_hf2 = ctx["pad_lookup"][("C_AVDD_HF", "2")]
        c_dv1 = ctx["pad_lookup"][("C_DVDD", "1")]
        c_dv2 = ctx["pad_lookup"][("C_DVDD", "2")]

        router.add_track_and_mark("GND", nc["GND"], li_f, c_li2.x, c_li2.y, 23.4, c_li2.y, 0.25)
        router.add_via_and_mark("GND", nc["GND"], 23.4, c_li2.y, 0.55, 0.25)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, ldo_1.x, ldo_1.y, c_li1.x, ldo_1.y, 0.25)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, c_li1.x, ldo_1.y, c_li1.x, c_li1.y, 0.25)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, c_li1.x, c_li1.y, 21.2, c_li1.y, 0.25)
        router.add_via_and_mark("+5V1", nc["+5V1"], 21.2, c_li1.y, 0.55, 0.25)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, ldo_3.x, ldo_3.y, 23.6, ldo_3.y, 0.25)
        router.add_via_and_mark("+5V1", nc["+5V1"], 23.6, ldo_3.y, 0.55, 0.25)

        # +3V3_ANA: F.Cu spine X=18.8 -> Y=40.6 -> C_LDO_OUT.1, U_LDO.5 (X=29.8), C_AVDD.1, C_AVDD_HF.1, U_ADC.9 & 12
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 18.8, 40.6, c_av1.x, 40.6, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, c_av1.x, 40.6, c_av1.x, c_av1.y, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, c_av1.x, 40.6, cav_hf1.x, 40.6, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, cav_hf1.x, 40.6, cav_hf1.x, cav_hf1.y, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, c_lo1.x, 40.6, c_lo1.x, c_lo1.y, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 29.8, 40.6, 29.8, ldo_5.y, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 29.8, ldo_5.y, ldo_5.x, ldo_5.y, 0.22)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, u_p9.x, u_p9.y, 42.5, u_p9.y, 0.20)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, u_p12.x, u_p12.y, 42.5, u_p12.y, 0.20)
        router.add_track_and_mark("+3V3_ANA", nc["+3V3_ANA"], li_f, 42.5, u_p9.y, 42.5, 40.6, 0.20)

        # AGND unified star net: all AGND vias @ Y=39.6 (NORTH of +3V3_ANA Y=40.6, SOUTH of SPI0_MOSI Y=38.775!) -> B.Cu @ Y=41.2 -> X=41.2 -> C_AVDD*.2!
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 20.2, 35.55, 22.0, 35.55, 0.22)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 22.0, 35.55, c_lo2.x, c_lo2.y, 0.22)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 22.0, 35.55, ldo_2.x, ldo_2.y, 0.22)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, ldo_2.x, ldo_2.y, 26.0, ldo_2.y, 0.22)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 26.0, ldo_2.y, 26.0, r_tie1.y, 0.22)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 26.0, r_tie1.y, r_tie1.x, r_tie1.y, 0.22)
        router.add_via_and_mark("AGND", nc["AGND"], 25.8, 39.6, 0.55, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, 25.8, 39.6, r_tie1.x, r_tie1.y, 0.22)
        router.add_track_and_mark("GND", nc["GND"], li_f, r_tie2.x, r_tie2.y, 28.2, 39.9, 0.25)
        router.add_via_and_mark("GND", nc["GND"], 28.2, 39.9, 0.55, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 25.8, 39.6, 25.8, 41.2, 0.24)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 25.8, 41.2, 44.1, 41.2, 0.24)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 44.1, 41.2, 44.1, 42.6, 0.24)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 44.1, 42.6, 50.2, 42.6, 0.24)
        for avx, avy in [(c_av2.x, c_av2.y), (cav_hf2.x, cav_hf2.y)]:
            router.add_track_and_mark("AGND", nc["AGND"], li_f, avx, avy, avx + 0.8, avy, 0.20)
            router.add_via_and_mark("AGND", nc["AGND"], avx + 0.8, avy, 0.55, 0.25)
            router.add_track_and_mark("AGND", nc["AGND"], li_b, avx + 0.8, avy, avx + 0.8, 42.6, 0.20)

        # LC_SIG_N (TOP) & LC_SIG_P (BOTTOM) 100% F.Cu; C_ADC_CM_N.2 (AGND) joins via (35.8, 35.8) -> B.Cu @ 41.2 East under U_ADC (ZERO crossing of +3V3_ANA or SPI0!)
        aa_n2 = ctx["pad_lookup"][("R_AA_N", "2")]
        aa_p2 = ctx["pad_lookup"][("R_AA_P", "2")]
        cd_1 = ctx["pad_lookup"][("C_ADC_DIFF", "1")]
        cd_2 = ctx["pad_lookup"][("C_ADC_DIFF", "2")]
        cmp1 = ctx["pad_lookup"][("C_ADC_CM_P", "1")]
        cmp2 = ctx["pad_lookup"][("C_ADC_CM_P", "2")]
        cmn1 = ctx["pad_lookup"][("C_ADC_CM_N", "1")]
        cmn2 = ctx["pad_lookup"][("C_ADC_CM_N", "2")]
        router.add_track_and_mark("LC_SIG_N", nc["LC_SIG_N"], li_f, aa_n2.x, aa_n2.y, cmn1.x, cmn1.y, 0.18)
        router.add_track_and_mark("LC_SIG_N", nc["LC_SIG_N"], li_f, cmn1.x, cmn1.y, cd_2.x, cd_2.y, 0.18)
        router.add_track_and_mark("LC_SIG_N", nc["LC_SIG_N"], li_f, cd_2.x, cd_2.y, u_p10.x, u_p10.y, 0.18)
        router.add_track_and_mark("LC_SIG_P", nc["LC_SIG_P"], li_f, aa_p2.x, aa_p2.y, cmp1.x, aa_p2.y, 0.18)
        router.add_track_and_mark("LC_SIG_P", nc["LC_SIG_P"], li_f, cmp1.x, aa_p2.y, cmp1.x, cmp1.y, 0.18)
        router.add_track_and_mark("LC_SIG_P", nc["LC_SIG_P"], li_f, cmp1.x, cmp1.y, cd_1.x, cmp1.y, 0.18)
        router.add_track_and_mark("LC_SIG_P", nc["LC_SIG_P"], li_f, cd_1.x, cmp1.y, cd_1.x, cd_1.y, 0.18)
        router.add_track_and_mark("LC_SIG_P", nc["LC_SIG_P"], li_f, cd_1.x, cd_1.y, u_p11.x, u_p11.y, 0.18)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, cmn2.x, cmn2.y, 35.8, 35.8, 0.20)
        router.add_via_and_mark("AGND", nc["AGND"], 35.8, 35.8, 0.55, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 35.8, 35.8, 41.2, 35.8, 0.20)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, 41.2, 35.8, 41.2, 41.2, 0.20)
        router.add_via_and_mark("AGND", nc["AGND"], cmp2.x, 39.6, 0.55, 0.25)
        router.add_track_and_mark("AGND", nc["AGND"], li_f, cmp2.x, cmp2.y, cmp2.x, 39.6, 0.20)
        router.add_track_and_mark("AGND", nc["AGND"], li_b, cmp2.x, 39.6, cmp2.x, 41.2, 0.20)

        # Local +5V1 HF decoupling capacitors in West pocket (stitching In2.Cu +5V1 and In1.Cu GND)
        for c_ref in ("C_5V_HF7", "C_5V_HF8"):
            cp1 = ctx["pad_lookup"][(c_ref, "1")]
            cp2 = ctx["pad_lookup"][(c_ref, "2")]
            router.add_track_and_mark("+5V1", nc["+5V1"], li_f, cp1.x, cp1.y, cp1.x + 1.2, cp1.y, 0.25)
            router.add_via_and_mark("+5V1", nc["+5V1"], cp1.x + 1.2, cp1.y, 0.55, 0.25)
            router.add_track_and_mark("GND", nc["GND"], li_f, cp2.x, cp2.y, cp2.x + 1.2, cp2.y, 0.25)
            router.add_via_and_mark("GND", nc["GND"], cp2.x + 1.2, cp2.y, 0.55, 0.25)

        # +3V3_RPI: tie J_RPI.1 (81.63) <-> J_RPI.17 (61.31) on B.Cu X=18.2, then (15.50, 60.04) -> via -> B.Cu X=10.6 -> (10.6, 39.5) In2.Cu via!
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_b, 16.77, 81.63, 18.2, 80.2, 0.22)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_b, 18.2, 80.2, 18.2, 61.31, 0.22)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_b, 18.2, 61.31, 16.77, 61.31, 0.22)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_f, 16.77, 61.31, 15.50, 60.04, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], 15.50, 60.04, 0.55, 0.25)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_b, 15.50, 60.04, 10.6, 60.04, 0.22)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_b, 10.6, 60.04, 10.6, 39.5, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], 10.6, 39.5, 0.55, 0.25)

        # ESTOP_GPIO17 & LED_STAT
        es_s2 = ctx["pad_lookup"][("R_ESTOP_S", "2")]
        es_pu2 = ctx["pad_lookup"][("R_ESTOP_PU", "2")]
        c_es1 = ctx["pad_lookup"][("C_ESTOP", "1")]
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_f, 16.77, 68.93, 15.50, 67.66, 0.18)
        router.add_via_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], 15.50, 67.66, 0.55, 0.25)
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_b, 15.50, 67.66, 9.6, 67.66, 0.18)
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_b, 9.6, 67.66, 9.6, 23.0, 0.18)
        router.add_via_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], 9.6, 23.0, 0.55, 0.25)
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_f, 9.6, 23.0, es_s2.x, es_s2.y, 0.18)
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_f, es_s2.x, es_s2.y, es_pu2.x, es_pu2.y, 0.18)
        router.add_track_and_mark("ESTOP_GPIO17", nc["ESTOP_GPIO17"], li_f, es_pu2.x, es_pu2.y, c_es1.x, c_es1.y, 0.18)

        ls_1 = ctx["pad_lookup"][("R_LED_STAT", "1")]
        ls_2 = ctx["pad_lookup"][("R_LED_STAT", "2")]
        d_st1 = ctx["pad_lookup"][("D_STAT", "1")]
        d_st2 = ctx["pad_lookup"][("D_STAT", "2")]
        router.add_track_and_mark("LED_STAT", nc["LED_STAT"], li_f, 16.77, 74.01, ls_1.x, 74.01, 0.18)
        router.add_track_and_mark("LED_STAT", nc["LED_STAT"], li_f, ls_1.x, 74.01, ls_1.x, ls_1.y, 0.18)
        router.add_track_and_mark("LED_STAT_A", nc["LED_STAT_A"], li_f, ls_2.x, ls_2.y, d_st2.x, d_st2.y, 0.22)
        router.add_track_and_mark("GND", nc["GND"], li_f, d_st1.x, d_st1.y, d_st1.x - 1.2, d_st1.y, 0.22)
        router.add_via_and_mark("GND", nc["GND"], d_st1.x - 1.2, d_st1.y, 0.55, 0.25)

        # SPI0 Bus to U_ADC (all South of Y=31.0, strictly non-crossing B.Cu lanes @ Y=31.25 / 37.5..38.8!)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 14.23, 53.69, 11.8, 53.69, 0.18)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 11.8, 53.69, 11.8, 31.25, 0.18)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 11.8, 31.25, 63.6, 31.25, 0.18)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 63.6, 31.25, 63.6, 33.10, 0.18)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 63.6, 33.10, 48.6, 33.10, 0.18)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_b, 48.6, 33.10, 48.6, u_p2.y, 0.18)
        router.add_via_and_mark("ADC_CS", nc["ADC_CS"], 48.6, u_p2.y, 0.55, 0.25)
        router.add_track_and_mark("ADC_CS", nc["ADC_CS"], li_f, 48.6, u_p2.y, u_p2.x, u_p2.y, 0.18)

        router.add_track_and_mark("ADC_DRDY", nc["ADC_DRDY"], li_f, 14.23, 56.23, 15.50, 54.96, 0.18)
        router.add_via_and_mark("ADC_DRDY", nc["ADC_DRDY"], 15.50, 54.96, 0.55, 0.25)
        router.add_track_and_mark("ADC_DRDY", nc["ADC_DRDY"], li_b, 15.50, 54.96, 19.0, 54.96, 0.18)
        router.add_track_and_mark("ADC_DRDY", nc["ADC_DRDY"], li_b, 19.0, 54.96, 19.0, u_p14.y, 0.18)
        router.add_track_and_mark("ADC_DRDY", nc["ADC_DRDY"], li_b, 19.0, u_p14.y, 38.8, u_p14.y, 0.18)
        router.add_via_and_mark("ADC_DRDY", nc["ADC_DRDY"], 38.8, u_p14.y, 0.55, 0.25)
        router.add_track_and_mark("ADC_DRDY", nc["ADC_DRDY"], li_f, 38.8, u_p14.y, u_p14.x, u_p14.y, 0.18)

        # SPI0_SCLK 0.34mm 50-ohm matched 100% F.Cu over unbroken In1.Cu GND (cleared East @ 49.4 -> Y=43.05!)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 16.77, 53.69, 20.8, 53.69, 0.34)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 20.8, 53.69, 20.8, 43.05, 0.34)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 20.8, 43.05, 49.4, 43.05, 0.34)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 49.4, 43.05, 49.4, 39.4, 0.34)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 49.4, 39.4, 46.36, 39.4, 0.34)
        router.add_track_and_mark("SPI0_SCLK", nc["SPI0_SCLK"], li_f, 46.36, 39.4, u_p1.x, u_p1.y, 0.34)

        router.add_track_and_mark("SPI0_MISO", nc["SPI0_MISO"], li_b, 16.77, 56.23, 19.7, 56.23, 0.18)
        router.add_track_and_mark("SPI0_MISO", nc["SPI0_MISO"], li_b, 19.7, 56.23, 19.7, u_p15.y, 0.18)
        router.add_track_and_mark("SPI0_MISO", nc["SPI0_MISO"], li_b, 19.7, u_p15.y, 38.0, u_p15.y, 0.18)
        router.add_via_and_mark("SPI0_MISO", nc["SPI0_MISO"], 38.0, u_p15.y, 0.55, 0.25)
        router.add_track_and_mark("SPI0_MISO", nc["SPI0_MISO"], li_f, 38.0, u_p15.y, u_p15.x, u_p15.y, 0.18)

        router.add_track_and_mark("SPI0_MOSI", nc["SPI0_MOSI"], li_b, 16.77, 58.77, 20.4, 58.77, 0.18)
        router.add_track_and_mark("SPI0_MOSI", nc["SPI0_MOSI"], li_b, 20.4, 58.77, 20.4, u_p16.y, 0.18)
        router.add_track_and_mark("SPI0_MOSI", nc["SPI0_MOSI"], li_b, 20.4, u_p16.y, 37.2, u_p16.y, 0.18)
        router.add_via_and_mark("SPI0_MOSI", nc["SPI0_MOSI"], 37.2, u_p16.y, 0.55, 0.25)
        router.add_track_and_mark("SPI0_MOSI", nc["SPI0_MOSI"], li_f, 37.2, u_p16.y, u_p16.x, u_p16.y, 0.18)

        # +3V3_RPI & GND on U_ADC.13 and C_DVDD
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_f, u_p13.x, u_p13.y, 39.6, u_p13.y, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], 39.6, u_p13.y, 0.55, 0.25)
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_f, c_dv1.x, c_dv1.y, c_dv1.x + 1.2, c_dv1.y, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], c_dv1.x + 1.2, c_dv1.y, 0.55, 0.25)
        router.add_track_and_mark("GND", nc["GND"], li_f, c_dv2.x, c_dv2.y, c_dv2.x + 1.2, c_dv2.y, 0.22)
        router.add_via_and_mark("GND", nc["GND"], c_dv2.x + 1.2, c_dv2.y, 0.55, 0.25)

        # HF +5V1 PDN bypass vias (all strictly inside In2.Cu +5V1 & clear of +24V_CPAP/F10!)
        for href in ["C_OUT1", "C_OUT2", "C_OUT3", "C_5V_HF1", "C_5V_HF2", "C_5V_HF3", "C_5V_HF4", "C_5V_HF5", "C_5V_HF6"]:
            hp1 = ctx["pad_lookup"][(href, "1")]
            hp2 = ctx["pad_lookup"][(href, "2")]
            if href == "C_OUT1":
                router.add_track_and_mark("+5V1", nc["+5V1"], li_f, hp1.x, hp1.y, 34.3, hp1.y, 0.45)
                router.add_via_and_mark("+5V1", nc["+5V1"], 34.3, hp1.y, 0.60, 0.30)
                router.add_track_and_mark("GND", nc["GND"], li_f, hp2.x, hp2.y, 33.9, hp2.y, 0.45)
                router.add_via_and_mark("GND", nc["GND"], 33.9, hp2.y, 0.60, 0.30)
            elif href == "C_OUT2":
                router.add_track_and_mark("+5V1", nc["+5V1"], li_f, hp1.x, hp1.y, 36.9, 68.0, 0.45)
                router.add_via_and_mark("+5V1", nc["+5V1"], 36.9, 68.0, 0.60, 0.30)
                router.add_track_and_mark("GND", nc["GND"], li_f, hp2.x, hp2.y, 36.9, hp2.y, 0.45)
                router.add_via_and_mark("GND", nc["GND"], 36.9, hp2.y, 0.60, 0.30)
            else:
                if href == "C_5V_HF6":
                    vx_s = hp1.x - 1.2
                elif href in ("C_5V_HF1", "C_5V_HF2", "C_5V_HF3", "C_5V_HF4"):
                    vx_s = hp1.x + 1.5
                else:
                    vx_s = hp1.x + 1.2
                router.add_track_and_mark("+5V1", nc["+5V1"], li_f, hp1.x, hp1.y, vx_s, hp1.y, 0.25)
                router.add_via_and_mark("+5V1", nc["+5V1"], vx_s, hp1.y, 0.55, 0.25)
                router.add_track_and_mark("GND", nc["GND"], li_f, hp2.x, hp2.y, vx_s, hp2.y, 0.25)
                router.add_via_and_mark("GND", nc["GND"], vx_s, hp2.y, 0.55, 0.25)

        # Z_PROBE_RPI hops OVER B.Cu SPI0 along F.Cu @ Y=42.2 before dropping via @ (21.8, 42.2) -> Y=44.6!
        rz_pu1 = ctx["pad_lookup"][("R_ZP_PU", "1")]
        rz_pu2 = ctx["pad_lookup"][("R_ZP_PU", "2")]
        dz_1 = ctx["pad_lookup"][("D_ZP_ESD", "1")]
        dz_2 = ctx["pad_lookup"][("D_ZP_ESD", "2")]
        router.add_track_and_mark("+3V3_RPI", nc["+3V3_RPI"], li_f, rz_pu1.x, rz_pu1.y, rz_pu1.x - 1.1, rz_pu1.y, 0.22)
        router.add_via_and_mark("+3V3_RPI", nc["+3V3_RPI"], rz_pu1.x - 1.1, rz_pu1.y, 0.55, 0.25)
        router.add_track_and_mark("GND", nc["GND"], li_f, dz_2.x, dz_2.y, dz_2.x + 1.2, dz_2.y, 0.25)
        router.add_via_and_mark("GND", nc["GND"], dz_2.x + 1.2, dz_2.y, 0.55, 0.25)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, 16.77, 35.91, 18.2, 35.91, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, 18.2, 35.91, 18.2, 42.2, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, 18.2, 42.2, 21.8, 42.2, 0.18)
        router.add_via_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], 21.8, 42.2, 0.55, 0.25)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_b, 21.8, 42.2, 21.8, 44.6, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_b, 21.8, 44.6, 67.0, 44.6, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_b, 67.0, 31.8, 67.0, 72.0, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_b, 67.0, 31.8, 70.2, 31.8, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_b, 70.2, 31.8, 70.2, 22.8, 0.18)
        router.add_via_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], 70.2, 22.8, 0.55, 0.25)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, 70.2, 22.8, rz_pu2.x, 22.8, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, rz_pu2.x, 22.8, rz_pu2.x, rz_pu2.y, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, dz_1.x, dz_1.y, dz_1.x, 22.8, 0.18)
        router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, dz_1.x, 22.8, rz_pu2.x, 22.8, 0.18)
        for qi in range(1, 5):
            rzp1 = ctx["pad_lookup"][(f"R_ZP{qi}", "1")]
            rzp2 = ctx["pad_lookup"][(f"R_ZP{qi}", "2")]
            jc3 = ctx["pad_lookup"][(f"J_CAN_Q{qi}", "3")]
            jc4 = ctx["pad_lookup"][(f"J_CAN_Q{qi}", "4")]
            router.add_via_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], 67.0, rzp2.y, 0.55, 0.25)
            router.add_track_and_mark("Z_PROBE_RPI", nc["Z_PROBE_RPI"], li_f, 67.0, rzp2.y, rzp2.x, rzp2.y, 0.18)
            router.add_track_and_mark(f"Z_PROBE_Q{qi}", nc[f"Z_PROBE_Q{qi}"], li_f, rzp1.x, rzp1.y, jc3.x, jc3.y, 0.18)
            router.add_track_and_mark("GND", nc["GND"], li_f, jc4.x, jc4.y, 70.5, jc4.y, 0.25)
            router.add_via_and_mark("GND", nc["GND"], 70.5, jc4.y, 0.55, 0.25)

        # ------------------------------------------------------------------
        # 4. Planar Heavy 2 oz Power Buses (+48V_IN, +24V_IN, +48V_Q1..4, +24V_Q1..4, +24V_CPAP, +5V1)
        # ------------------------------------------------------------------
        # +48V_IN: centered at X=71.325 (0.725mm clear of BOTH J_48V_IN.1 pad & NPTH lug!)
        router.add_track_and_mark("+48V_IN", nc["+48V_IN"], li_f, 39.0, 72.815, 64.5, 72.815, 2.20)
        router.add_track_and_mark("+48V_IN", nc["+48V_IN"], li_f, 64.5, 72.815, 64.5, 81.6, 2.00)
        router.add_track_and_mark("+48V_IN", nc["+48V_IN"], li_b, 64.5, 72.815, 64.5, 81.6, 2.00)
        for ly in (li_f, li_b):
            router.add_track_and_mark("+48V_IN", nc["+48V_IN"], ly, 64.5, 81.6, 71.325, 81.6, 1.50)
            router.add_track_and_mark("+48V_IN", nc["+48V_IN"], ly, 71.325, 81.6, 71.325, 93.7, 1.50)
            router.add_track_and_mark("+48V_IN", nc["+48V_IN"], ly, 71.325, 93.7, 67.8, 93.7, 1.50)
        for vx48, vy48 in [(42.5, 72.8), (49.5, 72.8), (56.5, 72.8), (64.5, 72.8), (64.5, 77.2), (64.5, 81.6), (71.325, 81.6), (71.325, 88.0), (71.325, 93.7)]:
            router.add_via_and_mark("+48V_IN", nc["+48V_IN"], vx48, vy48, 0.85, 0.45)

        # +24V_IN: centered at X=71.20 (clear of BOTH J_24V_IN.1 pad & NPTH lug!)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_f, 25.0, 79.185, 32.0, 79.185, 2.00)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_f, 25.0, 79.185, 25.0, 82.8, 1.80)
        router.add_via_and_mark("+24V_IN", nc["+24V_IN"], 25.0, 82.8, 0.85, 0.45)
        router.add_via_and_mark("+24V_IN", nc["+24V_IN"], 28.5, 80.2, 0.85, 0.45)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_b, 25.0, 82.8, 27.0, 88.0, 2.20)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_b, 28.5, 80.2, 27.0, 88.0, 2.20)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_b, 27.0, 88.0, 52.5, 88.0, 2.20)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_b, 27.0, 91.5, 64.0, 91.5, 2.30)
        router.add_track_and_mark("+24V_IN", nc["+24V_IN"], li_b, 64.0, 91.5, 64.0, 99.0, 2.10)
        for ly in (li_f, li_b):
            router.add_track_and_mark("+24V_IN", nc["+24V_IN"], ly, 64.0, 93.5, 64.0, 99.0, 2.10)
            router.add_track_and_mark("+24V_IN", nc["+24V_IN"], ly, 64.0, 99.0, 71.2, 99.0, 1.80)
            router.add_track_and_mark("+24V_IN", nc["+24V_IN"], ly, 71.2, 99.0, 71.2, 112.2, 1.80)
            router.add_track_and_mark("+24V_IN", nc["+24V_IN"], ly, 71.2, 112.2, 67.8, 112.2, 1.80)
        for vx24, vy24 in [(64.0, 93.5), (64.0, 99.0), (67.5, 99.0), (71.2, 99.0), (71.2, 105.0), (71.2, 112.2)]:
            router.add_via_and_mark("+24V_IN", nc["+24V_IN"], vx24, vy24, 0.85, 0.45)

        # +48V_Q1..Q4 turn @ Y=82.4..84.8 (3.2mm below F1/F5 AND 3.2mm above F6..F9.1!)
        pwr_fx = [21.2, 36.8, 52.4, 68.0]
        lanes_48v = [31.25, 39.75, 48.25, 57.5]
        for qi in range(4):
            f_x = 39.0 + qi * 7.0
            lane = lanes_48v[qi]
            jx = pwr_fx[qi]
            net_48 = f"+48V_Q{qi + 1}"
            nc_48 = nc[net_48]
            ex = jx + 3.5
            router.add_track_and_mark(net_48, nc_48, li_f, f_x, 79.185, f_x, 82.4, 1.50)
            router.add_track_and_mark(net_48, nc_48, li_f, f_x, 82.4, lane, 84.8, 1.50)
            router.add_track_and_mark(net_48, nc_48, li_f, lane, 84.8, lane, 117.5, 1.50)
            router.add_track_and_mark(net_48, nc_48, li_f, lane, 117.5, ex, 120.5, 1.50)
            router.add_track_and_mark(net_48, nc_48, li_f, ex, 120.5, ex, 130.0, 1.50)
            router.add_track_and_mark(net_48, nc_48, li_f, ex, 130.0, jx, 130.0, 1.50)

        # +24V_Q1..Q4 strictly on B.Cu: Y=115.8 / 118.4 (100% clear of J_24V_IN.2 @ 112.2!)
        y_jogs_24 = [115.8, 118.4, 118.4, 115.8]
        for qi in range(4):
            f_x = 27.0 + qi * 8.5
            jx = pwr_fx[qi]
            net_24 = f"+24V_Q{qi + 1}"
            nc_24 = nc[net_24]
            p4_x, p4_y = jx, 124.5
            p3_x, p3_y = jx - 8.4, 130.0
            wx = jx - 11.6
            y_jog = y_jogs_24[qi]
            router.add_track_and_mark(net_24, nc_24, li_b, f_x, 111.11, f_x, y_jog, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, f_x, y_jog, p4_x, y_jog, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, p4_x, y_jog, p4_x, p4_y, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, p4_x, p4_y, p4_x, 120.8, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, p4_x, 120.8, wx, 120.8, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, wx, 120.8, wx, p3_y, 1.80)
            router.add_track_and_mark(net_24, nc_24, li_b, wx, p3_y, p3_x, p3_y, 1.80)

        # +24V_CPAP: F5.2 (32.0, 72.815) -> via (32.0, 71.0) -> B.Cu (32.0, 74.6) -> (22.6, 74.6..93.8) -> J_CPAP_N/S.1
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_f, 32.0, 72.815, 32.0, 71.0, 1.60)
        router.add_via_and_mark("+24V_CPAP", nc["+24V_CPAP"], 32.0, 71.0, 0.85, 0.45)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 32.0, 71.0, 32.0, 74.6, 1.80)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 32.0, 74.6, 22.6, 74.6, 1.80)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 22.6, 74.6, 22.6, 93.8, 1.80)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 22.6, 93.8, 14.5, 93.8, 1.80)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 14.5, 93.8, 14.5, 98.0, 1.80)
        router.add_track_and_mark("+24V_CPAP", nc["+24V_CPAP"], li_b, 14.5, 98.0, 14.5, 112.0, 1.80)

        # +5V1 Bus: stitched into In2.Cu +5V1 plane; J_RPI.2/4 via cleanly between columns @ (15.50, 80.36)!
        l_p2 = ctx["pad_lookup"][("L_BUCK", "2")]
        cb1 = ctx["pad_lookup"][("C_BULK_5V", "1")]
        cb2 = ctx["pad_lookup"][("C_BULK_5V", "2")]
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, l_p2.x, l_p2.y, l_p2.x, 65.5, 1.80)
        router.add_via_and_mark("+5V1", nc["+5V1"], l_p2.x, 65.5, 0.85, 0.45)
        router.add_via_and_mark("+5V1", nc["+5V1"], l_p2.x - 1.4, 65.5, 0.85, 0.45)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, l_p2.x, 65.5, l_p2.x - 1.4, 65.5, 1.80)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, cb1.x, cb1.y, cb1.x, 63.0, 1.40)
        router.add_via_and_mark("+5V1", nc["+5V1"], cb1.x, 63.0, 0.75, 0.35)
        router.add_track_and_mark("GND", nc["GND"], li_f, cb2.x, cb2.y, cb2.x, 63.0, 1.40)
        router.add_via_and_mark("GND", nc["GND"], cb2.x, 63.0, 0.75, 0.35)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, 14.23, 79.09, 14.23, 81.63, 1.10)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_b, 14.23, 79.09, 14.23, 81.63, 1.10)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, 14.23, 79.09, 15.50, 80.36, 0.60)
        router.add_track_and_mark("+5V1", nc["+5V1"], li_f, 14.23, 81.63, 15.50, 80.36, 0.60)
        router.add_via_and_mark("+5V1", nc["+5V1"], 15.50, 80.36, 0.60, 0.30)

        # ------------------------------------------------------------------
        # 5. Matched Zero-Crossing F.Cu CAN Differential Pair (East of X=68 / South of Y=31)
        # ------------------------------------------------------------------
        can_ys = [(33.0, 36.0), (46.0, 49.0), (59.0, 62.0), (72.0, 75.0)]
        for i in range(3):
            y1h, y1l = can_ys[i]
            y2h, y2l = can_ys[i + 1]
            router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 75.0, y1h, 73.4, y1h, 0.24)
            router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 73.4, y1h, 73.4, y2h, 0.24)
            router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 73.4, y2h, 75.0, y2h, 0.24)
            router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 75.0, y1l, 76.55, y1l, 0.24)
            router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 76.55, y1l, 76.55, y2l, 0.24)
            router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 76.55, y2l, 75.0, y2l, 0.24)
        dc_1 = ctx["pad_lookup"][("D_CAN_ESD", "1")]
        dc_2 = ctx["pad_lookup"][("D_CAN_ESD", "2")]
        dc_3 = ctx["pad_lookup"][("D_CAN_ESD", "3")]
        rch_1 = ctx["pad_lookup"][("R_CAN_H", "1")]
        rch_2 = ctx["pad_lookup"][("R_CAN_H", "2")]
        rcl_1 = ctx["pad_lookup"][("R_CAN_L", "1")]
        rcl_2 = ctx["pad_lookup"][("R_CAN_L", "2")]
        cs_1 = ctx["pad_lookup"][("C_CAN_SPLIT", "1")]
        cs_2 = ctx["pad_lookup"][("C_CAN_SPLIT", "2")]
        jp_1 = ctx["pad_lookup"][("JP_CAN_TERM", "1")]
        jp_2 = ctx["pad_lookup"][("JP_CAN_TERM", "2")]

        router.add_track_and_mark("GND", nc["GND"], li_f, dc_3.x, dc_3.y, dc_3.x + 1.3, dc_3.y, 0.25)
        router.add_via_and_mark("GND", nc["GND"], dc_3.x + 1.3, dc_3.y, 0.55, 0.25)
        router.add_track_and_mark("GND", nc["GND"], li_f, cs_2.x, cs_2.y, cs_2.x + 1.1, cs_2.y, 0.25)
        router.add_via_and_mark("GND", nc["GND"], cs_2.x + 1.1, cs_2.y, 0.55, 0.25)

        router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 75.0, 33.0, 73.4, 33.0, 0.24)
        router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 73.4, 33.0, 73.4, dc_1.y, 0.24)
        router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 73.4, dc_1.y, dc_1.x, dc_1.y, 0.24)
        router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, 73.4, 29.5, rch_1.x, 29.5, 0.24)
        router.add_track_and_mark("CAN_H", nc["CAN_H"], li_f, rch_1.x, 29.5, rch_1.x, rch_1.y, 0.24)

        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 75.0, 36.0, 76.55, 36.0, 0.24)
        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 76.55, 36.0, 76.55, dc_2.y, 0.24)
        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 76.55, dc_2.y, dc_2.x, dc_2.y, 0.24)
        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, jp_2.x, jp_2.y, 71.8, jp_2.y, 0.24)
        router.add_via_and_mark("CAN_L", nc["CAN_L"], 71.8, jp_2.y, 0.55, 0.25)
        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_b, 71.8, jp_2.y, 77.50, jp_2.y, 0.24)
        router.add_via_and_mark("CAN_L", nc["CAN_L"], 77.50, jp_2.y, 0.55, 0.25)
        router.add_track_and_mark("CAN_L", nc["CAN_L"], li_f, 77.50, jp_2.y, 76.55, jp_2.y, 0.24)

        router.add_track_and_mark("CAN_L_SW", nc["CAN_L_SW"], li_f, jp_1.x, jp_1.y, rcl_2.x, jp_1.y, 0.20)
        router.add_track_and_mark("CAN_L_SW", nc["CAN_L_SW"], li_f, rcl_2.x, jp_1.y, rcl_2.x, rcl_2.y, 0.20)

        router.add_track_and_mark("CAN_SPLIT", nc["CAN_SPLIT"], li_f, cs_1.x, cs_1.y, cs_1.x, 35.3, 0.20)
        router.add_track_and_mark("CAN_SPLIT", nc["CAN_SPLIT"], li_f, cs_1.x, 35.3, rcl_1.x, 35.3, 0.20)
        router.add_track_and_mark("CAN_SPLIT", nc["CAN_SPLIT"], li_f, rcl_1.x, 35.3, rcl_1.x, rcl_1.y, 0.20)
        router.add_track_and_mark("CAN_SPLIT", nc["CAN_SPLIT"], li_f, rcl_1.x, 35.3, rch_2.x, 35.3, 0.20)
        router.add_track_and_mark("CAN_SPLIT", nc["CAN_SPLIT"], li_f, rch_2.x, 35.3, rch_2.x, rch_2.y, 0.20)

        # 6. Clean Silkscreen Legends + B.SilkS Kapton Assembly Note
        router.place_silk_text_clean("QUADRINATOR SPINE HAT v1.1", 42.5, 117.5, size_mm=1.00)
        router.place_silk_text_clean("48V IN", 75.5, 80.5, size_mm=0.85)
        router.place_silk_text_clean("24V IN", 76.5, 119.0, size_mm=0.85)
        router.place_silk_text_clean("J_RPI B.Cu (GPIO)", 24.0, 92.5, size_mm=0.85, layer="B.SilkS")
        router.place_silk_text_clean("APPLY 0.25mm KAPTON PAD OVER RPI4 USB3/RJ45", 40.0, 16.5, size_mm=0.85, layer="B.SilkS")

    res = pcb.build(
        out_dir, sch,
        route_hook=_custom_routes,
        auto_route_remaining=False,
        skip_nets=[
            "+48V_Q1", "+48V_Q2", "+48V_Q3", "+48V_Q4",
            "+24V_Q1", "+24V_Q2", "+24V_Q3", "+24V_Q4",
            "+24V_CPAP", "+24V_F10", "+24V_BUCK", "BUCK_SW", "BUCK_DAMP_MID",
            "LC_SIG_N", "LC_SIG_P", "+3V3_ANA", "LC_SUM_N", "LC_SUM_P",
            "ESTOP_GPIO17", "ESTOP_PAD", "LED_STAT", "LED_STAT_A",
            "BUCK_EN", "BUCK_RT", "BUCK_BOOT", "BUCK_COMP", "BUCK_COMP_M", "BUCK_FB",
            "SPI0_MOSI", "SPI0_MISO", "SPI0_SCLK", "ADC_CS", "ADC_DRDY",
            "Z_PROBE_RPI", "AGND", "CAN_H", "CAN_L", "CAN_L_SW", "CAN_SPLIT",
        ],
        export_manufacturing=export_manufacturing,
        export_renders=export_renders,
        fail_on_erc_drc=True,
    )

    # Programmatic Assertion of EXACT J_RPI B.Cu Pad Coordinates & Board Dimensions
    geom = extract_pcb_geometry(res["pcb_path"])
    assert abs((geom.bbox_mm[2] - geom.bbox_mm[0]) - 85.0) <= 0.05, f"Board width mismatch: {geom.bbox_mm}"
    assert abs((geom.bbox_mm[3] - geom.bbox_mm[1]) - 145.0) <= 0.05, f"Board height mismatch: {geom.bbox_mm}"
    rpi_fp = geom.footprint_by_ref("J_RPI")
    assert rpi_fp is not None, "J_RPI footprint missing"
    rpi_pads = {p.number: (p.x, p.y) for p in rpi_fp.pads}
    for pnum, exp in [("1", (16.77, 81.63)), ("2", (14.23, 81.63)), ("39", (16.77, 33.37)), ("40", (14.23, 33.37))]:
        px, py = rpi_pads[pnum]
        assert abs(px - exp[0]) <= 0.05 and abs(py - exp[1]) <= 0.05, (
            f"J_RPI.{pnum} mismatch: got ({px:.2f}, {py:.2f}), expected {exp}"
        )

    # ------------------------------------------------------------------
    # 3. Multi-Physics IR/Thermal, EM/SI/Eye/PDN & ngspice Verification
    # ------------------------------------------------------------------
    ir_list, th_res = solve_coupled_electro_thermal(
        geom,
        [
            {"net": "+48V_IN", "source_pads": ["J_48V_IN.2"], "sinks": {"F1.1": 1.8, "F2.1": 1.8, "F3.1": 1.8, "F4.1": 1.8}, "v_nom_v": 48.0, "dx_mm": 0.50},
            {"net": "+24V_IN", "source_pads": ["J_24V_IN.2"], "sinks": {"F5.1": 4.0, "F6.1": 4.5, "F7.1": 4.5, "F8.1": 4.5, "F9.1": 4.5, "F10.1": 1.2}, "v_nom_v": 24.0, "dx_mm": 0.50},
            {"net": "+5V1", "source_pads": ["L_BUCK.2"], "sinks": {"J_RPI.2": 2.0, "J_RPI.4": 2.0}, "v_nom_v": 5.1, "dx_mm": 0.50},
        ],
        component_power_w={"U_BUCK": 1.4, "D_CATCH": 0.6, "L_BUCK": 0.45, "U_LDO": 0.12},
        t_amb_c=45.0,
        h_conv_top_w_m2k=11.0,
        h_conv_bot_w_m2k=9.0,
    )
    hv_audit = audit_hv_clearance_creepage(
        geom,
        {"+48V_IN": 48.0, "+48V_Q1": 48.0, "+48V_Q2": 48.0, "+48V_Q3": 48.0, "+48V_Q4": 48.0, "+24V_IN": 24.0, "+5V1": 5.1, "GND": 0.0, "CAN_H": 3.5},
        standard="IPC2221B",
        min_delta_v=20.0,
    )
    plot_pcb_power_thermal_dashboard(
        geom, ir_list[0], th_res, hv_audit,
        out_dir / "exports" / "central_spine_power_thermal.png",
        board_name="Quadrinator Central Spine RPi HAT (48V + 24V + 5.1V)",
        all_ir=ir_list,
    )

    hs_audit = audit_pcb_high_speed(
        geom,
        [
            {
                "name": "CAN_Bus_1Mbps",
                "nets": ["CAN_H", "CAN_L"],
                "z_target_ohm": 110.0,
                "z_tol_pct": 18.0,
                "bitrate_gbps": 0.005,
                "rise_time_ps": 35000.0,
                "swing_mv": 2000.0,
                "max_skew_mm": 25.0,
                "max_crosstalk_pct": 5.0,
                "min_eye_height_mv": 800.0,
                "min_eye_width_ui": 0.70,
                "ref_net": "GND",
            },
            {
                "name": "SPI0_ADS1220_CLK",
                "nets": ["SPI0_SCLK"],
                "z_target_ohm": 50.0,
                "z_tol_pct": 15.0,
                "bitrate_gbps": 0.05,
                "rise_time_ps": 3000.0,
                "swing_mv": 3300.0,
                "max_crosstalk_pct": 5.0,
                "min_eye_height_mv": 1500.0,
                "min_eye_width_ui": 0.70,
                "ref_net": "GND",
            },
        ],
    )
    pdn_audit = audit_pdn_impedance(
        geom,
        [
            {
                "name": "+5V1_RPi",
                "net": "+5V1",
                "gnd_net": "GND",
                "v_nom_v": 5.1,
                "i_transient_a": 2.5,
                "ripple_pct": 3.0,
                "f_max_hz": 50e6,
            },
            {
                "name": "+3V3_ANA",
                "net": "+3V3_ANA",
                "gnd_net": "AGND",
                "v_nom_v": 3.3,
                "i_transient_a": 0.25,
                "ripple_pct": 1.5,
                "r_vrm_ohm": 0.04,
                "l_vrm_uh": 0.02,
                "f_max_hz": 50e6,
            },
        ],
    )
    plot_pcb_em_si_dashboard(
        hs_audit, pdn_audit,
        out_dir / "exports" / "central_spine_em_si.png",
        board_name="Quadrinator Central Spine RPi HAT",
    )

    emi_res = run_live_ngspice_emi_suite(
        {
            "v_bus_nom_v": 24.0,
            "v_bus_min_v": 21.6,
            "v_bus_max_v": 26.4,
            "surge_peak_v": 42.0,
            "converter_abs_max_v": 60.0,
            "tvs_vbr_v": 31.1,
            "tvs_rs_ohm": 0.35,
            "converter_power_w": 22.0,
            "l_cm_mh": 0.0,
            "c_y_total_nf": 0.0,
            "c_x0_uf": 10.0,
            "l_cm_dm_uh": 0.0,
            "r_cm_dm_ohm": 0.0,
            "l_dm_uh": 10.0,
            "r_dm_ohm": 0.021,
            "c_damp_uf": 100.0,
            "r_damp_ohm": 0.47,
            "c_hf1_uf": 10.0,
            "c_hf2_nf": 100.0,
            "f_sw1_khz": 538.0,
            "i_sw1_pp_a": 1.0,
            "f_sw2_khz": 100.0,
            "i_sw2_pp_a": 0.25,
            "rails": [
                {"name": "+5V1_RPi_Buck", "v_nom_v": 5.1, "v_min_limit_v": 4.85, "r_out_ohm": 0.012, "l_out_uh": 0.4, "c_bulk_uf": 220.0, "r_esr_ohm": 0.015, "c_hf_uf": 44.0, "i_base_a": 1.5, "i_step_a": 2.5, "critical": True},
                {"name": "+3V3_ANA_LDO", "v_nom_v": 3.3, "v_min_limit_v": 3.15, "r_out_ohm": 0.025, "l_out_uh": 0.2, "c_bulk_uf": 10.0, "r_esr_ohm": 0.015, "c_hf_uf": 2.2, "i_base_a": 0.05, "i_step_a": 0.25, "critical": True},
            ],
        },
        out_dir / "exports" / "ngspice_emi",
        board_name="central_spine_hat",
    )

    mb_ok = float(emi_res.get("emi_ac", {}).get("middlebrook_margin_db", 0.0)) >= 6.0
    cispr_ok = float(emi_res.get("cispr32_fft", {}).get("min_margin_below_class_b_avg_db", 0.0)) >= 6.0
    tvs_ok = float(emi_res.get("surge_transient", {}).get("headroom_below_75v_v", 0.0)) >= 5.0
    rails_ok = all(
        float(r.get("v_min_v", 0.0)) >= float(r.get("v_min_limit_v", 0.0))
        for r in emi_res.get("load_step_and_leak", {}).get("rails", [])
    )
    res["physics"] = {
        "ir_drops_mv": {r.net_name: round(r.v_drop_mv, 2) for r in ir_list},
        "j_max_a_mm2": {r.net_name: round(r.j_max_a_mm2, 2) for r in ir_list},
        "peak_board_temp_c": round(th_res.t_max_c, 2),
        "hv_violations": len(hv_audit.violations),
        "hs_pass": all(bool(h.get("passed")) for h in hs_audit),
        "pdn_pass": all(bool(p.get("passed")) for p in pdn_audit),
        "emi_pass": mb_ok and cispr_ok and tvs_ok and rails_ok,
        "elapsed_s": round(time.perf_counter() - t0, 2),
    }
    (out_dir / "central_spine_verification_summary.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-renders", action="store_true")
    ap.add_argument("--no-mfg", action="store_true")
    args = ap.parse_args()
    out = build_central_spine_hat(
        Path(__file__).resolve().parent,
        export_renders=not args.no_renders,
        export_manufacturing=not args.no_mfg,
    )
    print(json.dumps({
        "erc_errors": out["erc_errors"], "erc_warnings": out["erc_warnings"],
        "drc_errors": out["drc_errors"], "drc_warnings": out["drc_warnings"],
        "unconnected_items": out["unconnected_items"], "parity_errors": out["parity_errors"],
        "physics": out["physics"],
    }, indent=2))
