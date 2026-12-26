"""Quadrinator Passive Toolhead Breakout PCB Generator & Multi-Physics Verifier.

Synced 1:1 with locked mechanical CAD (`cad/parts/00_ref_toolhead_pcb.sc`,
`cad/build_v5_toolhead.py`) and LCSC Harness RFQ (`H-Q-UMB`):
  - Outline: 32.0 x 22.0 mm, R=1.5 mm corners, 2-Layer 2 oz Cu (`JLC_2L_2OZ`)
  - Mounting: 2x M2.5 non-plated/clearance holes at (3.0, 11.0) & (29.0, 11.0) [26 mm pitch]
  - J1: Molex Micro-Fit 3.0 6P Vertical (`43045-0612`) at North-Center
        P1=HEATER_+24V, P2=HEATER_PD7-, P3=NTC_PA2, P4=NTC_GND, P5=FAN_+24V, P6=FAN_PB7-
  - J2: Molex Micro-Fit 3.0 2P Vertical (`43650-0215`) CHC XL 128W (5.3A) heater header
  - J3: JST-XH 2P Vertical (`B2B-XH-A(LF)(SN)`) 100K NTC / PT1000 thermistor header
  - J4: JST-XH 2P Vertical (`B2B-XH-A(LF)(SN)`) 2510 axial cooling fan header + D_FAN SOD-123 flyback
  - C_NTC: 0603 C0G 10 nF thermistor filter cap + FID1..2 panel fiducials
"""

from __future__ import annotations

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
from solvers.pcb_em_si import audit_pcb_high_speed, plot_pcb_em_si_dashboard
from solvers.pcb_extractor import extract_pcb_geometry
from solvers.pcb_physics import (
    audit_hv_clearance_creepage,
    plot_pcb_power_thermal_dashboard,
    solve_coupled_electro_thermal,
)


def build_toolhead_breakout(out_dir: Path, *, export_renders: bool = True) -> dict:
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()

    # ------------------------------------------------------------------
    # 1. Schematic & Design Rules
    # ------------------------------------------------------------------
    sch = SchematicBuilder(
        "toolhead_breakout",
        title="Quadrinator Passive Toolhead Breakout PCB (Rev 1.0)",
        rev="1.0",
        company="Quadrinator Hardware",
        comments=[
            "32.0 x 22.0 mm 2-Layer 2oz Cu (JLC_2L_2OZ) — Synced to 00_ref_toolhead_pcb.sc & H-Q-UMB",
            "J1 6P Micro-Fit: P1=HEATER_+24V, P2=HEATER_PD7-, P3=NTC_PA2, P4=NTC_GND, P5=FAN_+24V, P6=FAN_PB7-",
            "2x M2.5 mounting holes @ (3.0, 11.0) and (29.0, 11.0), >= 2.52 mm bottom standoff clearance",
        ],
    )

    sch.add_netclass(NetClassSpec(
        "HEATER_PWR", clearance=0.35, track_width=1.80, via_diameter=0.80, via_drill=0.40,
        patterns=["HEATER_+24V", "HEATER_PD7-"], priority=1,
    ))
    sch.add_netclass(NetClassSpec(
        "FAN_24V", clearance=0.35, track_width=0.65, via_diameter=0.70, via_drill=0.30,
        patterns=["FAN_+24V", "FAN_PB7-"], priority=2,
    ))
    sch.add_netclass(NetClassSpec(
        "NTC_ANA", clearance=0.30, track_width=0.30, via_diameter=0.55, via_drill=0.25,
        patterns=["NTC_PA2", "NTC_GND"], priority=3,
    ))
    sch.design_rules.update({
        "min_clearance": 0.25,
        "min_copper_edge_clearance": 0.50,
        "min_hole_clearance": 0.25,
        "min_track_width": 0.25,
        "min_via_diameter": 0.50,
        "min_via_drill": 0.25,
    })
    sch.add_drc_rule(CustomDRCRule(
        "Power24V_to_NTC_Isolation",
        "(A.NetClass == 'HEATER_PWR' || A.NetClass == 'FAN_24V') && B.NetClass == 'NTC_ANA'",
        ["clearance (min 0.70mm)"],
    ))

    sch.add_section_box(22.86, 20.32, 238.76, 170.18, "QUADRINATOR PASSIVE TOOLHEAD BREAKOUT (32 x 22 mm, 2oz Cu)")

    # Mechanical M2.5 Mounting Holes + 2x Panel Fiducials
    sch.place("Mechanical:MountingHole", "H1", "M2.5_Mount_W", "MountingHole:MountingHole_2.7mm_M2.5", 38.10, 40.64)
    sch.place("Mechanical:MountingHole", "H2", "M2.5_Mount_E", "MountingHole:MountingHole_2.7mm_M2.5", 63.50, 40.64)
    sch.place("Mechanical:Fiducial", "FID1", "FID_NW", "Fiducial:Fiducial_1mm_Mask2mm", 38.10, 25.40)
    sch.place("Mechanical:Fiducial", "FID2", "FID_NE", "Fiducial:Fiducial_1mm_Mask2mm", 63.50, 25.40)

    # J1: H-Q-UMB 6P Micro-Fit 3.0 Vertical Input (matches 00_ref_toolhead_pcb.sc)
    sch.place(
        "Connector_Generic:Conn_02x03_Top_Bottom", "J1", "Molex_MicroFit_6P_Vert",
        "Connector_Molex:Molex_Micro-Fit_3.0_43045-0612_2x03_P3.00mm_Vertical",
        63.50, 96.52, mpn="43045-0612", lcsc="C234188",
    )
    sch.auto_stub_label("J1", "1", "HEATER_+24V", 10.16)
    sch.auto_stub_label("J1", "2", "HEATER_PD7-", 10.16)
    sch.auto_stub_label("J1", "3", "NTC_PA2", 10.16)
    sch.auto_stub_label("J1", "4", "NTC_GND", 10.16)
    sch.auto_stub_label("J1", "5", "FAN_+24V", 10.16)
    sch.auto_stub_label("J1", "6", "FAN_PB7-", 10.16)

    # J2: CHC XL 128W 24V Heater Output (3.0 mm 2P Vertical)
    sch.place(
        "Connector_Generic:Conn_01x02", "J2", "CHC_XL_Heater_5.3A",
        "Connector_Molex:Molex_Micro-Fit_3.0_43650-0215_1x02_P3.00mm_Vertical",
        165.10, 50.80, mpn="43650-0215", lcsc="C293740",
    )
    sch.auto_stub_label("J2", "1", "HEATER_+24V", 10.16)
    sch.auto_stub_label("J2", "2", "HEATER_PD7-", 10.16)

    # J3: 100K NTC / PT1000 Thermistor Header + C_NTC C0G RC filter
    sch.place(
        "Connector_Generic:Conn_01x02", "J3", "JST_XH_2P_NTC",
        "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
        165.10, 96.52, mpn="B2B-XH-A(LF)(SN)", lcsc="C158012",
    )
    sch.auto_stub_label("J3", "1", "NTC_PA2", 10.16)
    sch.auto_stub_label("J3", "2", "NTC_GND", 10.16)
    sch.place(
        "Device:C", "C_NTC", "10nF_C0G", "Capacitor_SMD:C_0603_1608Metric",
        198.12, 96.52, mpn="C0603X103F3GACAUTO", lcsc="C3863450",
    )
    sch.auto_stub_label("C_NTC", "1", "NTC_PA2", 6.35)
    sch.auto_stub_label("C_NTC", "2", "NTC_GND", 6.35)

    # J4: 2510 Heatsink Fan Header + D_FAN Flyback Protection Diode (B5819W)
    sch.place(
        "Connector_Generic:Conn_01x02", "J4", "JST_XH_2P_Fan2510",
        "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
        165.10, 142.24, mpn="B2B-XH-A(LF)(SN)", lcsc="C158012",
    )
    sch.auto_stub_label("J4", "1", "FAN_+24V", 10.16)
    sch.auto_stub_label("J4", "2", "FAN_PB7-", 10.16)
    sch.place(
        "Device:D_Schottky", "D_FAN", "B5819W", "Diode_SMD:D_SOD-123",
        198.12, 142.24, rot=90, mpn="B5819W", lcsc="C8598",
        desc="Freewheeling inductive clamp across 24V 2510 fan PWM low-side FET",
    )
    sch.auto_stub_label("D_FAN", "1", "FAN_+24V", 6.35)
    sch.auto_stub_label("D_FAN", "2", "FAN_PB7-", 6.35)

    pre_erc = sch.pre_erc_check()
    assert not pre_erc, f"Toolhead schematic pre-ERC check failed: {pre_erc}"

    # ------------------------------------------------------------------
    # 2. PCB Layout (`32.0 x 22.0 mm`, JLC_2L_2OZ)
    # ------------------------------------------------------------------
    pcb = PCBBuilder(
        "toolhead_breakout", 32.0, 22.0, corner_r_mm=1.5,
        stackup="JLC_2L_2OZ", routable_layers=["F.Cu", "B.Cu"], grid_mm=0.25,
    )
    pcb.place("H1", 3.0, 11.0, 0.0)
    pcb.place("H2", 29.0, 11.0, 0.0)
    pcb.place("FID1", 3.0, 4.0, 0.0)
    pcb.place("FID2", 29.8, 4.0, 0.0)

    # Strict R=3.2 mm M2.5 screw-head keepouts on F.Cu & B.Cu around H1 & H2 (zero copper/tracks/vias!)
    for hx, hy in [(3.0, 11.0), (29.0, 11.0)]:
        ko_poly = [
            (round(hx + 3.2 * math.cos(2.0 * math.pi * k / 16.0), 3), round(hy + 3.2 * math.sin(2.0 * math.pi * k / 16.0), 3))
            for k in range(16)
        ]
        for ko_ly in ("F.Cu", "B.Cu"):
            pcb.add_zone(ZoneSpec(
                layer=ko_ly, net="", poly_mm=ko_poly,
                is_keepout=True, keepout_copper=True, keepout_tracks=True,
                keepout_vias=True, keepout_pads=False, keepout_footprints=False,
            ))

    # J1 Vertical (43045-0612) centered at X=16.0 (Pin1=13,6; Pin2=16,6; Pin3=19,6; Pin4=13,9; Pin5=16,9; Pin6=19,9)
    pcb.place("J1", 13.0, 6.0, 0.0, show_ref_silk=False)
    pcb.place("J2", 6.2, 17.5, 0.0, show_ref_silk=False)
    pcb.place("J3", 17.0, 17.6, 0.0, show_ref_silk=False)
    pcb.place("J4", 26.2, 17.6, 0.0, show_ref_silk=False)
    # C_NTC (rot=90: Pin1 TOP, Pin2 BOT) East of J1 clearing D_FAN & H2; D_FAN NW of H2/FID2 (single-side F.Cu SMT!)
    pcb.place("C_NTC", 24.2, 7.4, 270.0)
    pcb.place("D_FAN", 25.8, 3.8, 0.0)

    # Heavy 2 oz Heater Copper Pours (`HEATER_+24V` West-Upper/SW + `HEATER_PD7-` B.Cu strictly clear of H1 keepout!)
    pcb.set_full_connect("J1", ["1", "2"])
    pcb.set_full_connect("J2", ["1", "2"])

    pcb.add_zone(ZoneSpec(
        layer="F.Cu", net="HEATER_+24V",
        poly_mm=[(6.8, 4.4), (14.2, 4.4), (14.2, 7.2), (10.6, 7.2), (8.2, 14.4), (8.2, 20.6), (5.0, 20.6), (5.0, 14.8), (6.8, 12.6)],
        clearance_mm=0.72, min_width_mm=0.30, thermal_relief=False, priority=2,
    ))
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="HEATER_+24V",
        poly_mm=[(5.0, 15.2), (7.2, 15.2), (7.2, 20.6), (5.0, 20.6)],
        clearance_mm=0.72, min_width_mm=0.30, thermal_relief=False, priority=1,
    ))
    pcb.add_zone(ZoneSpec(
        layer="B.Cu", net="HEATER_PD7-",
        poly_mm=[(8.4, 2.0), (17.2, 2.0), (17.2, 7.2), (10.8, 7.2), (10.8, 20.6), (8.4, 20.6)],
        clearance_mm=0.72, min_width_mm=0.30, thermal_relief=False, priority=2,
    ))

    pcb.add_route_rule(RouteRule("HEATER_*", width_mm=2.00, clearance_mm=0.35, via_dia_mm=0.80, via_drill_mm=0.40, priority=1))
    pcb.add_route_rule(RouteRule("FAN_*", width_mm=0.65, clearance_mm=0.25, priority=2))
    pcb.add_route_rule(RouteRule("NTC_*", width_mm=0.30, clearance_mm=0.25, priority=3))

    def _custom_routes(router, ctx):
        nc = ctx["net_codes"]
        li_f = router.layer_to_idx["F.Cu"]
        li_b = router.layer_to_idx["B.Cu"]

        # 1. HEATER_+24V: J1.1 (13.0, 6.0) -> West to X=7.2 on F.Cu (clears H1 R=3.2 keepout & B.Cu PD7-) -> SW B.Cu tie -> J2.1 (6.2, 17.5)
        router.add_track_and_mark("HEATER_+24V", nc["HEATER_+24V"], li_f, 13.0, 6.0, 7.2, 6.0, 1.50)
        router.add_track_and_mark("HEATER_+24V", nc["HEATER_+24V"], li_f, 7.2, 6.0, 7.2, 14.8, 2.00)
        router.add_track_and_mark("HEATER_+24V", nc["HEATER_+24V"], li_f, 7.2, 14.8, 6.2, 17.5, 2.00)
        router.add_track_and_mark("HEATER_+24V", nc["HEATER_+24V"], li_b, 6.2, 15.8, 6.2, 17.5, 1.80)
        router.add_via_and_mark("HEATER_+24V", nc["HEATER_+24V"], 6.2, 15.8, 0.80, 0.40)

        # 2. HEATER_PD7-: J1.2 (16.0, 6.0) -> North Y=3.0 (clears J1.1) -> (9.6, 3.0) -> (8.3, 5.0) -> (8.3, 13.4) -> J2.2 (9.2, 17.5)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_b, 16.0, 6.0, 16.0, 3.0, 1.15)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_b, 16.0, 3.0, 9.6, 3.0, 1.15)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_b, 9.6, 3.0, 8.3, 5.0, 1.25)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_b, 8.3, 5.0, 8.3, 13.4, 1.35)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_b, 8.3, 13.4, 9.2, 17.5, 1.55)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_f, 16.0, 6.0, 16.0, 3.0, 1.00)
        router.add_track_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], li_f, 16.0, 3.0, 9.6, 3.0, 1.00)
        router.add_via_and_mark("HEATER_PD7-", nc["HEATER_PD7-"], 9.6, 3.0, 0.80, 0.40)

        # 3. NTC low-crosstalk pair: C_NTC rot=270 => 1=TOP (24.2, 6.625), 2=BOT (24.2, 8.175)
        c_p1 = ctx["pad_lookup"][("C_NTC", "1")]
        c_p2 = ctx["pad_lookup"][("C_NTC", "2")]
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_f, 19.0, 6.0, 20.75, 6.0, 0.30)
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_f, 20.75, 6.0, 20.75, c_p1.y, 0.30)
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_f, 20.75, c_p1.y, c_p1.x, c_p1.y, 0.30)
        router.add_via_and_mark("NTC_PA2", nc["NTC_PA2"], 20.75, c_p1.y, 0.55, 0.25)
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_b, 20.75, c_p1.y, 20.75, 12.6, 0.30)
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_b, 20.75, 12.6, 17.0, 12.6, 0.30)
        router.add_track_and_mark("NTC_PA2", nc["NTC_PA2"], li_b, 17.0, 12.6, 17.0, 17.6, 0.30)

        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 13.0, 9.0, 13.8, 10.5, 0.35)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 13.8, 10.5, 13.8, 19.8, 0.35)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 13.8, 19.8, 19.5, 19.8, 0.35)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 19.5, 19.8, 19.5, 17.6, 0.35)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 19.5, 19.8, 23.4, 19.8, 0.30)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 23.4, 19.8, 23.4, c_p2.y, 0.30)
        router.add_via_and_mark("NTC_GND", nc["NTC_GND"], 23.2, c_p2.y, 0.55, 0.25)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_b, 23.4, c_p2.y, 23.2, c_p2.y, 0.30)
        router.add_track_and_mark("NTC_GND", nc["NTC_GND"], li_f, 23.2, c_p2.y, c_p2.x, c_p2.y, 0.30)

        # 4. 2510 Fan + Flyback Diode (D_FAN @ (25.8, 3.8): Pin 1 K=(24.15, 3.8), Pin 2 A=(27.45, 3.8)), strictly West of H2 keepout (X<=25.47 at Y~11)
        df1 = ctx["pad_lookup"][("D_FAN", "1")]
        df2 = ctx["pad_lookup"][("D_FAN", "2")]
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 16.0, 9.0, 16.0, 11.4, 0.65)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 16.0, 11.4, 14.5, 12.6, 0.65)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 14.5, 12.6, 14.5, 13.8, 0.65)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 14.5, 13.8, 24.7, 13.8, 0.65)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 24.7, 13.8, 26.2, 15.6, 0.65)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, 26.2, 15.6, 26.2, 17.6, 0.65)
        router.add_via_and_mark("FAN_+24V", nc["FAN_+24V"], 24.7, 13.8, 0.70, 0.30)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_b, 24.7, 13.8, 25.2, 10.8, 0.55)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_b, 25.2, 10.8, 25.2, 2.3, 0.55)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_b, 25.2, 2.3, df1.x, 2.3, 0.55)
        router.add_via_and_mark("FAN_+24V", nc["FAN_+24V"], df1.x, 2.3, 0.70, 0.30)
        router.add_track_and_mark("FAN_+24V", nc["FAN_+24V"], li_f, df1.x, 2.3, df1.x, df1.y, 0.55)

        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 19.0, 9.0, 19.0, 11.4, 0.65)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 19.0, 11.4, 21.8, 12.6, 0.65)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 21.8, 12.6, 25.2, 12.6, 0.65)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 25.2, 12.6, 28.7, 15.6, 0.65)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 28.7, 15.6, 28.7, 17.6, 0.65)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 25.2, 12.6, 25.2, 9.4, 0.55)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 25.2, 9.4, 26.6, 7.6, 0.55)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, 26.6, 7.6, df2.x, 5.8, 0.55)
        router.add_track_and_mark("FAN_PB7-", nc["FAN_PB7-"], li_f, df2.x, 5.8, df2.x, df2.y, 0.55)

        # Clean silkscreen legends safely on both F.SilkS and B.SilkS (>= 0.80 mm height)
        router.place_silk_text_clean("QUAD-TH", 5.2, 2.2, size_mm=0.90)
        router.place_silk_text_clean("J1", 16.0, 2.2, size_mm=0.80, layer="F.SilkS")
        router.place_silk_text_clean("J2", 7.5, 13.3, size_mm=0.80, layer="F.SilkS")
        router.place_silk_text_clean("J3", 18.2, 13.3, size_mm=0.80, layer="F.SilkS")
        router.place_silk_text_clean("J4", 26.2, 13.3, size_mm=0.80, layer="F.SilkS")
        router.place_silk_text_clean("J1", 16.0, 2.4, size_mm=0.80, layer="B.SilkS")
        router.place_silk_text_clean("J2", 7.5, 13.3, size_mm=0.80, layer="B.SilkS")
        router.place_silk_text_clean("J3", 17.0, 13.3, size_mm=0.80, layer="B.SilkS")
        router.place_silk_text_clean("J4", 26.2, 13.3, size_mm=0.80, layer="B.SilkS")
        router.place_silk_text_clean("HTR +24V/-", 7.8, 15.8, size_mm=0.80, layer="B.SilkS")
        router.place_silk_text_clean("NTC   FAN", 22.0, 16.0, size_mm=0.80, layer="B.SilkS")

    res = pcb.build(
        out_dir, sch,
        route_hook=_custom_routes,
        auto_route_remaining=False,
        export_manufacturing=True,
        export_renders=export_renders,
        fail_on_erc_drc=True,
    )

    # ------------------------------------------------------------------
    # 3. Physics & Signal Integrity Cross-Verification on Real PCB Geometry
    # ------------------------------------------------------------------
    geom = extract_pcb_geometry(res["pcb_path"])
    ir_list, th_res = solve_coupled_electro_thermal(
        geom,
        [
            {"net": "HEATER_+24V", "source_pads": ["J1.1"], "sinks": {"J2.1": 5.33}, "v_nom_v": 24.0, "dx_mm": 0.25},
            {"net": "HEATER_PD7-", "source_pads": ["J2.2"], "sinks": {"J1.2": 5.33}, "v_nom_v": 24.0, "dx_mm": 0.25},
        ],
        t_amb_c=50.0,  # worst-case enclosed warm gantry air near hotend!
        h_conv_top_w_m2k=12.0,
        h_conv_bot_w_m2k=10.0,
    )
    hv_audit = audit_hv_clearance_creepage(
        geom,
        {"HEATER_+24V": 24.0, "HEATER_PD7-": 0.0, "FAN_+24V": 24.0, "FAN_PB7-": 0.0, "NTC_PA2": 3.3, "NTC_GND": 0.0},
        standard="IPC2221B",
        min_delta_v=15.0,
    )
    plot_pcb_power_thermal_dashboard(
        geom, ir_list[0], th_res, hv_audit,
        out_dir / "exports" / "toolhead_power_thermal.png",
        board_name="Quadrinator Toolhead Breakout (5.3A / 50°C Amb)",
        all_ir=ir_list,
    )

    hs_audit = audit_pcb_high_speed(
        geom,
        [{
            "name": "NTC_Analog_Crosstalk",
            "nets": ["NTC_PA2"],
            "crosstalk_only": True,
            "rise_time_ps": 50000.0,
            "swing_mv": 3300.0,
            "max_crosstalk_pct": 1.5,
            "agg_swing_mv": 24000.0,
            "net_swings_mv": {
                "HEATER_+24V": 24000.0,
                "HEATER_PD7-": 24000.0,
                "FAN_+24V": 24000.0,
                "FAN_PB7-": 24000.0,
            },
            "ref_net": "NTC_GND",
        }],
    )
    res["physics"] = {
        "heater_pos_vdrop_mv": round(ir_list[0].v_drop_mv, 2),
        "heater_neg_vdrop_mv": round(ir_list[1].v_drop_mv, 2),
        "peak_board_temp_c": round(th_res.t_max_c, 2),
        "temp_rise_c": round(th_res.t_rise_c, 2),
        "hv_violations": len(hv_audit.violations),
        "ntc_max_crosstalk_pct": max((x["victim_swing_pct"] for x in hs_audit[0]["crosstalk"]), default=0.0),
        "ntc_crosstalk_pass": bool(hs_audit[0]["passed"]),
        "elapsed_s": round(time.perf_counter() - t0, 2),
    }
    (out_dir / "toolhead_verification_summary.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    return res


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-renders", action="store_true")
    args = ap.parse_args()
    out = build_toolhead_breakout(
        Path(__file__).resolve().parent,
        export_renders=not args.no_renders,
    )
    print(json.dumps({
        "erc_errors": out["erc_errors"], "erc_warnings": out["erc_warnings"],
        "drc_errors": out["drc_errors"], "drc_warnings": out["drc_warnings"],
        "unconnected_items": out["unconnected_items"], "parity_errors": out["parity_errors"],
        "physics": out["physics"],
    }, indent=2))
