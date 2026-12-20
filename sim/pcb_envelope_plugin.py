"""VeriMent Project-Local Solver Plugin: Quadrinator PCB-to-CAD Mechanical Envelope."""

from __future__ import annotations

from pathlib import Path
import time
from typing import List

from env_core.registry import REGISTRY
from env_core.schema import ArtifactRef, Culprit, DesignIR, GradeCard, Metric, Status, Tier

from eda.verify_mechanical_envelope import run_mechanical_envelope_audit


@REGISTRY.register(
    solver_id="quadrinator_pcb_envelope",
    check_ids=["elec.pcb_mechanical_envelope"],
    tier=Tier.T1_LIVE_GEOM,
    description="Live KiCad PCB & STEP Z-envelope, RPi4 USB3/RJ45 B.Cu keepout, and M2.5 screw keepout check.",
)
def run_quadrinator_pcb_envelope(design: DesignIR, out_dir: Path) -> List[GradeCard]:
    t0 = time.perf_counter()
    report = run_mechanical_envelope_audit(design.project_root, write_json=True)
    hat = report["central_spine_hat"]
    th = report["toolhead_breakout"]

    hat_step_z = float((hat.get("step_bbox_mm") or {}).get("z_max", 999.0))
    th_step_z = float((th.get("step_bbox_mm") or {}).get("z_max", 999.0))
    hat_eff_z = float(hat.get("effective_max_z_mm", max(hat_step_z, float(hat["tallest_top_component_mm"]))))
    th_eff_z = float(th.get("effective_max_z_mm", max(th_step_z, float(th["tallest_top_component_mm"]))))
    hat_mated_mm = float(hat.get("rpi_mated_stack_spacing_mm", 0.0))
    hat_ma = hat.get("step_model_audit") or {}
    th_ma = th.get("step_model_audit") or {}
    hat_cov_pct = round(100.0 * (hat_ma.get("step_files_on_disk_count", 0) + hat_ma.get("wrl_only_on_disk_count", 0)) / max(1, hat_ma.get("total_real_footprints", 1)), 1)
    th_cov_pct = round(100.0 * (th_ma.get("step_files_on_disk_count", 0) + th_ma.get("wrl_only_on_disk_count", 0)) / max(1, th_ma.get("total_real_footprints", 1)), 1)

    metrics = [
        Metric(
            name="hat_tallest_component_mm",
            value=hat["tallest_top_component_mm"],
            unit="mm",
            limit="<= 14.50",
            margin=round((14.50 - hat["tallest_top_component_mm"]) / 14.50, 3),
            status=Status.PASS if hat["checks"]["component_height_within_14_5mm"] else Status.FAIL,
        ),
        Metric(
            name="hat_effective_max_z_mm",
            value=hat_eff_z,
            unit="mm",
            limit="<= 14.50",
            margin=round((14.50 - hat_eff_z) / 14.50, 3),
            status=Status.PASS if hat["checks"]["step_z_within_14_5mm"] else Status.FAIL,
        ),
        Metric(
            name="hat_rpi_mated_stack_spacing_mm",
            value=hat_mated_mm,
            unit="mm",
            limit=">= 16.00",
            margin=round((hat_mated_mm - 16.00) / 16.00, 3),
            status=Status.PASS if hat["checks"]["rpi_mated_stack_clears_16mm"] else Status.FAIL,
        ),
        Metric(
            name="hat_step_models_on_disk_pct",
            value=hat_cov_pct,
            unit="%",
            limit="info (stock KiCad 3dmodels)",
            margin=None,
            status=Status.WARN if hat_cov_pct < 100.0 else Status.PASS,
        ),
        Metric(
            name="hat_rpi4_bcu_keepout_violations",
            value=len(hat["rpi4_bcu_keepout_violations"]),
            unit="count",
            limit="0",
            margin=1.0 if not hat["rpi4_bcu_keepout_violations"] else -1.0,
            status=Status.PASS if hat["checks"]["rpi4_bcu_keepout_clean"] else Status.FAIL,
        ),
        Metric(
            name="hat_m25_screw_min_non_gnd_clearance_mm",
            value=hat["m25_screw_min_non_gnd_clearance_mm"],
            unit="mm",
            limit=">= 3.20",
            margin=round((hat["m25_screw_min_non_gnd_clearance_mm"] - 3.20) / 3.20, 3),
            status=Status.PASS if hat["checks"]["m25_screw_keepout_non_gnd_clean"] else Status.FAIL,
        ),
        Metric(
            name="toolhead_tallest_component_mm",
            value=th["tallest_top_component_mm"],
            unit="mm",
            limit="<= 12.00",
            margin=round((12.00 - th["tallest_top_component_mm"]) / 12.00, 3),
            status=Status.PASS if th["checks"]["component_height_within_12mm"] else Status.FAIL,
        ),
        Metric(
            name="toolhead_effective_max_z_mm",
            value=th_eff_z,
            unit="mm",
            limit="<= 12.00",
            margin=round((12.00 - th_eff_z) / 12.00, 3),
            status=Status.PASS if th["checks"]["step_z_within_12mm"] else Status.FAIL,
        ),
        Metric(
            name="toolhead_step_models_on_disk_pct",
            value=th_cov_pct,
            unit="%",
            limit="info (stock KiCad 3dmodels)",
            margin=None,
            status=Status.WARN if th_cov_pct < 100.0 else Status.PASS,
        ),
        Metric(
            name="toolhead_m25_screw_min_clearance_mm",
            value=th["m25_screw_min_clearance_mm"],
            unit="mm",
            limit=">= 3.20",
            margin=round((th["m25_screw_min_clearance_mm"] - 3.20) / 3.20, 3),
            status=Status.PASS if th["checks"]["m25_screw_keepout_all_copper_clean"] else Status.FAIL,
        ),
    ]

    culprits: List[Culprit] = []
    for sub in (hat, th):
        bname = sub["board"]
        for chk, ok in sub["checks"].items():
            if not ok:
                culprits.append(Culprit(bname, f"Envelope check failed: {chk}", Status.FAIL))
        for ref_msg in sub.get("unmapped_footprints", []):
            culprits.append(Culprit(bname, f"Unmapped footprint height: {ref_msg}", Status.FAIL))
        for vmsg in sub.get("rpi4_bcu_keepout_violations", []):
            culprits.append(Culprit(bname, vmsg, Status.FAIL))
        for smsg in sub.get("m25_screw_violations", []):
            culprits.append(Culprit(bname, smsg, Status.FAIL))

    passed = bool(report["passed"])
    min_margin = min((m.margin for m in metrics if m.margin is not None), default=0.0)
    audit_json = design.project_root / "eda" / "mechanical_envelope_audit.json"
    summary = (
        f"HAT {hat['dims_mm'][0]:.0f}x{hat['dims_mm'][1]:.0f}mm (max comp {hat['tallest_top_component_mm']:.2f}mm, "
        f"STEP z_max={hat_step_z:.2f}mm <= 14.5mm, RPi4 B.Cu viol={len(hat['rpi4_bcu_keepout_violations'])}, "
        f"M2.5 clr={hat['m25_screw_min_non_gnd_clearance_mm']:.2f}mm); "
        f"Toolhead {th['dims_mm'][0]:.0f}x{th['dims_mm'][1]:.0f}mm (max comp {th['tallest_top_component_mm']:.2f}mm, "
        f"STEP z_max={th_step_z:.2f}mm <= 12.0mm, M2.5 clr={th['m25_screw_min_clearance_mm']:.2f}mm)."
    )
    return [
        GradeCard(
            check_id="elec.pcb_mechanical_envelope",
            title="PCB-to-CAD Mechanical Envelope, RPi4 Keepout & Fastener Clearance Gate",
            discipline="power",
            tier=Tier.T1_LIVE_GEOM,
            status=Status.PASS if passed else Status.FAIL,
            summary=summary,
            solver="quadrinator_pcb_envelope",
            backend="python-kicad-step",
            margin=min_margin,
            elapsed_s=round(time.perf_counter() - t0, 3),
            metrics=metrics,
            culprits=culprits,
            artifacts=[ArtifactRef("Mechanical Envelope Audit JSON", str(audit_json), "json")],
            raw=report,
        )
    ]
