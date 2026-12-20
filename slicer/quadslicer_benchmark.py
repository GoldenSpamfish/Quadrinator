#!/usr/bin/env python3
"""
QuadSlicer Live 10-Layout Real-Part Benchmark Suite.

Drives the live compiled Desktop QuadSlicer via its native MCP HTTP server
(127.0.0.1:13619/mcp) so every benchmark tests the EXACT C++ Smart Arrange,
Clipper2 4-quadrant slicer, support/brim seam splitter, and Rev 7.1 B-Rep
collision-avoidance + apples-to-apples 1-nozzle speedup engine.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MFG = "/mnt/c/Engineering/Quadrinator/manufacturing/stl"
BENCHY = "/mnt/c/Engineering/Quadrinator/cad/imports/3DBenchy.stl"

BENCHMARK_CASES = [
    {
        "id": "01_1x_Benchy",
        "desc": "1x 3DBenchy (compact 4-head shared)",
        "paths": [BENCHY],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "02_1x_Benchy_TreeBrim",
        "desc": "1x 3DBenchy + Tree Supports + Outer Brim",
        "paths": [BENCHY],
        "settings": {"enable_support": True, "support_type": "tree(auto)", "brim_type": "outer_only"},
    },
    {
        "id": "03_1x_Large_LGantryBox",
        "desc": "1x L-Gantry Box Q1 (241x241x134 mm giant 4-head)",
        "paths": [f"{MFG}/01_lgantry_box_q1.stl"],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "04_1x_Large_CrossingLower",
        "desc": "1x Crossing Lower Deck (large complex 4-head)",
        "paths": [f"{MFG}/01_crossing_lower_pacf.stl"],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "05_2x_BowdenMounts",
        "desc": "2x Bowden Extruder Mount (2+2 collaborative)",
        "paths": [f"{MFG}/01_bowden_extruder_mount.stl", f"{MFG}/01_bowden_extruder_mount.stl"],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "06_2x_BowdenMounts_TreeBrim",
        "desc": "2x Bowden Mount + Tree Supports + Outer Brim",
        "paths": [f"{MFG}/01_bowden_extruder_mount.stl", f"{MFG}/01_bowden_extruder_mount.stl"],
        "settings": {"enable_support": True, "support_type": "tree(auto)", "brim_type": "outer_only"},
    },
    {
        "id": "07_2x_Manifold_Shroud",
        "desc": "2x Mixed (CPAP Manifold + 2510 Fan Shroud)",
        "paths": [f"{MFG}/01_cpap_top_manifold.stl", f"{MFG}/01_fan_shroud_2510.stl"],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "08_3x_Mixed_Batch",
        "desc": "3x Mixed (Bowden + Tensioner + BedCam -> 2+1+1)",
        "paths": [
            f"{MFG}/01_bowden_extruder_mount.stl",
            f"{MFG}/01_belt_tensioner_q1.stl",
            f"{MFG}/01_bed_cam_mount.stl",
        ],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "09_4x_Tensioners",
        "desc": "4x Belt Tensioner Q1 (4-quad seam-isolated)",
        "paths": [f"{MFG}/01_belt_tensioner_q1.stl"] * 4,
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
    {
        "id": "10_6x_Production_Batch",
        "desc": "6x Mixed Real Production Parts (multi-part LPT)",
        "paths": [
            f"{MFG}/01_bowden_extruder_mount.stl",
            f"{MFG}/01_belt_tensioner_q1.stl",
            f"{MFG}/01_bed_cam_mount.stl",
            f"{MFG}/01_lg_motor_bracket.stl",
            f"{MFG}/01_z_motor_plate_q1.stl",
            f"{MFG}/01_z_thrust_cap.stl",
        ],
        "settings": {"enable_support": False, "brim_type": "no_brim"},
    },
]


class OrcaMcpClient:
    def __init__(self, port: int = 13619):
        self.url = f"http://127.0.0.1:{port}/mcp"
        tok = subprocess.check_output(
            ["wsl", "-d", "Ubuntu-24.04", "--", "cat", "/home/veriment/.config/QuadrinatorOrca/mcp/token"],
            text=True,
        ).strip()
        self.token = tok
        self.req_id = 0

    def call(self, tool_name: str, arguments: dict | None = None, timeout: float = 120.0) -> dict:
        self.req_id += 1
        payload = json.dumps({
            "jsonrpc": "2.0",
            "id": self.req_id,
            "method": "tools/call",
            "params": {"name": tool_name, "arguments": arguments or {}},
        }).encode("utf-8")
        req = urllib.request.Request(
            self.url,
            data=payload,
            headers={
                "Content-Type": "application/json",
                "Accept": "application/json, text/event-stream",
                "Authorization": f"Bearer {self.token}",
            },
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8")
        # Handle either direct JSON or SSE `data: {...}`
        if raw.lstrip().startswith("data:"):
            for line in raw.splitlines():
                if line.startswith("data:"):
                    raw = line[5:].strip()
        doc = json.loads(raw)
        if "error" in doc:
            raise RuntimeError(f"MCP error in {tool_name}: {doc['error']}")
        res = doc.get("result", {})
        if res.get("isError"):
            txt = "".join(c.get("text", "") for c in res.get("content", []))
            raise RuntimeError(f"Tool error in {tool_name}: {txt}")
        txt = "".join(c.get("text", "") for c in res.get("content", []))
        try:
            return json.loads(txt)
        except Exception:
            return {"raw": txt}

    def clear_dialogs(self):
        st = self.call("app_state")
        for _ in range(4):
            dlgs = st.get("dialogs") or []
            if not dlgs:
                break
            labels = [b.get("label", "") for b in dlgs[0].get("buttons", [])]
            pick = "Discard" if "Discard" in labels else ("No" if "No" in labels else labels[-1])
            self.call("dialog_answer", {"button": pick})
            st = self.call("app_state")

    def wait_if_job(self, res: dict) -> dict:
        while isinstance(res, dict) and res.get("status") == "running" and res.get("job"):
            res = self.call("app_wait", {"for": "job", "job": res["job"]})
        return res


def run_benchmark(tag: str, only: list[str] | None = None) -> list[dict]:
    cli = OrcaMcpClient()
    cli.clear_dialogs()
    rows: list[dict] = []

    print(f"\n=== QuadSlicer 10-Layout Real-Part Benchmark [{tag}] ===")
    print(f"{'Case':<28} {'Heads':>5} {'1-Noz':>7} {'4-Quad':>7} {'Spdup':>6} {'Bal%':>5} {'Waits':>5} {'WaitS':>6} {'Clr':>6} {'Cr':>3} {'Verdict':<8}")
    print("-" * 102)

    for case in BENCHMARK_CASES:
        if only and case["id"] not in only:
            continue
        t0 = time.time()
        try:
            res = cli.call("project_new", {"discard_changes": True, "preset_changes": "discard", "silent": True})
            cli.wait_if_job(res)
            cli.clear_dialogs()

            cli.call("settings_set", {"values": case["settings"]})
            cli.call("project_import", {"paths": case["paths"]})
            arr = cli.call("object_arrange", {})
            cli.wait_if_job(arr)

            sl = cli.call("plate_slice", {"plate": 0})
            cli.wait_if_job(sl)
            stats = cli.call("plate_slice_stats", {"plate": 0})
            q = stats.get("quadrinator", {})
            qw = q.get("quad_work_s", [0, 0, 0, 0])
            active_heads = sum(1 for x in qw if x > 0.1)

            row = {
                "id": case["id"],
                "desc": case["desc"],
                "active_heads": active_heads,
                "single_nozzle_s": round(float(q.get("single_nozzle_s", 0.0)), 1),
                "parallel_s": round(float(q.get("parallel_s", 0.0)), 1),
                "speedup_x": round(float(q.get("speedup_x", 1.0)), 2),
                "quad_balance_pct": round(float(q.get("quad_balance_pct", 0.0)), 1),
                "park_waits": int(q.get("park_waits", 0)),
                "park_wait_s": round(float(q.get("park_wait_s", 0.0)), 1),
                "dogleg_detours": int(q.get("dogleg_detours", 0)),
                "min_cad_clr_mm": round(float(q.get("min_cad_clr_mm", 99.0)), 2),
                "crashes": int(q.get("crashes", -1)),
                "margin_warns": int(q.get("margin_warns", 0)),
                "verdict": q.get("verdict", "ERR"),
                "strategy": q.get("strategy", ""),
                "quad_work_s": [round(float(x), 1) for x in qw],
                "elapsed_s": round(time.time() - t0, 1),
            }
            rows.append(row)
            print(
                f"{row['id']:<28} {row['active_heads']:>3}/4 "
                f"{row['single_nozzle_s']:>6.0f}s {row['parallel_s']:>6.0f}s "
                f"{row['speedup_x']:>5.2f}x {row['quad_balance_pct']:>4.0f}% "
                f"{row['park_waits']:>5d} {row['park_wait_s']:>5.0f}s "
                f"{row['min_cad_clr_mm']:>+5.2f} {row['crashes']:>3d} {row['verdict']:<8}"
            )
        except Exception as e:
            print(f"{case['id']:<28} ERROR: {e}")
            rows.append({"id": case["id"], "error": str(e), "verdict": "ERR"})

    valid = [r for r in rows if "speedup_x" in r]
    if valid:
        geo = 1.0
        for r in valid:
            geo *= max(0.1, r["speedup_x"])
        geo = geo ** (1.0 / len(valid))
        avg_sp = sum(r["speedup_x"] for r in valid) / len(valid)
        tot_cr = sum(r["crashes"] for r in valid)
        tot_w = sum(r["park_wait_s"] for r in valid)
        print("-" * 102)
        print(f"SUMMARY [{tag}]: {len(valid)}/{len(rows)} sliced | Avg Speedup={avg_sp:.2f}x (GeoMean={geo:.2f}x) | Total Crashes={tot_cr} | Total Wait={tot_w:.0f}s")

    out_path = ROOT / "reports" / f"quadslicer_benchmark_{tag}.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({"tag": tag, "rows": rows}, indent=2), encoding="utf-8")
    print(f"Saved: {out_path}")
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="baseline")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()
    run_benchmark(args.tag, args.only)
