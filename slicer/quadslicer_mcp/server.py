#!/usr/bin/env python3
"""QuadSlicer Side-by-Side MCP Server (Stdio JSON-RPC 2.0, 100% Python stdlib).

Bridges Antigravity (or any MCP client) directly to a live running QuadSlicer Desktop GUI
(via its built-in loopback HTTP /mcp endpoint in WSL2) PLUS exposes high-level Quadrinator
4x tools (launch, smart auto-arrange, live slice + speedup/collision proof, viewport capture,
and headless Rev 7.1 certification + 4-Klipper bundle export).

Register in ~/.gemini/config/mcp_config.json:
  "quadslicer": {
    "command": "python",
    "args": ["c:/Engineering/Quadrinator/slicer/quadslicer_mcp/server.py"]
  }
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
SIM_DIR = REPO_ROOT / "sim"
SLICER_DIR = REPO_ROOT / "slicer"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

SERVER_NAME = "quadslicer"
SERVER_VERSION = "1.0.0"
PROTOCOL_VERSION = "2024-11-05"


def _detect_wsl_distro() -> str:
    env_d = os.environ.get("QUADSLICER_WSL_DISTRO")
    if env_d:
        return env_d
    try:
        out = subprocess.check_output(["wsl.exe", "-l", "-q"], stderr=subprocess.DEVNULL, timeout=4)
        txt = out.decode("utf-16-le", errors="ignore").replace("\x00", "")
        names = [ln.strip() for ln in txt.splitlines() if ln.strip()]
        for pref in ("Ubuntu-24.04", "Ubuntu"):
            if pref in names:
                return pref
        if names:
            return names[0]
    except Exception:
        pass
    return "Ubuntu-24.04"


WSL_DISTRO = _detect_wsl_distro()


def _read_live_server_json() -> dict[str, Any] | None:
    """Read ~/.config/QuadrinatorOrca/mcp/server.json from WSL2 if QuadSlicer GUI is active."""
    try:
        p = subprocess.run(
            ["wsl.exe", "-d", WSL_DISTRO, "--", "bash", "-c", "cat ~/.config/QuadrinatorOrca/mcp/server.json 2>/dev/null || true"],
            capture_output=True, text=True, timeout=5,
        )
        raw = (p.stdout or "").strip()
        if not raw:
            return None
        data = json.loads(raw)
        if isinstance(data, dict) and data.get("port"):
            return data
    except Exception:
        pass
    return None


def _http_mcp_post(info: dict[str, Any], payload: dict[str, Any], timeout: float = 20.0) -> dict[str, Any]:
    """POST a JSON-RPC request to QuadSlicer's loopback HTTP /mcp endpoint."""
    port = int(info["port"])
    token = str(info.get("token", ""))
    body = json.dumps(payload).encode("utf-8")
    url = f"http://127.0.0.1:{port}/mcp"
    headers = {
        "Content-Type": "application/json",
        "Accept": "application/json",
        "Host": f"127.0.0.1:{port}",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"

    # Fast path: direct Windows localhost forwarding to WSL2
    try:
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception:
        # Fallback: execute loopback POST inside WSL2 directly
        py_code = (
            "import json, sys, urllib.request; "
            f"req = urllib.request.Request({url!r}, data=sys.stdin.buffer.read(), "
            f"headers={headers!r}, method='POST'); "
            "print(urllib.request.urlopen(req, timeout=25).read().decode('utf-8'))"
        )
        p = subprocess.run(
            ["wsl.exe", "-d", WSL_DISTRO, "--", "python3", "-c", py_code],
            input=body, capture_output=True, timeout=max(10.0, timeout + 5.0),
        )
        if p.returncode != 0:
            err = (p.stderr or b"").decode("utf-8", errors="replace").strip()
            raise RuntimeError(f"QuadSlicer GUI MCP unreachable on port {port}: {err}")
        return json.loads(p.stdout.decode("utf-8"))


def _gui_rpc(method: str, params: dict[str, Any] | None = None, timeout: float = 25.0) -> Any:
    info = _read_live_server_json()
    if not info:
        raise RuntimeError("QuadSlicer GUI is not running with MCP enabled. Call `quadslicer_launch` first.")
    req = {"jsonrpc": "2.0", "id": int(time.time() * 1000) & 0x7FFFFFFF, "method": method}
    if params is not None:
        req["params"] = params
    resp = _http_mcp_post(info, req, timeout=timeout)
    if "error" in resp:
        raise RuntimeError(f"QuadSlicer GUI error: {resp['error']}")
    return resp.get("result")


def _gui_tool_call(tool_name: str, arguments: dict[str, Any] | None = None, timeout: float = 30.0) -> Any:
    return _gui_rpc("tools/call", {"name": tool_name, "arguments": arguments or {}}, timeout=timeout)


def _to_wsl_path(win_or_wsl_path: str) -> str:
    p = win_or_wsl_path.strip()
    if len(p) >= 2 and p[1] == ":":
        drive = p[0].lower()
        rest = p[2:].replace("\\", "/").lstrip("/")
        return f"/mnt/{drive}/{rest}"
    return p


# ---------------------------------------------------------------------------
# Tool Implementations
# ---------------------------------------------------------------------------

def _tool_gui_status(_args: dict[str, Any]) -> dict[str, Any]:
    info = _read_live_server_json()
    if not info:
        return {"running": False, "wsl_distro": WSL_DISTRO, "hint": "Call quadslicer_launch to open QuadSlicer side-by-side."}
    try:
        res = _http_mcp_post(info, {"jsonrpc": "2.0", "id": 1, "method": "tools/list"}, timeout=5.0)
        n_tools = len(res.get("result", {}).get("tools", []))
        return {"running": True, "port": info.get("port"), "pid": info.get("pid"), "live_gui_tools": n_tools, "wsl_distro": WSL_DISTRO}
    except Exception as ex:
        return {"running": False, "stale_server_json": info.get("port"), "error": str(ex)}


def _tool_launch(args: dict[str, Any]) -> dict[str, Any]:
    st = _tool_gui_status({})
    if st.get("running"):
        if args.get("model_path"):
            wsl_p = _to_wsl_path(str(args["model_path"]))
            try:
                add_res = _gui_tool_call("object_add", {"paths": [wsl_p]})
                st["loaded_model"] = wsl_p
                st["object_add_result"] = add_res
            except Exception as ex:
                st["load_warning"] = str(ex)
        return st

    vbs = SLICER_DIR / "launch_quadrinator_orca.vbs"
    cmd_args = [str(args["model_path"])] if args.get("model_path") else []
    if vbs.exists():
        subprocess.Popen(["wscript.exe", str(vbs), *cmd_args], close_fds=True)
    else:
        wsl_args = [_to_wsl_path(a) for a in cmd_args]
        subprocess.Popen(
            ["wsl.exe", "-d", WSL_DISTRO, "-e", "/usr/local/bin/quadrinator-orca", "--mcp", *wsl_args],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, close_fds=True,
        )

    wait_s = float(args.get("wait_seconds", 18.0))
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait_s:
        st = _tool_gui_status({})
        if st.get("running"):
            st["launched"] = True
            return st
        time.sleep(0.8)
    return {"running": False, "launched": True, "note": "QuadSlicer is still starting up; retry quadslicer_gui_status in a few seconds."}


def _tool_gui_list_tools(args: dict[str, Any]) -> dict[str, Any]:
    res = _gui_rpc("tools/list", timeout=10.0)
    tools = res.get("tools", []) if isinstance(res, dict) else []
    q = str(args.get("filter", "")).strip().lower()
    out = []
    for t in tools:
        name = t.get("name", "")
        desc = t.get("description", "")
        if q and q not in name.lower() and q not in desc.lower():
            continue
        out.append({"name": name, "description": desc[:180]})
    return {"total": len(tools), "matched": len(out), "tools": out[:80]}


def _tool_gui_call(args: dict[str, Any]) -> Any:
    name = str(args["tool_name"])
    t_args = args.get("arguments") or {}
    # Auto-translate common Windows paths in path/paths args to WSL paths
    if isinstance(t_args, dict):
        t_args = dict(t_args)
        for k in ("path", "file", "output", "output_path"):
            if isinstance(t_args.get(k), str):
                t_args[k] = _to_wsl_path(t_args[k])
        if isinstance(t_args.get("paths"), list):
            t_args["paths"] = [_to_wsl_path(str(x)) for x in t_args["paths"]]
    return _gui_tool_call(name, t_args, timeout=float(args.get("timeout_s", 45.0)))


def _tool_live_speedup_and_collision(args: dict[str, Any]) -> Any:
    plate = args.get("plate")
    call_args: dict[str, Any] = {"include": ["features", "view"]}
    if plate is not None:
        call_args["plate"] = int(plate)
    return _gui_tool_call("plate_slice_stats", call_args, timeout=25.0)


def _tool_slice_live_plate(args: dict[str, Any]) -> dict[str, Any]:
    plate = int(args.get("plate", 0))
    sl = _gui_tool_call("plate_slice", {"plates": plate}, timeout=120.0)
    stats = _gui_tool_call("plate_slice_stats", {"plate": plate, "include": ["features", "view"]}, timeout=30.0)
    return {"slice": sl, "stats": stats}


def _tool_smart_arrange_stls(args: dict[str, Any]) -> dict[str, Any]:
    import auto_arrange as aa
    import toolhead_cad as tc

    stl_paths = [Path(p) for p in args["stl_paths"]]
    parts = []
    for idx, p in enumerate(stl_paths):
        if not p.exists():
            raise FileNotFoundError(f"STL not found: {p}")
        m = tc.load_stl_bytes(p.read_bytes(), name=p.name)
        parts.append(aa.profile_mesh_part(m, idx, p.name))

    plan = aa.arrange_parts(parts)
    out_stl = Path(args["output_stl"]) if args.get("output_stl") else (REPO_ROOT / "reports" / "quadslicer_arranged_plate.stl")
    aa.export_arranged_plate_stl(parts, plan, out_stl)
    res = {"arranged_stl": str(out_stl), "plan": plan.to_dict()}

    if args.get("load_into_gui"):
        st = _tool_gui_status({})
        if st.get("running"):
            res["gui_add"] = _gui_tool_call("object_add", {"paths": [_to_wsl_path(str(out_stl))]})
    return res


def _tool_headless_slice_and_certify(args: dict[str, Any]) -> dict[str, Any]:
    import orca_bridge as ob
    sys.path.insert(0, str(SLICER_DIR))
    import quadrinator_postprocess as qp

    model = Path(args["model_path"])
    if not model.exists():
        raise FileNotFoundError(f"Model not found: {model}")
    scale_mode = str(args.get("scale_mode", "auto"))
    seam_mode = str(args.get("seam_mode", "interlock_islands"))
    profile = str(args.get("profile", "48v_60k"))
    delta_mm = float(args.get("delta_mm", 3.5 if scale_mode == "large_deterministic" else 1.5))
    overlap_mm = float(args.get("overlap_mm", 0.35 if scale_mode == "large_deterministic" else 0.30))
    out_dir = Path(args["out_dir"]) if args.get("out_dir") else (REPO_ROOT / "reports" / f"mcp_{model.stem}")
    out_dir.mkdir(parents=True, exist_ok=True)

    gc_txt, oinfo = ob.slice_model_file(
        model,
        ob.OrcaSliceOptions(
            seam_mode=seam_mode, scale_mode=scale_mode, delta_mm=delta_mm, overlap_mm=overlap_mm,
            preset=str(args.get("preset", "speedboat")), arrange=bool(args.get("arrange", True)),
        ),
    )
    gc_path = out_dir / f"{model.stem}.gcode"
    gc_path.write_text(gc_txt, encoding="utf-8")
    cert = qp.certify_and_export(
        gc_path, profile=profile, scale_mode=scale_mode, delta_mm=delta_mm, overlap_mm=overlap_mm,
        out_dir=out_dir, emit_replay_html=bool(args.get("emit_replay_html", True)),
    )
    return {"orca_slice": oinfo, "gcode_path": str(gc_path), "certification": cert}


TOOLS_SCHEMA: list[dict[str, Any]] = [
    {
        "name": "quadslicer_gui_status",
        "description": "Check if the Desktop QuadSlicer GUI is running with live MCP active, returning port, PID, and count of available live GUI tools.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "quadslicer_launch",
        "description": "Launch Desktop QuadSlicer (GPU-accelerated, orange 4x theme, live MCP enabled) side-by-side with the user, optionally opening a 3D model.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "model_path": {"type": "string", "description": "Optional Windows or WSL path to an .stl / .3mf file to open."},
                "wait_seconds": {"type": "number", "description": "Max seconds to wait for GUI MCP readiness (default 18)."},
            },
        },
    },
    {
        "name": "quadslicer_gui_list_tools",
        "description": "List all live Desktop QuadSlicer GUI MCP tools (object_add, object_arrange, preset_set, plate_slice, plate_slice_stats, view_set, view_capture, etc.).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "filter": {"type": "string", "description": "Optional substring filter (e.g. 'plate', 'object', 'view', 'preset')."},
            },
        },
    },
    {
        "name": "quadslicer_gui_call",
        "description": "Invoke any live Desktop QuadSlicer GUI MCP tool directly so the agent can edit, arrange, slice, change presets, or capture screenshots side-by-side with the user.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "tool_name": {"type": "string", "description": "Name of the live QuadSlicer GUI MCP tool (see quadslicer_gui_list_tools)."},
                "arguments": {"type": "object", "description": "JSON arguments object for the tool (Windows paths are auto-converted to WSL paths)."},
                "timeout_s": {"type": "number", "description": "Timeout in seconds (default 45)."},
            },
            "required": ["tool_name"],
        },
    },
    {
        "name": "quadslicer_get_speedup_and_collision_report",
        "description": "Read the live QuadSlicer Preview's native C++ 4x Speedup vs 1-Nozzle (same accels & flow), Rev 7.1 CAD collision proof verdict, clearances, strategy, and balance.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "plate": {"type": "integer", "description": "Optional 0-based plate index (defaults to current plate)."},
            },
        },
    },
    {
        "name": "quadslicer_slice_live_plate",
        "description": "Trigger slicing on the live open QuadSlicer plate (which runs native C++ Rev 7.1 collision avoidance & speedup proof) and return the full speedup + collision report.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "plate": {"type": "integer", "description": "0-based plate index (default 0)."},
            },
        },
    },
    {
        "name": "quadslicer_smart_arrange_stls",
        "description": "Run Quadrinator Smart Auto-Arrange on one or more STLs (single-part Q1-Q4 balance rotation/centering or multi-part seam-isolated quadrant packing), write a ready-to-slice plate STL, and optionally load it into live QuadSlicer.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "stl_paths": {"type": "array", "items": {"type": "string"}, "description": "List of STL file paths to arrange."},
                "output_stl": {"type": "string", "description": "Optional output combined plate STL path."},
                "load_into_gui": {"type": "boolean", "description": "If true and QuadSlicer GUI is running, load the arranged plate directly onto the bed."},
            },
            "required": ["stl_paths"],
        },
    },
    {
        "name": "quadslicer_headless_slice_and_certify",
        "description": "Slice any .stl/.3mf headless with compiled QuadSlicer C++, run Rev 7.1 CAD collision certification, write q1..q4.gcode + manifest.json, and emit a standalone 4D CAD Replay HTML.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "model_path": {"type": "string", "description": "Path to .stl or .3mf model."},
                "scale_mode": {"type": "string", "enum": ["auto", "small_speed", "balanced", "large_deterministic"]},
                "seam_mode": {"type": "string", "enum": ["interlock_islands", "split_fill_interlock"]},
                "profile": {"type": "string", "enum": ["slicer", "24v_30k", "48v_45k", "48v_60k"]},
                "preset": {"type": "string", "enum": ["speedboat", "standard"]},
                "arrange": {"type": "boolean"},
                "out_dir": {"type": "string"},
                "emit_replay_html": {"type": "boolean"},
            },
            "required": ["model_path"],
        },
    },
]

TOOL_DISPATCH = {
    "quadslicer_gui_status": _tool_gui_status,
    "quadslicer_launch": _tool_launch,
    "quadslicer_gui_list_tools": _tool_gui_list_tools,
    "quadslicer_gui_call": _tool_gui_call,
    "quadslicer_get_speedup_and_collision_report": _tool_live_speedup_and_collision,
    "quadslicer_slice_live_plate": _tool_slice_live_plate,
    "quadslicer_smart_arrange_stls": _tool_smart_arrange_stls,
    "quadslicer_headless_slice_and_certify": _tool_headless_slice_and_certify,
}


def _send(msg: dict[str, Any]) -> None:
    sys.stdout.write(json.dumps(msg, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def _handle_request(req: dict[str, Any]) -> None:
    req_id = req.get("id")
    method = req.get("method", "")
    params = req.get("params") or {}

    if method == "initialize":
        _send({
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
            },
        })
        return
    if method == "notifications/initialized":
        return
    if method == "ping":
        _send({"jsonrpc": "2.0", "id": req_id, "result": {}})
        return
    if method == "tools/list":
        _send({"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOOLS_SCHEMA}})
        return
    if method == "tools/call":
        name = params.get("name", "")
        args = params.get("arguments") or {}
        fn = TOOL_DISPATCH.get(name)
        if fn is None:
            _send({"jsonrpc": "2.0", "id": req_id, "error": {"code": -32601, "message": f"Unknown tool: {name}"}})
            return
        try:
            res = fn(args)
            _send({
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {"content": [{"type": "text", "text": json.dumps(res, indent=2)}]},
            })
        except Exception as ex:
            _send({
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {"isError": True, "content": [{"type": "text", "text": f"Error: {ex}"}]},
            })
        return
    if req_id is not None:
        _send({"jsonrpc": "2.0", "id": req_id, "error": {"code": -32601, "message": f"Method not found: {method}"}})


def main() -> int:
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except Exception:
            continue
        if isinstance(req, dict):
            _handle_request(req)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
