#!/usr/bin/env python3
"""Direct Bambu Lab P1S LAN-Mode Uploader & Print Launcher for Quadrinator.

Zero-dependency Python stdlib implementation (Implicit FTPS port 990 + Chamber
Camera port 6000 + MQTT 3.1.1 over TLS port 8883) — works out of the box with
plain `py` or any venv (no `paho-mqtt` required).

Bypasses Bambu Studio (which re-slices or mangles post-processed G-code when
re-opening `.gcode.3mf` projects) by uploading directly to the P1S SD card over
Implicit FTPS and triggering `project_file` over MQTT using your `.env` credentials.

Usage:
  py sim/send_to_p1s.py reports/benchy_p1s_test/3dbenchy_quad_sim.gcode.3mf --check-only
  py sim/send_to_p1s.py reports/benchy_p1s_test/3dbenchy_quad_sim.gcode.3mf --stage-only
  py sim/send_to_p1s.py reports/benchy_p1s_test/3dbenchy_quad_sim.gcode.3mf --print
"""

from __future__ import annotations

import argparse
import ftplib
import hashlib
import json
import os
import pathlib
import re
import socket
import ssl
import struct
import sys
import time
import zipfile
from typing import Any, Dict, List, Optional, Tuple

DEFAULT_ENV_CANDIDATES = [
    pathlib.Path.cwd() / ".env",
    pathlib.Path(r"C:\Users\RYAN-PERSONAL\Engineering\AutoScope\.env"),
    pathlib.Path.home() / ".veriment.env",
]


def _find_env_file(explicit: Optional[pathlib.Path]) -> Optional[pathlib.Path]:
    if explicit is not None:
        return explicit
    for p in DEFAULT_ENV_CANDIDATES:
        if p.exists():
            return p
    return None


def load_bambu_config(env_path: Optional[pathlib.Path] = None) -> Tuple[str, str, str]:
    """Load (ip, serial, access_code) from env vars or nearest `.env` file."""
    vals: Dict[str, str] = {}
    p = _find_env_file(env_path)
    if p and p.exists():
        for line in p.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            vals[k.strip()] = v.strip().strip('"').strip("'")
    ip = os.environ.get("BAMBU_IP") or vals.get("BAMBU_IP", "")
    serial = os.environ.get("BAMBU_SERIAL") or vals.get("BAMBU_SERIAL", "")
    code = os.environ.get("BAMBU_ACCESS_CODE") or vals.get("BAMBU_ACCESS_CODE", "")
    if not (ip and serial and code):
        raise RuntimeError(
            "Missing BAMBU_IP, BAMBU_SERIAL, or BAMBU_ACCESS_CODE (set in env or gitignored .env)."
        )
    return ip, serial, code


# ---------------------------------------------------------------------------
# 1. Pre-flight `.gcode.3mf` Safety Audit
# ---------------------------------------------------------------------------

def audit_3mf_preflight(path_3mf: pathlib.Path) -> dict:
    """Verify `.gcode.3mf` integrity before uploading to a real 260°C P1S."""
    if not path_3mf.exists():
        raise FileNotFoundError(f"File not found: {path_3mf}")
    with zipfile.ZipFile(path_3mf, "r") as zf:
        g_entries = sorted(n for n in zf.namelist() if n.lower().endswith(".gcode"))
        if not g_entries:
            raise ValueError(f"{path_3mf} has no .gcode entry inside.")
        g_name = g_entries[0]
        raw_g = zf.read(g_name)
        calc_md5 = hashlib.md5(raw_g).hexdigest().upper()
        md5_name = f"{g_name}.md5"
        stored_md5 = zf.read(md5_name).decode("ascii", errors="replace").strip().upper() if md5_name in zf.namelist() else ""
        if stored_md5 and stored_md5 != calc_md5:
            raise ValueError(f"MD5 mismatch inside {path_3mf.name}: stored={stored_md5} != calc={calc_md5}")

        txt = raw_g.decode("utf-8", errors="replace")
        non_ascii = sum(1 for ln in txt.splitlines() if any(ord(c) > 127 for c in ln))
        filament_type = "UNKNOWN"
        if "Metadata/slice_info.config" in zf.namelist():
            si = zf.read("Metadata/slice_info.config").decode("utf-8", errors="replace")
            m = re.search(r'<filament[^>]*\btype="([^"]+)"', si)
            if m:
                filament_type = m.group(1)

    return {
        "file": str(path_3mf),
        "size_mb": round(path_3mf.stat().st_size / 1e6, 2),
        "gcode_entry": g_name,
        "md5_ok": (not stored_md5) or (stored_md5 == calc_md5),
        "non_ascii_lines": non_ascii,
        "filament_type": filament_type,
    }


# ---------------------------------------------------------------------------
# 2. Implicit FTPS Upload (port 990 with TLS Session Reuse for Bambu vsftpd)
# ---------------------------------------------------------------------------

class ImplicitFTP_TLS(ftplib.FTP_TLS):
    """FTP_TLS subclass supporting implicit TLS on port 990 + TLS session reuse on data sockets."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._sock = None

    @property
    def sock(self):
        return self._sock

    @sock.setter
    def sock(self, value):
        if value is not None and not isinstance(value, ssl.SSLSocket):
            value = self.context.wrap_socket(value)
        self._sock = value

    def ntransfercmd(self, cmd: str, rest: Optional[int] = None):
        conn, size = ftplib.FTP.ntransfercmd(self, cmd, rest)
        if self._prot_p:
            conn = self.context.wrap_socket(
                conn,
                server_hostname=self.host,
                session=self.sock.session,
            )
        return conn, size

    def storbinary(self, cmd: str, fp, blocksize: int = 8192, callback=None, rest=None):
        """Override storbinary to avoid Bambu vsftpd TLS `conn.unwrap()` hang after EOF."""
        self.voidcmd("TYPE I")
        with self.transfercmd(cmd, rest) as conn:
            while True:
                buf = fp.read(blocksize)
                if not buf:
                    break
                conn.sendall(buf)
                if callback:
                    callback(buf)
        return self.voidresp()


def upload_ftps(ip: str, access_code: str, local_file: pathlib.Path, remote_name: Optional[str] = None) -> str:
    """Upload a `.gcode.3mf` file to the P1S SD card root via Implicit FTPS (port 990)."""
    rname = remote_name or local_file.name
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE

    ftp = ImplicitFTP_TLS(context=ctx)
    ftp.connect(host=ip, port=990, timeout=15)
    ftp.login(user="bblp", passwd=access_code)
    ftp.prot_p()
    with local_file.open("rb") as f:
        ftp.storbinary(f"STOR /{rname}", f, blocksize=65536)
    try:
        ftp.quit()
    except Exception:
        ftp.close()
    return rname


# ---------------------------------------------------------------------------
# 3. Chamber Camera Snapshot (port 6000 TLS binary JPEG stream)
# ---------------------------------------------------------------------------

def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError("Socket closed before expected bytes received")
        buf.extend(chunk)
    return bytes(buf)


def capture_camera_frame(
    ip: str, access_code: str, out_jpg: pathlib.Path, timeout: float = 15.0, skip_frames: int = 2
) -> pathlib.Path:
    """Capture a fresh JPEG snapshot from the Bambu Lab P1S chamber camera (port 6000)."""
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE

    user_b = b"bblp".ljust(32, b"\x00")[:32]
    pass_b = access_code.encode("ascii").ljust(32, b"\x00")[:32]
    auth_pkt = struct.pack("<IIII", 0x40, 0x3000, 0, 0) + user_b + pass_b

    jpeg_bytes = b""
    with socket.create_connection((ip, 6000), timeout=timeout) as raw_sock:
        with ctx.wrap_socket(raw_sock) as ssock:
            ssock.settimeout(timeout)
            ssock.sendall(auth_pkt)
            for _ in range(max(1, skip_frames + 1)):
                hdr = _recv_exact(ssock, 16)
                payload_size, _itrack, _flags, _res = struct.unpack("<IIII", hdr)
                if payload_size == 0 or payload_size > 10_000_000:
                    raise RuntimeError(f"Unexpected camera payload size: {payload_size}")
                jpeg_bytes = _recv_exact(ssock, payload_size)

    out_jpg.parent.mkdir(parents=True, exist_ok=True)
    out_jpg.write_bytes(jpeg_bytes)
    return out_jpg


# ---------------------------------------------------------------------------
# 4. Pure-Stdlib MQTT 3.1.1 over TLS Client (port 8883, zero dependencies!)
# ---------------------------------------------------------------------------

def _mqtt_encode_str(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("!H", len(b)) + b


def _mqtt_encode_varlen(n: int) -> bytes:
    out = bytearray()
    while True:
        byte = n % 128
        n //= 128
        if n > 0:
            byte |= 0x80
        out.append(byte)
        if n == 0:
            break
    return bytes(out)


def _mqtt_read_packet(sock: socket.socket) -> Tuple[int, bytes]:
    first = _recv_exact(sock, 1)[0]
    mult = 1
    rem_len = 0
    for _ in range(4):
        b = _recv_exact(sock, 1)[0]
        rem_len += (b & 0x7F) * mult
        if (b & 0x80) == 0:
            break
        mult *= 128
    payload = _recv_exact(sock, rem_len) if rem_len > 0 else b""
    return first, payload


class MinimalBambuMQTT:
    """Minimal OASIS MQTT 3.1.1 over TLS client for Bambu Lab LAN-mode printers."""

    def __init__(self, ip: str, serial: str, access_code: str, timeout: float = 8.0) -> None:
        self.ip = ip
        self.serial = serial
        self.access_code = access_code
        self.timeout = timeout
        self.sock: Optional[ssl.SSLSocket] = None
        self._pkt_id = 1

    def __enter__(self) -> "MinimalBambuMQTT":
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        raw = socket.create_connection((self.ip, 8883), timeout=self.timeout)
        ssock = ctx.wrap_socket(raw)
        ssock.settimeout(self.timeout)
        self.sock = ssock

        # CONNECT (type 0x10): protocol "MQTT", level 4, flags 0xC2 (user+pass+clean), keepalive 30s
        var_hdr = b"\x00\x04MQTT\x04\xC2\x00\x1E"
        cid = f"quad_p1s_{int(time.time() * 1000) % 1000000}"
        body = _mqtt_encode_str(cid) + _mqtt_encode_str("bblp") + _mqtt_encode_str(self.access_code)
        pkt = bytes([0x10]) + _mqtt_encode_varlen(len(var_hdr) + len(body)) + var_hdr + body
        ssock.sendall(pkt)

        hdr, pl = _mqtt_read_packet(ssock)
        if (hdr & 0xF0) != 0x20 or len(pl) < 2 or pl[1] != 0:
            rc = pl[1] if len(pl) >= 2 else -1
            raise RuntimeError(f"MQTT CONNACK rejected (hdr=0x{hdr:02x}, rc={rc})")

        self.subscribe(f"device/{self.serial}/report")
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.sock is not None:
            try:
                self.sock.sendall(b"\xE0\x00")  # DISCONNECT
            except Exception:
                pass
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def subscribe(self, topic: str) -> None:
        assert self.sock is not None
        pid = self._pkt_id
        self._pkt_id = (self._pkt_id % 65535) + 1
        body = struct.pack("!H", pid) + _mqtt_encode_str(topic) + b"\x00"
        self.sock.sendall(bytes([0x82]) + _mqtt_encode_varlen(len(body)) + body)
        # Wait briefly for SUBACK (ignore interleaved PUBLISHes if any)
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            hdr, _pl = _mqtt_read_packet(self.sock)
            if (hdr & 0xF0) == 0x90:
                return

    def publish_json(self, topic: str, obj: Dict[str, Any]) -> None:
        assert self.sock is not None
        data = json.dumps(obj, separators=(",", ":")).encode("utf-8")
        body = _mqtt_encode_str(topic) + data
        self.sock.sendall(bytes([0x30]) + _mqtt_encode_varlen(len(body)) + body)

    def read_next_json(self, timeout: float = 1.5) -> Optional[Dict[str, Any]]:
        assert self.sock is not None
        self.sock.settimeout(timeout)
        try:
            hdr, pl = _mqtt_read_packet(self.sock)
        except (socket.timeout, TimeoutError, EOFError):
            return None
        if (hdr & 0xF0) != 0x30 or len(pl) < 2:
            return None
        tlen = struct.unpack("!H", pl[:2])[0]
        idx = 2 + tlen
        qos = (hdr >> 1) & 0x03
        if qos > 0:
            idx += 2
        try:
            return json.loads(pl[idx:].decode("utf-8", errors="replace"))
        except Exception:
            return None


def fetch_status(ip: str, serial: str, access_code: str, wait_s: float = 5.0) -> Dict[str, Any]:
    """Request `pushall` + `get_version` over MQTT and return merged printer state dict."""
    state: Dict[str, Any] = {}
    with MinimalBambuMQTT(ip, serial, access_code) as cli:
        cli.publish_json(f"device/{serial}/request", {"pushing": {"sequence_id": "1", "command": "pushall"}})
        cli.publish_json(f"device/{serial}/request", {"info": {"sequence_id": "2", "command": "get_version"}})
        deadline = time.monotonic() + wait_s
        got_full = False
        while time.monotonic() < deadline:
            rem = max(0.15, deadline - time.monotonic())
            msg = cli.read_next_json(timeout=min(0.8, rem))
            if not msg:
                if got_full:
                    break
                continue
            if "print" in msg and isinstance(msg["print"], dict):
                state.setdefault("print", {}).update(msg["print"])
                pr = state["print"]
                if "gcode_state" in pr and ("ams" in pr or "vt_tray" in pr):
                    got_full = True
                    deadline = min(deadline, time.monotonic() + 0.6)
            if "info" in msg and isinstance(msg["info"], dict):
                state.setdefault("info", {}).update(msg["info"])
    return state


def start_print_mqtt(
    ip: str,
    serial: str,
    access_code: str,
    remote_3mf_name: str,
    *,
    plate_idx: int = 1,
    ams_mapping: Optional[List[int]] = None,
    use_ams: bool = True,
    bed_leveling: bool = True,
    timelapse: bool = False,
) -> Dict[str, Any]:
    """Send MQTT `project_file` command to start printing an already-uploaded `.3mf` on the P1S."""
    cmd_obj = {
        "print": {
            "sequence_id": "1001",
            "command": "project_file",
            "param": f"Metadata/plate_{plate_idx}.gcode",
            "project_id": "0",
            "profile_id": "0",
            "task_id": "0",
            "subtask_id": "0",
            "subtask_name": pathlib.Path(remote_3mf_name).stem,
            "file": "",
            "url": f"ftp:///{remote_3mf_name}",
            "md5": "",
            "timelapse": timelapse,
            "bed_type": "auto",
            "bed_levelling": bed_leveling,
            "flow_cali": False,
            "vibration_cali": False,
            "layer_inspect": False,
            "use_ams": use_ams,
            "ams_mapping": ams_mapping if ams_mapping is not None else [0],
        }
    }
    reply: Dict[str, Any] = {}
    with MinimalBambuMQTT(ip, serial, access_code) as cli:
        cli.publish_json(f"device/{serial}/request", cmd_obj)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            msg = cli.read_next_json(timeout=min(1.0, max(0.2, deadline - time.monotonic())))
            if not msg:
                continue
            pr = msg.get("print", {})
            if isinstance(pr, dict) and (pr.get("command") == "project_file" or pr.get("sequence_id") == "1001"):
                reply.update(pr)
                break
    return reply


def summarize_status(state: Dict[str, Any]) -> None:
    pr = state.get("print", {})
    info = state.get("info", {})
    print(f"   State:        {pr.get('gcode_state')} (stage={pr.get('stg_cur')}, progress={pr.get('mc_percent')}%)")
    print(f"   Temps:        nozzle={pr.get('nozzle_temper')}C (target {pr.get('nozzle_target_temper')}C) | bed={pr.get('bed_temper')}C (target {pr.get('bed_target_temper')}C)")
    print(f"   File:         {pr.get('subtask_name') or pr.get('gcode_file')}")
    print(f"   Print Error:  {pr.get('print_error')} | HMS: {pr.get('hms')}")
    for mod in info.get("module", []):
        if mod.get("name") in ("ota", "mc", "ams/0"):
            print(f"   Firmware:     {mod.get('name')} = {mod.get('sw_ver')}")
    ams = pr.get("ams", {})
    trays = []
    for unit in ams.get("ams", []):
        uid = int(unit.get("id", 0))
        for t in unit.get("tray", []):
            tid = int(t.get("id", 0))
            trays.append((uid * 4 + tid, t.get("tray_type"), t.get("tray_sub_brands"), t.get("tray_color"), t.get("remain")))
    if trays:
        print("   AMS Trays:")
        for idx, ttype, brand, col, rem in trays:
            print(f"     Slot {idx}: type={ttype} brand={brand} color=#{col} remain={rem}%")
    vt = pr.get("vt_tray")
    if vt:
        print(f"   External Spool (254): type={vt.get('tray_type')} brand={vt.get('tray_sub_brands')} color=#{vt.get('tray_color')}")


def _auto_pick_ams_tray(state: dict, target_filament: str) -> Optional[int]:
    pr = state.get("print", {})
    ams = pr.get("ams", {})
    target = target_filament.strip().upper()
    for unit in ams.get("ams", []):
        uid = int(unit.get("id", 0))
        for tray in unit.get("tray", []):
            tid = int(tray.get("id", 0))
            ttype = str(tray.get("tray_type") or "").strip().upper()
            if ttype and target != "UNKNOWN" and ttype == target:
                return uid * 4 + tid
    return None


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Send Quadrinator .gcode.3mf directly to Bambu Lab P1S over LAN.")
    ap.add_argument("file", type=pathlib.Path, help="Path to post-processed .gcode.3mf")
    ap.add_argument("--env", type=pathlib.Path, default=None, help="Path to .env with BAMBU_IP/SERIAL/ACCESS_CODE (auto-checks Quadrinator/.env & AutoScope/.env)")
    ap.add_argument("--check-only", action="store_true", help="Only query P1S status, AMS trays, and capture chamber bed camera snapshot")
    ap.add_argument("--stage-only", action="store_true", help="Upload to P1S SD card via FTPS without starting print")
    ap.add_argument("--print", dest="do_print", action="store_true", help="Upload via FTPS AND immediately start print via MQTT")
    ap.add_argument("--ams-tray", type=int, default=None, help="Explicit AMS tray index (0-3). Auto-matches filament type if omitted.")
    ap.add_argument("--external", action="store_true", help="Print from external spool (tray 254, no AMS)")
    ap.add_argument("--no-leveling", action="store_true", help="Skip bed leveling before print")
    ap.add_argument("--timelapse", action="store_true", help="Enable Bambu P1S onboard SD-card timelapse recording")
    ap.add_argument("--camera-out", type=pathlib.Path, default=pathlib.Path("reports/benchy_p1s_test/p1s_bed_check.jpg"), help="Where to save chamber camera snapshot")
    ap.add_argument("--remote-name", type=str, default=None, help="Optional filename on P1S SD card")
    args = ap.parse_args(argv)

    print("1. Pre-flight .gcode.3mf audit...")
    audit = audit_3mf_preflight(args.file)
    print(f"   File: {args.file.name} ({audit['size_mb']} MB) | Filament: {audit['filament_type']} | MD5 OK: {audit['md5_ok']} | Non-ASCII: {audit['non_ascii_lines']}")
    if audit["non_ascii_lines"] > 0:
        print("   WARNING: Non-ASCII characters detected in G-code comments!", file=sys.stderr)

    env_file = _find_env_file(args.env)
    ip, serial, code = load_bambu_config(env_file)
    print(f"2. Querying Bambu P1S LAN status (config from {env_file or 'env vars'})...")
    state = fetch_status(ip, serial, code)
    summarize_status(state)

    try:
        cam_path = capture_camera_frame(ip, code, args.camera_out)
        print(f"3. Captured fresh P1S bed camera frame -> {cam_path} ({cam_path.stat().st_size} bytes)")
    except Exception as exc:
        print(f"3. Camera snapshot skipped/failed: {exc}")

    if args.check_only:
        return 0

    gcode_state = str(state.get("print", {}).get("gcode_state", "")).upper()
    if args.do_print and gcode_state in ("RUNNING", "PREPARE", "PAUSE"):
        print(f"ABORT: P1S is currently busy (gcode_state={gcode_state}). Wait until IDLE/FINISH.", file=sys.stderr)
        return 1

    print(f"4. Uploading {args.file.name} to P1S SD card via FTPS (port 990)...")
    rname = upload_ftps(ip, code, args.file, remote_name=args.remote_name)
    print(f"   Uploaded -> /{rname}")

    if args.stage_only or not args.do_print:
        print("Staged on P1S SD card (not started). Re-run with --print to start via MQTT, or tap Print on the P1S screen.")
        return 0

    ams_units = (state.get("print", {}).get("ams") or {}).get("ams") or []
    use_ams = (not args.external) and bool(ams_units)
    if args.external or not ams_units:
        use_ams = False
        ams_map = [254]
        if not args.external:
            print("   No AMS attached (external spool tray 254 detected) -> use_ams=False, ams_mapping=[254]")
    elif args.ams_tray is not None:
        ams_map = [args.ams_tray]
    else:
        matched = _auto_pick_ams_tray(state, audit["filament_type"])
        if matched is None:
            print(
                f"ABORT: Could not auto-match an AMS tray for filament '{audit['filament_type']}'. "
                "Pass --ams-tray <0-3> or --external explicitly.",
                file=sys.stderr,
            )
            return 1
        print(f"   Auto-matched AMS Slot {matched} for {audit['filament_type']}")
        ams_map = [matched]

    print(f"5. Starting print on P1S via MQTT (/{rname}, use_ams={use_ams}, ams_mapping={ams_map}, bed_leveling={not args.no_leveling}, timelapse={args.timelapse})...")
    reply = start_print_mqtt(
        ip,
        serial,
        code,
        rname,
        ams_mapping=ams_map,
        use_ams=use_ams,
        bed_leveling=not args.no_leveling,
        timelapse=args.timelapse,
    )
    print("   MQTT reply:", json.dumps(reply))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
