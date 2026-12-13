#!/usr/bin/env python3
"""Bambu Lab P1S Layer-Synced LAN Timelapse Recorder & Native SD-Card Puller.

Monitors a live Bambu P1S print over MQTT (port 8883) and captures a fresh
1280x720 JPEG from the chamber camera (port 6000) on every layer change
(plus periodic fallback), then automatically compiles:
  1. Full-resolution 1280x720 MJPEG `.avi` video (pure Python stdlib — no ffmpeg needed!)
  2. Lightweight animated `.gif` (if Pillow/PIL is available)
  3. Pulls the P1S's native onboard SD-card `/timelapse/` recording over Implicit FTPS!

Usage:
    py -u sim/p1s_timelapse.py --out-dir reports/benchy_p1s_test/timelapse_nosupport --fps 15
"""

from __future__ import annotations

import argparse
import pathlib
import ssl
import struct
import sys
import time
from typing import List, Optional

SIM_DIR = pathlib.Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import send_to_p1s as p1s


def _jpeg_dimensions(data: bytes) -> tuple[int, int]:
    """Extract (width, height) from JPEG SOF0/SOF2 header."""
    i = 2
    n = len(data)
    while i + 9 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker in (0xC0, 0xC1, 0xC2):
            h, w = struct.unpack(">HH", data[i + 5 : i + 9])
            return w, h
        if marker in (0xD8, 0xD9, 0x01) or (0xD0 <= marker <= 0xD7):
            i += 2
            continue
        seg_len = struct.unpack(">H", data[i + 2 : i + 4])[0]
        i += 2 + seg_len
    return 1280, 720


def write_mjpeg_avi(frame_paths: List[pathlib.Path], out_avi: pathlib.Path, fps: int = 15) -> pathlib.Path:
    """Wrap JPEG frames losslessly into a standard RIFF MJPEG `.avi` using pure stdlib."""
    if not frame_paths:
        raise ValueError("No frames to encode.")
    frames = [p.read_bytes() for p in frame_paths]
    width, height = _jpeg_dimensions(frames[0])
    n_frames = len(frames)
    usec_per_frame = int(round(1_000_000 / max(1, fps)))
    max_buf = max(len(f) for f in frames)

    def _chunk(fourcc: bytes, payload: bytes) -> bytes:
        pad = b"\x00" if (len(payload) & 1) else b""
        return fourcc + struct.pack("<I", len(payload)) + payload + pad

    def _list(list_type: bytes, body: bytes) -> bytes:
        return b"LIST" + struct.pack("<I", 4 + len(body)) + list_type + body

    # Main AVI header (avih, 56 bytes)
    avih = struct.pack(
        "<14I",
        usec_per_frame,  # dwMicroSecPerFrame
        max_buf * fps,   # dwMaxBytesPerSec
        0,               # dwPaddingGranularity
        0x10,            # dwFlags (AVIF_HASINDEX)
        n_frames,        # dwTotalFrames
        0,               # dwInitialFrames
        1,               # dwStreams
        max_buf,         # dwSuggestedBufferSize
        width,           # dwWidth
        height,          # dwHeight
        0, 0, 0, 0,      # dwReserved
    )

    # Stream header (strh, 56 bytes)
    strh = struct.pack(
        "<4s4sIHHIIIIIIIIhhhh",
        b"vids", b"MJPG",
        0,               # dwFlags
        0, 0,            # wPriority, wLanguage
        0,               # dwInitialFrames
        1, fps,          # dwScale, dwRate
        0,               # dwStart
        n_frames,        # dwLength
        max_buf,         # dwSuggestedBufferSize
        0,               # dwQuality
        0,               # dwSampleSize
        0, 0, width, height,
    )

    # BITMAPINFOHEADER (strf, 40 bytes)
    strf = struct.pack(
        "<IiiHH4sIiiII",
        40,              # biSize
        width, height,
        1, 24,           # biPlanes, biBitCount
        b"MJPG",         # biCompression
        width * height * 3,
        0, 0, 0, 0,
    )

    strl = _list(b"strl", _chunk(b"strh", strh) + _chunk(b"strf", strf))
    hdrl = _list(b"hdrl", _chunk(b"avih", avih) + strl)

    movi_chunks = bytearray()
    idx1 = bytearray()
    offset = 4  # relative to 'movi' list type tag
    for raw in frames:
        c = _chunk(b"00dc", raw)
        idx1.extend(struct.pack("<4sIII", b"00dc", 0x10, offset, len(raw)))
        movi_chunks.extend(c)
        offset += len(c)

    movi = _list(b"movi", bytes(movi_chunks))
    idx_chunk = _chunk(b"idx1", bytes(idx1))
    riff_body = b"AVI " + hdrl + movi + idx_chunk
    out_avi.parent.mkdir(parents=True, exist_ok=True)
    out_avi.write_bytes(b"RIFF" + struct.pack("<I", len(riff_body)) + riff_body)
    return out_avi


def write_gif_if_pil(frame_paths: List[pathlib.Path], out_gif: pathlib.Path, fps: int = 12, width: int = 640) -> Optional[pathlib.Path]:
    """Optional animated GIF compilation via Pillow (if installed in current Python)."""
    try:
        from PIL import Image
    except ImportError:
        return None
    if not frame_paths:
        return None
    # Subsample to <= 160 frames so GIF stays snappy & crisp (< 12 MB)
    stride = max(1, len(frame_paths) // 160)
    picks = frame_paths[::stride]
    if picks[-1] != frame_paths[-1]:
        picks.append(frame_paths[-1])
    imgs = []
    for fp in picks:
        im = Image.open(fp).convert("RGB")
        h = int(round(im.height * (width / im.width)))
        im = im.resize((width, h), Image.Resampling.LANCZOS)
        imgs.append(im)
    out_gif.parent.mkdir(parents=True, exist_ok=True)
    duration_ms = max(40, int(round(1000 / max(1, fps))))
    imgs[0].save(
        out_gif,
        save_all=True,
        append_images=imgs[1:],
        duration=duration_ms,
        loop=0,
        optimize=True,
    )
    return out_gif


def pull_latest_p1s_timelapse(ip: str, access_code: str, out_dir: pathlib.Path, since_epoch: float) -> Optional[pathlib.Path]:
    """Download the newest Bambu onboard SD-card `/timelapse/` file created during this print."""
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    ftp = p1s.ImplicitFTP_TLS(context=ctx)
    try:
        ftp.connect(host=ip, port=990, timeout=15)
        ftp.login(user="bblp", passwd=access_code)
        ftp.prot_p()
        entries: list[str] = []
        ftp.retrlines("NLST /timelapse", entries.append)
        vids = [e for e in entries if e.lower().endswith((".avi", ".mp4"))]
        if not vids:
            return None
        # Pick last lexicographically (Bambu names video_YYYY-MM-DD_HH-MM-SS.avi)
        latest = sorted(vids)[-1]
        fname = pathlib.Path(latest).name
        dest = out_dir / f"p1s_native_{fname}"
        remote_path = latest if latest.startswith("/") else f"/timelapse/{fname}"
        with dest.open("wb") as f:
            ftp.retrbinary(f"RETR {remote_path}", f.write, blocksize=65536)
        return dest
    except Exception as exc:
        print(f"   (Note: could not pull P1S native /timelapse/: {exc})", flush=True)
        return None
    finally:
        try:
            ftp.quit()
        except Exception:
            try:
                ftp.close()
            except Exception:
                pass


def record_timelapse(
    out_dir: pathlib.Path,
    *,
    env_path: Optional[pathlib.Path] = None,
    fps: int = 15,
    min_interval_s: float = 4.0,
    fallback_interval_s: float = 20.0,
    max_duration_s: float = 7200.0,
) -> dict:
    ip, serial, code = p1s.load_bambu_config(env_path)
    frames_dir = out_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    t_start = time.monotonic()
    wall_start = time.time()

    last_layer = -1
    last_snap_t = 0.0
    seen_active = False
    frames: List[pathlib.Path] = []

    print(f"[TIMELAPSE] Monitoring Bambu P1S ({ip}) -> {out_dir}", flush=True)
    while (time.monotonic() - t_start) < max_duration_s:
        try:
            st = p1s.fetch_status(ip, serial, code, wait_s=3.5)
        except Exception as exc:
            print(f"[TIMELAPSE] MQTT poll retry ({exc})", flush=True)
            time.sleep(4.0)
            continue

        pr = st.get("print", {})
        gstate = str(pr.get("gcode_state", "")).upper()
        layer = int(pr.get("layer_num") or 0)
        total_layers = int(pr.get("total_layer_num") or 0)
        pct = int(pr.get("mc_percent") or 0)
        stg = int(pr.get("stg_cur") or 0)

        if gstate in ("RUNNING", "PREPARE", "PAUSE"):
            seen_active = True

        now = time.monotonic()
        should_snap = False
        reason = ""
        if gstate == "RUNNING" and layer > last_layer and (now - last_snap_t) >= min_interval_s:
            should_snap = True
            reason = f"L{layer:03d}/{total_layers}"
        elif gstate in ("RUNNING", "PREPARE") and (now - last_snap_t) >= fallback_interval_s:
            should_snap = True
            reason = f"L{layer:03d}_poll_{pct}pct"

        if should_snap:
            fidx = len(frames) + 1
            fp = frames_dir / f"frame_{fidx:04d}_L{layer:03d}.jpg"
            try:
                p1s.capture_camera_frame(ip, code, fp, timeout=12.0, skip_frames=1)
                frames.append(fp)
                last_snap_t = now
                if layer > last_layer:
                    last_layer = layer
                if fidx <= 3 or fidx % 10 == 0 or layer == total_layers:
                    print(f"[TIMELAPSE] Frame #{fidx:03d} ({reason}, {pct}%, stage={stg}) -> {fp.name}", flush=True)
            except Exception as exc:
                print(f"[TIMELAPSE] Camera snap skipped: {exc}", flush=True)

        if seen_active and gstate in ("FINISH", "FAILED", "IDLE"):
            # Capture 3 clean final hero frames once finished
            for k in range(3):
                fp = frames_dir / f"frame_{len(frames)+1:04d}_FINAL{k+1}.jpg"
                try:
                    p1s.capture_camera_frame(ip, code, fp, timeout=12.0, skip_frames=1)
                    frames.append(fp)
                except Exception:
                    pass
                time.sleep(1.5)
            print(f"[TIMELAPSE] Print ended with state={gstate} ({pct}%, {len(frames)} frames captured).", flush=True)
            break

        time.sleep(3.5)

    out_avi = out_dir / "benchy_nosupport_timelapse.avi"
    out_gif = out_dir / "benchy_nosupport_timelapse.gif"
    result = {"frames": len(frames), "avi": None, "gif": None, "p1s_native": None}
    if frames:
        write_mjpeg_avi(frames, out_avi, fps=fps)
        result["avi"] = str(out_avi)
        print(f"[TIMELAPSE] Compiled 1280x720 MJPEG AVI -> {out_avi} ({out_avi.stat().st_size / 1e6:.2f} MB)", flush=True)
        gif_p = write_gif_if_pil(frames, out_gif, fps=min(12, fps))
        if gif_p is not None:
            result["gif"] = str(gif_p)
            print(f"[TIMELAPSE] Compiled animated GIF -> {gif_p} ({gif_p.stat().st_size / 1e6:.2f} MB)", flush=True)

    # Also pull the P1S's native onboard /timelapse/ recording once print finishes!
    time.sleep(5.0)
    native_p = pull_latest_p1s_timelapse(ip, code, out_dir, wall_start)
    if native_p is not None:
        result["p1s_native"] = str(native_p)
        print(f"[TIMELAPSE] Downloaded P1S native timelapse -> {native_p} ({native_p.stat().st_size / 1e6:.2f} MB)", flush=True)
    return result


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Record layer-synced LAN timelapse from Bambu Lab P1S.")
    ap.add_argument("--out-dir", type=pathlib.Path, default=pathlib.Path("reports/benchy_p1s_test/timelapse_nosupport"))
    ap.add_argument("--env", type=pathlib.Path, default=None)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--min-interval-s", type=float, default=3.5)
    ap.add_argument("--fallback-interval-s", type=float, default=18.0)
    ap.add_argument("--compile-only", action="store_true", help="Compile existing frames in --out-dir/frames and exit")
    args = ap.parse_args(argv)

    if args.compile_only:
        fdir = args.out_dir / "frames"
        fps_list = sorted(fdir.glob("*.jpg"))
        out_avi = write_mjpeg_avi(fps_list, args.out_dir / "benchy_nosupport_timelapse.avi", fps=args.fps)
        print(f"Compiled {len(fps_list)} frames -> {out_avi} ({out_avi.stat().st_size / 1e6:.2f} MB)")
        gif_p = write_gif_if_pil(fps_list, args.out_dir / "benchy_nosupport_timelapse.gif", fps=min(12, args.fps))
        if gif_p:
            print(f"Compiled GIF -> {gif_p} ({gif_p.stat().st_size / 1e6:.2f} MB)")
        return 0

    record_timelapse(
        args.out_dir,
        env_path=args.env,
        fps=args.fps,
        min_interval_s=args.min_interval_s,
        fallback_interval_s=args.fallback_interval_s,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
