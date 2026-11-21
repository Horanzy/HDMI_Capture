#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Windows verification tool for v31+ FT601 firmware.

Modes:
  --video   Capture live 1080p60 stream, report MB/s, short-packet ratio,
            line-length gaps (1616 vs 1608), bit-12 health, cross-frame diff,
            and render a single raw frame PNG (no majority-vote masking).
  --txtest  Send BFCP cmd=0x10 (400 MB/s 32-bit counter), measure true FT601
            USB3 max throughput and per-bit error rates across DATA[31:0],
            then send BFCP cmd=0x11 to restore live video.
"""

import argparse
import collections
import ctypes
import os
import struct
import sys
import time

import numpy as np
from PIL import Image

sys.stdout.reconfigure(encoding="utf-8", errors="replace")


class OVERLAPPED(ctypes.Structure):
    _fields_ = [("Internal", ctypes.c_void_p),
                ("InternalHigh", ctypes.c_void_p),
                ("Offset", ctypes.c_uint32),
                ("OffsetHigh", ctypes.c_uint32),
                ("hEvent", ctypes.c_void_p)]


_dll = os.path.join(os.path.dirname(os.path.abspath(__file__)), "FTD3XX.dll")
dll = ctypes.WinDLL(_dll)
H = ctypes.c_void_p
dll.FT_Create.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(H)]
dll.FT_Close.argtypes = [H]
dll.FT_SetPipeTimeout.argtypes = [H, ctypes.c_ubyte, ctypes.c_uint32]
dll.FT_AbortPipe.argtypes = [H, ctypes.c_ubyte]
dll.FT_FlushPipe.argtypes = [H, ctypes.c_ubyte]
dll.FT_InitializeOverlapped.argtypes = [H, ctypes.POINTER(OVERLAPPED)]
dll.FT_ReleaseOverlapped.argtypes = [H, ctypes.POINTER(OVERLAPPED)]
dll.FT_ReadPipe.argtypes = [H, ctypes.c_ubyte, ctypes.c_void_p, ctypes.c_uint32,
                            ctypes.POINTER(ctypes.c_uint32),
                            ctypes.POINTER(OVERLAPPED)]
dll.FT_WritePipe.argtypes = [H, ctypes.c_ubyte, ctypes.c_void_p, ctypes.c_uint32,
                             ctypes.POINTER(ctypes.c_uint32),
                             ctypes.POINTER(OVERLAPPED)]
dll.FT_GetOverlappedResult.argtypes = [H, ctypes.POINTER(OVERLAPPED),
                                       ctypes.POINTER(ctypes.c_uint32),
                                       ctypes.c_int]

FT_OPEN_BY_INDEX = 0x10
FT_IO_PENDING = 24


def open_dev():
    h = H()
    rc = dll.FT_Create(ctypes.c_void_p(0), FT_OPEN_BY_INDEX, ctypes.byref(h))
    if rc != 0 or not h:
        raise RuntimeError(f"FT_Create rc={rc}")
    dll.FT_SetPipeTimeout(h, 0x82, 2000)
    dll.FT_SetPipeTimeout(h, 0x02, 2000)
    return h


def send_bfcp(h, cmd):
    pkt = struct.pack("<4sBB10s", b"BFCP", cmd, 8, b"\x00" * 10)
    buf = (ctypes.c_ubyte * 16).from_buffer_copy(pkt)
    sent = ctypes.c_uint32()
    rc = dll.FT_WritePipe(h, 0x02, buf, 16, ctypes.byref(sent), None)
    if rc != 0 or sent.value != 16:
        raise RuntimeError(f"BFCP cmd=0x{cmd:02x} write failed rc={rc} sent={sent.value}")


def capture_async(h, secs, slots_n=8, xfer=512 * 1024, keep_bytes=64 << 20):
    slots = []
    for _ in range(slots_n):
        buf = (ctypes.c_ubyte * xfer)()
        ov = OVERLAPPED()
        assert dll.FT_InitializeOverlapped(h, ctypes.byref(ov)) == 0
        slots.append([buf, ov])

    def submit(s):
        got = ctypes.c_uint32()
        rc = dll.FT_ReadPipe(h, 0x82, s[0], xfer, ctypes.byref(got), ctypes.byref(s[1]))
        if rc not in (0, FT_IO_PENDING):
            raise RuntimeError(f"FT_ReadPipe rc={rc}")

    for s in slots:
        submit(s)

    chunks = []
    kept = 0
    total = ncomp = nshort = 0
    sizes = []
    t0 = time.perf_counter()
    idx = 0
    try:
        while time.perf_counter() - t0 < secs:
            s = slots[idx]
            got = ctypes.c_uint32()
            rc = dll.FT_GetOverlappedResult(h, ctypes.byref(s[1]), ctypes.byref(got), 1)
            n = got.value
            if rc != 0:
                print(f"  GetOverlappedResult rc={rc} n={n}")
                if rc != 19:
                    break
            ncomp += 1
            if n < xfer:
                nshort += 1
            total += n
            sizes.append(n)
            if n:
                data = bytes(memoryview(s[0])[:n])
                chunks.append(data)
                kept += n
                while kept > keep_bytes and len(chunks) > 1:
                    kept -= len(chunks.pop(0))
            submit(s)
            idx = (idx + 1) % slots_n
    finally:
        dt = time.perf_counter() - t0
        dll.FT_AbortPipe(h, 0x82)
        for s in slots:
            g = ctypes.c_uint32()
            dll.FT_GetOverlappedResult(h, ctypes.byref(s[1]), ctypes.byref(g), 0)
            dll.FT_ReleaseOverlapped(h, ctypes.byref(s[1]))
    return b"".join(chunks), total, dt, ncomp, nshort, sizes


def decode_yuv42210_frame(rows_bytes):
    """Vectorized decode of 640 x 1600-byte packed YUV42210 rows -> (640, 640, 3) uint8 RGB."""
    raw = np.frombuffer(rows_bytes, dtype=np.uint8).reshape(640, 320, 5).astype(np.uint64)
    v = raw[:, :, 0] | (raw[:, :, 1] << 8) | (raw[:, :, 2] << 16) | (raw[:, :, 3] << 24) | (raw[:, :, 4] << 32)
    cb = (v & 0x3FF).astype(np.float32)
    y0 = ((v >> 10) & 0x3FF).astype(np.float32)
    y1 = ((v >> 20) & 0x3FF).astype(np.float32)
    cr = ((v >> 30) & 0x3FF).astype(np.float32)

    y = np.empty((640, 640), dtype=np.float32)
    y[:, 0::2] = y0
    y[:, 1::2] = y1
    cb_full = np.repeat(cb, 2, axis=1)
    cr_full = np.repeat(cr, 2, axis=1)

    yf = (y - 64.0) * (255.0 / 876.0)
    cbf = (cb_full - 512.0) * (2.0 / 896.0) * 128.0
    crf = (cr_full - 512.0) * (2.0 / 896.0) * 128.0
    # Match d3xx_frame.py exact BT.709 scale (cb/cr normalized to [-1,1] * 255/2 -> Wait: d3xx_frame used *2 without 128? Let's match ITU-R BT.709 limited 10-bit!)
    # Standard 10-bit limited BT.709: Y in [64,940] (span 876), Cb/Cr in [64,960] (span 896 -> [-0.5, +0.5] * 255)
    cbn = (cb_full - 512.0) * (255.0 / 896.0)
    crn = (cr_full - 512.0) * (255.0 / 896.0)
    r = np.clip(yf + 1.5748 * crn + 0.5, 0, 255).astype(np.uint8)
    g = np.clip(yf - 0.1873 * cbn - 0.4681 * crn + 0.5, 0, 255).astype(np.uint8)
    b = np.clip(yf + 1.8556 * cbn + 0.5, 0, 255).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


def run_video(args):
    h = open_dev()
    try:
        # Ensure normal video mode
        try:
            send_bfcp(h, 0x11)
        except Exception as e:
            print("note: cmd 0x11:", e)
        time.sleep(0.05)
        data, total, dt, ncomp, nshort, sizes = capture_async(h, args.secs, args.slots, args.xfer)
    finally:
        dll.FT_Close(h)

    print(f"[VIDEO] {total / dt / 1e6:.2f} MB/s ({total} B in {dt:.2f}s), "
          f"comp={ncomp}, short={nshort} ({nshort / max(ncomp, 1) * 100:.1f}%), "
          f"avg={total / max(ncomp, 1) / 1024:.1f} KB")
    print("  top transfer sizes:", collections.Counter(sizes).most_common(8))
    if args.save:
        open(args.save, "wb").write(data)

    b = np.frombuffer(data, dtype=np.uint8)
    m = ((b[:-2] & 0xEF) == 0xC2) & (b[1:-1] == 0x51) & (b[2:] == 0xA5)
    pos = np.where(m)[0] - 9
    pos = pos[(pos >= 0) & (pos + 16 <= len(data))]
    if len(pos) < 2:
        print("  NO SYNC HEADERS FOUND!")
        return 1

    c2 = int(np.sum(b[pos + 9] == 0xC2))
    d2 = int(np.sum(b[pos + 9] == 0xD2))
    gaps = np.diff(pos)
    gcnt = collections.Counter(gaps.tolist())
    print(f"  headers={len(pos)} (C2={c2}, D2={d2}), gap top 8: {gcnt.most_common(8)}")

    # Group complete frames (using only gap==1616 lines after initial drain)
    frames = collections.defaultdict(dict)
    drops = []
    for k in range(len(gaps)):
        p = int(pos[k])
        f, lidx, b8 = struct.unpack_from("<IHxxB", data, p)
        if (b8 >> 5) != 0:
            continue
        l = lidx & 0x3FF
        if l < 640 and gaps[k] == 1616:
            frames[f][l] = data[p + 16:p + 1616]
            drops.append(struct.unpack_from("<H", data, p + 12)[0])
    full_frames = sorted(f for f, rows in frames.items() if len(rows) == 640)
    print(f"  frames={len(frames)}, complete_640={len(full_frames)}, "
          f"drop_cnt={drops[0] if drops else -1}->{drops[-1] if drops else -1}")

    if full_frames:
        f_pick = full_frames[-1]
        rows_bytes = b"".join(frames[f_pick][l] for l in range(640))
        rgb = decode_yuv42210_frame(rows_bytes)
        Image.fromarray(rgb).save(args.out)
        print(f"  saved single raw frame f={f_pick} -> {args.out}")
        # Cross-frame identity check between last two complete frames
        if len(full_frames) >= 2:
            f_prev = full_frames[-2]
            diff_lines = sum(1 for l in range(640) if frames[f_pick][l] != frames[f_prev][l])
            # Byte-level diff ignoring bit 12
            a = np.frombuffer(b"".join(frames[f_pick][l] for l in range(640)), dtype="<u4")
            a2 = np.frombuffer(b"".join(frames[f_prev][l] for l in range(640)), dtype="<u4")
            x = a ^ a2
            print(f"  adjacent complete frames ({f_prev} vs {f_pick}): diff_lines={diff_lines}/640, "
                  f"diff_words={int(np.sum(x != 0))}/{len(a)}, diff_excl_b12={int(np.sum((x & np.uint32(0xFFFFEFFF)) != 0))}")
    return 0


def run_txtest(args):
    h = open_dev()
    try:
        send_bfcp(h, 0x10)
        time.sleep(0.05)
        # Drain any stale video first
        capture_async(h, 0.3, args.slots, args.xfer, keep_bytes=1 << 20)
        data, total, dt, ncomp, nshort, sizes = capture_async(h, args.secs, args.slots, args.xfer, keep_bytes=32 << 20)
        send_bfcp(h, 0x11)
    finally:
        dll.FT_Close(h)

    print(f"[TXTEST] {total / dt / 1e6:.2f} MB/s ({total} B in {dt:.2f}s), "
          f"comp={ncomp}, short={nshort} ({nshort / max(ncomp, 1) * 100:.1f}%), "
          f"avg={total / max(ncomp, 1) / 1024:.1f} KB")
    print("  top transfer sizes:", collections.Counter(sizes).most_common(8))
    u = np.frombuffer(data[:len(data) // 4 * 4], dtype="<u4")
    if len(u) < 1000:
        print("  too few words")
        return 1
    # Check sequential counter continuity masking bit 12 vs unmasked
    diffs = (u[1:] - u[:-1]) & 0xFFFFFFFF
    ok_exact = int(np.sum(diffs == 1))
    u_m = u & ~np.uint32(0x1000)
    # Build expected sequence from u[0] (assuming low bits accurate)
    # Find most common (u - idx) masked without bit 12
    idx = np.arange(len(u), dtype=np.uint32)
    base_m = (u[0] & ~np.uint32(0x1000))
    # Better: check step==1 ignoring bit 12: when (u[i] & 0xFFF) != 0xFFF, u_m[i+1]-u_m[i] should be 1
    non_carry = (u[:-1] & 0xFFF) != 0xFFF
    ok_no_b12 = int(np.sum(((u_m[1:] - u_m[:-1]) & 0xFFFFFFFF)[non_carry] == 1))
    print(f"  words={len(u)}: exact step+1={ok_exact}/{len(u)-1}, "
          f"step+1 (excl b12 carry)={ok_no_b12}/{int(np.sum(non_carry))}")
    # Check per-bit toggle/error rate vs expected counter anchored at word 1000
    # Find a word where 8 consecutive words increment by 1 (ignoring b12)
    start = None
    for i in range(min(100000, len(u) - 16)):
        if all(((int(u[i + k + 1]) - int(u[i + k])) & 0xFFFFEFFF) == 1 for k in range(8)):
            start = i
            break
    if start is not None:
        exp0 = int(u[start])
        # Fix bit 12 of exp0 by checking majority over 8192 words if needed
        exp = (np.arange(len(u) - start, dtype=np.uint32) + np.uint32(exp0))
        err = u[start:] ^ exp
        # If bit 12 is inverted/wrong in exp0, flip bit 12 of exp0
        if np.mean((err >> 12) & 1) > 0.5:
            exp = (np.arange(len(u) - start, dtype=np.uint32) + np.uint32(exp0 ^ 0x1000))
            err = u[start:] ^ exp
        bit_errs = [int(np.sum((err >> b) & 1)) for b in range(32)]
        bad = [(b, e) for b, e in enumerate(bit_errs) if e > 0]
        print(f"  counter anchor at {start} (val=0x{int(exp[0]):08x}), total checked={len(exp)}:")
        print(f"  per-bit errors (bit, count): {bad if bad else 'ALL 32 BITS ZERO ERRORS!'}")
    else:
        print("  could not lock onto counter! sample:", [hex(int(x)) for x in u[:16]])
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--txtest", action="store_true")
    ap.add_argument("--secs", type=float, default=3.0)
    ap.add_argument("--slots", type=int, default=8)
    ap.add_argument("--xfer", type=int, default=512 * 1024)
    ap.add_argument("--out", default="frame_v31.png")
    ap.add_argument("--save", default=None)
    args = ap.parse_args()
    if args.txtest:
        return run_txtest(args)
    return run_video(args)


if __name__ == "__main__":
    sys.exit(main())
