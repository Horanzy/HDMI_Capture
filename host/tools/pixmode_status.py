#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only IT68051 status dump over CH341A -- safe next to a running FPGA
init_ctrl ONLY while its FSM is parked (no video => no periodic I2C traffic).

If a read suddenly starts failing, the FPGA took the bus (service pass or
re-init) -- stop immediately.

Dumps: lock/status, input timing, AVI input format, and readback of every
register the init_ctrl video service chain writes, so bench can verify the
EVB-aligned dual-pixel configuration landed without reflashing.

Usage: python sw/pixmode_status.py [--speed 1]
"""

import argparse
import ctypes
import os
import sys
import time

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

DLL = r"C:\Windows\System32\CH341DLLA64.DLL"
DEV_W, DEV_R, REG_BANK = 0x90, 0x91, 0x0F
IDX = 0

dll = ctypes.WinDLL(DLL)
dll.CH341OpenDevice.restype = ctypes.c_void_p
dll.CH341OpenDevice.argtypes = [ctypes.c_ulong]
dll.CH341SetStream.restype = ctypes.c_int
dll.CH341SetStream.argtypes = [ctypes.c_ulong, ctypes.c_ulong]
dll.CH341StreamI2C.restype = ctypes.c_int
dll.CH341StreamI2C.argtypes = [ctypes.c_ulong, ctypes.c_ulong, ctypes.c_char_p,
                               ctypes.c_ulong, ctypes.c_void_p]


def i2c(wbuf, rlen=0):
    rb = ctypes.create_string_buffer(rlen) if rlen else None
    ok = dll.CH341StreamI2C(IDX, len(wbuf), bytes(wbuf), rlen, rb)
    return bool(ok), (rb.raw[:rlen] if rb else b"")


def rd_reg(bank, reg, samples=3):
    votes = {}
    for _ in range(samples):
        i2c([DEV_W, REG_BANK, bank])
        ok, d = i2c([DEV_W, reg], 1)
        if ok and len(d) == 1:
            votes[d[0]] = votes.get(d[0], 0) + 1
    if not votes:
        return None
    return max(votes.items(), key=lambda kv: kv[1])[0]


def u16(hi, lo):
    if hi is None or lo is None:
        return None
    return (hi << 8) | lo


def fmt(v):
    return "----" if v is None else f"0x{v:02X}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=int, default=1, help="0=20k 1=100k 2=400k")
    ap.add_argument("--samples", type=int, default=3)
    args = ap.parse_args()

    h = dll.CH341OpenDevice(IDX)
    if h == ctypes.c_void_p(-1).value or h is None:
        print("CH341 open failed (device busy/absent)")
        return 1
    dll.CH341SetStream(IDX, args.speed)

    try:
        s16 = rd_reg(0x0, 0x16, args.samples)
        s98 = rd_reg(0x0, 0x98, args.samples)
        ht = u16(rd_reg(0x0, 0x9C, args.samples), rd_reg(0x0, 0x9B, args.samples))
        hw = u16(rd_reg(0x0, 0x9E, args.samples), rd_reg(0x0, 0x9D, args.samples))
        vt = u16(rd_reg(0x0, 0xA3, args.samples), rd_reg(0x0, 0xA2, args.samples))
        vh = u16(rd_reg(0x0, 0xA5, args.samples), rd_reg(0x0, 0xA4, args.samples))
        avi1 = rd_reg(0x2, 0x15, args.samples)

        print("== lock / video state ==")
        if s16 is not None:
            print(f"0x16 = {fmt(s16)}  PWR5V={s16 >> 0 & 1} HDMI={s16 >> 1 & 1} "
                  f"RxCLK={s16 >> 2 & 1} Valid={s16 >> 3 & 1} Stable={s16 >> 4 & 1} "
                  f"IPLL_LOCK={s16 >> 5 & 1} SymLock={s16 >> 7 & 1}")
        else:
            print("0x16 read FAILED")
        if s98 is not None:
            print(f"0x98 = {fmt(s98)}  PxVideoStable={s98 >> 3 & 1} "
                  f"ColorDepth={s98 >> 4 & 0xF}")
        print(f"HTotal={ht} HDEW={hw} VTotal={vt} VDEW={vh}")
        print(f"AVI DB1 (bank2 0x15) = {fmt(avi1)}  input_fmt={None if avi1 is None else (avi1 >> 5) & 3}"
              " (00=RGB 01=YUV422 10=YUV444 11=YUV420, HDMI302: 00=444/422 by VIC)")

        print("== output-path readback (init_ctrl service chain writes) ==")
        r = {}
        for bank, reg in [(0x0, 0x64), (0x0, 0x22), (0x0, 0x6B), (0x0, 0x6C),
                          (0x0, 0x6E), (0x1, 0xC0), (0x1, 0xC1), (0x1, 0xBD),
                          (0x1, 0xB0), (0x1, 0xC5), (0x1, 0xC6), (0x1, 0x86)]:
            r[(bank, reg)] = rd_reg(bank, reg, args.samples)
        for (bank, reg), v in r.items():
            print(f"bank{bank} 0x{reg:02X} = {fmt(v)}")

        print("== interpretation ==")
        c0 = r[(0x1, 0xC0)]
        bd = r[(0x1, 0xBD)]
        b0 = r[(0x1, 0xB0)]
        d64 = r[(0x0, 0x64)]
        c6 = r[(0x1, 0xC6)]
        ok = True
        if s16 is None or (s16 & 0xA0) != 0xA0:
            print("  chip NOT locked (need 0x16 bit5/bit7) -- service chain won't have run")
            ok = False
        if c0 is None:
            print("  bank1 readback failed -- bus contention? stop and replug CH341")
            ok = False
        else:
            print(f"  pixel mode bit  1C0[0] = {c0 & 1} "
                  f"({'DUAL' if c0 & 1 else 'single'})   TTL clk 1C0[1] = {c0 >> 1 & 1}")
        if bd is not None:
            print(f"  RegLVLinkNum    1BD[5:4] = {(bd >> 4) & 3} "
                  f"({'2-link OK' if (bd >> 4) & 3 == 1 else 'NOT 01!'})")
        if b0 is not None:
            print(f"  RegEnDEOnly     1B0[0] = {b0 & 1} "
                  f"(dual wants 1)")
        if d64 is not None:
            print(f"  0x64 = {fmt(d64)}  EnLROut[2] = {d64 >> 2 & 1} (0=EvenOdd) "
                  f"SRAMRst[1] = {d64 >> 1 & 1} (0=running)")
        if c6 is not None:
            print(f"  tri-state 1C6 = {fmt(c6)} ({'released, dual pins DRIVEN' if c6 == 0 else 'tri-stated'})")
        if ht is not None and hw is not None:
            if ht in (2200, 1100) or hw in (1920, 960):
                tag = "reports PRE-SPLIT input width" if hw in (1920,) or ht in (2200,) \
                    else "reports HALVED per-link width"
                print(f"  timing regs {tag}: HTotal={ht} HDEW={hw}"
                      f" -> init_ctrl crop halving should be "
                      f"{'ON (current)' if hw == 1920 or ht == 2200 else 'OFF'}")
        if not ok:
            return 1
    finally:
        dll.CH341CloseDevice(IDX)
    return 0


if __name__ == "__main__":
    sys.exit(main())
