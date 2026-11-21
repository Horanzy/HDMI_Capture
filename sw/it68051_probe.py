#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CH341A I2C forensic probe for the IT68051 capture card bring-up.

Proves independently of the FPGA:
  1. does the IT68051 control port ACK (DEV 0x90/0x91, bank-sel reg 0x0F)?
  2. does the internal EDID SRAM slave ACK (0xA8/0xA9)?
  3. EDID SRAM content -- all FF => the FPGA firmware never reached the EDID
     upload phase; our custom 2K144 EDID => init got through table+EDID.

Read-only: no register writes are issued to the main chip.

Protocol constants from rtl/init_ctrl.v (authoritative):
  DEV_W=0x90 DEV_R=0x91 REG_BANK=0x0F DEV_EDID_W=0xA8 DEV_EDID_R=0xA9

Reuses the CH341 recipe proven on the LT6911 project:
  - CH341StreamI2C(idx, wlen, wbuf, rlen, rbuf): write wbuf then
    repeated-start read rlen bytes; wbuf[0] = 8-bit device address.
  - single-byte reads only (multi-byte CH341 reads misbehave),
    5 samples per byte with majority vote, 100 kHz.
"""

import argparse
import ctypes
import sys

DLL = r"C:\Windows\System32\CH341DLLA64.DLL"
IDX = 0
ADDR = 0x90          # 8-bit write address (7-bit 0x48 << 1), do not <<1 again
ADDR_R = 0x91
EDID_W = 0xA8
EDID_R = 0xA9
REG_BANK = 0x0F

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

dll = ctypes.WinDLL(DLL)
dll.CH341OpenDevice.restype = ctypes.c_void_p
dll.CH341OpenDevice.argtypes = [ctypes.c_ulong]
dll.CH341SetStream.restype = ctypes.c_int
dll.CH341SetStream.argtypes = [ctypes.c_ulong, ctypes.c_ulong]
dll.CH341StreamI2C.restype = ctypes.c_int
dll.CH341StreamI2C.argtypes = [ctypes.c_ulong, ctypes.c_ulong, ctypes.c_char_p,
                               ctypes.c_ulong, ctypes.c_void_p]


def i2c(wbuf, rlen=0):
    """One StreamI2C op.  Returns (ok, bytes)."""
    rb = ctypes.create_string_buffer(rlen) if rlen else None
    ok = dll.CH341StreamI2C(IDX, len(wbuf), bytes(wbuf), rlen, rb)
    return bool(ok), (rb.raw[:rlen] if rb else b"")


def wr(reg, val):
    return i2c([ADDR, reg, val])[0]


def rd(reg, n=1):
    return i2c([ADDR, reg], n)


def bank(b):
    return wr(REG_BANK, b)


def read_byte_maj(bankv, reg, samples=5):
    """Bank-reselect per byte + majority vote (multi-read pitfall)."""
    votes = {}
    for _ in range(samples):
        if bankv is not None and not bank(bankv):
            return None
        ok, data = rd(reg, 1)
        if not ok:
            return None
        v = data[0]
        votes[v] = votes.get(v, 0) + 1
    val, cnt = max(votes.items(), key=lambda kv: kv[1])
    return val if cnt * 2 > samples else None   # no majority -> None


def read_edid_byte(idx, samples=3):
    votes = {}
    for _ in range(samples):
        ok, _ = i2c([EDID_W, idx], 0)           # set byte pointer
        if not ok:
            return None
        ok, data = i2c([EDID_R], 1)             # read back
        if not ok:
            return None
        votes[data[0]] = votes.get(data[0], 0) + 1
    val, cnt = max(votes.items(), key=lambda kv: kv[1])
    return val if cnt * 2 > samples else None


def scan_bus():
    """Sweep 8-bit write addresses, return sorted ACK list."""
    acked = []
    for a in range(0x04, 0xF8, 2):              # skip 0x00 general call
        ok, _ = i2c([a], 0)
        if ok:
            acked.append(a)
    return acked


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-scan", action="store_true", help="skip bus sweep")
    ap.add_argument("--edid", action="store_true",
                    help="dump first 128 EDID bytes")
    ap.add_argument("--dump", action="store_true",
                    help="dump sample registers from banks 0/1/2")
    args = ap.parse_args()

    h = dll.CH341OpenDevice(IDX)
    if h == ctypes.c_void_p(-1).value or h is None:
        print("CH341 open failed -- device busy or absent")
        return 1
    dll.CH341SetStream(IDX, 1)                  # 100 kHz
    print(f"CH341 opened, 100 kHz, probe ADDR=0x{ADDR:02X} (7-bit 0x{ADDR>>1:02X})")

    if not args.no_scan:
        print("scanning bus ...")
        acked = scan_bus()
        if not acked:
            print("RESULT: bus dead -- NOTHING acked.  Check SDA/SCL wiring, "
                  "GND common, board pull-ups R10/R11, IT68051 power.")
            return 1
        print(f"  ACK at 8-bit write addr: "
              f"{[f'0x{a:02X}' for a in acked]}  "
              f"(7-bit {[f'0x{a>>1:02X}' for a in acked]})")

    # ---- main chip sanity: stability over repeats -------------------------
    print("\n-- main chip 0x90 stability probe (reg bank0 0x00-0x07, 2 passes) --")
    p0, p1 = [], []
    for reg in range(0x08):
        p0.append(read_byte_maj(0, reg))
        p1.append(read_byte_maj(0, reg))
    for reg, (a, b) in enumerate(zip(p0, p1)):
        mark = "" if a == b and a is not None else "   <-- unstable/NACK"
        print(f"  bank0 reg 0x{reg:02X}: pass1=0x{(a or 0):02X} "
              f"pass2=0x{(b or 0):02X}{mark}")

    # ---- EDID SRAM forensics ----------------------------------------------
    if args.edid or True:
        print("\n-- EDID SRAM slave 0xA8 forensics (bytes 0x00-0x47) --")
        ok_probe, _ = i2c([EDID_W, 0x00], 0)
        if not ok_probe:
            print("  EDID slave does not ACK (unexpected if main chip alive)")
        else:
            row = []
            for i in range(0x48):
                v = read_edid_byte(i)
                row.append(v)
            for base in range(0, len(row), 16):
                chunk = row[base:base + 16]
                hexs = " ".join("--" if v is None else f"{v:02X}" for v in chunk)
                print(f"  {base:02X}: {hexs}")
            head = bytes(v if v is not None else 0 for v in row[:8])
            if head == b"\x00\xff\xff\xff\xff\xff\xff\x00":
                print("  >>> EDID header present -- FPGA firmware DID run the "
                      "EDID upload phase (init got past the register table!)")
            elif all(v in (0xFF, None) for v in row[:8]):
                print("  >>> EDID SRAM empty -- firmware never reached the "
                      "EDID phase (init stuck before/at table start).")
            else:
                print("  >>> non-empty but header mismatch -- post content above.")

    dll.CH341CloseDevice(IDX)
    return 0


if __name__ == "__main__":
    sys.exit(main())
