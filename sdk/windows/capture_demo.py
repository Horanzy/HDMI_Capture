#!/usr/bin/env python3
"""Windows FT601 HDMI 采集卡 SDK 示例与可复用封装类。

特性:
- 使用官方 FTD3XX.dll 异步重叠队列 (16 x 512 KB)，支持 2K120 (124+ MB/s) 满速拉流。
- 解析 fmt 5 (16B 包头 + 1600B packed YUV42210 = 1616B/行) 640x640 居中裁剪帧，
  输出 (640, 640, 3) uint8 RGB numpy 数组。
- 既可作为库导入 (`with FT601Capture() as cap: rgb = cap.read_frame()`)，也可命令行直接抓图测试。
"""

import argparse
import ctypes
import os
import struct
import time

import numpy as np
from PIL import Image


class OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_void_p),
        ("InternalHigh", ctypes.c_void_p),
        ("Offset", ctypes.c_uint32),
        ("OffsetHigh", ctypes.c_uint32),
        ("hEvent", ctypes.c_void_p),
    ]


FT_OPEN_BY_INDEX = 0x10
FT_IO_PENDING = 24
LINE_BYTES = 1616
CROP_W = 640
CROP_H = 640


def _load_ftd3xx(dll_path=None):
    candidates = []
    if dll_path:
        candidates.append(dll_path)
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.append(os.path.join(here, "FTD3XX.dll"))
    candidates.append(os.path.abspath(os.path.join(here, "..", "..", "host", "FTD3XX.dll")))
    candidates.append("FTD3XX.dll")

    for path in candidates:
        if path == "FTD3XX.dll" or os.path.isfile(path):
            try:
                dll = ctypes.WinDLL(path)
                break
            except OSError:
                continue
    else:
        raise FileNotFoundError(
            "找不到 FTD3XX.dll，请将官方 FTD3XX.dll 放到 sdk/windows/ 或 host/ 目录下。"
        )

    h_type = ctypes.c_void_p
    dll.FT_Create.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(h_type)]
    dll.FT_Close.argtypes = [h_type]
    dll.FT_SetPipeTimeout.argtypes = [h_type, ctypes.c_ubyte, ctypes.c_uint32]
    dll.FT_AbortPipe.argtypes = [h_type, ctypes.c_ubyte]
    dll.FT_InitializeOverlapped.argtypes = [h_type, ctypes.POINTER(OVERLAPPED)]
    dll.FT_ReleaseOverlapped.argtypes = [h_type, ctypes.POINTER(OVERLAPPED)]
    dll.FT_ReadPipe.argtypes = [
        h_type,
        ctypes.c_ubyte,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(OVERLAPPED),
    ]
    dll.FT_WritePipe.argtypes = [
        h_type,
        ctypes.c_ubyte,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(OVERLAPPED),
    ]
    dll.FT_GetOverlappedResult.argtypes = [
        h_type,
        ctypes.POINTER(OVERLAPPED),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.c_int,
    ]
    return dll


def decode_yuv42210_frame(rows_bytes):
    """将 640 行 x 1600B 的 fmt 5 packed YUV42210 数据解码为 (640, 640, 3) uint8 RGB。"""
    raw = np.frombuffer(rows_bytes, dtype=np.uint8).reshape(CROP_H, CROP_W // 2, 5).astype(np.uint64)
    v = (
        raw[:, :, 0]
        | (raw[:, :, 1] << 8)
        | (raw[:, :, 2] << 16)
        | (raw[:, :, 3] << 24)
        | (raw[:, :, 4] << 32)
    )
    cb = (v & 0x3FF).astype(np.float32)
    y0 = ((v >> 10) & 0x3FF).astype(np.float32)
    y1 = ((v >> 20) & 0x3FF).astype(np.float32)
    cr = ((v >> 30) & 0x3FF).astype(np.float32)

    y = np.empty((CROP_H, CROP_W), dtype=np.float32)
    y[:, 0::2] = y0
    y[:, 1::2] = y1
    cb_full = np.repeat(cb, 2, axis=1)
    cr_full = np.repeat(cr, 2, axis=1)

    yf = (y - 64.0) * (255.0 / 876.0)
    cbn = (cb_full - 512.0) * (255.0 / 896.0)
    crn = (cr_full - 512.0) * (255.0 / 896.0)
    r = np.clip(yf + 1.5748 * crn + 0.5, 0, 255).astype(np.uint8)
    g = np.clip(yf - 0.1873 * cbn - 0.4681 * crn + 0.5, 0, 255).astype(np.uint8)
    b = np.clip(yf + 1.8556 * cbn + 0.5, 0, 255).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


class FT601Capture:
    """面向业务集成的 Windows FT601 采集卡封装。"""

    def __init__(self, index=0, dll_path=None, slots=16, xfer_size=512 * 1024):
        self.dll = _load_ftd3xx(dll_path)
        self.index = index
        self.slots_n = slots
        self.xfer_size = xfer_size
        self.h = ctypes.c_void_p()
        self._slots = []

    def open(self):
        rc = self.dll.FT_Create(ctypes.c_void_p(self.index), FT_OPEN_BY_INDEX, ctypes.byref(self.h))
        if rc != 0 or not self.h:
            raise RuntimeError(f"FT_Create 失败 rc={rc}（请确认 USB 3.0 已连接且已安装 FTDI D3XX 驱动）")
        self.dll.FT_SetPipeTimeout(self.h, 0x82, 2000)
        self.dll.FT_SetPipeTimeout(self.h, 0x02, 2000)
        self.send_cmd(0x11)  # TX_TEST_OFF: 确保处于正常视频流模式
        self._init_slots()
        return self

    def close(self):
        if self.h:
            self.dll.FT_AbortPipe(self.h, 0x82)
            for _, ov in self._slots:
                self.dll.FT_ReleaseOverlapped(self.h, ctypes.byref(ov))
            self._slots.clear()
            self.dll.FT_Close(self.h)
            self.h = ctypes.c_void_p()

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def send_cmd(self, cmd):
        """发送 BFCP 控制命令: 0x02=SOFT_RESET, 0x10=TX_TEST_ON, 0x11=TX_TEST_OFF。"""
        pkt = struct.pack("<4sBB10s", b"BFCP", cmd, 8, b"\x00" * 10)
        buf = (ctypes.c_ubyte * 16).from_buffer_copy(pkt)
        sent = ctypes.c_uint32()
        rc = self.dll.FT_WritePipe(self.h, 0x02, buf, 16, ctypes.byref(sent), None)
        if rc != 0 or sent.value != 16:
            raise RuntimeError(f"BFCP cmd=0x{cmd:02x} 发送失败 rc={rc}")

    def _init_slots(self):
        self._slots = []
        for _ in range(self.slots_n):
            buf = (ctypes.c_ubyte * self.xfer_size)()
            ov = OVERLAPPED()
            rc = self.dll.FT_InitializeOverlapped(self.h, ctypes.byref(ov))
            if rc != 0:
                raise RuntimeError(f"FT_InitializeOverlapped 失败 rc={rc}")
            self._slots.append([buf, ov])
            self._submit(self._slots[-1])

    def _submit(self, slot):
        got = ctypes.c_uint32()
        rc = self.dll.FT_ReadPipe(self.h, 0x82, slot[0], self.xfer_size, ctypes.byref(got), ctypes.byref(slot[1]))
        if rc not in (0, FT_IO_PENDING):
            raise RuntimeError(f"FT_ReadPipe 提交失败 rc={rc}")

    def capture_window(self, secs=2.0, keep_bytes=32 << 20):
        """持续拉流 `secs` 秒，返回 (raw_bytes, stats_dict, last_rgb_or_None)。"""
        chunks = []
        kept = 0
        total = 0
        idx = 0
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < secs:
            slot = self._slots[idx]
            got = ctypes.c_uint32()
            rc = self.dll.FT_GetOverlappedResult(self.h, ctypes.byref(slot[1]), ctypes.byref(got), 1)
            if rc != 0 and got.value == 0:
                self._submit(slot)
                idx = (idx + 1) % self.slots_n
                continue
            n = got.value
            if n > 0:
                total += n
                raw = bytes(slot[0][:n])
                chunks.append(raw)
                kept += n
                while kept > keep_bytes and len(chunks) > 1:
                    kept -= len(chunks.pop(0))
            self._submit(slot)
            idx = (idx + 1) % self.slots_n

        dt = max(time.perf_counter() - t0, 1e-6)
        data = b"".join(chunks)
        rgb, meta = self._extract_latest_frame(data)
        meta["mb_s"] = total / dt / 1e6
        meta["total_bytes"] = total
        meta["secs"] = dt
        return data, meta, rgb

    def read_frame(self, timeout_s=2.0):
        """阻塞等待并返回最新一帧完整 (640, 640, 3) uint8 RGB；超时返回 None。"""
        t0 = time.perf_counter()
        idx = 0
        rows = {}
        cur_f = None
        tail = b""
        while time.perf_counter() - t0 < timeout_s:
            slot = self._slots[idx]
            got = ctypes.c_uint32()
            rc = self.dll.FT_GetOverlappedResult(self.h, ctypes.byref(slot[1]), ctypes.byref(got), 1)
            n = got.value
            if rc == 0 and n > 0:
                buf = tail + bytes(slot[0][:n])
                pos = 0
                limit = len(buf)
                while pos + 16 <= limit:
                    if (buf[pos + 9] & 0xEF) == 0xC2 and buf[pos + 10] == 0x51 and buf[pos + 11] == 0xA5:
                        typ = (buf[pos + 8] >> 5) & 7
                        if typ == 0:
                            if pos + LINE_BYTES > limit:
                                break
                            f = struct.unpack_from("<I", buf, pos)[0]
                            l = struct.unpack_from("<H", buf, pos + 4)[0]
                            if cur_f != f:
                                rows.clear()
                                cur_f = f
                            if l < CROP_H:
                                rows[l] = buf[pos + 16 : pos + LINE_BYTES]
                                if len(rows) == CROP_H:
                                    self._submit(slot)
                                    frame_bytes = b"".join(rows[i] for i in range(CROP_H))
                                    return decode_yuv42210_frame(frame_bytes)
                            pos += LINE_BYTES
                        else:
                            pos += 16
                    else:
                        pos += 4
                tail = buf[pos:]
            self._submit(slot)
            idx = (idx + 1) % self.slots_n
        return None

    @staticmethod
    def _extract_latest_frame(data):
        n = len(data)
        rows = {}
        best_rows = None
        cur_f = None
        complete = 0
        first_drop = last_drop = last_status = None
        p = 0
        while p + 16 <= n:
            if (data[p + 9] & 0xEF) == 0xC2 and data[p + 10] == 0x51 and data[p + 11] == 0xA5:
                typ = (data[p + 8] >> 5) & 7
                drop, st = struct.unpack_from("<HH", data, p + 12)
                last_status = st
                if typ == 0:
                    if p + LINE_BYTES > n:
                        break
                    if first_drop is None:
                        first_drop = drop
                    last_drop = drop
                    f = struct.unpack_from("<I", data, p)[0]
                    l = struct.unpack_from("<H", data, p + 4)[0]
                    if cur_f != f:
                        if len(rows) == CROP_H:
                            complete += 1
                            best_rows = dict(rows)
                        rows.clear()
                        cur_f = f
                    if l < CROP_H:
                        rows[l] = data[p + 16 : p + LINE_BYTES]
                    p += LINE_BYTES
                else:
                    p += 16
            else:
                p += 4
        if len(rows) == CROP_H:
            complete += 1
            best_rows = dict(rows)
        rgb = None
        if best_rows is not None:
            rgb = decode_yuv42210_frame(b"".join(best_rows[i] for i in range(CROP_H)))
        return rgb, {
            "complete_frames": complete,
            "drop_first": first_drop,
            "drop_last": last_drop,
            "status": last_status,
        }


def main():
    ap = argparse.ArgumentParser(description="Windows FT601 HDMI 采集卡 SDK 示例")
    ap.add_argument("--secs", type=float, default=3.0, help="持续采集秒数 (默认 3.0)")
    ap.add_argument("--save", type=str, default="capture_demo.png", help="保存最新一帧 PNG 路径")
    ap.add_argument("--dll", type=str, default=None, help="可选 FTD3XX.dll 路径")
    args = ap.parse_args()

    with FT601Capture(dll_path=args.dll) as cap:
        _, meta, rgb = cap.capture_window(secs=args.secs)
        st_str = f"0x{meta['status']:04X}" if meta["status"] is not None else "N/A"
        print(
            f"[WIN-SDK] {meta['mb_s']:.2f} MB/s ({meta['total_bytes']} B in {meta['secs']:.2f}s), "
            f"complete_640={meta['complete_frames']}, drop_cnt={meta['drop_first']}->{meta['drop_last']}, "
            f"status={st_str}"
        )
        if rgb is not None and args.save:
            Image.fromarray(rgb).save(args.save)
            print(f"  saved {args.save} ({rgb.shape})")
        elif rgb is None:
            print("  未抓到完整 640x640 帧（请检查 HDMI 信号源与连接）")


if __name__ == "__main__":
    main()
