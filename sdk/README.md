# USB HDMI 采集卡 主机调用 SDK 与接入指南

本目录提供开箱即用的 **Windows** 与 **Linux / Jetson (ARM64 / x86_64)** 主机端采集代码与协议说明，对应固件为 **`v1_50m_crop_switch3`**（50 MHz 独立控制面 + DDR3 环形行缓冲 + FT601 USB 3.0，支持 `0x20` 640×640 裁剪 / `0x21` 全画面 8-bit YUY2 运行时切换）。

---

## 1. 目录结构

- `sdk/README.md`：本文档（协议格式、Windows / Linux 调用步骤、常见排查）
- `sdk/windows/capture_demo.py`：Windows 可复用 Python 封装类 `FT601Capture` 与抓图 CLI（支持 `with FT601Capture() as cap: rgb = cap.read_frame()`）
- `sdk/linux/hdmi_capture_rx.c`：Linux / Jetson 高性能 C 异步接收器（8 槽 `FT_ReadPipeAsync`，支持抓图保存 PPM 与逐秒吞吐/心跳监控）
- `sdk/linux/Makefile`：Linux / Jetson 一键编译配置

---

## 2. USB 数据包与控制协议

- **USB 设备**：FTDI FT601 (`VID=0x0403`, `PID=0x601F`)，USB 3.0 Bulk IN 端点 `0x82`（视频/心跳流），Bulk OUT 端点 `0x02`（控制命令）。
- **视频格式**：
  - **裁剪模式（默认，`cmd=0x20`）**：居中裁剪 **640×640**，每行 **16B 包头 + 1600B 载荷 = 1616B/行**，无损 10-bit YUV422（`fmt=5`，每 5 字节打包 2 个像素：`Cb[9:0] | Y0[19:10] | Y1[29:20] | Cr[39:30]`，BT.709 Limited Range）。
  - **全画面模式（`cmd=0x21`）**：输出完整有效画面，**8-bit YUY2**（`fmt=6`，字节序 `Y0, Cb, Y1, Cr`，每行 `16B 包头 + width*2 B 载荷`，如 1080p60 = `1920×1080`，`3856 B/行`，约 `250 MB/s`），无抽帧、零额外延迟。
- **包头结构（16 字节，小端）**：
  - `[3:0]` `frame_idx`（`uint32`）
  - `[5:4]` `line_idx`（`uint16`，`0..height-1`）
  - `[7:6]` `meta`（`fmt=6` 时为当前行宽 `width` 像素数；`fmt=5` 时为 `0`）
  - `[8]` 高 3 位 `typ = (b[8] >> 5) & 7`（`0 = 视频行包`，`1 = 16B 状态/心跳包`），`fmt = (b[8] >> 2) & 7`，`eolf = b[8] & 1`
  - `[11:9]` 同步字 `(b[9] & 0xEF) == 0xC2 && b[10] == 0x51 && b[11] == 0xA5`（可用于任意字节边界重同步）
  - `[13:12]` `drop_cnt`（行包，累计丢行数，稳定传输时保持不变）或心跳页载荷
  - `[15:14]` `status_bits`（`0x00FC` 表示 `stream_ok=1, htot_ok=1, vid_stable=1, init_done=1, hpd=1, online=1`）
- **控制命令（16 字节 `BFCP` 写端点 `0x02`）**：
  - `BFCP` + `cmd` + `0x08` + 10 字节 `0x00`
  - `cmd = 0x11`：退出测试模式，恢复正常视频流（推荐每次连接先发送一次）
  - `cmd = 0x20`：开启 640×640 裁剪模式（10-bit YUV422，`fmt=5`，上电默认）
  - `cmd = 0x21`：关闭裁剪，开启全画面 8-bit UYVY 模式（`fmt=6`，推荐信号源设为 1080p60）
  - `cmd = 0x10`：开启 FT601 32-bit PRBS/计数测试流
  - `cmd = 0x02`：触发 FPGA 侧 `SOFT_RESET`（强制重跑 IT68051 初始化与 EDID）

---

## 3. Windows 调用方法

### 3.1 环境准备
1. 安装 FTDI 官方 **D3XX Windows 驱动**（设备管理器中应识别为 `FTDI FT601 USB 3.0 Bridge Device`）。
2. 将官方 **`FTD3XX.dll`** 放在 `sdk/windows/FTD3XX.dll` 或仓库 `host/FTD3XX.dll`（`capture_demo.py` 会自动按顺序查找）。
3. 安装 Python 依赖：
   ```powershell
   pip install numpy pillow
   ```

### 3.2 命令行快速抓图测试
```powershell
# 默认 640x640 裁剪 (10-bit)
python sdk/windows/capture_demo.py --secs 3.0 --save capture_demo.png

# 全画面 8-bit UYVY (如 1080p60)
python sdk/windows/capture_demo.py --full --secs 3.0 --save capture_full.png
```
正常输出示例（2K120 下）：
```text
[WIN-SDK] 124.28 MB/s (... B in 3.00s), complete_640=..., drop_cnt=..., status=0x00FC
  saved capture_demo.png ((640, 640, 3))
```
也可以使用仓库自带的完整诊断工具：
```powershell
python host/win_capture.py --video --secs 5.0
python host/win_capture.py --txtest --secs 2.0
```

### 3.3 在自己的 Python 程序中调用
```python
from sdk.windows.capture_demo import FT601Capture

with FT601Capture() as cap:
    while True:
        rgb = cap.read_frame(timeout_s=2.0)  # np.ndarray, shape=(640, 640, 3), dtype=uint8
        if rgb is not None:
            # 送入推理/显示
            pass
```

---

## 4. Linux / Jetson (ARM64 / x86_64) 调用方法

### 4.1 安装 FTDI 官方 D3XX Linux SDK
1. 从 FTDI 官方页面下载对应架构的 Linux D3XX 压缩包（Jetson 选 **ARM-v8 / aarch64**）：
   - 下载地址：`https://ftdichip.com/drivers/d3xx-drivers/`
   - 示例包名：`libftd3xx-linux-arm-v8-1.1.8.tgz`
2. 解压并安装头文件、动态库与 udev 权限规则（**务必把 `Types.h` 和 `ftd3xx.h` 一起安装**）：
   ```bash
   mkdir -p /tmp/ftd3xx_sdk
   tar -xzf libftd3xx-linux-arm-v8-1.1.8.tgz -C /tmp/ftd3xx_sdk
   cd /tmp/ftd3xx_sdk/linux-arm-v8

   sudo install -m 0644 ftd3xx.h /usr/local/include/ftd3xx.h
   sudo install -m 0644 Types.h    /usr/local/include/Types.h
   sudo install -m 0755 libftd3xx.so.1.1.8 /usr/local/lib/libftd3xx.so.1.1.8
   sudo ln -sf libftd3xx.so.1.1.8 /usr/local/lib/libftd3xx.so
   sudo install -m 0644 51-ftd3xx.rules /etc/udev/rules.d/51-ftd3xx.rules
   sudo ldconfig
   sudo udevadm control --reload-rules
   sudo udevadm trigger
   ```
3. 验证 USB 3.0 协商速率（确认显示 `5000M`）：
   ```bash
   lsusb -t
   ```

### 4.2 编译与运行
```bash
cd sdk/linux
make
```
- **抓图测试（5 秒，保存末帧到 `frame.ppm`；加 `--full` 切换为全画面 8-bit）**：
  ```bash
  ./hdmi_capture_rx --secs 5 --out frame.ppm
  ./hdmi_capture_rx --full --secs 5 --out frame_full.ppm
  ```
- **实时每秒吞吐与心跳监控（例如长测 180 秒）**：
  ```bash
  ./hdmi_capture_rx --monitor 180
  ```
- **在自己的 C/C++ 项目中链接**：
  - 必须使用 **异步重叠队列**（`FT_InitializeOverlapped` + `FT_ReadPipeAsync` + `FT_GetOverlappedResult`，至少 8 槽 × 512 KB）；单线程同步 `FT_ReadPipe` 在 ARM64/Linux 下跑不满 124 MB/s。
  - 编译参数：`-I/usr/local/include -L/usr/local/lib -Wl,-rpath,/usr/local/lib -lftd3xx -lpthread -lm`。
  - 默认内核 `usbfs_memory_mb` 通常为 `16 MB`；当前 8 × 512 KB = `4 MB` 无需改动即可满速。若你的业务需要挂 >16 MB 在途 URB，请先调大 `/sys/module/usbcore/parameters/usbfs_memory_mb`。

---

## 5. 常见现象与排查

1. **主机不跑软件时，板子在做什么？**
   - 板子控制面运行在独立 50 MHz 晶振域，上电即自主锁 HDMI 信号，不依赖主机程序。
   - 主机软件未拉流时，FT601 FIFO 与板载 DDR3（上限 4 MiB）写满后自动拉起背压，前端整行丢弃新帧（计入 `drop_cnt`）待命。主机一开流会瞬间抽干缓冲（因此第 1 秒速率可能略高于稳态速率，属正常现象）。
2. **吞吐卡在 `0.02 MB/s`（`hb_pkts=1000/s`）或频繁重锁**
   - `0.02 MB/s` 是板子未锁定时每秒发送 1000 个 16B 心跳包的结果。
   - 2K120（5 Gbps TMDS）对 **HDMI 线材** 和 **一分二分配器** 信号完整性极其敏感；部分标称 HDMI 2.1 的线材或劣质分配器会导致 5 Gbps 下眼图恶化或偶发静音，优先更换短而可靠的 HDMI 线或高质量分配器验证。
3. **播放受保护网页视频时突然断流/重锁**
   - 当前固件按非加密采集初始化（未运行 HDCP 2.2 Repeater 认证）。浏览器播放受 DRM/HDCP 保护的视频或开启硬件保护通路时，合规分配器/显卡会切断未认证下行口的明文视频流；关闭受保护网页视频回到桌面或游戏画面即可立即恢复 `124+ MB/s`。

---

## 6. DirectShow 虚拟采集源（零拷贝 / 低延迟）接入规范

如果要将该采集卡封装为 Windows **DirectShow 视频采集源 Filter（`.ax` / COM DLL）**以接入 Veyra-NRVideo、OBS 等通用软件，请按以下硬件协议与低延迟参数实现（无需内核驱动，用户态直连 `FTD3XX.dll` 即可）：

1. **初始化与命令下发（`FT_WritePipe` 端点 `0x02`）**
   - `FT_Create(0, FT_OPEN_BY_INDEX, &h)` 打开设备，设超时 `FT_SetPipeTimeout(h, 0x82, 2000)` / `0x02`。
   - 依次下发两条 16B `BFCP` 控制包：
     - `{'B','F','C','P', 0x11, 8, 0...}`（`TX_TEST_OFF`，确保进入正常视频流）
     - `{'B','F','C','P', 0x21, 8, 0...}`（`CROP_OFF`，切换为全画面 8-bit `YUY2`）
2. **低尾延迟 USB 异步队列（`FT_ReadPipe` Overlapped，端点 `0x82`）**
   - 使用 **`64 KB × 32 槽`** 重叠异步队列（总在途 `2 MB`），1080p60（`250 MB/s`）下每 `~0.25 ms` 回调一次，避免 `512 KB` 带来的 `2 ms` 尾部聚合延迟。
3. **零拷贝 `MEDIASUBTYPE_YUY2` 拼帧**
   - 按同步字 `(b[9] & 0xEF) == 0xC2 && b[10] == 0x51 && b[11] == 0xA5` 定界；`typ = (b[8] >> 5) & 7`。
   - 仅处理 `typ == 0` 且 `fmt == (b[8] >> 2) & 7 == 6` 的行包：
     - `frame_idx = u32le(p + 0)`，`line_idx = u16le(p + 4)`，`width = u16le(p + 6)`（合法范围 `160..2560` 且 8 的倍数），`eolf = b[8] & 1`。
     - 每行总长 `16 + width * 2` 字节；载荷字节序已直接是原生 **`YUY2`**（`Y0, Cb, Y1, Cr`，**BT.709 Limited Range**），可直接 `memcpy` 进 `IMediaSample` 的第 `line_idx` 行（步长 `width * 2`，top-down 正向行序），禁止在 CPU 端做 YUV→RGB 转码。
     - 帧高判定：行包 `eolf == 1` 时 `height = line_idx + 1`（或收到 `typ == 1 && fmt == 6` 的帧尾 STATUS 包时读取 `u16le(p + 6)`）。
4. **DirectShow Filter 低延迟配置**
   - 实现 `IAMFilterMiscFlags` 返回 `AM_FILTER_MISC_FLAGS_IS_SOURCE`（声明为 Live Source，禁止时钟节流）。
   - `DecideBufferSize` 设为 **`cBuffers = 2`**（`cbBuffer = width * height * 2`），不做软件帧队列；收到完整一帧（或 `eolf=1` 行到达）立即 `Deliver()`。
   - 媒体类型声明：`MEDIATYPE_Video` + `MEDIASUBTYPE_YUY2` + `FORMAT_VideoInfo`，`biCompression = MAKEFOURCC('Y','U','Y','2')`，`biBitCount = 16`，`biHeight = height`（或 `-height` 视下游约定）。注册到 `CLSID_VideoInputDeviceCategory`。
