# USB HDMI 采集卡工程（IT68051 + GW5A-25 + FT601）

低延迟 USB 3.0 HDMI 视频采集卡工程：IT68051（FullBusDDR 双像素输出）→ GW5A-LV25UG324（动态居中裁剪 640×640 + 无损 packed YUV42210 + 板载 2Gbit DDR3 环形缓冲）→ FT601Q 32-bit 245 Sync FIFO → PC（Windows D3XX / Linux libusb）。

当前版本：**`v1.0`**（`main` 分支）——支持纯自主冷启、2K120 持续 `124.6–124.8 MB/s` 零丢行采集，以及任意分辨率/刷新率切换自动恢复。

## 目录结构

```text
hdmi_capture/
├── fpga/
│   ├── rtl/            # Verilog 源码（采集、DDR3 缓冲、FT601、IT68051 初始化与恢复状态机）
│   ├── ip/             # Gowin DDR3 PHY、外引 MD 总线 PLL wrapper 与 mDRP 适配器（源码资产，勿删）
│   ├── constr/         # 引脚约束（capture.cst）与时序约束（timing.sdc / timing_selftest.sdc）
│   ├── edid/           # 2K144 EDID 二进制/注释/校验与 RTL 生成脚本
│   ├── gowin/          # Gowin 工程与隔离构建脚本（hdmi_capture*.gprj, run_flow.py, *.tcl）
│   └── tb/             # Verilog Testbench 与打包/CSC 校验脚本
├── host/
│   ├── win_capture.py  # Windows D3XX 采集、抓帧与 --txtest 误码率测试（依赖同目录 FTD3XX.dll）
│   ├── linux_rx.py     # Linux libusb 采集接收器
│   ├── test_linux_rx.py
│   └── tools/          # 只读 CH341A I2C 诊断脚本（pixmode_status.py, it68051_probe.py）
└── docs/
    ├── architecture.md # 架构、协议与硬件接口说明
    ├── refs/           # 引脚表、EVB 参考源码、器件手册（PDF 本地保留，不入 Git）
    └── validation/     # 历史综合与 P&R 验证基线记录
```

## 快速构建与验证

### 1. FPGA 综合与布局布线（Gowin V1.9.11.03）

```powershell
python fpga/gowin/run_flow.py --name release_v1 --tcl run_pnr_selftest.tcl --timeout 240 --stall 60
```

发布版无心跳顶层：`--tcl run_pnr.tcl`。构建产物生成在 `fpga/gowin/impl/` 与 `fpga/gowin/runs/`（已由 `.gitignore` 忽略）。

### 2. 单元测试与校验

```powershell
python host/test_linux_rx.py
python fpga/tb/check_packed422.py
python fpga/tb/check_csc_rom.py
python fpga/edid/verify_edid.py
```

### 3. Windows 实机采集 / 自检

```powershell
python host/win_capture.py --video --secs 3 --out capture.png
python host/win_capture.py --txtest --secs 3
python host/tools/pixmode_status.py
```
