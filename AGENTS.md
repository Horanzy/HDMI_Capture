# USB HDMI 采集卡工程索引

## 分支状态

当前 `main` 已更新为 **`v1_50m_final2`（50 MHz 独立控制面 + SAREQ/温度计 EQ + DDR3 环形缓冲）**。

- **当前验证比特流**：`v1_50m_final2`（由 `fpga/gowin/hdmi_capture_selftest.gprj` /
  `fpga/rtl/it68051_capture_top_selftest.v` 生成，0 setup / 0 hold 违例，
  `clk_vid=151.240 MHz` 最差 `+0.028 ns`、`clk_usb=100.477 MHz`、
  `ddr_ui_clk=105.441 MHz`、`ddr50_clk=90.979 MHz`）。
- **板级已测项**：
  - **Windows**（2K120 8bit RGB）：普通线直连 `124.52 MB/s`（0 丢行，相邻静止帧 `diff_words=0`）、
    HDMI 2.1 线直连 `124.32 MB/s`（0 丢行）、一分二分配器 `124.28 MB/s`（0 丢行）；
  - **Jetson Linux ARM64**（官方 FTDI D3XX 1.1.8 异步队列）：HDMI 直连 3 分钟长测 `124.11 MB/s`
    （`22.340 GB / 180 s`，`drop_events=0`）；新的一分二分配器 5 分钟长测 `124.11 MB/s`
    （`37.235 GB / 300 s`，`drop_events=0`）；
  - **FT601 `--txtest`**：`338.16 MB/s` 全 32-bit 零误码。
- **未覆盖的正式 signoff 项**：非 2K 分辨率静态单帧居中/色条核对、2K144 实板
  长跑、HDMI 物理拔插与端到端延迟标定。

## 当前架构（`main` / `v1.0`）

```text
IT68051 FullBusDDR -> iddr_bus_in -> video_stream
    -> 16KiB 异步 FIFO -> ddr3_line_buffer -> 板载 2Gbit DDR3 环形缓冲
    -> 16KiB 异步 FIFO -> FT601 -> Linux/PC
```

- 默认 `AUTO_FORMAT=0`：固定 10bit YUV422，fmt 5 无损 packed YUV42210，
  16B 头 + 1600B 载荷/行。
- `AUTO_FORMAT=1`：保留 fmt 0–4 raw-slot 分支；高刷新连续行不能沿用 DDR
  默认通路的带宽结论。
- DDR3 **不攒整帧**。`ddr3_line_buffer` 把 2Gbit 空间当作 128bit 字环形队列；
  默认 `RING_WORDS_LOG2=24`、读水位 64 字、逻辑积压上限
  `MAX_BACKLOG_WORDS=65536`（1 MiB）、读写交替块大小 `BURST_WORDS=32`。
- 写侧两项预取、读侧多 outstanding、输出 FIFO 空间预留；双向同时工作时
  以 32-word 块交替，单向可占满命令槽。
- `backlog_throttle` 同步回视频域阻止新行，整行丢弃计入 `drop_cnt`；
  已进入 FIFO/ring 的数据继续排空，写指针不得覆盖未读数据。
- `init_calib_complete` 同步到 USB 域门控流输出。DDR3 只吸收瞬时速率差和
  短时 USB 抖动，不突破长期平均带宽守恒，不承诺无限缓冲。
- **v1.0 切换鲁棒性机制**：
  - `video_stream`：`after_vs` 屏蔽 VBlank `htot` 污染、移除奇偶误杀、`dim_mismatch`
    实时比对 `exp_de_w`/`exp_v_act` 检测任意宽高/缩小切换、行中途断流零填充
    补齐 101 字原子包。
  - `init_ctrl`：运行在板载 50 MHz 晶振域（脱离 FT601 100 MHz 时钟），失锁必清 `detect_done`；
    0–1 档先跑芯片自带分通道硬件 SAREQ（DFE 开/关），2–15 档兜底官方 14 档反向温度计手动 EQ
    （`0xFF -> 0xFE -> 0xBF -> ... -> 0x83`，400 ms/档）+ `0x7E5[4:2]` 自动翻转、
    HDMI 1.4/拔线恢复（`722/727..729/7E5/02B`）、`0x22` 后重建 Even-Odd `0x64` /
    `1C4=0x40` / `1C9=0x22` / `0x4F` 解除 AVMute；有 5V 与时钟时不再周期性拉低 HPD 导致 PC 闪屏，
    仅 7.5 s 保 HPD 软复位（无时钟 6.0 s 单次升级至 `M_RST_LO`）；`ALIVE_TIMEOUT=40 ms`、
    `STREAM_LOST_MS=200 ms` 容忍分配器 20 ms 级瞬断而不重扫。
  - `ft601_master` / `ft601_cmd_rx`：TXE 拒收零丢字重绕、4 KB 突发、`S_BURST`
    排空超时逃逸、Fig 4.6 连续读 + 滑窗 `BFCP` 命令解码。

## 冻结决策

### 时钟与 PLL

- DDR PLL 输入只能是 T9 50MHz 有源晶振；禁止使用 FT601 100MHz。
- PLL：VCO=800MHz，`clkout0=50MHz` 控制时钟，`clkout2=400MHz` memory clock；
  PHY 1:4 分频得到 100MHz UI。
- 只使用 GW5A-25 官方**变体 B**外引 MD 总线 PLL wrapper。禁止恢复含内部
  `PLL_INIT` 的变体 A；MD 总线只能有一个驱动者。
- 加密 `fpga/ip/pll_mDRP_intf.v` 的实际端口为
  `clk/rst_n/pll_lock/wr/mdrp_inc/mdrp_op/mdrp_wdata/mdrp_rdata`。以该文件
  端口为源，不要照抄只有 `pll_stop/mdrdo` 等旧说明。
- `pll_stop` 从 PHY 域进 50MHz 域先过两级同步；同步 stop 的相对边沿产生
  一拍 `wr`，并在 PLL lock 未建立时保持 `wr=0`。
- PHY 的 `pll_lock` 使用原始 lock；mDRP 控制使用同步后的 lock。
- `pll_mDRP_intf.rst_n` 固定为 1，PLL wrapper `reset` 固定为 0，与官方
  参考流程一致。
- PLL wrapper 和 `.ipc` 是已核对资产。Gowin 1.9.11.03 对旧 `.ipc` 的
  `read_ipc` 会崩溃，`fpga/ip/gen_ips.tcl` 只重新生成 DDR PHY，禁止自动覆盖 PLL。

### DDR PHY 与缓冲

- DDR3-800：`Memory_Clock=400MHz`、1:4、x16、BL8、128bit 用户字。
- 每次用户命令搬一个 16B 字，DDR 地址步进 `+8`；不要退回每字等读返回的
  旧 FSM，那会把双向吞吐限制在约 200MB/s。
- DDR 球位以 `fpga/constr/capture.cst` 的 ACG525 DDR3 段和已核对的 ACG525
  `DDR3.csv` 为准：单端 `SSTL15_I`、差分 `SSTL15D_I`。不要再引用早期错误
  球位。Gowin IDE 同时只支持一个 cst，所有物理约束统一在
  `fpga/constr/capture.cst`，不要再拆出独立的 DDR cst 文件。
- UI 域复位释放必须经 `ddr_ui_rst_sync`，不能直接把 USB 域释放当 UI 异步复位。

### 时序与构建

- 实际硬件时钟固定为视频不超过 148.5MHz、T9/PLL/DDR/UI=50/400/100MHz。
- `fpga/constr/timing.sdc` 有意过约束为视频 150.602MHz、T9 52.499MHz
（派生 UI 104.998MHz），用于给优化器留余量。它是优化目标，不是硬件超频。
- 板级 I/O 数值是估算约束，不是叠层/长度 signoff。
- `fpga/gowin/run_pnr.tcl` 必须显式固定 `place_option=0`、`route_option=0` 和
  `correct_hold_violation=1`，避免复用上一次试验的工程状态。
- 当前 `hdmi_capture_selftest.gprj`（`v1_50m_final2`）结果：0 setup / 0 hold，最差 setup `+0.028ns`，
  实际 Fmax 视频 `151.240MHz`、UI `105.441MHz`、USB `100.477MHz`、控制面 `ddr50_clk 90.979MHz`。
  不得把该余量当成硬件实测极限。

## 权威目录

后续只修改 `C:\Users\i1761\Documents\hdmi_capture`。
`hdmi_capture_auto_test` 是隔离实验/参考资料区，Gowin 生成目录不是权威源码。

### RTL（`fpga/rtl/`）

- `it68051_capture_top.v` / `it68051_capture_top_selftest.v`：顶层（与带 1 ms 停流诊断心跳的 selftest 包装顶层）、DCE、复位、CDC、FT601、DDR/mDRP 接线。
- `iddr_bus_in.v`：60bit DDR 输入；默认 YUV422 有 20 个 NC 通道。
- `video_stream.v`：动态 crop、fmt 0–5、80→128bit 打包、行/状态包、
  `dim_mismatch` 分辨率变化检测、原子零填充、`ddr_throttle` 整行门控。
- `ddr3_line_buffer.v`：DDR3 ring、预取、多 outstanding、32-word 块交替、积压水位和背压。
- `async_fifo_dc.v`：1024×128bit 双时钟 FIFO，不是整帧缓冲。
- `csc_matrix_rom.v`、`init_ctrl.v`、`it68051_init_rom.v`、`it68051_init_rom_plain.v`、`edid_init.v`：
  CSC、初始化、EDID、9 档 EQ、两级恢复看门狗、HPD/热插拔。
- `init_ctrl.v` 视频服务链按 EVB `STATEV_VidStable` 时序在视频锁定后配置
  TTL 输出通路（EvenOdd 双像素 `0xC0/0xBD/0xB0/0xC1`、`0x64` 模式位 +
  `RegVidSRAMRst` 脉冲、`0x22 RegVdoRst` 脉冲、重配 `0x64` / `1C4=0x40` /
  `1C9=0x22` / `0x4F`、之后才释放 tri-state）；
  不要把 `0xC0/0xBD/0x64` 写回 EDID 脚本或初始化表里提前执行。
- `fpga/rtl/edid_init.v` 是 `fpga/edid/gen_edid_init_rtl.py` 从
  `fpga/edid/edid_lt2k120_final.json` 生成的产物，不要手改；脚本尾部以
  `0x1C5=0xFF/0x1C6=0xFF`（视频 IO 三态）收尾，对应 EVB WaitSync 行为。
- `ft601_master.v`、`ft601_cmd_rx.v`、`i2c_master_od.v`、`bringup_heartbeat.v`、`pattern_stream.v`：主机链路、板级控制与可选自检诊断模块。

### IP（`fpga/ip/`，全部保留，不要当垃圾删）

- `fpga/ip/gowin_pll_ddr3/gowin_pll_ddr3.v`：变体 B 外引 MD wrapper；
  `PLLA_inst` 直接位于该层，SDC 路径是 `u_ddr_pll/PLLA_inst/...`。
- `fpga/ip/gowin_pll_ddr3/gowin_pll_ddr3.ipc`、`gowin_pll_ddr3_tmp.v`：
  已核对参数和例化模板。
- `fpga/ip/pll_mDRP_intf.v`：官方加密 mDRP 适配器，可综合。
- `fpga/ip/ddr3_memory_interface/`：DDR PHY `.ipc`、生成 `.v`、`*_tmp.v` 和
  `.vo` 仿真网表。当前工具生成不稳定，已提交的是权威副本。
- 已删除的 `pll_init.v`、`gowin_pll_ddr3_mod.v`、`_mod_tmp.v`、
  `gowin_pll_ddr3.mod` 属于变体 A，不要从旧工程恢复或重新加入工程。

### 约束与构建（`fpga/constr/` & `fpga/gowin/`）

- `fpga/constr/capture.cst`（含全部 IO 与 ACG525 DDR3 球位）、`fpga/constr/timing.sdc`、`fpga/constr/timing_selftest.sdc`
- `fpga/gowin/hdmi_capture.gprj` / `fpga/gowin/hdmi_capture_selftest.gprj`：当前 RTL 加 `fpga/ip/pll_mDRP_intf.v`、新 PLL wrapper、DDR PHY
  和约束文件；不得引用已删除的变体 A 文件。
- `fpga/gowin/run_flow.py`、`run_syn.tcl`、`run_pnr.tcl`、`run_pnr_selftest.tcl`：隔离运行、超时/停滞处理；
  P&R 前强制重新综合并固定选定策略。

```powershell
python fpga/gowin/run_flow.py --name release_v1 --tcl run_pnr_selftest.tcl --timeout 240 --stall 60
```

### 主机、SDK、测试与 EDID（`sdk/`、`host/`、`fpga/tb/`、`fpga/edid/`）

- `sdk/`：面向接入方的开箱即用 SDK 与文档（`sdk/README.md`、`sdk/windows/capture_demo.py`、`sdk/linux/hdmi_capture_rx.c` & `Makefile`）。
- `host/linux_rx.py`、`host/test_linux_rx.py`：六格式、任意分包、完整帧校验。
- `host/win_capture.py`、`host/tools/pixmode_status.py`、`host/tools/it68051_probe.py`：Windows 实测与只读 I2C 诊断。
- `fpga/edid/gen_edid_init_rtl.py`、`fpga/edid/edid_lt2k120_final.json`、`fpga/edid/verify_edid.py`：EDID 生成与校验。
- `fpga/tb/`：`ddr3_line_buffer_tb.v`、`ddr3_line_buffer_throughput_tb.v`、`ddr3_line_buffer_latency_tb.v`、`ft601_cmd_dbg_tb.v`、`i2c_master_od_tb.v`、`bringup_heartbeat_tb.v`、`heartbeat_arbiter_tb.v`、`pattern_stream_tb.v`、`check_packed422.py`、`check_csc_rom.py`。

```powershell
python host/test_linux_rx.py
python fpga/tb/check_packed422.py
python fpga/tb/check_csc_rom.py
python fpga/edid/verify_edid.py
```

## 验证边界与证据

`docs/validation/README.md` 是目录索引。当前选定是
`docs/validation/ddr3_mdrp_over5/`；`ddr3_mdrp_release/` 是原始约束基线；
`packed422_board_est/` 只属于早期基线。

通用缓冲仿真和 P&R 通过不等于真实 DDR 校准、DRAM 总线效率、USB 持续
吞吐或端到端延迟通过。`result.json` 的 `passed` 只表示工具流程跑完。
已删除的 `ddr3_bringup/` 和 `ddr3_800_pipelined/` 仅保存在 Git 历史中，
不得作为当前或合格的验证依据。

## 上板验收顺序

1. 确认 PLL lock、`pll_stop` 双边沿与 mDRP `wr`、MD 写事务和
   `init_calib_complete`；校准失败时先查这条链，不要先怀疑视频通路。
2. 用完整 DDR 读写图形/地址游走验证数据完整性和环回卷，再试持续吞吐。
3. 2K120/2K144 长跑，记录 `drop_cnt`、缺行、重同步和 FIFO 水位；
   这是当前吞吐天花板是否足够的直接判据。
4. 记录 USB 持续吞吐、TXE 背压、URB 错误、热插拔和 SOFT_RESET 恢复。
5. 用色条核对 Cb/Cr、Y、奇偶像素和行顺序；覆盖 1080p、1200p、2K、4K
   及分配器工况。
6. 用可视计时器或主机时间戳测端到端延迟；不能用行周期代替。
7. 未完成上述上板项前，只能称候选固件，不能称已验收固件。

## 清理规则

- `.gitignore` 已覆盖 Gowin 构建目录、`.fs/.bit`、`.html/.log` 和
  macOS `.DS_Store`；不要提交生成物。
- Gowin IP 三元组、加密 mDRP、PLL wrapper 和 `.ipc` 是源码资产，不是垃圾。
- 删除验证目录前先更新索引并确认 Git 历史可恢复，不要只删文件不留说明。
- 早期 `rgb2yuv422.v`、`timing_debug.sdc`、不同步的初始化表和历史诊断
  SDC 已被取代，不要从旧工程恢复。
