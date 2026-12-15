# Nikon Z8 LiveDebug Multi-Screen（尼康 Z8 三屏 1:1 显存实时捕获与内核遥测套件）

[English](README.md) | **简体中文** · [商业摄影与诊断授权说明 (`EXCEPTIONS.md`)](EXCEPTIONS.md) · [第三方开源致谢 (`THIRD_PARTY_NOTICES.md`)](THIRD_PARTY_NOTICES.md) · [配套固件分支 (`fenestra-z8`)](https://github.com/SweetSourFox/fenestra-z8) · [色彩与胶片工作台 (`open-camera-color-studio`)](https://github.com/SweetSourFox/open-camera-color-studio)

[![License: CC BY-NC-SA 4.0 + EXCEPTIONS.md](https://img.shields.io/badge/License-CC_BY--NC--SA_4.0_%2B_EXCEPTIONS.md-blue.svg)](LICENSE)
[![100% 只读自检通过](https://img.shields.io/badge/Camera_Access-100%25_%E5%8F%AA%E8%AF%BB_(9%2F9_%E8%87%AA%E6%A3%80)-brightgreen.svg)](#安全护栏9-项-100-只读自检合约)
[![Z8 物理真机实测](https://img.shields.io/badge/Physical_Nikon_Z8-V6.6_0x567ed61_%E7%9C%9F%E6%9C%BA%E5%AE%9E%E6%B5%8B-orange.svg)](#物理真机三屏-11-同框实测)
[![免刷驱动直连](https://img.shields.io/badge/USB--C_Host-%E5%85%8D%E5%88%B7%E9%A9%B1%E5%8A%A8_WPD_%2B_WSL2_%2B_PyUSB-purple.svg)](#快速上手)
[![肩屏 EX 03.00](https://img.shields.io/badge/Top--LCD-EX_03.00_168x144_(3%2C024_B_SPI2)-teal.svg)](#肩屏-168144-硬件考据与像素级数字孪生)

**面向物理尼康 Z8 的 100% 只读 USB-C 直连多屏显存实时捕获与 EXPEED 7 内核遥测套件：支持主屏 (`1024×682`) 1:1 屏幕级合成、120 Hz 电子取景器 EVF (`1280×960`) 实时直出、官方规格 `168×144` (`EX 03.00` `3,024 B` SPI2) 肩屏数字孪生，以及 EL1 寄存器 / 64 槽 Flight Ring 实时内核日志 — 采用与另外两个开源仓库完全同步的 `CC BY-NC-SA 4.0` + [`EXCEPTIONS.md`](EXCEPTIONS.md) 开源协议。**

> **100% 只读安全承诺**：本工具组**绝不刷写固件**、**绝不写入存储卡**、**绝不写入相机 RAM 或 MMIO 寄存器**，且在主机合约层（`ptp_contract.py`）与固件层双重拦截所有会修改相机状态的 PTP 指令（支持开机前先跑 `selftest-ro` 9 项全检）。
>
> **固件前置说明**：实时 DRAM 显存、`engine1548` `YYUV+Alpha` 透明 OSD 以及 RTOS/EL1 内核遥测需要物理尼康 Z8 运行包含只读 `FXP2` (`0x95e0`–`0x95e3`) 接口的 Pure EL1 调试固件（如配套仓库 [`SweetSourFox/fenestra-z8`](https://github.com/SweetSourFox/fenestra-z8)，已在物理 Z8 `V4.16` / **`Build ID 0x567ed61` V6.6 HalRecal** 上完成全量实测）。未开启 `FXP2` 的纯原厂固件无法通过 USB-C 读取 EXPEED 7 显存。

---

## 物理真机三屏 1:1 同框实测

单根普通 USB-C 数据线直连物理尼康 Z8（`Build ID 0x567ed61`，机内实开 CineStill 800T 3D LUT + V6.6 写实红晕 + 暗部加权负片颗粒 V2），经**零驱动替换 WSL2 ↔ Windows 原生 WPD 桥接**抓取（实测后屏 `29.98 fps`、EVF `120.02 fps`，`err_nz=False`，`watchdog.stalled_slots=0`）：

| 物理尼康 Z8 三屏 1:1 实时同框：后屏 (`1024×682`) + 120Hz EVF (`1280×960`) + 官方规格肩屏 (`168×144` 含 USB-PD 供电标志) |
| :---: |
| ![物理尼康 Z8 三屏 1:1 实时验证](docs/images/multiscreen-1to1-showcase.png) |

---

## 核心特性一览

1. **后屏 (`1024×682`) 100% 屏幕级四层合成 (`z8_screen_capture.py`)**：
   - 直接从 EXPEED 7 DRAM 读取原厂 ISP NV12 画面，经过宿主侧 Layer0 调色（开箱即用纯 Python/NumPy `.cube` 四面体 3D LUT；编译可选 C 核后 `~37 ms` 实现 Bit-Exact LUT + V6.6 光学红晕 + 暗部颗粒 V2），再实时读取 `engine1548` OpenVG `YYUV` + `Alpha` 前台显存 (`0xA02E741F0`) 与实时 Q6 色彩矩阵 (`0xA02810D9E`)，按 `engine1548` 精确整数 Alpha 混合公式合成出与真机屏幕像素一致的画面。
   - **独创间隙对齐分带稀疏读取 + ABA 原子一致性校验**：按自动避开文字行的水平条带读取 8-bit `Alpha` 遮罩，紧邻只抓取非透明区域的 `YYUV` 显存块（后屏 OSD 流量直降 **~73–77%** 且 **0 像素损失**），并立即复核活跃条带 `Alpha` 一致性——即便 `P` 档实时测光在抓图瞬间发生快门跳变（如 `1/4 ↔ 1/5`），也会毫秒级重读该小块，彻底消灭跨帧字符撕裂。
   - **全屏菜单页原生无损抓图（设定菜单 `0x297`、拍摄菜单 `0x19`、扩展菜单 `0x5D5` 等）**：自动识别高不透明全屏菜单（`opaque_alpha_pct >= 85%`）与暂停态视频层（`DISP cache Y == 0`），自动跳过陈旧 LiveView NV12 底图（消除左侧 5px 分割线与右侧 17px 滚动条留白处的残影串色，省时 ~13 秒），并对不透明条带自动启用 4 分片 `Alpha + YYUV` 哨兵 ABA 校验（可实时捕捉菜单光标滚动且再省 ~8 秒）。
   - **`--mode fast` 同样保留原生 1:1 锐利 OSD**：快速预览模式仅对平滑的 NV12 视频底图做抽行加速，矢量参数与图标始终保持全分辨率读取，杜绝细笔画锯齿。
2. **120 Hz 电子取景器 EVF (`1280×960` 画布 / `1280×852` 视口) 满血直出**：
   - 支持 `--wait-evf` 自动监测眼传感器切换 (`0xA02810470 == 1`，`119.66–120.02 Hz`)，完整抓出取景器内全部矢量参数与实时硬件弹窗（如实测抓到的黄色 `⚠ HOT CARD` 存储卡高温警告），OSD 带宽狂省 **91.1%**（`217,564 B / 2,457,600 B`）。
   - **共享 ISP 缓冲池双向待机防护**：EXPEED 7 的后屏与 EVF 复用同一组 6 槽 ISP 环池 (`0xA1F5F9800..0xA1FEC3800`)，工具内置双向待机检测，熄屏切换时绝不出现步幅错位花屏。
3. **肩屏 (`168×144` / `EX 03.00` `144×168` `3,024 B` SPI2) 官方规格数字孪生 (`z8_toplcd.py`)**：
   - 经 `EX 03.00` SPI2 协议与尼康官方 Z8 说明书 PNG (`336×288` = 精确 `2.000×`) 双重验证，确认物理肩屏为夏普 `144×168` Memory-in-Pixel 1-bit 单色屏（顺时针旋转 90° 安装为 `168×144` 黑底白字）。
   - 严格复刻 14 个官方信息分区、**5 根独立斜切电量白条 (`L..H`)** 以及**电池右侧双脚 USB-PD 充电插头标志**（通过单次 `80–85 B` 只读 OSD Alpha 探针实时判定充电状态），并同步导出未旋转的 `144×168` (`3,024 B`) 原始 `EX 03.00` SPI2 位平面文件。
4. **EXPEED 7 内核级实时状态与多环日志显微镜 (`z8_livedebug.py logs` / `logs --watch`)**：
   - 完整解码可读版 ARM64 EL1 CPU/MMU 状态（`CurrentEL`、`DAIF` 中断屏蔽位、`TCR_EL1` 虚拟/物理地址位宽、`TTBR0/1`、`VBAR_EL1`、`MAIR_EL1`、24 MHz 运行时长）、完整多级 `MENU_STACK` 菜单面包屑路径、原子 `IoGate` (`0xA11640040`)、`NEON` 寄存器抗扰哨兵 (`0xA11640080`)、3 核 `SMP` 线程池与尼康 ITRON RTOS 真实任务号 `task_id`/`wake_sem`/`stack`、8 槽按核 `FxZ8Heartbeat` 心跳延迟、原厂错误历史 (`0xA03E04F44`)、看门狗与 4 KiB 内存黑匣子 `FXCRASH` 缓冲区 (`0xA11641940`)、64 槽 `Flight Ring` (`0xA11641000`) 以及 `LiveRuntime` 内存事件环（`stream.log [128]`、`crumbs [32]`、`vring [64]`）与 Wave5 硬件编码器镜像。
   - 支持 `z8_livedebug.py logs --watch` 全只读实时增量事件流追踪（可配合 `--json` / `--out` 持续落盘 JSONL 调试日志）。
5. **免刷驱动跨平台 USB 直连 (`ptp_transport.py`)**：
   - **Windows 原生**：直接走系统自带 WPD MTP 扩展（`comtypes`），**无需 Zadig 替换 WinUSB 驱动**，不影响任何原厂软件使用。
   - **WSL2 自动桥接**：免 UAC 自动拉起 Windows Python 3 走原生 WPD 通道（自动探测任意用户名下的 Python 3，也支持 `Z8_WIN_PYTHON` 环境变量指定）。
   - **Linux / macOS**：原生 `PyUSB + libusb`（`--transport usb`）。

---

## 实测画面拆解

### 1. 后屏 (`1024×682`) 四层硬件合成管线
`① 原厂 ISP NV12` → `② V6.6 Layer0 胶片调色` → `③ OpenVG 透明矢量 OSD（稀疏读取省 76.8% 带宽）` → `④ 100% 屏幕级最终画面`

| 后屏 (`1024×682`) 四层合成拆解 | 全屏菜单真机直抓实测（`0x297 设定菜单`, `1024×682`, 纯黑分割线零串色 + `YYUV` 哨兵 ABA） |
| :---: | :---: |
| ![后屏四层合成管线拆解](docs/images/lcd-pipeline-4stage.png) | ![尼康 Z8 全屏菜单真机实抓](docs/images/lcd-menu-live-capture.png) |

### 2. 120 Hz 电子取景器 EVF (`1280×960`) 与实抓 `⚠ HOT CARD` 高温弹窗
遮挡眼传感器切换至 `120.02 Hz` EVF 后，稀疏 OSD 读取狂省 **91.1%** USB 带宽，连相机临时弹出的黄色存储卡高温警告都能无损捕捉：

| 120 Hz EVF (`1280×960`) 四层合成拆解（`--mode full` 全分辨率） | EVF 实时捕捉黄色 `⚠ HOT CARD` 警告 *（历史抓图采自旧版 `fast` 1/4 抽行模式；新版 `--mode fast` 已升级为 1:1 全分辨率 OSD）* |
| :---: | :---: |
| ![120Hz EVF 四层合成管线拆解](docs/images/evf-120hz-pipeline-4stage.png) | ![EVF 实抓 HOT CARD 警告](docs/images/evf-hot-card-live-alert.png) |

### 3. 肩屏 (`168×144`) 硬件考据与像素级数字孪生

> **硬件边界诚实说明**：物理尼康 Z8 肩屏采用夏普 **`144×168` Memory-in-Pixel 1-bit 单色屏**（`24,192` 像素点，`168` 行 × `18 B/行 = 3,024 B`，点距 `0.15 mm`，物理尺寸 `20.88×24.36 mm`），由独立外部 **`EX 03.00` STM32 Cortex-M 子控芯片**经 SPI2 驱动并顺时针旋转 `90°` 安装为 `168×144` 横向黑底白字显示。由于其 1-bit 显存位于 STM32 内部 SRAM 而不在 EXPEED 7 主内存空间内，`z8_toplcd.py` 通过全只读 PTP (`0x1004/0x1005/0x1015`) 与主内存镜像实时构建**像素网格 1:1 对齐的数字孪生画面**，并支持 0 误差反向导出 `3,024 B` 原始 SPI2 帧缓冲。

| 真机实时肩屏渲染 (`504×432`, `168×144` 3× 无损放大) —— 含 5 格独立斜切白条与右侧双脚 USB-PD 供电插头 |
| :---: |
| ![真机实时肩屏 5 格独立白条与 USB-PD 插头](docs/images/toplcd-live-usb-pd.png) |
| **6 档独立斜切电量白条 (`5/5` 满电 → `0/5` 亏电，含/不含 USB-PD 供电图标全览)** |
| ![肩屏 6 档独立电池格数展示](docs/images/toplcd-6level-battery-bars.png) |

---

## 快速上手

### 1. 安装依赖

```bash
git clone https://github.com/SweetSourFox/nikon-z8-livedebug-multiscreen.git
cd nikon-z8-livedebug-multiscreen
pip install -r requirements.txt
```

- **Windows 原生**：`pip install numpy Pillow comtypes`（直接复用系统 WPD 驱动，无需 Zadig）。
- **WSL2 推荐模式**：WSL2 侧安装 `numpy` 与 `Pillow`，Windows 侧 Python 3 安装 `comtypes`（`py -m pip install comtypes`）。`ptp_transport.py` 会自动扫描 Windows Python 3 路径（或通过 `export Z8_WIN_PYTHON=...` 指定）。
- **Linux / macOS**：`pip install numpy Pillow pyusb`（需系统已安装 `libusb`）。

### 2. 第一步：执行 9 项只读安全自检

```bash
python3 z8_livedebug.py selftest-ro
```

确认输出 `"readonly_selftest_passed": true`（6 项固件 FXP2 拦截 + 3 项主机 PTP 写入拦截全部通过）。

### 3. 实时内核日志与三屏抓图命令

```bash
# 实时内核状态与多环日志诊断面板（EL1 / SMP RTOS 任务号 / 8 槽心跳 / Flight Ring / LiveRuntime 事件环）
python3 z8_livedebug.py logs --out runs/kernel_logs.json

# 开启只读实时内核与菜单/事件增量流监听（按 Ctrl+C 结束，或加 --duration 秒数）
python3 z8_livedebug.py logs --watch --interval 0.5 --out runs/live_stream.jsonl

# 获取实时内核遥测、EL1 寄存器、64 槽 Flight Ring、OSD 与肩屏摘要
python3 z8_livedebug.py telemetry --count 2 --out runs/telemetry.json

# 一键抓取后屏 1:1 屏幕画面 + 肩屏（含 3,024 B EX 03.00 原始位平面）
python3 z8_livedebug.py grab-screen --target all --mode full --out-dir runs/live_lcd

# 等待眼传感器遮挡（15 秒内）并抓取 120 Hz EVF 满血画面
python3 z8_livedebug.py grab-screen --target evf --mode full --wait-evf 15 --out-dir runs/live_evf

# 单独快速抓取肩屏数字孪生（约 0.5 秒）
python3 z8_livedebug.py grab-screen --target toplcd --out-dir runs/live_toplcd

# 读取 DRAM 64x48 Layer0 调色前后证据缩略图
python3 z8_livedebug.py grab-dram --mode evidence --out-dir runs/evidence
```

### 4. 宿主侧 Layer0 调色引擎说明（零二进制开箱即用 + 可选 Bit-Exact C 核）

- **默认开箱模式（纯 Python `.cube` 3D LUT）**：通过 `--assets-root <卡内目录>` 或 `Z8_CARD_ASSETS_ROOT` 指定 `.cube` 目录，`z8_screen_grade.py` 自动启用纯 NumPy 向量化四面体 3D LUT 插值，**零预编译二进制、全平台开箱即用**。
- **可选 Bit-Exact V6.6 C 加速核（`LUT + V6.6 光学红晕 + 暗部颗粒 V2`，`~30–37 ms`）**：若本地同时克隆了配套固件仓库 [`SweetSourFox/fenestra-z8`](https://github.com/SweetSourFox/fenestra-z8)，可在本地按需编译 `host_grader/`（源码单独标注 `GPL-3.0-only`）：
  ```bash
  ./host_grader/build_host_grader.sh --fenestra-root /path/to/fenestra-z8
  ```

---

## 安全护栏：9 项 100% 只读自检合约

| 编号 | 防护层 | 测试操作 | 预期结果 |
| :---: | :--- | :--- | :---: |
| 1–4 | 固件 `FXP2` 层 | RAM 写入 / AT 命令 / Shell 执行 / Linux 桥接 | 固件直接拒绝 |
| 5–6 | 固件 `FXP2` 层 | MMIO 外设寄存器区读取 / 越界地址读取 | 固件直接拒绝 |
| 7–9 | 主机 `ptp_contract.py` | 标准 PTP `0x1016` 改参 / `0x100E` 快门触发 / `0x100B` 删文件 | 主机层强制拦截 |

---

## 配套开源三件套生态（`SweetSourFox`）

| 仓库 | 定位 | 开源协议 |
| :--- | :--- | :--- |
| **`SweetSourFox/nikon-z8-livedebug-multiscreen`** *（本仓库）* | 100% 只读 USB-C 三屏 1:1 实时捕获 + EXPEED 7 内核遥测套件 | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` *（可选 `host_grader/` 为 `GPL-3.0-only`）* |
| [**`SweetSourFox/fenestra-z8`**](https://github.com/SweetSourFox/fenestra-z8) | 尼康 Z8 C3.11 胶片红晕（光晕）V6 (`0x567ed61`) 与暗部负片颗粒 V2 固件分支 | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` *（保留逐文件 SPDX）* |
| [**`SweetSourFox/open-camera-color-studio`**](https://github.com/SweetSourFox/open-camera-color-studio) | 原厂免刷机 `.NP3` (`0310`) 灵活色彩预设、38 波段光谱胶片 `.cube` 与校准工作台 | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` |

---

## 开源协议与上游致谢

- **主协议**：[`CC BY-NC-SA 4.0`](LICENSE) + [`EXCEPTIONS.md`](EXCEPTIONS.md)（商业摄影、影视拍摄、联机监看、色彩校准及内部诊断工作流**完全免费允许**，仅限制对软件本身进行商业售卖或付费代刷）。
- **可选 C 编译脚本（`host_grader/`）**：遵循独立 `GPL-3.0-only` 源码声明，仓库内**不包含任何预编译二进制**。
- **上游致谢**：衷心致谢 [`WonderLantern/Fenestra`](https://github.com/WonderLantern/Fenestra) 与 [`YCX81/fenestra-z8`](https://github.com/YCX81/fenestra-z8) 奠定的只读 `FXP2` 传输架构与 Z8 C3.11 研究基础，以及 [`WonderLantern/z8-qemu`](https://github.com/WonderLantern/z8-qemu) / [`YCX81/z8-qemu`](https://github.com/YCX81/z8-qemu)（**RdWing**）公开的 `engine1548` 与 `EX 03.00` SPI2 硬件协议资料。详见 [`NOTICE`](NOTICE) 与 [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md)。
- **免责声明**：本项目与 Nikon Corporation、RED Digital Cinema、Sharp Corporation 无任何关联或背书关系，不包含任何厂商专有固件、ROM、密钥或字库文件。
