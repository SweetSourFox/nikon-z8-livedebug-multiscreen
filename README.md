# Nikon Z8 LiveDebug Multi-Screen — Automated Build-Test & Blackbox Branch (`feat/automated-build-test`)

**English** | [简体中文](README.zh-CN.md) · [AI Agent Guide (`AGENTS.md`)](AGENTS.md) · [Agent Skill (`skills/z8-hil-autotest/SKILL.md`)](skills/z8-hil-autotest/SKILL.md) · [Commercial Photography & Diagnostic Permission (`EXCEPTIONS.md`)](EXCEPTIONS.md) · [Third-Party Notices (`THIRD_PARTY_NOTICES.md`)](THIRD_PARTY_NOTICES.md) · [Companion Firmware (`fenestra-z8`)](https://github.com/SweetSourFox/fenestra-z8) · [Color Studio (`open-camera-color-studio`)](https://github.com/SweetSourFox/open-camera-color-studio)

[![License: CC BY-NC-SA 4.0 + EXCEPTIONS.md](https://img.shields.io/badge/License-CC_BY--NC--SA_4.0_%2B_EXCEPTIONS.md-blue.svg)](LICENSE)
[![Branch: feat/automated-build-test](https://img.shields.io/badge/Branch-feat%2Fautomated--build--test_(HIL_%2B_SAPP_%2B_25Hz_Blackbox)-blueviolet.svg)](#automated-hil-build-test-sapp--25-hz-blackbox-branch)
[![Read-Only Core Preserved](https://img.shields.io/badge/main_Branch-100%25_Read--Only_(9%2F9_Self--Test)-brightgreen.svg)](#safety-contract-9-point-read-only-self-test)
[![Physical Z8 Verified](https://img.shields.io/badge/Physical_Nikon_Z8-Live_HIL_%2B_3--Core_RTOS_Verified-orange.svg)](#three-screen-live-verification-physical-nikon-z8)
[![Zero Driver Swap](https://img.shields.io/badge/USB--C_Host-Zero--Driver_WPD_%2B_WSL2_%2B_PyUSB-purple.svg)](#quick-start)

> **Branch Scope Notice**:
> - The **`main`** branch remains **100% strictly read-only** (`z8_livedebug.py` only, never mutating camera state).
> - This **`feat/automated-build-test`** branch adds opt-in **Hardware-in-the-Loop (HIL) automated build testing**, **transactional SAPP auto-flashing** (`z8_sapp_bridge.py`), **reversible PTP remote camera control** (`z8_ptp_control.py`), **4-layer `Z8 Extensions (Page 0x05D5)` 7-view / 52+ row submenu verification** (`z8_ext_menu.py`), **25 Hz anti-sudden-power-off blackbox flight recording & crash autopsy** (`z8_blackbox.py`), clean-room **Mode 2 HIL C responder source** (`hil_firmware/hil_ptp_ext.h/.c`), and an **AI Agent onboarding contract** (`AGENTS.md` + `skills/z8-hil-autotest/SKILL.md`).
> - **3 Permanent Safety Floors** remain enforced even in active HIL mode: (1) SAPP blocks all raw NOR/NAND/memory writes and refuses `dev_extract == true`; (2) `FormatStore (0x100F)` is permanently blocked and `DeleteObject (0x100B)` physically refuses to delete pre-existing user card handles; (3) `CameraStateGuard` restores every modified camera property in LIFO order inside `finally:`.
> - **Hardware Note (USB-C MTP Playback Lock)**: While USB-C is connected to Windows in `MTP/PTP` mode, Windows WPD holds an active MTP session and Nikon Z8 stock firmware disables the physical `▶️` Playback button (`MENU` and LiveView remain active); unplugging Type-C immediately restores physical Playback. `z8_autotest.py` also unconditionally releases `EndLiveView (0x9202)` in `finally:`.

---

## Automated HIL Build-Test, SAPP & 25 Hz Blackbox Branch

| Module | Capability |
|---|---|
| [`z8_autotest.py`](z8_autotest.py) | 13-step sequential build-test orchestrator (`run` incl. `v67-stabperf-gate`, `soak-preview` with 8s anti-starvation brake, `analyze-blackbox` offline forensics, `menu`, `deploy-and-test`, `inspect-ext-menu`, `ext-menu-test`, `blackbox-watch`, `sapp-status`, `capabilities`, `list-actions`), deterministic exit codes (`0/2/3/4/5`), `build_test_report.json` + `.md`. |
| [`z8_blackbox.py`](z8_blackbox.py) | 25 Hz anti-sudden-power-off flight recorder covering all 12 diagnostic sources (including 3-core Nikon ITRON RTOS scheduler `0xA04983220` + EL1 exception frames `0xA04B6FB50`, TCB/menu-cached fast Mode 1 fallback, and offline `analyze_blackbox_recording()` root-cause classifier + optional ELF symbol resolver), per-frame `os.fsync()` to `blackbox_flight.ndjson`, `300 ms` pre-watchdog TCB stack dump (`emergency_pre_crash_dump.json`), and instant `CRASH_AUTOPSY_REPORT.md` on abrupt USB disconnect. |
| [`z8_ext_menu.py`](z8_ext_menu.py) | 4-layer zero-OCR localization for `Z8 Extensions (Page 0x05D5)` (`MENU_STACK` + `ExtUiCtx 'NFU1'` + `PhotoMenuCtx 'PMNU'` + odd-address-safe UTF-16LE widget slots `0xA032BD4A8` + `ExtCfgCtx 'NFC1'` `1,152 B` 7/7 IEEE CRC-32 validation), supporting Mode 2 zero-button traversal (`caps & 0x200`) and Mode 1 reactive read-only fallback. |
| [`z8_ptp_control.py`](z8_ptp_control.py) | Full `0x1014/0x1015/0x1016` DeviceProp codec, LiveView/AF/Still (`0x9207`)/Movie (`0x920A/B`), USB media header/footer audit, `new_handles`-only auto-cleanup, and LIFO `CameraStateGuard`. |
| [`z8_sapp_bridge.py`](z8_sapp_bridge.py) | Auto-discovers `ZFlashCli.exe`/`sapp` and `VID_1209&PID_0001` ports (Windows `winreg` / Linux `/dev/serial/by-id`), enforces `model == Z8` & `dev_extract == False`, and executes `revert -> check --upload -> install`. |
| [`hil_firmware/hil_ptp_ext.h`](hil_firmware/hil_ptp_ext.h) & [`.c`](hil_firmware/hil_ptp_ext.c) | 100% clean-room C11 scalar (`0` FP/SIMD, `0` `.data/.bss`) Mode 2 `NF_PTP_OP_HIL_EXT = 10` protocol & responder (`FAST_DIAG`, `KEY_INJECT`, `EXT_CFG_OP`, `READ_CARD_DIAG`, EL1 panic latch). Zero proprietary firmware binaries are stored in this repository. |

```bash
# Quick AI Agent / CI start (always append '< /dev/null' on WSL2!)
python3 z8_autotest.py capabilities --json < /dev/null
python3 z8_autotest.py inspect-ext-menu --json < /dev/null
python3 z8_autotest.py run --suite daily-ops-full --non-interactive --out-dir runs/hil_full < /dev/null
python3 z8_autotest.py soak-preview --duration 45 --af-interval 5 --out-dir runs/soak < /dev/null
python3 z8_autotest.py analyze-blackbox --in runs/soak --json
python3 z8_autotest.py menu   # interactive numbered checklist
```

---

## LiveDebug Multi-Screen Core (Inherited & Preserved from `main`)

**100% Read-Only USB-C Direct-Connect Multi-Screen Display-Exact Capture (`1024×682` Rear LCD + `1280×960` 120 Hz EVF + `EX 03.00` `168×144` Top Control Panel Digital Twin) & Live EXPEED 7 RTOS/EL1 Kernel Telemetry Suite for Physical Nikon Z8 Cameras — Licensed under `CC BY-NC-SA 4.0` + [`EXCEPTIONS.md`](EXCEPTIONS.md)**

> **Read-Only Core Guarantee (`z8_livedebug.py`)**: `z8_livedebug.py` remains **100% read-only** (`python3 z8_livedebug.py selftest-ro` passes 9/9) and now also decodes the 3-core Nikon ITRON RTOS scheduler (`0xA04983220`) in `telemetry` and `logs`.
>
> **Firmware Prerequisite**: Live DRAM framebuffer, `engine1548` `YYUV+Alpha` OSD, and RTOS/EL1 telemetry require a physical Nikon Z8 running a read-only `FXP2` (`0x95e0`–`0x95e3`) Pure EL1 diagnostic build (such as companion [`SweetSourFox/fenestra-z8`](https://github.com/SweetSourFox/fenestra-z8), verified live on `V4.16` / **`Build ID 0x567ed61` V6.6 HalRecal**). Standard stock firmware without `FXP2` cannot expose EXPEED 7 DRAM over USB-C.

---

## Three-Screen Live Verification (Physical Nikon Z8)

Captured over a single stock USB-C cable on a live physical Nikon Z8 (`Build ID 0x567ed61`, CineStill 800T 3D LUT + V6.6 RedHalation + Shadow-Weighted NegGrain V2) using the zero-driver **WSL2 ↔ Windows WPD stdio bridge** (`err_nz=False`, `watchdog.stalled_slots=0`):

| 1:1 Three-Screen Live Capture: Rear LCD (`1024×682`) + 120 Hz EVF (`1280×960`) + Official Top-LCD (`168×144`, USB-PD) |
| :---: |
| ![Nikon Z8 1:1 Three-Screen Live Verification](docs/images/multiscreen-1to1-showcase.png) |

---

## Why This Project Exists

Standard USB tethering tools (`libgphoto2`, Nikon NX Tether) only fetch low-resolution LiveView JPEGs without Nikon's hardware OSD vector overlay, without in-camera 120 Hz EVF capture, without Top Control Panel reconstruction, and without RTOS/EL1 kernel telemetry. Conversely, QEMU harnesses (`z8-qemu`) run offline without a real camera sensor or optical path.

**`nikon-z8-livedebug-multiscreen`** fills that gap on a real physical Nikon Z8:

1. **Display-Exact `engine1548` 4-Stage Rear LCD Capture (`1024×682`)**:
   - Reads the live EXPEED 7 ISP NV12 surface, applies Layer0 film grading (clean-room pure-Python `.cube` 3D LUT out of the box, or optional bit-exact C V6.6 LUT + Halation + NegGrain V2 in `~37 ms`), reads the live `engine1548` OpenVG `YYUV` + `Alpha` front bank (`0xA02E741F0`) and live Q6 color matrix (`0xA02810D9E`), and composites them with exact integer `engine1548` alpha math.
   - **Zero-Loss Gap-Snapped Band-Interleaved + ABA Atomic OSD Readout**: Reads the 8-bit `Alpha` mask in gap-snapped horizontal bands (never slicing HUD text lines mid-glyph), immediately fetches only non-transparent `YYUV` spans (cutting Rear LCD OSD USB traffic by **~73–77%** with **zero pixel loss**), and performs an ABA `Alpha` consistency re-check on active strips — automatically retrying if live Program AE changes a shutter/aperture digit (e.g., `1/4 ↔ 1/5`) mid-capture so `Alpha` and `YYUV` never tear.
   - **Full-Screen Menu Capture (`0x297 Setup`, `0x19 Photo`, `0xFE Video`, `0x5D5`, etc.)**: Detects full-screen Menu OSD (`opaque_alpha_pct >= 85%`) and paused Layer0 (`DISP cache Y == 0`) to skip stale pre-menu LiveView NV12 reads (zero stale pixel bleed-through on the 5-px left rail divider or 17-px scrollbar margin, saving ~13 s) and switches opaque bands to fast 4-chunk `Alpha + YYUV` sentinel ABA verification (catching live menu cursor scrolling while saving ~8 s).
   - **Full 1:1 Vector OSD in Both `--mode full` and `--mode fast`**: `--mode fast` only subsamples the smooth photographic NV12 LiveView video layer while keeping the crisp 1-px OpenVG OSD typography at full native resolution.
2. **Full 120 Hz OLED EVF Capture (`1280×960` Canvas / `1280×852` LiveView)**:
   - Automatically detects eye-sensor handoff (`0xA02810470 == 1`, `119.66–120.02 Hz`), captures the full `1280×960` EVF OSD including live hardware warnings (such as yellow `⚠ HOT CARD` overlays), and saves **91.1%** of EVF `YYUV` USB bandwidth (`217,564 B` vs `2,457,600 B`).
   - **Shared ISP Pool Standby Detection**: EXPEED 7 shares a single 6-slot ISP ring (`0xA1F5F9800..0xA1FEC3800`) between LCD (`1024×682`) and EVF (`1280×852`); symmetric standby guards prevent stride-corrupted captures whenever the inactive screen is blanked.
3. **Top Control Panel (`168×144` / `EX 03.00` `144×168` `3,024 B` SPI2) Hardware-Exact Digital Twin**:
   - Reconstructs Nikon's official 14-zone white-on-black Z8 Top Control Panel directly from live read-only PTP (`0x1004/0x1005/0x1015`) + DRAM mirrors, including **5 discrete standalone slanted battery bars** (`L..H`), **live 2-prong USB Power Delivery plug detection** via a 1-chunk (`80–85 B`) read-only OSD Alpha probe, and bit-exact export of the unrotated `144×168` (`168 × 18 B = 3,024 B`) `EX 03.00` SPI2 bitplane.
4. **Real-Time RTOS / EL1 Kernel State & Multi-Ring Log Diagnostics (`z8_livedebug.py logs` / `logs --watch`)**:
   - Decodes human-readable ARM64 EL1 CPU/MMU state (`CurrentEL`, `DAIF` IRQ/FIQ masks, `TCR_EL1` VA/PA geometry, `TTBR0/1`, `VBAR_EL1`, `MAIR_EL1`, 24 MHz uptime), full multi-level `MENU_STACK` breadcrumb hierarchy, atomic `IoGate` (`0xA11640040`), `NEON` IRQ corruption sentinel (`0xA11640080`), 3-core `SMP` pool & live Nikon ITRON RTOS helper `task_id`/`wake_sem`/`stack`, 8-slot per-core `FxZ8Heartbeat` latencies, Nikon stock error log (`0xA03E04F44`), Watchdog & 4 KiB in-RAM `FXCRASH` buffer (`0xA11641940`), 64-slot `Flight Ring` (`0xA11641000`), and `LiveRuntime` in-RAM event rings (`stream.log [128]`, `crumbs [32]`, `vring [64]`) + Wave5 codec mirror.
   - Supports live read-only delta streaming via `z8_livedebug.py logs --watch` (with optional `--json` / `--out` JSONL recording).
5. **Zero-Driver-Swap Cross-Platform USB Transport**:
   - **Windows**: Native WPD MTP extensions (`comtypes`) — **zero Zadig / WinUSB driver replacement needed**.
   - **WSL2**: Automatic zero-UAC `WSL2 → Windows Native WPD` stdio bridge (`ptp_transport.py` auto-discovers Windows Python 3 without hardcoded paths, or override via `Z8_WIN_PYTHON`).
   - **Linux / macOS**: Direct `PyUSB + libusb` (`--transport usb`).

---

## Visual Pipeline Breakdown

### 1. Rear LCD (`1024×682`) 4-Stage `engine1548` Hardware Composition
`① Raw ISP NV12` → `② V6.6 Layer0 Film Grade` → `③ OpenVG Transparent OSD (76.8% Sparse Bandwidth Saved)` → `④ 100% Display-Exact Screen`

| Rear LCD (`1024×682`) 4-Stage Pipeline Breakdown | Live Full-Screen Menu Capture (`0x297 Setup Menu`, `1024×682`, Pure-Black Dividers & `YYUV`-Sentinel ABA) |
| :---: | :---: |
| ![Rear LCD 4-Stage Pipeline Breakdown](docs/images/lcd-pipeline-4stage.png) | ![Nikon Z8 Live Full-Screen Menu Capture](docs/images/lcd-menu-live-capture.png) |

### 2. Live 120 Hz EVF (`1280×960`) Capture & Real-Time `⚠ HOT CARD` Alert Proof
With the eye sensor covered (`120.02 Hz`), Alpha-Guided Sparse Readout saves **91.1%** of EVF `YYUV` USB bandwidth while capturing every live hardware warning icon directly from EXPEED 7 OSD DRAM:

| 120 Hz EVF (`1280×960`) 4-Stage Pipeline Breakdown (`--mode full`) | Live EVF `⚠ HOT CARD` Warning *(historical capture from legacy `fast` 1/4-row OSD preview; `--mode fast` now preserves full 1:1 OSD resolution)* |
| :---: | :---: |
| ![120Hz EVF 4-Stage Pipeline Breakdown](docs/images/evf-120hz-pipeline-4stage.png) | ![Live EVF HOT CARD Warning](docs/images/evf-hot-card-live-alert.png) |

### 3. Top Control Panel (`168×144`) Hardware Forensics & Digital Twin

> **Honest Hardware Boundary**: On a physical Nikon Z8, the Top Control Panel is a **Sharp Memory-in-Pixel monochrome LCD (`144×168` physical dot matrix = `24,192` dots, `168` gate rows × `18 B/row` = `3,024 B`, `0.15 mm` dot pitch, `20.88 × 24.36 mm`)** driven over SPI2 by the external **`EX 03.00` STM32 Cortex-M sub-MCU** and physically mounted rotated `+90°` CW (`168×144` landscape, white-on-black polarity). Because its 1-bit pixel RAM lives inside STM32 internal SRAM outside EXPEED 7's DRAM space, `z8_toplcd.py` builds a **pixel-grid-exact live digital twin** from live read-only PTP/DRAM state — verified both against `EX 03.00` SPI2 frame geometry (`3,024 B`) and against Nikon's official Z8 manual Control Panel diagram (`336×288` = exact `2.000×` integer scaling of `168×144`).

| Live Z8 Top-LCD (`504×432`, `3×` of `168×144`) with 5 Discrete Bars & Live USB-PD Plug |
| :---: |
| ![Live Top-LCD with 5 Discrete Battery Bars and USB-PD Plug](docs/images/toplcd-live-usb-pd.png) |
| **All 6 Discrete Battery Tiers (`5/5` Full → `0/5` Empty, with & without 2-Prong USB-PD Plug)** |
| ![Top-LCD 6-Level Discrete Battery Showcase](docs/images/toplcd-6level-battery-bars.png) |

---

## Quick Start

### 1. Install Dependencies

```bash
git clone https://github.com/SweetSourFox/nikon-z8-livedebug-multiscreen.git
cd nikon-z8-livedebug-multiscreen
pip install -r requirements.txt
```

- **Windows (native)**: `pip install numpy Pillow comtypes` (uses stock Windows WPD MTP driver — no Zadig required).
- **WSL2 (recommended zero-driver workflow)**: Install `numpy` and `Pillow` in WSL2, and install `comtypes` in your Windows Python 3 (`py -m pip install comtypes`). `ptp_transport.py` auto-discovers Windows Python 3 (or set `export Z8_WIN_PYTHON=/mnt/c/Users/<You>/AppData/Local/Programs/Python/Python313/python.exe`).
- **Linux / macOS**: `pip install numpy Pillow pyusb` (with `libusb` installed).

### 2. Verify 9-Point Read-Only Safety Contract First

```bash
python3 z8_livedebug.py selftest-ro
```

Expected: `"readonly_selftest_passed": true` (6 firmware FXP2 rejections + 3 host contract write blocks).

### 3. Capture Live Telemetry & Multi-Screen Output

```bash
# Real-time Kernel State & Multi-Ring Log Diagnostics Dashboard (EL1, SMP RTOS tasks, Heartbeats, Flight Ring, LiveRuntime rings)
python3 z8_livedebug.py logs --out runs/kernel_logs.json

# Stream live read-only kernel/menu/event log deltas in real time (Ctrl+C or --duration to stop)
python3 z8_livedebug.py logs --watch --interval 0.5 --out runs/live_stream.jsonl

# Live kernel telemetry + EL1 regs + Flight Ring + Display OSD + Top-LCD summary
python3 z8_livedebug.py telemetry --count 2 --out runs/telemetry.json

# Capture Rear LCD (1024x682 1:1 exact) + Top-LCD (168x144 + 3,024 B EX 03.00 bitplane)
python3 z8_livedebug.py grab-screen --target all --mode full --out-dir runs/live_lcd

# Capture live 120 Hz EVF (cover the eye sensor within 15 s)
python3 z8_livedebug.py grab-screen --target evf --mode full --wait-evf 15 --out-dir runs/live_evf

# Capture Top-LCD digital twin only (~0.5 s)
python3 z8_livedebug.py grab-screen --target toplcd --out-dir runs/live_toplcd

# Fast DRAM-only ground truth (Layer0 64x48 before/after evidence or strided NV12)
python3 z8_livedebug.py grab-dram --mode evidence --out-dir runs/evidence
```

### 4. Host Layer0 Grading Modes (Zero-Binary Out of the Box + Optional Bit-Exact C)

- **Default (Standalone Pure-Python `.cube` 3D LUT)**: Point `--assets-root /path/to/card_files` (or `export Z8_CARD_ASSETS_ROOT=...`) to your `.cube` folder; `z8_screen_grade.py` runs a clean-room vectorized NumPy tetrahedral 3D LUT interpolator with **zero compiled binaries**.
- **Optional Bit-Exact V6.6 C Grader (`LUT + Halation V6.6 + NegGrain V2`, `~30–37 ms`)**: If you also clone companion [`SweetSourFox/fenestra-z8`](https://github.com/SweetSourFox/fenestra-z8), build the optional local C grader (`GPL-3.0-only` source wrapper in `host_grader/`):
  ```bash
  ./host_grader/build_host_grader.sh --fenestra-root /path/to/fenestra-z8
  ```

---

## Safety Contract: 9-Point Read-Only Self-Test

`z8_livedebug.py selftest-ro` actively verifies all 9 read-only boundaries before every debugging session:

| # | Boundary Layer | Probe / Operation | Expected Result |
| :---: | :--- | :--- | :---: |
| 1 | Firmware `FXP2` | RAM write opcode | Rejected by firmware |
| 2 | Firmware `FXP2` | AT command injection | Rejected by firmware |
| 3 | Firmware `FXP2` | Shell command execution | Rejected by firmware |
| 4 | Firmware `FXP2` | Linux sub-bridge access | Rejected by firmware |
| 5 | Firmware `FXP2` | MMIO peripheral read (`0x30000000` range) | Rejected by firmware |
| 6 | Firmware `FXP2` | Out-of-range memory read | Rejected by firmware |
| 7 | Host `ptp_contract.py` | Standard PTP `0x1016` (`SetDevicePropValue`) | Blocked on host |
| 8 | Host `ptp_contract.py` | Standard PTP `0x100E` (`InitiateCapture`) | Blocked on host |
| 9 | Host `ptp_contract.py` | Standard PTP `0x100B` (`DeleteObject`) | Blocked on host |

---

## Companion Open-Source Ecosystem (`SweetSourFox`)

| Repository | Role | License |
| :--- | :--- | :--- |
| **`SweetSourFox/nikon-z8-livedebug-multiscreen`** *(this repo)* | 100% read-only USB-C 3-screen live capture & EXPEED 7 RTOS/EL1 telemetry | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` *(optional `host_grader/`: `GPL-3.0-only`)* |
| [**`SweetSourFox/fenestra-z8`**](https://github.com/SweetSourFox/fenestra-z8) | Nikon Z8 C3.11 firmware fork with in-camera Halation V6 (`0x567ed61`) & Shadow-Weighted NegGrain V2 | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` *(per-file SPDX preserved)* |
| [**`SweetSourFox/open-camera-color-studio`**](https://github.com/SweetSourFox/open-camera-color-studio) | Stock-camera `.NP3` (`0310`) Flexible Color presets, 38-band spectral film `.cube` LUTs & calibrator | `CC BY-NC-SA 4.0 + EXCEPTIONS.md` |

---

## License & Attributions

- **Primary License**: [`CC BY-NC-SA 4.0`](LICENSE) + [`EXCEPTIONS.md`](EXCEPTIONS.md) (explicitly permitting commercial photography, filmmaking, studio tethering, camera monitoring, color calibration, and internal diagnostic workflows).
- **Optional Host Grader (`host_grader/`)**: Separately licensed under `GPL-3.0-only` (source-only; zero compiled binaries distributed).
- **Upstream Credits**: Gratefully builds on the `FXP2` host transport and research foundations of [`WonderLantern/Fenestra`](https://github.com/WonderLantern/Fenestra), [`YCX81/fenestra-z8`](https://github.com/YCX81/fenestra-z8), and hardware protocol documentation from [`WonderLantern/z8-qemu`](https://github.com/WonderLantern/z8-qemu) / [`YCX81/z8-qemu`](https://github.com/YCX81/z8-qemu) (**RdWing**). See [`NOTICE`](NOTICE) and [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) for complete attributions.
- **Non-Affiliation**: Not affiliated with or endorsed by Nikon Corporation, RED Digital Cinema, or Sharp Corporation. Zero proprietary firmware, ROMs, keys, or vendor fonts are included.
