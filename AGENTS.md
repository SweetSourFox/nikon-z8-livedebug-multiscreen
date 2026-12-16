# AGENTS.md — AI Agent Contract for Nikon Z8 Automated Build-Test & LiveDebug Suite

This repository branch (`feat/automated-build-test`) turns a standard USB-C connection to a physical Nikon Z8 into a deterministic, reversible **Hardware-in-the-Loop (HIL) automated build-test, SAPP deployment, and 25 Hz anti-power-off blackbox diagnostics** platform.

> **Branch separation**:
> - `main` is strictly **100% read-only** (`z8_livedebug.py` only).
> - `feat/automated-build-test` adds active PTP control, SAPP transactional flashing, Mode 2 HIL firmware extension (`hil_firmware/hil_ptp_ext.h/.c`), 4-layer `Z8 Extensions (Page 0x05D5)` localization, and the 25 Hz anti-sudden-power-off blackbox flight recorder.

---

## 1. Quick-Start Decision Tree for AI Agents

Always start by probing capabilities in machine-readable JSON mode (append `< /dev/null` on WSL2!):

```bash
python3 z8_autotest.py capabilities --json < /dev/null
```

Check the returned JSON fields:
1. `camera_connected == true` and `hil_ext_supported == true` (`capabilities & 0x200`):
   - **Mode 2 (`mode2_hil_auto`)** is active! You have `12 ms` single-RPC `25 Hz` blackbox telemetry + **100% zero-button virtual key/dial injection** + GUI-thread `ExtCfg` snapshot/restore + USB card crash log pull.
   - Run full automated suite:
     ```bash
     python3 z8_autotest.py run --suite daily-ops-full --non-interactive --out-dir ./test_run --json < /dev/null
     ```
2. `camera_connected == true` and `hil_ext_supported == false`:
   - **Mode 1 (`mode1_readonly_fallback`)** is active (unmodified release firmware).
   - You STILL have full PTP remote control (`P/A/S/M`, `ISO`, `WB`, `AF`, `0x9207` still capture + pull + auto-delete, `0x920A/B` movie), 4-layer `Z8 Extensions` read-only CRC-32 & widget localization (`inspect-ext-menu`), and multi-chunk blackbox recording (`~80 ms`).
   - Run:
     ```bash
     python3 z8_autotest.py run --suite quick-build-gate --non-interactive --out-dir ./test_run --json < /dev/null
     ```
3. `camera_connected == false` and `sapp_ports_active` is non-empty (`VID_1209&PID_0001`):
   - Camera is in **SAPP service bootloader mode**. Check status with `python3 z8_autotest.py sapp-status --json < /dev/null` or flash & test with `deploy-and-test --zplugin <path>`.
4. Neither connected:
   - Ask the user to wake the Z8 (half-press shutter) or power on with the 3-button SAPP chord (`ISO + AF-ON + Shutter Full-Press`) if flashing.

---

## 2. Critical Execution Rules (Read Before Running Any Command)

1. **WSL2 ConPTY Stdin Rule (MANDATORY)**:
   Whenever invoking any script that bridges to Windows WPD (`ptp_wpd.py`), Windows Python (`winreg`), or `ZFlashCli.exe` from WSL2, **ALWAYS redirect stdin from `/dev/null`**:
   ```bash
   python3 z8_autotest.py <subcommand> ... < /dev/null
   ```
   Omitting `< /dev/null` can hang on WSL2 ConPTY pipe EOF.
2. **Never Use Blind `sleep` During Hardware Operations**:
   All waits inside `z8_ptp_control.py` and `z8_ext_menu.py` poll `BlackboxRecorder.poll_while(..., interval_ms=40)` so every frame is `flush() + os.fsync()`-ed to `blackbox_flight.ndjson` and `last_gasp_state.json`.
3. **Never Bypass the 3 Permanent Safety Floors**:
   - **No raw NOR/NAND flash mutators**: `z8_sapp_bridge.py` strictly enforces `ALLOWED_SAPP_COMMANDS` (`hello`, `ver`, `status`, `info`, `list`, `history`, `revert`, `check`, `install`, `card-list`) and refuses `dev_extract == true` or non-Z8 targets.
   - **No `FormatStore (0x100F)` & No Deleting User Photos**: `ptp_contract.py` permanently blocks `0x100F`. `NikonController.delete_created_object()` (`0x100B`) physically rejects any handle in `_initial_handles` or not in `_created_handles`.
   - **Always Restore Camera State**: Keep mutating steps inside `CameraStateGuard` (and `HilController.restore_ext_cfg_snapshot()` for Mode 2 `ExtCfgCtx` mutations) so `finally:` restores every property in LIFO order.
4. **Keep Read-Only Self-Test Passing**:
   `python3 z8_livedebug.py selftest-ro < /dev/null` MUST remain 9/9 PASS at all times.
5. **Nikon Z8 Stock USB-C MTP Playback Lock & LiveView Release**:
   - On Nikon Z8 stock firmware (`C 3.11`), while USB-C is connected to Windows in `MTP/PTP` mode, Windows WPD (`WUDFHost.exe`) holds an active MTP host session during which Nikon's native UI disables the physical `▶️` Playback button (while `MENU` and LiveView Shooting remain usable); unplugging Type-C immediately restores physical `▶️` Playback.
   - `z8_autotest.py` always closes `EndLiveView (0x9202)` in `finally:` and before still/burst captures (`0x9207`) so `LiveViewStatus (0xD1A2)` is never left stuck at `1` (`0x200F AccessDenied`).
   - Mode 2 `HOOK_KEY_DECODE (0x41020884)` is STM32 SPI event-driven; on an untouched bench (`spi_idle=True`), `12_ext_menu_walk` automatically runs `auto-hil-rpc` to verify all 7 `ExtCfg` views, hardware gates, XM6 4/4 self-test, and `RESET_ALL` guard hands-free.

---

## 3. Deterministic Exit Codes & Machine-Readable Artifacts

Every `z8_autotest.py` command returns a deterministic exit code:

| Exit Code | Meaning | Required Agent Action |
|---:|---|---|
| `0` | **PASS** — all assertions & postflight checks clean | Inspect `build_test_report.json` / `.md` and report summary |
| `2` | **NOT_CONNECTED** — USB Z8 / SAPP port absent or camera asleep | Ask user to connect USB-C / wake meter / enter SAPP chord |
| `3` | **SAFETY_GATE_FAIL** — `dev_extract=True`, preflight `err_nz=True`, or Mode 2 required | Stop immediately; inspect `diagnosis` / `agent_remediation` |
| `4` | **ASSERT_FAIL** — functional test or CRC-32 assertion failed | Read failing step's `details` and `agent_remediation` in `build_test_report.json` |
| `5` | **CRASH_AUTOPSY** — sudden camera disconnect / power-off mid-test | **Read `CRASH_AUTOPSY_REPORT.md`, `crash_autopsy.json`, `emergency_pre_crash_dump.json`, and tail of `blackbox_flight.ndjson` immediately** |

Key artifacts produced in `--out-dir`:
- `build_test_report.json` / `build_test_report.md`: per-step verdict, timing, telemetry, and `agent_remediation`.
- `blackbox_flight.ndjson`: per-frame `os.fsync()` stream of all 12 diagnostic sources (3-core Nikon ITRON RTOS CPU0..2 TCB/`entry_pc`/`irq_depth`, EL1 exception frame/panic latch, 8 heartbeats, Watchdog, IoGate, NEON Sentinel, XM6, Layer0/FilmSim/LUT/LivePhoto/S&Q, Stock Error History, cursor-tracked `FlightRing` & `stream.log` deltas).
- `last_gasp_state.json`: atomically replaced snapshot of the final blackbox frame before exit/disconnect.
- `emergency_pre_crash_dump.json`: triggered automatically on `>= 300 ms` heartbeat stall, CPU pin, spinlock jam, XM6 fault, or EL1 exception (captures stalled TCB kernel stacks `512 B` + `4 KiB FXCRASH` + full `FlightRing`).
- `CRASH_AUTOPSY_REPORT.md` / `crash_autopsy.json`: auto-synthesized immediately on abrupt USB drop.

---

## 4. Command Reference

```bash
# Discover all 13 sequential actions & preset suites
python3 z8_autotest.py list-actions --json

# Probe camera Build ID, Mode 1 vs Mode 2 HIL capability, and SAPP CLI/ports
python3 z8_autotest.py capabilities --json < /dev/null

# 4-layer read-only localization & ExtCfgCtx (1,152 B) 7/7 IEEE CRC-32 check of Z8 Extensions (0x05D5)
python3 z8_autotest.py inspect-ext-menu --json < /dev/null

# Traverse Z8 Extensions 7 views / 52+ rows (auto selects Mode 2 zero-button HIL or Mode 1 reactive)
python3 z8_autotest.py ext-menu-test --mode auto --non-interactive --out-dir ./ext_out --json < /dev/null

# Run full 13-step daily-ops build test or V6.7 StabPerf regression gate (auto-cleans test shots & restores state)
python3 z8_autotest.py run --suite daily-ops-full --non-interactive --out-dir ./run_out < /dev/null
python3 z8_autotest.py run --suite v67-stabperf-gate --non-interactive --out-dir ./v67_gate_out < /dev/null

# Continuous LiveView + HDF/Halation WYSIWYG soak with periodic AF and automatic 8s CPU-starvation emergency brake
python3 z8_autotest.py soak-preview --duration 45 --af-interval 5 --out-dir ./soak_out < /dev/null

# Standalone 25 Hz fsync blackbox watcher with 300 ms pre-watchdog stack dump & post-reboot forensics
python3 z8_autotest.py blackbox-watch --duration 30 --interval-ms 40 --post-reboot-wait 20 --out-dir ./bb_out < /dev/null

# Offline forensic analyzer for blackbox_flight.ndjson (3-core CPU occupancy, Layer0 percentiles, root-cause + optional ELF symbols)
python3 z8_autotest.py analyze-blackbox --in ./bb_out --write-md ./bb_out/FORENSIC_SUMMARY.md --json

# End-to-end SAPP transactional flash (revert -> check --upload -> install) + auto-boot detect + HIL suite
python3 z8_autotest.py deploy-and-test --zplugin /path/to/plugin.zplugin --suite daily-ops-full --non-interactive --out-dir ./deploy_out < /dev/null

# Interactive numbered menu for human operators
python3 z8_autotest.py menu

# Offline contract, CRC-32, blackbox anti-crash, and host C ASan verification
python3 -m py_compile *.py
python3 -m unittest discover -s tests -v
```
