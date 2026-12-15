---
name: z8-hil-autotest
description: Run automated hardware-in-the-loop (HIL) build tests, transactional SAPP firmware deployments, 4-layer Z8 Extensions (Page 0x05D5) submenu verification, and 25 Hz anti-sudden-power-off blackbox crash diagnostics on a USB-C connected physical Nikon Z8. Use when testing a new Nikon Z8 firmware build, verifying Z8 Extensions submenus, deploying a .zplugin via SAPP, or capturing real-time kernel/RTOS logs before a crash or auto-power-off.
---

# Nikon Z8 HIL Automated Build-Test & Blackbox Skill

## Prerequisites & Hard Invariants
1. **Always redirect stdin (`< /dev/null`)** on WSL2 when calling any script that touches WPD, Windows Python, or `ZFlashCli.exe`.
2. **Never touch `main` branch** for active-control changes; `main` is strictly read-only (`z8_livedebug.py selftest-ro` must stay 9/9 PASS).
3. **Never bypass safety floors**: `FormatStore (0x100F)` is permanently forbidden; `DeleteObject (0x100B)` deletes ONLY handles created during the current session; SAPP refuses raw NOR/NAND writes and `dev_extract == true`.

## Standard Operating Procedure (SOP)

### Step 1: Probe Connected Hardware & Mode
```bash
python3 z8_autotest.py capabilities --json < /dev/null
```
- If `hil_ext_supported == true` (`caps & 0x200`): **Mode 2** (`12 ms` single-RPC 25 Hz blackbox + zero-button virtual key/dial injection + GUI-thread `ExtCfg` ops + USB card log pull).
- If `hil_ext_supported == false`: **Mode 1** (full PTP remote control + 4-layer read-only `Z8 Extensions` audit + multi-chunk blackbox).

### Step 2: Inspect `Z8 Extensions (Page 0x05D5)` Across All 4 Hardware Layers
```bash
python3 z8_autotest.py inspect-ext-menu --json < /dev/null
```
Verifies:
- **Layer 1**: `MENU_STACK` (`0xA032B5160`)
- **Layer 2**: `ExtUiCtx` (`'NFU1'`) view `0..6` + exact `cursor_row = page+0x32 + page+0x58` + `PhotoMenuCtx` (`'PMNU'`)
- **Layer 3**: Odd-address-safe UTF-16LE live widget slots (`0xA032BD4A8 + 24*(0xFC + 0..14)`)
- **Layer 4**: `ExtCfgCtx` (`'NFC1'`, `1,152 B`) 7/7 IEEE 802.3 CRC-32 validation + hardware gate sync (`0xA116D3400`, `0xA116D3480`)

### Step 3: Run Automated Build Test, Preview Soak, or Deploy-and-Test via SAPP
- On already-booted firmware:
  ```bash
  python3 z8_autotest.py run --suite daily-ops-full --non-interactive --out-dir ./test_run < /dev/null
  # Or targeted V6.7 StabPerf priority/performance gate + 45s LiveView Halation soak (auto 8s starvation brake):
  python3 z8_autotest.py run --suite v67-stabperf-gate --non-interactive --out-dir ./v67_gate < /dev/null
  python3 z8_autotest.py soak-preview --duration 45 --af-interval 5 --out-dir ./soak_run < /dev/null
  ```
- Offline forensic analysis of any `blackbox_flight.ndjson` (with optional local ELF symbol resolution):
  ```bash
  python3 z8_autotest.py analyze-blackbox --in ./soak_run --elf /path/to/payload.elf --write-md ./soak_run/ANALYSIS.md
  ```
- Transactional SAPP flash + auto-boot detect + full HIL suite:
  ```bash
  python3 z8_autotest.py deploy-and-test \
    --zplugin /path/to/Z8_HIL_Test.zplugin \
    --suite daily-ops-full --non-interactive \
    --out-dir ./deploy_run < /dev/null
  ```

### Step 4: Interpret Exit Codes & Crash Autopsy
- `0`: All required assertions passed; temporary test shots auto-deleted; camera settings restored.
- `2`: Camera/SAPP disconnected or asleep. Ask user to wake camera or enter SAPP (`ISO + AF-ON + Shutter Full-Press` on Power ON).
- `3`: Safety/preflight gate tripped (`err_nz=True`, `dev_extract=True`, etc.). Stop and inspect.
- `4`: Functional assertion failed. Read `build_test_report.json` -> `agent_remediation`.
- `5`: **Sudden camera disconnect / power-off**. Immediately inspect:
  1. `<out-dir>/CRASH_AUTOPSY_REPORT.md` (pinpoints executing step, active submenu row, 3-core CPU0..2 TCB `entry_pc`, and last heartbeat stage within `<= 40 ms` of power cut)
  2. `<out-dir>/emergency_pre_crash_dump.json` (if 300 ms pre-watchdog warning fired: stalled TCB 512 B kernel stacks + 4 KiB `FXCRASH`)
  3. `<out-dir>/blackbox_flight.ndjson` (full `os.fsync()` timeline)
  4. After camera reboots into Mode 2 firmware, pull `FXCRASH.LOG` over USB without removing the memory card via `BlackboxRecorder.pull_card_crash_logs()`.
