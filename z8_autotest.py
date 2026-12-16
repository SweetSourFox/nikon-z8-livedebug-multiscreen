#!/usr/bin/env python3
"""Nikon Z8 Automated Build-Test Orchestrator, Interactive Menu & SAPP Deploy-and-Test CLI.

Unifies:
  - Transactional SAPP auto-flashing (z8_sapp_bridge.py)
  - 25 Hz Anti-Sudden-Power-Off Blackbox Flight Recorder + Crash Autopsy (z8_blackbox.py)
  - Reversible PTP Remote Camera Control & Auto-Cleanup (z8_ptp_control.py)
  - Z8 Extensions (Page 0x05D5) 4-Layer Localization, CRC-32 Validator & Mode 2 HIL Driver (z8_ext_menu.py)
  - 1:1 Multi-Screen Display Regression (z8_screen_capture.py + z8_toplcd.py)

Deterministic Exit Codes (for CI & AI Agents):
  0 = All required checks PASSED
  2 = Camera / SAPP port not connected or FXP2 handshake failed
  3 = Safety or precheck gate failed (dev_extract=True, preflight err_nz, etc.)
  4 = One or more functional test assertions FAILED
  5 = Sudden camera disconnect / power-off (CRASH_AUTOPSY_REPORT.md generated)
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ptp_client import BackendError, Client, PtpError  # noqa: E402
from ptp_transport import open_transport  # noqa: E402
from z8_blackbox import (  # noqa: E402
    BlackboxRecorder,
    NF_PTP_HIL_CAP_BIT,
    SuddenCameraDisconnectError,
    analyze_blackbox_recording,
    decode_nikon_rtos_scheduler_ro,
)
from z8_ext_menu import (  # noqa: E402
    ADDR_PORTRAIT_GATE_VA,
    EXT_MENU_SCHEMA,
    HilController,
    inspect_ext_menu_full,
    run_reactive_ext_menu_audit,
    total_schema_rows,
)
from z8_livedebug import (  # noqa: E402
    ADDR_BUILD_ID,
    MAGIC_ANCHOR,
    ReadOnlyReader,
    V71R7_DRAM_ANCHOR_VA,
    decode_flight_ring,
    decode_heartbeats,
    decode_kernel_gates,
    decode_live_logs,
    decode_nf_ctrl,
    decode_sq_state,
    decode_stock_errors,
    diagnose_handshake_error,
    resolve_nf_ptrs,
    take_telemetry_snapshot,
)
from z8_ptp_control import (  # noqa: E402
    CameraStateGuard,
    NikonController,
    PROP_ACTIVE_PIC_CTRL,
    PROP_EXPOSURE_INDEX,
    PROP_EXPOSURE_PROGRAM,
    PROP_LIVEVIEW_SELECTOR,
    PROP_METERING_MODE,
    PROP_WHITE_BALANCE,
)
from z8_sapp_bridge import (  # noqa: E402
    SappBridge,
    SappError,
    SappSafetyError,
    discover_sapp_ports,
    find_sapp_cli,
)
from z8_screen_capture import (  # noqa: E402
    capture_display_screen,
    make_multiscreen_overview,
)
from z8_toplcd import read_toplcd_state, render_toplcd_images  # noqa: E402

EXIT_PASS = 0
EXIT_NOT_CONNECTED = 2
EXIT_SAFETY_GATE = 3
EXIT_ASSERT_FAIL = 4
EXIT_CRASH_AUTOPSY = 5

ACTION_CATALOG: list[dict[str, Any]] = [
    {"index": 1, "id": "01_preflight_kernel", "title": "Kernel / EL1 / 3-Core RTOS / Watchdog / Error Preflight", "mutating": False},
    {"index": 2, "id": "02_ext_menu_audit", "title": "Z8 Extensions (0x05D5) 4-Layer Localization & ExtCfgCtx CRC-32 Audit", "mutating": False},
    {"index": 3, "id": "03_liveview_pipeline", "title": "LiveView / Layer0 FPS / Vsync / 3-Core SMP Pipeline Check", "mutating": True},
    {"index": 4, "id": "04_exposure_matrix", "title": "Reversible P/A/S/M, ISO, WB & Metering Sweep + Top-LCD Verification", "mutating": True},
    {"index": 5, "id": "05_filmsim_lut_c64", "title": "FilmSim / 5 HDF Styles / 3D LUT / C64 & Per-NP3 Recipe Audit", "mutating": True},
    {"index": 6, "id": "06_af_under_grading", "title": "Multi-Round AF Drive Under Active Grading + 25 Hz Stall Watch", "mutating": True},
    {"index": 7, "id": "07_still_capture_audit", "title": "Still Capture (0x9207) + Card Pull/Header Audit + Auto-Cleanup", "mutating": True},
    {"index": 8, "id": "08_livephoto_pair", "title": "Live Photo Runtime / LIVE_TWIN / LIVE_PAIR_Q Verification", "mutating": False},
    {"index": 9, "id": "09_burst_iogate", "title": "Short Multi-Shot Burst + IoGate Lease/Ref Leak Check + Auto-Cleanup", "mutating": True},
    {"index": 10, "id": "10_movie_sq_portrait", "title": "Movie Rec (0x920A/B) + S&Q Runtime + Portrait Video Gate Audit", "mutating": True},
    {"index": 11, "id": "11_multiscreen_capture", "title": "Rear LCD + EVF + Top-LCD 1:1 Multi-Screen Visual Regression", "mutating": False},
    {"index": 12, "id": "12_ext_menu_walk", "title": "Z8 Extensions Full 7-View / 52-Row Submenu Traversal (Mode 2 HIL / Mode 1 Reactive)", "mutating": True},
    {"index": 13, "id": "13_restore_postflight", "title": "100% Camera State Rollback + Handle Integrity + Final Clean-Error Sign-Off", "mutating": False},
]

SUITES: dict[str, list[int]] = {
    "readonly-smoke": [1, 2, 8, 11, 13],
    "quick-build-gate": [1, 2, 3, 4, 6, 7, 13],
    "ext-features-focus": [1, 2, 5, 8, 10, 11, 12, 13],
    "v67-stabperf-gate": [1, 2, 3, 5, 6, 7, 8, 9, 12, 13],
    "daily-ops-full": [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
}


def _emit_json(obj: dict[str, Any]) -> None:
    print(json.dumps(obj, indent=2, ensure_ascii=False))


def _resolve_action_indices(suite: str | None, actions_arg: str | None) -> list[int]:
    if actions_arg:
        out: list[int] = []
        by_id = {a["id"]: a["index"] for a in ACTION_CATALOG}
        for tok in actions_arg.split(","):
            t = tok.strip()
            if not t:
                continue
            if t.isdigit():
                idx = int(t)
                if 1 <= idx <= len(ACTION_CATALOG) and idx not in out:
                    out.append(idx)
            elif t in by_id and by_id[t] not in out:
                out.append(by_id[t])
            else:
                raise ValueError(f"Unknown action selector: {t!r}")
        if 13 not in out:
            out.append(13)  # Always finish with restore + postflight sign-off
        return out
    name = suite or "daily-ops-full"
    if name not in SUITES:
        raise ValueError(f"Unknown suite: {name!r}")
    return list(SUITES[name])


def _make_step_result(
    action_meta: dict[str, Any],
    status: str,
    summary: str,
    *,
    details: dict[str, Any] | None = None,
    elapsed_s: float = 0.0,
    remediation: str | None = None,
) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "index": action_meta["index"],
        "id": action_meta["id"],
        "title": action_meta["title"],
        "status": status,  # PASS | FAIL | SKIPPED | WARN
        "summary": summary,
        "elapsed_s": round(elapsed_s, 3),
        "details": details or {},
    }
    if remediation:
        rec["agent_remediation"] = remediation
    return rec


def _write_reports(report: dict[str, Any], out_dir: Path) -> tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    p_json = out_dir / "build_test_report.json"
    p_md = out_dir / "build_test_report.md"
    p_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    lines = [
        "# Nikon Z8 Automated Build-Test Report",
        "",
        f"- **Overall Verdict**: `{report['verdict']}` (exit_code=`{report['exit_code']}`)",
        f"- **Build ID**: `{report.get('build_id', '?')}` | **Mode**: `{report.get('hil_mode', '?')}` | **Transport**: `{report.get('transport_mode', '?')}`",
        f"- **Suite / Actions**: `{report.get('suite', 'custom')}` ({len(report.get('steps', []))} steps, total `{report.get('elapsed_total_s', 0)}s`)",
        f"- **Blackbox Recorder**: `{report.get('blackbox', {}).get('frames_recorded', 0)}` fsync-ed frames (`FlightRing={report.get('blackbox', {}).get('flight_events_captured', 0)}`, `StreamLog={report.get('blackbox', {}).get('stream_events_captured', 0)}`, `warnings={report.get('blackbox', {}).get('warnings_count', 0)}`, `emergency_dumps={report.get('blackbox', {}).get('emergency_dumps', 0)}`)",
        "",
        "## Sequential Step Results",
        "",
        "| # | Step | Status | Time | Summary |",
        "|---:|---|---|---:|---|",
    ]
    for st in report.get("steps", []):
        lines.append(
            f"| {st['index']:02d} | `{st['id']}` | **{st['status']}** | {st['elapsed_s']:.2f}s | {st['summary']} |"
        )
    rems = [st for st in report.get("steps", []) if st.get("agent_remediation")]
    if rems:
        lines.append("")
        lines.append("## Agent Remediation Notes")
        for st in rems:
            lines.append(f"- **`{st['id']}`** ({st['status']}): {st['agent_remediation']}")
    p_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return p_json, p_md


# ============================================================================
# Sequential 13-Step Autotest Runner
# ============================================================================
def run_autotest_suite(
    *,
    transport_mode: str | None = None,
    suite: str | None = "daily-ops-full",
    actions_arg: str | None = None,
    out_dir: Path,
    keep_test_shots: bool = False,
    non_interactive: bool = True,
    screen_mode: str = "fast",
    quiet_stdout: bool = False,
) -> tuple[int, dict[str, Any]]:
    action_indices = _resolve_action_indices(suite, actions_arg)
    readonly_only = all(not ACTION_CATALOG[i - 1]["mutating"] for i in action_indices)
    out_dir.mkdir(parents=True, exist_ok=True)
    t_all = time.monotonic()

    def _log(msg: str) -> None:
        if not quiet_stdout:
            print(msg, flush=True)

    try:
        tp_ctx = open_transport(
            mode=transport_mode,
            allow_control=(not readonly_only),
            allow_delete=(not readonly_only and not keep_test_shots),
        )
    except Exception as exc:
        err_rep = {
            "schema": "z8-hil-build-test/v1",
            "verdict": "NOT_CONNECTED",
            "exit_code": EXIT_NOT_CONNECTED,
            "error": str(exc),
            "agent_remediation": "Connect Nikon Z8 over USB-C, wake camera meter (half-press shutter), and retry with '< /dev/null'.",
            "steps": [],
        }
        _write_reports(err_rep, out_dir)
        return EXIT_NOT_CONNECTED, err_rep

    with tp_ctx as transport:
        client = Client(transport)
        try:
            hello = client.hello()
        except (PtpError, BackendError) as exc:
            diag = diagnose_handshake_error(transport, exc)
            err_rep = {
                "schema": "z8-hil-build-test/v1",
                "verdict": "HANDSHAKE_FAILED",
                "exit_code": EXIT_NOT_CONNECTED,
                "diagnosis": diag,
                "agent_remediation": diag["diagnosis"],
                "steps": [],
            }
            _write_reports(err_rep, out_dir)
            return EXIT_NOT_CONNECTED, err_rep

        rm = ReadOnlyReader(client)
        build_id_hex = hex(rm.u32(ADDR_BUILD_ID))
        has_hil = bool(client.capabilities & NF_PTP_HIL_CAP_BIT)
        hil_mode = "mode2_hil_auto" if has_hil else "mode1_readonly_fallback"
        bb = BlackboxRecorder(client, rm, out_dir)
        ctrl = NikonController(transport, blackbox=bb, allow_delete=(not readonly_only and not keep_test_shots))
        hil = HilController(client, rm, blackbox=bb)

        steps_out: list[dict[str, Any]] = []
        guard_props = [
            PROP_EXPOSURE_PROGRAM,
            PROP_EXPOSURE_INDEX,
            PROP_WHITE_BALANCE,
            PROP_METERING_MODE,
            PROP_ACTIVE_PIC_CTRL,
            PROP_LIVEVIEW_SELECTOR,
        ]
        initial_handles: set[int] = set()
        guard_restore_report: list[dict[str, Any]] = []
        step_by_idx = {a["index"]: a for a in ACTION_CATALOG}
        pre_snap_cache: dict[str, Any] = {}
        exit_code = EXIT_PASS

        try:
            # Take initial blackbox frame immediately
            bb.sample(step_name="init", action_detail="session_start")

            # Run steps 1..12 inside CameraStateGuard so ANY exception rolls back 100%
            guard_active = not readonly_only
            guard = CameraStateGuard(ctrl, guard_props if guard_active else [], manage_app_mode=False, manage_liveview=guard_active)
            with guard:
                if guard_active:
                    initial_handles = set(ctrl._initial_handles)
                else:
                    initial_handles = set()

                for idx in action_indices:
                    if idx == 13:
                        continue  # Executed strictly AFTER guard.__exit__()!
                    meta = step_by_idx[idx]
                    sid = meta["id"]
                    t0 = time.monotonic()
                    _log(f"[{idx:02d}/13] Running {sid} ...")
                    bb.sample(step_name=sid, action_detail="step_enter")

                    try:
                        # --------------------------------------------------
                        # 01: Kernel / EL1 / 3-Core RTOS / Watchdog / Error Preflight
                        # --------------------------------------------------
                        if idx == 1:
                            regs = rm.debug.registers()
                            cntpct = int(regs.get("CNTPCT_EL0", "0x0"), 16)
                            cntfrq = int(regs.get("CNTFRQ_EL0", "0x16e3600"), 16) or 24_000_000
                            rtos = decode_nikon_rtos_scheduler_ro(rm)
                            hb = decode_heartbeats(rm, cntpct=cntpct, cntfrq=cntfrq)
                            gates = decode_kernel_gates(rm)
                            serr = decode_stock_errors(rm)
                            fl = decode_flight_ring(rm, cntfrq=cntfrq)
                            nf = decode_nf_ctrl(rm)
                            ok = (
                                not serr["err_nz"]
                                and hb["stalled_count"] == 0
                                and fl["watchdog"]["stalled_slots"] == 0
                                and not fl["flight_priv"]["has_crash_dump"]
                                and gates["neon_sentinel"]["fail_count"] == 0
                                and nf["cfg_saves_err"] == 0
                            )
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"build={build_id_hex} caps={hex(client.capabilities)} ({hil_mode}) "
                                f"err_nz={serr['err_nz']} stalled={hb['stalled_count']} "
                                f"spinlock={rtos['global_spinlock']} cfg_err={nf['cfg_saves_err']}",
                                details={
                                    "build_id": build_id_hex,
                                    "capabilities": hex(client.capabilities),
                                    "rtos": rtos,
                                    "heartbeats_stalled": hb["stalled_count"],
                                    "watchdog": fl["watchdog"],
                                    "has_crash_dump": fl["flight_priv"]["has_crash_dump"],
                                    "stock_errors": serr,
                                    "gates": gates,
                                    "nf_ctrl": nf,
                                },
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "Preflight kernel health failed; inspect stock_errors/watchdog/FXCRASH before running mutating tests.",
                            )
                            steps_out.append(st)
                            if not ok:
                                exit_code = EXIT_SAFETY_GATE
                                break

                        # --------------------------------------------------
                        # 02: Z8 Extensions (0x05D5) 4-Layer Localization & ExtCfgCtx CRC-32 Audit
                        # --------------------------------------------------
                        elif idx == 2:
                            ext_info = inspect_ext_menu_full(rm)
                            ok = bool(ext_info["all_cross_checks_ok"])
                            cfg = ext_info["layer4_ext_cfg"]
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"ExtCfgCtx CRC valid={cfg['crc_valid_count']}/7 (corrupted={len(cfg['crc_corrupted'])}), "
                                f"ExtUI active={ext_info['layer2_ext_ui']['active']} view={ext_info['layer2_ext_ui'].get('view_name')}, "
                                f"gates_synced={ext_info['cross_layer_checks']['portrait_gate_synced'] and ext_info['cross_layer_checks']['c64_limit_synced']}",
                                details=ext_info,
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else f"ExtCfgCtx CRC or hardware gate sync failed: {ext_info['cross_layer_checks']}",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 03: LiveView / Layer0 FPS / Vsync / 3-Core SMP Pipeline Check
                        # --------------------------------------------------
                        elif idx == 3:
                            ptrs = resolve_nf_ptrs(rm)
                            snap1 = take_telemetry_snapshot(rm, ptrs, idx=0)
                            pre_snap_cache = snap1
                            lv_res = {"skipped": True, "reason": "already_streaming"}
                            l0_1 = snap1.get("layer0") or {}
                            started_lv_03 = False
                            if not (l0_1.get("magic_ok") and l0_1.get("active_route") in (0, 3)):
                                lv_res = ctrl.start_liveview(step=sid)
                                started_lv_03 = bool(lv_res.get("ok"))
                            bb.sleep_monitored(0.6, interval_ms=40.0, step_name=sid, action_detail="layer0_observe")
                            snap2 = take_telemetry_snapshot(rm, ptrs, idx=1)
                            if started_lv_03 or ctrl.get_liveview_status() == 1:
                                ctrl.end_liveview(step=sid)
                            l0_2 = snap2.get("layer0") or {}
                            fps_hz = round((l0_2.get("fps_milli") or 0) / 1000.0, 2)
                            vsync_delta = (l0_2.get("vsync_seq") or 0) - (l0_1.get("vsync_seq") or 0)
                            errs = l0_2.get("errors", 0)
                            quar = l0_2.get("quarantined", 0)
                            ok = (errs == 0 and quar == 0 and not snap2["stock_errors"]["err_nz"])
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"route={l0_2.get('route_name', '?')} fps={fps_hz}Hz vsync_delta=+{vsync_delta} "
                                f"frame_us={l0_2.get('frame_us', 0)} wait_no_bank={l0_2.get('wait_no_bank', 0)} errs={errs}",
                                details={"lv_cmd": lv_res, "layer0_before": l0_1, "layer0_after": l0_2},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "Layer0 reported errors or quarantine during LiveView check.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 04: Reversible P/A/S/M, ISO, WB & Metering Sweep + Top-LCD
                        # --------------------------------------------------
                        elif idx == 4:
                            sweep_results: list[dict[str, Any]] = []
                            sweep_targets = [
                                (PROP_EXPOSURE_INDEX, "ISO"),
                                (PROP_WHITE_BALANCE, "WhiteBalance"),
                                (PROP_METERING_MODE, "MeteringMode"),
                                (PROP_EXPOSURE_PROGRAM, "ExposureProgram"),
                            ]
                            tested = 0
                            passed = 0
                            for pcode, label in sweep_targets:
                                try:
                                    desc = ctrl.get_prop_desc(pcode)
                                    if not desc["writable"]:
                                        sweep_results.append({"prop": label, "skipped": True, "reason": "read_only"})
                                        continue
                                    enum_vals = desc.get("enum") or []
                                    cur = desc["current_value"]
                                    alt = next((v for v in enum_vals if v != cur), None)
                                    if alt is None:
                                        sweep_results.append({"prop": label, "skipped": True, "reason": "no_alt_value"})
                                        continue
                                    tested += 1
                                    r1 = ctrl.set_prop_verified(pcode, alt, step=sid)
                                    r2 = ctrl.set_prop_verified(pcode, cur, step=sid)
                                    ok_p = bool(r1["ok"] and r2["ok"])
                                    if ok_p:
                                        passed += 1
                                    sweep_results.append({"prop": label, "ok": ok_p, "set_alt": r1, "restore": r2})
                                except PtpError as exc:
                                    sweep_results.append({"prop": label, "skipped": True, "ptp_code": f"0x{exc.code:04x}"})
                            toplcd = read_toplcd_state(transport, rm=rm)
                            ok = (tested > 0 and passed == tested)
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"Verified {passed}/{tested} reversible PTP exposure properties | TopLCD={toplcd.get('exposure_mode')} {toplcd.get('shutter')} {toplcd.get('aperture')} ISO{toplcd.get('iso_live') or toplcd.get('iso_base')}",
                                details={"sweeps": sweep_results, "toplcd": toplcd},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "One or more writable PTP exposure properties failed readback verification.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 05: FilmSim / 5 HDF Styles / 3D LUT / C64 & Per-NP3 Recipe Audit
                        # --------------------------------------------------
                        elif idx == 5:
                            ptrs = resolve_nf_ptrs(rm)
                            snap = take_telemetry_snapshot(rm, ptrs, idx=0)
                            fs = snap.get("filmsim") or {}
                            lc = snap.get("lut_core") or {}
                            nf = snap.get("nf_ctrl") or {}
                            pc_sweep: dict[str, Any] = {"skipped": True}
                            try:
                                pc_desc = ctrl.get_prop_desc(PROP_ACTIVE_PIC_CTRL)
                                if pc_desc.get("writable") and len(pc_desc.get("enum") or []) >= 2:
                                    cur_pc = pc_desc["current_value"]
                                    alt_pc = next((v for v in pc_desc["enum"] if v != cur_pc), None)
                                    if alt_pc is not None:
                                        r_alt = ctrl.set_prop_verified(PROP_ACTIVE_PIC_CTRL, alt_pc, step=sid)
                                        r_bak = ctrl.set_prop_verified(PROP_ACTIVE_PIC_CTRL, cur_pc, step=sid)
                                        pc_sweep = {"ok": bool(r_alt["ok"] and r_bak["ok"]), "alt": r_alt, "restore": r_bak}
                            except PtpError as exc:
                                pc_sweep = {"skipped": True, "ptp_code": f"0x{exc.code:04x}"}

                            hil_hdf_sweep: list[dict[str, Any]] = []
                            if has_hil:
                                # Mode 2: sweep all 5 HDF styles briefly under blackbox and restore
                                bak_ext = hil.snapshot_ext_cfg_for_restore()
                                try:
                                    fs_bytes = bytearray.fromhex(bak_ext["filmsim_raw_64b"])
                                    if len(fs_bytes) == 64:
                                        for style_id in range(5):
                                            fs_bytes[25] = 2  # HDF Medium
                                            fs_bytes[30] = style_id
                                            hil.ext_cfg_apply(3, bytes(fs_bytes))
                                            bb.sleep_monitored(0.20, interval_ms=40.0, step_name=sid, action_detail=f"hdf_style_{style_id}")
                                            hil_hdf_sweep.append({"hdf_style": style_id, "ok": True})
                                finally:
                                    hil.restore_ext_cfg_snapshot(bak_ext)

                            ok = (
                                fs.get("magic_ok", True)
                                and lc.get("magic_ok", True)
                                and (pc_sweep.get("skipped") or pc_sweep.get("ok"))
                                and not snap["stock_errors"]["err_nz"]
                            )
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"FilmSim HDF={fs.get('cfg', {}).get('hdf_style_name', '?')}/L{fs.get('cfg', {}).get('hdf_level', 0)} "
                                f"LUT={lc.get('active', 0)}:{lc.get('active_path', '')} C64={nf.get('c64_used_slots', 0)}/{nf.get('c64_limit', 9)} "
                                f"PC_sweep={'OK' if pc_sweep.get('ok') else 'skip'} HIL_HDF5={len(hil_hdf_sweep)}",
                                details={"filmsim": fs, "lut_core": lc, "pc_sweep": pc_sweep, "hil_hdf_sweep": hil_hdf_sweep},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "FilmSim/LUT/PictureControl verification failed.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 06: Multi-Round AF Drive Under Active Grading + 25 Hz Stall Watch
                        # --------------------------------------------------
                        elif idx == 6:
                            rounds = []
                            warns_before = len(bb.warnings)
                            frames_before = bb.frames_recorded
                            bak_ext_06: dict[str, Any] | None = None
                            hil_grading_enabled = False
                            try:
                                if has_hil:
                                    bak_ext_06 = hil.snapshot_ext_cfg_for_restore()
                                    fs_b = bytearray.fromhex(bak_ext_06["filmsim_raw_64b"])
                                    if len(fs_b) == 64:
                                        fs_b[25] = 2  # HDF Medium
                                        fs_b[29] = 1  # WYSIWYG LiveView preview ON
                                        fs_b[30] = 3  # RedHalation
                                        hil.ext_cfg_apply(3, bytes(fs_b))
                                        hil_grading_enabled = True
                                        bb.sleep_monitored(0.25, interval_ms=40.0, step_name=sid, action_detail="hal_wysiwyg_warmup")
                                for r_i in range(3):
                                    res = ctrl.drive_af_cycle(step=sid, action=f"af_round_{r_i + 1}")
                                    rounds.append(res)
                                    bb.sleep_monitored(0.15, interval_ms=40.0, step_name=sid, action_detail=f"af_cool_{r_i + 1}")
                            finally:
                                if bak_ext_06 is not None:
                                    hil.restore_ext_cfg_snapshot(bak_ext_06)

                            new_warns = len(bb.warnings) - warns_before
                            serr = decode_stock_errors(rm)
                            step_frames = list(bb.recent_frames)[-(bb.frames_recorded - frames_before):] if bb.frames_recorded > frames_before else []
                            af_ms = sorted(float(r.get("elapsed_ms", 0.0)) for r in rounds if r.get("elapsed_ms") is not None)
                            af_p50 = round(af_ms[len(af_ms) // 2], 1) if af_ms else 0.0
                            af_max = round(af_ms[-1], 1) if af_ms else 0.0
                            c2_busy = 0
                            c2_min_prio = 255
                            max_hdf_us = 0
                            max_frame_us = 0
                            for fr in step_frames:
                                cpus = (fr.get("rtos") or {}).get("cpus") or []
                                if len(cpus) >= 3 and not cpus[2].get("idle"):
                                    c2_busy += 1
                                    c2_min_prio = min(c2_min_prio, int(cpus[2].get("tcb_prio", 255)))
                                l0_f = fr.get("layer0") or {}
                                max_hdf_us = max(max_hdf_us, int(l0_f.get("last_hdf_us", 0) or 0))
                                max_frame_us = max(
                                    max_frame_us,
                                    int(l0_f.get("frame_us", 0) or 0),
                                    int(l0_f.get("grade_us", 0) or 0),
                                )
                            c2_busy_pct = round(c2_busy * 100.0 / len(step_frames), 1) if step_frames else 0.0
                            c2_prio_str = str(c2_min_prio) if c2_min_prio < 255 else "IDLE"
                            # Note: in MF / lens cap on, AFDrive may return PTP 0x2019/0xA004;
                            # still verify ZERO stalls, ZERO warnings, ZERO stock errors!
                            any_ok = any(r.get("ok") for r in rounds)
                            ok = (new_warns == 0 and not serr["err_nz"])
                            status = "PASS" if (ok and any_ok) else ("WARN" if ok else "FAIL")
                            st = _make_step_result(
                                meta,
                                status,
                                f"3 AF rounds (ok={sum(1 for r in rounds if r.get('ok'))}/3, p50={af_p50}ms max={af_max}ms), "
                                f"CPU2={c2_busy_pct}%(min_prio={c2_prio_str}), L0_max=hdf:{max_hdf_us}us/f:{max_frame_us}us, "
                                f"hil_hal={hil_grading_enabled}, warns={new_warns}",
                                details={
                                    "rounds": rounds,
                                    "af_latency_ms": {"p50": af_p50, "max": af_max},
                                    "cpu2_telemetry": {
                                        "samples": len(step_frames),
                                        "busy_pct": c2_busy_pct,
                                        "min_tcb_prio": None if c2_min_prio == 255 else c2_min_prio,
                                    },
                                    "layer0_max_us": {"last_hdf_us": max_hdf_us, "frame_us": max_frame_us},
                                    "hil_halation_wysiwyg_injected": hil_grading_enabled,
                                    "new_warnings": new_warns,
                                    "stock_errors": serr,
                                },
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if (ok and any_ok) else "Lens may be in MF or lens cap attached; attach AF lens in AF-S/AF-C for full focus lock.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 07: Still Capture (0x9207) + Card Pull/Header Audit + Auto-Cleanup
                        # --------------------------------------------------
                        elif idx == 7:
                            if ctrl.get_liveview_status() == 1:
                                ctrl.end_liveview(step=sid)
                            fl_before = decode_flight_ring(rm)["head"]
                            cap = ctrl.capture_and_audit_still(
                                out_dir=out_dir / "captured_media",
                                keep_test_shots=keep_test_shots,
                                step=sid,
                                action="still_07",
                            )
                            fl_after = decode_flight_ring(rm)["head"]
                            serr = decode_stock_errors(rm)
                            all_magic_ok = bool(cap["objects"]) and all(
                                o["magic_check"].get("magic_valid") for o in cap["objects"]
                            )
                            cleaned_ok = keep_test_shots or bool(cap["all_deleted"])
                            ok = bool(cap["ok"] and all_magic_ok and cleaned_ok and not serr["err_nz"])
                            fnames = [o["info"]["filename"] for o in cap["objects"]]
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"Captured {cap['new_handle_count']} file(s) {fnames}, magic_ok={all_magic_ok}, "
                                f"auto_deleted={cap['all_deleted']}, FlightRing_delta=+{fl_after - fl_before}",
                                details={"capture": cap, "flight_head_before": fl_before, "flight_head_after": fl_after, "stock_errors": serr},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "Still capture failed or camera was not in shooting view (exit menu / check lens & card).",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 08: Live Photo Runtime / LIVE_TWIN / LIVE_PAIR_Q Verification
                        # --------------------------------------------------
                        elif idx == 8:
                            ptrs = resolve_nf_ptrs(rm)
                            snap = take_telemetry_snapshot(rm, ptrs, idx=0)
                            ll = decode_live_logs(rm, ptrs, tail_n=12)
                            lr = snap.get("live_rt") or {}
                            tw = ll.get("live_twin") or {}
                            pq = ll.get("live_pair_q") or {}
                            ok = (
                                lr.get("magic_ok", False)
                                and lr.get("transaction_error", 0) == 0
                                and tw.get("errors", 0) == 0
                                and pq.get("errors", 0) == 0
                            )
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"LiveRT phase={lr.get('capture_phase', '?')} req={lr.get('requested', 0)} "
                                f"tx={lr.get('transaction_count', 0)} err={lr.get('transaction_error', 0)} "
                                f"encoded={lr.get('encoded', 0)} | PairQ copies={pq.get('copies', 0)} err={pq.get('errors', 0)}",
                                details={"live_rt": lr, "live_twin": tw, "live_pair_q": pq},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "LiveRuntime or LIVE_PAIR_Q reported non-zero error counters.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 09: Short Multi-Shot Burst + IoGate Lease/Ref Leak Check + Auto-Cleanup
                        # --------------------------------------------------
                        elif idx == 9:
                            if ctrl.get_liveview_status() == 1:
                                ctrl.end_liveview(step=sid)
                            iog_before = decode_kernel_gates(rm)["io_gate"]
                            shots = []
                            for b_i in range(2):
                                c_res = ctrl.capture_and_audit_still(
                                    out_dir=None,
                                    keep_test_shots=keep_test_shots,
                                    step=sid,
                                    action=f"burst_shot_{b_i + 1}",
                                )
                                shots.append(c_res)
                            bb.sleep_monitored(0.4, interval_ms=40.0, step_name=sid, action_detail="iogate_settle")
                            gates = decode_kernel_gates(rm)
                            iog = gates["io_gate"]
                            for _ in range(12):
                                if iog["frame_leases"] == 0 and iog["card_io_refs"] == 0 and not iog["early_off"]:
                                    break
                                bb.sleep_monitored(0.025, interval_ms=25.0, step_name=sid, action_detail="iogate_interframe_poll")
                                gates = decode_kernel_gates(rm)
                                iog = gates["io_gate"]
                            serr = decode_stock_errors(rm)
                            shots_ok = all(s["ok"] and (keep_test_shots or s["all_deleted"]) for s in shots)
                            card_refs_delta = int(iog["card_io_refs"]) - int(iog_before["card_io_refs"])
                            transient_rear_only = (iog["card_io_refs"] == 1 and bool(iog.get("helper_rear_busy")))
                            leases_clean = (
                                iog["frame_leases"] == 0
                                and (iog["card_io_refs"] == 0 or transient_rear_only)
                                and not iog["early_off"]
                            )
                            ok = bool(shots_ok and leases_clean and not serr["err_nz"])
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"2-shot sequence ok={shots_ok}, IoGate frame_leases={iog['frame_leases']} "
                                f"card_io_refs={iog['card_io_refs']}(rear_busy={iog.get('helper_rear_busy')}) early_off={iog['early_off']}",
                                details={
                                    "shots": shots,
                                    "io_gate_before": iog_before,
                                    "io_gate": iog,
                                    "card_io_refs_delta": card_refs_delta,
                                    "transient_rear_only": transient_rear_only,
                                    "stock_errors": serr,
                                },
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "Burst sequence failed or IoGate retained active leases/card_io_refs.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 10: Movie Rec (0x920A/B) + S&Q Runtime + Portrait Video Gate Audit
                        # --------------------------------------------------
                        elif idx == 10:
                            sq = decode_sq_state(rm)
                            port_hw = rm.u32(ADDR_PORTRAIT_GATE_VA)
                            ptrs = resolve_nf_ptrs(rm)
                            ll = decode_live_logs(rm, ptrs, tail_n=8)
                            w5 = ll.get("w5_mirror") or {}
                            lv_desc = ctrl.get_prop_desc(PROP_LIVEVIEW_SELECTOR)
                            cur_sel = lv_desc["current_value"]
                            movie_res: dict[str, Any] = {"skipped": True}
                            status = "PASS"
                            rem = None

                            if cur_sel == 1 or lv_desc["writable"]:
                                if cur_sel != 1 and lv_desc["writable"]:
                                    ctrl.set_prop_verified(PROP_LIVEVIEW_SELECTOR, 1, step=sid)
                                movie_res = ctrl.record_and_audit_movie(
                                    duration_s=2.0,
                                    keep_test_shots=keep_test_shots,
                                    step=sid,
                                    action="movie_10",
                                )
                                if cur_sel != 1 and lv_desc["writable"]:
                                    ctrl.set_prop_verified(PROP_LIVEVIEW_SELECTOR, cur_sel, step=sid)
                                ok_m = bool(movie_res["ok"] and (keep_test_shots or movie_res["all_deleted"]))
                                status = "PASS" if (ok_m and sq.get("magic_ok")) else "FAIL"
                                summary = (
                                    f"Recorded 2.0s movie ({movie_res['new_handle_count']} files, deleted={movie_res['all_deleted']}) | "
                                    f"S&Q master={sq.get('master_on')} sessions={sq.get('sessions')} | PortraitGate={port_hw}"
                                )
                            else:
                                status = "SKIPPED"
                                rem = "Physical Photo/Video lever is in Photo position (0xD1A6 is read-only=0). Flip physical lever to Video to execute live 0x920A/0x920B movie recording."
                                summary = (
                                    f"Movie rec skipped (physical Photo lever); audited S&Q magic_ok={sq.get('magic_ok')} "
                                    f"master={sq.get('master_on')} sessions={sq.get('sessions')}, Wave5 close_fail={w5.get('close_failed', 0)}, PortraitGate={port_hw}"
                                )
                            st = _make_step_result(
                                meta,
                                status,
                                summary,
                                details={"lv_selector": lv_desc, "movie_rec": movie_res, "sq": sq, "portrait_gate": port_hw, "w5_mirror": w5},
                                elapsed_s=time.monotonic() - t0,
                                remediation=rem,
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 11: Rear LCD + EVF + Top-LCD 1:1 Multi-Screen Visual Regression
                        # --------------------------------------------------
                        elif idx == 11:
                            scr_dir = out_dir / "multiscreen"
                            scr_dir.mkdir(parents=True, exist_ok=True)
                            ptrs = resolve_nf_ptrs(rm)
                            l0_ptr = rm.u64(V71R7_DRAM_ANCHOR_VA + 16) if rm.u32(V71R7_DRAM_ANCHOR_VA) == MAGIC_ANCHOR else 0
                            snap = take_telemetry_snapshot(rm, ptrs, idx=0)
                            lcd_cap = capture_display_screen(
                                rm, snap, ptrs, l0_ptr, scr_dir,
                                target="lcd", mode=screen_mode, row_step=4, enable_grade=True,
                            )
                            bb.sample(step_name=sid, action_detail="lcd_captured")
                            top_st = read_toplcd_state(transport, rm=rm, snap=snap)
                            top_files = render_toplcd_images(top_st, scr_dir)
                            lcd_f = (lcd_cap.get("files") or {}).get("exact_screen") or (lcd_cap.get("files") or {}).get("retained_screen")
                            top_f = top_files.get("preview_504x432") or top_files.get("preview_432x504")
                            over_p = scr_dir / "z8_multiscreen_overview.png"
                            make_multiscreen_overview(
                                Path(lcd_f) if lcd_f else None,
                                None,
                                Path(top_f) if top_f else None,
                                f"Nikon Z8 HIL Autotest ({build_id_hex}) | {top_st.get('exposure_mode')} {top_st.get('shutter')} {top_st.get('aperture')}",
                                over_p,
                            )
                            ok = bool(lcd_f and Path(lcd_f).is_file() and top_f and Path(top_f).is_file() and over_p.is_file())
                            st = _make_step_result(
                                meta,
                                "PASS" if ok else "FAIL",
                                f"Captured Rear LCD ({screen_mode}) + Top-LCD digital twin + overview ({over_p.name})",
                                details={"lcd": lcd_cap.get("files"), "toplcd": top_files, "overview": str(over_p)},
                                elapsed_s=time.monotonic() - t0,
                                remediation=None if ok else "Multi-screen capture failed to generate expected PNG files.",
                            )
                            steps_out.append(st)

                        # --------------------------------------------------
                        # 12: Z8 Extensions Full 7-View / 52-Row Submenu Traversal
                        # --------------------------------------------------
                        elif idx == 12:
                            if has_hil:
                                if ctrl.get_liveview_status() == 1:
                                    ctrl.end_liveview(step=sid)
                                walk = hil.walk_all_ext_subviews(step=sid, run_xm6_selftest=True)
                                nav_ok = bool(walk["navigation"].get("ok") or walk.get("rpc_fallback_ok"))
                                views_n = len(walk.get("views_verified") or {})
                                xm6_ok = (walk.get("xm6_selftest") or {}).get("passed", False)
                                rst_ok = bool(walk.get("reset_arm_cancel_verified"))
                                pt_ok = (walk.get("portrait_inline_toggle") or {}).get("ok", False)
                                ok = bool(nav_ok and views_n == len(EXT_MENU_SCHEMA) and xm6_ok and rst_ok and pt_ok)
                                st = _make_step_result(
                                    meta,
                                    "PASS" if ok else "FAIL",
                                    f"Mode 2 zero-button walk (mode={walk.get('mode')}): {views_n}/{len(EXT_MENU_SCHEMA)} views, "
                                    f"portrait_toggle={pt_ok}, xm6_4of4={xm6_ok}, reset_arm_cancel={rst_ok}",
                                    details=walk,
                                    elapsed_s=time.monotonic() - t0,
                                    remediation=None if ok else "Mode 2 HIL submenu walk failed one or more view/XM6/reset-arm assertions.",
                                )
                            else:
                                react = run_reactive_ext_menu_audit(
                                    rm, blackbox=bb,
                                    duration_s=0.0 if non_interactive else 15.0,
                                    non_interactive=non_interactive,
                                )
                                ok = bool(react["cross_layer_ok"] and react["ext_cfg_crc_ok"])
                                st = _make_step_result(
                                    meta,
                                    "PASS" if ok else "FAIL",
                                    f"Mode 1 read-only 4-layer audit (CRC={react['ext_cfg_crc_ok']}, cross_checks={react['cross_layer_ok']}, "
                                    f"schema={len(EXT_MENU_SCHEMA)} views/{total_schema_rows()} rows; flash -HIL_Test.zplugin for Mode 2 zero-button walk)",
                                    details=react,
                                    elapsed_s=time.monotonic() - t0,
                                    remediation=None if ok else "ExtCfgCtx CRC or cross-layer hardware gate check failed.",
                                )
                            steps_out.append(st)

                    except SuddenCameraDisconnectError:
                        raise
                    except Exception as exc:
                        steps_out.append(
                            _make_step_result(
                                meta,
                                "FAIL",
                                f"{type(exc).__name__}: {exc}",
                                details={"exception": f"{type(exc).__name__}: {exc}"},
                                elapsed_s=time.monotonic() - t0,
                                remediation=f"Inspect step {sid} exception and blackbox_flight.ndjson.",
                            )
                        )
                    bb.sample(step_name=sid, action_detail="step_exit")

            # Guard has now exited and restored every tracked PTP property in LIFO order!
            guard_restore_report = list(guard.restore_report)

            # --------------------------------------------------
            # 13: 100% Camera State Rollback + Handle Integrity + Final Clean-Error Sign-Off
            # --------------------------------------------------
            if 13 in action_indices:
                meta = step_by_idx[13]
                t0 = time.monotonic()
                _log("[13/13] Running 13_restore_postflight ...")
                bb.sample(step_name=meta["id"], action_detail="postflight_verify")
                serr = decode_stock_errors(rm)
                fl = decode_flight_ring(rm)
                nf = decode_nf_ctrl(rm)
                handles_ok = True
                extra_handles: list[str] = []
                if guard_active and not keep_test_shots:
                    after_handles = ctrl.get_flat_object_handles()
                    diff = sorted(after_handles - initial_handles)
                    extra_handles = [hex(h) for h in diff]
                    handles_ok = (len(diff) == 0)
                props_restored_ok = all(r.get("ok") for r in guard_restore_report)
                ok = bool(
                    props_restored_ok
                    and handles_ok
                    and not serr["err_nz"]
                    and fl["watchdog"]["stalled_slots"] == 0
                    and not fl["flight_priv"]["has_crash_dump"]
                    and nf["cfg_saves_err"] == 0
                )
                steps_out.append(
                    _make_step_result(
                        meta,
                        "PASS" if ok else "FAIL",
                        f"props_restored={props_restored_ok} ({len(guard_restore_report)} items), "
                        f"handles_clean={handles_ok} (extra={len(extra_handles)}), "
                        f"err_nz={serr['err_nz']}, wd_stalled={fl['watchdog']['stalled_slots']}, "
                        f"fxcrash={'PRESENT' if fl['flight_priv']['has_crash_dump'] else 'CLEAN'}, cfg_err={nf['cfg_saves_err']}",
                        details={
                            "guard_restore_report": guard_restore_report,
                            "extra_handles_remaining": extra_handles,
                            "stock_errors": serr,
                            "watchdog": fl["watchdog"],
                            "has_crash_dump": fl["flight_priv"]["has_crash_dump"],
                            "cfg_saves_ok": nf["cfg_saves_ok"],
                            "cfg_saves_err": nf["cfg_saves_err"],
                        },
                        elapsed_s=time.monotonic() - t0,
                        remediation=None if ok else "Postflight integrity failed; inspect guard_restore_report, extra_handles_remaining, or stock_errors.",
                    )
                )

        except SuddenCameraDisconnectError as crash_exc:
            bb.close()
            crash_rep = {
                "schema": "z8-hil-build-test/v1",
                "verdict": "SUDDEN_DISCONNECT_CRASH_AUTOPSY",
                "exit_code": EXIT_CRASH_AUTOPSY,
                "build_id": build_id_hex,
                "hil_mode": hil_mode,
                "transport_mode": getattr(transport, "transport_mode", "unknown"),
                "error": str(crash_exc),
                "autopsy_json": str(crash_exc.autopsy_json) if crash_exc.autopsy_json else None,
                "autopsy_md": str(crash_exc.autopsy_md) if crash_exc.autopsy_md else None,
                "blackbox": bb.summary(),
                "steps": steps_out,
                "elapsed_total_s": round(time.monotonic() - t_all, 3),
                "agent_remediation": "Camera disconnected abruptly (possible watchdog/power-off). Read CRASH_AUTOPSY_REPORT.md immediately and after reboot run card diag pull.",
            }
            _write_reports(crash_rep, out_dir)
            return EXIT_CRASH_AUTOPSY, crash_rep
        finally:
            bb.close()

        any_fail = any(s["status"] == "FAIL" for s in steps_out)
        if exit_code == EXIT_PASS and any_fail:
            exit_code = EXIT_ASSERT_FAIL
        verdict = "PASS" if exit_code == EXIT_PASS else ("SAFETY_GATE_FAIL" if exit_code == EXIT_SAFETY_GATE else "FAIL")
        report = {
            "schema": "z8-hil-build-test/v1",
            "verdict": verdict,
            "exit_code": exit_code,
            "suite": suite or "custom",
            "actions_requested": action_indices,
            "build_id": build_id_hex,
            "capabilities": hex(client.capabilities),
            "hil_mode": hil_mode,
            "transport_mode": getattr(transport, "transport_mode", "unknown"),
            "transport_identity": getattr(transport, "identity", None),
            "hello": hello,
            "keep_test_shots": keep_test_shots,
            "elapsed_total_s": round(time.monotonic() - t_all, 3),
            "blackbox": bb.summary(),
            "steps": steps_out,
        }
        p_json, p_md = _write_reports(report, out_dir)
        report["report_files"] = {"json": str(p_json), "markdown": str(p_md)}
        _log(f"\nVERDICT: {verdict} (exit={exit_code}) | Report: {p_md}")
        return exit_code, report


# ============================================================================
# Subcommand Handlers
# ============================================================================
def cmd_list_actions(args: argparse.Namespace) -> int:
    data = {
        "schema": "z8-hil-actions/v1",
        "total_actions": len(ACTION_CATALOG),
        "suites": SUITES,
        "actions": ACTION_CATALOG,
        "ext_menu_views": len(EXT_MENU_SCHEMA),
        "ext_menu_total_rows": total_schema_rows(),
    }
    if args.json:
        _emit_json(data)
    else:
        print("Nikon Z8 Automated Build-Test Actions (1..13):")
        for a in ACTION_CATALOG:
            tag = "MUTATING" if a["mutating"] else "READONLY"
            print(f"  [{a['index']:02d}] {a['id']:<24s} ({tag}) - {a['title']}")
        print("\nSuites:")
        for sname, idxs in SUITES.items():
            print(f"  - {sname:<20s}: {idxs}")
    return EXIT_PASS


def cmd_capabilities(args: argparse.Namespace) -> int:
    sapp_cli = find_sapp_cli()
    sapp_ports = discover_sapp_ports()
    out: dict[str, Any] = {
        "schema": "z8-hil-capabilities/v1",
        "sapp_cli": str(sapp_cli) if sapp_cli else None,
        "sapp_ports_active": sapp_ports,
        "camera_connected": False,
        "hil_mode": "disconnected",
    }
    try:
        with open_transport(mode=args.transport) as tp:
            cli = Client(tp)
            hello = cli.hello()
            rm = ReadOnlyReader(cli)
            has_hil = bool(cli.capabilities & NF_PTP_HIL_CAP_BIT)
            out.update({
                "camera_connected": True,
                "transport_mode": getattr(tp, "transport_mode", "unknown"),
                "transport_identity": getattr(tp, "identity", None),
                "build_id": hex(rm.u32(ADDR_BUILD_ID)),
                "capabilities": hex(cli.capabilities),
                "hil_ext_supported": has_hil,
                "hil_mode": "mode2_hil_auto" if has_hil else "mode1_readonly_fallback",
                "hello": hello,
                "ext_menu_schema": {"views": len(EXT_MENU_SCHEMA), "rows": total_schema_rows()},
            })
    except Exception as exc:
        out["camera_error"] = str(exc)

    if args.json:
        _emit_json(out)
    else:
        print(f"Camera Connected : {out['camera_connected']} ({out.get('hil_mode')})")
        if out["camera_connected"]:
            print(f"  Build ID       : {out['build_id']}  Caps={out['capabilities']}  Via={out['transport_mode']}")
        print(f"SAPP CLI         : {out['sapp_cli'] or 'NOT FOUND'}")
        print(f"SAPP Ports (1209): {out['sapp_ports_active']}")
    return EXIT_PASS if (out["camera_connected"] or sapp_ports) else EXIT_NOT_CONNECTED


def cmd_sapp_status(args: argparse.Namespace) -> int:
    bridge = SappBridge(cli_path=args.sapp_cli, tty=args.tty)
    ports = discover_sapp_ports()
    if not ports and not args.tty:
        res = {
            "sapp_connected": False,
            "cli": str(bridge.cli_path) if bridge.cli_path else None,
            "ports": [],
            "agent_remediation": "Hold ISO + AF-ON + Shutter Full-Press while turning Power ON to enter SAPP mode (VID_1209&PID_0001).",
        }
        if args.json:
            _emit_json(res)
        else:
            print("No SAPP device (VID_1209&PID_0001) currently active.")
            print(f"  SAPP CLI: {res['cli'] or 'NOT FOUND'}")
        return EXIT_NOT_CONNECTED
    try:
        st = bridge.probe_status()
        st["sapp_connected"] = True
        if args.json:
            _emit_json(st)
        else:
            print(f"SAPP Connected on {st['port']}: model={st['model']} build={st['build']} dev_extract={st['dev_extract']} history={st['history_state']}")
        return EXIT_SAFETY_GATE if st["dev_extract"] else EXIT_PASS
    except SappError as exc:
        out = {"sapp_connected": False, "error": str(exc), "exit_code": exc.exit_code}
        _emit_json(out) if args.json else print(f"SAPP error: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED


def cmd_inspect_ext_menu(args: argparse.Namespace) -> int:
    try:
        with open_transport(mode=args.transport) as tp:
            cli = Client(tp)
            cli.hello()
            rm = ReadOnlyReader(cli)
            info = inspect_ext_menu_full(rm)
            info["build_id"] = hex(rm.u32(ADDR_BUILD_ID))
            info["hil_ext_supported"] = bool(cli.capabilities & NF_PTP_HIL_CAP_BIT)
            if args.grab_screen:
                out_dir = args.out_dir or (HERE / "ext_menu_inspect_out")
                out_dir.mkdir(parents=True, exist_ok=True)
                ptrs = resolve_nf_ptrs(rm)
                l0_ptr = rm.u64(V71R7_DRAM_ANCHOR_VA + 16) if rm.u32(V71R7_DRAM_ANCHOR_VA) == MAGIC_ANCHOR else 0
                snap = take_telemetry_snapshot(rm, ptrs, idx=0)
                cap = capture_display_screen(rm, snap, ptrs, l0_ptr, out_dir, target="lcd", mode="full")
                info["screen_capture"] = cap.get("files")
            if args.json:
                _emit_json(info)
            else:
                ui = info["layer2_ext_ui"]
                cfg = info["layer4_ext_cfg"]
                print(f"Build {info['build_id']} | HIL={info['hil_ext_supported']} | Menu={info['layer1_menu_stack']['breadcrumb_trail']}")
                print(f"ExtUiCtx: present={ui['present']} active={ui['active']} view={ui.get('view_name')} cursor={ui.get('cursor_row')} ({ui.get('cursor_item_id')})")
                print(f"ExtCfgCtx: all_crc_valid={cfg['all_crc_valid']} ({cfg['crc_valid_count']}/7 valid, corrupted={cfg['crc_corrupted']})")
                print(f"Cross-layer checks: {info['cross_layer_checks']}")
                if info["layer3_schema_match"].get("active"):
                    sm = info["layer3_schema_match"]
                    print(f"Live Widgets ({sm['view_name']} / {sm['lang']}): matched {sm['matched']}/{sm['expected']} | badge={sm['header_badge']!r}")
                    for r in sm["rows"]:
                        mark = ">>" if r["highlighted"] else "  "
                        print(f"  {mark} [{r['row']:02d}] {r['id']:<18s} | {r['rendered_text']}")
            return EXIT_PASS if info["all_cross_checks_ok"] else EXIT_ASSERT_FAIL
    except Exception as exc:
        err = {"error": str(exc)}
        _emit_json(err) if args.json else print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED


def cmd_ext_menu_test(args: argparse.Namespace) -> int:
    out_dir = args.out_dir or (Path.cwd() / "z8_ext_menu_test_out")
    out_dir.mkdir(parents=True, exist_ok=True)
    try:
        with open_transport(mode=args.transport) as tp:
            cli = Client(tp)
            cli.hello()
            rm = ReadOnlyReader(cli)
            bb = BlackboxRecorder(cli, rm, out_dir)
            hil = HilController(cli, rm, blackbox=bb)
            try:
                use_hil = (args.mode == "hil") or (args.mode == "auto" and hil.supported)
                if use_hil and not hil.supported:
                    res = {
                        "error": "Mode 2 HIL requested (--mode hil), but firmware does not advertise caps & 0x200.",
                        "agent_remediation": "Flash V6.7 -HIL_Test.zplugin via deploy-and-test or pass --mode reactive.",
                    }
                    _emit_json(res) if args.json else print(res["error"], file=sys.stderr)
                    return EXIT_SAFETY_GATE
                if use_hil:
                    res = hil.walk_all_ext_subviews(step="ext_menu_test", run_xm6_selftest=True)
                    ok = bool(res["navigation"].get("ok") and len(res.get("views_verified") or {}) == len(EXT_MENU_SCHEMA))
                else:
                    res = run_reactive_ext_menu_audit(
                        rm, blackbox=bb, duration_s=args.duration, non_interactive=args.non_interactive
                    )
                    ok = bool(res["cross_layer_ok"] and res["ext_cfg_crc_ok"])
                res["blackbox"] = bb.summary()
                (out_dir / "ext_menu_test_report.json").write_text(
                    json.dumps(res, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
                )
                if args.json:
                    _emit_json(res)
                else:
                    print(f"ExtMenu Test ({res['mode']}): ok={ok} | report={out_dir / 'ext_menu_test_report.json'}")
                return EXIT_PASS if ok else EXIT_ASSERT_FAIL
            finally:
                bb.close()
    except SuddenCameraDisconnectError as exc:
        print(f"CRASH AUTOPSY WRITTEN: {exc.autopsy_md}", file=sys.stderr)
        return EXIT_CRASH_AUTOPSY
    except Exception as exc:
        _emit_json({"error": str(exc)}) if args.json else print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED


def cmd_blackbox_watch(args: argparse.Namespace) -> int:
    out_dir = args.out_dir or (Path.cwd() / "z8_blackbox_watch_out")
    out_dir.mkdir(parents=True, exist_ok=True)
    last_uptime_s = 0.0
    try:
        with open_transport(mode=args.transport) as tp:
            cli = Client(tp)
            cli.hello()
            rm = ReadOnlyReader(cli)
            bb = BlackboxRecorder(cli, rm, out_dir)
            t0 = time.monotonic()
            try:
                while True:
                    f = bb.sample(step_name="watch", action_detail="stream")
                    last_uptime_s = float(f.get("uptime_s") or 0.0)
                    if args.json:
                        print(json.dumps(f, ensure_ascii=False), flush=True)
                    else:
                        cpus = " ".join(
                            f"{c['cpu']}:{'IDLE' if c['idle'] else c['task_entry_pc']}"
                            for c in f.get("rtos", {}).get("cpus", [])
                        )
                        l0 = f.get("layer0") or {}
                        fs = f.get("filmsim") or {}
                        print(
                            f"[+{last_uptime_s:8.2f}s] #{bb.frames_recorded:<5d} menu={f['menu']['page_hex']} "
                            f"ext={f['ext_ui']['view_name']}:{f['ext_ui']['cursor_row']} "
                            f"FS={fs.get('hdf_style_name', fs.get('hdf_style','?'))}/L{fs.get('hdf_level',0)}/w{fs.get('wysiwyg_preview',0)} "
                            f"L0={l0.get('route_name','?')}:g{l0.get('grades',0)}/hdf{l0.get('last_hdf_us',0)}us/f{l0.get('frame_us',0)}us "
                            f"err={f['stock_err']['err_nz']} fl=+{len(f['flight_events'])} | {cpus}",
                            flush=True,
                        )
                    if args.duration > 0 and (time.monotonic() - t0) >= args.duration:
                        break
                    time.sleep(max(0.005, args.interval_ms / 1000.0))
            except KeyboardInterrupt:
                pass
            finally:
                bb.close()
            if not args.json:
                print(f"Blackbox stopped cleanly: {bb.summary()}")
            return EXIT_PASS
    except SuddenCameraDisconnectError as exc:
        print(f"SUDDEN DISCONNECT! Crash Autopsy: {exc.autopsy_md}", flush=True)
        post_wait = float(getattr(args, "post_reboot_wait", 0.0) or 0.0)
        if post_wait > 0:
            print(f"[post-reboot] Polling up to {post_wait:.0f}s for camera reboot forensics...", flush=True)
            deadline = time.monotonic() + post_wait
            while time.monotonic() < deadline:
                time.sleep(0.75)
                try:
                    with open_transport(mode=args.transport) as tp2:
                        cli2 = Client(tp2)
                        cli2.hello()
                        rm2 = ReadOnlyReader(cli2)
                        regs2 = rm2.debug.registers()
                        cntpct2 = int(regs2.get("CNTPCT_EL0", "0x0"), 16)
                        cntfrq2 = int(regs2.get("CNTFRQ_EL0", "0x16e3600"), 16) or 24_000_000
                        up2 = round(cntpct2 / cntfrq2, 3)
                        post = {
                            "reconnected_ts": round(time.time(), 4),
                            "pre_disconnect_uptime_s": last_uptime_s,
                            "post_reconnect_uptime_s": up2,
                            "confirmed_reboot": bool(up2 < last_uptime_s),
                            "build_id": hex(rm2.u32(ADDR_BUILD_ID)),
                            "stock_errors": decode_stock_errors(rm2),
                            "nf_ctrl": decode_nf_ctrl(rm2),
                            "flight": decode_flight_ring(rm2, cntfrq=cntfrq2),
                        }
                        p_post = out_dir / "post_reboot_forensics.json"
                        p_post.write_text(json.dumps(post, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                        if exc.autopsy_md and exc.autopsy_md.is_file():
                            with exc.autopsy_md.open("a", encoding="utf-8") as af:
                                af.write(
                                    f"\n## Post-Reboot Camera Forensics\n"
                                    f"- **Confirmed Hardware Reboot**: `{post['confirmed_reboot']}` "
                                    f"(uptime `{last_uptime_s}s` -> `{up2}s`)\n"
                                    f"- **Post-Boot Stock Errors**: `{post['stock_errors']}`\n"
                                    f"- **Post-Boot FXCRASH**: `{post['flight']['flight_priv']['has_crash_dump']}`\n"
                                    f"- **Full Forensics JSON**: `{p_post}`\n"
                                )
                        print(f"[post-reboot] Reconnected! confirmed_reboot={post['confirmed_reboot']} uptime={up2}s -> {p_post}", flush=True)
                        break
                except Exception:
                    continue
        return EXIT_CRASH_AUTOPSY
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED


def cmd_deploy_and_test(args: argparse.Namespace) -> int:
    """Full end-to-end SAPP transactional deploy -> wait for normal OS -> automated HIL suite."""
    out_dir = args.out_dir or (Path.cwd() / "z8_deploy_and_test_out")
    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = SappBridge(cli_path=args.sapp_cli, tty=args.tty)

    def _status(msg: str) -> None:
        if not args.json:
            print(f"[deploy] {msg}", flush=True)

    # 1. Wait for SAPP port (VID_1209&PID_0001)
    try:
        port = bridge.wait_for_sapp_port(timeout_s=args.wait_timeout, poll_s=0.5, status_cb=_status)
    except SappError as exc:
        rep = {"stage": "wait_sapp", "error": str(exc), "exit_code": EXIT_NOT_CONNECTED}
        _emit_json(rep) if args.json else print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED

    # 2. Execute transactional SAPP deploy (revert -> check --upload -> install)
    _status(f"SAPP detected on {port}; starting transactional deploy of {args.zplugin.name}...")
    try:
        sapp_receipt = bridge.deploy_zplugin_transactional(
            args.zplugin,
            tty=port,
            dry_run=args.dry_run_sapp,
            progress_cb=(lambda ev: _status(f"SAPP progress: {ev}")) if not args.json else None,
        )
    except SappSafetyError as exc:
        rep = {"stage": "sapp_safety_gate", "error": str(exc), "exit_code": EXIT_SAFETY_GATE}
        _emit_json(rep) if args.json else print(f"SAFETY GATE BLOCKED: {exc}", file=sys.stderr)
        return EXIT_SAFETY_GATE
    except SappError as exc:
        rep = {"stage": "sapp_deploy", "error": str(exc), "exit_code": EXIT_ASSERT_FAIL, "detail": exc.result}
        _emit_json(rep) if args.json else print(f"SAPP DEPLOY FAILED: {exc}", file=sys.stderr)
        return EXIT_ASSERT_FAIL

    (out_dir / "sapp_deploy_receipt.json").write_text(
        json.dumps(sapp_receipt, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    if args.dry_run_sapp:
        _emit_json(sapp_receipt) if args.json else _status("Dry-run SAPP check passed cleanly.")
        return EXIT_PASS

    # 3. Prompt user to power-cycle normally & auto-poll for VID_04B0 + FXP2
    _status("SAPP install verified! Turn Power OFF then ON normally (no chord) to boot new firmware...")
    deadline = time.monotonic() + args.wait_timeout
    booted = False
    while time.monotonic() < deadline:
        try:
            with open_transport(mode=args.transport) as tp:
                cli = Client(tp)
                cli.hello()
                booted = True
                break
        except Exception:
            time.sleep(0.75)
    if not booted:
        rep = {
            "stage": "wait_normal_os",
            "sapp_receipt": sapp_receipt,
            "error": f"Timed out after {args.wait_timeout}s waiting for Z8 normal OS (VID_04B0) + FXP2.",
            "exit_code": EXIT_NOT_CONNECTED,
        }
        _emit_json(rep) if args.json else print(rep["error"], file=sys.stderr)
        return EXIT_NOT_CONNECTED

    # 4. Run full automated build test suite
    _status("Normal OS + FXP2 online! Starting automated HIL build test suite...")
    rc, test_rep = run_autotest_suite(
        transport_mode=args.transport,
        suite=args.suite,
        actions_arg=args.actions,
        out_dir=out_dir,
        keep_test_shots=args.keep_test_shots,
        non_interactive=args.non_interactive,
        quiet_stdout=args.json,
    )
    test_rep["sapp_deploy"] = sapp_receipt
    _write_reports(test_rep, out_dir)
    if args.json:
        _emit_json(test_rep)
    return rc


def _format_blackbox_analysis_md(analysis: dict[str, Any]) -> str:
    diag = analysis.get("diagnosis") or {}
    l0 = analysis.get("layer0_stats") or {}
    dt = analysis.get("poll_dt_ms") or {}
    lines = [
        "# Nikon Z8 Blackbox Forensic Analysis",
        "",
        f"- **Source NDJSON**: `{analysis.get('file')}`",
        f"- **Build ID**: `{analysis.get('build_id')}` | **Frames**: `{analysis.get('frames_total')}` (`{analysis.get('active_grading_frames')}` active LiveView frames over `{analysis.get('active_window_s')}s`)",
        f"- **Uptime Span**: `{analysis.get('uptime_start_s')}s` -> `{analysis.get('uptime_end_s')}s` | **Host Poll Interval**: p50=`{dt.get('p50', 0)} ms`, avg=`{dt.get('avg', 0)} ms`, max=`{dt.get('max', 0)} ms`",
        f"- **Root-Cause Classification**: **`{diag.get('classification', '?')}`**",
        f"- **Diagnosis**: {diag.get('summary', '')}",
        "",
        "## Active-Window 3-Core RTOS Occupancy",
        "",
        "| Core | Idle % | Busy % | `prio <= 39` Busy % | Top Tasks (Symbol / PC / Prio) |",
        "|---|---:|---:|---:|---|",
    ]
    cpu_act = analysis.get("cpu_active_window") or {}
    for cname in ("CPU0", "CPU1", "CPU2"):
        c = cpu_act.get(cname) or {}
        top_s = ", ".join(
            f"`{t['symbol']}` (p{t['prio']}, {t['pct']}%)" for t in (c.get("top_tasks") or [])[:3]
        ) or "IDLE"
        lines.append(
            f"| `{cname}` | {c.get('idle_pct', 0):.1f}% | {c.get('busy_pct', 0):.1f}% | {c.get('prio_le39_busy_pct', 0):.1f}% | {top_s} |"
        )
    lines.extend([
        "",
        "## Active-Window Layer0 Timing Percentiles",
        "",
        "| Metric | Count | Min | p50 | Avg | p95 | Max |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ])
    for key, label in (
        ("last_hdf_us", "last_hdf_us (us)"),
        ("last_lut_us", "last_lut_us (us)"),
        ("last_grain_us", "last_grain_us (us)"),
        ("grade_us", "grade_us (us)"),
        ("frame_us", "frame_us (us)"),
        ("fps_hz", "fps_hz (Hz)"),
    ):
        st = l0.get(key) or {}
        lines.append(
            f"| `{label}` | {st.get('count', 0)} | {st.get('min', 0)} | {st.get('p50', 0)} | {st.get('avg', 0)} | {st.get('p95', 0)} | {st.get('max', 0)} |"
        )
    trans = analysis.get("transitions") or []
    if trans:
        lines.extend([
            "",
            f"## State Transitions (last {min(len(trans), 20)} of {len(trans)})",
            "",
            "| Frame | Uptime | Page | ExtUI | HDF / WYSIWYG | Layer0 Route (grades) |",
            "|---:|---:|---|---|---|---|",
        ])
        for tr in trans[-20:]:
            eu_s = f"{tr.get('ext_view')} (active={tr.get('ext_active')})"
            lines.append(
                f"| {tr.get('frame')} | {tr.get('uptime_s', 0):.2f}s | `{tr.get('page')}` | {eu_s} | {tr.get('hdf_style')}/L{tr.get('hdf_level')} w={tr.get('wysiwyg')} | {tr.get('l0_route')} ({tr.get('l0_grades')}) |"
            )
    return "\n".join(lines) + "\n"


def cmd_analyze_blackbox(args: argparse.Namespace) -> int:
    try:
        analysis = analyze_blackbox_recording(args.input_path, elf_path=args.elf)
    except Exception as exc:
        err = {"error": str(exc)}
        _emit_json(err) if args.json else print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_ASSERT_FAIL

    md_text = _format_blackbox_analysis_md(analysis)
    if args.write_md:
        args.write_md.parent.mkdir(parents=True, exist_ok=True)
        args.write_md.write_text(md_text, encoding="utf-8")

    if args.json:
        _emit_json(analysis)
    else:
        print(md_text, end="")
    return EXIT_PASS


def cmd_soak_preview(args: argparse.Namespace) -> int:
    """Continuous LiveView + HDF/Halation WYSIWYG soak with periodic AF and anti-starvation brake."""
    out_dir = args.out_dir or (Path.cwd() / f"z8_soak_preview_{time.strftime('%Y%m%d_%H%M%S')}")
    out_dir.mkdir(parents=True, exist_ok=True)
    starvation_brake_s = 8.0
    t_all = time.monotonic()

    def _log(msg: str) -> None:
        if not args.json:
            print(msg, flush=True)

    try:
        with open_transport(mode=args.transport, allow_control=True, allow_delete=False) as tp:
            cli = Client(tp)
            cli.hello()
            rm = ReadOnlyReader(cli)
            build_id_hex = hex(rm.u32(ADDR_BUILD_ID))
            has_hil = bool(cli.capabilities & NF_PTP_HIL_CAP_BIT)
            hil_mode = "mode2_hil_auto" if has_hil else "mode1_readonly_fallback"
            bb = BlackboxRecorder(cli, rm, out_dir)
            ctrl = NikonController(tp, blackbox=bb, allow_delete=False)
            hil = HilController(cli, rm, blackbox=bb)

            bak_ext: dict[str, Any] | None = None
            hil_applied = False
            af_cycles: list[dict[str, Any]] = []
            aborted_on_starvation = False
            abort_reason: str | None = None
            max_starvation_streak_s = 0.0
            started_lv = False

            try:
                # Release any stuck PC-Tethered LiveView (0xD1A2=1) so native mirrorless LCD/EVF
                # and physical Playback/MENU keys stay unlocked; only pulse Start/End if totally asleep.
                if ctrl.get_liveview_status() == 1:
                    _log("[soak] Releasing prior PC-Tethered LiveView (0x9202)...")
                    ctrl.end_liveview(step="soak_preview_init")
                ptrs = resolve_nf_ptrs(rm)
                snap0 = take_telemetry_snapshot(rm, ptrs, idx=0)
                l0_0 = snap0.get("layer0") or {}
                if not (l0_0.get("magic_ok") and l0_0.get("active_route") in (0, 3)):
                    _log("[soak] Waking native LiveView...")
                    lv_r = ctrl.start_liveview(step="soak_preview")
                    if lv_r.get("ok"):
                        started_lv = True
                        ctrl.end_liveview(step="soak_preview_wake_release")
                        started_lv = False

                # In Mode 2 HIL, apply requested HDF style/level/WYSIWYG atomically with guaranteed restore
                if has_hil:
                    bak_ext = hil.snapshot_ext_cfg_for_restore()
                    fs_b = bytearray.fromhex(bak_ext["filmsim_raw_64b"])
                    if len(fs_b) == 64:
                        fs_b[25] = int(args.hdf_level)
                        fs_b[29] = int(args.wysiwyg)
                        fs_b[30] = int(args.hdf_style)
                        hil.ext_cfg_apply(3, bytes(fs_b))
                        hil_applied = True
                        _log(
                            f"[soak] Mode 2 HIL applied HDF style={args.hdf_style} level={args.hdf_level} "
                            f"wysiwyg={args.wysiwyg} (auto-restored on exit)"
                        )
                else:
                    _log(
                        f"[soak] Mode 1 read-only ({build_id_hex}): observing current camera HDF/WYSIWYG state "
                        f"for {args.duration:.1f}s (abort_on_starvation={args.abort_on_starvation})"
                    )

                t0 = time.monotonic()
                next_af = t0 + args.af_interval if args.af_interval > 0 else float("inf")
                starvation_start_m: float | None = None
                interval_s = max(0.015, args.interval_ms / 1000.0)

                while True:
                    now = time.monotonic()
                    elapsed = now - t0
                    if elapsed >= args.duration:
                        break
                    frame = bb.sample(step_name="soak_preview", action_detail="soak_tick")

                    # Track continuous CPU1/CPU2 prio <= 39 occupancy (WTDG_C3 = prio 40 starvation precursor)
                    c_starving = any(
                        c.get("cpu") in ("CPU1", "CPU2")
                        and not c.get("idle")
                        and int(c.get("tcb_prio", 99)) <= 39
                        for c in (frame.get("rtos") or {}).get("cpus") or []
                    )
                    if c_starving:
                        if starvation_start_m is None:
                            starvation_start_m = now
                        streak = now - starvation_start_m
                        max_starvation_streak_s = max(max_starvation_streak_s, streak)
                        if args.abort_on_starvation and streak >= starvation_brake_s:
                            aborted_on_starvation = True
                            abort_reason = (
                                f"Emergency brake tripped after {streak:.1f}s continuous CPU1/CPU2 prio<=39 "
                                f"starvation (>= {starvation_brake_s:.0f}s threshold); stopping preview to prevent watchdog reboot."
                            )
                            _log(f"[soak] EMERGENCY BRAKE: {abort_reason}")
                            try:
                                ctrl.end_liveview(step="soak_preview_brake")
                            except Exception:
                                pass
                            break
                    else:
                        starvation_start_m = None

                    if now >= next_af:
                        af_idx = len(af_cycles) + 1
                        _log(f"[soak +{elapsed:5.1f}s] Driving AF cycle #{af_idx} ...")
                        af_cycles.append(ctrl.drive_af_cycle(step="soak_preview", action=f"soak_af_{af_idx}"))
                        next_af = time.monotonic() + args.af_interval

                    spent = time.monotonic() - now
                    rem = min(interval_s - spent, (t0 + args.duration) - time.monotonic())
                    if rem > 0.002:
                        time.sleep(rem)

                if started_lv and not aborted_on_starvation:
                    try:
                        ctrl.end_liveview(step="soak_preview_done")
                    except Exception:
                        pass
            finally:
                try:
                    if ctrl.get_liveview_status() == 1:
                        ctrl.end_liveview(step="soak_preview_cleanup")
                except Exception:
                    pass
                if bak_ext is not None:
                    try:
                        hil.restore_ext_cfg_snapshot(bak_ext)
                    except Exception:
                        pass
                bb.close()

            serr = decode_stock_errors(rm)
            fl = decode_flight_ring(rm)
            analysis = analyze_blackbox_recording(bb.ndjson_path, elf_path=args.elf)
            diag_cls = (analysis.get("diagnosis") or {}).get("classification", "UNKNOWN")
            ok = (
                not aborted_on_starvation
                and diag_cls == "HEALTHY_NO_FAULT"
                and not serr["err_nz"]
                and fl["watchdog"]["stalled_slots"] == 0
                and not fl["flight_priv"]["has_crash_dump"]
            )
            af_ms = sorted(float(r.get("elapsed_ms", 0.0)) for r in af_cycles if r.get("elapsed_ms") is not None)
            report = {
                "schema": "z8-hil-soak-preview/v1",
                "verdict": "PASS" if ok else ("ABORTED_STARVATION_BRAKE" if aborted_on_starvation else "FAIL"),
                "exit_code": EXIT_PASS if ok else EXIT_ASSERT_FAIL,
                "build_id": build_id_hex,
                "hil_mode": hil_mode,
                "hil_config_injected": hil_applied,
                "params": {
                    "duration_s": args.duration,
                    "interval_ms": args.interval_ms,
                    "af_interval_s": args.af_interval,
                    "hdf_style": args.hdf_style,
                    "hdf_level": args.hdf_level,
                    "wysiwyg": args.wysiwyg,
                    "abort_on_starvation": args.abort_on_starvation,
                },
                "elapsed_total_s": round(time.monotonic() - t_all, 3),
                "max_starvation_streak_s": round(max_starvation_streak_s, 2),
                "aborted_on_starvation": aborted_on_starvation,
                "abort_reason": abort_reason,
                "af_summary": {
                    "cycles": len(af_cycles),
                    "ok_count": sum(1 for r in af_cycles if r.get("ok")),
                    "p50_ms": round(af_ms[len(af_ms) // 2], 1) if af_ms else 0.0,
                    "max_ms": round(af_ms[-1], 1) if af_ms else 0.0,
                },
                "post_stock_errors": serr,
                "post_watchdog": fl["watchdog"],
                "blackbox": bb.summary(),
                "analysis": analysis,
            }
            p_json = out_dir / "soak_preview_report.json"
            p_md = out_dir / "soak_preview_report.md"
            p_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            md_hdr = (
                f"# Nikon Z8 Preview Soak Report (`{report['verdict']}`)\n\n"
                f"- **Build ID**: `{build_id_hex}` | **Mode**: `{hil_mode}` | **Elapsed**: `{report['elapsed_total_s']}s`\n"
                f"- **Max `prio<=39` Starvation Streak**: `{report['max_starvation_streak_s']}s` | **Emergency Brake**: `{aborted_on_starvation}`\n"
                f"- **AF Cycles**: `{report['af_summary']['ok_count']}/{report['af_summary']['cycles']}` "
                f"(p50=`{report['af_summary']['p50_ms']}ms`, max=`{report['af_summary']['max_ms']}ms`)\n\n---\n\n"
            )
            p_md.write_text(md_hdr + _format_blackbox_analysis_md(analysis), encoding="utf-8")
            if args.json:
                _emit_json(report)
            else:
                print(f"SOAK VERDICT: {report['verdict']} (diagnosis={diag_cls}) | Report: {p_md}", flush=True)
            return report["exit_code"]
    except SuddenCameraDisconnectError as exc:
        print(f"SUDDEN DISCONNECT DURING SOAK! Crash Autopsy: {exc.autopsy_md}", file=sys.stderr)
        return EXIT_CRASH_AUTOPSY
    except Exception as exc:
        err = {"error": str(exc)}
        _emit_json(err) if args.json else print(f"ERROR: {exc}", file=sys.stderr)
        return EXIT_NOT_CONNECTED


def cmd_interactive_menu(args: argparse.Namespace) -> int:
    selected = set(SUITES["daily-ops-full"])
    while True:
        print("\n" + "=" * 76)
        print("  NIKON Z8 AUTOMATED BUILD-TEST INTERACTIVE MENU (feat/automated-build-test)")
        print("=" * 76)
        for a in ACTION_CATALOG:
            mark = "[x]" if a["index"] in selected else "[ ]"
            tag = "RW" if a["mutating"] else "RO"
            print(f"  {mark} {a['index']:2d}. ({tag}) {a['title']}")
        print("-" * 76)
        print("  Presets: [A] daily-ops-full | [V] v67-stabperf-gate | [Q] quick-build-gate | [E] ext-features-focus | [R] readonly-smoke")
        print("  Toggle : enter numbers (e.g. '4,7,12') | [GO] Run Selected | [X] Exit")
        choice = input("Select > ").strip().lower()
        if choice in ("x", "quit", "exit"):
            return EXIT_PASS
        if choice == "a":
            selected = set(SUITES["daily-ops-full"])
        elif choice == "v":
            selected = set(SUITES["v67-stabperf-gate"])
        elif choice == "q":
            selected = set(SUITES["quick-build-gate"])
        elif choice == "e":
            selected = set(SUITES["ext-features-focus"])
        elif choice == "r":
            selected = set(SUITES["readonly-smoke"])
        elif choice in ("go", "run", ""):
            order = sorted(selected)
            if 13 not in order:
                order.append(13)
            out_dir = args.out_dir or (Path.cwd() / f"z8_autotest_{time.strftime('%Y%m%d_%H%M%S')}")
            rc, _rep = run_autotest_suite(
                transport_mode=args.transport,
                suite=None,
                actions_arg=",".join(str(i) for i in order),
                out_dir=out_dir,
                keep_test_shots=args.keep_test_shots,
                non_interactive=False,
            )
            return rc
        else:
            for tok in choice.replace(" ", ",").split(","):
                if tok.isdigit():
                    n = int(tok)
                    if 1 <= n <= len(ACTION_CATALOG):
                        if n in selected:
                            selected.remove(n)
                        else:
                            selected.add(n)


def main() -> int:
    ap = argparse.ArgumentParser(description="Nikon Z8 Automated HIL Build-Test, Blackbox & SAPP Orchestrator")
    ap.add_argument("--transport", choices=("auto", "usb", "wpd-bridge"), default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_la = sub.add_parser("list-actions", help="List all 13 sequential build-test actions and preset suites")
    p_la.add_argument("--json", action="store_true")

    p_cap = sub.add_parser("capabilities", help="Probe connected Z8 Build ID, HIL mode (1 vs 2), and SAPP CLI/ports")
    p_cap.add_argument("--json", action="store_true")

    p_sp = sub.add_parser("sapp-status", help="Read-only probe of connected SAPP service port (VID_1209&PID_0001)")
    p_sp.add_argument("--sapp-cli", type=Path, default=None)
    p_sp.add_argument("--tty", type=str, default=None)
    p_sp.add_argument("--json", action="store_true")

    p_ie = sub.add_parser("inspect-ext-menu", help="4-layer read-only localization & CRC-32 audit of Z8 Extensions (0x05D5)")
    p_ie.add_argument("--grab-screen", action="store_true")
    p_ie.add_argument("--out-dir", type=Path, default=None)
    p_ie.add_argument("--json", action="store_true")

    p_em = sub.add_parser("ext-menu-test", help="Run Z8 Extensions 7-view / 52-row test (Mode 2 zero-button HIL or Mode 1 reactive)")
    p_em.add_argument("--mode", choices=("auto", "hil", "reactive"), default="auto")
    p_em.add_argument("--duration", type=float, default=15.0)
    p_em.add_argument("--non-interactive", action="store_true")
    p_em.add_argument("--out-dir", type=Path, default=None)
    p_em.add_argument("--json", action="store_true")

    p_bb = sub.add_parser("blackbox-watch", help="Run standalone 25 Hz fsync blackbox flight recorder with 300 ms pre-crash dump")
    p_bb.add_argument("--duration", type=float, default=0.0, help="Seconds to record (0 = until Ctrl+C or crash)")
    p_bb.add_argument("--interval-ms", type=float, default=40.0)
    p_bb.add_argument("--post-reboot-wait", type=float, default=20.0, help="Seconds to poll for camera reboot forensics after sudden disconnect (0 = disable)")
    p_bb.add_argument("--out-dir", type=Path, default=None)
    p_bb.add_argument("--json", action="store_true")

    p_ab = sub.add_parser("analyze-blackbox", help="Offline forensic analyzer for blackbox_flight.ndjson (CPU occupancy, Layer0 percentiles, root-cause)")
    p_ab.add_argument("--in", dest="input_path", type=Path, required=True, help="Path to blackbox_flight.ndjson or run directory")
    p_ab.add_argument("--elf", type=Path, default=None, help="Optional local firmware ELF for automatic PC symbol resolution")
    p_ab.add_argument("--write-md", type=Path, default=None, help="Optional path to save formatted Markdown analysis report")
    p_ab.add_argument("--json", action="store_true")

    p_sk = sub.add_parser("soak-preview", help="Continuous LiveView + HDF/Halation WYSIWYG soak with periodic AF and anti-starvation brake")
    p_sk.add_argument("--duration", type=float, default=45.0, help="Soak duration in seconds")
    p_sk.add_argument("--interval-ms", type=float, default=40.0, help="Target blackbox sampling period in milliseconds")
    p_sk.add_argument("--af-interval", type=float, default=5.0, help="Seconds between AF drives (0 = disable)")
    p_sk.add_argument("--hdf-style", type=int, default=3, choices=(0, 1, 2, 3, 4), help="HDF style (Mode 2 HIL; 3=RedHalation)")
    p_sk.add_argument("--hdf-level", type=int, default=2, choices=(0, 1, 2, 3), help="HDF level (Mode 2 HIL; 2=Medium)")
    p_sk.add_argument("--wysiwyg", type=int, default=1, choices=(0, 1), help="WYSIWYG live preview (Mode 2 HIL; 1=ON)")
    p_sk.add_argument("--abort-on-starvation", action=argparse.BooleanOptionalAction, default=True, help="Trip emergency brake after >=8s continuous prio<=39 CPU starvation")
    p_sk.add_argument("--elf", type=Path, default=None, help="Optional local firmware ELF for post-soak symbol resolution")
    p_sk.add_argument("--out-dir", type=Path, default=None)
    p_sk.add_argument("--json", action="store_true")

    p_run = sub.add_parser("run", help="Run a preset build-test suite or custom ordered list of actions")
    p_run.add_argument("--suite", choices=tuple(SUITES.keys()), default="daily-ops-full")
    p_run.add_argument("--actions", type=str, default=None, help="Comma-separated action numbers or IDs (e.g. 1,2,4,7,13)")
    p_run.add_argument("--out-dir", type=Path, default=None)
    p_run.add_argument("--screen-mode", choices=("fast", "full"), default="fast")
    p_run.add_argument("--keep-test-shots", action="store_true", help="Keep captured test media on card instead of auto-deleting")
    p_run.add_argument("--non-interactive", action="store_true")
    p_run.add_argument("--json", action="store_true")

    p_mn = sub.add_parser("menu", help="Interactive numbered checklist menu to select and run camera operations in order")
    p_mn.add_argument("--out-dir", type=Path, default=None)
    p_mn.add_argument("--keep-test-shots", action="store_true")

    p_dt = sub.add_parser("deploy-and-test", help="End-to-end SAPP transactional flash + auto-boot detect + HIL build test")
    p_dt.add_argument("--zplugin", type=Path, required=True)
    p_dt.add_argument("--suite", choices=tuple(SUITES.keys()), default="daily-ops-full")
    p_dt.add_argument("--actions", type=str, default=None)
    p_dt.add_argument("--sapp-cli", type=Path, default=None)
    p_dt.add_argument("--tty", type=str, default=None)
    p_dt.add_argument("--dry-run-sapp", action="store_true")
    p_dt.add_argument("--wait-timeout", type=float, default=180.0)
    p_dt.add_argument("--keep-test-shots", action="store_true")
    p_dt.add_argument("--non-interactive", action="store_true")
    p_dt.add_argument("--out-dir", type=Path, default=None)
    p_dt.add_argument("--json", action="store_true")

    args = ap.parse_args()

    if args.cmd == "list-actions":
        return cmd_list_actions(args)
    if args.cmd == "capabilities":
        return cmd_capabilities(args)
    if args.cmd == "sapp-status":
        return cmd_sapp_status(args)
    if args.cmd == "inspect-ext-menu":
        return cmd_inspect_ext_menu(args)
    if args.cmd == "ext-menu-test":
        return cmd_ext_menu_test(args)
    if args.cmd == "blackbox-watch":
        return cmd_blackbox_watch(args)
    if args.cmd == "analyze-blackbox":
        return cmd_analyze_blackbox(args)
    if args.cmd == "soak-preview":
        return cmd_soak_preview(args)
    if args.cmd == "menu":
        return cmd_interactive_menu(args)
    if args.cmd == "deploy-and-test":
        return cmd_deploy_and_test(args)
    if args.cmd == "run":
        out_dir = args.out_dir or (Path.cwd() / f"z8_autotest_{time.strftime('%Y%m%d_%H%M%S')}")
        rc, rep = run_autotest_suite(
            transport_mode=args.transport,
            suite=None if args.actions else args.suite,
            actions_arg=args.actions,
            out_dir=out_dir,
            keep_test_shots=args.keep_test_shots,
            non_interactive=args.non_interactive,
            screen_mode=args.screen_mode,
            quiet_stdout=args.json,
        )
        if args.json:
            _emit_json(rep)
        return rc
    return EXIT_PASS


if __name__ == "__main__":
    raise SystemExit(main())
