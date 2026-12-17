#!/usr/bin/env python3
"""Offline Contract, SAPP Bridge, ExtMenu 4-Layer CRC-32, Blackbox Anti-Crash & Host C ASan Tests."""
from __future__ import annotations

import json
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ptp_client import BackendError, PtpError  # noqa: E402
from ptp_contract import validate_transfer  # noqa: E402
from z8_blackbox import (  # noqa: E402
    ADDR_MENU_STACK,
    ADDR_PER_CPU_TBL,
    BlackboxRecorder,
    HIL_FAST_DIAG_BYTES,
    HIL_FAST_DIAG_MAGIC,
    HIL_PANIC_MAGIC,
    NF_PTP_HIL_CAP_BIT,
    SuddenCameraDisconnectError,
    analyze_blackbox_recording,
    decode_fast_diag_packet,
    sample_readonly_fast,
)
from z8_ext_menu import (  # noqa: E402
    ADDR_PORTRAIT_GATE_VA,
    ADDR_SLOTS_LIMIT_VA,
    ADDR_TEXT_RECORD_TABLE,
    EXT_CFG_HEAD_BYTES,
    EXT_MENU_SCHEMA,
    HIL_CFG_APPLY_C64_LIM,
    HIL_CFG_APPLY_FILMSIM,
    HIL_CFG_APPLY_LIVE,
    HIL_CFG_APPLY_LUT,
    HIL_CFG_APPLY_PORTRAIT,
    HIL_CFG_APPLY_PREF_DRV,
    HIL_CFG_APPLY_SQ_MODE,
    HIL_CFG_REQ_ACTION,
    HilController,
    MAGIC_EXT_CFG,
    MAGIC_EXT_UI,
    MAGIC_FLP1,
    MAGIC_ZFR1,
    MAGIC_ZFS1,
    MAGIC_ZLT1,
    MAGIC_ZPT1,
    MAGIC_ZSC1,
    MAGIC_ZSL1,
    MAGIC_ZSQ1,
    OFF_FS_CFG,
    OFF_LP_GEN,
    OFF_LP_PB_KEY,
    OFF_LP_REQ,
    OFF_LUT_CFG,
    OFF_PT_CFG,
    OFF_REC_TBL,
    OFF_SC_DRV,
    OFF_SC_SEL,
    OFF_SQ_CFG,
    TEXT_SLOT_BASE,
    Z8_NF_ACT_XM6_DIAG,
    crc32_ieee,
    decode_ext_ui_ctx,
    match_live_widgets_to_schema,
    parse_ext_cfg_bytes,
    read_live_widget_strings,
    total_schema_rows,
    validate_flp1_cfg_crc32,
)
from z8_livedebug import (  # noqa: E402
    ADDR_NF_CTRL,
    ADDR_SQ_STATE,
    MAGIC_CTRL,
    V71R7_DRAM_FLIGHT_HEAD_VA,
    V71R7_DRAM_FLIGHT_PRIV_VA,
    V71R7_DRAM_FLIGHT_RING_VA,
    V71R7_DRAM_WATCHDOG_VA,
)
from z8_ptp_control import (  # noqa: E402
    CameraStateGuard,
    DT_UINT16,
    NikonController,
    OP_DELETE_OBJECT,
    OP_GET_DEVICE_PROP_DESC,
    OP_GET_DEVICE_PROP_VALUE,
    OP_GET_OBJECT_HANDLES,
    OP_GET_STORAGE_IDS,
    OP_NIKON_DEVICE_READY,
    OP_SET_DEVICE_PROP_VALUE,
    PROP_EXPOSURE_INDEX,
    PROP_WHITE_BALANCE,
)
from z8_sapp_bridge import (  # noqa: E402
    SappBridge,
    SappSafetyError,
    parse_sapp_output,
)


def _build_std_cfg_block(magic: int, size: int, seq: int = 7, payload_at_16: bytes = b"") -> bytes:
    buf = bytearray(size)
    struct.pack_into("<IHHII", buf, 0, magic, 1, size, seq, 0)
    buf[16 : 16 + len(payload_at_16)] = payload_at_16
    crc = crc32_ieee(bytes(buf))
    struct.pack_into("<I", buf, 12, crc)
    return bytes(buf)


def _build_hfd1_packet(
    *,
    more_pending: int = 0,
    cntpct: int = 240_000_000,
    cntfrq: int = 24_000_000,
    flight_head: int = 0,
    flight_records: list[tuple[int, int, int, int, int, int, int]] | None = None,
    stream_head: int = 0,
    hb0_busy_age_ms: float | None = None,
    cpu0_tcb: int = 0xA0498F148,
    cpu0_entry: int = 0x401E2D7C,
    panic_elr: int = 0,
    ext_view: int = 2,
    ext_cur: int = 6,
) -> bytes:
    buf = bytearray(HIL_FAST_DIAG_BYTES)
    struct.pack_into(
        "<4sHHQIIIIHHHBBBBBBBBHIIII",
        buf, 0,
        HIL_FAST_DIAG_MAGIC, 1, more_pending, cntpct, cntfrq,
        0x00000004, 0, 0, 0x05D5, ext_cur, 14, 2,
        1, ext_view, ext_cur, 14, 8, 0, 0,
        0, 0, 0, 0, 0xF9F57925,
    )
    struct.pack_into("<QQIIBBBBI", buf, 64, cpu0_tcb, cpu0_entry, 1, 0, 1, 30, 0, 0, 0)
    if panic_elr:
        struct.pack_into("<II7Q", buf, 160, HIL_PANIC_MAGIC, 0x00010004, 0x96000004, panic_elr, 0xDEAD, 0x3C5, 0xA100, 0x4020, cntpct)
    if hb0_busy_age_ms is not None:
        prog_tick = cntpct - int(hb0_busy_age_ms * (cntfrq / 1000.0))
        enter_tick = (1 << 63) | prog_tick
        struct.pack_into("<4I2Q", buf, 224, 3, 42, 3, 0, enter_tick, prog_tick)
    recs = flight_records or []
    struct.pack_into("<QIBBH", buf, 592, flight_head, stream_head, len(recs), 0, 0)
    for idx, (tick, ev, cf, seq, a, b, c) in enumerate(recs[:8]):
        struct.pack_into("<QHHIIIII", buf, 608 + idx * 32, tick, ev, cf, seq, a, b, c, 0)
    return bytes(buf)


class _FakeDramReader:
    """In-memory EXPEED 7 DRAM stub supporting odd-aligned byte reads."""

    def __init__(self) -> None:
        self.mem: dict[int, bytearray] = {}

    def put(self, addr: int, data: bytes) -> None:
        self.mem[addr] = bytearray(data)

    def read(self, addr: int, length: int) -> bytes:
        out = bytearray(length)
        for base, blob in self.mem.items():
            end = base + len(blob)
            ov_s = max(addr, base)
            ov_e = min(addr + length, end)
            if ov_s < ov_e:
                out[ov_s - addr : ov_e - addr] = blob[ov_s - base : ov_e - base]
        return bytes(out)

    def u32(self, addr: int) -> int:
        return struct.unpack("<I", self.read(addr, 4))[0]

    def u64(self, addr: int) -> int:
        return struct.unpack("<Q", self.read(addr, 8))[0]


class _FakePtpTransport:
    def __init__(self, props: dict[int, int], handles: list[int]) -> None:
        self.props = dict(props)
        self.handles = list(handles)
        self.set_log: list[tuple[int, int]] = []
        self.deleted_log: list[int] = []

    def command_nodata(self, opcode: int, params: tuple[int, ...] = ()) -> None:
        validate_transfer(opcode, params, None, 0, allow_control=True, allow_delete=True)
        if opcode == OP_NIKON_DEVICE_READY:
            return
        if opcode == OP_DELETE_OBJECT:
            h = params[0]
            self.deleted_log.append(h)
            if h in self.handles:
                self.handles.remove(h)
            return

    def read(self, opcode: int, params: tuple[int, ...] = (), maximum: int = 4096) -> bytes:
        validate_transfer(opcode, params, None, maximum, allow_control=True, allow_delete=True)
        if opcode == OP_GET_STORAGE_IDS:
            return struct.pack("<II", 1, 0x10001)
        if opcode == OP_GET_OBJECT_HANDLES:
            return struct.pack(f"<I{len(self.handles)}I", len(self.handles), *self.handles)
        if opcode == OP_GET_DEVICE_PROP_DESC:
            code = params[0]
            cur = self.props[code]
            return struct.pack("<HHBHHBH3H", code, DT_UINT16, 1, 100, cur, 2, 3, 64, 100, 400)
        if opcode == OP_GET_DEVICE_PROP_VALUE:
            return struct.pack("<H", self.props[params[0]])
        return b""

    def write(self, opcode: int, params: tuple[int, ...], payload: bytes) -> None:
        validate_transfer(opcode, params, payload, 0, allow_control=True, allow_delete=True)
        if opcode == OP_SET_DEVICE_PROP_VALUE:
            code = params[0]
            val = struct.unpack("<H", payload)[0]
            self.props[code] = val
            self.set_log.append((code, val))


class TestPtpSafetyAndRollback(unittest.TestCase):
    def test_format_store_permanently_forbidden(self) -> None:
        with self.assertRaises(ValueError):
            validate_transfer(0x100F, (0x10001, 0), None, 0, allow_control=True, allow_delete=True)
        with self.assertRaises(ValueError):
            validate_transfer(0x100B, (1, 0), None, 0, allow_control=True, allow_delete=False)
        self.assertEqual(
            validate_transfer(0x100B, (1, 0), None, 0, allow_control=True, allow_delete=True),
            (1, 0),
        )

    def test_delete_guard_blocks_preexisting_handles_and_allows_created(self) -> None:
        tp = _FakePtpTransport({PROP_EXPOSURE_INDEX: 100}, handles=[0x1001, 0x1002])
        ctrl = NikonController(tp, allow_delete=True)
        ctrl.snapshot_initial_handles()

        # Pre-existing handle MUST be physically blocked
        with self.assertRaises(PermissionError):
            ctrl.delete_created_object(0x1001)
        # Unknown handle not in _created_handles MUST be blocked
        with self.assertRaises(PermissionError):
            ctrl.delete_created_object(0x9999)

        # Simulate handle created during current test run
        tp.handles.append(0x2001)
        ctrl._created_handles.add(0x2001)
        res = ctrl.delete_created_object(0x2001)
        self.assertTrue(res["deleted"])
        self.assertEqual(tp.deleted_log, [0x2001])
        self.assertEqual(tp.handles, [0x1001, 0x1002])

    def test_camera_state_guard_lifo_rollback_on_exception(self) -> None:
        tp = _FakePtpTransport({PROP_EXPOSURE_INDEX: 64, PROP_WHITE_BALANCE: 2}, handles=[0x1001])
        ctrl = NikonController(tp, allow_delete=True)
        custom_order: list[str] = []
        guard = CameraStateGuard(ctrl, [PROP_EXPOSURE_INDEX, PROP_WHITE_BALANCE])

        with self.assertRaises(RuntimeError):
            with guard:
                guard.add_rollback("r1", lambda: custom_order.append("r1"))
                guard.add_rollback("r2", lambda: custom_order.append("r2"))
                ctrl.set_prop_value(PROP_EXPOSURE_INDEX, 400)
                ctrl.set_prop_value(PROP_WHITE_BALANCE, 4)
                raise RuntimeError("boom mid-test")

        # Custom rollbacks & PTP props restored in strict LIFO order
        self.assertEqual(custom_order, ["r2", "r1"])
        self.assertEqual(tp.props[PROP_EXPOSURE_INDEX], 64)
        self.assertEqual(tp.props[PROP_WHITE_BALANCE], 2)
        self.assertTrue(all(r["ok"] for r in guard.restore_report))


class TestSappBridge(unittest.TestCase):
    def test_forbidden_raw_commands_blocked(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            fake_cli = Path(td) / "sapp"
            fake_cli.write_text("#!/bin/sh\n", encoding="utf-8")
            bridge = SappBridge(cli_path=fake_cli, tty="COM9")
            for bad in ("nor-erase", "nor-program", "mem-write", "nand-write", "raw"):
                with self.assertRaises(SappSafetyError):
                    bridge.run_cmd(bad)

    def test_dev_extract_rejected_and_transactional_revert_check_install(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            fake_cli = Path(td) / "sapp"
            fake_cli.write_text("#!/bin/sh\n", encoding="utf-8")
            zpl = Path(td) / "test.zplugin"
            zpl.write_bytes(b"ZPLUGIN\x00" + b"\x00" * 120)

            # 1. dev_extract == True must be refused
            def runner_dev_extract(argv, **_kw):
                return subprocess.CompletedProcess(
                    argv, 0,
                    stdout=json.dumps({"model": "Z8", "dev_extract": True}),
                    stderr="",
                )

            b_bad = SappBridge(cli_path=fake_cli, tty="COM9", runner=runner_dev_extract)
            with self.assertRaises(SappSafetyError):
                b_bad.deploy_zplugin_transactional(zpl)

            # 2. Full occupied-archive flow: hello -> history(present) -> revert -> check -> install -> history(active)
            calls: list[str] = []
            hist_calls = [0]

            def runner_ok(argv, **_kw):
                cmd = argv[3]
                calls.append(cmd)
                if cmd == "hello":
                    out = {"model": "Z8", "build": "prod-1", "dev_extract": False}
                    err = ""
                elif cmd == "history":
                    hist_calls[0] += 1
                    out = {"archive": "present" if hist_calls[0] == 1 else "active"}
                    err = ""
                elif cmd == "revert":
                    out = {"result": "OK", "text": "DONE PLUGIN REVERT stock"}
                    err = '{"stage":"revert","pct":100}\n'
                elif cmd == "check":
                    out = {"result": "OK", "text": "DONE PLUGIN CHECK", "staging": {"name": "test.zplugin"}}
                    err = '{"stage":"upload","pct":100}\n'
                elif cmd == "install":
                    out = {"result": "OK", "text": "DONE PLUGIN active"}
                    err = '{"stage":"install","pct":50}\n{"stage":"install","pct":100}\n'
                else:
                    out, err = {}, ""
                return subprocess.CompletedProcess(argv, 0, stdout=json.dumps(out), stderr=err)

            progress_seen: list[dict[str, Any]] = []
            b_ok = SappBridge(cli_path=fake_cli, tty="COM9", runner=runner_ok)
            receipt = b_ok.deploy_zplugin_transactional(zpl, progress_cb=progress_seen.append)
            self.assertEqual(calls, ["hello", "history", "revert", "check", "install", "history"])
            self.assertTrue(receipt["reverted"])
            self.assertTrue(receipt["checked"])
            self.assertTrue(receipt["installed"])
            self.assertEqual(receipt["history_before"], "present")
            self.assertEqual(receipt["history_after"], "active")
            self.assertEqual(len(progress_seen), 4)

    def test_parse_sapp_output_dual_stream(self) -> None:
        parsed = parse_sapp_output('{"result":"OK"}\n', '{"pct":25}\nplain warn\n{"pct":100}\n')
        self.assertEqual(parsed["stdout"]["result"], "OK")
        self.assertEqual(len(parsed["progress_events"]), 2)
        self.assertEqual(parsed["stderr_text_lines"], ["plain warn"])


class TestExtMenu4LayerAndCrc32(unittest.TestCase):
    def test_schema_7_views_and_odd_address_utf16_localization(self) -> None:
        self.assertEqual(len(EXT_MENU_SCHEMA), 7)
        self.assertGreaterEqual(total_schema_rows(), 52)

        rm = _FakeDramReader()
        page_va = 0xA10000100
        ui_va = 0xA10000400

        # Page scroll_top = 4, rel_offset = 2 => exact cursor_row = 6 (HDF Style in VIEW_FILMSIM)
        page_buf = bytearray(0x60)
        struct.pack_into("<H", page_buf, 0x32, 4)
        struct.pack_into("<H", page_buf, 0x58, 2)
        rm.put(page_va, bytes(page_buf))

        ui_buf = bytearray(72)
        struct.pack_into("<I", ui_buf, 0, MAGIC_EXT_UI)
        struct.pack_into("<Q", ui_buf, 8, page_va)
        struct.pack_into("<7I", ui_buf, 16, 1, 9, 9, 2, 8, 1, 0)  # active=1, view=2(FILMSIM), lang=8(zh-CN)
        struct.pack_into("<4I", ui_buf, 56, 0, 0, 14, 0x1234)
        rm.put(ui_va, bytes(ui_buf))

        # Populate live widget table at 0xA032BD4A8 + 24*(0xFC + slot) using ODD-ALIGNED buffer addresses!
        tbl = bytearray(24 * 15)
        for spec in EXT_MENU_SCHEMA[2]["rows"]:
            slot = spec["row"]
            odd_va = 0xA032C893F + slot * 0x100  # Deliberately odd-aligned!
            text_u16 = (spec["labels"]["zh-CN"] + ": 红晕·电影\x00").encode("utf-16-le")
            rm.put(odd_va, text_u16)
            struct.pack_into("<Q", tbl, slot * 24 + 8, odd_va)
        badge_va = 0xA032CB001
        rm.put(badge_va, "纯净模式 (A卡)\x00".encode("utf-16-le"))
        struct.pack_into("<Q", tbl, 14 * 24 + 8, badge_va)
        rm.put(ADDR_TEXT_RECORD_TABLE + 24 * TEXT_SLOT_BASE, bytes(tbl))

        ext_ui = decode_ext_ui_ctx(rm, ui_va)
        self.assertTrue(ext_ui["active"])
        self.assertEqual(ext_ui["view"], 2)
        self.assertEqual(ext_ui["cursor_row"], 6)
        self.assertEqual(ext_ui["cursor_item_id"], "hdf_style")

        widgets = read_live_widget_strings(rm)
        self.assertTrue(widgets["rows"][6]["odd_aligned"])
        self.assertEqual(widgets["header_badge"], "纯净模式 (A卡)")
        match = match_live_widgets_to_schema(ext_ui, widgets)
        self.assertTrue(match["all_matched"])
        self.assertEqual(match["matched"], 14)

    def test_ext_cfg_1152b_crc32_valid_and_tamper_detection(self) -> None:
        raw = bytearray(EXT_CFG_HEAD_BYTES)
        struct.pack_into("<II", raw, 0, MAGIC_EXT_CFG, 1)
        struct.pack_into("<5B", raw, OFF_LP_REQ, 1, 0, 1, 0, 0)
        struct.pack_into("<Q", raw, OFF_LP_GEN, 99)

        fs_payload = bytearray(48)
        fs_payload[0] = 1   # film_style=Zf
        fs_payload[1] = 3   # intensity
        fs_payload[9] = 2   # hdf_level=Medium
        fs_payload[14] = 4  # hdf_style=HalationAura
        rec_payload = bytearray(760)
        rec_payload[0] = 1  # Slot 0 bound!
        rec_payload[6] = 4  # HalationAura

        raw[OFF_FS_CFG : OFF_FS_CFG + 64] = _build_std_cfg_block(MAGIC_ZFS1, 64, 3, bytes(fs_payload))
        raw[OFF_REC_TBL : OFF_REC_TBL + 776] = _build_std_cfg_block(MAGIC_ZFR1, 776, 4, bytes(rec_payload))
        raw[OFF_LUT_CFG : OFF_LUT_CFG + 32] = _build_std_cfg_block(MAGIC_ZLT1, 32, 5, bytes([1, 1, 1, 0]))
        raw[OFF_SC_DRV : OFF_SC_DRV + 32] = _build_std_cfg_block(MAGIC_ZSC1, 32, 6, bytes([1]))
        raw[OFF_SC_SEL : OFF_SC_SEL + 64] = _build_std_cfg_block(MAGIC_ZSL1, 64, 7, bytes([0]))
        raw[OFF_PT_CFG : OFF_PT_CFG + 32] = _build_std_cfg_block(MAGIC_ZPT1, 32, 8, bytes([1]))
        raw[OFF_SQ_CFG : OFF_SQ_CFG + 32] = _build_std_cfg_block(MAGIC_ZSQ1, 32, 9, bytes([1, 2, 1]))

        parsed = parse_ext_cfg_bytes(bytes(raw))
        self.assertTrue(parsed["all_crc_valid"])
        self.assertEqual(parsed["crc_valid_count"], 7)
        self.assertEqual(parsed["crc_corrupted"], [])
        self.assertEqual(parsed["filmsim"]["hdf_style_name"], "HalationAura")
        self.assertEqual(parsed["flmrec"]["bound_count"], 1)

        # Flip 1 byte in fs_cfg and verify CRC-32 tamper detection catches it!
        tampered = bytearray(raw)
        tampered[OFF_FS_CFG + 25] ^= 0x01
        parsed_bad = parse_ext_cfg_bytes(bytes(tampered))
        self.assertFalse(parsed_bad["all_crc_valid"])
        self.assertIn("fs_cfg", parsed_bad["crc_corrupted"])

        # Also check 64 B FLP1 CRC-32 helper
        flp = bytearray(64)
        struct.pack_into("<4I", flp, 0, MAGIC_FLP1, 1, 0x00080311, 64)
        struct.pack_into("<I", flp, 60, crc32_ieee(bytes(flp[:60])))
        self.assertTrue(validate_flp1_cfg_crc32(bytes(flp))["valid"])
        flp[24] ^= 1
        self.assertFalse(validate_flp1_cfg_crc32(bytes(flp))["valid"])

    def test_hil_key_inject_16b_and_spi_idle_rpc_7view_sweep(self) -> None:
        rm = _FakeDramReader()
        ext_cfg_va = 0xA10D35280
        ext_ui_va = 0xA10D56EB0

        # Seed valid Z8NfControlState @ ADDR_NF_CTRL
        ctrl_buf = bytearray(112)
        struct.pack_into("<I", ctrl_buf, 0x00, MAGIC_CTRL)
        struct.pack_into("<I", ctrl_buf, 0x04, 2)       # boot_phase=ACTIVE
        struct.pack_into("<I", ctrl_buf, 0x10, 0x3F)    # enabled_mask
        struct.pack_into("<I", ctrl_buf, 0x14, 1)       # drive A
        struct.pack_into("<I", ctrl_buf, 0x18, 0)       # preferred_drive=0
        struct.pack_into("<I", ctrl_buf, 0x1C, 64)      # c64_limit=64
        struct.pack_into("<I", ctrl_buf, 0x30, 0)       # portrait_on=0
        struct.pack_into("<Q", ctrl_buf, 0x50, ext_cfg_va)
        struct.pack_into("<Q", ctrl_buf, 0x58, ext_ui_va)

        # Seed valid ExtCfgCtx (7/7 CRC valid)
        cfg_raw = bytearray(EXT_CFG_HEAD_BYTES)
        struct.pack_into("<II", cfg_raw, 0, MAGIC_EXT_CFG, 1)
        struct.pack_into("<5B", cfg_raw, OFF_LP_REQ, 0, 0, 9, 0, 0)
        struct.pack_into("<Q", cfg_raw, OFF_LP_GEN, 1)
        cfg_raw[OFF_FS_CFG : OFF_FS_CFG + 64] = _build_std_cfg_block(MAGIC_ZFS1, 64, 1, bytes([1, 3]))
        cfg_raw[OFF_REC_TBL : OFF_REC_TBL + 776] = _build_std_cfg_block(MAGIC_ZFR1, 776, 1)
        cfg_raw[OFF_LUT_CFG : OFF_LUT_CFG + 32] = _build_std_cfg_block(MAGIC_ZLT1, 32, 1, bytes([1, 1, 1, 0]))
        cfg_raw[OFF_SC_DRV : OFF_SC_DRV + 32] = _build_std_cfg_block(MAGIC_ZSC1, 32, 1, bytes([0]))
        cfg_raw[OFF_SC_SEL : OFF_SC_SEL + 64] = _build_std_cfg_block(MAGIC_ZSL1, 64, 1, bytes([0]))
        cfg_raw[OFF_PT_CFG : OFF_PT_CFG + 32] = _build_std_cfg_block(MAGIC_ZPT1, 32, 1, bytes([0]))
        cfg_raw[OFF_SQ_CFG : OFF_SQ_CFG + 32] = _build_std_cfg_block(MAGIC_ZSQ1, 32, 1, bytes([1, 0, 0]))

        # Seed Z8SqRuntimeState @ ADDR_SQ_STATE (magic = 'ZSQ1')
        sq_rt = bytearray(208)
        struct.pack_into("<I", sq_rt, 0, MAGIC_ZSQ1)

        def _sync_mem() -> None:
            rm.put(ADDR_NF_CTRL, bytes(ctrl_buf))
            rm.put(ext_cfg_va, bytes(cfg_raw))
            rm.put(ADDR_SQ_STATE, bytes(sq_rt))
            rm.put(ADDR_SLOTS_LIMIT_VA, struct.pack("<I", struct.unpack_from("<I", ctrl_buf, 0x1C)[0]))
            rm.put(ADDR_PORTRAIT_GATE_VA, struct.pack("<I", struct.unpack_from("<I", ctrl_buf, 0x30)[0]))

        _sync_mem()
        key_reqs: list[bytes] = []

        class _FakeHilClient:
            capabilities = 0x0343

            def query(self, op: int, payload: bytes) -> bytes:
                subop = struct.unpack_from("<I", payload, 0)[0]
                if subop == 2:  # HIL_SUBOP_KEY_INJECT: MUST be 16 B (<IBBbbII), SPI stays idle (cnt=0)
                    key_reqs.append(payload)
                    return struct.pack("<4I", 0x314C4948, len(key_reqs), 75, 0)
                if subop == 3:  # HIL_SUBOP_EXT_CFG_OP
                    cmd = struct.unpack_from("<I", payload, 4)[0]
                    p = payload[8:]
                    if cmd == HIL_CFG_APPLY_PORTRAIT:
                        v = 1 if p[0] else 0
                        struct.pack_into("<I", ctrl_buf, 0x30, v)
                        cfg_raw[OFF_PT_CFG : OFF_PT_CFG + 32] = _build_std_cfg_block(MAGIC_ZPT1, 32, 2, bytes([v]))
                    elif cmd == HIL_CFG_APPLY_LIVE:
                        cfg_raw[OFF_LP_REQ] = p[0]
                        cfg_raw[OFF_LP_REQ + 1] = p[1]
                        cfg_raw[OFF_LP_PB_KEY] = 9 if p[2] else 0
                    elif cmd == HIL_CFG_APPLY_FILMSIM:
                        cfg_raw[OFF_FS_CFG : OFF_FS_CFG + 64] = _build_std_cfg_block(MAGIC_ZFS1, 64, 2, p[16:64])
                    elif cmd == HIL_CFG_APPLY_LUT:
                        cfg_raw[OFF_LUT_CFG : OFF_LUT_CFG + 32] = _build_std_cfg_block(MAGIC_ZLT1, 32, 2, p[:4])
                    elif cmd == HIL_CFG_APPLY_C64_LIM:
                        struct.pack_into("<I", ctrl_buf, 0x1C, p[0])
                    elif cmd == HIL_CFG_APPLY_SQ_MODE:
                        struct.pack_into("<II", sq_rt, 0x04, p[0], p[1])
                        cfg_raw[OFF_SQ_CFG : OFF_SQ_CFG + 32] = _build_std_cfg_block(MAGIC_ZSQ1, 32, 2, bytes([1, p[0], p[1]]))
                    elif cmd == HIL_CFG_APPLY_PREF_DRV:
                        struct.pack_into("<I", ctrl_buf, 0x18, p[0])
                    elif cmd == HIL_CFG_REQ_ACTION:
                        act = struct.unpack_from("<I", p, 0)[0]
                        if act & (1 << 7):
                            raise BackendError(1)
                        if act == Z8_NF_ACT_XM6_DIAG:
                            struct.pack_into("<II", ctrl_buf, 0x40, 2, 0x0F)
                    _sync_mem()
                    return struct.pack("<4I", 0x314C4948, cmd, 0, 10)
                raise AssertionError(f"Unexpected subop {subop}")

        hil = HilController(_FakeHilClient(), rm)
        hil._sleep = lambda *a, **kw: None  # instant offline test
        res = hil.walk_all_ext_subviews(run_xm6_selftest=True)

        self.assertTrue(len(key_reqs) >= 2)
        self.assertTrue(all(len(r) == 16 for r in key_reqs))
        self.assertEqual(key_reqs[-1][4], 0xFF)  # clean disarm on exit
        self.assertTrue(res["navigation"].get("spi_idle"))
        self.assertEqual(res["mode"], "auto-hil-rpc")
        self.assertTrue(res["rpc_fallback_ok"])
        self.assertEqual(len(res["views_verified"]), len(EXT_MENU_SCHEMA))
        self.assertTrue(res["portrait_inline_toggle"]["ok"])
        self.assertTrue(res["xm6_selftest"]["passed"])
        self.assertTrue(res["reset_arm_cancel_verified"])
        # Confirm finally: restored original ExtCfg values
        self.assertEqual(struct.unpack_from("<I", ctrl_buf, 0x1C)[0], 64)
        self.assertEqual(struct.unpack_from("<I", ctrl_buf, 0x18)[0], 0)
        self.assertEqual(cfg_raw[OFF_LP_PB_KEY], 9)


class TestBlackboxAntiPowerOff(unittest.TestCase):
    def test_hfd1_pagination_zero_drop_and_300ms_emergency_and_crash_autopsy(self) -> None:
        # Build 12 synthetic FlightRing records split across 2 HFD1 frames (8 + 4) via more_pending=1
        all_recs = [(1000 + i * 10, 4, 0x0003, i + 1, i, 0, 0) for i in range(12)]
        pkt1 = _build_hfd1_packet(more_pending=1, flight_head=12, flight_records=all_recs[:8])
        pkt2 = _build_hfd1_packet(more_pending=0, flight_head=12, flight_records=all_recs[8:])
        pkt_stall = _build_hfd1_packet(more_pending=0, flight_head=12, hb0_busy_age_ms=350.0, panic_elr=0x40199998)

        # Populate fake DRAM for 300ms emergency dump (TCB stack with ROM LR + 4KiB FXCRASH)
        rm = _FakeDramReader()
        rm.put(V71R7_DRAM_FLIGHT_PRIV_VA, b"FXCRASH STALL JPEG_GRADE\x00")
        rm.put(V71R7_DRAM_FLIGHT_HEAD_VA, struct.pack("<Q", 12))
        rm.put(V71R7_DRAM_FLIGHT_RING_VA, b"\x00" * (64 * 32))
        rm.put(V71R7_DRAM_WATCHDOG_VA, struct.pack("<4IQQ", 0x56373137, 1, 1, 0, 12345, 0))
        tcb_va, desc_va, stk_va = 0xA0498F148, 0xA049A0000, 0xA05000000
        tb = bytearray(0x30)
        struct.pack_into("<Q", tb, 0x10, desc_va)
        rm.put(tcb_va, bytes(tb))
        db = bytearray(0x48)
        struct.pack_into("<Q", db, 0x10, 0x401E2D7C)
        struct.pack_into("<QQ", db, 0x20, 4096, stk_va)
        rm.put(desc_va, bytes(db))
        stk_top = bytearray(512)
        struct.pack_into("<Q", stk_top, 64, 0x401B2340)  # Valid ROM return address
        rm.put(stk_va + 4096 - 512, bytes(stk_top))

        class _FakeHilClient:
            capabilities = 0x0143 | NF_PTP_HIL_CAP_BIT

            def __init__(self) -> None:
                self.queue: list[bytes | Exception] = [pkt1, pkt2, pkt_stall, EOFError("USB pipe vanished")]
                self.seen_since: list[int] = []

            def query(self, op: int, req: bytes) -> bytes:
                _sub, since_fl, _since_st, _fl = struct.unpack("<IQII", req)
                self.seen_since.append(since_fl)
                item = self.queue.pop(0)
                if isinstance(item, Exception):
                    raise item
                return item

        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td)
            cli = _FakeHilClient()
            bb = BlackboxRecorder(cli, rm, out_dir, stall_warn_ms=300.0)
            try:
                # Sample 1 drains both pkt1 (8 events) and pkt2 (4 events) in one call!
                f1 = bb.sample(step_name="07_still", action_detail="burst")
                self.assertEqual(bb.flight_events_total, 12)
                self.assertEqual(cli.seen_since[:2], [0, 8])
                self.assertEqual(f1["ext_ui"]["cursor_row"], 6)

                # Sample 2 triggers 300ms pre-watchdog emergency dump!
                bb.sample(step_name="06_af", action_detail="stall_watch")
                self.assertEqual(bb.emergency_dumps, 1)
                self.assertTrue(bb.emergency_path.is_file())
                em = json.loads(bb.emergency_path.read_text(encoding="utf-8"))
                self.assertIn("FXCRASH STALL JPEG_GRADE", em["fxcrash_text"])
                self.assertIn("0x401b2340", em["stalled_stacks"][0]["rom_lr_candidates"])

                # Sample 3 simulates sudden USB power-off disconnect!
                with self.assertRaises(SuddenCameraDisconnectError) as ctx:
                    bb.sample(step_name="06_af", action_detail="sudden_cut")
                self.assertTrue(ctx.exception.autopsy_md.is_file())
                self.assertTrue(ctx.exception.autopsy_json.is_file())
                md_text = ctx.exception.autopsy_md.read_text(encoding="utf-8")
                self.assertIn("0x401e2d7c", md_text)
                self.assertIn("06_af", md_text)
                # Confirm NDJSON & last_gasp are already durably on disk
                nd_lines = bb.ndjson_path.read_text(encoding="utf-8").strip().splitlines()
                self.assertEqual(len(nd_lines), 3)
                self.assertTrue(bb.last_gasp_path.is_file())
            finally:
                bb.close()

    def test_wpd_runtime_error_disconnect_triggers_autopsy_and_cpu2_starvation(self) -> None:
        """Verify WPD HRESULT 0x8007001f -> RuntimeError disconnect still generates crash autopsy."""
        class _DeadReader(_FakeDramReader):
            def u32(self, addr: int) -> int:
                raise OSError("WPD bridge dead")

        class _WpdDropClient:
            capabilities = 0x0143 | NF_PTP_HIL_CAP_BIT
            calls = 0

            def query(self, op: int, req: bytes) -> bytes:
                self.calls += 1
                if self.calls == 1:
                    return _build_hfd1_packet(more_pending=0, flight_head=1)
                raise RuntimeError("handshake required or job already pending")

        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td)
            bb = BlackboxRecorder(_WpdDropClient(), _DeadReader(), out_dir)
            try:
                bb.sample(step_name="watch", action_detail="stream")
                with self.assertRaises(SuddenCameraDisconnectError) as ctx:
                    bb.sample(step_name="watch", action_detail="stream")
                self.assertTrue(ctx.exception.autopsy_md.is_file())
                self.assertIn("handshake required", ctx.exception.autopsy_md.read_text(encoding="utf-8"))
            finally:
                bb.close()

    def test_submit_0x2019_pending_job_recovery_without_false_disconnect(self) -> None:
        """Verify SUBMIT 0x2019 leaving client.pending != None recovers cleanly without false crash autopsy."""
        class _FakeTp:
            def read(self, op: int, params: tuple[int, ...], max_bytes: int) -> bytes:
                if op == 0x1001 and max_bytes >= 655:
                    return b"\x00" * 655
                raise AssertionError(f"unexpected tp.read op={hex(op)} max={max_bytes}")

        class _BusyOnceClient:
            capabilities = 0x0143 | NF_PTP_HIL_CAP_BIT
            session = 42
            pending: Any = None
            transport = _FakeTp()
            calls = 0
            hellos = 0

            def fetch(self, timeout: float = 8.0) -> bytes:
                raise PtpError(0x2019)

            def cancel(self) -> None:
                raise PtpError(0x2019)

            def release(self) -> None:
                raise PtpError(0x2019)

            def hello(self) -> dict[str, Any]:
                if self.pending is not None:
                    raise RuntimeError("pending job must be resolved before a new handshake")
                self.hellos += 1
                self.session = 43
                return {"session": self.session}

            def query(self, op: int, req: bytes) -> bytes:
                self.calls += 1
                if self.pending is not None:
                    raise RuntimeError("handshake required or job already pending")
                if self.calls == 1:
                    self.pending = (1, op, req)  # mirrors ptp_client.py submit() before write() raises 0x2019!
                    raise PtpError(0x2019)
                return _build_hfd1_packet(more_pending=0, flight_head=2)

        with tempfile.TemporaryDirectory() as td:
            cli = _BusyOnceClient()
            bb = BlackboxRecorder(cli, _FakeDramReader(), Path(td))
            try:
                frame = bb.sample(step_name="07_still", action_detail="card_write_busy")
                self.assertEqual(frame["flight_head"], 2)
                self.assertIsNone(cli.pending)
                self.assertEqual(cli.session, 42)  # existing valid session preserved without risky re-hello
                self.assertEqual(cli.hellos, 0)
                self.assertEqual(cli.calls, 2)
            finally:
                bb.close()

    def test_decode_fast_diag_packet_rejects_bad_magic(self) -> None:
        with self.assertRaises(ValueError):
            decode_fast_diag_packet(b"BAD!" + b"\x00" * (HIL_FAST_DIAG_BYTES - 4))

    def test_analyze_blackbox_detects_cpu2_prio_starvation_watchdog(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            nd_bad = Path(td) / "bad_blackbox.ndjson"
            lines: list[str] = []
            # 5 idle menu frames (should not dilute trailing active grading window)
            for i in range(5):
                lines.append(json.dumps({
                    "host_ts": 100.0 + i * 0.5,
                    "uptime_s": 5.0 + i * 0.5,
                    "build_id": "0x0567ed61",
                    "menu": {"page_hex": "0x5d5"},
                    "ext_ui": {"active": True, "view_name": "VIEW_FILMSIM"},
                    "filmsim": {"hdf_style_name": "RedHalation", "hdf_level": 2, "wysiwyg_preview": 1},
                    "layer0": {"active_route": 1, "route_name": "PAUSED", "last_hdf_us": 0, "frame_us": 0, "fps_milli": 0, "grades": 10},
                    "rtos": {"cpus": [
                        {"cpu": "CPU0", "idle": False, "task_entry_pc": "0x401e2d7c", "tcb_prio": 30},
                        {"cpu": "CPU1", "idle": True, "task_entry_pc": "0x0", "tcb_prio": 0},
                        {"cpu": "CPU2", "idle": True, "task_entry_pc": "0x0", "tcb_prio": 0},
                    ]},
                    "heartbeats": [],
                    "watchdog": {"stalled_slots": 0},
                    "stock_err": {"err_nz": False},
                    "panic": {"latched": False},
                    "fxcrash_present": False,
                }))
            # 12 trailing active LiveView frames with CPU2 prio=29 pinned over 9.6s (>5s) and frame_us > 33.3ms
            for i in range(12):
                lines.append(json.dumps({
                    "host_ts": 110.0 + i * 0.8,
                    "uptime_s": 10.0 + i * 0.8,
                    "build_id": "0x0567ed61",
                    "menu": {"page_hex": "0x5d7"},
                    "ext_ui": {"active": False, "view_name": "VIEW_FILMSIM"},
                    "filmsim": {"hdf_style_name": "RedHalation", "hdf_level": 2, "wysiwyg_preview": 1},
                    "layer0": {"active_route": 0, "route_name": "LCD", "last_hdf_us": 42000, "last_lut_us": 4100, "last_grain_us": 1500, "frame_us": 52000, "fps_milli": 19200, "grades": 20 + i},
                    "rtos": {"cpus": [
                        {"cpu": "CPU0", "idle": False, "task_entry_pc": "0x401e2d7c", "tcb_prio": 30},
                        {"cpu": "CPU1", "idle": False, "task_entry_pc": "0x409dc86c", "tcb_prio": 29},
                        {"cpu": "CPU2", "idle": False, "task_entry_pc": "0x40986e08", "tcb_prio": 29},
                    ]},
                    "heartbeats": [],
                    "watchdog": {"stalled_slots": 0},
                    "stock_err": {"err_nz": False},
                    "panic": {"latched": False},
                    "fxcrash_present": False,
                }))
            nd_bad.write_text("\n".join(lines) + "\n", encoding="utf-8")
            rep = analyze_blackbox_recording(nd_bad)
            self.assertEqual(rep["diagnosis"]["classification"], "CPU_PRIO_STARVATION_WATCHDOG")
            self.assertEqual(rep["cpu_active_window"]["CPU2"]["prio_le39_busy_pct"], 100.0)
            self.assertEqual(rep["layer0_stats"]["frame_us"]["max"], 52000.0)

            # Healthy demoted-priority recording (CPU2 prio=45 > WTDG_C3 prio=40, frame_us=14ms) -> HEALTHY_NO_FAULT
            nd_ok = Path(td) / "ok_blackbox.ndjson"
            ok_lines = [
                json.dumps({
                    "host_ts": 200.0 + i * 0.5,
                    "uptime_s": 20.0 + i * 0.5,
                    "build_id": "0x06700001",
                    "menu": {"page_hex": "0x5d7"},
                    "ext_ui": {"active": False, "view_name": "VIEW_FILMSIM"},
                    "filmsim": {"hdf_style_name": "RedHalation", "hdf_level": 2, "wysiwyg_preview": 1},
                    "layer0": {"active_route": 0, "route_name": "LCD", "last_hdf_us": 7500, "frame_us": 14000, "fps_milli": 29970, "grades": 100 + i},
                    "rtos": {"cpus": [
                        {"cpu": "CPU0", "idle": False, "task_entry_pc": "0x401e2d7c", "tcb_prio": 30},
                        {"cpu": "CPU1", "idle": True, "task_entry_pc": "0x0", "tcb_prio": 0},
                        {"cpu": "CPU2", "idle": False, "task_entry_pc": "0x40986e08", "tcb_prio": 45},
                    ]},
                    "heartbeats": [],
                    "watchdog": {"stalled_slots": 0},
                    "stock_err": {"err_nz": False},
                    "panic": {"latched": False},
                    "fxcrash_present": False,
                })
                for i in range(12)
            ]
            nd_ok.write_text("\n".join(ok_lines) + "\n", encoding="utf-8")
            rep_ok = analyze_blackbox_recording(nd_ok)
            self.assertEqual(rep_ok["diagnosis"]["classification"], "HEALTHY_NO_FAULT")
            self.assertEqual(rep_ok["cpu_active_window"]["CPU2"]["prio_le39_busy_pct"], 0.0)

    def test_sample_readonly_fast_caches_tcb_and_menu_rpcs(self) -> None:
        class _CountingReader(_FakeDramReader):
            def __init__(self) -> None:
                super().__init__()
                self.read_calls = 0

                class _Dbg:
                    def registers(self_inner) -> dict[str, str]:
                        return {"CNTPCT_EL0": "0x16e36000", "CNTFRQ_EL0": "0x16e3600", "CurrentEL": "0x4", "DAIF": "0x0"}

                self.debug = _Dbg()

            def read(self, addr: int, length: int) -> bytes:
                self.read_calls += 1
                return super().read(addr, length)

        rm = _CountingReader()
        # Seed 2-level MENU_STACK -> page_id=0x05D5, selected=4+2=6, desc->count=14, depth=2
        rm.put(ADDR_MENU_STACK, struct.pack("<Q", 0xA032B6000))
        rm.put(0xA032B6000, struct.pack("<IIIIQ", 8, 0, 2, 0, 0xA032B6100))
        rm.put(0xA032B6100, struct.pack("<QQ", 0xA032B6200, 0xA032B6300))
        pg = bytearray(0x60)
        struct.pack_into("<I", pg, 0x00, 0x05D50001)
        struct.pack_into("<H", pg, 0x32, 4)
        struct.pack_into("<Q", pg, 0x50, 0xA032B6400)
        struct.pack_into("<H", pg, 0x58, 2)
        rm.put(0xA032B6300, bytes(pg))
        desc = bytearray(0x40)
        struct.pack_into("<H", desc, 0x20, 14)
        rm.put(0xA032B6400, bytes(desc))

        # Seed CPU0 per_cpu -> TCB -> desc -> entry_pc 0x401E2D7C
        rm.put(ADDR_PER_CPU_TBL, struct.pack("<3Q", 0xA04983238, 0, 0))
        rm.put(0xA04983238, struct.pack("<Q", 0xA04986000))
        tcb = bytearray(0x30)
        struct.pack_into("<Q", tcb, 0x10, 0xA04986100)
        tcb[0x18] = 1
        tcb[0x19] = 30
        rm.put(0xA04986000, bytes(tcb))
        tdesc = bytearray(0x20)
        struct.pack_into("<Q", tdesc, 0x10, 0x401E2D7C)
        rm.put(0xA04986100, bytes(tdesc))

        cache: dict[str, Any] = {}
        f1, _ = sample_readonly_fast(rm, cache=cache)
        calls_f1 = rm.read_calls
        rm.read_calls = 0
        f2, _ = sample_readonly_fast(rm, cache=cache)
        calls_f2 = rm.read_calls

        for fr in (f1, f2):
            self.assertEqual(fr["menu"]["page_id"], 0x05D5)
            self.assertEqual(fr["menu"]["selected"], 6)
            self.assertEqual(fr["menu"]["count"], 14)
            self.assertEqual(fr["menu"]["depth"], 2)
            self.assertEqual(fr["rtos"]["cpus"][0]["task_entry_pc"], "0x401e2d7c")
        self.assertLess(calls_f2, calls_f1, f"Expected cached frame 2 ({calls_f2} RPCs) < frame 1 ({calls_f1} RPCs)")
        self.assertIn(0xA04986000, cache.get("tcb_entry_cache", {}))
        self.assertIn(0xA032B6400, cache.get("menu_desc_counts", {}))


class TestHostCHilResponderASan(unittest.TestCase):
    def test_compile_and_run_hil_ptp_ext_c_under_asan_ubsan(self) -> None:
        gcc = shutil.which("gcc")
        if not gcc:
            self.skipTest("gcc not installed on host")
        c_src = REPO_ROOT / "hil_firmware" / "hil_ptp_ext.c"
        h_dir = REPO_ROOT / "hil_firmware"
        self.assertTrue(c_src.is_file())

        harness = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "hil_ptp_ext.h"

static uint64_t g_tick = 24000000ULL;
static HilRuntimeState g_state;
static uint8_t g_wd[32];
static uint8_t g_fl_ring[64 * 32];
static uint64_t g_fl_head = 2ULL;
static uint8_t g_menu_hdr[24];
static uint64_t g_menu_ptrs[2];
static uint8_t g_menu_pg[0x60];
static uint8_t g_menu_desc[0x40];

uint64_t hil_host_cntpct(void) { return g_tick; }
uint32_t hil_host_cntfrq(void) { return 24000000u; }
HilRuntimeState *hil_host_state_ptr(void) { return &g_state; }

int hil_host_safe_read(uint64_t addr, void *dst, uint32_t len) {
    memset(dst, 0, len);
    if (addr == UINT64_C(0x401FE060) && len == 4u) {
        uint32_t bid = 0xCAFEBABEu;
        memcpy(dst, &bid, 4u);
        return 1;
    }
    if (addr == UINT64_C(0xA032B5160) && len == 8u) {
        uint64_t p = UINT64_C(0xA032B6000);
        memcpy(dst, &p, 8u);
        return 1;
    }
    if (addr == UINT64_C(0xA032B6000) && len <= sizeof(g_menu_hdr)) {
        memcpy(dst, g_menu_hdr, len);
        return 1;
    }
    if (addr >= UINT64_C(0xA032B6100) && addr + len <= UINT64_C(0xA032B6100) + sizeof(g_menu_ptrs)) {
        memcpy(dst, ((const uint8_t *)g_menu_ptrs) + (addr - UINT64_C(0xA032B6100)), len);
        return 1;
    }
    if (addr == UINT64_C(0xA032B6300) && len <= sizeof(g_menu_pg)) {
        memcpy(dst, g_menu_pg, len);
        return 1;
    }
    if (addr == UINT64_C(0xA032B6420) && len == 2u) {
        memcpy(dst, g_menu_desc + 0x20u, 2u);
        return 1;
    }
    if (addr == UINT64_C(0xA11641908) && len <= 32u) {
        memcpy(dst, g_wd, len);
        return 1;
    }
    if (addr == UINT64_C(0xA11641800) && len == 8u) {
        memcpy(dst, &g_fl_head, 8u);
        return 1;
    }
    if (addr >= UINT64_C(0xA11641000) && addr + len <= UINT64_C(0xA11641000) + sizeof(g_fl_ring)) {
        memcpy(dst, g_fl_ring + (addr - UINT64_C(0xA11641000)), len);
        return 1;
    }
    return 1;
}

int main(void) {
    memset(&g_state, 0, sizeof(g_state));
    memset(g_wd, 0, sizeof(g_wd));
    memset(g_fl_ring, 0, sizeof(g_fl_ring));
    memset(g_menu_hdr, 0, sizeof(g_menu_hdr));
    memset(g_menu_pg, 0, sizeof(g_menu_pg));
    memset(g_menu_desc, 0, sizeof(g_menu_desc));
    {
        uint32_t stride = 8u, depth = 2u, ident = 0x05D50001u;
        uint64_t data_p = UINT64_C(0xA032B6100), desc_p = UINT64_C(0xA032B6400);
        uint16_t scroll = 4u, rel = 2u, cnt = 14u;
        memcpy(g_menu_hdr + 0u, &stride, 4u);
        memcpy(g_menu_hdr + 8u, &depth, 4u);
        memcpy(g_menu_hdr + 16u, &data_p, 8u);
        g_menu_ptrs[0] = UINT64_C(0xA032B6200);
        g_menu_ptrs[1] = UINT64_C(0xA032B6300);
        memcpy(g_menu_pg + 0x00u, &ident, 4u);
        memcpy(g_menu_pg + 0x32u, &scroll, 2u);
        memcpy(g_menu_pg + 0x50u, &desc_p, 8u);
        memcpy(g_menu_pg + 0x58u, &rel, 2u);
        memcpy(g_menu_desc + 0x20u, &cnt, 2u);
    }
    HilHostHooks hooks = {
        .state = &g_state,
        .read_cntpct = hil_host_cntpct,
        .read_cntfrq = hil_host_cntfrq,
        .read_mem = hil_host_safe_read,
    };
    hil_host_set_hooks(&hooks);
    /* Watchdog stalled_slots at +4 = 0x5, dumps at +8 = 2, last_err at +12 = 7 */
    uint32_t wd_words[4] = { 0x56373137u, 5u, 2u, 7u };
    memcpy(g_wd, wd_words, sizeof(wd_words));
    /* FlightRing seq 1 & 2 */
    for (uint32_t i = 0; i < 2; ++i) {
        uint8_t *r = g_fl_ring + i * 32u;
        uint64_t tk = 1000u + i;
        uint16_t ev = 4u, cf = 3u;
        uint32_t sq = i + 1u;
        memcpy(r + 0, &tk, 8);
        memcpy(r + 8, &ev, 2);
        memcpy(r + 10, &cf, 2);
        memcpy(r + 12, &sq, 4);
    }

    /* 1. Test HIL_SUBOP_KEY_INJECT + auto-expiry */
    uint8_t kin[16];
    memset(kin, 0, sizeof(kin));
    uint32_t sub = HIL_SUBOP_KEY_INJECT, hold = 100u;
    memcpy(kin + 0, &sub, 4);
    kin[4] = 0x43u; /* MENU */
    kin[5] = 0xFFu;
    memcpy(kin + 8, &hold, 4);
    uint8_t kout[64];
    uint32_t kout_n = sizeof(kout);
    assert(hil_ptp_handle_ext(kin, 16u, kout, &kout_n) == 0u);
    assert(kout_n == 16u);

    uint8_t orig_mcu[124];
    memset(orig_mcu, 0, sizeof(orig_mcu));
    const uint8_t *p1 = hil_apply_key_inject(orig_mcu);
    assert(p1 != orig_mcu && p1[0x43u] == 1u);

    /* Advance CNTPCT past 100ms expiry -> MUST auto-release! */
    g_tick += 24000ULL * 150ULL;
    const uint8_t *p2 = hil_apply_key_inject(orig_mcu);
    assert(p2 == orig_mcu);

    /* 2. Test hil_latch_exception (FIQ vec=1 ignored; EL1h Sync vec=4 latched) + HIL_SUBOP_FAST_DIAG */
    uint8_t fake_frame[0x110];
    memset(fake_frame, 0, sizeof(fake_frame));
    uint64_t lr = 0x401B1234ULL, sp = 0xA0501200ULL;
    memcpy(fake_frame + 0xF0u, &lr, 8);
    memcpy(fake_frame + 0xF8u, &sp, 8);
    hil_latch_exception(1u, fake_frame);
    assert(g_state.panic.magic == 0u);
    hil_latch_exception(4u, fake_frame);

    uint8_t din[20];
    memset(din, 0, sizeof(din));
    uint32_t fsub = HIL_SUBOP_FAST_DIAG;
    memcpy(din, &fsub, 4);
    uint8_t dout[1024];
    uint32_t dout_n = sizeof(dout);
    assert(hil_ptp_handle_ext(din, 20u, dout, &dout_n) == 0u);
    assert(dout_n == HIL_FAST_DIAG_BYTES);
    const HilFastDiagResp *resp = (const HilFastDiagResp *)dout;
    assert(resp->magic == HIL_FAST_DIAG_MAGIC);
    assert(resp->build_id == 0xCAFEBABEu);
    assert(resp->menu_page_id == 0x05D5u);
    assert(resp->menu_selected == 6u);
    assert(resp->menu_count == 14u);
    assert(resp->menu_depth == 2u);
    assert(resp->wd_stalled_slots == 5u);
    assert(resp->wd_dumps_written == 2u);
    assert(resp->wd_last_err == 7u);
    assert(resp->flight_count == 2u);
    assert(resp->panic.magic == HIL_PANIC_MAGIC);
    assert(resp->panic.lr == lr && resp->panic.sp == sp);
    puts("HOST_C_ASAN_PASS");
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as td:
            driver = Path(td) / "driver.c"
            exe = Path(td) / "test_hil"
            driver.write_text(harness, encoding="utf-8")
            cmd = [
                gcc, "-std=c11", "-O2", "-Wall", "-Wextra",
                "-fsanitize=address,undefined", "-DHIL_HOST_TEST",
                f"-I{h_dir}", str(c_src), str(driver), "-o", str(exe),
            ]
            c_res = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertEqual(c_res.returncode, 0, f"gcc failed:\n{c_res.stderr}")
            r_res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=15)
            self.assertEqual(r_res.returncode, 0, f"ASan run failed:\n{r_res.stderr}")
            self.assertIn("HOST_C_ASAN_PASS", r_res.stdout)


if __name__ == "__main__":
    unittest.main()
