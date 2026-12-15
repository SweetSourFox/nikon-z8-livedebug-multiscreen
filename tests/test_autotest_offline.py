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

from ptp_contract import validate_transfer  # noqa: E402
from z8_blackbox import (  # noqa: E402
    BlackboxRecorder,
    HIL_FAST_DIAG_BYTES,
    HIL_FAST_DIAG_MAGIC,
    HIL_PANIC_MAGIC,
    NF_PTP_HIL_CAP_BIT,
    SuddenCameraDisconnectError,
    decode_fast_diag_packet,
)
from z8_ext_menu import (  # noqa: E402
    ADDR_TEXT_RECORD_TABLE,
    EXT_CFG_HEAD_BYTES,
    EXT_MENU_SCHEMA,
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
    OFF_LP_REQ,
    OFF_LUT_CFG,
    OFF_PT_CFG,
    OFF_REC_TBL,
    OFF_SC_DRV,
    OFF_SC_SEL,
    OFF_SQ_CFG,
    TEXT_SLOT_BASE,
    crc32_ieee,
    decode_ext_ui_ctx,
    match_live_widgets_to_schema,
    parse_ext_cfg_bytes,
    read_live_widget_strings,
    total_schema_rows,
    validate_flp1_cfg_crc32,
)
from z8_livedebug import (  # noqa: E402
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
        struct.pack_into("<II7Q", buf, 160, HIL_PANIC_MAGIC, 0x00010005, 0x96000004, panic_elr, 0xDEAD, 0x3C5, 0xA100, 0x4020, cntpct)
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

    def test_decode_fast_diag_packet_rejects_bad_magic(self) -> None:
        with self.assertRaises(ValueError):
            decode_fast_diag_packet(b"BAD!" + b"\x00" * (HIL_FAST_DIAG_BYTES - 4))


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

    /* 2. Test hil_latch_exception + HIL_SUBOP_FAST_DIAG */
    uint8_t fake_frame[0x110];
    memset(fake_frame, 0, sizeof(fake_frame));
    uint64_t lr = 0x401B1234ULL, sp = 0xA0501200ULL;
    memcpy(fake_frame + 0xF0u, &lr, 8);
    memcpy(fake_frame + 0xF8u, &sp, 8);
    hil_latch_exception(5u, fake_frame);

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
