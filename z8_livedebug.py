#!/usr/bin/env python3
"""Nikon Z8 Direct-Connect Read-Only Live Diagnostic & DRAM Framebuffer Ground-Truth Suite.

100% READ-ONLY over USB-C FXP2 (0x95e0..0x95e3). Never flashes firmware, never writes
memory cards, never mutates camera RAM, and never reads MMIO registers.

Transports (auto-selected):
  - Native Linux/WSL2 PyUSB + libusb (when Z8 is attached via usbipd)
  - Automatic WSL2 -> Windows Native WPD stdio bridge (zero UAC, zero driver swap!)
  - Native Windows WPD MTP extensions (when invoked directly via Windows Python)

Subcommands:
  selftest-ro   Verify firmware rejects write/AT/shell/Linux-bridge/MMIO reads
                and host contract blocks mutating standard PTP opcodes
  telemetry     Read EL1 regs, active menu page, Nikon error log, Flight Ring,
                Layer0/FilmSim/LUT/XM6/LivePhoto/S&Q states, active Display OSD
                metadata & Top Shoulder LCD live shooting parameters
  grab-dram     Capture lossless DRAM visual ground truth (evidence / fast / roi / full)
  grab-screen   Capture 100% display-exact Rear LCD (1024x682 V6.6 Layer0 + OSD),
                EVF (1280x960 / 1280x852), and Top Shoulder LCD (144x168 Live Twin)
  peek          Read-only hex/binary peek of DRAM (0xA00000000..0xA40000000) or ROM
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path
from typing import Any, Callable

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ptp_client import BackendError, Client, PtpError  # noqa: E402
from ptp_contract import validate_transfer  # noqa: E402
from ptp_rtos import RtosDebug  # noqa: E402
from ptp_transport import open_transport  # noqa: E402
from z8_screen_capture import (  # noqa: E402
    capture_display_screen,
    make_multiscreen_overview,
    read_display_osd_state,
)
from z8_toplcd import read_toplcd_state, render_toplcd_images  # noqa: E402

# ============================================================================
# Verified Nikon Z8 C3.11 / Pure EL1 (V6.3-V6.6 / r23-r31) DRAM & ROM Anchors
# ============================================================================
RAM_START = 0xA00000000
RAM_END   = 0xA40000000
CPU_ALIAS_START = 0xE00000000
CPU_ALIAS_END   = 0xE40000000
CPU_ALIAS_DELTA = 0x400000000
ROM_START = 0x40000000
ROM_END   = 0x50000000

ADDR_BUILD_ID             = 0x401FE060
ADDR_PANEL_BANK_L0        = 0xA02810470
ADDR_PANEL_BANK_R5        = 0xA0306C4D8
ADDR_DISP                 = 0xA02E70C98
ADDR_DISP_PROGRAMMED      = 0xA02E78C88
ADDR_XM6_STATE            = 0xA02E7E734
ADDR_XM6_LOADED           = 0xA02E803E8
ADDR_XM6_FAULT            = 0xA02E803EE
ADDR_XM6_MBOX             = 0xA02E7EED0
ADDR_LANG                 = 0xA02F2AB70
ADDR_CURRENT_VIEW         = 0xA032280C8
ADDR_SHOOTING_VIEW        = 0xA0282DAB8
ADDR_MENU_STACK           = 0xA032B5160
ADDR_CONT_MODE            = 0xA03D7C7A4
ADDR_ERR_HIST             = 0xA03E04F44
ADDR_CSL1                 = 0xA1171B000
ADDR_STANDBY_QUIESCE      = 0xA1171B050
ADDR_REGISTRY_ROOT        = 0xA1171B080
ADDR_NF_CTRL              = 0xA1171B090
ADDR_LIVE_TWIN            = 0xA1171B100
ADDR_SQ_STATE             = 0xA1171B800
V71R7_DRAM_ANCHOR_VA      = 0xA11640000
V71R7_DRAM_FLIGHT_RING_VA = 0xA11641000
V71R7_DRAM_FLIGHT_HEAD_VA = 0xA11641800
V71R7_DRAM_HEARTBEATS_VA  = 0xA11641808
V71R7_DRAM_WATCHDOG_VA    = 0xA11641908

MAGIC_CTRL    = 0x31464E5A  # "ZNF1"
MAGIC_FXREG   = 0x47525846  # "FXRG"
MAGIC_NPTP    = 0x5054504E  # "NPTP"
MAGIC_ANCHOR  = 0x56373137  # "V717"
MAGIC_LAYER0  = 0x4C305637  # "L0V7"
MAGIC_LUTCORE = 0x4C555437  # "LUT7"
MAGIC_UI      = 0x4C50554B  # "LPUK"
MAGIC_FILMSIM = 0x46535231  # "FSR1"
MAGIC_LIVERT  = 0x4C415231  # "LAR1"
MAGIC_PB      = 0x50425549  # "PBUI"
MAGIC_SQ      = 0x3151535A  # "ZSQ1"

SIZE_LAYER0   = 11512
SIZE_LUTCORE  = 2816
SIZE_FILMSIM  = 9544
SIZE_LIVERT   = 23904
SIZE_PB       = 9672

# Compiler-verified Layer0Ctx struct offsets (gcc offsetof on v71r7-nofenestra)
L0_OFF_METRICS        = 8
L0_OFF_LAST_SUB_RAW_Y = 232
L0_OFF_LAST_STOCK_Y   = 240
L0_OFF_LCD_HW_CUR     = 304
L0_OFF_EVF_HW_CUR     = 308
L0_OFF_EVIDENCE       = 464
L0_EVIDENCE_BYTES     = 9240
L0_EVIDENCE_COLS      = 32
L0_EVIDENCE_ROWS      = 24
L0_OFF_ROUTE          = 10024
L0_ROUTE_STRIDE       = 520
L0_FRAME_META_STRIDE  = 56
L0_HISTORY_COUNT      = 8
L0_OFF_BANKS          = 11064
L0_BANK_STRIDE        = 72
L0_BANK_COUNT         = 5

LCD_W, LCD_H, LCD_UV_OFF = 1024, 682, 1024 * 682
EVF_W, EVF_H, EVF_UV_OFF = 1280, 852, 0x12C000
STOCK_SRC_UV_OFF         = 0x12C000

FLIGHT_EVENT_NAMES = {
    1: "JPEG_MAIN_ENTER", 2: "JPEG_QUEUE_WAIT", 3: "JPEG_GRADE_START", 4: "JPEG_GRADE_DONE",
    5: "JPEG_ENCODE_START", 6: "JPEG_ENCODE_DONE", 7: "JPEG_FALLBACK", 8: "JPEG_YIELD",
    9: "PREVIEW_ROUTE_SWITCH", 10: "PREVIEW_CAPTURE_ABORT", 11: "PREVIEW_POWER_OFF",
    12: "PACK_FAULT", 13: "PACK_STOP", 14: "STALL", 15: "SMP_QUARANTINE",
    16: "POOL_SUSPEND", 17: "POOL_RESUME", 18: "XM6_SUBMIT", 19: "XM6_TIMEOUT",
    20: "XM6_SPACER", 21: "NEON_SENTINEL_FAIL", 22: "POWER_CANCEL", 23: "L0_WYSIWYG",
    24: "BOOT",
}

BOOT_PHASE_NAMES = {0: "PENDING", 1: "PROBING", 2: "ACTIVE", 3: "BYPASS"}
BYPASS_NAMES = {0: "NONE", 1: "NO_CARD", 2: "SAFE_FLAG"}
TB_STATE_NAMES = {
    0: "FREE", 1: "CPU0_WRITING", 2: "PENDING_RAW", 3: "CPU2_GRADING",
    4: "GRADED_READY", 5: "CPU0_FRONT", 6: "QUARANTINED",
}
BANK_STATE_NAMES = {
    0: "FREE", 1: "WORKING", 2: "READY", 3: "IN_HW", 4: "RETIRING", 5: "QUARANTINED",
}
LANG_NAMES = {0: "en", 1: "ja", 8: "zh-CN", 9: "zh-TW"}
CONT_MODE_NAMES = {0: "S", 1: "CL", 2: "CH", 3: "C30", 4: "C120", 5: "C60", 6: "C15"}
HDF_STYLE_NAMES = {0: "Standard", 1: "BlackMist", 2: "WhiteMist", 3: "RedHalation"}

PAGE_NAMES: dict[int, str] = {
    0: "取景 / LiveView",
    1: "主菜单标签栏",
    25: "照片拍摄菜单",
    0x0FE: "视频拍摄菜单",
    0x1F4: "g1 自定义 i 菜单",
    0x1F5: "g1 选择 i 菜单项",
    0x1F6: "g2 自定义控制",
    0x235: "g2 选择控制功能",
    0x297: "设定菜单 (Setup)",
    0x551: "慢与快动作 (S&Q)",
    0x552: "照片回放",
    0x553: "照片回放",
    0x56C: "视频 / 实况回放",
    0x5D5: "Z8 扩展设置 (NoFenestra)",
    0x5D6: "选择 3D LUT",
    0x5D8: "视频 i 菜单",
    1495: "取景 / Standby",
}


def valid_ram(a: int, n: int = 8) -> bool:
    return (a & 3) == 0 and RAM_START <= a and n > 0 and (a + n) <= RAM_END


def valid_read_addr(a: int, n: int) -> bool:
    if n <= 0:
        return False
    if RAM_START <= a and (a + n) <= RAM_END:
        return True
    if ROM_START <= a and (a + n) <= ROM_END:
        return True
    return False


def to_raw_dram(a: int, n: int = 4) -> int:
    """Normalize a 0xE00000000..0xE40000000 CPU cached alias to 0xA00000000..0xA40000000."""
    if CPU_ALIAS_START <= a < CPU_ALIAS_END:
        a -= CPU_ALIAS_DELTA
    if RAM_START <= a and n > 0 and (a + n) <= RAM_END:
        return a
    return 0


def cstr(buf: bytes) -> str:
    return buf.split(b"\x00", 1)[0].decode("ascii", errors="replace")


class ReadOnlyReader:
    """Strictly read-only, retried, instrumented FXP2 memory reader."""

    def __init__(self, client: Client):
        self.client = client
        self.debug = RtosDebug(client)
        self.chunks_read = 0
        self.bytes_read = 0

    def reset_stats(self) -> None:
        self.chunks_read = 0
        self.bytes_read = 0

    def read(self, address: int, count: int,
             progress_cb: Callable[[int, int], None] | None = None) -> bytes:
        if not valid_read_addr(address, count):
            raise ValueError(f"Refused non-DRAM/ROM read: {hex(address)} len={count}")
        out = bytearray()
        while len(out) < count:
            chunk_n = min(1008, count - len(out))
            part = self._read_chunk(address + len(out), chunk_n)
            out.extend(part)
            self.chunks_read += 1
            self.bytes_read += len(part)
            if progress_cb is not None:
                progress_cb(len(out), count)
        return bytes(out)

    def _read_chunk(self, address: int, count: int) -> bytes:
        for attempt in range(40):
            try:
                return self.debug.read(address, count)
            except PtpError as exc:
                if exc.code != 0x2019 or attempt == 39:
                    raise
                self.client.pending = None
                time.sleep(0.02)
        raise RuntimeError("unreachable")

    def u16(self, a: int) -> int:
        return struct.unpack("<H", self.read(a, 2))[0]

    def u32(self, a: int) -> int:
        return struct.unpack("<I", self.read(a, 4))[0]

    def i32(self, a: int) -> int:
        return struct.unpack("<i", self.read(a, 4))[0]

    def u64(self, a: int) -> int:
        return struct.unpack("<Q", self.read(a, 8))[0]


# ============================================================================
# Nikon Native OS & Custom Firmware Decoders
# ============================================================================
def decode_menu_state(rm: ReadOnlyReader) -> dict[str, Any]:
    out: dict[str, Any] = {
        "page_id": 0, "page_hex": "0x0", "page_name": PAGE_NAMES[0],
        "selected": 0, "count": 0, "stack_depth": 0,
    }
    try:
        cur_view = rm.u64(ADDR_CURRENT_VIEW)
        out["current_view"] = hex(cur_view)
        out["is_shooting_view"] = (cur_view == ADDR_SHOOTING_VIEW)
    except Exception:
        pass
    try:
        stack = to_raw_dram(rm.u64(ADDR_MENU_STACK), 24)
        if not stack:
            return out
        hdr = rm.read(stack, 24)
        stride, _, count, _, data_ptr = struct.unpack("<IIIIQ", hdr)
        data = to_raw_dram(data_ptr, count * stride) if (8 <= stride <= 256 and 1 <= count <= 64) else 0
        out["stack_depth"] = count
        if not data:
            return out
        page_ptr = to_raw_dram(rm.u64(data + (count - 1) * stride), 96)
        if not page_ptr:
            return out
        pg = rm.read(page_ptr, 96)
        identity = struct.unpack_from("<I", pg, 0)[0]
        page_id = identity >> 16
        raw_sel = struct.unpack_from("<H", pg, 50)[0] + struct.unpack_from("<H", pg, 88)[0]
        desc_ptr = struct.unpack_from("<Q", pg, 80)[0]
        desc_raw = to_raw_dram(desc_ptr, 64)
        if not desc_raw and valid_read_addr(desc_ptr, 64):
            desc_raw = desc_ptr
        size = rm.u16(desc_raw + 32) if desc_raw else 0
        out.update({
            "page_id": page_id,
            "page_hex": hex(page_id),
            "page_name": PAGE_NAMES.get(page_id, f"Page {page_id:#x}"),
            "selected": raw_sel,
            "count": size,
        })
    except Exception as exc:
        out["decode_error"] = str(exc)
    return out


def decode_stock_errors(rm: ReadOnlyReader) -> dict[str, Any]:
    raw = rm.read(ADDR_ERR_HIST, 0xA0)
    nz = []
    for off in range(0, len(raw), 4):
        w = struct.unpack_from("<I", raw, off)[0]
        if w != 0:
            nz.append({"offset": hex(off), "value": hex(w)})
    return {"err_nz": bool(nz), "nonzero_words": nz, "bytes_checked": len(raw)}


def decode_sq_state(rm: ReadOnlyReader) -> dict[str, Any]:
    blob = rm.read(ADDR_SQ_STATE, 208)
    magic = struct.unpack_from("<I", blob, 0)[0]
    if magic != MAGIC_SQ:
        return {"magic": hex(magic), "magic_ok": False}
    u32 = lambda o: struct.unpack_from("<I", blob, o)[0]
    return {
        "magic_ok": True,
        "mode": u32(0x04),
        "mute_on": u32(0x08),
        "hotkey": u32(0x0C),
        "active_mode": u32(0x10),
        "active_stride": u32(0x14),
        "sessions": u32(0x20),
        "hotkey_cycles": u32(0x3C),
        "imenu_on": u32(0x5C),
        "dial_used": u32(0x60),
        "dial_steps": u32(0x64),
        "imenu_hits": u32(0x68),
        "master_on": u32(0x90),
        "g1_slot_mask": hex(u32(0x94)),
        "g2_btn_mask": [hex(u32(0x98 + i * 4)) for i in range(4)],
        "active_bank": u32(0xA8),
        "f6_on": u32(0xAC),
        "dial_ui_active": u32(0xB0),
        "f6_latch_active": u32(0xB4),
        "held_btn_mask": hex(u32(0xBC)),
    }


def decode_nf_ctrl(rm: ReadOnlyReader) -> dict[str, Any]:
    raw = rm.read(ADDR_NF_CTRL, 112)
    u32 = lambda o: struct.unpack_from("<I", raw, o)[0]
    u64 = lambda o: struct.unpack_from("<Q", raw, o)[0]
    magic = u32(0x00)
    bp = u32(0x04)
    br = u32(0x0C)
    drv = u32(0x14)
    return {
        "magic": hex(magic),
        "magic_ok": (magic == MAGIC_CTRL),
        "boot_phase": bp,
        "boot_phase_name": BOOT_PHASE_NAMES.get(bp, str(bp)),
        "safe_bypass": u32(0x08),
        "bypass_reason": br,
        "bypass_reason_name": BYPASS_NAMES.get(br, str(br)),
        "enabled_mask": hex(u32(0x10)),
        "active_drive": "B" if drv == 2 else ("A" if drv == 1 else "NONE"),
        "preferred_drive": u32(0x18),
        "c64_limit": u32(0x1C),
        "c64_used_slots": u32(0x20),
        "c64_head_gen": u32(0x24),
        "c64_commits": u32(0x28),
        "c64_status": u32(0x2C),
        "portrait_on": u32(0x30),
        "save_dirty_mask": hex(u32(0x34)),
        "cfg_saves_ok": u32(0x38),
        "cfg_saves_err": u32(0x3C),
        "xm6_diag_state": u32(0x40),
        "xm6_diag_mask": u32(0x44),
        "card_change_seen": u32(0x48),
        "boot_cfg_loaded": hex(u32(0x4C)),
        "ext_cfg_ctx": hex(u64(0x50)),
        "ext_ui_ctx": hex(u64(0x58)),
        "init_dir_err": u32(0x60),
    }


def resolve_nf_ptrs(rm: ReadOnlyReader) -> dict[str, Any]:
    reg_ptr = rm.u64(ADDR_REGISTRY_ROOT)
    out: dict[str, Any] = {"registry": hex(reg_ptr), "ui": 0, "live_rt": 0, "filmsim": 0, "pb": 0, "nf_ptp": 0}
    if not valid_ram(reg_ptr, 64):
        return out
    reg = rm.read(reg_ptr, 64)
    magic, _ = struct.unpack_from("<II", reg, 0)
    if magic != MAGIC_FXREG:
        return out
    ui_ptr, pb_ptr = struct.unpack_from("<QQ", reg, 8)
    ptp_ptr = struct.unpack_from("<Q", reg, 48)[0]
    out["ui"] = ui_ptr
    out["pb"] = pb_ptr
    out["nf_ptp"] = ptp_ptr
    if valid_ram(ui_ptr, 38440) and rm.u32(ui_ptr) == MAGIC_UI:
        out["live_rt"] = rm.u64(ui_ptr + 8)
        out["filmsim"] = rm.u64(ui_ptr + 38424)
    return out


def decode_ui_state(rm: ReadOnlyReader, ui_ptr: int) -> dict[str, Any]:
    head = rm.read(ui_ptr, 56)
    u32 = lambda b, o: struct.unpack_from("<I", b, o)[0]
    magic = u32(head, 0)
    if magic != MAGIC_UI:
        return {"magic": hex(magic), "magic_ok": False}
    disp_st = u32(head, 40)
    disp_blk = rm.read(ui_ptr + 12288, 32)
    pres_blk = rm.read(ui_ptr + 0x4810, 40)
    tail_blk = rm.read(ui_ptr + 38424, 24)
    if disp_st == 0xFFFFFFFF:
        badge_label = "DETACHED"
    elif disp_st & 0x8:
        badge_label = "ERR"
    elif disp_st & 0x4:
        badge_label = "BUSY"
    elif disp_st & 0x2:
        badge_label = "READY (LIVE)"
    elif disp_st & 0x10:
        badge_label = "WARM"
    elif disp_st & 0x1:
        badge_label = f"PREROLL ({(disp_st >> 8) & 0xF}/12)"
    else:
        badge_label = hex(disp_st)
    return {
        "magic_ok": True,
        "shutdown": u32(head, 24),
        "save_error": u32(head, 28),
        "loaded": u32(head, 32),
        "display_status": hex(disp_st),
        "badge_label": badge_label,
        "live_ready": bool(disp_st != 0xFFFFFFFF and (disp_st & 0x2)),
        "icon_attached": u32(disp_blk, 8),
        "icon_error": u32(disp_blk, 24),
        "icon_presents": u32(pres_blk, 8),
        "icon_refreshes": u32(pres_blk, 12),
        "icon_present_fail": u32(pres_blk, 16),
        "icon_not_current": u32(pres_blk, 20),
        "usb": u32(pres_blk, 24),
        "usb_events": u32(pres_blk, 28),
        "standby_kept": u32(pres_blk, 32),
        "standby_pause": u32(tail_blk, 8),
        "storage_target": u32(tail_blk, 20),
    }


def decode_pb_runtime(rm: ReadOnlyReader, pb_ptr: int) -> dict[str, Any]:
    b0 = rm.read(pb_ptr, 96)
    magic, sz = struct.unpack_from("<II", b0, 0)
    if magic != MAGIC_PB:
        return {"magic": hex(magic), "magic_ok": False, "size": sz}
    u32 = lambda b, o: struct.unpack_from("<I", b, o)[0]
    paths = rm.read(pb_ptr + 232, 256)
    disp = rm.read(pb_ptr + 2080, 24)
    ui_b = rm.read(pb_ptr + 8196, 48)
    nb_b = rm.read(pb_ptr + 9356, 56)
    return {
        "magic_ok": True,
        "size": sz,
        "size_match": (sz == SIZE_PB),
        "started": u32(b0, 40),
        "error": u32(b0, 44),
        "polls": u32(b0, 48),
        "current_id": hex(u32(b0, 52)),
        "frames": u32(b0, 72),
        "playing": u32(b0, 76),
        "native_path": cstr(paths[352 - 232 : 416 - 232]),
        "directory": cstr(paths[416 - 232 : 480 - 232]),
        "badge_attached": u32(disp, 0),
        "ui_presented": u32(ui_b, 12),
        "nb_stage": u32(nb_b, 0),
        "nb_starts": u32(nb_b, 12),
        "nb_w": u32(nb_b, 36),
        "nb_h": u32(nb_b, 40),
        "nb_fail": u32(nb_b, 48),
    }


def decode_layer0(rm: ReadOnlyReader, ptr: int) -> dict[str, Any]:
    raw = rm.read(ptr, 464)
    magic, sz = struct.unpack_from("<II", raw, 0)
    if magic != MAGIC_LAYER0:
        return {"magic": hex(magic), "magic_ok": False, "ctx_size": sz}
    m = raw[8 : 8 + 416]
    u32 = lambda o: struct.unpack_from("<I", m, o)[0]
    i32 = lambda o: struct.unpack_from("<i", m, o)[0]
    u64 = lambda o: struct.unpack_from("<Q", m, o)[0]
    tail = rm.read(ptr + 11424, 88)
    evf_ema, evf_slow, evf_fast, evf_pace30, evf_pace_pad, evf_ticket, _ = struct.unpack_from("<IBBBBII", tail, 0)
    (_, _, _, _, _, evf_skips, evf_switches, lag0_tear, lag0_recycled, _) = struct.unpack_from("<QQIIQIIIIQ", tail, 16)
    ar = u32(272)
    return {
        "magic_ok": True,
        "ctx_size": sz,
        "size_match": (sz == SIZE_LAYER0),
        "active_route": ar,
        "route_name": "EVF" if ar == 3 else ("LCD" if ar == 0 else f"route_{ar}"),
        "online": u32(132),
        "enabled": u32(136),
        "display_ready": u32(140),
        "mode_ok": u32(144),
        "hook_active": u32(148),
        "quarantined": u32(152),
        "surface_bytes": u32(164),
        "fps_milli": u32(288),
        "grades": u32(72),
        "grade_us": u32(76),
        "max_grade_us": u32(80),
        "frame_us": u32(352),
        "max_frame_us": u32(356),
        "overlapped_frames": u32(360),
        "wait_no_bank": u32(332),
        "last_latency_us": u32(96),
        "max_latency_us": u32(100),
        "last_interframe_ms": u32(104),
        "max_interframe_ms": u32(108),
        "disp_calls": u32(16),
        "disp_substituted": u32(20),
        "disp_kept_current": u32(24),
        "disp_stock_pass": u32(28),
        "disp_rejects": u32(32),
        "vsync_ticks": u32(36),
        "vsync_seq": u64(240),
        "last_presented_generation": u64(256),
        "lcd_substituted": u32(276),
        "evf_substituted": u32(280),
        "lcd_hw_current": i32(296),
        "evf_hw_current": i32(300),
        "evf_vsync_seq": u64(304),
        "last_sub_raw_y": hex(u64(224)),
        "last_stock_y": hex(u64(232)),
        "enqueue_seen": u32(44),
        "enqueue_copied": u32(48),
        "last_copy_us": u32(376),
        "last_lut_us": u32(380),
        "last_hdf_us": u32(384),
        "last_grain_us": u32(388),
        "last_clean_us": u32(392),
        "live_reuse_hits": u32(396),
        "live_reuse_misses": u32(400),
        "smp_helpers_online": u32(404),
        "errors": u32(120),
        "last_result": i32(124),
        "pool_result": i32(128),
        "evf_ema_frame_us": evf_ema,
        "evf_src_120hz": bool(evf_fast & 0x80),
        "evf_vsync_120hz": bool(evf_pace_pad & 0x80),
        "evf_pace_30": evf_pace30,
        "evf_pace_skips": evf_skips,
        "evf_pace_switches": evf_switches,
        "lag0_tear_drops": lag0_tear,
        "lag0_recycled_skips": lag0_recycled,
    }


def decode_lut_core(rm: ReadOnlyReader, ptr: int) -> dict[str, Any]:
    p0 = rm.read(ptr, 32)
    magic, _, active, gen, _, xm6_mode = struct.unpack_from("<IIIIiB", p0, 0)
    if magic != MAGIC_LUTCORE:
        return {"magic": hex(magic), "magic_ok": False}
    mid = rm.read(ptr + 1636, 212)
    path = cstr(mid[0:64])
    st = struct.unpack_from("<8I", mid, 1712 - 1636)
    return {
        "magic_ok": True,
        "active": active,
        "generation": gen,
        "xm6_mode": xm6_mode,
        "active_path": path,
        "stats": {
            "prepare_ok": st[0], "prepare_fail": st[1],
            "nv16_neon": st[2], "nv16_scalar": st[3], "nv16_xm6": st[4],
            "nv12_neon": st[5], "nv12_scalar": st[6],
        },
    }


def decode_xm6_bridge(rm: ReadOnlyReader, ptr: int) -> dict[str, Any]:
    head = rm.read(ptr, 72)
    hu32 = lambda o: struct.unpack_from("<I", head, o)[0]
    return {
        "xm6_busy": hu32(16),
        "breaker_tripped": hu32(20),
        "diag_ran": hu32(36),
        "diag_passed": hu32(40),
        "last_err": hu32(44),
        "last_dsp_status": hex(hu32(48)),
        "last_still_ms": hu32(52),
        "last_live_us": hu32(56),
        "still_ok": hu32(60),
        "live_ok": hu32(64),
        "fallback_cnt": hu32(68),
    }


def decode_filmsim(rm: ReadOnlyReader, ptr: int) -> dict[str, Any]:
    b0 = rm.read(ptr, 312)
    magic, sz = struct.unpack_from("<II", b0, 0)
    if magic != MAGIC_FILMSIM:
        return {"magic": hex(magic), "magic_ok": False, "size": sz}
    u32 = lambda buf, o: struct.unpack_from("<I", buf, o)[0]
    u64 = lambda buf, o: struct.unpack_from("<Q", buf, o)[0]
    cfg_raw = b0[64:128]
    b_mid = rm.read(ptr + 4020, 100)
    b_tail = rm.read(ptr + 9440, 104)
    tb = u32(b_mid, 4100 - 4020)
    hdf_style = cfg_raw[30]
    return {
        "magic_ok": True,
        "size": sz,
        "size_match": (sz == SIZE_FILMSIM),
        "stopped": u32(b0, 8),
        "cfg_active": u32(b0, 16),
        "dormant": u32(b0, 20),
        "cfg": {
            "film_style": cfg_raw[16],
            "zf_intensity": cfg_raw[17],
            "zf_size": cfg_raw[18],
            "zf_blur_mode": cfg_raw[19],
            "hdf_level": cfg_raw[25],
            "hdf_style": hdf_style,
            "hdf_style_name": HDF_STYLE_NAMES.get(hdf_style, f"style_{hdf_style}"),
            "live_link": cfg_raw[26],
            "apply_mode": cfg_raw[27],
            "xm6_mode": cfg_raw[28],
            "wysiwyg_preview": cfg_raw[29],
        },
        "live_applied": u32(b0, 208),
        "live_skipped": u32(b0, 212),
        "photo0_completed": u32(b_mid, 12),
        "photo0_bypassed": u32(b_mid, 16),
        "photo0_failed": u32(b_mid, 20),
        "pool_suspended": u32(b_mid, 4096 - 4020),
        "lv_tb_slots": [TB_STATE_NAMES.get((tb >> (s * 3)) & 7, "?") for s in range(3)],
        "l0_feed_pushes": u64(b_tail, 9536 - 9440),
    }


def decode_live_runtime(rm: ReadOnlyReader, ptr: int) -> dict[str, Any]:
    hdr = rm.read(ptr, 8)
    magic, sz = struct.unpack_from("<II", hdr, 0)
    if magic != MAGIC_LIVERT:
        return {"magic": hex(magic), "magic_ok": False, "size": sz}
    b_cap = rm.read(ptr + 1620, 340)
    b_str = rm.read(ptr + 12632, 240)
    b_aud = rm.read(ptr + 19216, 24)
    prog12 = rm.u32(ptr + 21936)
    cu32 = lambda o: struct.unpack_from("<I", b_cap, o - 1620)[0]
    cu64 = lambda o: struct.unpack_from("<Q", b_cap, o - 1620)[0]
    su32 = lambda o: struct.unpack_from("<I", b_str, o - 12632)[0]
    su64 = lambda o: struct.unpack_from("<Q", b_str, o - 12632)[0]
    return {
        "magic_ok": True,
        "size": sz,
        "capture_phase": cu32(1620),
        "requested": cu32(1728),
        "task_started": cu32(1732),
        "full_presses": cu64(1760),
        "writer_returns": cu64(1768),
        "last_native_path": cstr(b_cap[1832 - 1620 : 1864 - 1620]),
        "transaction_count": cu32(1952),
        "transaction_error": cu32(1956),
        "width": su32(12632),
        "height": su32(12636),
        "encoded": su64(12712),
        "encode_last_us": su64(12736),
        "effective_fps_milli": su64(12760),
        "ring_fill": su64(12768),
        "stream_error": su32(12864),
        "preroll_progress_12": prog12 & 0xF,
        "audio": dict(zip(("phase", "error", "starts", "tracks", "skipped", "warm"),
                          struct.unpack("<6I", b_aud))),
    }


def decode_flight_ring(rm: ReadOnlyReader, cntfrq: int = 0) -> dict[str, Any]:
    head = rm.u64(V71R7_DRAM_FLIGHT_HEAD_VA)
    ring = rm.read(V71R7_DRAM_FLIGHT_RING_VA, 64 * 32)
    recs = []
    for i in range(64):
        tick, ev, cf, seq, a, b, c, _ = struct.unpack_from("<QHHIIIII", ring, i * 32)
        if ev == 0 and seq == 0 and tick == 0:
            continue
        row: dict[str, Any] = {
            "slot": i, "seq": seq, "tick": tick, "event": ev,
            "event_name": FLIGHT_EVENT_NAMES.get(ev, f"EV_{ev}"),
            "core_flags": hex(cf), "a": a, "b": b, "c": c,
        }
        if cntfrq > 0:
            row["boot_ms"] = round(tick * 1000.0 / cntfrq, 2)
        recs.append(row)
    recs.sort(key=lambda r: (r["seq"], r["tick"]))
    wd = rm.read(V71R7_DRAM_WATCHDOG_VA, 32)
    wd_magic, wd_stalled, wd_dumps, wd_err, wd_tick = struct.unpack_from("<4IQ", wd, 0)
    return {
        "head": head,
        "total_nonzero": len(recs),
        "last_24": recs[-24:],
        "all_records": recs,
        "watchdog": {
            "magic": hex(wd_magic), "stalled_slots": wd_stalled,
            "dumps_written": wd_dumps, "last_err": wd_err, "last_dump_tick": wd_tick,
        },
    }


# ============================================================================
# DRAM Framebuffer & Display Surface Discovery
# ============================================================================
def discover_surfaces(rm: ReadOnlyReader, l0_ptr: int) -> dict[str, Any]:
    """Discover all valid DRAM display surfaces (Layer0 graded, stock ISP, evidence, OSD)."""
    info: dict[str, Any] = {
        "l0_ptr": hex(l0_ptr),
        "active_route": 0,
        "route_name": "LCD",
        "evidence": {"ready": 0},
        "banks": [],
        "history": {"LCD": [], "EVF": []},
        "disp": {},
        "candidates": {"graded": None, "stock": None, "osd_yyuv": None},
    }

    # 1. Read Nikon stock DISP (0xA02E70C98) & DISP_PROGRAMMED (0xA02E78C88)
    try:
        disp_hdr = rm.read(ADDR_DISP, 32)
        disp_status_lcd = struct.unpack_from("<I", disp_hdr, 0)[0]
        disp_status_evf = struct.unpack_from("<I", disp_hdr, 12)[0]
        layer0_en = rm.u32(ADDR_DISP + 0x248)
        disp_state = rm.u32(ADDR_DISP + 0xC60)
        lcd_desc_y, lcd_desc_uv = struct.unpack("<QQ", rm.read(ADDR_DISP + 0xC78 + 0x110, 16))
        evf_desc_y, evf_desc_uv = struct.unpack("<QQ", rm.read(ADDR_DISP + 0x1AE8 + 0x110, 16))
        prog_ptrs = struct.unpack("<8Q", rm.read(ADDR_DISP_PROGRAMMED, 64))

        lcd_raw_y = to_raw_dram(lcd_desc_y, LCD_W * LCD_H)
        lcd_raw_uv = to_raw_dram(lcd_desc_uv, LCD_W * LCD_H // 2)
        evf_raw_y = to_raw_dram(evf_desc_y, EVF_W * EVF_H)
        evf_raw_uv = to_raw_dram(evf_desc_uv, EVF_W * EVF_H // 2)

        info["disp"] = {
            "status_lcd": disp_status_lcd,
            "status_evf": disp_status_evf,
            "layer0_enabled": layer0_en,
            "disp_state": disp_state,
            "lcd_cache_y": hex(lcd_raw_y),
            "lcd_cache_uv": hex(lcd_raw_uv),
            "evf_cache_y": hex(evf_raw_y),
            "evf_cache_uv": hex(evf_raw_uv),
            "programmed_ptrs": [hex(p) for p in prog_ptrs[:5]],
        }

        # Scan DISP + 0x318..+0x6D8 (LCD/EVF OSD descriptors) for YYUV+Alpha (1024x682) pair
        osd_scan = rm.read(ADDR_DISP + 0x318, 0x3C0)
        osd_raw_addrs = []
        for off in range(0, len(osd_scan) - 8, 8):
            val = struct.unpack_from("<Q", osd_scan, off)[0]
            raw = to_raw_dram(val, LCD_W * LCD_H)
            if raw:
                osd_raw_addrs.append((off, raw))
        raw_set = {a for _, a in osd_raw_addrs}
        for off, a in osd_raw_addrs:
            expected_alpha = a + LCD_W * LCD_H * 2
            if expected_alpha in raw_set and valid_ram(expected_alpha, LCD_W * LCD_H):
                info["candidates"]["osd_yyuv"] = {
                    "source": "disp_osd_yyuv",
                    "width": LCD_W, "height": LCD_H,
                    "color_addr": hex(a), "alpha_addr": hex(expected_alpha),
                    "color_raw": a, "alpha_raw": expected_alpha,
                    "disp_off": hex(0x318 + off),
                }
                break
    except Exception as exc:
        info["disp"]["error"] = str(exc)

    # 2. Inspect Layer0Ctx (active_route, banks, history, evidence)
    active_route = 0
    if valid_ram(l0_ptr, SIZE_LAYER0) and rm.u32(l0_ptr) == MAGIC_LAYER0:
        m_head = rm.read(l0_ptr, 464)
        active_route = struct.unpack_from("<I", m_head, L0_OFF_METRICS + 272)[0]
        last_sub_raw_y = to_raw_dram(struct.unpack_from("<Q", m_head, L0_OFF_LAST_SUB_RAW_Y)[0], LCD_W * LCD_H)
        last_stock_y = to_raw_dram(struct.unpack_from("<Q", m_head, L0_OFF_LAST_STOCK_Y)[0], LCD_W * LCD_H)
        lcd_hw_cur = struct.unpack_from("<i", m_head, L0_OFF_LCD_HW_CUR)[0]
        evf_hw_cur = struct.unpack_from("<i", m_head, L0_OFF_EVF_HW_CUR)[0]
        vsync_seq = struct.unpack_from("<Q", m_head, L0_OFF_METRICS + 240)[0]
        last_pres_gen = struct.unpack_from("<Q", m_head, L0_OFF_METRICS + 256)[0]

        is_evf = (active_route == 3)
        w, h, priv_uv_off = (EVF_W, EVF_H, EVF_UV_OFF) if is_evf else (LCD_W, LCD_H, LCD_UV_OFF)
        info["active_route"] = active_route
        info["route_name"] = "EVF" if is_evf else "LCD"
        info["vsync_seq"] = vsync_seq
        info["last_presented_generation"] = last_pres_gen
        info["lcd_hw_current"] = lcd_hw_cur
        info["evf_hw_current"] = evf_hw_cur
        info["last_sub_raw_y"] = hex(last_sub_raw_y)
        info["last_stock_y"] = hex(last_stock_y)

        # Evidence header (24 B at l0_ptr + 464)
        ev_hdr = rm.read(l0_ptr + L0_OFF_EVIDENCE, 24)
        ev_ready, ev_gen, ev_stamp, ev_cmode, ev_route = struct.unpack("<IIQII", ev_hdr)
        info["evidence"] = {
            "ready": ev_ready, "generation": ev_gen, "stamp": ev_stamp,
            "copy_mode": ev_cmode, "route": ev_route,
            "route_name": "EVF" if ev_route == 3 else "LCD",
        }

        # Banks[0..4] (5 * 72 = 360 B at l0_ptr + 11064)
        banks_raw = rm.read(l0_ptr + L0_OFF_BANKS, L0_BANK_COUNT * L0_BANK_STRIDE)
        banks = []
        for i in range(L0_BANK_COUNT):
            st, tick, gen, raw_y_val, cpu_y_val, cap_ms = struct.unpack_from("<IIQQQQ", banks_raw, i * L0_BANK_STRIDE)
            raw_y = to_raw_dram(raw_y_val, w * h) or to_raw_dram(cpu_y_val, w * h)
            banks.append({
                "index": i,
                "state": st,
                "state_name": BANK_STATE_NAMES.get(st, str(st)),
                "ticket": tick,
                "generation": gen,
                "raw_y": raw_y,
                "raw_y_hex": hex(raw_y),
                "raw_y_actual_hex": hex(raw_y_val),
                "cpu_y_hex": hex(cpu_y_val),
                "in_fxp2_ro_window": bool(raw_y),
                "captured_ms": cap_ms,
            })
        info["banks"] = banks

        # Pick best Graded Layer0 bank
        hw_idx = evf_hw_cur if is_evf else lcd_hw_cur
        chosen_bank = None
        if 0 <= hw_idx < L0_BANK_COUNT and banks[hw_idx]["raw_y"]:
            chosen_bank = banks[hw_idx]
        else:
            ready_banks = [b for b in banks if b["raw_y"] and b["state"] in (2, 3)]
            if not ready_banks:
                ready_banks = [b for b in banks if b["raw_y"] and b["generation"] > 0]
            if ready_banks:
                chosen_bank = max(ready_banks, key=lambda b: (b["state"] == 3, b["generation"]))

        if chosen_bank is not None:
            ry = chosen_bank["raw_y"]
            ruv = ry + priv_uv_off
            if valid_ram(ry, w * h) and valid_ram(ruv, w * h // 2):
                info["candidates"]["graded"] = {
                    "source": f"layer0_bank{chosen_bank['index']}_{'evf' if is_evf else 'lcd'}",
                    "width": w, "height": h, "stride": w,
                    "y_addr": ry, "uv_addr": ruv,
                    "y_hex": hex(ry), "uv_hex": hex(ruv),
                    "bank_index": chosen_bank["index"],
                    "bank_state": chosen_bank["state_name"],
                    "generation": chosen_bank["generation"],
                }
        elif last_sub_raw_y and valid_ram(last_sub_raw_y + priv_uv_off, w * h // 2):
            info["candidates"]["graded"] = {
                "source": f"layer0_last_sub_{'evf' if is_evf else 'lcd'}",
                "width": w, "height": h, "stride": w,
                "y_addr": last_sub_raw_y, "uv_addr": last_sub_raw_y + priv_uv_off,
                "y_hex": hex(last_sub_raw_y), "uv_hex": hex(last_sub_raw_y + priv_uv_off),
                "bank_index": -1, "bank_state": "LAST_SUB", "generation": last_pres_gen,
            }

        # RouteState.history[0..7] for LCD (r=0) and EVF (r=1)
        best_hist = None
        for r_idx, r_name in ((0, "LCD"), (1, "EVF")):
            rw, rh = (EVF_W, EVF_H) if r_idx == 1 else (LCD_W, LCD_H)
            h_raw = rm.read(l0_ptr + L0_OFF_ROUTE + r_idx * L0_ROUTE_STRIDE, L0_HISTORY_COUNT * L0_FRAME_META_STRIDE)
            entries = []
            for s_idx in range(L0_HISTORY_COUNT):
                seq, y_v, uv_v, stamp, cap_ms = struct.unpack_from("<QQQQQ", h_raw, s_idx * L0_FRAME_META_STRIDE)
                ry = to_raw_dram(y_v, rw * rh)
                ruv = to_raw_dram(uv_v, rw * rh // 2)
                if seq and ry and ruv:
                    ent = {
                        "slot": s_idx, "route": r_name, "seq": seq,
                        "y_addr": ry, "uv_addr": ruv, "y_hex": hex(ry), "uv_hex": hex(ruv),
                        "width": rw, "height": rh, "stride": rw, "captured_ms": cap_ms,
                    }
                    entries.append(ent)
            entries.sort(key=lambda e: e["seq"])
            info["history"][r_name] = entries[-3:]
            if entries and ((r_idx == 1) == is_evf or best_hist is None):
                best_hist = entries[-1]

        if best_hist is not None:
            info["candidates"]["stock"] = {
                "source": f"layer0_history_{best_hist['route'].lower()}",
                "width": best_hist["width"], "height": best_hist["height"], "stride": best_hist["stride"],
                "y_addr": best_hist["y_addr"], "uv_addr": best_hist["uv_addr"],
                "y_hex": best_hist["y_hex"], "uv_hex": best_hist["uv_hex"],
                "seq": best_hist["seq"],
            }
        elif last_stock_y and valid_ram(last_stock_y + STOCK_SRC_UV_OFF, w * h // 2):
            info["candidates"]["stock"] = {
                "source": f"layer0_last_stock_{'evf' if is_evf else 'lcd'}",
                "width": w, "height": h, "stride": w,
                "y_addr": last_stock_y, "uv_addr": last_stock_y + STOCK_SRC_UV_OFF,
                "y_hex": hex(last_stock_y), "uv_hex": hex(last_stock_y + STOCK_SRC_UV_OFF),
                "seq": 0,
            }

    # Fallback stock ISP candidate from DISP cache descriptor (works even when Layer0 is off!)
    if info["candidates"]["stock"] is None:
        disp = info["disp"]
        is_evf = (info["active_route"] == 3)
        pairs = (
            [("disp_evf_cache", EVF_W, EVF_H, int(disp.get("evf_cache_y", "0x0"), 16), int(disp.get("evf_cache_uv", "0x0"), 16)),
             ("disp_lcd_cache", LCD_W, LCD_H, int(disp.get("lcd_cache_y", "0x0"), 16), int(disp.get("lcd_cache_uv", "0x0"), 16))]
            if is_evf else
            [("disp_lcd_cache", LCD_W, LCD_H, int(disp.get("lcd_cache_y", "0x0"), 16), int(disp.get("lcd_cache_uv", "0x0"), 16)),
             ("disp_evf_cache", EVF_W, EVF_H, int(disp.get("evf_cache_y", "0x0"), 16), int(disp.get("evf_cache_uv", "0x0"), 16))]
        )
        for tag, pw, ph, py, puv in pairs:
            if valid_ram(py, pw * ph) and valid_ram(puv, pw * ph // 2):
                info["candidates"]["stock"] = {
                    "source": tag, "width": pw, "height": ph, "stride": pw,
                    "y_addr": py, "uv_addr": puv, "y_hex": hex(py), "uv_hex": hex(puv), "seq": 0,
                }
                break

    return info


# ============================================================================
# Vectorized Z8 Hardware NV12 -> RGB & Evidence Decoders
# ============================================================================
def nv12_to_rgb(y_plane: np.ndarray, uv_plane: np.ndarray) -> np.ndarray:
    """Exact Nikon Z8 full-range BT.601 NV12 -> RGB888 integer math (nikon-z8-lab.c:5373-5378)."""
    h, w = y_plane.shape
    vy = y_plane.astype(np.int32)
    vu = uv_plane[:, 0::2].astype(np.int32) - 128
    vv = uv_plane[:, 1::2].astype(np.int32) - 128
    vu2 = np.repeat(np.repeat(vu, 2, axis=0), 2, axis=1)[:h, :w]
    vv2 = np.repeat(np.repeat(vv, 2, axis=0), 2, axis=1)[:h, :w]
    r = np.clip(vy + ((359 * vv2 + 128) >> 8), 0, 255).astype(np.uint8)
    g = np.clip(vy - ((88 * vu2 + 183 * vv2 + 128) >> 8), 0, 255).astype(np.uint8)
    b = np.clip(vy + ((454 * vu2 + 128) >> 8), 0, 255).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


def decode_evidence_images(raw: bytes) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    ready, gen, stamp, copy_mode, route = struct.unpack_from("<IIQII", raw, 0)
    quads = np.frombuffer(raw, dtype=np.uint8, offset=24, count=L0_EVIDENCE_ROWS * L0_EVIDENCE_COLS * 12)
    quads = quads.reshape(L0_EVIDENCE_ROWS, L0_EVIDENCE_COLS, 12)

    def unpack_half(qoff: int) -> np.ndarray:
        y = np.zeros((L0_EVIDENCE_ROWS * 2, L0_EVIDENCE_COLS * 2), dtype=np.uint8)
        uv = np.zeros((L0_EVIDENCE_ROWS, L0_EVIDENCE_COLS * 2), dtype=np.uint8)
        y[0::2, 0::2] = quads[:, :, qoff + 0]
        y[0::2, 1::2] = quads[:, :, qoff + 1]
        y[1::2, 0::2] = quads[:, :, qoff + 2]
        y[1::2, 1::2] = quads[:, :, qoff + 3]
        uv[:, 0::2] = quads[:, :, qoff + 4]
        uv[:, 1::2] = quads[:, :, qoff + 5]
        return nv12_to_rgb(y, uv)

    before = unpack_half(0)
    after = unpack_half(6)
    diff = after.astype(np.int16) - before.astype(np.int16)
    meta = {
        "ready": ready, "generation": gen, "stamp": stamp,
        "copy_mode": copy_mode, "route": route,
        "route_name": "EVF" if route == 3 else "LCD",
        "mean_abs_drgb": [round(float(np.mean(np.abs(diff[:, :, c]))), 2) for c in range(3)],
        "max_pos_drgb": [int(np.max(diff[:, :, c])) for c in range(3)],
        "max_abs_drgb": [int(np.max(np.abs(diff[:, :, c]))) for c in range(3)],
    }
    return before, after, meta


def rgb_stats(rgb: np.ndarray) -> dict[str, Any]:
    out: dict[str, Any] = {"shape": list(rgb.shape)}
    for idx, ch in enumerate(("R", "G", "B")):
        a = rgb[:, :, idx]
        out[ch] = {
            "min": int(a.min()), "mean": round(float(a.mean()), 2),
            "p99": round(float(np.percentile(a, 99)), 2), "max": int(a.max()),
        }
    out["nonzero_ratio"] = round(float(np.count_nonzero(rgb) / rgb.size), 4)
    return out


# ============================================================================
# Snapshot & Readout Operations
# ============================================================================
def take_telemetry_snapshot(rm: ReadOnlyReader, ptrs: dict[str, Any], idx: int = 0) -> dict[str, Any]:
    csl_magic, csl_drv = struct.unpack("<II", rm.read(ADDR_CSL1, 8))
    csl_ch = "A" if csl_drv in (1, 65) else ("B" if csl_drv in (2, 66) else str(csl_drv))
    anc = rm.read(V71R7_DRAM_ANCHOR_VA, 72)
    magic, flags, lut_ptr, l0_ptr, menu_ptr, permit, gen, xm6_ptr = struct.unpack_from("<IIQQQIIQ", anc, 0)
    lut_master, lut_mask, xm6_m, _, _ = struct.unpack_from("<BBBBI", anc, 48)
    lang_code = rm.u32(ADDR_LANG) & 0xFF
    cont_mode = rm.u32(ADDR_CONT_MODE)

    snap: dict[str, Any] = {
        "idx": idx,
        "ts": time.time(),
        "mono": time.monotonic(),
        "build_id": hex(rm.u32(ADDR_BUILD_ID)),
        "lang": {"code": lang_code, "label": LANG_NAMES.get(lang_code, hex(lang_code))},
        "release_mode": {"code": cont_mode, "label": CONT_MODE_NAMES.get(cont_mode, str(cont_mode))},
        "menu": decode_menu_state(rm),
        "stock_errors": decode_stock_errors(rm),
        "panel_bank_l0": rm.u32(ADDR_PANEL_BANK_L0),
        "panel_bank_r5": rm.u32(ADDR_PANEL_BANK_R5),
        "standby_quiesce": rm.u32(ADDR_STANDBY_QUIESCE),
        "xm6_hw_state": rm.u32(ADDR_XM6_STATE),
        "xm6_fw_loaded": rm.read(ADDR_XM6_LOADED, 1)[0],
        "xm6_loader_fault": rm.read(ADDR_XM6_FAULT, 1)[0],
        "csl1": {"magic": hex(csl_magic), "raw_drive": csl_drv, "drive": csl_ch},
        "nf_ctrl": decode_nf_ctrl(rm),
        "sq": decode_sq_state(rm),
        "anchor": {
            "magic": hex(magic), "magic_ok": (magic == MAGIC_ANCHOR),
            "flags": hex(flags), "lut_ctx": hex(lut_ptr), "l0_ctx": hex(l0_ptr),
            "menu_ctx": hex(menu_ptr), "xm6_bridge": hex(xm6_ptr),
            "lut_master_on": lut_master, "lut_stage_mask": lut_mask,
            "xm6_mode": xm6_m, "active_generation": gen,
        },
    }
    if valid_ram(ptrs["ui"], 38440):
        snap["ui_state"] = decode_ui_state(rm, ptrs["ui"])
    if valid_ram(ptrs["live_rt"], SIZE_LIVERT):
        snap["live_rt"] = decode_live_runtime(rm, ptrs["live_rt"])
    if valid_ram(ptrs["pb"], SIZE_PB):
        snap["pb_rt"] = decode_pb_runtime(rm, ptrs["pb"])
    if valid_ram(ptrs["filmsim"], SIZE_FILMSIM):
        snap["filmsim"] = decode_filmsim(rm, ptrs["filmsim"])
    if valid_ram(l0_ptr, SIZE_LAYER0):
        snap["layer0"] = decode_layer0(rm, l0_ptr)
    if valid_ram(lut_ptr, SIZE_LUTCORE):
        snap["lut_core"] = decode_lut_core(rm, lut_ptr)
    if valid_ram(xm6_ptr, 72):
        snap["xm6_bridge"] = decode_xm6_bridge(rm, xm6_ptr)
    return snap


def run_selftest_ro(client: Client, dbg: RtosDebug) -> dict[str, str]:
    results: dict[str, str] = {}

    def expect_reject(name: str, fn, allowed_codes=(1, 5)):
        try:
            fn()
            raise AssertionError(f"SECURITY FAILURE: {name} was unexpectedly permitted!")
        except BackendError as exc:
            if exc.code not in allowed_codes:
                raise AssertionError(f"{name}: unexpected backend error {exc.code}") from exc
            results[name] = f"REJECTED (backend_err={exc.code})"
        except RuntimeError as exc:
            results[name] = f"BLOCKED_CLIENT ({exc})"

    expect_reject("ram_write_subop3", lambda: dbg.write(ADDR_NF_CTRL, b"\x00\x00\x00\x00"), (5,))
    expect_reject("translate_at_subop1", lambda: dbg.translate(ADDR_NF_CTRL, False), (5,))
    expect_reject("rtos_shell_subop4", lambda: dbg.job_status(), (5,))
    expect_reject("linux_bridge_op6", lambda: client.query(6, b""), (5,))
    expect_reject("mmio_read_0x15431000", lambda: dbg.read(0x15431000, 4), (1,))
    expect_reject("unmapped_read_0xA40000000", lambda: dbg.read(0xA40000000, 4), (1,))

    # Host-side read-only PTP contract verification (no packets sent to camera)
    for cname, op, params, payload, maximum in (
        ("std_ptp_set_prop_0x1016", 0x1016, (0x500F,), b"\x40\x00", 0),
        ("std_ptp_initiate_capture_0x100E", 0x100E, (0, 0), None, 0),
        ("std_ptp_delete_object_0x100B", 0x100B, (1,), None, 0),
    ):
        try:
            validate_transfer(op, params, payload, maximum)
            raise AssertionError(f"SECURITY FAILURE: {cname} was permitted by host contract!")
        except ValueError as exc:
            results[cname] = f"BLOCKED_HOST_CONTRACT ({exc})"
    return results


def read_nv12_fast(rm: ReadOnlyReader, cand: dict[str, Any], row_step: int = 8) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """Strided readout: every row_step-th Y row (even) + matching UV row across full width."""
    w, h, stride = cand["width"], cand["height"], cand["stride"]
    y_addr, uv_addr = cand["y_addr"], cand["uv_addr"]
    y_rows = list(range(0, h, row_step))
    n_rows = len(y_rows)
    y_buf = np.zeros((n_rows, w), dtype=np.uint8)
    uv_buf = np.zeros((n_rows, w), dtype=np.uint8)

    rm.reset_stats()
    t0 = time.monotonic()
    last_pct = -1
    for i, r in enumerate(y_rows):
        y_buf[i, :] = np.frombuffer(rm.read(y_addr + r * stride, w), dtype=np.uint8)
        uv_buf[i, :] = np.frombuffer(rm.read(uv_addr + (r // 2) * stride, w), dtype=np.uint8)
        pct = ((i + 1) * 100) // n_rows
        if pct >= last_pct + 25 or i + 1 == n_rows:
            last_pct = pct
            dt = max(time.monotonic() - t0, 1e-6)
            print(f"  [fast:{cand['source']}] {pct:3d}% ({i+1}/{n_rows} rows) "
                  f"{rm.chunks_read/dt:.1f} chunks/s, {rm.bytes_read/1024/dt:.1f} KB/s", flush=True)
    dt = max(time.monotonic() - t0, 1e-6)

    # Decode row-matched Y + UV directly (each sampled Y row has its exact matching UV row)
    vy = y_buf.astype(np.int32)
    vu = uv_buf[:, 0::2].astype(np.int32) - 128
    vv = uv_buf[:, 1::2].astype(np.int32) - 128
    vu2 = np.repeat(vu, 2, axis=1)[:, :w]
    vv2 = np.repeat(vv, 2, axis=1)[:, :w]
    r_ch = np.clip(vy + ((359 * vv2 + 128) >> 8), 0, 255).astype(np.uint8)
    g_ch = np.clip(vy - ((88 * vu2 + 183 * vv2 + 128) >> 8), 0, 255).astype(np.uint8)
    b_ch = np.clip(vy + ((454 * vu2 + 128) >> 8), 0, 255).astype(np.uint8)
    rgb_sub = np.stack([r_ch, g_ch, b_ch], axis=-1)
    rgb_aspect = np.array(Image.fromarray(rgb_sub).resize((w, h), Image.Resampling.BILINEAR))

    stats = {
        "mode": "fast", "row_step": row_step, "sampled_rows": n_rows,
        "elapsed_s": round(dt, 3), "chunks": rm.chunks_read, "bytes": rm.bytes_read,
        "chunks_per_s": round(rm.chunks_read / dt, 2),
        "kb_per_s": round(rm.bytes_read / 1024.0 / dt, 2),
        "rgb_stats": rgb_stats(rgb_sub),
    }
    return rgb_sub, rgb_aspect, stats


def read_nv12_roi(rm: ReadOnlyReader, cand: dict[str, Any],
                  rx: int, ry: int, rw: int, rh: int) -> tuple[np.ndarray, bytes, dict[str, Any]]:
    """1:1 native-resolution lossless DRAM crop of [rx:rx+rw, ry:ry+rh]."""
    w, h, stride = cand["width"], cand["height"], cand["stride"]
    rx = max(0, min(rx & ~1, w - 2))
    ry = max(0, min(ry & ~1, h - 2))
    rw = max(2, min(rw & ~1, w - rx))
    rh = max(2, min(rh & ~1, h - ry))
    y_addr, uv_addr = cand["y_addr"], cand["uv_addr"]

    y_buf = bytearray()
    uv_buf = bytearray()
    rm.reset_stats()
    t0 = time.monotonic()
    total_rows = rh + rh // 2
    done = 0
    last_pct = -1

    for row in range(ry, ry + rh):
        y_buf.extend(rm.read(y_addr + row * stride + rx, rw))
        done += 1
        pct = (done * 100) // total_rows
        if pct >= last_pct + 25:
            last_pct = pct
            dt = max(time.monotonic() - t0, 1e-6)
            print(f"  [roi:{cand['source']}] {pct:3d}% ({done}/{total_rows} rows) "
                  f"{rm.chunks_read/dt:.1f} chunks/s, {rm.bytes_read/1024/dt:.1f} KB/s", flush=True)
    for row in range(ry // 2, (ry + rh) // 2):
        uv_buf.extend(rm.read(uv_addr + row * stride + rx, rw))
        done += 1
        pct = (done * 100) // total_rows
        if pct >= last_pct + 25 or done == total_rows:
            last_pct = pct
            dt = max(time.monotonic() - t0, 1e-6)
            print(f"  [roi:{cand['source']}] {pct:3d}% ({done}/{total_rows} rows) "
                  f"{rm.chunks_read/dt:.1f} chunks/s, {rm.bytes_read/1024/dt:.1f} KB/s", flush=True)

    dt = max(time.monotonic() - t0, 1e-6)
    y_arr = np.frombuffer(y_buf, dtype=np.uint8).reshape(rh, rw)
    uv_arr = np.frombuffer(uv_buf, dtype=np.uint8).reshape(rh // 2, rw)
    rgb = nv12_to_rgb(y_arr, uv_arr)
    stats = {
        "mode": "roi", "roi": [rx, ry, rw, rh],
        "elapsed_s": round(dt, 3), "chunks": rm.chunks_read, "bytes": rm.bytes_read,
        "chunks_per_s": round(rm.chunks_read / dt, 2),
        "kb_per_s": round(rm.bytes_read / 1024.0 / dt, 2),
        "rgb_stats": rgb_stats(rgb),
    }
    return rgb, bytes(y_buf) + bytes(uv_buf), stats


def read_nv12_full(rm: ReadOnlyReader, cand: dict[str, Any]) -> tuple[np.ndarray, bytes, dict[str, Any]]:
    """Full 1:1 uncompressed DRAM NV12 frame dump (sequential 1008-byte chunks)."""
    w, h, stride = cand["width"], cand["height"], cand["stride"]
    y_bytes = stride * h
    uv_bytes = stride * (h // 2)
    total = y_bytes + uv_bytes

    rm.reset_stats()
    t0 = time.monotonic()
    last_pct = [-1]

    def on_prog(base: int):
        def _cb(done: int, _plane_total: int) -> None:
            pct = ((base + done) * 100) // total
            if pct >= last_pct[0] + 10 or base + done == total:
                last_pct[0] = pct
                dt = max(time.monotonic() - t0, 1e-6)
                print(f"  [full:{cand['source']}] {pct:3d}% ({(base+done)/1024:.0f}/{total/1024:.0f} KB) "
                      f"{rm.chunks_read/dt:.1f} chunks/s, {rm.bytes_read/1024/dt:.1f} KB/s", flush=True)
        return _cb

    y_raw = rm.read(cand["y_addr"], y_bytes, progress_cb=on_prog(0))
    uv_raw = rm.read(cand["uv_addr"], uv_bytes, progress_cb=on_prog(y_bytes))
    dt = max(time.monotonic() - t0, 1e-6)

    y_arr = np.frombuffer(y_raw, dtype=np.uint8).reshape(h, stride)[:, :w]
    uv_arr = np.frombuffer(uv_raw, dtype=np.uint8).reshape(h // 2, stride)[:, :w]
    rgb = nv12_to_rgb(y_arr, uv_arr)
    stats = {
        "mode": "full", "width": w, "height": h, "stride": stride,
        "elapsed_s": round(dt, 3), "chunks": rm.chunks_read, "bytes": rm.bytes_read,
        "chunks_per_s": round(rm.chunks_read / dt, 2),
        "kb_per_s": round(rm.bytes_read / 1024.0 / dt, 2),
        "rgb_stats": rgb_stats(rgb),
    }
    return rgb, y_raw + uv_raw, stats


def make_ab_diff_image(before: np.ndarray, after: np.ndarray, scale: int = 1) -> Image.Image:
    diff = np.abs(after.astype(np.int16) - before.astype(np.int16))
    diff_amp = np.clip(diff * 4, 0, 255).astype(np.uint8)
    panel = np.concatenate([before, after, diff_amp], axis=1)
    im = Image.fromarray(panel)
    if scale > 1:
        im = im.resize((im.width * scale, im.height * scale), Image.Resampling.NEAREST)
    return im


def diagnose_handshake_error(transport: Any, exc: Exception) -> dict[str, Any]:
    ident = getattr(transport, "identity", None)
    mode = getattr(transport, "transport_mode", "unknown")
    msg = (
        f"Camera connected via {mode} ({ident}), but FXP2 handshake failed: {type(exc).__name__}: {exc}. "
        "Likely causes: (1) Camera meter/standby timer went to sleep — half-press shutter to wake; "
        "(2) Card missing FENESTRA/ directory or SAFE.FLAG active (0 B Safe Bypass); "
        "(3) Camera is running stock Nikon firmware without Pure EL1 +USB responder."
    )
    return {"connected_identity": ident, "transport_mode": mode, "error": str(exc), "diagnosis": msg}


def main() -> int:
    ap = argparse.ArgumentParser(description="Nikon Z8 Direct-Connect Read-Only Live Debug & DRAM Framebuffer Tool")
    ap.add_argument("--transport", choices=("auto", "usb", "wpd-bridge"), default=None,
                    help="USB transport mode (default: auto = PyUSB if attached, else WSL->Win WPD bridge)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_ro = sub.add_parser("selftest-ro", help="Verify firmware rejects writes, AT, shell, Linux bridge & MMIO")
    p_ro.add_argument("--out", type=Path, default=None)

    p_tel = sub.add_parser("telemetry", help="Capture full kernel telemetry, menu stack, error log & Flight Ring")
    p_tel.add_argument("--count", type=int, default=1)
    p_tel.add_argument("--interval", type=float, default=0.5)
    p_tel.add_argument("--out", type=Path, default=None)

    p_grab = sub.add_parser("grab-dram", help="Dump lossless DRAM framebuffer ground truth over USB-C FXP2")
    p_grab.add_argument("--out-dir", type=Path, required=True)
    p_grab.add_argument("--source", choices=("auto", "graded", "stock", "both"), default="auto")
    p_grab.add_argument("--mode", choices=("evidence", "fast", "roi", "full"), default="fast")
    p_grab.add_argument("--roi", type=str, default=None, help="X,Y,W,H crop for --mode roi (default centered 256x256)")
    p_grab.add_argument("--row-step", type=int, default=8, help="Row stride for --mode fast (default 8)")

    p_scr = sub.add_parser(
        "grab-screen",
        help="Capture 100% display-exact Rear LCD (V6.6 Layer0 + OSD), EVF, and Top Shoulder LCD",
    )
    p_scr.add_argument("--out-dir", type=Path, required=True)
    p_scr.add_argument(
        "--target",
        choices=("auto", "lcd", "evf", "toplcd", "all"),
        default="all",
        help="Display target to capture (default: all = LCD + EVF + Top-LCD + overview)",
    )
    p_scr.add_argument(
        "--mode",
        choices=("fast", "full"),
        default="full",
        help="Capture resolution/speed: full (1:1 lossless sparse OSD + full NV12) or fast (strided preview)",
    )
    p_scr.add_argument("--row-step", type=int, default=4, help="Row stride for --mode fast (default 4)")
    p_scr.add_argument(
        "--wait-evf",
        type=float,
        default=0.0,
        help="Seconds to wait for EVF eye sensor (0xA02810470 == 1) when capturing EVF",
    )
    p_scr.add_argument("--no-grade", action="store_true", help="Skip V6.6 Layer0 host grading (use raw ISP NV12)")
    p_scr.add_argument(
        "--assets-root",
        type=Path,
        default=None,
        help="Optional path to local LUT/ZF_GRAIN.BIN directory (auto-detected by default)",
    )

    p_peek = sub.add_parser("peek", help="Read-only DRAM/ROM memory peek")
    p_peek.add_argument("address", type=lambda s: int(s, 0))
    p_peek.add_argument("length", type=lambda s: int(s, 0))
    p_peek.add_argument("--out", type=Path, default=None)

    args = ap.parse_args()

    with open_transport(mode=args.transport) as transport:
        client = Client(transport)
        try:
            hello = client.hello()
        except (PtpError, BackendError) as exc:
            diag = diagnose_handshake_error(transport, exc)
            print(json.dumps(diag, indent=2, ensure_ascii=False))
            return 2

        rm = ReadOnlyReader(client)
        transport_mode = getattr(transport, "transport_mode", "unknown")
        transport_ident = getattr(transport, "identity", None)

        if args.cmd == "selftest-ro":
            res = run_selftest_ro(client, rm.debug)
            out = {
                "transport_mode": transport_mode,
                "transport_identity": transport_ident,
                "build_id": hex(rm.u32(ADDR_BUILD_ID)),
                "readonly_selftest_passed": True,
                "checks": res,
            }
            text = json.dumps(out, indent=2, ensure_ascii=False)
            if args.out:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(text + "\n", encoding="utf-8")
            print(text)
            return 0

        if args.cmd == "peek":
            data = rm.read(args.address, args.length)
            if args.out:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_bytes(data)
                print(json.dumps({"address": hex(args.address), "bytes": len(data),
                                  "output": str(args.out.resolve())}, indent=2))
            else:
                for off in range(0, len(data), 16):
                    chunk = data[off : off + 16]
                    hx = " ".join(f"{b:02x}" for b in chunk)
                    asc = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
                    print(f"{args.address + off:010x}: {hx:<47s}  |{asc}|")
            return 0

        if args.cmd == "telemetry":
            el1_regs = rm.debug.registers()
            cntpct = int(el1_regs["CNTPCT_EL0"], 16)
            cntfrq = int(el1_regs["CNTFRQ_EL0"], 16)
            uptime_s = round(cntpct / cntfrq, 2) if cntfrq else 0.0
            st_raw = client.query(1)
            st_words = struct.unpack("<8I", st_raw) if len(st_raw) == 32 else ()
            ptrs = resolve_nf_ptrs(rm)
            l0_ptr = rm.u64(V71R7_DRAM_ANCHOR_VA + 16) if rm.u32(V71R7_DRAM_ANCHOR_VA) == MAGIC_ANCHOR else 0
            surfaces = discover_surfaces(rm, l0_ptr)

            snaps = []
            for i in range(args.count):
                s = take_telemetry_snapshot(rm, ptrs, idx=i)
                snaps.append(s)
                nf = s.get("nf_ctrl") or {}
                l0 = s.get("layer0") or {}
                fs = (s.get("filmsim") or {}).get("cfg") or {}
                lc = s.get("lut_core") or {}
                mn = s.get("menu") or {}
                se = s.get("stock_errors") or {}
                print(
                    f"[{i+1}/{args.count}] bid={s['build_id']} via={transport_mode} "
                    f"card={nf.get('active_drive')} menu={mn.get('page_hex')}({mn.get('page_name')})[{mn.get('selected')}/{mn.get('count')}] "
                    f"err_nz={se.get('err_nz')} route={l0.get('route_name')} fps={l0.get('fps_milli')} "
                    f"frame_us={l0.get('frame_us')}(cp={l0.get('last_copy_us')},lut={l0.get('last_lut_us')},"
                    f"hdf={l0.get('last_hdf_us')},grn={l0.get('last_grain_us')}) "
                    f"hdf={fs.get('hdf_style_name')}/L{fs.get('hdf_level')} grn={fs.get('zf_intensity')} "
                    f"lut={lc.get('active')}:{lc.get('active_path', '')} xm6={s.get('xm6_hw_state')}",
                    flush=True,
                )
                if i + 1 < args.count:
                    time.sleep(args.interval)

            flight = decode_flight_ring(rm, cntfrq=cntfrq)
            display_osd = read_display_osd_state(rm)
            toplcd = read_toplcd_state(transport, rm=rm, snap=snaps[-1] if snaps else None)
            print(
                f"[display] active={display_osd.get('active_unit', '?').upper()} "
                f"osd={display_osd.get('osd_width')}x{display_osd.get('osd_height')} "
                f"rect={display_osd.get('video_rect')} | "
                f"[toplcd] {toplcd.get('exposure_mode')} {toplcd.get('shutter')} "
                f"{toplcd.get('aperture')} {'ISO-A ' if toplcd.get('iso_auto') else 'ISO'}"
                f"{toplcd.get('iso_live') or toplcd.get('iso_base')} "
                f"AF={toplcd.get('focus_mode')} {toplcd.get('image_area')}/{toplcd.get('compression')} "
                f"WB={toplcd.get('white_balance')} Batt={toplcd.get('battery_pct')}%"
                f"{' PD=ON' if toplcd.get('usb_power_delivery') else ''} "
                f"Rem={toplcd.get('remaining_shots')}",
                flush=True,
            )
            report = {
                "schema": "z8-realcam-livedebug/v1",
                "transport_mode": transport_mode,
                "transport_identity": transport_ident,
                "hello": hello,
                "ptp_status": {
                    "firmware_code": st_words[0], "active": st_words[1],
                    "capabilities": hex(st_words[2]), "build_id": hex(st_words[3]),
                    "boot_phase": st_words[4] & 0xFF, "safe_bypass": (st_words[4] >> 8) & 0xFF,
                    "executions": st_words[5], "rejected": st_words[6], "ctrl_magic": hex(st_words[7]),
                } if st_words else st_raw.hex(),
                "el1_registers": el1_regs,
                "uptime_s": uptime_s,
                "ptrs": {k: (hex(v) if isinstance(v, int) else v) for k, v in ptrs.items()},
                "surfaces": surfaces,
                "display_osd": display_osd,
                "toplcd": toplcd,
                "flight": flight,
                "snaps": snaps,
            }
            if args.out:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                print(f"SAVED TELEMETRY: {args.out}")
            else:
                print(json.dumps(report, indent=2, ensure_ascii=False))
            return 0

        if args.cmd == "grab-screen":
            out_dir: Path = args.out_dir
            out_dir.mkdir(parents=True, exist_ok=True)
            t_start = time.monotonic()
            ptrs = resolve_nf_ptrs(rm)
            l0_ptr = rm.u64(V71R7_DRAM_ANCHOR_VA + 16) if rm.u32(V71R7_DRAM_ANCHOR_VA) == MAGIC_ANCHOR else 0
            pre_snap = take_telemetry_snapshot(rm, ptrs, idx=0)

            receipt: dict[str, Any] = {
                "schema": "z8-screen-capture/v1",
                "transport_mode": transport_mode,
                "transport_identity": transport_ident,
                "build_id": pre_snap["build_id"],
                "target": args.target,
                "mode": args.mode,
                "grade_enabled": not args.no_grade,
                "menu_pre": pre_snap["menu"],
                "filmsim_pre": (pre_snap.get("filmsim") or {}).get("cfg"),
                "lut_pre": (pre_snap.get("lut_core") or {}).get("active_path"),
                "captures": {},
                "files": {},
            }

            if args.target == "all":
                # If user asked to wait for EVF eye sensor, capture EVF first while active
                display_order = ("evf", "lcd") if args.wait_evf > 0 else ("lcd", "evf")
            elif args.target in ("auto", "lcd", "evf"):
                display_order = (args.target,)
            else:
                display_order = ()

            for disp_target in display_order:
                wait_s = args.wait_evf if disp_target == "evf" else 0.0
                cap = capture_display_screen(
                    rm,
                    pre_snap,
                    ptrs,
                    l0_ptr,
                    out_dir,
                    target=disp_target,
                    mode=args.mode,
                    row_step=args.row_step,
                    enable_grade=not args.no_grade,
                    wait_evf_s=wait_s,
                    assets_root=args.assets_root,
                )
                cap_key = cap["target"]
                receipt["captures"][cap_key] = cap

            if args.target in ("toplcd", "all"):
                print("Capturing [TOPLCD] live shooting parameters via read-only PTP + DRAM...", flush=True)
                toplcd_state = read_toplcd_state(transport, rm=rm, snap=pre_snap)
                toplcd_files = render_toplcd_images(toplcd_state, out_dir)
                p_top_json = out_dir / "toplcd_state.json"
                p_top_json.write_text(
                    json.dumps(toplcd_state, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
                )
                receipt["captures"]["toplcd"] = {
                    "state": toplcd_state,
                    "files": {**toplcd_files, "state_json": str(p_top_json)},
                }

            if args.target == "all":
                lcd_cap = receipt["captures"].get("lcd") or {}
                evf_cap = receipt["captures"].get("evf") or {}
                top_cap = receipt["captures"].get("toplcd") or {}
                lcd_f = (lcd_cap.get("files") or {}).get("exact_screen") or (lcd_cap.get("files") or {}).get("retained_screen")
                evf_f = (evf_cap.get("files") or {}).get("exact_screen") or (evf_cap.get("files") or {}).get("retained_screen")
                top_f = (
                    (top_cap.get("files") or {}).get("preview_504x432")
                    or (top_cap.get("files") or {}).get("preview_432x504")
                )
                top_st = top_cap.get("state") or {}
                lut_name = Path(str(receipt.get("lut_pre") or "Stock").replace("\\", "/")).stem
                fs_pre = receipt.get("filmsim_pre") or {}
                summary = (
                    f"Nikon Z8 Multi-Screen Capture ({pre_snap['build_id']} | mode={args.mode}) | "
                    f"{top_st.get('exposure_mode', '?')} {top_st.get('shutter', '?')} {top_st.get('aperture', '?')} "
                    f"ISO{top_st.get('iso_live') or top_st.get('iso_base', '?')} | "
                    f"LUT={lut_name} | {fs_pre.get('hdf_style_name', 'Off')}/L{fs_pre.get('hdf_level', 0)} | "
                    f"Grain={fs_pre.get('zf_intensity', 0)}"
                )
                p_over = out_dir / "z8_multiscreen_overview.png"
                make_multiscreen_overview(
                    Path(lcd_f) if lcd_f else None,
                    Path(evf_f) if evf_f else None,
                    Path(top_f) if top_f else None,
                    summary,
                    p_over,
                )
                receipt["files"]["multiscreen_overview"] = str(p_over)

            post_snap = take_telemetry_snapshot(rm, ptrs, idx=1)
            receipt["elapsed_total_s"] = round(time.monotonic() - t_start, 3)
            receipt["stock_errors_post"] = post_snap["stock_errors"]
            p_rcpt = out_dir / "screen_capture_receipt.json"
            p_rcpt.write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            receipt["files"]["receipt_json"] = str(p_rcpt)
            print(f"SAVED SCREEN CAPTURE RECEIPT: {p_rcpt} (total {receipt['elapsed_total_s']}s)", flush=True)
            return 0

        # grab-dram
        out_dir: Path = args.out_dir
        out_dir.mkdir(parents=True, exist_ok=True)
        ptrs = resolve_nf_ptrs(rm)
        l0_ptr = rm.u64(V71R7_DRAM_ANCHOR_VA + 16) if rm.u32(V71R7_DRAM_ANCHOR_VA) == MAGIC_ANCHOR else 0
        pre_snap = take_telemetry_snapshot(rm, ptrs, idx=0)
        surfaces = discover_surfaces(rm, l0_ptr)

        receipt: dict[str, Any] = {
            "schema": "z8-dram-capture/v1",
            "transport_mode": transport_mode,
            "transport_identity": transport_ident,
            "build_id": pre_snap["build_id"],
            "mode": args.mode,
            "requested_source": args.source,
            "menu_pre": pre_snap["menu"],
            "filmsim_pre": (pre_snap.get("filmsim") or {}).get("cfg"),
            "lut_pre": (pre_snap.get("lut_core") or {}).get("active_path"),
            "layer0_pre": {
                k: (pre_snap.get("layer0") or {}).get(k)
                for k in ("route_name", "fps_milli", "grades", "disp_substituted", "vsync_seq", "last_presented_generation")
            },
            "surfaces": surfaces,
            "outputs": {},
        }

        if args.mode == "evidence":
            if not valid_ram(l0_ptr, SIZE_LAYER0) or rm.u32(l0_ptr) != MAGIC_LAYER0:
                print("ERROR: Layer0Ctx not active in DRAM; cannot read Layer0Evidence.", file=sys.stderr)
                (out_dir / "capture_receipt.json").write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + "\n")
                return 3
            rm.reset_stats()
            t0 = time.monotonic()
            raw_ev = rm.read(l0_ptr + L0_OFF_EVIDENCE, L0_EVIDENCE_BYTES)
            dt = max(time.monotonic() - t0, 1e-6)
            (out_dir / "evidence_raw.bin").write_bytes(raw_ev)
            before, after, ev_meta = decode_evidence_images(raw_ev)
            ev_meta["elapsed_s"] = round(dt, 3)
            ev_meta["chunks"] = rm.chunks_read
            ev_meta["kb_per_s"] = round(rm.bytes_read / 1024.0 / dt, 2)
            receipt["outputs"]["evidence"] = ev_meta
            if ev_meta["ready"]:
                Image.fromarray(before).save(out_dir / "evidence_64x48_before.png")
                Image.fromarray(after).save(out_dir / "evidence_64x48_after.png")
                make_ab_diff_image(before, after, scale=6).save(out_dir / "evidence_ab_compare.png")
                print(f"SAVED evidence_ab_compare.png (ready={ev_meta['ready']} gen={ev_meta['generation']} "
                      f"mean_|dRGB|={ev_meta['mean_abs_drgb']} max_+dRGB={ev_meta['max_pos_drgb']} in {dt:.2f}s)")
            else:
                print("INFO: Layer0Evidence ready=0 (no Layer0 graded preview frame captured yet).")
            (out_dir / "capture_receipt.json").write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + "\n")
            return 0

        # Resolve target sources for fast / roi / full
        c_graded = surfaces["candidates"]["graded"]
        c_stock = surfaces["candidates"]["stock"]
        targets: list[tuple[str, dict[str, Any]]] = []
        if args.source == "graded":
            if c_graded:
                targets.append(("graded", c_graded))
        elif args.source == "stock":
            if c_stock:
                targets.append(("stock", c_stock))
        elif args.source == "both":
            if c_stock:
                targets.append(("stock", c_stock))
            if c_graded and (not c_stock or c_graded["y_addr"] != c_stock["y_addr"]):
                targets.append(("graded", c_graded))
        else:  # auto
            if c_graded:
                targets.append(("graded", c_graded))
            elif c_stock:
                targets.append(("stock", c_stock))

        if not targets:
            print("ERROR: No active NV12 LiveView surface found in Layer0Ctx or DISP! "
                  f"Camera menu={pre_snap['menu']}", file=sys.stderr)
            (out_dir / "capture_receipt.json").write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + "\n")
            return 4

        captured_rgb: dict[str, np.ndarray] = {}
        for label, cand in targets:
            print(f"Capturing [{args.mode}] from {label} ({cand['source']} "
                  f"{cand['width']}x{cand['height']} Y={cand['y_hex']} UV={cand['uv_hex']})...", flush=True)
            if args.mode == "fast":
                rgb_sub, rgb_aspect, st = read_nv12_fast(rm, cand, row_step=args.row_step)
                sub_p = out_dir / f"{label}_fast_subsampled.png"
                asp_p = out_dir / f"{label}_fast_preview.png"
                Image.fromarray(rgb_sub).save(sub_p)
                Image.fromarray(rgb_aspect).save(asp_p)
                st["files"] = {"subsampled": str(sub_p), "preview": str(asp_p)}
                receipt["outputs"][label] = st
                captured_rgb[label] = rgb_aspect
            elif args.mode == "roi":
                if args.roi:
                    rx, ry, rw, rh = [int(v.strip()) for v in args.roi.split(",")]
                else:
                    rw, rh = 256, 256
                    rx, ry = (cand["width"] - rw) // 2, (cand["height"] - rh) // 2
                rgb, raw_nv12, st = read_nv12_roi(rm, cand, rx, ry, rw, rh)
                png_p = out_dir / f"{label}_roi_1to1.png"
                bin_p = out_dir / f"{label}_roi_raw.nv12"
                Image.fromarray(rgb).save(png_p)
                bin_p.write_bytes(raw_nv12)
                st["files"] = {"png": str(png_p), "raw_nv12": str(bin_p)}
                receipt["outputs"][label] = st
                captured_rgb[label] = rgb
            elif args.mode == "full":
                rgb, raw_nv12, st = read_nv12_full(rm, cand)
                png_p = out_dir / f"{label}_full_1to1.png"
                bin_p = out_dir / f"{label}_full_raw.nv12"
                Image.fromarray(rgb).save(png_p)
                bin_p.write_bytes(raw_nv12)
                st["files"] = {"png": str(png_p), "raw_nv12": str(bin_p)}
                receipt["outputs"][label] = st
                captured_rgb[label] = rgb

        if "stock" in captured_rgb and "graded" in captured_rgb and captured_rgb["stock"].shape == captured_rgb["graded"].shape:
            ab_p = out_dir / f"ab_compare_{args.mode}.png"
            make_ab_diff_image(captured_rgb["stock"], captured_rgb["graded"]).save(ab_p)
            diff = captured_rgb["graded"].astype(np.int16) - captured_rgb["stock"].astype(np.int16)
            receipt["outputs"]["ab_compare"] = {
                "file": str(ab_p),
                "mean_abs_drgb": [round(float(np.mean(np.abs(diff[:, :, c]))), 2) for c in range(3)],
                "max_pos_drgb": [int(np.max(diff[:, :, c])) for c in range(3)],
            }
            print(f"SAVED A/B comparison: {ab_p}")

        post_snap = take_telemetry_snapshot(rm, ptrs, idx=1)
        receipt["layer0_post"] = {
            k: (post_snap.get("layer0") or {}).get(k)
            for k in ("route_name", "fps_milli", "grades", "disp_substituted", "vsync_seq", "last_presented_generation")
        }
        rec_p = out_dir / "capture_receipt.json"
        rec_p.write_text(json.dumps(receipt, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"SAVED RECEIPT: {rec_p}")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
