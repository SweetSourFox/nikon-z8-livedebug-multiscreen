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
  telemetry     Read EL1 regs, active menu stack, Nikon error log, Flight Ring,
                SMP RTOS tasks, heartbeats, IoGate, NEON sentinel, Layer0/FilmSim/LUT/XM6/
                LivePhoto/S&Q states, active Display OSD metadata & Top Shoulder LCD params
  logs          Real-time kernel state & multi-ring log diagnostics (EL1, SMP RTOS tasks,
                8-slot heartbeats, Flight Ring, FXCRASH, LiveRuntime stream.log/crumbs/vring)
                with optional --watch live streaming tail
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
ADDR_PER_CPU_TBL          = 0xA04983220
ADDR_EXC_FRAME_TBL        = 0xA04B6FB50
ADDR_GLOBAL_SPINLOCK      = 0xA04B70510
ADDR_CSL1                 = 0xA1171B000
ADDR_STANDBY_QUIESCE      = 0xA1171B050
ADDR_REGISTRY_ROOT        = 0xA1171B080
ADDR_NF_CTRL              = 0xA1171B090
ADDR_LIVE_TWIN            = 0xA1171B100
ADDR_LIVE_PAIR_Q          = 0xA1171B200
ADDR_SQ_STATE             = 0xA1171B800
V71R7_DRAM_ANCHOR_VA      = 0xA11640000
V71R7_DRAM_IO_GATE_VA     = 0xA11640040
V71R7_DRAM_NEON_SENTINEL_VA = 0xA11640080
V71R7_DRAM_FLIGHT_RING_VA = 0xA11641000
V71R7_DRAM_FLIGHT_HEAD_VA = 0xA11641800
V71R7_DRAM_HEARTBEATS_VA  = 0xA11641808
V71R7_DRAM_WATCHDOG_VA    = 0xA11641908
V71R7_DRAM_FLIGHT_PRIV_VA = 0xA11641940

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
MAGIC_LIVE_TWIN   = 0x4E575754  # "TWWN"
MAGIC_LIVE_PAIR_Q = 0x5152504C  # "LPRQ"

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
HDF_STYLE_NAMES = {0: "Standard", 1: "BlackMist", 2: "WhiteMist", 3: "RedHalation", 4: "HalationAura"}

HB_SLOT_NAMES = {
    0: "JPEG_LANE0", 1: "JPEG_LANE1", 2: "JPEG_HELPER1", 3: "JPEG_HELPER2",
    4: "REAR_STEP", 5: "REAR_HELPER1", 6: "REAR_HELPER2", 7: "WORKER",
}
HB_STAGE_NAMES = {
    0: "IDLE", 1: "JPEG_QUEUE_WAIT", 2: "JPEG_SMP_DISPATCH", 3: "JPEG_GRADE",
    4: "JPEG_SMP_JOIN", 5: "JPEG_CACHE_MAINT", 6: "JPEG_ENCODE_STAGED",
    7: "JPEG_ENCODE_STOCK", 8: "JPEG_XM6", 9: "REAR_COPY", 10: "REAR_GRADE",
    11: "REAR_JOIN", 12: "WORKER_CARD_IO", 13: "WORKER_STEP",
    14: "REAR_HDF_GRAIN", 15: "POOL_SUSPEND",
}
HB_CARD_AUX_NAMES = {
    0: "NONE", 1: "CARD_DRIVE", 2: "CARD_OPEN", 3: "CARD_READ", 4: "CARD_WRITE",
    5: "CARD_CLOSE", 6: "CARD_REMOVE", 7: "CARD_RENAME", 8: "DIR_OPEN",
    9: "DIR_NEXT", 10: "DIR_CLOSE", 11: "CARD_CLEAN", 12: "CRASH_WRITE",
}
SMP_PHASE_NAMES = {
    0: "DEAD", 1: "PARKED", 2: "QUEUED", 3: "ACTIVE", 4: "QUARANTINED", 5: "QUAR_DRAINED",
}
NEON_STATUS_NAMES = {0: "UNAVAILABLE", 1: "PASS", 2: "FAILED"}
LIVE_EV_NAMES = {
    1: "EV_PRESS", 2: "EV_ACCEPT", 3: "EV_SHORT", 4: "EV_IGNORED", 5: "EV_SOFT_CANCEL",
    6: "EV_RELEASE", 7: "EV_C0", 8: "EV_POOL", 9: "EV_GEOMETRY", 10: "EV_ALLOC",
    11: "EV_FREEZE", 12: "EV_FREEZE_FAIL", 13: "EV_MUX_BEGIN", 14: "EV_MUX_END",
    15: "EV_WRITER", 16: "EV_READY", 17: "EV_ENC_ERR", 18: "EV_MUX_ABORT",
    19: "EV_NOTREADY", 20: "EV_ICON", 21: "EV_MUX_STAGE", 22: "EV_DCIM", 23: "EV_UI",
    24: "EV_FLAG", 25: "EV_MODE", 26: "EV_W5", 27: "EV_LOGSAVE", 28: "EV_VIEW",
    29: "EV_PB", 30: "EV_AUDIO", 31: "EV_SHUTTER", 32: "EV_DIAG1", 33: "EV_DIAG2",
    34: "EV_DIAG3", 40: "EV_RESUME", 41: "EV_WARM", 42: "EV_MUX_PAUSE",
}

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
        "breadcrumbs": [], "breadcrumb_trail": "0x0(取景 / LiveView)",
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
        max_lvls = min(count, 16)
        breadcrumbs: list[dict[str, Any]] = []
        for lvl in range(max_lvls):
            page_ptr = to_raw_dram(rm.u64(data + lvl * stride), 96)
            if not page_ptr:
                continue
            pg = rm.read(page_ptr, 96)
            identity = struct.unpack_from("<I", pg, 0)[0]
            page_id = identity >> 16
            raw_sel = struct.unpack_from("<H", pg, 50)[0] + struct.unpack_from("<H", pg, 88)[0]
            desc_ptr = struct.unpack_from("<Q", pg, 80)[0]
            desc_raw = to_raw_dram(desc_ptr, 64)
            if not desc_raw and valid_read_addr(desc_ptr, 64):
                desc_raw = desc_ptr
            size = rm.u16(desc_raw + 32) if desc_raw else 0
            breadcrumbs.append({
                "level": lvl,
                "page_id": page_id,
                "page_hex": hex(page_id),
                "page_name": PAGE_NAMES.get(page_id, f"Page {page_id:#x}"),
                "selected": raw_sel,
                "count": size,
            })
        if breadcrumbs:
            top = breadcrumbs[-1]
            trail = " > ".join(
                f"{b['page_hex']}({b['page_name']})[{b['selected']}/{b['count']}]"
                if b["count"]
                else f"{b['page_hex']}({b['page_name']})[{b['selected']}]"
                for b in breadcrumbs
            )
            out.update({
                "page_id": top["page_id"],
                "page_hex": top["page_hex"],
                "page_name": top["page_name"],
                "selected": top["selected"],
                "count": top["count"],
                "breadcrumbs": breadcrumbs,
                "breadcrumb_trail": trail,
            })
    except Exception as exc:
        out["decode_error"] = str(exc)
    return out


def decode_el1_arch_state(el1_regs: dict[str, str]) -> dict[str, Any]:
    """Decode raw ARM64 EL1 system register hex values into human-readable CPU/MMU state."""
    def _hex(name: str) -> int | None:
        v = el1_regs.get(name)
        if v is None:
            return None
        try:
            return int(v, 16)
        except Exception:
            return None

    out: dict[str, Any] = {}
    cur_el = _hex("CurrentEL")
    if cur_el is not None:
        el = (cur_el >> 2) & 3
        out["current_el"] = f"EL{el}"
        out["current_el_num"] = el

    daif = _hex("DAIF")
    if daif is not None:
        d_m = bool((daif >> 9) & 1)
        a_m = bool((daif >> 8) & 1)
        i_m = bool((daif >> 7) & 1)
        f_m = bool((daif >> 6) & 1)
        out["daif"] = {
            "raw": hex(daif),
            "D_debug_masked": d_m,
            "A_serror_masked": a_m,
            "I_irq_masked": i_m,
            "F_fiq_masked": f_m,
            "irq_enabled": not i_m,
            "fiq_enabled": not f_m,
        }

    sctlr = _hex("SCTLR_EL1")
    if sctlr is not None:
        out["sctlr_el1"] = {
            "raw": hex(sctlr),
            "mmu_enabled": bool(sctlr & 1),
            "dcache_enabled": bool(sctlr & (1 << 2)),
            "icache_enabled": bool(sctlr & (1 << 12)),
            "wxn": bool(sctlr & (1 << 19)),
        }

    tcr = _hex("TCR_EL1")
    if tcr is not None:
        t0sz = tcr & 0x3F
        t1sz = (tcr >> 16) & 0x3F
        tg0 = {0: "4KB", 1: "64KB", 2: "16KB"}.get((tcr >> 14) & 3, "?")
        tg1 = {1: "16KB", 2: "4KB", 3: "64KB"}.get((tcr >> 30) & 3, "?")
        ips = {0: 32, 1: 36, 2: 40, 3: 42, 4: 44, 5: 48, 6: 52}.get((tcr >> 32) & 7, 0)
        out["tcr_el1"] = {
            "raw": hex(tcr),
            "t0sz": t0sz,
            "t1sz": t1sz,
            "va_bits_ttbr0": 64 - t0sz,
            "va_bits_ttbr1": 64 - t1sz,
            "tg0": tg0,
            "tg1": tg1,
            "ips_pa_bits": ips,
        }

    for k in ("TTBR0_EL1", "TTBR1_EL1", "VBAR_EL1", "MAIR_EL1", "TPIDRRO_EL0", "TPIDR_EL0", "MPIDR_EL1", "MIDR_EL1"):
        if k in el1_regs:
            out[k.lower()] = el1_regs[k]

    cntfrq = _hex("CNTFRQ_EL0") or 0
    cntpct = _hex("CNTPCT_EL0") or 0
    uptime_s = round(cntpct / cntfrq, 3) if cntfrq > 0 else 0.0
    h = int(uptime_s // 3600)
    m = int((uptime_s % 3600) // 60)
    s = uptime_s % 60.0
    out["timer"] = {
        "cntfrq_hz": cntfrq,
        "cntpct_ticks": cntpct,
        "uptime_s": round(uptime_s, 2),
        "uptime_hms": f"{h:02d}:{m:02d}:{s:05.2f}",
    }
    return out


def decode_heartbeats(rm: ReadOnlyReader, cntpct: int = 0, cntfrq: int = 0) -> dict[str, Any]:
    """Decode all 8 per-core FxZ8Heartbeat slots at 0xA11641808 (8 x 32 B)."""
    raw = rm.read(V71R7_DRAM_HEARTBEATS_VA, 8 * 32)
    slots: list[dict[str, Any]] = []
    active_cnt = 0
    stalled_cnt = 0
    for idx in range(8):
        stage, cap_num, core, aux, enter_tick, progress_tick = struct.unpack_from("<4I2Q", raw, idx * 32)
        busy = bool(enter_tick & (1 << 63))
        enter_clean = enter_tick & ((1 << 63) - 1)
        cpu = f"CPU{core - 1}" if 1 <= core <= 4 else "idle"
        age_ms = None
        if cntfrq > 0 and progress_tick > 0 and cntpct >= progress_tick:
            age_ms = round((cntpct - progress_tick) * 1000.0 / cntfrq, 2)
        stalled = bool(busy and stage != 0 and age_ms is not None and age_ms > 2000.0)
        if busy or stage != 0:
            active_cnt += 1
        if stalled:
            stalled_cnt += 1
        row: dict[str, Any] = {
            "slot": idx,
            "name": HB_SLOT_NAMES.get(idx, f"SLOT_{idx}"),
            "stage": stage,
            "stage_name": HB_STAGE_NAMES.get(stage, f"STAGE_{stage}"),
            "busy": busy,
            "cap_num": cap_num,
            "core": core,
            "cpu": cpu,
            "aux": aux,
            "aux_name": HB_CARD_AUX_NAMES.get(aux, str(aux)) if idx == 7 else str(aux),
            "enter_tick": enter_clean,
            "progress_tick": progress_tick,
            "age_ms": age_ms,
            "stalled": stalled,
        }
        slots.append(row)
    return {
        "active_count": active_cnt,
        "stalled_count": stalled_cnt,
        "slots": slots,
    }


def decode_kernel_gates(rm: ReadOnlyReader) -> dict[str, Any]:
    """Decode atomic FxZ8LutIoGate (0xA11640040) and V71r7NeonSentinelState (0xA11640080)."""
    st = rm.u64(V71R7_DRAM_IO_GATE_VA)
    io_gate = {
        "raw": hex(st),
        "epoch": st >> 32,
        "open": bool(st & 1),
        "stopped": bool(st & 0x80000000),
        "early_off": bool(st & 0x04000000),
        "frame_leases": (st & 0x78000000) >> 27,
        "helper_jpeg_busy": bool(st & 0x01000000),
        "helper_rear_busy": bool(st & 0x02000000),
        "card_io_refs": (st & 0x00FFFFFE) >> 1,
    }
    ns_magic, ns_status, ns_runs, ns_fails, ns_ok, _ = struct.unpack(
        "<6I", rm.read(V71R7_DRAM_NEON_SENTINEL_VA, 24)
    )
    neon_sentinel = {
        "magic": hex(ns_magic),
        "magic_ok": (ns_magic == MAGIC_ANCHOR),
        "status_code": ns_status,
        "status_name": NEON_STATUS_NAMES.get(ns_status, str(ns_status)),
        "probe_runs": ns_runs,
        "fail_count": ns_fails,
        "probed_ok": ns_ok,
    }
    return {"io_gate": io_gate, "neon_sentinel": neon_sentinel}


def decode_smp_pool(rm: ReadOnlyReader, lut_ptr: int) -> dict[str, Any]:
    """Decode V71r7SmpPool & Nikon RTOS helper task IDs at LutCoreCtx + 1792 (compiler-verified)."""
    smp_base = lut_ptr + 1792
    hdr = rm.read(smp_base, 64)
    (
        magic, initialized, stopped, local_lock, jpeg_waiting, rear_preempted_cnt,
        dispatches_jpeg, dispatches_rear, quarantine_cnt, caller_stripes, sync_yields,
        hs0, hs1,
    ) = struct.unpack_from("<13I", hdr, 0)
    # 4 bytes alignment padding at +52..+55 before uint64_t generation at +56
    generation = struct.unpack_from("<Q", hdr, 56)[0]
    helpers_raw = rm.read(smp_base + 896, 2 * 64)
    helpers: list[dict[str, Any]] = []
    for h in range(2):
        off = h * 64
        phase_raw, core, slot, sent_st, task_id, wake_sem = struct.unpack_from("<4I2i", helpers_raw, off)
        stack_raw, job_gen, job_ptr = struct.unpack_from("<3Q", helpers_raw, off + 24)
        phase = phase_raw & 7
        helpers.append({
            "index": h,
            "slot": slot,
            "core": core,
            "cpu": f"CPU{core - 1}" if 1 <= core <= 4 else str(core),
            "phase": phase,
            "phase_name": SMP_PHASE_NAMES.get(phase, str(phase)),
            "phase_gen": phase_raw >> 3,
            "sentinel_status": sent_st,
            "sentinel": NEON_STATUS_NAMES.get(sent_st, str(sent_st)),
            "rtos_task_id": task_id,
            "rtos_wake_sem": wake_sem,
            "stack_raw": hex(stack_raw),
            "job_gen": job_gen,
            "job_ptr": hex(job_ptr),
            "stripes_done": hs0 if h == 0 else hs1,
        })
    return {
        "magic": hex(magic),
        "initialized": initialized,
        "stopped": stopped,
        "local_lock": local_lock,
        "jpeg_waiting": jpeg_waiting,
        "rear_preempted_cnt": rear_preempted_cnt,
        "dispatches_jpeg": dispatches_jpeg,
        "dispatches_rear": dispatches_rear,
        "quarantine_cnt": quarantine_cnt,
        "caller_stripes": caller_stripes,
        "sync_yields": sync_yields,
        "helper_stripes": [hs0, hs1],
        "generation": generation,
        "helpers": helpers,
    }


def decode_nikon_rtos_scheduler(rm: ReadOnlyReader) -> dict[str, Any]:
    """Decode Nikon Z8 C3.11 native 3-core ITRON RTOS scheduler + per-CPU active exception frames."""
    g_spin = rm.u32(ADDR_GLOBAL_SPINLOCK)
    per_cpus = struct.unpack("<3Q", rm.read(ADDR_PER_CPU_TBL, 24))
    exc_ptrs = struct.unpack("<3Q", rm.read(ADDR_EXC_FRAME_TBL, 24))
    cpus: list[dict[str, Any]] = []
    for cpu in range(3):
        tcb, entry, disp, irqd, st, prio = 0, 0, 0, 0, 0, 0
        pva = to_raw_dram(per_cpus[cpu], 0x54)
        if pva:
            blk = rm.read(pva, 0x54)
            tcb = struct.unpack_from("<Q", blk, 0)[0]
            disp = struct.unpack_from("<I", blk, 0x14)[0]
            irqd = struct.unpack_from("<I", blk, 0x50)[0]
            dtcb = to_raw_dram(tcb, 0x30)
            if dtcb:
                tb = rm.read(dtcb, 0x30)
                st, prio = tb[0x18], tb[0x19]
                desc = to_raw_dram(struct.unpack_from("<Q", tb, 0x10)[0], 0x18)
                if desc:
                    entry = rm.u64(desc + 0x10)
        efp = to_raw_dram(exc_ptrs[cpu], 0x110)
        exc_elr = rm.u64(efp + 0x100) if efp else 0
        cpus.append({
            "cpu": f"CPU{cpu}",
            "current_tcb": hex(tcb),
            "task_entry_pc": hex(entry),
            "idle": (tcb == 0),
            "disp_flag": disp,
            "irq_depth": irqd,
            "tcb_state": st,
            "tcb_prio": prio,
            "exc_active": bool(efp),
            "exc_elr": hex(exc_elr) if efp else None,
        })
    return {"global_spinlock": g_spin, "cpus": cpus}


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
        "route_name": "EVF" if ar == 3 else ("LCD" if ar == 0 else ("PAUSED" if ar == 0xFFFFFFFF else f"route_{ar}")),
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
    smp = decode_smp_pool(rm, ptr)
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
        "smp": smp,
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
        core_id = cf & 0xF
        cpu = f"CPU{core_id - 1}" if 1 <= core_id <= 4 else "?"
        flags = [
            name for bit, name in (
                (0x10, "BURST_FALLBACK"),
                (0x20, "DEADLINE"),
                (0x40, "CONTENTION"),
            ) if cf & bit
        ]
        row: dict[str, Any] = {
            "slot": i, "seq": seq, "tick": tick, "event": ev,
            "event_name": FLIGHT_EVENT_NAMES.get(ev, f"EV_{ev}"),
            "core_flags": hex(cf), "core": core_id, "cpu": cpu, "flags": flags,
            "a": a, "b": b, "c": c,
        }
        if cntfrq > 0:
            row["boot_ms"] = round(tick * 1000.0 / cntfrq, 2)
        recs.append(row)
    recs.sort(key=lambda r: (r["seq"], r["tick"]))
    wd = rm.read(V71R7_DRAM_WATCHDOG_VA, 32)
    wd_magic, wd_stalled, wd_dumps, wd_err, wd_tick = struct.unpack_from("<4IQ", wd, 0)

    # Decode V71r7FlightPriv tail (0xA11641940 + 6432) and peek FXCRASH bounce buffer
    priv_tail = rm.read(V71R7_DRAM_FLIGHT_PRIV_VA + 6432, 48)
    ffirst, fpres, pmagic, sslot, sstage, sms, watt, wok, act, _ = struct.unpack("<2Q8I", priv_tail)
    crash_head = rm.read(V71R7_DRAM_FLIGHT_PRIV_VA, 64)
    has_crash = bool(crash_head and crash_head[0] != 0)
    crash_report = ""
    if has_crash:
        crash_report = cstr(rm.read(V71R7_DRAM_FLIGHT_PRIV_VA, 4096))

    return {
        "head": head,
        "total_nonzero": len(recs),
        "last_24": recs[-24:],
        "all_records": recs,
        "watchdog": {
            "magic": hex(wd_magic), "stalled_slots": wd_stalled,
            "dumps_written": wd_dumps, "last_err": wd_err, "last_dump_tick": wd_tick,
        },
        "flight_priv": {
            "magic": hex(pmagic),
            "frozen_first": ffirst,
            "frozen_present": fpres,
            "stall_slot": sslot,
            "stall_slot_name": HB_SLOT_NAMES.get(sslot, str(sslot)) if sms else "NONE",
            "stall_stage": sstage,
            "stall_stage_name": HB_STAGE_NAMES.get(sstage, str(sstage)),
            "stall_ms": sms,
            "write_attempts": watt,
            "write_successes": wok,
            "activity": act,
            "has_crash_dump": has_crash,
            "crash_report": crash_report,
        },
    }


def _decode_ev_ring(buf: bytes, head: int, cap: int, tail_n: int = 24) -> dict[str, Any]:
    """Decode a LiveRuntime struct live_ev[cap] ring (<QIIQ = t_us, type, a, b)."""
    valid: list[dict[str, Any]] = []
    for i in range(cap):
        t_us, ev_type, a, b = struct.unpack_from("<QIIQ", buf, i * 24)
        if t_us == 0 and ev_type == 0:
            continue
        valid.append({
            "slot": i,
            "t_us": t_us,
            "t_s": round(t_us / 1_000_000.0, 3),
            "type": ev_type,
            "type_name": LIVE_EV_NAMES.get(ev_type, f"EV_{ev_type}"),
            "a": a,
            "b": b,
        })
    valid.sort(key=lambda e: (e["t_us"], e["slot"]))
    return {
        "head": head,
        "capacity": cap,
        "total_valid": len(valid),
        "recent": valid[-tail_n:],
    }


def decode_live_logs(rm: ReadOnlyReader, ptrs: dict[str, Any], tail_n: int = 24) -> dict[str, Any]:
    """Decode LiveRuntime in-RAM event rings (stream.log, crumbs, vring), Wave5 mirror,
    flip_obs, LIVE_TWIN, LIVE_PAIR_Q, and Z8NfPtp USB responder telemetry."""
    out: dict[str, Any] = {}
    lr = ptrs.get("live_rt", 0)
    if valid_ram(lr, SIZE_LIVERT) and rm.u32(lr) == MAGIC_LIVERT:
        s_head = rm.u32(lr + 13508)
        s_buf = rm.read(lr + 13520, 128 * 24)
        out["stream_log"] = _decode_ev_ring(s_buf, s_head, 128, tail_n=tail_n)

        ls_head, ls_saves, ls_err, w5_lock = struct.unpack("<4I", rm.read(lr + 19272, 16))
        ls_t = rm.u64(lr + 19296)
        out["log_persist"] = {
            "saved_head": ls_head, "saves": ls_saves, "err": ls_err,
            "w5_close_lock": w5_lock, "saved_t_us": ls_t,
        }

        c_head = rm.u32(lr + 20072)
        c_buf = rm.read(lr + 20080, 32 * 24)
        out["crumbs"] = _decode_ev_ring(c_buf, c_head, 32, tail_n=tail_n)

        v_head = rm.u32(lr + 22016)
        v_buf = rm.read(lr + 22024, 64 * 24)
        out["vring"] = _decode_ev_ring(v_buf, v_head, 64, tail_n=tail_n)

        w5_raw = rm.read(lr + 20992, 40)
        w5_m, w5_str, w5_busy, w5_rel, w5_cfail, w5_ho, w5_arena, w5_inst = struct.unpack("<6I2Q", w5_raw)
        out["w5_mirror"] = {
            "magic": hex(w5_m), "stream": w5_str, "busy": w5_busy,
            "release_req": w5_rel, "close_failed": w5_cfail, "handoffs": w5_ho,
            "arena": hex(w5_arena), "native_instance": hex(w5_inst),
        }

        fo_raw = rm.read(lr + 21248 + 336, 144)
        out["flip_obs"] = {
            "obs_seq": struct.unpack_from("<Q", fo_raw, 0)[0],
            "flip_seq_head": struct.unpack_from("<Q", fo_raw, 48)[0],
            "ring_count": struct.unpack_from("<I", fo_raw, 76)[0],
            "flip_obs_count": struct.unpack_from("<I", fo_raw, 84)[0],
            "interp_pushes": struct.unpack_from("<I", fo_raw, 88)[0],
            "direct_nv12_ok": struct.unpack_from("<I", fo_raw, 92)[0],
            "direct_nv12_retrig": struct.unpack_from("<I", fo_raw, 96)[0],
            "async_harvests": struct.unpack_from("<I", fo_raw, 100)[0],
            "last_w": struct.unpack_from("<I", fo_raw, 104)[0],
            "last_h": struct.unpack_from("<I", fo_raw, 108)[0],
            "flip_dt_us": struct.unpack_from("<I", fo_raw, 124)[0],
        }

    # LIVE_TWIN (0xA1171B100) & LIVE_PAIR_Q (0xA1171B200)
    twin_raw = rm.read(ADDR_LIVE_TWIN, 56)
    tw = struct.unpack_from("<10I2Q", twin_raw, 0)
    out["live_twin"] = {
        "magic": hex(tw[0]), "magic_ok": (tw[0] == MAGIC_LIVE_TWIN),
        "state": tw[1], "epoch": tw[2], "floor": tw[3], "copies": tw[4],
        "errors": tw[5], "timeouts": tw[6], "result": tw[7], "cleanup": tw[8],
        "mov_bytes": tw[11],
    }
    pq_raw = rm.read(ADDR_LIVE_PAIR_Q, 32)
    pq = struct.unpack("<8I", pq_raw)
    out["live_pair_q"] = {
        "magic": hex(pq[0]), "magic_ok": (pq[0] == MAGIC_LIVE_PAIR_Q),
        "seq_next": pq[1], "copies": pq[2], "errors": pq[3],
        "timeouts": pq[4], "pauses": pq[5], "last_rc": pq[6], "active": pq[7],
    }

    ptp_ptr = ptrs.get("nf_ptp", 0)
    if valid_ram(ptp_ptr, 88) and rm.u32(ptp_ptr) == MAGIC_NPTP:
        p_raw = rm.read(ptp_ptr, 88)
        pf = struct.unpack("<12IQ6IQ", p_raw)
        out["nf_ptp"] = {
            "magic_ok": True,
            "struct_bytes": pf[1],
            "enabled": pf[2],
            "generation": pf[3],
            "session_sequence": pf[7],
            "job": pf[8],
            "request_id": pf[9],
            "session": hex(pf[12]),
            "response_bytes": pf[13],
            "executions": pf[14],
            "rejected": pf[15],
            "discarded": pf[16],
            "completion_generation": pf[17],
            "completion_bytes": pf[18],
            "backend_session": hex(pf[19]),
        }
    return out


def format_logs_dashboard(report: dict[str, Any], tail_n: int = 16) -> str:
    """Render a structured, terminal-friendly Nikon Z8 Kernel State & Log Diagnostics report."""
    lines: list[str] = []
    el1 = report.get("el1_arch") or {}
    snap = report.get("snap") or {}
    mn = snap.get("menu") or {}
    l0 = snap.get("layer0") or {}
    lc = snap.get("lut_core") or {}
    smp = lc.get("smp") or {}
    gates = report.get("kernel_gates") or {}
    iog = gates.get("io_gate") or {}
    neon = gates.get("neon_sentinel") or {}
    hb = report.get("heartbeats") or {}
    se = snap.get("stock_errors") or {}
    fl = report.get("flight") or {}
    wd = fl.get("watchdog") or {}
    fp = fl.get("flight_priv") or {}
    ll = report.get("live_logs") or {}
    ptp = ll.get("nf_ptp") or {}
    disp = report.get("display_osd") or {}
    tmr = el1.get("timer") or {}
    daif = el1.get("daif") or {}
    tcr = el1.get("tcr_el1") or {}

    lines.append("=" * 84)
    lines.append(
        f"NIKON Z8 REAL-TIME KERNEL & LOG DIAGNOSTICS  |  Build {snap.get('build_id', '?')}  |  "
        f"Uptime {tmr.get('uptime_hms', '?')} ({tmr.get('uptime_s', 0)}s)"
    )
    lines.append("=" * 84)

    # 1. EL1 / CPU & MMU
    lines.append("[1] ARM64 EL1 CPU / MMU & USB FXP2 Responder")
    lines.append(
        f"    Level={el1.get('current_el', '?')}  "
        f"IRQ={'ON' if daif.get('irq_enabled') else 'MASKED'}  "
        f"FIQ={'ON' if daif.get('fiq_enabled') else 'MASKED'}  "
        f"DAIF={daif.get('raw', '?')}  CNTFRQ={tmr.get('cntfrq_hz', 0)} Hz"
    )
    if tcr:
        lines.append(
            f"    TCR_EL1={tcr.get('raw')}  VA0={tcr.get('va_bits_ttbr0')}b({tcr.get('tg0')})  "
            f"VA1={tcr.get('va_bits_ttbr1')}b({tcr.get('tg1')})  PA={tcr.get('ips_pa_bits')}b"
        )
    lines.append(
        f"    TTBR0={el1.get('ttbr0_el1', '?')}  TTBR1={el1.get('ttbr1_el1', '?')}  "
        f"VBAR={el1.get('vbar_el1', '?')}  MAIR={el1.get('mair_el1', '?')}"
    )
    if ptp:
        lines.append(
            f"    FXP2 Responder: session={ptp.get('session')} seq={ptp.get('session_sequence')} "
            f"exec={ptp.get('executions')} rejected={ptp.get('rejected')} discarded={ptp.get('discarded')}"
        )

    # 2. UI / Menu Stack & Display
    lines.append("")
    lines.append("[2] UI / Menu Stack & Display Pipeline")
    lines.append(
        f"    Menu Stack (depth={mn.get('stack_depth', 0)}): {mn.get('breadcrumb_trail', '?')}"
    )
    lines.append(
        f"    CurrentView={mn.get('current_view', '?')}  shooting_view={mn.get('is_shooting_view')}  "
        f"StandbyQuiesce={snap.get('standby_quiesce', 0)}  Lang={(snap.get('lang') or {}).get('label', '?')}"
    )
    bank = disp.get("active_osd_bank") or {}
    lines.append(
        f"    Display={str(disp.get('active_unit', '?')).upper()} "
        f"OSD={disp.get('osd_width')}x{disp.get('osd_height')} bank={bank.get('bank', '?')} "
        f"(color={bank.get('color_hex', '?')}, alpha={bank.get('alpha_hex', '?')})"
    )
    if l0.get("magic_ok"):
        lines.append(
            f"    Layer0: route={l0.get('route_name')} ({hex(l0.get('active_route', 0))})  "
            f"fps={round((l0.get('fps_milli', 0) or 0) / 1000.0, 2)}Hz  "
            f"frame={l0.get('frame_us')}us (cp={l0.get('last_copy_us')}, lut={l0.get('last_lut_us')}, "
            f"hdf={l0.get('last_hdf_us')}, grn={l0.get('last_grain_us')})  "
            f"grades={l0.get('grades')} sub={l0.get('disp_substituted')} errs={l0.get('errors')}"
        )

    # 3. Kernel Gates, NEON Sentinel & 3-Core SMP RTOS Tasks + Heartbeats
    lines.append("")
    lines.append("[3] Kernel I/O Gate, NEON Sentinel, 3-Core SMP RTOS Tasks & 8-Slot Heartbeats")
    lines.append(
        f"    IoGate (0xA11640040): {'OPEN' if iog.get('open') else 'CLOSED'} epoch={iog.get('epoch')} "
        f"frame_leases={iog.get('frame_leases')} card_io_refs={iog.get('card_io_refs')} "
        f"helpers_busy=(jpeg:{int(bool(iog.get('helper_jpeg_busy')))}, rear:{int(bool(iog.get('helper_rear_busy')))}) "
        f"stopped={int(bool(iog.get('stopped')))} early_off={int(bool(iog.get('early_off')))}"
    )
    lines.append(
        f"    NEON Sentinel (0xA11640080): {neon.get('status_name', '?')} "
        f"(runs={neon.get('probe_runs', 0)}, ok={neon.get('probed_ok', 0)}, fails={neon.get('fail_count', 0)})"
    )
    if smp:
        lines.append(
            f"    SMP Pool: init={smp.get('initialized')} gen={smp.get('generation')} "
            f"disp_rear={smp.get('dispatches_rear')} disp_jpeg={smp.get('dispatches_jpeg')} "
            f"preempt={smp.get('rear_preempted_cnt')} quar={smp.get('quarantine_cnt')} "
            f"caller_stripes={smp.get('caller_stripes')} yields={smp.get('sync_yields')}"
        )
        for h in smp.get("helpers") or []:
            lines.append(
                f"      Helper[{h['index']}] {h['cpu']}  RTOS task_id={h['rtos_task_id']}  "
                f"wake_sem={h['rtos_wake_sem']}  phase={h['phase_name']}(gen={h['phase_gen']})  "
                f"NEON={h['sentinel']}  stripes={h['stripes_done']}  stack={h['stack_raw']}"
            )
    lines.append(
        f"    Heartbeats (0xA11641808): active={hb.get('active_count', 0)}/8  stalled={hb.get('stalled_count', 0)}"
    )
    rtos = report.get("rtos_scheduler") or {}
    if rtos.get("cpus"):
        lines.append(
            f"    Nikon 3-Core ITRON Scheduler (0xA04983220): global_spinlock={rtos.get('global_spinlock', 0)}"
        )
        for c in rtos["cpus"]:
            lines.append(
                f"      {c['cpu']}: {'IDLE' if c.get('idle') else 'RUN '} tcb={c['current_tcb']} "
                f"entry={c['task_entry_pc']} prio={c['tcb_prio']} state={c['tcb_state']} "
                f"disp={c['disp_flag']} irq_d={c['irq_depth']} exc={c['exc_active']}"
            )
    for s in hb.get("slots") or []:
        age_str = f"{s['age_ms']:.1f}ms" if s["age_ms"] is not None else "-"
        tag = "STALLED!" if s["stalled"] else ("BUSY" if s["busy"] else "idle")
        lines.append(
            f"      [{s['slot']}] {s['name']:<13s} {s['cpu']:<4s} {tag:<5s} "
            f"stage={s['stage_name']:<18s} cap={s['cap_num']:<4d} aux={s['aux_name']:<11s} age={age_str}"
        )

    # 4. Stock Errors, Watchdog & Black-Box Crash Buffer
    lines.append("")
    lines.append("[4] Stock Nikon Error History, Watchdog & Black-Box Crash Buffer")
    lines.append(
        f"    Stock ErrLog (0xA03E04F44, 160B): err_nz={se.get('err_nz')}  "
        f"nonzero_words={len(se.get('nonzero_words') or [])}"
    )
    lines.append(
        f"    Watchdog (0xA11641908): stalled_slots={wd.get('stalled_slots', 0)}  "
        f"dumps_written={wd.get('dumps_written', 0)}  last_err={wd.get('last_err', 0)}  "
        f"activity={fp.get('activity', 0)}"
    )
    lines.append(
        f"    FXCRASH Buffer (0xA11641940): {'PRESENT' if fp.get('has_crash_dump') else 'CLEAN (empty)'}  "
        f"writes={fp.get('write_successes', 0)}/{fp.get('write_attempts', 0)}  "
        f"last_stall={fp.get('stall_slot_name', 'NONE')}/{fp.get('stall_stage_name', 'IDLE')}({fp.get('stall_ms', 0)}ms)"
    )
    if fp.get("has_crash_dump") and fp.get("crash_report"):
        for cl in fp["crash_report"].splitlines()[:12]:
            lines.append(f"      | {cl}")

    # 5. Flight Recorder Ring
    lines.append("")
    f_recs = (fl.get("all_records") or [])[-tail_n:]
    lines.append(
        f"[5] Black-Box Flight Recorder Ring (0xA11641000, head={fl.get('head', 0)}, "
        f"showing {len(f_recs)}/{fl.get('total_nonzero', 0)})"
    )
    if not f_recs:
        lines.append("    (no records)")
    for r in f_recs:
        t_str = f"+{r['boot_ms'] / 1000.0:9.3f}s" if "boot_ms" in r else f"tick={r['tick']}"
        fl_str = f" [{','.join(r['flags'])}]" if r.get("flags") else ""
        lines.append(
            f"    #{r['seq']:<5d} {t_str}  {r.get('cpu', '?'):<4s}  {r['event_name']:<22s} "
            f"a={r['a']:#x} b={r['b']:#x} c={r['c']:#x}{fl_str}"
        )

    # 6. LiveRuntime In-RAM Event Rings & Wave5 Codec
    lines.append("")
    lines.append("[6] LiveRuntime In-RAM Event Rings, Wave5 Codec & Dual-Card Queues")
    w5 = ll.get("w5_mirror") or {}
    fo = ll.get("flip_obs") or {}
    tw = ll.get("live_twin") or {}
    pq = ll.get("live_pair_q") or {}
    lp = ll.get("log_persist") or {}
    if w5:
        lines.append(
            f"    Wave5 Mirror: stream={w5.get('stream')} busy={w5.get('busy')} "
            f"handoffs={w5.get('handoffs')} close_fail={w5.get('close_failed')} "
            f"arena={w5.get('arena')} inst={w5.get('native_instance')}"
        )
    if fo:
        lines.append(
            f"    FlipObs: obs={fo.get('flip_obs_count')} seq_head={fo.get('flip_seq_head')} "
            f"nv12_ok={fo.get('direct_nv12_ok')} retrig={fo.get('direct_nv12_retrig')} "
            f"async={fo.get('async_harvests')} geo={fo.get('last_w')}x{fo.get('last_h')} dt={fo.get('flip_dt_us')}us"
        )
    if lp:
        lines.append(
            f"    LogPersist: saved_head={lp.get('saved_head')} saves={lp.get('saves')} err={lp.get('err')} | "
            f"Twin(ok={tw.get('magic_ok')}, st={tw.get('state')}, cp={tw.get('copies')}, err={tw.get('errors')}) | "
            f"PairQ(ok={pq.get('magic_ok')}, act={pq.get('active')}, cp={pq.get('copies')}, err={pq.get('errors')})"
        )

    for label, key in (
        ("stream.log [128]", "stream_log"),
        ("crumbs [32]", "crumbs"),
        ("vring [64] (View/PB)", "vring"),
    ):
        ring_d = ll.get(key) or {}
        evs = (ring_d.get("recent") or [])[-tail_n:]
        lines.append(
            f"    --- {label}: head={ring_d.get('head', 0)}, showing {len(evs)}/{ring_d.get('total_valid', 0)} ---"
        )
        if not evs:
            lines.append("      (empty)")
        for ev in evs:
            lines.append(
                f"      +{ev['t_s']:9.3f}s  {ev['type_name']:<16s}  a={ev['a']:#x}  b={ev['b']:#x}"
            )

    lines.append("=" * 84)
    return "\n".join(lines)


def run_logs_watch(
    rm: ReadOnlyReader,
    ptrs: dict[str, Any],
    *,
    interval: float = 0.5,
    duration: float = 0.0,
    as_json: bool = False,
    out_path: Path | None = None,
) -> int:
    """Real-time read-only streaming kernel & multi-ring log watcher."""
    el1_regs = rm.debug.registers()
    cntfrq = int(el1_regs.get("CNTFRQ_EL0", "0x0"), 16)
    lr = ptrs.get("live_rt", 0)
    has_lr = bool(valid_ram(lr, SIZE_LIVERT) and rm.u32(lr) == MAGIC_LIVERT)

    # Seed baseline cursors so we only stream new delta events after initial banner
    fl0 = decode_flight_ring(rm, cntfrq=cntfrq)
    seen_flight_seq = max((r["seq"] for r in fl0["all_records"]), default=0)

    seen_s_head = rm.u32(lr + 13508) if has_lr else 0
    seen_c_head = rm.u32(lr + 20072) if has_lr else 0
    seen_v_head = rm.u32(lr + 22016) if has_lr else 0
    seen_s_keys: set[tuple[int, int, int, int]] = set()
    seen_c_keys: set[tuple[int, int, int, int]] = set()
    seen_v_keys: set[tuple[int, int, int, int]] = set()
    if has_lr:
        for e in _decode_ev_ring(rm.read(lr + 13520, 128 * 24), seen_s_head, 128, tail_n=128)["recent"]:
            seen_s_keys.add((e["t_us"], e["type"], e["a"], e["b"]))
        for e in _decode_ev_ring(rm.read(lr + 20080, 32 * 24), seen_c_head, 32, tail_n=32)["recent"]:
            seen_c_keys.add((e["t_us"], e["type"], e["a"], e["b"]))
        for e in _decode_ev_ring(rm.read(lr + 22024, 64 * 24), seen_v_head, 64, tail_n=64)["recent"]:
            seen_v_keys.add((e["t_us"], e["type"], e["a"], e["b"]))

    mn0 = decode_menu_state(rm)
    last_trail = mn0.get("breadcrumb_trail", "")
    last_panel = rm.u32(ADDR_PANEL_BANK_L0)
    last_quiesce = rm.u32(ADDR_STANDBY_QUIESCE)
    last_iog = rm.u64(V71R7_DRAM_IO_GATE_VA)
    last_err_nz = decode_stock_errors(rm)["err_nz"]
    hb0 = decode_heartbeats(rm, cntpct=int(el1_regs.get("CNTPCT_EL0", "0x0"), 16), cntfrq=cntfrq)
    last_hb_sig = [(s["stage"], s["busy"], s["stalled"]) for s in hb0["slots"]]

    out_fh = None
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_fh = out_path.open("a", encoding="utf-8")

    def _emit(kind: str, summary: str, payload: dict[str, Any]) -> None:
        ts_str = time.strftime("%H:%M:%S")
        rec = {"ts": round(time.time(), 3), "kind": kind, "summary": summary, "data": payload}
        if as_json:
            print(json.dumps(rec, ensure_ascii=False), flush=True)
        else:
            print(f"[{ts_str}] [{kind:<10s}] {summary}", flush=True)
        if out_fh is not None:
            out_fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
            out_fh.flush()

    _emit(
        "WATCH_INIT",
        f"menu={last_trail} display={'EVF' if last_panel == 1 else 'LCD'} "
        f"flight_seq={seen_flight_seq} stream_head={seen_s_head} vhead={seen_v_head} err_nz={last_err_nz}",
        {
            "menu": mn0,
            "display": "EVF" if last_panel == 1 else "LCD",
            "flight_seq": seen_flight_seq,
            "stream_log_head": seen_s_head,
            "crumb_head": seen_c_head,
            "vhead": seen_v_head,
            "err_nz": last_err_nz,
        },
    )

    t0 = time.monotonic()
    polls = 0
    try:
        while True:
            if duration > 0 and (time.monotonic() - t0) >= duration:
                break
            time.sleep(max(0.1, interval))
            polls += 1

            # 1. Menu / Display / Quiesce / IoGate / Stock Error deltas
            mn = decode_menu_state(rm)
            trail = mn.get("breadcrumb_trail", "")
            if trail != last_trail:
                _emit("MENU", f"{last_trail}  ==>  {trail}", mn)
                last_trail = trail

            panel = rm.u32(ADDR_PANEL_BANK_L0)
            if panel != last_panel:
                _emit("DISPLAY", f"Active display switched -> {'EVF' if panel == 1 else 'LCD'}", {"panel_bank_l0": panel})
                last_panel = panel

            quiesce = rm.u32(ADDR_STANDBY_QUIESCE)
            if quiesce != last_quiesce:
                _emit("POWER", f"standby_quiesce: {last_quiesce} -> {quiesce}", {"standby_quiesce": quiesce})
                last_quiesce = quiesce

            iog = rm.u64(V71R7_DRAM_IO_GATE_VA)
            if (iog & 0xFFFFFFFF00000001) != (last_iog & 0xFFFFFFFF00000001):
                _emit(
                    "IO_GATE",
                    f"epoch={iog >> 32} open={bool(iog & 1)} raw={hex(iog)}",
                    {"raw": hex(iog), "epoch": iog >> 32, "open": bool(iog & 1)},
                )
                last_iog = iog

            se = decode_stock_errors(rm)
            if se["err_nz"] != last_err_nz:
                _emit("STOCK_ERR", f"err_nz changed -> {se['err_nz']} ({len(se['nonzero_words'])} words)", se)
                last_err_nz = se["err_nz"]

            # 2. Heartbeat transitions / stall alerts
            regs_now = rm.debug.registers()
            cntpct_now = int(regs_now.get("CNTPCT_EL0", "0x0"), 16)
            hb = decode_heartbeats(rm, cntpct=cntpct_now, cntfrq=cntfrq)
            hb_sig = [(s["stage"], s["busy"], s["stalled"]) for s in hb["slots"]]
            if hb_sig != last_hb_sig:
                for idx, (cur, prev) in enumerate(zip(hb_sig, last_hb_sig)):
                    if cur != prev:
                        s = hb["slots"][idx]
                        _emit(
                            "HEARTBEAT",
                            f"{s['name']} {s['cpu']} stage={s['stage_name']} busy={s['busy']} stalled={s['stalled']} age={s['age_ms']}ms",
                            s,
                        )
                last_hb_sig = hb_sig

            # 3. Flight Ring deltas
            fl_head = rm.u64(V71R7_DRAM_FLIGHT_HEAD_VA)
            if fl_head != fl0["head"]:
                fl = decode_flight_ring(rm, cntfrq=cntfrq)
                fl0 = fl
                for r in fl["all_records"]:
                    if r["seq"] > seen_flight_seq:
                        seen_flight_seq = r["seq"]
                        _emit(
                            "FLIGHT",
                            f"#{r['seq']} {r.get('cpu', '?')} {r['event_name']} a={r['a']:#x} b={r['b']:#x} c={r['c']:#x}",
                            r,
                        )

            # 4. LiveRuntime ring deltas (only fetch full ring when its atomic head moved!)
            if has_lr:
                s_h = rm.u32(lr + 13508)
                if s_h != seen_s_head:
                    seen_s_head = s_h
                    for e in _decode_ev_ring(rm.read(lr + 13520, 128 * 24), s_h, 128, tail_n=128)["recent"]:
                        k = (e["t_us"], e["type"], e["a"], e["b"])
                        if k not in seen_s_keys:
                            seen_s_keys.add(k)
                            _emit("STREAM_LOG", f"+{e['t_s']:.3f}s {e['type_name']} a={e['a']:#x} b={e['b']:#x}", e)
                c_h = rm.u32(lr + 20072)
                if c_h != seen_c_head:
                    seen_c_head = c_h
                    for e in _decode_ev_ring(rm.read(lr + 20080, 32 * 24), c_h, 32, tail_n=32)["recent"]:
                        k = (e["t_us"], e["type"], e["a"], e["b"])
                        if k not in seen_c_keys:
                            seen_c_keys.add(k)
                            _emit("CRUMB", f"+{e['t_s']:.3f}s {e['type_name']} a={e['a']:#x} b={e['b']:#x}", e)
                v_h = rm.u32(lr + 22016)
                if v_h != seen_v_head:
                    seen_v_head = v_h
                    for e in _decode_ev_ring(rm.read(lr + 22024, 64 * 24), v_h, 64, tail_n=64)["recent"]:
                        k = (e["t_us"], e["type"], e["a"], e["b"])
                        if k not in seen_v_keys:
                            seen_v_keys.add(k)
                            _emit("VRING", f"+{e['t_s']:.3f}s {e['type_name']} a={e['a']:#x} b={e['b']:#x}", e)
    except KeyboardInterrupt:
        pass
    finally:
        _emit(
            "WATCH_DONE",
            f"stopped cleanly after {round(time.monotonic() - t0, 2)}s ({polls} polls, err_nz={last_err_nz})",
            {"elapsed_s": round(time.monotonic() - t0, 2), "polls": polls, "err_nz": last_err_nz},
        )
        if out_fh is not None:
            out_fh.close()
    return 0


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

    p_logs = sub.add_parser(
        "logs",
        help="Real-time kernel state & multi-ring log diagnostics (dashboard snapshot or --watch live tail)",
    )
    p_logs.add_argument("--watch", action="store_true", help="Continuously stream read-only delta kernel/log events")
    p_logs.add_argument("--interval", type=float, default=0.5, help="Poll interval in seconds for --watch (default 0.5)")
    p_logs.add_argument("--duration", type=float, default=0.0, help="Optional max seconds for --watch (0 = until Ctrl+C)")
    p_logs.add_argument("--tail", type=int, default=16, help="Recent entries to print per log ring (default 16)")
    p_logs.add_argument("--json", action="store_true", help="Emit JSON (or JSONL lines in --watch mode)")
    p_logs.add_argument("--out", type=Path, default=None, help="Save JSON snapshot (or JSONL stream in --watch mode)")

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
            el1_arch = decode_el1_arch_state(el1_regs)
            kernel_gates = decode_kernel_gates(rm)
            heartbeats = decode_heartbeats(rm, cntpct=cntpct, cntfrq=cntfrq)
            rtos_scheduler = decode_nikon_rtos_scheduler(rm)
            live_logs = decode_live_logs(rm, ptrs, tail_n=16)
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
                "schema": "z8-realcam-livedebug/v2",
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
                "el1_arch": el1_arch,
                "uptime_s": uptime_s,
                "ptrs": {k: (hex(v) if isinstance(v, int) else v) for k, v in ptrs.items()},
                "kernel_gates": kernel_gates,
                "heartbeats": heartbeats,
                "rtos_scheduler": rtos_scheduler,
                "surfaces": surfaces,
                "display_osd": display_osd,
                "toplcd": toplcd,
                "flight": flight,
                "live_logs": live_logs,
                "snaps": snaps,
            }
            if args.out:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                print(f"SAVED TELEMETRY: {args.out}")
            else:
                print(json.dumps(report, indent=2, ensure_ascii=False))
            return 0

        if args.cmd == "logs":
            ptrs = resolve_nf_ptrs(rm)
            if args.watch:
                return run_logs_watch(
                    rm,
                    ptrs,
                    interval=args.interval,
                    duration=args.duration,
                    as_json=args.json,
                    out_path=args.out,
                )
            el1_regs = rm.debug.registers()
            cntpct = int(el1_regs.get("CNTPCT_EL0", "0x0"), 16)
            cntfrq = int(el1_regs.get("CNTFRQ_EL0", "0x0"), 16)
            snap = take_telemetry_snapshot(rm, ptrs, idx=0)
            report = {
                "schema": "z8-realcam-kernel-logs/v1",
                "transport_mode": transport_mode,
                "transport_identity": transport_ident,
                "el1_registers": el1_regs,
                "el1_arch": decode_el1_arch_state(el1_regs),
                "ptrs": {k: (hex(v) if isinstance(v, int) else v) for k, v in ptrs.items()},
                "kernel_gates": decode_kernel_gates(rm),
                "heartbeats": decode_heartbeats(rm, cntpct=cntpct, cntfrq=cntfrq),
                "rtos_scheduler": decode_nikon_rtos_scheduler(rm),
                "display_osd": read_display_osd_state(rm),
                "flight": decode_flight_ring(rm, cntfrq=cntfrq),
                "live_logs": decode_live_logs(rm, ptrs, tail_n=max(24, args.tail)),
                "snap": snap,
            }
            if args.out:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            if args.json:
                print(json.dumps(report, indent=2, ensure_ascii=False))
            else:
                print(format_logs_dashboard(report, tail_n=args.tail))
                if args.out:
                    print(f"SAVED KERNEL LOG REPORT: {args.out}")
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
