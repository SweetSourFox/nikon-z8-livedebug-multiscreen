#!/usr/bin/env python3
"""Nikon Z8 25 Hz Anti-Sudden-Power-Off Real-Time Blackbox Flight Recorder & Crash Autopsy.

Captures all 12 camera diagnostic & kernel log sources continuously during live tests:
  - Mode 2 (caps & 0x200): Single-RPC 1,008 B atomic HIL_SUBOP_FAST_DIAG (~12 ms, 25-40 Hz)
    including 3-core Nikon ITRON RTOS scheduler (CPU0..2 TCB / entry_pc / prio / irq_depth),
    EL1 exception frame / panic latch (ESR_EL1 / ELR_EL1 / FAR_EL1), 8 heartbeats, Watchdog,
    IoGate, NEON Sentinel, XM6, Layer0/FilmSim/LutCore/LiveRuntime/S&Q, Stock Error History,
    and cursor-paginated zero-loss FlightRing & LiveRuntime.stream.log deltas.
  - Mode 1 Fallback (unmodified read-only firmware): Fast multi-chunk FXP2 delta reader
    producing the identical normalized frame schema (~80 ms).

Anti-power-off guarantees:
  1. Zero blind sleep windows: every waiting loop polls via BlackboxRecorder.poll_while().
  2. Per-frame flush() + os.fsync() to append-only blackbox_flight.ndjson + atomic last_gasp_state.json.
  3. 300 ms pre-watchdog early-warning escalation (1.7s ahead of hardware WTDG_C3 power cut):
     immediately dumps stalled TCB kernel stack (512 B) + 4 KiB FXCRASH + full rings.
  4. On abrupt USB disconnect (SuddenCameraDisconnectError), writes CRASH_AUTOPSY_REPORT.md
     and crash_autopsy.json immediately from fsync-ed flight frames.
"""
from __future__ import annotations

import json
import os
import struct
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable

from ptp_client import BackendError, Client, PtpError
from z8_livedebug import (
    ADDR_BUILD_ID,
    ADDR_ERR_HIST,
    ADDR_NF_CTRL,
    ADDR_PANEL_BANK_L0,
    ADDR_SQ_STATE,
    ADDR_STANDBY_QUIESCE,
    ADDR_XM6_FAULT,
    ADDR_XM6_LOADED,
    ADDR_XM6_STATE,
    FLIGHT_EVENT_NAMES,
    HB_SLOT_NAMES,
    HB_STAGE_NAMES,
    HDF_STYLE_NAMES,
    LIVE_EV_NAMES,
    ReadOnlyReader,
    SMP_PHASE_NAMES,
    TB_STATE_NAMES,
    V71R7_DRAM_ANCHOR_VA,
    V71R7_DRAM_FLIGHT_HEAD_VA,
    V71R7_DRAM_FLIGHT_PRIV_VA,
    V71R7_DRAM_FLIGHT_RING_VA,
    V71R7_DRAM_HEARTBEATS_VA,
    V71R7_DRAM_IO_GATE_VA,
    V71R7_DRAM_NEON_SENTINEL_VA,
    V71R7_DRAM_WATCHDOG_VA,
    decode_flight_ring,
    decode_heartbeats,
    decode_kernel_gates,
    decode_menu_state,
    decode_stock_errors,
    resolve_nf_ptrs,
    to_raw_dram,
)

# Mode 2 HIL FXP2 extension constants (mirror hil_firmware/hil_ptp_ext.h)
NF_PTP_OP_HIL_EXT = 10
NF_PTP_HIL_CAP_BIT = 1 << (NF_PTP_OP_HIL_EXT - 1)  # 0x0200
HIL_SUBOP_FAST_DIAG = 1
HIL_SUBOP_KEY_INJECT = 2
HIL_SUBOP_EXT_CFG_OP = 3
HIL_SUBOP_READ_CARD_DIAG = 4
HIL_FAST_DIAG_MAGIC = b"HFD1"
HIL_FAST_DIAG_BYTES = 1008
HIL_PANIC_MAGIC = 0x434E5048  # "HPNC"

# Nikon Z8 C3.11 native 3-core ITRON RTOS & exception table addresses
ADDR_PER_CPU_TBL = 0xA04983220
ADDR_GLOBAL_SPINLOCK = 0xA04B70510
ADDR_MUTEX_COUNT = 0xA02AAAB10
ADDR_MUTEX_TABLE = 0xA049B3218
ADDR_MTX_PC_OBJ = 0xA047027C0
ADDR_MTX_HS_OBJ = 0xA047E55C8
ADDR_EXC_FRAME_TBL = 0xA04B6FB50
ADDR_TCB_PTR_TBL = 0xA0499E430
ADDR_TASK_MAX_COUNT = 0xA02AAAAB8

FAULT_FLIGHT_EVENTS = frozenset({7, 12, 14, 15, 19, 21})  # FALLBACK, PACK_FAULT, STALL, SMP_QUAR, XM6_TMO, NEON_FAIL
EXT_VIEW_NAMES = {
    0: "VIEW_ROOT",
    1: "VIEW_LIVE",
    2: "VIEW_FILMSIM",
    3: "VIEW_LUT",
    4: "VIEW_C64",
    5: "VIEW_DIAG",
    6: "VIEW_SQ",
}
CARD_DIAG_FILES = {
    0: "FXCRASH.LOG",
    1: "FXCRASH.OLD",
    2: "XM6_DIAG.LOG",
    3: "LIVE.LOG",
}


class SuddenCameraDisconnectError(RuntimeError):
    """Raised when the camera USB link drops abruptly (e.g. sudden auto-power-off / watchdog reset)."""

    def __init__(self, message: str, autopsy_json: Path | None = None, autopsy_md: Path | None = None):
        super().__init__(message)
        self.autopsy_json = autopsy_json
        self.autopsy_md = autopsy_md


def _decode_hb_bytes(raw: bytes, cntpct: int, cntfrq: int) -> list[dict[str, Any]]:
    slots: list[dict[str, Any]] = []
    for idx in range(8):
        stage, cap_num, core, aux, enter_tick, progress_tick = struct.unpack_from("<4I2Q", raw, idx * 32)
        busy = bool(enter_tick & (1 << 63))
        enter_clean = enter_tick & ((1 << 63) - 1)
        cpu = f"CPU{core - 1}" if 1 <= core <= 4 else "idle"
        age_ms = None
        if cntfrq > 0 and progress_tick > 0 and cntpct >= progress_tick:
            age_ms = round((cntpct - progress_tick) * 1000.0 / cntfrq, 2)
        stalled = bool(busy and stage != 0 and age_ms is not None and age_ms > 2000.0)
        slots.append({
            "slot": idx,
            "name": HB_SLOT_NAMES.get(idx, f"SLOT_{idx}"),
            "stage": stage,
            "stage_name": HB_STAGE_NAMES.get(stage, f"STAGE_{stage}"),
            "busy": busy,
            "cap_num": cap_num,
            "core": core,
            "cpu": cpu,
            "aux": aux,
            "enter_tick": enter_clean,
            "progress_tick": progress_tick,
            "age_ms": age_ms,
            "stalled": stalled,
        })
    return slots


def decode_fast_diag_packet(raw: bytes) -> dict[str, Any]:
    """Decode a 1,008-byte Mode 2 HIL_SUBOP_FAST_DIAG ('HFD1') binary packet."""
    if len(raw) != HIL_FAST_DIAG_BYTES or raw[:4] != HIL_FAST_DIAG_MAGIC:
        raise ValueError(f"Invalid HFD1 packet: len={len(raw)} magic={raw[:4]!r}")

    (
        _magic, schema, more_pending, cntpct, cntfrq, el_daif,
        standby_q, panel_l0, menu_page, menu_sel, menu_cnt, menu_depth,
        ext_act, ext_view, ext_cur, ext_rows, ext_lang, ext_arm, ext_done,
        key_act, g_spin, mtx_pc, mtx_hs, build_id,
    ) = struct.unpack_from("<4sHHQIIIIHHHBBBBBBBBHIIII", raw, 0)

    cpus: list[dict[str, Any]] = []
    for cpu in range(3):
        tcb, entry, disp, irqd, st, prio, exc_act, _p, exc_elr = struct.unpack_from(
            "<QQIIBBBBI", raw, 64 + cpu * 32
        )
        cpus.append({
            "cpu": f"CPU{cpu}",
            "current_tcb": hex(tcb),
            "task_entry_pc": hex(entry),
            "idle": (tcb == 0),
            "disp_flag": disp,
            "irq_depth": irqd,
            "tcb_state": st,
            "tcb_prio": prio,
            "exc_active": bool(exc_act),
            "exc_elr_lo": hex(exc_elr) if exc_act else None,
        })

    pmagic, pvec_cpu, pesr, pelr, pfar, pspsr, psp, plr, ptick = struct.unpack_from("<II7Q", raw, 160)
    panic = {
        "latched": (pmagic == HIL_PANIC_MAGIC),
        "vec_id": pvec_cpu & 0xFFFF,
        "cpu": (pvec_cpu >> 16) & 0xFFFF,
        "esr_el1": hex(pesr),
        "elr_el1": hex(pelr),
        "far_el1": hex(pfar),
        "spsr_el1": hex(pspsr),
        "sp": hex(psp),
        "lr": hex(plr),
        "tick": ptick,
    }

    hbs = _decode_hb_bytes(raw[224:480], cntpct, cntfrq)

    (
        wd_stalled, wd_dumps, wd_err, neon_sf, io_gate, xm6_hw, xm6_lf,
        serr_cnt, serr_off, nf_fl, serr_val, nf_dirty, nf_ok, nf_err,
        sq_meta, sq_seen, sq_kept, sq_drop, sq_pad,
        l0_re, l0_fps, l0_gus, l0_wq,
        fs_cfg, fs_ph, lp_te, lp_ep, smp_lq, lut_ag,
    ) = struct.unpack_from("<4IQIH HH HI 3I 5I 4I 6I", raw, 480)

    fl_head, st_head, fl_cnt, st_cnt, _dp = struct.unpack_from("<QIBBH", raw, 592)
    fl_cnt = min(fl_cnt, 8)
    st_cnt = min(st_cnt, 6)

    flight_events: list[dict[str, Any]] = []
    for i in range(fl_cnt):
        tick, ev, cf, seq, a, b, c, _res = struct.unpack_from("<QHHIIIII", raw, 608 + i * 32)
        core = cf & 0xF
        flight_events.append({
            "seq": seq,
            "tick": tick,
            "t_s": round(tick / cntfrq, 4) if cntfrq > 0 else 0.0,
            "event": ev,
            "event_name": FLIGHT_EVENT_NAMES.get(ev, f"EV_{ev}"),
            "cpu": f"CPU{core - 1}" if 1 <= core <= 4 else f"c{core}",
            "a": a, "b": b, "c": c,
        })

    stream_events: list[dict[str, Any]] = []
    for i in range(st_cnt):
        t_us, et, a, b = struct.unpack_from("<QIIQ", raw, 864 + i * 24)
        stream_events.append({
            "t_us": t_us,
            "t_s": round(t_us / 1_000_000.0, 4),
            "type": et,
            "type_name": LIVE_EV_NAMES.get(et, f"EV_{et}"),
            "a": a, "b": b,
        })

    return {
        "source": "hil_fast_diag_v1",
        "schema": schema,
        "host_ts": round(time.time(), 4),
        "more_pending": more_pending,
        "build_id": hex(build_id),
        "cntpct_el0": cntpct,
        "cntfrq_el0": cntfrq,
        "uptime_s": round(cntpct / cntfrq, 3) if cntfrq > 0 else 0.0,
        "current_el": (el_daif & 0xFFFF) >> 2,
        "daif": hex((el_daif >> 16) & 0xFFFF),
        "standby_quiesce": standby_q,
        "display": "EVF" if panel_l0 == 1 else "LCD",
        "menu": {
            "page_id": menu_page,
            "page_hex": hex(menu_page),
            "selected": menu_sel,
            "count": menu_cnt,
            "depth": menu_depth,
        },
        "ext_ui": {
            "active": bool(ext_act),
            "view": ext_view,
            "view_name": EXT_VIEW_NAMES.get(ext_view, f"VIEW_{ext_view}"),
            "cursor_row": ext_cur,
            "row_count": ext_rows,
            "lang": ext_lang,
            "reset_armed": bool(ext_arm),
            "reset_done": bool(ext_done),
        },
        "key_inject_active": bool(key_act),
        "rtos": {
            "global_spinlock": g_spin,
            "mtx_picture_control_owner_lo": hex(mtx_pc),
            "mtx_high_selection_owner_lo": hex(mtx_hs),
            "cpus": cpus,
        },
        "panic": panic,
        "heartbeats": hbs,
        "watchdog": {
            "stalled_slots": wd_stalled,
            "dumps_written": wd_dumps,
            "last_err": wd_err,
        },
        "io_gate": {
            "raw": hex(io_gate),
            "open": bool(io_gate & 1),
            "stopped": bool(io_gate & 0x80000000),
            "early_off": bool(io_gate & 0x04000000),
            "frame_leases": (io_gate & 0x78000000) >> 27,
            "card_io_refs": (io_gate & 0x00FFFFFE) >> 1,
        },
        "neon": {"status": neon_sf & 0xFFFF, "fail_count": (neon_sf >> 16) & 0xFFFF},
        "xm6": {
            "hw_state": xm6_hw,
            "loaded": xm6_lf & 0xFF,
            "fault": (xm6_lf >> 8) & 0xFF,
        },
        "stock_err": {
            "err_nz": serr_cnt > 0,
            "nonzero_count": serr_cnt,
            "first_offset": hex(serr_off) if serr_cnt else None,
            "first_value": hex(serr_val) if serr_cnt else None,
        },
        "nf_ctrl": {
            "c64_limit": nf_fl & 0xFF,
            "portrait_on": bool((nf_fl >> 8) & 1),
            "xm6_diag_state": (nf_fl >> 9) & 3,
            "xm6_diag_mask": (nf_fl >> 11) & 0xF,
            "save_dirty_mask": hex(nf_dirty),
            "cfg_saves_ok": nf_ok,
            "cfg_saves_err": nf_err,
        },
        "sq": {
            "master_on": sq_meta & 0xFF,
            "mode": (sq_meta >> 8) & 0xFF,
            "sessions": (sq_meta >> 16) & 0xFFFF,
            "isp_seen": sq_seen,
            "isp_kept": sq_kept,
            "isp_dropped": sq_drop,
            "w5_padded": sq_pad,
        },
        "layer0": {
            "active_route": l0_re & 0xFFFF,
            "errors": (l0_re >> 16) & 0xFFFF,
            "fps_milli": l0_fps,
            "grade_us": l0_gus,
            "wait_no_bank": l0_wq & 0xFFFF,
            "quarantined": (l0_wq >> 16) & 0xFFFF,
        },
        "filmsim": {
            "hdf_style": fs_cfg & 0xFF,
            "hdf_level": (fs_cfg >> 8) & 0xFF,
            "zf_intensity": (fs_cfg >> 16) & 0xFF,
            "xm6_mode": (fs_cfg >> 24) & 0xFF,
            "photo0_completed": fs_ph & 0xFFFF,
            "photo0_failed": (fs_ph >> 16) & 0xFFFF,
        },
        "livephoto": {
            "tx_count": lp_te & 0xFFFF,
            "tx_err": (lp_te >> 16) & 0xFFFF,
            "encoded": lp_ep & 0xFFFFFF,
            "capture_phase": (lp_ep >> 24) & 0xFF,
        },
        "smp": {
            "local_lock": smp_lq & 0xFF,
            "jpeg_waiting": (smp_lq >> 8) & 0xFF,
            "quarantine_cnt": (smp_lq >> 16) & 0xFFFF,
        },
        "lut_core": {
            "active": lut_ag & 0xFF,
            "generation": (lut_ag >> 8) & 0xFFFFFF,
        },
        "flight_head": fl_head,
        "stream_head": st_head,
        "flight_events": flight_events,
        "stream_events": stream_events,
    }


def decode_nikon_rtos_scheduler_ro(
    rm: ReadOnlyReader,
    *,
    cached_per_cpus: tuple[int, int, int] | None = None,
) -> dict[str, Any]:
    """Read-only decoder for Nikon Z8 C3.11 3-core ITRON RTOS scheduler + exception frames."""
    g_spin = rm.u32(ADDR_GLOBAL_SPINLOCK)
    per_cpus = cached_per_cpus or struct.unpack("<3Q", rm.read(ADDR_PER_CPU_TBL, 24))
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
            "exc_elr_lo": hex(exc_elr & 0xFFFFFFFF) if efp else None,
        })
    return {"global_spinlock": g_spin, "cpus": cpus}


def sample_readonly_fast(
    rm: ReadOnlyReader,
    since_flight_seq: int = 0,
    since_stream_seq: int = 0,
    cached_lr_va: int | None = None,
    cache: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], int]:
    """Coalesced Mode 1 blackbox sampler with Layer0 / FilmSim / SMP / 3-Core RTOS telemetry."""
    c = cache if cache is not None else {}
    regs = rm.debug.registers()
    cntpct = int(regs.get("CNTPCT_EL0", "0x0"), 16)
    cntfrq = int(regs.get("CNTFRQ_EL0", "0x16e3600"), 16) or 24_000_000
    cur_el = int(regs.get("CurrentEL", "0x4"), 16) >> 2
    daif = regs.get("DAIF", "0x0")

    if "build_id" not in c:
        c["build_id"] = hex(rm.u32(ADDR_BUILD_ID))
    if "per_cpus" not in c:
        c["per_cpus"] = struct.unpack("<3Q", rm.read(ADDR_PER_CPU_TBL, 24))

    # Coalesced Read 1: 0xA11640000..0xA116400A0 (160 B = Anchor + IoGate + NEON Sentinel)
    blk_anc = rm.read(V71R7_DRAM_ANCHOR_VA, 160)
    anc_magic, _anc_flags, lut_ptr, l0_ptr, _menu_ptr, _permit, lut_gen, _xm6_ptr = struct.unpack_from("<IIQQQIIQ", blk_anc, 0)
    lut_master, lut_mask, _xm6_m = struct.unpack_from("<BBB", blk_anc, 48)
    iog_raw = struct.unpack_from("<Q", blk_anc, 0x40)[0]
    io_gate = {
        "raw": hex(iog_raw),
        "epoch": iog_raw >> 32,
        "open": bool(iog_raw & 1),
        "stopped": bool(iog_raw & 0x80000000),
        "early_off": bool(iog_raw & 0x04000000),
        "frame_leases": (iog_raw & 0x78000000) >> 27,
        "helper_jpeg_busy": bool(iog_raw & 0x01000000),
        "helper_rear_busy": bool(iog_raw & 0x02000000),
        "card_io_refs": (iog_raw & 0x00FFFFFE) >> 1,
    }
    _ns_magic, ns_status, _ns_runs, ns_fails, _ns_ok, _ = struct.unpack_from("<6I", blk_anc, 0x80)

    # Coalesced Read 2: 0xA11641800..0xA11641948 (328 B = FlightHead + 8 Heartbeats + Watchdog + FXCRASH peek)
    blk_fl = rm.read(V71R7_DRAM_FLIGHT_HEAD_VA, 328)
    fl_head = struct.unpack_from("<Q", blk_fl, 0)[0]
    hbs = _decode_hb_bytes(blk_fl[8:264], cntpct, cntfrq)
    wd_stalled, wd_dumps, wd_err = struct.unpack_from("<3I", blk_fl, 264 + 4)
    fxcrash_present = bool(blk_fl[320] != 0)

    # Coalesced Read 3: 0xA1171B050..0xA1171B100 (176 B = StandbyQuiesce + RegRoot + Z8NfControlState)
    blk_nf = rm.read(ADDR_STANDBY_QUIESCE, 176)
    standby_q = struct.unpack_from("<I", blk_nf, 0)[0]
    reg_ptr = struct.unpack_from("<Q", blk_nf, 0x30)[0]
    ctrl_raw = blk_nf[0x40:0xB0]
    nf_dirty, nf_ok, nf_err, xst, xmk = struct.unpack_from("<5I", ctrl_raw, 0x34)
    c64_lim = struct.unpack_from("<I", ctrl_raw, 0x1C)[0]
    port_on = struct.unpack_from("<I", ctrl_raw, 0x30)[0]
    ui_ptr = to_raw_dram(struct.unpack_from("<Q", ctrl_raw, 0x58)[0], 72)

    panel_l0 = rm.u32(ADDR_PANEL_BANK_L0)
    menu = decode_menu_state(rm)
    rtos = decode_nikon_rtos_scheduler_ro(rm, cached_per_cpus=c["per_cpus"])
    serr = decode_stock_errors(rm)
    xm6_hw = rm.u32(ADDR_XM6_STATE)
    xm6_lf = rm.read(ADDR_XM6_LOADED, 8)
    xm6_loaded, xm6_fault = xm6_lf[0], xm6_lf[6]

    # ExtUiCtx (only dereference page when active)
    ext_ui = {
        "active": False, "view": 0, "view_name": "VIEW_ROOT",
        "cursor_row": 0, "row_count": 0, "lang": 0, "reset_armed": False, "reset_done": False,
    }
    if ui_ptr:
        ub = rm.read(ui_ptr, 72)
        if struct.unpack_from("<I", ub, 0)[0] == 0x3155464E:
            upage = to_raw_dram(struct.unpack_from("<Q", ub, 8)[0], 0x60)
            uact = bool(struct.unpack_from("<I", ub, 16)[0])
            uview = struct.unpack_from("<I", ub, 28)[0]
            ulang = struct.unpack_from("<I", ub, 32)[0]
            uarm = bool(struct.unpack_from("<I", ub, 56)[0])
            udone = bool(struct.unpack_from("<I", ub, 60)[0])
            urc = struct.unpack_from("<I", ub, 64)[0]
            crow = 0
            if uact and upage:
                upb = rm.read(upage, 0x60)
                crow = struct.unpack_from("<H", upb, 0x32)[0] + struct.unpack_from("<H", upb, 0x58)[0]
            ext_ui = {
                "active": uact, "view": uview,
                "view_name": EXT_VIEW_NAMES.get(uview, f"VIEW_{uview}"),
                "cursor_row": crow, "row_count": urc, "lang": ulang,
                "reset_armed": uarm, "reset_done": udone,
            }

    # Resolve & cache FxRegistry -> LiveRuntime & FilmSim pointers
    lr_va = cached_lr_va
    fs_va = c.get("fs_va")
    if lr_va is None or fs_va is None:
        r_va = to_raw_dram(reg_ptr, 64)
        if r_va:
            r_raw = rm.read(r_va, 64)
            if struct.unpack_from("<I", r_raw, 0)[0] == 0x47525846:
                fui = to_raw_dram(struct.unpack_from("<Q", r_raw, 8)[0], 38440)
                if fui and rm.u32(fui) == 0x4C50554B:
                    lr_va = to_raw_dram(rm.u64(fui + 8), 23904) or 0
                    fs_va = to_raw_dram(rm.u64(fui + 38424), 4120) or 0
        lr_va = lr_va or 0
        fs_va = fs_va or 0
        c["fs_va"] = fs_va

    # Layer0Ctx (1 single 464 B read -> exact Halation / HDF preview timing & errors!)
    layer0: dict[str, Any] = {}
    l0_va = to_raw_dram(l0_ptr, 464) if anc_magic == 0x56373137 else 0
    if l0_va:
        l0_raw = rm.read(l0_va, 464)
        if struct.unpack_from("<I", l0_raw, 0)[0] == 0x4C305637:
            m = l0_raw[8 : 8 + 416]
            u32m = lambda o: struct.unpack_from("<I", m, o)[0]
            i32m = lambda o: struct.unpack_from("<i", m, o)[0]
            u64m = lambda o: struct.unpack_from("<Q", m, o)[0]
            ar = u32m(272)
            layer0 = {
                "active_route": ar,
                "route_name": "EVF" if ar == 3 else ("LCD" if ar == 0 else ("PAUSED" if ar == 0xFFFFFFFF else f"r{ar}")),
                "online": u32m(132),
                "enabled": u32m(136),
                "display_ready": u32m(140),
                "mode_ok": u32m(144),
                "hook_active": u32m(148),
                "quarantined": u32m(152),
                "fps_milli": u32m(288),
                "grades": u32m(72),
                "grade_us": u32m(76),
                "max_grade_us": u32m(80),
                "frame_us": u32m(352),
                "max_frame_us": u32m(356),
                "overlapped_frames": u32m(360),
                "wait_no_bank": u32m(332),
                "last_copy_us": u32m(376),
                "last_lut_us": u32m(380),
                "last_hdf_us": u32m(384),
                "last_grain_us": u32m(388),
                "smp_helpers_online": u32m(404),
                "errors": u32m(120),
                "last_result": i32m(124),
                "pool_result": i32m(128),
                "disp_calls": u32m(16),
                "disp_substituted": u32m(20),
                "vsync_seq": u64m(240),
                "last_sub_raw_y": hex(u64m(224)),
                "last_stock_y": hex(u64m(232)),
            }

    # FilmSim runtime (128 B head + 96 B mid -> exact HDF style/WYSIWYG + triple-buffer lv_tb_slots!)
    filmsim: dict[str, Any] = {}
    if fs_va:
        fs_b0 = rm.read(fs_va, 128)
        if struct.unpack_from("<I", fs_b0, 0)[0] == 0x46535231:
            fs_mid = rm.read(fs_va + 4020, 96)
            fcfg = fs_b0[64:128]
            hsty = fcfg[30]
            tb = struct.unpack_from("<I", fs_mid, 80)[0]
            filmsim = {
                "cfg_active": struct.unpack_from("<I", fs_b0, 16)[0],
                "dormant": struct.unpack_from("<I", fs_b0, 20)[0],
                "film_style": fcfg[16],
                "zf_intensity": fcfg[17],
                "hdf_level": fcfg[25],
                "hdf_style": hsty,
                "hdf_style_name": HDF_STYLE_NAMES.get(hsty, f"s{hsty}"),
                "apply_mode": fcfg[27],
                "xm6_mode": fcfg[28],
                "wysiwyg_preview": fcfg[29],
                "pool_suspended": struct.unpack_from("<I", fs_mid, 76)[0],
                "lv_tb_slots": [TB_STATE_NAMES.get((tb >> (s * 3)) & 7, "?") for s in range(3)],
                "photo0_completed": struct.unpack_from("<I", fs_mid, 12)[0],
                "photo0_failed": struct.unpack_from("<I", fs_mid, 20)[0],
            }

    # V71r7SmpPool (1 single 1,008 B chunk at lut_ptr + 1792 -> header + BOTH CPU1/CPU2 helpers!)
    smp: dict[str, Any] = {}
    lut_va = to_raw_dram(lut_ptr, 2816) if anc_magic == 0x56373137 else 0
    if lut_va:
        smp_raw = rm.read(lut_va + 1792, 1008)
        (
            _sm, s_init, s_stop, s_lock, s_jwait, s_preempt,
            s_djpeg, s_drear, s_quar,
        ) = struct.unpack_from("<9I", smp_raw, 0)
        helpers = []
        for h_i in range(2):
            hoff = 896 + h_i * 64
            ph_raw, hcore, _hslot, _hsent, htid, _hsem = struct.unpack_from("<4I2i", smp_raw, hoff)
            _hstk, hjgen, _hjptr = struct.unpack_from("<3Q", smp_raw, hoff + 24)
            ph = ph_raw & 7
            helpers.append({
                "index": h_i,
                "cpu": f"CPU{hcore - 1}" if 1 <= hcore <= 4 else str(hcore),
                "phase": ph,
                "phase_name": SMP_PHASE_NAMES.get(ph, str(ph)),
                "phase_gen": ph_raw >> 3,
                "task_id": htid,
                "job_gen": hjgen,
            })
        smp = {
            "initialized": s_init,
            "stopped": s_stop,
            "local_lock": s_lock,
            "jpeg_waiting": s_jwait,
            "rear_preempted_cnt": s_preempt,
            "dispatches_jpeg": s_djpeg,
            "dispatches_rear": s_drear,
            "quarantine_cnt": s_quar,
            "helpers": helpers,
        }

    # Incremental FlightRing (only fetched when fl_head moved!)
    fl_events: list[dict[str, Any]] = []
    if fl_head > since_flight_seq:
        fl_full = decode_flight_ring(rm, cntfrq=cntfrq)
        fl_events = [r for r in fl_full["all_records"] if r["seq"] > since_flight_seq]

    # Incremental LiveRuntime.stream.log
    st_head = 0
    st_events: list[dict[str, Any]] = []
    if lr_va:
        st_head = rm.u32(lr_va + 13508)
        if st_head > since_stream_seq:
            oldest = max(0, st_head - 128)
            start = max(since_stream_seq, oldest)
            for idx in range(start, st_head):
                eb = rm.read(lr_va + 13520 + (idx & 127) * 24, 24)
                t_us, et, a, b = struct.unpack("<QIIQ", eb)
                st_events.append({
                    "t_us": t_us, "t_s": round(t_us / 1_000_000.0, 4),
                    "type": et, "type_name": LIVE_EV_NAMES.get(et, f"EV_{et}"),
                    "a": a, "b": b,
                })

    frame = {
        "source": "readonly_fast_fallback",
        "schema": 2,
        "host_ts": round(time.time(), 4),
        "more_pending": 0,
        "build_id": c["build_id"],
        "cntpct_el0": cntpct,
        "cntfrq_el0": cntfrq,
        "uptime_s": round(cntpct / cntfrq, 3),
        "current_el": cur_el,
        "daif": daif,
        "standby_quiesce": standby_q,
        "display": "EVF" if panel_l0 == 1 else "LCD",
        "menu": {
            "page_id": menu["page_id"],
            "page_hex": menu["page_hex"],
            "selected": menu["selected"],
            "count": menu["count"],
            "depth": menu["stack_depth"],
        },
        "ext_ui": ext_ui,
        "key_inject_active": False,
        "rtos": rtos,
        "panic": {"latched": False},
        "heartbeats": hbs,
        "watchdog": {
            "stalled_slots": wd_stalled,
            "dumps_written": wd_dumps,
            "last_err": wd_err,
        },
        "fxcrash_present": fxcrash_present,
        "io_gate": io_gate,
        "neon": {"status": ns_status, "fail_count": ns_fails},
        "xm6": {"hw_state": xm6_hw, "loaded": xm6_loaded, "fault": xm6_fault},
        "stock_err": {
            "err_nz": serr["err_nz"],
            "nonzero_count": len(serr["nonzero_words"]),
            "first_offset": serr["nonzero_words"][0]["offset"] if serr["nonzero_words"] else None,
            "first_value": serr["nonzero_words"][0]["value"] if serr["nonzero_words"] else None,
        },
        "nf_ctrl": {
            "c64_limit": c64_lim,
            "portrait_on": bool(port_on),
            "xm6_diag_state": xst,
            "xm6_diag_mask": xmk,
            "save_dirty_mask": hex(nf_dirty),
            "cfg_saves_ok": nf_ok,
            "cfg_saves_err": nf_err,
        },
        "layer0": layer0,
        "filmsim": filmsim,
        "smp": smp,
        "lut_core": {"active": lut_master, "stage_mask": lut_mask, "generation": lut_gen},
        "flight_head": fl_head,
        "stream_head": st_head,
        "flight_events": fl_events,
        "stream_events": st_events,
    }
    return frame, lr_va


class BlackboxRecorder:
    """Continuous fsync-backed flight recorder with 300 ms pre-watchdog escalation and autopsy."""

    def __init__(
        self,
        client: Client,
        reader: ReadOnlyReader,
        out_dir: Path,
        *,
        stall_warn_ms: float = 300.0,
    ):
        self.client = client
        self.rm = reader
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.ndjson_path = self.out_dir / "blackbox_flight.ndjson"
        self.last_gasp_path = self.out_dir / "last_gasp_state.json"
        self.emergency_path = self.out_dir / "emergency_pre_crash_dump.json"
        self.stall_warn_ms = stall_warn_ms

        self.has_hil_ext = bool(client.capabilities & NF_PTP_HIL_CAP_BIT)
        self.since_flight_seq = 0
        self.since_stream_seq = 0
        self._cached_lr_va: int | None = None
        self._ro_cache: dict[str, Any] = {}
        self.frames_recorded = 0
        self.flight_events_total = 0
        self.stream_events_total = 0
        self.emergency_dumps = 0
        self._last_emergency_ts = 0.0
        self._spinlock_streak = 0
        self._smp_lock_streak = 0
        self._exc_streak: dict[str, int] = {}
        self._cpu_pin_tracker: dict[str, tuple[str, float]] = {}
        self.recent_frames: deque[dict[str, Any]] = deque(maxlen=60)
        self.warnings: list[dict[str, Any]] = []
        self._fh = self.ndjson_path.open("a", encoding="utf-8")

    def close(self) -> None:
        if self._fh and not self._fh.closed:
            self._fh.flush()
            os.fsync(self._fh.fileno())
            self._fh.close()

    def _write_frame_durable(self, frame: dict[str, Any]) -> None:
        line = json.dumps(frame, ensure_ascii=False, separators=(",", ":")) + "\n"
        self._fh.write(line)
        self._fh.flush()
        os.fsync(self._fh.fileno())
        tmp = self.last_gasp_path.with_suffix(".json.tmp")
        with tmp.open("w", encoding="utf-8") as tf:
            json.dump(frame, tf, indent=2, ensure_ascii=False)
            tf.flush()
            os.fsync(tf.fileno())
        os.replace(tmp, self.last_gasp_path)

    def _query_hil_fast_diag(self) -> dict[str, Any]:
        req = struct.pack("<IQII", HIL_SUBOP_FAST_DIAG, self.since_flight_seq, self.since_stream_seq, 0)
        raw = self.client.query(NF_PTP_OP_HIL_EXT, req)
        return decode_fast_diag_packet(raw)

    def sample(self, step_name: str = "", action_detail: str = "") -> dict[str, Any]:
        """Pull one atomic diagnostic frame (draining burst ring deltas) and fsync to disk."""
        last_frame: dict[str, Any] = {}
        try:
            for _ in range(16):
                if self.has_hil_ext:
                    frame = self._query_hil_fast_diag()
                else:
                    frame, self._cached_lr_va = sample_readonly_fast(
                        self.rm,
                        since_flight_seq=self.since_flight_seq,
                        since_stream_seq=self.since_stream_seq,
                        cached_lr_va=self._cached_lr_va,
                        cache=self._ro_cache,
                    )
                frame["step"] = step_name
                frame["action"] = action_detail

                if frame["flight_events"]:
                    self.since_flight_seq = max(
                        self.since_flight_seq,
                        max(e["seq"] for e in frame["flight_events"]),
                    )
                    self.flight_events_total += len(frame["flight_events"])
                elif frame["flight_head"] > self.since_flight_seq and not frame.get("more_pending"):
                    self.since_flight_seq = frame["flight_head"]

                if frame["stream_events"]:
                    self.stream_events_total += len(frame["stream_events"])
                if not (frame.get("more_pending", 0) & 2):
                    self.since_stream_seq = max(self.since_stream_seq, frame["stream_head"])
                else:
                    self.since_stream_seq += len(frame["stream_events"])

                self.frames_recorded += 1
                self.recent_frames.append(frame)
                self._write_frame_durable(frame)
                last_frame = frame

                reasons = self._detect_early_warning(frame)
                if reasons:
                    self.warnings.append({
                        "host_ts": frame["host_ts"],
                        "step": step_name,
                        "action": action_detail,
                        "reasons": reasons,
                    })
                    now = time.monotonic()
                    if (now - self._last_emergency_ts) >= 5.0:
                        self._last_emergency_ts = now
                        self.trigger_emergency_dump(reasons, frame)

                if not frame.get("more_pending"):
                    break
        except (EOFError, OSError, TimeoutError, PtpError, BackendError, RuntimeError) as exc:
            # For PtpError/BackendError/RuntimeError, verify whether camera link actually vanished
            if isinstance(exc, (PtpError, BackendError, RuntimeError)):
                try:
                    _ = self.rm.u32(ADDR_BUILD_ID)
                    raise
                except Exception:
                    pass
            aj, am = self.write_crash_autopsy(
                f"{type(exc).__name__}: {exc}", step_name=step_name, action_detail=action_detail
            )
            raise SuddenCameraDisconnectError(
                f"Camera disconnected abruptly during {step_name}/{action_detail}: {exc}",
                autopsy_json=aj,
                autopsy_md=am,
            ) from exc
        return last_frame

    def _detect_early_warning(self, frame: dict[str, Any]) -> list[str]:
        reasons: list[str] = []
        if frame.get("panic", {}).get("latched"):
            reasons.append(f"EL1_PANIC_LATCHED(elr={frame['panic']['elr_el1']},esr={frame['panic']['esr_el1']})")
        if frame.get("fxcrash_present"):
            reasons.append("FXCRASH_BUFFER_NONEMPTY")
        if frame.get("stock_err", {}).get("err_nz"):
            reasons.append(f"STOCK_ERR_NZ(count={frame['stock_err']['nonzero_count']})")
        wd = frame.get("watchdog", {})
        if wd.get("stalled_slots", 0) != 0:
            reasons.append(f"WATCHDOG_STALLED_MASK(0x{wd['stalled_slots']:x})")
        if frame.get("neon", {}).get("fail_count", 0) > 0:
            reasons.append(f"NEON_SENTINEL_FAIL({frame['neon']['fail_count']})")
        if frame.get("xm6", {}).get("fault", 0) != 0:
            reasons.append(f"XM6_LOADER_FAULT({frame['xm6']['fault']})")

        l0 = frame.get("layer0") or {}
        if l0.get("errors", 0) > 0:
            reasons.append(f"LAYER0_ERRORS({l0['errors']},last_rc={l0.get('last_result')})")
        if l0.get("quarantined", 0) > 0:
            reasons.append(f"LAYER0_QUARANTINED({l0['quarantined']})")

        smp = frame.get("smp") or {}
        if smp.get("local_lock", 0) != 0:
            self._smp_lock_streak += 1
            if self._smp_lock_streak >= 2:
                reasons.append(f"SMP_LOCAL_LOCK_STUCK(streak={self._smp_lock_streak})")
        else:
            self._smp_lock_streak = 0

        rear_warn_ms = min(200.0, self.stall_warn_ms)
        for hb in frame.get("heartbeats", []):
            age = hb.get("age_ms")
            thresh = rear_warn_ms if hb.get("slot") in (4, 5, 6) else self.stall_warn_ms
            if hb.get("busy") and hb.get("stage", 0) != 0 and age is not None and age >= thresh:
                reasons.append(
                    f"HB_STALL_PRECURSOR({hb['name']} {hb['cpu']} stage={hb['stage_name']} age={age}ms)"
                )

        rtos = frame.get("rtos", {})
        if rtos.get("global_spinlock", 0) != 0:
            self._spinlock_streak += 1
            if self._spinlock_streak >= 3:
                reasons.append(f"GLOBAL_SPINLOCK_STUCK(streak={self._spinlock_streak})")
        else:
            self._spinlock_streak = 0

        now_m = time.monotonic()
        any_busy = any(h.get("busy") and h.get("stage", 0) != 0 for h in frame.get("heartbeats", []))
        for c in rtos.get("cpus", []):
            cname = c["cpu"]
            if c.get("exc_active"):
                self._exc_streak[cname] = self._exc_streak.get(cname, 0) + 1
                if self._exc_streak[cname] >= 2:
                    reasons.append(f"CPU_EXC_STUCK({cname} elr={c.get('exc_elr_lo')} streak={self._exc_streak[cname]})")
            else:
                self._exc_streak[cname] = 0
            # Any task prio <= 39 can starve WTDG_C3 (prio 40) if pinned continuously
            if cname in ("CPU1", "CPU2") and not c.get("idle") and c.get("tcb_prio", 99) <= 39:
                sig = f"{c['current_tcb']}:{c['task_entry_pc']}"
                prev = self._cpu_pin_tracker.get(cname)
                if prev is None or prev[0] != sig:
                    self._cpu_pin_tracker[cname] = (sig, now_m)
                else:
                    pinned_ms = (now_m - prev[1]) * 1000.0
                    if pinned_ms >= rear_warn_ms and (any_busy or c.get("irq_depth", 0) > 0):
                        reasons.append(f"RTOS_CPU_PINNED({cname} {sig} prio={c['tcb_prio']} {pinned_ms:.0f}ms)")
                    elif pinned_ms >= 2000.0:
                        # Sustained >=2s continuous prio<=39 occupancy starves WTDG_C3 (prio 40)
                        # even when individual frames complete without a single-frame stall!
                        f_us = (frame.get("layer0") or {}).get("frame_us", 0)
                        reasons.append(
                            f"CPU_STARVATION_PRECURSOR({cname} {sig} prio={c['tcb_prio']} pinned={pinned_ms:.0f}ms frame_us={f_us})"
                        )
            else:
                self._cpu_pin_tracker.pop(cname, None)

        for ev in frame.get("flight_events", []):
            if ev.get("event") in FAULT_FLIGHT_EVENTS:
                reasons.append(f"FLIGHT_FAULT({ev['event_name']} seq={ev['seq']})")
        return reasons

    def trigger_emergency_dump(self, reasons: list[str], trigger_frame: dict[str, Any]) -> dict[str, Any]:
        """Pull stalled TCB stacks (512 B each), 4 KiB FXCRASH, and full FlightRing before power cuts."""
        self.emergency_dumps += 1
        dump: dict[str, Any] = {
            "host_ts": round(time.time(), 4),
            "reasons": reasons,
            "trigger_frame": trigger_frame,
            "stalled_stacks": [],
            "fxcrash_text": "",
            "flight_ring_full": [],
        }
        try:
            # 1. Read 4 KiB FXCRASH bounce buffer at 0xA11641940
            raw_crash = self.rm.read(V71R7_DRAM_FLIGHT_PRIV_VA, 4096)
            nul = raw_crash.find(b"\x00")
            txt = (raw_crash[:nul] if nul >= 0 else raw_crash).decode("ascii", errors="replace")
            dump["fxcrash_text"] = txt

            # 2. Read full 64-slot FlightRing
            cntfrq = trigger_frame.get("cntfrq_el0", 24_000_000)
            dump["flight_ring_full"] = decode_flight_ring(self.rm, cntfrq=cntfrq)["all_records"]

            # 3. For each active non-idle CPU TCB, unwind stack base & capture top 512 B for LR/PC forensics
            for c in trigger_frame.get("rtos", {}).get("cpus", []):
                tcb_va = to_raw_dram(int(c["current_tcb"], 16), 0x40)
                if not tcb_va:
                    continue
                tb = self.rm.read(tcb_va, 0x30)
                desc_va = to_raw_dram(struct.unpack_from("<Q", tb, 0x10)[0], 0x48)
                if not desc_va:
                    continue
                db = self.rm.read(desc_va, 0x48)
                stksz, stk_base = struct.unpack_from("<QQ", db, 0x20)
                stk_va = to_raw_dram(stk_base, min(stksz, 512) if stksz else 512)
                row: dict[str, Any] = {
                    "cpu": c["cpu"],
                    "tcb": hex(tcb_va),
                    "entry_pc": hex(struct.unpack_from("<Q", db, 0x10)[0]),
                    "stksz": stksz,
                    "stk_base": hex(stk_base),
                }
                if stk_va and stksz >= 512:
                    # Capture top 512 B near stack top (stack grows downward on AArch64)
                    top_va = to_raw_dram(stk_base + stksz - 512, 512) or stk_va
                    sbytes = self.rm.read(top_va, 512)
                    # Extract plausible ROM code return addresses [0x40160000..0x45000000)
                    rom_pcs = []
                    for off in range(0, len(sbytes), 8):
                        q = struct.unpack_from("<Q", sbytes, off)[0]
                        if 0x40160000 <= q < 0x45000000 and (q & 3) == 0:
                            rom_pcs.append(hex(q))
                    row["stack_top_va"] = hex(top_va)
                    row["rom_lr_candidates"] = rom_pcs[:24]
                dump["stalled_stacks"].append(row)
        except Exception as exc:
            dump["dump_partial_error"] = f"{type(exc).__name__}: {exc}"

        with self.emergency_path.open("w", encoding="utf-8") as f:
            json.dump(dump, f, indent=2, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())
        return dump

    def poll_while(
        self,
        predicate: Callable[[dict[str, Any]], Any],
        timeout_s: float,
        *,
        interval_ms: float = 40.0,
        step_name: str = "",
        action_detail: str = "",
    ) -> Any:
        """Continuously poll blackbox frames until predicate(frame) returns truthy or timeout."""
        deadline = time.monotonic() + timeout_s
        interval_s = max(0.015, interval_ms / 1000.0)
        while True:
            t0 = time.monotonic()
            frame = self.sample(step_name=step_name, action_detail=action_detail)
            res = predicate(frame)
            if res:
                return res
            if time.monotonic() >= deadline:
                return None
            spent = time.monotonic() - t0
            rem = min(interval_s - spent, deadline - time.monotonic())
            if rem > 0.002:
                time.sleep(rem)

    def sleep_monitored(self, seconds: float, *, interval_ms: float = 40.0, step_name: str = "", action_detail: str = "") -> None:
        """Replace blind time.sleep() with continuous blackbox sampling."""
        self.poll_while(lambda _f: False, timeout_s=seconds, interval_ms=interval_ms, step_name=step_name, action_detail=action_detail)

    def pull_card_crash_logs(self, dest_dir: Path | None = None) -> dict[str, Any]:
        """Pull card-persisted crash/diag logs over USB via Mode 2 HIL_SUBOP_READ_CARD_DIAG."""
        out_root = Path(dest_dir) if dest_dir else (self.out_dir / "card_diag_logs")
        if not self.has_hil_ext:
            return {"supported": False, "reason": "firmware lacks NF_PTP_OP_HIL_EXT (caps & 0x200)", "files": {}}
        out_root.mkdir(parents=True, exist_ok=True)
        files: dict[str, Any] = {}
        for fid, fname in CARD_DIAG_FILES.items():
            buf = bytearray()
            offset = 0
            found = False
            for _ in range(128):  # bounded <= 120 KiB per file
                req = struct.pack("<IIII", HIL_SUBOP_READ_CARD_DIAG, fid, offset, 960)
                resp = self.client.query(NF_PTP_OP_HIL_EXT, req)
                if len(resp) < 16:
                    break
                magic, flags, _off, got = struct.unpack_from("<4I", resp, 0)
                if magic != 0x314C4948:
                    break
                found = bool(flags & 1)
                eof = bool(flags & 2)
                if not found:
                    break
                chunk = resp[16 : 16 + got]
                buf.extend(chunk)
                offset += len(chunk)
                if eof or len(chunk) == 0:
                    break
            if found and buf:
                p = out_root / fname
                p.write_bytes(bytes(buf))
                files[fname] = {"found": True, "bytes": len(buf), "path": str(p)}
            else:
                files[fname] = {"found": found, "bytes": 0}
        return {"supported": True, "files": files}

    def write_crash_autopsy(self, error_msg: str, step_name: str = "", action_detail: str = "") -> tuple[Path, Path]:
        """Immediately synthesize CRASH_AUTOPSY_REPORT.md + crash_autopsy.json on abrupt disconnect."""
        frames = list(self.recent_frames)
        last = frames[-1] if frames else {}
        autopsy = {
            "event": "SUDDEN_CAMERA_DISCONNECT_OR_POWER_OFF",
            "host_ts": round(time.time(), 4),
            "error": error_msg,
            "step": step_name,
            "action": action_detail,
            "frames_recorded": self.frames_recorded,
            "flight_events_total": self.flight_events_total,
            "stream_events_total": self.stream_events_total,
            "emergency_dumps": self.emergency_dumps,
            "warnings": self.warnings[-20:],
            "last_frame": last,
            "recent_timeline_count": len(frames),
            "blackbox_ndjson": str(self.ndjson_path),
            "emergency_dump_file": str(self.emergency_path) if self.emergency_path.exists() else None,
        }
        aj = self.out_dir / "crash_autopsy.json"
        am = self.out_dir / "CRASH_AUTOPSY_REPORT.md"
        with aj.open("w", encoding="utf-8") as f:
            json.dump(autopsy, f, indent=2, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())

        md_lines = [
            "# Nikon Z8 Sudden Disconnect / Power-Off Crash Autopsy Report",
            "",
            f"- **Disconnect Error**: `{error_msg}`",
            f"- **Executing Step / Action**: `{step_name}` / `{action_detail}`",
            f"- **Frames Recorded (fsync-ed)**: `{self.frames_recorded}` (`FlightRing={self.flight_events_total}`, `StreamLog={self.stream_events_total}`)",
            f"- **Pre-Crash Emergency Dumps**: `{self.emergency_dumps}`",
            "",
            "## Last Captured Kernel & 3-Core RTOS State (`T - <=40 ms`)",
        ]
        if last:
            md_lines.append(f"- **Uptime**: `{last.get('uptime_s')} s` | **Build ID**: `{last.get('build_id')}` | **Menu**: `{last.get('menu')}` | **ExtUI**: `{last.get('ext_ui')}`")
            md_lines.append(f"- **Panic Latch**: `{last.get('panic')}` | **Stock Error**: `{last.get('stock_err')}` | **Watchdog**: `{last.get('watchdog')}` | **FXCRASH**: `{last.get('fxcrash_present')}`")
            md_lines.append(f"- **IoGate**: `{last.get('io_gate')}` | **XM6**: `{last.get('xm6')}` | **Spinlock**: `{last.get('rtos', {}).get('global_spinlock')}`")
            if last.get("layer0"):
                md_lines.append(f"- **Layer0 Preview**: `{last.get('layer0')}`")
            if last.get("filmsim"):
                md_lines.append(f"- **FilmSim / HDF / Triple-Buffer**: `{last.get('filmsim')}`")
            if last.get("smp"):
                md_lines.append(f"- **3-Core SMP Pool**: `{last.get('smp')}`")
            if last.get("lut_core"):
                md_lines.append(f"- **LutCore**: `{last.get('lut_core')}`")
            md_lines.append("")
            md_lines.append("### 3-Core Nikon ITRON RTOS Running Tasks")
            for c in last.get("rtos", {}).get("cpus", []):
                md_lines.append(
                    f"- `{c['cpu']}`: tcb=`{c['current_tcb']}` entry=`{c['task_entry_pc']}` prio=`{c['tcb_prio']}` state=`{c['tcb_state']}` irq_depth=`{c['irq_depth']}` exc=`{c['exc_active']}`"
                )
            md_lines.append("")
            md_lines.append("### Active Pipeline Heartbeats")
            for hb in last.get("heartbeats", []):
                if hb.get("busy") or hb.get("stage", 0) != 0:
                    md_lines.append(
                        f"- `{hb['name']}` ({hb['cpu']}): stage=`{hb['stage_name']}` busy=`{hb['busy']}` age=`{hb['age_ms']} ms` cap=`{hb['cap_num']}`"
                    )
        if frames:
            md_lines.append("")
            md_lines.append("## Last 15 Frames Timeline Before Disconnect")
            md_lines.append("| Uptime | Menu / ExtUI | FilmSim HDF / WYSI / TB | Layer0 (route/grades/hdf_us/frame_us/wait) | SMP (lock/H0/H1) | CPU1 / CPU2 Entry | Active Rear HB |")
            md_lines.append("|---:|---|---|---|---|---|---|")
            for fr in frames[-15:]:
                l0 = fr.get("layer0") or {}
                fs = fr.get("filmsim") or {}
                sp = fr.get("smp") or {}
                h_str = ",".join(f"{h.get('phase_name','?')}" for h in (sp.get("helpers") or []))
                cpus = fr.get("rtos", {}).get("cpus") or []
                c12 = "/".join(
                    ("IDLE" if c.get("idle") else f"{c.get('task_entry_pc')}(p{c.get('tcb_prio')})")
                    for c in cpus[1:3]
                )
                rhb = ",".join(
                    f"{h['name']}:{h['stage_name']}({h['age_ms']}ms)"
                    for h in (fr.get("heartbeats") or [])
                    if h.get("slot") in (4, 5, 6) and (h.get("busy") or h.get("stage", 0) != 0)
                ) or "idle"
                eu = fr.get("ext_ui") or {}
                mn = fr.get("menu") or {}
                md_lines.append(
                    f"| {fr.get('uptime_s', 0):.3f}s | {mn.get('page_hex','?')}/{eu.get('view_name','?')}:{eu.get('cursor_row',0)} "
                    f"| {fs.get('hdf_style_name', fs.get('hdf_style','?'))}/L{fs.get('hdf_level',0)} w={fs.get('wysiwyg_preview','?')} tb={fs.get('lv_tb_slots','?')} "
                    f"| {l0.get('route_name','?')} g={l0.get('grades',0)} hdf={l0.get('last_hdf_us',0)}us f={l0.get('frame_us',0)}us wn={l0.get('wait_no_bank',0)} "
                    f"| lk={sp.get('local_lock',0)} [{h_str}] | {c12} | {rhb} |"
                )
        if self.warnings:
            md_lines.append("")
            md_lines.append("## Pre-Disconnect Early Warnings")
            for w in self.warnings[-10:]:
                md_lines.append(f"- `t={w['host_ts']}` [{w['step']}]: {', '.join(w['reasons'])}")
        with am.open("w", encoding="utf-8") as f:
            f.write("\n".join(md_lines) + "\n")
            f.flush()
            os.fsync(f.fileno())
        return aj, am

    def summary(self) -> dict[str, Any]:
        return {
            "mode": "hil_fast_diag_25hz" if self.has_hil_ext else "readonly_fallback",
            "frames_recorded": self.frames_recorded,
            "flight_events_captured": self.flight_events_total,
            "stream_events_captured": self.stream_events_total,
            "warnings_count": len(self.warnings),
            "emergency_dumps": self.emergency_dumps,
            "ndjson_path": str(self.ndjson_path),
            "last_gasp_path": str(self.last_gasp_path),
        }
