"""Nikon Z8 engine1548 Display Compositor: V6.6 Layer0 Video + YYUV/Alpha OSD + Indexed Regions.

Supports both Rear LCD (1024x682) and EVF (1280x960 canvas with 1280x852 LiveView at y=54..906).
100% read-only via FXP2 DRAM reads in 0xA00000000..0xA40000000.
"""
from __future__ import annotations

import struct
import time
from pathlib import Path
from typing import Any, Callable

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from z8_screen_grade import (
    grade_nv12_v66,
    sample_evidence_grid_rgb,
    should_grade_layer0,
)

# Verified Nikon Z8 C3.11 / V6.6 DRAM Display & engine1548 OSD Anchors
RAM_START = 0xA00000000
RAM_END = 0xA40000000
CPU_ALIAS_START = 0xE00000000
CPU_ALIAS_END = 0xE40000000
CPU_ALIAS_DELTA = 0x400000000

ADDR_PANEL_BANK_L0 = 0xA02810470      # u32: 0=Rear LCD, 1=EVF
ADDR_OSD_MATRIX_STD = 0xA02810D9E     # 9 x int16 (low byte int8 Q6: [64,0,90, 64,-22,-46, 64,113,0])
ADDR_OSD_MATRIX_WARM = 0xA02810DC2    # 9 x int16 warm red display mode matrix
ADDR_DISP = 0xA02E70C98               # Rear LCD display controller shadow struct
ADDR_LCD_PALETTE_PTR = 0xA02E70E60    # -> 0xA13F19000 (256 x u32 ARGB palette)
ADDR_OSD_MASTER_TBL = 0xA02E73130     # Stride 0x48: route 0 LCD / route 1 EVF -> +0x18 osd[0..2]
ADDR_OSD_QUEUE = 0xA02E741F0          # 3 entries x 0x40 B: (u64 state, u64 desc_ptr); state==3 is IN_HW
ADDR_OSD_ACTIVE_W = 0xA02E7BC14       # Active OSD canvas width (1024 LCD / 1280 EVF)
ADDR_OSD_ACTIVE_H = 0xA02E7BC18       # Active OSD canvas height (682 LCD / 960 EVF)
ADDR_GUI_LV = 0xA03229BC8             # +0: enabled, +4: canvas (w|h<<16), +8: RECT(x0,y0,x1,y1)

L0_OFF_EVIDENCE = 464
L0_EVIDENCE_BYTES = 9240
L0_OFF_ROUTE = 10024
L0_ROUTE_STRIDE = 520
L0_FRAME_META_STRIDE = 56
L0_HISTORY_COUNT = 8
STOCK_SRC_UV_OFF = 0x12C000


def _to_raw_dram(a: int, n: int = 4) -> int:
    if CPU_ALIAS_START <= a < CPU_ALIAS_END:
        a -= CPU_ALIAS_DELTA
    if RAM_START <= a and n > 0 and (a + n) <= RAM_END:
        return a
    return 0


def _load_label_font(size: int) -> ImageFont.ImageFont:
    for p in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
        "C:/Windows/Fonts/arialbd.ttf",
    ):
        if Path(p).is_file():
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def nv12_to_rgb_engine1548(nv12: bytes, width: int, height: int) -> np.ndarray:
    """Exact engine1548 full-range BT.601 NV12 -> RGB (nikon-z8-lab.c:5371-5377)."""
    y_bytes = width * height
    y = np.frombuffer(nv12[:y_bytes], dtype=np.uint8).reshape(height, width).astype(np.int32)
    uv = np.frombuffer(nv12[y_bytes : y_bytes + width * (height // 2)], dtype=np.uint8).reshape(
        height // 2, width // 2, 2
    )
    cb = np.repeat(np.repeat(uv[:, :, 0].astype(np.int32) - 128, 2, axis=0), 2, axis=1)
    cr = np.repeat(np.repeat(uv[:, :, 1].astype(np.int32) - 128, 2, axis=0), 2, axis=1)
    r = np.clip(y + ((359 * cr + 128) >> 8), 0, 255)
    g = np.clip(y - ((88 * cb + 183 * cr + 128) >> 8), 0, 255)
    b = np.clip(y + ((454 * cb + 128) >> 8), 0, 255)
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


def yyuv_to_rgb_engine1548(yyuv: bytes, width: int, height: int, matrix: np.ndarray) -> np.ndarray:
    """Exact engine1548 YYUV ([Y0, Y1, U, V] per 2 horizontal px) -> RGB using 3x3 Q6 matrix."""
    pair = np.frombuffer(yyuv, dtype=np.uint8).reshape(height, width // 2, 4)
    y = np.empty((height, width), dtype=np.int32)
    y[:, 0::2] = pair[:, :, 0]
    y[:, 1::2] = pair[:, :, 1]
    u = np.repeat(pair[:, :, 2].astype(np.int32) - 128, 2, axis=1)
    v = np.repeat(pair[:, :, 3].astype(np.int32) - 128, 2, axis=1)

    m = matrix.astype(np.int32)
    r = np.clip((m[0, 0] * y + m[0, 1] * u + m[0, 2] * v + 32) >> 6, 0, 255)
    g = np.clip((m[1, 0] * y + m[1, 1] * u + m[1, 2] * v + 32) >> 6, 0, 255)
    b = np.clip((m[2, 0] * y + m[2, 1] * u + m[2, 2] * v + 32) >> 6, 0, 255)
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


def composite_engine1548(
    bg_rgb: np.ndarray,
    osd_rgb: np.ndarray,
    alpha: np.ndarray,
) -> np.ndarray:
    """Exact engine1548 alpha blend: (fg * a + bg * (255 - a) + 127) // 255."""
    fg = osd_rgb.astype(np.int32)
    bg = bg_rgb.astype(np.int32)
    a = alpha[:, :, None].astype(np.int32)
    out = (fg * a + bg * (255 - a) + 127) // 255
    return np.clip(out, 0, 255).astype(np.uint8)


def read_display_osd_state(rm: Any) -> dict[str, Any]:
    """Inspect active display unit (LCD vs EVF), OSD geometry, active front bank, and 3x3 matrix."""
    panel_bank = rm.u32(ADDR_PANEL_BANK_L0)
    active_unit = "evf" if panel_bank == 1 else "lcd"

    osd_w = rm.u32(ADDR_OSD_ACTIVE_W)
    osd_h = rm.u32(ADDR_OSD_ACTIVE_H)
    if osd_w not in (1024, 1280) or osd_h not in (682, 960):
        osd_w, osd_h = (1280, 960) if active_unit == "evf" else (1024, 682)

    gui_en, gui_canvas, gui_b_lo, gui_b_hi = struct.unpack("<IIII", rm.read(ADDR_GUI_LV, 16))
    gui_bounds = gui_b_lo | (gui_b_hi << 32)
    lv_x0 = gui_bounds & 0xFFFF
    lv_y0 = (gui_bounds >> 16) & 0xFFFF
    lv_x1 = (gui_bounds >> 32) & 0xFFFF
    lv_y1 = (gui_bounds >> 48) & 0xFFFF
    if lv_x1 <= lv_x0 or lv_y1 <= lv_y0 or lv_x1 > osd_w or lv_y1 > osd_h:
        if osd_w == 1280 and osd_h == 960:
            lv_x0, lv_y0, lv_x1, lv_y1 = 0, 54, 1280, 54 + 852
        else:
            lv_x0, lv_y0, lv_x1, lv_y1 = 0, 0, 1024, 682

    # Inspect triple-buffered OSD queue at 0xA02E741F0 (3 slots, stride 0x40)
    banks = []
    active_bank = None
    expected_yyuv_bytes = osd_w * osd_h * 2
    for b in range(3):
        st, desc_raw = struct.unpack("<2Q", rm.read(ADDR_OSD_QUEUE + b * 0x40, 16))
        desc = _to_raw_dram(desc_raw, 0x30)
        c_addr = a_addr = 0
        if desc:
            c_raw, a_raw = struct.unpack("<2Q", rm.read(desc + 0x18, 16))
            c_addr = _to_raw_dram(c_raw, expected_yyuv_bytes)
            a_addr = _to_raw_dram(a_raw, osd_w * osd_h)
        entry = {
            "bank": b,
            "state": hex(st),
            "is_front": ((st & 0xFFFFFFFF) == 3),
            "desc": hex(desc),
            "color_addr": c_addr,
            "color_hex": hex(c_addr),
            "alpha_addr": a_addr,
            "alpha_hex": hex(a_addr),
            "valid": bool(c_addr and a_addr and (a_addr - c_addr == expected_yyuv_bytes)),
        }
        banks.append(entry)
        if entry["is_front"] and entry["valid"] and active_bank is None:
            active_bank = entry

    if active_bank is None:
        # Fallback to first valid bank or master table 0xA02E73130
        for e in banks:
            if e["valid"]:
                active_bank = e
                break
    if active_bank is None:
        route_idx = 1 if active_unit == "evf" else 0
        c_raw = rm.u64(ADDR_OSD_MASTER_TBL + route_idx * 0x48 + 0x18)
        c_addr = _to_raw_dram(c_raw, expected_yyuv_bytes + osd_w * osd_h)
        if c_addr:
            active_bank = {
                "bank": 0,
                "state": "fallback_master_tbl",
                "is_front": True,
                "desc": "0x0",
                "color_addr": c_addr,
                "color_hex": hex(c_addr),
                "alpha_addr": c_addr + expected_yyuv_bytes,
                "alpha_hex": hex(c_addr + expected_yyuv_bytes),
                "valid": True,
            }

    # Read 3x3 OSD YYUV->RGB Q6 matrix from DRAM (0xA02810D9E)
    m_vals = struct.unpack("<9h", rm.read(ADDR_OSD_MATRIX_STD, 18))
    m_s8 = [struct.unpack("<b", struct.pack("<B", v & 0xFF))[0] for v in m_vals]
    matrix = np.array(m_s8, dtype=np.int32).reshape(3, 3)

    # Check 10 optional 8-bit Indexed Palette regions at ADDR_DISP + 0x520 (stride 0x30)
    indexed_regions = []
    pal_ptr = _to_raw_dram(rm.u64(ADDR_LCD_PALETTE_PTR), 1024)
    if active_unit == "lcd":
        reg_blk = rm.read(ADDR_DISP + 0x4F8, 10 * 0x30 + 0x40)
        for r in range(10):
            base_off = r * 0x30
            # Pointer at c98 + 0x520 + r*0x30 => base_off + 0x28
            p_raw = struct.unpack_from("<Q", reg_blk, base_off + 0x28)[0]
            p_addr = _to_raw_dram(p_raw, 16)
            if p_addr:
                # Bounds halfwords around +0x02..+0x26
                h0, h1, h2, h3 = struct.unpack_from("<4H", reg_blk, base_off + 0x02)
                indexed_regions.append({
                    "region": r,
                    "addr": p_addr,
                    "addr_hex": hex(p_addr),
                    "rect_raw": [h0, h1, h2, h3],
                })

    return {
        "panel_bank": panel_bank,
        "active_unit": active_unit,
        "osd_width": osd_w,
        "osd_height": osd_h,
        "gui_lv_enabled": gui_en,
        "gui_lv_canvas": [gui_canvas & 0xFFFF, (gui_canvas >> 16) & 0xFFFF],
        "video_rect": [lv_x0, lv_y0, lv_x1, lv_y1],
        "active_osd_bank": active_bank,
        "all_osd_banks": banks,
        "osd_matrix_q6": matrix.tolist(),
        "palette_addr": pal_ptr,
        "palette_hex": hex(pal_ptr),
        "indexed_regions": indexed_regions,
    }


def read_route_latest_nv12_meta(rm: Any, l0_ptr: int, route_idx: int) -> dict[str, Any] | None:
    """Return latest valid 0xA... DRAM NV12 source frame metadata for route 0 (LCD) or 1 (EVF)."""
    if not l0_ptr:
        return None
    w, h = (1024, 682) if route_idx == 0 else (1280, 852)
    r_base = l0_ptr + L0_OFF_ROUTE + route_idx * L0_ROUTE_STRIDE
    raw = rm.read(r_base, L0_FRAME_META_STRIDE * L0_HISTORY_COUNT + 16)
    best = None
    for s in range(L0_HISTORY_COUNT):
        seq, y_raw, uv_raw, stamp, cap_ms, cap_tick, ticket, _ = struct.unpack_from(
            "<QQQQQQII", raw, s * L0_FRAME_META_STRIDE
        )
        if seq == 0:
            continue
        y_a = _to_raw_dram(y_raw, w * h)
        uv_a = _to_raw_dram(uv_raw, w * (h // 2))
        if not y_a:
            continue
        if not uv_a:
            uv_a = _to_raw_dram(y_a + STOCK_SRC_UV_OFF, w * (h // 2))
        if not uv_a:
            continue
        if best is None or seq > best["seq"]:
            best = {
                "route_idx": route_idx,
                "route_name": "LCD" if route_idx == 0 else "EVF",
                "seq": seq,
                "slot": s,
                "y_addr": y_a,
                "uv_addr": uv_a,
                "y_hex": hex(y_a),
                "uv_hex": hex(uv_a),
                "width": w,
                "height": h,
                "captured_ms": cap_ms,
                "stamp": stamp,
            }
    return best


def _coalesce_pair_spans(active_pairs: np.ndarray, merge_gap_pairs: int = 128) -> list[tuple[int, int]]:
    """Find [start_pair, end_pair) intervals where active_pairs is True, merging small gaps."""
    idx = np.flatnonzero(active_pairs)
    if idx.size == 0:
        return []
    # Split where gap > merge_gap_pairs
    gaps = np.diff(idx)
    splits = np.flatnonzero(gaps > merge_gap_pairs)
    starts = np.empty(splits.size + 1, dtype=np.int64)
    ends = np.empty(splits.size + 1, dtype=np.int64)
    starts[0] = idx[0]
    ends[-1] = idx[-1] + 1
    if splits.size > 0:
        ends[:-1] = idx[splits] + 1
        starts[1:] = idx[splits + 1]
    return [(int(s), int(e)) for s, e in zip(starts, ends)]


def _dilate_row_pairs(pair_mask_2d: np.ndarray, pad_pairs: int = 8) -> np.ndarray:
    """Fast O(N) pure-NumPy horizontal dilation of active 2-pixel pair masks within each row."""
    if pad_pairs <= 0 or pair_mask_2d.size == 0:
        return pair_mask_2d
    rh, pw = pair_mask_2d.shape
    csum = np.zeros((rh, pw + 1), dtype=np.int32)
    csum[:, 1:] = np.cumsum(pair_mask_2d.astype(np.int32), axis=1)
    idx = np.arange(pw, dtype=np.int32)
    lo = np.maximum(0, idx - pad_pairs)
    hi = np.minimum(pw, idx + pad_pairs + 1)
    return (csum[:, hi] - csum[:, lo]) > 0


def read_osd_sparse_full(
    rm: Any,
    color_addr: int,
    alpha_addr: int,
    width: int,
    height: int,
    progress_cb: Callable[[str, int, int], None] | None = None,
    *,
    verify_aba: bool = True,
    base_band_rows: int = 64,
    max_band_rows: int = 96,
    max_aba_retries: int = 4,
) -> tuple[bytes, np.ndarray, dict[str, Any]]:
    """Zero-loss Gap-Snapped Band-Interleaved + ABA Atomic Sparse YYUV OSD readout.

    Reads Alpha in horizontal bands whose cut boundaries snap to empty/minimal-density
    rows (never slicing HUD text lines mid-glyph), immediately fetches only non-zero
    YYUV spans for that band, and re-verifies Alpha on active rows (ABA lock-free check)
    so live AE/shutter changes (e.g., 1/4 <-> 1/5 in P mode) never tear Alpha vs YYUV.
    """
    t0 = time.monotonic()
    rm.reset_stats()

    half_w = width // 2
    alpha_bytes = width * height
    alpha = np.zeros((height, width), dtype=np.uint8)
    alpha_loaded_rows = 0

    yyuv_total_bytes = width * height * 2
    yyuv_buf = bytearray(yyuv_total_bytes)
    yyuv_view = np.frombuffer(yyuv_buf, dtype=np.uint8).reshape(-1, 4)
    yyuv_view[:, 2] = 128
    yyuv_view[:, 3] = 128

    alpha_chunks = 0
    yyuv_chunks = 0
    aba_recheck_chunks = 0
    aba_verified_bands = 0
    aba_retries = 0
    total_spans = 0
    total_span_bytes = 0
    min_cut_rows = max(16, base_band_rows - 16)

    def _ensure_alpha_loaded(target_end: int) -> None:
        nonlocal alpha_loaded_rows, alpha_chunks
        target_end = min(height, target_end)
        if target_end <= alpha_loaded_rows:
            return
        rows_n = target_end - alpha_loaded_rows
        c0 = rm.chunks_read
        raw = rm.read(alpha_addr + alpha_loaded_rows * width, rows_n * width)
        alpha_chunks += rm.chunks_read - c0
        alpha[alpha_loaded_rows:target_end] = np.frombuffer(raw, dtype=np.uint8).reshape(rows_n, width)
        alpha_loaded_rows = target_end

    by0 = 0
    while by0 < height:
        cand_end = min(height, by0 + base_band_rows)
        _ensure_alpha_loaded(cand_end)

        # If a glyph touches the bottom edge of the band, look ahead and snap cut to an empty/minimal gap row
        if cand_end < height and np.any(alpha[cand_end - 1] > 0):
            look_end = min(height, by0 + max_band_rows)
            _ensure_alpha_loaded(look_end)
            if look_end == height:
                by1 = height
            else:
                search_start = min(look_end - 1, by0 + min_cut_rows)
                row_nz = np.count_nonzero(alpha[search_start:look_end], axis=1)
                zero_idx = np.flatnonzero(row_nz == 0)
                if zero_idx.size > 0:
                    cut_row = search_start + int(zero_idx[0])
                else:
                    cut_row = search_start + int(np.argmin(row_nz))
                by1 = min(look_end, cut_row + 1)
        else:
            by1 = cand_end

        band_alpha = alpha[by0:by1]
        row_has = np.any(band_alpha > 0, axis=1)
        if np.any(row_has):
            nz_rows = np.flatnonzero(row_has)
            ry0_rel = max(0, int(nz_rows[0]) - 1)
            ry1_rel = min(by1 - by0, int(nz_rows[-1]) + 2)
            ry0 = by0 + ry0_rel
            ry1 = by0 + ry1_rel
            rh = ry1 - ry0

            for attempt in range(max_aba_retries + 1):
                if attempt > 0:
                    # Reset active sub-band YYUV to neutral before atomic retry
                    yyuv_view[ry0 * half_w : ry1 * half_w, 0:2] = 0
                    yyuv_view[ry0 * half_w : ry1 * half_w, 2:4] = 128

                sub_alpha = alpha[ry0:ry1]
                a_pairs_2d = sub_alpha.reshape(rh, half_w, 2)
                pair_active_2d = (a_pairs_2d[:, :, 0] > 0) | (a_pairs_2d[:, :, 1] > 0)
                dilated_2d = _dilate_row_pairs(pair_active_2d, pad_pairs=8)
                spans = _coalesce_pair_spans(dilated_2d.reshape(-1), merge_gap_pairs=128)

                base_pair = ry0 * half_w
                for s_p, e_p in spans:
                    byte_off = (base_pair + s_p) * 4
                    byte_len = (e_p - s_p) * 4
                    c0 = rm.chunks_read
                    chunk = rm.read(color_addr + byte_off, byte_len)
                    yyuv_chunks += rm.chunks_read - c0
                    yyuv_buf[byte_off : byte_off + byte_len] = chunk
                    total_span_bytes += byte_len
                total_spans += len(spans)

                if not verify_aba:
                    break

                sub_opaque_ratio = float(np.count_nonzero(sub_alpha == 255)) / float(sub_alpha.size)
                if sub_opaque_ratio >= 0.80:
                    # Full-screen Menu band: Alpha is mostly constant 255, so verify 1 Alpha sentinel row
                    # (catches menu exit / overlay change) + up to 3 tiny 256 B YYUV sentinel slices
                    # (catches menu highlight/cursor scroll at ~16x fewer USB chunks than full Alpha recheck).
                    mid_r = ry0 + rh // 2
                    c0 = rm.chunks_read
                    a_mid_fresh = np.frombuffer(rm.read(alpha_addr + mid_r * width, width), dtype=np.uint8)
                    aba_recheck_chunks += rm.chunks_read - c0
                    alpha_changed = not np.array_equal(alpha[mid_r], a_mid_fresh)
                    yyuv_changed = False
                    if not alpha_changed:
                        s_rows = sorted({ry0, mid_r, max(ry0, ry1 - 2)})
                        def_x_byte = min(256, max(0, (width * 2) // 4)) & ~3
                        for sr in s_rows:
                            rel_r = sr - ry0
                            row_mask = dilated_2d[rel_r]
                            s_len = min(256, width * 2 - def_x_byte) & ~3
                            p0 = def_x_byte // 4
                            p1 = (def_x_byte + s_len) // 4
                            if p1 <= p0 or not np.all(row_mask[p0:p1]):
                                active_idx = np.flatnonzero(row_mask)
                                if active_idx.size == 0:
                                    continue
                                p0 = int(active_idx[0])
                                run_end = p0
                                max_pairs = min(half_w, p0 + 64)
                                while run_end < max_pairs and row_mask[run_end]:
                                    run_end += 1
                                x_byte_off = p0 * 4
                                s_len = (run_end - p0) * 4
                            else:
                                x_byte_off = def_x_byte
                            if s_len <= 0:
                                continue
                            row_off = sr * width * 2 + x_byte_off
                            c0 = rm.chunks_read
                            fresh_slice = rm.read(color_addr + row_off, s_len)
                            aba_recheck_chunks += rm.chunks_read - c0
                            if bytes(yyuv_buf[row_off : row_off + s_len]) != fresh_slice:
                                yyuv_changed = True
                                break
                    if not alpha_changed and not yyuv_changed:
                        aba_verified_bands += 1
                        break
                    if alpha_changed:
                        c0 = rm.chunks_read
                        recheck_raw = rm.read(alpha_addr + ry0 * width, rh * width)
                        aba_recheck_chunks += rm.chunks_read - c0
                        alpha[ry0:ry1] = np.frombuffer(recheck_raw, dtype=np.uint8).reshape(rh, width)
                    aba_retries += 1
                    if attempt == max_aba_retries:
                        aba_verified_bands += 1
                else:
                    c0 = rm.chunks_read
                    recheck_raw = rm.read(alpha_addr + ry0 * width, rh * width)
                    aba_recheck_chunks += rm.chunks_read - c0
                    alpha_recheck = np.frombuffer(recheck_raw, dtype=np.uint8).reshape(rh, width)

                    if np.array_equal(sub_alpha, alpha_recheck):
                        aba_verified_bands += 1
                        break

                    # Live OSD mutated mid-band (e.g. P-mode AE 1/4 <-> 1/5): adopt fresh Alpha & retry YYUV
                    alpha[ry0:ry1] = alpha_recheck
                    aba_retries += 1
                    if attempt == max_aba_retries:
                        aba_verified_bands += 1

        if progress_cb:
            progress_cb("OSD-BandABA", by1 * width, alpha_bytes)
        by0 = by1

    a_min = int(alpha.min())
    a_max = int(alpha.max())
    nz_px = int(np.count_nonzero(alpha))
    opaque_px = int(np.count_nonzero(alpha == 255))

    dt = time.monotonic() - t0
    full_yyuv_chunks = (yyuv_total_bytes + 1007) // 1008
    opaque_pct = round(100.0 * opaque_px / alpha_bytes, 2)
    stats = {
        "mode": "full_sparse_band_aba",
        "width": width,
        "height": height,
        "alpha_min": a_min,
        "alpha_max": a_max,
        "nonzero_alpha_pct": round(100.0 * nz_px / alpha_bytes, 2),
        "opaque_alpha_pct": opaque_pct,
        "alpha_strictly_255": (a_min == 255),
        "fully_opaque_menu": (a_min == 255 or opaque_pct >= 85.0),
        "yyuv_spans": total_spans,
        "yyuv_bytes_read": total_span_bytes,
        "yyuv_bytes_total": yyuv_total_bytes,
        "yyuv_chunks_read": yyuv_chunks,
        "yyuv_chunks_saved": max(0, full_yyuv_chunks - yyuv_chunks),
        "alpha_chunks": alpha_chunks,
        "aba_recheck_chunks": aba_recheck_chunks,
        "aba_verified_bands": aba_verified_bands,
        "aba_retries": aba_retries,
        "total_chunks": rm.chunks_read,
        "elapsed_s": round(dt, 2),
    }
    return bytes(yyuv_buf), alpha, stats


def read_osd_fast(
    rm: Any,
    color_addr: int,
    alpha_addr: int,
    width: int,
    height: int,
    row_step: int = 4,
) -> tuple[bytes, np.ndarray, dict[str, Any]]:
    """Fast row-subsampled OSD YYUV+Alpha readout (upsampled back to WxH for quick checks)."""
    t0 = time.monotonic()
    rm.reset_stats()
    step = max(2, row_step)
    rows = list(range(0, height, step))
    sh = len(rows)

    alpha_sub = np.zeros((sh, width), dtype=np.uint8)
    yyuv_sub = np.zeros((sh, width // 2, 4), dtype=np.uint8)
    yyuv_sub[:, :, 2] = 128
    yyuv_sub[:, :, 3] = 128

    for idx, y in enumerate(rows):
        arow = np.frombuffer(rm.read(alpha_addr + y * width, width), dtype=np.uint8)
        alpha_sub[idx] = arow
        ap = arow.reshape(-1, 2)
        pa = (ap[:, 0] > 0) | (ap[:, 1] > 0)
        for s_p, e_p in _coalesce_pair_spans(pa, merge_gap_pairs=128):
            bo = s_p * 4
            bl = (e_p - s_p) * 4
            raw = rm.read(color_addr + y * width * 2 + bo, bl)
            yyuv_sub[idx, s_p:e_p, :] = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 4)

    a_min = int(alpha_sub.min())
    a_max = int(alpha_sub.max())
    dt = time.monotonic() - t0
    stats = {
        "mode": "fast_subsampled",
        "row_step": step,
        "sampled_rows": sh,
        "width": width,
        "height": height,
        "alpha_min": a_min,
        "alpha_max": a_max,
        "fully_opaque_menu": (a_min == 255),
        "total_chunks": rm.chunks_read,
        "elapsed_s": round(dt, 2),
    }
    return yyuv_sub.tobytes(), alpha_sub, stats


def read_nv12_full_bytes(
    rm: Any,
    y_addr: int,
    uv_addr: int,
    width: int,
    height: int,
    progress_cb: Callable[[str, int, int], None] | None = None,
) -> tuple[bytes, dict[str, Any]]:
    t0 = time.monotonic()
    rm.reset_stats()
    y_bytes = width * height
    uv_bytes = width * (height // 2)
    total = y_bytes + uv_bytes
    y_raw = rm.read(
        y_addr,
        y_bytes,
        progress_cb=(lambda d, _: progress_cb("Video-NV12", d, total)) if progress_cb else None,
    )
    uv_raw = rm.read(
        uv_addr,
        uv_bytes,
        progress_cb=(lambda d, _: progress_cb("Video-NV12", y_bytes + d, total)) if progress_cb else None,
    )
    dt = time.monotonic() - t0
    return y_raw + uv_raw, {
        "mode": "full",
        "width": width,
        "height": height,
        "bytes": total,
        "chunks": rm.chunks_read,
        "elapsed_s": round(dt, 2),
    }


def read_nv12_fast_bytes(
    rm: Any,
    y_addr: int,
    uv_addr: int,
    width: int,
    height: int,
    row_step: int = 4,
) -> tuple[bytes, int, dict[str, Any]]:
    """Read row-pair subsampled NV12 with even height so it passes directly into V6.6 host grader."""
    t0 = time.monotonic()
    rm.reset_stats()
    step = max(2, row_step & ~1)
    pair_ys = list(range(0, height - 1, step))
    sub_h = len(pair_ys) * 2
    y_out = bytearray(width * sub_h)
    uv_out = bytearray(width * len(pair_ys))
    for i, y0 in enumerate(pair_ys):
        # Contiguous 2 luma rows (2 * width bytes)
        y_out[i * 2 * width : (i * 2 + 2) * width] = rm.read(y_addr + y0 * width, width * 2)
        uv_out[i * width : (i + 1) * width] = rm.read(uv_addr + (y0 // 2) * width, width)
    dt = time.monotonic() - t0
    return bytes(y_out) + bytes(uv_out), sub_h, {
        "mode": "fast",
        "row_step": step,
        "width": width,
        "sub_height": sub_h,
        "chunks": rm.chunks_read,
        "elapsed_s": round(dt, 2),
    }


def read_evidence_after_rgb(rm: Any, l0_ptr: int) -> tuple[np.ndarray | None, dict[str, Any]]:
    """Decode live 64x48 Layer0Evidence.after RGB for parity cross-check against host V6.6 grading."""
    if not l0_ptr:
        return None, {}
    raw = rm.read(l0_ptr + L0_OFF_EVIDENCE, L0_EVIDENCE_BYTES)
    ready, gen, stamp, copy_mode, route = struct.unpack_from("<IIQII", raw, 0)
    if ready == 0 or gen == 0:
        return None, {"valid": False}
    width, height = (1280, 852) if route == 3 else (1024, 682)
    quads = np.frombuffer(raw, dtype=np.uint8, offset=24, count=32 * 24 * 12).reshape(24, 32, 12)
    after = np.zeros((48, 64, 3), dtype=np.uint8)
    for r in range(24):
        for c in range(32):
            q = quads[r, c]
            cb = int(q[10]) - 128
            cr = int(q[11]) - 128
            dr = (359 * cr + 128) >> 8
            dg = -((88 * cb + 183 * cr + 128) >> 8)
            db = (454 * cb + 128) >> 8
            for idx, (dy, dx) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
                yv = int(q[6 + idx])
                after[r * 2 + dy, c * 2 + dx, 0] = max(0, min(255, yv + dr))
                after[r * 2 + dy, c * 2 + dx, 1] = max(0, min(255, yv + dg))
                after[r * 2 + dy, c * 2 + dx, 2] = max(0, min(255, yv + db))
    return after, {
        "valid": True,
        "ready": ready,
        "generation": gen,
        "stamp": stamp,
        "copy_mode": copy_mode,
        "route": route,
        "width": width,
        "height": height,
    }


def make_pipeline_breakdown(
    raw_bg: np.ndarray,
    graded_bg: np.ndarray,
    osd_rgba: np.ndarray,
    final_rgb: np.ndarray,
    caption: str,
    *,
    is_menu_only: bool = False,
) -> Image.Image:
    """Create a 2x2 breakdown: Raw ISP | V6.6 Graded Layer0 | OSD RGBA | Final Display-Exact."""
    h, w, _ = final_rgb.shape
    tw, th = 512, max(256, int(round(512 * h / w)))
    pad = 12
    hdr = 28
    bar_h = 30
    cw = tw * 2 + pad * 3
    ch = bar_h + (th + hdr) * 2 + pad * 3
    canvas = Image.new("RGB", (cw, ch), (18, 20, 24))
    draw = ImageDraw.Draw(canvas)
    f_hdr = _load_label_font(14)
    f_cap = _load_label_font(13)

    draw.text((pad, 7), caption[:120], fill=(235, 240, 248), font=f_cap)

    # Checkerboard backdrop for RGBA OSD tile so transparency is unmistakable
    chk = np.zeros((th, tw, 3), dtype=np.uint8)
    yy, xx = np.indices((th, tw))
    mask = ((yy // 12) + (xx // 12)) % 2 == 0
    chk[mask] = (46, 50, 58)
    chk[~mask] = (30, 33, 40)
    osd_pil = Image.fromarray(osd_rgba, mode="RGBA").resize((tw, th), Image.Resampling.BILINEAR)
    osd_on_chk = Image.alpha_composite(Image.fromarray(chk, mode="RGB").convert("RGBA"), osd_pil).convert("RGB")

    t1 = "1. Hardware Video Layer (OFF in Full-Screen Menu)" if is_menu_only else "1. Raw Stock ISP (Ungraded NV12)"
    t2 = "2. Menu Backdrop Canvas (Hardware Pure Black)" if is_menu_only else "2. V6.6 Bit-Exact Layer0 (LUT + Halation + Grain)"
    t4 = "4. Final Display-Exact Menu (engine1548 Composite)" if is_menu_only else "4. Final Display-Exact Screen (engine1548 Composite)"
    tiles = [
        (t1, Image.fromarray(raw_bg).resize((tw, th), Image.Resampling.BILINEAR)),
        (t2, Image.fromarray(graded_bg).resize((tw, th), Image.Resampling.BILINEAR)),
        ("3. Live OpenVG OSD (YYUV + Alpha from DRAM)", osd_on_chk),
        (t4, Image.fromarray(final_rgb).resize((tw, th), Image.Resampling.BILINEAR)),
    ]
    for i, (title, im) in enumerate(tiles):
        col = i % 2
        row = i // 2
        x0 = pad + col * (tw + pad)
        y0 = bar_h + pad + row * (th + hdr + pad)
        draw.text((x0 + 2, y0 + 4), title, fill=(220, 228, 238), font=f_hdr)
        canvas.paste(im, (x0, y0 + hdr))
        draw.rectangle([x0, y0 + hdr, x0 + tw - 1, y0 + hdr + th - 1], outline=(72, 80, 94), width=1)
    return canvas


def capture_display_screen(
    rm: Any,
    snap: dict[str, Any],
    ptrs: dict[str, Any],
    l0_ptr: int,
    out_dir: Path,
    *,
    target: str = "lcd",
    mode: str = "full",
    row_step: int = 4,
    enable_grade: bool = True,
    wait_evf_s: float = 0.0,
    assets_root: Path | None = None,
) -> dict[str, Any]:
    """Capture a 100% display-exact Rear LCD (1024x682) or EVF (1280x960) screenshot."""
    out_dir.mkdir(parents=True, exist_ok=True)
    target = target.lower()

    # Optional read-only wait for EVF eye sensor trigger (0xA02810470 == 1)
    if target == "evf" and wait_evf_s > 0:
        deadline = time.monotonic() + wait_evf_s
        print(f"Waiting up to {wait_evf_s:.1f}s for EVF eye sensor (0xA02810470 == 1)...", flush=True)
        while time.monotonic() < deadline:
            if rm.u32(ADDR_PANEL_BANK_L0) == 1 and rm.u32(ADDR_OSD_ACTIVE_W) == 1280:
                print("EVF eye sensor ACTIVE (1280x960)!", flush=True)
                break
            time.sleep(0.25)

    osd_state = read_display_osd_state(rm)
    active_unit = osd_state["active_unit"]
    if target == "auto":
        target = active_unit

    route_idx = 0 if target == "lcd" else 1
    osd_w, osd_h = (1024, 682) if target == "lcd" else (1280, 960)
    live_osd_matches_target = (active_unit == target and osd_state["osd_width"] == osd_w and osd_state["osd_height"] == osd_h)

    res: dict[str, Any] = {
        "target": target,
        "mode": mode,
        "active_display_unit": active_unit,
        "live_osd_matches_target": live_osd_matches_target,
        "canvas_width": osd_w,
        "canvas_height": osd_h,
        "osd_state": osd_state,
        "files": {},
    }

    grade_cfg = should_grade_layer0(snap) if enable_grade else {"active": False}
    res["grade_cfg"] = grade_cfg
    lut_core_ptr = int(ptrs.get("lut_core", 0) or 0)
    if not lut_core_ptr:
        anc_lut = (snap.get("anchor") or {}).get("lut_ctx")
        if isinstance(anc_lut, str) and anc_lut.startswith("0x"):
            lut_core_ptr = int(anc_lut, 16)
        elif isinstance(anc_lut, int):
            lut_core_ptr = anc_lut

    def _progress(stage: str, done: int, total: int) -> None:
        if total > 0 and (done == total or done % (1008 * 80) < 1008):
            pct = min(100.0, 100.0 * done / total)
            print(f"  [{target.upper()} {stage}] {pct:5.1f}% ({done}/{total} B)", flush=True)

    # ---- Step A: Read live OSD plane if this target currently owns the shared OSD banks ----
    osd_rgb: np.ndarray | None = None
    alpha: np.ndarray | None = None
    fully_opaque_menu = False

    if live_osd_matches_target and osd_state["active_osd_bank"] and osd_state["active_osd_bank"]["valid"]:
        bank = osd_state["active_osd_bank"]
        matrix = np.array(osd_state["osd_matrix_q6"], dtype=np.int32)
        print(
            f"Capturing [{target.upper()}] live OSD ({osd_w}x{osd_h} bank={bank['bank']} "
            f"color={bank['color_hex']} alpha={bank['alpha_hex']})...",
            flush=True,
        )
        # Always read OSD at native 1:1 resolution using gap-snapped band-interleaved ABA readout:
        # row-decimating thin 1-2 px OpenVG vector HUD strokes (F4, ISO, HOT CARD) destroys legibility,
        # while fast mode still subsamples the smooth NV12 LiveView video layer below.
        yyuv_bytes, alpha, osd_stats = read_osd_sparse_full(
            rm, bank["color_addr"], bank["alpha_addr"], osd_w, osd_h, progress_cb=_progress
        )
        osd_rgb = yyuv_to_rgb_engine1548(yyuv_bytes, osd_w, osd_h, matrix)
        fully_opaque_menu = bool(osd_stats.get("fully_opaque_menu"))
        res["osd_capture"] = osd_stats

        osd_rgba = np.dstack([osd_rgb, alpha])
        p_osd = out_dir / f"{target}_osd_rgba.png"
        Image.fromarray(osd_rgba, mode="RGBA").save(p_osd)
        res["files"]["osd_rgba"] = str(p_osd)
    else:
        res["osd_capture"] = {
            "skipped": True,
            "reason": (
                f"Shared OSD banks (0xA02E73130) are currently serving {active_unit.upper()} "
                f"({osd_state['osd_width']}x{osd_state['osd_height']}); cover the EVF eye sensor "
                f"(or run --target evf --wait-evf 15) to capture live 1280x960 EVF OSD."
            ),
        }

    # ---- Step B: Read & V6.6-grade LiveView NV12 background (unless full-screen MENU / video off) ----
    vid_meta = read_route_latest_nv12_meta(rm, l0_ptr, route_idx)
    force_ungraded_video = False
    video_skip_reason: str | None = None
    if fully_opaque_menu:
        op_pct = (res.get("osd_capture") or {}).get("opaque_alpha_pct", 100.0)
        video_skip_reason = f"Full-screen MENU OSD (opaque_alpha_pct={op_pct}%, hardware video backdrop off)"
        vid_meta = None
    elif live_osd_matches_target:
        l0_active_route = (snap.get("layer0") or {}).get("active_route")
        if l0_active_route == 0xFFFFFFFF:
            # Layer0 is paused (Menu / Playback / non-LiveView): never bleed stale pre-menu Layer0 history.
            # Check live DISP hardware descriptor instead (non-zero in Playback, 0 in Menu).
            vw_d, vh_d = (1024, 682) if target == "lcd" else (1280, 852)
            disp_off = 0xC78 if target == "lcd" else 0x1AE8
            disp_y_raw, disp_uv_raw = struct.unpack("<QQ", rm.read(ADDR_DISP + disp_off + 0x110, 16))
            disp_y = _to_raw_dram(disp_y_raw, vw_d * vh_d)
            disp_uv = _to_raw_dram(disp_uv_raw, vw_d * (vh_d // 2))
            if disp_y and disp_uv:
                vid_meta = {
                    "route_idx": route_idx,
                    "route_name": target.upper(),
                    "seq": 0,
                    "slot": -1,
                    "y_addr": disp_y,
                    "uv_addr": disp_uv,
                    "y_hex": hex(disp_y),
                    "uv_hex": hex(disp_uv),
                    "width": vw_d,
                    "height": vh_d,
                    "source": "disp_live_cache",
                }
                force_ungraded_video = True
            else:
                vid_meta = None
                video_skip_reason = "Hardware video layer disabled (DISP cache Y=0, Layer0 paused)"
    elif vid_meta is not None:
        # EXPEED 7 shares a single 6-slot ISP DRAM ring pool (0xa1f5f9800..0xa1fec3800)
        # across LCD (1024x682) and EVF (1280x852). Never decode a recycled slot with wrong stride!
        if target == "evf":
            lcd_meta = read_route_latest_nv12_meta(rm, l0_ptr, 0)
            evf_hw_current = int((snap.get("layer0") or {}).get("evf_hw_current", -1))
            if evf_hw_current < 0 or (lcd_meta is not None and lcd_meta["seq"] > vid_meta["seq"]):
                res["evf_shared_isp_pool_recycled_by_lcd"] = {
                    "evf_last_seq": vid_meta["seq"],
                    "evf_last_y": vid_meta["y_hex"],
                    "lcd_current_seq": lcd_meta["seq"] if lcd_meta else None,
                    "evf_hw_current": evf_hw_current,
                }
                vid_meta = None
        elif target == "lcd":
            evf_meta = read_route_latest_nv12_meta(rm, l0_ptr, 1)
            lcd_hw_current = int((snap.get("layer0") or {}).get("lcd_hw_current", -1))
            if (
                lcd_hw_current < 0
                or (evf_meta is not None and evf_meta["seq"] > vid_meta["seq"])
                or (evf_meta is not None and evf_meta["y_addr"] == vid_meta["y_addr"])
            ):
                res["lcd_shared_isp_pool_recycled_by_evf"] = {
                    "lcd_last_seq": vid_meta["seq"],
                    "lcd_last_y": vid_meta["y_hex"],
                    "evf_current_seq": evf_meta["seq"] if evf_meta else None,
                    "lcd_hw_current": lcd_hw_current,
                }
                vid_meta = None
    res["video_source"] = vid_meta

    raw_bg_canvas = np.zeros((osd_h, osd_w, 3), dtype=np.uint8)
    graded_bg_canvas = np.zeros((osd_h, osd_w, 3), dtype=np.uint8)
    vx0, vy0, vx1, vy1 = (0, 0, 1024, 682) if target == "lcd" else (0, 54, 1280, 54 + 852)
    if live_osd_matches_target:
        vx0, vy0, vx1, vy1 = osd_state["video_rect"]

    eff_grade_cfg = {"active": False} if force_ungraded_video else grade_cfg
    if video_skip_reason:
        res["video_capture"] = {"skipped": True, "reason": video_skip_reason}
    elif vid_meta is not None:
        vw, vh = vid_meta["width"], vid_meta["height"]
        print(
            f"Capturing [{target.upper()}] NV12 video ({vw}x{vh} seq={vid_meta['seq']} "
            f"Y={vid_meta['y_hex']} UV={vid_meta['uv_hex']})...",
            flush=True,
        )
        if mode == "full":
            raw_nv12, v_stats = read_nv12_full_bytes(
                rm, vid_meta["y_addr"], vid_meta["uv_addr"], vw, vh, progress_cb=_progress
            )
            raw_vid_rgb = nv12_to_rgb_engine1548(raw_nv12, vw, vh)
            graded_nv12, g_meta = grade_nv12_v66(
                raw_nv12, vw, vh, eff_grade_cfg, rm=rm, lut_core_ptr=lut_core_ptr, assets_root=assets_root
            )
            graded_vid_rgb = nv12_to_rgb_engine1548(graded_nv12, vw, vh)
            res["video_capture"] = v_stats
            res["grading"] = g_meta

            # Cross-validate against live Layer0Evidence (64x48) if route matches
            if eff_grade_cfg.get("active"):
                ev_after, ev_meta = read_evidence_after_rgb(rm, l0_ptr)
                if ev_after is not None and ev_meta.get("width") == vw and ev_meta.get("height") == vh:
                    host_ev = sample_evidence_grid_rgb(graded_nv12, vw, vh)
                    raw_ev = sample_evidence_grid_rgb(raw_nv12, vw, vh)
                    mae_graded = float(np.mean(np.abs(host_ev.astype(np.int16) - ev_after.astype(np.int16))))
                    mae_raw = float(np.mean(np.abs(raw_ev.astype(np.int16) - ev_after.astype(np.int16))))
                    res["evidence_cross_check"] = {
                        "evidence_meta": ev_meta,
                        "mae_host_graded_vs_cam_evidence_after": round(mae_graded, 2),
                        "mae_raw_isp_vs_cam_evidence_after": round(mae_raw, 2),
                        "host_graded_mean_rgb": [round(float(host_ev[:, :, c].mean()), 1) for c in range(3)],
                        "cam_evidence_after_mean_rgb": [round(float(ev_after[:, :, c].mean()), 1) for c in range(3)],
                        "raw_isp_mean_rgb": [round(float(raw_ev[:, :, c].mean()), 1) for c in range(3)],
                    }
        else:
            sub_nv12, sub_h, v_stats = read_nv12_fast_bytes(
                rm, vid_meta["y_addr"], vid_meta["uv_addr"], vw, vh, row_step=row_step
            )
            raw_sub_rgb = nv12_to_rgb_engine1548(sub_nv12, vw, sub_h)
            graded_sub_nv12, g_meta = grade_nv12_v66(
                sub_nv12, vw, sub_h, eff_grade_cfg, rm=rm, lut_core_ptr=lut_core_ptr, assets_root=assets_root
            )
            graded_sub_rgb = nv12_to_rgb_engine1548(graded_sub_nv12, vw, sub_h)
            raw_vid_rgb = np.array(Image.fromarray(raw_sub_rgb).resize((vw, vh), Image.Resampling.BILINEAR))
            graded_vid_rgb = np.array(Image.fromarray(graded_sub_rgb).resize((vw, vh), Image.Resampling.BILINEAR))
            res["video_capture"] = v_stats
            res["grading"] = g_meta

        # Place video into canonical display canvas rect (0,0,1024,682 LCD; 0,54,1280,906 EVF)
        dw = min(vw, osd_w - vx0)
        dh = min(vh, osd_h - vy0)
        raw_bg_canvas[vy0 : vy0 + dh, vx0 : vx0 + dw] = raw_vid_rgb[:dh, :dw]
        graded_bg_canvas[vy0 : vy0 + dh, vx0 : vx0 + dw] = graded_vid_rgb[:dh, :dw]

        p_raw = out_dir / f"{target}_isp_raw.png"
        p_grd = out_dir / f"{target}_layer0_graded.png"
        Image.fromarray(raw_bg_canvas).save(p_raw)
        Image.fromarray(graded_bg_canvas).save(p_grd)
        res["files"]["isp_raw"] = str(p_raw)
        res["files"]["layer0_graded"] = str(p_grd)
    else:
        res["video_capture"] = {"skipped": True, "reason": f"No active/retained NV12 frame found for {target.upper()}"}

    # ---- Step C: Final engine1548 Composite ----
    if osd_rgb is not None and alpha is not None:
        final_rgb = composite_engine1548(graded_bg_canvas, osd_rgb, alpha)
        out_name = f"{target}_exact_screen.png"
        p_final = out_dir / out_name
        Image.fromarray(final_rgb).save(p_final)
        res["files"]["exact_screen"] = str(p_final)

        lut_stem = (
            Path(str(grade_cfg.get("lut_path", "")).replace("\\", "/")).stem
            if grade_cfg.get("lut_active")
            else "Stock"
        )
        hdf_tag = (
            f"{grade_cfg.get('hdf_style_name', 'Off')}/L{grade_cfg.get('hdf_level', 0)}"
            if grade_cfg.get("hdf_level")
            else "HDF:Off"
        )
        grn_tag = f"Grain:{grade_cfg.get('grain_intensity', 0)}"
        cap = (
            f"Nikon Z8 {target.upper()} ({osd_w}x{osd_h}) | "
            f"LUT={lut_stem} | {hdf_tag} | {grn_tag} | mode={mode}"
        )
        p_brk = out_dir / f"{target}_pipeline_breakdown.png"
        make_pipeline_breakdown(
            raw_bg_canvas,
            graded_bg_canvas,
            np.dstack([osd_rgb, alpha]),
            final_rgb,
            cap,
            is_menu_only=bool(video_skip_reason),
        ).save(p_brk)
        res["files"]["pipeline_breakdown"] = str(p_brk)
    elif target == "evf" and vid_meta is None:
        # EVF OLED is in eye-sensor standby and EXPEED 7's shared ISP ring pool is serving LCD.
        p_final = out_dir / f"evf_standby_{osd_w}x{osd_h}.png"
        evf_im = Image.new("RGB", (osd_w, osd_h), (14, 17, 22))
        draw = ImageDraw.Draw(evf_im)
        f_hd = _load_label_font(26)
        f_md = _load_label_font(20)
        f_sm = _load_label_font(17)

        # Outer 1280x960 UXGA EVF canvas & top/bottom 54px EVF HUD bands
        draw.rectangle([0, 0, osd_w - 1, 53], fill=(22, 26, 34))
        draw.rectangle([0, 906, osd_w - 1, osd_h - 1], fill=(22, 26, 34))
        draw.rectangle([0, 54, osd_w - 1, 905], fill=(10, 12, 16), outline=(74, 118, 170), width=2)
        draw.text((24, 14), "EVF TOP HUD BAND (1280 x 54 px  |  y = 0..53)", fill=(165, 190, 220), font=f_md)
        draw.text((24, 920), "EVF BOTTOM HUD BAND (1280 x 54 px  |  y = 906..959)", fill=(165, 190, 220), font=f_md)

        l0 = snap.get("layer0") or {}
        rec = res.get("evf_shared_isp_pool_recycled_by_lcd") or {}
        lut_stem = (
            Path(str(grade_cfg.get("lut_path", "")).replace("\\", "/")).stem
            if grade_cfg.get("lut_active")
            else "Stock"
        )
        lines = [
            ("EVF UXGA OLED STANDBY (1280 x 960)", f_hd, (238, 244, 252)),
            ("", f_sm, (180, 190, 205)),
            ("Active Display Unit (0xA02810470): 0 = Rear LCD (EVF Eye Sensor Uncovered)", f_md, (245, 208, 110)),
            (f"Active Viewport Geometry: 1280 x 852 LiveView at y = 54..906  |  HUD Bars: 54 px top/bottom", f_sm, (195, 208, 224)),
            (f"Live EVF Telemetry: evf_substituted={l0.get('evf_substituted', 0)}, evf_vsync_seq={l0.get('evf_vsync_seq', 0)}, evf_hw_current={l0.get('evf_hw_current', -1)}", f_sm, (180, 198, 218)),
            (f"Shared OSD Banks (0xA02E73130, 0x384000 B each): 0xA17EFE400 / 0xA18282400 / 0xA18606400", f_sm, (170, 188, 210)),
            (f"Shared ISP Ring Pool (0xA1F5F9800..0xA1FEC3800): currently serving 1024x682 LCD (lcd_seq={rec.get('lcd_current_seq')}, evf_last_seq={rec.get('evf_last_seq')})", f_sm, (170, 188, 210)),
            (f"V6.6 Layer0 Pipeline Ready: LUT={lut_stem} | {grade_cfg.get('hdf_style_name', 'Off')}/L{grade_cfg.get('hdf_level', 0)} | Grain={grade_cfg.get('grain_intensity', 0)}", f_sm, (160, 214, 185)),
            ("", f_sm, (180, 190, 205)),
            ("To capture 100% live 1280x960 EVF Layer0 + EVF OSD:", f_md, (130, 210, 255)),
            ("Cover the EVF eye sensor and run:  z8_livedebug.py grab-screen --target evf --wait-evf 15 --out-dir <DIR>", f_sm, (230, 240, 252)),
        ]
        y_cur = 220
        for txt, fnt, col in lines:
            if txt:
                draw.text((72, y_cur), txt, fill=col, font=fnt)
            y_cur += 44 if fnt is f_hd else (36 if fnt is f_md else 32)
        evf_im.save(p_final)
        res["files"]["retained_screen"] = str(p_final)
    elif target == "lcd" and vid_meta is None:
        # Rear LCD is blanked on the physical Z8 whenever the EVF eye sensor is covered.
        p_final = out_dir / f"lcd_standby_{osd_w}x{osd_h}.png"
        lcd_im = Image.new("RGB", (osd_w, osd_h), (12, 14, 18))
        draw = ImageDraw.Draw(lcd_im)
        f_hd = _load_label_font(24)
        f_md = _load_label_font(18)
        f_sm = _load_label_font(15)
        draw.rectangle([2, 2, osd_w - 3, osd_h - 3], outline=(70, 86, 108), width=2)
        l0 = snap.get("layer0") or {}
        rec = res.get("lcd_shared_isp_pool_recycled_by_evf") or {}
        lines = [
            ("REAR LCD BLANKED (1024 x 682)", f_hd, (238, 244, 252)),
            ("", f_sm, (180, 190, 205)),
            ("Active Display Unit (0xA02810470): 1 = EVF (Eye Sensor Covered)", f_md, (245, 208, 110)),
            ("On a physical Nikon Z8, covering the EVF eye sensor blanks the Rear LCD.", f_sm, (195, 208, 224)),
            (
                f"Live Layer0 Telemetry: route={l0.get('route_name', 'EVF')}, "
                f"fps={round((l0.get('fps_milli', 0) or 0) / 1000.0, 2)} Hz, "
                f"lcd_substituted={l0.get('lcd_substituted', 0)}, evf_substituted={l0.get('evf_substituted', 0)}",
                f_sm,
                (175, 196, 220),
            ),
            (
                f"Shared ISP Ring Pool (0xA1F5F9800..0xA1FEC3800): currently serving 1280x852 EVF "
                f"(evf_seq={rec.get('evf_current_seq')}, lcd_hw_current={rec.get('lcd_hw_current')})",
                f_sm,
                (165, 185, 208),
            ),
            ("", f_sm, (180, 190, 205)),
            ("Uncover the EVF eye sensor and run:  grab-screen --target lcd --mode full", f_md, (130, 210, 255)),
        ]
        y_cur = 180
        for txt, fnt, col in lines:
            if txt:
                draw.text((56, y_cur), txt, fill=col, font=fnt)
            y_cur += 42 if fnt is f_hd else (34 if fnt is f_md else 28)
        lcd_im.save(p_final)
        res["files"]["retained_screen"] = str(p_final)
    else:
        # Retained EVF Layer0 frame without live EVF OSD (only when unrecycled)
        out_name = f"{target}_retained_graded_{osd_w}x{osd_h}.png"
        p_final = out_dir / out_name
        evf_im = Image.fromarray(graded_bg_canvas)
        if target == "evf" and vy0 >= 40:
            draw = ImageDraw.Draw(evf_im)
            f_bar = _load_label_font(18)
            seq_s = vid_meta["seq"] if vid_meta else 0
            draw.text(
                (18, 16),
                f"EVF 1280x960 CANVAS (Retained Layer0 1280x852 seq={seq_s} | Cover eye sensor + --wait-evf for live EVF OSD)",
                fill=(200, 210, 224),
                font=f_bar,
            )
            lut_stem = (
                Path(str(grade_cfg.get("lut_path", "")).replace("\\", "/")).stem
                if grade_cfg.get("lut_active")
                else "Stock"
            )
            draw.text(
                (18, osd_h - 36),
                f"V6.6 Layer0 Graded: LUT={lut_stem} | {grade_cfg.get('hdf_style_name', 'Off')}/L{grade_cfg.get('hdf_level', 0)} | Grain={grade_cfg.get('grain_intensity', 0)}",
                fill=(185, 200, 215),
                font=f_bar,
            )
        evf_im.save(p_final)
        res["files"]["retained_screen"] = str(p_final)

    return res


def make_multiscreen_overview(
    lcd_img_path: Path | None,
    evf_img_path: Path | None,
    toplcd_img_path: Path | None,
    summary_line: str,
    out_path: Path,
) -> str:
    """Render unified Rear LCD + EVF + Top Shoulder LCD dashboard PNG."""
    pad = 16
    hdr = 34
    top_bar = 38
    lcd_w, lcd_h = 640, 426
    evf_w, evf_h = 568, 426
    top_w, top_h = 497, 426

    cw = lcd_w + evf_w + top_w + pad * 4
    ch = top_bar + hdr + lcd_h + pad * 2
    canvas = Image.new("RGB", (cw, ch), (16, 18, 22))
    draw = ImageDraw.Draw(canvas)
    f_title = _load_label_font(16)
    f_sub = _load_label_font(14)

    draw.text((pad, 10), summary_line[:160], fill=(238, 244, 252), font=f_title)

    panels = [
        ("1. Rear LCD (1024x682 Exact Layer0 + OSD)", lcd_img_path, lcd_w, lcd_h),
        ("2. EVF (1280x960 Canvas / 1280x852 Layer0)", evf_img_path, evf_w, evf_h),
        ("3. Top Control Panel (168x144 Official Z8)", toplcd_img_path, top_w, top_h),
    ]
    x = pad
    y_lbl = top_bar
    y_img = top_bar + hdr
    for title, p, pw, ph in panels:
        draw.text((x, y_lbl + 6), title, fill=(210, 222, 236), font=f_sub)
        if p and p.is_file():
            im = Image.open(p).convert("RGB")
            resample = Image.Resampling.NEAREST if "toplcd" in p.name else Image.Resampling.BILINEAR
            im = im.resize((pw, ph), resample=resample)
            canvas.paste(im, (x, y_img))
        else:
            draw.rectangle([x, y_img, x + pw - 1, y_img + ph - 1], fill=(28, 32, 38))
            draw.text((x + 20, y_img + ph // 2), "Not captured", fill=(140, 150, 165), font=f_sub)
        draw.rectangle([x, y_img, x + pw - 1, y_img + ph - 1], outline=(76, 86, 102), width=1)
        x += pw + pad

    canvas.save(out_path)
    return str(out_path)
