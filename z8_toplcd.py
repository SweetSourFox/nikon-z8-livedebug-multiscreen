"""Nikon Z8 Top Control Panel (168x144 White-on-Black Official Layout) live reader & digital twin renderer.

Hardware boundary (verified from Nikon Z8 C3.11 / EX 03.00 & Nikon Z8 Reference Guide):
  The physical Top Control Panel uses a 144x168 Sharp Memory-in-Pixel monochrome panel
  (168 rows x 18 bytes = 3,024 B, nikon-z8-toplcd.h) driven over SPI2 (PA4 SCS, PE8 DISP,
  PD11 START) by the external EX 03.00 STM32 Cortex-M sub-MCU, physically mounted rotated
  90 deg in 168x144 landscape orientation with white-on-black polarity. Its 1-bit pixel
  framebuffer lives inside STM32 internal SRAM, outside EXPEED 7's DRAM address space.

  This module reads the live shooting & status parameters via 100% read-only standard PTP
  Data-In queries (0x1004/0x1005/0x1015) and FXP2 DRAM mirrors, and renders an authentic
  168x144 white-on-black digital twin matching the official Nikon Z8 Reference Guide
  Control Panel format (the_control_panel_10.html / camera_displays_376.html).
"""
from __future__ import annotations

import struct
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont

# Verified DRAM anchors (read-only via FXP2)
ADDR_CONT_MODE = 0xA03D7C7A4      # DS 0x2126: 0=S, 1=CL, 2=CH, 3=C30, 4=C120, 5=C60, 6=C15
ADDR_PTP_SHUTTER_1 = 0xA047DD48C  # u32 {den, num}
ADDR_PTP_SHUTTER_2 = 0xA047DD494  # u32 {den, num}
ADDR_PTP_EXPTIME = 0xA047DD498    # u32 0.1ms
ADDR_OSD_QUEUE = 0xA02E741F0      # 3 entries x 0x40; front bank has (u64_0 & 0xFFFFFFFF) == 3
ADDR_OSD_ACTIVE_W = 0xA02E7BC14   # 1024 (LCD) or 1280 (EVF)
ADDR_OSD_ACTIVE_H = 0xA02E7BC18   # 682 (LCD) or 960 (EVF)


def _norm_dram_addr(addr: int) -> int:
    if 0xE00000000 <= addr < 0xE40000000:
        addr -= 0x400000000
    return addr if 0xA00000000 <= addr < 0xA40000000 else 0


def _detect_live_usb_pd_from_osd(rm: Any) -> bool | None:
    """Detect Nikon Z8 USB Power Delivery (2-prong plug icon) via 1-chunk read-only OSD Alpha probe."""
    try:
        osd_w = rm.u32(ADDR_OSD_ACTIVE_W)
        osd_h = rm.u32(ADDR_OSD_ACTIVE_H)
        if (osd_w, osd_h) not in ((1024, 682), (1280, 960)):
            return None
        alpha_addr = 0
        for bank in range(3):
            u0, u1 = struct.unpack("<QQ", rm.read(ADDR_OSD_QUEUE + bank * 0x40, 16))
            if (u0 & 0xFFFFFFFF) == 3:
                desc = _norm_dram_addr(u1)
                if desc:
                    alpha_addr = _norm_dram_addr(rm.u64(desc + 0x20))
                break
        if not alpha_addr:
            return None
        if osd_w == 1024:
            # Rear LCD (1024x682): battery x=920..977, gap x=978..982, 2-prong plug x=983..1001 @ y=580
            row = rm.read(alpha_addr + 580 * 1024 + 930, 80)
            batt_max = max(row[5:45])
            gap_min = min(row[49:52])
            plug_max = max(row[53:72])
        else:
            # EVF (1280x960): battery x=1138..1197, gap x=1198..1200, 2-prong plug x=1201..1214 @ y=932
            row = rm.read(alpha_addr + 932 * 1280 + 1140, 85)
            batt_max = max(row[5:55])
            gap_min = min(row[58:61])
            plug_max = max(row[61:76])
        if batt_max >= 200 and gap_min < 64:
            return bool(plug_max >= 200)
    except Exception:
        return None
    return None

CONT_MODE_NAMES = {0: "S", 1: "CL", 2: "CH", 3: "C30", 4: "C120", 5: "C60", 6: "C15"}
SHOOTING_BANK_NAMES = {1: "A", 2: "B", 3: "C", 4: "D"}
EXP_PROG_NAMES = {
    0x0001: "M",
    0x0002: "P",
    0x0003: "A",
    0x0004: "S",
    0x8010: "AUTO",
}
WB_NAMES = {
    0x0002: "AUTO",
    0x0004: "DAY",
    0x0005: "FLASH",
    0x0006: "TUNG",
    0x0007: "FLUO",
    0x8010: "CLDY",
    0x8011: "SHDE",
    0x8012: "K",
    0x8013: "PRE",
    0x8016: "AUTO0",
    0x8017: "AUTO2",
    0x8018: "NAT",
}
FOCUS_MODE_NAMES = {
    0x0001: "MF",
    0x8010: "AF-S",
    0x8011: "AF-C",
    0x8012: "AF-F",
}
METERING_NAMES = {
    0x0002: "CW",
    0x0003: "MTRX",
    0x0004: "SPOT",
    0x8010: "HL-W",
}
COMPRESSION_NAMES = {
    0x00: "BASIC",
    0x01: "BASIC*",
    0x02: "NORM",
    0x03: "NORM*",
    0x04: "FINE",
    0x05: "FINE*",
    0x06: "TIFF",
    0x07: "RAW",
    0x08: "RAW+B",
    0x09: "RAW+B*",
    0x0A: "RAW+N",
    0x0B: "RAW+N*",
    0x0C: "RAW+F",
    0x0D: "RAW+F*",
}
CAPTURE_MODE_NAMES = {
    0x0001: "S",
    0x0002: "C",
    0x8010: "CL",
    0x8011: "CH",
    0x8012: "Q",
    0x8013: "TIMER",
    0x8016: "QC",
}

TOPLCD_HARDWARE_BOUNDARY = (
    "Physical Z8 Top Control Panel uses a 144x168 Sharp Memory-in-Pixel monochrome LCD "
    "mounted rotated 90 deg in 168x144 white-on-black landscape orientation, wired to "
    "EX 03.00 STM32 SPI2 (PA4 SCS, PE8 DISP, PD11 START). Raw 1-bit pixels live in "
    "STM32 internal SRAM outside EXPEED 7 DRAM (0xA00000000..0xA40000000); this image "
    "is an official-layout 168x144 live-state digital twin reconstructed from read-only "
    "PTP/DRAM telemetry per the Nikon Z8 Reference Guide."
)


def _decode_ptp_string(raw: bytes) -> str:
    if not raw:
        return ""
    n = raw[0]
    if n == 0 or len(raw) < 1 + n * 2:
        return ""
    body = raw[1 : 1 + n * 2]
    if body.endswith(b"\x00\x00"):
        body = body[:-2]
    return body.decode("utf-16-le", errors="replace").strip()


def _format_shutter(num: int | None, den: int | None, exp_01ms: int | None) -> str:
    """Human-readable shutter speed for telemetry logs (e.g. '1/4', '1/125', '2.0\"')."""
    if num and den:
        if num == 0xFFFF and den == 0xFFFF:
            return "BULB"
        if num == 0xFFFF and den == 0xFFFE:
            return "TIME"
        if num == 1 and den > 1:
            return f"1/{den}"
        if den == 1:
            return f'{num}"'
        val = num / den
        if val >= 0.4:
            return f'{val:.1f}"'
        return f"1/{max(1, round(den / num))}"
    if exp_01ms is not None and exp_01ms > 0:
        if exp_01ms == 0xFFFFFFFF:
            return "BULB"
        sec = exp_01ms / 10000.0
        if sec >= 0.4:
            return f'{sec:.1f}"'
        return f"1/{max(1, round(10000.0 / exp_01ms))}"
    return "--"


def _format_cp_shutter(num: int | None, den: int | None, exp_01ms: int | None) -> str:
    """Official Nikon Z8 Top Control Panel shutter string (denominator-only '125'/'4' for 1/N)."""
    if num and den:
        if num == 0xFFFF and den == 0xFFFF:
            return "Bulb"
        if num == 0xFFFF and den == 0xFFFE:
            return "Time"
        if num == 1 and den > 1:
            return str(den)
        if den == 1:
            return f'{num}"'
        val = num / den
        if val >= 0.3:
            tenths = int(round(val * 10))
            whole, frac = divmod(tenths, 10)
            return f'{whole}"' if frac == 0 else f'{whole}"{frac}'
        return str(max(1, round(den / num)))
    if exp_01ms is not None and exp_01ms > 0:
        if exp_01ms == 0xFFFFFFFF:
            return "Bulb"
        sec = exp_01ms / 10000.0
        if sec >= 0.3:
            tenths = int(round(sec * 10))
            whole, frac = divmod(tenths, 10)
            return f'{whole}"' if frac == 0 else f'{whole}"{frac}'
        return str(max(1, round(10000.0 / exp_01ms)))
    return "--"


def _format_cp_aperture(fnum: int | None) -> tuple[str, str]:
    """Official Nikon Z8 Control Panel aperture ('F', '4') for integer f-stops, ('F', '5.6') otherwise."""
    if not fnum or fnum >= 0xFFFF:
        return ("F", "--")
    if fnum % 100 == 0:
        return ("F", str(fnum // 100))
    return ("F", f"{fnum / 100.0:.1f}")


def _format_remaining(n: int | None) -> str:
    """Nikon conservative 0.1k floor format (12888 -> '[12.8k]')."""
    if n is None:
        return "[---]"
    if n >= 1000:
        return f"[{(n // 100) / 10.0:.1f}k]"
    return f"[{n}]"


def _read_ptp_prop(transport: Any, code: int) -> bytes | None:
    try:
        return transport.read(0x1015, (code,), 256)
    except Exception:
        return None


def read_toplcd_state(transport: Any, rm: Any = None, snap: dict[str, Any] | None = None) -> dict[str, Any]:
    """Read live Top Control Panel shooting & status parameters (100% read-only)."""
    state: dict[str, Any] = {
        "reconstruction_kind": "live_state_digital_twin_168x144_ex0300_exact",
        "driver_panel_type": "Sharp Memory-in-Pixel 1-bit Transflective/Backlit Monochrome LCD (LS013B7DH05 class)",
        "driver_native_resolution": [144, 168],
        "driver_framebuffer_bytes": 3024,
        "driver_dot_pitch_mm": [0.15, 0.15],
        "driver_active_area_mm": [20.88, 24.36],
        "physical_mount_rotation_cw_deg": 90,
        "viewer_native_resolution": [168, 144],
        "total_dots": 24192,
        "panel_width": 168,
        "panel_height": 144,
        "hardware_boundary": TOPLCD_HARDWARE_BOUNDARY,
        "ptp_available": False,
        "exposure_mode": "?",
        "flexible_program": False,
        "shooting_bank": "A",
        "bracketing_on": False,
        "shutter": "--",
        "cp_shutter": "--",
        "aperture": "F--",
        "cp_aperture": "F--",
        "cp_aperture_num": "--",
        "iso_base": None,
        "iso_live": None,
        "iso_auto": False,
        "ev_comp": "0.0",
        "ev_comp_mev": 0,
        "meter_indicate_mev": 0,
        "battery_pct": None,
        "usb_power_delivery": False,
        "drive_mode": "?",
        "focus_mode": "?",
        "af_area_code": None,
        "af_area_kind": "single",
        "metering": "?",
        "white_balance": "?",
        "image_size": "",
        "image_area": "FX",
        "compression": "?",
        "focal_length_mm": None,
        "storages": [],
        "remaining_shots": None,
        "primary_slot": "CFx",
        "primary_slot_idx": 0,
        "raw_props": {},
    }

    got_any = False

    def u8(code: int) -> int | None:
        nonlocal got_any
        b = _read_ptp_prop(transport, code)
        if b and len(b) >= 1:
            got_any = True
            state["raw_props"][hex(code)] = b.hex()
            return b[0]
        return None

    def i8(code: int) -> int | None:
        nonlocal got_any
        b = _read_ptp_prop(transport, code)
        if b and len(b) >= 1:
            got_any = True
            state["raw_props"][hex(code)] = b.hex()
            return struct.unpack_from("<b", b, 0)[0]
        return None

    def u16(code: int) -> int | None:
        nonlocal got_any
        b = _read_ptp_prop(transport, code)
        if b and len(b) >= 2:
            got_any = True
            state["raw_props"][hex(code)] = b.hex()
            return struct.unpack_from("<H", b, 0)[0]
        return None

    def i16(code: int) -> int | None:
        nonlocal got_any
        b = _read_ptp_prop(transport, code)
        if b and len(b) >= 2:
            got_any = True
            state["raw_props"][hex(code)] = b.hex()
            return struct.unpack_from("<h", b, 0)[0]
        return None

    def u32(code: int) -> int | None:
        nonlocal got_any
        b = _read_ptp_prop(transport, code)
        if b and len(b) >= 4:
            got_any = True
            state["raw_props"][hex(code)] = b.hex()
            return struct.unpack_from("<I", b, 0)[0]
        return None

    batt = u8(0x5001)
    if batt is not None:
        state["battery_pct"] = int(batt)

    img_sz_raw = _read_ptp_prop(transport, 0x5003)
    if img_sz_raw:
        got_any = True
        state["raw_props"]["0x5003"] = img_sz_raw.hex()
        img_sz = _decode_ptp_string(img_sz_raw)
        state["image_size"] = img_sz
        if img_sz.startswith("5392") or img_sz.startswith("4032") or img_sz.startswith("2688"):
            state["image_area"] = "DX"
        elif img_sz.startswith("5504x5504"):
            state["image_area"] = "1:1"
        else:
            state["image_area"] = "FX"

    comp = u8(0x5004)
    if comp is not None:
        state["compression"] = COMPRESSION_NAMES.get(comp, f"Q{comp}")

    wb = u16(0x5005)
    if wb is not None:
        state["white_balance"] = WB_NAMES.get(wb, f"WB{wb:#x}")

    fnum = u16(0x5007)
    if fnum is not None:
        state["aperture"] = f"F{fnum / 100.0:.1f}" if 0 < fnum < 0xFFFF else "F--"
        ap_p, ap_v = _format_cp_aperture(fnum)
        state["cp_aperture"] = f"{ap_p}{ap_v}"
        state["cp_aperture_num"] = ap_v

    focal = u32(0x5008)
    if focal is not None and focal > 0:
        state["focal_length_mm"] = round(focal / 100.0, 1)

    afm = u16(0x500A)
    if afm is not None:
        state["focus_mode"] = FOCUS_MODE_NAMES.get(afm, f"AF{afm:#x}")

    mtr = u16(0x500B)
    if mtr is not None:
        state["metering"] = METERING_NAMES.get(mtr, f"M{mtr:#x}")

    exp_01ms = u32(0x500D)
    shutter_raw = _read_ptp_prop(transport, 0xD100)
    sh_num: int | None = None
    sh_den: int | None = None
    if shutter_raw and len(shutter_raw) >= 4:
        got_any = True
        state["raw_props"]["0xd100"] = shutter_raw.hex()
        sh_den, sh_num = struct.unpack_from("<HH", shutter_raw, 0)
    state["shutter"] = _format_shutter(sh_num, sh_den, exp_01ms)
    state["cp_shutter"] = _format_cp_shutter(sh_num, sh_den, exp_01ms)

    prog = u16(0x500E)
    if prog is not None:
        state["exposure_mode"] = EXP_PROG_NAMES.get(prog, f"M{prog}")

    # Official Nikon Z8 Control Panel specific props (all read-only 0x1015)
    bank_id = u8(0xD010)
    if bank_id is not None:
        state["shooting_bank"] = SHOOTING_BANK_NAMES.get(bank_id, "A")

    flex_prog = i8(0xD109)
    if flex_prog is not None:
        state["flexible_program"] = bool(flex_prog)

    bkt_on = u8(0xD0C0)
    if bkt_on is not None:
        state["bracketing_on"] = bool(bkt_on)

    af_area = u16(0xD05D)
    if af_area is not None:
        state["af_area_code"] = hex(af_area)
        if af_area == 0x8010:
            state["af_area_kind"] = "single"
        elif af_area == 0x8017:
            state["af_area_kind"] = "auto"
        elif af_area == 0x8019:
            state["af_area_kind"] = "pinpoint"
        else:
            state["af_area_kind"] = "wide"

    rec_media = u8(0xD10B)
    if rec_media is not None:
        state["primary_slot_idx"] = int(rec_media)
        state["primary_slot"] = "SD" if rec_media == 1 else "CFx"

    meter_mev = i16(0xD1AB)
    if meter_mev is not None:
        state["meter_indicate_mev"] = int(meter_mev)

    auto_iso_on = u8(0xD054)
    state["iso_auto"] = bool(auto_iso_on) if auto_iso_on is not None else False
    iso_base = u16(0x500F)
    iso_auto_val = u32(0xD1AA)
    if iso_base is not None:
        state["iso_base"] = int(iso_base)
    if iso_auto_val is not None and iso_auto_val > 0:
        state["iso_auto_candidate"] = int(iso_auto_val)
    if state["iso_auto"] and iso_auto_val is not None and iso_auto_val > 0:
        state["iso_live"] = int(iso_auto_val)
    elif iso_base is not None:
        state["iso_live"] = int(iso_base)

    ev_mev = i16(0x5010)
    if ev_mev is not None:
        state["ev_comp_mev"] = int(ev_mev)
        ev_val = ev_mev / 1000.0
        state["ev_comp"] = f"{ev_val:+.1f}" if ev_mev != 0 else "0.0"

    cap_mode = u16(0x5013)
    if cap_mode is not None:
        state["drive_mode"] = CAPTURE_MODE_NAMES.get(cap_mode, f"D{cap_mode:#x}")

    # StorageInfo (0x1004 / 0x1005) -> exact remaining shots & dual card slots (C/X & SD)
    try:
        sraw = transport.read(0x1004, (), 256)
        if len(sraw) >= 4:
            got_any = True
            cnt = struct.unpack_from("<I", sraw, 0)[0]
            sids = struct.unpack_from(f"<{min(cnt, 8)}I", sraw, 4)
            for idx, sid in enumerate(sids):
                slot_label = "CFx" if (sid >> 16) == 1 else ("SD" if (sid >> 16) == 2 else f"S{idx + 1}")
                try:
                    info = transport.read(0x1005, (sid,), 512)
                    if len(info) >= 26:
                        stype, fstype, acc, maxcap, freeb, freeimg = struct.unpack_from("<HHHQQI", info, 0)
                        entry = {
                            "storage_id": hex(sid),
                            "slot": slot_label,
                            "present": True,
                            "max_gb": round(maxcap / 1e9, 1),
                            "free_gb": round(freeb / 1e9, 1),
                            "free_images": int(freeimg),
                        }
                        state["storages"].append(entry)
                        if state["remaining_shots"] is None or slot_label == state["primary_slot"]:
                            state["remaining_shots"] = int(freeimg)
                except Exception:
                    state["storages"].append({"storage_id": hex(sid), "slot": slot_label, "present": False})
    except Exception:
        pass

    state["ptp_available"] = bool(got_any)

    # Cross-read FXP2 DRAM DataStore mirrors (always read-only)
    if rm is not None:
        try:
            cm = rm.u32(ADDR_CONT_MODE)
            if cm in CONT_MODE_NAMES:
                state["dram_cont_mode"] = CONT_MODE_NAMES[cm]
                if state["drive_mode"] in ("?", "C"):
                    state["drive_mode"] = CONT_MODE_NAMES[cm]
        except Exception:
            pass
        if state["shutter"] == "--":
            try:
                raw_sh = rm.u32(ADDR_PTP_SHUTTER_2)
                raw_ex = rm.u32(ADDR_PTP_EXPTIME)
                den = raw_sh & 0xFFFF
                num = (raw_sh >> 16) & 0xFFFF
                state["shutter"] = _format_shutter(num or None, den or None, raw_ex or None)
                state["cp_shutter"] = _format_cp_shutter(num or None, den or None, raw_ex or None)
            except Exception:
                pass
        pd = _detect_live_usb_pd_from_osd(rm)
        if pd is not None:
            state["usb_power_delivery"] = bool(pd)
            state["usb_power_delivery_source"] = "live_osd_alpha"

    # Attach active V6.6 custom firmware badge summary if telemetry snapshot provided
    if snap:
        fs = (snap.get("filmsim") or {}).get("cfg") or {}
        lc = snap.get("lut_core") or {}
        lut_raw = str(lc.get("active_path") or "").replace("\\", "/")
        state["custom_v66"] = {
            "lut_active": bool(lc.get("active")),
            "lut_name": Path(lut_raw).stem if lc.get("active") and lut_raw else "",
            "hdf": f"{fs.get('hdf_style_name', 'Off')}/L{fs.get('hdf_level', 0)}" if fs.get("hdf_level") else "Off",
            "grain": int(fs.get("zf_intensity", 0)),
        }

    return state


def _load_display_font(size: int, *, condensed_tall: bool = False) -> ImageFont.ImageFont:
    if condensed_tall:
        candidates = [
            "/usr/share/fonts/truetype/ubuntu/Ubuntu-C.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "C:/Windows/Fonts/arialnb.ttf",
            "C:/Windows/Fonts/arialbd.ttf",
        ]
    else:
        candidates = [
            "/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf",
            "C:/Windows/Fonts/arialbd.ttf",
        ]
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size)
            except Exception:
                pass
    return ImageFont.load_default()


def _draw_1bit_text(
    img1: Image.Image,
    xy: tuple[float, float],
    text: str,
    font: ImageFont.ImageFont,
    *,
    fill: int = 1,
    anchor: str = "lt",
    threshold: int = 112,
    stroke_width: int = 0,
) -> tuple[int, int, int, int]:
    """Render crisp thresholded 1-bit text onto img1 (avoids Pillow 1-bit raster dropouts)."""
    w, h = img1.size
    scratch = Image.new("L", (w, h), 0)
    sd = ImageDraw.Draw(scratch)
    sd.text(xy, text, fill=255, font=font, anchor=anchor, stroke_width=stroke_width, stroke_fill=255)
    bbox = sd.textbbox(xy, text, font=font, anchor=anchor, stroke_width=stroke_width)
    x0 = max(0, int(bbox[0]) - 1)
    y0 = max(0, int(bbox[1]) - 1)
    x1 = min(w, int(bbox[2]) + 2)
    y1 = min(h, int(bbox[3]) + 2)
    src = scratch.load()
    dst = img1.load()
    for y in range(y0, y1):
        for x in range(x0, x1):
            if src[x, y] >= threshold:
                dst[x, y] = fill
    return (x0, y0, x1, y1)


def render_toplcd_images(state: dict[str, Any], out_dir: Path) -> dict[str, str]:
    """Render EX 03.00 pixel-grid aligned Nikon Z8 168x144 Control Panel + raw 144x168 (3,024 B) SPI2 bitplane."""
    W, H = 168, 144
    # 1-bit white-on-black viewer canvas (rotated +90 deg CW from raw 144x168 EX 03.00 SPI2 panel)
    img1 = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img1)

    # Fonts tuned to the exact 2x-recovered Nikon Z8 EX 03.00 168x144 dot matrix
    f_mode = _load_display_font(33, condensed_tall=True)
    f_top = _load_display_font(33, condensed_tall=True)
    f_top_sm = _load_display_font(27, condensed_tall=True)
    f_ap_f = _load_display_font(23, condensed_tall=True)
    f_bank = _load_display_font(15, condensed_tall=False)
    f_focus = _load_display_font(12, condensed_tall=False)
    f_iso_lbl = _load_display_font(13, condensed_tall=False)
    f_iso_val = _load_display_font(21, condensed_tall=False)
    f_iso_val_sm = _load_display_font(17, condensed_tall=False)
    f_slot = _load_display_font(10, condensed_tall=False)
    f_drv = _load_display_font(13, condensed_tall=False)
    f_drv_sm = _load_display_font(8, condensed_tall=False)
    f_rem = _load_display_font(18, condensed_tall=False)
    f_rem_sm = _load_display_font(15, condensed_tall=False)
    f_tiny = _load_display_font(9, condensed_tall=False)

    # =========================================================================
    # Row 1 (y=2..34): (1) Mode, (2) Flex *, (4) Shutter, (8) Aperture & Exact Split Underlines
    # =========================================================================
    mode_txt = str(state.get("exposure_mode", "P"))[:4]
    if len(mode_txt) == 1:
        mx = 4 if mode_txt == "M" else 6
        _draw_1bit_text(img1, (mx, 2), mode_txt, f_mode, fill=1, anchor="lt", threshold=95, stroke_width=1)
        if state.get("flexible_program") and mode_txt == "P":
            _draw_1bit_text(img1, (23, 3), "*", f_iso_val, fill=1, anchor="lt", threshold=105)
    else:
        _draw_1bit_text(img1, (5, 10), mode_txt, f_focus, fill=1, anchor="lt", threshold=105)

    # (4) Shutter speed (denominator-only '125'/'4' for 1/N, centered above left underline x=29..99)
    cp_sh = str(state.get("cp_shutter") or "--")
    sh_font = f_top if len(cp_sh) <= 3 else f_top_sm
    sh_y = 2 if len(cp_sh) <= 3 else 5
    sh_cx = 64 if len(cp_sh) <= 3 else 66
    _draw_1bit_text(img1, (sh_cx, sh_y), cp_sh, sh_font, fill=1, anchor="mt", threshold=95, stroke_width=1)

    # (8) Aperture ('F' smaller & baseline-aligned + tall value, centered above right underline x=103..165)
    ap_val = str(state.get("cp_aperture_num") or "--")
    if ap_val == "--" and str(state.get("aperture", "")).startswith("F"):
        ap_val = str(state["aperture"])[1:]
    ap_font = f_top if len(ap_val) <= 3 else f_top_sm
    ap_y = 2 if len(ap_val) <= 3 else 5
    tmp_d = ImageDraw.Draw(Image.new("L", (1, 1), 0))
    fb = tmp_d.textbbox((0, 0), "F", font=f_ap_f, stroke_width=1)
    vb = tmp_d.textbbox((0, 0), ap_val, font=ap_font, stroke_width=1)
    wf = fb[2] - fb[0]
    wv = vb[2] - vb[0]
    gap_f = 2
    total_ap_w = wf + gap_f + wv
    ap_x0 = max(103, 134 - total_ap_w // 2)
    _draw_1bit_text(img1, (ap_x0, 11), "F", f_ap_f, fill=1, anchor="lt", threshold=95, stroke_width=1)
    _draw_1bit_text(img1, (ap_x0 + wf + gap_f, ap_y), ap_val, ap_font, fill=1, anchor="lt", threshold=95, stroke_width=1)

    # Exact EX 03.00 2-px split underlines at y=33..34 (x=29..99 & x=103..165, 3-px gap at 100..102)
    d.rectangle([29, 33, 99, 34], fill=1)
    d.rectangle([103, 33, 165, 34], fill=1)

    # =========================================================================
    # Row 2 (y=39..57): (14) Shooting Menu Bank [A], Optional [+/-]/[BKT], (4) EX 03.00 Battery
    # =========================================================================
    bank = str(state.get("shooting_bank") or "A")[:1]
    d.rectangle([4, 39, 21, 57], fill=1)
    _draw_1bit_text(img1, (13, 48), bank, f_bank, fill=0, anchor="mm", threshold=105)

    ev_mev = int(state.get("ev_comp_mev", 0) or 0)
    if ev_mev != 0:
        # Nikon [+/-] diagonal split icon at x=58..71, y=42..55
        d.rectangle([58, 42, 71, 55], fill=1)
        d.polygon([(71, 42), (71, 55), (58, 55)], fill=0)
        d.rectangle([58, 42, 71, 55], outline=1, width=1)
        d.line([60, 45, 64, 45], fill=0, width=1)
        d.line([62, 43, 62, 47], fill=0, width=1)
        d.line([65, 52, 69, 52], fill=1, width=1)

    if state.get("bracketing_on"):
        d.rectangle([75, 42, 106, 55], fill=1)
        _draw_1bit_text(img1, (91, 48), "BKT", f_tiny, fill=0, anchor="mm", threshold=105)

    # (4) Exact EX 03.00 5-bar discrete slanted battery (x=123..155, y=40..56):
    # Matches Nikon official z19jaicn4.ttf levels L(5), K(4), J(3), I(2), H(1) & tn_cp_exact_1:
    # Hollow 2-px-walled left terminal loop + 2-px outer body + 5 standalone white bars (NO vertical cut!)
    d.rectangle([123, 44, 126, 52], fill=1)
    d.rectangle([125, 46, 125, 50], fill=0)
    d.rectangle([126, 40, 155, 56], fill=1)
    d.rectangle([128, 42, 153, 54], fill=0)
    batt = state.get("battery_pct")
    if batt is None:
        n_bars = 5
    else:
        bp = int(batt)
        n_bars = 5 if bp >= 80 else (4 if bp >= 60 else (3 if bp >= 40 else (2 if bp >= 20 else (1 if bp > 0 else 0))))
    # 5 discrete bars (k=0 leftmost .. k=4 rightmost), draining left-to-right one whole slanted bar at a time
    bar_slant = (0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3)  # exact 3-px leftward slant across y=43..53 (11 rows)
    for k in range(5 - n_bars, 5):
        for dy, s in enumerate(bar_slant):
            y = 43 + dy
            if k == 0:
                bx0, bx1 = 129, 133 - s          # left-trapezoid end-cap (only lit at 5/5)
            elif k == 1:
                bx0, bx1 = 135 - s, 138 - s      # 4-px slanted parallelogram
            elif k == 2:
                bx0, bx1 = 140 - s, 143 - s      # 4-px slanted parallelogram
            elif k == 3:
                bx0, bx1 = 145 - s, 148 - s      # 4-px slanted parallelogram
            else:
                bx0, bx1 = 150 - s, 152          # right-trapezoid end-cap (lit at >= 1/5)
            d.rectangle([bx0, y, bx1, y], fill=1)

    # (10) Exact EX 03.00 2-prong USB Power Delivery plug icon immediately right of battery (x=158..163, y=41..56)
    if state.get("usb_power_delivery"):
        d.rectangle([159, 41, 159, 43], fill=1)  # left prong (1x3)
        d.rectangle([162, 41, 162, 43], fill=1)  # right prong (1x3, 2-px gap)
        d.rectangle([158, 44, 163, 48], fill=1)  # solid plug head (6x5)
        d.rectangle([159, 49, 162, 49], fill=1)  # tapered neck (4x1)
        d.rectangle([160, 50, 161, 56], fill=1)  # power cord stem (2x7, flush at y=56)

    # =========================================================================
    # Row 3 (y=62..85): (13) Focus Mode (AF-S) & (5) 18-Tick Gap-at-Zero Exposure Bar
    # =========================================================================
    af_txt = str(state.get("focus_mode") or "AF-S")[:5]
    _draw_1bit_text(img1, (5, 65), af_txt, f_focus, fill=1, anchor="lt", threshold=105)

    # Thick 9x3 minus '-', 6x8 (2-px stroke) hollow '0', 9x9 (3-px stroke) plus '+'
    d.rectangle([51, 65, 59, 67], fill=1)
    d.rectangle([100, 62, 105, 69], fill=1)
    d.rectangle([102, 64, 103, 67], fill=0)
    d.rectangle([145, 65, 153, 67], fill=1)
    d.rectangle([148, 62, 150, 70], fill=1)

    # Exact EX 03.00 18 ticks (9 left -3..-1/3, 9 right +1/3..+3; clean gap at 0 EV x=101..104!)
    ev_tick_x = {
        -9: 45, -8: 51, -7: 58, -6: 64, -5: 70, -4: 76, -3: 82, -2: 88, -1: 95,
         1: 107, 2: 113, 3: 119, 4: 125, 5: 132, 6: 138, 7: 144, 8: 150, 9: 156,
    }
    for i, tx in ev_tick_x.items():
        if i % 3 == 0:
            d.rectangle([tx, 72, tx + 3, 74], fill=1)  # 4x3 major tick
        else:
            d.rectangle([tx, 73, tx + 3, 74], fill=1)  # 4x2 minor tick

    # Center 0 vertical reference bar (4x10 px) cleanly below the gap at y=76..85
    d.rectangle([101, 76, 104, 85], fill=1)
    meter_mev = int(state.get("meter_indicate_mev", 0) or 0)
    offset_mev = ev_mev if ev_mev != 0 else (meter_mev if mode_txt == "M" else 0)
    if offset_mev != 0:
        steps = max(-9, min(9, int(round(offset_mev / 333.33))))
        rng = range(1, steps + 1) if steps > 0 else range(steps, 0)
        for s_i in rng:
            sx = ev_tick_x[s_i]
            d.rectangle([sx, 77, sx + 2, 83], fill=1)
        if offset_mev < -3000:
            d.polygon([(40, 80), (43, 77), (43, 83)], fill=1)
        elif offset_mev > 3000:
            d.polygon([(164, 80), (161, 77), (161, 83)], fill=1)

    # =========================================================================
    # Row 4 (y=88..112): (12) Chamfered AF-Area Brackets + (8) ISO/ISO-A + (6) ISO Value
    # =========================================================================
    if af_txt != "MF":
        # Chamfered outer brackets [   ] matching manual_true_168x144_3x.png (x=8..35, y=88..110)
        d.rectangle([8, 90, 10, 108], fill=1)
        d.rectangle([9, 89, 11, 89], fill=1)
        d.rectangle([9, 109, 11, 109], fill=1)
        d.rectangle([10, 88, 14, 89], fill=1)
        d.rectangle([10, 109, 14, 110], fill=1)

        d.rectangle([33, 90, 35, 108], fill=1)
        d.rectangle([32, 89, 34, 89], fill=1)
        d.rectangle([32, 109, 34, 109], fill=1)
        d.rectangle([29, 88, 33, 89], fill=1)
        d.rectangle([29, 109, 33, 110], fill=1)

        af_kind = str(state.get("af_area_kind") or "single")
        if af_kind == "single":
            d.rectangle([16, 95, 27, 103], fill=1)
            d.rectangle([18, 97, 25, 101], fill=0)
            d.rectangle([20, 95, 23, 96], fill=0)
            d.rectangle([20, 102, 23, 103], fill=0)
        elif af_kind == "auto":
            d.rectangle([13, 93, 30, 106], fill=1)
        elif af_kind == "pinpoint":
            d.rectangle([20, 98, 23, 101], fill=1)
        else:
            d.rectangle([15, 95, 28, 104], fill=1)

    iso_auto = bool(state.get("iso_auto"))
    iso_lbl = "ISO-A" if iso_auto else "ISO"
    _draw_1bit_text(img1, (96, 95), iso_lbl, f_iso_lbl, fill=1, anchor="rt", threshold=105)

    iso_live = state.get("iso_live")
    iso_str = str(iso_live) if iso_live is not None else "---"
    iso_font = f_iso_val if len(iso_str) <= 4 else f_iso_val_sm
    iso_y = 89 if len(iso_str) <= 4 else 92
    _draw_1bit_text(img1, (101, iso_y), iso_str, iso_font, fill=1, anchor="lt", threshold=105)

    # =========================================================================
    # Exact EX 03.00 1-px Horizontal Bottom Divider (y=116, x=2..165)
    # =========================================================================
    d.line([2, 116, 165, 116], fill=1, width=1)

    # =========================================================================
    # Row 5 (y=119..141): (11/10) ►C/X & SD Slots, (9) 2-px [S] Box, (7) Chamfered [ 12.8k]
    # =========================================================================
    storages = state.get("storages") or []
    cfx_present = any(s.get("slot") == "CFx" and s.get("present") for s in storages)
    sd_present = any(s.get("slot") == "SD" and s.get("present") for s in storages)
    if not storages:
        cfx_present = (state.get("primary_slot", "CFx") == "CFx")
        sd_present = (state.get("primary_slot") == "SD")
    prim_idx = int(state.get("primary_slot_idx", 0) or 0)
    primary_is_cfx = (prim_idx == 0 and cfx_present) or (cfx_present and not sd_present)

    if cfx_present:
        _draw_1bit_text(img1, (9, 119), "C/X", f_slot, fill=1, anchor="lt", threshold=105)
        if primary_is_cfx:
            d.polygon([(2, 121), (2, 127), (6, 124)], fill=1)
    if sd_present:
        _draw_1bit_text(img1, (9, 131), "SD", f_slot, fill=1, anchor="lt", threshold=105)
        if not primary_is_cfx:
            d.polygon([(2, 133), (2, 139), (6, 136)], fill=1)

    # (9) 2-px thick outlined Release Mode box [ S ] (24x19 px at x=39..62, y=121..139)
    drv = str(state.get("drive_mode") or "S")[:4]
    d.rectangle([39, 121, 62, 139], fill=1)
    d.rectangle([41, 123, 60, 137], fill=0)
    drv_font = f_drv if len(drv) <= 2 else f_drv_sm
    _draw_1bit_text(img1, (51, 130), drv, drv_font, fill=1, anchor="mm", threshold=105)

    # (7) Chamfered Remaining Exposures brackets [ 12.8k] (x=98..165, y=120..140)
    rem_inner = _format_remaining(state.get("remaining_shots")).strip("[]")
    # Left chamfered '['
    d.rectangle([98, 121, 99, 139], fill=1)
    d.rectangle([99, 120, 102, 121], fill=1)
    d.rectangle([99, 139, 102, 140], fill=1)
    # Right chamfered ']'
    d.rectangle([164, 121, 165, 139], fill=1)
    d.rectangle([161, 120, 164, 121], fill=1)
    d.rectangle([161, 139, 164, 140], fill=1)

    rem_font = f_rem if len(rem_inner) <= 5 else f_rem_sm
    _draw_1bit_text(img1, (158, 130), rem_inner, rem_font, fill=1, anchor="rm", threshold=105)

    out_dir.mkdir(parents=True, exist_ok=True)
    p_1bit = out_dir / "toplcd_168x144_1bit.png"
    img1.save(p_1bit)

    # Export exact unrotated EX 03.00 SPI2 144x168 bitplane (3,024 B = 168 gate rows x 18 bytes)
    # Physical panel is rotated +90 deg CW on the Z8 body -> inverse is 90 deg CCW (ROTATE_90)
    raw_144x168 = img1.transpose(Image.Transpose.ROTATE_90)
    p_ex_png = out_dir / "toplcd_ex0300_144x168_1bit.png"
    raw_144x168.save(p_ex_png)
    # Pack 168 rows x 18 bytes (MSB = leftmost pixel x%8==0; matching nikon-z8-toplcd.h mem[168][18])
    raw_px = raw_144x168.load()
    spi_buf = bytearray(168 * 18)
    for yp in range(168):
        for bx in range(18):
            byte_val = 0
            for bit in range(8):
                if raw_px[bx * 8 + bit, yp]:
                    byte_val |= 0x80 >> bit
            spi_buf[yp * 18 + bx] = byte_val
    p_ex_bin = out_dir / "toplcd_ex0300_3024B.bin"
    p_ex_bin.write_bytes(bytes(spi_buf))

    # Render realistic 3x crisp white-on-black Z8 Top Control Panel preview (504x432 RGB)
    rgb = Image.new("RGB", (W, H), (10, 12, 14))
    src_px = img1.load()
    dst_px = rgb.load()
    for y in range(H):
        for x in range(W):
            if src_px[x, y]:
                dst_px[x, y] = (246, 249, 252)
    preview = rgb.resize((W * 3, H * 3), resample=Image.Resampling.NEAREST)
    pd = ImageDraw.Draw(preview)
    pd.rounded_rectangle([1, 1, W * 3 - 2, H * 3 - 2], radius=10, outline=(48, 54, 64), width=2)
    p_prev = out_dir / "toplcd_504x432_preview.png"
    preview.save(p_prev)

    return {
        "1bit_168x144": str(p_1bit),
        "preview_504x432": str(p_prev),
        "ex0300_144x168_1bit": str(p_ex_png),
        "ex0300_3024B_bin": str(p_ex_bin),
    }
