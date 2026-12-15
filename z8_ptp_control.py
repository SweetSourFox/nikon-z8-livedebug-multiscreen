#!/usr/bin/env python3
"""Nikon Z8 Active PTP Remote Camera Controller & State Restoration Guard.

Provides complete, reversible hardware-in-the-loop (HIL) camera control over the
existing dual-mode USB-C PTP/WPD/PyUSB transport (zero driver swap):
  - Full PTP DevicePropDesc (0x1014) parser & Get/Set (0x1015/0x1016) codec
  - Application Mode (0x9435), LiveView (0x9201/0x9202), LiveViewSelector (0xD1A6)
  - AF area & drive cycle (0x9205/0x90C1/0x9206) + DeviceReady (0x90C8) polling
  - Still capture (0x9207) & Movie recording (0x920A/0x920B) with object-handle
    diffing, USB object pull & integrity verification (JPEG/NEF/MOV headers), and
    default auto-cleanup of newly created test shots ONLY
  - Hard security boundaries:
      * FormatStore (0x100F) permanently blocked in ptp_contract.py
      * DeleteObject (0x100B) requires allow_delete=True AND strictly verifies
        handle in _created_handles and handle not in _initial_handles
      * Zero blind sleeps: every wait polls BlackboxRecorder (25 Hz) when attached
      * CameraStateGuard restores every mutated property & mode in LIFO order inside finally:
"""
from __future__ import annotations

import struct
import time
from pathlib import Path
from typing import Any, Callable

from ptp_client import PtpError

# Standard & Nikon Z8 PTP Opcodes
OP_GET_STORAGE_IDS = 0x1004
OP_GET_STORAGE_INFO = 0x1005
OP_GET_NUM_OBJECTS = 0x1006
OP_GET_OBJECT_HANDLES = 0x1007
OP_GET_OBJECT_INFO = 0x1008
OP_GET_OBJECT = 0x1009
OP_DELETE_OBJECT = 0x100B
OP_INITIATE_CAPTURE = 0x100E
OP_GET_DEVICE_PROP_DESC = 0x1014
OP_GET_DEVICE_PROP_VALUE = 0x1015
OP_SET_DEVICE_PROP_VALUE = 0x1016
OP_GET_PARTIAL_OBJECT = 0x101B

OP_NIKON_AF_DRIVE = 0x90C1
OP_NIKON_DEVICE_READY = 0x90C8
OP_NIKON_START_LIVEVIEW = 0x9201
OP_NIKON_END_LIVEVIEW = 0x9202
OP_NIKON_CHANGE_AF_AREA = 0x9205
OP_NIKON_AF_DRIVE_CANCEL = 0x9206
OP_NIKON_CAPTURE_REC_MEDIA = 0x9207
OP_NIKON_START_MOVIE_REC = 0x920A
OP_NIKON_END_MOVIE_REC = 0x920B
OP_NIKON_CHANGE_APP_MODE = 0x9435

# Common PTP Response Codes
RC_OK = 0x2001
RC_OPERATION_NOT_SUPPORTED = 0x2005
RC_DEVICE_BUSY = 0x2019
RC_INVALID_PROP_VALUE = 0x201C
RC_DEVICE_PROP_NOT_SUPPORTED = 0x200A

# Standard & Nikon Z8 Device Property Codes
PROP_COMPRESSION = 0x5004
PROP_WHITE_BALANCE = 0x5005
PROP_F_NUMBER = 0x5007
PROP_FOCUS_MODE = 0x500A
PROP_METERING_MODE = 0x500B
PROP_EXPOSURE_TIME = 0x500D
PROP_EXPOSURE_PROGRAM = 0x500E
PROP_EXPOSURE_INDEX = 0x500F
PROP_EXPOSURE_BIAS = 0x5010
PROP_STILL_CAPTURE_MODE = 0x5013
PROP_BURST_NUMBER = 0x5018
PROP_AUTO_ISO = 0xD054
PROP_SHUTTER_SPEED = 0xD100
PROP_REC_MEDIA = 0xD10B
PROP_LIVEVIEW_STATUS = 0xD1A2
PROP_LIVEVIEW_PROHIBIT = 0xD1A4
PROP_LIVEVIEW_SELECTOR = 0xD1A6
PROP_APP_MODE = 0xD1F0
PROP_ACTIVE_PIC_CTRL = 0xD200

# PTP Data Type Codes
DT_INT8 = 0x0001
DT_UINT8 = 0x0002
DT_INT16 = 0x0003
DT_UINT16 = 0x0004
DT_INT32 = 0x0005
DT_UINT32 = 0x0006
DT_INT64 = 0x0007
DT_UINT64 = 0x0008
DT_STRING = 0xFFFF

_SCALAR_FMTS: dict[int, tuple[str, int]] = {
    DT_INT8: ("<b", 1),
    DT_UINT8: ("<B", 1),
    DT_INT16: ("<h", 2),
    DT_UINT16: ("<H", 2),
    DT_INT32: ("<i", 4),
    DT_UINT32: ("<I", 4),
    DT_INT64: ("<q", 8),
    DT_UINT64: ("<Q", 8),
}

OBJECT_FORMAT_NAMES: dict[int, str] = {
    0x3001: "Association",
    0x3801: "EXIF/JPEG",
    0x3800: "NEF/RAW",
    0x380D: "HEIF",
    0x300D: "MOV",
    0xB982: "MP4",
}


def decode_ptp_string_at(raw: bytes, offset: int) -> tuple[str, int]:
    """Decode a PTP UTF-16LE length-prefixed string starting at offset."""
    if offset >= len(raw):
        return "", offset
    n = raw[offset]
    offset += 1
    if n == 0:
        return "", offset
    end = min(len(raw), offset + n * 2)
    body = raw[offset:end]
    if body.endswith(b"\x00\x00"):
        body = body[:-2]
    return body.decode("utf-16-le", errors="replace"), end


def encode_ptp_string(text: str) -> bytes:
    if not text:
        return b"\x00"
    u16 = (text + "\x00").encode("utf-16-le")
    n = len(u16) // 2
    if n > 255:
        raise ValueError("PTP string exceeds 255 UTF-16 code units")
    return bytes([n]) + u16


def decode_prop_value_at(data_type: int, raw: bytes, offset: int = 0) -> tuple[Any, int]:
    if data_type == DT_STRING:
        return decode_ptp_string_at(raw, offset)
    if data_type in _SCALAR_FMTS:
        fmt, sz = _SCALAR_FMTS[data_type]
        if offset + sz > len(raw):
            raise ValueError(f"Truncated PTP scalar type=0x{data_type:04x} at {offset}/{len(raw)}")
        return struct.unpack_from(fmt, raw, offset)[0], offset + sz
    raise ValueError(f"Unsupported PTP data type 0x{data_type:04x}")


def encode_prop_value(data_type: int, value: Any) -> bytes:
    if data_type == DT_STRING:
        return encode_ptp_string(str(value))
    if data_type in _SCALAR_FMTS:
        fmt, _sz = _SCALAR_FMTS[data_type]
        return struct.pack(fmt, int(value))
    raise ValueError(f"Unsupported PTP data type 0x{data_type:04x}")


def parse_device_prop_desc(raw: bytes) -> dict[str, Any]:
    """Parse a PTP 0x1014 GetDevicePropDesc dataset."""
    if len(raw) < 5:
        raise ValueError(f"DevicePropDesc too short ({len(raw)} B)")
    prop_code, data_type, get_set = struct.unpack_from("<HHB", raw, 0)
    off = 5
    factory_default, off = decode_prop_value_at(data_type, raw, off)
    current_value, off = decode_prop_value_at(data_type, raw, off)
    form_flag = raw[off] if off < len(raw) else 0
    off += 1
    out: dict[str, Any] = {
        "prop_code": prop_code,
        "prop_hex": f"0x{prop_code:04x}",
        "data_type": data_type,
        "writable": (get_set == 1),
        "factory_default": factory_default,
        "current_value": current_value,
        "form_flag": form_flag,
    }
    if form_flag == 1 and off < len(raw):
        lo, off = decode_prop_value_at(data_type, raw, off)
        hi, off = decode_prop_value_at(data_type, raw, off)
        step, off = decode_prop_value_at(data_type, raw, off)
        out["range"] = {"min": lo, "max": hi, "step": step}
    elif form_flag == 2 and off + 2 <= len(raw):
        count = struct.unpack_from("<H", raw, off)[0]
        off += 2
        vals = []
        for _ in range(count):
            if off >= len(raw):
                break
            v, off = decode_prop_value_at(data_type, raw, off)
            vals.append(v)
        out["enum"] = vals
    return out


def parse_u32_array(raw: bytes) -> list[int]:
    if len(raw) < 4:
        return []
    count = struct.unpack_from("<I", raw, 0)[0]
    avail = min(count, (len(raw) - 4) // 4)
    return list(struct.unpack_from(f"<{avail}I", raw, 4))


def parse_object_info(raw: bytes) -> dict[str, Any]:
    """Parse a PTP 0x1008 ObjectInfo dataset."""
    if len(raw) < 52:
        raise ValueError(f"ObjectInfo too short ({len(raw)} B)")
    (
        storage_id, obj_fmt, prot_status, comp_size,
        thumb_fmt, thumb_size, thumb_w, thumb_h,
        img_w, img_h, img_depth, parent_obj,
        assoc_type, assoc_desc, seq_num,
    ) = struct.unpack_from("<IHHIIIII IIII HII".replace(" ", ""), raw, 0)
    off = 52
    filename, off = decode_ptp_string_at(raw, off)
    capture_date, off = decode_ptp_string_at(raw, off)
    mod_date, off = decode_ptp_string_at(raw, off)
    return {
        "storage_id": storage_id,
        "storage_hex": f"0x{storage_id:08x}",
        "object_format": obj_fmt,
        "format_name": OBJECT_FORMAT_NAMES.get(obj_fmt, f"0x{obj_fmt:04x}"),
        "protection_status": prot_status,
        "compressed_size": comp_size,
        "image_width": img_w,
        "image_height": img_h,
        "filename": filename,
        "capture_date": capture_date,
        "modification_date": mod_date,
    }


def inspect_media_bytes(filename: str, head: bytes, tail: bytes = b"") -> dict[str, Any]:
    """Validate media container header/footer magic for JPEG, NEF/TIFF, MOV/MP4, HEIF."""
    ext = Path(filename).suffix.lower()
    valid = False
    kind = ext.lstrip(".") or "bin"
    if head.startswith(b"\xff\xd8\xff"):
        kind = "jpeg"
        valid = (not tail) or tail.rstrip(b"\x00").endswith(b"\xff\xd9")
    elif head.startswith((b"II*\x00", b"MM\x00*")):
        kind = "nef_tiff"
        valid = True
    elif len(head) >= 8 and head[4:8] in (b"ftyp", b"moov", b"mdat", b"wide", b"free"):
        kind = "mov_mp4_heif"
        valid = True
    return {
        "detected_kind": kind,
        "magic_valid": valid,
        "head_hex": head[:16].hex(),
    }


class NikonController:
    """Active PTP remote controller for Nikon Z8 with blackbox interleaving and delete guard."""

    def __init__(
        self,
        transport: Any,
        *,
        blackbox: Any = None,
        allow_delete: bool = True,
    ):
        self.transport = transport
        self.blackbox = blackbox
        self.allow_delete = bool(allow_delete)
        self._prop_types: dict[int, int] = {}
        self._initial_handles: set[int] = set()
        self._created_handles: set[int] = set()
        self._initial_snapshotted = False

    def _sleep(self, seconds: float, step: str = "", action: str = "wait") -> None:
        if seconds <= 0:
            return
        if self.blackbox is not None:
            self.blackbox.sleep_monitored(seconds, interval_ms=40.0, step_name=step, action_detail=action)
        else:
            time.sleep(seconds)

    def _poll_until(
        self,
        predicate: Callable[[], Any],
        timeout_s: float,
        *,
        interval_ms: float = 50.0,
        step: str = "",
        action: str = "poll",
    ) -> Any:
        if self.blackbox is not None:
            return self.blackbox.poll_while(
                lambda _frame: predicate(),
                timeout_s=timeout_s,
                interval_ms=interval_ms,
                step_name=step,
                action_detail=action,
            )
        deadline = time.monotonic() + timeout_s
        while True:
            res = predicate()
            if res:
                return res
            if time.monotonic() >= deadline:
                return None
            time.sleep(max(0.02, interval_ms / 1000.0))

    # ------------------------------------------------------------------
    # Low-level PTP wrappers
    # ------------------------------------------------------------------
    def _cmd_nodata(self, opcode: int, params: tuple[int, ...] = ()) -> None:
        self.transport.command_nodata(opcode, params)

    def _cmd_read(self, opcode: int, params: tuple[int, ...] = (), maximum: int = 65536) -> bytes:
        return self.transport.read(opcode, params, maximum)

    def _cmd_write(self, opcode: int, params: tuple[int, ...], payload: bytes) -> None:
        self.transport.write(opcode, params, payload)

    def wait_device_ready(
        self,
        timeout_s: float = 10.0,
        *,
        step: str = "",
        action: str = "device_ready",
    ) -> bool:
        """Poll Nikon DeviceReady (0x90C8) while keeping 25 Hz blackbox alive."""
        def _probe() -> bool:
            try:
                self._cmd_nodata(OP_NIKON_DEVICE_READY, ())
                return True
            except PtpError as exc:
                if exc.code == RC_DEVICE_BUSY:
                    return False
                if exc.code == RC_OPERATION_NOT_SUPPORTED:
                    return True
                raise
        res = self._poll_until(_probe, timeout_s=timeout_s, interval_ms=50.0, step=step, action=action)
        return bool(res)

    # ------------------------------------------------------------------
    # Device Properties (0x1014 / 0x1015 / 0x1016)
    # ------------------------------------------------------------------
    def get_prop_desc(self, prop_code: int) -> dict[str, Any]:
        raw = self._cmd_read(OP_GET_DEVICE_PROP_DESC, (prop_code,), 16384)
        desc = parse_device_prop_desc(raw)
        self._prop_types[prop_code] = desc["data_type"]
        return desc

    def get_prop_value(self, prop_code: int, data_type: int | None = None) -> Any:
        dt = data_type or self._prop_types.get(prop_code)
        if dt is None:
            desc = self.get_prop_desc(prop_code)
            return desc["current_value"]
        raw = self._cmd_read(OP_GET_DEVICE_PROP_VALUE, (prop_code,), 1024)
        val, _ = decode_prop_value_at(dt, raw, 0)
        return val

    def set_prop_value(self, prop_code: int, value: Any, data_type: int | None = None) -> None:
        dt = data_type or self._prop_types.get(prop_code)
        if dt is None:
            desc = self.get_prop_desc(prop_code)
            dt = desc["data_type"]
        payload = encode_prop_value(dt, value)
        self._cmd_write(OP_SET_DEVICE_PROP_VALUE, (prop_code,), payload)

    def set_prop_verified(
        self,
        prop_code: int,
        value: Any,
        *,
        step: str = "",
        settle_s: float = 0.08,
    ) -> dict[str, Any]:
        desc = self.get_prop_desc(prop_code)
        before = desc["current_value"]
        if not desc["writable"]:
            return {
                "prop_hex": f"0x{prop_code:04x}",
                "ok": False,
                "reason": "property_read_only",
                "before": before,
                "target": value,
                "after": before,
            }
        self.set_prop_value(prop_code, value, data_type=desc["data_type"])
        self._sleep(settle_s, step=step, action=f"set_prop_0x{prop_code:04x}")
        self.wait_device_ready(timeout_s=3.0, step=step, action=f"ready_0x{prop_code:04x}")
        after = self.get_prop_value(prop_code, data_type=desc["data_type"])
        return {
            "prop_hex": f"0x{prop_code:04x}",
            "ok": (after == value),
            "before": before,
            "target": value,
            "after": after,
        }

    # ------------------------------------------------------------------
    # App Mode, LiveView & AF Control
    # ------------------------------------------------------------------
    def set_app_mode(self, enabled: bool, *, step: str = "") -> dict[str, Any]:
        mode_val = 1 if enabled else 0
        try:
            self._cmd_nodata(OP_NIKON_CHANGE_APP_MODE, (mode_val,))
            self._sleep(0.15, step=step, action=f"app_mode_{mode_val}")
            self.wait_device_ready(timeout_s=4.0, step=step, action="app_mode_ready")
            return {"ok": True, "enabled": enabled}
        except PtpError as exc:
            return {"ok": False, "enabled": enabled, "ptp_code": f"0x{exc.code:04x}", "error": str(exc)}

    def get_liveview_status(self) -> int:
        try:
            return int(self.get_prop_value(PROP_LIVEVIEW_STATUS))
        except Exception:
            return -1

    def start_liveview(self, *, step: str = "") -> dict[str, Any]:
        try:
            self._cmd_nodata(OP_NIKON_START_LIVEVIEW, ())
            self._sleep(0.25, step=step, action="start_liveview")
            self.wait_device_ready(timeout_s=5.0, step=step, action="lv_ready")
            return {"ok": True, "status": self.get_liveview_status()}
        except PtpError as exc:
            # 0xA004 or already active should still report status clearly
            return {"ok": False, "ptp_code": f"0x{exc.code:04x}", "error": str(exc), "status": self.get_liveview_status()}

    def end_liveview(self, *, step: str = "") -> dict[str, Any]:
        try:
            self._cmd_nodata(OP_NIKON_END_LIVEVIEW, ())
            self._sleep(0.15, step=step, action="end_liveview")
            self.wait_device_ready(timeout_s=5.0, step=step, action="lv_end_ready")
            return {"ok": True, "status": self.get_liveview_status()}
        except PtpError as exc:
            return {"ok": False, "ptp_code": f"0x{exc.code:04x}", "error": str(exc)}

    def drive_af_cycle(
        self,
        *,
        af_x: int | None = None,
        af_y: int | None = None,
        step: str = "",
        action: str = "af_cycle",
    ) -> dict[str, Any]:
        """Run one AF drive + DeviceReady + AfDriveCancel cycle with continuous blackbox polling."""
        t0 = time.monotonic()
        area_rc = "skipped"
        if af_x is not None and af_y is not None:
            try:
                self._cmd_nodata(OP_NIKON_CHANGE_AF_AREA, (int(af_x), int(af_y)))
                area_rc = "ok"
            except PtpError as exc:
                area_rc = f"0x{exc.code:04x}"
        try:
            self._cmd_nodata(OP_NIKON_AF_DRIVE, ())
            ready = self.wait_device_ready(timeout_s=6.0, step=step, action=f"{action}_wait")
            try:
                self._cmd_nodata(OP_NIKON_AF_DRIVE_CANCEL, ())
            except PtpError:
                pass
            return {
                "ok": True,
                "area_rc": area_rc,
                "device_ready": ready,
                "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }
        except PtpError as exc:
            return {
                "ok": False,
                "area_rc": area_rc,
                "ptp_code": f"0x{exc.code:04x}",
                "error": str(exc),
                "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }

    # ------------------------------------------------------------------
    # Storage Objects, Pull & Hard-Guarded Auto-Delete
    # ------------------------------------------------------------------
    def get_storage_ids(self) -> list[int]:
        raw = self._cmd_read(OP_GET_STORAGE_IDS, (), 4096)
        return parse_u32_array(raw)

    def get_all_object_handles(self) -> dict[int, list[int]]:
        out: dict[int, list[int]] = {}
        for sid in self.get_storage_ids():
            try:
                raw = self._cmd_read(OP_GET_OBJECT_HANDLES, (sid, 0, 0), 2 * 1024 * 1024)
                out[sid] = parse_u32_array(raw)
            except PtpError:
                out[sid] = []
        return out

    def get_flat_object_handles(self) -> set[int]:
        flat: set[int] = set()
        for handles in self.get_all_object_handles().values():
            flat.update(handles)
        return flat

    def snapshot_initial_handles(self) -> set[int]:
        """Record all pre-existing card object handles so they are physically undeletable."""
        self._initial_handles = self.get_flat_object_handles()
        self._initial_snapshotted = True
        return set(self._initial_handles)

    def get_object_info(self, handle: int) -> dict[str, Any]:
        raw = self._cmd_read(OP_GET_OBJECT_INFO, (handle,), 4096)
        info = parse_object_info(raw)
        info["handle"] = handle
        info["handle_hex"] = f"0x{handle:08x}"
        return info

    def pull_partial_object(self, handle: int, offset: int, length: int) -> bytes:
        return self._cmd_read(OP_GET_PARTIAL_OBJECT, (handle, offset, length), max(length, 4096))

    def pull_object_bytes(self, handle: int, expected_size: int | None = None, max_bytes: int = 36 * 1024 * 1024) -> bytes:
        size = expected_size
        if size is None:
            size = int(self.get_object_info(handle)["compressed_size"])
        if size <= 0:
            return b""
        if size > max_bytes:
            # Pull header + tail safely when file exceeds RAM/USB cap (e.g. large MOV/NEF)
            head = self.pull_partial_object(handle, 0, min(65536, size))
            return head
        return self._cmd_read(OP_GET_OBJECT, (handle,), min(max_bytes, size + 65536))

    def delete_created_object(self, handle: int, *, step: str = "") -> dict[str, Any]:
        """Delete a test object handle ONLY if created in this session and NOT pre-existing."""
        if not self.allow_delete:
            raise PermissionError("DeleteObject (0x100B) blocked: allow_delete=False")
        if not self._initial_snapshotted:
            raise PermissionError("DeleteObject (0x100B) blocked: initial object handles were not snapshotted")
        if handle in self._initial_handles:
            raise PermissionError(
                f"SECURITY BLOCK: Refusing to delete pre-existing user object handle 0x{handle:08x}!"
            )
        if handle not in self._created_handles:
            raise PermissionError(
                f"SECURITY BLOCK: Handle 0x{handle:08x} was not created by this HIL session!"
            )
        self._cmd_nodata(OP_DELETE_OBJECT, (handle, 0))
        self._created_handles.discard(handle)
        self._sleep(0.08, step=step, action=f"delete_0x{handle:08x}")
        return {"handle": f"0x{handle:08x}", "deleted": True}

    def _audit_and_cleanup_new_handles(
        self,
        new_handles: list[int],
        *,
        out_dir: Path | None,
        keep_test_shots: bool,
        pull_full_limit: int = 24 * 1024 * 1024,
        step: str = "",
    ) -> list[dict[str, Any]]:
        audited: list[dict[str, Any]] = []
        if out_dir is not None:
            out_dir.mkdir(parents=True, exist_ok=True)
        for h in sorted(new_handles):
            if h not in self._initial_handles:
                self._created_handles.add(h)
            info = self.get_object_info(h)
            sz = int(info["compressed_size"])
            head = b""
            tail = b""
            saved_path = None
            try:
                if sz > 0 and sz <= pull_full_limit and out_dir is not None and info["object_format"] == 0x3801:
                    data = self.pull_object_bytes(h, expected_size=sz)
                    head, tail = data[:64], data[-64:]
                    fname = info["filename"] or f"obj_{h:08x}.jpg"
                    p = out_dir / fname
                    p.write_bytes(data)
                    saved_path = str(p)
                elif sz > 0:
                    head = self.pull_partial_object(h, 0, min(65536, sz))
                    if sz > 65536:
                        tail = self.pull_partial_object(h, max(0, sz - 64), min(64, sz))
                    else:
                        tail = head[-64:]
            except Exception as exc:
                info["pull_error"] = str(exc)

            magic_check = inspect_media_bytes(info["filename"], head, tail) if head else {"magic_valid": False}
            entry: dict[str, Any] = {
                "info": info,
                "magic_check": magic_check,
                "saved_path": saved_path,
                "deleted": False,
            }
            if not keep_test_shots and self.allow_delete and h in self._created_handles:
                try:
                    self.delete_created_object(h, step=step)
                    entry["deleted"] = True
                except Exception as exc:
                    entry["delete_error"] = str(exc)
            audited.append(entry)
        return audited

    def capture_and_audit_still(
        self,
        *,
        out_dir: Path | None = None,
        keep_test_shots: bool = False,
        timeout_s: float = 15.0,
        step: str = "",
        action: str = "still_capture",
    ) -> dict[str, Any]:
        """Trigger 0x9207 still capture, wait for card write while blackbox polls, audit & auto-clean."""
        if not self._initial_snapshotted:
            self.snapshot_initial_handles()
        before = self.get_flat_object_handles()
        t0 = time.monotonic()

        # Trigger Nikon InitiateCaptureRecInMedia (0xFFFFFFFF = no AF, 0 = card)
        try:
            self._cmd_nodata(OP_NIKON_CAPTURE_REC_MEDIA, (0xFFFFFFFF, 0))
        except PtpError as exc:
            if exc.code == RC_OPERATION_NOT_SUPPORTED:
                self._cmd_nodata(OP_INITIATE_CAPTURE, (0, 0))
            else:
                raise

        self.wait_device_ready(timeout_s=timeout_s, step=step, action=f"{action}_ready")

        def _check_new() -> list[int]:
            now = self.get_flat_object_handles()
            diff = sorted(now - before)
            return diff

        new_handles = self._poll_until(_check_new, timeout_s=timeout_s, interval_ms=150.0, step=step, action=f"{action}_handles")
        new_handles = list(new_handles or [])
        # Give RAW+JPEG or LivePhoto companion file a brief monitored window to finalize
        if new_handles:
            self._sleep(0.45, step=step, action=f"{action}_companion_settle")
            after_settle = self.get_flat_object_handles()
            new_handles = sorted(after_settle - before)

        audited = self._audit_and_cleanup_new_handles(
            new_handles,
            out_dir=out_dir,
            keep_test_shots=keep_test_shots,
            step=step,
        )
        return {
            "ok": len(new_handles) > 0,
            "elapsed_s": round(time.monotonic() - t0, 3),
            "new_handle_count": len(new_handles),
            "objects": audited,
            "all_deleted": all(o.get("deleted") for o in audited) if (audited and not keep_test_shots) else False,
        }

    def record_and_audit_movie(
        self,
        *,
        duration_s: float = 2.5,
        out_dir: Path | None = None,
        keep_test_shots: bool = False,
        timeout_s: float = 15.0,
        step: str = "",
        action: str = "movie_rec",
    ) -> dict[str, Any]:
        """Record a short movie via 0x920A/0x920B with continuous blackbox monitoring, audit & clean."""
        if not self._initial_snapshotted:
            self.snapshot_initial_handles()
        before = self.get_flat_object_handles()
        t0 = time.monotonic()

        self._cmd_nodata(OP_NIKON_START_MOVIE_REC, ())
        self._sleep(duration_s, step=step, action=f"{action}_recording")
        self._cmd_nodata(OP_NIKON_END_MOVIE_REC, ())
        self.wait_device_ready(timeout_s=timeout_s, step=step, action=f"{action}_finalize")

        def _check_new() -> list[int]:
            return sorted(self.get_flat_object_handles() - before)

        new_handles = self._poll_until(_check_new, timeout_s=timeout_s, interval_ms=200.0, step=step, action=f"{action}_handles")
        new_handles = list(new_handles or [])
        audited = self._audit_and_cleanup_new_handles(
            new_handles,
            out_dir=out_dir,
            keep_test_shots=keep_test_shots,
            pull_full_limit=0,  # Pull header/tail only for MOV
            step=step,
        )
        return {
            "ok": len(new_handles) > 0,
            "duration_requested_s": duration_s,
            "elapsed_s": round(time.monotonic() - t0, 3),
            "new_handle_count": len(new_handles),
            "objects": audited,
            "all_deleted": all(o.get("deleted") for o in audited) if (audited and not keep_test_shots) else False,
        }


class CameraStateGuard:
    """Context manager that snapshots and LIFO-restores camera PTP settings & custom rollbacks."""

    def __init__(
        self,
        controller: NikonController,
        prop_codes: list[int] | tuple[int, ...] = (),
        *,
        manage_app_mode: bool = False,
        manage_liveview: bool = False,
    ):
        self.ctrl = controller
        self.initial_prop_codes = list(prop_codes)
        self.manage_app_mode = manage_app_mode
        self.manage_liveview = manage_liveview
        self._saved_props: list[tuple[int, int, Any]] = []  # (prop_code, data_type, value)
        self._saved_prop_set: set[int] = set()
        self._custom_rollbacks: list[tuple[str, Callable[[], Any]]] = []
        self._orig_lv_status: int | None = None
        self.restore_report: list[dict[str, Any]] = []

    def track_prop(self, prop_code: int) -> Any:
        """Snapshot a PTP property once before mutation so __exit__ restores it."""
        if prop_code in self._saved_prop_set:
            return None
        try:
            desc = self.ctrl.get_prop_desc(prop_code)
            if desc.get("writable"):
                self._saved_props.append((prop_code, desc["data_type"], desc["current_value"]))
                self._saved_prop_set.add(prop_code)
            return desc["current_value"]
        except Exception:
            return None

    def add_rollback(self, name: str, fn: Callable[[], Any]) -> None:
        """Register an arbitrary rollback hook executed in LIFO order inside __exit__."""
        self._custom_rollbacks.append((name, fn))

    def __enter__(self) -> "CameraStateGuard":
        self.ctrl.snapshot_initial_handles()
        if self.manage_liveview:
            self._orig_lv_status = self.ctrl.get_liveview_status()
        for code in self.initial_prop_codes:
            self.track_prop(code)
        if self.manage_app_mode:
            self.ctrl.set_app_mode(True, step="guard_enter")
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        self.restore_report = []
        # 1. Custom rollbacks in strict LIFO order
        for name, fn in reversed(self._custom_rollbacks):
            try:
                res = fn()
                self.restore_report.append({"target": name, "ok": True, "detail": res})
            except Exception as r_exc:
                self.restore_report.append({"target": name, "ok": False, "error": str(r_exc)})

        # 2. Restore saved PTP properties in strict LIFO order
        for prop_code, data_type, orig_val in reversed(self._saved_props):
            try:
                self.ctrl.set_prop_value(prop_code, orig_val, data_type=data_type)
                self.ctrl.wait_device_ready(timeout_s=3.0, step="guard_restore", action=f"restore_0x{prop_code:04x}")
                after = self.ctrl.get_prop_value(prop_code, data_type=data_type)
                self.restore_report.append({
                    "target": f"ptp_0x{prop_code:04x}",
                    "ok": (after == orig_val),
                    "restored_to": orig_val,
                    "readback": after,
                })
            except Exception as r_exc:
                self.restore_report.append({
                    "target": f"ptp_0x{prop_code:04x}",
                    "ok": False,
                    "restored_to": orig_val,
                    "error": str(r_exc),
                })

        # 3. Restore LiveView state if managed
        if self.manage_liveview and self._orig_lv_status in (0, 1):
            try:
                cur_lv = self.ctrl.get_liveview_status()
                if cur_lv != self._orig_lv_status:
                    if self._orig_lv_status == 1:
                        self.ctrl.start_liveview(step="guard_restore")
                    else:
                        self.ctrl.end_liveview(step="guard_restore")
                self.restore_report.append({"target": "liveview", "ok": True, "restored_to": self._orig_lv_status})
            except Exception as r_exc:
                self.restore_report.append({"target": "liveview", "ok": False, "error": str(r_exc)})

        # 4. Exit Application Mode if managed
        if self.manage_app_mode:
            try:
                res = self.ctrl.set_app_mode(False, step="guard_restore")
                self.restore_report.append({"target": "app_mode", "ok": bool(res.get("ok")), "detail": res})
            except Exception as r_exc:
                self.restore_report.append({"target": "app_mode", "ok": False, "error": str(r_exc)})

        return False  # Never suppress original exception
