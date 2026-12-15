"""Select host USB/PTP transport: Windows native WPD, Linux/WSL2 PyUSB, or WSL2->Windows WPD stdio bridge."""
from __future__ import annotations

import glob
import os
import re
import subprocess
import sys
from pathlib import Path

from ptp_contract import check_profile

HERE = Path(__file__).resolve().parent


def _python_version_key(path_str: str) -> tuple[int, int, str]:
    m = re.search(r"Python(\d)(\d+)", path_str, re.IGNORECASE)
    if m:
        return (int(m.group(1)), int(m.group(2)), path_str)
    return (0, 0, path_str)


def _discover_windows_python() -> str | None:
    """Auto-discover a real Windows Python 3 interpreter from WSL2 without hardcoded usernames."""
    env_py = os.environ.get("Z8_WIN_PYTHON")
    if env_py:
        p = Path(env_py)
        if p.is_file():
            return str(p)
        raise RuntimeError(f"Z8_WIN_PYTHON points to a missing file: {env_py}")

    patterns = (
        "/mnt/c/Users/*/AppData/Local/Programs/Python/Python3*/python.exe",
        "/mnt/c/Program Files/Python3*/python.exe",
        "/mnt/c/Program Files (x86)/Python3*/python.exe",
    )
    candidates: list[str] = []
    for pat in patterns:
        for match in glob.glob(pat):
            low = match.lower()
            if "windowsapps" in low:
                continue
            if Path(match).is_file():
                candidates.append(match)

    if not candidates:
        return None
    candidates.sort(key=_python_version_key, reverse=True)
    return candidates[0]


def _to_windows_path(linux_path: Path) -> str:
    s = str(linux_path.resolve())
    try:
        out = subprocess.check_output(["wslpath", "-w", s], text=True, stderr=subprocess.DEVNULL).strip()
        if out:
            return out
    except Exception:
        pass
    if s.startswith("/mnt/") and len(s) > 6 and s[6] == "/":
        drive = s[5].upper()
        return f"{drive}:\\" + s[7:].replace("/", "\\")
    return s


def _has_linux_nikon_usb() -> bool:
    try:
        import usb.core
        return usb.core.find(idVendor=0x04B0) is not None
    except Exception:
        return False


def open_native_transport(profile: str = "auto", *, allow_control: bool = False, allow_delete: bool = False):
    check_profile(profile)
    if sys.platform == "win32":
        from ptp_wpd import WpdPtp
        t = WpdPtp(profile=profile, allow_control=allow_control, allow_delete=allow_delete)
        t.transport_mode = "wpd-native"
        return t
    if sys.platform.startswith("linux") or sys.platform == "darwin":
        if sys.platform == "darwin":
            import usb.core
            original = usb.core.Device.is_kernel_driver_active

            def no_kernel_driver(self, interface):
                try:
                    return original(self, interface)
                except (NotImplementedError, usb.core.USBError):
                    return False

            usb.core.Device.is_kernel_driver_active = no_kernel_driver
        from ptp_usb import UsbPtp
        t = UsbPtp(profile=profile, allow_control=allow_control, allow_delete=allow_delete)
        t.transport_mode = "usb-libusb"
        return t
    raise RuntimeError("Supported USB diagnostic hosts: Windows WPD, macOS/Linux PyUSB+libusb")


def open_wpd_bridge(
    profile: str = "auto",
    win_python: str | None = None,
    *,
    allow_control: bool = False,
    allow_delete: bool = False,
):
    check_profile(profile)
    py_exe = win_python or _discover_windows_python()
    if not py_exe or not Path(py_exe).is_file():
        raise RuntimeError(
            "Windows Python 3 interpreter not found for WSL2->Windows WPD bridge. "
            "Install Python 3 on Windows (with `pip install comtypes`) or set "
            "Z8_WIN_PYTHON=/mnt/c/Users/<YourUser>/AppData/Local/Programs/Python/Python313/python.exe"
        )
    remote_py = _to_windows_path(HERE / "ptp_remote.py")
    from ptp_process import ProcessPtp
    argv = [py_exe, "-u", remote_py, "--stdio", "--profile", profile]
    if allow_control:
        argv.append("--allow-control")
    if allow_delete:
        argv.append("--allow-delete")
    t = ProcessPtp(
        argv,
        timeout_seconds=45,
        profile=profile,
        allow_control=allow_control,
        allow_delete=allow_delete,
    )
    t.transport_mode = "wsl-wpd-bridge"
    return t


def open_transport(
    mode: str | None = None,
    profile: str | None = None,
    win_python: str | None = None,
    *,
    allow_control: bool = False,
    allow_delete: bool = False,
):
    prof = check_profile(
        profile or os.environ.get("Z8_PTP_PROFILE", os.environ.get("FENESTRA_PTP_PROFILE", "auto"))
    )
    selected_mode = (mode or os.environ.get("Z8_PTP_TRANSPORT", "auto")).lower()

    if sys.platform == "win32":
        return open_native_transport(prof, allow_control=allow_control, allow_delete=allow_delete)

    cfg = os.environ.get("FENESTRA_PTP_PROCESS_CONFIG")
    if cfg and selected_mode in ("auto", "process"):
        from ptp_process import ProcessPtp
        t = ProcessPtp.from_config(cfg, profile=prof, allow_control=allow_control, allow_delete=allow_delete)
        t.transport_mode = "process-config"
        return t

    if selected_mode == "usb":
        return open_native_transport(prof, allow_control=allow_control, allow_delete=allow_delete)
    if selected_mode == "wpd-bridge":
        return open_wpd_bridge(
            prof, win_python=win_python, allow_control=allow_control, allow_delete=allow_delete,
        )
    if selected_mode == "auto":
        if sys.platform.startswith("linux") and _has_linux_nikon_usb():
            return open_native_transport(prof, allow_control=allow_control, allow_delete=allow_delete)
        if sys.platform.startswith("linux") and Path("/mnt/c/Windows/System32/PortableDeviceApi.dll").exists():
            return open_wpd_bridge(
                prof, win_python=win_python, allow_control=allow_control, allow_delete=allow_delete,
            )
        return open_native_transport(prof, allow_control=allow_control, allow_delete=allow_delete)

    raise ValueError(f"Unknown transport mode: {selected_mode!r} (expected auto|usb|wpd-bridge)")
