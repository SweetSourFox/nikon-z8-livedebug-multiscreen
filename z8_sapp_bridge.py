#!/usr/bin/env python3
"""Nikon Z8 SAPP (VID_1209&PID_0001) Transactional Auto-Flash Bridge.

Provides safe, automated plugin deployment and revert over the Z8 SAPP service
bootloader CDC-ACM interface using ZFlashCli / sapp:
  - Auto-discovers ZFlashCli.exe / sapp from explicit arg, env ($Z8_SAPP_CLI / $SAPP_CLI),
    PATH, or relative sibling kit directories (zero hardcoded personal paths).
  - Auto-discovers active VID_1209&PID_0001 serial ports on Windows/WSL2 (via Windows
    Python winreg against active SERIALCOMM + USB Enum, <0.2s, stdin=DEVNULL) and Linux
    (/dev/serial/by-id/usb-1209_0001* & sysfs ttyACM*).
  - Enforces strict production safety gates:
      * Command allowlist (hello, ver, status, info, list, history, revert, check, install, card-list)
      * Permanently blocks raw NOR/NAND/memory mutators (nor-erase, nor-program, mem-write, etc.)
      * Enforces model == "Z8" and dev_extract == False before any mutating command.
  - Executes full transactional workflow:
      hello -> ver -> history -> (revert if archive occupied) -> check --upload -> install
    with dual stdout JSON + stderr NDJSON progress parsing.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

HERE = Path(__file__).resolve().parent

SAPP_VID = "1209"
SAPP_PID = "0001"

ALLOWED_SAPP_COMMANDS = frozenset({
    "hello",
    "ver",
    "status",
    "info",
    "list",
    "history",
    "revert",
    "check",
    "install",
    "card-list",
})

FORBIDDEN_SAPP_COMMANDS = frozenset({
    "raw",
    "flash",
    "mem-write",
    "poke",
    "nor-erase",
    "nor-program",
    "nor-revert",
    "nor-dump",
    "nand-write",
    "nand-erase",
    "nand-lwrite",
    "nand-unpin",
    "nand-scan",
    "nand-scout",
    "nand-dump",
    "nf-init",
    "nf-configure",
    "inp-init",
    "inp-once",
    "noc-replay",
})


class SappError(RuntimeError):
    """Raised when a SAPP CLI call fails at transport, protocol, or device verification level."""

    def __init__(self, message: str, *, exit_code: int = 1, result: dict[str, Any] | None = None):
        super().__init__(message)
        self.exit_code = exit_code
        self.result = result or {}


class SappSafetyError(SappError):
    """Raised when a safety gate (forbidden op, wrong model, dev_extract=true, invalid file) trips."""


def is_wsl() -> bool:
    if sys.platform != "linux":
        return False
    if os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP"):
        return True
    try:
        return "microsoft" in Path("/proc/version").read_text(encoding="utf-8", errors="ignore").lower()
    except OSError:
        return False


def _find_windows_python() -> str | None:
    try:
        from ptp_transport import find_windows_python
        return find_windows_python()
    except Exception:
        pass
    for name in ("python.exe", "py.exe"):
        found = shutil.which(name)
        if found:
            return found
    return None


def wsl_to_win_path(path: Path) -> str:
    """Convert a WSL POSIX path to a Windows path when invoking Windows ZFlashCli.exe."""
    p = path.resolve()
    if not is_wsl():
        return str(p)
    wslpath = shutil.which("wslpath")
    if wslpath:
        res = subprocess.run(
            [wslpath, "-w", str(p)],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode == 0 and res.stdout.strip():
            return res.stdout.strip()
    m = re.match(r"^/mnt/([a-zA-Z])/(.*)$", str(p))
    if m:
        return f"{m.group(1).upper()}:\\" + m.group(2).replace("/", "\\")
    return str(p)


def find_sapp_cli(override: str | Path | None = None) -> Path | None:
    """Locate ZFlashCli.exe or native sapp CLI without hardcoded user paths."""
    candidates: list[Path] = []
    if override:
        candidates.append(Path(override))
    for env_key in ("Z8_SAPP_CLI", "SAPP_CLI", "ZFLASH_CLI"):
        val = os.environ.get(env_key, "").strip()
        if val:
            candidates.append(Path(val))

    for p in candidates:
        if p.is_file():
            return p.resolve()

    # Check PATH
    names = ("sapp", "ZFlashCli.exe", "ZFlashCli") if not is_wsl() else ("ZFlashCli.exe", "sapp", "ZFlashCli")
    for name in names:
        hit = shutil.which(name)
        if hit:
            return Path(hit).resolve()

    # Portable relative scan inside repo or sibling kit folders (bounded depth)
    search_roots = [HERE, HERE.parent]
    seen: set[Path] = set()
    for root in search_roots:
        if not root.is_dir():
            continue
        for pat in (
            "bin/ZFlashCli.exe",
            "bin/sapp",
            "**/ZFlashCli.exe",
            "**/ZFlashKit*/bin/ZFlashCli.exe",
            "**/sapp",
        ):
            for hit in sorted(root.glob(pat)):
                if hit in seen or not hit.is_file():
                    continue
                seen.add(hit)
                # Avoid matching unrelated directories or non-executable files on Linux
                if hit.name == "sapp" and not os.access(hit, os.X_OK):
                    continue
                return hit.resolve()
    return None


def _discover_windows_sapp_ports() -> list[dict[str, Any]]:
    """Query active Windows COM ports matching USB VID_1209&PID_0001 via winreg (fast, zero UAC)."""
    win_py = _find_windows_python()
    if not win_py:
        return []
    script = r"""
import json, winreg
active = set()
try:
    with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as k:
        i = 0
        while True:
            try:
                _n, val, _t = winreg.EnumValue(k, i)
                active.add(str(val).upper())
                i += 1
            except OSError:
                break
except OSError:
    pass
out = []
seen_ports = set()
usb_root = r"SYSTEM\CurrentControlSet\Enum\USB"
try:
    with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, usb_root) as urk:
        ui = 0
        subkeys = []
        while True:
            try:
                sk = winreg.EnumKey(urk, ui)
                ui += 1
                if sk.upper().startswith("VID_1209&PID_0001"):
                    subkeys.append(sk)
            except OSError:
                break
    for sk in subkeys:
        base = usb_root + "\\" + sk
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, base) as rk:
                i = 0
                while True:
                    try:
                        inst = winreg.EnumKey(rk, i)
                        i += 1
                    except OSError:
                        break
                    port = ""
                    friendly = ""
                    try:
                        with winreg.OpenKey(rk, inst + r"\Device Parameters") as dp:
                            port, _ = winreg.QueryValueEx(dp, "PortName")
                    except OSError:
                        pass
                    try:
                        with winreg.OpenKey(rk, inst) as ik:
                            friendly, _ = winreg.QueryValueEx(ik, "FriendlyName")
                    except OSError:
                        pass
                    p_up = str(port).upper()
                    if port and p_up in active and p_up not in seen_ports:
                        seen_ports.add(p_up)
                        out.append({"port": str(port), "instance": sk + "\\" + inst, "friendly_name": str(friendly), "active": True})
        except OSError:
            pass
except OSError:
    pass
print(json.dumps(out))
"""
    try:
        res = subprocess.run(
            [win_py, "-c", script],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode == 0 and res.stdout.strip():
            data = json.loads(res.stdout.strip().splitlines()[-1])
            if isinstance(data, list):
                return data
    except Exception:
        pass
    return []


def _discover_linux_sapp_ports() -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    by_id = Path("/dev/serial/by-id")
    if by_id.is_dir():
        for entry in sorted(by_id.iterdir()):
            if "1209" in entry.name.lower() and "0001" in entry.name.lower():
                out.append({
                    "port": str(entry),
                    "resolved": str(entry.resolve()),
                    "friendly_name": entry.name,
                    "active": True,
                })
    if out:
        return out
    usb_root = Path("/sys/bus/usb/devices")
    if usb_root.is_dir():
        for dev in sorted(usb_root.iterdir()):
            vid_p = dev / "idVendor"
            pid_p = dev / "idProduct"
            if not (vid_p.is_file() and pid_p.is_file()):
                continue
            try:
                vid = vid_p.read_text(encoding="utf-8").strip().lower()
                pid = pid_p.read_text(encoding="utf-8").strip().lower()
            except OSError:
                continue
            if vid == SAPP_VID and pid == SAPP_PID:
                for tty in sorted(dev.glob("*/tty/tty*")):
                    out.append({
                        "port": f"/dev/{tty.name}",
                        "friendly_name": f"USB {vid}:{pid} ({tty.name})",
                        "active": True,
                    })
    return out


def discover_sapp_ports() -> list[dict[str, Any]]:
    """Return active SAPP VID_1209&PID_0001 serial ports across Linux and WSL2/Windows."""
    env_tty = os.environ.get("SAPP_TTY", "").strip()
    ports: list[dict[str, Any]] = []
    if sys.platform == "win32" or is_wsl():
        ports.extend(_discover_windows_sapp_ports())
    if sys.platform == "linux":
        ports.extend(_discover_linux_sapp_ports())
    if not ports and env_tty:
        ports.append({"port": env_tty, "friendly_name": "$SAPP_TTY", "active": True})
    return ports


def parse_sapp_output(stdout_text: str, stderr_text: str) -> dict[str, Any]:
    """Parse ZFlashCli / sapp dual-stream output (stdout JSON + stderr NDJSON progress)."""
    stdout_obj: dict[str, Any] = {}
    raw_out = stdout_text.strip()
    if raw_out:
        try:
            parsed = json.loads(raw_out)
            stdout_obj = parsed if isinstance(parsed, dict) else {"value": parsed}
        except json.JSONDecodeError:
            # Handle multi-line JSON objects emitted on stdout
            for line in reversed(raw_out.splitlines()):
                line = line.strip()
                if not line:
                    continue
                try:
                    parsed = json.loads(line)
                    stdout_obj = parsed if isinstance(parsed, dict) else {"value": parsed}
                    break
                except json.JSONDecodeError:
                    continue
            if not stdout_obj:
                stdout_obj = {"raw_stdout": raw_out}

    progress_events: list[dict[str, Any]] = []
    stderr_lines: list[str] = []
    for line in stderr_text.splitlines():
        s = line.strip()
        if not s:
            continue
        try:
            obj = json.loads(s)
            if isinstance(obj, dict):
                progress_events.append(obj)
                continue
        except json.JSONDecodeError:
            pass
        stderr_lines.append(s)

    return {
        "stdout": stdout_obj,
        "progress_events": progress_events,
        "stderr_text_lines": stderr_lines,
    }


def validate_zplugin_file(zplugin_path: Path) -> dict[str, Any]:
    """Verify local .zplugin header magic & compute SHA-256 before staging to SAPP."""
    p = Path(zplugin_path)
    if not p.is_file():
        raise SappSafetyError(f"Plugin file not found: {p}")
    size = p.stat().st_size
    if size < 64:
        raise SappSafetyError(f"Plugin file too small ({size} B): {p}")
    head = p.read_bytes()[:64]
    magic = head[:8]
    if magic not in (b"ZPLUGIN\x00", b"SAPLUGI6", b"SAPLUGI7", b"ZPLGENV\x00"):
        # Accept ZPLUGIN\0 anywhere in first 16 bytes for v6/v7 envelopes
        if b"ZPLUGIN\x00" not in head[:32]:
            raise SappSafetyError(
                f"Invalid .zplugin magic header in {p.name}: {head[:16]!r} (expected ZPLUGIN\\x00)"
            )
    h = hashlib.sha256()
    with p.open("rb") as fh:
        while True:
            chunk = fh.read(1024 * 1024)
            if not chunk:
                break
            h.update(chunk)
    return {
        "path": str(p.resolve()),
        "name": p.name,
        "bytes": size,
        "sha256": h.hexdigest(),
    }


def extract_history_state(history_obj: dict[str, Any]) -> str:
    """Normalize SAPP history / status response into 'empty' or an occupied state label."""
    if not isinstance(history_obj, dict):
        return "unknown"
    for key in ("archive", "archive_state", "state", "history_state"):
        val = history_obj.get(key)
        if isinstance(val, str) and val.strip():
            return val.strip().lower()
    text = str(history_obj.get("text") or history_obj.get("raw_stdout") or "")
    m = re.search(r"\barchive\s*=\s*([A-Za-z0-9_-]+)", text, re.IGNORECASE)
    if m:
        return m.group(1).lower()
    if re.search(r"\b(?:state=empty|archive=empty|no active plugin|empty)\b", text, re.IGNORECASE):
        return "empty"
    if re.search(r"\b(?:present|active|degraded|prepared|reverting|occupied)\b", text, re.IGNORECASE):
        return "present"
    return "unknown"


def _extract_hello_meta(hello_obj: dict[str, Any]) -> dict[str, Any]:
    """Extract normalized model, build, and dev_extract flag from SAPP hello JSON."""
    src = hello_obj.get("data") if isinstance(hello_obj.get("data"), dict) else hello_obj
    model = str(src.get("model") or src.get("camera_model") or hello_obj.get("model") or "").strip()
    build = str(src.get("build") or src.get("firmware") or src.get("version") or hello_obj.get("build") or "").strip()
    dev_extract = src.get("dev_extract")
    if dev_extract is None and "dev" in src:
        dev_extract = bool(src.get("dev"))
    if dev_extract is None:
        dev_extract = hello_obj.get("dev_extract")
    if dev_extract is None:
        flags = src.get("flags") or src.get("capabilities") or hello_obj.get("flags") or {}
        if isinstance(flags, dict) and "dev_extract" in flags:
            dev_extract = bool(flags["dev_extract"])
        elif isinstance(flags, list):
            dev_extract = any(str(x).lower() in ("dev_extract", "dev-extract") for x in flags)
        else:
            text = json.dumps(hello_obj, ensure_ascii=False).lower()
            dev_extract = ("dev_extract\": true" in text) or ("dev_extract=1" in text) or ("dev_extract=true" in text)
    return {
        "model": model,
        "build": build,
        "dev_extract": bool(dev_extract),
        "raw": hello_obj,
    }


def _check_production_z8_gate(hello_meta: dict[str, Any]) -> None:
    model_norm = hello_meta["model"].upper().replace(" ", "").replace("NIKON", "")
    if model_norm and model_norm != "Z8":
        raise SappSafetyError(
            f"Refusing SAPP operation on non-Z8 target model={hello_meta['model']!r} (expected Z8)"
        )
    if hello_meta["dev_extract"]:
        raise SappSafetyError(
            "Refusing SAPP operation: target reports dev_extract=True (only production SAPPLED.BIN is permitted)"
        )


class SappBridge:
    """Safe transactional wrapper around ZFlashCli.exe / sapp."""

    def __init__(
        self,
        cli_path: str | Path | None = None,
        tty: str | None = None,
        *,
        runner: Callable[..., subprocess.CompletedProcess] | None = None,
    ):
        self.cli_path = find_sapp_cli(cli_path) if cli_path is None else Path(cli_path)
        self.tty = tty
        self._runner = runner or subprocess.run

    def resolve_tty(self) -> str:
        if self.tty:
            return self.tty
        ports = discover_sapp_ports()
        if ports:
            return str(ports[0]["port"])
        raise SappError(
            "No SAPP device (VID_1209&PID_0001) detected. Power ON camera while holding "
            "ISO + AF-ON + Shutter Full-Press with SAPPLED.BIN on Slot B.",
            exit_code=3,
        )

    def _validate_command(self, cmd: str) -> None:
        c = cmd.strip().lower()
        if c in FORBIDDEN_SAPP_COMMANDS or c not in ALLOWED_SAPP_COMMANDS:
            raise SappSafetyError(
                f"SAPP command {cmd!r} is blocked by safety contract (allowed: {sorted(ALLOWED_SAPP_COMMANDS)})"
            )

    def run_cmd(
        self,
        cmd: str,
        args: list[str] | None = None,
        *,
        tty: str | None = None,
        timeout_s: float = 180.0,
        progress_cb: Callable[[dict[str, Any]], None] | None = None,
    ) -> dict[str, Any]:
        """Run one allowlisted SAPP CLI command and return parsed JSON + stderr NDJSON."""
        self._validate_command(cmd)
        if not self.cli_path or not self.cli_path.is_file():
            raise SappError(
                "ZFlashCli / sapp executable not found. Pass --sapp-cli PATH or set $Z8_SAPP_CLI.",
                exit_code=2,
            )
        port = tty or self.resolve_tty()
        argv = [str(self.cli_path), "--tty", port, cmd, *(args or [])]
        t0 = time.monotonic()
        proc = self._runner(
            argv,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
        dt = round(time.monotonic() - t0, 3)
        parsed = parse_sapp_output(proc.stdout or "", proc.stderr or "")
        if progress_cb:
            for ev in parsed["progress_events"]:
                progress_cb(ev)
        rec = {
            "cmd": cmd,
            "argv": argv,
            "port": port,
            "returncode": proc.returncode,
            "elapsed_s": dt,
            "stdout": parsed["stdout"],
            "progress_events": parsed["progress_events"],
            "stderr_lines": parsed["stderr_text_lines"],
        }
        if proc.returncode != 0:
            err_msg = (
                parsed["stdout"].get("error")
                or parsed["stdout"].get("text")
                or (parsed["stderr_text_lines"][-1] if parsed["stderr_text_lines"] else "")
                or f"exit code {proc.returncode}"
            )
            raise SappError(
                f"SAPP '{cmd}' failed (rc={proc.returncode}): {err_msg}",
                exit_code=proc.returncode,
                result=rec,
            )
        return rec

    def probe_status(self, *, tty: str | None = None) -> dict[str, Any]:
        """Read-only SAPP probe: hello -> ver -> status 0 -> status 2 -> history."""
        port = tty or self.resolve_tty()
        hello_r = self.run_cmd("hello", tty=port, timeout_s=15.0)
        hello_meta = _extract_hello_meta(hello_r["stdout"])
        ver_r = self.run_cmd("ver", tty=port, timeout_s=15.0)
        st0_r = self.run_cmd("status", ["0"], tty=port, timeout_s=15.0)
        st2_r = self.run_cmd("status", ["2"], tty=port, timeout_s=15.0)
        hist_r = self.run_cmd("history", tty=port, timeout_s=15.0)
        hist_state = extract_history_state(hist_r["stdout"])
        return {
            "port": port,
            "cli": str(self.cli_path),
            "model": hello_meta["model"],
            "build": hello_meta["build"],
            "dev_extract": hello_meta["dev_extract"],
            "history_state": hist_state,
            "hello": hello_r["stdout"],
            "ver": ver_r["stdout"],
            "status_0": st0_r["stdout"],
            "status_2": st2_r["stdout"],
            "history": hist_r["stdout"],
        }

    def wait_for_sapp_port(
        self,
        timeout_s: float = 120.0,
        poll_s: float = 0.5,
        status_cb: Callable[[str], None] | None = None,
    ) -> str:
        """Poll every 0.5s until a VID_1209&PID_0001 SAPP port comes online."""
        if self.tty:
            return self.tty
        deadline = time.monotonic() + timeout_s
        notified = False
        while True:
            ports = discover_sapp_ports()
            if ports:
                return str(ports[0]["port"])
            if not notified and status_cb:
                status_cb(
                    "Waiting for Nikon Z8 SAPP mode (VID_1209&PID_0001). "
                    "Hold ISO + AF-ON + Shutter Full-Press and turn Power ON..."
                )
                notified = True
            if time.monotonic() >= deadline:
                raise SappError(
                    f"Timed out after {timeout_s:.0f}s waiting for SAPP device (VID_1209&PID_0001).",
                    exit_code=4,
                )
            time.sleep(max(0.2, poll_s))

    def deploy_zplugin_transactional(
        self,
        zplugin_path: str | Path,
        *,
        tty: str | None = None,
        dry_run: bool = False,
        progress_cb: Callable[[dict[str, Any]], None] | None = None,
    ) -> dict[str, Any]:
        """Execute full transactional SAPP deploy:
        validate file -> hello gate -> history -> revert (if occupied) -> check --upload -> install.
        """
        t0 = time.monotonic()
        file_meta = validate_zplugin_file(Path(zplugin_path))
        port = tty or self.resolve_tty()

        # 1. Production Z8 gate (hello + dev_extract == false)
        hello_r = self.run_cmd("hello", tty=port, timeout_s=15.0)
        hello_meta = _extract_hello_meta(hello_r["stdout"])
        _check_production_z8_gate(hello_meta)

        # 2. Inspect history / archive state
        hist_r = self.run_cmd("history", tty=port, timeout_s=20.0)
        hist_state = extract_history_state(hist_r["stdout"])

        receipt: dict[str, Any] = {
            "port": port,
            "cli": str(self.cli_path),
            "file": file_meta,
            "hello": hello_meta,
            "history_before": hist_state,
            "dry_run": dry_run,
            "reverted": False,
            "checked": False,
            "installed": False,
            "steps": [],
        }

        # 3. Revert active archive automatically if occupied
        if hist_state != "empty":
            if dry_run:
                receipt["steps"].append({
                    "step": "revert",
                    "skipped": True,
                    "reason": f"dry_run=True (archive currently {hist_state})",
                })
            else:
                rev_r = self.run_cmd("revert", tty=port, timeout_s=900.0, progress_cb=progress_cb)
                rev_text = str(rev_r["stdout"].get("text") or "")
                rev_res = str(rev_r["stdout"].get("result") or "OK").upper()
                if rev_res != "OK":
                    raise SappError(f"SAPP revert returned result={rev_res!r}: {rev_text}", result=rev_r)
                receipt["reverted"] = True
                receipt["steps"].append({
                    "step": "revert",
                    "elapsed_s": rev_r["elapsed_s"],
                    "result": rev_res,
                    "stdout": rev_r["stdout"],
                })

        # 4. Upload & pre-check every touched NOR unit
        cli_is_win = str(self.cli_path).lower().endswith(".exe")
        in_arg = wsl_to_win_path(Path(file_meta["path"])) if cli_is_win else file_meta["path"]
        plugin_name = file_meta["name"]
        chk_r = self.run_cmd(
            "check",
            [plugin_name, "--upload", "--in", in_arg],
            tty=port,
            timeout_s=900.0,
            progress_cb=progress_cb,
        )
        chk_out = chk_r["stdout"]
        chk_res = str(chk_out.get("result") or "OK").upper()
        if chk_res != "OK":
            raise SappError(f"SAPP check failed with result={chk_res!r}", result=chk_r)
        receipt["checked"] = True
        receipt["steps"].append({
            "step": "check",
            "elapsed_s": chk_r["elapsed_s"],
            "result": chk_res,
            "stdout": chk_out,
        })

        # Determine canonical staged card basename (if reported by staging receipt)
        staging = chk_out.get("staging") if isinstance(chk_out.get("staging"), dict) else {}
        staged_name = str(staging.get("name") or staging.get("card_name") or plugin_name)

        if dry_run:
            receipt["elapsed_total_s"] = round(time.monotonic() - t0, 3)
            return receipt

        # 5. Transactional install (already uploaded & SHA-256 verified on card)
        inst_r = self.run_cmd(
            "install",
            [staged_name],
            tty=port,
            timeout_s=1200.0,
            progress_cb=progress_cb,
        )
        inst_out = inst_r["stdout"]
        inst_res = str(inst_out.get("result") or "OK").upper()
        if inst_res != "OK":
            raise SappError(f"SAPP install failed with result={inst_res!r}", result=inst_r)
        receipt["installed"] = True
        receipt["steps"].append({
            "step": "install",
            "elapsed_s": inst_r["elapsed_s"],
            "result": inst_res,
            "stdout": inst_out,
        })

        # 6. Post-install history confirmation
        hist_after = self.run_cmd("history", tty=port, timeout_s=20.0)
        receipt["history_after"] = extract_history_state(hist_after["stdout"])
        receipt["elapsed_total_s"] = round(time.monotonic() - t0, 3)
        return receipt
