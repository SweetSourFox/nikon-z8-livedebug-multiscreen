"""Host-side Layer0 NV12 grading wrapper for Nikon Z8 LiveDebug.

Backends (selected automatically):
  1. `c-bitexact-v66` (optional local build via `host_grader/build_host_grader.sh`):
     Runs the bit-exact V6.6 HalRecal C pipeline (Stage 0 3D .cube LUT ->
     Stage 1 Optical Halation V6.6 -> Stage 2 Shadow-Weighted NegGrain V2).
  2. `python-cube-3dlut` (100% clean-room pure-Python/NumPy fallback):
     Runs out of the box on any platform with zero compiled C binaries whenever
     the active `.cube` LUT file is available locally (`--assets-root` or
     `Z8_CARD_ASSETS_ROOT`), applying exact tetrahedral 3D LUT interpolation in
     full-range BT.601 NV12 color space.
  3. `bypass-no-host-grader`:
     Gracefully returns the raw ISP NV12 surface when neither the optional C
     binary nor a local `.cube` LUT asset is configured.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
GRADER_BIN_LINUX = HERE / "bin" / "z8_v66_host_grade_linux_x64"
DEFAULT_ASSETS_ROOTS = [
    HERE / "assets",
    HERE / "card_assets",
    HERE.parent / "card_assets",
]
SIZEOF_JPEGCUBE = 217196
DEFAULT_LIVE_GRAIN_SEED = 0x46534C5600000001


def _strip_drive_prefix(cam_path: str) -> str:
    p = (cam_path or "").strip().replace("\\", "/")
    if len(p) >= 2 and p[1] == ":":
        p = p[2:]
    return p.lstrip("/")


def _to_wsl_path(p: Path) -> str:
    s = str(p.resolve())
    if sys.platform == "win32" and len(s) >= 3 and s[1] == ":":
        drive = s[0].lower()
        rest = s[2:].replace("\\", "/")
        return f"/mnt/{drive}{rest}"
    return s


def _candidate_asset_roots(assets_root: Path | None = None) -> list[Path]:
    roots: list[Path] = []
    if assets_root is not None:
        roots.append(assets_root)
    env_root = os.environ.get("Z8_CARD_ASSETS_ROOT")
    if env_root:
        roots.append(Path(env_root))
    roots.extend(DEFAULT_ASSETS_ROOTS)
    # Also scan any sibling Z8_*_Kit folders if present locally (portable, no hardcoded paths)
    try:
        for sib in sorted(HERE.parent.glob("Z8_*_Kit"), reverse=True):
            for child in sib.iterdir():
                if child.is_dir() and (child / "FENESTRA").is_dir():
                    roots.append(child)
    except Exception:
        pass
    return roots


def resolve_cube_file(active_path: str, assets_root: Path | None = None) -> Path | None:
    rel = _strip_drive_prefix(active_path)
    if not rel:
        return None
    roots = _candidate_asset_roots(assets_root=assets_root)
    fname = Path(rel).name.lower()
    for root in roots:
        if not root.exists():
            continue
        direct = root / rel
        if direct.is_file():
            return direct
        # Case-insensitive lookup under FENESTRA/LUTS or root itself
        for base in (root / "FENESTRA" / "LUTS", root):
            if base.is_dir():
                for cand in base.rglob("*.cube"):
                    if cand.name.lower() == fname:
                        return cand
    return None


def resolve_grain_bin(assets_root: Path | None = None) -> Path | None:
    for root in _candidate_asset_roots(assets_root=assets_root):
        cand = root / "FENESTRA" / "ZF_GRAIN.BIN"
        if cand.is_file() and cand.stat().st_size == 27588:
            return cand
        cand2 = root / "ZF_GRAIN.BIN"
        if cand2.is_file() and cand2.stat().st_size == 27588:
            return cand2
    return None


def should_grade_layer0(snap: dict[str, Any]) -> dict[str, Any]:
    """Determine whether the live camera display currently shows Layer0 graded LiveView."""
    l0 = snap.get("layer0") or {}
    lc = snap.get("lut_core") or {}
    fs = (snap.get("filmsim") or {}).get("cfg") or {}

    lut_on = bool(lc.get("active")) and bool(lc.get("active_path"))
    wysiwyg = bool(fs.get("wysiwyg_preview", 0))
    hdf_style = int(fs.get("hdf_style", 0))
    hdf_level = int(fs.get("hdf_level", 0)) if wysiwyg else 0
    grain_int = int(fs.get("zf_intensity", 0)) if wysiwyg else 0
    grain_size = int(fs.get("zf_size", 1)) or 1
    grain_blur = int(fs.get("zf_blur_mode", 0))
    disp_sub = int(l0.get("disp_substituted", 0))

    active = (disp_sub > 0) or lut_on or (hdf_level > 0) or (grain_int > 0)
    return {
        "active": bool(active),
        "disp_substituted": disp_sub,
        "lut_active": lut_on,
        "lut_path": str(lc.get("active_path") or ""),
        "wysiwyg_preview": wysiwyg,
        "hdf_style": hdf_style,
        "hdf_style_name": fs.get("hdf_style_name", "Standard"),
        "hdf_level": hdf_level,
        "grain_intensity": grain_int,
        "grain_size": grain_size,
        "grain_blur": grain_blur,
    }


def _parse_cube_3dlut_python(cube_path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Clean-room Adobe .cube 3D LUT parser returning (lut[B, G, R, 3], domain_min, domain_max)."""
    size = 0
    dmin = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    dmax = np.array([1.0, 1.0, 1.0], dtype=np.float32)
    rows: list[tuple[float, float, float]] = []

    with cube_path.open("r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == "LUT_3D_SIZE" and len(parts) >= 2:
                size = int(parts[1])
            elif key == "DOMAIN_MIN" and len(parts) >= 4:
                dmin = np.array([float(parts[1]), float(parts[2]), float(parts[3])], dtype=np.float32)
            elif key == "DOMAIN_MAX" and len(parts) >= 4:
                dmax = np.array([float(parts[1]), float(parts[2]), float(parts[3])], dtype=np.float32)
            elif key in ("TITLE", "LUT_1D_SIZE", "LUT_1D_INPUT_RANGE", "LUT_3D_INPUT_RANGE"):
                continue
            elif len(parts) >= 3:
                try:
                    rows.append((float(parts[0]), float(parts[1]), float(parts[2])))
                except ValueError:
                    continue

    if size < 2 or len(rows) != size * size * size:
        raise ValueError(
            f"Invalid 3D .cube LUT {cube_path}: size={size}, entries={len(rows)} (expected {size**3})"
        )
    # Adobe .cube ordering: R varies fastest, then G, then B -> index [b, g, r, c]
    table = np.asarray(rows, dtype=np.float32).reshape((size, size, size, 3))
    return table, dmin, dmax


def _apply_3dlut_tetrahedral(
    rgb01: np.ndarray,
    table: np.ndarray,
    dmin: np.ndarray,
    dmax: np.ndarray,
) -> np.ndarray:
    """Vectorized clean-room tetrahedral 3D LUT interpolation on float32 RGB in [0, 1]."""
    n = table.shape[0]
    span = np.where((dmax - dmin) > 1e-8, dmax - dmin, 1.0)
    scaled = np.clip((rgb01 - dmin) / span, 0.0, 1.0) * float(n - 1)

    r = scaled[..., 0]
    g = scaled[..., 1]
    b = scaled[..., 2]

    r0 = np.floor(r).astype(np.int32)
    g0 = np.floor(g).astype(np.int32)
    b0 = np.floor(b).astype(np.int32)
    r1 = np.minimum(r0 + 1, n - 1)
    g1 = np.minimum(g0 + 1, n - 1)
    b1 = np.minimum(b0 + 1, n - 1)

    fr = (r - r0)[..., None]
    fg = (g - g0)[..., None]
    fb = (b - b0)[..., None]

    c000 = table[b0, g0, r0]
    c111 = table[b1, g1, r1]
    c100 = table[b0, g0, r1]
    c010 = table[b0, g1, r0]
    c001 = table[b1, g0, r0]
    c110 = table[b0, g1, r1]
    c101 = table[b1, g0, r1]
    c011 = table[b1, g1, r0]

    fr_ge_fg = fr >= fg
    fg_ge_fb = fg >= fb
    fr_ge_fb = fr >= fb

    m1 = fr_ge_fg & fg_ge_fb                 # fr >= fg >= fb
    m2 = fr_ge_fg & (~fg_ge_fb) & fr_ge_fb   # fr >= fb > fg
    m3 = fr_ge_fg & (~fr_ge_fb)              # fb > fr >= fg
    m4 = (~fr_ge_fg) & fr_ge_fb              # fg > fr >= fb
    m5 = (~fr_ge_fg) & (~fr_ge_fb) & fg_ge_fb  # fg >= fb > fr
    m6 = (~fr_ge_fg) & (~fg_ge_fb)           # fb > fg > fr

    out = np.zeros_like(c000)
    out += np.where(m1, (1.0 - fr) * c000 + (fr - fg) * c100 + (fg - fb) * c110 + fb * c111, 0.0)
    out += np.where(m2, (1.0 - fr) * c000 + (fr - fb) * c100 + (fb - fg) * c101 + fg * c111, 0.0)
    out += np.where(m3, (1.0 - fb) * c000 + (fb - fr) * c001 + (fr - fg) * c101 + fg * c111, 0.0)
    out += np.where(m4, (1.0 - fg) * c000 + (fg - fr) * c010 + (fr - fb) * c110 + fb * c111, 0.0)
    out += np.where(m5, (1.0 - fg) * c000 + (fg - fb) * c010 + (fb - fr) * c011 + fr * c111, 0.0)
    out += np.where(m6, (1.0 - fb) * c000 + (fb - fg) * c001 + (fg - fr) * c011 + fr * c111, 0.0)
    return np.clip(out, 0.0, 1.0)


def _grade_nv12_python_cube_fallback(
    nv12_bytes: bytes,
    width: int,
    height: int,
    cube_path: Path,
) -> bytes:
    """Clean-room pure-Python/NumPy NV12 -> tetrahedral .cube 3D LUT -> NV12 grader."""
    y_bytes = width * height
    y = np.frombuffer(nv12_bytes[:y_bytes], dtype=np.uint8).reshape(height, width).astype(np.float32)
    uv = (
        np.frombuffer(nv12_bytes[y_bytes:], dtype=np.uint8)
        .reshape(height // 2, width // 2, 2)
        .astype(np.float32)
        - 128.0
    )
    cb = np.repeat(np.repeat(uv[:, :, 0], 2, axis=0), 2, axis=1)
    cr = np.repeat(np.repeat(uv[:, :, 1], 2, axis=0), 2, axis=1)

    r = np.clip((y + 1.402 * cr) / 255.0, 0.0, 1.0)
    g = np.clip((y - 0.344136 * cb - 0.714136 * cr) / 255.0, 0.0, 1.0)
    b = np.clip((y + 1.772 * cb) / 255.0, 0.0, 1.0)
    rgb = np.stack([r, g, b], axis=-1)

    table, dmin, dmax = _parse_cube_3dlut_python(cube_path)
    graded = _apply_3dlut_tetrahedral(rgb, table, dmin, dmax) * 255.0

    gr = graded[:, :, 0]
    gg = graded[:, :, 1]
    gb = graded[:, :, 2]

    out_y = np.clip(np.rint(0.299 * gr + 0.587 * gg + 0.114 * gb), 0, 255).astype(np.uint8)
    r2 = gr.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
    g2 = gg.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
    b2 = gb.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
    out_cb = np.clip(np.rint(128.0 - 0.168736 * r2 - 0.331264 * g2 + 0.5 * b2), 0, 255).astype(np.uint8)
    out_cr = np.clip(np.rint(128.0 + 0.5 * r2 - 0.418688 * g2 - 0.081312 * b2), 0, 255).astype(np.uint8)
    out_uv = np.stack([out_cb, out_cr], axis=-1)
    return out_y.tobytes() + out_uv.tobytes()


def grade_nv12_v66(
    nv12_bytes: bytes,
    width: int,
    height: int,
    grade_cfg: dict[str, Any],
    *,
    rm: Any = None,
    lut_core_ptr: int = 0,
    assets_root: Path | None = None,
) -> tuple[bytes, dict[str, Any]]:
    """Run host-side Layer0 NV12 grading (bit-exact C V6.6 when compiled, else clean-room Python .cube)."""
    expected = width * height + width * (height // 2)
    if len(nv12_bytes) != expected:
        raise ValueError(f"NV12 size mismatch: got {len(nv12_bytes)} expected {expected}")

    meta: dict[str, Any] = {
        "backend": "c-bitexact-v66",
        "width": width,
        "height": height,
        "stages_applied": 0,
        "lut_source": None,
        "grain_source": None,
        "elapsed_ms": 0.0,
    }

    if not grade_cfg.get("active"):
        meta["backend"] = "bypass-inactive"
        return nv12_bytes, meta

    cube_file: Path | None = None
    raw_cube_bytes: bytes | None = None
    if grade_cfg.get("lut_active"):
        cube_file = resolve_cube_file(grade_cfg.get("lut_path", ""), assets_root=assets_root)
        if cube_file is not None:
            meta["lut_source"] = f"file:{cube_file}"
        elif rm is not None and lut_core_ptr and GRADER_BIN_LINUX.is_file():
            # Fallback: dump live JpegCube struct directly from LutCoreCtx->active_cube (+24) in DRAM
            raw_ptr = rm.u64(lut_core_ptr + 24)
            if 0xE00000000 <= raw_ptr < 0xE40000000:
                raw_ptr -= 0x400000000
            if 0xA00000000 <= raw_ptr and raw_ptr + SIZEOF_JPEGCUBE <= 0xA40000000:
                raw_cube_bytes = rm.read(raw_ptr, SIZEOF_JPEGCUBE)
                meta["lut_source"] = f"dram:{hex(raw_ptr)}"

    grain_file: Path | None = None
    if int(grade_cfg.get("grain_intensity", 0)) > 0:
        grain_file = resolve_grain_bin(assets_root=assets_root)
        if grain_file is not None:
            meta["grain_source"] = str(grain_file)

    # Pure-Python clean-room fallback when optional C host grader binary is not built locally
    if not GRADER_BIN_LINUX.is_file():
        if cube_file is not None:
            t0 = time.perf_counter()
            graded = _grade_nv12_python_cube_fallback(nv12_bytes, width, height, cube_file)
            meta["backend"] = "python-cube-3dlut"
            meta["stages_applied"] = 1
            meta["elapsed_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)
            meta["note"] = (
                "Pure-Python .cube 3D LUT fallback (run host_grader/build_host_grader.sh "
                "against SweetSourFox/fenestra-z8 for bit-exact C Halation V6.6 + NegGrain V2)"
            )
            return graded, meta
        meta["backend"] = "bypass-no-host-grader"
        meta["note"] = (
            "Optional C grader binary not built and no local .cube file found; "
            "pass --assets-root / Z8_CARD_ASSETS_ROOT for pure-Python 3D LUT grading "
            "or run host_grader/build_host_grader.sh for full bit-exact V6.6 grading."
        )
        return nv12_bytes, meta

    with tempfile.TemporaryDirectory(prefix="z8_v66_grade_") as td:
        td_path = Path(td)
        in_p = td_path / "in.nv12"
        out_p = td_path / "out.nv12"
        in_p.write_bytes(nv12_bytes)

        bin_arg = _to_wsl_path(GRADER_BIN_LINUX)
        cmd_args = [
            bin_arg,
            "--in-nv12", _to_wsl_path(in_p),
            "--out-nv12", _to_wsl_path(out_p),
            "--width", str(width),
            "--height", str(height),
        ]
        if cube_file is not None:
            cmd_args.extend(["--cube", _to_wsl_path(cube_file)])
        elif raw_cube_bytes is not None:
            raw_cube_p = td_path / "active_cube.bin"
            raw_cube_p.write_bytes(raw_cube_bytes)
            cmd_args.extend(["--raw-jpegtube", _to_wsl_path(raw_cube_p)])

        hdf_lvl = int(grade_cfg.get("hdf_level", 0))
        if 1 <= hdf_lvl <= 3:
            cmd_args.extend([
                "--hdf-style", str(int(grade_cfg.get("hdf_style", 0))),
                "--hdf-level", str(hdf_lvl),
            ])

        g_int = int(grade_cfg.get("grain_intensity", 0))
        if g_int > 0 and grain_file is not None:
            cmd_args.extend([
                "--grain-bin", _to_wsl_path(grain_file),
                "--grain-intensity", str(g_int),
                "--grain-size", str(int(grade_cfg.get("grain_size", 1))),
                "--grain-blur", str(int(grade_cfg.get("grain_blur", 0))),
                "--grain-seed", str(DEFAULT_LIVE_GRAIN_SEED),
            ])

        if sys.platform == "win32":
            full_cmd = ["wsl.exe", "--"] + cmd_args
        else:
            full_cmd = cmd_args

        t0 = time.perf_counter()
        cp = subprocess.run(
            full_cmd,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            check=False,
        )
        meta["elapsed_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)
        if cp.returncode != 0:
            raise RuntimeError(
                f"z8_v66_host_grade failed (rc={cp.returncode}): {cp.stderr.strip() or cp.stdout.strip()}"
            )
        try:
            res = json.loads(cp.stdout.strip().splitlines()[-1])
            meta["stages_applied"] = int(res.get("stages_applied", 0))
        except Exception:
            pass
        graded = out_p.read_bytes()

    return graded, meta


def sample_evidence_grid_rgb(nv12_bytes: bytes, width: int, height: int) -> np.ndarray:
    """Sample a 64x48 RGB thumbnail matching Layer0Evidence's 32x24 2x2-quad grid."""
    y_bytes = width * height
    y = np.frombuffer(nv12_bytes[:y_bytes], dtype=np.uint8).reshape(height, width)
    uv = np.frombuffer(nv12_bytes[y_bytes:], dtype=np.uint8).reshape(height // 2, width // 2, 2)

    cols, rows = 32, 24
    out = np.zeros((rows * 2, cols * 2, 3), dtype=np.uint8)
    for r in range(rows):
        cy = min(height // 2 - 1, (r * (height // 2)) // rows)
        y0 = cy * 2
        y1 = min(height - 1, y0 + 1)
        for c in range(cols):
            cx = min(width // 2 - 1, (c * (width // 2)) // cols)
            x0 = cx * 2
            x1 = min(width - 1, x0 + 1)
            cb = int(uv[cy, cx, 0]) - 128
            cr = int(uv[cy, cx, 1]) - 128
            dr = (359 * cr + 128) >> 8
            dg = -((88 * cb + 183 * cr + 128) >> 8)
            db = (454 * cb + 128) >> 8
            for dy, sy in ((0, y0), (1, y1)):
                for dx, sx in ((0, x0), (1, x1)):
                    yv = int(y[sy, sx])
                    out[r * 2 + dy, c * 2 + dx, 0] = max(0, min(255, yv + dr))
                    out[r * 2 + dy, c * 2 + dx, 1] = max(0, min(255, yv + dg))
                    out[r * 2 + dy, c * 2 + dx, 2] = max(0, min(255, yv + db))
    return out
