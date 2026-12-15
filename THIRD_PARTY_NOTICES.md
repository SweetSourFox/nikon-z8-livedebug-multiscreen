# Third-Party Notices & Open-Source Attributions

This repository (`SweetSourFox/nikon-z8-livedebug-multiscreen`) is primarily
licensed under **CC BY-NC-SA 4.0** with **Commercial Photography, Filmmaking &
Camera Diagnostic Permission (`EXCEPTIONS.md`)**, synchronized with our
companion projects [`SweetSourFox/fenestra-z8`](https://github.com/SweetSourFox/fenestra-z8)
and [`SweetSourFox/open-camera-color-studio`](https://github.com/SweetSourFox/open-camera-color-studio).

It contains **zero** proprietary Nikon firmware binaries, **zero** camera ROM
dumps, **zero** encryption keys, **zero** copyrighted Nikon fonts, and **zero**
precompiled GPL binaries.

---

## 1. Upstream `FXP2` PTP Transport & Z8 C3.11 Research Foundation (`CC BY-NC-SA 4.0 + EXCEPTIONS.md`)

- **`WonderLantern/Fenestra`**  
  <https://github.com/WonderLantern/Fenestra>  
  Upstream project establishing the read-only `FXP2` (`0x95e0`–`0x95e3`) USB PTP
  diagnostic protocol, host transport architecture (`ptp_*.py`), and the
  `CC BY-NC-SA 4.0 + EXCEPTIONS.md` licensing model.
- **`YCX81/fenestra-z8`**  
  <https://github.com/YCX81/fenestra-z8>  
  Nikon Z8 C3.11 research adaptation, Pure EL1 `FXP2` contract (`ptp_contract.py`),
  Windows WPD / PyUSB host transport modules, and EXPEED 7 memory map
  discoveries that enabled safe, 100% read-only physical Z8 diagnostics.
- **`SweetSourFox/fenestra-z8`**  
  <https://github.com/SweetSourFox/fenestra-z8>  
  Companion firmware fork (`V6.6 HalRecal`, `Build ID 0x567ed61`) providing
  real-time in-camera optical Halation V6 (`Halation Real` / `Halation Aura`),
  Shadow-Weighted Negative Film Grain V2, and `Layer0` live-view telemetry
  verified on physical Nikon Z8 hardware.

## 2. Public Hardware Architecture References (ZERO Source Code Copied)

- **`WonderLantern/z8-qemu`** & **`YCX81/z8-qemu`** (including **RdWing**'s hardware documentation)  
  <https://github.com/WonderLantern/z8-qemu>  
  <https://github.com/YCX81/z8-qemu>  
  Referenced purely for public hardware protocol documentation:
  - `engine1548` display compositor color math (`YYUV` `[Y0, Y1, U, V]` Q6 3×3
    matrix + full-range BT.601 NV12 + 8-bit Alpha blend).
  - External `EX 03.00` STM32 Cortex-M sub-MCU SPI2 Top Control Panel protocol
    (`144×168` Sharp Memory-in-Pixel panel, `168` gate rows × `18 B/row` =
    `3,024 B`, mounted rotated `+90°` CW as `168×144` landscape).
  - **Strict Clean-Room Boundary**: Zero GPL-2.0 QEMU source files are copied
    into this repository.

- **Official Nikon Z 8 Online Reference Guide (Public Technical Documentation)**  
  Referenced for visual layout verification of the Top Control Panel 14-zone
  white-on-black format (`the_control_panel_10.html` / `camera_displays_376.html`),
  confirming exact `2.000×` integer scaling (`336×288` manual diagram = `2×` of
  the `168×144` physical dot matrix).

## 3. Separately Licensed Optional Source Files (`GPL-3.0-only`)

- **`host_grader/z8_v66_host_grade.c`** and **`host_grader/build_host_grader.sh`**  
  Explicitly marked `SPDX-License-Identifier: GPL-3.0-only` (outside the
  `CC BY-NC-SA 4.0 + EXCEPTIONS.md` terms). They exist solely as an optional
  source-only local build wrapper for developers who also clone
  `SweetSourFox/fenestra-z8` and wish to compile a local host binary linking
  against `cube.c`, `layer0_color.c`, `z8_hdf.c`, and `z8_zf_grain.c` for
  bit-exact Stage 0 + Stage 1 + Stage 2 grading.
  - **No compiled binary is distributed in this repository.**
  - Without compiling `host_grader/`, `z8_screen_grade.py` operates cleanly
    using its built-in clean-room pure-Python/NumPy tetrahedral `.cube` 3D LUT
    interpolator.

## 4. Python Runtime Dependencies

- **NumPy** — BSD-3-Clause License (<https://numpy.org/>)
- **Pillow (PIL Fork)** — MIT-CMU / HPND License (<https://python-pillow.org/>)
- **PyUSB** — BSD-3-Clause License (<https://github.com/pyusb/pyusb>)
- **comtypes** (Windows WPD bridge only) — MIT License (<https://github.com/enthought/comtypes>)
- **Adobe Cube LUT Specification 1.0** — Open 3D LUT text format standard.
