#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
# Optional local build script for the bit-exact V6.6 HalRecal C host grader.
# Links against a local checkout of https://github.com/SweetSourFox/fenestra-z8.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_BIN="${KIT_DIR}/bin/z8_v66_host_grade_linux_x64"

FENESTRA_ROOT="${FENESTRA_Z8_ROOT:-}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --fenestra-root)
            FENESTRA_ROOT="${2:-}"
            shift 2
            ;;
        -h|--help)
            cat <<'EOF'
Usage: ./host_grader/build_host_grader.sh [--fenestra-root <PATH_TO_FENESTRA_Z8>]

Builds the optional bit-exact V6.6 host NV12 grader (bin/z8_v66_host_grade_linux_x64)
against a local checkout of https://github.com/SweetSourFox/fenestra-z8.
You can also set FENESTRA_Z8_ROOT=<PATH_TO_FENESTRA_Z8>.

Without this optional C build, z8_screen_grade.py automatically falls back to its
clean-room pure-Python/NumPy tetrahedral .cube 3D LUT grader.
EOF
            exit 0
            ;;
        *)
            echo "ERROR: Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

REL_WORK="research/z8-live/build-tools/livediag/feat-onemov/v71r7-nofenestra/work"
FW_WORK=""

resolve_work_dir() {
    local cand="$1"
    if [[ -d "${cand}/lut_core" && -d "${cand}/filmsim/src" ]]; then
        FW_WORK="${cand}"
        return 0
    fi
    if [[ -d "${cand}/${REL_WORK}/lut_core" && -d "${cand}/${REL_WORK}/filmsim/src" ]]; then
        FW_WORK="${cand}/${REL_WORK}"
        return 0
    fi
    return 1
}

if [[ -n "${FENESTRA_ROOT}" ]]; then
    resolve_work_dir "${FENESTRA_ROOT}" || true
else
    for probe in \
        "${KIT_DIR}/../fenestra-z8" \
        "${KIT_DIR}/../../fenestra-z8" \
        "${PWD}/fenestra-z8"
    do
        if resolve_work_dir "${probe}"; then
            break
        fi
    done
fi

if [[ -z "${FW_WORK}" ]]; then
    echo "ERROR: Could not locate SweetSourFox/fenestra-z8 sources (${REL_WORK})." >&2
    echo "Clone https://github.com/SweetSourFox/fenestra-z8 and re-run with:" >&2
    echo "  ./host_grader/build_host_grader.sh --fenestra-root /path/to/fenestra-z8" >&2
    exit 1
fi

LUT_DIR="${FW_WORK}/lut_core"
FS_DIR="${FW_WORK}/filmsim/src"

mkdir -p "${KIT_DIR}/bin"

HOST_CC="${Z8_HOST_CC:-gcc}"
echo "Building ${OUT_BIN} with ${HOST_CC} against V6.6 HalRecal C kernels (${FW_WORK})..."
"${HOST_CC}" -std=c11 -O3 -Wall -Wextra \
    -Wno-misleading-indentation -Wno-maybe-uninitialized \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -DFILMSIM_HOST_TEST=1 \
    -DV71R7_HOST_TEST=1 \
    "-I${LUT_DIR}" \
    "-I${FS_DIR}/include" \
    "-I${FS_DIR}/hdf" \
    "-I${FS_DIR}/zf_grain" \
    "-I${FS_DIR}/pipeline" \
    "${SCRIPT_DIR}/z8_v66_host_grade.c" \
    "${LUT_DIR}/cube.c" \
    "${LUT_DIR}/cube_frame.c" \
    "${LUT_DIR}/layer0_color.c" \
    "${LUT_DIR}/layer0_color_neon.c" \
    "${FS_DIR}/hdf/z8_hdf.c" \
    "${FS_DIR}/hdf/z8_hdf_kernels.c" \
    "${FS_DIR}/zf_grain/z8_zf_grain.c" \
    "${FS_DIR}/zf_grain/z8_zf_grain_kernels.c" \
    "${FS_DIR}/pipeline/z8_filmsim_stage_grain.c" \
    -o "${OUT_BIN}"

ls -lh "${OUT_BIN}"
echo "BUILD PASS: ${OUT_BIN}"
