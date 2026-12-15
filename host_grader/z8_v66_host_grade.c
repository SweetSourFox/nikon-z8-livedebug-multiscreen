/* SPDX-License-Identifier: GPL-3.0-only
 * Standalone Host Bit-Exact Nikon Z8 V6.6 Layer0 Preview Grader.
 *
 * Links directly against the V6.6 HalRecal C kernels (read-only):
 *   Stage 0: 3D .cube LUT in NV12 YCbCr space (4 MiB 64x64x256 direct table + 4-phase Bayer dither)
 *   Stage 1: Optical HDF / V6.6 Recalibrated RedHalation & Halation Aura (z8_hdf_live_nv12_{1024,1280}_ex)
 *   Stage 2: Dark-Weighted Negative Grain V2 (z8_fs_stage_grain_live_bake + z8_zf_grain_live_apply_tile_y)
 *
 * Usage:
 *   z8_v66_host_grade --in-nv12 IN --out-nv12 OUT --width W --height H
 *     [--cube PATH | --raw-jpegtube PATH]
 *     [--hdf-style 0..4 --hdf-level 0..3 --monochrome 0|1]
 *     [--grain-bin ZF_GRAIN.BIN --grain-intensity 0..6 --grain-size 1..3 --grain-blur 0|1 --grain-seed U64]
 *     [--raw-grain-tile TILE_128K.BIN]
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cube.h"
#include "layer0_color.h"
#include "z8_hdf.h"
#include "z8_zf_grain.h"
#include "z8_filmsim_stages.h"

#define DEFAULT_LIVE_GRAIN_SEED UINT64_C(0x46534c5600000001)

static void *alloc_aligned_zero(size_t align, size_t size)
{
    void *ptr = NULL;
    if (posix_memalign(&ptr, align, size) != 0 || !ptr) {
        return NULL;
    }
    memset(ptr, 0, size);
    return ptr;
}

static int read_file_exact(const char *path, void *dst, size_t expected)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "ERROR: cannot open %s: %s\n", path, strerror(errno));
        return -1;
    }
    size_t got = fread(dst, 1, expected, f);
    fclose(f);
    if (got != expected) {
        fprintf(stderr, "ERROR: short read on %s: got %zu expected %zu\n", path, got, expected);
        return -1;
    }
    return 0;
}

static int write_file_exact(const char *path, const void *src, size_t n)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "ERROR: cannot create %s: %s\n", path, strerror(errno));
        return -1;
    }
    size_t put = fwrite(src, 1, n, f);
    if (fclose(f) != 0 || put != n) {
        fprintf(stderr, "ERROR: write failed on %s: wrote %zu of %zu\n", path, put, n);
        return -1;
    }
    return 0;
}

static int parse_cube_file(const char *path, JpegCube *cube)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "ERROR: cannot open .cube %s: %s\n", path, strerror(errno));
        return -1;
    }
    jpeg_cube_init(cube);
    char line[CUBE_LINE + 64];
    while (fgets(line, (int)sizeof(line), f)) {
        size_t len = strlen(line);
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }
        int rc = jpeg_cube_line(cube, line);
        if (!rc) {
            fprintf(stderr, "ERROR: jpeg_cube_line failed (%d) on %s\n", rc, path);
            fclose(f);
            return -1;
        }
    }
    fclose(f);
    int frc = jpeg_cube_finish(cube);
    if (!frc) {
        fprintf(stderr, "ERROR: jpeg_cube_finish failed (%d) on %s (grid=%u count=%u)\n",
                frc, path, cube->grid, cube->count);
        return -1;
    }
    return 0;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --in-nv12 IN --out-nv12 OUT --width W --height H\n"
            "  [--cube FILE.cube | --raw-jpegtube JPEGCUBE.bin]\n"
            "  [--hdf-style 0..4 --hdf-level 0..3 --monochrome 0|1]\n"
            "  [--grain-bin ZF_GRAIN.BIN --grain-intensity 0..6 --grain-size 1..3 --grain-blur 0|1 --grain-seed U64]\n"
            "  [--raw-grain-tile TILE_128K.bin]\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *cube_path = NULL;
    const char *raw_cube_path = NULL;
    const char *grain_bin_path = NULL;
    const char *raw_grain_tile_path = NULL;

    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t hdf_style = 0;
    uint32_t hdf_level = 0;
    uint32_t monochrome = 0;
    uint32_t grain_intensity = 0;
    uint32_t grain_size = 1;
    uint32_t grain_blur = 0;
    uint64_t grain_seed = DEFAULT_LIVE_GRAIN_SEED;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--in-nv12") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out-nv12") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            width = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            height = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--cube") == 0 && i + 1 < argc) {
            cube_path = argv[++i];
        } else if (strcmp(argv[i], "--raw-jpegtube") == 0 && i + 1 < argc) {
            raw_cube_path = argv[++i];
        } else if (strcmp(argv[i], "--hdf-style") == 0 && i + 1 < argc) {
            hdf_style = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--hdf-level") == 0 && i + 1 < argc) {
            hdf_level = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--monochrome") == 0 && i + 1 < argc) {
            monochrome = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--grain-bin") == 0 && i + 1 < argc) {
            grain_bin_path = argv[++i];
        } else if (strcmp(argv[i], "--grain-intensity") == 0 && i + 1 < argc) {
            grain_intensity = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--grain-size") == 0 && i + 1 < argc) {
            grain_size = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--grain-blur") == 0 && i + 1 < argc) {
            grain_blur = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--grain-seed") == 0 && i + 1 < argc) {
            grain_seed = (uint64_t)strtoull(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--raw-grain-tile") == 0 && i + 1 < argc) {
            raw_grain_tile_path = argv[++i];
        } else {
            fprintf(stderr, "ERROR: unknown or incomplete arg: %s\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    if (!in_path || !out_path || width == 0 || height == 0 || (width & 1U) || (height & 1U)) {
        usage(argv[0]);
        return 2;
    }

    size_t y_bytes = (size_t)width * height;
    size_t uv_bytes = (size_t)width * (height / 2U);
    size_t nv12_bytes = y_bytes + uv_bytes;

    uint8_t *nv12 = (uint8_t *)alloc_aligned_zero(64, nv12_bytes);
    if (!nv12) {
        fprintf(stderr, "ERROR: OOM allocating NV12 (%zu bytes)\n", nv12_bytes);
        return 3;
    }
    if (read_file_exact(in_path, nv12, nv12_bytes) != 0) {
        free(nv12);
        return 4;
    }

    uint8_t *y_plane = nv12;
    uint8_t *uv_plane = nv12 + y_bytes;
    uint32_t stages_applied = 0;

    /* ---------------- Stage 0: 3D .cube LUT (4 MiB 64x64x256 Direct Table) ---------------- */
    if (cube_path || raw_cube_path) {
        JpegCube *cube = (JpegCube *)calloc(1, sizeof(JpegCube));
        uint32_t *table_4mib = (uint32_t *)alloc_aligned_zero(64, 64U * 64U * 256U * sizeof(uint32_t));
        uint8_t *dst_nv12 = (uint8_t *)alloc_aligned_zero(64, nv12_bytes);
        if (!cube || !table_4mib || !dst_nv12) {
            fprintf(stderr, "ERROR: OOM allocating LUT buffers\n");
            free(cube);
            free(table_4mib);
            free(dst_nv12);
            free(nv12);
            return 5;
        }

        int ok = 0;
        if (cube_path) {
            ok = (parse_cube_file(cube_path, cube) == 0);
        } else {
            ok = (read_file_exact(raw_cube_path, cube, sizeof(JpegCube)) == 0 &&
                  cube->grid >= 2U && cube->grid <= CUBE_MAX_GRID);
            if (!ok) {
                fprintf(stderr, "ERROR: invalid raw JpegCube %s (grid=%u)\n", raw_cube_path, cube->grid);
            }
        }
        if (!ok) {
            free(cube);
            free(table_4mib);
            free(dst_nv12);
            free(nv12);
            return 6;
        }

        layer0_fill_direct_4mib(cube, table_4mib, 0U, 64U);
        Layer0Frame frame;
        memset(&frame, 0, sizeof(frame));
        frame.src_y = y_plane;
        frame.src_uv = uv_plane;
        frame.dst_y = dst_nv12;
        frame.dst_uv = dst_nv12 + y_bytes;
        frame.width = width;
        frame.height = height;
        frame.src_y_stride = width;
        frame.src_uv_stride = width;
        frame.dst_y_stride = width;
        frame.dst_uv_stride = width;

        layer0_grade_nv12_planes(cube, table_4mib, &frame, 0U, height);
        memcpy(nv12, dst_nv12, nv12_bytes);
        stages_applied |= 1U;

        free(cube);
        free(table_4mib);
        free(dst_nv12);
    }

    /* ---------------- Stage 1: V6.6 Optical HDF / RedHalation / Halation Aura ---------------- */
    if (hdf_level >= 1U && hdf_level <= Z8_HDF_STRONG) {
        if (hdf_style >= Z8_HDF_STYLE_COUNT) {
            fprintf(stderr, "ERROR: invalid hdf_style %u (expected 0..%u)\n",
                    hdf_style, Z8_HDF_STYLE_COUNT - 1U);
            free(nv12);
            return 7;
        }
        void *ws = alloc_aligned_zero(64, Z8_HDF_WORKSPACE_BYTES);
        if (!ws) {
            fprintf(stderr, "ERROR: OOM allocating HDF workspace\n");
            free(nv12);
            return 8;
        }

        int hrc = Z8_HDF_E_INTERNAL;
        if (width == 1024U && (height == 680U || height == 682U)) {
            hrc = z8_hdf_live_nv12_1024_ex(y_plane, width, uv_plane, width, height,
                                           hdf_level, hdf_style, monochrome,
                                           NULL, NULL, ws, Z8_HDF_WORKSPACE_BYTES);
        } else if (width == 1280U && height >= 850U && height <= 856U) {
            hrc = z8_hdf_live_nv12_1280_ex(y_plane, width, uv_plane, width, height,
                                           hdf_level, hdf_style, monochrome,
                                           NULL, NULL, ws, Z8_HDF_WORKSPACE_BYTES);
        } else {
            /* Generic NV12 fallback (used for fast subsampled height or 64x48 evidence checks) */
            z8_hdf_job job;
            memset(&job, 0, sizeof(job));
            job.abi = Z8_HDF_ABI;
            job.level = hdf_level;
            job.count = 1U;
            job.analysis_index = 0U;
            job.shot_id = 1ULL;
            job.planes[0].y = y_plane;
            job.planes[0].c = uv_plane;
            job.planes[0].y_bytes = y_bytes;
            job.planes[0].c_bytes = uv_bytes;
            job.planes[0].width = width;
            job.planes[0].height = height;
            job.planes[0].y_stride = width;
            job.planes[0].c_stride = width;
            job.planes[0].format = Z8_HDF_YCBCR420;
            job.planes[0].shot_id = 1ULL;
            job.monochrome = monochrome;
            job.white[0] = 255U;
            job.white[1] = 255U;
            job.white[2] = 255U;
            hrc = z8_hdf_apply_styled(&job, hdf_style, NULL, ws, Z8_HDF_WORKSPACE_BYTES);
        }
        free(ws);

        if (hrc != Z8_HDF_OK && hrc != Z8_HDF_DISABLED) {
            fprintf(stderr, "ERROR: HDF/Halation failed rc=%d (w=%u h=%u style=%u level=%u)\n",
                    hrc, width, height, hdf_style, hdf_level);
            free(nv12);
            return 9;
        }
        if (hrc == Z8_HDF_OK) {
            stages_applied |= 2U;
        }
    }

    /* ---------------- Stage 2: Dark-Weighted Negative Grain V2 (Live Twisted-Torus Tile) ---------------- */
    if (grain_intensity >= 1U && (raw_grain_tile_path || grain_bin_path)) {
        int8_t *tile = (int8_t *)alloc_aligned_zero(64, Z8_ZF_LIVE_TILE_BYTES);
        if (!tile) {
            fprintf(stderr, "ERROR: OOM allocating 128 KiB grain tile\n");
            free(nv12);
            return 10;
        }

        if (raw_grain_tile_path) {
            if (read_file_exact(raw_grain_tile_path, tile, Z8_ZF_LIVE_TILE_BYTES) != 0) {
                free(tile);
                free(nv12);
                return 11;
            }
        } else {
            uint8_t *bin_buf = (uint8_t *)alloc_aligned_zero(16, Z8_ZF_GRAIN_FILE_BYTES);
            void *gws = alloc_aligned_zero(64, Z8_ZF_GRAIN_WORKSPACE_BYTES);
            if (!bin_buf || !gws) {
                fprintf(stderr, "ERROR: OOM allocating grain bake workspace\n");
                free(bin_buf);
                free(gws);
                free(tile);
                free(nv12);
                return 12;
            }
            if (read_file_exact(grain_bin_path, bin_buf, Z8_ZF_GRAIN_FILE_BYTES) != 0) {
                free(bin_buf);
                free(gws);
                free(tile);
                free(nv12);
                return 13;
            }
            z8_zf_grain_maps maps;
            memset(&maps, 0, sizeof(maps));
            int vrc = z8_zf_grain_validate_bin(bin_buf, Z8_ZF_GRAIN_FILE_BYTES, &maps);
            if (vrc != Z8_ZF_GRAIN_OK) {
                fprintf(stderr, "ERROR: z8_zf_grain_validate_bin failed rc=%d\n", vrc);
                free(bin_buf);
                free(gws);
                free(tile);
                free(nv12);
                return 14;
            }
            uint32_t eff_size = (grain_size >= 1U && grain_size <= 3U) ? grain_size : 1U;
            int brc = z8_fs_stage_grain_live_bake(grain_intensity, eff_size, grain_blur,
                                                  &maps, grain_seed,
                                                  tile, Z8_ZF_LIVE_TILE_BYTES,
                                                  gws, Z8_ZF_GRAIN_WORKSPACE_BYTES);
            free(bin_buf);
            free(gws);
            if (brc != Z8_FS_INT_OK && brc != Z8_FS_INT_BYPASS) {
                fprintf(stderr, "ERROR: z8_fs_stage_grain_live_bake failed rc=%d\n", brc);
                free(tile);
                free(nv12);
                return 15;
            }
            if (brc == Z8_FS_INT_BYPASS) {
                free(tile);
                tile = NULL;
            }
        }

        if (tile) {
            z8_zf_grain_live_apply_tile_y(y_plane, width, width, height, tile);
            stages_applied |= 4U;
            free(tile);
        }
    }

    if (write_file_exact(out_path, nv12, nv12_bytes) != 0) {
        free(nv12);
        return 16;
    }

    printf("{\"ok\":true,\"width\":%u,\"height\":%u,\"stages_applied\":%u,\"sizeof_jpegcube\":%zu}\n",
           width, height, stages_applied, sizeof(JpegCube));
    free(nv12);
    return 0;
}
