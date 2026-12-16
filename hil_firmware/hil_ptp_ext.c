/* SPDX-License-Identifier: MIT
 * Nikon Z8 C3.11 Mode 2 HIL Test Extension Clean-Room Responder.
 *
 * Strictly scalar (-mgeneral-regs-only -mno-outline-atomics), 0 .data/.bss,
 * 0 FP/SIMD, 0 Q-spills. Host-testable with -DHIL_HOST_TEST.
 */
#include "hil_ptp_ext.h"

#define RAM_LO           UINT64_C(0xA00000000)
#define RAM_HI           UINT64_C(0xA40000000)
#define ALIAS_LO         UINT64_C(0xE00000000)
#define ALIAS_HI         UINT64_C(0xE40000000)
#define ALIAS_DELTA      UINT64_C(0x400000000)

#define VA_BUILD_ID      UINT64_C(0x401FE060)
#define VA_PANEL_L0      UINT64_C(0xA02810470)
#define VA_XM6_STATE     UINT64_C(0xA02E7E734)
#define VA_XM6_LOADED    UINT64_C(0xA02E803E8)
#define VA_XM6_FAULT     UINT64_C(0xA02E803EE)
#define VA_MENU_STACK    UINT64_C(0xA032B5160)
#define VA_ERR_HIST      UINT64_C(0xA03E04F44)
#define VA_PER_CPU_TBL   UINT64_C(0xA04983220)
#define VA_MUTEX_COUNT   UINT64_C(0xA02AAAB10)
#define VA_MUTEX_TABLE   UINT64_C(0xA049B3218)
#define VA_MTX_PC_OBJ    UINT64_C(0xA047027C0)
#define VA_MTX_HS_OBJ    UINT64_C(0xA047E55C8)
#define VA_EXC_FRAME_TBL UINT64_C(0xA04B6FB50)
#define VA_GLOBAL_SPIN   UINT64_C(0xA04B70510)
#define VA_ANCHOR        UINT64_C(0xA11640000)
#define VA_IO_GATE       UINT64_C(0xA11640040)
#define VA_NEON_SENT     UINT64_C(0xA11640080)
#define VA_FLIGHT_RING   UINT64_C(0xA11641000)
#define VA_FLIGHT_HEAD   UINT64_C(0xA11641800)
#define VA_HEARTBEATS    UINT64_C(0xA11641808)
#define VA_WATCHDOG      UINT64_C(0xA11641908)
#define VA_STANDBY_Q     UINT64_C(0xA1171B050)
#define VA_REG_ROOT      UINT64_C(0xA1171B080)
#define VA_NF_CTRL       UINT64_C(0xA1171B090)
#define VA_SQ_STATE      UINT64_C(0xA1171B800)

#define MAGIC_NF_CTRL    UINT32_C(0x31464E5A) /* ZNF1 */
#define MAGIC_EXT_UI     UINT32_C(0x3155464E) /* NFU1 */
#define MAGIC_ANCHOR     UINT32_C(0x56373137) /* V717 */
#define MAGIC_FXREG      UINT32_C(0x47525846) /* FXRG */
#define MAGIC_UI         UINT32_C(0x4C50554B) /* LPUK */
#define MAGIC_LIVERT     UINT32_C(0x4C415231) /* LAR1 */
#define MAGIC_LAYER0     UINT32_C(0x4C305637) /* L0V7 */
#define MAGIC_LUTCORE    UINT32_C(0x4C555437) /* LUT7 */
#define MAGIC_FILMSIM    UINT32_C(0x46535231) /* FSR1 */
#define MAGIC_SQ         UINT32_C(0x3151535A) /* ZSQ1 */

#define NF_OK            0u
#define NF_ARG           1u
#define NF_UNSUP         5u

static void hil_zero(void *dst, uint32_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (uint32_t i = 0u; i < n; ++i) p[i] = 0u;
}

static void hil_copy(void *dst, const void *src, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (uint32_t i = 0u; i < n; ++i) d[i] = s[i];
}

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

static uint64_t rd64(const uint8_t *p) {
    return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4u) << 32u);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8u);
    p[2] = (uint8_t)(v >> 16u);
    p[3] = (uint8_t)(v >> 24u);
}

static uint64_t norm_dram(uint64_t addr, uint32_t size) {
    if (addr >= ALIAS_LO && addr < ALIAS_HI) addr -= ALIAS_DELTA;
    if (addr < RAM_LO || size > (uint32_t)(RAM_HI - RAM_LO) || addr > RAM_HI - size) return 0u;
    return addr;
}

#ifdef HIL_HOST_TEST
static HilHostHooks g_hooks;
void hil_host_set_hooks(const HilHostHooks *hooks) {
    if (hooks) g_hooks = *hooks;
    else hil_zero(&g_hooks, sizeof(g_hooks));
}

static HilRuntimeState *hil_state_ptr(void) { return g_hooks.state; }
static uint64_t hil_cntpct(void) { return g_hooks.read_cntpct ? g_hooks.read_cntpct() : 0u; }
static uint32_t hil_cntfrq(void) { return g_hooks.read_cntfrq ? g_hooks.read_cntfrq() : 24000000u; }
static uint32_t hil_el_daif(void) { return 0x4u; }

static int safe_read(uint64_t addr, void *dst, uint32_t len) {
    if (!g_hooks.read_mem) return 0;
    return g_hooks.read_mem(addr, dst, len);
}
#else
/* Bare-metal Z8 C3.11 + dynamic ext_cfg_* linker bindings (resolved via hil.ld) */
#define FN(a, t) ((t)(uintptr_t)UINT64_C(a))
#define ROM_CARD_OPEN    FN(0x402DD4F8, int32_t  (*)(const char *, uint32_t, uint32_t))
#define ROM_CARD_CLOSE   FN(0x402DD558, uint32_t (*)(int32_t))
#define ROM_CARD_READ    FN(0x402DD6C8, uint32_t (*)(int32_t, void *, uint32_t, uint32_t *))

extern void ext_cfg_snapshot(void *out);
extern void ext_cfg_apply_live(uint8_t req, uint8_t mute, uint8_t pb_key);
extern void ext_cfg_apply_live_storage(uint8_t storage_target);
extern void ext_cfg_apply_filmsim(const void *cfg);
extern void ext_cfg_apply_lut(uint8_t master_on, uint8_t preview_on, uint8_t still_on, uint8_t live_on);
extern void ext_cfg_clear_lut(void);
extern void ext_cfg_reset_lut_preview(void);
extern void ext_cfg_apply_portrait(uint32_t on);
extern void ext_cfg_apply_sq_master(uint32_t master_on);
extern void ext_cfg_apply_sq_mode_mute(uint32_t mode, uint32_t mute_on);
extern void ext_cfg_apply_c64_limit(uint32_t limit);
extern void ext_cfg_apply_pref_drive(uint32_t pref_drive);
extern void ext_cfg_request_action(uint32_t act_bit);

static HilRuntimeState *hil_state_ptr(void) {
    return (HilRuntimeState *)(uintptr_t)HIL_STATE_VA;
}

static uint64_t hil_cntpct(void) {
    uint64_t t = 0u;
    __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(t));
    return t;
}

static uint32_t hil_cntfrq(void) {
    uint64_t f = 0u;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f ? (uint32_t)f : 24000000u;
}

static uint32_t hil_el_daif(void) {
    uint64_t el = 0u, daif = 0u;
    __asm__ volatile("mrs %0, CurrentEL; mrs %1, daif" : "=r"(el), "=r"(daif));
    return (uint32_t)((el & 0xFFFFu) | ((daif & 0xFFFFu) << 16u));
}

static int safe_read(uint64_t addr, void *dst, uint32_t len) {
    uint64_t raw = norm_dram(addr, len);
    if (!raw) {
        if (addr >= UINT64_C(0x40000000) && len <= UINT32_C(0x10000000) &&
            addr <= UINT64_C(0x50000000) - len) {
            raw = addr;
        } else {
            return 0;
        }
    }
    const volatile uint8_t *s = (const volatile uint8_t *)(uintptr_t)raw;
    uint8_t *d = (uint8_t *)dst;
    for (uint32_t i = 0u; i < len; ++i) d[i] = s[i];
    return 1;
}
#endif

static uint16_t safe_u16(uint64_t addr) {
    uint8_t b[2];
    return safe_read(addr, b, 2u) ? rd16(b) : 0u;
}

static uint32_t safe_u32(uint64_t addr) {
    uint8_t b[4];
    return safe_read(addr, b, 4u) ? rd32(b) : 0u;
}

static uint64_t safe_u64(uint64_t addr) {
    uint8_t b[8];
    return safe_read(addr, b, 8u) ? rd64(b) : 0u;
}

static uint32_t read_mutex_owner_lo(uint64_t obj_va, uint32_t mtx_cnt) {
    uint32_t id = safe_u32(obj_va);
    if (id == 0u || id > mtx_cnt) return 0u;
    uint64_t owner = safe_u64(VA_MUTEX_TABLE + (uint64_t)(id - 1u) * 0x28u + 0x18u);
    return (uint32_t)(owner & 0xFFFFFFFFu);
}

static uint32_t handle_fast_diag(const uint8_t *in, uint32_t in_bytes,
                                 uint8_t *out, uint32_t *out_bytes) {
    if (in_bytes < 16u || *out_bytes < HIL_FAST_DIAG_BYTES) {
        *out_bytes = 0u;
        return NF_ARG;
    }
    uint64_t since_flight = rd64(in + 0u);
    uint32_t since_stream = rd32(in + 8u);

    HilFastDiagResp *r = (HilFastDiagResp *)out;
    hil_zero(r, HIL_FAST_DIAG_BYTES);
    r->magic           = HIL_FAST_DIAG_MAGIC;
    r->schema          = HIL_FAST_DIAG_SCHEMA;
    r->cntpct_el0      = hil_cntpct();
    r->cntfrq_el0      = hil_cntfrq();
    r->el_daif         = hil_el_daif();
    r->standby_quiesce = safe_u32(VA_STANDBY_Q);
    r->panel_bank_l0   = safe_u32(VA_PANEL_L0);
    r->global_spinlock = safe_u32(VA_GLOBAL_SPIN);
    r->build_id        = safe_u32(VA_BUILD_ID);

    uint32_t mtx_cnt = safe_u32(VA_MUTEX_COUNT);
    if (mtx_cnt > 0u && mtx_cnt <= 65536u) {
        r->mtx_pc_owner_lo = read_mutex_owner_lo(VA_MTX_PC_OBJ, mtx_cnt);
        r->mtx_hs_owner_lo = read_mutex_owner_lo(VA_MTX_HS_OBJ, mtx_cnt);
    }

    /* Active MENU_STACK top (matches Nikon Z8 C3.11 layout: +0 stride, +8 depth, +16 data_ptr) */
    uint64_t stk_va = norm_dram(safe_u64(VA_MENU_STACK), 24u);
    if (stk_va) {
        uint8_t sb[24];
        if (safe_read(stk_va, sb, 24u)) {
            uint32_t stride = rd32(sb + 0u);
            uint32_t depth  = rd32(sb + 8u);
            uint64_t arr    = norm_dram(rd64(sb + 16u), 8u);
            r->menu_depth = (uint8_t)(depth > 255u ? 255u : depth);
            if (stride >= 8u && stride <= 256u && depth > 0u && depth <= 32u && arr) {
                uint64_t pg = norm_dram(safe_u64(arr + (uint64_t)(depth - 1u) * (uint64_t)stride), 0x60u);
                if (pg) {
                    uint8_t pb[0x60];
                    if (safe_read(pg, pb, 0x60u)) {
                        r->menu_page_id  = (uint16_t)(rd32(pb + 0x00u) >> 16u);
                        r->menu_selected = (uint16_t)(rd16(pb + 0x32u) + rd16(pb + 0x58u));
                        uint64_t desc = rd64(pb + 0x50u);
                        if (desc) {
                            r->menu_count = safe_u16(desc + 0x20u);
                        }
                    }
                }
            }
        }
    }

    /* HilRuntimeState: key inject active + latched panic record */
    HilRuntimeState *hs = hil_state_ptr();
    if (hs) {
        uint64_t exp = __atomic_load_n(&hs->key_expire_tick, __ATOMIC_ACQUIRE);
        r->key_inject_active = (exp != 0u && r->cntpct_el0 < exp) ? 1u : 0u;
        if (__atomic_load_n(&hs->panic.magic, __ATOMIC_ACQUIRE) == HIL_PANIC_MAGIC) {
            hil_copy(&r->panic, &hs->panic, sizeof(HilPanicRecord));
        }
    }

    /* Nikon 3-Core ITRON RTOS Scheduler (CPU0..CPU2) + Active Exception Frames */
    uint8_t pcpu_ptrs[24];
    uint8_t exc_ptrs[24];
    int has_pcpu = safe_read(VA_PER_CPU_TBL, pcpu_ptrs, 24u);
    int has_exc  = safe_read(VA_EXC_FRAME_TBL, exc_ptrs, 24u);
    for (uint32_t cpu = 0u; cpu < 3u; ++cpu) {
        if (has_pcpu) {
            uint64_t pva = norm_dram(rd64(pcpu_ptrs + cpu * 8u), 0x54u);
            if (pva) {
                uint8_t blk[0x54];
                if (safe_read(pva, blk, 0x54u)) {
                    uint64_t tcb = rd64(blk + 0x00u);
                    r->cpus[cpu].current_tcb = tcb;
                    r->cpus[cpu].disp_flag   = rd32(blk + 0x14u);
                    r->cpus[cpu].irq_depth   = rd32(blk + 0x50u);
                    uint64_t dtcb = norm_dram(tcb, 0x30u);
                    if (dtcb) {
                        uint8_t tb[0x30];
                        if (safe_read(dtcb, tb, 0x30u)) {
                            r->cpus[cpu].tcb_state = tb[0x18u];
                            r->cpus[cpu].tcb_prio  = tb[0x19u];
                            uint64_t desc = norm_dram(rd64(tb + 0x10u), 0x18u);
                            if (desc) {
                                r->cpus[cpu].task_entry_pc = safe_u64(desc + 0x10u);
                            }
                        }
                    }
                }
            }
        }
        if (has_exc) {
            uint64_t efp = norm_dram(rd64(exc_ptrs + cpu * 8u), 0x110u);
            if (efp) {
                r->cpus[cpu].exc_active = 1u;
                r->cpus[cpu].exc_elr_lo = (uint32_t)(safe_u64(efp + 0x100u) & 0xFFFFFFFFu);
            }
        }
    }

    /* 8 x 32 B FxZ8Heartbeat + Watchdog + IoGate + NEON + XM6 */
    (void)safe_read(VA_HEARTBEATS, r->heartbeats, 256u);
    uint8_t wb[32];
    if (safe_read(VA_WATCHDOG, wb, 32u)) {
        r->wd_stalled_slots = rd32(wb + 4u);
        r->wd_dumps_written = rd32(wb + 8u);
        r->wd_last_err      = rd32(wb + 12u);
    }
    r->io_gate = safe_u64(VA_IO_GATE);
    uint8_t nb[24];
    if (safe_read(VA_NEON_SENT, nb, 24u)) {
        r->neon_status_fails = (rd32(nb + 4u) & 0xFFFFu) | ((rd32(nb + 12u) & 0xFFFFu) << 16u);
    }
    r->xm6_hw_state = safe_u32(VA_XM6_STATE);
    uint8_t xl = 0u, xf = 0u;
    (void)safe_read(VA_XM6_LOADED, &xl, 1u);
    (void)safe_read(VA_XM6_FAULT, &xf, 1u);
    r->xm6_loaded_fault = (uint16_t)((uint16_t)xl | ((uint16_t)xf << 8u));

    /* Nikon Stock Error History (0xA03E04F44, 160 B) */
    uint8_t eh[160];
    if (safe_read(VA_ERR_HIST, eh, 160u)) {
        uint16_t nzc = 0u;
        for (uint32_t off = 0u; off < 160u; off += 4u) {
            uint32_t w = rd32(eh + off);
            if (w != 0u) {
                if (nzc == 0u) {
                    r->stock_err_first_off = (uint16_t)off;
                    r->stock_err_first_val = w;
                }
                ++nzc;
            }
        }
        r->stock_err_nz_count = nzc;
    }

    /* Z8NfControlState + ExtUiCtx */
    uint8_t ctrl[112];
    if (safe_read(VA_NF_CTRL, ctrl, 112u) && rd32(ctrl) == MAGIC_NF_CTRL) {
        r->nf_save_dirty_mask = rd32(ctrl + 0x34u);
        r->nf_cfg_saves_ok    = rd32(ctrl + 0x38u);
        r->nf_cfg_saves_err   = rd32(ctrl + 0x3Cu);
        uint32_t c64  = rd32(ctrl + 0x1Cu) & 0xFFu;
        uint32_t port = (rd32(ctrl + 0x30u) != 0u) ? 1u : 0u;
        uint32_t xst  = rd32(ctrl + 0x40u) & 3u;
        uint32_t xmk  = rd32(ctrl + 0x44u) & 0xFu;
        r->nf_flags_packed = (uint16_t)(c64 | (port << 8u) | (xst << 9u) | (xmk << 11u));

        uint64_t uip = norm_dram(rd64(ctrl + 0x58u), 72u);
        if (uip) {
            uint8_t ub[72];
            if (safe_read(uip, ub, 72u) && rd32(ub) == MAGIC_EXT_UI) {
                r->ext_ui_active      = (uint8_t)(rd32(ub + 16u) != 0u);
                r->ext_ui_view        = (uint8_t)(rd32(ub + 28u) & 0xFFu);
                r->ext_ui_lang        = (uint8_t)(rd32(ub + 32u) & 0xFFu);
                r->ext_ui_reset_armed = (uint8_t)(rd32(ub + 56u) != 0u);
                r->ext_ui_reset_done  = (uint8_t)(rd32(ub + 60u) != 0u);
                r->ext_ui_row_count   = (uint8_t)(rd32(ub + 64u) & 0xFFu);
                uint64_t upg = norm_dram(rd64(ub + 8u), 0x60u);
                if (r->ext_ui_active && upg) {
                    uint8_t upb[0x60];
                    if (safe_read(upg, upb, 0x60u)) {
                        uint32_t cr = (uint32_t)rd16(upb + 0x32u) + (uint32_t)rd16(upb + 0x58u);
                        r->ext_ui_cursor_row = (uint8_t)(cr > 255u ? 255u : cr);
                    }
                }
            }
        }
    }

    /* Z8SqRuntimeState */
    uint8_t sqb[208];
    if (safe_read(VA_SQ_STATE, sqb, 208u) && rd32(sqb) == MAGIC_SQ) {
        uint32_t mstr = rd32(sqb + 144u) & 0xFFu;
        uint32_t mode = rd32(sqb + 4u) & 0xFFu;
        uint32_t sess = rd32(sqb + 0x20u) & 0xFFFFu;
        r->sq_meta        = mstr | (mode << 8u) | (sess << 16u);
        r->sq_isp_seen    = rd32(sqb + 0x2Cu);
        r->sq_isp_kept    = rd32(sqb + 0x30u);
        r->sq_isp_dropped = rd32(sqb + 0x34u);
        r->sq_w5_padded   = rd32(sqb + 0x38u);
    }

    /* V71R7 Anchor (+0 magic, +4 flags, +8 lut_ptr, +16 l0_ptr, +24 menu_ptr) */
    uint8_t anc[48];
    if (safe_read(VA_ANCHOR, anc, 48u) && rd32(anc) == MAGIC_ANCHOR) {
        uint64_t l0p = norm_dram(rd64(anc + 16u), 384u);
        if (l0p) {
            uint8_t l0b[384];
            if (safe_read(l0p, l0b, 384u) && rd32(l0b) == MAGIC_LAYER0) {
                const uint8_t *m = l0b + 8u;
                r->l0_route_err = (rd32(m + 272u) & 0xFFFFu) | ((rd32(m + 120u) & 0xFFFFu) << 16u);
                r->l0_fps_milli = rd32(m + 288u);
                r->l0_grade_us  = rd32(m + 76u);
                r->l0_wait_quar = (rd32(m + 332u) & 0xFFFFu) | ((rd32(m + 152u) & 0xFFFFu) << 16u);
            }
        }
        uint64_t lcp = norm_dram(rd64(anc + 8u), 1856u);
        if (lcp) {
            uint8_t lch[32];
            if (safe_read(lcp, lch, 32u) && rd32(lch) == MAGIC_LUTCORE) {
                r->lut_active_gen = (rd32(lch + 8u) & 0xFFu) | ((rd32(lch + 12u) & 0xFFFFFFu) << 8u);
                uint8_t smp[40];
                if (safe_read(lcp + 1792u, smp, 40u)) {
                    r->smp_lock_quar = (rd32(smp + 12u) & 0xFFu) |
                                       ((rd32(smp + 16u) & 0xFFu) << 8u) |
                                       ((rd32(smp + 32u) & 0xFFFFu) << 16u);
                }
            }
        }
    }

    /* FxRegistry -> LiveRuntime + FilmSim */
    uint64_t lr_va = 0u;
    uint64_t regp = norm_dram(safe_u64(VA_REG_ROOT), 64u);
    if (regp) {
        uint8_t rgb[64];
        if (safe_read(regp, rgb, 64u) && rd32(rgb) == MAGIC_FXREG) {
            uint64_t uip = norm_dram(rd64(rgb + 8u), 38440u);
            if (uip && safe_u32(uip) == MAGIC_UI) {
                lr_va = norm_dram(safe_u64(uip + 8u), 23904u);
                uint64_t fsp = norm_dram(safe_u64(uip + 38424u), 4120u);
                if (fsp) {
                    uint8_t fsb[128];
                    if (safe_read(fsp, fsb, 128u) && rd32(fsb) == MAGIC_FILMSIM) {
                        const uint8_t *cfg = fsb + 64u;
                        r->fs_cfg_packed = (uint32_t)cfg[30] | ((uint32_t)cfg[25] << 8u) |
                                           ((uint32_t)cfg[17] << 16u) | ((uint32_t)cfg[28] << 24u);
                        uint8_t fsm[24];
                        if (safe_read(fsp + 4020u, fsm, 24u)) {
                            r->fs_photo_ok_fail = (rd32(fsm + 12u) & 0xFFFFu) |
                                                  ((rd32(fsm + 20u) & 0xFFFFu) << 16u);
                        }
                    }
                }
            }
        }
    }

    /* Incremental FlightRing deltas (up to 8 newest unseen records in seq order) */
    uint64_t fl_head = safe_u64(VA_FLIGHT_HEAD);
    r->flight_head = fl_head;
    if (fl_head > since_flight) {
        uint64_t oldest = (fl_head > 64u) ? (fl_head - 64u + 1u) : 1u;
        uint64_t start  = (since_flight + 1u > oldest) ? (since_flight + 1u) : oldest;
        uint8_t cnt = 0u;
        for (uint64_t seq = start; seq <= fl_head && cnt < 8u; ++seq) {
            uint64_t slot_va = VA_FLIGHT_RING + ((seq - 1u) & 63u) * 32u;
            if (safe_read(slot_va, r->flight_records + cnt * 32u, 32u)) {
                ++cnt;
            }
        }
        r->flight_count = cnt;
        if (start + cnt <= fl_head) r->more_pending |= 1u;
    }

    /* LiveRuntime summary + incremental stream.log deltas (up to 6 records) */
    if (lr_va && safe_u32(lr_va) == MAGIC_LIVERT) {
        uint32_t cap_phase = safe_u32(lr_va + 1620u);
        uint32_t tx_cnt    = safe_u32(lr_va + 1952u);
        uint32_t tx_err    = safe_u32(lr_va + 1956u);
        uint32_t enc       = (uint32_t)(safe_u64(lr_va + 12712u) & 0xFFFFFFu);
        r->lp_tx_err        = (tx_cnt & 0xFFFFu) | ((tx_err & 0xFFFFu) << 16u);
        r->lp_encoded_phase = (enc & 0xFFFFFFu) | ((cap_phase & 0xFFu) << 24u);

        uint32_t sh = safe_u32(lr_va + 13508u);
        r->stream_head = sh;
        if (sh > since_stream) {
            uint32_t oldest = (sh > 128u) ? (sh - 128u) : 0u;
            uint32_t start  = (since_stream > oldest) ? since_stream : oldest;
            uint8_t cnt = 0u;
            for (uint32_t idx = start; idx < sh && cnt < 6u; ++idx) {
                uint64_t eva = lr_va + 13520u + (uint64_t)(idx & 127u) * 24u;
                if (safe_read(eva, r->stream_records + cnt * 24u, 24u)) {
                    ++cnt;
                }
            }
            r->stream_count = cnt;
            if (start + cnt < sh) r->more_pending |= 2u;
        }
    }

    *out_bytes = HIL_FAST_DIAG_BYTES;
    return NF_OK;
}

static uint32_t handle_key_inject(const uint8_t *in, uint32_t in_bytes,
                                  uint8_t *out, uint32_t *out_bytes) {
    if (in_bytes < 12u || *out_bytes < 16u) {
        *out_bytes = 0u;
        return NF_ARG;
    }
    HilRuntimeState *hs = hil_state_ptr();
    if (!hs) {
        *out_bytes = 0u;
        return NF_UNSUP;
    }
    uint8_t btn1 = in[0];
    uint8_t btn2 = in[1];
    int8_t  md   = (int8_t)in[2];
    int8_t  sd   = (int8_t)in[3];
    uint32_t hold_ms = rd32(in + 4u);
    if (btn1 != 0xFFu && btn1 >= 124u) { *out_bytes = 0u; return NF_ARG; }
    if (btn2 != 0xFFu && btn2 >= 124u) { *out_bytes = 0u; return NF_ARG; }
    if (hold_ms < 20u) hold_ms = 20u;
    if (hold_ms > 2000u) hold_ms = 2000u;

    uint64_t now = hil_cntpct();
    uint64_t frq = (uint64_t)hil_cntfrq();
    uint64_t exp = now + (frq / 1000u) * (uint64_t)hold_ms;

    /* Disarm before mutating parameters, then publish expire_tick with release barrier */
    __atomic_store_n(&hs->key_expire_tick, 0u, __ATOMIC_RELEASE);
    hs->magic = HIL_STATE_MAGIC;
    hs->btn1 = btn1;
    hs->btn2 = btn2;
    hs->main_dial = md;
    hs->sub_dial  = sd;
    __atomic_store_n(&hs->dial_pending, (md != 0 || sd != 0) ? 1u : 0u, __ATOMIC_RELEASE);
    uint32_t seq = __atomic_load_n(&hs->key_seq, __ATOMIC_RELAXED) + 1u;
    __atomic_store_n(&hs->key_seq, seq, __ATOMIC_RELAXED);
    __atomic_store_n(&hs->key_expire_tick, exp, __ATOMIC_RELEASE);

    hil_zero(out, 16u);
    wr32(out + 0u, HIL_STATE_MAGIC);
    wr32(out + 4u, seq);
    wr32(out + 8u, hold_ms);
    wr32(out + 12u, __atomic_load_n(&hs->key_inject_count, __ATOMIC_RELAXED));
    *out_bytes = 16u;
    return NF_OK;
}

const uint8_t *hil_apply_key_inject(const uint8_t *orig_raw) {
    HilRuntimeState *hs = hil_state_ptr();
    if (!hs || !orig_raw) return orig_raw;
    uint64_t exp = __atomic_load_n(&hs->key_expire_tick, __ATOMIC_ACQUIRE);
    if (exp == 0u) return orig_raw;
    if (hil_cntpct() >= exp) {
        __atomic_store_n(&hs->key_expire_tick, 0u, __ATOMIC_RELEASE);
        return orig_raw;
    }
    hil_copy(hs->synth_raw, orig_raw, 124u);
    if (hs->btn1 < 124u) hs->synth_raw[hs->btn1] = 1u;
    if (hs->btn2 < 124u) hs->synth_raw[hs->btn2] = 1u;
    if (__atomic_load_n(&hs->dial_pending, __ATOMIC_ACQUIRE) != 0u) {
        __atomic_store_n(&hs->dial_pending, 0u, __ATOMIC_RELEASE);
        hs->synth_raw[0x0Bu] = (uint8_t)hs->main_dial;
        hs->synth_raw[0x0Cu] = (uint8_t)hs->sub_dial;
    }
    __atomic_store_n(&hs->key_inject_count,
                     __atomic_load_n(&hs->key_inject_count, __ATOMIC_RELAXED) + 1u,
                     __ATOMIC_RELAXED);
    return hs->synth_raw;
}

void hil_latch_exception(uint64_t vec_id, const uint8_t *frame_ptr) {
    /* Ignore normal IRQ (1) and FIQ (2) vectors; only latch Synchronous (0) & SError (3) faults. */
    if (((vec_id & 3u) == 1u) || ((vec_id & 3u) == 2u)) return;
    HilRuntimeState *hs = hil_state_ptr();
    if (!hs) return;
    __atomic_store_n(&hs->exc_latch_count,
                     __atomic_load_n(&hs->exc_latch_count, __ATOMIC_RELAXED) + 1u,
                     __ATOMIC_RELAXED);
    if (__atomic_load_n(&hs->panic.magic, __ATOMIC_ACQUIRE) == HIL_PANIC_MAGIC) return;

    uint64_t esr = 0u, elr = 0u, far = 0u, spsr = 0u, mpidr = 0u;
#if defined(__aarch64__) && !defined(HIL_HOST_TEST)
    __asm__ volatile(
        "mrs %0, esr_el1\n\t"
        "mrs %1, elr_el1\n\t"
        "mrs %2, far_el1\n\t"
        "mrs %3, spsr_el1\n\t"
        "mrs %4, mpidr_el1"
        : "=r"(esr), "=r"(elr), "=r"(far), "=r"(spsr), "=r"(mpidr)
        :
        : "memory");
#endif
    uint32_t cpu = (uint32_t)(mpidr & 15u);
    hs->panic.vec_cpu  = (uint32_t)((vec_id & 0xFFFFu) | ((uint64_t)(cpu & 0xFFFFu) << 16u));
    hs->panic.esr_el1  = esr;
    hs->panic.elr_el1  = elr;
    hs->panic.far_el1  = far;
    hs->panic.spsr_el1 = spsr;
    if (frame_ptr) {
        hs->panic.lr = rd64(frame_ptr + 0xF0u);
        hs->panic.sp = rd64(frame_ptr + 0xF8u);
    }
    hs->panic.tick = hil_cntpct();
    __atomic_store_n(&hs->panic.magic, HIL_PANIC_MAGIC, __ATOMIC_RELEASE);
}

#ifndef HIL_HOST_TEST
static uint32_t handle_ext_cfg_op(const uint8_t *in, uint32_t in_bytes,
                                  uint8_t *out, uint32_t *out_bytes) {
    if (in_bytes < 4u || *out_bytes < 16u) {
        *out_bytes = 0u;
        return NF_ARG;
    }
    uint32_t cmd = rd32(in);
    const uint8_t *p = in + 4u;
    uint32_t plen = in_bytes - 4u;

    if (cmd == HIL_CFG_SNAPSHOT) {
        if (*out_bytes < 476u) { *out_bytes = 0u; return NF_ARG; }
        hil_zero(out, 476u);
        ext_cfg_snapshot(out);
        *out_bytes = 476u;
        return NF_OK;
    }
    if (cmd == HIL_CFG_APPLY_LIVE) {
        if (plen < 3u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_live(p[0], p[1], p[2]);
    } else if (cmd == HIL_CFG_APPLY_LP_STORE) {
        if (plen < 1u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_live_storage(p[0]);
    } else if (cmd == HIL_CFG_APPLY_FILMSIM) {
        if (plen < 64u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_filmsim(p);
    } else if (cmd == HIL_CFG_APPLY_LUT) {
        if (plen < 4u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_lut(p[0], p[1], p[2], p[3]);
    } else if (cmd == HIL_CFG_CLEAR_LUT) {
        ext_cfg_clear_lut();
    } else if (cmd == HIL_CFG_RESET_LUT_PREV) {
        ext_cfg_reset_lut_preview();
    } else if (cmd == HIL_CFG_APPLY_PORTRAIT) {
        if (plen < 1u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_portrait(p[0] ? 1u : 0u);
    } else if (cmd == HIL_CFG_APPLY_SQ_MSTR) {
        if (plen < 1u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_sq_master(p[0] ? 1u : 0u);
    } else if (cmd == HIL_CFG_APPLY_SQ_MODE) {
        if (plen < 2u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_sq_mode_mute(p[0], p[1]);
    } else if (cmd == HIL_CFG_APPLY_C64_LIM) {
        if (plen < 1u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_c64_limit((uint32_t)p[0]);
    } else if (cmd == HIL_CFG_APPLY_PREF_DRV) {
        if (plen < 1u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_apply_pref_drive((uint32_t)p[0]);
    } else if (cmd == HIL_CFG_REQ_ACTION) {
        if (plen < 4u) { *out_bytes = 0u; return NF_ARG; }
        uint32_t act = rd32(p);
        /* Never expose RESET_ALL (bit 7) via arbitrary test op without explicit guard */
        if (act == 0u || (act & (1u << 7u)) != 0u) { *out_bytes = 0u; return NF_ARG; }
        ext_cfg_request_action(act);
    } else {
        *out_bytes = 0u;
        return NF_UNSUP;
    }

    hil_zero(out, 16u);
    wr32(out + 0u, HIL_STATE_MAGIC);
    wr32(out + 4u, cmd);
    wr32(out + 8u, safe_u32(VA_NF_CTRL + 0x34u));
    wr32(out + 12u, safe_u32(VA_NF_CTRL + 0x38u));
    *out_bytes = 16u;
    return NF_OK;
}

static uint32_t handle_read_card_diag(const uint8_t *in, uint32_t in_bytes,
                                      uint8_t *out, uint32_t *out_bytes) {
    if (in_bytes < 12u || *out_bytes < 16u) {
        *out_bytes = 0u;
        return NF_ARG;
    }
    uint32_t file_id = rd32(in + 0u);
    uint32_t offset  = rd32(in + 4u);
    uint32_t req_len = rd32(in + 8u);
    if (file_id > HIL_CARD_LIVE_LOG || req_len == 0u) {
        *out_bytes = 0u;
        return NF_ARG;
    }
    if (req_len > 960u) req_len = 960u;
    if (req_len + 16u > *out_bytes) req_len = *out_bytes - 16u;

    uint32_t drv_id = safe_u32(VA_NF_CTRL + 0x14u);
    char drv = (drv_id == 2u) ? 'B' : 'A';
    const char *names[4] = { "FXCRASH.LOG", "FXCRASH.OLD", "XM6_DIAG.LOG", "LIVE.LOG" };
    char path[40];
    path[0] = drv; path[1] = ':'; path[2] = '\\';
    path[3] = 'F'; path[4] = 'E'; path[5] = 'N'; path[6] = 'E';
    path[7] = 'S'; path[8] = 'T'; path[9] = 'R'; path[10] = 'A'; path[11] = '\\';
    const char *nm = names[file_id];
    uint32_t pi = 12u;
    while (*nm && pi < 39u) path[pi++] = *nm++;
    path[pi] = '\0';

    int32_t fd = ROM_CARD_OPEN(path, 0u, 0x20u);
    if (fd < 0 || (uint32_t)fd == 0x7FFF0000u) {
        hil_zero(out, 16u);
        wr32(out + 0u, HIL_STATE_MAGIC);
        wr32(out + 4u, 0u); /* found = 0 */
        wr32(out + 8u, offset);
        wr32(out + 12u, 0u);
        *out_bytes = 16u;
        return NF_OK;
    }

    /* Advance sequentially to offset in bounded 256-byte chunks */
    uint8_t skip[256];
    uint32_t pos = 0u;
    uint32_t eof = 0u;
    while (pos < offset) {
        uint32_t want = offset - pos;
        if (want > sizeof(skip)) want = sizeof(skip);
        uint32_t got = 0u;
        if (ROM_CARD_READ(fd, skip, want, &got) != 0u || got == 0u) {
            eof = 1u;
            break;
        }
        pos += got;
    }

    uint32_t got_total = 0u;
    if (!eof) {
        while (got_total < req_len) {
            uint32_t got = 0u;
            if (ROM_CARD_READ(fd, out + 16u + got_total, req_len - got_total, &got) != 0u || got == 0u) {
                eof = 1u;
                break;
            }
            got_total += got;
        }
    }
    (void)ROM_CARD_CLOSE(fd);

    wr32(out + 0u, HIL_STATE_MAGIC);
    wr32(out + 4u, 1u | (eof ? 2u : 0u)); /* bit0=found, bit1=eof */
    wr32(out + 8u, offset);
    wr32(out + 12u, got_total);
    *out_bytes = 16u + got_total;
    return NF_OK;
}
#endif

uint32_t hil_ptp_handle_ext(const uint8_t *in, uint32_t in_bytes,
                            uint8_t *out, uint32_t *out_bytes) {
    if (!in || !out || !out_bytes || in_bytes < 4u) {
        if (out_bytes) *out_bytes = 0u;
        return NF_ARG;
    }
    uint32_t subop = rd32(in);
    if (subop == HIL_SUBOP_FAST_DIAG) {
        return handle_fast_diag(in + 4u, in_bytes - 4u, out, out_bytes);
    }
    if (subop == HIL_SUBOP_KEY_INJECT) {
        return handle_key_inject(in + 4u, in_bytes - 4u, out, out_bytes);
    }
#ifndef HIL_HOST_TEST
    if (subop == HIL_SUBOP_EXT_CFG_OP) {
        return handle_ext_cfg_op(in + 4u, in_bytes - 4u, out, out_bytes);
    }
    if (subop == HIL_SUBOP_READ_CARD_DIAG) {
        return handle_read_card_diag(in + 4u, in_bytes - 4u, out, out_bytes);
    }
#endif
    *out_bytes = 0u;
    return NF_UNSUP;
}
