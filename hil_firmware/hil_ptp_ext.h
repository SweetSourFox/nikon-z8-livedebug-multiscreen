/* SPDX-License-Identifier: MIT
 * Nikon Z8 C3.11 Mode 2 HIL Test Extension Protocol & Clean-Room ABI Contract.
 *
 * Strictly opt-in for internal HIL/CI test overlays (-HIL_Test.zplugin).
 * Release firmware builds remain 100% read-only (NF_PTP_CAPS = 0x0143).
 *
 * When enabled (NF_PTP_CAPS = 0x0343, bit 9 = NF_PTP_HIL_CAP_BIT), exposes
 * FXP2 op 10 (NF_PTP_OP_HIL_EXT) running on the native GUI thread:
 *   - Subop 1 (HIL_SUBOP_FAST_DIAG):       1,008 B single-RPC 25-40 Hz atomic
 *                                          blackbox snapshot + cursor-tracked
 *                                          FlightRing & LiveRuntime deltas +
 *                                          3-core Nikon RTOS scheduler + EL1
 *                                          exception frame / panic latch.
 *   - Subop 2 (HIL_SUBOP_KEY_INJECT):      Hardware CNTPCT_EL0 auto-expiring
 *                                          virtual physical button/dial inject.
 *   - Subop 3 (HIL_SUBOP_EXT_CFG_OP):      GUI-thread ExtCfg snapshot / apply /
 *                                          action dispatch for deterministic
 *                                          setup & 100% finally restoration.
 *   - Subop 4 (HIL_SUBOP_READ_CARD_DIAG):  Allow-listed read-only chunked pull
 *                                          of FENESTRA crash/diag card logs.
 *
 * Hard bare-metal invariants:
 *   - 0 FP / 0 SIMD / 0 Q-spills (-mgeneral-regs-only)
 *   - 0 writable .data / .bss globals (anchored in boot-cleared 0xA1171B900)
 *   - 0 split LL/SC (-mno-outline-atomics)
 *   - 0 tlbi / at / eret / MMU writes
 */
#ifndef Z8_HIL_PTP_EXT_H
#define Z8_HIL_PTP_EXT_H

#include <stddef.h>
#include <stdint.h>

#define NF_PTP_OP_STATUS          1u
#define NF_PTP_OP_ECHO            2u
#define NF_PTP_OP_RTOS_MONITOR    7u
#define NF_PTP_OP_IDENTITY        9u
#define NF_PTP_OP_HIL_EXT         10u

#define NF_PTP_HIL_CAP_BIT        (1u << (NF_PTP_OP_HIL_EXT - 1u)) /* 0x0200 */
#define NF_PTP_CAPS_RO            0x0143u
#define NF_PTP_CAPS_HIL           (NF_PTP_CAPS_RO | NF_PTP_HIL_CAP_BIT) /* 0x0343 */

#define HIL_STATE_VA              UINT64_C(0xA1171B900)
#define HIL_STATE_MAGIC           UINT32_C(0x314C4948) /* "HIL1" */
#define HIL_PANIC_MAGIC           UINT32_C(0x434E5048) /* "HPNC" */
#define HIL_FAST_DIAG_MAGIC       UINT32_C(0x31444648) /* "HFD1" */
#define HIL_FAST_DIAG_SCHEMA      1u
#define HIL_FAST_DIAG_BYTES       1008u

enum HilSubop {
    HIL_SUBOP_FAST_DIAG      = 1u,
    HIL_SUBOP_KEY_INJECT     = 2u,
    HIL_SUBOP_EXT_CFG_OP     = 3u,
    HIL_SUBOP_READ_CARD_DIAG = 4u
};

enum HilExtCfgCmd {
    HIL_CFG_SNAPSHOT       = 0u,
    HIL_CFG_APPLY_LIVE     = 1u,
    HIL_CFG_APPLY_LP_STORE = 2u,
    HIL_CFG_APPLY_FILMSIM  = 3u,
    HIL_CFG_APPLY_LUT      = 4u,
    HIL_CFG_CLEAR_LUT      = 5u,
    HIL_CFG_RESET_LUT_PREV = 6u,
    HIL_CFG_APPLY_PORTRAIT = 7u,
    HIL_CFG_APPLY_SQ_MSTR  = 8u,
    HIL_CFG_APPLY_SQ_MODE  = 9u,
    HIL_CFG_APPLY_C64_LIM  = 10u,
    HIL_CFG_APPLY_PREF_DRV = 11u,
    HIL_CFG_REQ_ACTION     = 12u
};

enum HilCardDiagFileId {
    HIL_CARD_FXCRASH_LOG = 0u,
    HIL_CARD_FXCRASH_OLD = 1u,
    HIL_CARD_XM6_DIAG    = 2u,
    HIL_CARD_LIVE_LOG    = 3u
};

/* 32-byte per-CPU Nikon RTOS scheduler summary (CPU0, CPU1, CPU2) */
typedef struct {
    uint64_t current_tcb;
    uint64_t task_entry_pc;
    uint32_t disp_flag;
    uint32_t irq_depth;
    uint8_t  tcb_state;
    uint8_t  tcb_prio;
    uint8_t  exc_active;
    uint8_t  pad;
    uint32_t exc_elr_lo;
} HilCpuSched;
_Static_assert(sizeof(HilCpuSched) == 32u, "HilCpuSched must be 32 B");

/* 64-byte latched EL1 synchronous / SError panic record */
typedef struct {
    uint32_t magic;       /* HIL_PANIC_MAGIC once latched */
    uint32_t vec_cpu;     /* lo16 = vec_id, hi16 = cpu */
    uint64_t esr_el1;
    uint64_t elr_el1;
    uint64_t far_el1;
    uint64_t spsr_el1;
    uint64_t sp;
    uint64_t lr;
    uint64_t tick;
} HilPanicRecord;
_Static_assert(sizeof(HilPanicRecord) == 64u, "HilPanicRecord must be 64 B");

/* 224-byte lock-free runtime state in boot-cleared DRAM 0xA1171B900..0xA1171B9DF */
typedef struct {
    uint32_t       magic;
    uint32_t       key_seq;
    uint64_t       key_expire_tick;
    uint8_t        btn1;          /* 0xFF = none, else 0..123 */
    uint8_t        btn2;          /* 0xFF = none, else 0..123 */
    int8_t         main_dial;
    int8_t         sub_dial;
    uint32_t       dial_pending;
    uint32_t       key_inject_count;
    uint32_t       exc_latch_count;
    HilPanicRecord panic;         /* +0x20..+0x5F */
    uint8_t        synth_raw[128];/* +0x60..+0xDF */
} HilRuntimeState;
_Static_assert(sizeof(HilRuntimeState) == 224u, "HilRuntimeState must be 224 B");

/* Exact 1,008-byte single-RPC FAST_DIAG response frame ("HFD1") */
typedef struct {
    /* [0..63] Header */
    uint32_t magic;               /* +0   HIL_FAST_DIAG_MAGIC ("HFD1") */
    uint16_t schema;              /* +4   1 */
    uint16_t more_pending;        /* +6   bit0=flight_more, bit1=stream_more */
    uint64_t cntpct_el0;          /* +8 */
    uint32_t cntfrq_el0;          /* +16 */
    uint32_t el_daif;             /* +20  lo16=CurrentEL, hi16=DAIF */
    uint32_t standby_quiesce;     /* +24 */
    uint32_t panel_bank_l0;       /* +28 */
    uint16_t menu_page_id;        /* +32 */
    uint16_t menu_selected;       /* +34 */
    uint16_t menu_count;          /* +36 */
    uint8_t  menu_depth;          /* +38 */
    uint8_t  ext_ui_active;       /* +39 */
    uint8_t  ext_ui_view;         /* +40 */
    uint8_t  ext_ui_cursor_row;   /* +41 */
    uint8_t  ext_ui_row_count;    /* +42 */
    uint8_t  ext_ui_lang;         /* +43 */
    uint8_t  ext_ui_reset_armed;  /* +44 */
    uint8_t  ext_ui_reset_done;   /* +45 */
    uint16_t key_inject_active;   /* +46 */
    uint32_t global_spinlock;     /* +48 */
    uint32_t mtx_pc_owner_lo;     /* +52 */
    uint32_t mtx_hs_owner_lo;     /* +56 */
    uint32_t build_id;            /* +60 */

    /* [64..159] 3-core Nikon RTOS scheduler (CPU0..CPU2) */
    HilCpuSched cpus[3];          /* +64..+159 */

    /* [160..223] Latched EL1 Panic Record */
    HilPanicRecord panic;         /* +160..+223 */

    /* [224..479] 8 x 32 B FxZ8Heartbeat raw bytes */
    uint8_t  heartbeats[256];     /* +224..+479 */

    /* [480..591] Subsystem health & watchdog block (112 B) */
    uint32_t wd_stalled_slots;    /* +480 */
    uint32_t wd_dumps_written;    /* +484 */
    uint32_t wd_last_err;         /* +488 */
    uint32_t neon_status_fails;   /* +492 lo16=status, hi16=fails */
    uint64_t io_gate;             /* +496 */
    uint32_t xm6_hw_state;        /* +504 */
    uint16_t xm6_loaded_fault;    /* +508 lo8=loaded, hi8=fault */
    uint16_t stock_err_nz_count;  /* +510 */
    uint16_t stock_err_first_off; /* +512 */
    uint16_t nf_flags_packed;     /* +514 c64(8)|portrait(1)|xm6_st(2)|xm6_msk(4) */
    uint32_t stock_err_first_val; /* +516 */
    uint32_t nf_save_dirty_mask;  /* +520 */
    uint32_t nf_cfg_saves_ok;     /* +524 */
    uint32_t nf_cfg_saves_err;    /* +528 */
    uint32_t sq_meta;             /* +532 master(8)|mode(8)|sessions(16) */
    uint32_t sq_isp_seen;         /* +536 */
    uint32_t sq_isp_kept;         /* +540 */
    uint32_t sq_isp_dropped;      /* +544 */
    uint32_t sq_w5_padded;        /* +548 */
    uint32_t l0_route_err;        /* +552 route(16)|errors(16) */
    uint32_t l0_fps_milli;        /* +556 */
    uint32_t l0_grade_us;         /* +560 */
    uint32_t l0_wait_quar;        /* +564 wait_no_bank(16)|quarantined(16) */
    uint32_t fs_cfg_packed;       /* +568 style(8)|lvl(8)|grain(8)|xm6_mode(8) */
    uint32_t fs_photo_ok_fail;    /* +572 ok(16)|fail(16) */
    uint32_t lp_tx_err;           /* +576 tx(16)|err(16) */
    uint32_t lp_encoded_phase;    /* +580 encoded(24)|cap_phase(8) */
    uint32_t smp_lock_quar;       /* +584 lock(8)|jwait(8)|quar(16) */
    uint32_t lut_active_gen;      /* +588 active(8)|gen(24) */

    /* [592..1007] Cursor-tracked incremental ring deltas (416 B) */
    uint64_t flight_head;         /* +592 */
    uint32_t stream_head;         /* +600 */
    uint8_t  flight_count;        /* +604 (0..8) */
    uint8_t  stream_count;        /* +605 (0..6) */
    uint16_t delta_pad;           /* +606 */
    uint8_t  flight_records[8 * 32]; /* +608..+863 */
    uint8_t  stream_records[6 * 24]; /* +864..+1007 */
} HilFastDiagResp;
_Static_assert(sizeof(HilFastDiagResp) == HIL_FAST_DIAG_BYTES, "HilFastDiagResp must be 1008 B");
_Static_assert(offsetof(HilFastDiagResp, cpus) == 64u, "cpus offset");
_Static_assert(offsetof(HilFastDiagResp, panic) == 160u, "panic offset");
_Static_assert(offsetof(HilFastDiagResp, heartbeats) == 224u, "heartbeats offset");
_Static_assert(offsetof(HilFastDiagResp, wd_stalled_slots) == 480u, "wd offset");
_Static_assert(offsetof(HilFastDiagResp, flight_head) == 592u, "flight_head offset");

/* Public C entry points */
uint32_t hil_ptp_handle_ext(const uint8_t *in, uint32_t in_bytes,
                            uint8_t *out, uint32_t *out_bytes);
const uint8_t *hil_apply_key_inject(const uint8_t *orig_raw);
void hil_latch_exception(uint64_t vec_id, const uint8_t *frame_ptr);

#ifdef HIL_HOST_TEST
typedef struct {
    HilRuntimeState *state;
    uint64_t (*read_cntpct)(void);
    uint32_t (*read_cntfrq)(void);
    int      (*read_mem)(uint64_t addr, void *dst, uint32_t len);
} HilHostHooks;

void hil_host_set_hooks(const HilHostHooks *hooks);
#endif

#endif /* Z8_HIL_PTP_EXT_H */
