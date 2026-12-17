#!/usr/bin/env python3
"""Nikon Z8 Extensions Menu (Page 0x05D5) 4-Layer Localization, CRC-32 Validator & HIL Driver.

Solves the in-page ExtUiCtx.view (0..6) localization challenge without fragile OCR by
cross-verifying 4 hardware ground-truth layers directly from EXPEED 7 DRAM:
  Layer 1: MENU_STACK (0xA032B5160) -> page_id, breadcrumb trail, companion pages
           (0x05D6 Select 3D LUT, 0x0551 S&Q, 0x05D8 Video i-menu, 0x017E Row 17 sp-af)
  Layer 2: ExtUiCtx ('NFU1' @ *(0xA1171B090 + 0x58)) + PhotoMenuCtx ('PMNU' @ *(0xA11640000 + 24))
           -> exact view (0..6), active, language, reset_armed/done, row_count, and exact
           cursor_row = u16(page + 0x32) + u16(page + 0x58)
  Layer 3: Live Nikon widget UTF-16LE text slots (0xA032BD4A8 + 24*(0xFC + slot), slot 0..14)
           with byte-wise odd-address-safe reading -> exact rendered row titles + badge
  Layer 4: ExtCfgCtx ('NFC1' @ *(0xA1171B090 + 0x50), 1,152 B) -> IEEE 802.3 CRC-32
           validation of all persisted dual-slot sub-configs (FLP1, ZFS1, ZFR1 95-slot
           FLMREC recipe table, ZLT1, ZSC1, ZSL1, ZPT1, ZSQ1) + EL1 runtime state cross-check.

Supports two execution modes automatically via FXP2 capabilities (caps & 0x200):
  - Mode 2 (auto-hil): Zero-button virtual MCU key/dial injection (0x41020884) + GUI-thread
    ExtCfg snapshot/apply/restore, walking all 7 views / 52 rows and companion pages with
    continuous 25 Hz blackbox monitoring and 100% finally: restoration.
  - Mode 1 (reactive / read-only): Complete 4-layer read-only config/CRC/runtime audit +
    live automatic view/cursor sensing for unmodified release firmware.
"""
from __future__ import annotations

import struct
import time
import zlib
from pathlib import Path
from typing import Any

from ptp_client import BackendError, Client
from z8_blackbox import (
    EXT_VIEW_NAMES,
    HIL_SUBOP_EXT_CFG_OP,
    HIL_SUBOP_KEY_INJECT,
    NF_PTP_HIL_CAP_BIT,
    NF_PTP_OP_HIL_EXT,
)
from z8_livedebug import (
    ADDR_NF_CTRL,
    ADDR_SQ_STATE,
    HDF_STYLE_NAMES,
    MAGIC_ANCHOR,
    MAGIC_CTRL,
    ReadOnlyReader,
    V71R7_DRAM_ANCHOR_VA,
    decode_menu_state,
    decode_nf_ctrl,
    decode_sq_state,
    to_raw_dram,
)

# Verified Nikon Z8 C3.11 / Zero-Fenestra DRAM Anchors & Magics
ADDR_TEXT_RECORD_TABLE = 0xA032BD4A8
TEXT_SLOT_BASE = 0xFC
TEXT_SLOT_COUNT = 15  # 0..13 menu rows + 14 header status badge

ADDR_SLOTS_LIMIT_VA = 0xA116D3400
ADDR_PORTRAIT_GATE_VA = 0xA116D3480

MAGIC_EXT_UI = 0x3155464E   # "NFU1"
MAGIC_EXT_CFG = 0x3143464E  # "NFC1"
MAGIC_PHOTO_MENU = 0x504D4E55  # "PMNU"

MAGIC_FLP1 = 0x31504C46  # Live Photo 64 B (CRC32 at +60)
MAGIC_ZFS1 = 0x3153465A  # FilmSim 64 B (CRC32 at +12)
MAGIC_ZFR1 = 0x3152465A  # Per-NP3 FLMREC 95-slot 776 B (CRC32 at +12)
MAGIC_ZLT1 = 0x31544C5A  # 3D LUT 32 B (CRC32 at +12)
MAGIC_ZSC1 = 0x3143535A  # SlotCard Drive 32 B (CRC32 at +12)
MAGIC_ZSL1 = 0x314C535A  # SlotCard Sel 64 B (CRC32 at +12)
MAGIC_ZPT1 = 0x3154505A  # Portrait Video 32 B (CRC32 at +12)
MAGIC_ZSQ1 = 0x3151535A  # Slow & Quick 32 B (CRC32 at +12)

EXT_CFG_HEAD_BYTES = 1152

# Compiler-verified (gcc -std=c11 -m64) ExtCfgCtx member offsets
OFF_LP_REQ = 48
OFF_LP_MUTE = 49
OFF_LP_PB_KEY = 50
OFF_LP_SLOT = 51
OFF_LP_STORAGE = 52
OFF_LP_GEN = 56
OFF_FS_CFG = 64       # 64 B ('ZFS1')
OFF_REC_TBL = 136     # 776 B ('ZFR1')
OFF_LUT_CFG = 920     # 32 B ('ZLT1')
OFF_SC_DRV = 960      # 32 B ('ZSC1')
OFF_SC_SEL = 1000     # 64 B ('ZSL1')
OFF_PT_CFG = 1072     # 32 B ('ZPT1')
OFF_SQ_CFG = 1112     # 32 B ('ZSQ1')

# Compiler-verified PhotoMenuCtx offsets
OFF_PMNU_UI_ACTIVE = 40
OFF_PMNU_UI_IN_FOLDER = 64
OFF_PMNU_WORKER_TASK_PHASE = 3588
OFF_PMNU_WORKER_NAME = 3677

# Mode 2 HIL ExtCfg sub-commands (mirror hil_firmware/hil_ptp_ext.h)
HIL_CFG_SNAPSHOT = 0
HIL_CFG_APPLY_LIVE = 1
HIL_CFG_APPLY_LP_STORE = 2
HIL_CFG_APPLY_FILMSIM = 3
HIL_CFG_APPLY_LUT = 4
HIL_CFG_CLEAR_LUT = 5
HIL_CFG_RESET_LUT_PREV = 6
HIL_CFG_APPLY_PORTRAIT = 7
HIL_CFG_APPLY_SQ_MSTR = 8
HIL_CFG_APPLY_SQ_MODE = 9
HIL_CFG_APPLY_C64_LIM = 10
HIL_CFG_APPLY_PREF_DRV = 11
HIL_CFG_REQ_ACTION = 12

# Deferred action flags (z8_nf_shared.h)
Z8_NF_ACT_C64_SYNC = 1 << 5
Z8_NF_ACT_XM6_DIAG = 1 << 6
Z8_NF_ACT_FLUSH_LP_LOG = 1 << 10
Z8_NF_ACT_NP3_BIND = 1 << 13
Z8_NF_ACT_NP3_CLEAR = 1 << 14

# Native Nikon Z8 EX 03.00 MCU physical key offsets (0x41020884 raw_body[124])
MCU_KEYS: dict[str, int] = {
    "rec": 0x09,
    "main_dial": 0x0B,
    "sub_dial": 0x0C,
    "right": 0x22,
    "left": 0x23,
    "up": 0x24,
    "down": 0x25,
    "ok": 0x2A,
    "fn1": 0x3B,
    "fn2": 0x3C,
    "fn3": 0x3D,
    "menu": 0x43,
    "playback": 0x44,
    "i_btn": 0x48,
    "ok_j": 0x4A,
    "disp": 0x53,
}

# Language codes in ExtUiCtx.language
EXT_LANG_NAMES = {0: "ja", 1: "en", 8: "zh-CN", 9: "zh-TW"}

# Complete 7-view / 52-row schema for Z8 Extensions (Page 0x05D5)
EXT_MENU_SCHEMA: dict[int, dict[str, Any]] = {
    0: {
        "name": "VIEW_ROOT",
        "title": {"en": "Z8 Extensions", "zh-CN": "Z8 扩展设置", "zh-TW": "Z8 擴展設定", "ja": "Z8 拡張設定"},
        "rows": [
            {"row": 0, "id": "enter_live", "kind": "submenu", "target_view": 1,
             "labels": {"en": "Live Photo", "zh-CN": "实况照片", "zh-TW": "實況照片", "ja": "ライブフォト"}},
            {"row": 1, "id": "enter_filmsim", "kind": "submenu", "target_view": 2,
             "labels": {"en": "Film Sim / HDF", "zh-CN": "胶片模拟 / HDF", "zh-TW": "膠片模擬 / HDF", "ja": "フィルム / HDF"}},
            {"row": 2, "id": "enter_lut", "kind": "submenu", "target_view": 3,
             "labels": {"en": "3D LUT Grading", "zh-CN": "3D LUT 调色", "zh-TW": "3D LUT 調色", "ja": "3D LUT 調整"}},
            {"row": 3, "id": "enter_c64", "kind": "submenu", "target_view": 4,
             "labels": {"en": "C64 Slots", "zh-CN": "C64 滤镜槽", "zh-TW": "C64 濾鏡槽", "ja": "C64 枠"}},
            {"row": 4, "id": "portrait_toggle", "kind": "toggle",
             "labels": {"en": "Portrait Video", "zh-CN": "竖屏录像", "zh-TW": "直拍錄影", "ja": "縦動画モード"}},
            {"row": 5, "id": "enter_sq", "kind": "submenu", "target_view": 6,
             "labels": {"en": "Slow & Quick (S&Q)", "zh-CN": "慢与快动作 (S&Q)", "zh-TW": "慢與快動作 (S&Q)", "ja": "スロー&クイック (S&Q)"}},
            {"row": 6, "id": "enter_diag", "kind": "submenu", "target_view": 5,
             "labels": {"en": "Diagnostics & Reset", "zh-CN": "诊断与恢复默认", "zh-TW": "系統與恢復預設", "ja": "情報と初期化"}},
            {"row": 7, "id": "root_back", "kind": "back",
             "labels": {"en": "Back", "zh-CN": "返回", "zh-TW": "返回", "ja": "戻る"}},
        ],
    },
    1: {
        "name": "VIEW_LIVE",
        "title": {"en": "Live Photo", "zh-CN": "实况照片", "zh-TW": "實況照片", "ja": "ライブフォト"},
        "rows": [
            {"row": 0, "id": "live_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "live_capture", "kind": "toggle",
             "labels": {"en": "Live Capture", "zh-CN": "实况开关", "zh-TW": "實況開關", "ja": "ライブ撮影"}},
            {"row": 2, "id": "shutter_mute", "kind": "toggle",
             "labels": {"en": "Shutter Mute", "zh-CN": "快门静音", "zh-TW": "快門靜音", "ja": "シャッター静音"}},
            {"row": 3, "id": "playback_key", "kind": "cycle",
             "labels": {"en": "Playback Key", "zh-CN": "回放按键", "zh-TW": "重播按鍵", "ja": "再生ボタン"}},
            {"row": 4, "id": "live_folder", "kind": "cycle",
             "labels": {"en": "Live Folder", "zh-CN": "实况存储位置", "zh-TW": "實況儲存位置", "ja": "保存先フォルダ"}},
            {"row": 5, "id": "export_live_log", "kind": "action",
             "labels": {"en": "Export Live Log", "zh-CN": "导出实况诊断日志", "zh-TW": "匯出實況記錄檔", "ja": "ログを出力"}},
            {"row": 6, "id": "live_stats", "kind": "info",
             "labels": {"en": "Stats", "zh-CN": "统计", "zh-TW": "統計", "ja": "回数"}},
        ],
    },
    2: {
        "name": "VIEW_FILMSIM",
        "title": {"en": "Film Sim / HDF", "zh-CN": "胶片模拟 / HDF", "zh-TW": "膠片模擬 / HDF", "ja": "フィルム / HDF"},
        "rows": [
            {"row": 0, "id": "fs_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "film_grain", "kind": "toggle",
             "labels": {"en": "Film Grain", "zh-CN": "胶片颗粒", "zh-TW": "膠片顆粒", "ja": "グレイン効果"}},
            {"row": 2, "id": "grain_strength", "kind": "cycle",
             "labels": {"en": "Grain Strength", "zh-CN": "颗粒强度", "zh-TW": "顆粒強度", "ja": "グレイン強度"}},
            {"row": 3, "id": "grain_size", "kind": "cycle",
             "labels": {"en": "Grain Size", "zh-CN": "颗粒尺寸", "zh-TW": "顆粒尺寸", "ja": "グレインサイズ"}},
            {"row": 4, "id": "grain_sharpness", "kind": "cycle",
             "labels": {"en": "Grain Sharpness", "zh-CN": "颗粒锐度", "zh-TW": "顆粒銳度", "ja": "グレインシャープ"}},
            {"row": 5, "id": "optical_hdf", "kind": "cycle",
             "labels": {"en": "Optical HDF", "zh-CN": "光学柔焦 HDF", "zh-TW": "光學柔焦 HDF", "ja": "HDF 効果"}},
            {"row": 6, "id": "hdf_style", "kind": "cycle",
             "labels": {"en": "HDF Style", "zh-CN": "光学柔焦风格", "zh-TW": "光學柔焦風格", "ja": "HDF スタイル"}},
            {"row": 7, "id": "apply_mode", "kind": "cycle",
             "labels": {"en": "Apply Mode", "zh-CN": "应用模式", "zh-TW": "套用模式", "ja": "適用モード"}},
            {"row": 8, "id": "live_link", "kind": "toggle",
             "labels": {"en": "Live Link", "zh-CN": "实况视频联动", "zh-TW": "實況影片聯動", "ja": "ライブ連動"}},
            {"row": 9, "id": "lv_preview", "kind": "toggle",
             "labels": {"en": "Live View Preview", "zh-CN": "取景实时预览", "zh-TW": "取景即時預覽", "ja": "ライブプレビュー"}},
            {"row": 10, "id": "xm6_engine", "kind": "cycle",
             "labels": {"en": "XM6 Engine", "zh-CN": "XM6 加速", "zh-TW": "XM6 加速", "ja": "XM6 エンジン"}},
            {"row": 11, "id": "bind_active_np3", "kind": "action",
             "labels": {"en": "Bind Active NP3", "zh-CN": "绑定当前优化校准", "zh-TW": "綁定目前調控檔", "ja": "現在のPCに紐付け"}},
            {"row": 12, "id": "clear_active_np3", "kind": "action",
             "labels": {"en": "Clear Active NP3", "zh-CN": "清除当前校准绑定", "zh-TW": "清除目前調控綁定", "ja": "現在の紐付け解除"}},
            {"row": 13, "id": "xm6_selftest", "kind": "action",
             "labels": {"en": "XM6 Self-Test", "zh-CN": "XM6 硬件自检", "zh-TW": "XM6 硬體自檢", "ja": "XM6 テスト"}},
        ],
    },
    3: {
        "name": "VIEW_LUT",
        "title": {"en": "3D LUT Grading", "zh-CN": "3D LUT 调色", "zh-TW": "3D LUT 調色", "ja": "3D LUT 調整"},
        "rows": [
            {"row": 0, "id": "lut_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "lut_master", "kind": "toggle",
             "labels": {"en": "3D LUT Master", "zh-CN": "3D LUT 总开关", "zh-TW": "3D LUT 總開關", "ja": "3D LUT 全体"}},
            {"row": 2, "id": "lut_preview", "kind": "toggle",
             "labels": {"en": "Viewfinder Preview", "zh-CN": "实时取景预览", "zh-TW": "即時取景預覽", "ja": "ライブ表示"}},
            {"row": 3, "id": "lut_still", "kind": "toggle",
             "labels": {"en": "Still JPEG", "zh-CN": "照片直出应用", "zh-TW": "照片直出套用", "ja": "静止画 JPEG"}},
            {"row": 4, "id": "lut_live", "kind": "toggle",
             "labels": {"en": "Live Photo Video", "zh-CN": "实况视频应用", "zh-TW": "實況影片套用", "ja": "ライブ動画"}},
            {"row": 5, "id": "lut_clear", "kind": "action",
             "labels": {"en": "Clear Active LUT", "zh-CN": "清除当前 LUT", "zh-TW": "清除目前 LUT", "ja": "LUT を解除"}},
            {"row": 6, "id": "lut_reset_pool", "kind": "action",
             "labels": {"en": "Reset Preview Pool", "zh-CN": "重置预览缓冲", "zh-TW": "重設預覽緩衝", "ja": "プレビュー再初期化"}},
            {"row": 7, "id": "lut_active_info", "kind": "info",
             "labels": {"en": "Active", "zh-CN": "当前", "zh-TW": "目前", "ja": "現在"}},
        ],
    },
    4: {
        "name": "VIEW_C64",
        "title": {"en": "C64 Slots", "zh-CN": "C64 滤镜槽", "zh-TW": "C64 濾鏡槽", "ja": "C64 枠"},
        "rows": [
            {"row": 0, "id": "c64_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "c64_limit", "kind": "cycle",
             "labels": {"en": "C64 Slot Limit", "zh-CN": "C64 槽位上限", "zh-TW": "C64 槽位上限", "ja": "C64 上限"}},
            {"row": 2, "id": "c64_pref_card", "kind": "cycle",
             "labels": {"en": "Preferred Card", "zh-CN": "首选存储卡", "zh-TW": "首選記憶卡", "ja": "優先カード"}},
            {"row": 3, "id": "c64_sync", "kind": "action",
             "labels": {"en": "Sync C64 to Card", "zh-CN": "立即同步到存储卡", "zh-TW": "立即同步到記憶卡", "ja": "カードへ同期"}},
            {"row": 4, "id": "c64_slots_info", "kind": "info",
             "labels": {"en": "Slots", "zh-CN": "已载入", "zh-TW": "已載入", "ja": "読込数"}},
            {"row": 5, "id": "c64_active_card", "kind": "info",
             "labels": {"en": "Active Card", "zh-CN": "活动存储卡", "zh-TW": "活動記憶卡", "ja": "使用カード"}},
        ],
    },
    5: {
        "name": "VIEW_DIAG",
        "title": {"en": "Diagnostics & Reset", "zh-CN": "诊断与恢复默认", "zh-TW": "系統與恢復預設", "ja": "情報と初期化"},
        "rows": [
            {"row": 0, "id": "diag_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "diag_firmware", "kind": "info",
             "labels": {"en": "Firmware", "zh-CN": "固件", "zh-TW": "韌體", "ja": "ファーム"}},
            {"row": 2, "id": "diag_saves", "kind": "info",
             "labels": {"en": "Config Saves", "zh-CN": "配置保存", "zh-TW": "設定儲存", "ja": "設定保存"}},
            {"row": 3, "id": "diag_lp_fs_xm6", "kind": "info",
             "labels": {"en": "LP/FS/XM6", "zh-CN": "LP/FS/XM6", "zh-TW": "LP/FS/XM6", "ja": "LP/FS/XM6"}},
            {"row": 4, "id": "diag_lut_c64_usb", "kind": "info",
             "labels": {"en": "LUT/C64/USB", "zh-CN": "LUT/C64/USB", "zh-TW": "LUT/C64/USB", "ja": "LUT/C64/USB"}},
            {"row": 5, "id": "diag_reset_all", "kind": "armed_action",
             "labels": {"en": "Reset All Defaults", "zh-CN": "恢复全部默认设置", "zh-TW": "恢復全部預設值", "ja": "全設定を初期化"}},
        ],
    },
    6: {
        "name": "VIEW_SQ",
        "title": {"en": "Slow & Quick (S&Q)", "zh-CN": "慢与快动作 (S&Q)", "zh-TW": "慢與快動作 (S&Q)", "ja": "スロー&クイック (S&Q)"},
        "rows": [
            {"row": 0, "id": "sq_back", "kind": "back",
             "labels": {"en": "< Back", "zh-CN": "< 返回上一级", "zh-TW": "< 返回上一層", "ja": "< 戻る"}},
            {"row": 1, "id": "sq_master", "kind": "toggle",
             "labels": {"en": "S&Q Master", "zh-CN": "S&Q 总开关", "zh-TW": "S&Q 總開關", "ja": "S&Q 全体"}},
            {"row": 2, "id": "sq_active_mode", "kind": "cycle",
             "labels": {"en": "Active Mode", "zh-CN": "当前模式", "zh-TW": "目前模式", "ja": "現在モード"}},
            {"row": 3, "id": "sq_reset_mode", "kind": "action",
             "labels": {"en": "Reset Mode to Off", "zh-CN": "重置当前模式 (关闭)", "zh-TW": "重設目前模式 (關閉)", "ja": "S&Q を OFF に戻す"}},
            {"row": 4, "id": "sq_g2_bind", "kind": "info",
             "labels": {"en": "Hotkey (g2)", "zh-CN": "快捷键 (g2)", "zh-TW": "快捷鍵 (g2)", "ja": "ボタン (g2)"}},
            {"row": 5, "id": "sq_g1_bind", "kind": "info",
             "labels": {"en": "i-Menu (g1)", "zh-CN": "i 菜单 (g1)", "zh-TW": "i 選單 (g1)", "ja": "i メニュー (g1)"}},
            {"row": 6, "id": "sq_stats", "kind": "info",
             "labels": {"en": "Stats", "zh-CN": "统计", "zh-TW": "統計", "ja": "回数"}},
        ],
    },
}

COMPANION_PAGES: dict[int, str] = {
    0x0297: "Setup Menu (Row 0 -> Z8 Extensions 0x05D5)",
    0x05D5: "Z8 Extensions (In-page Views 0..6)",
    0x0019: "Photo Shooting Menu (Row 47 -> Select 3D LUT 0x05D6)",
    0x05D6: "Select 3D LUT (.cube Browser / PhotoMenuCtx)",
    0x00FE: "Video Recording Menu (Row 45 -> S&Q 0x0551)",
    0x0551: "Slow & Quick Motion (S&Q Native Video Subpage)",
    0x05D8: "Video i-Menu (Tile 10 S&Q Banner)",
    0x01F4: "g1 Customize i-Menu Grid",
    0x01F5: "g1 Select i-Menu Item",
    0x01F6: "g2 Custom Controls Grid",
    0x0235: "g2 Select Control Function",
    0x017E: "Custom Settings Group a (Row 17 -> sp-af)",
}

SQ_MODE_NAMES = {
    0: "Off", 1: "Slow->24p", 2: "Slow->25p", 3: "Slow->30p",
    4: "Slow->50p", 5: "Slow->60p", 6: "Fast 2x", 7: "Fast 4x",
    8: "Fast 8x", 9: "Fast 12x", 10: "Fast 24x", 11: "Fast 30x",
}


def total_schema_rows() -> int:
    return sum(len(v["rows"]) for v in EXT_MENU_SCHEMA.values())


# ============================================================================
# IEEE 802.3 CRC-32 Validators for ExtCfgCtx Sub-Blocks
# ============================================================================
def crc32_ieee(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def validate_std_cfg_crc32(blob: bytes, expected_magic: int, expected_bytes: int) -> dict[str, Any]:
    """Validate canonical Zero-Fenestra config block (magic/ver/bytes/seq/crc32@+12)."""
    if len(blob) != expected_bytes:
        return {"valid": False, "reason": f"len={len(blob)} expected={expected_bytes}"}
    magic, ver, sz, seq, stored_crc = struct.unpack_from("<IHHII", blob, 0)
    zeroed = bytearray(blob)
    zeroed[12:16] = b"\x00\x00\x00\x00"
    calc_crc = crc32_ieee(bytes(zeroed))
    magic_ok = (magic == expected_magic)
    size_ok = (sz == expected_bytes)
    crc_ok = (stored_crc == calc_crc)
    return {
        "valid": bool(magic_ok and size_ok and crc_ok),
        "magic": hex(magic),
        "magic_ok": magic_ok,
        "version": ver,
        "bytes": sz,
        "seq": seq,
        "stored_crc32": hex(stored_crc),
        "calc_crc32": hex(calc_crc),
        "crc_ok": crc_ok,
    }


def validate_flp1_cfg_crc32(blob: bytes) -> dict[str, Any]:
    """Validate 64-byte FLP1 Live Photo dual-slot file (CRC-32 at +60 over [0..60))."""
    if len(blob) != 64:
        return {"valid": False, "reason": f"len={len(blob)} expected=64"}
    magic, ver, model, sz = struct.unpack_from("<4I", blob, 0)
    stored_crc = struct.unpack_from("<I", blob, 60)[0]
    calc_crc = crc32_ieee(blob[:60])
    ok = (magic == MAGIC_FLP1 and ver == 1 and sz == 64 and stored_crc == calc_crc)
    return {
        "valid": ok,
        "magic": hex(magic),
        "version": ver,
        "model": hex(model),
        "bytes": sz,
        "stored_crc32": hex(stored_crc),
        "calc_crc32": hex(calc_crc),
        "crc_ok": (stored_crc == calc_crc),
    }


# ============================================================================
# Layer 2, Layer 3, Layer 4 Read-Only Decoders
# ============================================================================
def decode_ext_ui_ctx(rm: ReadOnlyReader, ext_ui_ptr: int) -> dict[str, Any]:
    """Layer 2a: Decode ExtUiCtx ('NFU1') and exact highlighted cursor_row = page+0x32 + page+0x58."""
    va = to_raw_dram(ext_ui_ptr, 72)
    if not va:
        return {"present": False, "active": False}
    raw = rm.read(va, 72)
    magic = struct.unpack_from("<I", raw, 0)[0]
    if magic != MAGIC_EXT_UI:
        return {"present": False, "active": False, "magic": hex(magic)}
    page_ptr = struct.unpack_from("<Q", raw, 8)[0]
    active, epoch, timer_epoch, view, lang, bound, root_focus = struct.unpack_from("<7I", raw, 16)
    root_row, root_scroll = struct.unpack_from("<HH", raw, 44)
    reset_armed, reset_done, row_count, last_hash = struct.unpack_from("<4I", raw, 56)

    cursor_row = 0
    page_top = 0
    page_off = 0
    page_va = to_raw_dram(page_ptr, 0x60)
    if active and page_va:
        pb = rm.read(page_va, 0x60)
        page_top = struct.unpack_from("<H", pb, 0x32)[0]
        page_off = struct.unpack_from("<H", pb, 0x58)[0]
        cursor_row = page_top + page_off

    schema_view = EXT_MENU_SCHEMA.get(view)
    row_meta = None
    if schema_view and 0 <= cursor_row < len(schema_view["rows"]):
        row_meta = schema_view["rows"][cursor_row]

    return {
        "present": True,
        "ptr": hex(va),
        "magic": hex(magic),
        "page_ptr": hex(page_ptr),
        "active": bool(active),
        "epoch": epoch,
        "timer_epoch": timer_epoch,
        "view": view,
        "view_name": EXT_VIEW_NAMES.get(view, f"VIEW_{view}"),
        "language": lang,
        "lang_label": EXT_LANG_NAMES.get(lang, hex(lang)),
        "bound": bool(bound),
        "root_focus": root_focus,
        "root_row": root_row,
        "root_scroll": root_scroll,
        "reset_armed": bool(reset_armed),
        "reset_done": bool(reset_done),
        "row_count": row_count,
        "last_hash": hex(last_hash),
        "cursor_row": cursor_row,
        "page_scroll_top": page_top,
        "page_rel_offset": page_off,
        "cursor_item_id": row_meta["id"] if row_meta else None,
        "cursor_item_kind": row_meta["kind"] if row_meta else None,
    }


def decode_photo_menu_ctx(rm: ReadOnlyReader) -> dict[str, Any]:
    """Layer 2b: Decode PhotoMenuCtx ('PMNU' @ *(0xA11640000 + 24)) for Page 0x05D6 Select 3D LUT."""
    if rm.u32(V71R7_DRAM_ANCHOR_VA) != MAGIC_ANCHOR:
        return {"present": False}
    p_raw = rm.u64(V71R7_DRAM_ANCHOR_VA + 24)
    va = to_raw_dram(p_raw, 3760)
    if not va:
        return {"present": False, "ptr": hex(p_raw)}
    hdr = rm.read(va, 80)
    magic, sz = struct.unpack_from("<II", hdr, 0)
    if magic != MAGIC_PHOTO_MENU:
        return {"present": False, "ptr": hex(va), "magic": hex(magic)}
    ui_active = struct.unpack_from("<I", hdr, OFF_PMNU_UI_ACTIVE)[0]
    ui_in_folder = struct.unpack_from("<I", hdr, OFF_PMNU_UI_IN_FOLDER)[0]
    w_phase = rm.u32(va + OFF_PMNU_WORKER_TASK_PHASE)
    name_raw = rm.read(va + OFF_PMNU_WORKER_NAME, 64)
    active_cube = name_raw.split(b"\x00", 1)[0].decode("ascii", errors="replace")
    return {
        "present": True,
        "ptr": hex(va),
        "magic": hex(magic),
        "size": sz,
        "ui_active": bool(ui_active),
        "ui_in_folder": bool(ui_in_folder),
        "worker_task_phase": w_phase,
        "active_cube_name": active_cube,
    }


def _decode_utf16le_z(raw: bytes) -> str:
    n = len(raw) & ~1
    end = n
    for i in range(0, n, 2):
        if raw[i] == 0 and raw[i + 1] == 0:
            end = i
            break
    return raw[:end].decode("utf-16-le", errors="replace")


def read_live_widget_strings(rm: ReadOnlyReader, *, max_slots: int = TEXT_SLOT_COUNT) -> dict[str, Any]:
    """Layer 3: Read Nikon live UTF-16LE widget text slots 0xFC..0x10A (odd-address safe)."""
    count = max(1, min(max_slots, TEXT_SLOT_COUNT))
    table_raw = rm.read(ADDR_TEXT_RECORD_TABLE + 24 * TEXT_SLOT_BASE, 24 * count)
    rows: list[dict[str, Any]] = []
    badge = ""
    for slot in range(count):
        rec = table_raw[slot * 24 : (slot + 1) * 24]
        buf_ptr_raw = struct.unpack_from("<Q", rec, 8)[0]
        va = to_raw_dram(buf_ptr_raw, 160)
        text = ""
        if va:
            # Byte-level FXP2 read safely handles odd-aligned pointers (e.g. 0xA032C893F)
            raw_u16 = rm.read(va, 160)
            text = _decode_utf16le_z(raw_u16)
        if slot == 14:
            badge = text
        else:
            rows.append({
                "slot": slot,
                "text_id": hex(TEXT_SLOT_BASE + slot),
                "buf_ptr": hex(buf_ptr_raw),
                "odd_aligned": bool(buf_ptr_raw & 1),
                "text": text,
            })
    return {"rows": rows, "header_badge": badge}


def decode_ext_cfg_ctx(rm: ReadOnlyReader, ext_cfg_ptr: int) -> dict[str, Any]:
    """Layer 4: Decode ExtCfgCtx ('NFC1', 1,152 B) and IEEE CRC-32 validate all sub-configs."""
    va = to_raw_dram(ext_cfg_ptr, EXT_CFG_HEAD_BYTES)
    if not va:
        return {"present": False, "all_crc_valid": False}
    raw = rm.read(va, EXT_CFG_HEAD_BYTES)
    return parse_ext_cfg_bytes(raw, ptr_va=va)


def parse_ext_cfg_bytes(raw: bytes, *, ptr_va: int = 0) -> dict[str, Any]:
    """Pure offline/online parser & IEEE CRC-32 validator for the 1,152 B ExtCfgCtx head."""
    if len(raw) < EXT_CFG_HEAD_BYTES:
        return {"present": False, "all_crc_valid": False, "reason": f"short_read_{len(raw)}"}
    magic, probed = struct.unpack_from("<II", raw, 0)
    if magic != MAGIC_EXT_CFG:
        return {"present": False, "all_crc_valid": False, "magic": hex(magic)}

    lp_req, lp_mute, lp_pb_key, lp_slot, lp_storage = struct.unpack_from("<5B", raw, OFF_LP_REQ)
    lp_gen = struct.unpack_from("<Q", raw, OFF_LP_GEN)[0]

    fs_blob = raw[OFF_FS_CFG : OFF_FS_CFG + 64]
    rec_blob = raw[OFF_REC_TBL : OFF_REC_TBL + 776]
    lut_blob = raw[OFF_LUT_CFG : OFF_LUT_CFG + 32]
    sc_drv_blob = raw[OFF_SC_DRV : OFF_SC_DRV + 32]
    sc_sel_blob = raw[OFF_SC_SEL : OFF_SC_SEL + 64]
    pt_blob = raw[OFF_PT_CFG : OFF_PT_CFG + 32]
    sq_blob = raw[OFF_SQ_CFG : OFF_SQ_CFG + 32]

    crcs = {
        "fs_cfg": validate_std_cfg_crc32(fs_blob, MAGIC_ZFS1, 64),
        "rec_tbl": validate_std_cfg_crc32(rec_blob, MAGIC_ZFR1, 776),
        "lut_cfg": validate_std_cfg_crc32(lut_blob, MAGIC_ZLT1, 32),
        "sc_drv_cfg": validate_std_cfg_crc32(sc_drv_blob, MAGIC_ZSC1, 32),
        "sc_sel_cfg": validate_std_cfg_crc32(sc_sel_blob, MAGIC_ZSL1, 64),
        "pt_cfg": validate_std_cfg_crc32(pt_blob, MAGIC_ZPT1, 32),
        "sq_cfg": validate_std_cfg_crc32(sq_blob, MAGIC_ZSQ1, 32),
    }

    # Note: on boots before a subsystem config has been initialized/written, a sub-struct
    # may still be zeroed; count both initialized-valid and corrupted-nonzero separately!
    corrupted: list[str] = []
    valid_count = 0
    zero_count = 0
    for name, info in crcs.items():
        if info["valid"]:
            valid_count += 1
        elif info.get("magic") == "0x0":
            zero_count += 1
        else:
            corrupted.append(name)

    # Count bound slots in 95-slot FLMREC ('ZFR1') table (16 B header + 95 x 8 B slots)
    bound_recipes: list[dict[str, Any]] = []
    if crcs["rec_tbl"]["magic_ok"]:
        for slot_i in range(95):
            e_off = 16 + slot_i * 8
            flags = rec_blob[e_off]
            if flags != 0:
                bound_recipes.append({
                    "slot": slot_i,
                    "flags": flags,
                    "film_style": rec_blob[e_off + 1],
                    "zf_intensity": rec_blob[e_off + 2],
                    "zf_size": rec_blob[e_off + 3],
                    "hdf_level": rec_blob[e_off + 5],
                    "hdf_style": rec_blob[e_off + 6],
                })

    hdf_style = fs_blob[30]
    return {
        "present": True,
        "ptr": hex(ptr_va) if ptr_va else None,
        "magic": hex(magic),
        "probed": bool(probed),
        "all_crc_valid": (len(corrupted) == 0 and valid_count > 0),
        "crc_valid_count": valid_count,
        "crc_zero_uninit_count": zero_count,
        "crc_corrupted": corrupted,
        "crc_checks": crcs,
        "live_photo": {
            "req": lp_req, "mute": lp_mute, "pb_key": lp_pb_key,
            "slot": lp_slot, "storage": lp_storage, "gen": lp_gen,
        },
        "filmsim": {
            "film_style": fs_blob[16],
            "zf_intensity": fs_blob[17],
            "zf_size": fs_blob[18],
            "zf_blur_mode": fs_blob[19],
            "hdf_level": fs_blob[25],
            "hdf_style": hdf_style,
            "hdf_style_name": HDF_STYLE_NAMES.get(hdf_style, f"style_{hdf_style}"),
            "live_link": fs_blob[26],
            "apply_mode": fs_blob[27],
            "xm6_mode": fs_blob[28],
            "wysiwyg_preview": fs_blob[29],
            "raw_64b_hex": fs_blob.hex(),
        },
        "flmrec": {
            "bound_count": len(bound_recipes),
            "bound_slots": bound_recipes[:16],
        },
        "lut": {
            "master_on": lut_blob[16],
            "preview_on": lut_blob[17],
            "still_on": lut_blob[18],
            "live_on": lut_blob[19],
        },
        "slotcard": {
            "drive_mode": sc_drv_blob[16],
        },
        "portrait": {
            "portrait_on": pt_blob[16],
        },
        "sq": {
            "master_on": sq_blob[16] if len(sq_blob) >= 20 else 0,
            "mode": sq_blob[17] if len(sq_blob) >= 20 else 0,
            "mute_on": sq_blob[18] if len(sq_blob) >= 20 else 0,
        },
    }


def match_live_widgets_to_schema(ext_ui: dict[str, Any], widgets: dict[str, Any]) -> dict[str, Any]:
    """Compare Layer 3 live rendered UTF-16LE rows against EXT_MENU_SCHEMA for active view."""
    view = int(ext_ui.get("view", 0))
    schema = EXT_MENU_SCHEMA.get(view)
    if not ext_ui.get("active") or not schema:
        return {"active": False, "matched": 0, "expected": 0, "mismatches": []}

    lang = ext_ui.get("lang_label", "zh-CN")
    if lang not in ("en", "zh-CN", "zh-TW", "ja"):
        lang = "en"
    rendered = widgets.get("rows") or []
    matched = 0
    mismatches: list[dict[str, Any]] = []
    row_details: list[dict[str, Any]] = []
    row_limit = min(len(schema["rows"]), int(ext_ui.get("row_count") or len(schema["rows"])))

    for spec in schema["rows"][:row_limit]:
        r_idx = spec["row"]
        expected_prefix = spec["labels"].get(lang) or spec["labels"]["en"]
        actual = rendered[r_idx]["text"] if r_idx < len(rendered) else ""
        # Match if expected prefix or any of the 4 language labels appears in rendered text
        ok = bool(expected_prefix and (expected_prefix in actual or any(lbl in actual for lbl in spec["labels"].values())))
        if ok:
            matched += 1
        else:
            mismatches.append({"row": r_idx, "id": spec["id"], "expected": expected_prefix, "actual": actual})
        row_details.append({
            "row": r_idx,
            "id": spec["id"],
            "kind": spec["kind"],
            "highlighted": (r_idx == ext_ui.get("cursor_row")),
            "rendered_text": actual,
            "schema_match": ok,
        })

    return {
        "active": True,
        "view": view,
        "view_name": schema["name"],
        "lang": lang,
        "header_badge": widgets.get("header_badge", ""),
        "cursor_row": ext_ui.get("cursor_row", 0),
        "matched": matched,
        "expected": row_limit,
        "all_matched": (matched == row_limit and row_limit > 0),
        "mismatches": mismatches,
        "rows": row_details,
    }


def inspect_ext_menu_full(rm: ReadOnlyReader) -> dict[str, Any]:
    """Execute complete 4-layer read-only inspection of Z8 Extensions (Page 0x05D5) & companions."""
    menu = decode_menu_state(rm)
    nf_ctrl = decode_nf_ctrl(rm)
    ext_cfg_ptr = int(nf_ctrl.get("ext_cfg_ctx", "0x0"), 16)
    ext_ui_ptr = int(nf_ctrl.get("ext_ui_ctx", "0x0"), 16)

    ext_ui = decode_ext_ui_ctx(rm, ext_ui_ptr)
    photo_menu = decode_photo_menu_ctx(rm)
    ext_cfg = decode_ext_cfg_ctx(rm, ext_cfg_ptr)
    sq_rt = decode_sq_state(rm)
    slots_limit_hw = rm.u32(ADDR_SLOTS_LIMIT_VA)
    portrait_gate_hw = rm.u32(ADDR_PORTRAIT_GATE_VA)

    widgets: dict[str, Any] = {"rows": [], "header_badge": ""}
    schema_audit: dict[str, Any] = {"active": False, "matched": 0, "expected": 0, "mismatches": []}
    if ext_ui.get("active"):
        widgets = read_live_widget_strings(rm)
        schema_audit = match_live_widgets_to_schema(ext_ui, widgets)

    # Cross-layer consistency checks (always valid even when Page 0x05D5 is closed!)
    cross_checks = {
        "nf_ctrl_magic_ok": bool(nf_ctrl.get("magic_ok")),
        "ext_cfg_crc_ok": bool(ext_cfg.get("all_crc_valid")),
        "portrait_gate_synced": (portrait_gate_hw == nf_ctrl.get("portrait_on", 0)),
        "c64_limit_synced": (slots_limit_hw == nf_ctrl.get("c64_limit", 9)),
        "cfg_saves_err_zero": (nf_ctrl.get("cfg_saves_err", 0) == 0),
    }

    return {
        "schema_views": len(EXT_MENU_SCHEMA),
        "schema_total_rows": total_schema_rows(),
        "layer1_menu_stack": menu,
        "layer2_ext_ui": ext_ui,
        "layer2_photo_menu": photo_menu,
        "layer3_live_widgets": widgets if ext_ui.get("active") else None,
        "layer3_schema_match": schema_audit,
        "layer4_ext_cfg": ext_cfg,
        "layer4_nf_ctrl": nf_ctrl,
        "layer4_sq_runtime": sq_rt,
        "layer4_hw_gates": {
            "slots_limit_va": hex(ADDR_SLOTS_LIMIT_VA),
            "slots_limit_val": slots_limit_hw,
            "portrait_gate_va": hex(ADDR_PORTRAIT_GATE_VA),
            "portrait_gate_val": portrait_gate_hw,
        },
        "cross_layer_checks": cross_checks,
        "all_cross_checks_ok": all(cross_checks.values()),
    }


# ============================================================================
# Mode 2 HIL Zero-Button Controller (caps & 0x200) & Mode 1 Reactive Audit
# ============================================================================
class HilController:
    """Mode 2 zero-button virtual key/dial injector & GUI-thread ExtCfg controller."""

    def __init__(self, client: Client, rm: ReadOnlyReader, *, blackbox: Any = None):
        self.client = client
        self.rm = rm
        self.blackbox = blackbox
        self.supported = bool(client.capabilities & NF_PTP_HIL_CAP_BIT)

    def _require(self) -> None:
        if not self.supported:
            raise RuntimeError(
                "Mode 2 HIL extension (NF_PTP_OP_HIL_EXT, caps & 0x200) is not advertised by this firmware."
            )

    def _sleep(self, sec: float, step: str = "hil_menu", action: str = "wait") -> None:
        if self.blackbox is not None:
            self.blackbox.sleep_monitored(sec, interval_ms=40.0, step_name=step, action_detail=action)
        else:
            time.sleep(sec)

    def disarm_key_inject(self, *, step: str = "hil_menu") -> None:
        """Cleanly reset HIL_STATE.btn1/btn2 to 0xFF with minimal 20 ms no-op hold."""
        if not self.supported:
            return
        try:
            req = struct.pack("<IBBbbII", HIL_SUBOP_KEY_INJECT, 0xFF, 0xFF, 0, 0, 20, 0)
            self.client.query(NF_PTP_OP_HIL_EXT, req)
            self._sleep(0.03, step=step, action="key_disarm")
        except Exception:
            pass

    def key_inject(
        self,
        key_name: str | int,
        *,
        key2_name: str | int | None = None,
        hold_ms: int = 75,
        settle_s: float = 0.22,
        step: str = "hil_menu",
    ) -> dict[str, Any]:
        """Inject a hardware-auto-expiring virtual physical button press at 0x41020884."""
        self._require()
        b1 = MCU_KEYS[key_name] if isinstance(key_name, str) and key_name in MCU_KEYS else int(key_name)
        b2 = (
            0xFF
            if key2_name is None
            else (MCU_KEYS[key2_name] if isinstance(key2_name, str) and key2_name in MCU_KEYS else int(key2_name))
        )
        req = struct.pack("<IBBbbII", HIL_SUBOP_KEY_INJECT, b1, b2, 0, 0, int(hold_ms), 0)
        resp = self.client.query(NF_PTP_OP_HIL_EXT, req)
        magic, seq, h_ms, cnt = struct.unpack_from("<4I", resp, 0)
        self._sleep(max(hold_ms / 1000.0 + 0.05, settle_s), step=step, action=f"key_{key_name}")
        return {"key": key_name, "magic": hex(magic), "seq": seq, "hold_ms": h_ms, "inject_count": cnt}

    def dial_inject(
        self,
        main_dial: int = 0,
        sub_dial: int = 0,
        *,
        hold_ms: int = 60,
        settle_s: float = 0.18,
        step: str = "hil_menu",
    ) -> dict[str, Any]:
        self._require()
        req = struct.pack("<IBBbbII", HIL_SUBOP_KEY_INJECT, 0xFF, 0xFF, int(main_dial), int(sub_dial), int(hold_ms), 0)
        resp = self.client.query(NF_PTP_OP_HIL_EXT, req)
        magic, seq, h_ms, cnt = struct.unpack_from("<4I", resp, 0)
        self._sleep(settle_s, step=step, action="dial_inject")
        return {"main_dial": main_dial, "sub_dial": sub_dial, "seq": seq, "inject_count": cnt}

    def ext_cfg_snapshot_raw(self) -> bytes:
        self._require()
        req = struct.pack("<II", HIL_SUBOP_EXT_CFG_OP, HIL_CFG_SNAPSHOT)
        return self.client.query(NF_PTP_OP_HIL_EXT, req)

    def ext_cfg_apply(self, cmd: int, payload: bytes = b"") -> dict[str, Any]:
        self._require()
        req = struct.pack("<II", HIL_SUBOP_EXT_CFG_OP, int(cmd)) + payload
        resp = self.client.query(NF_PTP_OP_HIL_EXT, req)
        magic, rcmd, dirty, ok_cnt = struct.unpack_from("<4I", resp, 0)
        return {"magic": hex(magic), "cmd": rcmd, "save_dirty_mask": hex(dirty), "cfg_saves_ok": ok_cnt}

    def snapshot_ext_cfg_for_restore(self) -> dict[str, Any]:
        """Capture current ExtCfgCtx values before Mode 2 mutations so finally: restores 100%."""
        full = inspect_ext_menu_full(self.rm)
        cfg = full["layer4_ext_cfg"]
        return {
            "live": dict(cfg.get("live_photo") or {}),
            "filmsim_raw_64b": (cfg.get("filmsim") or {}).get("raw_64b_hex", ""),
            "lut": dict(cfg.get("lut") or {}),
            "portrait_on": int((cfg.get("portrait") or {}).get("portrait_on", 0)),
            "sq": dict(cfg.get("sq") or {}),
            "c64_limit": int((full["layer4_nf_ctrl"]).get("c64_limit", 9)),
            "pref_drive": int((full["layer4_nf_ctrl"]).get("preferred_drive", 0)),
        }

    def restore_ext_cfg_snapshot(self, snap: dict[str, Any]) -> dict[str, Any]:
        """Restore every ExtCfgCtx subsystem atomically via GUI-thread HIL_SUBOP_EXT_CFG_OP."""
        self._require()
        restored: list[str] = []
        lp = snap.get("live") or {}
        if lp:
            self.ext_cfg_apply(HIL_CFG_APPLY_LIVE, bytes([lp.get("req", 0), lp.get("mute", 0), lp.get("pb_key", 0)]))
            self.ext_cfg_apply(HIL_CFG_APPLY_LP_STORE, bytes([lp.get("storage", 0)]))
            restored.append("live_photo")
        fs_hex = snap.get("filmsim_raw_64b", "")
        if len(fs_hex) == 128:
            self.ext_cfg_apply(HIL_CFG_APPLY_FILMSIM, bytes.fromhex(fs_hex))
            restored.append("filmsim")
        lut = snap.get("lut") or {}
        if lut:
            self.ext_cfg_apply(
                HIL_CFG_APPLY_LUT,
                bytes([lut.get("master_on", 0), lut.get("preview_on", 0), lut.get("still_on", 0), lut.get("live_on", 0)]),
            )
            restored.append("lut")
        self.ext_cfg_apply(HIL_CFG_APPLY_PORTRAIT, bytes([1 if snap.get("portrait_on") else 0]))
        restored.append("portrait")
        sq = snap.get("sq") or {}
        if sq:
            self.ext_cfg_apply(HIL_CFG_APPLY_SQ_MSTR, bytes([1 if sq.get("master_on") else 0]))
            self.ext_cfg_apply(HIL_CFG_APPLY_SQ_MODE, bytes([sq.get("mode", 0), sq.get("mute_on", 0)]))
            restored.append("sq")
        if snap.get("c64_limit") in (9, 32, 64):
            self.ext_cfg_apply(HIL_CFG_APPLY_C64_LIM, bytes([snap["c64_limit"]]))
            restored.append("c64_limit")
        self.ext_cfg_apply(HIL_CFG_APPLY_PREF_DRV, bytes([snap.get("pref_drive", 0)]))
        restored.append("pref_drive")
        self._sleep(0.35, step="hil_restore", action="ext_cfg_flush")
        return {"restored": restored}

    def navigate_to_ext_menu(self, *, step: str = "12_ext_menu_walk") -> dict[str, Any]:
        """Navigate cleanly from shooting/any menu into Page 0x05D5 (Z8 Extensions VIEW_ROOT)."""
        self._require()
        # 1. If already inside 0x05D5, return to VIEW_ROOT
        st = inspect_ext_menu_full(self.rm)
        if st["layer2_ext_ui"].get("active"):
            for _ in range(4):
                if st["layer2_ext_ui"].get("view") == 0:
                    return {"ok": True, "reached_page": "0x5d5", "view": 0}
                self.key_inject("left", step=step)
                st = inspect_ext_menu_full(self.rm)

        # 2. Ensure main menu is open (detect event-driven STM32 SPI idle immediately)
        pid_before = int(st["layer1_menu_stack"]["page_id"])
        if pid_before != 0x05D5:
            first_key = "menu" if pid_before in (0, 0x05D7) else "left"
            k0 = self.key_inject(first_key, settle_s=0.35, step=step)
            k_probe = self.key_inject(0xFF, hold_ms=20, settle_s=0.03, step=step)
            st = inspect_ext_menu_full(self.rm)
            pid_after = int(st["layer1_menu_stack"]["page_id"])
            if pid_after == pid_before and int(k_probe.get("inject_count", 0)) == int(k0.get("inject_count", 0)):
                self.disarm_key_inject(step=step)
                return {
                    "ok": False,
                    "spi_idle": True,
                    "reached_page": st["layer1_menu_stack"]["page_hex"],
                    "view": st["layer2_ext_ui"].get("view"),
                }

        # 3. Walk back to Setup Menu (0x0297) or tab bar and open Row 0 -> 0x05D5
        for _ in range(16):
            pid = st["layer1_menu_stack"]["page_id"]
            if pid == 0x05D5 and st["layer2_ext_ui"].get("active"):
                return {"ok": True, "reached_page": "0x5d5", "view": st["layer2_ext_ui"]["view"]}
            if pid == 0x0297:
                # Move cursor to Row 0 ("Z8 Extensions") and enter
                sel = int(st["layer1_menu_stack"].get("selected", 0))
                if sel > 0:
                    for _ in range(min(sel, 46)):
                        self.key_inject("up", hold_ms=55, settle_s=0.14, step=step)
                        cur = decode_menu_state(self.rm)
                        if cur["selected"] == 0:
                            break
                self.key_inject("ok", settle_s=0.30, step=step)
                st = inspect_ext_menu_full(self.rm)
                continue
            if pid == 1:
                # Main menu left tab bar: Setup tab (wrench) is tab index 4 (0-based)
                sel = int(st["layer1_menu_stack"].get("selected", 0))
                if sel == 4:
                    self.key_inject("right", settle_s=0.25, step=step)
                elif sel < 4:
                    self.key_inject("down", settle_s=0.18, step=step)
                else:
                    self.key_inject("up", settle_s=0.18, step=step)
                st = inspect_ext_menu_full(self.rm)
                continue
            # Exit unknown sub-page leftward toward tab bar
            self.key_inject("left", settle_s=0.22, step=step)
            st = inspect_ext_menu_full(self.rm)

        return {
            "ok": bool(st["layer2_ext_ui"].get("active")),
            "reached_page": st["layer1_menu_stack"]["page_hex"],
            "view": st["layer2_ext_ui"].get("view"),
        }

    def _wait_ext_cfg_settled(self, *, timeout_s: float = 0.8, step: str = "12_ext_menu_walk") -> None:
        """Wait for CPU2 worker to flush deferred ExtCfgCtx CRC-32 updates (needed when WYSIWYG=1)."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                if decode_nf_ctrl(self.rm).get("save_dirty_mask") == "0x0":
                    return
            except Exception:
                return
            self._sleep(0.05, step=step, action="wait_ext_cfg_crc")

    def run_rpc_7view_sweep(
        self,
        *,
        step: str = "12_ext_menu_walk",
        run_xm6_selftest: bool = True,
    ) -> dict[str, Any]:
        """Hands-free 7-view / hardware-gate sweep over HIL_SUBOP_EXT_CFG_OP when STM32 SPI is idle."""
        self._require()
        views_verified: dict[str, Any] = {}

        # 1. VIEW_ROOT + Portrait hardware gate inline toggle (0xA116D3480)
        p_before = int(self.rm.u32(ADDR_PORTRAIT_GATE_VA))
        p_flip = 0 if p_before else 1
        self.ext_cfg_apply(HIL_CFG_APPLY_PORTRAIT, bytes([p_flip]))
        self._sleep(0.08, step=step, action="rpc_portrait_toggle")
        p_toggled = int(self.rm.u32(ADDR_PORTRAIT_GATE_VA))
        self.ext_cfg_apply(HIL_CFG_APPLY_PORTRAIT, bytes([1 if p_before else 0]))
        self._wait_ext_cfg_settled(step=step)
        p_back = int(self.rm.u32(ADDR_PORTRAIT_GATE_VA))
        portrait_res = {
            "before": p_before,
            "toggled": p_toggled,
            "restored": p_back,
            "ok": (p_toggled != p_before and p_back == p_before),
        }
        st_root = inspect_ext_menu_full(self.rm)
        root_crc_ok = bool(st_root["layer4_ext_cfg"].get("all_crc_valid"))
        views_verified["VIEW_ROOT"] = {
            "mode": "rpc",
            "portrait_gate_ok": portrait_res["ok"],
            "all_crc_valid": root_crc_ok,
            "ok": bool(portrait_res["ok"] and root_crc_ok),
        }

        # 2. VIEW_LIVE: toggle pb_key (0 <-> 9) via HIL_CFG_APPLY_LIVE
        lp0 = dict(st_root["layer4_ext_cfg"].get("live_photo") or {})
        lp_pb0 = int(lp0.get("pb_key", 0))
        lp_pb1 = 0 if lp_pb0 != 0 else 9
        self.ext_cfg_apply(HIL_CFG_APPLY_LIVE, bytes([int(lp0.get("req", 0)), int(lp0.get("mute", 0)), lp_pb1]))
        self._sleep(0.08, step=step, action="rpc_live_apply")
        st_live = inspect_ext_menu_full(self.rm)
        lp1 = dict(st_live["layer4_ext_cfg"].get("live_photo") or {})
        views_verified["VIEW_LIVE"] = {
            "mode": "rpc",
            "pb_key_before": lp_pb0,
            "pb_key_after": int(lp1.get("pb_key", -1)),
            "ok": (int(lp1.get("pb_key", -1)) == lp_pb1 and bool(st_live["layer4_ext_cfg"].get("all_crc_valid"))),
        }

        # 3. VIEW_FILMSIM + real XM6 4/4 hardware self-test
        fs_hex = (st_live["layer4_ext_cfg"].get("filmsim") or {}).get("raw_64b_hex", "")
        fs_roundtrip_ok = False
        if len(fs_hex) == 128:
            self.ext_cfg_apply(HIL_CFG_APPLY_FILMSIM, bytes.fromhex(fs_hex))
            self._sleep(0.08, step=step, action="rpc_filmsim_apply")
            st_fs = inspect_ext_menu_full(self.rm)
            fs_roundtrip_ok = bool((st_fs["layer4_ext_cfg"].get("crc_checks") or {}).get("fs_cfg", {}).get("valid"))
        xm6_res: dict[str, Any] = {"state": 0, "mask": "0x0", "passed": not run_xm6_selftest}
        if run_xm6_selftest:
            self.ext_cfg_apply(HIL_CFG_REQ_ACTION, struct.pack("<I", Z8_NF_ACT_XM6_DIAG))
            t_end = time.monotonic() + 8.0
            xm6_st, xm6_mk = 0, 0
            while time.monotonic() < t_end:
                ctrl_st = decode_nf_ctrl(self.rm)
                xm6_st = int(ctrl_st["xm6_diag_state"])
                xm6_mk = int(ctrl_st["xm6_diag_mask"])
                if xm6_st in (2, 3):
                    break
                self._sleep(0.15, step=step, action="xm6_diag_wait")
            xm6_res = {
                "state": xm6_st,
                "mask": hex(xm6_mk),
                "passed": (xm6_st == 2 and xm6_mk == 0x0F),
            }
        views_verified["VIEW_FILMSIM"] = {
            "mode": "rpc",
            "fs_crc_ok": fs_roundtrip_ok,
            "xm6_selftest": xm6_res,
            "ok": bool(fs_roundtrip_ok and xm6_res["passed"]),
        }

        # 4. VIEW_LUT: toggle live_on via HIL_CFG_APPLY_LUT and verify CRC
        lut0 = dict(st_live["layer4_ext_cfg"].get("lut") or {})
        lut_live1 = 0 if int(lut0.get("live_on", 0)) else 1
        self.ext_cfg_apply(
            HIL_CFG_APPLY_LUT,
            bytes([int(lut0.get("master_on", 0)), int(lut0.get("preview_on", 0)), int(lut0.get("still_on", 0)), lut_live1]),
        )
        self._wait_ext_cfg_settled(step=step)
        st_lut = inspect_ext_menu_full(self.rm)
        lut_crc_ok = bool((st_lut["layer4_ext_cfg"].get("crc_checks") or {}).get("lut_cfg", {}).get("valid"))
        views_verified["VIEW_LUT"] = {
            "mode": "rpc",
            "live_on_after": int((st_lut["layer4_ext_cfg"].get("lut") or {}).get("live_on", -1)),
            "lut_crc_ok": lut_crc_ok,
            "ok": bool(lut_crc_ok),
        }

        # 5. VIEW_C64: toggle c64_limit (64 <-> 32) and verify hardware gate 0xA116D3400
        c64_0 = int(decode_nf_ctrl(self.rm).get("c64_limit", 64))
        c64_target = 32 if c64_0 == 64 else 64
        self.ext_cfg_apply(HIL_CFG_APPLY_C64_LIM, bytes([c64_target]))
        self._sleep(0.10, step=step, action="rpc_c64_apply")
        c64_ctrl = int(decode_nf_ctrl(self.rm).get("c64_limit", 0))
        c64_hw = int(self.rm.u32(ADDR_SLOTS_LIMIT_VA))
        views_verified["VIEW_C64"] = {
            "mode": "rpc",
            "before": c64_0,
            "target": c64_target,
            "ctrl_after": c64_ctrl,
            "hw_gate_after": c64_hw,
            "ok": (c64_ctrl == c64_target and c64_hw == c64_target),
        }

        # 6. VIEW_SQ: toggle mute_on via HIL_CFG_APPLY_SQ_MODE and verify Z8SqRuntimeState
        sq0 = dict(st_lut["layer4_ext_cfg"].get("sq") or {})
        sq_mute0 = int(sq0.get("mute_on", 0))
        sq_mute1 = 0 if sq_mute0 else 1
        self.ext_cfg_apply(HIL_CFG_APPLY_SQ_MODE, bytes([int(sq0.get("mode", 0)), sq_mute1]))
        self._wait_ext_cfg_settled(step=step)
        st_sq = inspect_ext_menu_full(self.rm)
        sq_rt = decode_sq_state(self.rm)
        sq_crc_ok = bool((st_sq["layer4_ext_cfg"].get("crc_checks") or {}).get("sq_cfg", {}).get("valid"))
        views_verified["VIEW_SQ"] = {
            "mode": "rpc",
            "mute_before": sq_mute0,
            "mute_target": sq_mute1,
            "rt_mute_after": int(sq_rt.get("mute_on", -1)),
            "sq_crc_ok": sq_crc_ok,
            "ok": (sq_crc_ok and int(sq_rt.get("mute_on", -1)) == sq_mute1),
        }

        # 7. VIEW_DIAG: preferred_drive round-trip + RESET_ALL (1<<7) firmware safety guard check
        drv0 = int(decode_nf_ctrl(self.rm).get("preferred_drive", 0))
        drv_target = 1 if drv0 == 0 else 0
        self.ext_cfg_apply(HIL_CFG_APPLY_PREF_DRV, bytes([drv_target]))
        self._sleep(0.08, step=step, action="rpc_pref_drv_apply")
        drv_after = int(decode_nf_ctrl(self.rm).get("preferred_drive", -1))
        reset_blocked = False
        try:
            self.ext_cfg_apply(HIL_CFG_REQ_ACTION, struct.pack("<I", 1 << 7))
        except BackendError:
            reset_blocked = True
        st_diag = inspect_ext_menu_full(self.rm)
        all_crc_after = bool(st_diag["layer4_ext_cfg"].get("all_crc_valid"))
        reset_guard_ok = bool(reset_blocked and all_crc_after)
        views_verified["VIEW_DIAG"] = {
            "mode": "rpc",
            "pref_drive_before": drv0,
            "pref_drive_after": drv_after,
            "reset_all_guard_rejected": reset_blocked,
            "all_crc_valid": all_crc_after,
            "ok": (drv_after == drv_target and reset_guard_ok),
        }

        all_views_ok = all(bool(v.get("ok")) for v in views_verified.values())
        return {
            "mode": "auto-hil-rpc",
            "rpc_fallback_ok": all_views_ok,
            "views_verified": views_verified,
            "portrait_inline_toggle": portrait_res,
            "xm6_selftest": xm6_res,
            "reset_arm_cancel_verified": reset_guard_ok,
        }

    def walk_all_ext_subviews(self, *, step: str = "12_ext_menu_walk", run_xm6_selftest: bool = True) -> dict[str, Any]:
        """Zero-button full traversal of all 7 views / 52 rows inside Page 0x05D5 with safe rollback."""
        self._require()
        backup = self.snapshot_ext_cfg_for_restore()
        nav = self.navigate_to_ext_menu(step=step)
        results: dict[str, Any] = {
            "mode": "auto-hil",
            "navigation": nav,
            "rpc_fallback_ok": False,
            "views_verified": {},
            "xm6_selftest": None,
            "reset_arm_cancel_verified": False,
            "restored": None,
        }
        if not nav.get("ok"):
            if nav.get("spi_idle"):
                try:
                    rpc_res = self.run_rpc_7view_sweep(step=step, run_xm6_selftest=run_xm6_selftest)
                    results.update(rpc_res)
                finally:
                    self.disarm_key_inject(step=step)
                    results["restored"] = self.restore_ext_cfg_snapshot(backup)
            else:
                self.disarm_key_inject(step=step)
            return results

        try:
            # Verify VIEW_ROOT (0)
            root_st = inspect_ext_menu_full(self.rm)
            results["views_verified"]["VIEW_ROOT"] = root_st["layer3_schema_match"]

            # Test Row 4 inline Portrait toggle directly from VIEW_ROOT
            self._move_ext_cursor(4, step=step)
            p_before = self.rm.u32(ADDR_PORTRAIT_GATE_VA)
            self.key_inject("ok", settle_s=0.25, step=step)
            p_toggled = self.rm.u32(ADDR_PORTRAIT_GATE_VA)
            self.key_inject("ok", settle_s=0.25, step=step)
            p_back = self.rm.u32(ADDR_PORTRAIT_GATE_VA)
            results["portrait_inline_toggle"] = {
                "before": p_before, "toggled": p_toggled, "restored": p_back,
                "ok": (p_toggled != p_before and p_back == p_before),
            }

            # Enter each sub-view via its exact VIEW_ROOT row index
            subview_entries = [
                (0, 1, "VIEW_LIVE"),
                (1, 2, "VIEW_FILMSIM"),
                (2, 3, "VIEW_LUT"),
                (3, 4, "VIEW_C64"),
                (5, 6, "VIEW_SQ"),
                (6, 5, "VIEW_DIAG"),
            ]
            for root_row, expected_view, vname in subview_entries:
                self._move_ext_cursor(root_row, step=step)
                self.key_inject("ok", settle_s=0.28, step=step)
                vst = inspect_ext_menu_full(self.rm)
                results["views_verified"][vname] = {
                    "entered_view": vst["layer2_ext_ui"].get("view"),
                    "expected_view": expected_view,
                    "schema_match": vst["layer3_schema_match"],
                }

                # Special live assertions inside VIEW_FILMSIM (Row 13 XM6 Self-Test)
                if expected_view == 2 and run_xm6_selftest:
                    self._move_ext_cursor(13, step=step)
                    self.key_inject("ok", settle_s=0.35, step=step)
                    t_end = time.monotonic() + 8.0
                    xm6_st, xm6_mk = 0, 0
                    while time.monotonic() < t_end:
                        ctrl = decode_nf_ctrl(self.rm)
                        xm6_st = ctrl["xm6_diag_state"]
                        xm6_mk = ctrl["xm6_diag_mask"]
                        if xm6_st in (2, 3):
                            break
                        self._sleep(0.15, step=step, action="xm6_diag_wait")
                    results["xm6_selftest"] = {
                        "state": xm6_st, "mask": hex(xm6_mk), "passed": (xm6_st == 2 and xm6_mk == 0x0F),
                    }

                # Special live assertion inside VIEW_DIAG (Row 5 two-step reset arm -> cancel)
                if expected_view == 5:
                    self._move_ext_cursor(5, step=step)
                    self.key_inject("ok", settle_s=0.25, step=step)
                    armed_st = inspect_ext_menu_full(self.rm)
                    armed_ok = bool(armed_st["layer2_ext_ui"].get("reset_armed")) and not bool(
                        armed_st["layer2_ext_ui"].get("reset_done")
                    )
                    results["reset_arm_cancel_verified"] = armed_ok

                # Exit sub-view cleanly via LEFT (also cancels reset_armed in VIEW_DIAG!)
                self.key_inject("left", settle_s=0.25, step=step)

            # Exit Page 0x05D5 back to shooting view via MENU
            self.key_inject("menu", settle_s=0.35, step=step)
        finally:
            self.disarm_key_inject(step=step)
            results["restored"] = self.restore_ext_cfg_snapshot(backup)
        return results

    def _move_ext_cursor(self, target_row: int, *, step: str = "12_ext_menu_walk") -> int:
        for _ in range(20):
            st = inspect_ext_menu_full(self.rm)
            cur = int(st["layer2_ext_ui"].get("cursor_row", 0))
            if cur == target_row:
                return cur
            self.key_inject("down" if cur < target_row else "up", hold_ms=55, settle_s=0.14, step=step)
        return int(inspect_ext_menu_full(self.rm)["layer2_ext_ui"].get("cursor_row", 0))


def run_reactive_ext_menu_audit(
    rm: ReadOnlyReader,
    *,
    blackbox: Any = None,
    duration_s: float = 0.0,
    non_interactive: bool = True,
) -> dict[str, Any]:
    """Mode 1 read-only 4-layer audit + optional live reactive sensing on unmodified firmware."""
    initial = inspect_ext_menu_full(rm)
    seen_views: dict[str, Any] = {}
    if initial["layer2_ext_ui"].get("active"):
        vname = initial["layer2_ext_ui"]["view_name"]
        seen_views[vname] = initial["layer3_schema_match"]

    if not non_interactive and duration_s > 0:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            if blackbox is not None:
                blackbox.sample(step_name="12_ext_menu_walk", action_detail="reactive_sense")
            st = inspect_ext_menu_full(rm)
            if st["layer2_ext_ui"].get("active"):
                vname = st["layer2_ext_ui"]["view_name"]
                seen_views[vname] = st["layer3_schema_match"]
                if len(seen_views) >= len(EXT_MENU_SCHEMA):
                    break
            time.sleep(0.20)

    return {
        "mode": "reactive_readonly",
        "non_interactive": non_interactive,
        "initial_inspection": initial,
        "views_observed_live": list(seen_views.keys()),
        "views_detail": seen_views,
        "cross_layer_ok": initial["all_cross_checks_ok"],
        "ext_cfg_crc_ok": initial["layer4_ext_cfg"]["all_crc_valid"],
    }
