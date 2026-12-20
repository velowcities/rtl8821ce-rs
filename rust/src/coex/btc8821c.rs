//! RTL8821C Bluetooth Coexistence (1-Ant / 2-Ant PTA & DPDT antenna switch).
//!
//! Mirrors `rtw8821c_coex_cfg_init()` and `rtw8821c_coex_cfg_ant_switch()` (`rtw8821c.c`).

use crate::hal::reg::{
    write32_clr, write32_mask, write32_set, write8_clr, write8_mask, write8_set, REG_BCN_CTRL,
    REG_GPIO_MUXCFG, REG_LED_CFG, REG_PAD_CTRL1, BIT_EN_BCN_FUNCTION, BIT_FSPI_EN,
};
use crate::phy::antdiv::RfeConfig;
use crate::RtlHost;

const REG_BT_TDMA_TIME: u32 = 0x0790;
const REG_BT_STAT_CTRL: u32 = 0x0778;
const REG_QUEUE_CTRL: u32 = 0x04c6;
const REG_BT_COEX_V2: u32 = 0x0762;
const REG_RFE_CTRL8: u32 = 0x0cb4;
const REG_CTRL_TYPE: u32 = 0x0067;
const REG_SYS_SDIO_CTRL: u32 = 0x0070;
const REG_WIFI_BT_INFO: u32 = 0x00aa;
const REG_BT_COEX_TABLE0: u32 = 0x06c0;
const REG_BT_COEX_TABLE1: u32 = 0x06c4;
const REG_BT_COEX_BRK_TABLE: u32 = 0x06c8;
const REG_BT_COEX_TABLE_H: u32 = 0x06cc;
const REG_WL2LTECOEX_ACCESS_CTRL: u32 = 0x1700;
const REG_WL2LTECOEX_WRITE_DATA: u32 = 0x1704;
const REG_WL2LTECOEX_READ_DATA: u32 = 0x1708;
const LTECOEX_READY: u32 = 1 << 29;
const LTE_COEX_CTRL: u16 = 0x38;

fn ltecoex_ready(host: &RtlHost) -> bool {
    for _ in 0..1000 {
        if (host.read32(REG_WL2LTECOEX_ACCESS_CTRL) & LTECOEX_READY) != 0 {
            return true;
        }
        host.udelay(10);
    }
    false
}

fn ltecoex_reg_write(host: &RtlHost, offset: u16, value: u32) -> bool {
    if !ltecoex_ready(host) {
        return false;
    }
    host.write32(REG_WL2LTECOEX_WRITE_DATA, value);
    host.write32(REG_WL2LTECOEX_ACCESS_CTRL, 0xC00F_0000 | offset as u32);
    true
}

fn ltecoex_reg_read(host: &RtlHost, offset: u16) -> Option<u32> {
    if !ltecoex_ready(host) {
        return None;
    }
    host.write32(REG_WL2LTECOEX_ACCESS_CTRL, 0x800F_0000 | offset as u32);
    Some(host.read32(REG_WL2LTECOEX_READ_DATA))
}

fn coex_write_indirect_reg(host: &RtlHost, addr: u16, mask: u32, val: u32) {
    if let Some(tmp) = ltecoex_reg_read(host, addr) {
        let shift = mask.trailing_zeros();
        let new = (tmp & !mask) | ((val << shift) & mask);
        let _ = ltecoex_reg_write(host, addr, new);
    }
}

/// `rtw_coex_set_gnt_bt`: state 0=HW PTA, 1=SW low, 3=SW high.
fn set_gnt_bt(host: &RtlHost, state: u32) {
    coex_write_indirect_reg(host, LTE_COEX_CTRL, 0xc000, state);
    coex_write_indirect_reg(host, LTE_COEX_CTRL, 0x0c00, state);
}

/// `rtw_coex_set_gnt_wl`.
fn set_gnt_wl(host: &RtlHost, state: u32) {
    coex_write_indirect_reg(host, LTE_COEX_CTRL, 0x3000, state);
    coex_write_indirect_reg(host, LTE_COEX_CTRL, 0x0300, state);
}

/// Re-assert the WLAN-only antenna ownership (ctrl owner + GNT_BT low / GNT_WL high).
/// The firmware can clear the mux-owner bit; upstream's coex DM re-applies it at runtime.
pub fn coex_reassert_wlan_only(host: &RtlHost) {
    set_gnt_bt(host, 0x1); // SW low
    set_gnt_wl(host, 0x3); // SW high
    coex_ctrl_owner_wifi(host);
}

/// `rtw_coex_coex_ctrl_owner(rtwdev, true)`: WL owns the coex control path.
fn coex_ctrl_owner_wifi(host: &RtlHost) {
    // BIT_LTE_MUX_CTRL_PATH (BIT(26)) >> 24 == BIT(2) in REG_SYS_SDIO_CTRL + 3.
    write8_set(host, REG_SYS_SDIO_CTRL + 3, 1 << 2);
}

/// `rtw_coex_set_wl_pri_mask`: WL priority bit inside REG_BT_COEX_TABLE_H..H3.
fn set_wl_pri_mask(host: &RtlHost, bitmap: u8, data: bool) {
    let addr = REG_BT_COEX_TABLE_H + (bitmap / 8) as u32;
    let bit = bitmap % 8;
    write8_mask(host, addr, 1 << bit, u8::from(data));
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoexSwitchCtrl {
    ByBbsw = 0,
    ByPta = 1,
    ByAntDiv = 2,
    ByMac = 3,
    ByFw = 4,
    ByBt = 5,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoexSwitchPos {
    ToWlgBt = 0,
    ToWlg = 1,
    ToWla = 2,
    ToBt = 3,
}

pub fn init_coex_8821c(host: &RtlHost, share_ant: bool) {
    write8_set(host, REG_BCN_CTRL, BIT_EN_BCN_FUNCTION);
    write8_mask(host, REG_BT_TDMA_TIME, 0x3f, 0x05); // BIT_MASK_SAMPLE_RATE(5:0)
    host.write8(REG_BT_STAT_CTRL, 0x01); // BT_CNT_ENABLE = BIT(0)

    write32_set(host, REG_GPIO_MUXCFG, (1 << 5) | (1 << 9)); // BT_PTA_EN | PO_BT_PTA_PINS
    write8_set(host, REG_QUEUE_CTRL, 1 << 4); // BIT_PTA_WL_TX_EN
    write8_clr(host, REG_QUEUE_CTRL, 1 << 5); // !BIT_PTA_EDCCA_EN
    // REG_BT_COEX_V2 is 0x0762: 16-bit access (32-bit would be unaligned and
    // triggers a PCIe completer abort on this bridge).
    host.write16(REG_BT_COEX_V2, host.read16(REG_BT_COEX_V2) | (1 << 12)); // GNT_BT polarity
    /* BCN queue always hi-pri: REG_BT_COEX_TABLE_H + 3 (0x06cf) bit 3 */
    set_wl_pri_mask(host, 27, true); // COEX_WLPRI_TX_BEACONQ

    // GNT debug / mux cleanup (`rtw8821c_coex_cfg_gnt_debug`)
    write32_clr(host, REG_PAD_CTRL1, (1 << 20) | (1 << 24) | (1 << 15));
    write32_clr(host, REG_GPIO_MUXCFG, BIT_FSPI_EN);
    write32_clr(host, REG_SYS_SDIO_CTRL, (1 << 18) | (1 << 27));

    // --- rtw_coex_init_hw_config() (coex.c): priority masks, GNT, scoreboard, PTA table ---
    set_wl_pri_mask(host, 3, true);  // COEX_WLPRI_TX_RSP
    set_wl_pri_mask(host, 4, true);  // COEX_WLPRI_TX_BEACON

    // Antenna-path WLAN-ONLY state (upstream COEX_SET_ANT_WONLY): Wi-Fi owns the
    // shared antenna unconditionally until the BT coexistence runtime DM exists.
    set_gnt_bt(host, 0x1); // SW low
    set_gnt_wl(host, 0x3); // SW high
    coex_ctrl_owner_wifi(host);

    // Scoreboard: ACTIVE | ONOFF, with BIT_BT_INT_EN.
    host.write16(REG_WIFI_BT_INFO, 0x0002 | 0x0003 | (1 << 15));

    // PTA coexistence table, case 1 (shared antenna) / case 101 (non-shared).
    if share_ant {
        host.write32(REG_BT_COEX_TABLE0, 0x5555_5555);
        host.write32(REG_BT_COEX_TABLE1, 0x5555_5555);
    } else {
        host.write32(REG_BT_COEX_TABLE0, 0xffff_55ff);
        host.write32(REG_BT_COEX_TABLE1, 0xfafa_fafa);
    }
    host.write32(REG_BT_COEX_BRK_TABLE, 0xf0ff_ffff);
}

pub fn set_coex_ant_switch(
    host: &RtlHost,
    rfe: &RfeConfig,
    mut ctrl: CoexSwitchCtrl,
    mut pos: CoexSwitchPos,
) {
    if rfe.wlg_at_btg {
        ctrl = CoexSwitchCtrl::ByBbsw;
        pos = if rfe.ant_switch_polarity_aux {
            CoexSwitchPos::ToWla
        } else {
            CoexSwitchPos::ToWlgBt
        };
    }

    let polarity_inv = rfe.ant_switch_polarity_aux;

    match ctrl {
        CoexSwitchCtrl::ByBbsw => {
            write32_clr(host, REG_LED_CFG, 1 << 23);
            write32_set(host, REG_LED_CFG, 1 << 24);
            write32_mask(host, REG_RFE_CTRL8, 0xff, 0x77); // DPDT_CTRL_PIN
            let regval = match pos {
                CoexSwitchPos::ToWlgBt => {
                    if rfe.rfe_option != 4 && rfe.rfe_option != 2 {
                        0x3
                    } else if !polarity_inv {
                        0x2
                    } else {
                        0x1
                    }
                }
                CoexSwitchPos::ToWlg => if !polarity_inv { 0x2 } else { 0x1 },
                CoexSwitchPos::ToWla | CoexSwitchPos::ToBt => if !polarity_inv { 0x1 } else { 0x2 },
            };
            write32_mask(host, REG_RFE_CTRL8, 0xf000_0000, regval);
        }
        CoexSwitchCtrl::ByPta => {
            write32_clr(host, REG_LED_CFG, 1 << 23);
            write32_set(host, REG_LED_CFG, 1 << 24);
            write32_mask(host, REG_RFE_CTRL8, 0xff, 0x66); // PTA_CTRL_PIN
            write32_mask(host, REG_RFE_CTRL8, 0xf000_0000, if !polarity_inv { 0x2 } else { 0x1 });
        }
        CoexSwitchCtrl::ByAntDiv => {
            write32_clr(host, REG_LED_CFG, 1 << 23);
            write32_set(host, REG_LED_CFG, 1 << 24);
            write32_mask(host, REG_RFE_CTRL8, 0xff, 0x88); // ANTDIC_CTRL_PIN
        }
        CoexSwitchCtrl::ByMac => {
            write32_set(host, REG_LED_CFG, 1 << 23);
            write32_mask(host, REG_PAD_CTRL1, 1 << 0, u32::from(polarity_inv));
        }
        CoexSwitchCtrl::ByFw => {
            write32_clr(host, REG_LED_CFG, 1 << 23);
            write32_set(host, REG_LED_CFG, 1 << 24);
        }
        CoexSwitchCtrl::ByBt => {
            write32_clr(host, REG_LED_CFG, (1 << 23) | (1 << 24));
        }
    }

    if ctrl == CoexSwitchCtrl::ByBt {
        write8_clr(host, REG_CTRL_TYPE, (1 << 4) | (1 << 5));
    } else {
        write8_set(host, REG_CTRL_TYPE, (1 << 4) | (1 << 5));
    }
}
