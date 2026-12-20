//! RTL8821C Bluetooth Coexistence (1-Ant / 2-Ant PTA & DPDT antenna switch).
//!
//! Mirrors `rtw8821c_coex_cfg_init()` and `rtw8821c_coex_cfg_ant_switch()` (`rtw8821c.c`).

use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use crate::hal::fw::H2cMailbox;
use crate::hal::reg::{
    write32_clr, write32_mask, write32_set, write8_clr, write8_mask, write8_set, REG_BCN_CTRL,
    REG_GPIO_MUXCFG, REG_LED_CFG, REG_PAD_CTRL1, BIT_EN_BCN_FUNCTION, BIT_FSPI_EN,
};
use crate::phy::antdiv::RfeConfig;
use crate::{LogBuf, RtlHost};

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

pub fn init_coex_8821c(host: &RtlHost) {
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


// ---------------------------------------------------------------------------
// Shared-antenna coexistence runtime (rtw_coex DM subset for 8821C 1-ant/2-ant)
// ---------------------------------------------------------------------------

const SCBD_ACTIVE: u16 = 1 << 0;
const SCBD_ONOFF: u16 = 1 << 1;
const SCBD_SCAN: u16 = 1 << 2;
const SCBD_TDMA: u16 = 1 << 9;
const SCBD_BT_INT_EN: u16 = 1 << 15;

const GNT_HW_PTA: u32 = 0x0;
const GNT_SW_LOW: u32 = 0x1;
const GNT_SW_HIGH: u32 = 0x3;

const ANT_NONE: u8 = 0;
const ANT_INIT: u8 = 1;
const ANT_WONLY: u8 = 2;
const ANT_TWO_G: u8 = 3;
const ANT_FIVE_G: u8 = 4;
const ANT_TWO_G_FREERUN: u8 = 5;

pub const BTSTATUS_NCON_IDLE: u8 = 0;
pub const BTSTATUS_CON_IDLE: u8 = 1;
pub const BTSTATUS_INQ_PAGE: u8 = 2;
pub const BTSTATUS_ACL_BUSY: u8 = 3;

const TBL_SANT: &[(u32, u32)] = &[
    (0x5555_5555, 0x5555_5555),
    (0x5555_5555, 0x5555_5555),
    (0x6655_5555, 0x6655_5555),
    (0xaaaa_aaaa, 0xaaaa_aaaa),
    (0x5a5a_5a5a, 0x5a5a_5a5a),
    (0xfafa_fafa, 0xfafa_fafa),
    (0x6a5a_5555, 0xaaaa_aaaa),
    (0x6a5a_56aa, 0x6a5a_56aa),
    (0x6a5a_5a5a, 0x6a5a_5a5a),
    (0x6655_5555, 0x5a5a_5a5a),
    (0x6655_5555, 0x6a5a_5a5a),
    (0x6655_5555, 0xaaaa_aaaa),
    (0x6655_5555, 0x6a5a_5aaa),
    (0x6655_5555, 0x6aaa_6aaa),
    (0x6655_5555, 0x6a5a_5aaa),
    (0x6655_5555, 0xaaaa_aaaa),
    (0xffff_55ff, 0xfafa_fafa),
    (0xffff_55ff, 0x6afa_5afa),
    (0xaaff_ffaa, 0xfafa_fafa),
    (0xaa55_55aa, 0x5a5a_5a5a),
    (0xaa55_55aa, 0x6a5a_5a5a),
    (0xaa55_55aa, 0xaaaa_aaaa),
    (0xffff_ffff, 0x5555_5555),
    (0xffff_ffff, 0x5a5a_5a5a),
    (0xffff_ffff, 0x5a5a_5a5a),
    (0xffff_ffff, 0x5a5a_5aaa),
    (0x5555_5555, 0x5a5a_5a5a),
    (0x5555_5555, 0xaaaa_aaaa),
    (0x6655_5555, 0x6a5a_6a5a),
    (0x6655_6655, 0x6655_6655),
    (0x6655_6aaa, 0x6a5a_6aaa),
    (0xffff_ffff, 0x5aaa_5aaa),
    (0x5655_5555, 0x5a5a_5aaa),
    (0xdaff_daff, 0xdaff_daff),
    (0xddff_ddff, 0xddff_ddff),
    (0xe555_5555, 0xe555_5555),
    (0xea5a_5a5a, 0xea5a_5a5a),
    (0xea6a_6a6a, 0xea6a_6a6a),
];

const TBL_NSANT: &[(u32, u32)] = &[
    (0xffff_ffff, 0xffff_ffff),
    (0xffff_55ff, 0xfafa_fafa),
    (0x6655_5555, 0x6655_5555),
    (0xaaaa_aaaa, 0xaaaa_aaaa),
    (0x5a5a_5a5a, 0x5a5a_5a5a),
    (0xffff_ffff, 0xffff_ffff),
    (0x5afa_5afa, 0x5afa_5afa),
    (0x5555_5555, 0xfafa_fafa),
    (0x6655_5555, 0xfafa_fafa),
    (0x6655_5555, 0x5a5a_5a5a),
    (0x6655_5555, 0x6a5a_5a5a),
    (0x6655_5555, 0xaaaa_aaaa),
    (0xffff_55ff, 0xfafa_fafa),
    (0xffff_55ff, 0x5afa_5afa),
    (0xffff_55ff, 0xaaaa_aaaa),
    (0xffff_55ff, 0xffff_55ff),
    (0xaaff_ffaa, 0x5afa_5afa),
    (0xaaff_ffaa, 0xaaaa_aaaa),
    (0xffff_ffff, 0xfafa_fafa),
    (0xffff_55ff, 0xfafa_fafa),
    (0xffff_ffff, 0xaaaa_aaaa),
    (0xffff_55ff, 0x5afa_5afa),
    (0xffff_55ff, 0x5afa_5afa),
    (0x55ff_55ff, 0x55ff_55ff),
];

const TDMA_SANT: &[[u8; 5]] = &[
    [0x00, 0x00, 0x00, 0x00, 0x00],
    [0x61, 0x45, 0x03, 0x11, 0x11],
    [0x61, 0x3a, 0x03, 0x11, 0x11],
    [0x61, 0x35, 0x03, 0x11, 0x11],
    [0x61, 0x20, 0x03, 0x11, 0x11],
    [0x61, 0x3a, 0x03, 0x11, 0x11],
    [0x61, 0x45, 0x03, 0x11, 0x10],
    [0x61, 0x35, 0x03, 0x11, 0x10],
    [0x61, 0x30, 0x03, 0x11, 0x10],
    [0x61, 0x20, 0x03, 0x11, 0x10],
    [0x61, 0x10, 0x03, 0x11, 0x10],
    [0x61, 0x08, 0x03, 0x11, 0x15],
    [0x61, 0x08, 0x03, 0x10, 0x14],
    [0x51, 0x08, 0x03, 0x10, 0x54],
    [0x51, 0x08, 0x03, 0x10, 0x55],
    [0x51, 0x08, 0x07, 0x10, 0x54],
    [0x51, 0x45, 0x03, 0x10, 0x50],
    [0x51, 0x3a, 0x03, 0x11, 0x50],
    [0x51, 0x30, 0x03, 0x10, 0x50],
    [0x51, 0x21, 0x03, 0x10, 0x50],
    [0x51, 0x10, 0x03, 0x10, 0x50],
    [0x51, 0x4a, 0x03, 0x10, 0x50],
    [0x51, 0x08, 0x03, 0x30, 0x54],
    [0x55, 0x08, 0x03, 0x10, 0x54],
    [0x65, 0x10, 0x03, 0x11, 0x10],
    [0x51, 0x10, 0x03, 0x10, 0x51],
    [0x51, 0x21, 0x03, 0x10, 0x50],
    [0x61, 0x08, 0x03, 0x11, 0x11],
];

const TDMA_NSANT: &[[u8; 5]] = &[
    [0x00, 0x00, 0x00, 0x40, 0x00],
    [0x61, 0x45, 0x03, 0x11, 0x11],
    [0x61, 0x25, 0x03, 0x11, 0x11],
    [0x61, 0x35, 0x03, 0x11, 0x11],
    [0x61, 0x20, 0x03, 0x11, 0x11],
    [0x61, 0x10, 0x03, 0x11, 0x11],
    [0x61, 0x45, 0x03, 0x11, 0x10],
    [0x61, 0x30, 0x03, 0x11, 0x10],
    [0x61, 0x30, 0x03, 0x11, 0x10],
    [0x61, 0x20, 0x03, 0x11, 0x10],
    [0x61, 0x10, 0x03, 0x11, 0x10],
    [0x61, 0x10, 0x03, 0x11, 0x11],
    [0x61, 0x08, 0x03, 0x10, 0x14],
    [0x51, 0x08, 0x03, 0x10, 0x54],
    [0x51, 0x08, 0x03, 0x10, 0x55],
    [0x51, 0x08, 0x07, 0x10, 0x54],
    [0x51, 0x45, 0x03, 0x10, 0x50],
    [0x51, 0x3a, 0x03, 0x10, 0x50],
    [0x51, 0x30, 0x03, 0x10, 0x50],
    [0x51, 0x21, 0x03, 0x10, 0x50],
    [0x51, 0x21, 0x03, 0x10, 0x50],
    [0x51, 0x10, 0x03, 0x10, 0x50],
];

#[allow(dead_code)]
pub struct Coex8821c {
    share_ant: bool,
    score_board: u16,
    bt_disabled: bool,
    table_case: u8,
    tdma_case: u8,
    tdma_on: bool,
    ant_phase: u8,
    switch_key: u32,
    bt_status: u8,
    bt_profile_num: u8,
    bt_page: bool,
    bt_acl_busy: bool,
    bt_a2dp_exist: bool,
    wl_connected: bool,
    wl_gl_busy: bool,
    wl_ch_link: u8,
    wl_ch: u8,
    wl_ch_bw: u8,
    scanning: AtomicBool,
    pending_bt_info: AtomicU64,
    last_bt_raw: [u8; 7],
}

impl Coex8821c {
    pub const fn new() -> Self {
        Self {
            share_ant: false,
            score_board: 0,
            bt_disabled: true,
            table_case: 0xff,
            tdma_case: 0xff,
            tdma_on: false,
            ant_phase: ANT_NONE,
            switch_key: u32::MAX,
            bt_status: BTSTATUS_NCON_IDLE,
            bt_profile_num: 0,
            bt_page: false,
            bt_acl_busy: false,
            bt_a2dp_exist: false,
            wl_connected: false,
            wl_gl_busy: false,
            wl_ch_link: 0xff,
            wl_ch: 0,
            wl_ch_bw: 0xff,
            scanning: AtomicBool::new(false),
            pending_bt_info: AtomicU64::new(0),
            last_bt_raw: [0; 7],
        }
    }

    pub fn init(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
        share_ant: bool,
    ) {
        self.share_ant = share_ant;
        self.monitor_bt_enable(host);
        init_coex_8821c(host);
        self.set_ant_path(host, rfe, ANT_INIT, true);
        self.write_scbd(host, SCBD_ACTIVE | SCBD_ONOFF, true);
        self.write_table(host, true, 1);
        self.write_tdma(host, h2c, true, 0);
        let rc = h2c.send_query_bt_info(host);
        self.log_state(host, "init");
        self.log_query(host, rc);
    }

    pub fn on_fw_ready(&mut self, host: &RtlHost, h2c: &mut H2cMailbox) {
        let rc = h2c.send_query_bt_info(host);
        self.log_query(host, rc);
    }

    pub fn power_off(&mut self, host: &RtlHost) {
        host.write16(REG_WIFI_BT_INFO, SCBD_BT_INT_EN);
    }

    pub fn set_assoc(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
        associated: bool,
        ch: u8,
        bw: u8,
    ) {
        self.wl_connected = associated;
        self.update_wl_ch(host, h2c, associated, ch, bw);
        if ch <= 14 {
            self.set_ant_path(host, rfe, ANT_TWO_G, false);
            self.run_2g(host, h2c, rfe);
        } else {
            self.set_ant_path(host, rfe, ANT_FIVE_G, false);
            self.write_table(host, false, 100);
            self.write_tdma(host, h2c, false, 100);
        }
        self.log_state(host, "assoc");
    }

    pub fn set_scanning(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
        scanning: bool,
        ch: u8,
    ) {
        self.scanning.store(scanning, Ordering::Release);
        if ch <= 14 {
            if scanning {
                self.set_ant_path(host, rfe, ANT_TWO_G, false);
            }
            self.run_2g(host, h2c, rfe);
        }
    }

    pub fn watchdog(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
        associated: bool,
        busy: bool,
        ch: u8,
        bw: u8,
    ) {
        self.monitor_bt_enable(host);
        let raw = self.pending_bt_info.swap(0, Ordering::AcqRel);
        if raw != 0 {
            let mut bytes = [0u8; 7];
            for i in 0..7 {
                bytes[i] = ((raw >> (i * 8)) & 0xff) as u8;
            }
            self.process_bt_info(bytes, host);
        }
        self.wl_connected = associated;
        self.wl_gl_busy = busy;
        self.update_wl_ch(host, h2c, associated, ch, bw);
        if ch <= 14 {
            self.run_2g(host, h2c, rfe);
        } else {
            self.set_ant_path(host, rfe, ANT_FIVE_G, false);
            self.write_table(host, false, 100);
            self.write_tdma(host, h2c, false, 100);
        }
        if !self.bt_disabled {
            let _ = h2c.send_query_bt_info(host);
        }
    }

    fn log_query(&self, host: &RtlHost, rc: Result<(), i32>) {
        if rc.is_err() {
            host.log(0, "rtl8821ce-rs: coex query H2C failed");
        }
    }

    pub fn bt_info_c2h(&self, raw: [u8; 7]) {
        let mut v: u64 = 0;
        for i in 0..7 {
            v |= (raw[i] as u64) << (i * 8);
        }
        v |= 0xA5u64 << 56;
        self.pending_bt_info.store(v, Ordering::Release);
    }

    fn process_bt_info(&mut self, raw: [u8; 7], host: &RtlHost) {
        let src = raw[0] & 0x0f;
        if raw != self.last_bt_raw {
            self.last_bt_raw = raw;
            let mut lb = LogBuf::new();
            lb.push_str("rtl8821ce-rs: coex btinfo src=");
            lb.push_dec_u8(src);
            lb.push_str(" raw=");
            for i in 0..7 {
                lb.push_hex8(raw[i]);
                if i != 6 {
                    lb.push_str(" ");
                }
            }
            host.log(2, lb.as_str());
        }
        if src == 0 || src == 3 || src == 4 || src == 5 || src >= 6 {
            return;
        }
        if self.bt_disabled {
            self.bt_disabled = false;
        }
        let lb2 = raw[1];
        let lb3 = raw[2];
        let hb1 = raw[4];
        let conn = (lb2 & 0x01) != 0;
        let inq_page = (lb2 & 0x04) != 0;
        let acl_busy = (lb2 & 0x08) != 0;
        let sco_busy = (lb2 & 0x10) != 0;
        let sco_esco = (lb2 & 0x02) != 0;
        self.bt_page = (lb3 & 0x80) != 0;
        self.bt_acl_busy = acl_busy;
        self.bt_a2dp_exist = conn && (lb2 & 0x40) != 0;
        let mut prof = 0u8;
        if conn && (lb2 & 0x80) != 0 {
            prof += 1;
        }
        if self.bt_a2dp_exist {
            prof += 1;
        }
        if conn && (lb2 & 0x20) != 0 {
            prof += 1;
        }
        if conn && sco_esco {
            prof += 1;
        }
        self.bt_profile_num = prof;
        self.bt_status = if inq_page {
            BTSTATUS_INQ_PAGE
        } else if !conn {
            BTSTATUS_NCON_IDLE
        } else if lb2 == 0x01 {
            BTSTATUS_CON_IDLE
        } else if sco_esco || sco_busy || (hb1 & 0x04) != 0 {
            if acl_busy {
                BTSTATUS_ACL_BUSY
            } else {
                BTSTATUS_ACL_BUSY
            }
        } else if acl_busy {
            BTSTATUS_ACL_BUSY
        } else {
            6
        };
        let mut lb = LogBuf::new();
        lb.push_str("rtl8821ce-rs: coex btinfo ");
        for i in 0..7 {
            lb.push_hex8(raw[i]);
            if i != 6 {
                lb.push_str(" ");
            }
        }
        lb.push_str(" st=");
        lb.push_dec_u8(self.bt_status);
        lb.push_str(" prof=");
        lb.push_dec_u8(self.bt_profile_num);
        host.log(2, lb.as_str());
    }

    fn monitor_bt_enable(&mut self, host: &RtlHost) {
        let sb = host.read16(REG_WIFI_BT_INFO) & 0x7fff;
        let disabled = (sb & SCBD_ONOFF) == 0;
        if disabled != self.bt_disabled {
            self.bt_disabled = disabled;
            let mut lb = LogBuf::new();
            lb.push_str("rtl8821ce-rs: coex BT ");
            lb.push_str(if disabled { "disabled" } else { "enabled" });
            lb.push_str(" sb=0x");
            lb.push_hex32(sb as u32);
            host.log(2, lb.as_str());
        }
    }

    fn write_scbd(&mut self, host: &RtlHost, bitpos: u16, set: bool) {
        let mut val: u16 = 0x2 | self.score_board;
        if set {
            val |= bitpos;
        } else {
            val &= !bitpos;
        }
        if val != self.score_board {
            self.score_board = val;
            host.write16(REG_WIFI_BT_INFO, val | SCBD_BT_INT_EN);
        }
    }

    fn set_ant_path(&mut self, host: &RtlHost, rfe: &RfeConfig, phase: u8, force: bool) {
        if !force && self.ant_phase == phase {
            return;
        }
        self.ant_phase = phase;
        let (gnt_bt, gnt_wl, ctrl, pos) = match phase {
            ANT_INIT => {
                if self.bt_disabled {
                    (
                        GNT_SW_LOW,
                        GNT_SW_HIGH,
                        CoexSwitchCtrl::ByBbsw,
                        CoexSwitchPos::ToBt,
                    )
                } else {
                    (
                        GNT_SW_HIGH,
                        GNT_SW_LOW,
                        CoexSwitchCtrl::ByBbsw,
                        CoexSwitchPos::ToBt,
                    )
                }
            }
            ANT_WONLY => (
                GNT_SW_LOW,
                GNT_SW_HIGH,
                CoexSwitchCtrl::ByBbsw,
                CoexSwitchPos::ToWlg,
            ),
            ANT_TWO_G => (
                GNT_HW_PTA,
                GNT_HW_PTA,
                CoexSwitchCtrl::ByPta,
                CoexSwitchPos::ToBt,
            ),
            ANT_FIVE_G => (
                GNT_HW_PTA,
                GNT_SW_HIGH,
                CoexSwitchCtrl::ByBbsw,
                CoexSwitchPos::ToWla,
            ),
            ANT_TWO_G_FREERUN => (
                GNT_HW_PTA,
                GNT_SW_HIGH,
                CoexSwitchCtrl::ByBbsw,
                CoexSwitchPos::ToWlgBt,
            ),
            _ => return,
        };
        set_gnt_bt(host, gnt_bt);
        set_gnt_wl(host, gnt_wl);
        coex_ctrl_owner_wifi(host);
        let key = ((ctrl as u32) << 8) | (pos as u32);
        if force || key != self.switch_key {
            self.switch_key = key;
            set_coex_ant_switch(host, rfe, ctrl, pos);
        }
    }

    fn update_wl_ch(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        connected: bool,
        ch: u8,
        bw: u8,
    ) {
        let link = u8::from(connected);
        if self.wl_ch_link != link || self.wl_ch != ch || self.wl_ch_bw != bw {
            self.wl_ch_link = link;
            self.wl_ch = ch;
            self.wl_ch_bw = bw;
            let _ = h2c.send_wl_ch_info(host, link, ch, bw);
        }
    }

    fn write_table(&mut self, host: &RtlHost, force: bool, case: u8) {
        let entry = if self.share_ant {
            TBL_SANT.get(case as usize).copied()
        } else if case >= 100 {
            TBL_NSANT.get((case - 100) as usize).copied()
        } else {
            None
        };
        let Some((t0, t1)) = entry else {
            return;
        };
        if !force && self.table_case == case {
            return;
        }
        self.table_case = case;
        host.write32(REG_BT_COEX_TABLE0, t0);
        host.write32(REG_BT_COEX_TABLE1, t1);
        host.write32(REG_BT_COEX_BRK_TABLE, 0xf0ff_ffff);
    }

    fn write_tdma(&mut self, host: &RtlHost, h2c: &mut H2cMailbox, force: bool, tcase: u8) {
        let ty = tcase & 0xff;
        let turn_on = ty != 0 && ty != 100;
        if !force && turn_on == self.tdma_on && ty == self.tdma_case {
            return;
        }
        let busy = self.wl_gl_busy;
        self.write_scbd(host, SCBD_TDMA, busy);
        self.tdma_on = turn_on;
        self.tdma_case = ty;
        let para = if self.share_ant {
            TDMA_SANT.get(ty as usize).copied()
        } else if ty >= 100 {
            TDMA_NSANT.get((ty - 100) as usize).copied()
        } else {
            None
        };
        let p = para.unwrap_or([0u8; 5]);
        let _ = h2c.send_coex_tdma(host, p);
    }

    fn run_2g(&mut self, host: &RtlHost, h2c: &mut H2cMailbox, rfe: &RfeConfig) {
        let scan = self.scanning.load(Ordering::Acquire) || self.wl_gl_busy;
        self.write_scbd(host, SCBD_SCAN, scan);
        if self.bt_disabled || self.bt_status == BTSTATUS_NCON_IDLE {
            if self.wl_connected {
                self.action_wl_only(host, h2c, rfe);
            } else {
                self.action_wl_not_connected(host, h2c, rfe);
            }
        } else if self.wl_connected {
            if self.bt_status == BTSTATUS_INQ_PAGE && self.wl_gl_busy {
                self.action_bt_inquiry_busy(host, h2c, rfe);
            } else {
                self.action_bt_idle(host, h2c, rfe);
            }
        } else {
            self.action_wl_not_connected(host, h2c, rfe);
        }
    }

    fn action_wl_only(&mut self, host: &RtlHost, h2c: &mut H2cMailbox, rfe: &RfeConfig) {
        self.set_ant_path(host, rfe, ANT_TWO_G, false);
        let (tbl, tdma) = if self.share_ant { (2, 0) } else { (100, 100) };
        self.write_table(host, false, tbl);
        self.write_tdma(host, h2c, false, tdma);
    }

    fn action_wl_not_connected(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
    ) {
        self.set_ant_path(host, rfe, ANT_TWO_G, false);
        let (tbl, tdma) = if self.share_ant { (1, 0) } else { (100, 100) };
        self.write_table(host, false, tbl);
        self.write_tdma(host, h2c, false, tdma);
    }

    fn action_bt_inquiry_busy(
        &mut self,
        host: &RtlHost,
        h2c: &mut H2cMailbox,
        rfe: &RfeConfig,
    ) {
        self.set_ant_path(host, rfe, ANT_TWO_G, false);
        let (tbl, tdma) = if self.share_ant {
            if self.bt_profile_num == 0 {
                (12, 18)
            } else if self.bt_profile_num == 1 && !self.bt_a2dp_exist {
                (12, 20)
            } else {
                (12, 26)
            }
        } else {
            (114, 121)
        };
        self.write_table(host, false, tbl);
        self.write_tdma(host, h2c, false, tdma);
    }

    fn action_bt_idle(&mut self, host: &RtlHost, h2c: &mut H2cMailbox, rfe: &RfeConfig) {
        self.set_ant_path(host, rfe, ANT_TWO_G, false);
        let (tbl, tdma) = if self.share_ant {
            if !self.wl_gl_busy {
                (10, 3)
            } else if self.bt_status == BTSTATUS_NCON_IDLE {
                (11, 7)
            } else {
                (12, 7)
            }
        } else if !self.wl_gl_busy {
            (112, 104)
        } else {
            (112, 103)
        };
        self.write_table(host, false, tbl);
        self.write_tdma(host, h2c, false, tdma);
    }

    fn log_state(&self, host: &RtlHost, tag: &str) {
        let mut lb = LogBuf::new();
        lb.push_str("rtl8821ce-rs: coex ");
        lb.push_str(tag);
        lb.push_str(" share=");
        lb.push_dec_u8(u8::from(self.share_ant));
        lb.push_str(" bt=");
        lb.push_str(if self.bt_disabled { "off" } else { "on" });
        lb.push_str(" st=");
        lb.push_dec_u8(self.bt_status);
        lb.push_str(" tbl=");
        lb.push_dec_u8(self.table_case);
        lb.push_str(" tdma=");
        lb.push_dec_u8(self.tdma_case);
        lb.push_str(" tbl0=0x");
        lb.push_hex32(host.read32(REG_BT_COEX_TABLE0));
        lb.push_str(" sb=0x");
        lb.push_hex32(host.read16(REG_WIFI_BT_INFO) as u32);
        host.log(2, lb.as_str());
    }
}

