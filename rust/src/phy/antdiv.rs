//! RTL8821C RFE-type & efuse-aware Antenna Diversity / RF path selector.
//!
//! Combines:
//! - Windows `rtwlane.sys` 2024.0.8.108 `phydm_s0s1_sw_ant_div_init_8821c` (`0x3bff18`),
//!   `odm_trx_hw_ant_div_init_8821c` (`0x3beda8`), and `phydm_init_hw_info_by_rfe_type_8821c` (`0x3d8520`)
//! - Upstream `rtw8821c.c` `rtw8821c_coex_cfg_rfe_type` (cases 0..15)
//! - Runtime S0/S1 SW antenna diversity tracking based on per-antenna RSSI EMA.

use crate::hal::reg::write32_mask;
use crate::RtlHost;

pub const REG_PAD_CTRL1: u32 = 0x0064;
pub const REG_LED_CFG: u32 = 0x004c;
pub const REG_RFE_CTRL8: u32 = 0x0cb4;
pub const REG_RFECTL: u32 = 0x0cb8;
pub const REG_ANTDIV_PARA1: u32 = 0x0ca4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AntDivMode {
    Disabled,
    AutoByEfuse,
    SwDiversity,
    HwDiversity,
    FixMain,
    FixAux,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AntennaPath {
    Main = 0,
    Aux = 1,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RfeConfig {
    pub rfe_option: u8,
    pub wlg_at_btg: bool,
    pub ant_switch_exist: bool,
    pub ant_switch_polarity_aux: bool,
    pub diversity_supported: bool,
}

impl RfeConfig {
    /// Decode RTL8821C RFE option (efuse byte & 0x1f) and efuse `rf_board_option`.
    pub fn from_efuse(rfe_option_raw: u8, rf_board_option: u8, share_ant: bool) -> Self {
        let rfe_option = rfe_option_raw & 0x1f;
        let wlg_at_btg = matches!(rfe_option, 2 | 4 | 7 | 10 | 12 | 15);
        let ant_switch_polarity_aux = matches!(rfe_option, 3 | 4 | 11 | 12);
        let ant_switch_exist = !matches!(rfe_option, 5 | 6 | 13 | 14);

        let efuse_antdiv = (rf_board_option & (1 << 3)) != 0;
        let diversity_supported = !share_ant && ant_switch_exist && efuse_antdiv;

        Self {
            rfe_option,
            wlg_at_btg,
            ant_switch_exist,
            ant_switch_polarity_aux,
            diversity_supported,
        }
    }

    /// Resolve effective antenna diversity mode given user/Windows config (`AntDiv=2` = auto).
    pub fn resolve_antdiv_mode(&self, requested: AntDivMode) -> AntDivMode {
        match requested {
            AntDivMode::AutoByEfuse => {
                if self.diversity_supported {
                    AntDivMode::SwDiversity
                } else {
                    AntDivMode::Disabled
                }
            }
            other => other,
        }
    }
}

/// Runtime S0/S1 antenna diversity tracker with hysteresis (prevents ping-ponging).
#[derive(Debug)]
pub struct AntDivController {
    active_ant: AntennaPath,
    main_rssi_q4: u16,
    aux_rssi_q4: u16,
    main_cnt: u32,
    aux_cnt: u32,
}

impl AntDivController {
    pub const fn new() -> Self {
        Self {
            active_ant: AntennaPath::Main,
            main_rssi_q4: 0,
            aux_rssi_q4: 0,
            main_cnt: 0,
            aux_cnt: 0,
        }
    }

    pub fn active_antenna(&self) -> AntennaPath {
        self.active_ant
    }

    /// Initialize 8821C S0/S1 SW or HW antenna diversity registers directly mapped from
    /// Windows `rtwlane.sys` (`0x3bff18` / `0x3beda8`).
    pub fn init_hw(&mut self, host: &RtlHost, mode: AntDivMode, rfe: &RfeConfig) {
        if !rfe.ant_switch_exist {
            return;
        }
        match mode {
            AntDivMode::SwDiversity | AntDivMode::HwDiversity => {
                let is_hw = mode == AntDivMode::HwDiversity;
                write32_mask(host, REG_LED_CFG, 1 << 25, 0);
                write32_mask(host, REG_PAD_CTRL1, 1 << 29, 1);
                write32_mask(host, REG_PAD_CTRL1, 1 << 28, 1);
                write32_mask(host, REG_RFECTL, 1 << 16, 0);
                write32_mask(host, REG_LED_CFG, 1 << 23, 0);
                write32_mask(host, REG_LED_CFG, 1 << 24, 1);

                write32_mask(host, REG_RFE_CTRL8, 0x0f, 8);
                write32_mask(host, REG_RFE_CTRL8, 0xf0, 8);
                write32_mask(host, REG_RFE_CTRL8, 1 << 29, 0);
                write32_mask(host, REG_RFE_CTRL8, 1 << 28, 1);

                write32_mask(host, REG_ANTDIV_PARA1, 0x00ff, 0);
                write32_mask(host, REG_ANTDIV_PARA1, 0xff00, 1);
                write32_mask(host, 0x08d4, 0x0007_ff, 0xa0);
                write32_mask(host, 0x08d4, 0x7ff0_00, if is_hw { 0x10 } else { 0x00 });

                write32_mask(host, 0x0a74, 0x80, 1);
                write32_mask(host, 0x0a0c, 0x10, 1);
                write32_mask(host, 0x0800, 1 << 25, 0);
                write32_mask(host, 0x0a00, 1 << 15, 0);
                write32_mask(host, 0x0cac, 1 << 9, 1);
                write32_mask(host, 0x0804, 0x10, 1);
                if is_hw {
                    write32_mask(host, 0x0818, 0x00f0_0000, 0);
                }
                write32_mask(host, 0x08cc, 0x001c_0000, 3);
                write32_mask(host, 0x0668, 0x08, 1);
                if !is_hw {
                    write32_mask(host, 0x0900, 1 << 18, 0);
                }
            }
            AntDivMode::FixMain => {
                self.program_antenna_pin(host, AntennaPath::Main, rfe.ant_switch_polarity_aux);
                self.active_ant = AntennaPath::Main;
            }
            AntDivMode::FixAux => {
                self.program_antenna_pin(host, AntennaPath::Aux, rfe.ant_switch_polarity_aux);
                self.active_ant = AntennaPath::Aux;
            }
            AntDivMode::Disabled | AntDivMode::AutoByEfuse => {}
        }
    }

    pub fn record_rx_rssi(&mut self, ant: AntennaPath, rssi: u8) {
        let sample = (rssi as u16) << 4;
        match ant {
            AntennaPath::Main => {
                self.main_rssi_q4 = if self.main_cnt == 0 {
                    sample
                } else {
                    (self.main_rssi_q4 * 3 + sample) / 4
                };
                self.main_cnt += 1;
            }
            AntennaPath::Aux => {
                self.aux_rssi_q4 = if self.aux_cnt == 0 {
                    sample
                } else {
                    (self.aux_rssi_q4 * 3 + sample) / 4
                };
                self.aux_cnt += 1;
            }
        }
    }

    /// Evaluate every watchdog tick (2 s); switches antenna if the alternate path
    /// leads by >= 3 dB (48 in Q4) to stabilize weak-signal links.
    pub fn evaluate_and_switch(&mut self, host: &RtlHost, mode: AntDivMode, rfe: &RfeConfig) -> AntennaPath {
        if !rfe.ant_switch_exist {
            return self.active_ant;
        }
        let target = match mode {
            AntDivMode::FixMain => AntennaPath::Main,
            AntDivMode::FixAux => AntennaPath::Aux,
            AntDivMode::SwDiversity | AntDivMode::HwDiversity => {
                let threshold_q4 = 3 << 4;
                if self.active_ant == AntennaPath::Main
                    && self.aux_cnt > 0
                    && self.aux_rssi_q4 > self.main_rssi_q4.saturating_add(threshold_q4)
                {
                    AntennaPath::Aux
                } else if self.active_ant == AntennaPath::Aux
                    && self.main_cnt > 0
                    && self.main_rssi_q4 > self.aux_rssi_q4.saturating_add(threshold_q4)
                {
                    AntennaPath::Main
                } else {
                    self.active_ant
                }
            }
            AntDivMode::Disabled | AntDivMode::AutoByEfuse => {
                if rfe.ant_switch_polarity_aux {
                    AntennaPath::Aux
                } else {
                    AntennaPath::Main
                }
            }
        };

        if target != self.active_ant {
            self.program_antenna_pin(host, target, rfe.ant_switch_polarity_aux);
            self.active_ant = target;
        }
        self.active_ant
    }

    fn program_antenna_pin(&self, host: &RtlHost, ant: AntennaPath, polarity_inv: bool) {
        let sel = match (ant, polarity_inv) {
            (AntennaPath::Main, false) | (AntennaPath::Aux, true) => 0x2,
            (AntennaPath::Aux, false) | (AntennaPath::Main, true) => 0x1,
        };
        write32_mask(host, REG_RFE_CTRL8, 0x0f, sel);
    }
}
