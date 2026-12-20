//! RTL8821C TX power tracking (`rtw8821c_pwr_track` / `rtw8821c_phy_pwrtrack`).
//!
//! Every other watchdog tick this triggers an RF thermal-meter conversion
//! (`RF_T_METER` 0x42 bits 17:16 = 3) and on the next tick reads the result
//! (bits 15:10). The reading is smoothed with the same EWMA (weight 4,
//! precision 10) as rtw88, the delta against the efuse `thermal_meter`
//! calibration point indexes the 2G/5G swing tables, and a changed delta
//! reprograms `REG_TXAGCIDX (0x0c94)` and the `REG_TXSCALE_A (0x0c1c)` BB
//! swing so TX power stays flat as the chip heats up.

use crate::hal::efuse::Efuse8821c;
use crate::hal::reg::{read_rf_a, write32_mask, write_rf_sipi_a};
use crate::phy::txpwr::{compute_rate_tx_power, Bandwidth};
use crate::RtlHost;

pub const REG_TXSCALE_A: u32 = 0x0c1c;
pub const REG_TXAGCIDX: u32 = 0x0c94;
const RF_T_METER: u32 = 0x42;
const THERMAL_TRIGGER_MASK: u32 = 0x0003_0000;
const THERMAL_VALUE_MASK: u32 = 0x0000_fc00;
const MAX_POWER_INDEX: i16 = 0x3f;
const PWR_TRK_TBL_SZ: usize = 30;

const TXSCALE_TBL: [u32; 37] = [
    0x081, 0x088, 0x090, 0x099, 0x0a2, 0x0ac, 0x0b6, 0x0c0, 0x0cc, 0x0d8, 0x0e5, 0x0f2, 0x101,
    0x110, 0x120, 0x131, 0x143, 0x156, 0x16a, 0x180, 0x197, 0x1af, 0x1c8, 0x1e3, 0x200, 0x21e,
    0x23e, 0x261, 0x285, 0x2ab, 0x2d3, 0x2fe, 0x32b, 0x35c, 0x38e, 0x3c4, 0x3fe,
];

const PWRTRK_2GA_N: [u8; PWR_TRK_TBL_SZ] = [
    0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 7, 7, 8, 8, 9,
];
const PWRTRK_2GA_P: [u8; PWR_TRK_TBL_SZ] = [
    0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 4, 4, 5, 5, 5, 5, 6, 6, 6, 7, 7, 7, 8, 8, 9, 9, 9, 9,
];
const PWRTRK_2G_CCK_A_N: [u8; PWR_TRK_TBL_SZ] = [
    0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 9,
];
const PWRTRK_2G_CCK_A_P: [u8; PWR_TRK_TBL_SZ] = [
    0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5, 6, 6, 7, 7, 7, 8, 8, 9, 9, 9, 9, 9, 9,
];

const PWRTRK_5GA_N: [[u8; PWR_TRK_TBL_SZ]; 3] = [
    [
        0, 1, 1, 2, 3, 3, 3, 4, 4, 5, 5, 6, 6, 6, 7, 8, 8, 8, 9, 9, 9, 10, 10, 11, 11, 12, 12,
        12, 12, 12,
    ],
    [
        0, 1, 1, 1, 2, 3, 3, 4, 4, 5, 5, 5, 6, 6, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 12, 12,
        12, 12, 12,
    ],
    [
        0, 1, 2, 2, 3, 4, 4, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 9, 10, 10, 11, 11, 12, 12, 12,
        12, 12, 12,
    ],
];
const PWRTRK_5GA_P: [[u8; PWR_TRK_TBL_SZ]; 3] = [
    [
        0, 1, 1, 2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 11, 11, 12, 12, 12, 12,
        12, 12, 12,
    ],
    [
        0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 5, 6, 7, 7, 8, 8, 9, 10, 10, 11, 11, 12, 12, 12, 12, 12,
        12, 12, 12,
    ],
    [
        0, 1, 1, 1, 2, 3, 3, 3, 4, 4, 4, 5, 6, 6, 7, 7, 8, 8, 9, 10, 10, 11, 11, 12, 12, 12, 12,
        12, 12, 12,
    ],
];

#[derive(Debug)]
pub struct PwrTrackState {
    triggered: bool,
    thermal_q10: u32,
    pub thermal_avg: u8,
    samples: u32,
    init_pending: bool,
    pub delta_idx: i8,
    delta_last: i8,
    default_ofdm_index: u8,
}

impl PwrTrackState {
    pub const fn new() -> Self {
        Self {
            triggered: false,
            thermal_q10: 0,
            thermal_avg: 0,
            samples: 0,
            init_pending: true,
            delta_idx: 0,
            delta_last: 0,
            default_ofdm_index: 24,
        }
    }

    /// Derive `default_ofdm_index` from the programmed `TXSCALE_A` swing.
    pub fn init_from_hw(&mut self, host: &RtlHost) {
        let swing = (host.read32(REG_TXSCALE_A) >> 21) & 0x7ff;
        if let Some(idx) = TXSCALE_TBL.iter().position(|&v| v == swing) {
            self.default_ofdm_index = idx as u8;
        } else {
            self.default_ofdm_index = 24;
        }
    }

    fn band_tables(channel: u8, tx_rate: u8) -> (&'static [u8; PWR_TRK_TBL_SZ], &'static [u8; PWR_TRK_TBL_SZ]) {
        if channel <= 14 {
            if tx_rate <= 0x03 {
                (&PWRTRK_2G_CCK_A_P, &PWRTRK_2G_CCK_A_N)
            } else {
                (&PWRTRK_2GA_P, &PWRTRK_2GA_N)
            }
        } else {
            let idx = match channel {
                0..=64 => 0,
                65..=144 => 1,
                _ => 2,
            };
            (&PWRTRK_5GA_P[idx], &PWRTRK_5GA_N[idx])
        }
    }

    fn txagc_swing_offset(
        delta_pwr_idx: i8,
        pwr_idx_offset: u8,
        pwr_idx_offset_lower: i8,
        default_ofdm_index: u8,
    ) -> (i8, u8) {
        let offset = pwr_idx_offset.min(0xf) as i16;
        let lower = (pwr_idx_offset_lower as i16).max(-15);
        let swing_upper_bound = default_ofdm_index.saturating_add(10);
        let base = default_ofdm_index as i16;
        let d = delta_pwr_idx as i16;
        let mut agc_index: i16;
        let mut swing_index: i16;

        if d >= 0 {
            if d <= offset {
                agc_index = d;
                swing_index = base;
            } else {
                agc_index = offset;
                swing_index = (base + d - offset).min(swing_upper_bound as i16);
            }
        } else if d >= lower {
            agc_index = d;
            swing_index = base;
        } else {
            if base > lower - d {
                swing_index = base + d - lower;
            } else {
                swing_index = 0;
            }
            agc_index = lower;
        }

        if swing_index < 0 {
            swing_index = 0;
        }
        if swing_index as usize >= TXSCALE_TBL.len() {
            swing_index = (TXSCALE_TBL.len() - 1) as i16;
        }
        (agc_index as i8, swing_index as u8)
    }

    fn program_pwr(&self, host: &RtlHost, efuse: &Efuse8821c, channel: u8, bw: Bandwidth, regd: u8, tx_rate: u8) {
        let tx_pwr_idx = compute_rate_tx_power(efuse, channel, bw, tx_rate, regd, 0).min(MAX_POWER_INDEX as u8) as i16;
        let pwr_idx_offset = (MAX_POWER_INDEX - tx_pwr_idx).max(0) as u8;
        let pwr_idx_offset_lower = (-tx_pwr_idx) as i8;
        let (agc, swing) = Self::txagc_swing_offset(
            self.delta_idx,
            pwr_idx_offset,
            pwr_idx_offset_lower,
            self.default_ofdm_index,
        );
        // REG_TXAGCIDX bits 6:1 hold the signed AGC index offset.
        write32_mask(host, REG_TXAGCIDX, 0x7e, (agc as i32 as u32) & 0x3f);
        write32_mask(host, REG_TXSCALE_A, 0xffe0_0000, TXSCALE_TBL[swing as usize]);
    }

    /// One watchdog step of `rtw8821c_pwr_track()`.
    pub fn pwr_track(
        &mut self,
        host: &RtlHost,
        efuse: &Efuse8821c,
        channel: u8,
        bw: Bandwidth,
        regd: u8,
        tx_rate: u8,
    ) {
        if efuse.thermal_meter == 0xff {
            return;
        }
        if !self.triggered {
            write_rf_sipi_a(host, RF_T_METER, THERMAL_TRIGGER_MASK, 0x3);
            self.triggered = true;
            return;
        }
        self.triggered = false;

        let thermal = (read_rf_a(host, RF_T_METER, THERMAL_VALUE_MASK) & 0x3f) as u8;
        let sample = (thermal as u32) << 10;
        if self.samples == 0 {
            self.thermal_q10 = sample;
        } else {
            self.thermal_q10 = (self.thermal_q10 * 3 + sample) / 4;
        }
        self.samples = self.samples.saturating_add(1);
        self.thermal_avg = ((self.thermal_q10 + 512) >> 10).min(255) as u8;

        if self.init_pending {
            self.init_pending = false;
            return;
        }
        if self.thermal_avg == thermal {
            return;
        }

        let diff = if self.thermal_avg > efuse.thermal_meter {
            self.thermal_avg - efuse.thermal_meter
        } else {
            efuse.thermal_meter - self.thermal_avg
        };
        let delta = (diff as usize).min(PWR_TRK_TBL_SZ - 1);
        let (pos, neg) = Self::band_tables(channel, tx_rate);
        let new_delta: i8 = if self.thermal_avg > efuse.thermal_meter {
            pos[delta] as i8
        } else {
            -(neg[delta] as i8)
        };
        if new_delta == self.delta_last {
            return;
        }
        self.delta_last = new_delta;
        self.delta_idx = new_delta;
        self.program_pwr(host, efuse, channel, bw, regd, tx_rate.min(0x35));
        {
            let mut lb = crate::LogBuf::new();
            lb.push_str("pwrtrack: thermal_avg=");
            lb.push_dec_u8(self.thermal_avg);
            lb.push_str(" efuse=");
            lb.push_dec_u8(efuse.thermal_meter);
            lb.push_str(" delta=");
            lb.push_dec_u8(new_delta as u8);
            host.log(2, lb.as_str());
        }
    }
}

impl Default for PwrTrackState {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swing_offset_clamps_and_maps() {
        assert_eq!(PwrTrackState::txagc_swing_offset(0, 20, -10, 24), (0, 24));
        assert_eq!(PwrTrackState::txagc_swing_offset(5, 4, -30, 24), (4, 25));
        assert_eq!(PwrTrackState::txagc_swing_offset(-5, 20, -10, 24), (-5, 24));
        assert_eq!(PwrTrackState::txagc_swing_offset(-14, 20, -10, 24), (-10, 20));
        let (_, sw) = PwrTrackState::txagc_swing_offset(9, 0, -40, 30);
        assert!((sw as usize) < TXSCALE_TBL.len());
    }

    #[test]
    fn band_table_selection() {
        let (p, n) = PwrTrackState::band_tables(6, 0x13);
        assert_eq!(p[29], 9);
        assert_eq!(n[29], 9);
        let (pc, nc) = PwrTrackState::band_tables(6, 0x00);
        assert_eq!(pc[29], 9);
        assert_eq!(nc[29], 9);
        let (p5, _) = PwrTrackState::band_tables(36, 0x13);
        assert_eq!(p5[29], 12);
    }
}
