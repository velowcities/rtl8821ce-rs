//! RTL8821C PHYDM: false-alarm statistics, DIG (dynamic initial gain),
//! CCK packet-detection level adaptation, and firmware IQK trigger.
//!
//! DIG and CCK-PD mirror the rtw88 / Windows `rtwlane.sys` 8821C decision
//! logic (`rtw_phy_dig()`, `rtw_phy_cck_pd()`, `rtw8821c_phy_cck_pd_set()`
//! and vendor `phydm_cckpd_type2()`).

use crate::hal::fw::{send_iqk_packet, H2cMailbox};
use crate::hal::reg::{
    read32_mask, read_rf_a, write32_clr, write32_mask, write32_set, write_rf_sipi_a, RF_DTXLOK,
    RFREG_MASK,
};
use crate::RtlHost;

pub const REG_DIG_A: u32 = 0x0c50;
pub const REG_PWRTH: u32 = 0x0a08;
pub const REG_PWRTH2: u32 = 0x0aa8;
pub const REG_FA_OFDM: u32 = 0x0f48;
pub const REG_FA_CCK: u32 = 0x0a5c;
pub const REG_CRC_CCK: u32 = 0x0f04;
pub const REG_CRC_OFDM: u32 = 0x0f14;
pub const REG_CRC_HT: u32 = 0x0f10;
pub const REG_CRC_VHT: u32 = 0x0f0c;
pub const REG_FAS: u32 = 0x09a4;
pub const REG_RXDESC: u32 = 0x0a2c;
pub const REG_CNTRST: u32 = 0x0b58;
pub const REG_IQKFAILMSK: u32 = 0x1bf0;
pub const REG_RXPSEL: u32 = 0x0808;

pub const DIG_MIN_8821C: u8 = 0x1c;
pub const DIG_MAX_8821C: u8 = 0x5a;

const DIG_PERF_FA_TH_LOW: u16 = 250;
const DIG_PERF_FA_TH_HIGH: u16 = 500;
const DIG_PERF_FA_TH_EXTRA_HIGH: u16 = 750;
const DIG_PERF_MAX: u8 = 0x5a;
const DIG_PERF_MID: u8 = 0x40;
const DIG_CVRG_FA_TH_LOW: u16 = 2000;
const DIG_CVRG_FA_TH_HIGH: u16 = 4000;
const DIG_CVRG_FA_TH_EXTRA_HIGH: u16 = 5000;
const DIG_CVRG_MAX: u8 = 0x2a;
const DIG_CVRG_MID: u8 = 0x26;
const DIG_CVRG_MIN: u8 = 0x1c;
const DIG_RSSI_GAIN_OFFSET: u8 = 15;

const CCK_PD_FA_LV1_MIN: u32 = 1000;
const CCK_PD_FA_LV0_MAX: u32 = 500;
const CCK_PD_IGI_LV4_VAL: u8 = 0x38;
const CCK_PD_IGI_LV3_VAL: u8 = 0x2a;
const CCK_PD_IGI_LV2_VAL: u8 = 0x24;
const CCK_PD_RSSI_LV4_VAL: u8 = 32;
const CCK_PD_RSSI_LV3_VAL: u8 = 32;
const CCK_PD_RSSI_LV2_VAL: u8 = 24;
const CCK_PD_LV_MAX: u8 = 5;
const CCK_PD_TH: [u32; 5] = [3, 7, 13, 13, 13];
const CCK_FA_AVG_RESET: u32 = 0xffff_ffff;

/// EWMA weight for the per-frame RSSI average fed to DIG/CCK-PD/RA.
const RSSI_EWMA_WEIGHT: u32 = 8;

#[derive(Debug, Clone, Copy, Default)]
pub struct FalseAlarmStats {
    pub cck_fa: u16,
    pub ofdm_fa: u16,
    pub total_fa: u32,
    pub cck_ok: u16,
    pub ofdm_ok: u16,
    pub ht_ok: u16,
    pub vht_ok: u16,
    pub cck_err: u16,
    pub ofdm_err: u16,
    pub ht_err: u16,
    pub vht_err: u16,
}

#[inline]
fn clamp_u8(v: u8, lo: u8, hi: u8) -> u8 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[derive(Debug)]
pub struct PhyDmState {
    pub current_igi: u8,
    pub last_fa: FalseAlarmStats,
    pub igi_history: [u8; 4],
    pub fa_history: [u16; 4],
    pub igi_bitmap: u8,
    pub min_rssi: u8,
    pub pre_min_rssi: u8,
    /// Per-frame RSSI average in Q4 (percent * 16).
    avg_rssi_q4: u32,
    pub rssi_samples: u32,
    pub cck_fa_avg: u32,
    pub cck_pd_lv: u8,
    pub cck_pd_default: u8,
    damping: bool,
    damping_cnt: u8,
    damping_rssi: u8,
}

impl PhyDmState {
    pub const fn new() -> Self {
        Self {
            current_igi: 0x26,
            last_fa: FalseAlarmStats {
                cck_fa: 0,
                ofdm_fa: 0,
                total_fa: 0,
                cck_ok: 0,
                ofdm_ok: 0,
                ht_ok: 0,
                vht_ok: 0,
                cck_err: 0,
                ofdm_err: 0,
                ht_err: 0,
                vht_err: 0,
            },
            igi_history: [0x26, 0, 0, 0],
            fa_history: [0; 4],
            igi_bitmap: 0,
            min_rssi: 0,
            pre_min_rssi: 0,
            avg_rssi_q4: 0,
            rssi_samples: 0,
            cck_fa_avg: CCK_FA_AVG_RESET,
            cck_pd_lv: 0,
            cck_pd_default: 15,
            damping: false,
            damping_cnt: 0,
            damping_rssi: 0,
        }
    }

    /// Seed the hardware IGI read back after `phy_set_param()`.
    pub fn set_hw_igi(&mut self, igi: u8) {
        self.current_igi = igi;
        self.igi_history = [igi, 0, 0, 0];
    }

    pub fn set_cck_pd_default(&mut self, v: u8) {
        self.cck_pd_default = v & 0x1f;
    }

    /// Feed one decoded RX frame's RSSI (percent, `dBm + 100`).
    pub fn note_rssi(&mut self, rssi_pct: u8) {
        let sample = (rssi_pct.min(100) as u32) << 4;
        if self.rssi_samples == 0 {
            self.avg_rssi_q4 = sample;
        } else {
            self.avg_rssi_q4 =
                (self.avg_rssi_q4 * (RSSI_EWMA_WEIGHT - 1) + sample) / RSSI_EWMA_WEIGHT;
        }
        self.rssi_samples = self.rssi_samples.saturating_add(1);
    }

    pub fn avg_rssi(&self) -> u8 {
        ((self.avg_rssi_q4 + 8) >> 4).min(100) as u8
    }

    /// Drop per-association RSSI history (called when a new association starts).
    pub fn reset_rssi_stats(&mut self) {
        self.avg_rssi_q4 = 0;
        self.rssi_samples = 0;
        self.min_rssi = 0;
        self.pre_min_rssi = 0;
    }

    pub fn poll_false_alarm(&mut self, host: &RtlHost) -> FalseAlarmStats {
        // rtw8821c_false_alarm_statistics(): CCK counters only count when the
        // CCK receive path is enabled (`REG_RXPSEL & BIT(28)`).
        let cck_en = (host.read32(REG_RXPSEL) & (1 << 28)) != 0;
        let cck_fa = host.read16(REG_FA_CCK);
        let ofdm_fa = host.read16(REG_FA_OFDM);
        let total_fa = ofdm_fa as u32 + if cck_en { cck_fa as u32 } else { 0 };

        let crc_cck = host.read32(REG_CRC_CCK);
        let crc_ofdm = host.read32(REG_CRC_OFDM);
        let crc_ht = host.read32(REG_CRC_HT);
        let crc_vht = host.read32(REG_CRC_VHT);
        let stats = FalseAlarmStats {
            cck_fa,
            ofdm_fa,
            total_fa,
            cck_ok: (crc_cck & 0xffff) as u16,
            ofdm_ok: (crc_ofdm & 0xffff) as u16,
            ht_ok: (crc_ht & 0xffff) as u16,
            vht_ok: (crc_vht & 0xffff) as u16,
            cck_err: (crc_cck >> 16) as u16,
            ofdm_err: (crc_ofdm >> 16) as u16,
            ht_err: (crc_ht >> 16) as u16,
            vht_err: (crc_vht >> 16) as u16,
        };

        // Reset counters
        write32_set(host, REG_FAS, 1 << 17);
        write32_clr(host, REG_FAS, 1 << 17);
        write32_clr(host, REG_RXDESC, 1 << 15);
        write32_set(host, REG_RXDESC, 1 << 15);
        write32_set(host, REG_CNTRST, 1 << 0);
        write32_clr(host, REG_CNTRST, 1 << 0);

        self.last_fa = stats;
        stats
    }

    /// `rtw_phy_dig_check_damping()`: freeze DIG while IGI oscillates around
    /// the false-alarm threshold.
    fn check_damping(&mut self) -> bool {
        const FA_LO: u16 = DIG_PERF_FA_TH_LOW;
        const FA_HI: u16 = DIG_PERF_FA_TH_HIGH;

        if self.damping {
            let diff = if self.min_rssi > self.damping_rssi {
                self.min_rssi - self.damping_rssi
            } else {
                self.damping_rssi - self.min_rssi
            };
            let cnt = self.damping_cnt;
            self.damping_cnt = self.damping_cnt.saturating_add(1);
            if diff > 3 || cnt > 20 {
                self.damping = false;
                return false;
            }
            return true;
        }

        let h = self.igi_history;
        let fa = self.fa_history;
        let bitmap = self.igi_bitmap & 0x0f;
        let mut damping = false;
        match bitmap {
            5 => {
                // down -> up -> down -> up
                if h[0] > h[1]
                    && h[2] > h[3]
                    && h[0] - h[1] >= 2
                    && h[2] - h[3] >= 2
                    && fa[0] > FA_HI
                    && fa[1] < FA_LO
                    && fa[2] > FA_HI
                    && fa[3] < FA_LO
                {
                    damping = true;
                }
            }
            9 => {
                // up -> down -> down -> up
                if h[0] > h[1]
                    && h[3] > h[2]
                    && h[0] - h[1] >= 4
                    && h[3] - h[2] >= 2
                    && fa[0] > FA_HI
                    && fa[1] < FA_LO
                    && fa[2] < FA_LO
                    && fa[3] > FA_HI
                {
                    damping = true;
                }
            }
            _ => return false,
        }

        if damping {
            self.damping = true;
            self.damping_cnt = 0;
            self.damping_rssi = self.min_rssi;
        }
        damping
    }

    fn record_dig(&mut self, igi: u8, fa: u16) {
        let mut bitmap = (self.igi_bitmap << 1) & 0xfe;
        if igi > self.igi_history[0] {
            bitmap |= 1;
        }
        self.igi_history[3] = self.igi_history[2];
        self.igi_history[2] = self.igi_history[1];
        self.igi_history[1] = self.igi_history[0];
        self.igi_history[0] = igi;

        self.fa_history[3] = self.fa_history[2];
        self.fa_history[2] = self.fa_history[1];
        self.fa_history[1] = self.fa_history[0];
        self.fa_history[0] = fa;

        self.igi_bitmap = bitmap;
    }

    /// `rtw_phy_dig()`: false-alarm driven IGI with RSSI-bounded range.
    pub fn update_dig(&mut self, host: &RtlHost, associated: bool, rssi_pct: u8) -> u8 {
        if rssi_pct > 0 {
            self.pre_min_rssi = self.min_rssi;
            self.min_rssi = rssi_pct;
        }
        if self.min_rssi == 0 {
            self.min_rssi = self.pre_min_rssi;
        }

        if self.check_damping() {
            return self.current_igi;
        }

        let fa_cnt = self.last_fa.total_fa.min(u16::MAX as u32) as u16;
        let pre_igi = self.igi_history[0];

        let mut step: [i32; 3] = [4, 3, 2];
        let fa_th: [u16; 3];
        if associated {
            fa_th = [
                DIG_PERF_FA_TH_EXTRA_HIGH,
                DIG_PERF_FA_TH_HIGH,
                DIG_PERF_FA_TH_LOW,
            ];
            if self.pre_min_rssi > self.min_rssi {
                step = [6, 4, 2];
            }
        } else {
            fa_th = [
                DIG_CVRG_FA_TH_EXTRA_HIGH,
                DIG_CVRG_FA_TH_HIGH,
                DIG_CVRG_FA_TH_LOW,
            ];
        }

        let mut cur = pre_igi as i32;
        for level in 0..3 {
            if fa_cnt > fa_th[level] {
                cur += step[level];
                break;
            }
        }
        cur -= 2;

        let (dig_max_cfg, dig_mid, dig_min, min_rssi) = if associated {
            (
                DIG_PERF_MAX,
                DIG_PERF_MID,
                DIG_MIN_8821C,
                if self.min_rssi > DIG_MIN_8821C {
                    self.min_rssi
                } else {
                    DIG_MIN_8821C
                },
            )
        } else {
            (DIG_CVRG_MAX, DIG_CVRG_MID, DIG_CVRG_MIN, DIG_CVRG_MIN)
        };

        // DIG max is bounded by the minimum RSSI plus a +15 gain offset.
        let max_by_rssi = min_rssi.saturating_add(DIG_RSSI_GAIN_OFFSET);
        let upper_limit = if dig_max_cfg < max_by_rssi {
            dig_max_cfg
        } else {
            max_by_rssi
        };
        let lower = clamp_u8(min_rssi, dig_min, dig_mid);
        let upper = clamp_u8(lower.saturating_add(DIG_RSSI_GAIN_OFFSET), dig_min, upper_limit);
        let cur = clamp_u8(cur.max(0) as u8, lower, upper);

        self.record_dig(cur, fa_cnt);

        if cur != pre_igi {
            write32_mask(host, REG_DIG_A, 0x7f, cur as u32);
            self.current_igi = cur;
        }
        cur
    }

    /// `rtw_phy_cck_pd()` + `rtw8821c_phy_cck_pd_set()`: link-state CCK packet
    /// detection level (PWRTH / PWRTH2).
    pub fn update_cck_pd(&mut self, host: &RtlHost, associated: bool, band_2g: bool) {
        if !band_2g {
            return;
        }
        let cck_fa = self.last_fa.cck_fa as u32;
        if self.cck_fa_avg == CCK_FA_AVG_RESET {
            self.cck_fa_avg = cck_fa;
        } else {
            self.cck_fa_avg = (self.cck_fa_avg * 3 + cck_fa) >> 2;
        }

        let igi = self.igi_history[0];
        let rssi = self.min_rssi;
        let level: Option<u8> = if associated {
            if igi > CCK_PD_IGI_LV4_VAL && rssi > CCK_PD_RSSI_LV4_VAL {
                Some(4)
            } else if igi > CCK_PD_IGI_LV3_VAL && rssi > CCK_PD_RSSI_LV3_VAL {
                Some(3)
            } else if igi > CCK_PD_IGI_LV2_VAL || rssi > CCK_PD_RSSI_LV2_VAL {
                Some(2)
            } else if self.cck_fa_avg > CCK_PD_FA_LV1_MIN {
                Some(1)
            } else if self.cck_fa_avg < CCK_PD_FA_LV0_MAX {
                Some(0)
            } else {
                None
            }
        } else if self.cck_fa_avg > CCK_PD_FA_LV1_MIN {
            Some(1)
        } else if self.cck_fa_avg < CCK_PD_FA_LV0_MAX {
            Some(0)
        } else {
            None
        };

        let Some(new_lvl) = level else { return };
        if new_lvl >= CCK_PD_LV_MAX || new_lvl == self.cck_pd_lv {
            return;
        }
        write32_mask(host, REG_PWRTH, 0x003f_0000, CCK_PD_TH[new_lvl as usize]);
        write32_mask(
            host,
            REG_PWRTH2,
            0x001f_0000,
            (self.cck_pd_default + new_lvl * 2) as u32,
        );
        self.cck_fa_avg = CCK_FA_AVG_RESET;
        self.cck_pd_lv = new_lvl;
    }
}

/// Trigger firmware IQK via the H2C packet transport (`H2C_PKT_IQK`, 0x0E).
pub fn trigger_iqk(host: &RtlHost, h2c: &mut H2cMailbox, segment_iqk: bool) -> Result<u8, i32> {
    let seq = h2c.next_seq();
    send_iqk_packet(host, seq, false, segment_iqk)?;

    let mut done = false;
    for _ in 0..300 {
        if read_rf_a(host, RF_DTXLOK, RFREG_MASK) == 0xabcde {
            done = true;
            break;
        }
        host.msleep(20);
    }
    write_rf_sipi_a(host, RF_DTXLOK, RFREG_MASK, 0);
    let mask_raw = read32_mask(host, REG_IQKFAILMSK, 0x00ff_ffff);
    let fail_mask = (mask_raw & 0xff) as u8;
    let reload = (mask_raw >> 16) & 1;
    let mut lb = crate::LogBuf::new();
    lb.push_str("iqk: done=");
    lb.push_dec_u8(u8::from(done));
    lb.push_str(" seg=");
    lb.push_dec_u8(u8::from(segment_iqk));
    lb.push_str(" fail=0x");
    lb.push_hex8(fail_mask);
    lb.push_str(" reload=");
    lb.push_dec_u8(reload as u8);
    lb.push_str(" 1bf0=0x");
    lb.push_hex32(mask_raw);
    host.log(2, lb.as_str());
    Ok(fail_mask)
}
