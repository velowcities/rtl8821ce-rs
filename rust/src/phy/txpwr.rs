//! RTL8821C channel switching and TX power index calculation.
//!
//! Ported from `rtw8821c_set_channel()`, `rtw8821c_set_channel_rf()`,
//! `rtw_set_channel_mac()`, `rtw_phy_get_tx_power_index()` and the BB_PG/regulatory
//! table handling in `phy.c`. A configurable boost offset is added on top for
//! experimentation (Windows uses its private HP SAR table, which is not available).

use crate::hal::efuse::{
    signed_nibble, Efuse8821c, T2G_BW40_BASE, T2G_CCK_BASE, T2G_HT_1S_DIFF, T5G_BW40_BASE,
    T5G_HT_1S_DIFF, T5G_VHT_1S_DIFF,
};
use crate::hal::reg::{
    read_rf_a, write32_clr, write32_mask, write32_set, write_rf_sipi_a, BIT_CHECK_CCK_EN,
    BIT_FEN_EN, BIT_MAC_CLK_SEL, BIT_RFMOD, BIT_RFMOD_40M, BIT_RFMOD_80M, B_BTG_SWITCH,
    B_CTRL_SWITCH, B_WL_SWITCH, B_WLA_SWITCH, B_WLG_SWITCH, MAC_CLK_SPEED, REG_ACBB0, REG_ACBBRXFIR,
    REG_ADCCLK, REG_ADC160, REG_AFE_CTRL1, REG_CCK_CHECK, REG_CHFIR, REG_CLKTRK, REG_CPU_DMEM_CON,
    REG_DATA_SC, REG_ENTXCCK, REG_ENRXCCA, REG_RFECTL, REG_RXCCAMSK, REG_RXPSEL, REG_RXSB,
    REG_SYS_CTRL, REG_TXDFIR, REG_TXSCALE_A, REG_TXSF2, REG_TXSF6, REG_USTIME_EDCA,
    REG_USTIME_TSF, REG_WMAC_TRXPTCL_CTL, RF_LUTDBG, RF_XTALX2, RFREG_MASK,
    BIT_WL_PLATFORM_RST,
};
use crate::phy::tables_8821c::{RTW8821C_BB_PG_TYPE0_TBL, RTW8821C_TXPWR_LMT_TYPE0_TBL};
use crate::RtlHost;

pub const REG_TXAGC_BASE_A: u32 = 0x1d00;

// RF18 fields (`rtw8821c.h`)
const RF18_BAND_MASK: u32 = (1 << 16) | (1 << 9) | (1 << 8);
const RF18_BAND_5G: u32 = (1 << 16) | (1 << 8);
const RF18_CHANNEL_MASK: u32 = 0xff;
const RF18_RFSI_MASK: u32 = (1 << 18) | (1 << 17);
const RF18_RFSI_GE: u32 = 1 << 17;
const RF18_RFSI_GT: u32 = 1 << 18;
const RF18_BW_MASK: u32 = (1 << 11) | (1 << 10);
const RF18_BW_20M: u32 = (1 << 11) | (1 << 10);
const RF18_BW_40M: u32 = 1 << 11;
const RF18_BW_80M: u32 = 1 << 10;

const BTG_CCA: u32 = 0x0e;
const WLG_CCA: u32 = 0x12;
const BTG_LNA: u32 = 0xfc84;
const WLG_LNA: u32 = 0x7532;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bandwidth {
    Bw20 = 0,
    Bw40 = 1,
    Bw80 = 2,
}

const CCK_RATES: [u8; 4] = [0x00, 0x01, 0x02, 0x03];
const OFDM_RATES: [u8; 8] = [0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b];
const HT_1S_RATES: [u8; 8] = [0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13];
const VHT_1S_RATES: [u8; 10] = [
    0x2c, 0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35,
];

#[inline]
fn bcd_byte_to_dec(b: u8) -> i16 {
    let hi = ((b >> 4) & 0x0f) as i16;
    let lo = (b & 0x0f) as i16;
    (hi * 10) + lo
}

/// Map a DESC rate index to the BB_PG register address and byte lane.
fn rate_to_pg_addr(rate: u8) -> Option<(u32, u8)> {
    match rate {
        0x00..=0x03 => Some((0x0c20, rate)),
        0x04..=0x07 => Some((0x0c24, rate - 0x04)),
        0x08..=0x0b => Some((0x0c28, rate - 0x08)),
        0x0c..=0x0f => Some((0x0c2c, rate - 0x0c)),
        0x10..=0x13 => Some((0x0c30, rate - 0x10)),
        0x2c..=0x2f => Some((0x0c3c, rate - 0x2c)),
        0x30..=0x33 => Some((0x0c40, rate - 0x30)),
        0x34..=0x35 => Some((0x0c44, rate - 0x34)),
        _ => None,
    }
}

/// Raw power-by-rate offset stored in `RTW8821C_BB_PG_TYPE0_TBL` (BCD).
fn lookup_raw_pwr_by_rate(band: u8, rate: u8) -> Option<i16> {
    let (target_addr, lane) = rate_to_pg_addr(rate)?;
    for row in RTW8821C_BB_PG_TYPE0_TBL {
        if row.band == band && row.rf_path == 0 && row.addr == target_addr {
            let b = ((row.data >> (lane * 8)) & 0xff) as u8;
            return Some(bcd_byte_to_dec(b));
        }
    }
    None
}

/// Public helper retained for diagnostics/tests: absolute BCD rate offset.
pub fn lookup_pwr_by_rate(band: u8, rate: u8) -> i8 {
    lookup_raw_pwr_by_rate(band, rate).unwrap_or(0) as i8
}

/// rtw88 rate-section number for the four 1SS sections used on 8821C.
fn rate_section(rate: u8) -> Option<u8> {
    match rate {
        0x00..=0x03 => Some(0), // CCK
        0x04..=0x0b => Some(1), // OFDM
        0x0c..=0x13 => Some(2), // HT 1SS
        0x2c..=0x35 => Some(4), // VHT 1SS
        _ => None,
    }
}

fn section_base_rate(rs: u8) -> u8 {
    match rs {
        0 => 0x03,  // 11M
        1 => 0x0b,  // 54M
        2 => 0x13,  // MCS7
        4 => 0x33,  // VHT1SS MCS7
        _ => 0,
    }
}

/// `rtw_get_channel_group()`: bonded-channel group index for 2G/5G.
pub fn channel_group(channel: u8, rate: u8) -> u8 {
    match channel {
        1 | 2 | 36 | 38 | 40 | 42 => 0,
        3 | 4 | 5 | 44 | 46 | 48 | 50 => 1,
        6 | 7 | 8 | 52 | 54 | 56 | 58 => 2,
        9 | 10 | 11 | 60 | 62 | 64 => 3,
        12 | 13 | 100 | 102 | 104 | 106 => 4,
        14 => {
            if rate <= 0x03 {
                5
            } else {
                4
            }
        }
        108 | 110 | 112 | 114 => 5,
        116 | 118 | 120 | 122 => 6,
        124 | 126 | 128 | 130 => 7,
        132 | 134 | 136 | 138 => 8,
        140 | 142 | 144 => 9,
        149 | 151 | 153 | 155 => 10,
        157 | 159 | 161 => 11,
        165 | 167 | 169 | 171 => 12,
        173 | 175 | 177 => 13,
        _ => 0,
    }
}

/// Raw absolute power limit from the regulatory table (with WW-min fallback).
pub fn tx_power_limit_raw(regd: u8, band: u8, rs: u8, bw: u8, channel: u8) -> i16 {
    let mut b = bw;
    if rs <= 1 {
        b = 0; // CCK/OFDM only exist at 20 MHz
    } else if rs == 2 && b > 1 {
        b = 1; // HT is at most 40 MHz
    }

    for row in RTW8821C_TXPWR_LMT_TYPE0_TBL {
        if row.regd == regd
            && row.band == band
            && row.bw == b
            && row.rs == rs
            && row.ch == channel
        {
            return row.txpwr_lmt as i16;
        }
    }

    // WW = minimum across all configured regds for the same key
    let mut best: Option<i16> = None;
    for row in RTW8821C_TXPWR_LMT_TYPE0_TBL {
        if row.band == band && row.bw == b && row.rs == rs && row.ch == channel {
            let v = row.txpwr_lmt as i16;
            best = Some(match best {
                Some(cur) => cur.min(v),
                None => v,
            });
        }
    }
    best.unwrap_or(0x3f)
}

fn tx_power_limit_offset(regd: u8, band: u8, rs: u8, bw: Bandwidth, channel: u8) -> i16 {
    let sec_base = lookup_raw_pwr_by_rate(band, section_base_rate(rs)).unwrap_or(0);
    tx_power_limit_raw(regd, band, rs, bw as u8, channel) - sec_base
}

/// Compute the TX power index for one rate, matching `rtw_phy_get_tx_power_index`
/// for the 1SS sections.
pub fn compute_rate_tx_power(
    efuse: &Efuse8821c,
    channel: u8,
    bw: Bandwidth,
    rate: u8,
    regd: u8,
    boost: i8,
) -> u8 {
    let Some(rs) = rate_section(rate) else {
        return 0;
    };
    let band: u8 = if channel <= 14 { 0 } else { 1 };
    let group = channel_group(channel, rate) as usize;
    let t = efuse.txpwr_idx_for_band(channel);
    let mut base: i16;

    if band == 0 {
        if rate <= 0x03 {
            base = t[T2G_CCK_BASE + group.min(5)] as i16;
        } else {
            base = t[T2G_BW40_BASE + group.min(4)] as i16;
            if rate <= 0x0b {
                base += signed_nibble(t[T2G_HT_1S_DIFF], false) as i16; // ofdm
            } else if bw != Bandwidth::Bw40 {
                base += signed_nibble(t[T2G_HT_1S_DIFF], true) as i16; // bw20
            }
        }
    } else {
        if rate <= 0x03 {
            return 0; // CCK is unused on 5 GHz
        }
        let g = group.min(13);
        base = t[T5G_BW40_BASE + g] as i16;
        if rate <= 0x0b {
            base += signed_nibble(t[T5G_HT_1S_DIFF], false) as i16; // ofdm
        } else if rate <= 0x13 {
            if bw == Bandwidth::Bw20 {
                base += signed_nibble(t[T5G_HT_1S_DIFF], true) as i16;
            }
        } else {
            match bw {
                Bandwidth::Bw20 => {
                    base += signed_nibble(t[T5G_HT_1S_DIFF], true) as i16;
                }
                Bandwidth::Bw40 => {}
                Bandwidth::Bw80 => {
                    let g1 = (g + 1).min(13);
                    let avg = (t[T5G_BW40_BASE + g] as i16 + t[T5G_BW40_BASE + g1] as i16) / 2;
                    base = avg + signed_nibble(t[T5G_VHT_1S_DIFF], false) as i16; // bw80
                }
            }
        }
    }

    let raw_off = lookup_raw_pwr_by_rate(band, rate).unwrap_or(0);
    let sec_base = lookup_raw_pwr_by_rate(band, section_base_rate(rs)).unwrap_or(0);
    let off = raw_off - sec_base;
    let lim_off = tx_power_limit_offset(regd, band, rs, bw, channel);
    let mut tx = base + off.min(lim_off) + boost as i16;
    tx = tx.clamp(0, 0x3f);
    tx as u8
}

/// Write per-rate TXAGC power indices. `boost` is added after the regulatory
/// clamp (default 0 = strictly regulatory-limited).
pub fn program_tx_power_path_a(
    host: &RtlHost,
    efuse: &Efuse8821c,
    channel: u8,
    bw: Bandwidth,
    regd: u8,
    boost: i8,
) {
    let sections: &[(u8, &[u8])] = if channel <= 14 {
        &[
            (0, &CCK_RATES),
            (1, &OFDM_RATES),
            (2, &HT_1S_RATES),
            (4, &VHT_1S_RATES),
        ]
    } else {
        &[(1, &OFDM_RATES), (2, &HT_1S_RATES), (4, &VHT_1S_RATES)]
    };

    for &(rs, rates) in sections {
        let mut word: u32 = 0;
        for (i, &rate) in rates.iter().enumerate() {
            let pwr = compute_rate_tx_power(efuse, channel, bw, rate, regd, boost) as u32;
            let lane = (rate & 0x03) as u32;
            word |= (pwr & 0xff) << (lane * 8);
            let last_vht_mcs9 = rs == 4 && i + 1 == rates.len();
            if lane == 3 || last_vht_mcs9 {
                let addr = REG_TXAGC_BASE_A + (rate & 0xfc) as u32;
                host.write32(addr, word);
                word = 0;
            }
        }
    }
}

fn switch_rf_set(host: &RtlHost, rf_set: u8) {
    const SWITCH_TO_BTG: u8 = 0;
    const SWITCH_TO_WLG: u8 = 1;
    const SWITCH_TO_WLA: u8 = 2;

    write32_set(host, REG_CPU_DMEM_CON, BIT_WL_PLATFORM_RST);
    write32_set(host, REG_SYS_CTRL, BIT_FEN_EN);

    let mut reg = host.read32(REG_RFECTL);
    match rf_set {
        SWITCH_TO_BTG => {
            reg |= B_BTG_SWITCH;
            reg &= !(B_CTRL_SWITCH | B_WL_SWITCH | B_WLG_SWITCH | B_WLA_SWITCH);
            write32_mask(host, REG_ENRXCCA, 0x00ff_0000, BTG_CCA);
            write32_mask(host, REG_ENTXCCK, 0x0000_ffff, BTG_LNA);
        }
        SWITCH_TO_WLG => {
            reg |= B_WL_SWITCH | B_WLG_SWITCH;
            reg &= !(B_BTG_SWITCH | B_CTRL_SWITCH | B_WLA_SWITCH);
            write32_mask(host, REG_ENRXCCA, 0x00ff_0000, WLG_CCA);
            write32_mask(host, REG_ENTXCCK, 0x0000_ffff, WLG_LNA);
        }
        SWITCH_TO_WLA => {
            reg |= B_WL_SWITCH | B_WLA_SWITCH;
            reg &= !(B_BTG_SWITCH | B_CTRL_SWITCH | B_WLG_SWITCH);
        }
        _ => {}
    }
    host.write32(REG_RFECTL, reg);
}

fn set_channel_rf(host: &RtlHost, efuse: &Efuse8821c, channel: u8, bw: Bandwidth) {
    let orig18 = read_rf_a(host, 0x18, RFREG_MASK);
    let mut rf18 = orig18;
    rf18 &= !(RF18_BAND_MASK | RF18_CHANNEL_MASK | RF18_RFSI_MASK | RF18_BW_MASK);
    if channel > 14 {
        rf18 |= RF18_BAND_5G;
    }
    rf18 |= (channel as u32) & RF18_CHANNEL_MASK;
    if (100..=140).contains(&channel) {
        rf18 |= RF18_RFSI_GE;
    } else if channel > 140 {
        rf18 |= RF18_RFSI_GT;
    }
    rf18 |= match bw {
        Bandwidth::Bw20 => RF18_BW_20M,
        Bandwidth::Bw40 => RF18_BW_40M,
        Bandwidth::Bw80 => RF18_BW_80M,
    };

    if channel <= 14 {
        switch_rf_set(host, if efuse.rfe_btg { 0 } else { 1 });
        write_rf_sipi_a(host, RF_LUTDBG, 1 << 6, 1);
        write_rf_sipi_a(host, 0x64, 0x0f, 0x0f);
    } else {
        switch_rf_set(host, 2);
        write_rf_sipi_a(host, RF_LUTDBG, 1 << 6, 0);
    }
    write_rf_sipi_a(host, 0x18, RFREG_MASK, rf18);
    write_rf_sipi_a(host, RF_XTALX2, 1 << 19, 0);
    write_rf_sipi_a(host, RF_XTALX2, 1 << 19, 1);
}

fn set_channel_rxdfir(host: &RtlHost, bw: Bandwidth) {
    match bw {
        Bandwidth::Bw40 => {
            write32_mask(host, REG_ACBB0, 3 << 28, 2);
            write32_mask(host, REG_ACBBRXFIR, 3 << 28, 2);
            write32_mask(host, REG_TXDFIR, 1 << 31, 0);
            write32_mask(host, REG_CHFIR, 1 << 31, 0);
        }
        Bandwidth::Bw80 => {
            write32_mask(host, REG_ACBB0, 3 << 28, 2);
            write32_mask(host, REG_ACBBRXFIR, 3 << 28, 1);
            write32_mask(host, REG_TXDFIR, 1 << 31, 0);
            write32_mask(host, REG_CHFIR, 1 << 31, 1);
        }
        Bandwidth::Bw20 => {
            write32_mask(host, REG_ACBB0, 3 << 28, 2);
            write32_mask(host, REG_ACBBRXFIR, 3 << 28, 2);
            write32_mask(host, REG_TXDFIR, 1 << 31, 1);
            write32_mask(host, REG_CHFIR, 1 << 31, 0);
        }
    }
}

fn set_channel_mac(host: &RtlHost, channel: u8, bw: Bandwidth, primary_ch_idx: u8) {
    const RTW_SC_20_UPPER: u8 = 1;
    const RTW_SC_20_UPMOST: u8 = 3;
    const RTW_SC_40_UPPER: u8 = 9;
    const RTW_SC_40_LOWER: u8 = 10;

    // Upstream only selects the 40 MHz sub-channel for 80 MHz operation; for
    // 20/40 MHz txsc40 is left as 0 (DONT_CARE).
    let txsc20 = primary_ch_idx;
    let txsc40 = if bw == Bandwidth::Bw80 {
        if txsc20 == RTW_SC_20_UPPER || txsc20 == RTW_SC_20_UPMOST {
            RTW_SC_40_UPPER
        } else {
            RTW_SC_40_LOWER
        }
    } else {
        0
    };
    host.write8(
        REG_DATA_SC,
        (txsc20 & 0x0f) | ((txsc40 & 0x0f) << 4),
    );

    let mut value32 = host.read32(REG_WMAC_TRXPTCL_CTL) & !BIT_RFMOD;
    match bw {
        Bandwidth::Bw80 => value32 |= BIT_RFMOD_80M,
        Bandwidth::Bw40 => value32 |= BIT_RFMOD_40M,
        Bandwidth::Bw20 => {}
    }
    host.write32(REG_WMAC_TRXPTCL_CTL, value32);

    // 8821C is 3081 WCPU: configure 80 MHz MAC clock domain
    let value32 = host.read32(REG_AFE_CTRL1) & !BIT_MAC_CLK_SEL;
    host.write32(REG_AFE_CTRL1, value32);
    host.write8(REG_USTIME_TSF, MAC_CLK_SPEED);
    host.write8(REG_USTIME_EDCA, MAC_CLK_SPEED);

    let mut value8 = host.read8(REG_CCK_CHECK) & !(BIT_CHECK_CCK_EN as u8);
    if channel > 14 {
        value8 |= BIT_CHECK_CCK_EN as u8;
    }
    host.write8(REG_CCK_CHECK, value8);
}

fn set_channel_bb(
    host: &RtlHost,
    efuse: &Efuse8821c,
    ch_param: &[u32; 3],
    channel: u8,
    bw: Bandwidth,
    primary_ch_idx: u8,
) {
    let _ = efuse;
    if channel <= 14 {
        write32_mask(host, REG_RXPSEL, 1 << 28, 1);
        write32_mask(host, REG_CCK_CHECK, 1 << 7, 0);
        write32_mask(host, REG_ENTXCCK, 1 << 18, 0);
        write32_mask(host, REG_RXCCAMSK, 0x0000_fc00, 15);
        write32_mask(host, REG_TXSCALE_A, 0x0f00, 0);
        write32_mask(host, REG_CLKTRK, 0x1ffe_0000, 0x96a);

        if channel == 14 {
            write32_mask(host, REG_TXSF2, 0xffff_ffff, 0x0000_b81c);
            write32_mask(host, REG_TXSF6, 0x0000_ffff, 0x0000);
            write32_mask(host, crate::hal::reg::REG_TXFILTER, 0xffff_ffff, 0x0000_3667);
        } else {
            write32_mask(host, REG_TXSF2, 0xffff_ffff, ch_param[0]);
            write32_mask(host, REG_TXSF6, 0x0000_ffff, ch_param[1] & 0xffff);
            write32_mask(host, crate::hal::reg::REG_TXFILTER, 0xffff_ffff, ch_param[2]);
        }
    } else if channel > 35 {
        write32_mask(host, REG_ENTXCCK, 1 << 18, 1);
        write32_mask(host, REG_CCK_CHECK, 1 << 7, 1);
        write32_mask(host, REG_RXPSEL, 1 << 28, 0);
        write32_mask(host, REG_RXCCAMSK, 0x0000_fc00, 15);

        let txscale = match channel {
            36..=64 => 1,
            100..=144 => 2,
            149.. => 3,
            _ => 0,
        };
        write32_mask(host, REG_TXSCALE_A, 0x0f00, txscale);

        let clktrk = match channel {
            36..=48 => 0x494,
            52..=64 => 0x453,
            100..=116 => 0x452,
            118..=177 => 0x412,
            _ => 0x494,
        };
        write32_mask(host, REG_CLKTRK, 0x1ffe_0000, clktrk);
    }

    match bw {
        Bandwidth::Bw20 => {
            let mut v = host.read32(REG_ADCCLK);
            v = (v & 0xffcf_fc00) | 0x1001_0000;
            host.write32(REG_ADCCLK, v);
            write32_mask(host, REG_ADC160, 1 << 30, 1);
        }
        Bandwidth::Bw40 => {
            if primary_ch_idx == 1 {
                write32_set(host, REG_RXSB, 1 << 4);
            } else {
                write32_clr(host, REG_RXSB, 1 << 4);
            }
            let mut v = host.read32(REG_ADCCLK);
            v = (v & 0xff3f_f300) | 0x2002_0000 | (((primary_ch_idx as u32) & 0xf) << 2) | 1;
            host.write32(REG_ADCCLK, v);
            write32_mask(host, REG_ADC160, 1 << 30, 1);
        }
        Bandwidth::Bw80 => {
            let mut v = host.read32(REG_ADCCLK);
            v = (v & 0xfcff_cf00) | 0x4004_0000 | (((primary_ch_idx as u32) & 0xf) << 2) | 2;
            host.write32(REG_ADCCLK, v);
            write32_mask(host, REG_ADC160, 1 << 30, 1);
        }
    }
}

fn set_channel_bb_swing(host: &RtlHost, efuse: &Efuse8821c, channel: u8) {
    let swing_tbl = [0x200u32, 0x16a, 0x101, 0x0b6];
    let mut swing_idx = if channel <= 14 {
        efuse.tx_bb_swing_2g
    } else {
        efuse.tx_bb_swing_5g
    };
    if swing_idx > 9 {
        swing_idx = 0;
    }
    write32_mask(
        host,
        REG_TXSCALE_A,
        0xffe0_0000,
        swing_tbl[(swing_idx / 3) as usize],
    );
}

/// Full `rtw8821c_set_channel()` (center channel, bandwidth, primary sub-channel index).
pub fn set_channel_8821c(
    host: &RtlHost,
    efuse: &Efuse8821c,
    ch_param: &[u32; 3],
    channel: u8,
    bw: Bandwidth,
    primary_ch_idx: u8,
) {
    set_channel_bb(host, efuse, ch_param, channel, bw, primary_ch_idx);
    set_channel_bb_swing(host, efuse, channel);
    set_channel_mac(host, channel, bw, primary_ch_idx);
    set_channel_rf(host, efuse, channel, bw);
    set_channel_rxdfir(host, bw);
}
