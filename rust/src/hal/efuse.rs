//! RTL8821CE Efuse reader and logical map parser.
//!
//! Decodes Realtek's 1-byte and 2-byte compressed physical efuse records into
//! the 512-byte logical map and extracts MAC address, all four 42-byte TX power
//! index tables, RFE option, antenna/BT sharing flags, crystal cap, and
//! regulatory info.

use crate::hal::reg::{
    write32_mask, write8_clr, BIT_EF_FLAG, BIT_LDO25_EN, BIT_MASK_EFUSE_BANK_SEL,
    BIT_MASK_EF_ADDR, BIT_MASK_EF_DATA, BIT_SHIFT_EF_ADDR, BITS_EF_ADDR, REG_EFUSE_CTRL,
    REG_LDO_EFUSE_CTRL, REG_LDO_EFUSE_CTRL25,
};
use crate::RtlHost;

pub const PHY_EFUSE_SIZE: usize = 512;
pub const LOG_EFUSE_SIZE: usize = 512;
pub const PTCT_EFUSE_SIZE: usize = 96;
pub const TXPWR_IDX_TABLE_NUM: usize = 4;
pub const TXPWR_IDX_TABLE_SIZE: usize = 42;

/// Offsets inside a single 42-byte `struct rtw_txpwr_idx`.
pub const T2G_CCK_BASE: usize = 0; // 6 bytes
pub const T2G_BW40_BASE: usize = 6; // 5 bytes
pub const T2G_HT_1S_DIFF: usize = 11; // low nibble = ofdm, high nibble = bw20
pub const T2G_HT_2S_DIFF: usize = 12;
pub const T2G_HT_3S_DIFF: usize = 14;
pub const T2G_HT_4S_DIFF: usize = 16;
pub const T5G_BW40_BASE: usize = 18; // 14 bytes
pub const T5G_HT_1S_DIFF: usize = 32; // low nibble = ofdm, high nibble = bw20
pub const T5G_HT_2S_DIFF: usize = 33; // low = bw20, high = bw40
pub const T5G_HT_3S_DIFF: usize = 34;
pub const T5G_HT_4S_DIFF: usize = 35;
pub const T5G_OFDM_DIFF: usize = 36; // 2 bytes
pub const T5G_VHT_1S_DIFF: usize = 38; // low nibble = bw80, high nibble = bw160
pub const T5G_VHT_2S_DIFF: usize = 39;
pub const T5G_VHT_3S_DIFF: usize = 40;
pub const T5G_VHT_4S_DIFF: usize = 41;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Efuse8821c {
    pub mac_addr: [u8; 6],
    pub rtl_id: u16,
    pub channel_plan: u8,
    pub xtal_k: u8,
    pub thermal_meter: u8,
    pub pa_type: u8,
    pub lna_type_2g: u8,
    pub lna_type_5g: u8,
    pub rf_board_option: u8,
    pub rf_feature_option: u8,
    pub rf_bt_setting: u8,
    pub tx_bb_swing_2g: u8,
    pub tx_bb_swing_5g: u8,
    pub rfe_option: u8,
    pub pkg_type: u8,
    pub rfe_btg: bool,
    pub share_ant: bool,
    pub country_code: [u8; 2],
    pub regd: u8,
    /// Raw 42-byte TX power index tables for RF paths A..D (logical 0x10..0xb8).
    pub txpwr_tables: [[u8; TXPWR_IDX_TABLE_SIZE]; TXPWR_IDX_TABLE_NUM],
}

impl Efuse8821c {
    pub const fn new() -> Self {
        Self {
            mac_addr: [0; 6],
            rtl_id: 0x8821,
            channel_plan: 0x7f,
            xtal_k: 0x20,
            thermal_meter: 0x1a,
            pa_type: 0,
            lna_type_2g: 0,
            lna_type_5g: 0,
            rf_board_option: 0,
            rf_feature_option: 0,
            rf_bt_setting: 0,
            tx_bb_swing_2g: 0,
            tx_bb_swing_5g: 0,
            rfe_option: 0,
            pkg_type: 0,
            rfe_btg: false,
            share_ant: false,
            country_code: [b'0', b'0'],
            regd: 0,
            txpwr_tables: [[0x20; TXPWR_IDX_TABLE_SIZE]; TXPWR_IDX_TABLE_NUM],
        }
    }
}

impl Default for Efuse8821c {
    fn default() -> Self {
        Self::new()
    }
}

/// Read raw 512-byte physical efuse map from Wi-Fi bank 0.
pub fn read_physical_efuse(host: &RtlHost, out: &mut [u8; PHY_EFUSE_SIZE]) -> Result<(), i32> {
    write32_mask(host, REG_LDO_EFUSE_CTRL, BIT_MASK_EFUSE_BANK_SEL, 0);
    // Disable 2.5V LDO during read (`rtw8821c_cfg_ldo25(false)`:
    // byte register REG_LDO_EFUSE_CTRL + 3, bit 7).
    write8_clr(host, REG_LDO_EFUSE_CTRL25, BIT_LDO25_EN);

    let mut efuse_ctl = host.read32(REG_EFUSE_CTRL);
    for (addr, slot) in out.iter_mut().enumerate() {
        efuse_ctl &= !(BIT_MASK_EF_DATA | BITS_EF_ADDR);
        efuse_ctl |= ((addr as u32) & BIT_MASK_EF_ADDR) << BIT_SHIFT_EF_ADDR;
        host.write32(REG_EFUSE_CTRL, efuse_ctl & !BIT_EF_FLAG);

        let mut ready = false;
        for _ in 0..100_000 {
            host.udelay(1);
            efuse_ctl = host.read32(REG_EFUSE_CTRL);
            if (efuse_ctl & BIT_EF_FLAG) != 0 {
                ready = true;
                break;
            }
        }
        if !ready {
            return Err(-16); // -EBUSY
        }
        *slot = (efuse_ctl & BIT_MASK_EF_DATA) as u8;
    }
    Ok(())
}

/// Decompress Realtek physical efuse records into the 512-byte logical efuse map.
pub fn decode_logical_efuse(
    phy_map: &[u8; PHY_EFUSE_SIZE],
    log_map: &mut [u8; LOG_EFUSE_SIZE],
) -> Result<(), i32> {
    log_map.fill(0xff);
    let usable = PHY_EFUSE_SIZE - PTCT_EFUSE_SIZE;
    let mut phy_idx = 0usize;

    while phy_idx + 1 < usable {
        let hdr1 = phy_map[phy_idx];
        let hdr2 = phy_map[phy_idx + 1];
        if hdr1 == 0xff || ((hdr1 & 0x1f) == 0x0f && hdr2 == 0xff) {
            break;
        }

        let (blk_idx, word_en) = if (hdr1 & 0x1f) == 0x0f {
            let blk = (((hdr2 & 0xf0) >> 1) | ((hdr1 >> 5) & 0x07)) as usize;
            let wen = hdr2 & 0x0f;
            phy_idx += 2;
            (blk, wen)
        } else {
            let blk = ((hdr1 & 0xf0) >> 4) as usize;
            let wen = hdr1 & 0x0f;
            phy_idx += 1;
            (blk, wen)
        };

        for i in 0..4usize {
            if (word_en & (1 << i)) != 0 {
                continue;
            }
            let log_idx = (blk_idx << 3) + (i << 1);
            if phy_idx + 1 >= usable || log_idx + 1 >= LOG_EFUSE_SIZE {
                return Err(-22); // -EINVAL
            }
            log_map[log_idx] = phy_map[phy_idx];
            log_map[log_idx + 1] = phy_map[phy_idx + 1];
            phy_idx += 2;
        }
    }
    Ok(())
}

impl Efuse8821c {
    /// Parse 512-byte logical efuse map according to `struct rtw8821c_efuse`.
    pub fn parse_logical(log_map: &[u8; LOG_EFUSE_SIZE]) -> Self {
        let mut out = Self::default();
        out.rtl_id = u16::from_le_bytes([log_map[0x00], log_map[0x01]]);

        for i in 0..TXPWR_IDX_TABLE_NUM {
            let off = 0x10 + i * TXPWR_IDX_TABLE_SIZE;
            out.txpwr_tables[i].copy_from_slice(&log_map[off..off + TXPWR_IDX_TABLE_SIZE]);
        }

        out.channel_plan = log_map[0xb8];
        out.xtal_k = log_map[0xb9];
        out.thermal_meter = log_map[0xba];
        out.pa_type = log_map[0xbc];
        out.lna_type_2g = log_map[0xbd];
        out.lna_type_5g = log_map[0xbf];
        out.rf_board_option = log_map[0xc1];
        out.rf_feature_option = log_map[0xc2];
        out.rf_bt_setting = log_map[0xc3];
        out.tx_bb_swing_2g = log_map[0xc6];
        out.tx_bb_swing_5g = log_map[0xc7];

        let rfe_raw = log_map[0xca];
        out.rfe_option = rfe_raw & 0x1f;
        out.pkg_type = u8::from((rfe_raw & (1 << 5)) != 0);
        out.rfe_btg = matches!(out.rfe_option, 0x2 | 0x4 | 0x7 | 0xa | 0xc | 0xf);
        out.regd = out.rf_board_option & 0x07;
        out.share_ant = (out.rf_bt_setting & 0x01) != 0;

        out.country_code = [log_map[0xcb], log_map[0xcc]];
        out.mac_addr.copy_from_slice(&log_map[0xd0..0xd6]);
        out
    }

    /// `rtw_chip_efuse_info_setup()` sanitisation for erased/0xff fields.
    pub fn sanitize(&mut self) {
        if self.xtal_k == 0xff {
            self.xtal_k = 0;
        }
        if self.pa_type == 0xff {
            self.pa_type = 0;
        }
        if self.lna_type_2g == 0xff {
            self.lna_type_2g = 0;
        }
        if self.lna_type_5g == 0xff {
            self.lna_type_5g = 0;
        }
        if self.channel_plan == 0xff {
            self.channel_plan = 0x7f;
        }
        if self.rf_board_option == 0xff {
            self.rf_board_option = 0;
            self.regd = 0;
        }
        if self.regd == 0xff {
            self.regd = 0;
        }
        if self.tx_bb_swing_2g == 0xff {
            self.tx_bb_swing_2g = 0;
        }
        if self.tx_bb_swing_5g == 0xff {
            self.tx_bb_swing_5g = 0;
        }
    }

    /// Upstream copies RF path B's 2G power index for RFE 2/4 (shared BTG path).
    pub fn txpwr_idx_for_band(&self, channel: u8) -> &[u8; TXPWR_IDX_TABLE_SIZE] {
        let path = if channel <= 14 && matches!(self.rfe_option, 2 | 4) {
            1
        } else {
            0
        };
        &self.txpwr_tables[path]
    }
}

/// Signed 4-bit nibble from a packed efuse byte.
pub const fn signed_nibble(byte: u8, high: bool) -> i8 {
    let v = if high { (byte >> 4) & 0x0f } else { byte & 0x0f };
    if v >= 8 { (v as i8) - 16 } else { v as i8 }
}
