//! RTL8821CE PCIe RX descriptor (24 bytes) & RX buffer descriptor (8 bytes).
//!
//! Layout matches `struct rtw_rx_desc` (`rx.h`) and `struct rtw_pci_rx_buffer_desc` (`pci.h`).

pub const RX_PKT_DESC_SIZE: usize = 24;
pub const RX_BUF_DESC_SIZE: usize = 8;
pub const RTK_MAX_RX_DESC_NUM: u32 = 512;
pub const RTK_PCI_RX_BUF_SIZE: u16 = 11454 + 24;

pub const RTK_PCI_RXBD_DESA_MPDUQ: u32 = 0x0338;
pub const RTK_PCI_RXBD_NUM_MPDUQ: u32 = 0x0382;
pub const RTK_PCI_RXBD_IDX_MPDUQ: u32 = 0x03b4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxPktStat {
    pub pkt_len: u16,
    pub crc32: bool,
    pub icv_err: bool,
    pub drv_info_size: u8,
    pub enc_type: u8,
    pub shift: u8,
    pub physt: bool,
    pub swdec: bool,
    pub mac_id: u8,
    pub is_c2h: bool,
    pub rx_rate: u8,
    pub bw: u8,
    pub tsfl: u32,
}

impl RxPktStat {
    pub fn decode(raw: &[u8; RX_PKT_DESC_SIZE]) -> Self {
        let w0 = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        let w1 = u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
        let w2 = u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]);
        let w3 = u32::from_le_bytes([raw[12], raw[13], raw[14], raw[15]]);
        let w4 = u32::from_le_bytes([raw[16], raw[17], raw[18], raw[19]]);
        let w5 = u32::from_le_bytes([raw[20], raw[21], raw[22], raw[23]]);

        Self {
            pkt_len: (w0 & 0x3fff) as u16,
            crc32: (w0 & (1 << 14)) != 0,
            icv_err: (w0 & (1 << 15)) != 0,
            drv_info_size: ((w0 >> 16) & 0x0f) as u8 * 8,
            enc_type: ((w0 >> 20) & 0x07) as u8,
            shift: ((w0 >> 24) & 0x03) as u8,
            physt: (w0 & (1 << 26)) != 0,
            swdec: (w0 & (1 << 27)) != 0,
            mac_id: (w1 & 0x7f) as u8,
            is_c2h: (w2 & (1 << 28)) != 0,
            rx_rate: (w3 & 0x7f) as u8,
            bw: ((w4 >> 4) & 0x03) as u8,
            tsfl: w5,
        }
    }

    pub fn decode_rssi_dbm(&self, phy_status: &[u8], rfe_table1: bool) -> i8 {
        if !self.physt || phy_status.len() < 8 {
            return -65;
        }
        let page = phy_status[0] & 0x0f;
        match page {
            0 => {
                // CCK page0: VGA = bits[12:8] of word3; LNA = bits[23], [15:13]
                let w3 = u32::from_le_bytes([phy_status[12], phy_status[13], phy_status[14], phy_status[15]]);
                let vga = ((w3 >> 8) & 0x1f) as i16;
                let lna = ((((w3 >> 23) & 1) << 3) | ((w3 >> 13) & 0x7)) as usize;
                const LNA_TBL_0: [i16; 8] = [22, 8, -6, -22, -31, -40, -46, -52];
                const LNA_TBL_1: [i16; 16] = [10, 6, 2, -2, -6, -10, -14, -17, -20, -24, -28, -31, -34, -37, -40, -44];
                let pwr = if rfe_table1 {
                    if lna < LNA_TBL_1.len() { LNA_TBL_1[lna] - 2 * vga } else { return -120; }
                } else if lna < LNA_TBL_0.len() {
                    LNA_TBL_0[lna] - 2 * vga
                } else {
                    return -120;
                };
                pwr.clamp(-120, -10) as i8
            }
            1 => {
                // OFDM/HT/VHT page1: PWDB_A = bits[15:8] of word0
                let pwdb_a = phy_status[1] as i16;
                (pwdb_a - 110).clamp(-120, -10) as i8
            }
            _ => -65,
        }
    }

    pub const fn payload_offset(&self) -> usize {
        RX_PKT_DESC_SIZE + (self.drv_info_size as usize) + (self.shift as usize)
    }
}

#[cfg(test)]
mod tests {
    use super::RssiFilter;

    #[test]
    fn rssi_filter_rejects_cck_agc_outliers() {
        let mut f = RssiFilter::new();
        assert_eq!(f.update(-64), -64);
        for _ in 0..3 {
            assert_eq!(f.update(-82), -64);
        }
        let mid = f.update(-66);
        assert!(mid >= -66 && mid <= -64);
        assert_eq!(f.update(-82), mid);
    }

    #[test]
    fn rssi_filter_accepts_sustained_drop() {
        let mut f = RssiFilter::new();
        assert_eq!(f.update(-64), -64);
        for _ in 0..9 {
            assert_eq!(f.update(-82), -64);
        }
        assert_eq!(f.update(-82), -82);
    }

    #[test]
    fn rssi_filter_rises_quickly() {
        let mut f = RssiFilter::new();
        assert_eq!(f.update(-75), -75);
        assert!(f.update(-60) > -75);
    }
}

/// Robust RSSI filter for mac80211 reporting.
///
/// The 8821C legacy CCK AGC occasionally drops into a minimum-gain state
/// (VGA=31) that reports ~15 dB below the true signal for a few frames. A
/// plain average would let those artifacts pull the station signal down, so
/// samples more than 4 dB below the running estimate are held back until
/// either the estimate converges or ten consecutive low samples confirm a
/// real drop.
#[derive(Debug, Clone, Copy)]
pub struct RssiFilter {
    dbm: i8,
    low_streak: u8,
    init: bool,
}

const RSSI_FILTER_OUTLIER_DB: i16 = 4;
const RSSI_FILTER_CONFIRM: u8 = 10;
const RSSI_FILTER_WEIGHT: i16 = 8;

impl RssiFilter {
    pub const fn new() -> Self {
        Self {
            dbm: -65,
            low_streak: 0,
            init: false,
        }
    }

    pub const fn current(&self) -> i8 {
        self.dbm
    }

    pub fn update(&mut self, raw: i8) -> i8 {
        if raw <= -120 || raw >= -10 {
            return self.dbm;
        }
        if !self.init {
            self.dbm = raw;
            self.init = true;
            return raw;
        }
        let diff = raw as i16 - self.dbm as i16;
        if diff < -RSSI_FILTER_OUTLIER_DB {
            self.low_streak = self.low_streak.saturating_add(1);
            if self.low_streak >= RSSI_FILTER_CONFIRM {
                self.dbm = raw;
                self.low_streak = 0;
                return raw;
            }
            return self.dbm;
        }
        self.low_streak = 0;
        let mut step = diff / RSSI_FILTER_WEIGHT;
        if diff > 0 && step == 0 {
            step = 1;
        } else if diff < 0 && step == 0 {
            step = -1;
        }
        let next = (self.dbm as i16 + step).clamp(-120, -10);
        self.dbm = next as i8;
        self.dbm
    }
}

impl Default for RssiFilter {
    fn default() -> Self {
        Self::new()
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct RxBufferDesc {
    pub buf_size: u16,
    pub total_pkt_size: u16,
    pub dma_lo: u32,
}

impl RxBufferDesc {
    pub const fn init_for_device(dma_lo: u32) -> Self {
        Self {
            buf_size: RTK_PCI_RX_BUF_SIZE,
            total_pkt_size: 0,
            dma_lo,
        }
    }
}
