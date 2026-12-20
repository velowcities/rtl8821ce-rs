//! RTL8821C MAC initialization, TX/RX FIFO partitioning, H2C queue setup, and port0 helpers.
//!
//! Mirrors `rtw_mac_init()` (`mac.c`) + `rtw8821c_mac_init()` (`rtw8821c.c`).

use crate::hal::reg::{
    poll_u32_mask, write32_clr, write32_mask, write32_set, write8_clr, write8_set,
    BIT_EN_BCN_FUNCTION, BIT_LD_RQPN, REG_BCN_CTRL, REG_CR, REG_FIFOPAGE_INFO_1, REG_H2CQ_CSR,
    REG_RQPN_CTRL_2, REG_TXDMA_PQ_MAP, BIT_H2CQ_FULL,
};
use crate::RtlHost;

// MAC / FIFO / Protocol registers
const REG_TRXFF_BNDY: u32 = 0x0114;
const REG_FIFOPAGE_CTRL_2: u32 = 0x0204;
const REG_FIFOPAGE_INFO_2: u32 = 0x0234;
const REG_FIFOPAGE_INFO_3: u32 = 0x0238;
const REG_FIFOPAGE_INFO_4: u32 = 0x023c;
const REG_FIFOPAGE_INFO_5: u32 = 0x0240;
const REG_AUTO_LLT_V1: u32 = 0x0208;
const REG_RXFF_BNDY: u32 = 0x011c;
const REG_FWHW_TXQ_CTRL: u32 = 0x0420;
const REG_BCNQ_BDNY_V1: u32 = 0x0424;
const REG_BCNQ1_BDNY_V1: u32 = 0x0456;

const REG_H2C_HEAD: u32 = 0x0244;
const REG_H2C_TAIL: u32 = 0x0248;
const REG_H2C_READ_ADDR: u32 = 0x024c;
const REG_H2C_INFO: u32 = 0x0254;
const REG_TXDMA_OFFSET_CHK: u32 = 0x020c;

const REG_AMPDU_MAX_TIME_V1: u32 = 0x0455;
const REG_TX_HANG_CTRL: u32 = 0x045e;
const REG_INIRTS_RATE_SEL: u32 = 0x0480;
const REG_PROT_MODE_CTRL: u32 = 0x04c8;
const REG_BAR_MODE_CTRL: u32 = 0x04cc;
const REG_PRECNT_CTRL: u32 = 0x04e5;
const REG_EDCA_VO_PARAM: u32 = 0x0500;
const REG_EDCA_VI_PARAM: u32 = 0x0504;
const REG_EDCA_BE_PARAM: u32 = 0x0508;
const REG_EDCA_BK_PARAM: u32 = 0x050c;
const REG_PIFS: u32 = 0x0512;
const REG_SIFS: u32 = 0x0514;
const REG_SLOT: u32 = 0x051b;
const REG_TX_PTCL_CTRL: u32 = 0x0520;
const REG_TXPAUSE: u32 = 0x0522;
const REG_TBTT_PROHIBIT: u32 = 0x0540;
const REG_RD_NAV_NXT: u32 = 0x0544;
const REG_DRVERLYINT: u32 = 0x0558;
const REG_BCNDMATIM: u32 = 0x0559;
const REG_RXTSF_OFFSET_CCK: u32 = 0x055e;
const REG_TIMER0_SRC_SEL: u32 = 0x05b4;

const REG_TCR: u32 = 0x0604;
pub const REG_RCR: u32 = 0x0608;
const REG_RX_PKT_LIMIT: u32 = 0x060c;
const REG_RX_DRVINFO_SZ: u32 = 0x060f;
const REG_MACID0: u32 = 0x0610;
const REG_BSSID0: u32 = 0x0618;
const REG_ACKTO_CCK: u32 = 0x0639;
const REG_WMAC_TRXPTCL_CTL_H: u32 = 0x066c;
const REG_SND_PTCL_CTRL: u32 = 0x0718;
const REG_RXFLTMAP0: u32 = 0x06a0;
const REG_RXFLTMAP1: u32 = 0x06a2;
const REG_RXFLTMAP2: u32 = 0x06a4;
const REG_AID0: u32 = 0x06a8;
const REG_WMAC_OPTION_FUNCTION: u32 = 0x07d0;
const REG_FAST_EDCA_VOVI_SETTING: u32 = 0x1448;
const REG_FAST_EDCA_BEBK_SETTING: u32 = 0x144c;

// 8821C constants (`rtw8821c.h` & `rtw8821c.c`)
const TXFF_PG_NUM: u16 = 512; // 65536 / 128
// rsvd_pg_num = rsvd_drv_pg_num(8) + RSVD_PG_H2C_EXTRAINFO_NUM(24)
//             + RSVD_PG_H2C_STATICINFO_NUM(8) + RSVD_PG_H2CQ_NUM(8)
//             + RSVD_PG_CPU_INSTRUCTION_NUM(0) + RSVD_PG_FW_TXBUF_NUM(4)
//             + csi_buf_pg_num(0) = 52
const RSVD_PG_NUM: u16 = 52;
const RSVD_BOUNDARY: u16 = TXFF_PG_NUM - RSVD_PG_NUM; // 460
const RSVD_H2CQ_ADDR: u32 = 500; // (rsvd_h2cq_addr) pages
const RSVD_FW_TXBUF_ADDR: u16 = 508; // rsvd_fw_txbuf_addr(500 + 8) = 508
const RXFF_SIZE: u32 = 16384;
const C2H_PKT_BUF: u32 = 256;
// `WLAN_RCR_CFG` plus `BIT_APP_PHYSTS`, so RX descriptors carry PHY status/RSSI.
pub const WLAN_RCR_CFG: u32 = 0xe400_220e | (1 << 28);

// `rqpn_table_8821c[1]`: VO=NORMAL, VI=NORMAL, BE=LOW, BK=LOW, MG=EXTRA, HI=HIGH
const TXDMA_PQ_MAP_8821C_PCIE: u16 =
    (3 << 14) | (0 << 12) | (1 << 10) | (1 << 8) | (2 << 6) | (2 << 4);

/// Initialize 8821C TX/RX FIFO, LLT, H2C queue, EDCA, protocol, and WMAC/RCR.
pub fn mac_init_8821c(host: &RtlHost) -> Result<(), i32> {
    // 1. TXDMA queue mapping for PCIe
    host.write16(REG_TXDMA_PQ_MAP, TXDMA_PQ_MAP_8821C_PCIE);
    host.write8(REG_CR, 0);
    host.write8(REG_CR, 0xff); // MAC_TRX_ENABLE
    host.write32(REG_H2CQ_CSR, BIT_H2CQ_FULL);

    // 2. Priority queue & LLT (`page_table_8821c[1]`: hq=16, lq=16, nq=16, exq=14, gapq=1)
    let pubq_num = RSVD_BOUNDARY - (16 + 16 + 16 + 14 + 1);
    host.write16(REG_FIFOPAGE_INFO_1, 16);
    host.write16(REG_FIFOPAGE_INFO_2, 16);
    host.write16(REG_FIFOPAGE_INFO_3, 16);
    host.write16(REG_FIFOPAGE_INFO_4, 14);
    host.write16(REG_FIFOPAGE_INFO_5, pubq_num);
    write32_set(host, REG_RQPN_CTRL_2, BIT_LD_RQPN);

    host.write16(REG_FIFOPAGE_CTRL_2, RSVD_BOUNDARY);
    write8_set(host, REG_FWHW_TXQ_CTRL + 2, 1 << 4); // BIT_EN_WR_FREE_TAIL >> 16
    host.write16(REG_BCNQ_BDNY_V1, RSVD_BOUNDARY);
    host.write16(REG_FIFOPAGE_CTRL_2 + 2, RSVD_BOUNDARY);
    host.write16(REG_BCNQ1_BDNY_V1, RSVD_BOUNDARY);
    host.write32(REG_RXFF_BNDY, RXFF_SIZE - C2H_PKT_BUF - 1);

    write8_set(host, REG_AUTO_LLT_V1, 1 << 0); // BIT_AUTO_INIT_LLT_V1
    if !poll_u32_mask(host, REG_AUTO_LLT_V1, 1 << 0, 0, 1000, 10) {
        return Err(-16);
    }
    host.write8(REG_CR + 3, 0);

    // 3. H2C queue (`init_h2c`): rsvd_h2cq_addr = 500 pages, size = 8 pages
    let h2cq_addr = RSVD_H2CQ_ADDR << 7;
    let h2cq_size = 8u32 << 7;
    let head = (host.read32(REG_H2C_HEAD) & 0xfffc_0000) | h2cq_addr;
    host.write32(REG_H2C_HEAD, head);
    let raddr = (host.read32(REG_H2C_READ_ADDR) & 0xfffc_0000) | h2cq_addr;
    host.write32(REG_H2C_READ_ADDR, raddr);
    let tail = (host.read32(REG_H2C_TAIL) & 0xfffc_0000) | (h2cq_addr + h2cq_size);
    host.write32(REG_H2C_TAIL, tail);
    let info1 = (host.read8(REG_H2C_INFO) & 0xfc) | 0x01;
    host.write8(REG_H2C_INFO, info1);
    let info2 = (host.read8(REG_H2C_INFO) & 0xfb) | 0x04;
    host.write8(REG_H2C_INFO, info2);
    let offchk = (host.read8(REG_TXDMA_OFFSET_CHK + 1) & 0x7f) | 0x80;
    host.write8(REG_TXDMA_OFFSET_CHK + 1, offchk);

    // 4. Protocol / EDCA / WMAC configuration (`rtw8821c_mac_init`)
    host.write8(REG_AMPDU_MAX_TIME_V1, 0x70);
    write8_set(host, REG_TX_HANG_CTRL, 1 << 4);
    let pre_txcnt: u16 = 0x01e4 | 0x8000;
    host.write8(REG_PRECNT_CTRL, (pre_txcnt & 0xff) as u8);
    host.write8(REG_PRECNT_CTRL + 1, (pre_txcnt >> 8) as u8);
    host.write32(REG_PROT_MODE_CTRL, 0x2020_08ff);
    host.write16(REG_BAR_MODE_CTRL + 2, 0x0801);
    host.write8(REG_FAST_EDCA_VOVI_SETTING, 0x06);
    host.write8(REG_FAST_EDCA_VOVI_SETTING + 2, 0x06);
    host.write8(REG_FAST_EDCA_BEBK_SETTING, 0x06);
    host.write8(REG_FAST_EDCA_BEBK_SETTING + 2, 0x06);
    write8_set(host, REG_INIRTS_RATE_SEL, 1 << 5);

    write8_clr(host, REG_TIMER0_SRC_SEL, 0x70);
    host.write16(REG_TXPAUSE, 0);
    host.write8(REG_SLOT, 0x09);
    host.write8(REG_PIFS, 0x19);
    host.write32(REG_SIFS, 0x1010_0e0a);
    host.write16(REG_EDCA_VO_PARAM + 2, 0x0186);
    host.write16(REG_EDCA_VI_PARAM + 2, 0x03bc);
    host.write32(REG_RD_NAV_NXT, 0x001b_0005);
    host.write16(REG_RXTSF_OFFSET_CCK, 0x3030);

    // Station mode: only BIT_EN_BCN_FUNCTION (rtw_ops_add_interface bcn_ctrl).
    // Clears stale DIS_TSF_UDT / P0_EN_RXBCN_RPT bits left by power-on defaults.
    host.write8(REG_BCN_CTRL, BIT_EN_BCN_FUNCTION);
    host.write32(REG_TBTT_PROHIBIT, 0x0000_6404);
    host.write8(REG_DRVERLYINT, 0x04);
    host.write8(REG_BCNDMATIM, 0x02);
    write8_clr(host, REG_TX_PTCL_CTRL + 1, 1 << 4);

    host.write16(REG_RXFLTMAP0, 0xffff);
    host.write16(REG_RXFLTMAP1, 0x0fff);
    host.write16(REG_RXFLTMAP2, 0xffff);
    // Vendor hal_init_misc: RX TSF address filter (BIT_CHK_TSF_EN | BIT_CHK_TSF_CBSSID).
    host.write8(0x0691, 0x03);
    host.write32(REG_RCR, WLAN_RCR_CFG);
    host.write8(REG_RX_PKT_LIMIT, (12288u32 >> 9) as u8);
    host.write8(REG_TCR + 2, 0x30);
    host.write8(REG_TCR + 1, 0x30);
    host.write8(REG_ACKTO_CCK, 0x40);
    write8_set(host, REG_WMAC_TRXPTCL_CTL_H, 1 << 1);
    write8_set(host, REG_SND_PTCL_CTRL, 1 << 6);
    host.write32(REG_WMAC_OPTION_FUNCTION + 8, 0xb081_0041);
    host.write8(REG_WMAC_OPTION_FUNCTION + 4, 0x98);

    // 5. Driver info / PHY status reporting
    host.write8(REG_RX_DRVINFO_SZ, 4); // PHY_STATUS_SIZE = 4 * 8 = 32 bytes
    let bndy = (host.read8(REG_TRXFF_BNDY + 1) & 0xf0) | 0x0f;
    host.write8(REG_TRXFF_BNDY + 1, bndy);
    write32_clr(host, REG_WMAC_OPTION_FUNCTION + 4, (1 << 8) | (1 << 9));

    Ok(())
}

/// FW TX boundary reported in H2C GENERAL_INFO: rsvd_fw_txbuf_addr(508) - rsvd_boundary(460) = 48.
pub const fn fw_tx_boundary() -> u8 {
    (RSVD_FW_TXBUF_ADDR - RSVD_BOUNDARY) as u8
}

pub fn set_mac_addr(host: &RtlHost, mac: &[u8; 6]) {
    for (i, &b) in mac.iter().enumerate() {
        host.write8(REG_MACID0 + i as u32, b);
    }
}

pub fn set_bssid(host: &RtlHost, bssid: &[u8; 6]) {
    for (i, &b) in bssid.iter().enumerate() {
        host.write8(REG_BSSID0 + i as u32, b);
    }
}

/// Set port0 network type in `REG_CR[17:16]` (`0` = no link, `2` = STA infra, `3` = AP).
pub fn set_net_type(host: &RtlHost, net_type: u8) {
    write32_mask(host, REG_CR, 0x3_0000, (net_type & 0x3) as u32);
}

pub fn set_aid(host: &RtlHost, aid: u16) {
    write32_mask(host, REG_AID0, 0x7ff, (aid & 0x7ff) as u32);
}

fn ilog2_u16(v: u16) -> u8 {
    if v == 0 {
        0
    } else {
        (15 - v.leading_zeros()) as u8
    }
}

/// Program one AC's EDCA parameters from the AP's WMM settings
/// (`rtw_ops_conf_tx` / `__rtw_conf_tx`).
pub fn set_edca_param(
    host: &RtlHost,
    ac: u8,
    aifsn: u8,
    cw_min: u16,
    cw_max: u16,
    txop: u16,
    short_slot: bool,
    is_5g: bool,
) {
    let reg = match ac {
        0 => REG_EDCA_VO_PARAM,
        1 => REG_EDCA_VI_PARAM,
        2 => REG_EDCA_BE_PARAM,
        3 => REG_EDCA_BK_PARAM,
        _ => return,
    };
    let ecw_max = ilog2_u16(cw_max.saturating_add(1));
    let ecw_min = ilog2_u16(cw_min.saturating_add(1));
    let slot_time: u8 = if short_slot { 9 } else { 20 };
    let sifs: u8 = if is_5g { 16 } else { 10 };
    let aifs = aifsn.wrapping_mul(slot_time).wrapping_add(sifs);
    const MASK: u32 = (0x7ff << 16) | (0xf << 12) | (0xf << 8) | 0xff;
    let mut val = host.read32(reg);
    val = (val & !MASK)
        | (((txop as u32) & 0x7ff) << 16)
        | (((ecw_max as u32) & 0xf) << 12)
        | (((ecw_min as u32) & 0xf) << 8)
        | ((aifs as u32) & 0xff);
    host.write32(reg, val);
}

/// Default RCR set at runtime by upstream (`rtw_chip_init` + `rtw_core_start`):
/// BIT_APP_FCS | BIT_APP_MIC | BIT_APP_ICV | BIT_APP_PHYSTS | BIT_VHT_DACK |
/// BIT_PKTCTL_DLEN | BIT_TIM_PARSER_EN | BIT_BC_MD_EN | BIT_UC_MD_EN |
/// BIT_HTC_LOC_CTRL | BIT_CBSSID_BCN | BIT_AB | BIT_AM | BIT_APM = 0xF417408E.
pub const HAL_RCR_DEFAULT: u32 = 0xF417_408E;

/// Update the RCR filter following upstream `rtw_ops_configure_filter()`.
pub fn update_rx_filter(
    host: &RtlHost,
    promisc: bool,
    allmulti: bool,
    fcsfail: bool,
    control: bool,
    bcn_promisc: bool,
) {
    let mut rcr = HAL_RCR_DEFAULT;
    if promisc {
        rcr |= 1 << 0; // BIT_AAP (FIF_OTHER_BSS)
    }
    if allmulti {
        rcr |= 1 << 2; // BIT_AM (FIF_ALLMULTI)
    }
    if fcsfail {
        rcr |= 1 << 8; // BIT_ACRC32 (FIF_FCSFAIL)
    }
    if control {
        host.write16(REG_RXFLTMAP1, 0xffff);
    } else {
        host.write16(REG_RXFLTMAP1, 0x0fff);
    }
    if bcn_promisc {
        rcr &= !((1 << 7) | (1 << 6)); // CBSSID_BCN | CBSSID_DATA
    } else {
        rcr |= 1 << 7; // BIT_CBSSID_BCN
    }
    host.write32(REG_RCR, rcr);
}

#[cfg(test)]
mod tests {
    use super::ilog2_u16;

    #[test]
    fn edca_ecw_log2() {
        assert_eq!(ilog2_u16(2), 1);
        assert_eq!(ilog2_u16(4), 2);
        assert_eq!(ilog2_u16(8), 3);
        assert_eq!(ilog2_u16(16), 4);
    }
}
