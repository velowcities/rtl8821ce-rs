//! RTL8821C IDDMA Firmware loader, H2C mailbox, H2C packet senders, C2H decoder.
//!
//! Mirrors `rtw88` (`mac.c` `__rtw_download_firmware`, `fw.c`) and uses the
//! Windows 2024.0.8.108 firmware v23.2.0 (`win_8821c_nic.bin`) staged in `firmware/`.

use crate::hal::reg::{
    poll_u32_mask, write8_clr, write8_set, BIT_CHECK_SUM_OK, BIT_DDMACH0_CHKSUM_CONT,
    BIT_DDMACH0_CHKSUM_EN, BIT_DDMACH0_CHKSUM_STS, BIT_DDMACH0_OWN, BIT_DDMACH0_RESET_CHKSUM_STS,
    BIT_DMEM_CHKSUM_OK, BIT_DMEM_DW_OK, BIT_EN_BCN_FUNCTION, BIT_FEN_CPUEN_BYTE, BIT_FW_DW_RDY,
    BIT_H2CQ_FULL, BIT_IMEM_CHKSUM_OK, BIT_IMEM_DW_OK, BIT_LD_RQPN, BIT_MASK_DDMACH0_DLEN,
    BIT_MCUFWDL_EN, BIT_WL_PLATFORM_RST, BIT_WLMCU_IOIF_BYTE, BIT_CPU_CLK_EN,
    BIT_HCI_TXDMA_EN, BIT_TXDMA_EN, BIT_DIS_TSF_UDT, FW_READY, FW_READY_MASK, OCPBASE_TXBUF_88XX,
    REG_BCN_CTRL, REG_CPU_DMEM_CON, REG_CR, REG_DDMA_CH0CTRL, REG_DDMA_CH0DA,
    REG_DDMA_CH0SA, REG_FIFOPAGE_INFO_1, REG_H2CQ_CSR, REG_HMEBOX_0, REG_HMEBOX_E0, REG_HMETFR,
    REG_MCUFW_CTRL, REG_RSV_CTRL, REG_RQPN_CTRL_2, REG_SYS_CLK_CTRL, REG_SYS_FUNC_EN,
    REG_TXDMA_PQ_MAP, REG_TXDMA_STATUS,
};
use crate::RtlHost;

pub const FW_HDR_SIZE: usize = 64;
pub const FW_SECTION_HDR_SIZE: usize = 8;
pub const FW_SIGNATURE_8821C: u16 = 0x8821;
pub const TX_DESC_SIZE_8821C: u32 = 48;

pub const H2C_PKT_SIZE: usize = 32;
pub const H2C_PKT_HDR_SIZE: u16 = 8;
pub const H2C_PKT_CATEGORY: u32 = 0x01;
pub const H2C_PKT_CMD_ID: u32 = 0xFF;
pub const H2C_PKT_GENERAL_INFO: u8 = 0x0D;
pub const H2C_PKT_IQK: u8 = 0x0E;
pub const H2C_PKT_PHYDM_INFO: u8 = 0x11;

/// Embedded Windows 2024.0.8.108 RTL8821C NIC firmware v23.2.0 (137,800 bytes).
pub static WIN_8821C_NIC_FW: &[u8] = include_bytes!("../../../firmware/win_8821c_nic.bin");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwHeader {
    pub signature: u16,
    pub version: u16,
    pub subversion: u8,
    pub h2c_fmt_ver: u8,
    pub mem_usage: u32,
    pub dmem_addr: u32,
    pub dmem_size: u32,
    pub imem_addr: u32,
    pub imem_size: u32,
    pub emem_addr: u32,
    pub emem_size: u32,
}

impl FwHeader {
    /// Parse and validate a 64-byte Realtek 88xx firmware header.
    pub fn parse(blob: &[u8]) -> Result<Self, i32> {
        if blob.len() < FW_HDR_SIZE {
            return Err(-22);
        }
        let signature = u16::from_le_bytes([blob[0], blob[1]]);
        if signature != FW_SIGNATURE_8821C {
            return Err(-22);
        }
        let version = u16::from_le_bytes([blob[4], blob[5]]);
        let subversion = blob[6];
        let mem_usage = u32::from_le_bytes([blob[24], blob[25], blob[26], blob[27]]);
        let h2c_fmt_ver = u32::from_le_bytes([blob[28], blob[29], blob[30], blob[31]]) as u8;
        let dmem_addr = u32::from_le_bytes([blob[32], blob[33], blob[34], blob[35]]);
        let dmem_size = u32::from_le_bytes([blob[36], blob[37], blob[38], blob[39]]);
        let imem_size = u32::from_le_bytes([blob[48], blob[49], blob[50], blob[51]]);
        let emem_size = u32::from_le_bytes([blob[52], blob[53], blob[54], blob[55]]);
        let emem_addr = u32::from_le_bytes([blob[56], blob[57], blob[58], blob[59]]);
        let imem_addr = u32::from_le_bytes([blob[60], blob[61], blob[62], blob[63]]);

        let has_emem = (mem_usage & 0x10) != 0 && emem_size != 0;
        let ck = FW_SECTION_HDR_SIZE * (1 + usize::from(imem_size != 0) + usize::from(has_emem));
        let expected =
            FW_HDR_SIZE + dmem_size as usize + imem_size as usize + emem_size as usize + ck;

        if blob.len() != expected {
            return Err(-22);
        }

        Ok(Self {
            signature,
            version,
            subversion,
            h2c_fmt_ver,
            mem_usage,
            dmem_addr,
            dmem_size,
            imem_addr,
            imem_size,
            emem_addr,
            emem_size: if has_emem { emem_size } else { 0 },
        })
    }

    pub fn segments<'a>(&self, blob: &'a [u8]) -> (&'a [u8], &'a [u8], Option<&'a [u8]>) {
        let d_len = self.dmem_size as usize + FW_SECTION_HDR_SIZE;
        let i_len = self.imem_size as usize + FW_SECTION_HDR_SIZE;
        let dmem = &blob[FW_HDR_SIZE..FW_HDR_SIZE + d_len];
        let imem = &blob[FW_HDR_SIZE + d_len..FW_HDR_SIZE + d_len + i_len];
        let emem = if self.emem_size != 0 {
            let e_len = self.emem_size as usize + FW_SECTION_HDR_SIZE;
            Some(&blob[FW_HDR_SIZE + d_len + i_len..FW_HDR_SIZE + d_len + i_len + e_len])
        } else {
            None
        };
        (dmem, imem, emem)
    }
}

pub fn iddma_transfer(
    host: &RtlHost,
    src_ocp: u32,
    dst_ocp: u32,
    len: u32,
    first: bool,
) -> Result<(), i32> {
    if !poll_u32_mask(host, REG_DDMA_CH0CTRL, BIT_DDMACH0_OWN, 0, 1000, 10) {
        return Err(-16);
    }
    let mut ctrl = BIT_DDMACH0_CHKSUM_EN | BIT_DDMACH0_OWN | (len & BIT_MASK_DDMACH0_DLEN);
    if !first {
        ctrl |= BIT_DDMACH0_CHKSUM_CONT;
    }
    host.write32(REG_DDMA_CH0SA, src_ocp);
    host.write32(REG_DDMA_CH0DA, dst_ocp);
    host.write32(REG_DDMA_CH0CTRL, ctrl);

    if !poll_u32_mask(host, REG_DDMA_CH0CTRL, BIT_DDMACH0_OWN, 0, 2000, 10) {
        return Err(-16);
    }
    Ok(())
}

/// `wlan_cpu_enable()`: enable/disable the 3081 WLAN CPU and its IO interface.
fn wlan_cpu_enable(host: &RtlHost, enable: bool) {
    if enable {
        write8_set(host, REG_RSV_CTRL + 1, BIT_WLMCU_IOIF_BYTE);
        write8_set(host, REG_SYS_FUNC_EN + 1, BIT_FEN_CPUEN_BYTE);
    } else {
        write8_clr(host, REG_SYS_FUNC_EN + 1, BIT_FEN_CPUEN_BYTE);
        write8_clr(host, REG_RSV_CTRL + 1, BIT_WLMCU_IOIF_BYTE);
    }
}

pub fn download_firmware_iddma(
    host: &RtlHost,
    blob: &[u8],
) -> Result<FwHeader, i32> {
    let hdr = FwHeader::parse(blob)?;

    // Disable WLAN CPU while resetting platform
    wlan_cpu_enable(host, false);

    // Backup registers touched by DLFW
    let bckp_pq = host.read8(REG_TXDMA_PQ_MAP + 1);
    host.write8(REG_TXDMA_PQ_MAP + 1, 0xc0);
    let bckp_cr = host.read8(REG_CR);
    host.write8(REG_CR, BIT_HCI_TXDMA_EN | BIT_TXDMA_EN);
    host.write32(REG_H2CQ_CSR, BIT_H2CQ_FULL);
    let bckp_fifo = host.read16(REG_FIFOPAGE_INFO_1);
    let bckp_rqpn = host.read32(REG_RQPN_CTRL_2) | BIT_LD_RQPN;
    host.write16(REG_FIFOPAGE_INFO_1, 0x0200);
    host.write32(REG_RQPN_CTRL_2, bckp_rqpn);
    let bckp_bcn = host.read8(REG_BCN_CTRL);
    host.write8(REG_BCN_CTRL, (bckp_bcn & !BIT_EN_BCN_FUNCTION) | BIT_DIS_TSF_UDT);

    // Reset 8051/3081 MCU platform
    write8_clr(host, REG_CPU_DMEM_CON + 2, (BIT_WL_PLATFORM_RST >> 16) as u8);
    write8_clr(host, REG_SYS_CLK_CTRL + 1, (BIT_CPU_CLK_EN >> 8) as u8);
    write8_set(host, REG_CPU_DMEM_CON + 2, (BIT_WL_PLATFORM_RST >> 16) as u8);
    write8_set(host, REG_SYS_CLK_CTRL + 1, (BIT_CPU_CLK_EN >> 8) as u8);

    // Enable MCUFWDL
    let mcufw_hi = host.read16(REG_MCUFW_CTRL) & 0x3800;
    host.write16(REG_MCUFW_CTRL, mcufw_hi | (BIT_MCUFWDL_EN as u16));

    let (dmem, imem, emem) = hdr.segments(blob);
    let res = (|| -> Result<(), i32> {
        download_segment(host, dmem, hdr.dmem_addr & !0x8000_0000)?;
        download_segment(host, imem, hdr.imem_addr & !0x8000_0000)?;
        if let Some(emem_bytes) = emem {
            download_segment(host, emem_bytes, hdr.emem_addr & !0x8000_0000)?;
        }
        Ok(())
    })();

    // Restore backed-up registers
    host.write8(REG_TXDMA_PQ_MAP + 1, bckp_pq);
    host.write8(REG_CR, bckp_cr);
    host.write32(REG_H2CQ_CSR, BIT_H2CQ_FULL);
    host.write16(REG_FIFOPAGE_INFO_1, bckp_fifo);
    host.write32(REG_RQPN_CTRL_2, bckp_rqpn);
    host.write8(REG_BCN_CTRL, bckp_bcn);

    if let Err(e) = res {
        write8_clr(host, REG_MCUFW_CTRL, BIT_MCUFWDL_EN);
        wlan_cpu_enable(host, true);
        return Err(e);
    }

    // End flow & start WLAN CPU
    host.write32(REG_TXDMA_STATUS, 1 << 10); // BTI_PAGE_OVF
    let fw_ctrl = host.read16(REG_MCUFW_CTRL);
    if (fw_ctrl & BIT_CHECK_SUM_OK) == BIT_CHECK_SUM_OK {
        host.write16(REG_MCUFW_CTRL, (fw_ctrl | BIT_FW_DW_RDY) & !(BIT_MCUFWDL_EN as u16));
    }
    wlan_cpu_enable(host, true);

    if !poll_u32_mask(
        host,
        REG_MCUFW_CTRL,
        FW_READY_MASK as u32,
        FW_READY as u32,
        2000,
        50,
    ) {
        write8_clr(host, REG_MCUFW_CTRL, BIT_MCUFWDL_EN);
        return Err(-110);
    }

    Ok(hdr)
}

fn download_segment(
    host: &RtlHost,
    seg: &[u8],
    dst_ocp: u32,
) -> Result<(), i32> {
    let mut ctrl = host.read32(REG_DDMA_CH0CTRL);
    ctrl |= BIT_DDMACH0_RESET_CHKSUM_STS;
    host.write32(REG_DDMA_CH0CTRL, ctrl);

    let mut offset = 0usize;
    let mut first = true;
    while offset < seg.len() {
        let chunk_len = core::cmp::min(0x1000, seg.len() - offset);
        host.send_rsvd_pkt(0, &seg[offset..offset + chunk_len])?;
        iddma_transfer(
            host,
            OCPBASE_TXBUF_88XX + TX_DESC_SIZE_8821C,
            dst_ocp + offset as u32,
            chunk_len as u32,
            first,
        )?;
        first = false;
        offset += chunk_len;
    }

    let ddma_sts = host.read32(REG_DDMA_CH0CTRL);
    let mut fw_ctrl = host.read8(REG_MCUFW_CTRL);
    let is_dmem = dst_ocp >= crate::hal::reg::OCPBASE_DMEM_88XX;
    if (ddma_sts & BIT_DDMACH0_CHKSUM_STS) != 0 {
        if is_dmem {
            fw_ctrl = (fw_ctrl | BIT_DMEM_DW_OK) & !BIT_DMEM_CHKSUM_OK;
        } else {
            fw_ctrl = (fw_ctrl | BIT_IMEM_DW_OK) & !BIT_IMEM_CHKSUM_OK;
        }
        host.write8(REG_MCUFW_CTRL, fw_ctrl);
        return Err(-22);
    }
    if is_dmem {
        fw_ctrl |= BIT_DMEM_DW_OK | BIT_DMEM_CHKSUM_OK;
    } else {
        fw_ctrl |= BIT_IMEM_DW_OK | BIT_IMEM_CHKSUM_OK;
    }
    host.write8(REG_MCUFW_CTRL, fw_ctrl);
    Ok(())
}

/// 4-slot Host-to-Chip (H2C) register mailbox controller.
#[derive(Debug)]
pub struct H2cMailbox {
    box_num: u8,
    seq: u8,
}

impl H2cMailbox {
    pub const fn new() -> Self {
        Self { box_num: 0, seq: 0 }
    }

    pub fn next_seq(&mut self) -> u16 {
        let s = self.seq as u16;
        self.seq = self.seq.wrapping_add(1);
        s
    }

    /// Send one 8-byte register H2C command. Firmware owns HMETFR; the host
    /// only polls it. The extended word is written before the main word.
    pub fn send(&mut self, host: &RtlHost, cmd_id: u8, payload: &[u8; 7]) -> Result<(), i32> {
        let slot = self.box_num & 0x03;
        let bit = 1u8 << slot;

        let mut ready = false;
        for _ in 0..300 {
            if (host.read8(REG_HMETFR) & bit) == 0 {
                ready = true;
                break;
            }
            host.udelay(10);
        }
        if !ready {
            return Err(-16);
        }

        let mut msg = [0u8; 8];
        msg[0] = cmd_id;
        msg[1..8].copy_from_slice(payload);
        let lo = u32::from_le_bytes([msg[0], msg[1], msg[2], msg[3]]);
        let hi = u32::from_le_bytes([msg[4], msg[5], msg[6], msg[7]]);

        host.write32(REG_HMEBOX_E0 + (slot as u32) * 4, hi);
        host.write32(REG_HMEBOX_0 + (slot as u32) * 4, lo);

        self.box_num = (slot + 1) & 0x03;
        self.seq = self.seq.wrapping_add(1);
        Ok(())
    }

    /// `H2C_CMD_MEDIA_STATUS_RPT` (`0x01`): notify firmware of STA link state.
    pub fn send_media_status_rpt(&mut self, host: &RtlHost, mac_id: u8, connect: bool) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = u8::from(connect);
        p[1] = mac_id;
        self.send(host, 0x01, &p)
    }

    /// `H2C_CMD_SET_PWR_MODE` (`0x20`): configure firmware Leisure-PS parameters.
    pub fn send_set_pwr_mode(
        &mut self,
        host: &RtlHost,
        mode: u8,
        rlbm: u8,
        smart_ps: u8,
        awake_interval: u8,
        port_id: u8,
        pwr_state: u8,
    ) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = mode & 0x7f;
        p[1] = (rlbm & 0x0f) | ((smart_ps & 0x0f) << 4);
        p[2] = awake_interval;
        p[3] = (port_id & 0x07) << 5;
        p[4] = pwr_state;
        self.send(host, 0x20, &p)
    }

    /// `H2C_CMD_RA_INFO` (`0x40`): program STA rate-adaptation mask, BW, SGI, LDPC, VHT.
    #[allow(clippy::too_many_arguments)]
    pub fn send_ra_info(
        &mut self,
        host: &RtlHost,
        mac_id: u8,
        rate_id: u8,
        init_ra_lv: u8,
        sgi_en: bool,
        bw_mode: u8,
        ldpc_en: bool,
        vht_en: u8,
        ra_mask: u32,
        reset_mask: bool,
    ) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = mac_id;
        p[1] = (rate_id & 0x1f) | ((init_ra_lv & 0x03) << 5) | (u8::from(sgi_en) << 7);
        p[2] = (bw_mode & 0x03)
            | (u8::from(ldpc_en) << 2)
            | (u8::from(!reset_mask) << 3)
            | ((vht_en & 0x03) << 4)
            | (1 << 6); // dis_pt = true
        let m = ra_mask.to_le_bytes();
        p[3..7].copy_from_slice(&m);
        self.send(host, 0x40, &p)
    }

    /// `H2C_CMD_RSSI_MONITOR` (`0x42`): feed smoothed RSSI & STBC state to firmware RA.
    pub fn send_rssi_info(&mut self, host: &RtlHost, mac_id: u8, rssi_pct: u8, stbc: bool) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = mac_id;
        p[2] = rssi_pct;
        p[3] = u8::from(stbc) << 1;
        self.send(host, 0x42, &p)
    }

    /// `H2C_CMD_COEX_TDMA_TYPE` (`0x60`): shared-antenna TDMA slot parameters.
    pub fn send_coex_tdma(&mut self, host: &RtlHost, para: [u8; 5]) -> Result<(), i32> {
        let p = [para[0], para[1], para[2], para[3], para[4], 0, 0];
        self.send(host, 0x60, &p)
    }

    /// `H2C_CMD_QUERY_BT_INFO` (`0x61`): request a fresh BT info C2H event.
    pub fn send_query_bt_info(&mut self, host: &RtlHost) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = 1;
        self.send(host, 0x61, &p)
    }

    /// `H2C_CMD_IGNORE_WLAN_ACTION` (`0x63`).
    pub fn send_ignore_wlan_action(&mut self, host: &RtlHost, enable: bool) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = u8::from(enable);
        self.send(host, 0x63, &p)
    }

    /// `H2C_CMD_WL_CH_INFO` (`0x66`): WLAN link/channel/BW to BT firmware.
    pub fn send_wl_ch_info(&mut self, host: &RtlHost, link: u8, ch: u8, bw: u8) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = link;
        p[1] = ch;
        p[2] = bw;
        self.send(host, 0x66, &p)
    }

    /// `H2C_CMD_BT_WIFI_CONTROL` (`0x69`).
    #[allow(dead_code)]
    pub fn send_bt_wifi_control(
        &mut self,
        host: &RtlHost,
        op_code: u8,
        data: [u8; 5],
    ) -> Result<(), i32> {
        let mut p = [0u8; 7];
        p[0] = op_code;
        p[1..6].copy_from_slice(&data);
        self.send(host, 0x69, &p)
    }

    /// `H2C_CMD_WL_PHY_INFO` (`0x58`): 2-second throughput/rate/EVM digest for
    /// firmware RA and coexistence (`rtw_fw_update_wl_phy_info`).
    ///
    /// Layout (little-endian dwords):
    ///   dw0: [7:0]=cmd, [17:8]=tx_tp(Mbps), [27:18]=rx_tp(Mbps)
    ///   dw1: [7:0]=tx_rate_desc, [15:8]=rx_rate_desc, [23:16]=rx_evm
    pub fn send_wl_phy_info(
        &mut self,
        host: &RtlHost,
        tx_tp: u16,
        rx_tp: u16,
        tx_rate: u8,
        rx_rate: u8,
        rx_evm: u8,
    ) -> Result<(), i32> {
        let tx = (tx_tp & 0x3ff) as u32;
        let rx = (rx_tp & 0x3ff) as u32;
        let mut p = [0u8; 7];
        p[0] = (tx & 0xff) as u8;
        p[1] = (((tx >> 8) & 0x03) | ((rx & 0x3f) << 2)) as u8;
        p[2] = ((rx >> 6) & 0x0f) as u8;
        p[3] = tx_rate;
        p[4] = rx_rate;
        p[5] = rx_evm;
        self.send(host, 0x58, &p)
    }
}

fn h2c_pkt_header(pkt: &mut [u8; H2C_PKT_SIZE], sub_id: u8, total_len: u16, seq: u16) {
    let w0 = H2C_PKT_CATEGORY | (H2C_PKT_CMD_ID << 8) | ((sub_id as u32) << 16);
    let w1 = (total_len as u32) | ((seq as u32) << 16);
    pkt[0..4].copy_from_slice(&w0.to_le_bytes());
    pkt[4..8].copy_from_slice(&w1.to_le_bytes());
}

/// H2C packet `GENERAL_INFO` (FW TX boundary in pages).
pub fn send_general_info(host: &RtlHost, seq: u16, fw_tx_boundary: u8) -> Result<(), i32> {
    let mut pkt = [0u8; H2C_PKT_SIZE];
    h2c_pkt_header(&mut pkt, H2C_PKT_GENERAL_INFO, H2C_PKT_HDR_SIZE + 4, seq);
    pkt[10] = fw_tx_boundary;
    host.send_h2c_pkt(&pkt)
}

/// H2C packet `PHYDM_INFO`.
pub fn send_phydm_info(
    host: &RtlHost,
    seq: u16,
    rfe: u8,
    rf_type: u8,
    cut: u8,
    rx_ant: u8,
    tx_ant: u8,
) -> Result<(), i32> {
    let mut pkt = [0u8; H2C_PKT_SIZE];
    h2c_pkt_header(&mut pkt, H2C_PKT_PHYDM_INFO, H2C_PKT_HDR_SIZE + 8, seq);
    let w2 = (rfe as u32)
        | ((rf_type as u32) << 8)
        | ((cut as u32) << 16)
        | (((rx_ant & 0x0f) as u32) << 24)
        | (((tx_ant & 0x0f) as u32) << 28);
    pkt[8..12].copy_from_slice(&w2.to_le_bytes());
    host.send_h2c_pkt(&pkt)
}

/// H2C packet `IQK` (clear/segment bits at word 2).
pub fn send_iqk_packet(host: &RtlHost, seq: u16, clear: bool, segment_iqk: bool) -> Result<(), i32> {
    let mut pkt = [0u8; H2C_PKT_SIZE];
    h2c_pkt_header(&mut pkt, H2C_PKT_IQK, H2C_PKT_HDR_SIZE + 1, seq);
    let w2 = u32::from(clear) | (u32::from(segment_iqk) << 1);
    pkt[8..12].copy_from_slice(&w2.to_le_bytes());
    host.send_h2c_pkt(&pkt)
}

/// Decoded Chip-to-Host (C2H) firmware events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum C2hEvent {
    BtInfo { raw: [u8; 7] },
    RaReport { mac_id: u8, rate_idx: u8, sgi: bool, bw: u8 },
    BeaconFilterNotify { notify_type: u8, event: u8, rssi: i8 },
    Unknown { id: u8, seq: u8 },
}

pub fn decode_c2h(pkt: &[u8]) -> Option<C2hEvent> {
    if pkt.len() < 2 {
        return None;
    }
    let id = pkt[0];
    let seq = pkt[1];
    let payload = &pkt[2..];
    match id {
        0x09 if !payload.is_empty() => {
            let mut raw = [0u8; 7];
            let n = core::cmp::min(payload.len(), 7);
            raw[..n].copy_from_slice(&payload[..n]);
            Some(C2hEvent::BtInfo { raw })
        }
        0x0c if payload.len() >= 3 => Some(C2hEvent::RaReport {
            mac_id: payload[0],
            rate_idx: payload[1] & 0x7f,
            sgi: (payload[1] & 0x80) != 0,
            bw: payload.get(6).copied().unwrap_or(0),
        }),
        0x22 if payload.len() >= 3 => Some(C2hEvent::BeaconFilterNotify {
            notify_type: payload[1] & 0x0f,
            event: payload[1] & 0x10,
            rssi: (payload[2] as i16 - 100) as i8,
        }),
        _ => Some(C2hEvent::Unknown { id, seq }),
    }
}
