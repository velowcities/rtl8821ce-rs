//! RTL8821CE PCIe TX descriptor (48 bytes) & TX buffer descriptors (2 x 8 bytes).
//!
//! Layout matches `struct rtw_tx_desc` (`tx.h`) and `struct rtw_pci_tx_buffer_desc`
//! (`pci.h`) plus `rtw8821c_fill_txdesc_checksum()`.

pub const TX_PKT_DESC_SIZE: usize = 48;
pub const TX_BUF_DESC_SIZE: usize = 16; // two 8-byte buffer descriptors per TX slot

// PCIe TXBD registers (`pci.h`)
pub const RTK_PCI_TXBD_DESA_BCNQ: u32 = 0x0308;
pub const RTK_PCI_TXBD_DESA_MGMTQ: u32 = 0x0310;
pub const RTK_PCI_TXBD_DESA_VOQ: u32 = 0x0318;
pub const RTK_PCI_TXBD_DESA_VIQ: u32 = 0x0320;
pub const RTK_PCI_TXBD_DESA_BEQ: u32 = 0x0328;
pub const RTK_PCI_TXBD_DESA_BKQ: u32 = 0x0330;
pub const RTK_PCI_TXBD_DESA_HI0Q: u32 = 0x0340;
pub const RTK_PCI_TXBD_DESA_H2CQ: u32 = 0x1320;

pub const RTK_PCI_TXBD_NUM_MGMTQ: u32 = 0x0380;
pub const RTK_PCI_TXBD_NUM_VOQ: u32 = 0x0384;
pub const RTK_PCI_TXBD_NUM_VIQ: u32 = 0x0386;
pub const RTK_PCI_TXBD_NUM_BEQ: u32 = 0x0388;
pub const RTK_PCI_TXBD_NUM_BKQ: u32 = 0x038a;
pub const RTK_PCI_TXBD_NUM_HI0Q: u32 = 0x038c;
pub const RTK_PCI_TXBD_NUM_H2CQ: u32 = 0x1328;

pub const RTK_PCI_TXBD_IDX_VOQ: u32 = 0x03a0;
pub const RTK_PCI_TXBD_IDX_VIQ: u32 = 0x03a4;
pub const RTK_PCI_TXBD_IDX_BEQ: u32 = 0x03a8;
pub const RTK_PCI_TXBD_IDX_BKQ: u32 = 0x03ac;
pub const RTK_PCI_TXBD_IDX_MGMTQ: u32 = 0x03b0;
pub const RTK_PCI_TXBD_IDX_HI0Q: u32 = 0x03b8;
pub const RTK_PCI_TXBD_IDX_H2CQ: u32 = 0x132c;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxQueue {
    Bk = 0,
    Be = 1,
    Vi = 2,
    Vo = 3,
    Mgmt = 4,
    Hi0 = 5,
    Bcn = 6,
    H2c = 7,
}

impl TxQueue {
    pub const fn ring_len(self) -> u32 {
        match self {
            TxQueue::Be => 256,
            TxQueue::Bcn => 1,
            _ => 128,
        }
    }

    pub const fn idx_reg(self) -> u32 {
        match self {
            TxQueue::Bk => RTK_PCI_TXBD_IDX_BKQ,
            TxQueue::Be => RTK_PCI_TXBD_IDX_BEQ,
            TxQueue::Vi => RTK_PCI_TXBD_IDX_VIQ,
            TxQueue::Vo => RTK_PCI_TXBD_IDX_VOQ,
            TxQueue::Mgmt => RTK_PCI_TXBD_IDX_MGMTQ,
            TxQueue::Hi0 => RTK_PCI_TXBD_IDX_HI0Q,
            TxQueue::H2c => RTK_PCI_TXBD_IDX_H2CQ,
            TxQueue::Bcn => RTK_PCI_TXBD_DESA_BCNQ,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TxPktInfo {
    pub pkt_size: u16,
    pub offset: u8,
    pub bmc: bool,
    pub ls: bool,
    pub dis_qselseq: bool,
    pub mac_id: u8,
    pub qsel: u8,
    pub rate_id: u8,
    pub sec_type: u8,
    pub agg_en: bool,
    pub ampdu_density: u8,
    pub max_agg_num: u8,
    pub use_rate: bool,
    pub dis_data_fb: bool,
    pub use_rts: bool,
    pub data_rate: u8,
    pub data_bw: u8,
    pub short_gi: bool,
    pub ldpc: bool,
    pub stbc: u8,
    pub hw_seq: bool,
    pub sw_seq: u16,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct TxDesc {
    pub words: [u32; 12],
}

impl TxDesc {
    pub fn encode(info: &TxPktInfo) -> Self {
        let mut d = Self::default();
        let is_h2c = info.qsel == 19;
        let offset = if is_h2c { 0 } else { info.offset };
        let ls = if is_h2c { false } else { info.ls };

        d.words[0] = (info.pkt_size as u32)
            | ((offset as u32) << 16)
            | (u32::from(info.bmc) << 24)
            | (u32::from(ls) << 26)
            | (u32::from(info.dis_qselseq) << 31);

        d.words[1] = ((info.mac_id as u32) & 0xff)
            | (((info.qsel as u32) & 0x1f) << 8)
            | (((info.rate_id as u32) & 0x1f) << 16)
            | (((info.sec_type as u32) & 0x03) << 22);

        d.words[2] = (u32::from(info.agg_en) << 12)
            | (((info.ampdu_density as u32) & 0x07) << 20);

        d.words[3] = (u32::from(info.use_rate) << 8)
            | (u32::from(info.dis_data_fb) << 10)
            | (u32::from(info.use_rts) << 12)
            | (((info.max_agg_num as u32) & 0x1f) << 17);

        d.words[4] = (info.data_rate as u32) & 0x7f;
        if info.use_rts {
            // DESC_RATE24M = 0x08, RTS short GI enabled
            d.words[4] |= 0x08u32 << 24;
        }

        d.words[5] = (u32::from(info.short_gi) << 4)
            | (((info.data_bw as u32) & 0x03) << 5)
            | (u32::from(info.ldpc) << 7)
            | (((info.stbc as u32) & 0x03) << 8)
            | (u32::from(info.use_rts) << 12);

        d.words[8] = u32::from(info.hw_seq) << 15;
        d.words[9] = ((info.sw_seq as u32) & 0xfff) << 12;

        d.fill_checksum();
        d
    }

    /// XOR checksum over the first 32 bytes (16 x 16-bit words), stored in
    /// `words[7]` bits `[15:0]` (`fill_txdesc_checksum_common(txdesc, 16)`).
    pub fn fill_checksum(&mut self) {
        self.words[7] &= !0xffff;
        let mut raw = [0u8; 32];
        for (i, w) in self.words[..8].iter().enumerate() {
            raw[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        let mut csum: u16 = 0;
        for chunk in raw.chunks_exact(2) {
            csum ^= u16::from_le_bytes([chunk[0], chunk[1]]);
        }
        self.words[7] |= csum as u32;
    }

    pub fn to_le_bytes(&self) -> [u8; TX_PKT_DESC_SIZE] {
        let mut buf = [0u8; TX_PKT_DESC_SIZE];
        for (i, w) in self.words.iter().enumerate() {
            buf[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        buf
    }
}
