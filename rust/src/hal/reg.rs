//! RTL8821CE MMIO, RF SIPI/RAS, PCIe DBI backdoor, and MDIO register definitions.
//!
//! Register addresses and bitmasks are cross-verified against:
//! - Windows `rtwlane.sys` 2024.0.8.108 (`0x191710`, `0x19193c`, `0x192450`)
//! - Upstream Linux `rtw88` (`reg.h`, `pci.h`, `rtw8821c.h`, `rtw8821c.c`)

use crate::RtlHost;

// ---- System / Power / Clocks ------------------------------------------------
pub const REG_SYS_CTRL: u32 = 0x0000;
pub const BIT_FEN_EN: u32 = 1 << 26;

pub const REG_SYS_FUNC_EN: u32 = 0x0002;
pub const BIT_FEN_BB_RSTB: u8 = 1 << 0;
pub const BIT_FEN_BB_GLB_RST: u8 = 1 << 1;
pub const BIT_FEN_PCIEA: u8 = 1 << 6;
pub const BIT_FEN_CPUEN_BYTE: u8 = 1 << 2; // bit 10 of 0x0002 -> bit 2 of 0x0003

pub const REG_SYS_PW_CTRL: u32 = 0x0004;
pub const REG_APS_FSMCO: u32 = 0x0004;
pub const BIT_PFM_WOWL: u8 = 1 << 3;
pub const BIT_APFM_ONMAC: u32 = 1 << 8;
pub const BIT_APFM_OFFMAC: u32 = 1 << 9;

pub const REG_SYS_CLK_CTRL: u32 = 0x0008;
pub const BIT_CPU_CLK_EN: u16 = 1 << 14;

pub const REG_RSV_CTRL: u32 = 0x001c;
pub const BIT_WLMCU_IOIF_BYTE: u8 = 1 << 0; // REG_RSV_CTRL + 1 bit 0

pub const REG_RF_CTRL: u32 = 0x001f;
pub const BIT_RF_SDM_RSTB: u8 = 1 << 2;
pub const BIT_RF_RSTB: u8 = 1 << 1;
pub const BIT_RF_EN: u8 = 1 << 0;

pub const REG_AFE_CTRL1: u32 = 0x0024;
pub const REG_AFE_XTAL_CTRL: u32 = 0x0024;
pub const BIT_MAC_CLK_SEL: u32 = (1 << 20) | (1 << 21);
pub const REG_AFE_PLL_CTRL: u32 = 0x0028;

pub const REG_EFUSE_CTRL: u32 = 0x0030;
pub const BIT_EF_FLAG: u32 = 1 << 31;
pub const BIT_SHIFT_EF_ADDR: u32 = 8;
pub const BIT_MASK_EF_ADDR: u32 = 0x3ff;
pub const BIT_MASK_EF_DATA: u32 = 0xff;
pub const BITS_EF_ADDR: u32 = BIT_MASK_EF_ADDR << BIT_SHIFT_EF_ADDR;

pub const REG_LDO_EFUSE_CTRL: u32 = 0x0034;
pub const BIT_MASK_EFUSE_BANK_SEL: u32 = (1 << 8) | (1 << 9);
pub const REG_LDO_EFUSE_CTRL25: u32 = 0x0037; // byte register; bit 7 = LDO25 enable
pub const BIT_LDO25_EN: u8 = 1 << 7;

pub const REG_GPIO_MUXCFG: u32 = 0x0040;
pub const BIT_FSPI_EN: u32 = 1 << 19;
pub const BIT_WLRFE_4_5_EN: u32 = 1 << 2;

pub const REG_LED_CFG: u32 = 0x004c;
pub const BIT_LNAON_SEL_EN: u32 = 1 << 26;
pub const BIT_PAPE_SEL_EN: u32 = 1 << 25;

pub const REG_PAD_CTRL1: u32 = 0x0064;
pub const BIT_PAPE_WLBT_SEL: u32 = 1 << 29;
pub const BIT_LNAON_WLBT_SEL: u32 = 1 << 28;

pub const REG_HCI_OPT_CTRL: u32 = 0x0074;
pub const BIT_USB_SUS_DIS: u32 = 1 << 8;

pub const REG_MCUFW_CTRL: u32 = 0x0080;
pub const BIT_BOOT_FSPI_EN: u32 = 1 << 20;
pub const BIT_FW_INIT_RDY: u16 = 1 << 15;
pub const BIT_FW_DW_RDY: u16 = 1 << 14;
pub const BIT_DMEM_CHKSUM_OK: u8 = 1 << 6;
pub const BIT_DMEM_DW_OK: u8 = 1 << 5;
pub const BIT_IMEM_CHKSUM_OK: u8 = 1 << 4;
pub const BIT_IMEM_DW_OK: u8 = 1 << 3;
pub const BIT_CHECK_SUM_OK: u16 = (1 << 4) | (1 << 6);
pub const BIT_MCUFWDL_EN: u8 = 1 << 0;
pub const FW_READY: u16 =
    BIT_FW_INIT_RDY | BIT_FW_DW_RDY | (1 << 3) | (1 << 5) | BIT_CHECK_SUM_OK;
pub const FW_READY_MASK: u16 = 0xffff & !((1 << 12) | (1 << 13));

pub const REG_EFUSE_ACCESS: u32 = 0x00cf;
pub const EFUSE_ACCESS_ON: u8 = 0x69;
pub const EFUSE_ACCESS_OFF: u8 = 0x00;

pub const REG_WLRF1: u32 = 0x00ec;
pub const BIT_WLRF1_BBRF_EN: u32 = (1 << 24) | (1 << 25) | (1 << 26);

pub const REG_SYS_CFG1: u32 = 0x00f0;
pub const REG_SYS_STATUS1: u32 = 0x00f4;
pub const BIT_SHIFT_CHIP_VER: u32 = 12;
pub const BIT_MASK_CHIP_VER: u32 = 0xf;

// ---- MAC / DMA / Queue / Beacon ---------------------------------------------
pub const REG_CR: u32 = 0x0100;
pub const BIT_HCI_TXDMA_EN: u8 = 1 << 0;
pub const BIT_HCI_RXDMA_EN: u8 = 1 << 1;
pub const BIT_TXDMA_EN: u8 = 1 << 2;
pub const BIT_RXDMA_EN: u8 = 1 << 3;
pub const BIT_PROTOCOL_EN: u8 = 1 << 4;
pub const BIT_SCHEDULE_EN: u8 = 1 << 5;
pub const BIT_MACTXEN: u8 = 1 << 6;
pub const BIT_MACRXEN: u8 = 1 << 7;

pub const REG_TXDMA_PQ_MAP: u32 = 0x010c;
pub const REG_HMETFR: u32 = 0x01cc;
pub const REG_HMEBOX_0: u32 = 0x01d0;
pub const REG_HMEBOX_E0: u32 = 0x01f0;
pub const REG_RQPN_CTRL_2: u32 = 0x022c;
pub const BIT_LD_RQPN: u32 = 1 << 31;
pub const REG_FIFOPAGE_INFO_1: u32 = 0x0230;
pub const REG_BCN_CTRL: u32 = 0x0550;
pub const BIT_EN_BCN_FUNCTION: u8 = 1 << 3;
pub const BIT_DIS_TSF_UDT: u8 = 1 << 4;

pub const REG_CCK_CHECK: u32 = 0x0454;
pub const BIT_CHECK_CCK_EN: u32 = 1 << 7;
pub const REG_DATA_SC: u32 = 0x0483;
pub const REG_USTIME_TSF: u32 = 0x055c;
pub const REG_USTIME_EDCA: u32 = 0x0638;
pub const REG_WMAC_TRXPTCL_CTL: u32 = 0x0668;
pub const BIT_RFMOD: u32 = (1 << 7) | (1 << 8);
pub const BIT_RFMOD_40M: u32 = 1 << 7;
pub const BIT_RFMOD_80M: u32 = 1 << 8;
pub const MAC_CLK_SPEED: u8 = 80;
pub const REG_CSRATIO: u32 = 0x0aaa;
pub const REG_CCK0_FAREPORT: u32 = 0x0a2c;

// 8821C BB/RF PHY registers (rtw8821c.h)
pub const REG_RXPSEL: u32 = 0x0808;
pub const BIT_RX_PSEL_RST: u32 = (1 << 28) | (1 << 29);
pub const REG_CLKTRK: u32 = 0x0860;
pub const REG_RXSB: u32 = 0x0a00;
pub const REG_TXSCALE_A: u32 = 0x0c1c;
pub const REG_TXDFIR: u32 = 0x0c20;
pub const REG_CHFIR: u32 = 0x08f0;
pub const REG_ACBB0: u32 = 0x0948;
pub const REG_ACBBRXFIR: u32 = 0x094c;
pub const REG_RXCCAMSK: u32 = 0x0814;
pub const REG_ENTXCCK: u32 = 0x0a80;
pub const REG_ENRXCCA: u32 = 0x0a84;
pub const REG_TXSF2: u32 = 0x0a24;
pub const REG_TXSF6: u32 = 0x0a28;
pub const REG_TXFILTER: u32 = 0x0aac;
pub const REG_ADCCLK: u32 = 0x08ac;
pub const REG_ADC160: u32 = 0x08c4;
pub const REG_RFECTL: u32 = 0x0cb8;
pub const B_BTG_SWITCH: u32 = 1 << 16;
pub const B_CTRL_SWITCH: u32 = 1 << 18;
pub const B_WL_SWITCH: u32 = (1 << 20) | (1 << 22);
pub const B_WLG_SWITCH: u32 = 1 << 21;
pub const B_WLA_SWITCH: u32 = 1 << 23;

// ---- Firmware IDDMA & OCP ---------------------------------------------------
pub const REG_CPU_DMEM_CON: u32 = 0x1080;
pub const BIT_WL_PLATFORM_RST: u32 = 1 << 16;
pub const BIT_DDMA_EN: u32 = 1 << 8;

pub const REG_FW_DBG7: u32 = 0x10fc;
pub const REG_CR_EXT: u32 = 0x1100;
pub const REG_DDMA_CH0SA: u32 = 0x1200;
pub const REG_DDMA_CH0DA: u32 = 0x1204;
pub const REG_DDMA_CH0CTRL: u32 = 0x1208;
pub const BIT_DDMACH0_OWN: u32 = 1 << 31;
pub const BIT_DDMACH0_CHKSUM_EN: u32 = 1 << 29;
pub const BIT_DDMACH0_CHKSUM_STS: u32 = 1 << 27;
pub const BIT_DDMACH0_DDMA_MODE: u32 = 1 << 26;
pub const BIT_DDMACH0_RESET_CHKSUM_STS: u32 = 1 << 25;
pub const BIT_DDMACH0_CHKSUM_CONT: u32 = 1 << 24;
pub const BIT_MASK_DDMACH0_DLEN: u32 = 0x3ffff;

pub const REG_TXDMA_STATUS: u32 = 0x0210;
pub const REG_H2CQ_CSR: u32 = 0x1330;
pub const BIT_H2CQ_FULL: u32 = 1 << 31;

pub const OCPBASE_TXBUF_88XX: u32 = 0x1878_0000;
pub const OCPBASE_DMEM_88XX: u32 = 0x0020_0000;

// ---- PCIe Backdoor (DBI / MDIO / Rings) -------------------------------------
pub const RTK_PCI_CTRL: u32 = 0x0300;
pub const REG_DBI_WDATA_V1: u32 = 0x03e8;
pub const REG_DBI_RDATA_V1: u32 = 0x03ec;
pub const REG_DBI_FLAG_V1: u32 = 0x03f0;
pub const BIT_DBI_WFLAG: u32 = 1 << 16;
pub const BIT_DBI_RFLAG: u32 = 1 << 17;

pub const REG_MDIO_V1: u32 = 0x03f4;

pub const DBI_ASPM_L0S: u16 = 0x070f;
pub const BIT_DBI_L0S_EN: u8 = 1 << 7;
pub const DBI_L1SS_CTRL: u16 = 0x0718;
pub const BIT_DBI_L1OFF_EN: u8 = 1 << 5;
pub const DBI_ASPM_L1_CLKREQ: u16 = 0x0719;
pub const BIT_DBI_L1_EN: u8 = 1 << 3;
pub const BIT_DBI_CLKREQ_EN: u8 = 1 << 4;

// ---- Interrupts -------------------------------------------------------------
pub const REG_HIMR0: u32 = 0x00b0;
pub const REG_HISR0: u32 = 0x00b4;
pub const REG_HIMR1: u32 = 0x00b8;
pub const REG_HISR1: u32 = 0x00bc;
pub const REG_HIMR3: u32 = 0x10b8;
pub const REG_HISR3: u32 = 0x10bc;

// ---- RF Indirect (8821C Path A) ---------------------------------------------
pub const RF_BASE_ADDR_A: u32 = 0x2800;
pub const RF_SIPI_ADDR_A: u32 = 0x0c90;
pub const RFREG_MASK: u32 = 0xfffff;
pub const RF_LUTDBG: u32 = 0xdf;
pub const RF_XTALX2: u32 = 0xb8;
pub const RF_DTXLOK: u32 = 0x08;

/// Windows HP8821ce PCIe ASPM backdoor policy (all backdoor power-saving bits off).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieAspmPolicy {
    pub clkreq: bool,
    pub l0s: bool,
    pub l1: bool,
    pub l1off: bool,
}

impl Default for PcieAspmPolicy {
    fn default() -> Self {
        Self {
            clkreq: false,
            l0s: false,
            l1: false,
            l1off: false,
        }
    }
}

#[inline]
pub fn read32_mask(host: &RtlHost, addr: u32, mask: u32) -> u32 {
    let shift = mask.trailing_zeros();
    (host.read32(addr) & mask) >> shift
}

#[inline]
pub fn write32_mask(host: &RtlHost, addr: u32, mask: u32, data: u32) {
    let shift = mask.trailing_zeros();
    let orig = host.read32(addr);
    let next = (orig & !mask) | ((data << shift) & mask);
    host.write32(addr, next);
}

#[inline]
pub fn write8_set(host: &RtlHost, addr: u32, bits: u8) {
    let val = host.read8(addr) | bits;
    host.write8(addr, val);
}

#[inline]
pub fn write8_clr(host: &RtlHost, addr: u32, bits: u8) {
    let val = host.read8(addr) & !bits;
    host.write8(addr, val);
}

#[inline]
pub fn write8_mask(host: &RtlHost, addr: u32, mask: u8, data: u8) {
    let shift = mask.trailing_zeros();
    let orig = host.read8(addr);
    let next = (orig & !mask) | ((data << shift) & mask);
    host.write8(addr, next);
}

#[inline]
pub fn write16_set(host: &RtlHost, addr: u32, bits: u16) {
    let val = host.read16(addr) | bits;
    host.write16(addr, val);
}

#[inline]
pub fn write16_clr(host: &RtlHost, addr: u32, bits: u16) {
    let val = host.read16(addr) & !bits;
    host.write16(addr, val);
}

#[inline]
pub fn write32_set(host: &RtlHost, addr: u32, bits: u32) {
    let val = host.read32(addr) | bits;
    host.write32(addr, val);
}

#[inline]
pub fn write32_clr(host: &RtlHost, addr: u32, bits: u32) {
    let val = host.read32(addr) & !bits;
    host.write32(addr, val);
}

pub fn poll_u32_mask(host: &RtlHost, addr: u32, mask: u32, target: u32, tries: u32, us: u32) -> bool {
    let expected = target & mask;
    for _ in 0..tries {
        if (host.read32(addr) & mask) == expected {
            return true;
        }
        host.udelay(us);
    }
    false
}

/// Read RF register via direct RAS mapping (`0x2800 + (reg << 2)` for path A).
pub fn read_rf_a(host: &RtlHost, reg_addr: u32, mask: u32) -> u32 {
    let mmio_addr = RF_BASE_ADDR_A + ((reg_addr & 0xff) << 2);
    read32_mask(host, mmio_addr, mask & RFREG_MASK)
}

/// Write RF register via SIPI (`0xc90` for path A). Upstream waits 13 us after
/// every SIPI write before the RF serial interface accepts the next command.
pub fn write_rf_sipi_a(host: &RtlHost, reg_addr: u32, mask: u32, data: u32) {
    let mask = mask & RFREG_MASK;
    let val = if mask == RFREG_MASK {
        data & RFREG_MASK
    } else {
        let orig = read_rf_a(host, reg_addr, RFREG_MASK);
        let shift = mask.trailing_zeros();
        (orig & !mask) | ((data << shift) & mask)
    };
    let sipi_word = (((reg_addr & 0xff) << 20) | (val & RFREG_MASK)) & 0x0fff_ffff;
    host.write32(RF_SIPI_ADDR_A, sipi_word);
    host.udelay(13);
}

/// Read a single byte from the chip-internal PCIe DBI backdoor (mirrors `rtw_dbi_read8`).
pub fn dbi_read8(host: &RtlHost, addr: u16) -> Result<u8, i32> {
    let read_addr = (addr & 0xffc) as u32;
    host.write16(REG_DBI_FLAG_V1, read_addr as u16);
    host.write8(REG_DBI_FLAG_V1 + 2, (BIT_DBI_RFLAG >> 16) as u8);
    for _ in 0..20 {
        if host.read8(REG_DBI_FLAG_V1 + 2) == 0 {
            return Ok(host.read8(REG_DBI_RDATA_V1 + (addr & 3) as u32));
        }
        host.udelay(10);
    }
    Err(-110)
}

/// Write a single byte to the chip-internal PCIe DBI backdoor (mirrors `rtw_dbi_write8`).
pub fn dbi_write8(host: &RtlHost, addr: u16, val: u8) -> Result<(), i32> {
    let remainder = (addr & 3) as u32;
    let mut write_addr = (addr & 0xffc) as u32;
    write_addr |= (1u32 << (12 + remainder)) & 0xf000;
    host.write8(REG_DBI_WDATA_V1 + remainder, val);
    host.write16(REG_DBI_FLAG_V1, write_addr as u16);
    host.write8(REG_DBI_FLAG_V1 + 2, (BIT_DBI_WFLAG >> 16) as u8);
    for _ in 0..20 {
        if host.read8(REG_DBI_FLAG_V1 + 2) == 0 {
            return Ok(());
        }
        host.udelay(10);
    }
    Err(-110)
}

/// Apply the PCIe ASPM backdoor policy. HP Windows SKU keeps every chip-internal
/// ASPM/L1SS/CLKREQ bit disabled (PciASPM=5, *Support=0); the OS-level PCIe ASPM
/// policy remains whatever the platform configures.
pub fn apply_pcie_aspm_policy(host: &RtlHost, policy: PcieAspmPolicy) -> Result<(), i32> {
    let mut r70f = dbi_read8(host, DBI_ASPM_L0S)?;
    if policy.l0s {
        r70f |= BIT_DBI_L0S_EN;
    } else {
        r70f &= !BIT_DBI_L0S_EN;
    }
    dbi_write8(host, DBI_ASPM_L0S, r70f)?;

    let mut r719 = dbi_read8(host, DBI_ASPM_L1_CLKREQ)?;
    if policy.l1 {
        r719 |= BIT_DBI_L1_EN;
    } else {
        r719 &= !BIT_DBI_L1_EN;
    }
    if policy.clkreq {
        r719 |= BIT_DBI_CLKREQ_EN;
    } else {
        r719 &= !BIT_DBI_CLKREQ_EN;
    }
    dbi_write8(host, DBI_ASPM_L1_CLKREQ, r719)?;

    let mut r718 = dbi_read8(host, DBI_L1SS_CTRL)?;
    if policy.l1off {
        r718 |= BIT_DBI_L1OFF_EN;
    } else {
        r718 &= !BIT_DBI_L1OFF_EN;
    }
    dbi_write8(host, DBI_L1SS_CTRL, r718)?;

    Ok(())
}
