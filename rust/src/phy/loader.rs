//! Conditional MAC/BB/AGC/RF hardware table loader and full 8821C PHY bring-up.
//!
//! Implements `rtw_parse_tbl_phy_cond()` and the essential parts of
//! `rtw8821c_phy_set_param()`: BB/RF domain enable + reset toggle, table download,
//! crystal-cap calibration, RXPSEL, CCK filter parameters, and beamforming init.

use crate::hal::efuse::Efuse8821c;
use crate::hal::reg::{
    write32_clr, write32_mask, write32_set, write_rf_sipi_a,
    BIT_FEN_BB_GLB_RST, BIT_FEN_BB_RSTB, BIT_FEN_PCIEA, BIT_RF_EN, BIT_RF_RSTB, BIT_RF_SDM_RSTB,
    BIT_RX_PSEL_RST, REG_AFE_PLL_CTRL, REG_AFE_XTAL_CTRL, REG_CCK0_FAREPORT, REG_RF_CTRL,
    REG_RXPSEL, REG_SYS_FUNC_EN, REG_TXFILTER, REG_TXSF2, REG_TXSF6, REG_WLRF1, RFREG_MASK,
};
use crate::phy::tables_8821c::{
    RTW8821C_AGC_BTG_TYPE2_TBL, RTW8821C_AGC_TBL, RTW8821C_BB_TBL, RTW8821C_MAC_TBL,
    RTW8821C_RF_A_TBL,
};
use crate::RtlHost;

const BRANCH_IF: u8 = 0;
const BRANCH_ELIF: u8 = 1;
const BRANCH_ELSE: u8 = 2;
const BRANCH_ENDIF: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyInitInfo {
    pub ch_param: [u32; 3],
    pub cck_pd_default: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyCond {
    pub rfe: u8,
    pub intf: u8,
    pub pkg: u8,
    pub plat: u8,
    pub cut: u8,
}

impl PhyCond {
    pub fn from_efuse(efuse: &Efuse8821c, cut_version: u8) -> Self {
        Self {
            rfe: efuse.rfe_option,
            intf: 1, // INTF_PCIE
            pkg: if efuse.pkg_type != 0 { efuse.pkg_type } else { 15 },
            plat: 0x04,
            cut: if cut_version != 0 { cut_version } else { 15 },
        }
    }

    fn decode(word0: u32) -> (u8, u8, u8, u8, u8, bool, bool) {
        let rfe = (word0 & 0xff) as u8;
        let intf = ((word0 >> 8) & 0x0f) as u8;
        let pkg = ((word0 >> 12) & 0x0f) as u8;
        let cut = ((word0 >> 24) & 0x0f) as u8;
        let branch = ((word0 >> 28) & 0x03) as u8;
        let neg = ((word0 >> 30) & 0x01) != 0;
        let pos = ((word0 >> 31) & 0x01) != 0;
        (rfe, intf, pkg, cut, branch, neg, pos)
    }

    fn matches(&self, word0: u32) -> bool {
        let (rfe, intf, pkg, cut, _, _, _) = Self::decode(word0);
        if cut != 0 && cut != self.cut {
            return false;
        }
        if pkg != 0 && pkg != self.pkg {
            return false;
        }
        if intf != 0 && intf != self.intf {
            return false;
        }
        rfe == self.rfe
    }
}

pub fn parse_cond_table<F>(drv_cond: PhyCond, tbl: &[u32], mut apply: F)
where
    F: FnMut(u32, u32),
{
    let mut pos_word = 0u32;
    let mut is_matched = true;
    let mut is_skipped = false;

    for pair in tbl.chunks_exact(2) {
        let w0 = pair[0];
        let w1 = pair[1];
        let (_, _, _, _, branch, neg, pos) = PhyCond::decode(w0);

        if pos {
            match branch {
                BRANCH_ENDIF => {
                    is_matched = true;
                    is_skipped = false;
                }
                BRANCH_ELSE => {
                    is_matched = !is_skipped;
                }
                BRANCH_IF | BRANCH_ELIF | _ => {
                    pos_word = w0;
                }
            }
        } else if neg {
            if !is_skipped {
                if drv_cond.matches(pos_word) {
                    is_matched = true;
                    is_skipped = true;
                } else {
                    is_matched = false;
                    is_skipped = false;
                }
            } else {
                is_matched = false;
            }
        } else if is_matched {
            apply(w0, w1);
        }
    }
}

/// Program MAC, BB, AGC (+ BTG overlay), and RF Path A initialization tables.
pub fn init_phy_tables(host: &RtlHost, efuse: &Efuse8821c, cut_version: u8) {
    let cond = PhyCond::from_efuse(efuse, cut_version);

    // 1. MAC table (flat 8-bit writes)
    for pair in RTW8821C_MAC_TBL.chunks_exact(2) {
        host.write8(pair[0], pair[1] as u8);
    }

    // 2. BB table
    parse_cond_table(cond, RTW8821C_BB_TBL, |addr, data| match addr {
        0xfe => host.msleep(50),
        0xfd => host.msleep(5),
        0xfc => host.msleep(1),
        0xfb => host.udelay(50),
        0xfa => host.udelay(5),
        0xf9 => host.udelay(1),
        _ => host.write32(addr, data),
    });

    // 3. AGC table is always loaded; BTG RFE types load the BTG overlay on top.
    parse_cond_table(cond, RTW8821C_AGC_TBL, |addr, data| {
        host.write32(addr, data);
    });
    if efuse.rfe_btg {
        parse_cond_table(cond, RTW8821C_AGC_BTG_TYPE2_TBL, |addr, data| {
            host.write32(addr, data);
        });
    }

    // 4. RF Path A table
    parse_cond_table(cond, RTW8821C_RF_A_TBL, |addr, data| match addr {
        0xffe => host.msleep(50),
        0xfe => host.udelay(100),
        _ => write_rf_sipi_a(host, addr, RFREG_MASK, data),
    });
}

/// Bring the BB/RF domains up exactly as `rtw8821c_phy_set_param()` does before
/// loading the PHY tables and applying crystal calibration.
pub fn phy_set_param(
    host: &RtlHost,
    efuse: &Efuse8821c,
    cut_version: u8,
) -> Result<PhyInitInfo, i32> {
    // power on BB/RF domain
    let mut val = host.read8(REG_SYS_FUNC_EN);
    val |= BIT_FEN_PCIEA;
    host.write8(REG_SYS_FUNC_EN, val);

    // toggle BB reset
    val |= BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST;
    host.write8(REG_SYS_FUNC_EN, val);
    val &= !(BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST);
    host.write8(REG_SYS_FUNC_EN, val);
    val |= BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST;
    host.write8(REG_SYS_FUNC_EN, val);

    host.write8(REG_RF_CTRL, BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
    host.udelay(10);
    host.write8(REG_WLRF1 + 3, BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
    host.udelay(10);

    // pre init before table download
    write32_clr(host, REG_RXPSEL, BIT_RX_PSEL_RST);

    init_phy_tables(host, efuse, cut_version);

    // crystal cap calibration
    let crystal_cap = (efuse.xtal_k & 0x3f) as u32;
    write32_mask(host, REG_AFE_XTAL_CTRL, 0x7e00_0000, crystal_cap);
    write32_mask(host, REG_AFE_PLL_CTRL, 0x7e, crystal_cap);
    write32_mask(host, REG_CCK0_FAREPORT, (1 << 18) | (1 << 22), 0);

    // post init
    write32_set(host, REG_RXPSEL, BIT_RX_PSEL_RST);
    let ch_param = [
        host.read32(REG_TXSF2),
        host.read32(REG_TXSF6),
        host.read32(REG_TXFILTER),
    ];
    let cck_pd_default = host.read8(crate::hal::reg::REG_CSRATIO) & 0x1f;

    // Beamforming grouping bitmap parameters (`rtw8821c_phy_bf_init`)
    host.write32(0x1c94, 0xAFFF_AFFF);

    Ok(PhyInitInfo {
        ch_param,
        cck_pd_default,
    })
}
