//! Deterministic HALMAC / rtw88 power-on and power-off sequence engine.
//!
//! Uses the exact `card_enable_flow_8821c` and `card_disable_flow_8821c` tables
//! from `rtw8821c.c`, plus the vendor tree's stale-flag fix:
//! - Software power state is ALWAYS cleared on power-off/suspend/fault so a
//!   subsequent `power_on()` never skips the hardware recovery flow.

use crate::hal::reg::{
    write32_clr, write32_set, write8_clr, write8_set, BIT_APFM_OFFMAC, BIT_APFM_ONMAC,
    BIT_BOOT_FSPI_EN, BIT_DDMA_EN, BIT_FEN_BB_GLB_RST, BIT_FEN_BB_RSTB, BIT_FSPI_EN,
    BIT_LNAON_SEL_EN, BIT_LNAON_WLBT_SEL, BIT_PAPE_SEL_EN, BIT_PAPE_WLBT_SEL, BIT_PFM_WOWL,
    BIT_RF_EN, BIT_RF_RSTB, BIT_RF_SDM_RSTB, BIT_USB_SUS_DIS, BIT_WL_PLATFORM_RST,
    BIT_WLRFE_4_5_EN, BIT_WLRF1_BBRF_EN, REG_APS_FSMCO, REG_CPU_DMEM_CON, REG_CR, REG_CR_EXT,
    REG_GPIO_MUXCFG, REG_HCI_OPT_CTRL, REG_LED_CFG, REG_MCUFW_CTRL, REG_PAD_CTRL1, REG_RF_CTRL,
    REG_RSV_CTRL, REG_SYS_FUNC_EN, REG_SYS_PW_CTRL, REG_WLRF1,
};
use crate::RtlHost;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerState {
    Off,
    On,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
enum PwrCmdOp {
    Write,
    Polling,
    DelayUs,
    DelayMs,
}

#[derive(Debug, Clone, Copy)]
struct PwrSeqCmd {
    offset: u16,
    op: PwrCmdOp,
    mask: u8,
    value: u8,
}

// `trans_carddis_to_cardemu_8821c` (PCIe-filtered entries from `rtw8821c.c`)
static TRANS_CARDDIS_TO_CARDEMU_PCIE: &[PwrSeqCmd] = &[
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x98, value: 0x00 }, // BIT(3)|BIT(4)|BIT(7)
    PwrSeqCmd { offset: 0x0300, op: PwrCmdOp::Write, mask: 0xff, value: 0x00 },
    PwrSeqCmd { offset: 0x0301, op: PwrCmdOp::Write, mask: 0xff, value: 0x00 },
];

// `trans_cardemu_to_act_8821c` (PCIe-filtered entries from `rtw8821c.c`)
static TRANS_CARDEMU_TO_ACT_PCIE: &[PwrSeqCmd] = &[
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x1c, value: 0x00 }, // BIT(4)|BIT(3)|BIT(2)
    PwrSeqCmd { offset: 0x0075, op: PwrCmdOp::Write, mask: 0x01, value: 0x01 },
    PwrSeqCmd { offset: 0x0006, op: PwrCmdOp::Polling, mask: 0x02, value: 0x02 },
    PwrSeqCmd { offset: 0x0075, op: PwrCmdOp::Write, mask: 0x01, value: 0x00 },
    PwrSeqCmd { offset: 0x0006, op: PwrCmdOp::Write, mask: 0x01, value: 0x01 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x80, value: 0x00 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x18, value: 0x00 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x01, value: 0x01 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Polling, mask: 0x01, value: 0x00 },
    PwrSeqCmd { offset: 0x0020, op: PwrCmdOp::Write, mask: 0x08, value: 0x08 },
    PwrSeqCmd { offset: 0x0074, op: PwrCmdOp::Write, mask: 0x20, value: 0x20 },
    PwrSeqCmd { offset: 0x0022, op: PwrCmdOp::Write, mask: 0x02, value: 0x00 },
    PwrSeqCmd { offset: 0x0062, op: PwrCmdOp::Write, mask: 0xe0, value: 0xe0 },
    PwrSeqCmd { offset: 0x0061, op: PwrCmdOp::Write, mask: 0xe0, value: 0x00 },
    PwrSeqCmd { offset: 0x007c, op: PwrCmdOp::Write, mask: 0x02, value: 0x00 },
];

// `trans_act_to_cardemu_8821c` (PCIe-filtered entries from `rtw8821c.c`)
static TRANS_ACT_TO_CARDEMU_PCIE: &[PwrSeqCmd] = &[
    PwrSeqCmd { offset: 0x0093, op: PwrCmdOp::Write, mask: 0x08, value: 0x00 },
    PwrSeqCmd { offset: 0x001f, op: PwrCmdOp::Write, mask: 0xff, value: 0x00 },
    PwrSeqCmd { offset: 0x0049, op: PwrCmdOp::Write, mask: 0x02, value: 0x00 },
    PwrSeqCmd { offset: 0x0006, op: PwrCmdOp::Write, mask: 0x01, value: 0x01 },
    PwrSeqCmd { offset: 0x0002, op: PwrCmdOp::Write, mask: 0x02, value: 0x00 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x02, value: 0x02 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Polling, mask: 0x02, value: 0x00 },
    PwrSeqCmd { offset: 0x0020, op: PwrCmdOp::Write, mask: 0x08, value: 0x00 },
];

// `trans_cardemu_to_carddis_8821c` (PCIe-filtered entries from `rtw8821c.c`)
static TRANS_CARDEMU_TO_CARDDIS_PCIE: &[PwrSeqCmd] = &[
    PwrSeqCmd { offset: 0x0067, op: PwrCmdOp::Write, mask: 0x20, value: 0x00 },
    PwrSeqCmd { offset: 0x0005, op: PwrCmdOp::Write, mask: 0x04, value: 0x04 },
    PwrSeqCmd { offset: 0x0081, op: PwrCmdOp::Write, mask: 0xc0, value: 0x00 },
    PwrSeqCmd { offset: 0x0090, op: PwrCmdOp::Write, mask: 0x02, value: 0x00 },
];

#[derive(Debug)]
pub struct PowerController {
    state: PowerState,
}

impl PowerController {
    pub const fn new() -> Self {
        Self {
            state: PowerState::Off,
        }
    }

    pub fn state(&self) -> PowerState {
        self.state
    }

    /// Bring MAC power domain up cleanly, mirroring `rtw_mac_power_on()`.
    pub fn power_on(&mut self, host: &RtlHost) -> Result<(), i32> {
        if self.state == PowerState::On {
            return Ok(());
        }

        self.pre_system_cfg(host);

        // If hardware still looks powered (REG_CR != 0xea), cycle it off first.
        if host.read8(REG_CR) != 0xea {
            let _ = self.run_flow(host, &[TRANS_ACT_TO_CARDEMU_PCIE, TRANS_CARDEMU_TO_CARDDIS_PCIE]);
            self.pre_system_cfg(host);
        }

        if let Err(err) = self.run_flow(host, &[TRANS_CARDDIS_TO_CARDEMU_PCIE, TRANS_CARDEMU_TO_ACT_PCIE]) {
            // Self-recover: cycle off, wait 2 ms, retry once.
            let _ = self.run_flow(host, &[TRANS_ACT_TO_CARDEMU_PCIE, TRANS_CARDEMU_TO_CARDDIS_PCIE]);
            host.msleep(2);
            self.pre_system_cfg(host);
            self.run_flow(host, &[TRANS_CARDDIS_TO_CARDEMU_PCIE, TRANS_CARDEMU_TO_ACT_PCIE])
                .map_err(|_| err)?;
        }

        self.init_system_cfg(host);
        self.state = PowerState::On;
        Ok(())
    }

    /// Power down MAC. Always transitions software state to `PowerState::Off`.
    pub fn power_off(&mut self, host: &RtlHost) {
        if self.state == PowerState::Off {
            return;
        }
        let _ = self.run_flow(host, &[TRANS_ACT_TO_CARDEMU_PCIE, TRANS_CARDEMU_TO_CARDDIS_PCIE]);
        let _ = self.aps_fsm_off(host);
        self.state = PowerState::Off;
    }

    pub fn force_reset_state(&mut self) {
        self.state = PowerState::Off;
    }

    fn pre_system_cfg(&self, host: &RtlHost) {
        host.write8(0x001c, 0); // REG_RSV_CTRL
        write32_set(host, REG_HCI_OPT_CTRL, BIT_USB_SUS_DIS);

        write32_set(host, REG_PAD_CTRL1, BIT_PAPE_WLBT_SEL | BIT_LNAON_WLBT_SEL);
        write32_clr(host, REG_LED_CFG, BIT_PAPE_SEL_EN | BIT_LNAON_SEL_EN);
        write32_set(host, REG_GPIO_MUXCFG, BIT_WLRFE_4_5_EN);

        write8_clr(host, REG_SYS_FUNC_EN, BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST);
        write8_clr(host, REG_RF_CTRL, BIT_RF_SDM_RSTB | BIT_RF_RSTB | BIT_RF_EN);
        write32_clr(host, REG_WLRF1, BIT_WLRF1_BBRF_EN);
    }

    fn init_system_cfg(&self, host: &RtlHost) {
        write32_set(host, REG_CPU_DMEM_CON, BIT_WL_PLATFORM_RST | BIT_DDMA_EN);
        // sys_func_en = 0xD8 for 8821C
        write8_set(host, REG_SYS_FUNC_EN + 1, 0xd8);
        let cr_ext = (host.read8(REG_CR_EXT + 3) & 0xf0) | 0x0c;
        host.write8(REG_CR_EXT + 3, cr_ext);

        let mcufw = host.read32(REG_MCUFW_CTRL);
        if (mcufw & BIT_BOOT_FSPI_EN) != 0 {
            host.write32(REG_MCUFW_CTRL, mcufw & !BIT_BOOT_FSPI_EN);
            write32_clr(host, REG_GPIO_MUXCFG, BIT_FSPI_EN);
        }
        let _ = REG_RSV_CTRL;
    }

    fn run_flow(&self, host: &RtlHost, flows: &[&[PwrSeqCmd]]) -> Result<(), i32> {
        for flow in flows {
            for cmd in *flow {
                match cmd.op {
                    PwrCmdOp::Write => {
                        let mut v = host.read8(cmd.offset as u32);
                        v &= !cmd.mask;
                        v |= cmd.value & cmd.mask;
                        host.write8(cmd.offset as u32, v);
                    }
                    PwrCmdOp::Polling => {
                        if !self.poll_cmd(host, cmd.offset as u32, cmd.mask, cmd.value) {
                            return Err(-16); // -EBUSY
                        }
                    }
                    PwrCmdOp::DelayUs => host.udelay(cmd.offset as u32),
                    PwrCmdOp::DelayMs => host.msleep(cmd.offset as u32),
                }
            }
        }
        Ok(())
    }

    fn poll_cmd(&self, host: &RtlHost, addr: u32, mask: u8, target: u8) -> bool {
        let expected = target & mask;
        for _ in 0..500 {
            if (host.read8(addr) & mask) == expected {
                return true;
            }
            host.udelay(50);
        }
        // PCIe fallback: toggle BIT_PFM_WOWL on REG_SYS_PW_CTRL and re-poll (`mac.c:167-177`)
        let v = host.read8(REG_SYS_PW_CTRL);
        host.write8(REG_SYS_PW_CTRL, v | BIT_PFM_WOWL);
        host.write8(REG_SYS_PW_CTRL, v & !BIT_PFM_WOWL);
        for _ in 0..500 {
            if (host.read8(addr) & mask) == expected {
                return true;
            }
            host.udelay(50);
        }
        false
    }

    fn aps_fsm_off(&self, host: &RtlHost) -> Result<(), i32> {
        let mut val = host.read32(REG_APS_FSMCO);
        val |= BIT_APFM_OFFMAC;
        host.write32(REG_APS_FSMCO, val);
        for _ in 0..200 {
            if (host.read32(REG_APS_FSMCO) & (BIT_APFM_OFFMAC | BIT_APFM_ONMAC)) == 0 {
                return Ok(());
            }
            host.udelay(20);
        }
        Err(-110)
    }
}
