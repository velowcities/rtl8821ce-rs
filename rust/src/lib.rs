#![cfg_attr(not(test), no_std)]

pub mod coex;
pub mod dma;
pub mod hal;
pub mod phy;
pub mod pm;

use core::ffi::c_void;
#[cfg(not(test))]
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, Ordering};

use coex::btc8821c::Coex8821c;
use dma::rx::{RssiFilter, RxPktStat, RX_PKT_DESC_SIZE};
use dma::tx::{TxDesc, TxPktInfo, TX_PKT_DESC_SIZE};
use hal::efuse::{
    decode_logical_efuse, read_physical_efuse, Efuse8821c, LOG_EFUSE_SIZE, PHY_EFUSE_SIZE,
};
use hal::fw::{
    decode_c2h, download_firmware_iddma, send_general_info, send_phydm_info, C2hEvent, H2cMailbox,
    WIN_8821C_NIC_FW,
};
use hal::mac::{
    mac_init_8821c, set_aid, set_bssid, set_edca_param, set_mac_addr, set_net_type,
    update_rx_filter,
};
use hal::pwr_seq::PowerController;
use hal::reg::{
    apply_pcie_aspm_policy, read32_mask, PcieAspmPolicy, BIT_MASK_CHIP_VER,
    BIT_SHIFT_CHIP_VER, REG_SYS_CFG1, RFREG_MASK,
};
use hal::sec::{HwKeyType, SecurityCam};
use phy::antdiv::{AntDivController, AntDivMode, RfeConfig};
use phy::loader::phy_set_param as hw_phy_set_param;
use phy::phydm::{trigger_iqk, PhyDmState, REG_DIG_A};
use phy::pwrtrack::PwrTrackState;
use phy::txpwr::{program_tx_power_path_a, set_channel_8821c, Bandwidth};
use pm::lps::LpsController;

#[cfg(not(test))]
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/// C-ABI host operations table matching `shim/shim_ffi.h`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RtlHostOps {
    pub ctx: *mut c_void,
    pub read8: Option<unsafe extern "C" fn(*mut c_void, u32) -> u8>,
    pub read16: Option<unsafe extern "C" fn(*mut c_void, u32) -> u16>,
    pub read32: Option<unsafe extern "C" fn(*mut c_void, u32) -> u32>,
    pub write8: Option<unsafe extern "C" fn(*mut c_void, u32, u8)>,
    pub write16: Option<unsafe extern "C" fn(*mut c_void, u32, u16)>,
    pub write32: Option<unsafe extern "C" fn(*mut c_void, u32, u32)>,
    pub pci_cfg_read8: Option<unsafe extern "C" fn(*mut c_void, u32) -> u8>,
    pub pci_cfg_write8: Option<unsafe extern "C" fn(*mut c_void, u32, u8)>,
    pub send_rsvd_pkt: Option<unsafe extern "C" fn(*mut c_void, u16, *const u8, u32) -> i32>,
    pub send_h2c_pkt: Option<unsafe extern "C" fn(*mut c_void, *const u8, u32) -> i32>,
    pub udelay: Option<unsafe extern "C" fn(*mut c_void, u32)>,
    pub msleep: Option<unsafe extern "C" fn(*mut c_void, u32)>,
    pub log_msg: Option<unsafe extern "C" fn(*mut c_void, u8, *const u8, u32)>,
    pub hci_setup: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
}

/// Safe Rust wrapper around the C host operations table.
#[derive(Clone, Copy)]
pub struct RtlHost {
    ops: RtlHostOps,
}

impl RtlHost {
    pub const fn new(ops: RtlHostOps) -> Self {
        Self { ops }
    }

    #[inline]
    pub fn read8(&self, addr: u32) -> u8 {
        unsafe { self.ops.read8.map_or(0, |f| f(self.ops.ctx, addr)) }
    }

    #[inline]
    pub fn read16(&self, addr: u32) -> u16 {
        unsafe { self.ops.read16.map_or(0, |f| f(self.ops.ctx, addr)) }
    }

    #[inline]
    pub fn read32(&self, addr: u32) -> u32 {
        unsafe { self.ops.read32.map_or(0, |f| f(self.ops.ctx, addr)) }
    }

    #[inline]
    pub fn write8(&self, addr: u32, val: u8) {
        if let Some(f) = self.ops.write8 {
            unsafe { f(self.ops.ctx, addr, val) }
        }
    }

    #[inline]
    pub fn write16(&self, addr: u32, val: u16) {
        if let Some(f) = self.ops.write16 {
            unsafe { f(self.ops.ctx, addr, val) }
        }
    }

    #[inline]
    pub fn write32(&self, addr: u32, val: u32) {
        if let Some(f) = self.ops.write32 {
            unsafe { f(self.ops.ctx, addr, val) }
        }
    }

    #[inline]
    pub fn send_rsvd_pkt(&self, pg_addr: u16, buf: &[u8]) -> Result<(), i32> {
        match self.ops.send_rsvd_pkt {
            Some(f) => {
                let rc = unsafe { f(self.ops.ctx, pg_addr, buf.as_ptr(), buf.len() as u32) };
                if rc == 0 { Ok(()) } else { Err(rc) }
            }
            None => Err(-38), // -ENOSYS
        }
    }

    #[inline]
    pub fn send_h2c_pkt(&self, buf: &[u8]) -> Result<(), i32> {
        match self.ops.send_h2c_pkt {
            Some(f) => {
                let rc = unsafe { f(self.ops.ctx, buf.as_ptr(), buf.len() as u32) };
                if rc == 0 { Ok(()) } else { Err(rc) }
            }
            None => Err(-38),
        }
    }

    #[inline]
    pub fn udelay(&self, us: u32) {
        if let Some(f) = self.ops.udelay {
            unsafe { f(self.ops.ctx, us) }
        }
    }

    #[inline]
    pub fn msleep(&self, ms: u32) {
        if let Some(f) = self.ops.msleep {
            unsafe { f(self.ops.ctx, ms) }
        }
    }

    /// Re-program PCIe ring descriptors / TRXDMA bits (upstream `rtw_hci_setup`).
    pub fn hci_setup(&self) -> Result<(), i32> {
        match self.ops.hci_setup {
            Some(f) => {
                let rc = unsafe { f(self.ops.ctx) };
                if rc == 0 { Ok(()) } else { Err(rc) }
            }
            None => Ok(()),
        }
    }

    pub fn log(&self, level: u8, msg: &str) {
        if let Some(f) = self.ops.log_msg {
            unsafe { f(self.ops.ctx, level, msg.as_ptr(), msg.len() as u32) }
        }
    }
}

/// Fixed-size ASCII builder for runtime log lines.
///
/// Deliberately avoids `core::fmt`: its `Arguments`/trait-object machinery
/// performs indirect calls into Rust code, and Rust code has no `endbr64`,
/// which trips the kernel's IBT check (`Missing ENDBR` -> control-protection
/// oops). Everything here is a direct call with a plain byte buffer.
pub(crate) struct LogBuf {
    buf: [u8; 192],
    len: usize,
}

impl LogBuf {
    pub(crate) const fn new() -> Self {
        Self { buf: [0; 192], len: 0 }
    }
    pub(crate) fn push_bytes(&mut self, s: &[u8]) {
        let n = core::cmp::min(s.len(), self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s[..n]);
        self.len += n;
    }
    pub(crate) fn push_str(&mut self, s: &str) {
        self.push_bytes(s.as_bytes());
    }
    pub(crate) fn push_hex8(&mut self, v: u8) {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let d = [HEX[(v >> 4) as usize], HEX[(v & 0xf) as usize]];
        self.push_bytes(&d);
    }
    pub(crate) fn push_hex32(&mut self, v: u32) {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut d = [0u8; 8];
        for i in 0..8 {
            d[i] = HEX[((v >> ((7 - i) * 4)) & 0xf) as usize];
        }
        self.push_bytes(&d);
    }
    pub(crate) fn push_dec_u8(&mut self, mut v: u8) {
        let mut d = [0u8; 3];
        let mut i = 3;
        loop {
            i -= 1;
            d[i] = b'0' + (v % 10);
            v /= 10;
            if v == 0 || i == 0 {
                break;
            }
        }
        self.push_bytes(&d[i..]);
    }
    pub(crate) fn as_str(&self) -> &str {
        // Only ASCII bytes are ever pushed.
        unsafe { core::str::from_utf8_unchecked(&self.buf[..self.len]) }
    }
}

pub struct RtlDev {
    host: RtlHost,
    pwr: PowerController,
    lps: LpsController,
    h2c: H2cMailbox,
    sec: SecurityCam,
    phydm: PhyDmState,
    pwrtrack: PwrTrackState,
    antdiv: AntDivController,
    coex: Coex8821c,
    aspm: PcieAspmPolicy,
    efuse: Efuse8821c,
    rfe: RfeConfig,
    antdiv_mode: AntDivMode,
    cut_version: u8,
    ch_param: [u32; 3],
    current_ch: u8,
    current_bw: Bandwidth,
    primary_ch_idx: u8,
    needs_iqk: bool,
    txpwr_boost: i8,
    last_rssi_pct: u8,
    sig_filter: RssiFilter,
    phy_tx_tp: u16,
    phy_rx_tp: u16,
    phy_tx_rate: u8,
    phy_rx_rate: u8,
    phy_rx_evm: u8,
    in_use: AtomicBool,
}

impl RtlDev {
    const fn empty() -> Self {
        Self {
            host: RtlHost::new(RtlHostOps {
                ctx: core::ptr::null_mut(),
                read8: None,
                read16: None,
                read32: None,
                write8: None,
                write16: None,
                write32: None,
                pci_cfg_read8: None,
                pci_cfg_write8: None,
                send_rsvd_pkt: None,
                send_h2c_pkt: None,
                udelay: None,
                msleep: None,
                log_msg: None,
                hci_setup: None,
            }),
            pwr: PowerController::new(),
            lps: LpsController::new(),
            h2c: H2cMailbox::new(),
            sec: SecurityCam::new(),
            phydm: PhyDmState::new(),
            pwrtrack: PwrTrackState::new(),
            antdiv: AntDivController::new(),
            coex: Coex8821c::new(),
            aspm: PcieAspmPolicy {
                clkreq: false,
                l0s: false,
                l1: false,
                l1off: false,
            },
            efuse: Efuse8821c::new(),
            rfe: RfeConfig {
                rfe_option: 0,
                wlg_at_btg: false,
                ant_switch_exist: true,
                ant_switch_polarity_aux: false,
                diversity_supported: false,
            },
            antdiv_mode: AntDivMode::AutoByEfuse,
            cut_version: 0,
            ch_param: [0; 3],
            current_ch: 1,
            current_bw: Bandwidth::Bw20,
            primary_ch_idx: 0,
            needs_iqk: true,
            txpwr_boost: 0,
            last_rssi_pct: 50,
            sig_filter: RssiFilter::new(),
            phy_tx_tp: 0,
            phy_rx_tp: 0,
            phy_tx_rate: 0,
            phy_rx_rate: 0,
            phy_rx_evm: 0,
            in_use: AtomicBool::new(false),
        }
    }

    fn soft_reset(&mut self, host: RtlHost) {
        self.host = host;
        self.pwr = PowerController::new();
        self.lps = LpsController::new();
        self.h2c = H2cMailbox::new();
        self.sec = SecurityCam::new();
        self.phydm = PhyDmState::new();
        self.pwrtrack = PwrTrackState::new();
        self.antdiv = AntDivController::new();
        self.coex = Coex8821c::new();
        self.aspm = PcieAspmPolicy::default();
        self.efuse = Efuse8821c::default();
        self.rfe = RfeConfig {
            rfe_option: 0,
            wlg_at_btg: false,
            ant_switch_exist: true,
            ant_switch_polarity_aux: false,
            diversity_supported: false,
        };
        self.antdiv_mode = AntDivMode::AutoByEfuse;
        self.cut_version = 0;
        self.ch_param = [0; 3];
        self.current_ch = 1;
        self.current_bw = Bandwidth::Bw20;
        self.primary_ch_idx = 0;
        self.needs_iqk = true;
        self.txpwr_boost = 0;
        self.last_rssi_pct = 50;
        self.sig_filter = RssiFilter::new();
        self.phy_tx_tp = 0;
        self.phy_rx_tp = 0;
        self.phy_tx_rate = 0;
        self.phy_rx_rate = 0;
        self.phy_rx_evm = 0;
    }

    /// Probe bring-up: power on, download firmware, read efuse/cut version, power off.
    /// Mirrors `rtw_chip_efuse_enable()` + `rtw_chip_efuse_info_setup()`.
    pub fn probe(&mut self) -> Result<[u8; 6], i32> {
        let host = self.host;
        self.host.log(2, "rtl8821ce-rs: probe bring-up (FW + efuse)");
        if let Err(e) = apply_pcie_aspm_policy(&host, self.aspm) {
            self.host.log(0, "rtl8821ce-rs: aspm policy failed");
            return Err(e);
        }
        if let Err(e) = self.pwr.power_on(&host) {
            self.host.log(0, "rtl8821ce-rs: power_on failed");
            return Err(e);
        }
        // Power sequence clears the PCIe TRXDMA control bits; restore ring state
        // before the firmware download touches the reserved-page TX queue.
        self.host.hci_setup()?;

        let result = (|| -> Result<[u8; 6], i32> {
            self.host.log(2, "rtl8821ce-rs: downloading firmware");
            if let Err(e) = download_firmware_iddma(&host, WIN_8821C_NIC_FW) {
                self.host.log(0, "rtl8821ce-rs: firmware download failed");
                return Err(e);
            }
            self.host.log(2, "rtl8821ce-rs: firmware ready, reading efuse");

            let mut phy_map = [0xffu8; PHY_EFUSE_SIZE];
            let mut log_map = [0xffu8; LOG_EFUSE_SIZE];
            if let Err(e) = read_physical_efuse(&host, &mut phy_map) {
                self.host.log(0, "rtl8821ce-rs: physical efuse read failed");
                return Err(e);
            }
            if let Err(e) = decode_logical_efuse(&phy_map, &mut log_map) {
                self.host.log(0, "rtl8821ce-rs: logical efuse decode failed");
                return Err(e);
            }
            let mut efuse = Efuse8821c::parse_logical(&log_map);
            efuse.sanitize();
            self.efuse = efuse;
            {
                let mut lb = LogBuf::new();
                lb.push_str("rtl8821ce-rs: efuse rfe=0x");
                lb.push_hex8(self.efuse.rfe_option);
                lb.push_str(" btg=");
                lb.push_dec_u8(self.efuse.rfe_btg as u8);
                lb.push_str(" bopt=0x");
                lb.push_hex8(self.efuse.rf_board_option);
                lb.push_str(" bt=0x");
                lb.push_hex8(self.efuse.rf_bt_setting);
                lb.push_str(" xtal=0x");
                lb.push_hex8(self.efuse.xtal_k);
                lb.push_str(" plan=0x");
                lb.push_hex8(self.efuse.channel_plan);
                lb.push_str(" therm=0x");
                lb.push_hex8(self.efuse.thermal_meter);
                host.log(2, lb.as_str());

                let mut lb2 = LogBuf::new();
                lb2.push_str("rtl8821ce-rs: efuse sw2g=0x");
                lb2.push_hex8(self.efuse.tx_bb_swing_2g);
                lb2.push_str(" sw5g=0x");
                lb2.push_hex8(self.efuse.tx_bb_swing_5g);
                lb2.push_str(" pkg=");
                lb2.push_dec_u8(self.efuse.pkg_type);
                lb2.push_str(" cut=");
                lb2.push_dec_u8(self.cut_version);
                host.log(2, lb2.as_str());
            }

            let chip_ver = host.read32(REG_SYS_CFG1);
            self.cut_version = ((chip_ver >> BIT_SHIFT_CHIP_VER) & BIT_MASK_CHIP_VER) as u8;

            self.rfe = RfeConfig::from_efuse(
                self.efuse.rfe_option,
                self.efuse.rf_board_option,
                self.efuse.share_ant,
            );
            self.antdiv_mode = self.rfe.resolve_antdiv_mode(AntDivMode::AutoByEfuse);
            Ok(self.efuse.mac_addr)
        })();

        self.pwr.power_off(&host);
        result
    }

    pub fn start(&mut self) -> Result<(), i32> {
        let host = self.host;
        self.pwr.power_on(&host)?;
        apply_pcie_aspm_policy(&host, self.aspm)?;
        self.host.hci_setup()?;

        // Upstream order: firmware -> MAC init -> PHY set_param -> HCI start -> H2C info -> coex.
        download_firmware_iddma(&host, WIN_8821C_NIC_FW)?;
        // Firmware resets the H2C mailbox state after download.
        self.h2c = H2cMailbox::new();
        // Upstream calls rtw_hci_setup() again inside __rtw_download_firmware after
        // FW validation: reset ring descriptors and re-enable TRXDMA/RX tags.
        self.host.hci_setup()?;
        mac_init_8821c(&host)?;
        set_mac_addr(&host, &self.efuse.mac_addr);
        self.sec.enable_engine(&host);

        let info = hw_phy_set_param(&host, &self.efuse, self.cut_version)?;
        self.ch_param = info.ch_param;
        self.phydm.set_cck_pd_default(info.cck_pd_default);
        let hw_igi = (read32_mask(&host, REG_DIG_A, 0x7f) & 0x7f) as u8;
        if hw_igi >= phy::phydm::DIG_MIN_8821C && hw_igi <= phy::phydm::DIG_MAX_8821C {
            self.phydm.set_hw_igi(hw_igi);
        }
        self.pwrtrack.init_from_hw(&host);

        self.antdiv.init_hw(&host, self.antdiv_mode, &self.rfe);
        self.coex
            .init(&host, &mut self.h2c, &self.rfe, self.efuse.share_ant);

        self.set_channel(self.current_ch, self.current_bw, self.primary_ch_idx);
        self.needs_iqk = true;
        {
            let sdio = host.read32(0x0070);
            let btinfo = host.read16(0x00aa) as u32;
            let table0 = host.read32(0x06c0);
            let mut lb = LogBuf::new();
            lb.push_str("rtl8821ce-rs: coex-init SDIO=0x");
            lb.push_hex32(sdio);
            lb.push_str(" BTINFO=0x");
            lb.push_hex32(btinfo);
            lb.push_str(" TBL0=0x");
            lb.push_hex32(table0);
            host.log(2, lb.as_str());
        }
        self.host.log(2, "rtl8821ce-rs: start complete (Win v23.2.0 FW)");
        Ok(())
    }

    /// Sent after the shim has enabled HCI/IRQs (upstream sends these after hci_start).
    pub fn send_fw_info(&mut self) {
        let host = self.host;
        // GENERAL_INFO: FW TX boundary = rsvd_fw_txbuf_addr(508) - rsvd_boundary(460) = 48
        let seq = self.h2c.next_seq();
        let _ = send_general_info(&host, seq, hal::mac::fw_tx_boundary());
        // PHYDM_INFO: RFE type, FW_RF_1T1R(4), cut, antenna masks
        let seq = self.h2c.next_seq();
        let _ = send_phydm_info(
            &host,
            seq,
            self.efuse.rfe_option,
            4,
            self.cut_version,
            1,
            1,
        );
        // Explicitly wake the firmware RF path: mode=ACTIVE(0), rlbm=0, smart_ps=0,
        // awake_interval=1, port 0, pwr_state=RTW_ALL_ON(0x0c).
        let _ = self.h2c.send_set_pwr_mode(&host, 0, 0, 0, 1, 0, 0x0c);
        self.coex.on_fw_ready(&host, &mut self.h2c);
    }

    pub fn stop(&mut self) {
        let _ = self.lps.leave(&self.host, &mut self.h2c);
        self.coex.power_off(&self.host);
        self.pwr.power_off(&self.host);
    }

    pub fn suspend(&mut self) -> Result<(), i32> {
        let _ = self.lps.leave(&self.host, &mut self.h2c);
        self.coex.power_off(&self.host);
        self.pwr.power_off(&self.host);
        Ok(())
    }

    pub fn resume(&mut self) -> Result<(), i32> {
        self.pwr.force_reset_state();
        self.start()
    }

    pub fn set_channel(&mut self, channel: u8, bw: Bandwidth, primary_ch_idx: u8) {
        self.current_ch = channel;
        self.current_bw = bw;
        self.primary_ch_idx = primary_ch_idx;
        set_channel_8821c(
            &self.host,
            &self.efuse,
            &self.ch_param,
            channel,
            bw,
            primary_ch_idx,
        );
        program_tx_power_path_a(
            &self.host,
            &self.efuse,
            channel,
            bw,
            self.efuse.regd,
            self.txpwr_boost,
        );
        self.needs_iqk = true;
    }

    /// Called from `.mgd_prepare_tx` before auth/association (Windows IQKBeforeConnection=1).
    pub fn prepare_tx(&mut self, associated: bool) {
        let host = self.host;
        let _ = self.lps.leave(&host, &mut self.h2c);
        if self.needs_iqk {
            self.needs_iqk = false;
            let _ = trigger_iqk(&host, &mut self.h2c, associated);
        }
    }

    /// Called from TX and RX hot paths: wake from firmware LPS immediately.
    pub fn on_traffic(&mut self) {
        let _ = self.lps.on_traffic(&self.host, &mut self.h2c);
    }

    pub fn set_lps(&mut self, enable: bool, smart_ps: u8) {
        let host = self.host;
        self.lps.configure(enable, smart_ps);
        if enable {
            let _ = self.lps.enter(&host, &mut self.h2c);
        } else {
            let _ = self.lps.leave(&host, &mut self.h2c);
        }
    }

    pub fn set_txpwr_boost(&mut self, boost: i8) {
        self.txpwr_boost = boost.clamp(-8, 8);
        if self.pwr.state() == hal::pwr_seq::PowerState::On {
            let ch = self.current_ch;
            let bw = self.current_bw;
            program_tx_power_path_a(
                &self.host,
                &self.efuse,
                ch,
                bw,
                self.efuse.regd,
                self.txpwr_boost,
            );
        }
    }

    pub fn watchdog(&mut self, associated: bool, rssi_pct: u8) {
        let busy = self.phy_tx_tp > 0 || self.phy_rx_tp > 0;
        let ch = self.current_ch;
        let bw = self.current_bw as u8;
        self.coex.watchdog(
            &self.host,
            &mut self.h2c,
            &self.rfe,
            associated,
            busy,
            ch,
            bw,
        );
        // rtw_phy_dynamic_mechanism(): statistics -> DIG -> CCK PD.
        self.phydm.poll_false_alarm(&self.host);
        let rssi = if self.phydm.rssi_samples > 0 {
            self.phydm.avg_rssi()
        } else if self.last_rssi_pct > 0 {
            self.last_rssi_pct
        } else {
            rssi_pct
        };
        self.phydm.update_dig(&self.host, associated, rssi);
        self.phydm
            .update_cck_pd(&self.host, associated, self.current_ch <= 14);
        let tx_rate = self.phy_tx_rate;
        self.pwrtrack.pwr_track(
            &self.host,
            &self.efuse,
            self.current_ch,
            self.current_bw,
            self.efuse.regd,
            tx_rate,
        );
        self.antdiv
            .evaluate_and_switch(&self.host, self.antdiv_mode, &self.rfe);
        if associated {
            let _ = self.h2c.send_rssi_info(&self.host, 0, rssi, false);
            let _ = self.h2c.send_wl_phy_info(
                &self.host,
                self.phy_tx_tp,
                self.phy_rx_tp,
                self.phy_tx_rate,
                self.phy_rx_rate,
                self.phy_rx_evm,
            );
        }
    }
}

const MAX_DEVS: usize = 4;
static mut DEV_POOL: [RtlDev; MAX_DEVS] = [
    RtlDev::empty(),
    RtlDev::empty(),
    RtlDev::empty(),
    RtlDev::empty(),
];

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_create(ops: *const RtlHostOps) -> *mut RtlDev {
    if ops.is_null() {
        return core::ptr::null_mut();
    }
    let ops_val = unsafe { *ops };
    unsafe {
        let pool_ptr = core::ptr::addr_of_mut!(DEV_POOL);
        for i in 0..MAX_DEVS {
            let dev = &mut (*pool_ptr)[i];
            if dev
                .in_use
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                dev.soft_reset(RtlHost::new(ops_val));
                return dev as *mut RtlDev;
            }
        }
    }
    core::ptr::null_mut()
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_destroy(dev: *mut RtlDev) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.in_use.store(false, Ordering::Release);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_probe(dev: *mut RtlDev, mac_out: *mut u8) -> i32 {
    match unsafe { dev.as_mut() } {
        Some(d) => match d.probe() {
            Ok(mac) => {
                if !mac_out.is_null() {
                    unsafe { core::ptr::copy_nonoverlapping(mac.as_ptr(), mac_out, 6) };
                }
                0
            }
            Err(e) => e,
        },
        None => -22,
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_start(dev: *mut RtlDev) -> i32 {
    match unsafe { dev.as_mut() } {
        Some(d) => d.start().err().unwrap_or(0),
        None => -22,
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_stop(dev: *mut RtlDev) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.stop();
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_suspend(dev: *mut RtlDev) -> i32 {
    match unsafe { dev.as_mut() } {
        Some(d) => d.suspend().err().unwrap_or(0),
        None => -22,
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_resume(dev: *mut RtlDev) -> i32 {
    match unsafe { dev.as_mut() } {
        Some(d) => d.resume().err().unwrap_or(0),
        None => -22,
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_channel(
    dev: *mut RtlDev,
    channel: u8,
    bw: u8,
    primary_ch_idx: u8,
) {
    if let Some(d) = unsafe { dev.as_mut() } {
        let bw_enum = match bw {
            1 => Bandwidth::Bw40,
            2 => Bandwidth::Bw80,
            _ => Bandwidth::Bw20,
        };
        d.set_channel(channel, bw_enum, primary_ch_idx);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_send_fw_info(dev: *mut RtlDev) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.send_fw_info();
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_prepare_tx(dev: *mut RtlDev, associated: bool) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.prepare_tx(associated);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_on_traffic(dev: *mut RtlDev) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.on_traffic();
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_txpwr_boost(dev: *mut RtlDev, boost: i8) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.set_txpwr_boost(boost);
    }
}


#[no_mangle]
pub extern "C" fn rtl8821ce_rs_encode_tx_desc(
    dev: *mut RtlDev,
    desc_out: *mut u8,
    pkt_size: u16,
    mac_id: u8,
    qsel: u8,
    rate_id: u8,
    sec_type: u8,
    rate_idx: u8,
    bw: u8,
    short_gi: bool,
    ldpc: bool,
    stbc: bool,
    agg_en: bool,
    use_rate: bool,
    use_rts: bool,
    bmc: bool,
    ampdu_density: u8,
    ampdu_factor: u8,
    hw_seq: bool,
    sw_seq: u16,
) {
    if desc_out.is_null() {
        return;
    }
    let _ = dev;
    let info = TxPktInfo {
        pkt_size,
        offset: TX_PKT_DESC_SIZE as u8,
        bmc,
        ls: true,
        dis_qselseq: use_rate,
        mac_id,
        qsel,
        rate_id,
        sec_type,
        agg_en,
        ampdu_density,
        max_agg_num: if agg_en { ampdu_factor } else { 0 },
        use_rate,
        dis_data_fb: use_rate,
        use_rts,
        data_rate: rate_idx,
        data_bw: bw,
        short_gi,
        ldpc,
        stbc: u8::from(stbc),
        hw_seq,
        sw_seq,
    };
    let bytes = TxDesc::encode(&info).to_le_bytes();
    unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), desc_out, TX_PKT_DESC_SIZE) };
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_decode_rx_desc(
    dev: *mut RtlDev,
    desc_in: *const u8,
    pkt_len_out: *mut u16,
    payload_off_out: *mut u16,
    is_c2h_out: *mut bool,
    crc_err_out: *mut bool,
    signal_dbm_out: *mut i8,
    rx_rate_out: *mut u8,
    bw_out: *mut u8,
    decrypted_out: *mut bool,
) -> i32 {
    if desc_in.is_null() {
        return -22;
    }
    let mut raw = [0u8; RX_PKT_DESC_SIZE];
    unsafe { core::ptr::copy_nonoverlapping(desc_in, raw.as_mut_ptr(), RX_PKT_DESC_SIZE) };
    let stat = RxPktStat::decode(&raw);
    let mut dbm: i8 = -65;
    if let Some(d) = unsafe { dev.as_mut() } {
        if stat.physt && stat.drv_info_size >= 16 && !stat.crc32 && !stat.icv_err {
            let full = unsafe {
                core::slice::from_raw_parts(desc_in, RX_PKT_DESC_SIZE + stat.drv_info_size as usize)
            };
            let rfe_table1 = d.efuse.rfe_option != 0;
            let phy_status = &full[RX_PKT_DESC_SIZE..];
            dbm = stat.decode_rssi_dbm(phy_status, rfe_table1);
        }
    }
    unsafe {
        if !pkt_len_out.is_null() {
            *pkt_len_out = stat.pkt_len;
        }
        if !payload_off_out.is_null() {
            *payload_off_out = stat.payload_offset() as u16;
        }
        if !is_c2h_out.is_null() {
            *is_c2h_out = stat.is_c2h;
        }
        if !crc_err_out.is_null() {
            *crc_err_out = stat.crc32 || stat.icv_err;
        }
        if !signal_dbm_out.is_null() {
            *signal_dbm_out = dbm;
        }
        if !rx_rate_out.is_null() {
            *rx_rate_out = stat.rx_rate;
        }
        if !bw_out.is_null() {
            *bw_out = stat.bw;
        }
        if !decrypted_out.is_null() {
            *decrypted_out = !stat.swdec && stat.enc_type != 0;
        }
    }
    0
}

/// Apply the outlier-resistant RSSI filter to frames received from the
/// associated AP and feed the result to PHYDM/antenna/RA state. Frames from
/// other BSSes (scan results) are returned unfiltered without touching state.
#[no_mangle]
pub extern "C" fn rtl8821ce_rs_filter_rssi(dev: *mut RtlDev, raw_dbm: i8, from_bss: bool) -> i8 {
    let Some(d) = (unsafe { dev.as_mut() }) else {
        return raw_dbm;
    };
    if !from_bss || raw_dbm <= -120 || raw_dbm >= -10 {
        return raw_dbm;
    }
    let filtered = d.sig_filter.update(raw_dbm);
    let pct = (filtered as i16 + 100).clamp(0, 100) as u8;
    d.last_rssi_pct = pct;
    d.phydm.note_rssi(pct);
    d.antdiv.record_rx_rssi(d.antdiv.active_antenna(), pct);
    filtered
}

/// Kept for FFI compatibility; traffic wake-up is driven from TX/RX/NAPI contexts.
#[no_mangle]
pub extern "C" fn rtl8821ce_rs_handle_irq(dev: *mut RtlDev, _hisr: u32, _hisre: u32) {
    let _ = dev;
}

/// Last false-alarm window's CRC totals: low 16 = ok, high 16 = error.
#[no_mangle]
pub extern "C" fn rtl8821ce_rs_get_crc_stats(dev: *mut RtlDev) -> u32 {
    let Some(d) = (unsafe { dev.as_mut() }) else {
        return 0;
    };
    let fa = &d.phydm.last_fa;
    let ok = fa.cck_ok as u32 + fa.ofdm_ok as u32 + fa.ht_ok as u32 + fa.vht_ok as u32;
    let err = fa.cck_err as u32 + fa.ofdm_err as u32 + fa.ht_err as u32 + fa.vht_err as u32;
    (ok.min(0xffff)) | (err.min(0xffff) << 16)
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_phy_stats(
    dev: *mut RtlDev,
    tx_tp: u16,
    rx_tp: u16,
    tx_rate: u8,
    rx_rate: u8,
    rx_evm: u8,
) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.phy_tx_tp = tx_tp;
        d.phy_rx_tp = rx_tp;
        d.phy_tx_rate = tx_rate;
        d.phy_rx_rate = rx_rate;
        d.phy_rx_evm = rx_evm;
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_watchdog(dev: *mut RtlDev, associated: bool, rssi_pct: u8) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.watchdog(associated, rssi_pct);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_lps(dev: *mut RtlDev, enable: bool, smart_ps: u8) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.set_lps(enable, smart_ps);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_sta_notify(
    dev: *mut RtlDev,
    mac_id: u8,
    connected: bool,
    rate_id: u8,
    bw: u8,
    sgi: bool,
    ldpc: bool,
    vht_en: u8,
    ra_mask: u32,
) {
    if let Some(d) = unsafe { dev.as_mut() } {
        let _ = d.h2c.send_media_status_rpt(&d.host, mac_id, connected);
        if connected {
            let _ = d.h2c.send_ra_info(
                &d.host,
                mac_id,
                rate_id,
                0,
                sgi,
                bw,
                ldpc,
                vht_en,
                ra_mask,
                true,
            );
        }
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_key_add(
    dev: *mut RtlDev,
    pairwise: bool,
    key_idx: u8,
    hw_key_type: u8,
    mac_addr: *const u8,
    key_bytes: *const u8,
    key_len: u8,
) -> i32 {
    let d = match unsafe { dev.as_mut() } {
        Some(d) => d,
        None => return -22,
    };
    if mac_addr.is_null() || key_bytes.is_null() {
        return -22;
    }
    let kt = match hw_key_type {
        1 => HwKeyType::Wep40,
        2 => HwKeyType::Tkip,
        4 => HwKeyType::Aes,
        5 => HwKeyType::Wep104,
        _ => return -95, // -EOPNOTSUPP
    };
    let cam_idx = match d.sec.alloc_cam(pairwise, key_idx) {
        Some(idx) => idx,
        None => return -28, // -ENOSPC
    };
    let mut mac = [0xffu8; 6];
    unsafe { core::ptr::copy_nonoverlapping(mac_addr, mac.as_mut_ptr(), 6) };
    let key_slice = unsafe { core::slice::from_raw_parts(key_bytes, key_len as usize) };
    d.sec.write_cam(&d.host, cam_idx, key_idx, kt, pairwise, &mac, key_slice);
    cam_idx as i32
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_key_del(dev: *mut RtlDev, cam_idx: u8) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.sec.clear_cam(&d.host, cam_idx);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_mac_addr(dev: *mut RtlDev, mac: *const u8) {
    if let (Some(d), false) = (unsafe { dev.as_mut() }, mac.is_null()) {
        let mut arr = [0u8; 6];
        unsafe { core::ptr::copy_nonoverlapping(mac, arr.as_mut_ptr(), 6) };
        d.efuse.mac_addr = arr;
        set_mac_addr(&d.host, &arr);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_bssid(dev: *mut RtlDev, bssid: *const u8) {
    if let (Some(d), false) = (unsafe { dev.as_mut() }, bssid.is_null()) {
        let mut arr = [0u8; 6];
        unsafe { core::ptr::copy_nonoverlapping(bssid, arr.as_mut_ptr(), 6) };
        set_bssid(&d.host, &arr);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_assoc(dev: *mut RtlDev, associated: bool, aid: u16) {
    if let Some(d) = unsafe { dev.as_mut() } {
        set_net_type(&d.host, if associated { 2 } else { 0 });
        set_aid(&d.host, if associated { aid } else { 0 });
        if associated {
            d.sig_filter = RssiFilter::new();
            d.phydm.reset_rssi_stats();
            d.last_rssi_pct = 50;
        }
        let ch = d.current_ch;
        let bw = d.current_bw as u8;
        d.coex
            .set_assoc(&d.host, &mut d.h2c, &d.rfe, associated, ch, bw);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_scanning(dev: *mut RtlDev, scanning: bool) {
    if let Some(d) = unsafe { dev.as_mut() } {
        let ch = d.current_ch;
        d.coex
            .set_scanning(&d.host, &mut d.h2c, &d.rfe, scanning, ch);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_rx_filter(
    dev: *mut RtlDev,
    promisc: bool,
    allmulti: bool,
    fcsfail: bool,
    control: bool,
    bcn_promisc: bool,
) {
    if let Some(d) = unsafe { dev.as_mut() } {
        update_rx_filter(&d.host, promisc, allmulti, fcsfail, control, bcn_promisc);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_edca(
    dev: *mut RtlDev,
    ac: u8,
    aifsn: u8,
    cw_min: u16,
    cw_max: u16,
    txop: u16,
    short_slot: bool,
    is_5g: bool,
) {
    if let Some(d) = unsafe { dev.as_mut() } {
        set_edca_param(&d.host, ac, aifsn, cw_min, cw_max, txop, short_slot, is_5g);
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_handle_c2h(dev: *mut RtlDev, pkt: *const u8, len: u32) {
    if let (Some(d), false) = (unsafe { dev.as_mut() }, pkt.is_null()) {
        let slice = unsafe { core::slice::from_raw_parts(pkt, len as usize) };
        if let Some(ev) = decode_c2h(slice) {
            match ev {
                C2hEvent::BtInfo { raw } => d.coex.bt_info_c2h(raw),
                C2hEvent::BeaconFilterNotify { notify_type: 3, .. } => {
                    let _ = d.lps.leave(&d.host, &mut d.h2c);
                }
                _ => {}
            }
        }
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_get_active_antenna(dev: *mut RtlDev) -> u8 {
    match unsafe { dev.as_mut() } {
        Some(d) => d.antdiv.active_antenna() as u8,
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn rtl8821ce_rs_set_antdiv(dev: *mut RtlDev, mode: u8) {
    if let Some(d) = unsafe { dev.as_mut() } {
        d.antdiv_mode = match mode {
            0 => AntDivMode::Disabled,
            1 => AntDivMode::SwDiversity,
            2 => AntDivMode::AutoByEfuse,
            3 => AntDivMode::HwDiversity,
            4 => AntDivMode::FixMain,
            5 => AntDivMode::FixAux,
            _ => AntDivMode::AutoByEfuse,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::avail_desc;
    use crate::hal::fw::{decode_c2h, C2hEvent, FwHeader};
    use crate::hal::pwr_seq::PowerState;
    use crate::hal::reg::{
        BIT_DDMACH0_OWN, BIT_EF_FLAG, FW_READY, REG_DDMA_CH0CTRL, REG_EFUSE_CTRL, REG_MCUFW_CTRL,
    };
    use crate::phy::antdiv::AntennaPath;
    use std::cell::RefCell;
    use std::collections::BTreeMap;

    struct MockHw {
        regs: RefCell<BTreeMap<u32, u32>>,
        efuse_phy: [u8; PHY_EFUSE_SIZE],
        rsvd_chunks: RefCell<Vec<Vec<u8>>>,
        h2c_pkts: RefCell<Vec<Vec<u8>>>,
    }

    impl MockHw {
        fn new() -> Self {
            Self {
                regs: RefCell::new(BTreeMap::new()),
                efuse_phy: [0xff; PHY_EFUSE_SIZE],
                rsvd_chunks: RefCell::new(Vec::new()),
                h2c_pkts: RefCell::new(Vec::new()),
            }
        }
    }

    unsafe extern "C" fn mock_read8(ctx: *mut c_void, addr: u32) -> u8 {
        let hw = &*(ctx as *const MockHw);
        if addr == 0x0100 {
            let w = *hw.regs.borrow().get(&0x0100).unwrap_or(&0xea);
            return (w & 0xff) as u8;
        }
        let word = *hw.regs.borrow().get(&(addr & !3)).unwrap_or(&0);
        ((word >> ((addr & 3) * 8)) & 0xff) as u8
    }

    unsafe extern "C" fn mock_read16(ctx: *mut c_void, addr: u32) -> u16 {
        let hw = &*(ctx as *const MockHw);
        let word = *hw.regs.borrow().get(&(addr & !3)).unwrap_or(&0);
        ((word >> ((addr & 3) * 8)) & 0xffff) as u16
    }

    unsafe extern "C" fn mock_read32(ctx: *mut c_void, addr: u32) -> u32 {
        let hw = &*(ctx as *const MockHw);
        *hw.regs.borrow().get(&addr).unwrap_or(&0)
    }

    unsafe extern "C" fn mock_write8(ctx: *mut c_void, addr: u32, val: u8) {
        let hw = &*(ctx as *const MockHw);
        let aligned = addr & !3;
        let shift = (addr & 3) * 8;
        let mut map = hw.regs.borrow_mut();
        let cur = *map.get(&aligned).unwrap_or(&0);
        let mut next = (cur & !(0xff << shift)) | ((val as u32) << shift);
        // Simulate polling-bit auto-clear/auto-set on the power sequence registers.
        if addr == 0x0005 {
            next &= !(0x03 << shift);
        } else if addr == 0x0006 {
            next |= 0x02 << shift;
        } else if addr == 0x0208 {
            next &= !(0x01 << shift);
        } else if addr == 0x03f2 {
            // DBI FLAG upper byte self-clears when the backdoor finishes.
            next &= !(0xff << shift);
        }
        map.insert(aligned, next);
    }

    unsafe extern "C" fn mock_write16(ctx: *mut c_void, addr: u32, val: u16) {
        let hw = &*(ctx as *const MockHw);
        let aligned = addr & !3;
        let shift = (addr & 3) * 8;
        let mut map = hw.regs.borrow_mut();
        let cur = *map.get(&aligned).unwrap_or(&0);
        let mut next = (cur & !(0xffff << shift)) | ((val as u32) << shift);
        if addr == REG_MCUFW_CTRL {
            next |= FW_READY as u32;
        }
        map.insert(aligned, next);
    }

    unsafe extern "C" fn mock_write32(ctx: *mut c_void, addr: u32, val: u32) {
        let hw = &*(ctx as *const MockHw);
        let mut map = hw.regs.borrow_mut();
        if addr == 0x0004 {
            map.insert(addr, val & !0x300); // APFM ONMAC/OFFMAC self-clear
        } else if addr == REG_DDMA_CH0CTRL {
            map.insert(addr, val & !BIT_DDMACH0_OWN);
        } else if addr == REG_EFUSE_CTRL {
            let ef_addr = ((val >> 8) & 0x3ff) as usize;
            let byte = hw.efuse_phy.get(ef_addr).copied().unwrap_or(0xff) as u32;
            map.insert(addr, BIT_EF_FLAG | (val & 0x3ff00) | byte);
        } else {
            map.insert(addr, val);
        }
    }

    unsafe extern "C" fn mock_send_rsvd(ctx: *mut c_void, _pg: u16, buf: *const u8, len: u32) -> i32 {
        let hw = &*(ctx as *const MockHw);
        let slice = core::slice::from_raw_parts(buf, len as usize);
        hw.rsvd_chunks.borrow_mut().push(slice.to_vec());
        0
    }

    unsafe extern "C" fn mock_send_h2c(ctx: *mut c_void, buf: *const u8, len: u32) -> i32 {
        let hw = &*(ctx as *const MockHw);
        let slice = core::slice::from_raw_parts(buf, len as usize);
        hw.h2c_pkts.borrow_mut().push(slice.to_vec());
        0
    }

    fn make_host(hw: &MockHw) -> RtlHost {
        RtlHost::new(RtlHostOps {
            ctx: hw as *const MockHw as *mut c_void,
            read8: Some(mock_read8),
            read16: Some(mock_read16),
            read32: Some(mock_read32),
            write8: Some(mock_write8),
            write16: Some(mock_write16),
            write32: Some(mock_write32),
            pci_cfg_read8: None,
            pci_cfg_write8: None,
            send_rsvd_pkt: Some(mock_send_rsvd),
            send_h2c_pkt: Some(mock_send_h2c),
            udelay: None,
            msleep: None,
            hci_setup: None,
            log_msg: None,
        })
    }

    #[test]
    fn test_full_end_to_end_probe_start_suspend_resume() {
        let mut hw = MockHw::new();
        // 2-byte header for block 0x1a (logical 0xd0..0xd8 = MAC address)
        hw.efuse_phy[0] = 0x4f;
        hw.efuse_phy[1] = 0x30;
        hw.efuse_phy[2..8].copy_from_slice(&[0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff]);

        let host = make_host(&hw);
        let ops = host.ops;
        let dev_ptr = rtl8821ce_rs_create(&ops);
        assert!(!dev_ptr.is_null());

        let mut mac = [0u8; 6];
        assert_eq!(rtl8821ce_rs_probe(dev_ptr, mac.as_mut_ptr()), 0);
        assert_eq!(mac, [0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff]);
        assert!(!hw.rsvd_chunks.borrow().is_empty());

        assert_eq!(rtl8821ce_rs_start(dev_ptr), 0);
        rtl8821ce_rs_send_fw_info(dev_ptr);
        assert!(hw.h2c_pkts.borrow().len() >= 2);

        assert_eq!(rtl8821ce_rs_suspend(dev_ptr), 0);
        assert_eq!(rtl8821ce_rs_resume(dev_ptr), 0);

        rtl8821ce_rs_set_channel(dev_ptr, 36, 2, 3);
        rtl8821ce_rs_set_channel(dev_ptr, 6, 0, 0);
        let bssid = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        rtl8821ce_rs_set_bssid(dev_ptr, bssid.as_ptr());
        rtl8821ce_rs_set_assoc(dev_ptr, true, 7);
        rtl8821ce_rs_prepare_tx(dev_ptr, false);
        rtl8821ce_rs_sta_notify(dev_ptr, 0, true, 10, 2, true, true, 1, 0x003f_ffff);
        let key = [0x42u8; 16];
        let cam_idx = rtl8821ce_rs_key_add(dev_ptr, true, 0, 4, bssid.as_ptr(), key.as_ptr(), 16);
        assert!(cam_idx >= 4);
        rtl8821ce_rs_key_del(dev_ptr, cam_idx as u8);
        rtl8821ce_rs_set_lps(dev_ptr, true, 2);
        rtl8821ce_rs_on_traffic(dev_ptr);
        rtl8821ce_rs_set_rx_filter(dev_ptr, false, true, false, false, false);
        rtl8821ce_rs_watchdog(dev_ptr, true, 65);

        let mut tx_desc = [0u8; TX_PKT_DESC_SIZE];
        rtl8821ce_rs_encode_tx_desc(
            dev_ptr,
            tx_desc.as_mut_ptr(),
            1400,
            0,
            0,
            9,
            3,
            0x35,
            2,
            true,
            true,
            false,
            true,
            false,
            false,
            false,
            2,
            0x1f,
            false,
            42,
        );
        assert_eq!(u16::from_le_bytes([tx_desc[0], tx_desc[1]]), 1400);

        let mut rx_buf = [0u8; RX_PKT_DESC_SIZE + 32];
        rx_buf[0..4].copy_from_slice(&(120u32 | (4u32 << 16) | (1u32 << 26)).to_le_bytes());
        rx_buf[12..16].copy_from_slice(&0x30u32.to_le_bytes());
        rx_buf[RX_PKT_DESC_SIZE] = 1;
        rx_buf[RX_PKT_DESC_SIZE + 1] = 65;
        let (mut plen, mut poff, mut c2h, mut crc, mut sig, mut rrate, mut rbw, mut dec) =
            (0u16, 0u16, false, false, 0i8, 0u8, 0u8, false);
        assert_eq!(
            rtl8821ce_rs_decode_rx_desc(
                dev_ptr,
                rx_buf.as_ptr(),
                &mut plen,
                &mut poff,
                &mut c2h,
                &mut crc,
                &mut sig,
                &mut rrate,
                &mut rbw,
                &mut dec
            ),
            0
        );
        assert_eq!((plen, sig, rrate), (120, -45, 0x30));

        rtl8821ce_rs_destroy(dev_ptr);
    }

    #[test]
    fn test_power_lps_dma_antdiv_c2h() {
        let hw = MockHw::new();
        let host = make_host(&hw);

        let mut pwr = PowerController::new();
        pwr.power_on(&host).unwrap();
        assert_eq!(pwr.state(), PowerState::On);
        pwr.power_off(&host);
        assert_eq!(pwr.state(), PowerState::Off);

        let mut lps = LpsController::new();
        let mut h2c = H2cMailbox::new();
        lps.enter(&host, &mut h2c).unwrap();
        lps.on_traffic(&host, &mut h2c).unwrap();
        assert_eq!(lps.state(), pm::lps::LpsState::Active);

        assert_eq!(avail_desc(0, 0, 128), 127);
        assert_eq!(avail_desc(10, 5, 128), 122);
        let tx = TxDesc::encode(&TxPktInfo { pkt_size: 1500, offset: 48, ..TxPktInfo::default() });
        assert_eq!(tx.to_le_bytes().len(), TX_PKT_DESC_SIZE);

        let mut rx_raw = [0u8; RX_PKT_DESC_SIZE];
        rx_raw[0..4].copy_from_slice(&(120u32 | (2u32 << 16) | (1u32 << 24) | (1u32 << 26)).to_le_bytes());
        let stat = RxPktStat::decode(&rx_raw);
        assert_eq!(stat.pkt_len, 120);
        assert_eq!(stat.payload_offset(), RX_PKT_DESC_SIZE + 16 + 1);
        let mut physt = [0u8; 16];
        physt[0] = 1;
        physt[1] = 62;
        assert_eq!(stat.decode_rssi_dbm(&physt, true), -48);

        let rfe = RfeConfig::from_efuse(0, 0x08, false);
        let mut ant = AntDivController::new();
        ant.init_hw(&host, AntDivMode::SwDiversity, &rfe);
        assert_eq!(*hw.regs.borrow().get(&0x0cb4).unwrap_or(&0) & 0xff, 0x88);
        assert_eq!(*hw.regs.borrow().get(&0x0ca4).unwrap_or(&0) & 0xffff, 0x0100);
        ant.record_rx_rssi(AntennaPath::Main, 40);
        ant.record_rx_rssi(AntennaPath::Aux, 52);
        assert_eq!(ant.evaluate_and_switch(&host, AntDivMode::SwDiversity, &rfe), AntennaPath::Aux);

        assert_eq!(phy::txpwr::lookup_pwr_by_rate(0, 0), 38);
        assert_eq!(phy::txpwr::lookup_pwr_by_rate(1, 53), 20);

        let hdr = FwHeader::parse(WIN_8821C_NIC_FW).unwrap();
        assert_eq!((hdr.version, hdr.subversion), (23, 2));
        let ra = [0x0c, 1, 0, 0x80 | 20, 0, 0, 0, 0, 2];
        assert_eq!(
            decode_c2h(&ra),
            Some(C2hEvent::RaReport { mac_id: 0, rate_idx: 20, sgi: true, bw: 2 })
        );
    }
}
