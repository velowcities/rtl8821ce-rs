//! Leisure-PS (LPS) controller driven by firmware H2C command 0x20.
//!
//! Windows/patched-vendor behaviour:
//! - Enter LPS with RF off and listen mode 0 (lowest latency, `PS_MODE_MIN`).
//! - Leave LPS immediately on any TX/RX activity by sending the ACTIVE/ALL_ON
//!   firmware power-mode command instead of waiting for a watchdog tick.

use crate::hal::fw::H2cMailbox;
use crate::RtlHost;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LpsState {
    Active,
    Sleeping,
}

#[derive(Debug)]
pub struct LpsController {
    enabled: bool,
    smart_ps: u8,
    state: LpsState,
}

impl LpsController {
    pub const fn new() -> Self {
        Self {
            enabled: true,
            smart_ps: 2,
            state: LpsState::Active,
        }
    }

    pub fn configure(&mut self, enabled: bool, smart_ps: u8) {
        self.enabled = enabled;
        self.smart_ps = smart_ps;
    }

    pub fn state(&self) -> LpsState {
        self.state
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    /// Wake immediately if the firmware was told to enter LPS.
    pub fn on_traffic(&mut self, host: &RtlHost, h2c: &mut H2cMailbox) -> Result<(), i32> {
        if self.state == LpsState::Sleeping {
            self.leave(host, h2c)?;
        }
        Ok(())
    }

    pub fn enter(&mut self, host: &RtlHost, h2c: &mut H2cMailbox) -> Result<(), i32> {
        if !self.enabled || self.state == LpsState::Sleeping {
            return Ok(());
        }
        // mode=LPS(1), rlbm=0 (listen every beacon), smart_ps, awake_interval=1,
        // port_id=0, pwr_state=RTW_RF_OFF(0x0)
        h2c.send_set_pwr_mode(host, 1, 0, self.smart_ps, 1, 0, 0x00)?;
        self.state = LpsState::Sleeping;
        Ok(())
    }

    pub fn leave(&mut self, host: &RtlHost, h2c: &mut H2cMailbox) -> Result<(), i32> {
        if self.state == LpsState::Active {
            return Ok(());
        }
        // mode=ACTIVE(0), rlbm=0, smart_ps=0, awake_interval=1, port_id=0,
        // pwr_state=RTW_ALL_ON(0xc)
        let res = h2c.send_set_pwr_mode(host, 0, 0, 0, 1, 0, 0x0c);
        self.state = LpsState::Active;
        res
    }
}
