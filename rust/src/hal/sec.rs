//! RTL8821C Hardware Security CAM engine (WEP40 / WEP104 / TKIP / AES-CCMP).
//!
//! Mirrors `sec.c` / `sec.h` from upstream `rtw88` so data-plane encryption and
//! decryption execute in MAC silicon rather than burning host CPU.

use crate::hal::reg::REG_CR;
use crate::RtlHost;

const REG_SEC_CMD: u32 = 0x0670;
const REG_SEC_WRITE: u32 = 0x0674;
const REG_SEC_CONFIG: u32 = 0x0680;

const SEC_CMD_WRITE_ENABLE: u32 = 1 << 16;
const SEC_CMD_POLLING: u32 = 1 << 31;
const SEC_CAM_ENTRY_SHIFT: u32 = 3;

const SEC_TX_UNI_USE_DK: u16 = 1 << 0;
const SEC_RX_UNI_USE_DK: u16 = 1 << 1;
const SEC_TX_DEC_EN: u16 = 1 << 2;
const SEC_RX_DEC_EN: u16 = 1 << 3;
const SEC_TX_BC_USE_DK: u16 = 1 << 6;
const SEC_RX_BC_USE_DK: u16 = 1 << 7;
const SEC_ENGINE_EN: u16 = 1 << 9;

pub const MAX_SEC_CAM_NUM: usize = 32;
const DEFAULT_KEY_NUM: usize = 4;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HwKeyType {
    None = 0,
    Wep40 = 1,
    Tkip = 2,
    Aes = 4,
    Wep104 = 5,
}

#[derive(Debug)]
pub struct SecurityCam {
    used_mask: u32,
}

impl SecurityCam {
    pub const fn new() -> Self {
        Self { used_mask: 0 }
    }

    pub fn enable_engine(&self, host: &RtlHost) {
        let cr = host.read16(REG_CR) | SEC_ENGINE_EN;
        host.write16(REG_CR, cr);

        let cfg = host.read16(REG_SEC_CONFIG)
            | SEC_TX_DEC_EN
            | SEC_RX_DEC_EN
            | SEC_TX_UNI_USE_DK
            | SEC_RX_UNI_USE_DK
            | SEC_TX_BC_USE_DK
            | SEC_RX_BC_USE_DK;
        host.write16(REG_SEC_CONFIG, cfg);
    }

    pub fn alloc_cam(&mut self, pairwise: bool, key_idx: u8) -> Option<u8> {
        if !pairwise && (key_idx as usize) < DEFAULT_KEY_NUM {
            self.used_mask |= 1u32 << key_idx;
            return Some(key_idx);
        }
        let start = if pairwise { DEFAULT_KEY_NUM } else { 0 };
        for slot in start..MAX_SEC_CAM_NUM {
            if (self.used_mask & (1u32 << slot)) == 0 {
                self.used_mask |= 1u32 << slot;
                return Some(slot as u8);
            }
        }
        None
    }

    pub fn write_cam(
        &mut self,
        host: &RtlHost,
        cam_idx: u8,
        key_idx: u8,
        key_type: HwKeyType,
        pairwise: bool,
        mac_addr: &[u8; 6],
        key_bytes: &[u8],
    ) {
        if (cam_idx as usize) >= MAX_SEC_CAM_NUM {
            return;
        }
        self.used_mask |= 1u32 << cam_idx;

        let mut key_padded = [0u8; 16];
        let copy_len = key_bytes.len().min(16);
        key_padded[..copy_len].copy_from_slice(&key_bytes[..copy_len]);

        let group = u32::from(!pairwise);
        let write_cmd = SEC_CMD_WRITE_ENABLE | SEC_CMD_POLLING;
        let base_addr = (cam_idx as u32) << SEC_CAM_ENTRY_SHIFT;

        for i in (0..=7u32).rev() {
            let content = match i {
                0 => {
                    ((key_idx as u32) & 0x03)
                        | (((key_type as u32) & 0x07) << 2)
                        | (group << 6)
                        | (1 << 15) // valid
                        | ((mac_addr[0] as u32) << 16)
                        | ((mac_addr[1] as u32) << 24)
                }
                1 => u32::from_le_bytes([mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]]),
                6 | 7 => 0,
                _ => {
                    let j = ((i - 2) << 2) as usize;
                    u32::from_le_bytes([
                        key_padded[j],
                        key_padded[j + 1],
                        key_padded[j + 2],
                        key_padded[j + 3],
                    ])
                }
            };
            host.write32(REG_SEC_WRITE, content);
            host.write32(REG_SEC_CMD, write_cmd | (base_addr + i));
        }
    }

    pub fn clear_cam(&mut self, host: &RtlHost, cam_idx: u8) {
        if (cam_idx as usize) >= MAX_SEC_CAM_NUM {
            return;
        }
        self.used_mask &= !(1u32 << cam_idx);
        let base_addr = (cam_idx as u32) << SEC_CAM_ENTRY_SHIFT;
        host.write32(REG_SEC_WRITE, 0);
        host.write32(REG_SEC_CMD, SEC_CMD_WRITE_ENABLE | SEC_CMD_POLLING | base_addr);
    }

    pub fn clear_all(&mut self, host: &RtlHost) {
        self.used_mask = 0;
        host.write32(REG_SEC_CMD, SEC_CMD_POLLING | (1 << 30)); // RTW_SEC_CMD_CLEAR
    }
}
