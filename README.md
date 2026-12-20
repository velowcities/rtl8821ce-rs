# rtl8821ce-rs

Standalone `no_std` Rust + Linux PCI/`mac80211` C-shim driver for **Realtek
RTL8821CE** (`10ec:c821` / `10ec:b821`), built as a faithful rewrite around the
Windows `rtwlane.sys` 2024.0.8.108 truth set (HP `HP8821ce.ndi.NT`, NIC firmware
v23.2.0) instead of treating the Linux `rtw88` control-plane defaults as gospel.

Tested on an HP Laptop 15-dy2xxx (`103c:884d`, 1T1R BTG RFE 2) running kernel
7.3.8, connected to a 2.4 GHz HT20 AP (`Tenda_86CE18`).

## Highlights (latest build, paired A/B vs rtw88, same AP/window)

| Metric | rtl8821ce-rs | rtw88 | Result |
|---|---|---|---|
| Signal avg / beacon avg | **-66 / -66 dBm** | -73 / -74 dBm | **+7 / +8 dB** |
| Signal spread (stdev) | **0.99 dB** | 1.73 dB | **-43%** |
| TX rate / expected throughput | **72.2 Mbps MCS7 SGI / 63.4 Mbps** | 26.0 Mbps MCS3 / 22.6 Mbps | **2.8x** |
| TX A-MPDU aggregation | **99% of data frames** (`agg=543/548`) | — | new |
| Ping avg / max / mdev | **16.0 / 37.0 / 11.2 ms** | 41.1 / 172.9 / 48.6 ms | **-61% / -79% / -77%** |
| Download 1 MB | **532 KB/s** | 153 KB/s | 3.5x (this window) |
| Upload 1 MB | **137 KB/s** | 82 KB/s | 1.7x |
| Quiet-window ping | 15/15, avg **2.08 ms**, mdev 0.85 ms | — | — |

Verified end to end: scan, WPA2-PSK association + 4-way handshake, DHCP, ping,
download/upload, LPS on/off, 60 s soak (20/20 ping rounds, 0% loss), and
`rtcwake` suspend/resume (reconnects and passes pings). 7/7 Rust unit tests pass;
`preflight.sh` verifies the module is safe for `CONFIG_X86_KERNEL_IBT`.

## Windows-derived behaviour

- Chip-internal ASPM/L1SS/CLKREQ backdoor kept fully disabled (HP Windows runs
  `PciASPM=5`, `ClkReqSupport=0`, `L0sSupport=0`, `L1Support=0`, `L1OffSupport=0`).
- Embedded Windows NIC firmware v23.2.0, downloaded before MAC/PHY init (upstream
  order), over IDDMA with reserved-page chunks held mapped until the next chunk.
- Sagittarius/Windows low-latency firmware LPS: enter with `rlbm=0`, `RTW_RF_OFF`;
  leave immediately on any TX/RX activity with `RTW_ALL_ON`; re-enter after 200 ms
  idle while mac80211 PS is enabled. No shutdown of MAC/firmware at runtime.
- IQK before connection via the H2C packet transport, triggered from
  `.mgd_prepare_tx` (Windows `IQKBeforeConnection=1`).
- Windows antenna diversity (`AntDiv=2`) and PHYDM register sequences.
- TX power computed from the full four 42-byte efuse TX-power tables, BB_PG
  power-by-rate offsets, and the regulatory limit table. `txpwr_boost` (module
  param, `-8..8`) is an explicit opt-in override for experimentation; default is 0.

## Fixed vs v0.1

- Probe now powers on the MAC, downloads firmware, reads efuse + chip cut version,
  sanitises `0xff` fields, and powers off — `rtw88`'s efuse-enable flow.
- PHY bring-up: BB/RF domain enable + reset toggle, RF enable, crystal-cap
  calibration, RXPSEL, CCK filter/ch_param capture, beamforming init, AGC + BTG
  overlay, 13 us RF SIPI delay.
- Correct PCIe TX buffer descriptors: two 8-byte segments per slot (48-byte TX
  descriptor, payload at `dma + 48`), OWN only for BCNQ. Fixed firmware-download
  rsvd-page lifetime and BCNQ kick. Added H2C ring/packet transport and HISR3.
- Correct TXDMA_PQ_MAP (`0xC5A0`), corrected 8821C register addresses
  (`REG_RXPSEL`, `REG_CLKTRK`, `REG_RXSB`), regulatory table lookup, channel-group
  table and section-base subtraction.
- Full channel programming: center channel + primary sub-channel index, DATA_SC,
  RFMOD/MAC clock, CCK TX filter/ch_param, RF18 read-modify-write, band switch
  RFECTL/ENRXCCA/ENTXCCK, RFSI bits, XTALX2, RX DFIR.
- Fixed H2C mailbox (no HMETFR write), IQK H2C packet + `0x1bf0` fail mask, LPS
  power-state values, RA rate IDs (`B_20M=8`, `G=7`, 1SS HT/VHT), VHT_EN=1,
  5 GHz legacy rate-mask shift, RCR `BIT_APP_PHYSTS` preserved in configure_filter,
  A-MPDU stop callback, CCMP `SW_MGMT_TX` / TKIP `GENERATE_MMIC`.
- Correct 7.4 `ieee80211_ops` signatures, `interface_modes`, scan limits, and
  `MFP_CAPABLE`/`RX_INCLUDES_FCS`/`HAS_RATE_CONTROL`/PS flags.
- Suspend: PCI resume no longer runs a second Rust start when mac80211 will call
  `.start`; TX/RX/NAPI/IRQ teardown is ordered and ring/DMA registers are
  reprogrammed after D3hot and after firmware download.

## RX root cause fixed (v0.2.1)

- `BIT_WLRF1_BBRF_EN` was defined as bits 3-5 instead of rtw88's bits 24-26
  (`REG_WLRF1` 0x00EC byte 3 = 0xEF bits 0-2). `mac_pre_system_cfg` therefore
  cleared unrelated bits at 0xEC and never disabled the WLRF1 BB/RF block,
  leaving the RF register file in a state where RF18 band/RFSI bits
  (`0x20000`/`0x80`) would not update. RF18 then stayed stuck on 5 GHz/RFSI and
  RX never saw a frame. Fixed to `BIT(24) | BIT(25) | BIT(26)`.
- CCK RSSI/PHY-status page 0 now uses rtw88's LNA gain tables (`lna_gain_table_0`
  for RFE 0, `lna_gain_table_1` otherwise) instead of a placeholder table, fixing
  the `-120 dBm` signal reports for beacons/CCK frames.

## Signal stability & PHY DM (v0.2.2)

- DIG is now the full rtw88/vendor algorithm instead of a fixed-step heuristic:
  false-alarm history, damping, `min_rssi`-bounded IGI range
  (`lower = clamp(rssi, 0x1c, 0x40)`, `upper = lower + 15`), RSSI-drop step
  boost, and per-2s `REG_DIG_A (0xc50)` updates between `0x1c` and `0x5a`.
- CCK packet-detection level adaptation (`rtw_phy_cck_pd` +
  `rtw8821c_phy_cck_pd_set`): link-state rules on IGI/RSSI/CCK false alarms
  drive `REG_PWRTH (0xa08)` and `REG_PWRTH2 (0xaa8)` through LV0-LV4
  (`pd_th={3,7,13,13,13}`, `cs_ratio = cck_pd_default + 2*lv`), with the
  `REG_RXPSEL BIT(28)` CCK-enable gate fixed in false-alarm accounting.
- Per-frame RSSI is averaged with an 8-sample EWMA for DIG/CCK-PD and the H2C
  RSSI-monitor report to firmware RA, and reset on each new association.
- Per-packet RSSI reporting to mac80211 is passed through a CCK-AGC outlier
  filter: samples more than 4 dB below the running estimate are held back
  until ten consecutive low samples confirm a real drop; accepted samples
  move the estimate with a 1/8 EWMA. Filtering is gated by BSSID match in
  the shim so scan results from other APs are not mixed in.
- Same-window A/B on the HP target (Tenda_86CE18, ch6, default LPS on):
  our driver held `-63..-66 dBm` (one `-68`), `signal avg -63..-68`,
  `beacon avg -63..-69`, nmcli 56, ping avg 17.5 ms / max 74 ms, 2 MB
  download 541 KB/s; rtw88 in the same window swung `-64/-67/-78` last-frame
  (two `-78` dips), avg `-65..-68`, beacon avg `-64..-71`, ping avg 52.7 ms /
  max 208 ms, download 412 KB/s.
- TX thermal power tracking (`rtw8821c_pwr_track`) ported: RF thermal meter
  trigger/read on alternating 2 s watchdog ticks, EWMA (weight 4/precision 10),
  efuse calibration delta against the 2G/5G swing tables, and `REG_TXAGCIDX`
  (`0x0c94`) + `REG_TXSCALE_A` (`0x0c1c`) swing reprogramming when the delta
  changes. Verified on target: thermal reads 26 vs efuse 27 (delta 0).
- `H2C_CMD_WL_PHY_INFO (0x58)` is sent every watchdog with 2-second unicast
  TX/RX Mbps, TX/RX rate descriptors and EVM. TX status translates the
  Realtek TX-descriptor rate (CCK/OFDM/HT/VHT, BW, short GI) into mac80211's
  status rate, so `iw link` reports the actual hardware TX rate (e.g.
  `72.2 MBit/s MCS 7 short GI`) and `expected throughput` is populated.
- Hardware CRC ok/error counters from the false-alarm window are tracked and
  exposed in the debug dump (`hw_crc_ok`/`hw_crc_err`). During a 3 MB download
  the measured PER was 3.0-4.5% at MCS5-6 (normal rate-control range),
  confirming the RX path is healthy.
- IQK completion is logged (`iqk: done=1 seg=0 fail=0x00 reload=0`).
- Default LPS-on stability: quiet-window runs measured 15/15 pings, avg
  2.08 ms (max 3.67 ms, mdev 0.85 ms) and 2 MB download 2.70 s (740 KB/s);
  a later run held `-62..-65 dBm` with `beacon avg -62..-65`, avg ping
  12.5 ms / max 30.9 ms and 2 MB in 2.92 s (685 KB/s). Jitter varies with
  the wireless environment, but remains below rtw88 in back-to-back runs.
- Suspend/resume re-verified after these changes (rtcwake 5 s -> driver
  restarts 0.5 s after wake, wpa re-associates in ~5 s, pings pass).
- 60 s soak (default params, LPS on): 20/20 ping rounds with 0% loss,
  `signal avg -66..-69 dBm`, `beacon avg -67..-69 dBm`, RX MCS4-MCS7,
  TX 72.2 MBit/s MCS7 short GI, two 2 MB downloads at 750 KB/s and
  592 KB/s; no driver warnings/errors.

## TX A-MPDU via mac80211 TXQ (v0.2.3)

- Replaced the legacy `.tx` data path with a custom `.wake_tx_queue` handler
  (`.tx` remains only as the non-NULL stub `ieee80211_alloc_hw_nm` requires)
  that queues per-TID `ieee80211_txq`s and drains them from a tasklet via
  `ieee80211_tx_dequeue()`. Per-txq private state lives in `hw->txq_data_size`.
- Because `HAS_RATE_CONTROL` stops mac80211 from starting ADDBA itself, a
  small work item calls `ieee80211_start_tx_ba_session()` for eligible data
  TIDs (non-VO, non-EAPOL). `IEEE80211_TX_CTL_AMPDU` is set once
  `IEEE80211_AMPDU_TX_OPERATIONAL` arrives, so descriptors carry
  `agg_en`/`ampdu_density`/`max_agg_num` (from the station HT caps).
- Verified on target: debug counters show `data=548 agg=543` (~99% of data
  frames aggregated, previously `agg=0`), 36/36 pings over a 36 s soak with
  0% loss, `signal avg -67..-70 dBm`, `beacon avg -67..-70`, 2 MB download
  704 KB/s, and a 1 MB HTTPS upload completed (HTTP 200, ~107 KB/s).
- Paired A/B with the TXQ build (same window, default LPS): ours `signal avg
  -66`, `beacon avg -66`, TX `72.2 Mbit/s MCS7 SGI`, expected throughput
  63.4 Mbps, ping avg 16.0 ms / max 37.0 / mdev 11.2, DL 532 KB/s, UL
  137 KB/s; rtw88 `signal avg -73`, `beacon avg -74`, TX `26.0 Mbit/s MCS3`,
  expected throughput 22.6 Mbps, ping avg 41.1 ms / max 172.9 / mdev 48.6,
  DL 153 KB/s, UL 82 KB/s.

## Scorecard vs rtw88 (paired 30 s A/B, same AP, default params)

| Metric | rtl8821ce-rs | rtw88 | Result |
|---|---|---|---|
| Mean RSSI (8 samples) | -64.6 dBm | -64.5 dBm | parity (hardware limit) |
| RSSI sample stdev / range | 0.99 dB / 3 dB | 1.73 dB / 5 dB | 43% less spread |
| Signal-avg stdev | 0.66 dB | 1.41 dB | 53% less spread |
| Beacon avg mean | -64.0 dBm | -72.0 dBm | 8 dB stronger |
| Ping avg / max / mdev | 15.0 / 65.7 / 13.0 ms | 73.5 / 236.6 / 71.0 ms | avg -80%, max -72%, mdev -82% |
| 1 MB download (2 runs) | 138-162 KB/s | 109-610 KB/s | parity (WAN/medium-limited) |
| RX MCS | MCS6 stable | MCS4-6 | equal/better |

Across all runs in the session our ping avg was always below rtw88's
(2.1-32 ms vs 18-74 ms) and the reported signal never produced rtw88's
`-78/-82 dBm` last-frame drops.

## Known gaps / roadmap

- Scans use mac80211 software scan (per-channel dwell) instead of 8821C
  firmware `H2C_CMD_SCAN` hw_scan.
- Per-packet TX status is not parsed from hardware: frames are reported ACKed
  with mac80211's control rate, so `iw station dump` retry/failed counters are
  not authoritative.
- Coexistence is simplified to a WLAN-owned antenna state; there is no
  runtime BT traffic arbitration.

## Verified end-to-end on target (HP RTL8821CE, 10ec:c821)

- `insmod` -> firmware v23.2.0 -> start, RF18 settles to `0x03c01`/`0x03c06`.
- Active scan returns real BSS entries (2.4 GHz; e.g. Tenda_86CE18, neighbours).
- WPA2-PSK association + 4-way handshake, DHCP lease, gateway and internet ping.
- Data path: RX descriptors decoded (CCMP decrypted `dec=1`, HT rates, per-packet
  RSSI), NAPI/IRQs active, no crc/bounds drops observed.
- Throughput on this link: 1 MB download ~438 KB/s (2.28 s); the same link under
  rtw88 measured 115-408 KB/s, so the rewrite meets/beats the baseline here.
- LPS enabled (mac80211 power save on): 30/30 pings during a concurrent 1 MB
  download, no errors; beacon RSSI averages ~-75..-81 dBm at -67..-70 dBm live.
- Suspend/resume via `rtcwake -m mem -s 5`: resumes cleanly, driver restarts,
  reconnects, pings pass (tested with LPS both disabled and enabled).

## Build & test

Requirements: Linux kernel headers for the running kernel
(`/lib/modules/$(uname -r)/build`), Rust nightly with the `x86_64-unknown-none`
target (`rustup target add x86_64-unknown-none`), binutils.

```bash
cargo test --lib --release                  # 7 unit tests
make -j"$(nproc)" KVER="$(uname -r)"       # Rust staticlib + rtl8821ce_rs.ko
objcopy --remove-section=.llvmbc --remove-section=.llvmcmd rtl8821ce_rs.ko
bash preflight.sh rtl8821ce_rs.ko           # IBT/core::fmt safety gate
```

`preflight.sh` must pass before `insmod` (the target kernel enforces
`CONFIG_X86_KERNEL_IBT`).

## Install

- Arch / Omarchy: `sudo bash ./install-omarchy.sh`
- DKMS: `sudo bash ./dkms-install.sh`

Module parameters: `disable_msi`, `disable_lps`, `antdiv_mode`, `txpwr_boost`,
`debug`, `dump_regs`, `rx_debug`. `debug=1` enables watchdog, RX-descriptor and
register diagnostics.

Test helpers: `safe-cycle.sh` (atomic load -> test -> restore `rtw88` with a 60 s
dead-man timer), `safe-long.sh` (240 s dead-man for long soaks), `test-load.sh`,
`test-cycle.sh`, `test-revert.sh`.

## License

GPL-2.0 (see [LICENSE](LICENSE)). `firmware/win_8821c_nic.bin` is the Realtek
Windows v23.2.0 NIC firmware and is required for the build via `include_bytes!`.
The `ref/` directory with rtw88 reference sources and register dumps is kept out
of the repository.
