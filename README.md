# rtl8821ce-rs

Out-of-tree Linux driver for Realtek RTL8821CE (`10ec:c821`). `no_std` Rust plus a
small C mac80211 shim. Built as a rewrite of Windows `rtwlane.sys` 2024.0.8.108
(NIC firmware v23.2.0), not a port of rtw88.

Tested on HP Laptop 15-dy2xxx (`103c:884d`, 1T1R BTG RFE 2), kernel 7.3.8, 2.4 GHz
HT20 AP.

## Latest A/B vs rtw88

Paired run, same AP, same window, default params.

| Metric | rtl8821ce-rs | rtw88 | Winner |
|---|---|---|---|
| Signal avg | -68 dBm | -70 dBm | rtl8821ce-rs (+2 dB) |
| Beacon avg | -68 dBm | -71 dBm | rtl8821ce-rs (+3 dB) |
| TX rate | 72.2 Mbps MCS7 SGI | 26.0 Mbps MCS3 | rtl8821ce-rs (2.8x) |
| Expected throughput | 63.4 Mbps | 22.6 Mbps | rtl8821ce-rs (2.8x) |
| RX rate | 52.0 Mbps MCS5 | 19.5 Mbps MCS2 | rtl8821ce-rs (2.7x) |
| Ping avg / max / mdev | 13.1 / 28.6 / 8.4 ms | 36.5 / 146.9 / 38.7 ms | rtl8821ce-rs (-64% / -80% / -78%) |
| Download 1 MB (3-run avg) | 742 KB/s | 513 KB/s | rtl8821ce-rs (1.45x) |
| Upload 500 KB | 225 KB/s | 171 KB/s | rtl8821ce-rs (1.3x) |
| RX drop misc | 4 to 7 | 6 to 11 | rtl8821ce-rs |
| TX failed | 0 | 0 | tie |

Bluetooth inquiry stress, same paired window:

| Metric | rtl8821ce-rs | rtw88 | Winner |
|---|---|---|---|
| Ping during BT scan | 22.0 ms avg | 39.5 ms avg | rtl8821ce-rs |
| Download during BT scan (400 KB) | 468 KB/s | 380 KB/s | rtl8821ce-rs |
| Ping after BT scan | 23.3 ms avg | 86.5 ms avg | rtl8821ce-rs |
| Download after BT scan (800 KB) | 840 KB/s | 459 KB/s | rtl8821ce-rs |
| BT devices found | 11 | 5 | rtl8821ce-rs |

4 parallel flows load test, same paired window:

| Metric | rtl8821ce-rs | rtw88 | Winner |
|---|---|---|---|
| Ping during 4 uploads | 17.8 ms avg / 31.2 max | 59.2 ms avg / 154.6 max | rtl8821ce-rs |
| 4 uploads wall time (4x400 KB) | 7.70 s | 10.08 s | rtl8821ce-rs |
| Ping during 4 downloads | 18.1 ms avg / 30.2 max | 43.4 ms avg / 103.2 max | rtl8821ce-rs |
| 4 downloads wall time (4x500 KB) | 2.49 s | 3.13 s | rtl8821ce-rs (1.26x) |

Other numbers from the same build: 99% of TX data frames aggregated as A-MPDU
(`agg=543/548`), 50 s soak 20/20 ping rounds 0% loss, downloads up to 892 KB/s,
suspend/resume reconnects in ~5 s, scan 10.9 s vs rtw88 11.5 s (10 BSS each), 8/8
unit tests.

## What it does

- Windows NIC firmware v23.2.0 loaded over IDDMA before MAC/PHY init.
- Windows low-latency LPS: enter with `rlbm=0`, leave on any TX/RX, re-enter after
  200 ms idle.
- IQK before connection via H2C.
- DIG and CCK PD per vendor/rtw88 algorithm, 8-sample RSSI EWMA, BSSID-gated RSSI
  outlier filter.
- Thermal TX power tracking (RF `0x42` meter, efuse swing tables, `0x0c94` +
  `0x0c1c`).
- WMM EDCA from AP `.conf_tx` (VO/VI/BE/BK registers match rtw88 live values), RCR
  TIM parser and more-data bits.
- BT coex runtime: scoreboard BT on/off, C2H BT info, HW PTA, WLAN-priority table
  when BT idle, shared TDMA when BT active or inquiring.
- TX A-MPDU via custom mac80211 `wake_tx_queue` + tasklet, H2C `WL_PHY_INFO` every
  2 s, hardware TX rate reported to mac80211.
- LPS on/off and suspend/resume tested.

## Known gaps

- Software scan only. The Windows v23.2.0 firmware header has feature word 0, so
  scan offload is not advertised by the firmware.
- BT coex covers on/off, activity classes and inquiry, not per-profile A2DP/HID/PAN
  tables.
- 5 GHz paths untested (no 5 GHz AP available).

## Build

Needs kernel headers, Rust nightly with `x86_64-unknown-none`, binutils.

```bash
cargo test --lib --release
make -j"$(nproc)" KVER="$(uname -r)"
objcopy --remove-section=.llvmbc --remove-section=.llvmcmd rtl8821ce_rs.ko
bash preflight.sh rtl8821ce_rs.ko
```

`preflight.sh` must print `preflight ok` before `insmod` (`CONFIG_X86_KERNEL_IBT`).

## Install

- Arch/Omarchy: `sudo bash ./install-omarchy.sh`
- DKMS: `sudo bash ./dkms-install.sh`

Params: `disable_msi`, `disable_lps`, `antdiv_mode`, `txpwr_boost`, `debug`,
`dump_regs`, `rx_debug`.

## License

GPL-2.0. `firmware/win_8821c_nic.bin` is Realtek Windows v23.2.0 firmware and is
required by `include_bytes!`.
