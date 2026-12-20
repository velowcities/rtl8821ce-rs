# rtl8821ce-rs

Out-of-tree Linux driver for Realtek RTL8821CE (`10ec:c821`). `no_std` Rust plus a
small C mac80211 shim. Built as a rewrite of Windows `rtwlane.sys` 2024.0.8.108
(NIC firmware v23.2.0), not a port of rtw88.

Tested on HP Laptop 15-dy2xxx (`103c:884d`, 1T1R BTG RFE 2), kernel 7.3.8, 2.4 GHz
HT20 AP (`Tenda_86CE18`).

## Latest A/B vs rtw88

Paired run, same AP, same window, default params.

| Metric | rtl8821ce-rs | rtw88 | Winner |
|---|---|---|---|
| Signal avg | -66 dBm | -73 dBm | rtl8821ce-rs (+7 dB) |
| Beacon avg | -66 dBm | -74 dBm | rtl8821ce-rs (+8 dB) |
| Last-frame signal | -69 dBm | -68 dBm | rtw88 (+1 dB) |
| TX rate | 72.2 Mbps MCS7 SGI | 26.0 Mbps MCS3 | rtl8821ce-rs (2.8x) |
| Expected throughput | 63.4 Mbps | 22.6 Mbps | rtl8821ce-rs (2.8x) |
| RX rate | 39.0 Mbps MCS4 | 52.0 Mbps MCS5 | rtw88 |
| Ping avg | 16.0 ms | 41.1 ms | rtl8821ce-rs |
| Ping max | 37.0 ms | 172.9 ms | rtl8821ce-rs |
| Ping mdev | 11.2 ms | 48.6 ms | rtl8821ce-rs |
| Download 1 MB | 532 KB/s | 153 KB/s | rtl8821ce-rs (3.5x) |
| Upload 1 MB | 137 KB/s | 82 KB/s | rtl8821ce-rs (1.7x) |
| RX drop misc | 2 | 3 | rtl8821ce-rs |
| TX failed | 0 | 0 | tie |

Other numbers from the same build: 99% of TX data frames aggregated as A-MPDU
(`agg=543/548`), quiet-window ping avg 2.08 ms / mdev 0.85 ms, 2 MB download up to
750 KB/s, 36 s soak 36/36 pings 0% loss, 7/7 unit tests, suspend/resume reconnects
in ~5 s.

## What it does

- Windows NIC firmware v23.2.0 loaded over IDDMA before MAC/PHY init.
- Windows low-latency LPS: enter with `rlbm=0`, leave on any TX/RX, re-enter after
  200 ms idle.
- IQK before connection via H2C.
- DIG and CCK PD per vendor/rtw88 algorithm, 8-sample RSSI EWMA, BSSID-gated RSSI
  outlier filter.
- Thermal TX power tracking (RF `0x42` meter, efuse swing tables, `0x0c94` +
  `0x0c1c`).
- TX A-MPDU via custom mac80211 `wake_tx_queue` + tasklet, H2C `WL_PHY_INFO` every
  2 s, hardware TX rate reported to mac80211.
- LPS on/off and suspend/resume tested.

## Known gaps

- Software scan only, no firmware H2C scan offload.
- Coex is WLAN-only, no runtime BT arbitration.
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
