#!/usr/bin/env bash
# Load the rtl8821ce-rs test module once, safely, with automatic revert.
# Usage: sudo bash test-load.sh [path/to/rtl8821ce_rs.ko] [modparam=value ...]
set -uo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KMOD="${1:-$SRC_DIR/rtl8821ce_rs.ko}"
shift || true
PARAMS=("$@")

KREL="$(uname -r)"
info() { printf '\n=== %s\n' "$*"; }
fail() { printf '\n!!! %s\n' "$*" >&2; }

if [ "$(id -u)" -ne 0 ]; then
  fail "run with sudo: sudo bash $0"
  exit 1
fi
if [ ! -f "$KMOD" ]; then
  fail "module not found: $KMOD"
  exit 1
fi

info "module: $KMOD"
modinfo -F vermagic "$KMOD"
if [ "$(modinfo -F vermagic "$KMOD" | awk '{print $1}')" != "$KREL" ]; then
  fail "vermagic mismatch with running kernel $KREL"
  exit 1
fi

info "current default route (must stay on USB tether)"
ip route show default

# 1. Safety net: crash reboots instead of hanging forever.
OLD_PANIC="$(sysctl -n kernel.panic)"
OLD_OOPS="$(sysctl -n kernel.panic_on_oops)"
sysctl -q -w kernel.panic=20 kernel.panic_on_oops=1
echo "panic timeout set to 20s (was $OLD_PANIC), panic_on_oops=1 (was $OLD_OOPS)"

# 2. Keep the interface name we are about to create from being touched by NM
#    during bring-up; it will be managed normally afterwards.
NM_ONLINE=0
if command -v nmcli >/dev/null && nmcli -t -f RUNNING general 2>/dev/null | grep -q running; then
  NM_ONLINE=1
fi

restore_rtw88() {
  info "reverting to rtw88_8821ce"
  rmmod rtl8821ce_rs 2>/dev/null || true
  modprobe rtw88_8821ce 2>/dev/null || true
  sleep 2
  ip -br link | grep -E 'wlo1|wlan0' || true
  dmesg | tail -15
}

# 3. Release the PCI device from any currently bound driver.
if lsmod | grep -q '^rtl8821ce_rs '; then
  info "unloading stale rtl8821ce_rs"
  rmmod rtl8821ce_rs || { fail "could not unload stale rtl8821ce_rs"; exit 1; }
fi
if lsmod | grep -q '^rtw88_8821ce '; then
  info "unloading rtw88_8821ce (core modules stay loaded)"
  if ! rmmod rtw88_8821ce; then
    fail "could not unload rtw88_8821ce"
    exit 1
  fi
fi

# 4. Load ours from the build tree (not installed to /lib/modules, so a reboot
#    always returns to rtw88 automatically).
info "loading rtl8821ce_rs ${PARAMS[*]:-}"
if ! insmod "$KMOD" "${PARAMS[@]}"; then
  fail "insmod failed"
  dmesg | tail -40
  restore_rtw88
  exit 1
fi
sleep 3

# 5. Report.
info "driver messages"
dmesg | grep -iE 'rtl8821ce_rs|rtl8821ce-rs' | tail -30

info "interfaces"
ip -br link
iw dev 2>/dev/null || true

# Find the netdev bound to our PCI device by driver, not by interface name
# (mac80211 keeps the same wlo1 name as rtw88 did).
PCI_BDF="0000:$(lspci -Dnn | awk '/\[10ec:c821\]|\[10ec:b821\]/{print $1}' | head -1 | cut -d: -f2-)"
NEWIF="$(for n in /sys/bus/pci/devices/$PCI_BDF/net/*; do [ -e "$n" ] && basename "$n"; done | head -1)"
if [ -z "$NEWIF" ]; then
  fail "no wireless interface bound to $PCI_BDF"
  restore_rtw88
  exit 1
fi
DRV="$(basename "$(readlink -f /sys/bus/pci/devices/$PCI_BDF/driver 2>/dev/null)")"
if [ "$DRV" != "rtl8821ce_rs" ]; then
  fail "interface $NEWIF is bound to $DRV, not rtl8821ce_rs"
  restore_rtw88
  exit 1
fi

info "RESULT: $NEWIF is provided by rtl8821ce_rs"
echo "Connect in the desktop Wi-Fi menu (or: nmcli device wifi list ifname $NEWIF)"
echo "Revert any time with: sudo bash $SRC_DIR/test-revert.sh"
echo "Signal/throughput after connecting: iw dev $NEWIF link ; cat /proc/net/wireless"

# 6. Safety: always hand the adapter back to the in-kernel rtw88 driver before
#    returning, unless KEEP_LOADED=1 was explicitly requested (e.g. a manual
#    interactive session where the tether is known-stable).
if [ "${KEEP_LOADED:-0}" != "1" ]; then
  info "auto-revert: returning $PCI_BDF to rtw88_8821ce"
  rmmod rtl8821ce_rs 2>/dev/null || true
  modprobe rtw88_8821ce 2>/dev/null || true
  sleep 2
  echo "driver now: $(basename "$(readlink -f /sys/bus/pci/devices/$PCI_BDF/driver 2>/dev/null)")"
  ip -br link | grep -E 'wlo1|wlan' || true
  dmesg | grep -iE 'rtw88_8821ce' | tail -3
fi
