#!/usr/bin/env bash
# Run one test cycle on rtl8821ce_rs and ALWAYS restore rtw88_8821ce before exit.
# Usage: sudo bash test-cycle.sh <test-command...>
set -uo pipefail
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TEST_CMD=("$@")
[ ${#TEST_CMD[@]} -eq 0 ] && TEST_CMD=(true)

PCI_BDF="0000:$(lspci -Dnn | awk '/\[10ec:c821\]|\[10ec:b821\]/{print $1}' | head -1 | cut -d: -f2-)"

revert() {
  echo "=== [cycle] restoring rtw88_8821ce"
  rmmod rtl8821ce_rs 2>/dev/null || true
  modprobe rtw88_8821ce 2>/dev/null || true
  sleep 2
  echo "driver: $(basename "$(readlink -f /sys/bus/pci/devices/$PCI_BDF/driver 2>/dev/null)")"
  ip -br link | grep -E 'wlo|wlan' || true
}
trap revert EXIT

echo "=== [cycle] loading rtl8821ce_rs"
KEEP_LOADED=1 bash "$SRC_DIR/test-load.sh" >/tmp/load.out 2>&1
rc=$?
if [ $rc -ne 0 ]; then
  echo "load failed rc=$rc"
  grep -E '!!!|probe with driver|rtl8821ce-rs:' /tmp/load.out | tail -15
  exit 1
fi
grep -E 'RESULT|start complete' /tmp/load.out | tail -3

echo "=== [cycle] running test: ${TEST_CMD[*]}"
"${TEST_CMD[@]}" 2>&1 | tail -60
echo "=== [cycle] recent kernel driver logs"
dmesg | grep -E 'rtl8821ce-rs|rtl8821ce_rs 0000|dbg' | tail -40
echo "=== [cycle] test done; reverting"
