#!/usr/bin/env bash
# Atomic, self-restoring test cycle for rtl8821ce_rs.
# Guarantees the adapter goes back to rtw88_8821ce (and wlo1 reconnects):
#   - on normal exit (trap)
#   - if this script is killed/hangs (detached 60s dead-man timer)
#!/usr/bin/env bash
set -uo pipefail
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KMOD="$SRC_DIR/rtl8821ce_rs.ko"
BDF="0000:01:00.0"
FLAG="/tmp/rtl_safe_restore.flag.$$"
LOG="$SRC_DIR/last-cycle.log"
: > "$LOG" 2>/dev/null || true
exec > >(tee -a "$LOG") 2>&1

rm -f "$FLAG"

# Detached dead-man: if FLAG is not created within 60 s, force rtw88 back.
setsid bash -c '
  for i in $(seq 1 240); do
    sleep 1
    [ -e "$1" ] && exit 0
  done
  timeout 20 rmmod rtl8821ce_rs 2>/dev/null
  timeout 20 modprobe rtw88_8821ce 2>/dev/null
  sleep 3
  iw dev wlo1 link 2>/dev/null | grep -q "^Connected" || timeout 25 nmcli -w 20 device connect wlo1 >/dev/null 2>&1
  iw dev wlo1 link 2>/dev/null | grep -q "^Connected" || timeout 30 nmcli -w 25 connection up Tenda_86CE18 >/dev/null 2>&1
  chmod 644 "$2" 2>/dev/null
' _ "$FLAG" "$LOG" </dev/null >/dev/null 2>&1 &
DEADMAN=$!

restore() {
  echo "=== [safe] restoring rtw88_8821ce"
  touch "$FLAG"
  timeout 20 rmmod rtl8821ce_rs 2>/dev/null
  timeout 20 modprobe rtw88_8821ce 2>/dev/null
  sleep 3
  echo "driver: $(basename "$(readlink -f /sys/bus/pci/devices/$BDF/driver 2>/dev/null)")"
  if ! iw dev wlo1 link 2>/dev/null | grep -q '^Connected'; then
    echo "reconnecting wlo1 via nmcli..."
    timeout 25 nmcli -w 25 device connect wlo1 >/dev/null 2>&1
    iw dev wlo1 link 2>/dev/null | grep -q '^Connected' || timeout 30 nmcli -w 25 connection up Tenda_86CE18 >/dev/null 2>&1
    sleep 2
  fi
  iw dev wlo1 link 2>/dev/null | head -3
  ip route | head -2
  chmod 644 "$LOG" 2>/dev/null || true
}
trap restore EXIT

echo "=== [safe] pre-state: $(basename "$(readlink -f /sys/bus/pci/devices/$BDF/driver 2>/dev/null)")"
if lsmod | grep -q '^rtl8821ce_rs '; then rmmod rtl8821ce_rs; fi
rmmod rtw88_8821ce 2>/dev/null

echo "=== [safe] loading rtl8821ce_rs ${DRV_PARAMS:-}"
bash "$SRC_DIR/preflight.sh" "$KMOD" || { echo "preflight refused load"; exit 1; }
if ! insmod "$KMOD" ${DRV_PARAMS:-}; then echo "insmod failed"; exit 1; fi
echo "params: disable_lps=$(cat /sys/module/rtl8821ce_rs/parameters/disable_lps 2>/dev/null) dump_regs=$(cat /sys/module/rtl8821ce_rs/parameters/dump_regs 2>/dev/null) antdiv_mode=$(cat /sys/module/rtl8821ce_rs/parameters/antdiv_mode 2>/dev/null) txpwr_boost=$(cat /sys/module/rtl8821ce_rs/parameters/txpwr_boost 2>/dev/null)"
sleep 3
ip link set wlo1 up 2>/dev/null
sleep 1

if [ "$#" -gt 0 ]; then
  echo "=== [safe] custom test: $*"
  "$@"
else
echo "=== [safe] scan"
for i in 1 2 3 4 5; do
  timeout 12 iw dev wlo1 scan > /tmp/scan.out 2>/tmp/scan.err && break
  sleep 3
done
echo "scan lines: $(wc -l < /tmp/scan.out) err: $(head -c 160 /tmp/scan.err)"
grep -E '^BSS|SSID:|signal:' /tmp/scan.out | head -12
echo "--- cached scan dump ---"
iw dev wlo1 scan dump 2>/dev/null | grep -E '^BSS|SSID:' | head -6
echo "--- nmcli list ---"
nmcli -t -f SSID,SIGNAL dev wifi list ifname wlo1 2>/dev/null | head -6
fi
sleep 1

echo "=== [safe] dbg txdesc"
dmesg | grep -E 'dbg txdesc' | tail -4
echo "=== [safe] dbg idx"
dmesg | grep -E 'dbg idx' | tail -3
echo "=== [safe] dbg rx"
dmesg | grep -E 'dbg rx:' | tail -3
echo "=== [safe] dbg bb"
dmesg | grep -E 'dbg bb:' | tail -3
echo "=== [safe] dbg summary"
dmesg | grep -E 'dbg: tx=' | tail -3
echo "=== [safe] probe/start log"
dmesg | grep -E 'rtl8821ce-rs:' | grep -v dbg | tail -12
echo "=== [safe] stats: tx=$(cat /sys/class/net/wlo1/statistics/tx_packets 2>/dev/null) rx=$(cat /sys/class/net/wlo1/statistics/rx_packets 2>/dev/null)"; echo "=== [safe] dbg rx tail"; dmesg | grep -E "dbg rx:" | tail -2
