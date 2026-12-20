#!/usr/bin/env bash
# Build and install rtl8821ce-rs on Arch / Omarchy Linux (kernel 6.x / 7.x).
#
#   sudo bash ./install-omarchy.sh
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "run as root: sudo $0" >&2
  exit 1
fi

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KVER="$(uname -r)"
MODDIR="/lib/modules/$KVER/kernel/drivers/net/wireless"

echo "==> repo:   $REPO"
echo "==> kernel: $KVER"

if command -v rustup >/dev/null 2>&1; then
  rustup target add x86_64-unknown-none || true
fi

if [[ ! -d "/lib/modules/$KVER/build" ]]; then
  echo "!! /lib/modules/$KVER/build missing - install linux-headers first" >&2
  exit 1
fi

cat > /etc/modprobe.d/blacklist-rtl8821ce-others.conf <<'EOF'
blacklist rtw88_8821ce
blacklist 8821ce
EOF

make -C "$REPO" clean
make -C "$REPO" -j"$(nproc)" KVER="$KVER"
install -D -m 644 "$REPO/rtl8821ce_rs.ko" "$MODDIR/rtl8821ce_rs.ko"
depmod -a "$KVER"

for mod in rtw88_8821ce 8821ce rtl8821ce_rs; do
  if lsmod | awk -v m="$mod" '$1 == m { found=1 } END { exit !found }'; then
    modprobe -r "$mod"
  fi
done
modprobe rtl8821ce_rs

echo "==> done. Check: dmesg | grep -i rtl8821ce_rs"
