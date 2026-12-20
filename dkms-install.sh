#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "run as root: sudo $0" >&2
  exit 1
fi

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VER="0.2.0"
SRC="/usr/src/rtl8821ce-rs-$VER"

mkdir -p "$SRC"
cp -a "$REPO/Cargo.toml" "$REPO/Cargo.lock" "$REPO/Kbuild" "$REPO/Makefile" "$REPO/dkms.conf" \
      "$REPO/firmware" "$REPO/rust" "$REPO/shim" "$SRC/"

dkms remove -m rtl8821ce-rs -v "$VER" --all >/dev/null 2>&1 || true
dkms add -m rtl8821ce-rs -v "$VER"
dkms build -m rtl8821ce-rs -v "$VER"
dkms install -m rtl8821ce-rs -v "$VER" --force
echo "DKMS installed rtl8821ce-rs/$VER"
