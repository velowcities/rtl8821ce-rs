#!/usr/bin/env bash
# Revert to the in-kernel rtw88_8821ce driver.
set -uo pipefail
if [ "$(id -u)" -ne 0 ]; then
  echo "run with sudo: sudo bash $0" >&2
  exit 1
fi
rmmod rtl8821ce_rs 2>/dev/null || true
modprobe rtw88_8821ce 2>/dev/null || true
sleep 2
ip -br link
dmesg | tail -10
