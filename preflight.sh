#!/usr/bin/env bash
# Preflight gate for rtl8821ce_rs.ko.
#
# The kernel is built with CONFIG_X86_KERNEL_IBT=y. Rust code is compiled
# without endbr64, so ANY indirect call/branch into Rust code (trait-object
# vtables, fn pointers into Rust, jump tables) triggers a control-protection
# fault (#CP) -> "Missing ENDBR" -> kernel BUG inside insmod, which wedges the
# PCI device lock and kills the machine's only network link.
#
# This script refuses to load a module that still reaches core::fmt's
# trait-object machinery from crate code.
set -euo pipefail
KMOD="${1:-$(dirname "$0")/rtl8821ce_rs.ko}"
DIS="$(mktemp /tmp/rtl_preflight.XXXXXX.dis)"
trap 'rm -f "$DIS"' EXIT

if [ ! -f "$KMOD" ]; then echo "PREFLIGHT FAIL: missing $KMOD"; exit 1; fi

if nm "$KMOD" 2>/dev/null | grep -q 'LogWriter'; then
  echo "PREFLIGHT FAIL: LogWriter (fmt trait object) symbol present"
  exit 1
fi

objdump -dr "$KMOD" > "$DIS" 2>/dev/null

python3 - "$DIS" <<'EOF'
import re, sys

cur = ''
bad = []
for line in open(sys.argv[1], errors='replace'):
    m = re.match(r'^[0-9a-f]+ <(.+)>:', line)
    if m:
        cur = m.group(1)
        continue
    if 'R_X86' in line and '4core3fmt' in line:
        if '12rtl8821ce_rs' in cur or cur.startswith('rtl8821ce_rs'):
            bad.append((cur, line.strip()))
if bad:
    print("PREFLIGHT FAIL: core::fmt reloc from crate function (IBT hazard):")
    for c, l in bad[:5]:
        print("  ", c[:120], "|", l[:120])
    sys.exit(1)
print("preflight ok")
EOF
