#!/usr/bin/env python3
"""Generate Rust RTL8821C hardware tables from rtw8821c_table.c and stage Windows v23.2.0 FW blobs."""
import os
import re
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TABLE_C = os.path.join(ROOT, "ref", "linux-rtw88", "drivers", "net", "wireless", "realtek", "rtw88", "rtw8821c_table.c")
OUT_RS = os.path.join(ROOT, "rust", "src", "phy", "tables_8821c.rs")

WIN_FW_DIR = r"C:\Users\Admin\Downloads\rtl8821ce-master\win-re\out\fw"
DST_FW_DIR = os.path.join(ROOT, "firmware")


def parse_u32_array(src: str, name: str):
    m = re.search(rf"static const u32 {name}\[\] = \{{(.*?)\n\}};", src, re.S)
    if not m:
        raise RuntimeError(f"missing array {name}")
    vals = [int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", m.group(1))]
    return vals


def parse_bb_pg(src: str, name: str):
    m = re.search(rf"static const struct rtw_phy_pg_cfg_pair {name}\[\] = \{{(.*?)\n\}};", src, re.S)
    if not m:
        raise RuntimeError(f"missing array {name}")
    rows = []
    for line in m.group(1).splitlines():
        nums = re.findall(r"0x[0-9a-fA-F]+|\d+", line)
        if len(nums) == 6:
            rows.append(tuple(int(n, 0) for n in nums))
    return rows


def parse_txpwr_lmt(src: str, name: str):
    m = re.search(rf"static const struct rtw_txpwr_lmt_cfg_pair {name}\[\] = \{{(.*?)\n\}};", src, re.S)
    if not m:
        raise RuntimeError(f"missing array {name}")
    rows = []
    for line in m.group(1).splitlines():
        nums = re.findall(r"-?\d+", line)
        if len(nums) == 6:
            rows.append(tuple(int(n) for n in nums))
    return rows


def format_u32_slice(name: str, vals):
    lines = [f"pub static {name}: &[u32] = &["]
    for i in range(0, len(vals), 8):
        chunk = ", ".join(f"0x{v:08x}" for v in vals[i : i + 8])
        lines.append(f"    {chunk},")
    lines.append("];\n")
    return "\n".join(lines)


def main():
    src = open(TABLE_C, "r", encoding="utf-8").read()

    mac = parse_u32_array(src, "rtw8821c_mac")
    agc = parse_u32_array(src, "rtw8821c_agc")
    agc_btg = parse_u32_array(src, "rtw8821c_agc_btg_type2")
    bb = parse_u32_array(src, "rtw8821c_bb")
    rf_a = parse_u32_array(src, "rtw8821c_rf_a")
    bb_pg = parse_bb_pg(src, "rtw8821c_bb_pg_type0")
    txpwr_lmt = parse_txpwr_lmt(src, "rtw8821c_txpwr_lmt_type0")

    parts = [
        "//! Auto-generated RTL8821C MAC/BB/AGC/RF/TXPWR tables from upstream `rtw8821c_table.c`.\n",
        "#[derive(Debug, Clone, Copy, PartialEq, Eq)]\n",
        "pub struct PhyPgCfgPair {\n",
        "    pub band: u8,\n",
        "    pub rf_path: u8,\n",
        "    pub tx_num: u8,\n",
        "    pub addr: u32,\n",
        "    pub bitmask: u32,\n",
        "    pub data: u32,\n",
        "}\n\n",
        "#[derive(Debug, Clone, Copy, PartialEq, Eq)]\n",
        "pub struct TxPwrLmtCfgPair {\n",
        "    pub regd: u8,\n",
        "    pub band: u8,\n",
        "    pub bw: u8,\n",
        "    pub rs: u8,\n",
        "    pub ch: u8,\n",
        "    pub txpwr_lmt: i8,\n",
        "}\n\n",
        format_u32_slice("RTW8821C_MAC_TBL", mac),
        format_u32_slice("RTW8821C_AGC_TBL", agc),
        format_u32_slice("RTW8821C_AGC_BTG_TYPE2_TBL", agc_btg),
        format_u32_slice("RTW8821C_BB_TBL", bb),
        format_u32_slice("RTW8821C_RF_A_TBL", rf_a),
    ]

    parts.append("pub static RTW8821C_BB_PG_TYPE0_TBL: &[PhyPgCfgPair] = &[\n")
    for band, rf_path, tx_num, addr, mask, data in bb_pg:
        parts.append(
            f"    PhyPgCfgPair {{ band: {band}, rf_path: {rf_path}, tx_num: {tx_num}, "
            f"addr: 0x{addr:08x}, bitmask: 0x{mask:08x}, data: 0x{data:08x} }},\n"
        )
    parts.append("];\n\n")

    parts.append("pub static RTW8821C_TXPWR_LMT_TYPE0_TBL: &[TxPwrLmtCfgPair] = &[\n")
    for regd, band, bw, rs, ch, lmt in txpwr_lmt:
        parts.append(
            f"    TxPwrLmtCfgPair {{ regd: {regd}, band: {band}, bw: {bw}, "
            f"rs: {rs}, ch: {ch}, txpwr_lmt: {lmt} }},\n"
        )
    parts.append("];\n")

    with open(OUT_RS, "w", encoding="utf-8") as f:
        f.write("".join(parts))

    os.makedirs(DST_FW_DIR, exist_ok=True)
    for fn in ("win_8821c_nic.bin", "win_8821c_spic.bin", "win_8821c_wowlan.bin"):
        src_fw = os.path.join(WIN_FW_DIR, fn)
        if os.path.exists(src_fw):
            shutil.copy2(src_fw, os.path.join(DST_FW_DIR, fn))

    print(
        f"Generated tables_8821c.rs: mac={len(mac)} agc={len(agc)} agc_btg={len(agc_btg)} "
        f"bb={len(bb)} rf_a={len(rf_a)} bb_pg={len(bb_pg)} txpwr_lmt={len(txpwr_lmt)}"
    )


if __name__ == "__main__":
    main()
