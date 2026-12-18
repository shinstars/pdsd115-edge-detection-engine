#!/usr/bin/env python3
"""
PDSD115 Final Project — Gate-Level Netlist Latch Policy Auditor
Verifies compliance with TA Reply (2026-12-13, docs/TA_Reply_20261213_Latch_Policy.md):
  1. Zero Unintentional Latch: all TLAT* storage cells must reside exclusively inside
     designated line_buffer submodule(s); 0 TLAT* cells allowed in top-level datapath/control.
  2. Glitch-Free Gate (G/GN) Drive: 100% of TLAT* storage latch G/GN pins must be driven
     directly by:
       (a) primary clock port (`clk`), OR
       (b) a flip-flop Q/QN output (`DFF*` / `EDFF*` / `MDFF*`), OR
       (c) an official tsmc13 ICG cell ECK output (`TLATNCA*` / `TLATNTSCA*`).
     Zero combinational logic gates allowed on any latch G/GN pin.

Usage:
  python3 scripts/audit_latch_policy.py <path/to/edge_detection_engine_syn.v> [dc_syn.log]
"""
from __future__ import annotations

import collections
import re
import sys
from pathlib import Path

ICG_PREFIXES = ("TLATNCA", "TLATNTSCA")
DFF_PREFIXES = ("DFF", "EDFF", "MDFF", "SDFF")
STORAGE_LATCH_PREFIXES = ("TLATX", "TLATNX", "TLATSR", "TLATNSR")


def is_icg(cell_type: str) -> bool:
    return cell_type.startswith(ICG_PREFIXES)


def is_storage_latch(cell_type: str) -> bool:
    return cell_type.startswith(STORAGE_LATCH_PREFIXES)


def is_dff(cell_type: str) -> bool:
    return cell_type.startswith(DFF_PREFIXES)


def audit_netlist(netlist_path: Path, dc_log_path: Path | None = None) -> int:
    txt = netlist_path.read_text(errors="replace")
    modules = re.findall(r"module\s+(\w+)\b(.*?)endmodule", txt, re.S)

    print("=" * 78)
    print(f"PDSD115 TA LATCH POLICY AUDIT REPORT")
    print(f"Netlist : {netlist_path}")
    if dc_log_path and dc_log_path.exists():
        print(f"DC Log  : {dc_log_path}")
    print("=" * 78)

    rule1_pass = True
    rule2_pass = True
    total_storage = 0
    total_icg = 0
    total_unintentional = 0

    for mname, body in modules:
        is_lb = mname.startswith("line_buffer")
        # Collect all cell instances and build net -> driver map
        drv = {}
        storage_cells = []
        icg_cells = []

        for cm in re.finditer(r"\b([A-Za-z_]\w*)\s+(\\?\S+)\s*\(([^;]*)\)\s*;", body):
            ctype, inst, ports = cm.groups()
            if ctype in ("module", "wire", "input", "output", "inout", "assign", "tri"):
                continue
            for pm in re.finditer(r"\.(Y|Q|QN|ECK)\(\s*([^)]+?)\s*\)", ports):
                drv[pm.group(2)] = (ctype, inst, pm.group(1))
            if is_icg(ctype):
                icg_cells.append((ctype, inst, ports))
            elif is_storage_latch(ctype):
                storage_cells.append((ctype, inst, ports))

        total_storage += len(storage_cells)
        total_icg += len(icg_cells)

        print(f"\n[Module: {mname}]  (designated_line_buffer={is_lb})")
        if not storage_cells and not icg_cells:
            print("  Storage Latches : 0")
            print("  ICG Cells       : 0")
            print("  Rule 1 (No Unintentional Latch): PASS")
            continue

        st_counts = collections.Counter(c[0] for c in storage_cells)
        icg_counts = collections.Counter(c[0] for c in icg_cells)
        print(f"  Storage Latches : {len(storage_cells)} -> {dict(sorted(st_counts.items()))}")
        print(f"  ICG Cells       : {len(icg_cells)} -> {dict(sorted(icg_counts.items()))}")

        if not is_lb and storage_cells:
            rule1_pass = False
            total_unintentional += len(storage_cells)
            print(f"  [FAIL] Rule 1: {len(storage_cells)} latch(es) found outside line_buffer!")
        else:
            print("  Rule 1 (No Unintentional Latch): PASS")

        # Audit direct driver of every storage latch G/GN pin
        g_driver_summary = collections.Counter()
        illegal_count = 0
        for ctype, inst, ports in storage_cells:
            gm = re.search(r"\.(G|GN)\(\s*([^)]+?)\s*\)", ports)
            gnet = gm.group(2) if gm else "<MISSING>"
            if gnet == "clk":
                g_driver_summary[("PORT_clk", "clk", "LEGAL")] += 1
            elif gnet in drv:
                d_type, _d_inst, d_pin = drv[gnet]
                if is_icg(d_type) or is_dff(d_type):
                    g_driver_summary[(d_type, d_pin, "LEGAL")] += 1
                else:
                    g_driver_summary[(d_type, d_pin, "ILLEGAL_COMB")] += 1
                    illegal_count += 1
            else:
                g_driver_summary[("UNKNOWN", gnet, "ILLEGAL_UNKNOWN")] += 1
                illegal_count += 1

        print("  Storage Latch G/GN Direct Drivers:")
        for (dtype, dpin, status), cnt in sorted(g_driver_summary.items()):
            print(f"    - {cnt:5d}x  {dtype}/{dpin:4s}  [{status}]")

        if illegal_count > 0:
            rule2_pass = False
            print(f"  [FAIL] Rule 2: {illegal_count} latch G/GN pin(s) driven by combinational/illegal logic!")
        else:
            print("  Rule 2 (100% Glitch-Free Legal G/GN Drive): PASS")

        # Also report ICG E-pin & CK-pin drivers for presentation disclosure (Rule 3)
        if icg_cells:
            e_drvs = collections.Counter()
            ck_drvs = collections.Counter()
            for ctype, inst, ports in icg_cells:
                em = re.search(r"\.E\(\s*([^)]+?)\s*\)", ports)
                cm_p = re.search(r"\.CK\(\s*([^)]+?)\s*\)", ports)
                enet = em.group(1) if em else "?"
                cknet = cm_p.group(1) if cm_p else "?"
                e_drvs[drv[enet][0] + "/" + drv[enet][2] if enet in drv else enet] += 1
                ck_drvs["PORT_clk" if cknet == "clk" else (drv[cknet][0] + "/" + drv[cknet][2] if cknet in drv else cknet)] += 1
            print(f"  ICG .E  pin drivers : {dict(sorted(e_drvs.items()))}")
            print(f"  ICG .CK pin drivers : {dict(sorted(ck_drvs.items()))}")

    if dc_log_path and dc_log_path.exists():
        dlog = dc_log_path.read_text(errors="replace")
        lat_warns = re.findall(r"Warning:.*latch.*", dlog, re.I)
        print(f"\n[DC Log Latch Warnings]: {len(lat_warns)} warning line(s) matching 'latch'")
        for w in lat_warns[:10]:
            print("  " + w.strip())

    print("\n" + "=" * 78)
    print(f"SUMMARY: Storage Latches = {total_storage}, ICG Cells = {total_icg}, Unintentional = {total_unintentional}")
    print(f"  TA Rule 1 (0 Unintentional Latch)        : {'PASS' if rule1_pass else 'FAIL'}")
    print(f"  TA Rule 2 (100% Glitch-Free G/GN Drive)  : {'PASS' if rule2_pass else 'FAIL'}")
    overall = rule1_pass and rule2_pass
    print(f"  OVERALL TA LATCH POLICY COMPLIANCE       : {'PASS' if overall else 'FAIL'}")
    print("=" * 78)
    return 0 if overall else 1


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python3 scripts/audit_latch_policy.py <syn.v> [dc_syn.log]")
        sys.exit(2)
    nl = Path(sys.argv[1])
    dl = Path(sys.argv[2]) if len(sys.argv) >= 3 else None
    sys.exit(audit_netlist(nl, dl))
