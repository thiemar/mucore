#!/usr/bin/env python3
"""Verify Cortex-M or RISC-V fault vectors capture faults/reset and never spin in an infinite loop."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

EXPECTED_FAULTS = {
    3: "hard_fault_entry",
    4: "mem_manage_entry",
    5: "bus_fault_entry",
    6: "usage_fault_entry",
}


def symbols(nm: str, elf: str):
    out = subprocess.check_output([nm, "-n", "-S", elf], text=True)
    by_name, by_addr, sizes = {}, {}, {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            by_name[parts[3]] = addr
            sizes[parts[3]] = int(parts[1], 16)
            by_addr.setdefault(addr, parts[3])
        elif len(parts) == 3:
            addr = int(parts[0], 16)
            by_name[parts[2]] = addr
            by_addr.setdefault(addr, parts[2])
    return by_name, by_addr, sizes


def vector_table(objdump: str, elf: str, start: int, size: int) -> list[int]:
    out = subprocess.check_output(
        [objdump, "-s", "-j", ".isr_vector",
         f"--start-address=0x{start:x}", f"--stop-address=0x{start + size:x}", elf],
        text=True,
    )
    data = bytearray()
    for line in out.splitlines():
        m = re.match(r"^\s*[0-9a-f]+((?: [0-9a-f]{2,8}){1,4})  ", line)
        if m:
            for word in m.group(1).split():
                data += bytes.fromhex(word)
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data) - 3, 4)]


def self_loops_arm(objdump: str, elf: str) -> set[int]:
    out = subprocess.check_output([objdump, "-d", elf], text=True)
    loops: set[int] = set()
    for line in out.splitlines():
        m = re.match(r"^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4}\s+){1,2}\s*b(?:\.n|\.w)?\s+([0-9a-f]+)\b", line)
        if m and int(m.group(1), 16) == int(m.group(2), 16):
            loops.add(int(m.group(1), 16))
    return loops


def self_loops_riscv(objdump: str, elf: str) -> set[int]:
    out = subprocess.check_output([objdump, "-d", elf], text=True)
    loops: set[int] = set()
    for line in out.splitlines():
        m = re.match(
            r"^\s*([0-9a-f]+):\s+[0-9a-f]{4,8}\s+(?:c\.)?(?:j|jal)\s+(?:zero,\s*)?([0-9a-f]+)\b",
            line,
        )
        if m and int(m.group(1), 16) == int(m.group(2), 16):
            loops.add(int(m.group(1), 16))
    return loops


def check_riscv(objdump: str, nm: str, elf: str) -> list[str]:
    by_name, by_addr, _sizes = symbols(nm, elf)
    if "_vector_table" not in by_name:
        return [f"_vector_table not found in {elf}"]
    vt_addr = by_name["_vector_table"]
    errors: list[str] = []
    if (vt_addr & 0xFF) != 0:
        errors.append(f"_vector_table=0x{vt_addr:08x} is not 256-byte aligned (required by mtvec)")

    loops = self_loops_riscv(objdump, elf)
    # Disassemble the 32-entry (128-byte) vectored mtvec table.
    out = subprocess.check_output(
        [objdump, "-d", f"--start-address=0x{vt_addr:x}", f"--stop-address=0x{vt_addr + 128:x}", elf],
        text=True,
    )
    entries: dict[int, int] = {}
    for line in out.splitlines():
        m = re.match(
            r"^\s*([0-9a-f]+):\s+[0-9a-f]{4,8}\s+(?:c\.)?(?:j|jal)\s+(?:zero,\s*)?([0-9a-f]+)\b",
            line,
        )
        if m:
            pc = int(m.group(1), 16)
            target = int(m.group(2), 16)
            if vt_addr <= pc < vt_addr + 128 and ((pc - vt_addr) & 3) == 0:
                entries[(pc - vt_addr) // 4] = target

    if len(entries) < 32:
        errors.append(f"_vector_table has only {len(entries)} valid 4-byte jump entries (expected 32)")

    exc_addr = by_name.get("exception_entry")
    if exc_addr is None:
        errors.append("missing exception_entry symbol")
    elif entries.get(0) != exc_addr:
        got_name = by_addr.get(entries.get(0, 0), f"0x{entries.get(0, 0):08x}")
        errors.append(f"mtvec entry 0 -> {got_name}, expected exception_entry")

    for idx, target in sorted(entries.items()):
        if target in loops:
            name = by_addr.get(target, f"0x{target:08x}")
            errors.append(f"mtvec entry {idx} -> {name}, which spins in a self-loop")
    if "Default_Handler" in by_name and by_name["Default_Handler"] in loops:
        errors.append("Default_Handler spins in a self-loop")
    return errors


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", default="cortex_m", choices=["cortex_m", "riscv32", "riscv64"])
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("elf")
    args = ap.parse_args()

    # RV32 (ESP32-C3) and RV64 (SG2002) use the same vectored mtvec table of 32 jumps.
    if args.arch in ("riscv32", "riscv64"):
        errors = check_riscv(args.objdump, args.nm, args.elf)
        if errors:
            print(f"ERROR: RISC-V trap vector checks failed in {args.elf}:", file=sys.stderr)
            for e in errors:
                print("  " + e, file=sys.stderr)
            return 1
        return 0

    by_name, by_addr, sizes = symbols(args.nm, args.elf)
    if "vector_table" not in by_name:
        print(f"ERROR: vector_table not found in {args.elf}", file=sys.stderr)
        return 1

    vectors = vector_table(args.objdump, args.elf, by_name["vector_table"], sizes["vector_table"])
    loops = self_loops_arm(args.objdump, args.elf)
    if len(vectors) < 16:
        print(f"ERROR: .isr_vector has only {len(vectors)} entries", file=sys.stderr)
        return 1

    header = subprocess.check_output([args.objdump, "-f", args.elf], text=True)
    baseline = re.search(r"architecture:\s*armv8-m\.base\b", header) is not None
    faults = {3: EXPECTED_FAULTS[3]} if baseline else EXPECTED_FAULTS
    # The GD32E230 has no Security Extension or DebugMonitor.
    reserved = {4, 5, 6, 7, 8, 9, 10, 12, 13} if baseline else set()
    errors: list[str] = []
    for idx, entry in enumerate(vectors[2:], start=2):
        if idx in reserved and entry != 0:
            errors.append(f"reserved vector {idx} must be zero")
        if entry == 0:
            if idx in faults:
                errors.append(f"vector {idx} is zero, expected {faults[idx]}")
            continue
        target = entry & ~1
        name = by_addr.get(target, f"0x{target:08x}")
        if idx in faults:
            expected_addr = by_name.get(faults[idx])
            if expected_addr is None or target != expected_addr or (entry & 1) == 0:
                errors.append(f"vector {idx} -> {name}, expected Thumb handler {faults[idx]}")
        if target in loops:
            errors.append(f"vector {idx} -> {name}, which spins in a self-loop")

    if errors:
        print(f"ERROR: fault/exception vector checks failed in {args.elf}:", file=sys.stderr)
        for e in errors:
            print("  " + e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
