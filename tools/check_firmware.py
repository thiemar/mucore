#!/usr/bin/env python3
"""Verify ARM ELF startup/memory boundaries and µBL stamped application descriptor."""

from __future__ import annotations

import argparse
import pathlib
import re
import struct
import subprocess
import sys
import zlib

AP_DESC_MAGIC = bytes([0x40, 0xA2, 0xE4, 0xF1, 0x64, 0x68, 0x91, 0x06])

_TOKEN_RE = re.compile(
    r"\s*(0[xX][0-9a-fA-F]+[uUlL]*|\d+[kKmM]?[uUlL]*|<<|>>|<=|>=|==|!=|&&|\|\||[+\-*/()?:&|^~!<>])"
)


def eval_ld_expr(expr: str) -> int:
    """Safely evaluate a C / GNU ld integer expression (including ternary ?:, K/M, and U/UL suffixes)."""
    tokens: list[str] = []
    pos = 0
    while pos < len(expr):
        if expr[pos].isspace():
            pos += 1
            continue
        m = _TOKEN_RE.match(expr, pos)
        if not m:
            raise ValueError(f"Unsupported token in linker expression {expr!r} at {pos}")
        tokens.append(m.group(1))
        pos = m.end()

    idx = 0

    def peek() -> str | None:
        return tokens[idx] if idx < len(tokens) else None

    def take() -> str:
        nonlocal idx
        tok = tokens[idx]
        idx += 1
        return tok

    def parse_ternary() -> int:
        cond = parse_or()
        if peek() == "?":
            take()
            t_val = parse_ternary()
            if take() != ":":
                raise ValueError(f"Expected ':' in ternary expression: {expr!r}")
            f_val = parse_ternary()
            return t_val if cond != 0 else f_val
        return cond

    def parse_or() -> int:
        v = parse_and()
        while peek() == "||":
            take()
            rhs = parse_and()
            v = 1 if (v != 0 or rhs != 0) else 0
        return v

    def parse_and() -> int:
        v = parse_bitor()
        while peek() == "&&":
            take()
            rhs = parse_bitor()
            v = 1 if (v != 0 and rhs != 0) else 0
        return v

    def parse_bitor() -> int:
        v = parse_bitxor()
        while peek() == "|":
            take()
            v |= parse_bitxor()
        return v

    def parse_bitxor() -> int:
        v = parse_bitand()
        while peek() == "^":
            take()
            v ^= parse_bitand()
        return v

    def parse_bitand() -> int:
        v = parse_eq()
        while peek() == "&":
            take()
            v &= parse_eq()
        return v

    def parse_eq() -> int:
        v = parse_rel()
        while peek() in ("==", "!="):
            op = take()
            r = parse_rel()
            v = int(v == r) if op == "==" else int(v != r)
        return v

    def parse_rel() -> int:
        v = parse_shift()
        while peek() in ("<", "<=", ">", ">="):
            op = take()
            r = parse_shift()
            if op == "<":
                v = int(v < r)
            elif op == "<=":
                v = int(v <= r)
            elif op == ">":
                v = int(v > r)
            else:
                v = int(v >= r)
        return v

    def parse_shift() -> int:
        v = parse_add()
        while peek() in ("<<", ">>"):
            op = take()
            r = parse_add()
            v = (v << r) if op == "<<" else (v >> r)
        return v

    def parse_add() -> int:
        v = parse_mul()
        while peek() in ("+", "-"):
            op = take()
            r = parse_mul()
            v = (v + r) if op == "+" else (v - r)
        return v

    def parse_mul() -> int:
        v = parse_unary()
        while peek() in ("*", "/"):
            op = take()
            r = parse_unary()
            v = (v * r) if op == "*" else (v // r)
        return v

    def parse_unary() -> int:
        if peek() in ("+", "-", "~", "!"):
            op = take()
            v = parse_unary()
            if op == "+":
                return +v
            if op == "-":
                return -v
            if op == "~":
                return ~v
            return int(v == 0)
        return parse_primary()

    def parse_primary() -> int:
        tok = take()
        if tok == "(":
            v = parse_ternary()
            if take() != ")":
                raise ValueError(f"Unclosed '(' in expression: {expr!r}")
            return v
        s = tok.rstrip("uUlL")
        mult = 1
        if not s.lower().startswith("0x"):
            if s.endswith(("k", "K")):
                mult = 1024
                s = s[:-1]
            elif s.endswith(("m", "M")):
                mult = 1048576
                s = s[:-1]
        return int(s, 0) * mult

    val = parse_ternary()
    if idx != len(tokens):
        raise ValueError(f"Trailing tokens in linker expression: {expr!r}")
    return val


def parse_memory_ld(path: str) -> dict[str, tuple[int, int]]:
    text = pathlib.Path(path).read_text(encoding="utf-8")
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    regions: dict[str, tuple[int, int]] = {}
    pat = re.compile(
        r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*\([^)]*\)\s*:\s*ORIGIN\s*=\s*([^,]+),\s*LENGTH\s*=\s*(.+)$",
        re.M,
    )
    for m in pat.finditer(text):
        name = m.group(1)
        origin = eval_ld_expr(m.group(2))
        length = eval_ld_expr(m.group(3))
        regions[name] = (origin, length)
    return regions


def parse_min_stack_ld(path: str) -> int | None:
    text = pathlib.Path(path).read_text(encoding="utf-8")
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    m = re.search(r"^\s*_min_stack\s*=\s*([^;]+);", text, re.M)
    return eval_ld_expr(m.group(1)) if m else None


def load_symbols(nm: str, elf: str) -> dict[str, int]:
    out = subprocess.check_output([nm, "-n", elf], text=True)
    syms: dict[str, int] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                syms[parts[-1]] = int(parts[0], 16)
            except ValueError:
                pass
    return syms


def check_elf_boundaries(nm: str, elf: str, flash_origin: int, flash_end: int,
                         ram_origin: int, ram_end: int, min_stack: int) -> list[str]:
    errs: list[str] = []
    s = load_symbols(nm, elf)
    required = ["_sidata", "_sdata", "_edata", "_sbss", "_ebss", "_estack", "Reset_Handler"]
    for name in required:
        if name not in s:
            errs.append(f"missing symbol {name}")
    if errs:
        return errs

    for name in ("_sidata", "_sdata", "_edata", "_sbss", "_ebss"):
        if s[name] % 4 != 0:
            errs.append(f"{name}=0x{s[name]:08x} is not 4-byte aligned")

    if not (flash_origin <= s["Reset_Handler"] < flash_end):
        errs.append(
            f"Reset_Handler=0x{s['Reset_Handler']:08x} outside FLASH [0x{flash_origin:08x}, 0x{flash_end:08x})"
        )
    if not (ram_origin <= s["_sdata"] <= s["_edata"] <= s["_sbss"] <= s["_ebss"] <= s["_estack"] == ram_end):
        errs.append(
            f"RAM layout invalid: sdata=0x{s['_sdata']:08x} edata=0x{s['_edata']:08x} "
            f"sbss=0x{s['_sbss']:08x} ebss=0x{s['_ebss']:08x} estack=0x{s['_estack']:08x} "
            f"(expected RAM [0x{ram_origin:08x}, 0x{ram_end:08x}])"
        )
    if s["_estack"] - s["_ebss"] < min_stack:
        errs.append(f"free stack {s['_estack'] - s['_ebss']} B < min_stack {min_stack} B")
    return errs


def check_stamped_bin(bin_path: str, flash_origin: int, flash_end: int,
                      ram_origin: int, ram_end: int, expected_board_id: int) -> list[str]:
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 64:
        return [f"binary too small ({len(data)} B)"]
    if len(data) > (flash_end - flash_origin):
        errs.append(f"binary size {len(data)} B exceeds FLASH length {flash_end - flash_origin} B")
    sp, reset = struct.unpack_from("<II", data, 0)
    if not (ram_origin < sp <= ram_end) or (sp & 7) != 0:
        errs.append(f"initial SP=0x{sp:08x} invalid")
    if not (flash_origin <= reset < flash_origin + len(data)) or (reset & 1) == 0:
        errs.append(f"reset vector=0x{reset:08x} not Thumb inside image")

    off = data.find(AP_DESC_MAGIC, 8)
    if off < 0 or (off & 3) != 0:
        errs.append("µBL/AP descriptor magic not found on word boundary")
        return errs
    crc1, crc2, img_size, _git, _maj, _min, board_id = struct.unpack_from("<IIIIBBH", data, off + 8)
    if img_size != len(data):
        errs.append(f"descriptor image_size={img_size} != file size {len(data)}")
    if board_id != expected_board_id:
        errs.append(f"descriptor board_id={board_id} != expected {expected_board_id}")
    # ArduPilot/µBL crc32_small: reflected 0xEDB88320, no initial or final inversion.
    want_crc1 = (~zlib.crc32(data[:off + 8], 0xFFFFFFFF)) & 0xFFFFFFFF
    want_crc2 = (~zlib.crc32(data[off + 24:], 0xFFFFFFFF)) & 0xFFFFFFFF
    if crc1 != want_crc1 or crc2 != want_crc2:
        errs.append(
            f"descriptor CRC mismatch: got ({crc1:#010x},{crc2:#010x}), want ({want_crc1:#010x},{want_crc2:#010x})"
        )
    return errs


def check_riscv_boundaries(
    nm: str,
    elf: str,
    irom_origin: int,
    irom_end: int,
    iram_origin: int,
    iram_end: int,
    dram_origin: int,
    dram_end: int,
    min_stack: int,
) -> list[str]:
    errs: list[str] = []
    s = load_symbols(nm, elf)
    required = [
        "_siram_text",
        "_eiram_text",
        "_sdata",
        "_edata",
        "_sbss",
        "_ebss",
        "_estack",
        "Reset_Handler",
    ]
    for name in required:
        if name not in s:
            errs.append(f"missing symbol {name}")
    if errs:
        return errs

    for name in ("_siram_text", "_eiram_text", "_sdata", "_edata", "_sbss", "_ebss"):
        if s[name] % 4 != 0:
            errs.append(f"{name}=0x{s[name]:08x} is not 4-byte aligned")

    in_irom = irom_origin <= s["Reset_Handler"] < irom_end
    in_iram = iram_origin <= s["Reset_Handler"] < iram_end
    if not (in_irom or in_iram):
        errs.append(
            f"Reset_Handler=0x{s['Reset_Handler']:08x} outside IROM [0x{irom_origin:08x}, 0x{irom_end:08x}) "
            f"and IRAM [0x{iram_origin:08x}, 0x{iram_end:08x})"
        )
    if not (iram_origin <= s["_siram_text"] <= s["_eiram_text"] <= iram_end):
        errs.append(
            f"IRAM layout invalid: siram=0x{s['_siram_text']:08x} eiram=0x{s['_eiram_text']:08x} "
            f"(expected IRAM [0x{iram_origin:08x}, 0x{iram_end:08x}])"
        )
    if not (dram_origin <= s["_sdata"] <= s["_edata"] <= s["_sbss"] <= s["_ebss"] <= s["_estack"] == dram_end):
        errs.append(
            f"DRAM layout invalid: sdata=0x{s['_sdata']:08x} edata=0x{s['_edata']:08x} "
            f"sbss=0x{s['_sbss']:08x} ebss=0x{s['_ebss']:08x} estack=0x{s['_estack']:08x} "
            f"(expected DRAM [0x{dram_origin:08x}, 0x{dram_end:08x}])"
        )
    # ESP32-C3 IRAM (0x4037C000+) and DRAM (0x3FC80000+) alias the same physical SRAM
    # (DRAM offset = IRAM - 0x40380000 + 0x3FC80000 after the 16 KiB ICache region).
    iram_phys_end = s["_eiram_text"] - 0x40380000 + 0x3FC80000
    if iram_phys_end > s["_sdata"]:
        errs.append(
            f"IRAM/DRAM physical SRAM overlap: _eiram_text maps to DRAM 0x{iram_phys_end:08x} > _sdata 0x{s['_sdata']:08x}"
        )
    if s["_estack"] - s["_ebss"] < min_stack:
        errs.append(f"free stack {s['_estack'] - s['_ebss']} B < min_stack {min_stack} B")
    return errs


def check_esp_direct_bin(bin_path: str, max_size: int) -> list[str]:
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 16:
        return [f"ESP32-C3 direct-boot binary too small ({len(data)} B)"]
    if len(data) > max_size:
        errs.append(f"ESP32-C3 binary size {len(data)} B exceeds IROM length {max_size} B")
    m0, m1 = struct.unpack_from("<II", data, 0)
    if m0 != 0xAEDB041D or m1 != 0xAEDB041D:
        errs.append(f"missing ESP32-C3 Direct Boot magic (got 0x{m0:08x}, 0x{m1:08x})")
    return errs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", default="cortex_m", choices=["cortex_m", "riscv32"])
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--elf", required=True)
    ap.add_argument("--bin")
    ap.add_argument("--esp-direct-bin", help="Verify ESP32-C3 Direct Boot binary header and size")
    ap.add_argument("--memory-ld", help="Parse FLASH/IROM and RAM/DRAM regions from linker script")
    ap.add_argument("--flash-origin", type=eval_ld_expr)
    ap.add_argument("--flash-size", type=eval_ld_expr)
    ap.add_argument("--ram-origin", type=eval_ld_expr)
    ap.add_argument("--ram-size", type=eval_ld_expr)
    ap.add_argument("--min-stack", default=None, type=eval_ld_expr)
    ap.add_argument("--board-id", type=int)
    args = ap.parse_args()

    min_stack = args.min_stack
    if min_stack is None and args.memory_ld:
        min_stack = parse_min_stack_ld(args.memory_ld)
    if min_stack is None:
        min_stack = 2048

    if args.arch == "riscv32":
        if not args.memory_ld:
            print("ERROR: --memory-ld is required for --arch riscv32", file=sys.stderr)
            return 1
        regions = parse_memory_ld(args.memory_ld)
        for req in ("IROM", "IRAM", "DRAM"):
            if req not in regions:
                print(f"ERROR: {req} region not found in {args.memory_ld}", file=sys.stderr)
                return 1
        irom_o, irom_s = regions["IROM"]
        iram_o, iram_s = regions["IRAM"]
        dram_o, dram_s = regions["DRAM"]
        errs = check_riscv_boundaries(
            args.nm, args.elf,
            irom_o, irom_o + irom_s,
            iram_o, iram_o + iram_s,
            dram_o, dram_o + dram_s,
            min_stack,
        )
        if args.esp_direct_bin:
            errs += check_esp_direct_bin(args.esp_direct_bin, irom_s)
        if errs:
            for e in errs:
                print(f"ERROR: {e}", file=sys.stderr)
            return 1
        return 0

    flash_origin = args.flash_origin
    flash_size = args.flash_size
    ram_origin = args.ram_origin
    ram_size = args.ram_size
    if args.memory_ld:
        regions = parse_memory_ld(args.memory_ld)
        ram_region = regions.get("RAM") or regions.get("DTCM")
        if "FLASH" not in regions or ram_region is None:
            print(f"ERROR: FLASH and RAM/DTCM regions not found in {args.memory_ld}", file=sys.stderr)
            return 1
        flash_origin, flash_size = regions["FLASH"]
        ram_origin, ram_size = ram_region

    if None in (flash_origin, flash_size, ram_origin, ram_size):
        print("ERROR: provide --memory-ld or all of --flash-origin/size and --ram-origin/size", file=sys.stderr)
        return 1

    errs = check_elf_boundaries(
        args.nm, args.elf,
        flash_origin, flash_origin + flash_size,
        ram_origin, ram_origin + ram_size,
        min_stack,
    )
    if args.bin and args.board_id is not None:
        errs += check_stamped_bin(
            args.bin,
            flash_origin, flash_origin + flash_size,
            ram_origin, ram_origin + ram_size,
            args.board_id,
        )
    if errs:
        for e in errs:
            print(f"ERROR: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
