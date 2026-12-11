#!/usr/bin/env python3
"""Fail if an ARM or RISC-V ELF/object file uses double-precision floating-point arithmetic."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

# ARM VFP .f64 / EABI soft-double helpers AND RISC-V f*.d / GCC libgcc soft-double helpers.
DOUBLE_INSN = re.compile(
    r"\b(?:"
    r"v\w+(?:\.\w+)*\.f64(?:\.\w+)*|"
    r"__aeabi_d(?:add|sub|mul|div|rsub|neg|"
    r"cmpeq|cmplt|cmple|cmpge|cmpgt|cmpun|"
    r"2iz|2uiz|2lz|2ulz|2f|2h)|"
    r"__aeabi_cd(?:cmpeq|cmple|rcmple)|"
    r"__aeabi_(?:f|h|i|ui|l|ul)2d|"
    r"f(?:add|sub|mul|div|sqrt|min|max|madd|msub|nmadd|nmsub|cvt|eq|lt|le|sgnj\w*|mv|class)\.d|"
    r"__(?:add|sub|mul|div|neg|eq|ne|lt|le|gt|ge|unord)df[23]|"
    r"__(?:extendsfdf2|truncdfsf2|floatsidf|floatunsidf|floatdidf|floatundidf|"
    r"fixdfsi|fixunsdfsi|fixdfdi|fixunsdfdi)"
    r")\b"
)
FUNC_HEADER = re.compile(r"^[0-9a-f]+\s+<([^>]+)>:")


SOFT_DOUBLE_HELPER = re.compile(
    r"^(?:"
    r"__aeabi_d(?:add|sub|mul|div|rsub|neg|"
    r"cmpeq|cmplt|cmple|cmpge|cmpgt|cmpun|"
    r"2iz|2uiz|2lz|2ulz|2f|2h)|"
    r"__aeabi_cd(?:cmpeq|cmple|rcmple)|"
    r"__aeabi_(?:f|h|i|ui|l|ul)2d|"
    r"__(?:add|sub|mul|div|neg|eq|ne|lt|le|gt|ge|unord)df[23]|"
    r"__(?:extendsfdf2|truncdfsf2|floatsidf|floatunsidf|floatdidf|floatundidf|"
    r"fixdfsi|fixunsdfsi|fixdfdi|fixunsdfdi)"
    r")$"
)


def archive_defined_symbols(nm: str, archives: list[str]) -> set[str]:
    """Return function symbols defined in allowlisted archives plus soft-double helpers they pull in."""
    allowed: set[str] = set()
    for arch in archives:
        out = subprocess.check_output([nm, "--defined-only", arch], text=True, stderr=subprocess.DEVNULL)
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 3 and parts[1] in ("T", "t", "W", "w"):
                allowed.add(parts[2])
        # Also exempt the body of libgcc soft-double helpers referenced by the archive
        # (any caller outside the archive will still be caught at its call site).
        undef = subprocess.check_output([nm, "-u", arch], text=True, stderr=subprocess.DEVNULL)
        for line in undef.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0] == "U" and SOFT_DOUBLE_HELPER.match(parts[1]):
                allowed.add(parts[1])
    return allowed


def check_file(objdump: str, path: str, allowed_funcs: set[str] | None = None) -> list[tuple[str, str]]:
    out = subprocess.check_output([objdump, "-d", "-r", "-C", path], text=True)
    hits: list[tuple[str, str]] = []
    func = "<unknown>"
    skip = allowed_funcs or set()
    for line in out.splitlines():
        m = FUNC_HEADER.match(line)
        if m:
            func = m.group(1)
            continue
        if func in skip:
            continue
        if DOUBLE_INSN.search(line):
            hits.append((func, line.strip()))
    return hits


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--nm", default=None)
    ap.add_argument(
        "--ignore-archive",
        action="append",
        default=[],
        help="Binary vendor archive (e.g. libphy.a) whose own defined functions are exempt",
    )
    ap.add_argument("files", nargs="+")
    args = ap.parse_args()

    allowed: set[str] = set()
    if args.ignore_archive:
        nm_bin = args.nm or args.objdump.replace("objdump", "nm")
        allowed = archive_defined_symbols(nm_bin, args.ignore_archive)

    failed = False
    for f in args.files:
        hits = check_file(args.objdump, f, allowed)
        if hits:
            failed = True
            print(f"ERROR: double-precision arithmetic found in {f}:", file=sys.stderr)
            for func, line in hits[:40]:
                print(f"  [{func}] {line}", file=sys.stderr)
            if len(hits) > 40:
                print(f"  ... and {len(hits) - 40} more", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
