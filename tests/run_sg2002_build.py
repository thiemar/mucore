#!/usr/bin/env python3
"""Cross-compile verification for SG2002: builds tests/licheervnano, µBL, and
the combined SD-card fip.bin image.

Requires an RV64-capable RISC-V GCC (riscv64-unknown-elf-, riscv-none-elf-, or
riscv32-esp-elf-; discovered by cmake/riscv64-elf.cmake) and a µBL checkout
containing the SG2002 port (third_party/mubl or MUCORE_MUBL_DIR). Skips if
either is unavailable unless --require-toolchain is passed.
"""

from __future__ import annotations

import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
APP_DIR = MUCORE_ROOT / "tests" / "licheervnano"
PREFIXES = ("riscv64-unknown-elf-", "riscv-none-elf-", "riscv32-esp-elf-")
SKIP_EXIT_CODE = 77  # SKIP_RETURN_CODE in tests/CMakeLists.txt

# Memory map from tests/licheervnano/mubl/board.h (µBL in SRAM, app in DDR).
APP_BASE = 0x80000000  # MUBL_APP_BASE
APP_SIZE = 1024 * 1024  # MUBL_APP_SIZE
RAM_END = 0x90000000  # MUBL_SG2002_APP_RAM_BASE + MUBL_SG2002_APP_RAM_SIZE (top of DDR)
STAGE_OFFSET = 0x8000  # MUBL_SG2002_STAGE_ADDR - MUBL_FLASH_BASE (app offset in fip.bin)
AP_DESC_MAGIC = b"\x40\xa2\xe4\xf1\x64\x68\x91\x06"


def locate_toolchain() -> Path | None:
    for prefix in PREFIXES:
        found = shutil.which(prefix + "gcc")
        if found:
            return Path(found).parent
    for base in (MUCORE_ROOT, *list(MUCORE_ROOT.parents)[:3]):
        for sub in ("toolchains", ".toolchains"):
            for prefix in PREFIXES:
                cands = sorted((base / sub).glob(f"*/bin/{prefix}gcc"), reverse=True)
                if cands:
                    return cands[0].parent
    return None


def locate_mubl() -> Path | None:
    for cand in (os.environ.get("MUCORE_MUBL_DIR"), str(MUCORE_ROOT / "third_party" / "mubl")):
        if cand and (Path(cand) / "app" / "mubl_sg2002.h").is_file():
            return Path(cand)
    return None


def main() -> int:
    require = "--require-toolchain" in sys.argv[1:]

    def skip(why: str) -> int:
        if require:
            print(f"ERROR: {why}", file=sys.stderr)
            return 1
        print(f"SKIP: {why}")
        return SKIP_EXIT_CODE

    tc_bin = locate_toolchain()
    if tc_bin is None:
        return skip("no RV64-capable RISC-V GCC installed")
    mubl = locate_mubl()
    if mubl is None:
        return skip("no µBL with the SG2002 port (update third_party/mubl or set MUCORE_MUBL_DIR)")
    cmake = shutil.which("cmake")
    if cmake is None:
        print("ERROR: cmake not found on PATH", file=sys.stderr)
        return 1

    env = dict(os.environ)
    env["PATH"] = f"{tc_bin}:{env.get('PATH', '')}"
    with tempfile.TemporaryDirectory(prefix="mucore-sg2002-test-") as tmp:
        bdir = Path(tmp) / "licheervnano"
        subprocess.run(
            [
                cmake, "-S", str(APP_DIR), "-B", str(bdir),
                f"-DCMAKE_TOOLCHAIN_FILE={MUCORE_ROOT / 'cmake' / 'riscv64-elf.cmake'}",
                f"-DMUCORE_MUBL_DIR={mubl}",
            ],
            check=True,
            env=env,
        )
        # Post-build hooks run check_float_only, check_fault_vectors, and check_firmware.
        subprocess.run([cmake, "--build", str(bdir), "-j4"], check=True, env=env)

        app = (bdir / "licheervnano_bringup.bin").read_bytes()
        bl = (bdir / "mubl.bin").read_bytes()
        fip = (bdir / "licheervnano_bringup-fip.bin").read_bytes()
        for name in ("licheervnano_bringup.elf", "licheervnano_bringup.apj", "mubl-fip.bin"):
            assert (bdir / name).is_file(), f"missing {name}"

        # Verify memory.ld generated from tests/licheervnano/mubl/board.h.
        mem_ld = (bdir / "memory.ld").read_text(encoding="utf-8")
        assert "ORIGIN = 0x80000000, LENGTH = (1024 * 1024)" in mem_ld, mem_ld
        assert "ORIGIN = 0x80100000, LENGTH = (255 * 1024 * 1024)" in mem_ld, mem_ld

        # Verify µBL image header: initial SP at top of RAM, even entry within
        # image, and application descriptor at offset 8.
        sp, entry = struct.unpack_from("<II", app, 0)
        assert sp == RAM_END, f"initial SP {sp:#x}"
        assert APP_BASE <= entry < APP_BASE + len(app) and entry % 2 == 0, f"entry {entry:#x}"
        assert app[8:16] == AP_DESC_MAGIC, "descriptor not at offset 8"
        assert len(app) <= APP_SIZE

        # Verify SD-card fip.bin: µBL as BL2, application staged at MUBL_BL_SIZE
        # (32 KiB) for cold-boot copy to DDR.
        subprocess.run(
            [sys.executable, str(mubl / "tools" / "sg2002_fip.py"), "info",
             str(bdir / "licheervnano_bringup-fip.bin")],
            check=True,
            stdout=subprocess.DEVNULL,
        )
        bl_at = fip.find(bl)
        assert bl_at > 0, "µBL not in the fip"
        at = bl_at + STAGE_OFFSET
        assert fip[at:at + len(app)] == app, "application not at BL2 + 32 KiB"
        print(f"SG2002 licheervnano: OK (app {len(app)} B, µBL {len(bl)} B, fip {len(fip)} B)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
