#!/usr/bin/env python3
"""Cross-compile test for the SG2002: the LicheeRV Nano bring-up app (tests/licheervnano), µBL and
the SD card image that carries both.

Needs a GCC that targets RV64 (riscv64-unknown-elf-, riscv-none-elf-, or Espressif's
riscv32-esp-elf-, which compiles RV64 code; cmake/riscv64-elf.cmake finds it) and a µBL with the
SG2002 port: third_party/mubl, or the checkout MUCORE_MUBL_DIR names.  Without either it skips.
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

# tests/licheervnano/mubl/board.h: µBL keeps to the SRAM; the application runs from the DDR.
APP_BASE = 0x80000000  # MUBL_APP_BASE
APP_SIZE = 1024 * 1024  # MUBL_APP_SIZE
RAM_END = 0x90000000  # MUBL_SG2002_APP_RAM_BASE + MUBL_SG2002_APP_RAM_SIZE: the top of the DDR
STAGE_OFFSET = 0x8000  # MUBL_SG2002_STAGE_ADDR - MUBL_FLASH_BASE: the application in fip.bin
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
        return 0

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
        # The post-build steps run check_float_only, check_fault_vectors and check_firmware.
        subprocess.run([cmake, "--build", str(bdir), "-j4"], check=True, env=env)

        app = (bdir / "licheervnano_bringup.bin").read_bytes()
        bl = (bdir / "mubl.bin").read_bytes()
        fip = (bdir / "licheervnano_bringup-fip.bin").read_bytes()
        for name in ("licheervnano_bringup.elf", "licheervnano_bringup.apj", "mubl-fip.bin"):
            assert (bdir / name).is_file(), f"missing {name}"

        # memory.ld comes from tests/licheervnano/mubl/board.h.
        mem_ld = (bdir / "memory.ld").read_text(encoding="utf-8")
        assert "ORIGIN = 0x80000000, LENGTH = (1024 * 1024)" in mem_ld, mem_ld
        assert "ORIGIN = 0x80100000, LENGTH = (255 * 1024 * 1024)" in mem_ld, mem_ld

        # µBL's image header: initial SP at the top of RAM, an even entry inside the image, then
        # the descriptor at offset 8.
        sp, entry = struct.unpack_from("<II", app, 0)
        assert sp == RAM_END, f"initial SP {sp:#x}"
        assert APP_BASE <= entry < APP_BASE + len(app) and entry % 2 == 0, f"entry {entry:#x}"
        assert app[8:16] == AP_DESC_MAGIC, "descriptor not at offset 8"
        assert len(app) <= APP_SIZE

        # The SD card image: µBL as BL2, the application in the staging window MUBL_BL_SIZE
        # (32 KiB) after it, which µBL copies to the DDR at a cold start.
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
