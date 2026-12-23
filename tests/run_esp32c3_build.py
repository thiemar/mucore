#!/usr/bin/env python3
"""Cross-compile smoke test for ESP32-C3 (XIAO non-Wi-Fi and Wi-Fi + libphy.a)."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = MUCORE_ROOT / "tools"
XIAO_DIR = MUCORE_ROOT / "tests" / "esp32c3_xiao"
SKIP_EXIT_CODE = 77  # SKIP_RETURN_CODE in tests/CMakeLists.txt


def locate_riscv_prefix() -> Path | None:
    if shutil.which("riscv32-esp-elf-g++"):
        return Path(shutil.which("riscv32-esp-elf-g++")).parent
    for base in (MUCORE_ROOT.parent / "toolchains", MUCORE_ROOT / "toolchains"):
        if base.is_dir():
            cands = sorted(base.glob("riscv32-esp-elf-*/bin"), reverse=True)
            cands.append(base / "riscv32-esp-elf" / "bin")
            for cand in cands:
                if (cand / "riscv32-esp-elf-g++").is_file():
                    return cand
    return None


def main() -> int:
    require_tc = "--require-toolchain" in sys.argv[1:]
    tc_bin = locate_riscv_prefix()
    if tc_bin is None:
        if require_tc:
            print("ERROR: riscv32-esp-elf toolchain not installed", file=sys.stderr)
            return 1
        print("SKIP: riscv32-esp-elf toolchain not installed")
        return SKIP_EXIT_CODE

    cmake = shutil.which("cmake")
    if cmake is None:
        print("ERROR: cmake not found on PATH", file=sys.stderr)
        return 1

    env = dict(os.environ)
    env["PATH"] = f"{tc_bin}:{env.get('PATH', '')}"
    toolchain_file = MUCORE_ROOT / "cmake" / "riscv32-esp-elf.cmake"

    modes = [("no_wifi", "OFF")]
    libphy = MUCORE_ROOT / "third_party" / "esp-phy-lib" / "esp32c3" / "libphy.a"
    if libphy.is_file():
        modes.append(("with_wifi", "ON"))
    elif require_tc:
        print(f"ERROR: missing {libphy} (check submodules)", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix="mucore-esp32c3-test-") as tmp:
        for label, wifi_opt in modes:
            bdir = Path(tmp) / label
            subprocess.run(
                [
                    cmake,
                    "-S",
                    str(XIAO_DIR),
                    "-B",
                    str(bdir),
                    f"-DCMAKE_TOOLCHAIN_FILE={toolchain_file}",
                    f"-DXIAO_ENABLE_WIFI={wifi_opt}",
                ],
                check=True,
                env=env,
            )
            subprocess.run([cmake, "--build", str(bdir), "-j4"], check=True, env=env)

            elf = bdir / "xiao_bringup.elf"
            direct_bin = bdir / "xiao_bringup.bin"
            mem_ld = bdir / "memory.ld"
            e9_bin = bdir / "xiao_bringup_e9.bin"
            assert elf.is_file() and direct_bin.is_file() and mem_ld.is_file()

            # Verify memory.ld was derived from tests/esp32c3_xiao/mubl/board.h.
            mem_ld_txt = mem_ld.read_text(encoding="utf-8")
            assert "0x3F0000" in mem_ld_txt

            # The data starts within 16 bytes of the end of the code in IRAM, which is the same
            # memory at another address.
            syms = {f[2]: int(f[0], 16) for f in map(str.split, subprocess.check_output(
                [str(tc_bin / "riscv32-esp-elf-nm"), str(elf)], text=True).splitlines()) if len(f) == 3}
            gap = (syms["_sdata"] - 0x3FC80000) - (syms["_eiram_text"] - 0x40380000)
            assert 0 <= gap < 16, f"{gap} bytes between .iram.text and .data"

            # Verify Direct Boot image via esp_image.py.
            subprocess.run(
                [sys.executable, str(TOOLS_DIR / "esp_image.py"), "verify-direct", str(direct_bin)],
                check=True,
            )

            # Packing a Direct Boot ELF into 0xE9 must be rejected because
            # Direct Boot startup copies .iram.text/.data from DROM LMAs.
            pack_res = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "esp_image.py"), "pack", str(elf), "-o", str(e9_bin)],
                capture_output=True,
                text=True,
            )
            assert pack_res.returncode != 0, "expected esp_image.py pack to reject Direct Boot ELF"
            print(f"ESP32-C3 {label}: OK (direct={direct_bin.stat().st_size} B)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
