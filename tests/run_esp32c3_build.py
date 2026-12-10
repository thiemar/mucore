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
        return 0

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
            e9_bin = bdir / "xiao_bringup_e9.bin"
            assert elf.is_file() and direct_bin.is_file()

            # Also verify 0xE9 packing and validation round-trip.
            subprocess.run(
                [sys.executable, str(TOOLS_DIR / "esp_image.py"), "pack", str(elf), "-o", str(e9_bin)],
                check=True,
            )
            subprocess.run(
                [sys.executable, str(TOOLS_DIR / "esp_image.py"), "verify-e9", str(e9_bin)],
                check=True,
            )
            print(f"ESP32-C3 {label}: OK (direct={direct_bin.stat().st_size} B, e9={e9_bin.stat().st_size} B)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
