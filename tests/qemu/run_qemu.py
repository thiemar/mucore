#!/usr/bin/env python3
"""Build and execute µcore's bare-metal Cortex-M4F verification suite under QEMU."""

from __future__ import annotations

import argparse
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent.parent
QEMU_DIR = Path(__file__).resolve().parent
TOOLS_DIR = MUCORE_ROOT / "tools"
MUBL_DIR = MUCORE_ROOT / "third_party" / "mubl"
CMSIS_INC = MUCORE_ROOT / "third_party" / "CMSIS_6" / "CMSIS" / "Core" / "Include"
AP_DESC_MAGIC = bytes([0x40, 0xA2, 0xE4, 0xF1, 0x64, 0x68, 0x91, 0x06])


def _find_arm_bin() -> Path | None:
    search_roots = [MUCORE_ROOT, *list(MUCORE_ROOT.parents)[:4]]
    for sr in search_roots:
        for cand in sorted(sr.glob("toolchains/arm-gnu-toolchain-*-arm-none-eabi/bin"), reverse=True):
            if (cand / "arm-none-eabi-g++").exists():
                return cand
        alt = sr / ".toolchains" / "arm-none-eabi" / "bin"
        if (alt / "arm-none-eabi-g++").exists():
            return alt
    which = shutil.which("arm-none-eabi-g++")
    return Path(which).parent if which else None


def _find_qemu() -> str | None:
    which = shutil.which("qemu-system-arm")
    if which:
        return which
    for sr in [MUCORE_ROOT, *list(MUCORE_ROOT.parents)[:4]]:
        for rel in (
            ".toolchains/qemu-arm/bin/qemu-system-arm",
            ".toolchains/xpack-qemu-arm-9.2.4-1/bin/qemu-system-arm",
        ):
            p = sr / rel
            if p.exists():
                return str(p)
        for cand in sorted(sr.glob(".toolchains/xpack-qemu-arm-*/bin/qemu-system-arm"), reverse=True):
            if cand.exists():
                return str(cand)
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--timeout", type=int, default=20, help="QEMU execution timeout in seconds")
    args = ap.parse_args()

    arm_bin = _find_arm_bin()
    if arm_bin is None:
        print("ERROR: arm-none-eabi-g++ not found", file=sys.stderr)
        return 1
    qemu = _find_qemu()
    if qemu is None:
        print("ERROR: qemu-system-arm not found", file=sys.stderr)
        return 1

    gxx = str(arm_bin / "arm-none-eabi-g++")
    objcopy = str(arm_bin / "arm-none-eabi-objcopy")
    objdump = str(arm_bin / "arm-none-eabi-objdump")
    nm = str(arm_bin / "arm-none-eabi-nm")

    sources = [
        MUCORE_ROOT / "src" / "mucore" / "arch" / "cortex_m" / "startup.cpp",
        MUCORE_ROOT / "src" / "mucore" / "arch" / "cortex_m" / "irq.cpp",
        MUCORE_ROOT / "src" / "mucore" / "arch" / "cortex_m" / "fault.cpp",
        MUCORE_ROOT / "src" / "mucore" / "arch" / "cortex_m" / "sched_backend.cpp",
        MUCORE_ROOT / "src" / "mucore" / "core" / "crc.cpp",
        MUCORE_ROOT / "src" / "mucore" / "core" / "scheduler.cpp",
        MUCORE_ROOT / "src" / "mucore" / "mubl" / "mubl.cpp",
        QEMU_DIR / "main.cpp",
    ]

    with tempfile.TemporaryDirectory(prefix="mucore-qemu-") as tmp:
        t = Path(tmp)
        elf = t / "mucore_qemu.elf"
        bin_path = t / "mucore_qemu.bin"
        desc_path = t / "app_descriptor.bin"

        cmd = [
            gxx,
            "-std=c++17",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-mfloat-abi=hard",
            "-Os",
            "-g",
            "-ffunction-sections",
            "-fdata-sections",
            "-fno-common",
            "-fno-math-errno",
            "-fno-exceptions",
            "-fno-rtti",
            "-fno-threadsafe-statics",
            "-fno-use-cxa-atexit",
            "-Wall",
            "-Wextra",
            "-Wpedantic",
            "-Wshadow",
            "-Wconversion",
            "-Wno-sign-conversion",
            "-Wdouble-promotion",
            "-Werror",
            f"-I{QEMU_DIR}",
            f"-I{MUCORE_ROOT / 'src'}",
            f"-I{CMSIS_INC}",
            f"-I{MUBL_DIR / 'app'}",
            f"-I{MUBL_DIR / 'src'}",
            "-DMUCORE_APP_VERSION_MAJOR=1",
            "-DMUCORE_APP_VERSION_MINOR=0",
            "-DMUCORE_APP_GIT_HASH=0xCAFEBABEU",
            f"-T{QEMU_DIR / 'qemu_mps2.ld'}",
            "-nostartfiles",
            "--specs=nano.specs",
            "--specs=nosys.specs",
            "-Wl,--gc-sections",
            "-Wl,--no-warn-rwx-segments",
            *[str(s) for s in sources],
            "-lm",
            "-o",
            str(elf),
        ]
        subprocess.run(cmd, check=True)

        # Static ELF verification (single-precision float only + fault vectors + boundaries).
        subprocess.run([sys.executable, str(TOOLS_DIR / "check_float_only.py"), "--objdump", objdump, str(elf)], check=True)
        subprocess.run(
            [sys.executable, str(TOOLS_DIR / "check_fault_vectors.py"), "--objdump", objdump, "--nm", nm, str(elf)],
            check=True,
        )

        # Extract binary, stamp µBL descriptor, verify stamped image, and patch stamped
        # .app_descriptor back into ELF so QEMU observes the real stamped image_crc in ROM.
        subprocess.run([objcopy, "-O", "binary", str(elf), str(bin_path)], check=True)
        subprocess.run([sys.executable, str(MUBL_DIR / "tools" / "mubl_image.py"), "stamp", str(bin_path)], check=True)
        subprocess.run(
            [
                sys.executable,
                str(TOOLS_DIR / "check_firmware.py"),
                "--nm",
                nm,
                "--elf",
                str(elf),
                "--bin",
                str(bin_path),
                "--flash-origin",
                "0x00000000",
                "--flash-size",
                "256K",
                "--ram-origin",
                "0x20000100",
                "--ram-size",
                "65280",
                "--min-stack",
                "2048",
                "--board-id",
                "3999",
            ],
            check=True,
        )

        stamped = bin_path.read_bytes()
        off = stamped.find(AP_DESC_MAGIC, 8)
        if off < 0:
            print("ERROR: stamped descriptor magic not found", file=sys.stderr)
            return 1
        crc1, crc2 = struct.unpack_from("<II", stamped, off + 8)
        expected_crc = (crc2 << 32) | crc1
        desc_path.write_bytes(stamped[off : off + 36])
        subprocess.run(
            [objcopy, "--update-section", f".app_descriptor={desc_path}", str(elf)],
            check=True,
        )

        # Execute on QEMU ARM MPS2 AN386 (Cortex-M4F).
        qemu_cmd = [
            qemu,
            "-M",
            "mps2-an386",
            "-cpu",
            "cortex-m4",
            "-nographic",
            "-monitor",
            "none",
            "-serial",
            "none",
            "-semihosting-config",
            "enable=on,target=native",
            "-kernel",
            str(elf),
        ]
        res = subprocess.run(qemu_cmd, capture_output=True, text=True, timeout=args.timeout)
        output = res.stdout + res.stderr
        sys.stdout.write(output)
        if res.returncode != 0:
            print(f"ERROR: QEMU exited with code {res.returncode}", file=sys.stderr)
            return 1
        if "QEMU_VERIFY_PASS" not in output:
            print("ERROR: missing QEMU_VERIFY_PASS sentinel", file=sys.stderr)
            return 1
        m = re.search(r"IMAGE_CRC=(0x[0-9a-fA-F]{16})", output)
        if not m:
            print("ERROR: missing IMAGE_CRC output from QEMU", file=sys.stderr)
            return 1
        observed_crc = int(m.group(1), 16)
        if observed_crc != expected_crc:
            print(
                f"ERROR: QEMU mubl::image_crc()={observed_crc:#018x} != stamped {expected_crc:#018x}",
                file=sys.stderr,
            )
            return 1
        print(f"QEMU verification OK (stamped image_crc={observed_crc:#018x})")
        return 0


if __name__ == "__main__":
    sys.exit(main())
