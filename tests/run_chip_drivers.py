#!/usr/bin/env python3
"""Compile every Cortex-M chip layer for each supported device with µcore's strict warnings.

Register names and interrupt lines differ between devices of one family, and only the scaffold
defaults are linked elsewhere, so this catches a driver that does not build for another part.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
CHIP_DIR = MUCORE_ROOT / "src" / "mucore" / "chip"
SKIP_EXIT_CODE = 77  # SKIP_RETURN_CODE in tests/CMakeLists.txt

M4F = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
CHIPS = {
    "stm32f3": (M4F, "cmsis-device-f3", ["STM32F302x8", "STM32F303xC", "STM32F303xE"]),
    "stm32f4": (M4F, "cmsis-device-f4",
                ["STM32F405xx", "STM32F407xx", "STM32F412Zx", "STM32F413xx", "STM32F429xx",
                 "STM32F446xx", "STM32F469xx"]),
    "stm32g4": (M4F, "cmsis-device-g4",
                ["STM32G411xB", "STM32G414xx", "STM32G431xx", "STM32G473xx", "STM32G474xx",
                 "STM32G491xx"]),
    "stm32h7": (["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard"],
                "cmsis-device-h7", ["STM32H723xx", "STM32H725xx", "STM32H743xx", "STM32H753xx"]),
    "gd32e230": (["-mcpu=cortex-m23", "-mthumb", "-mfloat-abi=soft"], None, ["GD32E230F4"]),
}


def warning_flags() -> list[str]:
    text = (MUCORE_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    m = re.search(r"set\(MUCORE_WARNINGS\s+(.*?)\s+CACHE", text, re.S)
    assert m is not None
    return m.group(1).split()


def main() -> int:
    gxx = shutil.which("arm-none-eabi-g++")
    if gxx is None:
        print("SKIP: arm-none-eabi-g++ not found on PATH")
        return 1 if "--require-toolchain" in sys.argv[1:] else SKIP_EXIT_CODE

    third_party = MUCORE_ROOT / "third_party"
    base = [gxx, "-std=c++17", "-Os", "-fno-exceptions", "-fno-rtti", "-fno-threadsafe-statics",
            "-ffunction-sections", "-fdata-sections", "-fno-common", "-Werror", *warning_flags(),
            "-I", str(MUCORE_ROOT / "src"), "-I", str(MUCORE_ROOT / "tests" / "chip_drivers"),
            "-isystem", str(third_party / "CMSIS_6" / "CMSIS" / "Core" / "Include")]

    jobs: list[tuple[str, list[str]]] = []
    for chip, (cpu, cmsis, devices) in CHIPS.items():
        sources = sorted((CHIP_DIR / chip).glob("*.cpp"))
        sources += sorted((MUCORE_ROOT / "src" / "mucore" / "arch" / "cortex_m").glob("*.cpp"))
        for device in devices:
            no_usb = device in ("STM32G411xB", "STM32G414xx")
            args = [*base, *cpu, "-I", str(CHIP_DIR / chip), f"-D{device}"]
            if cmsis is not None:
                args += ["-isystem", str(third_party / cmsis / "Include")]
            for src in sources:
                if no_usb and src.name == "usb.cpp":
                    continue
                jobs.append((f"{device}: {src.relative_to(MUCORE_ROOT)}",
                             [*args, "-c", str(src), "-o", os.devnull]))

    def run(job: tuple[str, list[str]]) -> str | None:
        name, cmd = job
        res = subprocess.run(cmd, capture_output=True, text=True)
        return None if res.returncode == 0 else f"FAIL {name}\n{res.stderr}"

    with ThreadPoolExecutor(max_workers=os.cpu_count() or 2) as pool:
        failures = [f for f in pool.map(run, jobs) if f is not None]
    for failure in failures:
        print(failure, file=sys.stderr)
    print(f"{len(jobs) - len(failures)}/{len(jobs)} chip driver compilations passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
