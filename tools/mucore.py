#!/usr/bin/env python3
"""µcore CLI — initialize firmware projects, sync agent rules/skills, and check toolchains."""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


def repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


def _slugify(name: str) -> str:
    slug = re.sub(r"[^a-zA-Z0-9]+", "-", name.strip().lower()).strip("-")
    return slug or "firmware"


def _ident(name: str) -> str:
    ident = re.sub(r"[^a-zA-Z0-9]+", "_", name.strip().lower()).strip("_")
    if not ident or ident[0].isdigit():
        ident = "fw_" + ident
    return ident


def _posix_relpath(target_path: Path, start_dir: Path, fallback: str) -> str:
    try:
        rel = os.path.relpath(target_path.resolve(), start_dir.resolve())
    except ValueError:
        return fallback
    return rel.replace("\\", "/")


def _copy_tree_clean(src: Path, dst: Path) -> None:
    if dst.exists():
        shutil.rmtree(dst)
    if src.exists():
        shutil.copytree(src, dst)


def locate_arm_toolchain(root: Path | None = None) -> Path | None:
    base = (root or repo_root()).resolve()
    search_roots = [base, *list(base.parents)[:4]]
    for sr in search_roots:
        candidates = sorted(sr.glob("toolchains/arm-gnu-toolchain-*-arm-none-eabi/bin"), reverse=True)
        for c in candidates:
            if (c / "arm-none-eabi-gcc").exists():
                return c
        alt = sr / ".toolchains" / "arm-none-eabi" / "bin"
        if (alt / "arm-none-eabi-gcc").exists():
            return alt
    which = shutil.which("arm-none-eabi-gcc")
    return Path(which).parent if which else None


def locate_riscv_toolchain(root: Path | None = None) -> Path | None:
    base = (root or repo_root()).resolve()
    search_roots = [base, *list(base.parents)[:4]]
    for sr in search_roots:
        candidates = sorted(
            [*sr.glob("toolchains/riscv32-esp-elf-*/bin"), sr / "toolchains" / "riscv32-esp-elf" / "bin"],
            reverse=True,
        )
        for c in candidates:
            if (c / "riscv32-esp-elf-gcc").exists():
                return c
        alt = sr / ".toolchains" / "riscv32-esp-elf" / "bin"
        if (alt / "riscv32-esp-elf-gcc").exists():
            return alt
    which = shutil.which("riscv32-esp-elf-gcc")
    return Path(which).parent if which else None


def _tool_version(cmd: list[str]) -> str | None:
    try:
        out = subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True, timeout=5)
        first = next((line.strip() for line in out.splitlines() if line.strip()), "")
        return first or "ok"
    except (OSError, subprocess.SubprocessError):
        return None


def run_doctor(root: Path | None = None) -> dict[str, Any]:
    mc_root = (root or repo_root()).resolve()
    arm_bin = locate_arm_toolchain(mc_root)
    riscv_bin = locate_riscv_toolchain(mc_root)

    def _find_tool(name: str, arm: bool = False, riscv: bool = False) -> tuple[str | None, str | None]:
        if arm and arm_bin:
            exe = str(arm_bin / name)
        elif riscv and riscv_bin:
            exe = str(riscv_bin / name)
        else:
            exe = shutil.which(name)
        if not exe or not Path(exe).exists():
            return None, None
        ver = _tool_version([exe, "--version"])
        return exe, ver

    required = ["cmake", "python3", "git", "arm-none-eabi-gcc", "arm-none-eabi-objdump", "arm-none-eabi-nm"]
    optional = [
        "riscv32-esp-elf-gcc",
        "riscv32-esp-elf-objdump",
        "riscv32-esp-elf-nm",
        "esptool",
        "qemu-system-riscv32",
        "ninja",
        "make",
        "qemu-system-arm",
        "clang-format",
        "clang-tidy",
        "openocd",
        "JLinkExe",
    ]

    tools: dict[str, Any] = {}
    all_ok = True
    for name in required:
        exe, ver = _find_tool(name, arm=name.startswith("arm-none-eabi-"))
        ok = exe is not None and ver is not None
        if not ok:
            all_ok = False
        tools[name] = {"ok": ok, "required": True, "path": exe, "version": ver}
    for name in optional:
        exe, ver = _find_tool(name, riscv=name.startswith("riscv32-esp-elf-"))
        tools[name] = {"ok": exe is not None, "required": False, "path": exe, "version": ver}

    submodules = {
        "CMSIS_6": (mc_root / "third_party" / "CMSIS_6" / "CMSIS" / "Core" / "Include" / "cmsis_compiler.h").exists(),
        "cmsis-device-f3": (mc_root / "third_party" / "cmsis-device-f3" / "Include" / "stm32f3xx.h").exists(),
        "cmsis-device-f4": (mc_root / "third_party" / "cmsis-device-f4" / "Include" / "stm32f4xx.h").exists(),
        "cmsis-device-g4": (mc_root / "third_party" / "cmsis-device-g4" / "Include" / "stm32g4xx.h").exists(),
        "cmsis-device-h7": (mc_root / "third_party" / "cmsis-device-h7" / "Include" / "stm32h7xx.h").exists(),
        "esp-phy-lib": (mc_root / "third_party" / "esp-phy-lib" / "esp32c3" / "libphy.a").exists(),
        "esp32c3-headers": (mc_root / "third_party" / "esp32c3" / "include" / "soc" / "soc.h").exists(),
        "mubl": (mc_root / "third_party" / "mubl" / "app" / "mubl_app.h").exists(),
    }
    if not all(submodules.values()):
        all_ok = False

    return {
        "ok": all_ok,
        "mucore_root": str(mc_root),
        "arm_toolchain_dir": str(arm_bin) if arm_bin else None,
        "riscv_toolchain_dir": str(riscv_bin) if riscv_bin else None,
        "tools": tools,
        "submodules": submodules,
    }


def sync_agents(target_dir: Path | None = None, mucore_root: Path | None = None) -> dict[str, Any]:
    """Mirror canonical agents/ rules and skills into .agents/ (Antigravity) and .claude/ (Claude Code)."""
    root = (mucore_root or repo_root()).resolve()
    target = (target_dir or root).resolve()
    canonical = root / "agents"

    ag_dir = target / ".agents"
    ag_dir.mkdir(parents=True, exist_ok=True)
    _copy_tree_clean(canonical / "rules", ag_dir / "rules")
    _copy_tree_clean(canonical / "skills", ag_dir / "skills")

    cl_dir = target / ".claude"
    cl_dir.mkdir(parents=True, exist_ok=True)
    _copy_tree_clean(canonical / "rules", cl_dir / "rules")
    _copy_tree_clean(canonical / "skills", cl_dir / "skills")

    agents_md = target / "AGENTS.md"
    if not agents_md.exists() and (root / "AGENTS.md").exists():
        shutil.copy2(root / "AGENTS.md", agents_md)
    if agents_md.exists():
        header = "<!-- Auto-synced from AGENTS.md via `mucore.py sync-agents`. Edit AGENTS.md instead. -->\n\n"
        (target / "CLAUDE.md").write_text(header + agents_md.read_text(encoding="utf-8"), encoding="utf-8")

    skills = sorted(p.name for p in (ag_dir / "skills").iterdir() if p.is_dir())
    rules = sorted(p.name for p in (ag_dir / "rules").iterdir() if p.is_file())
    return {
        "target": str(target),
        "mucore_root": str(root),
        "rules_synced": rules,
        "skills_synced": skills,
        "antigravity_dir": str(ag_dir),
        "claude_dir": str(cl_dir),
    }


DEFAULT_MCUS = {
    "stm32f3": "STM32F302x8",
    "stm32f4": "STM32F446xx",
    "stm32g4": "STM32G431xx",
    "stm32h7": "STM32H743xx",
    "esp32c3": "ESP32C3",
    "gd32e230": "GD32E230F4",
}


def init_firmware_repo(
    target_dir: Path,
    project_name: str,
    board_slug: str,
    chip: str = "stm32f3",
    mcu_define: str | None = None,
    board_name: str | None = None,
    board_id: int | None = None,
    mucore_root: Path | None = None,
    mucore_url: str = "https://github.com/thiemar/mucore.git",
    add_submodule: bool = False,
    mucore_path_override: str | None = None,
    init_git: bool = True,
) -> dict[str, Any]:
    """Scaffold a new µcore firmware repository wired for host tests and target builds."""
    root = (mucore_root or repo_root()).resolve()
    target = target_dir.expanduser().resolve()
    proj_slug = _slugify(project_name)
    proj_ident = _ident(project_name)
    proj_upper = proj_ident.upper()
    b_slug = _slugify(board_slug)
    mtf_board = chip == "gd32e230" and b_slug == "mtf-02p"
    if mtf_board:
        mubl_board_dir = root / "third_party" / "mubl" / "boards" / "mtf-02p"
        if not (mubl_board_dir / "board.h").is_file():
            raise ValueError("MTF-02P board definition missing: initialize the pinned µBL submodule")
        metadata = dict(re.findall(
            r'^#define (MUBL_BOARD_NAME|MUBL_BOARD_ID) +("?[\w.-]+"?)',
            (mubl_board_dir / "board.h").read_text(encoding="utf-8"), re.MULTILINE,
        ))
        profile_name = metadata["MUBL_BOARD_NAME"].strip('"')
        profile_id = int(metadata["MUBL_BOARD_ID"], 0)
        if board_name not in (None, profile_name) or board_id not in (None, profile_id):
            raise ValueError(f"MTF-02P uses board name {profile_name} and ID {profile_id}")
        board_name, board_id = profile_name, profile_id
        mcu_define = mcu_define or "GD32E230F8"
        if not mcu_define.startswith("GD32E230F8"):
            raise ValueError("MTF-02P uses the GD32E230F8 memory layout")
    default_bootloader = "mubl" if mtf_board else {"esp32c3": "esp", "gd32e230": "none"}.get(chip, "mubl")
    dc_board_name = board_name or f"com.thiemar.{proj_slug}-v1"
    board_id = 3099 if board_id is None else board_id
    magic_chars = (proj_upper + "XXXX")[:4]
    config_magic_hex = "0x" + "".join(f"{ord(c):02X}" for c in magic_chars) + "U"

    toolchain_name = "riscv32-esp-elf.cmake" if chip == "esp32c3" else "arm-none-eabi.cmake"
    if mucore_path_override:
        mucore_cmake_dir = mucore_path_override
        if Path(mucore_path_override).is_absolute():
            mucore_toolchain_file = f"{mucore_path_override.rstrip('/')}/cmake/{toolchain_name}"
        else:
            mucore_toolchain_file = f"${{sourceDir}}/{mucore_path_override.rstrip('/')}/cmake/{toolchain_name}"
    else:
        mucore_cmake_dir = "third_party/mucore"
        mucore_toolchain_file = f"${{sourceDir}}/third_party/mucore/cmake/{toolchain_name}"

    mucore_rel = _posix_relpath(root, target, fallback="../mucore")

    mcu_define = mcu_define or DEFAULT_MCUS[chip]
    mubl_family_lower = chip.removeprefix("stm32") if chip.startswith("stm32") else chip

    replacements = {
        "{{PROJECT_NAME}}": project_name,
        "{{PROJECT_SLUG}}": proj_slug,
        "{{PROJECT_IDENT}}": proj_ident,
        "{{PROJECT_UPPER}}": proj_upper,
        "{{BOARD_SLUG}}": b_slug,
        "{{CHIP}}": chip,
        "{{DEFAULT_BOOTLOADER}}": default_bootloader,
        "{{FIRMWARE_PRESETS}}": b_slug if chip == "gd32e230" and not mtf_board else f"{b_slug}, {b_slug}-swd",
        "{{MUBL_FAMILY_LOWER}}": mubl_family_lower,
        "{{MCU_DEFINE}}": mcu_define,
        "{{BOARD_NAME}}": dc_board_name,
        "{{BOARD_ID}}": str(board_id),
        "{{CONFIG_MAGIC_HEX}}": config_magic_hex,
        "{{CONFIG_MAGIC_ASCII}}": magic_chars,
        "{{MUCORE_CMAKE_DIR}}": mucore_cmake_dir,
        "{{MUCORE_TOOLCHAIN_FILE}}": mucore_toolchain_file,
        "{{MUCORE_REL}}": mucore_rel,
        "{{MUCORE_URL}}": mucore_url,
    }

    if chip == "gd32e230":
        # Density digit in the GD32E230xx datasheet ordering code, e.g. F8 or F8P6.
        part = re.fullmatch(r"GD32E230[CFGK]([468])(?:[PTUV][67](?:TR)?)?", mcu_define)
        if not part:
            raise ValueError(f"Unrecognized GD32E230 part {mcu_define!r}; specify a part such as GD32E230F8P6")
        flash_kib, ram_kib = {"4": (16, 4), "6": (32, 6), "8": (64, 8)}[part[1]]
        replacements.update({"{{FLASH_KIB}}": str(flash_kib), "{{RAM_KIB}}": str(ram_kib)})

    template_dir = root / "templates" / "firmware"
    target.mkdir(parents=True, exist_ok=True)
    created_files: list[str] = []

    for src in sorted(template_dir.rglob("*")):
        rel_raw = str(src.relative_to(template_dir))
        if chip in ("esp32c3", "gd32e230") and rel_raw.endswith("openocd.cfg.tmpl"):
            continue
        if chip in ("esp32c3", "gd32e230") and not mtf_board and rel_raw.endswith("board.mk.tmpl"):
            continue
        if chip == "gd32e230":
            if rel_raw in ("src/app/app.hpp.tmpl", "src/app/can_task.cpp.tmpl",
                           "src/app/status_task.cpp.tmpl", "tools/gen_dronecan.sh.tmpl"):
                continue
            override = root / "templates" / "gd32e230" / rel_raw
            if mtf_board and rel_raw.endswith(("/mubl/board.h.tmpl", "/mubl/board.mk.tmpl")):
                src = mubl_board_dir / src.name.removesuffix(".tmpl")
            # The shared µBL quickstart and presets also cover the standalone SWD build.
            elif override.is_file() and not (mtf_board and rel_raw in ("CMakePresets.json.tmpl", "README.md.tmpl")):
                src = override
        rel_str = rel_raw
        for k, v in replacements.items():
            rel_str = rel_str.replace(k, v)
        if rel_str.endswith(".tmpl"):
            rel_str = rel_str[:-5]
        dst = target / rel_str
        if src.is_dir():
            dst.mkdir(parents=True, exist_ok=True)
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        try:
            text = src.read_text(encoding="utf-8")
            for k, v in replacements.items():
                text = text.replace(k, v)
            dst.write_text(text, encoding="utf-8")
            if src.suffix == ".sh" or dst.suffix == ".sh":
                dst.chmod(dst.stat().st_mode | 0o111)
        except UnicodeDecodeError:
            shutil.copy2(src, dst)
        created_files.append(rel_str)

    if chip == "esp32c3":
        # Replace STM32-specific board files and presets with ESP32-C3 Direct Boot defaults
        # while keeping boards/<board>/mubl/board.h as the single source of truth for board
        # identity, flash partitions, SRAM split, and pin assignments.
        (target / "boards" / b_slug / "mubl" / "board.h").write_text(
            "/*\n"
            f" * Board identity and flash/RAM memory map for {b_slug}\n"
            f" * ({dc_board_name}). Single source of truth for board identity,\n"
            " * flash partitions, RAM layout, and pin assignments.\n"
            " *\n"
            " * TODO: Verify every pin and flash partition against the board schematic.\n"
            " */\n"
            "#ifndef MUBL_BOARD_H\n"
            "#define MUBL_BOARD_H\n\n"
            f'#define MUBL_BOARD_NAME "{dc_board_name}"\n'
            f"#define MUBL_BOARD_ID {board_id}\n"
            "#define MUBL_HW_VERSION_MAJOR 1\n"
            "#define MUBL_HW_VERSION_MINOR 0\n\n"
            "/* External SPI flash layout (4 MiB; top 64 KiB reserved for config/PHY). */\n"
            "#define MUCORE_FLASH_TOTAL_SIZE (4096 * 1024)\n"
            "#define MUCORE_CONFIG_FLASH_ORIGIN 0x3F0000\n"
            "#define MUCORE_CONFIG_FLASH_SECTORS 2\n"
            "#define MUCORE_CONFIG_FLASH_SIZE (MUCORE_CONFIG_FLASH_SECTORS * 4096)\n"
            "#define MUCORE_APP_FLASH_SIZE MUCORE_CONFIG_FLASH_ORIGIN\n\n"
            "/* On-chip SRAM partition (368 KiB usable across IRAM + DRAM;\n"
            " * 16 KiB ICache + 16 KiB ROM reserved). */\n"
            "#define MUCORE_SRAM_USABLE_SIZE 0x5C000\n"
            "#define MUCORE_IRAM_SIZE_NO_WIFI (32 * 1024)\n"
            "#define MUCORE_IRAM_SIZE_WIFI (64 * 1024)\n"
            "#define MUCORE_MIN_STACK_SIZE (8 * 1024)\n\n"
            "/* Default wiring matches Seeed Studio XIAO ESP32-C3 + TJA1051. */\n"
            "#define MUCORE_PIN_CAN_TX 6\n"
            "#define MUCORE_PIN_CAN_RX 7\n"
            "#define MUCORE_PIN_CAN_SILENT 5\n\n"
            "#endif /* MUBL_BOARD_H */\n",
            encoding="utf-8",
        )
        (target / "boards" / b_slug / "board.cmake").write_text(
            f"# ESP32-C3 board definition for {b_slug} ({dc_board_name}).\n"
            f"# Identity and memory map are defined once in boards/{b_slug}/mubl/board.h.\n"
            f"set({proj_upper}_CHIP esp32c3)\n"
            f"set({proj_upper}_DEVICE {mcu_define})\n"
            f'option({proj_upper}_HAS_WIFI "Enable bare-metal libphy.a + open Wi-Fi MAC/STA" OFF)\n',
            encoding="utf-8",
        )
        (target / "boards" / b_slug / "board.cpp").write_text(
            f"// ESP32-C3 board support package for {b_slug} ({dc_board_name}).\n"
            f"// Identity, flash partitions, and pins live in boards/{b_slug}/mubl/board.h.\n"
            '#include "board/board.hpp"\n\n'
            '#include "mubl/board.h"\n'
            '#include "mucore/chip/esp32c3/chip.hpp"\n'
            '#include "mucore/chip/esp32c3/peripherals.hpp"\n\n'
            f"namespace {proj_ident}::board {{\n\n"
            "namespace {\n\n"
            "using namespace mucore::esp32c3;\n\n"
            "constexpr Pin pin_can_tx{MUCORE_PIN_CAN_TX};          // XIAO D4\n"
            "constexpr Pin pin_can_rx{MUCORE_PIN_CAN_RX};          // XIAO D5\n"
            "constexpr Pin pin_can_silent{MUCORE_PIN_CAN_SILENT};  // XIAO D3 (TJA1051 S)\n\n"
            "UsbSerialJtag usb_console;\n"
            "TwaiCan can_bus(pin_can_rx, pin_can_tx, pin_can_silent, true);\n"
            "SpiFlashStorage config_flash(MUCORE_CONFIG_FLASH_ORIGIN,\n"
            "                             MUCORE_CONFIG_FLASH_SECTORS);\n\n"
            "const Description board_desc = {\n"
            f'    "{b_slug}",\n'
            "    &can_bus,\n"
            "    &config_flash,\n"
            "};\n\n"
            "}  // namespace\n\n"
            "void init() {\n"
            "  clock::init(ClockConfig{40U, 160U});\n"
            "  timebase::init();\n"
            "  usb_console.init();\n"
            "}\n\n"
            "void start_tick() { timebase::start_tick(); }\n\n"
            "const Description& describe() { return board_desc; }\n\n"
            "void set_can_rx_wakeup(void (*fn)()) { can_bus.set_wakeup(fn); }\n\n"
            "bool hse_active() { return true; }\n\n"
            f"}}  // namespace {proj_ident}::board\n",
            encoding="utf-8",
        )
        presets_obj = {
            "version": 6,
            "configurePresets": [
                {
                    "name": "host",
                    "displayName": "Host unit tests (ASan + UBSan)",
                    "generator": "Unix Makefiles",
                    "binaryDir": "${sourceDir}/build/host",
                    "cacheVariables": {
                        f"{proj_upper}_BOARD": "host",
                        "CMAKE_BUILD_TYPE": "Debug",
                    },
                },
                {
                    "name": b_slug,
                    "displayName": f"{project_name} ({b_slug}, {mcu_define}, Direct Boot)",
                    "generator": "Unix Makefiles",
                    "toolchainFile": mucore_toolchain_file,
                    "binaryDir": f"${{sourceDir}}/build/{b_slug}",
                    "cacheVariables": {
                        f"{proj_upper}_BOARD": b_slug,
                        f"{proj_upper}_BOOTLOADER": "esp",
                        "CMAKE_BUILD_TYPE": "MinSizeRel",
                    },
                },
            ],
            "buildPresets": [
                {"name": "host", "configurePreset": "host"},
                {"name": b_slug, "configurePreset": b_slug},
            ],
            "testPresets": [
                {"name": "host", "configurePreset": "host", "output": {"outputOnFailure": True}},
            ],
        }
        (target / "CMakePresets.json").write_text(json.dumps(presets_obj, indent=2) + "\n", encoding="utf-8")

    sync_res = sync_agents(target_dir=target, mucore_root=root)

    git_initialized = False
    if init_git and not (target / ".git").exists():
        subprocess.run(["git", "-C", str(target), "init", "-b", "main"], check=True, capture_output=True)
        git_initialized = True

    submodule_added = False
    if add_submodule and (target / ".git").exists():
        sub_dst = target / "third_party" / "mucore"
        if not sub_dst.exists():
            subprocess.run(
                ["git", "-C", str(target), "submodule", "add", mucore_url, "third_party/mucore"],
                check=True,
                capture_output=True,
            )
            submodule_added = True

    return {
        "project_name": project_name,
        "project_ident": proj_ident,
        "board_slug": b_slug,
        "board_name": dc_board_name,
        "board_id": board_id,
        "chip": chip,
        "mcu_define": mcu_define,
        "target_dir": str(target),
        "created_files": sorted(created_files),
        "agents_sync": sync_res,
        "git_initialized": git_initialized,
        "submodule_added": submodule_added,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="mucore", description="µcore embedded firmware platform CLI")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_doc = sub.add_parser("doctor", help="Verify native toolchains and µcore submodules")
    p_doc.add_argument("--json-out", action="store_true", help="Emit raw JSON report")

    p_sync = sub.add_parser("sync-agents", help="Sync canonical agents/ rules & skills to .agents/ and .claude/")
    p_sync.add_argument("--target", type=Path, default=None, help="Target repository directory (default: µcore root)")

    p_init = sub.add_parser("init", help="Initialize a new firmware project wired to µcore")
    p_init.add_argument("target_dir", type=Path, help="Destination repository path")
    p_init.add_argument("--name", required=True, help="Firmware project name (e.g. 'barometer' or 'Power Monitor')")
    p_init.add_argument("--board", required=True, help="Initial board directory slug (e.g. 'baro001-r1')")
    p_init.add_argument(
        "--chip",
        default="stm32f3",
        choices=DEFAULT_MCUS,
        help="MCU family (default: stm32f3)",
    )
    p_init.add_argument(
        "--mcu",
        default=None,
        help="CMSIS device define (default derived from --chip)",
    )
    p_init.add_argument("--board-name", default=None, help="DroneCAN hardware name (default: com.thiemar.<slug>-v1)")
    p_init.add_argument("--board-id", type=int, help="Numeric µBL/ArduPilot board ID (board profile or 3099)")
    p_init.add_argument("--mucore-url", default="https://github.com/thiemar/mucore.git", help="Git URL for submodule")
    p_init.add_argument("--submodule", action="store_true", help="Run `git submodule add` for third_party/mucore")
    p_init.add_argument("--mucore-path", default=None, help="Override path passed to add_subdirectory() in CMakeLists.txt")
    p_init.add_argument("--no-git", action="store_true", help="Do not run `git init`")

    args = ap.parse_args(argv)

    if args.cmd == "doctor":
        rep = run_doctor()
        if args.json_out:
            print(json.dumps(rep, indent=2))
        else:
            print(f"µcore root: {rep['mucore_root']}")
            print(f"ARM toolchain: {rep['arm_toolchain_dir'] or 'not found'}")
            print(f"RISC-V toolchain: {rep['riscv_toolchain_dir'] or 'not found'}")
            print("\nTools:")
            for name, info in rep["tools"].items():
                mark = "OK  " if info["ok"] else ("MISS" if info["required"] else "OPT ")
                print(f"  [{mark}] {name:<22} {info['version'] or 'not found'}")
            print("\nSubmodules:")
            for name, ok in rep["submodules"].items():
                print(f"  [{'OK  ' if ok else 'MISS'}] {name}")
        return 0 if rep["ok"] else 1

    if args.cmd == "sync-agents":
        res = sync_agents(target_dir=args.target)
        print(json.dumps(res, indent=2))
        return 0

    if args.cmd == "init":
        try:
            res = init_firmware_repo(
                target_dir=args.target_dir,
                project_name=args.name,
                board_slug=args.board,
                chip=args.chip,
                mcu_define=args.mcu,
                board_name=args.board_name,
                board_id=args.board_id,
                mucore_url=args.mucore_url,
                add_submodule=args.submodule,
                mucore_path_override=args.mucore_path,
                init_git=not args.no_git,
            )
        except ValueError as error:
            p_init.error(str(error))
        print(json.dumps(res, indent=2))
        return 0

    return 2


if __name__ == "__main__":
    sys.exit(main())
