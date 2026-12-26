"""End-to-end tests for tools/mucore.py (doctor, sync-agents, init + host & ARM builds)."""

from __future__ import annotations

import base64
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
MUCORE_CLI = MUCORE_ROOT / "tools" / "mucore.py"


class MucoreCliTest(unittest.TestCase):
    def test_doctor_and_sync_agents(self) -> None:
        out = subprocess.check_output(
            [sys.executable, str(MUCORE_CLI), "doctor", "--json-out"],
            text=True,
        )
        rep = json.loads(out)
        self.assertTrue(rep["ok"], msg=f"doctor failed: {out}")
        self.assertTrue(all(rep["submodules"].values()))

    def test_init_builds_host_and_arm(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mucore-init-test-") as tmp:
            proj = Path(tmp) / "demo-sensor"
            res_out = subprocess.check_output(
                [
                    sys.executable,
                    str(MUCORE_CLI),
                    "init",
                    str(proj),
                    "--name",
                    "demo-sensor",
                    "--board",
                    "demo001-r1",
                    "--board-id",
                    "3098",
                    "--mucore-path",
                    str(MUCORE_ROOT),
                    "--no-git",
                ],
                text=True,
            )
            res = json.loads(res_out)
            self.assertEqual(res["project_ident"], "demo_sensor")
            self.assertTrue((proj / ".agents" / "skills" / "new-firmware-project" / "SKILL.md").exists())
            self.assertTrue((proj / ".claude" / "rules" / "firmware-invariants.md").exists())
            self.assertTrue((proj / "CLAUDE.md").exists())

            self.assertTrue((proj / "CMakePresets.json").exists())
            self.assertTrue((proj / ".clang-format").exists())
            self.assertTrue((proj / ".clang-tidy").exists())
            self.assertTrue((proj / ".github" / "workflows" / "ci.yml").exists())

            # 1. Host build + ctest (ASan + UBSan) via CMake preset
            subprocess.run(["cmake", "--preset", "host"], cwd=str(proj), check=True)
            subprocess.run(["cmake", "--build", "--preset", "host"], cwd=str(proj), check=True)
            subprocess.run(["ctest", "--preset", "host"], cwd=str(proj), check=True)

            # 2. Target STM32F3 firmware + µBL bootloader + static checks via preset
            subprocess.run(["cmake", "--preset", "demo001-r1"], cwd=str(proj), check=True)
            subprocess.run(["cmake", "--build", "--preset", "demo001-r1"], cwd=str(proj), check=True)
            arm_build = proj / "build" / "demo001-r1"
            self.assertTrue((arm_build / "demo_sensor.elf").exists())
            self.assertTrue((arm_build / "demo_sensor.bin").exists())
            self.assertTrue((arm_build / "demo_sensor.apj").exists())
            self.assertTrue((arm_build / "mubl.bin").exists())
            self.assertTrue((arm_build / "demo_sensor-combined.bin").exists())

            # 3. SWD (no bootloader) preset
            subprocess.run(["cmake", "--preset", "demo001-r1-swd"], cwd=str(proj), check=True)
            subprocess.run(["cmake", "--build", "--preset", "demo001-r1-swd"], cwd=str(proj), check=True)
            self.assertTrue((proj / "build" / "demo001-r1-swd" / "demo_sensor.elf").exists())

    @staticmethod
    def _symbols(elf: Path, nm: str = "arm-none-eabi-nm") -> dict[str, int]:
        lines = subprocess.check_output([nm, str(elf)], text=True).splitlines()
        return {f[2]: int(f[0], 16) for f in (line.split() for line in lines) if len(f) == 3}

    def _build_stm32(self, tmp: Path, chip: str, layout: str) -> dict[str, tuple[int, int]]:
        """Scaffold `chip`, build its µBL or SWD preset and return the linked memory regions."""
        proj = tmp / f"{chip}-{layout}"
        res = json.loads(subprocess.check_output(
            [sys.executable, str(MUCORE_CLI), "init", str(proj), "--name", "node", "--board", "node-r1",
             "--chip", chip, "--board-name", "org.example.node-v2", "--mucore-path", str(MUCORE_ROOT),
             "--no-git"], text=True))
        board_h = (proj / "boards" / "node-r1" / "mubl" / "board.h").read_text(encoding="utf-8")
        self.assertIn('#define MUBL_BOARD_NAME "org.example.node-v2"', board_h)
        self.assertIn(f"{chip}x.cfg", (proj / "boards" / "node-r1" / "openocd.cfg").read_text())
        self.assertNotIn("{{", "".join(p.read_text(encoding="utf-8")
                                       for p in (proj / "boards").rglob("*") if p.is_file()))

        preset = "node-r1" if layout == "mubl" else "node-r1-swd"
        for cmd in (["cmake", "--preset", preset], ["cmake", "--build", "--preset", preset]):
            out = subprocess.run(cmd, cwd=proj, capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, msg=f"{chip} {preset}: {out.stdout}{out.stderr}")
        build = proj / "build" / preset
        self.assertTrue((build / "node.elf").is_file())
        if layout == "mubl":
            app = (build / "node.bin").read_bytes()
            boot = (build / "mubl.bin").read_bytes()
            combined = (build / "node-combined.bin").read_bytes()
            offset = struct.unpack_from("<I", app, 4)[0] - 0x08000000
            self.assertEqual(combined[:len(boot)], boot)
            self.assertEqual(combined[-len(app):], app)
            # The reset vector must point into the application where the combined image puts it.
            self.assertTrue(len(combined) - len(app) <= offset < len(combined), msg=res["chip"])
            self.assertTrue((build / "org.example.node-v2-1.0-1.0.00000000.bin").is_file())
            # µBL runs before the application can read the fault record, and clears its own .bss.
            record = [addr for name, addr in self._symbols(build / "node.elf").items() if "retained" in name]
            self.assertEqual(len(record), 1)
            self.assertGreaterEqual(record[0], self._symbols(build / "mubl" / "mubl.elf")["_ebss"])
        link_map = (build / "node.map").read_text(encoding="utf-8")
        return {name: (int(origin, 16), int(size, 16)) for name, origin, size in
                re.findall(r"^(\w+)\s+(0x\w+)\s+(0x\w+)\s+\w+$", link_map, re.MULTILINE)}

    def test_init_stm32_families_build(self) -> None:
        flash = 0x08000000
        expected = {
            ("stm32f4", "mubl"): {"FLASH": (flash + 0xC000, 464 * 1024),
                                  "RAM": (0x20000100, 128 * 1024 - 128 - 256),
                                  "NOINIT": (0x2001FF80, 128)},
            ("stm32f4", "swd"): {"FLASH_VECTORS": (flash, 16 * 1024),
                                 "FLASH": (flash + 0xC000, 464 * 1024),
                                 "RAM": (0x20000000, 128 * 1024 - 128),
                                 "NOINIT": (0x2001FF80, 128)},
            ("stm32g4", "mubl"): {"FLASH": (flash + 0x4000, 108 * 1024),
                                  "CONFIG_FLASH": (flash + 0x1F000, 4 * 1024),
                                  "RAM": (0x20000100, 32 * 1024 - 256)},
            ("stm32g4", "swd"): {"FLASH": (flash, 124 * 1024),
                                 "CONFIG_FLASH": (flash + 0x1F000, 4 * 1024),
                                 "RAM": (0x20000000, 32 * 1024)},
            ("stm32h7", "mubl"): {"FLASH": (flash + 0x20000, 1920 * 1024),
                                  "DTCM": (0x20000100, 128 * 1024 - 256)},
            ("stm32h7", "swd"): {"FLASH": (flash, 2048 * 1024),
                                 "DTCM": (0x20000000, 128 * 1024)},
        }
        with tempfile.TemporaryDirectory(prefix="mucore-init-stm32-") as tmp, \
                ThreadPoolExecutor(max_workers=os.cpu_count() or 2) as pool:
            builds = {key: pool.submit(self._build_stm32, Path(tmp), *key) for key in expected}
            for key, regions in expected.items():
                with self.subTest(chip=key[0], layout=key[1]):
                    linked = builds[key].result()
                    self.assertEqual({name: linked.get(name) for name in regions}, regions)

    def test_stm32h7_scheduler_in_itcm_is_optional(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mucore-itcm-") as tmp:
            self._build_stm32(Path(tmp), "stm32h7", "swd")
            proj = Path(tmp) / "stm32h7-swd"

            def scheduler() -> dict[str, bool]:
                """The scheduler's functions, and whether each is in ITCM."""
                symbols = self._symbols(proj / "build" / "node-r1-swd" / "node.elf")
                return {name: addr < 0x10000 for name, addr in symbols.items()
                        if name.startswith("_ZN6mucore5sched9Scheduler")}

            placed = scheduler()
            self.assertIn("_ZN6mucore5sched9Scheduler7on_tickEv", placed)
            self.assertTrue(all(placed.values()), msg=placed)

            # Without it, an application can still name the parts that it wants there.
            project = proj / "CMakeLists.txt"
            text = project.read_text(encoding="utf-8")
            self.assertEqual(text.count('BOOTLOADER_NAME "mubl"'), 1)
            project.write_text(text.replace(
                'BOOTLOADER_NAME "mubl"',
                'BOOTLOADER_NAME "mubl"\n        NO_ITCM_SCHED\n'
                '        ITCM_TEXT "*(.text._ZN6mucore5sched9Scheduler7on_tick*)"'), encoding="utf-8")
            out = subprocess.run(["cmake", "--build", "--preset", "node-r1-swd"], cwd=proj,
                                 capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, msg=out.stdout + out.stderr)
            self.assertEqual([name for name, in_itcm in scheduler().items() if in_itcm],
                             ["_ZN6mucore5sched9Scheduler7on_tickEv"])

    def test_stm32h7_us_clock_can_leave_tim5_free(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mucore-clock-") as tmp:
            self._build_stm32(Path(tmp), "stm32h7", "swd")
            proj = Path(tmp) / "stm32h7-swd"
            image = proj / "build" / "node-r1-swd" / "node.bin"
            tim5, tim12, tim13 = (struct.pack("<I", base) for base in (0x40000C00, 0x40001800, 0x40001C00))
            before = image.read_bytes()
            self.assertIn(tim5, before)
            self.assertNotIn(tim13, before)

            project = proj / "CMakeLists.txt"
            text = project.read_text(encoding="utf-8")
            self.assertEqual(text.count('BOOTLOADER_NAME "mubl"'), 1)
            project.write_text(text.replace('BOOTLOADER_NAME "mubl"',
                                            'BOOTLOADER_NAME "mubl"\n        US_CLOCK_16BIT'), encoding="utf-8")
            out = subprocess.run(["cmake", "--build", "--preset", "node-r1-swd"], cwd=proj,
                                 capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, msg=out.stdout + out.stderr)
            after = image.read_bytes()
            self.assertNotIn(tim5, after)
            self.assertIn(tim12, after)
            self.assertIn(tim13, after)

    def test_combined_image_follows_board_header(self) -> None:
        # board.h alone says where the application starts. Move it from sector 3 to sector 4.
        with tempfile.TemporaryDirectory(prefix="mucore-moved-app-") as tmp:
            self._build_stm32(Path(tmp), "stm32f4", "mubl")
            proj = Path(tmp) / "stm32f4-mubl"
            header = proj / "boards" / "node-r1" / "mubl" / "board.h"
            text = header.read_text(encoding="utf-8")
            self.assertIn("#define MUBL_BL_SIZE (48 * 1024)", text)
            header.write_text(text.replace("#define MUBL_BL_SIZE (48 * 1024)",
                                           "#define MUBL_BL_SIZE (64 * 1024)"), encoding="utf-8")
            out = subprocess.run(["cmake", "--build", "--preset", "node-r1"], cwd=proj,
                                 capture_output=True, text=True)
            self.assertEqual(out.returncode, 0, msg=out.stdout + out.stderr)
            app = (proj / "build" / "node-r1" / "node.bin").read_bytes()
            reset = struct.unpack_from("<I", app, 4)[0] - 0x08000000
            self.assertTrue(0x10000 <= reset < 0x10000 + len(app))
            combined = (proj / "build" / "node-r1" / "node-combined.bin").read_bytes()
            self.assertEqual(combined[0x10000:], app)

    def test_init_gd32e230_builds_standalone(self) -> None:
        # The smallest density exercises the RAM vector table and stack reservation.
        with tempfile.TemporaryDirectory(prefix="mucore-init-gd32-") as tmp:
            proj = Path(tmp) / "sensor"
            init = [sys.executable, str(MUCORE_CLI), "init", str(proj), "--name", "sensor",
                    "--board", "e230", "--chip", "gd32e230", "--mucore-path", str(MUCORE_ROOT),
                    "--no-git"]
            result = json.loads(subprocess.check_output(init, text=True))
            self.assertEqual(result["mcu_define"], "GD32E230F4")
            subprocess.run(["cmake", "--preset", "e230"], cwd=proj, check=True)
            subprocess.run(["cmake", "--build", "--preset", "e230"], cwd=proj, check=True)
            build = proj / "build" / "e230"
            self.assertTrue((build / "sensor.elf").is_file())
            self.assertTrue((build / "sensor.hex").is_file())
            image = (build / "sensor.bin").read_bytes()
            stack, reset = struct.unpack_from("<II", image)
            self.assertEqual(stack, 0x20001000)
            self.assertLessEqual(len(image), 16 * 1024)
            self.assertEqual(reset & 1, 1)
            self.assertLess(reset - 0x08000000, len(image))
            self.assertGreaterEqual(reset, 0x08000000)

            # Regenerating the board for a different density must also relink an existing build.
            subprocess.run([*init, "--mcu", "GD32E230F8P6"], check=True, stdout=subprocess.DEVNULL)
            subprocess.run(["cmake", "--build", "--preset", "e230"], cwd=proj, check=True)
            self.assertEqual(struct.unpack_from("<I", (build / "sensor.bin").read_bytes())[0], 0x20002000)

    def test_gd32e230_uses_downstream_mubl_layout(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mucore-gd32-layout-") as tmp:
            proj = Path(tmp) / "sensor"
            subprocess.run([sys.executable, str(MUCORE_CLI), "init", str(proj), "--name", "sensor",
                            "--chip", "gd32e230", "--mcu", "GD32E230C6", "--board", "test",
                            "--board-id", "37", "--mucore-path", str(MUCORE_ROOT), "--no-git"],
                           check=True, stdout=subprocess.DEVNULL)
            # The downstream application owns these files. Exercise a non-default reservation
            # and handoff size so a fixed address in either linker or packager fails here.
            board = proj / "boards" / "test" / "mubl"
            (board / "board.mk").write_text("FAMILY := gd32e230\n")
            with (board / "board.h").open("a") as header:
                header.write("""
#define MUBL_FAMILY MUBL_FAMILY_GD32E230
#define MUBL_BL_SIZE (12 * 1024)
#define MUBL_APP_SIZE (MUCORE_FLASH_SIZE - MUBL_BL_SIZE)
#define MUBL_HANDOFF_SIZE 512
#define MUBL_SERIAL 1
#define MUBL_UART0_INSTANCE 0
#define MUBL_UART0_TX_PIN MUBL_PIN('B', 6, 0)
#define MUBL_UART0_RX_PIN MUBL_PIN('B', 7, 0)
""")

            project_cmake = proj / "CMakeLists.txt"
            project_cmake.write_text(project_cmake.read_text().replace(
                "        COMBINED_IMAGE", "        BOOTLOADER_MAX_SIZE 16384\n        COMBINED_IMAGE", 1))
            for layout, reserved, handoff in (("mubl", 12 * 1024, 512), ("none", 0, 0)):
                build = proj / "build" / layout
                subprocess.run(["cmake", "--preset", "test", "-B", str(build),
                                f"-DSENSOR_BOOTLOADER={layout}"], cwd=proj, check=True)
                subprocess.run(["cmake", "--build", str(build)], cwd=proj, check=True)
                origin = 0x08000000 + reserved
                link_map = (build / "sensor.map").read_text()
                regions = {name: (int(address, 16), int(size, 16)) for name, address, size in
                           re.findall(r"^(FLASH|RAM)\s+(0x\w+)\s+(0x\w+)", link_map, re.MULTILINE)}
                self.assertEqual(regions["FLASH"], (origin, 32 * 1024 - reserved))
                self.assertEqual(regions["RAM"], (0x20000000 + handoff, 6 * 1024 - handoff))
                app = (build / "sensor.bin").read_bytes()
                stack, reset = struct.unpack_from("<II", app)
                self.assertEqual(stack, 0x20001800)
                self.assertEqual(reset & 1, 1)
                self.assertTrue(origin <= reset - 1 < origin + len(app))
                if layout == "mubl":
                    boot = (build / "mubl.bin").read_bytes()
                    self.assertTrue(0 < len(boot) <= reserved)
                    self.assertEqual((build / "sensor-combined.bin").read_bytes(), boot.ljust(reserved, b"\xff") + app)
                    package = json.loads((build / "sensor.apj").read_text())
                    self.assertEqual(package["board_id"], 37)
                    self.assertEqual(zlib.decompress(base64.b64decode(package["image"])), app)
                else:
                    self.assertTrue((build / "sensor.hex").is_file())

    def test_init_esp32c3_builds(self) -> None:
        doc = json.loads(
            subprocess.check_output(
                [sys.executable, str(MUCORE_CLI), "doctor", "--json-out"],
                text=True,
            )
        )
        with tempfile.TemporaryDirectory(prefix="mucore-init-esp32c3-") as tmp:
            proj = Path(tmp) / "xiao-node"
            res_out = subprocess.check_output(
                [
                    sys.executable,
                    str(MUCORE_CLI),
                    "init",
                    str(proj),
                    "--name",
                    "xiao-node",
                    "--board",
                    "xiao-c3",
                    "--chip",
                    "esp32c3",
                    "--board-id",
                    "3204",
                    "--mucore-path",
                    str(MUCORE_ROOT),
                    "--no-git",
                ],
                text=True,
            )
            res = json.loads(res_out)
            self.assertEqual(res["chip"], "esp32c3")
            self.assertEqual(res["mcu_define"], "ESP32C3")

            # Single source of truth for board metadata & memory map.
            board_h = proj / "boards" / "xiao-c3" / "mubl" / "board.h"
            self.assertTrue(board_h.exists())
            board_h_txt = board_h.read_text(encoding="utf-8")
            self.assertIn("#define MUBL_BOARD_ID 3204", board_h_txt)
            self.assertIn("#define MUCORE_CONFIG_FLASH_ORIGIN 0x3F0000", board_h_txt)

            board_cpp_txt = (proj / "boards" / "xiao-c3" / "board.cpp").read_text(encoding="utf-8")
            self.assertIn("MUCORE_CONFIG_FLASH_ORIGIN", board_cpp_txt)
            self.assertNotIn("0x3F0000", board_cpp_txt)

            cmake_txt = (proj / "CMakeLists.txt").read_text(encoding="utf-8")
            self.assertNotIn("BOARD_ID ", cmake_txt)
            self.assertNotIn("BOARD_NAME ", cmake_txt)

            # Host tests always run.
            subprocess.run(["cmake", "--preset", "host"], cwd=str(proj), check=True)
            subprocess.run(["cmake", "--build", "--preset", "host"], cwd=str(proj), check=True)
            subprocess.run(["ctest", "--preset", "host"], cwd=str(proj), check=True)

            # Target ESP32-C3 build runs whenever riscv32-esp-elf is installed.
            if doc.get("riscv_toolchain_dir"):
                subprocess.run(["cmake", "--preset", "xiao-c3"], cwd=str(proj), check=True)
                subprocess.run(["cmake", "--build", "--preset", "xiao-c3"], cwd=str(proj), check=True)
                esp_build = proj / "build" / "xiao-c3"
                self.assertTrue((esp_build / "xiao_node.elf").exists())
                self.assertTrue((esp_build / "xiao_node.bin").exists())
                mem_ld = (esp_build / "memory.ld").read_text(encoding="utf-8")
                self.assertIn("0x3F0000", mem_ld)

                # Changing memory layout in boards/xiao-c3/mubl/board.h must propagate to memory.ld.
                board_h.write_text(
                    board_h_txt.replace("0x3F0000", "0x3E0000").replace("(8 * 1024)", "(12 * 1024)"),
                    encoding="utf-8",
                )
                subprocess.run(["cmake", "--build", "--preset", "xiao-c3"], cwd=str(proj), check=True)
                mem_ld_updated = (esp_build / "memory.ld").read_text(encoding="utf-8")
                self.assertIn("0x3E0000", mem_ld_updated)
                self.assertIn("(12 * 1024)", mem_ld_updated)
                nm = str(Path(doc["riscv_toolchain_dir"]) / "riscv32-esp-elf-nm")
                syms = self._symbols(esp_build / "xiao_node.elf", nm)
                iram_end = syms["_eiram_text"] - 0x40380000
                data = syms["_sdata"] - 0x3FC80000
                self.assertTrue(iram_end <= data < iram_end + 16, f"{iram_end:#x} {data:#x}")

                # A board can still give IRAM a fixed size.
                with board_h.open("a", encoding="utf-8") as header:
                    header.write("#define MUCORE_IRAM_SIZE_NO_WIFI (32 * 1024)\n")
                subprocess.run(["cmake", "--build", "--preset", "xiao-c3"], cwd=str(proj), check=True)
                self.assertEqual(self._symbols(esp_build / "xiao_node.elf", nm)["_sdata"], 0x3FC88000)


if __name__ == "__main__":
    unittest.main()
