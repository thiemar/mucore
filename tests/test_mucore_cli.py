"""End-to-end tests for tools/mucore.py (doctor, sync-agents, init + host & ARM builds)."""

from __future__ import annotations

import base64
import json
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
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

    def test_init_mtf02p_builds_mubl_and_standalone(self) -> None:
        with tempfile.TemporaryDirectory(prefix="mucore-init-mtf-") as tmp:
            proj = Path(tmp) / "flow"
            init = [sys.executable, str(MUCORE_CLI), "init", str(proj), "--name", "flow",
                    "--chip", "gd32e230", "--board", "mtf-02p", "--mucore-path", str(MUCORE_ROOT),
                    "--no-git"]
            for option in (["--mcu", "GD32E230F4"], ["--board-id", "11"], ["--board-name", "other"]):
                self.assertNotEqual(subprocess.run([*init, *option], capture_output=True).returncode, 0)
            res = json.loads(subprocess.check_output(init, text=True))
            self.assertEqual((res["mcu_define"], res["board_id"]), ("GD32E230F8", 6230))
            board = proj / "boards" / "mtf-02p" / "mubl"
            for file in ("board.h", "board.mk"):
                canonical = MUCORE_ROOT / "third_party" / "mubl" / "boards" / "mtf-02p" / file
                self.assertEqual((board / file).read_bytes(), canonical.read_bytes())

            for preset, reserved, handoff in (("mtf-02p", 8192, 256), ("mtf-02p-swd", 0, 0)):
                subprocess.run(["cmake", "--preset", preset], cwd=proj, check=True)
                subprocess.run(["cmake", "--build", "--preset", preset], cwd=proj, check=True)
                build = proj / "build" / preset
                origin = 0x08000000 + reserved
                # Check the linker's actual memory regions, including the reserved handoff.
                link_map = (build / "flow.map").read_text()
                regions = {name: (int(address, 16), int(size, 16)) for name, address, size in
                           re.findall(r"^(FLASH|RAM)\s+(0x\w+)\s+(0x\w+)", link_map, re.MULTILINE)}
                self.assertEqual(regions["FLASH"], (origin, 65536 - reserved))
                self.assertEqual(regions["RAM"], (0x20000000 + handoff, 8192 - handoff))
                app = (build / "flow.bin").read_bytes()
                stack, reset = struct.unpack_from("<II", app)
                self.assertEqual(stack, 0x20002000)
                self.assertEqual(reset & 1, 1)
                self.assertTrue(origin <= reset - 1 < origin + len(app))
                self.assertTrue((build / "flow.elf").is_file())
                if preset == "mtf-02p":
                    boot = (build / "mubl.bin").read_bytes()
                    self.assertTrue(0 < len(boot) <= 8192)
                    self.assertLessEqual(len(app), 56 * 1024)
                    self.assertEqual((build / "flow-combined.bin").read_bytes(), boot.ljust(8192, b"\xff") + app)
                    package = json.loads((build / "flow.apj").read_text())
                    self.assertEqual(package["board_id"], res["board_id"])
                    self.assertEqual(zlib.decompress(base64.b64decode(package["image"])), app)
                else:
                    self.assertTrue((build / "flow.hex").is_file())

            # Changing build size limits cannot move the app away from its linked origin.
            project_cmake = proj / "CMakeLists.txt"
            original = project_cmake.read_text()
            boot_build = proj / "build" / "mtf-02p"
            combined = boot_build / "flow-combined.bin"
            expected = combined.read_bytes()
            for args, valid in (("BOOTLOADER_MAX_SIZE 16384", True),
                                ("COMBINED_APP_OFFSET 0x2000", True),
                                ("COMBINED_APP_OFFSET 0x4000", False)):
                options = f"        {args}\n        COMBINED_IMAGE"
                project_cmake.write_text(original.replace("        COMBINED_IMAGE", options, 1))
                combined.unlink()
                result = subprocess.run(["cmake", "--build", "--preset", "mtf-02p"], cwd=proj,
                                        capture_output=True, text=True)
                if valid:
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertEqual(combined.read_bytes(), expected)
                else:
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("conflicts with the linked µBL reservation", result.stderr)
                    self.assertFalse(combined.exists())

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


if __name__ == "__main__":
    unittest.main()
