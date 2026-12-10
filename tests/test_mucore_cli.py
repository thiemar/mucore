"""End-to-end tests for tools/mucore.py (doctor, sync-agents, init + host & ARM builds)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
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


if __name__ == "__main__":
    unittest.main()
