"""Unit tests for µcore verification and image-packaging Python tools."""

from __future__ import annotations

import importlib.util
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = MUCORE_ROOT / "tools"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


check_firmware = _load_module("check_firmware", TOOLS_DIR / "check_firmware.py")
check_float_only = _load_module("check_float_only", TOOLS_DIR / "check_float_only.py")
esp_image = _load_module("esp_image", TOOLS_DIR / "esp_image.py")


class CheckFirmwareExprTest(unittest.TestCase):
    def test_eval_ld_expr_arithmetic_and_units(self) -> None:
        ev = check_firmware.eval_ld_expr
        self.assertEqual(ev("0x08002800"), 0x08002800)
        self.assertEqual(ev("50K"), 50 * 1024)
        self.assertEqual(ev("1M"), 1024 * 1024)
        self.assertEqual(ev("64 * 1024 - 10 * 1024 - 4K"), 50 * 1024)
        self.assertEqual(ev("0x20000000 + (0 ? 256 : 0) + 256"), 0x20000100)
        self.assertEqual(ev("(1 ? 0x100 : 0x200) | 0x0F"), 0x10F)
        self.assertEqual(ev("(1 << 10) * 16U"), 16384)
        self.assertEqual(ev("((2 == 2) && (3 > 1)) ? 100 : 200"), 100)
        with self.assertRaises(ValueError):
            ev("invalid_ident")

    def test_parse_memory_ld(self) -> None:
        sample = """
        /* Generated linker memory map */
        MEMORY
        {
            FLASH        (rx) : ORIGIN = (0x08000000 + (10 * 1024)), LENGTH = (64 * 1024 - (10 * 1024) - 4K)
            CONFIG_FLASH (r)  : ORIGIN = 0x0800F000, LENGTH = 4K
            RAM          (rw) : ORIGIN = (0x20000000 + (0 ? 256 : 0) + 256), LENGTH = (16K - 256)
        }
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "memory.ld"
            p.write_text(sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["FLASH"], (0x08002800, 50 * 1024))
            self.assertEqual(regions["CONFIG_FLASH"], (0x0800F000, 4 * 1024))
            self.assertEqual(regions["RAM"], (0x20000100, 16 * 1024 - 256))

        h7_sample = """
        MEMORY
        {
            FLASH (rx) : ORIGIN = 0x08020000, LENGTH = 896K
            DTCM (rwx) : ORIGIN = 0x20000000 + 256, LENGTH = 128K - 256
            AXI (rwx)  : ORIGIN = 0x24000000, LENGTH = 320K
        }
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "h7.ld"
            p.write_text(h7_sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["FLASH"], (0x08020000, 896 * 1024))
            self.assertEqual(regions["DTCM"], (0x20000100, 128 * 1024 - 256))

    def test_check_stamped_bin_valid_and_corrupt(self) -> None:
        flash_origin = 0x08002800
        flash_end = flash_origin + 50 * 1024
        ram_origin = 0x20000100
        ram_end = 0x20004000
        board_id = 3025

        # Construct a minimal 128-byte image with vector table + descriptor at offset 64.
        img = bytearray(b"\x00" * 128)
        struct.pack_into("<II", img, 0, ram_end, flash_origin + 101)  # SP + Thumb reset
        img[64:72] = check_firmware.AP_DESC_MAGIC
        struct.pack_into("<IIBBH", img, 80, len(img), 0x12345678, 1, 0, board_id)
        crc1 = (~zlib.crc32(img[:72], 0xFFFFFFFF)) & 0xFFFFFFFF
        crc2 = (~zlib.crc32(img[88:], 0xFFFFFFFF)) & 0xFFFFFFFF
        struct.pack_into("<II", img, 72, crc1, crc2)

        with tempfile.TemporaryDirectory() as tmp:
            bpath = Path(tmp) / "app.bin"
            bpath.write_bytes(img)
            self.assertEqual(
                check_firmware.check_stamped_bin(
                    str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id
                ),
                [],
            )

            # Wrong board ID fails.
            errs = check_firmware.check_stamped_bin(
                str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id + 1
            )
            self.assertTrue(any("board_id" in e for e in errs))

            # Bit flip after descriptor fails CRC check.
            bad = bytearray(img)
            bad[-1] ^= 0x01
            bpath.write_bytes(bad)
            errs = check_firmware.check_stamped_bin(
                str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id
            )
            self.assertTrue(any("CRC mismatch" in e for e in errs))


class CombineImagesTest(unittest.TestCase):
    def test_combine_padding_and_overflow_rejection(self) -> None:
        script = TOOLS_DIR / "combine_images.py"
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bl = t / "bl.bin"
            app = t / "app.bin"
            out = t / "combined.bin"
            bl.write_bytes(b"\xAA" * 16)
            app.write_bytes(b"\xBB" * 8)

            subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--bootloader",
                    str(bl),
                    "--app",
                    str(app),
                    "--app-offset",
                    "32",
                    "--output",
                    str(out),
                ],
                check=True,
            )
            data = out.read_bytes()
            self.assertEqual(len(data), 40)
            self.assertEqual(data[:16], b"\xAA" * 16)
            self.assertEqual(data[16:32], b"\xFF" * 16)
            self.assertEqual(data[32:], b"\xBB" * 8)

            # Bootloader larger than app-offset must fail.
            bl.write_bytes(b"\xAA" * 40)
            res = subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--bootloader",
                    str(bl),
                    "--app",
                    str(app),
                    "--app-offset",
                    "32",
                    "--output",
                    str(out),
                ],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(res.returncode, 0)


class Esp32c3ToolsTest(unittest.TestCase):
    def test_parse_esp32c3_memory_ld(self) -> None:
        sample = """
        MEMORY
        {
            IROM     (rx)  : ORIGIN = 0x42000000, LENGTH = 3968K
            DROM     (r)   : ORIGIN = 0x3C000000, LENGTH = 3968K
            IRAM     (rwx) : ORIGIN = 0x40380000, LENGTH = 64K
            DRAM     (rw)  : ORIGIN = 0x3FC80000 + 64K, LENGTH = 0x5C000 - 64K
            RTC_FAST (rw)  : ORIGIN = 0x50000000, LENGTH = 8K
        }
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "esp32c3.ld"
            p.write_text(sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["IROM"], (0x42000000, 3968 * 1024))
            self.assertEqual(regions["IRAM"], (0x40380000, 64 * 1024))
            self.assertEqual(regions["DRAM"], (0x3FC90000, 0x5C000 - 64 * 1024))
            self.assertEqual(regions["RTC_FAST"], (0x50000000, 8 * 1024))

    def test_esp_image_direct_and_e9(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            direct = t / "direct.bin"
            # Valid Direct Boot header: 0xaedb041d twice + dummy code.
            direct.write_bytes(struct.pack("<II", 0xAEDB041D, 0xAEDB041D) + b"\x13\x00\x00\x00" * 4)
            self.assertEqual(esp_image.verify_direct_boot_bin(str(direct)), [])

            # Corrupt magic must fail.
            bad_direct = t / "bad_direct.bin"
            bad_direct.write_bytes(struct.pack("<II", 0xDEADBEEF, 0xAEDB041D) + b"\x00" * 16)
            self.assertTrue(esp_image.verify_direct_boot_bin(str(bad_direct)))

            # Build a minimal valid ELF32-LE executable with 1 PT_LOAD segment.
            seg_data = b"\x13\x00\x00\x00" * 8  # 32 bytes
            e_ehsize = 52
            e_phentsize = 32
            p_offset = e_ehsize + e_phentsize
            ehdr = struct.pack(
                "<4sBBBBB7sHHIIIIIHHHHHH",
                b"\x7fELF", 1, 1, 1, 0, 0, b"\x00" * 7,
                2, 243, 1, 0x42000008, e_ehsize, 0, 0,
                e_ehsize, e_phentsize, 1, 0, 0, 0,
            )
            phdr = struct.pack(
                "<IIIIIIII",
                1, p_offset, 0x40380000, 0x40380000, len(seg_data), len(seg_data), 5, 4,
            )
            elf = t / "mini.elf"
            elf.write_bytes(ehdr + phdr + seg_data)

            e9 = t / "mini_e9.bin"
            esp_image.pack_e9_image(str(elf), str(e9))
            self.assertEqual(esp_image.verify_e9_image(str(e9)), [])

            # Flip a payload byte -> checksum & SHA-256 must fail.
            bad_e9 = bytearray(e9.read_bytes())
            bad_e9[34] ^= 0x01
            (t / "bad_e9.bin").write_bytes(bad_e9)
            errs = esp_image.verify_e9_image(str(t / "bad_e9.bin"))
            self.assertTrue(any("checksum" in e.lower() for e in errs))
            self.assertTrue(any("sha-256" in e.lower() for e in errs))

    def test_riscv_double_regex(self) -> None:
        rx = check_float_only.DOUBLE_INSN
        self.assertIsNotNone(rx.search("  42001000:  fadd.d fa0,fa0,fa1"))
        self.assertIsNotNone(rx.search("  42001004:  jal ra,42010000 <__divdf3>"))
        self.assertIsNotNone(rx.search("  42001008:  call <__floatsidf>"))
        self.assertIsNone(rx.search("  4200100c:  fadd.s fa0,fa0,fa1"))
        self.assertIsNone(rx.search("  42001010:  jal ra,42010000 <__divsf3>"))


if __name__ == "__main__":
    unittest.main()
