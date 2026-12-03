"""Unit tests for µcore verification and image-packaging Python tools."""

from __future__ import annotations

import importlib.util
import shutil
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


class CheckFloatOnlyTest(unittest.TestCase):
    def test_regex_catches_all_double_helpers_and_vfp_f64(self) -> None:
        pat = check_float_only.DOUBLE_INSN
        must_match = [
            "   10: ee30 0b01   vadd.f64 d0, d0, d1",
            "   14: eeb7 0bc0   vcvt.f64.f32 d0, s0",
            "   18: eeb7 0bc0   vcvt.f32.f64 s0, d0",
            "   1c: eebd 0bc0   vcvt.s32.f64 s0, d0",
            "   20: f7ff fffe   bl 0 <__aeabi_dadd>",
            "   24: R_ARM_THM_CALL __aeabi_f2d",
            "   28: R_ARM_THM_CALL __aeabi_i2d",
            "   2c: R_ARM_THM_CALL __aeabi_ui2d",
            "   30: R_ARM_THM_CALL __aeabi_l2d",
            "   34: R_ARM_THM_CALL __aeabi_ul2d",
            "   38: R_ARM_THM_CALL __aeabi_d2f",
            "   3c: R_ARM_THM_CALL __aeabi_d2iz",
            "   40: R_ARM_THM_CALL __aeabi_cdcmpeq",
            "   44: R_ARM_THM_CALL __aeabi_cdcmple",
            "   48: R_ARM_THM_CALL __aeabi_cdrcmple",
        ]
        for line in must_match:
            self.assertIsNotNone(pat.search(line), f"expected match on: {line}")

        must_not_match = [
            "   10: ee30 0a01   vadd.f32 s0, s0, s1",
            "   14: eeb8 0ac0   vcvt.f32.s32 s0, s0",
            "   18: R_ARM_THM_CALL __aeabi_fadd",
            "   1c: R_ARM_THM_CALL __aeabi_i2f",
            "   20: R_ARM_THM_CALL __aeabi_cfcmpeq",
            "   24: R_ARM_THM_CALL __aeabi_cfcmple",
            "   28: R_ARM_THM_CALL __aeabi_cfrcmple",
        ]
        for line in must_not_match:
            self.assertIsNone(pat.search(line), f"unexpected match on: {line}")

    def test_unlinked_arm_objects_detected_via_relocations(self) -> None:
        gcc = shutil.which("arm-none-eabi-gcc")
        objdump = shutil.which("arm-none-eabi-objdump")
        if not gcc or not objdump:
            self.skipTest("arm-none-eabi-gcc/objdump not on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            # Single-precision object passes.
            ok_c = t / "ok.c"
            ok_o = t / "ok.o"
            ok_c.write_text("float f(float x, int n) { return x * 1.5f + (float)n; }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-O2", "-c", str(ok_c), "-o", str(ok_o)],
                check=True,
            )
            self.assertEqual(check_float_only.check_file(objdump, str(ok_o)), [])

            # Unlinked object that only converts float->double (__aeabi_f2d) MUST fail!
            bad_c = t / "bad_conv.c"
            bad_o = t / "bad_conv.o"
            bad_c.write_text("void sink(double); void g(float x) { sink((double)x); }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-O2", "-c", str(bad_c), "-o", str(bad_o)],
                check=True,
            )
            hits = check_float_only.check_file(objdump, str(bad_o))
            self.assertTrue(len(hits) > 0, "check_float_only missed __aeabi_f2d relocation in unlinked .o")
            self.assertTrue(any("__aeabi_f2d" in line for _, line in hits), f"unexpected hits: {hits}")

            # Cortex-M7 FPv5-D16 object emitting vcvt.f64.f32 / vadd.f64 MUST fail!
            m7_c = t / "bad_m7.c"
            m7_o = t / "bad_m7.o"
            m7_c.write_text("double h(float x) { return (double)x + 1.0; }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-O2", "-c", str(m7_c), "-o", str(m7_o)],
                check=True,
            )
            m7_hits = check_float_only.check_file(objdump, str(m7_o))
            self.assertTrue(len(m7_hits) > 0, "check_float_only missed FPv5 .f64 instruction")

            # Cortex-M4 Thumb object referencing RTABI32 double comparison
            # helpers (__aeabi_cdcmpeq, __aeabi_cdcmple, __aeabi_cdrcmple) MUST
            # fail for every helper!
            for helper in ("__aeabi_cdcmpeq", "__aeabi_cdcmple", "__aeabi_cdrcmple"):
                cmp_s = t / f"{helper}.s"
                cmp_o = t / f"{helper}.o"
                cmp_s.write_text(
                    f".syntax unified\n.thumb\n.global f_{helper}\n"
                    f".type f_{helper}, %function\n"
                    f"f_{helper}:\n  bl {helper}\n  bx lr\n",
                    encoding="utf-8",
                )
                subprocess.run(
                    [gcc, "-mcpu=cortex-m4", "-mthumb", "-c", str(cmp_s), "-o", str(cmp_o)],
                    check=True,
                )
                chits = check_float_only.check_file(objdump, str(cmp_o))
                self.assertTrue(
                    any(helper in line for _, line in chits),
                    f"check_float_only missed {helper} in Thumb object: {chits}",
                )


class CheckIhexForbiddenRangesTest(unittest.TestCase):
    @staticmethod
    def _ihex_line(addr16: int, rtype: int, data: bytes) -> str:
        rec = bytes([len(data), (addr16 >> 8) & 0xFF, addr16 & 0xFF, rtype]) + data
        cksum = (-sum(rec)) & 0xFF
        return ":" + (rec + bytes([cksum])).hex().upper()

    def test_sparse_split_hex_skips_reserved_config_sectors(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            good_hex = t / "good.hex"
            good_hex.write_text(
                "\n".join([
                    self._ihex_line(0x0000, 0x04, bytes([0x08, 0x00])),
                    self._ihex_line(0x0000, 0x00, b"\x00\x00\x02\x20"),  # 0x08000000
                    self._ihex_line(0xC000, 0x00, b"\x01\x02\x03\x04"),  # 0x0800C000
                    self._ihex_line(0x0000, 0x01, b""),
                ]) + "\n",
                encoding="utf-8",
            )
            self.assertEqual(
                check_firmware.check_ihex_forbidden_ranges(
                    str(good_hex), [(0x08004000, 0x0800C000)]
                ),
                [],
            )

            bad_hex = t / "bad.hex"
            bad_hex.write_text(
                "\n".join([
                    self._ihex_line(0x0000, 0x04, bytes([0x08, 0x00])),
                    self._ihex_line(0x0000, 0x00, b"\x00\x00\x02\x20"),
                    self._ihex_line(0x4000, 0x00, b"\xFF\xFF\xFF\xFF"),  # overlaps Sector 1!
                    self._ihex_line(0xC000, 0x00, b"\x01\x02\x03\x04"),
                    self._ihex_line(0x0000, 0x01, b""),
                ]) + "\n",
                encoding="utf-8",
            )
            errs = check_firmware.check_ihex_forbidden_ranges(
                str(bad_hex), [(0x08004000, 0x0800C000)]
            )
            self.assertTrue(len(errs) > 0 and "forbidden reserved range" in errs[0])


class CheckNoloadSectionsTest(unittest.TestCase):
    def test_noload_axi_bss_initializer_and_reloc_detection(self) -> None:
        gcc = shutil.which("arm-none-eabi-gcc")
        objdump = shutil.which("arm-none-eabi-objdump")
        if not gcc or not objdump:
            self.skipTest("arm-none-eabi-gcc/objdump not on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            # Zeroed .axi_bss passes.
            ok_c = t / "ok_axi.c"
            ok_o = t / "ok_axi.o"
            ok_c.write_text('__attribute__((section(".axi_bss.buf"))) unsigned char buf[64];\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(ok_c), "-o", str(ok_o)], check=True)
            self.assertEqual(check_firmware.check_noload_sections(objdump, str(ok_o), check_relocs=True), [])

            # Non-zero static initializer in .axi_bss MUST fail!
            nz_c = t / "nz_axi.c"
            nz_o = t / "nz_axi.o"
            nz_c.write_text('__attribute__((section(".axi_bss.bad"))) unsigned int bad = 1U;\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(nz_c), "-o", str(nz_o)], check=True)
            errs = check_firmware.check_noload_sections(objdump, str(nz_o), check_relocs=True)
            self.assertTrue(any("non-zero" in e for e in errs), f"expected non-zero error, got: {errs}")

            # Static pointer relocation in .axi_bss MUST fail!
            rel_c = t / "rel_axi.c"
            rel_o = t / "rel_axi.o"
            rel_c.write_text('extern int x; __attribute__((section(".axi_bss.ptr"))) int* p = &x;\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(rel_c), "-o", str(rel_o)], check=True)
            rerrs = check_firmware.check_noload_sections(objdump, str(rel_o), check_relocs=True)
            self.assertTrue(any("relocations" in e for e in rerrs), f"expected relocations error, got: {rerrs}")


if __name__ == "__main__":
    unittest.main()
