#!/usr/bin/env python3
"""Combine µBL bootloader and stamped application into a single flash image at 0x08000000."""

import argparse
import pathlib
import sys

from check_firmware import parse_memory_ld

FLASH_BASE = 0x08000000


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bootloader", required=True)
    ap.add_argument("--app", required=True)
    ap.add_argument("--app-offset", type=lambda s: int(s, 0))
    layout = ap.add_mutually_exclusive_group()
    layout.add_argument("--bootloader-layout", help="derive the offset from µBL's linked FLASH reservation")
    layout.add_argument("--app-layout", help="derive the offset from the application's linked FLASH origin")
    ap.add_argument("--output", required=True)
    args = ap.parse_args()

    app_offset = args.app_offset
    if args.bootloader_layout:
        app_offset = parse_memory_ld(args.bootloader_layout)["FLASH"][1]
        if args.app_offset is not None and args.app_offset != app_offset:
            ap.error(f"--app-offset {args.app_offset:#x} conflicts with the linked µBL reservation {app_offset:#x}")
    elif args.app_layout:
        app_offset = parse_memory_ld(args.app_layout)["FLASH"][0] - FLASH_BASE
        if args.app_offset is not None and args.app_offset != app_offset:
            ap.error(f"--app-offset {args.app_offset:#x} conflicts with the application linked at {app_offset:#x}")
    elif app_offset is None:
        ap.error("provide --app-offset, --bootloader-layout or --app-layout")

    bl = pathlib.Path(args.bootloader).read_bytes()
    app = pathlib.Path(args.app).read_bytes()
    if len(bl) > app_offset:
        print(f"ERROR: bootloader ({len(bl)} B) exceeds app offset ({app_offset} B)",
              file=sys.stderr)
        return 1

    pad = b"\xff" * (app_offset - len(bl))
    out = pathlib.Path(args.output)
    out.write_bytes(bl + pad + app)
    return 0


if __name__ == "__main__":
    sys.exit(main())
