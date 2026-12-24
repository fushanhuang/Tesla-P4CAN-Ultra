#!/usr/bin/env python3
"""Verify that each built OTA binary actually contains its own full version tag.

Usage: python tools/verify_fw_version.py [FINAL_dir]
Default FINAL_dir = build_check/FINAL relative to the sketch root.
"""
import sys
from pathlib import Path

VERSIONS = {
    "en-REV3X": "v3.47.0-Ultra+hy-v06-en-REV3X",
    "zhCN-REV3X": "v3.47.0-Ultra+hy-v06-zhCN-REV3X",
}
PREFIX = "Tesla-P4CAN-Ultra-v3.47.0-Ultra-"


def main() -> int:
    final = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("build_check/FINAL")
    all_ok = True
    for tag, expected in VERSIONS.items():
        path = final / f"{PREFIX}{tag}.OTA.bin"
        if not path.is_file():
            print(f"[MISS] {path}")
            all_ok = False
            continue
        data = path.read_bytes()
        checks = {
            "version-string": expected.encode("ascii"),
            "boot-banner": b"[FIRMWARE]",
            "api-fwFull": b"fwFull",
            "api-fwPatch": b"fwPatch",
        }
        results = ", ".join(
            f"{name}={'OK' if needle in data else 'MISSING'}"
            for name, needle in checks.items()
        )
        print(f"{path.name}: {results}")
        print(f"  expected: {expected}")
        if any(needle not in data for needle in checks.values()):
            all_ok = False
    print("VERIFY:", "PASS" if all_ok else "FAIL")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
