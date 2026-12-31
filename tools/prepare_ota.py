#!/usr/bin/env python3
"""Package the board_pulse_control ESP32-C3 image for its OTA release branch."""

import csv
import json
from pathlib import Path
import re
import struct


ROOT = Path(__file__).resolve().parents[1]
PROJECT = "board_pulse_control"
IMAGE = ROOT / "build" / f"{PROJECT}.bin"
OTA_DIR = ROOT / "OTA"
RELEASE_URL = (
    "https://raw.githubusercontent.com/kenhkythuat/board_pulse_control"
    "/port/esp32c3/OTA"
)


def slot_size() -> int:
    with (ROOT / "partitions_ota.csv").open(encoding="utf-8", newline="") as table:
        rows = csv.reader(line for line in table if not line.lstrip().startswith("#"))
        sizes = {
            row[0].strip(): int(row[4], 0)
            for row in rows
            if row and row[0].strip() in ("ota_0", "ota_1")
        }
    if sizes.keys() != {"ota_0", "ota_1"}:
        raise SystemExit("partitions_ota.csv must contain ota_0 and ota_1")
    return min(sizes.values())


def main() -> None:
    cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    match = re.search(r'set\(PROJECT_VER\s+"([0-9]+(?:\.[0-9]+){1,3})"\)', cmake)
    if match is None:
        raise SystemExit("Set a numeric PROJECT_VER in CMakeLists.txt")
    if not IMAGE.is_file():
        raise SystemExit(f"Build the ESP32-C3 application first: {IMAGE}")

    image = IMAGE.read_bytes()
    # ESP image header and the application descriptor in the first segment.
    if (
        len(image) < 0x70
        or image[0] != 0xE9
        or struct.unpack_from("<H", image, 0x0C)[0] != 5
        or struct.unpack_from("<I", image, 0x20)[0] != 0xABCD5432
    ):
        raise SystemExit("Expected an ESP32-C3 application image")
    version = image[0x30:0x50].split(b"\0", 1)[0]
    project = image[0x50:0x70].split(b"\0", 1)[0]
    if project != PROJECT.encode("ascii") or version != match[1].encode("ascii"):
        raise SystemExit(
            f"Image project/version mismatch: {project!r}, {version!r}; rebuild first"
        )
    if len(image) > slot_size():
        raise SystemExit("Application image does not fit the OTA slots")

    OTA_DIR.mkdir(exist_ok=True)
    (OTA_DIR / "file.bin").write_bytes(image)
    manifest = {
        "version": match[1],
        "firmware_url": f"{RELEASE_URL}/file.bin",
        "size": len(image),
    }
    (OTA_DIR / "version.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Prepared OTA version {match[1]} ({len(image)} bytes).")
    print(f"Manifest URL after publication: {RELEASE_URL}/version.json")


if __name__ == "__main__":
    main()
