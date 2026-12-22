"""Package an RP2040 flash binary as UF2."""

import argparse
import math
import struct
from pathlib import Path

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID_PRESENT = 0x00002000
RP2040_FAMILY_ID = 0xE48BFF56
FLASH_BASE = 0x10000000
PAYLOAD_SIZE = 256
UF2_BLOCK_SIZE = 512


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="RP2040 flash .bin file")
    parser.add_argument("output", type=Path, help="destination .uf2 file")
    args = parser.parse_args()

    binary = args.input.read_bytes()
    if not binary:
        parser.error("input binary is empty")

    block_count = math.ceil(len(binary) / PAYLOAD_SIZE)
    padding = bytes(UF2_BLOCK_SIZE - 32 - PAYLOAD_SIZE - 4)
    with args.output.open("wb") as output:
        for block_number in range(block_count):
            start = block_number * PAYLOAD_SIZE
            payload = binary[start : start + PAYLOAD_SIZE].ljust(PAYLOAD_SIZE, b"\0")
            header = struct.pack(
                "<IIIIIIII",
                UF2_MAGIC_START0,
                UF2_MAGIC_START1,
                UF2_FLAG_FAMILY_ID_PRESENT,
                FLASH_BASE + start,
                PAYLOAD_SIZE,
                block_number,
                block_count,
                RP2040_FAMILY_ID,
            )
            output.write(header + payload + padding + struct.pack("<I", UF2_MAGIC_END))


if __name__ == "__main__":
    main()
