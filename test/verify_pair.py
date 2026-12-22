"""離線確認 RP2040 UF2 區塊與配對檔，完全不印出金鑰。"""

import argparse
import struct
from pathlib import Path


def verify_pair(image: Path, pairing: Path) -> None:
    key = pairing.read_bytes()
    data = image.read_bytes()
    if len(key) != 32 or not data or len(data) % 512:
        raise ValueError("Invalid key or UF2 length")
    flash = bytearray()
    for i in range(len(data) // 512):
        offset = i * 512
        magic, tag, flags, addr, size, num, total, family = struct.unpack_from(
            "<8I", data, offset
        )
        end = struct.unpack_from("<I", data, offset + 508)[0]
        if not (
            magic == 0x0A324655 and tag == 0x9E5D5157 and end == 0x0AB16F30
            and flags & 0x2000 and family == 0xE48BFF56
            and size == 256 and addr == 0x10000000 + len(flash)
            and num == i and total == len(data) // 512
        ):
            raise ValueError(f"Unexpected RP2040 UF2 block {i}")
        flash.extend(data[offset + 32:offset + 32 + size])
    if key not in flash:
        raise ValueError("Pairing file does not match this firmware")
    print(f"PASS: RP2040, {len(data) // 512} blocks, matching BLE file")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("pairing", type=Path)
    args = parser.parse_args()
    verify_pair(args.image, args.pairing)
