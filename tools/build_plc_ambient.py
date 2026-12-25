"""Reproduce the reviewed DP104 ambient image offline. No HID or installation code."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct

from build_plc_payload import rebuild_uf2
from verify_target import TARGET, parse_uf2, require

ROOT = Path(__file__).resolve().parents[1]
SOURCES = ROOT / "src" / "firmware"
OUTPUT = ROOT / "build" / "firmware" / "plc-ambient" / "ambient-review.uf2"
BASE_SHA = "db3e89e9e89b50b495803e4d3275fe3459526bd5a3941ba407a7ef1441ad93c2"
BASE_RAW_SHA = "c3401f7cca2858951b27d0b7430d7aee790cc704efff64f69e5625ab48dbeda5"
CODE_SHA = "453e468f58d1d7af17b2ad5dced191b9de29647e361cc601e658807348d26f9c"
RAW_SHA = "eb64da33ed24cf14a357800b871e1933271d1b848bf9b9922fa0cd4071f38ed6"
UF2_SHA = "90de73d9abd16644b74667b52650f46370b401e60b5554dc17a7c9e9fd23a3c1"

FLASH = 0x08008000
CLEAN_BRANCH = 0x0800E9BA
KEY_RETURN = 0x0800EC1A
AMBIENT_TAIL = 0x0800FC10
PREDICATE = 0x0801CF56
GATE = PREDICATE + 6
MIRROR = 0x0801EC1C
UNWIND = MIRROR + 56
TABLE_B = 0x0801EC5C


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def assemble(source: str, address: int) -> bytes:
    from keystone import Ks, KS_ARCH_ARM, KS_MODE_THUMB

    text = "\n".join(line.partition("@")[0] for line in source.splitlines())
    result, _ = Ks(KS_ARCH_ARM, KS_MODE_THUMB).asm(text, address)
    require(bool(result), "Thumb assembly failed")
    return bytes(result)


def edits() -> dict[int, bytes]:
    """Assemble only authored code. The digest binds both locations and bytes."""
    gate = assemble((SOURCES / "thumb_ambient_gate.thumb").read_text("ascii"), PREDICATE)
    mirror = assemble((SOURCES / "thumb_ambient_mirror.thumb").read_text("ascii"), MIRROR)
    require(PREDICATE + len(gate) == 0x0801CF6C, "predicate slot overflow or underfill")
    require(MIRROR + len(mirror) == TABLE_B, "unexpected table A extent")

    # T3 BEQ.W with S, J1 and J2 clear. Keystone's conditional branch operand
    # differs from its B.W operand, so encode this fixed forward range explicitly.
    delta = UNWIND - (CLEAN_BRANCH + 4)
    require(0 <= delta < (1 << 18) and not delta % 2, "clean exit out of range")
    changes = {
        CLEAN_BRANCH: struct.pack("<HH", 0xF000 | (delta >> 12), 0x8000 | ((delta >> 1) & 2047)),
        KEY_RETURN: assemble(f"b.w {MIRROR:#x}", KEY_RETURN),
        AMBIENT_TAIL: assemble(f"b.w {GATE:#x}", AMBIENT_TAIL),
        PREDICATE: gate,
        MIRROR: mirror,
    }
    encoded = b"".join(struct.pack("<I", addr) + data for addr, data in changes.items())
    require(digest(encoded) == CODE_SHA, "assembled code differs from reviewed addresses or bytes")
    return changes


def build(base: bytes) -> tuple[bytes, bytes, bytes]:
    """Accept the exact circular-RX UF2 only. Return baseline raw, new raw and new UF2."""
    require(digest(base) == BASE_SHA, "expected the reviewed circular-RX PLC UF2")
    target = json.loads(TARGET.read_text(encoding="utf-8"))["plc"]
    original = parse_uf2(base, dict(target, rawSha256=BASE_RAW_SHA))
    updated = bytearray(original)
    end = FLASH
    for address, data in edits().items():
        require(end <= address and address + len(data) <= TABLE_B, "overlap or table B write")
        end = address + len(data)
        updated[address - FLASH:end - FLASH] = data
    raw = bytes(updated)
    require(digest(raw) == RAW_SHA, "unexpected raw image")
    wrapped, _ = rebuild_uf2(base, original, raw, target)
    require(digest(wrapped) == UF2_SHA, "unexpected UF2 image")
    return original, raw, wrapped


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", nargs="?", type=Path, help="reviewed circular-RX PLC UF2")
    parser.add_argument("--emit", action="store_true", help="write the verified image under build/")
    args = parser.parse_args()
    if args.base is None:
        if args.emit:
            parser.error("--emit requires a base image")
        edits()
        print("Verified authored Thumb code and addresses:", CODE_SHA)
        return
    _, _, image = build(args.base.read_bytes())
    print("Verified ambient UF2:", digest(image))
    if args.emit:
        OUTPUT.parent.mkdir(parents=True, exist_ok=True)
        with OUTPUT.open("xb") as stream:
            stream.write(image)
        require(OUTPUT.read_bytes() == image, "file readback failed")
        print(OUTPUT)


if __name__ == "__main__":
    main()
