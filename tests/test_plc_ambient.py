"""Offline Thumb checks for the DP104 ambient overlay. No keyboard or USB access."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import random
import struct
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from build_plc_ambient import (
    AMBIENT_TAIL, CLEAN_BRANCH, FLASH, GATE, KEY_RETURN, MIRROR, PREDICATE,
    UNWIND, assemble, build, edits, require,
)

# Each record contains a synthetic 64 KiB SRAM image. The ARM Linux harness
# checks callee-saved registers and the stack after calling each Thumb entry.
DRIVER = """
run:
 movs r0,#0
 mov.w r1,#0x20000000
 mov.w r2,#0x10000
 movs r7,#3
 svc #0
 cmp r0,#0
 beq done
 cmp.w r0,#0x10000
 bne broken
 movw r3,#0xff00
 movt r3,#0x2000
 ldr r3,[r3]
 movs r4,#44
 movs r5,#55
 movs r6,#66
 mov r8,sp
 movs r0,#0
 movs r1,#3
 movs r2,#5
 mov r9,r3
 movs r3,#7
 blx r9
 cmp r8,sp
 bne broken
 cmp r4,#44
 bne broken
 cmp r5,#55
 bne broken
 cmp r6,#66
 bne broken
 movw r3,#0xff04
 movt r3,#0x2000
 str r0,[r3]
 movs r0,#1
 mov.w r1,#0x20000000
 mov.w r2,#0x10000
 movs r7,#4
 svc #0
 cmp.w r0,#0x10000
 bne broken
 b run
broken:
 movs r0,#99
done:
 movs r7,#1
 svc #0
"""

KEY, AMBIENT, PRED, SETTER = 0x0800E9B1, 0x0800FBF5, PREDICATE | 1, 0x0800DD31
KEY_RAM = slice(0x2348, 0x2480)
KEY_PWM = slice(0x3814, 0x41D4)
AMBIENT_RAM = slice(0x123D, 0x1288)
AMBIENT_PWM = slice(0xC844, 0xCA9C)
CONTROL = slice(0xED64, 0xED68)
SIZE = 65536


def check_source():
    from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB, CS_MODE_MCLASS

    decoder = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
    locations = edits()
    for location, offset, mnemonic, target in [
        (CLEAN_BRANCH, 0, "beq.w", UNWIND),
        (KEY_RETURN, 0, "b.w", MIRROR),
        (AMBIENT_TAIL, 0, "b.w", GATE),
        (PREDICATE, 12, "b.w", 0x080184E4),
        (MIRROR, 42, "bl", 0x080184E4),
        (MIRROR, 52, "bl", 0x0800FBF4),
    ]:
        code = locations[location][offset:offset + 4]
        op = next(decoder.disasm_lite(code, location + offset))
        require(op[2:] == (mnemonic, f"#{target:#x}"), f"unexpected branch {op}")
    for address in (PREDICATE, MIRROR):
        require(locations[address][-4:] == struct.pack("<I", 0x2000ED64), "state address")
    try:
        build(bytes(512))
    except ValueError as exc:
        require("circular-RX" in str(exc), "wrong input guard")
    else:
        raise AssertionError("invalid base accepted")


def fixture(flash):
    driver = assemble(DRIVER, 0x10000)
    ident = b"\x7fELF" + bytes([1, 1, 1]) + bytes(9)
    header = struct.pack("<16sHHIIIIIHHHHHH", ident, 2, 40, 1, 0x10001,
                         52, 0, 0x05000200, 52, 32, 3, 0, 0, 0)
    for offset, address, length, memory, flags in [
        (4096, 0x10000, len(driver), len(driver), 5),
        (8192, FLASH, len(flash), len(flash), 5),
        (0, 0x20000000, 0, SIZE, 6),
    ]:
        header += struct.pack("<8I", 1, offset, address, address, length, memory, flags, 4096)
    return header.ljust(4096, b"\0") + driver.ljust(4096, b"\0") + flash


# Run on Linux or the project's Ubuntu WSL environment. File-backed stdin
# lets the ARM driver read each 64 KiB record in a single syscall.
RUNNER = """
import os, subprocess, sys
def mem(name, data):
    fd = os.memfd_create(name)
    if os.write(fd, data) != len(data):
        raise RuntimeError("short write")
    os.lseek(fd, 0, 0)
    return fd
data = sys.stdin.buffer.read()
end = 4 + int.from_bytes(data[:4], 'little')
exe = mem('ambient_cpu', data[4:end])
os.fchmod(exe, 0o500)
inp = mem('fixture', data[end:])
os.chdir('/')
p = subprocess.run(['/usr/bin/qemu-arm', '-cpu', 'cortex-a15', '/proc/self/fd/' + str(exe)],
                   pass_fds=(exe,), stdin=inp, timeout=20)
sys.exit(p.returncode)
"""


def execute(flash, rows):
    blob = fixture(flash)
    command = ["wsl.exe", "-d", "Ubuntu", "--exec", "/usr/bin/python3"] if os.name == "nt" else [sys.executable]
    result = subprocess.run(command + ["-I", "-B", "-c", RUNNER],
                            input=struct.pack("<I", len(blob)) + blob + b"".join(rows),
                            stdout=subprocess.PIPE, timeout=45, check=True)
    require(len(result.stdout) == SIZE * len(rows), "missing CPU results")
    return [result.stdout[i:i + SIZE] for i in range(0, len(result.stdout), SIZE)]


def setup(target=KEY, active=1, diagnostic=0, latch=0, enabled=1, dirty=1, brightness=80):
    ram = bytearray(SIZE)
    struct.pack_into("<I", ram, 0xFF00, target)
    ram[CONTROL] = bytes([active, diagnostic, latch, 0])
    ram[0x805] = ram[0x42B5] = 1  # bypass peripheral initialization
    ram[0x252C] = dirty
    ram[0x2488] = 4 | enabled
    ram[0x248B] = brightness
    ram[0x2FC:0x301] = bytes([0, 25, 0, 25, 25])
    rng = random.Random(12 + brightness)
    ram[AMBIENT_RAM] = rng.randbytes(75)
    ram[KEY_RAM] = rng.randbytes(312)
    ram[KEY_PWM] = bytes([0x5D]) * 2496
    ram[AMBIENT_PWM] = bytes([0x73]) * 600
    return ram


def encode(data):
    return bytes(0x60 if b & (1 << i) else 0x2A for b in data for i in reversed(range(8)))


def compare(before, actual):
    expected = before.copy()
    target = struct.unpack_from("<I", before, 0xFF00)[0]
    active, diagnostic, latch, _ = before[CONTROL]
    enabled = before[0x2488] & 1
    stock = target == AMBIENT and not latch
    if target == KEY and before[0x252C]:
        expected[KEY_PWM] = encode(before[KEY_RAM])
        expected[0x252C] = 0
        mirror = active and not diagnostic and enabled
        expected[0xED66] = int(mirror)
        if mirror:
            pixels = before[KEY_RAM][79 * 3:]
            expected[AMBIENT_PWM] = encode(bytes(x * before[0x248B] >> 10 for x in pixels))
        else:
            stock = bool(latch)
    elif target == PRED:
        require(struct.unpack_from("<I", actual, 0xFF04)[0] == active, "setter predicate")
    elif target == SETTER and not active:
        expected[0x2348:0x234B] = bytes([5, 3, 7])
        expected[0x252C] = 1
    if not enabled and (stock or target == AMBIENT):
        expected[AMBIENT_RAM] = bytes(75)
    if stock:
        expected[AMBIENT_PWM] = encode(expected[AMBIENT_RAM])
    expected[0xFF04:0xFF08] = actual[0xFF04:0xFF08]  # caller-saved result register
    if expected != actual:
        diff = next(i for i in range(SIZE) if expected[i] != actual[i])
        raise AssertionError(f"entry {target:#x}, SRAM offset {diff:#x}, flags {before[CONTROL].hex()}")


def suite(original, updated):
    rows = [setup(KEY, a, d, l, e, k, b)
            for a, d in [(0, 0), (1, 0), (1, 1)] for l in range(2)
            for e in range(2) for k in range(2) for b in (0, 1, 15, 32, 79, 80)]
    rows += [setup(AMBIENT, enabled=e, latch=l) for e in range(2) for l in range(2)]
    rows += [setup(t, active=a, dirty=0) for a in range(2) for t in (PRED, SETTER)]
    for row, old, new in zip(rows, execute(original, rows), execute(updated, rows)):
        compare(row, new)
        require(old[KEY_PWM] == new[KEY_PWM] and old[KEY_RAM] == new[KEY_RAM], "key output changed")
        require(old[0x2488:0x2490] == new[0x2488:0x2490], "ambient configuration changed")
        if not row[0xED64] and not row[0xED66]:
            require(old[:0xFF04] == new[:0xFF04], "stock-only path changed")

    # Carry the actual state across host updates, built-in effects, off/on and release.
    row = setup()
    steps = [(KEY, 1, 1, 1), (AMBIENT, 1, 1, 0), (KEY, 1, 1, 0),
             (KEY, 1, 1, 1), (AMBIENT, 1, 0, 0), (KEY, 1, 0, 1),
             (KEY, 1, 1, 1), (KEY, 0, 1, 1), (AMBIENT, 0, 1, 0)]
    for i, (target, active, enabled, dirty) in enumerate(steps):
        row[0xED64] = active
        row[0x2488] = 4 | enabled
        row[0x252C] = dirty
        if target == KEY and dirty:
            row[KEY_RAM] = random.Random(i).randbytes(312)
        if target == AMBIENT:
            row[AMBIENT_RAM] = bytes([23, 45, 12]) * 25
        struct.pack_into("<I", row, 0xFF00, target)
        result = execute(updated, [row])[0]
        compare(row, result)
        row = bytearray(result)
    require(row[0xED66] == 0 and row[AMBIENT_PWM] == encode(bytes([23, 45, 12]) * 25), "release")
    print(f"PASS: {len(rows)} differential cases, {len(steps)} handoff steps")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", nargs="?", type=Path, help="exact circular-RX PLC UF2 for QEMU")
    args = parser.parse_args()
    check_source()
    print("PASS: overlay, branch targets, state addresses and base-image guard")
    if args.base:
        baseline, candidate, _ = build(args.base.read_bytes())
        suite(baseline, candidate)
