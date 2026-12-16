#!/usr/bin/env python3
"""Build the patched firmware: compile src/, append the code, redirect call sites, encrypt.

Usage: patch.py [--target v207] [--output DIR]
Needs fw_v207/Firmware_SF30&SN30_Pro_V2.07.dat (the official file). The decrypted image is made from it.
The image of the chosen target is hash checked, so no other image is patched by accident.
"""

import argparse
import re
import struct
import subprocess
import sys
from pathlib import Path

from targets import TARGETS, Target, load_cryptdo

ROOT = Path(__file__).resolve().parent.parent
IMAGE_BASE = 0x08003400
BLOCK_BYTES = 512
FLASH_LIMIT = 0x0801FC00
COMPILER = "arm-none-eabi-gcc"
FLAGS = [
    "-mcpu=cortex-m3", "-mthumb", "-Os", "-std=c17", "-ffreestanding", "-fno-builtin",
    "-fno-common", "-ffunction-sections", "-Wall", "-Wextra", "-Wpedantic", "-Wconversion", "-Werror",
]


def target_header(target: Target) -> str:
    motion = target.motion
    extra = "#define SN30_HAVE_MOTION_MODULE 0\n"
    if motion is not None:
        extra = (
            "#define SN30_HAVE_MOTION_MODULE 1\n"
            f"#define SN30_WRITE_REGISTER {motion.write_register:#x}u\n"
            f"#define SN30_READ_REGISTER {motion.read_register:#x}u\n"
            f"#define SN30_DELAY {motion.delay:#x}u\n"
            f"#define SN30_MOTION_GETTER {motion.motion_getter:#x}u\n"
            f"#define SN30_SWITCH_FILL {motion.switch_fill:#x}u\n"
            f"#define SN30_SWITCH_TAIL {motion.switch_tail:#x}u\n"
            f"#define SN30_ZERO_FILL {target.zero_fill:#x}u\n"
        )
    pairing = target.pairing
    if pairing is None:
        extra += "#define SN30_HAVE_PAIRING_MODULE 0\n"
    else:
        extra += (
            "#define SN30_HAVE_PAIRING_MODULE 1\n"
            f"#define SN30_SCAN_BUTTONS {pairing.scan_buttons:#x}u\n"
            f"#define SN30_SETTINGS_LOAD {pairing.settings_load:#x}u\n"
            f"#define SN30_SAVE_MODE {pairing.save_mode:#x}u\n"
            f"#define SN30_SAVE_SETTINGS {pairing.save_settings:#x}u\n"
            f"#define SN30_SYSTEM_RESET {pairing.system_reset:#x}u\n"
            f"#define SN30_GPIO_RESET_BITS {pairing.gpio_reset_bits:#x}u\n"
            f"#define SN30_DELAY_10MS {pairing.delay_10ms:#x}u\n"
            f"#define SN30_TICKS_FOR_MS {pairing.ticks_for_ms:#x}u\n"
        )
    return extra + (
        f"#define SN30_DISPATCHER {target.dispatcher:#x}u\n"
        f"#define SN30_SAMPLE_MOTION {target.sample_motion:#x}u\n"
        f"#define SN30_DS4_BUILDER {target.ds4_builder:#x}u\n"
        f"#define SN30_DS4_BUILDER_ARGUMENTS {target.ds4_builder_arguments}\n"
        f"#define SN30_SYSTICK_MS {target.systick_ms:#x}u\n"
    )


def encode_bl(source: int, target: int) -> bytes:
    offset = target - (source + 4)
    if offset % 2 != 0 or not -(1 << 24) <= offset < (1 << 24):
        raise ValueError(f"bl from {source:#x} to {target:#x} is out of range")
    sign = (offset >> 24) & 1
    i1 = (offset >> 23) & 1
    i2 = (offset >> 22) & 1
    j1 = (~(i1 ^ sign)) & 1
    j2 = (~(i2 ^ sign)) & 1
    first = 0xF000 | (sign << 10) | ((offset >> 12) & 0x3FF)
    second = 0xD000 | (j1 << 13) | (j2 << 11) | ((offset >> 1) & 0x7FF)
    return struct.pack("<HH", first, second)


def decode_bl(source: int, data: bytes) -> int:
    first, second = struct.unpack("<HH", data)
    if first & 0xF800 != 0xF000 or second & 0xD000 != 0xD000:
        raise ValueError(f"no bl at {source:#x}")
    sign = (first >> 10) & 1
    j1 = (second >> 13) & 1
    j2 = (second >> 11) & 1
    i1 = (~(j1 ^ sign)) & 1
    i2 = (~(j2 ^ sign)) & 1
    offset = (sign << 24) | (i1 << 23) | (i2 << 22) | ((first & 0x3FF) << 12) | ((second & 0x7FF) << 1)
    if sign:
        offset -= 1 << 25
    return source + 4 + offset


def run(command: list[str]) -> str:
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    return result.stdout


def build_code(base: int, workdir: Path, target: Target, state_address: int) -> tuple[bytes, dict[str, int]]:
    workdir.mkdir(parents=True, exist_ok=True)
    (workdir / "target.h").write_text(target_header(target))
    objects: list[str] = []
    for source in sorted((ROOT / "src").glob("*.c")):
        output = workdir / (source.stem + ".o")
        run([COMPILER, *FLAGS, f"-I{workdir}", "-c", str(source), "-o", str(output)])
        objects.append(str(output))
    elf = workdir / "patch.elf"
    run([
        COMPILER, "-mcpu=cortex-m3", "-mthumb", "-nostdlib", "-nostartfiles",
        f"-Wl,--defsym=patch_base={base:#x}", f"-Wl,--defsym=motion_state_base={state_address:#x}", f"-Wl,-T,{ROOT / 'src' / 'patch.ld'}",
        "-Wl,--fatal-warnings", *objects, "-o", str(elf),
    ])
    binary = workdir / "patch.bin"
    run(["arm-none-eabi-objcopy", "-O", "binary", "-j", ".text", str(elf), str(binary)])
    symbols: dict[str, int] = {}
    for line in run(["arm-none-eabi-nm", str(elf)]).splitlines():
        match = re.fullmatch(r"([0-9a-f]+) [Tt] (\w+)", line.strip())
        if match is not None:
            symbols[match.group(2)] = int(match.group(1), 16) & ~1
    return binary.read_bytes(), symbols


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", choices=sorted(TARGETS), default="v207")
    parser.add_argument("--output", type=Path, default=ROOT / "build")
    arguments = parser.parse_args()
    target = TARGETS[arguments.target]
    image = target.image_bytes()
    base = IMAGE_BASE + len(image)
    out = arguments.output / target.name
    state_address = target.motion.state_address if target.motion is not None else 0x20003000
    code, symbols = build_code(base, out / "obj", target, state_address)
    patched = bytearray(image + code)
    site_count = 0
    for hook in target.hooks:
        for site in hook.sites:
            offset = site - IMAGE_BASE
            found = decode_bl(site, bytes(patched[offset : offset + 4]))
            if found != hook.original:
                sys.stderr.write(f"call site {site:#x} calls {found:#x}, expected {hook.original:#x}\n")
                return 1
            if hook.symbol not in symbols:
                sys.stderr.write(f"symbol {hook.symbol} is missing from the patch code\n")
                return 1
            encoded = encode_bl(site, symbols[hook.symbol])
            if decode_bl(site, encoded) != symbols[hook.symbol]:
                raise RuntimeError("bl encoder failed its round trip")
            patched[offset : offset + 4] = encoded
            site_count += 1
    for byte_patch in target.byte_patches:
        offset = byte_patch.address - IMAGE_BASE
        length = len(byte_patch.original)
        if len(byte_patch.replacement) != length or bytes(patched[offset : offset + length]) != byte_patch.original:
            sys.stderr.write(f"bytes at {byte_patch.address:#x} are not the expected ones\n")
            return 1
        patched[offset : offset + length] = byte_patch.replacement
    padding = -len(patched) % BLOCK_BYTES
    patched += b"\xff" * padding
    if IMAGE_BASE + len(patched) > FLASH_LIMIT:
        sys.stderr.write("patched image is larger than the flash limit\n")
        return 1
    cryptdo = load_cryptdo()
    cipher = cryptdo.CIPHERS["gd32"]
    section = cryptdo.build_section(bytes(patched), cipher, target.header_version, IMAGE_BASE, len(patched), 0)
    parsed = cryptdo.parse_sections(section)[0]
    if bytes(cryptdo.decrypt_section(section, parsed, cipher)) != bytes(patched):
        raise RuntimeError("encrypted image does not decrypt to the patched image")
    out.mkdir(parents=True, exist_ok=True)
    (out / f"sn30_{target.name}_motion.bin").write_bytes(bytes(patched))
    (out / f"Firmware_SF30&SN30_Pro_{target.name}_motion.dat").write_bytes(section)
    sys.stdout.write(
        f"code {len(code)} bytes at {base:#010x}; image {len(image)} -> {len(patched)} bytes; "
        f"{site_count} call sites; symbols {sorted(symbols)}\n"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
