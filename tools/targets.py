"""Firmware versions that the patch and the tests support. Every address comes from analysis of that image."""

import hashlib
import importlib.util
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType

ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class Hook:
    symbol: str
    original: int
    sites: tuple[int, ...]


@dataclass(frozen=True)
class BytePatch:
    address: int
    original: bytes
    replacement: bytes


@dataclass(frozen=True)
class MotionModule:
    write_register: int
    read_register: int
    delay: int
    motion_getter: int
    switch_fill: int
    switch_tail: int
    state_address: int


@dataclass(frozen=True)
class PairingModule:
    scan_buttons: int
    scan_site: int
    settings_load: int
    settings_load_site: int
    save_mode: int
    save_settings: int
    system_reset: int
    gpio_reset_bits: int
    delay_10ms: int
    ticks_for_ms: int


def load_cryptdo() -> ModuleType:
    spec = importlib.util.spec_from_file_location("cryptdo8", ROOT / "cryptdo8.py")
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load cryptdo8.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@dataclass(frozen=True)
class Target:
    name: str
    image: str
    sha256: str
    header_version: int
    functions: str
    dispatcher: int
    ds4_builder: int
    ds4_builder_arguments: int
    dinput_builder: int
    sample_motion: int
    memcpy: int
    zero_fill: int
    usb_attached: int
    usb_send: int
    bluetooth_send: int
    report_buffer: int
    bluetooth_flag: int
    systick_ms: int
    hooks: tuple[Hook, ...]
    motion: MotionModule | None = None
    pairing: PairingModule | None = None
    byte_patches: tuple[BytePatch, ...] = ()
    official: str = ""  # the vendor .dat that the image is decrypted from (not in the repository)

    def _decrypt_official(self) -> bytes:
        source = ROOT / self.official
        if not self.official or not source.exists():
            raise FileNotFoundError(f"put the official firmware at {self.official or '(none)'}: {self.image} is made from it")
        cryptdo = load_cryptdo()
        cipher = cryptdo.CIPHERS["gd32"]
        raw = source.read_bytes()
        return bytes(cryptdo.decrypt_section(raw, cryptdo.parse_sections(raw)[0], cipher))

    def image_bytes(self) -> bytes:
        """The decrypted image. If it is not on disk yet, it is made from the official .dat and kept."""
        path = ROOT / self.image
        if not path.exists():
            path.write_bytes(self._decrypt_official())
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != self.sha256:
            raise ValueError(f"{self.image} is not the expected {self.name} image")
        return data


V207 = Target(
    name="v207",
    image="sn30_v207.bin",
    sha256="6789632b13bb1a449c0a8c6a6e455f353eb660e12a7aa49bce6a2414e61dd733",
    header_version=207,
    official="fw_v207/Firmware_SF30&SN30_Pro_V2.07.dat",
    functions="ghidra_v207/functions.txt",
    dispatcher=0x08009310,
    ds4_builder=0x08007658,
    ds4_builder_arguments=4,
    dinput_builder=0x080070C8,
    sample_motion=0x0800823C,
    memcpy=0x0800357C,
    zero_fill=0x080035AE,
    usb_attached=0x08008C8C,
    usb_send=0x0800CA20,
    bluetooth_send=0x08013A34,
    report_buffer=0x200005B6,
    bluetooth_flag=0x200002A0,
    systick_ms=0x20000054,
    hooks=(
        Hook("ds4_report_with_motion", 0x08007658, (0x080094AA, 0x08009592)),
        Hook("motion_init", 0x08004580, (0x08007C4A, 0x08007E68, 0x0801406C)),
        Hook("motion_read_latest", 0x080064A8, (0x08006F24,)),
        Hook("motion_switch_fill", 0x0800B8E8, (0x0800B9E2, 0x0800BB14)),
        Hook("pairing_scan_buttons", 0x0800A624, (0x080077A6,)),
        Hook("pairing_settings_load", 0x08007E74, (0x08004504,)),
        Hook("dinput_force_extended", 0x08009310, (0x08006D44,)),
        Hook("dinput_timestamp", 0x080067CC, (0x08006F46,)),
    ),
    motion=MotionModule(
        write_register=0x08004612,
        read_register=0x0800464C,
        delay=0x08004510,
        motion_getter=0x080064A8,
        switch_fill=0x0800B8E8,
        switch_tail=0x0800BA34,
        state_address=0x20003000,
    ),
    byte_patches=(
        # The D-input report id of the extended report: 4 (vendor report) -> 3 (the normal gamepad report).
        BytePatch(0x08009344, bytes.fromhex("4ff0040b"), bytes.fromhex("4ff0030b")),
        # Both HID descriptors (USB and Bluetooth): the 22 bytes after the buttons join report 3 as a vendor tail.
        BytePatch(0x080175AE, bytes.fromhex("0600ff850409237508951f8103"), bytes.fromhex("0600ff092325ff7508951681" "03")),
        BytePatch(0x08017D7B, bytes.fromhex("0600ff850409237508951f8103"), bytes.fromhex("0600ff092325ff7508951681" "03")),
    ),
    pairing=PairingModule(
        scan_buttons=0x0800A624,
        scan_site=0x080077A6,
        settings_load=0x08007E74,
        settings_load_site=0x08004504,
        save_mode=0x0800A91C,
        save_settings=0x08010F80,
        system_reset=0x08009BE4,
        gpio_reset_bits=0x08005ECA,
        delay_10ms=0x080052D2,
        ticks_for_ms=0x0800E03C,
    ),
)

TARGETS = {target.name: target for target in (V207,)}
