#!/usr/bin/env python3
"""Merge KW43 nbu-trigger.bin and an NBU .sb4 image into a single flashable .bin (and flash via ISP).

Layout of the generated combo binary (flashed at active FLW physical base, e.g. 0x00048000 / 0x00058000):
  - Offset 0x00000000 .. len(trigger)-1 : nbu-trigger.bin  (active FLW physical base -> FLW 0x00800000)
  - Offset len(trigger) .. sb4_off-1    : 0xFF padding     (up to NBU_UPDATE_IMG_ADDR - 1)
  - Offset sb4_off .. end               : NBU .sb4 image   (NBU_UPDATE_IMG_ADDR, e.g. 0x00080000)

One-step flashing:
  - Build and flash directly over COM/ISP (default, uses SPSDK native API):
      python kw43_nbu_flash.py -f kw43_nbu_ble_hosted.sb4 -p COM15,460800
  - Flash NBU and then flash main-core app (.elf or .bin):
      python kw43_nbu_flash.py -f kw43_nbu_ble_hosted.sb4 -p COM15,460800 --app wireless_uart_bm.elf
  - Dry-run (probes live ISP read-only for true addresses, builds exact combo .bin, skips erase/write/reset):
      python kw43_nbu_flash.py -f kw43_nbu_ble_hosted.sb4 -p COM15,460800 --dry-run
  - Offline dry-run (when both --base-addr and --sb4-addr are explicitly given):
      python kw43_nbu_flash.py -f kw43_nbu_ble_hosted.sb4 --dry-run --base-addr 0x48000 --sb4-addr 0x80000
"""

import argparse
import logging
from pathlib import Path
import struct
import sys
import time
from typing import Optional

SCRIPT_DIR = Path(__file__).resolve().parent

DEFAULT_TRIGGER_BIN = SCRIPT_DIR / "nbu-trigger.bin"
DEFAULT_SB4_FILE = SCRIPT_DIR / "kw43_nbu_ble_hosted.sb4"
DEFAULT_IFR0_FILE = SCRIPT_DIR / "kw43IFR0LOCAnchor.bin"

# KW43 Flash & IFR constants
MAIN_APP_PHYS_ADDR = 0x00058000  # Fallback physical flash start when not probing ISP
TRDC_FLW_ABASE_SHIFT = 15        # TRDC_FLW_ABASE[21:15] hardware granularity = 32 KiB
FLW_BASE_STEP = 1 << TRDC_FLW_ABASE_SHIFT  # 0x00008000 (32 KiB)
FLW_BASE_MIN_ADDR = 0x00030000   # 192 KiB (first 32 KiB boundary > 180 KiB)
FLW_BASE_MAX_ADDR = 0x00070000   # 448 KiB (below default 0x00080000 staging slot)
FLW_BASE_CANDIDATES = tuple(range(FLW_BASE_MIN_ADDR, FLW_BASE_MAX_ADDR + 1, FLW_BASE_STEP))
MAIN_APP_FLW_ADDR = 0x00800000   # Logical FLW window start (used by J-Link/J-Flash)
MAIN_APP_FLW_SIZE = 0x00180000   # 1.5 MiB FLW window end (0x00980000)
MAX_APP_FLASH_SIZE = MAIN_APP_FLW_SIZE - FLW_BASE_MIN_ADDR  # 0x150000 (~1.31 MiB max main-core flash)
DEFAULT_SB4_PHYS_ADDR = 0x00080000
FLASH_SECTOR_SIZE = 0x2000       # 8 KB sector size on KW43
DEFAULT_PAD_BYTE = 0xFF

IFR_NBU_RECOVERY_ADDR_OFFSET = 0x01000330
IFR_NBU_UPDATE_ADDR_OFFSET = 0x01000334
IFR_NBU_ADDR_SHIFT = 11
IFR_NBU_ADDR_WIDTH = 32 - IFR_NBU_ADDR_SHIFT  # 21 bits: [31:11]
IFR_NBU_ADDR_MASK = (1 << IFR_NBU_ADDR_WIDTH) - 1  # 0x1FFFFF
IFR_NBU_ADDR_UNIT = 4096  # 4 KiB (0x1000)
IFR0_LOC_ADDR = 0x11002000
IFR0_LOC_ERASE_SIZE = 0x1800

DEFAULT_ISP_BAUDRATE = 460800
DEFAULT_MONITOR_BAUDRATE = 115200
DEFAULT_TIMEOUT_MS = 5000
DEFAULT_ROM_WAIT_SECONDS = 15
DEFAULT_TRIGGER_DETECT_TIMEOUT = 60
TRIGGER_CONFIRM_MARKERS = (
    "Triggering BOOTLOADER_ForceNBUUpdate",
    "[NBU] STEP1",
    "Input any char to trigger NBU update",
)


def parse_int_auto(value: str) -> int:
    """Parse decimal or hex integer string (e.g., '0x80000' or '524288')."""
    try:
        return int(value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid integer value: {value}") from exc


def align_up(size: int, alignment: int) -> int:
    """Align size upward to the nearest multiple of alignment."""
    return ((size + alignment - 1) // alignment) * alignment


def build_combo_binary(
    trigger_path: Path,
    sb4_path: Path,
    base_addr: int,
    sb4_addr: int,
    pad_byte: int,
) -> tuple[bytes, int, int, int]:
    """Combine trigger binary and .sb4 with padding so .sb4 starts at sb4_addr.

    Returns (combo_bytes, trigger_len, pad_len, sb4_len).
    """
    if not trigger_path.is_file():
        raise FileNotFoundError(f"Trigger binary not found: {trigger_path}")
    if not sb4_path.is_file():
        raise FileNotFoundError(f"SB4 file not found: {sb4_path}")
    if not (0 <= pad_byte <= 0xFF):
        raise ValueError(f"Pad byte must be in 0x00..0xFF, got 0x{pad_byte:X}")
    if sb4_addr <= base_addr:
        raise ValueError(
            f"SB4 address (0x{sb4_addr:08X}) must be greater than base address (0x{base_addr:08X})."
        )

    trigger_data = trigger_path.read_bytes()
    sb4_data = sb4_path.read_bytes()
    if not trigger_data:
        raise ValueError(f"Trigger binary is empty: {trigger_path}")
    if not sb4_data:
        raise ValueError(f"SB4 file is empty: {sb4_path}")

    sb4_offset = sb4_addr - base_addr
    if len(trigger_data) > sb4_offset:
        raise ValueError(
            f"Trigger binary ({len(trigger_data)} bytes / 0x{len(trigger_data):X}) "
            f"exceeds available space before SB4 (0x{sb4_offset:X} bytes)."
        )

    pad_len = sb4_offset - len(trigger_data)
    combo = bytearray(sb4_offset + len(sb4_data))
    combo[0 : len(trigger_data)] = trigger_data
    combo[len(trigger_data) : sb4_offset] = bytes([pad_byte]) * pad_len
    combo[sb4_offset : sb4_offset + len(sb4_data)] = sb4_data
    return bytes(combo), len(trigger_data), pad_len, len(sb4_data)


def resolve_port_and_baudrate(
    port_spec: str, baudrate_arg: Optional[int]
) -> tuple[str, int]:
    """Resolve COM port and baudrate from '-p COMx[,BAUD]' and optional '-b BAUD'."""
    parts = [p.strip() for p in port_spec.split(",")]
    if len(parts) > 2 or not parts[0]:
        raise ValueError(
            f"Invalid --port specification '{port_spec}'. Expected 'COMx' or 'COMx,BAUDRATE'."
        )
    port = parts[0]
    port_baudrate: Optional[int] = None
    if len(parts) == 2:
        try:
            port_baudrate = int(parts[1], 10)
        except ValueError as exc:
            raise ValueError(f"Invalid baudrate '{parts[1]}' in '{port_spec}'.") from exc

    if port_baudrate is not None and baudrate_arg is not None and port_baudrate != baudrate_arg:
        raise ValueError(
            f"Conflicting baudrates: --port has {port_baudrate}, --baudrate has {baudrate_arg}."
        )
    baudrate = (
        port_baudrate
        if port_baudrate is not None
        else (baudrate_arg if baudrate_arg is not None else DEFAULT_ISP_BAUDRATE)
    )
    if baudrate <= 0:
        raise ValueError(f"Baudrate must be positive, got {baudrate}.")
    return port, baudrate


def extract_flw_bin_from_elf(elf_data: bytes, elf_path: Path) -> bytes:
    """Extract contiguous main-core FLW (0x00800000..0x0097FFFF) PT_LOAD segments from an ELF32 file."""
    if len(elf_data) < 52 or elf_data[:4] != b"\x7fELF":
        raise ValueError(f"Invalid ELF header in '{elf_path}'.")
    if elf_data[4] != 1 or elf_data[5] != 1:
        raise ValueError(
            f"Unsupported ELF format in '{elf_path}' (expected 32-bit little-endian ARM ELF)."
        )

    e_phoff = struct.unpack_from("<I", elf_data, 28)[0]
    e_phentsize, e_phnum = struct.unpack_from("<HH", elf_data, 42)
    if e_phoff == 0 or e_phnum == 0 or e_phentsize < 32:
        raise ValueError(f"ELF '{elf_path}' has no program headers.")
    if e_phoff + e_phnum * e_phentsize > len(elf_data):
        raise ValueError(f"ELF '{elf_path}' program header table is truncated.")

    flw_end = MAIN_APP_FLW_ADDR + MAIN_APP_FLW_SIZE
    selected: list[tuple[int, int, int]] = []  # (rel_offset, file_offset, file_size)
    skipped: list[tuple[int, int]] = []        # (paddr, file_size)

    for idx in range(e_phnum):
        p_type, p_off, _p_vaddr, p_paddr, p_filesz, _p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<8I", elf_data, e_phoff + idx * e_phentsize)
        )
        if p_type != 1 or p_filesz == 0:
            continue
        if p_off + p_filesz > len(elf_data):
            raise ValueError(f"ELF '{elf_path}' PT_LOAD[{idx}] exceeds file size.")
        if MAIN_APP_FLW_ADDR <= p_paddr < flw_end:
            rel_off = p_paddr - MAIN_APP_FLW_ADDR
            if rel_off + p_filesz > MAX_APP_FLASH_SIZE:
                raise ValueError(
                    f"ELF '{elf_path}' PT_LOAD[{idx}] at 0x{p_paddr:08X} (size 0x{p_filesz:X}) "
                    f"exceeds max main-core flash size (0x{MAX_APP_FLASH_SIZE:X})."
                )
            selected.append((rel_off, p_off, p_filesz))
        else:
            skipped.append((p_paddr, p_filesz))

    if not selected:
        raise ValueError(
            f"No PT_LOAD segments found in FLW range 0x{MAIN_APP_FLW_ADDR:08X}..0x{flw_end - 1:08X} "
            f"inside '{elf_path}'."
        )

    total_len = max(rel_off + fsz for rel_off, _foff, fsz in selected)
    out = bytearray([DEFAULT_PAD_BYTE]) * total_len
    for rel_off, foff, fsz in selected:
        out[rel_off : rel_off + fsz] = elf_data[foff : foff + fsz]

    if skipped:
        skipped_desc = ", ".join(f"0x{addr:08X}({sz}B)" for addr, sz in skipped)
        print(f"[INFO] Skipped non-FLW ELF PT_LOAD segments: {skipped_desc}")
    print(
        f"[INFO] Extracted {len(selected)} FLW PT_LOAD segment(s) from {elf_path.name}: "
        f"{total_len} bytes (0x{total_len:X})"
    )
    return bytes(out)


def validate_app_binary(app_path: Path) -> tuple[bytes, Path]:
    """Validate and load a main-core application (.elf or raw .bin) for ISP write-memory.

    If an ELF file is provided, extracts only the FLW (0x00800000..0x0097FFFF) PT_LOAD
    segments purely in memory without writing an intermediate .bin file to disk.
    """
    if not app_path.is_file():
        raise FileNotFoundError(f"Application file not found: {app_path}")
    file_size = app_path.stat().st_size
    if file_size == 0:
        raise ValueError(f"Application file is empty: {app_path}")

    with app_path.open("rb") as fp:
        magic = fp.read(4)

    if magic == b"\x7fELF":
        elf_data = app_path.read_bytes()
        extracted = extract_flw_bin_from_elf(elf_data, app_path)
        return extracted, app_path

    if file_size > MAX_APP_FLASH_SIZE:
        raise ValueError(
            f"Raw .bin file '{app_path}' is {file_size} bytes (0x{file_size:X}), which exceeds "
            f"KW43 main-core flash capacity (0x{MAX_APP_FLASH_SIZE:X} / ~1.18 MiB). "
            "This usually means `objcopy -O binary` padded large gaps across non-FLW sections "
            "(such as NVM/RAM). Pass the `.elf` file directly to `--app` instead."
        )

    return app_path.read_bytes(), app_path


def load_trigger_and_sb4(
    trigger_path: Path,
    sb4_path: Path,
    base_addr: int,
    sb4_addr: int,
) -> tuple[bytes, bytes, int]:
    """Validate and load trigger binary and .sb4 image without padding.

    Returns (trigger_data, sb4_data, gap_len).
    """
    if not trigger_path.is_file():
        raise FileNotFoundError(f"Trigger binary not found: {trigger_path}")
    if not sb4_path.is_file():
        raise FileNotFoundError(f"SB4 file not found: {sb4_path}")
    if sb4_addr <= base_addr:
        raise ValueError(
            f"SB4 address (0x{sb4_addr:08X}) must be greater than base address (0x{base_addr:08X})."
        )
    trigger_data = trigger_path.read_bytes()
    sb4_data = sb4_path.read_bytes()
    if not trigger_data:
        raise ValueError(f"Trigger binary is empty: {trigger_path}")
    if not sb4_data:
        raise ValueError(f"SB4 file is empty: {sb4_path}")
    sb4_offset = sb4_addr - base_addr
    if len(trigger_data) > sb4_offset:
        raise ValueError(
            f"Trigger binary ({len(trigger_data)} B) exceeds space before SB4 "
            f"(0x{sb4_offset:X} B between 0x{base_addr:08X} and 0x{sb4_addr:08X})."
        )
    return trigger_data, sb4_data, sb4_offset - len(trigger_data)


def print_summary_and_commands(
    output_path: Optional[Path],
    trigger_path: Path,
    sb4_path: Path,
    base_addr: int,
    sb4_addr: int,
    pad_byte: int,
    trigger_len: int,
    pad_len: int,
    sb4_len: int,
    port: str,
    baudrate: int,
    app_path: Optional[Path] = None,
    app_addr: int = MAIN_APP_PHYS_ADDR,
    app_erase_size: Optional[int] = None,
    ifr_rec_word: Optional[int] = None,
    ifr_upd_word: Optional[int] = None,
) -> None:
    """Print NBU flash layout, address derivations, and equivalent blhost commands."""
    sb4_offset = sb4_addr - base_addr
    flw_sb4_addr = MAIN_APP_FLW_ADDR + sb4_offset
    payload_len = trigger_len + sb4_len
    total_span = sb4_offset + sb4_len
    erase_size = align_up(total_span, FLASH_SECTOR_SIZE)
    port_arg = port if baudrate == 57600 else f"{port},{baudrate}"

    print("\n================ NBU Flash Plan & Layout ================")
    if output_path is not None:
        print(f"Combo file  : {output_path} ({total_span} B, 8KB-aligned erase: 0x{erase_size:X})")
    print(
        f"ISP payload : {payload_len} bytes (0x{payload_len:X}) — "
        f"direct 2-segment write (skips {pad_len} B / 0x{pad_len:X} 0x{pad_byte:02X} gap)"
    )
    print("Address Derivation:")
    if ifr_rec_word is not None:
        print(
            f"  IFR[0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X}] (NBU_RECOVERY_IMG_ADDR): "
            f"{format_ifr_addr_derivation(ifr_rec_word)}"
        )
    if ifr_upd_word is not None:
        print(
            f"  IFR[0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X}] (NBU_UPDATE_IMG_ADDR)  : "
            f"{format_ifr_addr_derivation(ifr_upd_word)}"
        )
    print(
        f"  sb4_offset = NBU_UPDATE_IMG_ADDR (0x{sb4_addr:08X}) - FLW_BASE (0x{base_addr:08X}) "
        f"= 0x{sb4_offset:08X} ({sb4_offset} B)"
    )
    print(
        f"  gap_len    = sb4_offset (0x{sb4_offset:08X}) - trigger_len (0x{trigger_len:08X}) "
        f"= 0x{pad_len:08X} ({pad_len} B skipped during ISP write)"
    )
    print(
        f"  Seg 1 -> Phys 0x{base_addr:08X} .. 0x{base_addr + trigger_len - 1:08X} "
        f"(FLW 0x{MAIN_APP_FLW_ADDR:08X}) : {trigger_path.name} ({trigger_len} B)"
    )
    print(
        f"  Gap   -> Phys 0x{base_addr + trigger_len:08X} .. 0x{sb4_addr - 1:08X} "
        f"                  : erased 0x{pad_byte:02X} ({pad_len} B, not transferred)"
    )
    print(
        f"  Seg 2 -> Phys 0x{sb4_addr:08X} .. 0x{sb4_addr + sb4_len - 1:08X} "
        f"(FLW 0x{flw_sb4_addr:08X}) : {sb4_path.name} ({sb4_len} B)"
    )
    print("=========================================================")

    print("\n======== Equivalent blhost Commands (ISP Mode) ========")
    print(f"blhost -p {port_arg} get-property 1")
    print(f"blhost -p {port_arg} read-memory 0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X} 4")
    print(f"blhost -p {port_arg} flash-erase-all")
    if output_path is not None:
        print(f'blhost -p {port_arg} write-memory 0x{base_addr:08X} "{output_path}"')
    else:
        print(f'blhost -p {port_arg} write-memory 0x{base_addr:08X} "{trigger_path}"')
        print(f'blhost -p {port_arg} write-memory 0x{sb4_addr:08X} "{sb4_path}"')
    print(f"blhost -p {port_arg} reset")
    print("# Note: On KW43, press SW1 (Reset) or replug USB (without SW2) if ISP does not auto-exit.")
    if app_path is not None:
        print("")
        print("# After NBU install completes (board remains in ISP; re-enter ISP via SW2 + USB only if unreachable):")
        print(f"blhost -p {port_arg} get-property 1")
        if app_erase_size is not None:
            print(f"blhost -p {port_arg} flash-erase-region 0x{app_addr:08X} 0x{app_erase_size:X}")
        print(f'blhost -p {port_arg} write-memory 0x{app_addr:08X} "{app_path}"')
        if app_path.suffix.lower() == ".elf":
            print(
                "# Note: kw43_nbu_flash.py extracts FLW segments from .elf in memory "
                "(no intermediate .bin file created)."
            )
        print(f"blhost -p {port_arg} reset")
        print("# Note: Press SW1 (Reset) or replug USB (without SW2) to exit ISP and boot the app.")
    print("=======================================================")
    if output_path is not None:
        print(
            f'[TIP] J-Flash / J-Link can also flash "{output_path.name}" directly at '
            f"FLW address 0x{MAIN_APP_FLW_ADDR:08X} (maps to physical 0x{base_addr:08X}).\n"
        )


def print_blank_recovery_summary(
    trigger_path: Path,
    trigger_len: int,
    base_addr: int,
    sb4_path: Path,
    sb4_len: int,
    recovery_addr: int,
    port: str,
    baudrate: int,
    app_path: Optional[Path] = None,
    app_addr: Optional[int] = None,
    app_erase_size: Optional[int] = None,
    ifr_rec_word: Optional[int] = None,
    ifr_upd_word: Optional[int] = None,
) -> None:
    """Print blank-chip NBU recovery plan (flashes both trigger bin and .sb4) and equivalent blhost commands."""
    port_arg = format_port_arg(port, baudrate)
    gap_len = (recovery_addr - base_addr) - trigger_len
    print("\n================ Blank-Chip NBU Recovery Plan ================")
    print("Mode        : Blank-chip recovery (Flash 0x00000000 erased / no NBU present)")
    print(
        f"ISP payload : {trigger_len + sb4_len} bytes — direct 2-segment write "
        f"(skips {gap_len} B 0xFF gap)"
    )
    print("Address Derivation:")
    if ifr_rec_word is not None and ifr_rec_word not in (0x00000000, 0xFFFFFFFF):
        print(
            f"  IFR[0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X}] (NBU_RECOVERY_IMG_ADDR): "
            f"{format_ifr_addr_derivation(ifr_rec_word)}"
        )
    else:
        word_str = f"0x{ifr_rec_word:08X}" if ifr_rec_word is not None else "unreadable"
        print(
            f"  IFR[0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X}] = {word_str} (unset) -> "
            f"using ROM default recovery address 0x{recovery_addr:08X}"
        )
    if ifr_upd_word is not None:
        print(f"  IFR[0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X}] = 0x{ifr_upd_word:08X}")
    print(
        f"  Seg 1 -> Phys 0x{base_addr:08X} .. 0x{base_addr + trigger_len - 1:08X} "
        f"(FLW 0x{MAIN_APP_FLW_ADDR:08X}) : {trigger_path.name} ({trigger_len} B)"
    )
    print(
        f"  Seg 2 -> Phys 0x{recovery_addr:08X} .. 0x{recovery_addr + sb4_len - 1:08X} "
        f"                  : {sb4_path.name} ({sb4_len} B)"
    )
    print("==============================================================")

    print("\n======== Equivalent blhost Commands (Blank-Chip Recovery) ========")
    print(f"blhost -p {port_arg} get-property 1")
    print(f"blhost -p {port_arg} read-memory 0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X} 4")
    print(f"blhost -p {port_arg} flash-erase-all")
    print(f'blhost -p {port_arg} write-memory 0x{base_addr:08X} "{trigger_path}"')
    print(f'blhost -p {port_arg} write-memory 0x{recovery_addr:08X} "{sb4_path}"')
    print(f"blhost -p {port_arg} reset")
    print("# Note: Exit ISP / power-cycle without SW2 so BootROM installs NBU into flash 0x0.")
    if app_path is not None:
        app_addr_str = f"0x{app_addr:08X}" if app_addr is not None else "<auto-detected FLW_BASE>"
        print("")
        print("# After BootROM installs NBU, re-detect new FLW_BASE and flash the app:")
        print(f"blhost -p {port_arg} get-property 1")
        if app_erase_size is not None:
            print(f"blhost -p {port_arg} flash-erase-region {app_addr_str} 0x{app_erase_size:X}")
        print(f'blhost -p {port_arg} write-memory {app_addr_str} "{app_path}"')
        print(f"blhost -p {port_arg} reset")
    print("==================================================================")


def format_port_arg(port: str, baudrate: int) -> str:
    """Format COM port + baudrate for blhost-style display."""
    return port if baudrate == 57600 else f"{port},{baudrate}"


def log_isp_cmd(verbose: bool, port_arg: str, cmd: str) -> None:
    """Print an eye-catching indented ISP command line when -v/--verbose is enabled."""
    if verbose:
        print(f"    >>> blhost -p {port_arg} {cmd}", flush=True)


def log_isp_resp(verbose: bool, mboot, detail: str = "") -> None:
    """Print an eye-catching indented ISP response line when -v/--verbose is enabled."""
    if verbose:
        if detail:
            print(f"    <<< Response: {mboot.status_string} | {detail}", flush=True)
        else:
            print(f"    <<< Response: {mboot.status_string}", flush=True)


def make_progress_printer(label: str):
    """Create a simple console progress callback for McuBoot transfers."""
    last_percent = -1

    def _callback(transferred: int, total: int) -> None:
        nonlocal last_percent
        if total <= 0:
            return
        percent = int((transferred * 100) / total)
        if percent != last_percent and (percent % 5 == 0 or transferred >= total):
            last_percent = percent
            sys.stdout.write(f"\r[INFO] {label}: {percent:3d}% ({transferred}/{total} bytes)")
            sys.stdout.flush()
            if transferred >= total:
                sys.stdout.write("\n")

    return _callback


def monitor_trigger_uart(
    port: str,
    baudrate: int,
    detect_timeout_seconds: int = DEFAULT_TRIGGER_DETECT_TIMEOUT,
) -> bool:
    """Monitor 115200 UART after ISP reset until nbu-trigger.bin confirms ROM NBU update call."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError:
        print(
            "[WARN] pyserial is not installed; cannot auto-detect trigger UART output.\n"
            "       Press Enter once nbu-trigger.bin has booted (press SW1 / replug USB without SW2 if needed)..."
        )
        input()
        return True

    print(
        f"[INFO] Listening on {port} at {baudrate} bps for nbu-trigger.bin boot log "
        f"(up to {detect_timeout_seconds}s; if no output within 3s, press SW1 or replug USB without SW2)...",
        flush=True,
    )

    def _try_open():
        try:
            return serial.Serial(port=port, baudrate=baudrate, timeout=0.1)
        except Exception:
            return None

    def _drain_lines(buf: bytearray) -> bool:
        matched = False
        while b"\n" in buf:
            raw_line, _, rest = buf.partition(b"\n")
            buf[:] = rest
            text = raw_line.decode("utf-8", errors="replace").rstrip("\r")
            if text:
                print(f"[TARGET] {text}", flush=True)
                if any(marker in text for marker in TRIGGER_CONFIRM_MARKERS):
                    matched = True
        return matched

    ser = _try_open()
    pending = bytearray()
    triggered = False
    detect_deadline = time.monotonic() + detect_timeout_seconds

    try:
        while time.monotonic() < detect_deadline and not triggered:
            if ser is None:
                time.sleep(0.15)
                ser = _try_open()
                continue
            try:
                chunk = ser.read(256)
            except Exception:
                # USB replug causes transient disconnect; close and wait for COM re-enumeration
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                pending.clear()
                time.sleep(0.2)
                continue
            if not chunk:
                continue
            pending.extend(chunk)
            if _drain_lines(pending):
                triggered = True

        if not triggered and pending:
            text = pending.decode("utf-8", errors="replace").rstrip("\r\n")
            pending.clear()
            if text:
                print(f"[TARGET] {text}", flush=True)
                if any(marker in text for marker in TRIGGER_CONFIRM_MARKERS):
                    triggered = True
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    if not triggered:
        print(
            f"[ERROR] No trigger boot log captured on {port} within {detect_timeout_seconds}s.",
            file=sys.stderr,
        )
        return False

    print("[OK] Trigger confirmed on UART!", flush=True)
    return True


def wait_for_isp_ready(
    port: str,
    baudrate: int,
    max_wait_seconds: int,
    verbose: bool = False,
) -> bool:
    """Poll ISP get-property 1 after trigger until BootROM finishes NBU install and returns to ISP."""
    from spsdk.mboot.interfaces.uart import MbootUARTInterface
    from spsdk.mboot.mcuboot import McuBoot
    from spsdk.mboot.properties import PropertyTag, parse_property_value

    port_arg = format_port_arg(port, baudrate)
    start_ts = time.monotonic()
    deadline = start_ts + max_wait_seconds

    # Initial grace period for 50ms UART TX flush + BootROM takeover
    time.sleep(0.8)

    # Silence noisy SPSDK timeout logs during expected ROM-busy polling unless -v is set
    noisy_loggers = [
        logging.getLogger("spsdk.mboot"),
        logging.getLogger("spsdk.utils.interfaces"),
    ]
    prev_levels = [lg.level for lg in noisy_loggers]
    if not verbose:
        for lg in noisy_loggers:
            lg.setLevel(logging.CRITICAL)

    attempt = 0
    try:
        while time.monotonic() < deadline:
            attempt += 1
            elapsed = time.monotonic() - start_ts
            if not verbose:
                sys.stdout.write(
                    f"\r[INFO] Installing NBU (polling ISP get-property 1, attempt {attempt})... "
                    f"{elapsed:4.1f}s / {max_wait_seconds}s "
                )
                sys.stdout.flush()
            else:
                log_isp_cmd(verbose, port_arg, f"get-property 1  # poll #{attempt}")

            try:
                interface = MbootUARTInterface.scan_single(
                    port=port, baudrate=baudrate, timeout=500
                )
                with McuBoot(interface=interface, cmd_exception=False) as mboot:
                    ver_vals = mboot.get_property(PropertyTag.CURRENT_VERSION)
                    if ver_vals:
                        parsed_ver = parse_property_value(PropertyTag.CURRENT_VERSION, ver_vals)
                        total_elapsed = time.monotonic() - start_ts
                        if verbose:
                            log_isp_resp(verbose, mboot, str(parsed_ver))
                            print(
                                f"[OK] NBU install complete! ISP ready in {total_elapsed:.1f}s ({parsed_ver})."
                            )
                        else:
                            sys.stdout.write(
                                f"\r[OK] NBU install complete! ISP ready in {total_elapsed:.1f}s "
                                f"({parsed_ver}).{' ' * 20}\n"
                            )
                            sys.stdout.flush()
                        return True
                    if verbose:
                        log_isp_resp(verbose, mboot)
            except Exception:
                if verbose:
                    print("    <<< Response: (ROM busy / no ISP reply yet)", flush=True)

            time.sleep(0.25)
    finally:
        for lg, lvl in zip(noisy_loggers, prev_levels):
            lg.setLevel(lvl)

    if not verbose:
        sys.stdout.write("\n")
        sys.stdout.flush()
    print(
        f"[WARN] ISP did not respond within {max_wait_seconds}s after trigger. "
        "NBU install may still be completing or board exited ISP."
    )
    return False


def detect_flw_phys_base(mboot, port_arg: str, verbose: bool = False) -> int:
    """Auto-detect active KW43 FLW 0x00800000 physical base via ISP read-memory probe.

    NBU flash [0x0 .. NBU_END-1] is protected in ISP (returns 0x27d8 Memory Range Invalid);
    the first readable 32 KiB-aligned candidate is the active FLW physical base.
    """
    mboot_logger = logging.getLogger("spsdk.mboot.mcuboot")
    prev_level = mboot_logger.level
    mboot_logger.setLevel(logging.CRITICAL)
    try:
        for addr in FLW_BASE_CANDIDATES:
            log_isp_cmd(verbose, port_arg, f"read-memory 0x{addr:08X} 4")
            raw = mboot.read_memory(addr, 4)
            if raw is not None and len(raw) == 4:
                word = struct.unpack("<I", raw)[0]
                log_isp_resp(verbose, mboot, f"0x{word:08X} ({raw.hex(' ')})")
                print(
                    f"[INFO] Auto-detected active FLW physical base: 0x{addr:08X} "
                    f"(NBU region: 0x00000000..0x{addr - 1:08X}, {addr // 1024} KiB)"
                )
                return addr
            log_isp_resp(verbose, mboot)
    finally:
        mboot_logger.setLevel(prev_level)

    candidates_str = ", ".join(f"0x{addr:08X}" for addr in FLW_BASE_CANDIDATES)
    raise RuntimeError(
        f"Could not auto-detect FLW physical base (none of {candidates_str} were readable via ISP). "
        "Specify --base-addr / --app-addr explicitly."
    )


def probe_addr0_blank(mboot, port_arg: str, verbose: bool = False) -> bool:
    """Probe Flash 0x00000000 via ISP to detect a blank chip (no NBU present).

    When a valid NBU exists at 0x0, ISP blocks reads (0x27d8 Memory Range Invalid).
    On a truly blank chip with no NBU, 0x00000000 is readable and erased (0xFFFFFFFF).
    """
    mboot_logger = logging.getLogger("spsdk.mboot.mcuboot")
    prev_level = mboot_logger.level
    mboot_logger.setLevel(logging.CRITICAL)
    try:
        log_isp_cmd(verbose, port_arg, "read-memory 0x00000000 4")
        raw = mboot.read_memory(0x00000000, 4)
        if raw is not None and len(raw) == 4:
            word = struct.unpack("<I", raw)[0]
            log_isp_resp(verbose, mboot, f"0x{word:08X} ({raw.hex(' ')})")
            if word == 0xFFFFFFFF:
                print("[INFO] Flash 0x00000000 = 0xFFFFFFFF -> blank chip detected (no NBU at 0x0).")
                return True
            return False
        log_isp_resp(verbose, mboot)
        return False
    finally:
        mboot_logger.setLevel(prev_level)


def decode_nbu_addr(word: int) -> int:
    """Decode NBU_UPDATE_IMG_ADDR / NBU_RECOVERY_IMG_ADDR: IFR[offset][31:11] * 4096."""
    return ((word >> IFR_NBU_ADDR_SHIFT) & IFR_NBU_ADDR_MASK) * IFR_NBU_ADDR_UNIT


def format_ifr_addr_derivation(word: int) -> str:
    """Return human-readable bitfield derivation for IFR[offset][31:11] * 4096."""
    field = (word >> IFR_NBU_ADDR_SHIFT) & IFR_NBU_ADDR_MASK
    addr = field * IFR_NBU_ADDR_UNIT
    return (
        f"((0x{word:08X} >> {IFR_NBU_ADDR_SHIFT}) & 0x{IFR_NBU_ADDR_MASK:X}) * "
        f"0x{IFR_NBU_ADDR_UNIT:X} = 0x{field:X} * {IFR_NBU_ADDR_UNIT} = 0x{addr:08X}"
    )


def flash_combo_via_isp(
    trigger_path: Path,
    sb4_path: Path,
    output_path: Optional[Path],
    base_addr: Optional[int],
    sb4_addr: Optional[int],
    pad_byte: int,
    port: str,
    baudrate: int,
    timeout_ms: int,
    ifr0_path: Optional[Path],
    skip_ifr0: bool,
    force_ifr0: bool,
    wait_seconds: int,
    monitor_baudrate: int = DEFAULT_MONITOR_BAUDRATE,
    app_path: Optional[Path] = None,
    app_addr: Optional[int] = None,
    app_erase_size: Optional[int] = None,
    dry_run: bool = False,
    verbose: bool = False,
) -> None:
    """Connect to ISP, auto-detect FLW base & NBU_UPDATE_IMG_ADDR, build combo, and optionally flash."""
    from spsdk.mboot.interfaces.uart import MbootUARTInterface
    from spsdk.mboot.mcuboot import McuBoot
    from spsdk.mboot.properties import PropertyTag, parse_property_value

    port_arg = format_port_arg(port, baudrate)
    print(f"[INFO] Connecting to KW43 ISP on {port} (baudrate={baudrate}, timeout={timeout_ms}ms)...")
    interface = MbootUARTInterface.scan_single(port=port, baudrate=baudrate, timeout=timeout_ms)

    with McuBoot(interface=interface, cmd_exception=False) as mboot:
        log_isp_cmd(verbose, port_arg, "get-property 1")
        ver_vals = mboot.get_property(PropertyTag.CURRENT_VERSION)
        if not ver_vals:
            log_isp_resp(verbose, mboot)
            raise RuntimeError(f"ISP get-property 1 failed: {mboot.status_string}")
        parsed_ver = parse_property_value(PropertyTag.CURRENT_VERSION, ver_vals)
        log_isp_resp(verbose, mboot, str(parsed_ver))
        print(f"[INFO] ISP connected. Bootloader version: {parsed_ver}")

        # Auto-check IFR0 if available
        if not skip_ifr0 and ifr0_path is not None and ifr0_path.is_file():
            ifr0_data = ifr0_path.read_bytes()
            rec_off = IFR_NBU_RECOVERY_ADDR_OFFSET & 0xFFFF
            upd_off = IFR_NBU_UPDATE_ADDR_OFFSET & 0xFFFF
            exp_rec = struct.unpack("<I", ifr0_data[rec_off : rec_off + 4])[0]
            exp_upd = struct.unpack("<I", ifr0_data[upd_off : upd_off + 4])[0]

            log_isp_cmd(verbose, port_arg, f"read-memory 0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X} 4")
            raw_rec = mboot.read_memory(IFR_NBU_RECOVERY_ADDR_OFFSET, 4)
            cur_rec = struct.unpack("<I", raw_rec)[0] if raw_rec and len(raw_rec) == 4 else 0
            log_isp_resp(
                verbose,
                mboot,
                f"0x{cur_rec:08X} ({raw_rec.hex(' ')})" if raw_rec and len(raw_rec) == 4 else "",
            )

            log_isp_cmd(verbose, port_arg, f"read-memory 0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X} 4")
            raw_upd = mboot.read_memory(IFR_NBU_UPDATE_ADDR_OFFSET, 4)
            cur_upd = struct.unpack("<I", raw_upd)[0] if raw_upd and len(raw_upd) == 4 else 0
            log_isp_resp(
                verbose,
                mboot,
                f"0x{cur_upd:08X} ({raw_upd.hex(' ')})" if raw_upd and len(raw_upd) == 4 else "",
            )

            if not force_ifr0 and cur_rec == exp_rec and cur_upd == exp_upd:
                print("[INFO] IFR0 already configured; skipping IFR0 write.")
            elif dry_run:
                print(
                    f"[INFO] Dry-run: IFR0 differs from {ifr0_path.name}; "
                    "skipping IFR0 erase/write (read-only ISP probe)."
                )
            else:
                print(f"[INFO] Programming IFR0 ({ifr0_path.name}) to 0x{IFR0_LOC_ADDR:08X}...")
                log_isp_cmd(
                    verbose,
                    port_arg,
                    f"flash-erase-region 0x{IFR0_LOC_ADDR:08X} 0x{IFR0_LOC_ERASE_SIZE:X}",
                )
                ok = mboot.flash_erase_region(IFR0_LOC_ADDR, IFR0_LOC_ERASE_SIZE)
                log_isp_resp(verbose, mboot)
                if not ok:
                    raise RuntimeError(f"IFR0 erase failed: {mboot.status_string}")

                log_isp_cmd(verbose, port_arg, f'write-memory 0x{IFR0_LOC_ADDR:08X} "{ifr0_path}"')
                ok = mboot.write_memory(
                    IFR0_LOC_ADDR, ifr0_data, progress_callback=make_progress_printer("Write IFR0")
                )
                log_isp_resp(verbose, mboot, f"{len(ifr0_data)} bytes")
                if not ok:
                    raise RuntimeError(f"IFR0 write failed: {mboot.status_string}")
                print("[OK] IFR0 programmed.")

        # Read CMPA IFR[0x01000330] (NBU_RECOVERY_IMG_ADDR) and IFR[0x01000334] (NBU_UPDATE_IMG_ADDR)
        rec_word: Optional[int] = None
        log_isp_cmd(verbose, port_arg, f"read-memory 0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X} 4")
        raw_rec_post = mboot.read_memory(IFR_NBU_RECOVERY_ADDR_OFFSET, 4)
        if raw_rec_post and len(raw_rec_post) == 4:
            rec_word = struct.unpack("<I", raw_rec_post)[0]
            log_isp_resp(verbose, mboot, f"0x{rec_word:08X} ({raw_rec_post.hex(' ')})")
        else:
            log_isp_resp(verbose, mboot)

        upd_word: Optional[int] = None
        log_isp_cmd(verbose, port_arg, f"read-memory 0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X} 4")
        raw_upd_post = mboot.read_memory(IFR_NBU_UPDATE_ADDR_OFFSET, 4)
        if not raw_upd_post or len(raw_upd_post) != 4:
            log_isp_resp(verbose, mboot)
            if sb4_addr is None:
                raise RuntimeError(
                    f"Failed to read CMPA IFR[0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X}]: {mboot.status_string}"
                )
            decoded_upd_addr = 0
        else:
            upd_word = struct.unpack("<I", raw_upd_post)[0]
            decoded_upd_addr = decode_nbu_addr(upd_word)
            log_isp_resp(verbose, mboot, f"0x{upd_word:08X} ({raw_upd_post.hex(' ')})")

        # Detect blank chip (Flash 0x00000000 erased / no NBU present)
        is_blank_recovery = probe_addr0_blank(mboot, port_arg=port_arg, verbose=verbose)

        if is_blank_recovery:
            if sb4_addr is not None:
                effective_sb4_addr = sb4_addr
                print(f"[INFO] Using explicit --sb4-addr = 0x{effective_sb4_addr:08X}")
            elif rec_word not in (None, 0x00000000, 0xFFFFFFFF) and decode_nbu_addr(rec_word) != 0:
                effective_sb4_addr = decode_nbu_addr(rec_word)
                print(
                    f"[INFO] Using CMPA IFR[0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X}] "
                    f"NBU_RECOVERY_IMG_ADDR = 0x{effective_sb4_addr:08X}"
                )
            else:
                effective_sb4_addr = DEFAULT_SB4_PHYS_ADDR
                print(
                    f"[INFO] Blank-chip recovery with unset IFR[0x{IFR_NBU_RECOVERY_ADDR_OFFSET:08X}] "
                    f"-> using ROM default recovery address 0x{effective_sb4_addr:08X} (no IFR0 file required)."
                )

            effective_base_addr = (
                base_addr
                if base_addr is not None
                else detect_flw_phys_base(mboot, port_arg=port_arg, verbose=verbose)
            )
            trigger_data, sb4_data, gap_len = load_trigger_and_sb4(
                trigger_path=trigger_path,
                sb4_path=sb4_path,
                base_addr=effective_base_addr,
                sb4_addr=effective_sb4_addr,
            )

            print_blank_recovery_summary(
                trigger_path=trigger_path,
                trigger_len=len(trigger_data),
                base_addr=effective_base_addr,
                sb4_path=sb4_path,
                sb4_len=len(sb4_data),
                recovery_addr=effective_sb4_addr,
                port=port,
                baudrate=baudrate,
                app_path=app_path,
                app_addr=app_addr,
                app_erase_size=app_erase_size,
                ifr_rec_word=rec_word,
                ifr_upd_word=upd_word,
            )

            if dry_run:
                print(
                    "[INFO] --dry-run enabled: live ISP probe complete (blank-chip recovery path); "
                    "skipping flash erase/write/reset."
                )
                return

            print("[INFO] Running flash-erase-all...")
            log_isp_cmd(verbose, port_arg, "flash-erase-all")
            ok = mboot.flash_erase_all()
            log_isp_resp(verbose, mboot)
            if not ok:
                raise RuntimeError(f"flash-erase-all failed: {mboot.status_string}")
            print("[OK] flash-erase-all succeeded.")

            print(
                f"[INFO] Writing trigger ({trigger_path.name}, {len(trigger_data)} bytes) "
                f"to 0x{effective_base_addr:08X}..."
            )
            log_isp_cmd(verbose, port_arg, f'write-memory 0x{effective_base_addr:08X} "{trigger_path}"')
            ok = mboot.write_memory(
                address=effective_base_addr,
                data=trigger_data,
                progress_callback=make_progress_printer("Write Trigger"),
            )
            log_isp_resp(verbose, mboot, f"{len(trigger_data)} bytes")
            if not ok:
                raise RuntimeError(f"trigger write-memory failed: {mboot.status_string}")
            print("[OK] Trigger image written successfully.")

            print(
                f"[INFO] Writing NBU SB4 ({sb4_path.name}, {len(sb4_data)} bytes) "
                f"to recovery address 0x{effective_sb4_addr:08X} (skipping {gap_len} B 0xFF gap)..."
            )
            log_isp_cmd(verbose, port_arg, f'write-memory 0x{effective_sb4_addr:08X} "{sb4_path}"')
            ok = mboot.write_memory(
                address=effective_sb4_addr,
                data=sb4_data,
                progress_callback=make_progress_printer("Write NBU SB4"),
            )
            log_isp_resp(verbose, mboot, f"{len(sb4_data)} bytes")
            if not ok:
                raise RuntimeError(f"sb4 write-memory failed: {mboot.status_string}")
            print("[OK] NBU SB4 written to recovery address successfully.")

            print("[INFO] Sending ISP reset command (BootROM will auto-install NBU into flash 0x0)...")
            log_isp_cmd(verbose, port_arg, "reset")
            ok = mboot.reset(reopen=False)
            log_isp_resp(verbose, mboot)
            if not ok:
                raise RuntimeError(f"reset failed: {mboot.status_string}")
        else:
            # Non-blank path: resolve NBU_UPDATE_IMG_ADDR dynamically from CMPA IFR[0x01000334]
            if sb4_addr is None:
                effective_sb4_addr = decoded_upd_addr
                if upd_word in (None, 0x00000000, 0xFFFFFFFF) or effective_sb4_addr == 0:
                    if dry_run and ifr0_path is not None and ifr0_path.is_file():
                        ifr0_data = ifr0_path.read_bytes()
                        upd_off = IFR_NBU_UPDATE_ADDR_OFFSET & 0xFFFF
                        exp_upd_word = struct.unpack("<I", ifr0_data[upd_off : upd_off + 4])[0]
                        upd_word = exp_upd_word
                        effective_sb4_addr = decode_nbu_addr(exp_upd_word)
                        print(
                            f"[WARN] Board IFR[0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X}] is unset; "
                            f"using target NBU_UPDATE_IMG_ADDR=0x{effective_sb4_addr:08X} from {ifr0_path.name}."
                        )
                    else:
                        raise RuntimeError(
                            f"CMPA IFR[0x{IFR_NBU_UPDATE_ADDR_OFFSET:08X}]=0x{(upd_word or 0):08X} is unset "
                            "while Flash 0x0 is non-blank (existing NBU present). "
                            "Provide kw43IFR0LOCAnchor.bin via --ifr0 or pass --sb4-addr 0x80000 explicitly."
                        )
            else:
                effective_sb4_addr = sb4_addr
                print(f"[INFO] Using explicit --sb4-addr = 0x{effective_sb4_addr:08X}")

            effective_base_addr = (
                base_addr
                if base_addr is not None
                else detect_flw_phys_base(mboot, port_arg=port_arg, verbose=verbose)
            )
            trigger_data, sb4_data, gap_len = load_trigger_and_sb4(
                trigger_path=trigger_path,
                sb4_path=sb4_path,
                base_addr=effective_base_addr,
                sb4_addr=effective_sb4_addr,
            )
            if output_path is not None:
                combo_data, _, _, _ = build_combo_binary(
                    trigger_path=trigger_path,
                    sb4_path=sb4_path,
                    base_addr=effective_base_addr,
                    sb4_addr=effective_sb4_addr,
                    pad_byte=pad_byte,
                )
                output_path.parent.mkdir(parents=True, exist_ok=True)
                output_path.write_bytes(combo_data)

            print_summary_and_commands(
                output_path=output_path,
                trigger_path=trigger_path,
                sb4_path=sb4_path,
                base_addr=effective_base_addr,
                sb4_addr=effective_sb4_addr,
                pad_byte=pad_byte,
                trigger_len=len(trigger_data),
                pad_len=gap_len,
                sb4_len=len(sb4_data),
                port=port,
                baudrate=baudrate,
                app_path=app_path,
                app_addr=app_addr if app_addr is not None else effective_base_addr,
                app_erase_size=app_erase_size,
                ifr_rec_word=rec_word,
                ifr_upd_word=upd_word,
            )

            if dry_run:
                print(
                    "[INFO] --dry-run enabled: live ISP probe complete; "
                    "skipping flash erase/write/reset."
                )
                return

            print("[INFO] Running flash-erase-all...")
            log_isp_cmd(verbose, port_arg, "flash-erase-all")
            ok = mboot.flash_erase_all()
            log_isp_resp(verbose, mboot)
            if not ok:
                raise RuntimeError(f"flash-erase-all failed: {mboot.status_string}")
            print("[OK] flash-erase-all succeeded.")

            print(
                f"[INFO] Writing trigger ({trigger_path.name}, {len(trigger_data)} bytes) "
                f"to 0x{effective_base_addr:08X}..."
            )
            log_isp_cmd(verbose, port_arg, f'write-memory 0x{effective_base_addr:08X} "{trigger_path}"')
            ok = mboot.write_memory(
                address=effective_base_addr,
                data=trigger_data,
                progress_callback=make_progress_printer("Write Trigger"),
            )
            log_isp_resp(verbose, mboot, f"{len(trigger_data)} bytes")
            if not ok:
                raise RuntimeError(f"trigger write-memory failed: {mboot.status_string}")
            print("[OK] Trigger image written successfully.")

            print(
                f"[INFO] Writing NBU SB4 ({sb4_path.name}, {len(sb4_data)} bytes) "
                f"to 0x{effective_sb4_addr:08X} (skipping {gap_len} B 0xFF gap)..."
            )
            log_isp_cmd(verbose, port_arg, f'write-memory 0x{effective_sb4_addr:08X} "{sb4_path}"')
            ok = mboot.write_memory(
                address=effective_sb4_addr,
                data=sb4_data,
                progress_callback=make_progress_printer("Write NBU SB4"),
            )
            log_isp_resp(verbose, mboot, f"{len(sb4_data)} bytes")
            if not ok:
                raise RuntimeError(f"sb4 write-memory failed: {mboot.status_string}")
            print("[OK] NBU SB4 image written successfully.")

            print("[INFO] Sending ISP reset command...")
            log_isp_cmd(verbose, port_arg, "reset")
            ok = mboot.reset(reopen=False)
            log_isp_resp(verbose, mboot)
            if not ok:
                raise RuntimeError(f"reset failed: {mboot.status_string}")

    if wait_seconds > 0:
        if is_blank_recovery:
            print(
                "[INFO] Blank-chip recovery triggered; polling ISP while BootROM installs NBU into flash 0x0 "
                "(if ISP does not reply, press SW1 or power-cycle without SW2)..."
            )
        else:
            triggered = monitor_trigger_uart(
                port=port,
                baudrate=monitor_baudrate,
            )
            if not triggered:
                raise RuntimeError(
                    "Did not observe trigger binary boot on UART; aborting before --app erase "
                    "so the staged .sb4 is not wiped."
                )
        wait_for_isp_ready(
            port=port,
            baudrate=baudrate,
            max_wait_seconds=wait_seconds,
            verbose=verbose,
        )


def flash_app_via_isp(
    app_path: Path,
    app_data: bytes,
    app_addr: Optional[int],
    port: str,
    baudrate: int,
    timeout_ms: int,
    verbose: bool = False,
) -> None:
    """Reconnect directly to ISP after NBU install, auto-detect new FLW base, then erase + write app + reset."""
    from spsdk.mboot.interfaces.uart import MbootUARTInterface
    from spsdk.mboot.mcuboot import McuBoot
    from spsdk.mboot.properties import PropertyTag, parse_property_value

    port_arg = format_port_arg(port, baudrate)
    app_erase_size = align_up(len(app_data), FLASH_SECTOR_SIZE)
    fallback_addr_str = f"0x{app_addr:08X}" if app_addr is not None else "<FLW_BASE: 0x00048000 or 0x00058000>"

    def _print_manual_app_recovery() -> None:
        print(
            "\n[ACTION] Could not reach KW43 ISP automatically to flash the application.\n"
            "         Please manually enter ISP mode (hold SW2 + replug USB, then release SW2),\n"
            "         and flash the application manually with:\n"
            f"           blhost -p {port_arg} get-property 1\n"
            f"           blhost -p {port_arg} flash-erase-region {fallback_addr_str} 0x{app_erase_size:X}\n"
            f'           blhost -p {port_arg} write-memory {fallback_addr_str} "{app_path}"\n'
            f"           blhost -p {port_arg} reset",
            file=sys.stderr,
        )
        if app_path.suffix.lower() == ".elf":
            print(
                "         (Note: blhost write-memory requires a raw FLW .bin rather than .elf; "
                "or flash the .elf directly in IDE / re-run kw43_nbu_flash.py.)",
                file=sys.stderr,
            )

    print(
        f"\n[INFO] Reconnecting directly to KW43 ISP on {port} "
        f"(baudrate={baudrate}, timeout={timeout_ms}ms)..."
    )
    try:
        interface = MbootUARTInterface.scan_single(port=port, baudrate=baudrate, timeout=timeout_ms)
    except Exception as exc:
        _print_manual_app_recovery()
        raise RuntimeError(f"ISP reconnect failed before app flash: {exc}") from exc

    with McuBoot(interface=interface, cmd_exception=False) as mboot:
        log_isp_cmd(verbose, port_arg, "get-property 1")
        ver_vals = mboot.get_property(PropertyTag.CURRENT_VERSION)
        if not ver_vals:
            log_isp_resp(verbose, mboot)
            _print_manual_app_recovery()
            raise RuntimeError(f"ISP get-property 1 failed: {mboot.status_string}")
        parsed_ver = parse_property_value(PropertyTag.CURRENT_VERSION, ver_vals)
        log_isp_resp(verbose, mboot, str(parsed_ver))
        print(f"[INFO] ISP reconnected. Bootloader version: {parsed_ver}")

        effective_app_addr = (
            app_addr
            if app_addr is not None
            else detect_flw_phys_base(mboot, port_arg=port_arg, verbose=verbose)
        )
        print(
            f"[INFO] Erasing app region 0x{effective_app_addr:08X} "
            f"(length=0x{app_erase_size:X}, preserving NBU 0x0..0x{effective_app_addr - 1:X})..."
        )
        log_isp_cmd(
            verbose,
            port_arg,
            f"flash-erase-region 0x{effective_app_addr:08X} 0x{app_erase_size:X}",
        )
        ok = mboot.flash_erase_region(address=effective_app_addr, length=app_erase_size)
        log_isp_resp(verbose, mboot)
        if not ok:
            raise RuntimeError(f"app flash-erase-region failed: {mboot.status_string}")
        print("[OK] App region erased.")

        print(
            f"[INFO] Writing application ({app_path.name}, {len(app_data)} bytes) "
            f"to 0x{effective_app_addr:08X}..."
        )
        log_isp_cmd(verbose, port_arg, f'write-memory 0x{effective_app_addr:08X} "{app_path}"')
        ok = mboot.write_memory(
            address=effective_app_addr,
            data=app_data,
            progress_callback=make_progress_printer("Write App"),
        )
        log_isp_resp(verbose, mboot, f"{len(app_data)} bytes")
        if not ok:
            raise RuntimeError(f"app write-memory failed: {mboot.status_string}")
        print("[OK] Application written successfully.")

        print("[INFO] Sending ISP reset command...")
        log_isp_cmd(verbose, port_arg, "reset")
        ok = mboot.reset(reopen=False)
        log_isp_resp(verbose, mboot)
        if not ok:
            raise RuntimeError(f"reset failed: {mboot.status_string}")

    print("[OK] Application flashed and ISP reset sent!")
    print("[TIP] If the app does not auto-boot, press SW1 (Reset) or replug USB (without SW2).")


def build_parser() -> argparse.ArgumentParser:
    """Build CLI argument parser."""
    parser = argparse.ArgumentParser(
        description="Merge nbu-trigger.bin + NBU .sb4 into one flashable combo .bin and flash via ISP (or --dry-run)."
    )
    parser.add_argument(
        "--trigger",
        type=Path,
        default=DEFAULT_TRIGGER_BIN,
        help=f"Trigger binary placed at --base-addr. Default: {DEFAULT_TRIGGER_BIN.name}",
    )
    parser.add_argument(
        "-f",
        "--sb4",
        type=Path,
        default=DEFAULT_SB4_FILE,
        help=f"NBU .sb4 image placed at --sb4-addr. Default: {DEFAULT_SB4_FILE.name}",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=None,
        help=(
            "Optional: export a padded single combo .bin to this path "
            "(default: none; ISP writes trigger and .sb4 directly without 0xFF padding)."
        ),
    )
    parser.add_argument(
        "--base-addr",
        type=parse_int_auto,
        default=None,
        help=(
            "Physical flash base address for trigger binary. "
            "Default: auto-detect via live ISP probe (e.g. 0x00048000 / 0x00058000)."
        ),
    )
    parser.add_argument(
        "--sb4-addr",
        type=parse_int_auto,
        default=None,
        help=(
            "Physical flash start address for .sb4 image. "
            "Default: auto-decode NBU_UPDATE_IMG_ADDR from live ISP IFR[0x01000334]."
        ),
    )
    parser.add_argument(
        "--pad-byte",
        type=parse_int_auto,
        default=DEFAULT_PAD_BYTE,
        help=f"Padding byte between trigger and .sb4. Default: 0x{DEFAULT_PAD_BYTE:02X}",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help=(
            "Probe live ISP read-only for true FLW base & IFR[0x01000334] NBU_UPDATE_IMG_ADDR, "
            "build exact combo .bin, and stop without erasing/writing/resetting "
            "(runs offline if both --base-addr and --sb4-addr are explicitly given)."
        ),
    )
    parser.add_argument(
        "-p",
        "--port",
        default="COM15",
        help="ISP COM port (e.g. COM15 or COM15,460800) for ISP flashing and blhost examples. Default: COM15",
    )
    parser.add_argument(
        "-b",
        "--baudrate",
        type=int,
        default=None,
        help=f"ISP UART baudrate. Default: {DEFAULT_ISP_BAUDRATE}",
    )
    parser.add_argument(
        "-t",
        "--timeout",
        type=int,
        default=DEFAULT_TIMEOUT_MS,
        help=f"ISP UART timeout in milliseconds. Default: {DEFAULT_TIMEOUT_MS}",
    )
    parser.add_argument(
        "--ifr0",
        type=Path,
        default=DEFAULT_IFR0_FILE,
        help=f"IFR0 binary for ISP auto-check. Default: {DEFAULT_IFR0_FILE.name}",
    )
    parser.add_argument(
        "--skip-ifr0",
        action="store_true",
        help="Skip IFR0 check/programming in ISP flash mode.",
    )
    parser.add_argument(
        "--force-ifr0",
        action="store_true",
        help="Force erase+rewrite IFR0 in ISP flash mode.",
    )
    parser.add_argument(
        "--wait-seconds",
        type=int,
        default=DEFAULT_ROM_WAIT_SECONDS,
        help=(
            "Max seconds to poll ISP get-property 1 after trigger while BootROM installs NBU. "
            f"Default: {DEFAULT_ROM_WAIT_SECONDS}"
        ),
    )
    parser.add_argument(
        "--monitor-baudrate",
        type=int,
        default=DEFAULT_MONITOR_BAUDRATE,
        help=f"Target UART baudrate for trigger log monitoring after reset. Default: {DEFAULT_MONITOR_BAUDRATE}",
    )
    parser.add_argument(
        "--app",
        type=Path,
        default=None,
        help=(
            "Optional main-core application (.elf or raw .bin) to flash after NBU install. "
            "When .elf is given, FLW segments (0x00800000..) are extracted automatically in memory. "
            "Automatically reconnects to ISP after NBU install and runs flash-erase-region + write-memory + reset."
        ),
    )
    parser.add_argument(
        "--app-addr",
        type=parse_int_auto,
        default=None,
        help=(
            "Physical flash start address for --app binary. "
            "Default: auto-detect after NBU install in ISP flash mode."
        ),
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Print every executed ISP command (blhost equivalent) and its response during runtime.",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    try:
        port, baudrate = resolve_port_and_baudrate(args.port, args.baudrate)
        output_path = args.output

        app_data: Optional[bytes] = None
        effective_app_path: Optional[Path] = None
        if args.app is not None:
            app_data, effective_app_path = validate_app_binary(args.app)
        app_erase_size = (
            align_up(len(app_data), FLASH_SECTOR_SIZE) if app_data is not None else None
        )

        offline_dry_run = (
            args.dry_run and args.base_addr is not None and args.sb4_addr is not None
        )
        if not offline_dry_run:
            flash_combo_via_isp(
                trigger_path=args.trigger,
                sb4_path=args.sb4,
                output_path=output_path,
                base_addr=args.base_addr,
                sb4_addr=args.sb4_addr,
                pad_byte=args.pad_byte,
                port=port,
                baudrate=baudrate,
                timeout_ms=args.timeout,
                ifr0_path=args.ifr0,
                skip_ifr0=args.skip_ifr0,
                force_ifr0=args.force_ifr0,
                wait_seconds=args.wait_seconds,
                monitor_baudrate=args.monitor_baudrate,
                app_path=effective_app_path,
                app_addr=args.app_addr,
                app_erase_size=app_erase_size,
                dry_run=args.dry_run,
                verbose=args.verbose,
            )
            if not args.dry_run and effective_app_path is not None:
                assert app_data is not None
                flash_app_via_isp(
                    app_path=effective_app_path,
                    app_data=app_data,
                    app_addr=args.app_addr,
                    port=port,
                    baudrate=baudrate,
                    timeout_ms=args.timeout,
                    verbose=args.verbose,
                )
        else:
            effective_base_addr = args.base_addr
            effective_sb4_addr = args.sb4_addr
            effective_app_addr = (
                args.app_addr if args.app_addr is not None else effective_base_addr
            )
            trigger_data, sb4_data, gap_len = load_trigger_and_sb4(
                trigger_path=args.trigger,
                sb4_path=args.sb4,
                base_addr=effective_base_addr,
                sb4_addr=effective_sb4_addr,
            )
            if output_path is not None:
                combo_data, _, _, _ = build_combo_binary(
                    trigger_path=args.trigger,
                    sb4_path=args.sb4,
                    base_addr=effective_base_addr,
                    sb4_addr=effective_sb4_addr,
                    pad_byte=args.pad_byte,
                )
                output_path.parent.mkdir(parents=True, exist_ok=True)
                output_path.write_bytes(combo_data)

            print_summary_and_commands(
                output_path=output_path,
                trigger_path=args.trigger,
                sb4_path=args.sb4,
                base_addr=effective_base_addr,
                sb4_addr=effective_sb4_addr,
                pad_byte=args.pad_byte,
                trigger_len=len(trigger_data),
                pad_len=gap_len,
                sb4_len=len(sb4_data),
                port=port,
                baudrate=baudrate,
                app_path=effective_app_path,
                app_addr=effective_app_addr,
                app_erase_size=app_erase_size,
            )
        return 0
    except KeyboardInterrupt:
        print("\n[ABORT] Interrupted by user.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
