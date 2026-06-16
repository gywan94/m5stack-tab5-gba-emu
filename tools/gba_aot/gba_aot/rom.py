"""
GBA ROM parsing.

Layout (from the cartridge header at ROM offset 0x000):
  0x000  Entry point (B <entry> or load stub, ARM mode)
  0x004..0x09F  Nintendo logo + header data
  0x400..0x4FF  Cart header (title, code, maker, etc.)

Memory map (after reset):
  0x00000000  BIOS        (4 KB, mapped out after first instruction)
  0x02000000  IWRAM       (32 KB)
  0x03000000  EWRAM       (256 KB)
  0x04000000  IO regs
  0x05000000  Palette
  0x06000000  VRAM
  0x07000000  OAM
  0x08000000  ROM (mirror of 0x00000000..)
  0x0E000000  ROM mirror (last 32 MB mapped)

We treat the BIOS as HLE: see bios_hle.py.
"""
from dataclasses import dataclass, field
from typing import Optional


# Cart-header offsets (0x400..0x4FF in ROM, 0x08000400 in memory)
# All multi-byte values are little-endian on the GBA.
CART_LOGO_OFFSET = 0x04
CART_LOGO_SIZE = 156
CART_TITLE_OFFSET = 0xA0
CART_TITLE_LEN = 12
CART_CODE_OFFSET = 0xAC
CART_MAKER_OFFSET = 0xB0
CART_UNIT_CODE = 0xD3     # 0x00 = GBA
CART_DEVICE = 0xD4        # 0x00 = normal
CART_VERSION = 0xBC

# IRQ vector offsets in ROM (each 4 bytes, ARM B-instruction)
IRQ_RESET = 0x00
IRQ_UNDEF  = 0x04
IRQ_SWI    = 0x08
IRQ_PREF   = 0x0C
IRQ_ABORT  = 0x10
IRQ_RESV   = 0x14
IRQ_IRQ    = 0x18
IRQ_VECTOR_END = 0x20


@dataclass
class CartHeader:
    title: str
    code: str          # 4-letter game code (e.g. "AGBE")
    maker: str         # 2-letter maker code
    version: int
    unit_code: int
    has_nintendo_logo: bool


@dataclass
class IrqVectors:
    reset: int        # raw 4-byte value at ROM[0x00]
    undef: int
    swi: int
    prefetch_abort: int
    data_abort: int
    reserved: int
    irq: int


@dataclass
class Rom:
    path: str
    data: bytes                       # raw ROM bytes
    entry_pc: int                     # 0x08000000 | (raw value at offset 0)
    cart: CartHeader
    vectors: IrqVectors

    @property
    def size(self) -> int:
        return len(self.data)

    def read32(self, rom_offset: int) -> int:
        """Read a 32-bit little-endian word at a given ROM file offset."""
        if rom_offset + 4 > self.size:
            raise ValueError(f"ROM read out of range: 0x{rom_offset:x}")
        return int.from_bytes(self.data[rom_offset:rom_offset + 4], "little")

    def read16(self, rom_offset: int) -> int:
        return int.from_bytes(self.data[rom_offset:rom_offset + 2], "little")

    def read8(self, rom_offset: int) -> int:
        return self.data[rom_offset]


# The 156-byte Nintendo logo that GBA verifies at boot. If it's wrong, the
# real hardware locks up. We just check presence so we can warn.
GBA_NINTENDO_LOGO = bytes([
    0x24, 0xFF, 0xAE, 0x51, 0x69, 0x9A, 0xA2, 0x21, 0x3D, 0x84, 0x82, 0x0A,
    0x84, 0xE4, 0x09, 0xAD, 0x11, 0x24, 0x8B, 0x98, 0xC0, 0x81, 0x7F, 0x21,
    0xA3, 0x52, 0xBE, 0x19, 0x93, 0x09, 0xCE, 0x20, 0x10, 0x46, 0x4B, 0x4A,
    0xF8, 0x27, 0x31, 0xEC, 0x58, 0xC7, 0xE8, 0x33, 0x82, 0xE3, 0xCE, 0xBF,
    0x85, 0xF4, 0xAD, 0xFB, 0x29, 0x01, 0x00, 0x21, 0xB4, 0x2F, 0x84, 0x9C,
    0x6E, 0x11, 0x56, 0xB4, 0xC8, 0x5A, 0xC0, 0x14, 0x4E, 0x0F, 0xC2, 0x2A,
    0x9C, 0xB5, 0x79, 0x68, 0xDC, 0x77, 0x06, 0xC9, 0x2D, 0x47, 0x7E, 0xA3,
    0xBF, 0x1D, 0x80, 0xD7, 0xDF, 0x92, 0x19, 0x86, 0x91, 0x88, 0x4B, 0x40,
    0xA7, 0xE1, 0xC5, 0x35, 0x84, 0xE0, 0xC1, 0xC0, 0xAD, 0xA6, 0xC0, 0xC9,
    0xC4, 0x95, 0x80, 0x67, 0x4A, 0x24, 0xEB, 0x49, 0x39, 0xE6, 0xC2, 0xA1,
    0xC2, 0xAB, 0x22, 0x18, 0x9F, 0x8F, 0xAD, 0x22, 0xA9, 0x88, 0x7E, 0x8E,
    0x8D, 0x32, 0x88, 0xFE, 0x32, 0xC6, 0x0D, 0xC0, 0xA9, 0x11, 0x28, 0x73,
    0x06, 0xD3, 0x07, 0x4B, 0x18, 0x90, 0x6A, 0x6B, 0x9B, 0x6F, 0x9F, 0xAA,
    0x5F, 0xA9, 0xC0, 0xF0, 0x8D, 0x5C, 0xC8, 0xAA, 0xB9, 0x86, 0xF7, 0x00,
])


def parse_rom(path: str) -> Rom:
    with open(path, "rb") as f:
        data = f.read()

    if len(data) < 0xC0:
        raise ValueError(f"ROM too small ({len(data)} bytes)")

    # Entry point: ROM[0] is the first instruction executed at reset. On
    # GBA it is always `B <main>` (an ARM B/BL, cond=AL, bits 27..25=101).
    # We decode the 24-bit signed PC-relative offset and apply the ARM
    # pipeline offset of +8 to get the real entry guest PC.
    raw_entry_word = int.from_bytes(data[0:4], "little")
    # Sanity check: the reset vector must look like B / BL (bits 27..25 = 101).
    if (raw_entry_word & 0x0E000000) == 0x0A000000:
        imm24 = raw_entry_word & 0x00FFFFFF
        # Sign-extend the 24-bit immediate
        if imm24 & (1 << 23):
            offset = imm24 - (1 << 24)
        else:
            offset = imm24
        entry_pc = (0x08000000 + 8 + offset * 4) & 0xFFFFFFFF
    else:
        # Fallback: some bootloaders store an absolute 0x08xxxxxxx address
        # in ROM[0]; treat that as the entry directly.
        if (raw_entry_word & 0xFF000000) == 0x08000000:
            entry_pc = raw_entry_word
        else:
            # Last resort: start decoding from ROM offset 0.
            entry_pc = 0x08000000

    cart = CartHeader(
        title=data[CART_TITLE_OFFSET:CART_TITLE_OFFSET + CART_TITLE_LEN]
              .rstrip(b"\x00").decode("ascii", errors="replace"),
        code=data[CART_CODE_OFFSET:CART_CODE_OFFSET + 4].decode("ascii", errors="replace"),
        maker=data[CART_MAKER_OFFSET:CART_MAKER_OFFSET + 2].decode("ascii", errors="replace"),
        version=data[CART_VERSION],
        unit_code=data[CART_UNIT_CODE],
        has_nintendo_logo=(data[CART_LOGO_OFFSET:CART_LOGO_OFFSET + CART_LOGO_SIZE]
                           == GBA_NINTENDO_LOGO),
    )

    vectors = IrqVectors(
        reset=int.from_bytes(data[0x00:0x04], "little"),
        undef=int.from_bytes(data[0x04:0x08], "little"),
        swi=int.from_bytes(data[0x08:0x0C], "little"),
        prefetch_abort=int.from_bytes(data[0x0C:0x10], "little"),
        data_abort=int.from_bytes(data[0x10:0x14], "little"),
        reserved=int.from_bytes(data[0x14:0x18], "little"),
        irq=int.from_bytes(data[0x18:0x1C], "little"),
    )

    return Rom(
        path=path,
        data=data,
        entry_pc=entry_pc,
        cart=cart,
        vectors=vectors,
    )


def rom_offset_to_pc(offset: int) -> int:
    """ROM file offset → guest PC. The cart region is 0x08000000..0x0E000000."""
    return 0x08000000 | (offset & 0x01FFFFFF)


def pc_to_rom_offset(pc: int) -> int:
    """Inverse of rom_offset_to_pc. Assumes pc is in the cart region."""
    return pc & 0x01FFFFFF


def in_cart(pc: int) -> bool:
    return 0x08000000 <= pc < 0x0E000000


def in_iwram(pc: int) -> bool:
    return 0x03000000 <= pc < 0x03008000


def in_ewram(pc: int) -> bool:
    return 0x02000000 <= pc < 0x02040000


def in_bios(pc: int) -> bool:
    return pc < 0x00004000
