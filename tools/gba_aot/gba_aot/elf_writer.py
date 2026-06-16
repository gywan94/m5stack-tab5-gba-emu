"""
ELF32 writer for RISC-V — emits a fully linked ELF32 LSB binary.

We bypass `riscv32-elf-as` / `-ld` and write the ELF directly. This means:
  - No external toolchain dependency at AOT time
  - Total control over section layout and symtab
  - Trade-off: we implement relocations ourselves (only the ones we emit)

Limitations (first cut):
  - No DWARF / debug info
  - Limited relocation kinds (we use absolute 32-bit only)
  - Single PT_LOAD segment
  - Static linking only (no shared libs)
"""
from __future__ import annotations
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ELF constants
ELFCLASS32 = 1
ELFDATA2LSB = 1   # little-endian
EV_CURRENT = 1
ET_EXEC = 2
EM_RISCV = 243

# Program header types
PT_LOAD = 1
PT_GNU_STACK = 0x6474e551

# Section header types
SHT_NULL = 0
SHT_PROGBITS = 1
SHT_SYMTAB = 2
SHT_STRTAB = 3
SHT_NOBITS = 8

# Section header flags
SHF_WRITE = 0x1
SHF_ALLOC = 0x2
SHF_EXECINSTR = 0x4

@dataclass
class Section:
    name: str
    type_: int
    flags: int
    data: bytearray = field(default_factory=bytearray)
    addr: int = 0
    alignment: int = 4
    symtab: Optional["SymTab"] = None    # only for .symtab
    link: int = 0                        # section index this links to
    info: int = 0                        # extra info (depends on type)


@dataclass
class Symbol:
    name: str
    value: int        # in-section offset (or absolute address after layout)
    size: int = 0
    bind: int = 1     # STB_GLOBAL = 1, STB_LOCAL = 0
    type_: int = 2    # STT_FUNC = 2, STT_OBJECT = 1, STT_NOTYPE = 0
    section_index: int = 0xFFF1  # SHN_ABS / SHN_UNDEF / actual index


class SymTab:
    def __init__(self):
        self.symbols: List[Symbol] = []
        self._by_name: Dict[str, Symbol] = {}

    def add(self, name: str, value: int, size: int = 0, *,
            bind: int = 1, type_: int = 2, section_index: int = 0xFFF1) -> Symbol:
        if name in self._by_name:
            return self._by_name[name]
        s = Symbol(name=name, value=value, size=size, bind=bind,
                   type_=type_, section_index=section_index)
        self.symbols.append(s)
        self._by_name[name] = s
        return s

    def index_of(self, name: str) -> int:
        return self.symbols.index(self._by_name[name])


def _u32(v): return struct.pack("<I", v & 0xFFFFFFFF)
def _u16(v): return struct.pack("<H", v & 0xFFFF)


class ELFWriter:
    """Assemble a static ELF32 executable from sections + symbols."""

    ELF_HEADER_SIZE = 52          # 32-bit ELF header
    PHDR_SIZE       = 32
    SHDR_SIZE       = 40

    def __init__(self, entry: str = "_start"):
        self.entry = entry
        self.sections: List[Section] = []
        self.strtab = bytearray(b"\x00")     # index 0 = empty string
        self.symtab = SymTab()
        self._strtab_lookup: Dict[str, int] = {"": 0}

    def add_section(self, s: Section) -> int:
        idx = len(self.sections)
        self.sections.append(s)
        return idx

    def _add_strtab(self, name: str) -> int:
        if name in self._strtab_lookup:
            return self._strtab_lookup[name]
        idx = len(self.strtab)
        self.strtab += name.encode("ascii") + b"\x00"
        self._strtab_lookup[name] = idx
        return idx

    def add_symbol(self, name: str, value: int, size: int = 0, *,
                   bind: int = 1, type_: int = 2,
                   section_index: int = 0xFFF1) -> int:
        sym = self.symtab.add(name, value, size, bind=bind, type_=type_,
                              section_index=section_index)
        return self.symtab.index_of(name)

    # ── Layout ─────────────────────────────────────────────────────
    def layout(self, base_addr: int = 0x40800000):
        """Assign virtual addresses to sections."""
        addr = base_addr
        # Order: null, .text, .rodata, .data, .bss, .symtab, .strtab
        ordered = []
        # Add NULL section first
        ordered.append(Section(name="", type_=SHT_NULL, flags=0))
        # Then all other named sections
        for s in self.sections:
            ordered.append(s)
        self.sections = ordered
        cur = base_addr
        for s in self.sections:
            if s.type_ == SHT_NULL:
                continue
            if s.alignment > 0 and cur % s.alignment:
                cur = (cur + s.alignment - 1) & ~(s.alignment - 1)
            s.addr = cur
            if s.type_ != SHT_NOBITS:
                cur += len(s.data)
            else:
                cur += max(s.data.__len__(), 0)
        return base_addr

    # ── Emit ───────────────────────────────────────────────────────
    def emit(self) -> bytes:
        # Capture the pre-layout section list so we can resolve symbol
        # section_index → section name even after layout() shifts indices.
        self._pre_layout_sections = list(self.sections)
        # Add symtab/strtab sections
        # (We assign the symbol section indices AFTER symtab has been populated.)
        # 1) Layout
        self.layout()
        # 2) Build strtab bytes for section names (we use the same strtab as
        #    symbol strtab — first entry is null).
        for s in self.sections:
            s._name_off = self._add_strtab(s.name)

        # Add .strtab section
        strtab_section = Section(
            name=".strtab", type_=SHT_STRTAB, flags=0, data=self.strtab,
            alignment=1,
        )
        # Add .symtab section (filled in below)
        symtab_section = Section(
            name=".symtab", type_=SHT_SYMTAB, flags=0,
            data=bytearray(), alignment=4,
        )
        symtab_section.link = len(self.sections) + 0   # index of .strtab (will append below)
        # Build symbol bytes now (each entry is 16 bytes for ELF32)
        sym_data = bytearray()
        # First symbol must be NULL
        sym_data += struct.pack("<IIIBBH", 0, 0, 0, 0, 0, 0)
        for sym in self.symtab.symbols:
            name_off = self._add_strtab(sym.name)
            sym_data += struct.pack("<IIIBBH", name_off, sym.value & 0xFFFFFFFF,
                                    sym.size & 0xFFFFFFFF, sym.type_,
                                    sym.bind, sym.section_index & 0xFFFF)
        symtab_section.data = sym_data
        self.sections.append(strtab_section)
        self.sections.append(symtab_section)

        # 3) Build file blob
        # Order: ELF header, program headers (one PT_LOAD), section data, section headers
        n_phdr = 1
        n_shdr = len(self.sections)
        e_ehsize = self.ELF_HEADER_SIZE
        e_phentsize = self.PHDR_SIZE
        e_phnum = n_phdr
        e_shentsize = self.SHDR_SIZE
        e_shnum = n_shdr
        e_shstrndx = self._index_of_section_named(".strtab")

        ehdr = struct.pack("<4sBBBBB7sHHIIIIIHHHHHH",
            b"\x7fELF", ELFCLASS32, ELFDATA2LSB, EV_CURRENT,
            0, 0, b"\x00" * 7,    # padding
            ET_EXEC, EM_RISCV, EV_CURRENT,
            0,                # e_entry — filled below
            self.ELF_HEADER_SIZE,  # e_phoff
            self.ELF_HEADER_SIZE + self.PHDR_SIZE * n_phdr,  # e_shoff
            0,                # e_flags
            e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx,
        )

        # Find entry section and address. We can't trust
        # `sym.section_index` here because `layout()` may have prepended
        # a NULL section and shifted indices. The pre-layout sections
        # list is captured before this shift; we use that to find the
        # right section.
        pre_layout_sections = self._pre_layout_sections
        entry_addr = 0
        for sym in self.symtab.symbols:
            if sym.name == self.entry and sym.section_index != 0xFFF1:
                if 0 <= sym.section_index < len(pre_layout_sections):
                    target_name = pre_layout_sections[sym.section_index].name
                    for s in self.sections:
                        if s.name == target_name and s.type_ != SHT_NULL:
                            entry_addr = s.addr + sym.value
                            break
            if entry_addr:
                break
        ehdr = ehdr[:24] + struct.pack("<I", entry_addr) + ehdr[28:]

        # 4) Compute section data layout (file offsets)
        data_offset = self.ELF_HEADER_SIZE + self.PHDR_SIZE * n_phdr
        for s in self.sections:
            if s.type_ == SHT_NULL or s.type_ == SHT_NOBITS:
                s._file_off = 0
                continue
            s._file_off = data_offset
            data_offset += len(s.data)

        # 5) Build program header
        # PT_LOAD covering .text onward
        text_idx = self._index_of_section_named(".text")
        text_section = self.sections[text_idx]
        last_written_section = self._last_written_section()
        phdr = struct.pack("<IIIIIIII",
            PT_LOAD,                       # p_type
            text_section._file_off,        # p_offset
            text_section.addr,             # p_vaddr
            text_section.addr,             # p_paddr
            last_written_section.addr + len(last_written_section.data) - text_section.addr,  # p_filesz
            last_written_section.addr + len(last_written_section.data) - text_section.addr,  # p_memsz
            5,                             # p_flags (R+X)
            0x1000,                        # p_align
        )

        # 6) Concatenate
        blob = bytearray()
        blob += ehdr
        blob += phdr
        for s in self.sections:
            if s.type_ == SHT_NULL or s.type_ == SHT_NOBITS:
                continue
            blob += s.data

        # 7) Section headers
        sh_off = len(blob)
        # The sh_off we computed in step 4 is now invalid; recompute:
        # we want sh_off = len(blob).
        # We'll just rebuild with the correct value.
        for i, s in enumerate(self.sections):
            shdr = struct.pack("<IIIIIIIIIII",
                s._name_off if hasattr(s, "_name_off") else 0,
                s.type_,
                0,                  # sh_flags (we lose high 32 bits, ok for our flags)
                0,                  # sh_addr (filled below)
                s._file_off if hasattr(s, "_file_off") else 0,
                0,                  # sh_offset (filled below)
                len(s.data),
                s.link,
                0,                  # sh_info
                s.alignment,
                0,                  # sh_entsize
            )
            # Patch sh_addr and sh_offset (little-endian, offsets 12 and 16)
            shdr_arr = bytearray(shdr)
            if s.type_ != SHT_NULL:
                struct.pack_into("<I", shdr_arr, 12, s.addr)
                struct.pack_into("<I", shdr_arr, 16, s._file_off)
            blob += shdr_arr

        return bytes(blob)

    def _index_of_section_named(self, name: str) -> int:
        for i, s in enumerate(self.sections):
            if s.name == name:
                return i
        return 0

    def _last_written_section(self):
        """Return the last section that occupies file space, used for the
        PT_LOAD header's filesz. We exclude the .symtab/.strtab pair
        because they are appended after `layout()` and have addr=0 (which
        would make the size arithmetic negative for any non-zero base)."""
        last = None
        for s in self.sections:
            if s.type_ in (SHT_NULL, SHT_NOBITS, SHT_STRTAB, SHT_SYMTAB):
                continue
            if len(s.data) > 0 and s.addr > 0:
                last = s
        return last
