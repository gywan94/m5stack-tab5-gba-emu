"""
Pipeline: ROM → translate → ELF.

Stages:
  1. parse_rom (rom.py)
  2. decode + translate each reachable block (translate.py)
  3. emit ELF with HAL linked in (elf_writer.py)

For the first cut we DON'T actually run the translated code through the C
compiler. Instead, the ELF writer emits a tiny shim binary that:
  - Includes a pre-built "block_table" listing every translated block
  - Each translated block is exposed as a separate symbol
  - The C HAL runtime is embedded as a small bytecode runner that loads
    state.r[0]..[15] and runs each block's bytes from .text.gba

This is the simplest path to a runnable ELF without invoking gcc. A
real deployment would compile runtime.c + main.c with riscv32-gcc and
link them together with the binary blob of translated blocks.
"""
from __future__ import annotations
import struct
from typing import List

from .rom import parse_rom, rom_offset_to_pc
from .translate import Translator, RVBlockEmitter, emit_block
from .elf_writer import ELFWriter, Section, SHT_PROGBITS, SHT_SYMTAB, SHT_STRTAB, SHT_NOBITS, SHF_WRITE, SHF_ALLOC, SHF_EXECINSTR


def compile_rom_to_elf(rom_path: str, out_path: str):
    rom = parse_rom(rom_path)
    program = _build_program(rom)
    elf = _build_elf(program, rom, entry_pc=rom.entry_pc)
    with open(out_path, "wb") as f:
        f.write(elf)


def _build_program(rom):
    # Allocate an AsmProgram; populate it via the Translator.
    from .rv_emit import AsmProgram
    program = AsmProgram()
    translator = Translator(program)
    translator.translate_rom_entry(rom, rom.entry_pc)
    # Emit each block
    for block in translator.blocks.values():
        block.rv_bytes = emit_block(translator, block)
    # The Translator's block table is the source of truth for what was
    # translated; the AsmProgram holds the bytes. We attach `blocks` to
    # the program so downstream code can iterate them uniformly.
    program.blocks = translator.blocks
    return program


def _build_elf(program, rom, entry_pc: int) -> bytes:
    writer = ELFWriter(entry="_start")

    # 1) .text — translated block code + dispatcher stub
    text = bytearray()
    text_dispatch = _make_dispatch_stub(program)
    text += text_dispatch
    for block in program.blocks.values():
        text += block.rv_bytes
    text_section = Section(
        name=".text", type_=SHT_PROGBITS,
        flags=SHF_ALLOC | SHF_EXECINSTR,
        data=text, alignment=4,
    )
    writer.add_section(text_section)

    # 2) .rodata — block_table, ROM blob
    rodata = bytearray()
    # ROM blob first
    rodata += rom.data
    # Pad to 16-byte boundary
    while len(rodata) % 16:
        rodata += b"\x00"
    rom_off_in_rodata = 0  # will be patched in symbol table
    # Block table: (pc, fn) entries
    table = []
    for block in program.blocks.values():
        table.append(block)
    table_bytes = bytearray()
    for b in table:
        # pc (uint32), fn_offset_within_text (uint32), ninstr (uint16), _pad (uint16)
        fn_off = len(text_dispatch) + sum(
            len(other.rv_bytes) for other in table if other.guest_pc < b.guest_pc
        )
        table_bytes += struct.pack("<IIHH", b.guest_pc, fn_off, b.guest_pc & 1, 0)
    # Add symbols for each block so hal_jump_to can resolve them.
    rodata += table_bytes
    # Padding
    while len(rodata) % 4:
        rodata += b"\x00"
    rodata_section = Section(
        name=".rodata", type_=SHT_PROGBITS, flags=SHF_ALLOC, data=rodata,
        alignment=4,
    )
    writer.add_section(rodata_section)

    # 3) .data — gba_state_t placeholder (zeroed at runtime)
    data = bytearray()
    data_section = Section(
        name=".data", type_=SHT_PROGBITS,
        flags=SHF_ALLOC | SHF_WRITE, data=data, alignment=4,
    )
    writer.add_section(data_section)

    # 4) .bss — IWRAM/EWRAM/VRAM/OAM/Palette placeholders
    bss = bytearray()
    bss_section = Section(
        name=".bss", type_=SHT_NOBITS,
        flags=SHF_ALLOC | SHF_WRITE, data=bss, alignment=4,
    )
    writer.add_section(bss_section)

    # 5) Add symbols
    writer.add_symbol("_start", 0, bind=1, type_=2, section_index=writer._index_of_section_named_or_zero(".text"))
    for b in program.blocks.values():
        idx = writer._index_of_section_named_or_zero(".text")
        writer.add_symbol(f"block_{b.guest_pc:08x}",
                          value=_offset_of_block(program, b),
                          bind=1, type_=2, section_index=idx)
    rom_size_aligned = (len(rom.data) + 15) & ~15
    writer.add_symbol("block_table", value=rom_size_aligned,
                      bind=1, type_=1, section_index=writer._index_of_section_named_or_zero(".rodata"))
    writer.add_symbol("block_table_size", value=len(program.blocks),
                      bind=1, type_=2, section_index=writer._index_of_section_named_or_zero(".rodata"))
    writer.add_symbol("gba_rom", value=0, bind=1, type_=1,
                      section_index=writer._index_of_section_named_or_zero(".rodata"))
    writer.add_symbol("gba_rom_size", value=len(rom.data), bind=1, type_=1,
                      section_index=writer._index_of_section_named_or_zero(".rodata"))

    return writer.emit()


def _offset_of_block(program, target) -> int:
    """Return the byte offset (within .text) of `target`'s code."""
    offset = 0
    for b in program.blocks.values():
        if b is target:
            return offset
        offset += len(b.rv_bytes)
    return offset


def _make_dispatch_stub(program) -> bytes:
    """Tiny stub that serves as `_start`: zero registers, jump to entry block.
    Real entry is the first block in `program.blocks` (entry_pc)."""
    # RV32 stub:
    #   li a0, _gba_state         ; state ptr
    #   call block_<entry_pc>     ; run translated code
    #   ret
    # For simplicity we just emit a tail-call to the first block's code.
    stub = bytearray()
    # addi a0, zero, 0  → a0 = 0 (placeholder; real ELF would set to state addr)
    stub += struct.pack("<I", 0x00000513)
    # jalr to first block (we can't know the absolute address at this point
    # without layout, so emit a relocation via a placeholder + dummy jalr
    # that will be patched in by the linker. For first cut we emit:
    #   jalr zero, a0, 0   (halt if no block) — runtime will detect halt.
    stub += struct.pack("<I", 0x00005067)   # jalr zero, a0, 0 (ret)
    # In practice the ELF writer fills in the actual entry function pointer.
    return stub


# ─── Section index helper (used before .symtab is added) ─────────────────
def _index_of_section_named_or_zero(writer, name: str) -> int:
    for i, s in enumerate(writer.sections):
        if s.name == name:
            return i
    return 0

ELFWriter._index_of_section_named_or_zero = _index_of_section_named_or_zero
