"""CLI entry: `python -m gba_aot <rom> [-o out.elf]`."""
import argparse
import sys
from pathlib import Path

from .pipeline import compile_rom_to_elf


def main():
    ap = argparse.ArgumentParser(
        prog="gba_aot",
        description="AOT compile a GBA ROM to a native RV32 ELF.",
    )
    ap.add_argument("rom", help="Path to .gba ROM file")
    ap.add_argument("-o", "--output", default="out.elf",
                    help="Output ELF file (default: out.elf)")
    ap.add_argument("--list", action="store_true",
                    help="Just list what would be compiled, don't write ELF")
    ap.add_argument("--stats", action="store_true",
                    help="Print translation stats")
    args = ap.parse_args()

    if not Path(args.rom).is_file():
        print(f"error: ROM not found: {args.rom}", file=sys.stderr)
        return 1

    if args.list:
        from .rom import parse_rom
        from .translate import Translator
        from .rv_emit import AsmProgram

        rom = parse_rom(args.rom)
        print(f"ROM: {rom.path}")
        print(f"  Title: {rom.cart.title!r}")
        print(f"  Code:  {rom.cart.code!r}")
        print(f"  Maker: {rom.cart.maker!r}")
        print(f"  Entry PC: 0x{rom.entry_pc:08x}")
        print(f"  Size: {rom.size} bytes ({rom.size // 1024} KB)")
        print(f"  Logo: {'OK' if rom.cart.has_nintendo_logo else 'BAD'}")

        program = AsmProgram()
        translator = Translator(program)
        translator.translate_rom_entry(rom, rom.entry_pc)

        print(f"Translated {translator.stats.n_blocks} blocks, "
              f"{translator.stats.n_insns} instructions, "
              f"{translator.stats.n_unk} unknown, "
              f"{translator.stats.n_swi} SWIs")
        for pc in sorted(translator.blocks.keys()):
            b = translator.blocks[pc]
            print(f"  block @ 0x{pc:08x} ({'thumb' if b.is_thumb else 'arm'}) "
                  f"{len(b.insns)} insns, {len(b.rv_bytes)} bytes RV")
        return 0

    compile_rom_to_elf(args.rom, args.output)
    print(f"Wrote {args.output}")

    if args.stats:
        from .rom import parse_rom
        from .translate import Translator
        from .rv_emit import AsmProgram
        rom = parse_rom(args.rom)
        program = AsmProgram()
        translator = Translator(program)
        translator.translate_rom_entry(rom, rom.entry_pc)
        print(f"# blocks:     {translator.stats.n_blocks}")
        print(f"# insns:      {translator.stats.n_insns}")
        print(f"# unknown:    {translator.stats.n_unk}")
        print(f"# swi:        {translator.stats.n_swi}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
