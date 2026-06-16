"""
Tests for the mGBA PPU integration.

This test builds the PPU library (`tools/gba_aot/gba_aot/ppu_lib_v2/`)
and runs the standalone C smoke test (test_ppu_standalone.c) via the
`make test` target. It then asserts the build and the test result.

Run with:
    python -m unittest tests.test_ppu -v
from the `tools/gba_aot/` directory.
"""
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

# Locate the PPU lib directory. We assume the test is run from
# tools/gba_aot/ (matching the existing test_arm_decode layout).
# We use the v2 directory — the original `ppu_lib/` contains a
# phantom "NUL" file (Windows reserved device name) that blocks
# recursive directory deletion, so we work in a fresh v2/ directory
# to avoid that legacy issue.
HERE = Path(__file__).resolve().parent
PPU_LIB = HERE.parent / "gba_aot" / "ppu_lib_v2"


def find_mingw_make() -> str:
    """Return the mingw32-make executable on Windows, or 'make' otherwise."""
    if sys.platform == "win32":
        candidates = [
            r"C:\Users\gywan\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\mingw32-make.exe",
        ]
        # Walk PATH for any mingw32-make / make.
        for d in os.environ.get("PATH", "").split(os.pathsep):
            if not d:
                continue
            p = Path(d) / "mingw32-make.exe"
            if p.exists():
                candidates.insert(0, str(p))
            p2 = Path(d) / "make.exe"
            if p2.exists():
                candidates.insert(0, str(p2))
        for c in candidates:
            if Path(c).exists():
                return c
    return "make"


@unittest.skipUnless(PPU_LIB.exists(), f"ppu_lib directory not found: {PPU_LIB}")
class TestPpuBuild(unittest.TestCase):
    def setUp(self) -> None:
        self.ppu_lib = PPU_LIB
        self.make = find_mingw_make()
        # Always start from a clean build so we exercise the full
        # build path, not incremental caching.
        build = self.ppu_lib / "build"
        if build.exists():
            shutil.rmtree(build)
        lib = self.ppu_lib / "libppu.a"
        if lib.exists():
            lib.unlink()

    def test_build_and_test_passes(self) -> None:
        """Build libppu.a, link the standalone test, and run it.
        The C test driver should report "9 passed, 0 failed" (exit
        code 0). All pixel checks must pass.
        """
        env = os.environ.copy()
        # Make sure gcc and ar are on PATH.
        env["PATH"] = str(Path(self.make).parent) + os.pathsep + env.get("PATH", "")
        env.setdefault("CC", "gcc")
        env.setdefault("AR", "ar")
        env.setdefault("RANLIB", "ranlib")

        # 1. Build the library.
        result = subprocess.run(
            [self.make, "CC=gcc", "AR=ar", "RANLIB=ranlib"],
            cwd=self.ppu_lib,
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertEqual(
            result.returncode, 0,
            f"make build failed:\nSTDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}",
        )
        self.assertTrue(
            (self.ppu_lib / "libppu.a").exists(),
            "libppu.a was not produced",
        )

        # 2. Build & run the standalone test.
        result = subprocess.run(
            [self.make, "test", "CC=gcc", "AR=ar", "RANLIB=ranlib"],
            cwd=self.ppu_lib,
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertEqual(
            result.returncode, 0,
            f"Standalone PPU test failed:\nSTDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}",
        )
        # The summary line should report 9 passed, 0 failed.
        last_lines = "\n".join(result.stdout.splitlines()[-6:])
        self.assertIn(
            "9 passed, 0 failed", last_lines,
            f"Expected '9 passed, 0 failed' in test output. Got:\n{result.stdout}",
        )

        # 3. libppu.a must contain the GBAVideoSoftwareRenderer*
        #    symbols (verified via nm). This catches a refactor
        #    that accidentally stops linking in the renderer.
        nm = shutil.which("nm")
        if nm is not None:
            nm_result = subprocess.run(
                [nm, str(self.ppu_lib / "libppu.a")],
                capture_output=True, text=True,
            )
            for sym in [
                "GBAVideoSoftwareRendererCreate",
                "GBAVideoSoftwareRendererDrawBackgroundMode0",
                "GBAVideoSoftwareRendererDrawBackgroundMode5",
            ]:
                self.assertIn(
                    sym, nm_result.stdout,
                    f"libppu.a is missing expected symbol {sym}",
                )


class TestPpuApiShape(unittest.TestCase):
    """Static checks on the public PPU API surface. These don't require
    building the library — they just verify the C source code contains
    the expected symbols and signatures, so a future refactor that
    drops the public API will be caught early.
    """

    @unittest.skipUnless(PPU_LIB.exists(), f"ppu_lib directory not found: {PPU_LIB}")
    def test_mgba_source_files_present(self) -> None:
        """The mGBA-derived files should be present in ppu_lib/ and
        linked into libppu.a (not just kept as reference).
        """
        for f in ["video-software.c", "software-mode0.c", "software-bg.c",
                  "software-obj.c", "common.c", "cache-set.c",
                  "software-private.h"]:
            self.assertTrue(
                (PPU_LIB / f).exists(),
                f"Missing mGBA source file: {f}",
            )

    @unittest.skipUnless(PPU_LIB.exists(), f"ppu_lib directory not found: {PPU_LIB}")
    def test_mgba_shim_provides_types(self) -> None:
        """The shim should define the key upstream mGBA types so that
        the renderer source files can compile in isolation.
        """
        shim = (PPU_LIB / "mgba_shim.h").read_text(encoding="ascii", errors="replace")
        for sym in ["mColor",
                    "GBAVideoSoftwareRenderer",
                    "GBAVideoSoftwareBackground",
                    "GBAVideoRenderer",
                    "GBAVideoObjSizes",
                    "mColorMix5Bit",
                    "mColorFrom555",
                    "GBAVideoSoftwareRendererCreate"]:
            self.assertIn(sym, shim,
                          f"mgba_shim.h is missing definition for {sym}")

    @unittest.skipUnless(PPU_LIB.exists(), f"ppu_lib directory not found: {PPU_LIB}")
    def test_makefile_has_libppu_target(self) -> None:
        makefile = (PPU_LIB / "Makefile").read_text(encoding="ascii", errors="replace")
        self.assertIn("libppu.a", makefile)
        self.assertRegex(makefile, r"(?:^|\n)test:")


if __name__ == "__main__":
    unittest.main()
