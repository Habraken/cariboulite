#!/usr/bin/env python3
"""Compile real tuning drivers with mocked SPI; no radio or root access needed.

Run on Linux (the drivers include Linux SPI types). Test oracle always uses
strict math, even when the driver objects use the production fast-math flags.
"""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
src = here.parent / "src"
with tempfile.TemporaryDirectory(prefix="frequency-arithmetic-") as directory:
    directory = Path(directory)
    common = ["cc", "-std=c11", "-D_GNU_SOURCE", "-O3", "-Wall", "-Wextra",
              "-Werror", "-Wno-unused-parameter", "-Wno-unused-variable",
              "-DZF_LOG_LEVEL=ZF_LOG_NONE", "-ffunction-sections", "-fdata-sections",
              "-I" + str(src)]
    oracle = directory / "oracle.o"
    subprocess.run([*common, "-c", str(here / "test_frequency_arithmetic.c"),
                    "-o", str(oracle)], check=True)
    for policy, flags in (("strict", []),
                          ("production", ["-ffast-math", "-fno-math-errno", "-funroll-loops"]),
                          # Focus on arithmetic; existing SPI serialization uses
                          # unaligned stores outside the scope of these fixes.
                          ("sanitized", ["-fsanitize=float-cast-overflow,signed-integer-overflow,shift,integer-divide-by-zero",
                                         "-fno-sanitize-recover=all"])):
        objects = []
        for name in ("at86rf215/at86rf215.c", "at86rf215/at86rf215_radio.c", "rffc507x/rffc507x.c"):
            obj = directory / (policy + "-" + Path(name).stem + ".o")
            subprocess.run([*common, *flags, "-c", str(src / name), "-o", str(obj)], check=True)
            objects.append(str(obj))
        binary = directory / policy
        subprocess.run(["cc", *flags, str(oracle), *objects, "-Wl,--gc-sections",
                        "-lm", "-pthread", "-o", str(binary)], check=True)
        print("Testing frequency arithmetic: " + policy, flush=True)
        subprocess.run([str(binary)], check=True, timeout=30)
