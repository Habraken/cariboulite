#!/usr/bin/env python3
"""Exercise real SPI pins, aborted packets and full-top register readback."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtl-dir", type=Path, default=HERE.parent)
    args = parser.parse_args()
    rtl = args.rtl_dir.resolve()
    data_roots = [Path(os.environ["YOSYS_DATDIR"])] if os.environ.get("YOSYS_DATDIR") else []
    data_roots += [Path("/usr/local/share/yosys"), Path("/usr/share/yosys")]
    cells = next((p / "ice40/cells_sim.v" for p in data_roots
                  if (p / "ice40/cells_sim.v").is_file()), None)
    if cells is None:
        raise SystemExit("iCE40 cells_sim.v is required; set YOSYS_DATDIR")
    with tempfile.TemporaryDirectory(prefix="spi-framing-") as directory:
        for name, sources in (
            ("framing", [rtl / "spi_if.v"]),
            ("readback", [rtl / "top.v", cells]),
        ):
            binary = Path(directory) / name
            subprocess.run(
                ["iverilog", "-g2012", "-DNO_ICE40_DEFAULT_ASSIGNMENTS", "-s", "tb",
                 "-I", str(rtl), "-o", str(binary),
                 str(HERE / f"tb_spi_{name}.v"), *map(str, sources)],
                check=True, timeout=30,
            )
            subprocess.run(["vvp", str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    main()
