# Reconstruction #4 firmware

This variant forces LED1 low in the FPGA, including reset, idle, RX and TX.
It belongs to board UUID `c2440a8d-3852-4c44-b96f-1b64a962e7dc`.
Its SHA-256 is
`0c8988410683af95cb76f629d74c58f62dad8960b83489ab3fc4b8c7e9d2ce18`.
The 19 December rebuild includes the reset-low PA output and IO_CTRL version 2.
It passes routed timing and retains the synthesized LED1-low check; physical
revalidation is pending. The prior December RF qualification used
`cf82bc850bd78cb255c37e1bc6afe5bbb48ed88c2c087acf2012a3b5935fcaf0`.
`manifest.json` records source hashes, build commands, tools and output hashes;
`timing.json` preserves the placement/routing timing report.

The SDK embeds this image separately from the standard firmware and selects it
by board UUID before initializing the radio. For #4, SDK startup always programs
the variant, even if an operational FPGA is detected, then verifies LED1 reads
zero. Programming failures, read errors or LED1 reading high fail initialization.
SDK file overrides are rejected for #4. Other UUIDs keep the standard behavior.
The image remains volatile; the updated SDK reloads it on the next startup after
power loss. Direct external FPGA programmers bypass SDK selection.

## Rebuild and package

Install Yosys, nextpnr-ice40 and icepack in `PATH`, then run from the repository
root with a new output directory:

```sh
python3 firmware/tools/build_board4_firmware.py --output build/board4-firmware-new
```

This isolated build does not replace `firmware/top.bin` or either standard
embedded firmware header, and never programs hardware. Synthesis must prove
the top-level LED1 output is constant zero; placement/routing must meet timing.
Existing output directories are rejected so a failed run preserves prior builds.

To publish a reviewed rebuild, copy `cariboulite-board4-led1-off.bin`,
`manifest.json` and `timing.json` into this directory, and copy
`cariboulite_fpga_firmware_board4.h` into `software/libcariboulite/src/`.
Run the checks below, review hash changes, then rebuild and install the SDK on
the Pi. Installed SDKs must be updated for automatic UUID selection to apply;
older binaries still require manual loading of the dedicated image.

```sh
python3 software/libcariboulite/tests/test_board4_firmware.py
iverilog -g2012 -s tb -o /tmp/led1 firmware/tests/tb_led1.v firmware/io_ctrl.v
vvp /tmp/led1
```

No RF qualification is implied for future rebuilt images. Revalidate #4 before
using a changed image for measurements.
