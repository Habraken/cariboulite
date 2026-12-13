# December reconstruction qualification evidence

This archive preserves compact qualification and calibration results for
reconstructions #3 and #4, plus the reciprocal comparison with #1 and #2.
The roadmap and device calibration registry describe acceptance scopes,
frequency-limit exceptions and outstanding work.

The accompanying JSON manifest records the original local `build/` paths,
file sizes and archived SHA-256 hashes. The comparison script was adjusted to
read committed inputs; its original hash is retained as `source_sha256`.
Raw IQ captures, full host archives and large
implementation intermediates remain in those local directories. Archived
scripts and logs retain their original bench paths. EEPROM programming plans
describe prepared writes; activation verification records describe the final
readbacks. The privileged writer receipts remain on the device.

The comparison script uses the archived CSV inputs and produces logarithmic
frequency plots for #1–#4 with the original board as the reciprocal counterpart.
It requires Python, NumPy and Matplotlib. #2 used a nominal 90 dB link;
#1, #3 and #4 used 80 dB. The plotted measurements retain that difference.
#4 uses the independently verified completed RX and TX matrices, including the
resumed RX run. Its sweeps used the dedicated LED1-off FPGA image.
The comparison outputs were regenerated in place to include #4; `summary.json`
identifies each source CSV, and the archive manifest records the updated hashes.

## Reconstruction #4 LED1 image

`board4-qualification-20261212/led1-off-firmware/top.bin` is the dedicated
volatile image with `FORCE_LED1_OFF=1`. Reload it after power loss or FPGA
reprogramming. Its SHA-256 is
`cf82bc850bd78cb255c37e1bc6afe5bbb48ed88c2c087acf2012a3b5935fcaf0`.
The production image is unchanged. Synthesis and timing reports are archived
alongside the dedicated image. Build from a copy of the committed firmware
sources using the installed OSS CAD Suite:

```sh
yosys -Q -T -p 'chparam -set FORCE_LED1_OFF 1 top; synth_ice40 -top top -dffe_min_ce_use 2 -json top.json' top.v > synthesis.log 2>&1
nextpnr-ice40 --lp1k --package qn84 --json top.json --pcf io.pcf --asc top.asc --opt-timing --seed 16 --no-promote-globals --report timing.json > nextpnr.log 2>&1
icepack top.asc top.bin
```

The default parameter remains zero. `firmware/tests/tb_led1.v` checks reset,
digital-pin writes and readback with both parameter values.
