# Single-output external PA sequencer fit screen — 19 December 2026

**Result: the single-output interface fits and passes every constrained clock
at seeds 16, 1, 2 and 3.** This is an isolated fit screen, not an adopted firmware
image or a completed sequencer qualification. No hardware was programmed.

Jan's external circuit handles antenna-relay/PA switching delays. The FPGA
therefore needs one active-high request output rather than the relay-delay
state machine previously contemplated. Host coordination and any FPGA-owned
watchdog remain separate implementation work.

## Source and experiment

Source revision: `96a5270` on `dev-fpga-pa-control`, clean at the start.
Build host: `pi4f-trixie` (`192.168.6.163`), Yosys `0.60+64` (`d523c88c3`),
nextpnr `0.9-49-g7bd1336f`. Both variants use the current PCF, LP1K/QN84,
CE2 synthesis, serial refinement and the original clock constraints.

The [candidate patch](candidate.patch) connects IO_CTRL PMOD value bit 0 to
`io_pmod_out[0]` (FPGA package pin B24) through an explicit output-only `SB_IO`
with no pull-up. It resets the complete four-bit PMOD value register to zero.
The existing SPI write `0xa4` controls the value; the existing readback is
retained. The other three PMOD output pads remain input-only. This pin is an
experimental selection, not a finalized connector/electrical contract.

The PMOD direction register does not control this dedicated output. Existing
software that writes the PMOD value register could therefore assert it; host
ownership and capability handling must be settled before adoption.

Two preliminary synthesis failures are retained in the evidence: resetting
only bit 0 produced an unsupported asynchronous FF mapping, and resetting the
whole register while directly assigning the inout pad produced an ABC9 AIG
diagnostic. The final candidate uses the whole-register reset and explicit
`SB_IO`; it synthesizes successfully. These failures are tool diagnostics,
not evidence of exhausted FPGA capacity.

## Routed results

Only final routed Fmax is shown; the earlier placement estimates in nextpnr
logs are not acceptance results. Every run passed synthesis, placement,
routing, all reported clock constraints and image packing.

| Variant | Seed | Logic cells / 1280 | System MHz (required 62.5) | LVDS MHz (required 64) |
| --- | ---: | ---: | ---: | ---: |
| Current baseline | 16 | 1056 | 79.45 | 73.65 |
| Single PA output | 16 | 1050 | 69.38 | 66.79 |
| Single PA output | 1 | 1050 | 80.18 | 70.39 |
| Single PA output | 2 | 1050 | 84.36 | 66.60 |
| Single PA output | 3 | 1050 | 85.03 | 74.39 |

All variants use 16/16 RAM blocks, 1/8 global buffers and 51/112 IO cells.
The candidate leaves 230 logic cells. The six-cell reduction is the net result
of synthesis/packing changes, including register reset mapping; it is not a
negative intrinsic cost for an output. Routing changes reduce timing margin
at seed 16 despite the smaller mapped design.

The baseline image reproduces the packaged SHA-256 exactly:
`f105b30d6d91012a0d6cea74fd668febc8e2b3563d26239863289096a032cb50`.
All clock values, resource counts and candidate image hashes are in
[summary.json](summary.json).

## Functional checks and limits

The IO_CTRL bench passes assertion, release, bit-0 readback, unrelated writes,
asynchronous reset while asserted and no stale reassertion after reset.
The top-level bench uses the installed iCE40 simulation model and actual SPI
transactions. It verifies the PA pad follows the request and resets low,
the other six reserved pads remain undriven, MISO selection is preserved and
SMI backpressure remains correct across both channels and directions
(35 pad checks).

There is one routed run per seed, not three fresh repeatability runs. No
watchdog, lease, capability register, autonomous RF inhibit or host lifecycle
integration is included. This screen does not validate GPIO current, the
external circuit's components or delays, unconfigured FPGA behavior, connector
levels, or radio operation with the candidate. A final design must be routed
and qualified again after any additional RTL.

## Reproduction and retained evidence

[evidence.tar.gz](evidence.tar.gz) contains both exact source snapshots, source
hashes, successful and failed synthesis logs, routing logs, structured timing
reports and the two simulation benches/results. [SHA256SUMS](SHA256SUMS)
identifies the retained artifacts. Full generated netlists/images remain in
`/tmp/cariboulite-pa-fit-20261219` on the Pi; this temporary path is not a
durable archive. The source and logs needed to reproduce them are bundled here.

In either extracted source directory, build with:

```sh
yosys -Q -T -p 'synth_ice40 -top top -dffe_min_ce_use 2 -json top.json -blif top.blif' top.v
nextpnr-ice40 --lp1k --package qn84 --json top.json --pcf io.pcf \
  --asc top.asc --opt-timing --seed 16 --no-promote-globals --report timing.json
icepack top.asc top.bin
```

Repeat routing with seeds 1, 2 and 3 for the candidate. The archived simulation
benches can be run with:

```sh
iverilog -g2012 -s tb -o pa-output-sim tb_pa_output.v io_ctrl.v
vvp pa-output-sim
iverilog -g2012 -DNO_ICE40_DEFAULT_ASSIGNMENTS -s tb -I . \
  -o pa-top-sim tb_pa_top.v top.v /usr/local/share/yosys/ice40/cells_sim.v
vvp pa-top-sim
```
