# Minimal PA request implementation — 19 December 2026

Implemented one active-high, reset-low FPGA output for Jan's external
relay/PA sequencer. There is no watchdog or feedback input. The output remains
in its requested state until software writes it or the FPGA resets.

The standard and reconstruction #4 LED1-off images are packaged in the source
tree. The SDK, scope utility, backend and controller are built in an isolated checkout on
`pi4f-trixie`; its installed SDK has not been replaced. Jan subsequently
reported that the pulse test was successful and supplied approximate RF-to-PA
request timing below. External-circuit sequencing and broader physical timing
qualification remain pending.

On **20 December 2026**, Jan reported that the RTL was working as intended
and approved committing this work. This accepts the minimal control-output
implementation within the pulse/RF measurements below; it does not extend
acceptance to the external relay/PA circuit or a complete station.

## User-reported physical check

On 19 December 2026, following the staged pulse-test instructions, Jan reported:
"pulse test is successful." This records successful physical operation of the
control output. No scope capture, measured voltage/edge timings, board identity
or circuit-loading details were supplied with that confirmation; those values
are not inferred. That initial pulse check alone did not establish external
relay/PA sequencing or RF-relative ordering.

Jan subsequently reported that the RF burst was fully contained within the
PA-enable pulse. For a single dot at **12 WPM**, the approximate measurements
were:

| Interval | User-reported measurement |
| --- | ---: |
| PA enable rising edge to RF burst start | 175 ms |
| RF burst end to PA enable falling edge | 25 ms |

The report called the ending burst an "rx burst"; it is recorded here as the
RF burst in the context of the transmission measurement. No scope capture,
repeatability range or measured voltage was supplied. These observations
establish positive lead and trailing margins for this test, not a guaranteed
timing bound across configurations or external relay/PA hardware.

The configured 25 ms lead wait is a minimum within the TX activation path;
the measured 175 ms includes additional startup work. The additional latency
has not been localized by instrumentation. The configured 25 ms release wait
occurs **after PA enable falls**, before RX can restart; it does not directly
set the measured RF-end-to-PA-falling interval.

Jan clarified that the RF measurement uses an **AD8318 detector** and that its
trace appears to distinguish CaribouLite TX-chain/PA turn-on from the keyed
RF burst. Relative to the external PA-request rising edge, the reported
approximate timeline is:

| Time | Observed event / interpretation |
| --- | --- |
| 0 ms | External PA-enable request rises |
| 25 ms | Detector step interpreted as CaribouLite PA/TX-chain turn-on |
| 175 ms | Keyed RF burst begins, about 150 ms after that step |
| 275 ms | Keyed RF burst ends after 100 ms |
| 300 ms | External PA-enable request falls; apparent TX-on interval also ends |

The 100 ms burst matches the nominal single-dot duration at 12 WPM. The
detector step's attribution to internal PA state is Jan's interpretation,
not an independent PA-state or bias measurement. The timing distinguishes
the apparent TX-chain activation from the delayed keyed envelope; it does
not establish where the intervening 150 ms is spent. No code/timing setting
was changed in response to these observations.

## Interface and lifecycle

PMOD output 0 is now a dedicated output: `io_pmod_out[0]`, FPGA package B24,
net PMOD_IO1, connector **J6 pin 1**. Grounds are **J6 pins 9 or 10**. Pin 1
is established from the board's orientation marker/square pad, not from an
assumed viewing direction. The pin/net mapping is in `firmware/io.pcf` and the
Rev 2.8 reconstruction's `FPGA.kicad_sch` J6 symbol/wire.

IO_CTRL advertises version **2** at read opcode `0x20`. Write opcode `0xa4`
sets the PMOD value register; bit 0 controls PA enable. Read opcode `0x24`
returns the stored request. Bits 3:1 remain storage, and their physical pads
remain input-only. Direction-register writes do not affect the dedicated
output. Raw PMOD writes therefore also control PA enable.

SDK APIs `caribou_fpga_set_pa_enable()` and `caribou_fpga_get_pa_enable()`
reject older firmware. The setter preserves bits 3:1 and verifies readback.
Readback is the FPGA request, not the physical PA or relay position. Callers
must serialize access to this shared board output, as with the shared radio
and SMI lifecycle.

The shared `cariboulite_radio_activate_channel()` path, used by the menu,
backend and adapters, implements the agreed provisional bench timing:

1. Stop modem RF and SMI before changing ownership/direction. Disable mixer
   LO bypass as well when that output mode was selected.
2. Before TX, assert PA enable and wait at least **25 ms**, then enable
   streaming RF, modem CW output or mixer LO output. Digital-loopback TX does
   not assert PA enable.
3. On stop, stop modem RF and SMI, check modem TRXOFF when a PA release is
   needed, clear PA enable, and wait **25 ms** before RX can restart.
4. On failed assertion/readback, stream startup or TX-direction setup, attempt
   RF/SMI stop and PA release. Report failure and leave the radio inactive.
   An unsuccessful release prevents RX restart. If TRXOFF cannot be confirmed,
   software still attempts PA-off and reports failure.

The existing audio closing cue/drain happens before radio deactivation; the
opening samples follow activation. Interrupted host sleeps resume the remaining
delay. These are minimum waits, not hard upper latency bounds. Existing radio
operation on IO_CTRL v1 remains available without PA control; applications
requiring the external circuit must load version 2 first.

No host-loss shutdown is promised. Physical output levels, relay/PA delays and
unconfigured-FPGA behavior have not been established by these simulations.

## Build and verification

Same tools as the fit screen: Yosys `0.60+64` (`d523c88c3`), nextpnr
`0.9-49-g7bd1336f`, CE2 synthesis, serial refinement, LP1K/QN84 and the
unchanged PCF/clock constraints. Only the version byte and source comments
differ from the preliminary fit candidate's RTL behavior.

| Final image | Seed | Logic cells | System MHz (required 62.5) | LVDS MHz (required 64) |
| --- | ---: | ---: | ---: | ---: |
| Standard | 16 | 1050 / 1280 | 77.49 | 73.26 |
| Standard | 1 | 1050 / 1280 | 81.87 | 81.94 |
| Standard | 2 | 1050 / 1280 | 74.56 | 74.85 |
| Standard | 3 | 1050 / 1280 | 82.62 | 65.97 |
| Board #4, LED1 forced low | 16 | 1048 / 1280 | 83.93 | 70.09 |

Every clock passes in all five runs. All use 16/16 RAM blocks, 1/8 global
buffers and 51/112 IO cells. Each row is one fresh routed screen; this is not
three-repeat baseline qualification or hardware acceptance. Standard seed 16
is packaged; board #4 retains its dedicated LED1-low image and UUID selection.

Standard SHA-256:
`77af980d89bfdc001314458a5a2d4d78eba7ad747cb9ca12be90636e4221bb33`.
Board #4 SHA-256:
`0c8988410683af95cb76f629d74c58f62dad8960b83489ab3fc4b8c7e9d2ce18`.
Both standard embedded arrays match `firmware/top.bin`; the board #4 array
matches its separate image. Standard generated headers have trailing
whitespace normalized after running the existing blob generator.

Passed checks:

- New API test: SPI read/modify/write/readback, preserved storage bits, legacy
  rejection, invalid arguments and injected read/write/verification failures.
- New shared lifecycle test: TX/RX ordering, both 25 ms waits, interrupted
  sleeps, partial assertion failure, stream/direction failure cleanup, release
  failure, failed TRXOFF confirmation, PLL failure, digital loopback, legacy
  firmware, modem CW and mixer LO output.
- Actual top-level SPI/pad simulation, including reset-low PA output,
  remaining reserved pads, MISO and SMI backpressure (35 pad checks).
- SPI framing/readback, synthesized FSM recovery, all-gap TX sequence,
  active stop/restart, FIFO reset, 1024-case loopback, and LED1 simulations.
- Packaged board #4 integrity/UUID/LED1 checks, existing FPGA SPI API test,
  real calibration-direction transitions, and GNU Make dependency/failure checks.
- Full SDK/menu/utility build on the Pi and scope utility `--help`.

The Mac's GNU Make 3.81 does not satisfy the existing firmware Makefile's
GNU Make >=4.3 requirement; its dependency test failed there and passed on
the Pi. The isolated SDK build uses the Pi's existing IIR dependency and
generated SMI-module header. No kernel-module build or explicit module-management
command was run. SoapySDR
discovery in the first CMake configure enumerated the existing board through
the installed SDK; subsequent configuration disabled SoapySDR discovery with
`-DCMAKE_DISABLE_FIND_PACKAGE_SoapySDR=TRUE`.

Full clock/resource results and source hashes are in
[implementation-summary.json](implementation-summary.json). Build/routing
logs, structured reports and regression logs are in
[implementation-evidence.tar.gz](implementation-evidence.tar.gz).

## Oscilloscope check

Use the isolated Pi build, with other CaribouLite applications stopped and
the external sequencer disconnected for the initial unloaded GPIO check.
Connect a high-impedance/10x probe to **J6 pin 1**, ground to **J6 pin 9 or 10**.
The expected waveform is nominal 3.3 V high / 0 V low, one second in each
state, for ten cycles, ending low. This measures the GPIO only; it does not
exercise the 25 ms RF lead/release ordering.

On `pi4f-trixie`, run:

```sh
sudo /tmp/cariboulite-pa-implementation-20261219/build/cariboulite_pa_output_test --pulse
```

This explicitly loads the new embedded image (the LED1-off image on board #4),
then pulses the output without starting TX. It holds exclusive SDK ownership.
Ctrl-C requests cleanup and PA-off. Forced termination or hardware/SPI failure
can prevent software cleanup, since there is deliberately no watchdog.

After the unloaded waveform is accepted, check the connected circuit's input
loading and its relay/PA timing. RF-correlated lead/release measurements and
radio RX/TX regression remain subsequent physical checks.

The `/tmp` build is temporary. To recreate it, configure/build
`software/libcariboulite` with the Pi's normal dependencies; the new target is
`cariboulite_pa_output_test`. Building alone never runs the utility.

The backend/controller need their separate Makefile build after the SDK:

```sh
make -C software/libcariboulite/tools/radio_backend -j2
```

This step was initially omitted from staging and subsequently completed after
Jan identified the missing backend. The staged executable is
`/tmp/cariboulite-pa-implementation-20261219/build/radio-backend/cariboulite_radio_backend`;
the controller is `cariboulite_radio_controller` in the same directory.
Dynamic-link inspection confirms the backend uses the staged
`/tmp/cariboulite-pa-implementation-20261219/build/libcariboulite.so`, which
contains PA lifecycle control. Use the usual backend options with this
executable for the TX-keying test. It has not been started against hardware
as part of this build correction.
All 28 backend tests and 19 TX-control tests passed with `--dry-run`; these
verify the staged executable/control protocol without RF. Logs are retained in
[backend-checks.tar.gz](backend-checks.tar.gz). Actual PA keying follows the
separately tested shared SDK lifecycle and still needs the user's scope check
during a real TX transition.

For rollback, revision `96a5270` retains the previous standard image/SDK and
board #4 image. Restore the matching sources and embedded images, rebuild,
and explicitly reload the previous image. Do not mix the standard image with
board #4's LED1 requirement.
