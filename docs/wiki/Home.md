# CaribouLite development fork

This fork builds on the original CaribouLabs hardware, FPGA and software. It adds standalone radio control, streaming fixes, NBFM/AM/SSB/CW operation, diagnostics and board-specific RX/TX frequency calibration.

**Progress reviewed: 19 December 2026.** This overview covers development branch `dev-fpga-pa-control` through `24ec84c`, including the 16 December reciprocal test. Bench runs identify their own tested software revisions; the latest reciprocal runs used `ef9aee9`. The older `main` branch and pre-existing installed binaries do not automatically include these features. Rebuild the SDK and its clients together, and keep the SMI module matched to the running kernel.

## Start here

- [RX and TX frequency calibration](https://github.com/Habraken/cariboulite/wiki/Frequency-calibration): EEPROM loading, automatic correction, supported paths and limitations.
- [Recent validation](https://github.com/Habraken/cariboulite/wiki/Recent-validation): reconstructed-board status and December reciprocal measurements.
- [Installation](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/installation.md) and [setup/audio notes](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/ADDITIONAL-README.md).
- [Radio backend and controller](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/radio-control.md), [passive monitor](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/passive-monitor.md) and [hardware-free checks](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/testing.md).
- [Board qualification and calibration runbook](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/board-qualification-and-calibration.md) and [device registry](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/device-calibration-registry.md).

## Latest achievements

### Automatic board-specific RX and TX frequency calibration

Full-board HiF tuning now supports separate RX and TX affine calibration records stored in the HAT EEPROM and tied to the board UUID. The SDK validates and loads the records at startup, applies the appropriate direction's correction inside its measured frequency bounds, and retunes when needed on a direction change. The loader only reads EEPROM; programming uses separate checked tools and a preserved backup.

The original and reconstructions #1–#4 have recorded RX/TX EEPROM verification. Calibration on #3 and #4 remains provisional, and #1's post-reboot RF spots exceeded the session's frequency-error limits. Loading a record successfully establishes software/persistence behavior, not a guarantee of absolute RF accuracy. Temperature/aging-related drift remains under investigation.

The correction runs in the SDK, so an updated CaribouLite Soapy module also applies it when used by SDR++ or `sdrpp --server`. Restart the radio application after an update or EEPROM change, ensure its process can read the bound EEPROM, and leave additional manual PPM correction at zero unless deliberately making a separately measured adjustment. At 430.100 MHz on HiF, the recorded RX and TX calibration ranges cover the test frequency.

See the [calibration page](https://github.com/Habraken/cariboulite/wiki/Frequency-calibration) for scope, startup verification and evidence.

### AM, SSB, CW and radio controls

| Path | Current implementation and evidence |
| --- | --- |
| NBFM RX/TX | All eight native rates, microphone/tone TX, carrier/noise squelch and optional CTCSS or CDCSS/DCS. |
| WBFM RX | Mono reception across native rates; stereo and RDS remain open. |
| AM RX/TX | Narrow voice reception and microphone/tone transmission; software and conducted bench records include validation limits. |
| USB/LSB RX/TX | Voice demodulation/modulation and route-aware IQ handling; software and bench checks exist, with quantitative RF image/spectrum qualification still limited. |
| CW | Manual straight/cootie/paddle keying, practice sidetone, native CW TX and keyed audio over NBFM; physical operation demonstrated. Quantitative RF envelope/timing checks remain open. |

The standalone backend starts RX and TX stopped, owns the hardware and audio pipelines, and exposes control/status sockets. The controller provides mode/frequency/rate controls, TX dynamics, matched receive gains, CW controls and USB headset PTT. H650e/Jabra call-button toggle and disconnect behavior have recorded validation. The passive monitor does not own or key the radio.

Mode guides: [AM RX](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/am-voice-rx.md) · [AM TX and bench results](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/am-voice-tx-validation-2026-11-15.md) · [SSB RX](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/ssb-voice-rx.md) · [SSB TX](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/ssb-voice-tx.md) · [CW](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/cw.md).

Control/DSP guides: [CTCSS](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/ctcss.md) · [CDCSS/DCS](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/cdcss.md) · [TX compressor/limiter](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/tx-voice-dynamics.md) · [RX audio levels](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/rx-audio-levels.md) · [USB HID PTT results](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/baselines/20261128-usb-hid-ptt/README.md). Some older mode documents retain historical status paragraphs; use their dated follow-up validation and the current source for the implemented state.

### December conducted checks

- **13 December:** original ↔ #4, 223 focused 2.4 GHz points per direction at 1 MS/s and 0 dBm requested power. All 446 points passed acquisition/transport verification. Exactly 2400 MHz showed a roughly 5.5 dB SINAD dip; adjacent ±100 kHz points measured about 23–25 dB. Not every sweep point produced a valid SINAD estimate.
- **14 December:** original ↔ #4, 123 QO-100-segment points per direction. All 246 points had valid SINAD and no transport flags; SSB allocations measured roughly 23.4–25.5 dB SINAD using the NBFM test signal.
- **16 December:** original on pi0a ↔ #3 on pi4f, 430.100 MHz through nominal 80 dB attenuation, 1 MS/s, 0 dBm requested, NBFM 1 kHz tone. Three repeats per direction passed: mean SINAD 25.25 dB into #3 and 24.83 dB into the original, with no transport errors recorded in the measurement windows. Both radios stopped cleanly.

These are conducted functional/link tests. QO-100 allocation labels do not establish an over-satellite contact or USB/LSB/CW spectrum compliance. See [recent validation](https://github.com/Habraken/cariboulite/wiki/Recent-validation) for reports and board-specific exceptions.

## Native-rate streaming baseline — November 2026

The following retained results describe the earlier November streaming work and exact bench configurations, rather than a new December sensitivity measurement.

### Streaming continuity and audio playback

Three separate causes of intermittent audio disturbances have been addressed:

- **RX sample alignment:** a stateful streaming decoder checks the IQ byte
  alignment and retains partial samples across reads. It replaces the earlier
  short alignment check and reports framing/acquisition counters in status.
- **Playback buffering:** the ALSA buffer now accounts for burst delivery from
  RX DMA. This prevents the old fixed 50 ms buffer from repeatedly underrunning
  at lower sample rates. The trade-off is additional receive latency, with
  about 194 ms requested buffering at 400 kS/s in the tested configuration.
- **TX transfer continuity:** finite SMI transfer restarts now preserve queued
  FIFO data, use complete DMA-period boundaries and serialize restart attempts.
  This removed periodic low-rate SINAD dips that did not appear in the DMA
  underrun counters.

Software regression checks cover fragmented reads, byte alignment, sample
counts, filtering, fractional-rate timing and partial writes. Hardware tests
were repeated after the fixes, including sustained before/after comparisons.

### All native RX and TX sample rates

NBFM RX, mono WBFM RX and NBFM TX now support all eight native sample rates
from 400 kS/s through 4 MS/s. Fractional rates use exact divider arithmetic;
integer-Hz command labels are rounded.

| Hexadecimal divider key | Native sample rate | Integer Hz label |
| --- | ---: | ---: |
| `1` | 4 MS/s | 4000000 |
| `2` | 2 MS/s | 2000000 |
| `3` | 4/3 MS/s | 1333333 |
| `4` | 1 MS/s | 1000000 |
| `5` | 800 kS/s | 800000 |
| `6` | 2/3 MS/s | 666667 |
| `8` | 500 kS/s | 500000 |
| `A` | 400 kS/s | 400000 |

Keys represent **4 MS/s divided by the hexadecimal key**. Dividers 7 and 9
are unsupported. With the relevant direction stopped, controller examples are:

```text
rx divider A
rx rate 0.4
tx divider 3
tx rate 1.333333
```

`rx rate` or `tx rate` without a value opens the interactive divider menu.
A direct rate argument remains a numeric value in MS/s: `rx rate 1` means
1 MS/s, while divider key `1` selects 4 MS/s. Use `rx divider A`, rather than
`rx rate A`, for a one-line hexadecimal selection.

The diagnostic application's rate menus use the same keys. TX and RX toggles
are `T` and `R` in their respective FM menus. RX was validated first, followed
by TX; both fractional TX rates preserve the correct long-term sample count
while alternating frame lengths as needed.

### Optional NBFM SINAD estimator

Add `--rx-sinad` to the receiving backend's launch command to enable the
**RX SINAD** reading in the passive monitor. It is off by default and requires
live NBFM reception of a known 1 kHz test tone. The transmitter's default tone
is 600 Hz, so select the test tone explicitly with TX stopped:

```text
tx source tone
tx tone 1000 0.4
tx start
```

Use matching RF frequencies and an appropriately attenuated test connection.
Stop with `tx stop`. At the default 2500 Hz deviation setting, amplitude 0.4
requests 1000 Hz peak modulation deviation.

The estimator uses the discriminator audio before playback volume,
de-emphasis and squelch muting, with 300–3000 Hz filtering and a fixed 1 kHz
notch. WBFM, stopped RX, initial settling and windows without a detectable
fundamental show an unavailable reading. It is an unweighted link-quality
estimate, not a calibrated or standards-compliant sensitivity measurement.
Tone-frequency error and transmitter noise/distortion can limit the result.

### Completed sample-rate and power sweeps

A Pi 4 test setup used a wired RF link at **430.100 MHz**, **90 dB nominal
attenuation** and a **1 kHz NBFM tone**. The configuration used a 2500 Hz TX
deviation setting, tone amplitude 0.4 and USB audio playback. The running
kernel was `6.18.60+rpt-rpi-v8` on 64-bit Raspberry Pi OS Trixie.

Two sweeps isolate the RX and TX rate changes:

- Every RX rate, with TX held at 4 MS/s.
- Every TX rate, with RX held at 4 MS/s.

Each rate block included TX off and requested TX power from **−12 to +14 dBm
in 2 dB steps**: **224 transmitting points and 16 TX-off baselines**. The
4 MS/s reference was measured independently in both sweeps. This covers the
two separate rate axes, rather than every possible RX/TX-rate combination.
After two seconds of settling, five seconds of fresh status snapshots were
recorded per point. Intentional power-change gaps and startup/tail cues were
excluded from the measurement windows.

Results after the fixes:

- All recorded RX framing/read, IQ/audio queue, playback and TX transport
  error counters remained **zero**.
- All **5760 saved snapshots** were independently reconciled with the point
  summaries.
- The largest SINAD range within a power step was **0.863 dB**.
- At the weakest requested TX power, mean SINAD across the tested rate pairs
  was **15.49–16.10 dB**; stronger-signal readings were generally around
  **22–23 dB**.
- Listening checks after the fixes reported clean tones.

![SINAD across native sample rates and TX power](https://raw.githubusercontent.com/wiki/Habraken/cariboulite/images/native-rate-sinad-2026-11-14.png)

![RSSI across native sample rates and TX power](https://raw.githubusercontent.com/wiki/Habraken/cariboulite/images/native-rate-rssi-2026-11-14.png)

[Download all point statistics as CSV](https://raw.githubusercontent.com/wiki/Habraken/cariboulite/data/native-rate-power-sweep-2026-11-14.csv).
Plot bands show observed minima/maxima, not uncertainty intervals. Repeated
status readings are not independent SINAD estimates.

Requested TX power and attenuation are not calibrated RF input measurements.
The +10, +12 and +14 dBm requests select the same PA code 31, so those steps
repeat one physical power setting. Raw RSSI noise floors also depend strongly
on RX rate/filter settings. The available range did not reach the 12 dB SINAD
point, so these results do not establish absolute receiver sensitivity or a
receiver SINAD ceiling. They validate the recorded configurations and runs,
rather than unlimited uptime or all startup conditions.

## Operating and qualification limits

Use [the current controller guide](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/radio-control.md) for launch options and mode-specific controls. Start the diagnostic application from the repository root when using its explicit FPGA programming menu, so `firmware/top.bin` resolves correctly. Board #4 has a UUID-selected LED1-off FPGA variant; do not copy that board's identity or calibration to another device.

EEPROM correction covers only the supported low-converted HiF configuration and each record's measured range. It does not calibrate S1G, direct/bypass paths, RF output power, receiver sensitivity or future thermal drift. Reconstruction #3's RF09/S1G qualification failed; #5 still has an unresolved FPGA-communication fault in the recorded state. See the registry and runbook before treating a board as fully qualified.

Physical Soapy RX observations exist, but complete Soapy TX and GNU Radio workflows remain under validation. The native GNU Radio module provides a receive source. Raspberry Pi 5 is not supported by this SMI hardware path. Wider broadcast AM profiles, stereo/RDS, PSK, quantitative CW/SSB RF spectrum checks and broader qualification remain open; see [the roadmap](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/ROADMAP.md).

Useful issue reports include the source revision, board UUID, Pi model, OS/kernel, FPGA image, application/API path and reproduction steps. Large capture evidence has [checksum catalogs and restore instructions](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/evidence/README.md).
