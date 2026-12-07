# HiF affine frequency calibration on two boards

GPSDO measurements on 3 December 2026 support an offset plus proportional
frequency correction for both the original CaribouLite and reconstructed board
#2. Separate coefficients reduced the median indicated error at four source
frequencies from hundreds or thousands of Hz to within 6 Hz in subsequent
validation captures. These are RX results in the low converted HiF region;
production tuning and EEPROM contents remain unchanged.

## Model and coefficients

All frequencies below are in Hz. Define the physical tuner model as:

```text
actual = offset + nominal * (1 + ppm * 1e-6)
nominal_to_command = (target - offset) / (1 + ppm * 1e-6)
```

`nominal` is the register-derived tuner centre returned by the arithmetic-fixed
driver. Command quantization introduces a small additional difference between
the requested frequency and that centre. The measured indicated-source error is
`nominal + IQ_carrier - source`, so its fitted intercept and slope have the
opposite signs to the physical tuner error.

| Board | UUID | Physical offset | Physical error | Fit residual RMS | Largest fit residual |
| --- | --- | ---: | ---: | ---: | ---: |
| Original | `c132d0e7-d7dd-457a-b105-4a5cd97e7e80` | −272.1715 Hz | −2.1512052 ppm | 7.622 Hz | 22.147 Hz |
| Reconstructed #2 | `36b67ac4-b313-4369-99bd-4b3e09caabfa` | −278.4004 Hz | −1.0185426 ppm | 6.541 Hz | 16.616 Hz |

The similar intercepts and different slopes support per-board affine
calibration. They do not identify a shared physical cause for the fixed term.
Full precision coefficients and provenance are in
[original-hif-rx-affine-calibration.json](original-hif-rx-affine-calibration.json)
and [board2-hif-rx-affine-calibration.json](board2-hif-rx-affine-calibration.json).
Reproduction #2 also has a [separate HiF TX calibration record](../20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json),
measured on 7 December 2026 over 30.1–1900 MHz for the same UUID.

## Measurement procedure

The user supplied a locked GPSDO at 160.7 MHz, approximately 3 Vpp square-wave
output through a nominal 60 dB attenuator into HiF. The fundamental and third,
fifth and seventh harmonics supplied references at 160.7, 482.1, 803.5 and
1124.9 MHz. The same source, attenuator and level were retained when the cable
was transferred between boards. GNSS lock was confirmed by the user; the
capture software did not independently log source lock or calibrate the IQ
sample clock.

Both Pis used commit `312a84c258fa1e63ff8692135e86f148b8826cc2`, with matching
application and library SHA256 hashes recorded in each run manifest. The modem
frequency precision and mixer divider carry fixes were active. The modem IF
request remained 2495 MHz and the mixer reference remained 32 MHz. The IF is
outside the modem's specified fine-tuning range; these results characterize
that existing configuration and should not be transferred to a different IF
or conversion region without validation.

Each uncorrected sweep used harmonic orders 1, 3, 5, 7, 1, with receiver requests
10 and 20 kHz above each reference. Each capture had 75 seconds of preparation
and a scheduled 15 seconds of RX at display-verified 1 MS/s. Decoded interleaved
CS16 IQ was recorded before DSP. The repeated fundamental changed by −8.110 Hz
on board #2 and +0.681 Hz on the original board. Strong peaks followed the
expected receiver tuning shifts; no source-frequency-step or disconnect
identity control was performed during these sweeps.

The analysis estimates carrier frequency in 24 overlapping Hann-window FFTs
of 1,048,576 samples, uses logarithmic three-bin peak interpolation, and records
phase-slope cross-checks. The capture median is used in an unweighted linear
least-squares fit against the register-derived nominal tuner frequency. The
overlapping windows are not independent repeated measurements and do not
provide an absolute calibration uncertainty.

## Corrected validation

Validation used each board's fitted inverse model, with the intended receiver
centre 10 kHz above each source. The error below is
`target + measured_IQ_carrier - source`, including the command's actual tuning
quantization. A separate quantization-adjusted result is retained in JSON.
Each row is a capture median, not a bound on instantaneous error.

| Reference | Original median error | Board #2 median error |
| --- | ---: | ---: |
| 160.7 MHz | −2.109 Hz | −1.594 Hz |
| 482.1 MHz | −2.296 Hz | +3.119 Hz |
| 803.5 MHz | −5.982 Hz | −2.612 Hz |
| 1124.9 MHz | +4.311 Hz | −3.379 Hz |
| 160.7 MHz repeat | +1.242 Hz | −2.645 Hz |
| RMS of five medians | **3.623 Hz** | **2.739 Hz** |

The original board's fundamental repeat changed by +3.351 Hz; board #2's
changed by −1.051 Hz. Board #2's final repeat was delayed by disk recovery:
four validation captures completed before the fifth was rejected for
insufficient free space. Older raw files were removed from the Pi only after
their sizes and SHA256 hashes matched local archives. A separate continuation
captured the missing repeat and restored ownership of the completed files.
The original board's sweep helper subsequently added a full-sweep free-space
check and ownership restoration on exit.

All completed captures had no ADC rail samples, reported FIFO drops, failed
reads or synchronization errors. Zero-read timeout messages remain recorded;
full sample continuity is not certified. Signals moved by several Hz to tens
of Hz within captures, especially at higher harmonics. For example, the
corrected 1124.9 MHz window estimates span approximately −39 to +16 Hz between
their fifth and ninety-fifth percentiles on the original board, and −45 to
+16 Hz on board #2. The small median errors therefore validate the model's
direction and scale without establishing a ±6 Hz accuracy specification.

## Evidence and reproduction

`runs/` preserves all seven run manifests and analyses, per-capture metadata,
compressed application logs, and the failed final-capture metadata. The
[raw archive index](raw-iq-archives.json) records the sizes, SHA256 hashes and
archive paths of all 32 completed raw captures. Large raw IQ files are excluded
from Git and remain under the indexed local `build/` paths. The index records
which older Pi copies were removed; it is a snapshot of archive state at this
commit, not an automatic retention policy.

`tools/` preserves the exact capture and analysis scripts, including the
capture harness and preload source. The archived capture scripts retain
historical Pi paths and board/hash guards. Stage them under
`/home/pi/src/cariboulite/build/frequency-calibration-20261203/`, with the
harness and C source under `tools/`. The reconstructed-board scripts originally
used the identical harness under `build/cariboulite-reference-20261202/tools/`;
retain that location or adjust their harness path when reproducing. Run capture
helpers with local sudo authentication after ensuring the radio is idle and
the correct source is connected. They perform RX only and do not install
calibration or write EEPROM.

With Python and NumPy, rerun the analysis against raw archives locally:

```sh
python3 docs/baselines/20261203-hif-affine-calibration/tools/analyze-harmonic-sweep.py build/frequency-calibration-20261203/original-harmonic-sweep-20261203T204525Z
python3 docs/baselines/20261203-hif-affine-calibration/tools/analyze-affine-validation.py build/frequency-calibration-20261203/original-affine-validation-20261203T211514Z
```

The production capture harness now sends the menu's hexadecimal divider keys
(`4`, `2`, `1` for 1, 2, 4 MS/s) and verifies the displayed rate before capture.
It also records the harness hash and divider key. The regression test rejects
a rate selection that does not take effect. Archived harness and hook sources
match those used in all seven runs.

Further work is to integrate UUID-associated calibration into production
tuning and status, then validate temperature/restart repeatability, other
frequencies and conversion regions, and TX independently. This record supplies
measured RX coefficients for the tested configuration, not a global board
calibration.
