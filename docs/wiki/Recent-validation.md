# Recent bench validation

Reviewed 19 December 2026. These are dated conducted bench results, with source revisions, settings, per-point statistics and verification records retained in the repository. Calibration persistence and RF frequency accuracy are separate checks; see [frequency calibration](https://github.com/Habraken/cariboulite/wiki/Frequency-calibration).

## Reconstruction #3 on pi4f — 16 December

The original on pi0a and reconstruction #3 on pi4f passed three repeated five-second NBFM measurements in each direction at **430.100 MHz**, matched **1 MS/s**, **0 dBm requested TX power** and **nominal 80 dB attenuation**. The signal was a 1 kHz tone, amplitude 0.4, with a 2500 Hz deviation setting.

| Direction | Mean RSSI (dBm) | Mean SINAD (dB) | Repeat SINAD range (dB) |
| --- | ---: | ---: | ---: |
| Original → #3 | −85.18 | 25.25 | 25.10–25.46 |
| #3 → original | −86.11 | 24.83 | 24.60–24.95 |

All receiver snapshots had valid SINAD estimates. No RX/TX transport-counter increments/resets were recorded in the retained measurement windows. Both radios confirmed IDLE/unkey on shutdown and released SMI. pi4f's source matched pi0a at `ef9aee9`; its matching Pi 4 kernel/SMI module was retained and board #3's EEPROM was not rewritten.

[Full report, plans, raw logs and independent verification](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/baselines/20261216-board3-pi4f-430p1-reciprocal/README.md). This validates one frequency, rate and mode; it is not an absolute power/frequency measurement or an RF09 test.

## QO-100 operating-segment NBFM sweep — 14 December

Original ↔ reconstruction #4: **123 points per direction**, **246 total**, 1 MS/s, 0 dBm requested, nominal 80 dB conducted HiF attenuation. CW allocations used 1 kHz steps, with 5 kHz steps in the digital, SSB and mixed allocations.

Both directions passed independent verification, every point had valid SINAD, and no transport flags were recorded. SSB allocations measured about **23.4–25.5 dB SINAD**. The lower CW edge and 2400.045–2400.055 MHz showed weaker response. #4's LED1-off image was verified.

[Report, labelled plots and per-point results](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/baselines/20261214-qo100-bandplan-nbfm/README.md). Allocation labels describe frequencies tested with NBFM; these were not satellite contacts or SSB/CW RF spectrum acceptance tests.

## Focused 2.4 GHz reciprocal sweep — 13 December

Original ↔ reconstruction #4: **223 points per direction**, **446 total**. The grid covered 2300–2500 MHz in 1 MHz steps, with 100 kHz detail around 2400 MHz and the 2385/2495 MHz RF-path boundaries. Settings were 1 MS/s, 0 dBm requested and nominal 80 dB conducted attenuation.

All 446 points passed acquisition/transport verification, but SINAD was available at only 178 original→#4 points and 137 #4→original points. Exactly **2400 MHz** showed a roughly **5.5 dB SINAD dip** in both directions; adjacent ±100 kHz points measured roughly 23–25 dB. The link measurements do not identify the component causing the dip. One reverse-direction snapshot outside its scheduled window was retained in raw evidence but excluded from statistics.

[Report, plots, CSVs and verification](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/baselines/20261213-pi0-reciprocal-24ghz-focused/README.md). The same focused grid remains open for #1–#3.

## Reconstructed-board qualification

The [device registry](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/device-calibration-registry.md) and [roadmap](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/ROADMAP.md) retain board-specific status. Reconstructions #1, #2 and #4 have recorded HiF matrix coverage, with their individual exceptions. #4 requires its dedicated UUID-selected LED1-off FPGA image. #3's HiF operation is demonstrated but its RF09/S1G qualification failed; #5 remains blocked by FPGA communication failure in the recorded state.

Follow the [qualification runbook](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/board-qualification-and-calibration.md) to move from functional pilots to full matched-rate/frequency matrices, S1G controls, independently measured frequency calibration and post-reboot checks. RSSI is modem-reported, TX power and attenuation are nominal, and SINAD is an unweighted backend estimate rather than a calibrated sensitivity specification.

Bulk evidence uses [external archive catalogs, checksums and restore instructions](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/evidence/README.md). Compact reports and the small 430.100 MHz test archives remain with their source records.
