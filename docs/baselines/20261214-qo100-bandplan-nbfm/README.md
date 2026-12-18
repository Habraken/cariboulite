# QO-100 operating-segment conducted NBFM sweep

Both 123-point reciprocal directions completed normally on 14 December 2026. All 246 points passed independent verification. Requested settings were 1 MS/s and 0 dBm through the retained nominal 80 dB HiF link between the original and reconstruction #4.

## Grid

The [AMSAT-DL band plan](https://amsat-dl.org/en/p4-a-nb-transponder-bandplan-and-operating-guidelines/) supplied the frequency allocations. Segment names label the tested frequencies; the test signal was NBFM throughout. Reserved gaps were left unmeasured.

| Allocation | Start MHz | End MHz | Step kHz | Points |
| --- | ---: | ---: | ---: | ---: |
| CW-only | 2400.005 | 2400.040 | 1 | 36 |
| Narrow digital | 2400.040 | 2400.080 | 5 | 9 |
| Digital | 2400.080 | 2400.150 | 5 | 15 |
| SSB lower | 2400.150 | 2400.245 | 5 | 20 |
| SSB upper | 2400.255 | 2400.350 | 5 | 20 |
| Mixed | 2400.365 | 2400.490 | 5 | 26 |

Shared endpoints are measured once and included in both adjacent segment summaries: 123 distinct frequencies per direction.

## Results

Power and attenuation are nominal. RSSI and SINAD describe the complete conducted link. SINAD is the backend 1 kHz estimate over 300–3000 Hz.

| Allocation | Original → #4 median RSSI dBm | SINAD range dB | #4 → original median RSSI dBm | SINAD range dB |
| --- | ---: | ---: | ---: | ---: |
| CW-only | -97.06 | 7.14–24.85 | -96.48 | 8.96–25.32 |
| Narrow digital | -97.00 | 14.83–24.77 | -96.25 | 16.19–25.26 |
| Digital | -97.12 | 24.58–25.06 | -96.62 | 25.08–25.51 |
| SSB lower | -97.08 | 23.41–25.10 | -96.50 | 25.32–25.49 |
| SSB upper | -97.17 | 24.98–25.12 | -96.48 | 25.42–25.54 |
| Mixed | -97.10 | 24.59–25.13 | -96.46 | 25.41–25.57 |

Numeric SINAD was available at 123/123 original → #4 points and 123/123 reverse points. Unavailable readings, if any, remain blank.

[Band-plan plot](qo100-bandplan-rssi-sinad.png) · [CW-segment detail](qo100-cw-segment-detail.png) · [Summary JSON](summary.json)

### Lower CW edge

| MHz | Original → #4 SINAD dB | #4 → original SINAD dB |
| ---: | ---: | ---: |
| 2400.005 | 7.14 | 8.96 |
| 2400.006 | 7.24 | 10.69 |
| 2400.007 | 9.59 | 13.46 |
| 2400.008 | 22.15 | 21.89 |
| 2400.009 | 22.05 | 25.16 |
| 2400.010 | 21.74 | 25.19 |
| 2400.020 | 24.68 | 25.28 |

The fine grid resolves recovery from the low-SINAD region near 2400 MHz. This link measurement does not identify which radio or processing stage causes it. A second shared dip occurs around 2400.045–2400.055 MHz in the narrow-digital allocation, reaching 14.83 dB and 16.19 dB in the two directions.

## Method and verification

- Original on pi0a-trixie: UUID `c132d0e7-d7dd-457a-b105-4a5cd97e7e80`.
- Reconstruction #4 on pi0b-trixie: UUID `c2440a8d-3852-4c44-b96f-1b64a962e7dc`.
- HiF / RF24, matching 1 MS/s rates, 0 dBm requested and register-confirmed TX power.
- NBFM with a synthetic 1 kHz tone, amplitude 0.4, deviation setting 2500 Hz. RX noise/carrier squelch, CTCSS and CDCSS disabled.
- Autonomous ten-second slots on NTP-synchronized Pis, 2.5 s settling and 5 s measurement. TX stops locally after each measurement; acquisition does not depend on Ethernet exchanges while keyed.
- At least 15 fresh snapshots per role within the scheduled common window; maximum 0.4 s nearest-sample pairing difference. Out-of-window samples are excluded explicitly and retained in the raw logs.
- SDK/backend source `ef9aee905d6f1f8fa75715f066b63181d55abd8a`, kernel `6.18.65+rpt-rpi-v8`; exact binary/library hashes and full configurations are in the verification records.
- #4 uses the UUID-selected LED1-off image. Startup, idle-transition and shutdown checks are recorded; the FPGA variant clamps LED1 low in all states.

Original → #4: **PASS**, 123/123 points, 0 transport-flagged windows, 0 out-of-window samples excluded. Both nodes finished normally and confirmed IDLE/unkey on release.
#4 → original: **PASS**, 123/123 points, 0 transport-flagged windows, 0 out-of-window samples excluded. Both nodes finished normally and confirmed IDLE/unkey on release.

- Original → #4: [plan](original-to-board4/plan.json), [CSV](original-to-board4/results.csv), [verification](original-to-board4/verification.json).
- #4 → original: [plan](board4-to-original/plan.json), [CSV](board4-to-original/results.csv), [verification](board4-to-original/verification.json).

## Replot and raw evidence

With Python, Matplotlib and NumPy installed:

```sh
python3 docs/baselines/20261214-qo100-bandplan-nbfm/plot.py
```

Acquisition and verification sources are retained under `methods/`, with their original bench-specific host/UUID guards and scratch-directory layout. Review those paths before reuse.

Bulk role archives remain outside Git. [raw-archives.json](raw-archives.json) records their SHA-256 object names, retained Mac build paths and original Pi run directories. Runtime archives were never Git blobs; null Git blob IDs are intentional.

The external archive root is `/Users/janhabraken/Archives/cariboulite-evidence`. Follow the [archive guide](../../evidence/README.md), using this catalog, to verify or restore. Restoration recreates the logical `docs/baselines/20261214-qo100-bandplan-nbfm/raw/` paths in a fresh destination. Original copies remain on the Mac and both Pis.
