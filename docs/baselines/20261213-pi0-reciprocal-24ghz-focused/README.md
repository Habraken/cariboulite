# Original / reconstruction #4 — focused 2.4 GHz NBFM sweep

Both 223-point directions completed normally on 13 December 2026. Independent verification passed all 446 points, with zero RX or TX transport-counter increases or resets in the retained measurement windows. Both radios confirmed IDLE/unkey at shutdown and no radio-owning process remained. #4 used its dedicated LED1-off firmware; all recorded idle LED checks and the shutdown readback were low.

## Setup

- Original: pi0a-trixie, UUID `c132d0e7-d7dd-457a-b105-4a5cd97e7e80`.
- Reconstruction #4: pi0b-trixie, UUID `c2440a8d-3852-4c44-b96f-1b64a962e7dc`.
- HiF / RF24 on both ends, nominal 80 dB conducted coax link confirmed by the operator.
- Matched 1 MS/s RX/TX, 0 dBm requested and register-confirmed TX power. Power and attenuation are nominal.
- NBFM: synthetic 1 kHz tone, amplitude 0.4, deviation setting 2500 Hz. Noise/carrier squelch, CTCSS and CDCSS disabled for RX measurements.
- Grid: 2300–2500 MHz in 1 MHz steps; 2399–2401 MHz in 100 kHz steps; ±100 kHz around the 2385 and 2495 MHz RF-path boundaries. 223 distinct frequencies per direction.
- Ten-second local slots, 2.5 s settling and 5 s measurement. At least 15 fresh snapshots per role required.
- SDK/backend source commit `ef9aee905d6f1f8fa75715f066b63181d55abd8a`. Both hosts had identical SDK and backend binary hashes, recorded in each verification report.
- Kernel `6.18.65+rpt-rpi-v8`; matching SMI module built and installed after the PiOS update. Existing 2/2/3 module configuration retained. Module SHA-256: `8100bb13cf81836290897c6be299bd29a8ef68fe8e0f916f169af7939273ec7d`.

## Results

RSSI and SINAD describe the complete conducted link. SINAD is the backend 1 kHz estimate over 300–3000 Hz. Unavailable estimates remain blank and are excluded from numeric ranges.

| Direction | Points | Points with SINAD | RSSI range (dBm) | Valid SINAD range (dB) |
| --- | ---: | ---: | ---: | ---: |
| Original TX → #4 RX | 223 | 178 | -105.29 to -82.25 | 1.12 to 25.12 |
| #4 TX → original RX | 223 | 137 | -99.21 to -86.42 | 4.42 to 23.98 |

[Full sweep plot](reciprocal-24ghz-rssi-sinad.png) · [2400 MHz detail](reciprocal-2400mhz-detail.png) · [Machine-readable summary](summary.json)

Both directions show a pronounced dip at exactly 2400 MHz. Adjacent samples at ±100 kHz have substantially higher SINAD. These measurements do not identify which part of the link causes the dip.

| MHz | Original → #4 RSSI (dBm) | SINAD (dB) | #4 → original RSSI (dBm) | SINAD (dB) |
| ---: | ---: | ---: | ---: | ---: |
| 2399.9 | -97.75 | 25.08 | -96.83 | 22.88 |
| 2400.0 | -97.79 | 5.52 | -97.71 | 5.58 |
| 2400.1 | -97.92 | 24.69 | -96.83 | 23.04 |

## Acquisition and verification

Live-SSH preflights were abandoned after pi0a’s r8152 USB-Ethernet adapter timed out/reset during TX. A local pilot retained usable data, verified independently, and pi0a was rebooted. The two complete runs above then used autonomous local capture and local TX stop deadlines; their RF windows did not depend on Ethernet exchanges.

Both clocks were NTP synchronized at startup. Verification checks identity, source commit, RF24/NBFM settings, 1 MS/s, 0 dBm readback, test tone, disabled squelch/tone controls, strictly fresh snapshots, a maximum 0.4 s nearest-sample pairing difference, complete frequency coverage and radio release.

One reverse-direction RX snapshot at 2475 MHz was fetched 0.225 s after the planned measurement window ended. It is retained in the raw log and excluded from derived statistics. That point retains 23 valid RX snapshots; all pairing and minimum-sample criteria still pass. No other window-edge samples were excluded.

- Original → #4: [plan](original-to-board4/plan.json), [results CSV](original-to-board4/results.csv), [verification](original-to-board4/verification.json).
- #4 → original: [plan](board4-to-original/plan.json), [results CSV](board4-to-original/results.csv), [verification](board4-to-original/verification.json).

Acquisition and verification sources are preserved in `methods/`. They retain bench-specific host/UUID guards and the original scratch-directory layout. Review those guards and paths before reusing them.

## Replot and recover raw evidence

With Python, Matplotlib and NumPy installed, run from the checkout root:

```sh
python3 docs/baselines/20261213-pi0-reciprocal-24ghz-focused/plot.py
```

Bulk role archives stay outside Git. [raw-archives.json](raw-archives.json) records their SHA-256 object names, sizes, retained Mac build paths and original Pi run directories. The archives contain both the local node samples/progress and the backend status/command logs. Runtime payloads were never Git blobs, so their catalog Git blob IDs are null.

The archive root is `/Users/janhabraken/Archives/cariboulite-evidence`. To verify or restore, use the [external evidence archive guide](../../evidence/README.md) with this catalog. Restore recreates the logical `docs/baselines/20261213-pi0-reciprocal-24ghz-focused/raw/` paths in a new destination. The source copies remain on the Mac and both Pis.

This is the original/#4 subset of the focused-sweep roadmap item. #1, #2 and #3 still need the same grid. QO-100 USB/LSB/CW TX spectrum acceptance remains open.
