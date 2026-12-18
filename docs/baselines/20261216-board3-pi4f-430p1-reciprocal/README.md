# Reconstruction #3 reciprocal 430.100 MHz check — 16 December 2026

Both directions passed three repeated five-second measurement windows after 2.5 seconds of settling. Each radio stopped cleanly and released its device. No transport errors were recorded in the measurement windows, and every receiver snapshot had a valid SINAD estimate.

| Direction | Mean RSSI (dBm) | Mean SINAD (dB) | Repeat SINAD range (dB) |
| --- | ---: | ---: | ---: |
| Original → #3 | -85.18 | 25.25 | 25.10–25.46 |
| #3 → original | -86.11 | 24.83 | 24.60–24.95 |

## Setup

- Original: pi0a-trixie, 192.168.6.69, UUID `c132d0e7-d7dd-457a-b105-4a5cd97e7e80`.
- Reconstruction #3: pi4f-trixie, 192.168.6.163, UUID `f23c0015-fd1b-47b7-8314-f5c9e7de0ea7`.
- User-confirmed nominal 80 dB conducted link, RF24/HiF, requested RX/TX frequency 430.100 MHz.
- NBFM, matched 1 MS/s rates, 0 dBm requested and register-confirmed TX power, 1 kHz tone amplitude 0.4, deviation setting 2500 Hz.
- Both stored per-board RX/TX calibrations loaded by the SDK. No manual frequency correction or retuning between repeats.
- Noise/carrier squelch, CTCSS and CDCSS disabled. Null audio playback; SINAD is the backend's 1 kHz estimate over 300–3000 Hz.
- Both checkouts `ef9aee905d6f1f8fa75715f066b63181d55abd8a`. Exact binary/library hashes and kernel versions are retained in each verification record.

## Method and evidence

Local acquisition nodes used synchronized ten-second slots and stopped TX locally after each measurement; transmission did not depend on a live SSH connection. Independent analysis required at least 15 fresh snapshots per radio inside each shared five-second window, strictly increasing snapshot sequences, matching board identities/settings, no RX-side TX commands, and at most 0.4 s nearest-sample pairing difference. No samples were excluded. RX/TX transport counters were checked for increments and resets. Raw status and command logs confirm final IDLE with TX stopped, with no cleanup warnings.

Each direction folder retains the plan, per-repeat results, independent verification, launch schedule and both raw host archives. `SHA256SUMS.txt` fingerprints the retained files. Collection scripts remain under `build/430mhz-board3-20261216/`; original raw logs also remain on the Pis under `~/src/cariboulite/build/pi0-sweeps/` using the run names in the launch records.

This is a brief conducted NBFM functional check at one frequency and sample rate. It does not measure absolute output power, independently establish the attenuation or frequency accuracy, or qualify other frequencies, rates, modes or RF09/S1G.
