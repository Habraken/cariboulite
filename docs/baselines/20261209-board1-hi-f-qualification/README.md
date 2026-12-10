# Reconstruction 1 RF qualification

Reconstruction #1 on pi0b-trixie (UUID
`d8810044-c444-46f4-a548-703412cbf971`) completed reciprocal conducted HiF
tests with the original CaribouLite on pi0a-trixie. The operator confirmed
that a 125 MHz U25 is fitted on #1 and that both HiF ports were connected by
a nominal 80 dB attenuated link. Both radios used 0 dBm requested and reported
TX power, a synthetic 1 kHz NBFM tone and matched sample rates.
[Identity, setup and pilot evidence](pilot-summary.json).

## Frequency and sample rate sweeps

The 430.100 MHz pilots passed all eight rates in both directions. Each
matrix then completed 172 frequencies from 30 MHz through 5999.999 MHz at
all eight rates. Independent checks of raw samples, roles and settings passed
for both matrices. The receiver command audit found zero TX commands. Both
radios were released after each sweep.

| Reconstruction #1 role | Matrix points | Points with numeric SINAD | Transport flags |
| --- | ---: | ---: | ---: |
| RX | 1376 of 1376 | 1368 | 0 |
| TX | 1376 of 1376 | 1320 | 1 |

During the TX sweep, the original board on pi0a recorded one RX playback
underrun at 2050 MHz and 1 MS/s. All DUT TX counters stayed clear in that
window. The sweep finished on 10 December at 01:31 Europe/Brussels. The full
results, raw samples and verification reports are archived locally under
`build/board1-qualification-20261209/`.

## 2050 MHz follow-up on 10 December

The first repeat stopped at RX startup on pi0a because its USB playback
device was absent. The second repeat used the available ALSA loopback.
All 24 paired snapshots were valid, mean SINAD was 16.70 dB, and no
transport counters changed in the measurement window. The independent
snapshot and release checks passed. This repeat covers the RF path and
software playback with ALSA loopback. The original USB playback path
would require its USB device for a like-for-like repeat.

## S1G check on 10 December

The operator moved both ends of the nominal 80 dB link to S1G. Both
directions passed at 430.100 MHz and 1 MS/s using RF09, 0 dBm requested
and reported TX power, and TX-off, carrier and 1 kHz tone settings.
Each direction had 48 verified paired samples across the carrier and
tone windows. No transport counters changed in those windows, and
the receivers issued zero TX commands. Both radios were released.

| Reconstruction #1 role | TX-off median RSSI | Carrier median RSSI | Mean 1 kHz tone SINAD |
| --- | ---: | ---: | ---: |
| RX | −118 dBm | −92 dBm | 26.38 dB |
| TX | −119 dBm | −92 dBm | 27.02 dB |

The original receiver used ALSA loopback. The acquisition archives are
`pi0-board1-rx-s1g-20261210T103737Z` and
`pi0-board1-tx-s1g-20261210T103818Z` under the local qualification directory.
The first attempt was stopped by a controller assertion on rounded status
telemetry. The completed runs checked the rounded display and verified the
full-precision tone settings separately from the command replies.
