# CaribouLite device and frequency calibration registry

The EEPROM UUID identifies the individual board. Hosts listed here are from
verification records. Use the [qualification and calibration runbook](board-qualification-and-calibration.md)
to identify a device and add its results.

| Device | EEPROM UUID | Recorded qualification | HiF calibration records |
| --- | --- | --- | --- |
| Original | `c132d0e7-d7dd-457a-b105-4a5cd97e7e80` | Reference for reciprocal Pi Zero tests | RX and TX verified in EEPROM and through SDK on `pi0a-trixie` |
| Reconstruction #1 | `d8810044-c444-46f4-a548-703412cbf971` | [HiF matrices and S1G check verified in both directions](baselines/20261209-board1-hi-f-qualification/README.md) | [Both records verified in EEPROM and through SDK after reboot](baselines/20261210-board1-hif-tx-calibration/eeprom-post-reboot-verification.json) on `pi0b-trixie`. Post-reboot RX and TX exceeded the frequency error limits. |
| Reconstruction #2 | `36b67ac4-b313-4369-99bd-4b3e09caabfa` | [RX matrix](baselines/20261123-pi0-board2-rx-frequency-rate-sweep/REPORT.md) and [TX matrix](baselines/20261123-pi0-board2-tx-frequency-rate-sweep/REPORT.md) after repair | RX and TX verified in EEPROM and through SDK on `pi0b-trixie` |
| Reconstruction #3 | `f23c0015-fd1b-47b7-8314-f5c9e7de0ea7` | RF24 (HiF) operational. RF09 (S1G) qualification failed. [Bench results](../ROADMAP.md) | Provisional HiF RX and TX records programmed and verified through EEPROM and SDK readback on 12 December. Accepted for current 70 cm CW use at 430.100 MHz after a bidirectional pass with the original without retuning either radio. The 15 Hz bench limit was missed. |
| Reconstruction #4 | `c2440a8d-3852-4c44-b96f-1b64a962e7dc` | On 13 December, both 1,376-point HiF matrices and reciprocal S1G controls passed independent verification with LED1 forced low in FPGA. One HiF TX point recorded four RX queue drops on the original. Its 300 MHz, 666.7 kS/s repeat passed with zero new transport errors. [Bench results](../ROADMAP.md) | Provisional RX/TX records programmed on 13 December at Jan’s request despite bench-limit exceptions. Two EEPROM readbacks and unprivileged SDK loading verified. Fresh backend loaded both records. Jan reports all manual TX tests passed, with frequency drift still visible. Aging/temperature are suspected; the cause is unverified. Manual RX acceptance pending. |
| Reconstruction #5 | `b43713d5-7ebf-45ff-b327-aa2e0962c9e2` | DOA. Jan reports no communication with the FPGA as of 13 December. [Earlier qualification](board5-rx-qualification-2026-11-16.md) | Qualification and calibration blocked pending restoration of FPGA communication. No RX or TX calibration record found. |

The reconstruction identities are recorded in the
[board qualification history](board-rx-validation.md) and its
[machine-readable identity associations](baselines/board-rx-identities/associations.json).
Absence of a repository calibration record leaves that board's live EEPROM
calibration status unknown.

## Measured coefficients

These coefficients apply to low converted HiF with a 2495 MHz modem IF and 32 MHz
mixer reference. Offset and ppm describe the physical tuner frequency as
`actual_hz = offset_hz + nominal_hz × (1 + error_ppm × 10⁻⁶)`. The linked
measurement records are the source for programming images and retain the
exact bounds in Hz.

| Device | Direction | Measured range (MHz) | Physical offset (Hz) | Physical error (ppm) | Measured | Source |
| --- | --- | ---: | ---: | ---: | --- | --- |
| Original | RX | 160.7–1124.9 | −272.17146877562885 | −2.151205154463067 | 2026-12-03 | [RX record](baselines/20261203-hif-affine-calibration/original-hif-rx-affine-calibration.json) |
| Original | TX | 30.1–1900 | +3.76282532777633 | −2.1645508803308133 | 2026-12-09 | [TX record](baselines/20261209-original-hif-tx-calibration/original-hif-tx-calibration.json) |
| Reconstruction #1 | RX | 160.7–1124.9 | −264.3563584979958 | −1.6213621573573611 | 2026-12-10 | [RX record](baselines/20261210-board1-hif-rx-calibration/board1-hif-rx-calibration.json) |
| Reconstruction #1 | TX | 30.1–1900 | 0.0 | −1.4766799039334424 | 2026-12-10 | [TX record](baselines/20261210-board1-hif-tx-calibration/board1-hif-tx-calibration.json) |
| Reconstruction #2 | RX | 160.7–1124.9 | −278.4004468204509 | −1.018542574236873 | 2026-12-03 | [RX record](baselines/20261203-hif-affine-calibration/board2-hif-rx-affine-calibration.json) |
| Reconstruction #2 | TX | 30.1–1900 | 0.0 | −1.1005241645771606 | 2026-12-07 | [TX record](baselines/20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json) |
| Reconstruction #4 | RX | 160.7–1124.9 | −301.1978120495326 | −0.8373578706251816 | 2026-12-13 | [Provisional RX record](baselines/board4-qualification-20261212/calibration/eeprom/rx-calibration.json) |
| Reconstruction #4 | TX | 30.1–1900 | −19.1904314999175 | −0.8638068595446318 | 2026-12-13 | [Provisional TX record](baselines/board4-qualification-20261212/calibration/eeprom/tx-calibration.json) |

## EEPROM verification

| Device | Both records verified | Full EEPROM SHA-256 | RF verification after activation |
| --- | --- | --- | --- |
| Original | 2026-12-09 | `c2b7252a6a4bb0ec72f0cbd7b900cc07c2171874c926275ac08ccd208a39eae9` | Temporary corrections were RF validated before programming. The activation record verifies EEPROM and SDK readback. |
| Reconstruction #1 | 2026-12-10 | `9c9f8a06db12455b95c0b6f25010e701377c084200ebd9fa758d3fd1cf2aa205` | [Post-reboot RX spots](baselines/20261210-board1-hif-rx-calibration/postreboot-rx-validation.json) and [TX spots](baselines/20261210-board1-hif-tx-calibration/postreboot-tx.jsonl) exceeded the bench limits. The operator [observed the same RX frequency steps on the RSP2pro](baselines/20261210-board1-hif-rx-calibration/rx-drift-30min-20261210.json). The [TX comparison](baselines/20261210-board1-hif-tx-calibration/postreboot-paired-comparison.json) verified the expected direction and approximate size of the applied correction. |
| Reconstruction #2 | 2026-12-07 | `c91be70dfffd2dda0c9ef247bf11b9c58853369f0d67ae205337156b54ff3eb2` | One approximate 430.100 MHz conducted CW spot check after programming, in addition to EEPROM and SDK readback. |
| Reconstruction #4 | 2026-12-13 | `62d588973104ac224334a429285e4f139a7d9d05fcadca26422f17a6c744606a` | [Two EEPROM readbacks and unprivileged SDK loading verified](baselines/board4-qualification-20261212/calibration/eeprom/activation-verification.json). Fresh backend loaded both records and started/stopped RX with LED1 off. Jan reports successful manual TX tests with continuing frequency drift. Manual RX acceptance pending. |

For each new run, retain the device UUID, physical label and variant,
qualification report, source calibration JSON for both directions, measurement
date, measured bounds, programming date, EEPROM hash, writer/readback receipt
and post-reboot RF verification. Update the device by UUID and keep earlier
records in dated baseline directories when a calibration changes.
