# RX and TX frequency calibration

Reviewed 19 December 2026 against `dev-fpga-pa-control` through `24ec84c`. The implementation and per-device measurements are linked below.

## What is implemented

The SDK supports a separate affine frequency model for RX and TX on Full-board **low-converted HiF/RF24**, using a **2495 MHz modem IF** and **32 MHz mixer reference**. Each record includes its own measured frequency bounds, offset and ppm slope and is tied to the board's EEPROM UUID.

The model is:

```text
estimated_actual_hz = offset_hz + nominal_hz × (1 + error_ppm × 1e-6)
corrected_command_hz = (requested_hz − offset_hz) / (1 + error_ppm × 1e-6)
```

This corrects the command sent to the tuner. The SDK preserves the requested RF frequency and uses the forward model to report its estimate after register quantization. Reported “actual” frequency is a model estimate, not a live RF frequency measurement. RX/TX activation retunes when necessary to select the proper direction's correction.

The original and reconstruction #2 RX records cover 160.7–1124.9 MHz; their TX records cover 30.1–1900 MHz. Other records have their own bounds. The installed record is authoritative. **430.100 MHz is inside the recorded bounds for the original and reconstruction #3.** Unsupported ranges/configurations use nominal tuning.

## EEPROM storage and startup

Normal SDK initialization reads already-bound `/sys/bus/i2c/devices/*-0050/eeprom` devices. It requires two identical reads, valid HAT atom lengths/sequences/CRCs, the expected UUID and a supported record. Multiple matching calibrated devices are rejected. The loader neither creates I2C devices nor writes EEPROM; missing or inaccessible calibration leaves nominal tuning in effect. Production initialization keeps calibration disabled.

Prepared Pi deployments use `cariboulite-eeprom.service` to bind the known HAT EEPROM through `at24` and grant the `i2c` group read access. This service is a deployment prerequisite on those hosts, not something to assume every installer or old image already provides. The SDK and clients must be rebuilt together because their radio/system structures changed.

On a prepared host:

```sh
systemctl is-active cariboulite-eeprom.service
systemctl is-enabled cariboulite-eeprom.service
```

Check startup logs for the current board UUID:

```text
Loaded EEPROM HiF RX frequency calibration for <board UUID>
Loaded EEPROM HiF TX frequency calibration for <board UUID>
```

`No usable EEPROM frequency calibration; using nominal tuning` indicates that correction was not loaded. A valid startup record still applies only within that direction's measured bounds and supported tuner configuration.

## SDR++, Soapy and other clients

Correction is applied in the CaribouLite SDK tuning path, rather than in one radio application's UI. The updated CaribouLite Soapy module calls that path, so **SDR++ using the CaribouLite Soapy source, including `sdrpp --server`, receives the RX correction automatically** when its radio process can read the calibration and uses the rebuilt module.

On 16 December, pi4f's native SDK, installed SDK and installed Soapy module were rebuilt at the same source revision as pi0a. Board #3's existing RX/TX EEPROM contents were preserved and both records loaded successfully. Restart servers/applications that predate an update or EEPROM change. Keep an additional SDR++ PPM/frequency correction at zero unless deliberately applying a separately measured residual adjustment.

The standalone backend also uses this SDK path. SDK support for TX correction does not itself establish that every Soapy TX workflow has been qualified.

## Recorded board status

| Device | Calibration/persistence evidence | RF qualification limits |
| --- | --- | --- |
| Original | RX and TX EEPROM records verified through the SDK. | Reference board; frequency measurements still have stated reference/setup limits. |
| Reconstruction #1 | Both records verified after reboot. | Post-reboot RX/TX spot checks exceeded the bench frequency-error limits. |
| Reconstruction #2 | Both records verified in EEPROM and through SDK; RX/TX matrices recorded after repair. | Activation included an approximate 430.100 MHz conducted CW spot check. |
| Reconstruction #3 | Provisional RX/TX records verified 12 December; unchanged EEPROM and SDK loading verified on pi4f 16 December. | Accepted for current 430.100 MHz use; earlier 15 Hz bench limit missed. RF09/S1G qualification failed. The 16 December reciprocal NBFM test is functional evidence, not an absolute frequency-accuracy measurement. |
| Reconstruction #4 | Provisional RX/TX records and unprivileged loading verified 13 December; dedicated LED1-off FPGA image. | Bench frequency-limit exceptions and observed drift remain. Manual TX acceptance reported; manual RX acceptance pending in the registry. |
| Reconstruction #5 | No RX/TX records found in the recorded state. | Qualification blocked by FPGA communication failure. |

Calibration compensates a measured static model. It does not establish correction of subsequent warm-up, temperature or aging drift, nor calibrate S1G, ISM boards, direct LO output, receiver sensitivity or TX output power.

## Measure, prepare and verify a board

Follow the [qualification and calibration runbook](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/board-qualification-and-calibration.md) and [EEPROM/SDK procedure](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/flashing/README.md#sdk-loading-and-calibrated-rxtx-tuning). Preserve the board UUID, read and back up the complete EEPROM, use that board's measured RX/TX records, inspect the prepared image, and verify readback and loaded behavior after programming/reboot. The writer is not power-loss atomic; retain its backups and receipts. Do not copy another board's EEPROM or coefficients.

Evidence and implementation:

- [Per-device registry, coefficients and EEPROM hashes](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/device-calibration-registry.md).
- [Tuner arithmetic investigation](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/cariboulite-frequency-tuning-investigation-2026-12-01.md).
- [Calibration parser and correction math](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/software/libcariboulite/src/rx_frequency_calibration.c).
- [SDK tuning and direction handling](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/software/libcariboulite/src/cariboulite_radio.c).
- [Reconstruction #3 reciprocal 430.100 MHz results](https://github.com/Habraken/cariboulite/blob/dev-fpga-pa-control/docs/baselines/20261216-board3-pi4f-430p1-reciprocal/README.md).
