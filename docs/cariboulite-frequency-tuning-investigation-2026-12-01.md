# CaribouLite frequency tuning investigation — 1 December 2026

## Outcome

The low-frequency HiF path uses a mixer LO minus a fixed modem IF. It is not direct tuning of the modem at 100–200 MHz. Source inspection and isolated C arithmetic tests identify a deterministic modem frequency-return precision defect, an unsafe mixer fractional-rounding edge case, and an IF selection outside the modem's specified fine-tuning range. None alone has been shown to explain all the measured offsets. The initial investigation changed no production software, installed radio binaries, board calibration or EEPROM contents. The arithmetic implementation follow-up below records subsequent source changes.

## RF conversion and clocks

`software/libcariboulite/src/cariboulite_radio.c:839` implements the shared RX/TX frequency setter. For a Full board:

| Requested tuner frequency | Modem setting | Mixer relationship |
|---|---|---|
| Below 2385 MHz | Fixed requested IF = 2495 MHz | LO = returned modem IF + requested RF; returned RF = LO − returned IF |
| 2385 MHz to below 2495 MHz | Requested RF directly | Mixer bypass |
| 2495 MHz and above, below upper endpoint | Fixed requested IF = 2385 MHz | LO = requested RF − returned modem IF; returned RF = LO + returned IF |

These are the current code's ranges, not a claim that the modem is specified across the entire bypass range. In the 100/150/200 MHz tests, the software reports IF 2,494,999,808 Hz and mixer LOs near 2.595/2.645/2.695 GHz. The capture logs confirm the same branch and 32 MHz reference selection in every case.

`cariboulite_radio_find_best_ref_freq()` unconditionally returns 32 MHz; the following heuristic for choosing 26 versus 32 MHz is unreachable. `cariboulite_radio_ext_ref()` asks the AT86RF215 CLKO pin for that clock and tells the mixer to assume exactly 32,000,000 Hz. This is not a measurement of its actual frequency. The AT86RF215 datasheet says its CLKO and RF synthesizers derive from the external 26 MHz crystal/TCXO. There is no per-board measured reference correction in these tuning functions.

The `actual_rf_frequency`, `rf_frequency_error` and log `Set:` fields are calculated from divider arithmetic; they do not measure physical RF accuracy.

## Proven modem precision defect

`at86rf215_radio_get_frequency()` in `src/at86rf215/at86rf215_radio.c` chooses fine mode and calculates:

```
N = floor((requested_IF − 2366 MHz) × 65536 / 26 MHz)
nominal_IF_from_registers = 2366 MHz + N × 26 MHz / 65536
```

However, it stores the resulting Hz value in a `float` before returning `double`. For the 2495 MHz request:

| Quantity | Value |
|---|---:|
| Programmed N | 325159 |
| Register-derived nominal IF | 2,494,999,847.412109375 Hz |
| Returned IF after float rounding | 2,494,999,808 Hz |
| Return minus register-derived nominal | −39.412109375 Hz |

The mixer is programmed using the rounded return value. At a requested 100 MHz it programs a nominal LO of 2,594,999,809.265136719 Hz. Subtracting the nominal IF actually encoded by the modem registers gives **99,999,961.853027344 Hz**, while the driver reports **100,000,001.265136719 Hz**. The report differs from the register-derived centre by +39.412109375 Hz. The same discrepancy applies at the six capture tunings. These are ideal reference-clock calculations, not measurements of the physical IF.

Thus the modem's approximately 397 Hz tuning step is mostly compensated by the mixer, but the float return loses the precise IF needed for that compensation. This contributes about +39.4 Hz to a nominal-readback-plus-IQ indicated error with normal low-band spectrum orientation. It does not explain the entire 400–500 Hz result or its frequency dependence. `at86rf215_setup_channel()` also converts the return to `int64_t`, losing the remaining fractional Hz even if the float is fixed; a complete correction should preserve the exact nominal frequency through the whole chain.

## Mixer rounding issue: real, but not triggered by these captures

`rffc507x_calculate_freq_params()` in `src/rffc507x/rffc507x.c` splits a divider into integer, 16-bit fractional MSB and 8-bit fractional LSB fields. It rounds the last part before converting to `uint8_t`. Near a carry boundary, rounding 255.75 gives 256, outside the representable range of that type. The cast is not a safe carry operation; the code also calculates its returned frequency separately by rounding the whole divider.

A correct implementation should round one full fixed-point divider, split that same integer into all programmed fields with carry propagation, and derive its frequency return from those fields. Boundary tests must include carries between LSB/MSB and fractional/integer parts.

For all six 100/150/200 MHz capture tunings, the existing programmed mixer fields and returned mixer frequency agree in the arithmetic reproduction. Do not attribute these measurements to this edge case. The hypothetical zero-low-byte, missing-carry result can be about 977 Hz wrong for some divider configurations, but actual behaviour of the out-of-range conversion is not portable.

## Modem IF outside specified fine-tuning range

The AT86RF215 datasheet, section 6.3.2, fine mode 3, specifies 2400–2483.5 MHz, N = 85700–296172, and explicitly does not guarantee proper PLL behaviour outside that range. Our fixed request of 2495 MHz uses N = 325159. The other fixed IF, 2385 MHz, is below that specified range too. Software currently permits 2366–2550 MHz in its channel selector, which is wider than the specified range.

This is a concrete specification concern, not proof that the PLL introduces the measured offset. A reported lock does not establish frequency accuracy. Test a documented in-range fixed IF before calibrating around the existing behaviour. Change a dedicated experimental IF value rather than changing the band-boundary constants: those constants also control bypass and spectrum orientation elsewhere.

## CW and IQ interpretation

CW reception intentionally requests a physical tuner offset of normally +12.5 kHz and digitally removes it before the CW filter and BFO. Below the bypass region, the application's effective spectrum is normal after conversion/SMI handling. `am_demod.c` then adds the selected positive listening pitch (600 Hz in the user's test).

Consequently, for the near-centre positive-frequency audio branch in this test, a radio display 500 Hz above source nominal gives approximate indicated error = audio tone − 600 + 500 Hz. The manual results give +431/+486/+526 Hz at 100/150/200 MHz. Small errors from exact programmed tuner quantization, audio clock accuracy and source movement are not accounted for by that shortcut. Agreement with raw IQ is a useful cross-check, not an independent absolute-frequency calibration.

## Measurements and interpretation

| Nominal source | IQ indicated error | Later RSP indication | IQ minus RSP | Manual CW indicated error |
|---|---:|---:|---:|---:|
| 100 MHz | +439.46 Hz | +5 Hz | +434.46 Hz | +431 Hz |
| 150 MHz | +469.98 Hz | +10 Hz | +459.98 Hz | +486 Hz |
| 200 MHz | +545.30 Hz | +10 Hz | +535.30 Hz | +526 Hz |

RSP2pro correction remains −0.885 ppm. Readings are not simultaneous; neither source repeatability nor residual RSP error has been independently established. No per-board correction is justified yet.

A shared reference clock error alone does not automatically produce a large fixed IF-related offset: if modem IF and mixer LO have the same fractional error, subtraction largely cancels their GHz terms and leaves an RF-proportional error. An approximately fixed offset would require another contribution, such as the proven numerical mismatch or a differential effective frequency error. The possibility of such differential error is a hypothesis, not a demonstrated independent second oscillator.

## Verification performed

The standalone reproduction extracts the current production arithmetic functions, compiles them, and checks their divider-derived results without opening any radio device. Mac runs with `-O2` and with `-O3 -ffast-math -fno-math-errno`, and a pi0b ARM run with the latter flags reproduce the 39.412109375 Hz discrepancy and confirm mixer field/return agreement for all six capture tunings. The edge-case rounding check deliberately avoids executing the undefined out-of-range cast.

Local evidence: `build/frequency-tuning-investigation-20261201/reproduce.py`, generated `reproduce.c`, and `results.txt`. The generated C check is also staged on pi0b under `build/cariboulite-reference-20261201/tuning-arithmetic-reproduce.c`. Production source under investigation remains unchanged.

## Next implementation and hardware checks

1. Fix modem frequency precision end to end and mixer fixed-point carry handling with register-reconstruction regression tests. Keep these deterministic fixes separate from oscillator calibration.
2. Compare the old fixed IF against an in-spec IF in an isolated experimental build at the same RF and source connection. Record registers, reference selection, lock state and raw IQ; preserve current binaries for comparison.
3. Compare 32 MHz and 26 MHz mixer reference options without assuming either is faulty. Because source drift is possible, alternate configurations and repeat settings rather than measuring each only once.
4. If needed, use an independently verified source in the modem's specified bypass band or S1G band to estimate modem/clock error without external mixer subtraction. A harmonic can be useful only after identifying it and verifying adequate level.
5. Refit and validate per-board correction only after deterministic errors are removed and RX/TX conversion regions have been checked. Preserve board UUID and unrelated EEPROM data when storage is eventually implemented.

## Sources

- Local production source: `src/cariboulite_radio.c`, `src/at86rf215/at86rf215_radio.c`, `src/at86rf215/at86rf215.c`, `src/rffc507x/rffc507x.c`, `src/rx_pipeline.c`, `src/radio_profile.c`, `src/am_demod.c`, relative to `software/libcariboulite`.
- [Microchip AT86RF215 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/atmel-42415-wireless-at86rf215_datasheet.pdf), sections 4.4 and 6.3.2; local copy in `docs/datasheet/Atmel-42415-WIRELESS-AT86RF215_Datasheet 2.pdf`.
- Capture evidence and cross-checks under `build/cariboulite-reference-20261201/`.

## Arithmetic implementation follow-up

The modem fine-mode return now stays in double precision. A new `at86rf215_setup_channel_exact()` returns its nominal fractional-Hz value, and all five paths in the main radio frequency setter use it. The original `int64_t at86rf215_setup_channel()` remains as a wrapper, preserving the existing binary calling convention for other clients. This removes both the float loss and the integer truncation from mixer tuning.

The mixer now rounds a single 64-bit fixed-point divider and extracts its integer, fractional MSB and fractional LSB fields from that value. Its nominal-frequency return uses the same divider. Carry propagation therefore happens before splitting, without an out-of-range byte cast.

Regression files: `software/libcariboulite/tests/test_frequency_arithmetic.c` and `.py`. The tests compile the real modem and mixer drivers with mocked SPI, reconstruct frequencies from captured modem register writes and actual mixer register fields, cover both converted RF regions, and check byte/fraction/integer carries for 26/32 MHz references and all LO output dividers. Assertions are compiled without fast-math; drivers are checked with strict math, production fast-math and targeted arithmetic sanitizers. The arithmetic suite passes on pi0b. The sanitizer mode intentionally excludes the pre-existing unaligned SPI stores; no change to SPI serialization is part of this patch.

The existing broader `test_radio_profile.py` fails its assertion at line 39 about rejected RX sample rates, both in the isolated fixed-source build and the unchanged pi0b checkout. Neither the radio-profile implementation nor its tests were changed here.

IF values, reference-clock selection, firmware, EEPROM and calibration coefficients are unchanged. The fixes remove deterministic software discrepancies; physical frequency accuracy still requires a repeat measurement.

The shared SDK, static SDK and `cariboulite_test_app` also build successfully on pi0b in `/home/pi/src/cariboulite/build/arithmetic-fix-check-20261201/build`. Both the legacy and exact modem symbols are exported. The optional Soapy module was disabled for this build; existing IIR dependency and generated firmware headers were copied from pi0b's unchanged checkout into the isolated source tree. No system installation or activation was performed. Build and passing arithmetic-test logs are retained locally under `build/frequency-tuning-investigation-20261201/`.

### RF follow-up and acceptance

The isolated arithmetic-fixed build measured mean indicated offsets of +491.39 Hz at 200 MHz and +354.05 Hz at 100 MHz, compared with earlier +545.30 Hz and +439.46 Hz. These reductions are directionally consistent with the precision correction, but differ from its predicted −39.41 Hz effect. The recordings were separated in time. The user confirmed waiting for the generator to centre before starting measurements, while also observing intermittent GNSS lock. Stability over the complete paired captures was not independently logged. These RF observations therefore support the change but do not isolate its exact physical effect.

The user accepted proceeding with the independently verified arithmetic fixes on this basis and requested their commit. Oscillator calibration, IF changes and EEPROM writes remain separate work.
