# CaribouLite development roadmap

Originally recorded from Jan's backlog on 16 September 2026. Updated on
13 December 2026 against `dev-fpga-pa-control` at `1957147`, including
the current bench results and local LED1 firmware changes. The original
item numbers remain the tracking identifiers. A checked item records a
completed deliverable or check within the scope of its evidence. See the
[progress review](#progress-review--2026-12-13) for a summary of milestones A–I.

## Frequency calibration and bench follow-up

The SDK loads separate UUID-bound RX and TX EEPROM records and applies
correction within their measured low-converted HiF bounds. The measured ranges
are 160.7–1124.9 MHz for RX and 30.1–1900 MHz for TX on the original board and
reconstructions #1, #2, #3 and #4. The records use a 2495 MHz modem IF and 32 MHz mixer
reference. The [device calibration registry](docs/device-calibration-registry.md)
links coefficients, provenance, readbacks and post-activation results. The
[qualification and calibration runbook](docs/board-qualification-and-calibration.md)
covers RF measurements, EEPROM backup, programming and verification.

### Board status — 13 December 2026

| Board | HiF qualification | Frequency correction and operating status | Next unfinished work |
| --- | --- | --- | --- |
| Original | Bench reference for reciprocal tests | RX/TX EEPROM records verified. Operational on RF24. | Extended frequency-region and station acceptance work. |
| Reconstruction #1 | Both 1,376-point matrices complete. S1G passed in both directions. | RX/TX EEPROM records verified after reboot. Accepted on the conducted 430.100 MHz setup. Later absolute-frequency checks exceeded bench limits. | Extended frequency-region and station acceptance work. |
| Reconstruction #2 | Both 1,376-point matrices complete after repair. | RX/TX EEPROM records verified. CW checks passed at 430.100 MHz. | Extended frequency-region and station acceptance work. |
| Reconstruction #3 | Both 1,376-point HiF matrices complete. RF09/S1G failed in both directions. | Provisional RX/TX records programmed and verified. Bidirectional CW passed at 430.100 MHz without retuning. Jan accepted RF24 operation for current use. | RF09 fault remains open. Bench frequency-limit exceptions are retained below. |
| Reconstruction #4 | Both 1,376-point HiF matrices verified. S1G passed in both directions. LED1 held low in FPGA. The flagged HiF TX point passed a clean repeat. | Provisional RX/TX records programmed and verified through EEPROM and SDK. Both fits exceeded bench error limits. | Manual TX tests passed. Frequency drift remains observed; RX manual acceptance and drift characterization remain open. |
| Reconstruction #5 | DOA. Jan reports no communication with the FPGA. | Qualification and calibration blocked. | Restore FPGA communication before qualification. |

#4 must use the FPGA image that holds LED1 low throughout all tests and
calibration, including resets and RX/TX transitions. Reload that image after
power loss or FPGA reprogramming. The current image is loaded in volatile
FPGA memory. Full-sweep completion and verification precede calibration.
The [packaged #4 variant](firmware/variants/board4-led1-off/README.md) has its
own image, build manifest and embedded SDK array. Updated SDK builds select it
by #4's UUID, force programming and verify LED1 is off before initialization.
Installed SDK deployment and a cold-start hardware check remain pending.
Compact reports, EEPROM records and the dedicated image are preserved in the
[December qualification archive](docs/baselines/20261213-qualification-evidence.md).

- [x] Implement the UUID-bound EEPROM format, programming and readback tools,
  and direction-specific runtime correction for eligible low-converted HiF
  settings. [SDK loading and calibrated tuning](docs/flashing/README.md#sdk-loading-and-calibrated-rxtx-tuning)
- [x] Measure and validate low-converted HiF RX correction for the original
  board and #2 against a GPS-referenced source. Corrected capture medians had
  RMS errors of 3.623 Hz and 2.739 Hz respectively. Within-capture movement
  was larger. See the [3 December RX baseline](docs/baselines/20261203-hif-affine-calibration/README.md).
- [x] Measure low-converted HiF TX correction for #2 and the original board,
  validate it outside the fit, and verify both EEPROM records through the SDK.
  The corrected TX validation medians had RMS errors of 4.44 Hz for #2 and
  3.77 Hz for the original. The original's 430.100 MHz checkpoint went from
  −927.34 Hz to −1.90 Hz. The [7 December TX record](docs/baselines/20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json)
  and [9 December TX record](docs/baselines/20261209-original-hif-tx-calibration/original-hif-tx-calibration.json)
  retain each fit and its test conditions. The [4 December 50–500 MHz measurements](docs/baselines/20261204-board2-tx-frequency/analysis.json)
  are earlier exploratory evidence for #2.
- [x] Fit and install both records on #1. The Pi rebooted successfully and
  both records passed EEPROM readback and SDK loading. The earlier
  10 December RF spot checks exceeded the absolute frequency-accuracy limits
  used for that measurement session. TX was already outside that limit before
  reboot, and the RSP2pro also showed the observed RX frequency steps. See
  the [calibration registry](docs/device-calibration-registry.md#eeprom-verification),
  [TX spot checks](docs/baselines/20261210-board1-hif-tx-calibration/board1-hif-tx-calibration.json)
  and [RX reference cross-check](docs/baselines/20261210-board1-hif-rx-calibration/rx-drift-30min-20261210.json).
- [x] Confirm clear native CW at 430.100 MHz with #2 transmitting and the
  original receiving after #2's TX record was activated. The earlier
  [relative alignment run](docs/baselines/20261128-cw-receive/README.md) needed
  about +812 Hz of receiver fine tuning on that fixture.
- [x] Repeat conducted playback level measurements on the original and #1
  in both directions. The 11 December run used 430.100 MHz, 1 MS/s and a
  nominal 80 dB HiF link, with both boards' EEPROM corrections active. Based
  on this test, Jan considers #1 calibrated and working as intended on the
  conducted setup. The results informed the
  [shared HiF playback trims](docs/rx-audio-levels.md#shared-hif-defaults--2026-12-11).
- [x] Check native CW at 430.100 MHz from the original to #1 on 11 December.
  With both EEPROM records active, a three-second pulse through the native
  TX modulator used the nominal 80 dB HiF link, 1 MS/s and 0 dBm reported TX
  power. With a 500 Hz filter, 600 Hz listening pitch, 0 dB volume and the
  +12.95 dB HiF CW trim, #1 measured a +21 Hz relative carrier offset, a
  621 Hz audio tone, −22.9 dBFS RMS and −19.8 dBFS peak. The TX writer
  reported zero errors and underruns. Both test processes exited cleanly.
- [x] Check reverse native CW at 430.100 MHz from the original to #2 on
  11 December. After ten minutes powered on, #2 received the same three-second
  native CW pulse with both boards' EEPROM corrections active and the same
  link, power, rate and playback settings as the #1 test. The IQ carrier was
  +50 Hz relative to the receiver's nominal centre, inside the 500 Hz filter.
  The recovered tone measured 644 Hz at −21.2 dBFS RMS and −18.1 dBFS peak,
  about 1.7 dB louder than #1 at the same trim. The receiver Pi's CPU sensor
  read 42.4 °C at startup. TX writer errors and underruns, RX reader errors,
  queue drops, playback underruns and clipped output samples were all zero.
  Both test processes exited cleanly.
  The repeat at 27 minutes powered on also passed. The relative carrier offset
  was +7.5 Hz, the recovered tone was 608 Hz, and the level was −22.0 dBFS RMS
  and −19.0 dBFS peak. The receiver Pi CPU read 46.2 °C. The same counters
  stayed at zero and both test processes exited cleanly.

### Reconstruction #3 results and remaining bench work

- [ ] Repeat reconstruction #2's full reciprocal HiF RX and TX frequency/rate
  sweeps through a nominal 80 dB attenuated link to the original board.
  Match the #1/#3 settings, including 0 dBm requested TX power, the
  172-frequency grid and all eight native rates. Retain the earlier 90 dB
  results and compare RSSI, SINAD and transport counters at matched points,
  including the 1 MS/s comparison.
- [ ] Run additional reciprocal HiF sweeps around 2.4 GHz on the original
  and each operational reconstruction, using the original as the common
  counterpart. Use 1 MS/s, 0 dBm requested TX power, the nominal 80 dB link,
  and the same NBFM tone and receiver settings for each board.
  The planned grid is 2300–2500 MHz in 1 MHz steps, supplemented by
  100 kHz steps from 2399–2401 MHz and points 100 kHz either side of the
  2385 and 2495 MHz RF path boundaries. This gives 223 distinct frequencies
  per direction. Record RSSI, SINAD availability and transport counters,
  and compare matched frequencies in both directions. Keep #4's LED1
  forced off. Run this focused test after the current full HiF qualification
  stage. The USB/LSB/CW TX spectrum measurements under milestone H provide
  the additional mode-specific acceptance evidence.
  On 13 December, the original and #4 completed and independently verified
  all 223 points in both directions at 1 MS/s and 0 dBm, with zero transport
  flags in retained measurement windows and #4's LED1 off. Both directions
  showed a SINAD dip to about 5.5 dB at exactly 2400 MHz, with 23–25 dB at
  the adjacent ±100 kHz points. #1, #2 and #3 remain to be measured on this
  grid. [Results and plots](docs/baselines/20261213-pi0-reciprocal-24ghz-focused/README.md)
- [x] Measure the QO-100 operating segments on the original and #4 using
  the conducted NBFM benchmark at 1 MS/s, 0 dBm and nominal 80 dB HiF
  attenuation. On 14 December, both 123-point directions completed and
  passed independent verification, with valid SINAD at every point and no
  transport flags. CW allocation used 1 kHz steps; digital, SSB and mixed
  allocations used 5 kHz steps. SSB segments measured about 23.4–25.5 dB
  SINAD. The lower CW edge and 2400.045–2400.055 MHz showed weaker response.
  #4's LED1 remained off; actual USB/LSB/CW TX spectrum acceptance remains
  under milestone H. [Results and plots](docs/baselines/20261214-qo100-bandplan-nbfm/README.md)
- [x] Qualify reconstruction #3's HiF operation, install its provisional RX/TX
  corrections and confirm bidirectional CW at 430.100 MHz. Jan accepted this
  scope for current use, with the RF09 failure and bench frequency-limit
  exceptions recorded below. The
  [board runbook](docs/board-qualification-and-calibration.md) defines the
  measurement stages. On 12 December,
  Jan confirmed the specified 125 MHz U25. The uncalibrated HiF RX CW check at
  430.100 MHz measured a +625 Hz relative carrier offset, outside the 500 Hz
  filter. The reverse NBFM TX pilot at 430.100 MHz, 1 MS/s and 0 dBm on the
  nominal 80 dB HiF link passed with 24.3 dB mean SINAD and no new transport
  errors. Both reciprocal HiF matrices subsequently completed all 1,376
  points per direction and passed independent verification with zero
  transport flags. The initial RF09/RF09 check selected the wrong route on
  #3. The physical link connected the original's S1G port to #3's HiF port.
  With the software routes matched to those ports, the 80 dB mixed-link check
  passed at 430.100 MHz and 1 MS/s. Mean SINAD was 24.5 dB from the original
  to #3 and 24.7 dB in reverse, with zero new transport errors.
  After moving only #3's end to S1G, the dedicated RF09/RF09 check failed in
  both directions. Mean tone SINAD was 5.5 dB from the original to #3 and
  3.1 dB in reverse. The forward run missed the carrier threshold. The
  reverse carrier window logged 14 playback-queue drops on the original.
  Both radios released. Record this as a qualification failure associated
  with #3's RF09 port path. The exact component remains unidentified.
  The 12 December HiF RX GPSDO sweep covered 160.7–1124.9 MHz. Two fresh
  validation sets with temporary correction measured 10.1 Hz RMS / 17.5 Hz
  maximum and 9.0 Hz RMS / 17.1 Hz maximum. Both exceeded the 15 Hz maximum
  acceptance limit. The 160.7 MHz source-off control passed with a 51.9 dB
  drop around the pilot carrier. After re-enabling the source, the same
  correction measured 12.0 Hz RMS and a 19.8 Hz maximum at 1124.9 MHz across
  four fresh captures. The provisional correction exceeded the initial
  absolute-frequency bench limits.
  The HiF TX pilot at 430.100 MHz verified RSP2pro correction at 0.0 ppm.
  Two runs followed the commanded 500 Hz step but shifted 31 Hz and 35 Hz
  between repeated readings at the same frequency, exceeding the 25 Hz pilot
  limit. A separate 18-second carrier capture ranged from −404 to −361 Hz
  relative to nominal. Reconstruction #1's accepted TX calibration also had
  within-capture spread (up to 27 Hz in its pilot) and a 17 Hz shift between
  sweep anchors. #3's pilot data gave −379 Hz relative to register readback
  as the provisional 430.100 MHz checkpoint
  (median of five captures, with capture medians from −405 to −364 Hz).
  The full TX sweep then covered 30.1–1900 MHz at 0.0 ppm receiver correction.
  Its opening and closing 430.100 MHz anchors differed by 59 Hz. The
  ppm-only fit (−0.85375 ppm) reduced independent checkpoint error from
  740 Hz RMS to 39.7 Hz RMS, with a 77.7 Hz maximum at 1700 MHz. This
  exceeds the 10 Hz RMS and 15 Hz maximum bench limits. Jan approved loading
  both provisional corrections for manual tests. Two full EEPROM readbacks
  matched the programmed image, and the unprivileged SDK loaded both records
  on pi0b-trixie. Jan then confirmed a bidirectional native CW link between
  the original board and #3 at 430.100 MHz without retuning either radio.
  Jan accepted this result for current 70 cm CW use at the tested frequency.
  Reconstruction #3 joins the original and reconstructions #1 and #2 as
  operational on RF24 (HiF). Its RF09 (S1G) qualification failed, and its
  provisional HiF corrections exceeded the 15 Hz bench error limit.
  Jan observed roughly 20 Hz steps on the SDRconnect waterfall. Reanalysis of
  the 18-second IQ capture in 65.5 ms windows resolved two frequency levels
  12.7 Hz apart after accounting for drift. The 12 transitions varied from
  9.9 to 14.1 Hz and occurred on a one-second cadence, with two three-second
  gaps between transitions. The timing matches the reported GPSDO cadence.
  The capture measures the difference between the transmitter and receiver
  and does not isolate the source of the steps.
- [ ] Add a visible manual RX correction in Hz. Keep nominal frequency and CW
  listening pitch independent of the correction, and report effective tuning
  in the controller and monitor. Add guided carrier alignment using IQ before
  the CW filter. Report signal strength and estimate stability, let the
  operator accept the proposal, and handle weak signals, competing peaks and
  drift. Validate both controls in both directions on the nominal 90 dB link.
  Include tuning and mode changes and preserve the listening gain.
- [ ] Complete reconstruction #4 qualification and calibration against UUID
  `c2440a8d-3852-4c44-b96f-1b64a962e7dc` on `pi0b-trixie`.
  Jan confirmed the correct 125 MHz U25 and an 80 dB HiF-to-HiF link to
  the original on `pi0a-trixie`. The RSP2pro is disconnected during
  qualification.
  Both 430.100 MHz pilots passed all eight native rates with no new transport
  errors. Mean SINAD was 22.7–27.4 dB with #4 receiving and 22.2–27.3 dB
  with #4 transmitting.
  TX startup soft-resets the FPGA, restoring LED1 high in the standard image.
  Writing LED1 low before TX did not hold it low during transmission.
  The dedicated FPGA image ties the LED1 output low through reset and all
  radio states. It passed simulation and routing timing checks and returned
  low in all 38 pilot readbacks. Its SHA-256 is
  `cf82bc850bd78cb255c37e1bc6afe5bbb48ed88c2c087acf2012a3b5935fcaf0`.
  Jan suspects interference with SMI. The electrical coupling path remains
  unidentified.
  Two full RX attempts stopped after 21 of 1,376 points with SSH failures
  affecting both bench hosts. The original had stopped transmitting at
  250 MHz before those failures and received no 300 MHz TX command.
  A short 250/300/350 MHz diagnostic subsequently passed with no transport
  flags. The two interrupted full sweeps remain incomplete.
  The 13 December RX run resumed after a stop at 1,032 points caused by
  insufficient fresh status pairs. Retaining those measurements and allowing
  5–12 seconds per new window completed all 1,376 RX points with zero
  transport flags. Full independent verification passed at 14:37
  Europe/Brussels. The full TX matrix completed all 1,376 points at 18:13
  and passed independent verification after correction of a verifier script
  error. One TX window at 300 MHz and 666.7 kS/s recorded four RX queue
  drops on the original. #4's TX counters remained clear.
  [RX results](docs/baselines/board4-qualification-20261212/full/board4-rx-matrix/pi0-board4-rx-matrix-20261213T124234Z/matrix-verification.json)
  and [TX results](docs/baselines/board4-qualification-20261212/full/board4-tx-matrix/pi0-board4-tx-matrix-20261213T133958Z/matrix-verification.json)
  retain full coverage and exceptions.
  Both dedicated RF09/S1G directions then passed at 430.100 MHz and 1 MS/s
  through the confirmed 80 dB S1G-to-S1G link. With #4 receiving,
  TX-off/carrier median RSSI was −122/−92 dBm and tone SINAD was 26.35 dB.
  With #4 transmitting, the original measured −119/−92 dBm and 27.24 dB.
  Both controls had zero new transport errors, passed independent snapshot
  verification and released both radios. LED1 was verified off at shutdown.
  [S1G run log](docs/baselines/board4-qualification-20261212/full/s1g-reciprocal.log)
  records both directions.
  The flagged HiF point passed a clean repeat at 300 MHz and 666.7 kS/s
  through the confirmed 80 dB HiF link, with #4 transmitting to the original.
  All 24 paired snapshots had valid SINAD. Mean RSSI was −77.13 dBm and
  mean SINAD was 27.42 dB, with zero new transport errors. The 430.100 MHz
  preflight also passed. Independent snapshot and release verification passed,
  and #4's LED1 was verified off at shutdown.
  [HiF follow-up log](docs/baselines/board4-qualification-20261212/full/hif-300-recheck.log)
  retains this repeat alongside the original flagged result.
  The GPS-referenced RX measurements then covered 160.7, 482.1, 803.5 and
  1124.9 MHz through nominal 60 dB attenuation, with LED1 forced off.
  Ten nominal captures had zero clipping and transport errors. The repeated
  fundamental changed by 31.9 Hz. The initial affine fit (−301.20 Hz,
  −0.83736 ppm) reduced fresh validation errors from 866.8 Hz RMS to
  26.1 Hz RMS, with a 40.2 Hz maximum. A later fit (−279.81 Hz,
  −0.83251 ppm) had 9.3 Hz fitting residual RMS, but fresh validation gave
  61.7 Hz RMS and a 90.3 Hz maximum. Both validation sets exceeded the
  10 Hz RMS / 15 Hz maximum bench limits. The source-off check passed
  with a 27.9 dB drop near the pilot. RX acceptance remains pending.
  [RX measurement summary](docs/baselines/board4-qualification-20261212/calibration/rx-measurement-summary.json)
  retains both fits and validation sets.
  The TX calibration sweep covered 30.1–1900 MHz using the RSP2pro with
  0.0 ppm software correction and the GPSDO 24 MHz reference setup.
  The pilot followed the 500 Hz command step within 7.7 Hz and fell
  46.9 dB on unkey. Its repeated 430.100 MHz readings shifted 59.0 Hz,
  exceeding the 25 Hz repeatability limit. The sweep's opening and closing
  430.100 MHz anchors shifted 148.1 Hz. The affine candidate (−19.19 Hz,
  −0.86381 ppm) reduced fresh validation errors from 745.3 Hz RMS to
  58.4 Hz RMS, with a 103.4 Hz maximum at 1700 MHz. It exceeded the
  10 Hz RMS / 15 Hz maximum bench limits.
  [TX measurement summary](docs/baselines/board4-qualification-20261212/tx-calibration/tx-measurement-summary.json)
  retains the fit, pilot exception and validation results.
  #4 was released and SDRconnect restored. Jan authorized programming both
  provisional records despite the bench-limit exceptions. The initial RX fit
  was selected because its fresh-validation error was lower than the later
  refit's. The affine TX fit was selected. Both were programmed on 13 December.
  Two independent full EEPROM readbacks matched the prepared image, and
  both verified SDK libraries loaded the exact UUID, coefficients and bounds
  as the unprivileged user. A fresh normal backend loaded both records,
  started RX at 430.100 MHz and stopped cleanly with LED1 held off.
  [Activation verification](docs/baselines/board4-qualification-20261212/calibration/eeprom/activation-verification.json)
  records EEPROM SHA-256
  `62d588973104ac224334a429285e4f139a7d9d05fcadca26422f17a6c744606a`.
  EEPROM writer receipts remain on pi0b-trixie in the root-owned write
  directories. Jan subsequently reported that all manual TX tests passed
  with the provisional corrections active. Frequency drift remains visible.
  Jan suspects aging and/or temperature effects; the cause has not been
  established. The manual report did not specify frequencies or modes, so
  those details remain unrecorded. Manual RX acceptance remains pending.
  Keep LED1 forced off throughout.

- [ ] Diagnose reconstruction #5, which remains DOA. Jan reports no
  communication with the FPGA. Restore FPGA communication before RX/TX
  qualification and calibration against its UUID. Use the existing
  [board records](docs/device-calibration-registry.md) to track the fault,
  completed coverage and EEPROM verification.
- [ ] **Full-range frequency calibration, agreed 4 December 2026.** Extend
  qualified correction toward 30 MHz–6 GHz. Review the earlier 50 MHz and
  15th-harmonic evidence. Measure low conversion, native mixer bypass and high
  conversion and their boundaries in both directions. Check absolute accuracy
  against a verified reference, compare offset-plus-ppm and ppm-only fits
  after warm-up and restart, and verify that records follow the board between
  Pis. Update the deployed per-direction bounds and records after validation.

## Progress review — 2026-12-13

Each verification result applies to its recorded build, settings and fixture.
The [milestone checklists](#milestones-and-acceptance-criteria) give the full
acceptance criteria.

| Milestone | Implemented or available | Verified to date | Remaining for acceptance |
| --- | --- | --- | --- |
| A — Documentation and regression coverage | Documented hardware-free test entry points, regression suites and repeatable RF procedures. | Coverage includes DSP, profiles, mocked lifecycle and transport. Conducted baselines cover specific NBFM and AM setups, with later reciprocal HiF sweeps. [Test guide](docs/testing.md), [reconstruction #1 RF results](docs/baselines/20261209-board1-hi-f-qualification/README.md) | Reproducible installation across supported Pi/OS configurations, full fault and RF coverage, and endurance checks. |
| B — Shared radio/stream/DSP core | Menu 14 and the backend share profiles, modem snapshots and RX/TX pipelines. DSP has independent audio and IQ block interfaces. | Profile and lifecycle regression tests cover the application paths. The user confirmed NBFM RX/TX and WBFM RX after the shared configuration change. [Shared configuration checks](docs/shared-radio-configuration.md#verification) | Move transition and recovery policy out of application code. Share capability validation and stream lifecycle with public adapters, clarify TX waveform boundaries, and unify the build and deployment checks. |
| C — Transceiver and modes | NBFM and narrow-voice AM RX/TX, mono WBFM RX, backend USB/LSB RX/TX and manual CW. Shared microphone compression and limiting, calibrated playback with HiF mode trims, and USB HID PTT are available in the backend workflow. | Conducted AM and SSB checks, CW keyer/DSP and listening checks, and live Jabra/H650e PTT on NBFM. The latest HiF trims use measurements from two receivers at 430.100 MHz. [SSB RX](docs/ssb-voice-rx.md), [CW](docs/cw.md#verification), [HID PTT](docs/baselines/20261128-usb-hid-ptt/README.md#validation), [HiF trims](docs/rx-audio-levels.md#shared-hif-defaults--2026-12-11) | Menu 15, signal-aware RX leveling, quantitative mode and squelch checks, full route and operating acceptance, and BPSK/QPSK. |
| D — FPGA/PA sequencing | TX startup FSM and SPI framing recovery fixes are in the branch. B1 identifies an active-high PA enable for the planned sequencer. | Receiver-side notes record scoped A5 baseline acceptance. The November combined transport repair passed timing and 200 consecutive microphone TX/RX cycles on the recorded bench link. [TX startup investigation](docs/baselines/20261128-pi4f-tx-startup-investigation/REPORT.md#accepted-build-and-final-validation) | Version the A5/B1 evidence, finish the electrical and timing specification, implement the sequencer in RTL and host control, and measure physical ordering and fault behavior. |
| E — Platforms and external interfaces | Local controller and passive monitor, ALSA and USB HID PTT, SoapySDR RX/TX and a native GNU Radio RX source. | Scoped hardware-paced TX trials on Pi 4 and Zero 2 W, plus later reciprocal HiF sweeps on `pi0a-trixie` and `pi0b-trixie`. [Pi 4 TX](docs/pi4-tx-validation-2026-10-15.md), [Zero 2 W TX](docs/pi-zero-tx-queue-test-2026-10-15.md), [reciprocal sweeps](docs/baselines/20261209-board1-hi-f-qualification/README.md) | Qualify current builds across the supported Pi/OS matrix. Deliver Ethernet audio/PTT and GNU Radio RX/TX examples and acceptance tests. Explore the Dire Wolf interface. |
| F — Editable KiCad reconstruction | The Rev 2.8 Full package includes an editable KiCad project, seven schematic sheets, a PCB and a local footprint library. | The conversion audit checked physical geometry and drill programs and found schematic/PCB discrepancies and incomplete stack-up and routing rules. [KiCad conversion audit](output/CaribouLite-Full-Rev2.8-Elect-2026-11-26-with-PCBWay/kicad/CONVERSION-AUDIT.md) | Reconcile connectivity, stack-up and rules, complete ERC/DRC review, and compare regenerated manufacturing files with the released reference. |
| G — First NBFM QSO | NBFM RX/TX, audio routing, squelch and local PTT are available for the station. | Conducted two-way operation and TX/RX handoff are recorded. Earlier on-air checks established functional RX and TX in both applications. [Functional checks](docs/shared-radio-configuration.md#user-on-air-confirmation--2026-10-17), [live PTT and voice](docs/baselines/20261128-usb-hid-ptt/README.md#validation) | Qualify the selected station and switching arrangement, then complete and record the two-way on-air contact. |
| H — First QO-100 QSO | USB/LSB and CW, plus UUID-bound low-converted HiF frequency correction, provide components for the station. | SSB and CW have conducted bench evidence. EEPROM and SDK readback verified RX/TX records on five boards. Jan accepted #1 and #3 on the conducted 430.100 MHz setup. #3 passed bidirectional CW without retuning, with bench frequency-limit exceptions retained. [SSB TX](docs/ssb-voice-tx.md), [CW](docs/cw.md#verification), [11 December bench results](docs/rx-audio-levels.md#shared-hif-defaults--2026-12-11) | Define the station and CaribouLite's role, qualify the selected mode and the station's frequency stability, RF chain and switching, then complete and record the contact. |
| I — Profiling and receiver extensions | Hardware-paced TX, queue and worker telemetry, SINAD instrumentation, and independent CTCSS and CDCSS TX encoding and RX squelch. | Bounded paced-TX trials on Pi 4 and Zero 2 W, repeatable SINAD sweeps, a conducted matching/wrong-tone CTCSS check, and CDCSS DSP and controller tests. [Runtime plan](docs/runtime-profiling-and-decoder-plan.md), [CTCSS](docs/ctcss.md), [CDCSS](docs/cdcss.md) | Finish CPU, latency, recovery and deployment qualification, complete CTCSS/CDCSS interoperability and RF checks, and implement WBFM stereo, RDS and DAB+. |

### 16 November transport and RF baseline

- [RX alignment correction](docs/alignment-fix-validation-2026-11-13.md),
  [native RX rates](docs/rx-native-rates-validation-2026-11-13.md),
  [native TX rates](docs/tx-native-rates-validation-2026-11-13.md) and
  [TX-window continuity](docs/tx-window-restart-validation-2026-11-14.md).
- [TX wire-byte-order correction](docs/smi-tx-byte-order-fix-2026-11-15.md)
  and [AM DAC candidate qualification](docs/am-dac-candidates-2026-11-15.md).
- The [NBFM post-fix sweep](docs/nbfm-post-wire-fix-sweep-2026-11-16.md) covered
  eight native RX rates and eight native TX rates from 400 kS/s to 4 MS/s, with
  224 transmitting points and 16 TX-off baselines on the nominal 90 dB RF24
  link at 430.100 MHz. The sweeps varied one rate axis at a time. Recorded
  transport counters stayed zero. Mean SINAD differences from the historical
  sweep were about −0.30 dB on the RX axis and −0.40 dB on the TX axis. One
  brief dip was retained and did not recur in three follow-up repetitions.
  Calibrated sensitivity, full-route and endurance checks remain open.
- [AM reception](docs/am-voice-rx.md), [AM transmission](docs/am-voice-tx.md)
  and [calibrated playback, live volume and metering](docs/rx-audio-levels.md).

## Pending hardware checks — 2026-11-06

- [ ] Cross-check the original reference board with the same divide-by-32 FPGA
  image used on the reconstruction. The [measurement procedure](docs/u25-clock-measurement-2026-11-06.md)
  gives the image hash, scope connections and expected 3.90625 MHz output for
  a 125 MHz U25. Record the board, waveform and measured frequency, then
  restore the radio image. Reconstruction #1's later RF qualification records
  a fitted 125 MHz part. The original-board scope cross-check remains open.

## Historical branch milestone — 2026-10-16

The FM refactor through step 4 was merged into `main` at `7da1ee0`, with NBFM
RX/TX, mono WBFM RX and preservation of the legacy APIs. The passive-monitor
branch was merged at `069fab3`, with the standalone backend, controller and
monitor, live RX controls, half-duplex NBFM TX and hardware-paced transport.
The [October documentation audit](docs/documentation-audit-2026-10-16.md),
[Zero 2 W report](docs/pi-zero-tx-queue-test-2026-10-15.md) and
[Pi 4 report](docs/pi4-tx-validation-2026-10-15.md) retain the evidence from
that stage. AM, USB/LSB and CW were developed later on the development branch.

## Development order and current position

The 17 October order started with shared test-app/backend configuration,
then FPGA build headroom and PA control, followed by NBFM station acceptance
and more receive modes. Shared application configuration passed functional
checks. The November work advanced transport fixes, narrow-voice AM,
USB/LSB, CW and audio processing while external-PA sequencing remained open.
The [FPGA execution plan](docs/fpga-pa-control-plan-2026-10-17.md) retains
its staged acceptance criteria.

#4's full HiF RX and TX matrices and reciprocal S1G controls are complete
and verified with LED1 forced off. The flagged 300 MHz, 666.7 kS/s HiF TX
point passed its repeat with zero new transport errors. GPS-referenced RX/TX
calibration measurements are complete. Both provisional corrections exceeded
the bench limits. Jan approved activation, EEPROM and SDK verification passed,
and Jan subsequently reported successful manual TX tests. Frequency drift
remains visible and manual RX acceptance remains pending. The original and reconstructions #1–#3
are operational on RF24 within their recorded acceptance scopes. #3's RF09
failure remains open.

- **Shared control (A/B).** Unify configuration, transitions and error
  reporting across the menu, backend and public adapters. Keep tests and
  deployment checks current with each extraction. A common control and stream
  contract supports Menu 15 and the external-interface work in E.
- **FPGA and station switching (D/G/H).** Finish the electrical and timing
  contract before integrating the PA sequencer. Use the accepted LVDS baseline
  and retain the established RAM and clock constraints. Measure sequencing
  with the PA disabled before qualifying a complete station that uses it.
  The original complete-transceiver demonstration includes PA sequencing.
- **Operating and platform acceptance (C/E/I).** Carry forward the verified
  modes and transport fixes. Finish route, audio, repeated-PTT and endurance
  checks on the supported builds. Use a qualified switching arrangement for
  the NBFM contact. Define the station and select the mode for QO-100.
- **Calibration and hardware (A/D/E/F).** Run the recorded board and
  calibration follow-ups alongside the software work. Use the released Rev 2.8
  references and the editable KiCad conversion for physical reconciliation.

### Predictable listening levels and fewer operator commands — 2026-11-22

The operating goal is **select frequency and mode, then listen**. The backend
already carries one live `rx volume` setting across mode changes, RX restarts
and TX/RX transitions within a session. The December HiF defaults apply a
fixed trim by mode. The November `matched` preset remains available for
reproducing that bench reference. [Playback and live volume](docs/rx-audio-levels.md)

- [x] Implement fixed playback calibration with live volume, metering and mode
  trims. Measure two receivers on the December conducted fixture and make
  their mean trims the HiF defaults.
- [ ] Add bounded, signal-aware RX speech leveling after mode calibration.
  Use squelch and signal presence to hold or release gain during pauses and
  signal loss. Define the gain limits, attack/release, startup and reacquisition
  behavior, and publish status. Retain RF gain, normalization and trim
  overrides for diagnosis. Define RX leveling controls and acceptance checks
  independently of TX microphone dynamics.
- [ ] Agree acceptable loudness variation and operator intervention counts.
  Validate intelligibility, clipping, noise and gain recovery with quiet and
  loud talkers, weak and strong signals, empty channels and mode changes.
  Compare digital PCM and ALSA/headset playback on matched Pi Zero 2 W and
  Pi 4 configurations, including antenna reception and the conducted fixture.

Jan selected this Jabra listening override on 22 November 2026. Use it to
reproduce those settings with the dated `matched` profile.

```sh
./build/radio-backend/cariboulite_radio_backend \
  --rx-playback plughw:CARD=USB,DEV=0 \
  --tx-microphone plughw:CARD=USB,DEV=0 \
  --tx-source mic --rx-sinad \
  --rx-gain-profile matched \
  --rx-mode-gain am=-7 \
  --rx-mode-gain usb=0 \
  --rx-mode-gain lsb=0
```

These overrides set NBFM to −10 dB, AM to −7 dB, USB/LSB to 0 dB and WBFM
to 0 dB. The [listening override record](docs/rx-audio-levels.md#current-listening-override--2026-11-22)
describes the setup and the separate live volume control.

## Existing foundation

- The modem, mixer, FPGA, SMI, GPIO/SPI and HAT implementations live under
  `software/libcariboulite/src/`. The SMI kernel driver is in `driver/` and the
  FPGA RTL and simulations are in `firmware/`.
- Menu 14 and the standalone backend share radio profiles and RX/TX pipelines.
  The pipelines own worker threads, queues, pacing and shutdown. DSP handles
  explicit audio and IQ blocks with ALSA, tone and memory adapters. See the
  [extraction plan](docs/audio-dsp-refactor-plan.md),
  [interfaces](docs/audio-dsp-interfaces.md) and [extension guide](docs/audio-dsp-extension-guide.md).
- The backend owns its radio session, serializes local commands and publishes
  cached telemetry for the passive monitor. The C/C++ and SoapySDR APIs expose
  raw IQ through lower-level control and stream paths. The GNU Radio native
  source uses the C++ wrapper.
- The [software regression entry points](docs/testing.md) and
  [FPGA checks](firmware/tests/README.md) cover focused test cases. Platform and
  RF evidence is recorded with each milestone below.

## Intended module boundaries (items 1 and 2)

Keep the existing public API usable while extracting one responsibility at a
time. Define interfaces and build targets before moving entire directories.

| Layer | Responsibilities | Boundary |
| --- | --- | --- |
| Bus access | SPI transactions, GPIO access, SMI transport | Explicit ownership, timeouts, cancellation and error reporting |
| Hardware devices | Modem, mixer, FPGA, board RF switches and PMOD | Register operations and capabilities independent of audio and UI |
| Radio control | Frequency planning, modem path, gains, bandwidth, RX/TX state | Validated configuration and one owner of hardware transitions |
| Sample streaming | RX/TX queues, sample conversion, pacing and shutdown | Document format, rate, timestamps if available, buffer lifetime, partial transfers and overflow/underflow |
| DSP | Modulators, demodulators, resampling and squelch | Hardware-independent processing of sample blocks with explicit state |
| Adapters | ALSA, network audio/PTT, SoapySDR, GNU Radio, possible Dire Wolf integration | Translate external data/control into shared radio and stream APIs |
| Applications | Diagnostic menu and user workflows | Select configuration and report state; delegate radio/DSP operations |

Separate modem path (`rf09`/`rf24`) from the board RF connector/mixer route.
Keep audio rate, modem IQ rate, processing rate and RF bandwidth distinct.
Configuration should carry units, defaults, supported ranges and relationships.
Reject unsupported combinations before changing hardware. Retain named hardware
constants and justified DSP coefficients rather than making every literal a
user setting. Document thread ownership, stop deadlines and error recovery.

## Milestones and acceptance criteria

### A. Establish documentation and regression coverage (items 0 and 3)

- [ ] Rework [ADDITIONAL-README.md](ADDITIONAL-README.md) into a reproducible
  guide covering prerequisites, build/install, FPGA selection, normal use and
  troubleshooting. Preserve the historical logs and record the tested source
  revision, OS/kernel, Pi model and firmware for each verified recipe.
- [x] Inventory existing tests and provide a [documented entry point](docs/testing.md)
  for hardware-free checks, separate from physical/RF procedures.
- [ ] Complete meaningful unit coverage for configuration validation, DSP
  vectors, squelch state and sequencing, and integration coverage for partial
  I/O, timeout, overflow/underflow, cancellation and repeated start/stop.
  - [x] Implement focused regressions for shared profiles, DSP, squelch,
    lifecycle/ownership, framing, partial transfers, pacing and TX serialization.
    Add focused checks for the Soapy rate mapping, EEPROM validation and
    direction-specific correction, and FPGA FSM/SPI recovery.
  - [ ] Audit coverage against the full acceptance/platform matrix and close
    remaining gaps. Update the linked test inventory and verify the combined
    Linux SDK/application and FPGA regression entry points on supported tools.
- [ ] Complete RX/TX hardware baselines and reproducible end-to-end procedures,
  including signal source/load, levels, expected output and pass criteria.
  - [x] Record RF24 NBFM native-rate/power baselines, post-wire-fix comparison,
    and scoped AM, SSB and CW measurements or listening records.
  - [x] Publish the [qualification and calibration runbook](docs/board-qualification-and-calibration.md)
    and [device registry](docs/device-calibration-registry.md). Record the
    reciprocal HiF sweeps on #1 and #2 and the scoped S1G check on #1.
  - [ ] Extend acceptance to remaining supported routes/configurations,
    calibrated RF limits, endurance and complete station workflows.

Exit requires repeatable software regressions, installation evidence for the
supported matrix, and documented end-to-end RF acceptance with measured limits.

### B. Extract a shared radio/stream/DSP core (items 1 and 2)

Menu 14 and the backend share validated profiles and modem snapshots. The
pipelines apply filters and rates and check readbacks, including idle RX
initialization. Requested settings and observed register values have distinct
fields. The menu's status polling avoids changes to TX settings and clearing
interrupt/status latches. The 17 October NBFM RX/TX and WBFM RX checks are in
the [shared configuration record](docs/shared-radio-configuration.md).

Lifecycle policy still differs across entry points. Menu 14 resets the FPGA
as part of its TX transition. The backend verifies TX progress and can resume
RX after a normal stop. SoapySDR and native GNU Radio reach the lower-level
radio API through their own streams. In the source review, the Soapy rate
harness showed that an unsupported 750 kS/s request selects 4 MS/s in both
directions. The application profiles reject unsupported rates before changing
hardware. [Soapy rate mapping](software/libcariboulite/src/soapy_api/Cariboulite.cpp),
[application profiles](software/libcariboulite/src/radio_profile.c)

- [ ] Complete extraction of menu-owned streaming, radio control and audio
  handling behind the interfaces above, preserving NBFM and public entry points.
  - [x] Complete the eight-step audio/DSP extraction and reusable RX/TX pipelines
    used by menu 14 and the standalone backend.
  - [ ] Consolidate reusable transition/recovery policy still held in application
    orchestration and extend the common control/stream API to public adapters.
- [ ] Complete centralized runtime configuration and capability validation,
  replacing scattered rate, buffer and timeout assumptions with documented settings.
  - [x] Share validated test-app/backend radio profiles and checked snapshots.
    Implement native 4 MHz/divider RX/TX rate contracts and explicit unsupported
    combination rejection within those application paths.
  - [ ] Complete cross-adapter configuration/capability coverage and remaining
    buffer, timeout and lifecycle policy consolidation. Verify consistent
    behavior for unsupported settings, partial I/O, cancellation and repeated
    start/stop through the menu and a public adapter.
- [ ] Organize build targets and source directories along the module boundaries.
  Update includes, installation rules, examples and documentation together.
  Give additional TX waveform families explicit implementation boundaries.
  Verify that the standalone backend/controller, CMake applications and SDK
  are built and deployed together. The installer currently invokes both build
  systems, which maintain separate shared-source lists.

Exit: the menu and an adapter can use the same control/stream API, DSP can be
exercised without hardware, and regression checks pass after each extraction.

### C. Squelch and a first VHF/UHF transceiver (items 4 and 5)

Menu 14 has independent noise and RSSI squelch and separate TX/RX frequency
controls. Jan accepted the squelch behavior after adjusting the carrier
thresholds to −97/−102 dBm. Dedicated physical acceptance of the menu frequency
controls is pending. The backend provides NBFM and narrow-voice AM RX/TX,
mono WBFM RX, USB/LSB RX/TX and native CW. [RX squelch](docs/rx-squelch.md),
[menu frequency controls](docs/monitor-frequency.md)

- [x] Implement NBFM noise/RSSI squelch, threshold validation, hysteresis/hang
  behavior and live noise thresholds in menu 14 and the controller. Regression
  coverage and recorded listening acceptance are in [RX squelch](docs/rx-squelch.md).
- [ ] Complete quantitative weak-signal, opening-delay and muting acceptance,
  and define squelch behavior for later modes.
- [ ] Add menu item **15: VHF/UHF TRX** using the shared core. Offer `rf09` and
  `rf24`, frequency, IQ sample rate, RF bandwidth and mode selection, filtered
  by actual modem/board/DSP capabilities.
- [ ] Complete NBFM RX/TX delivery, including audio selection, PTT, squelch,
  status, validation errors and reliable stop/return to the menu.
  - [x] Implement and bench-test NBFM TX/RX through shared pipelines, local
    backend/controller and menu 14, including scoped native-rate/power checks.
  - [ ] Complete menu-15 integration and remaining route, extended-operation,
    repeated PTT/recovery and station-level acceptance.
- [ ] Complete mode delivery and acceptance for AM, USB/LSB and CW.
  - [x] Implement narrow-voice AM RX/TX through the existing pipelines, with
    software checks and recorded RF24 listening/measurement acceptance.
  - [x] Implement backend calibrated playback, live volume and level metering
    while preserving legacy standalone PCM scaling. Add shared HiF default
    trims from the [11 December bench measurements](docs/rx-audio-levels.md#shared-hif-defaults--2026-12-11).
  - [ ] Deliver predictable listening levels with minimal operator commands;
    use the [listening goals and acceptance checks](#predictable-listening-levels-and-fewer-operator-commands--2026-11-22).
  - [x] Qualify the opt-in AM DAC-shaping option on the recorded fixture.
    The default remains off.
  - [ ] Complete AM route and operational qualification. Add broadcast AM RX
    as a later extension. Aviation-inspired processing remains deferred.
  - [x] Implement USB and LSB voice RX/TX in the backend. The conducted
    430.100 MHz check confirmed sideband placement and reception in both
    matching modes. [SSB TX](docs/ssb-voice-tx.md), [SSB RX](docs/ssb-voice-rx.md)
  - [x] Implement the default-on [microphone compressor and lookahead limiter](docs/tx-voice-dynamics.md)
    for NBFM, AM, USB and LSB. Record software checks and initial listening
    feedback.
  - [ ] Measure TX voice dynamics against recovered speech levels,
    intelligibility and each mode's modulation and spectral limits.
  - [x] Implement [manual CW and keyed NBFM audio](docs/cw.md) in the backend,
    controller and monitor, with offline keyer/DSP/session tests. Physical USB,
    practice sidetone, both TX paths and native RX passed subjective testing
    at 12 WPM. Quantitative sidetone latency, RF envelope and TX/RX timing
    acceptance remain pending.
  - [x] Add [uniform USB HID call-button PTT](docs/radio-control.md#usb-hid-call-button-ptt).
    Call toggles TX. Disconnect stops TX and restores the previous RX state.
    Descriptor-based discovery and H650e/Jabra adapters passed software tests
    and live NBFM checks. Other models need qualification.
  - [ ] Complete quantitative SSB RF image rejection, route and operational
    checks, and CW sidetone latency, RF envelope and TX/RX timing acceptance.
- [ ] Add BPSK/QPSK after defining symbol rates, filtering, synchronization and
  whether the interface exposes symbols, bits or framed packets. Keep further
  modes extensible and expose only implemented modes as selectable.

Exit requires support for the documented configurations on each intended route,
clear errors for invalid choices and a defined state after mode/path changes.

### D. FPGA antenna/PTT/PA sequencer (item 6)

The 16 November review recorded A5 acceptance for a CE2 serial-refinement
candidate. Three seed-16 builds and seeds 1, 2 and 3 passed, using 1035/1280
logic cells and 16/16 RAM blocks. The receiver-side notes record RF,
start/stop, reset and accessible-pad checks. Two inaccessible mixer pads
remain electrically unmeasured. The pi4f working notes `docs/fpga-a5-baseline-2026-10-17.md`
and `docs/fpga-b1-pa-interface-2026-10-17.md` still need reconciliation in the
repository. [LVDS experiment history](docs/lvds-fmax-next-test-2026-10-08.md),
[versioned execution plan](docs/fpga-pa-control-plan-2026-10-17.md)

The 28 November image fixed TX startup state recovery and SPI framing. Two
placement seeds met the original clock constraints, and the accepted seed-16
build passed 200 consecutive microphone TX/RX cycles on the bench. These checks
cover transport recovery. The reserved PMOD pads are input-only in current RTL.
B1 identifies one active-high PA enable, external relay/PA sequencing and
PA-off-only behavior on host loss. The electrical contract, sequencer RTL and
host integration remain open. [TX startup investigation](docs/baselines/20261128-pi4f-tx-startup-investigation/REPORT.md#accepted-build-and-final-validation)

The December #4 bench workaround adds an opt-in `FORCE_LED1_OFF` FPGA
parameter. Its dedicated image holds LED1 low through resets and RX/TX
transitions and passed the eight-rate TX pilot. Full qualification is running
as recorded above. The interference mechanism remains unresolved.

- [x] Complete and accept the LVDS baseline before sequencer integration, within
  the A5 scope and limitations recorded in the receiver-side notes above.
- [x] Verify and package the TX FSM and SPI framing recovery image for the
  recorded transport fault. Retain the timing, simulation and Pi 4 bench evidence.
- [ ] Reconcile and version the preserved A5/B1 records without overwriting
  receiver-side documentation changes. Record the image and hardware scope of
  the accepted A5 baseline and the status of the proposed B1 interface.
- [ ] Specify board pin allocation, electrical polarity, external PA interface,
  loading and default states, PTT sources, lead/release/lease timing and
  host/FPGA responsibility before RTL work.
- [ ] Implement explicit RX, TX preparation, TX active, TX shutdown and fault
  states. Define antenna switching, PA enable and RF start/stop ordering from
  the actual hardware requirements, with configurable delays and TX inhibit.
- [ ] Define reset, host loss, stream starvation, conflicting PTT and emergency
  stop behavior. Add status/capability registers and firmware compatibility checks.
- [ ] Simulate transitions and failures, then measure physical timing with the
  external PA disabled before validating the complete chain.

Exit requires measured ordering and failure behavior that match the agreed
timing specification before external-PA operation through any interface.

### E. Platform and external interfaces (items 7, 8 and 9)

- [x] Record scoped Pi 4 and Zero 2 W hardware-paced TX trials and later
  reciprocal rate/frequency sweeps on the two Pi Zero hosts. See
  [Pi 4 TX](docs/pi4-tx-validation-2026-10-15.md), [Zero 2 W TX](docs/pi-zero-tx-queue-test-2026-10-15.md)
  and [December HiF and S1G qualification](docs/baselines/20261209-board1-hi-f-qualification/README.md).
- [x] Verify local USB HID PTT on the Jabra and H650e, and document descriptor
  discovery and the local controller workflow. [PTT results](docs/baselines/20261128-usb-hid-ptt/README.md)
- [x] Fix SoapySDR's native rate mapping. Mocked RX/TX rate selection and Pi 4
  RX throughput covered all eight advertised rates. The operator confirmed
  the separate SDR++ Auto bandwidth change. [Soapy and SDR++ evidence](docs/soapy-sample-rate-investigation-2026-11-25.txt)
- [ ] **Pi Zero and Pi 4.** Qualify current matched builds. Track original
  Zero/Zero W separately from Zero 2 W and record OS architecture, kernel and
  build compatibility. Measure CPU, RAM, sustained rates, loss, audio latency
  and repeated PTT. Publish the tested configurations and soak results.
- [ ] **Ethernet audio/PTT.** Define audio format, packet timing, jitter buffering,
  latency targets, control ownership and session behavior. Support NBFM, SSB
  and AM through the same audio/control adapters. Test loss, reordering,
  disconnect/reconnect and PTT timeout. Verify release of transmit when the
  controlling session is lost.
- [ ] **GNU Radio.** Evaluate the existing C++ receive source and Soapy RX/TX
  path before deciding whether a native sink is needed. Supply RX and TX
  flowgraphs and verify rate/frequency changes, stream errors, sustained
  operation and shutdown on hardware.
- [ ] **Dire Wolf (exploratory).** Establish the desired audio/PTT interface and
  packet workflow before selecting an integration mechanism.

Exit requires a repeatable example and end-to-end results for each supported
platform and interface, with separate RX and TX evidence where supported.

### F. Reconstruct the hardware as an editable KiCad project (item 10)

- [x] Package the Rev 2.8 Full reference artifacts and editable conversion.
  The package includes the original schematic, fabrication, assembly and
  placement files, the KiCad 10 project with seven schematic sheets, the PCB
  and local footprints. PCBWay's returned CAM files are archived with their
  provenance. [Reference package](output/CaribouLite-Full-Rev2.8-Elect-2026-11-26-with-PCBWay/README.txt)
- [x] Record the initial conversion audit. It checked geometry, drill programs
  and net-class membership, ran ERC and identified schematic/PCB discrepancies
  and incomplete stack-up and routing rules. A complete PCB DRC report remains
  due. [Conversion audit](output/CaribouLite-Full-Rev2.8-Elect-2026-11-26-with-PCBWay/kicad/CONVERSION-AUDIT.md)
- [ ] Resolve gaps in revision/variant references, stack-up and drill spans
  against the [released PCB files](hardware/rev2/pcb/),
  [schematic PDFs](hardware/rev2/schematics/) and
  [reproduction context](cariboulite_rev2_8_reproduction_context.md).
- [ ] Reconcile schematic/PCB connectivity, symbols, pin mapping, component
  values, footprint geometry, placement and through/blind vias against the
  source artifacts and [BOM and placement data](hardware/rev2/assembly/).
  Preserve RF routing geometry and grounding. Record any unresolved ambiguity.
- [ ] Run electrical and design-rule checks, reviewing and documenting exceptions.
  Export Gerbers and drills from KiCad and compare them with the original files
  layer by layer, including dimensions, holes, copper clearances and connectivity.
- [ ] Deliver the reconciled project and libraries with reconstruction notes,
  the final comparison report, the KiCad version and a reproducible procedure
  for generating the manufacturing outputs.

Exit requires an editable project with matching schematic/PCB connectivity
and explained manufacturing-output discrepancies. The released artifacts
remain the fabrication reference. Adoption of regenerated outputs requires a
separate manufacturing review.

### G. First on-air NBFM QSO (item 11)

- [x] Verify NBFM RX/TX, audio routing, local PTT and switching on the conducted
  link. Recorded on-air checks also established functional RX and TX in both
  applications. [Functional checks](docs/shared-radio-configuration.md#user-on-air-confirmation--2026-10-17),
  [live voice and PTT](docs/baselines/20261128-usb-hid-ptt/README.md#validation)
- [ ] Select and qualify the complete station, antenna path and switching
  arrangement. Verify audio and RX/TX handoff in that configuration.
- [ ] Complete an on-air QSO and confirm intelligible audio in both directions.
- [ ] Record the date, band/frequency, station setup, software/firmware revisions,
  signal/audio reports and any problems to feed back into the roadmap.

Exit requires a recorded two-way NBFM QSO using CaribouLite for both RX and TX.

### H. First QO-100 QSO using SSB, CW or PSK (item 12)

Clean TX at **2400 MHz (2.4 GHz)** in USB, LSB and CW is a station acceptance
requirement. Jan accepts the weak CaribouLite RX performance in this region
for the intended station. Poor TX quality would block the QO-100 goal.

- [ ] Measure 2400 MHz TX quality on the original and every reconstruction
  once operational. Test USB and LSB with single-tone and two-tone stimuli,
  measuring wanted output, unwanted sideband and carrier suppression,
  intermodulation and nearby spurs. For CW, measure carrier stability,
  nearby spurs and keying transients. Record power, sample rate, firmware,
  frequency correction and measurement settings per UUID. Keep #4's LED1
  forced off throughout. Define quantitative acceptance limits before scoring.
- [ ] Establish the 2.4 GHz measurement path. The RSP2pro covers up to
  2 GHz, so this test requires a suitable downconverter ahead of it or
  an instrument covering 2.4 GHz directly. Verify the measurement chain's
  frequency mapping, sideband orientation, gain, distortion, spurs and
  usable dynamic range before attributing results to the board.
  [RSP2/RSP2pro specifications](https://www.sdrplay.com/wp-content/uploads/2016/12/161214RSP2and2ProDatasheet.pdf)

- [x] Demonstrate bench-level USB/LSB and CW and record bounded HiF correction
  as development evidence for station design. [Mode evidence](docs/ssb-voice-rx.md),
  [CW verification](docs/cw.md#verification), [calibration registry](docs/device-calibration-registry.md)
- [ ] Define the station architecture and CaribouLite's RX/TX roles, including
  the required external RF equipment, frequency reference, antenna system,
  monitoring and PTT/PA control.
- [ ] Integrate and bench-validate the selected mode, frequency stability,
  transmit quality, receive chain and switching/sequencing for that station.
- [ ] Check the current QO-100 operating guidance and band plan when preparing
  the station; record the selected mode and operating configuration.
- [ ] Complete a two-way QSO and record the station diagram, software/firmware
  revisions, mode, reports and any remaining improvements.

Exit requires a recorded QO-100 QSO using SSB, CW or PSK with CaribouLite's role
explicitly documented. Station acceptance includes external-PA sequencing where
used and the audio/data adapters required by the selected mode.

### I. Runtime profiling, broadcast decoding and adjustable CTCSS

The [runtime review and decoder plan](docs/runtime-profiling-and-decoder-plan.md)
tracks the profiling matrix. The backend exposes playback and capture health,
queue and worker status, and SMI timing and alignment counters. Broadcast
reception currently includes mono WBFM. The stereo, RDS and DAB+ deliverables
remain open.

- [x] **Separate local control and instrumentation terminals.** Implement one
  radio-owning backend with serialized commands, cached bounded telemetry, a
  read-only monitor and a separate controller. Menu 14 remains an alternative
  frontend using the shared pipelines. See [radio controls](docs/radio-control.md)
  and [the monitor](docs/passive-monitor.md).
- [x] Add a scoped [NBFM SINAD estimator](docs/sinad.md) and record repeatable
  RSSI/SINAD rate/power sweeps. The fixed-notch measurements characterize
  their recorded fixtures and settings.
- [ ] Finish combined backend/client CPU and latency qualification across the
  planned recording and rate matrix, including slow-client/disconnect behavior.
  Existing dry-run and physical comparisons are recorded in the
  [runtime plan](docs/runtime-profiling-and-decoder-plan.md).
- [ ] Complete loss/recovery counters, actual scheduling reports, RX
  discontinuity metadata and worker-health reporting. Profile whole-app CPU,
  stage service/wait latency and queues at 1/2/4 MS/s, with recording off/on.
  Optimize measured contributors and preserve accepted FM behavior.
- [x] **Pi Zero 2 W TX queue growth and 4 MS/s compute margin.** Preserve the
  [pre-change baseline](docs/pi-zero-tx-queue-test-2026-10-15.md#physical-baseline-results-2026-10-14):
  1 MS/s filled the legacy 64-frame queue; 4 MS/s saturated CPU 0 and lost
  capture/transport continuity. The implemented
  [hardware-paced design](docs/tx-hardware-paced-design.md) uses bounded driver
  admission, a four-frame application queue, independent capture/adaptive
  resampling, separate worker cores and faster IQ conversion. The verified
  1/4/2 SMI write profile is applied for TX and restored before RX handoff.
  Both Zero 2 W and Pi 4 completed all six microphone/tone trials at 1/2/4 MS/s
  for 180 seconds each with approximately 100 frames/s, bounded queues and zero
  reported driver/capture/audio losses or faults. Same-backend RX→TX→RX passed
  at 1/4 MS/s. User listening checks reported improved 4 MS/s modulation.
  Full conditions and limitations remain in the
  [Zero report](docs/pi-zero-tx-queue-test-2026-10-15.md) and
  [Pi 4 report](docs/pi4-tx-validation-2026-10-15.md).
- [ ] **Complete TX RF and deployment qualification.** Measure physical SWE
  sampling, RF calibration and quantitative signal quality; extend soak and
  repeated PTT testing.
  - [x] Correct RX alignment, native-rate support, TX-window continuity and TX
    sample serialization; retain software and physical evidence linked above.
  - [x] Record the 16 November NBFM rate/power regression with matched Pi 4
    builds, the [28 November Pi 4 FPGA recovery and repeated PTT checks](docs/baselines/20261128-pi4f-tx-startup-investigation/REPORT.md),
    and the [later reciprocal HiF and S1G checks](docs/baselines/20261209-board1-hi-f-qualification/README.md).
  - [ ] Complete calibrated RF and physical SWE acceptance. Extend soak and
    repeated-PTT testing on the supported build matrix using the scoped Pi 4
    and Pi Zero results as baselines.
  - [ ] Validate clean installation and permanent deployment across the supported
    Pi/OS matrix. Backend autostart remains deferred at the user's request.
- [x] Implement adjustable NBFM CTCSS TX encoding and optional RX tone squelch,
  including explicit tone deviation, a shared voice/tone deviation budget
  (default ±2.5 kHz), playback tone rejection and Quindar/PTT/tail handling.
  See [CTCSS implementation and checks](docs/ctcss.md).
  - [x] Record the 22 November conducted check through 90 dB attenuation.
    Matching-tone operation passed and a wrong tone kept RX muted.
  - [ ] Complete external radio/repeater interoperability, weak-signal/false-open,
    RF deviation/spectrum and end-to-end tail-muting acceptance.
- [x] Implement independent NBFM CDCSS TX encoding and RX code squelch,
  with normal/inverted polarity, deviation control, turn-off signaling and
  backend/controller/monitor integration. See [CDCSS](docs/cdcss.md).
  - [ ] Complete external-radio code/polarity, weak-signal and RF/timing acceptance.
- [ ] Add a WBFM multiplex interface, pilot recovery and true stereo DSP/audio
  transport with mono fallback. Measure separation, distortion and lock recovery.
- [ ] Add independent RDS extraction, synchronization/checkwords and station
  metadata, with block-error and reacquisition measurements.
- [ ] Establish DAB+ reception on the full-board HiF/RF24 path using an existing
  decoder first. Verify wideband IQ/filtering and 2/4 MS/s to 2.048 MS/s
  resampling, then choose a separate decoder/backend integration and profile it.

Exit requires repeatable signal-quality, continuity, CPU/latency and physical
reception results, and explicit errors for unsupported configurations.

## Documentation validation backlog

Use the implementation, test reports and physical measurement records to
reconcile outdated instructions, and retain the evidence with its date and
scope. The [September audit](docs/documentation-audit-2026-09-16.md) and
[October audit](docs/documentation-audit-2026-10-16.md) document earlier reviews.
The items below record the remaining documentation work and relevant progress.

- [ ] **DOC-01 — Reproducible installation and permissions (milestone A).**
  Installers use matching kernel headers, discover the running-kernel module
  destination, and build the standalone applications. Existing Trixie and
  Pi 4 build records cover specific installations. Verify clean installs,
  boot-setting values, udev reload/trigger, required device permissions and
  memlock/RT settings for each launch method. Record tools, kernel and Pi
  model, with distinct support evidence for original Zero and Zero 2 W.
  [Additional notes](ADDITIONAL-README.md), [root installation](README.md#installation-troubleshooting),
  [driver](driver/README.md), [SDK build](software/libcariboulite/README.md),
  [test prerequisites](docs/testing.md#prerequisites)
- [ ] **DOC-02 — Kernel maintenance and SMI generalization (A/B).**
  The driver and SMI notes document the current out-of-tree streaming path.
  Decide between maintained out-of-tree packaging and an upstream submission
  effort, document kernel-update handling, and verify load, upgrade and
  rollback. Define the generic streaming API and timing requirements for
  any wider peripheral support. [SMI overview](docs/smi/README.md), [driver](driver/README.md)
- [ ] **DOC-03 — Complete FPGA register contract (B/D).**
  The register table and SPI framing/readback tests cover the implemented
  subset. Resolve the status of `sys_error_status`, mixer FM, LDO control,
  generic PMOD direction/value and external RX sync. Document mixer-enable
  readback versus physical output, reserved bits, reset, clock domains and
  opcode access, and extend register-level tests. [Firmware register reference](firmware/README.md),
  [FPGA tests](firmware/tests/README.md)
- [ ] **DOC-04 — PMOD and LVDS hardware specification (D).**
  The U25 probe and FPGA tests establish specific bench observations and
  reserved-pad behavior. Document revision-specific connector pin numbering,
  electrical levels, current limits, synchronization/GPS PPS behavior and
  peripheral examples. Complete LVDS electrical/timing calculations and
  physical measurements, and check pin allocation against the PA contract.
  [Hardware guide](hardware/README.md), [U25 measurement](docs/u25-clock-measurement-2026-11-06.md)
- [ ] **DOC-05 — EEPROM programming guide (A).**
  Blank-board initialization and UUID-bound frequency records have documented
  backup, write and readback procedures. Establish a supported general-purpose
  utility or target and finish write-protection and restore instructions.
  Verify any additional proprietary data fields against the `hat` code and
  real images. Keep EEPROM and volatile FPGA procedures distinct.
  [EEPROM guide](docs/flashing/README.md#reprogramming-the-eeprom),
  [calibration runbook](docs/board-qualification-and-calibration.md)
- [ ] **DOC-06 — Calibration and RF acceptance testing (A/E).**
  The runbook and registry document conducted board qualification and
  low-converted HiF frequency fitting. Extend them with revision-specific
  fixtures, instruments and measured limits for IQ balance, other tuning
  regions, TX power, sensitivity/noise and route behavior. Identify simulated
  specifications and measured results in the published comparison.
  [Calibration registry](docs/device-calibration-registry.md), [hardware guide](hardware/README.md),
  [root specifications](README.md#specifications)
- [ ] **DOC-07 — Application recipes and examples (C/E).**
  Document the verified Pi 4 Soapy rate change and SDR++ Auto bandwidth results
  in repeatable client/server recipes. Reproduce ALSA loopback routing and
  overruns with selectable audio devices. Verify GNU Radio Python/GRC and conda
  packaging, example dependencies and RX/TX flowgraphs on supported targets.
  Evaluate the Soapy TX route before adding a native sink. [SDR++ evidence](docs/soapy-sample-rate-investigation-2026-11-25.txt),
  [examples](examples/README.md), [Soapy adapter](software/libcariboulite/src/soapy_api/README.md),
  [GNU Radio conda recipe](software/gr-caribouLite/.conda/README.md)
- [ ] **DOC-08 — Resolve historical board failure report (A).**
  The May 2025 logs remain historical evidence. Identify the board, modem
  variant and firmware before attempting to reproduce or close the
  sync/product-ID findings. Record the manufacturer's response if available.
  The later reconstruction qualification is tracked by board UUID.
  [Troubleshooting notes](ADDITIONAL-README.md), [board history](docs/board-rx-validation.md)
- [ ] **DOC-09 — Missing reference material (A).**
  Recover or replace the missing Secondary Memory Interface PDF, Rev1 source
  material and Rev2 shield 3D assets with verified references. Produce the promised
  SDR comparison with dated, attributable specifications. Review external links
  and specification claims. [Root README](README.md)
- [ ] **DOC-10 — Pi 5 feasibility (scope decision).**
  The alternate transport remains a proposal. Decide its scope independently
  of Pi Zero qualification. Identify the actual connectors and interfaces and
  demonstrate the transport before listing Pi 5 as supported.
  [Root Pi 5 note](README.md#note-no-support-for-rpi-5)
