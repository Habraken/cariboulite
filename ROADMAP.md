# CaribouLite development roadmap

Recorded 2026-09-16 from Jan's backlog. This is a proposed implementation
order, not a claim that the features below are complete. Original item numbers
are retained for tracking. Update this document as work is verified.

## Frequency calibration to-do — 2026-11-29

Update, **3 December 2026**: GPSDO harmonic sweeps and corrected validation
now support per-board offset-plus-ppm models for the original board and
reconstructed #2 over 160.7–1124.9 MHz in the low converted HiF RX region.
Corrected capture medians have 3.623 Hz and 2.739 Hz RMS error respectively;
within-capture movement remains larger. Coefficients, raw hashes, metadata,
logs and reproduction scripts are in the
[affine calibration baseline](docs/baselines/20261203-hif-affine-calibration/README.md).
The RX deployment and reproduction #2's TX calibration are recorded below.
Other conversion regions and temperature/restart validation remain pending.

Planned for the next session, **30 November 2026**. Start with manual RX
correction and guided carrier alignment; develop absolute per-board calibration
after a trusted frequency reference is available. These are pending tasks, not
implemented commands or completed calibration.

- [ ] Add a separate, visible manual RX frequency correction in Hz. Keep the
  displayed operating frequency and CW listening pitch independent of the
  correction, and expose the effective tuning in controller/monitor status.
- [ ] Add guided carrier alignment: measure a steady carrier in IQ before the
  narrow CW filter, report signal strength and estimate stability, and propose
  a correction for operator acceptance. Handle weak signals, competing peaks
  and drift without silently selecting an unreliable estimate.
- [ ] Validate manual and guided correction on the nominal 90 dB HiF link,
  including both directions, CW pitch/level, tuning and mode changes, and
  rejection of unreliable measurements. Preserve the working listening gain.
- [ ] Measure offsets at several RF frequencies and repeat after warm-up to
  determine whether a single ppm correction adequately models each board.
- [ ] With a trusted frequency reference, determine each board's absolute
  frequency error and implement consistent RX/TX tuning correction. Do not
  assign the current relative error to one board or split it equally without
  independent measurements.
- [ ] Save board calibration against the CaribouLite UUID, with provenance,
  measurement conditions and validity information, so it follows the board
  when moved between Pis. Keep relative link alignment distinct from absolute
  board calibration.
- [x] Implement UUID-bound EEPROM storage and runtime correction for low
  converted HiF RX and TX. The write procedure backs up the full EEPROM and
  verifies readback. The 3 December RX and 7 December TX records retain their
  own measured bounds. Verify separately that calibration follows each board
  when it moves between Pis.
- [ ] **Full-range frequency calibration — agreed 4 December 2026.** Extend
  validated per-board correction toward operation across **30 MHz–6 GHz**.
  The deployed RX bounds are 160.7–1124.9 MHz. Reproduction #2's deployed TX
  bounds are 30.1–1900 MHz. Both ranges reflect the bench measurements.
  Review earlier 50 MHz and 15th-harmonic measurements, collect missing evidence,
  and validate the low converted, native mixer-bypass and high converted paths
  and their boundaries. Qualify RX and TX separately and update the applicable
  EEPROM records after validation. Leave the deployed calibration range as it
  is until this follow-up work is undertaken.

TX follow-up evidence, **4 December 2026**: [board #2's user-reported
50–500 MHz carrier measurements](docs/baselines/20261204-board2-tx-frequency/analysis.json)
support provisional ppm-only and offset-plus-ppm fits. The initial 430.1 MHz
reading was 448 Hz low; a follow-up was 485 Hz low, a 37 Hz change. The latter
is approximately 12 Hz below the seven-point affine prediction. Slow drift of
approximately ±10 Hz was also reported at 430.1 MHz; fit scatter is not an absolute
accuracy estimate. Investigate warm-up and transmitter/receiver repeatability
before installing TX calibration.
These observations have not been installed as TX calibration.

TX calibration, **7 December 2026**: [reproduction #2's GPS-referenced
record](docs/baselines/20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json)
records −1.100524 ppm physical TX error with a zero fixed offset for low
converted HiF from 30.1 to 1900 MHz. At four frequencies outside the fit, the
corrected capture medians had 4.44 Hz RMS error. Board #2's TX record is now
programmed alongside its RX record. Two full readbacks matched the reviewed
image, and the installed SDK loaded both records as the `pi` user. A conducted
430.100 MHz native-CW check put the carrier inside the ±50 Hz passband after
the externally referenced SDRconnect server was returned to 0 ppm. Jan then
confirmed clear native CW at 430.100 MHz with reproduction #2 transmitting and
the original CaribouLite receiving, both tuned to the same nominal frequency.

Original board TX calibration, **9 December 2026**: the [GPS-referenced
record](docs/baselines/20261209-original-hif-tx-calibration/original-hif-tx-calibration.json)
covers low converted HiF from 30.1 to 1900 MHz. The measured TX model has a
+3.763 Hz offset and −2.164551 ppm proportional error. Corrected capture
medians at the four frequencies outside the fit and the 430.100 MHz checkpoint
had 3.77 Hz RMS error. At 430.100 MHz the median error went from −927.34 Hz
to −1.90 Hz. The TX record is programmed alongside the existing RX record.
Two full readbacks matched the reviewed EEPROM image, and the installed SDK
loaded both records as the `pi` user.

Next bench steps:

- [ ] Check the reverse 430.100 MHz CW path with the original transmitting
  and reproduction #2 receiving, using the activated calibration records.
- [ ] Once both directions are aligned, repeat the [audio level measurements](docs/rx-audio-levels.md)
  and compare them with the current `matched` trims. Start with CW. Confirm the
  carrier centre in IQ and hold TX power, attenuation, sample rate, RX filter,
  listening pitch and playback volume fixed. Compare steady key-down RMS and
  peak levels with the previous centred replay, then recheck the other modes
  with their test tones and filter settings held fixed.

Subsequent bench sessions:

- [ ] Test RX and TX frequency accuracy on the three remaining reproduction
  boards and calibrate each direction against that board's verified UUID.
- [ ] For each result, record the RF path and measured bounds, validate the
  correction at frequencies outside the fit, then program and verify the
  corresponding EEPROM record.

Earlier relative alignment reported by Jan: reconstructed board #2 on pi0b-trixie
transmits at 430.100000 MHz; the original board on pi0a-trixie receives at
430.100812 MHz. The +812 Hz relative correction restored clear CW at the
correct pitch with a 500 Hz filter, 600 Hz listening pitch and the `matched`
gain profile. It is approximately 1.89 ppm at this RF frequency, not an absolute
calibration or evidence that this correction applies across all frequencies
and temperatures. See the earlier same-board-pair
[CW receive measurements](docs/baselines/20261128-cw-receive/README.md).

## Progress review — 2026-11-16

This update preserves milestones A–I, the documentation backlog and their exit
criteria. It records implementation and acceptance separately; an implemented
feature does not close a milestone's remaining route, platform, RF or endurance
requirements. Checked tasks are complete only within their stated scope.

Current work is on `dev-fpga-pa-control`; implementation and measurement evidence
through `804247b` is reviewed here. This does not claim that later branch work
has been merged into `main` or published. The October branch records below are
historical milestones.

| Milestone | Position at this review | Remaining acceptance / deliverables |
| --- | --- | --- |
| A — Documentation and regression coverage | Extensive software checks and reproducible NBFM/AM bench records | Reproducible installation guide, supported-platform coverage and complete RF acceptance |
| B — Shared radio/stream/DSP core | Shared application profiles, pipelines and standalone DSP implemented | Shared control across public adapters, lifecycle consolidation and build/source organization |
| C — Transceiver and modes | NBFM RX/TX, mono WBFM RX, narrow-voice AM RX/TX, squelch and audio controls implemented | Menu 15 workflow, remaining route/operational acceptance, USB/LSB, CW and BPSK/QPSK |
| D — FPGA/PA sequencing | A5 baseline acceptance recorded in receiver-side working notes; B1 interface contract in progress | Reconcile those notes into versioned documentation; finish electrical/timing specification, PA RTL/host integration and physical qualification |
| E — Platforms and external interfaces | Pi 4 and earlier Zero 2 W trials recorded | Latest-build platform requalification, network audio/PTT, GNU Radio RX/TX and exploratory Dire Wolf work |
| F — Editable KiCad reconstruction | Goal retained; no completed project recorded | Reconstruction and all stated comparison/verification deliverables |
| G — First NBFM QSO | Bench capability and measurements established | Complete and record two-way contact with the selected station/switching arrangement |
| H — First QO-100 QSO | Goal retained; station milestone not accepted | Station design, selected mode, RF/switching qualification and recorded contact |
| I — Profiling and receiver extensions | Backend/controller/monitor and hardware-paced TX implemented; native-rate and quality instrumentation extended | Full CPU/latency/health qualification, deployment matrix, CTCSS, stereo, RDS and DAB+ |

Recent evidence:

- [RX alignment correction](docs/alignment-fix-validation-2026-11-13.md),
  [native RX rates](docs/rx-native-rates-validation-2026-11-13.md),
  [native TX rates](docs/tx-native-rates-validation-2026-11-13.md) and
  [TX-window continuity](docs/tx-window-restart-validation-2026-11-14.md).
- [TX wire-byte-order correction](docs/smi-tx-byte-order-fix-2026-11-15.md)
  and [AM DAC candidate qualification](docs/am-dac-candidates-2026-11-15.md).
- [NBFM post-fix sweep](docs/nbfm-post-wire-fix-sweep-2026-11-16.md): eight
  native RX rates and eight native TX rates from 400 kS/s to 4 MS/s, with
  224 transmitting points and 16 TX-off baselines on the nominal 90 dB RF24
  link at 430.100 MHz. Recorded transport counters stayed zero. No SINAD gain
  over the historical sweep was established; mean differences were about
  -0.30 dB on the RX axis and -0.40 dB on the TX axis. One brief dip was retained
  and did not recur in three follow-up repetitions. This is neither an 8-by-8
  rate matrix nor calibrated sensitivity, full-route or endurance acceptance.
- [AM reception](docs/am-voice-rx.md), [AM transmission](docs/am-voice-tx.md)
  and [calibrated playback, live volume and metering](docs/rx-audio-levels.md).

The implemented boundaries follow the intended architecture below: DSP operates
on explicit sample blocks; pipelines own workers/queues; applications share
validated profiles; the backend owns local control and publishes cached status.
Remaining consolidation belongs to B: move reusable transition/recovery policy
out of application orchestration, extend shared control/stream contracts to
public adapters, give additional TX waveform families clearer implementation
boundaries, and unify build/deployment checks. The standalone backend Makefile
and CMake applications currently require separate builds. No wholesale rewrite
or new architecture goal is introduced by this review.

## Pending hardware checks — 2026-11-06

- [ ] Cross-check the U25 clock measurement on the known-good original reference
  board using the **exact same divide-by-32 FPGA image** as the reproduction
  board, verified against the SHA-256 in the
  [measurement procedure](docs/u25-clock-measurement-2026-11-06.md).
  Measure J6 pin 7 with ground on pin 9 or 10; a 125 MHz U25 should read
  **3.90625 MHz / 256 ns**. Record board identity, actual frequency, scope/probe
  settings and a scope photograph, then restore the original radio firmware.
  Pending the user's board swap; the reference-board measurement has not run.

## Historical branch milestone — 2026-10-16

The accepted development work through FM refactoring step 4 is merged into
`main` at `7da1ee0`. New receive-mode development starts on
`dev-additional-modes`; the original `dev` branch is retained. NBFM TX/RX and
mono WBFM RX are implemented. CW listening, AM and SSB are next in the
[demodulator plan](docs/demodulator-architecture-research.md); they are not yet
implemented modes. The completed FM extraction preserves signal behavior,
legacy APIs, streaming guards and mode-specific squelch capabilities.

The `dev-passive-monitor` branch was merged into `main` at `069fab3` on
2026-10-16. This includes the standalone radio backend, local controller and
passive monitor, live RX controls, half-duplex NBFM TX, FPGA controls and
hardware-paced TX. The
[Pi Zero 2 W](docs/pi-zero-tx-queue-test-2026-10-15.md) and
[Pi 4](docs/pi4-tx-validation-2026-10-15.md) reports record the completed transport
and listening checks. At that review, other receive modes, stereo/RDS, DAB+,
configurable CTCSS, network audio/PTT and the external-PA sequencer remained
open; see the current implementation status below. The
[2026-10-16 documentation audit](docs/documentation-audit-2026-10-16.md) records
this source review; it is not a new hardware qualification.

## Development order and current position

### Original agreed order — 2026-10-17

The following records the original order. November work subsequently advanced
AM and transport diagnosis ahead of complete external-PA integration, as agreed
with the user; the PA and complete-transceiver acceptance goals remain open.

1. Finish shared radio configuration and status for the test app and standalone
   backend. The same explicit configuration must produce matching hardware
   settings, with requested values distinct from fresh, valid readbacks.
2. Establish FPGA build headroom, then add external-PA control. First complete
   the [detailed step-2 execution plan](docs/fpga-pa-control-plan-2026-10-17.md), building on
   the existing [synthesis/routing and LVDS timing experiments](docs/lvds-fmax-next-test-2026-10-08.md),
   recording resource use, repeatability and timing margin before selecting build
   settings. The early CE2 parallel-refinement build failed LVDS timing; later
   CE2 serial-refinement results and baseline acceptance are summarized in D.
   RAM is already fully used, so account for the additional
   logic without adding RAM or relaxing the clock constraints. After accepting the
   baseline, integrate and measure the selected FPGA output interface. The B1
   working contract selects one active-high PA enable; its complete electrical
   interface and measured timing profile remain to be qualified. Coordinate PA
   control with shared TX start/stop/abort and RX handoff, and verify output behavior with the PA disconnected before
   testing the complete chain. See [milestone D](#d-fpga-antennapttpa-sequencer-item-6).
3. Complete reproducible end-to-end NBFM transceiver acceptance, including RF/audio
   measurements, extended operation and repeated PTT/recovery checks, followed by
   the first two-way NBFM contact.
4. Extend reception with CW listening, then AM and USB/LSB through the existing
   audio/DSP interfaces.

The original complete-transceiver demonstration retains its FPGA/PA sequencing
requirements. Bench tests through attenuation do not require an external PA and
do not close that demonstration milestone.

### Agreed updates through 2026-11-16

- Shared test-app/backend configuration and status are implemented and accepted
  within the scope recorded under B.
- Transport framing, native RX/TX rates and TX wire accuracy were addressed,
  tested and committed before repeating the power/rate sweep.
- The user's additional-mode plan starts with narrow-voice AM RX, then AM TX,
  followed by USB/LSB. AM RX/TX and the intervening audio calibration, live volume
  and level-metering work are implemented. Broadcast AM RX remains a later
  extension; CW and PSK goals remain in C.
- Underlying AM low-level artifacts were investigated before adding further
  modes or aviation-inspired processing. The integrated opt-in DAC shaping
  passed the recorded listening and measurement checks. The requested NBFM
  regression sweep is now complete. These results are evidence for the next
  planning decision, not automatic acceptance of all AM/RF requirements.
- USB/LSB and aviation-inspired speech processing remain deferred pending the
  next agreed implementation step. External PA, QSO, platform/interface and
  broadcast-decoder goals remain intact; this review does not choose a new
  implementation priority or authorize their hardware operation.

### SSB transmitter first pass — 2026-11-19

- USB and LSB voice TX are implemented in the standalone backend. See the
  [SSB TX bench procedure](docs/ssb-voice-tx.md) for software results and the
  receiver checks at 430.100 MHz.
- The original CaribouLite on pi4g-trixie is the transmitter. pi4f-trixie is
  assigned the receiver role, with the RSP2pro on the 90 dB attenuated link.
  The RSP2pro spectrogram confirmed USB and LSB placement on the bench link.
  Quantitative RF image rejection and SSB reception development remain open.

### SSB receiver first pass — 2026-11-19

- USB and LSB reception are implemented in the standalone backend, including
  offset tuning and fine frequency selection through the controller.
- pi4f-trixie recovered both matching sidebands from pi4g-trixie over the 90 dB
  cabled HiF link at 430.100 MHz. See the [SSB RX bench report](docs/ssb-voice-rx.md)
  for opposite-mode measurements and the scope of the RF check.

### Voice compression follow-up — 2026-11-19

- [ ] After the SSB implementation, add a shared microphone audio compressor
  for all voice TX modes, starting with NBFM, AM, USB and LSB. Lift quiet
  speech and limit loud peaks before modulation. Verify recovered speech levels
  and each mode's modulation limits over the attenuated bench link.

### Predictable listening levels and fewer operator commands — 2026-11-22

The radio currently has a terminal interface rather than a physical control
panel. Typing commands and repeatedly adjusting settings takes operator time.
The agreed goal is **select frequency and mode, then listen**, with predictable
speech loudness and minimal intervention while retaining advanced controls.
This is an operational goal for milestone C, not a completed feature.

- [ ] Keep one operator-selected `rx volume` setting across mode, frequency and
  station changes. Make normal operation possible without iterative per-mode
  gain adjustments; retain RF gain, normalization and trim overrides for unusual
  conditions and diagnosis.
- [ ] Separate mode calibration from automatic leveling. Calibrate comparable
  modulation to comparable playback levels, then add bounded received-speech
  leveling for differences between stations and modulation levels. Keep RX
  leveling separate from the TX microphone compressor/limiter.
- [ ] Make leveling aware of squelch and signal presence. Do not chase or boost
  empty-channel noise during pauses or loss of carrier. Define gain limits,
  attack/release, startup and reacquisition behavior, and readable status.
- [ ] Treat the existing `matched` profile as a dated bench reference, not a
  universal listening profile. Account for AM carrier-normalization gain limits,
  mode-specific receive behavior, and the difference between antenna reception
  and the nominal 90 dB attenuated coax fixture.
- [ ] Validate perceived speech loudness, intelligibility, clipping, noise
  behavior and required operator interventions across NBFM, AM, USB and LSB.
  Include quiet/loud talkers, weak/strong stations, empty channels, mode changes
  and signal loss/recovery. Distinguish digital PCM levels from ALSA/headset
  playback levels; compare Pi Zero 2 W and Pi 4 with matched software/settings.
  Agree and record acceptable loudness variation and intervention counts before
  declaring operational acceptance; equal meter readings alone are insufficient.

Jan's current user-selected Jabra listening override is:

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

The effective mode trims are NBFM −10 dB, AM −7 dB, USB/LSB 0 dB and WBFM
0 dB. Overrides follow `matched` so they replace its corresponding values.
This records a practical listening preference for the current setup, not a
new measured calibration or acceptance of automatic leveling. See
[RX audio levels and current listening override](docs/rx-audio-levels.md#current-listening-override--2026-11-22)
for the distinction from RF gain and live volume. These launch settings do not
start TX.

## Existing foundation

- Hardware modules already live under `software/libcariboulite/src/`:
  `at86rf215`, `rffc507x`, `caribou_fpga`, `caribou_smi`, `io_utils`, and `hat`.
  Kernel code lives in `driver/`; FPGA RTL and simulations live in `firmware/`.
- The eight-step audio/DSP extraction is complete: `app_menu.c` selects
  configuration and displays status; TX/RX pipelines own workers and transport.
  Standalone NBFM DSP uses explicit sample contracts with ALSA, tone and memory
  adapters. This does not complete the broader shared-radio-core milestone.
- Software regression tests exist in `software/libcariboulite/tests/`.
  FPGA checks and their coverage limits are documented in
  [firmware/tests/README.md](firmware/tests/README.md).
- `software/gr-caribouLite/lib/` contains a receive source implementation.
  The Soapy adapter is in `software/libcariboulite/src/soapy_api/`.
  GNU Radio TX and RX end-to-end validation remains a backlog item.

The audio/DSP work has an [incremental plan with physical checkpoints](docs/audio-dsp-refactor-plan.md)
and a dedicated [interface reference](docs/audio-dsp-interfaces.md). The
[extension guide](docs/audio-dsp-extension-guide.md) includes a hardware-free
round-trip example and the procedure for adding adapters or another modem.

## Intended module boundaries (items 1 and 2)

Keep the existing public API usable while extracting one responsibility at a
time. Define interfaces and build targets before moving entire directories.

| Layer | Responsibilities | Boundary |
| --- | --- | --- |
| Bus access | SPI transactions, GPIO access, SMI transport | Explicit ownership, timeouts, cancellation and error reporting |
| Hardware devices | Modem, mixer, FPGA, board RF switches and PMOD | Register operations and capabilities; no audio or UI dependencies |
| Radio control | Frequency planning, modem path, gains, bandwidth, RX/TX state | Validated configuration and one owner of hardware transitions |
| Sample streaming | RX/TX queues, sample conversion, pacing and shutdown | Document format, rate, timestamps if available, buffer lifetime, partial transfers and overflow/underflow |
| DSP | Modulators, demodulators, resampling and squelch | Hardware-independent processing of sample blocks with explicit state |
| Adapters | ALSA, network audio/PTT, SoapySDR, GNU Radio, possible Dire Wolf integration | Translate external data/control into shared radio and stream APIs |
| Applications | Diagnostic menu and user workflows | Select configuration and report state; delegate radio/DSP operations |

Separate modem path (`rf09`/`rf24`) from the board RF connector/mixer route.
Keep audio rate, modem IQ rate, processing rate and RF bandwidth distinct.
Configuration should carry units, defaults, supported ranges and relationships;
reject unsupported combinations before changing hardware. Retain named hardware
constants and justified DSP coefficients rather than making every literal a
user setting. Document thread ownership, stop deadlines and error recovery.

## Milestones and acceptance criteria

### A. Establish documentation and regression coverage (items 0 and 3)

- [ ] Rework [ADDITIONAL-README.md](ADDITIONAL-README.md) into a reproducible
  guide: prerequisites, build/install, FPGA selection, use, troubleshooting.
  Separate historical patches from current instructions and record the tested
  source revision, OS/kernel, Pi model and firmware for each verified recipe.
- [x] Inventory existing tests and provide a [documented entry point](docs/testing.md)
  for hardware-free checks, separate from physical/RF procedures.
- [ ] Complete meaningful unit coverage for configuration validation, DSP
  vectors, squelch state and sequencing, and integration coverage for partial
  I/O, timeout, overflow/underflow, cancellation and repeated start/stop.
  - [x] Implement focused regressions for shared profiles, DSP, squelch,
    lifecycle/ownership, framing, partial transfers, pacing and TX serialization;
    retain [test entry points](docs/testing.md) and linked validation records.
  - [ ] Audit coverage against the full acceptance/platform matrix and close
    remaining gaps; existing suites do not establish universal fault coverage.
- [ ] Complete RX/TX hardware baselines and reproducible end-to-end procedures,
  including signal source/load, levels, expected output and pass criteria.
  - [x] Record RF24 NBFM native-rate/power baselines, post-wire-fix comparison,
    and scoped AM RX/TX measurements/listening records linked above.
  - [ ] Extend acceptance to remaining supported routes/configurations,
    calibrated RF limits, endurance and complete station workflows.

Exit: repeatable checks protect the behavior that will be moved during refactoring;
installation claims are tied to evidence. Hardware results are not inferred from
simulations or an existing binary.

### B. Extract a shared radio/stream/DSP core (items 1 and 2)

Progress: the audio/DSP extraction and reusable pipelines are implemented, and
both menu 14 and the standalone backend use them. The backend serializes local
commands and publishes cached status. Broader directory/build reorganization and
configuration across all public adapters remain open; see
[interfaces](docs/audio-dsp-interfaces.md) and [radio controls](docs/radio-control.md).

2026-10-17 application update: the focused shared configuration/status work in
near-term step 1 is implemented and functionally accepted. Both applications use
common validated radio profiles and checked modem snapshots; the pipelines own
filter/rate application and verification, including idle RX initialization.
Requested settings and observed register values are distinct, and menu polling no longer changes TX
settings or clears interrupt/status latches. See the
[shared contract and verification commands](docs/shared-radio-configuration.md).
Jan confirmed on-air NBFM TX/RX operation in both applications and working WBFM
reception after the update. Quantitative RF measurements remain separate.
Broader public adapter configuration and directory/build reorganization below
remain open.

- [ ] Complete extraction of menu-owned streaming, radio control and audio
  handling behind the interfaces above, preserving NBFM and public entry points.
  - [x] Complete the eight-step audio/DSP extraction and reusable RX/TX pipelines
    used by menu 14 and the standalone backend.
  - [ ] Consolidate reusable transition/recovery policy still held in application
    orchestration and extend the common control/stream API to public adapters.
- [ ] Complete centralized runtime configuration and capability validation,
  replacing scattered rate, buffer and timeout assumptions with documented settings.
  - [x] Share validated test-app/backend radio profiles and checked snapshots;
    implement native 4 MHz/divider RX/TX rate contracts and explicit unsupported
    combination rejection within those application paths.
  - [ ] Complete cross-adapter configuration/capability coverage and remaining
    buffer, timeout and lifecycle policy consolidation.
- [ ] Organize build targets and source directories along the module boundaries;
  update includes, installation rules, examples and documentation together.
  Include a build/deployment path that verifies both standalone backend/controller
  and CMake applications, avoiding stale executables from separate build systems.

Exit: the menu and an adapter can use the same control/stream API, DSP can be
exercised without hardware, and regression checks pass after each extraction.

### C. Squelch and a first VHF/UHF transceiver (items 4 and 5)

Implementation update: independent RX noise and RSSI squelch modules and menu-14
toggles are implemented and accepted by Jan after adjusting the carrier
thresholds to -97/-102 dBm. See
[RX squelch](docs/rx-squelch.md) for current thresholds and validation.
Menu 14 now also implements [separate TX/RX frequency controls](docs/monitor-frequency.md);
physical acceptance of this addition is pending.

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
- [ ] Add SSB (USB/LSB), AM and CW with per-mode DSP tests and hardware checks.
  - [x] Implement narrow-voice AM RX/TX through the existing pipelines, with
    software checks and recorded RF24 listening/measurement acceptance.
  - [x] Implement backend calibrated playback, live volume and level metering
    across NBFM, mono WBFM and AM; preserve legacy standalone PCM scaling.
  - [ ] Deliver predictable listening levels with minimal operator commands;
    acceptance and Jan's current override are recorded in the
    [2026-11-22 operational goals](#predictable-listening-levels-and-fewer-operator-commands--2026-11-22).
  - [x] Qualify the opt-in AM DAC-shaping option on the recorded fixture;
    default remains off and no universal RF-linearity claim is made.
  - [ ] Complete remaining AM route/operational qualification; add broadcast AM
    RX later as requested. Aviation-inspired processing is a deferred refinement,
    not a substitute for underlying signal-path acceptance.
  - [x] Implement [manual CW and keyed NBFM audio](docs/cw.md) in the backend,
    controller and monitor, with offline keyer/DSP/session tests. Physical USB,
    practice sidetone, both TX paths and native RX passed subjective testing
    at 12 WPM. Quantitative sidetone latency, RF envelope and TX/RX timing
    acceptance remain pending.
  - [x] Add [uniform USB HID call-button PTT](docs/radio-control.md#usb-hid-call-button-ptt):
    call toggles TX, disconnect only stops TX, and the previous RX state is
    restored. Descriptor-based discovery and H650e/Jabra adapters passed
    software tests and live NBFM checks; other models need qualification.
  - [ ] Implement and accept USB/LSB RX/TX and CW, retaining explicit per-mode
    contracts, software tests and physical checkpoints.
- [ ] Add BPSK/QPSK after defining symbol rates, filtering, synchronization and
  whether the interface exposes symbols, bits or framed packets. Keep further
  modes extensible and expose only implemented modes as selectable.

Exit: supported configurations operate on each supported route, invalid choices
are explained, and mode/path changes leave the radio in a defined state.

### D. FPGA antenna/PTT/PA sequencer (item 6)

Status review, 2026-11-16: early LVDS failures were followed by successful
CE2 serial-refinement experiments. Preserved receiver-side working notes
`docs/fpga-a5-baseline-2026-10-17.md` on pi4f record A5 accepted for PA development:
three seed-16 builds plus seeds 1, 2 and 3 passed, using 1035/1280 logic cells
and 16/16 RAM blocks. User RF/start-stop/reset and accessible-pad acceptance
are recorded, with two inaccessible mixer pads electrically unmeasured.
Those notes and `docs/fpga-b1-pa-interface-2026-10-17.md` remain uncommitted
receiver-side documents at this review; they must be reconciled with the
[versioned execution plan](docs/fpga-pa-control-plan-2026-10-17.md).
A5 acceptance applies to its selected candidate, not every image: the recent
radio tests restored the packaged rollback image and do not requalify PA RTL.

B1 selects one active-high PA enable with external relay/PA sequencing and
PA-off-only behavior on host loss. Electrical loading/default states and a
measured lead/release/lease timing profile remain open. No PA RTL or integrated
PA host control is implemented. Preserve the
[LVDS experiment history](docs/lvds-fmax-next-test-2026-10-08.md) and all actual
clock/resource constraints; the complete PA design needs its own qualification.

- [x] Complete and accept the LVDS baseline before sequencer integration, within
  the A5 scope and limitations recorded in the receiver-side notes above.
- [ ] Reconcile and version the preserved A5/B1 records without overwriting
  receiver-side documentation changes or implying they describe deployed PA logic.
- [ ] Specify board pin allocation, electrical polarity, external PA interface,
  PTT sources, timing constraints and host/FPGA responsibility before RTL work.
- [ ] Implement explicit RX, TX preparation, TX active, TX shutdown and fault
  states. Define antenna switching, PA enable and RF start/stop ordering from
  the actual hardware requirements, with configurable delays and TX inhibit.
- [ ] Define reset, host loss, stream starvation, conflicting PTT and emergency
  stop behavior. Add status/capability registers and firmware compatibility checks.
- [ ] Simulate transitions and failures, then measure physical timing with the
  external PA disabled before validating the complete chain.

Exit: measured ordering and failure behavior match the agreed timing specification.
This is required before enabling external-PA operation through any interface.

### E. Platform and external interfaces (items 7, 8 and 9)

- [ ] **Pi Zero:** distinguish original Zero/Zero W from Zero 2 W; record OS
  architecture and build compatibility per board. Measure CPU, RAM, sustained
  rates, dropped samples, audio latency and repeated PTT cycles. Publish supported
  configurations and duration/results of soak tests.
- [ ] **Ethernet audio/PTT:** define audio format, packet timing, jitter buffering,
  control ownership and session behavior. Support NBFM, SSB and AM through the
  same audio/control adapters. Test loss, reordering, disconnect/reconnect and
  PTT timeout; loss of the controlling session must release transmit.
- [ ] **GNU Radio:** evaluate the existing source and Soapy route before deciding
  whether a native sink is needed. Supply working RX and TX flowgraphs and test
  rate/frequency changes, stream errors, sustained operation and shutdown on hardware.
- [ ] **Dire Wolf (exploratory):** establish the desired audio/PTT interface and
  packet workflow before selecting an integration mechanism.

Exit: each supported platform/interface has a repeatable example and recorded
end-to-end results; receive-only success does not count as TX validation.

### F. Reconstruct the hardware as an editable KiCad project (item 10)

Added 2026-09-16. Re-create the schematics in KiCad and reconstruct the PCB
layout from the existing Gerber and drill files. Use the existing Rev2.8
reproduction work as the starting reference; confirm the exact revision and
Full/ISM variant against the source artifacts before reconstruction.

Sources: [schematic PDFs](hardware/rev2/schematics/),
[PCB manufacturing files](hardware/rev2/pcb/),
[BOM and placement data](hardware/rev2/assembly/), and
[reproduction context](cariboulite_rev2_8_reproduction_context.md).

- [ ] Inventory and freeze the reference artifacts, including revision, variant,
  units, layer order, coordinate origin, stack-up and drill spans. Record gaps
  and conflicting information before using it to define the KiCad project.
- [ ] Re-create schematic sheets, symbols, reference designators, component
  values, pin mappings and nets. Cross-check against the original PDFs and BOM;
  keep project-specific symbols and footprints with the project.
- [ ] Reconstruct an editable PCB with footprints, pads, tracks, copper zones,
  vias, board outline, cutouts, mask and silkscreen from the manufacturing data.
  Use placement data and schematics to recover component identity and net
  assignments; record ambiguities that the Gerbers alone cannot resolve.
- [ ] Reconcile schematic and PCB connectivity, footprint geometry, component
  positions/orientations, layer stack and through/blind via definitions. Preserve
  RF routing geometry and grounding details when reproducing the reference.
- [ ] Run electrical and design-rule checks, reviewing and documenting exceptions.
  Export Gerbers and drills from KiCad and compare them with the original files
  layer by layer, including dimensions, holes, copper clearances and connectivity.
- [ ] Deliver the KiCad project, local libraries, reconstruction notes and a
  comparison report identifying every unresolved discrepancy. Document the
  KiCad version and the procedure for regenerating manufacturing outputs.

Exit: the project is editable, schematic and PCB connectivity agree, and
manufacturing-output comparisons have no unexplained discrepancies. Keep the
original manufacturing artifacts as the reference; adoption of regenerated
outputs for a production run requires a separate manufacturing review.

### G. First on-air NBFM QSO (item 11)

A practical milestone: use CaribouLite to complete a two-way NBFM contact.

- [ ] Prepare a working NBFM RX/TX setup with audio routing, PTT and a suitable
  antenna path; verify transmit/receive switching and audio on the bench first.
- [ ] Complete an on-air QSO and confirm intelligible audio in both directions.
- [ ] Record the date, band/frequency, station setup, software/firmware revisions,
  signal/audio reports and any problems to feed back into the roadmap.

Exit: a completed two-way NBFM QSO using CaribouLite for both RX and TX.
Depends on the NBFM work in C and the switching requirements of the chosen setup.

### H. First QO-100 QSO using SSB, CW or PSK (item 12)

A further practical milestone: use CaribouLite in a complete station to make a
QO-100 contact using at least one of SSB, CW or PSK.

- [ ] Define the station architecture and CaribouLite's RX/TX roles, including
  the required external RF equipment, frequency reference, antenna system,
  monitoring and PTT/PA control.
- [ ] Implement and bench-validate the selected mode, frequency stability,
  transmit quality, receive chain and switching/sequencing for that setup.
- [ ] Check the current QO-100 operating guidance and band plan when preparing
  the station; record the selected mode and operating configuration.
- [ ] Complete a two-way QSO and record the station diagram, software/firmware
  revisions, mode, reports and any remaining improvements.

Exit: a completed QO-100 QSO using SSB, CW or PSK with CaribouLite's role
explicitly documented. Depends on the selected mode in C, the station design,
external-PA sequencing in D where used, and audio/data adapters as needed.

### I. Runtime profiling, broadcast decoding and adjustable CTCSS

Added 2026-10-10 from Jan's requested receiver/transceiver extensions. NBFM
and WBFM listening is reported free of obvious gaps or pops. The
[runtime review and decoder plan](docs/runtime-profiling-and-decoder-plan.md)
records implemented instrumentation and the remaining decoder work. The local
backend/controller/monitor and TX transport changes below are implemented;
stereo/RDS and DAB+ are not. Adjustable NBFM CTCSS TX encoding and RX tone
squelch are implemented; physical interoperability and RF acceptance remain open.

- [x] **Separate local control and instrumentation terminals.** Implement one
  radio-owning backend with serialized commands, cached bounded telemetry, a
  read-only monitor and a separate controller. Menu 14 remains an alternative
  frontend using the shared pipelines. See [radio controls](docs/radio-control.md)
  and [the monitor](docs/passive-monitor.md).
- [x] Add a scoped [NBFM SINAD estimator](docs/sinad.md) and record repeatable
  RSSI/SINAD rate/power sweeps. Preserve the fixed-notch, uncalibrated-link
  limitations and distinguish measurement instrumentation from RF acceptance.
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
  - [x] Deploy matched current backend/controller/library builds on both Pi 4
    radios and record the 16 November NBFM rate/power regression sweep.
  - [ ] Complete calibrated RF and physical SWE acceptance, extended soak/PTT
    testing and requalification of the latest implementation on Zero 2 W and
    other claimed platforms. Earlier Zero 2 W trials predate the recent fixes.
  - [ ] Validate clean installation and permanent deployment across the supported
    Pi/OS matrix. Matched builds on two existing Pi 4 installations do not close
    this requirement; backend autostart remains deferred at the user's request.
- [x] Implement adjustable NBFM CTCSS TX encoding and optional RX tone squelch,
  including explicit tone deviation, a shared voice/tone deviation budget
  (default ±2.5 kHz), playback tone rejection and Quindar/PTT/tail handling.
  See [CTCSS implementation and checks](docs/ctcss.md).
  - [x] User-reported two-Pi physical link check through 90 dB attenuation:
    matching-tone operation passed; a wrong tone kept RX muted (2026-11-22).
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

Exit: each enabled feature has repeatable signal-quality, continuity, CPU/latency
and physical-reception results; unsupported configurations fail explicitly.

## Suggested order

The following remains the broad dependency guide; the dated development-order
updates above record the actual agreed sequence and current position.

Start A, then B, then deliver C incrementally. Specify D early so the shared
control API accommodates sequencing. Start Pi testing after B and repeat as DSP
and adapters are added. Ethernet and GNU Radio integration can build on the same
core once stream/control ownership is stable. Maintain documentation and tests
through every milestone, rather than leaving them until the end. Hardware
reconstruction (F) can proceed alongside the software work and support the
revision-specific PMOD/LVDS and calibration documentation (DOC-04/DOC-06).

Decisions to resolve during design: exact Pi Zero models, physical antenna/PA
wiring, remaining route/rate/bandwidth qualification, SSB/CW and broadcast-AM
requirements, BPSK/QPSK data interface and network latency targets.

## Documentation validation backlog

Process: when a README TODO or an outdated instruction is encountered, complete
it using implementation or measured evidence where possible. Otherwise retain a
short status note at its source and add a linked task here. Do not treat source
inspection, successful compilation and hardware validation as interchangeable.
This review refreshes roadmap status only; older interface/research documents
may still contain dated mode/rate descriptions. Reconcile those summaries with
the implementation without replacing their historical evidence.
The [2026-09-16 audit](docs/documentation-audit-2026-09-16.md) records the initial
pass; the [2026-10-16 audit](docs/documentation-audit-2026-10-16.md) records the
current review and corrected status claims.

- [ ] **DOC-01 — Reproducible installation and permissions (milestone A).**
  Sources: [additional installation notes](ADDITIONAL-README.md),
  [root installation instructions](README.md#installation-troubleshooting),
  [driver installation](driver/README.md), and
  [library build](software/libcariboulite/README.md).
  Current installers use matching versioned kernel headers and discover the
  running-kernel module destination; the root installer builds the standalone
  applications and selects `/boot/firmware/config.txt` when present. Preserve the
  reported Zero 2 W/Trixie installation and Pi 4 recursive-build evidence, then
  validate clean installs across the claimed platform matrix. Fix presence-only
  boot-setting checks and verify udev reload/trigger behavior. Establish the actual
  need for memlock/RT limits per launch method, replace broad device permissions
  with the required access, and test unprivileged operation. Record commands,
  package/tool versions and Pi model. The original Zero and Zero 2 W must be
  distinguished; the existing 64-bit recipe cannot establish original-Zero support.
- [ ] **DOC-02 — Kernel maintenance and SMI generalization (A/B).**
  Sources: [SMI overview](docs/smi/README.md), [driver](driver/README.md).
  Decide between maintained out-of-tree packaging (including kernel-update
  handling) and an upstream submission effort. Define the proposed generic
  streaming API and bus timing requirements before promising general peripheral
  support. Validate loading, upgrade and rollback across supported kernels.
- [ ] **DOC-03 — Complete FPGA register contract (B/D).**
  Source: [firmware README](firmware/README.md).
  Decide whether to implement or retire `sys_error_status`, mixer FM registers,
  LDO control, generic PMOD direction/value control and external RX sync selection.
  Resolve mixer-enable readback versus disconnected top-level output and reserved
  bit/read behavior. Document reset states, clock domains and all opcode access
  semantics; add register-level regression coverage. The obsolete error/PMOD/FM
  claims were corrected in the README rather than presented as working features.
- [ ] **DOC-04 — PMOD and LVDS hardware specification (D).**
  Sources: [hardware PMOD/LVDS sections](hardware/README.md),
  [firmware README](firmware/README.md).
  Provide revision-specific connector pin numbering, electrical levels, maximum
  current, synchronization/GPS PPS behavior and peripheral examples. Complete
  LVDS timing/electrical calculations and physical measurements. Coordinate pin
  allocation with antenna/PTT/PA sequencing; RTL array indices are not a wiring guide.
- [ ] **DOC-05 — EEPROM programming guide (A).**
  Sources: [EEPROM reprogramming](docs/flashing/README.md#reprogramming-the-eeprom),
  [hardware EEPROM section](hardware/README.md).
  Establish a supported utility/build target; document backup, identity fields,
  write protection, programming, readback and restore. Verify the actual proprietary
  data/calibration layout against `hat` code and a board dump before documenting
  it as populated. Keep EEPROM and FPGA programming procedures distinct.
- [ ] **DOC-06 — Calibration and RF acceptance testing (A/E).**
  Sources: [hardware calibration section](hardware/README.md),
  [root specifications](README.md#specifications).
  Document fixtures, instruments, revision-specific procedures and limits for
  IQ balance, frequency reference, TX power, sensitivity/noise and route behavior.
  Separate simulated specifications from measured results with recorded conditions.
- [ ] **DOC-07 — Application recipes and examples (C/E).**
  Sources: [ALSA, SDR++ and GNU Radio notes](ADDITIONAL-README.md),
  [examples](examples/README.md), [Soapy adapter](software/libcariboulite/src/soapy_api/README.md),
  [GNU Radio conda recipe](software/gr-caribouLite/.conda/README.md).
  Reproduce ALSA loopback routing and overruns, SDR++ source/build/server setup,
  GNU Radio RX/TX flowgraphs, and each example's dependencies. Verify the native
  module's Python/GRC packaging and generated conda recipe on supported targets.
  Replace hardware card numbers with selectable devices during configuration work;
  supply the still-missing native TX integration or validate the Soapy alternative.
- [ ] **DOC-08 — Resolve historical board failure report (A).**
  Source: [additional troubleshooting notes](ADDITIONAL-README.md).
  Preserve the May 2025 logs, identify the board/modem variant and firmware,
  reproduce or close the reported sync/product-ID failures, and record the
  manufacturer's response if available. Do not diagnose board failure from
  a synchronization error alone.
- [ ] **DOC-09 — Missing reference material (A).**
  Source: [root README](README.md).
  Recover or replace the missing Secondary Memory Interface PDF, Rev1 source
  material and Rev2 shield 3D assets with verified references. Produce the promised
  SDR comparison only with dated, attributable specifications. Review remaining
  external links and hardware specification claims; a local link check does not
  validate external pages or embedded images.
- [ ] **DOC-10 — Pi 5 feasibility (scope decision).**
  Source: [root Pi 5 note](README.md#note-no-support-for-rpi-5).
  Decide whether the historical alternate-transport proposal belongs in scope.
  Identify actual connectors/interfaces and demonstrate a transport before
  claiming Pi 5 support. This is separate from the requested Pi Zero validation.
