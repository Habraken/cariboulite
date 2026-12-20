# Documentation

Current guides describe `main`, including the `dev-passive-monitor` merge at
`069fab3` on 2026-10-16. Dated investigations and measurements
retain their original revision and test conditions. See the
[current audit](documentation-audit-2026-10-16.md) for coverage and limitations.

## Setup and operation

- [Project overview and quick start](../README.md)
- [Installation guide](../installation.md)
- [Additional installation and usage notes](../ADDITIONAL-README.md)
- [Library build and APIs](../software/libcariboulite/README.md)
- [Examples](../examples/README.md)
- [Hardware-free tests and physical validation entry points](testing.md)
- [Standalone backend, controller and radio commands](radio-control.md)
- [Manual CW, USB key input and keyed NBFM audio](cw.md)
- [TX microphone compressor and limiter](tx-voice-dynamics.md)
- [CTCSS TX tone and RX tone squelch](ctcss.md)
- [CDCSS TX encoding and RX code squelch](cdcss.md)
- [Receiver whistle IQ/audio investigation](baselines/20261122-pi0-whistle/README.md) and [reversed-link comparison](baselines/20261122-pi0-whistle-reversed/README.md)
- [S1G channel follow-up to the whistle investigation](baselines/20261122-pi0-whistle-s1g/README.md)
- [HiF mixer-bypass whistle test at 2450 MHz](baselines/20261122-pi0-whistle-hif-bypass/README.md)
- [HiF reference-clock drive sweep](baselines/20261122-pi0-whistle-reference-drive/README.md)
- [Raw SMI RX capture and framing analysis](smi-raw-capture.md)
- [Board #4 raw SMI framing comparison](board4-smi-framing-2026-11-17.md)
- [Board #4 LED1 pin, route and circuit audit](board4-led1-route-audit-2026-11-17.md)
- [Passive terminal monitor](passive-monitor.md)
- [Menu 14 frequency controls](monitor-frequency.md)
- [RX squelch](rx-squelch.md)
- [Scheduled menu 14 IQ recording](scheduled-menu14-iq-capture.md)
- [Physical RX application comparison](rx-application-comparison.md)

## Architecture and development

- [Development roadmap and unresolved documentation tasks](../ROADMAP.md)
- [FM architecture and accepted refactoring steps](demodulator-architecture-research.md)
- [Modulator architecture and remaining work](modulator-architecture-research.md)
- [Audio/DSP extraction plan and completion record](audio-dsp-refactor-plan.md)
- [Runtime profiling, stereo/RDS, DAB+ and adjustable CTCSS plan](runtime-profiling-and-decoder-plan.md)
- [NBFM complex channel filter](nbfm-channel-filter.md)
- [NBFM discriminator angle correction and CPU measurements](nbfm-discriminator-angle.md)
- [Audio/DSP interfaces](audio-dsp-interfaces.md)
- [Shared application radio configuration and status](shared-radio-configuration.md)
- [Audio/DSP extension guide](audio-dsp-extension-guide.md)
- [Hardware-paced TX implementation](tx-hardware-paced-design.md)
- [TX tail timing and drain contract](tx-tail-timing.md)
- [Wiki overview source](wiki/Home.md)

## Hardware, driver and FPGA

- [Hardware revisions, clocking and outstanding electrical specifications](../hardware/README.md)
- [Kernel driver build, installation and TX telemetry](../driver/README.md)
- [SMI interface](smi/README.md)
- [Userspace SMI API](../software/libcariboulite/src/caribou_smi/README.md)
- [EEPROM notes](flashing/README.md)
- [Reconstructed board qualification and frequency calibration runbook](board-qualification-and-calibration.md)
- [Device and frequency calibration registry](device-calibration-registry.md)
- [FPGA build and registers](../firmware/README.md)
- [FPGA simulation coverage](../firmware/tests/README.md)
- [Next FPGA test: LVDS Fmax before sequencer integration](lvds-fmax-next-test-2026-10-08.md)
- [Step 2: FPGA build headroom and external-PA control](fpga-pa-control-plan-2026-10-17.md)
- [Minimal PA output implementation and oscilloscope test](baselines/20261219-fpga-pa-output-fit/implementation.md)
- [Intermittent CW dropouts and playback-clock isolation](baselines/20261219-cw-playback-starvation/README.md)
- [RX-resume fault and decoder ownership race](baselines/20261219-rx-startup-decoder-race/README.md)
- [A2 FPGA build matrix](fpga-a2-build-matrix-2026-10-17.md)
- [A3 controlled FPGA build-option experiments](fpga-a3-build-options-2026-10-17.md)
- [Reserved-pad cleanup and serial qualification](fpga-warning-cleanup-2026-10-17.md)
- [CE2 candidate programming and physical-test status](fpga-ce2-programming-2026-10-17.md)
- [Rev2.8 quotation package and manufacturing holds](../manufacturing/rev2.8-full-eurocircuits/README.md)


## Recorded investigations and measurements

- [Reconstruction #3 on pi4f: reciprocal 430.100 MHz NBFM check](baselines/20261216-board3-pi4f-430p1-reciprocal/README.md)

- [QO-100 operating-segment reciprocal NBFM sweep, original / #4](baselines/20261214-qo100-bandplan-nbfm/README.md)

- [Original / #4 reciprocal focused 2.4 GHz NBFM sweep](baselines/20261213-pi0-reciprocal-24ghz-focused/README.md)

- [External evidence archive, checksums and restore instructions](evidence/README.md)

- [Uniform USB HID PTT: H650e and Jabra, toggle/disconnect and RX-state restoration](baselines/20261128-usb-hid-ptt/README.md)
- [Two-metre Pi 4 forward sweep: 30 MHz to 6 GHz at all rates](baselines/20261127-pi4-two-metre-frequency-rate-sweep/pi4-two-metre-20261127T081042Z/REPORT.md)
- [Reciprocal Pi 4 sweep and direction comparison, including recovered TX-start failures](baselines/20261127-pi4-two-metre-reverse-frequency-rate-sweep/pi4-two-metre-reverse-20261127T120321Z/REPORT.md)

- [SDR++ Auto-bandwidth fix for 4 MS/s on pi4f](baselines/20261125-pi4f-sdrpp-auto-bandwidth/REPORT.txt)
- [Pi4f Soapy sample-rate mismatch and deployed pitch fix](baselines/20261125-pi4f-soapy-rate-investigation/REPORT.txt)
- [Two-Pi demodulated audio and IF/LO coupling investigation](baselines/20261125-pi0-demodulated-audio/REPORT.txt)
- [Physical separation and rotation repeat: whistle suppression](baselines/20261125-pi0-physical-separation/REPORT.txt)
- [Pi0b TX startup stall and FPGA reload recovery](baselines/20261124-pi0b-tx-startup-recovery/REPORT.txt)
- [Repaired device #2 RX on pi0b ← pi0a TX: 30 MHz to 6 GHz at all rates, 0 dBm](baselines/20261123-pi0-board2-rx-frequency-rate-sweep/REPORT.md)
- [Repaired device #2 TX on pi0b → pi0a RX: 30 MHz to 6 GHz at all rates, 0 dBm](baselines/20261123-pi0-board2-tx-frequency-rate-sweep/REPORT.md)
- [Pi Zero board #1 frequency and sample-rate sweep: 30 MHz to 6 GHz, 0 dBm](baselines/20261121-pi0-board1-frequency-rate-sweep/REPORT.md)
- [Board #1 frequency sweep with laptop distant: paired placement comparison](board1-laptop-distant-frequency-sweep-2026-11-18.md)

- [Board #1 frequency sweep and direct comparison with board #4](board1-frequency-sweep-2026-11-18.md)

- [Board #4 frequency sweep: 30 MHz to 6 GHz, 0 dBm, 1 MS/s](board4-frequency-sweep-2026-11-18.md)

- [Board #4 LED1 before/after register comparison](board4-register-comparison-2026-11-17.md)
- [Explicit read-only FPGA register snapshots](fpga-register-snapshot-2026-11-17.md)

- [Reproduction-board U25 clock measurement and FPGA scope probe](u25-clock-measurement-2026-11-06.md)
- [Reproduction-board TX timing diagnosis and temporary 1 MS/s workaround](u25-tx-timing-diagnosis-2026-11-06.md)
- [Pi Zero 2 W TX baseline and hardware-paced follow-up](pi-zero-tx-queue-test-2026-10-15.md)
- [Pi 4 hardware-paced TX validation](pi4-tx-validation-2026-10-15.md)
- [Menu 14 NBFM RX chain and sensitivity investigation](nbfm-rx-sensitivity-context.md)
- [Board #5 EEPROM and failed RX startup](board5-rx-qualification-2026-11-16.md)
- [Board #4 LED1-low RX qualification at 144.1, 430.1 and 1240.1 MHz](board4-led1-low-rx-qualification-2026-11-16.md)
- [Backend LED controls and #4 LED1-dependent RX startup](board4-backend-led-control-2026-11-16.md)
- [Board #4 EEPROM and failed RX qualification](board4-rx-qualification-2026-11-16.md)
- [Physical baseline procedure](physical-baseline-test.md)
- [FM comparison baseline](baselines/20261003-fm-comparison/README.md)
- [Step-4 physical evidence](baselines/20261003-fm-step4/README.md)
- [September software baseline](software-baseline-2026-09-13.md)
- [September code review](code-review-2026-09-12.md)
- [September FPGA gap study](fpga-gap-study-2026-09-13.md)
- [FPGA/SMI engineering history](../cariboulite_fpga_smi_engineering_history.md)
- [September documentation audit](documentation-audit-2026-09-16.md)
- [Rev2.8 reproduction handoff and subsequent corrections](../cariboulite_rev2_8_reproduction_context.md)
- [Initial sourcing snapshot](../cariboulite_rev2_8_bom_sourcing_first_pass.md)
- [Manufacturer sourcing follow-up snapshot](../cariboulite_rev2_8_bom_sourcing_manufacturer_update.md)

# License
<a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-sa/4.0/88x31.png" /></a><br />This work is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/">Creative Commons Attribution-ShareAlike 4.0 International License</a>.
