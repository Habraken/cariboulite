# CaribouLite board qualification and frequency calibration

Use this runbook to identify a reconstructed Full board, qualify its RX and TX
operation, measure its own frequency corrections, and verify that the installed
application uses both records after a reboot. Identify boards by EEPROM UUID
in the [device registry](device-calibration-registry.md). A Pi hostname
identifies the host for a run and can change when a board is moved.

The EEPROM format covers **low converted HiF (RF24), 2495 MHz modem IF and
32 MHz mixer reference**, with separate measured bounds for RX and TX. The
functional tests also exercise mixer bypass, high conversion and S1G (RF09).
Those paths are outside the scope of these calibration records.

## 1. Identify the installed board

1. With the Pi powered off, fit the device under test (DUT). Record its
   physical label, hardware variant and U25 oscillator/repair status. Preserve
   one known-good CaribouLite as the reference. Confirm which board and RF
   connector are on each end of the bench link.
2. Boot the DUT host. Record its hostname and the HAT boot fields.

   ```sh
   hostname
   for field in uuid product vendor product_id product_ver; do
     printf '%s: ' "$field"
     tr -d '\000' < "/proc/device-tree/hat/$field"
     printf '\n'
   done
   ```

3. Identify the actual Linux `at24` HAT EEPROM path
   (`/sys/bus/i2c/devices/BUS-0050/eeprom`). Read the complete device twice
   with radio clients stopped. Save both reads and their SHA-256 hashes, and
   confirm identical contents and the expected device size (4096 bytes for
   the known CAT24C32). Decode the vendor and other HAT atoms with `eepdump`
   and validate the atom structure and CRCs with the repository image
   tool. Match the live EEPROM UUID, product, variant and version to the
   boot fields and the physical board. Inspect both RX and TX calibration
   atoms before selecting the measurement build.

   From the checkout, set `EEPROM` to the verified device path and `RUN`
   to a new run directory. For an initialized board, use these reads and
   inspections as the starting evidence.

   ```sh
   (
     set -e
     sudo cat "$EEPROM" > "$RUN/before.bin"
     sudo cat "$EEPROM" > "$RUN/before-repeat.bin"
     cmp "$RUN/before.bin" "$RUN/before-repeat.bin"
     sha256sum "$RUN/before.bin" "$RUN/before-repeat.bin"
     for direction in RX TX; do
       python3 software/libcariboulite/tools/rx_calibration_eeprom.py \
         "$RUN/before.bin" --direction "$direction"
     done
   )
   ```

4. Preserve an existing valid UUID. If it is already in the registry, append
   a new run to that device's history. For a confirmed blank EEPROM (two
   full all-`FF` reads), use the [blank-board initialization procedure](flashing/README.md#first-blank-board-initialization-2026-11-06).
   Generate a unique UUID and use a reviewed image for the actual variant.
   Verify each page and two full readbacks, reboot, then repeat the identity
   check. A missing boot UUID alone does not establish a blank EEPROM. Stop
   on corrupt or nonblank unrecognized contents, duplicate identity, or a
   variant mismatch.

Create a run directory keyed by UUID and UTC start time. Record the DUT and
reference roles, initial EEPROM hash, software commit and any local changes,
application/library/FPGA hashes, kernel and SMI driver, and the bench
instruments, reference lock, cables, attenuation, warm-up and temperature
where available. Use a known, documented build on the DUT. It needs the
[tuner arithmetic fixes](cariboulite-frequency-tuning-investigation-2026-12-01.md)
and, for final verification, the [RX/TX EEPROM support and GPIO fix](flashing/README.md#sdk-loading-and-calibrated-rxtx-tuning).
Build the SDK and its clients together and verify the library each client
actually loads.

## 2. Qualify RX and TX operation

1. Verify the expected HAT overlay, matching SMI driver and `/dev/smi`.
   Check clean SDK startup, FPGA version/programming, and modem/mixer lock
   where applicable. Confirm the fitted U25 is the intended 125 MHz part
   before DUT TX. Resolve unexplained startup, clock or SMI faults before
   proceeding.
2. Use a terminated, attenuated coax link. Check the expected level against
   the receiver and attenuator ratings before keying. For the historical
   qualification setup, use nominal 90 dB attenuation on both HiF ports,
   0 dBm requested TX power, NBFM with a synthetic 1 kHz tone at amplitude
   0.4 and 2500 Hz deviation, and CTCSS/DCS off. Start with a TX-off control
   and an RX-only DUT at 430.100 MHz and 1 MS/s. Then reverse the roles to
   check DUT TX. Record both UUIDs before each direction and restrict the
   receiving host to RX commands. Set a TX duration limit and verify unkey
   and release after each pilot or sweep, including failed runs.
3. At 430.100 MHz exercise all eight native rates in **each direction** with
   matched TX and RX rates (4, 2, 1.333333, 1, 0.8, 0.666667, 0.5 and
   0.4 MS/s). Run the same **172 frequencies × eight rates in each
   direction** for parity with reconstruction #2. The two matrix runs took
   about seven hours combined. The archives include acquisition sources,
   exact frequency/rate plans and independent verifiers. Stage fresh copies
   with the current UUIDs, hostnames,
   build paths, RF roles and settings. The archived scripts contain
   historical host and UUID guards. [DUT RX baseline](baselines/20261123-pi0-board2-rx-frequency-rate-sweep/README.md)
   and [DUT TX baseline](baselines/20261123-pi0-board2-tx-frequency-rate-sweep/README.md).
4. For a Full board, check S1G independently with both cables moved to
   S1G and clients set to `RF09`. At 430.100 MHz and 1 MS/s, run TX-off,
   carrier and 1 kHz tone controls in both directions. Use the same device
   identity and RF-role checks as HiF. [S1G bench reference](baselines/20261122-pi0-whistle-s1g/README.md).
5. Check every planned point has fresh samples and the expected frequency,
   rate, mode and power readback. The pilot and representative in-band
   anchors must show a repeatable carrier and recovered tone. Review
   startup retries, RX framing and drops, TX underruns and writer errors,
   plus RSSI and SINAD against the known-good setup at matching settings.
   Keep unavailable SINAD and failed points explicit. Rerun flagged windows
   from a clean start and investigate repeatable DUT-specific failures before
   calibration. A missing SINAD estimate at a known weak point calls for a
   carrier/control check. This conducted comparison measures the combined
   link. A shorter matrix can be recorded as partial coverage.

## 3. Measure and validate the RX correction

Use an arithmetic-fixed measurement build with **nominal tuning** and confirm
that neither an existing EEPROM correction nor a software ppm offset is
applied. On a previously calibrated DUT, use a separate nominal measurement
build and leave its EEPROM intact. Use the same IF/reference configuration
for measurement and deployment.

1. Feed the DUT HiF input from the GPS-locked 160.7 MHz square-wave source
   through the protected conducted path (the prior run used nominal 60 dB
   attenuation). Verify lock and input level. Measure the fundamental and odd
   harmonics at 160.7, 482.1, 803.5 and 1124.9 MHz, then repeat the
   fundamental. For each frequency capture decoded pre-DSP CS16 IQ for 15 s
   at verified 1 MS/s, with the RX request 10 kHz and 20 kHz above the
   reference. Save the register-derived tuner centre with each capture.
2. Verify that the peak moves with the commanded tune and disappears when
   the source is off or disconnected. Confirm enough disk space before the
   sweep. Reject clipped, corrupt or ambiguous captures, and log any
   timeouts or discontinuities. Use Hann FFT windows of 1,048,576 samples
   with three-bin peak interpolation and use the median signed IQ offset
   per capture. The archived helpers implement this measurement and analysis.
   [RX calibration method and tools](baselines/20261203-hif-affine-calibration/README.md).
3. Give each measured nominal centre `N` a physical centre estimate of
   `source_hz - signed_iq_carrier_hz`. Fit physical centre against `N`
   using offset plus ppm. Compare with a ppm-only fit if the offset is
   indistinguishable from repeat drift. Preserve both fits, the residuals,
   repeated anchor and within-capture spread.
4. Collect fresh before/after IQ at the measured anchors. Keep the validation
   target inside the EEPROM bounds (for example 10 kHz below the top
   reference). Include an independent in-range source frequency if the
   locked source can be retuned. Apply the inverse correction temporarily.
   Score each capture by `target_hz + signed_iq_carrier_hz - source_hz`.
   Keep both the uncorrected and corrected capture medians.

## 4. Measure and validate the TX correction

1. Connect the DUT HiF output to the RSP2pro through the conducted attenuated
   link (the prior run used nominal 80 dB). Verify the receiver's external
   24 MHz GPS reference and set receiver software correction to 0 ppm.
   Release SDRconnect or any other receiver owner before direct SDRplay
   capture. Verify the capture centre, rate and IQ polarity.
2. Use nominal tuning on the DUT. Start with a 430.100 MHz pilot using NBFM,
   a near-zero synthetic tone, 1 MS/s, −12 dBm requested TX power, and
   CTCSS/DCS off. Record the DUT register-derived frequency before and
   after every capture. Acquire six seconds of IQ at verified 2 MS/s after
   receiver settling, with the receiver centre displaced from the carrier
   (historically +125 kHz). Confirm the peak follows a small TX frequency
   change and disappears on unkey. Repeat the pilot if the reference
   unlocks or the level or peak is ambiguous.
3. Sample 30.1, 50, 100, 150, 250, 430.1, 500, 800, 1124.9, 1500 and
   1900 MHz, with a 430.1 MHz sweep capture at the beginning and again at
   the end. Use the median observed carrier estimate from the clean FFT
   windows and one aggregate median per distinct frequency in the fit.
   Regress observed carrier against the DUT's register-derived frequency.
   Compare ppm-only and affine fits. Keep the simpler fit if the offset
   brings no repeatable validation improvement. The original used an
   affine model and #2 used a zero-offset model.
   [Original TX measurements](baselines/20261209-original-hif-tx-calibration/original-hif-tx-calibration.json)
   and [#2 TX measurements](baselines/20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json).
4. Capture before/after pairs at 145.5, 433.5, 915 and 1700 MHz plus a
   repeated 430.1 MHz checkpoint. Keep the receiver centre fixed within
   each pair and apply only the candidate inverse correction to the DUT
   command. Score the observed carrier against the unchanged RF target.
   Save within-capture carrier spread, unkey the DUT and release both
   radios at the end.

### Fit and acceptance for both directions

```text
physical_hz = offset_hz + nominal_hz * (1 + error_ppm * 1e-6)
temporary_nominal_command_hz = (target_hz - offset_hz) / (1 + error_ppm * 1e-6)
```

Use the register-derived frequency in the fit so that PLL command rounding
does not become part of the correction. Include that rounding in measured
validation errors. Use the actual measured range for each direction. Treat
**10 Hz RMS and 15 Hz maximum absolute error across corrected capture
medians** as initial bench acceptance limits for this setup, based on the
previous boards' results. Require improvement over nominal tuning when the
uncorrected error clearly exceeds repeat variation. If nominal tuning already
meets the limits and the fit does not show a repeatable benefit, record that
outcome before deciding whether a correction is justified. Check repeat
anchors for drift and repeat suspicious captures before accepting the model.
Capture medians describe this bench session. Report the window spread and
reference setup separately from those limits.

Prepare separate `rx-calibration.json` and `tx-calibration.json` for the
verified UUID. Match the fields in the [RX example](baselines/20261203-hif-affine-calibration/original-hif-rx-affine-calibration.json)
and [TX example](baselines/20261209-original-hif-tx-calibration/original-hif-tx-calibration.json).
Keep full precision for `offset_hz` and `error_ppm`, and record fit and
validation provenance. Prepare EEPROM targets only after accepting both fits.

## 5. Program and verify both EEPROM records

Work on the DUT Pi from the repository root, with the run directory and
actual `at24` path set in `RUN` and `EEPROM`. The current writer accepts
one direction per update. Prepare the final image from the intermediate RX
image so TX preserves the accepted RX atom.

```sh
tools=software/libcariboulite/tools
python3 "$tools/rx_calibration_eeprom.py" "$RUN/before.bin" \
  --calibration "$RUN/rx-calibration.json" --output "$RUN/with-rx.bin"
python3 "$tools/rx_calibration_eeprom.py" "$RUN/with-rx.bin" \
  --calibration "$RUN/tx-calibration.json" --output "$RUN/with-rx-tx.bin"
python3 "$tools/rx_calibration_eeprom.py" "$RUN/with-rx-tx.bin" --direction RX
python3 "$tools/rx_calibration_eeprom.py" "$RUN/with-rx-tx.bin" --direction TX
```

1. Review the decoded UUID, coefficients, bounds and image hashes against
   the accepted measurement records. Stop all RF clients and other EEPROM
   writers. Recheck the live UUID and compare the entire live image to
   `before.bin`. Keep the initial image, intermediate and final targets
   off the Pi as well.
2. For RX, run the preflight below against `with-rx.bin`, using a fresh
   directory. Check `preflight.json` for the expected UUID and before/target
   hashes. Run the same command with `--write` and a **different, new**
   backup directory after reconfirming the live image. The writer verifies
   changed chunks and two full readbacks. Verify its receipt and confirm
   the live image matches `with-rx.bin`.

   ```sh
   sudo python3 "$tools/program_rx_calibration.py" "$EEPROM" "$RUN/with-rx.bin" \
     --direction RX --backup-dir "$RUN/rx-preflight"
   ```

3. Repeat step 2 for TX with `--direction TX`, `with-rx-tx.bin`, fresh TX
   receipt directories and `with-rx.bin` as the expected starting image.
   Keep the board powered throughout. A rejected preflight, interrupted
   write or failed readback stops the sequence. Preserve the observed
   image and all backups for recovery. The writer has no automatic rollback.
   [Writer behavior and recovery notes](flashing/README.md#programming-a-prepared-calibration-image).
4. Before restarting the application, read the entire live image twice
   and check that both match the final target. Decode RX and TX separately
   and compare with the accepted JSON records. Confirm identity, GPIO,
   overlay and unrelated atoms were preserved.

## 6. Verify normal operation after reboot

1. Reboot and confirm unchanged HAT identity, matching SMI driver and both
   calibration atoms readable through `at24`. Verify the normal
   unprivileged application and SDK read both records with the same UUID,
   bounds and coefficients. Check EEPROM access again after application
   startup and shutdown.
2. Check that the normal application selects the expected correction
   for RX, TX, and an RX→TX→RX transition. Request the **nominal RF target**
   so that the SDK applies the inverse correction exactly once. Use readback
   or the tuning flags to verify out-of-range and other RF paths remain
   nominal. For each direction repeat at least two separated in-range RF
   checkpoints with the independent GPS referenced test setup. Compare with
   the pre-write validation limits. Confirm that all transmissions have
   stopped and both radios are released when the run ends.
3. Add the DUT's result to the [device registry](device-calibration-registry.md)
   by UUID. Retain the qualification results, capture manifests, full
   measurement JSON, before/after images, their hashes, writer receipts,
   application logs and post-reboot RF results. Record separate statuses
   for qualification, measured fits, EEPROM verification and post-reboot
   RF verification. Write down any blocked or skipped stage.
