# Pi4f TX startup fault and recovery — 28 November 2026

Jan reported that the USB device or radio on pi4f-trixie appeared stuck.
The Pi, backend status publisher and HID controller were responsive. The
Jabra SPEAK 510 (`0b0e:0420`) and XIAO key interface (`2886:802f`) remained
enumerated. Jabra button requests reached the backend, which rejected them
because its radio state had latched **FAULT** after `TX_PIPELINE_START`.
RX and requested TX were both inactive at diagnosis.

The fault snapshot records writer `last_error=-110` (timeout), a full
262,144-byte driver admission FIFO, zero completed DMA periods and zero
dequeued bytes for the failed session. Microphone capture had 595 read calls,
48,480 frames and zero read errors/overruns. The backend log reports aborted
opening/tail cues and `FPGA_FIFO=0x02`, `TX_FULL=1`. This identifies a radio
TX-startup failure rather than a blocked HID reader. It matches the
[previous startup-stall signature on repaired board #2](../20261124-pi0b-tx-startup-recovery/REPORT.txt).
The available filtered kernel ring contained no relevant lines; repetitive
SMI settings messages dominated the ring, so it is not a complete USB history.

## Recovery and checks

The Jabra PTT controller was stopped normally, restoring its saved call
indicator. Through the existing backend control connection, global `stop`
cleared the fault, then `fpga_program` reloaded the installed `firmware/top.bin`
into volatile FPGA configuration. RX was restarted with the existing NBFM
settings. The Pi and backend were not restarted. No source, installed image
file or flash change was made. Firmware SHA-256 before and after:

`dcdf0733ef1ee8088b82381148475a6e4de87c6f00b8d14480a46d48621d31f6`

Eight brief TX/RX cycles used the existing attenuated bench link at
430.100 MHz, 1 MS/s, requested −12 dBm and the selected Jabra microphone.
Each reached TX with DMA retirement and advancing writer samples, then
returned to RX with reader progress. All eight had zero microphone read
errors and zero driver underrun periods. The call-button controller was
restarted with automatic HID selection.

Jan then confirmed **“Buttons and voice work again.”** Final state is RX,
requested TX off, and no TX fault. Pi4g was checked in RX before the tests
and its configuration was left unchanged. This is a verified recovery of
an intermittent fault, not a permanent fix or proof of its underlying cause.

## Evidence

- `fault-status.json`, `backend.log.gz` and `controller.log.gz`: pre-recovery
  fault counters, radio-route diagnostics and rejected button requests.
- `recovery-trace.json`: exact global-stop, FPGA-program and TX/RX commands.
- `recovery-cycles.json`: advancing TX/RX counters for all eight cycles.
- `recovery-summary.json`, `post-recovery-status.json` and
  `operator-retest.json`: firmware hash, recovered state and physical retest.
- `kernel-relevant.txt`: filtered available kernel ring, with the limitation
  described above.
