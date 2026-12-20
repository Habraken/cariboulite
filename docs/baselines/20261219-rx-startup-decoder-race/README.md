# RX-resume fault disarmed CW — 19 December 2026

Jan reported that the CW keyer appeared to have crashed after the playback-clock
correction. The backend was alive and serving status, but in `FAULT` with
`RX_RESUME_FAILED`. CW input had been deliberately disarmed by the backend's
fault policy; the CW session itself reported error 0.

The live log at **23:15:01 Brussels time** reported:
`SMI data synchronization failed`. The preserved snapshot shows modem TRXOFF,
DMA stopped, no TX request and no active transition. The final TX session had
zero driver underruns and no writer/worker errors. This is a separate RX
handoff failure, not another observed playback-paced TX starvation event.

## Decoder ownership race

`backend_start()` called `rx_pipeline_start()`, which enabled RX and launched
its reader, then re-applied the same SMI streaming state as a verification
step. `caribou_smi_set_driver_streaming_state()` always clears pending RX bytes
and resets `rx_stream`, even when the kernel ioctl leaves its state unchanged.
The RX reader decodes without `HW_LOCK`, so these mutations can race with it.
That is a concrete software race consistent with intermittent startup framing
errors; no instruction-level trace of the original failing interleaving exists.

A regression asserting decoder ownership also exposed a second path:
`CONTROL_STOP` could call `backend_tx_idle()` while RX was running after a
completed TX session with retained TX allocations. The idle operations reset
SMI before the later `backend_force_idle()` stopped the RX reader.

The correction:

- RX startup verification now reads the cached driver state instead of calling
  the mutating setter after reader launch. The checked pipeline start already
  applied the stream state; existing modem-state and worker/data-progress
  verification remain in place. The cached getter is not a new kernel query.
- `backend_tx_idle()` stops/joins a live RX reader before any stream-resetting
  idle operation.
- The real-handler fixture models stream enable before reader launch and
  rejects state setters while the RX reader is running.

Framing errors still cause explicit failure and CW disarm. The change does not
ignore malformed frames, retry transmissions or automatically re-arm input.
FPGA firmware, PA timing and the preceding CW-clock correction are unchanged.

## Verification

The previous backend source fails the new ownership assertion. The corrected
source passes the real-handler fault-injection regression, all **17 RX-control
tests**, all **19 TX-control tests**, and CW backend integration checks.

After saving the fault snapshot, the non-transmitting backend was replaced
gracefully on `pi4f-trixie`, retaining CW mode, 430.125 MHz, 1 MS/s, requested
0 dBm and 12 WPM swapped-iambic settings. Input remained disarmed. The new
backend PID was 20373.

The observer then performed **20 RX-only stop/start cycles**, with no keying
or TX commands. All succeeded. The final snapshot records:

| Check | Result |
| --- | ---: |
| State | RX |
| RX alignment acquisitions, including initial start | 21 |
| Alignment failures / ambiguous windows / invalid frames | 0 / 0 / 0 |
| Last reader samples / errors | 30,000 / 0 |
| CW input / request | disabled / false |
| Total emitted RX samples | 688,107 |

These are scoped RX restart checks, not a long-run TX/RX handoff qualification.
The previous fault remains diagnosable if it recurs; physical transport errors
have not been ruled out in all configurations.

The live log is
`/tmp/cariboulite-pa-implementation-20261219/results/backend-rx-reader-fixed-20261219.log`.
The previous executable is preserved as `results/backend-before-rx-reader-fix`
in that checkout. To reconnect and re-arm, use `status` then `cw enable on` in
the existing controller.

At Jan's subsequent request, the backend was restarted with the Jabra SPEAK
510 for playback and microphone (`plughw:CARD=USB,DEV=0`), retaining the radio
and keyer settings. ALSA playback opened successfully and the device reported
RUNNING, owned by backend PID 20615. The corresponding live log is
`results/backend-jabra-20261219.log` in the same isolated checkout. No new TX
or keying commands were sent during that audio-device change.

## Evidence

[evidence.tar.gz](evidence.tar.gz) retains the original fault snapshot, hardware
check replies/snapshot, prior backend source, regression logs and corrected
backend/fixture source snapshots. [SHA256SUMS](SHA256SUMS) identifies artifacts.
The exact hardware results are also in [hardware-check.json](hardware-check.json).

Run the relevant checks from the repository root on Linux after rebuilding
the backend:

```sh
python3 software/libcariboulite/tests/test_rx_control_backend.py
python3 software/libcariboulite/tests/test_tx_control_backend.py
python3 software/libcariboulite/tests/test_cw_backend.py
```
