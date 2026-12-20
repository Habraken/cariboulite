# Intermittent CW dropouts: playback-paced RF starvation

Jan reported brief RF interruptions inside normal dots/dashes, while the
external PA-enable request stayed high. The event was captured at his report
"it is happening now", starting **19 December 2026 21:53:45 UTC**
(22:53:45 Brussels). No TX commands were sent by the observer.

## Captured evidence

The running backend was PID 15789 on `pi4f-trixie`, board #3 UUID
`f23c0015-fd1b-47b7-8314-f5c9e7de0ea7`. Status recorded native CW at
430.125 MHz, 1 MS/s, requested 0 dBm, iambic 12 WPM, swapped paddles,
250 ms hang and 5 ms ramp. Raw contact state was 2 in 276 TX snapshots and 0
in the final two release/hang snapshots, corresponding to held repeated dits
after swapping followed by release.

The observer recorded the existing `hw:Loopback,1,0` sidetone and passive
status packets for 60 seconds. Driver underruns were already accumulating
at the first status packet, before this observer could have caused the
original symptom. The WAV contains 2,880,000 mono S16 samples at 48 kHz.

| Observed TX session | Window | Accepted sample rate | Underrun periods / completed periods |
| --- | ---: | ---: | ---: |
| Faulting generation 291 | 55.551 s | 768,484 samples/s | 1672 / 1696 |
| Following generation 292 | 2.207 s | 994,942 samples/s | 0 / 67 |

The required rate is 1,000,000 samples/s. The writer reported no write error
and the CW session reported no error, despite the deficient feed. Both TX
workers remained alive. The bounded driver explicitly quiet-pads the portion
of a DMA period it cannot refill (`driver/smi_stream_dev.c`), so this starvation
can interrupt RF while PA enable remains asserted.

The sidetone recording also contains short interruptions: in its first 50
seconds there are 267 near-zero spans of 0.25–30 ms, commonly about 1.08,
2 and 5.10 ms. These are PCM measurements, not independently measured RF
dropout widths. No external AD8318 waveform was captured or time-aligned to
the PCM, so individual RF/audio notches are not claimed to match one-for-one.

The following short TX session recovered without software changes, consistent
with the reported intermittent behavior. [summary.json](summary.json) and
[analyze_capture.py](analyze_capture.py) retain the calculations.

## Cause and correction

The CW session's original thread generated the keyer/envelope and then wrote
the resulting sidetone to a blocking ALSA sink. Device blocking and recovery
delays therefore delayed production of the RF envelope too. The physical
paddle/keyer interface has not been shown to generate spurious contacts.

CW generation now follows absolute 5 ms monotonic-clock deadlines. A separate
thread writes playback. Its four-block queue holds at most 20 ms of pending
audio; if playback cannot keep up, it drops the oldest pending audio and
counts the loss instead of stalling RF generation. Irrecoverable playback
errors retain the existing CW-disarm policy. This isolates RF from transient
playback stalls; it does not promise that a faulty playback device sounds clean.

CW status now exposes generated/read sample counts, dropped playback frames,
ALSA underruns and successful recoveries. FPGA logic, firmware images and PA
lead/release waits are unchanged by this correction.

## Verification and deployment

The new hardware-free `test_cw_playback_stall.py` uses the real production CW
input/session/render code with a pipe-backed evdev mock and fake sound sink.
It blocks playback for 250 ms, returns retries for another 250 ms, and then
uses partial writes. The corrected session maintains 100 ms RF-envelope
marks/gaps at 12 WPM and reports bounded playback drops. A fatal sound error
still disarms the input. The original captured source fails the same test at
the CW renderer assertion; its output is retained as a negative control.

Also passed: existing CW session/cancellation tests, CW backend ownership,
practice and TX/RX integration checks, and all 28 general dry-run backend
tests. The strict/production keyer and all-native-rate CW DSP tests passed
during diagnosis before the session change; those DSP/keyer sources did not
change.

After confirming RX idle, no contacts and no active transition, the old
backend was stopped gracefully and replaced with the tested build, PID 18793.
Frequency, rate, power, CW mode and 12 WPM swapped-iambic setup were preserved.
Input was left disarmed for explicit `cw enable on`. The new source clock was
observed at approximately 48,006 samples/s over a short idle observation
(5 ms block granularity), while independent playback recoveries/drops were
visible. Sustained RF continuity and underrun counts during the user's retest
remain to be confirmed.

A subsequent [RX-resume fault](../20261219-rx-startup-decoder-race/README.md)
left this process alive but disarmed CW. Its last TX session had zero driver
underruns. A separate decoder-ownership fix was then applied; the source
snapshots in this playback report retain the earlier correction stage.

The live log is
`/tmp/cariboulite-pa-implementation-20261219/results/backend-cw-clock-fixed-20261219.log`.
The previous executable is preserved as `results/backend-before-cw-clock-fix`
in that isolated Pi checkout. The installed SDK was not replaced.

## Retained artifacts

[evidence.tar.gz](evidence.tar.gz) contains the original WAV/status/metadata,
pre-fix source, corrected session/header/backend source snapshots and test
logs. [SHA256SUMS](SHA256SUMS) identifies the report artifacts. Extract it and
run the analysis with NumPy installed:

```sh
python3 analyze_capture.py capture
```

Regression commands from the repository root on Linux:

```sh
python3 software/libcariboulite/tests/test_cw_playback_stall.py
python3 software/libcariboulite/tests/test_cw_session.py
python3 software/libcariboulite/tests/test_cw_backend.py
python3 software/libcariboulite/tests/test_radio_backend.py
```
