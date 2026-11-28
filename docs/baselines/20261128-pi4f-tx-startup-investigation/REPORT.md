# Pi4f intermittent TX startup investigation — 28 November 2026

**Confirmed stall mechanism:** the synthesized TX serializer can enter its
all-zero one-hot state and stop pulling the TX FIFO permanently. A raw-state
observer reproduced this on hardware at start 10, with the LVDS clock running,
correct TX direction, a full/nonempty FIFO, valid FPGA identities and modem
TXPREP. The production repair preserves binary state encoding and
also restores SPI transaction framing at chip-select boundaries. Hardware
validation and permanent installation of the combined repair are recorded below.

Repaired CaribouLite #2 (`36b67ac4-b313-4369-99bd-4b3e09caabfa`) on
pi4f-trixie, `192.168.6.163`. This continues the
[PTT fault recovery](../20261128-pi4f-ptt-startup-fault/README.md) and the
[same-board November 24 investigation](../20261124-pi0b-tx-startup-recovery/REPORT.txt).
The Jabra microphone, normal NBFM backend and established conducted bench link
were used at 430.100 MHz, 1 MS/s, requested −12 dBm (reported −11 dBm).
The link has nominal 90 dB attenuation and the added two metres of RG179.
Pi4g remained the receiving reference.

## Reproduction on the packaged image

| Phase | Successful starts | Failed start | Changes |
| --- | ---: | ---: | --- |
| Internal tone | 120 | None | Normal software, after the earlier FPGA reload |
| Microphone | 13 | 14 | Source changed to Jabra microphone |
| Microphone repeat | 51 | 52 | Software fault cleared; no FPGA reload |
| Instrumented normal order | 60 | None | Scoped preload, normal activation order |
| Instrumented delayed direction | 7 | 8 | Direction setter delayed 20 ms after DMA start |
| Instrumented early direction | 37 | 38 | Direction also selected before DMA start |

Each failed session accepted 262,144 bytes into the bounded driver FIFO,
completed zero 131,072-byte DMA periods, dequeued zero bytes, and ended with
writer timeout −110 / `TX_PIPELINE_START`. Microphone capture reported no read
errors or overruns. The failed session was stopped and the software fault
cleared before returning to RX. These finite runs do not establish that the
microphone causes the fault: changing capture activity also changes scheduling.

Selecting direction before DMA did **not** fix the fault and was not promoted
into production code. Delaying selection reproduced it, but that comparison
alone does not establish the underlying failure mechanism.

## DMA observation before cleanup

`mmio-fault-context.json.gz` preserves the second microphone failure and a
500-sample ring from a read-only `/dev/mem` observer. The observer reads SMI
control/status, DMA descriptors and GPIO levels. It never reads the SMI FIFO
data register or writes hardware registers.

During the final stalled TX-start interval, physical DMA channel 2 was active
with a nonzero control-block pointer. Its first-period remaining length was
127,280 bytes, versus a period size of 131,072: **3,792 bytes had transferred**.
The remaining length then stopped changing. DMA CS was `0x21` (active and
waiting on DREQ); SMI CS was `0x4025`, with external request low. GPIO24, the
FPGA's shared RX/TX request line, was low. The post-failure route snapshot
reported FPGA TX FIFO full.

DMA therefore starts and then encounters backpressure before retiring its
first period. Zero completed periods alone does not mean DMA failed to start.
The unresolved question is why the FPGA TX read side stops supplying room.
The SMI length/count register is retained as raw evidence; its readback is not
interpreted here as a remaining-byte counter.

Hardware register values published during `TX_STARTING` can be cached from the
preceding RX session, because the owner is busy starting TX. They are not used
as fresh pre-cleanup modem-state measurements.

The loaded driver was checked as srcversion `1AC65CD6AE81A1E2ED63F14` on
`6.18.60+rpt-rpi-v8`, including the November 15 framed-quiet/byte-order fix.
Installed compressed module SHA-256:
`93160f2ddfcaf58c16e94f7124593377ff00af5b5249e60b34b67328d08be68a`.

## Temporary FPGA observation image

An isolated copy of RTL revision `9df1d7c` adds diagnostic SPI IOC registers
4–6 in the SMI module. The patch does not change external pin assignments or
the radio datapath. Reads of IOC 5 toggle a private observation request, which
passes through two LVDS-clock flip-flops and two system-clock flip-flops.
Repeated request/acknowledgment observations distinguish a clock that is
running from a stopped clock. Writes to these diagnostic addresses are ignored.

| IOC | Read value |
| --- | --- |
| 4 | Signature `0xD8` |
| 5 | Bit 1: request before this read; bit 0: returned acknowledgment |
| 6 | Bit 5: RX direction; bit 4: TX FIFO full; bits 3:1: serializer FSM; bit 0: TX FIFO empty |

The dedicated simulation passes live-clock acknowledgment, pause detection,
resumption, register decoding and ignored diagnostic writes. Existing TX
sequence, stop/restart and FIFO-reset simulations also passed during preparation.
An initial larger counter/pointer diagnostic failed placement and was never
loaded. The smaller default-synthesis attempt also did not produce an accepted
image. The repository's previously qualified CE2/serial recipe produced the
accepted isolated image, keeping LP1K/QN84, seed 16, pin constraints and all
clock requirements unchanged:

```text
yosys -Q -T -p 'synth_ice40 -top top -dffe_min_ce_use 2 -json diag.json -blif diag.blif' top.v
nextpnr-ice40 --lp1k --package qn84 --json diag.json --pcf io.pcf --asc diag.asc --opt-timing --seed 16 --no-promote-globals --report timing.json
icepack diag.asc diag.bin
```

Routed system Fmax was 86.17 MHz against 62.5 MHz; LVDS Fmax was 69.48 MHz
against 64 MHz. Every required clock passed. These checks do not qualify
physical interface timing or establish equivalence to the packaged placement.
Diagnostic image SHA-256:
`5fdae57c66d1ee41ad80c820999fc777d379e1b50733b2d8b186c9561a96e084`.

The checked loader explicitly programmed the separate image into volatile FPGA
configuration while the backend was stopped. Packaged `firmware/top.bin`,
embedded firmware headers, installed executables and shared libraries were not
replaced. The diagnostic readout showed a stopped LVDS clock in idle and
acknowledgments during successful TX activation.

The image passed 60 normal microphone starts and 60 starts with delayed
direction selection while startup snapshots were enabled. This is not proof
of a fix: rebuilding changes FPGA placement, and the SPI observations introduce
small startup delays. A second scoped probe performs no startup SPI reads,
delays or ordering changes. It reads fresh FPGA and modem state only when an
active TX session is about to stop with accepted bytes and zero completed DMA
periods.

Further run results and restoration receipts are recorded with the evidence.

## Conclusive raw-state capture

The initial observation of the binary state bus prevented automatic FSM
recoding. A later observer therefore exposes the four state **comparisons**,
leaves the binary state bus unused, and retains automatic one-hot recoding.
The post-FSM netlist certificate in `raw-state-verification.json` verifies that
the four observation bits connect directly to the mapped state-register Q
bits. The four comparisons are sampled through two system-clock flip-flops
before SPI readout. This observer has signature `0xD9`; IOC 7 is its four-bit
state readout. IOC 6 retains direction/full/empty but does not expose a decoded
binary state.

The observer image (`a9013196ad87faf7d44dd73f6aaf1b908a6db84cbe53fa54d90e02d48d020a02`)
passed all timing requirements and reproduced `TX_PIPELINE_START` on start 10.
Before the normal cleanup, the fault-only probe recorded:

```text
accepted=262144 queued=262144 fifo=02 signature=d9
sys_ver=01 smi_ver=01 gap=03 modem_state=03 iq0=33 iq1=12
sample=0 clock=00 flags=10 states=00
sample=1 clock=03 flags=10 states=00
sample=2 clock=00 flags=10 states=00
sample=3 clock=03 flags=10 states=00
sample=4 clock=00 flags=10 states=00
sample=5 clock=03 flags=10 states=00
```

Request and acknowledgment both follow successive toggles, proving that the
LVDS clock is running during the observation. Flags `0x10` mean TX direction,
TX FIFO full and TX FIFO **not empty**. All four mapped state bits remain zero
over six observations spanning roughly seven milliseconds. This is an invalid
one-hot state, distinct from the valid IDLE state. SPI communication is working
at the same time. The serializer has no active state to schedule another FIFO
pull, which explains the backpressure and zero completed DMA periods.

A post-synthesis fault-injection test reproduces the permanent no-pull state
by clearing the active one-hot IDLE bit. The binary implementation recovers
after a state-bit upset and resumes FIFO consumption. The physical event that
clears the state bit on this board has not been measured; the captured stuck
mechanism and the encoding's lack of recovery are confirmed.

## Separate SPI control failure

The binary-only experiment encountered a different failure: `TX_INIT`, followed
by zero readback from every whitelisted FPGA register and failed RX restart.
This happened at start 2 and again at start 30 after recovery. CDONE and both
reset pins remained high, and Pi throttling flags were zero. A soft reset
restored the FPGA identities and RX without reprogramming.

The original SPI RTL also has a reproducible transaction-framing weakness:
aborting a read after its command byte leaves the interface waiting for the
second byte. Subsequent ordinary reads can then return zero indefinitely.
The receiver's partial-byte counter likewise resets only if SCK runs while
chip select is high. The repair resets command state on synchronized chip
select release and clears the receiver bit counter asynchronously at that
boundary. Tests cover interrupted reads and every incomplete write length at
1, 2 and 5 MHz, with chip select released immediately after the last falling
clock edge. Complete writes and full-top register reads remain correct.

That simulation demonstrates a control-interface failure mode and its repair;
the exact transaction or state event responsible for the hardware's zero-read
incident was not captured. Early probe logs include a read labeled `debug`
from SYS IOC 5. That address is write-only in this RTL, so its stale readback
is not interpreted as actual debug-mode bits.

## Focused changes and controls

Only three production RTL files change: binary encoding for `lvds_tx.r_state`,
chip-select framing/reset of `spi_if`, and partial-byte reset of `spi_slave`.
There are no diagnostic IOC registers in the production candidate, no driver
or application changes, and no change to the configured frequency, power,
keyer timing, TX/RX policy or audio gain.

Additional controls ruled out several incomplete solutions:

| Control | Result |
| --- | --- |
| Original packaged image, dormant fault probe | Original stall at start 16 |
| October clean CE2 image | Original stall at start 13 |
| Early direction selection | Original stall at start 38 |
| Global buffer for divided system clock | Original stall at start 42 |
| Binary encoding alone | Separate SPI initialization failure at starts 2 and 30 |
| Initial diagnostic retaining binary encoding | 240 starts without the original stall |

The direction-order, global-clock-buffer and binary-only images were not
promoted. The combined candidate keeps the existing clock routing and adds
the two recovery repairs described above.

Both combined-candidate placement seeds pass every original timing constraint:

| Seed | System Fmax | LVDS Fmax | Image SHA-256 |
| --- | ---: | ---: | --- |
| 16 | 79.45 MHz | 73.65 MHz | `f105b30d6d91012a0d6cea74fd668febc8e2b3563d26239863289096a032cb50` |
| 1 | 68.35 MHz | 70.89 MHz | `19b5e4a4f839f6252ad5a060c809e8ad7e7cbf355845b20642a064d7f7504c6e` |

The required clocks remain system 62.5 MHz and LVDS 64 MHz. FSM recovery,
SPI framing/readback, top-level pad isolation and SMI backpressure, all-gap TX
sequence, active stop/restart, FIFO reset and loopback simulations pass. The
combined hardware run uses the ordinary backend with **no LD_PRELOAD**, no
diagnostic registers and no concurrent FPGA build jobs.


## Accepted build and final validation

The clean seed-16 build completed **200 consecutive microphone TX/RX cycles
with zero startup failures, writer errors or driver underrun periods**. There
were no diagnostic preload libraries, added FPGA observation registers or
concurrent FPGA build jobs during this run.

The same image was then installed as the normal `firmware/top.bin` on pi4f,
along with matching ASC/BLIF/JSON artifacts and both regenerated embedded
headers. Repacking the published ASC reproduces the exact image hash. The
normal shared SDK, static SDK and backend were rebuilt; both SDK libraries
contain the new byte array, and the rebuilt test app links the fixed shared
library. The normal backend then explicitly reloaded the installed image and
passed **10 further microphone cycles**. These had zero capture read errors,
zero capture overruns, zero writer errors and zero driver underrun periods.
The new build recipe also passes the existing dependency/failure-isolation test.

Jan's final Jabra-to-H650e test confirmed **“Voice and switching work.”** Both
radios were subsequently checked in RX with TX unrequested and zero RX reader
errors. Pi4f's normal backend is PID 40877; its automatic Jabra PTT controller
is PID 40994. Pi4g remains the unchanged receiving reference, backend PID
17681. Saved Iambic 12 WPM, swapped paddles, 250 ms hang, 5 ms ramp, 600 Hz
receive pitch and 500 Hz CW bandwidth remain present; CW is disarmed for the
NBFM voice setup. Frequency, requested power, audio controls and RX-restoration
policy are unchanged. Temporary investigation loggers were stopped.

Pi4f's normal firmware and embedded-image SHA-256 is
`f105b30d6d91012a0d6cea74fd668febc8e2b3563d26239863289096a032cb50`.
Its normal shared-library SHA-256 is
`b65d041a9582c08c0d4691d75d961ca90f8d5565feaf5f4dd0742cd1579933d4`.
The packaged image remains available for future application starts/reloads;
this does not modify the HAT EEPROM. Previous source, image and build files
are backed up on pi4f under
`build/tx-start-investigation-20261128/permanent/rollback/`.

This confirms recovery of the observed invalid serializer state and successful
operation in the tested 430.1 MHz / 1 MS/s profile. It does not identify the
physical event that cleared the original one-hot state bit, or constitute a
new full-frequency/rate qualification.

Key evidence: `onehot-raw-minimal-backend.log.gz`,
`raw-state-verification.json`, `conclusive-observer.patch`,
`startup-fix-s16-results.json`, `permanent-reload-smoke-results.json`,
`validation-summary.json`, `operator-retest.json`, `package-sha256.json`, and
`permanent-installed.json`. Build/timing receipts and negative controls are
retained alongside them.
