# EEPROM
Each CaribouLite is pre-configured by the contract manufacturer before shipping. The Full and the ISM versions are further distinguishable by the configuration resistors placed on the back side of the board (marked as "**CFG/1234**").

CaribouLite doesn't have an FPGA configuration flash device, as the ICE40 device is dynamically configured by the RPI quickly and on-demand. It rather has a general board configuration device (EEPROM) as required by RPi's HAT device rules.

For current FPGA image loading and reset commands, use the
[radio controller procedure](../radio-control.md#fpga-programming-after-reboot)
or the explicit programming targets in [firmware/README.md](../../firmware/README.md).
Those operations configure the volatile FPGA; they do not change EEPROM data.

## EEPROM Data Structure
The code is located [here](../../software/libcariboulite/src/hat/) and is based on [RPi EERPROM Utils Tools](https://github.com/raspberrypi/hats/tree/master/eepromutils) provided by RaspberryPi. The ID EEPROM internal structure is described [here](https://github.com/raspberrypi/hats/blob/master/eeprom-format.md).

The general structure is as follows:
1. **HEADER**: containing a valid header key (SIGN), its version, the number of ATOMs that follow the header and the total size of the EEPROM contents.
2. **VENDOR INFO**: Product information and Vendor information, and the product UID (unique 128bit identifier / serial number).
3. **GPIO MAP**: a listing of CaribouLite's RPi GPIO states and flags, for each GPIO pin (GPIO2-GPIO27).
4. **DEVICE TREE**: as the system is booting, the RPi kernel automatically reads this ATOM from the EEPROM and sets it as an overlay. As a result, the kernel modules needed for CaribouLite to operate (SMI, SPI, etc.) are probed on startup and configured according to the overlay.
5. **PROPRIETARY DATA**: historically proposed for IQ, TX-power and reference-clock calibration and GPIO/PMOD settings. The populated layout and calibration use are not established by this guide; validation remains DOC-05.

## Identity for reproduction boards

Requirement recorded 2026-11-06: the new reproduction boards must be identifiable
as our own production run when their EEPROM images are prepared. The selected
vendor string is `CaribouLite Reproduction 2026Q4 PD9JH`, including the owner's
callsign and production-run marker.
Keep the string below 64 bytes, including its terminating NUL, to fit the current
library's board-info buffers.

Keep the product string exactly `CaribouLite RPI Hat`: the current
[SoapySDR discovery code](../../software/libcariboulite/src/soapy_api/SoapyCariboulite.cpp)
matches it literally, while it only reports the vendor string. Preserve the
variant's product ID (`0x0001` for Full, `0x0002` for ISM) and the existing
product version (`0x0001`) for the unchanged first reproduction. Generate and
record a unique, valid UUID for each board, and reuse that UUID if the board is
reprogrammed. The ownership marker belongs in the vendor text, not in the UUID.
This records the image-preparation requirement; a general production procedure
remains tracked under DOC-05. The first blank-board initialization, readback
and post-reboot detection passed as recorded below.

## Gracefully Accessing Data
To access the EEPROM data, one can use our code which also validates and decodes the information. The easier way to access the information within the programmed EEPROM is to use the boot-time device-tree view under `/proc/device-tree` as follows:

```
cd /proc/device-tree/hat/

# name
cat name

# product: "CaribouLite RPI Hat"
cat product

# product_id: "0x0001"
cat product_id

# product_ver: "0x0001"
cat product_ver

# uuid: "AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE" GUID format
#       which is also the board's raw serial number
cat uuid

# vendor: "CaribouLabs.co"
cat vendor
```

## Reprogramming the EEPROM
The implementation is under [hat](../../software/libcariboulite/src/hat/) and
[cariboulite_production.c](../../software/libcariboulite/src/cariboulite_production.c).
General programming/restore instructions and write-protection handling remain tracked as
[DOC-05](../../ROADMAP.md#documentation-validation-backlog). Do not substitute
FPGA programming for EEPROM programming; they target different devices.

### First blank-board initialization, 2026-11-06

The installed Full board's CAT24C32 responded on I2C bus 0 at address `0x50`.
Two complete 4096-byte reads before programming were identical and entirely
`FF`. Initialization then passed with:

| Identity field | Programmed value |
| --- | --- |
| Vendor | `CaribouLite Reproduction 2026Q4 PD9JH` |
| Product | `CaribouLite RPI Hat` |
| Product ID / version | `0x0001` / `0x0001` |
| Board UUID | `d8810044-c444-46f4-a548-703412cbf971` |

The image was generated using the installed Raspberry Pi `eepmake -v1`, with
three legacy HAT atoms: vendor identity, GPIO-bank-0 map and the existing
1100-byte `software/devicetrees/cariboulite.dtbo`. Unused GPIO entries were
zeroed; the used GPIO settings match the library's map. The overlay also passed
offline application against this host's Pi 4 base device tree.

The 1250-byte payload was padded with `FF` to 4096 bytes. Programming preserved
a full blank-device backup, respected 32-byte page boundaries, waited 10 ms
after each write and verified each page. Page zero, containing the HAT header,
was written last. Two complete final readbacks matched the prepared image;
independent parsing verified the identity, atom lengths/CRCs and embedded
overlay. `eepdump` also decoded the readback successfully.

Full programmed-image SHA-256:
`508c2ee1ae08119e3f006cc563da8391bb598505bb2b4771d7f5b93a6513aa3c`.
Blank backup SHA-256:
`f47a8ec3e9aff2318d896942282ad4fe37d6391c82914f54a5da8a37de1300c6`.

Local evidence is retained under `build/eeprom-init-20261106/pd9jh-full/`:
`settings.txt`, `manifest.json`, `image.eep`, `image.bin`, `before.bin`,
`after.bin`, decoded data and `programming-receipt.json`. The preparation and
checked single-board writer scripts are in the parent directory. These are
local, ignored build artifacts. Preserve this board's UUID when reprogramming;
generate a new UUID for each additional board rather than copying this image.

After reboot, `/proc/device-tree/hat` reported the programmed product, vendor
and UUID, and the EEPROM overlay created the SMI controller/device-tree nodes.
The initial backend failure came from the missing custom `smi_stream_dev`
module after the host moved from kernel `6.18.50+rpt-rpi-v8` to
`6.18.60+rpt-rpi-v8`. Rebuilding, installing and loading the matching module
restored `/dev/smi`; backend initialization then passed without reprogramming
the EEPROM. See the [driver recovery guide](../../driver/README.md#missing-devsmi-after-a-kernel-update).

This establishes blank-device initialization, readback and post-reboot
recognition on this host. Restoration and a general production procedure
remain unvalidated. Subsequent [RX/TX and clock checks](../u25-tx-timing-diagnosis-2026-11-06.md)
record the separate U25 frequency mismatch on this board.

# License
<a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-sa/4.0/88x31.png" /></a><br />This work is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/">Creative Commons Attribution-ShareAlike 4.0 International License</a>.

## RX frequency calibration image preparation

The first persistence implementation is an offline image tool,
[`rx_calibration_eeprom.py`](../../software/libcariboulite/tools/rx_calibration_eeprom.py).
It accepts a complete EEPROM backup and a per-board calibration JSON in the
[measured affine format](../baselines/20261203-hif-affine-calibration/README.md),
then creates a new image without modifying the input. Example:

```sh
python3 software/libcariboulite/tools/rx_calibration_eeprom.py backup.bin \
  --calibration docs/baselines/20261203-hif-affine-calibration/board2-hif-rx-affine-calibration.json \
  --output calibrated.bin
python3 software/libcariboulite/tools/rx_calibration_eeprom.py calibrated.bin
```

The [board #2 TX record](../baselines/20261207-board2-hif-tx-calibration/board2-hif-tx-calibration.json)
uses the same JSON fields with `direction: TX`. Prepare it against a complete
backup of the board's current EEPROM to preserve any existing RX record. Use
`--direction TX` to inspect the prepared TX atom. Inspection defaults to RX.

The calibration UUID must match the vendor atom UUID. Every existing atom CRC,
sequence and length is checked. Existing identity, GPIO, overlay and unrelated
custom atoms are preserved byte for byte. An existing recognized calibration is
replaced in place; otherwise a custom atom is appended only into erased (`FF`)
space within the supplied image capacity. The output must be a new file.

The custom atom payload is 68 bytes, encoded explicitly in little endian:

| Offset | Type | Meaning |
| --- | --- | --- |
| 0 | 8 bytes | `CLRXCAL` for RX or `CLTXCAL` for TX, followed by a zero byte |
| 8 | uint8 | Format version 1 |
| 9–11 | Three uint8 | Channel HiF=1, direction RX=1 or TX=2, low converted region=1 |
| 12 | 16 bytes | UUID in standard network byte order |
| 28, 36 | Two uint64 | Lower and upper measured reference frequencies, Hz |
| 44, 52 | Two IEEE 754 binary64 | Physical tuner offset Hz and error ppm |
| 60, 64 | Two uint32 | Modem IF 2495000000 Hz and mixer reference 32000000 Hz |

The payload is **68 bytes** (the enclosing atom adds an 8-byte header and
2-byte HAT CRC). The physical model is
`actual = offset + nominal * (1 + ppm * 1e-6)`.
Each board can store one record per direction. The bounds apply to that record's
direction and low converted HiF path with the specified IF and reference. An
RX-only SDK can still read `CLRXCAL` when the `CLTXCAL` atom is present. The
current SDK rejects unknown versions of recognized atoms, duplicates, and
inconsistent records.

The image tool prepares and inspects images only. The device writer below can
program them; the SDK loading and tuning behavior is described below. Keep the original full EEPROM backup
and measurement JSON as provenance; the compact record does not contain the
measurement captures or certify absolute accuracy.

Run the format and preservation tests with:

```sh
python3 -m unittest discover -s software/libcariboulite/tests -p test_rx_calibration_eeprom.py
```

### Programming a prepared calibration image

[`program_rx_calibration.py`](../../software/libcariboulite/tools/program_rx_calibration.py)
uses an existing Linux `at24` sysfs EEPROM device. It does not probe buses or
instantiate drivers. Select the EEPROM path explicitly and stop other EEPROM
writers and radio applications before use. The advisory lock coordinates only
cooperating processes; it cannot prevent another program from accessing the bus.

First run the read-only preflight (substitute the actual bus/device path):

```sh
sudo python3 software/libcariboulite/tools/program_rx_calibration.py \
  /sys/bus/i2c/devices/9-0050/eeprom calibrated.bin \
  --backup-dir /var/tmp/rx-calibration-preflight
```

To program the reviewed image, use `--write` and a **new** backup directory:

```sh
sudo python3 software/libcariboulite/tools/program_rx_calibration.py \
  /sys/bus/i2c/devices/9-0050/eeprom calibrated.bin \
  --backup-dir /var/tmp/rx-calibration-write --write
```

Two full initial reads must agree. The writer reconstructs the permitted change
from the live EEPROM and rejects any target image with unrelated differences.
For a TX update, explicitly pass `--direction TX` on both invocations. The
writer checks that the RX record and all unrelated bytes are preserved.
It saves and flushes `before.bin`, `target.bin` and `preflight.json` before any
write, then rechecks the live contents. Only changed chunks are written through
`at24`, which handles physical EEPROM page geometry. Each chunk is read back
immediately; an appended atom is published by writing the HAT header last.
Two complete final reads must match the target before `verified.json` is saved.
Identical calibration images cause no EEPROM writes.

An interrupted append can leave an unreferenced partial atom in the tail; an
interrupted replacement can invalidate the existing calibration atom CRC.
Neither operation is power-loss atomic. On failure, stop and retain the backup
and target for inspection and recovery; this tool deliberately does not attempt
an automatic rollback or overwrite a damaged image. A missing `verified.json`
means success has not been recorded, even if some writes completed. The SDK reads calibration at initialization; restart radio applications after
programming to load the new record.

The writer is tested with temporary file devices and injected short writes and
readback failures. The RX deployment below records hardware verification. The
board #2 TX image has passed read-only hardware preflight. Run both image and
writer tests with:

```sh
python3 -m unittest discover -s software/libcariboulite/tests -p '*rx_calibration*.py'
```

### SDK loading and calibrated RX/TX tuning

Normal SDK initialization reads already-bound EEPROM devices matching
`/sys/bus/i2c/devices/*-0050/eeprom`. It takes a shared advisory lock and requires
two identical reads, valid HAT atom lengths/sequences/CRCs, the detected board
UUID in both vendor and calibration atoms, and a supported calibration record.
Multiple matching calibrated devices are rejected. The loader does not create
I2C devices or write EEPROM. If no usable record is accessible, tuning keeps its
nominal behavior; initialization logs whether calibration was loaded. Bind the
appropriate `at24` device before starting an application if it is not already
present. Production initialization keeps calibration disabled.

For Full boards on HiF, the SDK selects the record for the active direction.
Targets inside that record's inclusive measured bounds use
`command = (target - offset) / (1 + ppm * 1e-6)`. Correction requires the stored
2495 MHz modem IF and 32 MHz mixer reference configuration. Frequencies outside
the measured range, S1G, ISM boards and direct mixer LO output use nominal
tuning. The driver preserves
the original target as `requested_rf_frequency`; after programming, it applies
the forward model to the quantized nominal tuner frequency for the returned
frequency, `actual_rf_frequency` and `rf_frequency_error`. LO/IF getters continue
to report nominal register-derived frequencies. The calibrated RF value is an
estimate from the fitted model, not a live frequency measurement.

On RX/TX activation, the driver retunes when necessary to apply the selected
direction's correction or return to nominal tuning before enabling streaming.
This also covers a direction change made while the channel was inactive. The
radio state's `rx_frequency_calibration_applied` and
`tx_frequency_calibration_applied` fields report the most recent successful tune.
Rebuild the library and clients together:
the internal system and public radio state structures have grown.

The host tests compile the C decoder and correction functions with strict and
production fast-math flags, read images generated by the Python tool, exercise
both recorded board calibrations, and reject malformed, duplicate, nonfinite,
wrong-board and unsupported records. They check correction direction, inverse
and forward math, quantization and range/configuration guards. Run them with:

```sh
python3 -m unittest discover -s software/libcariboulite/tests -p '*rx*calibration*.py'
```

Native Pi Zero builds of the SDK, Soapy module, test application and radio
backend passed on both boards on 4 December 2026. All 18 calibration tests and
strict, production and sanitized tuner arithmetic tests passed on both hosts.
On-hardware EEPROM load, RX retune and RX/TX transition validation remain
required; the deployment preparation below performed no programming or RF test.

### Prepared deployment on 4 December 2026

The boards are currently on the Pi Zeros, with their live boot and EEPROM UUIDs
verified against the 3 December calibration files:

| Host | Address | Calibration |
| --- | --- | --- |
| pi0a-trixie | 192.168.6.37 | Original, `c132d0e7-d7dd-457a-b105-4a5cd97e7e80` |
| pi0b-trixie | 192.168.6.69 | Board #2, `36b67ac4-b313-4369-99bd-4b3e09caabfa` |

Each host has an isolated, successfully built release under
`/home/pi/src/cariboulite/build/rx-calibration-20261204/`. The `eeprom/` directory
contains two-read-verified `before.bin`, prepared `target.bin` and
`prepared.json`. Local copies are under this repository's
`build/rx-calibration-deployment-20261204/pi0a/` and `pi0b/` directories.
Each target appends a 78-byte custom atom and updates the HAT header; existing
atoms and the remaining EEPROM tail are preserved.

`deployment-plan.json` lists the 34 final file changes for each board, including
source, rebuilt clients, system SDK/Soapy files and a boot-time EEPROM binding
service. `finalize.py` without arguments generates and verifies that plan only.
Its explicit `--apply` mode requires root and checks the live board, artifact
hashes, unchanged destination files and idle SMI device. It backs up installed
files before programming, rechecks the live EEPROM against the reviewed backup,
uses the verified sysfs writer, installs the rebuilt files, enables the EEPROM
binding service and checks that the installed SDK loads the stored record.
It does not start radio applications or transmit. Keep the release directory:
the rebuilt local applications use its SDK path.

The binding service exposes the known 24C32 on I2C bus 0/address 0x50 at boot
and grants the `i2c` group read access (`0640`). This is necessary because neither
Pi initially had an `at24` device bound, and the SDK intentionally does not bind
one itself. The service runs before `SoapySDRServer.service`.

The original activation step required interactive sudo authentication on each Pi:

```sh
sudo python3 /home/pi/src/cariboulite/build/rx-calibration-20261204/finalize.py --apply
```

Success produces `programmed/verified.json` and `deployed.json`; prior installed
files are retained under `activation-backup/`. If activation fails, retain those
artifacts and inspect before retrying; the writer does not automatically roll
back a partial EEPROM update. After activation, verify normal RX tuning against
the reference source, with any application-level manual frequency correction
cleared to avoid applying the calibration twice.

#### pi0b binding recovery and activation

On 4 December 2026, pi0b's first activation stopped before programming: the
kernel pinctrl cache reported GPIO0/1 as ALT0 I2C while the hardware pins were
inputs, causing EEPROM reads and the `at24` probe to time out. Restoring those
two dedicated pins to ALT0 recovered reads; two complete reads matched the
original backup SHA256 before any programming. The helper now restores the
pins, reuses an existing unbound EEPROM client, retries driver attachment and
preserves each prior activation backup.

The first service start also exposed that `/dev/i2c-0` has no udev `systemd`
tag on these Pis, so requiring its `.device` unit left startup waiting. The
service now orders after module loading and waits a bounded time for the actual
adapter sysfs node. The already verified EEPROM was not rewritten to repair
this service dependency.

**pi0b is now deployed.** Its complete EEPROM SHA256 is
`2f0b56c46a996782224457e8ecb90796f517dc13aa44735e4b1db7cc2a8a5776`,
matching the reviewed target. All 34 final installed file hashes were verified, including the GPIO runtime fix below.
The enabled EEPROM service started successfully. Deployment receipts are
`deployed.json` and `programmed/verified.json`; the original failed-attempt
backup and the subsequent successful-attempt backup are both retained.

The corrected helper and refreshed plan were staged on pi0a and its activation
subsequently completed successfully, as recorded below. Running `--apply` on a board whose `programmed/` directory already
exists now stops for inspection rather than attempting a second programming
pass. RF accuracy and reboot behavior still require their own validation.

Normal Soapy startup verification exposed the source of the pin reset: the
existing `start_mmap()` wrote zero through each newly mapped pointer.
`/dev/gpiomem` aliases these mappings to GPIO, so this cleared GPFSEL0 and
silently returned GPIO0/1 to inputs during SDK initialization. Mapping now
preserves existing MMIO values; peripheral setup still explicitly configures
its own pins. The new hardware-free `test_gpio_mapping.py` exercises the real
mapper with simulated aliased and distinct register banks. It detects the
original bug and passes with strict and production flags on both Pi Zeros.

The corrected SDK and Soapy builds are now installed on both pi0b and pi0a.
On pi0b, normal Soapy startup explicitly logged the EEPROM calibration UUID;
the `pi` user successfully loaded the stored coefficients, EEPROM reads remained
valid after SDK shutdown, and restarting the enabled boot service succeeded.
No stream or transmission was requested. The final EEPROM image is unchanged
from the first verified calibration write. Verification evidence is retained
under `soapy-startup-verification.log`, `nonroot-verification.json` and
`deployed.json` in the deployment directory. Reboot and RF accuracy tests remain
outstanding.

#### pi0a activation completed

The user activated pi0a using the corrected helper. Two full EEPROM readbacks
matched its reviewed target SHA256
`d1f0203f4972b02414ce65703146730c21ce8e351fafdbf6a321a9bb5a4c5968`.
The original board UUID `c132d0e7-d7dd-457a-b105-4a5cd97e7e80` loads physical
offset −272.17146877562885 Hz and error −2.151205154463067 ppm.

Follow-up checks confirmed that normal Soapy startup loaded the calibration,
the unprivileged `pi` user could still read it after shutdown, EEPROM GPIO0/1
remained in ALT0, and the enabled boot service restarted successfully. Both
boards' final 34 installed artifact hashes and complete EEPROM images were
verified against their deployment plans. Receipts and startup logs are retained
on the Pis and locally under `build/rx-calibration-deployment-20261204/`.
The deployment is complete on both boards; reboot persistence and RF accuracy
have not yet been measured after deployment.
