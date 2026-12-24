# CaribouLite sequencer — consolidated design review

Updated **25 December 2026**. Consolidates the power, full-schematic and
current/timing reviews originally written on 24 December. This is the single
maintained review; the older review filenames link here.

Reviewed file: [cariboulite-sequencer.kicad_sch](../hardware/sequencer/cariboulite-sequencer.kicad_sch),
now the project's single root sheet. A fresh KiCad 10.0.6 XML netlist and ERC
report were exported for this update. No schematic edits were made.
Calculations below are estimates, not measured hardware performance or PCB
sign-off. Component references are those of the current single sheet.

## Current disposition

| Item | Status |
| --- | --- |
| USB return, VSS and exposed-pad grounding | Fixed; verified in netlist |
| Fault-LED supply moved from VDDD to +5 V | Fixed; verified, R20/R21 = 620 ohm |
| Broken timing connections after grid alignment | Fixed; no disconnected-pin or off-grid ERC findings remain |
| Both coil positive terminals connected to +5 V | Fixed; verified |
| U6 second LED polarity | Fixed: R30 → pin 4, pin 3 → GND |
| R29/R30 LED drive | Changed to 750 ohm each; nominal current about 5.1 mA per LED |
| U5 capacitor-discharge current | Improved; approximately 22 mA nominal / 28 mA conservative bound |
| CaribouLite connector numbering and pitch | Corrected: J2 annotated, odd/even pinout, 2.54 mm socket |
| Previously identified footprint mismatches | Corrected; exact-part/mechanical checks still required |
| Q1/Q2 gate–source clamp | Deliberately omitted; decision closed |
| Two MOSFET relay drivers | Still to be implemented |
| Timing, startup and hardware behavior | Nominal calculations complete; bench qualification outstanding |
| ERC | Four undriven-power errors and three library mismatches |

## Remaining design work

### Relay drivers

Each off-board 5 V / 178-ohm coil draws approximately 28 mA nominal. The present
connections are J4.1/J5.1 to +5 V, J4.2 to U6.7 and J5.2 to U6.6. Both U6 LEDs
are now wired with the correct polarity.

The planned two MOSFET low-side drivers remain the main circuit change.
HCPL-063N is a logic optocoupler: its low output voltage is specified at 13 mA;
its 50 mA absolute maximum does not guarantee satisfactory direct coil drive.
[Broadcom datasheet](https://docs.broadcom.com/doc/AV02-0391EN).

A straightforward implementation uses U3A's active-high relay command to drive
two logic-level NMOS stages, each with a gate resistor and gate pull-down.
U6 currently shares input/output ground and supply, so it provides no galvanic
separation in this arrangement. If U6 is retained, explicitly design the output
pull-up/buffer and inversion: its low TX output must not turn an NMOS off when
TX requires it on. Keep the off-board flyback diodes, cathodes to coil positive
and anodes to coil negative. Validate the selected MOSFET at the actual gate
voltage and maximum coil current.

### Startup and power-valid behavior

Discharged timing capacitors represent asserted inputs to the inverters.
During power-up, the outputs can assert until those capacitors charge. The
raw-VBUS-fed buck normally starts before the negotiated PA supply, which may
mask this on ordinary attachment, but it is not an explicit startup inhibit.

Provide a defined inhibit/reset or establish acceptable behavior during
startup, brownout, failed negotiation, power recovery and an already asserted
request. PA_ON has no explicit hardware qualification by PA power valid.
A host-loss watchdog is also absent; this remains a known limitation.

## Input and steady-state logic

J2 now matches the checked CaribouLite Rev 2.8 J6 pin numbers:

| Function | J2 / CaribouLite J6 pins |
| --- | --- |
| Active-high 3.3 V PA request | 1 |
| Ground | 9, 10 |
| 3.3 V | 11, 12 |

The connector is now `Conn_02x06_Odd_Even` with a 2.54 mm socket footprint.
The earlier counter-clockwise numbering, 1.27 mm pitch and unannotated `J?`
findings are closed. Before layout, verify mating orientation, pin-1 position,
body clearance and connector height against the actual board. The board mapping
is also recorded in the [PA-output implementation notes](baselines/20261219-fpga-pa-output-fit/implementation.md).

U5 isolates the request input. Check actual FPGA loaded output voltage and
input-LED current against the optocoupler's guaranteed switching requirements.
The settled logic polarity is correct:

| Request | U5.7 | U3A.6 relay command | U3B.4 PA_ON |
| --- | --- | --- | --- |
| Low / RX | High | Low | Low |
| High / TX | Low | High | High |

D3 makes relay assertion fast; R25/C16 delay relay release. R26/C17 delay PA
assertion; D4 makes PA release fast. J3 carries PA supply on pin 1, ground on
pin 2 and active-high PA_ON on pin 3. Confirm the EME178 enable-pad load against
U3B's output capability and the actual regulated voltage.

## Current margin

The saved timing/drive values are:

| Component | Value |
| --- | ---: |
| R24, U5 output pull-up | 2.2k |
| R25, relay release timing | 9.09k |
| R26, PA assertion timing | 9.09k |
| R27/R28, diode paths | 220 ohm |
| C16/C17 | 1uF |
| R29/R30, U6 LED resistors | 750 ohm |

At TX assertion, U5 sinks the pull-up current, both slow-path currents and
the C16 fast-path current. For VCC = 5.111 V, VOL = 0.4 V and VD = 0.65 V:

```
Ipeak = (VCC − VOL)/R24
      + (VCC − VOL)/R25
      + (VCC − VOL)/R26
      + (VCC − VOL − VD)/R27
      ≈ 21.64 mA
```

This comprises 2.14 mA through R24, 1.04 mA through the two slow resistors
combined and 18.46 mA through the fast branch. Current falls as the capacitors
discharge. A resistor-only bound at VCC = 5.280 V, zero diode/output drops and
−1% resistor tolerance is **27.84 mA**: about **22 mA below the 50 mA absolute
maximum**. This assumes capacitor voltages do not exceed the supply and excludes
external transients. The corresponding ideal resistive-load-line calculation
bounds instantaneous output dissipation near 37 mW.

The former 100-ohm current-margin finding is superseded. The new values provide
reasonable calculated margin, although the fixed 0.4 V output used in timing
estimates is not a guaranteed voltage throughout the higher-current pulse.
[Broadcom output specifications](https://docs.broadcom.com/doc/AV02-0391EN).

R29/R30 give approximately 5.1 mA per LED at 5.11 V with a 1.3 V LED drop.
Their earlier overdrive/heavy-pull-down findings are closed. Verify minimum LED
current using actual logic-output and LED-voltage limits.

## Timing against the approximately 10 ms target

The model includes both capacitor branches loading the shared 2.2k pull-up.
It treats the low optocoupler output as a fixed clamp, the off-state output as
open circuit and each diode as a fixed forward drop. A piecewise-linear model
was integrated with a 2 us step, starting with fully settled capacitors.

The illustrative nominal calculation uses VCC = 5.111 V, VOL = 0.4 V,
VD = 0.65 V, C16 = C17 = 1uF, and **assumed** Schmitt thresholds
VT− = 1.8 V / VT+ = 2.8 V. These thresholds are representative choices, not
manufacturer-specified typical values at this exact supply.

| Request edge | Logic event | Time after request edge |
| --- | --- | ---: |
| TX assertion | Relay command high | 0.36 ms |
| TX assertion | PA_ON high | 11.03 ms |
| TX release | PA_ON low | 2.71 ms |
| TX release | Relay command low | 9.95 ms |

The delayed logic edges are therefore close to 10 ms nominally. The gaps
**between output commands** differ:

- Relay assertion to PA assertion: **10.67 ms**.
- PA release to relay-release command: **7.24 ms**.

The latter is shorter because R24 limits the fast PA-off charging current,
while C16 loads the same source node. If the target means approximately 10 ms
between commands in both directions, **R25 = 12.7k** is a proposed bench trial:
the same model gives a 10.08 ms release gap and a 10.67 ms assertion gap.
**This change has not been applied**; the saved R25 remains 9.09k. If the target
means request-to-delayed-output time, the saved values already approach it.

The [74LVC2G14 threshold specifications](https://www.ti.com/lit/ds/symlink/sn74lvc2g14.pdf)
do not turn RC = 9.09 ms into a precise delay. As a sensitivity illustration,
using negative thresholds of 1.1–2.5 V gives PA-on delays of about 17.3–7.3 ms
at nominal model parameters. Those limits come from the 4.5/5.5 V tables and
are not an exact guaranteed range for the actual 5.11 V device. Including
assumed ±20% capacitor and ±1% resistor tolerances, supply and VOL variation
gives an illustrative PA-on envelope around 5–25 ms. Exact limits require the
selected capacitor's effective capacitance under bias and suitable threshold
bounds. Rapid requests can also start from partially charged capacitors.

The supplied relay figures allow 5 ms operation plus 3 ms contact bounce. The
10.67 ms nominal assertion gap leaves roughly 2.7 ms margin, but early PA-on
corners do not establish that margin. Measure contact settling as well as logic
edges. Software's provisional 25 ms waits must cover the actual logic delay and
required mechanical settling on each transition.

## Power delivery and protection

### PD controller and PA branch

U2 is CYPD3177. Its ground pins 19/22 and exposed pad 25 now share board GND
with the USB-C ground pins; the original VSS/USB-return fault is closed.
The three 5.1k/2.4k dividers request 12 V minimum, 12 V maximum and 2 A coarse
current. R7 is DNP; R8 = 2.4k pulls ISNK_FINE low, giving no fine increment.
VDDD/VCCD decoupling is present. The source must advertise 12 V: the controller
negotiates voltage rather than converting it. [CYPD3177 datasheet](https://www.infineon.com/assets/row/public/documents/30/49/infineon-cypd3177-24lqxq-datasheet-en.pdf).

Q1/Q2 form the intended source-to-source PFET path with a common gate. Their
drains connect raw VBUS and +12V_PD; VDC_OUT senses the switched rail before U4.
**Omitting their GS clamp is a deliberate, closed design decision.** No error
in the basic back-to-back topology was identified. The reference circuit's
zero-ohm R15 is a gate-path link, distinct from its series resistor and GS
protection components. [CY4533 reference, sheet 5](https://www.infineon.com/assets/row/public/documents/30/60/infineon-cy4533-ez-pd-bcr-evk-board-schematic-pcbdesigndata-en.pdf).

For the intended 12 V operation, nominal gate drive is within DMP3099L's ±20 V
GS absolute maximum. The downstream eFuse protects the PA supply, not the
upstream MOSFET gates; this distinction does not reopen the clamp decision.
[DMP3099L datasheet](https://www.diodes.com/datasheet/download/DMP3099L.pdf).

U4 is TPS259630. Its settings calculate as follows:

| Setting | Saved components | Nominal result |
| --- | --- | ---: |
| Current limit | R22 = 619 ohm | 1.470 A |
| UVLO rising | R16/R17/R18 = 464k/33.2k/47.5k | 8.100 V |
| OVLO | Same divider | 13.761 V |

Allow the stated PA maximum of 1.2 A, actual PA input capacitance/startup and
component tolerances. The selected thermal-fault recovery is latch-off. The
branch is not a 12 V regulator: actual PA voltage includes source tolerance
and switch/eFuse drops. [TPS2596 datasheet](https://www.ti.com/lit/ds/symlink/tps2596.pdf).

### Buck and fault LEDs

U1 is SY8303. The 124k frequency resistor and 10 nF bootstrap connection give
approximately 806 kHz operation. R12 = 100k / R13 = 13.3k set **5.111 V nominal**;
1% resistor extremes and feedback-reference limits give approximately
**4.947–5.280 V**, before ripple/load effects. Check the PA-enable input against
that range. The 45 uH inductor gives approximately 81 mA nominal ripple at
12 V input, consistent with the stated 200 mA design target. Specify actual
inductor saturation/DCR and capacitor voltage, dielectric and biased effective
capacitance. C5 = 100 pF is the optional capacitor across the upper feedback
resistor and is still DNP; C0G/NP0 is a suitable trial dielectric.
[SY8303 application guidance](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/SY8303AIC.pdf).

Both fault LEDs now use +5 V through R20/R21 = 620 ohm. They no longer load
U2's VDDD rail. The original LED-supply finding is closed; the revised supply
also keeps the eFuse fault output below its voltage rating.

The buck is fed by **raw VBUS**, bypassing the PD switch and PA eFuse. Thus
logic power can exist without a valid 12 V contract and can remain during a
PA protection shutdown. Include this in startup/power-valid validation. Budget
all input capacitance and inrush, local eFuse bypass, output ramp under load,
and total source current. Test the shared +5 V rail during coil switching.

## Packages, ERC and release checks

The earlier mismatches have been corrected: Q3 uses SOT-23, U3 uses SOT-23-6,
resistors/LEDs use appropriate component footprint families, and J2 uses a
2.54 mm socket. These are resolved findings, not outstanding requests to
change them again. An exact orderable-part/package audit remains necessary,
particularly USB-C geometry, QFN exposed-pad size and mating connectors.

The 25 December export reports **7 ERC findings**:

- Four undriven-power errors: the VBUS, ground and +5 V power-symbol nets,
  plus U4 VIN on +12V_PD.
- Three symbol/library mismatches: U4 and U5/U6.

No off-grid, unconnected-pin or dangling-wire findings remain, and the connector
is annotated. Resolve power-source modelling/flags and intentional symbol
changes before release. ERC does not validate analog timing or coil drive.
The earlier 193/287-count reports are superseded, as are findings tied to the
old multi-sheet reference numbers.

Remaining sequence: implement and check the two MOSFET drivers; resolve ERC and
finish the exact-part/layout checks; then measure input current, power ramp,
load steps, protection recovery, logic edges and relay contact settling under
normal, startup, brownout, disconnect and rapid-request conditions. Use dummy
loads before RF/PA operation. No measured hardware sign-off is claimed here.

## Documentation and traceability

This document replaces the substantive content of:

- `sequencer-power-review-2026-12-24.md`
- `sequencer-full-review-2026-12-24.md`
- `sequencer-current-timing-margin-2026-12-24.md`

Those files are link-only notices. The old starter generator, connection CSV,
BOM and previews describe an earlier generated revision and must not overwrite
or be used to approve the manually edited single-sheet schematic. The schematic
and this consolidated review are the current references.
