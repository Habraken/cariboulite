# CaribouLite sequencer project

The current schematic is **cariboulite-sequencer.kicad_sch**, a single root sheet
opened through **cariboulite-sequencer.kicad_pro**.

See the [consolidated design review](../../docs/sequencer-design-review.md) for
current component references, resolved findings, remaining driver work, and
current/timing calculations. It replaces the three earlier review documents.

The notes below describe the **archived generated starter, revision 0.3**.
Its generator, CSV/BOM and previews are not current. Do not run `generate.py`
over the manually edited schematic; doing so overwrites the design.

---

# Archived starter documentation

Open **cariboulite-sequencer.kicad_pro** in KiCad, then its schematic. The root
sheet links to `power.kicad_sch`, `sequencer.kicad_sch`, and `outputs.kicad_sch`. Keep this directory
together: it includes an editable local symbol library and symbol table.
SVG and PNG drawings are in `previews/` for viewing without KiCad: [timing](previews/sequencer.png), [output drivers](previews/outputs.png), and [power](previews/power.png).

This is an electrically connected **design starter, not a build-ready design**.
X1, X2 and X3 are explicit functional placeholders, not purchasable parts.
Revision 0.3 redraws the circuit using conventional KiCad symbols, individual
Schmitt gates, connected RC networks, wired MOSFET output stages, and connected
PD configuration dividers. The three functional sheets are:

- **Power (A3):** USB-C connector and PD controller on the left, unfinished power
  path above/right, voltage/current dividers and decoupling below.
- **Timing (A4):** isolated request at upper left, PA timing path above the relay
  timing path, signal flow left to right. U2G and C12 show the logic supply.
- **Outputs (A4):** active-high 5 V PA enable above the two relay drivers; the
  relay drivers are wired to their off-board coil connector.

PA_ON, RELAYS_ON and shared power rails cross sheets using global labels.
Small local labels identify important nodes; the signal paths themselves are
wired. The controller and unfinished power blocks use project-local symbols;
MOSFETs use project-local flattened copies of standard KiCad symbols. Other
components use standard library IDs and have embedded symbol definitions.
Candidate footprints require checking before layout; connector and passive
footprints have not been selected. `starter-bom.csv` is provisional, and
`connections.csv` defines the expected physical pin connections (including
internal nodes that do not need visible labels). The USB-C shield pin uses the
standard KiCad pin identifier `SH` rather than the earlier custom `S1`.

## Sequencer

The request is active-high, 3.3 V. J2 pin 1 connects to CaribouLite J6 pin 1
(PMOD_IO1, FPGA B24); J2 pin 2 connects to J6 pin 9 or 10. Identify pin 1 from
the board marker. This mapping follows the existing implementation notes in
`docs/baselines/20261219-fpga-pa-output-fit/implementation.md`.

U3 is a phototransistor input optocoupler. R10 = 680 ohm gives approximately
3 mA LED current at nominal 3.3 V; select a specific optocoupler/CTR grade and
verify low-current CTR over temperature against the 10k collector pull-up.
GND_FPGA is separate from sequencer GND. External USB/computer/PA wiring may
bridge this separation; the drawing does not promise complete system isolation.

U2 is a **74HC14**, containing six Schmitt inverters, powered at 5 V:

| Stage | Function |
| --- | --- |
| U2 pins 1 → 2 | Convert active-low optocoupler output into TX_REQ |
| R13/C10, D1/R14, U2 pins 3 → 4 → 5 → 6 | Delay PA assertion; discharge quickly for PA release |
| R15/C11, D2/R16, U2 pins 9 → 8 → 11 → 10 | Charge quickly for relay assertion; delay relay release |
| U2 pins 13 → 12 | Invert PA_ON to control the active-low gate of PA-enable PMOS Q3 |

Initial slow paths use 15k / 1uF (15 ms time constant). Fast diode paths use
1k to limit capacitor charging/discharging current. The switching delay depends
on Schmitt thresholds and capacitor state; it is **not a guaranteed 10 ms**.
Set component values after checking worst-case thresholds, tolerances, leakage,
coil operation, release and contact bounce. The intended order is:

- Request rises: relay drivers assert quickly, PA key asserts after the slow RC delay.
- Request falls: PA key releases quickly, relay drivers release after the slow RC delay.

Q1/Q2 are candidate 2N7002 low-side drivers. Each off-board 5 V / 178 ohm coil
is about 28 mA nominal; check worst-case current and MOSFET on-resistance at the
actual gate voltage. J3 pins 1/2 serve coil 1, pins 3/4 serve coil 2. The flyback
diodes remain **off-board**: cathodes to +5 V, anodes to their coil low-side
terminals. Account for the supplied 6 ms diode-clamped release and 3 ms bounce
figures when choosing the delay. No relay contacts or RF paths are drawn here.

The PA is the **Mini-Kits EME178 revision 2, 70 cm**, with a user-specified
maximum supply current of **1.2 A at 12 V**, and **active-high 5 V on its PA-enable
pad**. J5 supplies its continuous 12 V; J4 pin 1 connects to the PA-enable pad,
and J4 pin 2 connects to PA ground. PA ground and sequencer ground are shared.
Do not apply 5 V directly to the RF module's gate/bias adjustment pad.

U2's sixth inverter drives Q3, an onsemi BSS84 P-channel MOSFET, through R24.
With PA_ON high, PA_OFF goes low and Q3 sources the regulated 5 V rail to J4.
R25 pulls the gate to its source when undriven; R26 pulls PA enable to ground
when Q3 is off. This replaces the earlier isolated contact-closure candidate;
U4 has been removed. Q3 switches only the enable input, **not the 1.2 A PA
supply**. Confirm the enable input's load current, capacitance, and required
voltage against Q3's voltage drop and turn-off discharge before sign-off. The
manufacturer's public page does not specify the revision-2 enable-pad current;
this interface requirement comes from the user's board information.

The input pull-down and MOSFET gate pull-downs establish useful static defaults.
They do not guarantee glitch-free power-up, brownout, or asymmetric supply
sequencing. A power-valid/reset inhibit and discharged timing capacitors must be
addressed before connecting a PA. Fast re-keying can shorten RC delays because
capacitors retain charge. The FPGA request has no host-loss watchdog or relay
feedback. Check the complete RF/relay sequence on the bench, including startup,
loss of USB power, and aborted transmissions; preserve sufficient software lead
and tail margins.

## USB-C PD power

U1 is a CYPD3177 sink controller with CC1/CC2 connected separately to J1. Its
internal Rd terminations are used. The controller **negotiates voltage; it does
not convert an arbitrary supply into 12 V**. Choose a PD source explicitly
advertising 12 V. A source offering only 5/9/15/20 V cannot meet this request.

VBUS_MIN and VBUS_MAX both use 5.1k pull-up / 2.4k pull-down for 12 V only.
ISNK_COARSE requests 2 A using the same divider; ISNK_FINE is tied
low. The setting is a request, not enforced overcurrent protection. The 12 V / 2 A source budget is 24 W versus 14.4 W for the PA at its stated
maximum; the remaining budget covers the 5 V converter, both relay coils,
logic, enable load and margin. X3 has a 5 V / 0.5 A design target; its
implementation and output regulation remain unresolved.
VDDD and VCCD have local decoupling; FLIP has a 49.9k pull-up for a power-only
port. Unused data and DNU pins are unconnected. TP1 exposes the FAULT signal.

Complete these blocks before electrical sign-off:

- **X1:** back-to-back PFET sink power path, gate resistor/soft-start network,
  voltage/current ratings and VDC_OUT sensing, following the CY4533 reference.
  There is deliberately no direct VBUS-to-load bypass. SAFE_PWR_EN is unused.
- **X2:** appropriately rated fuse/current limit and any required PA protection.
- **X3:** complete 12-to-5 V buck circuit or specified module, including its
  magnetics, capacitors and layout. A buck is preferred to dissipating relay and
  logic power in a 7805.

Also resolve connector model and shield bonding, ESD, cable/current capability,
input capacitance/inrush, output bulk storage, thermal behavior and power-valid
inhibition. This draft uses the exact-12-V approach. Negotiating 15 V and adding
a regulated 12 V converter is an alternative if broader source compatibility is
required; that converter is not included.

## Verification and regeneration

Checked with installed KiCad CLI **10.0.6**:

- All four schematic sheets, including the root, parse and export to SVG.
- The circuit retains 49 components (excluding power symbols), with 141 connected
  device pins in 36 circuit nets. Exported connectivity was compared pin by pin
  against revision 0.2: no circuit nets were split or merged.
- Exported connectivity agrees with every entry in `connections.csv`; input
  ground remains distinct from sequencer ground; PA-enable return now shares
  sequencer ground, and relay connectors reach their corresponding MOSFET drains and the shared 5 V rail.
- ERC reports **three undriven-power errors**, on VBUS_RAW, GND and +12V_PD.
  External-source power flags are not inserted and the PD power path is a
  placeholder. There are no other ERC findings. This is not electrical approval;
  ERC cannot validate functional placeholders or analog timing.

`generate.py` and `symbol_helpers.py` use Python's standard library plus the
installed KiCad symbol libraries to recreate the schematic, local library and
BOM. Set `KICAD_SYMBOL_DIR` if the stock symbols are installed elsewhere.
`connections.csv` remains the independent expected-connection reference.
The generator creates new UUIDs and **overwrites schematic edits**; run it only
when deliberately rebuilding this starter. Edit the KiCad files directly for
the ongoing design. Previews do not update automatically; regenerate them with
KiCad CLI after edits.

## Component references

- [Infineon CYPD3177 datasheet, revision C](https://www.infineon.com/assets/row/public/documents/30/49/infineon-cypd3177-24lqxq-datasheet-en.pdf): pin table, application diagram and voltage/current selection tables. Consult the CY4533 EVK schematic for the complete power path.
- [TI SN74LVC2G17](https://www.ti.com/product/SN74LVC2G17): the part proposed in the sketch is non-inverting; it does not implement the drawn inversion bubbles.
- [Nexperia 74HC14 / 74HCT14 datasheet](https://assets.nexperia.com/documents/data-sheet/74HC_HCT14.pdf): selected inverter pin mapping and thresholds. This drawing selects HC14, not HCT14; timing must use the chosen part's specifications.
- [Nexperia 2N7002 datasheet](https://assets.nexperia.com/documents/data-sheet/2N7002.pdf): candidate relay MOSFET pin mapping and electrical ratings.

The PC817 input candidate differs from the HCPL logic optocouplers in the supplied
sketch. Those devices require their own supply/output arrangements and are not
pin-for-pin replacements for the input phototransistor symbol used here.

Revision 0.2 incorporates the user's PA identification, current and enable
polarity. References: [Mini-Kits EME178 support](https://www.minikits.com.au/eme178),
[70 cm PA product](https://www.minikits.com.au/70cm-7W-Amplifier), and
[onsemi BSS84 datasheet](https://www.onsemi.com/pdf/datasheet/bss84-d.pdf).
Mini-Kits notes that operation at 12 V can affect the available bias range;
verify the amplifier's own bias adjustment according to its construction notes.
No PA bias modification is part of this sequencer design.

Revision 0.3 changes drawing organization and symbol representation. The
component values and circuit connectivity remain those of revision 0.2. The
three unfinished power blocks and power-up inhibition still need design work.
