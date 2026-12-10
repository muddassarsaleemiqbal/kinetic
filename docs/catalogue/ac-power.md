# AC power equipment

Alternating current is a full system, as deep as DC (the owner's direction carried over from the first game): generators
with rotor angle,
excitation and governors through placed controllers; switchgear, transfer switches, protection; load banks; cable
sets; earth. The three-phase phasor network solves it (plan, 5.2), with transients and inrush (17.6a).

A generating set, a load bank and a cable set are **sub-assemblies** made of these and other families, never parts.
The first game's `genset_200_*`, `genset_1250_*` and `loadbank_300_*` parts become presets and sub-assemblies here.

### `generator_synchronous`: synchronous generator

- **Covers:** brushless synchronous generators with rotating exciters and diodes, for generating sets and locomotives:
  5 kVA to 3,000 kVA, 2 and 4 poles, 50 or 60 Hz, single- and two-bearing, low voltage (230/400 V, 480 V) and medium
  voltage (to 11 kV).
- **Parameters:** rated kVA and power factor; voltage and connection (star, with neutral); poles; frame (core length
  and diameter); exciter type (shunt, auxiliary winding, permanent-magnet pilot exciter); bearing arrangement (single
  bearing with SAE J620 discs, two bearing with a shaft); winding pitch (2/3 for gensets); temperature rise class
  (insulation class H, rise class F or H); details (optional): rated kVA and power factor, reactances (X″d, X′d, Xd),
  time constants, efficiency.
- **Stretch and snap:** core length and diameter stretch freely and the rating follows from the electromagnetic model;
  flanges and discs snap to SAE J617 and J620; voltages to IEC 60038.
- **Presets (11):** 20 kVA 4-pole single-bearing (small set), 250 kVA 4-pole (250 kVA set), 1,250 kVA 4-pole with PMG
  (1 MW set), 2,000 kVA traction alternator (locomotive), 5 kVA 2-pole portable, 40 kVA PTO generator (4-pole, driven
  at 1,500 rpm from a tractor's 540 rpm PTO through a speed-up box).
- **Options:** anti-condensation heater; winding and bearing temperature sensors; current transformers in the terminal
  box.
- **Interfaces:** `M-FLANGE` to the engine; `E-BUS` or `E-STUD` main terminals in its terminal box; `E-CONN` field and
  sensing to `voltage_regulator`.
- **Simulation:** synchronous machine model with rotor angle (so sets synchronise, share load and can slip a pole),
  subtransient and transient reactances for fault currents, excitation from the placed regulator, residual magnetism
  for build-up, inrush when motors start, unbalanced loads; winding heating; diode failures.
- **Look:** ventilated frame with fan guards, terminal box with cable glands, rating plate, cutaway showing the
  rotating field.
- **Use:** insulation tested; terminals torqued.
- **Vehicles:** G20, G250, G1M, TR, MK.
- **Phase:** 5 A.

### `voltage_regulator`: generator voltage regulator

- **Covers:** automatic voltage regulators for brushless generators: analogue and digital, shunt-, auxiliary-winding- or
  PMG-powered, with under-frequency roll-off, paralleling droop and over-excitation protection.
- **Parameters:** supply type; field current rating; sensing (single or three-phase); droop input; settings (voltage,
  stability, roll-off knee).
- **Stretch and snap:** sized by field current.
- **Presets (4):** shunt analogue, digital with PMG, digital paralleling.
- **Options:** bus interface (`D-485`); remote voltage trim.
- **Interfaces:** `E-TERM` sensing and field; `E-CONN`.
- **Simulation:** regulates by its control law from what it senses at its terminals; a sensing lead fault drives
  over-voltage; exciter field survives faults the way real ones do (17.6a).
- **Look:** small potted module with trimmers.
- **Use:** trimmed with a screwdriver.
- **Vehicles:** G20, G250, G1M, TR.
- **Phase:** 5 A.

### `switchboard`: switchboard and distribution board

- **Covers:** low-voltage switchboards and distribution boards (IEC 61439-1 and -2): main switchboards with ACBs and
  MCCBs, generator output panels, final distribution boards and consumer units; busbars 63 to 6,300 A; forms of
  separation 1 to 4.
- **Parameters:** sections and compartments; busbar rating and short-circuit rating; device layout (breakers, meters,
  ATS, terminals placed inside); form of separation; enclosure (from `electrical_enclosure`); cable entry.
- **Stretch and snap:** sections stretch freely in width; busbar sizes snap to rating; devices sit at their real
  widths and pitches.
- **Presets (9):** consumer unit (an RCD-split 10-way board for a house or a garage), 12-way distribution board,
  workshop board with 32 A three-phase sockets, generator output panel 400 A, 2,000 A main switchboard, site
  distribution board with sockets.
- **Options:** metering section; ATS section; door-interlocked isolators.
- **Interfaces:** `E-BUS` internal; `E-STUD` and glands for cables; sockets (`plug_socket_mains`) on the front.
- **Simulation:** busbar heating and fault forces; arc flash from bolted faults (energy into damage); each device acts
  by its own family.
- **Look:** painted cabinet with labelled doors, devices through cut-outs, single-line diagram label in our style.
- **Use:** switched and reset by hand; locked off.
- **Vehicles:** G20, G250, G1M, MK, W.
- **Phase:** 5 A.

### `transfer_switch`: automatic transfer switch

- **Covers:** transfer switches between two supplies (grid and generator, two generators): motorised changeover
  switches and contactor pairs (IEC 60947-6-1), 40 to 4,000 A, open- and closed-transition.
- **Parameters:** rating; poles (3 or 4, switched neutral); transition type; operator; controller (built in or a
  placed controller).
- **Stretch and snap:** rating snaps to the series.
- **Presets (5):** 125 A, 400 A, 1,600 A, 2,500 A closed-transition.
- **Options:** bypass isolator.
- **Interfaces:** `E-BUS` or `E-STUD`; `E-CONN`.
- **Simulation:** transfers only when commanded; closed transition needs the supplies in sync, otherwise the closing
  shock is real; neutral switching matters for earth faults.
- **Look:** motor operator on a switch block with position indicator.
- **Use:** manual operation handle in an emergency.
- **Vehicles:** G1M, W (airport).
- **Phase:** 5 A.

### `protection_relay`: protection relay

- **Covers:** numerical protection relays for generators, feeders, transformers and motors, with the functions numbered
  by IEEE C37.2: synchronism check (25), undervoltage (27), reverse power (32), loss of excitation (40), negative
  sequence (46), thermal (49), instantaneous and time overcurrent (50, 51) and their earth-fault forms (50N, 51N),
  voltage-restrained overcurrent (51V), overvoltage (59), earth fault (64), directional overcurrent (67), under- and
  over-frequency (81U, 81O), rate of change of frequency, differential (87) and lockout (86); inverse-time curves of IEC
  60255-151 (standard, very, extremely and long-time inverse) and IEEE C37.112; earth-leakage relays on core-balance
  transformers.
- **Parameters:** functions enabled; settings for each (pickup, curve, time multiplier, definite time); CT and VT
  ratios; trip and alarm outputs; details (optional): every setting, entered from a protection study.
- **Stretch and snap:** settings stretch within each function's range; curves snap to the standard families.
- **Presets (8):** generator relay (27, 32, 40, 46, 51V, 59, 81), feeder overcurrent and earth fault (50/51,
  50N/51N), transformer relay (50/51, 64, 87), sync check (25), mains decoupling relay (27, 59, 81 and rate of change of
  frequency), earth-leakage relay with core-balance CT, simple overcurrent relay (small set), lockout relay (86).
- **Options:** event and disturbance recorder; bus interface (`D-485`, `D-ETH`).
- **Interfaces:** `E-TERM`; `instrument_transformer` inputs; trip outputs wired to breakers' shunt trips.
- **Simulation:** measures only through placed transformers and trips breakers only by wire; its curves give real
  discrimination, so with grading margins of about 0.3 to 0.4 s the device nearest a fault clears it first, and wrong
  settings trip the whole site or fail to protect; a saturating CT under-reads a heavy fault. Source: Blackburn and
  Domin, *Protective Relaying: Principles and Applications* (CRC Press, 4th edition, 2014).
- **Look:** panel-mounted relay with a display, LEDs and keys.
- **Use:** settings entered on its keys; tested by injecting current with a test set.
- **Vehicles:** G250, G1M, W.
- **Phase:** 5 A.

### `instrument_transformer`: current and voltage transformer

- **Covers:** current transformers (IEC 61869-2; ring and bar types, 50/5 A to 5,000/5 A, accuracy and protection
  classes) and voltage transformers for metering and protection.
- **Parameters:** type; ratio; class; burden; aperture.
- **Stretch and snap:** ratio snaps to the series; aperture to the conductor.
- **Presets (9):** 400/5 A ring, 2,000/5 A bar, 1,600/1 A protection, core-balance CT for earth leakage, 11 kV/110 V
  VT.
- **Options:** none.
- **Interfaces:** around a conductor or busbar; `E-TERM` secondary.
- **Simulation:** ratio with saturation at fault currents (protection class holds accuracy to its limit factor); an
  open-circuited secondary is dangerous.
- **Look:** resin ring with polarity marks.
- **Use:** wired to meters and relays.
- **Vehicles:** G250, G1M, W.
- **Phase:** 5 A.

### `power_meter`: power meter

- **Covers:** multifunction meters and energy meters (IEC 62053) on panels and DIN rails: voltage, current, power,
  power factor, frequency, energy, harmonics.
- **Parameters:** inputs (direct to 80 A or via CTs); display; bus interface.
- **Stretch and snap:** sized by panel cut-out (96 × 96 mm) or DIN width.
- **Presets (3):** 96 mm panel meter, DIN energy meter, kWh meter.
- **Options:** pulse output.
- **Interfaces:** `E-TERM` voltage and CT inputs; `D-485`.
- **Simulation:** reads what it measures, with its accuracy class.
- **Look:** segment or graphic display in the shared typeface.
- **Use:** read by the person.
- **Vehicles:** G20, G250, G1M, MK, W.
- **Phase:** 5 B.

### `plug_socket_mains`: mains plug and socket

- **Covers:** IEC 60309 industrial plugs, sockets, inlets and connectors (16, 32, 63 and 125 A; 230 V and 400 V);
  household sockets and plugs (CEE 7, the island's type); single-pole power connectors of 400 A and 660 A class for
  generator cable sets; panel inlets.
- **Parameters:** standard; rating; poles; mounting (panel, surface, inline, interlocked with switch); IP rating.
- **Stretch and snap:** snaps to the standard's forms.
- **Presets (14):** 16 A 230 V, 32 A 400 V 5-pin, 63 A 400 V, 125 A 400 V, household socket, single-pole 400 A in five
  colours, single-pole panel receptacle.
- **Options:** interlock; spring lid.
- **Interfaces:** `E-MAINS` mating; cable inside.
- **Simulation:** contact resistance and heating at rated current; plugging under load arcs; keyed so a wrong voltage
  or phase position refuses (`connections.md`).
- **Look:** standard colours (blue 230 V, red 400 V), single-pole connectors coloured per IEC 60445.
- **Use:** plugged by the person; locking rings turned.
- **Vehicles:** G20, G250, G1M, MK, W.
- **Phase:** 5 A.

### `resistor_grid`: resistor grid

- **Covers:** power resistor elements for load banks, braking resistors (cranes, rail, drives), pre-charge and neutral
  earthing resistors: wire-wound and ribbon elements on ceramic insulators, 0.5 to 100 kW per element.
- **Parameters:** element type; power and resistance; voltage; arrangement (stacks in a frame); cooling (forced air,
  natural).
- **Stretch and snap:** power and resistance stretch freely; the element count and frame follow at real spacing.
- **Presets (8):** 5 kW load bank step element, 25 kW step, 100 kW braking resistor, neutral earthing resistor.
- **Options:** over-temperature switch.
- **Interfaces:** `E-STUD` terminals; mounting frame.
- **Simulation:** resistance rising with temperature; element temperature from airflow (no fan, it glows and fails);
  open circuit when burnt.
- **Look:** coiled ribbons glowing at load in a dark scene.
- **Use:** fans checked before loading.
- **Vehicles:** G20 (load bank), G250 (300 kW load bank), W.
- **Phase:** 5 A.

### `reactor_inductive`: reactor

- **Covers:** air-core and iron-core inductors for reactive load banks, harmonic filters and current limiting.
- **Parameters:** inductance; current; core type.
- **Stretch and snap:** sized by inductance and current.
- **Presets (3):** reactive load bank step, filter reactor.
- **Options:** taps.
- **Interfaces:** `E-STUD`.
- **Simulation:** reactive power; core heating; saturation.
- **Look:** wound coil on a core.
- **Use:** none by hand.
- **Vehicles:** G1M (reactive load bank option), W.
- **Phase:** 7 B.

### `surge_protector`: surge protector

- **Covers:** surge protective devices (IEC 61643-11, types 1 and 2) for installations and generator outputs.
- **Parameters:** type; maximum continuous voltage; discharge current.
- **Stretch and snap:** snaps to the series.
- **Presets (3):** type 1+2 for main boards, type 2 for distribution.
- **Options:** remote indication contact.
- **Interfaces:** `E-TERM`; DIN rail.
- **Simulation:** clamps lightning surges (17.6a: lightning strikes and does damage); wears out with each surge.
- **Look:** DIN module with a status window.
- **Use:** cartridge replaced when the window shows red.
- **Vehicles:** G1M, MK, W.
- **Phase:** 7 B.

### `synchroniser`: synchroscope and synchroniser

- **Covers:** the devices that bring a generator into step with a live busbar before its breaker closes: synchroscopes
  (a rotating pointer or LED ring showing phase difference and slip), synchronising lamp sets (dark and bright lamp
  methods), double voltmeters and frequency meters, automatic synchronisers that bias the governor and the voltage
  regulator until voltage, frequency and phase match and then close the breaker, and sync-check relays (25) that allow
  a close only inside the window.
- **Parameters:** type; window (voltage within about 5 %, slip within about 0.1 to 0.3 Hz, phase within about 10 to
  20°, by the machine's rating as IEEE 1547 sets them); breaker closing-time compensation; outputs (raise and lower
  contacts or analogue bias to the governor and regulator, the close command); details (optional): the window's
  settings, breaker closing time, dead-bus closing.
- **Stretch and snap:** settings stretch within range; panel instruments snap to the 96 mm and 72 mm cut-outs.
- **Presets (5):** synchroscope 96 mm, synchronising lamps (dark method), double voltmeter and frequency meter,
  automatic synchroniser, sync-check relay.
- **Options:** dead-bus closing for the first set onto a dead bar; a check-synchronising interlock in the breaker's
  closing circuit.
- **Interfaces:** `E-TERM` voltage inputs from both sides of the breaker (through `instrument_transformer`s); outputs
  wired to the breaker's closing coil and the set's governor and regulator.
- **Simulation:** compares the two phasors from the network solver; slip shows as the pointer turning; a close out of
  phase (by hand, past the relay) gives the real current and torque shock: the breaker may trip, the coupling and shaft
  take the transient torque, and the machine can slip a pole. Source: Kundur, *Power System Stability and Control*
  (McGraw-Hill, 1994).
- **Look:** a synchroscope pointer creeping toward twelve o'clock, lamps darkening together.
- **Use:** the person trims speed and voltage with the panel switches and closes at the top of the dial, or switches
  the automatic synchroniser on.
- **Vehicles:** G250, G1M, W.
- **Phase:** 5 A.

### `power_controller`: generator and power control module

- **Covers:** dedicated AC control modules with metering inputs: generating set controllers (start, stop, protection,
  engine and alternator metering), automatic mains-failure controllers, load-share and synchronising controllers for
  sets in parallel (droop, or isochronous sharing over analogue share lines or a bus), transfer switch controllers,
  power management controllers (starting and stopping sets by load, shedding load), power factor regulators for
  capacitor banks, load bank controllers, and governor speed control units. Each runs its own functions and accepts a
  player's program on top (plan, 6.4).
- **Parameters:** function; AC inputs (three-phase voltage on one or two sides, three or four CTs at 1 or 5 A); engine
  inputs (magnetic pickup, oil and temperature senders, SAE J1939 over `D-CAN`); outputs (fuel, crank, breaker open and
  close, governor and regulator bias, step relays); bus ports; display (built in, or a placed `screen`); details
  (optional): protection settings, droop, ramp rates, step timings.
- **Stretch and snap:** sizes snap to panel cut-outs; input and output counts to the module's expansion steps.
- **Presets (8):** small set controller (auto start), mains-failure controller, set controller with synchronising and
  load sharing, power management controller (several sets), transfer switch controller, power factor regulator 12
  steps, speed control unit, load bank controller.
- **Options:** event log; remote monitoring over `D-ETH`; expansion I/O.
- **Interfaces:** `E-TERM` voltage and CT inputs; `E-CONN`; `D-CAN`, `D-485`; panel cut-out `M-BOLT`.
- **Simulation:** measures only through its placed transformers and senders; sets share load by droop (each set's
  frequency falls with its load, so sets of unequal droop share unequally) or isochronously over the share lines (a
  broken share line makes the sets hunt, and one takes all the load); reverse power and the other protections trip by
  their curves; it runs its program at its tick rate as any `controller` does.
- **Look:** panel module with a graphic display and keys, terminals on the back.
- **Use:** settings entered on its keys; sets started and stopped from its buttons.
- **Vehicles:** G20, G250, G1M, W.
- **Phase:** 5 A.

### `capacitor_power`: power capacitor

- **Covers:** power factor correction capacitors (IEC 60831-1, self-healing metallised film, 1 to 50 kvar a unit at 400
  to 525 V) with discharge resistors, built into automatic banks with capacitor-duty contactors (`contactor`),
  detuning reactors (`reactor_inductive`) and a regulator (`power_controller`); and motor run and start capacitors for
  single-phase motors (run 2 to 80 µF, start 50 to 600 µF).
- **Parameters:** type; rated kvar and voltage (or µF); connection (delta or star); detuning (7 % or 14 %); details
  (optional): rated kvar at 50 Hz, rated voltage, inrush limit.
- **Stretch and snap:** ratings snap to the series; a bank grows in whole steps.
- **Presets (7):** 5 kvar 400 V unit, 25 kvar unit, 50 kvar unit, automatic bank 100 kvar in six steps, detuned 7 % step
  25 kvar, motor run 20 µF, motor start 200 µF.
- **Options:** discharge resistor; over-pressure disconnector; cabinet fan.
- **Interfaces:** `E-TERM`; `E-STUD` on large units; `M-BOLT`.
- **Simulation:** reactive power from its capacitance and voltage (Q = V²ωC), so the power factor improves upstream of
  where it is connected; switching a step without pre-charge resistors welds contactor tips; harmonics from drives
  resonate with an undetuned bank and overheat it; it loses capacitance with heat and over-voltage; a charged
  capacitor stays dangerous until its resistor drains it; a bank left switched in on a lightly loaded generator gives
  a leading power factor and over-excites the set.
- **Look:** cylindrical cans in a ventilated cabinet with step contactors and a regulator on the door.
- **Use:** steps checked with a clamp meter; capacitance measured with the `multimeter`.
- **Vehicles:** MK, W.
- **Phase:** 5 B.
