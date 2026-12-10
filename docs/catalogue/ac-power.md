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
  (insulation class H, rise class F or H).
- **Stretch and snap:** core length and diameter stretch freely and the rating follows from the electromagnetic model;
  flanges and discs snap to SAE J617 and J620; voltages to IEC 60038.
- **Presets (10):** 20 kVA 4-pole single-bearing (small set), 250 kVA 4-pole (250 kVA set), 1,250 kVA 4-pole with PMG
  (1 MW set), 2,000 kVA traction alternator (locomotive), 5 kVA 2-pole portable.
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
- **Vehicles:** G20, G250, G1M, TR.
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
- **Presets (8):** 12-way distribution board, generator output panel 400 A, 2,000 A main switchboard, site
  distribution board with sockets.
- **Options:** metering section; ATS section; door-interlocked isolators.
- **Interfaces:** `E-BUS` internal; `E-STUD` and glands for cables; sockets (`plug_socket_mains`) on the front.
- **Simulation:** busbar heating and fault forces; arc flash from bolted faults (energy into damage); each device acts
  by its own family.
- **Look:** painted cabinet with labelled doors, devices through cut-outs, single-line diagram label in our style.
- **Use:** switched and reset by hand; locked off.
- **Vehicles:** G20, G250, G1M, W.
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

- **Covers:** protection relays for generators and feeders: overcurrent and earth fault, reverse power, under and over
  voltage and frequency, synchronism check, loss of excitation, differential (device numbers per IEEE C37.2).
- **Parameters:** functions; settings (pickup, curve, time); CT and VT inputs; trip outputs.
- **Stretch and snap:** settings stretch within each function's range.
- **Presets (4):** generator protection relay, feeder overcurrent relay, synch check.
- **Options:** event recorder; bus interface.
- **Interfaces:** `E-TERM`; `instrument_transformer` inputs; trip outputs to breakers.
- **Simulation:** measures through placed transformers and trips breakers by wire; badly set relays fail to protect
  or nuisance-trip.
- **Look:** panel-mounted relay with display.
- **Use:** settings entered.
- **Vehicles:** G1M, W.
- **Phase:** 5 B.

### `instrument_transformer`: current and voltage transformer

- **Covers:** current transformers (IEC 61869-2; ring and bar types, 50/5 A to 5,000/5 A, accuracy and protection
  classes) and voltage transformers for metering and protection.
- **Parameters:** type; ratio; class; burden; aperture.
- **Stretch and snap:** ratio snaps to the series; aperture to the conductor.
- **Presets (8):** 400/5 A ring, 2,000/5 A bar, 1,600/1 A protection, 11 kV/110 V VT.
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
- **Vehicles:** G20, G250, G1M, W.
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
- **Vehicles:** G20, G250, G1M, W.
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
- **Vehicles:** G1M, W.
- **Phase:** 7 B.
