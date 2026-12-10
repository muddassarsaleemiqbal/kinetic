# Electrical distribution: protection, switching and earth

Fuses, breakers, relays, contactors, isolators, busbars, earth and enclosures. Protection trips by its real curve,
never at a round number nobody set (the fidelity contract). These families serve vehicles and installations alike;
assemblies built from them (switchboards, distribution boards) are in `ac-power.md`.

Control panels are built from these real devices and wired in the builder (plan, 23.1). Motor starters are
sub-assemblies, never parts: a direct-on-line starter is a `contactor`, a `motor_protection` device, start and stop
`push_button`s and an `electrical_enclosure`; a star-delta starter is three contactors with a mechanical interlock, a
star-delta timer (`relay`) and an overload; soft starters and drives are `soft_starter` and `vfd`
(`power-electronics.md`).

### `fuse`: fuse

- **Covers:** blade fuses (ISO 8820-3: micro, low-profile mini, mini, regular, maxi; 1 to 120 A), cartridge fuses,
  bolt-in strip fuses (40 to 500 A), high-voltage vehicle fuses (to 1,000 V DC), industrial fuse links (IEC 60269:
  gG and aM, cylindrical 10 × 38 to 22 × 58, blade sizes 000 to 3 up to 1,250 A), photovoltaic fuses (gPV to IEC
  60269-6, 10 × 38 mm, 1,000 to 1,500 V DC) and battery fuses (terminal-mounted and high-breaking-capacity DC fuses
  for lithium banks).
- **Parameters:** type; rated current; voltage; breaking capacity; time-current characteristic; details (optional):
  rated current and voltage, breaking capacity, pre-arcing and total I²t.
- **Stretch and snap:** rated currents snap to the standard series; colour follows the ISO 8820-3 code for blades.
- **Presets (51):** blade 5 to 40 A in mini and regular, maxi 40 to 80 A, strip 100 to 300 A, HV 30 A and 400 A, gG NH
  00 63 to 160 A, gG NH 2 400 A, gPV 15 A 1,000 V DC, battery terminal fuse 100 A, high-breaking-capacity battery fuse
  300 A.
- **Options:** fuse holder (inline, panel, bolt-on).
- **Interfaces:** `E-BLADE` in a `distribution_box`; `E-STUD`; fuse bases.
- **Simulation:** element heating by I²t with its melting curve; opens and stays open until replaced; the gap may arc
  at DC; nuisance blowing from undersizing.
- **Look:** coloured blade with visible element (broken when blown), rating moulded on top.
- **Use:** pulled with a fuse puller and replaced; checked with a meter. A plug-in fuse is placed in its holder's socket
  in the builder like a **service insert** (README) and carried as a spare.
- **Vehicles:** every vehicle, MK, W.
- **Phase:** 2 A.

### `breaker`: circuit breaker

- **Covers:** miniature circuit breakers (IEC 60898-1, curves B, C and D, 0.5 to 125 A, 1 to 4 poles), moulded-case
  breakers (IEC 60947-2, 16 to 1,600 A) with thermal-magnetic or electronic trip units, air circuit breakers (630 to
  6,300 A) with motor operators, residual-current devices and combined RCBOs (IEC 61008, IEC 61009; 30 mA to 1 A; types
  AC, A, F, B), DC breakers for battery and photovoltaic circuits (IEC 60898-2 and IEC 60947-2, polarised and
  non-polarised, to 1,000 V DC), and vehicle thermal breakers (SAE J553 types I, II, III).
- **Parameters:** type; rated current; poles; curve or trip settings (long time, short time, instantaneous, earth
  fault); breaking capacity; residual sensitivity and type; accessories (shunt trip, undervoltage release, auxiliary
  contacts, motor operator); details (optional): rated current, curve, breaking capacity (Icn or Icu), residual
  sensitivity and type, DC voltage rating.
- **Stretch and snap:** ratings snap to the series; settings stretch within the trip unit's ranges; the frame size
  follows the rating.
- **Presets (44):** MCB 6 to 63 A in B, C and D curves, RCD 40 A and 63 A 30 mA type A, RCBO 16 A 30 mA type A, MCCB
  160, 400 and 630 A, ACB 2,000 A with motor operator, vehicle breaker 30 A, DC breaker 63 A 250 V (battery), PV string
  breaker 16 A 1,000 V DC, battery breaker 200 A 48 V.
- **Options:** padlock; door handle.
- **Interfaces:** `E-TERM` or `E-BUS`; DIN rail (`din_terminal`) or chassis mounting; `E-CONN` for accessories.
- **Simulation:** thermal and magnetic (or electronic) trip curves with real tolerances; residual current detection;
  breaking current limits (a fault above the breaking capacity damages it); the handle falls to tripped and must be
  reset by hand; contacts wear with switching under load and arc (17.6a).
- **Look:** handle positions visible (on, off, tripped), rating labels in our typeface, test button on RCDs.
- **Use:** reset or switched by the person's hand; tested with its test button.
- **Vehicles:** G20, G250, G1M, CR (24 V), TR, MK, W.
- **Phase:** 2 B.

### `relay`: relay

- **Covers:** vehicle plug-in relays (ISO 7588-1 micro and mini, 20 to 70 A, make, changeover and dual-make), PCB relays
  in controllers, interface relays on DIN rails, multi-function timer relays (on-delay, off-delay, interval, flasher,
  star-delta), and monitoring relays (phase sequence and loss, under- and over-voltage, current, liquid level).
- **Parameters:** contact form; contact rating; coil voltage (12, 24 V DC, 230 V AC); suppression (diode, resistor);
  footprint.
- **Stretch and snap:** snaps to the series.
- **Presets (13):** mini 40 A make, mini changeover, micro 20 A, high-current 70 A, DIN interface relay 24 V, time
  relay, multi-function timer, star-delta timer, phase monitoring relay.
- **Options:** latching; sealed.
- **Interfaces:** `E-BLADE` in a `distribution_box` socket; DIN rail.
- **Simulation:** coil current and pull-in and drop-out voltages (a weak battery leaves it chattering); contact
  resistance, welding and wear; coil back-EMF without suppression disturbs controllers.
- **Look:** cube with pin diagram printed, click heard and the armature moving in cutaway.
- **Use:** swapped to test; heard clicking.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

### `contactor`: contactor

- **Covers:** DC contactors for 12 to 48 V systems (100 to 600 A, starter and battery switching), sealed high-voltage
  contactors (400 to 1,000 V DC, 50 to 600 A) with pre-charge, AC contactors (IEC 60947-4-1, AC-3, 9 to 800 A) with
  auxiliary contacts.
- **Parameters:** type; rated current and utilisation category; coil voltage; auxiliary contacts; economiser.
- **Stretch and snap:** snaps to the series.
- **Presets (15):** DC 200 A 12 V, HV main contactor 250 A, HV pre-charge set, AC 9 to 800 A in steps, load bank step
  contactor 63 A, capacitor-duty contactor with pre-charge resistors.
- **Options:** mechanical interlock pairs (for changeovers and star-delta).
- **Interfaces:** `E-STUD` main terminals; `E-BLADE` or `E-TERM` coil and auxiliaries.
- **Simulation:** coil pull-in; contact arcing (worse at DC), welding on high inrush (a welded HV contactor is a real
  failure the management system must detect); contact wear by switching category.
- **Look:** block with large studs, coil terminals, auxiliary blocks.
- **Use:** commanded by a controller or a switch.
- **Vehicles:** SUV, G20, G250, G1M, TR, MK, W.
- **Phase:** 2 B.

### `motor_protection`: motor protection

- **Covers:** protection for motors: thermal overload relays (bimetal and electronic, IEC 60947-4-1 trip classes 10,
  20 and 30, 0.1 to 630 A) fitted under contactors; motor protection circuit breakers (manual motor starters, 0.1 to
  100 A, with an adjustable thermal and a fixed magnetic trip); electronic motor protection relays (thermal image 49,
  phase loss and unbalance 46, stall and locked rotor, earth fault, underload 37, PTC thermistor input); thermistor
  relays.
- **Parameters:** type; current setting band; trip class; magnetic trip; thermistor input; reset (hand or automatic);
  details (optional): the motor's full-load current from its rating plate, trip class, locked-rotor time.
- **Stretch and snap:** each device covers a current band (for example 6 to 10 A) set by its dial; bands snap to the
  series.
- **Presets (10):** small overload 0.63 to 1 A, overload 6 to 10 A, large overload 23 to 32 A, electronic overload 25
  to 100 A, small motor breaker 1.6 to 2.5 A, motor breaker 9 to 14 A, motor breaker 20 to 25 A, motor breaker 70 to
  100 A, motor protection relay with thermistor input, thermistor relay.
- **Options:** auxiliary contacts; remote reset; door-coupled handle.
- **Interfaces:** `E-TERM`; plugs straight under a `contactor` or clips on a `din_terminal` rail.
- **Simulation:** a thermal image of the motor that trips on overload within its class's time, on a lost phase (a
  single-phasing motor overheats, and a relay without phase-loss sensitivity trips late) and on a stall; set above the
  motor's current it protects nothing; it resets only after cooling.
- **Look:** a current dial, trip flag, test and reset buttons.
- **Use:** the dial set to the motor's rating-plate current; reset by hand after a trip.
- **Vehicles:** G1M (fans), CP, MK, W.
- **Phase:** 2 B.

### `switch_power`: isolator and power switch

- **Covers:** battery isolators (master switches, 100 to 1,000 A), rotary isolators and switch-disconnectors (IEC
  60947-3, 16 to 3,150 A), DC isolators for photovoltaic strings and battery banks (IEC 60947-3 DC utilisation
  categories, to 1,000 V DC), manual changeover switches (mains or generator), fused switches, emergency isolators and
  local isolators beside machines.
- **Parameters:** type; rating; poles; operator (key, rotary handle, door interlocked, remote motor).
- **Stretch and snap:** snaps to the series.
- **Presets (12):** battery isolator 300 A, 2-pole 24 V isolator, rotary 63 A 4-pole, changeover 125 A, switch-
  disconnector 1,250 A, PV DC isolator 32 A 1,000 V, local isolator 20 A (beside a machine).
- **Options:** padlock; auxiliary contact.
- **Interfaces:** `E-STUD` or `E-BUS`; panel mounting.
- **Simulation:** opens circuits by hand; switching under fault load damages it if beyond its making capacity.
- **Look:** red removable key (battery isolator), rotary handle with on and off marks.
- **Use:** turned by the person's hand; locked off for work.
- **Vehicles:** HE, LA, BT, CR, EX, G20, G250, G1M, TR, MK, W.
- **Phase:** 2 B.

### `busbar_strap`: busbar and strap

- **Covers:** rigid copper and aluminium busbars (insulated and bare), flexible laminated and braided straps, earth
  straps, battery interconnects, comb busbars for breaker rows.
- **Parameters:** cross-section (width × thickness); length and bends; holes; plating; insulation sleeve.
- **Stretch and snap:** length and bends stretch freely; cross-sections snap to bar stock; holes keep their size and
  edge distance.
- **Presets (16):** 30 × 5 mm Cu, 60 × 10 mm Cu, 100 × 10 mm Cu, braided earth strap 25 and 50 mm², battery link
  70 mm², comb busbar 12-way.
- **Options:** heat-shrink; supports.
- **Interfaces:** `E-BUS` bolted joints; `E-STUD`.
- **Simulation:** resistance and heating; electromagnetic forces in short circuits; a loose joint heats and discolours.
- **Look:** tinned copper, bend radii, discolouration from heat.
- **Use:** bolted and torqued.
- **Vehicles:** every vehicle (earth straps), G250, G1M, W.
- **Phase:** 2 A.

### `earthing`: earth point

- **Covers:** chassis earth studs (welded M6 to M10), earth bars, equipotential bonding bars, earth electrodes (copper-
  bonded rods 14 to 20 mm × 1.2 to 2.4 m, plates, tapes), earth clamps, lightning down conductors.
- **Parameters:** type; size; for electrodes, depth and soil (from the terrain model).
- **Stretch and snap:** electrode length snaps to rod lengths that couple together; studs snap to thread sizes.
- **Presets (8):** M8 earth stud, earth bar 10-way, 1.2 m rod, coupled 2.4 m rod, earth clamp.
- **Options:** inspection pit.
- **Interfaces:** `E-STUD`; `E-EARTH` to the frame or the ground.
- **Simulation:** chassis and earth as real conductors (17.6a): bad earth faults, ground loops; an electrode's
  resistance to ground from soil resistivity and moisture (dry summer earth is worse), so a set without a good earth
  rod leaves a fault dangerous.
- **Look:** green and yellow conductors, star washers on studs, rod with clamp.
- **Use:** driven into the ground with a hammer; resistance measured.
- **Vehicles:** every vehicle, G20, G250, G1M, W.
- **Phase:** 2 A.

### `din_terminal`: DIN rail and terminal block

- **Covers:** TS35 rails (EN 60715), screw and spring terminal blocks (IEC 60947-7-1, 0.2 to 240 mm²), fused terminals,
  earth terminals, end stops and markers.
- **Parameters:** rail length; terminal sizes and count; markers.
- **Stretch and snap:** rail length stretches freely; terminals sit at their real widths.
- **Presets (8):** rail, 2.5 mm² feed-through, 16 mm², 35 mm², earth terminal, fused terminal.
- **Options:** jumpers; test disconnects.
- **Interfaces:** `E-TERM` for conductors; rail clip for devices.
- **Simulation:** terminal contact resistance; loose screws heat.
- **Look:** grey and blue and green-yellow blocks with printed markers.
- **Use:** wired with a screwdriver.
- **Vehicles:** G20, G250, G1M, CR, TR, W.
- **Phase:** 2 B.

### `distribution_box`: fuse and relay box

- **Covers:** vehicle power distribution boxes: moulded housings with fuse and relay sockets, internal busbars and
  connectors, legend inside the lid; small equipment fuse panels; under-bonnet and cab boxes.
- **Parameters:** slot layout (counts of each fuse and relay type); busbar feeds; connectors; sealing; shape.
- **Stretch and snap:** the housing grows with its slot layout at real pitches; outline free around them.
- **Presets (6):** under-bonnet 40-slot box, cab 30-slot box, 12-way blade panel, 24 V truck box.
- **Options:** printed legend; spare fuse holders.
- **Interfaces:** `E-STUD` battery feed; `connector` outputs; sockets for `fuse` and `relay`.
- **Simulation:** busbar resistance; water ingress when the lid is missing.
- **Look:** black box with legend in our icon set inside the lid.
- **Use:** opened by its clips; fuses pulled.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, CR, EX, G20, G250, G1M, TR.
- **Phase:** 2 A.

### `electrical_enclosure`: electrical enclosure

- **Covers:** wall-mounted and floor-standing enclosures (IEC 62208), junction boxes, control panel boxes, sealed
  vehicle boxes, battery boxes and photovoltaic combiner boxes; IP20 to IP67 (IEC 60529) and impact classes IK07 to IK10
  (IEC 62262).
- **Parameters:** dimensions; material (painted steel, stainless, polycarbonate, aluminium); IP rating; door and window;
  mounting plate; gland plate; ventilation.
- **Stretch and snap:** dimensions stretch freely; fold flanges and hinge pitches stay real; gland holes snap to M20 to
  M63.
- **Presets (12):** junction box 150 × 150, control box 400 × 300 × 200, floor cabinet 800 × 2,000 × 600, battery box,
  outdoor box IP66, PV combiner box (fuse holders, surge protector and isolator inside, placed as their own modules).
- **Options:** filter fan; heater; lock.
- **Interfaces:** `M-BOLT`; `route_support` glands.
- **Simulation:** internal temperature from losses and ventilation; condensation without a heater; water ingress per IP
  rating.
- **Look:** folded steel with gasket, hinges, our labels.
- **Use:** opened with a key.
- **Vehicles:** G20, G250, G1M, CR, TR, MK, W.
- **Phase:** 2 B.

### `slip_ring`: slip ring

- **Covers:** electrical slip rings for rotating joints: crane superstructures, reels, rotating cameras; 2 to 48 rings,
  2 to 400 A.
- **Parameters:** ring count and current per ring; signal rings; bore (through-bore around a rotary union).
- **Stretch and snap:** ring count whole; ring size by current.
- **Presets (4):** crane 24-ring with 2 × 100 A, reel slip ring, signal slip ring.
- **Options:** combined with a rotary hydraulic union.
- **Interfaces:** `E-CONN` and `E-STUD` on each side.
- **Simulation:** brush resistance and wear; dirt causes intermittent signals.
- **Look:** rings and brushes in cutaway.
- **Use:** brushes replaced.
- **Vehicles:** CR, EX.
- **Phase:** 5 A.
