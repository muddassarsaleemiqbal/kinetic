# Fluids plumbing

The conductors and fittings that carry every fluid (hydraulic oil, brake fluid, fuel, coolant, oil, water, air,
refrigerant, exhaust and intake gas), and the general pumps, valves and filters that are not hydraulic power
components. Hoses and pipes follow the design language (plan, 18.4a): real outside diameters for their size and
pressure class, crimped or clamped ends, bend radius, no twist, sleeves where they rub, rigid pipes bent as a bender
bends them.

### `hose`: hose

- **Covers:** every flexible hose class (`connections.md`, 4.4): hydraulic (SAE J517, EN 853, EN 856, EN 857, ISO
  18752), brake (SAE J1401), air brake (SAE J1402), fuel (SAE J30), coolant and heater (SAE J20), charge air and intake
  (silicone, fabric-reinforced), refrigerant (SAE J2064), compressed air (ISO 2398 rubber and hybrid polymer hose for
  tools and site compressors), vacuum, washer, water, fire (layflat) and suction hoses;
  bores 3 to 150 mm.
- **Parameters:** class; nominal size (DN or dash size); route (a spline with minimum bend radius); ends (crimped
  fittings to `F-FIT` forms, spigot with clamp, quick coupling); cover and sleeve; colour.
- **Stretch and snap:** route and length are free; size and class snap to their standards; the outside diameter, braid
  or spiral layers and bend radius follow the class and never scale; crimped ends keep their real length.
- **Presets (63):** 2SN DN 6 to DN 25, 4SH DN 19 to DN 32, R13 DN 25, brake hose 3.2 mm, coolant 16 to 63 mm, fuel 8 mm,
  silicone charge-air 63 to 76 mm, air brake 1/2 in, workshop air hose 10 mm, site air hose 19 mm (3/4 in), site air
  hose 25 mm (1 in), refrigerant suction and discharge, fire hose 45 and 70 mm.
- **Options:** spiral guard, fire sleeve, abrasion sleeve (with `harness_covering`); reusable ends.
- **Interfaces:** offers its two ends in the chosen forms (`F-FIT`, `F-SPIGOT`, `F-QC`, `F-BRAKE`, `F-AIR`); accepts
  `route_support` clamps along its route.
- **Simulation:** fluid flow with pressure drop by length, bore and fittings; compliance (hoses swell and soften brake
  pedals and hydraulic response); bursts at its burst pressure, ages with heat and ozone (cracks), weeps at a worn
  crimp, chafes where it rubs; a stiffening under pressure is visible (plan, 14.3); flow particles in the flow view.
- **Look:** cover with our layline print (class, size, pressure), crimped ferrules, clamps, smooth curves with no
  twist.
- **Use:** auto-routed between two ports; made up with a crimper; replaced when weeping.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `tube`: rigid and semi-rigid tube

- **Covers:** hydraulic seamless precision steel tube (EN 10305-4, 6 to 42 mm OD), stainless tube, brake pipe (ISO 4038:
  4.75 mm and 6 mm, steel and copper-nickel), fuel and vapour lines (steel, polyamide to SAE J2260), air brake tube
  (polyamide to SAE J844, 4 to 16 mm), copper and aluminium refrigerant and coolant tubes, aviation tubing (5052 and
  6061 aluminium, stainless), and compressed-air pipe for workshops (aluminium 20 to 63 mm with push-on fittings,
  galvanised steel, copper and polyamide).
- **Parameters:** material; outside diameter and wall; route (straight runs and bends at the bender's radius, at least
  2 to 3 D for steel, laid in minimum-radius curves for polyamide); ends (flares, ferrules, beads, push-in); coating.
- **Stretch and snap:** route is free but drawn as a bender bends it, with straight lengths between bends; diameters and
  walls snap to the tube series; flares and nuts keep their real sizes.
- **Presets (42):** brake pipe 4.75 mm, hydraulic 12 × 1.5, 16 × 2, 25 × 3, 38 × 4, polyamide 8 × 1 and 12 × 1.5, fuel
  steel 8 mm, coolant 25 mm aluminium, refrigerant 8 and 16 mm, workshop air pipe 20 mm and 25 mm aluminium.
- **Options:** clip strip; protective coil spring.
- **Interfaces:** offers its ends in `F-FIT`, `F-BRAKE`, `F-AIR` or `F-SPIGOT` forms; accepts `route_support` clamps
  (DIN 3015 for hydraulic tube).
- **Simulation:** flow and pressure drop; burst and fatigue at bends and fittings under pressure pulses; vibration
  cracking when unclamped; corrosion of steel brake pipe (a real failure on old vehicles).
- **Look:** bends with true radii, flare nuts, coatings, clips at real spacing.
- **Use:** bent and flared with tools; replaced when corroded.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `fitting`: fitting and fluid adapter

- **Covers:** straight, elbow, tee, cross, bulkhead and swivel fittings, banjo bolts, adapters between port and tube
  forms (ISO 6149, ISO 1179, SAE J1926, ISO 8434-1/-2/-3/-6), flange adapters (ISO 6162), reducers, plugs and caps,
  test points.
- **Parameters:** form on each end; sizes; shape; material (zinc-nickel plated steel, stainless, brass); pressure
  rating.
- **Stretch and snap:** every end snaps to its standard; there are no free sizes.
- **Presets (80):** the common adapters and elbows for each standard in sizes 1/8 to 2 in and 6 to 42 mm.
- **Options:** orientation (adjustable elbows locked by a nut).
- **Interfaces:** offers and accepts the forms it joins; this is the family the builder offers when two fluid ports
  refuse each other.
- **Simulation:** pressure drop by shape (elbows add loss); leaks when under-torqued or with a damaged seal; cracks
  when over-torqued.
- **Look:** hex flats, O-rings visible at the faces, plating colour.
- **Use:** tightened with a spanner across its flats.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `filter`: liquid filter

- **Covers:** spin-on and cartridge filters for every liquid: engine oil, fuel (with water separator), hydraulic
  pressure, return and suction filters (β ratios per ISO 16889, cleanliness targets per ISO 4406), coolant, gearbox and
  urea filters; inline fuel filters; aircraft fuel strainers.
- **Parameters:** role; element rating (μm and β); flow; bypass valve setting; head or housing (port standard); water
  bowl and drain; clogging indicator.
- **Stretch and snap:** element and housing sizes snap to their series; heads snap to the port standard.
- **Presets (20):** car spin-on oil filter, heavy-duty oil filter pair, fuel filter and water separator, hydraulic
  return 10 μm, pressure filter, aircraft fuel strainer.
- **Options:**
  - fuel heater (with `starting_aid`); differential pressure switch; water-in-fuel sensor (with `sensor_level`);
  - **service insert, the element** (chosen here, swapped on foot): grade (nominal μm and the β ratio per ISO 16889;
    a finer element keeps the fluid cleaner per ISO 4406 and slows wear downstream, but loads faster and opens its
    bypass sooner), media (cellulose, synthetic glass fibre with more capacity, water-coalescing media for diesel), and
    capacity (standard or extended interval). A common-rail diesel needs a fine fuel element (about 4 μm) with a water
    stage; a coarse one passes grit that erodes the injectors.
- **Interfaces:** accepts flow at `F-PORT` inlet and outlet; offers a **service insert**: the element, an item that is
  bought, held and swapped, and chosen on the filter's card in the builder (README, "Service inserts").
- **Simulation:** pressure drop rising as it captures contamination; bypass opens when blocked (dirty fluid flows on
  and wears what is downstream); water separators fill and must be drained.
- **Look:** canister with our label and arrow, drain valve, a clogging indicator turning red.
- **Use:** element changed with a strap wrench; water drained.
- **Vehicles:** every vehicle with an engine or hydraulics.
- **Phase:** 2 A.

### `pump_liquid`: liquid pump

- **Covers:** pumps that move liquids without being hydraulic power components: engine water pumps (belt and gear
  driven, electric 12/24 V auxiliary pumps), fuel lift pumps (electric in-tank modules at 3 to 6 bar, mechanical),
  DEF supply modules (pump, pressure sensor, filter and heater in one unit, to about 9 bar),
  transfer pumps, pre-lube pumps, washer pumps, bilge pumps, raw-water impeller pumps, fire pumps (centrifugal, 1,000 to
  4,000 L/min at 10 bar), and sprayer pumps (PTO-driven piston-diaphragm pumps, 100 to 300 L/min at up to 20 bar, and
  centrifugal pumps).
- **Parameters:** type (centrifugal, roller vane, gear, flexible impeller, diaphragm); flow and head; drive (belt,
  gear, shaft, electric motor with its rating); ports.
- **Stretch and snap:** impeller diameter and width stretch within the type and the curve follows the affinity laws;
  ports snap to their standards.
- **Presets (19):** I6 belt water pump (Pickup), V8 belt water pump, electric coolant pump 50 W, in-tank diesel lift
  module 4 bar (Pickup), DEF supply module 9 bar (Pickup), 24 V transfer
  pump, 24 V pre-lube pump 0.75 kW, washer pump, bilge pump 2,000 L/h, raw-water impeller pump, portable fire pump,
  sprayer diaphragm pump 200 L/min on a 540 rpm PTO, sprayer centrifugal pump.
- **Options:** speed control (PWM).
- **Interfaces:** accepts a drive (`M-BELT`, `M-GEAR`, `M-FLANGE`) or power (`E-CONN`); offers `F-SPIGOT` or `F-PORT`
  ports.
- **Simulation:** pump curve with speed, cavitation when hot coolant boils at the inlet, dry running (impellers burn),
  seal leakage (the weep hole drips), bearing wear.
- **Look:** cast housing with weep hole, pulley or motor.
- **Use:** replaced when it weeps.
- **Vehicles:** every vehicle with an engine, BT (bilge, raw water), W.
- **Phase:** 2 A.

### `valve_line`: line valve

- **Covers:** valves in liquid and gas lines that are not hydraulic power valves: ball valves (manual and motorised),
  butterfly and gate valves, check valves, fuel shut-off solenoids, fuel pressure regulators, aircraft fuel selectors,
  heater valves, drain cocks, seacocks (with `through_hull`), safety and pressure-relief valves for receivers;
  exhaust gas recirculation valves (poppet or flap, electric actuator with position feedback, coolant-cooled); tank
  bottom outlet valves (an internal foot valve with an external ball or butterfly valve and a cap, for tank wagons and
  road tankers).
- **Parameters:** type; size; pressure; actuation (lever, motor, solenoid, thermostatic); ports.
- **Stretch and snap:** snaps to the port standard; bodies follow size.
- **Presets (16):** 1/2 in ball valve, motorised 1 in, fuel shut-off solenoid 12 V, fuel pressure regulator 3.5 bar,
  EGR valve 12 V (Pickup), tank wagon bottom outlet DN 100,
  aircraft fuel selector (left, right, both, off), heater valve, drain cock, relief valve 12.5 bar.
- **Options:** position switch.
- **Interfaces:** `F-PORT`, `F-SPIGOT` or flanges; `E-CONN`.
- **Simulation:** flow through its opening; seizing when left unused; leaks past worn seats; an EGR valve cokes with
  soot and sticks part-open (rough idle, smoke) until cleaned.
- **Look:** lever and body; position visible.
- **Use:** turned by the person's hand.
- **Vehicles:** every vehicle.
- **Phase:** 2 B.

### `filler_neck`: filler neck

- **Covers:** filler necks and caps: fuel (ISO 9158 and ISO 9159 nozzle sizes with misfuel guards), urea (ISO 22241),
  aviation gravity fillers with bonding points, oil and coolant fillers, water fillers; capless fillers; fuel flaps are
  `closure_panel`.
- **Parameters:** standard; route from the body opening to the tank (a tube spline); cap (screw, bayonet, locking,
  capless); vent line.
- **Stretch and snap:** route free; the mouth snaps to its standard.
- **Presets (8):** petrol neck, diesel neck, urea neck, aviation filler, locking diesel cap.
- **Options:** strainer; lock.
- **Interfaces:** offers `F-FILL` mouth; accepts the tank's inlet (`F-SPIGOT`).
- **Simulation:** admits only its nozzle; vents air while filling (blow-back if the vent is blocked); spills when
  overfilled.
- **Look:** cap with fuel-type icon in our set, tethered.
- **Use:** opened and filled by the person with a nozzle or can.
- **Vehicles:** every vehicle with a tank.
- **Phase:** 2 A.

### `coupling_fluid`: fluid coupling for transfer

- **Covers:** disconnectable couplings for non-hydraulic fluids: fuel quick connectors (SAE J2044), coolant quick
  connectors, dry-break transfer couplings, cam-and-groove couplings (EN 14420-7), fire hose couplings (symmetrical claw
  type),
  garden and workshop air couplings.
- **Parameters:** system; size; gender.
- **Stretch and snap:** snaps to the system.
- **Presets (10):** fuel quick connector 8 and 10 mm, dry-break 3 in, cam-and-groove 2 in, fire coupling 52 and 75 mm,
  workshop air coupling.
- **Options:** dust caps.
- **Interfaces:** mates only with its counterpart (`F-QC`).
- **Simulation:** connects and seals; spills on disconnection except dry-break types.
- **Look:** standard shapes and colours.
- **Use:** connected by the person's hands.
- **Vehicles:** PU, SUV (fuel lines), G1M (fuel transfer), TR (tank wagon), W.
- **Phase:** 5 B.

### `duct`: air duct

- **Covers:** ducts for air and gas at low pressure: intake ducting and resonators, charge-air pipes, HVAC ducts and
  outlets' feeds, engine cooling air ducts, flexible ducting, enclosure ventilation ducts, building ductwork.
- **Parameters:** route (spline); section (round, oval, rectangular, any drawn section); material (PP, rubber,
  silicone, aluminium, galvanised spiral duct); wall; resonator volumes; joints.
- **Stretch and snap:** route and section stretch freely; wall and joints stay real; round sizes snap to hose sizes at
  their ends.
- **Presets (10):** intake duct 76 mm with resonator, charge-air pipe 63 mm, HVAC floor duct, flexible 100 mm duct,
  enclosure air duct.
- **Options:** insulation; drain.
- **Interfaces:** offers `F-GAS` or `F-SPIGOT` ends; accepts clips.
- **Simulation:** pressure drop and acoustic resonance (intake sound); collapse under suction for weak flexible ducts;
  water and snow drawn in from low intakes.
- **Look:** moulded ribs and clamps.
- **Use:** removed by unclipping.
- **Vehicles:** every vehicle with an engine or HVAC.
- **Phase:** 2 A.
