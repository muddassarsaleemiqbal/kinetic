# Engines and their systems

There is **one** piston engine family, from a 0.05 L single to a 65 L V16, and one gas turbine family. An engine is
never a fixed size: the player dials in cylinders, layout, bore, stroke and the rest, and the block, heads, crank and
every bolt are generated at their real proportions. The first game had 16 fixed engines (`engine_v8`, `engine_crane`,
`engine_excavator`, `engine_diesel_genset_200`...). Here they are all presets of `engine_piston`.

**Modules (plan, 18.1a).** `engine_piston` is the engine's core: block, heads, crank, rods, pistons, camshafts and
valvetrain, timing drive, sump, covers and the internal oil pump. These are simulated inside the family and opened in
the workshop's overhaul view with their own wear, never placed by hand. Everything a mechanic unbolts and swaps as a
unit is its own module, joined to the core through standard interfaces:
- intake: `air_filter`, `duct`, `intake_manifold`, `throttle_body` or `carburettor`;
- boost: `turbocharger`, `supercharger`, `heat_exchanger_finned` as a charge-air cooler;
- fuel and ignition: `injection_pump`, `fuel_injectors`, `ignition`, `pump_liquid` (lift pump), `filter` (with the
  water separator on a diesel), `starting_aid` (glow plugs, fuel heater);
- exhaust: `exhaust_manifold`, `exhaust_pipe`, `silencer`, `aftertreatment` (with its DEF `tank_liquid`, supply
  `pump_liquid` and heated `hose` on a diesel);
- exhaust gas recirculation: `valve_line` (the EGR valve), `heat_exchanger_liquid` (the EGR cooler), `tube`;
- cooling: `pump_liquid` (water pump), `thermostat`, `heat_exchanger_finned` (radiator), `fan`;
- lubrication: `filter` (oil), `heat_exchanger_liquid` (oil cooler);
- drive and starting: `flywheel`, `belt_drive`, `alternator_vehicle`, `starter_motor`, `starting_aid`, and pumps or
  compressors on the drive pads;
- control: `controller` and its sensors.

An engine without an air filter breathes unfiltered air and wears. With no fuel line, no starter or no coolant, it does
not run, or it overheats. A ready "engine pack" sub-assembly (README) gets a player going fast.

## Engines

### `engine_piston`: piston engine

- **Covers:** four-stroke and two-stroke, spark and compression ignition; 1 to 16 cylinders, inline, V, flat (boxer)
  and radial; 0.05 to 65 L. This spans a garden-machine single, car and sports engines (up to about 9,000 rpm), aero
  flat-fours, truck and machine diesels, and 1,500 rpm generator V12s and V16s (the plan's 38.8 L V12 included).
- **Parameters:**
  - layout; cylinder count; bank angle (V: 45° to 120°; flat 180°; radial 5, 7 or 9 cylinders per row);
  - bore 40 to 200 mm; stroke 40 to 230 mm; compression ratio 7:1 to 23:1; cycle; ignition;
  - valvetrain: pushrod, single or double overhead cam; 2 to 4 valves per cylinder; variable cam timing;
  - fuel: petrol of a stated octane, diesel to EN 590, LPG, natural gas, aviation petrol, ethanol blends;
  - cooling: liquid or air (finned cylinders);
  - block and head materials: grey iron, compacted graphite iron, aluminium with liners;
  - crank: forged or cast, counterweights, firing order generated for even firing where the layout allows;
  - lubrication: wet or dry sump, sump depth and capacity;
  - flywheel housing to SAE J617 (the flywheel itself is the `flywheel` module); rated and governed speeds;
  - drive pads: gear-driven take-offs for pumps and compressors (SAE J744), with count and positions;
  - accessory drive: front pulley, belt or gear.
- **Stretch and snap:**
  - Bore and stroke stretch freely in 0.1 mm steps; cylinders and valves are whole numbers.
  - The block's length and height follow the bore spacing (about 1.15 to 1.3 times the bore) and the deck height
    from stroke, rod length and piston height; they are never scaled.
  - Head bolts (M10 to M24 by bore), walls (cast to 3.5 to 6 mm), fins and ribs keep their real size and pitch.
  - Real limits are enforced and shown: bore 40 to 200 mm; stroke-to-bore ratio 0.7 to 1.4; mean piston speed at
    rated speed up to about 25 m/s for sports engines and 8 to 12 m/s for large diesels; brake mean effective
    pressure up to about 13 bar unboosted petrol, 25 bar boosted petrol, 30 bar boosted diesel. A 2 cm V12 is refused
    with the bore limit named.
- **Presets (25):**
  - 3.0 L inline-six turbodiesel, 84 × 90 mm, 16:1, common rail 2,500 bar, variable-geometry turbo, cooled EGR, 205
    kW at 3,750 rpm and 600 N·m from 1,500 to 2,750 rpm (BMEP 25.2 bar, mean piston speed 12.6 m/s at 4,200 rpm)
    (Pickup);
  - 5.3 L 90° V8 petrol, port injected (petrol trucks and the Pickup's petrol swap);
  - 2.5 L inline-four petrol, high compression, for hybrids (SUV);
  - 4.0 L 90° V8 twin-turbo petrol, flat-plane crank, turbos in the vee, dry sump, 450 kW at 6,750 rpm and 750 N·m
    (BMEP 23.6 bar, 20.6 m/s at 7,200 rpm), set low and behind the front axle (sports car);
  - 5.2 L air-cooled flat-four aviation petrol (light aircraft; derated in the helicopter);
  - 1.6 L three-cylinder diesel at 1,500 rpm (20 kVA set);
  - 11.1 L inline-six turbodiesel at 1,500 rpm (250 kVA set);
  - 38.8 L 60° V12 twin-turbo diesel at 1,500 rpm (1 MW set);
  - 12.8 L inline-six turbodiesel, 400 kW at 1,800 rpm, with pump and compressor drive pads (crane);
  - 6.7 L inline-six turbodiesel, 125 kW at 2,000 rpm (excavator);
  - 2.0 L inline-four petrol, marine (boat);
  - about 60 L V16 diesel at 1,800 rpm, about 2 MW (locomotive).
- **Options:** exhaust gas recirculation passages and ports (the valve and the cooler are their own modules); swirl
  ports; balance shafts; cylinder deactivation; torsional damper;
  dual-mass flywheel; compression-release engine brake; dry sump; marine heat exchanger cooling and wet exhaust.
- **Interfaces:**
  - `M-FLANGE` SAE J617 housing and SAE J620 flywheel at the rear; `M-FLANGE` drive pads (SAE J744);
  - front crank nose `M-KEY` or `M-SPLINE` for pulleys and dampers; `M-MOUNT` feet;
  - `F-GAS` intake and exhaust flanges per head; `F-SPIGOT` or `F-PORT` coolant, oil and fuel ports;
  - `E-CONN` sensors (crank, cam, knock, temperatures, pressures) and actuators.
- **Simulation:**
  - the per-cylinder cycle at crank angle (plan, 5.5 and 17.6a): combustion with ignition delay, knock with octane
    and timing, heat loss scaling with bore, friction and pumping losses;
  - the inertia of crank, rods and pistons, and torsional vibration;
  - oil pressure and bearing films in the lubrication network, with oil ageing and contamination;
  - heat rejection into the coolant network; cold start from viscosity and compression temperature.
  - Failure modes: spun bearings from oil starvation; head gasket failure then seizure from overheating; valve float
    and bent valves from over-revving; hydraulic lock from water; knock damage; ring wear giving blow-by and oil
    use.
- **Look:**
  - the cutaway shows pistons, rods, crank, cams and valves at the simulated crank angle (plan, 14.2);
  - cast textures with parting lines, machined gasket faces, our ribbed rocker covers and lettering;
  - a yellow dipstick handle, filler caps, sensors with clipped harnesses; heat colour on the exhaust side.
- **Use:** oil and coolant checked and topped up; filters and belts changed; valves adjusted on pushrod engines;
  compression tested; overhauled in a workshop.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, BH, WL, DZ, AD, TH, CP, MK.
- **Phase:** 2 A.

### `gas_turbine`: gas turbine

- **Covers:** turboshafts with a free power turbine (100 to 3,000 kW), turboprops (300 to 1,500 kW), turbojets and
  turbofans (1 to 30 kN), and industrial gas turbine generator drives.
- **Parameters:** configuration; compressor (centrifugal, axial, axi-centrifugal; stages; pressure ratio 6 to 20);
  turbine inlet temperature (1,100 to 1,500 K); air mass flow; free turbine; reduction gearbox (turboprop); bypass ratio
  (turbofan); accessory gearbox pads; fuel (Jet A-1, diesel).
- **Stretch and snap:** mass flow and pressure ratio stretch freely within their real limits; stage counts are whole
  numbers; the casing follows the flow path; flanges keep their real bolt pitch.
- **Presets (6):** 320 kW light helicopter turboshaft, 500 kW turboprop, 2.5 kN small turbojet, 15 kN turbofan.
- **Options:** inlet particle separator; afterburner (turbojet); starter-generator.
- **Interfaces:** `M-FLANGE` output (or reduction gearbox); `F-GAS` inlet and exhaust; `F-PORT` fuel and oil; `E-CONN`.
- **Simulation:** Brayton cycle through component maps (compressor map with surge line, turbine map); spool inertia
  (seconds to spool up); exhaust temperature limits; flameout, compressor stall, hot start, damage from ingested
  objects; fuel control only through a placed controller.
- **Look:** cutaway compressor and turbine stages turning at spool speed, igniters, heat-discoloured exhaust duct.
- **Use:** started with a starter, igniters and fuel in sequence; monitored for exhaust temperature.
- **Vehicles:** none of the planned ready-builts; players' aircraft and helicopters.
- **Phase:** 7 B.

## Intake and boost

### `air_filter`: air filter

- **Covers:** dry panel and cylindrical paper filters, two-stage heavy-duty filters with a cyclone pre-cleaner and
  safety element, oil-bath filters, aircraft induction filters, airflow 0.02 to 3 m³/s.
- **Parameters:** type; element size (sets airflow rating and dust capacity); housing shape (fitted to space); inlet
  and outlet; restriction indicator.
- **Stretch and snap:** housing shape and size stretch freely; element pleat pitch stays real; ports snap to duct
  sizes.
- **Presets (10):** car panel filter, pickup cylindrical, truck two-stage, genset heavy-duty, aircraft induction.
- **Options:**
  - pre-cleaner bowl or ejector; snow intake; restriction gauge;
  - **service insert, the element** (chosen here, swapped on foot): cellulose (the standard), nanofibre-faced (higher
    efficiency on fine dust per ISO 5011 and longer life, a little more restriction), oiled cotton (lower restriction
    but lets more fine dust through, so the engine wears faster), with or without a safety element.
- **Interfaces:** `F-GAS` (hose with clamps) to `duct` and the engine.
- **Simulation:** restriction rising with dust loading (ISO 5011 test style), wet elements restricting more, snow
  blocking; a missing or torn filter lets dust wear the engine.
- **Look:** housing with clips, pleated element, dust on the dirty side.
- **Use:** element changed when the indicator shows red.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, BH, DZ, AD, CP.
- **Phase:** 2 A.

### `intake_manifold`: intake manifold

- **Covers:** intake manifolds and plenums fitted to any engine's head flange: cast aluminium and moulded polyamide
  manifolds for petrol engines, with tuned runners and plenums; diesel inlet manifolds and charge-air distribution
  pipes; manifolds with variable runners.
- **Parameters:** runner length and bore; plenum volume; throttle position (flange for `throttle_body`); material;
  sensor and vacuum ports (MAP, brake booster vacuum, crankcase ventilation).
- **Stretch and snap:** runner paths and plenum shape stretch freely; the head flange snaps to the engine's port pattern
  and the throttle flange to its bore; walls stay real (3 to 5 mm).
- **Presets (7):** I6 diesel inlet manifold with swirl flaps and EGR mixer (Pickup), V8 long-runner manifold, I4
  manifold for hybrids, diesel inlet manifold with intake heater flange, charge-air pipe for a V12.
- **Options:** variable runner flaps (with `actuator_electric`); injector bosses for port injection.
- **Interfaces:** offers `F-GAS` throttle flange and spigots, `F-SPIGOT` vacuum ports, sensor bosses; accepts the engine
  head's `F-GAS` port pattern.
- **Simulation:** air flow, pulse tuning by runner length, manifold vacuum that feeds the brake booster; a cracked
  manifold or a split vacuum hose leaks air and the engine runs lean.
- **Look:** cast runners or moulded plastic with ribs, sensor and hose connections.
- **Use:** removed to reach the valley of a V engine.
- **Vehicles:** PU, SUV, SC, BT, G20, G250, G1M, CR, EX, TR.
- **Phase:** 2 A.

### `throttle_body`: throttle

- **Covers:** electronic throttle bodies (40 to 90 mm) with redundant position sensors, cable throttle bodies, diesel
  intake throttles and shut-off flaps.
- **Parameters:** bore; actuation (motor, cable); sensors; idle air path.
- **Stretch and snap:** bore snaps to 2 mm steps; flange matches the intake.
- **Presets (4):** 80 mm electronic, 60 mm electronic, diesel intake throttle for EGR and regeneration (Pickup), cable
  throttle.
- **Options:** coolant heating.
- **Interfaces:** `F-GAS` flange; `E-CONN`; or `control_cable`.
- **Simulation:** flow through the plate's opening angle; the motor needs power and a controller command; a sticking
  plate gives rough idle.
- **Look:** cast body with motor housing, plate visible through the bore.
- **Use:** cleaned of carbon.
- **Vehicles:** PU, SUV, SC, BT, G250, G1M.
- **Phase:** 2 A.

### `carburettor`: carburettor

- **Covers:** float-bowl carburettors: updraft aircraft carburettors with mixture control and carburettor heat,
  constant-velocity and fixed-jet carburettors for small engines.
- **Parameters:** venturi size; jets; float level; choke type; mixture control; heat box.
- **Stretch and snap:** venturi and jets snap to standard sizes; flange to the intake.
- **Presets (3):** aircraft updraft, small-engine fixed-jet, constant-velocity.
- **Options:** accelerator pump; primer.
- **Interfaces:** `F-GAS`; `F-PORT` fuel; `control_cable` throttle, mixture and heat.
- **Simulation:** venturi metering; carburettor icing from air temperature and humidity (cured by heat); flooding when
  tilted or over-primed; mixture leaning at altitude.
- **Look:** cast body, float bowl, linkages moving with the controls.
- **Use:** mixture leaned in flight; heat applied when the engine roughens.
- **Vehicles:** LA, HE.
- **Phase:** 5 A.

### `turbocharger`: turbocharger

- **Covers:** exhaust-driven turbochargers for engines from about 0.8 L to large generator diesels: compressor
  inducers 30 to 150 mm, fixed, wastegated and variable-geometry turbines, twin-scroll housings; twin and sequential
  arrangements are placements of several.
- **Parameters:** compressor wheel (inducer, exducer, trim); turbine wheel; turbine housing A/R (0.4 to 1.6);
  wastegate (internal, external) or variable vanes; bearings (journal, ball); water-cooled centre housing.
- **Stretch and snap:** wheel diameters stretch freely in 1 mm steps; the compressor and turbine maps follow by
  similarity scaling of non-dimensional characteristics; housing flanges snap to the engine's exhaust flange pattern
  and the compressor outlet to hose sizes.
- **Presets (13):** 3 L diesel variable geometry with electric vane actuator, water-cooled (Pickup), small petrol
  twin-scroll (sports car, two placed), 6.7 L machine diesel, 11 L genset, 12.8 L crane variable geometry, 38.8 L
  genset pair.
- **Options:** electric wastegate actuator; blow-off valve; speed sensor.
- **Interfaces:** `F-GAS` turbine inlet and outlet, compressor inlet and outlet; `F-PORT` oil feed and drain;
  `F-SPIGOT` coolant; `E-CONN`.
- **Simulation:** compressor map with surge and choke lines, turbine map, shaft inertia (lag), wastegate or vane
  control from a placed controller; no oil, the bearings fail in seconds; overspeed bursts the wheel; heat soak cokes
  the oil after a hot shutdown (plan, 5.5: the turbocharger with surge line is carried over).
- **Look:** compressor wheel visible through the inlet spinning at shaft speed, glowing turbine housing at load,
  V-band clamps, oil lines.
- **Use:** listened to for whistle; checked for shaft play.
- **Vehicles:** PU, SC, G250, G1M, CR, EX, TR, BT (option), FT, BH, WL, DZ, AD, TH.
- **Phase:** 2 A.

### `supercharger`: supercharger

- **Covers:** Roots, twin-screw and centrifugal superchargers, belt-driven, 0.3 to 3 L per revolution.
- **Parameters:** type; displacement or wheel size; drive ratio; bypass valve; clutch.
- **Stretch and snap:** displacement stretches within each type's range; pulley ratio free; mounting to the intake.
- **Presets (4):** Roots on a V8, twin-screw 2.3 L, centrifugal.
- **Options:** charge cooler (with `heat_exchanger_finned`).
- **Interfaces:** `M-BELT` pulley; `F-GAS`.
- **Simulation:** positive-displacement flow map; parasitic drive power; whine from the rotor lobes.
- **Look:** rotors visible in cutaway, ribbed case.
- **Use:** belt tension checked.
- **Vehicles:** none of the planned ready-builts; players' builds.
- **Phase:** 7 B.

## Fuel and ignition

### `injection_pump`: high-pressure fuel pump

- **Covers:** common-rail high-pressure pumps (1,600 to 2,700 bar), mechanical inline and rotary distributor pumps
  with mechanical governors, unit pumps, petrol direct-injection pumps (200 to 350 bar).
- **Parameters:** type; delivery per revolution; drive (gear, cam, belt); metering (inlet metering valve, rack);
  governor (electronic via controller, mechanical with flyweights).
- **Stretch and snap:** delivery stretches within the type's range; drive flange to the engine's pump pad.
- **Presets (7):** light-duty 2,500 bar rail pump for 2 to 4 L (Pickup), common-rail pump for 6 to 13 L, large-engine
  rail pump pair, inline pump with mechanical governor, petrol direct-injection pump 350 bar (sports car, two placed).
- **Options:** hand priming pump; stop solenoid.
- **Interfaces:** `M-FLANGE` pump pad; `F-FIT` high-pressure lines; `F-PORT` feed and return; `E-CONN`.
- **Simulation:** delivery from speed and metering; rail pressure held by its controller; air in the fuel stalls the
  engine; poor fuel wears it; a mechanical governor's flyweights balance against its spring.
- **Look:** cast body, high-pressure lines in steel, governor housing.
- **Use:** bled of air after a filter change.
- **Vehicles:** PU, SC, SUV, G20, G250, G1M, CR, EX, TR, FT.
- **Phase:** 2 A.

### `fuel_injectors`: injectors and rail

- **Covers:** port fuel injectors (3 to 5 bar) with their rail, petrol direct injectors, diesel common-rail injectors
  (solenoid and piezo) with their rail and leak-off, mechanical diesel nozzles.
- **Parameters:** type; flow rate; spray pattern; rail volume; count (follows the engine).
- **Stretch and snap:** sized to the engine's cylinders and the head's injector bores.
- **Presets (6):** piezo common-rail set 2,500 bar (Pickup), port injector set, common-rail solenoid set, petrol
  direct set, mechanical nozzle set.
- **Options:** rail pressure sensor; pressure regulator.
- **Interfaces:** in the head's bores; `F-FIT` rail feed; `E-CONN` per injector.
- **Simulation:** flow from pulse width and pressure; spray and mixing feed the cycle model; clogged or leaking
  injectors misfire, smoke and wash cylinder walls.
- **Look:** injectors in a row with clips and connectors.
- **Use:** tested for balance over the bus.
- **Vehicles:** PU, SUV, SC, BT, G20, G250, G1M, CR, EX, TR, FT.
- **Phase:** 2 A.

### `ignition`: ignition

- **Covers:** coil-on-plug and coil packs, distributors, magnetos (dual magnetos with impulse couplings for aviation),
  spark plugs (M14×1.25 and M12×1.25, heat ranges), ignition leads.
- **Parameters:** type; spark energy; plug thread, reach and heat range; magneto timing.
- **Stretch and snap:** sized to the engine; plug sizes snap to their series.
- **Presets (5):** coil-on-plug set, dual magneto set, distributor system, small-engine magneto.
- **Options:**
  - shielded leads;
  - **service insert, the spark plugs** (chosen here, swapped on foot): heat range (a hotter plug burns off deposits
    at low load but pre-ignites under boost; a colder one survives boost but fouls in town), electrode (copper-nickel,
    about 30,000 km; platinum or iridium fine-wire, about 100,000 km and a lower firing voltage), gap (wider gives a
    bigger spark but needs more voltage, so a weak coil misfires sooner), resistor or not (radio noise).
- **Interfaces:** in the head; `E-CONN`; magnetos on the engine's accessory pads.
- **Simulation:** spark energy and timing (from a controller, or the magneto's own drive); misfire with worn plugs or
  wet leads; magnetos run the engine with the battery off, as in real aircraft.
- **Look:** coils with connectors, plugs with ceramic insulators.
- **Use:** plugs gapped and changed; magneto checked on the ground.
- **Vehicles:** SUV, SC, LA, HE, BT.
- **Phase:** 2 A.

## Exhaust

### `exhaust_manifold`: exhaust manifold

- **Covers:** cast iron and tubular steel exhaust manifolds and headers fitted to any engine's head flange, with turbo
  flanges for turbocharged engines.
- **Parameters:** collector layout (log, 4-2-1, 4-1, pulse-split for twin-scroll); runner bore and length; material
  (ductile iron SiMo, stainless 1.4301 or 1.4828); turbo flange.
- **Stretch and snap:** runner paths stretch freely; flanges snap to the head and turbo patterns; walls stay real.
- **Presets (6):** I6 pulse-split manifold for a turbo (Pickup), V8 log manifolds, tubular headers, turbine-housing
  manifolds for a hot vee (sports car).
- **Options:** heat shield; integrated catalyst.
- **Interfaces:** `F-GAS` flanges with gaskets and studs.
- **Simulation:** gas flow and pulse tuning; heat into the engine bay; cracks from thermal cycling; leaking gaskets
  heard as ticking.
- **Look:** cast texture or welded tubes, heat colour from straw to blue to red glow by temperature.
- **Use:** studs replaced when they snap.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR.
- **Phase:** 2 A.

### `exhaust_pipe`: exhaust pipe

- **Covers:** exhaust pipework drawn as splines: aluminised and stainless steel tube 38 to 152 mm (1.5 to 6 in) and
  larger for generator sets, flex joints, slip joints, flanges, V-band joints, rubber-isolated hangers, vertical stacks
  with rain caps, wet marine exhaust hose.
- **Parameters:** path (bends at the bender's real radius, at least 1 D); diameter and wall; material; joints; hangers.
- **Stretch and snap:** path stretches freely; diameter snaps to tube sizes (2 mm metric or 1/4 in steps); bends are
  real bends with straight runs between.
- **Presets (8):** 63 mm car pipe, 89 mm pickup diesel pipe, 127 mm stack, 200 mm genset pipe, flex joint, rain cap.
- **Options:** exhaust brake butterfly; heat wrap; tips.
- **Interfaces:** `F-GAS` at every joint; `M-MOUNT` hangers.
- **Simulation:** back pressure; heat along the pipe; condensation and rust from the inside on short trips; rattles
  when hangers fail.
- **Look:** bends with slight wrinkles on the inside radius, clamps and gaskets, soot at the tip.
- **Use:** hangers replaced; leaks heard.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT.
- **Phase:** 2 A.

### `silencer`: silencer

- **Covers:** absorptive, reactive and combination silencers and resonators; residential and critical grade
  generator silencers; marine water-lift silencers; spark arrestors.
- **Parameters:** shell shape (oval, round, any section) and length; internal type (chambers, perforated tubes,
  packing); inlets and outlets; grade (attenuation 15 to 40 dB(A)).
- **Stretch and snap:** shell stretches freely; internal perforations and baffles keep their size and pitch.
- **Presets (8):** car rear silencer, pickup silencer, resonator, genset residential, critical grade, marine water-lift.
- **Options:** valve (switchable); spark arrestor screen.
- **Interfaces:** `F-GAS`.
- **Simulation:** back pressure and frequency-dependent attenuation that the sound synthesis uses (plan, 22.1);
  packing burns out and it gets louder; rusts through.
- **Look:** rolled seams, internal baffles in cutaway.
- **Use:** replaced when blowing.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, CP.
- **Phase:** 2 A.

### `aftertreatment`: catalyst and aftertreatment

- **Covers:** three-way catalysts, diesel oxidation catalysts (DOC), diesel particulate filters (DPF), selective
  catalytic reduction (SCR) with diesel exhaust fluid (DEF, 32.5 % urea to ISO 22241-1) dosing, ammonia slip catalysts,
  singly or in a combined box. The doser and mixer are part of the box; the DEF tank, its supply pump module and the
  heated line are separate modules (`tank_liquid`, `pump_liquid`, `hose`).
- **Parameters:** elements and their order; substrate volume and cell density; can shape; dosing module; sensor bosses
  (lambda, NOx, temperature, pressure difference).
- **Stretch and snap:** can shape and volume stretch freely; cell density snaps to the common values.
- **Presets (7):** light-duty DOC + DPF + SCR with doser and ammonia slip catalyst, underfloor (Pickup), close-coupled
  three-way catalyst (petrol V8, two placed), diesel DOC + DPF + SCR box for 6 to 13 L, large genset SCR.
- **Options:** heat insulation; doser heating.
- **Interfaces:** `F-GAS`; `F-SPIGOT` urea line from a `tank_liquid`; `E-CONN` sensors.
- **Simulation:** light-off temperature (about 250 to 300 °C); conversion efficiency by temperature and age; DPF soot
  loading raising back pressure (read by its differential pressure sensor) until burnt off, passively at motorway load
  or actively when its controller post-injects fuel (short trips never regenerate and the filter blocks); ash that
  never burns; SCR converting NOx only above about 200 °C; DEF consumed at about 2 to 5 % of diesel use; DEF freezes
  at −11 °C, so the tank and line heaters must thaw it before dosing; an empty or wrong DEF tank and a controller that
  follows the rules derate the engine.
- **Look:** insulated cans with sensor bosses, a urea doser with its line.
- **Use:** urea filled at its own filler; DPF regenerated.
- **Vehicles:** PU, SUV, SC, G250, G1M, CR, EX, TR, FT, BH, WL, DZ, AD, TH.
- **Phase:** 2 A.

## Starting

### `starter_motor`: starter motor

- **Covers:** pre-engaged starters with a solenoid and reduction gearing: 12 V 0.8 to 3 kW for cars, 24 V 4 to 9 kW for
  trucks and generator sets, two starters for large engines; pneumatic and hydraulic starters as an option for
  hazardous areas.
- **Parameters:** rated power; voltage; pinion teeth and module (meshing with the flywheel's ring gear); mounting
  flange; reduction ratio.
- **Stretch and snap:** sized by power and voltage; the pinion snaps to the ring gear's module; the flange to the
  housing's starter opening.
- **Presets (7):** 2.2 kW 12 V diesel (Pickup), 1.7 kW 12 V petrol, 1.0 kW 12 V aero, 4 kW 24 V, 7.5 kW 24 V, twin 9
  kW 24 V (1 MW set).
- **Options:** soft engagement; thermal cut-out.
- **Interfaces:** `M-GEAR` pinion to ring gear; `M-BOLT` flange; `E-STUD` main terminal; `E-BLADE` solenoid.
- **Simulation:** DC motor torque and speed from the battery's sagging voltage; engages only where its pinion meets a
  ring gear; mills the ring gear when misaligned; overheats after long cranking; the solenoid clicks without turning
  on a flat battery.
- **Look:** solenoid on top, main cable on its stud, pinion moving out in cutaway.
- **Use:** replaced when it grinds.
- **Vehicles:** PU, SUV (as the starter-generator, see `motor_pm`), SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, BH,
  WL, DZ, AD, TH, CP.
- **Phase:** 2 A.

### `starting_aid`: cold-start aid

- **Covers:** glow plugs (metal-sheath fast-heat 4.4 V and 11 V types, ceramic glow plugs to about 1,300 °C driven by a
  pulse-width glow control module), intake grid heaters (1 to 3 kW at 12 or 24 V), coolant block
  heaters (230 V, 0.5 to 2 kW), fuel filter heaters, oil sump heaters.
- **Parameters:** type; power; voltage; thread or mounting.
- **Stretch and snap:** sized by engine; threads snap to the head's glow plug bores.
- **Presets (7):** ceramic glow plug set with control module (Pickup), metal glow plug set, 2.4 kW 24 V grid heater,
  1 kW block heater, 250 W fuel filter heater (Pickup), sump heater.
- **Options:**
  - controller-driven or thermostat;
  - **service insert, the glow plugs** (chosen here, swapped on foot): metal sheath (cheap, about 5 s to 1,000 °C,
    short life with long after-glow) or ceramic (about 2 s to 1,000 °C and 1,300 °C peak, long after-glow that cuts
    cold-start smoke, dearer and brittle); rated voltage, which must match the glow control (an 11 V plug on a 4.4 V
    control never heats; a 4.4 V plug on full battery voltage burns out).
- **Interfaces:** in the head or intake; `E-STUD` or `E-CONN`; `E-MAINS` for mains heaters.
- **Simulation:** heats the air, coolant or fuel by its current and the engine's thermal model; burnt-out glow plugs
  make starting hard.
- **Look:** glow plug terminal bus bars, heater element with its plug.
- **Use:** run before cranking in the cold; block heater plugged into mains overnight.
- **Vehicles:** PU (glow plugs, fuel heater, block heater option), G20, G250, G1M, CR, EX, TR, FT.
- **Phase:** 2 A.
