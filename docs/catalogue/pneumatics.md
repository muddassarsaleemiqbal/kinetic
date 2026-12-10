# Pneumatics and air brakes

Compressed air for brakes, tools, starters, suspension and machines, solved by the network's compressible-gas elements
(plan, 5.2): pressure drops along long and thin hoses, water condenses as the air cools, and lines freeze in winter
(23.1). Air receivers are `pressure_vessel` (`energy-storage.md`); air springs are in `suspension-steering.md`; air
tube, pipe and hose are `tube` and `hose`, with `fitting` (`fluids.md`); trailer palm couplings are in `towing.md`;
air horns are `audible_warning` (`safety.md`).

A real air system is built from these, in the order air flows: a compressor, its aftercooler and separator, a receiver
with its drain, safety valve and pressure switch, a dryer, then line filters, regulators and lubricators, couplings and
hose, and the tool, motor, cylinder or brake at the end.

## Compressors and air preparation

### `compressor_air`: air compressor

- **Covers:** engine-driven reciprocating brake compressors (single and twin cylinder, about 150 to 720 cm³, 8 to 12.5
  bar); workshop piston compressors, single-stage (to 10 bar) and two-stage (to 15 bar), direct- or belt-driven by
  0.75 to 15 kW motors or small engines, 100 to 2,000 L/min displacement, on receivers of 24 to 500 L; oil-injected
  rotary screw air ends (2 to 30 m³/min free air delivery at 7 to 14 bar) for towed site compressors, vehicle-mounted
  and PTO-driven units and fixed workshop plant; electric rotary vane compressors (trains, workshops); small 12 V
  compressors for tyres and air suspension.
- **Parameters:** type; displacement or air-end size; stages; drive (engine gear pad, belt, flexible coupling to an
  SAE J620 flywheel, a PTO through a speed-up box, hydraulic motor, electric motor); cooling (air, water, oil
  injection); capacity control (unloader with governor, start-stop by pressure switch, inlet modulation, variable
  speed); details (optional): free air delivery at rated pressure (ISO 1217), specific power in kW per m³/min, maximum
  pressure, rated speed.
- **Stretch and snap:** displacement stretches within the type's frame; air ends snap to their rotor sizes; flanges
  snap to the engine's drive pad or SAE J617 housing.
- **Presets (12):** 12 V tyre compressor, 12 V air suspension compressor, small workshop piston (2.2 kW, 50 L, about
  250 L/min), two-stage workshop piston (5.5 kW, 270 L, 15 bar), single-cylinder brake compressor 225 cm³, twin-
  cylinder brake compressor 720 cm³ (crane), site screw air end 5 m³/min at 7 bar (towed compressor), PTO-driven screw
  3 m³/min, hydraulic-driven screw 1.5 m³/min (vehicle-mounted), workshop screw 11 kW 1.7 m³/min, train rotary screw
  2 m³/min, rotary vane 1 m³/min.
- **Options:** inlet regulator (the modulating unloader on a screw air end); energy-saving clutch; thermal switch;
  oil carry-over filter.
- **Interfaces:** `M-FLANGE` drive pad, SAE J617 housing or IEC motor flange; `M-BELT` pulley; `F-AIR` or `F-PORT`
  delivery; `F-SPIGOT` coolant; `E-CONN` unloader and sensors.
- **Simulation:** delivery from displacement and speed less re-expansion and leakage (volumetric efficiency falls as
  the pressure ratio rises, which is why 15 bar needs two stages); discharge temperature from polytropic compression,
  so hot air carries oil and water to the aftercooler; a screw air end is cooled by its injected oil (oil kept too
  cold gathers water, too hot it cracks and the unit shuts down); a piston compressor run past its duty cycle
  overheats; carbon builds up in an overheated delivery line; it unloads when its governor, switch or controller
  commands. Source: Bloch, *A Practical Guide to Compressor Technology* (Wiley, 2006).
- **Look:** finned or water-cooled heads, belt guard and flywheel fan on workshop units, screw air end with its inlet
  valve; cutaway with pistons or rotors turning.
- **Use:** oil checked; belt tensioned; the system drained.
- **Vehicles:** CR, TR, CP, FT, MK, W.
- **Phase:** 2 B.

### `air_processing_unit`: air dryer and processing unit

- **Covers:** vehicle desiccant air dryers with governors and unloaders, combined air processing units with
  multi-circuit protection valves and pressure-limiting valves, and the dryers of workshops and compressors:
  refrigerant dryers (pressure dew point about +3 °C, ISO 8573-1 class 4) and twin-tower desiccant dryers (−40 °C,
  class 2).
- **Parameters:** cut-out and cut-in pressures; number of circuits and their protection pressures; cartridge size;
  heater.
- **Stretch and snap:** circuits whole; settings stretch within range.
- **Presets (5):** single-cartridge dryer, four-circuit processing unit, twin-tower dryer (train), workshop refrigerant
  dryer 1 m³/min, desiccant dryer −40 °C 2 m³/min.
- **Options:** electronic control from a controller.
- **Interfaces:** `F-AIR` or `F-PORT` ports; `E-CONN` heater and control; `E-MAINS` for workshop dryers.
- **Simulation:** dries air until the cartridge saturates (then water reaches receivers and valves freeze in winter);
  protects circuits so a burst line keeps the others charged; purges with a hiss.
- **Look:** cast body with cartridge on top.
- **Use:** cartridge changed.
- **Vehicles:** CR, TR, CP, FT, W.
- **Phase:** 5 A.

### `air_treatment`: filter, regulator, lubricator and drain

- **Covers:** compressed-air preparation for tools and machines: particulate and coalescing filters (to the purity
  classes of ISO 8573-1), water separators, relieving pressure regulators (0.5 to 16 bar), filter-regulators,
  lubricators, modular FRL sets in port sizes G 1/8 to G 2 (ISO 228-1), soft-start and dump valves, condensate drains
  for receivers, filters and dryers (manual, float, timed solenoid, level-sensing), and in-line lubricators and water
  traps on site hoses.
- **Parameters:** modules in the stack (filter, regulator, lubricator, in any order); port size; filter grade (40, 5,
  1 or 0.01 μm); regulator range; drain type; bowl (polycarbonate with a guard, or metal with a sight glass); details
  (optional): rated flow at 6.3 bar with a 1 bar drop, pressure-drop curve, purity class.
- **Stretch and snap:** port sizes snap to the G thread series; modules stack at their pitch.
- **Presets (10):** small workshop FRL (G 1/4), large workshop FRL (G 1/2), tool filter-regulator, site line
  lubricator (3/4 in), water trap, coalescing filter 0.01 μm, regulator 0.5 to 10 bar, manual receiver drain, timed
  solenoid drain, level-sensing drain.
- **Options:** gauge; lock-out valve; pressure switch (`sensor_pressure`); the filter element as a **service insert**
  (grade and life).
- **Interfaces:** `F-PORT` (ISO 228-1 threads) in and out; `F-AIR`; `E-CONN` or `E-MAINS` for electric drains;
  `M-BOLT` wall bracket.
- **Simulation:** filters hold water and oil until the bowl fills, then an undrained bowl passes slugs of water down
  the line; a loading element raises the pressure drop; a regulator droops with flow, so a small one starves a big
  impact wrench, which feels weak; a lubricator doses by flow; condensate freezes in a cold workshop; a drain stuck
  open bleeds the receiver.
- **Look:** clear bowls showing their water level and the oil drip, gauges and knobs on aluminium bodies.
- **Use:** bowl drained; the regulator set by its knob; the element changed.
- **Vehicles:** CP, CR, MK, W.
- **Phase:** 2 B.

### `coupling_air`: air line coupling and accessories

- **Covers:** quick couplings and fittings for compressed-air tools and lines: industrial interchange profiles to ISO
  6150 (the common European profile and its neighbours) from DN 5 to DN 10; safety couplings that vent the hose
  before they part; universal two-lug claw couplings for site compressors and breakers on 3/4 in and 1 in hose, with
  safety clips and whip-check cables; hose tails and ferrules; manifolds and wall outlets; blow guns.
- **Parameters:** profile or form; bore; male or female; thread (ISO 228-1) or hose tail; venting; details
  (optional): flow at 6 bar with a 0.5 bar drop.
- **Stretch and snap:** sizes snap to the profile's series.
- **Presets (10):** small tool coupling DN 7.2, safety coupling DN 7.2, large coupling DN 10, claw coupling 3/4 in,
  claw coupling 1 in, whip-check cable, hose tail and ferrule, two-way manifold, wall outlet with drop, blow gun.
- **Options:** dust caps; colour rings; swivel.
- **Interfaces:** `F-AIR` tool couplings (`connections.md`, 4.6), mating only with their own profile; `F-PORT`
  threads behind.
- **Simulation:** pressure drop through its bore (a small coupling throttles a big tool, the commonest real fault);
  a claw coupling without its clip can part under pressure and the hose whips until the whip check catches it; a
  safety coupling vents first; worn seals leak and hiss.
- **Look:** brass and steel bodies with sliding sleeves, red safety clips, coiled whip checks.
- **Use:** pushed together and pulled apart by the person; claw couplings turned and clipped.
- **Vehicles:** CP, MK, W.
- **Phase:** 2 B.

### `air_separator`: oil separator and compressor valves

- **Covers:** the oil-management modules of oil-injected screw compressors (7 to 14 bar): separator vessels with
  coalescing elements, minimum-pressure and check valves, safety valves, blow-down valves, thermostatic oil valves,
  oil sight glasses and scavenge lines.
- **Parameters:** vessel volume; element (spin-on or in-tank, by flow); minimum-pressure setting (about 4 to 5 bar);
  safety valve setting; thermostatic valve opening (about 70 to 85 °C); details (optional): oil carry-over in mg/m³,
  element pressure drop.
- **Stretch and snap:** vessel volume snaps to the air end's flow class; valves snap to their port sizes.
- **Presets (5):** small screw unit (2 m³/min), site compressor (5 m³/min), large site compressor (12 m³/min),
  workshop screw 11 kW, PTO unit.
- **Options:** the separator element as a **service insert**; differential pressure indicator.
- **Interfaces:** `F-PORT` and `F-FLANGE` to the air end; `F-AIR` service outlet; `F-SPIGOT` oil cooler lines;
  `M-BOLT`.
- **Simulation:** the vessel is a pressure vessel in which oil falls out of the air; a saturated element passes oil
  into the line; the minimum-pressure valve holds the pressure that circulates the oil before air leaves (a failed one
  starves the air end, which overheats); blow-down vents the vessel at stop; the thermostatic valve bypasses the cooler
  until the oil is warm (stuck open, water condenses and emulsifies the oil; stuck closed, a high-temperature
  shutdown).
- **Look:** painted vertical vessel with a sight glass, valve block on top and a scavenge line.
- **Use:** oil level read at the sight glass; element changed; never opened under pressure.
- **Vehicles:** CP, W.
- **Phase:** 5 A.

## Air tools and motors

### `air_tool_rotary`: rotary air tool

- **Covers:** vane-motor air tools rated at 6.3 bar: impact wrenches (1/4 in to 1 1/2 in square drive, about 50 to
  4,000 N·m), ratchets, drills, angle grinders (100 to 230 mm), die grinders, random-orbit sanders, cut-off tools and
  saws; 100 to 1,500 L/min of air.
- **Parameters:** tool type; motor power (0.2 to 2.5 kW); drive square (ISO 1174-1) or spindle; free speed; inlet
  thread; details (optional): air use at 6.3 bar (ISO 2787), maximum or working torque, free speed, noise and
  vibration (ISO 15744, ISO 28927).
- **Stretch and snap:** drive and spindle sizes snap to their standards; motor power within the tool type's range.
- **Presets (10):** 1/2 in impact wrench "workshop" (about 800 N·m), 3/4 in impact wrench "truck" (about 1,500 N·m),
  1 in impact wrench "heavy duty" (about 2,500 N·m, truck and machine wheels), 3/8 in ratchet, 10 mm drill, 125 mm
  angle grinder, 230 mm angle grinder, die grinder, 150 mm sander, 75 mm cut-off tool.
- **Options:** in-line lubricator and regulator; exhaust silencer; impact sockets (`wrench_set`); discs and pads as
  consumables.
- **Interfaces:** `F-AIR` tool coupling (`coupling_air`); drive square to sockets or spindle to discs; held in the
  person's hands.
- **Simulation:** a vane motor's torque falls with speed from stall, and both scale with the pressure at its inlet,
  so a long thin hose or a small coupling makes a weak tool; an impact mechanism delivers torque in blows that the
  joint's stiffness turns into preload (it over-tightens, or fails to undo a seized nut, as real ones do); dry air
  without oil wears the vanes; the exhaust chills and can ice in humid air. Source: Beater, *Pneumatic Drives*
  (Springer, 2007).
- **Look:** cast housing with the exhaust in the handle, trigger and reverse button, sockets and discs turning.
- **Use:** held and triggered by the person; a few drops of oil daily.
- **Vehicles:** CP, MK, W.
- **Phase:** 5 A.

### `air_tool_percussive`: percussive air tool

- **Covers:** free-piston air tools: hand-held breakers and paving breakers (10 to 40 kg class), chipping and scaling
  hammers, rock drills with flushing, rivet hammers, needle scalers, backfill rammers, and nailers and staplers; 6 to
  7 bar, up to about 2.5 m³/min.
- **Parameters:** tool type; weight class; tool shank (ISO 1180); blow rate; vibration damping; details (optional):
  air use at 6 bar (ISO 2787), impact energy, blows per minute, mass.
- **Stretch and snap:** classes snap to the common weights; shanks to ISO 1180.
- **Presets (8):** light breaker (10 kg), demolition breaker (20 kg), paving breaker (25 kg, about 1.2 m³/min), heavy
  breaker (30 kg), chipping hammer, needle scaler, backfill rammer, framing nailer (90 mm nails).
- **Options:** steels (moil point, chisel, spade, asphalt cutter, tamping pad) as **service inserts**; vibration-
  damped handles; in-line lubricator.
- **Interfaces:** `F-AIR` claw or tool coupling (`coupling_air`); the steel's shank in its retainer; held in the
  person's hands.
- **Simulation:** a free piston driven by its valve, its blow energy and rate set by the pressure and flow reaching it
  (each breaker needs about 1 to 1.5 m³/min, so a 5 m³/min compressor runs three or four, and one more starves them
  all); the steel's energy breaks concrete, rock and asphalt by the same material model as `hydraulic_hammer`; firing
  with the steel off the work wears its retainer; hand-arm vibration accumulates as a dose for the person; the exhaust
  freezes in winter; a nailer drives one nail per stroke when its nose is pressed and triggered.
- **Look:** long body with a D handle, the steel jumping, exhaust spray.
- **Use:** held upright by the person over the work; steels changed at the latch.
- **Vehicles:** CP, MK, W.
- **Phase:** 5 A.

### `motor_air`: air motor and air starter

- **Covers:** vane and radial piston air motors (0.1 to 20 kW) for winches, hoists, mixers, pumps and agitators where
  electricity is unsafe; air starters for diesel engines (vane and turbine types, a pinion engaging the flywheel ring
  gear as an electric starter does) with their starter relay valve and lubricator; air winch drives.
- **Parameters:** type; power; speed and reduction gearing; for starters, pinion module and tooth count, mounting
  flange, supply pressure (about 5 to 10 bar); details (optional): air use, stall torque, free speed.
- **Stretch and snap:** power within the frame; pinions snap to the ring gear's module.
- **Presets (6):** small air motor 0.5 kW, winch motor 3 kW, piston motor 10 kW, vane air starter (engines to about
  15 L), turbine air starter (large engines), air winch drive 1 t.
- **Options:** integral brake; reduction gearbox; relay valve; in-line lubricator.
- **Interfaces:** `M-FLANGE` starter mounting on the flywheel housing or a motor flange; `M-KEY` or `M-SPLINE` output;
  `M-GEAR` pinion to the ring gear; `F-AIR` supply.
- **Simulation:** torque falling with speed and scaling with pressure, as a vane motor's does; an air starter cranks
  only while its receiver holds pressure, so an engine has as many tries as the receiver holds; the exhaust chills
  and ices; no sparks, so it serves fuel-handling sites.
- **Look:** finned housing, exhaust silencer, pinion and relay valve.
- **Use:** oiled; the receiver drained.
- **Vehicles:** G1M (air-start option), MK, W.
- **Phase:** 6 B.

## Air brakes and actuators

### `air_brake_valve`: air brake valve

- **Covers:** the valves of air braking systems: dual-circuit foot brake valves, relay valves, quick-release valves,
  hand control valves for spring brakes, trailer control valves, load-sensing valves, ABS modulator valves, levelling
  valves for air suspension, check and double-check valves; for trains, distributor (control) valves, driver's brake
  valves, empty-load changeover and load-sensing valves for wagons, wheel-slide dump valves and passenger emergency
  brake valves.
- **Parameters:** function; port sizes (M16 × 1.5, M22 × 1.5); ratios and settings; electrical control (ABS and EBS).
- **Stretch and snap:** snaps to the function's body sizes.
- **Presets (18):** foot brake valve, relay valve, quick-release valve, hand control valve, trailer control valve,
  ABS modulator, levelling valve, double check, train distributor valve, driver's brake valve, wagon empty-load valve,
  passenger emergency brake valve.
- **Options:** pressure sensor ports.
- **Interfaces:** `F-AIR` ports; `E-CONN` (electrical versions); linkage (foot and levelling valves).
- **Simulation:** balances diaphragm and piston forces to meter pressure with real response time (air brakes are slower
  than hydraulic ones); leaks hiss and drain the receivers; ice in a wet system jams them.
- **Look:** cast aluminium bodies with numbered ports (port numbers per ISO 6786 convention), air lines entering.
- **Use:** leaks found by ear and soapy water.
- **Vehicles:** CR, TR, TL (option for air-braked trailers), FT, FI.
- **Phase:** 5 A.

### `brake_chamber`: brake chamber

- **Covers:** diaphragm service chambers (types 9 to 30, by effective area in square inches) and combined spring brake
  chambers (for example 24/24 and 30/30), piston chambers for disc brakes.
- **Parameters:** type and size; stroke; push rod length; spring brake (yes or no).
- **Stretch and snap:** sizes snap to the types; push rod length stretches.
- **Presets (6):** type 20 service, type 24 service, 24/24 spring brake, 30/30 spring brake, disc-brake 22/24.
- **Options:** stroke sensor.
- **Interfaces:** `F-AIR` ports; `M-BOLT` to bracket; push rod to `slack_adjuster` or caliper.
- **Simulation:** force from pressure × area; the spring brake applies on loss of air and is released by pressure or
  caged by its release bolt; diaphragms crack with age.
- **Look:** two-section drum with clamp band, caging bolt.
- **Use:** caged by hand to tow a vehicle with no air.
- **Vehicles:** CR, TL (option), TR (as rail brake cylinders), FI.
- **Phase:** 5 A.

### `slack_adjuster`: slack adjuster

- **Covers:** automatic and manual slack adjusters for S-cam drum brakes, arm lengths 127 to 165 mm, with clevises.
- **Parameters:** arm length; spline; automatic or manual.
- **Stretch and snap:** arm lengths snap to the series; splines to the camshaft.
- **Presets (3):** automatic 140 mm, automatic 152 mm, manual.
- **Options:** none.
- **Interfaces:** `M-SPLINE` to the cam shaft; `M-PIN` clevis.
- **Simulation:** the lever between chamber and cam; automatic adjusters take up lining wear; stroke grows when they
  fail (fading brakes).
- **Look:** cast arm with adjusting hex.
- **Use:** stroke checked.
- **Vehicles:** CR (option), TL (option), FI.
- **Phase:** 5 B.

### `cylinder_pneumatic`: pneumatic cylinder

- **Covers:** pneumatic cylinders (ISO 15552 profile cylinders 32 to 320 mm, ISO 6432 round cylinders 8 to 25 mm) and
  vehicle actuators: gear shift and splitter cylinders, PTO and differential lock engagement, door and seat actuators.
- **Parameters:** bore; stroke; mounting; cushioning; position sensing.
- **Stretch and snap:** stroke stretches freely; bore snaps to the series.
- **Presets (6):** 32 × 100 profile cylinder, diff lock actuator, PTO engagement cylinder, bus door cylinder.
- **Options:** magnetic piston for sensors.
- **Interfaces:** `M-PIN`; `F-AIR` ports (push-in).
- **Simulation:** gas-law force; slow and springy compared with hydraulics.
- **Look:** anodised profile body, chrome rod.
- **Use:** none by hand.
- **Vehicles:** CR, TR.
- **Phase:** 2 B.

### `valve_pneumatic`: pneumatic solenoid valve

- **Covers:** 2/2, 3/2 and 5/2 solenoid and pilot valves (ISO 5599 and ISO 15407 interfaces), valve islands, air horn
  valves, cab tilt and seat valves, and the air shift valves of manual compound gearboxes: the gear-knob master valve
  (range and splitter switches), the slave valve on the gearbox that feeds the range cylinder, and the range interlock
  valve that blocks a range shift while a gear is engaged. Each is a separate unit a mechanic swaps, so they are
  presets here, not a family of their own.
- **Parameters:** function; size; voltage; manual override.
- **Stretch and snap:** snaps to the interface series; islands grow by stations.
- **Presets (9):** 3/2 solenoid 24 V, 5/2 valve, 4-station island, air horn valve, gear-knob range and splitter valve,
  range slave valve, range interlock valve.
- **Options:** none.
- **Interfaces:** `F-AIR`; `E-CONN`.
- **Simulation:** switches when its coil or its pilot is powered; sticks with oily wet air; a leaking knob valve lets
  the splitter drift.
- **Look:** compact valve with coil and connector.
- **Use:** none.
- **Vehicles:** CR, TR, CP.
- **Phase:** 2 B.
