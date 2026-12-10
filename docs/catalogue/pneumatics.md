# Pneumatics and air brakes

Compressed air systems for truck, crane, trailer and train brakes and for auxiliaries, solved by the network's
compressible-gas elements (plan, 5.2). Air receivers are `pressure_vessel` (`energy-storage.md`); air springs are in
`suspension-steering.md`; air tube and fittings are `tube` and `fitting` (`fluids.md`); trailer palm couplings are in
`towing.md`.

### `compressor_air`: air compressor

- **Covers:** engine-driven reciprocating brake compressors (single and twin cylinder, about 150 to 700 cm³, 8 to 12.5
  bar), electric rotary screw and vane compressors (trains, workshops), small 12 V compressors for tyres and air
  suspension.
- **Parameters:** type; displacement; drive (engine gear pad, belt, electric motor); cooling (air, water); unloader or
  clutch.
- **Stretch and snap:** displacement stretches within the type's frame; flanges snap to the engine's drive pad.
- **Presets (6):** single-cylinder 225 cm³, twin-cylinder 360 cm³ (crane), rotary screw 2 m³/min (train), 12 V tyre
  compressor.
- **Options:** energy-saving clutch; oil carry-over filter.
- **Interfaces:** `M-FLANGE` drive pad; `F-AIR` delivery; `F-SPIGOT` coolant.
- **Simulation:** delivery against back pressure, hot discharge air carrying oil and water; carbon build-up in the
  delivery line from overheating; unloads when the governor commands.
- **Look:** finned or water-cooled head, delivery line in steel near the head.
- **Use:** delivery checked; the system drained.
- **Vehicles:** CR, TR.
- **Phase:** 5 A.

### `air_processing_unit`: air dryer and processing unit

- **Covers:** desiccant air dryers with governors and unloaders, combined air processing units with multi-circuit
  protection valves, pressure-limiting valves.
- **Parameters:** cut-out and cut-in pressures; number of circuits and their protection pressures; cartridge size;
  heater.
- **Stretch and snap:** circuits whole; settings stretch within range.
- **Presets (3):** single-cartridge dryer, four-circuit processing unit, twin-tower dryer (train).
- **Options:** electronic control from a controller.
- **Interfaces:** `F-AIR` ports; `E-CONN` heater and control.
- **Simulation:** dries air until the cartridge saturates (then water reaches receivers and valves freeze in winter);
  protects circuits so a burst line keeps the others charged; purges with a hiss.
- **Look:** cast body with cartridge on top.
- **Use:** cartridge changed.
- **Vehicles:** CR, TR.
- **Phase:** 5 A.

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
- **Vehicles:** CR, TR, TL (option for air-braked trailers).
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
- **Vehicles:** CR, TL (option), TR (as rail brake cylinders).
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
- **Vehicles:** CR (option), TL (option).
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
- **Phase:** 5 B.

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
- **Vehicles:** CR, TR.
- **Phase:** 5 B.
