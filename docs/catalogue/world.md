# World parts

The world is built from the same families as vehicles (plan, section 20): buildings use `beam_rolled`,
`panel_corrugated`, `glazing`, `closure_panel`, `lamp` and `floodlight`; a workshop's power is `cable`, `breaker`,
`switchboard` and `plug_socket_mains`; a fuel station is `tank_stationary`, `pump_liquid` and `fuel_dispenser`. The
families below exist mainly for the world. Each obeys the same rules: power arrives only through placed lines and
switchgear, fuel only through placed pipes, and a place only works when its parts are wired and plumbed.

### `roller_door`: roller and sectional door

- **Covers:** roller shutters and sectional overhead doors for workshops, hangars and depots (2 to 8 m wide, 2 to 7 m
  tall), hangar sliding doors, gates (swing and sliding), barrier arms.
- **Parameters:** opening outline; type; slat or panel profile; drive (`motor_induction` or `motor_dc` with a gear
  unit, chain hoist, manual); counterbalance springs; safety edge (`sensor_presence`).
- **Stretch and snap:** opening width and height stretch freely; slats and panels repeat at their real pitch; drives
  snap to their sizes.
- **Presets (6):** workshop roller shutter 4 × 4.5 m, sectional door 5 × 5 m, hangar sliding door 30 m, swing gate,
  sliding gate, barrier arm.
- **Options:** pass door; vision panels (`glazing`); remote control (`radio`).
- **Interfaces:** `M-BOLT` to the building frame; `E-CONN` to the drive; signals from `push_button` or a controller.
- **Simulation:** door mass on its springs and drive; motor current; stops on the safety edge; wind loads on a large
  door; a broken spring drops it.
- **Look:** slats rolling onto the barrel, panels running in tracks.
- **Use:** opened from a button, remote or chain.
- **Vehicles:** W.
- **Phase:** 5 A.

### `pole_mast`: pole and mast

- **Covers:** wood and steel distribution poles (8 to 15 m), street lighting columns (4 to 12 m, EN 40), floodlight and
  high-mast columns (to 30 m), telecom and radio masts, wind socks, flagpoles, sign posts.
- **Parameters:** height; section (round tapered, octagonal, lattice); base (planted, flange plate); crossarms and
  brackets; foundation.
- **Stretch and snap:** height and taper stretch freely; walls snap to sheet gauges; crossarms snap to the line's
  insulator spacing.
- **Presets (8):** 11 kV wood pole with crossarm, LV pole, 8 m lighting column, 25 m high mast, telecom mast,
  windsock mast, flagpole, sign post.
- **Options:** climbing pegs; earth electrode (`earthing`).
- **Interfaces:** accepts `overhead_line` insulators, `floodlight`, `lamp`, `antenna`; `M-BOLT` or planted foundation.
- **Simulation:** a structure with wind and line loads; vehicles knock poles down and drop lines (live line hazards
  in the network); rot and corrosion over years.
- **Look:** weathered wood, galvanised steel, real fittings.
- **Use:** inspected.
- **Vehicles:** W.
- **Phase:** 5 A.

### `overhead_line`: overhead line

- **Covers:** low-voltage aerial bundled conductors, 11 to 33 kV bare conductors (aluminium and ACSR conductors per EN
  50182 sizes), insulators (pin, post, strain), stays, line taps, pole-mounted transformers (with `transformer`),
  overhead contact lines for electric rail (catenary and contact wire at 750 V DC and 25 kV 50 Hz AC).
- **Parameters:** voltage; conductor size and count; span; sag (from tension and temperature); insulators.
- **Stretch and snap:** spans and routes are free; conductor sizes snap; insulator count follows the voltage.
- **Presets (6):** LV ABC 4 × 95 mm², 11 kV three-wire 50 mm², 33 kV line, rail catenary 25 kV, 750 V DC contact line,
  service drop.
- **Options:** spacers; bird diverters.
- **Interfaces:** `E-BUS` taps; insulators on `pole_mast` crossarms; the pantograph touches the contact wire.
- **Simulation:** in the AC phasor network (impedance by length and spacing); sag by temperature; clearance faults when
  a crane boom comes near (flashover), the real hazard on site; wind sway.
- **Look:** catenary curves, insulators, line hardware.
- **Use:** the grid that feeds places; cut by storms in missions.
- **Vehicles:** W, TR (the pantograph variant).
- **Phase:** 5 A.

### `rail_track`: railway track

- **Covers:** standard gauge track (1,435 mm) with flat-bottom rail (EN 13674-1 profiles, 49 to 60 kg/m), sleepers
  (concrete, timber), ballast, switches and crossings (turnouts with point machines), buffer stops, level crossings.
- **Parameters:** alignment (drawn: curves, transitions and cant); rail profile; sleeper type and spacing; turnout type
  and radius; point machine.
- **Stretch and snap:** alignment is free within real limits (minimum radius, maximum cant and gradient, shown by the
  builder); gauge and rail profile snap; sleepers repeat at their pitch.
- **Presets (6):** main line track 60 kg/m on concrete, yard track 49 kg/m on timber, turnout 1:9, buffer stop, level
  crossing with barriers.
- **Options:** check rails; third rail.
- **Interfaces:** wheel-rail contact with `wheelset`; point machines `E-CONN` and signals from a controller.
- **Simulation:** wheel-rail contact (creep forces, flange contact, plan, section 8); gauge spread and derailment when
  track is poor; points thrown only by their machine or lever.
- **Look:** real rail heads, clips, sleepers and ballast shoulders.
- **Use:** the railway the train runs on.
- **Vehicles:** W, TR.
- **Phase:** 7 A.

### `pipeline`: pipeline

- **Covers:** buried and above-ground pipes for water, fuel, gas and drains in the world (PE, ductile iron, steel
  pipe), with valves (`valve_line`), hydrants, manholes and meters.
- **Parameters:** route (drawn); diameter and class; material; depth.
- **Stretch and snap:** route free; diameters snap to the pipe series (EN 12201 for PE).
- **Presets (6):** 110 mm PE water main, 50 mm fuel line, hydrant, manhole, water meter, drain 150 mm.
- **Options:** cathodic protection.
- **Interfaces:** `F-FLANGE` and `F-PORT` joints; taps to places.
- **Simulation:** flow in the fluid networks of places (a fuel station empties its tank; a hydrant feeds a fire pump
  with real pressure).
- **Look:** visible where above ground; covers and markers where buried.
- **Use:** the supply a place depends on.
- **Vehicles:** W.
- **Phase:** 5 B.

### `tank_stationary`: stationary tank

- **Covers:** bunded fuel tanks for depots and generator sets (1,000 to 100,000 L, double-skinned per EN 12285-2),
  underground fuel station tanks, water tanks and towers, urea tanks, lubricant tanks, aviation fuel tanks with
  filtration.
- **Parameters:** volume; outline (cylindrical horizontal or vertical, rectangular bunded); fittings (fill, vent,
  draw, level gauge, leak detection).
- **Stretch and snap:** volume and outline stretch freely; fittings snap to their standards.
- **Presets (8):** 2,000 L bunded diesel tank, 10,000 L bunded tank for the 1 MW set, 50,000 L underground petrol,
  water tower, 1,000 L urea, aviation fuel tank 30,000 L.
- **Options:** contents gauge (`sensor_level`); overfill alarm.
- **Interfaces:** `F-FLANGE` and `F-PORT` fittings; `F-FILL` for deliveries; `S-PIN` sensors.
- **Simulation:** fluid stock in the network; deliveries by tanker; leaks fill the bund; water at the bottom of fuel
  tanks.
- **Look:** painted steel with ladders and labels in the design language.
- **Use:** filled, dipped and drawn from.
- **Vehicles:** W, G250 and G1M (bulk supply).
- **Phase:** 5 A.

### `fuel_dispenser`: fuel dispenser

- **Covers:** retail fuel dispensers with meters, pumps (or suction from a submersible pump), hoses and nozzles (with
  `fuel_nozzle`), high-flow truck dispensers, aviation refuelling cabinets, urea dispensers.
- **Parameters:** grades; hoses per side; flow (40 L/min car, 80 to 130 L/min truck); pump (in the dispenser or
  remote).
- **Stretch and snap:** snaps to models by hoses and grades.
- **Presets (4):** four-grade car dispenser, truck diesel dispenser, aviation cabinet, urea dispenser.
- **Options:** card terminal (a `screen` with a controller program for the economy).
- **Interfaces:** `F-FLANGE` from the tank line; `E-CONN` mains power; `D-ETH` to the station controller.
- **Simulation:** meters litres and charges money (plan, section 15); stops when the tank runs dry or the power fails.
- **Look:** dispenser with real displays.
- **Use:** the person fuels at it.
- **Vehicles:** W.
- **Phase:** 5 A.

### `ev_charger_station`: charging station

- **Covers:** AC wall boxes (7 to 22 kW, IEC 61851-1 mode 3 with Type 2 sockets), DC fast chargers (50 to 350 kW, mode
  4 with combined connectors per IEC 62196-3), their supply and metering.
- **Parameters:** type; power; connector; supply.
- **Stretch and snap:** snaps to the power classes.
- **Presets (4):** 7 kW wall box, 22 kW post, 50 kW DC charger, 150 kW DC charger.
- **Options:** card terminal; cable management.
- **Interfaces:** `E-MAINS` supply from a `distribution_box`; offers `E-EV` to the vehicle.
- **Simulation:** control pilot and proximity signalling to the vehicle's `charger_onboard` (AC) or battery
  management (DC); power limited by the supply and the vehicle; charges money.
- **Look:** in the design language with cable and holster.
- **Use:** plugged in by the person.
- **Vehicles:** W (the SUV charges here).
- **Phase:** 5 A.

### `mv_switchgear`: medium-voltage switchgear

- **Covers:** ring main units and secondary switchgear at 11 to 33 kV (IEC 62271-200 metal-enclosed, with switch
  disconnectors, circuit breakers, earthing switches), and the pole-top equipment of overhead networks: auto-reclosers,
  expulsion drop-out fuse cut-outs (IEC 60282-2), air-break switch-disconnectors and sectionalisers, and metal-oxide
  surge arresters (IEC 60099-4); substation transformers' HV terminals and packaged substations (with `transformer`).
- **Parameters:** voltage; panels (incomers, transformer feeder, breakers); protection (`protection_relay`); interlocks.
- **Stretch and snap:** panels snap to their widths and ratings.
- **Presets (7):** 11 kV ring main unit (two switches and a fused transformer feeder), 11 kV breaker panel, recloser,
  packaged substation 1,000 kVA 11 kV / 400 V, drop-out fuse cut-out set, pole-mounted air-break switch, 11 kV surge
  arrester set.
- **Options:** motorised operation; remote control (`D-ETH`).
- **Interfaces:** `E-BUS` cable terminations; `E-EARTH`; protection relay wiring.
- **Simulation:** in the AC phasor network: switching, faults, protection trips and reclosing; interlocks prevent
  earthing a live circuit; operating it wrongly is a hazard the game shows.
- **Look:** grey panels with mimic diagrams and operating handles.
- **Use:** switched by the person in missions (the airport blackout).
- **Vehicles:** W, G1M (connection to a site's MV board through its transformer).
- **Phase:** 6 A.

### `fence_barrier`: fence and barrier

- **Covers:** steel mesh fences, palisade fencing, timber fences, safety barriers (road restraint per EN 1317: steel
  beam and concrete), bollards, kerbs, traffic cones and water-filled barriers.
- **Parameters:** route (drawn); height; type; post spacing.
- **Stretch and snap:** route and height stretch freely; posts and panels repeat at their pitch.
- **Presets (8):** 2.4 m mesh fence, palisade, timber fence, steel beam barrier, concrete barrier, bollard, cone,
  water barrier.
- **Options:** gates (with `roller_door`).
- **Interfaces:** planted or bolted.
- **Simulation:** breakable structures (barriers absorb crash energy as tested in EN 1317); cones knocked over.
- **Look:** real profiles and posts.
- **Use:** bounds of places and roads.
- **Vehicles:** W.
- **Phase:** 5 A.

### `airfield_lighting`: airfield lighting circuit

- **Covers:** airfield ground lighting on series circuits: runway edge, threshold, end and approach lights, taxiway
  lights, PAPI units, isolating transformers, primary series cable and constant current regulators (CCR, 2.8 to 6.6 A
  steps per IEC 61822 and the circuit practice in ICAO Annex 14).
- **Parameters:** circuit (lights, isolating transformers, cable length); CCR rating (kVA, brightness steps); light
  type and colour.
- **Stretch and snap:** light positions repeat at their spacing (60 m runway edge); CCR sizes snap to ratings.
- **Presets (6):** runway edge light, threshold light, approach light bar, PAPI unit, isolating transformer, CCR 15
  kVA.
- **Options:** circuit selector cabinet.
- **Interfaces:** series cable (`E-CONN` plugs on the isolating transformers); CCR `E-MAINS` input from a
  `switchboard`; control `D-ETH` or `S-PIN` from the tower.
- **Simulation:** constant current in the series loop; an open circuit in an isolating transformer's secondary leaves
  the loop lit; insulation faults to earth; CCR load from the lights (the 1 MW set's airport mission depends on it).
- **Look:** flush and elevated lights in rows, glowing at night.
- **Use:** the airport's lighting for night flying and the blackout mission.
- **Vehicles:** W.
- **Phase:** 7 A.
