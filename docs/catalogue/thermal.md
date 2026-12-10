# Thermal

Radiators and heat exchangers, fans and blowers, thermostats, heaters and air conditioning. Heat moves only through
placed parts in the thermal and coolant networks (plan, 5.2). A heating and air-conditioning unit is a sub-assembly of
these modules (blower, evaporator, heater core, blend flaps), not one part.

### `heat_exchanger_finned`: finned heat exchanger

- **Covers:** air-cooled tube-and-fin and bar-and-plate cores: engine radiators (from small cars to 6 m² generator set
  radiators), charge-air coolers, hydraulic and transmission oil coolers, A/C condensers and evaporators, heater cores,
  battery coolers, intercooler cores.
- **Parameters:** core width, height and depth; tube rows and tube type; fin pitch (6 to 20 fins per inch) and type
  (louvred, plain, offset); tanks (plastic, aluminium, brass) with ports; material (brazed aluminium, copper-brass);
  pressure rating; role (sets the fluid and port standards).
- **Stretch and snap:** core width, height and depth stretch freely; fins and tubes repeat at their real pitch (more
  fins, never fatter ones); ports snap to hose and fitting sizes.
- **Presets (18):** pickup radiator 760 × 560 × 36 mm, pickup air-to-air intercooler, A/C condenser, charge-air cooler
  for 11 L, 250 kVA set radiator, 1 MW set radiator with pusher fans, hydraulic oil cooler for 20 t excavator, heater
  core, evaporator, aircraft oil cooler.
- **Options:** drain cock; integrated gearbox oil cooler; fan shroud mounts.
- **Interfaces:** offers ports per role (`F-SPIGOT`, `F-PORT`, `F-REFR`, `F-GAS` for charge air); accepts `M-MOUNT`
  isolators and a `fan` on its shroud.
- **Simulation:** effectiveness-NTU heat transfer from air flow (from fans and ram air through `grille_vent`) and
  coolant
  flow; fin fouling with dust and insects; leaks from corrosion and stone strikes; freezing when the coolant mix is
  weak.
- **Look:** fins at real density, brazed tube ends, tanks with crimped edges, debris in fouled cores.
- **Use:** cleaned with air; flushed; leaks patched or replaced.
- **Vehicles:** every vehicle with an engine, motors or a battery to cool.
- **Phase:** 2 A.

### `heat_exchanger_liquid`: liquid heat exchanger

- **Covers:** liquid-to-liquid and gas-to-liquid exchangers: brazed plate exchangers (battery chillers, oil coolers on
  engines), shell-and-tube exchangers (marine engine heat exchangers, generator set coolers), keel coolers, EGR coolers.
- **Parameters:** type; plate count or tube count and length; ports; materials.
- **Stretch and snap:** plate counts and tube counts whole; lengths free.
- **Presets (6):** engine oil cooler plate stack, battery chiller, marine heat exchanger, keel cooler, EGR cooler with
  bypass flap (Pickup).
- **Options:** zinc anodes (marine).
- **Interfaces:** `F-PORT`, `F-SPIGOT` on each circuit.
- **Simulation:** two-stream heat transfer; internal leaks mix the fluids (oil in coolant: a real failure); scaling and
  corrosion; an EGR cooler fouls with soot and loses effectiveness, and a cracked one leaks coolant into the intake.
- **Look:** plate stacks or tube shells with end caps.
- **Use:** anodes replaced.
- **Vehicles:** PU (EGR cooler), SUV, BT, G250, G1M, CR, EX, TR, FT.
- **Phase:** 2 A.

### `fan`: fan

- **Covers:** axial and mixed-flow fans: engine cooling fans (belt- and crank-driven with viscous, electromagnetic or
  hydraulic drives; electric 12/24 V fans 80 to 850 W), large generator set pusher fans (to about 2 m), load bank fans,
  enclosure and building fans; with shrouds and guards.
- **Parameters:** diameter; blade count, pitch and profile; hub; drive (direct, belt, viscous clutch, electromagnetic
  clutch, hydraulic motor, electric motor with its rating); shroud (ring, box) and guard.
- **Stretch and snap:** diameter and pitch stretch freely; blades whole; the fan curve follows the affinity laws; guards
  keep ISO 13857 openings.
- **Presets (12):** pickup electronically controlled viscous fan 550 mm, twin electric 300 mm, 1 MW set 1,800 mm
  pusher fan, load bank 900 mm, enclosure fan 250 mm.
- **Options:** reversible (cleaning); variable pitch.
- **Interfaces:** accepts a drive (`M-FLANGE`, `M-BELT`, motor shaft); offers mounting to a `heat_exchanger_finned`
  shroud.
- **Simulation:** fan curve against the system's resistance; viscous clutches slip by temperature (17.6a); blades crack
  from fatigue and fly; power drawn from its drive; noise from tip speed for the sound synthesis.
- **Look:** blades turning at simulated speed with motion blur, shroud, guard.
- **Use:** blades checked for cracks; clutch checked.
- **Vehicles:** every vehicle with an engine, G20, G250, G1M, W.
- **Phase:** 2 A.

### `blower`: blower

- **Covers:** centrifugal blowers: HVAC blowers (12/24 V, 150 to 400 W), seat and battery ventilation blowers, enclosure
  blowers, combustion air blowers in fuel-fired heaters, industrial fans.
- **Parameters:** wheel diameter and width; blade type (forward- and backward-curved); motor; scroll housing; speed
  control (resistor pack, PWM).
- **Stretch and snap:** wheel stretches freely; housing follows.
- **Presets (6):** car HVAC blower, truck cab blower, battery cooling blower, enclosure blower.
- **Options:** speed control module (a placed part).
- **Interfaces:** `F-GAS` duct flanges; `E-CONN`.
- **Simulation:** blower curve against ducts and filters; motor current by speed cubed (a car blower draws some 20 A at
  full speed); leaves in the inlet unbalance it.
- **Look:** scroll housing, wheel visible through the inlet.
- **Use:** replaced when noisy.
- **Vehicles:** PU, SUV, SC, CR, EX, TR, FT.
- **Phase:** 2 A.

### `thermostat`: thermostat

- **Covers:** wax-element coolant thermostats (opening 71 to 92 °C), with bypass, in housings or as inserts; oil and
  gearbox thermostats; electrically heated map-controlled thermostats.
- **Parameters:** opening temperature; valve diameter; bypass; housing ports.
- **Stretch and snap:** valve size snaps to the series; opening temperature to the common ratings.
- **Presets (6):** 82 °C insert, 88 °C with bypass, heavy-duty twin thermostat housing, oil thermostat.
- **Options:** heater element (map control).
- **Interfaces:** in a housing with `F-SPIGOT` ports.
- **Simulation:** wax expansion opening by temperature with lag; sticks open (cold running) or shut (overheating),
  both real failures.
- **Look:** brass valve and spring in cutaway.
- **Use:** replaced.
- **Vehicles:** every liquid-cooled engine, FT.
- **Phase:** 2 A.

### `air_damper`: air flap and louvre

- **Covers:** flaps and louvres in air paths: HVAC blend, mode and recirculation flaps, radiator shutters, generator set
  inlet and outlet louvres, building dampers.
- **Parameters:** outline (drawn in a duct or opening); blade count and type (single flap, parallel or opposed
  blades); actuation (`actuator_electric`, cable, gravity, thermostatic).
- **Stretch and snap:** outline stretches freely; blades repeat at their pitch.
- **Presets (6):** HVAC blend flap, recirculation flap, radiator shutter, generator louvre bank, gravity louvre.
- **Options:** seals; end switches.
- **Interfaces:** in a `duct` or opening; actuator linkage.
- **Simulation:** flow by blade angle; freezes shut in ice storms; louvres left shut overheat a set.
- **Look:** blades and linkage moving with the actuator.
- **Use:** checked for free movement.
- **Vehicles:** PU, SUV, SC, CR, EX, G250, G1M, TR (coach), W.
- **Phase:** 2 B.

### `ac_compressor`: refrigerant compressor

- **Covers:** belt-driven swash plate and scroll compressors with electromagnetic clutches (100 to 200 cm³/rev),
  electric scroll compressors on high voltage (traction batteries) or 24 V.
- **Parameters:** displacement; drive (belt with clutch, electric with inverter); refrigerant (R-1234yf, R-134a);
  control (variable displacement).
- **Stretch and snap:** displacement stretches within the frame.
- **Presets (4):** belt swash plate 160 cm³ (Pickup), electric scroll 33 cm³ 400 V (SUV), truck 200 cm³.
- **Options:** none.
- **Interfaces:** `M-BELT` with clutch or `E-PWR`; `F-REFR` ports.
- **Simulation:** refrigerant cycle with the condenser, expansion device and evaporator; slugging with liquid; seizes
  without oil; clutch slips when its coil voltage is low.
- **Look:** clutch plate engaging, refrigerant lines.
- **Use:** system serviced at its ports.
- **Vehicles:** PU, SUV, SC, CR, EX, TR (coach), FT, WL, AD.
- **Phase:** 2 B.

### `refrigerant_component`: refrigerant circuit component

- **Covers:** expansion devices (thermostatic expansion valves, orifice tubes, electronic expansion valves),
  receiver-driers, accumulators, pressure switches and transducers' bosses, service valves.
- **Parameters:** type; capacity; ports.
- **Stretch and snap:** snaps to capacity classes.
- **Presets (6):** block expansion valve, orifice tube, receiver-drier, accumulator, electronic expansion valve.
- **Options:** sight glass.
- **Interfaces:** `F-REFR`.
- **Simulation:** meters refrigerant to hold superheat; driers saturate with moisture, valves ice.
- **Look:** small blocks and cylinders on aluminium lines.
- **Use:** replaced when the circuit is opened.
- **Vehicles:** PU, SUV, SC, CR, EX, TR (coach), FT.
- **Phase:** 2 B.

### `heater_fuel`: fuel-fired heater

- **Covers:** diesel and petrol air and water heaters (2 to 12 kW) for cabs, engines, boats and generator enclosures.
- **Parameters:** type (air, water); output; fuel; voltage; controller.
- **Stretch and snap:** snaps to output classes.
- **Presets (3):** 2 kW air heater, 5 kW water heater, 10 kW water heater.
- **Options:** timer (a controller program).
- **Interfaces:** `F-PORT` fuel; `F-GAS` combustion air and exhaust; `F-SPIGOT` coolant (water type); `E-CONN`.
- **Simulation:** combustion heat into air or coolant; glow pin draw at start; soots up on short runs.
- **Look:** compact unit with exhaust and intake pipes.
- **Use:** run from a timer before a cold start.
- **Vehicles:** CR, EX, BT, G1M, TR.
- **Phase:** 5 B.

### `heater_electric`: electric heater

- **Covers:** PTC heaters (high voltage 3 to 7 kW for electrified cars, low voltage auxiliary), sheathed resistive
  heaters, heating mats and pads, anti-condensation heaters in enclosures and generators.
- **Parameters:** type; power; voltage; control (switch, PWM, thermostat).
- **Stretch and snap:** power and size stretch freely within the type.
- **Presets (6):** 5 kW HV PTC (SUV), 1 kW 12 V PTC, 100 W enclosure heater, generator anti-condensation heater.
- **Options:** thermostat.
- **Interfaces:** `E-PWR` or `E-CONN`; mounting.
- **Simulation:** resistance by temperature (PTC limits itself); heat into air or surface.
- **Look:** finned element block.
- **Use:** switched by its controller.
- **Vehicles:** SUV, G250, G1M, PU (cabin PTC heater), TR (coach), MK, W.
- **Phase:** 5 A.
