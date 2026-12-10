# Coverage: generating sets, heavy machines and the train

The continuation of `coverage.md`: the three generating sets with their load banks and cables, the five-axle crane,
the crawler excavator and the locomotive, each as a tree of sub-assemblies and modules, with a swaps check.

## Small generating set and load bank (G20)

A 20 kVA (16 kW prime) open-frame diesel set, 400/230 V 50 Hz at 1,500 rpm, with a 20 kW resistive load bank.

- **Skid and canopy**: `chassis_rail` ×2 (formed channel skid with fork pockets), `tank_liquid` (base tank 60 L,
  single skin), `mount_isolator` ×4, `panel_skin` and `closure_panel` ×2 (sound canopy with lockable doors, `latch`,
  `handle_lock`, `gas_strut_stay`), `trim_panel` (acoustic foam), `grille_vent` (intake and outlet), `lifting_point`
  (single top lifting eye).
- **Engine** (sub-assembly "1.6 L I3 IDI"): `engine_piston` (I3, 84 × 96 mm, 1.6 L, 22:1, pre-chamber, naturally
  aspirated), `injection_pump` (three-element inline with a mechanical flyweight governor, 6% droop), `fuel_injectors`
  ×3 (pintle), `starting_aid` (glow plugs), `starter_motor` (12 V 2 kW), `alternator_vehicle` (12 V 45 A),
  `air_filter`, `exhaust_manifold`, `silencer` (residential), `exhaust_pipe`, `heat_exchanger_finned` (radiator), `fan`
  (engine-driven pusher), `pump_liquid` (water pump), `thermostat`, `filter` ×2 (oil, fuel with water separator),
  `valve_line` (fuel shut-off solenoid), `sensor_pressure` (oil switch), `sensor_temperature` (coolant switch).
- **Generator**: `flywheel` (SAE 11.5 in), `flexible_coupling` (disc), `generator_synchronous` (20 kVA four-pole
  single-bearing, SAE J620 disc coupling to SAE J617 housing), `voltage_regulator` (analogue AVR).
- **Control and output**: `controller` (set controller program: start, stop, protection) with `screen` (small
  display), `push_button` (start, stop, e-stop), `breaker` (main 32 A four-pole), `breaker` (RCBOs ×3 for outlets),
  `plug_socket_mains` (16 A 230 V ×2, 32 A 400 V five-pin), `din_terminal` (output terminals), `earthing` (earth stud
  and electrode with a lead), `electrical_enclosure` (control box), `battery_lead_acid` (12 V 60 Ah), `fuse`,
  `relay` ×3 (start, glow, fuel), `cable`.
- **Load bank** (sub-assembly, on its own wheels): `resistor_grid` ×3 steps (5, 5 and 10 kW, three-phase star),
  `fan` (axial 450 mm on a `motor_induction` 0.37 kW), `contactor` ×4 (steps and fan), `breaker` (input 40 A),
  `controller` and `screen` (step control, volt and current readings via `instrument_transformer` and
  `power_meter`), `sensor_temperature` (exhaust air over-temperature), `sensor_flow` (air flow switch),
  `electrical_enclosure`, `plug_socket_mains` (32 A inlet), `wheel_hub` ×2 with `tyre` and `wheel_rim`, `handrail`.
- **Cables**: `cable` (H07RN-F 5 × 6 mm², 10 m) with `plug_socket_mains` plug and connector.

**Swaps.**

1. *Electronic governor:* `actuator_electric` on the injection pump's rack with a `controller` governor program and
   a `sensor_speed` (magnetic pickup on the flywheel teeth): isochronous control instead of droop.
2. *Bigger alternator for motor starting:* `generator_synchronous` 27 kVA frame on the same SAE coupling; the
   validator checks the engine's power against the new rating.
3. *Auto start on mains failure:* `transfer_switch` (40 A) with the set controller's mains sensing.

## 250 kVA generating set, 300 kW load bank and 400 A cable set (G250)

A 250 kVA (200 kW prime) canopied set at 1,500 rpm, 400/230 V, with a 300 kW load bank and a 400 A single-core cable
set (the owner's direction 4 in the project rules).

- **Base and canopy**: `chassis_rail` ×2 and `cross_member`s (fabricated base frame), `tank_liquid` (bunded base tank
  550 L double skin, with `sensor_level` and leak `sensor_presence`), `mount_isolator` ×6, canopy (sub-assembly:
  `panel_skin` 2 mm steel, `closure_panel` ×6 doors, `closure_hinge`, `latch`, `handle_lock`, `gas_strut_stay`,
  `trim_panel` acoustic lining 50 mm, `grille_vent` intake and outlet with `air_damper` gravity louvres,
  `lifting_point` ×4 and a central lifting frame), `step`.
- **Engine** (sub-assembly "11.1 L I6 TA"): `engine_piston` (I6, 123 × 156 mm, 11.1 L, 17:1, four valves, electronic
  unit injection), `turbocharger` (wastegated), `heat_exchanger_finned` (charge-air cooler stacked with the radiator),
  `fuel_injectors` ×6 (unit injectors), `controller` (engine control unit, isochronous governor), `starter_motor` (24 V
  7 kW), `alternator_vehicle` (24 V 70 A), `starting_aid` (intake grid heater 2.4 kW with its `relay` and `fuse`),
  `air_filter` (two-stage with pre-cleaner), `exhaust_manifold`, `exhaust_pipe` with bellows, `silencer` (critical),
  `heat_exchanger_finned` (radiator 1.2 × 1.1 m), `fan` (engine-driven pusher 900 mm with its guard), `pump_liquid`
  (water pump), `thermostat` ×2, `filter` ×3 (oil, fuel, water separator), `pump_liquid` (fuel lift, engine-mounted),
  `heater_electric` (jacket water heater 3 kW), `sensor_pressure`, `sensor_temperature`, `sensor_speed`.
- **Generator**: `flywheel` (SAE 14 in) in an SAE 1 housing, `flexible_coupling` (disc pack), `generator_synchronous`
  (250 kVA four-pole brushless, single-bearing, class H), `voltage_regulator` (digital AVR with PMG pilot exciter),
  `heater_electric` (anti-condensation).
- **Control and power**: `controller` and `screen` (set controller with synchronising, protection and the 21.5 in
  display), `breaker` (MCCB 400 A four-pole, LSI trip), `busbar_strap` (output busbars to the terminal box),
  `din_terminal`, `instrument_transformer` ×3 (CTs 400/5 A), `power_meter`, `protection_relay` (earth fault, reverse
  power, over/under voltage and frequency), `earthing` (earth bar, neutral-earth link `busbar_strap`), `switch_power`
  (battery isolator), `battery_lead_acid` ×2 (12 V 180 Ah in series, 24 V), `ac_dc_supply` (battery charger 24 V
  10 A), `plug_socket_mains` (auxiliary 230 V), `distribution_box` (auxiliary board), `push_button` (e-stops ×2),
  `lamp` (canopy lights), `connector_power` ×5 (single-pole 400 A panel sockets, coloured L1 brown, L2 black, L3 grey,
  N blue, PE green-yellow per IEC 60445).
- **Load bank 300 kW** (sub-assembly, containerised skid): `resistor_grid` ×7 steps (5, 10, 15, 20, 50, 100 and 100
  kW, three-phase star, open nichrome on ceramic), `fan` ×2 (800 mm axial on `motor_induction` 4 kW each, started by
  `contactor`), `contactor` ×9 (steps 160 to 250 A, fans), `breaker` (MCCB 630 A incomer), `busbar_strap`,
  `instrument_transformer` ×3, `power_meter`, `controller` and `screen` (21.5 in), `sensor_temperature` ×2 (element
  and exhaust air), `sensor_flow` (air flow), `ac_dc_supply` (24 V control supply), `connector_power` ×5 (single-pole
  400 A inlets), `electrical_enclosure`, `panel_skin` and `grille_vent` (housing with rain hood), `lifting_point` ×4.
- **400 A cable set**: `cable` ×5 (single-core 120 mm² flexible rubber, H07RN-F to EN 50525-2-21, 10 m each, rated
  about 400 A in free air and derated when coiled), `connector_power` ×10 (single-pole 400 A plugs and connectors,
  colour coded), `reel` or a basket (`interior_fitting` storage) on the set's skid.

**Swaps.**

1. *Parallel operation:* a second set and a `switchboard` with synchronising `breaker`s; the set controllers' load
   sharing program over `D-CAN` or `D-485`.
2. *Standby duty:* `transfer_switch` (400 A, open transition) and mains sensing; the engine heater keeps it ready.
3. *60 Hz:* the same `engine_piston` at 1,800 rpm (parameter) and the `generator_synchronous` reconnected for 480 V; the
   validator re-checks the fan's tip speed and the engine's power at the new speed.

## 1 MW generating set (G1M)

A 1,250 kVA (1,000 kW standby) containerised set at 1,500 rpm, 400 V, and the airport blackout mission's power source
(with an 11 kV step-up option).

- **Container**: 40 ft high-cube container (`section_formed` frame with corner castings `lifting_point` ×4 to ISO 1161,
  `panel_corrugated` walls, `deck`), `closure_panel` ×4 (personnel doors, end doors), `trim_panel` (acoustic lining
  100 mm), `air_damper` ×2 (intake and discharge louvre banks with `actuator_electric` ×2), `grille_vent`, `lamp`
  (LED battens ×6, emergency luminaires ×2 with their own `battery_lead_acid`), `fire_detection` and `extinguisher`
  (CO₂ flooding system with release and warning `audible_warning` and `beacon_lightbar`), `heater_electric`
  (anti-condensation).
- **Engine** (sub-assembly "38.8 L V12 TA"): `engine_piston` (60° V12, 150 × 183 mm, 38.8 L, 15:1, common rail),
  `turbocharger` ×2, `heat_exchanger_finned` ×2 (charge-air coolers, separate low-temperature circuit),
  `fuel_injectors` ×12, `injection_pump` (rail pump), `controller` (engine control unit), `starter_motor` ×2 (24 V 9
  kW), `battery_lead_acid` ×4 (12 V 225 Ah, two 24 V banks), `ac_dc_supply` ×2 (chargers), `alternator_vehicle`
  (24 V 140 A), `pump_liquid` (pre-lube 24 V 0.75 kW), `pump_liquid` ×2 (high- and low-temperature water pumps,
  gear-driven), `thermostat` ×4, `filter` ×6 (oil ×3, fuel ×2, water separator), `air_filter` ×2, `exhaust_manifold`
  ×2 (water-cooled), `exhaust_pipe` with bellows ×2, `silencer` ×2 (roof-mounted critical), `heater_electric` (9 kW
  jacket water heater with circulating `pump_liquid`), `sensor_pressure`, `sensor_temperature`, `sensor_speed` ×2.
- **Cooling**: remote roof radiator (sub-assembly: `heat_exchanger_finned` 3.2 × 2.4 m with HT and LT sections, `fan`
  ×6 on `motor_induction` 4 kW each, `vfd` or `contactor` per fan, `hose` and `tube` 100 mm).
- **Fuel**: `tank_liquid` (1,000 L bunded day tank), `pump_liquid` (24 V transfer pump 40 L/min with float
  `sensor_level`s), `valve_line` (fire valve, shut-off), `filter`, `coupling_fluid` (dry-break fill from the bulk
  `tank_stationary` 10,000 L).
- **Generator and switchgear**: `flywheel` (SAE 18 in) in an SAE 00 housing, `flexible_coupling`,
  `generator_synchronous` (1,250 kVA four-pole, two-bearing, PMG excitation), `voltage_regulator`, `breaker` (ACB 2,000
  A four-pole, LSIG trip, motor-operated), `switchboard` (output section with busbars, `instrument_transformer` ×6,
  `power_meter`, `protection_relay`), `busbar_strap`, `earthing` (neutral earthing link, earth bar), `controller` and
  `screen` (set controller with 21.5 in panel), `distribution_box` (auxiliary 400 V board for fans, heaters, lights),
  `connector_power` (single-pole 400 A outlets ×5 sets for cable connection) and a cable gland plate.
- **Step-up option**: `transformer` (1,250 kVA 0.4/11 kV Dyn11, oil-immersed, in its own skid), `mv_switchgear`
  (11 kV ring main unit), `cable` (11 kV XLPE), `protection_relay`.

**Swaps.**

1. *Prime instead of standby:* the same set derated to 1,100 kVA (parameter); the validator shows the engine's
  continuous rating.
2. *Remote radiator:* `heat_exchanger_finned` moved off the roof with longer `tube` runs and an extra `pump_liquid`;
   the pipe pressure drop is checked.
3. *Island synchronising:* two sets on a `switchboard` with synchronising breakers, as for the 250 kVA set.

## Five-axle all-terrain crane (CR)

A 60 t all-terrain mobile crane: carrier 12.8 L I6 turbo-diesel 400 kW, 7-speed automatic with a torque converter, 10
× 6 × 10 drive (five axles, three driven, all steered), hydropneumatic suspension, air brakes; superstructure driven
from the carrier engine through a PTO; 48 m five-section boom.

- **Carrier frame and body**: `girder_fabricated` (box frame in S700), `cross_member`s, `deck` ×8 (side decks,
  aluminium tread plate), `step` and `ladder` (access), `handrail`, `shield` (mudguards), `bumper_beam`,
  `closure_panel` (tool boxes), `counterweight` (carrier ballast option).
- **Outriggers** (sub-assembly ×4): `telescopic_section` (outrigger box in the frame and beam, 7.2 m spread),
  `cylinder_hydraulic` (beam extension), `cylinder_hydraulic` (jack, with `valve_load_holding`), `ground_pad`
  (float), `sensor_load` (jack pressure for outrigger load monitoring), `sensor_position` (beam extension).
- **Carrier cab**: `body_member` and `panel_skin`, `glazing`, `closure_panel` (door), `seat` ×2 (air suspension
  driver), `seat_belt`, `steering_wheel`, `steering_column`, `pedal` ×3 (accelerator, brake valve treadle, retarder),
  `stalk` ×2, `screen` (cluster), `rotary_control` (axle steering programme selector), HVAC sub-assembly,
  `mirror` ×4, `wiper_system`, `lamp`s.
- **Carrier engine**: `engine_piston` (I6, 135 × 150 mm, 12.8 L, common rail, four valves, engine brake by exhaust
  valve), `turbocharger` (variable geometry), `heat_exchanger_finned` (radiator, charge-air cooler), `fan` (viscous
  750 mm), `starter_motor` (24 V 7 kW), `alternator_vehicle` (28 V 150 A), `compressor_air` (gear-driven, 720 cm³),
  `pto` (engine and gearbox PTOs for the superstructure pumps), `aftertreatment` (DOC, DPF, SCR with urea
  `tank_liquid`), `exhaust_pipe`, `silencer`, `air_filter`, `filter`s, `controller`.
- **Driveline**: `torque_converter` with lock-up, `gearbox_planetary_auto` (7-speed), `retarder` (hydrodynamic on the
  gearbox output), `gearbox_layshaft` (drop box and off-road range, two-speed), `differential` (inter-axle, lockable),
  `shaft` ×6 with `universal_joint`s, driven axles ×3 (`axle_beam` with `differential` lockable and hub reductions
  `gearbox_planetary` ×2 each), steered non-driven axles ×2 (`axle_beam` steer), `wheel_hub` ×10, `tyre` ×10
  (445/95R25), `wheel_rim` ×10 (multi-piece 25-11.25/2.0).
- **Suspension and steering**: `hydropneumatic_strut` ×10 with `accumulator_hydraulic`s and lockout valves
  (`valve_directional`), `control_arm`s (axle location links), `steering_box` ×2 (front axles, hydraulic power) and
  rear-axle steering `cylinder_hydraulic`s on `valve_directional` (electro-hydraulic, speed dependent),
  `steering_linkage`, `sensor_position` (axle angles).
- **Air brakes** (sub-assembly): `compressor_air`, `air_processing_unit` (dryer, governor, four-circuit protection),
  `pressure_vessel` ×6 (reservoirs), `air_brake_valve` (foot brake valve, relay valves, park valve, trailer control
  valve), `brake_chamber` ×10 (spring brakes on driven axles), `slack_adjuster` ×10, `brake_drum` ×10 (with linings as
  **service inserts**), `air_brake_valve` ×6 (ABS modulator valves) with a `controller` ABS program, `tube` (polyamide
  air lines), `hose`.
- **Superstructure**: `slewing_ring` (2.0 m, external teeth), swing drive (`motor_hydraulic` + `gearbox_planetary` +
  spring-applied brake, ×1), `rotary_union` (hydraulic passages carrier to superstructure), `slip_ring` (power and
  data), `counterweight` (slabs to 12.6 t, self-rigging with `cylinder_hydraulic`s), `girder_fabricated` (turntable).
- **Boom** (sub-assembly "48 m boom"): `telescopic_section` ×5 (base, three intermediates, tip with head and four
  sheaves), `cylinder_hydraulic` (single telescoping cylinder with a pinning system, `actuator_electric` pins),
  `cylinder_hydraulic` (luffing, 250 mm bore), `valve_load_holding` ×2, `pin_joint` (boom foot pin), `cable_carrier`
  and `reel` (length sensor cable), `sensor_position` (boom angle, length), `sensor_load` (luffing cylinder
  pressures), `camera` (winch view), `beacon_lightbar` (boom tip obstruction light), `sensor_air_data` (anemometer at
  the
  tip).
- **Hoisting**: `winch_drum` ×2 (main and auxiliary, each with `motor_hydraulic` + `gearbox_planetary` + brake),
  `rope` ×2 (19 mm rotation-resistant 300 m; 13 mm aux), `sheave`s (head, hook block), hook block (sub-assembly:
  `sheave` ×5, `hook` 60 t with swivel, side plates `plate`), overhaul ball (`hook` 10 t with `counterweight`),
  `sensor_presence` (anti-two-block switches ×2), `sensor_speed` (drum rotation).
- **Superstructure hydraulics**: `pump_piston` ×2 (variable, load-sensing, 250 L/min), `pump_gear` (slew and
  auxiliary), `valve_directional` (proportional sections for hoist, aux hoist, luff, telescope, slew),
  `valve_pressure`, `manifold_block`, `reservoir_hydraulic` (400 L with return `filter` and breather),
  `heat_exchanger_finned` (oil cooler with `fan`), `hose`, `tube`, `accumulator_hydraulic` (pilot).
- **Crane cab**: `body_member` and `panel_skin` (tilting cab with `cylinder_hydraulic`), `glazing` (roof window,
  laminated),
  `seat` (operator with armrest consoles), `control_stick` ×2 (electronic joysticks), `screen` (load moment limiter
  display, cameras), `controller` (load moment limiter program reading the sensors and the outrigger configuration),
  `push_button` (e-stop, override key `rotary_control`), HVAC, `wiper_system`.
- **Electrical**: `battery_lead_acid` ×2 (12 V 225 Ah in series), `switch_power` (isolator), harness families,
  `distribution_box`es, controllers on `D-CAN` (engine, gearbox, ABS, steering, crane control, LMI), `lamp`s,
  `floodlight`s (work lights), `beacon_lightbar` ×2, `audible_warning` (horn, travel alarm), `camera` ×4.

**Swaps.**

1. *Longer boom:* a sixth `telescopic_section` (nesting is generated); the validator re-derives the load chart from
   the structure and the counterweight; a fly jib is a `lattice_section` sub-assembly on the head's jib pins.
2. *Separate superstructure engine:* an `engine_piston` (6.7 L) in the superstructure driving its own pumps; the
   carrier PTO is removed; the slip ring's power circuits change.
3. *Hydraulic winch motor size:* a larger `motor_hydraulic` on the winch's spline; the line pull and hoist speed
   change on the load chart; the valve section's flow must rise.
4. *Air brakes to a trailer dolly:* `air_coupling_trailer` pair and a trailer control valve (`air_brake_valve`).

## Crawler excavator (EX)

A 20 t hydraulic crawler excavator: 6.7 L I6 turbo-diesel 125 kW at 2,000 rpm, twin swash plate pumps, 5.7 m boom,
2.9 m arm, 1.0 m³ bucket, 600 mm triple-grouser shoes.

- **Undercarriage** (sub-assembly ×2 sides): track frame (`girder_fabricated`), `track_chain` (49 sealed links, 190 mm
  pitch, 600 mm shoes), `sprocket` (21 teeth, segmented), `idler_recoil` (front idler with grease adjuster and recoil
  spring), `track_roller` ×7 (lower), `track_roller` ×2 (carrier), travel drive (`motor_hydraulic` two-speed axial
  piston + `gearbox_planetary` final drive + spring-applied brake + `valve_load_holding` counterbalance), `shield`
  (track guards), and the centre frame (`girder_fabricated`) with `rotary_union` (centre joint, six passages) and
  optional `blade` with `cylinder_hydraulic` ×2.
- **Upper structure**: revolving frame (`girder_fabricated`), `slewing_ring` (1.35 m, 92 internal teeth), swing drive
  (`motor_hydraulic` with crossover reliefs `valve_pressure` + `gearbox_planetary` + brake), `counterweight` (3.8 t
  cast), `closure_panel` ×4 (engine hood, side doors with `gas_strut_stay`), `deck` (walkways), `handrail`, `step`.
- **Engine** (sub-assembly "6.7 L I6 TA"): `engine_piston` (I6, 107 × 124 mm, 6.7 L, common rail), `turbocharger`,
  `heat_exchanger_finned` ×3 (radiator, charge-air cooler, hydraulic oil cooler, side by side), `fan` (hydraulic
  drive with `motor_hydraulic`, reversible), `starter_motor` (24 V 4.8 kW), `alternator_vehicle` (24 V 70 A),
  `aftertreatment` (DOC, SCR with urea `tank_liquid`), `air_filter` (two-stage), `exhaust_pipe`, `silencer`,
  `filter`s, `controller` (engine control unit with power modes).
- **Hydraulics**: `pump_piston` ×2 (106 cm³ swash plate, negative flow control), `pump_gear` (pilot 30 L/min),
  `gear_pair` (pump drive), main control valve (`manifold_block` with `valve_directional` sections ×9: boom ×2, arm ×2,
  bucket, swing, travel ×2, option; `valve_pressure` main relief 343 bar and port reliefs; boom and arm regeneration
  and holding `valve_load_holding`), `reservoir_hydraulic` (135 L with return `filter` and breather),
  `accumulator_hydraulic` (pilot), `hose` (2SN and 4SH), `tube`, `fitting`, `quick_coupler_hydraulic` (attachment
  lines).
- **Front** (sub-assembly "digging front"): boom (`girder_fabricated` 5.7 m box), arm (`girder_fabricated` 2.9 m),
  `cylinder_hydraulic` ×2 (boom, 120 mm bore), `cylinder_hydraulic` (arm, 140 mm), `cylinder_hydraulic` (bucket, 120
  mm), `pin_joint` ×8 (foot, boom-arm, arm-bucket, link pins, with grease points), bucket linkage (`linkage_rod` H-link
  and side links), `quick_coupler` (hydraulic pin-grabber with safety lock), `bucket` (1,000 mm, 0.9 m³),
  `ground_engaging_tool` (teeth ×5, side cutters), `hose` runs with `route_support`, `lamp` (boom work light
  `floodlight`), `sensor_position` (boom, arm, bucket angles for grade control option).
- **Cab**: ROPS and FOPS cab (`tube_structural` and `body_member` to ISO 12117-2 and ISO 10262), `glazing` (front
  sliding upper window,
  laminated lower), `closure_panel` (door), `seat` (air suspension with armrest consoles), `control_stick` ×2 (pilot
  joysticks: hydraulic pilot `valve_directional` heads), `lever` ×2 (travel levers) with `pedal` ×2, `lever`
  (pilot lock, through a `valve_directional` solenoid), `screen` (7 in monitor), `rotary_control` (throttle dial, key),
  `camera` ×2 (rear, right), HVAC, `wiper_system`, `beacon_lightbar`, `audible_warning` (horn, travel alarm).
- **Fuel and electrics**: `tank_liquid` (400 L), `filler_neck`, `pump_liquid` (refuelling pump option),
  `battery_lead_acid`
  ×2 (12 V 100 Ah in series), `switch_power` (isolator), harness families, `distribution_box`, `controller`s on
  `D-CAN` (engine, pump and valve controller, monitor).

**Swaps.**

1. *Hammer instead of bucket:* `hydraulic_hammer` on the same `quick_coupler` pattern; the attachment lines are
   connected with `quick_coupler_hydraulic`s and the option valve section is set to one-way flow with its relief.
2. *Long reach front:* longer boom and arm (`girder_fabricated` stretched) with a smaller bucket; the validator
   checks tipping over the side and the counterweight.
3. *Rubber tracks:* `track_rubber` on the same sprocket pitch with a matching roller set (a smaller machine class in
   practice; the validator refuses rubber tracks above their load rating).
4. *Tilt rotator:* a `quick_coupler` tilt rotator sub-assembly with its `slewing_ring`, `motor_hydraulic` and
   `cylinder_hydraulic`s, fed through two extra lines and a `rotary_union`.

## Diesel-electric locomotive (TR)

A Co-Co diesel-electric freight locomotive: a 59.6 L V16 four-stroke (158 × 190 mm) at 1,800 rpm, about 2 MW (BMEP
about 22 bar), a traction alternator, a DC link and six AC traction motors; standard gauge, about 120 t.

- **Body and frame**: underframe (`girder_fabricated`), `shell_frame` and `panel_skin` (hood body with roof hatches
  `closure_panel`), `coupler_rail` ×2 (automatic couplers with draft gear), `step` and `handrail`s, `glazing` (cab
  windscreens, armoured), `shield` (pilot / obstacle deflectors), `plate_marking` (numbers).
- **Bogies** (sub-assembly ×2): `bogie_frame` (three-axle fabricated), `wheelset` ×3 (1,000 mm wheels), `axlebox` ×6
  (roller bearing), primary `coil_spring` ×12, secondary `coil_spring` ×8 (tall flexible coils) with `damper`s
  (vertical,
  lateral, yaw), traction motors (`motor_induction` ×3, axle-hung on `bearing_plain` nose suspension, each with a
  `gear_pair` 17:90), `brake_rigging` (tread brakes with `brake_chamber` brake cylinders), `sander` ×4 with
  `pressure_vessel` sand boxes, `sensor_speed` ×3.
- **Prime mover** (sub-assembly "59.6 L V16"): `engine_piston` (45° V16, 158 × 190 mm, four valves, common rail,
  1,800 rpm), `turbocharger` ×4 (two stages), `heat_exchanger_finned` (charge-air coolers), `fuel_injectors` ×16,
  `injection_pump` ×2 (rail pumps), `starter_motor` ×2 (or the alternator motoring option), `air_filter` (inertial and
  panel), `exhaust_manifold` ×2, `silencer` (roof), `pump_liquid` ×3 (water ×2, pre-lube), `filter`s, `controller`.
- **Power train**: `generator_synchronous` (traction alternator 2.3 MVA, 0.9 to 1.8 kV, with its rectifier as
  `inverter_traction` in diode-front mode), `inverter_traction` ×6 (one per motor, from the DC link), `resistor_grid`
  (dynamic brake grids 3 MW with `fan`s on `motor_induction` blowers), `contactor`s, `busbar_strap`,
  `generator_synchronous` (auxiliary alternator), `vfd` ×4 (radiator fans and traction motor blowers), `controller`
  (traction control program with wheel-slip control).
- **Cooling**: roof radiators (`heat_exchanger_finned` ×4, `fan` ×2 on `motor_induction` with `vfd`), `tank_liquid`
  (expansion), `hose`, `tube`.
- **Air system**: `compressor_air` (motor-driven, `motor_induction`), `air_processing_unit` (dryer), `pressure_vessel`
  ×2 (main reservoirs 1,000 L), `air_brake_valve` (driver's automatic and independent brake valves, distributor,
  relay valves), `tube` (brake pipe and main reservoir pipe with `hose` couplings between vehicles,
  rail brake hose couplings as an option of `air_coupling_trailer`), `audible_warning` (air horns).
- **Fuel**: `tank_liquid` (6,000 L underframe tank), `filler_neck` ×2, `pump_liquid` (fuel transfer), `sensor_level`.
- **Cab**: `seat` ×2, controls desk (`lever` throttle notch handle, `lever` reverser, `lever` ×2 brake handles,
  `push_button` (horn, sand, alerter), `screen` ×2, `gauge_analogue` (brake pipe and reservoir pressures)),
  `radio`, `antenna`, `gnss_receiver`, `camera` (forward), `lamp` (headlights, ditch lights, marker lamps),
  HVAC, `wiper_system`, `extinguisher`, `controller` (vigilance and train protection program).
- **Electrical**: `battery_lead_acid` (74 V or 110 V bank, 450 Ah), `ac_dc_supply` (battery charger), `breaker`s,
  `relay`s, harness families, `D-CAN` and `D-ETH` train bus, multiple-unit jumper `connector`s.
- **Rail**: runs on `rail_track`; couples to wagons (wagons are `bogie_frame`, `wheelset`, `axlebox`, `coupler_rail`,
  `brake_rigging` and a body).

**Swaps.**

1. *Electric locomotive (pantograph variant):* remove the prime mover, traction alternator and fuel; fit `pantograph`
   ×2, a vacuum `breaker` (25 kV), `transformer` (25 kV to traction windings, oil cooled with `pump_liquid` and
   `heat_exchanger_finned`), `inverter_traction` ×2 as four-quadrant line converters into the same DC link; the six
   traction inverters and motors stay. Regenerative braking returns power to the `overhead_line`.
2. *Different gear ratio:* `gear_pair` 18:85 for higher speed; the validator shows the new top speed and the
   tractive effort curve.
3. *Bo-Bo:* two-axle bogies (`bogie_frame` variant) with four motors; the axle load is checked against the track's
   limit.
