# Old game audit

An audit of the first game's 1,250 parts (85 files in its base content), done to learn what the catalogue must
replace and what it must never repeat. The old game is a reference only: nothing is copied from it. The numbers below
were counted by script from the part files and from where the old vehicles used each part; a part's "vehicle" is
taken from its id, name or file, and from the vehicle files and built-in rosters that placed it.

## Headline numbers

| Measure | Count |
| --- | ---: |
| Parts | 1,250 |
| Part files | 85 |
| Device types (behaviours) | 203 |
| Parts with no behaviour at all (shapes with mass) | 456 |
| Parts with a mesh / distinct meshes | 966 / 732 |
| Parts named for one vehicle (by id, name or file) | 616 (49%) |
| Parts named for or used by exactly one vehicle | 770 (62%) |
| Parts used by exactly one vehicle | 654 |
| Parts used by no vehicle at all | 419 (34%) |
| Parts used by two or more vehicles | 177 (14%) |
| Files that exist for one vehicle | 33 files, 512 parts |
| Left and right copies (mirror-image ids) | 181 |
| Size and style variant groups | 245 groups, 696 parts |
| Fixed-size parts in the groups below | 482 |
| Monolithic parts (several real units baked into one) | 112 |
| Fake or implied parts (magic, mass stand-ins, effect kits) | 61 (16 of them also monolithic) |
| Weird parts (one thing pretending to be another) | 12 |

Parts made for a single vehicle, by vehicle (named for it and used by it alone): SUV 129, crane 119, Pickup 114,
excavator 83, 1,250 kVA set 37, helicopter 33, 250 kVA set 27, small set 23, 300 kW load bank 12.

What it means: the old catalogue grew one vehicle at a time. Two parts in three were made for one vehicle, a third
were never used, and only one in seven was shared. Every new vehicle added another windscreen, another engine, another
set of lamps. The new catalogue has 333 families, and the coverage files (`coverage.md`, `coverage-heavy.md`) build all
thirteen planned vehicles from them with no special parts.

## Fixed-size groups and the family that replaces each

The owner's complaint: 28 window parts, 16 engines, 17 gearboxes, each a fixed size for one vehicle. Every group below
was a list of fixed parts; each is replaced by ONE stretchable family (plan, 18.1a and the README's "Modular and
stretchable, never fixed sizes"). Where an old group mixed different real machines (a car manual, an automatic
and a heavy compound gearbox, a pneumatic and a hydraulic cylinder), it is split by mechanism, never by size, and each
part is one family.

### Windows and glass (28 old parts): `glazing`

26 glass parts: windscreen_aircraft, boat_windscreen, window_frame_tumble, windscreen, windscreen_raked,
back_glass_raked, window_poly, window_armoured, crane_cab_windscreen, crane_op_rear_window, crane_op_windscreen,
door_glass, door_glass_privacy, door_glass_raked_left, door_glass_raked_right, window_frame, window,
suv_door_glass_front_left, suv_door_glass_front_right, suv_door_glass_rear_left, suv_door_glass_rear_right,
suv_hatch_glass, suv_quarter_glass_left, suv_quarter_glass_right, cab_corner_glass, windscreen_truck.

Replaced by `glazing`: an outline drawn on any body surface, its curvature taken from the surface, its thickness, plies
and tint real (laminated 4.5 to 6 mm windscreens, toughened 3.2 to 5 mm side glass, polycarbonate, armoured). The other
two parts in the old group were window_regulator (now `window_regulator`, stretching with the drop height) and
window_switch (now `toggle_switch`).

### Engines (21 old parts): `engine_piston`

14 piston engines: engine, engine_small, engine_race, engine_v8, engine_v8_supercharged, engine_truck, engine_aero,
engine_genset, engine_diesel_genset, engine_hybrid, engine_excavator, engine_crane, engine_diesel_genset_200,
engine_diesel_v12_38. Replaced by `engine_piston`: layout, cylinder count, bore, stroke, compression, valvetrain, fuel
and aspiration are dialled in, from a 0.5 L single to a 60 L V16; the limits are real (bore 50 to 270 mm, mean piston
speed, BMEP) and the builder says which one is hit. Turbochargers, superchargers, manifolds, flywheels and injection
pumps that the old engines carried inside are now their own modules (see "Monolithic parts").

6 gas turbines (turboshaft, turboprop, turbojet_small, turbojet, turbojet_afterburner, turbofan) become `gas_turbine`
(release B). The outboard becomes a sub-assembly (see below).

### Gearboxes (19 old parts): `gearbox_layshaft`, `gearbox_planetary_auto` and `gearbox_compound`

The owner decided (2026-12-11) that the stepped gearboxes are four families, because heavy trucks and machines build
their boxes and clutches differently from cars; the fourth, `gearbox_powershift`, replaces no old part.

Layshaft machines (7): gearbox_manual, gearbox_manual_sport, gearbox_sequential, gearbox_crawler, gearbox_dual_clutch,
gearbox_dual_clutch_sport, and the generic gearbox where used as a manual. Replaced by `gearbox_layshaft`: gear count
and every ratio dialled in, shift type (synchro, dog, dual clutch), sizes following the input torque; automated and
dual-clutch shifting through a `gearshift_actuator`.

Heavy compound boxes (2): gearbox_manual_truck and gearbox_crane. Replaced by `gearbox_compound`: splitter, main and
range sections dialled in (9 to 18 speeds), air range and splitter shifting or an automated `gearshift_actuator`, a
clutch brake, with the clutch released by a `clutch_actuator`; the crane's box gains its converter module as a
separate `torque_converter`.

Planetary automatics (6): gearbox_sport, gearbox_truck, gearbox_converter, gearbox_converter_truck,
gearbox_truck_converter, gearbox_8speed. Replaced by `gearbox_planetary_auto`: gear sets and clutch packs for 4 to 10
speeds; the torque converter or start clutch is its own module.

The other four: gearbox_cvt and gearbox_cvt_clutch become `gearbox_cvt`; transfer_case and transfer_case_full_time
become `transfer_case`.

### Wheels (26 old parts): `tyre`, on `wheel_rim` and `wheel_hub`

wheel, wheel_city, wheel_spare, wheel_trailer, wheel_rally, wheel_kart, wheel_truck, wheel_truck_twin, wheel_tractor,
wheel_tractor_front, wheel_crane, wheel_small, wheel_sport, wheel_coupe, wheel_offroad, wheel_desert, wheel_large,
wheel_pickup, wheel_suv, wheel_monster, wheel_buggy, wheel_buggy_rear, gear_nose, gear_main, gear_nose_retract,
gear_main_retract. Each was a tyre, rim and hub in one fixed size (the four aircraft gears also carried a leg and a
brake). Replaced by `tyre` (section width, aspect ratio and rim diameter dialled in to the ISO and ETRTO size series),
fitted on a `wheel_rim` (diameter, width, offset and bolt pattern) on a `wheel_hub`; the aircraft gears become
`landing_gear` legs carrying those three modules.

### Lamps (82 old parts): `lamp`

70 real lamps: nav_light_red, nav_light_green, nav_light_white, beacon_red, landing_light, lamp_shift, lamp_air,
lamp_fog, work_light, light_bar, fog_light, reversing_light, interior_light, strobe_light, beacon_blue, lamp_green,
lamp_amber, lamp_red, lamp_blue, lamp_white, genset_1250_emergency_light, genset_1250_batten, canopy_panel_lamp,
lamp_battery, lamp_oil, lamp_temp, lamp_fuel, lamp_engine, lamp_warning, lamp_high_beam, lamp_left, lamp_right,
headlight, headlight_halogen, tail_light, rear_fog_lamp, brake_light, side_marker, marker_light, indicator, beacon,
sidelight_port, sidelight_starboard, all_round_light, pk_headlamp_left, pk_headlamp_right, pk_high_stop_lamp,
pk_lamp_reverse_left, pk_lamp_reverse_right, pk_lamp_stop_left, pk_lamp_stop_right, pk_lamp_tail_left,
pk_lamp_tail_right, pk_lamp_turn_left, pk_lamp_turn_right, pk_rear_fog_lamp, searchlight, suv_brake_lamp_left,
suv_brake_lamp_right, suv_headlamp_left, suv_headlamp_right, suv_high_stop_lamp, suv_light_bar, suv_tail_corner_left,
suv_tail_corner_right, suv_tail_lamp_left, suv_tail_lamp_right, suv_turn_lamp_left, suv_turn_lamp_right,
headlamp_truck.

Replaced by `lamp`: the housing outline drawn on the body or panel, the functions inside it (low and high beam,
position, stop, turn, reverse, fog, marker, navigation) chosen with their real colours and photometry (UN ECE R48 and
the lamp regulations), the source (bulb or LED) with its current. Warning lamps on a dash become `indicator_lamp`;
beacons and strobes `beacon_lightbar`; work lights and searchlights `floodlight`. The other 12 "lamps" were trim (see
"Weird parts").

### Gauges (40 old parts): `gauge_analogue`

turn_coordinator, depth_readout, oil_temp_gauge, voltmeter_24v, air_pressure_gauge, tachometer_diesel, speedometer_mph,
airspeed_indicator, altimeter_ft, vertical_speed, speedometer, tachometer, gauge, gauge_large, altimeter, compass,
voltmeter, ammeter, traction_ammeter, charge_gauge, wattmeter, fuel_gauge, temp_gauge, voltmeter_small, ammeter_small,
oil_pressure, boost_gauge, speedometer_classic, tachometer_classic, speedometer_large, pressure_gauge,
temperature_square, load_gauge, speed_readout, rpm_readout, volt_readout, number_readout, small_readout, level_bar,
rpm_bar.

Replaced by `gauge_analogue`: diameter (52, 80, 100 mm and free), quantity, range, scale and face style dialled in; it
reads a sender or a bus value it is wired to. The digital readouts and bars become pages on a `screen`.

### Switches, buttons and knobs (61 old parts): `push_button`, `toggle_switch`, `rotary_control`

The old game had a part per colour and label: button, button_green, big_button, button_start, button_horn,
button_square_red, button_square_green, button_square_blue, button_square_white, dash_button, switch, dash_switch,
switch_hazard, switch_fog, switch_diff_lock, switch_lights, switch_ignition, switch_pump, switch_fan, switch_wipers,
rocker_red, rocker_green, rocker_black, rocker_power, rocker_beacon, knob, dash_knob, knob_fan, knob_large,
knob_heater, knob_throttle, key_switch, estop, window_switch, mirror_switch, pk_hazard_key, suv_hazard_strip,
steering_wheel_horn_pad, steering_wheel_key_cruise, steering_wheel_key_limiter, steering_wheel_key_mode,
steering_wheel_key_page, steering_wheel_key_resume, steering_wheel_key_set, and others.

Replaced by three families split by mechanism: `push_button` (momentary and latching keys of any outline, legend and
colour, e-stops), `toggle_switch` (rockers and toggles, any legend) and `rotary_control` (knobs, key switches,
selectors). Colour, legend and icon are options, never new parts. Levers, stalks and selectors (lever,
throttle_lever, gear_selector_console, column_selector, column_stalk, paddle_up, paddle_down, trim_wheel,
lock_lever_excavator, ph_twist_grip) become `lever`, `stalk` and `control_stick`.

### Screens (24 old parts): `screen`

attitude_indicator, screen, screen_small, screen_large, gear_display, speed_display, nav_screen, crane_cluster_display,
crane_lmi_display, genset_controller, ev_screen, ev_cluster, monitor_excavator, genset_touchscreen,
genset_1250_touchscreen, genset_200_touchscreen, loadbank_300_controller, heli_systems_display, heli_flight_display,
loadbank_controller, pickup_display_driver, pickup_display_centre, suv_display_centre, suv_display_driver.

Replaced by `screen`: diagonal and aspect ratio dialled in (3.5 to 24 in), touch or not, bezel style; what it shows is
its program and the pages it draws, not a new part. The controllers that the old screens hid inside them become
`controller` modules.

### Seats (17 old parts): `seat`

seat, passenger_seat, bucket_seat, passenger_bucket_seat, bench_seat, jump_seat, seat_aircraft,
seat_aircraft_passenger, boat_bench, seat_excavator, heli_seat, heli_seat_passenger, heli_bench, suv_seat,
suv_passenger_seat, suv_bench_seat, cab. Replaced by `seat`: width, depth, back height, adjustments and suspension
dialled in. The old driver seats also produced the pedals, steering, selector and key as signals; those are now placed
`pedal`, `steering_wheel`, `lever` and `rotary_control` modules.

### The other fixed groups

| Old group | Old parts | Replaced by |
| --- | --- | --- |
| Batteries (11) | battery_12v, battery_24v, battery_moto, battery_12v_225ah, battery_6v_7ah, battery_vrla_24v_18ah | `battery_lead_acid` (capacity, voltage and case dialled in; EN 50342 case sizes optional) |
| | battery_lipo, battery_pack_48v, battery_pack, traction_battery, hybrid_battery | `battery_lithium` (cells in series and parallel, chemistry, module layout) |
| Fuses (10) | fuse_blade_5, fuse_blade_10, fuse_blade_20, fuse_blade_30, fuse_blade, fuse_maxi_40, fuse_maxi_60, fuse_maxi, fuse_mega_100, genset_200_heater_fuse | `fuse` (form and rating chosen from the real series) |
| Breakers (12) | circuit_breaker_6a, circuit_breaker_16a, circuit_breaker_32a, circuit_breaker_3p_16a, circuit_breaker_3p_32a, circuit_breaker_3p_63a, mccb_400a_4p, mccb_630a_4p, acb_2000a_4p, rcd_30ma, rcd_30ma_3p, rcbo_16a | `breaker` (MCB, MCCB, ACB; poles, rating, curve, residual-current option) |
| Cylinders (11) | cylinder, cylinder_small, telescope_ram_crane, outrigger_ram_crane, outrigger_jack_crane, luffing_cylinder_crane, boom_cylinder_excavator, arm_cylinder_excavator, bucket_cylinder_excavator | `cylinder_hydraulic` (bore, rod, stroke and mountings dialled in) |
| | air_cylinder, air_cylinder_small | `cylinder_pneumatic` |
| Shafts (11) | shaft, shaft_heavy, shaft_tee, axle_shaft, prop_shaft, half_shaft, shaft_crane | `shaft` (length and diameter free, joints are `universal_joint` and `cv_joint` modules) |
| | flywheel, genset_flywheel, genset_1250_coupling, genset_200_coupling | `flywheel` and `flexible_coupling` modules |
| Fuel tanks (9) | fuel_tank, diesel_tank, jet_tank, jerrycan, fuel_tank_wing, fuel_tank_excavator, genset_base_tank, genset_1250_day_tank, genset_200_base_tank | `tank_liquid` (any drawn outline; the jerrycan becomes `portable_container`) |
| Radiators (7) | radiator, radiator_e_fan, radiator_crane, radiator_excavator, genset_200_radiator, genset_1250_radiator, battery_chiller | `heat_exchanger_finned` (core width, height and depth free; fans are `fan` modules) |
| Pipes (36) | air_line, air_line_16, air_line_22, air_elbow, air_elbow_16, air_elbow_22, air_tee, air_tee_16, air_tee_22, brake_line, brake_line_elbow, brake_tee, pipe, pipe_elbow, pipe_tee, boom_pipe_excavator, hydraulic_tee_crane | `tube` (routed by drawing; elbows and tees become bends and `fitting`s) |
| | brake_hose, vacuum_hose, vacuum_hose_elbow, coolant_hose, coolant_elbow, coolant_hose_heavy, coolant_elbow_heavy, coolant_tee, genset_1250_fuel_inlet | `hose` |
| | intake_duct, intake_elbow | `duct` |
| | exhaust_pipe, exhaust_pipe_63, exhaust_pipe_127, exhaust_elbow, exhaust_elbow_63, exhaust_manifold, genset_1250_bellows | `exhaust_pipe` (bellows as an option), `exhaust_manifold` |
| | rotary_union_crane | `rotary_union` |
| Mirrors (5) | door_mirror, pk_mirror_left, pk_mirror_right, suv_mirror_left, suv_mirror_right | `mirror` (arm and head outline drawn, mirrored for the other side) |
| Doors, bonnets, handles (12) | pickup_bonnet, suv_bonnet, suv_hatch, genset_door_front, genset_door_rear, genset_200_door | `closure_panel` (outline drawn on the body) |
| | door_handle, door_handle_inside, suv_door_handle_front_left, suv_door_handle_front_right, suv_door_handle_rear_left, suv_door_handle_rear_right | `handle_lock` |
| Hinges (11) | door_hinge, bonnet_hinge | `closure_hinge` |
| | boom_foot_pin_crane, boom_foot_pin_excavator, arm_pin_excavator, bucket_pin_excavator | `pin_joint` |
| | hinge, hinge_heavy, arm_pivot, roll_pivot, console_hinge_excavator | deleted: they moved by themselves (see "Fake and implied parts") |
| Brakes (14) | brake_disc_pickup_front, brake_disc_pickup_rear, brake_disc_suv_front, brake_disc_suv_rear, brake_disc_aircraft | `brake_disc` (diameter, thickness, vented or solid) |
| | brake_caliper_twin, brake_caliper_single, brake_caliper_suv_front, brake_caliper_epb, brake_caliper_aircraft | `brake_caliper` (piston count and sizes; parking actuator as an option) |
| | brake_drum_heavy, brake_drum_steer, brake_drum_crane_left, brake_drum_crane_right | `brake_drum` |
| Arms and knuckles (15) | control_arm, control_arm_lower_left, control_arm_lower_right, control_arm_crane, control_arm_lower_crane_left, control_arm_lower_crane_right, rear_link_lower_left, rear_link_lower_right, rear_link_upper | `control_arm` (pick-up points drawn, mirrored) |
| | knuckle_left, knuckle_right, knuckle_crane_left, knuckle_crane_right, hub_carrier_rear_left, hub_carrier_rear_right | `knuckle` |

### Body and shell files made for one vehicle

The biggest fixed groups were the body files: pickup_shell (65 parts), suv_body (63), crane_exterior (44), suv_cabin
(40), excavator_front (29), truck_cab (20), excavator_cab and excavator_upper (16 each), pickup_cabin (15), coupe_body
(11), genset_200_canopy (10), aircraft_body (9), genset_1250_container (8) and their neighbours: 33 files and 512 parts
that existed for one vehicle each, most of them shapes with mass and no behaviour (51 of the Pickup shell's 65).
They are replaced by the body designer (plan, 6.4): a shell is drawn as surfaces, and `panel_skin`, `closure_panel`,
`glazing`, `bumper_beam`, `grille_vent`, `trim_panel`, `deck` and `step` are drawn on it. The crane's eight side decks
(crane_deck_front_left to crane_deck_ring_right) become one `deck` family drawn eight times.

## Monolithic parts (112)

A part is monolithic when it bakes in several units that a mechanic would unbolt and replace separately (the
granularity rule, README "Modularity"). 112 old parts were; each becomes a sub-assembly of modules.

| Old parts | Count | What was baked in | Now |
| --- | ---: | --- | --- |
| Wheels and aircraft gears | 26 | tyre, rim, hub, bearing (and leg and brake) | `tyre` + `wheel_rim` + `wheel_hub` (+ `landing_gear`, `brake_disc`, `brake_caliper`) |
| Engines | 13 | turbocharger or supercharger, manifolds, flywheel, sump and oil pump, injection | `engine_piston` core + `turbocharger`/`supercharger`, `intake_manifold`, `exhaust_manifold`, `flywheel`, `injection_pump`, `fuel_injectors`, `pump_liquid` |
| Gearboxes with clutch or converter | 9 | friction clutch, dual clutch or torque converter | gearbox + `clutch_friction`, `clutch_wet` or `torque_converter` |
| Drone rotors | 8 | motor, controller, propeller | `motor_pm` + `motor_drive_lv` + `propeller` |
| Driver seats | 8 | pedals, steering, selector, key | `seat` + `pedal` + `steering_wheel` + `lever` + `rotary_control` |
| Radiators with fans | 6 | core, fans, chiller | `heat_exchanger_finned` + `fan` (+ `heat_exchanger_liquid`) |
| Shafts with joints, flywheel couplings | 6 | tube, universal or CV joints; flywheel, housing, coupling | `shaft` + `universal_joint`/`cv_joint`; `flywheel` + `flexible_coupling` |
| Motors with their load or controller | 7 | motor, inverter, reduction gear, fan or pump | `motor_pm`/`motor_induction` + `inverter_traction`/`vfd` + `gearbox_fixed` + `fan`/`pump_liquid` |
| Helicopter rotors | 4 | hub, blades, swashplate, governor | `rotor_hub` + `rotor_blade` + `swashplate` + `controller` program |
| Wings with surfaces | 4 | panel and aileron, flap, elevator or rudder | `wing` + `control_surface` |
| Turboshaft and turboprop | 2 | turbine, governor, reduction gearbox | `gas_turbine` + `controller` + `gearbox_fixed` |
| Winches | 2 | drum, motor, brake, rope, hook | `winch_drum` + `motor_dc` + `rope` + `hook` |
| Coilovers, sprung pivots | 4 | spring, damper, bump stop; hinge, spring and damper | `coil_spring` + `damper` + `bump_stop`; `pin_joint` + `torsion_bar` + `damper` |
| Controllers inside screens | 2 | governor or load moment computer, display | `controller` + `screen` |
| Outboard | 1 | engine, starter, ignition, fuel pump, cooling, clutch, gearcase, propeller | `engine_piston` + `starter_motor` + `ignition` + `pump_liquid` + `drive_leg` + `propeller_marine` |
| Water jet | 1 | engine, impeller unit | `engine_piston` + `waterjet` |
| Slewing ring | 1 | bearing, gearbox, brake | `slewing_ring` + `gearbox_planetary` + `motor_hydraulic` + brake |
| Travel and swing drives | 2 | motor, valves, brake, planetary final drive | `motor_hydraulic` + `valve_load_holding` + `gearbox_planetary` |
| Others | 6 | crane axle (axle, differential, hub reductions, power divider); hook block; idler with recoil; HVAC unit; washer bottle and pump; caliper with parking motor | `axle_beam` + `differential` + `gearbox_planetary`; sheaves + `hook`; `idler_recoil`; `blower` + `heat_exchanger_finned` + `air_damper`; `tank_liquid` + `pump_liquid`; `brake_caliper` + `actuator_electric` |

## Fake and implied parts (61)

Parts that did something no real part does, or stood in for a system that was not there (the owner's direction 1,
"Everything real"; `docs/audit/implied-systems.md` in the old game).

| Kind | Old parts | Count | Why it is fake | Now |
| --- | --- | ---: | --- | --- |
| Mass stand-ins | hub_upright, subframe_front, subframe_rear, steering_column, dash_beam, wiring_loom, carpet, headliner, door_card, sound_deadening, truck_frame_rail, trailer_main_beam, trailer_crossmember, trailer_floor, landing_legs, steer_axle (330 kg), drive_axle (650 kg), trailer_axle (400 kg) | 18 | boxes with a "typical" mass and no function: an axle that does not steer, a loom with no wires | the real families: `axle_beam`, `subframe`, `steering_column`, `cable` and `harness_covering`, `trim_panel`, `chassis_rail` |
| Ballast and filler | ballast, ballast_small, ballast_lead, block, block_light, block_concrete, foam_block | 7 | weight for tuning; the Pickup used 58 block_light parts as structure | `counterweight` where a real machine has one (cranes, excavators); flotation foam in `panel_sandwich`; otherwise nothing |
| Moved by themselves | hinge, hinge_heavy, turntable, steering_turntable, console_hinge_excavator, bonnet_hinge, door_hinge, arm_pivot, roll_pivot | 9 | turned "to their angle input" with no motor, or were driven by a latch, or held springs and dampers inside a hinge | a joint moves only when a placed actuator, cylinder, motor or hand moves it |
| Seats that made controls | the 8 driver seats | 8 | pedals, steering and selector existed only as signals from the seat | placed `pedal`, `steering_wheel`, `lever` |
| Implied networks | hydraulic_tank, hydraulic_tank_crane, hydraulic_tank_excavator, fire_pump, water_monitor, equipment_rack, wheel_trailer | 7 | tanks "together were the reservoir" with no return lines; a fire pump fed monitors with no pipes; a rack charged carried items by magic; a trailer wheel braked itself | `reservoir_hydraulic` with plumbed lines; `pump_liquid` with `hose`; chargers on `cable`; `trailer_coupling` overrun linkage |
| Effect kits | block_heater, battery_warmer, fuel_heater, grille_shutter, aux_heater | 5 | effects with no supply, element or flow ("on shore power") | `heater_electric` on a real inlet, `starting_aid`, `air_damper`, `heater_fuel` |
| Lumped loads | heater, load_bank | 2 | "a 2 kW load on the bus" with no element, fan or switching | `resistor_grid` elements, `fan`, `contactor` in a load bank sub-assembly |
| Bundles that hid a system | traction_motor (with its controller), water_jet (with its engine), outboard, turboshaft (with its governor), slewing_ring (with gearbox and brake) | 5 | also counted as monolithic | split into modules (above) |

## Weird parts (12)

Trim pretending to be lamps: suv_grille, suv_fascia_corner_left, suv_fascia_corner_right, suv_dash_band_centre,
suv_dash_band_driver_in, suv_dash_band_driver_out, suv_dash_band_left, suv_dash_band_right,
suv_door_card_front_left, suv_door_card_front_right, suv_door_card_rear_left, suv_door_card_rear_right. A grille and
door cards were made as lamps so they could glow. Now a `trim_panel` or `grille_vent` carries an `emitter` (ambient
light strip) as a real option, wired and fused like any lamp.

## Duplicates

- **Left and right copies (181 ids):** every mirrored pair (mirrors, lamps, arms, knuckles, door glass, decks) was two
  parts. Every new family mirrors: a part placed on one side can be mirrored to the other, and the pair stays linked
  while edited.
- **Variant groups (245 groups, 696 parts):** sizes and styles of one thing as separate parts (fuse_blade_5 to
  fuse_blade_30, button_square_red to button_square_white, wheel_city to wheel_monster). Each group is one family's
  parameters or one preset list.

## What the new catalogue never repeats

1. No part named for a vehicle. A vehicle is a tree of family instances (`coverage.md`); its look comes from its
   parameters, materials and drawn outlines.
2. No fixed sizes. Every family states what stretches and what snaps.
3. No behaviour without a mechanism. A thing moves, heats, charges or brakes only through placed modules.
4. No mass stand-ins and no ballast as structure.
5. No monoliths. A part is a separately replaceable real unit (README "Modularity").
6. No trim pretending to be something else.
