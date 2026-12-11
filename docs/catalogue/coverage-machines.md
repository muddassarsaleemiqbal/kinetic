# Coverage: farm and construction machines, and maker projects

The third coverage file, after `coverage.md` and `coverage-heavy.md`. It covers the machines of plan §23.2 and the
shop-bought projects of plan §24:

- a 150 hp farm tractor with its six implements;
- a backhoe loader, a wheel loader, a bulldozer, an articulated dump truck, a telehandler, and a towed screw
  compressor with its tools;
- five maker projects: a workshop's wiring, an off-grid solar set, a log splitter, a compressor with its air lines,
  and a braked trailer's brakes and lights.

Each machine is a tree of sub-assemblies and modules built only from the catalogue's families, with no special
parts. The PTO, hitch and implement families are in `pto.md`, `farm.md` and `towing.md`. Swap checks follow each
machine. Numbers are those of real machines of the class. Where a figure depends on a model, it is given as
"about", and the validator checks it against the parts as built.

## Farm tractor, about 150 hp (FT)

A four-wheel-drive row-crop tractor of about 110 kW. It weighs about 7.0 t unballasted, with a gross mass of
12.5 t, and runs at 40 km/h (50 km/h where registered).

**Transmission choice (confirmed by the owner, 2026-12-11).** A full powershift, 18 forward and 6 reverse, with a power shuttle and no torque converter.
Every step shifts under load through wet clutches. There is no slip loss in steady PTO and draft work, which is
what a tractor does for most of its hours. It also reuses `gearbox_powershift`, which the backhoe loader, the wheel
loader and the articulated dump truck share. The power-split CVT (`gearbox_power_split`) is the realistic upgrade,
and it is swap 1. Renius (*Fundamentals of Tractor Design*, Springer 2020, ch. 6) gives both designs' efficiency
maps. The powershift is the simpler one to build and to understand first.

- **Frame and front axle**:
  - `chassis_rail` ×2: cast front frame and engine rails, the engine and transmission forming the stressed spine;
  - `axle_beam`: driven steer axle on a central pivot, ±10° oscillation, with `differential` (limited slip),
    `gearbox_planetary` ×2 (outboard final drives), `knuckle` ×2 and steering cylinders (`cylinder_hydraulic` ×2);
  - `hydropneumatic_strut` ×2: front axle suspension, about 90 mm travel, with `accumulator_hydraulic` ×2 and a
    level-control `valve_directional`.
- **Engine** (sub-assembly "6.7 L I6 tractor"):
  - `engine_piston`: I6, 107 × 124 mm, 6.7 L, 17.3:1, four valves, common rail, 110 kW at 2,100 rpm, about
    680 N·m at 1,500 rpm (36% torque rise);
  - `turbocharger` (variable geometry), `heat_exchanger_finned` ×3 (radiator, charge-air cooler, oil cooler),
    `fan` (viscous, about 700 mm), `fuel_injectors` ×6, `injection_pump` (common-rail high-pressure pump);
  - `controller` (engine control unit, an all-speed governor with a constant-speed mode for the PTO),
    `aftertreatment` (DOC, DPF and SCR) and `tank_liquid` (DEF 30 L), `tank_liquid` (diesel 300 L);
  - `air_filter` (two-stage), `starter_motor` (12 V 4 kW), `alternator_vehicle` (12 V 200 A), `starting_aid` (intake
    grid heater), `battery_lead_acid` ×2 (12 V 140 Ah), `filter` ×3, `pump_liquid`, `thermostat`, `silencer`,
    `exhaust_pipe`.
- **Transmission and rear axle**:
  - `flywheel` and `flexible_coupling` (torsional damper), then `gearbox_powershift` (the "18F/6R with power shuttle"
    preset): four powershift ranges by wet clutches in three synchronised groups, with an electronic shift
    `controller` that keeps the engine speed as the load changes;
  - rear axle: `differential` (wet-plate locking), `brake_multidisc` ×2 (wet service brakes in oil), `gearbox_planetary`
    ×2 (final drives), `shaft` ×2 (half-shafts), `wheel_hub` ×2 (bar axles for track width);
  - four-wheel drive: `clutch_wet` (front drive engagement, spring-applied so it is engaged when parked) and `shaft`
    with `universal_joint`s to the front axle; the front `differential` lock is a second `clutch_wet`;
  - `sensor_speed` ×3 (engine, gearbox output, wheel) and `sensor_ranging` (radar true ground speed for wheel-slip
    control).
- **PTOs**:
  - rear `pto_tractor` (540, 540E, 1,000 and 1,000E, exchangeable shaft ends of ISO 500-1 types 1 and 3), engaged by
    a modulated `clutch_wet` with a `brake_multidisc` PTO brake, with fender switches (`push_button`);
  - front `pto_tractor` (1,000 rpm, ISO 8759-1), its own `clutch_wet`, driven off the crankshaft nose through a
    `shaft`;
  - guards: `shield` (ISO 5674 master shield, front and rear).
- **Rear hitch** (sub-assembly "Category 3 hitch with EHR"):
  - `hitch_link` (category 3 set with hooks, a hydraulic top link, telescopic stabilisers, a levelling lift rod);
  - lift cylinders `cylinder_hydraulic` ×2 (external assistor rams, 90 mm bore) on the rockshaft (`shaft` in
    `bearing_plain`s): about 7,000 kg lift at the hooks through the full range;
  - electronic draft and position control: `controller` (hitch program: position, draft, mixed, slip limit and
    transport damping), `sensor_load` ×2 (draft-sensing load pins at the lower-link pivots), `sensor_position`
    (rockshaft angle), the radar above for slip, `valve_directional` (hitch control valve, the EHR preset), external
    up and down `push_button`s on both fenders.
- **Front hitch and loader frames**: `hitch_link` (folding front linkage arms category 2) with `cylinder_hydraulic`
  ×2, about 3,500 kg lift; `bracket` ×2 (front loader mounting frames).
- **Hydraulics**:
  - `pump_piston`: load sensing, 71 cm³/rev, about 150 L/min at 200 bar; `pump_gear` (steering and charge, 22 cm³/rev);
  - `valve_flow` (LS priority to steering), `steering_unit_hydrostatic` (load reaction, 160 cm³/rev);
  - `valve_directional` ×4 (electrohydraulic remote spools, the tractor EHS preset, each with float, detent and timer),
    `quick_coupler_hydraulic` ×8 (ISO 5675 pairs) plus power beyond (pressure, LS and free return to ISO 16028),
    `quick_coupler_hydraulic` (the multi-coupler for the loader);
  - `reservoir_hydraulic` (the transmission housing, common oil, 60 L drawable), `filter` ×2 (suction and pressure),
    `heat_exchanger_finned` (in the cooling pack), `hose`, `tube`, `fitting`.
- **Trailer brakes**: `valve_brake_hydraulic` (two-line hydraulic trailer brake valve to EU 2015/68) with
  `quick_coupler_hydraulic` (control and supplementary lines); and air: `compressor_air` (engine-driven single
  cylinder), `air_processing_unit`, `pressure_vessel` (20 L), `air_brake_valve` (trailer control),
  `air_coupling_trailer` (red and yellow).
- **ISOBUS and guidance**: `controller` (tractor ECU, the ISOBUS gateway on `D-CAN` at 250 kbit/s), `connector_power`
  (ISO 11783 implement socket at the rear, ISO 12369 cab socket), `screen` (12 in universal terminal), `gnss_receiver`
  (RTK, on the cab roof), `valve_directional` (electrohydraulic steering valve for automatic steering),
  `sensor_position` (steer angle).
- **Cab** (sub-assembly "four-post cab"): `tube_structural` (ROPS frame to OECD Code 4), `body_member`, `glazing`,
  `closure_panel` ×2 (doors, `closure_hinge`, `latch`, `gas_strut_stay`), `seat` (air suspended, swivel) with
  `seat_belt`, `steering_wheel` on `steering_column` (tilt and telescopic), `control_stick` (armrest multifunction
  lever), `lever` (hand throttle, park lock), `pedal` ×4 (clutch, split brakes ×2, foot throttle), `screen`,
  `rotary_control`, `toggle_switch`, `ac_compressor` and `refrigerant_component`s, `heat_exchanger_liquid` (heater),
  `blower`, `wiper_system`, `mirror` ×2, `radio`, `interior_fitting`.
- **Lighting**: `lamp` (road lights), `floodlight` ×12 (LED work lights), `beacon_lightbar`, `indicator_lamp`.
- **Wheels and ballast**: `tyre` 650/65R38 rear and 540/65R28 front (liquid ballast option in the rears), `wheel_rim`
  ×4, `counterweight` (900 kg front weight on the front hitch; 4 × 300 kg rear wheel weights).
- **Front loader** (sub-assembly "tractor loader", on and off in two minutes):
  - `girder_fabricated` ×2 (booms with a cross tube), `bracket` ×2 (mast and parking stands);
  - `cylinder_hydraulic` ×2 (lift) and ×2 (tilt), `linkage_rod` ×4 (mechanical self-levelling parallel linkage);
  - `quick_coupler` (front loader carrier), `bucket` (tractor loader, 2.2 m, 0.9 m³), `forks` (bale spike);
  - `accumulator_hydraulic` (shock damping), `quick_coupler_hydraulic` (multi-coupler), `hose`;
  - driven from the cab `control_stick` through a remote `valve_directional`: about 2,400 kg lift to 4.2 m.

**Swaps.**

1. *Power-split CVT:* `gearbox_power_split` replaces `gearbox_powershift` on the same flywheel housing and the same
   rear axle input. The controller keeps the engine on its best fuel line for the chosen ground speed, and the
   validator checks the variator's power against the engine.
2. *Category 4 hitch:* `hitch_link` category 4 and bigger lift cylinders. The validator refuses it on this rockshaft:
   the lift arms' pins are category 3, and the 7 t rating would be exceeded by a category 4 implement's mass.
3. *Air trailer brakes only (export):* remove `valve_brake_hydraulic` and keep the air set. Each trailer then needs
   air brakes, and a hydraulically braked trailer is refused at hitch-up with the missing line named.

## Farm implements (FI)

Six implements, each its own build, which hitch to the tractor through real links, shafts, couplers and sockets.
Their draft and power come from the soil and crop models in `farm.md` (ASABE D497).

### Reversible mouldboard plough, 5 furrows

- **Headstock and frame**: `hitch_link` (category 3 balls and pins), `pin_joint` (turnover shaft in
  `bearing_rolling`s), `girder_fabricated` (main beam 180 × 180 mm), `bracket` ×5 (leg brackets).
- **Bodies**: `plough_body` ×10 (five per side, 40 cm cut, the general-purpose preset with bar points and skimmers),
  `disc_tool` ×2 (disc coulters on the last bodies), each leg with non-stop hydraulic reset (`cylinder_hydraulic` ×10
  on `accumulator_hydraulic` ×2, about 1,000 kg release at the point).
- **Turnover and width**: `cylinder_hydraulic` (turnover ram, double-acting), `manifold_block` (sequence valve that
  centres and then turns), `cylinder_hydraulic` (furrow width 33 to 50 cm), `quick_coupler_hydraulic` ×4.
- **Depth wheel**: `wheel_hub`, `tyre` (10.0/75-15.3) and `wheel_rim`, with a combined depth and transport arm.
- **Draft**: about 35 kN at 25 cm and 7 km/h in medium soil (2.0 m wide), about 70 kW at the drawbar. The tractor's
  hitch controller holds the draft by changing depth.

### Rotary disc mower, 3.2 m

- `cutterbar_rotary` (eight discs with two knives each, the 3.2 m preset), `gearbox_fixed` (mower input angle drive,
  1,000 rpm), `pto_driveline` (size 4 with a `torque_limiter`, the friction preset, and a `clutch_overrunning`
  coupler), `belt_drive` (four-band to the bar for shock).
- Suspension and fold: `spring_mechanical` ×2 (ground pressure springs, about 80 kg on the skids),
  `cylinder_hydraulic` (lift and transport fold), a breakaway `pin_joint` with `spring_mechanical` release,
  `hitch_link` (category 2 pins with category 3 sleeves), `fabric_cover` (guard curtains), `shield`.
- About 40 kW at the PTO.

### Round baler, fixed chamber 1.25 × 1.2 m

- **Intake**: `crop_pickup` (2.2 m, five tine bars, cam track), `crop_rotor` (rotor cutter with 17 knives),
  `crop_roller` ×18 (fixed chamber rollers), `net_wrap_unit`.
- **Drive**: `pto_driveline` (wide-angle CV at the tractor end), `torque_limiter` (cam type), `gearbox_fixed` (baler
  main gearbox, 540 rpm in), `chain_drive` ×3 (roller drives, 16B duplex).
- **Hydraulics and control**: `cylinder_hydraulic` ×2 (tailgate), `sensor_pressure` (density), `sensor_position` ×2
  (tailgate and bale shape), `controller` (ISOBUS implement ECU), `connector_power` (ISO 11783 plug).
- **Chassis**: `axle_beam` (dead tube), `wheel_hub` ×2, `tyre` 500/55-20, `brake_drum` ×2 with
  `valve_brake_hydraulic` (trailer brakes), `pin_coupling` (drawbar eye), `jockey_leg`, `lamp`.
- About 50 kW at 540 rpm.

### Power harrow, 3.0 m

- `rotary_harrow_beam` (12 rotors, 3.0 m, its 24 blade tines as **service inserts**), `gearbox_fixed`
  (power harrow input, 1,000 rpm with exchangeable gears), `pto_driveline` with `torque_limiter` (friction), the
  `packer_roller` (cage roller, depth on pins), `hitch_link` (category 3), `spring_mechanical` (stone release on the
  levelling board).
- About 75 kW. It hitches and runs with the tractor's PTO and position control.

### Trailed sprayer, 3,000 L and 24 m

- **Liquid system**: `tank_liquid` ×3 (main 3,000 L polyethylene, rinse 300 L, hand wash 15 L), `pump_liquid`
  (diaphragm, 260 L/min at 540 rpm) on a `pto_driveline`, `filter` ×3 (suction, pressure, in-line), `valve_line` ×9
  (motorised section valves), `sensor_flow`, `sensor_pressure`, `sensor_level`.
- **Boom**: `spray_boom` (24 m, nine sections, pendulum centre), `spray_nozzle` ×48 (0.5 m spacing, the ISO 10625
  colour sets), `cylinder_hydraulic` ×4 (fold, lift, slant), `sensor_ranging` ×2 (ultrasonic boom height).
- **Control**: `controller` (ISOBUS rate controller, section control from the tractor's `gnss_receiver`),
  `connector_power` (ISO 11783 plug), checked to ISO 16122.
- **Chassis**: `axle_beam` (adjustable track), `tyre` 380/90R46, `brake_drum` ×2, `pin_coupling`, `jockey_leg`,
  `lamp`.

### Tipping trailer, 14 t

- **Chassis and body**: `chassis_rail` ×2, `cross_member`s, `plate` (floor 6 mm, wear-resistant steel),
  `panel_corrugated` (sides 800 mm), `closure_panel` (hydraulic tailgate) with `cylinder_hydraulic` ×2, `pin_joint` ×2
  (tipping hinges), `cylinder_hydraulic` (five-stage telescopic tipping ram, single-acting, front mounted),
  `quick_coupler_hydraulic`.
- **Running gear**: `axle_beam` ×2 (tandem), `leaf_spring` ×4 on a bogie, `wheel_hub` ×4, `tyre` 560/60R22.5,
  `wheel_rim`.
- **Brakes**: `brake_drum` ×4 with `brake_chamber` ×4, `slack_adjuster` ×4, `air_brake_valve` (trailer brake valve
  with load sensing), `pressure_vessel` (40 L), `air_coupling_trailer` (red and yellow).
- **Hitch and lights**: `pin_coupling` (K80 ball hitch, the swap is a 40 mm drawbar eye), `jockey_leg` (hydraulic prop
  stand), `connector_power` (ISO 1724 seven-pin plug), `lamp` ×2 (rear clusters), `harness_covering`.
- Gross 18 t at 40 km/h.

**Implement swaps.**

1. *Mower with conditioner:* add `crop_roller` ×2 (chevron rubber rollers) behind the bar, with their drive
   (`belt_drive`). Power rises to about 55 kW, and the validator checks the tractor's PTO rating.
2. *Hydraulic-braked tipping trailer:* replace the air set with `cylinder_hydraulic` brake actuators (the brake
   actuator preset) and `quick_coupler_hydraulic` control and supplementary lines, to hitch to the tractor's
   `valve_brake_hydraulic`.
3. *Plough on a category 2 tractor:* refused at hitch-up. The category 3 headstock does not take category 2 links
   without sleeves, and with sleeves the hitch's lift capacity is checked against the plough's mass and moment.

## Backhoe loader (BH)

About 8.5 t operating mass and 74 kW, with four-wheel drive and equal-size or larger rear wheels. It has a
1.0 m³ loader and digs about 5.9 m deep with the extending dipper out.

- **Engine** (sub-assembly "4.4 L I4 TA"): `engine_piston` (I4, 105 × 127 mm, 4.4 L, turbocharged, 74 kW at
  2,200 rpm), `turbocharger`, `heat_exchanger_finned` ×2, `fan`, `controller`, `aftertreatment`, `tank_liquid`
  (diesel 160 L), `starter_motor`, `alternator_vehicle`, `battery_lead_acid` (12 V 110 Ah), `filter` ×3, `air_filter`.
- **Driveline**: `torque_converter` (single-stage, stall ratio about 3:1), `gearbox_powershift` (the 4F/4R backhoe
  preset with a power shuttle), `shaft`s with `universal_joint`s, `axle_beam` (front driven steer with `differential`,
  `gearbox_planetary` ×2 hub reductions, `knuckle` ×2), `axle_beam` (rear rigid with `differential` locking,
  `brake_multidisc` ×2 wet), `clutch_wet` (four-wheel drive), `tyre` 480/80R26 rear and 440/80R24 front.
- **Hydraulics**: `pump_piston` (load sensing, about 75 cm³/rev, about 165 L/min at 250 bar), `valve_flow` (LS
  priority), `steering_unit_hydrostatic`, `valve_directional` (loader block, two sections and an auxiliary),
  `valve_directional` (backhoe block, six sections), `valve_load_holding` ×2 (hose burst valves on boom and dipper
  for lifting duty, EN 474-4), `reservoir_hydraulic` (95 L), `filter` ×2, `heat_exchanger_finned` (oil cooler),
  `hose`, `tube`, `fitting`.
- **Loader**: `girder_fabricated` (loader frame), `cylinder_hydraulic` ×2 (lift) and ×2 (tilt), `linkage_rod`
  (self-levelling), `quick_coupler` (loader), `bucket` (4-in-1, 1.0 m³).
- **Backhoe**:
  - `pin_joint` (kingpost on a centre-mount swing frame) with `cylinder_hydraulic` ×2 (swing, 180°);
  - `girder_fabricated` (boom), `telescopic_section` ×2 (extending dipper: outer and inner) with `linear_guide`
    (wear pads), `cylinder_hydraulic` ×4 (boom, dipper, bucket, extend);
  - `linkage_rod` (bucket linkage), `quick_coupler` (ISO 24410 pin-grabber), `bucket` (600 mm trenching),
    `ground_engaging_tool` (teeth);
  - stabilisers: `cylinder_hydraulic` ×2 with `ground_pad` ×2 (street and grouser pads).
- **Cab**: `tube_structural` (ROPS to ISO 3471 and FOPS to ISO 3449), `glazing`, `closure_panel` ×2, `seat` (swivel,
  air suspended), `seat_belt`, `steering_wheel`, `control_stick` ×2 (pilot joysticks with an ISO and SAE pattern
  changer, a `valve_directional` pilot preset), `lever` (shuttle), `pedal` ×3, `screen`, `floodlight` ×8,
  `beacon_lightbar`, `audible_warning` (reverse alarm), `mirror`, `wiper_system`.

**Swaps.**

1. *Hydraulic breaker:* `hydraulic_hammer` (about 400 kg, 60 L/min) on the backhoe coupler, the auxiliary
   `valve_directional` section with a return line to tank. The hammer's flow and pressure are checked against the
   pump and relief.
2. *Fixed dipper:* `girder_fabricated` replaces the two `telescopic_section`s and the extend cylinder. Depth falls to
   about 4.5 m, and the validator recomputes the reach and lift chart.
3. *Two-wheel drive:* a dead steer `axle_beam` in place of the driven one. Front traction is lost, and loading out of
   soft ground stalls the rear wheels before the bucket fills.

## Wheel loader (WL)

About 16 t operating mass, a 3.0 m³ general-purpose bucket and 150 kW, articulated, with a Z-bar linkage. The
tipping load at full turn is about 11 t (ISO 14397-1).

- **Engine**: `engine_piston` (I6, 107 × 124 mm, 6.7 L, 150 kW at 2,000 rpm), `turbocharger`, `heat_exchanger_finned`
  ×3, `fan` (hydraulically driven and reversing: `motor_hydraulic` on `pump_gear`), `controller`, `aftertreatment`,
  `tank_liquid` (diesel 290 L), `starter_motor` (24 V), `alternator_vehicle`, `battery_lead_acid` ×2, `filter`s.
- **Driveline**: `torque_converter` (with a lock-up clutch for load and carry), `gearbox_powershift` (the 4F/3R
  countershaft loader preset with kickdown), `shaft`s with `universal_joint`s, `axle_beam` ×2 (front fixed and
  rear oscillating ±12° on a `pin_joint`), `differential` ×2 (front locking, rear open), `gearbox_planetary` ×4
  (outboard final drives), `brake_multidisc` ×4 (wet service brakes in the axles), `tyre` 23.5R25 L3 ×4,
  `wheel_rim` (multi-piece).
- **Brakes**: `valve_brake_hydraulic` (dual-circuit full-power brake valve), `accumulator_hydraulic` ×2 (brake
  accumulators, charged by a `valve_pressure` charging valve), spring-applied parking brake (`brake_multidisc` on
  the gearbox output).
- **Articulation and steering**: `pin_joint` ×2 (centre hinge, upper and lower, `bearing_rolling` taper sets),
  `cylinder_hydraulic` ×2 (steering, ±40°), `steering_unit_hydrostatic` (with flow amplification), `valve_flow`
  (priority).
- **Hydraulics**: `pump_piston` (load sensing, 100 cm³/rev, about 200 L/min at 250 bar), `valve_directional`
  (three-section loader valve with float and return-to-dig), `control_stick` (electrohydraulic joystick),
  `reservoir_hydraulic` (130 L), ride control (`accumulator_hydraulic` with its `valve_directional` section),
  `sensor_position` ×2 (boom kickout and return-to-dig), `filter` ×2, `hose`, `tube`, `fitting`.
- **Linkage**: `girder_fabricated` (boom), `linkage_rod` (Z-bar bellcrank and tilt link), `cylinder_hydraulic` ×2
  (lift) and ×1 (tilt), `quick_coupler` (ISO 23727), `bucket` (general purpose 3.0 m³ with `ground_engaging_tool`
  bolt-on edge), `forks` (pallet forks as the swap tool).
- **Frame and cab**: `girder_fabricated` ×2 (front and rear frames), `counterweight` (rear, cast), `step`s and
  `handrail`s, cab to ROPS ISO 3471 (`tube_structural`, `glazing`, `closure_panel`, `seat`, `seat_belt`,
  `steering_wheel`, `screen`, `ac_compressor`), `floodlight`s, `beacon_lightbar`, `audible_warning`, `camera`
  (rear view), `mirror`s.

**Swaps.**

1. *Light-material bucket:* `bucket` 4.5 m³ (high-tip). The validator recomputes the tipping load and the static
   stability. It warns that a full load of stone in it exceeds the rated operating load (50% of full-turn tipping
   load, ISO 14397-1).
2. *Lock-up off (no lock-up clutch):* load-and-carry fuel rises by the converter's slip. This is measurable on the
   fuel `sensor_flow` swap and a real difference.
3. *Limited-slip rear:* `differential` (limited slip) at the rear. Turning in soft ground digs in less than with a
   locked front alone.

## Bulldozer (DZ)

About 20 t operating mass and 140 kW, with dual-path hydrostatic drive, a semi-U blade and a three-shank ripper.

- **Engine**: `engine_piston` (I6, 107 × 124 mm, 6.7 L, 140 kW at 1,900 rpm), `turbocharger`, `heat_exchanger_finned`
  ×3, `fan` (hydraulic reversing, `motor_hydraulic`), `controller`, `aftertreatment`, `tank_liquid` (diesel 420 L),
  `starter_motor` (24 V), `battery_lead_acid` ×2, `air_filter` (pre-cleaner), `filter`s.
- **Dual-path hydrostatic drive** (sub-assembly "dozer drive", one per side):
  - `pump_piston` ×2 (closed circuit, 100 cm³/rev, on a `gearbox_fixed` pump drive), each with its charge pump and
    crossport reliefs (`valve_pressure`, the flushing preset);
  - `motor_hydraulic` ×2 (variable bent-axis, 107 cm³/rev), `gearbox_planetary` ×2 (final drives about 40:1),
    `brake_multidisc` ×2 (spring-applied, released by charge pressure), `sprocket` ×2 (segmented);
  - `controller` (steering by differential pump displacement and counter-rotation), `control_stick` (left: direction
    and steering), `sensor_speed` ×2.
- **Undercarriage**: `girder_fabricated` ×2 (track frames) on a `pin_joint` pivot shaft with an equaliser bar
  (`beam_rolled`), `track_chain` ×2 (sealed and lubricated, 203 mm pitch, 41 links, 560 mm single grousers),
  `track_roller` ×14 (seven a side) and carriers ×4, `idler_recoil` ×2 (front idler, recoil spring and grease
  tensioner filled with `grease_gun`).
- **Blade**: `blade` (semi-U, 3.4 m wide, 5.6 m³ to SAE J1265), `girder_fabricated` ×2 (C-frame push arms on
  trunnions), `cylinder_hydraulic` ×2 (lift) and ×1 (tilt), `ground_engaging_tool` (cutting edges and end bits).
- **Ripper**: `girder_fabricated` (parallelogram frame), `cylinder_hydraulic` ×2 (lift) and ×2 (pitch),
  `ground_engaging_tool` ×3 (shanks with tips), `pin_joint`s.
- **Implement hydraulics**: `pump_piston` (open-circuit load sensing, 85 cm³/rev), `valve_directional` (blade and
  ripper sections, float on lift), `control_stick` (right: blade), `reservoir_hydraulic`, `filter`s.
- **Cab**: ROPS (ISO 3471) and FOPS (ISO 3449), `glazing`, `seat`, `seat_belt`, `screen`, `floodlight`s,
  `audible_warning`, `counterweight` (with the blade off).

**Swaps.**

1. *Straight blade:* `blade` (PAT, power angle and tilt, with a third cylinder). It drifts less material, and the
   push force is shared differently, which the soil model shows as a smaller pile.
2. *Single-shank ripper:* one `ground_engaging_tool` with a deep shank. The penetration force per tip triples, and
   rock the three shanks could not break opens.
3. *Steel grousers to triple grousers:* `track_chain` (triple grouser). Turning resistance falls on hard ground, and
   traction falls in clay.

## Articulated dump truck (ADT)

28 t payload (about 17 m³ heaped) on a 6×6 articulated chassis, about 250 kW, 55 km/h top speed.

- **Engine**: `engine_piston` (I6, 131 × 158 mm, 12.8 L, 250 kW at 1,800 rpm), `turbocharger`, `heat_exchanger_finned`
  ×3, `fan`, `controller`, `aftertreatment`, `tank_liquid` (diesel 400 L, DEF 40 L), `starter_motor` (24 V),
  `alternator_vehicle`, `battery_lead_acid` ×2, `filter`s, `air_filter`.
- **Driveline**: `torque_converter` (lock-up), `gearbox_powershift` (the 8F/4R ADT preset), `retarder` (hydrodynamic
  on the gearbox output), `transfer_case` (with a lockable inter-axle `differential`), `shaft`s with `universal_joint`s,
  `axle_beam` ×3 (front, and a rear bogie on walking beams), `differential` ×3 (each locking), `gearbox_planetary` ×6
  (hub reductions), `brake_multidisc` ×6 (wet, oil cooled), `tyre` 23.5R25 ×6, `wheel_rim` ×6.
- **Suspension**: `hydropneumatic_strut` ×2 (front, self-levelling, with `accumulator_hydraulic`), rear bogie
  `pin_joint` walking beams on `mount_isolator`s (rubber springs).
- **Articulation**: `pin_joint` ×2 (articulation hinge) and an oscillation ring (`bearing_rolling`, ±15°),
  `cylinder_hydraulic` ×2 (steering ±45°), `steering_unit_hydrostatic`, `valve_flow` (priority, with an emergency
  steering `pump_gear` driven off the gearbox output).
- **Body and tipping**: `plate` (wear-resistant steel body, 12 mm floor, 8 mm sides), `girder_fabricated` (body frame),
  `pin_joint` ×2 (tipping hinges), `cylinder_hydraulic` ×2 (two-stage tipping rams, 70° tip), `valve_directional`
  (tipping valve), `sensor_pressure` ×2 (payload weighing from strut and ram pressures), `screen` (payload display).
- **Brakes**: `valve_brake_hydraulic` (full-power brake valve), `accumulator_hydraulic` ×2, `pump_gear` (brake and
  steering), parking brake (`brake_caliper` on the transfer output).
- **Cab**: ROPS and FOPS, `glazing`, `seat`, `seat_belt`, `steering_wheel`, `screen`, `ac_compressor`, `camera` (rear),
  `audible_warning`, `floodlight`s, `beacon_lightbar`, `mirror`s.

**Swaps.**

1. *Tailgate body:* `closure_panel` (hinged tailgate on `linkage_rod`s opened by the body's tip). It carries about
   1.5 m³ more of wet material without spill.
2. *No retarder:* remove `retarder`. On the 10% test descent the wet brakes' oil temperature (`sensor_temperature`)
   climbs past its limit, and the cab warns before brake fade.
3. *Eight-tonne heavier load:* refused at the payload screen by the axle and tyre ratings (load index at
   55 km/h), with the limiting tyre named.

## Telehandler (TH)

A 4.0 t capacity telehandler with 14 m lift height (about 13.9 m), on four-wheel steer with hydrostatic drive, rated
to EN 1459-1 with stability to ISO 22915-14.

- **Engine**: `engine_piston` (I4, 98 × 120 mm, 3.6 L, 90 kW at 2,200 rpm), `turbocharger`, `heat_exchanger_finned`
  ×2, `fan`, `controller`, `aftertreatment`, `tank_liquid` (diesel 150 L), `starter_motor`, `alternator_vehicle`,
  `battery_lead_acid`, `filter`s.
- **Drive**: `pump_piston` (closed-circuit hydrostatic, 75 cm³/rev, automotive control), `motor_hydraulic` (variable
  bent-axis), `transfer_case` (two-speed drop box), `shaft`s, `axle_beam` ×2 (driven steer axles, `differential`
  limited slip, `gearbox_planetary` ×4, `brake_multidisc` ×4, `knuckle` ×4), `tyre` 460/70R24 ×4.
- **Steering**: `steering_unit_hydrostatic`, `cylinder_hydraulic` ×2 (one per axle), `valve_directional` (steer mode:
  front, four-wheel and crab), `sensor_position` ×2 (wheel alignment for the mode change).
- **Boom** (sub-assembly "three-section boom"):
  - `telescopic_section` ×3 (base and two extending), `linear_guide` (wear pads), `pin_joint` (boom foot);
  - `cylinder_hydraulic` (lift, 140 mm bore), `cylinder_hydraulic` (extend, for the second section),
    `chain_drive` ×2 (leaf chains ISO 4347 for the third section, out and in), `sheave` ×2;
  - `cylinder_hydraulic` (compensation slave for fork levelling), `cylinder_hydraulic` (carriage tilt),
    `valve_load_holding` ×4 (on every boom cylinder);
  - `cable_carrier` and `hose` inside the boom (the auxiliary line to the head), `quick_coupler_hydraulic` ×2.
- **Carriage**: `quick_coupler` (telehandler lock), `forks` (telehandler, 1,200 mm), and as swaps, `bucket` and
  `hook` (on a jib, with `chain_lifting`).
- **Hydraulics**: `pump_gear` (two-section for boom and steering, about 110 L/min) or the load-sensing swap,
  `valve_directional` (boom block with proportional electrohydraulic sections), `control_stick` (one joystick for
  boom, extend, tilt and auxiliary), `reservoir_hydraulic`, `filter`s.
- **Stability**: `cylinder_hydraulic` (frame sway levelling ±10°), stabilisers (`cylinder_hydraulic` ×2 with
  `ground_pad` ×2), longitudinal load moment indicator to EN 15000: `controller` (LMI program),
  `sensor_load` (rear axle load), `sensor_position` ×2 (boom angle and extension), `screen` (load chart),
  `audible_warning`, with motion cut-out through the boom valve.
- **Frame and cab**: `girder_fabricated` (chassis), `counterweight` (rear, 1.2 t), cab with ROPS and FOPS,
  `glazing`, `seat`, `seat_belt`, `steering_wheel`, `lever` (shuttle on the column), `screen`, `floodlight`s,
  `beacon_lightbar`, `mirror`s.

**Swaps.**

1. *Load-sensing hydraulics:* `pump_piston` (load sensing) in place of the gear pump, with an LS boom valve. Boom
   moves slow less when two functions are used at once, and idling fuel falls.
2. *Bucket in place of forks:* the LMI loads the bucket's chart. Heaped digging with the boom extended is refused
   by the moment limit before the rear axle unloads.
3. *Stabilisers off:* the load chart shrinks to the chart on wheels. The rated load at full height falls from about
   2.5 t to about 1 t, as the real charts do.

## Towed screw compressor and its tools (CP)

5.0 m³/min free air delivery at 7 bar (ISO 1217 Annex C), diesel-driven, on a single-axle braked trailer of about
1,250 kg. It runs a 25 kg breaker and a 1 in impact wrench.

- **Engine** (sub-assembly "2.6 L I4"): `engine_piston` (I4, 2.6 L, turbocharged, 42 kW at 2,600 rpm), `controller`
  (speed control from receiver pressure: 1,600 rpm unloaded, 2,600 rpm full), `starter_motor`, `alternator_vehicle`,
  `battery_lead_acid`, `tank_liquid` (diesel 100 L, sized for a ten-hour shift), `air_filter`, `filter`s, `silencer`.
- **Compressor** (sub-assembly "screw compressor package"):
  - `flexible_coupling`, `gearbox_fixed` (step-up gear pair), `compressor_air` (the oil-flooded rotary screw air-end
    preset, about 37 kW shaft power at full delivery);
  - `valve_pneumatic` (inlet valve with unloader and regulator), `air_separator` (separator tank, element as a
    **service insert**, minimum-pressure and check valve, safety valve set at 10 bar, blow-down valve);
  - `heat_exchanger_finned` (one core stack: engine radiator, compressor oil cooler and aftercooler) with `fan`;
  - `sensor_pressure` ×2, `sensor_temperature` (discharge, shutdown at 120 °C), `screen` (controller display),
    `valve_line` ×2 (outlet ball valves), `coupling_air` ×2 (claw outlets).
- **Trailer**: `axle_beam` (rubber torsion axle), `wheel_hub` ×2, `tyre`, `brake_drum` ×2, `trailer_coupling` (overrun
  device with a drawbar eye, ECE R13 category O2), `jockey_leg`, `lamp` ×2, `connector_power` (13-pin plug), canopy
  (`panel_skin`, `closure_panel` ×2 with `gas_strut_stay`, `trim_panel` acoustic lining, `latch`), `lifting_point`.
- **Tools** (each its own module, on hoses):
  - `air_tool_percussive` (25 kg breaker, about 1.2 m³/min at 6 bar, vibration declared to ISO 28927);
  - `air_tool_rotary` (1 in impact wrench, about 0.8 m³/min, about 2,500 N·m);
  - `hose` ×2 (19 mm air hose to ISO 2398, 15 m, claw couplings), `air_treatment` (in-line lubricator for the
    breaker), `coupling_air` (claw to ISO 6150 adapter for small tools).

**Swaps.**

1. *Aftercooler and water separator:* `air_treatment` (separator and drain) after the aftercooler, for a sandblaster.
   The air's dew point and moisture class to ISO 8573-1 improve, and the blast hose no longer clogs.
2. *Two breakers at once:* 2.4 m³/min is inside the 5.0 m³/min. A third breaker and the wrench together exceed it,
   and pressure sags below the tools' 6 bar.
3. *Electric drive:* `motor_induction` (37 kW, IEC frame 225) with `motor_protection` and a star-delta starter
   sub-assembly in place of the engine, for site work on mains.

## Maker projects (MK)

Shop-bought projects a hobbyist would build, from generic product classes with no brand names. Each starts from
plain-name presets ("small", "workshop", "heavy duty"), and cables and hoses size themselves when auto-routed. The
datasheet "details" fields are there only for players who turn the engineering layer on.

### Workshop wiring

A detached workshop fed from the house on a 10 mm² SWA cable, with a 63 A supply.

- `switchboard` (the consumer unit preset, ten ways), `switch_power` (main switch 100 A), `breaker` ×7:
  - RCBO B16 (lighting), RCBO B32 (socket ring), RCBO C20 (compressor), RCBO D16 (welder, inrush), RCBO B20
    (heater), MCB C32 (radial to the machine isolator), and a type B RCD 30 mA for the three-phase circuit when the
    supply is three phase;
- `cable` (twin-and-earth 2.5 mm² in conduit, method B; 1.5 mm² lighting; 10 mm² SWA buried, method D), each sized by
  the auto-router from load, length and installation method to IEC 60364-5-52, with the volt drop shown;
- `plug_socket_mains` ×8 (double sockets), `switch_power` ×2 (local isolators at the machines), `lamp` ×6 (LED
  battens), `toggle_switch` (light switch), `heater_electric` (2 kW), `earthing` (an earth electrode, TT system),
  `surge_protector` (type 2), `power_meter` (submeter), `electrical_enclosure`.
- A machine with a motor starter: `motor_induction` (2.2 kW), `contactor`, `motor_protection` (thermal overload) and
  `push_button` (start and stop), wired as a DOL starter sub-assembly.

### Off-grid solar

A cabin or workshop set: 1.6 kWp on a roof, a 48 V 10 kWh LiFePO4 bank, and a 5 kVA inverter-charger.

- `pv_module` ×4 (400 W monocrystalline, 41 V Voc), two in series by two in parallel, on `extrusion` rails;
- `electrical_enclosure` (PV combiner box) with `fuse` ×2 (gPV string fuses), `surge_protector` (DC type 2), and
  `switch_power` (PV DC isolator); `cable` (PV cable to EN 50618) with `connector_power` (PV connectors to IEC 62852);
- `dcdc_converter` (MPPT charge controller, 150 V 60 A, a "solar charge controller" preset);
- `battery_lithium` ×2 (48 V 100 Ah LFP rack modules with their BMS), `fuse` (battery fuse, class T), `breaker` (DC
  125 A), `busbar_strap`, `sensor_electrical` (battery monitor with shunt);
- `inverter_charger` (5 kVA, 48 V, with an AC input from a generator and a transfer relay), `switchboard` (consumer
  unit) with `breaker`s, `earthing`;
- the generator input: the small generating set from `coverage-heavy.md` or any `generator_synchronous` set.

### Log splitter

A 10 t tow-behind splitter on a petrol power pack.

- `power_pack_hydraulic` (the petrol log splitter pack: 6.5 hp, two-stage pump 11 + 3 cm³/rev, 15 L tank); or as
  modules: `engine_piston` (196 cm³ single), `pump_gear` (two-stage), `reservoir_hydraulic`, `filter` (return);
- `valve_directional` (log splitter detent valve with auto-return at full stroke), `valve_pressure` (relief at
  about 200 bar), `cylinder_hydraulic` (80 mm bore, 600 mm stroke: 5,027 mm² at 200 bar is about
  100 kN, so 10 t);
- `beam_rolled` (main beam), `plate` (wedge and foot plate), `hose`, `fitting`, `axle_beam` (stub axle), `tyre`,
  `trailer_coupling` (unbraked, 50 mm ball), `jockey_leg`.
- The two-stage pump gives a fast rod on the high-flow stage, which hands over to the low-flow stage at about
  45 bar when the wedge meets the log.

### Compressor and air lines

A workshop's air: a belt-driven piston compressor, a receiver, a dryer-less treatment set and a ring main.

- `compressor_air` (the two-cylinder workshop piston preset, 3 kW, about 400 L/min displacement, 10 bar) on
  `belt_drive` from `motor_induction` (3 kW, with `motor_protection`), `pressure_vessel` (receiver 200 L, with a
  safety valve and a drain), `sensor_pressure` (pressure switch, cut in 8, cut out 10 bar), `valve_line` (outlet ball
  valve);
- `air_treatment` (FRL: filter 5 µm, regulator, lubricator for the tools' drops only), `tube` (air pipe 22 mm in a
  ring main with drop legs), `hose` (10 mm air hose reels), `coupling_air` ×6 (ISO 6150 B quick couplers), `reel`;
- `air_tool_rotary` (½ in impact wrench), `air_tool_percussive` (small chisel hammer).

### Trailer brakes and lights

A 3.5 t twin-axle car trailer, with a 750 kg unbraked variant.

- `trailer_coupling` (overrun device, ECE R13 category O2), `brake_drum` ×4 (overrun-cable drums), `control_cable`
  (brake cables), `jockey_leg`; or the swap: `brake_drum` ×4 (electric magnet drums) with `brake_controller_electric`
  in the tow vehicle (proportional, inertia-sensing), and a breakaway switch with its own battery
  (`battery_lead_acid`, small) on the trailer;
- `lamp` ×2 (rear combination clusters: stop, tail, indicator, fog, reverse, plate), `lamp` ×2 (front markers),
  `connector_power` (ISO 11446-1 13-pin plug), `cable` (trailer harness), `harness_covering`;
- `axle_beam` ×2 (rubber torsion), `wheel_hub` ×4, `tyre` ×4, `deck`, `load_restraint`.

**Maker swaps.**

1. *Lead-acid bank in the solar set:* `battery_lead_acid` (48 V from 24 × 2 V tubular cells). The inverter-charger's
   charge profile changes, and a 50% depth of discharge limit is shown where LFP allowed 90%.
2. *Undersized compressor cable:* a hand-routed 1.0 mm² cable on the 3 kW motor. The auto-router would have chosen
   2.5 mm², and with engineering on, the validator shows the volt drop at start and the breaker's C curve that
   still holds it.
3. *Log splitter without the auto-return detent:* a plain spring-centred `valve_directional`. The operator holds the
   lever for the whole stroke.
