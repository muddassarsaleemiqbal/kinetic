# Coverage: road vehicles, aircraft, boat and trailer

Every planned vehicle is built here from catalogue families, with no special parts (plan, 18.1a). Each vehicle is a
tree: the vehicle, its sub-assemblies, their modules (family instances with their key parameters), and the
non-unit details the modules generate (bolts, clips, brackets, hose clamps, which are not listed). `×n` is a count.
The generating sets, crane, excavator and train are in `coverage-heavy.md`; the farm tractor and implements, the
construction machines, the towed compressor and the maker projects are in `coverage-machines.md`.

Each vehicle ends with a **swaps** check: real changes a mechanic or owner makes, done by unbolting modules and fitting
others through the same interfaces (`connections.md`), with what else must change and why.

The family ids are those in the category files; a validator script checks that every id cited here exists.

## Pickup (PU)

A full-size crew-cab pickup, 4 × 4, 3.0 L inline-six turbo-diesel (205 kW, 600 N·m), 10-speed automatic, 12 V
(owner, 2026-12-11: the Pickup is a diesel). Kerb mass about 2,450 kg (about 100 kg more than the petrol V8 it
replaced: the turbo, intercooler, EGR, aftertreatment and DEF), gross 3,400 kg. Towing 4.5 t with an electrically
braked trailer and 3.5 t with an overrun-braked one (the trailer below, the limit for overrun brakes under UN ECE R13),
gross combination 7.9 t.

- **Frame and body**
  - Ladder frame: `chassis_rail` ×2 (boxed C 230 × 75 × 4 mm front, open C rear, S420), `cross_member` ×6, body and
    cab mounts (`mount_isolator` ×8), `bracket` (spring hangers, engine mounts, generated).
  - Cab (sub-assembly, saved and reusable): `body_member` (pillars, sills and roof rails drawn), `shell_frame` (door and
    bonnet inner frames), `panel_skin` (roof, sides, floor),
    `closure_panel` ×4 doors and the bonnet, `closure_hinge` ×10, `latch` ×5, `handle_lock` ×8, `gas_strut_stay`
    (bonnet), `glazing` (laminated windscreen 5 mm, door glass 4 mm ×4, rear slider), `window_regulator` ×4,
    `seal_profile` (doors, glass), `mirror` ×2 (towing arms, heated, with turn repeaters), `wiper_system` (two-arm
    tandem), `washer_system`.
  - Load bed: `panel_skin` (bed sides, floor 1.7 m long), `closure_panel` (tailgate with `gas_strut_stay` damper),
    `load_restraint` (bed tie-downs ×4), `trim_panel` (bed liner).
  - Front end: `bumper_beam` (front and rear), `grille_vent` (with an `air_damper` active shutter that opens for the
    intercooler when towing), `plate_marking` ×2, `shield` (skid plate, fuel tank guard), `recovery_point` ×2, `step`
    (side steps ×2).
- **Powertrain**
  - Engine (sub-assembly "3.0 L I6 TD"): `engine_piston` (I6, 84 × 90 mm, 2,993 cm³, 16:1, DOHC four-valve, compacted
    graphite iron block and aluminium head, chain-driven cams; 205 kW at 3,750 rpm, 600 N·m from 1,500 to 2,750 rpm),
    `turbocharger` (variable geometry, electric vane actuator, water-cooled centre housing), `heat_exchanger_finned`
    (air-to-air intercooler ahead of the radiator) with `hose` and `duct` charge pipes, `intake_manifold` (swirl flaps,
    EGR mixer), `throttle_body` (diesel intake throttle), `valve_line` (EGR valve) with `heat_exchanger_liquid` (EGR
    cooler with bypass) and `tube`, `injection_pump` (2,500 bar rail pump, chain-driven), `fuel_injectors` ×6 (piezo,
    on a rail with its pressure sensor), `starting_aid` (ceramic glow plugs ×6 with their glow control module),
    `exhaust_manifold` (pulse-split into the turbine), `flywheel` (flexplate with trigger teeth), `starter_motor` (12 V
    2.2 kW), `alternator_vehicle` (12 V 250 A), `belt_drive` (8PK serpentine: alternator, water pump, A/C compressor,
    idler and tensioner), `pump_liquid` (belt water pump), `thermostat` (88 °C), `filter` (cartridge oil),
    `air_filter` (dry cylindrical) with `duct` (intake with resonator), `mount_isolator` ×2 (hydraulic engine mounts),
    `controller` (engine control unit with its program: fuelling, boost, EGR, glow, DPF regeneration and DEF dosing),
    `sensor_position` (crank, cam, pedal, EGR valve, turbine vanes), `sensor_pressure` (boost, rail, DPF differential,
    exhaust back pressure), `sensor_temperature` (coolant, intake, exhaust ×4), `sensor_gas` (NOx ×2, wideband oxygen,
    particulate), `sensor_flow` (mass air flow).
  - Exhaust and aftertreatment (sub-assembly "diesel aftertreatment set"): `exhaust_pipe` (89 mm), `aftertreatment`
    (DOC and DPF close behind the turbine, then the DEF doser and mixer, SCR and ammonia slip catalyst underfloor),
    `tank_liquid` (DEF 21 L, HDPE, heated, with a level and quality `sensor_level`), `pump_liquid` (DEF supply
    module), `hose` (heated DEF line), `filler_neck` (DEF, ISO 22241-4, beside the diesel filler), `silencer`,
    `route_support` hangers.
  - Cooling: `heat_exchanger_finned` (radiator 760 × 560 × 36 mm, and a separate transmission oil cooler core),
    `fan` (550 mm electronically controlled viscous, sized for towing at full load up a grade), `hose` (coolant),
    `tank_liquid` (expansion tank).
  - Fuel: `tank_liquid` (98 L diesel, HDPE, drawn between the rails), `pump_liquid` (in-tank lift module 4 bar),
    `filler_neck` (diesel, ISO 9159, with a misfuel guard), `tube` (feed and return lines), `filter` (4 μm fuel
    element with a water-separating stage, drain and water-in-fuel sensor), `starting_aid` (250 W fuel filter heater,
    so diesel does not wax in the cold), `sensor_level` (sender). A diesel has no evaporative purge system.
- **Driveline**
  - `torque_converter` (300 mm, lock-up, low-stall curve for the diesel's torque), `gearbox_planetary_auto` (10-speed,
    4.70 to 0.64:1, rated about 1,000 N·m input), `controller` (transmission control program with a tow-haul mode),
    `stalk` (column selector).
  - `transfer_case` (part-time, chain drive, 1.00 and 2.64:1, electric shift motor `actuator_electric`).
  - `shaft` ×2 (front and rear prop shafts) with `universal_joint` ×4 and a slip spline.
  - Front axle (sub-assembly): `differential` (open, 3.55:1 in its carrier on the frame), `cv_joint` ×4, `shaft` ×2
    (half shafts), `actuator_electric` (axle disconnect).
  - Rear axle (sub-assembly): `axle_beam` (banjo housing, 3.55:1 `differential` with clutch-type limited slip),
    `shaft` ×2 (semi-floating axle shafts), `bearing_rolling` ×2.
- **Chassis**
  - Front suspension: `control_arm` ×4 (upper and lower, SLA), `knuckle` ×2, `ball_joint` ×4, `bushing_elastomer`,
    `coil_spring` ×2 (rated for the diesel's front axle load of about 1,400 kg), `damper` ×2, `anti_roll_bar` with
    links (`linkage_rod`), `bump_stop` ×2.
  - Rear suspension: `leaf_spring` ×2 (multi-leaf, 1.5 m, shackled, with a helper leaf for towing), `damper` ×2,
    `bump_stop` ×2.
  - Steering: `steering_rack` (electric assist, motor on the rack), `steering_column` (tilt and telescopic, collapsing),
    `universal_joint` ×2, `steering_linkage` (tie rods), `steering_wheel` (with airbag).
  - Wheels: `tyre` ×5 (LT275/65R18, one spare), `wheel_rim` ×5 (18 × 8, 6 × 139.7), `wheel_hub` ×4 (front unit
    bearings, rear on the axle shafts), `sensor_speed` ×4.
  - Brakes: `brake_disc` ×4 (front 345 × 32 mm vented, rear 345 × 22 mm), `brake_caliper` ×4 (twin-piston front,
    single rear), `brake_drum` ×2 (drum-in-hat park brakes), `control_cable` (park), `pedal` ×2 (accelerator by
    wire, brake), `master_cylinder` (tandem), `brake_booster` (electromechanical: a diesel's intake has no useful
    vacuum), `abs_modulator` (with stability control and trailer sway programs), `tube` (brake pipe 4.75 mm), `hose`
    (brake hoses ×4).
- **Electrical**
  - `battery_lead_acid` (12 V 95 Ah AGM, EN 50342 H8, for the diesel's cranking and glow load), `cable` (starter and
    alternator feeds 35 mm², harness), `cable_terminal`, `connector`, `harness_covering`, `route_support`, `fuse`
    (blade and maxi; a 100 A strip fuse for the glow control), `relay`, `distribution_box` ×2 (under bonnet and
    cabin), `earthing` (body and engine straps), `busbar_strap`.
  - Controllers on two CAN buses (`D-CAN` via `cable`): engine, transmission, body, ABS, airbag, cluster, steering,
    with `bus_device` (gateway) and the diagnostic `connector` (SAE J1962).
  - Lighting: `lamp` (headlamps LED with low, high, position and turn; tail lamps with stop, tail, turn, reverse;
    high-mounted stop; plate; cab marker lamps ×5 roof), `emitter` (cabin lights), `indicator_lamp` (cluster tell-tales,
    including glow, DPF and DEF).
  - Towing: `tow_hitch` (receiver with 50 mm ball mount, rated 4.5 t), `connector_power` (13-pin trailer socket,
    `E-TRL`), `controller` (trailer brake controller program for electric trailer brakes).
  - Audible: `audible_warning` (horns ×2, chimes).
- **Cab interior**
  - `seat` ×2 front (40/20/40 bench with fold-down centre), `seat` (rear 60/40 bench), `seat_belt` ×6,
    `airbag_module` ×6 (front, curtains, seat), `trim_panel` (dashboard shell, door cards, headliner, carpet),
    `vent_outlet` ×6, `interior_fitting` (visors, grab handles, mirror).
  - Controls: `screen` ×2 (12.3 in driver display, 13.4 in centre), `stalk` ×2 (lights and indicators, wipers),
    `rotary_control` (4WD mode, lights), `push_button` (hazard, start, tow-haul, exhaust brake), `toggle_switch`
    (windows ×4, mirrors).
  - HVAC (sub-assembly): `blower`, `heat_exchanger_finned` (heater core, evaporator), `air_damper` ×4 (blend, mode,
    recirculation), `actuator_electric` ×4, `duct`, `ac_compressor` (belt, 160 cm³), `heat_exchanger_finned`
    (condenser), `refrigerant_component` (expansion valve, receiver-drier), `hose` (refrigerant), `heater_electric`
    (1 kW PTC: an efficient diesel warms the cabin slowly).
- **Carried**: `jack`, `tyre_tools`, `safety_equipment` (warning triangle), `portable_container` (DEF jug).

**Swaps.**

1. *More output:* the same `engine_piston` with a larger `turbocharger` frame and more fuelling (parameters and the
   engine program). The validator shows BMEP and peak cylinder pressure against the family's limits, the 10-speed's
   1,000 N·m rating, the converter's capacity, and whether the radiator and intercooler still hold temperature at the
   full towing load up a 7 % grade; the EGR and DEF dosing follow through the programs.
2. *Petrol V8 instead of diesel:* the 5.3 L V8 preset of `engine_piston` with `ignition` (coil-on-plug ×8),
   `throttle_body` (80 mm), port `fuel_injectors` ×8, `exhaust_manifold` ×2 and three-way catalysts (`aftertreatment`
   ×2); out go the turbo, intercooler, EGR valve and cooler, rail pump, glow plugs, fuel heater, DPF, SCR, DEF tank,
   pump and filler. The fuel `filler_neck` becomes ISO 9158 and a purge `valve_line` and canister join the tank. The
   10-speed fits the V8 through its bell housing variant (a parameter) or an `adapter_mech` plate. The kerb mass falls
   about 100 kg; the brake booster can stay electromechanical. The validator recomputes the towing rating from the
   torque curve, gearing and cooling: about 3.5 t.
3. *Manual instead of automatic:* remove `torque_converter`, `gearbox_planetary_auto` and its controller; fit `flywheel`
   (dual-mass), `clutch_friction` (300 mm), `clutch_actuator` (hydraulic concentric slave) fed by a `master_cylinder`,
   and `gearbox_layshaft` (6-speed light-truck manual, rated about 650 N·m, checked against the engine's 600 N·m); the
   bell housing pattern matches, the column stalk is replaced by a `lever` on the tunnel, and the clutch `pedal` is
   added. The prop shaft length changes (stretch). The towing rating is re-checked for clutch heat on a hill start.
4. *Another axle ratio:* 3.55:1 to 3.73:1 is a parameter of the rear and front `differential`s (both must match; the
   validator refuses a mismatch with the transfer case locked).
5. *Lift kit:* longer `coil_spring`s, `damper`s, a front diff drop `bracket`, longer brake `hose`s; the CV angle limit
   is checked and shown.

## SUV (SUV)

A seven-seat plug-in hybrid SUV, all-wheel drive: 2.5 L I4 petrol with a P1 starter-generator and a P2 module ahead of
an 8-speed automatic driving the front wheels, a 120 kW electric rear axle, 18 kWh 350 V battery. Kerb mass about
2,250 kg.

- **Body**: unibody (`body_member` pillars, crush rails and sills, `shell_frame` closure inner frames, `panel_skin`),
  `subframe` ×2 (front and
  rear, on `mount_isolator`s), `closure_panel` ×6 (four doors, bonnet, power tailgate with `actuator_electric` struts),
  `glazing` (windscreen, door glass ×4, quarter glass ×2, tailgate glass, panoramic roof), `glazing` (sunroof slider
  with `actuator_electric`), `mirror` ×2 (power fold), `wiper_system` ×2 (front, rear), `washer_system`,
  `bumper_beam` ×2, `grille_vent` (with `air_damper` active shutter), `seal_profile`, `handle_lock` (flush, with
  `actuator_electric`), `plate_marking`.
- **Engine** (sub-assembly "2.5 L I4 hybrid"): `engine_piston` (I4, 87.5 × 103.5 mm, 14:1, Atkinson valve timing,
  direct and port injection), `intake_manifold`, `throttle_body`, `injection_pump` (petrol direct, 350 bar),
  `fuel_injectors` ×8, `ignition`, `exhaust_manifold`
  (integrated in head option), `flywheel` (light, with damper), `pump_liquid` (electric water pump), `thermostat`
  (map-controlled), `filter`, `air_filter`, `duct`, `aftertreatment` (close-coupled catalyst, particulate filter),
  `exhaust_pipe`, `silencer` ×2, `mount_isolator` ×3, `controller`. No starter motor: the P1 starts it.
- **Hybrid drive**
  - P1: `motor_pm` (starter-generator, 25 kW, belt-driven from the crank by `belt_drive`),
    `inverter_traction`.
  - P2 module: `clutch_wet` (engine disconnect), `motor_pm` (100 kW, 320 N·m, oil-cooled), `inverter_traction`.
  - `gearbox_planetary_auto` (8-speed, wet start clutch, no converter), `differential` (front, in the gearbox),
    `cv_joint` ×4, `shaft` ×2.
  - Electric rear axle (sub-assembly "e-axle"): `motor_pm` (120 kW), `inverter_traction`, `gearbox_fixed` (9.5:1),
    `differential` (open), `cv_joint` ×4, `shaft` ×2; offers its own `M-MOUNT` points to the rear subframe.
  - Traction battery (sub-assembly): `battery_lithium` (96s, 18 kWh, 350 V nominal, 6 modules), `contactor` ×3
    (positive, negative, precharge with `resistor_grid` precharge resistor variant), `fuse` (pyro and main),
    `sensor_electrical` (current, isolation), `controller` (battery management), `heat_exchanger_liquid`
    (chiller), `heater_electric` (5 kW HV PTC), `electrical_enclosure` (tray), `connector_power` (HV, `E-PWR`).
  - Charging: `charger_onboard` (7.4 kW), `connector_power` (charge inlet Type 2, `E-EV`), `dcdc_converter` (3 kW 350 V
    to 14 V).
- **Chassis**: front MacPherson (`damper` struts ×2, `coil_spring` ×2, `control_arm` ×2, `knuckle` ×2, `ball_joint`
  ×2), rear multi-link (`control_arm` ×8, `knuckle` ×2, `coil_spring`, `damper`), `anti_roll_bar` ×2,
  `steering_rack` (belt-drive electric), `steering_column`, `steering_wheel`, `tyre` ×4 (255/55R19), `wheel_rim` ×4,
  `wheel_hub` ×4, `brake_disc` ×4, `brake_caliper` ×4 (rear with parking `actuator_electric`), `brake_booster`
  (electromechanical, integrated with `master_cylinder`), `abs_modulator`, `sensor_speed` ×4.
- **Electrical**: `battery_lead_acid` (12 V 60 Ah AGM), harness families as on the Pickup, `distribution_box` ×3,
  controllers on three CAN buses and an automotive `D-ETH` backbone for cameras, `camera` ×5 (surround and lane),
  `sensor_ranging` ×12 (parking ultrasonic) and a front radar, `gnss_receiver`, `antenna`.
- **Cabin**: `seat` ×7 (powered front, 60/40 second row, 50/50 third row), `seat_belt` ×7, `airbag_module` ×8,
  `trim_panel`, `vent_outlet` ×10, `interior_fitting`, `screen` ×2 (12.3 in driver, 15 in centre), `stalk` ×2,
  `rotary_control` (drive selector), `push_button` (start), HVAC sub-assembly with `ac_compressor` (electric scroll,
  HV) so the cabin cools with the engine off.

**Swaps.**

1. *Bigger battery:* `battery_lithium` with 8 modules (24 kWh) fits the same tray drawn longer; the validator checks
   floor clearance and the contactor and fuse ratings; the BMS program reads the new module count.
2. *Petrol-only:* remove P1, P2 motor and the e-axle; fit `starter_motor`, `alternator_vehicle`, a `torque_converter`
   in place of the P2 module (the bell housing is the same pattern); rear axle stays as a non-driven hub set.
3. *Faster charging:* `charger_onboard` 11 kW three-phase; the inlet stays Type 2; the cable from the inlet grows to
   6 mm² (the validator flags the old cable as under-rated).
4. *Different tyres:* 275/45R21 on 21 × 9 rims; the arch clearance and the speed sensor ring position are checked.

## Sports car (SC)

A two-seat front-engined grand tourer in the classic layout (owner, 2026-12-11): a 4.0 L twin-turbo V8 mounted
front-mid, wholly behind the front axle line; a carbon prop shaft in a torque tube to a rear 7-speed dual-clutch
transaxle; rear-wheel drive. 450 kW and 750 N·m. Kerb mass about 1,600 kg (more than a mid-engined car of the same
power: the torque tube and the longer body), with 49:51 front to rear weight distribution, which puts the heavy
masses between the axles and evens the tyres' load front and rear.

- **Structure and body**: aluminium spaceframe (`shell_frame` bonded and riveted, `extrusion` sills and the central
  tunnel that carries the torque tube, `body_member` front and rear crash structures), `subframe` ×2 (front, carrying
  the engine and the front suspension; rear, carrying the transaxle and the rear suspension), aluminium `panel_skin`
  (wings, doors), carbon `panel_skin` (roof), `closure_panel` ×4 (doors, a long front-hinged bonnet, boot lid),
  `glazing` (windscreen, side glass, rear screen), `wing` (active rear spoiler in the boot lid's trailing edge, an
  active `control_surface` with `actuator_electric`), `grille_vent` (front grille, bonnet extraction vents, side vents
  behind the front wheels, ducted), `mirror` ×2, `wiper_system` (single arm), `bumper_beam` ×2 (aluminium, crash
  cans).
- **Engine** (sub-assembly "4.0 L V8 TT front-mid"): `engine_piston` (flat-plane V8, 86 × 86 mm, 9.4:1, DOHC four-valve,
  direct injection, dry sump so it sits low; 450 kW at 6,750 rpm, 750 N·m from 2,000 to 5,500 rpm; its front cylinders
  behind the front axle line), `turbocharger` ×2 (twin-scroll, inside the vee), `heat_exchanger_finned` ×2 (water-to-air
  charge-air coolers in the plenum, on a low-temperature circuit with its `pump_liquid`), `intake_manifold`,
  `throttle_body` ×2, `injection_pump` ×2 (petrol direct, 350 bar, cam-driven), `fuel_injectors` ×8, `ignition`
  (coil-on-plug ×8), `exhaust_manifold` ×2 (integrated with the turbine housings), `flywheel` (light, with a torsional
  damper ahead of the shaft), `starter_motor`, `alternator_vehicle`, `belt_drive`, `pump_liquid` (water), `thermostat`,
  `tank_liquid` (dry sump oil tank), `filter`, `air_filter` ×2, `mount_isolator` ×2 (active engine mounts),
  `controller`.
- **Driveline** (sub-assembly "transaxle drive line"): `shaft` (carbon prop shaft turning at engine speed inside an
  aluminium torque tube bolted rigidly between the engine's bell housing and the transaxle, on two support bearings),
  `gearbox_layshaft` (7-speed dual-clutch rear transaxle) with `clutch_wet` ×2 (the dual clutch at the transaxle's
  front), `gearshift_actuator` (dual-clutch mechatronic unit), `differential` (in the transaxle, electronically
  controlled clutch limited slip), `heat_exchanger_liquid` (transaxle oil cooler), `cv_joint` ×4, `shaft` ×2 (half
  shafts).
- **Exhaust**: `exhaust_pipe` (twin runs beside the tunnel, with bypass `valve_line`s), `aftertreatment` (catalysts and
  particulate filters ×2), `silencer` (behind the transaxle).
- **Fuel**: `tank_liquid` (75 L, behind the seats and ahead of the rear axle, so its changing mass sits near the
  centre), `pump_liquid` (in-tank module), `filler_neck` (petrol, ISO 9158), `tube`, `sensor_level`.
- **Chassis**: double wishbones at both ends (`control_arm` ×8, `knuckle` ×4, `ball_joint` ×8), `coil_spring` ×4,
  `damper` ×4 (adaptive), `anti_roll_bar` ×2, `steering_rack` (electric assist, ahead of the front axle, clear of the
  engine), `steering_column`, `tyre` ×4 (245/35ZR20 front, 305/30ZR21 rear), `wheel_rim` ×4 (5 × 112), `brake_disc` ×4
  (carbon-ceramic 390 mm option), `brake_caliper` ×4 (six-piston front, four rear), `abs_modulator`,
  `master_cylinder`, `brake_booster`.
- **Cooling**: `heat_exchanger_finned` ×4 (front radiators: a main core, two side cores and the low-temperature
  charge-air core), `fan` ×2 (electric), `duct`.
- **Cabin**: `seat` ×2 (bucket), `seat_belt` ×2, `airbag_module` ×4, `steering_wheel` (with paddle `lever`s ×2),
  `screen` (driver), `trim_panel` (leather, carbon), HVAC sub-assembly.
- **Electrical**: `battery_lithium` (12 V lithium starter battery variant, in the boot for balance), harness families,
  `lamp` (LED headlamps, tail lamps).

**Swaps.**

1. *Manual transaxle:* `gearbox_layshaft` (6-speed manual rear transaxle) with `clutch_friction` (twin-plate 240 mm)
   and a `clutch_actuator` (hydraulic concentric slave) at the transaxle's front, so the prop shaft's inertia stays on
   the engine side of the clutch and the synchros never have to speed it up or slow it down; the `gearshift_actuator`
   gives way to a `lever` with `control_cable`s to the rear, and a clutch `pedal` with its `master_cylinder` is added.
   The validator checks the manual's torque rating against the engine's 750 N·m.
2. *Track tyres and brakes:* slick `tyre`s, `brake_disc` steel with larger `brake_caliper` pads; the brake ducts are
   `duct` modules.
3. *More boost:* `turbocharger` frame size up; the validator shows the engine's BMEP and peak cylinder pressure
   against the family's limit, and the dual clutch's torque rating in the transaxle.
4. *2+2 body:* the wheelbase grows by 200 mm; the torque tube and shaft stretch with it, and the validator re-checks the
   shaft's critical speed against 7,200 rpm (a longer shaft needs a larger diameter or a third support bearing) and
   shows the new weight distribution.

## Piston helicopter (HE)

A light two-seat piston helicopter: 5.2 L flat-four aero engine (derated to about 110 kW for continuous use), belt
drive with a clutch, a sprag freewheel, a two-blade teetering main rotor (radius 3.85 m) and a two-blade tail rotor.
Maximum mass about 620 kg.

- **Airframe**: `tube_structural` (welded steel tube frame, 4130 steel), `shell_frame` and `panel_skin` (cabin
  fibreglass shell), `glazing` (one-piece bubble canopy, polycarbonate, and door windows), `closure_panel` ×2 (doors,
  removable), `tube_structural` (tail boom, aluminium monocoque option), `wing` (horizontal and vertical stabiliser
  small panels, as fixed `wing`s), `landing_gear` (skid set with cross tubes and ground-handling wheel mounts).
- **Engine** (sub-assembly "5.2 L flat-4 aero"): `engine_piston` (flat-four, 130 × 98 mm, 8.5:1, OHV two-valve, air
  cooled, carburettor), `carburettor` (updraught, with carb heat `air_damper`), `ignition` (dual magnetos with
  impulse coupling), `starter_motor` (12 V), `alternator_vehicle` (14 V 70 A), `air_filter`, `exhaust_manifold`,
  `silencer`, `heat_exchanger_finned` (oil cooler), `fan` (engine cooling fan, direct drive, with `duct` shrouds),
  `filter` (oil), `mount_isolator` ×4 (engine mounts).
- **Rotor drive**: `belt_drive` (four V-belts, engine sheave to upper sheave), `actuator_electric` (clutch actuator
  tensioning the belts), `clutch_overrunning` (sprag freewheel in the upper sheave), `shaft` (main drive shaft) with
  `flexible_coupling` ×2, `gearbox_fixed` (main gearbox, spiral bevel 5:1, splash lubricated, with a chip detector
  `sensor_presence`), `shaft` (tail rotor drive shaft, long, with `bearing_rolling` hangers ×3 and a
  `universal_joint`), `gearbox_fixed` (tail gearbox, bevel 1:1.2).
- **Rotor**: `rotor_hub` (teetering main), `rotor_blade` ×2 (main), `swashplate`, `linkage_rod` ×6 (pitch links and
  control rods), `rotor_hub` (tail, teetering with pitch slider), `rotor_blade` ×2 (tail), `brake_disc` and
  `brake_caliper` (rotor brake, mechanical, `control_cable`).
- **Controls**: `control_stick` (cyclic, centre or T-bar), `lever` (collective with twist-grip throttle via
  `control_cable`), `pedal` ×2 (tail rotor, through `linkage_rod`s and `control_cable`), `controller` (rotor speed
  governor program driving the throttle through an `actuator_electric`), `rotary_control` (magneto key), `push_button`
  (start), `lever` (mixture, carb heat).
- **Fuel**: `tank_liquid` ×2 (main 73 L and auxiliary 32 L, aluminium, bladder option), `valve_line` (fuel shut-off),
  `filter` (gascolator strainer), `filler_neck` (aviation, with bonding point), `sensor_level` ×2.
- **Electrical and avionics**: `battery_lead_acid` (12 V 25 Ah), `breaker` (aircraft push-pull breakers ×16),
  `toggle_switch` (master, avionics, lights), `cable` (aviation class), `screen` ×2 (13 in flight and systems displays),
  `gauge_analogue` (rotor and engine
  tachometer, manifold pressure, as backups), `sensor_air_data` (pitot-static), `sensor_inertial`, `gnss_receiver`,
  `radio` (VHF airband), `antenna` ×2, `lamp` (navigation, landing), `beacon_lightbar` (anti-collision),
  `audible_warning` (low rotor rpm horn).
- **Cabin**: `seat` ×2 (energy-absorbing), `seat_belt` ×2 (four-point), `trim_panel`, `vent_outlet` ×2, `extinguisher`
  (1 kg).

**Swaps.**

1. *Engine rebuild:* the `engine_piston` with new cylinders (same family, new wear state); the magnetos are separate
   modules and are timed after fitting (the diagnostic tool checks).
2. *Belts:* the `belt_drive` belts are a **service insert**; replacing them needs the clutch actuator backed off.
3. *Floats instead of skids:* `landing_gear` float variant on the same cross-tube mounting points; the validator
   re-checks the centre of gravity range.
4. *Fuel injection:* `fuel_injectors` and an `injection_pump` (mechanical aviation injection) replace the carburettor
   on the same intake mounting.

## Light aircraft (LA)

A four-seat high-wing trainer and tourer: 5.2 L flat-four (as the helicopter's family, rated about 120 kW at 2,700
rpm), fixed-pitch propeller 1.88 m, fixed tricycle gear. Maximum mass about 1,100 kg.

- **Airframe**: `shell_frame` and `panel_skin` (riveted aluminium semi-monocoque fuselage, 2024-T3 skins 0.5 to 0.8
  mm), `wing` ×2 (5.3 m panels, NACA 2412 section, strut-braced), `tube_structural` (lift struts ×2), `wing` (tail
  plane, fin), `control_surface` (ailerons ×2, flaps ×2, elevator with trim tab, rudder), `glazing` (windscreen and
  windows, acrylic), `closure_panel` ×2 (doors) + baggage door, `landing_gear` (spring steel main legs ×2, nose oleo
  with steering), `tyre` ×3 (6.00-6 and 5.00-5), `wheel_rim` ×3, `wheel_hub` ×3, `brake_disc` ×2, `brake_caliper` ×2,
  `master_cylinder` ×2 (toe brakes), `hose`, `tube`.
- **Engine and propeller**: the flat-four sub-assembly as on the helicopter without the cooling fan (ram-air cooling
  through `duct` baffles and cowl flaps `air_damper`), `propeller` (fixed pitch, two-blade), `exhaust_pipe`,
  cabin heat from a `shield` shroud round the exhaust, feeding `duct` and `air_damper`.
- **Controls**: `control_stick` (yoke variant, dual), `pedal` ×4 (rudder with toe brakes), `control_cable` (aileron,
  elevator, rudder, trim runs with pulleys `sheave`), `linkage_rod` (aileron bellcranks), `lever` (throttle, mixture,
  carb heat, flaps via `actuator_electric` flap motor), `rotary_control` (magneto key, fuel selector `valve_line`).
- **Fuel**: `tank_liquid` ×2 (wing tanks, 106 L each, integral bays in the `wing`), `valve_line` (selector, left,
  right, both, off), `pump_liquid` (electric boost pump), `filter` (strainer), `filler_neck` ×2, `sensor_level` ×2.
- **Electrical and avionics**: `battery_lead_acid` (24 V variant 13.6 Ah or 12 V), `alternator_vehicle`, `breaker`
  ×20, `toggle_switch`, `screen` ×2 (glass cockpit), `gauge_analogue` ×3 (standby airspeed, altimeter, attitude),
  `sensor_air_data` (pitot heated, static ports), `sensor_inertial`, `gnss_receiver`, `radio` ×2 (com, nav),
  `antenna` ×3, `lamp` (navigation, landing, taxi), `beacon_lightbar` (strobes, beacon), `audible_warning` (stall
  horn) with `sensor_presence` (stall vane).
- **Cabin**: `seat` ×4, `seat_belt` ×4 (four-point front), `trim_panel`, `vent_outlet`, `extinguisher`,
  `safety_equipment` (ELT).

**Swaps.**

1. *Constant-speed propeller:* `propeller` with its governor option; the crank flange matches; a propeller `lever` is
   added; the engine family's oil feed through the crank is enabled as a parameter.
2. *Tailwheel:* `landing_gear` main legs moved forward and a tailwheel; the validator shows the new ground angle and
   the centre of gravity in relation to the mains.
3. *Floats:* `landing_gear` floats; spray-rails are a parameter; water rudders are `rudder` modules with cables.

## Boat (BT)

A 7 m centre-console sport boat with a 150 kW outboard (sub-assembly) and a 12 V system.

- **Hull and deck**: the hull is a body designer shell (`shell_frame` with stringers, `panel_sandwich` GRP over foam
  core, deep-vee 21° deadrise drawn), `deck` (non-slip), `panel_sandwich` (console), `glazing` (console windscreen),
  `handrail` (bow rail, grab rails), `mooring_fitting` (cleats ×6, bow roller, rubbing strake, fenders ×4),
  `through_hull` ×4 (scuppers, live-well, transducer), `closure_panel` (hatches), `seal_profile`.
- **Outboard** (sub-assembly "150 kW outboard"): `engine_piston` (V6, 2.8 L variant, four-stroke, vertical crank,
  electronic injection), `fuel_injectors`, `throttle_body`, `ignition`, `starter_motor`, `alternator_vehicle`
  (flywheel-type stator variant), `pump_liquid` (raw-water impeller), `thermostat`, `exhaust_manifold` (through-hub
  exhaust via the leg), `drive_leg` (gearcase 1.85:1, 25 in shaft, power trim and tilt with `cylinder_hydraulic` and
  `pump_gear`), `propeller_marine` (stainless 3-blade 14.5 × 19 in), `controller` (engine), `shield` (cowl as a
  closure with `latch`es), transom bracket (`bracket` + `pin_joint`).
- **Steering and controls**: `rudder` (hydraulic helm kit: `pump_hand` helm pump at the wheel, `cylinder_hydraulic`
  on the outboard), `steering_wheel`, `lever` (binnacle throttle and shift with `control_cable`s, or electronic),
  `screen` (chart plotter and engine data), `toggle_switch` panel, `push_button` (start), `audible_warning` (horn).
- **Fuel**: `tank_liquid` (300 L aluminium under deck), `filler_neck` (deck fill), `valve_line` (anti-siphon),
  `filter` (water-separating), `hose` (fuel, ISO 7840 class), `pump_liquid` (hand primer bulb, diaphragm type).
- **Bilge and water**: `pump_liquid` ×2 (bilge 2,000 L/h with float `sensor_level`), `hose`, `through_hull`.
- **Electrical**: `battery_lead_acid` ×2 (start and house, AGM), `switch_power` (battery switch 1-2-both),
  `breaker` panel, `cable` (tinned marine wire), `lamp` (navigation sidelights, all-round light), `floodlight` (deck),
  `gnss_receiver`, `sensor_ranging` (sonar transducer), `radio` (marine VHF), `antenna`.
- **Seating and safety**: `seat` (leaning post, bench), `safety_equipment` (life jackets ×6, ring, flares),
  `extinguisher` ×2, `anchor` (scoop 10 kg) on `chain_lifting`
  and `rope` rode, `winch_drum` (windlass with gypsy).

**Swaps.**

1. *Twin outboards:* two outboard sub-assemblies; the transom bracket and the helm cylinder tie bar
   (`linkage_rod`) are added; fuel and electrical branch through `fitting`s and a second battery.
2. *Inboard with stern drive:* `engine_piston` (V8 marine) inboard with `heat_exchanger_liquid` closed cooling and
   `drive_leg` (stern drive); the transom gains a `through_hull` exhaust.
3. *Jet drive:* `waterjet` behind an inboard; the hull's intake is drawn; the `rudder` is removed (jets steer by
   nozzle).

## Trailer (TL)

A twin-axle braked plant trailer, 3.5 t gross, ball coupling with overrun brakes, towed by the Pickup.

- **Chassis**: `chassis_rail` ×2 (pressed C, galvanised), `cross_member` ×5, drawbar (`tube_structural` A-frame),
  `deck` (timber 3.6 × 1.8 m with steel edges), `step` (ramps ×2 with `closure_hinge`s and `spring_mechanical`
  assistance), `load_restraint` (lashing rings ×8, straps).
- **Running gear**: torsion axles (`axle_beam` with rubber-in-tube torsion elements, `torsion_bar` variant) ×2,
  `wheel_hub` ×4, `brake_drum` ×4 (with reverse-release shoes, a **service insert**), `tyre` ×4 (195/55R10 C),
  `wheel_rim` ×4, `shield` (mudguards).
- **Coupling and brakes**: `trailer_coupling` (3.5 t overrun device with damper and handbrake), `control_cable`
  ×4 (brake cables to the drums, with an equaliser `linkage_rod`), breakaway cable (`control_cable` variant),
  `jockey_leg`, `lifting_point` ×4.
- **Electrical**: `connector_power` (13-pin plug, `E-TRL`), `cable` (harness), `lamp` ×4 (combination rear lamps,
  side markers ×4, plate lamp), `plate_marking`, reflectors (an option of `lamp`).

**Swaps.**

1. *Electric brakes:* `brake_drum`s with electromagnets (`actuator_electric` variant); the coupling becomes unbraked;
   the Pickup's brake controller program drives them through pin 9 of the 13-pin socket.
2. *Tipping body:* `cylinder_hydraulic` with `pump_gear` on a `motor_dc` and a `battery_lead_acid`, a `pin_joint`
   hinge at the rear; the deck becomes a tipping body (`panel_skin` sides, `closure_panel` tailgate).
