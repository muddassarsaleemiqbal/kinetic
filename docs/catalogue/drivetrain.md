# Drivetrain

Torque reaches a wheel, a propeller, a rotor or a pump only through placed shafts, couplings, gears, belts or chains
(plan, 14.1). Each family is a joint or a set of bodies in the multibody solver with its real inertia, compliance,
backlash and losses (17.6a), and each is drawn turning at its simulated angle, with cutaways showing the gears inside
(14.2).

There is one gearbox family per mechanical principle, not one per vehicle. The first game's 17 fixed gearboxes
(`gearbox_crane`, `gearbox_truck`, `gearbox_sport`, `gearbox_manual_truck`...) become presets of
`gearbox_layshaft` and `gearbox_planetary_auto`, with the gear count and every ratio dialled in.

## Clutches and converters

### `flywheel`: flywheel and flexplate

- **Covers:** the module between a crankshaft and what it drives: solid flywheels with starter ring gears and clutch
  faces, dual-mass flywheels, flexplates for torque converters, generator coupling hubs; to SAE J620 sizes 6.5 to 24 in.
- **Parameters:** type; SAE J620 size; mass and inertia (from its shape); ring gear teeth and module; crank flange bolt
  pattern.
- **Stretch and snap:** the size snaps to SAE J620; the rim's width and the mass stretch within it; ring gear teeth
  whole.
- **Presets (8):** V8 flexplate (Pickup), 240 mm clutch flywheel, dual-mass flywheel, SAE J620 11.5 in genset flywheel,
  SAE J620 14 in (1 MW set).
- **Options:** timing marks and trigger teeth for a crank sensor.
- **Interfaces:** accepts the crank's bolt pattern (`M-BOLT`); offers `M-FLANGE` SAE J620 face for a clutch, a converter
  or a flexible disc, and `M-GEAR` ring gear for a starter.
- **Simulation:** inertia smoothing firing pulses (a light flywheel revs fast and idles roughly); a dual-mass flywheel's
  springs isolate torsional vibration and wear out; ring gear teeth wear where starters always engage.
- **Look:** machined clutch face, ring gear teeth, balance drillings.
- **Use:** changed with the clutch.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR.
- **Phase:** 2 A.

### `clutch_friction`: dry friction clutch

- **Covers:** dry single- and twin-plate clutches with diaphragm springs, 160 to 430 mm, for cars, trucks, cranes,
  tractors and PTOs; centrifugal clutches for small engines and helicopter belt drives as a variant.
- **Parameters:** friction diameter; plate count; clamp load; friction material (organic, ceramic-metallic); actuation
  (cable, hydraulic slave, air-assisted, electric actuator for automated boxes, centrifugal shoes); torsional damper
  springs.
- **Stretch and snap:** diameter snaps to the common sizes (in 10 mm steps up to 430 mm); clamp load stretches within
  the cover's range; the flywheel face snaps to SAE J620.
- **Presets (10):** 240 mm car, 280 mm sports twin-plate, 430 mm truck, centrifugal 120 mm, helicopter belt-drive
  engagement clutch.
- **Options:** self-adjusting cover; dual-mass flywheel pairing.
- **Interfaces:** `M-FLANGE` to the flywheel; `M-SPLINE` to the gearbox input; release bearing to its actuator.
- **Simulation:** torque capacity from clamp load × friction × radius × surfaces; slip heating with fade and burning;
  wear thinning the plate (the bite point moves); judder from contamination.
- **Look:** diaphragm fingers, damper springs and lining rivets in cutaway, the release fork moving with the pedal.
- **Use:** pedal free play adjusted; replaced when it slips.
- **Vehicles:** SC (option), CR (automated box), HE (belt-drive engagement).
- **Phase:** 2 B.

### `clutch_wet`: wet multi-plate clutch

- **Covers:** oil-cooled multi-plate clutches and brakes, standalone or as building blocks in gearboxes, transfer
  cases, limited-slip differentials, hybrid disconnect clutches and PTOs.
- **Parameters:** plate count; diameters; actuation (hydraulic piston, electromagnetic ball ramp, spring-applied);
  oil supply.
- **Stretch and snap:** plate count and diameter stretch within the housing; plates keep their real thickness.
- **Presets (6):** hybrid disconnect clutch (SUV), on-demand 4×4 coupling, PTO clutch, brake band set.
- **Options:** controller-modulated pressure.
- **Interfaces:** `M-SPLINE` inner and outer; `F-PORT` apply pressure; `E-CONN`.
- **Simulation:** torque from apply pressure, drag torque when open (oil viscosity, cold mornings), heat into oil.
- **Look:** plate stack and piston in cutaway.
- **Use:** none by hand: inside a housing.
- **Vehicles:** SUV, PU (transfer case option), CR, EX (PTO).
- **Phase:** 2 B.

### `clutch_overrunning`: freewheel

- **Covers:** sprag and roller one-way clutches, helicopter freewheel units, starter overrunning clutches, bicycle-
  style ratchets.
- **Parameters:** type; torque rating; size.
- **Stretch and snap:** sized by torque rating.
- **Presets (4):** helicopter freewheel, sprag 500 N·m, roller clutch.
- **Options:** lockable (backstop).
- **Interfaces:** `M-SPLINE` both sides.
- **Simulation:** drives one way, freewheels the other (the rotor keeps turning when the engine stops: autorotation);
  sprags wear and slip.
- **Look:** sprag elements in cutaway.
- **Use:** inspected at overhaul.
- **Vehicles:** HE.
- **Phase:** 5 A.

### `torque_converter`: torque converter

- **Covers:** three-element torque converters with lock-up clutches, 230 to 430 mm, for cars, trucks, cranes and
  machines.
- **Parameters:** diameter; capacity factor (K) curve; stall torque ratio (1.6 to 3.0); lock-up clutch; stator one-way
  clutch.
- **Stretch and snap:** diameter stretches in 1 mm steps; the K-factor curve scales by similarity with diameter (torque
  capacity with diameter to the fifth power); the flexplate snaps to the engine's flywheel standard.
- **Presets (6):** 300 mm light truck (Pickup), 260 mm car, 360 mm crane, 330 mm machine.
- **Options:** controller-modulated lock-up; damper in the lock-up.
- **Interfaces:** `M-FLANGE` flexplate; `M-SPLINE` turbine shaft into the gearbox.
- **Simulation:** fluid coupling with torque multiplication from the converter's characteristic; heat into the gearbox
  oil at stall (long stalls cook the oil); lock-up clutch slip.
- **Look:** pump, turbine and stator blades in cutaway.
- **Use:** none by hand.
- **Vehicles:** PU, CR, TR (hydrodynamic option).
- **Phase:** 2 A.

## Gearboxes

### `gearbox_layshaft`: layshaft gearbox

- **Covers:** every gearbox built on layshafts: manual gearboxes (3 to 8 speeds), truck range and splitter boxes (9 to
  18 speeds), automated manuals, dual-clutch boxes (6 to 9 speeds), sequential dog boxes, and the crane's automated
  box.
- **Parameters:** speed count; every ratio (from 0.6 to 15:1) and reverse; shift (synchromesh, dog); actuation (hand
  lever via cables or rods, electro-pneumatic, electro-hydraulic); clutches (single, dual); range and splitter
  sections; input and output standards; parking pawl.
- **Stretch and snap:** speed count is a whole number; each ratio stretches freely and the gears regenerate with whole
  tooth counts at a real module (ISO 54), so the achieved ratio is shown beside the asked one; the case grows with
  the gears' widths and centres. Never a scaled box.
- **Presets (10):** 6-speed manual car, 6-speed sports manual, 7-speed dual-clutch (sports car), 12-speed automated
  truck, 16-speed truck manual, 5-speed sequential.
- **Options:** PTO aperture (SAE J704); retarder mount; oil cooler ports.
- **Interfaces:** `M-SPLINE` input; `M-FLANGE` output; `M-FLANGE` SAE J617 bell housing; `E-CONN`; `F-AIR` or
  `F-PORT` for actuators.
- **Simulation:** each gear pair a ratio coupling with mesh losses; synchros with friction cones (crunching when
  rushed); dog engagement; oil churning losses with temperature; gear and bearing wear; gear teeth break under shock.
- **Look:** cutaway with the selected gear's dog engaged, shift forks moving, oil level; ribbed cast case.
- **Use:** oil changed; shift linkage adjusted.
- **Vehicles:** SC, CR.
- **Phase:** 2 B.

### `gearbox_planetary_auto`: planetary automatic gearbox

- **Covers:** automatic gearboxes built from planetary sets, clutches and brakes behind a torque converter or a wet
  start clutch: 4 to 10 speeds, for cars, trucks, buses, cranes and machines; powershift boxes for machines as a
  variant.
- **Parameters:** speed count and ratios (from the chosen layout of planetary sets: Simpson, Ravigneaux, Lepelletier,
  or three to four simple sets); torque rating; starting element (converter or wet clutch); valve body with shift
  solenoids; parking pawl; transfer of control to a placed controller.
- **Stretch and snap:** ratios come from tooth counts of the planetary sets (sun, planets, ring with whole teeth and
  assembly conditions met); the player picks the speed count and the target spread, and the family finds the nearest
  real tooth counts; the case grows with the sets.
- **Presets (8):** 6-speed light truck (Pickup), 8-speed with wet start clutch for hybrids (SUV), 7-speed heavy (crane),
  10-speed.
- **Options:** PTO; integral retarder; external cooler.
- **Interfaces:** `M-SPLINE` input from the converter; `M-FLANGE` output or a transfer case flange; `F-PORT` cooler;
  `E-CONN` solenoids and sensors.
- **Simulation:** planetary kinematics with clutch and brake slip during shifts (shift quality from pressure profiles
  set by the controller program); fluid temperature, slipping and burning clutches when the fluid is low; limp mode is
  the controller's choice, not the gearbox's.
- **Look:** cutaway showing planetaries turning at their speeds, clutch packs, valve body below.
- **Use:** fluid checked hot; cooler lines leak.
- **Vehicles:** PU, SUV, CR.
- **Phase:** 2 A.

### `gearbox_cvt`: continuously variable gearbox

- **Covers:** push-belt and chain CVTs for small cars, rubber-belt CVTs for small vehicles.
- **Parameters:** ratio range (spread 5 to 7); torque rating; belt type; launch device.
- **Stretch and snap:** spread and pulley sizes stretch within the type.
- **Presets (2):** car push-belt CVT, small-vehicle rubber belt.
- **Options:** none.
- **Interfaces:** as `gearbox_layshaft`.
- **Simulation:** ratio set by pulley clamping from its controller; belt slip and wear.
- **Look:** variable pulleys moving apart in cutaway.
- **Use:** fluid changed.
- **Vehicles:** none of the planned ready-builts; players' builds.
- **Phase:** 7 C.

### `transfer_case`: transfer case

- **Covers:** part-time chain-driven transfer cases with a low range (2.0 to 2.7:1), full-time cases with a planetary
  or bevel centre differential and lock, on-demand cases with a wet clutch; geared drop boxes for trucks and cranes.
- **Parameters:** type; low-range ratio; front output offset; chain or gear drive; centre differential split;
  shift actuation (lever, motor).
- **Stretch and snap:** the output offset stretches freely (the chain length follows at its pitch); ratios come from
  whole tooth counts.
- **Presets (5):** part-time 2.64:1 (Pickup), full-time with centre lock, on-demand, crane drop box with inter-axle
  splitter.
- **Options:** PTO; neutral for flat towing.
- **Interfaces:** `M-SPLINE` input; `M-FLANGE` outputs; `E-CONN` shift motor and sensors.
- **Simulation:** gears, chain and differential as ratio couplings; wind-up in part-time 4×4 on grip (tyre scrub on
  tarmac, real); chain stretch.
- **Look:** chain and sprockets in cutaway; shift motor on the case.
- **Use:** shifted standing still or rolling slowly.
- **Vehicles:** PU, CR.
- **Phase:** 2 A.

### `gearbox_fixed`: fixed-ratio gearbox

- **Covers:** fixed-ratio gearboxes: right-angle bevel drives, offset and drop boxes, speed increasers and reducers,
  pump-drive splitter boxes with several outputs, helicopter main gearboxes (spiral bevel and planetary), tail rotor
  and intermediate gearboxes, electric drive reductions, marine reverse-reduction gearboxes.
- **Parameters:** layout (inline helical, offset, right angle, splitter with 2 to 4 outputs, bevel plus planetary);
  each stage's ratio; torque rating; lubrication (splash, pump, with cooler); mounting.
- **Stretch and snap:** ratios from whole tooth counts at real modules; the housing grows with the gears; outputs placed
  freely around a splitter's main gear.
- **Presets (10):** helicopter main gearbox about 6:1 with tail take-off, tail rotor 90° gearbox, e-axle reduction about
  9:1 (SUV), pump splitter box with three pads (excavator option), marine reverse-reduction 2:1, rail axle gearbox.
- **Options:** chip detector (with `sensor_presence`); oil pump and cooler.
- **Interfaces:** `M-SPLINE` and `M-FLANGE` shafts; `M-FLANGE` pads; `F-PORT` oil.
- **Simulation:** ratio couplings with mesh losses; oil temperature; chips from wearing gears.
- **Look:** cutaway with turning gears, cooling fins, chip detector plug.
- **Use:** oil checked through a sight glass.
- **Vehicles:** HE, SUV, BT, TR, EX (option).
- **Phase:** 5 A.

### `gearbox_planetary`: planetary drive

- **Covers:** compact planetary reductions with one to three stages: track final drives, swing drives, winch drives,
  wheel hub reductions, slew drives; ratios 3:1 to 200:1, output torque 1 to 300 kN·m.
- **Parameters:** stages and ratios; output (spline, flange, sprocket hub, pinion, drum); input (SAE J744 motor
  flange); integrated brake (`brake_multidisc`); bearings.
- **Stretch and snap:** ratios from whole tooth counts; the housing follows the ring gear; output bolt pattern repeats
  at its pitch.
- **Presets (8):** 20 t excavator travel drive, 20 t swing drive with pinion, crane winch drive, crane hub reduction,
  slew drive.
- **Options:** freewheel disconnect (towing); oil level plug and drain.
- **Interfaces:** `M-FLANGE` motor input; outputs as chosen; `F-PORT` brake release.
- **Simulation:** planetary ratio coupling with efficiency; oil heating; gear wear; seal failure lets oil out and
  gears die.
- **Look:** planets turning in cutaway; hub with drain plugs.
- **Use:** oil changed at the plugs.
- **Vehicles:** EX, CR.
- **Phase:** 5 A.

## Differentials

### `differential`: differential and final drive

- **Covers:** axle differentials with a ring and pinion (hypoid or spiral bevel, ring 180 to 400 mm), open, limited-slip
  (clutch type, helical torque-sensing, viscous), lockable (air, electric, cable lockers) and spools; inter-axle
  differentials; centre differentials outside transfer cases; final drive ratio 2.5:1 to 6.5:1.
- **Parameters:** ring gear diameter; final ratio (from whole tooth counts); type; lock actuation; carrier style (banjo
  drop-in, Salisbury integral, independent housing).
- **Stretch and snap:** ratios from whole teeth; ring size snaps to 5 mm steps within load classes; the carrier fits
  its `axle_beam` or independent housing.
- **Presets (10):** pickup rear 9.75 in-class 3.73:1 with electric locker, pickup front independent 3.73:1, SUV rear
  e-axle differential, sports car helical limited-slip, crane hub-reduction axle 4.1:1.
- **Options:** breather; temperature sensor.
- **Interfaces:** `M-FLANGE` pinion; `M-SPLINE` side gears to axle shafts; `M-BOLT` carrier to housing; `E-CONN` or
  `F-AIR` locker.
- **Simulation:** differential kinematics with friction (locking torque for limited-slip types); ring and pinion mesh
  loss; whine from wear; teeth break when a locked axle shocks; overheating when oil is low.
- **Look:** cutaway showing spider gears turning when wheels differ in speed; ribbed cover with filler plug.
- **Use:** oil changed; lockers engaged from the cab.
- **Vehicles:** PU, SUV, SC, CR.
- **Phase:** 2 A.

## Shafts and joints

### `shaft`: shaft

- **Covers:** propeller shafts (one- and two-piece with centre bearings), half shafts, full-floating axle shafts,
  jackshafts, line shafts, steering intermediate shafts, rotor masts, tail rotor drive shafts with hanger bearings,
  marine propeller shafts.
- **Parameters:** length; tube outside diameter and wall, or solid diameter; material (steel, aluminium, carbon
  fibre); ends (yokes, splines, flanges, tapers); slip joint; centre bearing.
- **Stretch and snap:** length stretches freely; diameters and walls snap to tube series; the critical speed is checked
  against the maximum shaft speed and the builder warns when a centre bearing is needed.
- **Presets (12):** pickup front and rear prop shafts, pickup half shafts, SUV half shafts, tail rotor drive shaft,
  marine 30 mm shaft, axle shaft full-floating.
- **Options:** balancing weights; dampers.
- **Interfaces:** `M-SPLINE`, `M-FLANGE` and tapers at ends; `M-BEARING` supports.
- **Simulation:** torsional compliance and backlash (17.6a); whirl near critical speed; twists and snaps at its
  strength; imbalance vibration.
- **Look:** balancing weights welded on, grease points, rotation visible.
- **Use:** joints greased; balance weights checked.
- **Vehicles:** PU, SUV, SC, HE, BT, CR, TR, G20, G250, G1M (couplings).
- **Phase:** 2 A.

### `universal_joint`: universal joint

- **Covers:** Hooke's (cross and bearing) joints and double cardan joints, torque classes from steering joints to
  heavy truck drive lines.
- **Parameters:** torque class; cross size; yoke types (weld, flange, slip, end yoke); operating angle (up to 15° for
  drive lines, more for steering).
- **Stretch and snap:** sized by torque class (our numbered series aligned with `M-FLANGE`).
- **Presets (8):** steering joint, car prop shaft joint, truck joint, double cardan.
- **Options:** greaseable or sealed.
- **Interfaces:** yokes to `shaft` and flanges.
- **Simulation:** non-constant velocity (speed fluctuates at twice shaft speed unless phased and equal-angled, as the
  solver shows); needle bearings wear and clunk.
- **Look:** cross with bearing caps and circlips, grease nipple.
- **Use:** greased; replaced when it clunks.
- **Vehicles:** PU, CR, BT, TR, and steering columns.
- **Phase:** 2 A.

### `cv_joint`: constant-velocity joint

- **Covers:** ball-type fixed joints (to about 47° articulation), tripod and double-offset plunging joints, with boots.
- **Parameters:** size class; type; articulation; plunge; boot material.
- **Stretch and snap:** sized by torque class.
- **Presets (6):** car outboard fixed, inboard tripod, SUV joints, high-angle off-road.
- **Options:** boot clamp type.
- **Interfaces:** `M-SPLINE` to shaft and hub; `M-FLANGE` inboard.
- **Simulation:** constant velocity; a torn boot lets grit in and the joint clicks then fails.
- **Look:** convoluted boot moving with the angle, clamps.
- **Use:** boots inspected and replaced.
- **Vehicles:** PU (front), SUV, SC.
- **Phase:** 2 A.

### `flexible_coupling`: flexible coupling

- **Covers:** couplings between two shafts: elastomeric jaw, tyre and block couplings, flexible discs (SAE J620) for
  single-bearing generators, steel disc couplings for helicopters and turbines, gear couplings, rubber donuts on prop
  shafts.
- **Parameters:** type; torque rating; torsional stiffness; misalignment allowance; flange standards on each side.
- **Stretch and snap:** sized by torque; flanges snap to their standards.
- **Presets (8):** SAE J620 14 in flex disc (1 MW set), 11.5 in (250 kVA set), jaw coupling for a pump, tyre coupling,
  helicopter disc pack.
- **Options:** spacer.
- **Interfaces:** `M-FLANGE` both sides.
- **Simulation:** torsional spring and damper that tunes the drive line's torsional resonance; rubber heats and
  fatigues; misalignment wears it.
- **Look:** rubber elements between flanges, bolts.
- **Use:** inspected for cracks.
- **Vehicles:** G20, G250, G1M, HE, EX (pump drive), TR.
- **Phase:** 5 A.

### `pto`: power take-off

- **Covers:** gearbox-mounted PTOs (SAE J704 six- and eight-bolt), engine front and rear PTOs, split-shaft PTOs, and
  agricultural PTO stubs (ISO 500).
- **Parameters:** type; ratio; output (SAE J744 pump flange, flange, ISO 500 stub); engagement (air, electric,
  hydraulic, manual); torque rating.
- **Stretch and snap:** sized by torque; ratio from tooth counts; flanges snap to standards.
- **Presets (5):** six-bolt gearbox PTO with SAE B pump flange, engine rear PTO, split-shaft PTO, ISO 500 type 1.
- **Options:** overspeed protection in its controller.
- **Interfaces:** `M-FLANGE` to aperture; output as chosen; `F-AIR` or `E-CONN` engagement.
- **Simulation:** gears engaged by its actuator only; damages gears when engaged moving.
- **Look:** small gear housing with engagement cylinder.
- **Use:** engaged from the cab.
- **Vehicles:** CR (pump drives on the excavator are the engine's own pads).
- **Phase:** 5 A.

### `retarder`: retarder

- **Covers:** hydrodynamic retarders on gearbox outputs and electromagnetic (eddy current) retarders on drive lines.
- **Parameters:** type; braking torque (1 to 4 kN·m); cooling (into the engine coolant or air).
- **Stretch and snap:** sized by torque class.
- **Presets (2):** hydrodynamic 3.5 kN·m, eddy current 2 kN·m.
- **Options:** none.
- **Interfaces:** `M-FLANGE`; `F-SPIGOT` coolant (hydrodynamic); `E-STUD` (eddy current).
- **Simulation:** torque from fill or excitation, heat into the cooling system (fades when the coolant is hot).
- **Look:** ribbed housing, glowing rotor in cutaway at load (eddy current).
- **Use:** stalk-controlled through a controller.
- **Vehicles:** CR.
- **Phase:** 5 B.

## Gears, belts and chains

### `gear_pair`: open gear pair

- **Covers:** spur, helical, bevel, worm and rack-and-pinion gears as separate parts for builders; modules 0.5 to 25
  (ISO 54).
- **Parameters:** type; module; tooth counts; face width; helix angle; pressure angle; material (steel, case-hardened,
  cast iron, nylon); hub and bore.
- **Stretch and snap:** module snaps to ISO 54; teeth are whole numbers; face width stretches freely.
- **Presets (12):** module 2 to 10 spur pairs, worm 30:1, rack module 4.
- **Options:** guard (`grille_vent` or `plate_bent`).
- **Interfaces:** `M-GEAR` to its mate; `M-KEY` or `M-SPLINE` bore.
- **Simulation:** ratio coupling at true tooth phase (14.2); tooth bending and pitting per ISO 6336; backlash.
- **Look:** involute teeth drawn true, meshing visibly.
- **Use:** builders compose their own gear trains.
- **Vehicles:** none of the planned ready-builts directly (their gears are inside housings); players' builds and the
  physics lab.
- **Phase:** 2 B.

### `belt_drive`: belt drive

- **Covers:** V-belt, narrow wedge, ribbed and synchronous belt drives with pulleys, tensioners and idlers: engine
  accessory drives, helicopter belt drives, fan drives, machine drives.
- **Parameters:** belt section (ISO 4184, ISO 9982, ISO 13050); rib or belt count; pulley diameters and positions;
  tensioner (automatic spring, fixed, adjustable); idlers.
- **Stretch and snap:** pulley positions and diameters stretch freely (above the section's minimum diameter); the belt
  length snaps to the nearest available belt length; ribs are whole numbers.
- **Presets (8):** V8 serpentine (Pickup, 6PK), heavy-duty 8PK, helicopter multi-V drive, fan drive 2 × SPB.
- **Options:** clutched pulley; overrunning alternator pulley.
- **Interfaces:** `M-BELT` on every pulley.
- **Simulation:** each pulley a ratio coupling with belt creep and slip (squeal when wet or loose); belt wear and
  cracks; snaps and stops everything it drove.
- **Look:** belt running at its speed, ribs visible, tensioner arm moving with load.
- **Use:** tension checked; belt changed by releasing the tensioner.
- **Vehicles:** PU, SUV, SC, HE, LA (alternator), BT, G20, G250, G1M, CR, EX, TR.
- **Phase:** 2 A.

### `chain_drive`: chain drive

- **Covers:** roller chain drives (ISO 606), silent chains (transfer cases, camshafts), timing chains, with sprockets
  and tensioners.
- **Parameters:** chain number; strands; sprocket teeth; centres; tensioner.
- **Stretch and snap:** centres stretch freely and the link count follows (even counts preferred); teeth whole.
- **Presets (6):** 08B simplex, 16B duplex, transfer case silent chain, timing chain.
- **Options:** oiler; guard.
- **Interfaces:** `M-CHAIN`.
- **Simulation:** ratio coupling with polygon effect; stretch with wear; jumps teeth when slack; snaps.
- **Look:** links articulating around sprockets.
- **Use:** tension adjusted; lubricated.
- **Vehicles:** PU (transfer case), players' builds.
- **Phase:** 2 B.
