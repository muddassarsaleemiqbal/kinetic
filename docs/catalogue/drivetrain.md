# Drivetrain

Torque reaches a wheel, a propeller, a rotor or a pump only through placed shafts, couplings, gears, belts or chains
(plan, 14.1). Each family is a joint or a set of bodies in the multibody solver with its real inertia, compliance,
backlash and losses (17.6a), and each is drawn turning at its simulated angle, with cutaways showing the gears inside
(14.2).

There is one gearbox family per mechanical principle, not one per vehicle. The first game's 17 fixed gearboxes
(`gearbox_crane`, `gearbox_truck`, `gearbox_sport`, `gearbox_manual_truck`...) become presets of the stepped gearbox
families, with the gear count and every ratio dialled in. The gearboxes are in `gearboxes.md`; this file holds the
clutches and converters, their actuators, the differentials, shafts, joints, couplings, PTOs, retarders, gears, belts
and chains.

## Clutches and converters

### `flywheel`: flywheel and flexplate

- **Covers:** the module between a crankshaft and what it drives: solid flywheels with starter ring gears and clutch
  faces, dual-mass flywheels, flexplates for torque converters, generator coupling hubs; to SAE J620 sizes 6.5 to 24 in.
- **Parameters:** type; SAE J620 size; mass and inertia (from its shape); ring gear teeth and module; crank flange bolt
  pattern.
- **Stretch and snap:** the size snaps to SAE J620; the rim's width and the mass stretch within it; ring gear teeth
  whole.
- **Presets (8):** flexplate with trigger teeth (Pickup), 240 mm clutch flywheel, dual-mass flywheel, SAE J620 11.5 in
  genset flywheel, SAE J620 14 in (1 MW set).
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

- **Covers:** dry single- and twin-plate clutches with diaphragm springs, 160 to 430 mm: car clutches, and heavy truck
  and machine clutches of 395 to 430 mm, single- and dual-plate, push-type and pull-type, rated to about 3,500 N·m;
  clutches for tractors and PTOs; centrifugal clutches for small engines and helicopter belt drives as a variant. The
  cover, the driven plates and the release bearing are this module; what moves the bearing is a `clutch_actuator`
  (or a cable, a lever or a release fork drawn as part of it for simple builds).
- **Parameters:** friction diameter; plate count (one or two); clamp load; release type (push, where the bearing
  presses the diaphragm fingers, or pull, where it draws them back, common on heavy trucks for its lower pedal effort);
  release bearing; torsional damper springs (rates and stages, a pre-damper for idle rattle); centrifugal shoes for the
  variant.
- **Stretch and snap:** diameter snaps to the common sizes (in 10 mm steps up to 430 mm); clamp load stretches within
  the cover's range; the flywheel face snaps to SAE J620 sizes (heavy clutches to the 14 in and larger flywheels).
- **Presets (12):** 240 mm car, 280 mm sports twin-plate, 395 mm truck single-plate push, 430 mm truck single-plate pull
  self-adjusting, 400 mm dual-plate pull (3,500 N·m), centrifugal 120 mm, helicopter belt-drive engagement clutch.
- **Options:**
  - self-adjusting cover (keeps the clamp load and release travel as the facings wear, as real heavy clutches do);
    dual-mass flywheel pairing; the cover's release ring for an air-assisted servo or a concentric actuator;
  - **service insert, the driven plate** (chosen here, swapped on foot): facing material, organic (smooth take-up,
    friction about 0.3, fades above about 250 °C), ceramic-metallic buttons (friction about 0.4 and higher heat
    tolerance, but grabbing take-up and faster flywheel wear) or aramid-reinforced organic; damper spring stage.
- **Interfaces:** `M-FLANGE` to the flywheel; `M-SPLINE` to the gearbox input (SAE and ISO 4156 splines, 1.75 in and 2
  in 10-spline for heavy boxes); the release bearing's face to a `clutch_actuator`, a fork or a cable.
- **Simulation:** torque capacity from clamp load × friction × mean radius × surfaces; slip heating with fade and
  burning; wear thinning the facings (on a manual cover the bite point moves; a self-adjusting cover holds it until the
  adjuster runs out); judder from contamination; a clutch brake (on `gearbox_compound`) loads the release bearing at the
  end of the pedal's travel.
- **Look:** diaphragm fingers, damper springs and lining rivets in cutaway, the release bearing moving with its actuator.
- **Use:** pedal free play or the wear indicator checked; replaced when it slips.
- **Vehicles:** SC (manual option), CR (behind the converter as the separating clutch), HE (belt-drive engagement).
- **Phase:** 2 B.

### `clutch_actuator`: clutch actuator

- **Covers:** the units that move a clutch's release bearing: external hydraulic slave cylinders with a fork,
  hydraulic concentric slave cylinders (CSC) round the input shaft, pneumatic concentric actuators for automated truck
  boxes, air-assisted clutch servos (a hydraulic input from the pedal's master cylinder boosted by an air piston, the
  usual heavy-truck release), and electric clutch actuators (motor with a worm or ball screw and a position sensor) for
  automated manuals. Release forces 0.5 to 15 kN, travel 8 to 50 mm.
- **Parameters:** type; piston diameter and stroke; boost ratio (servo); air or hydraulic supply; position and wear
  sensors; motor rating (electric).
- **Stretch and snap:** bore and stroke snap to the type's series; a concentric actuator's bore follows the gearbox's
  input shaft and bell housing pattern; hose and air ports keep their standard sizes.
- **Presets (6):** car hydraulic CSC, car external slave with fork, truck air-assisted servo, truck pneumatic
  concentric actuator with travel sensor, electric clutch actuator, machine hydraulic slave.
- **Options:** bleed extension; integrated wear sensor.
- **Interfaces:** `M-BOLT` to the bell housing or gearbox front; `F-BRAKE` (from a `master_cylinder`) or `F-AIR`;
  `E-CONN` sensors and motor.
- **Simulation:** release force from pressure × area (and the servo's air boost) against the diaphragm's force curve;
  a leaking seal gives a sinking pedal and a dragging clutch; no air on an air servo gives a heavy pedal, as in a real
  truck; an electric actuator follows its controller's position command and slips the clutch only as commanded.
- **Look:** cylinder with bleed nipple and hose, air servo with its breather and stroke indicator, actuator motor with
  connector.
- **Use:** bled after a hose change; the servo's stroke checked as the clutch wears.
- **Vehicles:** CR, SC (manual option), PU (manual option).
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
  machines; the converter module ahead of a heavy automated box (converter, lock-up and a separating dry clutch behind
  it, so the box shifts as a manual while the converter launches heavy loads).
- **Parameters:** diameter; capacity factor (K) curve; stall torque ratio (1.6 to 3.0); lock-up clutch; stator one-way
  clutch.
- **Stretch and snap:** diameter stretches in 1 mm steps; the K-factor curve scales by similarity with diameter (torque
  capacity with diameter to the fifth power); the flexplate snaps to the engine's flywheel standard.
- **Presets (6):** 300 mm light truck with a low-stall diesel curve (Pickup), 260 mm car, 360 mm converter module for
  a heavy automated box (crane), 330 mm machine powershift converter.
- **Options:** controller-modulated lock-up; damper in the lock-up.
- **Interfaces:** `M-FLANGE` flexplate; `M-SPLINE` turbine shaft into the gearbox.
- **Simulation:** fluid coupling with torque multiplication from the converter's characteristic; heat into the gearbox
  oil at stall (long stalls cook the oil); lock-up clutch slip.
- **Look:** pump, turbine and stator blades in cutaway.
- **Use:** none by hand.
- **Vehicles:** PU, CR, TR (hydrodynamic option).
- **Phase:** 2 A.

## Differentials

### `differential`: differential and final drive

- **Covers:** axle differentials with a ring and pinion (hypoid or spiral bevel, ring 180 to 400 mm), open, limited-slip
  (clutch type, helical torque-sensing, viscous), lockable (air, electric, cable lockers) and spools; inter-axle
  differentials; centre differentials outside transfer cases; final drive ratio 2.5:1 to 6.5:1.
- **Parameters:** ring gear diameter; final ratio (from whole tooth counts); type; lock actuation; carrier style (banjo
  drop-in, Salisbury integral, independent housing).
- **Stretch and snap:** ratios from whole teeth; ring size snaps to 5 mm steps within load classes; the carrier fits
  its `axle_beam` or independent housing.
- **Presets (10):** pickup rear 9.75 in-class 3.55:1 with clutch-type limited slip, pickup front independent 3.55:1,
  SUV rear e-axle differential, sports car transaxle differential with electronically controlled clutch limited slip,
  crane hub-reduction axle 4.1:1.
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
  marine propeller shafts, and torque-tube drive lines (a slim shaft turning at engine speed on bearings inside a
  rigid tube bolted between a front engine's bell housing and a rear transaxle, replaced as one unit).
- **Parameters:** length; tube outside diameter and wall, or solid diameter; material (steel, aluminium, carbon
  fibre); ends (yokes, splines, flanges, tapers); slip joint; centre bearing; torque tube (tube section and material,
  support bearing count, flanges at each end).
- **Stretch and snap:** length stretches freely; diameters and walls snap to tube series; the critical speed is checked
  against the maximum shaft speed and the builder warns when a centre bearing is needed.
- **Presets (12):** pickup front and rear prop shafts, pickup half shafts, SUV half shafts, sports car carbon shaft in
  an aluminium torque tube, tail rotor drive shaft, marine 30 mm shaft, axle shaft full-floating.
- **Options:** balancing weights; dampers.
- **Interfaces:** `M-SPLINE`, `M-FLANGE` and tapers at ends; `M-BEARING` supports.
- **Simulation:** torsional compliance and backlash (17.6a); whirl near critical speed; twists and snaps at its
  strength; imbalance vibration; a torque tube carries the engine's and transaxle's reaction as one stiff structure
  between them, and its support bearings wear and hum.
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

- **Covers:** hydrodynamic retarders on gearbox outputs (standalone, or integral on the rear of a `gearbox_compound`
  or `gearbox_planetary_auto`) and electromagnetic (eddy current) retarders on drive lines.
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
- **Presets (8):** I6 diesel serpentine 8PK (Pickup), V8 serpentine 6PK, heavy-duty 10PK, helicopter multi-V drive,
  fan drive 2 × SPB.
- **Options:**
  - clutched pulley; overrunning alternator decoupler pulley;
  - **service insert, the belt** (chosen here, swapped on foot): EPDM ribbed (the default, long life, wears without
    cracking), chloroprene (older, cracks with age and heat), aramid-cord heavy-duty (less stretch under high loads such
    as an A/C compressor and a big alternator), elastic stretch-fit (for drives with no tensioner, fitted with a tool);
    for V-belts, wrapped or raw-edge cogged (cooler running, smaller pulleys). Each changes slip, squeal, heat and life.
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
