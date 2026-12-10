# Farm implements

The working parts of farm implements: soil tools, crop tools and spray parts. An implement is a sub-assembly of these
and the general families: frames from `structure.md`, gearboxes from `gearboxes.md`, PTO shafts and limiters from
`pto.md`, cylinders and valves from `hydraulics.md`, wheels from `wheels-brakes.md`. A mounted implement joins a tractor
at the three-point linkage (`hitch_link`, `M-HITCH`), a trailed one at a drawbar coupling (`pin_coupling`); it is
driven only through a placed PTO shaft, worked only through placed hydraulic couplers, and lit and controlled only
through its placed connectors (ISO 11783 for ISOBUS implements).

**Soil and crop.** Soil tools work on the terrain's soil materials through the terramechanics model (plan, 5.3), with
draft and power checked against the published machinery data of ASABE D497 (draft rising with depth, speed and clay
content). Crop tools need a crop material that the plan's terrain does not yet name: a standing crop on fields
(height, density and moisture by season), cut crop as swaths of particles, and bales as bodies. It is a Phase 5
requirement of these families.

## Soil tools

### `plough_body`: plough body

- **Covers:** mouldboard plough bodies on mounted, semi-mounted and reversible ploughs: the frog with its mouldboard
  (general-purpose, semi-digger, digger and slatted types, cutting 30 to 55 cm per body), its landside, share, point,
  shin and wings, and the skimmers that run ahead of it.
- **Parameters:** mouldboard type and length; cut width per body; share form (one piece, or with a separate point);
  skimmer; details (optional): the body's draft coefficients in the ASABE D497 form, steel hardness.
- **Stretch and snap:** cut width and mouldboard length stretch within the body type's range; the share, point and
  shin are standard parts of their type and keep their sizes.
- **Presets (6):** general purpose 40 cm, semi-digger 45 cm, slatted (sticky soils), digger (deep work), small 30 cm
  (compact tractor), skimmer.
- **Options:** the share, point, shin and mouldboard wear strips as **service inserts** (plain or hard-faced).
- **Interfaces:** `M-BOLT` frog to a `tine` plough leg; inserts held by countersunk plough bolts (generated).
- **Simulation:** cuts and turns a furrow slice through the soil model, its draft rising with speed, depth and clay; a
  worn point loses its suction and the plough rides out of the ground; a stone loads the leg until its protection
  releases; a mouldboard that does not scour (wet clay, rust) pushes soil instead of turning it.
- **Look:** polished where the soil scours it and rusted where it does not, with the furrow slice rolling over.
- **Use:** inserts changed with a spanner; the mouldboard's scour checked.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `tine`: tine, leg and shank

- **Covers:** the legs and tines that carry soil tools, with their overload protection: plough legs (shear bolt,
  leaf-spring or hydraulic auto-reset with an accumulator), cultivator tines (rigid, spring and S-tine), subsoiler
  legs and harrow tines; their points, sweeps and wings as inserts.
- **Parameters:** type; section and length; protection (shear bolt grade, spring preload or hydraulic reset
  pressure); tip; details (optional): release force at the point, reset pressure.
- **Stretch and snap:** length stretches within the type; sections snap to bar stock; clamps snap to the frame tube
  sizes of EN 10210.
- **Presets (7):** plough leg with shear bolt, plough leg with leaf-spring reset, plough leg with hydraulic reset,
  rigid cultivator tine, spring tine, S-tine (seedbed), subsoiler leg.
- **Options:** points, sweeps and wings as **service inserts**; frame clamp.
- **Interfaces:** `M-CLAMP` to a frame tube (`tube_structural`); `M-BOLT` seats for a `plough_body` or inserts;
  `F-PORT` for a hydraulic reset.
- **Simulation:** draft and lift from the soil model; the protection releases above its force and the leg swings back
  (a hydraulic reset holds its point down with the accumulator's real pressure, so a leaking accumulator lets the legs
  trip early); a shear bolt breaks and leaves its body trailing.
- **Look:** forged or spring-steel legs, coiled springs, small accumulators on hydraulic resets.
- **Use:** shear bolts replaced; reset pressure set on the gauge.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `disc_tool`: soil disc

- **Covers:** discs that cut or move soil on their own hubs: plough disc coulters (plain, notched and rippled, 400 to
  600 mm), disc harrow discs (concave, plain or notched, 460 to 660 mm) on sealed bearing hubs, and seed drill disc
  coulters.
- **Parameters:** diameter; concavity; edge; thickness; hub and arm (fixed, spring or rubber-suspended); details
  (optional): hub bearing rating.
- **Stretch and snap:** diameters and thicknesses snap to the common sizes; arms stretch within range.
- **Presets (6):** plain coulter 500 mm, rippled coulter 500 mm, notched disc 510 mm, concave disc 560 mm, drill
  coulter 350 mm, sealed hub unit.
- **Options:** scraper; rubber suspension elements.
- **Interfaces:** hub `M-BEARING` and `M-BOLT` to its arm; arm `M-CLAMP` to the frame.
- **Simulation:** rolls through residue and soil, cutting ahead of a body or throwing soil sideways by its angle and
  concavity; wear shrinks its diameter; a seized hub drags it.
- **Look:** polished discs turning, scrapers.
- **Use:** hubs checked for play; worn discs replaced.
- **Vehicles:** FI.
- **Phase:** 5 B.

### `rotary_harrow_beam`: power harrow rotor beam

- **Covers:** power harrow beams: a sealed trough of spur gears turning a row of vertical rotors, each with two tines
  (straight or offset, quick-change), 2.5 to 6 m wide at about 250 mm rotor pitch, rotor speeds about 300 to 450 rpm;
  rigid and folding.
- **Parameters:** width (rotor count); rotor pitch; tine type; oil fill; details (optional): input power rating,
  maximum input torque.
- **Stretch and snap:** width in whole rotors at their pitch; tines snap to their fixings.
- **Presets (4):** 2.5 m compact, 3 m (12 rotors), 4 m folding, 6 m folding.
- **Options:** tines as **service inserts** (straight, offset, carbide-tipped); rotor shear protection.
- **Interfaces:** `M-SPLINE` input from an input gearbox (`gearbox_fixed` with change gears); `M-BOLT` to the frame.
- **Simulation:** breaks clods to a tilth set by rotor speed against forward speed; power in the ASABE D497 form; a
  stone jams a rotor and the input's slip clutch slips; worn tines work shallower.
- **Look:** rows of counter-rotating tines throwing soil against the levelling board.
- **Use:** tines swapped with the quick-change pin; oil level checked.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `packer_roller`: packer roller

- **Covers:** rollers behind tillage implements and drills that carry part of the weight, set the working depth and
  firm the seedbed: cage, tooth packer, ring, spiral and rubber-tyre packers, 400 to 600 mm diameter, 2.5 to 6 m.
- **Parameters:** type; diameter; width; scrapers; details (optional): mass per metre.
- **Stretch and snap:** width stretches in whole rings or bars at their pitch; diameters snap.
- **Presets (5):** cage 500 mm, tooth packer 500 mm, ring roller, rubber packer, spiral roller.
- **Options:** scrapers; ballast.
- **Interfaces:** `M-BEARING` and `M-BOLT` to its arms; depth set by pins or a `cylinder_hydraulic`.
- **Simulation:** carries load on the soil model, which sets the implement's depth; compaction under it; clogs in
  wet clay.
- **Look:** a cage or packer rolling, leaving a ribbed surface.
- **Use:** depth pins moved; scrapers adjusted.
- **Vehicles:** FI.
- **Phase:** 5 B.

## Crop tools

### `cutterbar_rotary`: rotary cutter bar

- **Covers:** disc mower cutter bars: a sealed oil-bath gear train under a row of 4 to 10 discs (or two to four drums),
  two knives on each, 1.6 to 4 m wide, discs at about 3,000 rpm so the knife tips run at about 75 to 90 m/s; with
  shear hubs that protect the gear train.
- **Parameters:** width (disc count); disc type (oval, round, drum); drive (end drive through a right-angle gearbox,
  or top drive); knife fixing (bolted or quick-change); details (optional): input power, disc speed.
- **Stretch and snap:** width in whole discs at their pitch; knives snap to their sizes.
- **Presets (5):** small 2.4 m (6 discs), standard 3.2 m (8 discs), large 3.5 m, front mower 3 m, drum mower 2.1 m.
- **Options:** knives as **service inserts** (twist angle and hardness); high-cut skids; shear hubs.
- **Interfaces:** `M-SPLINE` input; `M-BOLT` to the mower frame.
- **Simulation:** cuts by impact at knife speed (a slow PTO leaves ragged stubble and uncut strips); power in the ASABE
  D497 form; a stone breaks a knife or shears a hub; oil level and heat in the gear train.
- **Look:** a low bar with discs spinning, knives blurred, crop falling into a swath.
- **Use:** knives changed with the quick-change lever; oil checked at its plug.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `crop_pickup`: crop pick-up

- **Covers:** pick-ups for balers, forage wagons and draper headers: cam-track and camless reels with four to six bars
  of spring tines, 1.6 to 2.4 m wide, with gauge wheels, a wind guard and a crop roller.
- **Parameters:** width; tine bars; drive; gauge wheels; details (optional): tine speed.
- **Stretch and snap:** width stretches with tines at their pitch.
- **Presets (4):** small 1.6 m, baler pick-up 2.0 m (cam), wide 2.3 m camless, forage wagon 2.0 m.
- **Options:** tines as **service inserts**; roller crop press; castoring gauge wheels.
- **Interfaces:** `M-PIN` pivots to the machine; `M-CHAIN` or `M-SPLINE` drive; `F-PORT` lift cylinder.
- **Simulation:** lifts swath particles by tine speed and height (set too low it breaks tines in the soil, too high it
  leaves crop behind); a blockage stalls it behind its `torque_limiter`.
- **Look:** rows of sprung tines rotating under a wind guard.
- **Use:** height set by its gauge wheels; broken tines replaced.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `crop_rotor`: crop rotor

- **Covers:** rotors that feed, cut or condition crop: baler feed and cutting rotors (star rotors with a bank of up to
  about 25 knives and a hydraulic drop floor to clear blockages), forage wagon rotors, and mower conditioner rotors
  with steel tines; 1.2 to 3.5 m.
- **Parameters:** type; width; diameter; tines or knives; knife bank (count, selectable groups, hydraulic
  retraction); drop floor; details (optional): rotor speed, power.
- **Stretch and snap:** width stretches with tines at their pitch; knife counts are whole numbers.
- **Presets (5):** baler feed rotor (no knives), baler cutting rotor 13 knives, baler cutting rotor 25 knives,
  conditioner tine rotor 3 m, forage wagon rotor 32 knives.
- **Options:** knives as **service inserts**; drop floor; knife groups.
- **Interfaces:** `M-SPLINE` or `M-CHAIN` drive; `M-BEARING` ends; `F-PORT` knife and floor cylinders.
- **Simulation:** throughput and chop length from knife count and speed; a blockage stalls it until the drop floor
  opens; blunt knives raise the power; a conditioner cracks the stems so the crop dries faster, more so at higher
  intensity and power.
- **Look:** helical star tines turning, knives in their slots.
- **Use:** knives sharpened and swapped; blockages cleared by dropping the floor.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `crop_roller`: crop roller

- **Covers:** driven and idle rollers of crop machines: the steel profiled rollers of fixed-chamber round balers
  (about 200 to 250 mm diameter), starter rollers, and conditioner roll pairs (intermeshing rubber or steel chevron).
- **Parameters:** diameter; width; profile; bearings; sprockets; details (optional): bearing rating.
- **Stretch and snap:** width stretches; diameters snap to the common tube sizes.
- **Presets (4):** baler chamber roller, starter roller, rubber conditioner roll pair, steel conditioner roll pair.
- **Options:** scrapers.
- **Interfaces:** `M-BEARING` ends; `M-CHAIN` sprockets.
- **Simulation:** turns the bale by friction on its profile; a worn bearing heats and a seized roller stops the bale
  and burns its chain; wet crop wraps it.
- **Look:** profiled roller surfaces turning in a ring, chains outside.
- **Use:** bearings greased; chains tensioned.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `net_wrap_unit`: bale wrap unit

- **Covers:** round baler binding units: net wrap (rolls 1.23 to 1.30 m wide and 2,000 to 4,000 m long, two to four
  layers a bale), twine wrap (one or two arms) and combined units, with the roll holder, net brake, spreader roller,
  feed rollers and cutting knife; electric or hydraulic.
- **Parameters:** method (net, twine or both); layers; actuation; details (optional): roll width and length, layers
  per bale.
- **Stretch and snap:** sized to the chamber's width.
- **Presets (3):** net wrap, twin-arm twine, net and twine.
- **Options:** net rolls and twine as consumables in the inventory; the knife as a **service insert**.
- **Interfaces:** `M-BOLT` to the baler; `E-CONN` actuator and sensors; `F-PORT` for hydraulic units.
- **Simulation:** wraps the turning bale for its layers, then cuts; a blunt knife fails to cut and the net wraps the
  rollers; an empty roll stops the cycle and the controller warns.
- **Look:** net roll in its cradle, the net running onto the bale.
- **Use:** a roll loaded by hand (about 30 kg); the knife changed.
- **Vehicles:** FI.
- **Phase:** 5 A.

## Spray parts

### `spray_boom`: spray boom section

- **Covers:** field sprayer booms built from sections: a centre frame with pendulum or active suspension, inner,
  middle and outer sections and breakaway tips, in steel or aluminium trusses, 12 to 36 m in all, folding
  hydraulically, with the nozzle lines along each section.
- **Parameters:** section length and place; truss profile; fold hinge and cylinder; breakaway spring; suspension
  (pendulum, or active with height sensors); nozzle pitch (50 cm standard, 25 cm); details (optional): nozzles per
  section.
- **Stretch and snap:** lengths stretch in whole nozzle pitches; the truss section follows its load.
- **Presets (6):** small 12 m set, 18 m mounted set (three sections a side), 24 m trailed set, 36 m trailed set,
  breakaway tip 1 m, centre frame with pendulum.
- **Options:** height sensors (`sensor_ranging`); end nozzles; boom lights (`lamp`).
- **Interfaces:** `M-PIN` hinges; `F-PORT` fold and tilt cylinders; nozzle lines of `tube` and `fitting`; `E-CONN`
  section valves.
- **Simulation:** a flexible member in the solver, so its tips whip in yaw and roll as the sprayer crosses ruts; a
  poorly damped boom leaves stripes of over- and under-dosing; height above the crop sets the overlap of the spray
  fans; the tips break away on impact and return.
- **Look:** slender trusses folding out, nozzles in a row with their fans of mist.
- **Use:** folded from the cab; nozzles checked by eye.
- **Vehicles:** FI.
- **Phase:** 5 A.

### `spray_nozzle`: spray nozzle

- **Covers:** nozzle bodies (single, three-way and five-way turrets) with diaphragm check valves, and nozzle tips
  colour-coded by size to ISO 10625 (01 orange 0.4 L/min, 02 yellow 0.8 L/min, 03 blue 1.2 L/min, 04 red 1.6 L/min,
  all at 3 bar): flat-fan, air-induction, twin-fan and hollow-cone; PWM solenoids for nozzle-by-nozzle control.
- **Parameters:** tip type and size; spray angle (80° or 110°); body; check valve; PWM; details (optional): flow at
  3 bar, droplet size class, pressure range.
- **Stretch and snap:** tip sizes snap to the ISO 10625 series.
- **Presets (8):** flat fan 02, flat fan 03, air induction 03 (low drift), air induction 04, twin fan 03, hollow cone
  015 (orchard), three-way turret, PWM nozzle body.
- **Options:** tips as **service inserts** (worn tips pass more liquid); nozzle strainers (50 to 100 mesh).
- **Interfaces:** clamped on the nozzle line `tube`; bayonet caps; `E-CONN` for PWM bodies.
- **Simulation:** flow rising with the square root of pressure from the tip's size; droplets finer as pressure rises,
  so drift follows the weather's wind; a blocked tip leaves a stripe; a worn tip over-applies and an inspection to
  ISO 16122 finds it.
- **Look:** coloured tips under the boom, fan-shaped sheets of spray.
- **Use:** tips swapped by colour; flow checked with a measuring jug.
- **Vehicles:** FI.
- **Phase:** 5 A.
