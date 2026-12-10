# Joints, bearings and mechanisms

The parts that let things move relative to each other, and the simple mechanisms that carry a hand's or a foot's
motion. Each is a joint in the multibody solver with its real friction, play and stiffness; nothing moves without one.

## Bearings and bushes

### `bearing_rolling`: rolling bearing

- **Covers:** deep groove ball, angular contact (single and double row), four-point contact, tapered roller,
  cylindrical roller, spherical roller, needle and thrust bearings; bore 3 to 500 mm. Housed units (plummer blocks,
  flanged units) as an option.
- **Parameters:** type; boundary dimensions (bore, outside diameter, width) from ISO 15 and ISO 355; clearance class
  (C2 to C4); seals (open, shielded, sealed); arrangement (single, pair face-to-face or back-to-back); preload.
- **Stretch and snap:** dimensions snap to the ISO dimension series; there are no free sizes, because bearings exist
  only in them. The bearing's place on a shaft is free.
- **Presets (150):** the 60, 62, 63 deep groove series, 302 and 322 tapered series, 222 spherical, NU 2 series,
  wheel-bearing pairs, for example 6205, 30210, 22220.
- **Options:** housing (plummer block, flange unit, take-up); lubrication (grease, oil bath).
- **Interfaces:** `M-BEARING` seats on shaft and housing.
- **Simulation:** revolute joint with friction torque (load- and speed-dependent), stiffness and play; basic ratings C
  and C₀ with L10 life per ISO 281 consumed by load cycles; failure by spalling (noise and vibration rise first),
  overheating when dry, seizing.
- **Look:** cage and rolling elements visible in cutaway; seal colour; part mark in our style.
- **Use:** greased, listened to, replaced with a puller.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `bearing_plain`: plain bearing and bush

- **Covers:** sleeve and flanged bushes: sintered bronze, cast bronze (CuSn7Zn4Pb7), PTFE-lined steel-backed composite,
  filament-wound, hardened steel; pin bushes for machinery, kingpin bushes, linkage bushes; 6 to 300 mm bore.
- **Parameters:** bore; outside diameter; length; material; lubrication (dry, greased, oil grooves); flange.
- **Stretch and snap:** bore snaps to the pin series; length stretches freely within L/D 0.5 to 1.5; wall follows the
  material's standard series.
- **Presets (40):** bronze bush 40 × 50 × 40, composite bush 20 × 23 × 20, excavator pin bush 90 × 110 × 90.
- **Options:** grease grooves; seals; thrust washer.
- **Interfaces:** `M-PIN` (bore), press fit (outside).
- **Simulation:** friction from load and the PV limit; wear grows clearance with sliding distance and contamination;
  seizes when dry; the knock of a worn joint.
- **Look:** bronze colour, oil grooves, grease nipple.
- **Use:** greased on schedule; pressed out and replaced.
- **Vehicles:** EX, CR, PU (kingpin-free but spring eyes), TL, LA, HE, FT.
- **Phase:** 2 A.

### `bushing_elastomer`: rubber and polyurethane bush

- **Covers:** suspension and mount bushes: bonded rubber (natural rubber, 40 to 75 Shore A), voided bushes, hydro
  bushes, polyurethane bushes, spring eye bushes, cab mount bushes.
- **Parameters:** inner and outer diameters; length; compound hardness; voids (direction); hydraulic damping (hydro).
- **Stretch and snap:** sizes stretch freely within manufacturable ratios; stiffnesses follow from geometry and
  compound (a datasheet bush checks the model, 15.2).
- **Presets (20):** control arm bush, spring eye bush, anti-roll bar bush, cab mount, subframe hydro bush.
- **Options:** sleeve flanges; offset inner.
- **Interfaces:** press fit in an eye; `M-BOLT` through the inner sleeve.
- **Simulation:** six-axis stiffness and damping, non-linear at large deflection; heat build-up; ageing hardens and
  cracks it; a failed bush gives clunks and toe changes.
- **Look:** rubber with mould lines and voids visible from the end.
- **Use:** pressed in and out; replaced when cracked.
- **Vehicles:** PU, SUV, SC, CR, EX (cab), TL, TR.
- **Phase:** 2 A.

### `mount_isolator`: resilient mount

- **Covers:** engine, gearbox, cab, radiator, generator and equipment mounts: conical and sandwich rubber mounts,
  bobbin mounts, hydromounts, spring isolators with snubbers for generator sets.
- **Parameters:** type; rated static load (5 kg to 5 t); stiffness ratio; height; fixing pattern.
- **Stretch and snap:** sized by load; geometry follows the rating within each type's series.
- **Presets (14):** car engine hydromount, truck conical cab mount, genset spring isolator 500 kg, sandwich mount 50 mm.
- **Options:** fail-safe snubbing; levelling.
- **Interfaces:** `M-MOUNT`.
- **Simulation:** stiffness, damping and travel to snubbers; transmits vibration to the frame (sound and comfort);
  rubber fatigue tears it, and the engine drops onto its snubber.
- **Look:** rubber between steel plates, bolts and snubbing washers.
- **Use:** replaced when the engine rocks.
- **Vehicles:** every vehicle with an engine, motor or cab.
- **Phase:** 2 A.

### `pin_joint`: pin joint

- **Covers:** machined pins for clevises and lugs: 8 to 250 mm, case-hardened or induction-hardened 42CrMo4, with
  retention and grease points.
- **Parameters:** diameter; length (follows the clevis); retention (cross bolt, flag plate, circlips, R-clip, lock
  nut); grease channel; chrome or nitrided surface.
- **Stretch and snap:** diameter snaps to the pin series (R10 preferred numbers above 20 mm); length follows the lug
  stack freely.
- **Presets (24):** cylinder pins 25 to 120 mm, boom foot pin, bucket pin, clevis pin ISO 2341.
- **Options:** eccentric pin for adjustment; quick-release pin.
- **Interfaces:** `M-PIN`.
- **Simulation:** revolute joint with clearance; shear and bending strength; wear with the bush; pin walk-out when
  retention fails.
- **Look:** chamfered ends, grease nipple, flag plate with bolt.
- **Use:** greased; driven out with a drift.
- **Vehicles:** EX, CR, TL, LA, HE, FI, BH, WL, DZ, AD, TH.
- **Phase:** 2 A.

### `ball_joint`: ball joint and rod end

- **Covers:** suspension ball joints (press-in, bolt-on, riveted), steering ball joints, spherical plain bearings
  (ISO 12240-1), rod ends (ISO 12240-4), ball sockets for linkages and struts.
- **Parameters:** ball diameter (8 to 60 mm); stud taper or thread; housing type; angular range (±15° to ±30°); boot.
- **Stretch and snap:** sizes snap to the ball series; stud length stretches within its range.
- **Presets (20):** lower ball joint, upper ball joint, tie rod end, rod end M12, spherical bearing 30 mm.
- **Options:** greaseable; preloaded.
- **Interfaces:** tapered stud in a tapered eye (`M-SPLINE`, tapers); `M-BOLT`; press fit.
- **Simulation:** spherical joint with friction and play; play grows with wear and a torn boot (water gets in);
  separates when worn out, a classic real failure.
- **Look:** rubber boot with clamp ring, castellated nut and split pin.
- **Use:** checked for play by levering; replaced.
- **Vehicles:** PU, SUV, SC, CR, EX, LA, HE, TL.
- **Phase:** 2 A.

### `slewing_ring`: slewing ring

- **Covers:** large rotating bearings for superstructures, turntables and rotor bases: single-row four-point contact
  ball, double-row ball, crossed roller, three-row roller; diameters 0.3 to 5 m; internal, external or no gear.
- **Parameters:** raceway diameter; type; gear (module 5 to 22, teeth, internal or external); bolt circles and bolt
  count (M12 to M42 class 10.9); height; seals.
- **Stretch and snap:** diameter stretches freely; module snaps to ISO 54; bolt holes repeat at their pitch (more
  holes, never larger ones); height follows the type's proportions.
- **Presets (8):** 20 t excavator (about 1.2 m track, internal gear), 60 t crane (about 1.8 m, external gear), trailer
  turntable.
- **Options:** grease points and automatic lubrication; rotation sensor (with `sensor_position`).
- **Interfaces:** `M-BOLT` rings to structure; `M-GEAR` to swing drive pinions.
- **Simulation:** a geared revolute joint with bearing ratings from load (axial, radial, tilting moment) checked against
  the manufacturer-style limit curve; bolt preload and fatigue; raceway wear gives tilting play (17.6a: slewing rings
  are real geared joints with bearing ratings).
- **Look:** gear teeth with grease, seal lips, bolt rows, rotation sensor.
- **Use:** greased; tilting play measured with a dial gauge.
- **Vehicles:** EX, CR, W.
- **Phase:** 5 A.

### `linear_guide`: slide and linear guide

- **Covers:** wear pads (polyamide, glass-filled nylon) for telescopic booms and outriggers, profile rail guides with
  carriages (ISO 12090), seat rails, drawer slides, sliding window and door tracks.
- **Parameters:** type; length; pad size and material; preload (shims); carriage size.
- **Stretch and snap:** length stretches freely; rail sizes snap to their series; wear pads keep their size and repeat.
- **Presets (8):** boom wear pad set, profile rail 25, seat rail, sliding door track.
- **Options:** grease points; adjustment screws.
- **Interfaces:** `M-BOLT`.
- **Simulation:** prismatic joint with friction (stick-slip on dry pads), play growing with pad wear; jams when bent.
- **Look:** pads visible at section ends, shim packs.
- **Use:** pads shimmed and replaced.
- **Vehicles:** CR (boom and outriggers), PU (seat rails), SUV, BT, TR, BH, TH.
- **Phase:** 5 B.

## Mechanisms

### `spring_mechanical`: mechanical spring

- **Covers:** small compression, extension and torsion springs (EN 13906-1, -2, -3) for pedals, latches, levers,
  governors, valves and return mechanisms; wire 0.3 to 12 mm.
- **Parameters:** type; wire diameter; coil diameter; free length; coils; end forms; material (spring steel, stainless).
- **Stretch and snap:** dimensions stretch freely; wire diameter snaps to the wire series; rate and stress follow.
- **Presets (12):** pedal return, latch spring, governor spring, valve spring.
- **Options:** pre-tension (extension); legs (torsion).
- **Interfaces:** seats, hooks and legs on the parts they act on.
- **Simulation:** force from deflection; breaks by fatigue; sets when over-stressed.
- **Look:** coils at true pitch, ground ends.
- **Use:** replaced when broken.
- **Vehicles:** every vehicle.
- **Phase:** 2 B.

### `control_cable`: control cable

- **Covers:** Bowden cables (pull) and push-pull cables for throttles, parking brakes, gear shifts, bonnet releases,
  engine stops, heater controls, and aircraft control cables on pulleys (7 × 19 stainless, 1.6 to 6 mm).
- **Parameters:** routed path (spline with minimum bend radius); inner and conduit sizes; end fittings (clevis, eye,
  nipple, threaded); adjusters; travel.
- **Stretch and snap:** path and length stretch freely; sizes snap to the series; minimum bend radius is enforced.
- **Presets (8):** parking brake cable, throttle cable, shift cable pair, bonnet release, aircraft control cable.
- **Options:** pulleys and fairleads (aircraft); turnbuckles.
- **Interfaces:** end fittings to levers, `M-PIN`.
- **Simulation:** friction along the path rising with bends and contamination; stretch; seizing in ice or rust;
  snapping at its strength.
- **Look:** conduit with ferrules, exposed inner at the ends, clips along the route.
- **Use:** adjusted at the adjuster; lubricated.
- **Vehicles:** PU, SUV, CR, EX, LA, HE, BT, MK.
- **Phase:** 2 A.

### `linkage_rod`: rod, lever and bellcrank

- **Covers:** push rods, drag links in mechanisms, bellcranks, levers, torque tubes and idlers; for brake push rods,
  control linkages, gear selector linkages, aircraft and helicopter flight controls.
- **Parameters:** length; section (tube, solid, flat bar); end fittings (rod ends, clevises); bellcrank arms and
  angle; pivot bearings.
- **Stretch and snap:** lengths, arm lengths and angles stretch freely; tube sizes snap to `tube_drawn`.
- **Presets (8):** brake push rod, bellcrank 90°, helicopter cyclic push rod, torque tube.
- **Options:** adjustable length (threaded ends with lock nuts).
- **Interfaces:** `M-PIN`, `M-BOLT` at ends.
- **Simulation:** rigid or flexible members with joints; play adds up along the chain; buckling of slender push rods.
- **Look:** lock nuts, witness marks, safety wire on aircraft fittings.
- **Use:** adjusted to rig controls.
- **Vehicles:** PU (brake push rod), SC, LA, HE, EX, CR, FT, BH, WL, AD.
- **Phase:** 2 A.
