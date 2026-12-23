# Suspension and steering

Wheels and links are real bodies (17.6a), so bump steer, toe change, anti-dive, anti-squat and axle wind-up come from
where the parts are placed, not from a table. Every family here moves with the wheel and is drawn where it is.

## Suspension

### `coil_spring`: coil spring

- **Covers:** helical compression springs for suspensions (EN 13906-1): linear, progressive (variable pitch or
  diameter), barrel and side-load springs; wire 8 to 22 mm; rates 15 to 300 N/mm.
- **Parameters:** wire diameter; mean coil diameter; free length; active coils; pitch profile; end form (closed ground,
  pigtail); material (51CrV4, 54SiCr6); coating.
- **Stretch and snap:** coil diameter, free length and pitch stretch freely; wire diameter snaps to the wire series;
  rate and stress follow from the geometry. Coils never scale: a longer spring has more coils at a real pitch.
- **Presets (16):** pickup front 70 N/mm, SUV rear 35 N/mm, sports coilover 2.25 in ID springs 80 to 200 N/mm.
- **Options:** helper and tender springs; isolator pads.
- **Interfaces:** spring seats on dampers, arms and axles.
- **Simulation:** force from deflection with coil bind at solid height; stress checked against the material's limit;
  sag with age; fatigue break (a dropped corner).
- **Look:** coils at true pitch, powder coat with chips, isolator rubbers.
- **Use:** compressed with spring compressors to replace.
- **Vehicles:** PU (front), SUV, SC, TR (primary suspension).
- **Phase:** 2 A.

### `leaf_spring`: leaf spring

- **Covers:** multi-leaf and parabolic (few-leaf) springs for live axles and trailers; lengths 0.9 to 1.8 m; widths 45
  to
  100 mm; light pickups to heavy trucks; helper (overload) leaves.
- **Parameters:** length (eye to eye); width; leaf count and thickness per leaf (or parabolic taper); camber (free
  arch); eye type (Berlin, upturned, downturned); helper leaf; clips; centre bolt; material (51CrV4).
- **Stretch and snap:** length, camber and leaf taper stretch freely; width and leaf thickness snap to spring-steel
  bar sizes; eye bushes snap to `bushing_elastomer`.
- **Presets (10):** pickup rear 1,500 × 76 mm 4-leaf with helper, trailer 1,200 × 60 mm, truck parabolic 1,600 × 90 mm.
- **Options:** slipper end; rebound clips; anti-friction pads.
- **Interfaces:** eyes `M-PIN` to hangers and shackles; seat `M-CLAMP` U-bolts to `axle_beam`.
- **Simulation:** a flexible beam with inter-leaf friction (hysteresis damping), axle wind-up under torque, leaf
  breakage at its stress limit, sag with age.
- **Look:** leaves stacked with clips, eye wraps, U-bolts and plates, rust and grease between leaves.
- **Use:** U-bolts re-torqued; leaves replaced.
- **Vehicles:** PU (rear), TL, CR (option for older carriers), FI.
- **Phase:** 2 A.

### `damper`: damper, coilover and strut

- **Covers:** telescopic dampers (twin-tube, monotube, remote reservoir), coilovers (damper with spring seats), load-
  bearing MacPherson struts, adjustable and semi-active dampers, steering dampers, cab and seat dampers.
- **Parameters:** type; body diameter (25 to 70 mm); stroke (50 to 350 mm); extended length; damping curves (bump and
  rebound, low and high speed, set by valving stack parameters); ends (eye, stem, clevis, knuckle bracket for struts);
  spring seats (coilover); adjusters.
- **Stretch and snap:** stroke and lengths stretch freely within a damper's real ratio (extended about 2 × stroke +
  body overhead); bodies snap to their diameters.
- **Presets (14):** pickup front coilover, pickup rear damper, SUV MacPherson strut, sports car adjustable coilover,
  truck cab damper.
- **Options:** semi-active valves (driven by a controller); hydraulic bump stop; reservoir.
- **Interfaces:** `M-PIN` eyes or `M-BOLT` stems; struts `M-BOLT` to `knuckle`.
- **Simulation:** force from velocity through its valving; oil heats and thins (fade on long rough roads); gas
  pressure; seals leak with wear and the damper weakens; a strut carries bending.
- **Look:** chrome rod, body with label, boots and bump stops; oil mist on a leaking one.
- **Use:** checked for leaks and bounce; replaced in pairs.
- **Vehicles:** PU, SUV, SC, CR (cab), EX (cab), TL, TR.
- **Phase:** 2 A.

### `control_arm`: control arm and link

- **Covers:** every suspension link: A-arms (wishbones), L-arms, trailing and semi-trailing arms, toe, camber and
  integral links, Panhard rods, radius arms, four-link bars, Watt's linkages.
- **Parameters:** type; pick-up points (placed in the builder, the arm builds between them); construction (pressed
  steel, forged aluminium, tubular steel, cast); section size; end fittings (bush, ball joint, rod end).
- **Stretch and snap:** pick-up points are free; sections and wall thickness snap to their series; ends snap to their
  families.
- **Presets (14):** pickup upper and lower A-arms, SUV front lower L-arm, SUV rear integral link, four-link bar,
  Panhard rod.
- **Options:** adjustable length (threaded); spring and damper pads on lower arms.
- **Interfaces:** `M-PIN` and `M-BOLT` bushes, tapered ball joints.
- **Simulation:** a body in the multibody solver; geometry gives camber gain, roll centre and anti-features; bending and
  buckling under kerb strikes. **Built:** a front corner on its links and bushes on a kinematics rig, traction lab bench 7 (`decisions.md` §1070).
- **Look:** pressed flanges or forged ribs, bushes and ball joints at the ends.
- **Use:** aligned with cams or shims at the pick-ups.
- **Vehicles:** PU, SUV, SC, TR (traction rods).
- **Phase:** 2 A.

### `knuckle`: knuckle and upright

- **Covers:** steering knuckles and uprights for double wishbone, MacPherson and multi-link corners, driven and
  undriven, front and rear.
- **Parameters:** ball joint or strut positions (kingpin inclination, scrub radius and caster follow); steering arm
  (length and angle set Ackermann); hub bore; brake caliper mounts; material (ductile iron EN-GJS-400, forged steel,
  cast or forged aluminium).
- **Stretch and snap:** all hard points are free within the wheel's rim envelope; bores snap to the hub's bearing.
- **Presets (8):** pickup front driven knuckle, SUV MacPherson knuckle, sports car double-wishbone upright, multi-link
  rear upright.
- **Options:** wheel speed sensor boss; ABS tone ring clearance.
- **Interfaces:** `M-BEARING` hub; tapered ball joints; `M-BOLT` caliper and strut.
- **Simulation:** a body; its geometry sets steering feel and bump steer; breaks in big impacts.
- **Look:** cast surface, machined faces, ribs.
- **Use:** removed with the hub for bearing changes.
- **Vehicles:** PU, SUV, SC, FT, BH, TH.
- **Phase:** 2 A.

### `axle_beam`: beam axle

- **Covers:** live drive axle housings (banjo and Salisbury types, full- and semi-floating), steer beam axles (forged
  I-beam with kingpins) for trucks and cranes, driven steer axles, dead tube trailer axles, rubber torsion trailer
  axles, de Dion tubes.
- **Parameters:** type; track; housing tube diameter and wall; spring seats (leaf or coil) and link brackets; brake
  flanges; kingpin inclination (steer axles); load rating (0.75 to 13 t per axle).
- **Stretch and snap:** track and bracket positions stretch freely; tube sizes snap to series; the differential carrier
  bore matches its `differential`.
- **Presets (8):** pickup rear 9.75 in-class semi-floating, crane drive-steer axle 12 t, trailer 1.8 t braked tube,
  truck steer beam 7.5 t.
- **Options:** breather; diff lock actuator mount.
- **Interfaces:** `M-CLAMP` U-bolts to leaf springs or `M-PIN` link brackets; `M-BEARING` hub seats; carrier flange.
- **Simulation:** a body (or two for steer axles with knuckles); wind-up and tramp from real geometry; housing bends
  when overloaded. **Built:** a rear axle on two leaf springs that winds up under its wheels' torque, traction lab bench 2 (`decisions.md` §1028).
- **Look:** cast centre, welded tubes, breather hose, oily seals.
- **Use:** oil level checked at the filler plug.
- **Vehicles:** PU (rear), CR (all five axles), TL, FT, FI, BH, WL, AD, TH, CP, MK.
- **Phase:** 2 A.

### `anti_roll_bar`: anti-roll bar and drop link

- **Covers:** anti-roll bars (solid and tubular, 16 to 40 mm) with bushes and drop links; split bars with a coupling
  for off-road articulation.
- **Parameters:** bar path (bends placed in the builder); diameter; wall (tubular); arm length; bushes; link length.
- **Stretch and snap:** path and arms stretch freely; diameter snaps to bar stock in 1 mm steps.
- **Presets (6):** pickup front 32 mm, SUV rear 22 mm, sports car adjustable blade.
- **Options:** electric disconnect (actuator); adjustable arm holes.
- **Interfaces:** `M-CLAMP` bushes to frame; `M-PIN` drop links to arms.
- **Simulation:** torsion member; roll stiffness from geometry; links break when articulated past their range.
- **Look:** bent bar in black, clamps, short links with ball ends.
- **Use:** links replaced when knocking.
- **Vehicles:** PU, SUV, SC.
- **Phase:** 2 A.

### `air_spring`: air spring

- **Covers:** rolling-lobe and convoluted air springs for trucks, buses, trailers, rail secondary suspension, cab and
  seat suspensions; 100 to 400 mm diameter.
- **Parameters:** type; diameter; stroke; piston profile; height control (levelling valve in `air_brake_valve`).
- **Stretch and snap:** sized from series of bellows diameters; stroke stretches within each bellows' range.
- **Presets (6):** truck rolling lobe, rail secondary spring, cab air spring, seat air spring.
- **Options:** auxiliary volume; integrated damper.
- **Interfaces:** `F-AIR` port; `M-BOLT` plates.
- **Simulation:** gas-law spring with its volume; levelling by valve; bursts when punctured.
- **Look:** rubber bellows with fabric texture, crimped plates.
- **Use:** levels set; leaks heard.
- **Vehicles:** TR, W (buses), EX (seat), CR (cab).
- **Phase:** 5 B.

### `hydropneumatic_strut`: hydropneumatic strut

- **Covers:** hydraulic cylinders with nitrogen accumulators as spring and damper, with lock-out valves, for mobile
  crane axles; also level-control struts.
- **Parameters:** bore; stroke; accumulator volume and precharge; damping orifices; lock-out.
- **Stretch and snap:** bore snaps to ISO 3320; stroke and accumulator volume stretch freely.
- **Presets (3):** crane axle strut 100 mm bore, lockable strut.
- **Options:** cross-linking between sides (roll stiffness).
- **Interfaces:** `M-PIN`; `F-PORT` to accumulator and valves.
- **Simulation:** gas-law spring, orifice damping, locked for crane duty so the carrier stands on rigid axles.
- **Look:** cylinder with hose to a sphere accumulator.
- **Use:** locked and unlocked from the cab.
- **Vehicles:** CR, FT, AD.
- **Phase:** 5 A.

### `bump_stop`: bump stop

- **Covers:** rubber and microcellular polyurethane jounce bumpers and rebound stops, from 20 to 150 mm high.
- **Parameters:** shape (cone, cylinder, progressive); height; material.
- **Stretch and snap:** height and diameter stretch freely within each type.
- **Presets (4):** pickup front, leaf-spring snubber, damper-mounted PU stop.
- **Options:** none.
- **Interfaces:** `M-BOLT` to frame or on a damper rod.
- **Simulation:** progressive stiffness; tears when hit too hard too often.
- **Look:** convoluted rubber.
- **Use:** inspected for cracks.
- **Vehicles:** PU, SUV, SC, TL.
- **Phase:** 2 B.

### `torsion_bar`: torsion bar spring

- **Covers:** longitudinal and transverse torsion bar springs for independent suspensions and tracked vehicles.
- **Parameters:** length; diameter; spline ends; preload adjuster.
- **Stretch and snap:** length stretches freely; diameter in 1 mm steps; splines to `M-SPLINE`.
- **Presets (2):** light truck front, trailing-arm bar.
- **Options:** none.
- **Interfaces:** `M-SPLINE` ends.
- **Simulation:** torsion spring; ride height set by the adjuster; fatigue.
- **Look:** long bar with spline ends.
- **Use:** ride height adjusted.
- **Vehicles:** none of the planned ready-builts; for players' builds.
- **Phase:** 7 C.

## Steering

### `steering_rack`: rack and pinion

- **Covers:** manual, hydraulic power and electric power rack-and-pinion gears for cars and light trucks: racks 600 to
  900 mm, travel 120 to 170 mm, ratios 40 to 60 mm per pinion turn (variable ratio as an option).
- **Parameters:** travel; ratio (c-factor); inner tie rod positions; assist (none, hydraulic with rotary valve and
  cylinder, electric column, pinion or rack-concentric motor); mounting points.
- **Stretch and snap:** housing length and mounting points stretch freely; travel and ratio stretch within the real
  range.
- **Presets (5):** pickup electric rack, SUV electric rack, sports car quick-ratio electric rack, hydraulic rack.
- **Options:** variable ratio; steering angle sensor.
- **Interfaces:** `M-SPLINE` pinion; `M-BOLT` mounts; tie rods; `F-PORT` (hydraulic) or `E-CONN` and `D-CAN`
  (electric).
- **Simulation:** gear with friction and compliance; assist only from its placed supply and controller program (no
  assist with the engine off for hydraulic, or no power for electric); aligning torque felt back at the wheel.
- **Look:** boots over rack ends, motor on the housing, clamps.
- **Use:** boots checked; play adjusted.
- **Vehicles:** PU, SUV, SC.
- **Phase:** 2 A.

### `steering_box`: steering box

- **Covers:** recirculating-ball steering boxes, integral hydraulic power steering gears for trucks, cranes and buses,
  and worm-and-roller manual boxes.
- **Parameters:** ratio (15:1 to 24:1); output shaft spline; Pitman arm length; integral valve; mounting.
- **Stretch and snap:** sized by axle load; Pitman arm length stretches freely.
- **Presets (3):** truck integral box, light truck box, manual worm-and-roller.
- **Options:** secondary cylinder; relief valves.
- **Interfaces:** `M-SPLINE` input and output; `F-PORT`; `M-BOLT` to frame.
- **Simulation:** gear with friction; hydraulic assist from pressure; wear gives free play.
- **Look:** cast box, Pitman arm, hoses.
- **Use:** play adjusted with its screw.
- **Vehicles:** CR.
- **Phase:** 5 A.

### `steering_column`: steering column

- **Covers:** steering columns with tilt and telescopic adjustment, energy-absorbing collapse, locks, clock springs and
  stalk mounts; intermediate shafts with universal joints and slip joints.
- **Parameters:** length; rake; adjustment ranges; collapse stroke; joints (count and angles, phased to cancel
  speed fluctuation); lock.
- **Stretch and snap:** length, rake and joint angles stretch freely; joints snap to `universal_joint` sizes.
- **Presets (4):** car column, truck column with air-release tilt, intermediate shaft.
- **Options:** electric steering lock; electric adjustment.
- **Interfaces:** `M-SPLINE` at wheel and rack; `M-BOLT` to cross-car beam.
- **Simulation:** shafts and joints in the driveline sense: compliance, joint angle effects, collapse in a crash. **Built:** the collapse, on
  the crash sled of the damage lab (`decisions.md` §1072).
- **Look:** shroud, stalks, joints and boots under the dash.
- **Use:** adjusted by the seated person.
- **Vehicles:** PU, SUV, SC, CR, FT.
- **Phase:** 2 A.

### `steering_linkage`: tie rod and drag link

- **Covers:** inner and outer tie rods, track rods, drag links, Pitman and idler arms, relay rods and multi-axle
  steering linkages.
- **Parameters:** length (between its ends, placed); ends (ball joints, tapers); adjusters; tube size.
- **Stretch and snap:** length stretches freely; tube and joint sizes snap to series.
- **Presets (6):** car tie rod, truck drag link, track rod, crane relay rod.
- **Options:** dampers.
- **Interfaces:** tapered ball joints; threaded adjusters.
- **Simulation:** members with ball joints; toe changes with their geometry (bump steer from placement); bending under
  impacts.
- **Look:** clamps on adjusters, lock nuts, boots.
- **Use:** toe set at the adjusters.
- **Vehicles:** PU, SUV, SC, CR.
- **Phase:** 2 A.

### `steering_unit_hydrostatic`: hydrostatic steering unit

- **Covers:** gerotor-metering steering control units for machines and for crane rear-axle steering: 50 to 1,000
  cc/rev, open or closed centre, load-sensing.
- **Parameters:** displacement; centre type; priority valve; relief settings.
- **Stretch and snap:** displacement snaps to the series.
- **Presets (4):** 160 cc/rev load-sensing, 100 cc/rev open centre, 500 cc/rev load-sensing (articulated loader).
- **Options:** emergency steering pump.
- **Interfaces:** `M-SPLINE` column; `F-PORT` ports.
- **Simulation:** meters oil to the steering cylinders in proportion to wheel rotation; no oil, manual pumping only.
- **Look:** compact block under the column.
- **Use:** no mechanical connection to the wheels: the oil is the linkage.
- **Vehicles:** CR (rear axles), FT, BH, WL, AD, TH.
- **Phase:** 5 A.
