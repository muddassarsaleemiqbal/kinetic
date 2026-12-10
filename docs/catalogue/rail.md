# Rail running gear and rail equipment

Rail vehicles run on wheel-to-rail contact with flange and creep (plan, 12.1 and the fidelity contract). Track itself
(rails, sleepers, turnouts) is a world family in `world.md`. Traction motors, transformers and converters come from
the electrical categories; train air brakes come from `pneumatics.md`. Wagons and coaches are built from these and the
structure, body, energy-storage, brake, pneumatic, electrical and cab families; the two families made for them here,
`gangway` and `discharge_gate`, are generic (buses and silos use them too).

### `wheelset`: wheelset

- **Covers:** a solid axle with two pressed-on wheels for freight wagons, coaches, multiple units and locomotives;
  wheel diameters 600 to 1,250 mm; axle loads 10 to 25 t; standard gauge (1,435 mm) and other gauges as a parameter.
- **Parameters:** wheel diameter; wheel profile (EN 13715 profiles such as S1002, or a profile drawn from a public
  standard of other gauges); back-to-back distance; axle journal size (EN 13103-1 design rules); brake disc seats;
  gear seat (for powered axles); monobloc or tyred wheels.
- **Stretch and snap:** diameter stretches freely within the class (worn wheels are re-profiled smaller); profile and
  gauge snap to their standards; journals to the bearing series.
- **Presets (6):** 920 mm freight, 840 mm coach, 1,100 mm locomotive, 760 mm multiple unit.
- **Options:** axle-mounted discs; gear seat; earthing brush.
- **Interfaces:** `M-BEARING` journals in `axlebox`; disc seats; gear seat for `gearbox_fixed`.
- **Simulation:** wheel-to-rail contact with creep forces (Kalker's theory, simplified), flange contact, adhesion
  falling with wet leaves and rising with sand; hunting at speed from conicity; wheel flats from sliding; profile wear.
- **Look:** machined tread with a polished running band, flange, axle with bearing end caps.
- **Use:** wheel flats heard as a beat; re-profiling is a workshop job.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `axlebox`: axlebox and primary suspension

- **Covers:** axleboxes with tapered roller cartridge bearings and their primary suspension: coil springs, rubber
  chevron springs or rubber-metal bushes, with primary dampers.
- **Parameters:** journal size; bearing type; primary suspension type and rate; guidance (horn guides, link arms).
- **Stretch and snap:** sized by axle load; spring rates stretch within the type.
- **Presets (4):** freight cartridge box, coach box with coils, locomotive box with link arm.
- **Options:** temperature sensor (hot-box detection); speed sensor.
- **Interfaces:** `M-BEARING` to `wheelset`; seats in `bogie_frame`.
- **Simulation:** primary suspension stiffness and damping; hot-box when a bearing fails.
- **Look:** cast box with end cover bolts, springs on top.
- **Use:** bearing temperature watched.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `bogie_frame`: bogie

- **Covers:** welded H-frame bogies with secondary suspension (coil or `air_spring`), bolster or bolsterless pivot,
  traction rods, side bearers and yaw dampers; two-axle and three-axle.
- **Parameters:** wheelbase (1.8 to 3.0 m); axle count; frame section; secondary suspension type; pivot type; motor and
  gearbox mounts (powered bogies).
- **Stretch and snap:** wheelbase and frame stretch freely; sections snap to their families.
- **Presets (4):** freight three-piece bogie, coach bogie with air springs, locomotive powered bogie.
- **Options:** tilting; steering linkages.
- **Interfaces:** `M-BOLT` and pivot to the body; axleboxes; `brake_rigging`.
- **Simulation:** bodies in the solver; curving and hunting from real geometry; derailment by flange climb.
- **Look:** welded frame with lightening holes, springs, dampers, sanding pipes, brake cylinders.
- **Use:** inspected over a pit.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `coupler_rail`: rail coupler and buffer

- **Covers:** screw couplings with side buffers (the UIC pattern), automatic knuckle couplers (the AAR type E pattern),
  centre-buffer automatic couplers for multiple units with air and electrical heads; draft gear.
- **Parameters:** type; height above rail; proof load; draft gear stroke and capacity; buffer stroke.
- **Stretch and snap:** sized by type and rating; mounting height snaps to the standard.
- **Presets (4):** screw coupling with buffers, knuckle coupler, tightlock knuckle coupler for coaches (less slack for
  ride comfort), multiple-unit automatic coupler.
- **Options:** air and electric heads (multiple-unit couplers).
- **Interfaces:** `M-COUPLE` to the same type; `M-BOLT` to the headstock.
- **Simulation:** couples by geometry (knuckles close on impact); slack and draft gear springs; breaks at overload.
- **Look:** buffers with greased heads, screw coupling hanging on its hook.
- **Use:** the person couples and uncouples by hand.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `brake_rigging`: rail brake rigging

- **Covers:** tread brake units, clasp brakes with cast iron or composite blocks, axle-mounted disc brakes with
  calipers, brake cylinders, slack adjusters and handbrakes.
- **Parameters:** type; cylinder size; leverage; empty-load changeover (wagons); spring parking brake.
- **Stretch and snap:** lever lengths and positions stretch freely; cylinders snap to series.
- **Presets (4):** freight clasp rigging, coach disc brakes, tread brake unit, handbrake wheel.
- **Options:**
  - spring-applied parking;
  - **service insert, the brake blocks or pads** (chosen here, swapped on foot): cast iron (friction falls sharply
    with speed and roughens the wheel tread, so the wagon is loud), composite K-blocks (nearly constant friction, a
    quiet smooth tread, but need a re-set rigging ratio), composite LL-blocks (a drop-in for cast iron rigging), and for
    disc brakes organic or sintered pads; types per UIC 541-4. Each changes stopping distance, wheel heating and noise.
- **Interfaces:** `F-AIR` from distributor valves; `M-PIN` levers; mounts to bogie.
- **Simulation:** force through the lever ratio (halved by the empty-load valve when the wagon is empty, so an empty
  wagon does not lock its wheels), block friction by its material and speed, wheel heating, wheel flats from locked
  wheels.
- **Look:** levers and rods under the frame, brake blocks against the tread.
- **Use:** blocks changed; handbrake wound by hand.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `pantograph`: pantograph

- **Covers:** single-arm pantographs for 15 kV 16.7 Hz, 25 kV 50 Hz and 1.5 to 3 kV DC overhead lines; collector strips
  of carbon.
- **Parameters:** working height range; collector head width; static contact force (about 70 to 120 N); raising
  (air spring or motor).
- **Stretch and snap:** arm lengths stretch freely within the working range; collector width snaps to the line's
  system.
- **Presets (3):** AC line pantograph, DC line pantograph.
- **Options:**
  - automatic dropping device;
  - **service insert, the contact strips** (chosen here, swapped on foot): plain carbon (gentle on the contact wire,
    the AC choice) or metallised carbon with copper (lower resistance for the high currents of DC lines, more wire
    wear); tested per EN 50405. Each changes strip wear, arcing and the line's wear.
- **Interfaces:** `F-AIR` raising; `E-STUD` to the roof line and main circuit breaker.
- **Simulation:** contact force against the moving line (bounce and arcing at speed); strips wear; lowers on loss of
  air.
- **Look:** articulated arms, insulators, carbon strips, arcing glow at night.
- **Use:** raised and lowered from the cab.
- **Vehicles:** TR (electric variant).
- **Phase:** 5 B.

### `sander`: sander

- **Covers:** sand boxes with air-blown nozzles in front of wheels.
- **Parameters:** box volume; nozzle positions; air valve.
- **Stretch and snap:** box shape free; nozzles placed.
- **Presets (2):** locomotive sander, multiple-unit sander.
- **Options:** heated.
- **Interfaces:** `F-AIR`; filler.
- **Simulation:** raises adhesion where sand falls; uses sand.
- **Look:** hoppers with nozzles aimed at the rail.
- **Use:** filled with sand.
- **Vehicles:** TR.
- **Phase:** 5 C.

### `gangway`: gangway

- **Covers:** the connections people walk through between two vehicles: rubber or coated-fabric bellows, single or
  double, with a footplate and side linings, for passenger coaches, multiple units and articulated buses; clear widths
  0.9 to 1.9 m.
- **Parameters:** clear width and height; bellows (single or double; rubber or coated fabric; fold count); allowed
  movement (lateral offset in curves, vertical, roll, length change in buff and draft); footplate (bridge plate or
  turntable on buses); coupling to its mate (hand clamps, or automatic with the coupler); sealing (standard or
  pressure-tight for fast trains).
- **Stretch and snap:** the opening's outline stretches freely within the vehicle's end; the folds keep their real
  pitch, so more travel means more folds; the frame's bolts repeat at their pitch.
- **Presets (4):** coach rubber-bellows gangway 1.1 m, wide multiple-unit gangway 1.6 m, pressure-tight double bellows,
  articulated bus bellows with turntable.
- **Options:** fire barrier; noise insulation; lit side linings.
- **Interfaces:** `M-BOLT` frame to the carbody end; `M-CLAMP` face to the next vehicle's gangway, with the footplate
  resting on its mate.
- **Simulation:** a flexible member between the two bodies with its stiffness in each direction; it tears when the
  vehicles part with it still clamped (an uncoupling done in the wrong order, or a derailment); a torn bellows lets in
  noise, draught and rain; the footplate slides under its mate in curves.
- **Look:** folded bellows that open on the outside of a curve and close on the inside; tread plate on the footplate;
  scuffed folds.
- **Use:** clamped and unclamped by the person when coupling and uncoupling coaches; inspected for tears.
- **Vehicles:** TR (coach), W (buses).
- **Phase:** 5 B.

### `discharge_gate`: bulk discharge gate

- **Covers:** the outlets that let bulk solids out of a hopper: gravity outlet gates (a sliding gate in a frame opened
  by a rack and pinion or a lever, 300 × 300 to 1,000 × 700 mm), pneumatic outlets (an air-fluidised outlet with a
  discharge pipe, for fine powders such as cement and flour), slide gates and rotary valves for silos and bins; on
  covered hopper wagons, hopper trailers, tipping bodies and silos.
- **Parameters:** type; opening (width × length); the slope sheet angle it fits; operator (capstan with rack and
  pinion turned by a bar, lever, air cylinder, electric actuator); seal; lock and seal points.
- **Stretch and snap:** the opening stretches freely within the type's range; the frame's flange bolts repeat at their
  pitch; the capstan's drive end snaps to the standard square for a gate bar.
- **Presets (5):** wagon gravity gate 760 × 610 mm, wagon pneumatic outlet 150 mm, silo slide gate 400 mm, rotary valve
  250 mm, hopper trailer gate.
- **Options:** vibrator mount; dust boot; remote air operation.
- **Interfaces:** `M-BOLT` flange to the hopper's outlet; `F-AIR` (pneumatic outlet, air operator); `F-SPIGOT`
  discharge spout; `E-CONN` actuator.
- **Simulation:** the discharge rate of the granular material through the opening by Beverloo's correlation (Beverloo,
  Leniger and van de Velde, *Chemical Engineering Science* 15, 1961); arching when the opening is too small for the
  material, caking when it is damp; gate friction rising with the load above it; the load's mass leaves the vehicle as
  it flows, so the wagon rises on its springs; a gate opened while moving spreads the load along the track.
- **Look:** steel frame under the slope sheets, gate with rack teeth and capstan, paint worn where the bar fits; grain
  streaming out in the flow view.
- **Use:** opened with a gate bar or air over a pit; sealed shut with a numbered seal after loading.
- **Vehicles:** TR (covered hopper wagon), W (silos, the grain terminal).
- **Phase:** 5 B.
