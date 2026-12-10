# Rail running gear and rail equipment

Rail vehicles run on wheel-to-rail contact with flange and creep (plan, 12.1 and the fidelity contract). Track itself
(rails, sleepers, turnouts) is a world family in `world.md`. Traction motors, transformers and converters come from
the electrical categories; train air brakes come from `pneumatics.md`.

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
- **Connections:** `M-BEARING` journals in `axlebox`; disc seats; gear seat for `gearbox_fixed`.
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
- **Connections:** `M-BEARING` to `wheelset`; seats in `bogie_frame`.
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
- **Connections:** `M-BOLT` and pivot to the body; axleboxes; `brake_rigging`.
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
- **Presets (4):** screw coupling with buffers, knuckle coupler, multiple-unit automatic coupler.
- **Options:** air and electric heads (multiple-unit couplers).
- **Connections:** `M-COUPLE` to the same type; `M-BOLT` to the headstock.
- **Simulation:** couples by geometry (knuckles close on impact); slack and draft gear springs; breaks at overload.
- **Look:** buffers with greased heads, screw coupling hanging on its hook.
- **Use:** the person couples and uncouples by hand.
- **Vehicles:** TR.
- **Phase:** 5 A.

### `brake_rigging`: rail brake rigging

- **Covers:** tread brake units, clasp brakes with cast iron or composite blocks, axle-mounted disc brakes with
  calipers, brake cylinders, slack adjusters and handbrakes.
- **Parameters:** type; cylinder size; leverage; block or pad material.
- **Stretch and snap:** lever lengths and positions stretch freely; cylinders snap to series.
- **Presets (4):** freight clasp rigging, coach disc brakes, tread brake unit, handbrake wheel.
- **Options:** spring-applied parking.
- **Connections:** `F-AIR` from distributor valves; `M-PIN` levers; mounts to bogie.
- **Simulation:** force through the lever ratio, block friction falling with speed (cast iron), wheel heating, wheel
  flats from locked wheels.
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
- **Options:** automatic dropping device.
- **Connections:** `F-AIR` raising; `E-STUD` to the roof line and main circuit breaker.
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
- **Connections:** `F-AIR`; filler.
- **Simulation:** raises adhesion where sand falls; uses sand.
- **Look:** hoppers with nozzles aimed at the rail.
- **Use:** filled with sand.
- **Vehicles:** TR.
- **Phase:** 5 C.
