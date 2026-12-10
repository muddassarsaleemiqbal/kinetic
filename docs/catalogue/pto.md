# Power take-offs

Power leaves an engine or a gearbox for a pump, a generator, a compressor or an implement only through a placed PTO, a
placed PTO shaft and the couplers on it (plan, 23.1 and 14.1). Speeds and shapes follow the real standards: SAE J704
openings on truck gearboxes, ISO 500-1 rear PTO stubs and ISO 8759-1 front PTOs on tractors, ISO 5673-1 PTO drive
shafts with ISO 5674 guards. The wet clutches inside are those of `clutch_wet`; the overrunning coupler is
`clutch_overrunning` (`drivetrain.md`); speed-up and splitter boxes after a PTO are `gearbox_fixed` (`gearboxes.md`).

A turning PTO shaft is a real hazard to the person on foot (plan, 12.3): a missing or broken guard leaves the shaft
bare, and the game shows the danger as reality does.

### `pto`: truck and engine power take-off

- **Covers:** gearbox PTOs on SAE J704 six- and eight-bolt openings (constant-mesh with air, electric or hydraulic
  shift, and hot-shift PTOs with a wet clutch that engage on the move), transfer-case PTOs on four-wheel-drive trucks'
  drop boxes, engine front PTOs (from the crank nose, with or without a clutch), engine rear PTOs (from the timing gear
  train), clutch PTOs for stationary engines (an over-centre dry clutch in an SAE J617 housing, for chippers, pumps and
  crushers), and split-shaft PTOs in a drive line; 50 N·m to 3 kN·m.
- **Parameters:** type; ratio (from tooth counts); output (SAE J744 pump pad, companion flange, keyed shaft);
  engagement (air, electric, hydraulic, manual lever, wet clutch); torque rating; details (optional): continuous and
  intermittent torque, ratio to engine speed, direction of rotation.
- **Stretch and snap:** sized by torque; the ratio comes from whole tooth counts; mounting flanges snap to SAE J704 or
  SAE J617.
- **Presets (8):** small gearbox PTO with SAE A pad, six-bolt gearbox PTO with SAE B pad (the common truck pump drive),
  hot-shift PTO with a wet clutch, engine rear PTO, transfer-case PTO, split-shaft PTO, clutch PTO in an SAE 3 housing
  with an 11.5 in clutch, front crank PTO.
- **Options:** overspeed protection in its controller; engagement indicator switch (`sensor_presence`).
- **Interfaces:** `M-FLANGE` to the SAE J704 opening or SAE J617 housing; output `M-FLANGE` (SAE J744 pad or a
  companion flange) or `M-KEY`; `F-AIR`, `F-PORT` or `E-CONN` engagement.
- **Simulation:** gears turn only when its actuator engages them; engaging a constant-mesh PTO on the move clashes and
  breaks teeth, and a hot-shift PTO slips and heats its clutch instead; the driven load's torque reaches the gearbox
  at the PTO's ratio; a pump driven too fast by a high engine speed cavitates. Ratings follow SAE J704.
- **Look:** small cast gear housing on the gearbox flank with its engagement cylinder and pump on the pad; cutaway
  showing the idler gear in mesh.
- **Use:** engaged from the cab with the clutch down or by its switch; gear oil shared with the gearbox.
- **Vehicles:** CR, W.
- **Phase:** 5 A.

### `pto_tractor`: tractor PTO

- **Covers:** tractor rear and front PTO units from 20 to 300 kW: rear PTOs with one to four speeds (540, 540E, 1,000
  and 1,000E rpm, the economy speeds reached at about 1,550 to 1,650 engine rpm instead of about 1,900 to 2,100), driven
  straight from the engine and independent of the gearbox, with a wet multi-plate clutch, an electronically modulated
  soft start and a PTO brake; ground-speed PTO as an option; interchangeable stubs to ISO 500-1 (type 1: 35 mm, 6
  splines, 540 rpm; type 2: 35 mm, 21 splines, 1,000 rpm; type 3: 45 mm, 20 splines, 1,000 rpm); front PTO units to
  ISO 8759-1 at 1,000 rpm with their own clutch, bolted to the engine's front.
- **Parameters:** front or rear; speeds fitted; rated power; clutch (plates, apply pressure about 15 to 20 bar);
  soft-start profile (from its controller); stub type; ground-speed drive; details (optional): rated PTO power, engine
  speed at each PTO speed, maximum stub torque.
- **Stretch and snap:** rated power stretches within the frame and the clutch and gears follow; speeds snap to the four
  standard ones; stubs snap to ISO 500-1 types.
- **Presets (6):** small rear PTO 540 (compact tractor), rear PTO 540/540E/1,000/1,000E for a 150 hp tractor, heavy
  rear PTO 1,000 with a type 3 stub (300 hp), front PTO 1,000 (110 kW), front PTO 1,000E, ground-speed PTO.
- **Options:** fender buttons to start and stop it from outside (`push_button`); automatic stop when the hitch rises
  past a set height; overspeed warning.
- **Interfaces:** `M-FLANGE` to the gearbox's rear PTO housing or the engine's front; `M-SPLINE` ISO 500 stub output;
  `F-PORT` clutch apply; `E-CONN` solenoid and speed sensor.
- **Simulation:** the clutch's torque from its modulated pressure; the soft start brings a heavy rotor (a baler's
  flywheel, a mower's discs) up to speed without stalling the engine or breaking the shaft; a slipping clutch heats its
  oil; the brake stops the stub when the clutch opens, while a rotor behind an overrunning coupler runs on; engine speed
  sets PTO speed, so a 1,000 rpm implement run on 540 is slow and weak; a ground-speed PTO turns with the wheels.
  Source: Renius, *Fundamentals of Tractor Design* (Springer, 2020).
- **Look:** splined stub under its U-shaped shield (ISO 500-1), speed decals, fender buttons; cutaway with the clutch
  pack and the speed gears.
- **Use:** speed chosen with a lever or switch, engaged from the cab or the fender buttons; stub changed after
  removing its circlip.
- **Vehicles:** FT.
- **Phase:** 5 A.

### `pto_driveline`: PTO drive shaft

- **Covers:** PTO drive shafts between a tractor and an implement, and between an implement's gearboxes (ISO 5673-1):
  two universal joints (about 25° in continuous work with equal angles, more for short turns at low power) or a
  wide-angle constant-velocity joint at the tractor end (50°, 70° or 80° classes, at reduced power at the higher
  angles); telescoping profile tubes (lemon, triangular, star or splined); a plastic guard to ISO 5674 held still by
  chains; yoke ends for ISO 500 stubs (push-pin, ball collar, clamp cone); torque series from about 300 to over
  3,000 N·m at 540 rpm.
- **Parameters:** series (torque class); closed length and extension; tube profile; joints at each end (cardan,
  wide-angle); yoke ends; guard; details (optional): rated power at 540 and 1,000 rpm, maximum working angle, minimum
  tube overlap.
- **Stretch and snap:** the length stretches freely, because the tubes are cut to fit as a fitter cuts them; the
  series, joints and yokes snap to their sizes; the validator checks the tube overlap at the longest and shortest
  positions the hitch and a full turn can reach (enough overlap in work, never bottoming out in a tight turn).
- **Presets (8):** small (compact tractor, about 20 kW), standard 540 (about 50 kW), standard 1,000 (about 110 kW),
  heavy (about 150 kW), wide-angle 80° (trailed implements), wide-angle 50°, implement intermediate shaft, baler
  shaft with a cam clutch.
- **Options:** the guard and its cones; a `torque_limiter` or a `clutch_overrunning` coupler at the implement end;
  greasing interval.
- **Interfaces:** `M-SPLINE` ISO 500 yokes at the ends; `M-FLANGE` to a limiter or an implement gearbox.
- **Simulation:** each universal joint's speed fluctuation (phased joints at equal angles cancel; out of phase, the
  implement shakes and the joints wear); a constant-velocity joint keeps the speed even through a tight turn; a shaft
  that bottoms out pushes the stub and the gearbox bearings; one pulled too long parts; joints wear without grease; a
  guard with a broken chain spins with the shaft.
- **Look:** yellow guard with its chains, crosses and bearing caps, grease nipples, the shaft turning true at PTO
  speed.
- **Use:** pushed onto the stub by the person until its pin clicks; length cut and checked; greased; chains hooked.
- **Vehicles:** FT, FI.
- **Phase:** 5 A.

### `torque_limiter`: torque limiter

- **Covers:** overload protection in drive lines, on PTO shafts, implements and industrial drives: shear-bolt limiters
  (a bolt of a set grade and diameter shears at its torque), friction slip clutches (spring-loaded friction discs,
  adjustable), cam-type automatic clutches (they disconnect at overload and re-engage when slowed), ratchet clutches,
  and ball-detent industrial limiters; 200 to 5,000 N·m.
- **Parameters:** type; set torque; size (to the shaft series); details (optional): set torque and its tolerance,
  shear bolt grade and diameter, spring length.
- **Stretch and snap:** set torque stretches within the size's range; sizes snap to the PTO shaft series.
- **Presets (7):** shear bolt (mower), friction clutch 900 N·m (power harrow), friction clutch 1,500 N·m (baler main
  drive), cam clutch 2,000 N·m (baler), ratchet clutch (spreader), ball-detent limiter (industrial), heavy friction
  clutch 3,000 N·m.
- **Options:** shear bolts as **service inserts** (grade and size; the wrong bolt protects nothing); a spare-bolt
  holder.
- **Interfaces:** `M-SPLINE` and `M-FLANGE` between a `pto_driveline` and an implement gearbox, or in any shaft line.
- **Simulation:** a shear bolt breaks at its torque and the drive spins free until a new bolt is fitted; a friction
  clutch slips above its setting and heats (a long slip burns its linings; one rusted solid over winter protects
  nothing until it is freed, the real pre-season check); a cam clutch cuts out and re-engages; a ratchet clutch
  clatters.
- **Look:** compact flange units, friction disc stack and springs visible, a shear bolt with its spare.
- **Use:** a sheared bolt replaced with the right grade; friction clutches freed and checked before the season.
- **Vehicles:** FI, W.
- **Phase:** 5 A.
