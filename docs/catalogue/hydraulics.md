# Hydraulics

Pressure reaches a cylinder only through placed hoses and valves (plan, 14.1). Every line is placed: suction,
pressure, return, drain and pilot (17.6a). Oil temperature is simulated, never pinned; hoses burst at their rating;
jet reactions apply. Hoses, tubes and fittings are in `fluids.md`; accumulators in `energy-storage.md`; oil coolers in
`thermal.md`; filters in `fluids.md`.

Hydraulic fluids come from the material library: mineral oils of ISO VG 32, 46 and 68 (HM and HV per ISO 6743-4),
biodegradable esters, and water-glycol.

Every real circuit type is built from these families (plan, 23.1), and a circuit is only what is placed:
- **open centre:** a fixed pump (`pump_gear`) through open-centre sections back to tank, as on a log splitter or a
  small loader;
- **closed centre, pressure-compensated:** a variable pump (`pump_piston`) holding a set pressure for closed-centre
  sections and accumulators;
- **load sensing:** a variable pump whose flow compensator holds a margin above the highest load, sensed through
  shuttle lines from every `valve_directional` section, with a priority valve (`valve_flow`) feeding steering first,
  pre- or post-compensated (flow sharing) sections, and horsepower limiting that protects the engine;
- **pilot control:** a pilot pump and reducing valve (`valve_pressure`) with its `accumulator_hydraulic`, joysticks
  and pedals (`control_stick`, `pedal`) sending pilot pressure to main spools, and a pilot lock;
- **load holding:** counterbalance and pilot-operated checks (`valve_load_holding`) on every load-holding port, float
  and regeneration spools in `valve_directional`;
- **hydrostatic drives:** open loop (a pump, a directional valve and a motor with its counterbalance valve) and closed
  loop (a closed-circuit `pump_piston` with its charge pump and multifunction reliefs, a `motor_hydraulic`, and a
  flushing valve in `valve_pressure`), or an integrated `hydrostatic_transmission`;
- **brakes:** full-power hydraulic brakes with accumulators and a pedal valve (`valve_brake_hydraulic`).

Cavitation, aeration, heat and contamination are real failures in every one of them: a blocked suction strainer
cavitates the pump, a return line above the oil foams it, a relief blowing off heats it, and dirt scores spools and
seals.

## Pumps and motors

### `pump_gear`: gear pump

- **Covers:** external gear pumps, single and tandem, 1 to 250 cm³/rev, to about 250 to 300 bar; internal gear and
  gerotor pumps for charge, pilot, lubrication and steering supplies; two-stage (high-low) pumps with an unloading
  valve for log splitters and presses (the large section unloads at about 35 to 50 bar and the small one carries on
  to about 200 to 250 bar); PTO pumps on a speed-up box.
- **Parameters:** displacement; pressure rating; mounting and shaft (SAE J744 or ISO 3019-2); ports; rotation; sections
  (tandem, two-stage); details (optional): displacement, maximum continuous and peak pressure, speed range, volumetric
  efficiency at rated pressure.
- **Stretch and snap:** displacement stretches freely and the gear width follows (gear diameter by frame group); flanges
  and shafts snap to their standards.
- **Presets (15):** small 4, medium 16 and large 63 cm³/rev with the steps between (8, 32) in three frame groups;
  pilot pump 10 cm³/rev; tandem 32 + 16; two-stage 16 + 4 cm³/rev with its unloader (log splitter); PTO pump 40 cm³/rev
  on a 540 rpm speed-up box.
- **Options:** integrated relief valve; priority valve.
- **Interfaces:** `M-FLANGE` and `M-SPLINE` to a drive; `F-FLANGE` or `F-PORT` ports.
- **Simulation:** flow from displacement and speed less leakage that rises with pressure, temperature and wear;
  cavitation on a restricted or long suction line (noise, then damage); input torque on its drive.
- **Look:** two-piece aluminium body with gears turning in cutaway, flange ports.
- **Use:** primed before first start.
- **Vehicles:** EX (pilot), CR (auxiliaries), FT, WL, AD, TH, MK, W.
- **Phase:** 2 B.

### `pump_vane`: vane pump

- **Covers:** fixed and variable vane pumps: power steering pumps (8 to 20 cm³/rev, 70 to 140 bar), industrial vane
  pumps.
- **Parameters:** displacement; pressure; flow control valve; drive (belt pulley, gear, electric motor for
  electro-hydraulic steering).
- **Stretch and snap:** displacement stretches within frame sizes.
- **Presets (4):** steering pump 12 cm³/rev, electro-hydraulic steering pump, industrial 25 cm³/rev.
- **Options:** integrated reservoir.
- **Interfaces:** `M-BELT` pulley or flange; `F-PORT`.
- **Simulation:** flow with internal flow control; whines when low on fluid.
- **Look:** compact pump with pulley.
- **Use:** fluid topped up.
- **Vehicles:** CR (steering), players' builds.
- **Phase:** 5 B.

### `pump_piston`: axial piston pump

- **Covers:** swashplate and bent-axis axial piston pumps, open and closed circuit, 10 to 500 cm³/rev, 350 to 450 bar;
  tandem pumps. Open-circuit controls: pressure compensator (cut-off), load sensing with a flow compensator (margin
  about 14 to 30 bar), horsepower (torque) limiting, electronic displacement and power control with engine anti-stall,
  negative and positive flow control (excavators). Closed-circuit pumps for hydrostatic drives: a built-in charge pump,
  multifunction high-pressure reliefs with make-up checks, pressure cut-off, and speed-related (automotive) control
  with inching.
- **Parameters:** maximum displacement; control (with settings: margin pressure, cut-off, power curve, anti-stall);
  mounting and shaft; through-drive for a second pump; charge pump and reliefs (closed circuit); details (optional):
  maximum displacement, rated and peak pressure, speed limits, efficiency map, control settings.
- **Stretch and snap:** displacement snaps to the real frame series (because rotating groups come in frames: about 18,
  28, 45, 71, 100, 140, 180, 250 cm³/rev); controls and settings stretch freely.
- **Presets (12):** small 28 cm³/rev, 20 t excavator tandem 2 × 112 cm³/rev with power control, crane load-sensing
  145 cm³/rev, tractor load-sensing 71 cm³/rev (about 150 L/min), backhoe load-sensing 75 cm³/rev, wheel loader
  load-sensing 100 cm³/rev, closed circuit 75 cm³/rev (telehandler drive), closed circuit 100 cm³/rev (one per dozer
  track), with the frame steps between.
- **Options:** displacement sensor; pressure sensors on ports.
- **Interfaces:** `M-FLANGE` SAE J744 C or D; `F-FLANGE` code 62 pressure port; `F-PORT` case drain (a placed drain line
  is required, as in reality).
- **Simulation:** swashplate angle from its control's balance of forces (load sensing truly senses the highest load
  through placed shuttle lines); volumetric and mechanical efficiency by pressure, speed and oil viscosity; case drain
  flow rising with wear; cavitation; power limiting loads the engine.
- **Look:** cutaway pistons reciprocating in a turning barrel, swashplate tilting with displacement.
- **Use:** case filled before start; control settings adjusted.
- **Vehicles:** EX, CR, FT, BH, WL, DZ, TH.
- **Phase:** 5 A.

### `pump_hand`: hand pump

- **Covers:** single- and double-acting hand pumps for jacks, emergency lowering and brake bleeding; helm pumps for
  boat steering.
- **Parameters:** displacement per stroke; pressure; reservoir; lever.
- **Stretch and snap:** sized by displacement.
- **Presets (3):** emergency hand pump, helm pump, jack pump.
- **Options:** release valve.
- **Interfaces:** `F-PORT`; lever.
- **Simulation:** flow from the person's strokes.
- **Look:** lever and small reservoir.
- **Use:** pumped by hand.
- **Vehicles:** CR (emergency), BT (helm), tools.
- **Phase:** 5 C.

### `motor_hydraulic`: hydraulic motor

- **Covers:** orbital (gerotor and roller-star) low-speed motors (8 to 1,000 cm³/rev), gear motors, axial piston
  motors (fixed and variable, two-speed), radial piston cam-lobe motors for wheels and winches.
- **Parameters:** type; displacement; pressure; shaft and mounting; brake (integrated spring brake); two-speed shift.
- **Stretch and snap:** displacement snaps to frame series for piston motors and stretches within orbital frames.
- **Presets (12):** 20 t excavator travel motor two-speed, swing motor, crane winch motor, orbital 200 cm³/rev, wheel
  motor 1,000 cm³/rev, variable bent-axis track motor 107 cm³/rev (dozer), variable drive motor 80 cm³/rev
  (telehandler).
- **Options:** counterbalance valve block on the motor; speed sensor.
- **Interfaces:** `M-FLANGE` to gearboxes; `M-SPLINE`; `F-PORT` and `F-FLANGE`; case drain.
- **Simulation:** torque from pressure difference × displacement with efficiency; leakage creep under load (a load held
  by a motor alone drifts down, so brakes and valves are needed); starting torque lower than running.
- **Look:** cutaway pistons or gerotor turning.
- **Use:** case drain checked.
- **Vehicles:** EX, CR, BT (thruster option), WL, DZ, TH.
- **Phase:** 2 B.

### `cylinder_hydraulic`: hydraulic cylinder

- **Covers:** double-acting and single-acting cylinders, plunger rams, multi-stage telescopic cylinders, differential
  and
  through-rod cylinders; bores 25 to 500 mm (ISO 3320 series), strokes to 12 m (ISO 4393 preferred strokes), 160 to
  350 bar; and single-acting brake actuators for hydraulically braked trailers.
- **Parameters:** bore; rod diameter (ISO 3320 pairs); stroke; mounting style (clevis, eye with spherical bearing,
  trunnion, flange, foot per ISO 6099); cushions; ports (positions and sizes); rod material (chrome-plated, induction-
  hardened); stages (telescopic); details (optional): rated pressure, seal friction, maximum rod speed.
- **Stretch and snap:** stroke stretches freely in 1 mm steps; bore and rod snap to ISO 3320 (cylinders are made in
  them); mountings snap to ISO 8132 and 8133 sizes; tube walls follow pressure and bore.
- **Presets (20):** 20 t excavator boom (about 120 bore), arm (about 135 bore), bucket (about 115 bore), crane luffing,
  crane telescopic 3-stage, outrigger jack, outrigger extension, steering 50 bore, tipper 4-stage, log splitter 100 ×
  610 mm, tractor external lift ram 90 bore, front loader lift 70 bore, wheel loader lift 150 bore, telehandler lift 125
  bore, trailer brake actuator.
- **Options:** position sensor (`sensor_position` magnetostrictive inside the rod); load-holding valve block; rod
  protection.
- **Interfaces:** `M-PIN` at both ends; `F-PORT` or `F-FLANGE`.
- **Simulation:** force from pressures on the piston and annulus areas; pushes at its end stops (17.6a); rod buckling
  (Euler with end fixity) at long strokes; seal leakage internal and external; rod scoring from dirt; cushions
  decelerate at ends; burst at its rating.
- **Look:** chrome rod extending at its simulated position, rod wiper, ports with fittings, grease points at the eyes.
- **Use:** rod checked for scoring; seals replaced.
- **Vehicles:** EX, CR, TL (tipper option), FT, FI, BH, WL, DZ, AD, TH, MK, W.
- **Phase:** 2 B.

## Valves

### `valve_directional`: directional control valve

- **Covers:** monoblock and sectional mobile valves (open centre, closed centre, load-sensing, flow-sharing post-
  compensated), subplate valves (ISO 4401 sizes 03, 05, 07), solenoid on-off and proportional valves, pilot-operated
  main valves for excavators and cranes; tractor electro-hydraulic remote sections with flow and time control and a
  detent that kicks out at full pressure, electro-hydraulic hitch control valves, mid-mount front loader valves with
  float, and single-section log splitter valves whose detent returns the spool to neutral at the end of the stroke.
- **Parameters:** sections and their spool functions (double-acting, single-acting, motor, float, regenerative: the
  rod-end oil fed to the head end for speed); compensation (none, pre-compensated load sensing, post-compensated flow
  sharing, which slows every function in proportion when the pump runs short); centre type; spool
  flow rating; actuation per section (lever, hydraulic pilot, electro-proportional, solenoid); compensators; port
  reliefs
  and anti-cavitation checks per port; inlet section (relief, unloader, power-beyond port); details (optional): rated
  flow per section, pressure drop curve, relief settings.
- **Stretch and snap:** section count is a whole number and the bank grows at the section pitch; flow ratings snap to
  the
  body sizes.
- **Presets (15):** 20 t excavator main valve (two pump groups, nine sections), crane load-sensing bank (six sections),
  outrigger 4-section manual bank, ISO 4401-03 solenoid valve, proportional valve size 06, log splitter valve with an
  auto-return detent, tractor remote section (electro-hydraulic, flow and timer), electronic hitch valve, front loader
  valve with float and third service, wheel loader pilot-operated two-section valve with ride control.
- **Options:** float detent; spool position sensors.
- **Interfaces:** `F-PORT` and `F-FLANGE` work ports; `F-PORT` pilot; `E-CONN` solenoids; lever linkage.
- **Simulation:** orifice flow through spool metering edges by spool position (pressure drop from the real flow
  equation); pressure compensation; leakage; spool sticking from dirt or heat; jet reaction forces on the spool.
- **Look:** cutaway spools sliding at their simulated positions (plan, 14.2), stacked sections with tie rods.
- **Use:** port reliefs adjusted with an Allen key and a gauge.
- **Vehicles:** EX, CR, TL (tipper option), FT, BH, WL, DZ, AD, TH, MK.
- **Phase:** 2 B.

### `valve_pressure`: pressure valve

- **Covers:** direct and pilot-operated relief valves, pressure-reducing, sequence and unloading valves (the unloader
  of a two-stage pump among them), and the valves of closed circuits: multifunction high-pressure reliefs with make-up,
  charge reliefs and flushing (hot-oil shuttle) valves; as cartridges (common cavities to ISO 7789) and in line bodies.
- **Parameters:** function; setting range; flow rating; adjustment (screw, proportional solenoid); details
  (optional): rated flow, cracking pressure and pressure override curve.
- **Stretch and snap:** cavity sizes snap to the standard; settings stretch within range.
- **Presets (11):** main relief 350 bar, pilot reducing 35 bar, sequence valve (plough turnover), unloading valve,
  proportional relief, two-stage pump unloader 40 bar, multifunction relief 420 bar, closed-circuit flushing valve.
- **Options:** tamper cap.
- **Interfaces:** cartridge cavity or `F-PORT`.
- **Simulation:** opening characteristic with override; heat generated by throttled flow (a relief blowing off heats the
  oil fast).
- **Look:** cartridge with lock nut and adjustment screw.
- **Use:** set with a gauge.
- **Vehicles:** EX, CR, WL, DZ, MK.
- **Phase:** 2 B.

### `valve_flow`: flow valve

- **Covers:** needle valves, pressure-compensated flow controls, priority valves (static- and dynamic-signal
  load-sensing priority valves that feed steering first and the rest after), flow dividers, orifices, shuttle valves.
- **Parameters:** function; flow rating; adjustment.
- **Stretch and snap:** sizes snap to cavities and ports.
- **Presets (7):** needle valve, compensated flow control, priority valve for steering, load-sensing priority valve
  80 L/min (dynamic signal), flow divider 50:50, shuttle.
- **Options:** check bypass.
- **Interfaces:** cavity or `F-PORT`.
- **Simulation:** orifice and compensator behaviour; temperature changes flow through non-compensated orifices.
- **Look:** small cartridges and inline bodies.
- **Use:** adjusted by hand.
- **Vehicles:** EX, CR, FT, BH, WL, AD.
- **Phase:** 5 A.

### `valve_load_holding`: load-holding valve

- **Covers:** check valves, pilot-operated checks, counterbalance (over-centre) valves, hose-burst (pipe rupture) valves
  for excavator booms and arms (meeting the lowering requirements of ISO 8643), lock valves for outriggers.
- **Parameters:** function; pilot ratio (counterbalance 3:1 to 10:1); setting; flow; mounting (on the cylinder, inline).
- **Stretch and snap:** sizes snap to cavities.
- **Presets (6):** boom hose-burst valve, counterbalance for winch motor, outrigger pilot check pair, crane luffing
  counterbalance.
- **Options:** manual lowering screw.
- **Interfaces:** flanged to the cylinder or motor port.
- **Simulation:** holds loads against leakage, opens by pilot pressure; badly set counterbalances make loads chatter
  and bounce.
- **Look:** valve block bolted directly on the cylinder.
- **Use:** emergency lowering by its screw.
- **Vehicles:** EX, CR, BH, TH.
- **Phase:** 2 B.

### `manifold_block`: manifold block

- **Covers:** hydraulic integrated circuit blocks with any number of cartridge cavities and ports joined by drilled
  galleries; aluminium (to about 210 bar), ductile iron and steel (to about 420 bar).
- **Parameters:** cavities and their positions; ports; galleries (drawn as a circuit, drilled automatically with real
  cross-drillings and plugs); material.
- **Stretch and snap:** block dimensions stretch freely around its cavities and galleries; minimum wall between
  drillings
  is kept and the builder refuses a block too thin.
- **Presets (4):** swing brake block, outrigger selector block, pilot supply block.
- **Options:** test points; mounting holes.
- **Interfaces:** cavities; `F-PORT`.
- **Simulation:** gallery pressure drops; cartridges act by their families.
- **Look:** machined block with plugs and labelled ports.
- **Use:** cartridges swapped.
- **Vehicles:** EX, CR, FI.
- **Phase:** 5 A.

## Tanks and joints

### `reservoir_hydraulic`: hydraulic reservoir

- **Covers:** hydraulic tanks with suction strainers, return diffusers and baffles, filler-breathers, sight glasses,
  temperature switches and drains; 5 to 1,000 L.
- **Parameters:** shape (fitted to space); volume; material; fittings placed (suction, returns, drain lines,
  breather, sight glass, filter housing); pressurisation (vented or pressurised).
- **Stretch and snap:** shape and volume free; fittings keep their sizes; the builder warns when volume is small for the
  pump flow (a common mobile rule of thumb is one to three times the pump flow per minute).
- **Presets (6):** 20 t excavator 150 L, crane 300 L, tipper 60 L, log splitter 25 L, steering 2 L.
- **Options:** pressurised cap; return filter in the lid.
- **Interfaces:** `F-PORT` and `F-FLANGE`; `F-FILL` filler-breather.
- **Simulation:** oil volume and temperature; air entrainment and foaming when returns are badly placed; condensation
  water; suction starvation at steep angles and low level.
- **Look:** welded tank with sight glass showing the level, breather, labels.
- **Use:** level checked at the sight glass; topped up through the filler.
- **Vehicles:** EX, CR, TL (tipper option), FT, BH, WL, DZ, TH, MK.
- **Phase:** 2 B.

### `rotary_union`: hydraulic rotary union

- **Covers:** swivel joints that carry fluid across a rotating joint: excavator centre joints (4 to 10 passages), crane
  rotary unions, single-passage swivels in hose lines.
- **Parameters:** passage count and sizes; pressure; drain passage; integrated slip ring option (`slip_ring`).
- **Stretch and snap:** passages whole; body grows with passages.
- **Presets (4):** 20 t excavator centre joint, crane rotary union 8-passage, inline swivel.
- **Options:** combined electrical slip ring.
- **Interfaces:** `F-PORT` on both halves; `M-BOLT` to each structure.
- **Simulation:** cross-leakage between passages rises with wear; carries every line through the rotation (17.6a: no
  implied lines through a slewing ring).
- **Look:** stacked spool with ports on the rotor and stator.
- **Use:** seals replaced.
- **Vehicles:** EX, CR.
- **Phase:** 5 A.

### `quick_coupler_hydraulic`: hydraulic quick coupling

- **Covers:** quick couplings for attachments and service: ISO 7241 series A and B (poppet and ball), ISO 16028
  flat-face, ISO 5675 agricultural (the tractor's remote couplers), ISO 5676 for hydraulic trailer brakes,
  power-beyond sets (pressure, return and load-sense lines), multi-couplers that join two to four lines with one lever,
  screw-to-connect couplings for high pressure, test points (M16 × 2).
- **Parameters:** series; size; pressure; male or female.
- **Stretch and snap:** snaps to the series.
- **Presets (11):** flat-face 1/2 in pair, ISO 7241-A 3/8 in pair, ISO 5675 1/2 in pair, ISO 5676 brake coupling,
  power-beyond set, four-line multi-coupler (front loader), screw-to-connect 3/4 in, test point M16 × 2.
- **Options:** dust caps.
- **Interfaces:** `F-PORT` behind; the coupling mates only with its pair.
- **Simulation:** connects only depressurised (trapped pressure makes it impossible, as in reality); spills a little
  oil; pressure drop across it.
- **Look:** flat faces with dust caps, colour rings.
- **Use:** connected by hand after relieving pressure.
- **Vehicles:** EX, CR, TL, FT, FI, TH.
- **Phase:** 2 B.

## Power units, brake valves and hand tools

### `power_pack_hydraulic`: hydraulic power unit

- **Covers:** compact power units bought and swapped as one unit, a motor or engine, a pump, a tank and a valve in one
  assembly: 12 and 24 V DC packs (0.8 to 4 kW) for tail lifts, tipping bodies, dock levellers and snow ploughs; single-
  and three-phase AC packs (0.37 to 22 kW) for presses, lifts and benches; petrol-engine packs (4 to 15 kW) for log
  splitters and hydraulic hand tools. Larger power units are built from separate modules (`motor_induction`,
  `pump_piston` or `pump_gear`, `reservoir_hydraulic`, `manifold_block`).
- **Parameters:** drive (DC motor, AC motor in its IEC frame, petrol engine); pump (displacement, or a two-stage set);
  tank (1 to 60 L) and orientation; valve (none, single-acting with a lowering solenoid, double-acting with a detent
  lever); relief setting; details (optional): motor rating and duty (S2 or S3 to IEC 60034-1), pump displacement,
  relief pressure, usable tank volume.
- **Stretch and snap:** tank length stretches with its volume; motors snap to their frames and pumps to their sizes.
- **Presets (8):** tipper pack 12 V 2 kW, tail lift pack 24 V, snow plough pack 12 V, bench pack 230 V 1.5 kW, workshop
  pack 400 V 7.5 kW, log splitter pack 6.5 kW petrol two-stage, hand-tool pack 20 L/min petrol, dock leveller pack
  400 V.
- **Options:** pendant control on a cable (`push_button`); oil cooler; return filter; gauge.
- **Interfaces:** `F-PORT` work ports; `E-STUD` DC supply, or `E-TERM` or `E-MAINS` AC; `M-BOLT` feet; flat-face
  couplings (`quick_coupler_hydraulic`) on hand-tool packs.
- **Simulation:** its motor or engine, pump, relief and valve behave as their own families' models inside one housing;
  a DC pack draws a few hundred amperes, so a thin cable or a tired battery slows it; short-time-rated motors overheat
  on long runs; a small tank heats fast and foams.
- **Look:** motor, pump block and a translucent or steel tank in one unit, with its solenoid cartridge and label.
- **Use:** oil topped up; run from its pendant; swapped whole.
- **Vehicles:** TL (tipper option), MK, W.
- **Phase:** 2 B.

### `valve_brake_hydraulic`: hydraulic brake valve

- **Covers:** the valves of full-power hydraulic brakes on machines and tractors: accumulator charging valves (cutting
  in at about 130 bar and out at about 160 bar), single- and dual-circuit pedal brake valves (pressure in proportion to
  pedal travel), inching brake valves, park brake solenoid valves for spring-applied brakes, and tractor trailer brake
  valves for single-line and two-line hydraulic trailer brakes (the two-line system of Regulation (EU) 2015/68, with a
  control line to about 150 bar and a supplementary line whose loss applies the trailer's brakes).
- **Parameters:** function; circuits; output pressure range; pedal ratio; accumulator ports; details (optional):
  output pressure against pedal stroke, charging thresholds, flow.
- **Stretch and snap:** bodies snap to their flow sizes; settings stretch within range.
- **Presets (6):** dual-circuit machine brake valve, accumulator charging valve, inching brake valve, park brake
  valve, tractor trailer brake valve (single-line), tractor trailer brake valve (two-line).
- **Options:** low accumulator pressure switch (`sensor_pressure`); brake light switch.
- **Interfaces:** `F-PORT`; pedal linkage (`pedal`); `E-CONN` solenoids.
- **Simulation:** meters pressure from pedal force against its spool and spring; with the engine stopped, braking
  lasts only as long as the accumulators hold (ISO 3450 asks for a number of stored-energy applications, and a lost
  precharge cuts them); the trailer valve brakes the trailer in step with the tractor's own brake pressure and applies
  its brakes if the supplementary line parts.
- **Look:** cast valve under the cab floor beneath its pedals, accumulators beside it.
- **Use:** accumulator precharge checked with the `test_gauge_kit`.
- **Vehicles:** FT, FI, BH, WL, DZ, AD, TH.
- **Phase:** 5 A.

### `hydraulic_hand_tool`: hydraulic hand tool

- **Covers:** hand-held tools run from a power pack or a carrier's auxiliary circuit: breakers (10 to 30 kg class),
  cut-off saws (300 to 400 mm), chain saws, core drills, impact wrenches, submersible trash pumps and post drivers;
  open-centre tools at about 20 to 40 L/min and 100 to 140 bar.
- **Parameters:** tool type; flow class; steel, blade or socket; details (optional): rated flow and pressure, maximum
  relief, back-pressure limit, impact energy or torque.
- **Stretch and snap:** flow classes snap to the common ones; tools come in real sizes.
- **Presets (7):** light breaker, heavy breaker, cut-off saw 350 mm, chain saw, core drill, impact wrench 1 in, trash
  pump 3 in.
- **Options:** steels as **service inserts**, as for air breakers; twin hoses with flat-face couplings
  (`quick_coupler_hydraulic`).
- **Interfaces:** `F-PORT` behind its couplings; held in the person's hands.
- **Simulation:** flow sets speed and blow rate; a carrier's 60 L/min into a 20 L/min tool overheats and wrecks it
  unless a flow control is placed; back pressure on the return line kills a breaker's blow; a small pack's oil heats.
- **Look:** compact tools with twin hoses.
- **Use:** held by the person; its flow class matched to the source.
- **Vehicles:** BH (auxiliary circuit option), MK, W.
- **Phase:** 6 B.
