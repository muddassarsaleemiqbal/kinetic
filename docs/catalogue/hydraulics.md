# Hydraulics

Pressure reaches a cylinder only through placed hoses and valves (plan, 14.1). Every line is placed: suction,
pressure, return, drain and pilot (17.6a). Oil temperature is simulated, never pinned; hoses burst at their rating;
jet reactions apply. Hoses, tubes and fittings are in `fluids.md`; accumulators in `energy-storage.md`; oil coolers in
`thermal.md`; filters in `fluids.md`.

Hydraulic fluids come from the material library: mineral oils of ISO VG 32, 46 and 68 (HM and HV per ISO 6743-4),
biodegradable esters, and water-glycol.

## Pumps and motors

### `pump_gear`: gear pump

- **Covers:** external gear pumps, single and tandem, 1 to 250 cm³/rev, to about 250 to 300 bar, and internal gear and
  gerotor pumps for charge, pilot, lubrication and steering supplies.
- **Parameters:** displacement; pressure rating; mounting and shaft (SAE J744 or ISO 3019-2); ports; rotation; sections
  (tandem).
- **Stretch and snap:** displacement stretches freely and the gear width follows (gear diameter by frame group); flanges
  and shafts snap to their standards.
- **Presets (12):** 4, 8, 16, 32, 63 cm³/rev in three frame groups; pilot pump 10 cm³/rev; tandem 32 + 16.
- **Options:** integrated relief valve; priority valve.
- **Interfaces:** `M-FLANGE` and `M-SPLINE` to a drive; `F-FLANGE` or `F-PORT` ports.
- **Simulation:** flow from displacement and speed less leakage that rises with pressure, temperature and wear;
  cavitation on a restricted or long suction line (noise, then damage); input torque on its drive.
- **Look:** two-piece aluminium body with gears turning in cutaway, flange ports.
- **Use:** primed before first start.
- **Vehicles:** EX (pilot), CR (auxiliaries), W.
- **Phase:** 5 A.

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
  controls: pressure-compensated, load-sensing, power-limited, electro-proportional; tandem pumps.
- **Parameters:** maximum displacement; control (with settings: margin pressure, cut-off, power curve); mounting and
  shaft; through-drive for a second pump; charge pump (closed circuit).
- **Stretch and snap:** displacement snaps to the real frame series (because rotating groups come in frames: about 18,
  28, 45, 71, 100, 140, 180, 250 cm³/rev); controls and settings stretch freely.
- **Presets (8):** 20 t excavator tandem 2 × 112 cm³/rev with power control, crane load-sensing 145 cm³/rev, closed
  circuit 75 cm³/rev, small 28 cm³/rev.
- **Options:** displacement sensor; pressure sensors on ports.
- **Interfaces:** `M-FLANGE` SAE J744 C or D; `F-FLANGE` code 62 pressure port; `F-PORT` case drain (a placed drain line
  is required, as in reality).
- **Simulation:** swashplate angle from its control's balance of forces (load sensing truly senses the highest load
  through placed shuttle lines); volumetric and mechanical efficiency by pressure, speed and oil viscosity; case drain
  flow rising with wear; cavitation; power limiting loads the engine.
- **Look:** cutaway pistons reciprocating in a turning barrel, swashplate tilting with displacement.
- **Use:** case filled before start; control settings adjusted.
- **Vehicles:** EX, CR.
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
- **Presets (10):** 20 t excavator travel motor two-speed, swing motor, crane winch motor, orbital 200 cm³/rev, wheel
  motor 1,000 cm³/rev.
- **Options:** counterbalance valve block on the motor; speed sensor.
- **Interfaces:** `M-FLANGE` to gearboxes; `M-SPLINE`; `F-PORT` and `F-FLANGE`; case drain.
- **Simulation:** torque from pressure difference × displacement with efficiency; leakage creep under load (a load held
  by a motor alone drifts down, so brakes and valves are needed); starting torque lower than running.
- **Look:** cutaway pistons or gerotor turning.
- **Use:** case drain checked.
- **Vehicles:** EX, CR, BT (thruster option).
- **Phase:** 5 A.

### `cylinder_hydraulic`: hydraulic cylinder

- **Covers:** double-acting and single-acting cylinders, plunger rams, multi-stage telescopic cylinders, differential
  and
  through-rod cylinders; bores 25 to 500 mm (ISO 3320 series), strokes to 12 m (ISO 4393 preferred strokes), 160 to
  350 bar.
- **Parameters:** bore; rod diameter (ISO 3320 pairs); stroke; mounting style (clevis, eye with spherical bearing,
  trunnion, flange, foot per ISO 6099); cushions; ports (positions and sizes); rod material (chrome-plated, induction-
  hardened); stages (telescopic).
- **Stretch and snap:** stroke stretches freely in 1 mm steps; bore and rod snap to ISO 3320 (cylinders are made in
  them); mountings snap to ISO 8132 and 8133 sizes; tube walls follow pressure and bore.
- **Presets (16):** 20 t excavator boom (about 120 bore), arm (about 135 bore), bucket (about 115 bore), crane luffing,
  crane telescopic 3-stage, outrigger jack, outrigger extension, steering 50 bore, tipper 4-stage.
- **Options:** position sensor (`sensor_position` magnetostrictive inside the rod); load-holding valve block; rod
  protection.
- **Interfaces:** `M-PIN` at both ends; `F-PORT` or `F-FLANGE`.
- **Simulation:** force from pressures on the piston and annulus areas; pushes at its end stops (17.6a); rod buckling
  (Euler with end fixity) at long strokes; seal leakage internal and external; rod scoring from dirt; cushions
  decelerate at ends; burst at its rating.
- **Look:** chrome rod extending at its simulated position, rod wiper, ports with fittings, grease points at the eyes.
- **Use:** rod checked for scoring; seals replaced.
- **Vehicles:** EX, CR, TL (tipper option), W.
- **Phase:** 5 A.

## Valves

### `valve_directional`: directional control valve

- **Covers:** monoblock and sectional mobile valves (open centre, closed centre, load-sensing, flow-sharing post-
  compensated), subplate valves (ISO 4401 sizes 03, 05, 07), solenoid on-off and proportional valves, pilot-operated
  main valves for excavators and cranes.
- **Parameters:** sections and their spool functions (double-acting, single-acting, motor, float); centre type; spool
  flow rating; actuation per section (lever, hydraulic pilot, electro-proportional, solenoid); compensators; port
  reliefs
  and anti-cavitation checks per port; inlet section (relief, unloader).
- **Stretch and snap:** section count is a whole number and the bank grows at the section pitch; flow ratings snap to
  the
  body sizes.
- **Presets (10):** 20 t excavator main valve (two pump groups, nine sections), crane load-sensing bank (six sections),
  outrigger 4-section manual bank, ISO 4401-03 solenoid valve, proportional valve size 06.
- **Options:** float detent; spool position sensors.
- **Interfaces:** `F-PORT` and `F-FLANGE` work ports; `F-PORT` pilot; `E-CONN` solenoids; lever linkage.
- **Simulation:** orifice flow through spool metering edges by spool position (pressure drop from the real flow
  equation); pressure compensation; leakage; spool sticking from dirt or heat; jet reaction forces on the spool.
- **Look:** cutaway spools sliding at their simulated positions (plan, 14.2), stacked sections with tie rods.
- **Use:** port reliefs adjusted with an Allen key and a gauge.
- **Vehicles:** EX, CR, TL (tipper option).
- **Phase:** 5 A.

### `valve_pressure`: pressure valve

- **Covers:** direct and pilot-operated relief valves, pressure-reducing, sequence and unloading valves, as cartridges
  (common cavities to ISO 7789) and in line bodies.
- **Parameters:** function; setting range; flow rating; adjustment (screw, proportional solenoid).
- **Stretch and snap:** cavity sizes snap to the standard; settings stretch within range.
- **Presets (8):** main relief 350 bar, pilot reducing 35 bar, sequence valve, unloading valve, proportional relief.
- **Options:** tamper cap.
- **Interfaces:** cartridge cavity or `F-PORT`.
- **Simulation:** opening characteristic with override; heat generated by throttled flow (a relief blowing off heats the
  oil fast).
- **Look:** cartridge with lock nut and adjustment screw.
- **Use:** set with a gauge.
- **Vehicles:** EX, CR.
- **Phase:** 5 A.

### `valve_flow`: flow valve

- **Covers:** needle valves, pressure-compensated flow controls, priority valves, flow dividers, orifices, shuttle
  valves.
- **Parameters:** function; flow rating; adjustment.
- **Stretch and snap:** sizes snap to cavities and ports.
- **Presets (6):** needle valve, compensated flow control, priority valve for steering, flow divider 50:50, shuttle.
- **Options:** check bypass.
- **Interfaces:** cavity or `F-PORT`.
- **Simulation:** orifice and compensator behaviour; temperature changes flow through non-compensated orifices.
- **Look:** small cartridges and inline bodies.
- **Use:** adjusted by hand.
- **Vehicles:** EX, CR.
- **Phase:** 5 B.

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
- **Vehicles:** EX, CR.
- **Phase:** 5 A.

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
- **Vehicles:** EX, CR.
- **Phase:** 5 A.

## Tanks and joints

### `reservoir_hydraulic`: hydraulic reservoir

- **Covers:** hydraulic tanks with suction strainers, return diffusers and baffles, filler-breathers, sight glasses,
  temperature switches and drains; 5 to 1,000 L.
- **Parameters:** shape (fitted to space); volume; material; fittings placed (suction, returns, drain lines,
  breather, sight glass, filter housing); pressurisation (vented or pressurised).
- **Stretch and snap:** shape and volume free; fittings keep their sizes; the builder warns when volume is small for the
  pump flow (a common mobile rule of thumb is one to three times the pump flow per minute).
- **Presets (5):** 20 t excavator 150 L, crane 300 L, tipper 60 L, steering 2 L.
- **Options:** pressurised cap; return filter in the lid.
- **Interfaces:** `F-PORT` and `F-FLANGE`; `F-FILL` filler-breather.
- **Simulation:** oil volume and temperature; air entrainment and foaming when returns are badly placed; condensation
  water; suction starvation at steep angles and low level.
- **Look:** welded tank with sight glass showing the level, breather, labels.
- **Use:** level checked at the sight glass; topped up through the filler.
- **Vehicles:** EX, CR, TL (tipper option).
- **Phase:** 5 A.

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
  flat-face, ISO 5675 agricultural, screw-to-connect couplings for high pressure, test points (M16 × 2).
- **Parameters:** series; size; pressure; male or female.
- **Stretch and snap:** snaps to the series.
- **Presets (8):** flat-face 1/2 in pair, ISO 7241-A 3/8 in pair, screw-to-connect 3/4 in, test point M16 × 2.
- **Options:** dust caps.
- **Interfaces:** `F-PORT` behind; the coupling mates only with its pair.
- **Simulation:** connects only depressurised (trapped pressure makes it impossible, as in reality); spills a little
  oil; pressure drop across it.
- **Look:** flat faces with dust caps, colour rings.
- **Use:** connected by hand after relieving pressure.
- **Vehicles:** EX, CR, TL.
- **Phase:** 5 A.
