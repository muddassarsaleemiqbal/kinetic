# Gearboxes

The gearbox families, split from `drivetrain.md` (which holds the clutches, converters and actuators that pair with
them, and everything downstream). Each gearbox is a set of bodies and ratio couplings in the multibody solver with its
real inertia, compliance, backlash and losses (plan, 17.6a), drawn turning at its simulated angle with cutaways showing
the gears inside (14.2).

**Decided (owner, 2026-12-11): four stepped gearbox families plus their actuator modules.** Heavy trucks and machines
build their gearboxes and clutches differently from cars, so they are families of their own, done as real ones are:
- `gearbox_layshaft`: car and light-truck manuals, dual-clutch and sequential boxes, transaxles;
- `gearbox_planetary_auto`: road automatics behind a converter or a start clutch;
- `gearbox_compound`: heavy truck boxes, a splitter, a main section and a range section, manual or automated;
- `gearbox_powershift`: machine transmissions that shift under load on wet clutch packs.

Their actuators are separate modules a mechanic swaps: `clutch_actuator` (slave cylinders, clutch servos, electric
clutch actuators) and `gearshift_actuator` (automated-manual shift units, dual-clutch mechatronic units). The
continuously variable box (`gearbox_cvt`), the fixed-ratio boxes (`gearbox_fixed`), the planetary reductions
(`gearbox_planetary`), the integrated hydrostatic transmission (`hydrostatic_transmission`) and the tractor's
power-split CVT (`gearbox_power_split`) are other principles.

## Stepped gearboxes

### `gearbox_layshaft`: layshaft gearbox

- **Covers:** single-section layshaft gearboxes for cars and light trucks up to about 1,000 N·m: manual gearboxes (3
  to 8 speeds), automated manuals for cars, dual-clutch boxes (6 to 9 speeds, with their two wet or dry clutches),
  sequential dog boxes, and transaxles (the gearbox and the final drive in one case, at the front or the rear of the
  car). Heavy truck range and splitter boxes are `gearbox_compound`.
- **Parameters:** speed count; every ratio (from 0.6 to 6:1) and reverse; shift (synchromesh, dog); actuation (hand
  lever via cables or rods, or a `gearshift_actuator`); clutches (single, dual); layout (inline, or transaxle with its
  `differential` in the case); input and output standards; parking pawl (dual-clutch and automated boxes).
- **Stretch and snap:** speed count is a whole number; each ratio stretches freely and the gears regenerate with whole
  tooth counts at a real module (ISO 54), so the achieved ratio is shown beside the asked one; the case grows with
  the gears' widths and centres. Never a scaled box.
- **Presets (10):** 5-speed manual car, 6-speed manual car, 6-speed sports manual, 6-speed light-truck manual, 6-speed
  manual rear transaxle, 7-speed dual-clutch, 7-speed dual-clutch rear transaxle (sports car), 8-speed dual-clutch,
  5-speed sequential, 6-speed sequential transaxle.
- **Options:** PTO aperture (SAE J704, light trucks); oil cooler ports; oil pump for a dry-sump transaxle.
- **Interfaces:** `M-SPLINE` input; `M-FLANGE` output, or `M-SPLINE` side gears for half shafts on a transaxle;
  `M-FLANGE` SAE J617 or car bell housing, or a torque-tube flange on a transaxle; `M-BOLT` pad for a
  `gearshift_actuator` or a lever housing; `E-CONN`.
- **Simulation:** each gear pair a ratio coupling with mesh losses; synchros with friction cones (crunching when
  rushed); dog engagement; a dual-clutch box preselects the next gear on its other shaft and hands over by slipping
  one clutch off as the other comes on; oil churning losses with temperature; gear and bearing wear; gear teeth break
  under shock.
- **Look:** cutaway with the selected gear's dog engaged, shift forks moving, oil level; ribbed cast case.
- **Use:** oil changed; shift linkage adjusted.
- **Vehicles:** SC, PU (manual option).
- **Phase:** 2 B.

### `gearbox_planetary_auto`: planetary automatic gearbox

- **Covers:** road automatics built from planetary sets, clutches and brakes behind a torque converter or a wet start
  clutch: 4 to 10 speeds, for cars, pickups, vans, buses, coaches and medium and heavy road trucks (to about 2,500 N·m).
  Machine powershift transmissions are `gearbox_powershift`.
- **Parameters:** speed count and ratios (from the chosen layout of planetary sets: Simpson, Ravigneaux, Lepelletier,
  or three to four simple sets); torque rating; starting element (converter or wet clutch); valve body with shift
  solenoids; parking pawl; transfer of control to a placed controller.
- **Stretch and snap:** ratios come from tooth counts of the planetary sets (sun, planets, ring with whole teeth and
  assembly conditions met); the player picks the speed count and the target spread, and the family finds the nearest
  real tooth counts; the case grows with the sets.
- **Presets (8):** 10-speed light truck, 4.70 to 0.64:1, about 1,000 N·m input (Pickup), 6-speed light truck,
  8-speed car, 8-speed with wet start clutch for hybrids (SUV), 6-speed heavy-duty bus and refuse truck, 9-speed
  transverse.
- **Options:** PTO; integral retarder; external cooler; tow-haul shift program (in its controller, holding gears longer
  and braking with the engine on descents).
- **Interfaces:** `M-SPLINE` input from the converter; `M-FLANGE` output or a transfer case flange; `F-PORT` cooler;
  `E-CONN` solenoids and sensors.
- **Simulation:** planetary kinematics with clutch and brake slip during shifts (shift quality from pressure profiles
  set by the controller program); fluid temperature, slipping and burning clutches when the fluid is low; limp mode is
  the controller's choice, not the gearbox's.
- **Look:** cutaway showing planetaries turning at their speeds, clutch packs, valve body below.
- **Use:** fluid checked hot; cooler lines leak.
- **Vehicles:** PU, SUV.
- **Phase:** 2 A.

### `gearbox_compound`: compound truck gearbox

- **Covers:** heavy compound gearboxes for trucks, tractor units, cranes and heavy haulage, 9 to 18 speeds, about
  1,500 to 3,500 N·m input, after published practice (Naunheimer et al., *Automotive Transmissions*, 2nd ed., Springer
  2011). Three sections in one case:
  - a front **splitter** (two ratios, about 1.2:1 apart, or none on a plain range box);
  - a **main section** of 3 to 6 speeds on a single countershaft or twin countershafts (twin halves the tooth load
    and shortens the box), synchromesh or non-synchronised dog clutches with a clutch brake;
  - a rear **range section** (planetary or layshaft, low and high, about 3.5 to 4.5:1 apart), which doubles the main
    section's speeds: a 12-speed is 3 × 2 × 2, a 16-speed 4 × 2 × 2, and an 18-speed adds a deep reduction and splits
    the high range only;
  - top gear direct (1:1) or overdrive (about 0.75 to 0.85:1); manual boxes shift the range and the splitter by air,
    automated manuals (AMT) shift everything through a `gearshift_actuator`.
- **Parameters:** speed count and the sections' ratios; countershafts (one or two); main section shift (synchromesh,
  non-synchronised with a clutch brake); range type (planetary, layshaft); splitter (none, front); direct drive or
  overdrive; torque rating; shift (hand lever with air range and splitter, or AMT); input shaft (1.75 or 2 in
  10-spline); PTO apertures; parking (none: trucks hold on spring brakes).
- **Stretch and snap:** speed counts are whole numbers built from the sections (2 × 3 × 2, 2 × 4 × 2 and the like);
  each ratio regenerates with whole tooth counts at a real module (ISO 54) and the achieved steps are shown with the
  progression (geometric or progressive); the case grows with the gears' widths and centres and the torque rating;
  the bell housing snaps to SAE J617 sizes 1 and 2.
- **Presets (8):** 12-speed AMT direct drive (2,600 N·m), 12-speed AMT overdrive (2,600 N·m), 16-speed AMT overdrive
  for heavy haulage (3,100 N·m, the crane), 16-speed manual with air range and splitter, 18-speed twin-countershaft
  manual, 10-speed twin-countershaft range box, 13-speed manual, 9-speed range box.
- **Options:**
  - clutch brake (inertia brake): on non-synchronised boxes, a small brake on the input shaft applied at the end of the
    clutch pedal's travel (or by the AMT's controller) to stop the countershaft for a quiet first engagement when
    standing;
  - integral hydrodynamic retarder on the output (a `retarder` bolted to its rear housing);
  - PTO apertures (SAE J704 six- and eight-bolt, and a rear countershaft PTO);
  - oil cooler and oil pump; low-range interlock switch for a crawler gear.
- **Interfaces:** `M-SPLINE` input; `M-FLANGE` output (DIN and SAE yoke patterns); `M-FLANGE` SAE J617 bell housing;
  `M-BOLT` pads for a `gearshift_actuator` or a lever tower, a `clutch_actuator` and a `retarder`; `F-AIR` range and
  splitter cylinders from a `valve_pneumatic` (the gear-knob valve and the slave valve on the case); `E-CONN` sensors
  (input, countershaft and output speed, neutral, range, gear position).
- **Simulation:**
  - each section's gears as ratio couplings with mesh losses; twin countershafts share the load;
  - **the range and splitter shift as their own air-driven events:** the driver preselects on the knob, the splitter
    shifts as the clutch dips or torque is broken (about 0.15 to 0.3 s), and the range cylinder shifts only through
    neutral (an interlock valve blocks it while a main-section gear is engaged, so the range never shifts in gear);
    low air pressure stops the range and splitter from moving and leaves the box in the section it was in;
  - non-synchronised dogs engage only near equal speed: the driver or the AMT matches speeds (double-declutching, the
    AMT's engine-speed control and countershaft brake), and a rushed shift grinds the dog teeth;
  - the clutch brake stops the countershaft in about a second when applied; ridden while moving, it overheats;
  - oil temperature and churning losses; synchro rings (range section) wear when shifted under load.
- **Look:** long ribbed case with three sections visible from outside (splitter housing, main case, range housing),
  air lines to the range and splitter cylinders, the AMT's shift unit on top; cutaway with countershafts, sliding dog
  collars and the range planetary.
- **Use:** oil changed at the plugs; air lines and filter regulator checked; the clutch brake's engagement set with
  the pedal's travel.
- **Vehicles:** CR.
- **Phase:** 5 A.

### `gearshift_actuator`: gear-shift actuator

- **Covers:** the units that shift an automated gearbox for a controller: XY shift units for automated manuals and
  compound truck boxes (electro-pneumatic, with solenoid valves and air cylinders for the select and shift axes, the
  range and the splitter), electro-hydraulic shift units with an accumulator and pump, electric shift drums for car
  automated manuals, and dual-clutch mechatronic units (valve body with the shift and clutch solenoids, pressure
  sensors and the shift-fork positions).
- **Parameters:** type; axes (select, shift, range, splitter); air pressure range (about 6 to 10 bar) or hydraulic
  pressure (40 to 70 bar for dual-clutch units); shift force; position sensors (contactless, per axis); solenoid count;
  supply voltage (12 or 24 V).
- **Stretch and snap:** sized to its gearbox's shift-rail pattern and pad; ports keep their standard sizes.
- **Presets (5):** truck AMT electro-pneumatic XY unit, electro-hydraulic XY unit, dual-clutch mechatronic unit (sports
  car), car AMT electric shift drum, range-only actuator.
- **Options:** integrated clutch control (truck units that also drive a pneumatic concentric clutch actuator).
- **Interfaces:** `M-BOLT` to its gearbox's pad over the shift rails; `F-AIR` supply from the vehicle's air system, or
  `F-PORT` from its gearbox's oil (mechatronic units); `E-CONN` to the transmission `controller`.
- **Simulation:** each axis moves as an air or oil cylinder against the shift rail's detent and synchro forces, at
  real speeds (a select or shift stroke in about 0.1 to 0.3 s, longer when the air is low or cold); it does only what
  its controller's program commands; a stuck solenoid or a leaking cylinder leaves a gear unselectable; low air stops
  shifting; position sensors drift and need a re-learn on the diagnostic tool.
- **Look:** cast aluminium unit with solenoid valves, air or oil connections and a connector; cylinders and rails in
  cutaway.
- **Use:** re-learned with the `diagnostic_tool` after fitting; air filter drained.
- **Vehicles:** CR, SC.
- **Phase:** 5 A.

### `gearbox_powershift`: powershift transmission

- **Covers:** machine transmissions that shift under load with no break in torque, behind a torque converter, for
  wheel loaders, telehandlers, backhoe loaders, articulated dump trucks, tractors, rough-terrain crane carriers, dozers
  and haul trucks, 50 to 1,500 kW:
  - **countershaft powershift**, layshafts with one hydraulically engaged wet multi-plate clutch pack per gear,
    forward and reverse packs, 3 to 8 forward and 3 to 4 reverse speeds, drop-box output with a front axle disconnect;
  - **planetary powershift** (the variant for dozers and large haul trucks), planetary sets held by wet clutches and
    brakes, 3 to 7 speeds.
- **Parameters:** layout (countershaft, planetary); forward and reverse speeds and ratios; clutch packs (plates,
  diameters, apply pressure about 15 to 25 bar); converter (a `torque_converter` module with lock-up, or none: a
  tractor's powershift launches on its clutch packs and its shuttle); control
  (electro-hydraulic valve body with proportional solenoids from a `controller`, or a hydraulic-manual selector);
  inching or declutch (a pedal that slips the drive clutch so the engine can run fast for the hydraulics while the
  machine creeps); output (drop box, front and rear flanges, parking brake).
- **Stretch and snap:** speed counts whole; each ratio from whole tooth counts at a real module (ISO 54); the case
  grows with the packs and gears; the converter housing snaps to SAE J617.
- **Presets (6):** 4F/3R countershaft for a wheel loader or telehandler, 6F/3R countershaft for a backhoe or a
  rough-terrain crane, 8F/4R countershaft for an articulated dump truck, 3F/3R planetary for a dozer, 7-speed planetary
  for a haul truck, tractor full powershift 18F/6R with a power shuttle (no converter).
- **Options:** front axle disconnect; parking brake on the output (`brake_multidisc`); PTO; kick-down (a button for one
  gear down when digging into a pile); auto-shift program.
- **Interfaces:** `M-SPLINE` input from the converter; `M-FLANGE` outputs front and rear; `M-FLANGE` SAE J617
  converter housing; `F-PORT` cooler and filter; `E-CONN` solenoids and speed sensors.
- **Simulation:** each clutch pack's torque from its modulated pressure; a shift hands torque from one pack to the next
  under load (the overlap set by the controller's pressure profile); forward-reverse shuttles under load put the shuttle
  energy into the packs as heat; inching slips the drive pack; low or hot oil slips and burns packs; a jammed solenoid
  leaves the machine in one gear or neutral.
- **Look:** compact case with the converter at the front, valve body on the side, drop box and two outputs; cutaway
  with clutch packs on each shaft.
- **Use:** oil and filter changed; clutch pressures tested at the test ports with the `test_gauge_kit`.
- **Vehicles:** FT, BH, WL, AD.
- **Phase:** 5 A.

## Continuously variable, transfer, fixed-ratio and hydrostatic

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
- **Vehicles:** PU, CR, AD, TH.
- **Phase:** 2 A.

### `gearbox_fixed`: fixed-ratio gearbox

- **Covers:** fixed-ratio gearboxes: right-angle bevel drives, offset and drop boxes, speed increasers and reducers,
  pump-drive splitter boxes with several outputs, helicopter main gearboxes (spiral bevel and planetary), tail rotor
  and intermediate gearboxes, electric drive reductions, marine reverse-reduction gearboxes.
- **Parameters:** layout (inline helical, offset, right angle, splitter with 2 to 4 outputs, bevel plus planetary);
  each stage's ratio; torque rating; lubrication (splash, pump, with cooler); mounting.
- **Stretch and snap:** ratios from whole tooth counts at real modules; the housing grows with the gears; outputs placed
  freely around a splitter's main gear.
- **Presets (14):** helicopter main gearbox about 6:1 with tail take-off, tail rotor 90° gearbox, e-axle reduction about
  9:1 (SUV), pump splitter box with three pads (excavator option), marine reverse-reduction 2:1, rail axle gearbox, PTO
  speed-up box 1:2.8 for a generator or pump, mower right-angle gearbox, power harrow input gearbox with change gears,
  baler main gearbox.
- **Options:** chip detector (with `sensor_presence`); oil pump and cooler.
- **Interfaces:** `M-SPLINE` and `M-FLANGE` shafts; `M-FLANGE` pads; `F-PORT` oil.
- **Simulation:** ratio couplings with mesh losses; oil temperature; chips from wearing gears.
- **Look:** cutaway with turning gears, cooling fins, chip detector plug.
- **Use:** oil checked through a sight glass.
- **Vehicles:** HE, SUV, BT, TR, EX (option), FI, DZ, CP.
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
- **Vehicles:** EX, CR, FT, BH, WL, DZ, AD, TH.
- **Phase:** 5 A.

### `hydrostatic_transmission`: integrated hydrostatic transmission

- **Covers:** hydrostatic transmissions built as one swappable unit: a variable pump and a fixed or variable motor in
  one housing with their charge pump and valves, as integrated hydrostatic transaxles (with the reduction gears and
  differential) for compact tractors, ride-on mowers, small dumpers and utility vehicles, 5 to 40 kW. Larger
  hydrostatic drives (an excavator's travel, a loader's drive) are assembled from separate modules: `pump_piston`,
  `motor_hydraulic`, `valve_pressure`, `gearbox_planetary` and hoses, as on the excavator.
- **Parameters:** pump and motor displacement (5 to 50 cm³); maximum pressure (about 150 to 350 bar); reduction and
  differential (transaxle); control (swash-plate lever or pedal, servo, or electric from a `controller`); range gears;
  bypass valve for towing.
- **Stretch and snap:** displacements snap to the unit's series; the housing follows; the axle ends snap to their
  shaft standards.
- **Presets (4):** mower transaxle 10 cm³, compact tractor HST 25 cm³ with two ranges, small dumper pump-motor unit,
  utility vehicle transaxle.
- **Options:** differential lock; cooling fan on the input; external filter.
- **Interfaces:** `M-BELT` or `M-SPLINE` input; `M-SPLINE` or `M-FLANGE` axle outputs; `M-MOUNT` to the frame;
  `control_cable` or `E-CONN` control; `F-PORT` filter and cooler.
- **Simulation:** flow and torque from the swash angle, displacement and pressure with volumetric and mechanical
  efficiency (Merritt, *Hydraulic Control Systems*, Wiley 1967); internal leakage rising as it heats and wears, so the
  machine slows on a hill when hot; the relief valve limits pushing force; the bypass lets it be pushed.
- **Look:** compact cast housing with cooling fins, fan, control arm and axle tubes; cutaway with the swash plate
  tilting.
- **Use:** oil and filter changed; bypass opened to push the machine.
- **Vehicles:** none of the planned ready-builts; players' mowers, compact tractors and small machines.
- **Phase:** 7 C.

### `gearbox_power_split`: power-split CVT

- **Covers:** hydro-mechanical power-split continuously variable transmissions for tractors and some machines, 60 to
  400 kW: a hydrostatic unit (a variable pump and a fixed or variable motor, inside the case) whose output is summed
  with a mechanical path in planetary sets, over two to four ranges changed by wet clutches, from 0 to 50 km/h with
  active standstill.
- **Parameters:** rated power and input torque; ranges and planetary ratios; hydrostatic unit displacements; range
  clutches; control (engine speed and ratio set by a `controller`); reverse; details (optional): rated input torque,
  top speed, efficiency map.
- **Stretch and snap:** ratios from whole tooth counts at real modules; hydrostatic displacements snap to their frames;
  the case follows.
- **Presets (4):** small CVT (80 kW), tractor CVT with four ranges (150 hp), large tractor CVT (200 kW), machine
  power-split (loader).
- **Options:** PTO drive; creeper; front axle clutch; park lock.
- **Interfaces:** `M-FLANGE` input through a torsional damper on the SAE J620 flywheel; `M-FLANGE` outputs front and
  rear; `F-PORT` cooler and filter; `E-CONN` solenoids and sensors.
- **Simulation:** the hydrostatic path's flow and pressure (Merritt) and the planetary summation set the output speed;
  efficiency peaks where the hydrostatic path carries no power (the range change points) and dips between them; active
  standstill holds the tractor on a slope with the hydrostatic unit; range changes hand torque from one clutch to the
  next; hot oil leaks more in the hydrostatic unit. Source: Renius, *Fundamentals of Tractor Design* (Springer, 2020).
- **Look:** a large case with the hydrostatic unit in cutaway, its swash plate tilting, planetary sets turning.
- **Use:** oil and filters changed.
- **Vehicles:** FT (swap), players' tractors and machines.
- **Phase:** 7 B.
