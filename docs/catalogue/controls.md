# Controls and the human interface

Buttons, switches, knobs, levers, pedals, steering wheels, joysticks, gauges, screens and tell-tales are one family
set (plan, 18.4a): real travel, detents and press animation driven by the control's actual state; legends backlit by
their own current; sizes that suit a hand; faces in the shared typeface and icon set. Every control is a part with
real contacts or sensors wired to what it commands. The person works them with their hands in place (plan, 12.3).

### `push_button`: push button

- **Covers:** momentary and latching push buttons: panel buttons (16, 22 and 30 mm, IEC 60947-5-1), vehicle soft-touch
  buttons and button strips, illuminated buttons, emergency stops (red mushroom, ISO 13850), membrane keypads and
  bus keypads.
- **Parameters:** size; shape (round, square, rectangular); action (momentary, latching, emergency latch with twist
  release); legend (icon from the shared set); illumination colour; contact block (NO, NC, count) or bus output;
  array layout (keypads).
- **Stretch and snap:** sizes snap to the panel cut-out series; vehicle buttons stretch freely within hand-sized limits
  (at least 9 mm wide); keypads grow by rows and columns at a real pitch.
- **Presets (16):** 22 mm green and red, emergency stop 40 mm, start button, hazard button, steering wheel button
  cluster, 6-key bus keypad, membrane panel.
- **Options:** protective cover (flip guard); key reset.
- **Interfaces:** `M-BOLT` panel nut or clip; `E-CONN` or `E-TERM`; `D-CAN` or `D-LIN` for bus keypads.
- **Simulation:** contacts with bounce and resistance; legends lit by their own current; worn contacts fail
  intermittently.
- **Look:** real travel and press depth, backlit icons, the press driven by the person's finger.
- **Use:** pressed with a finger.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `toggle_switch`: toggle, rocker and slide switch

- **Covers:** rocker switches (rectangular modules about 21 × 37 mm and others), toggle switches (aviation style, with
  guard), slide switches, window switches, two- and three-position, momentary and maintained.
- **Parameters:** type; positions and action per position; legend; illumination; contact rating; guard.
- **Stretch and snap:** sizes snap to cut-out series; legend free.
- **Presets (12):** rocker on-off lit, rocker momentary, aviation toggle with guard, window switch, three-position
  rocker.
- **Options:** lockout; bus output.
- **Interfaces:** panel clip; `E-CONN` or `E-BLADE`.
- **Simulation:** contacts per position; over-current welds or burns contacts.
- **Look:** rocker icons in the shared set, toggle bat and guard.
- **Use:** flicked by the person's finger.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `rotary_control`: knob, rotary switch and key switch

- **Covers:** rotary selectors with detents, potentiometer and encoder knobs, ignition and key switches (off,
  accessory, on, start), cam switches, trim wheels, climate knobs.
- **Parameters:** positions or continuous; detent count; diameter and grip; legend and pointer; electrical element
  (switch wafer, potentiometer, encoder, bus); key code (key switches).
- **Stretch and snap:** diameter stretches freely within hand-sized limits (15 to 60 mm); detent counts whole.
- **Presets (12):** ignition key switch with spring-return start, climate knob, encoder knob, 4-position selector,
  trim wheel, cam switch.
- **Options:** push function; illuminated ring.
- **Interfaces:** panel nut; `E-CONN`; bus.
- **Simulation:** position from the person's hand; key switches need the right key item.
- **Look:** knurling or rubber grip, pointer, detents felt and shown.
- **Use:** turned with a hand.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `stalk`: column stalk

- **Covers:** steering column stalks for indicators, lights, wipers and washers, cruise control, retarder and gear
  selection; paddle shifters.
- **Parameters:** functions and positions (push, pull, rotate rings, up and down detents with self-cancelling);
  length; legends.
- **Stretch and snap:** length and angle stretch freely within a hand's reach of the wheel rim.
- **Presets (6):** indicator and lights stalk, wiper stalk, column gear selector, retarder stalk, paddle pair.
- **Options:** bus output (LIN).
- **Interfaces:** to `steering_column` mount; `E-CONN` or `D-LIN`.
- **Simulation:** switch positions; indicator self-cancel from the column's rotation.
- **Look:** moulded stalk with ring legends.
- **Use:** moved by the driver's fingers without leaving the wheel.
- **Vehicles:** PU, SUV, SC, CR, TR.
- **Phase:** 2 A.

### `lever`: hand lever

- **Covers:** gear selectors (P R N D gates, manual shift levers), handbrake levers (with ratchet and cable), throttle
  and mixture quadrants, hydraulic valve levers, outrigger control levers, flap levers, transfer case levers.
- **Parameters:** type; travel and gate pattern; detents; knob; output (cable, rod, sensor, bus); ratchet.
- **Stretch and snap:** lever length and travel stretch freely within reach; gate patterns are drawn.
- **Presets (10):** automatic selector, six-speed shift lever, handbrake lever, aircraft throttle quadrant, crane
  outrigger lever bank, flap lever.
- **Options:** gaiter; illuminated gate.
- **Interfaces:** `M-PIN` pivot; `control_cable` or `linkage_rod`; `E-CONN`.
- **Simulation:** a body on a pivot with friction and detents; force fed back from what it moves (a stiff valve, a
  cable's tension).
- **Look:** knob with pattern in our icon set, gaiter.
- **Use:** moved by the person's hand.
- **Vehicles:** PU, SUV, SC, LA, CR, EX, BT, TR, FT, BH, TH.
- **Phase:** 2 A.

### `pedal`: pedal

- **Covers:** pedal boxes for accelerators (electronic with dual-track sensors, or cable), brakes (with push rod to a
  booster or master cylinder) and clutches; floor-hinged and suspended; aircraft rudder pedals with toe brakes;
  helicopter anti-torque pedals; machine travel pedals; foot switches.
- **Parameters:** type; pivot (floor or suspended); pad size; travel; ratio; return spring; output (sensor, push rod,
  cable, linkage); adjustment.
- **Stretch and snap:** pad, arm and travel stretch freely within the foot's reach; sensors snap to their family.
- **Presets (10):** electronic accelerator, brake pedal with push rod, clutch pedal, rudder pedal pair with toe
  brakes, helicopter pedals, excavator travel pedal, foot switch.
- **Options:** adjustable box; organ-type.
- **Interfaces:** `M-PIN`; push rod to `brake_booster` or `master_cylinder`; `E-CONN`; `linkage_rod`.
- **Simulation:** a body with spring and friction; force felt from what it pushes; travel limited by real stops.
- **Look:** rubber-padded pads, steel arms.
- **Use:** pressed by the person's foot.
- **Vehicles:** PU, SUV, SC, HE, LA, CR, EX, TR, FT, BH.
- **Phase:** 2 A.

### `steering_wheel`: steering wheel and yoke

- **Covers:** steering wheels (350 to 520 mm, two to four spokes, flat-bottom options, with airbag module and button
  clusters), truck and bus wheels, aircraft control yokes, boat helms.
- **Parameters:** diameter; rim section; spoke layout; hub (spline to `M-SPLINE`); materials (leather, PU, wood);
  airbag; buttons; heating.
- **Stretch and snap:** diameter and spoke angles stretch freely; rim section within grip limits; the hand-made hero
  grip detail (plan, 6.3) wraps at real scale.
- **Presets (8):** pickup 380 mm three-spoke, SUV, sports flat-bottom, truck 450 mm, aircraft yoke, boat helm.
- **Options:** horn pad; clock spring (`connector` through the column).
- **Interfaces:** `M-SPLINE` hub; `E-CONN` through a clock spring.
- **Simulation:** inertia; the driver's hands; the aligning torque from the tyres felt back through the column.
- **Look:** stitching, hand-sized grip, buttons in the shared set.
- **Use:** held by both hands in the cab view.
- **Vehicles:** PU, SUV, SC, CR, LA (yoke), BT (helm), FT, BH, WL, AD, TH.
- **Phase:** 2 A.

### `control_stick`: joystick and control stick

- **Covers:** electro-hydraulic proportional joysticks with buttons and rollers, hydraulic pilot joysticks (pilot
  pressure 0 to 25 bar), helicopter cyclic sticks and collective levers with twist-grip throttles, aircraft control
  sticks, train master controllers.
- **Parameters:** type; axes and travel; spring centring or friction hold; buttons and rollers on the grip; output
  (sensors, pilot valves, linkages); grip shape.
- **Stretch and snap:** travel and lever length stretch within reach; grip is the hand-made hero mesh.
- **Presets (8):** excavator pilot joystick pair, electronic crane joystick, helicopter cyclic, helicopter collective
  with twist grip, aircraft stick, master controller.
- **Options:** friction lock (collective); trim buttons.
- **Interfaces:** `M-PIN` base; `linkage_rod` (helicopter); `F-PORT` (pilot); `E-CONN` and bus.
- **Simulation:** a body with springs, friction and stops; forces from what it moves (pilot valve springs, rotor
  feedback through linkages).
- **Look:** sculpted grips with buttons in the shared set, rubber boots.
- **Use:** moved by the person's hand.
- **Vehicles:** HE, LA, CR, EX, TR, FT, BH, WL, DZ, TH.
- **Phase:** 5 A.

### `gauge_analogue`: analogue gauge

- **Covers:** round gauges (52, 60, 80, 100 mm and aviation 3 1/8 in), panel meters (48, 72, 96 mm), mechanical gauges
  (Bourdon tube pressure gauges per EN 837-1, capillary thermometers, mechanical tachometers), stepper-motor cluster
  gauges, aircraft instruments (airspeed, altimeter, vertical speed, attitude, turn coordinator, heading).
- **Parameters:** diameter or panel size; drive (stepper from a controller, moving-coil from its sensor's current,
  mechanical from a capillary, Bourdon tube or air pressure, gyroscopic for attitude); scale and range; face design in
  the shared typeface; bezel; illumination.
- **Stretch and snap:** diameters snap to the standard cut-outs; scales and ranges are free.
- **Presets (24):** speedometer, tachometer, fuel, coolant temperature, oil pressure, voltmeter, air pressure duplex,
  hydraulic pressure 0 to 400 bar, airspeed, altimeter, vertical speed, attitude, turn coordinator, compass, hour
  meter.
- **Options:** warning lamp in the face; peak needle.
- **Interfaces:** panel cut-out; `E-CONN` (electric); `F-PORT` (pressure); `F-SPIGOT` (pitot-static).
- **Simulation:** reads its own sensor or pressure (plan, 15.2 point 7): needle lag and damping, the gyroscope's spin
  up and topple, the altimeter's setting, vibration flutter; a dead lamp means a dark face at night.
- **Look:** crisp faces in the shared typeface, glass reflections, needles drawn at the simulated value.
- **Use:** read by the person; the altimeter set by its knob.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `screen`: screen

- **Covers:** displays driven by in-game computers (plan, 6.4): instrument cluster screens, centre screens, machine
  monitors, generator controller screens, aircraft displays, small segment displays; 1.5 to 17 in, with and without
  touch.
- **Parameters:** diagonal and aspect; resolution; brightness (cd/m²); touch (capacitive, resistive, none); bezel and
  buttons; bus interface (video over `D-ETH` or a controller's local link).
- **Stretch and snap:** diagonal stretches freely in 0.1 in steps; resolution follows pixel pitch; bezels keep their
  real width.
- **Presets (12):** 12.3 in cluster, 8 in centre, 10.1 in touch, 7 in machine monitor, 4.3 in genset controller screen,
  3.5 in segment display, 5 in aircraft display.
- **Options:** anti-glare; sunlight-readable; heater for cold.
- **Interfaces:** `M-BOLT` panel or bracket; `E-CONN` power; video and touch over its bus.
- **Simulation:** shows only what its computer draws; brightness limited by its spec (washed out in direct sun); power
  draw; slow to warm in deep cold; touches arrive at its computer as inputs.
- **Look:** glass with real reflections, pixels at their density close up, bezel buttons.
- **Use:** read and touched by the person.
- **Vehicles:** PU, SUV, SC, HE, LA, CR, EX, G20, G250, G1M, TR, BT, FT, BH, WL, DZ, AD, TH, CP.
- **Phase:** 2 A.

### `indicator_lamp`: tell-tale and pilot light

- **Covers:** tell-tales with ISO 2575 symbols (drawn in our icon set) in clusters and panels, LED pilot lights (8 to
  22 mm), warning buzzers paired with them, illuminated legends.
- **Parameters:** symbol; colour (red, amber, green, blue, white per ISO 2575 meaning); size; drive (current from a
  wire or a controller output).
- **Stretch and snap:** sizes snap to cut-outs; arrays repeat at pitch.
- **Presets (30):** charge, oil pressure, coolant temperature, glow plug, brake, ABS, high beam, indicators, fuel,
  engine check, door open, seat belt, 22 mm pilot lights in five colours.
- **Options:** buzzer.
- **Interfaces:** panel; `E-CONN`.
- **Simulation:** lit only by the current reaching it; a bulb check at key-on is the controller's program, not the
  lamp's.
- **Look:** symbol crisp in the shared icon set, colour by meaning.
- **Use:** read by the person.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.
