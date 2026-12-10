# Wheels, tyres, hubs and brakes

A wheel is a tyre on a rim on a hub (17.6a: a tyre with real shape and width meets the ground). A wheel brakes only
through placed brake parts fed by placed lines from a placed master cylinder or air system. Brake pipes and hoses are
the `tube` and `hose` families (`fluids.md`) in their brake classes.

### `tyre`: tyre

- **Covers:** pneumatic tyres for every vehicle class: passenger (ISO 4000-1, ETRTO), light truck, truck and bus
  (ISO 4209), earthmover and crane (OTR, for example 14.00R25 and 16.00R25), agricultural, aircraft (bias and radial,
  ply-rated), kart and trailer; rim diameters 8 to 57 in; section widths 125 to 445 mm (passenger and truck),
  larger in OTR.
- **Parameters:** section width; aspect ratio; rim diameter; construction (radial, bias, with or without tube);
  load index and speed symbol (ISO 4000 and ISO 4209 tables); ply rating (aircraft and OTR); tread pattern (road, all
  terrain, mud, winter, rib, traction, lug, slick, aircraft rib); tread depth; compound (summer, winter, all-season,
  OTR cut-resistant); inflation pressure.
- **Stretch and snap:** width, aspect and rim snap to the standard size series (tyres are made only in them); the free
  values are pressure and tread wear. The tread pattern is a hand-made hero element (plan, 6.3), wrapped at the
  tyre's real circumference so blocks never stretch.
- **Presets (120):** LT275/65R18 (pickup), 255/55R19 (SUV), 245/35R20 and 305/30R21 (sports car), 445/95R25 (crane),
  385/65R22.5 (truck), 650/65R38 and 540/65R28 (tractor), 23.5R25 (wheel loader and dump truck), 480/80R26 (backhoe
  loader), 6.00-6 (light aircraft), 185R14C (trailer).
- **Options:** run-flat; studs (winter); sipes; valve type; TPMS sensor (with `sensor_pressure`); liquid ballast
  (water with antifreeze, about three-quarters full, for tractors).
- **Interfaces:** bead seat on `wheel_rim` (rim contour must match: 15° drop centre for tubeless truck tyres, 5° for
  passenger); valve through the rim.
- **Simulation:** brush-type tyre on the ground model: slip, load, pressure from the gas law (warming and cooling),
  camber, temperature and wear; rolling resistance; puncture and slow leaks; sidewall cuts from sharp objects;
  bead unseating at very low pressure; standing waves at sustained over-speed.
- **Look:** sidewall lettering in our typeface (size, load index, our fictional maker), tread blocks and sipes, wear
  bars at 1.6 mm, mud and snow packing in grooves.
- **Use:** pressure checked with a gauge; inflated at a compressor; changed with a jack and a wrench (`tools.md`).
- **Vehicles:** PU, SUV, SC, CR, LA, TL, G250 (site trailer), FT, FI, BH, WL, AD, TH, CP, MK, W (traffic).
- **Phase:** 2 A.

### `wheel_rim`: wheel

- **Covers:** pressed steel disc wheels, cast and forged aluminium wheels (spoke designs generated from parameters),
  truck and bus disc wheels (17.5 to 22.5 in), multi-piece earthmover rims, aircraft split wheels, trailer wheels.
- **Parameters:** rim diameter and width (ETRTO rim contour, for example 7.5J × 17); offset (ET); attachment pattern
  (`M-HUB`); spoke design (count, profile, curvature, window shape) for alloy wheels; construction; finish.
- **Stretch and snap:** diameter, width and pattern snap to the ETRTO and ISO 4107 series; spoke designs stretch freely
  within cast or forged limits (minimum wall 3.5 mm cast); offset stretches in 1 mm steps.
- **Presets (40):** 8J × 18 6 × 139.7 (pickup), 8.5J × 19 5 × 114.3 (SUV), 9J × 20 and 11J × 21 (sports car),
  25-11.25/2.0 multi-piece (crane), aircraft split 5.00-5, trailer 5.5J × 14.
- **Options:** centre caps; wheel weights placed to balance; bead locks.
- **Interfaces:** `M-HUB` to `wheel_hub`; bead seats to `tyre`.
- **Simulation:** rigid body with real mass and inertia (rotating inertia matters for acceleration); fatigue cracking
  near spokes and stud holes; bends on kerbs (out of true wobble); imbalance felt as vibration.
- **Look:** spoke shading, machined faces, wheel nuts visible, brake dust collecting.
- **Use:** removed by undoing its nuts in a star order.
- **Vehicles:** PU, SUV, SC, CR, LA, TL, G250 (trailer), FT, FI, WL, AD.
- **Phase:** 2 A.

### `wheel_hub`: hub and wheel bearing

- **Covers:** wheel hubs for driven and undriven wheels: unit bearings (generations 1, 2 and 3), tapered roller
  pairs with adjustable nuts (trucks, trailers), full-floating hubs for live axles, aircraft wheel axles.
- **Parameters:** type; bearing (from `bearing_rolling`); drive (spline for a half shaft, flange for a full-floating
  axle shaft, none); attachment pattern (`M-HUB`); tone ring tooth count (for wheel speed); locking hub option.
- **Stretch and snap:** sized by axle load class; spline and pattern snap to their standards.
- **Presets (10):** car gen-3 unit, pickup front driven with locking hub, pickup rear full-floating, truck steer hub,
  trailer hub with tapered pair.
- **Options:** manual or automatic locking hubs (part-time 4×4); hub reduction (with `gearbox_planetary`).
- **Interfaces:** `M-BEARING` to `knuckle` or `axle_beam`; `M-SPLINE` to `shaft`; `M-HUB` to the wheel and brake disc
  or drum.
- **Simulation:** revolute joint with bearing friction and play; bearings wear and overheat when under-greased;
  locking hubs couple or free the half shaft.
- **Look:** hub cap, studs, grease cap, tone ring teeth.
- **Use:** bearings adjusted and greased (trailers), play checked by rocking the wheel.
- **Vehicles:** PU, SUV, SC, CR, LA, TL, FT, FI, CP, MK.
- **Phase:** 2 A.

### `brake_disc`: brake disc

- **Covers:** solid and ventilated discs 220 to 434 mm (cars to heavy trucks), cross-drilled and slotted, two-piece
  floating, drum-in-hat for parking brakes, carbon-ceramic (sports option).
- **Parameters:** outside diameter; thickness (solid 9 to 14 mm, vented 20 to 45 mm); vane pattern; hat height and
  mounting pattern; material (grey iron EN-GJL-250 high-carbon, carbon-ceramic); drum-in-hat diameter.
- **Stretch and snap:** diameter and thickness stretch in 1 mm steps; vanes repeat at their count; minimum thickness is
  cast on the hat.
- **Presets (14):** 330 × 32 vented (pickup front), 336 × 22 with drum-in-hat (pickup rear), 380 × 34 two-piece (sports
  car), 434 × 45 truck air disc.
- **Options:** slots and drilling; coated hat.
- **Interfaces:** `M-HUB` between hub and wheel.
- **Simulation:** thermal mass and convection by vane flow; fade at temperature with the pad; thermal cracking and
  warping (judder) after abuse; wear with each stop; rust film when wet and parked.
- **Look:** machined friction faces with wear lip, heat colours (blue tint), glowing at high temperature in the
  renderer from its own temperature.
- **Use:** measured for thickness; replaced with pads.
- **Vehicles:** PU, SUV, SC, CR, LA (small discs), TL, HE (rotor brake).
- **Phase:** 2 A.

### `brake_caliper`: brake caliper and pads

- **Covers:** floating (sliding pin) calipers with 1 or 2 pistons, fixed calipers with 2 to 8 opposed pistons, truck
  air disc calipers (actuated by a chamber), aircraft calipers, electric parking brake calipers (motor-on-caliper).
- **Parameters:** type; piston count and diameters (30 to 76 mm); pad area and thickness (friction material 10 to
  22 mm); mounting (radial or axial, bolt spacing); disc size it fits; EPB motor option; pad wear sensor.
- **Stretch and snap:** sized to the disc diameter and thickness it straddles; piston diameters snap to their series.
- **Presets (10):** single-piston floating (pickup rear), twin-piston floating (pickup front), 6-piston fixed (sports
  car), truck air disc, EPB rear caliper, aircraft single-disc caliper.
- **Options:**
  - EPB motor; anti-rattle springs; colour;
  - **service insert, the pads** (chosen here, swapped on foot): compound, organic (quiet, gentle on the disc, fades
    early), ceramic (low dust and noise, steady friction to about 500 °C), semi-metallic (strong bite and heat
    tolerance for towing, more noise and disc wear), sintered (racing and truck air discs), or carbon-ceramic matched
    pads; each with its friction coefficient and fade curve (edge code per SAE J866), cold bite, wear rate for pad and
    disc, noise and dust.
- **Interfaces:** `M-BOLT` to `knuckle` or axle flange; `F-BRAKE` port; `E-CONN` (wear sensor, EPB).
- **Simulation:** clamping force from line pressure × piston area; pad friction coefficient falling with temperature
  (fade), wet and glazed pads bite less; brake fluid in the caliper boils (vapour lock, 17.6a); pistons seize with
  corrosion; pads wear to their backing plate and score the disc.
- **Look:** cast body with bleed nipple, pad backing visible through the window, our lettering on the body.
- **Use:** pads changed; bled with a spanner and a hose.
- **Vehicles:** PU, SUV, SC, CR, LA, TL, AD.
- **Phase:** 2 A.

### `brake_drum`: drum brake

- **Covers:** drum brakes: leading-trailing and duo-servo hydraulic drums for cars and light trucks (200 to 300 mm),
  S-cam air drums for trucks and trailers (about 410 × 180 mm), wedge brakes, drum-in-hat parking shoes, and electric
  trailer drums (180 to 305 mm), in which a magnet dragged by the turning drum works the shoe lever.
- **Parameters:** drum diameter and width; shoe arrangement; actuation (wheel cylinder, S-cam with slack adjuster,
  cable, electric magnet, hydraulic trailer cylinder); adjuster (manual star wheel, automatic); details (optional):
  brake factor, magnet current.
- **Stretch and snap:** diameter and width snap to common sizes (drums are made in them); linings follow.
- **Presets (10):** 295 × 55 light truck, drum-in-hat 190 mm, 410 × 180 S-cam, trailer overrun drum 200 × 50,
  electric trailer drum 254 × 57, electric trailer drum 305 × 51.
- **Options:**
  - automatic adjuster; reverse release (overrun trailers);
  - **service insert, the shoes or linings** (chosen here, swapped on foot): organic (smooth, fades as the drum
    heats), semi-metallic or low-steel (holds friction hotter, wears the drum faster), and heavy-duty truck linings by
    their friction class (SAE J866 edge codes); each with its friction, fade and wear.
- **Interfaces:** backplate `M-BOLT` to axle flange; drum `M-HUB`; `F-BRAKE`, a cam shaft spline, or `E-CONN` for a
  magnet.
- **Simulation:** self-servo action (duo-servo is strong but sensitive to friction changes), fade as the drum expands,
  shoe wear, adjuster drift (longer pedal), water in the drum.
- **Look:** drum fins, backplate with adjuster hole and springs visible in cutaway.
- **Use:** adjusted; shoes changed.
- **Vehicles:** PU (parking), CR (S-cam option), TL, FI, CP, MK.
- **Phase:** 2 A.

### `brake_multidisc`: multi-disc brake

- **Covers:** wet multi-disc brakes in axles and planetary drives (spring-applied hydraulically released parking
  brakes in swing and travel motors, crane axle brakes), aircraft multi-disc steel and carbon stacks.
- **Parameters:** disc count; friction diameter; actuation (hydraulic apply, spring apply hydraulic release, air);
  cooling (oil bath, forced).
- **Stretch and snap:** disc count and diameter stretch within the housing they fit; plate thickness stays real.
- **Presets (4):** swing brake, travel motor brake, axle wet brake, aircraft carbon stack.
- **Options:** release port; wear indicator pin.
- **Interfaces:** splines to shaft and housing; `F-PORT` release port.
- **Simulation:** torque from pressure or spring force × friction × surfaces; oil drag when open; heat into the oil.
- **Look:** plate stack in cutaway, splines.
- **Use:** wear checked by indicator; released by pressure.
- **Vehicles:** EX, CR, LA (larger aircraft), FT, BH, WL, DZ, AD, TH.
- **Phase:** 5 B.

### `master_cylinder`: master cylinder

- **Covers:** tandem brake master cylinders (bores 19.05 to 28.6 mm) with reservoirs, single clutch master cylinders,
  slave cylinders for hydraulic clutches.
- **Parameters:** bore; stroke; circuit split (front/rear or diagonal); reservoir size and level switch; mounting
  (to booster or bulkhead).
- **Stretch and snap:** bore and stroke snap to their series; the reservoir shape is free (fitted to space).
- **Presets (6):** 25.4 mm tandem (pickup), 23.8 mm tandem (SUV), 19.05 mm clutch master, clutch slave 20.6 mm.
- **Options:** remote reservoir; level switch.
- **Interfaces:** `M-BOLT` to booster; push rod `M-PIN`; `F-BRAKE` outlets; `F-SPIGOT` reservoir hoses; `E-CONN`.
- **Simulation:** pressure from push rod force over bore area; two circuits isolate on a leak (pedal travels further
  to the remaining circuit); fluid absorbs water over time and its boiling point falls (DOT 4 dry 230 °C, wet
  155 °C).
- **Look:** translucent reservoir with MIN/MAX in our typeface, cast body.
- **Use:** fluid topped up; system bled.
- **Vehicles:** PU, SUV, SC, LA (individual toe-brake masters), TL (overrun master).
- **Phase:** 2 A.

### `brake_booster`: brake booster

- **Covers:** vacuum boosters (single 7 to 11 in, tandem 8 + 9 in), electric boosters (motor and ball screw),
  hydraulic boosters (fed by the steering pump), air-over-hydraulic actuators for medium trucks.
- **Parameters:** type; diameter (vacuum); boost ratio; vacuum or hydraulic or electric supply.
- **Stretch and snap:** vacuum diameters snap to inch sizes; ratio stretches within the type's range.
- **Presets (5):** 11 in vacuum single, 8 + 9 in vacuum tandem, electromechanical booster (Pickup, SUV),
  air-over-hydraulic.
- **Options:** vacuum check valve; brake assist.
- **Interfaces:** `M-BOLT` to bulkhead; push rod; `F-SPIGOT` vacuum hose; or `E-CONN`; or `F-AIR`.
- **Simulation:** assist from the vacuum or air pressure difference across its diaphragm; runs out after a few pedal
  presses with the engine off; electric booster draws current and stores no reserve.
- **Look:** black pressed can, check valve, mounting studs through bulkhead.
- **Use:** tested by pumping the pedal with the engine off.
- **Vehicles:** PU, SUV, SC.
- **Phase:** 2 A.

### `abs_modulator`: anti-lock and stability unit

- **Covers:** hydraulic modulators for ABS and stability control: valve block with inlet and outlet valves per
  channel, return pump, accumulator, its own controller; 3 or 4 channels.
- **Parameters:** channel count; pump rating; integrated or separate controller.
- **Stretch and snap:** sized by channel count; ports snap to `F-BRAKE`.
- **Presets (3):** 4-channel with stability control, 3-channel, trailer ABS (air type in `air_brake_valve`).
- **Options:** integrated yaw sensor.
- **Interfaces:** `F-BRAKE` ports; `E-CONN` with `D-CAN`.
- **Simulation:** valves hold, dump and reapply each wheel's pressure only as its controller program commands, from
  wheel-speed sensors that see tone-ring teeth (17.6a); pump draws current; no power, no ABS.
- **Look:** aluminium block with brake lines and a black connector.
- **Use:** program in a placed controller; diagnosed over the bus.
- **Vehicles:** PU, SUV, SC, CR.
- **Phase:** 2 A.
