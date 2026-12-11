# The parts catalogue

The complete specification of Kinetic's parts: every family, what it covers, how it stretches, what it connects to,
how it is simulated and how it looks. It carries out the plan's sections 6.1 (the catalogue), 14 (no magic, moving
parts and flows), 15 (the parts standard), 16 (the body designer), 17.6a (what the first game missed) and 18 (a huge
catalogue, shaped in the game, modular first).

The catalogue is **369 families** in 33 category files, **178** of them in Phase 2 and all of them by release, with
**4,090 presets**. Every planned vehicle and machine is built from them with no special part (`coverage.md`,
`coverage-heavy.md`, `coverage-machines.md`), and the first game's 1,250 parts are mapped onto them
(`old-game-audit.md`).

Electrical circuits, hydraulics, pneumatics, generating sets, cranes, excavators, construction machines, tractors and
PTOs are the game's heart (the owner, 2026-12-11; plan, section 23), and hobbyists and makers come first (plan,
section 24). Those areas therefore have the deepest families. A workshop's wiring, an off-grid solar set, a log
splitter, a compressor and its air lines, and a trailer's brakes and lights can all be built from shop-bought
component classes. Every family starts from plain-name presets, and datasheet entry is an optional detail (see "Two
layers").

## Contents

| File | What it holds |
| --- | --- |
| `README.md` | This overview: modularity, stretching, terms, shared systems, totals, sub-assemblies, validation, mods |
| `connections.md` | The connection standard: mechanical, electrical, fluid, signal and data, rope and chain; mating, refusal and adapters |
| 33 category files | The families, one block each (listed under "Categories") |
| `coverage.md`, `coverage-heavy.md` | The thirteen original planned vehicles as trees of sub-assemblies and modules, with swap checks |
| `coverage-machines.md` | The farm tractor and its six implements, five construction machines, the towed compressor, and the five maker projects |
| `old-game-audit.md` | The first game's parts: fixed groups, monoliths, fakes and duplicates, and what replaces each |

## Modularity

Modularity is the main focus of the catalogue (plan, 18.1a). Everything is built from modules joined through standard
interfaces, from a single part to a whole vehicle.

### The granularity rule

**A part is its own module wherever the real thing is a separately replaceable unit that a mechanic would unbolt and
swap.** What lives inside such a unit is simulated inside its family and never placed by hand.

| Separate modules (placed, wired, plumbed) | Internals (simulated inside the family) |
| --- | --- |
| Engine core: block, heads, crank, cams, pistons as one `engine_piston` | Pistons, rods, valves, oil pump, the crank's balance |
| Its starter, alternator, turbocharger, injection pump, injectors, ignition, manifolds, flywheel, water pump, thermostat, filters, fan | The turbo's bearings, the alternator's diodes, the pump's impeller |
| Gearbox, torque converter, clutch, clutch and gear-shift actuators, transfer case, each shaft, each joint | A gearbox's gears, synchros, range and splitter cylinders and clutch packs; a converter's stator |
| Tyre, rim, hub, disc, caliper, drum, master cylinder, booster | Seals, bearings in a hub unit (pads and shoes are service inserts, see below) |
| Pump, valve section, cylinder, motor, reservoir, filter, accumulator | Vanes, pistons, spools, springs |
| Boom section, sheave, winch drum, rope, hook | Slide pads, sheave bearings |
| Window, door, hinge, latch, regulator, seat, mirror, lamp | The glass plies, the latch's pawls, the lamp's LEDs |
| Controller, sensor, screen, switch, relay, fuse | Circuit boards, contacts |

The rule is applied by the real world, not by convenience. A front hub bearing on a car is a unit bearing that is
swapped whole, so it is inside `wheel_hub`; on a truck the bearings are pressed in and adjusted, so they are options of
the hub with their own wear. Where real practice varies, the family follows the most common practice and says so.

### Service inserts

Some wearing items are neither modules nor invisible internals: brake pads, shoes and blocks, clutch discs, filter
elements, belts, spark plugs and glow plugs, bulbs, wiper blades, pantograph contact strips, cutting edges and bucket
teeth. Their parent family generates them as **service inserts**: items with their own wear, a part number, a price and
a place in the inventory, swapped by the person on foot without opening the parent's internals.

**They are also chosen in the builder** (owner, 2026-12-11). An insert is never placed loose; it sits in its parent's
socket, and the parent's part card lists it under **Options** with its real specification to choose from, each with
its real effect on behaviour and wear. The vehicle leaves the builder with the inserts chosen there; on foot, the person
can fit any other insert the parent accepts, or the wrong one, with its consequences.

| Parent | Insert | What the player chooses, and what it changes |
| --- | --- | --- |
| `brake_caliper`, `brake_drum` | Pads, shoes, linings | Compound (organic, ceramic, semi-metallic, sintered): friction and fade curve (SAE J866 edge code), cold bite, pad and disc wear, noise, dust |
| `brake_rigging` | Rail brake blocks, disc pads | Cast iron or composite K- or LL-blocks (UIC 541-4): friction against speed, tread roughness and noise, wheel heating |
| `clutch_friction` | Driven plate | Facing (organic, ceramic-metallic, aramid): torque capacity, take-up, heat tolerance, flywheel wear |
| `filter`, `air_filter` | Element | Grade (μm and β ratio, ISO 16889; ISO 5011 for air), media, capacity: downstream cleanliness and wear, restriction, change interval |
| `belt_drive` | Belt | Type (EPDM ribbed, chloroprene, aramid cord, stretch-fit; wrapped or cogged V): slip, squeal, heat, life |
| `ignition` | Spark plugs | Heat range, electrode (copper-nickel, platinum, iridium), gap: fouling or pre-ignition, firing voltage, life |
| `starting_aid` | Glow plugs | Metal or ceramic, rated voltage: time to temperature, cold-start limit, life, burn-out on a mismatched control |
| `lamp` (from `emitter`) | Bulbs | Category, long-life or high-output version, colour temperature: light output, life, current |
| `wiper_system` | Blades | Frame, flat or hybrid; rubber; winter boot: wipe quality, chatter, icing, life |
| `pantograph` | Contact strips | Plain or metallised carbon (EN 50405): strip wear, arcing, contact wire wear |
| `bucket`, `blade` (from `ground_engaging_tool`) | Teeth, cutting edges | Profile and hardness: penetration force, wear life, breakage |
| `plough_body`, `tine`, `disc_tool` | Shares, points, shins, wear strips, sweeps | Plain or hard-faced: draft, penetration, wear life, stone damage |
| `cutterbar_rotary`, `crop_rotor`, `crop_pickup`, `rotary_harrow_beam` | Knives, tines | Twist angle, hardness, carbide tip: cut quality, crop loss, power, wear |
| `spray_nozzle` | Tips | Size and colour (ISO 10625), material: flow, droplet size, wear (a worn tip passes more liquid) |
| `torque_limiter` | Shear bolts | Grade and size: the release torque (the wrong bolt protects nothing) |
| `air_treatment`, `air_separator` | Filter and separator elements | Grade: air quality class (ISO 8573-1), oil carry-over, pressure drop |
| `air_tool_percussive`, `hydraulic_hand_tool` | Steels | Moil point, chisel, spade, asphalt cutter: penetration, wear, breakage |

Most inserts are defined inside their parent's block. Two ranges are wide enough to have a block of their own that
serves as the insert's catalogue, `emitter` for bulbs and `ground_engaging_tool` for teeth and edges; they are still
chosen on the parent's card and generated in its sockets. Fuses (`fuse`) are their own modules plugged into a
holder's socket in the same way, and are carried and swapped as spares like inserts.

### Generated details

Fine details that are not separately replaceable units are generated by the parts that need them, never placed by
hand: bolts, nuts and washers at each bolted interface (sized to `connections.md`), clips and P-clamps at real spacing
along cables and hoses, grommets where they pass a panel, hose clamps, cable ties, brackets that hold a cable or pipe
run, safety wire, grease nipples, weld beads, labels. The player can see and inspect them; a missing or loose one is
a fault state of its parent interface, not a part to find.

### Interface families

Modules are interchangeable because their interfaces are standard (plan, 15.2 point 5; `connections.md`). The main
interface families, each a real standard, are these.

| Interface | Standard and form | Joins |
| --- | --- | --- |
| Bell housing and flywheel | SAE J617 housings (SAE 00 to 6), SAE J620 flexible discs; car bell housings as bolt circles with dowels | Engines to gearboxes, converters, generators, pumps |
| Drive pads and pump mounts | SAE J744 two- and four-bolt flanges, splined shafts (ISO 4156, SAE J498) | Hydraulic pumps and motors to PTOs, gearboxes and engines |
| Electric motor frames | IEC 60072 frame sizes and flanges (B3, B5, B14) | Motors to gear units, pumps, fans |
| Shaft ends | Splines (ISO 4156, DIN 5480), keys (DIN 6885-1, ISO 773), flanges (DIN and SAE yoke patterns) | Shafts, joints, couplings, gearboxes |
| Wheel fixing | Bolt circle and stud count (ISO 4107), centre bore, nut seat | Rims to hubs |
| Pins and couplers | Pin diameter, centres and ear width for each machine class; quick-coupler wedge patterns | Buckets, hammers, grapples to excavators; booms to bases |
| Hydraulic ports | ISO 6149 and SAE J1926 straight threads, ISO 1179 BSPP, ISO 6162 flanges, ISO 8434 tube fittings | Every hydraulic module |
| Quick couplings | ISO 7241 and ISO 16028 hydraulic couplings, ISO 5675 agricultural couplers, ISO 6150 and claw air couplings, ISO 1728 trailer air couplings, SAE J2044 fuel connectors | Disconnectable lines |
| Three-point linkage and PTO | ISO 730 hitch categories (`M-HITCH`), ISO 8759 front hitches, ISO 500-1 PTO shaft types and speeds, ISO 5673-1 drivelines with ISO 5674 guards | Implements to tractors |
| Brake and air lines | ISO 4038 brake pipe flares, SAE J844 air tube, M16 and M22 air ports | Brake and air modules |
| Electrical terminals | Stud sizes M5 to M16 with lug sizes, battery posts (EN 50342), blade terminals (ISO 8092) | Cables to every electrical module |
| Connectors | Multi-pin connector families sized by pin and seal class, ISO 11446 and ISO 12098 trailer sockets, ISO 11783 implement and ISO 12369 cab sockets, IEC 60309 and IEC 62196 power connectors, IEC 62852 PV connectors, single-pole 400 A connectors | Harnesses, trailers, implements, mains, solar and charging |
| Data buses | CAN (ISO 11898; ISOBUS to ISO 11783 at 250 kbit/s), LIN (ISO 17987), automotive and industrial Ethernet, RS-485 | Controllers, devices and implements |
| Rope and chain | Rope diameters (EN 12385), sheave grooves, shackle and hook sizes (EN 13889, EN 1677), chain grades (EN 818) | Winches, sheaves, hooks, slings |
| Structure | Bolt patterns (ISO 261 threads, EN 1993-1-8 spacing), welds, rivets, bonded joints | Frames, brackets, panels, bodies |

The connection standard defines each code (`M-FLANGE`, `E-STUD`, `F-PORT`, `D-CAN`, `R-ROPE`...), its sizes and
ratings, and the mating rule: **compatible forms mate, ratings decide survival, and adapters are parts**. Each family's
**Interfaces** line says what it offers and what it accepts in those codes.

### The levels of assembly

1. **Part:** one family instance with its parameters (a `tyre` 275/65R18).
2. **Module:** a part that is a separately replaceable unit (nearly every part is one; generated details and service
   inserts are not).
3. **Sub-assembly:** modules joined through their interfaces into a named group (a front corner, an engine pack, a
   cab, a hook block). It is the same kind of object as a vehicle, so it can be saved, shared as a file, placed as one
   piece, opened, changed and saved again (plan, 12.2 and 15.2 point 9). Sub-assemblies nest.
4. **Vehicle or structure:** sub-assemblies and loose modules on a root (a frame, a hull, a foundation).

The builder keeps the tree: selecting a module shows its parent sub-assembly; a sub-assembly can be swapped for
another whose open interfaces match (a manual gearbox pack for an automatic pack at the same bell housing).

### Never tedious

Ready-made sub-assemblies (engine packs with starter, alternator and cooling; corners; cabs; battery boxes) get a
player going in minutes (plan, 22.5). Auto-routing draws a cable or hose between two ports along real paths, with its
clips generated. The depth is always there, opened when the player wants it.

## Modular and stretchable, never fixed sizes

The owner's words (plan, 18.2): parts in fixed sizes for each vehicle, 28 windows, 16 engines, 17 gearboxes, were the
first game's fault. In the catalogue, every family is shaped in the builder.

### What changes freely

- **Outlines:** windows, doors, hatches, panels, plates, grilles, lamp lenses, decks and gaskets are drawn as outlines
  on a surface or a plane.
- **Lengths, widths and heights:** beams, tubes, shafts, booms, tanks, cores, cables, hoses, ducts and rails.
- **Counts:** cylinders, gears, steps, fins, ribs, sheaves, cells, pins, louvre blades, lamps in a bar.
- **Ratios and sizes inside a machine:** bore, stroke, compression, gear ratios, pump displacement, motor windings,
  impeller and fan diameters, spring rates, damper valving.

### What stays real

- **Things that come in standard sizes keep them:** bolts and threads (ISO 261 pitches), rolled sections (EN 10365),
  sheet and plate gauges, tube and hose series, cable cross-sections (IEC 60228), tyre sizes (ETRTO), fuse ratings.
  Where a family stretches, its standard features repeat at their real pitch instead of scaling: a longer radiator
  gets more tubes and fins, not fatter ones; a longer door gets another hinge when its weight needs it.
- **Thicknesses stay real:** wall, glass and skin thicknesses are parameters with real values, never scaled with the
  outline.
- **Fasteners keep their size:** a larger part gets more or larger bolts by its loads, never a scaled bolt.
- **Everything physical follows the geometry:** mass, centre of mass and inertia from the geometry and materials;
  strength, stiffness, ratings and heat capacity from the drawn sections and the physics (plan, 15.2 point 1).

### Real limits

Every parameter has the range real parts have, and combinations are checked against real constraints: a V12 cannot be
2 cm long (bore at least 50 mm for its family; crank throws need their bearing width); a tip speed above Mach 0.9 is
refused for a propeller; a hose cannot bend tighter than its minimum radius; a rope cannot run over a sheave smaller
than its D/d minimum; a cylinder's rod buckles beyond its length. When a limit is reached, the builder stops the handle
at the limit and **says why** in plain words, with the number ("Mean piston speed 26 m/s at 7,000 rpm: above the 25 m/s
limit for this stroke").

### How the player does it

- **Drag handles** on lengths, widths and heights.
- **Draw outlines** on body surfaces (windows, doors, hatches, vents, lamps, panels), following the surface's curvature
  (plan, section 16).
- **Dial in values** on a part card: cylinders, bore, stroke, gear count and ratios, displacement, cell count.
- **Pick a preset** from the standard sizes, then adjust.
- **Snapping to standard sizes is offered, never forced** where reality allows free values; where a size exists only in
  a standard series (a rolled beam, a tyre), the family says so and offers the free alternative family.

Every family block has a **Stretch and snap** line that states which dimensions stretch freely and which snap.

## Two layers: plain-name presets and optional datasheet details

Fun first, depth on request (the owner, 2026-12-11; plan, section 24).

**The default layer is presets.** Every family offers three to five plain-name presets that work out of the box:
"small", "car", "truck", "workshop", "heavy duty", or "solar charge controller" and "log splitter valve" where the
thing has a name everyone knows. Each one maps onto one of the family's standard presets, with sensible values for
everything else. A player can build a working tractor, a workshop's wiring or a log splitter without seeing a single
number. Cables and hoses size themselves when they are auto-routed:

- a cable's cross-section comes from the load, length and installation method (IEC 60364-5-52), and its protective
  device's rating from the cable;
- a hose's bore comes from the flow, and its pressure class from the relief setting it sits behind.

A hand-routed cable or hose takes the size the player picks, with its real consequences.

**Datasheet entry is an optional detail.** It is for players who turn the engineering layer on. Where a family models a
shop-bought product, its **Parameters** line ends with "details (optional)": the numbers printed on a real product's
datasheet or nameplate. Typing them in makes the part behave as that product would, and the validator checks them
against the family's real limits. They are never required. A part with no details uses its preset's values, and the game
never asks for one. Products appear only as generic classes ("400 W monocrystalline panel, 41 V Voc"), never by brand or
trade name.

The datasheet fields for the maker families:

| Family | Details (optional) |
| --- | --- |
| `pv_module` | Pmax, Voc, Isc, Vmp, Imp, temperature coefficients, NOCT (IEC 61215, IEC 61730) |
| `dcdc_converter` (MPPT) | PV input voltage and current limits, charge current, battery voltages, charge profile, efficiency |
| `inverter_charger` | Continuous and surge VA, battery voltage, charge current, transfer time, AC input rating, idle draw |
| `battery_lithium`, `battery_lead_acid` | Capacity at its rate, nominal voltage, charge and discharge limits, BMS cut-offs, cycle life at a depth of discharge |
| `breaker`, `fuse` | Rated current, curve (B, C, D; gG, gPV, class T), breaking capacity, residual current and type for RCDs and RCBOs |
| `cable` | Conductor size, insulation, installation method, ambient, grouping (IEC 60364-5-52) |
| `motor_induction`, `motor_protection` | Nameplate kW, voltage, current, speed, efficiency class; trip class and setting |
| `power_pack_hydraulic`, `pump_gear` | Motor or engine rating, displacement of each stage, relief setting, tank volume |
| `cylinder_hydraulic` | Bore, rod, stroke, rated pressure, mounting |
| `valve_directional`, `valve_pressure` | Rated flow and pressure, spool type, detent and kick-out pressure, relief setting |
| `compressor_air` | Displacement or free air delivery (ISO 1217), maximum pressure, motor rating, duty cycle |
| `pressure_vessel` | Volume, maximum allowable pressure, safety valve setting |
| `air_treatment`, `coupling_air` | Filter grade, regulator range, rated flow; coupling profile and bore |
| `brake_controller_electric`, `brake_drum` | Output current, magnet current per brake, drum size, axle rating |
| `trailer_coupling` | Rated mass, nose load, overrun device rating (ECE R13) |

## Terms

- **Family:** a parametric part type with one generator, one parameter set, interfaces, behaviour components and a
  mass model (`tyre`, `engine_piston`). A family covers its real range; it is never a single size.
- **Parameter:** a value of a family with a real range (bore 50 to 270 mm).
- **Preset:** a named parameter set from a standard or a common real component (a 275/65R18 tyre). Presets are
  shortcuts, never separate parts. The plain-name presets ("small", "truck", "heavy duty") are the default layer (see
  "Two layers").
- **Details:** the optional datasheet fields of a family, entered only in the engineering layer and never required.
- **Option:** a feature added to a family instance (a heated mirror, a spiral guard on a hose).
- **Interface:** a typed connection a family offers or accepts (`connections.md`).
- **Module:** a part that is a separately replaceable unit (see "The granularity rule").
- **Sub-assembly:** a saved group of modules (see "The levels of assembly").
- **Service insert:** a wearing item generated by its parent family, chosen on the parent's card in the builder and
  swapped on foot as an inventory item (see "Service inserts").
- **Material:** an entry in the material library (see below), giving density, strength, stiffness, thermal and
  electrical properties, finish and cost.
- **Behaviour component:** a simulation model shared across families (a rigid body, a flexible member, a pump curve, an
  electrical machine, a thermal mass), parameterised by the family (plan, 15.2 point 4).
- **Variant:** a family's preset group for a different mechanism inside the same family (a vented or solid disc).
  Mechanisms that differ in kind are separate families. **Decided (owner, 2026-12-11):** the stepped gearboxes are four
  families, `gearbox_layshaft` (cars and light trucks), `gearbox_planetary_auto` (road automatics), `gearbox_compound`
  (heavy truck range and splitter boxes) and `gearbox_powershift` (machines), with `clutch_actuator` and
  `gearshift_actuator` as their actuator modules (`gearboxes.md`).

## How to read a family block

Each family is one block:

- **`id`: name** in the heading.
- **Covers:** what real components it covers, with their range in numbers and their standards.
- **Parameters:** what the player sets, with ranges.
- **Stretch and snap:** which dimensions stretch freely and which snap to standard sizes.
- **Presets (n):** the number of presets and examples.
- **Options:** features added to an instance, and the service inserts chosen for it (see "Service inserts").
- **Interfaces:** what it offers and accepts, in the codes of `connections.md`.
- **Simulation:** the models it uses (behaviour components), its failure modes, and its sources.
- **Look:** how it is drawn: real details, moving parts, wear (design language, below).
- **Use:** how the person uses or services it.
- **Vehicles:** the planned vehicles that use it (abbreviations below).
- **Phase:** the roadmap phase and priority (below).

### Abbreviations

| Code | Vehicle |
| --- | --- |
| PU | The Pickup: full-size crew cab, 3.0 L I6 turbo-diesel (205 kW, 600 N·m), 10-speed automatic, 4 × 4, tows 4.5 t |
| SUV | The SUV: seven-seat plug-in hybrid, 2.5 L I4, 8-speed, 120 kW e-axle, 18 kWh |
| SC | The sports car: front-engined grand tourer, 4.0 L twin-turbo V8 front-mid, torque tube to a rear 7-speed dual-clutch transaxle, 49:51 |
| HE | The piston helicopter: two seats, 5.2 L flat-four, belt drive, teetering rotor |
| LA | The light aircraft: four-seat high wing, 5.2 L flat-four |
| BT | The boat: 7 m centre console, 150 kW outboard |
| G20 | The small generating set (20 kVA) with its 20 kW load bank |
| G250 | The 250 kVA set with its 300 kW load bank and 400 A cable set |
| G1M | The 1 MW set (1,250 kVA, 38.8 L V12) |
| CR | The five-axle all-terrain crane (60 t, 12.8 L I6, 16-speed automated compound gearbox, 48 m boom) |
| EX | The 20 t crawler excavator (6.7 L I6) |
| TR | The train: a Co-Co diesel-electric locomotive (59.6 L V16, about 2 MW) with an electric variant, a covered hopper, a container wagon, a tank wagon and a passenger coach |
| TL | The trailer: twin-axle 3.5 t braked plant trailer with overrun brakes |
| FT | The farm tractor: about 110 kW (150 hp), 6.7 L I6, 18F/6R powershift without a converter, category 3 hitch with electronic draft and position control, rear and front PTOs, four remote spools, ISOBUS, front loader |
| FI | The farm implements: a five-furrow reversible plough, a 3.2 m disc mower, a fixed-chamber round baler, a 3.0 m power harrow, a 3,000 L 24 m trailed sprayer and a 14 t tipping trailer |
| BH | The backhoe loader: about 8.5 t, 74 kW, 4F/4R powershift with converter, 1.0 m³ 4-in-1 loader, extending dipper |
| WL | The wheel loader: about 16 t, 150 kW, 3.0 m³, 4F/3R powershift with lock-up, articulated, Z-bar |
| DZ | The bulldozer: about 20 t, 140 kW, dual-path hydrostatic drive, 5.6 m³ semi-U blade, three-shank ripper |
| AD | The articulated dump truck: 28 t payload, 6 × 6, 250 kW, 8F/4R powershift, retarder |
| TH | The telehandler: 4.0 t, 14 m, three-section boom, hydrostatic drive, four-wheel steer, load moment indicator |
| CP | The towed screw compressor: 5.0 m³/min at 7 bar, diesel, with a 25 kg breaker and a 1 in impact wrench |
| MK | The maker projects: a workshop's wiring, an off-grid solar set, a log splitter, a compressor with air lines, a trailer's brakes and lights |
| W | The world: buildings, infrastructure, places (plan, section 20) |

### Phases and priority

The phase is the roadmap phase (plan, section 10) in which the family must be done: **2** catalogue v1 and builder,
**3** the vertical slice (the Pickup, on foot), **5** breadth (the other vehicles), **6** gameplay, **7** release. The
letter is the priority inside the phase: **A** needed by the phase's exit criteria, **B** needed in the phase, **C**
wanted by release.

## Shared systems

### The connection standard

`connections.md` defines every interface code, its sizes and ratings, the mating table, refusal (incompatible forms
never mate), adapters (real parts, in the `adapter_mech`, `adapter_elec` and `fitting` families), and how the builder
and validator use them. Ratings decide what survives, never what mates: a 10 A fuse fits a 30 A circuit and blows.

### The material library

One library for every family (plan, 15.2 point 8). Each material gives density, Young's modulus, yield and ultimate
strength, fatigue limit or S-N curve, hardness, thermal conductivity, heat capacity, expansion, maximum service
temperature, electrical resistivity, friction pairs, corrosion behaviour, finishes and cost. Values come from the
material standards and public handbooks (EN 10025, EN 10149, EN 10088, EN 573 and EN 755, EN 1561 and EN 1563, EN
1706, MMPDS for aerospace alloys).

- **Steels:** structural S235 to S460 (EN 10025-2), high-strength S700 to S1100 (EN 10149-2, EN 10025-6) for booms and
  frames, wear plate 400 to 500 HBW, spring steel, case-hardening and through-hardening steels for gears and shafts,
  4130 tube, stainless 1.4301 and 1.4404 (EN 10088), electrical steel for machines.
- **Irons:** grey cast iron EN-GJL-250, ductile EN-GJS-400 and EN-GJS-500, compacted graphite for blocks.
- **Light alloys:** aluminium 6061, 6082, 6063 (extrusions), 5083 (marine), 2024-T3 (aircraft skins), 7075, cast A356
  and AlSi9Cu3; magnesium castings; titanium (aero fittings).
- **Copper alloys:** copper (conductors, busbars), brass, bronze, copper-nickel (brake pipe).
- **Polymers and elastomers:** PP, PE-HD, PA6 and PA66 (glass-filled), POM, PC, PMMA, ABS, PVC, PTFE; natural rubber,
  EPDM, NBR, silicone, FKM, polyurethane.
- **Composites and wood:** GFRP, CFRP, aramid, foam cores (PVC, PU), softwood, hardwood, plywood.
- **Glass and ceramics:** soda-lime glass (laminated and toughened), polycarbonate glazing, carbon-ceramic brake
  material, alumina insulators, porcelain.
- **Others:** concrete, lead (only where real: batteries, counterweights), friction materials, carbon brushes.
- **Finishes:** paint systems (primer, base, clear), powder coat, hot-dip galvanising, zinc-nickel plating, anodising,
  chrome, mill scale, bare metal; each with its wear and corrosion behaviour.

### The design language

Every family uses the shared generators of plan 18.4a: one style guide for bevels and fillets scaled to the part, one
fastener set, the material and finish library, one colour palette, one typeface and icon set for every legend and
screen, generated small details (bolt heads, seams, weld beads, casting marks, labels in our own style), wear driven by
the part's own wear state, and a lineup render of every family side by side. Cables, hoses and pipes are built as real
ones (real diameters, looms, clips at real spacing, bend radii, terminals and fittings); controls have real travel and
detents; lamps are lit by their own current. Each family's **Look** line applies it.

### Body designer surfaces

The body designer (plan, section 16) shapes free-flowing surfaces, and families are drawn on them: `panel_skin` (the
skins), `closure_panel` (doors, bonnets, hatches cut from the surface), `glazing` (any outline, taking the surface's
curvature), `grille_vent`, `lamp` housings, `trim_panel` (interior surfaces), `seal_profile` along drawn edges,
`plate_marking`, `fabric_cover`, and structural members (`shell_frame`, `body_member`) under them. A body is physics,
not decoration: its panels have mass, stiffness and crash behaviour from their drawn shape and material.

### Moving parts and flows

Each family's **Look** and **Simulation** lines state what moves and what flows (plan, section 14): shafts, gears at
their true ratio and tooth phase, belts, chains, clutches, fans, pumps, valve spools, cylinder rods, rotors and
pistons in cutaway; cables and hoses carry the flow view's pulses and particles from the solvers' real values. Nothing
moves without its cause, and nothing works without its parts (the owner's direction 1, "Everything real").

## Categories

Counted by script from the family blocks (`**Phase:**` and `**Presets (n):**` lines).

| File | Category | Families | Phase 2 | Presets |
| --- | --- | ---: | ---: | ---: |
| `structure.md` | Structure and frames | 26 | 17 | 650 |
| `body.md` | Body panels, closures, glazing | 17 | 16 | 135 |
| `joints.md` | Bearings, bushings, joints, springs, cables and rods | 11 | 9 | 312 |
| `wheels-brakes.md` | Tyres, rims, hubs, brakes | 10 | 9 | 222 |
| `suspension-steering.md` | Suspension and steering | 16 | 11 | 113 |
| `tracks.md` | Tracks | 5 | 0 | 23 |
| `rail.md` | Rail running gear | 9 | 0 | 36 |
| `engines.md` | Piston engines, turbines and their modules | 17 | 14 | 133 |
| `electric-machines.md` | Motors, alternators, actuators | 5 | 4 | 74 |
| `drivetrain.md` | Flywheels, clutches, converters, actuators, differentials, shafts, joints, belts and chains | 15 | 12 | 116 |
| `gearboxes.md` | Stepped gearboxes and their shift actuators, CVT, power-split CVT, transfer, fixed-ratio, planetary and hydrostatic drives | 11 | 3 | 74 |
| `pto.md` | Power take-offs: truck, engine and tractor PTOs, PTO drivelines, torque limiters | 4 | 0 | 29 |
| `energy-storage.md` | Batteries, tanks, pressure vessels, accumulators | 5 | 3 | 67 |
| `electrical.md` | Cables, terminals, connectors, harness and routing | 9 | 7 | 196 |
| `electrical-protection.md` | Fuses, breakers, relays, contactors, motor protection, switches, enclosures, distribution | 12 | 11 | 199 |
| `power-electronics.md` | Inverters, converters, chargers, drives, soft starters, inverter-chargers, solar modules, transformers | 10 | 0 | 78 |
| `ac-power.md` | Generators, synchronisers, power controllers, switchboards, protection, capacitors, mains | 14 | 0 | 97 |
| `lighting.md` | Lamps and emitters | 3 | 2 | 70 |
| `controls.md` | Buttons, switches, levers, pedals, gauges, screens | 11 | 10 | 148 |
| `computers.md` | Controllers, sensors, navigation, machine guidance, cameras, radios | 22 | 14 | 159 |
| `hydraulics.md` | Pumps, motors, cylinders, valves, reservoirs, couplers, power units, brake valves, hand tools | 17 | 9 | 151 |
| `pneumatics.md` | Compressors, air treatment, couplings, air tools and motors, air brakes, cylinders and valves | 13 | 5 | 108 |
| `fluids.md` | Hoses, tubes, fittings, filters, pumps, valves, ducts | 9 | 8 | 268 |
| `thermal.md` | Heat exchangers, fans, thermostats, A/C, heaters | 10 | 8 | 73 |
| `lifting.md` | Booms, winches, ropes, hooks, rigging, work tools | 18 | 0 | 140 |
| `farm.md` | Farm implement tools: plough bodies, tines, discs, harrows, rollers, cutterbars, crop handling, spraying | 12 | 0 | 63 |
| `aero.md` | Rotors, propellers, wings, landing gear | 7 | 0 | 38 |
| `marine.md` | Marine propulsion, steering and fittings | 9 | 0 | 44 |
| `cab.md` | Seats, belts, airbags, trim, interior | 6 | 5 | 50 |
| `safety.md` | Extinguishers, beacons, warnings, detection | 5 | 1 | 37 |
| `towing.md` | Hitches, couplings, three-point linkage, trailer brake controllers | 9 | 0 | 44 |
| `tools.md` | Hand tools, test kits and carried items | 11 | 0 | 74 |
| `world.md` | World and infrastructure families | 11 | 0 | 69 |
| **Total** | | **369** | **178** | **4,090** |

### By phase

| Phase | Families | Of which A / B / C | Running total |
| --- | ---: | --- | ---: |
| 2: catalogue v1 and builder | 178 | 126 / 52 / 0 | 178 |
| 3: vertical slice (on-foot tools) | 10 | 7 / 3 / 0 | 188 |
| 5: breadth (the other vehicles and machines) | 146 | 103 / 40 / 3 | 334 |
| 6: gameplay | 21 | 14 / 5 / 2 | 355 |
| 7: release | 14 | 2 / 8 / 4 | 369 |

### Why these numbers

- **Phase 2, 178 families** (plan target about 150): everything the Pickup's chassis, engine, driveline, body,
  electrics, cab and controls need, plus the general structure, fluid and thermal families every later vehicle shares.
  The diesel Pickup (owner, 2026-12-11) brought its turbocharger, rail pump, glow plugs and EGR cooler into Phase 2
  (`turbocharger`, `injection_pump`, `starting_aid`, `heat_exchanger_liquid`), and the clutch actuator joins the
  manual-gearbox families there. The Phase 2 exit criterion (a pickup built by hand in the builder) uses 125 of them
  (the Pickup's 134 families less its Phase 3 and 5 extras: airbags, tow hitch, recovery points, load restraints, the
  cabin's electric heater, tools and carried items).
- **The bench set, 21 of the 178** (plan, 23.4): the families the builder's test bench and the networks lab need to
  show electrical, hydraulic and pneumatic circuits working on their own, before any machine exists. They are all
  priority B:
  - electrical: `breaker`, `contactor`, `motor_protection`, `din_terminal`, `electrical_enclosure`, `motor_induction`;
  - hydraulic: `power_pack_hydraulic`, `pump_gear`, `motor_hydraulic`, `cylinder_hydraulic`, `valve_directional`,
    `valve_pressure`, `valve_load_holding`, `reservoir_hydraulic`, `quick_coupler_hydraulic`;
  - pneumatic: `compressor_air`, `pressure_vessel`, `air_treatment`, `coupling_air`, `cylinder_pneumatic`,
    `valve_pneumatic`.

  The PTO and farm families stay in Phase 5, because they need a machine to drive and pull them.
- **Release, 369 families** (plan target 300 or more): the Phase 2 set plus hydraulics, pneumatics, AC power, power
  electronics, PTOs, farm tools, lifting, tracks, rail, aero, marine, towing, tools and the world. Each is needed by a
  planned vehicle, machine, maker project or place. 343 families are used by the twenty-one planned vehicles and
  machines (the train counted with its wagons and coach, and the six implements as one), and 52 by the maker
  projects. The other 23 are world, tool, adapter and general families (a gear pair, a fifth wheel, a fuel dispenser,
  a soft starter, a hydrostatic transaxle) that missions, places and players' own builds need.
- **Presets, 4,090:** "huge" comes from families that each cover a real range, not from meshes (plan, 18.3). The
  largest preset lists are structural sections (650, the EN profile series) and joints and bearings (312, the ISO
  bearing and bushing series).
- **Against the first game:** 1,250 fixed parts became 369 families. 62% of the old parts were made for or used by one
  vehicle; here none are (`old-game-audit.md`).

## Sub-assemblies

Ready-made sub-assemblies ship with the game and are what players save (plan, 18.3 "a large library of ready
sub-assemblies"). Each is a tree of modules from the families above, with open interfaces where it joins its vehicle.
The coverage files use these.

- **Engine and powertrain (15):** engine pack (core with starter, alternator, accessory drive, filters, intake and
  exhaust manifolds); turbo kit (turbocharger, charge-air cooler, ducts); diesel aftertreatment set (DOC, DPF, SCR
  with doser, DEF tank, supply module, heated line and filler, sensors); cooling pack (radiator, charge-air cooler,
  fan, shroud, expansion tank); fuel system (tank, sender, pump module, filter, filler, lines); exhaust system
  (down-pipes, aftertreatment, silencers, hangers); starting system (battery, starter, cables, relay); charging system
  (alternator, cables, fuse); accessory drive (belt, tensioner, idlers); hybrid module (clutch, motor, inverter); e-axle
  (motor, inverter, reduction gear, differential); traction battery box (modules, contactors, fuses, BMS, cooling,
  tray); charging inlet set (inlet, on-board charger, DC-DC converter); gas turbine pack (turbine, controller,
  reduction gearbox); remote radiator (core, fans, motors, drives).
- **Driveline (12):** automatic gearbox pack (converter, gearbox, controller, cooler lines); manual gearbox pack
  (flywheel, clutch, clutch actuator, gearbox, lever); automated compound gearbox pack (clutch, clutch actuator,
  compound gearbox, shift actuator, controller, retarder, air supply); transaxle drive line (torque tube with its
  shaft, rear transaxle, half shafts); transfer case pack; prop shaft (shaft, joints, slip spline);
  driven front axle; live rear axle; hub-reduction truck axle; helicopter rotor drive (belts, clutch actuator,
  freewheel, shafts, main and tail gearboxes); powershift pack (converter or none, powershift gearbox, shift
  controller, cooler lines); wet-brake machine axle (housing, differential with lock, wet brakes, planetary final
  drives).
- **Chassis (10):** MacPherson corner; double-wishbone corner; multi-link rear corner; leaf-sprung live axle;
  hydropneumatic axle; wheel set (tyre, rim, hub); hydraulic brake system (pedal, booster, master cylinder, ABS unit,
  lines); air brake system (compressor, air processing, reservoirs, valves, chambers, slack adjusters); park brake
  (lever or switch, cables or actuators); steering system (wheel, column, joints, rack or box, linkage).
- **Body and cab (12):** cab shell (frame, skins, closures, glazing); door (panel, hinges, latch, handles, glass,
  regulator, seals); bonnet; tailgate; load bed; seat row (seats, belts, anchorages); dashboard (shell, screens,
  switches, vents); HVAC unit (blower, heater core, evaporator, flaps, actuators); front lighting set; rear lighting
  set;
  wiper and washer set; generating set canopy.
- **Electrical (16):** harness (loom with connectors, coverings, clips); fuse and relay box; battery bank (batteries,
  isolator, links); set control panel (controller, screen, buttons, breaker); switchboard section; load bank step
  (elements, contactor, wiring); MV kiosk (ring main unit, transformer, LV board); cable set (cores, plugs, reel); ROPS
  cab electrical (fuses, relays, controllers); direct-on-line starter (contactor, overload or motor protection
  breaker, buttons); star-delta starter (three contactors, timer relay, overload); soft-start panel; VFD panel (drive,
  line reactor, isolator, enclosure); synchronising and AMF panel (synchroniser, power controller, breakers, relays);
  power factor correction bank (capacitor steps, contactors, controller); off-grid solar set (modules with a combiner,
  string fuses and isolator, MPPT controller, battery bank with BMS and fuse, monitor shunt, inverter-charger, consumer
  unit).
- **Hydraulics (11):** pump drive (PTO or pump drive gearbox, pumps); main valve bank (manifold and sections);
  cylinder with load holding valve; reservoir pack (tank, filter, breather, cooler); swing drive (motor, brake,
  planetary); travel drive (motor, brake, counterbalance valve, planetary); hydrostatic drive loop (closed-circuit
  pump with charge and flushing, motor, final drive, brake); load-sensing steering set (priority valve, steering unit,
  cylinders); full-power brake circuit (pump, charging valve, accumulators, brake valve); ride control set
  (accumulator, valve section); log splitter circuit (power pack or engine and two-stage pump, detent valve, relief,
  cylinder, hoses).
- **Pneumatics (4):** compressor set (compressor, motor or engine drive, receiver with pressure switch, safety valve
  and drain); air line drop (FRL, drop leg, couplers); screw compressor package (air end, inlet valve, separator,
  oil and aftercooler, controls); air tool line (hose, claw couplings, in-line lubricator).
- **PTOs and farm (9):** category 3 hitch with electronic draft and position control (links, lift cylinders, draft
  pins, position sensor, controller, hitch valve); rear PTO pack (shaft, wet clutch, brake, fender switches); front
  hitch and PTO; front loader (booms, cylinders, self-levelling linkage, carrier, multi-coupler); PTO driveline set
  (driveline, guard, torque limiter, overrunning coupler); remote valve bank with couplers (spools, ISO 5675 pairs,
  power beyond); ISOBUS implement set (ECU, ISO 11783 plug, harness); plough leg with hydraulic reset (body, leg,
  cylinder, accumulator); spray boom section (boom section, nozzles, section valve, height sensor).
- **Lifting and work (13):** telescopic boom set (sections, telescoping cylinder, head); outrigger (box, beam,
  cylinders, float); winch set (drum, motor, gearbox, brake, rope); hook block (sheaves, hook, plates); digging front
  (boom, arm, cylinders, pins, linkage, coupler, bucket); attachment set (coupler with bucket, hammer or grapple); tilt
  rotator; track side frame (chain, sprocket, idler and recoil, rollers, travel drive); dozer blade (push arms,
  cylinders, blade, edges); ripper (parallelogram frame, cylinders, shanks); Z-bar loader linkage (boom, bellcrank,
  cylinders, coupler, bucket); backhoe (kingpost and swing cylinders, boom, extending dipper, stabilisers);
  telehandler boom (sections, leaf chains, lift, extend, compensation and tilt cylinders, load holding valves).
- **Aero and marine (8):** main rotor head (hub, blades, swashplate, pitch links); tail rotor (hub, blades, gearbox,
  pitch control); wing panel with surfaces; landing gear leg (leg, wheel set, brake); control run (cables, pulleys,
  rods, horns); outboard (power head and modules, leg, propeller, bracket); stern drive or shaft line; hydraulic helm.
- **Rail (4):** bogie (frame, wheelsets, axleboxes, springs, dampers, brakes, sanders); traction motor with gear;
  coupler set (coupler, draft gear, air hoses); wagon brake set (distributor, empty-load valve, reservoir, rigging
  with its cylinder, slack adjuster and handbrake, brake pipe, end cocks and hoses).

That is 114 standard sub-assemblies at release, of which the Phase 2 set is the engine, driveline, chassis, body and
electrical groups the Pickup uses, plus the bench set's starters, compressor set and log splitter circuit.

## How a family is defined and validated

1. **Design sheet first** (plan, 15.2 point 10): real-world references with photographs; parameters and ranges;
   presets from the standard; interfaces offered and accepted; the mass model; behaviour components and their published
   sources; moving parts and how they are drawn; failure modes. The block in this catalogue is the summary of that
   sheet; the sheet itself lives with the family's data.
2. **Data, not code:** a family is one data file (plan, 15.2 point 4; R5): its generator name and parameters (with
   ranges, units and constraints), interface placements and codes, behaviour components with their parameters,
   materials, options, presets and failure modes. Generators and behaviour components are shared code; most families
   are data over them.
3. **The family validator** (plan, 18.4) runs across the whole parameter space, at its corners and thousands of random
   points: watertight manifold meshes, bevels that never invert, normals and UVs, detail levels; collision within
   tolerance of the drawn mesh; positive inertia matching the geometry and materials; interfaces lying on the surface,
   facing outward, mating exactly with compatible ones and refusing incompatible ones; physics stable over the whole
   range. It also checks the stretch rules (standard features repeat at pitch, thicknesses do not scale) and every limit
   message.
4. **The parts lab:** the agent player stretches every family through its range, connects it to others, and compares it
   to reference photographs at three distances in day, night and workshop light (plan, 18.4a); anything weird, ugly or
   unlike the real part is filed as a bug.
5. **The coverage test:** the vehicles in the coverage files are built from the families as save files, and the swap
   checks are run as scripted builds: the swap must mate through matching interfaces, and the validator must report the
   stated consequences.
6. **Done** only when all of that passes and the family's mass model is checked once against a real datasheet
   component of its kind (plan, 15.2 point 1).

## How mods add families

Full modding is a plan decision (12.2): mods add part families, maps and missions.

- **Namespaced data files:** a mod's families live in its own namespace (`mymod.tracked_dumper_body`) and are data files
  in the same format as the base families.
- **Shared generators and behaviour components:** mods compose the game's generators (sections, lofts, outlines,
  patterns, fasteners) and behaviour components (rigid and flexible members, machines, pumps, valves, thermal masses,
  electrical elements). A mod that needs a new behaviour supplies it as a Luau component in the sandbox, with the same
  stability checks.
- **Interfaces:** mod families use the base interface codes, so a mod's gearbox bolts to a base engine. A mod may define
  new interface codes in its namespace; they refuse base codes unless the mod ships an adapter family.
- **The validator runs at load:** a mod family that fails the validator (mesh, mass, interfaces, physics stability) is
  refused with the validator's report; it never loads half-working.
- **Design language:** mods get the same style generators, materials and icon set, so their parts fit the lineup.
- **A versioned, documented interface,** kept stable once released (plan, 12.2). The family format carries its
  version, and the game migrates or refuses old versions with a clear message.
- **Clean room for mods too:** the mod guide asks for real references and public sources, and the game ships no
  content from other games.
