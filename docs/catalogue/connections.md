# The connection standard

Every place where one part meets another is a **connection**: a real interface with a type, a size, a gender and a
rating (plan, 15.2 point 5). This page defines every connection type the catalogue uses. Family pages refer to them
by the codes below (`M-BOLT`, `E-STUD`, `F-PORT`...).

A connection is an object, not a rule. It is drawn (bolt heads, terminals, fittings, clamps), it has state (preload,
tightness, corrosion, wear, a leak), it can be undone with the right tool and it can fail. The physical solvers see
it: a bolted joint is a joint with a stiffness and a slip load; a terminal is a resistance that heats; a fitting is a
seal that weeps or blows off.

Standard numbers here are pointers for the family design sheets (15.2 point 10). Where a size table is quoted from
memory of the public standard, the design sheet checks it against the standard before the family is built. Entries
marked *(check)* are ones where the exact clause or table must be confirmed.

## 1. How every connection works

- **Ports.** A family declares its ports from its parameters: a type code, a size, a gender (male, female or
  genderless), a position and a normal on the part's surface, and a rating. Ports move with the geometry: stretch a
  plate and its bolt holes keep their pitch and edge distance, so more holes appear rather than holes growing.
- **Mating.** Two ports mate only when the type, size and gender fit and their faces meet within the mating tolerance
  (0.1 mm in position, 0.5° in angle). The builder snaps a port onto a compatible one within reach and shows the
  connection's fasteners at once.
- **Refusal.** Incompatible ports refuse to mate, with a reason the builder shows on the cursor: "M10 flange on an M12
  pattern", "JIC 37° nut on an ORFS face", "socket on socket", "12 V class plug in a 400 V socket".
- **Ratings decide survival, not mating.** Physical fit decides whether two parts can be joined, as it does in a
  workshop. A 210 bar hose can be screwed onto a 350 bar pump if the threads fit; it then bursts at its burst
  pressure. The builder's diagnostics flag the weakest link in every chain before the test drive, and the datasheet
  card shows the joint's rating as the lowest of its members.
- **Adapters are parts.** A thread adapter, a reducing bush, a plug adapter, a spline adapter, a flange adapter plate
  or a crimped joint between two cable sizes is a placed part from an adapter family, with its own mass, rating and
  failure. Nothing converts silently.
- **Undoing.** Each connection names the tool that undoes it (a spanner across flats per ISO 272, a hex key, a
  crimper, a screwdriver) and the person's hands do it in place (plan, 12.3).
- **Hidden routing keeps the physics.** A cable or hose routed hidden is still placed, has its length, and still
  heats, drops voltage and bursts.

## 2. Mechanical

### 2.1 Bolted faces (`M-BOLT`)

- **Threads:** ISO 261 metric coarse M3 to M64; fine M8×1 to M30×2 where the job needs it (wheel studs, brakes,
  fittings). Inch UNC/UNF exists only as an adapter series for players who want it.
- **Strength:** property classes 8.8, 10.9 and 12.9 (ISO 898-1); stainless A2-70 and A4-80 (ISO 3506-1); nuts per
  ISO 898-2.
- **Fastener set (the design language's one set):** hex bolts and screws (ISO 4014, ISO 4017), flange bolts
  (EN 1665), socket head cap screws (ISO 4762), button heads (ISO 7380), countersunk (ISO 10642), hex nuts (ISO 4032),
  prevailing-torque nuts (ISO 7040), flange nuts (EN 1661), washers (ISO 7089), and studs. One set means one look.
- **Holes:** clearance holes per ISO 273 (medium series by default); tapped holes with real engagement depth (1.0 d
  in steel, 1.5 d in cast iron, 2.0 d in aluminium); weld nuts, press nuts and blind rivet nuts in thin sheet.
- **Patterns:** a rectangle, a line, a circle (pitch-circle diameter and count) or a free list of points. Edge
  distance and pitch obey EN 1993-1-8 (end distance at least 1.2 d₀, pitch at least 2.2 d₀). A stretched part adds
  holes at the pattern's pitch; it never scales them.
- **Behaviour:** preload from the tightening torque (VDI 2230 method); the joint carries load by friction up to its
  slip load, then in bearing and shear; bolts fail in tension or shear at their class's strength; preload relaxes
  with vibration if under-tightened; threads gall when over-torqued in stainless.

### 2.2 Shaft flanges (`M-FLANGE`)

- **Forms:** companion flanges with a pilot, a bolt circle and a face that is flat, face-keyed or serrated (Hirth or
  cross-serrated for high torque).
- **Series:** our own numbered series by torque class, `FL-1` (about 0.5 kN·m, small cars) to `FL-10` (about 35 kN·m,
  heavy trucks and cranes). Real drive shaft flanges come in commercial series whose names are trade names; ours
  follow the same pattern of pilot and bolt circle without copying any maker's numbering.
- **Engine and generator flanges:** SAE J617 flywheel housings (SAE 00 to SAE 6, bores 787.4 mm down to 266.7 mm) and
  SAE J620 flywheels and flexible discs (nominal 6.5, 7.5, 8, 10, 11.5, 14, 16, 18, 21 and 24 in). Every piston engine,
  generator, gearbox and pump drive that bolts to an engine uses them.
- **Electric motor flanges:** IEC 60072-1 frame sizes 56 to 355 (shaft height in millimetres), foot mounting (B3),
  flange FF (B5) and face FT (B14) with their shaft diameters.
- **Pump mounts:** SAE J744 two- and four-bolt mounts A, B, B-B, C, D, E and F (pilots 82.55 mm to 177.8 mm) and
  ISO 3019-2 metric mounts; every hydraulic pump, motor and engine drive pad uses one.
- **PTO apertures:** SAE J704 six-bolt and eight-bolt openings on gearboxes.

### 2.3 Splines and keys (`M-SPLINE`, `M-KEY`)

- **Splines:** ISO 4156 metric involute (30°, flat or fillet root, modules 0.5 to 10), DIN 5480 (involute on a
  reference diameter), ANSI B92.1 (inch involute, 16/32 to 8/16 diametral pitch), and the shaft ends of SAE J744 (for
  example SAE A 9 teeth 16/32, SAE B 13 teeth 16/32, SAE C 14 teeth 12/24).
- **Tractor PTO stubs:** ISO 500 types 1, 2 and 3 (35 mm 6-spline at 540 rpm, 35 mm 21-spline and 45 mm 20-spline at
  1,000 rpm).
- **Keys:** parallel keys to DIN 6885-1 / ISO 773, the key section chosen from the shaft diameter.
- **Tapers:** propeller shaft ends 1:10 (ISO 4566) and 1:16 (SAE J755); steering and suspension ball studs on a taper
  of about 1:8 to 1:10 on the diameter *(check per maker practice)*; tapered wheel nut seats (60° cone, spherical,
  flat with washer).
- **Behaviour:** a spline carries torque and lets the shaft slide (slip yokes, plunging joints) with friction under
  torque; it frets and wears with misalignment; a key shears at its section.

### 2.4 Bearing seats (`M-BEARING`)

- Bores, outside diameters and widths from ISO 15 (radial) and ISO 355 (tapered roller); housing and shaft fits from
  ISO 286 (shaft k5 to m6 for a rotating inner ring, housing H7 or J7).
- A seat accepts any bearing of the matching boundary dimensions, so the player chooses the bearing type and the
  family's rating follows (see `bearing_rolling`).

### 2.5 Pins and clevises (`M-PIN`)

- Clevis pins (ISO 2341) and dowels (ISO 2338, ISO 8734) for light joints; machined pins from 8 mm to 250 mm for
  machinery, with greased bushes, seals, retention (cross bolt, flag plate, circlip, R-clip or lock nut) and grease
  points (DIN 71412 grease nipples).
- Rated by bearing pressure on the pin and bush, pin shear and bending, and lug tear-out (ASME BTH-1 pin-connected
  plate rules).
- The pin's axis is the joint's axis in the multibody solver; its clearance gives real backlash and knock.

### 2.6 Welds, rivets and bonds (`M-WELD`, `M-RIVET`, `M-BOND`)

- **Welds:** fillet (throat 3 to 20 mm), butt (full or partial penetration), plug and slot, and resistance spot welds
  (nugget 4 to 7 mm at a 25 to 50 mm pitch on body panels). Symbols per ISO 2553, quality levels B, C, D per ISO 5817.
- **Weld strength:** the directional method of EN 1993-1-8 for steel and EN 1999-1-1 for aluminium, including the
  heat-affected zone's softening (about half the strength in 6082-T6). **Fatigue:** detail categories from EN 1993-1-9.
- **Welded parts join one rigid body** in the solver, while each seam keeps its stress record for cracking.
- **Rivets:** solid aluminium rivets with universal and countersunk heads for aircraft and boat skins (the AN470 and
  AN426 patterns), blind rivets (ISO 15977 to ISO 15984) and swaged-collar lockbolts for truck frames. Pitch 4 to 8 d,
  edge distance at least 2 d.
- **Bonds:** structural epoxy or polyurethane, bond line 0.2 to 3 mm, used for hem flanges, glass, composite panels.
  A bond peels before it shears.

### 2.7 Clamps and mounts (`M-CLAMP`, `M-MOUNT`)

- **Clamps:** U-bolts (leaf springs, exhaust), band clamps and V-band clamps (exhaust, turbochargers), saddle clamps,
  tube clamps (DIN 3015) and P-clamps (lines and harnesses). A clamp holds by friction from its preload.
- **Resilient mounts:** rubber or spring isolators between a frame and an engine, cab, radiator, tank or electrical
  box. The interface is a bolt or a stud with snubbing washers; the rating is a static load, a stiffness in each
  direction and a temperature range.

### 2.8 Wheel attachment (`M-HUB`)

- **Cars and light trucks:** stud or bolt patterns 4 × 100 mm to 8 × 180 mm (common: 4×100, 5×108, 5×112, 5×114.3,
  5×120, 5×127, 5×139.7, 6×114.3, 6×139.7, 8×165.1, 8×170), studs M12×1.5 to M14×2.0 and 9/16-18 as an inch preset,
  a centre bore and the seat shape.
- **Trucks, buses, trailers and cranes:** ISO 4107 hub-piloted fixings, for example 10 × M22×1.5 on a 335 mm pitch
  circle with a 281 mm centre bore for 22.5 in wheels.
- **Machines and aircraft:** split-rim and bolted-flange wheels as their families define.
- A wheel mates only with a hub of the same pattern, centre bore and seat; spacers and adapters are parts.

### 2.9 Gear, belt and chain meshes (`M-GEAR`, `M-BELT`, `M-CHAIN`)

- **Gears** mesh only at the same module (ISO 54 series 0.5 to 25), pressure angle (20° by default, 14.5° and 25° as
  options) and a centre distance that fits; helix angles must be equal and opposite for parallel helical gears.
  Ratings per ISO 6336 (pitting and tooth root bending).
- **Belts:** a pulley's groove fits only its belt section: classical V (ISO 4184 Z, A, B, C, D), narrow wedge (ISO 4184
  SPZ, SPA, SPB, SPC), ribbed (ISO 9982 PH, PJ, PK, PL, PM) and synchronous (ISO 13050 curvilinear 3M, 5M, 8M, 14M,
  20M).
- **Chains:** sprockets fit only their chain: roller chain ISO 606 (European B series 05B to 48B and American A series
  equivalents), silent chain, leaf chain ISO 4347, lifting and anchor chain (see section 6).

### 2.10 Body interfaces (`M-HINGE`, `M-LATCH`, `M-SEAL`)

- **Hinges:** a hinge pattern on a door and a pillar (two or three M8 bolts on each leaf in cars, heavier on trucks
  and machines); a hinge axis common to all hinges of one closure or it binds.
- **Latches:** a rotary latch mates with a striker of its size; full and safety (first) catch positions.
- **Seals:** a pinch-weld flange (thickness 1.5 to 4 mm) accepts a clip-on seal of its grip range; a glazing gasket
  fits a panel edge and a glass thickness.

### 2.11 Towing and rail couplings (`M-COUPLE`)

Defined in `towing.md` and `rail.md`: 50 mm tow balls (ISO 1103), drawbar eyes and jaw couplings, 2 in and 3.5 in
fifth-wheel king pins (ISO 337, ISO 4086), rail screw couplings and buffers, and automatic knuckle couplers. Each
mates only with its counterpart and carries its rated D-value (towing) or proof load (rail). Tractor drawbar hitches
follow the ISO 6489 series and the 80 mm ball coupling ISO 24347.

### 2.12 Three-point linkage (`M-HITCH`)

- **Rear linkages** to ISO 730: an implement's two lower hitch pins and one upper pin mate with a tractor's lower links
  and top link of the same category. The categories, with their upper and lower pin diameters and lower-hitch spread
  *(check against ISO 730)*:
  - category 1: 19.0 and 22.4 mm, 683 mm (tractors to about 48 kW);
  - category 2: 25.5 and 28.7 mm, 825 mm (to about 92 kW);
  - category 3: 31.75 and 37.4 mm, 965 mm (about 80 to 185 kW);
  - category 4: 45.0 and 51.0 mm, 1,166 mm (above about 150 kW);
  - the narrow categories 1N to 4N keep their category's pins on the spread of the category below.
- **Front linkages** to ISO 8759-2; **quick-attach hooks** to ISO 11001 take implements with the matching balls.
- **Mating:** pins and balls of the same category mate; a lower category's ball on a higher category's pin needs a
  sleeve, which is a real adapter part; a lower link hook refuses a ball of another category.
- **PTO and services** are separate connections: the ISO 500 stub (2.3), hydraulic couplers (`F-QC`, ISO 5675) and the
  implement's sockets (`E-TRL`).

## 3. Electrical

### 3.1 Conductors

- **Cross-sections:** IEC 60228 metric series 0.35 (automotive), 0.5, 0.75, 1, 1.5, 2.5, 4, 6, 10, 16, 25, 35, 50, 70,
  95, 120, 150, 185, 240, 300, 400, 500 and 630 mm². Inch gauges per SAE J1128 (22 AWG to 4/0) are offered as an
  alternative series for vehicle wiring.
- **Stranding:** IEC 60228 class 5 (flexible) for vehicles and portable cables, class 6 (extra flexible) for welding,
  jump leads and battery straps, class 2 for fixed installations.
- **Insulation and temperature:** PVC, XLPE, silicone, rubber (EPR), with ISO 6722-1 temperature classes A (85 °C) to
  H (250 °C); voltage ratings 60 V and 600 V (ISO 6722-1), 0.6/1 kV and 1.8/3 kV for power cables, 450/750 V for
  flexible cords.
- **Ampacity** is not a table lookup: each conductor heats by I²R, sheds heat by its insulation and surroundings,
  bundles derate each other, and insulation ages and fails at its temperature class.

### 3.2 Terminals and posts (`E-STUD`, `E-POST`, `E-BLADE`, `E-TERM`)

- **Ring and fork terminals** on studs M4 to M16 (DIN 46234 ring tongues, DIN 46235 compression lugs for 10 to 630 mm²).
- **Battery posts:** tapered posts per EN 50342-2 (positive 19.5 mm, negative 17.9 mm at the top) and SAE J537
  (positive 17.5 mm, negative 15.9 mm); side terminals and M8 or M10 stud posts. A positive clamp will not fit a
  negative post: the sizes differ on purpose.
- **Blade terminals:** ISO 8092 tab widths 0.64, 1.5, 2.8, 4.8, 6.3 and 9.5 mm, each with its current range (about
  3 A for 0.64 mm to about 40 A for 9.5 mm *(check per terminal maker practice)*).
- **Screw and spring terminal blocks** (IEC 60947-7-1) on TS35 DIN rail (EN 60715).
- **Bolted busbar joints** with their contact area, torque and contact resistance.
- **Behaviour:** every termination has a contact resistance that rises with corrosion, looseness or under-crimping,
  heats, and can arc (17.6a).

### 3.3 Connectors (`E-CONN`, `E-PWR`, `E-MAINS`, `E-EV`, `E-TRL`)

- **`E-CONN`, multi-pin signal and low-power connectors:** sealed (IP67 or IP6K9K per ISO 20653) and unsealed
  housings of 1 to 154 cavities on ISO 8092 terminal systems, keyed (A, B, C, D codings) so that two connectors of one
  size cannot swap, with locking levers and secondary locks. Pin count and coding are parameters.
- **`E-PWR`, vehicle power connectors:** high-voltage two-pole connectors with an interlock loop (HVIL) and a shield
  (orange per SAE J1673 practice, marked per UN ECE R100), genderless DC power connectors (50 to 350 A), and trailer
  sockets; rail train-line jumpers and sockets for coach power (UIC 552: 1,000 V 16.7 Hz, 1,500 V 50 Hz, 1,500 V and
  3,000 V DC) and control jumpers (the UIC 558 18-pole cable); and photovoltaic two-pole connectors (IEC 62852), which
  mate only with their own type.
- **`E-TRL`, trailer and implement sockets:** ISO 1724 (12 V 7-pin N), ISO 11446-1 (12 V 13-pin), ISO 1185 (24 V 7-pin
  N), ISO 3731 (24 V 7-pin S), ISO 12098 (24 V 15-pin) and ISO 7638 (ABS and EBS supply and data); for implements, the
  ISO 11783-2 ISOBUS connector (power and CAN) and the ISO 12369 three-pole 12 V auxiliary socket.
- **`E-MAINS`, mains connectors:** IEC 60309 industrial plugs and sockets (16, 32, 63 and 125 A; blue 230 V, red 400 V,
  yellow 110 V; the earth pin's clock position keys the voltage), household sockets (CEE 7, the island's chosen type),
  and single-pole power connectors of 400 A and 660 A class for generator cable sets, colour-coded per IEC 60445 and
  mechanically keyed so a phase cannot enter the neutral or earth position; earth makes first and breaks last.
- **`E-EV`:** IEC 62196-2 Type 2 (AC to 63 A three-phase) and IEC 62196-3 combined (DC to 500 A, 1,000 V), with the
  control pilot and proximity resistor of IEC 61851-1.

### 3.4 Voltage classes and earth

- **Classes:** ISO 6469-3 class A (up to 60 V DC, 30 V AC) and class B (up to 1,500 V DC, 1,000 V AC) on vehicles;
  IEC 60038 nominal voltages 230/400 V and 11 kV for installations and the grid.
- **Vehicle systems:** 12 V, 24 V and 48 V class A; traction systems 300 to 800 V class B, always insulated from the
  chassis, with an insulation monitor.
- **A connector carries its voltage class**, and a class A connector cannot accept a class B plug.
- **Earth:**
  - vehicles use the body or frame as the return through placed earth studs and straps, with real resistance, so a
    corroded strap gives real faults (17.6a);
  - installations follow IEC 60364: TN-S, TN-C-S, TT or IT, with protective conductors sized per IEC 60364-5-54 and
    earth electrodes with a real resistance to ground.
- **Colours:**
  - AC per IEC 60445: L1 brown, L2 black, L3 grey, N blue, PE green-and-yellow;
  - DC on vehicles in our own palette: red for battery positive, brown or black for earth, orange for class B;
  - signal wires in a two-colour code per circuit, listed on the loom's label.

## 4. Fluid

### 4.1 Ports (`F-PORT`)

- **Threads with an elastomer seal:** ISO 6149 (metric, O-ring in a spot face), ISO 1179 (BSPP with a bonded seal or
  an elastomer ring), ISO 9974 (metric with a seal), SAE J1926 / ISO 11926 (UN O-ring boss).
- **Taper threads:** NPTF and BSPT exist only as adapters; new families do not use them for pressures over 35 bar.
- **Every port carries its working pressure** from its size and the body's material and wall.

### 4.2 Tube and hose ends (`F-FIT`)

- **Forms:** ISO 8434-1 24° cone (bite-type and welded nipple), ISO 8434-2 37° flare (the JIC form, SAE J514), ISO
  8434-3
  O-ring face seal (ORFS, SAE J1453), ISO 8434-6 60° cone (BSP).
- **Mating:** a nut fits only its own form and size; there is no mating across forms.
- **Hose ends:** crimped per ISO 12151 to the hose's own class; a reusable end is a separate option with its lower
  rating.

### 4.3 Flanges (`F-FLANGE`)

ISO 6162-1 (code 61, the SAE J518 pattern) and ISO 6162-2 (code 62) four-bolt split and one-piece flanges from 1/2 in to
3 in, with their pressure falling as the size rises (code 61 from about 345 bar down to about 35 bar; code 62 about
420 bar).

### 4.4 Hose classes (`F-HOSE`)

- **Hydraulic:**
  - SAE J517 100R series (R1, R2 wire braid; R12, R13, R15 spiral; R16, R17 compact);
  - EN 853 (1SN, 2SN), EN 856 (4SP, 4SH, R12, R13) and EN 857 (1SC, 2SC);
  - ISO 18752 performance classes.
- **Brakes:** SAE J1401 hydraulic brake hose; air brake hose SAE J1402.
- **Fuel:** SAE J30 (R6, R7, R9, R14).
- **Coolant and heater:** SAE J20 (EPDM, wire-reinforced suction types).
- **Charge air and intake:** silicone and fabric-reinforced.
- **Refrigerant:** SAE J2064 barrier hose.
- **Water, fire and transfer:** layflat fire hose, suction hose, PVC spiral.
- **Every class carries:**
  - a working pressure, burst at four times it for hydraulic hose (SAE J517);
  - a minimum bend radius, a temperature range, compatible fluids and an outside diameter;
  - its build is drawn: braid or spiral under the cover.

### 4.5 Low-pressure joints (`F-SPIGOT`, `F-QC`, `F-GAS`)

- **`F-SPIGOT`:** a beaded spigot with a hose and a clamp (worm-drive SAE J1508, spring band, T-bolt or single-ear) for
  coolant, fuel return, vacuum and washer lines.
- **`F-QC`:** fuel quick connectors per SAE J2044, coolant quick connectors, dry-break transfer couplings,
  cam-and-groove
  couplings (EN 14420-7), fire hose couplings (symmetrical claw couplings, 25 to 110 mm, to the fire-service standards)
  *(check the standard per size)*.
- **`F-GAS`:** exhaust and intake joints: two- and three-bolt flanges with gaskets, V-band clamps, slip joints with a
  clamp, ball-and-socket joints, and silicone hose with T-bolt clamps for charge air. Gas joints leak at their gap,
  and exhaust leaks are heard and are hot.

### 4.6 Brake lines and air brakes (`F-BRAKE`, `F-AIR`)

- **`F-BRAKE`:** ISO 4038 brake tube and fittings (4.75 mm and 6 mm tube; M10×1 and M12×1 tube nuts; double flare or ISO
  bubble flare). A double flare will not seal on a bubble seat.
- **`F-AIR`:**
  - air brake tube per SAE J844 (polyamide, 4 to 16 mm OD) with push-in fittings;
  - valve ports M16×1.5 and M22×1.5;
  - trailer palm couplings per ISO 1728, red for supply and yellow for control;
  - tool and workshop couplings: ISO 6150 interchange profiles (each mates only with its own profile, so a workshop
    keeps to one) and universal two-lug claw couplings for site hose (3/4 in and 1 in), always with a safety clip;
  - workshop and compressor ports in ISO 228-1 parallel threads with bonded seals.

### 4.7 Fillers (`F-FILL`)

- **Road fuels:** nozzle spouts per ISO 9158 (unleaded petrol, 21 mm) and ISO 9159 (diesel, 23.6 mm); a filler neck
  with a misfuel guard admits only its nozzle.
- **Diesel exhaust fluid:** 19 mm nozzle with a magnetic key (ISO 22241-4).
- **Aviation:** gravity filler with a bonding point, and pressure refuelling connections for larger aircraft *(check
  ISO 45)*.
- **Other fills:** hydraulic tanks through a filter-breather, coolant through a pressure cap, oil through a cap.

### 4.8 Refrigerant (`F-REFR`)

Block and O-ring fittings on aluminium lines, with SAE J639 service valves; the low and high side ports differ in size,
so service hoses cannot be crossed.

## 5. Signal and data

### 5.1 Signal pins (`S-PIN`)

A signal is a placed conductor in an `E-CONN` cavity, with its length and resistance (17.6a: signal wires are real
parts). The signal kinds:
- **digital:** switched to earth or to supply, with a pull-up or pull-down at the reader;
- **analogue:** ratiometric 0 to 5 V on a 5 V reference, or 0 to 10 V;
- **current loop:** 4 to 20 mA (IEC 60381-1);
- **resistive:** NTC thermistors, level senders, and Pt100/Pt1000 RTDs per IEC 60751;
- **thermocouple:** type K per IEC 60584 for exhaust temperatures;
- **frequency:** active Hall and passive variable reluctance pickups on tone rings;
- **PWM:** duty-cycle outputs for valves, fans and lamps.

A controller's input reads through a converter with a real resolution and range (plan, 6.4). An output drives through
a low-side, high-side or H-bridge driver with a current limit and short-circuit protection.

### 5.2 Buses (`D-CAN`, `D-LIN`, `D-ETH`, `D-485`)

- **`D-CAN`:** CAN per ISO 11898-1 and -2 at 125 kbit/s to 1 Mbit/s, and CAN FD's faster data phase.
  - Twisted pair of 120 Ω characteristic impedance, a 120 Ω terminator at each end.
  - Length falls with bit rate: about 40 m at 1 Mbit/s, 100 m at 500 kbit/s, 250 m at 250 kbit/s.
  - Heavy vehicles use SAE J1939's 29-bit messages at 250 or 500 kbit/s; tractors and implements use ISOBUS (ISO
    11783) at 250 kbit/s, with the implement's controller showing its own screens on the tractor's terminal.
  - Diagnostic connectors: the 16-pin connector of SAE J1962 (ISO 15031-3) for cars, the 9-pin round connector of
    SAE J1939-13 for heavy vehicles.
- **`D-LIN`:** LIN per ISO 17987, one wire, up to 20 kbit/s, one commander and up to 15 responders, for body switches,
  mirrors and seats.
- **`D-ETH`:** automotive Ethernet 100BASE-T1 (IEEE 802.3bw) on one unshielded twisted pair to about 15 m, for cameras
  and screens.
- **`D-485`:** RS-485 (TIA-485) with Modbus RTU (an open specification) to 1,200 m, for generator sets, switchgear and
  buildings.
- **RF:** 50 Ω coaxial cable with SMA, BNC, TNC and N connectors (IEC 61169 family) for radios, GNSS and antennas.
- **The bus's timing** is solved by the network solver (plan, 5.2): frames, arbitration, error counters, bus-off.

## 6. Rope and chain

- **`R-ROPE`, wire rope:** ISO 2408 and EN 12385-4.
  - Constructions 6×19 and 6×36 with a fibre or steel core (IWRC), compacted strand, and rotation-resistant 18×7 and
    35×7.
  - Diameters 4 to 60 mm; rope grades 1770, 1960 and 2160 N/mm².
  - Minimum breaking force from the standard's factor: MBF = K · d² · Rr.
  - Terminations: swaged or ferrule-secured eyes with thimbles (EN 13411-3), wedge sockets (EN 13411-6), spelter
    sockets and wire rope grips (EN 13411-5), each with its efficiency.
- **`R-SOFT`, synthetic rope and webbing:** HMPE, aramid, polyester and nylon ropes; webbing and round slings to
  EN 1492-1 and EN 1492-2 with the standard colour code (violet 1 t, green 2 t, yellow 3 t, grey 4 t, red 5 t, brown
  6 t, blue 8 t, orange 10 t and over); lashing straps to EN 12195-2.
- **`R-SHEAVE`:** a sheave groove fits rope diameters from 1.05 to 1.10 times nominal; drum and sheave diameters follow
  the D/d ratios of ISO 4308-1 by mechanism group. A rope bent too tight wears fast and loses strength (17.6a: rope
  bending losses).
- **`R-CHAIN`, lifting chain:** grade 80 and grade 100 short-link chain (EN 818-2), for example grade 80 10 mm at a
  working load limit of 3.15 t on one leg. Anchor chain per ISO 1704. Roller chain per ISO 606 is a mechanical
  connection (2.9).
- **`R-HOOK`, hooks, shackles and links:**
  - shackle pins mate with eyes, lugs and master links of a fitting size;
  - hooks take links, eyes and slings within their throat;
  - hook latches close by geometry (17.6a);
  - working load limits at a design factor of 5 for wire rope slings and 4 for grade 80 chain.

## 7. What mates with what

| Port | Mates with | Refuses | Adapter family |
|---|---|---|---|
| `M-BOLT` pattern | The same pattern, bolt size and hole form | A different PCD, count or size | `adapter_mech` (plates, spacers) |
| `M-FLANGE` | The same series and face | Another series or a flat face on a serrated one | `adapter_mech` |
| `M-SPLINE` | Same standard, module or DP, tooth count, fit class | Anything else | `adapter_mech` (spline sleeve) |
| `M-HUB` | Same PCD, stud, seat and centre bore | Wrong seat (cone nut on a ball seat) | Spacer or adapter in `wheel_hub` |
| `M-HITCH` | Pins and balls of the same ISO 730 category | Another category's ball in a hook | `adapter_mech` (ball sleeve) |
| `M-GEAR` | Same module, pressure angle, valid centre distance | Different module | None: change the gear |
| `M-BELT` / `M-CHAIN` | Same section or chain number | Others | None |
| `E-STUD` | Ring lug of the stud size, any conductor in its range | Lug too small for the stud | `cable_terminal` (other lug) |
| `E-POST` | The clamp of that post polarity and standard | Positive clamp on negative post | None (by design) |
| `E-CONN` | Same housing family, cavity count and coding | Other coding | `adapter_elec` (harness adapter) |
| `E-MAINS` / `E-EV` / `E-TRL` | The counterpart of the same standard, rating and voltage | Other voltages, other standards | `adapter_elec` (real adapters only where the standards allow them) |
| `S-PIN` / `D-*` | Any cavity in a mated `E-CONN` | Not applicable | Not applicable |
| `F-PORT` | Fitting of the same thread and seal form | Another thread or seal form | `fitting` (adapter forms) |
| `F-FIT` | Same form and size | Another form | `fitting` |
| `F-FLANGE` | Same code and size | Code 61 on code 62 | `fitting` (flange adapter) |
| `F-SPIGOT` | A hose of matching bore, with a clamp | A bore over 10 % different | `fitting` (reducer) |
| `F-FILL` | Its nozzle class | A diesel nozzle in a petrol neck | None (by design) |
| `R-*` | A rope or chain in its size range, a pin that fits | Rope over the groove's range | `rigging_hardware` |

## 8. How the builder and the validator use this

- **Placement:** the builder offers only compatible ports while dragging, shows refusals with their reason, and fills
  in fasteners, seals and terminals as the connection forms.
- **Auto-routing:** a cable, hose or tube between two ports picks the class and size its ends need and its load
  requires, and routes it around geometry respecting its bend radius (18.4a); the player can override every choice.
- **The validator (18.4):**
  - every port lies on its family's surface with its normal outward;
  - every compatible pair across the catalogue mates with zero gap and zero overlap at every parameter combination it
    samples;
  - every incompatible pair refuses;
  - fasteners never collide with the part's own geometry.
