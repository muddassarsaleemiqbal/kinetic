# Body and glazing

Everything shaped on the body designer's surfaces (plan, section 16): skins, closures, glass, seals, grilles, mirrors
and wipers. None of these families has a fixed outline. The player draws the outline on a surface, and the family
builds the real part around it: flanges, hems, inner frames, seals, fasteners.

## Panels

### `panel_skin`: body panel

- **Covers:** any outer or inner body panel cut from a body designer surface: wings, roofs, quarter panels, bed sides,
  cab skins, cowlings, fairings, hull shells, bumpers' fascias, engine covers.
- **Parameters:** region on the surface (split lines drawn by the player); material and thickness (steel 0.6 to 1.2 mm,
  aluminium 0.9 to 2.0 mm, GFRP 2 to 5 mm, CFRP 1 to 3 mm, PP/TPO 2.5 to 3.5 mm); edge treatment per edge (flange
  in/out, hem to a neighbour, roll, open); panel gap to neighbours (3 to 5 mm on cars, larger on machines); character
  lines are the surface's creases.
- **Stretch and snap:** shape and outline follow the surface freely; thickness snaps to gauges or ply counts; flange
  widths and gaps stay real (10 to 15 mm flanges, 3 to 5 mm gaps) at any size.
- **Presets (14):** steel 0.7 mm skin, aluminium 1.0 mm bonnet skin, GFRP 3 mm cowling, PP bumper fascia, CFRP roof.
- **Options:** inner reinforcement (with `shell_frame`); sound-deadening layer; openings cut for lamps, grilles,
  handles, fillers and glass.
- **Interfaces:** `M-WELD` (spot), `M-BOND`, `M-RIVET`, `M-BOLT` and clips at real pitches to the structure.
- **Simulation:** a shell in the damage model: mass from area × thickness × density; dents, creases and tears by
  material; drag, lift and buoyancy from the surface (plan, 16.2).
- **Look:** paint layers (primer, base, clear) from the material library; panel gaps with rolled edges; dents and
  scratches by wear and damage.
- **Use:** drawn in the body designer; repaired by beating out, filling or replacing a panel.
- **Vehicles:** every vehicle with a body.
- **Phase:** 2 A.

### `bumper_beam`: bumper beam and crash box

- **Covers:** the structural beam behind a fascia: roll-formed steel B and hat sections, aluminium extrusions with crash
  boxes, pressed and chrome-plated steel bumpers of pickups, tubular off-road and truck bumpers.
- **Parameters:** span and sweep (follow the body); section; crash box length and section; material; mounting pattern
  to the rails; tow-eye boss.
- **Stretch and snap:** span, sweep and crash box length stretch freely; sections snap to their series.
- **Presets (6):** car aluminium beam with crash boxes, pickup pressed steel bumper, tubular bull bar, truck bumper.
- **Options:** chrome, painted or textured; step pads; winch mount (with `winch_drum`).
- **Interfaces:** `M-BOLT` to `chassis_rail` or `body_member`; `M-BOLT` for lamps and plates.
- **Simulation:** flexible member with progressive crush of the boxes (energy absorption).
- **Look:** chrome or paint, rubber step pads, fixing bolts behind the fascia.
- **Use:** the first part to meet a wall.
- **Vehicles:** PU, SUV, SC, CR, TL.
- **Phase:** 2 A.

### `shield`: heat shield, skid plate and splash guard

- **Covers:** pressed aluminised or stainless heat shields (embossed, single and double layer), skid plates (steel 3
  to 8 mm, aluminium), plastic splash shields and arch liners, truck and trailer mudguards and mudflaps.
- **Parameters:** outline or surface region; type; material and thickness; standoff from the hot or protected part;
  embossing pattern.
- **Stretch and snap:** outline stretches freely; embossing repeats at its pitch; thickness snaps to gauges.
- **Presets (10):** exhaust heat shield, sump skid plate, wheel-arch liner, truck mudguard, mudflap.
- **Options:** insulation layer; drain holes; spray-suppression flaps (on mudguards).
- **Interfaces:** `M-BOLT`, clips, `M-CLAMP`.
- **Simulation:** shell; blocks radiant heat in the thermal network; dents on rocks.
- **Look:** embossed dimples, aluminised sheen, discoloured by heat.
- **Use:** removed for service.
- **Vehicles:** PU, SUV, SC, CR, EX, TL, FT, FI.
- **Phase:** 2 A.

### `grille_vent`: grille, mesh and vent

- **Covers:** any opening with a pattern: radiator grilles, intake vents, bonnet louvres, guards over fans and belts,
  canopy air inlets, speaker grilles.
- **Parameters:** outline (drawn on a surface or a panel); pattern (honeycomb, slots, bars, louvres, woven or expanded
  mesh, perforation); pattern size and angle; frame profile; material.
- **Stretch and snap:** outline stretches freely; pattern cells repeat at their size and never stretch; a guard's
  openings are checked against the safety distances of ISO 13857.
- **Presets (12):** honeycomb grille, horizontal bar grille, woven mesh guard, louvred canopy vent, perforated plate.
- **Options:** chrome or black; acoustic louvres; insect mesh.
- **Interfaces:** clips or `M-BOLT` to a `panel_skin` opening.
- **Simulation:** flow restriction through the cooling pack (open area ratio); blocks debris; dents.
- **Look:** clean pattern edges meeting the outline, a moulded frame.
- **Use:** cleaned of leaves and snow, which really block airflow.
- **Vehicles:** PU, SUV, SC, CR, EX, G20, G250, G1M, W.
- **Phase:** 2 A.

### `plate_marking`: plate, badge and marking

- **Covers:** number plates, our own badges and lettering, vinyl decals of any outline, conspicuity tape (ECE R104),
  hazard chevrons, information plates (rating plates, warning labels).
- **Parameters:** outline; text in the shared typeface; colours; material (aluminium plate, acrylic, vinyl, retro-
  reflective film).
- **Stretch and snap:** outline and text stretch freely; number plates snap to the island's plate sizes.
- **Presets (10):** island number plate (front, rear), rating plate, warning label set, chevron panel.
- **Options:** illuminated surround; embossed.
- **Interfaces:** `M-BOLT`, adhesive.
- **Simulation:** reflective materials reflect headlights; tape adds no strength.
- **Look:** our own clean graphic style; no real brand names or logos.
- **Use:** the player adds names and markings.
- **Vehicles:** every vehicle.
- **Phase:** 2 B.

### `fabric_cover`: fabric cover and soft top

- **Covers:** tarpaulins, soft tops, tonneau covers, curtain sides, boat covers and biminis on frames.
- **Parameters:** outline over a frame or a body region; fabric (PVC-coated polyester, canvas, acrylic); fixings
  (eyelets, rope, buckles, poppers); frame bows (from `tube_drawn`).
- **Stretch and snap:** outline stretches freely; eyelets repeat at their pitch.
- **Presets (4):** pickup tonneau, trailer tarp, bimini.
- **Options:** zipped windows; roll-up sides.
- **Interfaces:** eyelets to hooks and rails.
- **Simulation:** cloth with wind loading and flapping; tears.
- **Look:** fabric weave, sagging between bows, stitched hems.
- **Use:** opened and rolled by hand.
- **Vehicles:** PU, TL, BT, FI.
- **Phase:** 5 C.

## Closures

### `closure_panel`: door, bonnet, tailgate and hatch

- **Covers:** every opening panel cut from a body: side doors (front-hinged, rear-hinged, sliding, gull-wing), bonnets,
  tailgates and liftgates, boot lids, fuel and charge flaps, access panels, canopy doors, aircraft doors and cowl
  flaps, boat hatches, building doors (`world.md`).
- **Parameters:** the opening's outline on the surface; type of motion; outer skin and inner panel (thickness,
  material); inner frame pattern; intrusion beam (doors); glass channel (doors with glass); panel gap; hinge line.
- **Stretch and snap:** outline and hinge line stretch freely; skin and inner thickness snap to gauges; gaps, hem
  flanges and seal channels stay real.
- **Presets (12):** front side door, rear side door, bonnet, tailgate, liftgate, fuel flap, canopy door, access panel.
- **Options:** frameless glass; power sliding; soft-close.
- **Interfaces:** `M-HINGE` to `closure_hinge`; `M-LATCH` for `latch`; `M-SEAL` for `seal_profile`; mounts for
  `window_regulator`, `handle_lock`, mirror and speakers.
- **Simulation:** a body on a hinge joint in the multibody solver, with its real mass and inertia; slams, sags on worn
  hinges, deforms in crashes; seals give closing force.
- **Look:** hemmed outer edge, inner panel with access holes and plugs, gap even all round when hung well.
- **Use:** opened by its handle, held by a check or strut, latched by geometry.
- **Vehicles:** PU, SUV, SC, CR, EX, HE, LA, BT, G20, G250, G1M, TR, FT, FI, BH, WL, AD, CP, W.
- **Phase:** 2 A.

### `closure_hinge`: closure hinge

- **Covers:** hinges for closures: pressed and forged door hinges, bonnet gooseneck and four-bar hinges, piano
  hinges, concealed hinges, heavy weld-on hinges for machine doors and canopies, lift-off hinges.
- **Parameters:** type; leaf size; pin diameter (6 to 30 mm); opening angle (stops); bolt pattern; material.
- **Stretch and snap:** leaf size and opening angle stretch freely; pin and bolt sizes snap to series.
- **Presets (8):** car door hinge, bonnet four-bar hinge, piano hinge (stretches to any length, knuckles at pitch),
  canopy door hinge.
- **Options:** integral check; detent.
- **Interfaces:** `M-HINGE` to body and closure.
- **Simulation:** revolute joint with friction, play growing with wear, stops.
- **Look:** pin and knuckles visible, bolt heads, paint chipped at stops.
- **Use:** greased; adjusted with shims to set gaps.
- **Vehicles:** every vehicle with closures, W.
- **Phase:** 2 A.

### `latch`: latch and lock actuator

- **Covers:** rotary door latches (two-stage, safety and full catch), bonnet latches with secondary safety catch,
  compression and cam latches for canopies and cabinets, T-handle and paddle latches, and the electric lock actuator
  as an option.
- **Parameters:** type; striker size; release inputs (inside handle, outside handle, key, cable, rod, electric
  release); load rating (car door latches to the longitudinal and transverse loads of UN ECE R11).
- **Stretch and snap:** sized by type and rating; positions are free.
- **Presets (8):** car door latch, bonnet latch, tailgate latch, compression latch, cam lock.
- **Options:** 12 V lock motor (central locking); child lock; electric release (with switch).
- **Interfaces:** `M-LATCH` with a striker; `M-BOLT`; link rods or cables (`control_cable`); `E-CONN`.
- **Simulation:** latches by geometry (the striker enters the claw); holds to its rating; a crash can open a weak
  latch.
- **Look:** real claw and pawl shapes, striker loop, rubber bumpers.
- **Use:** the person opens it with the handle; the actuator locks it from a controller.
- **Vehicles:** every vehicle with closures, W.
- **Phase:** 2 A.

### `handle_lock`: handle and lock cylinder

- **Covers:** outside pull, flush and lift handles, inside release handles, lock cylinders, canopy T-handles, grab
  handles on closures.
- **Parameters:** type; size; the outline on the panel; finish; link to the latch.
- **Stretch and snap:** grip length stretches freely within a hand's comfortable range (90 to 200 mm).
- **Presets (6):** pull handle, flush handle, inside lever, T-handle, recessed paddle.
- **Options:** illuminated; keyless sensor (with `sensor_presence`).
- **Interfaces:** `M-BOLT` on the closure; rod or cable to `latch`.
- **Simulation:** a lever with travel and return spring; breaks if forced.
- **Look:** satin, chrome or black finishes; the hand fits it.
- **Use:** the person pulls it.
- **Vehicles:** every vehicle with closures, W.
- **Phase:** 2 A.

### `gas_strut_stay`: gas strut, prop and check

- **Covers:** gas springs (extended force 50 to 2,500 N, strokes 40 to 600 mm) with ball sockets (DIN 71802) or eyes,
  prop rods, door check straps, lockable struts.
- **Parameters:** type; stroke; extended length; force; end fittings.
- **Stretch and snap:** stroke and length stretch freely within a gas spring's real ratio (extended length about 2 ×
  stroke + 50 mm); force snaps to 10 N steps.
- **Presets (6):** tailgate strut, bonnet strut, canopy strut, bonnet prop rod, door check.
- **Options:** locking; damping.
- **Interfaces:** `M-PIN` ball studs at both ends.
- **Simulation:** gas law force with temperature (weak in the cold, as real struts are), friction, leakage over years.
- **Look:** polished rod, black body, ball sockets.
- **Use:** replaced when the bonnet will not stay up.
- **Vehicles:** PU, SUV, SC, CR, EX, G20, G250, G1M, BT, FT, CP.
- **Phase:** 2 A.

## Glass and seals

### `glazing`: glazing of any outline

- **Covers:** every window: windscreens, side glass, backlights, sunroofs, quarter lights, cab windows, aircraft
  canopies and windscreens, boat windscreens, building windows (`world.md`).
- **Parameters:** outline on a flat or curved surface (drawn); glass type (laminated 4.5 to 6.8 mm windscreens per
  UN ECE R43, toughened 3.15 to 6 mm side glass, polycarbonate 3 to 8 mm, stretched acrylic for aircraft, insulated
  double glazing for buildings); tint and light transmission; ceramic frit band width; mounting (bonded, gasket set,
  framed in a channel); how it opens (fixed, drop with regulator, sliding, hinged, pop-out).
- **Stretch and snap:** outline and curvature are free; glass thickness and type snap to their series; the frit band,
  gasket and bond bead stay their real width at any size.
- **Presets (12):** car windscreen, door drop glass, rear quarter, backlight, cab-over windscreen, operator cab front,
  aircraft windscreen, boat screen, building pane.
- **Options:** heated (printed elements or wires); antenna print; acoustic interlayer; sun visor band.
- **Interfaces:** `M-BOND` (urethane bead) or `M-SEAL` (gasket) to an opening; regulator clamps.
- **Simulation:** shell; toughened glass shatters into small pieces, laminated glass cracks and holds; heated glass
  clears frost and draws current; light transmission feeds the renderer.
- **Look:** frit dots at the edge, real thickness at edges, reflections and tint; cracks spread from impacts.
- **Use:** drawn on a body; replaced when broken.
- **Vehicles:** every vehicle with a cab, W.
- **Phase:** 2 A.

### `window_regulator`: window regulator

- **Covers:** cable and scissor regulators for drop glass, with crank handle or a 12/24 V motor.
- **Parameters:** travel (follows the glass); type; drive (manual or electric); motor rating.
- **Stretch and snap:** travel and rail length stretch freely with the glass.
- **Presets (3):** cable electric, scissor manual, sliding window guide.
- **Options:** anti-trap (current sensing in the controller).
- **Interfaces:** `M-BOLT` to the door inner; clamps to the glass; `E-CONN`.
- **Simulation:** motor through gearing and cable; stalls at the ends and draws stall current; freezes in ice.
- **Look:** cable drums and rails visible inside the door when its card is off.
- **Use:** driven by a switch through a controller or relay.
- **Vehicles:** PU, SUV, SC, CR, EX.
- **Phase:** 2 A.

### `seal_profile`: seal and edge profile

- **Covers:** extruded EPDM and TPV profiles along any edge loop: door and boot seals (bulb on clip-on channel), glass
  run channels, glazing gaskets (H and lock-strip), hatch seals, edge trims, belt-line wipers.
- **Parameters:** the edge loop; profile (from the library or drawn); grip range; compression; colour.
- **Stretch and snap:** follows any loop; corners are moulded or mitred; the profile's section stays its real size.
- **Presets (10):** door bulb seal, glass run channel, H gasket, edge trim, compression hatch seal.
- **Options:** flocked; steel-cored grip.
- **Interfaces:** `M-SEAL` on a flange or channel.
- **Simulation:** closing force from its compression, water and air sealing, wind noise when worn, hardens with age
  and cold.
- **Look:** matte rubber with moulded corners and a clean join.
- **Use:** replaced when it leaks.
- **Vehicles:** every vehicle with closures, W.
- **Phase:** 2 A.

## Mirrors and wipers

### `mirror`: mirror

- **Covers:** exterior mirrors on doors and stalks, truck and machine mirror arms with the classes of UN ECE R46 (II
  main, IV wide angle, V close-proximity, VI front), interior mirrors.
- **Parameters:** glass outline and size; curvature (flat, convex radius 1,200 to 1,800 mm, aspheric); housing shape;
  arm geometry; adjustment (manual, electric); heating; folding.
- **Stretch and snap:** glass outline, housing and arm stretch freely; the field of view is checked against ECE R46 and
  shown in the builder.
- **Presets (6):** car door mirror, pickup towing mirror, truck class II + IV head, class V kerb mirror, interior
  mirror.
- **Options:** integrated indicator (with `lamp`); auto-dimming; camera instead (with `camera`).
- **Interfaces:** `M-BOLT`; `E-CONN` for motors and heating.
- **Simulation:** a real mirror rendered by the renderer's reflection; folds on impact (spring detent); vibrates on
  stiff arms.
- **Look:** housing in body colour or black, glass edge, adjustment joint.
- **Use:** adjusted by hand or switch; the person sees in it.
- **Vehicles:** PU, SUV, SC, CR, EX, TR, BT, FT, BH, WL, AD, TH.
- **Phase:** 2 A.

### `wiper_system`: wiper

- **Covers:** wiper arms and blades (300 to 1,100 mm), linkages (tandem, opposed, pantograph for trucks), motors
  (12/24 V, two-speed and park), rear and headlamp wipers, aircraft and boat screen wipers.
- **Parameters:** blade length; arm length and pivot positions; sweep angle; linkage type; motor rating.
- **Stretch and snap:** arm, blade length and pivots stretch freely; the swept area is drawn on the glass; blades snap
  to the real 25 mm length steps.
- **Presets (5):** car tandem, opposed, truck pantograph, rear wiper, boat straight-line.
- **Options:**
  - heated park; rain-sensing (with `sensor_presence`);
  - **service insert, the blades** (chosen here, swapped on foot): frame, flat beam or hybrid; rubber (natural,
    graphite-coated for less chatter, silicone for longer life); winter blades with a boot that keeps ice out of the
    frame. Each changes the wiped quality, chatter, icing and life; the length snaps to its 25 mm steps.
- **Interfaces:** `M-BOLT` pivots; `E-CONN` motor.
- **Simulation:** motor torque through the linkage against friction on wet or dry glass (dry glass loads the motor);
  clears water and snow from the glass in the renderer.
- **Look:** linkage visible under the scuttle, blade rubber wearing.
- **Use:** blades replaced as they smear.
- **Vehicles:** PU, SUV, SC, CR, EX, TR, BT, FT, BH.
- **Phase:** 2 A.

### `washer_system`: washer reservoir and jets

- **Covers:** washer reservoirs (2 to 10 L), electric washer pumps, hoses, jets (fan or fluidic) and headlamp
  washers.
- **Parameters:** reservoir shape (fitted to space, as `tank_liquid`); pump rating; jet positions and aim.
- **Stretch and snap:** reservoir shape and jet positions are free.
- **Presets (3):** car washer, truck washer, headlamp washer.
- **Options:** heated jets; level sensor.
- **Interfaces:** `F-SPIGOT` hoses; `E-CONN`.
- **Simulation:** fluid level, pump flow, spray hitting the glass in the renderer; water freezes, screen wash does not
  until its rated temperature.
- **Look:** translucent reservoir with level visible.
- **Use:** filled at the filler cap.
- **Vehicles:** PU, SUV, SC, CR, EX, TR.
- **Phase:** 2 B.
