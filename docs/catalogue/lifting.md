# Lifting and working tools

Booms, winches, ropes, hooks and rigging, and the tools that dig, push, grab and lift. A crane boom is a sub-assembly
of `telescopic_section` modules, the cylinders that extend them and the ropes that run over its sheaves. A hook block
is a sub-assembly of sheaves, a hook and side plates. An excavator's bucket hangs on a quick coupler through a real pin
pattern, so buckets, hammers and grapples swap as they do on a real machine. Rated loads follow EN 13000 (mobile
cranes), EN 13001 (crane design), EN 474 (earth-moving machinery) and the rope and chain standards in
`connections.md`, section 6.

### `telescopic_section`: telescopic boom section

- **Covers:** box sections that slide inside each other: crane boom base, intermediate and tip sections (with the head
  and its sheaves on the tip), outrigger beams and boxes, telescopic handler booms, aerial platform booms, telescopic
  masts. Mobile crane booms run from about 20 m (25 t cranes) to 60 m (100 t cranes) in four to seven sections.
- **Parameters:** profile (rectangular, hexagonal, oval, U-shaped bottom); section width, height and length; wall
  thickness of top and bottom plates and webs; steel grade (S700 to S1100 high-strength steel per EN 10149-2 and EN
  10025-6); slide pads (positions, material); head (sheave count and diameter, for the tip); pinning points (for
  pinned telescoping systems).
- **Stretch and snap:** width, height and length stretch freely; each section nests inside its parent with real
  clearance for its slide pads, so the next section is generated to fit; wall thickness snaps to plate sizes; sheave
  diameters follow the rope (D/d at least 18 to 20 per ISO 16625 and EN 13001-3-2).
- **Presets (10):** 60 t crane boom set (base, 4 intermediate, tip with 4-sheave head, total 48 m), 25 t crane boom set,
  telehandler boom, outrigger beam 5 m with box, aerial platform section.
- **Options:** jib attachment points; boom-tip camera bracket; slide pad wear indicators.
- **Interfaces:** offers `M-PIN` pivot at its root (base section) and cylinder anchors; accepts the next section inside
  it with slide pads; offers `R-SHEAVE` heads and the hook block's rope; accepts `cable_carrier` or `reel` for its
  cables.
- **Simulation:** each section is a beam in the multibody solver with bending and torsion; slide pad friction and play;
  deflection under load (a real boom bends visibly); local buckling and failure at the weakest section when overloaded
  beyond its rated chart; the load chart comes from the simulated structure, not from a table.
- **Look:** painted boxes with section numbers, slide pads, rope over the head sheaves, wear on pads.
- **Use:** extended by `cylinder_hydraulic` and rope systems; checked against the load moment limiter on `screen`.
- **Vehicles:** CR (boom, outriggers), BH, TH, W (port cranes).
- **Phase:** 5 A.

### `winch_drum`: winch and drum

- **Covers:** winches from 12 V recovery winches (4 to 9 t line pull) to crane hoist winches (6 to 12 t per line,
  hydraulic motor with planetary gearing and spring-applied brake), anchor windlasses (with gypsy), capstans,
  tow winches.
- **Parameters:** drum diameter, length and flange height; rope diameter and grooving (plain, helical, parallel
  counter-grooving for multi-layer spooling); drive (`motor_hydraulic`, `motor_dc`, PTO shaft) through its own
  gear train (a `gearbox_planetary` module or built-in spur reduction); brake; free-spool clutch; layer count; level
  wind.
- **Stretch and snap:** drum diameter and length stretch freely within the rope's D/d minimum; capacity follows from
  rope diameter, drum length and layers; rope sizes snap to the rope series.
- **Presets (8):** 12 V recovery winch 4.5 t, crane main hoist winch, crane auxiliary winch, anchor windlass with
  gypsy, tow winch, capstan.
- **Options:** gypsy for chain; rope tensioner; drum rotation sensor (`sensor_speed`); limit switches (overhoist and
  last-layer).
- **Interfaces:** accepts a drive at `M-FLANGE` or `M-SPLINE`; offers `R-ROPE` or `R-CHAIN` (gypsy) to the rope;
  accepts `M-BOLT` mounting.
- **Simulation:** line pull falls with each layer; brake holds or slips by torque; rope spooling by layer with
  crossovers; bird-caging and crushing when spooled slack or unevenly; hoist speed from the motor's flow.
- **Look:** drum turning with rope laying across it layer by layer, brake and motor visible.
- **Use:** run from a lever or controller; rope spooled under tension.
- **Vehicles:** CR (main and aux hoist), PU (recovery winch option), BT (windlass), W.
- **Phase:** 5 A.

### `rope`: wire rope and fibre rope

- **Covers:** steel wire ropes (EN 12385-4: 6 × 36 and rotation-resistant 35 × 7 classes, 6 to 32 mm), synthetic
  ropes (HMPE, polyester, nylon), recovery ropes (kinetic and static), mooring lines, winch lines, guy and fixed ropes.
- **Parameters:** construction class; diameter; grade (1770, 1960 N/mm²); length; terminations (thimble eye with
  ferrule, wedge socket, poured socket, swaged fitting, spliced eye, button end).
- **Stretch and snap:** length free; diameter snaps to the series; strength, mass and stiffness follow construction
  and diameter.
- **Presets (14):** 19 mm rotation-resistant hoist rope 300 m (crane), 13 mm aux rope, 9 mm winch rope, 10 mm HMPE
  winch line, 24 mm kinetic recovery rope, 16 mm mooring line, 6 mm guy wire.
- **Options:** lubricant; protective sleeve.
- **Interfaces:** `R-ROPE` at each termination; `R-SOFT` for fibre eyes; runs over `R-SHEAVE`.
- **Simulation:** rope dynamics (segments with axial stiffness, no compression); breaking load per standard; wear per
  bending cycle over sheaves (the D/d ratio matters); broken wires accumulate and show; kinks; synthetic ropes store
  energy (snap-back is dangerous); stretch per material.
- **Look:** strands visible, sheen of lubricant, wear and broken wires, eye terminations.
- **Use:** reeved by the player through sheaves (the parts of line chosen); inspected; replaced on discard criteria
  (ISO 4309).
- **Vehicles:** CR, PU (winch), BT, W.
- **Phase:** 5 A.

### `chain_lifting`: lifting and load chain

- **Covers:** grade 80 and 100 lifting chains (EN 818-2, 6 to 22 mm), anchor chain (stud-link and studless), lashing
  chain, chain sling assemblies (with `sling`).
- **Parameters:** grade; nominal size; length; end fittings.
- **Stretch and snap:** length snaps to whole links; size to the series.
- **Presets (8):** G80 8 mm, G80 13 mm, G100 10 mm, anchor chain 8 mm and 10 mm, lashing chain 10 mm.
- **Options:** shortening clutches.
- **Interfaces:** `R-CHAIN` with `R-HOOK` fittings; gypsy on `winch_drum`.
- **Simulation:** links as a chain of rigid bodies or a compact rope model at range; working load limit by grade and
  angle; stretched links show overload; wear at link contacts.
- **Look:** links with grade marks.
- **Use:** measured with a gauge; discarded at 10% wear or stretch.
- **Vehicles:** CR, BT, TL, TH, W.
- **Phase:** 5 B.

### `sheave`: sheave

- **Covers:** rope sheaves on booms, hook blocks, mast tops and fixed anchors: cast or machined steel, nylon (cast
  polyamide) sheaves; snatch blocks; fairleads (roller and hawse).
- **Parameters:** root diameter; groove for the rope diameter; bearing (`bearing_rolling` built in); material; side
  plates (for snatch blocks and fairleads).
- **Stretch and snap:** diameter stretches freely above the rope's minimum D/d; the groove snaps to the rope.
- **Presets (8):** 500 mm boom-head sheave for 19 mm rope, 400 mm hook block sheave, snatch block 8 t, roller fairlead,
  hawse fairlead.
- **Options:** rope guard.
- **Interfaces:** offers `R-SHEAVE`; accepts an axle at `M-PIN` or `M-BEARING`.
- **Simulation:** sheave friction and bearing drag (efficiency per sheave, about 0.98); rope wear by bending; seized
  bearings wear grooves.
- **Look:** turning sheave, rope in the groove, guard.
- **Use:** greased; groove gauged.
- **Vehicles:** CR, BT, PU (snatch block), TH, W.
- **Phase:** 5 A.

### `hook`: hook

- **Covers:** single and ramshorn hooks (DIN 15401, DIN 15402 shape families, 0.25 to 100 t), eye and clevis hooks for
  slings and chains (EN 1677), tow and recovery hooks, swivels.
- **Parameters:** working load limit; type; latch; swivel (with thrust bearing).
- **Stretch and snap:** snaps to the hook's size table; the shape scales with the rating and never stretches freely.
- **Presets (10):** 60 t crane hook (for the hook block), 10 t single hook for the aux line (overhaul ball), 6 t eye
  hook G80, clevis hook 8 mm, swivel hook 3 t.
- **Options:** safety latch; overhaul ball (a `counterweight` sub-part); swivel lock.
- **Interfaces:** offers `R-HOOK` to slings and rigging; accepts its block or rope at `M-PIN` or `R-ROPE`.
- **Simulation:** strength with plastic opening before failure (a hook opened 5% is scrap); latch keeps slings in;
  swivel spin.
- **Look:** forged hook with WLL marking in our style, yellow latch.
- **Use:** inspected for opening and cracks.
- **Vehicles:** CR, PU, TL, TH, W.
- **Phase:** 5 A.

### `rigging_hardware`: rigging hardware

- **Covers:** shackles (bow and dee, EN 13889 and US federal shape families, 0.5 to 85 t), master links, eye bolts and
  nuts (DIN 580/582), swivels, turnbuckles, wire rope clips (EN 13411-5), thimbles, spreader and lifting beams.
- **Parameters:** type; working load limit; pin type (screw or bolt and nut); span (beams).
- **Stretch and snap:** snaps to size tables; spreader beams stretch in span, their section follows the load.
- **Presets (12):** shackle 4.75 t, 8.5 t, 17 t; master link set; eye bolt M20; turnbuckle; 4 m spreader beam 10 t.
- **Options:** safety pin.
- **Interfaces:** `R-HOOK` and `R-SOFT` eyes; `M-BOLT` for eye bolts.
- **Simulation:** strength; side loading lowers a shackle's capacity; an unmoused screw pin backs out.
- **Look:** forged shapes, colour-coded WLL tags.
- **Use:** rigged by the player.
- **Vehicles:** CR, PU, W.
- **Phase:** 5 B.

### `sling`: sling

- **Covers:** flat and round polyester slings (EN 1492-1/-2, colour by WLL), wire rope slings (EN 13414), chain slings
  of 1 to 4 legs (EN 818-4), endless slings.
- **Parameters:** type; working load limit; length; legs; end fittings.
- **Stretch and snap:** length free; WLL snaps to the colour series (violet 1 t, green 2 t, yellow 3 t, grey 4 t, red 5
  t, ...).
- **Presets (10):** round slings 1 to 10 t, 4-leg chain sling 8 mm, wire sling 13 mm 3 m.
- **Options:** protective sleeves; soft corners.
- **Interfaces:** `R-SOFT` or `R-CHAIN` with `R-HOOK` fittings.
- **Simulation:** load by angle (mode factors per EN 13414 and EN 818-4); cuts on sharp edges; ultraviolet ageing.
- **Look:** colour-coded webbing with labels in our design.
- **Use:** chosen and rigged by the player for each lift.
- **Vehicles:** CR, W.
- **Phase:** 5 B.

### `ground_pad`: outrigger pad and mat

- **Covers:** outrigger floats on cranes and excavators, crane mats (timber, composite, steel), cribbing, wheel chocks.
- **Parameters:** outline (round, square); size; material; thickness.
- **Stretch and snap:** outline and size stretch freely; thickness snaps to stock.
- **Presets (6):** crane float 600 mm, outrigger mat 1.2 × 1.2 m composite, timber mat, chock pair.
- **Options:** handles; carry brackets.
- **Interfaces:** accepts an outrigger jack's `M-PIN` ball; rests on terrain (terramechanics, ground bearing pressure).
- **Simulation:** spreads load by area; sinks in soft ground by terramechanics; a pad on a void fails.
- **Look:** float with rim, scuffed mats.
- **Use:** placed by the person before setting up.
- **Vehicles:** CR, EX (dozer blade), PU (chocks), BH, TH, W.
- **Phase:** 5 A.

### `bucket`: bucket

- **Covers:** excavator and backhoe buckets (digging, trenching, ditching, tilting, riddle; 0.1 to 3 m³, rated to ISO
  7451), loader buckets (general purpose, rock, light material and high tip, 0.3 to 6 m³ rated to ISO 7546), 4-in-1
  multipurpose loader buckets (a clamshell front opened by its own cylinders), skeleton buckets.
- **Parameters:** width; capacity (SAE J296 / ISO 7451 rated heaped); profile; wall and cutting edge thickness;
  hanger (pin pattern for direct mounting or a quick coupler wedge pattern); teeth (`ground_engaging_tool`).
- **Stretch and snap:** width and profile stretch freely; capacity follows; the hanger snaps to the machine's pin
  pattern (pin diameter, centres, ear width).
- **Presets (11):** 20 t excavator digging bucket 1,000 mm 0.9 m³, trenching 600 mm, ditching 2,000 mm, tilt bucket,
  riddle bucket, backhoe bucket 600 mm, loader bucket 2.5 m³, wheel loader general-purpose bucket 3.0 m³, 4-in-1
  backhoe loader bucket 1.0 m³, tractor front loader bucket 2.0 m.
- **Options:** side cutters; wear strips; wear plate liners (400 to 500 HBW).
- **Interfaces:** offers the hanger: `M-PIN` pattern for direct pinning or the coupler wedge for `quick_coupler`;
  accepts `ground_engaging_tool` on its edge.
- **Simulation:** soil cutting forces by the terramechanics model (plan, section 8.4; soil cutting by blade and tooth),
  fill and spill of soil particles; wear of edge and teeth; overloading cracks the shell.
- **Look:** welded bucket with real thickness, worn edge and teeth, soil inside.
- **Use:** dig, carry, dump.
- **Vehicles:** EX, FT, BH, WL, TH, W.
- **Phase:** 5 A.

### `ground_engaging_tool`: teeth and cutting edges

- **Covers:** bucket teeth and adapters, cutting edges (bolt-on and weld-on), side cutters, ripper shanks and tips,
  grader blade edges.
- **Parameters:** system size (tooth adapter class by machine weight); profile (general, penetration, abrasion); pin
  retention.
- **Stretch and snap:** tooth sizes snap to the system; edges stretch in length and snap in thickness.
- **Presets (6):** 20 t class tooth set, cutting edge 1,000 mm, ripper shank, side cutter pair.
- **Options:** none.
- **Interfaces:** accepts the parent's adapter; a **service insert** of the `bucket`, `blade` or ripper that carries
  it: never placed loose, chosen on the parent's card in the builder (profile: general, penetration, abrasion or
  twin-point; edge: bolt-on reversible or weld-on; hardness 400 to 500 HBW) and swapped on foot.
- **Simulation:** penetration force by profile and wear (a penetration tooth digs hard ground with less force but wears
  through sooner in abrasive sand; an abrasion tooth carries more wear metal and blunts slower); tooth breaks under
  shock; a worn-through adapter loses its tooth.
- **Look:** cast teeth with wear blunting.
- **Use:** knocked off and on with pins.
- **Vehicles:** EX, BH, WL, DZ.
- **Phase:** 5 B.

### `blade`: dozer blade

- **Covers:** dozer blades on excavators and crawler dozers (straight, semi-universal, universal and
  power-angle-tilt, with capacities rated to SAE J1265), snow ploughs (straight, V, angle), grader blades.
- **Parameters:** width; height; curvature; mounting (push frame with lift cylinder pins); edge.
- **Stretch and snap:** width, height and curvature stretch freely; pins snap.
- **Presets (7):** 20 t excavator dozer blade 2,500 mm, semi-universal blade 4 m³ (20 t dozer), straight
  power-angle-tilt blade (dozer), snow plough 2.4 m, V plough.
- **Options:** float mode (a valve mode on `valve_directional`).
- **Interfaces:** `M-PIN` to its arms; accepts `ground_engaging_tool` edges.
- **Simulation:** soil or snow pushing (terramechanics); stabilises when lowered as a jack.
- **Look:** curved mouldboard with a worn edge.
- **Use:** lowered and pushed.
- **Vehicles:** EX, PU (plough option), DZ, W.
- **Phase:** 5 A.

### `forks`: forks

- **Covers:** fork arms and carriages for forklifts, telehandlers and excavator pallet forks (ISO 2328 carriage
  classes), and bale spikes for loaders.
- **Parameters:** length; section; carriage class; rating.
- **Stretch and snap:** length free; section and class snap.
- **Presets (6):** class II forks 1,200 mm, telehandler carriage with forks 1,200 × 125 × 50 mm (4 t), excavator pallet
  forks 2 t, bale spike pair.
- **Options:** fork positioner.
- **Interfaces:** carriage hooks to ISO 2328 classes; or the coupler pattern.
- **Simulation:** bending; loads slide off when tilted.
- **Look:** tapered forks.
- **Use:** pallets lifted.
- **Vehicles:** EX, FT, WL, TH, W.
- **Phase:** 5 A.

### `quick_coupler`: attachment quick coupler

- **Covers:** excavator couplers (pin-grabber and wedge types; hydraulic with a safety lock to EN 474-1 annex), tilt
  rotators (as a sub-assembly of a coupler, slewing ring, motor and cylinders), and loader couplers: wheel loader
  hook-and-pin couplers (ISO 23727), skid-steer plates (ISO 24410), tractor front loader carriers, and telehandler boom
  heads with their carriage locks.
- **Parameters:** machine pin pattern (upper side, to the stick and link); attachment pattern (lower side); locking
  (mechanical, hydraulic with lock valve); hydraulic pass-through.
- **Stretch and snap:** patterns snap to pin diameter, centres and ear widths for the machine class.
- **Presets (8):** 20 t hydraulic pin-grabber, 20 t wedge coupler, 3 t mechanical coupler, backhoe rear coupler,
  wheel loader hydraulic coupler, skid-steer plate, tractor front loader carrier, telehandler carriage lock.
- **Options:** automatic hydraulic connection of attachment services.
- **Interfaces:** accepts the machine's `M-PIN` pattern; offers the attachment pattern; `F-PORT` lock line.
- **Simulation:** locking state (an unlocked coupler drops the bucket: the real hazard the safety lock prevents); wear
  play in pins.
- **Look:** coupler with locking pin indicator.
- **Use:** attachment changed from the seat.
- **Vehicles:** EX, FT, BH, WL, TH.
- **Phase:** 5 A.

### `grapple_clamshell`: grapple and clamshell

- **Covers:** sorting grapples, timber grapples, clamshell buckets (rope-operated and hydraulic), orange peel grabs.
- **Parameters:** jaw count and size; opening; rotation (hydraulic rotator); actuation (cylinders, rope).
- **Stretch and snap:** jaw size stretches freely; mounting snaps.
- **Presets (4):** 20 t sorting grapple, timber grapple, clamshell 0.5 m³.
- **Options:** rotator.
- **Interfaces:** coupler pattern or `R-HOOK` (rope clamshell); `F-PORT` services.
- **Simulation:** grip force from cylinders; loads slip by friction.
- **Look:** tines and cylinders.
- **Use:** grab and sort.
- **Vehicles:** EX, CR (rope clamshell), W.
- **Phase:** 6 C.

### `hydraulic_hammer`: hydraulic breaker

- **Covers:** hydraulic breakers for carriers of 1 to 40 t (impact energy 200 to 10,000 J).
- **Parameters:** carrier class; impact energy; blows per minute; flow and pressure; tool (moil, chisel, blunt).
- **Stretch and snap:** snaps to the carrier class.
- **Presets (3):** 20 t class breaker, 3 t class breaker.
- **Options:** auto-lube.
- **Interfaces:** coupler pattern; `F-PORT` pressure and return.
- **Simulation:** impacts fracture rock and concrete by energy; blank firing damages it; heat in the oil.
- **Look:** box housing with the tool pounding.
- **Use:** breaking.
- **Vehicles:** EX, BH.
- **Phase:** 6 C.

### `lifting_magnet`: lifting magnet

- **Covers:** electro-permanent and electromagnetic lifting magnets for scrap and plates.
- **Parameters:** diameter; power; type.
- **Stretch and snap:** diameter snaps to classes.
- **Presets (2):** 1 m scrap magnet, plate magnet 1 t.
- **Options:** battery backup.
- **Interfaces:** `R-HOOK` or coupler; `E-PWR`.
- **Simulation:** holding force by contact and flux; drops loads on power loss (unless electro-permanent).
- **Look:** disc with cable.
- **Use:** switched from the cab.
- **Vehicles:** EX, CR, W.
- **Phase:** 7 C.

### `load_restraint`: load restraint

- **Covers:** ratchet straps (EN 12195-2), lashing points and rails, cargo nets, load bars, tie-down rings, and
  container fixings (fixed and retractable spigots and twist-locks that engage ISO 1161 corner fittings at the ISO 668
  positions for 20, 30, 40 and 45 ft containers); a load is only secure when restrained by these.
- **Parameters:** type; lashing capacity (LC, daN); length; anchor type.
- **Stretch and snap:** length free; capacity snaps.
- **Presets (7):** 50 mm ratchet strap 2,500 daN, 25 mm strap, cargo net, floor track rail, D-ring 1 t, container
  spigot and twist-lock set.
- **Options:** edge protectors.
- **Interfaces:** `R-SOFT` to `lifting_point` or rails.
- **Simulation:** tension from the ratchet; loads shift when unrestrained or slack; straps cut on edges; a container
  sits on its spigots and lifts off them only if a twist-lock is left open.
- **Look:** coloured webbing with ratchets.
- **Use:** tightened by the person.
- **Vehicles:** PU, TL, CR, TR (container wagon), MK, W.
- **Phase:** 5 A.
