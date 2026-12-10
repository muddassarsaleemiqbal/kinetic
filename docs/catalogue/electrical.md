# Electrical distribution: conductors, connectors and routing

Power flows only through placed cables at real voltages (plan, 14.1). This page holds the conductors, their ends,
connectors and the routing parts shared by every spline (cables, hoses, tubes). Protection and switching are in
`electrical-protection.md`.

The design language for wiring (plan, 18.4a) is built into these families: real diameters, standard colours, looms
with tape or sleeve or conduit, clips at real spacing, grommets through panels, minimum bend radius, sag between clips,
and real terminals and connectors at the ends. A cable never passes through a part.

## Conductors

### `cable`: cable

- **Covers:** every insulated conductor: single-core vehicle wire (0.35 to 120 mm², ISO 6722-1 and SAE J1128), battery
  and starter cable (16 to 120 mm²), shielded high-voltage vehicle cable (orange, 600 V and 1,000 V), flexible
  multi-core cords and power cables (2 to 61 cores, for example 5G2.5 and 5G120), single-core generator cables (120 to
  240 mm²), flat twin-and-earth and armoured fixed cables for buildings, PV cable (EN 50618), welding and jump-lead
  cable (class 6), twisted pairs for buses, screened signal cable, coaxial cable.
- **Parameters:** conductor size (IEC 60228) and class; core count and arrangement (twisted pairs, screens); insulation
  and sheath (PVC, XLPE, silicone, EPR rubber, PUR); temperature class (ISO 6722-1 A to H); voltage rating; colour code
  per core; route (a spline with clips); installation method (the reference methods of IEC 60364-5-52: in conduit,
  clipped direct, on a tray, buried, in insulation), which sets its current capacity; details (optional): conductor
  size, insulation and its temperature, installation method, grouping, ambient temperature.
- **Stretch and snap:** length and route are free; conductor sizes snap to IEC 60228 (or AWG); outside diameter
  follows the conductor, insulation and sheath and never scales; bend radius is held at the cable's minimum (about 4
  to 10 × diameter by type).
- **Presets (63):** the IEC 60228 series in vehicle wire, 35 mm² battery cable, 50 mm² high-voltage shielded, H07RN-F
  5G2.5, 5G16, single-core 120 mm² and 240 mm² flexible, twin and earth 2.5 mm², armoured 3-core 6 mm² (buried), PV
  cable 6 mm², CAN twisted pair, RG-58-class coax, 4-core screened sensor.
- **Options:** fire-resistant; oil-resistant sheath; UV-resistant; armour.
- **Interfaces:** ends take `cable_terminal`, `connector` cavities or `connector_power`; route held by
  `route_support`; inside `harness_covering`.
- **Simulation:** each conductor's resistance from length, size and temperature; I²R heating with cooling by its
  insulation and bundle; insulation ageing and melting, short circuits to neighbours and to earth when chafed or
  burnt; voltage drop; capacitance and inductance for AC and signals; cut by sharp edges and crushes. Current capacity
  and voltage drop by installation method are validated against the tables of IEC 60364-5-52 (plan, 24.1).
- **Look:** real diameter and colour, print on the insulation in our typeface (size and class), smooth curves with sag,
  glow in the flow view by temperature.
- **Use:** auto-routed between two ports or drawn by hand; cut and crimped; repaired with a butt splice.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

### `cable_terminal`: terminal and lug

- **Covers:** crimped ring and fork terminals, blade and receptacle terminals (ISO 8092 sizes), bullet terminals,
  ferrules (DIN 46228), compression lugs (DIN 46235, 10 to 630 mm²), battery terminal clamps (EN and SAE posts),
  butt splices and solder sleeves.
- **Parameters:** type; conductor range; stud or tab size; plating (tin, silver); insulation (none, PVC, heat-shrink).
- **Stretch and snap:** sized by conductor and stud; snaps to the series.
- **Presets (40):** ring M6 for 16 mm², M8 for 35 mm², M10 for 50 mm², 6.3 mm receptacle, battery clamp positive and
  negative, 120 mm² M12 lug, ferrule 2.5 mm².
- **Options:** heat-shrink boot; colour.
- **Interfaces:** crimped to a `cable`; `E-STUD`, `E-POST`, `E-BLADE`, `E-TERM` to devices.
- **Simulation:** contact and crimp resistance; a poor crimp or a loose nut heats, arcs and fails (17.6a); corrosion
  with moisture and dissimilar metals.
- **Look:** crimp marks, tinned copper, coloured boots, nut and washer on the stud.
- **Use:** crimped with the matching crimper; nut torqued with a spanner.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

## Connectors

### `connector`: multi-pin connector

- **Covers:** sealed and unsealed multi-pin connectors for vehicle and machine harnesses: 1 to 154 cavities in one or
  several blocks, on ISO 8092 terminal sizes, keyed A to D, with locking levers and secondary locks; inline and
  device-mounted; panel bulkhead connectors.
- **Parameters:** cavity count and arrangement; terminal sizes; sealing (none, IP67, IP6K9K); coding; mounting (inline,
  flange, PCB header on a device); backshell and boot.
- **Stretch and snap:** cavity count is a whole number; the housing grows by rows and columns at the terminal system's
  pitch; never scaled.
- **Presets (24):** 2-pin sensor, 3-pin sensor, 6-pin, 12-pin inline, 48-pin and 96-pin controller headers, 16-pin
  diagnostic connector (SAE J1962), 9-pin heavy-vehicle diagnostic (SAE J1939-13), 12-way bulkhead.
- **Options:** terminating resistor insert (CAN); blind plugs in unused cavities.
- **Interfaces:** `E-CONN` housings mate; each cavity holds a `cable` end (`S-PIN`, `D-*` or power).
- **Simulation:** each pin's contact resistance; water ingress in unsealed or damaged connectors gives intermittent
  faults and corrosion; fretting under vibration; a connector half-latched opens on bumps.
- **Look:** moulded housings in our palette (black, grey, blue, by function), seals, wire colours entering in order,
  locking lever.
- **Use:** unplugged by pressing its lock; pins probed with a meter (`tools.md`).
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `connector_power`: vehicle power connector

- **Covers:** high-voltage two-pole and three-phase connectors with interlock loops and shields (orange), genderless
  DC power connectors (50 to 350 A), trailer sockets and plugs (ISO 1724, ISO 11446-1, ISO 1185, ISO 3731, ISO 12098,
  ISO 7638), agricultural sockets (the ISO 11783-2 ISOBUS implement connector carrying power and CAN, the ISO 12369
  three-pole 12 V auxiliary socket), PV connectors (IEC 62852), auxiliary power sockets (12 V accessory sockets, USB
  supplies).
- **Parameters:** standard; current rating; pole count; mounting (panel, inline, device); cover.
- **Stretch and snap:** snaps to the standard's form; there are no free sizes.
- **Presets (17):** HV 2-pole 250 A, HV 3-phase motor connector, DC 175 A genderless, ISO 11446 13-pin socket and plug,
  ISO 12098 15-pin, ISO 7638, ISOBUS implement connector, three-pole auxiliary socket, PV connector pair, 12 V
  accessory socket, USB-C supply.
- **Options:** sprung cover; parking socket.
- **Interfaces:** `E-PWR` or `E-TRL` mating; `cable` terminations inside.
- **Simulation:** contact resistance and heating; interlock loop opens before the power contacts break (the system
  must open its contactors first); a trailer plug's pins each carry their circuit.
- **Look:** orange for high voltage, black trailer sockets with spring lids, pin numbers moulded.
- **Use:** plugged by hand (trailers); unplugged only isolated (high voltage).
- **Vehicles:** SUV, SC, PU (trailer socket), TL, CR, TR, FT, FI, CP, MK.
- **Phase:** 2 A.

### `adapter_elec`: electrical adapter

- **Covers:** real adapters: harness adapters between connector families, trailer socket adapters (7-pin to 13-pin),
  mains adapters where the standards allow, test breakout boxes.
- **Parameters:** the two interfaces; length of lead.
- **Stretch and snap:** lead length free; interfaces snap to their standards.
- **Presets (8):** 13-pin to 7-pin trailer, 16-pin breakout box, IEC 60309 16 A to household.
- **Options:** none.
- **Interfaces:** its two interfaces.
- **Simulation:** adds resistance and a failure point; refuses adaptations the standards forbid (a 400 V plug cannot
  become a household plug).
- **Look:** moulded adapter in its standards' colours.
- **Use:** fitted by hand.
- **Vehicles:** wherever needed.
- **Phase:** 2 B.

## Routing

### `harness_covering`: loom covering

- **Covers:** what bundles cables into looms: harness tape (PVC, fleece, cloth), braided sleeving, corrugated conduit
  (split and closed, NW 7 to NW 48), heat-shrink tube, spiral wrap, fire sleeve, abrasion sleeves for hoses.
- **Parameters:** type; size (follows the bundle it covers); colour; coverage (full or spot taped).
- **Stretch and snap:** follows any bundle; conduit sizes snap to their nominal widths; tape wraps at its real pitch.
- **Presets (10):** fleece tape, PVC tape, NW 10, NW 17 and NW 23 conduit, braided sleeve 10 to 40 mm, hose abrasion
  sleeve.
- **Options:** branch moulding (Y-pieces); end caps.
- **Interfaces:** around `cable` and `hose` routes.
- **Simulation:** protects against abrasion and heat; adds mass; changes bundle cooling (tighter bundles run hotter).
- **Look:** clean wraps, conduit ribs, branch points with tape transitions.
- **Use:** generated around a routed bundle; opened to repair a wire.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `route_support`: clip, clamp and grommet

- **Covers:** the one set of supports for every spline: P-clamps (rubber-lined), fir-tree and edge clips, stud clips,
  cable ties with bases, saddle clamps, DIN 3015 tube clamps (light, heavy, twin), hose guides, grommets through panels,
  cable glands, cable trays and ladders for installations.
- **Parameters:** type; size (follows what it holds); fixing (screw, weld stud, push-in, edge); material.
- **Stretch and snap:** sized by the bundle or tube; placed along a route at the real spacing for its type (about 150
  to 300 mm for vehicle harnesses, by tube size for hydraulic lines); trays stretch freely in length.
- **Presets (24):** P-clamp 6 to 50 mm, edge clip, fir-tree clip, cable tie 4.8 mm, DIN 3015 twin clamp 12 mm, grommet
  20 mm, cable gland M20 to M63, cable tray 100 to 600 mm.
- **Options:** rubber or plastic lining; stainless.
- **Interfaces:** `M-BOLT`, weld studs, panel holes; holds `cable`, `hose`, `tube`.
- **Simulation:** fixes the route against vibration; a missing clip lets a line chafe and fail (as real ones do); a
  missing grommet cuts a cable at a panel edge.
- **Look:** consistent clip shapes across the catalogue, rubber linings, ties trimmed flush.
- **Use:** auto-placed at real spacing when routing; moved by hand.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

### `cable_carrier`: cable and hose carrier

- **Covers:** articulated energy chains for cables and hoses on moving machinery (telescopic booms, sliding cabs,
  outriggers), festoon systems.
- **Parameters:** inner width and height; bend radius; travel; link material.
- **Stretch and snap:** travel stretches freely (link count follows at its pitch); inner sizes snap to series.
- **Presets (4):** 45 × 50 mm chain, 100 × 80 mm chain, festoon trolley.
- **Options:** separators; covers.
- **Interfaces:** `M-BOLT` ends; holds `cable` and `hose`.
- **Simulation:** links articulate as a chain body; overbending breaks contents' insulation.
- **Look:** link chain rolling over itself.
- **Use:** contents replaced by opening the links.
- **Vehicles:** CR, EX (option), TH, W.
- **Phase:** 5 B.

### `reel`: cable and hose reel

- **Covers:** spring and motor-driven reels for cables and hoses: telescopic boom hose and cable reels, air and fuel
  hose reels, extension lead reels, cable drums for generator cable sets.
- **Parameters:** drum diameter and width (follow the cable or hose and length); drive (spring, motor, manual crank);
  slip ring (for cables) or rotary joint (for hoses).
- **Stretch and snap:** drum width and diameter stretch freely; minimum drum diameter respects the line's bend radius.
- **Presets (6):** boom hose reel, boom cable reel with slip ring, 25 m air hose reel, 50 m extension reel, 400 A
  cable drum.
- **Options:** level winding guide.
- **Interfaces:** `M-BOLT` frame; `slip_ring` or rotary joint; line ends.
- **Simulation:** line pays out and winds with real length; coiled cable heats more than uncoiled (derating).
- **Look:** drum with wound turns visible, spring cover.
- **Use:** paid out by hand or retracted.
- **Vehicles:** CR, G250 (cable set), MK, W.
- **Phase:** 5 B.
