# Cab and interior

Seats, restraints, trim and interior fittings. The person sits only on a placed seat, is restrained only by a placed
belt, and sees out only through placed glazing. Controls are in `controls.md`; heating and ventilation modules in
`thermal.md`. Interior trim is drawn on the body designer's inner surfaces like the outer skin.

### `seat`: seat

- **Covers:** driver and passenger seats (manual and powered, with height, slide, recline, lumbar), bench seats, rear
  folding seats, suspension seats for trucks and machines (mechanical and air, 80 to 120 mm travel), aircraft and
  helicopter crew seats (energy-absorbing), operator seats with armrest controls, saddles and jump seats.
- **Parameters:** type; width and depth (outline); back height; frame and anchorage; adjustments (each with its
  mechanism: manual lever or `actuator_electric`); suspension (`spring_mechanical` or `air_spring` with a
  `damper`); heating (`heater_electric`), ventilation (`blower`); trim material.
- **Stretch and snap:** width, depth, back height and bolsters stretch freely; anchorages snap to the ECE R14 and R17
  anchorage spacing; rails and adjusters keep their real sizes.
- **Presets (9):** pickup front bench 40/20/40, SUV powered front seat, SUV rear 60/40 bench, sports bucket seat,
  truck air-suspension seat, excavator operator seat with armrest consoles, helicopter crew seat, light aircraft seat,
  boat helm seat.
- **Options:** armrests (with consoles for `control_stick` and `push_button`); headrest; integrated belt.
- **Interfaces:** offers anchorages for `seat_belt`; accepts `M-BOLT` to the floor at four points; accepts `E-CONN`
  for powered functions; offers a console mounting for controls.
- **Simulation:** the person's body sits in it (pose from the seat geometry); vibration transmitted per ISO 2631
  through the suspension (operator comfort and the ride feel); seat anchorage strength in a crash (ECE R17); powered
  adjusters draw current.
- **Look:** stitched covers in the design language, real foam thickness, rails and levers.
- **Use:** sat in; adjusted; folded.
- **Vehicles:** every vehicle with a person aboard.
- **Phase:** 2 A.

### `seat_belt`: seat belt

- **Covers:** three-point belts with retractors (ECE R16), pretensioners and load limiters, lap belts, four- and
  five-point harnesses (aircraft, motorsport), child seat anchorages (ISOFIX, ISO 13216).
- **Parameters:** type; anchor points; retractor (emergency locking); pretensioner; load limit (2 to 6 kN).
- **Stretch and snap:** anchor positions free within ECE R14 zones; webbing width 48 mm.
- **Presets (5):** three-point with pretensioner, centre lap belt, four-point aircraft harness, five-point harness,
  ISOFIX pair.
- **Options:** buckle switch (`sensor_presence`, for reminders and the airbag controller).
- **Interfaces:** `M-BOLT` anchors (7/16-20 UNF, the common anchor thread); `S-PIN` for the buckle switch and
  pretensioner squib.
- **Simulation:** restrains the person's body in the multibody solver (crashes, rollovers); pretensioner fires on the
  crash signal; webbing locks on deceleration and belt pull.
- **Look:** webbing that follows the body, buckles, retractor covers.
- **Use:** buckled by the person.
- **Vehicles:** every vehicle with a seat.
- **Phase:** 2 A.

### `airbag_module`: airbag and crash controller

- **Covers:** front, side, curtain and knee airbag modules; the airbag control unit is a `controller` with an
  `sensor_inertial`, its program a crash algorithm.
- **Parameters:** location; volume; inflator stages.
- **Stretch and snap:** curtain length free; modules snap to sizes.
- **Presets (5):** steering wheel airbag, passenger airbag, side airbag, curtain, knee airbag.
- **Options:** passenger deactivation switch.
- **Interfaces:** `S-PIN` squib lines (yellow connectors per industry convention); `M-BOLT`.
- **Simulation:** deploys when its controller fires it (never by magic); cushions the person; a deployed bag must be
  replaced, and an open squib circuit lights the warning lamp.
- **Look:** hidden behind trim seams until it deploys.
- **Use:** replaced after deployment.
- **Vehicles:** PU, SUV, SC.
- **Phase:** 5 B.

### `trim_panel`: trim panel and covering

- **Covers:** door cards, headliners, pillar trims, consoles, dashboards (the shell; instruments and screens are their
  own modules), floor carpets and mats, load-bed liners, acoustic and thermal mats, engine bay insulation, cab
  linings.
- **Parameters:** outline drawn on an inner surface; thickness; material (moulded plastic, foam-backed vinyl, leather,
  carpet, rubber, acoustic foam, mass-loaded mats, aluminised heat shields); clips (generated).
- **Stretch and snap:** outline and shape follow the surface freely; thicknesses stay real per material.
- **Presets (12):** pickup dashboard shell, SUV door card, headliner, rubber floor mat, carpet set, acoustic mat 10 mm,
  bonnet insulation, excavator cab lining, load-bed liner.
- **Options:** cut-outs for modules (switch banks, screens, vents, speakers) drawn on it.
- **Interfaces:** accepts modules mounted through its cut-outs; generated clips to the body.
- **Simulation:** mass; acoustic absorption and transmission loss for the sound model (a bare cab is loud); heat
  insulation; rattles when clips break.
- **Look:** grain, stitching, carpet pile, real seams and gaps.
- **Use:** removed to reach wiring behind.
- **Vehicles:** every vehicle with a cab or cabin.
- **Phase:** 2 A.

### `vent_outlet`: air vent outlet

- **Covers:** dashboard and roof vents with adjustable vanes and shut-off, demist slots, floor outlets.
- **Parameters:** outline; vane type; shut-off; duct size.
- **Stretch and snap:** outline stretches freely; vanes repeat at pitch.
- **Presets (5):** round eyeball vent, rectangular dash vent, demist slot, floor outlet, roof vent.
- **Options:** ambient lighting.
- **Interfaces:** accepts a `duct`; mounts in `trim_panel`.
- **Simulation:** flow direction and volume from the HVAC network; airflow felt in the cab temperature model.
- **Look:** chrome-edged vanes moving to the person's hand.
- **Use:** aimed and shut.
- **Vehicles:** PU, SUV, SC, CR, EX, HE, LA, TR.
- **Phase:** 2 B.

### `interior_fitting`: interior fitting

- **Covers:** sun visors, grab handles, cup holders, storage bins, cargo hooks, interior mirrors (manual and
  auto-dimming), coat hooks, bed covers (tonneau), roof racks and rails, footrests, cab steps (inner), luggage racks
  and tables for passenger coaches, and washroom modules (a retention toilet with its water and waste tank connections,
  a washbasin).
- **Parameters:** type; outline; mounting.
- **Stretch and snap:** sizes stretch where the real item does (bins, racks); mounting snaps.
- **Presets (14):** sun visor, grab handle, cup holder pair, interior mirror, roof rail pair, tonneau cover, roof
  rack platform, coach luggage rack, coach washroom module.
- **Options:** illumination; mirror camera display.
- **Interfaces:** `M-BOLT` or clip; `E-CONN` for lit or powered fittings.
- **Simulation:** mass; loads on racks; items carried in bins move.
- **Look:** in the design language.
- **Use:** used by the person.
- **Vehicles:** PU, SUV, SC, CR, EX, HE, LA, BT, TR (coach), FT.
- **Phase:** 2 B.
