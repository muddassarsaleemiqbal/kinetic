# Aero

Rotors, propellers, wings, control surfaces and landing gear. Lift and drag come from blade-element and lifting-line
models over the drawn shapes (plan, section 8), never from a thrust number. A helicopter rotor head is a sub-assembly
of a `rotor_hub`, its blades and a `swashplate` driven by `linkage_rod`s from the controls; a wing is a sub-assembly of
`wing` panels, `control_surface`s hinged to it and the cables or rods that move them. Certification references are
EASA CS-23 and CS-27 (and their US counterparts) for the real loads and margins.

### `rotor_blade`: rotor blade

- **Covers:** helicopter main and tail rotor blades: light piston helicopters (main rotor radius 3.8 to 5 m, chord 18
  to 25 cm) up to medium twins (radius about 7 m); metal (bonded aluminium) and composite construction; autogyro
  blades.
- **Parameters:** radius; chord (root and tip, with taper); twist (linear, -6 to -12°); aerofoil (symmetric NACA
  00xx, cambered sections from published series); tip shape; construction (sets mass and stiffness); tip weights;
  trim tab.
- **Stretch and snap:** radius, chord, twist and tip stretch freely; aerofoils snap to published sections (NACA 4- and
  5-digit, others from public data); the root fitting snaps to the hub's grip pattern.
- **Presets (6):** light piston main blade 3.85 m radius (HE), tail blade 0.53 m radius, medium main blade, autogyro
  blade.
- **Options:** erosion strip; balance weights; trim tab bending.
- **Interfaces:** offers its root to `rotor_hub` grips at `M-PIN` (blade bolts); balance and tracking as parameters.
- **Simulation:** blade-element momentum with Pitt-Peters dynamic inflow; flap and lead-lag dynamics through the hub;
  retreating blade stall; vortex ring state; ground effect; track and balance errors vibrate the airframe at 1/rev;
  fatigue cracking; strikes on obstacles destroy it.
- **Look:** slender blades with tip caps and erosion strips, coning under load, visible flapping in the moving view.
- **Use:** tracked and balanced with the diagnostic tool.
- **Vehicles:** HE.
- **Phase:** 6 A.

### `rotor_hub`: rotor hub

- **Covers:** main rotor hubs (teetering two-blade, fully articulated, hingeless and bearingless), tail rotor hubs
  (teetering, with pitch change by a slider), autogyro hubs.
- **Parameters:** type; blade count; hinge offsets; pitch change (pitch horns and links to the swashplate); teeter or
  flap stops; lead-lag dampers (with `damper` built in).
- **Stretch and snap:** sizes follow blade root loads; blade count whole; hinge offset stretches.
- **Presets (4):** two-blade teetering main hub (HE), two-blade tail hub with pitch slider, three-blade articulated
  hub.
- **Options:** droop stops; mast bumping warning.
- **Interfaces:** accepts the mast at `M-SPLINE`; offers blade grips (`M-PIN`); accepts pitch links (`linkage_rod`)
  from the `swashplate`.
- **Simulation:** flap, lag and teeter dynamics; mast bumping when a teetering rotor is unloaded (low-g), a real and
  fatal failure; ground resonance with articulated hubs on soft gear.
- **Look:** hub with pitch links, stops, bolts safety-wired.
- **Use:** greased; inspected.
- **Vehicles:** HE.
- **Phase:** 6 A.

### `swashplate`: swashplate

- **Covers:** swashplates (rotating and stationary rings on a spherical bearing) for main rotors; tail rotor pitch
  change sliders are part of `rotor_hub`.
- **Parameters:** diameter; servo or control attachment points (three or four, 90° or 120° spacing); scissors
  links.
- **Stretch and snap:** diameter stretches; attachment angles snap.
- **Presets (2):** light helicopter swashplate (three-point), four-point swashplate.
- **Options:** hydraulic servos (`cylinder_hydraulic`) for larger types.
- **Interfaces:** accepts control `linkage_rod`s below; offers pitch links above; rides on the mast at
  `M-BEARING`.
- **Simulation:** cyclic and collective mixing by geometry; play and binding; bearing wear.
- **Look:** two rings, scissors links, rod ends moving with the stick.
- **Use:** rigged by the player (control travel set by rod length).
- **Vehicles:** HE.
- **Phase:** 6 A.

### `propeller`: propeller

- **Covers:** aircraft propellers: fixed pitch wood and metal (1.5 to 2.2 m), ground-adjustable, constant-speed with a
  governor (hydraulic, using engine oil); airboat and fan propellers.
- **Parameters:** diameter; blade count; pitch (or pitch range); aerofoil; blade planform; hub (crank flange
  bolt circle, bolt count and pilot diameter); spinner; constant-speed governor (with its control
  lever).
- **Stretch and snap:** diameter, pitch and planform stretch freely; tip speed is limited below Mach 0.85 to 0.9 (the
  builder says why); hub bolt patterns snap.
- **Presets (6):** two-blade fixed pitch 1.88 m (LA), two-blade constant speed 1.93 m, three-blade constant speed,
  airboat prop.
- **Options:** governor; spinner; de-ice boots.
- **Interfaces:** accepts the crank flange at `M-FLANGE`; constant speed accepts oil through the crank and a governor
  control `control_cable`.
- **Simulation:** blade-element momentum; windmilling; tip-speed noise; prop strikes destroy it and shock-load the
  crank; governor holds rpm by pitch.
- **Look:** varnished or painted blades with tip stripes, spinner, motion-blurred disc.
- **Use:** pulled through by hand (never with magnetos live), inspected for nicks.
- **Vehicles:** LA, BT (airboat variant).
- **Phase:** 6 A.

### `wing`: wing panel

- **Covers:** wing and tail panels: high-wing and low-wing light aircraft wings (span 9 to 11 m per aircraft), tail
  planes and fins, canards, hydrofoils (as a marine variant with water as the fluid), spoilers on cars.
- **Parameters:** planform (span, root and tip chord, sweep, dihedral, drawn as an outline); aerofoil at root and tip
  (published sections); twist (washout); structure (spar caps and webs, ribs at pitch, skins); fuel bay (accepts
  `tank_liquid` integral tanks); strut attachment.
- **Stretch and snap:** planform stretches freely; aerofoils snap to published sections; ribs repeat at their pitch;
  skin gauges snap to sheet sizes; the spar is sized by the loads and the builder shows its margin.
- **Presets (8):** light high-wing panel 5.3 m (LA), tail plane, fin, low-wing panel, rear wing for the sports car,
  hydrofoil.
- **Options:** leading-edge slots; vortex generators; fuel bay; lift strut fittings.
- **Interfaces:** offers hinge points to `control_surface`; offers `M-PIN` root fittings and strut fittings; accepts
  `lamp` navigation light pockets and `sensor_air_data` pitot mounting.
- **Simulation:** lifting-line aerodynamics with stall per station; downwash on the tail; bending and torsion of the
  structure; flutter checked by the validator from stiffness and mass balance; icing changes the section.
- **Look:** riveted skin with rib lines, fairings, navigation lights, a real aerofoil thickness.
- **Use:** pre-flight walk-round; fuel sampled.
- **Vehicles:** LA, SC (rear wing), BT (hydrofoil variant).
- **Phase:** 6 A.

### `control_surface`: control surface

- **Covers:** ailerons, elevators, rudders, flaps (plain, slotted, Fowler), trim tabs, spoilers, active aero flaps on
  cars.
- **Parameters:** outline (drawn on the parent wing's trailing edge); hinge line; travel limits; mass balance; horns
  for cables or rods; trim tab.
- **Stretch and snap:** outline stretches freely along the parent; hinges repeat at their pitch.
- **Presets (6):** aileron, elevator with trim tab, rudder, slotted flap, active rear-wing flap.
- **Options:** mass balance weight; gap seals.
- **Interfaces:** `M-HINGE` to its parent; accepts `control_cable` or `linkage_rod` at its horn or an
  `actuator_electric`.
- **Simulation:** hinge moment from aerodynamics; cable stretch and slack; flutter if unbalanced; jamming.
- **Look:** surfaces moving with the stick and pedals, hinges and horns visible.
- **Use:** full and free check before flight.
- **Vehicles:** LA, SC.
- **Phase:** 6 A.

### `landing_gear`: landing gear

- **Covers:** aircraft landing gear: spring steel and composite legs, oleo-pneumatic struts, nose gear with shimmy
  damper and steering, tailwheel, retractable gear (with actuator), skids (helicopter, with cross tubes), floats.
- **Parameters:** type; height; travel; leg spring rate or oleo charge; wheel and brake fit (`tyre`, `wheel_rim`,
  `brake_disc`, `brake_caliper` as their own modules); steering link; retraction actuator.
- **Stretch and snap:** height, track and travel stretch freely; strut sizes follow the aircraft weight; axle sizes
  snap.
- **Presets (6):** spring steel main gear leg (LA), oleo nose gear with steering, tailwheel, helicopter skid set
  (HE), retractable main gear, float pair.
- **Options:** fairings (wheel spats); ground-handling wheels for skids.
- **Interfaces:** offers an axle for `wheel_hub` and the brake modules; accepts `M-BOLT` to the fuselage; accepts
  `linkage_rod` from rudder pedals for nose steering.
- **Simulation:** gear dynamics in the multibody solver; oleo gas and oil damping; shimmy; hard landings bend legs and
  cross tubes; ground resonance with the helicopter's rotor.
- **Look:** painted legs, oleo chrome, spats, skids with wear shoes.
- **Use:** oleo extension checked; tyres inflated.
- **Vehicles:** LA, HE.
- **Phase:** 6 A.
