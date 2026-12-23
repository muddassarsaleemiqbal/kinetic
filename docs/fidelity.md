# The fidelity contract

Status: **signed by the owner, 2026-12-11** (plan, R4). Drafted 2026-12-10.

For each system this page states three things:
- what is simulated;
- at what depth;
- what is never faked.

A system enters the game only at its depth here. Going deeper or shallower changes this page first.

Two rules hold everywhere:
- **Nothing is implied.** Power, fluids, torque, force and signals travel only through parts placed for them. An
  unconnected input does nothing. There are no fallbacks.
- **Far away is simpler, never different.** At a distance a vehicle runs a reduced model (plan, 5.1). The reduced
  model conserves the same quantities (energy, fuel, charge, mass) and gives the same answers to within its stated
  tolerance.

| System | Simulated as | Depth | Never faked |
|---|---|---|---|
| Bodies and joints | One articulated multibody solver with substeps (Featherstone; one constraint solver for contacts and loops) | Every part's mass and inertia from its geometry and material; joints with limits, friction and compliance | A body moved from outside except by `teleport`, which resets every history |
| Structure | Joint forces from the solver give each member's stresses | Axial, bending and torsion per member; yield and ultimate strength per material; fatigue for welds | A strength not from the material and section |
| Damage | Soft-body panels and frames deformed by those stresses; parts break at their strengths | Full deformation near the player, rigid breakage farther | A dent or break without a force that caused it |
| Wear | Rates from use: distance, load, temperature, cycles | Tyres, brakes, clutches, filters, oil, coolant, batteries, belts, bearings | Wear on a timer |
| Ground | Deformable height field with materials | Bekker sinkage and Janosi-Hanamoto shear (Wong); moisture and frost; ruts, digging, snow | Grip from a constant |
| Tyres | A brush-type tyre model on the ground model | Slip, load, pressure (from the gas law), temperature, wear, puncture | Grip that ignores load or pressure |
| Tracks and rails | Tracks: links on rollers over the ground model. Rail: wheel and rail contact with flange and creep | Track tension, grouser shear; rail adhesion with weather | A vehicle held to a path by code |
| Engines | Per-cylinder cycle model at crank angle | Combustion with ignition delay; heat loss scaling with bore; turbocharger map with surge; cold start; governor | Torque from a curve with no air, fuel or heat behind it |
| Drivetrain | Shafts, clutches, gearboxes, converters and differentials as joints in the solver | Inertia, compliance, backlash, slip, oil drag | Torque reaching a wheel without placed parts |
| Networks | One network solver: DC, three-phase AC, hydraulics, pneumatics, fuel, coolant, lubrication | Each element's real law (Ohm, phasor impedance, orifice and pipe flow, compressible gas, heat transfer) | Power, pressure or flow without a conductor, pipe or hose |
| Machines on the networks | `kn-electric-machine`, the machines in `kn-net-dc` and `kn-net-ac`, `kn-storage`: DC, induction, synchronous, magnet and switched machines with their drives and heat; cells with their own chemistry's abuse, ageing and faults | A machine is its two-axis circuit, with no slots or iron loss by shape; many limits of abuse are estimates | §509, §545, §589–§593, §611–§613 |
| Protection | Fuses, breakers, relays and relief valves with their real curves | Thermal and magnetic trips, earth faults, pressure relief | A trip at a round number nobody set |
| Air | Aerodynamics per surface: wings, rotors, bodies | Lift and drag from section data; blade-element rotors; ground effect; icing | Flight held up by code |
| Water | Buoyancy from the hull's immersed volume; waves; wake and drag | Hydrostatics, wave forcing, propeller and rudder forces | A boat held level by code |
| Weather | Global systems moving across the map | Wind, rain, snow, fog, temperature, pressure; surfaces wet, icy, snowy | Weather that does not touch the physics |
| Computers | Luau programs on placed controllers with a cycle budget | Read only wired sensors; drive only wired outputs; buses with timing | A program reading the game's state directly |
| Sound | Synthesised from each part's state | Firing, turbos, fans, hydraulics, tyres, wind, rain; rooms and distance | A recorded loop pitched up and down |
| People on foot | A body that walks, climbs and uses tools with its hands | Reach, step height and strength limits | Interaction through a wall or across the vehicle |
| Parts | Each part is real geometry and materials with typed connections and behaviour components (plan, section 15) | Mass, centre of mass and inertia from geometry; collision from the same source as the mesh; real ratings and standard sizes | A mass typed in, hidden ballast, or a collision shape that differs from what is drawn |
| Bodies and hulls | Surfaces designed in the game's body designer, cut into panels that are real shells (plan, section 16) | Mass from area, thickness and material; panels dent and tear; drag, lift and buoyancy from the drawn shape | A body made outside the game, or an aerodynamic coefficient typed in |
| Moving parts | Every rotating or sliding part is real geometry driven by its body's simulated angle and position | Shafts, joints, gears meshing at true ratio and tooth phase, belts, chains, propellers, rotors, fans, pumps, spools, rods, pistons; cutaways | An animation not driven by the solver; power through no placed part |
| Flows seen | The flow view and live readouts draw the networks' own values | Electric pulses (current, voltage, phase), fluid particles (velocity, pressure, fluid), heat, signals and bus messages | A flow drawn where the solver has none, or at a speed it does not have |
| The world | Traffic and infrastructure as real networks and routes | Grid, water and fuel supply that storms can break | A blackout or a jam scripted without a cause |

**Sign-off:** the owner, or, while the owner is away, the next phase starts on this draft. Any change the owner asks
for is made before Phase 1's first system is built on it.

---

## Additions accepted by the parent agent under the owner's delegation, 2026-12-12

**Accepted.** Nothing above this line is changed. The owner delegated every game decision to the parent agent
(`docs/decisions.md` §27), and the parent agent accepted the four additions below on 2026-12-12. Each is a deliberate
departure from real behaviour, or a default the designs were written with, that the signed text did not record.

| System | Accepted addition | Kind | Design section |
|---|---|---|---|
| People on foot | **The climb assist**, on by default and switchable off (owner's answer, plan §25): automatic three-point sequencing, re-grabbing a nearby hold within reach when one slips, and a higher grip-force cap (about 1.5×, with half the wet and icy derating). It never holds the person on without a hold, never allows a step or rise over 0.40 m, and never a reach past arm length | A setting that departs from real strength | `design/person-motion-interaction.md` §3.2 ("The grip assist"); test PER-21 |
| People on foot | **Faster stamina recovery only while resting:** while the person is seated or idle, the reserve of hard effort (W′) refills with a time constant of about 25–45 s, against the published 316–862 s, so waiting never drags. **Never during play:** while moving, working or climbing, recovery follows the published model, so heavy bursts still matter. (There is no play-scaled *injury* recovery: severe accidents fade to the clinic, light falls are a tumble and a dust-off; plan §25, `design/person.md` §9.3 Q1.) | A departure from the published model (Skiba et al. 2012), limited to rest | `design/person-physiology-camera.md` §1.1 (recovery) |
| Ground and water | **Time skips heal ruts with the weather, but carve no new creeks:** a skip (sleep, fast-forward) runs the macro water routing, sets pool levels by volume balance and heals ruts by the catch-up rule; run-time erosion runs only in simulated real time | A default, accepted | `design/terrain.md` §3.8 ("Time skips") and §10.2 Q7; `design/air-water-hydro.md` §2.4 item 8 |
| People on foot | **On-foot feel, real but responsive:** real acceleration (about 0.85–1.1 s to walking speed), with an instant visible start (the first centre-of-pressure shift and torso lean on the next step, the swing foot off within 0.10 s), an instant camera response (no added lag) and a stop within one step. No assisting force | A default, accepted | `design/person-physiology-camera.md` §2.3 ("Real but responsive"); `design/person.md` §9.3 Q5; test PER-19 |

---

## Phase 1 as built, for the owner's sign-off at CP-3 (plan 1.42; decisions §473)

**Nothing above this line is changed.** This section holds the signed rows against what Phase 1 built: where the core
is shallower or uses a different model than a row says, each with the decision that made it, and the gaps against a
row's "Never faked" or the two rules, each with the issue that closes it. The owner signs or changes it at CP-3. A
departure listed here as accepted stands until then; a gap is a bug, fixed before the system is built on.

### Departures, proposed for acceptance

| System | As built | Departure from the row | Decisions |
|---|---|---|---|
| Bodies and joints | Featherstone tree (`kn-articulation`), one constraint solver for contacts, loops and rows (`kn-constraint`), `kn-physics::World` | A machine's own parts may sit 1 mm inside each other. `kn-implicit`, a second (maximal-coordinate) solver, exists only as the P3 spike in `kn-stress`, never in the game's world | §85, §156 |
| Structure | `kn-structure`: axial, bending, torsion and shear per member; buckling, VDI 2230 bolts, welds, rivets and bonds, members that bend for good before they break, worn pins with play, welds that tire | An impact is read as an energy-equivalent static load with three elastic modes; a weld is judged by its member's section until the builder places seams (Phase 2); one plastic hinge at a time | §105, §109, §407, §408, §474, §516, §519, §533, §534 |
| Damage | `kn-impact` (crush, dents, glazing, the cage), `kn-couple-impact`, `kn-fire`, `kn-couple-fire` (spills, tyres, plastic and battery packs that light each other in the wind); doors that jam and latches that burst; holes that let water in | No soft-body solver: energy-based crush rows plus a local plastic shell cage (the design's choice); a dent collides as its own surface, a broken body as the shapes it has left; a door's seams are its hinge and latch edges, not their sheet; a fire is laws and one leaning plume each, no gas flow | §412, §414, §423, §451, §517, §549, §576, §610, §660, §668 |
| Wear | `kn-wear`, `kn-corrosion`, `kn-fault`, tyre wear in `kn-tyre`; worn parts act on what they are part of; wet pads fade | Brake fluid takes up water by the air's damp and heat where a scene has weather (parked cars), by the clock in temperate air elsewhere; its rubber's own permeability is constant; many rates are estimates awaiting sources | §353, §354, §581, §606 |
| Ground | `kn-terrain*`: Bekker–Reece sinkage, Janosi–Hanamoto/Wong shear, ruts, digging, snow, mud and frost, rain that runs over dug ground and carves it, open water that soaks it, boulders | Moisture through the published wet rows for clay and loam, one topsoil layer 0.3 m deep over the ground's own; ground under open water is wet through at once; frozen strength measured on three soils near saturation, less ice in proportion; soil springs back only under tracks | §129, §130, §175, §529, §544, §561, §600, §666, §721, §724, §728 |
| Tyres | `kn-tyre`: brush model, gas spring with leak and puncture, three-node heat, wear, hydroplaning, bursts, rims a kerb bends, mud carried onto a road (`Clods`) | Pressure acts through deflection and hydroplaning, not on the stiffnesses (no cited value) | §165, §170, §172, §508, §579, §1083–§1085 |
| Tracks and rails | Analytic belt (one station a road wheel) with Dahl grouser shear; rail by Hertz and Polach on Kalker, flange and spin creep | The links on their rollers (`LinkTrack`) run in a rig, the belt stands in for them in scenes; no track compliance, so stiffer than real; leaves and sanded adhesion fitted | §230, §238, §301, §349, §492, §537, §547 |
| Engines | `kn-engine`: per-cylinder cycles at crank angle, Wolfer delay, Woschni heat, turbo map with deep surge, cold start, PI governor; one cylinder's faults, over-revving, knock damage, a failed turbocharger and runaway; the cooling circuit with boiling over, gasket and seizure; the fuel circuit with air and wax in it; dust and ageing oil | Greitzer's large-B surge (no mild surge); several constants estimates | §215, §217, §218, §245, §246, §524, §608, §609 |
| Drivetrain | `kn-drivetrain` linked to the solver: hinges, backlash as one-sided springs, clutches that heat and wear, teeth that break, converter, Hooke joint, differentials, retarders; the block on its mounts | Gears and planets are ratio couplings, not bodies; mesh loss a step late; an oil bath's churning and its bearings' drag (`OilBath`) on the truck's box and axle only, by fits measured on spur wheels | §203, §207, §483, §524, §594, §595 |
| Networks | One solver (`kn-net-core`): DC, phasor AC, hydraulics, fuel, coolant, heat, pneumatics | Past r = 0.999 a valve's law turns laminar; spools keep a fixed 0.2 bar transition; the network's battery is a linear rest voltage behind a resistance (KiBaM lives in `kn-storage`) | §330, §456, §458 |
| Protection | Fuses and breakers on their standards' inverse-time laws, magnetic releases, overload relays, relay contacts, relief valves | Magnetic trips at the middle of each standard band; class 10 relay constants fitted | §195, §355 |
| Air | `kn-atmo`, lifting-line wings, BEMT rotors with Pitt–Peters inflow, ducts, icing, ground effect, wash on what stands in it, rotors that fail, wings that bend, twist and flutter, with their ailerons | Rotor ground effect held below z/R = 0.5; vortex-ring roughness chosen, added to the rotor's forces; icing saturation fitted; a flexing wing's wake lags each strip as in two-dimensional flow, and lies as the wing was rigged | §263, §275, §280, §397, §578, §588, §598, §867, §868 |
| Water | Clipped-mesh buoyancy, Froude–Krylov, ITTC/Holtrop, a free hull's own drag, planing and slams, B-series propellers in all four quadrants, rudders as wings, flooding, seas that shoal and break, squat, tidal streams through a narrow mouth, water in electrical boxes | Cavitation falloff chosen; the waves a hull makes are fitted by one filter a motion, about 12 % of their peak off over the frequencies, in deep water; a sea turns and shoals by the slope it is over, not by the coast it came past, so none bends round a headland or crowds on a point; no undertow; ice under a load left standing creeps by a form fitted to the one published number for it, and the pool that floods it is taken for a paraboloid; a flat apron of stone round a pier is taken to shift the hole to its own edge at half the depth, and how fast the apron goes is fitted to the time the bare hole takes | §292, §299, §315, §564, §576, §577, §665, §667, §869, §1088, §1150 |
| Weather | Synoptic lows crossing the map, radiation, wet and icy roads into tyre grip, snow into terrain, drifts a wall, hedge or snow fence traps, lightning into the grid and what it strikes, trees it splits and dries to burning, ice on lines, hail, gusts and downbursts, rain on mountains and a dry lee, sea breezes, roads on their own heat | A site's rain read at one point; the sea's age by a fetch of equal energy; haze and lifted snow shorten sight by rows of their own; the warm layer deepened to 10 K for freezing rain; snow lying on a road does not keep it warm; a breeze's strength is an estimate; rain that soaks a snow layer is taken to stay there rather than drain on, over a layer 2 cm thick | §368, §369, §373, §382, §559, §572–§575, §599, §726, §1152 |
| Plants, slopes and river beds (no row of their own) | Trees that bend, break, uproot, are felled over a hinge or split up their grain, and are cut up (`kn-tree`, `kn-couple-tree`); fire through grass, brush and spruce crowns, and the sparks off a grinder that start one (`kn-fire`); rain-filled hillsides and storm snow that let go, run and lie, and dam a stream (`Landslide`); clay banks that slip on a round surface (`Slump`); lakes that freeze and bear trucks; scour at bridge piers | A standing tree has no body until something comes; a fire's front moves by Rothermel's rows, with no gas flow; a slide is one depth of flow with its material's fitted drag; scour is one hole a pier, by its deepest point | §924–§930, §931–§939, §945–§947, §950–§954, §990–§994, §1009, §1060–§1062, §1080–§1082, §1086, §1087 |
| People on foot | 15-body person, balance, motion, reach and grip, stairs, steps, cabs, snow and falls, physiology, bad air, belts that lock and pull, crowds, camera | The three accepted additions above are built; the climb assist is a setting, and its default is not yet set by any game setting | §419, §461, §465, §466 |
| Flows seen | `kn-flowview` | Electric pulses move at 0.1 m/s per ampere (at most 4 m/s), a display scale since electron drift is too slow to see: a speed the solver does not have, proposed as an accepted addition | §5 |
| Far away is simpler | The LOD manager, exact Kron reduction, Ward equivalents, the statistical world | LOD-10's 1e-10 m³ read as "no more drift than the unreduced network"; only settled circuits demoted; a far vehicle's rubber bushes stiff and its steering held at its angle; its engine gives its coolant one share of its heat at every load, and its tyres' rolling resistance is read at one speed (0.2 % in distance) | §451–§456, §459, §523, §553–§558, §607, §670 |

Not built in Phase 1, by the plan: Computers (Phase 2–3), Sound (Phase 2–4), Parts and Bodies and hulls (the
builder, Phase 2), Moving parts drawn at tooth phase (Phase 2), the world's traffic and utilities (Phase 2–4).
In one world every island still steps at 240 Hz: a far machine steps at 60 or 30 Hz in a world of its own (§557), and rates
within one world wait on #40.

### Gaps against "Never faked" or the two rules

None is open: #147 to #151, listed here on 21 December, are closed (`decisions.md` §473 says what each was).

**Scenes, not vehicles.** Several stress scenes stand in for parts the builder has not made yet: T1, T2 and T6 drive
wheels with ideal rows, C2's sprockets hold a speed, scene I breaks a wagon's welds at a set time, DW1 removes blasted
columns and DW2 sends a set share of crash work to the windscreen and bonnet. Proposed rule, for the owner's sign-off:
**a stress or lab scene may stand in for a part not yet built, named in its decision; a vehicle never may.**
