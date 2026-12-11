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

## Proposed additions, pending the owner's signature (2026-12-12)

**Not signed.** Nothing above this line is changed. Each item below is a deliberate departure from real behaviour, or a
default the designs were written with, that this contract does not yet record. Each takes effect in the game only
once the owner signs it here; until then the designs carry it as a default the owner is to confirm.

| System | Proposed addition | Kind | Design section |
|---|---|---|---|
| People on foot | **Grip assist**, on by default and switchable off (owner's answer, plan §25): automatic three-point sequencing, an immediate re-grasp of the nearest hold in reach when one releases, and a raised grip-force cap (about 1.5×) with half the wet and icy derating. It never holds the person without a hold, never allows a rise over 0.40 m or a reach past arm length | A setting that departs from real strength | `design/person-motion-interaction.md` §3.2 ("The grip assist"); test PER-21 |
| People on foot | **Play-scaled fatigue recovery:** the reserve of hard effort (W′) refills with a time constant of about 25–45 s in play, against the published 316–862 s, so waiting never drags while heavy bursts still matter. (The person design defines no play-scaled *injury* recovery: severe accidents fade to the clinic, light falls are a tumble and a dust-off; plan §25, `design/person.md` §9.3 Q1.) | A departure from the published model (Skiba et al. 2012) | `design/person-physiology-camera.md` §1.1 (recovery) |
| Ground and water | **Time skips heal ruts but carve no new creeks:** a skip (sleep, fast-forward) runs the macro water routing, sets pool levels by volume balance and heals ruts by the catch-up rule, but run-time erosion runs only in simulated real time. The alternative is erosion on active sites at a morphological acceleration factor with a stated tolerance | A default for the owner to confirm | `design/terrain.md` §3.8 ("Time skips") and §10.2 Q7; `design/air-water-hydro.md` §2.4 item 8 |
| People on foot | **On-foot feel, "real but responsive":** real acceleration (about 0.85–1.1 s to walking speed), made to feel immediate by the first centre-of-pressure shift and torso lean on the next step, the swing foot off within 0.10 s, a quick first step, a camera with no added lag and a stop within one step. No assisting force; the alternative, a small force at the pelvis switchable off, is a fake force and would be recorded here | A default for the owner to confirm | `design/person-physiology-camera.md` §2.3 ("Real but responsive"); `design/person.md` §9.3 Q5; test PER-19 |
