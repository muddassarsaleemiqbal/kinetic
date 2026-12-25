# Kinetic

A realistic vehicle building and driving game: build anything from a large catalogue of parts, wire and plumb it for
real, and drive, fly, sail and work it in a large living world.

Early development. The plan is in [`docs/PLAN.md`](docs/PLAN.md).

## Build and run

Needs Rust (see `rust-version` in `Cargo.toml`) and `just`.

```sh
just run      # play
just ci       # format, lints, tests, licences (under 2 minutes)
```

## Crates

Deep crates in strict layers (plan, section 19.2): dependencies only point down, the two solver layers never meet
except in `kn-couple`, and only the game and the app use Bevy. `crates/kn-guard/layers.txt` gives every crate its
place, and `just ci` fails on any edge that breaks it.

| Layer | Crate | What it is |
| --- | --- | --- |
| foundation | `kn-units` | Physical quantities as types. |
| | `kn-libm` | The mathematical functions, the same bits on every machine: the `libm` crate's, with powers and logarithms of our own. Every crate has it by the name `libm`. |
| | `kn-math` | f64 vectors, quaternions, complex numbers, deterministic min and max, a deterministic radix-2 FFT and the stateless counter noise. |
| | `kn-limits` | The real-world ranges the simulation accepts (size, density, joint mass ratio). |
| | `kn-sparse` | The sparse LU: fill-reducing order, symbolic and numeric factorisation. |
| | `kn-geom` | Shapes and their parry colliders. |
| | `kn-align` | Alignments shared by rail and road: exact arc-length straights, circular arcs and Euler clothoids in plan, parabolic vertical curves, stationed ramps for cant, and a point's projection. |
| | `kn-agent` | The agent player's wire format (no Bevy, so `kn-play` builds in seconds). |
| | `kn-save` | The save format: any `serde` value as exact, versioned bytes (full-state save and restore). |
| | `kn-crash` | Crash reports: a panic anywhere writes a plain report, kept on the machine, for the next launch and the issue. |
| physics | `kn-body` | Poses, spatial algebra, materials, mass properties, the body record, the step profiler. |
| | `kn-structure` | Members, sections, joint loads and stress. |
| | `kn-contact` | Broad and narrow phase, the contact set. |
| | `kn-rope` | Ropes over sheaves and drums: tangents, free lengths, spooling, stretch, wrap friction. |
| | `kn-articulation` | Featherstone trees, joints, rest and transmitted forces. |
| | `kn-constraint` | Rows, blocks, the solvers, projection and the substep. |
| | `kn-physics` | The world: ids, topology, the step, islands, readout. Re-exports the layer. |
| networks | `kn-net-core` | Elements, nodes, the sparse Newton solve, mechanical ports. |
| | `kn-net-protection` | Fuse and breaker time-current laws. |
| | `kn-net-heat` | Heat networks. |
| | `kn-net-dc`, `kn-net-ac`, `kn-net-fluid` | One crate per flow domain. |
| | `kn-net` | The facade: the core at its root, each domain as a module. |
| terrain | `kn-terrain-soil` | Soil kinds, the exact mass ledger, sinkage with unloading, shear, bearing capacity, cut-face heights, mud and frost. |
| terrain | `kn-terrain-tool` | Tools in soil: Reece's earthmoving equation over McKyes's wedge with a fixed-cost failure-plane search, a bucket's ISO 7451 capacity and Beverloo discharge. |
| terrain | `kn-terrain-contact` | The seam between soil and wheels, tracks and feet: the query, sample and commit, with bulldozing, multi-pass and slip-sinkage laws. |
| terrain | `kn-terrain-world` | The terrain world: macro tiles, fine patches made where the ground changes, loose soil in exact ticks, repose relaxation, caving, soil parcels and region saves. |
| terrain | `kn-terrain` | The terrain facade: the fixed five-phase step that applies tool edits in order, settles and caves the ground, flies thrown soil, and the once-a-second weather tick. |
| traction | `kn-tyre` | Pneumatic tyres: the anisotropic brush with combined slip and relaxation, the gas spring, heat, wear and water, grip on ice and snow, enveloping, soft ground through the terrain seam, and sizes from ETRTO, ISO and TRA designations. |
| traction | `kn-track` | Crawler tracks: the running gear's geometry and tension, ground pressure under the road wheels, per-shoe Janosi–Dahl shear with grousers, skid steering, de-tracking and rubber tracks, as the analytic belt and the laws the link chain must reproduce. |
| | `kn-rail-network` | The track as a network: edges on exact alignments with grade, cant and gauge, plain joints, buffer stops and turnouts with check rails, and a wheel's place moved across the nodes, reporting split and run-through switches. |
| | `kn-rail` | Wheel on rail: Hertz's contact ellipse, and the rigid contact table of a wheelset on its rails against its lateral shift, with contact angle, rolling radius, the flange's second point and the equivalent conicity. |
| machines | `kn-storage` | Energy storage: two-RC Thevenin cells, KiBaM lead-acid with cold cranking and freezing, Li-ion packs with their BMS, ageing and thermal runaway, supercapacitors, and sloshing liquid tanks. |
| machines | `kn-electric-machine` | Electric machines as pure physics: synchronous machines with flux states and rotor angle, exciters, AVRs, droop and synchronising; PMSM with field-oriented control; IEC 60034 machine heat and insulation ageing. |
| machines | `kn-drivetrain` | Mechanical power transmission: chatter-free clutches, torque converters, stepped gearboxes, CVT and power split, compliant shafts and U-joints, differentials, transfer cases and PTOs, synchromesh and dual-clutch boxes, retarders and parking pawls, as rows the multibody solver holds. |
| machines | `kn-engine` | Piston combustion engines: the mean-value air path with turbocharger maps, surge and lag, the event-resolved per-cylinder cycle and its crank-angle kernel, knock, Woschni heat loss, Chen–Flynn friction, the governor, smoke and aftertreatment. |
| airwater | `kn-atmo` | The air: the ISO 2533 standard atmosphere with the day's pressure and temperature offsets, moist air (density, dew point, humidity), Sutherland viscosity and the speed of sound; the mean wind near the ground with its log profile, terrain speedup, updraft and lee, windbreak shelter behind walls and buildings, and advecting "1 − cos" gusts; rotor downwash with its wall jet, and wake vortices by Burnham–Hallock; MIL-F-8785C turbulence scales and Dryden filters on a stateless counter noise. |
| airwater | `kn-water-surface` | Open water: linear dispersion at any depth (wavenumber, phase and group speed), the Pierson–Moskowitz and JONSWAP spectra with cos-2s spreading, the two-band Tessendorf FFT ocean with its depth-limited height and Airy surface motion, and one water query over lakes, rivers by Manning, the tidal sea and puddles. |
| airwater | `kn-aero-surface` | The air's forces on built shapes: airfoil sections to 360° (Viterna–Corrigan, Prandtl–Glauert, Korn wave drag) and wings as Prandtl's nonlinear lifting line solved by Newton each step; flaps and icing; panel, rod and square-bar drag from the built shape (the bar gallops), with the 26-direction occlusion table. |
| airwater | `kn-aero-duct` | Cooling air: fan curves by the affinity laws, ram air, grille, shutter and core losses in closed form, and the viscous fan clutch. |
| airwater | `kn-aero-rotor` | Rotors and propellers: blade-element momentum with Prandtl's tip loss, trim to a thrust, ground effect and the vortex ring state's inflow. |
| airwater | `kn-hydro` | Hydrodynamics of built hulls: a closed triangle shell clipped at the free surface each step with its hydrostatic pressure integrated exactly, for buoyancy, the righting moment, the displaced volume and the wetted area; calm-water resistance from ITTC 1957 friction and Holtrop & Mennen's wave-making hump, with the particulars measured from the wetted shell; Savitsky's planing lift, trim and resistance; Wagner's slamming pressure on each panel as it enters the water; B-series propellers with cavitation and ventilation, and waterjet thrust; and Kelvin wakes as ring buffers of wave packets that other hulls feel; and the infinite-frequency added mass by strip theory on Lewis forms fitted to the hull's own sections; a screw's slipstream by momentum theory; and its heave and pitch radiation damping as Cummins memory. |
| airwater | `kn-flood` | Flooding of a built hull's watertight compartments: each one's water level, centre and free surface from its own shell clipped exactly, the orifice and weir flow through breaches, doors and hatches, and the exact pairwise square-root step that floods and equalises them with no reversal; a flooded hull's righting arm with water held as added weight or compartments open as lost buoyancy; and each compartment's first sloshing mode as a damped oscillator; and water drawn in through a drowned air intake, the cylinder it locks, where the piston stops and the rod's load against Euler's. |
| damage | `kn-fatigue` | Fatigue of built members: EN 1993-1-9 and EN 1999-1-3 S–N curves with their cut-offs and mean-stress corrections, a streaming four-point rainflow count in fixed memory, each hot-spot's Palmgren–Miner sum, the visible crack from D = 0.75, and time skips at the duty rate. |
| damage | `kn-corrosion` | Corrosion of built parts: ISO 9223's corrosivity classes, ISO 9224's power-law wall loss grown by equivalent age so live ticks and seasonal time skips agree, paint, zinc coats and galvanic pairs. |
| damage | `kn-wear` | Wear of moving parts and the fluids that serve them: Archard brake pads with thermal fade, ISO 281 ball-bearing life, pin bushes, abrasive tool edges after Rabinowicz, IEC 60085 insulation ageing, brake fluid taking up water, hoses ageing and bursting, filters clogging to bypass, relay contacts eroding and welding, clutch facings wearing, and sump oil oxidising, shearing and sooting. |
| damage | `kn-impact` | Impacts on built parts: Abramowicz–Jones progressive crush of box and round tubes with Cowper–Symonds rate strengthening, panel dents from a yield-line and membrane energy balance with spring-back and splintering, shear-plug holes, a coarse deform cage that carries a panel's dents, tears and holes for its render mesh and collider, and ECE R43 toughened and laminated glazing that dices, cracks and tears open. |
| damage | `kn-fire` | Fire on built things: ignition by hot surfaces, sparks into vapour above the flash point and lightning, Babrauskas pool burning, the room's oxygen used by Huggett's constant with Peatross and Beyler's slower burning, a CO₂ flood that puts it out below 14 % oxygen, and unprotected steel heating in the ISO 834 fire and softening to EN 1993-1-2. |
| | `kn-fault` | Faults with no health bar: each read from a part's own physical state, found only with the tool that shows it (torch, multimeter, test gauges, jack, pry bar, diagnostic tool), with the workshop's Quick Service that swaps worn inserts, refills spent fluids and greases joints while listing structural damage untouched. |
| weather | `kn-weather-radiation` | Sunlight and sky cooling: the sun's place from the date and the map (Meeus), air mass, clear-sky light (Ineichen–Perez), three cloud layers that thin the beam and spread the light, light on a tilted face (isotropic and HDKR), the clear and cloudy sky's longwave glow (Brutsaert) a surface's heat balance in the open, and soil, road and bridge columns with dew, hoarfrost and black ice on top; the moon's place, phase and light (Almanac series, Krisciunas & Schaefer). |
| | `kn-weather-synoptic` | The weather's air: geostrophic, gradient and 10 m wind from the pressure field, the lifting condensation level and wet-bulb temperature, Koschmieder visibility through rain, snow and fog, what falls from Bourgouin's areas, and orographic rain with the föhn beyond; the seeded driver of moving lows, highs and fronts stepped in exact 600 s sub-steps, the short year's climate, and the weather grid. |
| | `kn-weather-lightning` | Lightning: each storm cell's flash rate from its cloud top (Price & Rind), stroke currents (CIGRE), the rolling sphere (IEC 62305), a struck line's surge against its insulation and arresters, a struck mast's ground rise, thunder's delay, and the strike event with its channel's seed. |
| | `kn-weather-surface` | The weather on the ground: the road's water film (Gallaway) and its drying (Penman), salt, black ice and freezing rain, glaze on wires (Jones), fresh snow, settling and melt, runoff from a basin, and wind chill. |
| | `kn-weather` | The weather's front door: one world's weather stepped in its phases (the driver, the grid's tick spread over a second's steps, the ground's film and snow, the storms' strikes, a snapshot for drawing and sound), the air and the light at a place, and save and restore. |
| person | `kn-person-body` | The person's body: fifteen segments sized from stature and mass by de Leva and ISO 7250, their joints' ranges and strengths checked against the real-world limits, and impact severity (HIC15) from the impact speed and the surfaces met. |
| | `kn-person-balance` | The person's balance: the linear inverted pendulum's capture point and ZMP in the support polygon, the ankle and hip strategies and capture steps, effective gravity on moving decks, wading, swimming and the life jacket, the boot sole's pressure, and protective falls and getting up. |
| | `kn-person-motion` | The person's motion: the seven-joint limb's closed-form inverse kinematics by its swivel angle inside every joint's range, a parametric walking gait (step and cadence by the walk ratio), the next footfall over stairs, steps and slopes within the 400 mm step envelope, the swing foot's clearing path, the sole laid on the ground, and inertialised blends. |
| | `kn-person-interact` | The person's hands on the world: a grip reached by the arm and, past it, a torso leaned by damped least squares; a hand's pull, rim and pull-off caps, wet and assisted; hand over hand on a steering wheel; a cab opening's clearance crouched or crawling; three points on a ladder; carried mass's bands and the push limited by muscle or boot friction; a meter's reading on a live port. |
| lod | `kn-lod-core` | Simulation level of detail's shared words: the five tiers, an entity's id, its hard pins and the work-unit budget. |
| | `kn-lod-net` | Network level of detail: degree-bounded exact Kron reduction of a network's linear interior, its interior restored exactly. |
| | `kn-lod-systems` | Subsystem level of detail and the statistical world: far driven vehicles along their routes with their fuel, charge, heat and wear kept. |
| | `kn-lod-manager` | The level-of-detail manager: integer priority, banded tiers with hysteresis and dwell, the deterministic work-unit budget, the transition queue and the off-thread preparation pool taken up at fixed ticks. |
| | `kn-person-physio` | The person's light physiology, no hunger or thirst: metabolic rate by Pandolf's load carriage and the ACSM running equation, the W′ reserve above critical power, cold and heat by Gagge's two-node model, and ISO 2631-1's weighted seat vibration. |
| | `kn-person-crowd` | Crowds: the four levels of detail and their distance bands with hysteresis, the kinematic tier's Helbing–Molnár social forces on a deterministic grid at 30 Hz, the statistical tier's daily routes in closed form, and hand-offs continuous in position, velocity and gait phase. |
| | `kn-person` | The person facade: the keyboard-and-mouse input the player and the agent player both send, the intent it asks of the body, and the person world's fixed-rate schedule of physiology and crowds, its read-only snapshot and state hash. |
| coupling | `kn-couple` | A network's mechanical port on a multibody joint. |
| | `kn-couple-terrain` | Soft ground under the multibody world: elastoplastic support rows that sink a load onto Bekker's curve and spring back. |
| | `kn-couple-traction` | Tyres on the multibody world: each wheel's gas-spring normal row, its paired series rows on the friction ellipse, its rolling resistance and its brake, set from the road under it each step. |
| | `kn-couple-machines` | The machines on the world: a driveline's rows, couplings and shaft drives on a world's hinges; an engine's intake air from the atmosphere; a pack and a synchronous machine on a network by the Norton handoff; each machine's power balance for the flow view; an engine's lubrication as a placed oil circuit. |
| | `kn-couple-air-water` | The air on the multibody world: each body's aero wrench, its stiff part as implicit damping, the cooling path's air through the radiators, rotors on their spinning shafts with a freewheel, wings in jets such as a rudder in its screw's wash, Froude–Krylov's heave push of the waves' own acceleration on a hull, and a wading engine's intake water locking its crank. |
| | `kn-couple-person` | The person in the world: fifteen segments as one tree, joint drives as implicit rows clamped to a person's strength, the balance controller standing and taking pushes with ankles and hips, walking on level ground over planned footfalls with the capture point steered by the stance foot, standing on uneven ground, the hands reaching and grasping controls and carried loads through capped rows, the seat belt's load-limited webbing, and the boot's sinkage in snow. |
| | `kn-couple-damage` | Wear made real in the networks: an aged or burst hose as an orifice from its line to the atmosphere, boiling brake fluid as a vapour pocket in the caliper that locks the pedal, and a relay's contacts eroding, carrying their resistance and welding shut on an inrush. |
| | `kn-couple-impact` | Impacts made real in the world: a crush zone's tubes as a crush row on its body against a barrier or two zones folding in series between two bodies (the weaker first), capped stage by stage at their rate-strengthened folding force and rigid once bottomed out, its work counted for the energy audit; and what it folds into, a cable pinched to earth that blows its fuse and a radiator holed to the atmosphere. |
| | `kn-couple-fire` | Fire made real in the world: a pool lit only when fuel, oxygen and a hot surface, a spark or lightning meet, knocked down by powder and lit again by a surface still past autoignition, smothered by foam; Heskestad's plume and Modak's radiant heat into nearby parts' heat networks; and a welded steel joint over the fire softening by EN 1993-1-2 until the world breaks it. |
| | `kn-couple-rigging` | What hitches one machine to another or to its load: jaws that close on a ball, a kingpin or a ring by where the two are, hold as their kind does, give way past their rating and let go when told. |
| | `kn-couple-sensors` | Sensors bolted to bodies: inertial units, satellite receivers and wheel-speed pickups, each reading the motion of its own mounting point with its real rate, lag, noise, bias and loss. |
| | `kn-couple-weather` | The weather on the world: the air engines and sensors breathe, rain and drying for the terrain's puddles, snow and the road's water and ice laid into its patches, lightning's flashovers as faults the breakers clear, a cup anemometer anywhere, and the rail head's state (wet, leaves, sanded) for its adhesion. |
| | `kn-couple-lod` | The one 240 Hz step driver: the world and its coupled domains in their fixed phases, and the level-of-detail manager at each frame boundary. |
| stress | `kn-stress` | The core stress gate: its monster scenes, their bench (`just stress`) and the fuzzer (`just fuzz`); the terrain's, the traction's, the machines', the weather's, the air-and-water and the damage-and-wear benches and scenes. |
| stress | `kn-stress` | The core stress gate: its monster scenes, their bench (`just stress`) and the fuzzer (`just fuzz`); the terrain's, the machines', the weather's, the air-and-water, the damage-and-wear and the person's benches and scenes. |
| game | `kn-shell` | Window, plugins, build stamp, performance overlay, fly camera, drawing helpers; what every lab shares: the stage its things are placed on in `f64`, the beats its world goes on in and the blending between them, the one owner of the bodies it draws, and `Space` to hold it. |
| | `kn-look-check` | The look's checks from inside a run (`--check`, `--uncull`), for the flicker test alone. |
| | `kn-agent-host` | The agent player's link, offscreen picture and input injection. |
| | `kn-flowview` | The flow view's material, shader and tubes. |
| | `kn-camera` | The person's first-person camera: the eye on the balance plan with the head's own motion scaled and clamped as feel, the horizon held (Horizon Lock), no spin in a fall, the field of view and the inspect zoom. |
| | `kn-lab-physics`, `kn-lab-networks`, `kn-lab-stress`, `kn-lab-terrain`, `kn-lab-machines`, `kn-lab-weather`, `kn-lab-air-water`, `kn-lab-damage`, `kn-lab-traction`, `kn-lab-person`, `kn-lab-lod`, `kn-lab-flicker` (the flicker test's own test) | The labs. |
| app | `kinetic` | `main.rs` and the build stamp. |
| tools | `kn-play`, `kn-visual-check`, `kn-guard`, `kn-forge`, `kn-validate` | The agent player's client; the flicker test (`just flicker`); the structural checks; the forge, the game's command line headless (every stress scene against its budget); the validation cases, against hand values, standards, ngspice and SciPy. |

Inside a crate: feature folders, `foo.rs` beside `foo/`, roots that only index, tests in `foo/tests.rs`, files
under 800 lines.

## Licence

The code is open source under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option. The game's assets,
world data, content and the name "Kinetic" are reserved: see [`ASSETS-LICENSE.md`](ASSETS-LICENSE.md).
