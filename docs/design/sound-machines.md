# Sound: every machine system audible

How hydraulics, pneumatics, electrical equipment, drivetrains, tracks, tyres, tools in soil, cranes, contacts, damage
and the person make their sound from their own simulated state (`kn-sound-machine`, `kn-sound-contact`; plan sections
14.1, 22.1 and 23). See [`sound.md`](sound.md) for the master architecture, and [`sound-engines.md`](sound-engines.md)
for engines.

`PLAN.md` §23 calls these systems the game's heart. In the first game machines "lacked sound". Here every system that
moves, flows, switches or breaks has a source, and most carry diagnostic information a technician would hear: a
starving pump, a slipping belt, a spalled bearing, a contactor chattering on low coil voltage.

**Clean-room rule:** models from published fluid-power, electrical-machine, gear, tyre/road and contact-acoustics
literature and standards. Nothing from any other game.

---

## 1. Four source kernels

Almost every machine sound is one of four kinds, so `kn-sound-machine` and `kn-sound-contact` share four kernels in
`kn-dsp`:

| Kernel | What it makes | Driven by | Example |
| --- | --- | --- | --- |
| **Order source** | Tones at integer multiples of a rotating frequency, with sidebands and a shaped noise floor; amplitudes per order from a physical spectrum × a path transfer function | Shaft or electrical frequency, load, pressure, current | Pump whine, gear whine, motor slot harmonics, transformer hum, fan blade pass |
| **Event (modal)** | An excitation pulse into a bank of damped resonators (modes) | A timestamped impulse with energy and material | Contactor clunk, cylinder end knock, track shoe impact, stone hitting a bucket |
| **Flow noise** | Broadband turbulence and jet noise with a Strouhal-scaled spectrum and Lighthill power scaling | Mass flow, velocity, pressure ratio, diameter | Air brake exhaust, relief valve hiss, leaks, dryer purge |
| **Friction** | A stick-slip oscillator or a rough-surface excitation into a modal bank | Sliding speed, normal force, surface roughness | Seal squeak, brake squeal, scraping, tyre squeal |

Absolute levels are physical: each source computes its sound power from the simulated state, anchored where possible
to published or datasheet sound power measured to its ISO test code (§15).

---

## 2. Hydraulics

Inputs from `kn-net-fluid` (node pressures, branch flows) and the parts (pump type, piston or tooth count,
displacement, hose geometry), plus cavitation and aeration indices ([`sound.md`](sound.md) §5).

### 2.1 Pumps and motors

- **Pumping frequency:** the dominant ripple is at `f_p = z · n` for `z` pistons, vanes or teeth at shaft speed `n`,
  with harmonics `k · f_p` to `k = 12` (Edge & Johnston 1990; Manring 2005). A 9-piston pump at 1,800 rpm whines at
  270 Hz and its harmonics.
- **Pressure dependence:** for piston pumps the ripple is dominated by the compression flow at port transition: the
  trapped volume `V_t` must be compressed by `ΔV ≈ V_t · p / β_eff`, so the ripple amplitude grows roughly in
  proportion to delivery pressure. The pump whine rises with load, as every operator knows. Gear and vane pumps add
  their kinematic flow ripple.
- **Line transfer:** fluid-borne ripple `Q_r` meets the delivery line's impedance. The main line from pump to valve
  block is a transmission line with wave speed `c_eff = sqrt(β_eff / ρ)` reduced by hose compliance (Korteweg's
  correction), evaluated analytically at each harmonic at 8 Hz control rate; standing waves in the hose make some
  harmonics stand out and shift with hose length, as on a real machine.
- **Radiation:** pressure ripple drives the pump casing, hoses, tank and the frame they are clamped to; radiated power
  uses the radiation efficiency of each (Bies, Hansen & Howard 2017, ch. 6). Rubber hose mounts reduce frame noise.
- **Cavitation:** when the simulated suction pressure falls toward vapour pressure (a long, thin or blocked suction
  line, cold thick oil, a clogged strainer), bubble collapse adds broadband crackle (1–10 kHz) growing as the
  cavitation index drops, and the ripple turns irregular. **Aeration** (a return line above oil level, a leaking
  suction fitting) makes the whine harsh and randomly modulated.
- **Motors** use the same model: travel motors, swing motors, winch motors, radial-piston cam-lobe wheel motors
  (frequency = lobes × pistons × shaft speed).

### 2.2 Valves

- **Relief valves:** when a relief is flowing, its dissipated hydraulic power `P = Q · Δp` sets a jet and cavitation
  hiss (acoustic efficiency per orifice flow, Bies et al. 2017 ch. 4). A poppet relief in its regulating range can
  squeal at the poppet's natural frequency `f = (1/2π) sqrt((k_s + k_flow) / m_p)` with the flow-force stiffness
  `k_flow` from the operating point (Hayashi, Hayase & Kurahashi 1997; Hős & Champneys 2012). The squeal's onset uses the published
  stability criterion at the simulated `Q` and `Δp`; damping orifices in the valve part suppress it. The groan of an
  excavator's boom hard against its stop is the main relief blowing off, straight from the simulation.
- **Spool valves:** metering-edge hiss `∝ Q · Δp`, rising to cavitation crackle at high pressure drop; a detent click
  and centring-spring clunk on manual levers (from the person's hand on the control).
- **Solenoid and pilot valves:** an armature clack at each energise and release event from the network.
- **Line knock:** a fast valve closure produces a pressure step in the network's compressible model; when a node's
  `|dp/dt|` exceeds a threshold, a knock event drives the line and its clamps' modal bank (the network itself omits
  water-hammer acoustics, `validation.md` §1).

### 2.3 Cylinders, hoses and accumulators

- **End of stroke:** the solver's end-stop impulse is an event into the cylinder's and structure's modal bank; a
  cushioned cylinder gives a smaller impulse, so it is quieter by itself.
- **Seal stick-slip:** at very low rod speed and high pressure, rod and piston seals can squeak. The 240 Hz solver
  gives the speed and seal normal force; the kilohertz squeak is a friction-oscillator model (elasto-plastic friction;
  Avanzini, Serafin & Rocchesso 2005) excited only when the speed sits in the Stribeck negative-slope region.
- **Hoses:** a burst releases the compressed oil's energy `≈ p² V / (2 β)` as a bang, followed by a spray jet hiss
  for as long as the network says oil is escaping; a pinhole leak hisses at its orifice velocity.
- **Accumulators:** silent in normal use; a ruptured bladder makes a gas-release event.

---

## 3. Pneumatics and air brakes

Inputs from `kn-net-fluid`'s compressible air network: receiver and chamber pressures, choked and subsonic mass flows
at every exhaust, leak and valve, compressor state.

### 3.1 Compressors

- **Piston compressors:** one intake and one discharge pulse per cylinder per revolution, through intake and
  discharge waveguides as for engines (`sound-engines.md` §3.3); reed valve flutter as a friction-free modal event per
  opening. Loaded and unloaded states differ in pulse amplitude, and the change of note when the governor unloads is
  heard.
- **Screw compressors:** lobe-passing tone at `lobes × male-rotor speed` and broadband flow noise.

### 3.2 Exhausts, purges and leaks: jet noise

Every air release is a jet. Subsonic jets radiate acoustic power `W ≈ K ρ U⁸ D² / c⁵` (Lighthill 1952) with the
spectrum peaking near Strouhal number `f D / U ≈ 0.2–0.3`. Choked releases (pressure ratio above about 1.9) are
under-expanded: they add broadband shock-associated noise and can add a screech tone (Tam 1995). From the network's
mass flow, pressure ratio and the outlet diameter:
- **Air dryer purge** when the governor cuts out: the classic sharp "psssht", decaying as the purge volume empties.
- **Relay and quick-release valve exhaust** on brake release; a parking (spring) brake's exhaust and the chamber
  pushrod clunk.
- **Leaks** from a cracked line, a loose fitting or a worn seal: a steady hiss at the leak's position, so it can be
  found by ear, as in a real workshop (`PLAN.md` §23.3).
- **Air suspension levelling valves** and **automatic drain valves** spitting water.

### 3.3 Horns and tools

- **Air horn:** a diaphragm valve driving a flared horn, modelled as a pressure-controlled valve on a conical-segment
  waveguide (Fletcher & Rossing 1998, ch. 14; Cook 2002, ch. 9). Pitch comes from the horn's length, tone and level
  from the supply pressure in the network; a low reservoir makes it sputter and fail, as a real one does.
- **Impact wrench:** hammer blows at the tool mechanism's simulated rate into the socket and fastener, with the air
  motor's vane-passing whine.
- **Breaker:** piston strikes into the steel tool and the ground's material (an event into both modal banks, and into
  the soil's granular crunch, §8).
- **Grinder and air motors:** vane-passing whine falling under load, plus the contact noise of the work (§9.2).

---

## 4. Electrical

Inputs from `kn-net-dc`, `kn-net-ac`, `kn-net-protection` and `kn-electric-machine`: state-change events, coil
voltages, currents, frequencies, slip, inverter switching frequency, flux ratio, arc power.

### 4.1 Contactors, relays and breakers

- **Closing:** armature impact, then contact impact and bounce, from a modal bank by size class (a signal relay's
  2–5 kHz click, a 400 A contactor's low clunk). Bounce count and spacing follow the contact's spring and moving mass
  (Holm 1967).
- **Opening:** a lighter click and spring release; under load, the opening arc (§4.4).
- **AC coil hum and chatter:** an AC contactor hums at twice mains frequency when its shading ring is damaged or its
  coil voltage is low; near drop-out, the simulated contactor toggling becomes audible chatter.
- **Breakers:** the mechanism's trip snap (event); a motor-charged breaker's spring-charging whir after closing.

### 4.2 Transformers

Core magnetostriction strains the laminations at twice the supply frequency, so a transformer hums at `2f` (100 Hz on
a 50 Hz grid, 120 Hz on 60 Hz) and its harmonics (Ver & Beranek 2006, ch. 22). Strain grows with the square of flux
density, so the hum level rises approximately as `40 log (B / B_rated)`: an over-fluxed transformer (high voltage,
low frequency, a sagging genset) is louder and harsher. Winding (load) noise from Lorentz forces adds at `2f` with
`∝ I²`. Absolute levels are anchored to the rating by the published IEC 60076-10 sound power data class; cooling fans
switch with the transformer's simulated temperature.

### 4.3 Motors and drives

- **Induction motors:** magnetic slot harmonics at
  `f = f_s · (k · R · (1 − s) / p ± n)`, `n ∈ {0, 2}`, for `R` rotor slots and `p` pole pairs (Yang 1981; Gieras,
  Wang & Lai 2006), so the motor's pitch falls slightly as slip rises under load; fan blade-pass and broadband noise;
  bearing noise (§9.3). A locked rotor or single-phasing motor hums loudly at `2f` (`machines-electric.md`).
  Star-delta changeover and direct-on-line inrush are heard as the simulated torque and current transients.
- **Variable-frequency drives:** PWM produces magnetic noise at the carrier `f_sw` and sidebands `f_sw ± k f_e`
  (Le Besnerais et al. 2010), heard as the familiar whine whose sidebands sweep with motor speed; a drive part with
  random PWM spreads it into a hiss.
- **Permanent-magnet traction motors:** tonal whine at the torque-ripple electrical orders (6th, 12th, 18th of
  `f_e`) plus inverter switching; field weakening changes the balance.
- **Synchronous generators and alternators:** slot harmonics and fan noise; a vehicle alternator's whine at its pole
  pairs, rising with its load current.

### 4.4 Arcs, faults and devices

- **Arcs:** an arc's sound pressure follows the time derivative of its input power (the principle of the singing arc;
  Duddell 1900). From the simulated arc power at contacts: crackle and buzz for a loose terminal, a `2f`-modulated
  rasp for an AC arc, a bang for an arc flash from the energy released in a fault.
- **Buzzers, beepers and sirens are parts:** a piezo buzzer at its resonance, an electromechanical bell's striker on
  its gong (modal), a motor siren at `ports × rotor speed` from the motor's simulated speed. An in-vehicle screen's beep
  is its own buzzer part sounding in the cab, not an interface sound (`sound-runtime.md` §4.2).
- **Lamps:** a fluorescent ballast's `2f` hum and a sodium lamp's buzz; LED drivers are silent.
- **Batteries:** a venting cell's burst and jet hiss in thermal runaway (`machines-storage.md`).

---

## 5. Drivetrain and PTOs

Inputs from `kn-drivetrain`: engaged gear pairs and tooth counts, mesh power, slip power, synchro clash, lash impacts,
chain and belt speeds and slip.

- **Gear whine:** mesh frequency `f_m = z · f_shaft` and harmonics, with sidebands at `f_m ± f_shaft` from shaft
  eccentricity; amplitude follows transmission error and load (Welbourn 1979; Smith 2003). Spur gears (a reverse
  idler, a straight-cut transfer case) whine far louder than helical ones; wear raises it.
- **Gear rattle:** unloaded gear pairs in a box at idle rattle when the engine's torque fluctuation exceeds the drag
  torque across their backlash (Singh, Xie & Comparin 1989); a dual-mass flywheel quiets it, through the simulated
  torsional state.
- **Lash clunk:** the solver's backlash gap-stop impulses (`machines-drivetrain.md`) are events: the clunk on tip-in.
- **Clutches and converters:** slip power gives a friction rasp; low slip speed at high temperature can squeal;
  synchro clash grinds at `z · Δω`; a release bearing whines while the pedal is held; a torque converter at stall
  roars with its slip power.
- **Chains:** meshing impacts at `teeth × sprocket speed` with chordal action (Binder 1956; ISO 10823).
- **Belts:** squeal when the simulated belt slips, at the belt span's transverse mode `f_n = (n / 2L) sqrt(T / μ)`.
- **PTOs and implements:** the PTO shaft's orders; a baler plunger's strokes and knotter clicks as events from the
  implement's own mechanism; mower blade passing with cutting noise from cutting power; a shear bolt's bang then the
  free-spinning shaft; a cam-type overload clutch ratcheting at its cam count × slip speed.

---

## 6. Tracks

Inputs from `kn-track` (`tracks.md`): track speed and tension, shoe contacts, roller loads, sprocket engagement,
steering slip.
- **Steel tracks:** shoe impacts at sprocket engagement at `v / pitch`; each road roller crossing link joints adds an
  impact train, so `N` rollers make a characteristic comb; grousers on asphalt clatter; worn pins and bushes
  (clearance) clank louder.
- **Rubber tracks:** lug thump at `v / pitch`, far quieter.
- **Skid steering** on hard ground: sliding power gives a scrape and squeal.

---

## 7. Tyres on every surface

Inputs from `kn-tyre` (`tyres.md`): rolling speed, per-contact slip and sliding power, load, pressure, tread type;
surface kind and texture from the world and `kn-terrain`; water film depth from `weather-precip.md`.

| Mechanism | Model | Source |
| --- | --- | --- |
| Rolling noise | Tread impact (below 1 kHz) and air pumping (above 1 kHz); level `L = A + B log₁₀(v / v_ref)` with `A`, `B` per surface and tyre class from published close-proximity data; the surface's mean profile depth shifts level and spectrum | Sandberg & Ejsmont 2002; ISO 11819-2 |
| Tread pattern | Tones at `v / tread pitch`, spread by the tread's pitch sequence (a tyre part parameter) | Sandberg & Ejsmont 2002 |
| Wet road | Splash and spray hiss growing with water film depth and speed, strongest above 1 kHz | Sandberg & Ejsmont 2002 |
| Gravel | Stone-crunch grains at a rate `∝ v × contact width × stone density`; stones flicked into wheel arches as impacts on the arch panel's modal bank, a stated stochastic model from speed and surface | §8 granular kernel |
| Mud | Suction release as the tread leaves cohesive soil (from soil moisture and cohesion), splash | `terrain.md` soil state |
| Snow | Compaction crunch from sinkage × width × speed; cold dry snow squeaks | `terrain.md` snow state |
| Squeal and scrub | Sliding power at high slip on high-grip surfaces excites tread-block stick-slip (0.5–1.5 kHz); low-speed scrub at full lock | Brush model slip (`tyres.md`) |
| Puncture and blow-out | Jet hiss from the leak (pressure and hole size); a blow-out bang from released gas energy `≈ p V / (γ − 1)` | `tyres.md` pressure and leak state |
| Suspension | Bump-stop and top-mount knocks from solver impulses; bush creak from rotation under load; rattles from loose parts (damage clearance) | `damage-wear.md` |

Pass-by levels of complete vehicles are validated against ISO 362-1 measurements and the UN R51.03 limit range for
the vehicle's class (§15).

---

## 8. Buckets, blades and soil

Inputs from `kn-terrain` (`terrain.md`): tool cutting power, soil failure events, soil kind and moisture, stone
strikes, and the soil ledger's mass transfer rate between tool, ground and truck bodies.

- **Cutting:** soil failure is granular, so the sound is granular synthesis: grains at a rate `∝ cutting power /
  energy per failure event`, each grain's spectrum by soil kind (dry sand hiss, gravel clatter, wet clay tearing, frozen
  ground cracking). A bucket's teeth hitting a stone are events into the bucket's steel modal bank.
- **Pouring:** soil leaving a bucket at the ledger's mass flow rate becomes a stream of particle impacts on whatever
  receives it: on a steel truck body each impact excites the body's plate modes, giving the deep drum of the first
  loads into an empty truck, which softens as soil cushions the floor (the receiving surface's material changes to
  soil as the ledger fills it).
- **Dozing and scraping:** a blade's sliding contact on stone uses the scrape kernel (§9.2); a vibratory roller's
  eccentric frequency comes from its motor's simulated speed.

---

## 9. Contacts, damage and wear

### 9.1 Modal banks from part shape and material

Every catalogue part is parametric (`PLAN.md` §18), so its modes can be computed when its mesh is generated:
- **Analytic families:** Euler–Bernoulli beams and box sections, Kirchhoff plates (the body designer's panels),
  cylindrical shells and tubes, solid blocks (Blevins 1979). Up to 48 modes per bank, culled below audibility.
- **Material table:** Young's modulus, density and loss factor per material (Cremer, Heckl & Petersson 2005), the
  same material ids the structure solver uses; radiation efficiency per mode from plate theory (Bies et al. 2017,
  ch. 6).
- **Gains:** each mode's gain at a contact point from its mode shape, so striking a panel's centre and its edge sound
  different (van den Doel & Pai 1998).
- **Cost of baking:** computed off-thread when the part's mesh is generated and cached with it (`≈ 2 KB` per bank).

### 9.2 Impacts, scraping and rolling

- **Impacts:** from each solver contact impulse above a threshold (top-N per step by energy). The excitation is a
  half-sine force pulse of the Hertzian contact duration `τ ≈ 2.87 (m*² / (R* E*² v_n))^(1/5)` (Johnson 1985, §11.4),
  so a hard, fast steel-on-steel hit is bright and a rubber or soil contact is dull, with no tuning (van den Doel,
  Kry & Pai 2001; O'Brien, Shen & Gatchalian 2002).
- **Scraping:** the sliding speed samples a fractal surface profile with the material's roughness, filtered by the
  contact's area, into both bodies' modal banks (van den Doel et al. 2001).
- **Rolling:** a low-pass rolling filter on the same excitation (Rath & Rocchesso 2005).

### 9.3 Damage and wear (`damage-wear.md` §3.5)

- **Yielding and buckling:** crumpling as a train of snap-through events at a rate `∝` plastic power; a groaning
  joint or yielding member as friction-excited modes at its hinge rotation rate.
- **Fracture:** released strain energy `U_e` sets a broadband impulse plus the ring of both fragments; glass dicing
  is a shower of fragment impacts (fragment count from the glazing model).
- **Bearings:** a spalled bearing produces impacts at its defect frequencies, which excite the housing's resonance
  (the envelope signature used in real diagnostics; Randall & Antoni 2011):
  ```text
  BPFO = (n_b / 2) · f_r · (1 − (d / D) cos φ)        BPFI = (n_b / 2) · f_r · (1 + (d / D) cos φ)
  ```
  for `n_b` rolling elements of diameter `d` on pitch diameter `D` with contact angle `φ`. Amplitude follows
  `spall_level`. A player with a stethoscope or the spectrum tool can tell an outer race from an inner one.
- **Brakes:** pad and disc squeal at disc modes (1–12 kHz) with onset by pressure, temperature and glazing
  (Kinkaid, O'Reilly & Papadopoulos 2003); worn-through pads grind metal on metal.
- **Worn bushes and pins** clunk on load reversal in proportion to `clearance_mm`.

### 9.4 Debris aggregation

A collapse or pile-up can produce tens of thousands of contacts a second (the 100,000-member collapse of
`damage-wear.md`). Per 128-sample block, events are binned by 0.5 m cell and material; the top 64 by energy across the
scene are rendered as individual modal events; the rest of each cell becomes one debris texture voice whose energy and
spectral centroid match the sum. Total sound energy is conserved, and the cost is bounded.

---

## 10. Cranes and lifting

- **Winches:** the drive's hydraulic or electric orders and gearbox mesh; rope spooling gives a soft thump at each
  grooving crossover (twice per drum revolution on a two-crossover drum) and a step in note at each layer change.
- **Ropes:** a snatch load (a tension jump in the solver's rope) rings the rope's transverse modes,
  `f_n = (n / 2L) sqrt(T / μ)`; wind on ropes is in `sound-world.md` §2.
- **Slewing:** pinion mesh whine at its teeth × motor speed; slew brake release and engage clunks (events).
- **Telescoping booms:** wear pads scraping along sections; sequencing pins and locks clunking.
- **Outriggers:** cylinder sounds and the pad's ground contact thump.
- **Warnings:** the load moment limiter's buzzer is a part in the cab (§4.4).
- **The load:** set down, swung into something or dropped, it is an impact event with its own mass and material.

---

## 11. Rotors, propellers and boats (`air-water.md` §3.4)

- **Rotors and propellers:** loading and thickness tones at blade-passing harmonics `m N_b Ω / 2π`, amplitudes by
  Gutin's harmonic solution from the simulated thrust, torque and tip Mach number (Gutin 1936); blade–vortex
  interaction slap as impulsive events scaled by the simulation's BVI index; sharpening impulsive noise as tip Mach
  approaches 0.9.
- **Boats:** propeller cavitation crackle from the Burrill index, hull slam thuds from slam impulses, planing hiss from
  spray rate, water-jet and floodwater rush from their flows.

---

## 12. The person (`person.md`)

From `PersonAudioSnapshot`: footstep impulses into the ground material (modal for wood and steel decks, granular for
gravel, snow and leaves, wet and muddy variants), clothing rustle at limb speed, breathing at the physiology model's
rate and depth (filtered noise through a simple vocal-tract formant filter; Cook 2002), hand and tool clicks, ladder
rungs, splashes. In first person, the body's sounds are heard at the head.

---

## 13. Data layout

```rust
/// A timestamped discrete event from the simulation, carried in a lock-free queue per step.
pub struct SoundEvent {
    pub step: u64,                 // simulation step index
    pub frac: f32,                 // position within the step, 0..1, for sample-accurate timing
    pub source: SourceId,          // the emitting part's sound source
    pub kind: EventKind,           // Impact, Switch, EndStop, Burst, Fracture, Strike, ...
    pub position: [f32; 3],        // world position, metres (relative to a floating origin)
    pub energy: Joules,            // or impulse, by kind
    pub normal_speed: MetersPerSecond,
    pub materials: (MaterialId, MaterialId),
}

/// A continuous tonal source: orders of a rotating frequency.
pub struct OrderSource {
    pub base: Hertz,               // shaft or electrical frequency, ramped per block
    pub orders: SmallVec<[OrderLine; 16]>, // order number, amplitude, phase, sideband spacing
    pub noise: BandNoise,          // shaped broadband floor
    pub path: PathTransferId,      // line or casing transfer evaluated at 8 Hz
}
```

Each simulation step publishes at most 4,096 events into a fixed ring; overflow keeps the highest-energy events and
counts the rest (shown in the performance overlay's sound panel).

---

## 14. Budgets (128-sample block, one M4 P-core, NEON f32; to be measured)

| Voice | Cost | Typical count in S-M1 |
| --- | --- | --- |
| Hydraulic pump with line transfer | ≈ 3 µs | 30 |
| Relief or valve flow noise | ≈ 1 µs | 20 |
| Order source (gear, motor, fan, transformer) | ≈ 1.5 µs | 60 |
| Modal event (16–48 modes) | ≈ 1.5–3 µs | up to 128 concurrent |
| Jet noise voice | ≈ 1 µs | 16 |
| Granular soil or gravel stream (pooled grains) | ≈ 6 µs | 8 |
| Tyre voice (rolling + texture + wet) | ≈ 2 µs | 40 |
| Track voice | ≈ 3 µs | 10 |

Modal banks: ≤ 4 MB for all cached parts in a scene. Event rings: 4,096 × 32 B × 2 buffers.

---

## 15. Validation

Tests (hand-calculated, `sound-runtime.md` §5.1):

| ID | Case | Expected | Tolerance |
| --- | --- | --- | --- |
| **SND-09** | Transformer on a 50 Hz supply, then 60 Hz | Hum lines at 100, 200, 300 Hz; then 120, 240, 360 Hz | ±0.1 Hz |
| **SND-10** | Induction motor, `p = 2`, `R = 28` rotor slots, `f_s = 50 Hz`, slip `0.03` | Slot harmonics at 679, 579 and 779 Hz | ±0.5 Hz |
| **SND-11** | Gear of 23 teeth at 1,800 rpm under load | Mesh line at 690 Hz with sidebands at 660 and 720 Hz | ±0.1 Hz |
| **SND-12** | Steel sphere, radius 10 mm, on a steel half-space at 1 m/s (`E = 210 GPa`, `ν = 0.3`, `ρ = 7,850 kg/m³`) | Hertzian contact duration 69 µs (Johnson 1985), so the excitation's first spectral null near `1.5 / τ ≈ 22 kHz` | ±2 % |

**Reference measures** (`sound-runtime.md` §5.3), where recordings are missing or as anchors:
- hydraulic pumps: ISO 4412-1 airborne noise and datasheet `L_pA` at rated pressure and speed;
- earth-moving machinery: ISO 6395 sound power and the guaranteed sound power limits of Directive 2000/14/EC (for
  example a hydraulic excavator above 15 kW, `L_WA ≤ 80 + 11 lg P` dB at stage II);
- transformers: IEC 60076-10; rotating machines: IEC 60034-9;
- vehicles: ISO 362-1 pass-by against UN R51.03 limits; tyres: ISO 11819-2 close-proximity levels;
- general sources: ISO 3744 sound power from the simulated machine measured on a virtual hemisphere.

**Edge cases:** a pump at zero speed or zero displacement (silent, no denormal tails); pressure beyond the hose
rating (the network bursts it; sound follows); thousands of solenoid events in one step (the event ring keeps the
loudest); a machine edited while running (its banks and paths rebuilt off-thread, crossfaded); a bearing with no
geometry data (falls back to its family's defaults, logged once).

---

## 16. References

- Avanzini, F., Serafin, S., & Rocchesso, D. (2005). Interactive simulation of rigid body interaction with
  friction-induced sound generation. *IEEE Trans. Speech and Audio Processing*, 13(5), 1073–1081.
- Bies, D. A., Hansen, C. H., & Howard, C. Q. (2017). *Engineering Noise Control* (5th ed.). CRC Press.
- Binder, R. C. (1956). *Mechanics of the Roller Chain Drive*. Prentice-Hall.
- Blevins, R. D. (1979). *Formulas for Natural Frequency and Mode Shape*. Van Nostrand Reinhold.
- Cook, P. R. (2002). *Real Sound Synthesis for Interactive Applications*. A K Peters.
- Cremer, L., Heckl, M., & Petersson, B. A. T. (2005). *Structure-Borne Sound* (3rd ed.). Springer.
- Duddell, W. (1900). On rapid variations in the current through the direct-current arc. *Journal of the Institution
  of Electrical Engineers*, 30(148), 232–283.
- Edge, K. A., & Johnston, D. N. (1990). The secondary source method for the measurement of pump pressure ripple
  characteristics. *Proc. IMechE Part A*, 204, 33–46.
- Fletcher, N. H., & Rossing, T. D. (1998). *The Physics of Musical Instruments* (2nd ed.). Springer.
- Gieras, J. F., Wang, C., & Lai, J. C. (2006). *Noise of Polyphase Electric Motors*. CRC Press.
- Gutin, L. (1936). On the sound field of a rotating propeller. NACA TM 1195 (translation, 1948).
- Hayashi, S., Hayase, T., & Kurahashi, T. (1997). Chaos in a hydraulic control valve. *Journal of Fluids and
  Structures*, 11(6), 693–716.
- Holm, R. (1967). *Electric Contacts: Theory and Application* (4th ed.). Springer.
- Hős, C., & Champneys, A. R. (2012). Grazing bifurcations and chatter in a pressure relief valve model. *Physica D*,
  241(22), 2068–2076.
- Johnson, K. L. (1985). *Contact Mechanics*. Cambridge University Press.
- Kinkaid, N. M., O'Reilly, O. M., & Papadopoulos, P. (2003). Automotive disc brake squeal. *Journal of Sound and
  Vibration*, 267(1), 105–166.
- Le Besnerais, J., Lanfranchi, V., Hecquet, M., & Brochet, P. (2010). Characterization and reduction of audible
  magnetic noise due to PWM supply in induction machines. *IEEE Trans. Industrial Electronics*, 57(4), 1288–1295.
- Lighthill, M. J. (1952). On sound generated aerodynamically. I. General theory. *Proc. Royal Society A*, 211,
  564–587.
- Manring, N. D. (2005). *Hydraulic Control Systems*. Wiley.
- O'Brien, J. F., Shen, C., & Gatchalian, C. M. (2002). Synthesizing sounds from rigid-body simulations. *Proc. ACM
  SIGGRAPH/Eurographics Symposium on Computer Animation*, 175–181.
- Randall, R. B., & Antoni, J. (2011). Rolling element bearing diagnostics: a tutorial. *Mechanical Systems and Signal
  Processing*, 25(2), 485–520.
- Rath, M., & Rocchesso, D. (2005). Continuous sonic feedback from a rolling ball. *IEEE MultiMedia*, 12(2), 60–69.
- Sandberg, U., & Ejsmont, J. A. (2002). *Tyre/Road Noise Reference Book*. Informex.
- Singh, R., Xie, H., & Comparin, R. J. (1989). Analysis of automotive neutral gear rattle. *Journal of Sound and
  Vibration*, 131(2), 177–196.
- Smith, J. D. (2003). *Gear Noise and Vibration* (2nd ed.). Marcel Dekker.
- Tam, C. K. W. (1995). Supersonic jet noise. *Annual Review of Fluid Mechanics*, 27, 17–43.
- van den Doel, K., & Pai, D. K. (1998). The sounds of physical shapes. *Presence*, 7(4), 382–395.
- van den Doel, K., Kry, P. G., & Pai, D. K. (2001). FoleyAutomatic: physically-based sound effects for interactive
  simulation and animation. *Proc. ACM SIGGRAPH*, 537–544.
- Vér, I. L., & Beranek, L. L. (2006). *Noise and Vibration Control Engineering* (2nd ed.). Wiley.
- Welbourn, D. B. (1979). Fundamental knowledge of gear noise: a survey. *Proc. IMechE Conference on Noise and
  Vibration of Engines and Transmissions*, C117/79, 9–14.
- Yang, S. J. (1981). *Low-Noise Electrical Motors*. Clarendon Press.
- Standards: ISO 4412-1; ISO 6395; ISO 3744; ISO 362-1; ISO 10823; ISO 11819-2; IEC 60076-10; IEC 60034-9;
  UN Regulation No. 51 (03 series); Directive 2000/14/EC.
