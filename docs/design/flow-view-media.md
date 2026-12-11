# The flow view: each medium

Domain specification of the flow view's visual language, medium by medium: which solver value drives which visual
channel, by what function, with what scale, and what happens at the edges. Master: [`flow-view.md`](flow-view.md).
Rendering techniques and budgets are in [`flow-view-runtime.md`](flow-view-runtime.md); the ghosted body and cutaways in
[`flow-view-glass.md`](flow-view-glass.md).

**Rule for this document:** every row of every table names its solver source. A visual whose source is not modelled is
drawn as *not modelled* (a fine hatch and a tooltip saying so), never invented ([`flow-view.md`](flow-view.md) §9,
risk 6).

---

## 1. The contract

### 1.1 Channels and what each may carry

| Channel | Carries | Perceptual basis |
| --- | --- | --- |
| **Hue** | Kind: what flows (voltage band, medium, system) | Categorical; at most six hues together in one lens, each also coded by texture or band pattern (Ware 2020, ch. 4; Okabe & Ito 2008) |
| **Lightness** (OKLab `L`) | Amount: power, pressure, density, utilisation | Ordered and uniform (Ottosson 2020; CIE 15:2018); magnitudes compressed logarithmically where they span decades, as perceived brightness is a power law (Stevens 1957) |
| **Motion** | Direction and rate of transport | The strongest preattentive cue (Ware 2020, ch. 5); direction read from the pattern's asymmetric front edge |
| **Spatial frequency** (pattern density) | Loading or rate share (with speed, §1.2) | Separable from speed and hue |
| **Texture** | Regime: pulses (electric), particles (liquid), wisps (gas), bands (mechanical), streaks vs eddies (laminar vs turbulent), bubbles | Distinguishes media without hue |
| **Glow** (emission above the surface) | Heat, and only heat or overload: blackbody above the Draper point; the "live" glow of an energised idle conductor | Reserved, so glow always means "hot" or "live" |
| **Geometry** | Real shape and position: rotation angle, rod travel, spool position, free surface, hose straightening under pressure | Physical, from `kn-physics` and the builder's rods |

Every value is a frame mean from the cumulative counters unless stated ([`flow-view-runtime.md`](flow-view-runtime.md)
§1.2), so a 240 Hz ripple never strobes.

### 1.2 The flux principle and the two electric modes

For any conductor, a pattern of linear feature density `n` (features per metre) moving at speed `v` passes a point at
rate `r = n v`. If each feature stands for a fixed quantum `q` of what is transported, then `r = flow / q`, and at a
junction the features in equal the features out. This makes Kirchhoff's current law, the continuity of mass and the
balance of power visible.

| Medium | Speed `v` | Quantum `q` | Conserving? |
| --- | --- | --- | --- |
| Liquid | Real mean velocity `Q / A` | A fixed volume per particle; so `n = A / q` and a bigger bore carries more particles a metre | Always, in both layers |
| Gas | Real mean velocity `ṁ / (ρ A)` | A fixed mass per wisp feature | Always |
| Shaft power | `k_v · (|ω| / ω_ref)^½` (declared) | A fixed energy per band | Always within the mechanical scale; bands thin out across a lossy stage |
| Electricity, **legible mode** (default) | Logarithmic in `|I|` (§2.1) | None: density shows loading instead | No; legible across a million to one |
| Electricity, **conserving mode** (engineering, or a lesson) | `k_v · (|I| / I_ref)^½` | A fixed charge per pulse, `q = 1, 2 or 5 × 10^k C`, chosen so the busiest visible conductor passes about 8 pulses a second | Yes; the legend states "1 pulse = 0.5 C" |

The quantum of each scale is chosen per lens from the visible conductors with hysteresis (it changes only when the
busiest conductor's rate leaves 3 to 20 a second for 2 s), and the change is announced in the legend. Splitting rate
into speed and density by a square root keeps both inside their legible ranges for a 100-to-1 span of flow; beyond that
the slow end crawls, which is true (a 10 mA LED on a 100 A circuit really carries a ten-thousandth of the charge).

### 1.3 Speed limits and blur

A pattern of feature spacing `1/n` moving `v / 60` metres a frame aliases once it moves more than half a spacing a
frame. Every pattern is therefore **prefiltered in time**: the shader integrates the pattern over the shutter interval
`t_s` (1/120 s, a 180° shutter, shared with the rendering design's motion blur so the two agree), a box blur of
length `v t_s` along the conductor, evaluated analytically for the dash, particle and band profiles (Korein & Badler
1983; Potmesil & Chakravarty 1983).
Fast flows therefore streak, as they would on film, and never run backwards. Slow motion (`T`, the simulation's own
clock slowed) resolves them. Periodic phenomena of known frequency `f` (exhaust pulses, firing, ripple) are drawn with
their amplitude scaled by a smooth low-pass `H(f) = exp(−(f / 24 Hz)²)`, so they fade to their mean above the frame's
Nyquist band instead of beating ([`flow-view-runtime.md`](flow-view-runtime.md) §2).

---

## 2. Electricity

### 2.1 DC conductors (`kn-net-dc`: `Cable`, `Battery`, busbars)

Look: a translucent jacket in the cable's real insulation colour at low opacity, around a **glowing core** in the
voltage band's hue, carrying **energy pulses** with a sharp front edge in the direction of current.

| Channel | Source (per cable, frame mean) | Function (legible mode) |
| --- | --- | --- |
| Pulse direction | Sign of `Ī` (`Cable::current`, conventional current) | From the higher to the lower potential through a load; from − to + inside a source |
| Pulse speed (m/s) | `|Ī|` | `v = 1.6 · log10(1 + |Ī| / 1 mA) / log10(1 + 10⁶)`: 1 mA → 0.08, 1 A → 0.80, 100 A → 1.33, 1 kA → 1.60 |
| Pulse density (/m) | Loading `u = |Ī| / I_rated` (rating from the cable's size and installation, IEC 60364-5-52) | `n = 4 · (0.5 + 1.5 · min(u, 1.5))` |
| Core lightness | Transmitted power `P = |V̄ · Ī|`, `V̄` the conductor's mean potential against its return | OKLab `L = 0.45 + 0.50 · log10(1 + P / 0.1 W) / 7` (0.1 W → 1 MW) |
| Core hue | Nominal voltage band of the network | §2.2 |
| Live-but-idle glow | `|V̄| > 1 V` and `|Ī| < 1 mA` | A steady dim core (`L = 0.40`) in the band's hue, no pulses: an energised, unloaded conductor still looks live, as it is dangerous |
| Overload glow | Conductor temperature `T` (`Cable::temperature`, its heat node) against its insulation limit (70 °C PVC, 90 °C XLPE; IEC 60364-5-52) | A warm sheath rising from the limit to +50 K; real blackbody emission above about 525 °C (§6.1) |
| Jacket | The builder's insulation colour | 15 % opacity, Fresnel rim only |

Conserving mode replaces speed and density by §1.2's rule. A dead conductor (no potential, no current) is dark: jacket
only.

### 2.2 Voltage bands and their hues

Bands follow IEC 60449's classes, split inside low voltage at the cable rated-voltage classes (300/500 V against
450/750 V and 0.6/1 kV), matching the rendering design's palette (`rendering-atmosphere-effects-flow.md` §5.2).
Values are starting points in sRGB; `kn-flow-map` fixes them in OKLab with the checks of
[`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §6.1.

| Band | Range (nominal) | Examples | Hue | Start value |
| --- | --- | --- | --- | --- |
| ELV | ≤ 50 V AC, ≤ 120 V DC | 12, 24, 48 V vehicle systems, control circuits | Warm amber | `#E69F00` (Okabe–Ito orange) |
| LV-1 | to 300 V to earth | 120/230/240 V single-phase, DC links up to 300 V | Sky blue | `#56B4E9` |
| LV-3 | to 1,000 V AC, 1,500 V DC | 400/690 V three-phase, 400–800 V traction packs | Violet | `#9A6FD8` (derived; ΔE-checked against the other two) |
| HV | above | The world's 11 and 33 kV feeders | Reddish purple, lighter | `#CC79A7` |

### 2.3 Batteries, busbars, windings and devices

| Part | Solver source | Visual |
| --- | --- | --- |
| Battery / pack (`Battery`, `machines-storage.md`) | Per cell: SoC, current, temperature; pack terminal voltage | Each cell shows a fill level (SoC) in the band's hue; pulses leave the + terminal on discharge and enter it on charge; a cell warmer than its neighbours carries the heat sheath; a weak cell (low SoC or high resistance) stands out by its level |
| Busbar | Current density `J = I / A` | Core lightness by transmitted power; a hot joint (a loose bolt's contact resistance, `damage-wear-wear-faults.md` Holm contacts) glows by its own heat node |
| Windings (motors, generators, transformers, coils) | Winding currents, copper loss, temperature | Turns glow in the band's hue by current; the heat sheath by temperature |
| Fuse (`Fuse`, `kn-net-protection`) | Thermal state `θ` against `k^a`; blown flag | The element warms visibly as `θ → k^a`; blown: a gap with a dark, sooted envelope and a fault marker |
| Relay, contactor (`Relay`) | Coil current, contact state | Coil glows when energised; contacts drawn open or closed at their real state; a chattering relay shows each change |
| Lamp (`Lamp`) | Filament temperature | Real emission (`rendering-lighting.md` §4), not a flow-view effect |
| Diode, chopper | Current; duty (averaged) | Pulses pass one way only; a chopper's output carries the averaged current, with its duty shown in the engineering read-out (switching itself is averaged by the model and stated so) |

### 2.4 AC and three-phase (`kn-net-ac`: phasors per phase)

The solver works in RMS phasors rotating at the network's frequency; 50 Hz cannot be drawn at 60 fps without beating.
The flow view shows AC on a **stroboscopic display clock**: each network's phasors rotate in the picture at
`f_shown = 1 Hz · f / f_nominal` (a 50 Hz set at 49 Hz shows 0.98 Hz), so every phase relation is exact and the motion
is 50 (or 60) times slower than life, as a stroboscope flashing just under mains frequency shows it. The legend says
"AC shown slowed: 50 Hz → 1 Hz".

| Channel | Source (per conductor, per phase) | Function |
| --- | --- | --- |
| Travelling shimmer | Real power `P_k = Re(V_k I_k*)` | A wave `cos(κ s − ω_shown t + arg I_k)` along the conductor, travelling in the direction of `P_k` (source to load), its lightness by `log |P_k|` as §2.1 |
| Standing "breathing" | Reactive power `Q_k = Im(V_k I_k*)` | A standing component of weight `|Q_k| / |S_k|`: energy sloshing back and forth, which is what reactive power is (Poynting's theorem; IEEE 1459-2010 definitions) |
| Phase order | `arg` of each phase | The three shimmer waves are 120° apart in the display clock, so the phase sequence L1 → L2 → L3 is visible; a swapped pair visibly reverses it (and the motor really runs backwards) |
| Phase identity | Conductor role | Identification rings at terminals in IEC 60445 colours (brown, black, grey; blue neutral; green-and-yellow PE) |
| Neutral | Neutral current (unbalance, triple harmonics not modelled: stated) | Lit only by real neutral current; a balanced load leaves it dark |
| Power factor | `arg V_k − arg I_k` | In the engineering read-out and on the phasor glyph; in the plain view the breathing share says it |

Each AC network (island) keeps its own display clock. Where two islands meet (an open breaker, a synchronising
breaker, an automatic transfer switch, a set paralleling onto the grid) a **phasor glyph** shows their true relative
angle `δ` rotating at the **real slip frequency**, not slowed, because that is what a synchroscope shows and what the
operator acts on (`machines-electric.md` §4.3). The synchroscope part itself is a real instrument and reads the same.

### 2.5 Earth, earth faults, arcs and sparks

1. **Earth.** Protective-earth conductors are drawn green-and-yellow striped and dark. Any current in them (from a
   `Fault` of an earth kind, an insulation failure, a leaking appliance) lights them with pulses and places a fault
   marker at the fault's location. Exposed conductive parts take a **touch-voltage glow** when their potential to earth
   exceeds the conventional limits (50 V AC, 120 V ripple-free DC; IEC 60364-4-41, IEC 61140): the chassis of a
   faulty machine visibly becomes dangerous before anyone touches it.
2. **Arcs** are drawn only from solver events (`flow-view.md` §3.3): a contact opening under current above the
   minimum arc current and voltage of its contact material (Holm 1967), a breaker interrupting, a fuse operating, an
   arcing fault. Each event carries the location, the interrupted current, the arc voltage, the arc energy
   `E = ∫ V_arc I dt` and its duration.
   - **The arc column:** an emissive ribbon between the contacts, its shape a midpoint-displaced polyline hashed from
     the event id (deterministic), its radiance proportional to arc power `V_arc I`, its colour the blue-white of an
     air arc with a copper-vapour green fringe; drawn integrated over the frame it falls in, so a 5 ms AC arc is one
     bright frame, as a camera sees it.
   - **DC arcs** have no current zero; if the model sustains the arc (an under-rated DC switch), the column persists
     and heats its surroundings through `damage-wear-impacts.md`'s fire model.
   - **Sparks:** molten droplets, their count `N = η E / e_d` with `e_d` the energy to heat and melt a 0.1 mm copper
     droplet (`m (c_p ΔT + L_f) ≈ 2.4 mJ`) and `η = 0.01` the share of arc energy eroding the contact (a stated
     assumption, checked against slow-motion reference footage of breaker and fuse operation); each flies
     ballistically with air drag and cools by radiation and convection, its colour its blackbody temperature until it
     goes dark near 800 K. GPU particles, deterministic seeds from the event id.
   - The photosensitivity limiter applies ([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §6.3).
3. **Short circuits** show as extreme pulse density and lightness in the faulted path, the conductor heating in real
   time, the protective device operating with its arc, and everything downstream going dark.

### 2.6 Machines and drives (`machines-electric.md`)

| Machine | Solver source | Visual |
| --- | --- | --- |
| Synchronous generator | Load angle `δ`, excitation current, stator currents, AVR state | Rotor poles turn at the real shaft angle; the stator's resultant field is drawn as a soft lobe offset from the rotor by the true load angle, so load visibly pulls the field ahead; the exciter glows with field current |
| Induction motor | Slip `s`, stator and rotor currents | The rotating field is drawn **relative to the rotor**, turning at the true slip frequency `s f` (slow, alias-free and physically meaningful); rotor bars glow with rotor copper loss, so a stalled motor's cage glows hot |
| Star–delta, soft starter, DOL | Contactor states, currents | The changeover is visible as contactor states and the current step |
| VFD | Output frequency and current, DC-link voltage | Output shimmer on the display clock at the drive's frequency; the DC link as a DC bus; switching averaged (stated) |
| PMSM and inverter | `d`, `q` currents, electrical angle | Field lobe from the true electrical angle relative to the rotor (`q` axis lead); in the cutaway only |
| DC motor, alternator, starter | Armature current, speed | Windings by current; the starter's pinion engagement is a real part motion |
| Transformer | Winding currents, core flux ratio `B/B_rated` (requested of `machines-electric.md` by sound) | Core glows faintly by flux ratio; near saturation it brightens; windings by current |

### 2.7 Edge cases

| Case | Behaviour |
| --- | --- |
| Current reverses (battery charging after cranking) | Pulses decelerate through zero and reverse: travel is the integral, so there is no jump |
| Floating conductor held only by `gmin` | Dead (`|V|` below 1 V) or live-but-idle; never pulses from `gmin` leakage (below 1 mA) |
| Network fails to converge (`Report` not converged) | The frame keeps the last converged values, and the network's conductors carry a small "solver" badge in both layers; the failure is logged for the agent player |
| Very short conductor (< 2 cm) | No pattern: core colour and lightness only |
| Very long conductor (a 10 km feeder) | Travel kept in `f64` modulo the pattern period, so no precision loss ([`flow-view-runtime.md`](flow-view-runtime.md) §3.2) |
| Harmonics, switching transients below 1 ms | Not modelled by the solver; the engineering read-out says so; nothing is drawn for them |
| A part breaks off with live cables | The severed ends are ends of real conductors: if the break opens under current, the switching event draws its arc |
| Mixed DC and AC in one part (a charger, an inverter) | Each side in its own band and form; the converter's losses go to the Sankey |

---

## 3. Liquids (`kn-net-fluid`: hydraulics, fuel, coolant, lube, water)

### 3.1 The medium's real colour, and how media stay distinct

Each liquid is rendered in its **real colour by absorption**: the fluid's definition carries an absorption coefficient
for red, green and blue (`σ_a`, 1/m; a field requested of the fluid's definition in `kn-net-fluid` and
`docs/catalogue/fluids.md`), and the colour seen through a hose of bore `d` is `exp(−σ_a d)` (Beer–Lambert), so a thin
line looks pale and a reservoir deep, as in life. Ageing darkens it from the degradation state
(`damage-wear-wear-faults.md`: soot, oxidation and water in oil; water in brake fluid).

| Medium | Real appearance (new) | Ages to | Identification band pattern |
| --- | --- | --- | --- |
| Mineral hydraulic oil (`HYDRAULIC_OIL`) | Clear honey-amber | Darker amber; milky when water-contaminated (emulsion scattering) | Double ring |
| Diesel (`DIESEL`) | Pale straw | Unchanged; red where a region dyes off-road fuel (a setting of the fuel, not of the view) | Ring with chevron |
| Petrol | Nearly clear, faint yellow | — | Ring with two chevrons |
| Coolant (`COOLANT`) | By its chemistry: green (silicate), orange or pink (organic acid), yellow (hybrid), blue | Brown with rust; oily if a head gasket leaks | Wavy ring |
| Engine oil | Amber | Brown to black with soot (`oil_soot`) | Dotted ring |
| Gear and transmission oil, ATF | Amber; ATF dyed red | Darker, burnt-smelling brown | Dotted double ring |
| Brake fluid | Clear to pale amber | Darker amber with absorbed water | Ring with bar |
| Water | Clear, faintly blue in depth | Turbid when dirty | Plain ring |
| Biodegradable hydraulic fluids, DEF | Pale or clear | — | Double ring, open |

Similar real colours (hydraulic oil, engine oil, gear oil) are told apart by **texture and band pattern**, never hue
alone: identification rings at every fitting and every 1.5 m, in the system accent palette, follow the real practice of
banding pipes by content (BS 1710; ISO 14726 on ships) in our own CVD-checked colours and patterns. A setting switches
the whole liquid to its system accent colour (owner question 4 in [`flow-view.md`](flow-view.md) §10.2).

### 3.2 Motion: real velocity, real profile, real regime

| Channel | Source (per hose, frame mean) | Function |
| --- | --- | --- |
| Particle direction and mean speed | `Q̄ = Δthroughput / Δt` (`Hose::flow`); `v̄ = Q̄ / A` (`Hose::velocity`) | Real speed, 1 : 1 |
| Particle density | Bore area `A` | A fixed volume per particle `q`, a view scale (1, 2 or 5 × 10^k mL, chosen as §1.2 so the largest visible bore carries at most 80 particles a metre; 2 mL gives a 10 mm bore 39 a metre), so the pass rate is `Q / q` and junctions conserve |
| Radial profile | The solver's blend weight `w` (0 laminar, 1 turbulent; `Hose`'s friction law, `Re` from 2,300 to 4,000) | Particles ride four radial rings `r/R ∈ {0, 0.4, 0.7, 0.9}`; ring `i` travels `f_lam(r_i) A + f_turb(r_i) B` with `A = ∫ (1 − w) v̄ dt`, `B = ∫ w v̄ dt`, `f_lam = 2 (1 − r²)` (Hagen–Poiseuille) and `f_turb = (1 − r)^{1/7} / 0.817` (the one-seventh power law; White 2011, §6.6). Laminar flow visibly leads at the centre; turbulent flow moves as a flat front. Integrating the two parts separately keeps each ring's travel continuous when `w` changes |
| Eddies | `w`, `Re`, bore | Curl-noise swirl added to particle paths, amplitude by the turbulence intensity `I ≈ 0.16 Re^{-1/8}` (Russo & Basse 2016) times `w`, feature size the mixing length `0.14 R` (Nikuradse via Schlichting & Gersten 2017), advected at the mean speed; zero in laminar flow |
| Streaks | Speed against the shutter | Particles become streaks of length `v t_s` (§1.3) |

### 3.3 Pressure, tension and temperature

| Channel | Source | Function |
| --- | --- | --- |
| Pressure glow | Mean gauge pressure along the hose `p̄` (`Hose::pressure`) against its rated working pressure (the hose's layline, builder) | A soft inner luminance `L += 0.25 · clamp(p̄ / p_rated, 0, 1)`; above rated, a slow warning pulse (≤ 1 Hz) and a marker |
| Suction | `p̄ < 0` gauge | The inner glow dims and cools towards a grey; at the cavitation floor, bubbles (§3.5) |
| Taut look | The hose's real shape under pressure (`builder-routing.md` §6.4: the rod model straightens a pressurised hose) | Geometry, not a shader trick |
| Thermal sheath | Fluid temperature (the line's heat node, `kn-net-heat`) outside its normal band (oil above 80 °C or below 0 °C; coolant above 105 °C) | A thin outer tint from the heat lens's map at 40 % strength; full in the Heat lens |

### 3.4 Components

| Part | Solver source | Visual |
| --- | --- | --- |
| Pump (`Pump`) | Shaft angle (`Pump::angle`), flow, pressure rise, torque | Rotates at its real angle; in cutaway, its gear, vane or piston elements at their phase (§3 of [`flow-view-glass.md`](flow-view-glass.md)); outlet particles leave at the real flow; a variable pump's swashplate at its displacement fraction |
| Hydraulic motor (`HydraulicMotor`) | Speed, flow, pressure drop | As a pump in reverse |
| Relief valve (`Relief`) | Opening, flow, `Δp` | When cracked, a jet of particles into the tank line at the orifice's real speed `√(2 Δp / ρ)` (hundreds of m/s, so a bright streak), and a heat shimmer in the oil downstream: the throttling power `Δp Q` all becomes heat, and the Sankey shows it as a loss |
| Check valve (`Check`) | Flow, opening | Poppet open or seated; flow one way only |
| Counterbalance and pilot-operated checks (`Counterbalance`) | Pilot pressure, opening | Pilot line glows by pressure; main path opens by its real opening |
| Directional valve (`DirectionalValve`) | Spool position; each path's flow | The connected passages (P→A, B→T and so on) light with their path's flow; closed ones stay dark; in cutaway, the spool's lands move at the real position |
| Cylinder (`Cylinder`) | Rod travel (`Cylinder::travel`), chamber pressures (`Cylinder::pressures`), force | Each chamber is a volume of oil filling and draining as the piston moves, glowing by its own pressure; particles enter and leave at the ports at the real flow; the rod is the real body |
| Accumulator (`Accumulator`) | Gas volume and pressure, oil volume | Bladder or piston at its real position; the gas side drawn as a gas (§4) |
| Filter | `Δp`, bypass state, contamination (ISO 4406 code from `damage-wear-wear-faults.md`) | Element darkens with load; an open bypass routes particles around it, tinted unfiltered; contamination as fine dark specks whose count follows the ISO 4406 code (engineering legend: "particles drawn enlarged") |
| Cooler | Heat rejected `Q̇` | Fins radiate heat shimmer to the air side; coolant or oil cools along it (thermal sheath fades) |
| Thermostat (`Thermostat`) | Wax temperature, opening | Valve opens at its real fraction; flow divides between radiator and bypass at the real split |
| Tank (`Tank`, `machines-storage.md` §5) | Level, free surface height and tilt `(h, θ_x, θ_z)`, pick-up covered or starved | The real free surface, tilting and sloshing; the pick-up draws particles, or air when uncovered |
| Orifice, leak (`Orifice`, `damage-wear.md`) | Leak flow `Q_leak` | Particles leave the conductor at the leak at the real rate, joining the world's drips and sprays (`rendering-atmosphere-effects-flow.md`) |
| Fuel system | Rail pressure, injection events (crank angle, quantity) | Lift pump to filter to high-pressure pump to rail to injectors, and the return; injector spray cones in the engine cutaway at their real crank angle |
| Lube system | Gallery pressure, bearing feeds | Oil pump to filter to gallery to bearings; in cutaway, bearings fed |

### 3.5 Cavitation and aeration

- **Cavitation** is drawn where the solver forms a cavity: a `Volume`'s or a cylinder chamber's stored volume past the
  softplus floor (`kn-net-fluid`'s `stored`, `docs/decisions.md` §4). Bubbles fill the node's volume, their count
  proportional to the cavity volume over the node's volume, and collapse as it closes.
- **Transport of bubbles along hoses is not modelled** by the lumped solver: the view does not show bubbles travelling
  downstream. It says so in the engineering read-out, and the request for a void-transport state is in
  [`flow-view.md`](flow-view.md) §3.3.
- **Aeration** from a starved pick-up or a low, sloshing tank (`machines-storage.md` §5.1) is drawn at the pick-up and
  in the pump's inlet volume from the entrained-air fraction the solver reports.

### 3.6 Edge cases

| Case | Behaviour |
| --- | --- |
| Cold, viscous oil | Laminar (`w = 0`), slow, the centre leading strongly: true, and a good teaching sight |
| Flow reverses (a boom overrunning) | Particles slow, stop and reverse smoothly (travel is the integral) |
| Empty or air-filled line | Drawn as a gas line (§4) until it fills; partial filling not modelled in hoses (stated) |
| Water hammer | The lumped solver resolves node pressures, not the travelling wave; node pressures glow, no wave is drawn (stated) |
| Very high velocity (relief jets, injector nozzles) | Streaks only; slow motion resolves them |
| Two fluids mixing (coolant into oil through a failed gasket) | The receiving fluid's degradation state changes its colour; mixing within a hose is not modelled |
| Frozen water line | The solver blocks flow; ice drawn in the line from the line's temperature and water content |

---

## 4. Air and gases

### 4.1 Compressed air (the pneumatic domain of `PLAN.md` §23.4; fields requested in `flow-view.md` §3.3)

Look: translucent **wisps** inside clear lines, moving at the gas's real velocity, coloured by temperature, their
density by the gas's density.

| Channel | Source (per line) | Function |
| --- | --- | --- |
| Wisp motion | Mass flow `ṁ`, density `ρ = p_abs / (R T)` | Real velocity `ṁ / (ρ A)`; a fixed mass per wisp feature, so pass rate `∝ ṁ` (§1.2) |
| Wisp density (opacity) | `ρ / ρ_ambient` | Opacity `α = 0.08 + 0.10 · log2(ρ / ρ_amb)` clamped to `[0.04, 0.6]`: a 10 bar line is visibly "thicker" than a 2 bar one |
| Colour | Gas temperature `T` | The gas temperature ramp (§4.3) |
| Water | Water content against the saturation at `T` (dew point) | Droplets on the inner wall where condensed; ice below 0 °C, as in a real line in winter |

| Part | Source | Visual |
| --- | --- | --- |
| Compressor (piston, screw) | Shaft angle, loaded/unloaded state, discharge temperature | Piston compressor's pistons and valves at their phase in cutaway; discharge wisps hot amber, cooling through the aftercooler |
| Receiver | Pressure, condensate volume | Wisp density by pressure; condensate water pooling at the bottom; the drain's real discharge |
| Dryer | Regeneration state | The purge burst at its real flow |
| Governor, unloader | Cut-in and cut-out states | Shown as valve states; the compressor visibly loads and unloads |
| Brake valve, relay and quick-release valves | Port pressures, flows | Supply and delivery lines light; venting at the exhaust port as a choked jet (§4.4) |
| Brake chamber, spring brake | Chamber pressure, pushrod travel (real body) | Chamber fills; diaphragm and pushrod move at their real travel |
| Air suspension bag | Pressure, volume | Bag shape from the real volume; wisp density by pressure |
| Air tools, motors, starters | Flow, speed | Wisps at the real flow; the tool's own moving parts |

### 4.2 Intake and exhaust (`machines-engines.md` `AirPathState`, `ExhaustAfterState`)

| Stage | Source | Visual |
| --- | --- | --- |
| Air filter | Mass flow, restriction `Δp`, dust load | Cool blue wisps through the element; a clogged element darkens and the flow thins |
| Turbo compressor | `ω_tc`, pressure ratio `Π_c`, outlet temperature, surge phase | Wheel spinning (rotational blur, §7.1); wisps leave warmer and denser; in surge, flow visibly reverses in pulses at the solver's surge frequency |
| Intercooler | Inlet and outlet temperatures | Wisps cool from amber back towards blue along the core; heat shimmer to the cooling air |
| Throttle, manifold | `p_m`, `T_m`, EGR fraction `x_egr` | Wisps by density; recirculated exhaust as a warm, slightly grey share mixed in at the EGR valve's real flow |
| Ports and cylinders | Valve events, crank angle | In the engine cutaway: wisps pass the intake valves while they are open ([`flow-view-glass.md`](flow-view-glass.md) §3.2) |
| Exhaust manifold | `T_3`, mass flow, pulses `Δp_pulse` | Hot wisps, the manifold itself incandescent above the Draper point; at low engine speed the real blowdown pulses are seen, above about 24 Hz firing they fade to the mean (§1.3) |
| Turbine | `ω_tc`, temperature drop | Wisps cool across it; wastegate or VGT flows at their real share |
| DOC, DPF, SCR | `T_doc`, `T_dpf`, `T_scr`, `m_dpf_soot`, `Δp_dpf` | Each brick at its temperature; the DPF's core darkens with its soot load and clears during regeneration (hot, clear exhaust) |
| Silencer, tailpipe | `v_exit`, `T_exit` | Wisps leave at the real exit velocity and hand over to the world's smoke (`rendering-atmosphere-effects-flow.md` §3.1), which owns everything outside the pipe |

Exhaust wisps also carry the exhaust's make-up: a soot share greys them (from `ṁ_soot`), oil blues them (`ṁ_oil`), and
water vapour whitens them when it condenses (`ṁ_white`), so the smoke the player sees outside begins visibly inside.

### 4.3 The gas temperature ramp

A diverging ramp centred on ambient, built in OKLab and CVD-checked (blue against orange survives every common
dichromacy; Moreland 2009): cold blue at −30 °C, neutral pale grey at the ambient temperature, warm amber at 300 °C,
deep orange at 750 °C. Above the Draper point (about 525 °C) the **real blackbody emission** of the gas's containing
part is added on top (§6.1); the ramp itself is a reflectance-like tint, never a glow, so glow keeps meaning "really hot".

### 4.4 Venting, leaks and bursts

Air venting from a quick-release valve, a dryer purge, a brake application released or a cut line leaves at choked flow
(`ṁ` from the solver's choked-flow flag and rate). Inside the view, the vent is a wisp jet at the real exit speed. A
**visible white puff in the world** appears only when the expanding air's cooling takes it below its dew point
(condensation), as in reality; otherwise vented air is invisible in the normal view and a wisp only in the flow view.

### 4.5 Gas fuels

LPG is a liquid in its tank (drawn as a liquid, §3) and a vapour after the regulator (drawn as a gas, coloured by
temperature, with the regulator's real cooling visible); CNG and hydrogen are gases throughout. Only fuels the catalogue
defines appear.

### 4.6 Edge cases

| Case | Behaviour |
| --- | --- |
| Supersonic or choked flow | Streaks only; the engineering read-out shows "choked" |
| Pulsing compressor delivery | Fades to the mean above 24 Hz (§1.3); slow motion shows each delivery stroke |
| Moist air in winter | Condensate and ice where the solver's water content and temperature put them, including a frozen drain |
| Vacuum lines (brake booster) | Wisps faint (low density), cool grey; flow towards the vacuum source |

---

## 5. Exhaust gases and smoke

Inside the exhaust system the flow view draws the gas (§4.2). Outside the tailpipe, smoke belongs to the world: the
rendering design draws it from `ExhaustAfterState` in normal play and in the flow view alike
(`rendering-atmosphere-effects-flow.md` §3.1). In the flow view, the world's smoke is drawn at 60 % opacity so the
machine reads through it, and its source (the tailpipe and the engine state that made it) is linked in the energy
chain: selecting the plume selects the engine.

---

## 6. Heat

### 6.1 Always on: real incandescence

Any part above the Draper point (about 525 °C; Draper 1847) emits its **blackbody radiance** at its temperature,
`ε B(λ, T)` integrated against the CIE 1931 colour-matching functions to linear sRGB and scaled into the scene's
physical luminance (Wyszecki & Stiles 1982), in the normal view and the flow view alike (`rendering-materials-geometry.md`
`KineticSurfaceExt`'s blackbody layer). A manifold under sustained load glows dull red, as `PLAN.md` §21.2a asks; in
daylight it barely shows, at night it is vivid, because exposure is physical. Heat haze above hot parts is the rendering
design's (`rendering-atmosphere-effects-flow.md` §3.1).

### 6.2 The Heat lens

| Element | Source | Visual |
| --- | --- | --- |
| Surface temperature | `kn-net-heat` node temperatures mapped to the part surfaces they belong to; engine, cable, clutch, brake, tyre and battery thermal models | The whole machine re-coloured through **inferno** (van der Walt & Smith 2015; CC0), perceptually uniform and CVD-safe |
| Range | Scene range or a fixed preset | Presets "machine" (−20 to 140 °C) and "exhaust" (0 to 900 °C); auto-range follows the visible parts with 2 s hysteresis; the legend shows the range and a scale |
| Heat flow (optional) | Heat flows through conductances and to the air (`Conductance`, `Convection`, `Transport`) | A slow shimmer drifting from hot to cold along each path, its rate proportional to the heat flow, and rising from convecting surfaces |
| Callouts | Hottest parts | The three hottest visible parts get a small temperature callout (engineering layer) or a "hot" icon (plain layer) |

The heat lens replaces the prototype's HSL rainbow (`crates/kn-flowview/src/heat.rs`), which is not perceptually ordered
(Borland & Taylor 2007).

### 6.3 Edge cases

Parts below ambient (an air-conditioning evaporator, an expanding gas) show in the cold end of the map; frost forms in
the world only from the weather and thermal models. A part with no thermal model shows "not modelled" in the heat lens
rather than an ambient colour.

---

## 7. Mechanical power

### 7.1 Rotation, seen as it really turns

Every rotating body is drawn at its **simulated angle** (`kn-physics` joint angle; `PLAN.md` §14.2). Fast rotation
cannot be point-sampled at 60 fps without the wagon-wheel effect, and screen-space motion vectors cannot represent more
than about a quarter turn a frame. Parts flagged as spinning (axisymmetric or with a rotational symmetry of order
`N`) therefore get **analytic rotational blur**: the shader integrates their features over the shutter's angle
`Δθ = ω t_s` about the real axis, and once `Δθ > 2π / N` the features fill a uniform disc, as on film, so a part never
appears to turn backwards. Fans, propellers and rotors become discs of their real blade solidity. This is a rendering
feature used everywhere (`rendering.md` §3.1, exact motion vectors), not only in the flow view.

### 7.2 Shafts and couplings

| Channel | Source (per shaft joint, frame mean) | Function |
| --- | --- | --- |
| Rotation | `θ`, `ω` | Real, with §7.1's blur |
| Power bands: direction | Sign of `τ ω` | Bands travel from the source of power towards its consumer, whichever way the shaft turns |
| Power bands: speed | `|ω|` | `v = 0.6 m/s · (|ω| / 314 rad/s)^½` |
| Power bands: density | `|P| = |τ ω|` (mean from the cumulative work, `flow-view.md` §3.3) | `n = |P| / (q_P v)`, a fixed energy `q_P` per band chosen per view as §1.2, so the pass rate is `∝ |P|`: across a gearbox, speed and torque trade but the band rate carries on, less the mesh losses |
| Band lightness | `|P|` | `L = 0.45 + 0.50 · log10(1 + P / 1 W) / 6` (1 W → 1 MW) |
| Twist stripes | Torque `τ`, the shaft's `G J` and length (`machines-drivetrain.md` §5.1 compliant shafts) | Helical stripes leaning at the real twist per length `τ / (G J)` times a stated exaggeration (default 200×, in the legend): wind-up under load, torsional vibration and shock loads become visible |
| Universal joints | Input and output speeds (Hooke's joint) | The real non-uniform output speed: band speed and twist breathe twice a turn |

### 7.3 Gears, belts, chains

| Part | Source | Visual |
| --- | --- | --- |
| Gear pairs | Tooth phase from the coupled joints' angles and tooth counts; mesh power; lash state (`machines-drivetrain.md` §5.1) | Teeth at their true phase; a highlight on the teeth in contact, lightness by mesh power; on load reversal the highlight moves from the drive flank to the coast flank when the solver's lash gap crosses; mesh losses warm the highlight |
| Belts, pulleys | Belt speed, tight and slack tensions (requested), slip power | Ribs move at the real belt speed (blurred when fast); the tight span brightens by `T_tight / T_rated`, the slack span stays dim; slip glows by slip power and heats the belt |
| Chains, sprockets | Chain speed, tensions | As belts, with each link drawn |
| Rack and pinion, worm | Positions, mesh power | As gears |

### 7.4 Clutches, brakes, converters, differentials, PTOs

| Part | Source | Visual |
| --- | --- | --- |
| Friction clutches and brakes | Slip speed, slip power `τ Δω`, friction-face temperature (`machines-drivetrain.md` §2; Archard wear in `damage-wear-wear-faults.md`) | Locked: dark. Slipping: the faces glow by slip power, warming by their real temperature; past 525 °C, real incandescence |
| Freewheel, overrunning coupler | Engaged or overrunning | Bands stop at the coupler when overrunning, because no power crosses it |
| Torque converter | Impeller and turbine speeds, lock-up state | ATF wisps circulate the torus at a rate from the speed ratio; the lock-up clutch as a clutch |
| Differential | Carrier and side speeds, side torques | Spider gears spin only when the sides' speeds differ (true kinematics); power bands split to each side by their real power; a locking or limited-slip clutch glows when it slips |
| Transfer case | Engagement, torque split | As gears and clutches |
| PTO (`machines-drivetrain.md` §5.3) | Engagement, speed, torque; shear-bolt state; slip-clutch slip | The shaft and guard (ghosted) turn at real speed with power bands; a slipping slip clutch glows; a sheared bolt is a fracture event with its sparks, and the bands stop |
| Winch drums, ropes, sheaves | Drum angle, payout speed, rope tension | Rope moves at its real speed; tension brightens it as bands do a shaft |
| Cylinder rods, racks, linkages | Positions, forces | Real motion; in the Mechanical lens, force arrows on rods in the engineering layer |

### 7.5 Edge cases

A shaft with torque but no speed (a stalled machine against a brake) carries twist and no bands: power is zero, which is
true. A shaft spinning freely carries no bands and no twist. A torsional vibration shows as twist oscillation; above
24 Hz it fades to the mean, slow motion shows it.

---

## 8. Signals and data buses ([`computers.md`](computers.md) §3, [`computers-programming.md`](computers-programming.md) §10)

Signals carry information, not power, so their motion is a **declared display motion** (the real propagation is about
two-thirds of the speed of light), stated in the legend: "signals shown at 2 m/s".

| Signal | Source | Visual |
| --- | --- | --- |
| Logic wire | State, and the tick of each change | Low: dim; high: lit in the signal hue. Each change sends a travelling edge from the driver to every receiver at 2 m/s, stamped by its real tick, so the order of events is true |
| Analogue wire | Value against its declared range | Core lightness by value; no motion |
| PWM | Duty and frequency | A dash pattern whose duty is the real duty; below 12 Hz the dashes travel at the real frequency, above it they hold still at the real duty (the mean) |
| Frequency signal (wheel-speed, crank sensors) | Frequency | Tick marks at the real rate below 12 Hz, a steady glow above |
| Data bus (`bus_device`) | Each frame of the window: id, sender, length, tick, error flag | A packet glyph per frame travels from the sender's tap along the bus to every node at 3 m/s; glyph length by frame length; colour by identifier class (as `computers-programming.md` §10), the sender marked by a tick at its tap; error frames marked with a cross; bus load as a fill bar on the bus |
| Aggregation | Frame rate above 30 a second on a bus | One glyph stands for `k` frames, shown as "×k" on the glyph and in the legend |
| Computer | Cycle load, resets, faults (`computers.md` §3) | A soft ring on the housing whose fill is the cycle load; a reset or fault as a marker |
| Not modelled | Reflections, termination faults (unless the computers design models them) | Hatched "not modelled" |

---

## 9. Structure and faults (the Stress & Faults lens; `damage-wear.md` §3.4, `kn-structure`)

| Element | Source | Visual |
| --- | --- | --- |
| Utilisation | `kn-structure`'s member utilisation (`σ_vm / f_y`, `damage-wear-structure.md`) per member joint; `Frame` welds | Members coloured by **cividis** (Nuñez et al. 2018) from 0 to 1, a CVD-optimised sequential map |
| Past yield | `Stress::yielded` | A categorical break, not the map's end: crimson with a hatch, and a marker |
| Load path | Axial force `N` and moments in members (`JointLoad`) | Lines along members, width `∝ |N|` with a legend scale, tension and compression on a cool–warm diverging map (Moreland 2009), the classic member-force picture of structural analysis; principal load paths emphasised (Kelly & Elsley 1995) |
| Bolts and welds | Bolt preload utilisation (VDI 2230), weld utilisation (EC3 / AWS), from `damage-wear-structure.md` | Small rings at each joint by the same map |
| Fatigue | Miner damage `D` | Hot-spot rings growing with `D`, cracks as the world draws them |
| Faults | The active fault list: open fuses, tripped breakers, clogged filters, leaking seals, hot terminals, worn bearings, low fluids | Shape-coded markers from the game's icon set (`builder-design-language.md` §5), pulsing at 1 Hz at most, each linked to its plain hint and its engineering detail |

---

## 10. The world's utilities lens

Near a power line, a substation or a water main, and on the map, the flow view can show the world's utility networks
(`world-places-validator.md`: the 33/11/0.4 kV grid and the water mains as real `kn-net-ac` and `kn-net-fluid`
networks). Lines take their voltage band's hue (§2.2), real power direction and loading as §2.4's shimmer, protection
states as fault markers, and water mains as liquids with their real pressure and flow. Values come from the utility
networks at their LOD (`lod-networks.md`'s equivalents; only interior values the LOD recovers are drawn, others show the
equivalent's boundary flows). This serves the airport blackout mission and every grid-restoration contract
(`PLAN.md` §23.3).

---

## 11. References

- Borland, D., & Taylor, R. M. (2007). Rainbow color map (still) considered harmful. *IEEE Computer Graphics and
  Applications*, 27(2), 14–17.
- BS 1710:2014. *Specification for identification of pipelines and services*. BSI.
- CIE 15:2018. *Colorimetry* (4th ed.). Commission Internationale de l'Éclairage.
- Draper, J. W. (1847). On the production of light by heat. *Philosophical Magazine*, 30, 345–360.
- Holm, R. (1967). *Electric Contacts: Theory and Application* (4th ed.). Springer.
- IEC 60364-4-41:2005+A1:2017. *Low-voltage electrical installations — Protection against electric shock*.
- IEC 60364-5-52:2009. *Selection and erection of electrical equipment — Wiring systems* (current-carrying capacities,
  insulation temperature limits).
- IEC 60445:2021. *Identification of equipment terminals, conductor terminations and conductors* (conductor colours).
- IEC 60449:1973+A1:1979. *Voltage bands for electrical installations of buildings*.
- IEC 61140:2016. *Protection against electric shock — Common aspects for installation and equipment*.
- IEEE 1459-2010. *Definitions for the measurement of electric power quantities under sinusoidal, nonsinusoidal,
  balanced, or unbalanced conditions*.
- ISO 4406:2021. *Hydraulic fluid power — Fluids — Method for coding the level of contamination by solid particles*.
- ISO 14726:2008. *Ships and marine technology — Identification colours for the content of piping systems*.
- Kelly, D. W., & Elsley, M. (1995). A procedure for determining load paths in elastic continua. *Engineering
  Computations*, 12(5), 415–424.
- Korein, J., & Badler, N. (1983). Temporal anti-aliasing in computer generated animation. *ACM SIGGRAPH Computer
  Graphics*, 17(3), 377–388.
- Moreland, K. (2009). Diverging color maps for scientific visualization. *Advances in Visual Computing (ISVC)*, LNCS
  5876, 92–103.
- Nuñez, J. R., Anderton, C. R., & Renslow, R. S. (2018). Optimizing colormaps with consideration for color vision
  deficiency to enable accurate interpretation of scientific data. *PLOS ONE*, 13(7), e0199239.
- Okabe, M., & Ito, K. (2008). Color universal design (CUD): how to make figures and presentations that are friendly to
  colorblind people. *J\*FLY Data Depository*.
- Ottosson, B. (2020). A perceptual color space for image processing (OKLab). Published online with public-domain and
  MIT-licensed reference code.
- Potmesil, M., & Chakravarty, I. (1983). Modeling motion blur in computer-generated images. *ACM SIGGRAPH Computer
  Graphics*, 17(3), 389–399.
- Russo, F., & Basse, N. T. (2016). Scaling of turbulence intensity for low-speed flow in smooth pipes. *Flow
  Measurement and Instrumentation*, 52, 101–114.
- Schlichting, H., & Gersten, K. (2017). *Boundary-Layer Theory* (9th ed.). Springer.
- Stevens, S. S. (1957). On the psychophysical law. *Psychological Review*, 64(3), 153–181.
- van der Walt, S., & Smith, N. (2015). *A better default colormap for Matplotlib* (viridis, magma, inferno, plasma;
  CC0). SciPy 2015.
- VDI 2230 Part 1:2015. *Systematic calculation of highly stressed bolted joints*.
- Ware, C. (2020). *Information Visualization: Perception for Design* (4th ed.). Morgan Kaufmann.
- White, F. M. (2011). *Fluid Mechanics* (7th ed.). McGraw-Hill.
- Wyszecki, G., & Stiles, W. S. (1982). *Color Science: Concepts and Methods, Quantitative Data and Formulae* (2nd ed.).
  Wiley.
