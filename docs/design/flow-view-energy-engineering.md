# The flow view: energy chains, the two layers and accessibility

Domain specification of energy chain tracing with its power and losses overlay, explain mode and lessons, the plain
game view and the engineering view (probes, values, schematics generated from the build, exports), and the flow view's
accessibility and clarity. Master: [`flow-view.md`](flow-view.md).

---

## 1. Following the energy

`PLAN.md` §14.4a: *select a wheel, a lamp or a cylinder and the whole chain feeding it lights up, back to the fuel tank
or the battery. An optional power overlay shows the kilowatts at each stage and the losses turned into heat at each
part, so efficiency is visible.*

### 1.1 The energy graph (`kn-flow-trace`)

A directed, weighted graph rebuilt from the build and the solver handles whenever the topology changes (a build edit, a
breaker or valve changing state, a clutch opening), and re-weighted from each frame:

| Graph element | What it is | Weight (frame or window mean) |
| --- | --- | --- |
| **Port node** | A terminal of an element or machine: a battery's +, a pump's outlet, a shaft's end | — |
| **Conductor edge** | A cable, AC conductor, hose, duct, shaft, belt, chain or gear mesh | Power entering and leaving it: electrical `V I` (DC) or `Re(V I*)` per phase (AC); hydraulic `p Q`; gas enthalpy flow `ṁ c_p (T − T_amb)` plus `ṁ p / ρ` work; mechanical `τ ω`. The difference is the edge's loss (I²R, friction head `Δp Q`, mesh loss) |
| **Converter node** | An engine, motor, generator, pump, cylinder, alternator, transformer, inverter, compressor, lamp, heater | Its `PowerBalance` (`flow-view.md` §3.3): inputs, outputs, losses by kind, and the rate of change of stored energy |
| **Source** | Fuel in a tank (chemical power `ṁ_f · LHV`, with `LHV` the fluid's `heating_value`), a battery discharging (`E_oc I`), a capacitor or accumulator discharging, an external supply (the grid, a shore plug), a person's effort through a hand pump | Positive injection |
| **Sink** | Useful work leaving the machine (lifting a load at `m g v`, moving the vehicle against resistance, a tool's work), stored energy rising (a battery charging, an accumulator filling, a load being raised, kinetic energy of the vehicle and rotating parts), and **heat** by kind | Positive withdrawal |

Energy is only ever counted where a model computes it. A converter without a power balance yet is shown as a node with
an "unaccounted" residual equal to inputs minus outputs, never a guessed efficiency.

### 1.2 Tracing by proportional sharing

To say how much of a lamp's power came from the battery and how much from the alternator, and through which cables,
the tracer uses **proportional sharing** (Bialek 1996; Kirschen, Allan & Strbac 1997): at every node, each outflow
carries the inflows in proportion to their share of the node's throughflow. In upstream form, with `P_i` the gross
throughflow of node `i`, `P_ij` the flow on edge `j → i` and `P_Gi` the injection at `i`,

```text
P_i − Σ_{j ∈ upstream(i)} c_ij · P_j = P_Gi,   c_ij = |P_ij| / P_j        i.e.  A_u · P = P_G
```

so `P = A_u⁻¹ P_G`: source `k` contributes `[A_u⁻¹]_ik · P_Gk` to node `i`'s throughflow, and a load withdrawing `P_Li`
at node `i` takes the share `(P_Li / P_i) · [A_u⁻¹]_ik · P_Gk` of its power from source `k`.
`A_u` is sparse and nonsingular for a real flow pattern; it is factored with `kn-sparse` (the
networks' own minimum-degree LU), so loops of circulating power (parallel paths, meshed AC) need no acyclic assumption.
Losses are allocated along each path in proportion to its share of each lossy element's throughflow (Bialek's gross
flow method). Cross-domain chains work the same way because converter nodes conserve power through their balance.

| Selection | Traced |
| --- | --- |
| A consumer (lamp, wheel, cylinder, winch) | Upstream: every edge and node with a non-zero share in its power, lit in proportion to that share; sources at the chain's roots |
| A source (tank, battery, generator) | Downstream: where its power goes |
| A middle part (gearbox, valve block, alternator) | Both, with its own balance highlighted |
| A plume, a hot part, a leak | Its producer (the engine making the smoke, the clutch making the heat, the line leaking) |

Parts are lit by share: a 2 % contributor glows faintly, the main path brightly, so where the energy really comes from is
visible at a glance.

### 1.3 The control chain

Energy is not command. A second, separate trace (`Shift`+click) follows **signals and pilot lines** upstream: the
cylinder's valve ← its solenoid ← the controller's output pin ← the controller's program ← the joystick. It draws in the
signal hue with dashed paths, so "why is this moving?" (control) and "what powers it?" (energy) are never confused.

### 1.4 Rates and cost

| Step | When | Cost (100,000-part vehicle, worker thread, estimate) |
| --- | --- | --- |
| Graph rebuild | On a topology change | `≤ 15 ms`, incremental where only one switch changed |
| Weights | Each frame, from the `FlowFrame` (or a window of frames) | `≤ 0.3 ms` |
| Factor and solve `A_u` | At ≤ 10 Hz while a trace is shown | `≤ 8 ms` (60,000 edges) |
| Sankey layout | On selection or graph change, then incremental | `≤ 10 ms` |

---

## 2. The power and losses overlay

### 2.1 In the world

With a chain traced, `P` overlays **ribbons** on its conductors: width linear in power, as a Sankey diagram's must be to
show quantity truthfully (Schmidt 2008), on one scale for the whole chain stated in the legend ("1 cm = 5 kW"). At each
lossy element, its losses peel off as ribbons rising from the part in the heat ramp's warm colours, and at each
converter the stored-energy share turns aside into its store. Ribbon width is capped at 6 % of the screen height for
the largest flow; flows below 0.5 % of the chain's input are drawn as hairlines so nothing disappears.

### 2.2 The Sankey panel

A 2D panel (a premium UI card, `PLAN.md` §22.2) lays the same chain out as a Sankey diagram (Riehmann, Hanfler &
Froehlich 2005):

1. **Columns** are stages by graph distance from the sources (fuel → engine → gearbox → axle → wheel → world), laid out
   by the layered method (Sugiyama, Tagawa & Toda 1981) with barycentre crossing reduction.
2. **Node heights** are linear in throughflow; **links** in power; **losses** leave each node downwards, grouped by kind.
3. **Loss kinds** use one vocabulary across machines: friction, exhaust heat, heat to coolant, heat to oil, radiation
   and convection, copper loss, iron loss, switching and conduction loss, throttling (reliefs, valves), leakage, slip
   (clutches, converters, belts), rolling resistance, aerodynamic drag, and **unaccounted** (a residual, §2.3).
4. **Useful outputs** are named by what they do: lifting the load, moving the vehicle, digging, light, the tool's work.
5. **Efficiencies:** each node shows `η = P_out / P_in`; the panel shows the chain's overall `η = useful / input`.
6. **Window:** instantaneous (frame mean), 1 s (default), 10 s, or a marked cycle (start and stop markers around a dig
   cycle, a lift, a drive), all exact from the cumulative counters; totals in kWh and litres of fuel for a cycle.
7. **Linked:** hovering a link highlights its conductor in 3D and the reverse.

### 2.3 Closure: the energy balance must add up

For every converter and for the whole chain, `inputs − outputs − losses − d(stored)/dt` must be zero. The panel shows
any residual above 1 % of the input as **unaccounted**, in a warning colour. A residual is a bug in a model or a missing
balance, never a display artefact, and the agent player files it (FV-18). This turns the flow view into a continuous
energy-conservation test of the whole simulation.

### 2.4 In the plain layer

No numbers: the chain lights by share, the ribbons show proportions without labels, and a single plain sentence sums it
up from the largest terms ("Most of the fuel's energy leaves as heat in the exhaust and the radiator; about a fifth
lifts the boom; the relief valve is wasting some as heat — the boom is at its stop").

---

## 3. Point and read, explain mode and lessons

### 3.1 Hover read-outs

| Target | Plain layer | Engineering layer |
| --- | --- | --- |
| Cable | "Carrying power from the battery to the starter. Working hard." | `12.1 V → 10.9 V, 182 A, 2.08 kW, 1.2 V drop (9.9 %), 41 °C, 70 % of rating` |
| AC conductor | "Phase 2 of the supply to the pump motor." | `L2: 228 V ∠−120°, 31.4 A ∠−152°, PF 0.85 lag, 6.09 kW, 3.79 kvar` |
| Hose | "Oil going to the boom cylinder. High pressure." | `182 bar, 37.4 L/min in a 16 mm bore, 3.10 m/s, Re 2,250 (laminar), Δp 0.18 bar over 2.4 m, 60 °C` |
| Shaft | "Turning the pump. Carrying a lot of power." | `1,800 rpm, 212 N·m, 40.0 kW, twist 0.4°` |
| Machine | "The engine is working hard; the turbo is spooling." | Its power balance and key states (`λ`, boost, `ω_tc`, `T_3`) |

Values are formatted to the model's stated accuracy (three significant figures by default; never more digits than the
model can justify) with the accuracy on hover ("±1 %, `validation.md` §5"), units spaced and written as the SI brochure
specifies (BIPM 2019). The plain layer's words are generated from bands of utilisation (idle, light, working, working
hard, overloaded) and state, with the same friendly hints as the diagnostics (`PLAN.md` §24, `machines.md` §3).

### 3.2 Explain mode (`PLAN.md` §24.3)

`E` on a part shows the equation it follows, its live values substituted, the result, and its regime:

```text
Hose  (Darcy–Weisbach, White 2011 §6.4–6.8)
  Re = ρ v d / μ = 870 · 3.10 · 0.016 / 0.0191 = 2,250      → laminar (below 2,300)
  f  = 64 / Re = 0.0284
  Δp = f (L/d) ρ v² / 2 = 0.0284 · (2.4 / 0.016) · 870 · 3.10² / 2 = 0.18 bar
  Stated accuracy: laminar friction exact (Hagen–Poiseuille); turbulent within 2 % of Colebrook–White; transients not resolved along the hose.
```

1. **Where the templates live.** The equation templates are data in `kn-flow-map`, keyed by element kind, with the
   symbols bound to fields of the `FlowFrame`; the solver crates are not changed.
2. **Truth test.** For every template, a test in `kn-couple-flow` (which sees both sides) evaluates the template's
   equation from the displayed values and compares it with the solver's own result: equal within `1e-9` relative, or
   the test fails (FV-19). Explain mode can never drift from the code it explains.
3. **Typesetting.** Fractions, roots, sub- and superscripts and Greek, laid out on the MSDF atlas by a small subset of
   TeX's math layout rules (Knuth 1986, appendix G).
4. **Plain layer.** Explain mode in the plain layer shows the idea in words and a picture ("thicker hoses let oil
   through with less effort"), never the equation.

### 3.3 Lessons (`PLAN.md` §24.3; Phase 6)

The flow view supplies lesson hooks: set a lens or mode, highlight parts, open explain mode, show the Sankey, and wait
for a condition on a solver value. Each planned lesson leans on one of its features:

| Lesson | Flow-view feature it uses |
| --- | --- |
| Ohm's law with a lamp | Conserving mode: pulses counted in and out; explain mode on the lamp |
| A relay latch | The control chain (§1.3) and logic edges |
| Star–delta starting | AC display clock: the changeover's current step and phase relations |
| Synchronising two sets | The islands' phasor glyph at real slip (`flow-view-media.md` §2.4) |
| A load-sensing circuit | Hydraulic pressure glow, the LS line, the Sankey's throttling losses falling |
| Bleeding air brakes | Air wisps, chamber pressures, venting |
| The four-stroke cycle | The engine cutaway in timing-light view (`flow-view-glass.md` §3.2) |

---

## 4. The two layers

### 4.1 The plain game view (default)

- The same flows, equally beautiful. No number, unit or formula appears unless the player opens the engineering layer
  or a part's "details" (`PLAN.md` §24, the first-hour rule).
- Legends in words and icons ("power", "oil", "hot", "working hard").
- Hover in plain words; problems as a short, friendly hint with a fix, shared with the diagnostics view.
- Slow motion, cutaways, the stethoscope and energy chains with the plain summary.
- **The first-hour test** (FV-26): the agent player plays the first hour in the plain layer and the UI text it captures
  contains no unit symbol, number with a unit, or equation.

### 4.2 The engineering view (opt-in)

1. **Values everywhere** on hover, in the units chosen (SI default; imperial a setting).
2. **Probes** (`Alt`+click a conductor, port, shaft or part): a tag with the live value and a 60 s sparkline; any number
   of probes; a probe pins its vehicle to LOD0 like any instrument (`lod.md` §1). A plot window holds several traces on
   one simulation-time axis with cursors, min, max, mean and RMS; probes are the same backend as the hand instruments of
   `PLAN.md` §24.2.
3. **Conserving mode** for electricity (`flow-view-media.md` §1.2), and the mapping's formula in the legend.
4. **Schematic mode** (§5).
5. **Exports** (§5.4).
6. **Stated accuracy** of every value on hover, from `validation.md` §5.

---

## 5. Schematics generated from the build (`kn-schematic`)

One generator serves the builder's schematic editing (`builder-editor.md` §14) and the flow view's live schematics,
so a circuit looks the same in both.

### 5.1 Standards

| Domain | Symbols | Diagram rules |
| --- | --- | --- |
| Electrical (DC and AC, power and control) | IEC 60617 (the online database's symbols, drawn by us to its shapes) | IEC 61082-1: power circuits with the supply at the top and flow downwards, control circuits as current paths between horizontal rails, cross-references between sheets |
| Hydraulics and pneumatics | ISO 1219-1 (symbols, line types: solid working lines, dashed pilot and drain lines) | ISO 1219-2: the power unit (tank, pump, relief) at the bottom, valves in the middle, actuators at the top, lines orthogonal |
| Instruments and controllers | ANSI/ISA-5.1 tag bubbles (`PT` pressure transmitter, `TT`, `FT`, `ZS`, controller functions) | On a control sheet beside the circuit it controls |
| Reference designations | IEC 81346-1/-2 letter codes (for example `-G` generating, `-F` protecting, `-Q` switching and controlling flow, `-M` electric motors and drives, `-K` signal processing, `-B` sensing, `-W` conductors, `-X` connecting) | On the schematic and in the 3D read-out, so the same tag names a part in both |

Each catalogue family names its symbol and its reference-designation class in its entry (`docs/catalogue/`), so the
generator never guesses. The symbols are our own vector drawings following the standards' published shapes (clean room:
the standards are references, not sources of artwork).

### 5.2 Generation and layout

1. **One schematic per circuit**, not per vehicle: a connected component of one domain, plus its control circuit on its
   own sheet. A 100,000-part vehicle has hundreds of readable circuits rather than one unreadable sheet.
2. **Roles first:** sources, protection, switching, loads, actuators are assigned layers by the domain's flow direction
   (§5.1), then ordered by the layered method with crossing reduction (Sugiyama et al. 1981).
3. **Orthogonal routing** by the topology–shape–metrics approach, minimising bends and crossings (Tamassia 1987;
   Eiglsperger, Fekete & Klau 2001), symbols' ports on fixed sides, on a 5 mm grid, A3 landscape sheets.
4. **The player's adjustments** (moving a symbol, straightening a line) are kept in the build file with stable ids, so a
   regenerated schematic keeps them; editing the build from the schematic is the builder's feature ([`builder.md`](builder.md);
   `PLAN.md` §24.2), for which the schematic supplies the selection mapping.
5. **Quality score** per sheet: crossings, bends, total line length and symbol overlaps (zero allowed); tested against
   reference layouts drawn by hand for the maker cases (FV-21).

### 5.3 Live schematics

The schematic is live: its lines carry the same flows in 2D (pulses, particles, wisps on the line), contacts and valves
show their real states, and selecting a symbol selects the part in 3D and the reverse. Faults show on both.

### 5.4 Exports

| Export | Format | Notes |
| --- | --- | --- |
| Schematic | SVG (our own writer), PDF (from the SVG through a permissively licensed converter such as `svg2pdf` with `usvg`, MIT/Apache-2.0, checked by `cargo deny` on adoption) | A title block with the circuit name, reference designations and the build's name and revision |
| Probes and logs | CSV, simulation time in seconds, one column per signal, units in the header | As `PLAN.md` §24.2 |
| Sankey | SVG and CSV of the flows and losses with the window | |
| Bill of materials | CSV with ratings | Shared with the builder |
| Stills | PNG through the offscreen harness | Deterministic (`flow-view-runtime.md` §6) |
| Headless | `kinetic-forge schematic <vehicle> --circuit <name> --out <file>`; `kinetic-forge sankey <vehicle> <scenario> --window 10s` | The same crates, no Bevy |

---

## 6. Accessibility and clarity

### 6.1 Colour

1. **Built in OKLab** (Ottosson 2020): categorical hues at matched lightness where they are compared; sequential ramps
   monotone in lightness with uniform steps (Kovesi 2015); diverging ramps symmetric about a neutral (Moreland 2009);
   inferno and cividis where the rendering design and this design name them (van der Walt & Smith 2015; Nuñez et al.
   2018).
2. **Checked, not hoped:** `kn-flow-map`'s tests simulate protanopia, deuteranopia and tritanopia (Machado, Oliveira &
   Fernandes 2009, severity 1.0; cross-checked with Brettel, Viénot & Mollon 1997) and require every pair of categorical
   hues shown together in one lens to differ by CIEDE2000 `ΔE₀₀ ≥ 20` under normal vision and `≥ 12` under each
   simulated dichromacy (Sharma, Wu & Dalal 2005), and every ramp's lightness to rise monotonically with steps uniform to
   within 5 % (FV-20).
3. **Colour-blind modes** (protan, deutan, tritan) swap the categorical set for one optimised for that dichromacy, and
   (owner question 4) the liquids to the system palette; a **monochrome-safe** mode drops hue entirely, leaving texture,
   band pattern, lightness and motion.
4. **Never hue alone** (Okabe & Ito 2008; Crameri, Shephard & Heron 2020):

| Distinction | Hue | Redundant code |
| --- | --- | --- |
| Medium family | Yes | Texture: pulses, particles, wisps, bands |
| Voltage band | Yes | Core thickness steps (ELV thinnest, HV thickest) and the band label in the legend and read-out |
| Liquid system | Real colour or accent | Identification band pattern (`flow-view-media.md` §3.1) |
| Phase | IEC 60445 rings | Shimmer order and ring labels L1, L2, L3, N, PE |
| Hot / cold | Ramp | Glow only for real heat; the heat lens's legend scale |
| Fault kind | Marker colour | Marker shape |
| Utilisation | Cividis | A hatch past yield |

### 6.2 Legends

The legend shows only the encodings on screen, in words and icons in the plain layer, with scales, units and the
mapping's formula in the engineering layer. Hovering a legend entry highlights the conductors it describes (brushing).
It sits in a corner as a premium card, collapsible, never over the selection.

### 6.3 Motion and flashes

1. **Reduce motion** (setting, and following the operating system's reduce-motion preference): patterns stop moving and
   become static chevrons pointing along the flow, their spacing showing magnitude; the AC breathing stops; camera
   sway and UI transitions shorten to cuts. Slow motion stays available.
2. **Photosensitivity limiter** (default on; owner question 2 in `flow-view.md` §10.2): arcs, combustion flashes, sparks
   and fault markers are limited so that no screen region shows more than three flashes in any one second, where a
   flash is a pair of opposing luminance changes of at least 20 cd/m² with the darker state below 160 cd/m², and
   saturated-red transitions are limited likewise (ITU-R BT.1702-2; W3C WCAG 2.2, SC 2.3.1; Harding & Jeavons 1994). It
   works on the flow view's own emissive contributions per screen tile, attenuating an event's brightness, never hiding
   the event. Off in photo mode and beauty shots (stills).
3. **Fault markers** pulse at 1 Hz at most.

### 6.4 A clean, premium interface (`PLAN.md` §22.2)

- One pill at the top centre names the lens and its sub-systems; the legend card in a corner; the Sankey and plots as
  cards that slide in; everything in the game's typeface and icon set.
- Transitions 150–250 ms with ease-out, on the UI clock.
- Readable at 1080p: 11 px minimum text, contrast 4.5:1 (WCAG 2.2, SC 1.4.3) on soft plates.
- Every setting explained with a preview (`PLAN.md` §22.2): ghost look and frost, lens defaults, electric mode, AC
  display factor (1 Hz default; 0.5 or 2 Hz), shaft twist exaggeration, signal display speed, colour-blind mode,
  reduce motion, flash limiter, label density, focus-mix ducking, units.

---

## 7. References

- BIPM (2019). *The International System of Units (SI)* (9th ed.).
- Bialek, J. (1996). Tracing the flow of electricity. *IEE Proceedings — Generation, Transmission and Distribution*,
  143(4), 313–320.
- Brettel, H., Viénot, F., & Mollon, J. D. (1997). Computerized simulation of color appearance for dichromats. *Journal
  of the Optical Society of America A*, 14(10), 2647–2655.
- Crameri, F., Shephard, G. E., & Heron, P. J. (2020). The misuse of colour in science communication. *Nature
  Communications*, 11, 5444.
- Eiglsperger, M., Fekete, S. P., & Klau, G. W. (2001). Orthogonal graph drawing. In M. Kaufmann & D. Wagner (Eds.),
  *Drawing Graphs: Methods and Models*, LNCS 2025, 121–171. Springer.
- Harding, G. F. A., & Jeavons, P. M. (1994). *Photosensitive Epilepsy* (new ed.). Mac Keith Press.
- IEC 60617. *Graphical symbols for diagrams* (online database).
- IEC 61082-1:2014. *Preparation of documents used in electrotechnology — Part 1: Rules*.
- IEC 81346-1:2022 and IEC 81346-2:2019. *Industrial systems, installations and equipment and industrial products —
  Structuring principles and reference designations*.
- ANSI/ISA-5.1-2009. *Instrumentation Symbols and Identification*.
- ISO 1219-1:2012. *Fluid power systems and components — Graphical symbols and circuit diagrams — Part 1: Graphical
  symbols for conventional use and data-processing applications*.
- ISO 1219-2:2012. *Part 2: Circuit diagrams*.
- ITU-R BT.1702-2 (2019). *Guidance for the reduction of photosensitive epileptic seizures caused by television*.
- Kirschen, D., Allan, R., & Strbac, G. (1997). Contributions of individual generators to loads and flows. *IEEE
  Transactions on Power Systems*, 12(1), 52–60.
- Knuth, D. E. (1986). *The TeXbook*. Addison-Wesley.
- Kovesi, P. (2015). Good colour maps: how to design them. arXiv:1509.03700.
- Machado, G. M., Oliveira, M. M., & Fernandes, L. A. F. (2009). A physiologically-based model for simulation of color
  vision deficiency. *IEEE Transactions on Visualization and Computer Graphics*, 15(6), 1291–1298.
- Moreland, K. (2009). Diverging color maps for scientific visualization. *ISVC 2009*, LNCS 5876, 92–103.
- Nuñez, J. R., Anderton, C. R., & Renslow, R. S. (2018). Optimizing colormaps with consideration for color vision
  deficiency. *PLOS ONE*, 13(7), e0199239.
- Okabe, M., & Ito, K. (2008). Color universal design (CUD). *J\*FLY Data Depository*.
- Ottosson, B. (2020). A perceptual color space for image processing (OKLab).
- Riehmann, P., Hanfler, M., & Froehlich, B. (2005). Interactive Sankey diagrams. *Proc. IEEE Symposium on Information
  Visualization (InfoVis)*, 233–240.
- Schmidt, M. (2008). The Sankey diagram in energy and material flow management, Parts I and II. *Journal of Industrial
  Ecology*, 12(1), 82–94 and 12(2), 173–185.
- Sharma, G., Wu, W., & Dalal, E. N. (2005). The CIEDE2000 color-difference formula: implementation notes,
  supplementary test data, and mathematical observations. *Color Research & Application*, 30(1), 21–30.
- Sugiyama, K., Tagawa, S., & Toda, M. (1981). Methods for visual understanding of hierarchical system structures.
  *IEEE Transactions on Systems, Man, and Cybernetics*, 11(2), 109–125.
- Tamassia, R. (1987). On embedding a graph in the grid with the minimum number of bends. *SIAM Journal on Computing*,
  16(3), 421–444.
- van der Walt, S., & Smith, N. (2015). *A better default colormap for Matplotlib*. SciPy 2015.
- W3C (2023). *Web Content Accessibility Guidelines (WCAG) 2.2*.
- White, F. M. (2011). *Fluid Mechanics* (7th ed.). McGraw-Hill.
