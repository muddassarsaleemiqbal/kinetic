# The flow view: the vehicle as glass, cutaways and legibility

Domain specification of how the flow view turns a machine to glass, keeps depth and structure readable, highlights a
selection, opens cutaways onto engines, gearboxes, pumps and valves running at their simulated state, and stays legible
on a 100,000-part vehicle and across a fleet. Master: [`flow-view.md`](flow-view.md). What flows inside each conductor
is in [`flow-view-media.md`](flow-view-media.md); passes, budgets and checks are in
[`flow-view-runtime.md`](flow-view-runtime.md).

---

## 1. The ghost layer

### 1.1 Why a composited layer, not sorted glass

`rendering-atmosphere-effects-flow.md` §5.1 sketches the ghosted body as two-pass translucent glass (back faces, then
front faces) with a Sobel outline. Drawn that way, every system inside sits *behind* one or two layers of blended
glass: its colours are tinted and, with frost, blurred, and the 21,300 translucent conductor tubes must be sorted
against the glass, which sorted alpha blending does per object, not per pixel, so a long hose passing through a panel
flips in front of and behind it as the camera moves. Order-independent transparency would fix the sorting at a large
bandwidth cost on the M4.

This design draws the body **once, into its own thin layer, and composites it behind the systems**:

1. While the flow view is on, the vehicle's ghosted parts leave the opaque pass and are drawn instead into a ghost
   buffer (depth, view-space normal, a part id and a material class; `R32Float` + `Rg16Snorm` + `R32Uint`, about
   `24 MB` at 1080p). Their geometry is drawn once, as it would have been in the opaque pass, so the vertex cost does
   not rise.
2. The world and the vehicle's active systems render normally (opaque pass for the world and solid systems, the
   conductor pass for cables, hoses and shafts).
3. A full-screen **ghost composite** reads the ghost buffer and adds, where a ghost surface lies in front of the scene:
   a frosted transmission of what lies behind it, a Fresnel rim, real specular light, and outlines. Systems inside the
   body are tested against the ghost depth only to decide whether they are inside the body; they are never covered by
   it. Their legibility is the same through one panel or five.

The look is the one the rendering design asks for (glass with crisp edges, lit by the scene's light), the systems are
never blurred, sorting disappears, and the cost falls (§1.5). Ultra adds a second, depth-peeled ghost layer so the
far side of the body also shows its edges (Everitt 2001).

### 1.2 The composite's terms

| Term | Method | Notes |
| --- | --- | --- |
| Transmission (frost) | The scene colour behind, read from the bloom pass's mip chain at a level set by the frost amount (default: mip 2 at 1080p, a soft blur), tinted by the glass's absorption | Free: Bevy's bloom already builds the chain (`rendering.md` §3.2). Frost 0 is clear glass; the smoked X-ray look (owner question 1) is a dark tint with low transmission |
| Fresnel rim | Schlick's approximation with IOR 1.45 on the ghost normal | Silhouettes and curvature read at grazing angles |
| Specular | The sun's specular lobe and the sky probe's reflection on the ghost normal at the panel's real roughness | Keeps the machine grounded in its scene by day; at night the lamps' reflections remain |
| Outlines | Discontinuities in part id, depth (scaled by depth) and normal, from the ghost buffer (Saito & Takahashi 1990) | One-pixel crisp lines; creases lighter than silhouettes; colour a neutral cool white at 35 % |
| Inside test | Ghost depth against the system's depth | Systems inside the body get a faint "inside" vignette at their edges, so depth order between body and systems reads |
| Exposure | The scene's physical exposure | At night the ghost almost vanishes, as glass would; the outlines keep a small emissive floor (a declared overlay, like UI) so the silhouette stays |

### 1.3 What is ghosted and what stays solid

| Class | In the active lens | Outside it |
| --- | --- | --- |
| Body panels, trim, covers, guards, glazing, seats | Ghost | Ghost |
| Structure (frame, members, booms) | Ghost; solid in the Stress & Faults lens | Ghost |
| Conductors (cables, hoses, pipes, ducts, shafts, belts, chains, signal wires, buses) | Solid flow rendering ([`flow-view-media.md`](flow-view-media.md)) | Dimmed to 12 % and desaturated |
| Machines and components of the lens's systems (battery, alternator, pump, valve block, cylinder, engine, gearbox) | Solid, in their real materials, desaturated 20 % so the flows lead | Ghost |
| The operator (the person in the cab) | Ghost silhouette with hands and feet solid on the controls they hold, since those are the inputs of the chain | Ghost |

The changeover fades over 0.25 s on the UI clock ([`flow-view-runtime.md`](flow-view-runtime.md) §6).

### 1.4 Shadows and light

The ghosted body stops casting shadows while the flow view is on, so the systems inside are lit by the sun and sky as
glass would let them be; the systems and the world keep theirs. Lamps, emissive parts and incandescent surfaces keep
lighting their surroundings physically.

### 1.5 Cost

| Item | GPU (High, 1080p, M4 estimate) |
| --- | --- |
| Ghost buffer (geometry moved from the opaque pass, cheaper shading) | `+0.03 ms` net |
| Ghost composite (one full-screen pass, bloom-chain read, edge detection) | `0.10 ms` |
| Ultra's second peeled layer | `+0.25 ms` (Ultra only) |

---

## 2. Depth cues, selection and focus

### 2.1 Depth in a dense tangle

1. **Depth-dependent halos** (Everts et al. 2009; after Interrante & Grosch 1997): each conductor impostor draws a thin
   dark halo whose width grows with the depth gap to what lies behind it, so a cable passing over another visibly
   crosses in front, and bundles separate into lines.
2. **Depth cueing** inside the machine: conductors farther from the camera within the vehicle's bounds lose up to 30 %
   of their lightness and saturation (the classical aerial-perspective cue).
3. **Occlusion among systems** is real: opaque cores and solid machines write depth.
4. **Ambient occlusion** from GTAO darkens conductors' contacts with solid machines, as in the normal view.
5. **Motion parallax**: the camera orbits with inertia, and a slight automatic sway (0.3°, off by default and with
   reduce-motion) can be enabled to reveal depth in still inspection.

### 2.2 Hover, selection, focus

| Interaction | Visual |
| --- | --- |
| Hover | A one-pixel outline in white around the hovered part or conductor, and its read-out ([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §3) |
| Select | The energy chain lights ([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §1); everything else drops to 15 % (focus+context; Furnas 1986; Card, Mackinlay & Shneiderman 1999) |
| Region focus | Scroll with `F` held sets a focus sphere (0.5 to 10 m) around the cursor's surface point: inside it everything is at full strength, outside it fades over 0.5 m. On a dense machine this is the fastest way to read one corner |
| Isolate | `Alt`+`I` hides all but the selection's chain and its machines (the ghost body stays as outline only) |
| Slice | A depth slider sweeps a clip plane parallel to the screen through the machine from front to back, hiding conductors and ghost in front of it, as medical slicing does; with cutaways, it shows a machine's layers in turn |
| Pin to LOD0 | Inspection pins the vehicle to LOD0 (`lod-systems.md` §4.1, `lod.md` §3.1 `FLOW_VIEW_TARGET`) |

---

## 3. Cutaways

### 3.1 Method

A cutaway removes a region of a machine's casing to show its working insides, as technical illustrations do (Li et al.
2007; Burns & Finkelstein 2008):

1. **The cut.** Each machine family declares its cut volume: a quarter-section wedge along its main axis by default
   (engines along the crank, gearboxes along the shafts, pumps along the drive shaft, valves along the spool), a
   half-section or a window as alternatives. The player can rotate the wedge about the axis.
2. **Clipping and caps.** The casing's parts are clipped against the cut volume in their fragment shader; the cut
   faces are capped by the stencil parity method (Rossignac, Megahed & Schneider 1992) on the watertight meshes the
   builder's generators produce (`builder-meshgen.md` §8), and filled with section hatching by material class following
   ISO 128-50's conventions in our own line style, with a machined-metal tint on cut cast iron and aluminium.
3. **Internals.** The family's generator builds its internal meshes from the part's own parameters (bore, stroke, rod
   length, cylinder count and layout, valve count, tooth counts and module, displacement, spool lands), on demand when a
   cutaway opens, cached by parameter key (`builder-meshgen.md` §11). They are never authored per vehicle
   (`PLAN.md` §18.1).
4. **Poses from the solver.** Every internal part's pose is a function of solver state: crank angle, joint angles, tooth
   phase, spool position, swashplate angle, valve lift. Nothing internal has its own clock.
5. **Flows inside.** The internal passages carry the media of [`flow-view-media.md`](flow-view-media.md) from the
   values at their nodes.

### 3.2 The engine (`machines-engines.md`)

| Element | Source | Visual |
| --- | --- | --- |
| Crankshaft, rods, pistons | `θ_crank` (the crank joint's angle), geometry `B, S, L_rod`, firing phases | Pistons at the slider-crank position `x = r cos θ + √(L² − r² sin² θ)` for each cylinder's phase (Heywood 1988, §2.2); rods and crank at true angles |
| Camshafts, valves | Valve timing and lift law (requested, `flow-view.md` §3.3) | Valves at their real lift for the cam angle; until the law is modelled, valves are drawn at the timing's open and closed states, hatched "lift not modelled" |
| Intake and exhaust gas | `AirPathState`, `ExhaustAfterState`, valve states | Cool wisps through open intake valves, hot ones through open exhaust valves at blowdown ([`flow-view-media.md`](flow-view-media.md) §4.2) |
| Injection | Injection events (crank angle, quantity, rail pressure) | Spray cones from the injector tip during the real injection window, length and opacity by quantity and rail pressure; in port-injected petrol engines, at the port |
| Spark | Ignition angle `θ_ign` | A brief spark at the plug at the real angle |
| Combustion | Per cylinder `w_k`, `IMEP_k`, the Wiebe burn fraction `x_b(θ) = 1 − exp(−a ((θ − θ_0)/Δθ)^{m+1})` the model uses (Heywood 1988, §9.2), fuel energy per cycle | The flash's radiant output in a frame is proportional to `Δx_b` over the frame's crank interval times the cycle's fuel energy times `w_k`. **Diesel:** a soot-luminous yellow-orange flame grows from the spray plumes (blackbody near 2,000–2,300 K). **Spark ignition:** a blue front (chemiluminescence) grows from the plug, its radius from the burned volume fraction (from `x_b` and the burned-to-unburned density ratio, about 4; Heywood 1988, §9.2), clipped by the chamber; yellow tinges when rich. A misfiring cylinder (`w_k = 0`) shows no flash. Knock (`knock_i` past its threshold) flashes the end-gas region |
| Firing order | Firing phases | Follows from the phases; nothing is scripted |
| Cylinder gas temperature | In-cylinder temperature where the model resolves it | Heat lens only |
| Lubrication and cooling | Oil gallery, bearing feeds, water jacket flows | Oil reaching the bearings, coolant around the liners |
| Block on its mounts | `M-MOUNT` joints | The block rocks against torque in the cutaway as outside (`PLAN.md` §21.2a) |

**Seeing combustion at speed.** At 1,800 rpm a four-cylinder four-stroke fires 60 times a second and a flash lasts
about 40° of crank (3.7 ms), shorter than a frame. Point-sampling would flicker at random; integrating the burn over the
frame (above) shows what a camera with a 1/60 s shutter sees, a steady flicker of the right brightness. Three ways to
see each event:
1. **Slow motion** (`T`): the simulation's own clock at 1/2 to 1/16; at 1/16, a 1,800 rpm engine shows each firing.
2. **Timing-light view** (cutaway only, `C` twice): *equivalent-time sampling*, as a sampling oscilloscope or a timing
   light works (Tektronix 2016). The selected machine is drawn at a display crank angle advancing 60° a second, each
   image evaluated from the engine model's own crank-angle functions (slider-crank, valve law, Wiebe burn, injection) at
   the current step's mean state. Every image is the model's answer for that angle; the legend says "timing-light view"
   and shows the real speed. The whole selected machine (its pulleys and fan too) uses the display angle; the rest of
   the world stays in real time. Valid in steady running; during a transient the images follow the step's changing
   mean state, which the legend notes.
3. **Single cycle** (engineering): the timing-light view paused at any crank angle, with `p(θ)` and `x_b(θ)` plotted
   beside it.

### 3.3 Gearboxes and drivelines (`machines-drivetrain.md`)

| Element | Source | Visual |
| --- | --- | --- |
| Gears | Tooth counts, module, helix; shaft angles | Involute gears generated from their real tooth counts at true phase; teeth in contact highlighted by mesh power ([`flow-view-media.md`](flow-view-media.md) §7.3) |
| Engaged path | Engaged gear pairs, synchro and dog states, shift-fork positions | Power bands follow only the engaged path; idle gears turn unlit; the fork moves at its real position during a shift; a synchro's cone slip glows |
| Planetary sets | Sun, ring and carrier speeds (Willis's relation) | Planets orbit and spin at the true speeds; held members lit by their brake's torque |
| Powershift clutch packs | Pack pressures, slip power | Packs apply and slip with their glow; a shift's overlap is visible |
| CVT, hydrostatic | Ratio, pump and motor displacements | Pulleys at their real sheave positions, or the hydrostatic loop as liquids |
| Torque converter | Impeller, turbine, stator speeds, lock-up | ATF circulating the torus ([`flow-view-media.md`](flow-view-media.md) §7.4) |
| Differential | Side speeds | Spider gears spinning only when the sides' speeds differ |

### 3.4 Pumps, motors and valves (`kn-net-fluid`)

| Element | Source | Visual |
| --- | --- | --- |
| Gear pump | `Pump::angle`, flow | Two gears at their true phase; oil particles carried round the periphery in the tooth spaces from inlet to outlet, the real displacement mechanism |
| Vane pump | Angle, cam ring | Vanes sliding in their slots at true positions |
| Axial piston pump or motor | Angle, swashplate angle from the displacement fraction | Pistons stroking in the barrel at their phase; the kidney ports lit high and low pressure; the swashplate swings as the compensator acts |
| Directional valve | Spool position, path flows | Spool lands moving in the bore; grooves connecting P, T, A, B light with their path's flow ([`flow-view-media.md`](flow-view-media.md) §3.4) |
| Relief, counterbalance, check | Opening | Poppet or spool at its real opening; the relief's jet |
| Cylinder | Travel, chamber pressures | Piston, seals and chambers as in [`flow-view-media.md`](flow-view-media.md) §3.4 |

### 3.5 Other machines

| Machine | Cutaway shows |
| --- | --- |
| Electric machines | Stator slots and windings, rotor, the field lobe and slip ([`flow-view-media.md`](flow-view-media.md) §2.6) |
| Batteries | Cells with SoC levels and current; a venting cell's gas ([`flow-view-media.md`](flow-view-media.md) §2.3) |
| Air compressors | Pistons, reed valves, discharge heat |
| Turbochargers | Compressor and turbine wheels (rotational blur), the bearing's oil feed, the wastegate or VGT vanes at their real positions |
| Brakes | Caliper pistons, pads, disc temperature (incandescent when hot), the brake line's pressure |
| Tanks | The free surface, baffles, pick-up |

### 3.6 Families without internals yet

Until a family's generator produces internals, its cutaway shows the casing's section and its solver state as labelled
glyphs (a shaft speed, a pressure, a valve state) with the "internals not yet modelled" hatch. This is honest and keeps
the family usable in the flow view from the day it joins the catalogue.

---

## 4. Legibility on a 100,000-part vehicle

The monster vehicle (`PLAN.md` §17.1a) has 12,800 power cables, 28,000 signal wires and 8,500 hoses. Drawn all at
once at full strength they would be noise. Legibility comes from structure first, then from a density budget.

### 4.1 Structure: draw what the build already groups

1. **Looms are bundles.** The builder routes harnesses as trunks with branches (`builder-routing.md` §4.2, §8). Beyond
   a screen-size threshold a loom is drawn as one tube carrying the aggregate of its members: lightness by the sum of
   transmitted power, pulses by the dominant direction's net current, hue by the highest voltage band inside it. Closer,
   the loom opens into its conductors over a 15 % distance band with a dither cross-fade (the rendering design's
   `VisibilityRange` method). This is physical edge bundling: the bundles are real (contrast Holten 2006, who bundles
   abstract edges).
2. **Lenses** remove whole systems to 12 %.
3. **Selection and region focus** (§2.2).

### 4.2 Density budget per screen tile

The screen is divided into `64 × 64`-pixel tiles. Each conductor fragment that would be drawn at full strength carries
an **importance**: selected chain > fault > active lens > transmitted power (log) > length on screen. A compute pass
counts full-strength coverage per tile; where a tile exceeds its budget (40 % of its pixels at full strength), the least
important conductors in it fall to the dimmed strength. Importance thresholds move with 1 s hysteresis and changes fade
over 0.3 s, so nothing pops. Signals, being numerous and low-power, are the first to dim unless the Electrical lens's
signal sub-system is chosen.

### 4.3 Screen-size levels for conductors

| Projected width | Drawn as |
| --- | --- |
| ≥ 3 px | Ray-cast tube impostor with core, jacket, pattern and halo ([`flow-view-runtime.md`](flow-view-runtime.md) §3.3) |
| 1 to 3 px | Tube impostor without jacket; pattern fades towards its mean as one cycle approaches four pixels (`fwidth`, as the prototype) |
| < 1 px | A prefiltered line with coverage alpha equal to its width (Chan & Durand 2005), colour and lightness only; never a shimmering sub-pixel tube |
| In a loom beyond the loom threshold | The loom's bundle (§4.1) |
| Inside closed bodywork beyond 40 m | Culled; the vehicle's system glow (§5) takes over |

### 4.4 Labels

Labels are few and earned: the selection's stages, faults, probes, and on hover. They use the game's typeface from the
MSDF atlas (`builder-design-language.md` §5, `rendering-materials-geometry.md` §2.1), sized to the camera distance with
a minimum of 11 px at 1080p, on a soft plate for contrast (WCAG 2.2 contrast 4.5:1 against the scene behind). They are
placed greedily by priority, each label taking the nearest clear slot around its anchor (as the networks lab's legends,
`docs/decisions.md` §5), with leader lines, and at most 24 on screen.

---

## 5. Far and huge machines (visual LOD)

| Situation | What the flow view shows | Source |
| --- | --- | --- |
| The selected or inspected vehicle | Everything | LOD0, pinned (`lod.md` §1) |
| Other vehicles within 60 m | Conductors at their screen-size level (§4.3), from their own LOD's values; interior flows only where the LOD recovers them (`lod-networks.md` interior recovery) | LOD0/LOD1 |
| Vehicles 60 m to 400 m | **System glow**: each major component (engine, battery, pump, hydraulic block, generator) glows softly in its system's hue with lightness by the aggregate power of that system, and heat by its temperature | The aggregate per system requested of `lod-systems.md` §4.1 |
| Beyond 400 m | Nothing, unless the vehicle is a target of the utilities lens or of a probe (a probe pins it, `lod.md` §1) | — |
| The world's grid and water mains | The utilities lens ([`flow-view-media.md`](flow-view-media.md) §10) | Utility networks at their LOD |

Clicking a far vehicle's glow selects it, pins it and brings its full detail in as it loads (off-thread,
`lod.md` §4.2), with the glow cross-fading into the conductors.

---

## 6. Edge cases

| Case | Behaviour |
| --- | --- |
| Camera inside the cab | The cab's own panels are ghosted from inside; the near plane never cuts a conductor in half visibly (impostors clip with a soft cap) |
| Vehicle partly off screen | Tiles and budgets are per screen tile, so the visible part is unaffected |
| Flow view near buildings with real glass | World glass stays the world's; only the inspected vehicles are ghosted |
| Photo mode | The flow view works in photo mode (depth of field, manual exposure); the beauty shots BS-11, BS-12 and their additions use it |
| A part breaks off | Its ghost and conductors go with its body; severed conductors end at the break |
| Tiny machines (a hand tool) | The camera's near distance shrinks to 0.15 m in the flow view; patterns are in metres, so a short hose shows few particles, which is true |
| Fog, rain, underwater | Weather particles dim with the flow view on (`rendering.md` §3.4); froxel fog still applies to the systems at half strength, so depth reads but the machine stays legible |
| Night | Emissive cores and real incandescence read strongly; the ghost keeps its outline floor (§1.2) |
| Two vehicles coupled (a tractor and its implement, a truck and trailer) | Both are pinned and ghosted together; the energy chain crosses the coupling (PTO shaft, hydraulic couplers, trailer plug) |

---

## 7. References

- Burns, M., & Finkelstein, A. (2008). Adaptive cutaways for comprehensible rendering of polygonal scenes. *ACM
  Transactions on Graphics (SIGGRAPH Asia)*, 27(5), 154.
- Card, S. K., Mackinlay, J. D., & Shneiderman, B. (1999). *Readings in Information Visualization: Using Vision to
  Think*. Morgan Kaufmann.
- Chan, E., & Durand, F. (2005). Fast prefiltered lines. In M. Pharr (Ed.), *GPU Gems 2*, ch. 22. Addison-Wesley.
- Everitt, C. (2001). *Interactive order-independent transparency*. NVIDIA technical report.
- Everts, M. H., Bekker, H., Roerdink, J. B. T. M., & Isenberg, T. (2009). Depth-dependent halos: illustrative
  rendering of dense line data. *IEEE Transactions on Visualization and Computer Graphics*, 15(6), 1299–1306.
- Furnas, G. W. (1986). Generalized fisheye views. *Proc. ACM CHI '86*, 16–23.
- Heywood, J. B. (1988). *Internal Combustion Engine Fundamentals*. McGraw-Hill.
- Holten, D. (2006). Hierarchical edge bundles: visualization of adjacency relations in hierarchical data. *IEEE
  Transactions on Visualization and Computer Graphics*, 12(5), 741–748.
- Interrante, V., & Grosch, C. (1997). Strategies for effectively visualizing 3D flow with volume LIC. *Proc. IEEE
  Visualization '97*, 421–424.
- ISO 128-50:2001. *Technical drawings — General principles of presentation — Basic conventions for representing areas
  on cuts and sections*.
- Li, W., Ritter, L., Agrawala, M., Curless, B., & Salesin, D. (2007). Interactive cutaway illustrations of complex 3D
  models. *ACM Transactions on Graphics (SIGGRAPH)*, 26(3), 31.
- Rossignac, J., Megahed, A., & Schneider, B.-O. (1992). Interactive inspection of solids: cross-sections and
  interferences. *ACM SIGGRAPH Computer Graphics*, 26(2), 353–360.
- Saito, T., & Takahashi, T. (1990). Comprehensible rendering of 3-D shapes. *ACM SIGGRAPH Computer Graphics*, 24(4),
  197–206.
- Tektronix (2016). *XYZs of Oscilloscopes* (primer; equivalent-time sampling). Tektronix, Inc.
- W3C (2023). *Web Content Accessibility Guidelines (WCAG) 2.2* (contrast, SC 1.4.3).
