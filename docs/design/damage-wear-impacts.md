# Impacts, crashes, panel deformation, glazing and fire design

Detailed physical specification for Kinetic's crash mechanics, energy-based crush, soft-body panel denting and tearing,
collision co-deformation, glazing fracture, secondary crash damage and fire core (`kn-impact` + `kn-fire`, Phase 1g;
plan sections 5.3a, 12.1, 16.2, 17.1a, 17.6, 17.6a, 21 and 24; catalogues [`docs/catalogue/body.md`](../catalogue/body.md),
[`docs/catalogue/structure.md`](../catalogue/structure.md), [`docs/catalogue/safety.md`](../catalogue/safety.md) and
[`docs/catalogue/wheels-brakes.md`](../catalogue/wheels-brakes.md)).

See [`damage-wear.md`](damage-wear.md) for the master damage-and-wear architecture, multi-rate coupling, renderer/sound/
save seams, two-layer UI contract, monster scenes (including 100-vehicle pile-up DW2), determinism rules and crates.

**Clean-room rule:** Every crush force, strain-rate law, shell yield-line integral, glass fracture rule and fire
heat-release model below comes from published impact mechanics, crashworthiness textbooks, standards and fire-safety
handbooks (Abramowicz & Jones, Wierzbicki, Jones, Cowper & Symonds, Campbell, Griffith, Babrauskas / SFPE, UN ECE R11 /
R43, EN 3). Nothing is derived from any other game.

---

## 1. Architecture: why energy-based crush + local shell cages instead of full explicit FEM

Plan §5.3a, §12.1 and §17.6a require:
- soft-body body panels (`panel_skin`, `closure_panel`, `plate`, `bumper_beam`) and frames that visibly dent, crease,
  fold and tear by their real material and thickness;
- collision shapes that dent with the drawn mesh;
- holes sized by the impact force and material;
- full deformation near the player (LOD0) and rigid breakage farther away (LOD1+), holding 60 fps in a 100-vehicle
  pile-up (DW2).

Comparing the three established crash-simulation architectures:

| Criterion | Explicit nonlinear shell FEM (LS-DYNA / Belytschko) | Pure rigid-body + cosmetic swap meshes | **Energy-based crush + local plastic shell cage (chosen)** |
| --- | --- | --- | --- |
| Stable timestep for 0.8 mm steel skin | $\Delta t \le L_e / c_s \approx 2\,\mu\text{s}$ ($2,000\times$ smaller than 240 Hz!) | 240 Hz | **240 Hz** (impulse-driven plastic projection, unconditionally stable) |
| Physical crash energy absorption & residual crush | Exact, but ~40–200 ms per car on M4 | Fake (rigid bounce; no energy absorption) | **Physical:** matches Abramowicz–Jones axial tube folding & Campbell crash stiffness within `±10–15%` |
| Works on arbitrary player-drawn body-designer panels (§16) | Requires high-quality conformal quad remesh | Impossible (needs pre-authored damaged meshes) | **Automatic:** generates a coarse plastic deformation cage (`32–192` vertices/panel) directly from any body-designer surface |
| Cost for 100 crashing vehicles (M4, 10 cores) | > 4,000 ms/frame | < 0.2 ms/frame | **≤ 2.8 ms/frame** (only contacted panels solve; zero cost when uncontacted) |

---

## 2. Contact impulse to crush work and energy absorption

When `kn-physics` resolves a contact manifold on body $A$ at contact point $\mathbf{p}_c$ with normal $\mathbf{n}$
(pointing into $A$), normal impulse $\lambda_n > 0$, tangential impulse $\boldsymbol{\lambda}_t$, and pre-contact
relative closing velocity $v_n^- = -\mathbf{v}_{\text{rel}}^- \cdot \mathbf{n} > 0$:

### 2.1 Plastic crush energy partition

A real steel car hitting a concrete wall at $15\text{ m/s}$ does **not** bounce back elastically at $e = 0.5$ — over
$85\text{–}95\%$ of kinetic energy is dissipated in plastic folding of the bumper, crash boxes, longitudinal rails and
outer skin, leaving a small elastic rebound $e_{\text{eff}} \approx 0.08\text{–}0.15$ (Campbell 1974, SAE 740565).

1. **Pre-impact effective mass along $\mathbf{n}$:**
   From `kn-physics`'s contact row effective mass $m_{\text{eff}} = (1 / K_{nn})$ (already computed by `kn-constraint`
   for every active contact!):
   ```text
   Kinetic energy available along n:      E_kin = ½ · m_eff · (v_n⁻)²
   Contact mean force over substep h:     F_c   = λ_n / h
   Row work over the step:                W_n   = λ_n · ½ · (v_n⁻ + v_n⁺)
   Plastic dissipation share:             ΔE_p  = max(0,  Σ_event W_n − E_el,max)
   ```
   where $E_{\text{el,max}} = \frac{1}{2} F_y^2 / k_{\text{loc}}$ is the local elastic strain energy stored before yield.
   - **Work is $\lambda_n \cdot \frac{1}{2}(v_n^- + v_n^+)$,** exact for one row. The earlier
     $\lambda_n v_n^- - \frac{1}{2}\lambda_n^2 / m_{\text{eff}}$ assumes the row acts alone, which a manifold's rows do not.
   - **$E_{\text{el,max}}$ is subtracted once a contact event,** not every step: the elastic store fills once, then every
     further joule of work in that event is plastic.
   - **$k_{\text{loc}}$ is defined** (§4.2): Reissner's point load on a shallow shell for a curved panel,
     $k = 4 E t^2 / (R \sqrt{3(1 - \nu^2)})$ (constant reproduced from memory: verify against Reissner 1946), or plate
     theory for a flat one.
2. **Crush compliance row in `kn-physics` (`ExternalRow::Crush`):**
   Rather than letting a rigid contact stop a vehicle in one $4.17\text{ ms}$ step (which produces an unrealistically
   short $400\,g$ spike), any body surface backed by a crushable member or panel supplies a **plastic crush-force cap**
   $F_{\text{crush}}(\delta_c, \dot{\delta}_c)$ and remaining stroke $\delta_{\max} - \delta_c$ to the contact solver:
   - While $\delta_c < \delta_{\max}$ and contact force would exceed $F_{\text{crush}}$, the contact impulse clamps at
     $\lambda_n \le F_{\text{crush}} h$ and advances plastic crush depth $\Delta \delta_c = \max(0, v_n^- h - \Delta\delta_{\text{el}})$!
   - Once a crash box bottoms out at its compaction limit ($\delta_{\max} \approx 0.72 L_{\text{box}}$ for progressive
     folding; Abramowicz & Jones 1984), $F_{\text{crush}}$ ramps stiffly into the backing chassis rail or engine block
     behind it — producing a **realistic 60–110 ms crash pulse (`15–35 g`)** instead of a 1-step rigid bounce, with
     exact kinetic-energy-to-crush-work conservation $\int F_{\text{crush}} \, d\delta_c = \Delta E_p$!
   - **The cap applies to the zone, not to each point.** A crush zone met by a 2–4-point manifold caps the manifold's
     sum: solve the block, then scale its $\lambda$ uniformly when the sum exceeds $F_{\text{crush}} h$ (otherwise four
     points carry four times the force). This keeps the Gauss–Seidel order and determinism. With two crushable bodies
     the cap is the weaker zone's and the stroke goes to it. The energy-equivalent impact load the structure reads
     (`damage-wear-structure.md` §7.2) uses the same $F_{\text{crush}}$, so the two never disagree at high speed.
   - **Restitution skips the plastic part:** with the restitution pass (`docs/research/contact-model.md` §1), $e$ is set
     by the elastic energy $\frac{1}{2}F^2/k$ only.
   - **Rate.** A crush row costs about 50 ns more than a plain contact row (estimate). In the research prototype, a
     1,400 kg car at 10 km/h on two crash boxes gave 41.9 mm of residual crush at 240 Hz and 45.9 mm at 2,400 Hz, with
     a 12 g peak at both: 240 Hz is adequate within 9 % in a simple integrator, and the real solver must do better for
     IMP-02. As built (decision §562) it is within 1 %: the depth is the crush work over the force, not the body's place.

---

## 3. Progressive axial crush of rails, crash boxes and tubes

For longitudinal structural members (`bumper_beam` crash boxes, `body_member` front rails, `tube_structural`,
`chassis_rail` tips) loaded axially or obliquely along a crush zone:

### 3.1 Abramowicz–Jones / Wierzbicki super-folding element

For a thin-walled tube of flow stress $\sigma_0 = \frac{1}{2}(f_y + f_u)$ (or power-law energy-equivalent flow stress
$\sigma_0 = \sqrt{f_y f_u / (1 + n_h)}$; Jones, *Structural Impact*, 2nd ed., ch. 9) and wall thickness $t$:

- **Square / rectangular hollow section** (side width $b$, or mean side $\bar{b} = \frac{1}{2}(b_y + b_z)$; Wierzbicki &
  Abramowicz 1983, *ASME J. Appl. Mech.* 50; Abramowicz & Jones 1984, *Int. J. Impact Eng.* 2(2)):
  ```text
  Half-wavelength of plastic fold:     H     = 0.99 · b̄^(2/3) · t^(1/3)
  Static mean crushing force:          P_m   = 13.06 · σ_0 · b̄^(1/3) · t^(5/3)
  Initial peak trigger force:          P_max = 1.65 · P_m     (1.15 · P_m with crush-initiator beads!)
  Effective compaction stroke:         δ_max = 0.73 · L_zone
  ```
- **Circular hollow section** (mean diameter $D$, wall $t$; Abramowicz & Jones 1984, *Int. J. Impact Eng.* 2(3),
  concertina/diamond modes):
  ```text
  Static mean crushing force:          P_m   = 6.0 · σ_0 · t² · √(D / t)     (axisymmetric / diamond blend)
  Effective compaction stroke:         δ_max = 0.75 · L_zone
  ```
- **Dynamic strain-rate strengthening (Cowper & Symonds 1957; Jones ch. 8):**
  High-speed impacts raise dynamic flow stress via mean fold strain rate $\dot{\varepsilon} \approx 0.25 \, v_n / H$:
  ```text
  P_m,dyn / P_m = 1 + (ε̇ / D_cs)^(1 / q_cs)
  ```
  with constants **chosen per sheet grade from published high-rate tensile data**. Symonds's classic hot-rolled mild
  steel is $D_{cs} = 40.4\text{ s}^{-1}, q_{cs} = 5$. The pair $D_{cs} = 6844\text{ s}^{-1}, q_{cs} = 3.91$, earlier
  attributed here to high-strength steel (`S700`/`22MnB5`), is the fit Abramowicz and Jones (1984, *Int. J. Impact
  Eng.* 2(2) 179–208) made to their own **mild-steel** square tubes (verified, `docs/research/verified-reference-data-B.md`
  row 3); it is not a high-strength steel value. Aluminium `6061-T6` $D_{cs} = 6500\text{ s}^{-1}, q_{cs} = 4$ (to be verified the same way). The choice
  matters: at 10 m/s IMP-01's dynamic mean force is **117.85 kN with 40.4/5 and 71.54 kN with 6844/3.91**, a factor
  of 1.65 (1.97 against 1.26 at 10 km/h). IMP-01 uses 40.4/5.
- **Oblique impact transition to global bending:**
  When impact angle $\theta$ off the rail axis exceeds the critical transition angle $\theta_{\text{crit}} \approx
  \arctan(1.5 \, \bar{b} / L_{\text{zone}})$ (typically $15^\circ\text{–}25^\circ$), axial folding yields to a
  global **plastic hinge** in `kn-structure` (§3.1 of [`damage-wear-structure.md`](damage-wear-structure.md)), bending
  the rail sideways instead of accordion-folding!

> **As built (`decisions.md` §623).** `Zone::along` gives a zone its tubes' line: it folds or bends by whichever takes the lesser push,
> and bends by Kecman's collapse (`Tube::most_moment`, `Tube::folded_moment`).

---

## 4. Body panels and plates: denting, creasing, tearing and co-deformation

### 4.1 Coarse plastic shell cage (`DeformCage`)

Every deformable body panel (`panel_skin`, `closure_panel`, `plate`, `plate_bent`, `shield`, `panel_corrugated`,
`panel_sandwich`) generated by the body designer (`PLAN.md` §16) compiles **two synchronized views** from the same
parametric surface:
1. **Render mesh** (high-resolution tessellation with bevels, hems, seams and LODs).
2. **`DeformCage`** (`32` to `192` vertices, `~15–25 cm` vertex spacing, triangulated with explicit boundary attachment
   pins to underlying `body_member` / `shell_frame` / `chassis_rail` nodes; `16 B/vertex` rest + `12 B/vertex` plastic
   displacement $\mathbf{u}_p$ + `4 B/vertex` accumulated plastic strain $\bar{\varepsilon}_p$ & tear mask).

Each render vertex stores **3 barycentric weights** into its enclosing `DeformCage` triangle (computed once at part
generation), so any plastic displacement $\mathbf{u}_p$ on the coarse cage smoothly and deterministically deforms the
high-res render mesh (plus recomputing bent normals and wrinkle-crease shading in the vertex shader!).

### 4.2 Material-driven local denting, creasing and tearing

When a contact impulse delivers plastic energy $\Delta E_p$ and force $\mathbf{F}_c$ at local point $\mathbf{p}$ on a
panel of thickness $t$, yield stress $f_y$, ultimate stress $f_u$, and fracture ductility $\varepsilon_f$:

1. **Yield-line & membrane energy balance (Jones ch. 6–7; Wierzbicki & Bhat 1986):**
   A local indentation of depth $w$ and influence radius $R_{\text{dent}}$ (bounded by the nearest stiffener, frame rib
   or flange edge!) absorbs energy through plastic bending along crease lines ($M_p = \frac{1}{4} f_y t^2$) plus
   in-plane membrane stretching ($N_p = f_y t$):
   ```text
   U_dent(w) = π · M_p · w · (2 + c_crease)  +  (π / 3) · N_p · w²
   ```
   - Solving the exact quadratic $U_{\text{dent}}(w + \Delta w) - U_{\text{dent}}(w) = \Delta E_p$ gives the new dent
     depth $\Delta w$ in **closed form** (`1` `sqrt`, zero iteration!).
   - **What the formula lacks, and its calibration.** It has no panel span, curvature or indenter radius of its own:
     those enter through $R_{\text{dent}}$ (bounded by stiffeners), $c_{\text{crease}}$ and the elastic threshold
     $E_{\text{el,max}} = \frac{1}{2}F_y^2/k_{\text{loc}}$ with $k_{\text{loc}}$ from Reissner (curved) or plate theory
     (flat) (§2.1). The threshold then scales as $\sigma_y^2 t^2 R$, DiCello and George's dent-resistance form
     $W \propto \sigma_y^2 t^4 / S$ with $S \propto t^2/R$ (form reproduced from memory: verify against SAE 740081);
     for a 0.7 mm outer panel that gives $k = 83\text{–}249$ N/mm and a 0.08–0.24 J threshold (research estimate). The
     rigid-plastic point-load assumption likely overstates small blunt dents (3.9 mm for a 1 kg stone, 9.0 mm for a
     4.5 kg headform at 10 km/h), so depths are **calibrated against published quasi-static and dynamic dent tests
     (SAE J2575-type data) before any tolerance is stated**.
   - Because $M_p \propto t^2$ and $N_p \propto t$, a `0.7 mm` steel car wing dents easily from a low-speed bump, a
     `1.0 mm` aluminium bonnet resists light dents slightly less at equal yield but creases sharply, and a `6 mm` steel
     skid plate or excavator counterweight shrugs off rocks that would fold sheet metal!
2. **Material failure character (`docs/catalogue/body.md`):**
   - **Ductile steel (`DC04`–`S355`) & aluminium (`5052`/`6061`):** Smooth plastic indentation with sharp crease ridges
     at frame boundaries; paint chips and scuffs where $|\Delta \bar{\varepsilon}_p| > 0.02$ (exposing primer/bare metal
     to corrosion!). Tearing occurs when local membrane strain $\bar{\varepsilon}_p \approx \frac{1}{2}(w / R_{\text{dent}})^2$
     exceeds ductile fracture strain $\varepsilon_f$ (Cockcroft–Latham / forming-limit tearing: `0.25` mild steel, `0.14`
     Al, `0.06` press-hardened `22MnB5` boron steel — strong but brittle!).
   - **Thermoplastic bumper fascias (`PP`/`TPO`, 2.5–3.5 mm):** High elastic rebound (`ε_el ≈ 0.05`): light parking bumps
     (`w < 25 mm`) spring back elastically with only paint scuffs; deeper impacts crease permanently (whitening/stress
     marks) or crack cleanly past $\varepsilon_f \approx 0.15$.
   - **Composites (`GFRP`, `CFRP`):** Linear-elastic up to brittle delamination/splintering ($\varepsilon_f \approx 0.015\text{–}0.025$):
     zero permanent steel-style denting; past threshold, local triangles rupture into jagged holes and spawn brittle
     splinter debris.
   - **Holes sized by force and material (`PLAN.md` §17.6a):** When a sharp/concentrated punch (tow bar, rock, bollard,
     forklift tine) exceeds the material's shear-plugging / petalling force $F_{\text{tear}} = \pi d_{\text{punch}} t \cdot (f_u / \sqrt{3})$
     (Jones §7.5), the struck cage triangles are marked **torn** (`tear_mask` bit set), creating an actual **physical
     hole** whose area $A_{\text{hole}}$ equals the torn triangles' area — feeding directly into:
     - `kn-flood` hull breach Torricelli inflow (`air-water-hydro.md`)!
     - `kn-aero-surface` drag/venting (`air-water-aero.md`)!
     - `kn-net-fluid` punctured tank/radiator outflow!
     - visual hole/torn-edge rendering!

> **As built (`decisions.md` §576).** The hole's area, centre and height go to the hull's flooding opening
> (`kn_couple_impact::Breaches`), and a broken pane's and an open door's with them.

> **As built (`decisions.md` §577).** A pressure over a bay of plate between its frames, a slam's, bows it by Jones's clamped
> strip: `p_c = 4 f_y t²/s²`, then `2 w/t` times that, or as far as its work goes (`Panel::press`, `Cage::press`).

### 4.3 Collision shape co-deformation (`PLAN.md` §17.6a)

"Collision shapes dent with the mesh" is enforced without expensive per-frame convex decomposition:
- **LOD0 vehicles nearest the player (radius `≤ 80 m`, up to `16` at once — a deformation cap inside `lod.md` §8.3's 24 LOD0 vehicles within 120 m; the rest keep their crush rows and deform when they come closer):**
  Each deformable panel's collision shape in `kn-geom` is a compact **coarse convex-patch / triangle-soup sub-shape**
  generated directly from its `32–192`-vertex `DeformCage`! When any cage vertex moves by `> 2 mm`, only that panel's
  `DeformCage` positions and local AABB update in-place (`< 8 µs/panel`) — so the collision geometry matches the dented
  visual surface to within `< 5 mm` at all times, allowing a crushed bonnet to expose the engine block behind it and a
  dented door to catch on a crumpled wing!
- **LOD1+ vehicles (farther away, or passive vehicles beyond the 16 closest in DW2):**
  Per `PLAN.md` §5.3a and §12.1, vertex cages are **not** allocated or updated; impacts still dissipate exact crush
  energy (`ExternalRow::Crush`), bend structural frame joints (`kn-structure`), shatter glass, and break off parts at
  their exact real strengths!

**As built (plan 1.27, `decisions.md` §517).** `kn_geom::Skin` is the panel's collision shape: one convex column under each
whole cage triangle, down to the face behind, given to a box body with `World::set_skin` once a vertex has moved 2 mm.
`kn_couple_impact::Fascia` turns the world's blows on the face into dents and hands the skin over. The nearest-sixteen cap
waits for 1.38.

---

## 5. Glazing fracture (`glazing`, UN ECE R43)

Every window drawn on a body surface (`docs/catalogue/body.md`) simulates its exact glazing material and mounting:

| Glazing type | Physical trigger | Fracture response | Downstream simulation effects |
| --- | --- | --- | --- |
| **Toughened / tempered glass** (side, rear, cab doors; 3.15–6 mm) | Tensile surface stress $\sigma_1 > \sigma_{\text{temp}}$ (`120–150 MPa`, including `80–100 MPa` thermal pre-compression) from frame racking ($\Delta\gamma_{\text{frame}}$) or point impact energy $E_{\text{imp}} > E_{\text{dice}}$ (`~2–6 J` sharp stone, `~15–30 J` blunt) | **Instant total dicing shatter** (Griffith supercritical release of stored temper energy): glass pane removes its collider & mesh and emits cubic glass-dice visual particles + shatter audio | Window opening becomes physically open: `kn-aero` cab wind rush & noise jump; rain/water enters cab; `kn-flood` compartment opening area becomes full frame aperture! |
| **Laminated glass** (windscreens, 4.5–6.8 mm, 0.76 mm PVB interlayer; UN ECE R43) | Outer/inner soda-lime ply fractures at $\sigma_1 > 55\text{ MPa}$ (`~3–8 J` stone chip or frame twist); PVB interlayer tears only past $E_{\text{PVB}} \approx 180\text{–}350\text{ J}$ per 10 cm breach | **Staged cracking & retention:** (1) stone chip bullseye/star; (2) radial & concentric spiderweb cracks anchored at exact impact UV `(u, v)` + crack density from energy; (3) inward sagging / bulging; (4) tear-through hole only past $E_{\text{PVB}}$ | Visibility occluded through cracked regions (driver/camera view); wiper blade wears $5\times$ faster over cracked glass; remains airtight/watertight until PVB tears or urethane `M-BOND` peels! |
| **Polycarbonate / stretched acrylic** (aircraft canopies, forestry/heavy cabs; 3–8 mm) | Impact energy $10\times$ glass (polycarbonate); flexural cracking in acrylic | Scratches, crazing haze, ductile bending (PC) or brittle crack line (acrylic) without dicing | Optical haze reduces clarity; structural cabin pressure/water seal holds until crack opens |

> **As built (`decisions.md` §623).** `kn_couple_impact::Racked` reads a frame's lean and winding from the bodies its corners are on and
> breaks its pane by them (`Glazing::rack`). Plastic panes bow or crack (`Kind::Polycarbonate`, `Kind::Acrylic`, §678).

*Heated glazing:* A crack crossing a printed heating element severs traces proportionally to crack length, raising the
element's resistance (or opening the circuit) in `kn-net-dc` — visible in cold weather as an un-defrosted band on the
rear glass! **As built** (decision §1242) on a laminated windscreen with wires in it: `kn_couple_weather::Heated`.

---

## 6. Geometry-driven secondary crash consequences (zero RNG damage tables)

Nothing in a crash breaks by a random dice roll. Every secondary failure is triggered by real spatial overlap or
real transmitted force from the crushed zone:

1. **Radiator, intercooler, condenser and tank puncture:**
   When a `DeformCage` or intruding body pushes into a `radiator` core or `tank_liquid` wall past its fin/wall crush
   allowance (`15–30 mm` fin core, `5 mm` tank wall) with force exceeding wall puncture strength, an exact orifice
   `A_leak` opens in `kn-net-fluid` (hot pressurised coolant sprays out as steam/mist, coolant level drops, engine
   overheats; fuel tank drips fuel onto the ground and feeds the fire model!).
2. **Pinched or severed hoses, tubes and cables:**
   Each spline segment of a placed `cable`, `hose`, or `tube` checks against any overlapping moving `DeformCage` /
   colliding edge:
   - **Hydraulic/brake/fuel hose or tube** pinched past $0.4 \, d_{\text{OD}}$ increases flow restriction (`Orifice`
     constriction in `kn-net-fluid`); sheared past wall tensile strength bursts open (`A_leak = A_bore` to atmosphere →
     brake circuit pressure loss on that split circuit, steering/boom hydraulic oil jet!).
   - **Electrical cable** pinched past insulation crush thickness (`~0.8–2.0 mm` PVC/XLPE) against a metal body panel
     creates a real **low-resistance short to chassis earth** (`R_fault = 5–50 mΩ`) in `kn-net-dc`/`kn-net-ac` → sparks,
     arc heat, and **blows the real upstream fuse or breaker**! Stretched past conductor ultimate strain (`~15%` copper)
     opens the circuit cleanly (`R = ∞`).
   - **As built** (decision §1241): `kn_couple_impact::Intrusion::{pinch, squash, stretch}`.
**As built** (decision §660): `kn_stress::damage::Wreck` holes an engine's radiator, fuel line and oil line, each at its
   depth, in `kn_couple_machines`' own circuits, and what leaks burns in `kn_couple_fire::Blaze`.
3. **Closure binding and latch release (`closure_panel`, `latch`):**
   If a door opening's frame diagonals rack by `> 6 mm`, the door's `M-LATCH` / `M-HINGE` joint friction ramps up
   (door jams shut and requires pry-bar force in workshop!). If crash load on the striker exceeds the latch's real
   UN ECE R11 rating (`11 kN` longitudinal / `9 kN` transverse for car doors), the latch pops open in the crash.
   *As built (`decisions.md` §668):* `kn_impact::{Latch, Opening}` and `kn_couple_impact::Closure`. The 6 mm is what a gap of 2 mm
   round a car's door leaves its diagonal; past it the frame pinches the door, which drags until its edge is out.
   Its handle, its lock and the seals it shuts against are `kn_impact::{Handle, Seal}` and `closure::Lever` (§1263).
4. **Wheel rim bend & suspension alignment shift:**
   A kerb impact exceeding `wheel_rim` flange yield (`wheels-brakes.md`) stores a permanent radial & axial runout vector
   `(e_r, e_a)` on the rim, oscillating the tyre's contact radius `r₀ + e_r cos(θ)` and camber `γ + e_a sin(θ)` at wheel
   rotation frequency → **real speed-dependent steering wobble**! (The rim's half is **built**, `decisions.md` §579.) Bent control arms or tie rods (`kn-structure` plastic
   hinge) physically shift static toe and camber, pulling the steering wheel off-centre and accelerating tyre scrub wear! A tie rod's
   bend is **built** (`decisions.md` §1027): `kn_suspension::rod::Rod` on a car's `Rolled` rods; so is a
   strut's lower arm that folds (`kn_suspension::arm::Arm`, `decisions.md` §1204).

**As built** (`decisions.md` §1230): the damage lab's car door hangs in a frame that racks as a linkage, with a side window bonded in beside it that dices
some time after the door has jammed. The worn yard's fourth pair is two jacks, one on too thin a rod.

---

## 7. Fire: ignition, heat-release rate, spread and suppression (`kn-fire`)

Plan §17.6a requires **fire with a heat-release and spread model**, and `docs/catalogue/safety.md` defines real fire
detectors and extinguishers (powder, CO₂, foam, water mist).

**As built** (decisions §413, §610): pools, rooms and steel in `kn_fire::{Pool, Room, Member}`; what a leak feeds, what
lights and burns out in `kn_fire::{Spill, Solid, Venting}`; flames leaning in the wind and lighting each other in
`kn_couple_fire::{Flame, Blaze}`.

### 7.1 Ignition conditions (physical, deterministic)

A fire cell (attached to a part or a leaked fuel/oil pool on the ground) ignites **only** when all three legs of the
fire triangle hold simultaneously:
1. **Combustible fuel present:** Leaked liquid fuel/oil pool (`petrol`, `diesel`, `hydraulic_oil`, `engine_oil`), solid
   combustible material (`rubber`, `plastic`, `wood`, `PVC_insulation`, `paint`), or vented lithium-ion battery electrolyte
   gas (`machines-storage.md` thermal runaway!).
2. **Oxidiser available:** Local oxygen volume fraction $Y_{O_2} > Y_{O_2,\min}$ (`0.14` for hydrocarbon flames; `0.0`
   not needed for Li-ion cathode oxygen release during thermal runaway!). Flooding an enclosure with CO₂ drops $Y_{O_2}$
   below `0.14` and snuffs hydrocarbon fire (while posing a real hypoxia hazard if the player stays inside!).
3. **Ignition source above threshold:**
   - **As built** (decision §660), the temperatures below hold shut in with the vapour; a leak dripping on metal in the open
     takes some 300 K more (`Fuel::dripping`: diesel 543 °C, engine oil 510 °C, petrol 613 °C).
   - Surface temperature $T_{\text{surf}} \ge T_{\text{AIT}}$ (auto-ignition temperature: petrol `~280 °C`, diesel `~210 °C`
     on a glowing exhaust manifold/turbocharger!, hydraulic oil `~340 °C`, paper/wood `~250 °C`); **or**
   - Electrical arc / short-circuit spark energy $E_{\text{arc}} \ge E_{\text{ign}}$ near vapour above its flash point
     (petrol `−43 °C`, diesel `+55 °C`, hydrogen from an overcharging lead-acid battery near jump-lead sparks!); **or**
   - A lightning attachment's Joule energy $W/R$ from `LightningStrikeEvent` (`weather-precip.md` §4).

### 7.2 Heat-release rate (HRR) and thermal-network coupling

Active fires use the pool/surface burning rate law (Babrauskas 1983, *Fire Technology* 19(4); SFPE *Handbook of Fire
Protection Engineering*, 5th ed., ch. 26 & 66):

```text
Mass burning rate:     ṁ_f = ṁ″_∞ · (1 − exp(−k β D_pool)) · A_burn · f_O2 · f_suppress
Heat-release rate:     Q̇   = χ · ṁ_f · ΔH_c          (W)
```

- Published constants (Babrauskas 1983 Table 1): petrol $\dot{m}''_\infty = 0.055\text{ kg/(m}^2\cdot\text{s)}$,
  $\Delta H_c = 43.7\text{ MJ/kg}$, $\chi = 0.85$; diesel $\dot{m}''_\infty = 0.045$, $\Delta H_c = 42.6\text{ MJ/kg}$,
  $\chi = 0.80$; hydraulic oil $\dot{m}''_\infty = 0.035$, $\Delta H_c = 40.0\text{ MJ/kg}$; rubber tyres
  $\dot{m}''_\infty = 0.025$, $\Delta H_c = 32.0\text{ MJ/kg}$.
- **Direct coupling to `kn-net-heat` & `kn-structure`:**
  - Radiative fraction ($\chi_r \approx 0.30\text{–}0.35$) and convective plume ($\dot{Q}_c = (1 - \chi_r)\dot{Q}$) inject
    real heat watts into neighbouring parts' `kn-net-heat` thermal nodes (inverse-square view factor + upward buoyancy
    cone tilted by `kn-atmo` wind vector!).
  - Steel members heated past $400\,^\circ\text{C}$ lose yield strength per **EN 1993-1-2 Table 3.1** ($k_{y,\theta} = 1.0$
    at $400\,^\circ\text{C}$, $0.78$ at $500\,^\circ\text{C}$, $0.47$ at $600\,^\circ\text{C}$, $0.23$ at $700\,^\circ\text{C}$);
    aluminium softens past $150\text{–}250\,^\circ\text{C}$; tyres and pressurised hydraulic hoses burst from rising internal
    pressure/temperature; plastic/insulation melts and spreads the fire!
    *As built* (`decisions.md` §1205): aluminium by `kn_fire::aluminium`, a tyre in flames by `kn_tyre::gas::scorch`.
- **Extinguisher suppression (`safety.md`):**
  - **Dry powder (ABC):** Rapidly interrupts chain reaction ($f_{\text{suppress}} \to 0$ across sprayed cone), but does
    not cool hot metal — fire can **re-ignite** if hot exhaust stays above $T_{\text{AIT}}$ with leaking diesel!
  - **CO₂:** Displaces $Y_{O_2}$ inside enclosures (excellent for electrical & genset fires; ineffective in strong open wind).
  - **Foam / water mist:** Blankets liquid pools (cuts $\dot{m}_f$) and cools surfaces (high latent heat of vaporisation),
    but water on live Class B electrical causes earth faults!
  - **As built** (decision §1172): `kn_fire::Water` and `Blaze::hosed`, a jet or a fog; `kn_couple_fire::parting` is the spark of a live wire let go of.
  - **Cost:** Only active fire zones allocate a `FireNode` (`64 B`); zero fires = `0.00 ms` CPU!

### 7.2a A vessel that bursts (`kn_fire::burst`, `docs/decisions.md` §1022)

A shell parts at `2 R_m t / D` of its thinnest place; the gas swells with no heat lost, `E = p V / (γ − 1) (1 − (p₀/p)^((γ−1)/γ))`; its
blast is Kinney and Graham's for the TNT of the same energy, no more than the vessel's own pressure; a fifth of the energy throws the shell.

### 7.3 Fire that runs over open ground

`kn_fire::grass` and `kn_couple_fire::Field` (decisions §935, §936): Rothermel's model of 1972 for how fast a front goes through dead grass, in wind, up a slope and by the grass's own water, on ground laid
out in squares. Roads, ploughed strips and wetted grass stop it where they are wider than one and a half of its flame lengths. Its flames light what stands in it, and any fire that touches dry grass lights that.
`kn_fire::Kindling` (decisions §938, §939) is what starts it without a flame: a fallen wire's arc, and a hot exhaust in the grass. Brush, litter and slash burn by the same model's whole sum (§945); a conifer's crown takes fire by Van Wagner's rule and throws burning flakes that carry the fire over a road (§946). Not yet: a running crown fire in a closed forest, and the wind a large fire makes for itself.
 A grinder, a blade on stone or a dragging chain throws flecks of hot metal (`kn_fire::sparks`, decisions §1086): one lights fine fuel where it lands only if it is both hot and large enough, or if it is still burning, as ground mild steel is. Damage lab bench 5, key `G`.

---

## 8. Data layout, validation cases (`IMP-01` to `IMP-08`) and edge cases

### 8.1 Data layout and memory

| Table | Layout | Size | Budget for 100 vehicles (16 LOD0, 84 LOD1) |
| --- | --- | --- | --- |
| `CrushZone` | Flat `Vec` (64 B/zone): `section`, `mat`, `length`, `stroke`, `peak_done`, `active` | `64 B` | `~64 KB` (10 zones/vehicle) |
| `DeformCage` (LOD0 only, lazy on first impact or LOD0 proximity) | `rest_pos: Vec<[f32; 3]>`, `disp: Vec<[f32; 3]>`, `strain_flags: Vec<u32>`, `tris: Vec<[u16; 3]>` | `~3.5 KB / panel` (`~100` verts avg) | `~11 MB` (`16` LOD0 vehicles × `~200` panels max) |
| `GlazingState` | `kind: u8`, `shattered: bool`, `impacts: SmallVec<[GlassImpact; 4]>`, `pvb_tear: f32` | `64 B / pane` | `~64 KB` |
| `FireNode` (sparse active list) | `pos`, `fuel_kg`, `pool_area`, `hrr_w`, `o2_frac`, `suppress_frac` | `64 B / active fire` | `< 64 KB` |

### 8.2 Validation table (`IMP-01` to `IMP-08`)

| ID | Test case | Inputs | Hand / published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **IMP-01** | Square crash-box axial folding (quasi-static & dynamic) | $80 \times 80 \times 2.0\text{ mm}$ mild steel tube ($\sigma_0 = 297.5\text{ MPa}$, $L = 0.40\text{ m}$), crushed quasi-statically and at $v_0 = 10\text{ m/s}$ ($D_{cs}=40.4, q_{cs}=5$) | Abramowicz & Jones (1984): $H = 23.2\text{ mm}$, $P_{m,\text{stat}} = 53.15\text{ kN}$ ($10.63\text{ kJ}$ per $200\text{ mm}$); Cowper–Symonds at $\dot{\varepsilon} = 108\text{ s}^{-1}$ gives $P_{m,\text{dyn}} = 117.85\text{ kN}$ (71.54 kN with 6844/3.91; §3.1) | `1%` vs closed-form Abramowicz–Jones + Cowper–Symonds | **CI** |
| **IMP-02** | Vehicle rigid-barrier crash energy conservation | $1\,500\text{ kg}$ car with two front rails hitting rigid wall at $10\text{ m/s}$ ($E_k = 75.0\text{ kJ}$) and $15.6\text{ m/s}$ ($56\text{ km/h}$, $182.5\text{ kJ}$) | Total crush work $\int F_{\text{crush}}\,d\delta + E_{\text{rebound}} + E_{\text{solver}} = E_k$, where $E_{\text{solver}}$ is the contact solver's own counted dissipation; crash duration `55–110 ms`, peak deceleration `18–40 g` (Campbell 1974 / NHTSA barrier band). **Prerequisite:** the restitution pass (`docs/research/contact-model.md` §1); without it a rebound's energy goes into contact damping and cannot be audited | `1%` energy balance; inside Campbell pulse band | **CI** |
| **IMP-03** | Panel dent depth vs thickness & material | $100\text{ J}$ blunt punch ($R = 60\text{ mm}$) onto clamped $0.7\text{ mm}$ vs $1.4\text{ mm}$ steel `panel_skin` and $2.5\text{ mm}$ CFRP panel | Yield-line + membrane quadratic $U_{\text{dent}}(w) = 100\text{ J}$: $0.7\text{ mm}$ steel 25.0 mm, $1.4\text{ mm}$ steel 17.0 mm (ratio **0.68**; tends to $1/\sqrt{2}$ in the membrane regime; the earlier "< 0.55×" contradicted the formula); CFRP splinters instead of ductile denting. Absolute depths calibrated against published dent tests (§4.2) before a tolerance on them is stated | `1%` vs analytical $U_{\text{dent}}(w)$ (formula only); calibration tolerance to be set | **CI** |
| **IMP-04** | Sharp-punch hole sizing & hull breach hand-off | $20\text{ kN}$ / $80\text{ kN}$ spike onto $4\text{ mm}$ `5083` Al hull plate ($f_u = 310\text{ MPa}$) | Shear-plugging $F_{\text{tear}} = \pi d t f_u / \sqrt{3}$: $20\text{ kN}$ dents without hole; $80\text{ kN}$ opens physical hole $A_{\text{hole}} > 0$ matching torn triangles | Exact pass/fail threshold; `5%` hole area | **CI** |
| **IMP-05** | Toughened vs laminated glazing fracture (UN ECE R43) | Identical $20\text{ J}$ impact on $4\text{ mm}$ toughened side pane vs $5.5\text{ mm}$ laminated windscreen | Toughened dices completely and opens aperture to `100%`; laminated produces spiderweb crack map, retains `0%` aperture until $E > E_{\text{PVB}}$ | Exact state transitions | **CI** |
| **IMP-06** | Secondary crash short-circuit & fluid puncture | Front rail crushes `120 mm` through a `12 V` positive starter cable and radiator core | Cable pinches to earth → `kn-net-dc` fault current blows real fuse; radiator opens `A_leak` → `kn-net-fluid` pressure drops & coolant drains | Exact causal chain, zero RNG | **CI** |
| **IMP-07** | Pool fire HRR, steel softening & CO₂ suppression | $0.5\text{ m}^2$ diesel pool beneath loaded S355 steel beam in closed genset room; CO₂ discharge triggered at $t = 60\text{ s}$ | Babrauskas HRR $\dot{Q} \approx 680\text{ kW}$; steel beam heats past $550\,^\circ\text{C}$ and sags per EN 1993-1-2; CO₂ drops $Y_{O_2} < 0.14$ and extinguishes fire | `2%` HRR & EN 1993-1-2 $k_{y,\theta}$ | **Gate** |
| **IMP-08** | Low-speed front crush | $1\,400\text{ kg}$ car at $10\text{ km/h}$ into a rigid barrier on two $70 \times 70 \times 1.8\text{ mm}$ crash boxes ($\sigma_0 = 280\text{ MPa}$) | Residual crush 15–45 mm (Campbell 1974 band, $b_0 \approx 8$ km/h, $b_1 \approx 0.72$ km/h per cm: values reproduced from memory, verify against SAE 740565); 240 Hz and 2,400 Hz within 5 %; crush work + rebound + solver dissipation = KE | `1%` energy; in band | **CI** |

### 8.3 Edge cases

- **Glancing scrape at high speed:** Tangential impulse $\boldsymbol{\lambda}_t$ produces **paint-scratch decals, sparks and
  local shear scoring** rather than inward crush depth — only normal plastic work drives inward denting `w`.
- **Self-intersection of deeply crushed panels:** `DeformCage` inward vertex displacement is clamped against the rigid
  backing structural envelope (or opposing inner skin minus `2 t`), preventing inside-out inverted triangles in the
  renderer and collision mesh!
- **LOD0 ↔ LOD1 transition:** When a dented LOD0 vehicle moves beyond `80 m`, its `DeformCage` goes dormant on disk as
  decided (`damage-wear.md` §9.2, decision 5; ~1.2 KB per crashed panel, nothing lost) and only stops receiving per-frame vertex-buffer
  uploads; when returning within `80 m`, the exact dent geometry reappears identically.
- **Unphysical micro-bounce jitter:** Contacts with $E_{\text{kin}} < 0.5\,E_{\text{el,max}}$ remain purely elastic in
  `kn-physics` and never touch `DeformCage`, guaranteeing `0.00 ms` impact cost during normal driving!

---

## 9. References

- Abramowicz, W., & Jones, N. (1984). Dynamic axial crushing of square tubes. *International Journal of Impact Engineering*, 2(2), 179–208. DOI `10.1016/0734-743X(84)90005-8`.
- Abramowicz, W., & Jones, N. (1984). Dynamic axial crushing of circular tubes. *International Journal of Impact Engineering*, 2(3), 263–281. DOI `10.1016/0734-743X(84)90010-1`.
- Babrauskas, V. (1983). Estimating large pool fire burning rates. *Fire Technology*, 19(4), 251–261. DOI `10.1007/BF02380810`.
- Campbell, K. L. (1974). Energy basis for collision severity. *SAE Technical Paper* 740565. DOI `10.4271/740565`.
- Cowper, G. R., & Symonds, P. S. (1957). *Strain-Hardening and Strain-Rate Effects in the Impact Loading of Cantilever Beams*. Technical Report 28, Division of Applied Mathematics, Brown University.
- DiCello, J. A., & George, R. A. (1974). Design criteria for the dent resistance of auto body panels. *SAE Technical Paper* 740081.
- EN 1993-1-2:2005. *Eurocode 3: Design of steel structures — Part 1-2: General rules — Structural fire design* (Table 3.1). CEN.
- Griffith, A. A. (1921). The phenomena of rupture and flow in solids. *Philosophical Transactions of the Royal Society A*, 221, 163–198.
- Hurley, M. J. et al. (Eds.) (2016). *SFPE Handbook of Fire Protection Engineering* (5th ed.). Springer. ISBN `978-1-4939-2564-3`.
- Jones, N. (2012). *Structural Impact* (2nd ed.). Cambridge University Press. ISBN `978-0-521-88547-8`.
- Reissner, E. (1946). Stresses and small displacements of shallow spherical shells. *Journal of Mathematics and Physics*, 25, 80–85.
- UN ECE Regulation No. 11 (*Door latches and door retention components*) & Regulation No. 43 (*Safety glazing materials*).
- Wierzbicki, T., & Abramowicz, W. (1983). On the crushing mechanics of thin-walled structures. *ASME Journal of Applied Mechanics*, 50(4a), 727–734.
- Wierzbicki, T., & Bhat, S. U. (1986). A moving hinge solution for axisymmetric crushing of tubes. *International Journal of Mechanical Sciences*, 28(3), 135–151.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-damage-wear.md` (§5.4, items 12–15), applied here: crush work counted as
$\lambda \cdot \frac{1}{2}(v^- + v^+)$, $E_{\text{el,max}}$ subtracted once a contact event and $k_{\text{loc}}$ defined
(§2.1); the crush cap on the zone's manifold sum, the weaker zone crushing (§2.1); Cowper–Symonds constants chosen per
grade, the 6844/3.91 attribution corrected (since verified as mild steel) and IMP-01's choice stated (§3.1); the dent formula's missing
span, curvature and threshold named and its depths left to calibration (§4.2, IMP-03 corrected to 0.68); the
restitution pass made a prerequisite of IMP-02, with the solver's dissipation counted; new case IMP-08. Values marked
"from memory" in the research are written as values to verify, with their sources. Restitution is a prerequisite of
step 1g.3 (`damage-wear.md` §8.3).

Consistency pass (2026-12-12; `docs/research/verified-reference-data-B.md` rows 3–4): Cowper–Symonds 6844/3.91 is
Abramowicz & Jones's mild-steel fit, verified; 40.4/5 is the classic mild-steel pair.
