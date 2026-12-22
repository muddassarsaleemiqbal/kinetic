# Air and water simulation design

Master architecture and cross-cutting specification for Kinetic's atmosphere, aerodynamics, ocean, inland water,
hydrodynamics and flooding core (Phase 1f; plan sections 16.2–16.3, 17.1a, 17.6, 17.6a, 17.7, 20.6, 21.2, 22.1, 24).

To keep every design document focused and well under 900 lines, the three domain physics specifications live alongside
this master hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`air-water-atmosphere.md`](air-water-atmosphere.md)** | Atmosphere, wind, turbulence, downwash (`kn-atmo`) | ISO 2533 ISA + weather QNH/temp offsets, Alduchov–Eskridge moist air & icing LWC, log ABL + Jackson–Hunt ridge speedup + building shelter, MIL-HDBK-1797 Dryden/von Kármán 240 Hz digital filters, rotor wall-jet downwash & Burnham–Hallock wake vortices |
| **[`air-water-aero.md`](air-water-aero.md)** | Built-shape aero, wings, rotors, propellers, fans & radiators (`kn-aero-surface`, `kn-aero-rotor`, `kn-aero-duct`) | Automatic panel/bluff surface extraction (Hoerner, Schlichting), 26-direction view-factor occlusion cache, Weissinger lifting-line strips + NASA/NACA & Viterna–Corrigan $360^\circ$ polars + Wieselsberger ground effect, BEMT + Pitt–Peters 3-state dynamic inflow + blade flapping/VRS/autorotation, affinity-law fans + viscous clutch feeding `kn-net-heat` $\varepsilon$-NTU radiators |
| **[`air-water-hydro.md`](air-water-hydro.md)** | Ocean, inland water, buoyancy, hydrodynamics, marine propulsion, flooding & wading (`kn-water-surface`, `kn-hydro`, `kn-flood`) | Deterministic 2-band JONSWAP/PM CPU–GPU shared FFT ocean, tides/currents, river Manning heightfields & terrain puddle seam, exact waterline triangle-clipping buoyancy & Froude–Krylov, implicit Lewis-form added mass + Cummins radiation memory, ITTC 1957 + Holtrop–Mennen + Savitsky planing + Wagner slamming + Kelvin wakes, Wageningen B-series/BEMT props + slipstream rudders + waterjets, Torricelli compartment flooding + free-surface capsize, wading & engine hydrolock |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (16.7 ms frame) with the
simulation stepped at 240 Hz (4 steps/frame), total game memory strictly well under 6 GB.

**Clean-room rule:** Every equation, spectrum, airfoil polar, hull correlation and tolerance comes from public
engineering textbooks, papers and international standards (ISO, ITTC, MIL-HDBK, EASA, FAA, EN, ASHRAE). Nothing is
derived from any other game, and no GPL code or tool is used or required.

---

## 1. Requirements from the rebuild plan

Every air-and-water gap audited from the first game (`PLAN.md` §17.6a) is built into the core by construction rather
than patched on later:

- **Aerodynamics:** Drag and lift from the actual drawn/built shape in every direction (including crosswind side area);
  rotors with blade flapping, H-force, gyroscopic precession and real geometric swashplates; Vortex Ring State thrust
  loss and roughness; piston-helicopter autorotation via real freewheel; airframe and rotor icing; wake turbulence and
  rotor downwash; fans and radiators coupled directly to thermal networks.
- **Water:** Deterministic FFT ocean matching the renderer; frequency-dependent added mass and radiation damping;
  spray drag; tides, currents and shallow-water squat/breaking; Kelvin wakes acting on other boats; propeller
  cavitation and ventilation; waterjet intake cavitation; progressive flooding through real openings and breaches;
  wading vehicles and real engine hydrolock; broken pieces floating or sinking by their own real density.

---

## 2. Coupling to `kn-physics` (Featherstone trees at 240 Hz)

### 2.1 Why explicit forces fail in air and water

Applying aerodynamic and hydrodynamic forces purely via `World::apply_force` diverges at $\Delta t = 1/240\text{ s}$:

| Stiff mechanism | Typical stiffness / inertia ratio | Why explicit fails | Required hook in `kn-couple-air-water` |
| --- | --- | --- | --- |
| **Hull heave/pitch added mass** | $m_A(\infty) = 1.0\text{–}2.5 \times m_{\text{hull}}$ | Explicit $-m_A \dot{v}_{prev}$ grows as $(-m_A/m)^k$ and diverges for any $m_A > m$ at any step (HYDW-03 diverged in 137 steps in the pre-validation; implicit held its period to 0.000 %) | **`AddedInertia`** (symmetric $6 \times 6$ PSD inertia added to $\mathbf{I}^A$ inside Featherstone ABA) |
| **Light floating debris / buoys** | Buoyancy is **not** stiff: heave $\omega \le \sqrt{g/T}$, so $\omega h$ = 0.013 at 1 m draft, 0.13 at 1 cm, 0.41 at 1 mm (the first figure, $\omega_n \Delta t \approx 1.8$ for a 1 kg crate, needs a 0.2 mm draft). The stiff term is **quadratic drag on a light, wide body**: $c h / m$ = 21 for a 1 kg, 0.5 m² plate at 5 m/s | Explicit drag diverges in 2 steps on that plate; held explicitly through the step, buoyancy is fine | Buoyancy explicit; **`AddedInertia` + `BodyDamping`** for the added mass and the drag tangent |
| **Control surface hinge & fast wing** | $c_h \Delta t / I_h \approx 3.7$ on $3\text{ kg}$ aileron at $60\text{ m/s}$ | Explicit hinge moment chatters/diverges | **`BodyDamping`** + **`Drive`** on `M-HINGE` joint |
| **Main rotor / marine propeller shaft** | High $\partial Q / \partial \Omega$ on light driveline shaft | Explicit torque rings engine/governor | **`Drive::Torque { torque, damping }`** (already exists in `kn-physics`!) |
| **Wave slamming / hydrolock lock-up** | Near-instant impulse ($< 4\text{ ms}$) on hull or piston | Explicit spike over-penetrates or bounces | **`ExternalRow::Unilateral`** / bounded impulse row + stress readout |
| **Compartment floodwater & ice mass** | Moving liquid CoM & mass ($0\text{–}100\,\%$ displacement) | Unaccounted momentum / static CoM error | **`World::set_body_payload`** (shared with `terrain.md` §6.3 bucket soil!) |

### 2.2 Physics-agnostic hooks (`kn-physics` stays decoupled)

`kn-physics` never depends on any air or water crate. It exposes only generic rigid-body/articulated hooks, reusing the
hooks already established ([`consistency.md`](consistency.md) §2 lists them all) by [`terrain.md` §6.2](terrain.md#62-implicit-and-constraint-based-coupling-kn-couple-terrain)
and [`tyres-tracks-rail.md` §4.2](tyres-tracks-rail.md#42-unified-coupling-interface-kn-couple-traction), plus **one**
new hook for fluid added mass:

**None of these hooks except `Drive` exists in the core yet** (pre-validation 2026-12-12). `kn-physics` has
`apply_force`, `set_joint_drive` and `Drive::Torque { torque, damping }` (implicit damping on one-axis joints, moved to
the left-hand side in `dynamics.rs`); `BodyDamping`, `set_added_inertia` and `set_body_payload` are designs only, and
must land as follows:
- **`AddedInertia`:** the link's own inertia is built as `Si::rigid(mass, 0, I)`, which cannot hold a
  direction-dependent mass. The hook adds a **general symmetric 6 × 6** into the link's spatial inertia before the
  articulated pass, and into Ω. It never touches `link.mass`, so gravity (applied as `g · link.mass`) correctly does not
  weigh the added mass; the velocity-product term `v × I v` then carries part of the Munk moment, which is right.
- **`BodyDamping`:** folds `h C_sym` into the link's spatial inertia, as drive damping is moved onto `D`: a linearly
  implicit term with no extra passes. It is **never six solver rows a body** (that would be ~1.9 µs a body-step, more
  than the hydrostatics). Only the symmetric positive part is implicit; the rest of `C` goes into `F₀`
  (`air-water-aero.md` §6.1).
- **`set_body_payload`:** changing mass at a fixed velocity creates momentum and energy. Floodwater, bucket soil and
  fuel enter at their own velocity, so the hook applies the momentum exchange `ṁ (v_in − v)` as an impulse when the
  payload changes.

1. **`Drive::Torque` / `Drive::Force`** *(existing in `kn-physics`)*: rotor mast torque, aircraft & marine propeller
   torque, waterjet impeller load, cooling fan shaft load, and control-surface aerodynamic hinge moments.
2. **`BodyDamping`** *(dropped by `tyres-tracks-rail.md`, which uses series rows instead; kept here for bodies in
   fluid)*: implicit $6 \times 6$ symmetric positive semi-definite part of the spatial damping wrench $\mathbf{F}(\mathbf{v}) = \mathbf{F}_0 - \mathbf{C}(\mathbf{v} - \mathbf{v}_0)$ solved inside
   the articulated-body pass (aero panel/wing velocity derivatives, hull viscous/planing/hydrostatic tangents, wading
   drag).
3. **`World::set_body_payload`** *(shared with `terrain`)*: updates a hull body's dynamic mass, shifted CoM and
   free-surface inertia from `kn-flood` compartment water and `kn-aero-surface` / `kn-aero-rotor` ice accretion once per 240 Hz step.
4. **`World::set_added_inertia(body, SpatialInertia6x6)`** *(new, 20-line addition to `kn-articulation`)*: adds
   $\mathbf{M}_A(\infty)$ directly into link $i$'s articulated inertia $\mathbf{I}_i^A$ during Featherstone's inward
   pass (cleared each step when dry, never contaminating `kn-structure` static dry gravity weight!). Because
   $\mathbf{M}_A(\infty)$ is symmetric PSD, $\mathbf{I}_i^A + \mathbf{M}_A(\infty)$ remains strictly SPD, preserving
   exact $O(n)$ Featherstone complexity and unconditional stability even on multi-body articulated barges, floating
   cranes, and towed hydrofoils!
5. **`ExternalRow::Unilateral`** *(shared with `terrain` & `traction`)*: hydrolock piston stop, freewheel sprag clutch
   on helicopter rotor mast, and wave-slamming impact impulse routed cleanly into `kn-structure` hull plate stresses.

**Substep splitting safety:** When `kn-physics` splits a 240 Hz step into $N \in [1, 16]$ substeps, `kn-atmo`,
`kn-aero-*`, `kn-hydro` and `kn-flood` hold their linearised $(\mathbf{F}_0, \mathbf{C}, \mathbf{M}_A(\infty))$ across
substeps (matching `kn-couple`), while compartment flooding integration, ocean IFFT, and fan/radiator equilibria run
strictly at their fixed step cadence (`60 Hz` / `240 Hz`) so substep splitting never double-counts floodwater or drift.

**Spinning rotors and propellers must not split the world's step** (pre-validation 2026-12-12; the most important
finding for this design). `kn-physics` (`world/step.rs`, `MAX_TURN = 0.05`) splits the **whole world's** step so no
joint turns more than 0.05 rad a substep: a main rotor at 55.5 rad/s forces 5 substeps; a tail rotor (267 rad/s), an
aircraft propeller (283 rad/s) or a marine propeller (209 rad/s) forces 16, the cap. It exempts only a **leaf** that
**spins on its own axis** (axis through the centre of mass, equal transverse inertias) and that **no contact, loop
joint or rope reads**. So the mast, hub and blades are **one axisymmetric, unread leaf**: its polar inertia is exact,
its transverse inertia the hub's alone (right for a teetering or articulated rotor, whose hinges carry no moment).
Blade flap, lag and teeter live in `kn-aero-rotor`'s states; the rotating swashplate ring, pitch links and blade pitch
are rotor-crate kinematics; blade strike is a swept-disc query raising a break event, not a contact; a rigid 2-blade
propeller's 2/rev gyroscopic moment is applied explicitly. The same holds for marine propellers, tail-rotor shafts and
fans (`air-water-aero.md` §4.1). Otherwise every island in the world takes 5–16 substeps (59–1,100 ms a frame for
AW3). Test: AERO-12.

---

## 3. Cross-system seams

### 3.1 Terrain seam (resolving `terrain.md` §10.2 Open Question 3)

- **Surface water ownership:**
  - `kn-terrain` owns subsurface **soil moisture** ($S_r$, frost $z_f$, snowpack) and thin rainfall **puddles**
    (`puddle_depth_mm: u8`, $0\text{–}255\text{ mm}$) on fine patches so terrain/tyres stay self-contained, **except on
    active patches** (about 50 × 50 m around active digs and the player), where `kn-water-surface`'s `runoff/` owns the
    water depth and terrain's byte is only a cache for tyres (`air-water-hydro.md` §2.4; `consistency.md` §2).
  - `kn-water-surface` owns all **open water bodies** (ocean, estuaries, lakes, rivers, storm flood surges) and merges
    terrain puddles on read-only query into one unified `WaterSample`.
- **Two-way physical interaction:**
  - **Water → Terrain (1 Hz):** Shoreline/riverbed/flooded terrain cells below `WaterSample.surface_y` saturate
    ($S_r \to 1.0$) and use buoyant soil weight $\gamma' = \gamma_{\text{sat}} - \gamma_w$, turning riverbanks and
    flooded trenches into soft mud and causing saturated clay cut walls to cave via Culmann!
  - **Terrain → Air (240 Hz read-only):** `kn-atmo` samples Macro LOD 1/2 terrain elevations upwind/downwind for
    Jackson–Hunt orographic ridge lift/speedup and lee-side wind sheltering.
  - **Air → Terrain (60 Hz):** Helicopter rotor ground wall-jet downwash triggers dry-soil dust emission flags and
    flattens soft snow; storm wind drives snow drift and rain slant angle. As built (`decisions.md` §910): `kn-couple-dust`
    keeps the dust that rotors, wheels and the wind lift; snow does not blow off the ground under a rotor yet.

### 3.2 Weather and networks seams

- **Weather (`kn-weather`, 1 Hz feed):** Supplies synoptic sea-level QNH $\Delta p_{\text{sl}}$, temperature anomaly
  $\Delta T_{\text{sl}}$, relative humidity $\text{RH}$, supercooled $\text{LWC}/\text{MVD}$ (icing), reference wind
  $\mathbf{v}_{10}$, storm gusts, rainfall/snowfall rates, and ocean sea-state $(U_{10}, \text{fetch}, \text{swell})$.
- **Thermal & fluid networks (`kn-net-heat`, `kn-net-fluid`):**
  - `kn-aero-duct` feeds fan + ram-air mass flow $\dot{m}_{\text{air}}$ and inlet temperature $T_{\text{air,in}}$ into
    `kn-net-heat`'s cross-flow $\varepsilon$-NTU radiators, condensers, intercoolers and oil coolers (`THM-01`).
  - `kn-flood` connects compartment bilge sumps directly to placed `pump_liquid` and `through_hull` elements in
    `kn-net-fluid`, so bilge pumping uses real battery current, hose losses and lift head!
  - `kn-couple-air-water` checks engine air-intake mouths against `WaterSample` and feeds water ingestion into the combustion
    engine cylinder model (hydrolock) and marine raw-water cooling pickups (`through_hull` seacock → `pump_liquid`).

### 3.3 Renderer seam (visual waves, spray, wakes and flow view)

- **Shared FFT ocean (`PLAN.md` §21.2):** Both CPU (`kn-water-surface`) and GPU (Bevy ocean compute pass) generate
  Band 0 ($256\text{ m}$) and Band 1 ($32\text{ m}$) from the exact same spectral parameters and `sim_time`, guaranteeing
  zero phase drift between floating hulls and rendered waves. The GPU adds Band 2 ripples ($6\text{ m}$), Fresnel
  refraction, subsurface scattering and breaking-crest foam without adding a single byte or flop to the CPU.
- **Wakes & spray:** `kn-hydro` publishes its compact deterministic buffers (`KelvinWakeNode` ring buffers, Savitsky
  whisker-spray jets, Wagner slam splashes, propeller cavitation bubble plumes, and rotor downwash water-depression
  rings) as read-only snapshots to Bevy's GPU particle/decal/wake passes.
- **Flow view (`PLAN.md` §14.3, §14.4a):** Pressing the flow-view key draws live, solver-driven visualisations:
  - **Airflow ribbons & streamlines** over built body panels, wings, spoilers and radiator cores coloured by local
    pressure $C_p$ and speed (showing attached flow vs stalled separation, wingtip vortices and radiator heat rejection);
  - **Rotor inflow disc & skewed downwash cone** coloured by $\lambda(r, \psi)$, highlighting retreating-blade stall
    and VRS recirculation;
  - **Submerged hull pressure & buoyancy vectors**, centre of buoyancy $B$ vs centre of gravity $G$ / metacentre $M$,
    propeller slipstream onto the rudder, and translucent **compartment floodwater levels** with arrows through open
    breaches and bilge pipes.

### 3.4 Sound seam (`PLAN.md` §22.1)

No sound is triggered by a fake animation; every acoustic source reads its exact solver state:
- **Wind & aero:** Panel dynamic pressure $q$ + occlusion + window/door open fraction drives cab wind rush; wing/cable
  Strouhal shedding drives whistle; radiator fan tip speed & viscous-clutch engagement drive fan roar.
- **Rotors & propellers:** Blade passage frequency $N_b \Omega / (2\pi)$, tip Mach number $M_{\text{tip}}$, collective
  loading, and VRS/blade-vortex interaction index drive helicopter blade-slap synthesis.
- **Water & marine:** Wave slamming impulse $p_{\text{slam}} A_t$ drives hull thuds; Savitsky spray rate drives hull
  planing hiss; propeller Burrill cavitation index $\eta_{\text{cav}}$ and waterjet $\text{NPSH}$ margin drive underwater
  cavitation crackle; Torricelli breach flow $Q$ drives rushing floodwater; shoreline breaking energy drives surf.

---

## 4. Two layers over one simulation (`PLAN.md` §24)

The underlying physics is identical for every player; only the presentation changes:

| Aspect | Default Layer (Plain Game) | Opt-In Engineering Layer (`PLAN.md` §24) |
| --- | --- | --- |
| **Builder feedback** | Plain warnings with fixes ("Boat sits heavy at the stern — shift engine forward?", "Propeller tips near speed of sound — try smaller diameter", "Low air intake will flood in deep water — add a snorkel?") | Live hydrostatic card (displacement $\Delta$, draft $T$, $GM_T$, $GM_L$, $GZ(\phi)$ curve), full polar plot ($C_L(\alpha), C_D(C_L)$), rotor hover ceiling & Figure of Merit, fan/radiator $\dot{m}_{\text{air}}$ & kW margin |
| **Part settings** | Plain presets ("Light boat prop", "2-blade helicopter rotor", "High-wing 5 m panel", "Pickup radiator fan") | Full datasheet fields: NACA section, $P/D$, $A_E/A_0$, blade twist, Pitt–Peters inflow toggle, Dryden vs von Kármán spectrum, JONSWAP $(U_{10}, F, \gamma)$, core $UA$ & fan $\psi(\phi)$ curve |
| **Diagnostics & Flow View** | Simple coloured arrows ("Air blocked by shut louvre", "Water leaking through open hatch", "Engine hydrolocked") | Point-and-read live equations (`Explain mode`): $Re$, $Fn$, $C_F$, $\sigma_{0.7}$, $\lambda_0$, $V_c/v_h$, $M_{\text{tip}}$, $\varepsilon$-NTU; live plots & CSV export; headless `kn-forge` parameter sweeps |

---

## 5. Monster scenes, budgets and memory (100× bar, `PLAN.md` §17.1a)

All six monster scenes (**AW1–AW6**) are built as headless benches in `kn-stress` and interactive views in
`--lab air-water`, measured in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 60 fps = 16.7 ms frame,
240 Hz = 4 physics steps/frame + 60 Hz ocean/flood/duct step).

### 5.1 Scene definitions

| ID | Scene | Size at 1× (aligned with §17.1a 100× bar) | What it stress-tests |
| --- | --- | --- | --- |
| **AW1** | **100 Boats in a Storm** | 100 boats (60 planing/workboats, 40 displacement trawlers; 128-tri `HydroMesh`, 4–6 compartments, 1–2 propellers, rudders, Kelvin wakes each) in a Force 8 JONSWAP storm ($U_{10} = 20\text{ m/s}, H_s \approx 5.5\text{ m}$) + 20 boats actively flooding | Parallel triangle-clipping buoyancy + Froude–Krylov, implicit `AddedInertia` + Cummins, Savitsky planing & Wagner slamming, 150 propellers + cavitation/ventilation, 100 Kelvin wake emitters, flooding |
| **AW2** | **100,000-Part Ship** (`PLAN.md` §17.1a) | 1 ocean-going cargo/work ship assembled from **100,000 welded/bolted parts** grouped into 1 hull rigid body (`512`-tri merged `HydroMesh`, `24` watertight compartments, `256` superstructure `AeroPanel`s) + `4` shafted propellers, `2` rudders, `2` bow thrusters, `4` deck cranes, bilge pumps & 250 kVA gensets; mid-run hull breach & superstructure break | Welded hull/aero proxy aggregation (`< 2 ms` re-split hitch), multi-compartment progressive flooding + free-surface stability, high-mass-ratio articulated deck cranes in roll/pitch waves |
| **AW3** | **50 Helicopters in Storm & Formation** | 50 piston/medium helicopters (100 BEMT rotors: 50 main + 50 tail, Pitt–Peters dynamic inflow, blade flapping, real swashplates, downwash emitters, fuselage panels) flying tight formation, hover IGE, VRS descent and engine-out autorotation in turbulent crosswind | Parallel BEMT + Pitt–Peters + flapping ODEs, mutual rotor downwash & ground wall-jet queries, Dryden turbulence across 50 craft, freewheel autorotation |
| **AW4** | **100 Vehicles in Crosswind, Puddles & Wading** | 100 4×4 pickups/trucks (6,400 `AeroPanel`s with 26-dir occlusion, 100 viscous fans + $\varepsilon$-NTU radiators) driving through $25\text{ m/s}$ crosswind gusts, terrain puddles and a $1.0\text{ m}$ flowing river (half with snorkels, half stock) | Road-vehicle panel aero + occlusion, crosswind gusts & building windbreak shelter, fan/radiator thermal loop, river buoyancy unloading + wading drag + hydrolock |
| **AW5** | **20 Fixed-Wing Aircraft & Wake Turbulence** | 20 light/medium aircraft (each: main wing, tailplane, fin, 5 hinged control surfaces, fuselage panels, constant-speed prop, trailing vortex wake buffer) flying circuits & low-altitude ground-effect landings in ridge wind & icing | Lifting-line strip solver, $360^\circ$ polars, control-surface hinge moments in `kn-physics`, Burnham–Hallock wake vortex encounters, Wieselsberger ground effect, icing |
| **AW6** | **Storm Coast Everything-at-Once** | 25 storm boats + 1× 100k-part ship (breached) + 10 helicopters + 5 aircraft + 25 coastal/wading trucks + full JONSWAP ocean + river + gusty ridge wind + coupled `kn-physics`, `kn-net`, `kn-terrain` | Full multi-domain core integration at 240 Hz under storm load |

### 5.2 Per-frame CPU budgets (at 1×), 1×–8× scaling and peak memory

Times are **per rendered 60 fps frame** (4 fixed 240 Hz steps + 1 fixed 60 Hz ocean/flood/duct step).

**The "Total Sim" columns below leave out the machines** (pre-validation 2026-12-12; estimates priced against the
core's measured 2.8 µs a body and 318 ns a row a step, and a pickup-class machine at 7.25 P-core ms a frame today
against a target of 1.2, `kernels-and-fleets.md`; wall times on `consistency.md` §3.1's one divisor, 4.0 P-units;
none measured in the real core):
- **AW1:** the 100 boats' engines and drivetrains cost **31–181 ms of wall time** a frame (target to today), against
  the column's 7.5 ms. The water models themselves are 0.54–3.1 ms at full detail, and **0.09–0.42 ms with LOD** (10
  boats at full detail, 90 at LOD1 with 60 Hz and 32 triangles). AW1 is a standalone harbour scene; in the shared G1
  frame (an inland town or work site) the air-and-water row is 0.60 ms (`consistency.md` §3.1, rebalanced
  2026-12-12).
- **AW2:** 512 triangles and 24 compartments with sounding tables: 0.03–0.14 ms; fits.
- **AW3:** aerodynamics 0.23–0.91 ms (the design's 1.4 ms is fine); the 50 helicopters' machines **15–91 ms**; and a
  rotor drawn as a non-axisymmetric body would multiply everything by 5–16 (§2.2).
- **The ocean FFT** takes 0.08–0.58 ms, not 0.07 ms, and runs only where the sea is in view (`air-water-hydro.md` §1.2).
- **A crane fleet** of 20 lattice cranes with per-member wind is 2.2–5.4 ms; by section solidity under 0.26 ms
  (`air-water-aero.md` §1.2).

The fleets need the machine LOD of `kernels-and-fleets.md`; the totals are recomputed from the machines' and physics
rows when those are measured. The table's air-and-water columns stand as targets.

| Scene | Air+Water Avg (1×) | Air+Water Worst (1×) | Total Sim Avg / Worst (1×) | Peak Air+Water RAM (1×) | Peak Total Process RAM (1×) | Scaling 2× (A+W) | Scaling 4× (A+W) | Scaling 8× (A+W) | Linear ratio `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **AW1 — 100 Boats in Storm** | **≤ 3.5 ms** | **≤ 5.5 ms** | ≤ 7.5 / 11.5 ms | ≤ 18 MB | ≤ 180 MB | ≤ 7.2 ms | ≤ 14.8 ms | ≤ 30.0 ms | ≤ 8.6× |
| **AW2 — 100,000-Part Ship** | **≤ 0.8 ms** | **≤ 2.5 ms** (breach/edit ≤ 16.7 ms frame) | ≤ 6.5 / 11.0 ms | ≤ 24 MB | ≤ 260 MB | ≤ 1.7 ms | ≤ 3.5 ms | ≤ 7.2 ms | ≤ 9.0× |
| **AW3 — 50 Helicopters** | **≤ 2.5 ms** | **≤ 4.0 ms** | ≤ 7.0 / 11.0 ms | ≤ 14 MB | ≤ 190 MB | ≤ 5.2 ms | ≤ 10.6 ms | ≤ 21.8 ms | ≤ 8.7× |
| **AW4 — 100 Vehicles Wind+Wade** | **≤ 1.5 ms** | **≤ 2.5 ms** | ≤ 7.5 / 11.5 ms | ≤ 16 MB | ≤ 220 MB | ≤ 3.1 ms | ≤ 6.4 ms | ≤ 13.0 ms | ≤ 8.7× |
| **AW5 — 20 Aircraft + Wakes** | **≤ 1.2 ms** | **≤ 2.2 ms** | ≤ 5.0 / 8.5 ms | ≤ 10 MB | ≤ 140 MB | ≤ 2.5 ms | ≤ 5.1 ms | ≤ 10.5 ms | ≤ 8.8× |
| **AW6 — Storm Coast All-at-Once** | **≤ 3.8 ms** | **≤ 6.0 ms** | **≤ 8.0 / 12.0 ms** (no frame > 16.7 ms) | **≤ 32 MB** | **≤ 420 MB** | ≤ 7.8 ms | ≤ 16.0 ms | ≤ 32.5 ms | ≤ 8.6× |

**Memory safety against the 16 GB machine / 6 GB cap (`PLAN.md` §3.1, `decisions.md` §17):**
- Combined resident memory of `kn-atmo` (`< 5 MB`), `kn-aero-*` (`< 12 MB`), `kn-water-surface` (`< 4 MB` incl. 512 KB
  FFT cascades + river/lake tables), `kn-hydro` (`< 12 MB`) and `kn-flood` (`< 4 MB`) stays **under 40 MB** even in
  AW6 at 1×, and **under 320 MB** at 8× — keeping full-game memory (including Bevy textures, terrain macro tiles and
  100k-part vehicles) **well under 2.5 GB** (more than 3.5 GB headroom below the 6 GB ceiling!).
- As in `decisions.md` §17, `kn-stress` enforces the 6 GB process memory guard on all `×1..×8` sweeps.

**As built (AW1, 2026-12-18, `decisions.md` §384).** `kn_stress::air_water` builds AW1 headless (`cargo run --release
-p kn-stress --example air_water aw1`): 60 workboats and 40 trawlers, each a generic 128-triangle box hull with its
bow tapered over the last seventh (a box's prismatic coefficient of 1 gives Holtrop's form factor no finite value), one
B-series screw at a fixed shaft speed, Holtrop resistance, 4 or 6 compartments and one wake; every fifth boat is
breached. Measured on a 4-thread cloud container, not the M4: 84 ms a frame of air and water at ×1 against 3.5 (worst
106 against 5.5) and 166 ms at ×2, physics 5.3 ms; the sea's Hs is 5.28 m; the hashes match on 1 and 10 threads. Most
of the cost is the hulls' surface reads, 384 a hull a step. Since 2026-12-22 (`decisions.md` §633) the workboats plane on 15° of
deadrise with two screws, every screw has its own governed diesel and a rudder in its wash, and bottom panels read their slams.
Another boat's wake lifts, pitches and rolls it (§737).

**As built (AW2, 2026-12-18, `decisions.md` §386).** The ship is a generic 120 × 12 × 20 m box with a tapered bow:
100,000 point-mass parts on two lattices (90,000 in the hull, 10,000 in a 20 × 10 × 16 m superstructure aft) welded to
their neighbours, one rigid group on one 12,000 t body; a 512-triangle shell; 24 transverse compartments; four
4.2 m B-series screws at 2.2 rev/s; two bow thrusters holding its heading; 256 superstructure panels in the storm's
20 m/s wind. At 2 s two bow compartments are holed (0.8 m each); at 3 s the weld line under the superstructure breaks
and the groups are found again by union-find. Measured on the 4-thread container: 8.3 ms a frame of air and water at
×1 against 0.8 (about 4.5 ms of it the ocean's two bands), the re-split hitch 8.6 ms against 2, physics 0.7 ms; 37 ms at
×8 (ratio 4.5); the hashes match on 1 and 10 threads. Since 2026-12-22 (`decisions.md` §632) it also has its two rudders in the inner
screws' wash, four deck cranes working 20 t containers on wire ropes, two 250 kVA sets on one bus feeding them and two bilge pumps, and a
hull whose centre of mass moves when the superstructure goes.

**As built (AW3, 2026-12-18, `decisions.md` §387).** Fifty generic helicopters, 40 m apart in rows of ten: a
1,700 kg 8 × 2 × 2 m box fuselage with its panels in the wind, a three-blade 5 m articulated main rotor at 42 rad/s
and a two-blade 0.9 m tail rotor at 210 rad/s, each on a shaft with a proportional governor, each rotor `kn-aero-rotor`
on a `RotorMount`, with the ground effect under 2R. Two in five fly at 150 m toward 20 m/s, one hovers at 5 m, one
descends at 7 m/s from 300 m and one has its engine cut at 1 s at 400 m and autorotates, all in a 15 m/s crosswind
with Dryden gusts per craft. A small autopilot holds climb rate, attitude toward the role's speed and heading; it
flies 20 s with the main rotor between 40 and 48 rad/s and the autorotating craft coming down at about 10 m/s.
Measured on the 4-thread container: the rotors and the air 3.5 ms a frame at ×1 against 2.5 (worst 7.4 against 4),
physics 6.1 ms, 28 ms at ×8 (ratio 7.9); the hashes match on 1 and 10 threads. Since then
the rotors fly in each other's wash and wall-jets (`kn_couple_air_water::Wash`), flap on hinges off the shaft (§673), and the tail
rotor is geared to the main one, so it turns on when the engine is cut (§733). Engines, a swashplate's own mass and vortex-ring
checks are the light helicopter's (`light.rs`).

**As built (AW4, 2026-12-18, `decisions.md` §389).** A hundred generic trucks in ten lanes of ten, each a 2,600 kg
5.2 × 1.3 × 1.9 m box chassis with 64 occluded panels, four spring-damper brush-tyre wheels (front pair steered), a
1.58 m³ sealed hull, a 70 mm intake at the stock height or on a snorkel (every second truck), a governed flywheel and a
fan-and-radiator loop (`kn-aero-duct`'s grille, fan and viscous clutch over an ε-NTU core). They drive at 12 m/s in a
25 m/s crosswind with Dryden gusts behind a windbreak, through two 0.15 m puddles and across a 40 m, 1 m deep river
flowing at 1 m/s, slowing to a 2.5 m/s wade. In 8 s the snorkel trucks cross at about 1.6 m/s and the stock trucks
hydrolock. Measured on the 4-thread container: air and water 173 ms a frame at ×1 against 1.5 (worst 205 against 2.5),
physics 10.5 ms, 1,612 ms at ×8 (ratio 9.3); the hashes match on 1 and 10 threads. The river stalls each
fan on its clutch and chills the core (§738). Not built yet: wheel bodies, a drivetrain and gearbox, the puddles as a
heightfield and the town's buildings as shelter.

**As built (AW5, 2026-12-18, `decisions.md` §397).** Twenty generic light singles (11 m span, 1,175 kg), each a box
fuselage of six round-edged panels carrying a 12-strip main wing, a 6-strip tailplane and a 4-strip fin on one
`AeroBody`; five control surfaces (two ailerons, the flaps, the elevator and the rudder), each a body on its own hinge
whose servo holds the autopilot's setting against the air's hinge moment, so the hinge joint carries that moment; and
a two-bladed constant-speed propeller, a spinning leaf stepped by `RotorMount`, its governor turning the blades to
hold 250 rad/s while the engine's torque follows the throttle, its momentum-theory slipstream over the tail. A long
Witch-of-Agnesi ridge (150 m high, 500 m half-width) stands across a 12 m/s wind, with Queney's linear potential flow
over it. A fifth each fly a right-hand circuit, lead straight and level with 30 s of wake behind them, trail 20 s
behind a leader with its starboard vortex under their centreline, fly a 3° approach with flaps to float 4 m up in
ground effect, and in turn soar the ridge's lift or cruise with ten minutes' rime ice in a stratus at −8 °C. Each
sheds its two tip vortices every quarter second as Burnham–Hallock segments that drift, sink and decay, and every
other aircraft within 60 m reads them on every strip through `AeroBody::load_with`'s field. The wing's ground effect
is `Wing::set_ground`: Wieselsberger's share taken off the induced velocity (on a rectangular wing that is the lifting
line at a higher aspect ratio, which its test checks against Glauert's series). All twenty fly 20 s steadily.
Measured on the 4-thread container: air 40.5 ms a frame at ×1 against 1.2 (worst 54.3 against 2.2), physics 6.2 ms,
359 ms at ×8 (ratio 8.9 against 8.8); the hashes match on 1 and 10 threads. Since 2026-12-22 (`decisions.md` §634) the
landings flare, touch down on three sprung wheels and stop on their brakes, and the air is the standard atmosphere's at each aircraft's
height. Since then the wing's downwash
reaches the tail (§641) and the wakes die as fast as the air's turbulence has it (§733). Not built: the propeller's own wake as segments.

**As built (AW6 and the lab, 2026-12-18, `decisions.md` §398).** Every scene is now crews of craft in one shared
world (`kn_stress::air_water::Scene`, `Crew`): each 240 Hz step the sea's surface once each 60 Hz frame, every crew's
air and water loads, then one physics step. AW1–AW5 are one crew each, and their hashes are the same as before the
change. AW6 lays the five crews along a storm coast in the same world under AW1's Force 8 sea and its 20 m/s wind:
25 boats, the breached ship 1.5 km west of them, 10 helicopters to the south, 25 trucks on the coast road with its
puddles and ford to the north, and 5 aircraft over the ridge beyond, the ridge's flow carrying the storm's wind.
Measured on the 4-thread container: air and water 82.5 ms a frame at ×1 against 3.8 (worst 108 against 6.0), physics
8.3 ms, re-split 9.2 ms at the breach, 604 ms at ×8 (ratio 7.3 against 8.6); the hashes match on 1 and 10 threads.
A helicopter lands on a barge in a swell on bench 2 (`decisions.md` §844), and AW3's hang on the cushion over the waves themselves
(§914). Not yet: the land and the sea as one surface in AW6 (the trucks' road and the ridge are each their own ground). `--lab air-water` (`kn-lab-air-water`) shows AW1–AW6 live with the sea's surface, the ridge and the
road drawn, and its panel times the air and water against these budgets.

---

## 6. Strict determinism rules

Every air and water computation obeys `PLAN.md` §17.4 (`decisions.md` §17):

1. **Transcendentals:** Every `sin`, `cos`, `tan`, `atan2`, `acos`, `exp`, `ln`, `log10`, `pow`, `sqrt`, `tanh` calls
   `kn_math::det` (`libm`). Never `f64::sin` or platform libm.
2. **No `HashMap` / `HashSet` iteration:** All bodies, panels, rotors, hulls, compartments, wake segments and shelter
   boxes live in flat `Vec`s indexed by dense sorted IDs (`BodyId`, `SubId`, `CompartmentId`, `EmitterId`). Spatial
   hashes emit sorted candidate lists before summing forces so floating-point summation order is invariant to thread
   count!
3. **No wall-clock time:** Ocean phases, tides, gusts, turbulence PRNG counters and wake ages advance strictly from
   integer `step_index: u64` (`t = step_index as f64 / 240.0`).
4. **Deterministic radix-2 FFT:** `kn-water-surface` implements its own small (~120-line) pure-Rust `f64` radix-2
   Cooley–Tukey 2D IFFT using precomputed `kn_math::det` twiddle tables (fixed butterfly order, zero SIMD-width
   reassociation ambiguity, zero external FFT crate drift across CPUs).
5. **Fixed 6-phase step schedule (at 240 Hz):**
   ```text
   Phase 1 [60 Hz, step%4==0]  Advance 2-band ocean IFFT, discrete gusts, Kelvin/vortex wake aging,
                               compartment Torricelli flooding, and fan/radiator duct equilibria.
   Phase 2 [240 Hz, Parallel]  Read body poses/velocities; step Dryden turbulence states by BodyId;
                               evaluate AtmoQuery & WaterQuery per aero/hydro body into pre-indexed slots.
   Phase 3 [240 Hz, Parallel]  Evaluate panels, lifting strips, BEMT rotors, triangle-clipping buoyancy,
                               Froude–Krylov, Cummins radiation, Savitsky/Wagner, marine props/rudders/waterjets;
                               emit (F_0, BodyDamping, AddedInertia, Drive, ExternalRow) in BodyId order.
   Phase 4 [240 Hz, Locked]    Apply fluid coupling hooks; step kn-net + kn-couple + kn-physics.
   Phase 5 [240 Hz, Parallel]  Update Pitt–Peters inflow, blade flapping, Cummins memory states,
                               wake/downwash emitter buffers, engine water-ingestion counters, and
                               hull slamming stress readouts.
   Phase 6 [1 Hz, step%240==0] Weather grid update, airframe/rotor ice accretion, shoreline soil saturation.
   ```
6. **Gate proof:** `just stress air-water` hashes `(body_poses, rotor_inflow_flapping, ocean_probes, flood_volumes,
   radiator_airflows)` at 1 thread and 10 threads across AW1–AW6 and asserts **exact bit equality** (`0` diff), plus
   exact save/restore round-trip bit equality and a 4-hour AW6 soak test with flat RAM and zero NaNs.

---

## 7. Master validation summary and stated-accuracy table

### 7.1 Validation suite (`45` cases: `43` CI + `2` Gate)

- **Atmosphere (`ATMO-01`–`ATMO-07`, 7 CI):** Defined in [`air-water-atmosphere.md` §7.1](air-water-atmosphere.md#71-validation-cases-atmo-01-to-atmo-07).
- **Aerodynamics (`AERO-01`–`AERO-14` with `AERO-04b` and `AERO-04c`, 15 CI + 1 Gate):** Defined in [`air-water-aero.md` §7.1](air-water-aero.md#71-validation-cases-aero-01-to-aero-14).
- **Water & Hydrodynamics (`HYDW-01`–`HYDW-12` with `HYDW-08b` and `HYDW-08c`, and run-off `RO-1`–`RO-8`, 21 CI + 1 Gate):** Defined in [`air-water-hydro.md` §9.1](air-water-hydro.md#91-validation-cases-hydw-01-to-hydw-12-and-ro-1-to-ro-8).

**Permissive offline reference tools (never shipped, zero GPL):**
- **SciPy / NumPy** (BSD-3-Clause) for analytical verification of ISO 2533, MIL-F-8785C Dryden PSDs, BEMT, Savitsky,
  Wageningen B-series and Cummins state-space fits.
- **Published NASA/NACA wind-tunnel tables** (public domain: Abbott & von Doenhoff 1959, Ladson 1988) and optional
  permissive Python/Rust vortex-lattice scripts (MIT/BSD) — **GPL tools such as XFOIL or OpenFOAM are strictly
  excluded**.

### 7.2 Stated-accuracy table (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does **not** capture | Stated accuracy (within regime) | Validated by |
| --- | --- | --- | --- | --- |
| **Atmosphere & wind** (`kn-atmo`) | ISO 2533 ISA (0–32 km), weather QNH/temp offsets, moist density, dew point, Sutherland viscosity, log ABL, Jackson–Hunt ridge speedup, building shelter, MIL-HDBK-1797 Dryden/von Kármán turbulence, rotor downwash, Burnham–Hallock wake vortices | 3D turbulent eddy CFD behind complex streetscapes, thermal convective thermals/microbursts above 2-way weather coupling, stratospheric ozone chemistry | ISA $p, T, \rho$: **±0.05 %**; moist $\rho$: **±0.2 %**; Dryden variance: **±8 %**; ridge/ABL: **±10 %** (flat/smooth hills) | `ATMO-01`–`ATMO-06` |
| **Built-shape aerodynamics** (`kn-aero-surface`) | Per-panel pressure drag, Hoerner bluff bodies & cylinder drag crisis, Schlichting skin friction, 26-dir inter-part occlusion, crosswind side force, underbody ground effect | Full 3D Navier–Stokes vortex shedding, transonic/supersonic shocks ($M > 0.85$), aeroelastic panel flutter | Bluff & car-class $C_D$: **±10–15 %** vs wind-tunnel ranges; internal shielding: **< 1 %** leak | `AERO-02`, `AERO-03` |
| **Wings, control surfaces & rotors** (`kn-aero-surface`, `kn-aero-rotor`) | Weissinger lifting-line strips, NASA/NACA + $360^\circ$ post-stall polars, hinge moments, tail downwash, ground effect, BEMT + Pitt–Peters 3-state inflow, flapping, precession, VRS, autorotation, icing | 3D unsteady dynamic stall hysteresis (Beddoes–Leishman), blade torsional aeroelasticity, rotor–fuselage CFD interference | Linear wing lift & induced drag: **±2–3 %**; rotor hover power & FM: **±5 %**; VRS & autorotation: **±10 %** vs flight-test bands | `AERO-01`, `AERO-04`–`AERO-08`, `AERO-10` |
| **Fans & radiator airflow** (`kn-aero-duct`, `kn-net-heat`) | Affinity-law fan curves, viscous clutch slip, ram-air + duct/shutter/fouling resistance, stacked-core $\varepsilon$-NTU cross-flow heat transfer | 3D engine-bay recirculation plumes, boiling two-phase nucleate burnout | Fan flow & torque: **±3 %**; radiator $\dot{Q}$ (`THM-01`): **±1–2 %** | `AERO-09`, `THM-01` |
| **Ocean, buoyancy & hull hydrodynamics** (`kn-water-surface`, `kn-hydro`) | JONSWAP/PM directional FFT ocean, tides/currents, river Manning flow, exact clipped-mesh buoyancy & $GM$, Froude–Krylov, implicit Lewis-form added mass + Cummins memory, ITTC 1957 + Holtrop–Mennen + squat, Savitsky planing, Wagner slamming, Kelvin wakes | 3D free-surface CFD breaking curls, non-linear green-water deck sloshing CFD, full boundary-element diffraction panels | Hydrostatic draft & $GM$: **±0.2 %**; ITTC $R_F$: **±0.5 %**; displacement/planing resistance: **±10–15 %**; heave period: **±5 %** | `HYDW-01`–`HYDW-06`, `HYDW-09` |
| **Marine propulsion, flooding & wading** (`kn-hydro`, `kn-flood`) | 4-quadrant Wageningen B-series/BEMT props, Burrill cavitation, ventilation, slipstream rudders, waterjets & NPSH cavitation, Torricelli compartment flooding, trapped air, free-surface capsize, wading & hydrolock | 3D propeller sheet/tip-vortex cavitation erosion dynamics, complex multi-room 3D CFD sloshing waves | Open-water $K_T, K_Q$: **±1 %**; waterjet thrust: **±3 %**; initial flood rate: **±3 %** | `HYDW-07`, `HYDW-08`, `HYDW-10` |

---

## 8. Crate boundaries, `--lab air-water` and phased implementation plan

### 8.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following `PLAN.md` §19.2 and `decisions.md` §9 (deep crates, feature folders, ≤ 800 lines/file, no Bevy outside
`game`/`app`), air and water form a clean Layer-2 group `airwater` (named so that it is not confused with `kn-net-fluid`) completely decoupled from `physics` and `networks`,
meeting them only in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt
group airwater uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP      RANK
kn-atmo                airwater   10
kn-water-surface       airwater   10
kn-aero-surface        airwater   11
kn-aero-rotor          airwater   11
kn-aero-duct           airwater   11
kn-hydro               airwater   11
kn-flood               airwater   11
kn-couple-air-water    couple     21
kn-lab-air-water       game       32
```

*Layering & incremental-build advantages:*
- `kn-atmo` and `kn-water-surface` (rank 10) depend **only** on `foundation` (`kn-units`, `kn-math`, `kn-geom`) — zero
  dependency on `kn-physics`, `kn-net`, or `kn-terrain`!
- All five domain solvers (`kn-aero-surface`, `kn-aero-rotor`, `kn-aero-duct`, `kn-hydro`, `kn-flood`) share rank 11
  and cannot depend on one another — editing rotor BEMT never rebuilds buoyancy, flooding, or ocean FFT!
- `kn-couple-air-water` (rank 21, above `kn-couple`) is the sole crate joining `airwater` to `kn-physics`, `kn-net-heat`, `kn-net-fluid`, and
  `kn-terrain-contact`.

| Crate | Responsibility | Feature folders (≤ 800 lines/file) |
| --- | --- | --- |
| `kn-atmo` | ISO 2533 ISA, moist air, icing LWC, ABL/Jackson–Hunt wind, building shelter, Dryden/von Kármán filters, downwash & wake vortices. | `isa/`, `moist/`, `wind/`, `turb/`, `wake/` |
| `kn-water-surface` | Deterministic radix-2 2D IFFT, JONSWAP/PM spectra, tides/currents, river Manning/lakes, shallow shoaling, Kelvin wake emitters, `WaterSample`. | `fft/`, `spectrum/`, `inland/`, `wake/`, `query/` |
| `kn-aero-surface` | Surface panel/bluff compiler, Hoerner/Schlichting drag, 26-dir occlusion rasteriser, Weissinger strips, NASA/Viterna polars, control hinges, ground effect, icing. | `compile/`, `panel/`, `occlusion/`, `wing/`, `polar/`, `ice/` |
| `kn-aero-rotor` | BEMT kernel, Prandtl tip/root loss, Pitt–Peters 3-state inflow, flapping ODE, swashplate kinematics, VRS, autorotation, aircraft propellers. | `bemt/`, `inflow/`, `flap/`, `swashplate/`, `vrs/`, `prop/` |
| `kn-aero-duct` | Axial/centrifugal fan affinity curves, viscous fan clutch, grille/shutter/core system resistance, ram air, radiator thermal handoff. | `fan/`, `clutch/`, `circuit/`, `radiator/` |
| `kn-hydro` | `HydroMesh` compiler, waterline triangle clipping & Froude–Krylov, Lewis-form added mass + Cummins memory, ITTC 1957 / Holtrop–Mennen / squat, Savitsky planing, Wagner slamming, marine props, slipstream rudders, waterjets, thrusters. | `mesh/`, `buoyancy/`, `added_mass/`, `drag/`, `planing/`, `slam/`, `prop/`, `rudder/`, `waterjet/` |
| `kn-flood` | Watertight compartment extraction, real opening & breach areas, Torricelli submerged/weir flow, trapped air, free-surface slosh & payload builder, bilge interface, wading hydrolock check. | `compartment/`, `orifice/`, `freesurface/`, `wading/` |
| `kn-couple-air-water` | 6-phase deterministic step, `AddedInertia` + `BodyDamping` + `Drive` + `set_body_payload` assembly, `kn-net-heat`/`kn-net-fluid` sync, terrain puddle/saturation seam. | `step/`, `physics_hooks/`, `net_hooks/`, `terrain_seam/` |
| `kn-lab-air-water` | Bevy `--lab air-water` interactive benches, GPU-matched FFT ocean preview, airflow/inflow/hydrostatic flow-view overlays, live F3 budget panel. | `benches/`, `ocean_gpu/`, `overlay/`, `hud/`, `sim/` |

### 8.2 `--lab air-water` for the agent player

`kinetic --lab air-water` boots into six interactive benches (`1`–`6`, `[`/`]` scale, `R` reset, `V` cycles flow-view
overlays, `W` cycles calm / Force 5 / Force 8 storm, `F3` budget panel, hover point-and-read):
1. **Bench 1 — Wind Tunnel & Built-Shape Aero:** Cube, cylinder (drag crisis), pickup body (bonnet closed vs open
   occlusion), NACA 0012 wing with hinged flap & ground-effect floor, and live fan + radiator cooling bench.
2. **Bench 2 — Helicopter Rotor Stand & Flight:** 2-blade teetering rotor with visible swashplate, pitch links,
   flapping blades, Pitt–Peters inflow disc, IGE hover, VRS descent warning, and engine-cut autorotation lane.
3. **Bench 3 — Towing Tank & Seakeeping Basin:** Box barge ($GM$ tilt test), displacement trawler (ITTC 1957 + hull
   speed), deep-V planing boat (Savitsky trim + Wagner slamming + spray), and Kelvin wake interaction between two boats.
4. **Bench 4 — Marine Propulsion & Damage Control:** Wageningen propeller (cavitation & ventilation toggles), rudder in
   prop wash, waterjet (reverse bucket), and twin barges taking a $10\text{ cm}$ hull breach (undivided capsizing vs
   bulkhead + electric bilge pump surviving).
5. **Bench 5 — River Fording & Hydrolock:** Two 4×4 pickups (stock low intake vs raised snorkel) crossing a $1.2\text{ m}$
   flowing river with visible buoyancy load drop and hydrolock stop.
6. **Bench 6 — Monster Stress Preview (AW1–AW6):** Live toggle across 100 storm boats, 100k-part ship, 50 helicopters,
   100 wind/wading vehicles, 20 aircraft, and Storm Coast All-at-Once at `1×..8×` with F3 budgets and 1-vs-10-thread
   determinism indicator.

*As built (plan 1.24, `decisions.md` §506):* all six benches stand, each with stations (`Tab`) and one act (`Enter`):
the tunnel's cube, pole, pickup, wing and radiator; the light helicopter's hover, vortex-ring descent and engine-out
lanes; the tilt test, a Wigley hull on the tow line, the planing boat and the passing boat's wake; the screw with its
rudder, the waterjet with its bucket and the twin barges; the ford; and AW1–AW6. The flow-view overlays, the sea-state
key, point-and-read, spray and the lab's own determinism check wait.

### 8.3 Phased implementation plan (inside Phase 1f)

Each sub-step lands with its CI validation cases green and zero open bugs before the next begins (`PLAN.md` R19):

| Step | Crates & hooks | Exit criteria |
| --- | --- | --- |
| **1f.1 — Core foundations & physics hook** | `kn-atmo`, `kn-water-surface`, `World::set_added_inertia` in `kn-articulation`/`kn-physics` | `ATMO-01..06` and `HYDW-02` green; 2-band radix-2 IFFT deterministic 1 vs 10 threads `< 0.08 ms`; `AddedInertia` passes heavy-added-mass stability test |
| **1f.2 — Built-shape aero, wings & ducts** | `kn-aero-surface`, `kn-aero-duct`, `kn-couple-air-water` (aero + heat) | `AERO-01..03`, `AERO-09..10` green; 26-dir occlusion `< 1%` leak; `THM-01` coupled fan+radiator exact |
| **1f.3 — Rotors & propellers** | `kn-aero-rotor` + swashplate/freewheel hooks | `AERO-04..08` green; piston helicopter hovers IGE/OGE, enters/recovers VRS, and completes engine-out autorotation |
| **1f.4 — Hydrodynamics, propulsion & flooding** | `kn-hydro`, `kn-flood`, `kn-couple-air-water` (hydro + fluid net + wading) | `HYDW-01`, `HYDW-03..10` green; barge $GM$, Savitsky trim, Wagner slam, Wageningen cavitation, compartment capsize & river hydrolock verified |
| **1f.5 — Lab, monster scenes & stress gate** | `kn-lab-air-water`, `kn-stress` scenes AW1–AW6 | AW1–AW6 meet 1× budgets and linear 8× scaling under 6 GB RAM; 1-vs-10-thread hashes identical; 4-hour AW6 soak clean; agent player passes all 6 lab benches |

---

## 9. Technical risks and open questions

### 9.1 Technical risks

1. **CPU–GPU ocean FFT phase or indexing mismatch:** A transposed axis, swapped sign in $\omega t$, or different
   conjugate-symmetry convention between Rust `kn-water-surface` and WGSL compute shaders would make boats bob out of
   phase with rendered waves. *Mitigation:* Share one spectral test vector (`test_ocean_parity`) that reads back a GPU
   frame in `--lab air-water` and asserts `max |η_CPU - η_GPU| < 1e-3 m` across all 4,096 Band-0/Band-1 texels. *Built
   (`decisions.md` §507): 10 µm at most; `G` in the lab runs it on the scene's own sea.*
2. **Stiff added-mass + contact coupling (grounded ship in waves):** When a hull carries large `AddedInertia` while
   simultaneously grounding on rocky seabed contacts in `kn-physics`, contact rows must read the combined articulated
   inertia $\mathbf{I}^A + \mathbf{M}_A(\infty)$ consistently so seabed impacts do not inject energy. *Mitigation:*
   Apply `AddedInertia` uniformly inside `kn-articulation`'s `Tree` inertia before both free motion and row responses,
   and fuzz-test grounded hulls in steep waves in `kn-stress`.
3. **26-direction occlusion rebuild hitch on 100,000-part ships:** Editing or breaking a superstructure panel on AW2
   must not stall the 16.7 ms frame. *Mitigation:* Occlusion rasterises only the decimated `≤ 512` `AeroPanel`s of the
   affected rigid group (`~0.8 ms` on a worker thread, applied on the next frame — same off-frame pattern used for
   Scene I re-splits in `decisions.md` §17!).
4. **Helicopter autorotation & VRS tunability across built craft:** Arbitrary player-built helicopters can have wildly
   different rotor inertias and disc loadings. *Mitigation:* All scaling is strictly non-dimensional ($V_c / v_h$,
   Lock number $\gamma$, solidity $\sigma$), so light piston and medium turbine helicopters both emerge naturally from
   their real geometry and blade mass.

### 9.2 Open questions (technical; decided 2026-12-11)

All six are engineering choices rather than owner decisions, and all six are taken as recommended: (1) the generic
added-inertia hook goes into the physics core; (2) terrain keeps soil moisture and thin puddles, the water-surface crate
owns open water and merges puddles on query (this also settles `terrain.md` §10.2 Q3), and since 2026-12-12 its
`runoff/` owns the water depth on active patches, where terrain's puddle is a cache (`consistency.md` §2); (3) rotor blades flap and lag in
the rotor crate's implicit solve and are drawn at their solved angles, with the mast, swashplate and skids as physics
bodies (still no implied motion: every drawn angle is a solver value); (4) the ocean's sim FFT runs at 60 Hz with
Hermite interpolation to 240 Hz; (5) a ready-built boat's bilge assist is a placed float switch wired to a placed pump,
never water removed by magic; (6) Dryden is the default turbulence, von Kármán the engineering-view option. The
original questions follow for the record.

**Revised by the pre-validation (2026-12-12):**
- **(3):** the mast, hub and blades are one axisymmetric, unread leaf; the **rotating** swashplate ring and pitch links
  are rotor-crate kinematics, not bodies (they would make the mast a non-leaf), and blade strike is a swept-disc query
  (§2.2). The **non-rotating** swashplate ring stays the physics body the controls move, and pitch-link loads return to
  it as forces. The skids stay bodies.
- **(4):** 60 Hz stands, but the cost is 14 transforms at 40–160 µs each in deterministic scalar f64, 0.06–0.45 ms
  wall spread across cores, not 0.07 ms (`air-water-hydro.md` §1.2).
- **(6):** a **frozen, advected von Kármán turbulence field** replaces per-body Dryden as the default
  (`air-water-atmosphere.md` §4); Dryden stays an engineering option.


1. **`World::set_added_inertia` in `kn-articulation` / `kn-physics`:** Confirm adding a generic, water-agnostic
   per-link `SpatialInertia6x6` added-inertia hook inside Featherstone's articulated-body pass (alongside `BodyDamping`,
   `ExternalRow`, and `set_body_payload` from `terrain.md` §10.2). Without it, hulls with $m_A > m_{\text{hull}}$ cannot
   be integrated stably at 240 Hz. *(Recommended: Yes.)*
2. **Surface-water ownership split (`terrain.md` §10.2 Q3):** Confirm our proposed split: `kn-terrain` keeps soil
   moisture + thin rain puddles (`0–255 mm` in fine patches) for tyres/mud, while `kn-water-surface` owns all open water
   bodies (ocean, rivers, lakes, flood surges) and merges terrain puddles on query into one `WaterSample`.
   *(Recommended: Yes — zero circular dependency between `terrain` and `airwater`.)*
3. **Helicopter blade bodies vs internal flapping ODE:** For a 2–4 blade helicopter rotor, should each blade's flap/
   lead-lag hinge be integrated inside `kn-aero-rotor`'s implicit flapping ODE (and drawn visually at its exact solved
   $(\psi_b, \beta_b, \theta_b)$ — costing `~1.4 ms` for 50 helicopters), or modelled as full rigid links in
   `kn-physics` (which increases tree stiffness and costs ~4–6× more on 50 helicopters)? Note: the rotor **mast** and
   **swashplate** remain real `kn-physics` bodies either way, and a blade strike still breaks individual blades.
   *(Recommended: Implicit ODE inside `kn-aero-rotor` for blades + real `kn-physics` mast/swashplate/skids.)* *(Revised
   2026-12-12, above: the rotating swashplate parts are kinematics, and the spinning assembly is one axisymmetric leaf.)*
4. **Ocean FFT cadence (`60 Hz` + Hermite interpolation vs `240 Hz`):** Running the two $64 \times 64$ CPU IFFTs at
   `60 Hz` with exact $(\eta, \dot{\eta}, \ddot{\eta})$ Hermite interpolation at `240 Hz` costs `0.07 ms/frame` with
   $< 0.1\text{ mm}$ error on $\ge 1\text{ m}$ wavelengths (vs `0.28 ms/frame` at `240 Hz`). Confirm `60 Hz` FFT +
   `240 Hz` Hermite interpolation. *(Recommended: Yes.)*
5. **Hull breach flooding in sandbox vs career:** When a player hits a rock or slams a wave hard enough to crack a hull
   plate, flooding begins automatically from the real hole size. Should the default plain-game layer also offer a
   non-physics "auto-bilge assist" toggle (like hover-hold in `PLAN.md` §12.3, modelled as an installed automatic float
   switch on the bilge pump rather than magic water deletion)? *(Recommended: Yes — automatic float switch as a real
   default part on ready-built boats, never magic water removal.)*
6. **Turbulence spectrum default:** Confirm **Dryden** (exact rational transfer functions, lowest CPU cost, zero
   approximation error) as the default continuous turbulence model, with **von Kármán** (higher-order rational fit)
   available as an opt-in switch in the engineering view. *(Recommended: Yes.)*

---

## 10. References

Domain-specific references are listed in [`air-water-atmosphere.md` §8](air-water-atmosphere.md#8-references),
[`air-water-aero.md` §8](air-water-aero.md#8-references), and [`air-water-hydro.md` §10](air-water-hydro.md#10-references).
Cross-cutting solver and architecture references:

- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer. ISBN `978-0-387-74314-1`.
- Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. Wiley. ISBN `978-1-119-99149-6`.
- Leishman, J. G. (2006). *Principles of Helicopter Aerodynamics* (2nd ed.). Cambridge University Press. ISBN `978-0-521-85860-1`.
- Newman, J. N. (1977). *Marine Hydrodynamics*. MIT Press. ISBN `978-0-262-14026-3`.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, corrections 1, 2, 5, 20 and 21). Costs are
that report's estimates priced against Spike R's and `kernels-and-fleets.md`'s measured core costs; none is measured in
the real core.
- §2.1: buoyancy is not stiff; the stiff terms are added mass above the body's own mass and the quadratic drag of
  light, wide bodies (correction 1).
- §2.2: the hooks are not in the core yet; `AddedInertia` as a general 6 × 6 link inertia that leaves `link.mass`
  alone; `BodyDamping` folded into the articulated inertia, never solver rows; `set_body_payload` with the momentum
  exchange (corrections 2, 20; their entries in `consistency.md` §2 are outside this scope).
- §2.2, §9.2: the spinning rotor or propeller as one axisymmetric, unread leaf, or the world splits into 5–16 substeps
  (correction 5).
- §5.2: the "Total Sim" columns leave out the boats' and helicopters' machines (24–142 ms and 12–71 ms); the water and
  air models fit with LOD (correction 21).
- §9.2: Q3, Q4 and Q6 revised (rotor leaf, FFT cost, turbulence field).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): §5.2's wall
figures restated on the one divisor, 4.0 P-units (C2), and AW1 placed outside the G1 frame, whose air-and-water row is
now 0.60 ms; the run-off owner on active patches stated in §3.1 and §9.2 (C13); §7.1's counts and links include ATMO-07,
AERO-04b/c and 11–14, HYDW-08b/c, 11, 12 and RO-1–8 (S3); the scene header names the 4.0 P-units (S10); Dryden PSDs
cited to MIL-F-8785C (`verified-reference-data-B.md` row 29).
