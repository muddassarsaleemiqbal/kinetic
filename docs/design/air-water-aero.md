# Aerodynamics of built shapes, wings, rotors and fans design

Domain specification for Kinetic's aerodynamics core (`kn-aero-surface`, `kn-aero-rotor`, `kn-aero-duct`; Phase 1f;
master hub in [`air-water.md`](air-water.md), plan sections 16.2, 17.6, 17.6a, 17.7, 24 and `docs/catalogue/aero.md`,
`docs/catalogue/thermal.md`).

**Clean-room rule:** Every aerodynamic law, airfoil polar, blade-element inflow model and fan/radiator correlation below
comes from published aerospace, fluid-mechanics and heat-transfer textbooks and standards. Nothing is derived from any
other game, and no GPL code or tool (such as XFOIL) is used or required.

---

## 1. Aerodynamics of arbitrary built shapes (no typed-in $C_D$)

Plan §16.2 and §17.6a require that a sports car's downforce, a pickup's drag, a crane load's crosswind sway and a
fuselage's weathercock stability emerge **directly from the actual generated surfaces** in every flow direction, with no
per-vehicle drag coefficient typed in.

### 1.1 Automatic surface extraction and grouping

When a vehicle or rigid welded group is assembled (or re-split after an edit or break, `decisions.md` §17), an offline/
load-time compiler (`AeroCompiler`) extracts a compact array of `AeroPanel`s directly from the parts' parametric meshes
and body-designer lofted shells (`PLAN.md` §16):

- **Body-designer lofted shells & sheet plates:** Decimated deterministically into `16–128` oriented flat quads/triangles
  per vehicle hull/body (`area`, `centroid`, outward `normal`, `roughness`, `part_id`, `occlusion_mask`).
- **Structural beams, cylinders, wheels & slung loads:** Replaced by analytic bluff-body primitives (`AeroBluff`:
  cuboid, cylinder, capsule, sphere, truss lattice with solidity ratio $\phi_s$) carrying exact projected dimensions.
- **Lattice booms and masts by the code method** (pre-validation 2026-12-12): a lattice boom is compiled into **sections
  with solidity and shielding factors** (ISO 4302:2016; EN 13001-2:2014), about 10 sections × 3 faces with at most 12
  wind stations, not one bluff primitive per member. Each section still applies its load as a distributed load on its
  members for the structure's stresses. Estimated cost: per-member wind queries on a 60 m boom of 440 members are
  110–260 µs a step (0.09–0.21 ms of wall time **per crane**); the section form is 4–10 µs, about 20× cheaper.
  **As built** (`decisions.md` §642): `kn_aero_surface::Lattice` is a section by ISO 4302's coefficients and shielding
  table, and `kn_couple_air_water::LatticeBoom` cuts a boom of welded members into such sections and shares each one's
  load over its members, windward and leeward.
- **Wings, tails, spoilers & hydrofoils:** Excluded from bluff-panel drag and compiled into dedicated `LiftingSurface`
  strip assemblies (§2) so they are never double-counted.

### 1.2 Per-panel pressure drag, skin friction and bluff-body separation

For each exposed `AeroPanel` of area $A_i$, outward unit normal $\hat{\mathbf{n}}_i$ and local relative air velocity
$\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{air}}(\mathbf{x}_i) - (\mathbf{v}_{\text{body}} + \boldsymbol{\omega}_{\text{body}} \times \mathbf{r}_i)$
($V = |\mathbf{v}_{\text{rel}}|$, unit flow direction $\hat{\mathbf{u}} = \mathbf{v}_{\text{rel}} / V$, dynamic pressure
$q = \frac{1}{2} \rho V^2$, incidence cosine $c_n = -\hat{\mathbf{u}} \cdot \hat{\mathbf{n}}_i$):

1. **Windward pressure & oblique deflection ($c_n > 0$):**
   A flat surface at oblique incidence experiences normal pressure proportional to $\sin^2\theta = c_n^2$ blended with
   linear small-angle deflection (Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3, §15):
   ```text
   F_p,wind = q · A_eff · (C_p,stag · c_n^2 + C_p,lin · c_n (1 - c_n)) · (-n_hat)
   ```
   where $C_{p,\text{stag}} = 1.00$ for sharp-edged bluff faces and scales down with local leading-edge curvature/bevel
   radius $r_e / D$ per Hoerner ch. 3 Fig. 21 (a sharp cube has $C_D \approx 1.05$; rounding edges to $r_e/D = 0.10$
   drops $C_D$ to $\approx 0.55$ — rewarding streamlined body-designer curves!).
2. **Leeward base suction ($c_n < 0$, separated wake):**
   Rear-facing surfaces sit in the separated wake at base pressure coefficient $C_{p,\text{base}} < 0$:
   ```text
   F_p,lee  = q · A_eff · C_p,base(AR_body, taper) · |c_n|^1.5 · (-n_hat)
   ```
   where $C_{p,\text{base}} \approx -0.25\text{ to }-0.42$ for square bluff backs (trucks, vans, cube loads: Hoerner ch. 3,
   §19, giving total cube $C_D \approx 1.05$ and bluff box-truck $C_D \approx 0.70\text{–}0.85$), shrinking toward
   $-0.08$ on gently tapered fastbacks and tear-drop fuselages (local surface taper angle $< 14^\circ$ stays attached;
   $> 18^\circ$ separates smoothly, capturing the real Kammback / fastback drag difference of Ahmed bodies, Ahmed et al.
   1984!).
3. **Tangential skin friction (Schlichting 2017, ch. 21):**
   Tangential velocity $\mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_i)\hat{\mathbf{n}}_i$
   with body Reynolds number $Re_L = \rho V L_{\text{char}} / \mu$:
   ```text
   C_f,lam  = 1.328 / sqrt(Re_L)                       (Re_L < 5e5)
   C_f,turb = 0.455 / (log10(Re_L))^2.58               (Prandtl–Schlichting turbulent flat plate)
   F_skin   = q · A_eff · C_f(Re_L, roughness) · (v_t / |v_t|)
   ```
4. **Bluff-body crossflow (`AeroBluff` for cylinders, cables, crane booms, slung loads):**
   Cylinders (poles, crane truss chords, struts, suspension rods) evaluate normal/axial decomposition (Hoerner ch. 3,
   §11): $C_{Dn}(Re_D)$ captures the **drag crisis** ($C_{Dn} \approx 1.17$ subcritical $Re_D < 2 \times 10^5$, dropping
   smoothly to $0.35$ supercritical past $Re_D = 4 \times 10^5$, plus rough-cylinder shift), so slung pipes and lattice
   booms experience realistic crosswind loads (plan §17.6a).
5. **Automotive underbody ground effect:**
   Flat underbody panels within $z_{\text{agl}} < 0.40\text{ m}$ of a road evaluate a 1D Venturi diffuser pressure drop
   from local ride-height expansion ratio $A_{\text{exit}} / A_{\text{throat}}$ (Katz, *Race Car Aerodynamics*, 1995,
   ch. 5), yielding real front-splitter/rear-diffuser downforce that changes with pitch and suspension travel.

**As built (decision §264, plan 1.21).** Windward `q A C_wind c_n²` with the face-averaged `C_wind = 0.80` falling to
0.30 at `r/D = 0.10` (no linear deflection term); base `q A C_base |c_n|^1.5` with `C_base` −0.37, −0.25, −0.20 at
`L/D` 0, 1 and 3 and past, length corner to corner and width from the windward area the air reaches; these are fits to
Hoerner's plate, cube and box-truck values. A porous panel is loaded on its solid fraction. **Items 2 and 5 as built
(decision §671):** a tail the flow follows, fitted to Ahmed's body, and a floor over the road as a thin channel open at its
sides, not a closed Venturi, which gives ten times the measured downforce.

---

## 2. Wings, tails, hydrofoils and control surfaces

### 2.1 Lifting-line strip theory (`LiftingSurface`)

Every `wing` panel (aircraft wings, horizontal/vertical stabilisers, canards, car spoilers, and hydrofoils in water via
the same component with $\rho = \rho_w$) is discretised spanwise into $N_s \in [6, 16]$ strips (cosine-clustered near
tips for accurate loading and tip-stall capture). Each strip $j$ stores chord $c_j$, width $\Delta b_j$, twist
$\theta_j$, quarter-chord point $\mathbf{x}_{c/4,j}$, airfoil ID, and optional hinged `control_surface` flap/aileron
fraction $c_f / c_j$ and deflection $\delta_j$ (read directly from its real `M-HINGE` joint angle in `kn-physics`!).

At each 240 Hz step, we compute effective strip angle of attack $\alpha_{\text{eff},j}$ via a fast **Prandtl /
Weissinger finite-span induced-angle correction** (Katz & Plotkin, *Low-Speed Aerodynamics*, 2nd ed., 2001, ch. 8;
Phillips & Snyder 2000):

- Precompute the dimensionless $N_s \times N_s$ geometric downwash influence matrix $\mathbf{W}$ once per wing
  configuration (tiny: $12 \times 12 = 144$ floats = $1.15\text{ KB}$!).
- Each step: two iterations of the nonlinear lifting-line equation (warm-started from last step's circulation $\Gamma_j$,
  guaranteed deterministic) solve:
  ```text
  α_eff,j = α_geom,j - α_i,j(Γ)
  Γ_j     = ½ · V_j · c_j · C_l(α_eff,j, Re_j, M_j, δ_j, ice_j)
  ```
  **Solved directly, not iterated** (pre-validation 2026-12-12). The first version's two warm-started Gauss–Seidel/Jacobi
  iterations do not work: for AR 7.5 with cosine panels, Jacobi's iteration matrix has spectral radius 2.1, 8.2 and
  14.5 at N = 6, 12 and 16 (it diverges; a small tip panel's self-induced downwash dominates), and Gauss–Seidel, though
  convergent (0.09–0.34), leaves 4–16 % of a 2° gust's change unsolved after two sweeps. Instead, factorise
  `I + (c a / 2) W` once per wing configuration (a 12 × 12 LU, about 1 µs) and solve it each step; in stall, take Newton
  steps on the same matrix with the local lift slopes. This stays bounded through asymmetric stall and autorotational
  spin (AERO-13).
- **Strip forces & moments (at quarter-chord $\mathbf{x}_{c/4,j}$):**
  - Lift perpendicular to local effective flow: $L_j = q_j c_j \Delta b_j C_l$.
  - Induced drag from local downwash rotation $\alpha_{i,j}$ (automatically yielding $C_{Di} = C_L^2 / (\pi e AR)$ and
    adverse yaw during aileron rolls!).
  - Profile drag: $D_{0,j} = q_j c_j \Delta b_j C_d(\alpha_{\text{eff},j}, Re_j, M_j, \delta_j, \text{ice}_j)$.
  - Pitching moment: $M_{c/4,j} = q_j c_j^2 \Delta b_j C_m(\alpha_{\text{eff},j}, \delta_j)$.

**As built (decision §262, plan 1.21).** Prandtl's lifting line in Phillips & Snyder's general nonlinear form (the
induced velocity read on the quarter-chord line, at each cosine strip's mid-angle), solved by Newton on the exact
Jacobian each step; AERO-01's reference values are Prandtl's (Weissinger's three-quarter-chord method gives 6 % less
lift on that wing).

### 2.2 Airfoil polars: pre-stall published data + $360^\circ$ post-stall

- **Published linear & stall region ($|\alpha| \le 22^\circ$):** Tabulated from published NASA / NACA wind-tunnel data
  (Abbott & von Doenhoff, *Theory of Wing Sections*, 1959; Jacobs & Sherman 1937 NACA TR-586; Ladson 1988 NASA TM-4074)
  across three Reynolds brackets ($Re = 3\times 10^5, 1\times 10^6, 6\times 10^6$) for standard catalogue sections
  (`NACA 0009`, `0012`, `0015`, `2412`, `2415`, `4412`, `4415`, `23012`, `64-212`, flat plate).
  - **No GPL tools:** Offline table checks use published NASA/NACA tabulated data and permissive Python/Rust panel
    code — never GPL XFOIL.
- **Post-stall ($22^\circ < |\alpha| \le 180^\circ$):** Smooth $C^1$ blend into the **Viterna–Corrigan (1982)** /
  **Montgomerie (2004)** deep-stall flat-plate model (validated for propellers, rotor blades and spinning aircraft):
  ```text
  C_D,max = 1.11 + 0.018 · AR_eff      (capped at 2.0 for 2D infinite span)
  C_l(α)  = A_1 sin(2α) + A_2 cos²(α) / sin(α)
  C_d(α)  = B_1 sin²(α) + B_2 cos(α)
  ```
  with $(A_1, A_2, B_1, B_2)$ solved analytically to match $(C_{l,\text{stall}}, C_{d,\text{stall}})$ continuously at
  $\alpha_s$. Pitching moment $C_m$ shifts the centre of pressure smoothly from $0.25 c$ (attached) to $0.50 c$ at
  $\alpha = 90^\circ$ and $0.75 c$ in reversed flow ($180^\circ$).
- **Compressibility (Prandtl–Glauert + drag divergence):** For local Mach $M = V / a < 0.85$, lift slope scales by
  $1 / \sqrt{1 - \min(M, 0.82)^2}$, and wave drag rises past the critical Mach $M_{crit} = M_{dd} - (0.1/80)^{1/3}$, a tenth short
  of drag divergence $M_{dd}$ (Korn equation, Mason 1990): $\Delta C_{d,w} = 20 \max(0, M - M_{crit})^4$.

### 2.3 Control surfaces and hinge moments

A hinged `control_surface` of chord ratio $E = c_f / c$ deflected by $\delta$ adds thin-airfoil / Glauert (1927)
increments (Etkin & Reid 1996, ch. 2; Raymer 2018, ch. 16):

```text
ΔC_l = a_0 · τ(E) · η_f(δ) · δ            (τ(E) = 1 - (θ_f - sin θ_f)/π,  cos θ_f = 2E - 1)
ΔC_m = -(1/4) · sin θ_f · (1 - cos θ_f) · η_f(δ) · δ
C_h  = b_1 · α_eff + b_2 · δ + b_3 · δ_tab    (hinge moment coefficient)
M_h  = q · S_f · c_f · C_h
```

The aerodynamic hinge moment $M_h$ applies directly to the `control_surface`'s `M-HINGE` joint in `kn-physics`! Thus
stick forces grow quadratically with airspeed ($q$), trim tabs genuinely offload the pilot's controls, a snapped control
cable lets the aileron float freely to its zero-hinge-moment angle, and an unbalanced control surface can flutter if
its mass balance is omitted (`docs/catalogue/aero.md`).

**As built** (`decisions.md` §752): `Tab` on a `Flap`, `b_3` in closed form from the same thin-airfoil integral.
**As built** (`decisions.md` §1073): `CableRun`, a surface's two cables, which stretch, hang loose in the cold and part; the light aeroplane of the air and water
lab's bench 2 is rigged with them.

### 2.4 Wing downwash on tailplanes

Every main `LiftingSurface` computes its far-field trailing-vortex downwash angle $\varepsilon_{\text{tail}} = \frac{2 C_L}{\pi e AR} \cdot f_{\text{geom}}(\Delta x, \Delta y)$ (Phillips 2010, §4.2) and applies it to any downstream
surface (`tailplane`, rear spoiler) located within its wake corridor, giving authentic longitudinal static stability
and pitch-down stall behaviour.

**As built** (`decisions.md` §641): the wash is each wing's own horseshoe vortices read at the other wings' strips
(`Wing::wash`), its wake carried off with the air, and the wings of one body are solved in turn in each other's wash until
they settle. `f_geom` is what those vortices give at the tail's place: `2 C_L / (π e AR)` far behind and level with the
wake, half that at the wing, less above or below it. A 11 m wing's tailplane 4.35 m behind it has `dε/dα` 0.35.

### 2.5 Wing ground effect

When a wing operates within height $h < b$ above ground or water, image vortices reduce induced drag and increase
effective lift slope per **Wieselsberger (1921)** / **McCormick (1995)** (Raymer 2018 §12.6):

```text
σ_GE = exp(-2.48 · (2 h / b)^0.768)        (or McCormick (16 h/b)² / (1 + (16 h/b)²))
C_Di,GE = (1 - σ_GE) · C_Di,OGE
```

producing realistic float during aircraft landing flares without any scripted ground cushion.

### 2.6 Airframe and rotor icing

Whenever `AtmoSample.lwc > 0` and surface recovery temperature $T_{\text{rec}} = T (1 + 0.175 M^2) < 273.15\text{ K}$,
leading-edge ice thickness $t_{\text{ice}}$ integrates at `1 Hz` (Bragg 1982; FAA AC 20-73A):

```text
dt_ice/dt = (β_0 · LWC · V_rel) / ρ_ice - r_deice
```

where collection efficiency $\beta_0(K_0)$ depends on droplet inertia (`mvd_um`, leading-edge radius), $\rho_{\text{ice}} \approx 917\text{ kg/m}^3$ (glaze) or $600\text{ kg/m}^3$ (rime), and $r_{\text{deice}}$ is supplied by placed pneumatic boots or thermal
anti-ice elements. Ice mass adds to the body payload, while horn-ice roughness degrades polars progressively:
$\Delta C_{d0} \propto (t_{\text{ice}} / c)^{0.8}$ (up to $+250\,\%$) and $C_{l,\max}$ drops by up to $-35\,\%$ while
stall angle drops $3^\circ\text{–}6^\circ$.

Built (decisions §598): blades ice at each station's own speed and recovery temperature and throw the ice off where its
turning's shear passes the bond's strength, one blade before another (`kn_aero_rotor::State::accrete`); ice melts over
surfaces above freezing; `kn_couple_air_water::icing` grows it on bodies and rotors from an air sample and puts its weight
on them; `kn_couple_machines::Carburettor` is the throttle's, and
`kn_couple_air_water::Pitot` a pitot tube whose mouth closes (decision §674).

---

## 3. Fast inter-part occlusion without full CFD

A realistic vehicle built from 1,000+ modular parts has an engine block, radiator, battery, transmission, frame rails
and seats packed **inside** closed bodywork. Without occlusion, every internal part would see full freestream air —
inflating drag by $5\text{–}10\times$ and cooling the engine as if it had no bonnet! Running 3D CFD is impossible at 240 Hz.

### 3.1 26-direction view-factor occlusion cache (`OcclusionTable`)

On every rigid-group assembly or re-split (and lazily when an articulated closure like a bonnet, door or cargo ramp
rotates by $> 8^\circ$), `kn-aero-surface` builds a deterministic **26-direction directional shadow table** (the 6 axial
$\pm x, \pm y, \pm z$, 12 face-diagonal, and 8 corner-diagonal unit directions $\hat{\mathbf{d}}_k$ in body-local
axes):

1. **Software rasterisation onto a tiny $32 \times 32$ depth/coverage buffer per direction** (only 26 tiny orthographically
   projected grids, strictly deterministic integer rasterisation of each panel/bluff primitive's bounding triangles,
   taking **~0.18 ms** for a 200-panel vehicle and **~1.2 ms** on a background rebuild for a 2,000-panel ship hull —
   never run per step!).
2. For each panel $i$ and direction $k$, store **1 byte** `exposed_u8[i][k]` $\in [0, 255]$ representing the fraction of
   panel $i$'s projected area visible from direction $\hat{\mathbf{d}}_k$ (not shadowed by upstream opaque panels of the
   same vehicle; grilles/vents carry their real open porosity $\phi_{\text{grille}} \in [0.25, 0.65]$!).
3. **Runtime lookup (at 240 Hz):** Given body-local flow direction $\hat{\mathbf{u}}_{\text{local}}$, trilinearly blend
   the 3 nearest directions on the unit cube/octahedron ($O(1)$, 4 table reads, `< 8 ns` per panel!) to obtain
   `exposure` $\in [0, 1]$, scaling `A_eff = A_i · exposure` (with leeward base panels shielded when enclosed in a cavity
   whose surrounding 26-direction sky openness `< 0.15`).

**Physical consequences (100% emergent):**
- Engine, battery and seats inside a closed pickup cab/bonnet have `exposure ≈ 0.0` (only radiator grille porosity lets
  cooling air through to the radiator!).
- Opening the bonnet, rolling down a window, removing a tailgate, or tearing off a fender in a crash immediately
  re-evaluates the affected local occlusion bits (`< 0.15 ms` incremental) — raising drag and increasing engine-bay
  airflow automatically!
- Open pickup bed: windward cab shields the front of the bed, while crosswind pushes the full side profile.

**As built (decision §264, plan 1.21).** Each panel is projected as a parallelogram and each grid cell's centre is
followed through the panels it lies in, by depth (ties by index), in floating point; panels meeting at one depth do
not hide each other. A panel smaller than a cell or not facing the direction is judged by one line back up the flow
from its centre stood just off its outer side (the direction mirrored in its plane when it comes from behind). The
blend weights the three nearest directions by how much nearer each is than the fourth. Windward panels look up the
flow's direction, leeward ones the opposite. Rods neither cast nor receive shadows yet; the caller rebuilds the table when the shape changes.

---

## 4. Rotors and propellers (BEMT + Pitt–Peters + VRS + autorotation)

Every helicopter main/tail rotor and aircraft propeller (`rotor_hub`, `rotor_blade`, `swashplate`, `propeller`) shares
one blade-element momentum kernel (`kn-aero-rotor`), grounded in **Leishman (2006)**, **Johnson (2013)**, and
**Pitt & Peters (1981)**.

### 4.1 Geometry, swashplate and hub kinematics

No rotor thrust is ever faked from stick inputs (`docs/catalogue/aero.md`, plan §17.6a):
- The player's collective and cyclic controls move real `linkage_rod`s attached to the `swashplate` (a rigid/articulated
  ring translating vertically for collective $\theta_0$ and tilting by $(\theta_{1c}, \theta_{1s})$ for cyclic).
- Pitch links connect the rotating swashplate ring to each blade's pitch horn at phase advance $\Delta\psi_{\text{horn}}$
  (typically $90^\circ$ mechanical advance to match gyroscopic precession!). At azimuth $\psi_b$, blade $b$'s geometric
  root pitch is read directly from the swashplate geometry:
  ```text
  θ_b(r, ψ_b) = θ_0 + θ_1c cos(ψ_b + Δψ) + θ_1s sin(ψ_b + Δψ) + θ_tw · (r / R - 0.75) - K_p · β_b
  ```
  where $K_p = \tan\delta_3$ is pitch–flap coupling ($\delta_3$ hinge angle, e.g., $45^\circ$ on tail rotors).
- **Hub shaft & freewheel:** The rotor mast is a real `M-SPLINE` revolute joint in `kn-physics` driven through a
  gearbox and **one-way freewheel sprag clutch** (`ExternalRow::Unilateral` torque-only-positive coupling) from the
  piston engine — if the engine quits, the rotor disconnects automatically and spins freely into autorotation!
- **The spinning assembly is one axisymmetric, unread leaf** (pre-validation 2026-12-12). The core splits the whole
  world's step whenever a joint turns more than 0.05 rad a substep, unless that joint is a leaf spinning on its own
  axis that no contact, loop joint or rope reads (`air-water.md` §2.2): a main rotor would force 5 substeps, a tail
  rotor or propeller 16, on every island in the world. So:
  - the mast, hub and blades are one leaf body with exact polar inertia and the hub's transverse inertia (a 2-blade
    rotor's own inertia is not axisymmetric; the teeter and flap hinges carry no moment, so this is physically right);
  - blade flap, lag and teeter are `kn-aero-rotor` states (§4.4), drawn at their solved angles;
  - the **rotating** swashplate ring and pitch links are rotor-crate kinematics, not bodies (bodies would make the mast
    a non-leaf); the **non-rotating** ring is the physics body the linkage rods move, and pitch-link loads return to
    it as forces;
  - blade strike is a swept-disc query in `kn-aero-rotor` that raises a break event, not a physics contact;
  - a rigid 2-blade propeller's 2/rev gyroscopic moment is applied explicitly by `kn-aero-rotor`;
  - marine propellers, tail-rotor shafts and fans follow the same rule. Gear and belt coupling rows are not readers, so
    coupled drive shafts keep the exemption. AERO-12 tests it.

  As built (2026-12-18, `docs/decisions.md` §279): the core needed no change. `kn-couple-air-water`'s `RotorMount`
  steps the rotor at the carrier's motion in hub axes that ride on the carrier, reads the first blade's azimuth from
  the shaft hinge's angle each step, and puts the wrench on the leaf at the hub's centre, its moment as a couple; the
  freewheel is one `OneWay` row on the engine's and the rotor's hinge rates. A hinged rotor's blades are not a
  gyroscope on the mast: the leaf is given `ω × N_b I_b Ω z` as the air's load, since the air swings the disc round
  through the flapping (§491). What the pitch
  links hold comes back to the controls as moments (`kn_aero_rotor::Links`), and `ControlRun` gives and is overpowered under
  them (§627); the ring is not a body, since nothing else would read it.

### 4.2 Blade Element Momentum Theory (BEMT)

Each blade $b = 1 \dots N_b$ is discretised into $N_r = 8$ radial stations (root cutout $r_0 \approx 0.15 R$ to tip $R$,
weighted by Gauss–Legendre or equal-annulus quadrature; $N_r = 10$ for engineering mode). At each station $(r, \psi_b)$:

1. **Local air velocities in blade section axes:**
   - Tangential (in-plane) speed: $U_T = \Omega r + \mathbf{v}_{\text{hub,xy}} \cdot \hat{\mathbf{e}}_T + \dot{\zeta}_b r$.
   - Perpendicular (out-of-plane) speed: $U_P = v_{\text{inflow}}(r, \psi_b) - \mathbf{v}_{\text{hub}} \cdot \hat{\mathbf{n}}_h + r \dot{\beta}_b + \beta_b (\mathbf{v}_{\text{hub,xy}} \cdot \hat{\mathbf{e}}_R)$.
   - Resultant speed $U = \sqrt{U_T^2 + U_P^2}$, inflow angle $\phi = \text{atan2}(U_P, U_T)$, angle of attack
     $\alpha = \theta_b(r, \psi_b) - \phi$.
2. **Airfoil lookup + Prandtl tip/root loss + compressibility:**
   Look up $(C_l, C_d, C_m)$ from §2.2's $360^\circ$ polar (naturally handling **retreating blade stall** and the
   **reversed-flow region** $U_T < 0$ on the inboard retreating side!). Apply Prandtl's combined tip-and-root loss
   factor (Leishman 2006 §3.3.3) **in the annular momentum balance** (or use a tip-loss factor B), rather than
   multiplying section lift by it:
   ```text
   F = F_tip · F_root,    F_tip = (2/π) arccos(exp(-f_tip)),   f_tip = (N_b / 2) · (1 - r/R) / ((r/R) · sin|φ|)
   ```
   **Plain BEMT over-predicts measured thrust** (pre-validation 2026-12-12). Against Caradonna & Tung's model rotor
   (6th European Rotorcraft Forum 1980, paper 25; NASA TM-81232; values checked against the scanned original: `C_T`
   0.0021–0.00218 at 5°, 0.00459 at 8°, 0.00796 at 12°, 1,250 rpm), annular momentum with Prandtl F is +39 %, +26 % and
   +26 %; uniform inflow with lift × F (this section's first form) +38 %, +24 % and +22 %; a tip-loss factor B +33 %,
   +18 % and +13 %. A high-solidity two-bladed rotor's close tip vortex, which BEMT leaves out, is the known cause; a
   collective offset of 1–1.5° nearly removes it. In flight collective is trimmed to thrust, so the visible effects are
   a stick-to-thrust gain about 20 % high and a hover collective about 1° low, not wrong power. A **3-D correction to
   the lift slope**, fitted once to the measured cases and cited, is applied (AERO-04b).
   **Evaluation per blade and per step** depends on `hΩ` (the azimuth swept in a step):
   - **Main rotors** (`hΩ` ≈ 0.23) are evaluated per blade at the **mid-step azimuth**; in the prototype at 240 Hz
     against a 24 kHz reference, a collective step's thrust was within 0.22 % and a cyclic step's 1/rev flap amplitude
     +0.7 % with phase 2.4° at mid-step (4.2° at step start).
   - **Rotors with `hΩ` > 0.5** (tail rotors and propellers, `hΩ` ≈ 1.1–1.2: 64° of azimuth a step) **cannot** be
     evaluated blade by blade: the prototype's thrust came out 11.5 % high and its flapping 66° out of phase. They use
     **multiblade coordinates**: 4–8 virtual azimuths, disc-averaged, with quasi-steady tip-path-plane flapping
     harmonics. Estimated 1.4–5.5 µs a rotor a step (8 azimuths × 6 stations); a main rotor of 2 blades × 8 stations is
     0.45–1.8 µs.
3. **Section forces & hub integration:**
   - Out-of-plane elemental thrust: $dF_z = \frac{1}{2} \rho U^2 c \, dr \, (C_l \cos\phi - C_d \sin\phi) F$.
   - In-plane elemental drag/torque force: $dF_x = \frac{1}{2} \rho U^2 c \, dr \, (C_l \sin\phi + C_d \cos\phi)$.
   - Summing across all blades and stations yields exact hub thrust $T$, shaft torque $Q$ (coupled implicitly to the
     mast joint via `Drive`), in-plane **H-force** (aft drag) and **Y-force** (side force), aerodynamic flap moment
     $M_{\beta,b}$ per blade, and rolling/pitching hub moments $(M_x, M_y)$.

**As built (decision §275, plan 1.22).** `kn-aero-rotor`'s `Blade::axial` is annular BEMT in hover and climb: eight
Gauss–Legendre stations on the lifting span, the inflow at each found by bisection so that `4 F r λ_i |λ_c + λ_i|`
equals the blades' thrust, Prandtl's tip loss only (the root cut-out stands for the root loss), and `kn-aero-surface`'s
section with its compressibility. The 3-D factor on the lift slope is 0.70, fitted to Caradonna and Tung's 8° and 12°
cases with compressibility on (+3.6 %, +1.6 %; their 5° case stays +16 %). `Blade::trim` bisects the collective.
Since decision §673 the factor is `A/(A + 1)` of the blade's aspect ratio, and the blades meet 1.15 times momentum's induced
inflow, which stands for the wake's unevenness and swirl (§4.7's `a'`): AERO-04c's measured power is met within 2.5 %.

**As built (decision §277, plan 1.22).** There is no multiblade form. Every rotor, main, tail or propeller, is read
blade by blade in `⌈Ω h / 0.22⌉` sub-intervals, each at its midpoint azimuth: a tail rotor at 240 Hz takes six.
AERO-11's mean thrust is 1.4 % above the 48 kHz reference; the error is second order in the sub-interval.

### 4.3 Pitt–Peters 3-state dynamic inflow

Uniform static momentum inflow misses pitch/roll cross-coupling and transient collective response. Each rotor integrates
the **Pitt & Peters (1981)** 3-state linear/nonlinear dynamic inflow model (Leishman 2006 §10.4; Peters & HaQuang 1988)
in normalised inflow $\boldsymbol{\lambda} = [\lambda_0, \lambda_{1s}, \lambda_{1c}]^T$, where local disk inflow is:

```text
λ(r, ψ) = λ_0 + λ_1s · (r/R) sin ψ + λ_1c · (r/R) cos ψ
```

Governed by the $3 \times 3$ ODE integrated in rotor dimensionless time $\tau = \Omega t$ (at 240 Hz using exact
$3 \times 3$ implicit backward Euler — unconditionally stable even at low $\Omega$):

```text
M · (dλ / dτ) + L_nl⁻¹ · λ = [ C_T,  -C_L_aero,  -C_M_aero ]ᵀ
```

where the apparent-mass matrix (for an untwisted actuator disk, Pitt & Peters 1981 Table 1) is
$\mathbf{M} = \text{diag}\bigl(\frac{128}{75\pi},\; \frac{16}{45\pi},\; \frac{16}{45\pi}\bigr)$, and the static gain
matrix $\mathbf{L}_{nl} = \mathbf{L}(\chi) \cdot \mathbf{V}^{-1}$ depends on wake skew angle
$\chi = \arctan(\mu / (\lambda_0 - \lambda_c))$ and mass-flow parameters $V_T = \sqrt{\mu^2 + (\lambda_0 - \lambda_c)^2}$,
$V_m = \frac{\mu^2 + (2\lambda_0 - \lambda_c)(\lambda_0 - \lambda_c)}{V_T}$:

```text
        ┌  1/2                    0                −(15π/64) tan(χ/2) ┐
L(χ) =  │  0           4/(1 + cos χ)               0                  │
        └ +(15π/64) tan(χ/2)     0            4 cos χ / (1 + cos χ)   ┘
```

**The off-diagonals are antisymmetric in this convention** (a sign check of this section, `docs/decisions.md` §38).
The original Pitt–Peters form is written for the
forcing $[C_T, +C_L, +C_M]^T$, with negative $M_{22}, M_{33}$ and $L_{22}, L_{33}$ and symmetric off-diagonals
$L_{13} = L_{31} = +\frac{15\pi}{64}\tan\frac{\chi}{2}$ (Gaonkar & Peters 1986, eqs. 9a–9b, reproducing Pitt & Peters
1981 Table 1; Chen 1990, eq. 13b). This document's positive-$\mathbf{M}$ form, forcing $[C_T, -C_L, -C_M]^T$, is that
system multiplied on the left by $\mathbf{S} = \text{diag}(1, -1, -1)$, which takes $\mathbf{L}^{-1} \to \mathbf{S}
\mathbf{L}^{-1}$, so $\mathbf{L} \to \mathbf{L} \mathbf{S}$: columns 2 and 3 negated, $L_{13} = -\frac{15\pi}{64}
\tan\frac{\chi}{2}$ and $L_{31} = +\frac{15\pi}{64}\tan\frac{\chi}{2}$ (Gaonkar & Peters 1986, p. 189, note the two
conventions). With both off-diagonals positive and the diagonal positive, the $1$–$3$ block's determinant
$\frac{2\cos\chi}{1 + \cos\chi} - \bigl(\frac{15\pi}{64}\tan\frac{\chi}{2}\bigr)^2$ reaches zero at $\chi = 77.7°$, which
forward flight crosses ($\mu = 0.20$, $\lambda = 0.04$: $\chi = 78.7°$); the antisymmetric form's is the sum of the two
terms, never below 0.54.

The ODE uses $\mathbf{L}_{nl}^{-1} = \mathbf{V}\,\mathbf{L}(\chi)^{-1}$ (the inverse of $\mathbf{L}(\chi)\,\mathbf{V}^{-1}$;
not $\mathbf{L}(\chi)^{-1}\mathbf{V}$, which differs when $V_T \ne V_m$). With $X = \tan\frac{\chi}{2}$,
$a = \frac{15\pi}{64} X$ and $\Delta = 1 - \bigl(1 - (\frac{15\pi}{64})^2\bigr) X^2 \in [0.542, 1]$ for
$\chi \in [0, \frac{\pi}{2}]$, the inverse is exact in closed form:

```text
           ┌ 2 (1 − X²)/Δ        0          +a/Δ  ┐
L(χ)⁻¹ =  │      0         1/(2 (1 + X²))     0    │
           └   −a/Δ              0          1/(2Δ) ┘
```

Sources: D. H. Gaonkar and D. A. Peters, "A Review of Dynamic Inflow and Its Effect on Experimental Correlations",
NASA (NTRS 19860005823), 1986; R. T. N. Chen, "A Survey of Nonuniform Inflow Models for Rotorcraft Flight Dynamics
and Control Applications", NASA TM-102219, 1989 (*Vertica* 14(2), 1990).

**As built (decision §276, plan 1.22).** `kn-aero-rotor::Inflow`, by Crank–Nicolson rather than backward Euler,
with `V_T`, `V_m` and `χ` read at the sub-interval's midpoint so the mass flow's own feedback is not a step late
(AERO-06 is 2 % short without it). The forcing's moments are the thrust's first moments in wind axes,
`Σ dC_T r sin ψ_w` and `Σ dC_T r cos ψ_w`. In descent the mean row's mass flow follows §4.5's curve (faded in over
0.25 `λ_h`, out at the windmill brake, handed back to momentum by an advance ratio of 0.7 `λ_h`); in hover and climb it
is momentum's own. AERO-06's time constant is checked against the model's own `∂C_T/∂λ₀`: with the blades' slope at
0.70 of the section's it is 54.9 ms, not 47.8.

### 4.4 Blade flapping, gyroscopic precession and mast bumping

- **Individual blade flapping ($\beta_b$), main rotors:** Each blade integrates its 2nd-order flapping ODE at 240 Hz
  (trapezoidal/implicit midpoint with the aerodynamic damping implicit, so centrifugal stiffness $\Omega^2 \nu_\beta^2$
  never destabilises at high RPM; tail rotors and propellers use the multiblade form of §4.2):
  ```text
  I_β · (β̈_b + Ω² ν_β² β_b) + c_β β̇_b = M_aero,b - I_β (q̇_hub cos ψ_b + ṗ_hub sin ψ_b + 2 Ω (q_hub sin ψ_b - p_hub cos ψ_b))
  ```
  where $\nu_\beta^2 = 1 + \frac{3}{2}\frac{e_{\text{hinge}}}{1 - e_{\text{hinge}}} + \frac{K_\beta}{I_\beta \Omega^2}$
  covers teetering ($\nu_\beta = 1.0$, coupled pair $\beta_2 = -\beta_1$ plus pre-cone $\beta_0$), articulated
  ($\nu_\beta \approx 1.03$), and hingeless/composite hubs ($\nu_\beta \approx 1.10\text{–}1.15$).
- **Gyroscopic precession:** Emerges naturally from the $2 \Omega$ Coriolis term — cyclic pitch applied $90^\circ$
  earlier tilts the tip-path plane cleanly in the commanded direction, tilting the thrust vector and generating real
  control moments.
- **Mast bumping (2-blade teetering hubs, plan §17.6a & `docs/catalogue/aero.md`):** In a low-g pushover ($T \to 0$),
  fuselage roll from tail-rotor thrust rolls the mast relative to the unloaded teetering disc; when $|\beta_{\text{teeter}}|$
  exceeds the hub's teeter stop ($\approx 10^\circ\text{–}12^\circ$), impact torque feeds straight into the mast
  `kn-structure` bending stress, severing the mast if abused!
- **Visual truth (PLAN §14.1):** Each rendered blade mesh reads its exact simulated $(\psi_b, \beta_b, \theta_b)$ directly
  from the solver every frame.

**As built (decision §276, plan 1.22).** `kn-aero-rotor::Rotor` and `State`. The flap equation is the exact one for a
rigid rod hinged on the shaft in a hub turning at `ω_h`, `I (β̈ + ω̇_h · a + ω_h · ((ω_h + Ω z) × a) + (ω · s)(ω · n))
= M_a − K (β − β_p)`, which reduces to the form above for small angles and a hinge at the shaft (`ν_β = 1`). Its linear part is stepped exactly by `Propagator`, the rest held at the midpoint, so `Ω h` is not limited by
stability. A hinge off the shaft (`Rotor::hinge`, decision §673) adds §4.4's `ν_β` and hands the hub the blade's pull
on it. Teetering is one beam state, `β̈_t = (β̈₁ − β̈₂)/2`. Tip loss is the factor `B`. The hub's wrench is the
air's, less each hinge's moment about its own axis.

**Mast bumping as built (decision §588).** A stop holds the flap and hands the hub the momentum it took, `I Δβ̇` (`2 I`
for a teetering beam), as a moment over the sub-interval (`State::bump`). The rig's mast is a `kn-structure` member on
the shaft's hinge with its bearing 0.3 m under the hub, so the hub's moment and its side force both bend it. The light
helicopter (stops at 10°) cruises clear of them; pushed over to no thrust and then given full cyclic it bumps with over
35 kN·m and breaks its 10 kN·m mast.

### 4.5 Vortex Ring State (VRS) and Autorotation

Standard momentum theory fails in vertical descent ($-2 v_h < V_c < 0$) where the rotor descends into its own wake.
Kinetic blends Pitt–Peters's $\lambda_0$ mass-flow parameter $V_T$ with the **Leishman / Wolkovitch / Johnson empirical
VRS inflow curve** (Leishman 2006 §2.10, eq. 2.137; Johnson 2013 §3.1.2):

```text
For -2 <= V_c / v_h <= 0  and low forward speed μ_bar = V_horiz / v_h < 0.7:
    v_i / v_h = κ_0 + k_1 (V_c/v_h) + k_2 (V_c/v_h)² + k_3 (V_c/v_h)³ + k_4 (V_c/v_h)⁴
    with κ_0 = 1.0, k_1 = -1.125, k_2 = -1.372, k_3 = -1.718, k_4 = -0.655   (for V_c/v_h in [-2, 0])
```

**Which curve this is** (pre-validation 2026-12-12): with `κ_0 = 1` the polynomial is the ideal one: it equals the
momentum value 1.0 at `V_c/v_h = −2` and gives 1.82 at −1, with ideal autorotation at `V_c/v_h ≈ −1.77`. Leishman's
form uses `κ = 1.15` for non-ideal induced power. This design takes `κ_0 = 1` for the inflow curve, because BEMT with
tip loss and profile drag supplies the non-ideal losses itself; verify the coefficients against Leishman (2006)
eq. 2.137 before AERO-07 uses them.

Inside the VRS core ($-1.5 < V_c/v_h < -0.5$ and $\mu_{\text{bar}} < 0.5$):
- Recirculating vortices drive high effective inflow $\lambda_0$, steepening descent and slashing available thrust
  (raising collective *worsens* sink rate!).
- A deterministic narrowband unsteady perturbation ($1\text{–}3\text{ Hz}$ thrust/roll/pitch roughness scaled by VRS
  penetration depth $\eta_{\text{VRS}} \in [0, 1]$) shakes the airframe and cues the pilot to fly out laterally/forward
  (Vuichard or classic nose-down recovery), immediately restoring clean inflow!
- **Autorotation (piston helicopter):** When the engine stops and the pilot lowers collective ($\theta_0 \approx 1^\circ\text{–}3^\circ$) in descent ($V_c < -v_h$), upward inflow $\phi < 0$ tilts the lift vector forward on the mid-span
  **driving region** ($r/R \approx 0.25\text{–}0.70$), making net aerodynamic torque $Q < 0$ (accelerating the rotor!).
  The freewheel decouples the dead engine, rotor inertia stores kinetic energy, and flaring near the ground uses that
  rotational kinetic energy to cushion touchdown — 100% emergent from BEMT + $360^\circ$ polars + freewheel!

**As built (decision §275, plan 1.22).** `kn-aero-rotor::wake`. Leishman's coefficients are as quoted above. As
published the quartic gives 1.026 at `V_c/v_h = −2`, not momentum's 1, so `k₄` is lowered by 0.026/16 to join it (0.09 %
at −1); ideal autorotation then falls at −1.772. The ring state's depth is a smoothstep tent, full at −1, zero outside
−1.5 to −0.5, faded out between forward speeds of 0.25 and 0.5 `v_h`. Forward flight's effect on the mean inflow is
Pitt–Peters's, not this curve's.

**As built (decision §280).** The roughness is two chosen sizes, a thrust swing of up to 15 % of the mean and the
thrust's centre wandering by up to 3 % of the radius at full depth, each axis the mean of three sines between 1.07 and
2.91 Hz, added to the wrench and not to the inflow; the AERO-08 Gate judges them. Steady vertical autorotation matches
the hand balance of induced and profile torque within 0.25 % of the profile torque, at 1.846 `v_h`.

**As built (decision §491): AERO-08.** `kn_stress::air_water::Autorotation`, a CI test (0.7 s): at 62 kt it sinks at
9.3 m/s with the rotor at 102–105 %, and touches down at 1.1 m/s. The pilot sets 2° of collective at the cut and then
holds the rotor's speed with it.

### 4.6 Rotor ground effect (Cheeseman–Bennett)

Near ground or water ($z / R < 4$), induced velocity is scaled by **Cheeseman & Bennett (1955)** (Leishman 2006 §5.11):

```text
v_i,IGE / v_i,OGE = 1 - (R / (4 z))² / (1 + (V_horiz / v_i,OGE)²)
```

giving $\approx 15\text{–}25\,\%$ hover power reduction at skid height ($z/R \approx 0.5\text{–}0.7$), tapering smoothly as
the helicopter climbs or accelerates into translational lift.

**The formula is singular at `z/R = 0.25`** (pre-validation 2026-12-12), which a player's low rotor can reach (on a
slope, a deck or in a hover taxi). Use Hayden's (1976) fit, which also matches measured ground effect better at low
heights, with the Cheeseman–Bennett form kept as the AERO-05 reference above `z/R = 0.5`; below its range the factor is
clamped at its value at the lowest fitted height.

**As built (decision §275, plan 1.22).** `kn-aero-rotor::ground` is Cheeseman and Bennett's form for `z/R ≥ 0.5`, held
at its value there below. Hayden's fit is not used: joined at 0.5 it would jump from 0.75 to 0.63, and read above 0.5 it
would miss AERO-05's 1 % against Cheeseman and Bennett (2.5 % high at `z/R = 1`).

### 4.7 Aircraft propellers (fixed-pitch & constant-speed)

Propellers use the exact same `kn-aero-rotor` BEMT solver with rigid blade flapping ($\beta_b = 0$) and axial inflow
(1-state Pitt–Peters $\lambda_0$ + Glauert swirl factor $a'$). Constant-speed hubs couple blade root pitch $\theta_0$
to a real oil-pressure governor cylinder fed from the engine oil circuit (`kn-net-fluid`). Windmilling drag on a dead
engine and feathering emerge automatically from the blade polars.

**As built** (`decisions.md` §753): `kn_couple_air_water::{Governor, Hub}`, ordinary hubs and ones that feather when their oil is lost.

---

## 5. Fans, blowers, grilles and radiator thermal coupling

Cooling fans (`fan`), HVAC blowers (`blower`), radiator shutters (`air_damper`), grilles (`grille_vent`), and finned
heat exchangers (`heat_exchanger_finned`) live in `kn-aero-duct` and couple mechanical shafts (`kn-physics`), external
airflow (`kn-atmo` + `kn-aero-surface`), and thermal networks (`kn-net-heat`).

### 5.1 Fan operating point and affinity laws

Each cooling path (grille → shutters → condenser → charge-air cooler → radiator → shroud → fan) forms a 1D serial/
parallel low-Mach airflow circuit solved at **60 Hz** (every 4th physics step; fast closed-form quadratic/Newton root in
2–3 iterations, `< 0.5 µs` per vehicle):

1. **Fan pressure rise (dimensionless curve + affinity laws; Eck 1973; ASHRAE *HVAC Systems* ch. 21):**
   ```text
   Δp_fan(Q, ω) = ρ · (ω D)² · ψ(φ),     where flow coefficient φ = Q / (ω D³)
   ```
   The dimensionless head curve $\psi(\phi)$ is a smooth cubic/piecewise curve from static shutoff $\psi_0$ through
   peak efficiency to free delivery $\phi_{\max}$, plus windmilling drag when ram flow exceeds $\phi_{\max}$.
2. **Ram-air dynamic pressure & system resistance:**
   ```text
   Δp_ram    = ½ · ρ · C_p,ram · max(0, v_rel · n_grille)²
   Δp_loss(Q) = ½ · ρ · (Q / A_core)² · (K_grille + K_shutter(θ_s) + K_core(fouling) + K_bay)
   ```
   Equilibrium solves $\Delta p_{\text{fan}}(Q, \omega) + \Delta p_{\text{ram}} = \Delta p_{\text{loss}}(Q)$ for
   volumetric flow $Q$ and air mass flow $\dot{m}_{\text{air}} = \rho Q$.
3. **Shaft load & viscous fan clutch (plan §17.6a):**
   - Aerodynamic fan torque $T_{\text{fan}} = \frac{Q \, \Delta p_{\text{fan}}}{\eta_{\text{fan}}(\phi) \, \omega}$
     (plus windage at zero flow) applies implicitly as a `Drive::Torque` on the fan's shaft joint (electric motor or
     engine pulley).
   - A **viscous clutch** sits as a slip coupling between engine pulley $\omega_{\text{in}}$ and fan $\omega_{\text{fan}}$,
     with torque capacity $T_{\text{visc}} = c_{\text{visc}}(T_{\text{bimetal}}) \cdot (\omega_{\text{in}} - \omega_{\text{fan}})$,
     where $c_{\text{visc}}$ ramps $10\times$ as air exiting the radiator core warms the bimetal spiral past its engagement
     band ($75\text{–}90\,^\circ\text{C}$): cold engines barely roar; climbing a hill in summer locks the fan in with a
     real roar and $5\text{–}15\text{ kW}$ parasitic load!

**As built (decision §273, plan 1.21).** `kn-aero-duct`. `ψ(φ) = ψ₀ (1 − φ|φ|/φ_max²)` and `λ(φ) = λ₀ + φψ/η`
(`φψη` when the air drives the fan), so every term of the balance is `c − a Q|Q|` and the operating point is closed
form, a stopped fan is its blades' resistance and ram air past free delivery drives it. The torque is eased to zero
below 1 rad/s. A shutter is a thin orifice (Idelchik's `(1/(εn) − 1)²`, 1 % leakage shut); `C_ram` is 0.6 by default.
The clutch's drag rises tenfold across its band by a smoothstep, linear in the slip so the caller can make it implicit.

### 5.2 Feeding `kn-net-heat` ($\varepsilon$-NTU cross-flow radiator)

Each step, `kn-aero-duct` passes $(\dot{m}_{\text{air}},\; T_{\text{air,in}})$ directly into `kn-net-heat`'s cross-flow
heat exchanger element (`THM-01`, Incropera & DeWitt 2011 §11.4, eq. 11.32; Kays & London 1984):

```text
C_air = ṁ_air · c_p,air,     C_liq = ṁ_coolant · c_p,coolant
C_min = min(C_air, C_liq),   C_r = C_min / max(C_air, C_liq),   NTU = UA(ṁ_air, ṁ_coolant, fouling) / C_min
ε     = 1 - exp((1 / C_r) · NTU^0.22 · (exp(-C_r · NTU^0.78) - 1))
Q_dot = ε · C_min · (T_liq,in - T_air,in)
```

Stacked cores (A/C condenser → intercooler → main radiator) pass downstream air temperature
$T_{\text{air,out}} = T_{\text{air,in}} + \dot{Q} / C_{\text{air}}$ to the next core in series — so running A/C hard in
slow traffic genuinely warms the air entering the engine radiator!

**As built (decision §272, plan 1.21).** `kn-net-heat`'s `CrossFlowExchanger` takes the liquid's inlet and outlet
heat nodes and carries the liquid between them as `Transport` does (upwind), less `Q`; `ε` is frozen over a step at the
flows set, so the element stays linear. The duct sets the air's mass flow and inlet temperature and reads `air_out()`
for the next core. With no air flow, or `UA = 0`, it moves no heat; with `C_r → 0` it uses `1 − exp(−NTU)`.

---

## 6. Data layout, implicit coupling and performance budget

### 6.1 Why implicit aerodynamic damping is required at 240 Hz

High-speed wings, tailplanes and spinning rotor blades create stiff aerodynamic velocity damping:
- A light $3\text{ kg}$ elevator/aileron at $60\text{ m/s}$ has hinge damping $c_h \approx 18\text{ N}\cdot\text{m}\cdot\text{s/rad}$
  on $I_h = 0.02\text{ kg}\cdot\text{m}^2 \Rightarrow c_h \Delta t / I_h = 3.75$ (explicit Euler diverges!).
- A helicopter main rotor's collective/flap damping has Lock number $\gamma \approx 5\text{–}8$, giving dimensionless
  flap damping $\gamma / 8 \approx 0.8$ per radian of azimuth ($\approx 0.23\text{ rad}$ per 240 Hz step).

**Coupling mechanism (`kn-couple-air-water`):**
- Every `AeroBody` sums its panels and lifting strips into a net wrench $\mathbf{F}_0$ and the analytical $6 \times 6$
  linearised velocity Jacobian $\mathbf{C}_{\text{aero}} = -\frac{\partial \mathbf{F}}{\partial (\mathbf{v}, \boldsymbol{\omega})}$ (from $\partial (q C_L)/\partial v_n = \frac{1}{2}\rho V S a$ and
  $\partial (q C_D)/\partial v_t = \rho V S C_D$).
- **The Jacobian is split, never forced symmetric and positive** (pre-validation 2026-12-12). Real aerodynamic
  Jacobians are neither: lift's dependence on the normal velocity couples into drag, and a post-stall section has a
  negative lift slope. Forcing them symmetric and positive erases **galloping** of an iced cable or a square boom (Den
  Hartog: `dC_L/dα + C_D < 0`), stall flutter, the autorotation of a stalled wing (a spin) and VRS roughness. Only the
  **symmetric positive part** goes implicitly to `kn-physics` via `BodyDamping` (folded into the articulated inertia,
  `air-water.md` §2.2), which is what stability needs; the remainder is applied explicitly as part of $\mathbf{F}_0$.
  These instabilities grow at 0.1–3 Hz, far below the step rate, so explicit treatment is accurate.
- Rotor mast torque, propeller torque and fan shaft torque couple via `kn_physics::Drive::Torque { torque, damping }`
  using analytical $-\partial Q / \partial \Omega$.

**As built (decision §274, plan 1.21).** `kn-couple-air-water`'s `AeroBody` reads the wrench `F₀` at the body's motion
and `C = −∂F/∂(v, ω)` by hand (decision §1403; by central differences while a wing is stalled). It takes the positive part of `sym(C)` in the units `(v, L ω)`, `L` the body's size, by cyclic Jacobi with the
negative eigenvalues dropped (Higham 1988), and hands it to `kn-physics` as `BodyDamping`; the force applied is
`F₀ + P x₀`, so that with the implicit `−P x` the body feels `F₀` at the start of the step plus only the remainder's
change. The moment goes on as a couple. If the world refuses the damping, `F₀` alone is applied. `P` serves up to eight steps while the
air stays near what it was worked out in, the nearer the lighter the body (decision §1424). `CoolingPath` sets
each core's air from the duct's operating point, the cores in series one step lagged.

**As built (decision §281, AERO-14).** The flat panels give a square in cross-flow `dC_L/dα + C_D ≈ 0`, so it could
not gallop. A long sharp-edged square bar is its own element, `Prism`, beside `Cylinder`: drag 2.0 on the side and
Parkinson & Smith's (1964) measured cross force as lift to 13.5°, `dC_L/dα + C_D = −2.69`. A sprung bar's swing turns
from dying to growing at Den Hartog's wind within 0.1 %.

### 6.2 Cache-friendly SoA layout

- `AeroPanelSoA`: packed `f64` arrays (`centroid`, `normal`, `area`, `c_p_stag`, `c_p_base`, `roughness`,
  `occlusion_row: u32`, `body_idx: u32`) — 80 bytes/panel, streamed sequentially per body in parallel.
- `AirfoilTable`: immutable read-only 1D/2D `f64` lookup tables (`181` $\alpha$ samples × `3` Re brackets × `3` coeffs =
  `13 KB` per airfoil; 12 standard airfoils = `< 160 KB` total, stays hot in L2 cache!).
- `RotorState`: `480 B` per rotor (Pitt–Peters $\boldsymbol{\lambda}$, up to 6 blades $(\psi, \beta, \dot{\beta}, \theta)$,
  8–10 station caches, downwash emitter).
- **Estimated per-step CPU cost (Apple M4, 10 threads, 240 Hz = 4 steps/frame):**
  - 100 road vehicles (64 panels each = 6,400 panels + 100 radiator fans): `~0.14 ms/step` → **`0.56 ms/frame`**.
  - 50 helicopters (50 main + 50 tail rotors = 100 rotors × 2–4 blades × 8 stations + 50 fuselage bodies + downwash):
    `~0.35 ms/step` → **`1.40 ms/frame`** (well inside the `2.5 ms` aero budget in `air-water.md` §5!). The
    pre-validation's estimate is 0.18–0.71 ms of wall time, so this stands; the helicopters' **machines** (12–71 ms)
    and the atmosphere queries are counted elsewhere (`air-water.md` §5.2, `air-water-atmosphere.md`).

---

## 7. Validation cases and edge cases

### 7.1 Validation cases (`AERO-01` to `AERO-14`)

| ID | Test case | Inputs | Expected values | Source | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **AERO-01** | **Finite-wing lift & induced drag** | Rectangular wing $AR = 7.5$, $S = 16.2\text{ m}^2$, NACA 0012 ($a_0 = 2\pi$ inviscid check, $C_{D0} = 0.008$), $\alpha = 5^\circ$, $V = 55\text{ m/s}$, $\rho = 1.225$ | $C_L \approx 0.414$, $C_{Di} = C_L^2 / (\pi e AR)$ ($e \approx 0.94$ rectangular $AR=7.5$), $L = 12.4\text{ kN}$ within lifting-line solution | Katz & Plotkin (2001) §8.1; Abbott & von Doenhoff (1959) | `≤ 2%` lift & induced drag | **CI** |
| **AERO-02** | **Bluff-body & flat-plate drag + crosswind** | $1\text{ m}$ cube, $0.2\text{ m} \times 4\text{ m}$ smooth cylinder ($Re = 10^5$ and $5\times 10^5$), bluff box truck ($2.5\times 3.2\times 8\text{ m}$) in $0^\circ$ & $90^\circ$ crosswind | Cube $C_D = 1.05 \pm 0.08$; cylinder drag crisis $1.17 \to 0.35$; truck head-on $C_D \in [0.65, 0.85]$, side force matches $q A_{\text{side}} C_{Dy}$ | Hoerner (1965) ch. 3; Ahmed et al. (1984) | `≤ 8%` vs Hoerner | **CI** |
| **AERO-03** | **26-direction internal occlusion** | Closed cube shell containing 10 internal sub-boxes vs open face | Closed shell: internal sub-boxes contribute `< 1%` of total drag; opening front face raises internal drag immediately | Geometric view-factor invariant | `< 1%` closed; monotonic open | **CI** |
| **AERO-04** | **Light helicopter hover (BEMT + Pitt–Peters)** | $m = 620\text{ kg}$ ($W = 6\,080\text{ N}$), 2-blade $R = 3.85\text{ m}, c = 0.18\text{ m}$, NACA 0012, $\Omega = 55.5\text{ rad/s}$ | Ideal $v_h = 7.30\text{ m/s}$, $P_i = 44.38\text{ kW}$; BEMT hover power $P \in [66, 78]\text{ kW}$, Figure of Merit $\text{FM} \in [0.58, 0.68]$ (prototype with −8° twist, assumed: 66.9 kW, FM 0.664) | Leishman (2006) chs. 2–3 | `≤ 3%` vs BEMT analytical; FM in band. This only checks the code against itself: the hover-power accuracy is proven by AERO-04b and AERO-04c | **CI** |
| **AERO-04b** | **Measured model-rotor thrust** | Caradonna & Tung model rotor, 1,250 rpm, collective 5°, 8°, 12° | `C_T` = 0.0021, 0.00459, 0.00796 (checked against the scanned original) | Caradonna & Tung (1980/1981) | `±10 %` after the cited 3-D correction | **CI** |
| **AERO-04c** | **Measured hover power** | Knight & Hefner's four rotors (1937, NACA TN-626) and Landgrebe's two (1971, USAAMRDL TR-71-24), as Harris tabulates them (2020, NASA CR-20205001147) | FM against `C_T` | as named | FM `±5 %` | **CI** |
| **AERO-05** | **Rotor & wing ground effect** | Rotor at $z/R = 0.5, 1.0, 2.0$; wing at $h/b = 0.15, 0.50$ | Rotor $T_{\text{IGE}}/T_{\text{OGE}}$ at $z/R = 1.0$: $1.067$, at $0.5$: $1.333$; wing $C_{Di}$ drops per Wieselsberger; at $z/R = 0.25$ and below, finite and continuous (Hayden fit) | Cheeseman & Bennett (1955); Hayden (1976); Wieselsberger (1921) | `≤ 1%` vs closed form; no singularity | **CI** |
| **AERO-06** | **Pitt–Peters dynamic inflow step & gyroscopic precession** | Step collective $\Delta \theta_0 = +2^\circ$; step cyclic $\Delta \theta_{1s} = +2^\circ$ | Inflow time constant **including the blades' own feedback**, $\tau_\lambda = \frac{128}{75\pi} / ((4 \lambda_0 + \sigma a / 4) \Omega)$ = 47.8 ms for AERO-04's rotor (the first form, without $\sigma a/4$, gave 60.4 ms; the prototype reproduces 47.8 ms exactly, with an 8 % thrust overshoot decaying at it); tip-path plane tilts $90^\circ$ lagging pitch input | Pitt & Peters (1981); Leishman §10.4 | `≤ 3%` time constant; `±3°` phase at 240 Hz (mid-step azimuth) | **CI** |
| **AERO-07** | **Vortex Ring State descent** | Helicopter rotor descending at $V_c / v_h \in [-2.0, 0.0]$, $V_{\text{horiz}} = 0$ vs $V_{\text{horiz}} = 1.0\,v_h$ | Vertical descent enters VRS thrust-loss trough near $V_c/v_h \approx -1.0$ with roughness $> 0$; forward speed $V_{\text{horiz}} = v_h$ exits VRS cleanly | Leishman (2006) §2.10; Johnson (2013) §3.1 | `≤ 5%` vs empirical curve | **CI** |
| **AERO-08** | **Piston helicopter autorotation** | $620\text{ kg}$ helicopter at $150\text{ m}$ AGL, engine cut at $t = 0$, collective lowered to $2^\circ$, flared at $15\text{ m}$ | Freewheel disconnects; **in forward-flight autorotation at about 60–65 kt**, steady descent $V_c \in [-7.5, -10.5]\text{ m/s}$ with rotor RPM holding $90\text{–}110\,\%$ nominal; flare arrests sink rate to $< 2.0\text{ m/s}$. (A vertical autorotation descends at about 1.75–1.9 $v_h$, roughly 13–14 m/s for this rotor, outside the band; the case states its speed.) | Leishman (2006) ch. 5; Prouty (1995) | Steady RPM & sink in band | **Gate** |
| **AERO-09** | **Fan + radiator $\varepsilon$-NTU thermal loop** | $550\text{ mm}$ fan at $2\,200\text{ rpm}$ + core ($UA = 2\,500\text{ W/K}$) + `kn-net-heat` (`THM-01`) | Affinity-law $\dot{m}_{\text{air}} = 1.80\text{ kg/s}$ yields $\dot{Q} = 77.04\text{ kW}$, $T_{\text{cool,out}} = 71.92\,^\circ\text{C}$; halving fan speed halves flow & cuts torque $4\times$ | Incropera & DeWitt (2011) eq. 11.32; ASHRAE ch. 21 | `≤ 1%` heat & affinity ratios | **CI** |
| **AERO-11** | **Tail rotor in edgewise flow** | 2-blade tail rotor at 267 rad/s, μ = 0.25 | Mean thrust from multiblade coordinates | 48 kHz reference of the same model | `≤ 2 %` | **CI** |
| **AERO-12** | **No step split from rotors** | Helicopter in hover, propeller aircraft and boat at full throttle in the same world as stress scene A | Profile `world: substeps` | Base substep count | Exact | **CI** |
| **AERO-13** | **Lifting line after a gust** | AR 7.5 wing, 2° gust | Strip circulation after one step | Direct solution | `≤ 0.2 %` | **CI** |
| **AERO-14** | **Galloping** | Iced square section on a spring, `dC_L/dα + C_D < 0` | Onset wind speed of the limit cycle | Den Hartog criterion | `≤ 10 %` | **CI** |
| **AERO-10** | **Control surface hinge moment & icing** | Plain flap $E = 0.25$, $\delta = 15^\circ$, $V = 50\text{ m/s}$; glaze icing $10\text{ min}$ at $\text{LWC} = 0.5\text{ g/m}^3, -5\,^\circ\text{C}$ | Hinge moment $M_h$ matches thin-airfoil formula; icing raises $C_{d0}$ by $\ge 50\,\%$ and lowers $C_{l,\max}$ by $15\text{–}30\,\%$ | Etkin & Reid (1996); Bragg (1982) | `≤ 3%` $M_h$; icing in band | **CI** |

### 7.2 Edge cases

- **Zero airspeed & zero rotor RPM ($V = 0, \Omega = 0$):** All denominators guard with smooth quadratic floors
  ($\sqrt{V^2 + \epsilon^2}$, $\Omega_{\min} = 0.05\text{ rad/s}$ in Pitt–Peters dimensionless time) so stopped rotors
  and stationary vehicles produce exact zero force and zero NaN.
- **Backward / tumbling flight ($|\alpha| \to 180^\circ$):** $360^\circ$ Viterna–Corrigan polars and $0.25 c \to 0.75 c$
  centre-of-pressure shift keep tumbling aircraft, tail-slides and spinning debris physically stable.
- **Broken blade / asymmetric rotor:** If one blade strikes an obstacle and breaks off (`kn-structure`), the remaining
  blade(s) keep computing real BEMT forces and centrifugal imbalance $m_b r_{\text{cg}} \Omega^2$ — violently shaking
  the mast and tearing the hub off if not shut down!

  As built (decision §588): `State::cut` ends a blade short. What is left lifts out to its end, flaps with `l³` of the
  inertia and pulls the hub by `1.5 I l² Ω² / R`; whole blades cancel. `RotorMount::strike` sweeps the blades over each
  step against the world's bodies and the ground (`World::first_swept`), trades the blow as a hinged rod and a free
  body, and breaks a blade that must take more than its section can bend through; the broken length flies off as a body
  (`Piece`). `RotorMount::cut` breaks one outright.
- **Supersonic tip speeds ($M_{\text{tip}} \to 1.0$):** Prandtl–Glauert clamps at $M = 0.82$ while Korn wave-drag rises
  sharply, naturally absorbing engine power and limiting runaway tip speed; the builder warns players if rated tip speed
  exceeds $M = 0.85$ (`docs/catalogue/aero.md`).
- **Fan stall / reversed ram flow:** At highway speed with a stopped electric fan, ram air windmills the fan in the
  forward direction (low negative torque) rather than stalling the quadratic equilibrium solver.

---

## 8. References

- Abbott, I. H., & von Doenhoff, A. E. (1959). *Theory of Wing Sections*. Dover Publications. ISBN `978-0-486-60586-9`.
- Ahmed, S. R., Ramm, G., & Faltin, G. (1984). Some salient features of the time-averaged ground vehicle wake. *SAE Technical Paper* 840300.
- ASHRAE (2020). *ASHRAE Handbook — HVAC Systems and Equipment*, Chapter 21 (Fans).
- Bragg, M. B. (1982). Rime ice accretion and its effect on airfoil performance. *NASA CR-165599*.
- Cheeseman, I. C., & Bennett, W. E. (1955). The effect of the ground on a helicopter rotor in forward flight. *ARC R&M 3021*.
- Eck, B. (1973). *Fans: Design and Operation of Centrifugal, Axial-Flow and Cross-Flow Fans*. Pergamon Press.
- Etkin, B., & Reid, L. D. (1996). *Dynamics of Flight: Stability and Control* (3rd ed.). Wiley. ISBN `978-0-471-03418-6`.
- Glauert, H. (1927). Theoretical relationships for an aerofoil with hinged flap. *ARC R&M 1095*.
- Hoerner, S. F. (1965). *Fluid-Dynamic Drag*. Hoerner Fluid Dynamics.
- Incropera, F. P., DeWitt, D. P., Bergman, T. L., & Lavine, A. S. (2011). *Fundamentals of Heat and Mass Transfer* (7th ed.). Wiley.
- Johnson, W. (2013). *Rotorcraft Aeromechanics*. Cambridge University Press. ISBN `978-1-107-02807-4`.
- Katz, J. (1995). *Race Car Aerodynamics*. Bentley Publishers. ISBN `978-0-8376-0142-7`.
- Katz, J., & Plotkin, A. (2001). *Low-Speed Aerodynamics* (2nd ed.). Cambridge University Press. ISBN `978-0-521-66552-0`.
- Kays, W. M., & London, A. L. (1984). *Compact Heat Exchangers* (3rd ed.). McGraw-Hill.
- Ladson, C. L. (1988). Effects of independent variation of Mach and Reynolds numbers on the low-speed aerodynamic characteristics of the NACA 0012 airfoil section. *NASA TM-4074*.
- Leishman, J. G. (2006). *Principles of Helicopter Aerodynamics* (2nd ed.). Cambridge University Press. ISBN `978-0-521-85860-1`.
- Mason, W. H. (1990). Analytic models for technology integration in aircraft design. *AIAA Paper 90-3262*.
- Montgomerie, B. (2004). *Methods for Root Effects, Tip Effects and Extending the Angle of Attack Range to ±180°, with Application to Aerodynamics for Blades on Wind Turbines and Propellers*. FOI-R-1305-SE.
- Peters, D. A., & HaQuang, N. (1988). Dynamic inflow for practical applications. *Journal of the American Helicopter Society*, 33(4), 64–68.
- Phillips, W. F. (2010). *Mechanics of Flight* (2nd ed.). Wiley. ISBN `978-0-470-53975-0`.
- Pitt, D. M., & Peters, D. A. (1981). Theoretical prediction of dynamic-inflow derivatives. *Vertica*, 5(1), 21–34.
- Prouty, R. W. (1995). *Helicopter Performance, Stability, and Control*. Krieger. ISBN `978-1-57524-209-5`.
- Raymer, D. P. (2018). *Aircraft Design: A Conceptual Approach* (6th ed.). AIAA. ISBN `978-1-62410-490-9`.
- Schlichting, H., & Gersten, K. (2017). *Boundary-Layer Theory* (9th ed.). Springer. ISBN `978-3-662-52917-1`.
- Viterna, L. A., & Corrigan, R. D. (1982). Fixed pitch rotor performance of large horizontal axis wind turbines. *NASA CP-2230*.
- Wieselsberger, C. (1921). Wing resistance near the ground. *NACA TM-77*.
- Caradonna, F. X., & Tung, C. (1981). Experimental and analytical studies of a model helicopter rotor in hover. NASA TM-81232; also 6th European Rotorcraft Forum (1980), paper 25.
- Den Hartog, J. P. (1956). *Mechanical Vibrations* (4th ed.). McGraw-Hill.
- Parkinson, G. V., & Smith, J. D. (1964). The square prism as an aeroelastic non-linear oscillator. *Quarterly
  Journal of Mechanics and Applied Mathematics*, 17.
- Hayden, J. S. (1976). The effect of the ground on helicopter hovering power required. *AHS 32nd Annual Forum*.
- ISO 4302:2016. *Cranes — Wind load assessment*. EN 13001-2:2014. *Crane safety — General design — Part 2: Load actions*.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, corrections 3–10 and 12). Costs are that
report's estimates; prototype results are against fine-step references of the same models; none is measured in the real
core.
- §6.1: the aerodynamic Jacobian split, symmetric positive part implicit, the rest explicit, so galloping, stall
  flutter, spin autorotation and VRS roughness survive (correction 3); AERO-14 added.
- §2.1: the lifting line by a direct factored solve (correction 4); AERO-13.
- §4.1: the spinning assembly as one axisymmetric, unread leaf; no rotating swashplate, pitch-link or blade bodies;
  blade strike by a swept-disc query; the 2/rev moment explicit (correction 5); AERO-12.
- §4.2, §4.4: main rotors at the mid-step azimuth; tail rotors and propellers in multiblade coordinates (correction 6);
  AERO-11.
- §4.2, §7.1: tip loss in the momentum balance; measured thrust and power cases; plain BEMT +26 % on measured thrust
  (correction 7); AERO-04b, AERO-04c.
- AERO-06's time constant with the blades' feedback (correction 8); AERO-05 and §4.6, Hayden instead of the singular
  formula (correction 9); AERO-08's forward speed stated (correction 10); §4.5 the VRS curve's `κ` stated.
- §1.1: lattice booms by ISO 4302 section solidity at ≤ 12 wind stations (correction 12).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` S3): §7.1's heading covers AERO-01 to AERO-14,
with AERO-04b and AERO-04c: 16 cases, 15 CI and 1 Gate (AERO-08).
