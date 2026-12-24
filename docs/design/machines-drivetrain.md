# Drivetrain, gearboxes, clutches, converters and PTOs design

Detailed physical specification for Kinetic's mechanical power-transmission core (`kn-drivetrain`, Phase 1e; plan
sections 5.1, 14.1, 14.2, 17.6, 17.6a, 23.1 and 24; catalogues [`docs/catalogue/gearboxes.md`](../catalogue/gearboxes.md),
[`docs/catalogue/drivetrain.md`](../catalogue/drivetrain.md), [`docs/catalogue/pto.md`](../catalogue/pto.md) and
[`docs/catalogue/coverage-machines.md`](../catalogue/coverage-machines.md)).

See [`machines.md`](machines.md) for the master machines architecture, Featherstone shaft and `kn-net` coupling
pipeline, monster scenes and budgets, determinism rules, crate layers and lab benches.

**Clean-room rule:** Every kinematic relation, efficiency model and standard reference below comes from published
automotive/machinery transmission textbooks and standards (Naunheimer et al., Renius, Shigley, Gillespie, Wilson &
Sadler, Kotwicki, ISO 54, ISO 500, ISO 5673, ISO 6336, ISO 14179, SAE J617/J620/J704). Nothing is derived from any
other game.

---

## 1. Zero-magic power-flow principle and shaft DOF architecture

Plan §14.1 and §14.2 forbid implied drivelines: torque reaches a wheel, track sprocket, propeller, rotor, hydraulic
pump, generator or PTO implement **only** through placed parts connected by valid mechanical ports (`M-FLANGE`,
`M-SPLINE`, `M-KEY`, `M-GEAR`, `M-BELT`, `M-CHAIN`). Every shaft, gear, belt, chain and differential visibly turns at
its real solver angle and speed.

### 1.1 How a driveline maps into `kn-physics` Featherstone trees

Every rotating shaft segment in a vehicle is a **1-DOF revolute child link** (`JointKind::Hinge`) mounted to its
housing body (engine block, gearbox case, axle housing, implement frame) inside the vehicle's Featherstone articulated
tree, carrying its real axial moment of inertia `J_shaft` (from geometry and steel/aluminium/carbon material):
- **Reaction torques are automatic:** Because each shaft's hinge is parented to its casing body, Featherstone's
  articulated-body algorithm automatically transmits equal-and-opposite reaction torque to the gearbox mounts, axle
  tubes (authentic live-axle torque twist and anti-squat!) and chassis frame with zero extra code.
- **Zero-drift gear, belt, chain and planetary constraints:** `kn-physics` already solves exact multi-joint ratio
  couplings `CouplingDesc` (`Σ r_k q̇_k = 0`) in its symmetric LDLᵀ active-set block and projects tooth phase to zero
  error (`docs/decisions.md` #2; `MECH-03` holds `-1/27` and `270.000 N·m` against a stop).
- **Minimal DOF count per gearbox:** Inside a gearbox housing, gears that are currently **unengaged** (idling on needle
  bearings) are updated analytically by `kn-drivetrain` for cutaway rendering and churning drag rather than adding
  unused rigid bodies. Only the **active torque-carrying shaft DOFs** (input shaft, layshaft/countershafts, output
  shaft, planetary carriers/rings/suns when dynamically independent, and PTO shafts) exist as Featherstone hinges —
  keeping a complete 18F/6R tractor or 16-speed truck driveline to `~6–10` shaft DOFs. Those cost **~8–24 µs a step**
  at the measured 0.78–1.7 µs a link, before their rows (estimate; `machines.md` §5 has what a whole driveline costs).
- **Every rotating shaft is a leaf axisymmetric hinge, coupled only by rows** (pre-validation 2026-12-12). Today's core
  cuts a tree's free motion into Runge-Kutta microsteps, and splits the **whole world's** substeps up to 16×
  (`step.rs` `MAX_TURN`, `MAX_SPLIT`), whenever any joint turns faster than 0.05 rad a step (12 rad/s). A hinge is
  exempt (`Link::spins_on_its_axis`) only if it is a **leaf**, its child is **axisymmetric** about the hinge axis, and
  its body is **touched by no contact, loop joint or rope**; coupling rows do not count. So every crank, flywheel,
  gearbox shaft, prop shaft, PTO shaft, pump rotor and generator rotor is a leaf hinge on its housing, joined to the
  next shaft only by ratio rows. A prop shaft on two U-joints built as bodies (loop joints) spins at up to 300 rad/s
  and would split the world 16×; U-joints and CV joints are therefore **ratio rows** (§5.1). The reciprocating
  unbalance goes onto the block as a force, never into the crank's inertia. A profile counter proves that no driveline
  shaft splits a step (§6.2, DT-08).

---

## 2. Clutches, freewheels and torque limiters (chatter-free stick-slip at 240 Hz)

### 2.1 Why explicit clutch friction chatters, and the active-set solution

A dry or wet clutch joins an input shaft (`ω_in`) and an output shaft (`ω_out`). With typical flywheel/gearbox
inertias (`J_eq ≈ 0.05–0.3 kg·m²`) and clutch torque capacities of `500–3,500 N·m`, an explicit torque
`τ = −τ_cap · sign(ω_in − ω_out)` reverses `Δω` in `< 0.2 ms` — **20× shorter** than `Δt = 4.167 ms` at 240 Hz —
causing violent sawtooth chatter and engine idle instability.

Kinetic solves **every** friction clutch, wet clutch pack, synchroniser cone, brake band and slip limiter inside
`kn-constraint`'s existing exact LDLᵀ active-set block solver (the same `ExternalRow::Bounded` mechanism used for
wheel brakes and tyre stiction in [`tyres-tracks-rail.md` §3](tyres-tracks-rail.md#3-low-speed-and-stiction)):

```text
Constraint velocity:   J_clutch · q̇ = ω_in − ω_out = 0
Impulse bounds:        λ_clutch ∈ [−τ_cap · h, +τ_cap · h]
```

- **Exact lock-up:** Whenever the torque needed to maintain `ω_in = ω_out` satisfies `|τ_req| ≤ τ_cap,static`, the
  active-set solver clamps `ω_in − ω_out = 0.0 rad/s` in a single step with zero chatter, zero artificial compliance,
  and exact torque transfer.
- **Clean breakaway & slip:** When `|τ_req| > τ_cap`, `λ_clutch` saturates cleanly at `±τ_cap,kin · h`, dissipating
  exact slip power `P_slip = |λ_clutch / h| · |ω_in − ω_out|` directly into the clutch thermal node (`kn-net-heat`).
- **One friction curve for sticking and slipping** (pre-validation 2026-12-12): the cap follows the Stribeck law
  `μ(ω_rel) = μ_kin + (μ_static − μ_kin) exp(−|ω_rel| / ω_s)` (with `ω_s ≈ 2 rad/s` for smooth organic facings,
  sharper `0.4 rad/s` for ceramic-metallic buttons), and a stuck clutch holds `μ(0)` of the **same** curve. The first
  version also had a separate 1-bit memory with its own static factor (`1.08–1.15 × μ_kin`), so the design had two
  "static" frictions that disagreed; the separate factor is deleted. The 1-bit `sticking` state stays only to report
  the state and choose the row's active set.
- **The scale that tells sticking from creep is one number a step.** Whether a part counts as stuck is judged
  against the fastest shaft in the whole driveline, so that the solver's own rounding in the rates it solves
  together is not read as slip. That scale belongs to the driveline and the step, not to the part, so it is
  worked out once when the step's motion is made and every part reads the same number (decision §1414).
- **The slipping cap is taken from the end-of-step slip inside the row solve** (the bound settable from the current
  iterate, `consistency.md` §2), not from the slip at the step start.
- **Judder does not emerge by itself at 240 Hz.** In the prototype (a clutch creeping at 1.5 rad/s of slip up a grade
  into a 4 kN·m/rad half-shaft), the 24 kHz reference reached a physical **158 mrad stick-slip limit cycle at 5.0 Hz**;
  at 240 Hz the first design's constants gave 0.8 mrad and no cycle, one friction curve gave 3.5 mrad, and the cap
  from the end-of-step slip gave **30 mrad at the right 5.0 Hz** (2.4 kHz with that cap: 154 mrad). Breakaway on a
  light disc is a fold faster than the step (runaway time `J/(F r |dμ/dω|)` ≈ 1.4 ms against a 4.2 ms step). So
  judder appears at the right frequency but under-amplitude, which is the honest default; a **local subcycle of the
  clutch row** (its two hinge rates against the block's effective inertia, about 10 substeps) is what full amplitude
  would need, and is not specified yet.
- In the prototype, DT-01 locked up exactly (final speed and slip energy to 5 digits, `|Δω| = 0` after lock-up), and a
  pickup launch with the pedal released over 1 s locked up at 0.796 s (reference 0.798 s) with zero stick/slip flips;
  explicit sign friction instead chattered at 7.2 rad/s (106 sign flips in 0.5 s).

### 2.2 Dry friction clutch (`clutch_friction`) and actuator (`clutch_actuator`)

- **Torque capacity (Shigley §16.5, uniform-wear assumption):**
  ```text
  τ_cap = N_faces · μ(T_face, ω_rel, oil_contam) · F_clamp(x_rel, wear) · r_eff,      r_eff = (r_o + r_i) / 2
  ```
- **Diaphragm spring force curve:** Nonlinear Belleville-washer force `F_clamp(x_rel)` rises to a peak then dips past
  over-centre as the `clutch_actuator` (hydraulic CSC, slave cylinder, truck air-assisted servo, electric screw
  actuator) strokes the release bearing by `x_rel`. As linings wear (`Δh_wear = k_w · E_slip`), the diaphragm shifts
  along its curve (moving the bite point on standard covers; held constant on heavy truck self-adjusting covers until
  adjuster travel runs out).
- **Thermal fade & burning:** Slip energy `P_slip` heats the pressure plate and friction disc (`kn-net-heat` 2-node
  plate/ambient model). Organic facings fade sharply above `250 °C` (smoking and smelling burnt); ceramic-metallic
  buttons hold to `450 °C` but accelerate flywheel wear.
- **Built (`decisions.md` §594):** `clutch::{Cover, Diaphragm, Cushion, Release}` (Almen–László's curve against the disc's cushion) and
  `kn_couple_machines::DryClutch`, which heats two layered iron faces with the slip and gives the clutch back its faded, glazed and worn
  friction. The iron is ten layers a side in place of the 2-node model: the face runs hundreds of kelvin over its plate in a long slip.
- **Torsional hub damper:** Two-stage compliant spring-damper (`Compliance` + idle pre-damper stage) between driven
  plate and spline hub isolates engine firing pulses from gearbox rattle. Built (`shaft::HubDamper`, `decisions.md` §613).

### 2.3 Wet multi-plate clutch (`clutch_wet`), freewheel (`clutch_overrunning`) and limiters (`torque_limiter`)

- **Wet multi-plate clutch (`clutch_wet`):** Used standalone (4×4 coupling, hybrid disconnect, PTO clutch) and inside
  `gearbox_planetary_auto`, `gearbox_powershift` and `differential` LSDs:
  ```text
  F_clamp = max(0, p_apply · A_piston − F_return − F_centrifugal(ω))
  τ_cap   = N_faces · μ_wet(T_oil, ω_rel) · F_clamp · r_eff
  ```
  where `p_apply` comes directly from the hydraulic valve body (`kn-net-fluid`), so low/hot oil or a jammed solenoid
  reduces `τ_cap` and burns clutch packs (a powershift's packs on `GearOil`'s pressure and viscosity, `decisions.md` §704)! When open (`F_clamp = 0`), Petroff hydrodynamic oil shear imposes cold drag
  torque `τ_drag = N_faces · μ_oil(T_oil) · (π (r_o⁴ − r_i⁴) / (2 h_gap)) · (ω_in − ω_out)`, carried by a **symmetric
  damper row** between the two shafts (a compliant row with zero stiffness), because a port drive's damping is diagonal
  only and cannot carry the cross term (§3.1).
- **Overrunning freewheel (`clutch_overrunning`):** Emits a **unilateral velocity constraint row**
  (`ExternalRow::Unilateral`): `ω_in − ω_out ≤ 0` (`λ ≥ 0`) for forward drive (or reversed for opposite handedness).
  Drives rigidly in one direction, freewheels freely in the other (helicopter autorotation, mower rotor run-down,
  starter pinion overrun, torque-converter stator lock).
- **Torque limiters (`torque_limiter`):**
  - *Shear bolt:* Rigid coupling until `|τ| > τ_shear = n_bolts · τ_u(grade) · A_s · r_bolt`, then permanently
    releases (`τ_cap = 0`) until a replacement bolt insert is fitted.
  - *Friction slip clutch:* Spring-preloaded `clutch_friction` (seizes solid if rusted over winter until freed!).
  - *Cam / ratchet automatic clutch:* Releases cleanly when `|τ| > τ_set` and re-engages only after `ω_in` drops below
    re-engagement threshold (or pulses ratcheting torque every cam lobe).
  - Built: `ShearBolt`, `SlipClutch` with its heat and its rust, `CamClutch` (`decisions.md` §704), on bench 4's PTO.

---

## 3. Hydrodynamic torque converters and retarders

### 3.1 Three-element torque converter (`torque_converter`)

Following Kotwicki (1982, SAE 820393) and Naunheimer et al. (2011, ch. 4), a converter of torus diameter `D` has speed
ratio `SR = ω_t / max(|ω_p|, ω_floor)` (`ω_p` pump/impeller speed, `ω_t` turbine speed):

```text
Capacity factor:   K(SR)  = ω_p / √(τ_p / ρ_rel)          (or inverse λ_p(SR) = τ_p / (ρ_oil · ω_p² · D⁵))
Pump torque:       τ_p    = −ρ_oil · λ_p(SR) · ω_p · |ω_p| · D⁵    (applied to impeller shaft; brakes engine)
Turbine torque:    τ_t    = +TR(SR) · (−τ_p)                       (applied to turbine shaft; drives gearbox)
Stator reaction:   τ_st   = −(τ_p + τ_t)                           (absorbed by gearbox housing via stator freewheel)
```

- **Geometric similarity (`D⁵`):** Stretching `D` in 1 mm steps (`drivetrain.md`) scales torque capacity naturally with
  `D⁵` using dimensionless curves `(λ_p(SR), TR(SR))` parameterised by stall torque ratio `TR_0 ∈ [1.6, 3.0]` and
  coupling point `SR_c ∈ [0.80, 0.90]` (where `TR(SR_c) = 1.0`, the stator one-way clutch unlocks, and the unit
  transitions smoothly to a `1:1` fluid coupling; for `SR > 1.0` coasting/engine braking, `λ_p` reverses sign smoothly).
- **Implicit 240 Hz stability:** Because `∂τ_p/∂ω_p` and `∂τ_t/∂ω_t` are large at high speed and low turbine inertia,
  `kn-drivetrain` computes the exact 2×2 velocity Jacobian `C_tc = −∂(τ_p, τ_t)/∂(ω_p, ω_t)`. **It must be a coupled
  damper row, not per-joint drives** (pre-validation 2026-12-12): a joint drive's damping is diagonal, so the cross
  terms go explicit, and near coupling (about 4 N·m·s/rad between a 0.8 kg·m² pump and a 0.06 kg·m² turbine) the
  torques failed to balance by 22 N·m at 240 Hz and 0.3 J left the books. The Jacobian is not symmetric, so it is
  split: a **symmetric damper row** `c_pt (ω_p − ω_t)` (a compliant row with zero stiffness), diagonal drive damping
  for the remainder, and the stator reaction as an explicit torque to the housing. With the row the torques balance
  exactly and match a 24 kHz reference to 3 decimals. The same applies to viscous fan clutches, viscous LSDs (§5.2) and
  wet-clutch drag (§2.3).
- **Lock-up clutch:** Parallel `clutch_wet` bounded row across `(ω_p, ω_t)` driven by transmission oil pressure,
  eliminating slip loss in highway cruise and wheel-loader load-and-carry (`coverage-machines.md`). Built 2026-12-22
  (`converter::LockUp`, decisions §700): shut past the coupling point above a least turbine speed, open under a lower
  one and while the box shifts, its pressure never more than the oil's supply.
- **Heat into oil:** `P_heat = (−τ_p) ω_p − τ_t ω_t ≥ 0` injects directly into the transmission oil `HeatSource` in
  `kn-net-heat`; prolonged converter stall cooks transmission fluid quickly without an oil cooler. Built 2026-12-22 as
  one lump with its own exact step, no network needed (`kn_couple_machines::GearOil`, §700): it thins until its pump
  loses the pressure the clutches live on, and it oxidises.

### 3.2 Hydrodynamic & electromagnetic retarders (`retarder`)

- **Hydrodynamic retarder:** Braking torque `τ_ret = −u_fill · ρ_oil · c_ret · D_ret⁵ · ω |ω|` (capped at rated
  `1–4 kN·m`), pumping `|τ_ret ω|` into the engine coolant circuit via `heat_exchanger_liquid`; fades when coolant
  overheats (`coverage-machines.md` ADT swap 2).
- **Eddy-current retarder:** Torque `τ_ret = −u_exc² · τ_max · (2 (ω/ω_k) / (1 + (ω/ω_k)²))` (Schieber/Wouterse
  induction-brake peak curve), drawing real excitation current from the 24 V `kn-net-dc` bus and rejecting heat to air
  (rotor glows red on sustained descents). Built on the bench's truck, its rotor's heat moving its peak (`docs/decisions.md` §707).

---

## 4. The four stepped gearbox families, CVT and hydrostatic drives

Every gearbox generates whole gear tooth counts `(z_1, z_2)` at real ISO 54 modules to match requested ratios, computes
real gear mesh losses `η_mesh` (ISO 14179 / Ohlendorf: `~98.5–99.2%` per spur/helical stage, `~97%` bevel/hypoid) plus
temperature-dependent oil churning torque `τ_churn(ω, μ_oil(T_oil))`, and checks instantaneous tooth load against
ISO 6336 bending/shock limits so abuse snaps teeth.

**Built** (`docs/decisions.md` §1078): `kn_drivetrain::bath::Inners` keeps the shafts' own heat, so a box without oil scuffs
its teeth (Blok's flash temperature) and welds a bearing while its case stays cool.

### 4.1 `gearbox_layshaft` (Manual synchromesh, dog box, DCT, transaxle)

- **Topology:** Input shaft (`ω_in`), countershaft (`ω_cs = −(z_1/z_2) ω_in`), output shaft (`ω_out`). Each gear `g`
  has ratio `i_g = ω_in / ω_out`.
- **Borg–Warner cone synchroniser (manual):** Shifting into gear `g` applies shift-fork force `F_fork` onto the brass
  synchroniser cone, emitting a `ExternalRow::Bounded` row between `ω_in` and `i_g ω_out` with torque capacity
  `τ_sync = F_fork · μ_cone · r_cone / sin(α_cone)`. While `|ω_in − i_g ω_out| > ω_index`, the blocker ring balks
  engagement (preventing dog engagement while syncing the input shaft + clutch disc inertia). Once speed matches
  (`|Δω| ≤ ω_index`), the dog sleeve slides home and replaces the friction row with an exact rigid `CouplingDesc`
  `[(in, 1), (out, −i_g)]`. Rushing a shift or worn cones bypasses balking → audible dog clash, impulsive torque spike
  and tooth wear! Built (`decisions.md` §595): `Tooth`, `BoxStrength` and `SynchroBox::force`.
- **Dual-Clutch Transmission (DCT):** Two concentric input shafts (`odd` and `even`), each with its own `clutch_wet`
  or `clutch_friction` bounded row to the flywheel. Preselecting the next gear engages the unloaded shaft's rigid
  `CouplingDesc` ahead of time; shifting ramps `τ_cap,off → 0` while ramping `τ_cap,on → τ_full` over `100–250 ms` for
  seamless torque hand-off with zero power interruption.

**As built** (`decisions.md` §1147): teeth pit by ISO 6336-2 before they break, the truck's box leaks past its output seal as its wheels throw the oil,
and each of the car's packs has a solenoid that can jam and a cylinder that can leak.

### 4.2 `gearbox_planetary_auto` (Road automatic transmissions)

Built from 2 to 4 coupled Ravigneaux / Simpson / Lepelletier planetary gearsets (Naunheimer et al. ch. 5):
- Each planetary gearset obeys the **Willis equation** implemented natively as a single 3-term `CouplingDesc` in
  `kn-physics`:
  ```text
  ω_sun + k · ω_ring − (1 + k) · ω_carrier = 0,       k = z_ring / z_sun > 1
  ```
- Shifting clutches (`C_1..C_m`) and grounded reaction brakes (`B_1..B_n`) are `clutch_wet` bounded rows driven by
  transmission valve-body solenoid pressures (`kn-net-fluid`). Each gear closes the exact real subset of 2 or 3
  elements (e.g., 10-speed light-truck preset: 4 planetary sets, 6 elements, 4 engaged per gear); clutch-to-clutch
  pressure overlap set by the TCU program controls shift smoothness, flare (under-overlap) or tie-up (over-overlap)!
- Built: `Automatic`, Lepelletier's six speeds on five packs, and on bench 4 a car that takes it, a twin clutch or a belt
  (`docs/decisions.md` §709).
- **Parking pawl:** Unilateral/rigid lock row on the output shaft engaged only below `|v| < 0.5 m/s` (ratchets above).

### 4.3 `gearbox_compound` (Heavy truck splitter + main + range, 9–18 speeds)

Three cascaded mechanical stages in one case (`gearboxes.md`; Naunheimer et al. ch. 5):
1. **Front splitter (2 speeds, `~1.20:1`):** Pneumatic cylinder preselected on gear knob; shifts only when driveline
   torque drops near zero (clutch dip or AMT engine torque cut, `~0.15–0.30 s`).
2. **Main section (3–6 speeds, single or twin countershaft):** Synchromesh or non-synchronised dog clutches. On
   non-synchronised boxes, dogs engage only within `|ω_in − i_g ω_out| < ω_dog` — requiring double-declutching / rev
   matching by the driver or AMT engine-speed control + countershaft **clutch brake** (small `ExternalRow::Bounded`
   inertia brake on input shaft applied at bottom of clutch pedal travel).
3. **Rear range section (planetary 2-speed, `~3.8–4.5:1`):** Pneumatic cylinder with a **mechanical neutral interlock**
   — the range valve cannot pressurise while any main-section dog is engaged. Low air pressure (`< 5.5 bar` from
   `kn-net-fluid` pneumatic circuit) leaves splitter and range stuck in their current section.

Built: `CompoundBox`, and on bench 4 a 40 t truck with a clutch brake and an automated box's controller (`docs/decisions.md`
§708).

### 4.4 `gearbox_powershift` (Machine & farm tractor powershift transmissions)

Includes **both** converter-fed construction powershifts (4F/3R wheel loader, 6F/3R backhoe, 8F/4R ADT, 3F/3R
planetary dozer) and the owner-confirmed **18F/6R farm tractor full powershift** (`coverage-machines.md`, no torque
converter):
- **Tractor 18F/6R full powershift:** Direct flywheel + torsional damper (`flexible_coupling`) into wet multi-plate
  power-shuttle packs (`Forward` / `Reverse`) + 3×6 (or 4-range × group) wet multi-plate powershift clutch packs.
  - **No torque converter:** Zero steady-state hydrodynamic slip during ploughing and PTO field work (`η ≈ 89–92%`
    mechanical, matching Renius 2020 ch. 6).
  - **Launch & inching:** Modulated master/shuttle wet clutch launches from rest smoothly and responds to the cab
    inching pedal so the operator can hold high engine rpm for front-loader hydraulics while creeping at `0.2 km/h`,
    rejecting real slip heat into the shared 60 L transmission hydraulic sump.
  - **Under-load shifting & shuttle reversals:** Overlapping wet clutch pressure profiles shift all 18 forward and 6
    reverse ratios without breaking drawbar pull; high-load forward-to-reverse shuttles dump real kinetic energy into
    the shuttle packs as oil heat.

### 4.5 `gearbox_cvt`, `hydrostatic_transmission` and `gearbox_power_split`

- **Belt/chain CVT (`gearbox_cvt`):** Variable ratio `i(t) ∈ [i_min, i_max]` modelled as a continuously updated
  `CouplingDesc` `[(in, 1), (out, −i(t))]` capped in torque by clamping friction `τ_max = 2 μ_belt F_clamp r_p / cos(α_sheave)`
  (slipping and scoring pulleys if overloaded or if clamping pressure falls). It loses a share of its input; built, and on
  bench 4's car (§709).
- **Integrated hydrostatic (`hydrostatic_transmission`):** Compact internal closed-loop `kn-net-fluid` circuit
  (variable swash-plate axial-piston pump + fixed/variable motor + charge pump + cross-port reliefs + towing bypass
  valve), reusing the exact validated `kn-net-fluid` pump/motor equations (`HYD-05`, Merritt §3.10).
- **Tractor power-split CVT (`gearbox_power_split`, Renius 2020 ch. 6):** Hydro-mechanical parallel power split:
  - Engine drives a planetary summation gearset's carrier (or ring) mechanically while also driving a variable
    hydrostatic pump–motor pair connected to the sun gear; wet range clutches switch across 2–4 mechanical ranges.
  - **Efficiency signature:** Peaks (`~90–93%`) at full-mechanical range-transition points where hydrostatic flow passes
    through zero, dipping (`~82–86%`) mid-range where hydrostatic power circulates; provides **active standstill** on a
    hill by holding zero output speed with opposing hydrostatic torque (`Q_leak` heats oil if held long on steep slopes).

**As built** (`decisions.md` §1147): a belt that slips past 2 % scores its pulleys, which then hold less.

---

## 5. Shafts, universal/CV joints, differentials, transfer cases and PTOs

### 5.1 Torsional compliance, backlash and Hooke's universal joints

- **Torsional compliance (`shaft`, `flexible_coupling`, dual-mass `flywheel`):**
  Long prop shafts, axle half-shafts, elastomeric discs and dual-mass flywheels carry finite torsional stiffness
  `K_t = G J_p / L` (`J_p = (π/32)(d_o⁴ − d_i⁴)`) and structural damping `c_t = 2 ζ √(K_t J_eq)` (`ζ ≈ 0.03–0.08`), plus
  angular **backlash** `±δ_bl / 2` (spline/gear clearance, `0.002–0.02 rad`, plan §17.6a).
  - *Stability at 240 Hz:* Where natural frequency `ω_n = √(K_t / J_eq)` satisfies `ω_n Δt ≤ 0.6` (`f_n ≤ 23 Hz`, e.g.,
    dual-mass flywheel, rubber flex disc, long tractor half-shafts), the shaft connects two independent Featherstone
    hinges via an implicit compliant spring-damper + deadband backlash row (`ExternalRow::Compliant` / `Unilateral`
    gap stops at `±δ_bl/2`) — capturing authentic driveline shuffle, lash clunk on tip-in/tip-out, and torsional
    resonance!
  - Where a short rigid shaft has `ω_n Δt > 0.6`, its compliance is either folded into the nearest compliant stage or
    solved as a rigid `CouplingDesc` with static twist readout `Δθ = τ / K_t` for stress/yield checks (`kn-structure`),
    so short stub shafts never trigger substep splitting. The pre-validation confirmed it: an input stub shaft at
    25,000 N·m/rad (`ω_n h` = 4.7) diverges as an explicit spring and stays within 5 % of reference as a soft row; a
    clutch torsion damper at 1,500 N·m/rad (`ω_n h` = 1.16) is stable either way.
  - Backlash is a **deadband with a side bit** (which flank is in contact), part of the row API `consistency.md` §2
    must provide; each lash's side and twist are saved state.
  - **Whirl critical speed:** Builder & runtime check `ω_crit = (π/L)² √(E I / (ρ A))` and warn/vibrate/fail above
    `0.8 ω_crit` if a long shaft lacks a centre bearing. Built: `shaft::{ShaftTube, Whirl}` (§704), on bench 4's truck.
- **Universal joint (`universal_joint`, Hooke's kinematics):** a **variable-ratio coupling row** between the two
  shafts' leaf hinges, never a loop joint between bodies (§1.1). At joint articulation angle `β` (read live from the
  suspension/axle pose), instantaneous shaft speed ratio varies at twice shaft frequency:
  ```text
  ω_2 / ω_1 = cos β / (1 − sin² β · sin² θ_1)
  ```
  Two properly phased U-joints at equal angles `β_1 = β_2` cancel exactly; out-of-phase or unequal angles (e.g., lifted
  suspension without pinion-angle correction, or tight tractor turn on a standard PTO shaft) transmit real `2×` torque
  pulsation and accelerate needle-bearing wear (as built, `kn_wear::WornJoint`, `decisions.md` §1193)! `cv_joint` is a unit-ratio row, maintaining exact `ω_2 / ω_1 = 1` up to
  `47°` articulation.

**As built** (`decisions.md` §1176): the PTO station's shaft bends 25° at the tractor, on a plain joint or on a wide-angle one.

### 5.2 Differentials, transfer cases and final drives

- **Open differential (`differential`):** Exact 3-term `CouplingDesc` `[(left, 1), (right, 1), (carrier, −2)]` with
  bevel/hypoid ring-and-pinion final drive `[(pinion, 1), (carrier, −i_fd)]`. Splits torque 50:50 regardless of wheel
  speed difference.
- **Locking differential:** Parallel `ExternalRow::Bounded` / rigid dog row `ω_left − ω_right = 0` engaged by air
  (`F-AIR`), electric (`E-CONN`) or cable actuator.
- **Limited-slip differentials (LSD):**
  - *Clutch-pack (Salisbury / electronically controlled):* Parallel `ExternalRow::Bounded` friction row across
    `(ω_left, ω_right)` with torque cap `τ_lsd = τ_preload + k_ramp · |τ_carrier|` (plus e-LSD actuator pressure).
  - *Helical / Torsen:* Torque-proportional bounded row `τ_lsd = ((TBR − 1) / (TBR + 1)) · |τ_carrier|` (`TBR ≈ 2.5–4.0`)
    — transmits zero bias if one wheel has zero traction (`τ_carrier = 0`), unless light brake is applied!
  - *Viscous LSD:* A symmetric damper row `τ = c_visc(T_oil) · (ω_left − ω_right)` between the two half-shafts (§3.1).
- **Transfer cases (`transfer_case`):**
  - *Part-time 4×4 (Pickup):* Dog-locked front/rear outputs (`ω_front = ω_rear`) plus planetary low range (`2.64:1`).
    On high-grip tarmac in turns, differing front/rear path lengths wind up the shafts through real shaft torsional
    compliance and tyre brush slip (`drivetrain.md`), producing authentic binding and driveline hop!
  - *Full-time AWD:* Centre differential (3-term `CouplingDesc`, symmetric 50:50 or planetary 40:60) + lock or wet
    coupling.
- **Final drives (`gearbox_fixed`, `gearbox_planetary`):** Single- to three-stage planetary hub reductions (`3:1` to
  `200:1`) with integrated wet brakes (`brake_multidisc`) and real oil-temperature/seal-leak failure modes.

**As built** (`decisions.md` §1147): a planetary centre splits 60:40 by its teeth; the tractor's left final drive is a planetary set in 3.5 L of oil that
a torn seal or a lost plug lets out.

### 5.3 Power take-offs (PTOs)

Every PTO branches off its exact physical shaft in the tree — zero implied power:

| PTO type | Physical take-off shaft | Speed law & engagement | Protection & failure modes |
| --- | --- | --- | --- |
| **Engine-live PTO** (`pto` front/rear) | Engine crankshaft nose or timing gear train | `ω_pto = i_pto ω_eng` whenever engine turns (optional dry/wet clutch) | Independent of vehicle clutch/gearbox; overspeed if engine revs unchecked |
| **Independent tractor PTO** (`pto_tractor` rear ISO 500-1 / front ISO 8759-1) | Direct inner shaft from flywheel bypassing main transmission | Selectable `540 / 540E / 1000 / 1000E rpm` gearsets + modulated `clutch_wet` soft-start + `brake_multidisc` PTO brake | Soft-start ramps heavy baler/mower inertia without stalling engine; implement needs `clutch_overrunning` so rotor doesn't back-drive PTO brake |
| **Transmission / gearbox PTO** (`pto` SAE J704) | Gearbox countershaft | Turns only when main clutch engaged & countershaft turning; constant-mesh (clashes if shifted moving) or hot-shift (`clutch_wet`) | Overspeeding hydraulic pump on high engine rpm cavitates pump |
| **Ground-speed PTO** (`pto_tractor` option) | Downstream of gearbox output / differential pinion | `ω_pto = k_gs · ω_wheel` (fixed revs per metre travelled, reverses in reverse gear) | Synchronises driven-axle trailers and mechanical planters to ground speed |

- **PTO driveline (`pto_driveline`, ISO 5673-1):** Telescoping spline joint (`Slider` + `Hinge` or analytic length check
  between tractor stub and implement input) with two phased Hooke U-joints (or 50°/80° wide-angle CV at tractor end).
  Bottoming out the tube in a sharp hitch lift injects massive axial thrust into both gearbox bearings; over-extending
  separates the shaft; exceeding continuous working angle (`> 25°` cardan) accelerates joint seizure; a missing/unpinned
  ISO 5674 guard leaves the bare turning shaft hazardous to the on-foot player. As built (decision §1236):
  `kn_couple_person::snag`, loose cloth that a part turning under it winds on and pulls until it tears.

---

## 6. Data layout, solver interface and validation

### 6.1 SoA data layout (`DrivetrainBank`)

| Buffer | Contents | Bytes / unit |
| --- | --- | --- |
| `ClutchBank` | `(τ_cap, μ_s, μ_k, F_clamp, x_rel, wear, T_face, sticking, oil_contam, P_slip, joints[2])` | 112 B |
| `ConverterBank` | `(D, TR_0, SR_c, λ_p_coeffs, ω_p, ω_t, τ_p, τ_t, lockup_clutch_id, P_heat)` | 128 B |
| `GearboxBank` | `(kind, gear_now, gear_target, shift_timer, sync_state, ratios[24], η_mesh, T_oil, air_bar, clutch_ids)` | 352 B |
| `TorsionShaftBank` | `(K_t, c_t, δ_bl, θ_twist, τ_limit, ω_crit, joints[2], β_ujoint[2])` | 96 B |

*Memory footprint at 1,000 vehicles (~6,000 clutches, 1,000 gearboxes, 4,000 shafts):* **~1.5 MB**.

### 6.2 Validation cases (tied into `docs/design/validation.md`)

| ID | Description | Reference / Standard | Stated tolerance | Tier |
| --- | --- | --- | --- | --- |
| **`MECH-03`** | 3-stage `27:1` gear train free ratio (`−1/27`) & held stop torque (`270.00 N·m` at `10 N·m` in) | `validation.md` §2.6; Shigley eq. 13-29 | `0.1%` | **CI** |
| **`MECH-07`** | Coupled hydraulic winch (`2,000 kg` on `0.15 m` drum, `20:1` planetary `η = 0.92`, `50 cc` motor, `280 bar` CBV) | `validation.md` §2.6; Merritt §§3.10, 6.6 | `2%` pressure & speed; `< 1 mm/s` hold creep | **Gate** |
| **`DT-01`** | Dry & wet clutch stick-slip launch at 240 Hz: `1000 rpm` flywheel (`J = 0.25`) engaging stationary load (`J = 0.50`, `τ_cap = 300 N·m`) | Shigley §16.5; analytical momentum conservation `ω_f = J_1 ω_0 / (J_1 + J_2)` | `0.1%` final speed & slip energy `½ J_eq ω_0²`; **zero** post-lockup chatter (`|Δω| < 10⁻¹²`) | **CI** |
| **`DT-02`** | Torque converter stall (`SR = 0`, `TR = 2.2`), coupling point (`SR = 0.85`, `TR = 1.0`), `D⁵` scaling & energy balance `P_p = P_t + P_heat` | Kotwicki (1982); Naunheimer ch. 4 | `0.5%` torques & `D⁵` ratio; exact `10⁻¹²` heat conservation | **CI** |
| **`DT-03`** | Planetary Ravigneaux / Willis kinematics (`ω_s + k ω_r = (1+k) ω_c`) & clutch-to-clutch upshift without tie-up or flare | Naunheimer ch. 5; Wilson & Sadler ch. 10 | `0.1%` steady ratios; monotonic output torque during overlap shift | **CI** |
| **`DT-04`** | Heavy compound 16-speed neutral interlock & low-air lockout (`< 5.5 bar`), plus tractor 18F/6R powershift under-load shift | `gearboxes.md`; Renius (2020) ch. 6 | Range blocked while main gear engaged; 18F/6R shift retains `≥ 70%` drawbar pull without stall | **CI** |
| **`DT-05`** | Open, locked, helical (`TBR = 3.0`) and clutch-pack LSD split on split-`μ` (`0.8 / 0.1`) road | Gillespie ch. 2; Naunheimer ch. 7 | Open `50:50` limited by `0.1`; helical `3:1` bias; locker `100%` equal wheel speed | **CI** |
| **`DT-06`** | Shaft torsional compliance (`ω_n = √(K_t / J_eq)`), backlash clunk & Hooke's U-joint `2×` speed ripple at `β = 20°` | Shigley ch. 3; Wilson & Sadler ch. 9 | `0.5%` natural frequency & U-joint peak-to-peak speed ratio `1/cos β − cos β` | **CI** |
| **`DT-08`** | Step split: a pickup at 130 km/h in top gear and a genset at 1,500 rpm | `step.rs` profile counter | World substeps per step equal the settings' count (no driveline shaft splits a step) | **CI** |
| **`DT-09`** | Converter balance every step | Torque and energy balance | `τ_p + τ_t + τ_stator = 0` to `1e-9` relative; `P_heat ≥ 0` | **CI** |
| **`DT-10`** | Clutch judder on a grade into a compliant half-shaft | 2.4 kHz or finer reference of the same model | Stick-slip frequency within 10 %; amplitude reported, not gated, unless a clutch subcycle is built | **CI** |
| **`DT-11`** | 1 s pedal launch, first gear, compliant half-shafts and lash | 2.4 kHz reference (the undamped two-inertia closed form, 2.73 Hz, ignores the engine drive: a range, not a tolerance) | Zero stick/slip flips after lock-up; shuffle frequency within 5 % (prototype 1.88 against 1.85 Hz) | **CI** |
| **`DT-07`** | Independent 540 rpm PTO soft-start of high-inertia baler (`J = 40 kg·m²`), shear-bolt trip at `1,500 N·m` & overrunning run-down | ISO 500-1; ISO 5673-1; Renius ch. 5 | Engages without engine stall; bolt shears within `1%` of `1,500 N·m`; rotor coasts freely when PTO brakes | **CI** |

**As built (decision §391, plan 1.19).** DT-04's 18F/6R under-load step is also checked on the ground:
`kn_stress::machines::field` ploughs loam with a 7.4 t tractor on `GroundTyre`s and ASABE D497.7's mouldboard draft,
the pull read as the hitch spring's force. Up a group at 15.5 kN it keeps 99.9 % of the pull, down 93.1 %, the
engine above 2147 rpm.

**As built (decision §392, plan 1.19).** DT-05 is also checked on tyres: `kn_stress::machines::split` stands a
stalled axle's two 205/55R16s on a road of μ 0.8 and 0.1. The open differential breaks away at 1,026 N of axle
force against 1,001 (2.5 %), the helical splits 2.99:1, the clutch pack's difference is 227.6 N·m against 228.2, and
the locked one turns its wheels as one to 5e-10 rad/s.

**As built (decision §395, plan 1.19).** DT-07 is also checked behind MECH-05's cycle-resolved engine on its
governor (`kn_stress::machines::pto`, bench 4's PTO station): the soft start locks without shearing the bolt at
twelve engagement phases (peak 1,453 N·m), the jam shears it at 1,500.0 N·m, and the braked rotor coasts on its
drag to 1e-4. At the governor's 8 % no-load speed the rotor runs at 583 rpm; set for 540, the engine's firing
pulses at lock-up shear the bolt on about one start in five.

### 6.3 Edge cases

- **Zero-inertia or disconnected output shaft:** Neutral gear leaves the output shaft free (tiny bearing drag only)
  while the input/countershaft remains coupled to the clutch; `kn-physics` handles zero external load cleanly.
- **Simultaneous engagement of two gears in one layshaft box** (buggy controller/shift fork): Mechanical interlock gate
  forbids two shift rails moving simultaneously; if forced in a fuzzer, the over-constrained coupling block detects
  rank deficiency (`decisions.md` #10) and spikes gear tooth stress past ISO 6336 breakage.
- **Shifting from high speed straight into reverse (money shift / shuttle abuse):** Synchro balks (manual) or wet
  shuttle pack slips massively (powershift), dumping kinetic energy into oil heat and protecting against instant NaN
  velocity spikes; mechanical dog force-in shears gear teeth.
- **Part-time 4×4 on dry tarmac:** Torsional wind-up rises smoothly with steering angle until tyre brush slip relieves
  torque — never exploding the constraint solver.

---

## 7. References

- Gillespie, T. D. (1992). *Fundamentals of Vehicle Dynamics*. SAE International. ISBN `978-1-56091-199-9`.
- ISO 54:1996. *Cylindrical gears for general engineering and for heavy engineering — Modules*.
- ISO 500-1:2014 & ISO 8759-1:2018. *Agricultural tractors — Rear-mounted and front-mounted power take-off*.
- ISO 5673-1:2005 & ISO 5674:2004. *Agricultural tractors and machinery — Power take-off drive shafts and guards*.
- ISO 6336-1..3:2019. *Calculation of load capacity of spur and helical gears*.
- Changenet, C., & Velex, P. (2008). Housing influence on churning losses in geared transmissions. *Journal of Mechanical Design* 130(6), 062603.
- ISO/TR 14179-2:2001. *Gears — Thermal capacity — Thermal load-carrying capacity (gear mesh and churning losses)*.
- Kotwicki, A. J. (1982). Dynamic models for torque converter equipped vehicles. *SAE Technical Paper* 820393.
- Naunheimer, H., Bertsche, B., Ryborz, J., & Novak, W. (2011). *Automotive Transmissions: Fundamentals, Selection, Design and Application*, 2nd ed. Springer. ISBN `978-3-642-16213-8`.
- Renius, K. T. (2020). *Fundamentals of Tractor Design*. Springer. ISBN `978-3-030-32803-0`.
- Budynas, R. G., & Nisbett, J. K. (2015). *Shigley's Mechanical Engineering Design*, 10th ed. McGraw-Hill.
- Wilson, C. E., & Sadler, J. P. (2003). *Kinematics and Dynamics of Machinery*, 3rd ed. Prentice Hall.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-machines.md` (§6.4, corrections 9–11). The prototypes stepped the core's way
against fine references; figures are estimates, none measured in the real core.
- §1.1: every rotating shaft a leaf axisymmetric hinge coupled only by rows, or the world's step splits up to 16×; shaft
  DOF cost restated from the measured per-link cost (correction 11).
- §2.1: one Stribeck curve (the separate static factor deleted); the slipping cap from the end-of-step slip; judder's
  measured limit at 240 Hz stated instead of "naturally reproducing" it (correction 9).
- §2.3, §3.1, §5.2: the converter, wet-clutch drag and viscous LSD as symmetric damper rows plus diagonal remainder and
  an explicit stator torque (correction 10).
- §5.1: U-joints as Hooke variable-ratio rows and CV joints as unit-ratio rows (correction 11); lash as a deadband
  with a side bit; the stub-shaft result recorded.
- §6.2: DT-08 to DT-11 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the pre-validation report cited at `docs/research/` (N1); no other finding touches this file.

**As built (decision §483, issue #115).** Retarders (§3.2), the cone synchroniser and DCT (§4.1), the parking pawl
(§4.2) and the part-time transfer case (§5.2) are `kn-drivetrain` parts; the decision lists what of each is not
built (a rushed shift's dog clash, cone wear, DCT launch control, the pawl's release load).
