# Subsystem LOD, statistical world and visual/audio hand-off

Detailed per-subsystem degradation models, exact state conservation rules, statistical route simulation (LOD3 for
10,000 world agents), renderer/audio/flow-view parity hand-off, data layouts and validation cases. Companion to the
master hub [`lod.md`](lod.md) (Phase 1j — step 9 of [`docs/PLAN.md`](../PLAN.md) §17.7).

**Cross-references:** Synthesises the LOD requirements of [`terrain.md`](terrain.md), [`tyres-tracks-rail.md`](tyres-tracks-rail.md),
[`machines.md`](machines.md), [`air-water.md`](air-water.md), [`damage-wear.md`](damage-wear.md), [`weather.md`](weather.md),
and the companion person/crowd design (`docs/design/person*.md`, referenced by name only).

**Clean-room rule:** Every reduced model derives directly from the full physical equations in its domain design doc and
cited public engineering literature. Zero game-derived formulas or GPL tools.

---

## 1. Per-subsystem LOD matrix (LOD0 → LOD3)

Every subsystem degrades monotonically along the shared `SimLod` enum while strictly conserving mass, energy, charge,
fluid volume, wear and damage history:

| Subsystem | **LOD0 (Full, 240 Hz)** | **LOD1 (Reduced, 60 Hz)** | **LOD2 (Lumped, 30 Hz)** | **LOD3 (Statistical, 10 Hz / 1 Hz)** |
| --- | --- | --- | --- | --- |
| **Terrain** (`terrain.md`) | `0.125 m` fine patches (allocated on deformation), lazy loose blocks, McKyes/Culmann digging | `0.125 m` fine patches for active earthmovers; **Macro LOD 0 (`2 m`)** read-only for cruising traffic (zero fine-patch allocation!) | **Macro LOD 0/1 (`2 m / 8 m`)** bilinear elevation + baked fine deltas (`≥ 5 cm` cuts/trenches visible!) + **one lumped Bekker sample per wheel on the macro soil state**, so a far truck in a muddy field still sinks and slips (rigid macro terrain would be *different*, not simpler). Built 2026-12-22: `GroundTyre::prepare_far` (decisions §845) | Route-spline elevation & grade profile $s \mapsto (y(s), \theta_{\text{grade}}(s))$ (zero terrain queries) |
| **Tyres** (`tyres.md`) | 9–16 sample `PatchQuery` enveloping + full anisotropic brush + 3-node thermal + gas law + Bekker rutting | **Single-centre `PatchQuery`** + brush model + 1-node lumped tread/carcass temp + exact gas law & wear | **1D longitudinal/lateral lumped cornering/traction** (exact $C_\kappa, C_\alpha$ & rolling resistance $C_{rr}(p, T)$ from tyre's real parameters) on `ReducedWheelStrut` | Steady rolling resistance $F_{rr} = C_{rr} M g \cos\theta$ + wear $\Delta h_{\text{tread}} = k_w F_x \Delta s$ |
| **Tracks** (`tracks.md`) | **Real links on real rollers** (each link a body on its pins, sprocket, idler and rollers in contact; Janosi–Hanamoto grouser shear; de-tracking), 1.6–4 P-ms a frame a machine, counted in the traction row (`consistency.md` §3.1) | **The analytic belt:** real sprocket/idler/rollers + 16–20 NTVPM road-wheel stations + Dahl–Janosi–Wong shear + exact track tension & recoil (validated against LOD0 by TR-07) | **Single rigid band/side** (Wong net drawbar pull & skid-steer moment) on 1 undercarriage body | Steady track rolling resistance + pin-bush pitch elongation $\propto \Delta s$ |
| **Rail** (`rail.md`) | 1D S1002 two-point flange LUT + Hertz ellipse + Polach creep + Nadal derailment + coupler slack | **Single-point Polach creep** + Nadal `Y/Q` guard + bogie-lumped couplers | **1D constrained track-spline dynamics** per consist (real Davis resistance $A + Bv + Cv^2$, grade $Mg\sin\theta$, curve resistance, real tractive/braking effort, signal blocks) | Route-graph block schedule + real Davis energy/fuel/kWh integration |
| **Engines** (`machines-engines.md`) | **MVEM air path + event-resolved per-cylinder cycle** driving the crank-angle torque and exhaust-pulse kernel + VGT turbo + Woschni + knock + smoke | **Pure MVEM** (the event-resolved per-cylinder cycle and its crank-angle kernel dropped; exact cycle-averaged IMEP, air/fuel/turbo/EGR/smoke conserved!) | **Quasi-steady MVEM map** (derived at compile time from the engine's exact bore/stroke/turbo/Chen–Flynn parameters — never hand-tuned!) + exact BSFC fuel burn $\dot{m}_f$ | Exact operating-point $(\omega, \tau) \to \dot{m}_f$ from vehicle's compiled MVEM map + oil/filter hours |
| **Electric machines** (`machines-electric.md`) | Multi-reactance sync gen + AVR + sequence induction + `d–q` PMSM FOC + 3-node thermal | **Steady Steinmetz / average-value inverter** + exact droop/COI frequency on grid-tied gensets | **Efficiency-surface Norton equivalent** (`lod-networks.md` §4) conserving exact electrical/mechanical power & Joule loss | Net power balance $P_{\text{elec}} = P_{\text{mech}} / \eta(\omega, \tau)$ |
| **Drivetrain** (`machines-drivetrain.md`) | Active-set LDLᵀ clutches, Kotwicki converters, full shaft compliance/backlash & gear trees | Idle PTO/auxiliary shafts locked; active clutch & converter exact | **Lumped gear-ratio scalar transmission** (real placed ratios $r_g$, real mechanical efficiency $\eta_g$, automatic shift schedule from controller/driver) | Effective gear ratio $r_g(v, \text{grade})$ feeding MVEM engine speed $\omega_e = r_g v / r_e$ |
| **Energy storage** (`machines-storage.md`) | Cell-by-cell 2-RC Thevenin + KiBaM + BMS balancing + NASA SP-106 modal fuel slosh | **Pack-lumped 2-RC Thevenin** (exact ZOH) + cell-delta snapshot retained; slosh damped to static CoM shift | **Exact Coulomb/energy integrator** (ZOH 2-RC + KiBaM + fuel mass $m_f$); tank slosh off (`CoM` still shifts with fuel burn!) | Closed-form Coulomb/fuel balance + Arrhenius calendar ageing |
| **Aerodynamics** (`air-water-aero.md`) | Up to 512 `AeroPanel`s + 26-dir occlusion + Weissinger lifting strips + BEMT + Pitt–Peters inflow & flapping | **Decimated 32-panel hull** (area/drag-preserving merge) + lifting strips + **steady BEMT** (no 3-state Pitt–Peters dynamics) | **6-DOF lumped aerodynamic polar** $(C_D(\beta), C_L(\alpha), C_Y(\beta), C_m)$ pre-integrated from the vehicle's actual panels/wings (`PLAN.md` §16.2!); **actuator-disc mean rotor** | Steady drag $F_d = \frac{1}{2}\rho C_D A v_{\text{rel}}^2$ (cars/trains/ships) or Breguet/momentum fuel flow (aircraft) |
| **Hydrodynamics** (`air-water-hydro.md`) | 2-band FFT ocean + 128–512-tri clipped `HydroMesh` + Lewis added mass + Cummins memory + Savitsky/Wagner + Kelvin wakes + `kn-flood` | **1-band Band-0 ocean** + 32-tri decimated `HydroMesh` + Lewis added mass (Cummins memory frozen to steady radiation damping) + real `kn-flood` | **Hydrostatic metacentric plane** ($z_{\text{draft}}, GM_T, GM_L$ compiled from real `HydroMesh`) + ITTC 1957 / Savitsky resistance curve + exact compartment flood volume `kn-flood` | Route displacement speed + ITTC/propeller fuel burn + exact flood countdown if breached! |
| **Damage & wear** (`damage-wear.md`) | Full `DeformCage` co-deforming panels & colliders + 60 Hz `Frame` stress + streaming ASTM E1049 rainflow + 1 Hz wear + `kn-fire` | **Rigid breakage + `ExternalRow::Crush`** (dormant `DeformCage` preserved in RAM, `~200 KB`); rainflow fed from the reduced model's member loads (§2.3); weld checks by the conservative screen; 1 Hz wear & `kn-fire` active | Rigid breakage on collision; rainflow from reduced loads, or frozen and stated (§2.3); wear from the conserved state's own work, distance and load; active `kn-fire` continues burning & consuming real fuel! | Distance/hours/calendar wear & ISO 9223/9224 corrosion (exact closed-form parity with time-skip) |
| **Weather** (`weather.md`, `air-water-atmosphere.md`) | 256×256 synoptic + exact `2 m` elevation lapse + `ShelterBox` windbreaks + 240 Hz Dryden turbulence + Gallaway film | 256×256 synoptic bilinear + `2 m` lapse + `ShelterBox` (Dryden turbulence off for land vehicles; kept for aircraft/cranes) | **256×256 synoptic bilinear only** (single 8-byte cell lookup, `~15 ns`) + coarse road wetness/snow flag | Per-region synoptic cell sampled at `0.1 Hz` (headwind, wet/snow speed reduction, cold-soak temp) |
| **People / crowds** (`docs/design/person*.md`) | Full articulated physical body (walking, climbing, IK hand tools, seat/step/ladder contacts) | One rigid upright body + LIPM wrench, kinematic gait / seated kinematic rig inside cab | **Seated proxy / dynamic walking capsule driven by its own gait force**, with exact gait phase (no finger/limb IK) | Statistical pedestrian / worker agent on sidewalk/site graph |
| **Luau computers** (`PLAN.md` §6.4; corrected 2026-12-11 per `computers.md`) | Each computer at its own scan rate, full sensor noise and screen rasterising | Same scan rate (a control loop tuned at 100 Hz must not run slower or it can oscillate); off-screen screens skip rasterising only, `draw` still runs | Same scan rate; savings come from sleep/wake of idle computers only | Dormant computers frozen with exact state (statistical tier); a running control loop keeps its machine out of this tier |

---

## 2. Detailed reduced models for key subsystems

### 2.1 Engines: MVEM + event-resolved cycle → Pure MVEM → Compiled Quasi-Steady Map (`machines-engines.md`)

`kn-engine` already separates its physics cleanly into a **Mean-Value Engine Model (MVEM)** (Hendricks & Sorenson 1990,
*SAE 900616*; Guzzella & Onder 2010) for the air path and an **event-resolved per-cylinder cycle** that drives the
crank-angle torque, exhaust-pulse and reciprocating-inertia kernel (`machines-engines.md` §1):
- **LOD0 → LOD1:** Drops the per-cylinder cycle and its crank-angle kernel (`crank_pulses = false`). Mean torque $\bar{\tau}$,
  air mass flow $\dot{m}_a$, turbocharger shaft speed $\omega_{\text{tc}}$, boost pressure $p_2$, equivalence ratio
  $\lambda$, Hiroyasu soot $\dot{m}_{\text{soot}}$, Woschni heat rejection $\dot{Q}_{\text{wall}}$, fuel burn
  $\dot{m}_f$, and ISO 8528-5 governor state remain **100% identical**! The engine model's own arithmetic drops from
  about `1.2 µs` to `0.45 µs` a step, but the engine model is under 10 % of a machine's cost (pre-validation
  2026-12-12): LOD1's real saving is the networks' slow clock, the locked idle shafts and the `60 Hz` tick, about
  **40 % of full detail** (the per-tier table below), not "`~10×` cheaper".
- **LOD1 → LOD2:** Evaluates the engine's **auto-compiled 2D quasi-steady table** $\mathcal{M}(\omega_e, u_{\text{fuel}},
  T_{\text{cool}}, p_{\text{amb}}) \to (\bar{\tau}, \dot{m}_f, \dot{Q}_{\text{cool}}, \dot{m}_{\text{soot}})$
  generated deterministically at vehicle load time by sweeping the engine's *own* MVEM kernel across an $8 \times 8$
  grid (never typed in by hand, so a player's custom bore/stroke/turbo/clogged air filter automatically produces the
  exact right LOD2 performance and fuel consumption!). First-order turbo lag $\tau_{\text{tc}} \dot{p}_2 = p_{2,\text{ss}}
  - p_2$ is kept as a single scalar state so smoke puffs still appear accurately if the player zooms a telescope or
  approaches a far truck climbing a hill (`PLAN.md` §21.2a).
- **Restore (LOD2 → LOD0):** Initialises intake/exhaust manifold pressures $(p_{\text{im}}, p_{\text{em}})$ and
  $\omega_{\text{tc}}$ directly from the steady equilibrium at $(\omega_e, u_{\text{fuel}})$, and seeds crank angle
  $\theta_c = (\theta_{c,0} + \int \omega_e dt) \bmod 4\pi$ continuously — zero torque bump, zero stall, zero fake
  cold-start!

**Whole-machine cost per tier** (pre-validation 2026-12-12; `prevalidate-machines.md` §1.3–1.5, correction 19). An
item's cost is its engine, shaft links, driveline rows, network ports and engine networks (fuel, gas path, coolant,
oil, heat: about 70 elements), not its engine model. In µs of P-core work averaged per 240 Hz step, one substep,
estimates priced against the core's measured link, row, port and element costs, none measured in the real core:

| Item | LOD0, networks at 240 Hz | LOD0, slow networks at 60 Hz | LOD1 (about 40 % of the slow-network LOD0, machine items alone; `lod.md` §2's 0.30–0.38 × is the whole vehicle) | LOD2 |
| --- | ---: | ---: | ---: | --- |
| Pickup (14 DOFs, 18 rows) | 41–115 | 35–101 | about 14–40 | from the bench |
| 5-axle crane (30 DOFs, 36 rows) | 117–339 | 109–321 | about 44–128 | from the bench |
| Crawler excavator (10 DOFs) | 36–91 | 28–74 | about 11–30 | from the bench |
| 250 kVA genset (3 DOFs) | 20–46 | 14–32 | about 6–13 | from the bench |
| An engine on a stand | 30–60 | — | 3–6 (pure MVEM, networks on the slow clock) | from the bench |

- The engine model is under 10 % of each figure; shaft links (0.78–1.7 µs a link) and driveline rows dominate, and a
  driveline's rows join every suspension corner they reach into one exact block, which is why the crane's row cost is
  wide.
- LOD2 (compiled map, lumped driveline) has no per-item estimate in the research; `lod.md` §2's `0.025–0.10 × LOD0`
  stands until the bench prices it.
- These are machine figures only; shaft DOFs and rows land in the physics row of `consistency.md` §3.1 and engine
  networks in the networks row. The work units are calibrated from the bench's busy time (`lod.md` §3.3), never from
  this table.
- At LOD1 a genset's load-step dip is about 0.3 percentage points deeper than at 240 Hz, so an instrumented set stays
  at LOD0 (`INSTRUMENT_ATTACHED`), and acceptance tests never sit on an ISO 8528-5 class boundary.

### 2.2 Aerodynamics & hydrodynamics: auto-compiled 6-DOF polars (`air-water*.md`)

Obeying `PLAN.md` §16.2 ("no aerodynamic coefficient is typed in; drag, lift and buoyancy come from what was drawn"):
- **Auto-compiled aero polar (`LOD2`):** At build/load time (after `kn-aero-surface` computes the 26-direction
  occlusion cache on the vehicle's actual built panels and wings), `kn-lod-systems` evaluates the vehicle's *own* panel
  + wing solver across 14 canonical flow directions ($\pm x, \pm y, \pm z$ and 8 yaw/pitch octants) to compile a compact
  `LumpedAeroPolar` (`128 B`): exact effective $C_D A(\beta)$, $C_L A(\alpha)$, $C_Y A(\beta)$, and pitch/yaw moment
  arms. Thus a sleek sports car built in the body designer has low LOD2 drag and uses less fuel at distance than a
  bluff box truck, purely from its drawn shape!
- **Auto-compiled hydrostatic table (`LOD2`):** `kn-hydro` integrates the actual `HydroMesh` once across 8 draft slices
  to tabulate $(\nabla(T), A_{\text{wp}}(T), KB(T), BM_T(T), BM_L(T))$ (`192 B`). At LOD2, a distant ship floats at the
  **exact same waterline, trim and heel** (including live `kn-flood` compartment water mass!) using a single `10 ns`
  table lookup plus Band-0 long-wave heave/pitch forcing, instead of clipping `512` triangles at `240 Hz`.
- **As built (2026-12-23, `kn_lod_systems::Built`, decision §1290):** the far tier reads both. A vehicle swept for its polar is
  dragged by it in whatever wind meets it; a ship swept for its hull has its draft and metacentric height with the water that is in
  her, and goes down when her deck is under or her metacentre falls to her centre of mass, in place of at a set volume.

### 2.3 Damage & wear: frozen rainflow histories and dormant `DeformCage` (`damage-wear.md`)

- **Rainflow below LOD0 comes from the reduced model's own loads (LOD1–LOD2):** `kn-fatigue` maintains a bounded
  32-entry reversal stack per structural hot-spot (`160 B`, `damage-wear-structure.md`). Below LOD0, damage accrues
  from the **reduced model's own member loads**: the composite's inverse dynamics at 10–60 Hz, amplified by the frame's
  own first-mode response computed from its structure (`damage-wear-structure.md` §7.2), **never from a load class**.
  A per-class rate $\dot{D}_{\text{nom}}(\text{load\_class}) \cdot \Delta t$ would be wear on a timer, which the
  fidelity contract forbids, so it is removed. Where that is not available, the stacks are **frozen** and the design
  says so. Either choice **under-counts**: quasi-static stress gives **6–11× less damage** than dynamic stress on a
  road-excited frame (research estimate), which the stated-accuracy table records; fatigue-critical vehicles stay pinned
  at LOD0 while the player inspects them. Impacts reach the stack through the energy-equivalent load. The transition
  step's loads are ignored by rainflow (a single $J/h$ spike can add Miner damage of 0.1 at 10 × $f_u$). On promotion,
  counting resumes from the preserved stack without losing or double-counting a cycle.
- **Dormant `DeformCage` retention:** Per `damage-wear.md` §9.2 decision #5, undamaged panels allocate `0 B` of
  `DeformCage`; damaged panels keep their compact `i16` quantised cage deltas (`~1.2 KB/panel`) while at LOD1–LOD3 so
  crashed dents never vanish or pop when you drive away and return.

### 2.4 People and crowds (`docs/design/person*.md`)

Kinetic's person simulation (`docs/design/person*.md`; its levels, distances and costs are `person-body-balance.md` §6's, which govern) models the
on-foot player and NPC workers/pedestrians as **cheaper levels of the same physical body** rather than a separate
non-physical system. `kn-lod-manager` drives the person system through the exact same `SimLod` tier enum:
- **LOD0 (Player & nearby workers/pedestrians, `0–25 m` or interacting):** Full articulated physical body with foot-terrain contacts,
  balance/gait, step/ladder climbing, IK hand-tool interactions, cab entry/exit, and seat reaction forces.
- **LOD1 (`25–80 m`):** One rigid upright body with a LIPM balance wrench and kinematic gait cycle driven by real
  ground slope/friction (`Macro LOD 0`), seated workers constrained directly to cab seats without full limb contacts.
- **LOD2 (`80–300 m`):** A lightweight **dynamic capsule driven by its own gait force** along navigation/sidewalk
  routes (zero Featherstone joints; real velocity and mass, promoting instantly to LOD0 on proximity to a moving
  vehicle). A kinematic capsule moved along a spline would be "a body moved from outside"; the dynamic one costs about
  2 µs an agent a tick (person pre-validation), so it is cheap either way.
- **LOD3 (`> 300 m`):** Statistical crowd density / commuter schedule agents (`64 B/person`, advanced at 1 Hz) materialising cleanly
  into LOD2 capsules outside camera pop distance.

---

## 3. Statistical world simulation (LOD3: 10,000 world agents)

**Only driven vehicles use LOD3.** Its path-holding is the one place a vehicle is held to a path by code, which is
honest only for a vehicle whose driver (AI or autopilot) is following that route; IDM is the driver, a controller, not
physics. A driverless, rolling or player-abandoned vehicle stays at LOD2 or sleeps.

`PLAN.md` §3.1 and §20 target **10,000 vehicles in the world** (road traffic, freight trains, coastal ships, aircraft,
and player-owned working machines across the `128 × 128 km` map, scaling to `512 × 512 km`) that are **truly
simulated**, never teleported dots (`PLAN.md` §17.6a: *"far vehicles keep running — engines idle, controllers run,
fuel burns — at reduced fidelity with conserved state. Traffic is simulated, not drawn points."*).

### 3.1 Physical longitudinal & energy model along route graphs

Each LOD3 agent occupies a deterministic 1D arc-length coordinate $s \in [0, L_e]$ on a directed edge `EdgeId` of the
world's road (`PLAN.md` §20.3), rail (`rail.md`), shipping-lane, or airway graph, advancing at **`10 Hz`** (staggered
across 24 ticks of the 240 Hz clock, `~417` agents per tick = **`< 0.08 ms/frame`** for all `10,000` agents!):

1. **Longitudinal dynamics (real vehicle parameters, zero magic):**
   $$M_{\text{eff}}\,\frac{dv}{dt} = \frac{\tau_e(\omega_e, u_{\text{th}})\,r_g\,\eta_g}{r_e} - F_{\text{brake}} - M g \sin\theta_{\text{grade}}(s) - C_{rr} M g \cos\theta_{\text{grade}}(s) - \frac{1}{2}\rho C_D A\,(v - v_{\text{wind},\parallel})^2$$
   where $M_{\text{eff}} = M + I_w / r_e^2 + I_e r_g^2 / r_e^2$ is the exact translational + rotational effective mass,
   $\theta_{\text{grade}}(s)$ is the road/rail spline grade, and $v_{\text{wind},\parallel}$ comes from the `0.1 Hz`
   synoptic cell lookup.
2. **Traffic spacing (Intelligent Driver Model, Treiber, Hennecke & Helbing 2000, *Phys. Rev. E* 62):** On road lanes,
   desired acceleration follows the published IDM car-following law (yielding realistic queues, junctions, braking waves
   and zero overlaps), while rail follows exact block-signal braking curves (`rail.md`).
3. **Exact conserved state ledger (`StatAgentState`, `128 B/agent`):**
   - Route pose `(edge_id, lane, s_m, v_mps, a_mps2, heading_rad)` → maps deterministically to 64-bit world pose
     $(x, y, z, \mathbf{q})$ via the spline's exact geometry + banking/cant!
   - Fuel mass `fuel_kg` decremented by exact compiled MVEM $\dot{m}_f(\omega_e, \tau_e)\,\Delta t$.
   - Battery charge `charge_c` updated by net alternator/traction/load current $I_{\text{net}}\,\Delta t$.
   - Thermal temperatures `(T_engine, T_coolant, T_cab)` relaxing smoothly toward operating equilibrium.
   - Odometer `dist_m`, engine hours `eng_h`, wear increments (tyres, pads, oil soot, ISO 9223 corrosion).
   - If a player-owned vehicle or AI truck runs out of fuel, overheats, or drains its battery at LOD3, it **really
     coasts to a stop on the shoulder** with hazards on — creating emergent recovery/roadside contracts!

As built (decisions §558): `Against` says what holds a vehicle back (road, track, water, air), `Drive` how its engine
drives it (gears, motors, a screw), and each `Route` has its own way, surroundings and signals. `Limits` says what else
stops it for good (§607): boiling coolant, a flat battery, more water in its hull than it floats with. An aircraft out of fuel
waits where it is to be brought near. `Rubbed` (§680) keeps the work done in its treads and brakes, which its near twin's own laws turn into wear;
`Puff` and `SmokeMap` (§681) its boost and the black smoke that its lag makes.

### 3.2 Exact materialisation (LOD3 ↔ LOD2) without teleporting or popping

- **LOD3 → LOD2 (materialisation):** Occurs at `~1,400–1,600 m` (or outside visible horizon / behind fog, well beyond
  close inspection). The off-thread spawn pipeline (`lod.md` §4.4) builds the vehicle's `ReducedTree` (`1–4` bodies)
  and `WardEquivalent` in background memory, places its chassis at the exact spline pose `(x, y, z, q)` elevated by
  its exact static suspension equilibrium $z_{0,i}$ above `Macro LOD 0` road height, sets $(\mathbf{v}, \boldsymbol{\omega})$
  and wheel spin $\omega_w = v / r_e$ directly from `StatAgentState`, and seeds fuel, battery SoC, temperatures and
  wear identically. **Zero drop from the sky, zero bounce, zero velocity pop.**
- **LOD2 → LOD3 (dematerialisation):** Only permitted when the vehicle is on or cleanly snapped within `< 0.5 m` of a
  valid route edge (a vehicle flipped in a ditch, actively on fire, or partially submerged in a river **cannot** demote
  to LOD3 — it stays at LOD2 or LOD4 Asleep until recovered!). All conserved quantities copy verbatim into
  `StatAgentState` and the `kn-physics`/`kn-net` handles are released.

As built (decisions §555): the vehicle is a saved whole one, settled beforehand, set down rolling on the route's grade; its
statistical twin keeps its lane, driver and books while it is near.

---

## 4. Sound and visuals hand-off (`PLAN.md` §14.1, §21, §22.1)

Renderer visual LOD (`PLAN.md` §21.2) and audio voice LOD (§22.1) are **independent systems** owned by Bevy and the
audio engine, but they obey one strict rule (`PLAN.md` R21): **every visual and sound reads the simulation's own
state — never a fake parallel animation.**

### 4.1 Read-only unified telemetry snapshot (`LodRenderAudioSnapshot`)

At `60 Hz` (end of every 4th 240 Hz tick), `kn-couple-lod` emits one double-buffered snapshot whose fields are
populated cleanly across **all** simulation tiers so the renderer and audio engine never branch on missing data:

| Visual / Audio channel | LOD0 source | LOD1 source | LOD2 source | LOD3 source |
| --- | --- | --- | --- | --- |
| **Body & chassis pose** | Exact `kn-physics` `Pose` (240 Hz) | Exact `kn-physics` `Pose` (60 Hz) | **Cubic Hermite interpolated** `Pose` from 30 Hz `ReducedTree` (zero 30 Hz judder!) | Exact spline `Pose` (only visible via binoculars/map/radar; typically beyond render cull) |
| **Wheels, shafts & rotors** | Exact Featherstone hinge angle $\theta_j$ | Exact hinge angle (unlocked) / locked $\theta^{\text{lock}}$ | Exact `ReducedWheelStrut.spin_angle`, `steer_angle`, `z_stroke` + scalar rotor $\theta_r$ | Analytic $\theta_w = s / r_e$ |
| **Flow view (`PLAN.md` §14.3–14.4a)** | Exact per-cable $I, V$, per-hose $Q, p$ | Reconstructed interior branch flows (note: **activating Flow View on a vehicle immediately pins it to LOD0!**) | Pin-to-LOD0 triggered on inspection; uninspected distant vehicles render aggregate power/heat glow from per-system aggregate power (electrical, fluids, gases, heat, mechanical) in this snapshot, as `flow-view.md` §5 asks | Not visible at LOD3 distance |
| **Exhaust smoke (`PLAN.md` §21.2a)** | Exact per-cylinder/MVEM $(\dot{m}_{\text{exh}}, \dot{m}_{\text{soot}}, T)$ | Exact pure-MVEM $(\dot{m}_{\text{exh}}, \dot{m}_{\text{soot}}, T)$ | Compiled MVEM-map + 1st-order turbo lag $\dot{m}_{\text{soot}}$ (distant trucks climbing hills still puff real black smoke!) | Off beyond `1,500 m` |
| **Lamps & night lighting** | Exact `kn-net` lamp filament current & $T$ | Exact boundary/Kron lamp current | Ward equivalent active-lighting bus power (real headlamp beam from real battery/alternator!) | Road headlight billboard proxy from battery/switch state |
| **Audio synthesis (`PLAN.md` §22.1)** | Per-cylinder firing table, turbo, hydraulic hiss, tyre scrub, suspension knock | Pure-MVEM engine synth + tyres + hydraulics; an audible LOD1 engine is still rendered at E-A with its firing from the audio clock at its own layout's angles (`sound-engines.md` §6); an engine with an active misfire or knock fault is held at LOD0 (`ACTIVE_TRANSIENT_FAULT`), so its events are the simulation's | Distance-attenuated (`ISO 9613-1` air absorption) engine RPM/load bed + tyre roll + Doppler | Silent (`> 1,500 m`, below audible noise floor; jet aircraft/train horns promote audio proxy) |

**Cross-fade & continuity guarantee:** Because `ReducedWheelStrut.z_stroke`, `spin_angle`, `steer_angle` and Hermite
chassis pose match the LOD1/LOD0 poses within `< 1 mm` and `< 0.5°`, switching simulation LOD behind a visual mesh
cross-fade (`PLAN.md` §21.2) produces **zero visible jump or audible click**.

---

## 5. Data layouts (`kn-lod-systems`)

```rust
/// Compiled 6-DOF aerodynamic polar extracted from a vehicle's real built shape (128 B).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LumpedAeroPolar {
    pub ref_area_m2: f64,
    pub ref_length_m: f64,
    pub cd_dir: [f64; 6],       // +x, -x, +y, -y, +z, -z effective C_D * A / ref_area
    pub cl_alpha: f64,          // lift slope (1/rad)
    pub cl_zero: f64,           // zero-alpha lift / downforce
    pub cy_beta: f64,           // crosswind side-force slope (1/rad)
    pub cp_offset: [f64; 3],    // centre of pressure relative to CoM (m)
    pub _pad: [f64; 2],
}

/// One statistical world agent at LOD3 (128 B, flat SoA-friendly Vec, 10,000 agents = 1.28 MB!).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct StatAgentState {
    pub agent_id: u32,
    pub archetype_id: u32,      // points to compiled MVEM/polar/mass descriptor
    pub edge_id: u32,           // road / rail / water / airway spline edge
    pub flags: u16,             // bit 0: player_owned, bit 1: lights_on, bit 2: breached, bit 3: stranded
    pub lane_idx: u8,
    pub domain: u8,             // 0=Road, 1=Rail, 2=Water, 3=Air
    pub s_m: f64,               // arc length along current edge (m)
    pub v_mps: f64,             // longitudinal speed (m/s)
    pub mass_kg: f64,           // exact current total mass including cargo & fuel (kg)
    pub fuel_kg: f64,           // conserved fuel mass (kg)
    pub charge_c: f64,          // conserved battery charge (C)
    pub temp_eng_k: f64,        // engine/coolant lumped temperature (K)
    pub odom_m: f64,            // cumulative distance for wear (m)
    pub eng_hours_s: f64,       // cumulative engine run time for wear/ISO 281 (s)
    pub flood_vol_m3: f64,      // conserved hull floodwater if damaged ship (m³)
    pub wheel_phase_rad: f64,   // continuous wheel/prop rotation angle (rad)
    pub last_tick: u64,         // master 240 Hz tick last updated
}
```

**Memory check:** `10,000` statistical world agents (`StatAgentState`) consume **`1.28 MB`** total RAM — and even
`80,000` agents (`8×` scaling!) consume only **`10.2 MB`**!

---

## 6. Subsystem LOD validation cases (`LOD-13` to `LOD-18`)

| ID | Test case | Setup & transition | Assertion & stated tolerance | Source / Invariant | Tier |
| --- | --- | --- | --- | --- | --- |
| **LOD-13** | **Engine MVEM & fuel burn LOD0 → LOD3 → LOD0** | 6.7 L turbodiesel pickup hauling `1,500 kg` up `4%` grade for `300 s`: Twin A at LOD0; Twin B cycles `LOD0 → LOD1 → LOD2 → LOD3 → LOD2 → LOD1 → LOD0` | Total fuel consumed matches LOD0 twin within **`1.5 %`**; coolant temperature within **`2.0 K`**; zero torque spike or stall on LOD0 return | Hendricks & Sorenson (1990); Guzzella & Onder (2010) | **CI** |
| **LOD-14** | **Built-shape aero & boat hydrostatics LOD0 ↔ LOD2** | Player-shaped pickup in `20 m/s` crosswind + 15 m trawler in calm & `2 m` swell; compare LOD0 panels/512-tri mesh vs compiled `LumpedAeroPolar` / hydrostatic table | Steady drag/crosswind force within **`3.0 %`**; boat draft within **`2 mm`**, $GM_T$ within **`1.0 %`**; floodwater mass conserved to **`1e-10 kg`** across transition | Hoerner (1965); Fossen (2011); `air-water.md` | **CI** |
| **LOD-15** | **Frozen rainflow fatigue & wear continuity** | Crane boom cycled 500× at LOD0, demoted to LOD2 for `10 min` idle, then promoted to LOD0 for 500× more cycles; compare vs uninterrupted 1,000× LOD0 | Final ASTM E1049 cycle count **exact** for the LOD0 phases (the idle LOD2 phase adds none); Palmgren–Miner $D$ within **`0.5 %`**; dormant `DeformCage` dent vertices bit-identical before/after round trip; under a road-excited load across LOD0 → LOD2 → LOD0, see `lod.md` `LV-9` (damage within the stated under-count band, no increment from the transition step) | ASTM E1049; `damage-wear.md` §9.2 | **CI** |
| **LOD-16** | **LOD3 statistical traffic materialisation & conservation** | `1,000` road vehicles + `10` freight trains run `600 s` at LOD3, then 20 materialise to LOD2 → LOD1 → LOD0 | Zero vertical drop (`≤ 2 mm`), zero velocity jump (`≤ 0.05 m/s`), zero vehicle overlap (IDM spacing held); fuel & charge conserved within **`1.5 %`** vs LOD0 twin | Treiber et al. (2000); `PLAN.md` §17.6a | **CI** |
| **LOD-17** | **Visual & audio telemetry continuity across LOD0–LOD2** | Vehicle drives straight past camera from `50 m` to `500 m` and back (`LOD0 → LOD1 → LOD2 → LOD1 → LOD0`) while logging rendered pose, wheel angle & exhaust soot | Frame-to-frame pose discontinuity **`≤ 1.0 mm`**; wheel angle discontinuity **`≤ 0.01 rad`**; smoke soot rate continuous within **`3 %`** | `PLAN.md` R21, §21.2a | **CI** |
| **LOD-18** | **10,000-agent statistical world soak & time-skip parity** | `10,000` mixed road/rail/water/air LOD3 agents run `1 h` live vs `1 h` time-skipped (`10 s` sub-steps) on 1 and 10 threads | Total fuel/charge/distance parity **`≤ 0.5 %`**; CPU **`≤ 0.15 ms/frame`**; RAM **`≤ 4 MB`**; 1-vs-10-thread hash **bit-identical** | `PLAN.md` §3.1, §17.4 | **Gate** |

---

## 7. References

- ASTM E1049-85 (2017). *Standard Practices for Cycle Counting in Fatigue Analysis*.
- Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. Wiley.
- Guzzella, L., & Onder, C. H. (2010). *Introduction to Modeling and Control of Internal Combustion Engine Systems* (2nd ed.). Springer.
- Hendricks, E., & Sorenson, S. C. (1990). Mean value modelling of spark ignition engines. *SAE Technical Paper* 900616.
- Hoerner, S. F. (1965). *Fluid-Dynamic Drag*. Hoerner Fluid Dynamics.
- ISO 9613-1:1993. *Acoustics — Attenuation of sound during propagation outdoors — Part 1: Atmospheric absorption*.
- Treiber, M., Hennecke, A., & Helbing, D. (2000). Congested traffic states in empirical observations and microscopic simulations. *Physical Review E*, 62(2), 1805–1824.
- Wong, J. Y. (2008). *Theory of Ground Vehicles* (4th ed.). Wiley.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-lod.md` (§8.3, items 20–23), applied here: the per-load-class background
damage rate removed as wear on a timer, with damage accrued from the reduced model's own loads and the structure's
modal amplification, and the 6–11× quasi-static under-count stated (§1, §2.3); far vehicles get one lumped Bekker
sample per wheel on the macro soil state (§1); LOD3 path-holding only for vehicles with an active driver on that route
(§3); the person's LOD2 is a dynamic capsule driven by its own gait force (§1, §2.4).

Cross-cutting follow-up (2026-12-12): the engine's LOD1 saving restated (the MVEM's 1.2 → 0.45 µs is under 10 % of a
machine's cost; LOD1 is about 40 % of full detail) and a whole-machine cost table per tier added, with links, rows,
ports and networks included (§2.1; `prevalidate-machines.md` correction 19). Terrain correction 15 (far vehicles on
the macro soil state) was already applied above.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): tracks at LOD0 are
real links on rollers, the analytic belt is LOD1 and one band a side LOD2, with the link chain's cost in the traction
row (C3); the engine's LOD0 named as the event-resolved per-cylinder cycle, which LOD1 drops (S4); the 40 % base
stated against `lod.md`'s (N4); sound's firing at LOD1 and the fault pin stated (N7).
