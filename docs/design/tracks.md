# Crawler tracks design

Detailed physical specification for Kinetic's steel and rubber crawler track model (`kn-track`, Phase 1d; plan sections
5.3, 12.1, 17.6, 17.6a, 23; catalogue [`docs/catalogue/tracks.md`](../catalogue/tracks.md)).

See [`tyres-tracks-rail.md`](tyres-tracks-rail.md) for the shared `terrain.md` seam, zero-creep stiction, 240 Hz
multibody coupling, determinism, monster scenes, crate layers and lab benches.

**Clean-room rule:** Every equation and table below comes from published terramechanics and tracked-vehicle literature
(Wong, Bekker, Janosi & Hanamoto, Steiling, Kitano & Jyozaki, Dahl, ISO 606). Nothing is derived from any other game.

---

## 1. Audit of the legacy `kn-tracks` crate

The previous game's `crates/kn-tracks` already moved past naive wheel approximations into real Bekker/Janosi shoe
terramechanics and catenary adjuster mechanics. Each module is classified below:

| Legacy module | Verdict | What to keep or extend | What to drop or replace |
| --- | --- | --- | --- |
| `gear.rs`, `chain.rs` | **Keep & extend** | ISO 606 sprocket pitch radius `p / (2 sin(π/z))`, open-belt length, shallow-catenary top-run sag `δ = w l² / (8 T)`, grease-cylinder + preloaded recoil-spring equilibrium solver, forward vs reverse span tensions (`T_top`, `T_ground`, `T_idler`), reflected sprocket inertia. | Static tension only. Add **pin/bush pitch elongation wear** (sprocket climbing), **dynamic recoil-spring stone-jam stroke**, **polygonal sprocket chord ripple**, and **de-tracking flange-retention balance**. |
| `shear.rs` | **Keep & extend** | Exact exponential Dahl/LuGre dissipative bristle form of Janosi–Hanamoto (`dz/dt = u − |u| z / K`, `φ(x) = (1 − e^−x)/x`) with exact passive dissipation on reversal and analytical tangent `∂z/∂u`. | Ductile-only `K_r = 1`. Extend with Wong & Preston-Thomas brittle peak-and-residual softening (`K_r < 1`) and grouser side-wall shear `2 h_g`. No low-speed hand-off: the shear is a series row at every speed, whose soil shear spring holds a parked machine (`tyres-tracks-rail.md` §3.2). |
| `theory.rs` | **Keep** | Wong (2008) closed-form references (ground pressure, Bekker sinkage, compaction resistance, uniform thrust, skid-steering turning moment `μ_t W L / 4`). | Keep directly as analytical validation references. |
| `track.rs`, `spec.rs` | **Replace** | Station + moving-shoe architecture with continuous entry/exit plate share `w ∈ [0, 1]`. | Fake upwind per-station rut advection (replaced by real persistent ruts in `kn-terrain` fine patches), unverified single-number internal resistance, and steel-only assumption (add rubber tracks and de-tracking state). |
| `soil.rs`, `terrain.rs` | **Drop** | — | Duplicated Bekker soil tables and flat `Plane` trait. Consume `kn-terrain-contact`'s `PatchQuery`/`PatchSample`/`PatchCommit` exclusively so digging and driving share one terrain core (plan 5.3). |
| `solve.rs`, `body.rs` | **Drop** | Linearised implicit contact formulation (`M + h C + h² K`). | Standalone single-body 6×6 implicit solver outside the multibody world — could not couple accurately to a swinging excavator upper house, hydraulic boom cutting forces, or oscillating dozer track frames. Replaced by `kn-constraint` rows: terrain's elastoplastic normal row and the series friction row kind (`tyres-tracks-rail.md` §4.1; `BodyDamping` is dropped). |

---

## 2. Architecture choice: real link chains at full detail, the analytic belt as a LOD tier

Plan 17.6a requires that a track can de-track from its idler, shear soil by Wong's terramechanics, and run at full 240 Hz
inside the monster-scene budgets (plan 17.3, 23). The signed fidelity contract (`docs/fidelity.md`) says **"Tracks:
links on rollers over the ground model"**, and [`docs/catalogue/tracks.md`](../catalogue/tracks.md) makes each link a
body in the solver near the camera with a reduced band at distance.

**Decision (parent agent's ruling on the pre-validation, 2026-12-12): tracks keep the signed contract.** At full
detail every link is a real solver body on its pin joint, riding on real rollers, sprocket and idler; the analytic
discretised-shoe belt (the first version of this design's Option B) is **only a LOD tier**, used where a machine is
far from the camera or the fleet budget needs it. The first version chose Option B for all machines on cost; the
pre-validation (`prevalidate-tyres-tracks.md` §2.7) found that this breaks the contract, which says a change of depth
"changes this page first".

| Criterion | **Full detail (LOD0): articulated link chain on running gear** | **LOD tier: analytic discretised-shoe belt** |
| --- | --- | --- |
| Bodies & rows per 20 t excavator (49 links × 2 sides) | 98 link bodies on pin joints closing 2 loops, track frames, 2 sprockets, 2 idlers (prismatic recoil), bottom and carrier rollers on revolute joints; link–roller, link–tooth, link–idler and link–ground contacts | Track frames, sprockets and idlers as bodies; rollers as `kn-track` spin states (a seized roller becomes a bounded drag row on the frame); 20–24 shoe slots on the ground run + analytical catenary top run |
| Cost at 240 Hz | **Measured on the cloud machine (§7): about 10 ms a step a track driving, 25 times the estimate.** Estimate ~0.4–1.0 ms a step, ~1.6–4 ms a frame a machine** (this file's estimate, not the report's): ~120 bodies at Spike R's measured ~2.8 µs a body a step, plus ~300 contact rows at its measured 318 ns a row a step, plus microsteps on light links under heavy tension (Spike R's geometric-stiffness bound, ~6 microsteps on such chains). The legacy measurement (5.6 ms a step for one 50-link chain, `decisions.md` #10; 48–72 ms a frame for two closed chains) was the row-by-row core; Spike R's Ω batching ran its 50-link whipping chain at 0.11 ms a step. **Measure in the stress bench (C2) before building.** | Estimate **35–64 µs a step** a machine lean (sprocket and idler as bodies, rollers as spin states, 26 rows: one normal row a station and three lumped tangential rows a track, §4.3), against the first figure of 29–32 µs, which left out the rows and running gear (`prevalidate-tyres-tracks.md` §1.2) |
| Where used | The player's tracked machine, counted in the traction row of the shared frame (`consistency.md` §3.1); a second or third near the camera only when the budget manager has room (`lod.md` §2's LOD0 count, §7) | Every other tracked machine (LOD1) |
| Physical fidelity | Ground pressure, catenary sag, polygonal action, tooth mesh, roller loads and de-tracking **emerge** from links on rollers; per-link Dahl–Janosi–Wong shear at each link's ground contact | NTVPM road-wheel pressure, per-shoe Dahl–Janosi–Wong shear, analytical catenary and grease-adjuster tension, flange-climb de-tracking criterion (§3–§6) |
| Visual fidelity (plan 14.2) | Rigid mesh per link body | Instanced link meshes at exact chain phase along rollers, sprocket teeth, idler recoil pose and catenary sag; a 10–14 link loose drape chain on de-tracking |

**As built (decisions §547).** `kn_couple_traction::LinkTrack`: 49 link bodies a side on pin joints, one tree, the loop
closed by two rows in the track's plane; the idler a body on its slider and recoil spring; the sprocket's gullets, the
idler's and rollers' treads and flanges one-sided steel rows (`kn_track::running::{Sprocket, Tread}`); the rollers
themselves no bodies: a 30 kg roller's rim moves with the chain, and what its bearing takes is a drag row. A shoe bends
back on the next no further than their edges let it (`Link::back`). Each shoe carries the soil under it from touchdown to
lift-off and leaves its print in the ground's cells then.

**Agreement between the tiers.** The analytic tier is the full tier's reduced model, so "far away is simpler, never
different" (fidelity contract): the same machine on the same ground must give the same thrust, sinkage and turning
moment in both tiers within the TR-07 tolerance (§8), and switching tiers conserves the belt's phase, speed, tension
and each shoe's shear state. Sections 3–6 give the laws; at full detail the running-gear laws (§3) and the pressure
distribution (§4.1) are outcomes the link model must reproduce, while the shear laws (§4.2) act on each link.

Every mechanical interface the player touches, in both tiers — hydraulic travel motor → planetary final drive →
**real revolute sprocket body**, **real prismatic idler body** on its grease cylinder and recoil spring, **oscillating
equalizer-bar track frames** on dozers — lives as real `kn-physics` bodies and joints.

---

## 3. Running gear: sprocket, idler, rollers, grease adjuster and wear

### 3.1 Geometry and polygonal sprocket drive

For a chain of nominal pitch `p₀` (100–260 mm), worn effective pitch `p = p₀ (1 + ε_wear)`, `N_links` links (total loop
length `L_chain = N_links · p`), mass per unit length `w / g`, and a drive sprocket of `z` teeth (19–27 teeth):

```text
Sprocket pitch radius:     r_s = p₀ / (2 sin(π / z))                         (ISO 606)
Effective pitch radius:    r_s,eff = r_s · (1 + k_climb · ε_wear)            (worn pins climb teeth!)
Polygonal speed ripple:    v_belt(θ) = ω_s · r_s,eff · cos(mod(θ, 2π/z) − π/z)
Open-belt taut length:     L_taut(C) = 2 C + π (r_s + r_i) + (r_s − r_i)² / C
```

- **Pin-and-bush wear (`ε_wear`):** Abrasive grit (`PatchSample.abrasiveness`) and high track tension wear internal pin
  and bush surfaces (`ε_wear ∈ [0, 0.035]`, 100% worn at ~3% pitch elongation, Caterpillar / Komatsu undercarriage
  limits). As `ε_wear` grows:
  1. `L_chain` lengthens, increasing top-run sag until the player pumps grease into the adjuster;
  2. Bushings ride higher up the sprocket tooth flanks (`k_climb ≈ 1.2`), accelerating tooth "hooking" wear, raising
     meshing friction losses, and eventually causing tooth skipping under heavy blade/drawbar push!
  *As built* (`decisions.md` §650): the first of the two, with the drag of dry joints and seized rollers (§3.3). Skipping: §683, `Sprocket::passes`.

### 3.2 Grease adjuster, recoil spring and span tensions

Carried over and extended from legacy `kn-tracks/src/gear.rs` & `chain.rs` (Meriam & Kraige 2012, §5/8; Wong 2010, ch. 9):

- **Static equilibrium:** The front idler sits on a grease cylinder (`extension x_g = V_grease / A_cyl`) in series with
  a preloaded recoil spring (`preload F_0`, stiffness `k_rec`, stroke `s_max`). Top-run chain slack
  `s_slack = L_chain − L_taut(C)` hangs across carrier-roller spans `l_k` as shallow catenaries:
  ```text
  T_static(C) = w · √(Σ l_k³ / (24 · max(s_slack, 1e-9)))
  Sag per span: δ_k = w · l_k² / (8 · T_static)
  Idler force balance: 2 T_static(C) = F_0 + k_rec · x_recoil       (with C = C_base + x_g − x_recoil)
  ```
  Solved deterministically by 48 bisection steps (`< 0.5 µs`, only recomputed when grease, wear or recoil changes).
  Standard service adjustment targets `δ_max ≈ 35–55 mm` on a 20 t excavator (`T_static ≈ 12–25 kN`).
- **Dynamic driving tensions:** With a rear sprocket and front idler:
  - **Driving forward** (`F_thrust > 0`): sprocket pulls the ground run taut (`T_ground = T_static + F_thrust`); top run
    stays slack at `T_top ≈ T_static`; idler load stays `2 T_static`.
  - **Driving in reverse** (`F_thrust < 0`): sprocket pulls the **top run** taut over the idler
    (`T_top = T_static + |F_thrust|`), compressing the idler recoil spring with `F_idler = 2 T_static + |F_thrust|`!
    (This is why real crawler operators avoid sustained heavy reverse pushing — high top-run tension accelerates pin/bush
    wear and compresses the recoil spring, reducing ground-run slack control.)
- **Dynamic stone-jam / mud-packing recoil:** Packed clay or rocks caught between sprocket/idler and chain transiently
  reduce effective slack `Δs_jam`, driving the idler's prismatic joint back against `(F_0, k_rec)` so the player sees the
  idler recoil visibly instead of snapping the chain. *As built* (`decisions.md` §647): on the belt's tier, by
  `Guides::catch` for a stone and `Guides::stand_in` for clay.
- **Reflected inertia at sprocket (LOD tier only):** `J_ref = m_chain r_s² + Σ J_roller (r_s / r_roller)²` is added
  directly to the sprocket body's spin inertia in `kn-physics`. At full detail the links and rollers carry their own
  inertia.
- **At full detail** the static tension, sag and span tensions above are not imposed: they emerge from the link
  chain hanging between the idler on its grease cylinder and recoil spring and the sprocket, and TR-04's closed forms
  check them.

### 3.3 Internal running-gear resistance

Instead of a single opaque factor, internal track resistance `R_in` (acting between sprocket and track frame — never
pushing the chassis against the ground!) combines three physical terms validated against Bekker (1969) / Wong (2008,
§4.4, eq. 4.30: `R_in ≈ W (222 + 3 V)` N for `W` in tonnes and `V` in km/h):

```text
R_in = R_pin(T_mean, seal_state, ε_wear) + R_roller(N_load, bearing_health) + R_mesh(T_drive, v_belt, mud_pack)
```

- **Pin/bush articulation:** `μ_pin · (d_pin / p) · Σ T_wrap` (`μ_pin ≈ 0.04` oil-sealed, `0.09` greased, `0.18` dry/worn).
- **Bottom & carrier roller bearings:** `Σ μ_brg · (d_shaft / d_roller) · N_roller`; if an individual roller's oil seal
  fails and seizes (`catalogue/tracks.md`), its `μ_brg` jumps to steel-on-steel sliding (`0.35`), adding ~2–5 kN drag
  and wearing a flat spot on that roller!
- **Sprocket tooth meshing & mud packing:** Speed-dependent viscous/churning loss matching Bekker's `+3 V` N/t/(km/h)
  baseline and rising when sticky clay packs the sprocket root.

**As built** (`decisions.md` §1175): dry joints, rollers that stick and wear flat, and sprocket teeth worn to hooks add up to a drag on the chain, which the
track's motor gives.

---

## 4. Ground pressure, multi-pass compaction and grouser shear

### 4.1 Non-uniform road-wheel pressure distribution (NTVPM)

Real tracked vehicles do **not** have uniform rectangular ground pressure; peak pressure under each bottom road wheel
can be **1.5–2.5×** the nominal mean ground pressure `p_mean = W / (2 b L)` (Wong & Preston-Thomas 1988, NTVPM; Wong
2008, §4.2–4.3), which strongly governs sinkage on soft peat/mud!

- Each track defines `N_stat` bearing stations (`N_stat = 7–10` bottom rollers + raised front idler entry station + raised
  rear sprocket exit station; `raise > 0` engages only when the track sinks or climbs a steep obstacle).
- Each station spans longitudinal length `l_s` (typically roller spacing `0.35–0.50 m`) and shoe width `b`
  (`0.30–0.90 m`).
- **Track bridging stiffness:** Between adjacent road wheels, chain tension `T_ground` and shoe bending rigidity carry a
  portion of the load (`f_bridge = clamp(T_ground / (b · l_s · p_mean), 0.10, 0.45)`), redistributing load smoothly
  across stations so a tight track bridges soft pockets better than a slack track (Wong 2008, §4.3).
- Each station issues **one `PatchQuery`** (`kn-terrain-contact`, `3 × 3 = 9` samples across `b × l_s`, answering
  [`terrain.md` Open Question 6](terrain.md#102-open-questions)). At full detail each link on the ground run issues
  its own query.
- **Normal rows:** each station (LOD tier) or link (full detail) carries terrain's **elastoplastic ground row**
  (`terrain.md` §6.2.2): `k_u A` in series with a one-sided yield cap. It uses no Bekker tangent, so the first touch is
  not singular for Wong's `n < 1` soils (seven of his eleven mineral soils in Table 2.3). Where any code path still
  linearises the Bekker curve, its tangent must be capped at the solver's rigid ceiling (pre-validation 2026-12-12).
- The prototype (a 20 t crawler, 0.6 × 3.6 m tracks, 45.4 kPa mean) found pressure peaks under the road wheels change
  thrust by under 1.5 %, but sinkage under a peak is 1.8× (peak 1.5× the mean) to 3.7× (2.5×) the sinkage at mean
  pressure on sandy loam (`n = 0.7`): the distribution matters for sinkage, as Wong says.
- **Within-vehicle multi-pass:** Stations commit `PatchCommit` in strict travel order (front-to-rear moving forward;
  rear-to-front in reverse). The leading station compacts virgin soil to `z_1` and records pre-consolidation stress `p_u`;
  each trailing roller reads the pre-compacted cell in `PatchSample` and reloads along the stiff unloading–reloading
  slope `k_u` (`terrain.md` §3.1 & §3.3). Compaction resistance `R_c` and leading-edge bulldozing `R_b` (from
  `PatchSample.ahead_step`) act naturally at the leading engaged station!

### 4.2 Per-shoe 2D shear and grouser mechanics

`N_shoe = ceil(L / p) + 2` discrete shoe slots (`16–24` shoes on the ground run) advance with exact belt displacement
`s_belt = ∫ v_belt dt`. Each shoe `i` has plate width `b`, pitch `p`, continuous contact fraction `w_i ∈ [0, 1]` at the
entry/exit ramps, interpolated normal load `N_i` from neighbouring stations, and 2D ground-plane Dahl shear deformation
vector `z_i`:

```text
dz_i / dt = w_i · u_i − (|w_i · u_i| / K_eff) · z_i
```

integrated with the exact passive exponential step from legacy `kn-tracks/src/shear.rs` (`z(h) = z₀ e^−x + u h φ(x)`).
At full detail each link body on the ground run is a shoe, with its own state `z_i`.

**Discrete shoes read slightly high, and that is physical.** In the prototype, discrete shoes at a 0.19 m pitch
reproduced Wong's thrust–slip law within +3.6–4.4 % at 2 % slip and +1.2–1.9 % at 40 %, always high, because each rigid
shoe shears as a unit from touchdown: a real effect of order pitch/L. Thrust ripple from shoe entry was 0.15 %.
Drawbar pull per weight at 20 % slip came out 0.56 (sandy loam), 0.60 (LETE sand), 0.28 (clay, 38 % moisture) and 0.30
(snow), plausible against Wong's ch. 4 figures (soil values reproduced from memory of Table 2.3; verify before use as
an oracle).

**Rows** (pre-validation 2026-12-12). The shear enters the solver as rows, never as applied forces, in the **series
form** of `tyres-tracks-rail.md` §4.1: the soil's elastic shear spring in series with the tread damper, so at rest the
row is static friction by itself and a parked machine holds on 30° (TR-06).
- **LOD tier:** three **lumped tangential rows** a track (longitudinal, lateral and yaw moment about the track's
  centre), whose force and Jacobian come from the shoe integral (`∂F/∂v_frame`, `∂F/∂ω_frame`, `∂F/∂v_belt` from each
  shoe's Dahl tangent `τ_max/K · (1 − z/K)`). The longitudinal row couples the frame and the sprocket. With one normal
  row a station that is 26 rows a machine instead of 60.
- **Full detail:** a series row pair on each grounded link's contact.
- **As built (decisions §334):** the LOD tier's rows are per station, not lumped per track: each station's along and
  across series rows carry its cell's Dahl bristle, spring `F_max η / K` with the deflection `z`, tread compliance
  `|a| / (F_max η)` from the last step's slip, cap `F_max min(1, η)`; the normal row radiates as Lysmer's analog and,
  from §338, the along and across rows as Hall's sliding analog. Thrust meets Wong's continuous law within 3 %; TR-06
  holds undisturbed on dense sand and on the table's brittle loam (§338, issue #130 closed).
- **On the terrain's ground (decisions §349):** `GroundTrack` stands each station on the soil under its cell, rigid
  until the soil yields at `b l min(p(z), q_u)` at its depth under the virgin ground (Bekker's law over the track as
  one plate `b` wide), presses its rut with the pressure it carried, and pays the compaction of the ground ahead through
  one bounded row; the shear rows' radiation damping takes the soil's own elasticity where Das gives it. TR-01 on sandy
  loam: sinkage within 3.5 % of Wong's uniform-pressure `z₀`, compaction within 1.4 % of the rut's.
- **On links (decisions §547):** `Track::on_links(tension)` makes the belt the full tier's reduced model: a roller
  presses through the shoe under it and `√(T / b k)` of belt either side, not evenly over its cell, and the soil is let
  go between two rollers and sheared afresh by the next. Without it the run bears evenly, Wong's uniform track (TR-01).
- **On the terrain's slope (decisions §358):** where Das gives the soil's elasticity a station stands on its elastic
  punch under the yield, Bekker's pressure read at the whole depth it reached, and the rut it leaves is what yielded;
  the ground's heights, ruts and memory lie along the slope. TR-06 on 30° of the terrain's loam: drift under 0.05 µm
  in the minute, the shoes and the compaction row holding `W sin θ` within 0.6 %, its rear sunk 9 mm deeper than its
  front (§537). TR-01: sinkage +2.3 %, compaction
  that of the rut left.
- **On soil with no cited elasticity (decisions §538):** peat, silt, snow and crushed rock hold a station rigid until they
  yield, on the highest ground whose cells' centres its face covers, at the pressure of the depth it stands. Rested on
  the untouched ground its front had begun to come over, it stood on nothing until that was pressed.
- **Across a slope and on end (decisions §537):** the ground ahead is charged for each point across the shoes to the
  shoes' own plane there, not to one height for all of them; a track tipped past 45° stands on its edge, pushed back
  along the ground's normal. A crawler's belly is steel plates between its tracks (`Shoe::pan`), which carry it once
  its tracks have sunk that far.
- **De-tracking (decisions §537):** `Guides` holds each end of a track on its flange at the chain's settled tension.
  TR-05 on 25° of firm clay: a 20 t excavator set to 45 mm of sag turns a quarter turn down it, its tracks on; bled, it
  throws the outer one off its idler.

- **Grouser traction enhancement (Bekker 1956; Wong 2008, eqs. 2.41–2.44):**
  On deformable soil, each grouser of height `h_g` (`0.025–0.075 m` for single/double/triple steel grousers, `0` for flat
  road pads) shears both the bottom soil plane `A_i = b p w_i` and the two vertical soil side-walls along the grouser
  edges:
  ```text
  F_max,long,i = A_i · (c + σ_i tan φ) + 2 h_g p w_i · (c + K_0 · σ_i tan φ)
  ```
  where `K_0 = 1 − sin φ` (Jaky at-rest earth pressure coefficient, ≈ 0.45–0.65) and `σ_i = N_i / A_i`.
  - On **rigid asphalt/concrete** (`SurfaceClass::Rigid`): grouser height adds zero side-wall shear and steel-on-asphalt
    friction drops to `μ_steel ≈ 0.45–0.55` (dry) / `0.30–0.40` (wet), whereas rubber-pad shoes or rubber tracks hold
    `μ_rubber ≈ 0.80–0.95`! (Steel grousers on dry concrete skid and scratch, just like real excavators.)
  *As built* (decisions §848): `GroundTrack::wearing` grinds the bars down by what the shoes slip on the soil's grit.
- **Wong brittle hump softening (`K_r < 1`):** Tracking cumulative scalar slip `j_i` per shoe while on the ground run
  modulates peak-to-residual shear multiplier `η_hump(j_i, K_r, K_w)` from `PatchSample.shear` so spinning tracks on
  turf, firm clay or crusted snow lose 15–40% peak traction past `j_i > K_w`.
- **Grouser lateral anisotropy & bulldozing:** Moving laterally (skid steering), each shoe faces both base shear
  (`F_max,lat,i`) and **lateral passive soil bulldozing** against its embedded depth `z_lat = z_sinkage + h_g`
  (Hegedus / Steiling 1972; Wong 2008, §4.6) read from `PatchSample.side_rut_left/right`:
  ```text
  F_lat,bulldoze,i = p w_i · (c · z_lat · K_pc + ½ γ · z_lat² · K_pγ)
  ```

---

## 5. Skid steering and turning resistance

Skid steering emerges **directly** from integrating each shoe's 2D velocity `u_i = v_frame + ω_frame × r_i − v_belt · t̂`
across both left and right tracks — zero artificial yaw-damping hacks! In the LOD tier the yaw row of §4.2 makes the
turning moment implicit; at full detail it is the sum of the links' own rows.

Let the machine have weight `W`, track contact length `L`, track centreline tread `B`, and effective coefficient of
lateral resistance `μ_t` (including lateral shear + grouser/rut-wall bulldozing). By construction, our per-shoe
integral automatically satisfies the classical **Steiling (1972) / Kitano & Jyozaki (1976) / Wong (2008, §4.6)**
skid-steering mechanics:

1. **Turning resistance moment at pivot turn (uniform pressure check):**
   ```text
   M_r = Σ |x_i| · F_lat,i   →   μ_t · W · L / 4
   ```
   Requires opposite track thrusts `F_outer, F_inner = R_total / 2 ± M_r / B`.
2. **Instantaneous Centre of Rotation (ICR) longitudinal shift:** Under drawbar pull (e.g., dozer pushing a 50 m³ pile)
   or high-speed turn centrifugal force `m v ω_z`, the ICR shifts forward/rearward by `Δx_ICR` so lateral shoe forces sum
   to balance centrifugal load — tightening or widening the turn radius realistically as a function of blade load!
3. **Aspect ratio `L / B` limit (Wong 2008, §4.6.2):** For long narrow crawlers (`L / B > 1.8`), required outer thrust
   `μ_t W L / (4 B)` can exceed single-track soil thrust on deep mud or loose gravel, forcing counter-rotation or
   multi-point turns — and when `L / B` is reasonable (`1.2–1.6`), single-track braking turns smoothly.
4. **Regenerative / braking inner-track power:** In a steady wide turn, the inner track is dragged forward by the ground
   (`F_inner < 0`), feeding real regenerative torque back into its hydrostatic travel motor or steering brake!

---

## 6. De-tracking (derailment) and rubber tracks

### 6.1 De-tracking mechanics (plan 17.6a)

A track comes off its front idler (or rear sprocket) when lateral guidance is overwhelmed — most commonly when turning
sharply on a side slope, riding diagonally over a rock/rut wall, or running with a slack/under-greased track or broken
recoil spring.

At full detail de-tracking is contact geometry: the links' guide lugs ride against the idler, roller and sprocket
flanges, and a link that climbs a flange comes off. The criterion below is the **LOD tier's** reduced form, and TR-05
checks that both tiers derail in the same case.

At the front idler and rear sprocket entry/exit zones, the track experiences net lateral force `F_y,end` (from the outer
3 shoes + lateral bulldozing/rock contact) and flange retention capacity `F_y,cap`:

```text
s_ratio   = clamp(δ_sag / δ_crit, 0.0, 1.5)         (δ_crit ≈ 0.12–0.16 m steel; 0.07–0.10 m rubber)
F_y,cap   = T_run · tan(α_flange) · (1 − 0.7 · s_ratio) + F_guide · (1 − s_ratio)_+
```

where:
- `T_run` is the live tension entering that end (`T_ground` at sprocket forward, `T_top` at idler; low slack tension
  destroys `F_y,cap`!).
- `α_flange` is the idler/roller guide flange angle (`~55–65°` deep steel central flange; `~35–45°` shallow rubber guide
  lugs — so rubber tracks de-track at ~40–55% lower lateral load than steel!).
- `F_guide` scales with flange height, roller wear, and presence of rock guards (`tracks.md` option: adds `+35%`
  retention at the bottom rollers).
- **Climb progress integration:** While `|F_y,end| > F_y,cap` (or if tension falls to zero from a burst grease seal or
  snapped rubber cords), flange-climb displacement accumulates `d(y_climb)/dt = k_climb_rate · |v_belt| · (|F_y,end| − F_y,cap) / F_y,cap`.
  When `y_climb ≥ h_flange` (typically over `0.4–1.0 m` of belt travel — so brief bumps don't falsely derail!), the track
  enters `TrackState::Derailed`:
  - Sprocket teeth disengage from the chain (sprocket spins free against jamming friction; zero tractive drive on that side);
  - Undercarriage frame drops onto the skewed/wedged chain with high sliding drag (`μ ≈ 0.5–0.8`), pulling the machine
    sharply toward the derailed side;
  - Renderer switches that side's chain to a slack 12-segment draped catenary off the idler flange so the player sees the
    exact failure and repairs it on foot by bleeding grease, prying the track back on, and pumping grease to spec.

**Changed by `docs/decisions.md` §233 (2026-12-17).** The reduced form above had three unsourced constants (the 0.7,
`k_climb_rate` and `F_guide`'s +35 %). `kn-track` holds the link on with Nadal's flange limit,
`Y ≤ Q (tan δ − μ) / (1 + μ tan δ)`, `Q = 2 T sin(θ/2)` the load the runs press the link down with, and the link climbs
as the run's end slides across the wheel, coming off once it has slid the flange's reach `h / tan δ`. Slack tension
and shallow rubber lugs lower the limit by the same law (a 40° lug holds 0.46 of a 60° flange).

### 6.2 Rubber tracks (`track_rubber`) vs steel tracks (`track_chain`)

| Property | Steel track (`track_chain`) | Rubber track (`track_rubber`) |
| --- | --- | --- |
| Pitch & drive | 100–260 mm rigid steel links; positive sprocket tooth engagement | 72–152 mm embedded steel-core pitch (positive drive) or friction-drive drum (ag tractors) |
| Top-run bending & elasticity | Inextensible chain (catenary sag only) | Longitudinal steel-cord stiffness `EA ≈ 4–12 MN` + rubber bending hysteresis |
| Friction drive slip (ag) | N/A (positive tooth mesh; skips only at >3% pitch wear) | Capstan belt limit `T_tight / T_slack ≤ exp(μ_drum θ_wrap)` — wet mud on friction drum causes belt slip! |
| Road traction / damage | Low steel-on-asphalt grip (`μ ≈ 0.45–0.55`); high vibration & noise | High rubber grip (`μ ≈ 0.80–0.92`); low noise & zero road scarring |
| Failure modes | Pin/bush pitch elongation, roller seizure, de-tracking | Cord snapping from sharp rock cuts/overload (instant belt break!), chunking, easier de-tracking (`~0.5× F_y,cap`) |

**As built** (decisions §651): `Track::set_drum` holds a friction-driven band to `2 T₀ tanh(μθ/2)`, the capstan limit with
the two runs' tensions together kept at the band's stretch.
*And* (decisions §682): `Undercarriage::cords` gives a band its cords' stretch, so the adjuster's grease, stones and mud
tighten it by `EA`; `Guides::on_a_drum` drives it by a drum that mud makes slick, and `Guides::cut` and an overload
snap its cords, after which that side drives nothing. The traction lab's bench 3 has a 16 t tractor on such belts.

---

## 7. Cost at 240 Hz (excavator and bulldozer)

**All figures are estimates** (pre-validation 2026-12-12), from operation counts priced against Spike R's measured
costs (~2.8 µs a body a step, 318 ns a row a step at one substep with 4 + 1 sweeps; `spikes/reduced/RESULTS.md`).
None is measured in the real core. The first version of this table (29 µs, 32 µs and 19 µs a step) counted the
model's arithmetic and left out the solver rows and the running-gear bodies.

| Machine (2 tracks) | Full detail (links on rollers), a step | LOD tier, rollers as bodies (first design) | LOD tier, lean (rollers as spin states, lumped tangential rows) |
| --- | --- | --- | --- |
| **20 t Crawler Excavator** (`49` links, `0.60 m` shoes, `3.6 m` run) | ~0.4–1.0 ms (this file's estimate, §2) | 85–114 µs (the 22 running-gear bodies alone ~61 µs) | **35–64 µs** (rows ~20 µs at 3 a station; ~8 µs lumped) |
| **40 t Bulldozer** (`42` links, `0.66 m` shoes, `3.5 m` run, equalizer bar) | similar, scaled by link count | similar | similar |
| **Compact Rubber-Track Loader** (`450 mm` rubber track, `1.5 m` run) | not estimated | not estimated | not estimated |

**Measured at full detail (TR-08, 2026-12-22, decisions §547).** One track of 49 links under half the 20 t crawler, one
core of a cloud machine, release build: 8–11 ms a step standing and driving at 1 m/s at 0–10 % slip, 20–30 ms at 30 %
slip, 120–150 ms turning on the spot, where some twenty shoes slide on their friction ellipses at once. The estimate above
counted bodies and rows; the time goes into one block of 140–220 one-sided rows solved exactly, `n³` a pivot, 50 to 250
times a step. Until the speed phase brings it down the full tier is for tests, labs and slow motion, not for a scene.

**Fleets** (a 60 fps frame, wall time on `consistency.md` §3.1's one divisor, 4.0 P-units; it was written at `kernels-and-fleets.md`'s idle-bench ~5.1 effective P-cores):
- 20 crawler machines, all in the lean LOD tier: ~5.1 P-core ms of work, **~1.3 ms wall**, about twice the shared
  0.60 ms row for tyres, tracks and rail (`consistency.md` §3.1, rebalanced 2026-12-12);
- 20 machines, 2 full + 18 at LOD1 (six stations a side, 60 Hz): ~1.0 P-core ms, **~0.25 ms wall**, which fits;
- at full detail with links (1.6–4 P-ms a frame a machine, 0.4–1.0 ms of wall), the shared frame's traction row
  holds **one** machine, the player's, beside the LOD0 vehicles' tyres; a second or third near the camera only when
  the budget manager has room, and only once C2 measures the link chain on the Ω core.

The budget is met only with LOD (`tyres-tracks-rail.md` §6.2).

---

## 8. Track validation cases

| ID | Test case | Published reference | Quantity checked | Tolerance |
| --- | --- | --- | --- | --- |
| **TR-01** | **Uniform track sinkage & compaction drag** | Wong (2008), ch. 4 worked examples (sandy loam 15% MC & U.S. snow) | Sinkage `z₀`, compaction resistance `R_c`, gross thrust `F(i)` and net drawbar pull vs slip `i ∈ [0, 80%]` | `≤ 5%` vs Wong's continuous closed form, **or** `≤ 1e-6` vs the exact shoe-sum closed form. (The first `≤ 2%` cannot be met at a 0.19 m pitch: discrete shoes read 1.2–4.4 % high, a real rigid-shoe effect.) |
| **TR-02** | **Non-uniform road-wheel pressure peaks** | Wong & Preston-Thomas (1988); Wong (2008) §4.3 | Peak-to-mean ground pressure ratio under 7 rollers vs tension `T_static` (`1.4–2.2×`) | Within published NTVPM envelope (`±10%`) |
| **TR-03** | **Skid-steering turning moment & thrusts** | Wong (2008) §4.6; Steiling (1972); Kitano & Jyozaki (1976) | Pivot-turn moment `M_r = μ_t W L / 4`, steady-turn outer/inner thrusts `F_o, F_i = μ_r W/2 ± M_r/B`, ICR shift with centrifugal load | `≤ 3%` analytical pivot; `≤ 10%` steady turn |
| **TR-04** | **Grease adjuster, catenary sag & reverse idler load** | Meriam & Kraige (2012) §5/8; Wong (2010) ch. 9; ISO 606 | Pitch radius `r_s`, static tension `T(V_grease)`, top-run sag `δ = w l² / (8 T)`, idler load jump in reverse (`+F_thrust`) | `≤ 1e-6` vs closed form |
| **TR-05** | **De-tracking threshold vs tension** | Undercarriage lateral flange geometry & tension balance | Properly tensioned track (`δ = 45 mm`) holds 25° side-slope turn; slack track (`δ = 130 mm`) derails cleanly within 1 m travel | Exact state transition; zero NaN/explosion |
| **TR-06** | **Standstill on 30° slope** | Static equilibrium (`W sin 30° ≤ F_max`) | 20 t excavator parked with travel brakes engaged on 30° firm loam holds for 60 s, undisturbed; then kept awake and rocked by the house slewing | Undisturbed: `< 0.5 mm` total drift; rocked: as `tyres.md` L3 (creep ≤ 0.05 mm/min after 10 s, ≤ 1 mm after the first settle) |
| **TR-07** | **Tier agreement** (as built: §547's table) | The full-detail link model | Thrust–slip, sinkage, pivot-turn moment and derailment case (TR-05) for the same machine and ground in both tiers; switching tiers and back | Thrust and moment within 5 %; sinkage within 10 %; same derailment outcome; belt phase, speed, tension and shoe shear state conserved across a switch |
| **TR-08** | **Full-detail cost** | Stress bench C2 on the Ω core | Link-chain machine at 240 Hz | Measured before `kn-track`'s full tier is built; the fleet plan in §7 is re-set from it |

---

## 9. References

- Bekker, M. G. (1956). *Theory of Land Locomotion*. University of Michigan Press.
- Bekker, M. G. (1969). *Introduction to Terrain-Vehicle Systems*. University of Michigan Press. ISBN `978-0-472-04144-2`.
- Canudas de Wit, C., Olsson, H., Åström, K. J., & Lischinsky, P. (1995). A new model for control of systems with friction. *IEEE Transactions on Automatic Control*, 40(3), 419–425. DOI `10.1109/9.376053`.
- Dahl, P. R. (1968). *A Solid Friction Model*. The Aerospace Corporation, Report TOR-0158(3107-18)-1.
- ISO 606:2015. *Short-pitch transmission precision roller and bush chains, attachments and associated chain sprockets*.
- Janosi, Z., & Hanamoto, B. (1961). The analytical determination of drawbar pull as a function of slip for tracked vehicles in deformable soils. *Proc. 1st Int. Conf. on the Mechanics of Soil–Vehicle Systems*, Turin, pp. 707–736.
- Kitano, M., & Jyozaki, H. (1976). A theoretical analysis of steerability of tracked vehicles. *Journal of Terramechanics*, 13(4), 241–258. DOI `10.1016/0022-4898(76)90045-8`.
- Meriam, J. L., & Kraige, L. G. (2012). *Engineering Mechanics: Statics* (7th ed.). John Wiley & Sons. ISBN `978-0-470-61473-0`.
- Steiling, H. (1972). *Untersuchungen über das Lenkverhalten von Gleiskettenfahrzeugen*. Dissertation, TU München.
- Wong, J. Y. (2008). *Theory of Ground Vehicles* (4th ed.). John Wiley & Sons. ISBN `978-0-470-17038-0`.
- Wong, J. Y. (2010). *Terramechanics and Off-Road Vehicle Engineering* (2nd ed.). Butterworth-Heinemann. ISBN `978-0-7506-8561-0`.
- Wong, J. Y., & Preston-Thomas, J. (1988). Parametric analysis of tracked vehicle performance using an advanced computer simulation model (NTVPM). *Proc. IMechE Part D: Transport Engineering*, 202(2), 101–108. DOI `10.1243/PIME_PROC_1988_202_161_02`.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-tyres-tracks.md` (§6.4, corrections 17–21) and the parent agent's ruling on
correction 19.
- §2: **tracks keep the signed fidelity contract** (parent's ruling): real links on rollers at full detail; the
  analytic shoe belt only as a LOD tier, with a tier-agreement test (TR-07). The full-detail cost is this file's own
  estimate from Spike R's measured body and row costs, to be measured in C2 before building (TR-08).
- §2, §3.2, §7: rollers as `kn-track` spin states **in the LOD tier only** (correction 18, partly applied: at full
  detail the links must ride on real rollers, so the rollers stay revolute bodies there). Costs replaced with the
  report's estimates (correction 17).
- §4.1: terrain's elastoplastic row for station and link normals; any Bekker tangent capped (correction 21). Prototype
  pressure-peak results recorded.
- §4.2: series rows, no low-speed hand-off; three lumped tangential rows in the LOD tier; the discrete-shoe bias
  recorded. §8: TR-01's tolerance 5 % or the shoe-sum form (correction 20); TR-06 rocked; TR-07, TR-08 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C2, C3, C4, `docs/decisions.md` §27): real
links on rollers at full detail and the analytic belt only as a LOD tier are confirmed; one machine's link chain
(the player's) is counted in the traction row of the shared frame, now 0.60 ms, and `lod-systems.md` §1 and `lod.md` §2
price it; the full-detail count is `lod.md`'s; the fleet figures restated on the one divisor, 4.0 P-units.
