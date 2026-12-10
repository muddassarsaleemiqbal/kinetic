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
| `shear.rs` | **Keep & extend** | Exact exponential Dahl/LuGre dissipative bristle form of Janosi–Hanamoto (`dz/dt = u − |u| z / K`, `φ(x) = (1 − e^−x)/x`) with exact passive dissipation on reversal and analytical tangent `∂z/∂u`. | Ductile-only `K_r = 1`. Extend with Wong & Preston-Thomas brittle peak-and-residual softening (`K_r < 1`), grouser side-wall shear `2 h_g`, and low-speed handoff to `kn-physics` static friction rows. |
| `theory.rs` | **Keep** | Wong (2008) closed-form references (ground pressure, Bekker sinkage, compaction resistance, uniform thrust, skid-steering turning moment `μ_t W L / 4`). | Keep directly as analytical validation references. |
| `track.rs`, `spec.rs` | **Replace** | Station + moving-shoe architecture with continuous entry/exit plate share `w ∈ [0, 1]`. | Fake upwind per-station rut advection (replaced by real persistent ruts in `kn-terrain` fine patches), unverified single-number internal resistance, and steel-only assumption (add rubber tracks and de-tracking state). |
| `soil.rs`, `terrain.rs` | **Drop** | — | Duplicated Bekker soil tables and flat `Plane` trait. Consume `kn-terrain-contact`'s `PatchQuery`/`PatchSample`/`PatchCommit` exclusively so digging and driving share one terrain core (plan 5.3). |
| `solve.rs`, `body.rs` | **Drop** | Linearised implicit contact formulation (`M + h C + h² K`). | Standalone single-body 6×6 implicit solver outside the multibody world — could not couple accurately to a swinging excavator upper house, hydraulic boom cutting forces, or oscillating dozer track frames. Replaced by direct `kn-physics` `ExternalRow` + `BodyDamping` coupling. |

---

## 2. Architecture choice: real link chains vs hybrid discretised-shoe model

Plan 17.6a requires that a track can de-track from its idler, shear soil by Wong's terramechanics, and run at full 240 Hz
inside the monster-scene budgets (plan 17.3, 23). [`docs/catalogue/tracks.md`](../catalogue/tracks.md) suggested making
each link a body in the solver with a reduced band at distance. Before committing, we compare both approaches
quantitatively against `kn-physics`'s measured benchmarks (`docs/decisions.md` entry 10, Apple M4 release build):

| Criterion | Option A: Full articulated link chain (`kn-physics` rigid links) | **Option B (Recommended): Hybrid discretised-shoe & running-gear model** |
| --- | --- | --- |
| Bodies & constraints per 20 t excavator (49 links × 2 sides) | 98 link bodies, 98 revolute joints, 2 closed loops, ~140–180 active contacts/side = **~320 constraint rows** | Track frames + 2 sprockets + 2 idlers (prismatic recoil) + rollers as real `kn-physics` bodies; belt represented by 20–24 active ground shoes + analytical catenary top run |
| Measured / estimated CPU cost at 240 Hz (4 steps/frame) | Single 50-link chain with friction in `kn-physics` = **5.6 ms/step** (`decisions.md` #10). Two closed 49-link chains + teeth/roller contacts = **12–18 ms/step = 48–72 ms/frame** (4× over entire 16.7 ms frame!) | **~29 µs/step = ~0.12 ms/frame** for a 20 t excavator; **~32 µs/step = ~0.13 ms/frame** for a 40 t dozer (~150× faster) |
| Scaling to 4 excavators + 4 dozers (`terrain.md` T6) | **~450 ms/frame** (2 fps — impossible) | **~1.0 ms/frame** across all 8 tracked machines |
| Physical fidelity (ground pressure, grouser shear, skid steering, recoil tension, polygonal action, de-tracking) | Full link-level collision, but hard to avoid tooth-contact jitter and numerical pitch drift at 240 Hz | Exact Wong/Bekker non-uniform road-wheel pressure, exact per-shoe Dahl–Janosi–Wong 2D shear, exact catenary grease-adjuster tension, exact flange-climb de-tracking + detached sagging chain visual |
| Visual fidelity (plan 14.2) | Rigid mesh per body | Instanced shoe/link meshes placed at exact chain phase along rollers, sprocket teeth, idler recoil pose, and real catenary sag `δ = w l² / (8 T)` (visually indistinguishable on-track; spawns a 10–14 link loose drape chain on de-tracking) |

**Decision: Option B (Hybrid Discretised-Shoe & Running-Gear Model)** for all tracked machines (excavators, dozers,
crawler cranes, rubber-tracked compact loaders and tractors). Every mechanical interface the player touches — hydraulic
travel motor → planetary final drive → **real revolute sprocket body**, **real prismatic idler body** on its grease
cylinder and recoil spring, **oscillating equalizer-bar track frames** on dozers, **spinning/seizable bottom and carrier
rollers** — lives as real `kn-physics` bodies and joints, while the closed track loop itself is solved analytically +
per-shoe without paying 300+ internal loop-contact rows per machine.

*(Note: This refines [`docs/catalogue/tracks.md`](../catalogue/tracks.md) line 20, which assumed per-link solver bodies
near the camera; we flag updating that catalogue note in [`tyres-tracks-rail.md` §9](tyres-tracks-rail.md#9-risks-and-open-questions).)*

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
  idler recoil visibly instead of snapping the chain.
- **Reflected inertia at sprocket:** `J_ref = m_chain r_s² + Σ J_roller (r_s / r_roller)²` is added directly to the
  sprocket body's spin inertia in `kn-physics`.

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
  [`terrain.md` Open Question 6](terrain.md#102-open-questions)).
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
across both left and right tracks — zero artificial yaw-damping hacks!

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

### 6.2 Rubber tracks (`track_rubber`) vs steel tracks (`track_chain`)

| Property | Steel track (`track_chain`) | Rubber track (`track_rubber`) |
| --- | --- | --- |
| Pitch & drive | 100–260 mm rigid steel links; positive sprocket tooth engagement | 72–152 mm embedded steel-core pitch (positive drive) or friction-drive drum (ag tractors) |
| Top-run bending & elasticity | Inextensible chain (catenary sag only) | Longitudinal steel-cord stiffness `EA ≈ 4–12 MN` + rubber bending hysteresis |
| Friction drive slip (ag) | N/A (positive tooth mesh; skips only at >3% pitch wear) | Capstan belt limit `T_tight / T_slack ≤ exp(μ_drum θ_wrap)` — wet mud on friction drum causes belt slip! |
| Road traction / damage | Low steel-on-asphalt grip (`μ ≈ 0.45–0.55`); high vibration & noise | High rubber grip (`μ ≈ 0.80–0.92`); low noise & zero road scarring |
| Failure modes | Pin/bush pitch elongation, roller seizure, de-tracking | Cord snapping from sharp rock cuts/overload (instant belt break!), chunking, easier de-tracking (`~0.5× F_y,cap`) |

---

## 7. Cost at 240 Hz (excavator and bulldozer)

Measured/projected per-machine cost on Apple M4 (10 cores, 240 Hz = 4 steps per 60 fps frame):

| Machine (2 tracks) | Stations / track | Active shoes / track | `PatchQuery` (9 pts/st) | Station Bekker + Dahl shoes + row assembly | `PatchCommit` | Total / 240 Hz step (1-thread) | Total / 60 fps frame (parallel) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **20 t Crawler Excavator** (`49` links, `0.60 m` shoes, `3.6 m` run) | 9 (7 bottom + idler + sprocket) | 20 | 9 µs | 12 µs | 8 µs | **29 µs** | **0.12 ms** (1 machine) |
| **40 t Bulldozer** (`42` links, `0.66 m` shoes, `3.5 m` run, equalizer bar) | 10 (8 bottom + idler + sprocket) | 22 | 10 µs | 14 µs | 8 µs | **32 µs** | **0.13 ms** (1 machine) |
| **Compact Rubber-Track Loader** (`450 mm` rubber track, `1.5 m` run) | 6 (4 bottom + idler + sprocket) | 15 | 6 µs | 8 µs | 5 µs | **19 µs** | **0.08 ms** (1 machine) |

At **8× scale** (8 dozers + 8 excavators = 16 heavy tracked machines simultaneously on deformable mud/loam), total track
contact cost is `16 × 0.13 ms / ~4× parallel speedup ≈ 0.52 ms/frame` — less than 4% of the 16.7 ms frame!

---

## 8. Track validation cases

| ID | Test case | Published reference | Quantity checked | Tolerance |
| --- | --- | --- | --- | --- |
| **TR-01** | **Uniform track sinkage & compaction drag** | Wong (2008), ch. 4 worked examples (sandy loam 15% MC & U.S. snow) | Sinkage `z₀`, compaction resistance `R_c`, gross thrust `F(i)` and net drawbar pull vs slip `i ∈ [0, 80%]` | `≤ 2%` vs Wong closed form |
| **TR-02** | **Non-uniform road-wheel pressure peaks** | Wong & Preston-Thomas (1988); Wong (2008) §4.3 | Peak-to-mean ground pressure ratio under 7 rollers vs tension `T_static` (`1.4–2.2×`) | Within published NTVPM envelope (`±10%`) |
| **TR-03** | **Skid-steering turning moment & thrusts** | Wong (2008) §4.6; Steiling (1972); Kitano & Jyozaki (1976) | Pivot-turn moment `M_r = μ_t W L / 4`, steady-turn outer/inner thrusts `F_o, F_i = μ_r W/2 ± M_r/B`, ICR shift with centrifugal load | `≤ 3%` analytical pivot; `≤ 10%` steady turn |
| **TR-04** | **Grease adjuster, catenary sag & reverse idler load** | Meriam & Kraige (2012) §5/8; Wong (2010) ch. 9; ISO 606 | Pitch radius `r_s`, static tension `T(V_grease)`, top-run sag `δ = w l² / (8 T)`, idler load jump in reverse (`+F_thrust`) | `≤ 1e-6` vs closed form |
| **TR-05** | **De-tracking threshold vs tension** | Undercarriage lateral flange geometry & tension balance | Properly tensioned track (`δ = 45 mm`) holds 25° side-slope turn; slack track (`δ = 130 mm`) derails cleanly within 1 m travel | Exact state transition; zero NaN/explosion |
| **TR-06** | **Standstill on 30° slope** | Static equilibrium (`W sin 30° ≤ F_max`) | 20 t excavator parked with travel brakes engaged on 30° firm loam holds for 60 s | `< 0.5 mm` total drift (zero creep) |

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
