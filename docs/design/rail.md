# Rail wheel–rail contact and network design

Detailed physical specification for Kinetic's rail contact, coupler/buffer and track-network models (`kn-rail-network`,
`kn-rail`, Phase 1d; plan sections 12.1, 17.6, 17.6a; catalogues [`docs/catalogue/rail.md`](../catalogue/rail.md) and
[`docs/catalogue/world.md`](../catalogue/world.md)). Rail is new to the rebuild (no legacy crate to audit).

See [`tyres-tracks-rail.md`](tyres-tracks-rail.md) for zero-creep standstill (series rows), 240 Hz multibody coupling, determinism,
monster scene C3 (40-wagon train through switches), crate layers and lab benches.

**Clean-room rule:** Every equation and table below comes from published railway vehicle dynamics literature and
standards (Kalker, Polach, Wickens, Iwnicki, Nadal, Hertz, EN 13715, EN 13674-1, EN 14363, EN 15302, EN 15551, UIC 541-4,
AAR S-100). Nothing is derived from any other game.

---

## 1. Wheel–rail contact geometry

### 1.1 Profiles and precomputed contact lookup table

Wheelsets run on standard gauge (`G = 1,435 mm`, parameterised so narrow `1,000/1,067 mm` and broad `1,520/1,668 mm`
gauges use the exact same code) with back-to-back distance `B_b = 1,360 mm` (standard gauge, leaving `~6.5–8.5 mm`
flangeway clearance per side before flange contact). Supported profile pairs:
- **Conical treads** (`1:40` and `1:20` straight taper with `70°` flange face — exact analytical benchmark for Klingel
  hunting and vintage stock);
- **Worn / S-profiles:** **EN 13715 S1002** (European standard hollow-worn tread, `70°` flange) and **AAR 1B**
  (North American freight) paired with **EN 13674-1 60E1 / 49E1** flat-bottom rails inclined inward at `1:40` or `1:20`.
- **Profile wear state `w_prof ∈ [0, 1]`:** Blends linearly between fresh S1002 (`λ_e ≈ 0.08–0.12`) and hollow-worn
  profile (`λ_e ≈ 0.25–0.40`), lowering critical hunting speed as wheels accumulate mileage (catalogue `rail.md`:
  re-profiling restores `w_prof → 0` and reduces `r₀`).
  - **As built** (`decisions.md` §653): no blend. Each wheel's profile wears where it runs by its creep forces' work
    (`Wheelset::wear_profile`), the worn pair gets its own table (`Wheelset::profile`), and `Wheelset::turn_wheels` is
    the lathe.

**Runtime geometry lookup (`ContactTable`):** Searching two 2D spline curves for rigid-body penetration every 240 Hz step
is wasteful and brittle. Instead, at load time (once per `(wheel_profile, rail_profile, rail_cant, gauge_delta)` pair),
an exact rigid-penetration profile solver computes a **128-entry 1D table** over lateral wheelset shift
`y ∈ [−15 mm, +15 mm]` (~6 KiB per pair, interpolated via monotonic cubic Hermite splines in `O(1)`):

| Output field per wheel (left & right) | Symbol | Physical role |
| --- | --- | --- |
| Primary (tread) contact location & rolling radius | `(y_c1, z_c1, r_1)` | Rolling radius difference `Δr = r_L − r_R` drives self-steering in curves & Klingel hunting! |
| Primary contact angle | `γ_1` (`1.5°–20°`) | Projects normal load `N_1` laterally (`Q tan γ_1`, gravitational restoring stiffness) |
| Primary curvature sum & ellipticity | `(A_1 + B_1, (B_1 − A_1)/(A_1 + B_1))` | Hertzian contact semi-axes `(a_1, b_1)` |
| Secondary (flange) contact flag, gap & angle | `(has_2, g_2, γ_2, r_2)` | **Two-point contact** (tread + `68°–70°` flange root simultaneously in sharp curves!) |
| Wheelset roll angle `φ_w(y)` & vertical lift `z_w(y)` | `(φ_w, z_w)` | Kinematic constraint rise as the flange climbs the gauge corner |

*(Decisions §317: the rows read each wheel alone, from a table of one wheel seated at its own offset, 0.1 mm apart:
the wheelset's shift plus the `r φ` its underside swings as it rolls. A flange's places each keep their own rigid height
across the leap from tread to flange, and a yawed wheel touches at its contact lead.)*

### 1.2 Hertzian elastic normal contact

Steel-on-steel normal compliance follows Hertz (1882) (Johnson, *Contact Mechanics*, 1985, ISBN `978-0-521-34796-9`,
ch. 4; `E = 210 GPa`, `ν = 0.28`, `E* = E / (2 (1 − ν²)) = 113.9 GPa`):

```text
Normal force:        N = K_H · δ_n^(3/2)       (K_H ≈ 8.5–11.5 × 10¹⁰ N/m^(3/2) for R_w = 0.46 m on 60E1)
Contact ellipse:     a = m(θ_c) · (3 N / (4 E* (A + B)))^(1/3)
                     b = n(θ_c) · (3 N / (4 E* (A + B)))^(1/3)
```

**How the ellipse is worked out, and worked out once.** The axis ratio `b/a` is found by sixty halvings of the
range against Johnson's `B/A`, and each halving needs `K(e)` and `(K(e) − E(e))/e²`, which the
arithmetic–geometric mean gives in twelve steps apiece. The ratio depends on the curvatures alone, so it is solved
once as a shape (`kn_rail::hertz::shape`) and then loaded as often as wanted (`patch_of`): the rail rows ask for
two loads on the same wheel every step, a reference load and the step's own, and before this they solved the
ellipse twice over and ran the means twice within each halving. The answers are the same to the last bit, which a
test checks over every curvature against every load (decision §1413).

where `(m, n)` are the standard Hertz ellipticity coefficients tabulated against `cos θ_c = |B − A| / (A + B)` (32-entry
compile-time table). For a 100 kN wheel load (`20 t` axle), `a ≈ 6–8 mm`, `b ≈ 4–6 mm`, static Hertzian deflection
`δ_n ≈ 0.09 mm`, and tangent stiffness `K_n = 1.5 K_H √δ_n ≈ 1.6 × 10⁹ N/m` — **far too stiff for explicit forces at
240 Hz**, so rail normal and flange contacts enter `kn-physics` strictly as unilateral compliant/rigid constraint rows
(see [`tyres-tracks-rail.md` §4](tyres-tracks-rail.md#4-coupling-to-kn-physics-and-determinism)).

---

## 2. Creep forces: Polach (1999 / 2005) vs Kalker FASTSIM

### 2.1 Creepage definitions

At each active contact patch (1 or 2 per wheel) with contact-frame axes `x` (along rail), `y` (lateral in contact plane,
tilted by `γ`), `n` (normal), forward speed `V = max(|v_x|, v_min)` and spin `ω_n` about `n`:

```text
Longitudinal creepage:  ξ_x = (v_wheel,x − v_rail,x) / V   ≈ (V − r_c ω_y − s_0 ψ̇) / V  (sign: opposes slip)
Lateral creepage:       ξ_y = (v_wheel,y − v_rail,y) / V
Spin creepage:          φ   = (ω_wheel · n) / V            ≈ (ω_y sin γ + ψ̇ cos γ) / V
```

Note the spin term `ω_y sin γ / V ≈ sin γ / r_c`: even on straight track, a flange contact at `γ = 70°` generates massive
spin creepage `φ ≈ 2.0 m⁻¹`!

### 2.2 Algorithm comparison and choice

| Criterion | Kalker Linear Theory (1967) | Kalker FASTSIM (1982) | **Polach (1999 / 2005) (Recommended)** |
| --- | --- | --- | --- |
| Small-creepage accuracy (hunting & curving) | Exact | Exact (within ~2%) | **Exact** (uses exact Kalker `C₁₁, C₂₂, C₂₃` table) |
| Saturation & combined creep/spin | Unbounded (wrong past ~0.5% creep) | Numerical strip integration (`10×10` grid) | **Closed-form analytical** saturation + spin coupling |
| High-slip traction / falling adhesion (`μ(v_s)`) | None | Constant `μ` only (misses negative slip slope of locomotives!) | **Native Polach (2005) `μ(w)` + `(k_A, k_S)`** — reproduces real locomotive adhesion-limit curves! |
| Cost per contact patch (Apple M4), creep arithmetic only | ~0.03 µs | ~2.5–4.0 µs | **~0.07–0.29 µs** a wheel (estimate) |

**Decision:** **Polach (1999, 2005)** as the runtime creep-force solver, validated in unit tests against both Kalker's
exact linear coefficients (`C₁₁, C₂₂, C₂₃`) and a reference FASTSIM implementation!

**What a wheelset really costs** (pre-validation 2026-12-12; estimate from operation counts and Spike R's measured
318 ns a row a step at one substep; not measured in the real core). The first figure, ~0.08 µs a patch, was the
Polach arithmetic only. A wheelset carries a rigid tread normal on each wheel, two creep rows on each, and a flange
row on one in two-point contact: its rows are ~2.2 µs, so **a wheelset is about 2.4–2.8 µs a step**. For C3's 172
wheelsets that is ~1.9 ms a frame of contact work, before the train's bodies (§7).

### 2.3 Polach (1999 / 2005) equations

Given Hertzian semi-axes `(a, b)`, shear modulus `G = E / (2(1 + ν)) = 82.0 GPa`, normal load `N`, Kalker coefficients
`(C₁₁, C₂₂, C₂₃)` interpolated from Kalker (1990) vs `a/b`, and adhesion-limit reduction factors `(k_A, k_S)`
(`k_A = 1.0, k_S = 0.4` dry clean; `k_A = 0.3, k_S = 0.1` wet; Polach 2005, Table 1):

```text
Slip velocity:              w = V · √(ξ_x² + ξ_y²)
Falling friction (2005):    μ(w) = μ_0 · [(1 − A_μ) · exp(−B_μ · w) + A_μ]
                            (dry: A_μ = 0.40, B_μ = 0.60 s/m; wet: A_μ = 0.40, B_μ = 0.20 s/m)

Modified lateral creepage (spin through Kalker's own linear coupling; decisions §238):
    ξ_y,C = ξ_y + φ · √(a b) · (C₂₃ / C₂₂)
    ξ_C   = √(ξ_x² + ξ_y,C²)

Tangential stress gradient (Kalker coefficients C₁₁, C₂₂):
    ε_x   = (1 / 4) · (G π a b C₁₁ / (μ N)) · ξ_x
    ε_y   = (1 / 4) · (G π a b C₂₂ / (μ N)) · ξ_y,C
    ε     = √(ε_x² + ε_y²)

Polach (2005) combined adhesion/slip force magnitude (eq. 9):
    F     = −(2 μ N / π) · [ (k_A · ε) / (1 + (k_A · ε)²) + atan(k_S · ε) ]

Resolved components (along ε, so each keeps its own Kalker slope; decisions §238):
    F_x   = F · (ε_x / ε)
    F_y   = F · (ε_y / ε)
```

*(Note: At small creepage `ε → 0` with `k_A = k_S = 1`, `F → −(4 μ N / π) ε = −G a b C · ξ` — recovering Kalker's exact
linear theory!)*

**Creep as series rows, with no stiction hand-off** (pre-validation 2026-12-12). Polach enters the solver as two
**series creep rows** a wheel (`tyres-tracks-rail.md` §4.2), never an applied force (its explicit stability number is
55 at 0.5 m/s). In series form the creep row is a pure damper, `c = G a b C₁₁ / V`, with no carcass spring; Polach's
force is its bound and its secant `F/ξ` its coefficient, frozen from the last solved state. Its compliance
`γ = V / (h G a b C₁₁)` goes to zero at rest, so the row becomes static friction by itself. The first design's
hand-off to static rows below 0.20 m/s is dropped, with its force step. The spin's lateral force rides on every
patch's across row as the tread's own slip, `drift = −√(ab) (C₂₃ / C₂₂) (ω · n)`, the equivalent creepage above, with
no row of its own; Kalker's spin moment `M_z` (a few N m on a flange patch) is left out (`decisions.md` §318).

---

## 3. Adhesion, contamination, sanding and wheel flats

### 3.1 Rail-head adhesion states

Per-segment rail-head surface condition (updated by weather & seasonal leaf-fall zones along wooded corridors; Polach
2005; Arias-Cuevas et al., *Proc. IMechE Part F* 224(3), 2010, DOI `10.1243/09544097JRRT308`; Lewis, Lewis & Olofsson,
*Wear* 271(1–2), 2011, DOI `10.1016/j.wear.2010.10.035`):

| Rail-head condition | Peak adhesion (not Polach's `μ_0`; decisions §238) | Polach `A_μ` | Polach `B_μ` (s/m) | `k_A / k_S` | Operational effect |
| --- | --- | --- | --- | --- | --- |
| **Dry clean rail** | `0.35–0.42` | `0.40` | `0.60` | `1.0 / 0.4` | Full locomotive tractive effort (`~33–38%` adhesive weight) |
| **Wet rail (rain / dew)** | `0.18–0.24` | `0.40` | `0.20` | `0.3 / 0.1` | Wheel-slip protection / throttle feathering needed on grades |
| **Autumn crushed leaves (black film)** | `0.03–0.07` | `0.50` | `0.15` | `0.2 / 0.08` | Severe wheelspin & dramatic brake-distance extension (`3–5×`!) |
| **Wet/leaves + active sanding** | `0.22–0.32` | `0.45` | `0.35` | `0.6 / 0.25` | `sander` sprays silica sand onto rail head, restoring grip for ~15 m |
| **Flange face (dry / lubricated)** | `0.35` / `0.12` | `0.40` | `0.50` | `1.0 / 0.4` | Curve flange lubricators cut wear and raise Nadal derailment margin |

- **Conditioning by passing axles:** Each passing wheelset scrubs a small fraction of water/leaf film off the rail head
  (stored as a tiny 2-byte per-10 m rail-head contamination state on active track edges), so trailing locomotives and
  rear wagons see slightly better adhesion than the leading axle — a real railway phenomenon!
- **Sander (`catalogue/rail.md`):** Actuating the locomotive air-blown sander consumes sand mass (`~0.5–1.5 kg/min` per
  nozzle) and deposits a short-lived sand strip along the rail edge that raises `μ_0` for that wheelset and immediately
  following axles.
- **As built** (`decisions.md` §649): `Network::keep_heads` keeps water, leaves and sand every 2 m of an edge,
  `Wheelset::wear_track` scrubs them and `Sander` sands. `kn_couple_weather::Rails` (§754) wets them with rain, dew,
  frost and snow from a rail's own heat balance, and drops leaves on them from the woods beside the line in autumn.
  A `Lubricator` greases the gauge face and the flanges carry the grease on (decisions §849).

### 3.2 Wheel flats from locked slides

When a tread or disc brake locks a wheelset (`ω_y ≈ 0` while `|V| > 1.5 m/s`), sliding friction energy `E_slide =
|F_x| · |V| · Δt` abrades a flat chord on the wheel tread (Archard steel wear law; `L_flat` grows as `(k_flat E_slide)^(1/3)`):
- A flat of chord length `L_flat` (`20–80 mm`, depth `d_flat = L_flat² / (8 r₀) ≈ 0.1–1.7 mm`) adds a periodic radial
  dip `Δr_flat(θ)` once per wheel revolution to the contact height in §1.1.
- Result: real high-frequency axlebox impact loads (which can damage bearings/rails at speed) and the unmistakable
  rhythmic wheel-flat beat fed to the audio engine!
- **As built** (`decisions.md` §640): each wheel keeps its flats at their angles. A locked slide past 1.5 m/s wears a
  level cap by Archard's law; over it the axle sinks and its contact leads as the wheel stands on the flat's nearer
  end, meaned over the step's sweep, so a wheel stood on its flat takes a push to start. The blow is far shorter than a
  step: `Wheelset::blows` gives its speed, `min(V, √(a r)) L / r`, for the sound and the damage.

---

## 4. Nadal derailment, flange climb and gauge spread

### 4.1 Nadal's criterion and physical flange climb

Let `Y` be the net lateral force pushing the flanging wheel outward against the rail gauge face and `Q` be the vertical
wheel load. By equilibrium of the flange contact inclined at angle `δ` (`70°` for S1002) with friction `μ_f` (Nadal 1908;
Iwnicki 2006, ch. 10; EN 14363:2016):

```text
(Y / Q)_Nadal = (tan δ − μ_f) / (1 + μ_f · tan δ)
```

- For S1002 (`δ = 70°`, `tan δ = 2.747`) and dry unlubricated flange (`μ_f = 0.35`): `(Y / Q)_Nadal = 1.22` (lubricated
  `μ_f = 0.12`: `(Y / Q)_Nadal = 1.98`).
- EN 14363:2016 operational safety limit (2 m sliding mean): `Y / Q ≤ 0.80` (with Weinstock sum limit for high angles of
  attack).

**Physical emergence in Kinetic:** Because the flange contact row pushes along its true normal at angle `δ` and Polach
friction acts downward along the flange face (`μ_f N_f` opposing climb, or upward when negative longitudinal creep
assists climb!), when `Y / Q` exceeds Nadal's threshold continuously over `~0.08–0.15 m` of forward wheel travel, the
wheelset physically climbs the `28 mm` flange height `z_w(y)`. Once lateral shift `|y| > y_crown` (`~32 mm` past gauge
face) or `z_climb ≥ h_flange`, the wheelset transitions cleanly:

```text
WheelsetState::RailBound  →  WheelsetState::Derailed
```

*(Decisions §317: emerged as stated. The flange is a second Hertz patch with paired creep rows at the gauge face's
friction, touching at its contact lead `r tan δ tan ψ`; sliding down its face it stands at Nadal's limit with the
friction share of its slip across the face, and the wheel climbs once its tread lifts clear, within 5 % of that limit
at 20 and 40 mrad (RL-04).)*

*(Decisions §239: the climb is measured in the wheelset's lateral approach, `h/(ψ tan δ)` of travel at angle of
attack `ψ`, about 2 m at 5 mrad for this flange, in place of a fixed 0.08–0.15 m; flange-climb distance criteria fall with
the angle of attack in the same way, Wu and Elkins 1999.)*

A `Derailed` wheelset switches off its rail contact rows and activates its rigid-body collider against the sleepers,
ballast and terrain heightfield (`kn-physics` + `kn-terrain`), dragging ties, kicking up ballast, and transmitting real
crash/coupler loads down the train!

*(As built, decisions §655: the wheels' flange tips stand on the sleepers, drop between them onto their edges and strike
the next, which slows a derailed wheelset at about a tenth of its weight; the ballast it throws is not modelled.)*

- **Gauge spread on poor/rotten yard track (`world.md` `rail_track`):** Each track edge has a lateral rail-fastening
  stiffness `k_gauge` and yield load `Y_spread` (`150–250 kN` concrete sleepers; `55–85 kN` aged timber yard track).
  Sustained `Y > Y_spread` permanently widens local track gauge `ΔG` — if `ΔG > 35 mm`, the inner wheel drops off the
  rail head into the four-foot (`Derailed`)!
  - **As built** (`decisions.md` §640): `Network::fasten` puts an edge's rails on such fastenings, their sets kept at each
    sleeper. The contact's row takes the rail's give in series with Hertz's, and `Wheelset::wear_track` leaves on the
    track what each wheel pushed past the yield load. An edge with no fastenings holds its rails rigidly.
    Bench 5's old siding runs a wagon over such a stretch until a wheel drops (§978).

### 4.3 Welded track in the heat and the frost

Long welded rails cannot grow. Warmer by `ΔT` than they were laid (their stress-free temperature), they push along themselves
with `P = E A α ΔT` each, and colder they pull. A push past what the ballast's sideways hold keeps straight throws the
track aside, half a metre over some fifteen, in a fraction of a second: a sun kink. A train sets it off earlier, because it
lifts the track between its bogies. A pull past what a flawed weld bears breaks the rail, and its ends draw apart until the
ballast along the track holds them, `g = N² / (E A r)`, `r` one rail's hold a metre.

- **Law** (`kn_rail::buckle::Panel`, §979): both rails a beam sideways and each a rod along itself, sleeper by sleeper, in
  ballast that slips past a peak and holds less the further it is dragged, with the track's mass: the model of Kish and
  Samavedam (2013), walked in time.
- **On the network** (`kn_couple_traction::Welded`): an edge's wheelsets weigh on the panel and push it; `Network::slew` puts its
  rails where the track has gone, for every wheel that comes after, and `Network::part` opens a broken one.
- **Its warmth** is what the owner says: `kn_couple_weather::Rails::at` has the rail's own temperature in the weather.

- **Its rails' own warmth** comes from the weather (`kn_couple_weather::Rails::at`, §1102): on a clear July day the bench's rails are 45 °C at half past one in air of 29 °C, as the railways reckon, and
  1 to 3 K colder than the air before dawn.

### 4.4 Bolted track

Rails of 13 to 25 m bolted end to end between two fishplates have room to grow: a gap of 6 mm, laid when the rail is as warm as it is to lie
without stress. The plates grip a rail with some 50 kN (`R`), and the ballast with `r` a metre. Its ends slide once it pushes harder than that, and
each gap shuts by `α ΔT L − R L / (E A) − r L² / (4 E A)`. Shut, the rails push on as welded ones do. Colder, the gap opens until the bolts bear in their
holes, at 13 mm, and past what they stand they shear.

- **Law** (`kn_rail::buckle::Fish` in a `Panel`, §1101), on the network by `kn_couple_traction::Welded::fish`: the gaps stand open in the
  rails that the wheels run on, and each wheel strikes them.
- A track whose gaps have run shut, or that was laid without, buckles as a welded one does.

### 4.5 A hot box

An axle turns in a tapered roller bearing in each of its boxes. A sound one takes 200 to 530 W from the train and runs 20 to 50 K warmer than the air. One whose cage has broken or whose
rollers have spalled drags several times as much, and more the further it runs. Once its grease is gone its rollers stop, and the journal turns in the inner rings, steel on steel
under 10 to 17 t: 100 to 200 kW into forty kilograms of axle end. It glows within a minute, bends off, and the bogie comes down.

- **Law** (`kn_rail::hotbox::Bearing`, §1103): two warm bodies, the cup with its adapter, which a detector by the track sees, and the rollers with the journal. Sound, it drags with
  `6.6 N·m + 17 µm · W`, and the air takes `4.5 + 1.9 v^0.6` W/K off it (`v` in m/s). Broken, that drag is `6.5 + 4·10⁻⁴ n` times as much after `n` turns. At 180 °C in its middle it seizes, and
  drags with `0.3 W d / 2`. The journal's end is off once the load bends it with more than its steel's yield stands so hot (EN 1993-1-2, Table 3.1).
- **Checked** on test rigs' sound bearings, and on the wagon that derailed at East Palestine on 3 February 2023: nine readings of a sound bearing, two of a failing one, and the axle off within a mile of the last.
- **In the world** (`kn_couple_traction::HotBox`, §1104): the bearing drags on its wheelset. Once the journal is off, the box lets go, the load on the axle's other end tips the axle over that wheel, and
  the frame's corner falls until it ploughs the sleepers.

---

## 5. Couplers and buffers

Two mechanical families from [`docs/catalogue/rail.md`](../catalogue/rail.md) connect adjacent rail vehicles in
`kn-physics`:

### 5.1 UIC screw coupling and twin side buffers (EN 15551 / UIC 526-1)

- **Screw hook (central tension member):** Tension-only compliant constraint with adjustable screw slack
  `s_slack ∈ [0, 30 mm]` (tightened to preload `~10–20 kN` on passenger coaches, left slack on loose freight), drawgear
  stiffness `k_draw ≈ 2.5–4.0 MN/m`, proof load `850 kN` (standard) / `1,350 kN` (heavy), ultimate break at `1.25×`
  proof load.
- **Twin side buffers** at lateral offsets `y = ±0.875 m` (standard gauge): compression-only contact pairs between facing
  buffer heads with:
  - Stroke `105 mm` (category A/C) or `150 mm` (long-stroke);
  - Hysteretic elastomer/ring-spring force-stroke curve (loading stiffness `k_load`, unloading `k_unload = 0.35 k_load` so
    `~65%` of impact energy is dissipated per cycle, per EN 15551);
  - Rigid unilateral limit row in `kn-constraint` at full solid stop (`1,000–1,500 kN`) so heavy shunting impacts never
    interpenetrate or blow up at 240 Hz;
  - Buffer-head sliding friction (`μ_buf ≈ 0.15` greased, `0.35` dry) opposing relative vertical/lateral motion —
    physically damping yaw hunting between coupled coaches!
- **As built** (`kn-couple-traction`, `coupler_rows::Buffered`, `decisions.md` §314): the hook and each buffer are a
  compliant row along the hooks' line; each buffer is the draft gear's friction loop, one way; the heads slide on a
  friction circle across it (`decisions.md` §652).

### 5.2 AAR Type E / F automatic knuckle coupler and draft gear (AAR S-100 / M-211)

- **Central tension + compression bar** with spherical-hinge articulation (`±16°` horizontal, `±7°` vertical):
  - **Free knuckle slack:** `±12–38 mm` per coupler pair (`±4 mm` for Type H tightlock passenger couplers). On a 40-wagon
    freight train, `40 × 30 mm = 1.2 m` of cumulative slack creates authentic **run-in and run-out longitudinal waves**
    when starting on a hill or applying air brakes!
  - **Friction wedge draft gear:** Stroke `82 mm`, loading force ramping from `100 kN` preload to `2,000 kN` at solid
    stop, dissipating `~70%` of compression/tension energy (`40–60 kJ` per gear, AAR M-901E), transitioning to a rigid
    unilateral `kn-constraint` limit row at solid bottom-out. As built (`kn-couple-traction`, `coupler_rows`): one
    compliant row along the hitches' line, set each step on the gear's branch (slack, closing, sticking, opening) in
    series with the shank's `E A / L`, which alone carries the load past the solid stop (`decisions.md` §313) A gear
    loaded under its preload stays in its slack branch however its closure rounds, and its returned line ends at the
    pair's free length (§327).
  - **Geometric latching & failure:** Two open knuckles touching above `0.25 m/s` closing speed within `±80 mm` alignment
    latch automatically; sustained longitudinal force above `2.2 MN` (Type E) / `3.8 MN` (Type F) shears the knuckle
    cleanly — splitting the train and rupturing the brake pipe (triggering an instant emergency air-brake application on
    both halves via `kn-net-fluid`!). As built (§333): `kn-couple-traction`'s `Hose` cuts the gas pipe between the
    wagons and opens both ends once the knuckle has sheared, and each wagon's distributor applies in full.

---

## 6. Track as a network with switches (turnouts)

Owned by `kn-rail-network` (zero dependency on `kn-physics` or `kn-terrain`, usable by both simulation and world builder):

### 6.1 Topological graph and exact arc-length splines

- **`TrackNode`:** Endpoints, spline joins, turnout toes/heels, diamond crossings, and buffer stops.
  *As built* (`decisions.md` §743): `BufferStop` stands fast or slides on its shoes, and takes a vehicle on its buffers.
- **`TrackEdge`:** Directed centreline curve parameterised strictly by **exact arc-length `s ∈ [0, L]`**, composed of
  analytical primitives (`Straight`, `CircularArc`, `Clothoid` Euler transition spiral) paired with piecewise parabolic
  vertical gradient `z(s)`, cant/superelevation `φ_cant(s)` (up to `150 mm` / `6°`), gauge delta `ΔG(s)`, and rail
  profile ID.
  - Evaluating `(position, tangent t̂, lateral b̂, normal n̂, curvature κ, cant φ_cant)` at any `s` is closed-form and
    **`O(1)` (~25 ns)** with exact `C¹` continuity (and `C²` curvature continuity through clothoids, eliminating lateral
    jerk spikes at curve entry!).
  - Track-bed irregularities (periodic jointed-rail dips every `18 m`, low ballast spots) add deterministic Fourier/bump
    offsets `Δz_irreg(s), Δy_irreg(s)` (FRA Class 1–6 / ORE B176 spectrum) to excite realistic bogie suspension motion.
    *As built* (`decisions.md` §646, §654): the joints' dips (`kn_rail_network::Joints`), each rail's own, and FRA's
    spectra by class (`Roughness`, `Network::roughen`).

### 6.2 Turnout switches, check rails and split-switch derailments

A turnout (e.g., `1:9` yard radius `190 m`, `1:12` main line `300 m`, `1:18` high speed `760 m`) consists of a `Switch`
record at a `TrackNode` linking one trunk edge (`Toe`) to two diverging edges (`Normal`, `Reverse`), with blade state
`SwitchState::{Normal, Reverse, Moving(f64), Damaged}` driven by a wired `point_machine` or hand lever:

- **Facing-point traversal (`Toe → Normal/Reverse`):** Each wheelset independently queries `SwitchState` as its contact
  point crosses `s = 0` at the switch toe:
  - If `Normal` or `Reverse`, the wheelset transitions seamlessly onto the aligned branch.
  - If `Moving` (points half-thrown!) or if the switch is thrown **under a passing wagon** between its front and rear
    bogies, the front bogie follows one branch while the rear bogie takes the other — producing an authentic
    **split-switch derailment** as carbody yaw/coupler forces pull the wheels off the rail!
- **Trailing-point traversal (`Normal/Reverse → Toe`):**
  - If aligned with the approaching branch, passes smoothly.
  - If **run through against the points** (non-trailable turnout), a lateral blade-forcing impulse acts on the wheelset
    (`40–80 kN`), permanently setting `SwitchState::Damaged` (blades bent/cracked, triggering a fault on the point
    machine's detection circuit!).
- **Crossing frog & check rail:** Across the `~80–120 mm` frog throat gap where the running rail breaks, the opposite
  **check rail** applies a back-of-flange unilateral guide contact (`y_back ≥ B_b/2 − c_check`), preventing the wheelset
  from picking the crossing nose unless the wheelset's back-to-back gauge is damaged.
  - **As built** (`decisions.md` §472, issue #128): the network stores each crossing's gap (`Crossing`: its edge,
    span and broken rail) and each check rail; a wheelset carries `B_b` (1,360 mm unless set). Across the gap the
    broken rail's wheel has no flange contact; a wheel whose flange passes the nose's gauge line there picks the nose
    (reported, `Wheelset::picked_nose`; the fall after it is the derailment's), and the check rail is a one-sided
    rigid row on the back of the other wheel's flange, holding the wheelset's shift towards the gap to
    `c − (G − B_b) / 2`.
- **As built, the diamond** (`decisions.md` §1200): `Network::diamond` lays two tracks' crossing on the level where they meet, at any angle, straight or curved: four gaps on each, and check rails cut where the
  other track's flangeways go through them.
- **As built, the point machine** (`decisions.md` §742): `PointMachine`, on any motor of an electrical network, throws,
  locks and proves the blades; a stone stops them half way.
- **As built, the blades** (`decisions.md` §640): from where the two routes' rails stand 104.5 mm apart, a rail's head and
  a flange, up to the toe, blades locked against a trailing wheelset push it with 60 kN against its stock rail, away
  from the leg they are set for. `Wheelset::wear_track` then leaves the switch `Damaged`. A wheelset that meets half
  thrown or bent blades at the toe, or the end of an unfinished track, is derailed there.

---

## 7. Bogie interface to the multibody solver

Every rail vehicle is built strictly from catalogue parts (`rail.md`) as a standard `kn-physics` articulated tree — zero
special-case "rail vehicle" physics mode:

*As built* (`decisions.md` §744): `Motored` gears an electrical network's motor to a wheelset's hinge, and `SlipControl`
keeps a locomotive's axles near the slip where the rail gives the most.

*As built* (`decisions.md` §858, §859, §971): `Boxed` is a freight bogie's springs and rubbing faces, `Slung` a coach's two
sets of springs with their dampers and yaw dampers, `Aired` its air springs with their levelling valves, and `Rolled` its
anti-roll bars. A coach's traction rods are `Slung` along it alone (§977).

```text
Carbody (root rigid body, 6 DOF)
 ├── Front Bogie Frame (Yaw revolute + Secondary suspension: coil/air-spring, lateral/yaw dampers, anti-roll, traction rod)
 │    ├── Leading Wheelset (Axlebox primary suspension: k_x, k_y, k_z + Spin revolute joint)
 │    │    ├── Traction motor → gearbox_fixed (kn-physics gear coupling + kn-couple drive)
 │    │    └── Brake rigging (kn-net-fluid air cylinder → bounded friction row on spin joint)
 │    └── Trailing Wheelset (same)
 └── Rear Bogie Frame (same; or 3 wheelsets on Co-Co heavy locomotives)
```

- **Rows per wheelset, in one wheel block** (as tyres, `tyres-tracks-rail.md` §4.2): a one-sided tread normal on
  each wheel (compliant at Hertz's tangent stiffness, not rigid: a wagon's four wheels on one body are redundant
  supports, `decisions.md` §302), two series creep rows on each, a second patch of the same three rows at the flange when the contact table says
  two-point contact (`decisions.md` §317), spin carried on each patch's across row (§318), and the brake blocks' `Bounded` row on the spin joint. Couplers are joints
  with slack limits (rigid limit rows, §5).
- **A coupled train is one island** (pre-validation 2026-12-12). Couplers are joints, so the 42-vehicle C3 train of
  about 300 bodies runs serially on one core: Spike R's S1, a 360-body train, measures 1.0 ms a step, so C3's bodies
  are likely **5–6 ms a frame serial** before any rows, against `tyres-tracks-rail.md` §6.2's 4.0 ms total. **Measure
  C3 on the Ω core before building `kn-rail`**, then either re-budget it or split the train (for example at couplers
  in slack, where the joint carries no load).
  *As measured (§347, issue #133):* C3 is built (`kn-stress` `traction::train`); the train is one solver block of
  about 2,300 rows, about 1 s a world step and 807 MB, so it is re-built, not split, in the speed phase (#133).
- **Contact tracking:** Each `RailBound` wheelset caches its current `(EdgeId, s)` (~16 bytes) and advances `s`
  incrementally each 240 Hz step via one Newton projection onto the spline (`< 20 ns`), crossing `TrackNode`s cleanly.
- **Brake rigging (`catalogue/rail.md` & UIC 541-4):** Air-brake cylinder pressure from `kn-net-fluid` multiplies
  rigging leverage (and empty-load changeover ratio `0.5×` when wagon tare load is detected) to set the normal clamping
  force on a `kn-constraint` bounded friction row on the wheelset spin joint (as built, §333: `Rigging` in
  `kn-couple-traction`, its torque given to the wheelset's brake each step). Block friction follows UIC 541-4:
  - **Cast-iron blocks:** `μ_block(v)` falls sharply with speed (`~0.28` at standstill → `~0.10` at 100 km/h, giving real
    freight-train low-speed grab!);
  - **Composite K-blocks / LL-blocks:** nearly speed-independent (`μ ≈ 0.25` / `0.15`), quiet smooth tread;
  - **Axle-mounted disc brakes:** steady `μ ≈ 0.35–0.38` with rotor thermal fade.
  - **As built** (`decisions.md` §741): the brake's work heats the wheels' rims (`Rubbed`), composite linings fade in
    the heat (`Lining::fade`), and `Rigging::weighed` is the empty-load changeover.
- **Hunting & curving:** Because both wheels are rigidly connected on one solid `wheelset` body with real rolling radius
  difference `Δr(y)` and Polach longitudinal/lateral creepage, **self-steering on curves** and **Klingel hunting above
  `v_crit`** emerge 100% physically from the multibody equations!

---

## 8. Rail validation cases

| ID | Test case | Published reference | Quantity checked | Tolerance |
| --- | --- | --- | --- | --- |
| **RL-01** | **Hertzian ellipse & S1002 contact LUT** | Hertz (1882); Johnson (1985); EN 13715 / EN 15302 | Contact semi-axes `(a, b)` for `N = 100 kN` on 60E1; equivalent conicity `λ_e` of fresh S1002 on 60E1 1:40 at `y = 3 mm` (`0.10–0.18`) | `≤ 1e-4` Hertz; `≤ 5%` EN 15302 benchmark |
| **RL-02** | **Polach creep vs Kalker linear & FASTSIM** | Kalker (1982, 1990); Polach (1999, 2005) | Small-creep slope vs `G a b C₁₁, C₂₂`; combined longitudinal + lateral + spin force; locomotive adhesion peak at `2–5%` creepage | `≤ 0.5%` linear limit; `≤ 5%` vs Polach (2005) curves |
| **RL-03** | **Klingel kinematic hunting wavelength** | Klingel (1883); Wickens (2003) ch. 2 | Free conical wheelset (`r₀ = 0.46 m`, `1:20` taper `λ_e = 0.05`, `s₀ = 0.75 m`) rolling at 5 m/s: `λ_K = 2π √(r₀ s₀ / λ_e) = 16.51 m` | `≤ 2%` wavelength |
| **RL-04** | **Nadal flange-climb derailment** | Nadal (1908); Iwnicki (2006) ch. 10; EN 14363 | Wheelset pushed laterally (`δ = 70°`, `μ_f = 0.35`): holds below `Y/Q = 1.10`, climbs and derails above `Y/Q = 1.30` | Derails within `±5%` of analytical Nadal ratio `1.22` |
| **RL-05** | **Autumn leaf braking & sanding recovery** | Arias-Cuevas et al. (2010); Lewis et al. (2011) | 80–0 km/h stop on dry (`μ = 0.35`), wet (`0.20`), leaves (`0.05` → `3–5×` longer stop), and leaves + sand (`0.25`) | Within `±10%` of analytical deceleration |
| **RL-06** | **40-wagon freight train through 1:9 switches & grade hold** | AAR M-901E; EN 15551 | 40-wagon consist traverses S-curve 1:9 turnout ladder at 40 km/h with zero phantom derailment; stops and holds on `2.0%` grade for 60 s | Zero creep (`< 0.5 mm`); coupler peak forces within `±5%` of longitudinal wave theory |
| | *As built (§328)* | | A short train in the tests: four wagons through a crossover's S of two 190 m curves at 40 km/h; five hanging on the leading wagon's brakes on 2 %, couplers at `(N − k) M g sin θ` within 1 %, no creep. The 40-wagon consist is C3's. Coupler peaks match the wave solution within 4.6 % at 240 Hz and 0.2 % at 960 Hz on stroking gears (§513) | |
| **RL-L1** | **Braked to a stop on a grade, held** | Static equilibrium | A wheelset braked to a stop on a 2 % grade, then held awake and disturbed | No stiction hand-off; creep as `tyres.md` L3 (`≤ 0.05 mm/min` after 10 s) |
| **RL-C3** | **C3 on the Ω core** | Stress bench | The 42-vehicle train's step time and its wheelset contact cost | Measured before `kn-rail` is built; a wheelset `≤ 3 µs` a step |
| | *As measured (§347)* | | 4.1 s a frame at 40 wagons, 30.8 ms at 4: the train is one dense block (issue #133); a wheelset about 37 µs a step with its rows | |

---

## 9. References

- AAR (2018). *Manual of Standards and Recommended Practices — Section S (Casting Details / Couplers S-100, M-211) & Section B (Draft Gears M-901E)*. Association of American Railroads.
- Arias-Cuevas, O., Li, Z., Lewis, R., & Gallardo-Hernández, E. A. (2010). Laboratory investigation of some sanding parameters to improve the adhesion in leaf-contaminated wheel–rail contacts. *Proc. IMechE Part F: Journal of Rail and Rapid Transit*, 224(3), 139–157. DOI `10.1243/09544097JRRT308`.
- EN 13674-1:2017 (*Vignole railway rails 46 kg/m and above*); EN 13715:2020 (*Wheelsets and bogies — Wheels — Tread profile S1002*); EN 14363:2016 (*Testing and simulation for the acceptance of running characteristics of railway vehicles*); EN 15302:2021 (*Method for specifying the equivalent conicity*); EN 15551:2022 (*Railway applications — Buffers*).
- Hertz, H. (1882). Über die Berührung fester elastischer Körper. *Journal für die reine und angewandte Mathematik*, 92, 156–171.
- Iwnicki, S. (Ed.) (2006). *Handbook of Railway Vehicle Dynamics*. CRC Press. ISBN `978-0-8493-3321-7`.
- Johnson, K. L. (1985). *Contact Mechanics*. Cambridge University Press. ISBN `978-0-521-34796-9`.
- Kalker, J. J. (1982). A fast algorithm for the simplified theory of rolling contact. *Vehicle System Dynamics*, 11(1), 1–13. DOI `10.1080/00423118208968684`.
- Kalker, J. J. (1990). *Three-Dimensional Elastic Bodies in Rolling Contact*. Kluwer Academic Publishers. ISBN `978-0-7923-0712-9`.
- Kerr, A. D. (1978). *Thermal Buckling of Straight Tracks: Fundamentals, Analyses, and Preventive Measures*. FRA/ORD-78/49, US DOT.
- Kish, A., & Samavedam, G. (2013). *Track Buckling Prevention: Theory, Safety Concepts, and Applications*. DOT/FRA/ORD-13/16.
- Klingel, J. (1883). Über den Lauf der Eisenbahnwagen auf gerader Bahn. *Organ für die Fortschritte des Eisenbahnwesens*, 20, 113–123.
- Lewis, S. R., Lewis, R., & Olofsson, U. (2011). An alternative method for the assessment of railhead traction. *Wear*, 271(1–2), 62–70. DOI `10.1016/j.wear.2010.10.035`.
- Nadal, M.-J. (1908). *Locomotives à Vapeur*. Collection Encyclopédie Scientifique, Bibliothèque de Mécanique Appliquée et Génie, Vol. 186, Paris.
- Polach, O. (1999). A fast wheel–rail forces calculation computer code. *Vehicle System Dynamics*, 33(suppl. 1), 728–739. DOI `10.1080/00423114.1999.12063125`.
- Polach, O. (2005). Creep forces in simulations of traction vehicles running on adhesion limit. *Wear*, 258(7–8), 992–1000. DOI `10.1016/j.wear.2004.03.046`.
- Samavedam, G., Kish, A., Purple, A., & Schoengart, J. (1993). *Parametric Analysis and Safety Concepts of CWR Track Buckling*. DOT/FRA/ORD-93/26.
- UIC 541-4 (2010). *Brakes — Brakes with composite brake blocks — General conditions for certification*. International Union of Railways.
- Wickens, A. H. (2003). *Fundamentals of Rail Vehicle Dynamics: Guidance and Stability*. Swets & Zeitlinger / CRC Press. ISBN `978-90-265-1946-8`.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-tyres-tracks.md` (§6.4, corrections 22–24). Costs are the report's estimates
against Spike R's measured row and body costs; none is measured in the real core.
- §2.2: a wheelset costs 2.4–2.8 µs a step with its rows, not 0.08 µs a patch (correction 22).
- §2.3: Polach as series creep rows, a pure damper going static at rest; the 0.20 m/s hand-off dropped (correction 23).
- §7: rows per wheelset in a wheel block; a coupled train is one island, likely 5–6 ms a frame serial: measure C3 on
  the Ω core before building the crate (correction 24). §8: RL-L1 and RL-C3 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the pre-validation report cited at `docs/research/` (N1); budgets in this file are in-game wall time at one substep and 4.0 P-units, as `consistency.md` §3.1 states for every design.
