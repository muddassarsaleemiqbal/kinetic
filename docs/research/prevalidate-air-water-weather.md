# Pre-validation: air, water and weather (Phases 1f and 1h)

Research only, 2026-12-12. No product code, no builds. Prototypes are in `prevalidate-air-water-weather/`. They use
Python 3.9 and NumPy, run under `env -u HOME nice -n 10 /usr/bin/python3`, and each takes under 45 s. Their outputs are
saved beside them as `*.out`.

**Every number here is an estimate.** The costs are operation counts priced with the unit prices of
`prevalidate-tyres-tracks.md` §1.1 and the core's measured costs:
- 2.8 µs a body a step and 318 ns a row a step (Spike R S1);
- 5.1 P-core ms of work per wall ms;
- a pickup's machine at 7.25 P-core ms a frame today, against a target of 1.2 (`kernels-and-fleets.md`).

NumPy timings cross-check the order of magnitude. None of it was measured in the real core.

**Designs reviewed** (`kinetic-rebuild/docs/design/`):
- `air-water.md`, `-aero.md`, `-hydro.md` and `-atmosphere.md`;
- `weather.md`, `-synoptic.md`, `-precip.md` and `-radiation.md`;
- `consistency.md`, `lod.md`, `lod-systems.md` and `terrain.md`.

**Other inputs:**
- `PLAN.md` §17 and §25, `fidelity.md`, and `decisions.md` §12–§25;
- `SYNTHESIS.md`, `spikes/reduced/RESULTS.md`, `kernels-and-fleets.md` and `digging-bar-2026-12.md`;
- the earlier pre-validations;
- the core crates `kn-physics` and `kn-articulation`, read only.

| Prototype | What it checks |
|---|---|
| `p1_buoyancy_flooding.py` | Waterline clipping with direct pressure integration (HYDW-01); water entry and added mass at 240 Hz (HYDW-03); a light plate entering water; Torricelli flooding through a breach, a door between compartments and an unvented hold (HYDW-08); the free-surface moment and slosh |
| `p2_rotor_bemt.py` | Hover BEMT against Caradonna & Tung's measured thrust (checked against the scanned original); AERO-04; a rotor at its real rpm at 240 Hz against a 100× finer reference (collective step, cyclic step, a 2-blade tail rotor at 267 rad/s) |
| `p3_runoff_erosion.py` | Rain run-off eroding a dug cut on a 64 × 64 patch at 0.125 m. Local-inertial shallow water with WEPP rill erosion, on an integer ledger. Mass balance, CFL, grid sensitivity, timing and repeatability |
| `p4_costs.py` | The scene cost model; lifting-line iteration convergence; gust coherence on a 60 m boom; substep splits by spinning rotors; ocean FFT cost |

---

## Verdict

Most models chosen in these designs are the right ones: waterline clipping with pressure integration, implicit added
mass, BEMT with Pitt–Peters inflow, a synoptic feature model, and IEC rolling-sphere lightning. The prototypes
confirm the core of them:
- Clipping gives exact hydrostatics.
- Implicit added mass holds HYDW-03's period to 0.000 %.
- BEMT gives AERO-04's power and figure of merit inside its band.
- A per-blade main rotor at 240 Hz matches a 24 kHz reference to 0.2 %.

The cost figures repeat the familiar trap, in five places:
1. **The "Total Sim" columns leave out the machines.**
   - 100 boats' engines and drivetrains cost 24–142 ms of wall time a frame.
   - 50 helicopters' machines cost 12–71 ms.
   - The water and air models themselves are within 1–4× of the design.
2. **The ocean FFT is 2–9× too cheap.** It also needs 14 transforms, not 8.
3. **The weather grids' 1 Hz tick is 20–100× too cheap.** Time skips are off by orders of magnitude.
4. **Per-member wind queries on lattice booms** cost about 20× more than per-section aerodynamics.
5. **A 2-blade rotor or propeller drawn as a solver body splits the whole world's step.** It forces 5 substeps for a
   main rotor and 16 for a tail rotor or propeller. This alone would break every budget in the game.

Stability is mostly better than feared, with these exceptions:
- **Buoyancy is not stiff at 240 Hz** (`ωh ≤ 0.13` for drafts down to 1 cm). The stiff terms are added mass and the
  quadratic drag on light bodies.
- **The lifting line's two Jacobi iterations diverge** (spectral radius 2–14).
- **The tail rotor cannot be evaluated blade by blade at 64° of azimuth a step.** Its thrust comes out 11.5 % high
  and its flapping 66° out of phase.

Fidelity has five real gaps:
- The free-surface moment is counted twice: GM is 23 % low.
- Slosh is modelled as a first-order lag, which misses the roll resonance that capsizes real ships.
- Plain BEMT over-predicts the measured model-rotor thrust by 26 %. AERO-04 only checks the code against itself.
- One Dryden gust per body cannot vary along a 60 m boom, and two vehicles side by side get unrelated gusts.
- Rain run-off and erosion at run time are absent.

Run-time run-off with erosion is feasible at 0.125 m and 30 Hz, and it conserves water and soil exactly. It needs:
- a Froude limiter, or the unlimited local-inertial scheme makes spurious supercritical flow (99th-percentile Froude
  number 42);
- ponds handed to level pools, so the CFL limit stays at 30 Hz;
- an active-region budget, of about 0.06–0.16 ms of wall time for a 50 × 50 m dig site.

Coarse grids are not a shortcut: at 0.5 m, the incision comes out 5× too shallow.

---

## 1. Cost

### 1.1 Per item, per 240 Hz step (estimates)

| Item | Design | Estimate | Note |
|---|---|---|---|
| Hull buoyancy, Froude–Krylov and panel drag, 128 triangles (60 % wetted) | (in 6.5 µs a boat) | **2.8–9.6 µs** | p1. About 50–140 operations per wetted triangle plus 3 water samples. `A n̂ = ½ (e₁ × e₂)` needs no square root |
| The same, 512 triangles (ship) | (in 80 µs) | 11–39 µs | |
| Kelvin-wake sampling, 9 probes × 20–150 nearby nodes | not counted | 0.9–16 µs | 7× that if every vertex samples the wakes (66 vertices). **Probes only** |
| Boat total: hydro, Cummins, resistance, 1–2 propellers, rudder, flooding | 6.5 µs | **5–31 µs** | Within 1–5× |
| Free-surface level from volume at heel and trim, 24 compartments | not counted | bisection with clipping **360–1,440 µs**; warm-started Newton 24–144 µs; sounding table **1–3 µs** | Use tables, as real ships do |
| Main rotor, 2 blades × 8 stations | (in 7 µs a helicopter) | 0.45–1.8 µs | The Prandtl `exp` and `acos` at each station is the high end |
| Tail rotor or propeller, 8 virtual azimuths × 6 stations | — | 1.4–5.5 µs | §2.2 |
| Pitt–Peters inflow, flapping, swashplate, downwash emitter | — | 0.2–0.5 µs | |
| One `sample_atmo` | 0.09 µs | **0.3–2 µs** | Iterating ≤ 64 gust packets (a `cos` each), ≤ 2,048 wake segments and ≤ 128 emitters without an index, plus an ISA `pow`, an `exp` for vapour pressure and a log-profile `ln`. Query once per body or station, never per panel |
| A 60 m lattice boom with 440 members, each with its own wind query | — | **110–260 µs** | 0.09–0.21 ms of wall time **per crane** |
| The same boom as 10 sections × 3 faces (ISO 4302 solidity) with 12 wind stations | — | 4–10 µs | |
| Two-band ocean, 64 × 64, at 60 Hz | 8 transforms × 9 µs | **14 transforms × 40–160 µs** | p4: 246k flops a transform. NumPy's SIMD transform takes 24 µs; a deterministic scalar f64 transform is about 40–80 µs. That is 0.3–2.3 P-core ms a frame, and 0.06–0.45 ms of wall time across cores |
| Run-off and erosion, one flowing cell a step | — | 40–100 ns | p3: NumPy measured 115–150 ns a cell-step, vectorised |

### 1.2 Scenes, a 60 fps frame

| Scene | Work, P-core ms | Wall, ms | Against |
|---|---|---|---|
| AW1, 100 boats at full detail: water models | 2.1–12.4 | 0.42–2.4 | air and water row 0.80 (`consistency.md` §3.1) |
| AW1 with LOD (10 at full detail, 90 at LOD1 with 60 Hz and 32 triangles): water models | 0.37–1.7 | **0.07–0.33** | fits |
| AW1, the boats' machines (pickup-class: target 1.2, today 7.25) | 120–725 | **24–142** | AW1's "Total Sim ≤ 7.5 ms" does not count them |
| AW2 ship, 512 triangles and 24 compartments with Newton levels | 0.14–0.73 | 0.03–0.14 | fits. With bisection, 0.29–1.16 |
| AW3, 50 helicopters: aerodynamics | 0.9–3.7 | 0.18–0.71 | the design's 1.4 is fine |
| AW3, the helicopters' machines | 60–363 | **12–71** | not counted |
| AW3, if a 2-blade rotor splits the world into 5 or 16 substeps | ×5 to ×16 on everything | 59–1,100 | **must be designed out (§3.2)** |
| A crane fleet, 20 lattice cranes with per-member wind | 9–21 | 1.7–4.2 | per section: under 0.2 |
| W1–W5 weather grids, 3 × 256² cells at 1 Hz | 0.44–1.3 a frame if spread over the second | 0.09–0.25 | weather row 0.15 / 0.40. **Done in one step at 1 Hz it is 40–120 P-core ms, a spike of 8–24 ms of wall time** |
| W4, a 365-day skip (52,560 sub-steps × 3 grids) | 1,700–5,200 **seconds** | — | the design's 300 ms is off by about 10⁴ (§2.6) |
| Run-off on a 50 × 50 m dig site at 0.125 m, 10 % of cells flowing, 30 Hz | 0.32–0.80 | **0.06–0.16** | needs a budget row of its own (§6) |
| Run-off on 100 × 100 m, every cell, 60 Hz (no sparsity) | 26–64 | 5–12.6 | not viable |

**Reading the table:**
- With LOD, the water and air models fit the shared 0.80 ms row.
- The ocean FFT takes 0.06–0.45 ms of that row, and the design gave it 0.07.
- The machines on the boats and helicopters are the real cost. They belong to the machines' and physics rows, and the
  fleet LOD of `kernels-and-fleets.md` must cover them. The AW scenes' "Total Sim" columns should be recomputed from
  those rows (correction 21).

---

## 2. Fidelity

### 2.1 Hydrostatics, flooding and free surface (p1)

- **Clipping is exact.**
  - Draft comes out at 0.975610 m on 12 and 192 triangles, with a relative error of 0.
  - The righting moment equals the wall-sided closed form to 4 × 10⁻⁷ at 1–20° of heel.
  - The design's centre-of-pressure formula is correct: it matches quadrature to 1.3 × 10⁻⁴, which is the
    quadrature's own error.
- **HYDW-01's expected value is wrong.**
  - Its 25,795 N·m at 5° is the small-angle `Δ g GM sin φ`.
  - An exact implementation gives the wall-sided `Δ g sin φ (GM + ½ BM tan² φ)` = **25,973 N·m**: 0.69 % more, which
    is outside the case's 0.1 %.
- **The free-surface moment is counted twice** (`air-water-hydro.md` §6.2, item 3).
  - Shifting the water's centre of mass to the low side *is* the free-surface moment: `ρ g V_w · (I_FS tan φ / V_w)`.
  - Adding `ρ g I_FS sin φ` on top makes GM **23 % too low** in the test case: 0.484 m against the true 0.628 m.
  - Keep the shifted centre of mass, which works at large angles too, and drop the extra term.
- **Slosh is a resonance, not a lag.**
  - The design's lag `τ = 0.4 √(B/g)` is 0.18–0.26 s. Real first sloshing modes of 2–4 m tanks have periods of
    **2.4–4.7 s** (`ω₁² = (π g / B) tanh(π h / B)`; Abramson 1966).
  - The test barge rolls with a period of 4.05 s. A 4 m tank's free surface then tilts **2.7×** the roll angle; the lag
    gives 0.93×.
  - This resonance is how real flooded ships capsize, and how anti-roll tanks work. Model each compartment's first
    mode as a damped oscillator: a pendulum-equivalent mass with its height and length from the tank's geometry and
    fill (Graham & Rodriguez 1952; Ibrahim 2005).
- **Trapped air.**
  - An unvented hold stops flooding with 9.8 kPa of overpressure, as it should.
  - Slow flooding is isothermal (`n = 1`). The design's `n = 1.2` overstates the air's resistance: the hold settles at
    0.148 m against 0.177 m. Use `n = 1` for slow flooding, rising toward 1.4 for fast compression.
- **A breach in a wall-sided hull has a constant head.** Inside and outside levels rise together, so the inflow stays
  at 21.4 L/s until the deck edge submerges. The 60 Hz explicit step times the sinking to 0.002 %.

### 2.2 Rotors (p2)

- **BEMT against measured data.** Caradonna & Tung's values were checked against the scanned original (6th European
  Rotorcraft Forum, 1980, paper 25, figs. 2–4, the same data as NASA TM-81232): at 1,250 rpm, `C_T` is 0.0021–0.00218
  at 5°, **0.00459 at 8°** and 0.00796 at 12°. Several later papers mix up the 8° and 12° figures.

  | BEMT variant | 5° | 8° | 12° |
  |---|---|---|---|
  | Annular momentum with Prandtl F (reference) | +39 % | +26 % | +26 % |
  | Uniform inflow, lift × F (the design's §4.2) | +38 % | +24 % | +22 % |
  | Uniform inflow, tip-loss factor B | +33 % | +18 % | +13 % |

  - Plain BEMT with a 2-D lift slope over-predicts thrust at fixed collective by about a quarter. A collective
    offset of 1–1.5° nearly removes the error. This is the known effect of a high-solidity two-bladed rotor's close
    tip vortex, which BEMT leaves out.
  - In flight, collective is trimmed to thrust. So the visible effects are a stick-to-thrust gain about 20 % too high
    and a hover collective about 1° low, not wrong power.
  - **AERO-04's "≤ 3 % vs BEMT analytical" only compares the code with itself**, and the stated ±5 % on hover power
    is unproven. Add measured cases:
    - Caradonna–Tung thrust against collective, with a stated tolerance, or a 3-D correction to the lift slope fitted
      once and cited;
    - a published hover `C_P`-against-`C_T` set: Knight & Hefner 1937, NACA TN-626, or Harrington 1951, NACA TN-2318
      (to be verified).
- **AERO-04 itself passes.** At hover thrust with −8° twist (assumed), BEMT gives **66.9 kW** of main-rotor power
  with FM **0.664**. The design's band is 66–78 kW and FM 0.58–0.68. Ideal power is 44.39 kW, matching the design's
  44.38.
- **AERO-06's time constant leaves out the blades' own feedback.** The inflow time constant after a collective step
  is `M₁₁ / ((4 λ₀ + σ a / 4) Ω)` = **47.8 ms**, which the prototype reproduces exactly. The design writes
  `M₁₁ / (4 λ₀ Ω)` = 60.4 ms. The thrust overshoot of 8 % then decays with the shorter constant.
- **AERO-05 can divide by zero.** Cheeseman–Bennett's formula is singular at `z/R = 0.25`, which a player's low rotor
  can reach. Clamp it, or use Hayden's (1976) fit, which also matches measured ground effect better at low heights.
- **AERO-08 does not state a forward speed.** A vertical autorotation descends at about 1.75–1.9 `v_h`, roughly
  13–14 m/s for this rotor. The band of 7.5–10.5 m/s fits forward-flight autorotation at about 60–65 kt. The case
  must state its speed.
- **The VRS curve.** The design's polynomial with `κ = 1` equals the momentum value 1.0 at `V_c/v_h = −2` and 1.82 at
  −1. Ideal autorotation falls at `V_c/v_h ≈ −1.77`. Leishman's form uses `κ = 1.15` for non-ideal induced power; say
  which is meant.

### 2.3 Wings: the lifting line (p4)

The design solves the nonlinear lifting line with "two warm-started Gauss–Seidel/Jacobi iterations".

**Jacobi diverges.** For AR 7.5 with cosine panels, its iteration matrix has spectral radius **2.1, 8.2 and 14.5**
at N = 6, 12 and 16. A small tip panel's self-induced downwash dominates.

**Gauss–Seidel converges** (spectral radius 0.09–0.34). But after a 2° gust, two sweeps leave **4–16 %** of the
change unsolved. The design claims under 0.2 %.

The fix is trivial at this size:
- factorise `I + (c a / 2) W` once per wing configuration (a 12 × 12 LU, about 1 µs);
- solve it directly each step;
- in stall, take Newton steps on the same matrix with the local lift slopes.

### 2.4 Wind: spatial structure and lattice loads (p4)

- **One Dryden state per body** (`air-water-atmosphere.md` §4.2) makes two mistakes. It applies one gust coherently
  over a 60 m boom, and it gives two vehicles side by side unrelated gusts.
  - EN 1991-1-4 Annex B's background factor for a 60 m × 2 m boom is `B² = 0.64`, so the coherent gust over-states the
    peak load by **12 %** (9 % at 30 m).
  - Plan §17.6a asks for "gusts that vary in space". Per-body filters cannot vary inside a body, and between bodies
    they vary in the wrong way.
  - **Fix:** a frozen, advected turbulence field.
    - Synthesise a periodic 3-D field with the von Kármán spectrum once per region, deterministically, by FFT
      (Veers 1988; Mann 1998).
    - Advect it with the mean wind (Taylor's hypothesis) and sample it by trilinear lookup at each body or boom
      station.
    - It costs about one lookup a station, cheaper than a filter per body, and gives the correct coherence for
      free. Dryden stays as an engineering option.
- **Lattice booms** should use the code methods:
  - section solidity and shielding factors (ISO 4302; EN 13001-2), at 10 sections × 3 faces with 12 wind stations;
  - not 440 bluff primitives, each querying the atmosphere.

  The per-section form is about 20× cheaper (§1.1). It still applies its load as a distributed load on each section
  for the structure's member stresses.

### 2.5 Aerodynamic damping must not be forced to be symmetric

`air-water-aero.md` §6.1 passes `C_aero` to the core as a symmetric positive semi-definite 6 × 6 matrix. Real
aerodynamic Jacobians are neither symmetric nor positive:
- lift's dependence on the normal velocity couples into drag;
- a post-stall section has a negative lift slope.

Forcing them to be symmetric and positive erases these phenomena:
- **galloping** of an iced cable or a square boom (Den Hartog: `dC_L/dα + C_D < 0`);
- stall flutter;
- autorotation of a stalled wing (a spin);
- VRS roughness.

**Fix:**
- Treat implicitly only the symmetric positive part of the Jacobian, which is what stability needs.
- Apply the remainder explicitly as part of `F₀`.
- These instabilities grow at 0.1–3 Hz, which is far below the step rate, so explicit treatment is accurate.

### 2.6 Weather (cost, not physics, is the issue)

The synoptic, radiation and precipitation physics are standard and well cited. Two cost claims fail.

- **The 1 Hz grid tick.** Each synoptic cell evaluates:
  - 12 Gaussian pressure systems, one `exp` each;
  - 2–24 front `tanh`;
  - Magnus `exp`, Bolton's `ln`, and Koschmieder.

  That is about 200–600 ns a cell, so 13–39 ms of work for 256². Radiation and surface grids add 13–39 ms more. The
  design states 0.06 ms "across 10 cores": about 1 ns a cell, which is not possible with these transcendentals.
  - Done once a second in one step, it is an 8–24 ms spike of wall time.
  - **Spread it over the second:** 1/240 of the rows each step, in fixed row order, which is deterministic. That
    costs 0.09–0.25 ms of wall time a frame, at the weather row's limit.
  - Or cache the systems' contributions and update cells where they changed by more than a tolerance.
- **Time skips.** The design evaluates grids at every 10-minute sub-step.
  - A 24 h skip is then 144 × 26–78 ms = **4–11 s**, against the design's under 0.8 ms.
  - A year (W4) takes 30–90 minutes, against 300 ms.
  - **Fix:**
    - advance only the synoptic driver (about 4 KB) at 10-minute sub-steps;
    - accumulate the per-cell integrals (rain, snow, freeze–thaw count, mean radiation) in closed form along each
      system's track, or on a 64 × 64 skip grid at 1-hour sub-steps;
    - evaluate full grids only at the end;
    - evaluate fine-grained state only where something the player owns or uses lies: sites, roads in use,
      catchments.

  Restate W4 and §5.1 from that.

---

## 3. Stability and determinism

### 3.1 Stiffness at 240 Hz (p1, p2)

| Mechanism | `ωh` or `ch/m` at 240 Hz | Verdict |
|---|---|---|
| Hydrostatic heave of a wall-sided float, `ω ≤ √(g/T)` | 0.013 (1 m draft), 0.13 (1 cm), 0.41 (1 mm) | **Not stiff.** The design's "`ω_n Δt ≈ 1.8` for a 1 kg crate" needs a 0.2 mm draft (correction 1). Held explicitly through the step, it is fine. At LOD1's 60 Hz it is still under 0.6 down to 1 cm |
| Added mass, explicit `−m_A a_prev` | grows as `(−m_A/m)^k`; diverges for any `m_A > m` at any step | HYDW-03 diverges in 137 steps; **implicit added mass required** |
| Implicit added mass (`M_A` in the link's inertia) | — | HYDW-03 period 2.9395 s against 2.9395 s (0.000 %), amplitude held for 30 s |
| Quadratic drag on a light, wide body (1 kg, 0.5 m² plate at 5 m/s) | `c h / m = 21` | diverges in 2 steps explicitly; stable implicitly (added mass ratio 141) |
| Main rotor flapping, `hΩ` | 0.23 | Trapezoidal per blade: amplitude +0.7 %, phase 4.2°; **at mid-step azimuth 2.4°** (AERO-06 asks ±3°) |
| Tail rotor or propeller, `hΩ` | 1.1–1.2 | Per blade fails: thrust **+11.5 %**, flap phase **66° off**. Use multiblade, disc-averaged and quasi-steady (§7.1) |
| Pitt–Peters inflow, backward Euler | `h / τ ≈ 0.09` | Stable; within 0.2 % of the reference after a collective step |
| Rotor shaft `∂Q/∂Ω` against rotor inertia | about 0.004 | Not stiff; `Drive::Torque`'s damping suffices |
| Torricelli between compartments, explicit at 60 Hz | `dQ/dΔH → ∞` as `ΔH → 0` | Mass exact, but the sign flips **every step** (21 µm through a door; under 0.01 µm at a small breach). Flow view and sound read the sign. **Use the exact square-root step pairwise, or the implicit network (§4)** |
| Shallow-water run-off at 0.125 m | Courant `√(gh) Δt / Δx` | 0.24 at 60 Hz, 0.48 at 30 Hz, **2.67 at 10 Hz**. At 10 Hz the outflow is 40 % wrong although mass is exact. *Conserving is not the same as stable* |

### 3.2 The rotor and the core's substep split (the most important finding)

`kn-physics` (`world/step.rs`, `substeps_needed`, `MAX_TURN = 0.05`) splits the **whole world's** step so that no
joint turns more than 0.05 rad a substep. The splits it forces:

| Spinning part | Substeps |
|---|---|
| Main rotor at 55.5 rad/s | 5 |
| Tail rotor at 267 rad/s | 16 (the cap) |
| Aircraft propeller at 283 rad/s | 16 |
| Marine propeller at 209 rad/s | 16 |

It exempts only a **leaf** that **spins on its own axis** (`kn-articulation` `Link::spins_on_its_axis`: axis through
the centre of mass, equal transverse inertias) and that **no contact, loop joint or rope reads**.

The design (`air-water-aero.md` §4.1, §4.4; `air-water.md` §9.2 Q3) breaks that exemption in three ways:
1. A **2-blade rotor's inertia is not axisymmetric** (`I_x ≠ I_y` in the rotor plane).
2. The **rotating swashplate ring and pitch links**, if they are bodies, make the mast a non-leaf.
3. A blade-strike **collision shape** puts the hub in a contact pair.

Any one of them makes every island in the world take 5–16 substeps (§1.2: 59–1,100 ms).

**Design rule (correction 5):**
- The mast, hub and blades are one axisymmetric, unread leaf. Its polar inertia is exact, and its transverse inertia
  is the hub's alone. This is physically right for a teetering or articulated rotor, whose hinges carry no moment
  about them. Blade flap, lag and teeter live in `kn-aero-rotor`'s states.
- The rotating swashplate ring, pitch links and blade pitch are rotor-crate kinematics, drawn from its values.
  - The non-rotating ring is the physics body the controls move.
  - Pitch-link loads come back to it as forces.
- Blade strike is a swept-disc query in `kn-aero-rotor` that raises a break event. It is not a physics contact.
- A rigid 2-blade propeller's 2/rev gyroscopic moment is an explicit moment from `kn-aero-rotor`.
- The same rule holds for marine propellers (3–5 blades are axisymmetric), tail-rotor shafts and fans.
- Gear and belt coupling rows are already not "readers" (`read_bodies` marks contacts, loops and ropes), so coupled
  drive shafts keep the exemption.
- **Test:** a helicopter in hover and a boat at full throttle in the same world as scene A, with the profile's
  `world: substeps` equal to the base count.

### 3.3 Determinism

The designs follow the rules: `libm`, sorted IDs, counter-based PRNGs, step-indexed time and fixed phases. The
specific risks:
- **The ocean FFT** must be the design's own fixed-order radix-2 transform. NumPy's or a library's SIMD transform
  reassociates differently by width. The GPU's `f32` transform is visual only, and the parity test
  (`< 1e-3 m`) stays a test of the renderer, not of the simulation.
- **Spatial sums** of wake nodes, downwash emitters and gust packets must be summed in ID order after the spatial
  query, as the design says.
- **Run-off** (p3) is bit-identical between repeats by construction:
  - the state is integer: water in nanometres, soil in micrometres, with carried remainders;
  - each face's flux depends only on its two cells;
  - each cell sums its four faces in a fixed order.

  Row bands are therefore thread-invariant. The Rust test must still run 1 against 10 threads.
- **Spreading the 1 Hz weather tick** over 240 steps must use a fixed row schedule, never a "do work until time
  runs out" loop.

---

## 4. Integration with the core and the networks

- **The hooks do not exist yet.** In `kn-physics` today there are `apply_force`, `set_joint_drive` and
  `Drive::Torque { torque, damping }` (implicit damping on one-axis joints, moved to the left-hand side in
  `dynamics.rs`). `BodyDamping`, `set_added_inertia` and `set_body_payload` are designs only.
  - **`AddedInertia`.** The link's own inertia is built as `Si::rigid(mass, 0, I)` (`dynamics.rs`), which cannot hold
    a direction-dependent mass. It needs a general symmetric 6 × 6 added into the link's spatial inertia before the
    articulated pass, and into Ω.
    - Gravity is applied as `g · link.mass` in `f_ext`, so added mass will correctly not gain weight, provided the
      hook never touches `link.mass`.
    - The velocity-product term `v × I v` then carries part of the Munk moment, which is correct for added mass.
  - **`BodyDamping`.** Fold `h C_sym` into the link's spatial inertia in the same way drive damping is moved onto `D`:
    a linearly implicit term, zero extra passes. Put the rest of `C` into `F₀` (§2.5).
    - Do not make it six solver rows a body: that is 1.9 µs a body-step, more than the hydrostatics.
    - Test it on p1's plate case: `c h / m = 21`, added mass ratio 141.
  - **`set_body_payload`.** Changing mass at a fixed velocity creates momentum and kinetic energy. Floodwater,
    bucket soil and fuel all enter at their own velocity. Apply the momentum exchange `ṁ (v_in − v)` as an impulse
    when the payload changes, or energy is gained (correction 20).
- **Flooding should be a `kn-net-fluid` network.**
  - Compartments become tanks, with capacitance from their sounding tables.
  - Openings and breaches become orifices, with the laminar–turbulent regularisation the network solver already
    needs.
  - Bilge pumps and through-hulls are already in that network.

  This gives an implicit, conserving and chatter-free solve on the existing solver, and removes a second
  orifice-flow implementation from `kn-flood`. `kn-flood` keeps geometry, openings, sounding tables, free-surface
  centre of mass and slosh. The network's component split (`decisions.md` §16) keeps each ship's flooding its own
  component.
- **`kn-aero-duct` and `kn-net-heat`** (fan and radiator) are fine as designed. The fan's torque is held at 240 Hz with
  `∂T/∂ω` as `Drive` damping, and the duct equilibrium runs at 60 Hz.
- **The propeller governor** on the engine's oil circuit and the rudder's hinge moment are ordinary network and joint
  couplings.
- **Lightning's pre-allocated flashover conductance slots** in `kn-net-ac` are the right pattern (no topology
  refactorisation). The 0.2–2 S slot is a numeric change in one component.

---

## 5. Prototype results in brief

| Check | Result |
|---|---|
| HYDW-01, draft and GM by clipping | exact; righting moment = wall-sided; the expected 5° value needs correcting (25,973 N·m) |
| HYDW-03, added mass 1.2× | explicit diverges in 137 steps; implicit period error 0.000 % |
| Light plate entering water | explicit diverges in 2 steps; implicit stable |
| HYDW-08, initial inflow | 21.57 L/s (design 21.56) |
| Unvented hold | stops flooding at 9.8 kPa; isothermal against `n = 1.2`: 0.177 against 0.148 m |
| Door between compartments | explicit at 60 Hz: sign flip every step (21 µm); exact square-root step: none, equal in 2.575 s |
| Free-surface moment | double count: GM 0.484 against 0.628 m (−23 %) |
| Slosh | real mode periods 2.4–4.7 s against a lag of 0.18–0.26 s; at roll resonance 2.7× against 0.93× |
| Caradonna–Tung thrust | BEMT +26 % at 8° and 12°, +39 % at 5° |
| AERO-04 | 66.9 kW, FM 0.664: inside the band |
| Collective step at 240 Hz | thrust within 0.22 % of the 24 kHz reference; `τ` 47.8 ms (blade feedback included) |
| Cyclic step at 240 Hz | flap 1/rev amplitude +0.7 %, phase 4.2° (2.4° at mid-step) |
| Tail rotor, 64° a step, per blade | thrust +11.5 %, flap phase 66° off: rejected |
| Lifting line | Jacobi diverges (2.1–14.5); GS leaves 4–16 % after a gust |
| Gust coherence, 60 m boom | coherent gust +12 % peak load |
| Run-off: water and soil ledgers | **0 error** in every run; repeat runs bit-identical |
| Run-off without a Froude limiter | 99th-percentile Froude **42**: spurious |
| Run-off grid sensitivity (5 min, 20 L/s run-on into the trench) | incision 11.6 cm at 0.125 m, 8.2 at 0.25 m, **2.1 at 0.5 m**; eroded 567, 826 and 46 L |
| Run-off at 10 Hz on 0.125 m | Courant 2.67; outflow 3.45 m³ against 5.75 m³: wrong though conserving |

---

## 6. Run-time surface water and erosion (the digging bar)

**What players praise:** rain carving creeks through dug ground, and rivers rerouting. Today the designs have only:
- weather's 1 Hz "1-step downhill redistribution" of puddles, at most 255 mm (`weather-precip.md` §1.2);
- Manning river splines that cannot move (`air-water-hydro.md` §2.1);
- erosion only in the world bake.

The terrain pre-validation already listed "no water in trenches beyond 255 mm". p3 shows the behaviour is buildable
within budget. The design:

1. **Ownership.**
   - A `runoff/` feature in `kn-water-surface`: pure arrays, foundation-only, as its rank requires.
   - It is driven by `kn-couple-terrain`, which passes bed heights and soil kinds in, and commits erosion and deposition
     as ledger transfers through the existing `PatchCommit` path.
   - Weather passes rain and evaporation. `kn-water-surface` owns the water depth on active fine patches; the `u8`
     puddle becomes a cache for tyres.
2. **The grid is the terrain's 0.125 m.**
   - Erosion is resolution-sensitive: at 0.5 m the incision is 5× too shallow, and at 0.25 m eroded volume differs by
     45 %.
   - Flow is solved only on **flowing cells** (depth over about 1 mm, plus a one-cell halo). Other wet cells keep a
     film for tyres and evaporation.
3. **The water.**
   - Local-inertial shallow water with semi-implicit Manning friction (Bates et al. 2010; de Almeida et al. 2012) and
     a **Froude limiter, `Fr ≤ 1`**. The local-inertial form is invalid for supercritical flow (de Almeida & Bates
     2013), which steep cut faces produce.
   - If supercritical fidelity matters later (spillways, overtopped berms), use a positivity-preserving, well-balanced
     central-upwind scheme (Kurganov & Petrova 2007) at about 2–4× the cost.
4. **The rate.**
   - 30 Hz, with deterministic CFL substeps chosen from the largest flowing depth (a max is order-independent).
   - **Ponds deeper than about 0.3 m become level pools:** one surface level per basin, a volume ledger, spill points
     and seepage. They are like `LakeDef`, so a flooded pit does not drive the CFL limit to 60 Hz or beyond. A pool
     returns to the solver when its spill point overtops.
5. **The soil.**
   - WEPP rill detachment `K_r (τ − τ_c)(1 − G/T_c)`, transport capacity `k_t τ^1.5` and settling deposition (Nearing
     et al. 1989; Flanagan & Nearing 1995). Bed shear comes from Manning.
   - `K_r` and `τ_c` come per soil kind from the WEPP database, scaled by moisture, frost and compaction from the
     terrain state.
   - Suspended load carries its soil kinds in the terrain's 8-kind ledger. Its units are the terrain's 40 µm units
     with remainders carried.
   - Undercut banks slump through the terrain's own relaxation and Culmann caving with the wet repose angle. That is
     what turns an incision into a creek with walls.
6. **The boundaries.**
   - Macro-tile routing (D8 flow accumulation and the catchment's Nash hydrograph) delivers run-on at the active
     region's edges.
   - Outflow returns to the macro routing.
   - A river reach crossing an active region is handed to the grid locally: discharge `Q(t)` in at the upstream edge,
     the lowest outlet out.
   - **Rerouting:** when the outflow leaves by a different edge than the reach's downstream path, the reach is re-traced
     on the macro DEM from that outlet and re-baked locally. This is a Phase-4 world feature; the solver supports it
     from the start.
7. **The budget.**
   - Add a row, **surface water and erosion, 0.15 ms average and 0.30 ms worst**, taken from the reserve (0.35) in
     `consistency.md` §3.1.
   - The active region is about 50 × 50 m around active digs and the player, at 0.06–0.16 ms of wall time with 10 % of
     cells flowing. Priority goes by distance.
   - Elsewhere only macro routing runs. It is dormant when dry: an hour after rain stops, unless pools spill.
8. **Time skips.**
   - Real-time replay of hours of rain is too costly.
   - On skips, run the macro routing, set pool levels by volume balance, and apply erosion only on active sites at a
     morphological acceleration factor (Roelvink 2006) with a stated tolerance.
   - Whether a skip may carve creeks is an **open question for the owner**. A conservative default is no new
     incision during skips.
9. **Acceptance tests.**

   | Test | Requirement |
   |---|---|
   | RO-1 | Ledgers exact: water and every soil kind, 0 units of error over a 1 h storm |
   | RO-2 | Dam break on a dry bed against Ritter's solution: front speed `2√(g h₀)` within 5 % |
   | RO-3 | Steady flow on a 2 % plane: Manning normal depth within 1 % |
   | RO-4 | A 30 % chute: no negative depth, no growth, `Fr ≤ 1` held |
   | RO-5 | Incision rate against a published rill-flume measurement for one soil (e.g. Elliot et al. 1989 WEPP rill data) within ±30 % |
   | RO-6 | Bit-identical on 1 and 10 threads |
   | RO-7 | A pit filling to a level pool and spilling: no oscillation at the hand-over, volume exact |
   | RO-8 | The 50 × 50 m site in a cloudburst within 0.16 ms of wall time on the M4 |

---

## 7. Recommendations

### 7.1 Models

| Area | Model |
|---|---|
| Hull forces | Waterline clipping with direct pressure integration, as designed. Wake and wave sampling at 9 probes with a quadratic fit |
| Added mass | Implicit, in the link's general 6 × 6 inertia. Cummins memory as designed |
| Drag tangents | Implicit symmetric part folded into the articulated inertia; the rest explicit |
| Compartments | Sounding tables for level, centre of mass and free-surface inertia against volume, heel and trim. One slosh oscillator a compartment. Flooding as a `kn-net-fluid` network. Isothermal air |
| Main rotor | Per-blade BEMT at the mid-step azimuth. Pitt–Peters with `V_T` in the first row. Trapezoidal flapping with the aero damping implicit. Tip loss in momentum (or B-factor), with a cited 3-D correction to match measured thrust |
| Tail rotor and propellers | 4–8 virtual azimuths, disc-averaged. Flapping as quasi-steady tip-path-plane harmonics (multiblade coordinates). An axisymmetric, unread mast leaf |
| Wings | Lifting line by direct factored solve. Newton in stall |
| Wind | Frozen advected von Kármán field sampled at stations. Gust packets in a spatial index. One `AtmoSample` per body or station per step |
| Lattice booms and slung loads | Section solidity (ISO 4302) at ≤ 12 stations |
| Ocean | As designed, budgeted at 14 deterministic transforms, spread across cores |
| Weather grids | Spread over the second, row-scheduled. Skips advance the driver and closed-form integrals |
| Run-off and erosion | §6 |

### 7.2 Build order

1. **The core hooks** (Phase 1 core, before 1f), each with its test:
   - general added inertia;
   - the damping fold;
   - payload with momentum exchange;
   - **the axisymmetric-leaf rule documented for rotors and propellers**, with the mixed-world substep test.
2. **`kn-atmo`**, with the turbulence field and indexed packets.
3. **`kn-water-surface`**: the ocean, its FFT cost measured first, and level pools.
4. **`kn-hydro`**: clipping, added mass and the boats. HYDW-01, -03 and -06.
5. **`kn-flood`** on `kn-net-fluid`: HYDW-08, the slosh test and the unvented test.
6. **`kn-aero-surface`** with the direct lifting line, the section method and the damping split.
7. **`kn-aero-rotor`**: the main rotor per blade, the tail rotor in multiblade coordinates; the substep test.
8. **`kn-aero-duct`.**
9. **Weather grids**, spread, with skip integrals.
10. **Run-off and erosion**: after the terrain's fine patches and ledger exist, before Phase 4's rivers.

### 7.3 New or changed acceptance tests

| Test | Change |
|---|---|
| HYDW-01 | Expected value 25,973 N·m at 5° (wall-sided, `g = 9.80665`); keep 0.1 % |
| HYDW-08b (new) | A wide 4 m tank, half full, rolled at its slosh period: free-surface tilt amplification 2–3× (against a modal or experimental reference, Abramson 1966), and GM reduced by `I_FS/∇` only once (±1 %) |
| HYDW-08c (new) | Two compartments through a door: no sign reversal of flow after they equalise; equalisation time within 2 % of the exact square-root law |
| HYDW-11 (new) | A 1 kg plate dropped flat at 5 m/s: stable; no energy gain |
| AERO-04b (new) | Caradonna–Tung 5°, 8° and 12° thrust (0.0021, 0.00459, 0.00796) within a stated band, ±10 % after a cited 3-D correction |
| AERO-04c (new) | A published `C_P`–`C_T` hover set (to be verified), FM within ±5 % |
| AERO-06 | `τ = M₁₁ / ((4 λ₀ + σ a / 4) Ω)`; the cyclic phase within ±3° at 240 Hz (mid-step azimuth) |
| AERO-11 (new) | A 2-blade tail rotor at 267 rad/s in μ = 0.25 edgewise flow: mean thrust within 2 % of a 48 kHz reference |
| AERO-12 (new) | Mixed world: helicopter, propeller aircraft and boat with scene A; `world: substeps` equal to the base |
| AERO-13 (new) | Lifting line after a 2° gust: within 0.2 % of the direct solution in one step |
| ATMO-07 (new) | Turbulence coherence between two points 10, 30 and 60 m apart against the von Kármán coherence (±10 %) |
| WTH-19 (new) | The 1 Hz tick spread over the second: no step over 0.1 ms of weather work; a 24 h skip in under 50 ms |
| RO-1 … RO-8 | §6 |

### 7.4 Numbered corrections to the design documents

1. **`air-water.md` §2.1, the table.**
   - Buoyancy is not stiff (`ωh ≤ √(g/T) h`: 0.13 at 1 cm of draft). The "1 kg crate `ω_n Δt ≈ 1.8`" row is wrong.
   - The stiff terms are added mass above the body's own mass, and the quadratic drag of light, wide bodies
     (`c h / m = 21` for a 1 kg, 0.5 m² plate).
2. **`air-water.md` §2.2 and `consistency.md` §2.**
   - The hooks are not in the core yet.
   - `AddedInertia` needs a general 6 × 6 link inertia in place of `Si::rigid`, and must not change `link.mass`.
   - `BodyDamping` is folded into the articulated inertia like drive damping, never added as solver rows.
3. **`air-water-aero.md` §6.1.** Split the aerodynamic Jacobian: its symmetric positive part implicit, the rest
   explicit. Forcing it to be symmetric and positive erases galloping, stall flutter, spin autorotation and VRS
   roughness.
4. **`air-water-aero.md` §2.1.** The lifting line by a direct factored solve. Two Jacobi iterations diverge, and two GS
   sweeps leave 4–16 %.
5. **`air-water-aero.md` §4.1 and §4.4; `air-water.md` §9.2 Q3.** The rotor's spinning parts are an axisymmetric,
   unread leaf (§3.2):
   - no rotating swashplate, pitch-link or blade bodies;
   - blade strike by a swept-disc query;
   - a 2-blade propeller's 2/rev moment applied explicitly.

   Otherwise the world splits into 5–16 substeps.
6. **`air-water-aero.md` §4.2.**
   - Rotors with `hΩ > 0.5` (tail rotors, propellers) use multiblade coordinates with 4–8 virtual azimuths and
     quasi-steady tip-path-plane flapping.
   - Main rotors are evaluated at the mid-step azimuth.
7. **`air-water-aero.md` §4.2 (tip loss) and §7.1, AERO-04.**
   - Put tip loss in the momentum balance, or use a B-factor.
   - Add measured thrust and power cases (Caradonna–Tung, checked; a `C_P`–`C_T` set, to be verified).
   - The stated ±5 % accuracy on hover power is unproven, and plain BEMT is +26 % on measured thrust.
8. **AERO-06.** The time constant includes the blades' feedback: 47.8 ms against 60.4 ms for AERO-04's rotor.
9. **AERO-05 and §4.6.** Cheeseman–Bennett is singular at `z/R = 0.25`. Clamp it, or use Hayden (1976).
10. **AERO-08.** State the forward speed. A vertical autorotation descends at about 13–14 m/s, outside the band of
    7.5–10.5.
11. **`air-water-atmosphere.md` §3.2, §4 and §6.**
    - Use a frozen advected turbulence field in place of per-body Dryden. A coherent gust is +12 % on a 60 m boom, and
      neighbours get unrelated gusts.
    - Index the gust packets, wake segments and emitters.
    - `sample_atmo` costs 0.3–2 µs, not 0.09. Query it once per body or station.
12. **`air-water-aero.md` §1.2, item 4; `weather-precip.md` §4 (cranes).** Lattice booms by ISO 4302 section solidity
    and shielding at ≤ 12 wind stations. Per-member queries cost 0.09–0.21 ms of wall time a crane.
13. **`air-water-hydro.md` §1.2 and §8.**
    - The ocean needs 14 transforms a 60 Hz tick, at 40–160 µs each in deterministic scalar f64: 0.3–2.3 P-core ms a
      frame. The design says 0.07 ms.
    - Spread the transforms across cores, and measure them first.
14. **HYDW-01.** The expected 5° moment is 25,973 N·m (wall-sided).
15. **`air-water-hydro.md` §6.2, item 3.** Remove `ρ g I_FS sin φ`: the shifted centre of mass already is the
    free-surface moment. As written, GM is −23 %.
16. **Same section.** Replace the slosh lag `τ = 0.4 √(B/g)` with the first sloshing mode as a damped oscillator.
17. **`air-water-hydro.md` §6.2, item 1.** Flooding as a `kn-net-fluid` network (§4), or at least the exact pairwise
    square-root step. Explicit Torricelli at 60 Hz reverses the flow every step at equal levels.
18. **Same, item 2.** Trapped air isothermal (`n = 1`) for slow flooding.
19. **`air-water-hydro.md` §6.1.** Sounding tables per compartment for level against volume, heel and trim.
    Bisection with clipping costs 0.36–1.44 ms a step for 24 compartments.
20. **`consistency.md` §2, `set_body_payload`.** Apply the momentum exchange `ṁ (v_in − v)` when a payload changes:
    floodwater, bucket soil and fuel. Otherwise energy is gained.
21. **`air-water.md` §5.2 and `weather.md` §5.2.** Recompute the "Total Sim" columns with the machines' and physics
    rows:
    - 100 boats' machines: 24–142 ms;
    - 50 helicopters: 12–71 ms;
    - the fleets need the machine LOD of `kernels-and-fleets.md`.

    The water and air models fit 0.80 ms with LOD (AW1 0.07–0.33 ms).
22. **`weather.md` §5.2, `weather-synoptic.md` §5–6 and `weather-precip.md` §5.**
    - The 1 Hz grid tick is 26–78 ms of work, not 0.06–0.15 ms. Spread it over 240 steps.
    - Time skips advance the driver and closed-form integrals, not full grids. The 24 h skip is 4–11 s as written, and
      W4's year is 30–90 minutes.
23. **`weather-precip.md` §1.2, `air-water-hydro.md` §2.2, `terrain.md` §3.6 and `consistency.md` §3.1.**
    - Add run-time surface water and erosion (§6), owned by `kn-water-surface` `runoff/` and driven by
      `kn-couple-terrain`.
    - Deep water in pits becomes level pools; this also lifts the 255 mm puddle cap.
    - Add the budget row of 0.15 / 0.30 ms.
24. **`air-water-hydro.md` §2.1.** River reaches crossing an active region hand over to the run-off grid, and are
    re-traced when their outlet moves. This is the "river reroutes" behaviour.
25. **`air-water-hydro.md` §4.4.** Wake and wave sampling at 9 probes per hull, never per vertex: 7× cheaper in crowded
    storms.

### 7.5 Open questions

**For the owner:**
- Whether time skips may carve new creeks (§6, item 8).

**Engineering choices taken as recommended above:**
- the turbulence field in place of per-body Dryden;
- flooding on `kn-net-fluid`;
- multiblade coordinates for tail rotors.

---

## References

- Abbott, I. H. & von Doenhoff, A. E. (1959). *Theory of Wing Sections*. Dover.
- Abramson, H. N. (ed.) (1966). *The Dynamic Behavior of Liquids in Moving Containers*. NASA SP-106.
- Bates, P. D., Horritt, M. S. & Fewtrell, T. J. (2010). A simple inertial formulation of the shallow water
  equations for efficient two-dimensional flood inundation modelling. *J. Hydrology* 387, 33–45.
- Caradonna, F. X. & Tung, C. (1981). Experimental and analytical studies of a model helicopter rotor in hover. NASA
  TM-81232; also 6th European Rotorcraft Forum (1980), paper 25. Thrust values checked against the scanned original:
  <https://dspace-erf.nlr.nl/server/api/core/bitstreams/a7faa9da-10c8-45c2-9d93-26d557e4bc10/content>.
- Cheeseman, I. C. & Bennett, W. E. (1955). The effect of the ground on a helicopter rotor in forward flight. ARC
  R&M 3021.
- de Almeida, G. A. M., Bates, P., Freer, J. E. & Souvignet, M. (2012). Improving the stability of a simple formulation
  of the shallow water equations for 2-D flood modeling. *Water Resour. Res.* 48, W05528.
- de Almeida, G. A. M. & Bates, P. (2013). Applicability of the local inertial approximation of the shallow water
  equations to flood modeling. *Water Resour. Res.* 49, 4833–4844.
- Den Hartog, J. P. (1956). *Mechanical Vibrations* (4th ed.). McGraw-Hill. (Galloping criterion.)
- Elliot, W. J. et al. (1989). *A Compendium of Soil Erodibility Data from WEPP Cropland Soil Field Erodibility
  Experiments 1987 & 88*. NSERL Report 3.
- EN 1991-1-4:2005. *Eurocode 1: Wind actions*, Annex B.
- EN 13001-2:2014. *Crane safety: General design, Part 2: Load actions*.
- Flanagan, D. C. & Nearing, M. A. (eds.) (1995). *USDA Water Erosion Prediction Project: Hillslope Profile and
  Watershed Model Documentation*. NSERL Report 10.
- Graham, E. W. & Rodriguez, A. M. (1952). The characteristics of fuel motion which affect airplane dynamics. *J. Appl.
  Mech.* 19, 381–388.
- Harrington, R. D. (1951). Full-scale-tunnel investigation of the static-thrust performance of a coaxial helicopter
  rotor. NACA TN-2318. (Single-rotor data to be verified.)
- Hayden, J. S. (1976). The effect of the ground on helicopter hovering power required. *AHS 32nd Annual Forum*.
- Ibrahim, R. A. (2005). *Liquid Sloshing Dynamics*. Cambridge University Press.
- ISO 4302:2016. *Cranes — Wind load assessment*.
- Knight, M. & Hefner, R. A. (1937). Static thrust analysis of the lifting airscrew. NACA TN-626. (To be verified.)
- Kurganov, A. & Petrova, G. (2007). A second-order well-balanced positivity preserving central-upwind scheme for the
  Saint-Venant system. *Commun. Math. Sci.* 5(1), 133–160.
- Leishman, J. G. (2006). *Principles of Helicopter Aerodynamics* (2nd ed.). Cambridge University Press.
- Mann, J. (1998). Wind field simulation. *Probabilistic Engineering Mechanics* 13(4), 269–282.
- Nearing, M. A., Foster, G. R., Lane, L. J. & Finkner, S. C. (1989). A process-based soil erosion model for USDA-Water
  Erosion Prediction Project technology. *Trans. ASAE* 32(5), 1587–1593.
- Pitt, D. M. & Peters, D. A. (1981). Theoretical prediction of dynamic-inflow derivatives. *Vertica* 5(1), 21–34.
- Rawson, K. J. & Tupper, E. C. (2001). *Basic Ship Theory* (5th ed.). Butterworth-Heinemann.
- Roelvink, J. A. (2006). Coastal morphodynamic evolution techniques. *Coastal Engineering* 53, 277–287.
- Ruponen, P. (2007). *Progressive Flooding of a Damaged Passenger Ship*. Doctoral dissertation, Helsinki University of
  Technology.
- Veers, P. S. (1988). *Three-Dimensional Wind Simulation*. Sandia Report SAND88-0152.
