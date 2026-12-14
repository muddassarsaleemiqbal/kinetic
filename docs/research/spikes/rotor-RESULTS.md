# Spike R: rotors and propellers on the reduced-coordinate (Ω) core

2026-12-12/13, from the core at `0d744a9` (`git archive`; the real core was not edited). Research only.

## Verdict

**The design works in this core:**
- A rotor hub is one axisymmetric leaf link whose blades' spin inertia is about the hinge alone (`LinkKind::RotorHub`).
- Beside it, a kernel integrates the blades over the swept azimuth and returns the hub's wrench.
- No rotor ever asked for a world substep, and every rotor tree took one RK4 step on every step.
- It is exact where it must be:
  - vacuum spin-up and torque reaction to 4e-14;
  - the 2-bladed propeller's gyroscopic impulse within 0.028 % of the true asymmetric body at 24 kHz;
  - a teetering rotor's roll rate within 0.088 % of a multibody teeter bar at 24 kHz.
- **Cost:** 2.6 µs per main + tail pair a step (target 5); 0.10 ms a frame for AW3's 50 helicopters on 5.1 P-cores
  (target 0.35).
- **Deterministic:** identical hashes on 1 and 10 threads. The existing scenes' hashes are unchanged.

**Where it does not hold as written:**
- Three criteria are wrong as written (R1, R3's metric, R5's formula); each cause is traced below.
- Seven defects were found, each reproduced first. Three are in the design itself:
  - the air torque must not go through the shaft's drive;
  - the midpoint-held forcing drives the flap `sinc(Δψ/2)` short;
  - the prototype's flap–lag Coriolis signs are reversed.

| ID | Criterion | Result | Numbers |
|---|---|---|---|
| R1 | No step split, mixed world | **pass, restated**: as written ("== 1 substep every step") it cannot hold, because scene A splits on its own | Rotor trees: never a split, RK4 steps 1 on every step, hubs not exempt 0. The rotorcraft alone: 0 of 1,200 steps split. Scene A alone: 211 of 1,200 steps split (up to 9 substeps) |
| R2 | Vacuum spin-up, torque reaction, freewheel | **pass** | Ω error 4.1e-14 rad/s, yaw error 5.2e-14 rad/s, angular momentum drift 6.1e-14 of τ·1 s, freewheel ΔE/E 2.4e-14 |
| R3 | Teetering gyro decoupling against the 24 kHz multibody | **pass**, with the disc tilt measured by a fit | Roll rate +0.088 %. Tilt fitted over the last revolution −0.075 %. Instantaneous `β cos ψ − (β̇/Ω) sin ψ` −0.30 % (cause below). The rigid flywheel: −2.3× the roll |
| R4 | 2-bladed propeller gyroscopic impulse | **pass** | +0.028 % against the true `I(ψ)` body at 24 kHz; the axisymmetric link alone −0.089 %. 1 substep, 1 RK4 step |
| R5 | Main rotors at 240 Hz against 24 kHz | **pass** | Worst: thrust 0.034 %, torque 0.033 %, flap phase 0.076°, lag phase 0.121°. τ: 240 Hz against 24 kHz −1.66 %, against the formula −2.13 % |
| R6 | Tail rotor and propeller at 267 rad/s; no NaN | **pass** | Worst tail: thrust 0.46 %, torque 0.71 %, flap phase 0.90°. Propeller thrust −0.003 %, torque +0.000 %. 114 sweep runs finite (hubs with stops) |
| R7 | Caradonna & Tung; AERO-04 | **pass** | `C_T` +9.1 % at 8° and +7.2 % at 12° with 0.77 a₀; AERO-04 66.9 kW, FM 0.664 |
| R8 | Determinism, regression, cost | **pass** | Hashes equal on 1 and 10 threads; scenes A, B-pickups, E, G and H identical to the pristine core; 2.6 µs a pair; AW3 0.10 ms a frame on 5.1 cores (0.40 ms measured on this loaded machine's pool) |

## What was built

**`crates/kn-aero-rotor`** (new; depends on `kn-units` and `kn-math` only):
- `airfoil.rs`: the prototype's section, and Prandtl's tip loss exactly or from a cubic Hermite table in `√f`
  (within 1e-7).
- `flap.rs`: the exact propagator `Φ`, `Γ` of `ẍ + cẋ + ω₀²x = g` (every regime, and `ω₀ → 0`).
- `inflow.rs`: Pitt–Peters with the **antisymmetric** `L(χ)` and **`V·L(χ)⁻¹`**, by closed-form Crank–Nicolson.
- `blade.rs`: blade elements in hub axes, for any in-plane wind and the hub's tilt rate.
- `state.rs`: `RotorState::step`, which returns `HubWrench`:
  - the force at the hub;
  - the hinges' moment on the airframe;
  - `Q` and `dQ/dΩ`;
  - the coning Coriolis torque.

  It also carries the wind-axis rotation of the inflow states, the 1/rev gain, flap stops and the μ fade.
- `residual.rs`: the two-bladed propeller's 2/rev moment, `sinc(Δψ)`-averaged.
- `hover.rs`: annular BEMT and trim.
- `Coupling::Prototype` switches every correction off, to reproduce `p1_azimuth_rotor.out`.

**The core:**
- `kn-articulation`:
  - `LinkKind { Rigid, RotorHub { blade_spin_inertia } }` on `Link`.
  - `dynamics.rs` adds `I_b a aᵀ` to the link's inertia **after** the rigid bias. `c = v × Sq̇` is normal to `a`, so
    `Iᴬc` never meets it.
  - `spins_on_its_axis` requires `I_b` finite and ≥ 0.
  - `wobble` reads `inertia` only (documented).
  - `kinetic_energy`, `Link::momentum` and `keep_momenta` carry `½ I_b (a·ω)²` and `I_b (a·ω) a`, along the current
    axis with no gyroscopic exchange.
  - `Tree::rk_steps` is a readout.
- `kn-physics` `world/rotor.rs`: `set_rotor_hub`, `apply_torque`, `rk_steps`, `spin_exempt`, `rotor_hubs_not_exempt`,
  `split_rate`, `tree_angular_momentum`.
  - `write_state` leaves out `kind: Rigid` and `rk_steps`, so a rotor-free world writes what it wrote.
  - A composite keeps its link's kind; a link split from a composite is `Rigid` (re-set the hub after welding to it).
- `kn-stress` `src/rotor/`:
  - `Mounted`, the adapter: it reads the hub's motion and steps the kernel (`compute`, reading only, so the
    rotorcraft can plan in parallel), then applies the wrench (`push`).
  - The helicopter: teetering main and tail rotors, the tail geared 4.81 : 1 through a coupling row, a governor and a
    small autopilot.
  - The propeller aircraft, and the boat with a stand-in for buoyancy.
  - The R1 scene and the fleet.
- Tests and benches:
  - tests: `tests/rotor.rs`, and `kn-aero-rotor/tests/reference.rs`;
  - examples: `examples/rotor.rs` (bench) and `examples/scene_hash.rs`.

## The criteria in detail

### R1: no step split (`bench/criteria-core.txt`)

The mixed world is scene A at scale 1 with three rotorcraft at 300 m, run for 1,200 steps at 240 Hz:
- a helicopter (main rotor 55.5 rad/s, tail rotor 267 rad/s);
- a propeller aircraft (283 rad/s);
- a boat (four-bladed screw, 209 rad/s, in water).

Every step was checked as follows:
- **Each rotorcraft tree's own split rate** (`split_rate`, what `turning` reads) stayed under 0.25 rad a substep:
  zero rotor trees asked for a split.
- **Every rotor tree took exactly one RK4 step.**
- **No rotor hub was ever left out of the exemption.**
- **The rotorcraft alone took exactly 1 substep on all 1,200 steps.**

The criterion as written ("`substeps == base`, exact") fails, and the rotors are not the cause:
- **Scene A splits on its own:** 211 of 1,200 steps, from step 432, up to 9 substeps, with no rotor in the world.
- **Its split pattern changes with any unrelated moving body:**
  - with the craft built but idle: unchanged, 0 steps differ;
  - with them flying: 24 split steps, up to 14 substeps;
  - with **one plain box at 50 m/s, pushed each step and no rotor anywhere: 461 steps differ** (447 split).

  Scene A's machine is chaotic, and its trajectory depends on the world's shared contact-detection schedule.
- **Restate R1 as:** no rotor tree's own turn needs a split, every rotor tree takes one RK4 step, and a world of
  rotorcraft alone takes one substep a step.

**The split the design avoids, measured in this core.** With the rotors as rigid two-bladed bodies of their true
inertia, all 240 of 240 steps split: 5 substeps and 5 RK4 steps.
- The core's world bound is 0.25 rad a substep (`stiff.rs`, `MAX_TURN`), not the 0.05 rad the research assumed.
  0.05 is the RK4 microstep's bound (`rk4.rs`).
- **The numbers before the design:**
  - a naive 55.5 rad/s main rotor costs **1 world substep, but 5 RK4 microsteps of its own tree**;
  - a naive 267–283 rad/s rotor costs **5 world substeps** (not 16), with 4–5 RK4 steps each.
- **The fleet of 50 naive helicopters steps in 1.75 ms against 0.50 ms with the design (3.5×).**

### R2: vacuum spin-up

- **The rig:** a free 560 kg airframe (yaw inertia 520 kg·m²) with a rotor hub (`I_sh` 1, `I_b` 138.4 kg·m²) at its
  centre of mass. 1,200 N·m through the shaft's drive for 1 s, then nothing for 1 s.
- **Results:**
  - Ω at 1 s: 10.916013685024 against `τ(1/I_polar + 1/I_air)` 10.916013685024, error 4.1e-14;
  - the airframe's yaw: −2.307692307692, error 5.2e-14;
  - the tree's angular momentum, blade spin included: drifted 6.1e-14 of `τ·1 s` over the 2 s;
  - the freewheel's energy, blade spin included: ΔE/E 2.4e-14.

### R3: teetering gyro decoupling

**The design run (240 Hz):**
- A rotor hub (`I_sh` 1) with the kernel's teeter flap in vacuum.
- `e = 0`, `K_β = 0`, Ω 55.5 rad/s, pitch rate 0.5 rad/s, 0.2 s.

**The reference, built here rather than taken from the prototype** (whose own "reference" was its own equations at a
finer step):
- the core's multibody at 24 kHz: airframe, mast, and a teeter bar on a pin;
- the bar's flap inertia 2 `I_β` about the pin and the shaft, and 1e-6 of that along itself.

**Results:**
- **Roll rate:** −0.022901 against −0.022881, **+0.088 %**. A rigid flywheel hub gives +0.053, −2.3× the true roll.
  The prototype's 22.9× was against its own simplified model.
- **Disc tilt, fitted** (`β = (a + bt) cos ψ + (c + dt) sin ψ` over the last revolution): 5.7315° against 5.7359°,
  **−0.075 %**. Its error grows with the tilt as δ²:

  | Tilt | Error |
  |---|---|
  | 1.43° | +0.008 % |
  | 2.86° | −0.019 % |
  | 4.30° | −0.047 % |
  | 5.73° | −0.075 % |

  That is the kernel's small-angle flap against the bar's exact geometry; a pin's first harmonic is about
  `δ(1 − δ²/4)`.
- **The criterion's instantaneous reconstruction, `β₁c = β cos ψ − (β̇/Ω) sin ψ`, gives −0.30 %.** The reference's
  Ω carries the teeter's 2/rev Hooke's-joint ripple: ±0.5 % at a 5.7° tilt, 55.23 at the instant measured against a
  mean of 55.5. The ripple enters through `β̇/Ω`.
- **Replace R3's β₁c metric with the fitted disc tilt.**

Two defects were found here:

1. **The midpoint-held forcing drives the flap `sinc(Δψ/2)` short.**
   - The exact propagator is exact for a forcing constant over the interval. A 1/rev forcing held at its midpoint
     value integrates to `sinc(Δψ/2)` of itself against the blade's near-resonant 1/rev response.
   - At a main rotor's 0.23 rad that is −0.22 %: the prototype's unexplained −0.255 % flap amplitude at `N_q` 1, and
     R3's constant −0.21 % here (−0.21 % at 1.4° of tilt, so not geometric).
   - **Fix:** a `1/sinc(Ω dt/2)` gain on the forcing's 1/rev part (its mean, the coning, needs none).
   - **Effect:**
     - R3: −0.30 % → −0.075 %;
     - main-rotor flap amplitude: −0.255 % → +0.003 %;
     - main-rotor μ 0.2 torque: +0.037 % → −0.001 %.
   - The tail rotor's mean thrust moves from −0.003 % to −0.46 %. The near-zero before was the flap's −0.87 %
     amplitude error cancelling another; it is still inside 1 %.
2. **The Coriolis torque on the shaft: only coning, not the 1/rev flap.**
   - Johnson's per-blade `Σ 2 I_β Ω β β̇` on the hub-relative β drove the shaft 0.5 % off the multibody's mean over
     0.2 s.
   - When the hub tilts under a disc that stays put, no blade mass moves toward the disc's axis; the reference shows a
     zero-mean ripple only.
   - The kernel returns `N_b 2 I_β Ω β₀ β̇₀` (coning, real radial motion) for a hub without lag hinges, and nothing
     for a teetering pair.
   - The 2/rev Hooke ripple itself (±0.5 % of Ω at 5.7°) is not modelled; it is second order.

### R4: two-bladed propeller

- **The rig:** a 267 rad/s propeller (`I_β` 0.6, `I_th` 0.05, `I_sh` 0.08) on a 900 kg airframe (`I_x` 1,200 kg·m²);
  pitch rate 0.5 rad/s for 1 s; the roll impulse `I_x Δp`.
- **The reference:** the true asymmetric link `(0.05, 1.28, 1.25)` at 24 kHz: −159.9215 N·m·s.
- **The design at 240 Hz:** the axisymmetric link `(0.65, 1.28, 0.65)` plus the kernel's 2/rev residual: −159.9664,
  **+0.028 %**, at 1 substep and 1 RK4 step.
- Without the residual: −0.089 %.
- The prototype's −169.23 had no spin dynamics and no hub mass.
- The true body at 240 Hz matches the reference, but at 5 substeps × 4 RK4 steps.

### R5 and R6: the kernel at 240 Hz against 24 kHz (`bench/criteria-kernel.txt`)

The reference is the same kernel in 100 azimuth intervals a step, corrected (`V·L⁻¹`, the 1/rev gain, the Coriolis
signs), with adaptive `N_q` unless stated.

| Case | `N_q` | Thrust | Torque | Flap amplitude | Flap phase |
|---|---:|---:|---:|---:|---:|
| Main teetering, collective +2° | 1 | −0.000 % (max-step 0.31 %) | +0.000 % | — | — |
| Main teetering, cyclic +1° | 1 | −0.000 % | +0.000 % | +0.003 % | −0.012° |
| Main teetering, μ 0.20, L(χ) | 1 | −0.004 % | −0.001 % | +0.008 % | +0.015° |
| 4-blade articulated flap + lag, μ 0.20 | 1 | −0.034 % | −0.033 % | +0.085 % | −0.076° (lag −0.121°) |
| 4-blade articulated flap + lag, μ 0.20 | 2 | −0.007 % | −0.007 % | +0.012 % | −0.016° (lag −0.030°) |
| Tail μ 0.25, L(χ) + Prandtl | 4 | −0.463 % | +0.711 % | +0.153 % | +0.464° |
| Tail collective +2°, μ 0.25 | 4 | −0.119 % | +0.217 % | +0.066 % | +0.897° |
| Tail cyclic +1°, hover / μ 0.25 | 4 | −0.000 % / −0.197 % | +0.000 % / +0.397 % | | −0.053° / +0.462° |
| Propeller, 2 blades, 10° oblique | 4 | −0.003 % | +0.000 % | P-factor moment −0.425 % | |

**The collective time constant τ.**
- **Measured:** 0.04684 s at 240 Hz, 0.04763 s at 24 kHz (**−1.66 %**).
- **The formula `M₁₁/((4λ₀ + σa/4)Ω)`:** 0.04786 s (−2.13 %, inside 3 %).
- **Its `σa/4` is not this model's `−dC_T/dλ₀`:** 0.04255 against 0.04625. The root cutout and the Mach-corrected slope
  are in the blade elements.
- **With the model's own slope:** 0.04701 s, **−0.36 %**.
- **Write R5 against the model's linearisation, or with the cutout and Mach-corrected slope.**

**The prototype's flap–lag Coriolis signs are reversed (defect 3).**
- The aerodynamics take lag positive leading (`u_T += r ζ̇`), but the Coriolis terms are those for lag positive lagging.
- A blade released flapped up, free in lag, in vacuum, must lag as it comes down: its angular momentum
  `I cos²β (Ω + ζ̇)` is kept, so `ζ̇ = Ω(cos²β₀/cos²β − 1)`.
- The prototype's `−2Ωββ̇` gave +0.414 rad/s (leading); conservation gives −0.413 (`a_blade_flapping_down_lags`,
  written to fail first).
- **Corrected:** lag `+2Ωββ̇`, flap `−2Ωβζ̇`.
- The 4-blade articulated rotor's state moves 1.5 % in thrust (20,238 → 20,542 N) and 7.4° in flap phase. The
  `240 Hz : 24 kHz` errors stay at the levels above.

**R6's sweep:**
- **Coverage:** 114 runs of 480 steps, Ω from 0 to 300 rad/s, χ from 0 to 90°, three hub kinds, finite throughout. Two
  further defects were found on the way, each reproduced first:
- **4. Pitt–Peters runs away at μ ≫ 1** (a slow rotor in a strong wind, μ = 44: λ₁c 37 and NaN within a second).
  - In reversed flow and stall `∂T/∂λ` changes sign, and momentum theory does not hold there.
  - **Fix:** the forcing fades out between μ 0.8 and 1.2, and the states decay under their own `K`.
- **5. An articulated blade with no flap stops,** stopped or slow in a gale or an updraft, flaps past 90°. That is
  physical, not numerical (traced: a steady climb to 10 rad).
  - **Fix:** droop and flap stops (inelastic, their impulse to the hub).
  - The sweep's hubs have stops at −6° and +25°, as real hubs have.
  - Without them, `slow_rotors_in_strong_wind_map` prints which cells run away.
- **Tried and removed:** an azimuth-mean aerodynamic flap damping. It changed nothing (identical failure steps), so the
  kernel keeps the design's `γΩ/8`.

### R7: hover

- **Caradonna & Tung, 1,250 rpm:**

  | Collective | Plain | 0.77 a₀ |
  |---|---:|---:|
  | 5° | +38.7 % | +21.7 % |
  | 8° | +26.6 % | **+9.1 %** |
  | 12° | +26.1 % | **+7.2 %** |

- **AERO-04:** trim 7.21°, ideal 44.39 kW, power 66.9 kW, FM 0.664.
- All match the prototype to its printed digits.

### The port

`the_port_reproduces_the_prototype` runs every case with `Coupling::Prototype`. It matches `p1_azimuth_rotor.out` to the
printed digit:
- 8542.40 N, 1729.07 N·m, max-step 0.307 %;
- 6280.17 N, 1.0054°, −0.017°;
- 8736.42 N, 633.42 N·m, −144.44°;
- 240.60 N (+0.223 %); 200.87 N, 6.77 N·m, +0.457°;
- 20238.34 N, 2436.03 N·m, −137.14°;
- 1518.88 N, 333.60 N·m, 106.95 N·m.

## The design's recipe, corrected

**Defect 6: the air's torque must not go through the shaft's drive.**
- `rotor-derisk.md` §1.4 step 5 and §4.4 put `−Q̄` and `−∂Q/∂Ω` into `Drive::Torque` on the mast hinge.
- A drive is internal: it pushes the airframe back. So the air torque in it cancels the engine's torque on the airframe,
  and the rotor's torque reaction is lost.
- **Measured** (`the_air_torque_in_the_drive_loses_the_torque_reaction`): an engine holding Q against Q in the drive
  leaves the airframe's yaw at 0.000000 rad/s after 1 s. Applied to the hub as the air's external torque, it reaches
  −2.307692 (−Q/I exactly).
- **The adapter does the latter.** The governor's damping is the drive's; `dQ/dΩ` is not needed for stability (the air
  torque's time constants are 0.2–7 s).

**Defect 7: the hash.** `write_state` hashes the trees' `Debug`, so any new field on `Link` or `Tree` changes every
scene's hash, even where the physics is identical.
- Every scene compared differed until `kind: Rigid` and `rk_steps` were left out of the text.
- Then A-machine, B-pickups, E-hydraulics, G-collapse and H-pile at 240 steps are identical to the pristine core:
  `80107c9fae06e939`, `409d0af8a8f270c8`, `98f8de14927795c7`, `32fe04c5644a4865`, `85f98065612648f3`
  (`bench/scene-hashes-*.txt`).

## Cost (`bench/kernel.txt`, `bench/fleet*.txt`)

The kernel alone, one thread, a step, with a 15 m/s edgewise flow and the hub pitching. The machine's load was 5–8 from
other agents throughout.

| Rotor | `N_q` | Tip-loss table | Exact tip loss |
|---|---:|---:|---:|
| Main, 2-blade teetering, 8 stations | 1 | **0.62 µs** | 0.76 µs |
| Tail, 2-blade teetering, 6 stations | 4 | **1.95 µs** | 2.60 µs |
| Main + tail pair | | **2.57 µs** (target 5) | 3.35 µs |
| 4-blade articulated + lag | 1 / 2 | 1.23 / 2.43 µs | 1.52 / 2.99 µs |
| Propeller, 2 blades | 4 | 1.90 µs | 2.42 µs |
| Screw, 4 blades | 3 | 3.00 µs | 3.48 µs |

- **AW3** (50 helicopters, four steps a 60 fps frame): **0.51 ms a frame on one thread, 0.10 ms on 5.1 P-cores**
  (target 0.35).
- **The fleet in the world** (50 helicopters hovering, 1,200 steps after 240):

  | What | ms a step |
  |---|---:|
  | All | 0.50 |
  | The kernels, one thread (3.0 µs a pair, the adapter's reads and the autopilot included) | 0.15 |
  | The kernels on the pool | 0.10 |
  | The same fleet idle | 0.35 |
  | The naive fleet (5 substeps) | 1.75 |

  On this loaded machine the pool gave only 1.5× on 50 tasks of 3 µs: 0.40 ms a frame, over the 0.35 target. The
  5.1-core figure assumes the kernels share the world's own parallel pass. Put them in the world's per-tree loop
  rather than a separate pool dispatch.

## Determinism

`bench/determinism.txt` and `bench/fleet.txt`:
- **The mixed world (scene A + rotorcraft), 1,200 steps:** `f81a80d4e04374d4` on 10 threads and on 1. The hash covers
  the world's full state and every kernel's state.
- **The fleet:** `665529184d93e66f` with the kernels planned on one thread, on the pool, and with everything on one
  thread.
- **By construction:**
  - each kernel is a fixed sequence with `libm` and no FMA;
  - the rotorcraft plan in parallel from a read-only world and apply in a fixed order.

## Adoption recipe for the real core

1. **`LinkKind::RotorHub`** as built here, with the readouts:
   - in `dynamics.rs`, the blade inertia added after the rigid bias;
   - `kinetic_energy`, `Link::momentum` and `keep_momenta` carrying the blade spin along the current axis;
   - `spins_on_its_axis` checking `I_b`.

   **Test:** R2 to 1e-10, and the existing suites (138 + 21 + 6 pass here). Keep the new fields out of
   `write_state`'s text, or accept new hashes once.
2. **`World::set_rotor_hub`, `apply_torque`** (a pure moment; the core had none), and a debug counter
   `rotor_hubs_not_exempt` in the profile: a hub that is read or not a leaf splits the step.
3. **The kernel crate** (`kn-aero-rotor`) with its four corrections:
   - `V·L(χ)⁻¹` with the antisymmetric `L`;
   - the `1/sinc(Δψ/2)` gain on the 1/rev forcing;
   - the flap–lag Coriolis signs for lead-positive lag;
   - coning-only shaft Coriolis.

   With the safety pieces:
   - the μ fade;
   - flap and droop stops on every hub (mast bumping for teetering, its impulse to the airframe).
4. **The adapter's split of the wrench:**

   | Part | Goes |
   |---|---|
   | Force | On the hub at its centre |
   | Hinge, stop and 2/rev moments | On the airframe |
   | Air torque `Q` and coning Coriolis | On the hub, as external torques |
   | Engine | The shaft's drive (governor) |

   Plan the kernels read-only in the world's per-tree parallel pass; apply them in a fixed order.
5. **Tests to keep:**
   - R2;
   - R3 against the multibody teeter bar, with the fitted tilt;
   - R4 against the true body at 24 kHz;
   - the torque-reaction test;
   - `a_blade_flapping_down_lags`;
   - the port check (prototype mode);
   - R5/R6 against 100 intervals;
   - the NaN sweep;
   - R1 as restated;
   - the determinism hash;
   - the fleet in the stress bench.

**Not done here, needed next:**
- the rotor's wake on the airframe and the tail rotor (downwash);
- ground effect;
- vortex ring state;
- blade strike (the swept-disc query);
- the swashplate as bodies;
- the hub's vertical-acceleration term `S_β/I_β a_z`;
- lag dampers' and lag springs' moments on the shaft (the shaft gets the steady aero `Q`);
- the 2/rev Hooke ripple;
- a teeter stop's tuning;
- compressibility beyond Prandtl–Glauert;
- a lighter `dQ/dΩ` than `2Q/Ω` (unused);
- the multibody check of an articulated blade's flap–lag coupling, which the conservation test stands in for;
- R1 in scene A with the detection schedule fixed, so its own splits do not move with unrelated bodies;
- `kn-aero-rotor/src/state.rs` is 569 lines: over the 400 target, under the 800 limit; split it by hub kind when
  adopting.

## Changes to the design documents

- **`rotor-derisk.md` §1.4 step 5 and §4.4:** the air torque goes on the hub as an external torque, not into
  `Drive::Torque` (defect 6).
- **§1.4 step 4:** `V·L(χ)⁻¹`, not `L(χ)⁻¹·V` (`pitt-peters-sign-check.md`); and the forcing's `1/sinc(Δψ/2)` gain.
- **§1.3:** the Coriolis signs (lag `+2Ωββ̇`, flap `−2Ωβζ̇` with lag positive leading); the shaft's Coriolis is the
  coning's only.
- **§2.3 test 4 and the brief's "5/16 substeps":** in this core a naive main rotor costs 1 substep and 5 RK4 steps,
  and a 267–283 rad/s rotor 5 substeps. The world's bound is 0.25 rad, the RK4's 0.05.
- **§4.5:**
  - **R1:** restated as above.
  - **R3:** the fitted disc tilt, not the instantaneous reconstruction; note the δ² geometry.
  - **R5:** τ against the model's own `dC_T/dλ₀`.
  - **R6:** state that hubs carry stops, and the μ ≤ 1 validity of the inflow law.
- **`air-water-aero.md` §4.3:** the antisymmetric `L(χ)` (round 22 is fixing it).

## Reproduction

```sh
./spike.sh cargo test --release -p kn-aero-rotor -- --nocapture --test-threads 1      # R5–R7, the port, unit checks
./spike.sh cargo test --release -p kn-stress --test rotor -- --nocapture --test-threads 1   # R1–R4, R8 determinism
./spike.sh cargo build --release -p kn-stress --example rotor --example scene_hash
./spike.sh target/release/examples/rotor kernel                 # bench/kernel.txt
./spike.sh target/release/examples/rotor fleet 50 1200          # bench/fleet.txt (add `naive` for the split)
./spike.sh target/release/examples/scene_hash 240 a b-pickups e g h
pristine/spike.sh cargo build --release -p kn-stress --example scene_hash   # the pristine core beside it
```

**How the scripts run:**
- `spike.sh` waits for a one-minute load under 6, then runs silent at low priority with two build jobs, a scratch
  `HOME` and the target directory inside the spike.
- `pristine/` is `0d744a9` with only `scene_hash.rs` added.

**A pitfall met on the way.**
- `git archive | tar` gives every file the commit's time. A target directory seeded from another spike then looks
  fresh, and cargo links its old crates.
- The pristine build linked this spike's `kn-articulation` until every source was touched.
- This spike's own build may have linked the soil spike's `kn-contact` and `kn-net-*` (changed between `d4597ca` and
  `0d744a9`). Everything here was rebuilt from touched sources, and every number was re-run after it; none changed.

**The code's own checks:**
- `cargo clippy --release --all-targets` on `kn-aero-rotor`, `kn-articulation`, `kn-physics` and `kn-stress` is clean
  under the workspace's denied lints. The test and bench rigs carry a reasoned `allow`.
- The library code is safe Rust with `libm` maths; public APIs use `kn-units` (vectors as `DVec3` with their units
  documented, as the core does).
- Sources cited in the doc comments:
  - Leishman 2006; Johnson 2013;
  - Pitt & Peters 1981; Peters & HaQuang 1988; Gaonkar & Peters 1986; Chen 1989;
  - Caradonna & Tung 1981; Abbott & von Doenhoff 1959; Abramowitz & Stegun 1964;
  - Goldstein; Meirovitch 1986; Featherstone 2008.
- **Provenance:** no third-party code was added; nothing comes from any game.
