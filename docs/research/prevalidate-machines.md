# Pre-validation: machines (engines, electric machines, drivetrain, storage; Phase 1e)

Research only, 2026-12-12. No product code, no builds. The prototypes are in `prevalidate-machines/`: Python 3.9 at
`/usr/bin/python3`, each runs in under 15 s, and each one's output is saved beside it as `*.out`.

**Every number here is an estimate.** The estimates come from three sources:
- operation counts priced by stated assumptions;
- the core's measured per-link, per-row, per-port and per-element costs;
- small Python models stepped the way the core steps them.

None was measured in the real core. Treat each as a hypothesis until the stress bench measures it. Correlations and
limits marked **(from memory)** must be checked against their sources before anyone builds on them.

Designs reviewed (in `kinetic-rebuild/docs/`):
- `design/machines.md`, `machines-engines.md`, `machines-drivetrain.md`, `machines-electric.md` and
  `machines-storage.md`;
- `design/consistency.md`, `lod.md` and `lod-systems.md`;
- `PLAN.md` §17, §17.6a, §21.2a and §25, `fidelity.md`, and `decisions.md` §2–§4 and §12–§25.

Other inputs:
- the core, read only:
  - `kn-articulation/src/rk4.rs` and `tree.rs`;
  - `kn-physics/src/world/step.rs` and `api.rs`;
  - `kn-constraint`;
- `spikes/reduced/RESULTS.md`, `kernels-and-fleets.md`, `SYNTHESIS.md`, and the two earlier pre-validations.

---

## Verdict

**Mostly the right model family, but the costs are 25–200× too optimistic, and the engine falls short of the fidelity
contract.** Taking the parts in turn:
- **What works:**
  - Clutches, gears and differentials as solver rows, with machines as implicitly damped ports, are the right
    structure and work at 240 Hz.
  - Battery ECMs with exact ZOH steps work too.
- **Engine:** the hybrid mean-value engine (MVEM) plus crank-angle kernel is close, but the contract signed on
  2026-12-11 asks for a "per-cylinder cycle model at crank angle". The kernel fakes each cylinder with a
  pre-normalised waveform, so it does not meet that.
- **Cost:** the machines budgets repeat the trap the earlier reports found. They count the model's arithmetic and
  leave out everything else a machine brings:
  - its shaft links and driveline rows in the multibody;
  - its ports;
  - its fuel, coolant, oil, heat and gas networks.

  An engine and its driveline is about **35–100 µs a step for a pickup and 110–320 µs for a crane**, against the
  design's 1.6 µs. So 100 pickups plus 20 machines at full detail need **3.6–10 ms of wall time a frame for the
  machines' share alone**, against a 0.6 ms row. With the LOD tiers (2 machines and 10 pickups at full detail) it
  is 0.6–1.6 ms. So the fleet budgets depend on LOD, as `kernels-and-fleets.md` already found for the physics.

**The stability questions all come out well at 240 Hz, with four exceptions.** All checked against 24 kHz references:
- **Genset under a step load:** a 250 kVA set's frequency dip agrees within 0.1 percentage points, and its recovery
  within 0.02 s.
- **Clutch lock-up:** exact (DT-01 to 5 digits, zero chatter). Explicit friction instead chatters at 7.2 rad/s.
- **Cold start:** cranking speed within 1.5 %, battery minimum within 0.1 V, time to start within 4 %.
- **Synchronous swing:** frequency within 1 %.
- **Induction-motor run-up:** within 1 %.

The four exceptions:
1. **A stiff stub shaft as an explicit spring explodes** (`ω_n h` = 4.7). It must be a soft row or rigid, as the
   design says.
2. **Clutch judder from falling friction does not emerge at 240 Hz.** It reaches 0.5 % of the reference's amplitude
   with the design's constants, and 19 % with the cap taken at the end-of-step slip. The design claims it emerges
   "naturally".
3. **A torque converter's cross terms cannot be carried by per-joint drives.** The torques then fail to balance by
   22 N·m. It needs a coupled damper row.
4. **A spinning shaft joined by a loop joint, contact or rope** (a prop shaft on two U-joints as bodies) splits the
   whole world's step up to 16 times. Every driveline shaft must be a leaf hinge, coupled only by ratio rows.

**Top corrections:**
- engine: an **event-resolved per-cylinder cycle model** (cost about the same as MVEM; it meets the contract);
- budgets: re-cost every scene with networks, links and rows;
- clutch friction: one static friction curve, not two;
- coupled rows for converters;
- prop shafts as Hooke ratio rows;
- MECH-06: a realistic inertia, and the ISO load-acceptance guide;
- ignition delay: the Hardenberg–Hase cold limit;
- ENG-05: the stall's real rock-back;
- engine mounts: a missing bushing joint.

---

## 1. Cost

### 1.1 Method

- **Operation counts**, priced for scalar Rust f64 using `libm` on an M4 performance core, low–high:

  | Operation | ns |
  |---|---|
  | add, multiply or compare | 0.25–0.5 |
  | divide or square root | 1–2.5 |
  | `exp` | 8–20 |
  | `pow` | 25–60 |
  | `sin` or `cos` | 12–30 |

  These are the same prices as `prevalidate-tyres-tracks.md`.
- **Measured anchors in the core:**

  | What | Measured | Source |
  |---|---|---|
  | Free motion, per link per substep | 0.78 µs (Spike R) to 1.7 µs (today's core) | S1: 0.28 ms for 360 links; scene A: 0.19 ms for 112 links |
  | A joint block of `n` rows | 0.38 ms a call at 154 rows, scaled as `n³`; plus 0.3–1.7 µs a row to build | decisions §22; S2 |
  | A port line | 0.33 µs | decisions §20: 46 lines in 16 µs |
  | A network element, per step, CPU, Newton passes included | 0.18–0.40 µs | scene C: 20,000 elements in 0.435 ms wall at CPU 8.3; scene E: 1,700 elements in 0.296 ms wall at CPU 2.3 |
  | Effective capacity | about 5.1 P-core ms of work per ms of wall time | `kernels-and-fleets.md` §2.1 |

  The wall figures below are therefore optimistic lower bounds.
- **What an item brings.** Each item counts everything it adds:
  - its engine model;
  - its shaft DOFs and driveline rows;
  - the extra dense work of the block its rows merge into;
  - its ports;
  - its engine-side network elements (fuel, gas path, coolant, oil and heat);
  - its machine crates' own logic.

  `engine_cost.py` holds the counts.

### 1.2 The engine model alone

The engine model alone, in µs of one P core a 240 Hz step:

| Engine | MVEM | Crank kernel (4 points) | Event-resolved cycle | 1° crank-angle cycle |
|---|---|---|---|---|
| Pickup 4-cyl diesel, 2,000 rpm | 0.6–1.5 | 0.5–1.2 | 1.1–2.7 | 8–19 |
| Crane or excavator I6, 1,800 rpm | 0.6–1.5 | 0.8–1.9 | 1.5–3.6 | 11–26 |
| 1,250 kVA V12, 1,500 rpm | 0.6–1.5 | 1.6–3.7 | 2.6–6.1 | 18–42 |
| Petrol V8, 6,000 rpm | 0.6–1.5 | 1.1–2.5 | 6.9–16 | 48–113 |

What each column is:
- **Event-resolved cycle:** a single-zone cylinder integrated at 40 tabulated angles, once per cylinder event.
- **1° crank-angle cycle:** the same model at every degree of the closed part of each cylinder's cycle.

For 20 machines plus 100 pickups at full detail, a frame:

| Engine model | CPU | Wall |
|---|---|---|
| MVEM + kernel | 0.6–1.4 ms | 0.11–0.26 ms |
| **+ event cycle** | 1.2–2.7 ms | **0.23–0.53 ms** |
| 1° crank-angle cycle | 4.7–11 ms | 0.9–2.1 ms |

So a crank-angle-resolved engine at 1° costs about **8× an MVEM**, and an event-resolved cycle about **2×**. The design's
1.2 µs for the MVEM is plausible for the arithmetic alone. The Python cross-check of the per-point and MVEM kernels
gives a ratio of 19 against the op counts' 6. That gap is Python's per-flop overhead, so it confirms only that the
cylinder point is the cheaper unit.

### 1.3 Everything an item brings

In µs of CPU a 240 Hz step, one substep, low–high:

| Item | Engine | Shaft DOFs | Driveline rows and block | Ports | Engine networks, all at 240 Hz | Machine crates | **Total** | **Total, slow networks at 60 Hz** |
|---|---|---|---|---|---|---|---|---|
| Pickup (14 DOFs, 18 rows) | 2–5 | 11–24 | 13–53 | 2 | 12–28 (69 elements) | 1–3 | **41–115** | **35–101** |
| 5-axle crane (30 DOFs, 36 rows) | 3–7 | 23–51 | 70–240 | 4 | 16–34 | 1–3 | **117–339** | **109–321** |
| Crawler excavator (10 DOFs) | 3–7 | 8–17 | 7–29 | 3 | 15–32 | 1–3 | **36–91** | **28–74** |
| 250 kVA genset (3 DOFs) | 3–6 | 2–5 | 1–3 | 1 | 12–27 | 1–3 | **20–46** | **14–32** |

Against the design's **1.6 µs for an engine and its driveline** (`machines.md` §5.2: 1.2 + 0.4), the true figure is
**25–200× higher**. The engine model is under 10 % of an item's cost. The rest is:
- **Engine networks:** fuel, gas path, coolant, oil and heat, about 70 elements;
- **Shaft links:** the 0.78–1.7 µs a link;
- **Driveline rows.** A driveline's coupling rows join every suspension corner it reaches into one exact block (decisions
  §22: "a closed loop's rows join whatever branches it spans"). So the rows also enlarge the corners' dense
  factorisation, which is why the crane's row cost is wide.

### 1.4 Scenes, a 60 fps frame

Wall time is CPU over 5.1 effective cores, an optimistic bound.

| Scene | CPU | Wall |
|---|---|---|
| 20 machines at full detail (7 cranes, 7 excavators, 6 gensets) | 4.2–12 ms | **0.8–2.3 ms** |
| 100 pickups at full detail | 14–40 ms | **2.8–7.9 ms** |
| Both | 18–52 ms | **3.6–10.2 ms** |
| With LOD (below) | 2.9–8.2 ms | **0.6–1.6 ms** |

The LOD scenario puts:
- **full detail:** 2 machines and 10 pickups;
- **LOD1:** 6 machines and 30 pickups, at 60 Hz, with pure MVEM and idle shafts locked;
- **LOD2:** 12 machines and 60 pickups, with a compiled map and a lumped driveline.

**Where these costs land in the shared frame** (`consistency.md` §3.1):
- the machines row is 0.60 ms average;
- shaft DOFs and rows land in the physics row (2.30 ms);
- engine networks land in the networks row (0.80 ms).

Even the LOD scenario's 0.6–1.6 ms is the whole machines row or more. That fits only because B pickups is a stress
scene, not the G1 frame. In the G1 frame, at most about 4 full-detail machines or 12 full-detail pickups can be near
the player, plus LOD1/2 for the rest.

### 1.5 The design's own monster scenes against these figures

- **M1, 1,000 engines on stands** (budget 1.2 ms machines, 5.5 ms total). At 30–60 µs a full-detail engine and stand,
  the scene needs 120–240 ms of CPU a frame, or **24–47 ms wall: 20–40× over.** At full detail the scene cannot pass.
  Either redefine M1 as 1,000 engines at LOD1 (pure MVEM, networks on the slow clock: about 3–6 µs, so 2.4–4.7 ms
  wall), or as about 50 at full detail.
- **M2, 10,000 motors** (budget 1.8 ms machines, 7.5 total). Each motor has:
  - a shaft hinge, 0.8–1.7 µs;
  - a port, 0.33 µs;
  - an AC element, 0.2–0.4 µs;
  - its machine equations, about 0.3 µs.

  That is about 2–3 µs a step, or 80–120 ms of CPU a frame: **16–24 ms wall, about 10× over.** Shafts on fixed stands
  that nothing touches should be lone single-hinge bodies in the packed solver. Test that before keeping M2's size.
- **M3, 20 paralleled 1,250 kVA sets** (budget 0.4 ms): 20–46 µs a set, so **0.3–0.7 ms wall. Borderline; feasible.**
- **M4, 10 tractors and 10 heavy machines** (budget 0.8 ms): about **1.5–3 ms wall: 2–4× over** at full detail.
- **M5, 100 EV packs + cold-crank rigs + slosh**: cell arithmetic is cheap (9,600 cells at about 30 ns). The 100 packs'
  DC networks and BMS ports dominate. Probably within 2× of its budget. Not prototyped.

---

## 2. Fidelity

### 2.1 The engine against the contract

`fidelity.md` says engines are a "per-cylinder cycle model at crank angle" with "combustion with ignition delay; heat
loss scaling with bore; turbocharger map with surge; cold start; governor". `machines-engines.md` §1 chooses an MVEM
with a "pre-normalised" single-cylinder waveform scaled by the mean IMEP. That has three consequences:
- **Cylinders differ only through a health factor `w_k`.** Their trapped mass, compression temperature, ignition
  delay and IMEP are not computed per cylinder.
- **Cold start is decided by one mean `T_comp`.** In a real engine some cylinders fire before others, and the first
  firings decide the start (§3.3).
- **Knock is evaluated once a step from a mean state**, not per cylinder.

**Recommendation: an event-resolved per-cylinder cycle model.** At each cylinder's intake-valve close it integrates that
cylinder's closed cycle in one go, from its own trapped mass, temperature and residuals:
- compression with blow-by and Woschni wall heat;
- an ignition-delay integral;
- Wiebe heat release;
- expansion to exhaust-valve open.

It uses 40 tabulated angles, so no trigonometry. Its results are that cylinder's IMEP, exhaust enthalpy, peak
pressure and knock integral. They feed the MVEM's air path and drive the crank-angle torque kernel for the next 720°.

It meets the contract's wording. Its cost is 1–6 µs a step at work speeds, about the MVEM's (§1.2). It also gives
misfire, glow-plug and cold-cylinder behaviour from physics. The MVEM stays for the air path, turbo, EGR and
aftertreatment, which are properly mean-value. At LOD1, the event model falls back to the MVEM's mean cycle.

### 2.2 Gaps against §17.6a and real behaviour

- **The governor's speed signal.** The design feeds `ω` from the joint. A real governor reads a tone ring averaged over
  a firing interval or a revolution, and §17.6a requires sensors at their tone ring. With crank-angle ripple at 240 Hz,
  a governor reading the raw rate modulates fuel at the aliased firing frequency. Give the governor a tooth-period
  sensor averaged per firing event.
- **The injection delay.** Fuel injected before this step makes this step's torque. The design's
  `c_eng = max(0, −∂τ_net/∂ω)` "naturally includes … governor slope" (§6.2 item 3), which lets the engine answer
  within the step. That is a delay-free engine and is wrong physically.

  In the genset prototype the error was small (dip 24.96 % against 24.91 %), because `H` dominates. But it is the
  wrong rule, and it matters more for light engines with fast governors. **Only friction, pumping and
  speed-density slopes belong in `c`.** The fuel path carries its real delay as state: half a firing interval plus
  combustion plus actuator, with fractional interpolation. Rounding to whole steps cost under 0.1 percentage points.
- **ISO 8528-5 test design.** MECH-06 uses a 100 kVA set with `H` = 0.8 s. Real 100 kVA sets have `H` of about
  0.2–0.4 s: a 6 L engine, flywheel and rotor total 2–3 kg·m², while `H` = 0.8 needs 6.5 kg·m². The test would pass a
  governor a real set could not.

  The standard's guide values also cap the first load step by BMEP **(from memory)**: roughly 100 % below 8 bar, about
  35–45 % at 19 bar. A 19 bar set taking 100 % at once dipped **25 %** in the prototype. That is real behaviour (black
  smoke and a deep dip), and the game should show it, not hide it.
- **Ignition delay at cold start.** Hardenberg & Hase (Heywood eq. 10.37, **from memory**) has an apparent activation
  energy of `618,840/(CN + 25)`, about 8 kJ/mol. That makes it almost temperature-blind at 600–650 K. With it, the
  prototype starts at −20 °C without glow plugs, every cylinder firing.

  Wolfer's correlation (1938, **from memory**: `τ = 0.44 p^-1.19 exp(4650/T)` ms) gives about 39 kJ/mol. With the
  spray's evaporative cooling (about 40 K for 30 mg) it gives these results:
  - −20 °C without glow plugs: 43 of 47 cylinder events fire, but the engine does not start;
  - with glow plugs: it starts in 1.8 s;
  - −30 °C without glow plugs: no start.

  The correlation choice decides the start/no-start boundary, which is the feature players will notice. Fit the
  delay law to published cold-start data before 1e.4. Hardenberg & Hase was fitted on warm engines.
- **Oil viscosity numbers.** `machines-engines.md` §3.3 gives 1.8 Pa·s for 15W-40 at −20 °C. SAE J300's cranking
  limit for a 15W oil is about 7 Pa·s at −20 °C **(from memory)**, and 1.8 Pa·s is closer to a 5W oil. The cold-friction
  factor (`(μ/μ_ref)^0.3`) is then 6–7×, not 4.5×. Take the viscosities from ASTM D341 fits to real grades.
- **Clutch judder** is claimed to emerge "naturally" (`machines-drivetrain.md` §2.1). At 240 Hz it does not (§3.2).
- **Turbo surge** (Greitzer, `f_surge` 5–15 Hz) is resolvable at 240 Hz (16–48 steps a cycle). It needs the
  compressor plenum volume as a state. That fits the MVEM. No prototype.
- **Induction motors** are quasi-static Steinmetz. §17.6a asks for "electromechanical transients and inrush". The
  rotor-flux transient (the third-order model, Kundur §7.2) governs re-acceleration after a dip and a genset taking a
  motor block load. It costs one complex state a motor, stepped by exact ZOH. Use it above about 5 kW.
- **Engine mounts.** `M-MOUNT` is specified as "6-DOF compliant spring-damper joints
  (`kn_articulation::Compliance` with snubber limits)". `kn-articulation` has only Fixed, Hinge, Slider and Ball
  joints. A 6-DOF bushing joint is missing from `consistency.md` §2's hooks. Without it, a block on mounts is a loop
  of 3–4 soft mount rows (9–12 rows). Suspension bushes need the same hook.

---

## 3. Stability and determinism

Each result below is from a prototype stepped the core's way, against a fine reference:
- velocity-level rows on hinge rates, with bounded impulses and Catto soft rows for compliance;
- port drives with implicit diagonal `c ≥ 0`;
- semi-implicit positions.

### 3.1 Genset under a step load, against its governor (`genset_step.py`)

The set: 250 kVA, 1,500 rpm, 9 L six-cylinder turbodiesel.
- **Inertia:** `H` = 0.30 s.
- **Governor:** isochronous PID, poles placed at 6 rad/s.
- **Fuel:** a 10 ms injection delay; a smoke limiter at λ 1.25.
- **Turbo:** a power-balance model.
- **Generator:** one-axis, `T′d0` 1.5 s, with a PI AVR and V/Hz roll-off at 48 Hz.
- **Load:** a resistive bank.

ISO 8528-5 Table 4 limits are **from memory**.

| Step | 24 kHz dip | 240 Hz dip | 60 Hz dip | Recovery to ±0.75 % | Min λ | Class |
|---|---|---|---|---|---|---|
| 0 → 40 % | −4.00 % | −4.05 % | −4.21 % | 0.56 s | 1.54 | G3 |
| 0 → 60 % | −6.01 % | −6.08 % | −6.32 % | 0.80 s | 1.25 (smoke limit) | G3 |
| **0 → 100 %** | **−24.91 %** | **−24.99 %** | −25.22 % | 2.65 s | 1.25 | **none** |
| 40 → 100 % (second step) | −9.58 % | −9.66 % | −9.91 % | 1.48 s | 1.25 | G2 |
| 100 → 0 % rejection | +9.80 % | +9.93 % | +10.37 % | 0.90 s | — | G3 at 240 Hz; G2 at 60 Hz |

- **240 Hz matches the reference within 0.13 percentage points.** It is stable and smooth, with the implicit damping of
  friction and the generator port only.
- **At 60 Hz (LOD1) the dip is about 0.3 percentage points deeper,** and the rejection overshoot crosses the G3 line.
  Acceptance tests must therefore not sit on class boundaries, and an instrumented set must stay at 240 Hz (it is
  pinned by `INSTRUMENT_ATTACHED`).
- **The behaviour is right:**
  - the smoke limiter holds λ at 1.25 while the turbo spools, which is the §21.2a black-smoke puff;
  - the V/Hz roll-off sheds load during the dip;
  - a one-step 100 % load on a 19 bar set fails every class on its dip, as real sets do;
  - two steps pass G2.

### 3.2 A clutch engaging without chatter (`clutch_engage.py`)

- **DT-01** (0.25 kg·m² at 1,000 rpm onto 0.50 kg·m² through 300 N·m):

  | Method | Final speed | Slip energy | Lock-up | After lock-up |
  |---|---|---|---|---|
  | Bounded row, 240 Hz | 34.90659 rad/s (exact) | 913.852 J (exact) | 58.3 ms (exact 58.2) | `|Δω|` = 0 exactly |
  | Explicit sign friction, 240 Hz | — | — | never | **chatters at 7.2 rad/s**, 106 sign flips in 0.5 s |

  The bounded row is the right method.
- **A pickup launch**, with the pedal released over 1 s, first gear, compliant half-shafts and 0.01 rad of lash:
  - lock-up at 0.796 s (reference 0.798 s), with **zero stick/slip flips** and `|slip|` 5e-13 after lock-up;
  - after a tip-in, the shuffle is 1.88 Hz (reference 1.85 Hz) and the lash takes up without a solver fault;
  - the undamped two-inertia closed form, 2.73 Hz, ignores the engine drive in the loop. Use it as a range, not a
    tolerance.
- **Stiff couplings:**

  | Coupling | `ω_n h` | Explicit spring | Soft row |
  |---|---|---|---|
  | Clutch torsion damper, 1,500 N·m/rad | 1.16 | stable | stable, within 4 % of reference |
  | **Input stub shaft, 25,000 N·m/rad** | 4.7 | **diverges** | stable, within 5 % of reference |

  `machines-drivetrain.md` §5.1 is right to fold such stub shafts into rigid rows.
- **Falling friction (Stribeck) and judder.** The case is a clutch creeping at 1.5 rad/s of slip up a grade into a
  4 kN·m/rad half-shaft:
  - the reference reaches a **158 mrad stick-slip limit cycle at 5.0 Hz**, which is physical;
  - at 240 Hz with the design's constants: 0.8 mrad, no cycle;
  - at 240 Hz with one friction curve (the stuck clutch holding `μ(0)` of the same Stribeck curve): 3.5 mrad;
  - with the cap from the end-of-step slip inside the row solve: 30 mrad at the right 5.0 Hz;
  - at 2.4 kHz with that cap: 154 mrad.

  The cause: breakaway on a light disc is a fold faster than the step. Its runaway time `J/(F r |dμ/dω|)` is about
  1.4 ms, against a 4.2 ms step, like the counterbalance-valve fold of decisions §25.

  Two findings follow:
  1. **The design has two "static" frictions:** the 1-bit memory's 1.08–1.15 `μ_k`, and the Stribeck curve's
     `μ_static` at zero slip. They disagree, and they must be one curve.
  2. **Judder needs either a local subcycle of the clutch row** (its two hinge rates against the block's effective
     inertia, at about 10 substeps), or the claim dropped. Under-amplitude at the right frequency (cap at the
     end-of-step slip) is the honest default.
- **Engine stall.** A bounded static-friction row holds `ω = 0` cleanly at 240 Hz. The 24 kHz cold-start reference,
  though, shows the crank rocking back on compression after the starter releases, which a real stalling diesel does.
  ENG-05's "zero reverse kick" is therefore physically wrong. Require a rock-back of less than one compression
  interval and no sustained reverse rotation instead. The prototype's cylinder model is not trustworthy in reverse,
  so take no number from it.

### 3.3 Diesel cold start with starter and battery (`cold_start.py`)

The setup:
- **Engine:** 2.8 L four-cylinder DI diesel.
- **Cylinders:** single-zone in crank angle, with blow-by and Woschni wall heat.
- **Starter:** series-wound, 45:1 gearing, a unilateral overrunning row.
- **Battery:** 760 CCA, 2-RC with Arrhenius resistance, solved with the starter loop by Newton each step and handed to
  the shaft as a port drive.
- **Crank torque:** the angle-average over the step's predicted interval, with the cylinders advanced in 1° sub-steps.

| Case | Cranking (240 Hz / 24 kHz) | Min V | Inrush | Result (240 Hz / 24 kHz) |
|---|---|---|---|---|
| −20 °C, glow plugs, healthy battery | 143.8 / 145.3 rpm | 8.86 / 8.77 V | 883 A | start 1.60 / 1.56 s |
| −20 °C, half-charged aged battery | 104.7 / 106.3 rpm | 6.61 / 6.63 V | 665 A | no start, 0 of 9 events fire, both |
| +20 °C, no aids | 213.0 / 212.5 rpm | 11.31 / 11.25 V | 1,140 A | start 1.32 / 1.32 s |
| −20 °C, no glow plugs, Wolfer delay | 143.8 / 145.3 rpm | 8.86 / 8.77 V | 883 A | no start, both (43/47 and 41/46 events fire) |
| −20 °C, glow plugs, Wolfer delay | as above | as above | 883 A | start 1.84 / 1.77 s |

- **Stable and faithful.** Cranking speed is within 1.5 %, battery minimum within 0.1 V, start time within 4 %, and
  the count of firings within 2.
- **The compression gas spring** (about 5,000 N·m/rad at TDC) is explicit in angle. Its `ω_n h` is 0.2 with the
  starter engaged and 0.5 without, well inside the explicit limit of 2.
- **Battery against starter inrush.** The starter's `c h / J` is about 0.04 on its own armature, and the loop's
  `L/R` (about 2 ms) is under a step, so the exact ZOH stamp is required and sufficient. There is no
  numerical issue.
- **The real hazard is the solenoid.** Its hold-in sags with the battery. A per-step voltage threshold flips the
  solenoid at up to 120 Hz, which is numerical, not the real click. **The solenoid needs its plunger as a state** (a
  10–30 ms mechanical time constant) with pull-in and drop-out hysteresis.
- **Compression temperature at TDC,** −20 °C, from 100 to 200 rpm: 630–648 K at 1°. With 16 points over the stroke
  it is 619–634 K (13 K low); with 8 points, 614–627 K. The event model's quadrature must be **at least 24 points on
  compression, or graded toward TDC**, for 5 K.

### 3.4 Coupling torque between shafts and networks (`coupling_ports.py`)

- **Induction motor, DOL.** A 15 kW motor (`c h / J` = 0.16) runs up in 0.508 s against 0.502 s. A 0.37 kW motor
  (`c h / J` = 0.95) runs up in 6 steps, with one step of timing error. Final speeds are identical to 3 decimals. The
  clamp `c ≥ 0` on the pull-out side is harmless.
- **Synchronous generator: rotor-angle stiffness.** A joint drive carries torque and damping only (`kn-physics`
  `Drive`), and the design's "optional angular spring stiffness across one step" (`machines-electric.md` §4.1) does not
  exist. Explicit in angle, the swing frequency at `H` = 0.30 s matches the closed form within 1.3 % for `X` = 0.15–0.60
  (`ω_n h` 0.12–0.25). A 120° out-of-phase closure gives its first torque peak at `E V/X″` exactly.

  Explicit angle stiffness is stable for every realistic set, even a 10 kVA set with `H` = 0.1 s on a stiff bus
  (`ω_n h` ≈ 0.45). **Keep it explicit, and delete the stiffness wording.** Cross-machine synchronising torque
  (paralleled sets) is likewise explicit through the network solve.
- **Torque converter.** Near coupling, it is a viscous coupling of about 4 N·m·s/rad between a 0.8 kg·m² pump and a
  0.06 kg·m² turbine:

  | Method | Largest torque imbalance | Energy |
  |---|---|---|
  | Diagonal implicit, cross terms explicit (all per-joint drives allow) | 22 N·m at 240 Hz | 0.3 J lost from the books |
  | Symmetric damper row between the joints | exactly balanced | exact; matches 24 kHz to 3 decimals |

  The design says "symmetric positive-semidefinite damping terms via `Drive::Torque` / coupled damper row". **It must
  be the row.** The converter's Jacobian is not symmetric, so split it:
  - a symmetric damper row `c_pt (ω_p − ω_t)` (a `Compliant` row with zero stiffness);
  - diagonal drive damping for the remainder;
  - the stator reaction as an explicit torque to the housing.

  The same applies to viscous fan clutches, viscous LSDs and wet-clutch drag.
- **Stiff ports on light bodies** (#61) were the joint blocks, not the coupling (decisions §24). Nothing here
  reopens it.

### 3.5 The step split: the largest structural risk

Today's core cuts a tree's free motion into Runge-Kutta microsteps, and splits the **whole world's** substeps (up to 16×,
`MAX_SPLIT`), whenever any joint turns faster than 0.05 rad a step (12 rad/s).

The exemption (`Link::spins_on_its_axis`, `step.rs` `turning`) covers a hinge that meets all of these:
- it is a **leaf**;
- its child is **axisymmetric** about the hinge axis;
- its body is **touched by no contact, loop joint or rope**.

Coupling rows are not counted, so a gear-coupled shaft is exempt. That gives the rule every driveline must keep:
- every crank, flywheel, gearbox shaft, prop shaft, PTO shaft, pump rotor and generator rotor is a **leaf hinge on its
  housing**, axisymmetric, coupled to the next shaft **only by ratio rows**;
- a **prop shaft on two U-joints built as bodies** (loop joints) spins at up to 300 rad/s and would split the world
  16×;
- model it instead as a hinge with a **Hooke variable-ratio row**, `ω₂/ω₁ = cos β / (1 − sin²β sin²θ₁)` with `β` from
  the poses, and a CV joint as a unit-ratio row;
- the reciprocating unbalance goes onto the block as a force (as designed), never into the crank's inertia.

Wheel hubs touch the ground, so they are not exempt. That is the tyres area's K5 problem.

### 3.6 Determinism

The design's rules hold up:
- `libm` everywhere;
- dense banks in id order;
- chunked rayon with ascending reductions;
- seeded PRNG.

Additions:
- **Event detection.** The cylinder events are detected on the *committed* crank angle, never the predicted one, so
  they are a function of state.
- **Saved state.** These are all machine state, saved and restored:
  - the fuel-delay FIFO;
  - the governor and AVR integrators;
  - the stick bits;
  - each lash's side and twist;
  - each cylinder's open/closed phase and burn state;
  - the solenoid plunger position.
- **`teleport` resets body histories, never an engine's thermodynamic state.** A teleported running engine keeps
  running.

---

## 4. Integration with the core and the networks

- **Rows.** In 1e.3 the machines use:

  | Row | Used for |
  |---|---|
  | `CouplingDesc` (built) | gears, belts, chains, planetary Willis sets, differentials, Hooke and CV joints (variable ratio) |
  | `ExternalRow::Bounded` | clutches, synchros, brakes, LSD packs |
  | `Unilateral` | freewheels, backlash ends, starter sprags |
  | `Compliant` (stiffness and damping) | compliant shafts, damper rows (converter, viscous couplings) |

  None of the three `ExternalRow` kinds exists yet. They land at the start of 1c (`consistency.md` §2). Their API
  needs:
  - a bound settable from the current iterate (the friction cap at the end-of-step slip, §3.2);
  - a deadband with a side bit for lash;
  - a zero-stiffness damper row.
- **The block merge.** A driveline's rows join every corner branch they reach into one exact block, so a pickup's
  block grows from four small corner blocks to about 45 rows, and a crane's to about 90. Measure this first, as a
  profile count of block size per tree.

  If it costs what the n³ scaling suggests, the lever is to make the half-shafts the physical compliant rows they
  are (5–20 kN·m/rad). Then test block Gauss-Seidel between the driveline block and each corner, against the exact
  merged block, with a stated tolerance (decisions §22's rule).
- **Ports.** Electric machines, pumps and the engine's accessories are ports at 0.33 µs each. Linear machines are
  elements in `kn-net-*`; nonlinear ones (an inverter-fed PMSM, a cell-by-cell pack) hand over a `NortonEquivalent`
  (`machines.md` §9.2 Q2, accepted). Port damping is diagonal only, so a coupling between two shafts through a
  network or fluid (a converter, a hydrostatic loop, a viscous fan) needs a row as in §3.4.
- **Engine networks are the hidden cost** (§1.3). Three levers, all exact or near-exact:
  1. **Keep the gas path inside `kn-engine`** as a fixed-topology semi-implicit MVEM whose parameters are compiled from
     the placed air filter, turbo, intercooler, EGR valve and exhaust parts. Do not build a general `kn-net`
     compressible-gas network. Removing a part recompiles the path, so nothing is implied.
  2. **Coolant, oil and heat on a 60 Hz or slower clock** (`kernels-and-fleets.md` F4). Their time constants are seconds.
  3. **Skip a fuel network at a verified fixed point** (F1).
- **Step order.** `machines.md` §2.2's five phases agree with `kn-couple-lod`'s single schedule, with one change: the
  engine's injection decision (governor, delay FIFO) reads the joint state from the step start. The crank-angle torque
  for the step uses the angle-average over the predicted interval, with the cylinders committed along the actual one.
  `cold_start.py` does exactly this.

---

## 5. Prototypes

| File | Claim tested | Result |
|---|---|---|
| `genset_step.py` | ISO 8528-5 dip and recovery; 240 Hz against reference; governor slope in `c`; delay rounding | 240 Hz within 0.13 percentage points; 100 % one step dips 25 % (realistic); slope in `c` is the wrong rule but small here |
| `clutch_engage.py` | Chatter-free lock-up; shuffle and lash; stiff stub shafts; judder | Exact lock-up; explicit friction chatters; stub shaft must be a row; judder suppressed at 240 Hz |
| `cold_start.py` | Battery, starter and crank at 240 Hz; cold-start physics | Within 1.5 % / 0.1 V / 4 %; Hardenberg–Hase too temperature-blind at cold |
| `engine_cost.py` | Engine model cost; everything an item brings; scenes | Design 25–200× optimistic per item; event cycle about 2× MVEM; 1° cycle about 8× |
| `coupling_ports.py` | Induction run-up, synchronous swing, out-of-phase closure, converter cross terms | All stable; converter needs a coupled row |

Reference data reproduced from memory, to verify:
- ISO 8528-5:2013 Table 4 limits and Fig. 6 guide values;
- the Hardenberg–Hase and Wolfer correlations;
- the Woschni constants;
- SAE J300 cranking viscosities;
- typical genset inertias.

---

## 6. Recommendations

### 6.1 Models

- **Engine:**
  - MVEM for the air path, turbo (with a surge plenum), EGR, aftertreatment and smoke;
  - an **event-resolved per-cylinder single-zone cycle** (at least 24 compression points, graded to TDC);
  - the crank-angle torque **angle-averaged** over the step;
  - the injection delay as state;
  - a governor that reads a tooth-period sensor;
  - a cold-valid ignition delay fitted to published cold-start data.
- **Drivetrain:**
  - every shaft a leaf axisymmetric hinge;
  - ratio rows for gears, belts, differentials, Hooke and CV joints;
  - bounded rows with **one** Stribeck curve;
  - compliant rows for real compliance, with stub shafts rigid;
  - lash as a deadband with a side bit;
  - converters, viscous couplings and wet drag as symmetric damper rows plus an explicit remainder.
- **Electric:**
  - DC machines with exact ZOH;
  - induction motors with the third-order flux model above 5 kW;
  - synchronous machines with `δ` explicit, `D_amort` implicit and `X″/X′/X` flux states by ZOH;
  - a starter solenoid with its plunger as a state.
- **Storage:** as designed (2-RC ZOH, KiBaM, slosh). Pack-lumped at LOD1.

### 6.2 Build order

1. **Physics hooks.** `ExternalRow` with an iterate-dependent bound, a deadband and a damper row; a bushing joint.
   Measure the block size a driveline makes.
2. **Storage and the DC starter loop:** the cold-crank rig without combustion (ST-01, ST-02, EM-01, the solenoid).
3. **Drivetrain:**
   - DT-01 to DT-07;
   - prop shafts as Hooke rows, with a profile count proving that no driveline shaft splits a step;
   - a pickup driveline's cost measured.
4. **Engine:** the event cycle plus MVEM; ENG-01 to ENG-06 and MECH-05; the cold start with combustion.
5. **Synchronous machine, AVR and governor:** MECH-06 and AC-08/09 on realistic `H`, then the M3 scene.
6. **Integration:**
   - the slow-clock engine networks;
   - LOD1 (pure MVEM) and LOD2 (compiled map) with conserved fuel;
   - budgets re-measured.

### 6.3 Acceptance tests with tolerances

| Test | Pass when |
|---|---|
| **Genset step response**, 250 kVA, `H` 0.30 s, 0 → 40 %, 0 → 60 %, 40 → 100 %, 100 → 0 % | 240 Hz dip and overshoot within 0.3 percentage points and recovery within 0.1 s of a 24 kHz reference run of the same model; class assignments not taken within 0.5 percentage points of a boundary; λ never below the limiter's setting |
| **Clutch lock-up** | DT-01 as written. Plus: zero stick/slip flips after lock-up in a 1 s pedal launch; 240 Hz shuffle frequency within 5 % of a 2.4 kHz reference |
| **Judder** | Frequency within 10 % of a fine reference. Amplitude reported, not gated, unless a clutch subcycle is built |
| **Stub shaft** | A rigid or soft row stays bounded for 10 s at `ω_n h` ≥ 4 |
| **Cold start**, 240 Hz against a 24 kHz reference of the same model | Cranking speed within 3 %, battery minimum within 0.15 V, time to start within 10 %, start/no-start identical in every case of `cold_start.py` |
| **Cold start against published data** (to find) | Cranking speed at −20 °C and +20 °C, and the no-glow start limit |
| **Step split** | A pickup at 130 km/h in top gear, and a genset at 1,500 rpm: world substeps per step equal the settings' count (profile counter) |
| **Converter** | `τ_p + τ_t + τ_stator = 0` to 1e-9 relative every step; `P_heat ≥ 0` every step; DT-02 |
| **Engine cost** | An event-cycle engine at 2,000 rpm in under 6 µs a step on a P core, measured, with the 1° crank-angle model as the reference trace for IMEP within 2 % |

### 6.4 Numbered corrections to the design documents

1. **`machines-engines.md` §1** (the decision table and the "Decision" paragraph): replace the "pre-normalised" waveform
   with the event-resolved per-cylinder cycle (§2.1 here). The fidelity contract requires it.
   - Correct the table's cost column: 1.2 µs is the MVEM's arithmetic only.
   - The full 1° model is about 8× the MVEM, not the "80–250 µs" claimed.
2. **`machines-engines.md` §3.4:**
   - The step average is `(1/Δθ) ∫_{θ₀}^{θ₁} τ(θ) dθ` with `Δθ = θ₁ − θ₀`. The text's `(1/Δt) ∫ … dθ` is a torque
     times a speed.
   - Drop the "up to 1,800 rpm resolves every firing stroke" threshold. The angle average is exact in work at every
     speed.
3. **`machines-engines.md` §6.2 item 3:** `c_eng` holds friction, pumping and speed-density slopes only. The governor
   acts through the injection delay, never as implicit damping.
4. **`machines-engines.md` §3.5:**
   - The governor reads a tooth-period speed sensor averaged per firing event.
   - Add the fuel-delay state.
   - Tie the class tests to ISO 8528-5's BMEP load-acceptance guide **(verify Fig. 6)**.
5. **`machines-engines.md` §3.2 item 1:** Hardenberg & Hase is not valid for cold-start temperatures. Fit the cold delay
   law to published cold-start data (Wolfer-type activation energy, with spray evaporative cooling).
6. **`machines-engines.md` §3.3:** use oil viscosities from ASTM D341 fits per grade. The 15W-40 at −20 °C figure is
   about 3–4× low **(verify against SAE J300)**.
7. **`machines-engines.md` §7.1 ENG-05:** replace "zero reverse kick" with "rock-back under one compression interval;
   no sustained reverse rotation".
8. **`validation.md` / `machines-engines.md` §7.1 MECH-06:** use `H` = 0.25–0.35 s for a 100 kVA set, not 0.8 s, and
   steps inside the BMEP guide. Add a 100 % one-step case expected to fail G2 on its dip.
9. **`machines-drivetrain.md` §2.1:**
   - One friction curve: a stuck clutch holds `μ(0)` of the same Stribeck law. Delete the separate 1.08–1.15 static
     factor.
   - Take the slipping cap from the end-of-step slip inside the row solve.
   - Replace "naturally reproducing … judder" with the measured limit (§3.2), or specify a clutch-row subcycle.
10. **`machines-drivetrain.md` §3.1:** the converter is a symmetric damper row (`ExternalRow::Compliant`, zero
    stiffness) plus diagonal drive damping plus an explicit stator torque. "`Drive::Torque` / coupled damper row"
    becomes "coupled damper row". Apply the same to the viscous LSD (§5.2) and wet-clutch drag (§2.3).
11. **`machines-drivetrain.md` §1.1 and §5.1:** every rotating shaft is a leaf axisymmetric hinge coupled only by rows. A
    U-joint and a CV joint are ratio rows (Hooke variable ratio), never loop joints between bodies, or the world's step
    splits up to 16× (`step.rs` `MAX_TURN`, `MAX_SPLIT`).
12. **`machines-electric.md` §4.1:** delete "optional angular spring stiffness across one step" (`Drive` has none). The
    synchronising torque is explicit in `δ`, which is stable for realistic sets (`ω_n h` ≤ 0.45).
13. **`machines-electric.md` §3.1:** add the third-order (rotor-flux) induction model for motors above about 5 kW (§17.6a
    "electromechanical transients").
14. **`machines-electric.md` §2.2:** the starter solenoid has its plunger as a state, with pull-in/drop-out hysteresis.
15. **`machines.md` §2.1, `machines-engines.md` §3.4 and `consistency.md` §2:** add a 6-DOF compliant (bushing) joint to
    the physics hooks, for `M-MOUNT` and suspension bushes. `kn_articulation::Compliance` covers only hinge, slider
    and ball.
16. **`consistency.md` §2:** `ExternalRow` needs a bound settable from the current iterate, a lash deadband with a side
    bit, and a zero-stiffness damper row.
17. **`machines.md` §5.1–§5.2:**
    - Re-cost M1–M5 with links, rows, ports and networks.
    - The 5.2 headroom check ("1,000 engines × ~1.2 µs + 1,000 clutches/boxes × ~0.4 µs") leaves out about 95 % of
      the cost.
    - M1 at full detail is 20–40× over budget: redefine it at LOD1, or about 50 engines at full detail.
    - M2 is about 10× over unless stand-mounted motors run as packed lone hinges.
    - M4 is 2–4× over at full detail.
18. **`machines-engines.md` §2 and `machines.md` §2.3:** the engine's gas path stays inside `kn-engine` as a compiled
    fixed-topology MVEM. It is not lowered into a `kn-net` gas network. Coolant, oil and heat step on a 60 Hz clock.
19. **`lod-systems.md` §2.1:** "1.2 µs → 0.45 µs" counts only the MVEM. LOD1's real saving is the networks' clock, locked
    idle shafts and the 60 Hz tick: about 40 % of full detail a tick. Calibrate the work units from the bench
    (`lod.md` §3.3).
20. **`machines.md` §4 item 5:** saved and restored state includes:
    - the fuel FIFO;
    - the governor and AVR integrators;
    - the stick bits;
    - each lash's side;
    - each cylinder's phase;
    - the solenoid plunger.

    `teleport` keeps an engine's thermodynamic state.

---

## References

- Abramson, H. N. (Ed.) (1966). *The Dynamic Behavior of Liquids in Moving Containers*. NASA SP-106.
- Catto, E. (2011). Soft constraints. Game Developers Conference.
- Chen, S. K., & Flynn, P. F. (1965). Development of a single cylinder compression ignition research engine. SAE 650733.
- Fitzgerald, A. E., Kingsley, C., & Umans, S. D. (2003). *Electric Machinery*, 6th ed. McGraw-Hill.
- Guzzella, L., & Onder, C. H. (2010). *Introduction to Modeling and Control of Internal Combustion Engine Systems*, 2nd ed. Springer.
- Hardenberg, H. O., & Hase, F. W. (1979). An empirical formula for computing the pressure rise delay of a fuel from its cetane number. SAE 790493.
- Heywood, J. B. (2018). *Internal Combustion Engine Fundamentals*, 2nd ed. McGraw-Hill (eq. 10.37, ignition delay; eq. 12.19, Woschni; §2.2, slider-crank).
- Higham, N. J. (2002). *Accuracy and Stability of Numerical Algorithms*, 2nd ed. SIAM.
- ISO 8528-1:2018 and ISO 8528-5:2013. *Reciprocating internal combustion engine driven alternating current generating sets*, Parts 1 and 5.
- Kundur, P. (1994). *Power System Stability and Control*. McGraw-Hill (ch. 3, 5, 7.2, 9.1).
- Kotwicki, A. J. (1982). Dynamic models for torque converter equipped vehicles. SAE 820393.
- Nagel, L. W. (1975). *SPICE2*. Memorandum ERL-M520, UC Berkeley (time-step cutting).
- Naunheimer, H., Bertsche, B., Ryborz, J., & Novak, W. (2011). *Automotive Transmissions*, 2nd ed. Springer.
- Plett, G. L. (2015). *Battery Management Systems*, Vol. 1. Artech House.
- SAE J300 (2021). *Engine Oil Viscosity Classification*. SAE J537 (2016). *Storage Batteries*. EN 50342-1:2015.
- Shayler, P. J., Leong, D. K. W., & Murphy, M. (2005). Factors influencing the friction of a diesel engine during warm-up. SAE 2005-01-1653.
- Watson, N., & Janota, M. S. (1982). *Turbocharging the Internal Combustion Engine*. Macmillan.
- Wolfer, H. H. (1938). Der Zündverzug im Dieselmotor. *VDI-Forschungsheft* 392.
- Woschni, G. (1967). A universally applicable equation for the instantaneous heat transfer coefficient in the internal combustion engine. SAE 670931.
