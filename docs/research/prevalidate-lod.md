# Pre-validation: level of detail and fleets (end-of-Phase-1 gate, scenes B and F)

Research agent report, 2026-12-12. This was a read-only review: no product code was touched, nothing was built.

**Read:** `docs/design/lod.md`, `lod-mechanical.md`, `lod-networks.md`, `lod-systems.md`, `consistency.md` §3.1 and
`README.md`; `PLAN.md` §17–§17.7 and §25; `fidelity.md`; `decisions.md` §12–§25; `SYNTHESIS.md`;
`spikes/reduced/RESULTS.md`; `kernels-and-fleets.md`; `review-round10a.md`; the pre-validations of terrain, tyres and
tracks, and the frame budget, plus the prototype outputs of the machines, damage-wear and person pre-validations (their
reports were not written yet when I read them). From the core I read `kn-stress`'s scenes B and F
(`scenes/fleet.rs`, `scenes/pickups.rs`, `scenes/machine/run.rs`) and `kn-physics/src/world/step.rs`'s sleep rule.

**Prototypes** are in `prevalidate-lod/`. Each runs in under a minute with
`env -u HOME nice -n 10 /usr/bin/python3 <file>`, and its output is saved beside it.

| File | What it does |
|---|---|
| `costs.py` | The shared cost model: per-entity work and serial chain at each tier and each core state, each figure traced to a measured number |
| `budget.py` | B fleet, B pickups and F, with and without LOD, at three core states: measured today (R10), after Ω batching (R11) and at CP-1. Each frame is a deterministic list schedule on 4 P + 6 E cores, tick by tick. It also prints how many vehicles fit at full detail, on the bench and in the game frame |
| `scheduler.py` | A deterministic tier scheduler over 100 pickups and 20 machines (the bench layouts) and a moving player, for 75 s. It reports cost per frame over time, the worst frames and their causes, and tier-history hashes under shuffled order, 1/4/10 "threads", no tie-break, and a wall-clock-adaptive cap. It writes `scheduler.csv` and two charts |
| `transitions.py` | A pitch-plane half-car at L0 (240 Hz), L1 (60 Hz) and L2 (reduced, 30 Hz). It measures the resting-height pop, the energy step at each switch, ride amplitude and the reduced model's frequencies, with the core's soft contact and with a material-stiffness tyre row |

**Every number here is an estimate**, except where it is quoted as measured from `decisions.md` or Spike R. The
per-entity costs are measured fleet walls, scaled by stated ratios. The prototypes' schedules are models.

---

## Verdict

**B and F can meet 6 and 8 ms with LOD on, but only on the CP-1 core, not on today's or round 11's.** LOD cannot
rescue a slow core. Measured today, a pickup rig at full detail costs **5.2–5.7 P-core ms a frame** and a working
machine **24–26**, against `lod.md`'s 0.25–0.60 (9–106× too optimistic).

| Core state | B pickups | B fleet |
|---|---|---|
| Today | 14–17 ms even with 80 of 100 rigs at L2 | 13–24 ms even with 19 of 20 machines at L2 |
| After Ω batching (round 11, Spike R's ratios) | Reaches 6 ms only with ≤ 6 rigs at full detail and 80 lumped | Fails (5–16 ms) whatever the tiers |
| CP-1: scene A meets its own 1 ms, a rig costs ~1.2 P-ms after Ω, the wheel-spin fix and cargo folding, plus Phase 1's tyres, terrain, engines, drivetrain and weld checks | **Meets 6 ms at 6–13 rigs at full detail** | **Nearly fits at full detail (4.9–9.6 ms); meets 6 ms with 7–11 at full detail** |

F sits at 4.4–7.9 ms on the bench at CP-1, with 1–3 machines at full detail. That rests on C, D and E's real busy work, which the bench does not
measure yet: D alone may be ~3 ms of F's 8.

In the game frame the simulation has 4.0 P-units, not the bench's 5.1 (frame-budget pre-validation). Every
full-detail count then drops by about a fifth, and a budget calibrated on the idle bench overruns, as the scheduler
shows: a mean of 7.5 ms against 6.0.

**The tier scheduler holds the budgets** with the player driving through 100 pickups and walking among 20 machines:

| Scene | Budget, ms | Mean | p99 | Worst |
|---|---|---|---|---|
| Pickups | 6 | 2.5 | 5.0 | 5.8 |
| Machines | 6 | 4.4 | 5.0 | 5.6 |
| Both | 8 | 6.0 | 6.6 | 7.6 |

Its tier history is bit-identical under shuffled order and 1, 4 or 10 chunks. **Its worst frames come from three
things, none of them the tier switches themselves:**
- mass wakes: all 100 rigs restart on the same step;
- take-ups run serially: one 4 ms frame;
- unstaggered reduced rates: worst 9.1 ms.

**Crossing tiers is clean only if the contact's resting depth does not depend on the step.** Today's mass-scaled soft
contact drops a pickup **12 mm** at a 240 → 60 Hz switch (prototype). A material-stiffness tyre row makes every pop
exactly 0, with energy steps of 0.005–0.05 % of kinetic energy.

Two of the designed reduced models are not "simpler, never different":
- a damage rate per load class: wear on a timer;
- far vehicles on rigid macro terrain.

Three others need restating:
- the archetype-based reduced tree;
- Ward equivalents of switching networks;
- the LOD1 stress skip at "2 g / 50 % of yield".

---

## 1. Cost, from measured numbers

### 1.1 Per entity at full detail

From `costs.py` / `budget.py`. Units are P-core ms of work per 60 fps frame (4 steps at 240 Hz). "Chain" is the
serial island a step, which no thread count shortens.

| Core state | Pickup rig (150 bodies, 300-node harness) | Working machine (scene A, 736 bodies) | Source |
|---|---|---|---|
| **R10, measured** | **5.2–5.7** | **24–26** (chain 2.9 ms a step) | B pickups 100.5–112.1 ms and B fleet 95.5–103.3 ms a frame × 5.1 effective P-cores ÷ count. This calibration includes the fleet's cache penalty: B fleet runs 1.85× slower than an ideal schedule of 20 standalone A's |
| **R11, Ω projected** | 0.9–2.1 | 11–18 (chain 1.0–1.8) | Spike R: Ω 3–8× on the rig's physics share (deep chain with ground rows), 1.6–2.8× on A's physics share (loop-heavy, S2); networks unchanged |
| **CP-1, bench** | 0.8–1.4 | 1.2–2.0 (chain 0.20–0.25) | A meets its own 1.0 ms gate (PLAN §25 requires it before terrain); rig after Ω, K5 wheel spin and F2 cargo fold (`kernels-and-fleets.md`) |
| **CP-1 + Phase-1 domains** | **0.95–1.70** | **1.4–2.6** | Adds tyres, terrain on road, an engine, drivetrain shafts as links, screened weld checks and one controller (the table below) |
| `lod.md` §2 assumed | 0.25–0.60 | 0.25–0.60 | 9–23× low for a rig today, 41–106× for a machine |

**Phase-1 adders,** P-core µs a step at LOD0. None of them is in the stress benches today.

| Adder | Rig | Machine | Source |
|---|---|---|---|
| Tyre models on top of their rows | 4 × 1–2 | 12 × 1–2.5 | tyres pre-validation |
| Terrain queries, road | 2–6 | 8–20 | terrain pre-validation |
| Engine (hybrid crank-angle; design 1.2 µs ×2–4) | 2.5–5 | 3–6 | `machines-engines.md` |
| Drivetrain as tree links (8 × 3–5 µs) | 24–40 | — | design + Spike R's ~2.8 µs a body |
| Weld checks at 60 Hz, influence matrix, screened | 3–12 | 15–100 | damage-wear `weld_cost.out`: 0.29–0.86 thread-ms a 1,091-weld chassis unscreened, ~11 % evaluated at a 0.5 screen |
| Controllers | 1–4 | 2–8 | `computers.md` |

### 1.2 At lower tiers

Work a frame relative to LOD0's (`costs.py`, `TIER_FACTOR`):

| Tier | Rig | Working machine | Basis |
|---|---|---|---|
| L1, 60 Hz, same model, held joints folded | 0.30–0.38 | 0.30–0.38 if the quasi-static-chamber crux passes; **0.75–0.90 if it fails** (moving stiff cylinders stay at 240 Hz, `lod-mechanical.md` §7.3) | 1 step a frame instead of 4, ×1.2–1.5 for the longer step's Newton iterations and microsteps |
| L2, 30 Hz, reduced tree (§3.2) | 0.025–0.05 (30–85 µs a frame) | 0.05–0.10 (70–260 µs) | Rig: chassis composite, 4 travel + 4 spin states, 4-link coarse chain, the real harness at 30 Hz. Machine: every moving function kept as 1 DOF on its circuit's Norton line |
| Asleep, folded, dormant | ~0.003 | ~0.003 | KF F1: the per-step check only |
| Take-up L2 → L1 | 0.36–0.90 ms | 0.8–2.0 ms | 2–5 µs a body + a warm network solve, after off-thread prep |

**Microsteps can erase L1's saving.** Two limits scale with the step, so a longer step buys less than 4×:
- Spike R's geometric-stiffness microstep bound (`dt·ω ≤ 2`);
- the 0.05 rad joint-turn limit.

A machine carrying a slung load or a whipping chain keeps its free-motion share at full cost: S1's free motion is 0.28
of its step, which puts L1 nearer 0.45 than 0.34. The wheel-spin exclusion (KF K5) is a precondition of any reduced
rate for wheeled vehicles. Without it a wheel at 57 rad/s takes 38 microsteps per 30 Hz step.

### 1.3 Scenes, bench capacity (`budget.py.out`; wall ms, low–high of every range)

| Scene, tiers | R10 | R11 | CP-1 + domains |
|---|---|---|---|
| **B fleet**, all 20 at L0 | 86–94 | 40–65 | **4.9–9.6** |
| B fleet, 4 L0 + 16 L1 | 42–50 | 17–33 | **2.2–4.9** (crux fails: 3.9–8.7) |
| B fleet, 2 L0 + 6 L1 + 12 L2 | 22–28 | 10–19 | **1.4–2.9** |
| **B pickups**, all 100 at L0 | 92–102 | 16–38 | 17–30 |
| B pickups, 10 L0 + 90 L1 | 36–48 | 6–18 | 6.7–14.4 |
| B pickups, 10 L0 + 30 L1 + 60 L2 | 20–27 | 3.4–10 | **3.7–8.1** |
| B pickups, 6 L0 + 14 L1 + 80 L2 | 14–17 | 2.5–6.2 | **2.7–5.0** |
| **F**, 21 machines at L0 + C + D + E | 94–102 | 44–71 | 8.5–14.4 |
| F, 3 L0 + 6 L1 + 12 L2 + C + D + E | 27–35 | 14–25 | **4.9–7.9** |
| F, 1 L0 + 20 L2 + C + D + E | 13–24 | 8–16 | **4.4–6.4** |

In the game frame (`budget.py`'s last table), the walls scale by 5.1 / 4.0 with the thread plan and by 5.1 / 3.2
without it:

| Scene, tiers | Budget | Bench | In game (4.0) | In game (3.2) |
|---|---|---|---|---|
| B fleet, 4 L0 + 16 L1 | 6 | 2.2–4.9 | 2.8–6.2 | 3.6–7.8 |
| B pickups, 6 L0 + 14 L1 + 80 L2 | 6 | 2.7–5.0 | 3.5–6.4 | 4.4–8.1 |
| F, 1 L0 + 20 L2 | 8 | 4.4–6.4 | 5.6–8.3 | 7.0–10.3 |

### 1.4 What the gate needs from the core

- **B fleet** is scene A's budget times about 3.4. When A meets 1 ms, the fleet fits on the bench even at full detail,
  and LOD is margin. Before that, no tier mix reaches 6 ms. One machine's chain alone is 2.9 ms a step today: 11.6 ms
  a frame on one core, about 13.8 ms at the in-game all-core clock (×1.19), and 2.5× that on an E core.
- **B pickups** is the hard scene. Reduced rate alone (all at L1) never fits: 100 × 0.45 P-ms is already 45 P-ms. It
  needs the L2 reduced tree for most rigs, and those rigs stand on a 126 m square. So L2 must be allowed at **40–90 m**
  where the bench is dense. At those distances the reduced model's dynamic differences (§3.3: −20 % ride amplitude)
  are a few millimetres, under a pixel. This is acceptable under "far away is simpler" only if LOD-03's twin
  tolerances hold.
- **F** hinges on C, D and E. Their walls are measured (0.42, 0.95 and 0.26 ms a step), but their busy work is not;
  I assumed 3–4× the wall. Measure it before tuning F, as `kernels-and-fleets.md` §2.1 already asked.

---

## 2. Tiers

### 2.1 How many at full detail

From `budget.py` (high end of every range, CP-1 + domains, 6 ms) and the scheduler (mid costs):

| Situation | At LOD0 (bench) | At LOD0 (in game, 4.0 P-units) |
|---|---|---|
| Pickup-class vehicles alone in the frame | 18 | ~14 |
| 100 pickups, the rest at L2 | 13 (scheduler: 10–15) | 8–11 |
| 100 pickups, the rest at L1 | **none fit** | none |
| 20 working machines, the rest at L1 (crux passes) | 7 (scheduler: 9–14) | 5–10 |
| 20 working machines, the rest at L1 (crux fails) | none | none |
| 20 working machines, the rest at L2 | 11 | ~8 |
| Both scenes together, 8 ms | 13–19 (scheduler) | 10–12 |

**So the guarantee must be small.** `lod.md` §8.3 Q1 guarantees "up to 24 LOD0 vehicles within 120 m". With 24
pickups at full detail costing 23–41 P-ms, that alone is the whole in-game simulation budget of ~40 P-ms
(frame-budget §1.4). Recommended instead:
- **Hard pins:** at most 4 entities (the occupied vehicle, an instrument, a flow-view target, a camera feed). They are
  always LOD0 and charged first.
- **Then fill LOD0 by priority** from the remaining budget: 8–12 pickup-class or 5–10 machine-class in a dense scene,
  and more when the scene is sparse.

### 2.2 What each lower tier is (recommended)

Kept from the design: five tiers, staggered power-of-two rates and off-thread preparation.

The change is where the **exact reductions** live. These are sleep with drives, network dormancy at a verified fixed
point, folding held joints and stuck cargo, Kron reduction of linear interiors, and series-chain collapse. They become
**core behaviour at every tier**, not LOD tiers. They change no answer beyond their stated conditions, so they apply
even next to the player, and they come first (`kernels-and-fleets.md` F1–F2). The tiers then differ only in step rate
and model:

| Tier | Rate | Mechanics | Networks | Other systems |
|---|---|---|---|---|
| **L0** | 240 Hz | Full tree. Held joints and stuck cargo folded, unless the player occupies the vehicle | Full, with exact Kron of linear interiors and dormancy | Full |
| **L1** | 60 Hz, staggered by `SimEntityId mod 4` | The same model. Contact statics must not depend on `h` (§3.1). The wheel-spin exclusion is required | The real network at the cluster's step. Moving stiff hydraulics stay at 240 Hz unless the crux passes | One-sample tyres; MVEM engine (machines pre-validation: a genset at 60 Hz is within 0.3 points of the 240 Hz frequency dip); pack-lumped batteries |
| **L2** | 30 Hz, staggered mod 8 | Reduced tree (§3.2): all held joints folded; every *moving* function kept as 1 DOF; each wheel's travel and spin kept as states; ropes and chains coarse-grained | The real network at 30 Hz for networks under ~2,000 nodes. A validity-banded Ward equivalent only for big, steady far networks | Compiled MVEM map; compiled aero polar; lumped terramechanics on the macro soil state |
| **L3** | 10 Hz, route | No bodies; force-based longitudinal dynamics on a route edge, for driven vehicles only (§4) | Balance laws | Calendar and distance wear from the conserved state |
| **Asleep** | 0 Hz | Frozen; contact caches kept | Frozen operating point + analytic drain | — |

### 2.3 Switching rules (`scheduler.py` implements all of them)

1. **Pins first,** in two kinds.
   - **Synchronous:** contact proximity, boarding, a crash or fault. Contact proximity uses the guard box
     `v·8h₀ + 2 m`. These promote on the step they are detected. Because the guard ring lies inside the L1 band, a
     synchronous promotion is always L1 → L0, which is cheap (0.14–0.43 ms).
   - **Prepared:** an instrument, a camera feed, the flow view. Attaching takes the player at least 0.25 s, which
     covers the 12–24-tick off-thread build. In the run, the gauge pin on a machine 100 m away promoted from a
     prepared L2.
2. **Priority:** an integer score: distance in mm ÷ the Q10 product of visibility, size and work weights, ordered by
   `(score, SimEntityId)`. Distance is relative to the **player's body**, which is simulation state. The camera's look
   direction is a quantised, recorded input (§6).
3. **Bands by pixel error, with hysteresis and dwell in ticks.**
   - L1 has no visible error once statics are rate-independent, so it may start at 25–30 m.
   - L2's dynamic deviations are a few cm, about 1 px at 45–90 m at 1080p, so L2 may start at about 70 m.
   - Demote radii are 25 % wider than promote radii. Band demotions wait for the dwell: 480 ticks for L0, 720 for L1.
4. **Budget.**
   - **The cap.** One constant per chip class and quality setting, saved with the world. It is never measured time,
     and about 50,000 WU on the base M4 (frame-budget §1.4). Fixed loads (scenes C, D and E's networks, the person,
     terrain) are subtracted first.
   - **Demotion.** Lowest priority first, one tier at a time, at once (no dwell), so a mass wake is absorbed in one
     frame.
   - **Promotion.** It fills only to 90 % of the cap and waits for the off-thread build.
5. **Activity (attention).** Work and active state raise the score: a machine weighs ×1.4 while working. But the cap
   must hold for the **wake-able** cost, not just the current one:
   - Counting a sleeping rig as nearly free let the manager hand its share to others. When all 100 rigs restarted on
     one step, that frame reached 7.6 ms (activity-aware) against 6.6 ms (activity-blind).
   - Either budget sleeping entities at their awake cost, or allow the immediate demotion above to absorb the wake.
     The scheduler does the second and stays within the worst-frame budgets.
6. **Transitions run inside each cluster's own task,** in parallel, with a ≤ 20 µs serial registration.
   - Run serially, the same run's worst frame is 10.2 ms (a 4.0 ms serial burst at a mass wake). Run in parallel, it
     is 7.6 ms.
   - Promotions are capped at about 1.2 ms of take-up a frame. A single take-up larger than the cap may start in an
     otherwise empty frame. My first scheduler draft deadlocked there: a machine's 1.8 ms promotion never fit.

---

## 3. Crossing tiers: no pops, energy errors or desync (`transitions.py.out`)

### 3.1 Resting height must not depend on the step

The core's soft contact caps its frequency at `min(30, 0.25/h)` Hz on the row's effective mass. A wheel's row has the
unsprung mass as its effective mass, yet carries the axle load, so its sag is `F / (m_u ω²)`. In the half-car:
- the sag changes by **11.9 mm at L0 → L1 and 3.3 mm at L1 → L2**;
- while driving, the body settles by that amount over about half a second after the switch;
- the energy steps are 30–350 J.

This is #67's cause seen from the LOD side. `kernels-and-fleets.md` §2.2 item 4 found 0.3 / 1.1 / 3.9 mm for a free
body, and a wheel carrying a share of the vehicle's weight is far worse.

With the tyre's own carcass stiffness as an implicit row (contact-model §3, tyres pre-validation §4.1), statics are
rate-independent, and **every pop is 0.000 mm**:

| Switch (material tyre) | Energy step | Height step |
|---|---|---|
| L0 ↔ L1 | 0.00 J | 0 mm |
| L1 ↔ L2 | ±155–160 J, 0.045–0.046 % of the 344 kJ kinetic energy: the folded unsprung modes, written to the ledger | 0 mm |

That is within `lod.md`'s 0.2 %. **Material-stiffness contact rows are a precondition of L1.** Without them, a
rate switch is only invisible beyond about 120 m (12 mm under 0.1 px), which defeats L1 in B's dense layouts.

### 3.2 Reduced-tree equivalence

Folding the unsprung masses into the chassis, as `lod-mechanical.md` §5.2 item 2 does, lowers bounce by **3.5 %** and
pitch by **5.8 %** (1.29 → 1.25 Hz, 1.69 → 1.59 Hz). LOD-02 allows 1.5 %.
- **Why.** One rigid body cannot carry its total mass horizontally and Guyan's condensed mass (sprung + r²·unsprung,
  r = 0.12) vertically.
- **What reproduces both frequencies exactly.** Keep each wheel's travel as a 1-DOF state carrying its unsprung mass.
  `ReducedWheelStrut` already holds `z_stroke` and `z_dot`, so the struct is right and the prose is wrong. The cost is
  4 cheap tree links.
- **The spring.** The equivalent spring `(1/k_s + 1/k_t)⁻¹` is then simply the series pair, kept as two rows.

### 3.3 What reduced rates lose

These are stated accuracies, not bugs. RMS body motion on the 4 Hz-rich road falls with the step's numerical damping
(backward Euler damps a mode by about `ωh/2` a step):

| Tier | Body motion against L0 |
|---|---|
| L1 | −9 % |
| L2 | −20 % (both forms of L2) |

The mean pose is exact. Wheel hop (14.5 Hz) is lost at L2, as the design says. State these numbers in LOD-03's table.

### 3.4 State mapping, per transition

| Transition | Carried exactly | Re-derived | Ledger entry |
|---|---|---|---|
| Asleep ↔ awake | Pose, `q`, contact caches | Velocities zero (under the sleep threshold) | Kinetic energy under threshold |
| Fold ↔ unfold (joint, cargo) | `q`, pose; composite momentum | Child velocity = parent's rigid motion | Relative kinetic energy (< 1e-8 J for a held joint) |
| L0 ↔ L1 | Everything; impulses rescaled by `h_new/h_old` | — | 0 with material rows |
| L1 → L2 | Composite P, L; travel and spin states; locked `q`s; network element states | Folded links' poses from the snapshot | Internal mode energy (0.05 % KE here) |
| L2 → L1 | Body pose, P, L; travel and spin; snapshot `q`s | Linkage poses from the travel tables; network interior by one operating-point solve (protection latches masked for that solve) | Energy of the rebuilt internal modes |
| Network L1 ↔ L2 | Charge, oil volume, gas mass, fuel mass, heat (store quantities) | Potentials by solve | Dropped elastic oil energy `p²V/(2β)` (KF §2.4) |

**Desync rules:**
1. A transition happens only at a step boundary of the cluster.
2. A promoted cluster first takes one catch-up step of exactly `(k_now − k_last)·h₀`.
3. A cluster's phase key is its persistent `SimEntityId`. It is never a body index: body indices change when
   promotion rebuilds bodies, which would re-phase the cluster and change its step schedule.
4. Rainflow counting ignores the transition step's loads. A single `J/h` spike can add Miner damage of 0.1 at 10 × f_u
   (damage-wear `fatigue.out` item 6).

---

## 4. "No magic": which reduced models are honest

**Honest** (solver values from the vehicle's own parts, conserved quantities exact, stated tolerances):
1. Sleep, including a driven island at balance (KF F1a). It is exact to the sleep threshold, and a drive's changing
   effort wakes the island.
2. Network dormancy only at a bit-identical fixed point (F1b). Exact.
3. Folding held joints and stuck cargo, with the holding test taken from solver forces (F2; Redon, Galoppo and Lin
   2005; Erleben 2007). Exact while held. Loads can still be read by inverse dynamics over the folded subtree.
4. Kron reduction of the linear interior, and series-chain collapse (Kron 1939; Dörfler and Bullo 2013). Exact. These
   belong in the core: they are network-solvers' stage-1 item 5.
5. The same equations at 60 or 30 Hz, once contact statics are rate-independent. Their transient losses are stated:
   −9 % / −20 % ride amplitude; a 0.2–0.3-point larger governor dip at 60 Hz (machines `genset_step.out`).
6. An MVEM engine at L1 and a map compiled from the engine's own kernel at L2, with the map's interpolation error
   stated. Smoke and fuel come from that same model.
7. The L2 reduced tree as specified in §2.2: fewer DOF built from the same parts. Its equivalent springs come by
   virtual work (Gillespie 1992, ch. 5) and Guyan's condensation (Guyan 1965).
8. Coarse-grained chains and ropes: mass, length, drag and ground friction conserved; the whip is lost.
9. Pack-lumped batteries with the cell-delta snapshot; aero polars compiled from panels; hydrostatic tables from the
   hull mesh.
10. L3 longitudinal route dynamics with compiled parameters. IDM is the *driver* (Treiber, Hennecke and Helbing 2000),
    which is a controller, not physics.

**Not honest as designed, and the fix for each:**
1. **`lod-systems.md` §2.3's background fatigue `ΔD_bg = Ḋ_nom(load_class)·Δt`** is wear on a timer, which the
   contract forbids. Accrue damage from the reduced model's own member loads instead: the composite's inverse
   dynamics at 10–60 Hz, with the frame's own first-mode amplification computed from its structure, never from a
   class. Otherwise freeze the stacks and say so.
   - Either choice under-counts. Quasi-static stress gives **6–11× less damage** than dynamic stress on a road-excited
     frame (damage-wear `fatigue.out` item 5).
   - State that in the accuracy table, and keep fatigue-critical vehicles pinned while the player inspects them.
2. **`lod-mechanical.md` §3.2's LOD1 stress skip** ("a < 2 g and torque < 50 % of yield") uses round numbers nobody
   set. It also skips fatigue, which accrues well below yield: EN 1993-1-9's cut-off for category 80 is 32 MPa.
   Replace it with damage-wear's conservative triangle-bound screen. Only welds the screen cannot clear are evaluated:
   11 % at a 0.5 threshold.
3. **Far vehicles on rigid macro terrain** (`lod-systems.md` §1, terrain row). A far truck in a muddy field would
   neither sink nor slip, which is *different*, not simpler. Use one lumped Bekker sample per wheel on the macro soil
   state; the terrain pre-validation recommends the same.
4. **The archetype classifier for reduced trees** (`lod-mechanical.md` §5.1). A crane's "1–3 primary work links"
   while 30 cylinders move would give the wrong boom length and hook path. Replace the archetypes with the generic
   rule:
   - fold what is held;
   - keep every moving function as one DOF;
   - drive each kept function through its real circuit's Norton line (pump displacement, valve, relief), never a PD
     drive.
5. **L3's path-holding** is the one place a vehicle is "held to a path by code" (a never-faked item). It is honest only
   for a vehicle whose driver, AI or autopilot, is following that route. A driverless, rolling or player-abandoned
   vehicle stays at L2 or sleeps.
6. **Person L2 as a kinematic capsule on a spline** (`lod-systems.md` §2.4) is "a body moved from outside". Use a
   dynamic capsule driven by its own gait force. The person pre-validation prices LOD2 at 2 µs an agent a tick, so it
   is cheap either way.
7. **Ward equivalents under switching.** In B pickups every rig toggles a circuit every step, so a Ward equivalent
   would be re-extracted every step at the cost of a full solve. Below ~2,000 nodes, run the real network at the
   cluster's rate; a rig's harness is 37 µs a solve.

---

## 5. Fleet budgets: can B and F meet them, and what must be true of the core

**Yes, on the CP-1 core with LOD on.** No, today or after round 11 alone.

The core must provide these, each with its own acceptance test in §8:

| # | Precondition | Why | Evidence |
|---|---|---|---|
| 1 | **Scene A at ≤ 1.0 ms a frame** (its own gate) | B fleet ≈ A × 3.4; one machine's chain must be ≤ ~0.3 ms a step | budget.py: R11's A leaves B over budget at any mix |
| 2 | **A rig at ≤ ~1.4 P-ms a frame** at full detail | 100 pickups need L0 + L2 mixes priced from it | budget.py; KF Part 1 + K5 + F2 |
| 3 | **Per-island step length** (#40) and **one task per cluster** (KF K2a) | Rates and phases are per cluster | — |
| 4 | **Material-stiffness contact rows** (#67, contact-model) | Rate-independent statics: zero pops | transitions.py: 12 mm with soft step |
| 5 | **Axisymmetric wheel spin excluded from microstep limits** (KF K5) | Otherwise 30 Hz costs more microsteps, not fewer | — |
| 6 | **Drives no longer hold islands awake; network dormancy; folds** (KF F1, F2) | Exact savings; average margin | step.rs:313–320 still keeps driven islands awake |
| 7 | **A cap on network short-steps per step and per frame** (review 10a #6) | Unbounded LOD1 cluster cost | 8973f81's worst case ≈ 245k Newton iterations |
| 8 | **The quasi-static-chamber crux test** (KF F3) | Decides machines' L1 factor: 0.34 or 0.83 | budget.py: crux fails → no LOD0 machines fit with the rest at L1 |
| 9 | **Busy time and chain in the bench, and the background-load harness** (frame-budget §1.4) | The budget is work and chain in the game frame | scheduler: bench-calibrated cap overruns in game (mean 7.5 ms) |
| 10 | **C, D and E's busy work measured** | F's verdict rests on it | — |
| 11 | **A thread plan with QoS**, the critical island on a P core | An E core runs the island 2.5× slower | frame-budget §1.3; KF K3c |

---

## 6. Determinism

**The tier history must be a pure function of simulation state, recorded inputs and model constants.** The scheduler
shows both sides of that rule.

**What holds:**
- With integer scoring and a `(priority, SimEntityId)` total order, the 75-s tier history hashes **identically**
  (`4ff89c3d…`) for id order, 4 chunks, 10 chunks, and shuffled order in 10 chunks.

**What breaks it:**
- **No tie-break.** The bench grids are symmetric, so equal priorities are common. With a stable sort and no id
  tie-break, shuffled order changes the history (`706aefd3…`). That is exactly what a parallel scoring pass would do.
- **A wall-clock-adaptive cap.** Two machines with different OS noise give different histories (`ee0b621a…` against
  `a7b6d0f5…`).

**Rules:**
1. Score in integers. Positions are quantised to mm from the bit-identical f64 state. Use an exact integer square
   root, Q10 weights and integer division. Take no float sums whose order could vary.
2. Use a total order with `SimEntityId` as the last key. Never rely on a stable sort over equal keys from a parallel
   gather.
3. The anchor is the player's body or vehicle (simulation state). The camera's look direction, zoom and photo focus
   are inputs, quantised to Q10 at 60 Hz and recorded, because they set the frustum weight and the zoom pins. A
   free-look camera that is not recorded must not affect tiers.
4. The budget cap is a constant per chip class and quality setting, **saved with the world and the replay**. A save
   moved to an M4 Pro keeps its cap unless the player changes it. The cap is not detected at load.
5. Dwell, pre-fetch and take-up ticks are integers. Off-thread preparation is a pure function of the snapshot at its
   request tick and is taken up at `request + delay`, as `groups.rs`'s pattern does. A save records the requests in
   flight, which re-run on load to the same bits.
6. LOD on and LOD off differ, as any model change does. The gate hashes runs with LOD on at 1 and 10 threads, and
   across a mid-run save and restore.

---

## 7. The scheduler prototype

`scheduler.py`, 75 s at 60 fps (4,500 frames). The bench layouts: 100 rigs on a 14 m grid that drive 4 s in every 5,
and 20 machines on a 30 m grid whose 40 valves each run on their own 6–14 s sine schedule. The player's path:
1. drives a rig through the middle of the pickups at 15 m/s;
2. walks the machine yard;
3. attaches a gauge to a machine 100 m off from 33 s to 60 s;
4. drives back diagonally through the pickups.

Costs are CP-1 + domains, mid-range.

| Case | Mean | p99 | Worst (at) | Worst frame's cause |
|---|---|---|---|---|
| Pickups, 6 ms | 2.49 | 5.04 | 5.82 (6.00 s) | All 100 rigs restart on one step after sleeping |
| Machines, 6 ms | 4.41 | 4.97 | 5.63 (22.0 s) | The player walks among them: 13 at L0 |
| Both, 8 ms | 5.96 | 6.58 | 7.55 (6.00 s) | Mass wake + 0.74 ms of take-ups |
| Both, no stagger | 6.02 | 7.48 | 9.13 (11.0 s) | Every L1 cluster on tick 0 |
| Both, serial take-ups | 6.05 | 7.75 | **10.21** (11.0 s) | 3.96 ms of serial take-ups at a mass wake |
| Both, activity-blind WU | 5.34 | 6.12 | 6.57 | Less fidelity on average; no wake overrun |
| Both, costs ×1.6 (WU uncalibrated) | 9.30 | 10.16 | 11.11 | The cap trusts wrong work units |
| Both, in game, WU from the bench | 7.52 | 8.24 | 9.20 | Cap set for 5.1 P-units, run on 4.0 |
| Both, in game, WU for 4.0 P-units | 6.05 | 6.60 | 7.87 | — (10–12 at L0) |
| Pickups, in game, WU for 4.0 | 2.77 | 5.10 | 5.91 | 8 at L0, 11 at L1 |
| Machines, in game, WU for 4.0 | 4.53 | 5.21 | 5.74 | 5–10 at L0 |

No frame passed 16.7 ms in any case. There were 0.01–0.02 promotions a frame per entity on average (643 promotions
in 75 s for 120 entities). Charts:

![Both scenes, staggered against not](prevalidate-lod/scheduler_both.svg)
![Pickups and machines alone](prevalidate-lod/scheduler_pickups.svg)

**Limits of the prototype:**
- The costs come from §1, not measured.
- The cores are a list-schedule model.
- Activity is the bench's own schedule.
- There is no contact between vehicles.

---

## 8. Recommendations

### 8.1 Build order

Each step lands with its test, in this order:
1. **Exact core reductions,** at every distance (KF F1, F2):
   - drive-aware sleep;
   - network dormancy;
   - held-joint and cargo folds;
   - Kron reduction of linear interiors.
2. **Measurement:**
   - busy work and chain per cluster in `kn-stress`;
   - the background-load harness;
   - C, D and E's busy work.
3. **`kn-lod-core` and `kn-lod-manager`:**
   - integer scoring and the total order;
   - pins in two kinds;
   - bands, dwell and hysteresis;
   - the WU cap as a saved constant;
   - immediate budget demotion;
   - the transition queue with parallel take-up.

   Unit-tested against the scheduler prototype's rules.
4. **L1 (multirate),** after #40, material contact rows and K5:
   - per-cluster rate and phase;
   - the catch-up step;
   - impulse rescaling;
   - guard boxes.
5. **The hydraulic crux test** (KF F3), then machines' L1.
6. **L2:**
   - the generic reduced tree (fold what is held; moving functions, wheel travel and spin as states; coarse ropes);
   - the real network at 30 Hz;
   - compiled engine and aero tables;
   - lumped soil;
   - the fatigue accrual of §4, item 1.
7. **The B and F gates with LOD on, in the game-load harness.** Then L3 and the town scenes (L1–L5), which B and F do
   not need (KF F6).

### 8.2 Acceptance tests (tolerances are proposals)

| ID | Test | Pass |
|---|---|---|
| LV-1 | Tier history at 1 and 10 threads, with shuffled scoring order, over a 75-s scripted anchor path through B pickups + B fleet | Identical hash; and identical after a save and restore at 30 s |
| LV-2 | Rate-switch pop: a pickup at rest switched 240 → 60 → 30 → 240 Hz | Body height step ≤ 0.1 mm; energy ledger step ≤ 1e-3 of kinetic energy + 1 J |
| LV-3 | Reduced-tree equivalence (replaces LOD-02's mechanism) | Bounce and pitch frequencies ≤ 1.5 %; static height ≤ 1 mm; wheel-travel states present |
| LV-4 | Far-and-back while driving (LOD-03) | Energy step per switch ≤ 0.1 % of kinetic energy; RMS body motion within −15 % at L1 and −30 % at L2 (stated); path ≤ 0.5 % |
| LV-5 | Mass wake: 100 rigs asleep, all woken on one step | That frame ≤ 9 ms (B's worst) in the game-load harness; no frame > 16.7 ms |
| LV-6 | Promotion take-up: the largest machine L2 → L0 in an otherwise budget-full frame | Serial part ≤ 20 µs a transition; frame ≤ the scene's worst |
| LV-7 | B pickups and B fleet with LOD on, the anchor path of LV-1, game-load harness | Mean ≤ 6 ms, worst ≤ 9 ms, work ≤ 24 P-ms; **and** ≥ 6 rigs or ≥ 4 machines at LOD0 near the player throughout |
| LV-8 | F with LOD on, same harness | Mean ≤ 8, worst ≤ 12, no frame > 16.7 ms |
| LV-9 | Fatigue continuity across L0 → L2 → L0 under a road-excited load (LOD-15 extended) | Cycle count exact while at L0; at L2, accrued damage within the stated under-count band of the L0 twin; no Miner increment from the transition step |
| LV-10 | No magic: unwire a far rig's fuel or battery at L2 and at L3 | It stops at every tier within 1 s of its L0 twin |
| LV-11 | Network short-step cap: a chattering valve at LOD1 | Iterations a frame ≤ the cap; reported unconverged, not slow |

### 8.3 Numbered corrections to the design documents

**`lod.md`**
1. **§2 table, the CPU/vehicle column.** Replace with §1 here:
   - LOD0: rig 0.95–1.7 and machine 1.4–2.6 P-ms a frame at CP-1 (5.2–5.7 and 24–26 measured today);
   - LOD1: 0.30–0.38 × LOD0 (machines 0.75–0.9 × if the crux fails);
   - LOD2: 0.025–0.10 × LOD0.
2. **§2 headroom check** ("26.8 ms single-thread → 3.6 ms on 10 cores") is wrong twice: costs 10–40× low, and 10
   cores. Recomputed, 20 L0 + 180 L1 + 800 L2 come to about 140 P-ms, against about 40 P-ms in the game. A
   1,000-vehicle town needs L3 for nearly all on-road vehicles, L2 for only ~100–150, and 8–12 at L0.
3. **§3.3:**
   - "10,000 WU ≈ 1.0 ms on 10 cores" becomes work units in P-core µs calibrated from bench busy time.
   - `SIM_BUDGET_WU` becomes a saved constant per chip class and quality setting (~50,000 on the base M4).
   - Fixed loads are subtracted first.
   - The cap holds for the wake-able cost, or budget demotions are immediate.
   - The `WU₀` formula's hand constants are dropped; the tyres pre-validation already found a tyre ≈ a link.
4. **§3.1:** split pins into synchronous (contact, boarding, fault) and prepared (instrument, camera, flow view:
   ≥ 0.25 s attach covering the build). At most 4 hard pins.
5. **§3.2:** score in integers with `(score, SimEntityId)` order. The anchor is the player's body, and the camera's
   direction and zoom are recorded quantised inputs.
6. **§4.1:**
   - take-ups run inside the cluster's own task in parallel, with ≤ 20 µs serial registration;
   - a single take-up larger than `MAX_TRANSITION_WU` may start in an empty frame;
   - urgent promotions are only ever L1 → L0 (the guard ring lies inside the L1 band).
7. **§5.2's L1–L5 "Total Sim" figures** have no basis. Replace them with work and chain targets in the game frame,
   once measured.
8. **§8.3 Q1:** "up to 24 LOD0 vehicles guaranteed within 120 m" becomes "at most 4 hard pins, then LOD0 by priority
   within the budget: ~8–12 pickup-class or 5–10 machine-class in a dense scene".

**`lod-mechanical.md`**

9. **§2 and §7.3:** L1 requires material-stiffness contact rows. With the soft step a wheel's sag changes 12 mm at
   240 → 60 Hz.
10. **§3.2:** replace the "2 g / 50 % of yield" skip with damage-wear's conservative screen. Fatigue continues from
    reduced loads.
11. **§4.2:** "996 → ~40 links, ~20×" does not apply to working machines. The B bench's valves are active 74 % of the
    time, and folding saves about 10–25 % (the carrier's suspension on outriggers, the jacks).
12. **§5.1:** drop the archetype table. Use the generic reduced tree:
    - fold what is held;
    - keep every moving function as 1 DOF on its circuit's Norton line;
    - keep wheel travel and spin as states;
    - coarse-grain ropes and chains.
13. **§5.2 item 2:** folding unsprung mass misses bounce by −3.5 % and pitch by −5.8 % (LOD-02 allows 1.5 %). Keep
    each wheel's travel as a 1-DOF state with its unsprung mass, as `ReducedWheelStrut` already stores.
14. **§7.1:** the phase key is the persistent `SimEntityId`, never `island_root_id`, because body indices change on
    promotion.
15. **§7.3, add two rows:**
    - Spike R's geometric-stiffness microstep bound and the joint-turn limit scale with `h`, so islands with slung
      loads or whipping chains save little at L1;
    - K5's axisymmetric spin exclusion is a precondition.
16. **§9 LOD-03:** add the stated ride-amplitude loss (−9 % at L1, −20 % at L2) and the energy-step bound per switch.

**`lod-networks.md`**

17. **§3:** Kron reduction of linear interiors and series collapse are core behaviour at every tier (network-solvers'
    stage-1 item 5), not an LOD1 feature.
18. **§4:** Ward equivalents are linearisations. They are invalidated by every switch, and B pickups toggles a circuit
    every step. Below ~2,000 nodes, run the real network at the cluster's rate; Ward only with a validity band, for
    large steady far networks.
19. **§5:**
    - Add the per-step and per-frame short-step cap as a precondition.
    - The quasi-static-chamber crux test decides whether moving hydraulics may leave 240 Hz.

**`lod-systems.md`**

20. **§2.3:** remove `Ḋ_nom(load_class)` (wear on a timer). Accrue damage from the reduced model's loads with the
    structure's own modal amplification, and state the 6–11× quasi-static under-count; or freeze and say so.
21. **§1, terrain row:** far vehicles get one lumped Bekker sample per wheel on the macro soil state.
22. **§3:** L3 path-holding only for vehicles with an active driver on that route. Driverless or rolling vehicles stay
    at L2 or asleep.
23. **§2.4:** the person's LOD2 is a dynamic capsule driven by its own gait force, not a kinematic one.

**`consistency.md` §3.1 and `PLAN.md` §17.3**

24. B and F are standalone scenes; the G1 shared-frame rows cannot hold 100 vehicles at full detail. Define B and F's
    end-of-Phase-1 gate as:
    - LOD on;
    - a scripted anchor path (LV-1's);
    - the background-load harness;
    - reporting work, chain and the tier-history hash at 1 and 10 threads.

---

## 9. References

- Dörfler, F. and Bullo, F. (2013). Kron reduction of graphs with applications to electrical networks. *IEEE Trans.
  Circuits and Systems I* 60(1), 150–163.
- EN 1993-1-9:2005. *Eurocode 3: Design of steel structures — Part 1-9: Fatigue.* CEN.
- Erleben, K. (2007). Velocity-based shock propagation for multibody dynamics animation. *ACM Trans. Graph.* 26(2).
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms.* Springer.
- Gear, C. W. and Wells, D. R. (1984). Multirate linear multistep methods. *BIT* 24(4), 484–502.
- Gillespie, T. D. (1992). *Fundamentals of Vehicle Dynamics.* SAE International, ch. 5.
- Graham, R. L. (1969). Bounds on multiprocessing timing anomalies. *SIAM J. Appl. Math.* 17(2), 416–429.
- Guendelman, E., Bridson, R. and Fedkiw, R. (2003). Nonconvex rigid bodies with stacking. *ACM Trans. Graph.* 22(3).
- Guyan, R. J. (1965). Reduction of stiffness and mass matrices. *AIAA Journal* 3(2), 380.
- Hairer, E. and Wanner, G. (1996). *Solving Ordinary Differential Equations II: Stiff and Differential-Algebraic
  Problems*, 2nd ed. Springer. (Backward Euler's damping, used in §3.3.)
- Kokotović, P., Khalil, H. K. and O'Reilly, J. (1986). *Singular Perturbation Methods in Control.* Academic Press.
- Kron, G. (1939). *Tensor Analysis of Networks.* Wiley.
- Nagel, L. W. (1975). *SPICE2.* Memorandum ERL-M520, UC Berkeley.
- Redon, S., Galoppo, N. and Lin, M. C. (2005). Adaptive dynamics of articulated bodies. *ACM Trans. Graph.* 24(3),
  936–945.
- Treiber, M., Hennecke, A. and Helbing, D. (2000). Congested traffic states in empirical observations and microscopic
  simulations. *Phys. Rev. E* 62(2), 1805–1824.
- Ward, J. B. (1949). Equivalent circuits for power-flow studies. *Trans. AIEE* 68(1), 373–382.

**Reproduced from memory, to verify before use as reference data:** the half-car's light-truck parameters
(`transitions.py`). Nothing else here is reference data: every other number is traced to a measurement or a stated
assumption in `costs.py`.
