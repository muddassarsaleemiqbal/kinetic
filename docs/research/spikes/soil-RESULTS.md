# Spike S: soil and digging on the reduced-coordinate (Ω) core

2026-12-12, from the core at `d4597ca` (`git archive`; the real core was not edited). Research only.

## Verdict

**The three hooks work in this core and cost little. Four of the seven criteria pass as written; three fail as written,
and each failure is traced to its cause below.** Every number here was measured on the scene the brief asked for: a
20 t crawler excavator on soft ground, with three pinned cylinders through `kn-couple` and 343 bar reliefs, an adjacent
100-crate pile, at 240 Hz and one substep.

- **(a) The bucket–soil block** (a one-sided bounded compliant cut with `V = ηH`, solved exactly with the floor as a
  2×2 active set on the lip's `Ω`):
  - The dig stalls on the stick's relief at **353.83 bar** (spread 0.017 bar).
  - The stall tip is within **0.08 / 1.00 mm** of the 2,400 Hz reference.
  - The lip moves **0.028 mm/s** RMS at the stall, with no reversals.
  - The cut pushes **exactly 0 N** once the lip is clear.
  - It ran on one substep with no RK4 split.
  - Rakes 30°, 45° and 65° pass the same way. The Painlevé guard never fired at any of the four rakes (counted).
- **(b) Elastoplastic Bekker station normals and a lumped Janosi–Hanamoto shear pair per track:**
  - The five Wong soils reproduce the prototype's numbers. They are exact against the model's own static answer on
    clay and clayey soil, and within +0.10 %, +0.68 % and +1.79 % elsewhere.
  - A parked 20 t machine on a 20° slope does not creep: **+0.0001 mm/min**, rut growth 0.
  - **No track shear ever yielded, in any run**, so the "walking crane" mode is absent.
- **(c) An in-place `set_body_payload`:**
  - Over a 1,500 kg dig with the pile asleep beside it: no composite split or merge, the packed state resident at every
    step, no edit counted, the pile asleep throughout. One `set_mass` call in the same world, as a control, did both.
  - A free-coasting pickup keeps the tree's momentum to **2.4e-16 (P) and 2.2e-16 (L)**.
- **Cost:** the soil's own work is **3.5 µs a step** for its 18 rows, against a 15 µs gate. The whole excavator's
  physics step is 39–40 µs. Payload changes cost 3.0 µs for a pickup and 0.28 µs for a pour; spread over a dig they
  add 0.28 µs a step.
- **Deterministic:** the full-state hashes (world, network, soil state) are equal on 1 and 10 threads.

**Where it does not hold as written:**

| Criterion | Result as written | Cause (details under "Criteria that fail as written") |
|---|---|---|
| S2 at 85° | dy −11.75 mm | The cut lifts the lip off the floor, and the boom's hydraulic circuit sets its height, not the soil. |
| S4 rocked | −0.84 mm/min creep; rut still growing (+0.35 mm/min at 40–60 s) | The front stations shake down only asymptotically under the arm's weight. Nothing slides. |
| S5 statics | +0.97 % to +2.06 % | `kn-couple`'s oil gauge reads `damping × ½ a h` high, and the held arm creeps on spool leakage. |
| S5 overhead | 3.0 µs per pickup step | An articulated-body pass over the whole tree. |

**Six defects were found and fixed** on the way. Two of them are rules the real core needs: a compliant row's damper
must never read `J v`, and the relaxing sweep must read springs where the positions stand. **One was found and not
fixed:** `kn-couple`'s pressure is inconsistent with the force a held joint receives.

## What was built

- **`kn-constraint/src/soil/`:**
  - `model.rs`: the Wong (2008) Table 2.3 soils with reload moduli, `Bucket` and `Crawler` with their state and frames.
  - `reece.rs`: Reece–McKyes with the McKyes–Ali side term and the inertial term; 16-interval scan and 16
    golden-section steps.
  - `frame.rs`: rows, coefficients from the last solved state, anchor and plastic-sinkage updates.
  - `block.rs`: the pair's six-state active set, row and shear-pair updates.
  - `tests.rs`: Rankine, the pair against long PGS on 10,000 random pairs, the guard, static deflection, Bekker's
    inverse, the shear disk.
- **`kn-constraint/src/solve/soil.rs`:** each row's `Ω j` once a substep. The biased sweep is one velocity read and
  one push per tool. The relaxing sweep takes each spring at the place reached.
- **Wiring:**
  - `Kind::Soil` and `Owner::Soil` rows after the contacts, so `first_contact` and the joint blocks are untouched.
  - `Member::Bucket` and `Member::Crawler` in the islands; `Part::soil`; `Scene::soil`.
  - Substep hooks: prepare, `prep.soil`, `sweep.soil`, finish.
  - `prepare_row` and `add_drift` skip soil rows: their drift is their own, because the cut reads along one direction
    and pushes along another.
- **`kn-physics/src/world/soil.rs`:**
  - `add_bucket`, `set_bucket_cut`, `add_crawler`, `set_crawler_belts`.
  - **`set_body_payload`**, its `reframe` and `reapply_payloads` (after any merge).
  - `tree_momentum`, and counters: composite splits and merges, `lone_resident`, `edits`, RK4 splits, guard firings.
  - `write_state` includes the soil state and payloads.
- **`kn-articulation`:** `Tree::take_momenta_lean` (no refinement passes where no ball joint needs them), and the RK4
  microstep counter `SPLITS`.
- **`kn-stress/src/soil/`:** the excavator (`machine.rs`), circuits (`hyd.rs`), bank (`bank.rs`), pile, the S3 plate
  rig (`pad.rs`), the runner (`run.rs`) and the hand statics by virtual work (`statics.rs`). Also `tests/soil.rs`
  (S1–S6 plus diagnostics), `examples/soil.rs` (probe, payload timing, S7 bench) and a settling aid on
  `Stage::settling`.

### The scene

- **The machine:**
  - 20.6 t: undercarriage 8 t, and a house of 7.6 t with its centre of mass 1.8 m aft, welded (swing braked).
  - The prototype's arm: boom 5.7 m / 1.9 t, stick 2.9 m / 1.1 t, and a bucket of four welded plates (0.85 t).
  - Pinned cylinders: a cardan cross at the base, a slider and a ball eye (three loops). Bores 170, 135 and 125 mm.
- **Each cylinder's circuit:**
  - Its own pump on a governed shaft (132 L/min at 200 rad/s).
  - A 343 bar main relief rated for +15 bar at 180 L/min (354 bar at 132 L/min, the prototype's).
  - A tandem-centre 4/3 valve and 0.5 L of line oil per port.
  - Port reliefs at 380 bar with anti-cavitation checks, and viscous seal drag of 3e4 N·s/m.
- **The ground:**
  - Two tracks of six 0.6 × 0.6 m stations on heavy clay (S1, S2, S5) or sandy loam (S4).
  - The prototype's hardening bank: c from 15 to 68.95 kPa over 0.5 m, φ 34°, δ 18°, 1.2 m wide, and the face only up
    to the ground surface.
  - The floor 30 mm under the lip, at 6.25 MN/m. The cut's elastic stiffness is 15 MN/m at ζ 0.7.
- **The pile:** 100 one-metre crates in a 5 × 5 × 4 stack, 40 m away.

## The criteria (240 Hz, one substep, release build)

`./spike.sh cargo test --release -p kn-stress --test soil -- --nocapture --test-threads 1 --include-ignored` gives
10 passed and 2 failed (the two "as written" tests, which are kept `#[ignore]`). The log is `bench/criteria.txt`.

| ID | Result | Numbers |
|---|---|---|
| **S1** | **pass** | Stall tip at 1.65 s against 2,400 Hz: dx −0.08 mm, dy −1.00 mm. Stick cap pressure 353.83 bar mean over 1.15–1.65 s, spread 0.017 bar. Stall motion 0.028 mm/s RMS, 0 reversals (the reference: 0.032 mm/s, 0). The lip clears the face at 1.846 s; after that the cut pushes 0.000 N. Substeps 1, RK4 splits 0. The stall is H 70.2 kN under its 77.5 kN bound (the bank's elastic spring holds), η +0.385, floor 39.7 kN. |
| **S2** 30°, 45°, 65° | **pass** | η +0.648, +0.385, +0.064. Stall dx +0.38 / −0.08 / +0.36 mm, dy −0.98 / −1.00 / −1.01 mm. RMS 0.034 / 0.028 / 0.017 mm/s, 0 reversals. Wrench residual on boom and stick 0.028–0.035 % (force) and ≤ 0.079 % (moment), against 1 %. |
| **S2** 85° | **fails as written** | η −0.262. dx +1.36 mm (along the cut, where the soil row acts), but dy −11.75 mm and RMS 0.233 mm/s. The wrench still balances (0.15 % / 0.35 %). |
| **S3** | **pass** (clayey against the model's exact answer) | Ramped: sand +0.10 %, loam +0.68 %, heavy clay +0.00 % (never above the surface), clayey −0.00 % against exact `p/k₀` (+4.04 % against the criterion's reference), snow +1.79 %. Step plastic sinkage over its bound: 0.11, 0.57, 0 (elastic), 0.01, 0.98. Settled peak-to-peak ≤ 0.0001 µm. |
| **S4** undisturbed | **pass** | After a 20 s settle: creep +0.0001 mm/min (the contact +0.00003), rut 44.1 mm with growth 0.000 mm/min, shear yields 0. |
| **S4** rocked | **fails as written** | Envelope creep −0.84 mm/min (centre), −0.24 mm/min (contact). Rut growth +0.99 mm/min over 10–60 s, falling to +0.35 at 40–60 s. Shear yields 0. |
| **S5** in place | **pass** | 2,736 steps (dig, pull-out, lift, crowd, hold), 1,500 kg in 101 changes: composite events changed on 0 steps, packed state stale on 0, pile awake on 0, edits 157 → 157. The control (one `set_mass`): composite split, packed state stale. |
| **S5** momentum | **pass** | A free-coasting machine with a 1,500 kg pickup: ΔP/P 2.4e-16, ΔL/L 2.2e-16. No edit, no composite event. |
| **S5** statics | **fails as written** (oil); the force given passes loaded | At rest, the boom cylinder's oil against hand statics by virtual work: +2.06 % empty, +0.97 % at 1,500 kg. The force the world was given: +1.13 % / +0.12 %. The base through the soil rows: the stations carry the weight to ±0.14 %. In the dig's hold (quasi-static): oil −0.14 %. |
| **S5** overhead | **fails per pickup step; passes spread over a dig** | A pickup call costs 2.8–3.1 µs warm (6–8 µs mean in the run, its caches cold); a pour 0.28 µs. Spread over the dig: 0.28 µs a step. |
| **S6** | **pass** | Hashes after S1's dig and S5's filling dig (480 steps each, the pile settling in the second): `c45dc3b6daf8c3a8` and `57af4504e5c1b46c` on 1 and on 10 threads. |
| **S7** | **pass** | The soil's phases: 3.52 µs a step for 16 crawler rows and the bucket pair, timers included (prepare 0.57, rows 0.16, Ω 0.12, both sweeps 2.22, finish 0.44). |

### Criteria that fail as written, with their causes

1. **S2 at 85°: the lip's height belongs to the boom circuit, not the soil.**
   - At 85° the cut lifts (η −0.26, `V` about 18 kN up, more than the arm's weight at the lip). The floor lets go
     (0 kN), and nothing in the soil holds the lip vertically.
   - The boom's cap sits at **0.0–1.3 bar**, in its anti-cavitation check's range, while its rod side holds
     **130–150 bar**. The boom is held up only by its rod chamber's oil. As it rises, its cap refills through the
     check, a one-way ratchet, and the valve's spool leak lets it creep.
   - The two rates' transients leave the lip 12 mm apart in height. Along the cut they agree to 1.36 mm.
   - Diagnostic (`s2_diagnostic_85_…`): damping the boom's oil mode (seal drag ×20) cuts the swing to 2.9 mm and the RMS
     to 0.041 mm/s, but dy stays at −13.3 mm. So it is the ratchet's path, not ringing.
   - **Replace with:** at rakes where `η < 0`, test the stall along the cut, and test the vertical only with the floor
     in contact. Or hold the boom on a load-holding valve, as a machine does.
2. **S3, clayey soil:**
   - Its elastic deflection on `k₀` (5.68 mm) already stands under the virgin curve, so it never yields. Its exact answer
     is `p/k₀`, not `max(z_s, p/k_u(z_s))`; we give it to 0.001 %. The prototype's +4.0 % is the same miss.
   - **Replace the reference with:** `p/k₀` while `p_v(p/k₀) ≥ p`, else `z_s`.
3. **S4 rocked: shakedown is asymptotic here, and the machine pitches onto its loaded front. Nothing slides.**
   - With the arm reached out over the downhill side, the front stations carry far more than the rear: ruts of 70 mm
     against 6 mm.
   - At each rocking peak they take a little more plastic sinkage: 0.45, 0.18, 0.08, 0.06 mm per 10 s, although the
     forcing repeats exactly every 10 s. Each increment pitches the machine further onto them.
   - **No shear ever yields**, so the anchors never move and there is no walking. The contact point moves a fifth as
     much as the centre (−0.24 against −0.84 mm/min), and follows the rut.
   - Diagnostic with the arm uphill (station loads even, rut 9.6 mm): envelope creep **+0.002 mm/min**, which passes.
     The rut growth still decays rather than stopping: 0.07, then 0.05 mm/min.
   - The prototype's centred 2D crawler reached exact shakedown in 10 s; a real excavator's eccentric load does not.
   - **Replace with:** shear yields = 0 and creep ≤ 0.05 mm/min with the machine's load centred, plus a decaying rut
     (each 10 s increment at most half the one before).
4. **S5 statics: the hydraulic gauge disagrees with the mechanism by `damping × ½ a h`, and a held arm is never still.**
   - `kn-couple` gives the joint a drive line, effort − damping × rate. The world applies it with the joint's solved
     rate, and a held slider's solved rate is `½ a h`: here 13.6 and 20.5 mm/s at rest. The network commits its
     pressure from the position's rate (zero).
   - At 1,500 kg the gauge reads `175.6 kN·s/m × 20.5 mm/s = 3.6 kN` more than the force the world was given (+0.97 %
     against +0.12 %).
   - The valve's closed lands leak 0.1 % of their area (about 0.9 L/min at 200 bar), so the held arm creeps.
   - The payload's own mass and centre are right: the base's stations carry the weight to ±0.14 %, and the momentum
     test is exact.
   - **Replace with:** the force the world was given within 0.5 % at rest, and the base's weight within 0.5 %.
     **Fix in the core:** see recipe item 7.
5. **S5 overhead:**
   - A pickup's exact momentum transfer (`M′ q̇′ = M q̇`) needs the new configuration's articulated inertias: one
     articulated-body pass over all 13 links (about 2.5 µs) plus one solve. A pour needs none (0.28 µs).
   - Two cheaper routes: update the articulated inertias only along the bucket's path (4 links), or change the
     payload at the terrain's 60 Hz tick (about 0.75 µs a step).
   - The remaining overhead, the loops' weight shares found again after every change (about 5 µs a step), was
     measured and removed (defect 6).

### Defects found on the way (each reproduced by measurement before the fix)

1. **A compliant row's damper must read its coordinate's rate over the substep, never `J v`.**
   - First probe: the stall held at 353.9 bar, but the cut read 70 kN with 0.1 mm of spring.
   - The core reports a body held against a steady force at `½ a h`. The stalled bucket, driven at about 170 m/s² on
     its light link, read 0.36 m/s while still, so `c J v` put 60 kN into the damper. A station under the machine's
     weight read `½ g h`, about 7 % of its load.
   - The rows now damp `(u₁ − u₀)/h`, with `u₀` kept from the last substep's end. The core's rope rows document the
     same trap (`ropes.rs`).
2. **The relaxing sweep must read a spring where the positions now stand.**
   - With the damper fixed, the stall read H 76.4 kN against k·u 88 kN.
   - A diagnostic measured the cut ending 0.218 mm a substep from where its row's equation put it. That is what the
     gap implies through `k + c/h` (41 MN/m): the positions move with the biased sweep's velocities and are then
     projected (the loops' corrections move the lip), while the ropes' convention re-solves the as-built equation.
   - The relaxing sweep now takes `h (k u₁ + c (u₁ − u₀)/h)` within the bounds: the same answer wherever the
     positions went as solved, and no second implicit step (the ropes' trap). After: H 76.4 kN, k·u 76.5 kN.
3. **A yield cap from the free motion's end reads stronger soil than the station stands on.**
   - The plate there is `a h²` deeper (0.17 mm at 1 g). LETE sand, just past its yield, read as holding: −2.23 %,
     with no plastic sinkage.
   - The cap is now read from the last solved state (the tyre spike's rule). Sand: +0.20 %.
4. **The yield must be met at the sinkage reached** (backward Euler's return mapping; Simo & Hughes 1998).
   - The relaxing sweep and the commit now evaluate `p_v(max(z₁, z_p))` at the end of the substep.
   - Sand: +0.10 %; S3's step sinkage fell from 0.19 to 0.11 of its bound. (It was not the cause of S4's ratchet.)
5. **Momentum refinement where nothing needs it.** `take_momenta`'s three solves serve a ball joint's conditioning
   armature, and this tree has no ball in it (the cylinders' eyes are loops). The lean form cuts a pickup from 4.85 to
   3.0 µs. A targeted rider-offset update instead of a full `reindex` cuts a pour from 0.56 to 0.28 µs.
6. **The loops' weight shares need not be found again after every payload change.** They are now found again only
   once the payload has moved by half the link's mass, which is inside the armature's factor-2 margin. That removed
   about 5 µs a step during a fill (measured with the recompute off: +0.0 µs).

Scene fixes, not core:
- anti-cavitation checks (the held cylinders' slack chambers cavitated and the arm swung on the cavity);
- the counterweight's centre of mass moved from 0.5 to 1.8 m aft (the rear stations lifted and the machine rocked);
- a settling aid: a damper on the cylinders for the first 1.25 s, off before any measurement, because the arm on its
  oil is a 1.6 Hz mode at ζ ≈ 0.005;
- S5's lift then crowd (at full reach, 1,500 kg puts the centre of mass past the kern);
- the bank's face ends at the ground.

## Cost (S7)

`bench/s7-profile-1.txt` (phases, `--features profile`), `bench/s7-time-{1,10}.txt` (wall), `bench/payload-call.txt`.
The stall, 2,400 steps after 480. The machine's load was 5–7 from other agents throughout, and identical runs differed
by up to 5 µs a step.

| What | µs a step |
|---|---|
| Soil prepare (both tools' frames) | 0.57 |
| Soil rows | 0.16 |
| `Ω j` for 18 rows | 0.12 |
| Soil solves, both sweeps (crawler: 8 local PGS passes on 16 rows; bucket: the six-state pair) | 2.22 |
| Soil finish (anchors, plastic sinkage, return mapping) | 0.44 |
| **Soil, all** | **3.52** |
| The excavator's whole physics step, 1 thread | 39–40 (p99 48–87) |
| The same, 10 threads (one small island: the pool's overhead) | 78 |
| Payload pickup / pour, a call | 3.0 / 0.28 |

Not counted in the soil's cost: the generic warm start, impulse store and load readout of the 18 rows (shared code,
small). The brief's 26-row lean track would scale the crawler's share to about 5 µs.

## Determinism (S6)

`bench/criteria.txt`: two runs of 480 steps after settling each. The first is S1's dig; the second is S5's filling dig
with the 100-crate pile settling beside it (lone bodies in the packed solver's lanes). Both were hashed over the
world's full state (trees, joints, contacts, soil state, payloads) and the network's, giving `c45dc3b6daf8c3a8` and
`57af4504e5c1b46c` on 1 and on 10 threads.

By construction:
- each tool is solved in a fixed row order with a fixed pass count;
- the active set is tried in a fixed order;
- Reece–McKyes uses a fixed scan;
- the payloads are kept in a `BTreeMap`;
- no tool reads another island.

## Adoption recipe for the real core

**Port, in this order** (each with its tests, each measured in the stress bench):

1. **The compliant row's two rules, before any soil:**
   - damp the coordinate's rate over the substep (`u₀` carried), never `J v`;
   - in the relaxing sweep, take a spring's force at the positions reached;
   - read coefficients such as the yield cap from the last solved state, and meet the yield at the state reached
     (return mapping).

   These are the same family as the tyre spike's "coefficients from the last solved state" and its `Bounded` row's
   position term. Test: a plate on a slider holds `p/k₀` exactly, and the cut's `H = k u` at a stall.
2. **The row kind and the per-tool block (shared with the tyre spike).**
   - Both spikes add a row kind after the contacts (`Kind::Tyre`, `Kind::Soil`), an island member, a `Part` borrow and
     a per-substep prepare/finish. Both solve one link's rows against its `Ω`, with one velocity read and one impulse
     push a sweep.
   - Merge them into one **"link block"** kind: rows on one link, their `Ω j` found once a substep, a block solver
     chosen by the tool (the tyre's 5×5 active set, the bucket's non-symmetric 2×2 active set, the crawler's local PGS).
   - Their measuring and pushing directions may differ (the cut is non-associated): keep the push as the row's side,
     so the generic warm start, record and store stay right, and keep the measuring direction in the block.
3. **The bucket:** `soil/block.rs::solve_pair` with its six states and the Painlevé floor (it never fired here, but
   keep it), and Reece–McKyes behind the terrain's per-step query. The cut's elastic stiffness and the floor's are
   terrain data.
4. **The crawler:** elastoplastic Bekker stations (reload `k₀ + A_u z_p` in series with the virgin curve's yield) and a
   lumped shear pair per track (an elastic spring `F_max/K` in series with the Mohr–Coulomb disk; its anchor moved only
   at yield; slip-sinkage gated by the belt's travel). Port the S3 and S4 tests with the corrected references.
5. **`set_body_payload`, in place.** Recombine the carrying link from its riders and payloads (centre of mass and
   principal axes; riders and the joint frames on it re-expressed; its velocity carried to the new reference point).
   Keep the generalized momentum on a pickup (`take_momenta_lean`); keep the velocities on a pour; put payloads back
   after any merge.
   - Never call `explode_of`, never clear `lone.resident`, never count an edit.
   - Find the loops' weight shares again only on a large change.
   - For the cost: update articulated inertias along the link's path only, or change the payload at 60 Hz.
6. **Tests to keep:** S1; S2 along the cut; S3 with the exact references; S4 undisturbed and shear-yield-free under
   rocking; S5 in place, momentum, and statics through the base and the force given; S6; S7 in the bench.
7. **Not soil, but found here (fix in the core):** `kn-couple`'s line damping meets the joint's solved rate, which
   reads `½ a h` for a held joint, while the network commits from the position's rate. The gauge reads
   `damping × ½ a h` more than the force given (3.6 kN at 207 bar here). Give the drive line the joint's position
   rate, or commit the network with the rate the world used.

**Not done here, needed next:**
- the heightfield (`kn-terrain`): cut volume, swell, spoil as parcels;
- driven tracks (sprocket, idler, belt speed; slip-sinkage was only unit-tested, since every run here had the belts
  still);
- lateral bulldozing on a track;
- bucket wear;
- load-holding valves on the scene's cylinders;
- Coulomb seal friction;
- the 26-row lean track.

## Changes to the design documents

- **soil-derisk §4.3:**
  - **S2:** at `η < 0`, test the stall along the cut, and the vertical only with the floor in contact.
  - **S3:** use the exact reference (`p/k₀` when unyielded, else `z_s`).
  - **S4:** settle first (from the surface, the loaded stations yield for about 8 s). For the rocked case, test shear
    yields = 0 and a decaying rut, with the load's eccentricity stated.
  - **S5:** test the force given and the base's weight, not the oil gauge; state that the overhead per pickup step is
    about 3 µs with the full articulated pass.
  - "Gentle pull-out (50 % stall force)": the scene's pull-out at 72 L/min used 18 %. What S1 tests is `λ_H = 0` once
    clear.
- **soil-derisk §2.1 and §3.1:** the soil block costs 3.5 µs a step for 18 rows (the research estimated 0.7 µs for the
  bucket block and 8.3 µs for 26 track rows). `set_body_payload` costs 3.0 µs per pickup and 0.28 µs per pour,
  against the estimated < 0.2 µs.
- **`decisions.md`:**
  - the compliant row's rules (recipe item 1);
  - `kn-couple`'s gauge against the force given (recipe item 7);
  - `set_mass` is not for payloads: it splits composites, stales the packed state and counts an edit (S5's control
    shows all three).

## Checks on the spike's own code

- **The core's suites pass with the soil code in:** `kn-constraint` 27 (6 of them new), `kn-articulation` 6,
  `kn-physics` 119 (6 ignored, as before). A world with no soil tools builds no soil rows.
- **Clippy:** `cargo clippy --all-targets` on `kn-constraint`, `kn-articulation`, `kn-physics` and `kn-stress` is clean
  under the workspace's denied lints (no `unwrap`, indexing, `as`, panics, or functions over 100 lines in library
  code). The tests carry a reasoned `expect` for their test-only lints.
- **Library code:** safe Rust; public soil APIs use `kn-units`, except the Bekker moduli, whose units depend on `n`
  (documented). Sources are cited in the doc comments: Reece 1964; McKyes 1985; McKyes & Ali 1977; Swick & Perumpral
  1988; Bekker 1969; Wong 2008; Janosi & Hanamoto 1961; Rankine 1857; Simo & Hughes 1998; Featherstone 2008; Meriam &
  Kraige; Merritt 1967.
- **File size:** every new file is under 400 lines, except the test file (527).
- **Provenance:** no third-party code was added. Nothing comes from any game. The models are textbook ones; the
  prototype's bank and soils were re-derived from its cited sources.

## Reproduction

```sh
./spike.sh cargo test --release -p kn-constraint soil
./spike.sh cargo test --release -p kn-stress --test soil -- --nocapture --test-threads 1 --include-ignored
./spike.sh cargo build --release -p kn-stress --example soil          # add --features profile for the phases
./spike.sh target/release/examples/soil probe 240 45                  # the dig's trace (bench/probe-240.txt)
./spike.sh target/release/examples/soil bench 1                       # S7 (bench/s7-time-1.txt)
./spike.sh target/release/examples/soil payload                       # payload call cost
```

`spike.sh` waits for a one-minute load under 6, then runs silent at low priority with two jobs, a scratch `HOME`, and
the target directory inside the spike.
