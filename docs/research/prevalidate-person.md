# Pre-validation: the person's body (Phase 1i)

Research only, 2026-12-12. No product code was written and nothing was built. The prototypes are in
`prevalidate-person/` (Python 3.9 and NumPy). Each runs in under 20 s with
`env -u HOME nice -n 10 /usr/bin/python3 <file>`, and its output is saved beside it as `<file>.out`.

**Every number here is an estimate.** The estimates come from operation counts priced with Spike R's measured costs,
from NumPy timings, and from 1-D and 2-D Python models. None was measured in the real core. Treat each as a hypothesis
until `kn-stress` measures it. Where I give reference data **from memory**, I say so; it must be checked against the
source before it becomes a test tolerance.

Designs reviewed (in `kinetic-rebuild/docs/`):
- `design/person.md`, `design/person-body-balance.md`, `design/person-motion-interaction.md` and
  `design/person-physiology-camera.md`;
- `design/consistency.md`, `design/lod.md` and `design/README.md`;
- `PLAN.md` §17, §17.6, §17.6a and §25, `fidelity.md`, and `decisions.md` §12–§25.

Other inputs:
- the core crates `kn-physics`, `kn-articulation`, `kn-constraint`, `kn-contact` and `kn-geom`, read only;
- `SYNTHESIS.md`, `spikes/reduced/RESULTS.md`, `kernels-and-fleets.md` and `digging-bar-2026-12.md`;
- `prevalidate-terrain-digging.md` and `prevalidate-tyres-tracks.md`.

| Prototype | What it checks |
|---|---|
| `p1_push_recovery.py` | Capture-point push recovery: feet in place, the hip strategy, multi-step recovery, lean-and-release against published human data, and walk start and stop times |
| `p2_platform.py` | Standing on a platform accelerating at 2 m/s² (step onset, and jerks of 20, 5 and 2 m/s³), deck sway, ice, and a one-step contact spike, under five controllers |
| `p3_coupling.py` | Coupling a person to a heavy machine one way with a one-step lag, against the exact two-way solve, for effective-mass ratios from 1 to 625 and structure frequencies of 0.5–8 Hz |
| `p4_impact_severity.py` | Whether the solver's head acceleration can drive `HIC_15`, and so the clinic decision |
| `p5_camera.py` | The first-person camera's 1.8 Hz band split against walking bob and sway, and the lag on a step-up |
| `p6_costs.py` | Cost per person by activity, priced from Spike R, and the cost of each scene with and without level of detail |
| `p7_physio.py` | The design's Pandolf examples, its sprint figure, and what its critical power does to ordinary play |

---

## Verdict

The design chooses the right family of models, and its cost figures are far less optimistic than the other areas'.
The models are a reduced-coordinate 15-link body, a capture-point (LIPM/ICP) balance law with Jacobian-transpose leg
torques, implicit joint drives, bounded grasp rows and a four-tier crowd LOD. The controller's arithmetic is a few
microseconds. The physical body is about **27–31 µs a step** for a walking, climbing or seated person, and **42–70 µs**
while running or falling (estimates). A player plus 8 NPC workers costs about **0.2 ms of wall time a frame**, provided
every person is an island of their own.

That proviso is the trap, and it is not in the design:
- In the core, any contact that pushes and any coupling joins two trees into one island (`kn-physics`
  `world/islands.rs`), and an island runs on one core.
- A worker standing on, climbing or gripping a crane therefore joins the crane's island. Each adds about
  **0.12–0.14 ms a frame to the crane's serial chain**. Scene A's budget for that chain is 1 ms. Twenty workers add
  2.8 ms.
- A seated operator rides on the seat's suspended mass, which is lighter than the operator, so that coupling must stay
  two-way. Each operated vehicle carries a full 15-link body in its island.

The fix is a **one-way, staggered coupling** whenever the support's effective mass at the touched point is at least 20
times the person's:
- The machine steps first, with the person's last impulse applied to it.
- The person then steps against the machine as a kinematic support.
- `p3_coupling.py` shows it stable and within 1 % of the exact bounce frequency down to a ratio of 20. It adds at most
  0.4 % damping at 8 Hz. It fails only near a ratio of 1.

The seated operator needs a **reduced seated body** inside the vehicle's island, with controls worked as bounded
drives on the controls' own joints.

The design also claims "zero new core solver primitives". In fact the core lacks seven things the person needs (§4.1).

On feel, two findings:
- **Responsiveness.** A real body cannot reach walking speed in the 0.1–0.2 s that games usually use. The prototype
  needs about 0.85 s even with a quick first step, which matches human gait-initiation data. It can start visibly in one
  step and stop within one step, and the camera must not add lag. Whether "responsive" may bend physics is an owner
  question (§7).
- **Moving platforms.** Standing on a platform accelerating at 2 m/s² works, and the lean is exactly 11.53°. Facing
  forward with feet together, any sudden onset needs one capture step, as it does for real passengers. The design's 25 Hz
  acceleration estimate turns a single-step contact spike (a bucket hitting rock) into a needless step. A 40 ms
  persistence gate removes it.

Four design figures are wrong:
1. The hip strategy adds 2.6–5.6 cm of capture margin, not 8–12 cm.
2. `HIC_15` from the solver's acceleration is surface-blind and step-dependent (4.6× between 240 and 960 Hz), so it
   cannot decide the clinic.
3. The camera's 1.8 Hz split leaks the walking bob at 1.3–1.5× the clamp.
4. A critical power of 480 W empties the reserve in 2.5 min at the default jog.

Two of the digging bar's asks are only partly covered: climbing terrain (spoil heaps, banks, out of trenches) and a hand
shovel. Both have small, physical designs that reuse the terrain model (§5).

---

## 1. Cost

### 1.1 Method

The prices come from Spike R's measured S1 (Apple M4, 240 Hz, 1 substep, 4 + 1 sweeps):

| Item | Price | Source |
|---|---|---|
| Free motion of a 1-DOF link, RK4 ABA + Ω | 0.78 µs a step | S1: 0.28 ms for 360 links |
| A solver row (prepare, 4 biased sweeps, 1 relaxing) | 0.318 µs a step | S1, as derived in `prevalidate-tyres-tracks.md` §1.1 |
| An exact contact-face block | +0.06 µs | Spike R, change 3 |
| Contact detection | ~0.27 µs a pair | S1: 0.08 ms |
| Parallel capacity | 5.1 P-core ms per wall ms | `kernels-and-fleets.md` §2.1 |

Two things are estimated rather than measured:
- **A ball joint's ABA cost against a hinge.** By operation count (Featherstone 2008, ch. 7) it is **1.71×**: 596
  against 349 multiply-adds a link.
- **Microsteps.** The core bounds a microstep at 0.05 rad of joint turn (`decisions.md` §2). At 240 Hz, a limb faster
  than 12 rad/s takes 2 microsteps.

The 15 links are 4 hinges (elbows, knees), 10 balls (lumbar, neck, shoulders, wrists, hips, ankles) and a free pelvis.
Uncertainty: the free-motion price is about ±40 %, and the rows ±30 %.

### 1.2 Per person, per 240 Hz step, full detail (LOD0)

| Activity | Free motion | Contact detection | Rows | Limits | Controller | **Total** | Per frame (×4) |
|---|---|---|---|---|---|---|---|
| Standing still | 17.2 | 0.8 | 7.8 (2 sole faces) | 0 | 2.5 | **28 µs** (20–40) | 0.11 ms |
| Walking | 17.2 | 0.6 | 5.0 | 0.5 | 3.5 | **27 µs** (19–38) | 0.11 ms |
| Running (2 microsteps) | 34.4 | 0.5 | 2.7 | 0.6 | 3.5 | **42 µs** (29–58) | 0.17 ms |
| Climbing a ladder (3-point) | 17.2 | 0.7 | 8.7 | 0.6 | 3.5 | **31 µs** | 0.12 ms |
| Seated, hands on controls | 17.2 | 1.1 | 9.5 | 0.5 | 2.5 | **31 µs** | 0.12 ms |
| Carrying 25 kg in two hands | 17.2 | 0.6 | 8.9 | 0.5 | 3.5 | **31 µs** | 0.12 ms |
| Falling, protective response (3 microsteps) | 51.7 | 2.0 | 13.4 | 1.2 | 2.0 | **70 µs** (50–105) | 0.28 ms |
| Reduced seated body (proposed, §4.3) | 1.2 | 0.3 | 2.5 | 0 | 0.5 | **~4.5 µs** | 0.02 ms |
| LOD1: one rigid body, LIPM | | | | | | **~3 µs** | 0.012 ms |

**The controller.**
- The 240 Hz arithmetic is about 1,400 flops: ICP and ZMP, the support frame, the CoM, the leg Jacobian transpose, 14
  drive targets, the support polygon and 8 boot samples. That is 0.6–1.1 µs.
- Foot and arm IK at 60 Hz average 0.9 µs a step.
- **Motion matching must not be brute force.** A 5-minute bank of 9,000 poses with 12 features costs 132 µs a search in
  NumPy (100–190 µs in scalar Rust). At 20 Hz that is **12 µs a step**: four times the whole controller, and a 40 µs
  burst on every 12th step. A bounding-volume tree over the features (Holden et al. 2020 report about 10×) brings it to
  about 0.3 µs a step. Spread NPC searches round-robin across steps.

**Against the design.**
- `person-body-balance.md` §5 puts LOD0 at about 60 µs a step: 24 µs of controller and 36 µs of tree. The estimate here
  is half that. The controller is about 8× cheaper than the design says, unless motion matching is brute force; the
  body costs about the same as the design's tree figure.
- `person.md` §9.2 (3) gives about 15 µs a person, which leaves out the body's physics.
- **Unlike the other areas, the per-person figures are not optimistic.** The error is in where the cost lands (§1.4).

### 1.3 Scenes, a 60 fps frame (`p6_costs.py` §5)

"Wall" assumes every person is an island of their own on the 10-core pool: work divided by 5.1.

| Scene | Work, P-core ms | Wall, ms | Design (person crates / total sim) |
|---|---|---|---|
| Player alone, walking | 0.11 | 0.02 | — |
| Player + 4 NPC workers (a site mix) | 0.57 | 0.11 | — |
| Player + 8 NPC workers | 1.02 | **0.20** | — |
| Player + 20 NPC workers | 2.38 | 0.47 | — |
| P1 as designed: 100 at LOD0 | 11.3 | 2.2 | 1.4 / 5.2: **plausible** |
| P1 with LOD: 10 at LOD0 + 90 at LOD1 | 2.2 | 0.43 | — |
| P3: 25 LOD0 + 75 LOD1 + 1,000 LOD2 | 4.7 | 0.93 | 0.9 / 3.0: about right |
| P5: 100 LOD0 + 1,000 LOD2 | 12.3 | 2.4 | 2.0 / 8.0: plausible |
| G1 shared frame: 6 LOD0 + 94 LOD1 + 1,000 LOD2 | 2.8 | **0.55** | People row 0.45 (`consistency.md` §3.1) |
| G1 shared frame: 12 LOD0 + 88 LOD1 + 1,000 LOD2 | 3.4 | 0.67 | People row 0.45 |

The "site mix" is 50 % walking, 20 % standing, 20 % carrying and 10 % climbing. LOD2 is about 2 µs an agent a 30 Hz
tick.

Reading the table:
- The shared G1 row of 0.45 ms holds about **4–6 people at full detail**, with the rest at LOD1 and LOD2. Either the row
  goes to about 0.6 ms, or the LOD0 radius is chosen by count: the player plus the nearest 4–6 people, or anyone
  touching the player's machines.
- **Idle NPCs must sleep.** Today "a joint drive keeps its island awake forever" (`SYNTHESIS.md` stage 1, item 6). An
  NPC standing idle would cost 28 µs a step indefinitely.
- **Small worlds get half the pool.** Worlds under 4,000 trees get half the threads (the same item). With dozens of
  30 µs person islands, that halves the parallel capacity assumed above.

### 1.4 People on machines: where the cost lands (`p6_costs.py` §6)

| Workers on one crane | Joined to its island (today's core) | One-way coupled (proposed) |
|---|---|---|
| 1 | +0.14 ms on the crane's core | +0 on the crane's core; 0.12 ms of work elsewhere |
| 5 | +0.71 ms | +0; 0.61 ms elsewhere |
| 20 (scene P2) | **+2.82 ms**, against scene A's 1 ms budget | +0; 2.45 ms of work spread across the other cores |

One-way coupling adds a barrier. A person on a machine runs after the machine's island in the same step, which puts one
person's step, about 30 µs a step or 0.12 ms a frame, on the critical path. People on fixed ground run alongside the
machines with no barrier.

P2 (`person.md` §5.2) budgets 0.5 ms for the person crates and 3.5 ms in total. With joined islands it cannot be met.
With one-way coupling it can: about 0.5 ms of wall time for 20 riders, plus the barrier.

P4's 50 cab operators: each full seated body sits in its own vehicle's island, adding 0.12 ms a frame to that vehicle's
chain. For the monster crane's operator, that is 12 % of scene A's budget. The reduced seated body (§4.3) cuts it to
about 0.02 ms.

---

## 2. Fidelity and feel

### 2.1 Balance and push recovery (`p1_push_recovery.py`)

The model is a sagittal LIPM with z_c = 0.983 m (ω₀ = 3.1585 rad/s, which matches the design). The foot's functional
CoP range is [−0.047, +0.170] m. Results:

| Check | Result | Design |
|---|---|---|
| Feet in place, ankle only | Δv ≤ 0.41 m/s (33 N·s on 80 kg) | — |
| Feet in place, ankle + hip (flywheel with trunk limits, Pratt et al. 2006) | **+2.6 cm** of ICP margin (150 N·m, 40° trunk) to **+5.6 cm** (450 N·m, 60°); Δv ≤ 0.49 m/s | §2.1 says **8–12 cm**: 2–4× too much |
| PER-02 (a), J = 40 N·s | Δv 0.50 m/s, ξ 0.198 m from the ankle, **just** past the ankle + hip limit (39.4 N·s) | "one capture step". It sits on a boundary, so the test would be flaky |
| Largest push recovered in 1, 2, 3, 4 steps | 104, 136, 151, 158 N·s (Δv 1.30, 1.70, 1.89, 1.97 m/s) | PER-02 (b), 240 N·s, falls: consistent |
| Lean-and-release, largest lean recovered with one step | Nonlinear pendulum, over reaction times of 0.15–0.20 s and swing times of 0.25–0.30 s: **26.7–31.7°**. Over the whole sweep: 24–37° | Young adults recover from about 25–33° with one step (Thelen et al. 1997; Wojcik et al. 1999: **from memory, verify**). **It agrees** |

The capture-point law reproduces human single-step recovery with human timings, and no tuning was needed. It is the
right model. Make the published lean-and-release figure an acceptance test (§6, test A3).

### 2.2 Responsiveness: start and stop (`p1_push_recovery.py` §D)

| Start | 0 → 1.4 m/s | 0 → 2.4 m/s | 0 → 5.2 m/s |
|---|---|---|---|
| LIPM capture-step gait, normal step times | 1.10 s, 2 steps | 1.26 s, 3 steps | 1.20 s, 4 steps |
| Plus a human anticipatory adjustment (0.25 s) | 1.35 s | 1.51 s | 1.45 s |
| Quick start: no anticipatory adjustment, first step 0.30 s, CoP driven to the heel | **0.85 s** | 1.14 s | 1.20 s |

Stopping needs one capture step from 1.4 or 2.4 m/s, and two from 5.2 m/s.

- Human gait initiation reaches steady speed at the end of the first or second step, about 1 s after the cue (Brenière &
  Do 1986; Jian et al. 1993; **from memory, verify**). So the physics is right.
- First-person games conventionally reach full speed in 0.1–0.2 s. To accelerate 80 kg to 1.4 m/s in 0.15 s, the CoP
  would have to sit 0.93 m behind the CoM. No foot can do that.

The design's "4.17 ms latency, zero drunk lag" (`person-physiology-camera.md` §2.3) is true only of the first reaction,
not of reaching speed.

What can be done honestly:
- the first CoP shift and torso lean on the very next step;
- the swing foot off the ground within 0.10 s, with no anticipatory adjustment;
- a quick first step;
- a one-step stop;
- a camera with no added lag (§2.6);
- footstep sound on each real contact.

That reads as "weighty and immediate", not "floaty". Floaty comes from sliding feet, camera lag and slow stops, and none
of those is needed. A snappier start needs a force that no foot makes, which breaks the fidelity contract. That is an
owner question (§7, Q1).

### 2.3 Standing on an accelerating platform (`p2_platform.py`)

At 2 m/s², the static lean is arctan(2/g) = **11.53°**, and the CoP must sit **20 cm** behind the CoM. Friction must be
at least μ = 0.204.

| Profile (onset at 0.5 s) | Facing forward, feet together: design's 25 Hz filter (A) / 40 ms persistence gate (E) | Side-on, 0.30 m stance: A / E |
|---|---|---|
| Step onset, 0 → 2 m/s² | 1 step / 1 step | 0 / 0 |
| Jerk 20 m/s³ | 1 / 1 | 0 / 0 |
| Jerk 5 m/s³ | 1 / 1 | 0 / 0 |
| Jerk 2 m/s³ | 0 / 1 | 0 / 0 |
| Final lean, every case | 11.52–11.53°, which **matches the closed form** | same |
| Peak transient friction demand | μ 0.23–0.55 | μ 0.21–0.29 |
| One-step spike, +30 m/s² (a bucket striking rock) | **A: a needless step.** E: none | — |
| Feedback only, no feed-forward (B) | 4–8 steps and a wrong lean: **not acceptable** | |
| Ice, μ 0.10 | Slips under every controller, as the physics says (μ 0.204 is needed) | |

Findings:
- Facing forward, the heel is only 5.5 cm behind the ankle and the static CoP shift is 20 cm. Any sudden onset faster
  than about 2 m/s³ therefore needs one capture step. Standing passengers do the same: balance without holding on is
  lost at around 1–1.5 m/s² sudden onset (De Graaf & Van Weperen 1997; Powell & Palacín 2015: **from memory,
  verify**). The behaviour is real, but PER-03 (a)'s "< 2 cm drift" cannot hold when facing forward.
- The design differentiates the support's velocity through a 25 Hz low-pass (§2.2, step 1). That passes a single 4 ms
  contact spike into the lean command. A spike that short is already in the CoM's relative velocity, and so in the ICP,
  so feeding it forward counts it twice.
  - The fix: feed forward only the part of the acceleration that has lasted 40 ms, then low-pass it at 4 Hz.
  - Take the support's **solved acceleration** from the ABA rather than differencing velocities.
- Deck sway in PER-03 (b): ±0.4 m at 0.4 Hz is ±2.53 m/s². That is a ship in a heavy sea, not a crane walkway, and it
  needs 8–23 capture steps in 20 s. At ±0.2 m it needs 0 steps side-on and 7–8 facing forward. At ±0.1 m it needs none.
  "Stays balanced continuously" is true only if stepping and handrails are allowed.

### 2.4 Climbing on a swaying crane, and the grip assist

- **Inertial loads are small.** A crane superstructure's sway at a ladder is well under 1 m/s². That puts about 80 N per
  m/s² on the grips, against a pull-off strength of 450–650 N. A ladder on a swaying crane is physically easy; the danger
  is the jolts, and §2.3's gate and the bounded grip rows handle them.
  - A bounded grasp row lets go instead of flinging the body. That is right.
  - With one-way coupling, the rungs are kinematic in the person's island, so no impulse from the person reaches the
    crane in the same step.
- **The grip assist** (owner, `PLAN.md` §25) is not specified anywhere in the design. To stay within the fidelity
  contract's "reach, step height and strength limits", define it as three things, all physical:
  1. automatic three-point sequencing: the player holds W, and the controller moves one limb at a time;
  2. an immediate re-grasp of the nearest hold within reach when a hold releases, as people do;
  3. a raised grip-force cap, for example 1.5×, with half the wet and icy derating.

  It never holds the person without a hold, and never allows a rise over 0.40 m or a reach past arm length. Record it in
  `fidelity.md` as a setting, as the sandbox clinic switch is.
- **Climbing speed** for a test: a 4 m ladder in about 8–14 s, at a rung every 0.5–0.7 s (**from memory, verify**).

### 2.5 Falls and injuries (`p4_impact_severity.py`)

The `HIC_15` formula is exact, but the acceleration fed to it is the solver's. A head-on-concrete pulse lasts 2–6 ms,
while the step is 4.17 ms and the contact is a 60 Hz spring with damping ratio 4.

| Head speed (fall height of the head) | Solver HIC at 240 Hz | at 960 Hz | Reference HIC: steel or concrete / compacted soil / turf / mud or snow |
|---|---|---|---|
| 3.0 m/s (0.46 m) | 169 | 801 | 957 / 231 / 82 / 24 |
| 5.4 m/s (1.49 m) | 726 | 3,467 | 4,162 / 1,006 / 355 / 106 |
| 7.7 m/s (3.0 m) | 1,752 | 8,406 | 10,105 / 2,442 / 861 / 258 |

The surface stiffnesses behind the reference column are rough, **from memory**, and must be calibrated against ASTM
F1292 / EN 1177 drop data.

The solver's HIC is the same on every surface, and it changes 4.6× between step rates. With it, a 1.5 m head-first fall
onto concrete would not send the player to the clinic at 240 Hz, while a 2 m fall into snow would at 960 Hz.

The correction:
- Take the **normal impact speed** at first contact from the solver, which is exact to the step.
- Map speed plus the surface pair's stiffness to HIC and peak g with a calibrated table, one entry per material pair.
- For the clinic, use that, plus a sustained crush force on the torso (the unchocked jack), plus the airway under water
  (drowning), each threshold cited.

PER-06's "±1 % `HIC_15`" is only a check of the formula and must say so.

### 2.6 First-person camera (`p5_camera.py`)

Walking bob sits at the **step** frequency (1.75–2.0 Hz) and lateral sway at the **stride** frequency (about 0.9–1 Hz).
Both are at or below the design's 1.8 Hz split.

| Filter | Vertical bob on screen | Lateral | Extra lag on a 0.38 m step-up |
|---|---|---|---|
| Design: 1.8 Hz split, high band × 0.45 | 24–28 mm p-p | **36 mm** (the clamp is 10 mm) | +0.08 s |
| 0.6 Hz split | 18 mm | 15 mm | **+0.40 s** |
| **Plan-based:** low band = the balance controller's planned CoM path, plus 0.45 × (solved head − plan) | 20 mm (exactly 0.45 × the head's 45 mm) | 18 mm | **0** |

A low band driven from the controller's own planned CoM path leaks no bob and has no lag. The plan is smooth by
construction and known without delay. To get the design's "~8 mm at default", the scale must be about 0.18, not 0.45.

The rest of §2.1 stands:
- mouse look direct, with no lag;
- disturbance roll and pitch clamped;
- Horizon Lock;
- no tumble while falling.

The camera stays a read-only consumer of the simulation, so it cannot affect determinism.

### 2.7 Physiology (`p7_physio.py`)

Pandolf's two worked examples are exact: 348.5 W and 1,277.3 W. The design's other figures are not:

| Activity | M (W) | Time to empty W′ at M_crit = 480 W (design) | at 820 W (proposed) |
|---|---|---|---|
| Brisk walk, 1.8 m/s, unloaded | 509 | 37 min | sustainable |
| **Jog, 2.4 m/s (the design's default speed)** | 900 (ACSM running) | **2.5 min** | 13 min |
| Sprint, 5.2 m/s | 1,836 | 47 s | 63 s |
| 20 kg up a 10 % slope in mud | 1,277 | 80 s | 140 s |
| Walking in 30 cm of snow | 540 | 18 min | sustainable |

- The design's sprint figure (about 1,450 W) is inconsistent with its own formula. Pandolf gives 3,750 W at 5.5 m/s
  because it is a walking equation. Use the ACSM running equation (ACSM 2013) above about 2.2 m/s: it gives about
  1.9 kW.
- M_crit = 480 W is about 17 ml/kg/min, well below an active worker's critical power. Critical power is about 70 % of a
  VO₂max of 42 ml/kg/min, which is about 820 W (**from memory**: ACSM norms; Poole et al. 2016). At 480 W, the default
  jog tires the player in 2.5 minutes, which the design itself says must never happen.
- The recovery time is scaled from Skiba's 316–862 s to 25–45 s "in play". That is a deliberate departure, and it
  belongs in the fidelity contract's "People on foot" row.

### 2.8 Gaps against the fidelity contract and §17.6a

1. **"Never faked: interaction through a wall or across the vehicle."** The design covers it with reach, torso DLS,
   clearance sweeps and refusals.
2. **A dangerous shock must trip a real RCD.** The design computes the touch current outside the network
   (`person-physiology-camera.md` §1.3), so a residual-current device (30 mA, IEC 61008) or earth-fault protection never
   sees it. The body must be a dormant network element between the touched conductor and the feet's earth contact, with
   IEC 60479-1's voltage-dependent impedance. Then the shock current flows, and the protection trips by its own curve.
3. **"No phantom loads on spawning", applied to people.** A person spawned standing must start at the static pose and
   contact preload. Test: spawn on a 20° slope, no step taken, under 1 mm of motion in 1 s.
4. **"Continuous collision that stays cheap."** A forearm capsule is 3.8 cm in radius. At 20 m/s a limb travels 8.3 cm a
   step, so above about 9 m/s (a fall of more than 4.4 m) limbs can tunnel through 5 mm plates. Person links need
   speculative contacts.
5. **Seat load.** PER-11 expects the seat to carry the full 784.5 N. With feet on the floor, the seat carries only part
   of the weight; seat-pressure studies put it at about 75–85 % (**from memory, verify**). Test that seat + backrest +
   floor sum to the weight within 1 %.
6. **ISO 2631-1 weighting.** `W_k` is four biquads per axis, and `W_d` another set; "6 floats" covers one axis at most.
   The standard's own `W_k` at 40 Hz is about −12.8 dB (**from memory**), so PER-17's "≥ 12 dB" sits within 1 dB of the
   standard. Test against the standard's table ±0.5 dB, with pre-warping at 240 Hz sampling.
7. **Motion-capture licences.** The design names "CMU/SFU" as CC0. To my knowledge CMU's database is free for commercial
   products with a no-resale clause, which is not CC0, and SFU's terms must be checked (**from memory, verify**). Record
   each clip's licence in `ASSETS-LICENSE.md`, or synthesise the clips procedurally.

---

## 3. Stability and determinism

### 3.1 At the extremes

| Case | Finding | Action |
|---|---|---|
| Standstill on a slope or a moving deck | The core has true static friction rows and exact contact-face blocks. Spike R's stack had 0 lateral drift | Keep the sole as one box face, 4 points, one exact block |
| Foot on a step nosing, or a boot on a ladder rung | The contact is a 2-point line, and the support polygon collapses to a segment or a point. On a rung the two points correlate at 0.99, as a wheel's tread edges do, and Spike R correctly leaves them row by row | `project_onto_polygon` must handle a segment and a point. A sole as a box with a capsule heel rolls the CoP smoothly from heel to toe |
| Machine contact spikes | (1) The feed-forward double-counts them (§2.3). (2) Spike R's push-out reaches up to 3 m/s, so a machine part penetrating a person resolves at 3 m/s and **flings** them. (3) Grip rows are bounded, so they release, which is right | Persistence-gated feed-forward. A push-out cap of about 0.5 m/s on person contacts, with the real shove carried by the velocity rows. The knockback trigger (Δv > 2.2 m/s) is then a real hit |
| Light links under heavy load | Hanging full weight from one hand: the wrist's `ω²≤4ΣFr/J` gives about 270 rad/s, and dt·ω ≈ 1.1 < 2. The ankle under full weight gives about 180 rad/s. One microstep in both | None |
| Fast motion | Falls and flailing take 3–4 microsteps (§1.2), the costliest state | Budget falls at 70 µs. Bring people back to LOD0 only after they settle |
| One-way coupling, light supports | Ratios m/M_s ≤ 0.5 are stable (`p3`). At 1 it chatters at 87–105 Hz | Use one way only when M_eff ≥ 20 m (from Ω's row mass, O(1)). Otherwise join the island |
| Idle | A drive keeps its island awake forever | A drive whose target has not changed and whose island is still may sleep |

### 3.2 Determinism

The design's rules (`person.md` §6) are right. Add these:
- motion-matching ties go to the lowest index;
- the support-polygon hull uses a monotone chain with index tie-breaks;
- the persistence gate's ring buffer is indexed by step;
- one-way coupling runs in a fixed order: machine islands, then person islands, with impulses carried to the next step
  and applied in `PersonId` order;
- the clinic decision is an integer step count, never wall-clock;
- `cosh` and `exp` in `b_walk` go through `libm`.

The camera is read-only, so comfort settings cannot change a hash.

---

## 4. Integration with the core and the networks

### 4.1 What the core lacks

The design says the person needs "zero new core primitives". Checked against the crates, read only:

| Needed | In the core today | Work |
|---|---|---|
| A ball joint driven toward a moving target, implicit in stiffness and damping, clamped to a torque limit | `Drive` is one-axis only, effort minus damping times rate, with no target. `Compliance` is a spring toward the rest pose, and a ball's drive damping is not implicit (`dynamics.rs` uses `dofs() == 1`) | New: a `BallDrive` with a 3×3 armature `h·K_d + h²·K_p` |
| Anatomical limits on a ball joint (a swing cone and a twist range) | `JointKind::Ball` has no limits | New limit rows in the tree's active-set block |
| Bounded rows: a grasp (bilateral, bounded by \|λ\| ≤ F·h), a belt (unilateral) and a compliant hold | Only contact friction rows are bounded. `ExternalRow` does not exist | New row kind in `kn-constraint` |
| A kinematic support, for one-way coupling | None | New: a link whose motion is prescribed for one island's solve |
| `BodyDamping` and `set_added_inertia` | Absent; `consistency.md` lists `BodyDamping` as "physics core, start of 1c" | As planned |
| Rounded-box and compound shapes (torso, sole with heel) | `kn-geom` has only box, sphere, capsule and cylinder | Add a round box, or compounds of capsules |
| Self-collision filtering inside one tree | Spike R has none | A short pair list (forearm and thigh, hand and torso), or limits only |
| A push-out cap per body, and per-pair materials (boot rubber on wet steel or ice) | One global push-out, and friction per material | Per pair |

### 4.2 Coupling to machines (`p3_coupling.py`)

The scheme is staggered. The machine's island steps with the person's last impulse applied as an external force (the
core has `apply_force`). The person's island then steps with the touched links as kinematic supports at their new
velocities.

The test is the vertical axis, where gravity preloads the coupling. The structure is undamped, so any growth would show.

| m / M_eff | 0.5 Hz | 2 Hz | 8 Hz |
|---|---|---|---|
| 0.002 (50 t) | −0.01 %, no damping added | +0.01 %, +0.02 % damping | +0.26 %, +0.005 % |
| 0.05 (1.6 t) | −0.01 %, 0 | −0.06 %, +0.11 % | +0.87 %, +0.40 % |
| 0.2 | 0 %, 0 | −0.13 %, +0.10 % | +0.18 %, +1.1 % |
| 1.0 | stable | stable | **chatters at 87 Hz** |

Each cell is the error in the bounce frequency, then the damping the lag adds.

- The lag is dissipative, never energy-adding, below a ratio of 0.5.
- At a ratio of 0.05 or below, the added damping is at most 0.4 %, under real steel's 1–5 %.
- **Rule:** couple one way when M_eff at the touched point is at least 20 m. That covers truck beds, crane decks and
  boats. Otherwise (a light trailer, a dinghy, a pushed pickup at 1,500/80 ≈ 19), join the island.

### 4.3 The seated operator

A seat cushion's suspended mass is about 15–30 kg, lighter than the person, so a seated body must stay two-way. That is
a full 15-link body in every driven vehicle's island.

Proposed:
- **A reduced seated body.** One rigid body carries the occupant's real mass and inertia (no ballast; the limbs' mass is
  lumped by the parallel-axis theorem). It rests on the seat's cushion and backrest by contact rows, and the belt's
  unilateral rows hold it. The feet rest on the floor or the pedals.
- **Controls as bounded drives on the controls' own joints.** The hand's force limit times the lever arm sets the drive's
  torque limit. The hand and foot reaction goes into the cab, through the seat and floor, which are in the same island.
  The machine-plus-occupant system therefore conserves momentum exactly.
- **IK for the visible limbs.** The arms and legs are drawn by IK onto the controls' solved poses.
- **Promotion to LOD0** on getting up, on a belt-lock event above 0.45 g, or on cab deceleration above 4 g (the design's
  unbelted criterion). The promotion conserves the CoM state.
- **Cost** about 4.5 µs a step instead of 31.

### 4.4 Networks

- Port taps (multimeter, gauge): as designed (dormant tap elements). Right.
- **Touch voltage:** the body as a network element (§2.8, item 2).
- **Fuel, jump leads, grease:** through placed tool elements, as designed.
- **No coupling problem.** The person never sits inside an MNA solve except as a passive element, so nothing is added
  per step beyond the tap.

---

## 5. The digging bar: on foot, climbing, and a hand shovel

`digging-bar-2026-12.md` reports that players want to get out on foot and climb both terrain and machines, and to use a
hand shovel in tight spots.

**Climbing machines: covered.** The design's three-point controller climbs placed ladders, steps and handrails, and
"structural edges within reach" (`person-motion-interaction.md` §3.2). Add these:
- the grip assist (§2.4);
- a crawler's track frame and grousers as steps, through ordinary contact;
- a check in the builder that every operator station has an ISO 2867 access path.

**Climbing terrain: only partly covered.** `person-body-balance.md` §2.4 mentions "scrambling and hand-bracing" above
arctan μ, but nothing models it. Spoil heaps, banks and getting out of a trench are the core of a dig site. Proposed,
all from the terrain model:
1. **Soil gives way under the boot.** A boot on loose fill at or near its angle of repose sets off the terrain's local
   relaxation, so the person slides down with the soil. The terrain pre-validation's half-excess relaxation and its
   elastoplastic soil row give this directly.
2. **Ledge holds from the heightfield.** Where the slope is over about 60° and the top edge is within reach, the edge is
   a hand hold. Its strength comes from the soil's bearing capacity (`terrain.md`), so a crumbling trench lip breaks
   away.
3. **Mantle.** A mantle of up to 1.15 m is already in the design.
4. **Real site rules follow.** A 2 m trench cannot be climbed out of without a ladder, a step-cut or a ramp. That is real
   (OSHA 29 CFR 1926.651(c)(2) requires a means of egress in trenches of 1.22 m and deeper), and it rewards placing a
   ladder.

**The hand shovel: missing.** Add a `shovel` (and a `pick` for hard ground) to `tools.md` and §3.4:
- **The tool.** A real body of about 2–2.5 kg with a blade of about 0.22 × 0.28 m, held in two hands by grasp rows.
- **Cutting.** The blade cuts through the terrain's own cutting law: McKyes with the swept-volume cut and 40 µm bank
  units the terrain pre-validation corrected. A shovel stroke is the smallest cut in the game, and so the best test of
  that correction.
- **Pushing in.** The boot on the blade's tread pushes it in with up to body weight, through ordinary contact.
- **The scoop.** It carries a real soil parcel of about 5–10 kg (the terrain's parcels), so the CoM shifts. A throw
  releases it ballistically, and mass is conserved exactly.
- **Effort.** It comes from the joints' power (§1.1 of the design). Shovelling is about 6–7 METs, or 500–600 W
  (**from memory**: the Ainsworth compendium), which is sustainable at the proposed critical power.
- **Output.** A test should give about 0.5–1.5 m³/h in loam (**from memory**: manual-excavation rates in estimating
  guides; verify).
- **Cost.** One swept cut at 60 Hz, about 1–3 µs.

---

## 6. Recommendations

### 6.1 Models (keep, change, add)

- **Keep:**
  - the 15-link reduced tree with de Leva inertia;
  - LIPM and ICP, with capture steps;
  - Jacobian-transpose VMC;
  - implicit joint drives clamped to anatomical torque;
  - bounded grasp rows;
  - Pandolf below 2.2 m/s;
  - Skiba's W′;
  - Gagge's two-node model;
  - the four-tier crowd LOD;
  - a read-only camera.
- **Change:**
  - the platform feed-forward: the solved acceleration, gated at 40 ms, then 4 Hz (§2.3);
  - the hip margin, to 2.6–5.6 cm;
  - the camera's low band, to the planned CoM path;
  - impact severity, to impact speed plus a material-pair table;
  - M_crit, to about 820 W;
  - running metabolism, to the ACSM equation;
  - the touch current, to a network element.
- **Add:**
  - one-way coupling to heavy supports;
  - the reduced seated body, with controls as bounded joint drives;
  - the core primitives in §4.1;
  - a search tree for motion matching;
  - terrain ledges and soil giving way;
  - the hand shovel and pick;
  - a written definition of the grip assist.

### 6.2 Build order (inside Phase 1i, after the core gate)

1. **Core primitives**, each with hand-value tests: ball drives toward a target, ball limits, bounded rows, kinematic
   supports, round and compound shapes, a per-pair push-out cap, and sleep with drives at rest.
2. **Standing and push recovery** on fixed ground: tests A1–A4.
3. **Walking, turning, stopping, stairs and steps:** tests B1–B3. Settle owner question Q1 here.
4. **Moving supports with one-way coupling:** truck bed, excavator spike, crane deck. Tests C1–C3.
5. **Climbing:** ladders, steps and handrails with the grip assist, then terrain ledges and trenches. Tests D1–D3.
6. **The seated body and controls; cab entry and exit:** tests E1–E2.
7. **Carrying, pushing, tools** (the shovel among them), and the body as a network element: tests F1–F3.
8. **Falls, the protective response, getting up, and the clinic decision:** tests G1–G2.
9. **Physiology and the camera:** tests H1–H2.
10. **LOD1 and LOD2, and the stress scenes P1–P5** with one-way coupling: test I1.

### 6.3 Acceptance tests (tolerances)

| ID | Test | Pass |
|---|---|---|
| A1 | Pushes at the pelvis: 25 N·s (no step), 80 N·s (one step), 200 N·s (falls). These replace PER-02's 40 N·s, which sits on a boundary | Exact state outcome; a capture step within ±5 cm of the ICP prediction |
| A2 | Largest feet-in-place push, ankle + hip | Δv 0.45–0.55 m/s |
| A3 | Lean-and-release (tether) | Largest single-step recovery 25–33° (verify the source), within ±3° of the published mean |
| A4 | Spawn standing on a 20° concrete slope | No step; under 1 mm of motion in 1 s; 10 s creep under 1 mm |
| B1 | Start from rest | First CoP shift in step 1; swing foot off within 0.10 s; 1.3 m/s within 0.9 s |
| B2 | Stop from 1.4 m/s | At most one step; stopped within 0.5 s; overshoot ≤ 0.45 m |
| B3 | Steps of 0.18, 0.38 and 0.48 m | As PER-05, plus stance-foot slip under 1 mm a step |
| C1 | Truck bed at 2 m/s², jerk 5 m/s³, dry deck | Side-on: 0 steps. Facing: at most 1 step, no fall. Lean 11.5 ± 1.5°. On ice: slips |
| C2 | One-step +30 m/s² spike on the support | No step; pelvis Δv under 0.15 m/s |
| C3 | One way against two way: a person on a 1.6 t and a 50 t support, at 2 and 8 Hz | Bounce frequency within 1 %; added damping ≤ 0.5 %; joined automatically below 20:1 |
| D1 | 4 m ladder, dry, assist off | ≥ 3 holds at every step; 8–14 s |
| D2 | The same on a crane swaying at 0.5 m/s², 0.5 Hz, assist on and off | No fall in 10 climbs; the grip never exceeds its cap with the assist off |
| D3 | Out of a 1.0 m trench (mantle) and a 2.0 m trench (needs a ladder or a step-cut) | Exact pass or refuse; a crumbling lip releases cleanly |
| E1 | Seated reduced body: seat + backrest + floor loads | Sum to the weight ±1 % |
| E2 | Steering a 30 t crane at standstill with the pump off; pulling a seized lever | The hand-force cap is reached exactly; the lever is not broken; the operator body adds ≤ 0.03 ms a frame to the vehicle's island |
| F1 | Shovel in loam: 60 strokes | Mass conserved to one bank unit; 0.5–1.5 m³/h (verify); the parcel's mass is in the CoM |
| F2 | A 230 V touch on a TN system with a 30 mA RCD | The body current flows in `kn-net-ac`; the RCD trips by its curve |
| F3 | PER-13 as written | As written |
| G1 | Head impacts at 3, 5.4 and 7.7 m/s on concrete, soil and snow | The table's HIC within ±10 % of calibration; independent of the step rate (240 against 960 Hz within 2 %) |
| G2 | Clinic triggers: a 4 m fall onto concrete, a 2 m fall into snow, a car off an unchocked jack, 60 s with the airway submerged | Exactly the owner's list triggers it |
| H1 | Camera while walking at a cadence of 1.75–2.0 Hz | Bob on screen ≤ the clamp; 0 s extra lag on a step-up |
| H2 | Jogging at 2.4 m/s on flat ground | W′ lasts ≥ 10 min; sprinting at 5.2 m/s empties it in 45–90 s |
| I1 | P1–P5 with one-way coupling | 1-thread and 10-thread hashes equal; P2's crane chain does not grow with its riders |

### 6.4 Numbered corrections to the design documents

1. **`person.md` §2.2, the "zero new core solver primitives" heading.** Replace it with the list in §4.1: ball drives
   toward a target, ball limits, bounded rows, kinematic supports, round and compound shapes, a per-pair push-out cap,
   and sleep with drives.
2. **`person.md` §5.** Add the island rule. A person couples one way (staggered, with a one-step lag on the machine's
   side) to any support whose effective mass at the touched point is at least 20 times the person's mass, and joins the
   island otherwise. Restate P2 and P4 with it.
3. **`person.md` §9.1, risk 1.** Islands already run in parallel (`decisions.md` §20). The real risks are joined islands
   and the pool giving small worlds half its threads.
4. **`person.md` §9.2 (3).** About 15 µs is the controller alone. A full-detail person costs about 27–31 µs a step
   (42–70 µs running or falling).
5. **`person-body-balance.md` §5, the LOD table.** LOD0 is about 30 µs a step (the controller about 3 µs, the body about
   25 µs), not 60 µs. Add the reduced seated body, at about 4.5 µs.
6. **`person-motion-interaction.md` §1.** Motion matching must use a search tree, at about 0.3 µs a step amortised.
   Brute force is 12 µs a step. Spread NPC searches over steps. Ties go to the lowest index.
7. **`consistency.md` §3.1, the People row.** At 0.45 ms, LOD0 is limited to the player plus 4–6 people. Either raise
   the row to about 0.6 ms or define LOD0 by count.
8. **`person-body-balance.md` §2.1.** The hip strategy adds 2.6–5.6 cm of capture margin, not 8–12 cm.
9. **`person-body-balance.md` §7.1, PER-02.** Use 25, 80 and 200 N·s (A1). Add lean-and-release (A3).
10. **`person-body-balance.md` §2.2, step 1.** Take the support's solved acceleration and feed forward only the part that
    has lasted 40 ms, then low-pass it at 4 Hz. Do not difference velocities through a 25 Hz filter.
11. **`person-body-balance.md` §7.1, PER-03.**
    - (a): facing forward with feet together, one capture step is allowed; side-on with a 0.30 m stance, none. Specify
      the jerk.
    - (b): ±0.4 m at 0.4 Hz is ±2.53 m/s², which needs stepping or a handrail. Test ±0.1 and ±0.2 m.
12. **`person-body-balance.md` §4.3 and PER-06.** `HIC_15` comes from the impact speed and a material-pair table
    (calibrated against ASTM F1292 / EN 1177), not from the solver's acceleration. PER-06's ±1 % checks only the formula.
13. **`person.md` §9.3, Q1, and `person-body-balance.md` §4.3.** Define the clinic triggers exactly (G2): impact severity
    from item 12, a sustained crush force on the torso, and the airway submerged, each with a cited threshold.
14. **`person-body-balance.md` §6 and §1.1.** Feet: a box sole with a capsule heel. Torso: a compound of capsules. These
    shapes must be added to `kn-geom`. The support polygon must handle a segment and a point.
15. **`person-body-balance.md` §2.3.** Person contacts cap push-out at about 0.5 m/s. Add speculative contacts on limbs
    above 9 m/s.
16. **`person-motion-interaction.md` §3.1.** The seated operator is the reduced seated body (§4.3). Controls are bounded
    drives on their own joints, with the reaction through the seat and floor. Promote to LOD0 on getting up, on a belt
    lock, or above 4 g.
17. **`person-motion-interaction.md` §3.2.**
    - Add the grip assist's definition (§2.4) and record it in `fidelity.md`.
    - Add terrain ledge holds, soil giving way under a boot, and trench egress.
18. **`person-motion-interaction.md` §3.4, and `docs/catalogue/tools.md`.** Add the `shovel` and the `pick`, using the
    terrain's cut, parcels and bank units (§5).
19. **`person-motion-interaction.md` §5.1, PER-11.** The seat carries only part of the weight. Test that seat + backrest
    + floor sum to the weight.
20. **`person-physiology-camera.md` §1.1.**
    - M_crit becomes about 820 W (70 % of a VO₂max of 42 ml/kg/min, to be verified).
    - Use the ACSM running equation above 2.2 m/s.
    - The sprint example is about 1.9 kW, not 1.45 kW.
    - State the play-scaled recovery as a departure in `fidelity.md`.
21. **`person-physiology-camera.md` §1.3.** The touch current flows through the body as a network element, so RCDs and
    earth-fault protection trip by their own curves.
22. **`person-physiology-camera.md` §1.3 and PER-17.** `W_k` and `W_d` are four biquads per axis, with 3 axes. Test
    against ISO 2631-1's table ±0.5 dB, pre-warped for 240 Hz.
23. **`person-physiology-camera.md` §2.1.** The low band is the controller's planned CoM path, not a 1.8 Hz split. The
    default bob scale is about 0.18 for 8 mm.
24. **`person-physiology-camera.md` §2.3.** Separate the latency claim (one step) from reaching speed (0.85–1.1 s to walk
    speed for a real body). Add tests B1 and B2.
25. **`person-motion-interaction.md` §1 and `person.md` §9.1, risk 3.** CMU's motion-capture licence is not CC0, and
    SFU's terms must be checked (verify). Record each clip's licence, or synthesise the clips.

---

## 7. Questions for the owner

- **Q1. How snappy on foot?** A real body reaches walking speed in about 0.85–1.1 s. It starts visibly at once and
  stops within one step. First-person games usually take 0.1–0.2 s, which no foot force can deliver.
  - Option A: real, made to feel immediate through the first visible reaction, a lag-free camera and sound.
  - Option B: a small assisting force at the pelvis, a setting that is off in a "realistic" mode. It would be a fake
    force, so it must go into the fidelity contract.

  Recommendation: A.
- **Q2. How many full-detail workers?** The shared frame holds the player plus about 4–6 people at full detail, with the
  rest simpler. Is that enough for a busy site, or should the People row grow to about 0.6 ms?

---

## References

Published sources:
- ACSM (2013). *ACSM's Guidelines for Exercise Testing and Prescription* (9th ed.). Metabolic equations.
- Brenière, Y., & Do, M. C. (1986). When and how does steady state gait movement induced from upright posture begin?
  *J. Biomechanics*, 19(12), 1035–1040.
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer.
- Holden, D., Kanoun, O., Perepichka, M., & Popa, T. (2020). Learned motion matching. *ACM TOG*, 39(4).
- IEC 60479-1:2018; IEC 61008-1 (residual-current devices); ISO 2631-1:1997; ISO 2867:2011; ASTM F1292; EN 1177.
- Koolen, T., et al. (2012). Capturability-based analysis and control of legged locomotion, Part 1. *IJRR*, 31(9).
- OSHA 29 CFR 1926.651(c)(2). Means of egress from trench excavations.
- Pandolf, K. B., Givoni, B., & Goldman, R. F. (1977). *J. Appl. Physiol.*, 43(4), 577–581.
- Pratt, J., Carff, J., Drakunov, S., & Goswami, A. (2006). Capture Point. *Proc. IEEE-RAS Humanoids*.
- Skiba, P. F., et al. (2012). *Med. Sci. Sports Exerc.*, 44(8), 1526–1532.

Cited **from memory, to verify before use**:
- Thelen, D. G., Wojcik, L. A., Schultz, A. B., Ashton-Miller, J. A., & Alexander, N. B. (1997). Age differences in
  using a rapid step to regain balance during a forward fall. *J. Gerontol. A*, 52(1), M8–M13.
- Wojcik, L. A., et al. (1999). Age and gender differences in single-step recovery from a forward fall. *J. Gerontol.
  A*, 54(1), M44–M50.
- Jian, Y., Winter, D. A., Ishac, M. G., & Gilchrist, L. (1993). Trajectory of the body COG and COP during initiation
  and termination of gait. *Gait & Posture*, 1(1), 9–22.
- De Graaf, B., & Van Weperen, W. (1997). The retention of balance: an exploratory study into the limits of
  acceleration the human body can withstand without losing equilibrium. *Human Factors*, 39(1), 111–118.
- Powell, J. P., & Palacín, R. (2015). Passenger stability within moving railway vehicles: limits on maximum
  longitudinal acceleration. *Urban Rail Transit*, 1(2), 95–103.
- Poole, D. C., et al. (2016). Critical power: an important fatigue threshold in exercise physiology. *Med. Sci. Sports
  Exerc.*, 48(11), 2320–2334.
- Ainsworth, B. E., et al. (2011). Compendium of Physical Activities. *Med. Sci. Sports Exerc.*, 43(8).
