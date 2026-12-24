# The Person's Body Design

Master architecture and cross-cutting specification for Kinetic's physical human body, bipedal balance, motion quality,
hands-on interaction with real controls and tools, light physiology, camera feel, and crowds (Phase 1i — step 8 of
[`docs/PLAN.md`](../PLAN.md) §17.7; plan sections 12.3, 13.3, 17.1a, 17.6–17.7, 20, 21, 22, 23 and 24).

To keep every design document focused and well under 900 lines, the three domain specifications live alongside this
master hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`person-body-balance.md`](person-body-balance.md)** | Articulated body, balance, terrain/water, falls & crowds (`kn-person-body`, `kn-person-balance`, `kn-person-crowd`) | 15-segment / 14-joint (40-DOF) Featherstone tree from ISO 7250-1 / SAE J833 / ANSUR II / de Leva (1996) compliant with `kn_physics::limits`; non-inertial 3D LIPM + ZMP + Instantaneous Capture Point (Pratt 2006 / Koolen 2012) for slopes, stairs, ice, accelerating truck beds and swaying crane decks; $O(1)$ Virtual Model Control + implicit `Drive` torques (zero jitter at 240 Hz); 4-point boot `PatchQuery` on soft mud/snow; Archimedes wading/swimming + EN ISO 12402-3 life jacket; active protective ragdoll + physical get-up + `HIC_15`; 4-tier LOD0–LOD3 crowds with Helbing–Molnár avoidance |
| **[`person-motion-interaction.md`](person-motion-interaction.md)** | Motion layering, IK, controls, cabs, climbing, carrying & tools (`kn-person-motion`, `kn-person-interact`) | Clean-room motion-matched reference trajectories + polynomial inertialisation tracked by physics (never overriding the solver); contact-locked 2-bone terrain foot IK; typed `GripAffordance` metadata + closed-form 7-DOF Tolani arm IK + DLS torso lean + procedural 10-DOF hand poses; bounded `ExternalRow` actuation of every real lever, wheel, pedal, valve, switch, handle and rung; door/step/clearance cab entry + ECE R16 `seat_belt`; ISO 2867 3-point-of-contact climbing; NIOSH / ISO 11228 real-weight carrying (single-person; 2-person deferred) & traction-limited pushing; real-port `multimeter`, `test_gauge_kit`, `wrench_set`, `fuel_nozzle`, `jack` & `extinguisher` |
| **[`person-physiology-camera.md`](person-physiology-camera.md)** | Physiology light, camera feel, controls & agent player (`kn-person-physio`, `kn-camera`) | Zero hunger/thirst meters; Pandolf et al. (1977) load-carriage metabolic rate + Skiba et al. (2012) Critical Power / $W'$ fatigue; Gagge 2-node cold/heat comfort fed by `kn-weather` (`T_wc`, WBGT) & cab `kn-net-heat`; ISO 2631-1 cab vibration $W_k/W_d$; IEC 60479-1 electrical touch recoil; VOR-stabilised 1st-person camera with motion-sickness safeguards & Horizon Lock; responsive 3rd-person/chase cameras; raw 1:1 mouse + zero-lag WASD; exact `PersonInput` parity for the agent player (`docs/agent-player.md`) |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (`16.7 ms` frame) with
physics and balance stepped at **240 Hz** (`4` steps/frame), total game memory strictly well under **6 GB**.

**Clean-room rule:** Every anthropometric table, balance law, IK solver, ergonomic limit, thermal equation and tolerance
comes from public biomechanics, robotics, graphics and standards literature (ISO, EN, SAE, IEC, NHTSA, NASA, NIOSH).
Nothing is derived from any other game, and no GPL code, rig or asset is used.

---

## 1. Requirements from the rebuild plan

Every on-foot requirement in `PLAN.md` (§12.3, §17.6, §20, §22.3, §23.3, §24) and [`docs/fidelity.md`](../fidelity.md)
is built into the core by construction:

- **Physical body, never a fake capsule:** The person has real anthropometric mass and inertia in `kn-physics`, real
  balance on slopes, stairs, mud, snow, ice, moving truck beds and swaying cranes, and transitions to ragdoll **only**
  on real loss of balance.
- **Hands on real controls, zero interaction through walls:** Every switch, button, knob, steering wheel, lever, pedal,
  door handle, ladder rung, hose coupler and electrical terminal is operated by the physical hand/foot you see, bounded
  by real reach, door clearance, and human strength.
- **Hands-on tools & real weight:** Carrying parts and tools shifts real CoM and ground pressure; using a `multimeter`,
  `test_gauge_kit`, `wrench_set`, `jump_leads` or `fuel_nozzle` mates physically onto real ports in `kn-net-*` and
  `kn-structure`. Two-person lifts are explicitly deferred; loads $> 50\text{ kg}$ motivate real `jack`s, winches and
  cranes!
- **No survival micromanagement:** Effort, fatigue, cold and heat exist only where they enrich engineering and site work
  — strictly no hunger or thirst meters (`PLAN.md` §12.3).
- **One input path for human and agent:** The agent player (`docs/agent-player.md`, R20) drives the exact same body
  through the exact same keyboard and mouse events.

---

## 2. Multi-rate coupling and physics-agnostic solver hooks

### 2.1 Four-cadence execution schedule

| Cadence | What executes | Why this rate |
| --- | --- | --- |
| **240 Hz** (every physics step) | (a) Latch `PersonInput`; (b) Read 15-link poses/velocities & support platform acceleration; (c) Evaluate 3D LIPM / ICP / ZMP, VMC leg torques, implicit joint `Drive`s, bounded `ExternalRow` grasps (controls, ladder holds, carried bodies, `seat_belt`, push/pull); (d) 4-pt boot `PatchQuery` & segment `WaterSample` buoyancy/drag/`AddedInertia`; (e) `HIC_15` impact window & ISO 2631-1 biquad | Matches `kn-physics` & `kn-net` exactly; unconditionally stable against stiff floors, moving decks, heavy vehicle controls and waves |
| **60 Hz** (`step % 4 == 0`) | (a) Motion-matching clip search (20 Hz) + 60 Hz polynomial inertialisation; (b) 2-bone terrain foot IK, 7-DOF Tolani arm IK, DLS torso lean, gaze & 10-DOF `HandPose`; (c) Deformable terrain footprint `PatchCommit`s; (d) `LOD0 ↔ LOD1 ↔ LOD2` hysteresis transitions; (e) Read-only `PersonCameraState` VOR update & double-buffered render/audio snapshots | Matches 60 fps display; smooth visual IK and zero redundant 240 Hz clip searches |
| **30 Hz / 10 Hz** (`step % 8` / `% 24`) | `30 Hz`: LOD2 crowd Helbing–Molnár social-force update (1,000+ townspeople); `10 Hz`: Spatial `GripAffordance` / `ClimbHold` reach query (`1.5 m` sphere) & door-clearance checks | Keeps 1,000-person crowds under `0.15 ms/frame` and interaction queries invisible |
| **1 Hz** (`step % 240 == 0`) | `PersonPhysio` Pandolf metabolic rate, Skiba $W'$ fatigue recovery, Gagge 2-node cold/heat skin–core balance; LOD3 statistical world citizen route ticks (amortised 167/frame) | Physiological timescales are seconds to minutes (`< 0.5 µs`/person) |

### 2.2 Physics-agnostic hooks, and the core primitives the person needs

The person needs no person-specific code in `kn-physics`, `kn-net-*`, `kn-terrain`, `kn-atmo` or `kn-weather`: every
hook below is generic. But the core lacks several of them today (checked against the crates, read only;
`docs/research/prevalidate-person.md` §4.1). They are **new core primitives**, each landing with hand-value tests
before the body is built (§8.3, step 1i.0):

| Needed | In the core today | Work |
| --- | --- | --- |
| A ball joint driven toward a moving target, implicit in stiffness and damping, clamped to a torque limit | `Drive` is one-axis only (effort minus damping × rate, no target); a ball's drive damping is not implicit | New `BallDrive` with a 3×3 armature $h K_d + h^2 K_p$ |
| Anatomical limits on a ball joint (swing cone and twist range) | `JointKind::Ball` has no limits | New limit rows in the tree's active-set block |
| Bounded rows: grasp (bilateral, $\lvert\lambda\rvert \le F h$), belt (unilateral), compliant hold | Only contact friction rows are bounded; `ExternalRow` does not exist | New row kind in `kn-constraint` |
| A kinematic support, for one-way coupling (§5) | None | A link whose motion is prescribed for one island's solve |
| `BodyDamping` and `set_added_inertia` | Absent (`consistency.md`: physics core, start of 1c) | As planned |
| Round-box and compound shapes (torso, sole with heel) | `kn-geom` has box, sphere, capsule, cylinder | A round box, or compounds of capsules |
| Self-collision filtering inside one tree | None | A short pair list (forearm–thigh, hand–torso), or limits only |
| A push-out cap per body and per-pair materials (boot rubber on wet steel or ice) | One global push-out; friction per material | Per pair |
| Sleep with drives at rest | Built (`decisions.md` §261): a drive set again unchanged wakes nothing, and a driven tree still within the sleep range sleeps | Nothing more for a person standing still |

1. **Joint drives (`Drive` and the new `BallDrive`):** Implicit speed-damped joint torque drives (`effort = τ_ff + k_p Δq`,
   `damping = k_d`) on all 14 joints (`10` `Ball` + `4` `Hinge`), clamped to anatomical torque limits.
2. **`ExternalRow::{Bounded, Unilateral, Compliant}` (shared with `terrain.md`, `tyres-tracks-rail.md`, `machines.md`):**
   - Hand grasps on controls (`lever`, `steering_wheel`, `handle_lock`), `ladder` rungs, `handrail`s, carried objects, and
     push/pull bracing — capped at real human grip/arm force and **never** calling `World::add_joint` onto heavy
     machines (avoiding `kn_physics::limits::LARGEST_MASS_RATIO = 10,000` refusals on 50 t cranes!).
   - `seat_belt` lap and shoulder webbing unilateral locking rows with ECE R16 load limiters (`2–6 kN`).
3. **`BodyDamping` & `World::set_added_inertia` (shared with `air-water.md` §2.2):** Hydrodynamic drag and added mass
   on submerged segments during wading and swimming, plus `kn-atmo` aerodynamic wind drag on body segments.
4. **Standard `kn-net-*` tap slots:** On-foot `multimeter` probes and `test_gauge_kit` couplers attach through the exact
   same dormant port-tap elements used by workshop benches (`validation.md` / `machines.md`) — zero symbolic LU refactor
   when a player touches a probe to a live terminal!

---

## 3. Cross-system seams

| Connected subsystem | Direction & interface | Physical behaviour |
| --- | --- | --- |
| **`kn-physics`** (`decisions.md` §§18–19) | 15-link Featherstone trees + `Drive` + `ExternalRow` + `World::teleport` | Exact anthropometric inertia, true static friction on slopes, real mass transfer onto vehicle seats/decks/planks, full `kn_physics::limits` compliance, clean history reset on `teleport` |
| **`kn-terrain`** (`terrain.md` §5) | 4-pt boot `PatchQuery` → `PatchSample` → `PatchCommit` | Bekker–Reece sinkage in snow/mud, sticky clay adhesion on lift-off, conserved physical boot footprints, terrain factor $\eta$ into Pandolf metabolic cost |
| **`kn-atmo` & `kn-water-surface` / `kn-hydro`** (`air-water*.md`) | Wind velocity at body centroid; `WaterSample` per segment | Gust push & counter-lean on exposed cranes; wading buoyancy load drop & river sweep (Abt et al. 1989); swimming thrust; `150 N` life jacket self-righting |
| **`kn-weather`** (`weather.md`, `weather-precip.md`) | `ComfortEnvironment` (`T_air, RH, u_2, G_POA, T_wc, WBGT`) + wet/ice surface state | Cold/heat skin–core comfort, rain soaking clothing `I_cl`, wet/icy boot & ladder-rung grip loss, visibility fog |
| **Machines crates (`kn-engine`, `kn-electric-machine`, `kn-drivetrain`, `kn-storage`) & `kn-net-*`** (`machines*.md`) | `GripAffordance` actuation of controls; `multimeter`/`test_gauge_kit` port taps; `kn-net-heat` `T_cab` | Real control feedback (stiff unassisted steering, hydraulic pilot levers), true electrical/fluid instrument readings, real cab HVAC heating/cooling, IEC 60479-1 shock recoil |
| **`damage-wear`** (`damage-wear*.md`) | `ImpactEvent` (`HIC_15`, peak $g$, crush N); broken rails/jammed doors; `kn-fire` HRR & CO₂ | Jammed crash doors block exit; broken corroded handrails release grip; `wrench_set` torque drives VDI 2230 preload; `grease_gun` services worn pins; `extinguisher` suppresses real fires |
| **Renderer (`PLAN.md` §21)** | Double-buffered `PersonRenderSnapshot` (15 solved link poses + 10-DOF `HandPose`s + gaze + breath mist + LOD2 GPU crowd instance buffer) | Dual-quaternion/linear-blend skinning driven strictly by solved physics transforms; 1st-person hides head mesh while keeping shadow & mirror reflections; zero animation-physics divergence |
| **Sound (`PLAN.md` §22.1)** | Double-buffered `PersonAudioSnapshot` (foot impact impulses + material/wet/mud/snow tags, gear/cloth rustle, breathing rate/intensity, grip/tool clicks, water splash, impact thuds) | Synthesised/layered footsteps matched 1:1 to real `foot_contact_n` strikes and surface material; heavy breathing driven by `metabolic_w` and `fatigue_frac` |
| **Full-state save (`PLAN.md` §17.6a)** | Plain-data binary snapshot (versioned from the Pickup slice on, `PLAN.md` §13.1) of `PersonBody` (poses, velocities, posture), `BalanceState`, `PersonInteraction` (active seat/belt/carried body/tool), `PersonPhysio` ($W'$, $T_{\text{core}}, T_{\text{skin}}$, wetness) and crowd schedules | Exact save → load → continue bit-identical hash parity |

---

## 4. Two layers over one simulation (`PLAN.md` §24)

Both layers run the **exact same 15-segment physics, balance, IK, carrying and physiology code**:

| Aspect | Default Layer (Plain Game — fun first) | Opt-In Engineering Layer (`Details` / `Ergonomics`) |
| --- | --- | --- |
| **Walking, climbing & cabs** | Natural responsive movement; clear minimal affordance icons on handles, rungs, seats and controls; plain warnings if a door is jammed or too narrow | Live CoM / ICP / ZMP & support-polygon overlay, foot ground-reaction vectors, boot pressure (kPa) vs soil $q_u$, reach envelope sphere, ISO 2867 access check in builder |
| **Carrying & effort** | Zero stamina or survival bars; natural pace change, breathing cues, breath mist in cold air, plain toast ("Too heavy to lift alone — use a hoist") | Live Pandolf metabolic rate (W/MET), Skiba $W'$ reserve, NIOSH RWL & Lifting Index, ISO 11228 push/pull force (N), ISO 2631-1 cab seat vibration $a_{w,\text{rms}}$ ($\text{m/s}^2$), ISO 7243 WBGT & Wind Chill, CSV export |
| **Tools & instruments** | Crisp readable dial/LCD right in your hand (`multimeter`, `test_gauge_kit`) with friendly fault hints ("No 12 V power here — check fuse F3") | Full multi-channel oscilloscope/logger plots, CAT rating & input-impedance specs, VDI 2230 torque-preload readout, `Explain mode` live equations |

---

## 5. Monster scenes, budgets and peak memory (`PLAN.md` §17.1a, §17.3)

All five monster scenes (**P1–P5**) run as headless benches in `kn-stress` and interactive views in `--lab person`,
measured in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 60 fps = `16.7 ms` frame, 240 Hz = 4 steps/
frame, strictly well under the **6 GB** total RAM ceiling).

*Solver note:* islands already run in parallel (`decisions.md` §20), and an island runs on one core. The cost trap is
**where a person's cost lands**: in the core, any contact that pushes and any coupling joins two trees into one island
(`kn-physics` `world/islands.rs`). A worker standing on, climbing or gripping a crane would join the crane's island and
add about **0.12–0.14 ms a frame to its serial chain** (estimate), against scene A's 1 ms budget for that chain; twenty
workers would add 2.8 ms. Hence the island rule:

- **One-way, staggered coupling** whenever the support's effective mass at the touched point is at least **20 times**
  the person's (read in $O(1)$ from Ω's row mass): the machine's island steps first with the person's last impulse
  applied as an external force (`apply_force`); the person's island then steps against the touched links as
  **kinematic supports** at their new velocities. The research prototype is stable and within 1 % of the exact bounce
  frequency down to a ratio of 20, adds at most 0.4 % damping at 8 Hz (under real steel's 1–5 %), and is dissipative,
  never energy-adding, below a mass ratio of 0.5; at a ratio near 1 it chatters (87–105 Hz). It covers truck beds,
  crane decks and boats. Below 20:1 (a light trailer, a dinghy, a pushed pickup at about 19:1) the person **joins the
  island**. The cost is one barrier: a person on a machine steps after the machine's island in the same step, putting
  one person's step (about 0.12 ms a frame) on the critical path. People on fixed ground run alongside with no barrier.
- **The seated operator** rides on a seat cushion lighter than they are, so that coupling stays two-way: the operator
  is a **reduced seated body** in the vehicle's island (`person-motion-interaction.md` §3.1), about 4.5 µs a step
  instead of 31 (estimate).
- **Idle NPCs sleep** (the drive-sleep primitive above), or a standing NPC costs 28 µs a step indefinitely.
- **Small worlds get half the pool** today (worlds under 4,000 trees, `docs/research/SYNTHESIS.md` stage 1, item 6);
  with dozens of 30 µs person islands that halves the parallel capacity, so it is fixed or budgeted.

**Per-person cost (estimates,** priced from Spike R's measured S1, ±40 % on free motion and ±30 % on rows;
`docs/research/prevalidate-person.md` §1.2): about **27–31 µs a step** walking, standing, climbing, carrying or
seated (about 0.11–0.12 ms a frame); **42 µs** running (2 microsteps) and **70 µs** falling (3 microsteps). The bodies
alone of a player plus 8 workers on fixed ground are about 1.0 P-ms a frame, about 0.25 ms of wall at 4.0 P-units;
the shared frame's 0.60 ms people row (§5.2) also carries the LOD1 and LOD2 crowd around them, their contacts and
balance.

### 5.1 Scene definitions

| ID | Scene | Size at 1× (aligned with §17.1a 100× bar) | What it stress-tests |
| --- | --- | --- | --- |
| **P1** | **100 People on a Rough Construction Site** | **100** full LOD0 articulated people (1,500 rigid links, 1,400 joints) walking simultaneously across uneven `kn-terrain` mud, snow, gravel ramps, 180–380 mm stairs and obstacles while carrying tools and 20 kg crates | Parallel 15-link Featherstone trees, 240 Hz LIPM/ICP balance + VMC drives, 200 simultaneous 4-pt foot `PatchQuery`/`PatchCommit`s, 60 Hz motion matching + foot/arm IK |
| **P2** | **Workers on a Swaying Crane, Moving Truck Beds & Storm Boats** | **20** LOD0 workers walking/climbing 3-point ladders on swaying 45 m crane walkways in $20\text{ m/s}$ wind gusts, standing in accelerating/braking pickup beds (`±3 m/s²`), and working on pitching trawler decks in Force 6 JONSWAP waves | Non-inertial platform $\mathbf{g}_{\text{eff}}$ balance, capture-point stepping on moving/tilting bodies, dry-vs-ice deck slip, 3-point ladder grasps under dynamic acceleration & wind |
| **P3** | **1,000 Background Townspeople + 100 Active Workers (LOD Crowd)** | **100** LOD0/LOD1 active workers (`25` LOD0 + `75` LOD1) + **1,000** LOD2 townspeople walking city pavements & crossings + **10,000** LOD3 statistical world citizens, with a moving camera forcing continuous LOD0 ↔ LOD1 ↔ LOD2 ↔ LOD3 promotions | Crowd Helbing–Molnár social-force throughput, deterministic spatial hashing, zero-hitch LOD promotion/demotion conserving momentum & gait phase, tiny per-agent RAM |
| **P4** | **50 Operators in Cabs, Controls & Workshop Instruments** | **50** LOD0 operators opening real hinged doors, climbing boarding steps, sitting on suspension seats with ECE R16 belts, turning steering wheels, pulling hydraulic valve levers, stepping on pedals, and probing live `kn-net-dc`/`ac`/`fluid` circuits | High-rate `ExternalRow` hand grasps (verifying zero `LARGEST_MASS_RATIO` errors on heavy vehicles), 7-DOF Tolani arm IK + DLS torso lean, door clearance & live port taps |
| **P5** | **Everything-at-Once Person Stress** | 50 LOD0 site workers + 20 crane/truck/boat riders + 20 cab operators + 10 wading/swimming people + 1,000 LOD2 crowd + 10,000 LOD3 citizens coupled live to `kn-physics`, `kn-terrain`, `kn-atmo`, `kn-water-surface`, `kn-weather` & `kn-net` | Full multi-domain Phase 1i integration under simultaneous rough ground, moving platforms, water, wind, controls and crowds |

### 5.2 Per-frame CPU budgets (at 1×), 1×–8× scaling and peak memory

Times are **per rendered 60 fps frame** (4 × 240 Hz steps + 1 × 60 Hz IK/motion pass + amortised 30/10/1 Hz passes).
The research's estimates (`docs/research/prevalidate-person.md` §1.3) find P1 as designed (100 at LOD0: ~2.2 ms wall)
and P5 (~2.4 ms) plausible, and P3 about right (~0.93 ms); unlike other areas, the per-person figures are not
optimistic. **P1–P5 are stress scenes; P3 is not the shared G1 frame** (`docs/decisions.md` §27). **In the shared G1
frame** the people row holds **the player plus 6 workers at full detail** (the parent agent, 2026-12-12), the rest at
LOD1 and LOD2: about 0.55–0.6 ms in all, the full-detail bodies about 0.2 ms of it and the crowd, contacts and balance
the rest (estimate; `consistency.md` §3.1).

| Scene | Person Crates Avg (1×) | Person Crates Worst (1×) | Total Sim Avg / Worst (1×, incl. physics/net/terrain) | Peak Person RAM (1×) | Peak Total Process RAM (1× / 8×) | 2× (Person) | 4× (Person) | 8× (Person) | Ratio `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **P1 — 100 People Construction Site** | **≤ 1.4 ms** | **≤ 2.4 ms** | ≤ 5.2 / 8.5 ms | ≤ 12 MB | ≤ 180 MB / ≤ 1.1 GB | ≤ 2.9 ms | ≤ 5.9 ms | ≤ 12.0 ms | ≤ 8.6× |
| **P2 — Swaying Crane / Truck / Boat** | **≤ 0.5 ms** (estimate ~0.5 ms wall for 20 riders plus the barrier, **only with one-way coupling**; joined islands would add ~2.8 ms to the crane's chain) | **≤ 1.0 ms** | ≤ 3.5 / 6.5 ms | ≤ 10 MB | ≤ 140 MB / ≤ 820 MB | ≤ 1.0 ms | ≤ 2.1 ms | ≤ 4.3 ms | ≤ 8.6× |
| **P3 — 1,000 Crowd + 100 Active + 10k World** | **≤ 0.9 ms** | **≤ 1.8 ms** (LOD burst `≤ 3.0 ms`) | ≤ 3.0 / 5.5 ms | ≤ 14 MB | ≤ 160 MB / ≤ 950 MB | ≤ 1.9 ms | ≤ 3.9 ms | ≤ 7.9 ms | ≤ 8.8× |
| **P4 — 50 Cab Operators & Tools** | **≤ 1.0 ms** (with the reduced seated body, ~0.02 ms a frame on each vehicle's chain; a full seated body would add ~0.12 ms, 12 % of scene A's chain) | **≤ 1.8 ms** | ≤ 4.8 / 8.0 ms | ≤ 11 MB | ≤ 210 MB / ≤ 1.3 GB | ≤ 2.1 ms | ≤ 4.3 ms | ≤ 8.7 ms | ≤ 8.7× |
| **P5 — Everything-at-Once** | **≤ 2.0 ms** | **≤ 3.5 ms** | **≤ 8.0 / 12.0 ms** (no frame `> 16.7 ms`) | **≤ 18 MB** | **≤ 290 MB / ≤ 1.8 GB** | ≤ 4.1 ms | ≤ 8.4 ms | ≤ 17.2 ms | ≤ 8.6× |

**Memory safety against the 16 GB machine / 6 GB cap (`PLAN.md` §3.1, `decisions.md` §17):**
- Shared clean-room motion-matching clip database (quantized `i16` quaternions): **`~8 MB`** constant regardless of crowd
  size!
- Per-person state (`4.5 KB` LOD0, `1.1 KB` LOD1, `128 B` LOD2, `64 B` LOD3): even **P5 at 8×** (`800` LOD0 + `8,000`
  LOD2 + `80,000` LOD3) uses **`< 10 MB`** of person state + `8 MB` shared clip bank, keeping total process RAM
  **`≤ 1.8 GB`** at 8× — more than **4 GB headroom** below the 6 GB guard!

---

## 6. Strict determinism rules (`PLAN.md` §17.4)

1. **Transcendentals via `libm`:** Every `sin`, `cos`, `tan`, `asin`, `acos`, `atan2`, `exp`, `ln`, `pow`, `sqrt`,
   `hypot` calls `kn_math::det` (`libm`). Never platform `f64::acos` or `f64::exp`.
2. **Zero `HashMap` / `HashSet` iteration:** All people, grasps, affordances, climb holds, and crowd agents live in
   dense `Vec`s indexed by monotonic `PersonId` / `AffordanceId` / `AgentId`. Spatial grid queries (crowd social forces,
   reach affordances) emit candidate lists sorted by ascending ID before summing forces or choosing best holds.
3. **No wall-clock time:** Gait phase, inertialisation clocks, fall hysteresis, `HIC_15` sliding windows, fatigue $W'$
   recovery, thermal comfort and crowd schedules advance strictly from integer `step_index: u64` (`t = step_index / 240.0`).
4. **Camera isolation:** `kn-camera` is a strictly **read-only consumer** of simulation state; camera smoothing,
   head-bob sliders or Horizon Lock can **never** alter physics trajectories or `PersonInput` determinism!
5. **Further rules (pre-validation):** motion-matching ties go to the lowest index; the support-polygon hull uses a
   monotone chain with index tie-breaks; the platform persistence gate's ring buffer is indexed by step; one-way
   coupling runs in a fixed order (machine islands, then person islands), with impulses carried to the next step and
   applied in `PersonId` order; the clinic decision is an integer step count, never wall clock; `cosh` and `exp` in
   `b_walk` go through `libm`.
6. **Fixed 5-phase step order (at 240 Hz):**
   ```text
   Phase 1 [240 Hz, Parallel]      Latch PersonInput; read link poses & support velocities; evaluate foot PatchQuery,
                                   segment WaterSample, wind drag, and 3D LIPM/ICP/ZMP targets into per-PersonId slots.
   Phase 2 [60 Hz, step%4==0]      Parallel motion matching, inertialisation, 2-bone foot IK, 7-DOF Tolani arm IK,
                                   DLS torso lean, gaze, and HandPose generation into per-PersonId slots.
   Phase 3 [240 Hz, Locked Order]  Apply VMC/PD implicit Drives, ExternalRow grasps/belts, BodyDamping & AddedInertia
                                   in ascending PersonId order; step kn-net + kn-physics.
   Phase 4 [240 Hz / 60 Hz]        Read back foot impulses, HIC_15, ISO 2631-1 biquad, and tool probe readings;
                                   at 60 Hz commit sorted foot PatchCommits and deterministic LOD0↔1↔2 transitions.
   Phase 5 [30/10/1 Hz]            30 Hz LOD2 social-force step; 10 Hz reach affordances; 1 Hz PersonPhysio & LOD3;
                                   publish read-only PersonRenderSnapshot & PersonAudioSnapshot (60 Hz).
   ```
7. **Gate proof:** `just stress person` hashes `(link_poses, balance_icp, grasp_forces, physio_state, crowd_positions)`
   at 1 thread vs 10 threads across P1–P5 and asserts **exact 0-bit difference**, plus exact save/restore round-trip bit
   equality and a 4-hour P5 soak test with flat RAM and zero NaNs.

---

## 7. Master validation summary and stated-accuracy table

### 7.1 Validation suite (`22` cases: `20` CI + `2` Gate)

- **Body, Balance, Falls, Water & Crowds (`PER-01`–`PER-08`, 7 CI + 1 Gate):** [`person-body-balance.md` §7.1](person-body-balance.md#71-validation-table).
- **Motion, IK, Cabs, Climbing, Carrying & Tools (`PER-09`–`PER-14`, `PER-20`, `PER-21`, 8 CI):** [`person-motion-interaction.md` §5.1](person-motion-interaction.md#51-validation-table).
- **Physiology Light, Camera & Agent Player (`PER-15`–`PER-19`, `PER-22`, 5 CI + 1 Gate):** [`person-physiology-camera.md` §4.1](person-physiology-camera.md#41-validation-table).

*Permissive offline reference tools (never shipped, zero GPL):* SciPy / NumPy (BSD-3-Clause) for analytical verification
of de Leva inertia, LIPM/ICP trajectories, `HIC_15`, Tolani arm IK, Pandolf metabolic rate, and ISO 2631-1 `W_k` filter
frequency response. Zero GPL software or assets.

### 7.2 Stated-accuracy table (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does **not** capture | Stated accuracy (within regime) | Validated by |
| --- | --- | --- | --- | --- |
| **Anthropometry & rigid articulation** (`kn-person-body`) | ISO 7250-1 / SAE J833 / ANSUR II / de Leva (1996) 15-segment mass, CoM, inertia, joint ROM & peak isometric torque limits | Individual muscle-tendon Hill dynamics, soft-tissue wobble, spinal disc FEM | Segment mass sum: **exact**; standing $z_{\text{CoM}}$: **±1.5 %** vs de Leva/Winter | `PER-01`, `PER-05` |
| **Bipedal balance & moving platforms** (`kn-person-balance`) | Non-inertial 3D LIPM, ZMP, Capture Point stepping, VMC leg distribution, boot Bekker–Reece sinkage, wet/ice slip, Archimedes wading/swimming & `HIC_15` | Full neuromuscular reflex latency modelling, medical fracture biomechanics | Capture step: **±5 cm**; platform lean: **±1.5°**; snow sinkage: **±5 %**; `HIC_15` formula: **±1 %** (a check of the formula only); impact severity from impact speed and a calibrated material-pair table: **±10 %** of calibration, step-rate independent | `PER-02`–`PER-04`, `PER-06`, `PER-07` |
| **IK, controls, climbing & manual handling** (`kn-person-motion`, `kn-person-interact`) | 2-bone leg IK, 7-DOF Tolani arm IK, DLS torso lean, real-port force feedback, door clearance, ISO 2867 3-point climbing, NIOSH carry & ISO 11228 traction-limited push | Individual finger tactile force-closure mechanics, 2-person cooperative lifting (deferred) | End-effector IK: **< 1 mm**; control grip slip: **< 3 mm**; load/traction limits: **±1 %** | `PER-09`–`PER-14` |
| **Physiology light & vibration** (`kn-person-physio`) | Pandolf load-carriage metabolic rate, Skiba $W'$ fatigue, Gagge 2-node cold/heat comfort, ISO 2631-1 `W_k/W_d` ride vibration, IEC 60479-1 touch current | Cardiovascular hemodynamics, dehydration/nutrition/hunger, medical hypothermia trauma | Pandolf $M$: **±0.5 %**; Wind Chill $T_{\text{wc}}$: **±0.1 °C**; ISO 2631-1 `W_k`/`W_d`: **±0.5 dB** against the standard's table | `PER-15`–`PER-17` |

---

## 8. Crate boundaries, `--lab person` and phased implementation plan

### 8.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following `PLAN.md` §19.2 and `decisions.md` §9 (deep crates, feature folders, ≤ 800 lines/file, zero Bevy outside
`game`/`app`), the person forms Layer-2 group `person` depending **only** on `foundation` (`kn-units`, `kn-math`,
`kn-geom`), meeting physics, terrain, fluid, weather and networks strictly in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt
group person uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                  GROUP      RANK
kn-person-body           person     10
kn-person-balance        person     11
kn-person-motion         person     11
kn-person-interact       person     11
kn-person-physio         person     11
kn-person-crowd          person     11
kn-person                person     12
kn-couple-person         couple     21
kn-camera                game       31
kn-lab-person            game       32
```

*Build-speed payoff:* All five domain crates (`kn-person-balance`, `kn-person-motion`, `kn-person-interact`,
`kn-person-physio`, `kn-person-crowd`) share rank 11 and cannot depend on one another — editing arm IK or Pandolf
physiology never rebuilds balance, crowds, `kn-physics`, `kn-terrain`, or `kn-net`! The camera is `kn-camera`, the game crate `PLAN.md` §19.2 names, which lives cleanly in
`group game` (rank 31) so Bevy camera code never pollutes the headless simulation core.

| Crate | Responsibility | Feature folders (≤ 800 lines/file) |
| --- | --- | --- |
| `kn-person-body` | ISO 7250 / de Leva parametric anthropometry, 15-link / 14-joint descriptors, ROM & peak torque tables, `PostureState`, `ImpactEvent` & `HIC_15` | `anthro/`, `skeleton/`, `limits/`, `impact/` |
| `kn-person-balance` | Non-inertial 3D LIPM/ICP/ZMP solver, VMC leg torque distribution, terrain/slope/stair adaptation, wading/swimming propulsion, fall reflex & 3-stage physical get-up | `lipm/`, `platform/`, `vmc/`, `water/`, `fall_getup/` |
| `kn-person-motion` | Clean-room motion-matching database & search, polynomial inertialisation, 2-bone foot IK, 7-DOF Tolani arm IK, DLS torso lean, gaze hierarchy, 10-DOF `HandPose` | `clips/`, `matching/`, `foot_ik/`, `arm_ik/`, `gaze/`, `hand_pose/` |
| `kn-person-interact` | `GripAffordance` & `ClimbHold` registry, door-clearance sweep, cab entry/seating/`seat_belt` state machine, 3-point climbing, NIOSH carry & push/pull, tool-to-port bindings | `affordance/`, `cab/`, `climb/`, `carry/`, `tools/` |
| `kn-person-physio` | Pandolf (walking) and ACSM (running) metabolic rate, Skiba $W'$ fatigue, Gagge 2-node cold/heat comfort, ISO 2631-1 `W_k/W_d` biquads, IEC 60479-1 body impedance (the body as a network element, wired by `kn-couple-person`), time-skip advance | `metabolic/`, `fatigue/`, `thermal/`, `vibration/`, `hazards/` |
| `kn-person-crowd` | 4-tier LOD0–LOD3 manager, hysteresis promotion/demotion, Helbing–Molnár social-force avoidance, deterministic spatial grid, daily route schedules | `lod/`, `social_force/`, `routes/`, `grid/` |
| `kn-person` | Thin headless facade: `PersonWorld`, `PersonInput`, 5-phase deterministic step, save/restore serialisation, read-only render/audio snapshots | `world/`, `input/`, `snapshot/`, `save/` |
| `kn-couple-person` | Joins `kn-person` to `kn-physics` (`Drive`, `ExternalRow`, `BodyDamping`, `AddedInertia`), `kn-terrain` (`PatchQuery`/`Commit`), `kn-atmo`/`kn-water-surface`, `kn-weather`, `kn-net-*` & `damage-wear` | `physics_link/`, `terrain_link/`, `fluid_link/`, `net_link/`, `step/` |
| `kn-camera` | Bevy VOR-stabilised 1st-person camera, comfort clamps, Horizon Lock, 3rd-person collision-swept chase/orbit, direct click-and-drag control raycasting | `vor/`, `first_person/`, `third_person/`, `manip/` |
| `kn-lab-person` | Bevy `--lab person` interactive 6-bench harness, live ICP/ZMP/reach/ergonomics overlays, F3 budget panel, agent-player scripted walkthroughs | `benches/`, `overlay/`, `hud/`, `sim/` |

### 8.2 `--lab person` for the agent player

`kinetic --lab person` opens six interactive benches (`1`–`6`, `[`/`]` scale, `R` reset, `V` toggles 1st/3rd person,
`O` cycles ICP/ZMP → Reach/IK → Ergonomics/ISO 2631 overlays, `F3` budget panel):
1. **Bench 1 — Balance, Push, Stairs & Terrain:** Standing push-recovery pendulum, $20^\circ$ dry vs icy ramp, 180/380/
   480 mm test stairs, deep snow & 40% MC clay mud lanes, and physical fall + get-up demonstration.
2. **Bench 2 — Moving Platforms & Water Tank:** Accelerating flatbed truck (`±3 m/s²`, dry vs ice), swaying crane walkway
   with 20 m/s wind blower, pitching boat deck, and deep-water river/pool wading & life-jacket swim lane.
3. **Bench 3 — Cab Entry, Real Controls & Seat Belts:** Pickup cab and crane cab with real hinged doors, boarding steps,
   suspension `seat`, ECE R16 `seat_belt`, `steering_wheel`, `lever`s, `pedal`s, switches and crash-sled stop test.
   (The hinged door with its handle and lock is built, `decisions.md` §1263.)
4. **Bench 4 — 3-Point Climbing, Carrying & Hand Tools:** 4 m vertical `ladder` (dry/icy/broken-rail toggles), `5 / 20 /
   35 / 60 kg` test loads, concrete-vs-ice rolling truck push lane, and live `12 V` + `150 bar` test bench probed by
   on-foot `multimeter`, `test_gauge_kit` and torque `wrench_set`.
5. **Bench 5 — Physiology & Comfort Chamber:** Cold-wind chamber (`−10 °C`, `10 m/s`) beside a heated cab (`+20 °C`),
   steep muddy load-carry ramp for Pandolf/$W'$ fatigue, and rough-track rigid vs air-suspension `seat` ISO 2631-1 rig.
6. **Bench 6 — Monster Stress & Crowd Preview (P1–P5):** Live selector across 100 site workers, swaying cranes, 1,000
   LOD2 + 10k LOD3 crowd, 50 cab operators, and Everything-at-Once at `1×–8×` with F3 budgets and 1-vs-10-thread hash.

   (Benches 7, live machines, 8, tools in the hands, 9, slopes too steep to walk, and 10, running, jumping and crouching, are built beyond these six.)

### 8.3 Phased implementation plan (inside Phase 1i)

| Step | Crates & scope | Exit criteria |
| --- | --- | --- |
| **1i.0 — Core primitives** | `kn-physics`, `kn-constraint`, `kn-geom` (§2.2 table) | Ball drives toward a target, ball limits, bounded rows, kinematic supports, round and compound shapes, per-pair push-out cap, sleep with drives at rest: each with hand-value tests |
| **1i.1 — Articulated body & balance core** | `kn-person-body`, `kn-person-balance`, `kn-couple-person` (physics/terrain/water links) | `PER-01`–`PER-07` green; 15-link body passes `kn_physics::limits`, handles pushes, stairs, mud/snow, moving truck bed (one-way coupled), crane sway, water, falls & get-up with zero jitter; start and stop feel (`PER-19`) settled with the owner (§9.3) |
| **1i.2 — Motion, IK & interaction** | `kn-person-motion`, `kn-person-interact`, `kn-couple-person` (grasps/ports) | `PER-09`–`PER-14`, `PER-20`, `PER-21` green; hands track real wheels/levers/buttons/probes `< 3 mm`, cab entry & 3-point climbing solid, NIOSH carry & traction-limited push exact |
| **1i.3 — Physiology, crowds & camera** | `kn-person-physio`, `kn-person-crowd`, `kn-person`, `kn-camera` | `PER-08`, `PER-15`–`PER-19`, `PER-22` green; VOR camera clamps & Horizon Lock verified; 1,000 LOD2 + 10k LOD3 seamless & deterministic |
| **1i.4 — Lab, stress gate & agent player** | `kn-lab-person`, `kn-stress` scenes P1–P5 | P1–P5 meet 1× budgets & linear 8× scaling well under 6 GB RAM; 1-vs-10-thread & save/restore hashes bit-identical; 4 h P5 soak clean; agent player passes all 6 benches clean |

---

## 9. Technical risks, technical choices and open questions

### 9.1 Technical risks

1. **Joined islands and a halved pool:** Islands already run in parallel (`decisions.md` §20). The real risks are a
   person joining a machine's island (a serial ~0.12–0.14 ms a frame on that machine's chain for each person) and the
   pool giving small worlds half its threads. *Mitigation:* the one-way coupling rule and the reduced seated body
   (§5), sleeping idle NPCs, and the small-world pool rule, which people no longer fall under (`decisions.md` §969).
2. **Stiff control grasp oscillation on very light switches (`10 g` toggle lever on a `30 t` crane):** Directly coupling
   a `0.47 kg` hand to a `0.01 kg` toggle switch with a rigid constraint can ring if stiffness is unchecked.
   *Mitigation:* Small panel controls (`push_button`, `toggle_switch`, `rotary_control`) actuate via damped `Drive`
   targeting the switch's own kinematic detent while the hand tracks the fingertip affordance; only substantial moving
   bodies (`lever`, `steering_wheel`, `closure_panel`, `ladder`, carried loads) use bilateral `ExternalRow` grasps.
3. **Motion-matching clip bank licensing & clean-room hygiene:** Shipping third-party game animations or GPL/non-commercial
   mocap would violate our clean-room and licence rules. *Mitigation:* Build the `~4–6 min` base clip bank only from
   captures whose licence permits a sold product, or by clean-room procedural biomechanical synthesis, with **each
   clip's licence recorded** in `ASSETS-LICENSE.md`. The CMU motion-capture database is, as recalled, free for
   commercial products with a no-resale clause, which is **not** CC0, and SFU's terms must be checked (both from
   memory: verify before any clip is used).

### 9.2 Technical choices (recommended & decided here)

These engineering architecture decisions have clear physical and performance winners and are **decided as recommended**:

1. **15-segment / 14-joint (`10` `Ball` + `4` `Hinge`) Featherstone tree + visual procedural fingers:** Exact de Leva
   inertia, strict compliance with `kn_physics::limits` (dimensions `≥ 32 mm`, mass ratios `≤ 55`), and `O(n)` speed;
   avoids zero-mass dummy links and finger-ragdoll bloat. *Decision: Adopted.*
2. **Bounded `ExternalRow` grasps instead of `World::add_joint` onto vehicles/ladders:** Avoids `JointError::MassRatio`
   when gripping a 50-tonne crane (`106,000:1` vs `10,000:1` limit), prevents tree topology rebuilds on grab/release, and
   gives real finite grip strength naturally. *Decision: Adopted.*
3. **LIPM / ICP + $O(1)$ Jacobian-transpose Virtual Model Control + implicit `Drive` (instead of whole-body QP):** Gives
   exact moving-platform balance, capture stepping and zero 240 Hz jitter. The controller's arithmetic is about 3 µs a
   step; the full-detail person, body physics included, is about 27–31 µs (42–70 µs running or falling; estimates).
   Scales linearly to 100+ LOD0 people when each is its own island or one-way coupled. *Decision: Adopted.*
4. **4-tier LOD0–LOD3 crowd hierarchy (`15-link` → `1-body LIPM` → `30 Hz social-force` → `1 Hz route`):** Meets the
   1,000-visible / 10,000-world alive-city bar inside `≤ 0.9 ms/frame` and `≤ 14 MB` RAM with conserved state.
   *Decision: Adopted.*
5. **Two-person lifting deferred:** Single-person NIOSH limits (`≤ 50 kg` max, heavier loads via `jack`/winch/crane)
   align cleanly with single-player scope (`PLAN.md` §11.4, §12.3); co-op/NPC two-person carries stay out of scope.
   *Decision: Adopted.*
6. **Plan-based VOR camera filter (low band = the balance plan's CoM path) strictly read-only in `kn-camera`:** Preserves bit-identical physics determinism
   regardless of user comfort settings (`bob_scale`, `horizon_lock`, `fov_deg`) or 1st/3rd-person toggle.
   *Decision: Adopted.*

### 9.3 Gameplay questions (decided)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

**Clinic triggers, defined exactly (Q1 option B):** a severe impact by the impact-severity table (impact speed and
the surface pair's stiffness → HIC and peak g, calibrated against ASTM F1292 / EN 1177 drop data;
`person-body-balance.md` §4.3), a sustained crush force on the torso (the unchocked jack), and the airway under water
(drowning), each with a cited threshold; counted in integer steps. Not the solver's head acceleration, which is
surface-blind and changes 4.6× between 240 and 960 Hz. As built, drowning goes by the oxygen used
since the last breath (decision §961).

**Q5 — How snappy on foot? (decided: "real but responsive", accepted by the parent agent under the owner's
delegation, 2026-12-12; `docs/fidelity.md`, accepted additions).** A real body reaches
walking speed in about 0.85–1.1 s (human gait-initiation data: Brenière & Do 1986; Jian et al. 1993, from memory:
verify); first-person games usually take 0.1–0.2 s, which would need the centre of pressure 0.93 m behind the centre
of mass, a force no foot makes. **Default: "real but responsive"**: real acceleration, with an instant visible start
(the first CoP shift and torso lean on the very next step, the swing foot off within 0.10 s, a quick first step), a
camera that adds no lag, and a stop within one step; footstep sound on each real contact (`PER-19`). The alternative,
a small assisting force at the pelvis switchable off in a realistic mode, is a fake force and is not used.

The physics and solver architecture do not depend on these four choices (they are clean gameplay configuration layers),
but they materially shape how playing on foot feels. The owner's answers (`PLAN.md` §25): **Q1 option B** (light falls: tumble
and get up; severe accidents: wake at the clinic with a small fee and lost time; off in sandbox); **Q2 option B** (a
forgiving grip assist on by default, switchable off; real step heights and ladders still required); **Q3 option A**
(first person); a near lightning strike knocks the player out like a severe accident (`weather.md` §9.3 Q3). The
questions as first asked:

1. **Falls, crashes and hazards — injuries/knockout or pure dust-off recovery?**
   `kn-person-body` already computes real impact energy, peak $g$, `HIC_15`, crush force (e.g. a vehicle slipping off an
   un-chocked `jack`) and electrical touch current. When a severe impact happens (e.g. falling `8 m` off a crane boom or
   crashing unbelted at `70 km/h`):
   - *Option A — Physical fall + stagger & get up (no injury/death):* Even after a big fall, the body tumbles physically
     and gets back up after a brief daze; consequences stay focused on the damaged machine and lost time.
   - *Option B — Fade-to-clinic / base recovery on severe impacts (`HIC_15 > 1000` or crush/drowning), light falls just
     get up:* Adds real respect for ladders, harnesses, axle stands and seat belts (with a small career clinic fee and
     time skip, never permadeath), optional toggle off in Sandbox.
2. **How strict should climbing and steep-terrain footing be?**
   - *Option A — Authentic site safety (3-point climbing, icy rungs slippery, carrying `> 12 kg` blocks vertical ladders,
     falling possible if you jump recklessly or overload a corroded rail):* Rewards placing proper `step`s, `ladder`s
     with cages, and `handrail`s when building machines!
   - *Option B — Forgiving grip assist (on by default, toggleable off for hardcore):* Hands keep a generous safety margin
     on ladders and wet crane decks so players rarely fall accidentally while working at height, while still requiring
     real ladders/steps (`≤ 400 mm` rise) to reach tall cabs.
3. **Default camera on foot — first-person or third-person?**
   `PLAN.md` §12.3 already settles **first-person cab view** as the main driving/operating view. When walking **on foot**
   outside a vehicle, which should be the default (with one-key instant toggle between both)?
   - *Option A — First-person everywhere by default:* Seamless transition from walking up to a truck, pulling the door
     handle, climbing in, and grabbing the wheel, with natural close-up reading of held `multimeter` / `test_gauge_kit`
     displays.
   - *Option B — Third-person on foot by default, auto-switching to first-person inside cabs and when aiming hand tools:*
     Lets players see their full physical body balancing on terrain, carrying loads and climbing cranes, while keeping
     cab work first-person.
4. **Cold/heat discomfort & fatigue harshness in Career vs Sandbox:**
   - Should cold-weather hand shivering / winter-water chill and heavy-load $W'$ fatigue be **subtle diegetic cues +
     modest pace slowdown** (motivating cab heaters and hoists without ever interrupting a build/job), or stronger
     operational limits in Career (e.g. prolonged freezing rain outdoors eventually forcing a warm-up break inside a
     heated cab or workshop)?

---

## 10. References

Domain-specific biomechanics, robotics, ergonomics, physiology and vestibular references are listed in
[`person-body-balance.md` §8](person-body-balance.md#8-references),
[`person-motion-interaction.md` §6](person-motion-interaction.md#6-references), and
[`person-physiology-camera.md` §5](person-physiology-camera.md#5-references). Cross-cutting Kinetic references:

- [`docs/PLAN.md`](../PLAN.md) §§12.3, 13.3, 15.2, 17.1a, 17.6–17.7, 19.2, 20–24.
- [`docs/fidelity.md`](../fidelity.md), [`docs/agent-player.md`](../agent-player.md), [`docs/decisions.md`](../decisions.md) §§4, 9, 18–19.
- [`docs/design/terrain.md`](terrain.md), [`air-water.md`](air-water.md), [`machines.md`](machines.md), [`damage-wear.md`](damage-wear.md), [`weather.md`](weather.md), [`validation.md`](validation.md).
- [`docs/catalogue/cab.md`](../catalogue/cab.md), [`controls.md`](../catalogue/controls.md), [`tools.md`](../catalogue/tools.md), [`safety.md`](../catalogue/safety.md), [`structure.md`](../catalogue/structure.md), [`body.md`](../catalogue/body.md), [`towing.md`](../catalogue/towing.md), [`lifting.md`](../catalogue/lifting.md).

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-person.md` (§6.4, items 1–4, 13 and 25), applied here: the "zero new core
solver primitives" claim replaced by the list of primitives the core lacks, with a new step 1i.0 (§2.2, §8.3); the
island rule, one-way staggered coupling to supports at least 20 times the person's mass and the reduced seated body,
with P2 and P4 restated (§5); risk 1 restated as joined islands and the halved pool (§9.1); per-person cost about
27–31 µs a step, not 15 µs (§5, §9.2); clinic triggers defined exactly (§9.3); the motion-capture licence risk (§9.1).
The parent agent's choice of the player plus 6 full-detail workers in the shared frame is written in §5.2. How snappy
on-foot movement is (Q5) was then pending; it is now decided as "real but responsive" (below).
All cost figures are estimates priced from Spike R's measured costs.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): P3 is a stress
scene, not G1, whose people are the player plus 6 workers at full detail (C5); what the 0.6 ms row covers beside the
bodies' 0.2 ms, and the attribution written as "the parent agent" (S12); Q5 decided as "real but responsive" with no
assisting force; the scene header names the 4.0 P-units (S10).
