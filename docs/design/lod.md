# Simulation level of detail (LOD) design

Master architecture and cross-cutting specification for Kinetic's simulation level of detail (Phase 1j — step 9 of
[`docs/PLAN.md`](../PLAN.md) §17.7, the final core step before the full-core stress gate; plan sections 3.1, 5.1, 5.3a,
14.1, 17.1a, 17.3–17.7, 19.2, 20, 21, 22.4 and 24).

To keep every design document focused and well under 900 lines, the three domain LOD specifications live alongside this
master hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`lod-mechanical.md`](lod-mechanical.md)** | Mechanical LOD (`kn-lod-mech` + `kn-physics` / `kn-structure` hooks) | Welded rigid groups with full $3 \times 3$ composite inertia & dormant `Frame` space-frame stress; exact zero-DOF joint locking (Redon, Galoppo & Lin 2005); auto-compiled `ReducedTree` + Guyan/virtual-work equivalent wheel struts (Gillespie 1992); cached-manifold warm island sleeping/waking; multi-rate island stepping (`240 / 60 / 30 Hz`) with exact catch-up, impulse rescaling & cross-rate guard AABBs (Gear & Wells 1984; Constantinescu & Sandu 2007) |
| **[`lod-networks.md`](lod-networks.md)** | Network LOD (`kn-lod-net` + `kn-sparse` / `kn-net-core` hooks) | Degree-bounded sparse Kron reduction / Schur complement of idle linear subnetworks (Kron 1939; Dörfler & Bullo 2013); exact multi-port Ward / Thevenin–Norton equivalents for DC, three-phase AC, hydraulic, pneumatic and thermal circuits (Ward 1949; Ho, Ruehli & Brennan 1975); staggered multi-rate network stepping (`240 / 60 / 30 / 10 Hz`) with stiffness guards; exact back-substitution restoration of eliminated node potentials and element states |
| **[`lod-systems.md`](lod-systems.md)** | Other systems' LOD, statistical world & visual/audio hand-off (`kn-lod-systems`) | Per-tier degradation across terrain (`Macro LOD`), tyres/tracks/rail, engines (hybrid → pure MVEM → compiled map), electric machines, pack-level 2-RC storage, auto-compiled 6-DOF aero polars & hydrostatic tables, frozen ASTM E1049 rainflow stacks & dormant `DeformCage`, coarse synoptic weather, people/crowds (referencing `docs/design/person*.md`), per-computer Luau VMs at slower tick rates (`computers.md` §6), `10,000`-agent IDM/rail/water/air statistical world (LOD3), and unified `60 Hz` Hermite-interpolated renderer/audio/flow-view snapshots |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (`16.7 ms` frame) with
simulation budget **`≤ 8.0 ms/frame`** (`240 Hz` master clock = 4 ticks/frame), **zero frame hitches `> 16.7 ms`** on
transitions, spawns or faults, and peak total game memory strictly well under **6 GB**.

**Clean-room rule:** Every reduction law, multi-rate stability bound, equivalent-circuit derivation and validation case
comes from published engineering, physics and numerical-analysis literature. Nothing is derived from any other game,
and no GPL code or tool is used.

---

## 1. Principles: what may and may not be simplified (`PLAN.md` §24, `docs/fidelity.md`)

Kinetic's fidelity contract (`docs/fidelity.md`) sets one non-negotiable axiom: **"Far away is simpler, never
different."** Simulation LOD obeys six hard principles:

1. **Full detail wherever the player looks, occupies, or measures (`PLAN.md` §24):**
   - Any vehicle or machine the player is inside, operating, touching, viewing up close, inspecting through binoculars /
     a placed camera feed / the flow view, or measuring with an attached instrument (multimeter, clamp meter,
     oscilloscope, pressure gauge, flow meter, thermometer, data logger, or workshop test bench) is **hard-pinned to
     LOD0**.
   - What the player measures for real engineering work (`PLAN.md` §24.1) is **never** silently degraded by LOD. If an
     instrument or data logger is attached to a distant genset 5 km away, that genset stays at LOD0 (with a clear
     badge in the diagnostics/performance overlay showing why it is pinned).
2. **Exact conservation of physical invariants at every tier:**
   - Mass, linear and angular momentum, mechanical + potential energy, electrical charge (Coulombs), hydraulic oil
     volume ($\text{m}^3$), pneumatic gas mass ($\text{kg}$), fuel mass ($\text{kg}$), floodwater volume ($\text{m}^3$),
     thermal energy ($\text{J}$), and cumulative wear/fatigue/damage histories are **conserved across every LOD
     tier and every transition**.
   - A far truck still burns real fuel according to its own engine's compiled MVEM map; a leaking hydraulic seal still
     drains its real tank; a battery feeding headlamps still discharges and dies on schedule; a breached ship still
     floods and sinks.
3. **Zero implied systems (never faked):**
   - No reduced tier invents power, torque, drag coefficients, or fluids out of thin air (`PLAN.md` R21). Every
     LOD1/LOD2/LOD3 parameter (equivalent wheel rate $k_{\text{eff}}$, Ward admittance $\mathbf{Y}_{\text{eq}}$,
     6-DOF aero polar $C_D A(\beta)$, hydrostatic table $\nabla(T)$, MVEM fuel map $\dot{m}_f$) is **compiled
     algebraically from the vehicle's actual placed parts**. Unwiring a fuel pump stops a vehicle at LOD2 and LOD3 just
     as it does at LOD0.
4. **No teleporting, popping, or promotion shock:**
   - Going far and returning restores every joint coordinate, wheel spin angle, internal circuit potential, chamber
     pressure, cell SoC offset, `DeformCage` dent, and frozen rainflow stack smoothly — zero drop from the sky, zero
     suspension bounce, zero false fuse blow, and zero relief-valve slam.
5. **Determinism across LOD changes (`PLAN.md` §17.4):**
   - LOD selection, budget allocation, hysteresis timers, transition queues, and off-thread build uptake depend
     **exclusively** on deterministic simulation state and integer `step_index: u64` — **never on wall-clock time
     (`Instant::now()`), frame rate jitter, thread count, or `HashMap` iteration order**.
   - Two runs (1 thread vs 10 threads, or fast Mac vs slow Mac) execute the exact same LOD transitions on the exact
     same `step_index` and produce **bit-identical** simulation hashes.
6. **Separation from visual and audio LOD:**
   - The renderer's mesh/shadow/impostor LOD (`PLAN.md` §21.2) and audio voice LOD (§22.1) remain independent of
     `SimLod`, but always consume the simulation's own telemetry snapshot (`lod-systems.md` §4).

---

## 2. Five-tier simulation LOD architecture

All physical subsystems share one ordered tier enum (`SimLod`, defined in `kn-lod-core`) that maps directly onto the
scale targets of `PLAN.md` §3.1 and §17.1a:

| Tier | Target world population (`PLAN.md` §3.1) | Master cadence | Mechanical (`lod-mechanical.md`) | Networks (`lod-networks.md`) | Subsystems (`lod-systems.md`) | Approx. CPU / vehicle (M4, 1-thread) |
| --- | --- | --- | --- | --- | --- | --- |
| **LOD0 — Full** | Up to **100** pickup-scale (or **20** monster cranes/excavators) near player | **240 Hz** (4 ticks/frame) | Full Featherstone tree + `60 Hz` `Frame` stress + full contacts | Full unreduced components + Newton + port lines | 9–16 sample tyres, hybrid MVEM+crank, 512-panel aero/hydro, full `DeformCage`, active rainflow | `~250–600 µs/frame` |
| **LOD1 — Reduced** | **100 – 250** mid-range active vehicles/machines | **60 Hz** (1 tick/frame; stiff loops/hyd pinned 240 Hz) | Idle joints locked (inertia folded); `Frame` wake-on-overload | Exact **Kron reduction** of passive linear interior nodes (`d ≤ 4`) | 1-sample brush tyres, pure MVEM, 32-panel aero/hydro, rigid breakage, frozen rainflow | `~35–75 µs/frame` (`~8×` cheaper) |
| **LOD2 — Lumped** | Up to **1,000** vehicles in view | **30 Hz** (1 tick / 2 frames, Hermite visual pose) | **ReducedTree** (1–4 bodies + equivalent wheel struts / lumped boom) | **Ward / Thevenin–Norton** equivalents (`1–4` boundary buses) + exact reservoir balance | Lumped traction, compiled MVEM/aero/hydro tables, 10 Hz thermal/weather | `~8–18 µs/frame` (`~35×` cheaper) |
| **LOD3 — Statistical** | Up to **10,000** vehicles in the `128–512 km` world | **10 Hz** (staggered) / analytic time skip | Zero `kn-physics` bodies; 1D route-spline dynamics + IDM / rail blocks | Zero `kn-net` matrices; steady-state fuel, Coulomb & thermal balance | Analytic rolling/aero/grade resistance, conserved fuel/SoC/wear/flooding | `~0.08 µs/frame` (`~5,000×` cheaper) |
| **LOD4 — Asleep** | Unlimited parked / static machines | **0 Hz** (event wake) | `Tree::asleep == true` with cached warm-start contact manifolds | Frozen operating point + analytic parasitic drain / thermal decay on wake | Frozen wear/rainflow; wakes instantaneously on disturbance or player approach | `~0.005 µs/frame` |

*Headroom check for `1,000` town vehicles + `10,000` statistical routes (`L1`):*
`20` LOD0 (`~7.0 ms` 1-thread) + `180` LOD1 (`~9.0 ms` 1-thread) + `800` LOD2 (`~10.0 ms` 1-thread) + `10,000` LOD3
(`~0.8 ms` 1-thread) = `~26.8 ms` single-thread → **`~3.6 ms/frame` across 10 M4 cores** (well under the `8.0 ms`
simulation budget, leaving `> 12 ms` for rendering and headroom!).

---

## 3. Selection, priority and the deterministic budget manager

### 3.1 Hard LOD0 pin predicates (never downgraded)

Before budget sorting runs, `kn-lod-manager` evaluates deterministic boolean pins for every registered `SimEntityId`.
Any entity with `pin_mask != 0` is locked to **LOD0** (and counted against the work budget first):

| Bit | Pin predicate | Reason |
| --- | --- | --- |
| `0` | `PLAYER_OCCUPIED` | Player is seated in, driving, flying, or standing on/climbing the vehicle |
| `1` | `INSTRUMENT_ATTACHED` | Any engineering instrument, data logger, bench script, or `Explain mode` probe attached (`PLAN.md` §24) |
| `2` | `FLOW_VIEW_TARGET` | Entity is inside the active Flow View focus radius or highlighted power-chain (`PLAN.md` §14.4a) |
| `3` | `CAMERA_FOCUS_ZOOM` | Entity is targeted by a placed vehicle camera feed, photo-mode focus, or high-zoom optics (`angular_size > 8°`) |
| `4` | `PLAYER_REACH_TOOL` | Within on-foot interaction reach (`≤ 15 m`) for hand tools, doors, fuel nozzles, jump leads |
| `5` | `CONTACT_PROXIMITY` | Swept guard AABB overlaps any LOD0 entity (`lod-mechanical.md` §7.2) |
| `6` | `ACTIVE_TRANSIENT_FAULT` | Unrecoverable crash/rollover, active fire (`kn-fire`), electrical short/arc, stiff active hydraulic lift, or live structural fracture cascade (stays LOD0/LOD1 until settled) |
| `7` | `COUPLED_TETHER` | Physically coupled via tow bar, sling, trailer hitch, rail coupler, or live power/hose umbilical to a pinned entity (coupled trains/tows promote together as one `SimCluster`!) |

### 3.2 Deterministic priority score

Every unpinned entity $e$ receives a deterministic, quantised integer priority score `priority_q: u32` (lower = higher
priority, evaluated once every `4` ticks = `60 Hz` using `kn_math::det` math and fixed-point rounding to `1e-3` before
quantising so floating-point noise never swaps two entities):

$$S(e) = \frac{d_{\text{cam}}(e)}{w_{\text{vis}}(e)\,w_{\text{size}}(e)\,w_{\text{work}}(e)\,w_{\text{approaching}}(e)}$$

where:
- $d_{\text{cam}}(e)$ is 64-bit Euclidean distance from the active player/camera anchor (metres);
- $w_{\text{vis}} = 1.0$ inside camera frustum, $0.55$ outside frustum (behind player — still simulated, just demotes
  sooner while never disappearing!);
- $w_{\text{size}} = \text{clamp}(R_{\text{bound}} / 3.0,\; 0.5,\; 4.0)$ gives large cranes, ships and 100,000-part road
  trains proportionally larger transition distances than compact cars (based on visual angular span);
- $w_{\text{work}} = 1.4$ for player-owned working machines (running gensets, operating cranes/pumps) vs $1.0$ for
  ambient traffic;
- $w_{\text{approaching}} = 1.0 + 0.5\,\text{clamp}(-\dot{d}_{\text{cam}} / 30.0,\; 0.0,\; 1.0)$ grants a head start to
  fast oncoming vehicles (`40 m/s`) so they promote well before crossing near the player.

### 3.3 Fixed deterministic work-unit budget (never wall-clock time!)

A classic game-engine mistake is dynamically adjusting LOD from measured frame time (`Instant::now()`). That destroys
determinism (1-thread vs 10-thread and busy vs quiet machines diverge immediately, violating `PLAN.md` §17.4).

Instead, `kn-lod-manager` uses a **deterministic static work-unit budget** (`WorkUnits`, `u64`, calibrated once on the
target M4 Mac mini so `10,000 WU ≈ 1.0 ms` on 10 cores; default frame cap `SIM_BUDGET_WU = 65_000 WU ≈ 6.5 ms`, leaving
`1.5 ms` headroom inside the `8.0 ms` sim cap for transition work and terrain/weather):

1. Every entity computes its exact static cost estimate for each tier from its own part counts (pure integer formula):
   $$\text{WU}_0(e) = 12\,N_{\text{links}} + 3\,N_{\text{loops}} + 0.4\,N_{\text{net\_nodes}} + 0.08\,N_{\text{frame\_nodes}} + 8\,N_{\text{tyres}} + 25\,N_{\text{engines}}$$
   $$\text{WU}_1(e) = 12\,N_{\text{unlocked}} + 0.35\,N_{\text{kron\_boundary}} + 2\,N_{\text{tyres}} + 8\,N_{\text{engines}}, \qquad \text{WU}_2(e) = 60 + 4\,N_{\text{wheels}}, \qquad \text{WU}_3(e) = 1$$
2. Each `60 Hz` evaluation sorts unpinned entities deterministically by `(priority_q, entity_id)` (tie-breaking strictly
   on monotonic `SimEntityId`).
3. **Nominal distance/angular bands** propose each entity's ideal tier $L_{\text{ideal}}(e)$:
   - `LOD0`: $S(e) \le 120\text{ m}$ (or hard-pinned);
   - `LOD1`: $120\text{ m} < S(e) \le 320\text{ m}$;
   - `LOD2`: $320\text{ m} < S(e) \le 1{,}500\text{ m}$;
   - `LOD3`: $S(e) > 1{,}500\text{ m}$ (if route-eligible; otherwise `LOD2` or `LOD4 Asleep`).
4. **Deterministic budget enforcement:** Sum $\sum_e \text{WU}(e, L_{\text{ideal}})$. If the sum exceeds
   `SIM_BUDGET_WU`, walk unpinned entities from **lowest priority (highest `priority_q`) upward** and step down
   `LOD0 → LOD1`, then `LOD1 → LOD2`, then `LOD2 → LOD3` until $\sum \text{WU} \le \text{SIM\_BUDGET\_WU}$ (never
   demoting any hard-pinned LOD0 entity or any entity within the guaranteed inner LOD0 radius $d < 50\text{ m}$!).

### 3.4 Spatial and temporal hysteresis (zero tier oscillation)

To prevent a vehicle hovering at `120 m` from thrashing `LOD0 ↔ LOD1` every second, every boundary enforces **both** a
spatial deadband (`20–25%` wider demote radius than promote radius) and a minimum temporal dwell counted strictly in
master `240 Hz` ticks:

| Boundary | Promote threshold ($S(e) \le$) | Demote threshold ($S(e) \ge$) | Min dwell before demote | Pre-fetch off-thread trigger ($S(e) \le$) |
| --- | --- | --- | --- | --- |
| **LOD0 ↔ LOD1** | `120 m` | `155 m` (`+29%`) | `480` ticks (`2.0 s`) | `200 m` (warms `Frame` / unreduced `Lu`) |
| **LOD1 ↔ LOD2** | `320 m` | `400 m` (`+25%`) | `720` ticks (`3.0 s`) | `520 m` (rebuilds full `Lu` / `Frame` off-thread) |
| **LOD2 ↔ LOD3** | `1,500 m` | `1,850 m` (`+23%`) | `1,200` ticks (`5.0 s`) | `2,100 m` (pre-allocates `ReducedTree` + `Ward`) |

*Emergency bypass:* Hard pins (`CONTACT_PROXIMITY`, `INSTRUMENT_ATTACHED`, `PLAYER_OCCUPIED`, `ACTIVE_TRANSIENT_FAULT`)
bypass dwell timers and promote immediately!

---

## 4. Amortised transitions and hitch-free off-thread spawning

`PLAN.md` §3.1 and §22.4 demand **spawning under 50 ms with zero frames over 16.7 ms**, even when approaching,
boarding, editing or spawning a `100,000`-part vehicle (`L2`).

### 4.1 Deterministic transition work-unit queue

Non-emergency transitions enter a priority queue `TransitionQueue` sorted by `(urgency_class, priority_q, entity_id)`:
- **Urgency 0 (Synchronous):** Contact-proximity promotion, player boarding, instrument attachment, sudden fault/crash
  wake (always executes immediately on the current tick).
- **Urgency 1 (Normal promotion, LOD3 → LOD2 → LOD1 → LOD0):** Amortised up to **`MAX_TRANSITION_WU = 12_000 WU/frame`**
  (calibrated to `≤ 1.2 ms/frame` on M4). Typical cost: `~300 WU` for a pickup LOD2→LOD1 switch (up to `40` pickups
  transitioning smoothly per frame!), `~8,000 WU` for swapping a 100k-part vehicle's pre-built physics bodies.
- **Urgency 2 (Demotion, LOD0 → LOD1 → LOD2 → LOD3):** Amortised within the remaining transition budget (`≤ 4,000 WU/
  frame`), never starving promotions.

### 4.2 Deterministic off-thread preparation pipeline (speed-independent!)

Heavy structural and symbolic work — deserialising a vehicle save file, generating parametric collision shapes, running
`kn_structure::Frame::new` (which took `1.2 s` on Scene I's chassis, `decisions.md` §18), building `kn_sparse::Lu::symbolic`
and Kron Schur complements, or compiling MVEM/aero/hydro tables — **never runs inside the 60 Hz frame step**.

Generalising the exact pattern already proven in `crates/kn-stress/src/scenes/vehicle/groups.rs` (`FRAME_DELAY = 480`):

```text
  step_req: Entity crosses Pre-Fetch Ring (e.g., 520 m) OR Spawn requested
     │
     ├─► Enqueue deterministic PrepJob { job_id, entity_id, kind, take_up_tick = step_req + delay(kind) }
     │   Spawn on background PrepPool (low-priority rayon pool, outside sim thread pool)
     │
     │   ... simulation continues at 60 fps (0.0 ms main-thread stall!) ...
     │   ... even if PrepJob finishes in 18 ms on M4 Max or 110 ms on busy Mac,
     │       its result sits in an inbox slot untouched until take_up_tick! ...
     │
  take_up_tick:
     ├─► Main sim deterministically takes up completed PrepResult in ascending job_id order
     │   (blocks ONLY if a grossly overloaded machine missed the generous delay window — preserving
     │    exact bit-identical determinism regardless of CPU speed!)
     └─► Atomic state swap executes inside TransitionQueue (≤ 1.2 ms/frame!)
```

**Deterministic pre-fetch lead times (`delay(kind)`):**
- Standard vehicle (`≤ 200` parts) spawn / LOD2→LOD1 symbolic prep: **`12` ticks (`50 ms` = 3 frames)** — meets
  `PLAN.md` §3.1's `≤ 50 ms` spawn target with **zero** frame over `16.7 ms`!
- Heavy machine (`200–2,000` parts) symbolic prep: **`24` ticks (`100 ms` = 6 frames)**.
- Monster 100,000-part vehicle (`L2`, Scene I) full `Frame` + `31,299`-node `Lu` prep: **`480` ticks (`2.0 s`)** —
  at `40 m/s` approach speed, `2.0 s` is `80 m`, comfortably inside the `520 m → 320 m` (`200 m`) pre-fetch ring so
  everything is already warm in memory *before* the player arrives!
- **Despawning / memory eviction:** When an entity demotes to LOD2/LOD3 or despawns, its evicted `Lu` and `Frame`
  buffers are handed off to the background drop thread (`drop_tx.send(heavy_bufs)`) so even `Vec` deallocation/munmap
  never hitches a frame, while retaining compact `LodRestoreSnapshot` + `StatAgentState` (`~1–4 KB` per vehicle).

---

## 5. Proof: monster scenes (`L1`–`L5`), budgets, memory and determinism

All five LOD monster scenes (**L1–L5**) run as headless benches in `kn-stress` (`just stress lod`) and interactive
benches in `--lab lod`, measured in release mode on the Apple M4 Mac mini (10 cores, 16 GB RAM, 60 fps = `16.7 ms`
frame, 240 Hz master clock, strictly well under **6 GB** total process RAM).

### 5.1 Monster scene definitions

| ID | Scene | Size at 1× (aligned with `PLAN.md` §3.1 & §17.1a) | What it stress-tests |
| --- | --- | --- | --- |
| **L1** | **Living Town: 1,000 Vehicles + 10,000 World Traffic** | `1,000` simulated vehicles in a `4 × 4 km` town (**20** LOD0 near player + **180** LOD1 mid-range + **800** LOD2 cruising across town) + **`10,000`** LOD3 statistical vehicles/trains/ships across the `128 km` route graph, with the camera driving a `40 m/s` loop through the centre | Budget manager sorting, hysteresis stability, staggered `240/60/30/10 Hz` multi-rate stepping, Kron & Ward equivalents, continuous LOD3↔LOD2↔LOD1↔LOD0 promotion/demotion streams with zero hitches |
| **L2** | **100,000-Part Vehicle Approached, Boarded & Edited** (`PLAN.md` §17.1a) | Scene I road train (**100,080** welded parts, `360` rigid groups, `1,644` bodies, **`12,800` cables**, **`8,500` hoses**, `31,299` nodes) starts `4 km` away at LOD3, player approaches at `40 m/s` (`LOD3 → LOD2 → LOD1 → LOD0`), boards the cab, deletes a part (edit re-split), breaks a weld, then flies back to `4 km` | Off-thread `Frame` + `Lu` pre-fetch & deterministic `480`-tick uptake, zero-hitch promotion (`≤ 16.7 ms`), exact weld-stress & fluid/charge restoration, memory eviction on departure |
| **L3** | **50-Machine Active Construction Site** | **50** heavy working machines in a `500 × 500 m` quarry/site: `10` all-terrain cranes lifting slung loads, `10` hydraulic excavators digging terrain, `10` bulldozers/loaders, `15` articulated dump trucks hauling, `5` paralleled `250 kVA` gensets; player patrols site & attaches oscilloscope/pressure gauge to random machines | Mixed LOD0/LOD1/LOD2 on coupled stiff hydraulic/rope machines, joint locking on idle booms/outriggers, `INSTRUMENT_ATTACHED` hard pin, active-digging vs cruising terrain LOD |
| **L4** | **5,000-Bus AC Town Grid + 100 Vehicles Fault Wake** | Stress Scene D (`5,000`-bus 3-phase AC grid, `20,628` nodes, `85%` Kron-reduced across `50` feeders) + `100` EVs/gensets connected to the grid; a moving lightning storm (`weather-precip.md`) injects bolted 3-phase and line-to-earth faults every `2 s` | Sparse Kron reduction (`Complex` phasors), validity-band invalidation, instantaneous fault wake-up & breaker discrimination (`≤ 16.7 ms` worst frame), exact interior potential recovery |
| **L5** | **LOD Everything-at-Once** | `1×` 100k-part vehicle + `1,000` town vehicles (`20` LOD0) + `10,000` LOD3 world routes + `20` active construction machines + `5,000`-bus Kron-reduced AC grid + continuous off-thread spawn/despawn stream (`2` vehicles/s) | Full end-to-end Phase 1j core integration under simultaneous transitions, spawns, faults, and multi-rate coupling |

### 5.2 Per-frame CPU budgets (at 1×), 1×–8× scaling and peak memory

Times are **per rendered 60 fps frame** (4 master 240 Hz ticks), reporting both **LOD Overhead** (budget manager,
transitions, Kron/Ward/stat updates) and **Total Sim** (entire world: physics + networks + terrain + machines + fluid +
damage + weather + LOD):

| Scene | LOD Overhead Avg (1×) | Total Sim Avg (1×) | Total Sim Worst / Transition Hitch (1×) | Peak Total Process RAM (1× / 4× / 8×) | 2× Total Sim | 4× Total Sim | 8× Total Sim | Scaling `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **L1 — 1,000 Town + 10k World** | **≤ 0.45 ms** | **≤ 5.8 ms** | **≤ 10.5 ms** (`< 16.7 ms`) | **≤ 420 MB** / `≤ 1.3 GB` / `≤ 2.5 GB` | ≤ 10.5 ms* | ≤ 19.5 ms* | ≤ 38.0 ms* | ≤ 7.2× |
| **L2 — 100k-Part Approach/Board** | **≤ 0.35 ms** | **≤ 7.2 ms** | **≤ 14.5 ms** (`< 16.7 ms` on board/edit) | **≤ 310 MB** / `≤ 0.9 GB` / `≤ 1.7 GB` | ≤ 14.0 ms | ≤ 28.0 ms | ≤ 55.0 ms | ≤ 8.2× |
| **L3 — 50-Machine Construction Site** | **≤ 0.40 ms** | **≤ 6.5 ms** | **≤ 11.5 ms** (`< 16.7 ms`) | **≤ 380 MB** / `≤ 1.2 GB` / `≤ 2.3 GB` | ≤ 12.8 ms | ≤ 25.5 ms | ≤ 50.0 ms | ≤ 8.1× |
| **L4 — 5,000-Bus Grid Fault Wake** | **≤ 0.25 ms** | **≤ 2.8 ms** | **≤ 8.5 ms** (`< 16.7 ms` on fault) | **≤ 180 MB** / `≤ 0.5 GB` / `≤ 0.9 GB` | ≤ 5.6 ms | ≤ 11.2 ms | ≤ 22.5 ms | ≤ 8.2× |
| **L5 — Everything-at-Once** | **≤ 0.65 ms** | **≤ 8.0 ms** | **≤ 12.0 ms** (`PLAN.md` §17.3's everything-at-once worst; **zero frame `> 16.7 ms`**) | **≤ 780 MB** / `≤ 2.3 GB` / **`≤ 4.4 GB`** | ≤ 15.8 ms | ≤ 31.5 ms | ≤ 62.0 ms | ≤ 8.0× |

*\*Note on `L1` scaling:* In `just stress lod` scaling sweeps (`1×–8×`), `SIM_BUDGET_WU` is scaled by `k` to measure
true algorithmic scaling of `k×` simultaneous vehicles; in live play, `SIM_BUDGET_WU` stays fixed at `65,000 WU` so a
`4×` denser city smoothly caps frame time at **`≤ 8.0 ms`** by demoting peripheral vehicles earlier!

**Peak memory proof against the 16 GB Mac / 6 GB cap (`PLAN.md` §3.1, `decisions.md` §17):**
- Evicting `kn-sparse::Lu` (`~95 MB` on a 100k-part vehicle) and `kn-structure::Frame` (`~45 MB`) below LOD1 keeps
  even **L5 at 1×** under **`780 MB`** (leaving `> 5.2 GB` free for Bevy textures, terrain tiles and audio inside the
  6 GB ceiling), and even **L5 at 8×** (`8,000` town vehicles + `80,000` statistical routes + `8` 100k-part vehicles!)
  at **`≤ 4.4 GB`**, well inside `kn-stress`'s `6 GB` memory guard!

### 5.3 Strict determinism rules (`PLAN.md` §17.4)

1. **Zero wall-clock inputs:** `kn-lod-*` forbids `std::time::Instant` and `SystemTime` (enforced by clippy/review).
   Every budget cap is integer `WorkUnits`; every dwell/pre-fetch delay is integer `u64` master ticks.
2. **Transcendentals via `libm`:** All distance, angular-span, Hermite, ZOH exponential and polar evaluations call
   `kn_math::det` (`libm`).
3. **Zero `HashMap` / `HashSet` iteration:** Entity registries, `IslandRateSlot`s, `KronBlock`s, `WardEquivalent`s,
   `StatAgentState`s and `TransitionQueue`s live in dense `Vec`s or `BTreeMap`s ordered by deterministic `SimEntityId`,
   `JointId`, `ComponentId` and `JobId`.
4. **Deterministic off-thread uptake:** Worker threads return pure-data `PrepResult`s that are inserted strictly at
   `take_up_tick` in ascending `JobId` order, so thread scheduling speed never alters a single bit.
5. **Gate proof:** `just stress lod` hashes `(sim_lods, body_poses, wheel_angles, network_potentials, conserved_fuel_charge_oil,
   stat_agents)` at **1 thread vs 10 threads** across L1–L5 and asserts **exact 0-bit difference**, plus exact
   save/restore round-trip bit equality and a 4-hour L5 soak test with flat RAM and zero NaNs.

---

## 6. Master validation summary and stated-accuracy table

### 6.1 Validation suite (`18` cases: `15` CI + `3` Gate)

All 18 cases test conserved quantities or uninterrupted-LOD0 reference twins (zero golden traces, `PLAN.md` R7):
- **Mechanical LOD (`LOD-01`–`LOD-06`, 5 CI + 1 Gate):** [`lod-mechanical.md` §9](lod-mechanical.md#9-mechanical-lod-validation-cases-lod-01-to-lod-06).
- **Network LOD (`LOD-07`–`LOD-12`, 5 CI + 1 Gate):** [`lod-networks.md` §8](lod-networks.md#8-network-lod-validation-cases-lod-07-to-lod-12).
- **Subsystem LOD & Statistical World (`LOD-13`–`LOD-18`, 5 CI + 1 Gate):** [`lod-systems.md` §6](lod-systems.md#6-subsystem-lod-validation-cases-lod-13-to-lod-18).

### 6.2 Stated-accuracy table (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does **not** capture | Stated accuracy (vs uninterrupted LOD0 twin) | Validated by |
| --- | --- | --- | --- | --- |
| **Simulation LOD — Mechanical** (`kn-lod-mech`) | Welded rigid groups, exact zero-DOF joint locking, auto-compiled equivalent suspension (`ReducedTree`), warm island sleeping, `240/60/30 Hz` multi-rate stepping with cross-rate promotion | Unmodelled high-frequency bushing/door rattle at LOD2; full 3D off-road rock crawling at LOD3 | Momentum/energy conservation across switches: **≤ 0.2 %**; static ride height: **≤ 1 mm**; far-and-back position/speed over 60 s: **≤ 0.5 %**; zero pop on restore | `LOD-01`–`LOD-06` |
| **Simulation LOD — Networks** (`kn-lod-net`) | Exact sparse Kron reduction (DC & 3-phase AC phasor), multi-port Ward/Norton equivalents, exact Coulomb/oil-volume/air-mass/thermal conservation, fault wake-up & exact interior node recovery | Sub-16 ms high-frequency switching ripples on unpinned far vehicles at LOD2 | Kron reduction & interior recovery: **≤ 1e-10**; far-and-back battery SoC & voltage: **≤ 0.5 %**; hydraulic oil volume: **≤ 1e-10 m³**; fault trip timing: **±1 step** | `LOD-07`–`LOD-12` |
| **Simulation LOD — Subsystems & Statistical World** (`kn-lod-systems`) | Pure MVEM & compiled engine/aero/hydro tables, frozen ASTM E1049 rainflow stacks, dormant `DeformCage`, 10,000-agent IDM/rail/water/air route physics & time skips | Fine-patch `0.125 m` rut carving by distant cruising traffic (`> 320 m`); full 3D wave slamming beyond LOD1 | Far-and-back fuel burn: **≤ 1.5 %**; aero drag & boat $GM$: **≤ 3 %** / **≤ 1 %**; rainflow fatigue cycles: **exact**; zero measurement error on pinned LOD0 instruments | `LOD-13`–`LOD-18` |

---

## 7. Crate boundaries, `--lab lod` and phased implementation plan

### 7.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following `PLAN.md` §19.2 and `decisions.md` §9 (deep crates, feature folders, ≤ 800 lines/file, zero Bevy outside
`game`/`app`), LOD forms a clean Layer-2 group `lod` whose domain crates sit cleanly alongside sibling solver groups
and meet all solvers strictly inside `group couple`:

```text
# Additions to crates/kn-guard/layers.txt (building on Phase 1c–1i groups)
group lod uses foundation physics networks
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP      RANK
kn-lod-core            lod        15
kn-lod-mech            lod        16
kn-lod-net             lod        16
kn-lod-systems         lod        16
kn-lod-manager         lod        17
kn-couple-lod          couple     22
kn-lab-lod             game       32
```

*Build-speed & layering advantages:*
- The `lod` group uses `physics` and `networks` (its ranks start at 15, above both), because `kn-lod-mech` plans
  `kn-physics` island rates and `kn-lod-net` builds `KronBlock<S: kn_net_core::Scalar>` (consistency.md §1). `kn-lod-core`
  (rank 15) holds `SimLod`, `SimEntityId`, `WorkUnits`, pin bitflags, and snapshot traits — zero
  dependency on any physics or network crate!
- `kn-lod-mech`, `kn-lod-net`, and `kn-lod-systems` share **rank 16** and cannot depend on one another — editing Kron
  reduction never rebuilds `ReducedTree`, statistical IDM traffic, `kn-physics`, or `kn-net-*`!
- `kn-lod-manager` (rank 17) owns priority scoring, hysteresis, the deterministic work-unit budget, `TransitionQueue`,
  and the deterministic off-thread `PrepPool` uptake scheduler.
- `kn-couple-lod` (rank 22, above every domain couple crate at 21) is the sole crate orchestrating LOD transitions across `kn-physics`, `kn-structure`,
  `kn-net-*`, `kn-terrain`, `kn-tyre`/`kn-track`/`kn-rail`, `kn-engine`/`kn-storage`, `kn-aero-*`/`kn-hydro`,
  `kn-fatigue`/`kn-impact`/`kn-wear`, `kn-weather`, and `kn-person*`.

| Crate | Responsibility | Feature folders (≤ 800 lines/file) |
| --- | --- | --- |
| `kn-lod-core` | `SimLod`, `SimEntityId`, `PinMask`, `WorkUnits`, `LodEnergyLedger`, common transition & snapshot traits | `tier/`, `budget/`, `pin/`, `snapshot/` |
| `kn-lod-mech` | Joint-locking eligibility & momentum folding, `ReducedTree` & equivalent strut compiler, `IslandRateSlot` planner, warm sleep cache | `lock/`, `reduced/`, `multirate/`, `sleep/` |
| `kn-lod-net` | Degree-bounded sparse Kron builder & validity-band checker, Ward / Norton extractor, multi-rate cadence & exact internal state restorer | `kron/`, `ward/`, `multirate/`, `restore/` |
| `kn-lod-systems` | Compiled MVEM/aero/hydro tables, frozen rainflow & dormant `DeformCage` adapters, LOD3 `StatAgentState` IDM/rail/water/air integrator, unified render/audio snapshot packer | `tables/`, `damage_hold/`, `stat_world/`, `handoff/` |
| `kn-lod-manager` | Priority scorer, spatial/temporal hysteresis, deterministic `WorkUnits` allocator, `TransitionQueue`, deterministic off-thread `PrepPool` & drop thread | `score/`, `hysteresis/`, `alloc/`, `queue/`, `prep/` |
| `kn-couple-lod` | Master multi-rate simulation step driver joining `kn-lod-manager` to all Phase 1a–1i solvers and emitting double-buffered visual/audio snapshots | `step/`, `mech_link/`, `net_link/`, `sys_link/`, `spawn/` |
| `kn-lab-lod` | Bevy `--lab lod` interactive benches, live LOD-tier colour overlay, far-and-back conservation diff HUD, transition/off-thread profiler & F3 budget panel | `benches/`, `overlay/`, `hud/`, `sim/` |

### 7.2 `--lab lod` for the agent player

`kinetic --lab lod` opens five interactive benches (`1`–`5`, `[`/`]` scale, `R` reset, `V` cycles PBR / LOD-tier colour
tint [LOD0 green, LOD1 cyan, LOD2 amber, LOD3 blue, LOD4 grey] / Kron-boundary network view / multi-rate cadence view,
`I` attaches a virtual oscilloscope pin to any targeted vehicle, `F3` budget & transition-queue panel):
1. **Bench 1 — Far-and-Back Conservation Twin:** Two identical pickups (one pinned LOD0 ghost, one cycling
   `LOD0 → LOD1 → LOD2 → LOD3 → LOD0` as you fly the camera out to `3 km` and back) with live delta readouts for
   position, energy, fuel, battery SoC, oil volume and ride height.
2. **Bench 2 — Kron Reduction & Grid Fault Bench:** 200-bus AC/DC harness with live eliminated-interior vs boundary
   visualisation; throw a fault switch and watch instant wake-up and exact breaker trip with zero frame spike.
3. **Bench 3 — 100,000-Part Vehicle Approach & Board (`L2`):** Fly from `4 km` toward the 100,080-part road train,
   watch the pre-fetch bar complete off-thread before arrival, board, delete a part, and verify zero frame `> 16.7 ms`.
4. **Bench 4 — 50-Machine Construction Site (`L3`):** Walk and drive among 50 cranes, excavators, trucks and gensets;
   attach a pressure gauge to a distant crane (`I`) and verify it pins immediately to LOD0.
5. **Bench 5 — Living Town & Monster Stress Preview (`L1`, `L4`, `L5`):** Interactive selector at `1×..8×` with live
   per-tier counts, `WorkUnits` bar, RAM readout and 1-vs-10-thread determinism hash check.

### 7.3 Phased implementation plan (Step 9 of `PLAN.md` §17.7, after the stress gate rounds)

LOD lands as **Phase 1j** (Step 9 of `PLAN.md` §17.7), immediately after the stress gate rounds (`decisions.md` §§12–18)
and domain cores (Steps 2–8), and directly before the **whole-core Phase 1 exit gate** (before Phase 2 starts):

| Sub-phase | Scope & hooks | Exit criteria |
| --- | --- | --- |
| **1j.1 — Core, Manager & Off-Thread Prep** | `kn-lod-core`, `kn-lod-manager` (priority, hysteresis, `WorkUnits` allocator, `TransitionQueue`, deterministic `PrepPool`) | Unit tests for deterministic priority/hysteresis/budget; speed-independent `take_up_tick` test passes under artificial worker sleep |
| **1j.2 — Mechanical LOD & Multi-Rate Physics** | `kn-lod-mech` + 4 hooks in `kn-articulation`/`kn-physics` (island rates, joint lock/unlock, atomic swap, warm sleep cache) | `LOD-01`–`LOD-06` green; zero contact-rate spikes; 1-vs-10-thread hash identical |
| **1j.3 — Network LOD (Kron, Ward & Multi-Rate)** | `kn-lod-net` + `kn-sparse::Lu::schur_complement` + `kn-net-core` component cadence & Kron attach/detach | `LOD-07`–`LOD-12` green; 5,000-bus grid fault wake `< 16.7 ms`; exact oil/charge conservation |
| **1j.4 — Subsystem LOD, Statistical World & Handoff** | `kn-lod-systems`, `kn-couple-lod` (MVEM/aero/hydro tables, frozen rainflow, 10k LOD3 world, Hermite visual/audio snapshots) | `LOD-13`–`LOD-18` green; zero visual pop across `LOD0 ↔ LOD2`; 10k LOD3 `< 0.15 ms/frame` |
| **1j.5 — `--lab lod`, Stress Gate `L1`–`L5` & Full-Core Re-Gate** | `kn-lab-lod`, `kn-stress` scenes `L1`–`L5` (`1×..8×`), 4-hour `L5` soak, then **full Phase 1 core stress gate re-run** across all scenes (`A`–`I`, `T`, `C`, `M`, `AW`, `DW`, `W`, `P`, `L`) | All `L1`–`L5` budgets (`≤ 8 ms` sim, zero frame `> 16.7 ms`, RAM `< 6 GB`) met; 1-vs-10-thread & save/restore hashes bit-identical; agent player plays `--lab lod` clean; **Phase 1 exit gate signed off** |

---

## 8. Technical risks, technical choices and open questions

### 8.1 Technical risks

1. **Multi-rate instability on unexpected stiff couplings:** A player can build an exotic contraption (e.g., a
   pneumatic spring coupled to a very light hinged arm) whose natural frequency exceeds `60 Hz` stability when demoted
   to LOD1. *Mitigation:* Every island computes its stiffest joint/port stability number $\max(\omega_h h, |\dot{q}| h)$
   at compile/transition time; any island violating the stability bound (`lod-mechanical.md` §7.3, `lod-networks.md` §5)
   refuses rate reduction (keeps `240 Hz` while still benefiting from joint locking and Kron reduction!).
2. **Dense fill-in during Kron reduction of meshed vehicle harnesses:** Eliminating a high-degree ground busbar would
   turn a sparse harness into a dense matrix. *Mitigation:* Strict degree cap $d(k) \le 4$ (`lod-networks.md` §3.2)
   guarantees bounded sparsity (`≤ 6` new edges per eliminated node) and deterministic fill.
3. **Off-thread pre-fetch miss during instantaneous fast-travel or camera cuts:** Teleporting the camera (`PLAN.md`
   §12.3 fast travel or switching to a distant vehicle camera) jumps `50 km` in 1 frame, bypassing the `200 m` approach
   pre-fetch ring. *Mitigation:* Fast travel already uses a clean brief fade/transition (`< 50 ms` for normal vehicles),
   and switching to a distant placed vehicle camera pins that vehicle at LOD0 continuously while its feed is active on
   a dashboard screen (or runs a deterministic 12-tick warm-up on camera switch).

### 8.2 Technical choices (recommended and decided here)

These six engineering decisions have clear architectural winners and are **decided as recommended**:

1. **Deterministic static `WorkUnits` budget instead of wall-clock adaptive LOD:** *Decided.* Wall-clock adaptation
   breaks bit-identical 1-vs-10-thread and cross-machine determinism (`PLAN.md` §17.4); static `WorkUnits` calibrated
   to M4 gives bounded frame time *and* 100% deterministic LOD transitions.
2. **Power-of-two staggered multi-rate divisors (`1, 4, 8` → `240, 60, 30 Hz`) with synchronous guard-AABB promotion:**
   *Decided.* Exact integer multiples of the master `240 Hz` clock eliminate fractional-step drift, flatten CPU load
   across all 4 ticks per frame, and guarantee zero cross-rate contact seams.
3. **Degree-bounded (`d ≤ 4`) sparse Kron reduction over dense boundary-only Schur complements:** *Decided.* Eliminates
   `> 80%` of passive nodes in vehicle harnesses, hoses and radial AC feeders with zero fill-in explosion and exact
   $O(|i|)$ interior recovery.
4. **Deterministic fixed-step off-thread uptake (`take_up_tick = req + delay`) patterned on `groups.rs`:** *Decided.*
   Eliminates all spawn/approach/factorisation hitches above `16.7 ms` while keeping simulation bits 100% invariant to
   worker-thread timing.
5. **Auto-compiled LOD2/LOD3 reduced models (equivalent struts, Ward equivalents, MVEM maps, aero polars, hydrostatic
   tables) from each vehicle's real placed parts:** *Decided.* Enforces `PLAN.md` R1/R2/R21 — zero hand-tuned per-vehicle
   LOD proxies and zero implied systems.
6. **Evicting `kn-sparse::Lu` and `kn-structure::Frame` below LOD1 while keeping `LodRestoreSnapshot` and dormant
   `DeformCage`s:** *Decided.* Saves `~140 MB` per distant 100,000-part vehicle (keeping peak RAM well under `6 GB`)
   while losing zero state or dents on return.

### 8.3 Questions on world feel (decided as recommended 2026-12-11; the owner may override)

These four are mostly performance policy, so they are taken as recommended rather than added to the owner's queue:
(1) up to 24 full-detail vehicles are guaranteed within 120 m, scaling up to 100 light ones inside the work budget;
(2) the player's unattended machines far away drop to LOD2, still conserving fuel and power and waking on a fault,
with an opt-in "keep full detail" pin for at most 4 machines; (3) all ambient traffic keeps fully persistent seeded
schedules (about 1.3 MB in a save); (4) at most 4 remote camera feeds are live at once. The original questions follow.


These four questions do not block the technical architecture (they are clean configuration knobs in `kn-lod-manager`),
but they directly shape how the alive world feels and how much of the M4's `8 ms` budget goes to near vs wide detail
(the original wording, kept for the record; all four were taken as recommended above):

1. **Guaranteed full-detail (LOD0) count near the player:**
   `PLAN.md` §3.1 lists a target of **100** detailed vehicles near the player at full fidelity, whereas a dense town or
   construction site (`L1` / `L3`) with `20–30` vehicles at LOD0 (`≤ 120 m`) and `180+` at LOD1 (`120–320 m`, visually
   indistinguishable from LOD0 outside close inspection!) leaves far more CPU headroom for `100,000`-part player
   creations and complex hydraulics.
   - *Option A (Recommended):* Guarantee **up to 24 LOD0 vehicles** within `120 m` (scaling dynamically up to `100`
     lightweight vehicles when total `WorkUnits` fit inside the `65,000 WU` cap) plus **1,000** simulated vehicles in
     view (`LOD1 + LOD2`) and **10,000** statistical world agents (`LOD3`).
   - *Option B:* Guarantee a hard floor of **100 LOD0 vehicles** simultaneously regardless of distance (higher CPU
     share dedicated to ambient near traffic, leaving less budget for player-built monster machines).
2. **Player-owned unattended working machines far across the map:**
   Suppose the player leaves a `250 kVA` genset running to power a town hospital or leaves a crane/pump running at a
   quarry, then drives `15 km` away. By default, our design keeps that machine **truly running at LOD2** (real Ward
   AC/hydraulic equivalent, real fuel burn, real grid load sharing, waking to LOD1/LOD0 on fault or when viewed via
   remote telemetry/camera).
   - Should unattended player-owned machines far away (`> 400 m`) demote cleanly to **LOD2** (conserving fuel, grid
     power, and trips automatically — recommended), OR should the player get an opt-in **"Keep Full Detail" pin** on
     selected machines (up to a small cap, e.g. 4 machines) for long-range unattended engineering experiments?
3. **Persistence of ambient AI traffic vs player fleet at LOD3:**
   Player-owned vehicles, trailers, and broken-down/contract vehicles are **always 100% persistent** across the entire
   `128 km` map and across saves. For the `10,000` ambient AI commuters/trucks/ships/trains at LOD3:
   - *Option A (Recommended):* Fully persistent seeded world schedules (the same freight train or coastal ferry you saw
     at the harbour genuinely travels the line to the next town on its real fuel and schedule, persisted compactly at
     `~1.28 MB` total in the save file!).
   - *Option B:* Persistent only for major lines (trains, ships, aircraft, heavy haulage) while ordinary local car
     traffic recycles smoothly outside `2 km` to keep saves smaller.
4. **Remote vehicle camera feeds (`PLAN.md` §12.3) and LOD pinning:**
   Players can place cameras on vehicles and display their feeds on in-cab screens or remote monitors. Viewing a
   distant crane's boom camera pins that crane to **LOD0** so every moving cable and load is exact. Should there be a
   soft cap on simultaneously live remote camera feeds (e.g. **4 active feeds**) so a player cannot accidentally pin
   50 distant 100,000-part vehicles to LOD0 at once, or allow unlimited pins with an in-HUD performance warning?

---

## 9. References

Domain-specific references are listed in [`lod-mechanical.md` §10](lod-mechanical.md#10-references),
[`lod-networks.md` §9](lod-networks.md#9-references), and [`lod-systems.md` §7](lod-systems.md#7-references).
Cross-cutting Kinetic design references:

- [`docs/PLAN.md`](../PLAN.md) §§3.1, 5.1, 5.3a, 12.3, 14.1–14.4a, 17.1a–17.7, 19.2, 20, 21, 22.4, 24.
- [`docs/fidelity.md`](../fidelity.md) and [`docs/decisions.md`](../decisions.md) §§4, 9, 12–19.
- [`docs/design/terrain.md`](terrain.md), [`tyres-tracks-rail.md`](tyres-tracks-rail.md), [`machines.md`](machines.md),
  [`air-water.md`](air-water.md), [`damage-wear.md`](damage-wear.md), [`weather.md`](weather.md),
  [`validation.md`](validation.md), and `docs/design/person*.md`.
