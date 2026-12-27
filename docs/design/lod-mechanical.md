# Mechanical simulation level of detail

Detailed mathematical models, data layouts, solver interfaces and validation cases for Kinetic's mechanical level of
detail (rigid-group merging, exact joint locking, reduced articulated trees, hitch-free island sleeping/waking, and
multi-rate island stepping). Companion to the master hub [`lod.md`](lod.md) (Phase 1j — step 9 of
[`docs/PLAN.md`](../PLAN.md) §17.7).

**Core crates touched or added:** `kn-lod-mech` (new, Layer 2), minimal physics-agnostic hooks in `kn-articulation`,
`kn-constraint`, `kn-physics` and `kn-structure` (existing).

**Clean-room rule:** Every formulation below comes from published multibody dynamics, structural mechanics and
numerical integration literature. Nothing is derived from any other game, and no GPL code or tool is used.

---

## 1. Why mechanical LOD is needed (evidence from the stress rounds)

`docs/decisions.md` §§12–18 established the exact cost profile of `kn-physics` on the Apple M4 Mac mini (10 cores,
240 Hz = 4 steps/frame):

1. **Per-link tree cost scales with active DOF and path depth:** Even after `kn-articulation/src/sparse.rs` deferred
   outward impulse flushes to $O(\text{depth})$ per row (`decisions.md` §14), a 1,000-body crane (Scene A) still pays
   RKMK4 free motion, articulated inertia inward/outward passes, `keep_momenta`, and dense LDLᵀ loop blocks across every
   awake link every substep.
2. **Fleet scaling hits serial and memory-bandwidth walls:** `100` pickup-scale vehicles (`14,600` bodies, Scene B
   pickups) at full 240 Hz articulation cost `330 ms/frame` prior to island parallelism; `1,000` vehicles in view
   (`PLAN.md` §3.1) would mean `~150,000` active bodies at 240 Hz — impossible without structural reduction, joint
   locking, reduced trees and multi-rate stepping.
3. **100,000-part vehicles require structural grouping at every LOD:** Scene I (`decisions.md` §17–18) already proved
   that welding `100,080` parts into `360` rigid groups via union-find and shared `kn-structure::Frame` space frames
   keeps the rigid-body count manageable while preserving every weld's exact load. At distance, even those `360` groups
   and `1,284` actuator bodies must collapse cleanly to a handful of bodies — and expand back to all `100,080` parts
   with zero energy jump or frame hitch when the player approaches and boards.

---

## 2. Mechanical tier map (LOD0 → LOD4)

| Tier | Rigid groups (`kn-structure`) | Articulated tree (`kn-articulation`) | Contacts & loops (`kn-constraint`) | Integration rate |
| --- | --- | --- | --- | --- |
| **LOD0 — Full** | Welded groups merged; `Frame` space-frame stress solved at `60 Hz` (8-wide SIMD, `decisions.md` §18) | Full Featherstone tree; all shafts, suspensions, booms, ropes, doors, levers active | Full parry narrow phase + `ExternalRow` (tyres/tracks/rail/crush) + exact LDLᵀ loop blocks | **240 Hz** ($\Delta t = 4.167\text{ ms}$, adaptive substeps) |
| **LOD1 — Reduced** | Same merged rigid groups; `Frame` stress screened by damage-wear's conservative triangle-bound screen (§3.2) | **Idle joints locked** (folded into parent link inertia, §4); active moving joints (wheels, steering, swinging booms) stay live | Full ground/vehicle contacts; self-contacts between locked subtrees disabled; rigid loop rows active only for unlocked loops | **60 Hz** ($\Delta t = 16.667\text{ ms}$, 1 step/frame; auto-promotes to 240 Hz on stiff contact or fast joint rate). **Requires material-stiffness contact rows** (the tyre's own carcass stiffness as an implicit row): with the mass-scaled soft step a wheel's resting sag changes **12 mm at 240 → 60 Hz** and 3.3 mm at 60 → 30 Hz (research half-car; `docs/research/prevalidate-lod.md` §3.1), so the body settles over half a second after a switch; with material rows every pop is 0 mm |
| **LOD2 — Lumped** | Whole chassis/hull/superstructure collapsed to **1–4 composite rigid bodies** (§5) | **Generic reduced tree** (§5.1): held joints folded; every moving function 1 DOF on its circuit's Norton line; each wheel's travel (with its unsprung mass) and spin kept as states; no individual control arms, tie-rods, doors, cab mounts or internal gear shafts | Simplified convex hull collider (≤ 16 vertices per body) + 1-sample wheel/track/hull support rows; inter-vehicle AABB/hull contacts still real | **30 Hz** ($\Delta t = 33.333\text{ ms}$, 1 step every 2 rendered frames, Hermite pose interpolation for visuals) |
| **LOD3 — Statistical** | Frozen archetype mass/inertia descriptor (zero `kn-physics` bodies allocated) | **Zero physics bodies;** 1D kinematic/longitudinal dynamics along road/rail/air/water route graph (`lod-systems.md` §7) | None (analytic safe headway / signal-block spacing; instantaneous promotion to LOD2 before any collision with LOD0–LOD2 bodies) | **10 Hz** (or event-driven / time-skip analytic) |
| **LOD4 — Asleep** | Frozen in place; `Frame` dormant | `Tree::asleep == true` (island sleep, §6); exact poses & warm-start contact impulses retained | Broad-phase static cell entry only; zero narrow-phase or solver work | **0 Hz** (wakes instantaneously on disturbance, drive, or contact) |

---

## 3. Welded rigid groups and off-thread space frames (`kn-structure`)

Welded sub-assemblies are already merged at build/load time into composite rigid bodies via union-find over unbroken
welds (`crates/kn-stress/src/scenes/vehicle/groups.rs`, `decisions.md` §18). Mechanical LOD builds directly on this:

### 3.1 Exact composite mass properties (parallel-axis invariant)

For a rigid group $G$ of parts $i \in G$ with masses $m_i$, local centres $\mathbf{r}_i$ and central inertia tensors
$\mathbf{I}_i$ expressed in the group frame:

$$M_G = \sum_{i \in G} m_i, \qquad \mathbf{c}_G = \frac{1}{M_G}\sum_{i \in G} m_i \mathbf{r}_i, \qquad \mathbf{I}_G = \sum_{i \in G} \left[\mathbf{I}_i + m_i\left(\|\boldsymbol{\rho}_i\|^2 \mathbf{I}_3 - \boldsymbol{\rho}_i \boldsymbol{\rho}_i^\top\right)\right], \quad \boldsymbol{\rho}_i = \mathbf{r}_i - \mathbf{c}_G$$

Unlike Scene I's diagonal prototype (`groups.rs` line 128), `kn-lod-mech` keeps the **full symmetric $3 \times 3$
inertia tensor** (rotated to its principal axes via deterministic Jacobi eigendecomposition in `kn-math`, Golub & Van
Loan §8.4) so asymmetric sub-assemblies (an excavator boom folded with its stick, or a loaded crane counterweight) have
exact products of inertia and zero rotational-momentum jump on merge or split.

### 3.2 `Frame` stress dormancy and hitch-free factorisation

- At **LOD0**, awake groups solve `kn_structure::Frame::member_loads_many` at `60 Hz` using the 4-step peak/mean
  `BodyLoad` envelope (`damage-wear.md` §2.1).
- At **LOD1**, `Frame` checks use **damage-wear's conservative triangle-bound screen** (`damage-wear-structure.md`
  §7.2): only welds the screen cannot clear at 0.5 of ultimate are evaluated (about 11 %). The earlier skip ("a < 2 g
  and torque < 50 % of yield") used round numbers nobody set, and it skipped fatigue, which accrues well below yield
  (EN 1993-1-9's cut-off for category 80 is 32 MPa). **Fatigue continues from the reduced loads** (`lod-systems.md`
  §2.3). A far truck crashing into a bridge still breaks real welds through the energy-equivalent impact load.
- At **LOD2–LOD3**, the sparse `Lu<f64>` factorisation inside `Frame` is **evicted from RAM** (retaining only the
  compact `FrameSpec` topology key and broken-edge bitset, `~4 B/part` vs `~800 B/part` for `Lu`). On approaching LOD1,
  `Frame::new` runs on a worker thread and is taken up at an exact deterministic future step `step + FRAME_DELAY`
  (generalising `groups.rs` line 201), guaranteeing zero spawn/approach hitches and 100% speed-independent determinism.

---

## 4. Joint locking for idle joints (LOD1)

**As built (decision §523, plan 1.38).** `World::lock_joint` makes the joint a weld where it stands, merged as every weld
is; the hold is given by the caller and watched each step; `kn_lod_mech::Locker` decides when. A joint on a closed loop's
path or in a ratio coupling moves with others, and `World::lock_joints` locks them together (decision §614): a boom's
pivot with its cylinder's pins and rod, a drum with its geared motor, a wheel's linkage on its balls. Their holds are taken
together by virtual work over each motion the loops allow. One under an external row is refused.

The locker asks a `Lockable` machine, so that one stepped by the machine solver (`kn-implicit`) has its joints locked too
(decision §1315): held there by dry friction of as much as holds it, its oil still pushing. That solver takes a step in
one factorisation whatever is locked, so there a lock keeps a machine still and does not make it cheaper.

On a typical crane, excavator, truck or 100,000-part road train, **70–90% of articulated joints are stationary** at any
given instant: cab doors, bonnets, outriggers stowed, telescopic boom sections held by counterbalance valves, unused
PTO shafts, parked crane jibs, or control levers at rest.

### 4.1 Mathematical model: exact zero-DOF subtree folding

Consider link $j$ attached to parent link $p$ by joint $J_j$ (hinge, slider or ball) with coordinate $q_j$ and velocity
$\dot{q}_j$. A joint is eligible to **lock** when all four predicates hold continuously for $T_{\text{lock}} = 0.5\text{ s}$
(`120` steps at 240 Hz):

1. $\|\dot{q}_j\| < \varepsilon_{\dot{q}}$ (`1e-4 rad/s` for rotary, `1e-4 m/s` for prismatic);
2. Joint drive torque/force is either zero, purely passive damping, or strictly inside its static holding limit
   (e.g., closed counterbalance valve holding a cylinder, engaged brake/clutch, latched door, or static Coulomb friction
   $|\tau_{\text{req}}| < 0.8\,\tau_{\text{hold}}$);
3. No unlocked descendant in a kinematic loop requires $J_j$ to articulate (`World::moving_together`: everything the
   loops and gears move with it is still too, and locks with it);
4. The parent vehicle is at LOD1 (or is a non-player LOD0 vehicle with explicitly latched static sub-assemblies such as
   stowed outriggers — configurable, off for player vehicle by default so every joint stays live under inspection).

When $J_j$ locks at pose $q_j = q_j^{\text{lock}}$:
- **Exact inertia folding (Featherstone *RBDA*, §4.2 & §7.3; Redon, Galoppo & Lin 2005):** Link $j$'s spatial inertia
  $\mathbf{I}_j$ (transformed by the fixed relative transform ${}^{p}\mathbf{X}_{j}(q_j^{\text{lock}})$) is accumulated
  directly into parent $p$'s effective rigid-body inertia $\mathbf{I}_p^{\text{eff}} = \mathbf{I}_p + {}^{p}\mathbf{X}_j^* \mathbf{I}_j {}^{p}\mathbf{X}_j$.
- **Exact momentum conservation on lock:** Because $\|\dot{q}_j\| < 10^{-4}$, the residual relative kinetic energy
  $\frac{1}{2}\dot{q}_j^\top D_j \dot{q}_j$ is negligible ($< 10^{-8}\text{ J}$ for typical limbs), and the total spatial
  momentum of the parent+child composite is projected strictly onto the locked rigid body:
  $$\mathbf{v}_p^{+} = (\mathbf{I}_p^{\text{eff}})^{-1}\!\left(\mathbf{I}_p \mathbf{v}_p^{-} + {}^{p}\mathbf{X}_j^* \mathbf{I}_j \mathbf{v}_j^{-}\right)$$
  guaranteeing **exact linear and angular momentum conservation** ($\Delta \mathbf{P} = \mathbf{0}, \Delta \mathbf{L} = \mathbf{0}$)
  and zero impulse spike!
- **Exact transmitted load preservation (virtual reaction check):** Even while locked, `kn-articulation` retains a
  lightweight `LockedJointRecord` storing $(q_j^{\text{lock}}, \tau_{\text{hold}}, \text{member\_yield})$. At `60 Hz`
  (or on impact), the joint's transmitted spatial force $\mathbf{f}_j$ is evaluated analytically in one closed-form
  Newton–Euler pass from the parent's rigid acceleration $\mathbf{a}_p$:
  $$\mathbf{f}_j = \mathbf{I}_j^{\text{sub}} \mathbf{a}_j + \mathbf{v}_j \times^* \mathbf{I}_j^{\text{sub}} \mathbf{v}_j - \mathbf{f}_j^{\text{ext}}$$
  where $\mathbf{I}_j^{\text{sub}}$ is the already-folded subtree inertia!
- **Instant wake/unlock condition:** If $|\mathbf{S}_j^\top \mathbf{f}_j| > 0.95\,\tau_{\text{hold}}$ (external impact,
  overload, valve opening, operator command, or fracture), or on promotion to LOD0, joint $J_j$ **unlocks cleanly**
  at the start of the next step:
  - Its coordinate is restored to exact $q_j = q_j^{\text{lock}}$, $\dot{q}_j = 0$, and child link spatial velocity is
    set to $\mathbf{v}_j = {}^{j}\mathbf{X}_p \mathbf{v}_p$ — **exact zero-discontinuity kinematic continuity** (zero
    position pop, zero velocity jump, zero energy jump!).

### 4.2 Adaptive Articulated-Body Simplification (Redon, Galoppo & Lin 2005)

Our folding matches the **adaptive dynamics** framework of Redon, Galoppo & Lin (*ACM Trans. Graph.* 24(3), 2005),
which proves that hybrid forward dynamics on partially rigidified Featherstone trees runs in $O(n_{\text{active}})$
(independent of the total link count $n$) while preserving exact spatial inertia of all rigidified subtrees. On a
1,000-body crane in travel mode, locking stowed outriggers, boom sections, cab doors, and idle winch drums can cut
active Featherstone links from `996` toward `~40`. **That does not apply to working machines:** the B bench's valves
are active 74 % of the time, and folding saves only about **10–25 %** there (the carrier's suspension on outriggers,
the jacks; research estimate).

---

## 5. Reduced trees and equivalent suspension (LOD2)

**As built (decision §554, plan 1.38).** `kn_lod_mech::ReducedTree` works the slides out from the vehicle's own bodies and
joints; `World::swap_out` and `World::swap_back` make the exchange. The slide follows the contact patch across the vehicle,
not the hub, or the side force's lift is wrong and the car rides millimetres off. Held functions are named by the caller or
locked (§4). A brake on a wheel turns its carrier as the linkage does, and the wheels follow a held rack that moves (decision
§1178). A machine that is no wheeled vehicle is reduced by `Locker` (§4), one degree of freedom for each function that moves. The
rates of §7 are built (decision §1662), but for 30 Hz.

At **LOD2** (typically `150 m – 1,500 m` from the player, up to `1,000` vehicles simultaneously in view per `PLAN.md`
§3.1), simulating individual double-wishbone control arms, steering knuckles, tie rods, live axles, anti-roll bars,
driveline U-joints and cab mounts per vehicle is unnecessary — the player sees the vehicle's body pose, pitch/roll,
wheel spin/steer, boom silhouette and lights, while physics still needs real mass, suspension travel, road/terrain
following, tractive effort, drag and collisions.

### 5.1 Topological reduction: the Equivalent Vehicle Tree (`ReducedTree`)

A deterministic load-time compiler (`kn_lod_mech::compile_reduced`) analyses any player-built or ready-built vehicle's
articulated graph and compiles its **reduced representation** directly from the vehicle's actual parts by one
**generic rule**, with no archetypes and no hard-coded vehicle classes (`PLAN.md` R1 & R2):
1. **fold what is held** (the holding test from solver forces; Redon, Galoppo & Lin 2005);
2. **keep every moving function as one DOF**, driven through its real circuit's Norton line (pump displacement,
   valve, relief), never a PD drive;
3. **keep each wheel's travel and spin as states**, the travel carrying its unsprung mass (`ReducedWheelStrut`'s
   `z_stroke`, `z_dot`);
4. **coarse-grain ropes and chains** (mass, length, drag and ground friction conserved; the whip is lost).

The archetype table this replaces would have been wrong for working machines: a crane's "1–3 primary work links"
while 30 cylinders move gives the wrong boom length and hook path. What the rule typically yields, for illustration:

| Vehicle (illustration, not a classifier) | Full tree (LOD0) | Reduced tree (LOD2) | Degrees of freedom |
| --- | --- | --- | --- |
| **Wheeled vehicle / truck / tractor** | 40–180 bodies (frame, cab mounts, control arms, knuckles, hubs, driveline shafts, doors) | **1 chassis body** + **$N_w$ wheel-travel links carrying the unsprung masses** + **$N_w$ wheel-spin states** (reduced driveline inertia) | `6` rigid-body DOF + $2 N_w$ travel and spin states |
| **Articulated truck / trailer / train** | 120–600 bodies | **1 body per articulated chassis/wagon/bogie unit** joined by the real hitch/kingpin/coupler joints (hinge/ball) | `6 + 1..3` DOF per coupled unit |
| **Crane / excavator / loader (working at distance)** | 200–1,000 bodies | **1 undercarriage** + **1 slewing upper** + **one DOF for every function that is moving** (boom, telescopes, stick, bucket, hoist, slew), each driven through its real circuit's Norton line; held functions folded | `6 +` the number of moving functions |
| **Boat / ship** | 30–1,644 bodies | **1 hull body** (exact composite $M, \mathbf{c}, \mathbf{I}$, including live compartment floodwater payload) | `6` DOF |
| **Helicopter / fixed-wing aircraft** | 40–120 bodies | **1 airframe body** + scalar rotor/prop RPM state (landing skids/gear folded into hull collider) | `6` DOF + `1..2` scalar RPM |

### 5.2 Exact equivalent suspension derivation (Guyan / kinematic projection)

To ensure a reduced vehicle sits at the **exact same ride height, pitch, roll and natural frequency** as its full
multi-link suspension (zero vertical pop or bounce on LOD1 ↔ LOD2 transitions!), `compile_reduced` computes each
wheel's equivalent strut directly from the full suspension's geometry:

1. **Motion ratio $R_i$ and wheel rate $k_{w,i}, c_{w,i}$:** Using virtual work across the suspension linkage at static
   equilibrium (Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 5), perturbing wheel hub $i$ vertically by
   $\delta z_w$ moves its placed spring/damper by $\delta s = R_i\,\delta z_w$. The equivalent vertical wheel-centre
   stiffness, damping, and anti-roll coupling between left/right wheels on an axle are:
   $$k_{w,i} = R_i^2\, k_{\text{spring},i} + k_{\text{bushing},i}, \qquad c_{w,i} = R_i^2\, c_{\text{damper},i}, \qquad k_{\phi,\text{arb}} = R_{\text{arb}}^2\, k_{\text{bar}}$$
   Combined in series with the tyre vertical carcass stiffness $k_{t,i}$ (`tyres.md`), the effective contact strut
   stiffness is $k_{\text{eff},i} = (k_{w,i}^{-1} + k_{t,i}^{-1})^{-1}$, preserving the exact static sag
   $z_{0,i} = F_{z,i}^{\text{stat}} / k_{\text{eff},i}$ and exact body bounce/pitch/roll frequencies!
2. **Unsprung mass accounting:** Each wheel's unsprung mass $m_{u,i}$ rides on its own **1-DOF travel state**, not
   folded into the chassis. Folding it in lowers bounce by **3.5 %** and pitch by **5.8 %** (1.29 → 1.25 Hz,
   1.69 → 1.59 Hz in the research half-car), past `LOD-02`'s 1.5 %: one rigid body cannot carry its total mass
   horizontally and Guyan's condensed mass (sprung + $r^2$·unsprung) vertically. With travel states both frequencies
   are reproduced exactly, at the cost of 4 cheap tree links, and the series spring is kept as two rows
   ($k_{w,i}$ and $k_{t,i}$). Total mass and gravitational potential energy are conserved across LOD1 ↔ LOD2.
3. **Exact state mapping on LOD1 ↔ LOD2 transition:**
   - **Demote (LOD1 → LOD2):** Sum exact composite momentum $(\mathbf{P}, \mathbf{L})$ of all merged links onto the
     reduced body:
     $$\mathbf{v}_{\text{red}} = \frac{1}{M_{\text{tot}}}\sum_k m_k \mathbf{v}_k, \qquad \boldsymbol{\omega}_{\text{red}} = \mathbf{I}_{\text{tot}}^{-1}\sum_k \left(\mathbf{I}_k \boldsymbol{\omega}_k + (\mathbf{r}_k - \mathbf{c}) \times m_k \mathbf{v}_k\right)$$
     Record each wheel's exact compression $z_i$, rate $\dot{z}_i$, spin angle $\theta_{w,i}$ and spin speed
     $\omega_{w,i}$, plus every locked joint's exact $q_j$ in a compact `LodRestoreSnapshot` (`~32 B/joint`).
   - **Promote (LOD2 → LOD1 → LOD0):** Reconstruct the full articulated tree at the reduced body's exact pose
     $(\mathbf{p}_{\text{red}}, \mathbf{R}_{\text{red}})$. Set each suspension linkage to the exact kinematic pose
     matching current wheel travel $z_i$ (solved via the precomputed 1D linkage table $q_{\text{arm}}(z_i)$, exact to
     `< 0.1 mm`), set each wheel hub's spin to $(\theta_{w,i}, \omega_{w,i})$, restore all stowed joints from
     `LodRestoreSnapshot`, and initialise all link velocities consistently with $(\mathbf{v}_{\text{red}},
     \boldsymbol{\omega}_{\text{red}}, \dot{z}_i, \omega_{w,i})$.
   - **Energy audit on transition:** Any small internal kinetic-energy difference between lumped and articulated
     internal modes (typically `< 0.05%` on smooth motion) is tracked explicitly in the `LodEnergyLedger` and verified
     by `LOD-02` and `LOD-03`.

---

## 6. Island sleeping and hitch-free waking (LOD4)

`kn-physics` already implements island-level sleeping (`crates/kn-physics/src/world/islands.rs`, `step.rs` lines
180–291) where islands join only through couplings, loop joints, and pushing contacts (`lambda_n > 0`). For an alive
world with 10,000 vehicles and 100,000-part machines, sleeping must be extended in three specific ways to prevent
waking hitches and phantom drift:

### 6.1 Persistent cached contact manifolds & warm-start retention across sleep

- When an island falls asleep (`Tree::asleep = true`, `still_time >= 0.5 s`), its `ContactSet` manifolds and converged
  normal/friction impulses $(\lambda_n, \lambda_t)$ are **frozen in a compact `SleepContactCache`** rather than
  discarded.
- When the island wakes (touched by a moving vehicle, driven by a network port, or promoted by player interaction),
  those exact warm-start impulses seed the very first awake substep. Result: a 40-tonne crane or 100,000-part road
  train waking from sleep experiences **zero first-step sag, zero phantom stress spike, and zero solver-iteration
  spike**.

### 6.2 Selective wake without cascading mass-wake hitches

- **Drive-aware sleep:** Built for whole trees (`decisions.md` §261): a drive no longer keeps its tree awake by itself,
  a drive or a row set again unchanged wakes nothing, and a driven tree sleeps once its points have stayed within the
  sleep range for the sleep time, so a parked machine whose drives are held falls asleep. With LOD,
  an idling engine/generator mounted on a parked vehicle can keep its **internal shaft/engine subsystem active** while
  the vehicle's chassis/undercarriage island sleeps (once external wheels/tracks are below `v_stick` under active-set
  brake stiction, `tyres-tracks-rail.md` §3.2), waking the chassis immediately only when wheel torque exceeds brake
  holding torque or a boom valve opens.
- **Bounded wake wave:** If a player drops a boulder into a 1,000-body rubble pile or bumps a parked convoy, waking
  propagates strictly along `pushed` contact edges (never speculative pairs), and any island waking from LOD2/LOD3
  promotes through the deterministic transition queue (§5 of `lod.md`) — except direct impact contacts, which promote
  synchronously on the contact step (always bounded by the local contact neighbourhood, typically 1–4 vehicles).

### 6.3 Zero-drift static hold verification

Because `kn-physics` uses Cline–Pai sticking-anchor post-stabilisation (`decisions.md` §7 #17), sleeping islands rest
at exact static equilibrium. On wake, `sleep_pose` matches `wake_pose` to `0.0 m`, eliminating the first game's
"parked crane walked 4.6 m in 12 minutes" defect (`PLAN.md` §17.6a).

---

## 7. Multi-rate island stepping (240 Hz / 60 Hz / 30 Hz)

**As built (decision §557).** For machines in worlds of their own: `World::set_step`, `kn_lod_mech::{Pace, guards_meet}` and
`World::{recount, absorb}`. A reduced tree's springs are rows of the solver.
Machines of one world have paces of their own since decision §1662 (`World::{set_pace, due, over}`): one on the machine
solver, apart from every other, sits out the steps between and makes them up in one; it goes at every step while anything
is within §7.2's guard of it. The building site's machines on the ground go at 60 Hz past 60 m. Not built: 30 Hz with a
pose drawn between. Near the player too, a machine of the machine solver at ease is stepped once a frame (decision §1670,
`kn_lod_mech::Ease`).

Running far vehicles at `60 Hz` (LOD1) or `30 Hz` (LOD2) cuts their CPU cost by **`4×` to `8×`** on top of tree
reduction — without dropping a single conserved quantity.

### 7.1 Mathematical basis: partitioned multi-rate integration

Following **Gear & Wells (1984)** (*BIT Numerical Mathematics* 24, "Multirate linear multistep methods"),
**Constantinescu & Sandu (2007)** (*J. Sci. Comput.* 33, "Multirate timestepping methods for hyperbolic conservation
laws"), and **Hairer, Lubich & Wanner (2006)** (*Geometric Numerical Integration*), a system of weakly coupled islands
with fast/slow timescale separation can be stepped at integer-multiple step sizes:

$$\Delta t_{\text{LOD0}} = h_0 = \frac{1}{240}\text{ s}, \qquad \Delta t_{\text{LOD1}} = 4 h_0 = \frac{1}{60}\text{ s}, \qquad \Delta t_{\text{LOD2}} = 8 h_0 = \frac{1}{30}\text{ s}$$

Every step size is an **exact power-of-two integer multiple** of the master 240 Hz tick `step_index: u64`:
- **LOD0 islands** step on every tick (`step_index % 1 == 0`).
- **LOD1 islands** step once per 60 Hz frame, staggered deterministically across the 4 ticks of each frame by
  `island_bucket = sim_entity_id % 4` (`step_index % 4 == island_bucket`) so CPU load is flat across all 4 sub-ticks.
  The phase key is the cluster's **persistent `SimEntityId`**, never `island_root_id`: body indices change when
  promotion rebuilds bodies, which would re-phase the cluster and change its step schedule.
- **LOD2 islands** step once every 2 rendered frames, staggered deterministically across 8 ticks by
  `island_bucket = sim_entity_id % 8` (`step_index % 8 == island_bucket`) so LOD2 work never clusters on even frames
  (unstaggered, the research scheduler's worst frame was 9.1 ms).

### 7.2 Exact catch-up rules and cross-rate contact coupling

What happens when a fast (240 Hz) vehicle approaches or collides with a slow (60 Hz or 30 Hz) island, or when an island
changes rate mid-frame?

1. **Pre-contact proximity promotion (the zero-seams rule):** Every island stores an expanded swept AABB
   $\text{AABB}_{\text{guard}} = \text{AABB} + \|\mathbf{v}_{\max}\| \cdot 8 h_0 + 2.0\text{ m}$. Whenever a LOD0
   island's guard AABB overlaps a LOD1/LOD2 island's guard AABB during broad phase, the slower island is
   **synchronously promoted to the faster island's rate** *before* their narrow-phase colliders ever touch!
2. **Exact sub-tick catch-up on rate change:** Suppose an LOD2 island last stepped at tick $k_{\text{last}}$ (with
   state valid at $t = k_{\text{last}} h_0$) and is promoted to LOD0 at tick $k_{\text{now}}$ where
   $\Delta k = k_{\text{now}} - k_{\text{last}} \in \{1..7\}$:
   - The island executes a single deterministic **catch-up step** of exact length $\Delta t_{\text{catch}} = \Delta k \cdot h_0$
     (or $\Delta k$ substeps of $h_0$ if $\Delta k > 1$ and already upgraded to full tree), bringing its local clock
     `island_tick` to exact equality with `step_index`!
   - All warm-start impulses (`lambda_n`, `lambda_t`, joint limits, couplings) are rescaled exactly by
     `ratio = h_new / h_old` using `World::rescale_impulses`'s exact per-island equivalent (`step.rs` line 76) so no
     contact pushes with $4\times$ or $8\times$ the physical force on rate change!
3. **Hermite visual interpolation (zero visual 30 Hz stutter):** Between LOD2 ticks (`30 Hz` physics on a `60 Hz`
   display), the read-only renderer snapshot evaluates cubic Hermite pose interpolation on $SE(3)$ from the island's
   exact `(pose_prev, v_prev, w_prev)` and `(pose_curr, v_curr, w_curr)` at $\alpha = (k_{\text{display}} - k_{\text{last}}) / 8$.
   Physics never reads the interpolated pose; visuals stay silky smooth at 60 fps.

### 7.3 Stability limits at 60 Hz and 30 Hz

Multi-rate stepping is only valid when the slower step size satisfies the physical stability bounds of the island:

| Mechanism | Stability criterion | At LOD1 (`60 Hz`, $h = 16.67\text{ ms}$) | At LOD2 (`30 Hz`, $h = 33.33\text{ ms}$) | Automatic safeguard |
| --- | --- | --- | --- | --- |
| **Joint turn rate** (`MAX_TURN = 0.25 rad`) | $|\dot{q}| \cdot h \le 0.25\text{ rad}$ | Holds for $|\dot{q}| \le 15\text{ rad/s}$ (wheels use scalar spin integration, not explicit geometry turn!) | Holds for chassis yaw/pitch $|\boldsymbol{\omega}| \le 7.5\text{ rad/s}$ | Fast spinning shafts/wheels integrate via exact ZOH/scalar angular update; tumbling bodies auto-split or promote to 240 Hz |
| **Suspension / tyre stiffness** | Compliant soft-step Catto `(hertz, ζ)` unconditional for `f_n ≤ 1/(4h)` | Unconditionally stable (`f_n ≤ 15 Hz`; car/truck bounce `1–2.5 Hz`, wheel hop `10–14 Hz`) | Unconditionally stable (`f_n ≤ 7.5 Hz`; wheel-hop DOF is eliminated in LOD2, leaving chassis `1–2.5 Hz`!) | Implicit `BodyDamping` + Catto soft-step compliance; if `f_n > 1/(4h)`, island pins at LOD1 or LOD0 |
| **Geometric stiffness armature** (`decisions.md` §17–18) | $A_j = \max(0, h^2 K_{\text{design}} / \text{MAX\_TURN}^2 - I_j)$ | Computed with island's own $h_{\text{island}}$ when entering LOD1 (constant while at LOD1, so conservative!) | Ropes/slings folded into lumped pendulum/point-mass payload at LOD2 | Any active high-tension un-folded rope over sheaves pins its island to 240 Hz |
| **Geometric-stiffness microstep bound and joint-turn limit** (Spike R: $dt\cdot\omega \le 2$; 0.05 rad a microstep) | Both scale with $h$ | A longer step buys less than 4×: islands with slung loads or whipping chains keep their free-motion share at full cost (S1's free motion is 0.28 of its step, putting LOD1 nearer 0.45 than 0.34 of LOD0) | Same, worse | Count microsteps in the LOD1/LOD2 cost; such islands save little |
| **Axisymmetric wheel spin** (KF K5) | Spin excluded from microstep limits | **Precondition** of any reduced rate for wheeled vehicles | Without it a wheel at 57 rad/s takes 38 microsteps per 30 Hz step | Required before LOD1 lands |
| **Coupled stiff hydraulics / AC** (`decisions.md` §4) | Hydraulic $\omega_h h \le 1.0$ | LOD1 hydraulics only step at 60 Hz when stiff short-hose actuators are locked/idle (valve shut) or Norton-reduced (`lod-networks.md` §4)! | LOD2 hydraulics use quasi-steady Norton/volume balance | An actively moving stiff hydraulic actuator keeps its coupled island at 240 Hz unless the **quasi-static-chamber crux test** (KF F3) passes; that test decides machines' LOD1 factor (0.30–0.38 if it passes, 0.75–0.90 if not) |

---

## 8. Data layouts and solver interfaces

All mechanical LOD data uses dense, cache-friendly, flat-`Vec` structures indexed by deterministic monotonic IDs — zero
`HashMap` iteration, `f64` SI units, and `kn_math::det` (`libm`) transcendentals.

### 8.1 Core data layouts (`kn-lod-mech`)

```rust
/// Simulation fidelity tier shared across all LOD crates (1 byte, Ord: Full < Reduced < Lumped < Stat < Asleep).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SimLod {
    Full = 0,        // LOD0: 240 Hz, full articulation, full networks, full DeformCage & Frame stress
    Reduced = 1,     // LOD1: 60 Hz (or 240 Hz if stiff), idle joints locked, Kron-reduced idle subnetworks
    Lumped = 2,      // LOD2: 30 Hz, reduced tree (1-4 bodies) + equivalent struts, Norton/MVEM networks
    Statistical = 3, // LOD3: 10 Hz / analytic route dynamics, zero physics bodies, conserved fuel/charge/wear
    Asleep = 4,      // LOD4: 0 Hz frozen island with cached warm-start contacts
}

/// Per-island multi-rate schedule slot inside kn-physics::World (32 B, cache-aligned).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct IslandRateSlot {
    pub island_root: u32,       // lowest Tree index in island
    pub tick_divisor: u8,       // 1 (240 Hz), 4 (60 Hz), or 8 (30 Hz)
    pub tick_phase: u8,         // deterministic phase = island_root % tick_divisor
    pub lod: SimLod,
    pub flags: u8,              // bit 0: has_stiff_loop, bit 1: contact_promoted, bit 2: asleep
    pub last_step_tick: u64,    // master 240 Hz step_index when this island last stepped
    pub impulse_h: f64,         // substep length of this island's kept warm-start impulses (s)
    pub guard_margin: f64,      // swept AABB expansion (m) for zero-seam proximity promotion
}

/// Record of a folded/locked joint at LOD1 (64 B, flat Vec sorted by JointId).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LockedJointRecord {
    pub joint_id: u32,
    pub parent_link: u32,
    pub child_body: u32,
    pub flags: u32,             // bit 0: locked, bit 1: valve_held, bit 2: latched
    pub q_locked: [f64; 4],     // Angle/Travel in [0] or unit quaternion [x,y,z,w] for Ball
    pub hold_effort: f64,       // static breakaway torque (N·m) or force (N)
    pub still_time: f64,        // seconds continuously below lock velocity threshold
}

/// Reduced equivalent vehicle state at LOD2 (SoA bank in kn-lod-mech; ~192 B per vehicle + 64 B/wheel).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ReducedWheelStrut {
    pub mount_local: [f64; 3],  // wheel-centre rest offset in chassis body frame (m)
    pub steer_axis: [f64; 3],
    pub k_eff: f64,             // series wheel + tyre vertical stiffness (N/m)
    pub c_eff: f64,             // equivalent vertical damping (N·s/m)
    pub stroke_min: f64,        // rebound limit (m)
    pub stroke_max: f64,        // bump-stop limit (m)
    pub z_stroke: f64,          // current compression (m)
    pub z_dot: f64,             // current compression rate (m/s)
    pub spin_angle: f64,        // exact wheel rotation angle (rad)
    pub spin_omega: f64,        // exact wheel angular velocity (rad/s)
    pub wheel_inertia: f64,     // spin inertia about axle (kg·m²)
    pub steer_angle: f64,       // current steer angle (rad)
}
```

### 8.2 Minimal physics-agnostic hooks in `kn-physics` / `kn-articulation`

`kn-physics` never depends on `kn-lod-mech`, camera distance, or gameplay budgets. It exposes four narrow, deterministic
primitives:

1. **`World::set_island_rate(tree: TreeId, divisor: u8, phase: u8)`** — sets an island's multi-rate cadence (`1`, `4`,
   or `8`), automatically running an exact catch-up step and rescaling that island's impulses when `divisor` changes.
2. **`World::lock_joint(joint: JointId, hold_effort: f64) -> Result<(), LockError>` / `World::unlock_joint(joint: JointId)`**
   — folds/unfolds a link's spatial inertia into its parent inside `kn-articulation::Tree` with exact momentum
   projection and closed-form transmitted-force monitoring.
3. **`World::swap_subassembly_body(remove_trees: &[TreeId], add_desc: BodyDesc, momentum_transfer: bool)`** — atomic,
   history-consistent replacement of a full articulated vehicle with its reduced `BodyDesc` (or vice versa) without
   triggering `teleport`'s false zero-velocity reset, preserving exact $(\mathbf{P}, \mathbf{L})$ and contact caches.
4. **`World::step_island_schedule(master_tick: u64)`** — steps only islands due on `master_tick`, checking cross-rate
   guard AABBs in broad phase and promoting any colliding slow island synchronously before narrow phase.

---

## 9. Mechanical LOD validation cases (`LOD-01` to `LOD-06`)

All six cases run deterministically against analytical invariants or an uninterrupted LOD0 reference twin (never golden
traces, `PLAN.md` R7):

| ID | Test case | Setup & transition | Assertion & stated tolerance | Source / Invariant | Tier |
| --- | --- | --- | --- | --- | --- |
| **LOD-01** | **Joint locking momentum & reaction parity** | 6-DOF crane boom + 2 stowed outriggers + cab door at rest, then chassis hit by `50 kN` side pulse; compare locked (LOD1) vs unlocked (LOD0) | Composite linear/angular momentum change across lock/unlock `≤ 1e-12`; transmitted root moment matches unlocked twin within **`0.5 %`**; auto-unlocks within 1 step when external moment exceeds `hold_effort` | Featherstone *RBDA* §4.2; Redon et al. (2005) | **CI** |
| **LOD-02** | **Reduced suspension ride height & bounce frequency** | Full double-wishbone 4×4 vehicle (18 bodies) vs compiled reduced tree (1 body + 4 wheel-travel states with unsprung masses + 4 spin states) dropped onto flat ground & driven over `5 cm` bump | Static ride height error **`≤ 1.0 mm`**; bounce & pitch natural frequency error **`≤ 1.5 %`**; LOD0 → LOD2 → LOD0 round-trip energy error **`≤ 0.2 %`** | Gillespie (1992) ch. 5; virtual work | **CI** |
| **LOD-03** | **Vehicle far-and-back mechanical round trip** | Two identical pickups cruising at `20 m/s` on undulating road for `60 s`: Twin A stays at LOD0; Twin B cycles `LOD0 → LOD1 (t=10s) → LOD2 (t=20s) → LOD1 (t=40s) → LOD0 (t=50s)` | Final position error **`≤ 0.5 %`** of distance travelled (`≤ 6 m` over `1.2 km`); speed error **`≤ 0.5 %`**; energy step per switch **`≤ 0.1 %`** of kinetic energy; zero vertical pop (`≤ 2 mm`; 0 mm with material contact rows); stated RMS body-motion loss **−9 % at LOD1, −20 % at LOD2** (backward Euler damps a mode by about $\omega h/2$ a step; mean pose exact; wheel hop lost at LOD2), tested within −15 % / −30 % (`LV-4`) | Conservation of momentum & energy | **CI** |
| **LOD-04** | **Multi-rate stepping & cross-rate collision** | LOD0 truck (`240 Hz`, `25 m/s`) rear-ends LOD2 car (`30 Hz`, `15 m/s`); compare against both at `240 Hz` | Guard AABB promotes car synchronously prior to contact; post-impact velocities match `240 Hz` reference within **`1.0 %`**; total momentum conserved to **`1e-10`**; zero impulse-scale spike | Gear & Wells (1984); Constantinescu & Sandu (2007) | **CI** |
| **LOD-05** | **Sleeping island zero-drift & warm wake** | 40 t crane on `15°` slope + 100-crate stack sleeps `60 s`, then woken by `10 kN` tug | Drift during sleep **`≤ 0.5 mm`**; first awake step peak joint-stress spike **`≤ 1 %`** above steady static weight; zero waking solver hitch | Cline & Pai (2003); `PLAN.md` §17.6a | **CI** |
| **LOD-06** | **100,000-part road train LOD0 ↔ LOD2 ↔ LOD0** | Scene I (`100,080` parts, `360` rigid groups) demotes to LOD2 (72 wagon hulls), rolls `200 m`, promotes back to LOD0 with off-thread `Frame` rebuild | Peak transition frame **`≤ 12 ms`** (strictly `< 16.7 ms`); restored weld stresses match uninterrupted LOD0 within **`1.0 %`**; 1-vs-10-thread hash **bit-identical** | `PLAN.md` §17.1a, §22.4 | **Gate** |

---

## 10. References

- Andrews, S., Teichmann, M., & Kry, P. G. (2017). Geometric stiffness for real-time constrained multibody dynamics. *Computer Graphics Forum*, 36(2), 235–246.
- Catto, E. (2024). *Solver2D — Soft Step Constraints*. Box2D v3 Technical Note.
- Cline, M. B., & Pai, D. K. (2003). Post-stabilization for rigid body simulation with contact and constraints. *Proc. IEEE ICRA*, pp. 3744–3751.
- Constantinescu, E. M., & Sandu, A. (2007). Multirate timestepping methods for hyperbolic conservation laws. *Journal of Scientific Computing*, 33(3), 239–278.
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer. ISBN `978-0-387-74314-1`.
- Gear, C. W., & Wells, D. R. (1984). Multirate linear multistep methods. *BIT Numerical Mathematics*, 24(4), 484–502.
- Gillespie, T. D. (1992). *Fundamentals of Vehicle Dynamics*. SAE International. ISBN `978-1-56091-199-9`.
- Golub, G. H., & Van Loan, C. F. (2013). *Matrix Computations* (4th ed.). Johns Hopkins University Press.
- Guyan, R. J. (1965). Reduction of stiffness and mass matrices. *AIAA Journal*, 3(2), 380.
- Hairer, E., Lubich, C., & Wanner, G. (2006). *Geometric Numerical Integration* (2nd ed.). Springer.
- McGuire, W., Gallagher, R. H., & Ziemian, R. D. (2000). *Matrix Structural Analysis* (2nd ed.). Wiley.
- Redon, S., Galoppo, N., & Lin, M. C. (2005). Adaptive dynamics of articulated bodies. *ACM Transactions on Graphics (SIGGRAPH)*, 24(3), 936–945.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-lod.md` (§8.3, items 9–16), applied here: LOD1 requires
material-stiffness contact rows (§2, §7.3); the "2 g / 50 % of yield" stress skip replaced by damage-wear's
conservative screen, with fatigue continuing from reduced loads (§3.2); the "996 → ~40 links, ~20×" claim limited to
idle machines (folding saves 10–25 % on working ones, §4.2); the archetype table dropped for the generic reduced tree
(§5.1); each wheel's travel kept as a 1-DOF state with its unsprung mass, since folding it misses bounce by −3.5 % and
pitch by −5.8 % (§5.2); the phase key is the persistent `SimEntityId` (§7.1); two stability rows added, the microstep
bounds that scale with `h` and the K5 wheel-spin precondition, and the crux test named (§7.3); LOD-03 states the
ride-amplitude loss and the energy-step bound. All figures are research estimates from prototypes, not measurements.
