# Network simulation level of detail

Detailed mathematical models, data layouts, solver interfaces and validation cases for Kinetic's multi-domain network
level of detail (exact Kron reduction of idle subnetworks, Ward / Thevenin–Norton equivalents for DC, three-phase AC,
hydraulics, pneumatics and thermal circuits, multi-rate network stepping, and exact restoration of internal node
potentials and element states). Companion to the master hub [`lod.md`](lod.md) (Phase 1j — step 9 of
[`docs/PLAN.md`](../PLAN.md) §17.7).

**Core crates touched or added:** `kn-lod-net` (new, Layer 2), minimal Schur-complement / component-cadence hooks in
`kn-sparse` and `kn-net-core` (existing).

**Clean-room rule:** Every reduction identity, stability bound and conservation law below comes from published circuit
theory, power-systems engineering, fluid-power and numerical linear algebra literature. Nothing is derived from any
other game, and no GPL code or tool is used.

---

## 1. Why network LOD is needed (evidence from `decisions.md` §§4, 16, 18)

`kn-net-core` already solves each connected component independently in parallel (`decisions.md` §16), skips numeric
factorisation when a stamped matrix is bit-identical (`kn-sparse/src/lu.rs` line 172), and uses elimination-tree sparse
solves for mechanical ports (`Lu::solve_at`). Yet the 100× bar (`PLAN.md` §17.1a) and alive-world target (§3.1) still
expose three scaling bottlenecks that network LOD solves cleanly:

1. **Massive harnesses and hose bundles at distance:** One 100,000-part vehicle (Scene I) carries `12,800` cables,
   `8,500` hoses, `31,299` nodes and `56,832` elements (`decisions.md` §17). One hundred pickups in view carry
   `31,093` nodes; `1,000` vehicles in view carry **`~310,000` network nodes** and **`~600,000` elements**. Even at
   `0.05 µs/element`, stamping and committing `600,000` elements four times per frame (`240 Hz`) consumes `120 ms/frame`
   single-threaded (`> 15 ms` on 10 cores) — before any physics runs.
2. **Passive interior chains:** In a typical vehicle wiring harness, hydraulic manifold, or 5,000-bus town power grid
   (`Scene D`), `75–92%` of nodes are passive junctions (cable splices, distribution busbars, hose fittings, pipe elbows,
   idle lamp branches behind open switches, parked valve manifolds) whose potentials are purely algebraic linear
   functions of a handful of active boundary terminals (battery posts, generator buses, pumps, moving cylinders).
3. **240 Hz coupling is required only for stiff active mechanical ports:** `decisions.md` §4 proved that a stiff active
   hydraulic cylinder ($\omega \Delta t = 6$ at `60 Hz`) rings unless coupled at `240 Hz`. Conversely, a far cruising
   truck's lighting/charging DC bus, a parked crane's shut hydraulic circuit, a town feeder in steady state, or a thermal
   radiator loop ($\tau \sim 10\text{–}300\text{ s}$) has zero physical need for `240 Hz` Newton sweeps.

---

## 2. Network tier map (LOD0 → LOD4)

Crucial fidelity rule (`PLAN.md` §14.1, `docs/fidelity.md`): **nothing is implied or faked.** A far vehicle's
hydraulics, battery, alternator, AC grid connection and coolant loop *still exist* and obey Kirchhoff's laws and mass/
energy conservation — they are algebraically reduced, never replaced by magic constants.

| Tier | Topology & reduction | Elements evaluated per step | Network step cadence | Protection & faults |
| --- | --- | --- | --- | --- |
| **LOD0 — Full** | Unreduced connected components (`kn-net-core`) | Every placed node & element; full Newton + `pnjlim` + port linearisation | **240 Hz** ($\Delta t = 4.167\text{ ms}$) | Exact `240 Hz` fuse $I^2 t$, MCCB thermal/magnetic, hose burst, cavitation |
| **LOD1 — Reduced** | **The real network at the cluster's step.** (Kron reduction of linear interiors, §3, is core behaviour at every tier, LOD0 included) | Boundary nodes + active nonlinear/port/protection elements (Kron removes `~60–85%` of unknowns at every tier) | **60 Hz** ($\Delta t = 16.667\text{ ms}$) for non-stiff components; **240 Hz** for moving stiff hydraulics unless the quasi-static-chamber crux test passes (§5), and AC-sync components | Full exact protection on active feeders; any switch/fault/overload instantly wakes its Kron block |
| **LOD2 — Lumped** | **The real network at 30 Hz below ~2,000 nodes** (a rig's harness is about 37 µs a solve); **validity-banded Ward / Norton equivalents (§4)** only for large, steady far networks | Real elements, or for big steady networks the equivalent source $(E_{\text{th}}, G_{\text{th}})$ or $(I_N, Y_N)$ + lumped tank/battery/thermal storage integrator | **30 Hz** (electrical/hydraulic) / **10 Hz** (fuel/coolant/thermal) | Aggregate thermal/overcurrent/overpressure trip envelope; exact trip promotes to LOD1/LOD0 |
| **LOD3 — Statistical** | **Zero `kn-net` matrices allocated;** algebraic steady-state energy & mass balance per route segment (`lod-systems.md` §7) | Fuel burn $\dot{m}_f$, net battery current $I_{\text{net}}$ (load − alternator), thermal equilibrium $T_{\text{eq}}$ | **1 Hz** / event-driven / closed-form time skip | Low-fuel / dead-battery / overheat triggers real breakdown event on route |
| **LOD4 — Asleep** | Frozen steady-state operating point (e.g., parked vehicle with key off & zero parasitic load, or steady parasitic battery drain) | Zero solves while steady; exact analytical parasitic discharge $Q(t) = Q_0 - I_{\text{par}} \Delta t$ and thermal decay $T(t) = T_\infty + (T_0 - T_\infty)e^{-\Delta t/\tau}$ | **0 Hz** (evaluated analytically on wake or `1/60 Hz` check) | Wakes immediately on switch throw, grid fault, charger plug-in, or approaching player |

---

## 3. Exact Kron reduction of idle linear subnetworks (core behaviour at every tier)

Kron reduction of linear interiors and series-chain collapse are exact, so they change no answer and apply at
**every** tier, next to the player too. They are core behaviour (network-solvers' stage-1 item 5;
`docs/research/network-solvers.md`), not an LOD1 feature, and land with the core's exact reductions before any LOD
tier (`lod.md` §7.3, step 1j.0).

### 3.1 Mathematical formulation (Schur complement)

In modified nodal analysis (Ho, Ruehli & Brennan 1975) as implemented in `kn-net-core/src/network/component.rs`, a
linear (or locally steady) subnetwork satisfies:

$$\begin{bmatrix} \mathbf{Y}_{bb} & \mathbf{Y}_{bi} \\ \mathbf{Y}_{ib} & \mathbf{Y}_{ii} \end{bmatrix} \begin{bmatrix} \mathbf{x}_b \\ \mathbf{x}_i \end{bmatrix} = \begin{bmatrix} \mathbf{I}_b \\ \mathbf{I}_i \end{bmatrix}$$

where:
- **Boundary nodes $b$** (`retained`): nodes connected to any nonlinear element (`Element::nonlinear() == true`), any
  active mechanical port (`Element::port().is_some()`), any controllable switch/valve/relay, any protection device
  approaching $> 50\,\%$ of its trip curve, any live sensor/instrument/flow-view probe, or an inter-vehicle external
  plug (e.g., a genset feeding the town AC grid).
- **Interior nodes $i$** (`eliminated`): nodes incident **exclusively** to linear, time-invariant (for the current
  operating window) passive elements — cables, busbars, transformers, linear resistors, laminar pipes, fixed orifices
  in linear regime, passive thermal conduction nodes, and open/idle branches.

Because `kn-net-core` guarantees every node carries a positive shunt $g_{\min} + 10^{-10} |Y_{kk}|$ (`component.rs` line
22), $\mathbf{Y}_{ii}$ is strictly diagonally dominant (and symmetric positive definite for real resistive/laminar/thermal
networks, non-singular complex symmetric for AC phasors). Eliminating $\mathbf{x}_i$ yields the **exact Kron-reduced
system** (Kron 1939; Dörfler & Bullo 2013, *IEEE Trans. Circuits Syst. I* 60(1)):

$$\mathbf{Y}_{\text{red}} \, \mathbf{x}_b = \mathbf{I}_{\text{red}}$$

$$\mathbf{Y}_{\text{red}} = \mathbf{Y}_{bb} - \mathbf{Y}_{bi}\,\mathbf{Y}_{ii}^{-1}\,\mathbf{Y}_{ib}, \qquad \mathbf{I}_{\text{red}} = \mathbf{I}_b - \mathbf{Y}_{bi}\,\mathbf{Y}_{ii}^{-1}\,\mathbf{I}_i$$

**Key physical properties preserved identically (to machine precision $\sim 10^{-14}$):**
1. **Exact Kirchhoff current/flow conservation** at every boundary node $b$ (Dörfler & Bullo 2013, Theorem III.4: Kron
   reduction preserves the Laplacian / conductance graph structure and effective resistances $R_{\text{eff}}(u,v)$ between
   all boundary nodes identically!).
2. **Exact total power dissipation:** $\mathbf{x}_b^\top \mathbf{Y}_{\text{red}} \mathbf{x}_b = \mathbf{x}^\top \mathbf{Y} \mathbf{x}$
   when $\mathbf{I}_i = \mathbf{0}$ — internal $I^2 R$ cable losses and laminar pipe head losses are **not** lost; they
   appear identically as boundary power draw!
3. **Exact three-phase AC complex phasor validity:** Works verbatim over `S = kn_math::Complex` for `kn-net-ac`,
   preserving unbalance, neutral return, transformer phase shifts (Dyn11), and IEC 60909 fault impedances at every
   boundary bus!

### 3.2 Fill-in control: degree-bounded sparse Kron elimination

Eliminating a high-degree hub node (like a main vehicle ground busbar or substation bus) creates a dense clique in
$\mathbf{Y}_{\text{red}}$, which would make the reduced matrix *slower* than the original sparse matrix! Therefore
`kn-lod-net` applies **fill-bounded partial elimination** (matching Tinney & Walker 1967 / Davis 2006):
- An interior candidate node $k \in i$ is eliminated **only if** its elimination degree $d(k) \le D_{\max} = 4$ (eliminates
  all series cable/hose chains $d = 2$, T-junctions $d = 3$, and 4-way manifolds $d = 4$, which make up `> 85%` of
  vehicle and grid nodes, with **zero fill explosion** — at most `6` off-diagonal edges created per eliminated node!).
- Higher-degree distribution busbars ($d > 4$) remain in $b$ (acting as natural sparse separators between radial
  branches).
- Each eliminated sub-block stores its sparse factorisation $\mathbf{L}_{ii}\mathbf{U}_{ii}$ (already computed via
  `kn_sparse::Lu<S>`) and coupling matrix $\mathbf{Y}_{ib}$ so internal potentials can be reconstructed in $O(|i|)$
  back-substitution time on demand.

### 3.3 Nonlinear interior branches (diodes, turbulent hoses, lamps)

When a branch contains weakly nonlinear passive elements (such as a turbulent Darcy–Weisbach hose or glowing lamp
filament) that are operating in a **steady regime** ($|\Delta x_k| < 10^{-3} x_k$ for $0.25\text{ s}$):
- At LOD1, its Newton companion stamp $(G_{\text{tan}}, I_{\text{eq}})$ is frozen into the Kron interior block as a
  linear affine element $\mathbf{I}_e = \mathbf{G}_{\text{tan}} \mathbf{v}_e + \mathbf{I}_{\text{eq}}$, storing a
  **validity band** $[v_{\min}, v_{\max}]$ around its linearisation point (typically $\pm 5\,\%$ of operating voltage or
  pressure).
- Each step checks only the boundary potentials $\mathbf{x}_b$ against the block's trigger band (`~2 ns/block`). If any
  boundary potential moves outside the band, the block **invalidates cleanly** and re-enters full Newton iteration on
  that component for the next step!

---

## 4. Ward and Thevenin–Norton equivalents for far circuits (LOD2)

**Ward equivalents are linearisations, invalidated by every switch.** In scene B's pickups every rig toggles a circuit
every step, so a Ward equivalent would be re-extracted every step at the cost of a full solve. So **below ~2,000
nodes the real network runs at the cluster's rate** (a rig's harness is about 37 µs a solve), and a Ward equivalent is
used only for **large, steady far networks**, with a validity band that wakes the full network when its operating
point leaves the band (`docs/research/prevalidate-lod.md` §4, item 7). For such a network at **LOD2**, the whole
electrical, hydraulic, pneumatic or thermal network (thousands of nodes) is replaced by a compact **multi-port Ward /
Norton equivalent**, stamped through the same `NortonEquivalent` struct in
`kn-net-core` that `kn-couple-machines` uses (`consistency.md` §2) (Ward 1949, *AIEE Trans.* 68; Tinney & Powell 1973;
Kundur 1994) interacting with:
1. Its own lumped energy reservoirs (battery pack charge $Q$, hydraulic tank/accumulator oil volume $V$, air receiver
   mass $m_{\text{air}}$, fuel tank mass $m_{\text{fuel}}$, lumped thermal mass $C_{\text{th}} T$);
2. Any active mechanical ports on its reduced tree (engine starter/alternator, traction motor, main hydraulic pump,
   active boom actuator);
3. Any external world port (e.g., a parked EV plugged into a charger, a genset tied to the 11 kV town grid, a trailer
   connected via 7-pin cable or air-brake gladhand).

### 4.1 Electrical (DC & three-phase AC) Ward–Norton equivalent

For a far vehicle or inactive town feeder block with active port set $P$ (usually $|P| \in \{1, 2, 3\}$: e.g., main DC
bus + starter/alternator port, or 3-phase PCC bus):

$$\mathbf{I}_P = \mathbf{Y}_{\text{eq}}\,\mathbf{V}_P - \mathbf{I}_{\text{eq}}, \qquad \text{with } \mathbf{Y}_{\text{eq}} \in \mathbb{R}^{|P|\times |P|} \text{ (DC) or } \mathbb{C}^{3|P|\times 3|P|} \text{ (AC)}$$

- **Exact derivation from full network:** On LOD1 → LOD2 demotion, `kn-lod-net` extracts $(\mathbf{Y}_{\text{eq}},
  \mathbf{I}_{\text{eq}})$ directly from the component's **existing `kn-sparse::Lu<S>` factorisation** by solving $|P|$
  unit boundary probes via `Lu::solve_at` (exactly as `kn-net-core/src/network/ports.rs` already computes port drive
  lines!). Zero separate "fake" model parameters — if a player forgot to wire a headlight, blew a fuse, or fitted an
  undersized `1.5 mm²` cable, $\mathbf{Y}_{\text{eq}}$ reflects the **exact real circuit conductance and active loads**!
- **Exact charge & energy conservation:** At each LOD2 step ($\Delta t_2 = 1/30\text{ s}$):
  - Battery pack charge updates via exact trapezoidal Coulomb counting:
    $$Q_{n+1} = Q_n - \frac{I_{\text{bat},n} + I_{\text{bat},n+1}}{2}\,\Delta t_2, \qquad \text{SoC}_{n+1} = \frac{Q_{n+1}}{Q_{\text{cap}}}$$
  - Battery 2-RC polarization voltages $(V_{1}, V_{2})$ advance via the **exact zero-order-hold (ZOH) exponential**
    (`machines-storage.md`, unconditionally stable at any $\Delta t$ — identical at `240 Hz`, `30 Hz` and `1 Hz`!):
    $$V_{k,n+1} = e^{-\Delta t_2 / (R_k C_k)} V_{k,n} + R_k I_{\text{bat}} \left(1 - e^{-\Delta t_2 / (R_k C_k)}\right)$$
  - Total Joule heating $P_{\text{loss}} = \text{Re}(\mathbf{V}_P^* \mathbf{I}_P) - P_{\text{mech}}$ feeds the
    vehicle's lumped thermal node so cables, alternators and batteries still warm and cool accurately at distance.

### 4.2 Hydraulic & pneumatic LOD2 equivalent (exact fluid volume conservation)

Because `kn-net-fluid` stores **oil volume held in each chamber/accumulator** rather than pressure rates (`decisions.md`
§4), volume conservation across LOD2 is natural and exact:

- **Idle/closed hydraulic branches** (held boom, stowed outriggers): folded into a single lumped compliance volume
  $V_{\text{idle}}$ with total leak conductance $G_{\text{leak}} = \sum_e G_{\text{leak},e}$ draining directly into the
  real hydraulic tank node. If a cylinder has a worn seal (`damage-wear-wear-faults.md`), its real oil leak still
  drains the tank and slowly droops the cylinder at LOD2!
- **Active pump-valve-actuator circuit** (e.g., far excavator digging at LOD2): represented by a 3-node Norton hydraulic
  circuit (`pump_out`, `actuator_cap`, `tank`) using the real pump displacement $D_p$, volumetric efficiency $\eta_v$,
  relief pressure $p_{\text{rel}}$, and equivalent hose resistance $R_{\text{hose,eq}}$ extracted from the full circuit's
  Kron reduction. At `30 Hz`, bulk modulus compliance uses an implicit volume-conserving backward-Euler step:
  $$\frac{V_{\text{held}}(p_{n+1}, x_{n+1}) - V_{\text{held}}(p_n, x_n)}{\Delta t_2} = Q_{\text{in}}(p_{n+1}) - Q_{\text{out}}(p_{n+1})$$
  guaranteeing **exact fluid mass/volume conservation** ($\sum \Delta V_{\text{chambers}} + \Delta V_{\text{tank}} = 0$
  to `< 1e-12 m³`) even at `30 Hz`, with cavitation clamped to the exact same `5 kPa` absolute softplus floor!
- **Pneumatics (air brakes / receivers):** Exact mass balance $\Delta m_{\text{rec}} = (\dot{m}_{\text{comp}} -
  \dot{m}_{\text{leak}} - \dot{m}_{\text{brake}})\,\Delta t_2$ and ideal-gas pressure $p = m R_s T / V$, preserving
  compressor cut-in/cut-out cycling and real leak bleed-down at distance.

### 4.3 Thermal LOD2 equivalent

A far vehicle's multi-node `kn-net-heat` graph (engine block, coolant, oil, radiator, exhaust, cables, brake discs)
reduces to a **3-node modal/lumped thermal network** (`engine_coolant`, `cabin_chassis`, `brakes_drivetrain`) whose
effective thermal capacitances $C_k = \sum_{j \in k} C_j$ and conductances $UA_{km}$ match the exact steady-state
heat-rejection balances of the full graph, integrated by unconditional-stability backward Euler at `10 Hz` (or exact
matrix exponential during LOD3/LOD4 time skips). Total thermal energy $E_{\text{th}} = \sum C_j T_j$ is conserved
identically across every LOD switch.

---

## 5. Slower network rates and stability limits

| Network domain | Stiff timescale $\tau_{\min}$ | LOD0 rate | LOD1 rate | LOD2 rate | Stability condition & promotion rule |
| --- | --- | --- | --- | --- | --- |
| **DC electrical** (resistive + battery 2-RC + ZOH RL) | $R C \ge 1\text{ ms}$; RL ZOH exact | `240 Hz` | `60 Hz` | `30 Hz` | Backward Euler + ZOH RL/RC are **A-stable** for all $\Delta t$; switch/PWM/short-circuit events auto-promote component to `240 Hz` for `120` steps (`0.5 s`) |
| **Three-phase AC phasor** | Rotor swing $f \sim 1\text{–}3\text{ Hz}$; breaker trip `< 10 ms` | `240 Hz` | `60 Hz` | `30 Hz` (steady feeder) | Synchronous generator swing + AVR requires `240 Hz` during fault/sync transients (`|Δf| > 0.2 Hz` or `I > 1.2 I_n` promotes component to `240 Hz` immediately!) |
| **Hydraulics** (compressible oil + actuators) | Short-hose bulk modulus $\omega_h \sim 50\text{–}360\text{ rad/s}$ (`decisions.md` §4) | `240 Hz` | `60 Hz` (idle/held) / **`240 Hz`** (moving stiff cylinder) | `30 Hz` (quasi-steady Norton) | **Hard rule:** Any unreduced hydraulic component with an actively moving cylinder where $\omega_h \Delta t > 1.0$ stays at `240 Hz`; only held/idle or Norton-reduced circuits step at `60/30 Hz` |
| **Pneumatics** | Receiver fill $\tau \sim 2\text{–}60\text{ s}$; valve $\tau \sim 50\text{ ms}$ | `240 Hz` | `60 Hz` | `30 Hz` | Unconditionally stable backward Euler on receiver mass; emergency brake application promotes to `240 Hz` |
| **Fuel & Coolant** | Tank/radiator $\tau \sim 5\text{–}300\text{ s}$ | `240 Hz` | `60 Hz` | `10 Hz` | Always unconditionally stable; exact mass/energy conservation |
| **Heat (`kn-net-heat`)** | Cable $\tau \sim 1\text{–}30\text{ s}$; engine $\tau \sim 100\text{ s}$ | `240 Hz` (or `60 Hz`) | `60 Hz` | `10 Hz` | Backward Euler strictly dissipative & energy-conserving for all $\Delta t$ |

Just like mechanical islands (`lod-mechanical.md` §7.1), reduced network components stagger deterministically across
the master `240 Hz` ticks by their cluster's persistent `SimEntityId` (`comp_phase = sim_entity_id % tick_divisor`) so
frame time stays flat with zero periodic `60 Hz` / `30 Hz` / `10 Hz` spikes.

**Preconditions of slower network rates:**
- **A cap on network short-steps** per step and per frame (review round 10a, item 6): a chattering valve at LOD1 must
  not cost an unbounded number of Newton iterations (one case reached about 245,000). Past the cap the step is reported
  unconverged, not slow (`lod.md` `LV-11`).
- **The quasi-static-chamber crux test** (`docs/research/kernels-and-fleets.md` F3) decides whether moving hydraulics
  may leave 240 Hz at all. If it fails, machines' LOD1 costs 0.75–0.90 of LOD0 rather than 0.30–0.38.

---

## 6. Exact restoration of internal node potentials and element states

The hardest failure mode in naive network LOD is **promotion shock**: waking a far vehicle's 12,800-cable harness or
8,500-hose hydraulic circuit with stale zero voltages or mismatched chamber pressures causes false fuse blows, phantom
inrush currents, relief-valve slams, and 40-iteration Newton hitches (`decisions.md` §11).

Kinetic eliminates promotion shock by **exact algebraic back-substitution** before the first promoted step:

### 6.1 Kron block promotion (LOD1 → LOD0)

1. Given current converged boundary potentials $\mathbf{x}_b$ from the last LOD1 step, recover **every eliminated
   interior node potential** in one sparse back-substitution using the block's cached $\mathbf{L}_{ii}\mathbf{U}_{ii}$:
   $$\mathbf{x}_i = \mathbf{U}_{ii}^{-1}\,\mathbf{L}_{ii}^{-1}\!\left(\mathbf{I}_i - \mathbf{Y}_{ib}\,\mathbf{x}_b\right)$$
   This gives the **exact Kirchhoff solution** for every interior node (residual $\le 10^{-12}$), so the very first
   LOD0 Newton step converges in **1 iteration**!
2. Advance any dormant linear element internal states over the elapsed reduced interval $\Delta t_{\text{elapsed}}$ using
   their exact closed-form integral along the reconstructed steady operating point:
   - **Cable temperatures (`kn-net-heat`):** exact exponential relaxation toward $T_{\text{eq}} = T_{\text{amb}} + I^2 R / UA$
     using reconstructed branch current $I = G_e (x_a - x_b)$;
   - **Fuse / breaker thermal memory $\theta$ (`kn-net-protection`):** exact first-order decay/accumulation
     $\theta(t) = \theta_{\text{eq}} + (\theta_0 - \theta_{\text{eq}}) e^{-\Delta t / \tau_{\text{th}}}$;
   - **Hydraulic chamber stored oil:** exact volume $V_{\text{held}}(p_i, x_{\text{rod}})$ from reconstructed node
     pressure $p_i$ and exact restored rod position $x_{\text{rod}}$ — **zero pressure jump, zero phantom fluid created
     or destroyed!**

### 6.2 Ward / Norton promotion (LOD2 → LOD1 → LOD0)

1. **Off-thread symbolic pre-build:** As a vehicle approaches the LOD2 → LOD1 hysteresis boundary (`lod.md` §4), its
   component `Lu<S>` symbolic factorisation (evicted at LOD2 to save RAM on 100k-part vehicles) is rebuilt on a worker
   thread and taken up deterministically at `step + NET_REBUILD_DELAY` (never blocking the `16.7 ms` frame!).
2. **State seeding from conserved reservoirs:**
   - **Batteries:** Pack-level $\Delta Q$ from LOD2 is distributed across cells in proportion to each cell's stored
     relative capacity / impedance offset (`LodCellDeltaSnapshot`, `~8 B/cell`), preserving exact cell-to-cell
     imbalance (so a weak cell on a far EV stays the exact same weak cell when you return!).
   - **Hydraulic / fuel / air tanks:** Tank level, oil temperature, and accumulator gas volume copy directly from the
     conserved LOD2 reservoir state.
   - **Warm operating-point solve:** One damped steady-state DC/AC/fluid operating-point solve runs with boundary
     potentials pinned to $\mathbf{V}_P$ (with protection trip latches masked for that single seed evaluation so
     initialization transients cannot trip fuses), followed by exact element state sync, before handing off to normal
     `240 Hz` stepping.
3. **Fault / switch / storm wake-up (zero hitch on 5,000-bus AC grid):** On a lightning flashover (`weather-precip.md`)
   or breaker trip inside a Kron-reduced AC feeder of Scene D (`L4`), the pre-allocated fault bus is always a **boundary
   node** (or promotes its small radial feeder block of `≤ 32` nodes in `< 0.04 ms`), so no global `5,000`-bus symbolic
   refactor ever occurs on a fault frame!

---

## 7. Data layouts and solver interfaces

### 7.1 Core data layouts (`kn-lod-net`)

```rust
/// Reduced Kron block replacing an eliminated set of interior nodes in one Component<S>.
pub struct KronBlock<S: kn_net_core::Scalar> {
    pub block_id: u32,
    pub component_id: u32,
    /// Boundary nodes (local indices in the component), sorted ascending.
    pub boundary: Vec<usize>,
    /// Eliminated interior nodes (local indices), sorted ascending.
    pub interior: Vec<usize>,
    /// Cached sparse LU of Y_ii for exact O(|i|) internal potential restoration.
    pub lu_ii: kn_sparse::Lu<S>,
    /// Sparse coupling matrix Y_ib (CSR, rows = interior, cols = boundary).
    pub y_ib_row_ptr: Vec<usize>,
    pub y_ib_cols: Vec<usize>,
    pub y_ib_vals: Vec<S>,
    /// Equivalent reduced admittance entries stamped directly into component's reduced Lu.
    pub y_red_entries: Vec<(usize, usize, S)>,
    /// Equivalent Norton boundary injections I_red = -Y_bi * Y_ii^-1 * I_i.
    pub i_red: Vec<S>,
    /// Validity band [v_min, v_max] on boundary magnitudes; outside triggers instant invalidation.
    pub valid_min: Vec<f64>,
    pub valid_max: Vec<f64>,
    /// Master tick when this block was last synchronised (for closed-form thermal/fuse catch-up).
    pub sync_tick: u64,
}

/// Compact Ward / Norton equivalent for one vehicle's electrical or hydraulic subsystem at LOD2 (128 B fixed header).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct WardEquivalentHeader {
    pub vehicle_id: u32,
    pub domain: u8,             // 0=DC, 1=AC3P, 2=Hydraulic, 3=Pneumatic, 4=Fuel, 5=Coolant, 6=Thermal
    pub port_count: u8,         // typically 1..4 active external/mechanical ports
    pub tick_divisor: u8,       // 8 (30 Hz) or 24 (10 Hz)
    pub tick_phase: u8,         // vehicle_id % tick_divisor
    pub last_tick: u64,
    pub stored_charge_c: f64,   // exact Coulombs (DC) or oil volume m³ (Hyd) or mass kg (Pneu/Fuel)
    pub stored_energy_j: f64,   // exact thermal / capacitive energy (J)
    pub leak_conductance: f64,  // summed real seal/insulation leakage (S or m³/(s·Pa))
    pub trip_limit_flow: f64,   // aggregate fuse/breaker/relief threshold that wakes LOD1
}
```

### 7.2 Minimal hooks in `kn-sparse` and `kn-net-core`

`kn-sparse` and `kn-net-core` stay completely domain-agnostic and clean:

1. **`kn_sparse::Lu::schur_complement(interior: &[usize], boundary: &[usize])`** — deterministic sparse partial
   elimination producing `(lu_ii, y_ib, y_red_entries)` using existing `minimum_degree` ordering restricted to
   `interior` (`d(k) <= 4` fill cap), with exact `libm` arithmetic.
2. **`kn_net_core::Network::set_component_cadence(comp: usize, divisor: u8, phase: u8)`** — steps component `comp` only
   when `master_tick % divisor == phase`, passing exact `dt = (master_tick - last_tick) * h_0` to `Ctx::dt`, with
   exact catch-up when `divisor` shrinks on promotion.
3. **`kn_net_core::Network::attach_kron_block` / `detach_kron_block`** — swaps interior elements out of the active
   Newton loop for their exact `(y_red_entries, i_red)` stamp, and restores exact `x[i]` via `lu_ii.solve_using` on
   detach.
4. **`kn_net_core::Network::extract_norton_at(ports: &[Node]) -> (Vec<S>, Vec<S>)`** — extracts exact multi-port Ward
   admittance and Norton current using `Lu::solve_at`, reusing the existing factorisation with zero extra refactor.

---

## 8. Network LOD validation cases (`LOD-07` to `LOD-12`)

| ID | Test case | Setup & transition | Assertion & stated tolerance | Source / Invariant | Tier |
| --- | --- | --- | --- | --- | --- |
| **LOD-07** | **Exact Kron reduction DC & AC equivalence** | 200-node DC harness (`Scene C` zone) & 100-bus unbalanced 3-phase AC feeder with Dyn11 transformer (`Scene D` zone); Kron-reduce `80%` passive interior nodes | Boundary voltages & currents match unreduced network to **`≤ 1e-10`** relative error; total $I^2 R$ power loss matches to **`≤ 1e-10`**; restored interior potentials match to **`≤ 1e-10`** | Kron (1939); Dörfler & Bullo (2013) Thm. III.4 | **CI** |
| **LOD-08** | **Kron validity-band invalidation & fault wake** | Kron-reduced DC lighting harness + AC feeder suddenly experiences a bolted short on a branch | Validity band triggers wake on the exact fault step; restored internal fuse/MCCB trips within **`±1 step`** of unreduced twin; **zero** symbolic LU refactor hitch | Ho, Ruehli & Brennan (1975); IEC 60947-2 | **CI** |
| **LOD-09** | **DC battery & alternator far-and-back round trip** | Vehicle with 12 V lead-acid battery (`KiBaM` + 2-RC), alternator, 55 W lamps & cooling fan cycles `LOD0 → LOD1 → LOD2 → LOD1 → LOD0` over `120 s` | Final battery charge (Coulombs) & SoC match uninterrupted LOD0 twin within **`0.2 %`**; terminal voltage after restore matches within **`0.5 %`**; zero false fuse blow or current spike on restore | Exact ZOH 2-RC & Coulomb conservation | **CI** |
| **LOD-10** | **Hydraulic circuit LOD0 ↔ LOD2 ↔ LOD0 oil conservation** | Excavator hydraulic circuit (pump, relief, counterbalance valve, 2 cylinders, 1 leaking seal `0.2 L/min`, tank) cycles `LOD0 → LOD1 → LOD2 → LOD0` over `60 s` | Total oil volume (tank + chambers + accumulator + leaked) conserved to **`≤ 1e-10 m³`**; tank drop from real seal leak matches LOD0 twin within **`1.0 %`**; restored chamber pressure has **`< 0.5 %`** step error (no relief slam!) | `decisions.md` §4 volume-held formulation | **CI** |
| **LOD-11** | **Multi-rate network catch-up & stiffness guard** | Moving stiff hydraulic cylinder ($\omega_h = 300\text{ rad/s}$) attempts demotion to `60 Hz`; idle held cylinder demotes to `60 Hz`, then valve opens mid-frame | Stiff active cylinder stays pinned at `240 Hz` automatically; held cylinder catches up cleanly on valve open with flow imbalance **`≤ 1e-10 m³/s`** and zero ringing | `decisions.md` §4; Constantinescu & Sandu (2007) | **CI** |
| **LOD-12** | **12,800-cable / 8,500-hose vehicle promotion (`L2`)** | Scene I's full `31,299`-node network demotes to LOD2 Ward equivalent (`Lu` evicted, saving `~95 MB`), then promotes back to LOD0 with off-thread symbolic rebuild | Peak promotion frame **`≤ 12 ms`** (`< 16.7 ms`); restored node potentials converge in **`≤ 2`** Newton iterations; 1-vs-10-thread hash **bit-identical** | `PLAN.md` §17.1a, §22.4 | **Gate** |

---

## 9. References

- Davis, T. A. (2006). *Direct Methods for Sparse Linear Systems*. SIAM. ISBN `978-0-89871-613-9`.
- Dörfler, F., & Bullo, F. (2013). Kron reduction of graphs with applications to electrical networks. *IEEE Transactions on Circuits and Systems I: Regular Papers*, 60(1), 150–163.
- Gilbert, J. R., & Peierls, T. (1988). Sparse partial pivoting in time proportional to arithmetic operations. *SIAM J. Sci. Stat. Comput.*, 9(5), 862–874.
- Ho, C.-W., Ruehli, A. E., & Brennan, P. A. (1975). The modified nodal approach to network analysis. *IEEE Transactions on Circuits and Systems*, 22(6), 504–509.
- Kron, G. (1939). *Tensor Analysis of Networks*. John Wiley & Sons.
- Kundur, P. (1994). *Power System Stability and Control*. McGraw-Hill. ISBN `978-0-07-035958-1`.
- Liu, J. W. H. (1990). The role of elimination trees in sparse factorization. *SIAM J. Matrix Anal. Appl.*, 11(1), 134–172.
- Nagel, L. W. (1975). *SPICE2: A Computer Program to Simulate Semiconductor Circuits*. Memorandum ERL-M520, UC Berkeley.
- Tinney, W. F., & Powell, W. L. (1973). Notes on network reduction for power system equivalents. *IEEE PICA Conference Proceedings*.
- Tinney, W. F., & Walker, J. W. (1967). Direct solutions of sparse network equations by optimally ordered triangular factorization. *Proceedings of the IEEE*, 55(11), 1801–1809.
- Ward, J. B. (1949). Equivalent circuits for power-flow studies. *Transactions of the American Institute of Electrical Engineers*, 68(1), 373–382.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-lod.md` (§8.3, items 17–19), applied here: Kron reduction of linear
interiors and series collapse are core behaviour at every tier, not an LOD1 feature (§2, §3); Ward equivalents are
linearisations invalidated by every switch, so below ~2,000 nodes the real network runs at the cluster's rate and Ward
is kept, with a validity band, only for large steady far networks (§2, §4); the short-step cap and the
quasi-static-chamber crux test are preconditions of slower rates, and components are phased by `SimEntityId` (§5).
