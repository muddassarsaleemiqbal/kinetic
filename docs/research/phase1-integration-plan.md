# Phase 1 Integration Plan: Merging the Four Physics Spikes into the Core

Date: 2026-12-13. Design-only synthesis; no product code, no builds, and no edits outside this document.

Four standalone spikes proved Phase 1's highest-risk physics against Kinetic's reduced-coordinate ($\Omega$) multibody core and MNA network core:
- **Spike T (`spikes/tyre/RESULTS.md`):** anisotropic brush tyre, series friction row, 5×5 wheel block, K5 spin rule.
- **Spike S (`spikes/soil/RESULTS.md`):** bucket 2×2 non-associated cutting block, elastoplastic Bekker station normals, lumped Janosi–Hanamoto track shear, in-place `set_body_payload`.
- **Spike R (`spikes/rotor/RESULTS.md`):** `LinkKind::RotorHub` decoupled blade spin inertia and `kn-aero-rotor` swept-azimuth BEMT + Pitt–Peters kernel.
- **Spike P (`spikes/pneumatic/RESULTS.md`):** `Domain::Pneumatic`, `stamp::asymmetric_branch`, `SonicConductance`, and `kn-net-pneumatic` air-brake networks.

This plan merges all four adoption recipes into **one ordered integration sequence** for the real core (`kinetic-rebuild`), eliminating duplicate mechanisms, resolving cross-spike conflicts, collecting every design-document correction, and tracking what remains unproven.

**Baseline assumed (Round 22):**
- Joint dry-friction position projection for 1-DOF joints (`crates/kn-constraint/src/project.rs`, commit `6827c0c`, from `spikes/tyre/RESULTS.md` defect 2).
- `docs/design/air-water-aero.md` §4.3 Pitt–Peters antisymmetric $\mathbf{L}(\chi)$ and $\mathbf{V}\mathbf{L}(\chi)^{-1}$ (commit `0724da8`, from `rotor-derisk.md` §1.4).
- Round 22 core fixes in flight: `kn-couple` gauge consistency (`spikes/soil/RESULTS.md` defect 7), compliant-row damper reading $(u_1 - u_0)/h$ and relaxing sweep reading projected positions (`spikes/soil/RESULTS.md` defects 1–2), and per-island substep decisions (`spikes/rotor/RESULTS.md` R1). Round P1-R1 verifies each of these before any domain code ports on top.

---

## 1. Shared Core Mechanisms (Each Defined Once)

Six core mechanisms cover all four spikes and replace overlapping design-doc hooks (`ExternalRow` and traction-side `BodyDamping` in `docs/design/consistency.md` §2).

### 1.1 Link-Block Row Kind (`Kind::LinkBlock`, `Owner::LinkBlock`)

**Problem solved:** Spikes T and S independently added a post-contact row kind (`Kind::Tyre`, `Kind::Soil`), an island member, a `Part` borrow, and per-substep prepare/solve/finish hooks—all operating on rows acting on one link against its operational-space inverse inertia $\Omega_{\text{link}}$ (`spikes/tyre/RESULTS.md`, `spikes/soil/RESULTS.md` recipe item 2). Merging them once avoids duplicate row dispatch, duplicate island splitting, and diverging compliant-row rules.

**Shared compliant-row invariants (mandatory for every `LinkBlock` tool; `spikes/soil/RESULTS.md` recipe item 1, `spikes/tyre/RESULTS.md` §1):**
1. **Last-solved coefficients:** Speed-dependent terms, yield caps, and brush linearisations are read from the last solved state (substep start velocities and last impulses), never from the free motion's end (`spikes/tyre/RESULTS.md` §1; `spikes/soil/RESULTS.md` defect 3).
2. **Coordinate-rate damping:** Position-anchored compliant rows damp $(u_1 - u_0)/h$ using carried $u_0$, never $J v$ (held links report $\tfrac{1}{2} a h$ in $J v$; `spikes/soil/RESULTS.md` defect 1).
3. **Projected-pose relaxing sweep & return mapping:** In the relaxing sweep, position-anchored springs evaluate $h(k u_1 + c(u_1 - u_0)/h)$ at the post-projection pose with backward-Euler return mapping on yield caps (`spikes/soil/RESULTS.md` defects 2 & 4). Velocity-transport series rows (tyre tangents + brake) re-solve their coupled block in both sweeps while reading the normal gap at the post-projection pose (Conflict 2 in §4).
4. **Push-side storage for non-associated rows:** `row.sides[0]` always carries the **push** spatial direction (e.g. $-( \hat{c} + \eta \hat{u})$ for the bucket cut), so generic `warm_start`, `record_impulses`, `store_impulses`, and composite rider weld-load readouts remain exact; any distinct **measuring** direction ($\mathbf{m}_0$) lives in the tool's substep frame (`spikes/soil/RESULTS.md` recipe item 2).
5. **Own drift:** `build_rows` runs `add_drift` only on rows before the `LinkBlock` section; each tool frame computes its own drift along its true measuring direction (`spikes/soil/crates/kn-constraint/src/rows.rs`).

**API sketch (`kn-constraint`):**
```rust
// crates/kn-constraint/src/rows.rs
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkBlockId {
    Tyre(usize),
    Bucket(usize),
    Crawler(usize),
    // Reserved for Phase 1d rail wheelsets (prevalidate-tyres-tracks.md §4.5):
    // RailWheel(usize),
}

// In Kind:
Kind::LinkBlock {
    block: LinkBlockId,
    axis: usize,
    /// Precomputed Ω · j_push for Side::Body rows (Sv::ZERO for Side::Dof rows).
    resp: Sv,
}

// In Owner:
Owner::LinkBlock { block: LinkBlockId, axis: usize }
```
- **Row placement:** Appended strictly **after** `Kind::Normal` and `Kind::Friction` so `first_contact(rows)` and the symmetric $LDL^\top$ joint blocks are untouched (`spikes/tyre/RESULTS.md`, `spikes/soil/RESULTS.md`).
- **Substep lifecycle (`kn-constraint/src/substep.rs`, `solve/link_block.rs`):**
  - `Scene::prepare_link_blocks(h_island)` (per tool frame, last-solved coefficients);
  - `Scene::build_link_block_rows(island, rows)` (warm-started from tool's stored `lambda * (h_island / lambda_step)`);
  - `Part::prepare_link_blocks(rows)` (computes `resp = t.omega_mul(link, j)` for every `Side::Body` row; for tools with a `Side::Dof` brake/sprocket row, computes one `t.respond(&span, &[Source::Joint(link, X)])` per wheel into the tool frame);
  - `Part::solve_link_blocks(rows, touched, bias)` (one velocity read and one batched `t.push_impulse` per tool per sweep; dispatches by `LinkBlockId` to: 5×5 exact active set with friction ellipse for `Tyre`, 6-state non-associated 2×2 active set with Painlevé floor $a_{00} \ge \gamma_0 + 0.25 k_{hh}$ for `Bucket`, 8-pass local PGS with Mohr–Coulomb shear disk for `Crawler`);
  - `Scene::finish_link_blocks(h_island)` (carcass deflection $u_1$, plastic sinkage $z_p$, shear/cut anchor advance, `lambda_step = h_island`).
- **Island membership (`kn-constraint/src/part/split.rs`):** `Member::LinkBlock(LinkBlockId)` joins the tool's body tree into its island; no tool ever reads another island.

**Spikes & Phase 1 domains needing it:**
- Spike T (tyres), Spike S (bucket + crawler), Phase 1c (`kn-couple-terrain`), Phase 1d (`kn-couple-traction`: tyres, LOD tracks, rail wheelsets).

**Tests:**
- Compliant plate on a slider holds exact $p / k_0$ with zero damper bias at rest (`spikes/soil/RESULTS.md` recipe item 1).
- Bucket stall $H = k u$ to within $0.2\%$ after loop projection (`spikes/soil/RESULTS.md` defect 2).
- 10,000 random 2×2 non-associated bucket pairs vs long PGS + Painlevé guard unit test (`spikes/soil/RESULTS.md`).
- 5×5 wheel active-set unit test (brake-saturated + tread-saturated independence, release of inward residual, ellipse re-projection; `spikes/tyre/RESULTS.md` defect 1).
- Regression: world with zero `LinkBlock`s builds zero block rows and keeps existing scene hashes identical.

---

### 1.2 Friction Rows with Position Anchors & Air-Brake Bound

**Problem solved:** Spike T proved that velocity-only `Kind::Bounded` joint friction creeps $\tfrac{1}{2}\alpha h^2$ per substep under steady drive torque (rolling a braked car back 854 mm in L5; `spikes/tyre/RESULTS.md` defect 2). Round 22 (`6827c0c`) fixed standalone 1-DOF `Owner::JointFriction` via position projection in `kn-constraint/src/project.rs`. Meanwhile, Spike P (`spikes/pneumatic/RESULTS.md` recipe item 4) produces a hub brake torque bound `HubBrake::row_bound(service, spring) -> NewtonMeters` that must feed the wheel hinge's brake row—which for a tyred wheel **must** live inside the tyre's 5×5 `LinkBlock` (not a separate joint-block row, or Gauss–Seidel contracts only 17%/sweep; `prevalidate-tyres-tracks.md` §2.2).

**Unified design & API sketch (`kn-physics`, `kn-constraint`, `kn-net-pneumatic`):**
```rust
// crates/kn-physics/src/world/api.rs
impl World {
    /// Sets dynamic dry-friction / brake torque (hinge, N·m) or force (slider, N) bound on a 1-DOF joint
    /// for the next step without counting a topology edit or staling the packed lone solver.
    pub fn set_joint_friction(&mut self, joint: JointId, bound: f64); // typed wrapper: set_hinge_brake(JointId, NewtonMeters)
}

// crates/kn-net-pneumatic/src/chambers/hub.rs (unchanged from Spike P)
impl HubBrake {
    pub fn s_cam(slack: Meters, cam: Meters, factor: f64, drum: Meters) -> Self;
    /// Anti-compounding: max(service, spring) * (slack / cam) * factor * drum.
    pub fn row_bound(&self, service: Newtons, spring: Newtons) -> NewtonMeters;
}
```
- **Single-source brake consumption rule (no double braking):**
  - Every wheel hinge carries one brake/friction bound on its joint (`j.friction_bound`).
  - If a wheel body owns a `LinkBlockId::Tyre`, the tyre block's axis-4 (`Side::Dof`) brake row **reads `j.friction_bound`** (with its own position drift `c = 0.5 * h * (start + qd)` and warm-started `lambda[4]`), and `Scene::joint_rows` **skips** emitting a duplicate standalone `Owner::JointFriction` row for that joint's DOF 0.
  - If a joint has no tyre `LinkBlock` (winch drum, slewing brake, driveline parking brake, Phase 1e dry/wet clutches), `Scene::joint_rows` emits `Kind::Bounded { max: bound * h }` with Round 22's sticking position projection (`project.rs` `row_target` for `Owner::JointFriction { dof: 0 }`) and stores `j.lambda[5]` for warm start.
- **Air-network wiring:** At each network commit (in `kn-couple-traction` for wheel brakes; `kn-couple-machines` for PTO/shaft brakes), read `BrakeChamber::pushrod_force()` and `SpringBrakeChamber::pushrod_force()`, compute `HubBrake::row_bound(service, spring)`, and call `world.set_hinge_brake(wheel_hinge, torque)`.

**Spikes & Phase 1 domains needing it:**
- Spike T (L1–L5 wheel brake), Spike P (`HubBrake::row_bound`), Phase 1d (`kn-couple-traction`), Phase 1e (`kn-drivetrain` clutches/brakes).

**Tests:**
- Standalone hinge held by 10 N·m friction against 5 N·m drive creeps $< 1\,\mu\text{rad}$ over 60 s and slips at $(\tau - \tau_f)/I$ past the bound (already in `kn-physics/src/tests/friction.rs`, `6827c0c`).
- Tyre wheel with `set_hinge_brake` emits exactly one brake row (inside the tyre block, zero duplicate `Owner::JointFriction` rows), passes L1–L5.
- `HubBrake::row_bound` hand check (`17.6 kN·m` at `10 kN`, anti-compounding `max(service, spring)`; `spikes/pneumatic/RESULTS.md`).
- Coupled air-brake-to-tyre test: 5-axle rig applies FMVSS 121 service brake to full stop on 20° slope, holds with zero creep, then ruptures parking line so spring brakes engage and hold.

---

### 1.3 In-Place Dynamic Payload (`World::set_body_payload`)

**Problem solved:** Calling `World::set_mass` at 240 Hz explodes welded composites, marks `self.lone.resident = false`, increments `self.edits` (forcing world-wide broad/narrow contact detection and `plan_lone`), lacks CoM offset and full 3×3 inertia, and creates phantom momentum (`soil-derisk.md` §1 Rank 3; `spikes/soil/RESULTS.md` S5 control).

**API sketch (`kn-physics`, `kn-articulation`):**
```rust
// crates/kn-physics/src/world/payload.rs
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Payload {
    pub mass: Kilograms,
    /// Centre of mass in the body's own frame (m).
    pub centre: DVec3,
    /// Inertia tensor about `centre`, in the body's axes (kg·m², symmetric).
    pub inertia: DMat3,
}

impl Payload {
    pub const NONE: Self = Self { mass: Kilograms::ZERO, centre: DVec3::ZERO, inertia: DMat3::ZERO };
}

impl World {
    /// Updates a dynamic body's carried payload in place: no composite split/merge,
    /// `lone.resident` stays true, `edits` is unchanged, `LinkKind` is preserved.
    /// Mass gain (pickup from rest): conserves tree generalized momentum via `take_momenta_lean`.
    /// Mass loss (pour): preserves velocities.
    /// Optional `incoming_velocity` overload (Phase 1e/1f fuel/water) applies Δm (v_in − v).
    pub fn set_body_payload(&mut self, body: BodyId, payload: Payload) -> bool;
    pub fn payload(&self, body: BodyId) -> Payload;
}

// crates/kn-articulation/src/momentum.rs
impl Tree {
    /// Generalized-momentum velocity restore without ball-joint armature refinement passes;
    /// path-scoped articulated-inertia update along `link`'s ancestor chain when no other link changed.
    pub fn take_momenta_lean(&mut self, statics: &[Pose], momenta: &[Sv], changed_link: Option<usize>);
}
```
- **Invariants (`spikes/soil/RESULTS.md` recipe item 5, defects 5–6):**
  - Never calls `explode_of`, never clears `self.lone.resident`, never increments `self.edits`.
  - Stored in `BTreeMap<usize, Payload>` (deterministic order; included in `write_state` when non-empty and in full-state saves).
  - Re-applied automatically after any real weld/split merge (`reapply_payloads`).
  - Recomputes `loop_shares` only when cumulative payload delta exceeds half the link's mass (`spikes/soil/RESULTS.md` defect 6).
  - **Cost closure for S5's 2 µs gate:** Path-scoped ABA inertia update in `take_momenta_lean` (4 links along the bucket-to-root path instead of all 13 tree links, cutting pickup from 3.0 µs to ~1.0 µs) and/or 60 Hz terrain-tick payload cadence (`spikes/soil/RESULTS.md` §"Criteria that fail as written" item 5).

**Spikes & Phase 1 domains needing it:**
- Spike S (bucket soil), Phase 1c (`kn-couple-terrain`: bucket + sliding dump-truck load), Phase 1e (`kn-storage`: sloshing fuel tanks), Phase 1f (`kn-flood`: compartment floodwater), Phase 1h (ice accretion).

**Tests:**
- S5 in-place gate: 2,736-step dig + 101 payload updates beside 100 sleeping crates → 0 composite splits/merges, `lone.resident == true` every step, 0 `edits` increments, crate pile asleep throughout (`spikes/soil/RESULTS.md`).
- S5 momentum gate: free-coasting 1,500 kg pickup conserves tree linear and angular momentum to $\le 10^{-12}$ (spike achieved $2.4 \times 10^{-16}$ / $2.2 \times 10^{-16}$).
- S5 statics gate: boom cylinder force given to world and crawler base weight match hand virtual-work statics within $\le 0.5\%$.
- S5 cost gate: pickup call $\le 2.0\,\mu\text{s}$ (with path-scoped ABA) and pour $\le 0.5\,\mu\text{s}$.

---

### 1.4 Decoupled Rotor Hub Link Kind (`LinkKind::RotorHub`) & `World::apply_torque`

**Problem solved:** Putting flapping blades' polar inertia $N_b I_\beta$ into a rigid link's inertia tensor creates a false rigid-flywheel gyroscopic torque ($-2.3\times$ wrong roll rate in R3; `spikes/rotor/RESULTS.md`) and inflates `Link::wobble`; omitting it loses shaft inertia, autorotation kinetic energy, and airframe torque reaction. Simultaneously, routing aerodynamic drag torque $Q$ through `Drive::Torque` cancels airframe yaw reaction because a drive is internal (`spikes/rotor/RESULTS.md` defect 6).

**API sketch (`kn-articulation`, `kn-physics`):**
```rust
// crates/kn-articulation/src/tree.rs
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum LinkKind {
    #[default]
    Rigid,
    /// Axisymmetric leaf hub whose hinged blades have spin inertia `blade_spin_inertia` (N_b * I_β, kg·m²)
    /// about the hinge axis alone. Excluded from rigid gyro bias `v ×* (I v)` and `Link::wobble`.
    RotorHub { blade_spin_inertia: f64 },
}

// crates/kn-physics/src/world/rotor.rs
impl World {
    /// Marks a hinged leaf body as a RotorHub; validates finite >= 0 inertia and hinge joint.
    pub fn set_rotor_hub(&mut self, body: BodyId, blade_spin_inertia: KilogramMetersSquared) -> bool;
    /// Pure external world-frame moment (N·m) for the next step only; wakes the body's tree.
    /// Clears `lone.resident` ONLY if `body` is currently packed in `lone` (never disturbs unrelated piles).
    pub fn apply_torque(&mut self, body: BodyId, torque: DVec3);
    /// Diagnostics / CI guards:
    pub fn rk_steps(&self, body: BodyId) -> Option<u32>;
    pub fn spin_exempt(&self, body: BodyId) -> bool;
    pub fn rotor_hubs_not_exempt(&self) -> usize;
    pub fn split_rate(&self, body: BodyId) -> Option<f64>;
    pub fn tree_angular_momentum(&self, body: BodyId, point: DVec3) -> Option<DVec3>;
}
```
- **ABA invariants (`kn-articulation/src/dynamics.rs`, `tree.rs`, `momentum.rs`):**
  - Compute rigid gyroscopic bias `v.cross_force(rigid_inertia.mul_motion(v))` **before** adding `blade_spin_inertia * outer(axis_world, axis_world)` to `ia.aa` (`c = v × S qd` is orthogonal to `axis_world`, so `ia * c` never touches it; `spikes/rotor/RESULTS.md`).
  - `Link::spins_on_its_axis()` accepts `RotorHub` when `blade_spin_inertia.is_finite() && blade_spin_inertia >= 0.0` (plus existing leaf, unlimited hinge, zero stiffness, on-axis CoM, equal transverse inertia checks).
  - `Link::wobble()` reads `link.inertia` (rigid hub only).
  - `kinetic_energy`, `Link::momentum`, `keep_momenta`, and `transmitted_forces` include $\tfrac{1}{2} I_b (\mathbf{a}\cdot\boldsymbol{\omega})^2$ and $I_b (\mathbf{a}\cdot\boldsymbol{\omega})\mathbf{a}$ along the current axis with no gyroscopic exchange.
  - `write_state` omits `LinkKind::Rigid` and diagnostic `rk_steps` so non-rotor scene hashes remain unchanged (`spikes/rotor/RESULTS.md` defect 7).
- **Wrench routing rule (mandatory for all external aerodynamic/hydrodynamic torques):**
  - Hub net force $(\bar{H}, \bar{Y}, \bar{T})$ → `apply_force_at` on hub centre;
  - Hinge/stop/2-per-rev moments → `apply_torque` on parent airframe;
  - Aerodynamic torque $-\bar{Q}$ and coning Coriolis → `apply_torque` on hub;
  - Engine/governor/transmission → `Drive::Torque` on mast hinge (`spikes/rotor/RESULTS.md` recipe item 4).

**Spikes & Phase 1 domains needing it:**
- Spike R (helicopters, 2-blade propellers, marine screws), Phase 1f (`kn-aero-rotor`, `kn-hydro` propellers, `kn-couple-air-water`).

**Tests:**
- R2: vacuum spin-up + freewheel: $\Omega$, fuselage yaw, angular momentum, and freewheel energy accurate to $\le 10^{-11}$ (spike: $4\text{–}6 \times 10^{-14}$).
- Torque-reaction regression test: engine torque balanced by external hub torque produces exact $-Q/I_{\text{air}}$ yaw; routing air torque into `Drive::Torque` fails (`spikes/rotor/RESULTS.md` defect 6).
- `rotor_hubs_not_exempt() == 0` CI assertion on every rotorcraft scene.
- Non-rotor scene hash regression: scenes A, B-pickups, E, G, H bit-identical to pre-change hashes (`spikes/rotor/RESULTS.md` defect 7).

---

### 1.5 Per-Island Substep Decisions & Per-Island Scaling

**Problem solved:** Globally deciding `self.substeps_now` across the entire world caused one chaotic or fast-turning island (such as Scene A's crane) to force every unrelated island—hovering helicopters, driving pickups, digging excavators—to multiply its substeps (`spikes/rotor/RESULTS.md` R1). Round 22 is making substep counts per island.

**Contract required by all four spikes:**
- **Island substep count:** Each island $I$ computes $n_I = \max(\text{base}, \text{substeps\_for}(\max_{t \in I} \text{turning}(t, \text{read})))$ with $h_I = \Delta t_{\text{step}} / n_I$, leaving all other islands at $n = 1$ (default base = 1 substep at 240 Hz; `docs/design/consistency.md` §3.1).
- **K5 exemption preservation:** A body owning a `LinkBlockId::Tyre` or `LinkKind::RotorHub` is **not** marked in `read_bodies()` by its `LinkBlock` rows (and a tyre excludes its wheel–ground rigid contact pair by kind), so wheels at 10–30 m/s and rotors at 55–283 rad/s stay exempt from both world substeps and RK4 microstep splits (`spikes/tyre/RESULTS.md` §Spin rule; `spikes/rotor/RESULTS.md` R1).
- **Per-island impulse rescaling and load readout:**
  - Replace global `World::impulse_step` rescaling with per-island (or per-owner `lambda_step`) rescaling $h_I / h_{I,\text{prev}}$ so islands stepping at different $n_I$ never corrupt each other's warm starts.
  - `World::read_loads` divides each tree's impulses and loop loads by that tree's island's last $h_I$ (not a single global `h`).
- **Determinism:** Each island steps $n_I$ substeps independently in parallel on the thread pool and writes back in deterministic island order; islands never read each other's substep counts.

**Spikes & Phase 1 domains needing it:**
- Spike R (R1 mixed-world isolation), Spike T (P1 fleet at 1 substep), Spike S (S1 1-substep dig beside active piles), all of Phase 1c–1j.

**Tests:**
- Mixed-world R1 (restated): Scene A + helicopter (55.5 / 267 rad/s) + 2-blade prop (283 rad/s) + boat screw (209 rad/s) for 1,200 steps → every rotor island takes $n_I = 1$ substep and `rk_steps == 1` on every step, even on steps where Scene A splits to 9 substeps; `rotor_hubs_not_exempt() == 0`.
- Per-island load readout test: an island running at $n_I = 4$ beside a resting island at $n_J = 1$ both report exact $m g$ contact/joint loads.
- Determinism: mixed world at 1 vs 10 threads produces bit-identical full-state hashes.

---

### 1.6 Network Core Additions (`kn-net-core`, `kn-units`)

**Problem solved:** Compressible gas networks conserve mass flow ($\text{kg/s}$), not volumetric flow ($\text{m}^3/\text{s}$), and choked ISO 6358 restrictions have unsymmetric Jacobians ($\partial \dot{m}/\partial p_{\text{down}} = 0$) (`prevalidate-pneumatics.md` §1.1; `spikes/pneumatic/RESULTS.md`).

**API sketch (`kn-net-core`, `kn-units`):**
```rust
// crates/kn-units/src/quantities.rs
// ISO 6358 sonic conductance C in m³/(s·Pa) referenced to ANR (ISO 8778).
pub struct SonicConductance(f64);

// crates/kn-net-core/src/element.rs
pub enum Domain {
    Electric, Hydraulic, Fuel, Coolant, Thermal,
    /// Compressed air: gauge Pa (Node::REFERENCE = atmosphere), conserved mass flow kg/s.
    Pneumatic,
}
// Domain::Pneumatic constants:
//   potential_tolerance = 1e-2 Pa
//   flow_tolerance      = 1e-12 kg/s   (chosen over 1e-10; see §4 Conflict 6)
//   gmin                = 1e-18 kg/(s·Pa)
//   shunt_per_diagonal  = 1e-10
//   conserves()         = true  (shunts matrix-only)

// crates/kn-net-core/src/stamp.rs
/// Two-terminal branch carrying `i` from `p` to `q` with unsymmetric partials `gp = ∂i/∂v_p`, `gq = ∂i/∂v_q`.
pub fn asymmetric_branch<S: Scalar>(
    flows: &mut [S], jac: &mut [S], n: usize, (p, q): (usize, usize), i: S, (gp, gq): (S, S),
);
```
- **Nothing else in `kn-net-core` changes:** `Component`, `fixed.rs` stack stamps, `kn-sparse` op-list LU, backtracking line search, `Limit::Knee`, `substep.rs`, `latency.rs`, and `ports.rs` are reused unmodified (`spikes/pneumatic/RESULTS.md` recipe item 1).

**Spikes & Phase 1 domains needing it:**
- Spike P (`kn-net-pneumatic`), Phase 1d/1e (`kn-couple-traction` air brakes, `kn-couple-machines` compressor & gearbox splitter/range cylinders, pneumatic tools).

**Tests:**
- `stamp::asymmetric_branch` Jacobian finite-difference test (choked and subsonic regimes; `spikes/pneumatic/RESULTS.md`).
- Sealed-circuit 1,000-step mass audit traced to Newton residuals: relative mass drift $\le 10^{-13}$ (with `flow_tolerance = 1e-12 kg/s`, spike measured $9.99 \times 10^{-15}$).
- 0.5 mL slam test ($\Delta t / \tau = 233$): 0 substeps, 0 singular parts, $\le 11$ Newton iterations, zero overshoot.

---

### Summary Matrix: Shared Mechanisms vs Spikes

| Mechanism | Owning Crate(s) | Spike T (Tyre) | Spike S (Soil) | Spike R (Rotor) | Spike P (Pneu) | Round 22 Status |
| --- | --- | :---: | :---: | :---: | :---: | --- |
| `LinkBlock` row kind & compliant rules | `kn-constraint` | Required | Required | — | — | Compliant rules in flight; `LinkBlock` new |
| Position-anchored friction + hub brake bound | `kn-constraint`, `kn-physics` | Required | — | — | Feeds bound | `6827c0c` landed for standalone `JointFriction` |
| `set_body_payload` + `take_momenta_lean` | `kn-articulation`, `kn-physics` | — | Required | — | — | New |
| `LinkKind::RotorHub` + `apply_torque` | `kn-articulation`, `kn-physics` | — | — | Required | — | New |
| Per-island substeps + per-island `h` scaling | `kn-physics`, `kn-constraint` | Uses (K5) | Uses (1 sub) | Required (R1) | — | Per-island split in flight; `h` readout/rescale audit |
| `Domain::Pneumatic`, `asymmetric_branch`, `SonicConductance` | `kn-net-core`, `kn-units` | — | — | — | Required | New |

---

## 2. Ordered Port Sequence (3–6 Hour Agent Rounds)

The sequence respects `docs/PLAN.md` §17.7 and `docs/roadmap/phase-1.md` (core hooks before domains; terrain → traction → machines → air & water), while landing the small, dependency-free `kn-net-pneumatic` crate before traction coupling so air brakes wire directly into the tyre wheel block on first integration. Every round targets **3–6 hours** of single-agent work and keeps `just ci` green under 2 minutes.

### Round P1-R1: Core Foundation A — Per-Island `h`, Compliant-Row Contract, `LinkBlock` Seam, `det::cbrt`, `apply_torque`
- **Scope:**
  - Verify Round 22 fixes on `main`: joint-friction position projection (`6827c0c`), `kn-couple` gauge consistency, compliant-row damper & relaxing-sweep rules, and per-island substepping.
  - Extend per-island substep length $h_I$ to `World::read_loads` and per-owner impulse rescaling (replacing global `impulse_step` assumptions).
  - Add `kn_math::det::cbrt` (`spikes/tyre/RESULTS.md`).
  - Add `Kind::LinkBlock`, `Owner::LinkBlock`, `Member::LinkBlock`, empty `solve/link_block.rs` dispatch, and `add_drift` exclusion for `LinkBlock` rows (`spikes/soil/RESULTS.md` recipe item 2).
  - Add `World::apply_torque` (clearing `lone.resident` only if target is a packed lone body) and `World::set_hinge_brake` / `set_joint_friction` (non-edit).
  - Enforce `write_state` omission of default/empty optional fields.
- **Entry tests (corrected wording):**
  - Round 22 standalone hinge friction hold ($< 1\,\mu\text{rad}$ over 60 s under 5 N·m drive / 10 N·m friction) passes.
  - `kn-couple` held-slider test: hydraulic gauge agrees with force given to world within $\le 0.1\%$ at rest (`spikes/soil/RESULTS.md` defect 7).
  - Per-island load test: island at 4 substeps beside resting island at 1 substep both read exact $m g$.
  - `det::cbrt` round-trip and negative-input unit tests.
- **Exit gates:**
  - All existing `kn-constraint`, `kn-articulation`, `kn-physics`, `kn-couple` suites pass; `cargo clippy --all-targets` clean.
  - **Determinism & regression:** existing stress scenes A, B-pickups, E, G, H produce bit-identical hashes vs pre-R1 baseline on 1 and 10 threads.
  - **Cost:** zero measurable regression on scenes A, B-pickups, E, G, H (empty `LinkBlock` lists take zero work).

### Round P1-R2: Core Foundation B — In-Place `set_body_payload` & `LinkKind::RotorHub`
- **Scope:**
  - Port `Payload`, `World::set_body_payload`, `reframe`, `reapply_payloads`, and `Tree::take_momenta_lean` (upgraded to path-scoped ancestor-chain ABA inertia update so a 13-link excavator pickup stays $\le 2.0\,\mu\text{s}$; `spikes/soil/RESULTS.md` recipe item 5).
  - Port `LinkKind::RotorHub { blade_spin_inertia }` in `kn-articulation` (`tree.rs`, `dynamics.rs`, `momentum.rs`, `transmitted.rs`) and `World::set_rotor_hub`, `rk_steps`, `spin_exempt`, `rotor_hubs_not_exempt`, `split_rate`, `tree_angular_momentum` (`spikes/rotor/RESULTS.md` recipe items 1–2).
  - Preserve `LinkKind` inside `reframe`; forbid welding a child onto a `RotorHub` leaf (flagged by `rotor_hubs_not_exempt`).
- **Entry tests (corrected wording):**
  - **S5 in-place & momentum (`spikes/soil/RESULTS.md`):** 1,500 kg pickup beside 100 sleeping crates → 0 composite splits/merges, `lone.resident == true` every step, `edits` unchanged, crate pile asleep throughout; free-coast momentum conservation $\Delta P/P, \Delta L/L \le 10^{-12}$.
  - **R2 vacuum spin-up (`spikes/rotor/RESULTS.md`):** 560 kg airframe + `RotorHub` ($I_{\text{sh}} = 1, I_b = 138.4\,\text{kg}\cdot\text{m}^2$), 1,200 N·m drive 1 s + 1 s freewheel → $\Omega$, yaw, angular momentum, and freewheel energy within $\le 10^{-11}$ (target $10^{-13}$).
  - **Torque-reaction test (`spikes/rotor/RESULTS.md` defect 6):** external `apply_torque` on hub gives exact $-Q/I_{\text{air}}$ yaw; putting air torque in `Drive::Torque` gives 0 yaw (asserted as contrast).
- **Exit gates:**
  - **Determinism & regression:** scenes A, B-pickups, E, G, H hashes unchanged on 1 and 10 threads (because `LinkKind::Rigid` and empty `payloads` are omitted from `write_state`).
  - **Cost:** `set_body_payload` pickup $\le 2.0\,\mu\text{s}$ (path-scoped ABA; spike baseline was 3.0 µs full-tree) and pour $\le 0.5\,\mu\text{s}$ (spike: 0.28 µs).

### Round P1-R3: Soil & Digging Core on `LinkBlock` (Phase 1c Hook Gate)
- **Scope:**
  - Port `kn-constraint/src/soil/` (`model.rs`, `reece.rs`, `frame.rs`, `block.rs`, `tests.rs`) wired into `LinkBlockId::Bucket` and `LinkBlockId::Crawler` inside `solve/link_block.rs`.
  - Port `World::add_bucket`, `set_bucket_cut`, `bucket`, `add_crawler`, `crawler`, `set_crawler_belts`, `guarded` counter (`spikes/soil/RESULTS.md` recipe items 3–4).
  - Port the 20 t excavator + 3 pinned hydraulic cylinders + 100-crate pile rig and S1–S7 tests into `kn-stress`.
- **Entry tests (corrected wording from `spikes/soil/RESULTS.md`):**
  - **Unit:** Rankine passive limit ($\le 10^{-8}$), 10,000 random 2×2 pairs vs long PGS, Painlevé guard, Bekker inverse, shear disk.
  - **S1:** $\alpha = 45^\circ$ dig to 353.8 bar stick relief stall → stall tip within $\pm 5\,\text{mm}$ of 2,400 Hz ref, stick pressure $354 \pm 1\,\text{bar}$, $v_{\text{rms}} \le 0.1\,\text{mm/s}$, 0 reversals, $\lambda_H = 0.000\,\text{N}$ once lip clears face, excavator island `substeps == 1`, `rk4_splits == 0`.
  - **S2 (corrected):** rakes $30^\circ, 45^\circ, 65^\circ$ stall within $\pm 5\,\text{mm}$ in $x$ and $y$, $v_{\text{rms}} \le 0.1\,\text{mm/s}$, 0 reversals, boom/stick wrench balance $\le 1\%$; at $85^\circ$ ($\eta < 0$, floor lifted), stall **along the cut** within $\pm 5\,\text{mm}$ and wrench balance $\le 1\%$ (vertical tested only while floor is in contact or with a load-holding valve).
  - **S3 (corrected):** 5 Wong Table 2.3 soils ($n = 0.13\text{–}1.60$) ramped within $\pm 2\%$ of exact reference ($p/k_0$ while $p_v(p/k_0) \ge p$, else $z_s$); step plastic sinkage $\le z_s (n+1)^{1/n}$; never above surface ($z \ge 0$ on clay); settled peak-to-peak $< 1\,\mu\text{m}$.
  - **S4 (corrected):** 20 t crawler on 20° sandy loam, settled first → undisturbed creep $\le 0.01\,\text{mm/min}$, rut growth $0$; rocked ($\pm 45\,\text{kN}\cdot\text{m}$, $\pm 20\,\text{kN}$) → **shear yields = 0**, envelope creep $\le 0.05\,\text{mm/min}$ with load centred, and decaying rut (each 10 s increment $\le \tfrac{1}{2}$ the previous).
  - **S5 statics (corrected):** force given to world and crawler base stations carry empty & 1,500 kg weight within $\le 0.5\%$ of hand virtual-work statics (and oil gauge within $\le 0.5\%$ once Round 22's `kn-couple` fix is verified).
- **Exit gates:**
  - **Determinism (S6):** 480-step dig and 480-step filling dig beside settling 100-crate pile produce bit-identical full-state hashes (world + network + soil + payloads) on 1 and 10 threads.
  - **Cost (S7):** soil phases $\le 15\,\mu\text{s/step}$ (spike measured $3.52\,\mu\text{s}$ for 18 rows; excavator whole step $\le 50\,\mu\text{s}$ single-thread).

### Round P1-R4: Network Core Additions & `kn-net-pneumatic` Crate
- **Scope:**
  - Add `kn_units::SonicConductance`, `Domain::Pneumatic` (with `flow_tolerance = 1e-12 kg/s`; §4 Conflict 6), and `kn_net_core::stamp::asymmetric_branch` (`spikes/pneumatic/RESULTS.md` recipe items 1–2).
  - Register `kn-net-pneumatic` at `networks` rank 12 in `crates/kn-guard/layers.txt` (re-exported by `kn-net` rank 13; §4 Conflict 4).
  - Port `crates/kn-net-pneumatic` (all 18 public types, cancellation-free `GasVolume`, explicit-inverse `Line`, stamp keys, idempotent commits, `Compressor` rotary port, `HubBrake`) with per-module unit tests, random-state Jacobian property tests, and the 5-axle crane FMVSS 121 / ECE R13 test rig (`spikes/pneumatic/RESULTS.md` recipe item 3). Keep mutant checks as `#[cfg(test)]` fault-injection tests.
- **Entry tests (corrected wording from `spikes/pneumatic/RESULTS.md`):**
  - **Unit:** every element's Jacobian vs central differences; ISO 6358 choked/subsonic hand checks; adiabatic fill ($388.0\,\text{K}$) and isentropic discharge; rest fixed points; `DoubleCheckValve`; `HubBrake` ($17.6\,\text{kN}\cdot\text{m}$ at $10\,\text{kN}$); `Compressor` rotary port drive ($\approx -28\,\text{N}\cdot\text{m}$ at 7 bar).
  - **Crit 1 (FMVSS 121 / ECE R13):** front/rear 100→60 psi $\le 0.45\,\text{s}$ ($\pm 10\,\text{ms}$ vs 24 kHz); front/rear 95→5 psi release $\le 0.55\,\text{s}$ ($\pm 12\,\text{ms}$); ECE R13 75% $\le 0.60\,\text{s}$; settled $p$/force/stroke within $0.2\%$; no-relay ablation $> 0.45\,\text{s}$.
  - **Crit 2 (Trailer wave):** 15 m Bergeron `Line` arrival within $\pm 5\,\text{ms}$ of 47.5 ms PDE ref, 60 psi within $\pm 10\,\text{ms}$ of 151.5 ms, 0 substeps.
  - **Crit 3 (Spring brakes & governor):** TPV closes in 20–45 psi; intact service tanks hold $8.00 \pm 0.05\,\text{bar}$; governor cut-out $8.60 \pm 0.02\,\text{bar}$ (wet manifold $\ge 8.55\,\text{bar}$ during purge), cut-in $7.60 \pm 0.02\,\text{bar}$; 85→100 psi build-up $\le 25\,\text{s}$.
  - **Crit 4 (Smallest volumes):** 0 unconverged, 0 singular, 0 substeps across all crane scenarios and 0.5 mL slam ($\le 11$ iters, zero overshoot); mean active-braking iters $\le 4.5$.
  - **Crit 5 (Mass conservation, corrected):** sealed 1,000-step circuit relative drift $\le 10^{-13}$ (no "shunts disabled" flag needed since shunts are matrix-only; residuals traced to Newton tolerance).
  - **Crit 6 (Exact latency):** cruise skip $\ge 95\%$ (spike: 99.6%), 0 misses (`latency_misses() == 0`), bit-identical state at every step vs latency off; planted stamp-key and `steady` fault tests trigger misses.
- **Exit gates:**
  - **Determinism (Crit 7):** FNV-1a state hash bit-identical on 1, 4, and 10 threads for single crane and 20-crane fleet.
  - **Cost (Crit 8):** single braking crane $\le 45\,\mu\text{s/step}$ (spike: 27–29 µs), cruising latent $\le 2\,\mu\text{s/step}$ (spike: 1.2 µs); 20-crane realistic mix timed on an idle machine in P1-R8 against $\le 62\,\mu\text{s/step}$ ($\le 0.25\,\text{ms/frame}$).
  - `kn-guard` passes; existing `kn-net-*` tests and hashes unchanged.

### Round P1-R5: Tyre Brush & Per-Wheel 5×5 Block on `LinkBlock` (Phase 1d Tyre Core)
- **Scope:**
  - Port `kn-constraint/src/tyre/` (`brush.rs`, `model.rs`, `frame.rs`, `block.rs`) onto `LinkBlockId::Tyre` in `solve/link_block.rs`, with the unified wheel-hinge brake bound (§1.2) and post-projection normal gap in the relaxing sweep (§4 Conflict 2).
  - Port `World::add_tyre` (excluding the wheel–ground rigid contact pair by body kind, never timing), `tyre`, `tyres` (`spikes/tyre/RESULTS.md` recipe items 2–5).
  - Port the single-wheel rig, 20° slope car rig, and 100-pickup fleet bench into `kn-stress`.
- **Entry tests (corrected wording from `spikes/tyre/RESULTS.md`):**
  - **Unit:** isotropic identity vs Pacejka 3.11/3.39 ($< 10^{-9}\,\text{N}$, $< 10^{-11}\,\text{N}\cdot\text{m}$); **TY-01a** anisotropic saturation ($F_y = \mu_y F_z$ to $10^{-9}$); inverse-brush round trip ($10^{-8} F_z$) and Jacobian vs central differences ($10^{-4}$); Rhyne $K_z$ (205/55R16 at 2.2 bar within 1% of 212 kN/m); **TY-02 pure slip** vs Bakker 1987 MF ($\le 8\%$ at $4^\circ$ and $8^\circ$).
  - **L1 (corrected):** 10 m/s and 1 m/s stop distance within $1\%$ of the discrete-step hand value ($v_0^2/(2a) - v_0 h/2$) and within $0.5\%$ of the 1-D series model at the same step; after-stop motion matches the carcass mode's free decay ratio ($\zeta = 0.5$ backward Euler, peak ratio $0.125 \pm 0.01$).
  - **L2 (corrected):** 60 s hold against 20° push matches $F/k_c$ within $0.5\,\text{mm}$; **position rate** $< 10^{-9}\,\text{m/s}$ (not solved velocity $J v$, which reads $\tfrac{1}{2} a h$).
  - **L3:** 20° rocked car, all brakes and rear-brakes-only → creep $\le 0.05\,\text{mm/min}$ after 10 s, drift $\le 1\,\text{mm}$ after initial settle.
  - **L4:** braking to stop on 20° slope → largest tread force step $\le$ brake-locking step at the same step (zero model-switch jump).
  - **L5 (corrected):** hill start on 20° slope with rear drive ramped to **$1.2\times$ hold** → rollback $\le 5\,\text{mm}$ (spike: 1.6 mm), single direction reversal, climbs cleanly.
  - **K5 spin rule:** 100-pickup fleet at 10, 20, 30 m/s takes 1 substep and 1 RK4 step per wheel tree; free-motion speedup $\ge 1.7\times / 3.0\times / 4.5\times$ vs broken-axisymmetry control.
- **Exit gates:**
  - **Determinism:** 100-pickup fleet (400 tyres), 2,400 steps, full-state hash (bodies + 13 tyre numbers/tyre) bit-identical on 1 and 10 threads.
  - **Cost (P1):** tyre work $\le 2.5\,\mu\text{s/tyre/step}$ at 1 substep (spike: $0.90\,\mu\text{s}$); 100-pickup fleet faster than cylinder-contact baseline by $\ge 20\%$.

### Round P1-R6: Air-Brake to Tyre-Block Coupling & Multi-Tool Co-Simulation Gate
- **Scope:**
  - Wire `kn-net-pneumatic` (`BrakeChamber`, `SpringBrakeChamber`, `HubBrake::row_bound`, `Compressor` rotary port) to `World::set_hinge_brake` (consumed by the tyre `LinkBlock` row 4, and by standalone `Owner::JointFriction` on non-tyred drums) in `kn-couple` / `kn-couple-traction` skeleton.
  - Verify zero interference when all `LinkBlock` kinds (`Tyre`, `Bucket`, `Crawler`), `set_body_payload`, pneumatic networks, hydraulic networks, and a sleeping 100-crate pile coexist in one `World`.
- **Entry tests:**
  - **Coupled air-brake stop & slope hold:** heavy vehicle with dual-circuit `FootValve`, `RelayValve`, `QuickReleaseValve`, `BrakeChamber`, and `SpringBrakeChamber` brakes from 10 m/s to dead stop on a 20° slope via pneumatic pressure build-up, holds with creep $\le 0.05\,\text{mm/min}$, then ruptures parking supply line → TPV closes, spring brakes hold with zero slip; engine shaft feels `Compressor` load (~28 N·m loaded / 3 N·m unloaded).
  - **No double-braking check:** tyre wheel hinge with `set_hinge_brake` has zero duplicate `Owner::JointFriction` rows; standalone hinged drum without a tyre still locks under `set_hinge_brake`.
  - **Co-simulation smoke test:** 1 world containing 4 pickups (16 tyres) + 1 digging excavator (bucket + crawler + 3 hydraulic circuits + payload pickup) + 1 air-braked truck + 100 sleeping crates, stepped 480 steps at 240 Hz.
- **Exit gates:**
  - **Determinism:** co-simulation world full-state hash (world + fluid + pneumatic + tyre + soil + payload) bit-identical on 1 and 10 threads.
  - **Cost & isolation:** per-island substeps stay at 1 for every island; sleeping crate pile remains asleep (`lone.resident == true`) throughout payload changes and brake modulation.

### Round P1-R7: Rotor Kernel Crate (`kn-aero-rotor`) & Coupled Airframe Integration (Phase 1f.3 Core)
- **Scope:**
  - Create `crates/kn-aero-rotor` (group `airwater`, rank 11, depending only on `kn-units` and `kn-math`, matching `consistency.md` §1.5), porting Spike R's kernel and **splitting `state.rs` (569 lines) by hub kind** (`teetering.rs`, `articulated.rs`, `rigid.rs`) so every library file stays under the 400-line target (`spikes/rotor/RESULTS.md` §"Not done here").
  - Include all four validated corrections (`V·L(χ)⁻¹` with antisymmetric `L`, `1/sinc(Δψ/2)` 1/rev forcing gain, lead-positive flap–lag Coriolis `+2Ωββ̇` / `-2Ωβζ̇`, coning-only shaft Coriolis) plus μ fade (0.8–1.2), flap/droop/teeter stops, and Prandtl Hermite LUT (`spikes/rotor/RESULTS.md` recipe item 3).
  - Wire read-only parallel rotor planning (folded into the world's coarse per-tree parallel loop rather than a separate fine-grained Rayon dispatch; `spikes/rotor/RESULTS.md` §Cost) and fixed-order wrench application (`apply_force_at` + `apply_torque`, `Drive::Torque` for engine/governor only).
  - Port helicopter, 2-blade propeller aircraft, marine screw boat, mixed-world R1 scene, and 50-helicopter AW3 fleet bench into `kn-stress`.
- **Entry tests (corrected wording from `spikes/rotor/RESULTS.md`):**
  - **Unit:** `a_blade_flapping_down_lags` (vacuum angular-momentum conservation), prototype-mode parity check (`Coupling::Prototype`), Prandtl LUT accuracy $\le 10^{-6}$.
  - **R1 (restated):** Scene A + helicopter + 2-blade prop + boat screw, 1,200 steps → every rotor tree's `split_rate < 0.25 rad/substep`, every rotor island takes 1 substep and `rk_steps == 1`, `rotor_hubs_not_exempt() == 0`; rotorcraft-alone world takes 1 substep on all 1,200 steps.
  - **R3 (corrected):** 240 Hz teetering rotor vs 24 kHz multibody teeter bar → roll rate within $\le 0.1\%$, **fitted** disc tilt over the last revolution within $\le 0.1\%$ (replacing instantaneous $\beta_{1c}$ affected by Hooke's-joint ripple).
  - **R4:** 267 rad/s 2-blade propeller pull-up angular impulse within $\le 0.1\%$ of 24 kHz true asymmetric body, 1 substep, 1 RK4 step.
  - **R5 (corrected):** main teetering & 4-blade articulated (flap + lag) at 240 Hz vs 24 kHz (100 sub-intervals) → thrust/torque $\le 0.5\%$, flap/lag phase $\le 0.5^\circ$; collective $\tau$ within $\le 3\%$ of the **model's own linearised $dC_T/d\lambda_0$** (cutout + Mach-corrected slope).
  - **R6 (corrected):** tail rotor & 2-blade oblique prop at 267 rad/s → thrust/torque $\le 1.0\%$, flap phase $\le 2.0^\circ$; 114-cell sweep ($\Omega \in [0, 300]$, $\chi \in [0, 90^\circ]$, hubs with flap/droop stops and μ fade) finite throughout.
  - **R7:** Caradonna & Tung 1,250 rpm $C_T$ within $\pm 10\%$ at $8^\circ, 12^\circ$ with $0.77 a_0$; AERO-04 hover power in $[66, 78]\,\text{kW}$, FM in $[0.58, 0.68]$.
- **Exit gates:**
  - **Determinism (R8):** mixed world (1,200 steps) and 50-helicopter fleet hashes bit-identical on 1 and 10 threads; non-rotor scene hashes unchanged.
  - **Cost (R8):** main + tail kernel pair $\le 5.0\,\mu\text{s/step}$ (spike: $2.57\,\mu\text{s}$); 50-helicopter AW3 rotor work $\le 0.35\,\text{ms/frame}$ wall (verified on idle Mac + load harness in P1-R8).

### Round P1-R8: Design-Doc Sync & Idle-Mac / Load-Harness Fleet Gate
- **Scope:**
  - Apply every Section 3 design-document correction across `docs/design/` and `docs/decisions.md` in one auditable documentation commit.
  - Run all four fleet benchmarks on an **idle M4 Mac** (load $< 0.5$, no concurrent agents) AND under `consistency.md` §3.1's **background-load harness** (4.0 P-units):
    1. 100 pickups on road tyres (400 tyres, 1 vs 4/10 threads);
    2. 20-crane pneumatic fleet (realistic 4/4/12 mix, all braking, all cruising, 4 & 8 threads);
    3. 20 t excavator digging + crawler soil bench (1 vs 4 excavators);
    4. 50-helicopter AW3 rotor fleet (kernels folded into per-tree pass vs standalone).
  - Record measured idle-bench and load-harness numbers in `docs/decisions.md`, closing the open wall-time questions from Spikes P, T, S, and R.
- **Exit gates:**
  - Every fleet meets its `consistency.md` §3.1 / spike budget (or triggers the explicit §5 mitigation lever—e.g. pneumatic hose-conductance simplification or LOD1—before Phase 1c–1f builds further).
  - `just ci` passes under 2 minutes; `kn-guard` reports zero layer violations.

### Handoff to Remaining Phase 1 Roadmap Steps
Once P1-R1..P1-R8 land, the remaining Phase 1 steps from `docs/roadmap/phase-1.md` build directly on proven core seams without re-opening the solver:
- **1c (`1.07–1.10`):** `kn-terrain-soil`, `kn-terrain-world`, `kn-terrain-contact`, `kn-terrain-tool`, `kn-couple-terrain`, `--lab terrain`, T1–T6 (replacing Spike S's analytic bank/plane with real 0.125 m heightfield queries/commits).
- **1d (`1.11–1.14`):** full `kn-tyre` (multi-sample enveloping, soft ground, thermal/gas/wear, rolling resistance, $M_z$, camber), `kn-track` (driven tracks, link chains vs LOD belt), `kn-rail` (after C3 single-island measurement), `kn-couple-traction`, `--lab traction`, C1–C4.
- **1e (`1.15–1.19`):** `kn-storage`, `kn-electric-machine`, `kn-drivetrain` (using `ExternalRow` clutch/lash/damper extensions + 6-DOF bushing), `kn-engine`, `kn-couple-machines`, `--lab machines`, M1–M5.
- **1f (`1.20–1.24`):** `kn-atmo`, `kn-water-surface` (including `runoff/`), `kn-aero-surface`, `kn-aero-duct`, full `kn-aero-rotor` (wake, IGE, VRS, autorotation, blade strike), `kn-hydro`, `kn-flood`, `kn-couple-air-water`, AW1–AW6.

---

## 3. Design-Document Corrections (Per Document and Section)

Listed in direct-application form for Round P1-R8. Items already applied on `main` are noted as **[verify]** so the round checks rather than duplicates them.

### `docs/design/tyres.md`
- **§2.1 (Cost table):** Replace pre-validation estimate `1.7–3.3 µs` with measured core cost **0.90 µs/tyre/step** at 1 substep on flat road (prepare 0.18, rows 0.06, $\Omega$ 0.20, two 5×5 block solves 0.46, carcass update 0.005 µs; soft ground and 9-sample enveloping still additive; `spikes/tyre/RESULTS.md` §Cost).
- **§2.3 (Combined slip & sliding force):** **[verify]** Pre-validation pass applied per-axis $\mu$ along $\hat{\psi}$ and telemetry-only `v_low`; add explicit note that Savkoor $\mu_\infty/\mu_0$ must be calibrated to $0.65\text{–}0.75$ dry and that `m = 2` pressure profile is needed if high-load pneumatic trail ($a/3$: 30 mm vs MF 40 mm at 6 kN) matters (`prevalidate-tyres-tracks.md` §2.1, §6.4 #1/#5/#10).
- **§2.4 (Transient slip & series row):** Replace "secant `C_sec(κ_t)` at `κ_t = u/σ`" with **Newton slope of the closed-form inverse brush** $S = \partial B^{-1}/\partial G$ at the last solved force $G_0$ ($\psi = 1 - \sqrt[3]{1 - |\phi|}$), because the secant's fixed point disagrees with the brush curve and diverges for $\psi \gtrsim 0.38$; specify the zero-order-hold effective step $h_e = h(e^x - 1)/x$ ($x = h V k S$) in the carcass denominator $D = 1/(h_e k + c)$ (`spikes/tyre/RESULTS.md` §What was built, §Changes to the design documents). Add transport-gate initialization rule: a tyre added to an already-rolling wheel starts with its gate open (`spikes/tyre/RESULTS.md` defect 3).
- **§7 (Validation cases — L1, L2, L5, TY-02):**
  - **L1:** Compare stop distance against the discrete-step rigid value ($v_0^2/(2a) - v_0 h/2$) and against the 1-D series model at the same step (semi-implicit 240 Hz stops $v_0 h/2 = 2.08\,\text{mm}$ short of continuous at 1 m/s). Replace "no velocity sign flip above `1e-5` m/s after the stop" with **"after-stop motion matches the carcass mode's free decay"** (carcass 6.1 mm wind-up rings down at $\zeta = 0.5$, peak ratio 0.125; `spikes/tyre/RESULTS.md` criteria #1–2).
  - **L2:** Replace `|v| < 1e-9 m/s` with **position rate $< 10^{-9}\,\text{m/s}$** (held bodies report $J v = \tfrac{1}{2} a h$; `spikes/tyre/RESULTS.md` criterion #3).
  - **L5:** State drive level explicitly: **$1.2\times$ hold torque** on the rear axle ($1.3\times$ on one axle at $\mu = 0.9$ exceeds peak grip and spins physically; `spikes/tyre/RESULTS.md` criterion #4).
  - **TY-02:** Note that combined-slip validation requires a measured flat-track dataset (none currently in repo; Nicolas–Comstock is not an oracle and differs up to 33% under braking; pure slip against Bakker 1987 passes within 7.7%; `spikes/tyre/RESULTS.md` §Tests).

### `docs/design/tyres-tracks-rail.md`
- **§4.2 (Coupling interface):** Replace `C_sec` formula with inverse-brush Newton slope $S$ and $h_e = h(e^x-1)/x$; replace standalone `ExternalRow` / `BodyDamping` wording with the shared `LinkBlock` row kind (§1.1) and unified wheel-hinge brake bound (§1.2) (`spikes/tyre/RESULTS.md`, `spikes/soil/RESULTS.md` recipe item 2).
- **§6.2 (C1 fleet budget):** Update C1 road-tyre wall estimate: 400 road tyres at full detail, 1 substep = $0.36\,\text{ms/step}$ work = $1.44\,\text{P-ms/frame}$ = **$0.36\,\text{ms}$ wall on 4.0 P-units** ($0.28\,\text{ms}$ on 5.1 idle P-cores), **inside the 0.40/0.60 ms budget without LOD** for flat road tyres (re-evaluate once soft ground and 9-sample enveloping land; `spikes/tyre/RESULTS.md` §Cost & §Changes). Keep C3 single-island warning (`prevalidate-tyres-tracks.md` §6.4 #14).

### `docs/design/tracks.md`
- **§4.1–§4.2 & §7 (Soil rows & lean crawler cost):** Record measured Spike S cost for 16 crawler rows + 2 bucket rows: **3.52 µs/step** (scaling to ~5 µs for 26 lean rows vs pre-validation's 8.3 µs row estimate; `spikes/soil/RESULTS.md` §Cost). State that crawler normals use backward-Euler return mapping at the post-projection sinkage $z_1$ and lumped shear anchors advance only at yield with belt-travel-gated slip-sinkage (`spikes/soil/RESULTS.md` recipe item 4).
- **§8 (TR-06):** Add settling before measurement (loaded stations yield for ~8 s from surface), specify load eccentricity for the rocked case, and state the criteria: shear yields = 0, creep $\le 0.05\,\text{mm/min}$ centred, decaying rut increment ($\le \tfrac{1}{2}$ per 10 s; `spikes/soil/RESULTS.md` §Changes).

### `docs/design/rail.md`
- **§2.2 & low-speed section:** **[verify]** Ensure `prevalidate-tyres-tracks.md` §6.4 #22–24 are applied: wheelset cost 2.4–2.8 µs/step with rows, replace 0.20 m/s stiction hand-off with pure-damper series creep row on `LinkBlock` ($\gamma \propto V \to 0$ at rest), and require measuring C3's 42-vehicle single island on the $\Omega$ core before building `kn-rail`.

### `docs/design/terrain.md`
- **§6.2.1–§6.2.2 (Tool & ground rows):** Specify that bucket cutting and crawler ground contacts live on the shared `LinkBlock` row kind (§1.1), with the bucket's non-associated $(H, V = \eta H)$ cut and trench floor solved jointly in a 6-state 2×2 active set on $\Omega_{\text{lip}}$ with Painlevé floor $a_{00} \ge \gamma_0 + 0.25 k_{hh}$ (never 1-sweep uncoupled PGS and never symmetric $LDL^\top$; `soil-derisk.md` §2.1, `spikes/soil/RESULTS.md` recipe items 2–3). Document the two compliant-row rules (coordinate-rate damper $(u_1 - u_0)/h$; post-projection relaxing sweep with return mapping).
- **§6.3 (`set_body_payload`):** Document measured cost ($3.0\,\mu\text{s}$ full-tree / $\le 2\,\mu\text{s}$ path-scoped pickup; $0.28\,\mu\text{s}$ pour; `spikes/soil/RESULTS.md` §Changes), `BTreeMap` storage, `reapply_payloads` after merges, and the $\Delta m > 0.5 m_{\text{link}}$ loop-share recompute threshold (`spikes/soil/RESULTS.md` defect 6).
- **§8 (Validation cases):** Add the digging-bar edge-collapse acceptance test (loaded truck near a fresh cut face failing via Bishop/Culmann slope check; `digging-bar-2026-12.md`) and verify the corrected S1–S5 criteria (`spikes/soil/RESULTS.md` §Changes) are reflected in §8.

### `docs/design/air-water-aero.md`
- **§4.2–§4.4 (Rotors, flapping, inflow):**
  - **[verify]** §4.3 antisymmetric $\mathbf{L}(\chi)$ and $\mathbf{V}\mathbf{L}(\chi)^{-1}$ landed in `0724da8`.
  - Replace §4.4's trapezoidal/midpoint flapping integration and "multiblade form for tail rotors" with the unified swept-azimuth $N_q = \max(1, \lceil |\Omega| h / 0.30 \rceil)$ exact exponential propagator + $1/\operatorname{sinc}(\Delta\psi/2)$ 1/rev forcing gain + 2nd-order Crank–Nicolson Pitt–Peters (`rotor-derisk.md` §1.3–1.4; `spikes/rotor/RESULTS.md` defect 1).
  - Correct flap–lag Coriolis signs for lead-positive lag: lag $+2\Omega\beta\dot{\beta}$, flap $-2\Omega\beta\dot{\zeta}$; state that shaft Coriolis is coning-only ($N_b 2 I_\beta \Omega \beta_0 \dot{\beta}_0$, zero for teetering; `spikes/rotor/RESULTS.md` defects 2–3).
  - Require flap/droop/teeter stops on every hub and Pitt–Peters inflow forcing fade over $\mu \in [0.8, 1.2]$ (`spikes/rotor/RESULTS.md` defects 4–5).
  - Document `LinkKind::RotorHub` decoupled blade spin inertia and 2-blade rigid propeller $\operatorname{sinc}(\Delta\psi)$ 2/rev residual (`rotor-derisk.md` §1.2).
- **§6.1 (Coupling mechanism):** Remove "Rotor mast torque, propeller torque ... couple via `Drive::Torque`". State that **aerodynamic rotor/propeller torque $Q$ and coning Coriolis apply to the hub via `World::apply_torque`** (external), while `Drive::Torque` carries only internal engine/governor/brake torque (`spikes/rotor/RESULTS.md` defect 6).
- **§6.2 (Performance budget):** Record measured `kn-aero-rotor` cost: **2.57 µs/step** per main+tail pair with Prandtl Hermite LUT ($0.62\,\mu\text{s}$ main $N_q=1$, $1.95\,\mu\text{s}$ tail $N_q=4$); AW3 50 helicopters = $0.51\,\text{ms/frame}$ 1-thread, $0.13\,\text{ms}$ on 4.0 P-units ($0.10\,\text{ms}$ on 5.1 idle), provided kernels plan inside the world's per-tree parallel loop (`spikes/rotor/RESULTS.md` §Cost).
- **§7.1 (AERO-06, AERO-11, AERO-12):**
  - **AERO-06 (R5):** Reference $\tau_\lambda$ against the model's own linearised $dC_T/d\lambda_0$ (with root cutout and Mach-corrected slope; `spikes/rotor/RESULTS.md` §R5).
  - **AERO-11 (R6):** State hub stops and $\mu \le 1$ inflow fade; tolerance $\le 1\%$ thrust/torque, $\le 2^\circ$ phase vs 24 kHz blade-by-blade reference.
  - **AERO-12 (R1):** Restate with per-island substeps: every rotor tree's `split_rate < 0.25 rad/substep`, every rotor island takes 1 substep and 1 RK4 step, `rotor_hubs_not_exempt() == 0`, and rotorcraft-alone world takes 1 substep on every step (`spikes/rotor/RESULTS.md` §R1). Also note `MAX_TURN` is $0.25\,\text{rad}$ for world substeps and $0.05\,\text{rad}$ for RK4 microsteps.

### `docs/design/machines.md` & `docs/design/machines-drivetrain.md`
- **`machines.md` §2.2, §5.2, §6.1:** Add `kn-net-pneumatic` (rank 12, `group networks`) alongside `kn-net-fluid`; document `Compressor` rotary port in `kn-couple-machines` and `HubBrake::row_bound` → wheel hinge brake bound in `kn-couple-traction` (anti-compounding; `spikes/pneumatic/RESULTS.md`). Record single-crane pneumatic cost ($28\,\mu\text{s/step}$ braking, $1.2\,\mu\text{s/step}$ latent) and note 20-crane fleet re-timing on an idle Mac.
- **`machines-drivetrain.md` §4.3:** Change `kn-net-fluid` pneumatic circuit references for heavy-truck splitter/range cylinders to `kn-net-pneumatic`.

### `docs/design/consistency.md`
- **§1.1 (Names) & §1.5 (Crate table):** Reinstate **`kn-net-pneumatic`** (`networks`, rank 12, depends on `kn-net-core`, `kn-net-heat`; re-exported by `kn-net` rank 13), replacing the row that collapsed pneumatics into `kn-net-fluid` (`prevalidate-pneumatics.md` §Verdict; `spikes/pneumatic/RESULTS.md`). Add `kn-net-pneumatic` to `kn-couple-traction` and `kn-couple-machines` dependency lists.
- **§2 (Seams and hooks):**
  - Replace the traction/terrain entries under `ExternalRow` with the unified **`LinkBlock`** row kind (`Tyre`, `Bucket`, `Crawler`, future `RailWheel`), leaving `ExternalRow` extensions scoped specifically to Phase 1e/1g joint/crush rows (iterate-dependent clutch bound, lash deadband with side bit, zero-stiffness damper row, `Crush`).
  - Add **`LinkKind::RotorHub`** + **`World::apply_torque`** to the seams table (`kn-articulation` / `kn-physics` → `kn-couple-air-water`).
  - Update `set_body_payload` row with Spike S's proven in-place `reframe` + `take_momenta_lean` contract and `reapply_payloads` after merges.
  - Add **`Domain::Pneumatic`** + **`stamp::asymmetric_branch`** + **`SonicConductance`** under `kn-net-core`/`kn-units`.
- **§3.1 (Shared frame budgets):** Correct the "Tyres, tracks and rail" note: 400 road tyres at full detail (1 substep) cost $1.44\,\text{P-ms/frame}$ ($0.36\,\text{ms}$ on 4.0 P-units), which fits inside the 0.60 ms row **without LOD on flat roads**; LOD remains necessary for soft ground, 9-sample patch queries, and multi-crawler fleets (`spikes/tyre/RESULTS.md` §Cost & §Changes).

### `docs/decisions.md`
Add consolidated decision entries for:
1. Compliant-row rules (coordinate-rate damper $(u_1 - u_0)/h$, post-projection relaxing sweep with return mapping, last-solved coefficients; `spikes/soil/RESULTS.md`).
2. `Kind::Bounded` joint-friction position projection (`6827c0c`, `spikes/tyre/RESULTS.md`).
3. `kn-couple` drive-damping / commit-rate gauge alignment (`spikes/soil/RESULTS.md` recipe item 7).
4. `set_mass` vs `set_body_payload` (never use `set_mass` for payloads; `spikes/soil/RESULTS.md` S5 control).
5. Per-island substepping & per-island `h` in `read_loads` / warm-start rescaling (`spikes/rotor/RESULTS.md` R1).
6. `kn-net-pneumatic` as a dedicated `networks` rank-12 crate and `Domain::Pneumatic` `flow_tolerance = 1e-12 kg/s` (`spikes/pneumatic/RESULTS.md`).
7. External fluid/air torques use `World::apply_torque`, never `Drive::Torque` (`spikes/rotor/RESULTS.md` defect 6).

### Research Report Errata (To Annotate in Place if Referenced Later)
- `prevalidate-tyres-tracks.md` §1, §2.2, §4.1, §5.2, §6.3: update tyre cost (0.90 µs), inverse-brush Newton slope + $h_e$, L1/L2/L5 wording, and note that `tyre_slip.out` part C actually had −12.5% at 1 m/s and 5–6 post-stop flips (`spikes/tyre/RESULTS.md`).
- `soil-derisk.md` §2.1, §3.1, §4.3: update S2 ($85^\circ$), S3 (clayey exact $p/k_0$), S4 (settle + shear yields = 0 + decaying rut), S5 (force given & base weight; 3.0 µs full-tree pickup), and measured soil-block cost (3.52 µs for 18 rows; `spikes/soil/RESULTS.md`).
- `rotor-derisk.md` §1.3, §1.4, §2.3, §4.4, §4.5: external air torque (not `Drive::Torque`), $\mathbf{V}\mathbf{L}^{-1}$, $1/\operatorname{sinc}(\Delta\psi/2)$, lead-positive Coriolis signs, coning-only shaft Coriolis, $0.25$ vs $0.05\,\text{rad}$ bounds, and R1/R3/R5/R6 restatements (`spikes/rotor/RESULTS.md`).
- `prevalidate-pneumatics.md` §1.1, §7.2: drop "with shunts disabled" from 5b (shunts are matrix-only) and record `flow_tolerance = 1e-12 kg/s` (`spikes/pneumatic/RESULTS.md`).

---

## 4. Conflicts and Open Questions Between the Spikes

| # | Conflict / Open Question | Spike Positions | Recommended Resolution |
| --- | --- | --- | --- |
| **1** | **Link-block matrix storage & solver dispatch** (`spikes/tyre` vs `spikes/soil`) | **Tyre** stores a dense 5×5 `w: [[f64; 5]; 5]` per row (including a `Side::Dof` 5th row via `t.respond`) and runs an exact 5×5 active set with an ellipse bound (`solve/tyre.rs`). **Soil** stores `resp: Sv = Ω j` per `Side::Body` row, computes dot products on the fly with a separate measuring direction `m0` for the non-associated bucket cut, and runs a 2×2 active set or 8-pass local PGS (`solve/soil.rs`). | **Unify under `Kind::LinkBlock { block, axis, resp: Sv }`.** Every `Side::Body` row stores `resp = Ω j_push` (48 B, uniform across tools). Tools with a `Side::Dof` row (tyre brake, future track sprocket) store the single joint-impulse response `(dv, dqd)` inside their tool `Frame`, assembling the small 5×5 $W$ on the stack inside `solve_tyre`. Non-associated measuring directions (`m0`) stay in `BucketFrame`. Dispatch per `LinkBlockId` in `solve/link_block.rs`. |
| **2** | **Relaxing sweep & compliant-row damping** (`spikes/tyre` vs `spikes/soil`) | **Tyre** runs the exact same `solve_tyre` in both biased and relaxing sweeps, uses `add_drift`, and uses Catto-style $J v$ normal damping (`tyre/frame.rs`, `solve/tyre.rs`). **Soil** skips `add_drift`, damps strictly on $(u_1 - u_0)/h$, and in the relaxing sweep evaluates springs at the **post-projection** pose (`relax_bucket`, `relax_crawler`) with return mapping (`solve/soil.rs`). | **Adopt soil's rules for all position-anchored springs, keep block solve for velocity-transport tread+brake.** Specifically: (a) skip `add_drift` for all `LinkBlock` rows (each frame adds its own drift); (b) damp the tyre normal on $(\delta_1 - \delta_0)/h$ and read its post-projection gap in the relaxing sweep; (c) keep the 5×5 active-set solve in both sweeps for the tyre's velocity-transport tangents + brake (since $u$ is internal carcass strain coupled to wheel spin), verifying L1–L5 and S1–S4 together in P1-R5/R6. |
| **3** | **Warm-start impulse rescaling under per-island substeps** (`spikes/tyre`, `spikes/soil`, `spikes/rotor` + Round 22) | **Tyre** and **Soil** store `lambda_step` per tool and rescale inside `build_rows`; the core's `World::rescale_impulses(h)` uses one global `self.impulse_step`. Under Round 22's per-island substeps, different islands have different $h_I$. Also `Owner::JointFriction` currently does not store `lambda` in `store_impulses`, whereas tyre's brake row does. | **Scope `lambda_step` per island (and keep per-tool `lambda_step` on `LinkBlock` states).** Rescale contacts, joints, and couplings using their island's $h_I / h_{I,\text{prev}}$, and store `lambda` for standalone `Owner::JointFriction` on the joint (`j.lambda[5]`). `World::read_loads` divides each tree's impulses by that tree's island's last $h_I$. |
| **4** | **Pneumatics crate placement** (`consistency.md` §1.1 vs `spikes/pneumatic`) | **`consistency.md` §1.1** eliminated `kn-net-pneumatic` ("never existed") and put pneumatics inside `kn-net-fluid`. **Spike P** & `prevalidate-pneumatics.md` built `kn-net-pneumatic` as a separate sibling crate (zero element reuse: mass flow vs volumetric flow; clean incremental builds). | **Adopt `kn-net-pneumatic` as a dedicated `networks` rank-12 crate** (sibling to `kn-net-fluid`, re-exported by `kn-net` rank 13). Update `consistency.md` §1.1/§1.5 and `crates/kn-guard/layers.txt` in P1-R4/P1-R8. |
| **5** | **Wheel brake row ownership & coupler crate** (`spikes/pneumatic` vs `spikes/tyre` vs `tyres-tracks-rail.md`) | **Spike P** routes `HubBrake::row_bound` to "the wheel hinge's friction row" via `kn-couple-machines`. **Spike T** proves the wheel brake must live inside the tyre's 5×5 wheel block (or 33:1 inertia ratio breaks convergence). `tyres-tracks-rail.md` owns wheel brakes in `kn-couple-traction`. | **One brake bound per 1-DOF joint (`World::set_hinge_brake`), consumed once.** If the joint's child body owns a `LinkBlockId::Tyre`, row 4 of the tyre block consumes the bound and `joint_rows` suppresses standalone `Owner::JointFriction` for that DOF; otherwise standalone `Owner::JointFriction` (with Round 22 projection) applies it. `kn-couple-traction` wires wheel `BrakeChamber`/`SpringBrakeChamber` → `HubBrake` → `set_hinge_brake` (plus brake heat); `kn-couple-machines` wires the engine-driven `Compressor` and gearbox air cylinders. |
| **6** | **`Domain::Pneumatic` flow tolerance & criterion 5b** (`prevalidate-pneumatics.md` vs `spikes/pneumatic`) | `prevalidate-pneumatics.md` sets `flow_tolerance = 1e-10 kg/s` and requires 5b ($\le 10^{-13}$ drift "with shunts disabled"). **Spike P** proved shunts are already matrix-only (`2.77e-13` drift is purely Newton's `1e-10` tolerance); `1e-12 kg/s` passes 5b (`9.99e-15`) for +11% average iterations (+2% during apply). | **Set `Domain::Pneumatic::flow_tolerance = 1e-12 kg/s`** and drop the incorrect "with shunts disabled" wording from 5b. Active-braking overhead is only +2%, exact latency and determinism are unaffected, and mass conservation holds to $10^{-14}$ without relaxing the gate. |
| **7** | **`kn-couple` gauge bias & load readout consistency** (`spikes/soil` vs core) | **Spike S** found `kn-couple` applies `effort - damping * qd_solved` (where `qd_solved = ½ a h` at rest) while committing the network from `(q1 - q0)/dt = 0`, biasing the boom oil gauge by +0.97% to +2.06% (+3.6 kN at 207 bar). | **Verify Round 22's `kn-couple` fix in P1-R1** so drive damping and network commit share the same kinematic rate (position rate $(q_1 - q_0)/h$ or consistent effective rate), restoring $\le 0.5\%$ agreement between hydraulic gauge pressure and hand virtual-work statics in S5. |
| **8** | **Rotor aerodynamic torque: external vs `Drive::Torque`** (`rotor-derisk.md` / `air-water-aero.md` vs `spikes/rotor`) | `rotor-derisk.md` §1.4 & `air-water-aero.md` §6.1 put $-Q$ and $-\partial Q/\partial \Omega$ in `Drive::Torque`. **Spike R** proved this cancels fuselage yaw torque reaction (0.000000 rad/s vs $-2.3077\,\text{rad/s}$ exact). | **Enforce external `World::apply_torque` for all fluid/air rotor and propeller torques** (and coning Coriolis); reserve `Drive::Torque` strictly for internal engine/governor/transmission torques. Update `air-water-aero.md` §6.1 and `rotor-derisk.md` §1.4/§4.4. |
| **9** | **`apply_torque` & `set_body_payload` vs `lone.resident` & `RotorHub` preservation** (`spikes/rotor` vs `spikes/soil`) | **Spike R**'s `World::apply_torque` unconditionally sets `self.lone.resident = false` (which would force lone-solver repacking every step if a helicopter hovers near a 10,000-crate pile). Also **Spike R** notes composite rebuilds reset `LinkKind::RotorHub` to `Rigid`, while **Spike S**'s `reframe` turns a single-body link into a 1-rider composite. | **Guard `lone.resident` in `apply_torque`** (only clear if the target body is currently packed in `self.lone`, never for general-tree links). Preserve `l.kind` in `reframe`, and disallow welding riders onto a `RotorHub` leaf (caught by `rotor_hubs_not_exempt() > 0`). |
| **10** | **`set_body_payload` pickup cost (3.0 µs vs 2.0 µs S5 gate)** (`spikes/soil` vs `soil-derisk.md`) | **Spike S** measured 3.0 µs warm (6–8 µs cold) per pickup because `take_momenta_lean` ran ABA across all 13 tree links, vs `soil-derisk.md`'s $\le 2.0\,\mu\text{s}$ gate (pour is 0.28 µs; amortized dig cost is 0.28 µs/step). | **Upgrade `take_momenta_lean` in P1-R2 to update articulated inertias only along the modified link's ancestor path** (4 links on an excavator, ~1.0 µs expected), and in Phase 1c (`kn-couple-terrain`) commit bucket mass updates on the 60 Hz terrain parcel tick (~0.25 µs/step amortized). |
| **11** | **Non-regression state hashing vs full-state serialization** (`spikes/rotor` vs `spikes/tyre` & `spikes/soil`) | **Spike R** omitted `LinkKind::Rigid` and `rk_steps` from `write_state` to keep pristine hashes on scenes A–H. **Spikes T & S** appended tyre/soil/payload blocks unconditionally. | **Omit empty/default domain state and diagnostic counters from `write_state`** (`LinkKind::Rigid`, empty `tyres`/`soil`/`payloads`, `rk_steps`, `guarded`), while hashing every active tool's complete carried state (all 13 tyre numbers, soil anchors/sinkages, payloads, rotor flap/lag/inflow states). |

---

## 5. What Is Still Unproven (Mapped to Future Rounds or Spikes)

Every unproven item from the prompt and the four spikes' "Not done here" lists, with the exact future round or spike that closes it.

| Unproven Item | Why Unproven / Specific Gaps | Covered By |
| --- | --- | --- |
| **Soft-ground tyres** | Spike T tested flat rigid ground only. Still unproven: Wong rigid/elastic switch, sunk-contour sample layout (entry arc $r_0 \theta_1$ instead of $\pm a$), Bekker $z(p)$ per-material lookup table, capped Bekker tangent at first touch ($n < 1$), Hegedus bulldozing, multi-pass rut hardening, and selecting + validating a cited slip-sinkage formula (Lyasko 2010 vs Ding et al. 2011; `prevalidate-tyres-tracks.md` §2.5). | **Phase 1d step `1.11` (`kn-tyre` soft ground) + `1.14` (TY-06, VH-04, T2 re-run)**, after `1.07–1.10` (`kn-terrain`). Recommend a short **pre-`1.11` slip-sinkage formula check** against Wong/Holm data before coding. |
| **Driven tracks with slip-sinkage & link-chain cost** | Spike S had belts stationary in all runs (slip-sinkage only unit-tested) and used 16 rows (6 stations + 2 shear per track). Still unproven: sprocket + idler bodies, belt speed coupling into the longitudinal shear row, 26-row lean track (10 stations + 3 lumped tangential rows including yaw), lateral bulldozing, and **full-detail link chains on real rollers** (TR-07 tier agreement and TR-08 measured cost in C2; `tracks.md` §8, `spikes/soil/RESULTS.md`). | **Pre-`1.12` narrow spike for TR-08 (link-chain cost on $\Omega$ core)**, followed by **Phase 1d `1.12` (`kn-track`) & `1.14` (TR-01..TR-08, C2)**. |
| **Multi-sample patch, kerbs, decks & camber** | Spike T used a single-point flat plane. Still unproven: 9–16 sample patch query cost on real terrain, Schmeitz tandem-cam enveloping, road-edge geometry for kerbs (`0.125 m` cells turn a 10 cm kerb into a 38° ramp; TY-07), `DeckSurface` adapter (9–16 parry queries = est. 3–15 µs/tyre), toroidal cross-section camber geometry (`M_x`, contact shift, shoulder load; TY-C1), and torus collider for non-ground contacts (`prevalidate-tyres-tracks.md` §2.4, §4.2). | **Phase 1c `1.09` (`kn-terrain-contact`)** for `PatchQuery` + **Phase 1d `1.11` & `1.14`** for enveloping, TY-07, TY-C1, torus collider, and `DeckSurface` budgeting. |
| **Rolling resistance, aligning moment & tyre completeness** | Spike T omitted: SAE J2452 rolling resistance `f_rr`, `M_z` (pneumatic trail + carcass scrub moment; high-load trail shortfall at 6 kN), effective rolling radius coupling $(r_{\text{load}} - r_e)\omega$ in the slip Jacobian, rim-bottoming row, Savkoor locked-to-peak recalibration (0.65–0.75 dry for VH-03), **measured combined-slip dataset for TY-02**, L6 parking steer, TY-R1 relaxation on the core, turn-row $a^2/3$ stiffness verification, thermal/gas/wear/puncture (60 Hz), and tyre sleep + drive-awake (`spikes/tyre/RESULTS.md` §Not done here). | **Phase 1d `1.11` (`kn-tyre`) & `1.14` (`kn-couple-traction`)** for all physics items; acquire a verified public flat-track combined-slip dataset before `1.11` closes TY-02; drive-awake sleep lands in **Phase 1c/1d core hook**. |
| **Hose-conductance cost lever & unbuilt pneumatic elements** | Spike P's 14 short Darcy–Weisbach hoses consumed **49%** of a crane's element pass (230 ns/hose for Re Newton + `log10`). Unproven: ISO 6358-3 series conductance substitution (~40% savings, needs FMVSS 121 re-validation) or Swamee–Jain + 1 fixed-point pass. Also unbuilt: moisture condensation state (`prevalidate-pneumatics.md` §1.6), `PneumaticCylinder`, `PneumaticMotor`, `PneumaticDirectionalValve`, `GladHand`, governor air pilot line, and 60 Hz pneumatic LOD1 (`spikes/pneumatic/RESULTS.md` §Departures & recipe item 5). | **Round P1-R8** (decides if hose lever is needed after idle-Mac timing) + **Phase 1e `1.17–1.19` (`kn-couple-machines`)** for cylinders/valves/motors/glad-hands/moisture + **Phase 1j `1.39`** for 60 Hz pneumatic LOD1. |
| **Fleet timings on an idle Mac & under load harness** | All four spikes ran under concurrent-agent load (5–10): Spike P's 20-crane realistic mix missed 62 µs (81.5 µs on 4 threads; E-core spillover), Spike T's 100 pickups scaled only 1.27× on 10 threads, Spike S's single excavator slowed from 39 to 78 µs on 10 threads, and Spike R's 50-helicopter separate pool dispatch hit 0.40 vs 0.35 ms/frame (`spikes/*/RESULTS.md`). | **Round P1-R8** (dedicated idle-Mac + `consistency.md` §3.1 background-load-harness benchmark pass, with rotor kernels folded into the per-tree parallel loop). |
| **Terrain heightfield, excavation world & digging bar** | Spike S used an analytic bank and plane. Still unproven in Rust: `kn-terrain` 0.125 m patches, 40 µm `i32` exact mass ledger, Jacobi relaxation & Culmann caving, ballistic parcels, cut volume/swell, bucket wear, load-holding hydraulic valves, Coulomb seal friction, runtime shallow-water erosion (`runoff/`), embedded boulders, root plates, and edge-collapse truck tipping (`digging-bar-2026-12.md`; `spikes/soil/RESULTS.md`). | **Phase 1c `1.07–1.10`** (terrain crates, T1–T6, edge-collapse test) + **Phase 1f `1.20`/`1.24`** (`runoff/` erosion) + **Phase 1g `1.28`** (bucket wear). |
| **Rotor aerodynamic completeness** | Spike R proved hub dynamics + BEMT + Pitt–Peters only. Still unproven: wake/downwash on airframe & tail rotor, ground effect (Hayden 1976 / AERO-05), Vortex Ring State (AERO-07), forward-flight autorotation (AERO-08), swept-disc blade strike, non-rotating swashplate bodies, $S_\beta/I_\beta a_z$ hub vertical-accel term, lag damper/spring shaft moments, teeter-stop tuning, articulated multibody flap–lag cross-check, and high-Mach drag beyond Prandtl–Glauert (`spikes/rotor/RESULTS.md` §Not done here). | **Phase 1f `1.22` (`kn-aero-rotor` full) & `1.24` (AW1–AW6, AERO-05..08)**. |
| **Rail single-island throughput (C3)** | A 42-vehicle coupled train is one serial island (~300 bodies, est. 5–6 ms/frame serial vs 4.0 ms budget; `prevalidate-tyres-tracks.md` §2.8). Completely unmeasured on the current Ω core. | **Pre-`1.13` narrow measurement spike** on the Ω core before implementing `kn-rail` (`1.13`). |
| **Remaining Phase 1e / 1f / 1i core physics hooks** | None of the four spikes exercised: iterate-dependent clutch bound, lash deadband with side bit, zero-stiffness symmetric damper row (torque converters/viscous clutches), 6-DOF compliant bushing joint (`machines.md` §2.1), `BodyDamping` folded into articulated inertia (`air-water.md` §2.2), `AddedInertia` 6×6 (`air-water-hydro.md`), or `BallDrive` + ball-joint limits (`person.md` §2.2). | **Pre-`1.17` core round** (drivetrain hooks + 6-DOF bushing), **pre-`1.21` core round** (`BodyDamping` + `AddedInertia`), and **1i.0 (`1.33`)** (`BallDrive` + ball limits). |
