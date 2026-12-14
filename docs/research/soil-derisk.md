# Soil & Digging De-Risking for the Articulated Core

Research and Python prototyping report (2026-12-12). Read-only inspection of `kinetic-rebuild` (`crates/kn-constraint`, `crates/kn-physics`, `crates/kn-articulation`, `crates/kn-couple`, `crates/kn-body`, `docs/decisions.md` through round 20, `docs/design/terrain.md`) and prior research (`digging-bar-2026-12.md`, `prevalidate-terrain-digging.md`, `prevalidate-tyres-tracks.md` §2.5 & §2.7). No product code was edited and no Cargo builds were run.

Prototypes (Python standard library only, run with `env -u HOME python3`; outputs saved beside each script):

| File | What it tests |
| --- | --- |
| `soil-derisk/proto1_bucket_cutting.py` (`.out`) | 3-DOF articulated 20 t excavator arm + implicit hydraulic drive lines (343 bar relief) + Reece–McKyes $(H, V)$ cutting and heel/floor contact at 240 Hz vs 20 kHz reference; stability limits; dynamic bucket payload mass/CoM/momentum transfer |
| `soil-derisk/proto2_bekker_janosi_creep.py` (`.out`) | 2D 20 t tracked crawler (6 stations) on all 5 Wong (2008) Table 2.3 soil regimes ($n = 0.13\text{–}1.60$): Bekker–Wong elastoplastic normal sinkage, 60 s standstill & digging-rocked $20^\circ$ slope creep, Janosi–Hanamoto thrust vs Wong eq. 2.63/4.10, explicit vs implicit stability limits |

---

## 1. Risk Ranking (All Five Candidates Assessed Against the Real Core)

Inspecting the actual Round 20 core (`kn-constraint`, `kn-articulation`, `kn-physics`) uncovered three concrete failure modes that earlier 1-DOF prototypes did not test. Ranked highest to lowest risk:

| Rank | Candidate | Primary Threat | Core Finding (Why It Fails Today) |
| --- | --- | --- | --- |
| **1 (Critical)** | **Bucket–soil cutting resistance as solver rows vs applied forces, stiffness & oblique $(H, V)$ coupling at 240 Hz** | Feel, stability | (a) Applied forces (`World::apply_force`) suffer violent 120 Hz velocity-reversal chatter (`685 mm/s` RMS, 120 reversals in 0.5 s) even when smoothed, and firm-clay unloading stiffness ($k_u A \approx 15\text{ MN/m}$) blows up explicitly on light links ($\omega_n h = 2.55 > 2$). (b) `kn-constraint/src/rows.rs` has no one-sided bounded compliant row (`Kind::Bounded` is two-sided `|λ| ≤ max`, gluing the bucket on retraction; `Kind::Rope` has no yield cap). (c) **New finding:** On a real 3-link articulated arm, Reece–McKyes horizontal draft $H$ and vertical suction/lift $V = \eta H$ couple strongly with trench-floor/heel contact through the non-diagonal operational-space inverse inertia $\Omega_{\text{lip}}$ ($\Omega_{xz} \ne 0$). Solving them sequentially in `kn-constraint`'s 1-sweep PGS produces **12–59 mm stall error and 7–51 mm/s chatter** across rake angles $\alpha = 30^\circ\text{–}85^\circ$. Solving the bucket's oblique cutting row and floor normal row together as a **2×2 local active-set block on $\Omega_{\text{lip}}$** eliminates chatter completely (`0.00 mm/s`, 0 reversals, $\pm 1.7\text{–}4.8\text{ mm}$ error vs 20 kHz reference). |
| **2 (High)** | **Bekker–Wong sinkage and Janosi–Hanamoto shear at low speed, standstill, and under digging rocking** | Feel, stability | (a) The original Bekker tangent-stiffness row floats a crawler pad **$-18.4\text{ mm}$ above heavy clay** ($n = 0.13$) and overshoots **4.5× on snow** ($n = 1.60$). (b) Velocity-based slip-ratio traction creeps **3,670 mm/min** on a $20^\circ$ sandy-loam slope (reproducing the legacy walking-crane bug); explicit Dahl shear creeps **67–92 mm/min** with oscillation. (c) **New finding:** Under excavator digging rocking ($\pm 45\text{ kN}\cdot\text{m}$ pitch, $\pm 20\text{ kN}$ fore/aft) on a $20^\circ$ slope, independent per-station shear anchors with ungated slip-sinkage suffer **cyclic pitch-ratcheting and local pothole self-burial** (**+2,283 mm/min** downhill slide, **561 mm** deep rut in 60 s), and hub-speed anchor relaxation creeps **+1,789 mm/min**. Switching to **warm-started elastoplastic Bekker station normals + one lumped elastoplastic Janosi–Hanamoto track shear row + belt-travel-gated slip-sinkage** gives **0.000 mm/min creep and 0.000 mm/min rut ratcheting** both undisturbed and rocked. |
| **3 (Medium-High)** | **Dynamic soil mass in the bucket (`set_mass` vs `set_body_payload`) and its effect on the machine's tree** | Cost, feel, stability | **Code-verified core hazard:** `World::set_mass` (`crates/kn-physics/src/world/edit.rs:28–45`) does four destructive things if called at 240 Hz on a filling/pouring bucket: (1) calls `explode_of(body)`, exploding every welded composite link in the excavator's tree and clearing `t.held` (`composite.rs:62,130`), then re-merging next step; (2) sets `self.lone.resident = false`; (3) increments `self.edits += 1`, which forces full broad/narrow contact detection and `plan_lone()` across the **entire world** (`step.rs:35,43,92`) every 240 Hz step; (4) accepts only diagonal principal inertia about the existing link frame (no CoM offset, no full 3×3 tensor), whereas 1,500–2,000 kg of clay shifts bucket CoM by 0.3–0.5 m. Furthermore, adding mass without the inelastic pickup impulse $-\Delta m \, v$ creates **+176% phantom momentum** on a 1 m/s scoop. `kn-body`'s `Si::rigid(m, c, ic)` (`spatial.rs:141`) already supports nonzero `c`, making an in-place `set_body_payload` hook clean and cheap. |
| **4 (Medium)** | **Terrain heightfield / edit / relaxation cost per frame** | Cost | Option D (0.125 m fine patches + 40 µm `i32` bank units + 4-kind loose palette + active-cell Jacobi relaxation + ballistic parcels; no DEM/voxels) is well-bounded: **0.23–0.52 ms/frame** wall (4.0 P-units) for 1 excavator and **0.82–1.55 ms/frame** wall for 4 machines working simultaneously. Whole-frame cost for 4 machines is dominated by `kn-physics` + `kn-net`, not terrain. |
| **5 (Low-Medium)** | **Determinism of terrain edits across threads** | Determinism | The core already proves bit-identical 1 vs 10 thread hashes across all 11 stress scenes (Round 20, `decisions.md` §36). Terrain's 5-phase pipeline (read-only parallel queries → locked physics/net → patch-border-split Morton-sorted disjoint commits → 2-pass integer-tick Jacobi relaxation with fixed 0..8 gather → sorted `ParcelId` flight + `kn_math::det` `libm`) guarantees cross-thread determinism by construction. The only subtle risk is async streaming I/O timing, closed by keeping a resident deformed-patch index and blocking the step if a needed patch is still loading. |

---

## 2. Prototype Results (240 Hz, Standard Library Python)

### 2.1 Prototype 1 — Articulated Bucket Cutting, Hydraulics, Oblique $(H, V)$ & Payload (`proto1_bucket_cutting.py`)

**Model:** 20 t class 3-DOF planar excavator arm (boom 5.7 m / 1,900 kg, stick 2.9 m / 1,100 kg, bucket 1.35 m / 850 kg empty) with exact joint-space mass matrix $M(q)$, Coriolis/centrifugal forces, and gravity; coupled to three hydraulic cylinders (`kn-couple` implicit drive line $p_1 = p_0 - s_p v_{\text{rod}}$ with oil bulk modulus $\beta = 1.2\text{ GPa}$ and 343 bar relief valves). Cutting resistance uses Reece (1964) / McKyes (1985) / McKyes & Ali (1977) with deterministic 16-bracket + 16 golden-section search for $\beta^*$, hardening from loam ($c = 15\text{ kPa}$) into Wong (2008) Table 2.3 heavy clay 25% MC ($c = 68.95\text{ kPa}$, $\phi = 34^\circ$) plus surcharge, over an elastoplastic clay trench floor ($k_{\text{floor}} = 6.25\text{ MN/m}$).

**A. Reece–McKyes Closed-Form Sanity Check (Rankine Passive Limit, $\alpha = 90^\circ, \delta = 0^\circ$):**
- Across $\phi \in \{10^\circ, 20^\circ, 30^\circ, 40^\circ\}$: worst relative error in $N_\gamma = K_p/2$ and $N_c = 2\sqrt{K_p}$ is **$1.41 \times 10^{-9}$** (tolerance $\le 10^{-4}$).

**B. 3-DOF Dig $\to$ 353.9 bar Hydraulic Relief Stall ($t < 1.7\text{ s}$) $\to$ Moderate Pull-Out ($t \ge 1.7\text{ s}$) at 240 Hz vs 20 kHz Reference ($\alpha = 45^\circ$, $\eta = V/H \approx +0.44$):**

| Method (240 Hz) | Stall error $\Delta x$ / $\Delta z$ | Stall $p_{\text{stick}}$ | Stall $v_{\text{rms}}$ | Velocity reversals | Retract travel (err) | RK4 splits |
| --- | --- | --- | --- | --- | --- | --- |
| **REF (20 kHz)** | `0.00 / 0.00 mm` (`x=6.6952 m`) | `353.9 bar` | `0.00 mm/s` | `0` | `+0.174 m` | — |
| `EXPLICIT` (applied force) | `-93.57 / -4.29 mm` | `353.3 bar` | **`685.70 mm/s`** | **`120`** | `+0.181 m (-87.2 mm)` | `0` |
| `EXPLICIT_SMOOTH` ($v_0 = 1\text{ cm/s}$) | `-95.88 / -3.26 mm` | `354.3 bar` | **`692.45 mm/s`** | **`120`** | `+0.174 m (-96.8 mm)` | `0` |
| `EXPLICIT_SMOOTH` ($v_0 = 20\text{ cm/s}$) | `-97.39 / -3.34 mm` | `354.5 bar` | **`684.87 mm/s`** | **`120`** | `+0.179 m (-93.2 mm)` | `0` |
| `TWO_SIDED_ROW` (`Kind::Bounded`) | `+12.80 / +0.54 mm` | `353.8 bar` | `9.89 mm/s` | `4` | `+0.146 m (-15.6 mm)` (drags on pull-out) | `0` |
| `ONE_SIDED_PGS_UNCOUPLED` (1 sweep) | `+12.80 / +0.54 mm` | `353.8 bar` | `9.89 mm/s` | `4` | `+0.166 m (+4.5 mm)` | `0` |
| **`ONE_SIDED_COUPLED_BLOCK` (2×2 on $\Omega$)** | **`+1.67 / +0.07 mm`** | **`353.9 bar`** | **`0.00 mm/s`** | **`0`** | **`+0.169 m (-3.5 mm)`** | **`0`** |

**C. Oblique $(H, V = \eta H)$ Rake Sweep at 240 Hz (Stall Error vs 10 kHz Reference):**

| Rake $\alpha$ | $\eta = V/H$ | 1-sweep uncoupled PGS ($\Delta x$ / $v_{\text{rms}}$) | **Proposed 2×2 Coupled Block ($\Delta x$ / $v_{\text{rms}}$)** | Tolerance ($\le 5\text{ mm}$, $\le 0.1\text{ mm/s}$) |
| --- | --- | --- | --- | --- |
| $30^\circ$ (strong suction) | $+0.61$ | `+18.74 mm` / `11.58 mm/s` | **`+4.83 mm` / `0.00 mm/s`** | PASS |
| $45^\circ$ (normal dig) | $+0.38$ | `+12.61 mm` / `7.03 mm/s` | **`+1.62 mm` / `0.00 mm/s`** | PASS |
| $65^\circ$ (near-horizontal) | $+0.07$ | `+6.41 mm` / `8.26 mm/s` | **`-3.91 mm` / `0.00 mm/s`** | PASS |
| $85^\circ$ (upward lift) | $-0.26$ | **`-58.80 mm` / `51.33 mm/s`** | **`+3.63 mm` / `0.00 mm/s`** | PASS |

**Key findings from Prototype 1:**
1. **Why 1-sweep uncoupled PGS fails on articulated arms:** Solving $H$ using scalar $k_{hh} = j_H \Omega j_H^T$, applying $V = \eta \lambda_H$ separately, and then solving the floor/heel contact sequentially in one sweep leaves an $O(k_{hu}/k_{hh})$ coupling residual—up to **$-58.8\text{ mm}$ drift and $51.3\text{ mm/s}$ chatter** at $\alpha = 85^\circ$.
2. **Why the 2×2 coupled block works:** Forming the exact $2\times 2$ operational-space system on $\Omega_{\text{lip}}$ with oblique effective compliance $a_{00} = \max(k_{hh} + \eta k_{hu},\; 0.25\,k_{hh})$ (guarding against Painlevé self-locking at extreme shallow rakes) and solving the 6-state active set (~40 ns in Rust) converges in **one pass** with `0.00 mm/s` stall RMS across all rake angles. Note that because the oblique cutting row is non-associated ($a_{01} \ne a_{10}$), it belongs in a dedicated small local bucket block on $\Omega_{\text{lip}}$—NOT inside `kn-constraint/src/block.rs`'s symmetric `L D Lᵀ` joint block.
3. **RKMK4 microstep check (`rk4.rs`):** Because `kn-couple` folds implicit hydraulic drive damping $h c_d$ into `M_eff` during free motion (`kn-articulation/src/dynamics.rs:103`), free-motion accelerations remain bounded even at 354 bar relief stall (**0 RKMK4 splits**), and holding vs not holding the cutting impulse through free motion gave identical stall positions.
4. **Stability limits (Suite D, $k_e = 15\text{ MN/m}$, $H_{\max} = 100\text{ kN}$):**
   - Explicit spring stability requires $k_e < 4 m_{\text{eff}} / h^2$: a 40 kg tyre hub ($k_{\text{crit}} = 9.2\text{ MN/m}$, $\omega_n h = 2.55$) **blows up to $3.86 \times 10^9\text{ m}$** explicitly, while the implicit compliant row stays bounded at **1.18 mm**.
   - Explicit regularised cutting ($H_{\max} \tanh(v/v_0)$) requires $v_0 > H_{\max} h / (2 m_{\text{eff}})$: **5.2 m/s** for a 40 kg hub, **833 mm/s** for a 250 kg light bucket, **208 mm/s** for a 1,000 kg bucket—guaranteeing unacceptable stall creep at any explicitly stable $v_0$. The implicit one-sided bounded row is **unconditionally stable** for all $m_{\text{eff}} > 0, H_{\max} \ge 0, k_e \ge 0$.
5. **Dynamic payload (Suite E, Risk #3):** Lifting a scooped load clear of the trench floor increases boom cylinder pressure directly with soil mass and CoM offset (`+128.0 bar` empty $\to$ `+134.3 bar` with 386 kg); on a free-coasting 1 m/s scoop picking up 1,500 kg from a stationary bank, omitting the momentum-transfer impulse $-\Delta m \, v$ injects **+1,500 N·s (+176%) phantom momentum**.

---

### 2.2 Prototype 2 — Bekker–Wong Sinkage & Janosi–Hanamoto Shear Creep (`proto2_bekker_janosi_creep.py`)

**Model:** 20 t tracked crawler undercarriage ($m = 20{,}000\text{ kg}$, $I_y = 25{,}000\text{ kg}\cdot\text{m}^2$, $h_{\text{cm}} = 1.1\text{ m}$, two tracks $b = 0.60\text{ m} \times L = 3.60\text{ m}$, 6 longitudinal stations, nominal pressure $45.4\text{ kPa}$) tested across all 5 Wong (2008) Table 2.3 soil regimes ($n \in [0.13, 1.60]$).

**A. Bekker–Wong Normal Sinkage Across All 5 Wong Table 2.3 Soils (240 Hz, $p = 45.4\text{ kPa}$):**

| Soil (Wong Table 2.3) | $n$ | Static Bekker $z_s$ (+ elastic $z_{\text{el}}$) | Energy bound $z_s(n+1)^{1/n}$ | Design tangent row (ramped / step) | **Elastoplastic row (ramped / step)** | Settled p2p |
| --- | --- | --- | --- | --- | --- | --- |
| LETE sand | `0.79` | `2.32 mm` (`+2.23`) | `4.85 mm` | `+2.32 / +4.90 mm` | **`2.33 / 3.20 mm`** (+0.2% / 0.19× bound) | `0.00 µm` |
| Sandy loam 15% MC | `0.70` | `6.61 mm` (`+2.88`) | `14.11 mm` | `+6.61 / +35.57 mm` (2.5× bound!) | **`6.66 / 12.17 mm`** (+0.7% / 0.66× bound) | `0.00 µm` |
| Heavy clay 25% MC | `0.13` | `0.00 mm` (`+1.82`) | `0.00 mm` | **`-6.54 / -18.41 mm` (FLOATS!)** | **`1.82 / 1.82 mm`** (exact elastic, +0.0%) | `0.00 µm` |
| Clayey soil 38% MC | `0.50` | `4.04 mm` (`+5.46`) | `9.10 mm` | `+4.04 / +24.27 mm` (2.7× bound!) | **`5.68 / 6.32 mm`** (+4.0% / 0.08× bound) | `0.00 µm` |
| US snow ($n > 1$) | `1.60` | `391.05 mm` (`+2.20`) | `710.55 mm` | **`+697.3 / +1741.7 mm` (2.5× bound!)** | **`396.25 / 708.36 mm`** (+1.3% / 1.00× bound) | `0.00 µm` |

**B. 20 t Crawler on $20^\circ$ Slope (Sandy Loam 15% MC, 60 s at 240 Hz; Undisturbed vs Rocked by Digging $\pm 45\text{ kN}\cdot\text{m}$, $\pm 20\text{ kN}$):**

| Formulation (240 Hz) | Undisturbed drift (creep rate) | Rocked drift (envelope creep rate) | Rocked rut $z_p$ (10–60 s ratcheting rate) | Verdict |
| --- | --- | --- | --- | --- |
| `EXPLICIT_DAHL` | `29.4 mm` (`+66.5 mm/min`) | `-2.1 mm` (`+91.9 mm/min`) | `18.6 mm` (`+2.26 mm/min`) | FAIL (chatter/creep) |
| `VEL_SLIP_RATIO` (legacy tyre style) | **`3,667 mm` (`+3,667 mm/min`)** | **`3,688 mm` (`+3,686 mm/min`)** | `10.6 mm` (`0.00 mm/min`) | FAIL (walking crane) |
| `PER_STATION_UNGATED` (6 shear anchors + ungated slip-sinkage) | `17.0 mm` (`0.000 mm/min`) | **`2,075 mm` (`+2,283 mm/min`)** | **`561.4 mm` (`+633.1 mm/min`)** | FAIL (pitch ratchet + self-burial) |
| `LUMPED_UNGATED_RELAX` (hub-speed relax + ungated slip-sinkage) | `35.2 mm` (`0.000 mm/min`) | **`1,806 mm` (`+1,789 mm/min`)** | **`159.4 mm` (`+147.4 mm/min`)** | FAIL (rocking creep + burial) |
| **`LUMPED_GATED_EP` (Proposed)** | **`17.4 mm` (`0.000 mm/min`)** | **`15.7 mm` (`0.000 mm/min`)** | **`15.9 mm` (`0.000 mm/min`)** | **PASS (zero creep)** |

**C. Steady-State Janosi–Hanamoto Track Thrust vs Wong (2008) eq. 2.63 / 4.10 ($i \in [2\%, 40\%]$, 240 Hz, 18 shoes):**
- Across all 5 Wong soils: discrete shoe simulation matches Wong's continuous integral within **`+0.12% to +0.19%`** (and the exact discrete-shoe analytical average within **`+0.115% to +0.194%`**, well inside the $\le 2\%$ target). Drawbar pull $DP/W$ at 20% slip: LETE sand `0.61`, sandy loam `0.57`, clayey soil `0.29`, US snow `0.32`.

**D. Empirical Stability Limit Sweep at 240 Hz (Suite D):**
- Forward Euler (applied force) blows up on **all four** realistic ground contacts ($\omega_n h \in [0.87, 2.42]$), including a 1,667 kg track station on frozen ground (`2.80e+03 m`) and a 40 kg tyre hub on firm clay (`5.59e+05 m`).
- Symplectic Euler blows up above $\omega_n h \approx 1.67\text{–}2.42$ (40 kg tyre on compacted soil `1.03e+09 m`, 150 kg skid-steer wheel on frozen ground `1.12e+09 m`).
- The **implicit elastoplastic row** is unconditionally stable across the entire sweep (`1.37–3.28 mm` bounded deflection).

---

## 3. Per-Frame Cost Estimate (60 fps Frame = 4 × 240 Hz Steps + 1 × 60 Hz Relaxation Tick)

Grounded in Round 20 core measurements on M4 (`docs/decisions.md` §36: Scene E excavator hydraulics = `0.255 ms/step` idle / `0.269 ms/step` under load; Scene A 532-body crane = `3.70 ms/frame` physics; `consistency.md` §3.1 shared simulation pool = `4.0` effective P-units under the background-load harness), `prevalidate-terrain-digging/p5_costs.py`, and `prevalidate-tyres-tracks.md` §1.1–1.2 (`318 ns` per general constraint row per step).

### 3.1 Terrain + Soil-Row Cost Breakdown (per 60 fps Frame)

| Workload | Per-step terrain + rows (×4 steps) | 60 Hz tick (relax + cave) | Single-thread total | **Wall time (4.0 P-units)** | Design terrain gate |
| --- | --- | --- | --- | --- | --- |
| **1 excavator digging a trench** (4-strip lip $\beta^*$, 12 swept cells, 21 queries, 4 commits, 150 parcels, 2×2 bucket block + 26 lean track rows + Dahl, 1k active spoil cells × 2 passes) | `0.24–0.43 ms` | `0.13–0.51 ms` | `0.36–0.94 ms` | **`0.23–0.52 ms`** | T1: `≤ 0.6 avg / 1.5 worst` **PASS** |
| **4 excavators digging simultaneously** (4 disjoint trenches & spoil heaps, ~4k active cells) | `0.94–1.73 ms` | `0.50–2.05 ms` | `1.45–3.77 ms` | **`0.42–1.09 ms`** | — |
| **4-machine earthmoving spread** (2 excavators + 1 dozer on 3k-cell berm + 1 dump truck tipping 300 parcels / 5k transient cells) | `1.06–2.06 ms` | `1.72–3.21 ms` | `2.78–5.27 ms` | **`0.82–1.55 ms`** | T6 (36 machines): `≤ 3.0 avg / 5.0 worst` **PASS** |

*Unit breakdown per 240 Hz step for 1 excavator:* 4-strip hoisted $\beta^*$ `6–10 µs` + 12 swept cells `1.2–2.4 µs` + 21 `PatchQuery` `21–52.5 µs` + 4 `PatchCommit` `6–12 µs` + 150 parcels `3.8–6.0 µs` + bucket 2×2 block `0.7 µs` + 26 lean track rows `8.3 µs` + track Dahl shear `12–16 µs` + `set_body_payload` `< 0.2 µs` = **`59–108 µs/step`** (`0.24–0.43 ms/frame`).

### 3.2 Whole-Simulation Frame Context (Physics + Hydraulics + Terrain + Soil Rows)

| Scene | `kn-physics` (est. from Round 20) | `kn-net` hydraulics (Round 20 Scene E) | Terrain + soil rows (wall) | **Total sim wall (4.0 P-units)** |
| --- | --- | --- | --- | --- |
| **1 excavator digging** | `0.8–1.8 ms` (15–25 links, composites, lean tracks) | `1.02–1.08 ms` (E ×1) | `0.23–0.52 ms` | **`2.1–3.4 ms / frame`** |
| **4 machines working** (4 islands in parallel) | `0.9–2.0 ms` wall (`3.2–7.2 P-ms` across 4 P-units) | `2.22 ms` wall (Round 20 E ×4 = `0.554 ms/step`) | `0.82–1.55 ms` | **`3.9–5.8 ms / frame`** |

**Cost guardrails required to hold these numbers:**
1. **`set_body_payload` must never call `explode_of`, clear `lone.resident`, or increment `self.edits`.** Calling `World::set_mass` on a filling bucket would add `0.5–3.0 ms/frame` of composite re-merging and world-wide broad/narrow + `plan_lone` rebuilds.
2. **Lean track running gear:** sprocket and idler as solver bodies, rollers as spin states, and 3 lumped tangential rows per track (26 rows/machine instead of 60 + 22 roller bodies, saving ~`0.30 ms/frame` per crawler).
3. **Active-cell set + 4-kind loose palette** on 60 Hz relaxation so settled spoil piles cost `0 ms` and single-kind piles run at `60–80 ns` per cell-pass.

---

## 4. Narrow Rust Spike Brief: Proving Soil Coupling & Dynamic Payload in the Core

**Scope & location:** A narrow, self-contained spike in `kn-physics`, `kn-constraint`, `kn-articulation`, and a headless example/test binary (e.g., `spikes/soil-coupling` or `kn-stress` bench). **No heightfield crate (`kn-terrain`) yet**—use an analytic trench face (Reece–McKyes) and analytic Bekker–Wong ground plane so the core solver mechanics are isolated and proven before any terrain storage work begins.

### 4.1 Minimal Core Hooks to Prototype
1. **Local external soil block (`kn-constraint`):** Add an `ExternalSoilBlock` (or `ExternalRow` variant) solved per body on its operational-space inverse inertia $\Omega_{\text{link}}$ (`kn-articulation/src/omega.rs`):
   - One-sided bounded oblique cutting row: velocity measured along $\mathbf{j}_{\text{cut}}$, impulse applied along $\mathbf{j}_{\text{cut}} + \eta\,\mathbf{j}_{\text{up}}$ with $\lambda_H \in [0, H_{\max} h]$ and Painlevé guard $a_{00} = \max(k_{hh} + \eta k_{hu},\; 0.25\,k_{hh})$.
   - One-sided compliant elastoplastic normal row: elastic reload stiffness $k_u(z_p) A$ + light damping in series with yield cap $\lambda_n \in [0, A \min(p_{\text{virgin}}(z), q_u) h]$, committing $z_p$ only when $\lambda_n$ saturates.
   - Lumped track elastoplastic Janosi–Hanamoto shear row: elastic shear spring $k_s = F_{\max}/K$ in series with plastic cap $|\lambda_t| \le F_{\max} h$, advancing anchor only at yield, with belt-travel-gated slip-sinkage.
   - Bucket cutting + floor/heel normal solved jointly in the exact 6-state 2×2 active set (`solve_bucket_2x2`) inside `Part::sweep`, warm-started and rescaled with `World::rescale_impulses`.
2. **In-place payload hook (`kn-articulation` + `kn-physics`):** `World::set_body_payload(body, Payload { mass, local_com, local_inertia })` adding `Si::rigid(m_p, R * local_com, R * local_inertia * R^T)` in `dynamics.rs`, `momentum.rs`, `omega.rs`, and `composite.rs`, plus an optional inelastic momentum-conserving velocity update (`Tree::take_momenta`), **without** calling `explode_of`, clearing `self.lone.resident`, or incrementing `self.edits`.

### 4.2 Spike Scene
- **Machine:** 20 t hydraulic excavator (tracked undercarriage with 6 ground stations/side + 3 lumped tangential rows/track; boom 5.7 m, stick 2.9 m, welded 4-part composite bucket 1.35 m; 3 hydraulic cylinder circuits in `kn-net-fluid` with 343 bar relief valves coupled via `kn-couple`), stepping at **240 Hz, 1 substep**.
- **Adjacent lone bodies:** 100 settled 1 m crates in the same `World` (proves `set_body_payload` never disturbs `self.lone.resident` or wakes/replans the packed solver).
- **Ground & bank:** Analytic hardening Reece–McKyes clay trench face ($c: 15 \to 68.95\text{ kPa}$) and analytic Bekker–Wong elastoplastic floor/slope switchable across all 5 Wong (2008) Table 2.3 soils.

### 4.3 Spike Tests & Quantitative Pass Criteria

| ID | Test | Pass Criteria |
| --- | --- | --- |
| **S1** | **Dig $\to$ Relief Stall $\to$ Gentle Pull-Out** ($\alpha = 45^\circ$, 240 Hz × 1 substep vs 2,400 Hz reference) | Stall tip position within **$\pm 5\text{ mm}$** of reference; stick pressure holds **$354 \pm 1\text{ bar}$**; stall $v_{\text{rms}} \le 0.1\text{ mm/s}$ with **0 velocity reversals** above $0.1\text{ mm/s}$; gentle pull-out (50% stall force) retracts with **`λ_H = 0`**; **`substeps_now == 1`** and **0 RKMK4 microstep splits**. |
| **S2** | **Oblique Rake Sweep** ($\alpha \in \{30^\circ, 45^\circ, 65^\circ, 85^\circ\}$, $\eta \in [-0.26, +0.61]$) | Every rake angle stalls within **$\pm 5\text{ mm}$** of reference with $v_{\text{rms}} \le 0.1\text{ mm/s}$ and **0 reversals**; boom/stick `World::body_loads` agree with static wrench equilibrium within **$\le 1\%$**. |
| **S3** | **Bekker–Wong 5-Soil Pad Sweep** (Wong Table 2.3, $n = 0.13\text{–}1.60$, ramped & step load) | Ramped total sinkage within **$\pm 2\%$** of $\max(z_{\text{Bekker}}, p/k_u)$ ($\le 4\%$ on transitional clay where $z_s \approx z_{\text{el}}$); step-load plastic sinkage $\le z_s (n+1)^{1/n}$; **never rises above surface** ($z \ge 0$ on $n = 0.13$ clay); settled peak-to-peak **$< 1\,\mu\text{m}$** after 1 s. |
| **S4** | **20 t Crawler on $20^\circ$ Slope, Undisturbed & Rocked** (60 s at 240 Hz, Sandy Loam 15% MC, $\pm 45\text{ kN}\cdot\text{m}$ pitch + $\pm 20\text{ kN}$ dig pull) | Undisturbed downhill creep **$\le 0.01\text{ mm/min}$**; rocked envelope creep **$\le 0.05\text{ mm/min}$** after 10 s; plastic rut ratcheting **$= 0.00\text{ mm/min}$** over $t \in [10, 60]\text{ s}$. |
| **S5** | **Dynamic Bucket Payload (`set_body_payload`)** (0 $\to$ 1,500 kg scoop + boom lift + adjacent 100-box pile) | Boom lift pressure matches hand CoM statics within **$\le 0.5\%$**; free-coast inelastic pickup conserves tree momentum to **$\le 10^{-9}$** relative; **0 composite explode/merge events**, `lone.resident` stays **`true`** every step, and the 100-box pile stays asleep; overhead **$\le 2\,\mu\text{s}$/step**. |
| **S6** | **Cross-Thread Determinism** (1 thread vs 10 threads, 480 steps of S1 + S5) | Full world, network, and soil-state hash **bit-identical**. |
| **S7** | **Micro-Benchmark Gate** (release build, M4) | Coupled bucket 2×2 block + 26 crawler soil rows adds **$\le 15\,\mu\text{s}$/step** ($\le 0.06\text{ ms/frame}$) to the excavator's physics step. |

---

## 5. Public Sources Cited

- **Reece, A. R. (1964).** "The fundamental equation of earth-moving mechanics." *Proc. Inst. Mech. Eng.* 179(3F), 16–22.
- **McKyes, E. (1985).** *Soil Cutting and Tillage.* Elsevier, Amsterdam.
- **McKyes, E. & Ali, O. S. (1977).** "The cutting of soil by narrow blades." *Journal of Terramechanics* 14(2), 43–58.
- **Swick, W. C. & Perumpral, J. V. (1988).** "A model for predicting soil–tool interaction." *Journal of Terramechanics* 25(1), 43–56.
- **Bekker, M. G. (1969).** *Introduction to Terrain-Vehicle Systems.* University of Michigan Press, Ann Arbor.
- **Wong, J. Y. (2008).** *Theory of Ground Vehicles*, 4th ed. Wiley (Table 2.3 soil parameters; §2.4 repetitive loading; eqs. 2.1, 2.21, 2.63, 4.10).
- **Janosi, Z. & Hanamoto, B. (1961).** "The analytical determination of drawbar pull as a function of slip for tracked vehicles in deformable soils." *Proc. 1st Int. Conf. on the Mechanics of Soil-Vehicle Systems*, Turin.
- **Featherstone, R. (2008).** *Rigid Body Dynamics Algorithms.* Springer (spatial inertia eq. 2.63; operational-space inverse inertia §10.2).
- **Catto, E. (2024).** *Solver2D* (soft constraint formulation used in `kn-constraint`).

*Clean room statement: all models, equations, soil parameters, and prototypes are derived strictly from the public textbooks and papers listed above. No code, data, or formulas from any game were used.*
