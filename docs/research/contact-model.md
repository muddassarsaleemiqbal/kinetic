# Contact Model Design — Kinetic Physics Core

Research and design specification for a physically faithful, fast, and bit-deterministic rigid-body contact model for Kinetic. No product code was edited and no builds were run. All numerical checks and design trade-offs were verified with five single-threaded standard-library Python prototypes in `contact-model/` beside this document (`env -u HOME nice -n 10 python3`).

**Compatibility target:** Every mechanism below is specified for **both** candidate solver architectures identified in `SYNTHESIS.md` and `architecture-review.md`:
- **Family A (Current / Stage-1 Core):** Reduced-coordinate Featherstone articulated bodies with per-island PGS (`crates/kn-constraint/src/solve.rs`, `rows.rs`, plus Stage-1 $\Omega$-batched contact sweeps) paired with the packed maximal-coordinate wide-SIMD graph-coloured PGS solver (`crates/kn-constraint/src/lone/`) for loose bodies.
- **Family B (Prospective Stage-2 Core):** Unified maximal-coordinate Baraff (1996) sparse direct $LDL^T$ with implicit TR-BDF2 / BDF2 DAE stepping (`architecture-review.md` §2 Alt. 3) for articulated mechanisms, sharing the same 6-DOF body arrays with `kn-constraint/src/lone/` wide-SIMD PGS for dense loose piles.

**Scope boundary with `docs/fidelity.md`:** Pneumatic tyres use a dedicated brush tyre model on deformable ground; tracks use links on rollers with grouser shear; deformable terrain uses Bekker sinkage and Janosi–Hanamoto shear (Wong); railway wheels use wheel–rail creep and flange contact. The general contact model below governs all structural rigid-body contacts (parts, frames, cargo, debris, tools, rollers, skids, outrigger pads, solid rubber mounts/bumpers, and rigid-ground fallbacks) and exposes exact impulse readouts for structural stress and breakage (`docs/fidelity.md`: *"A dent or break without a force that caused it"*).

---

## Executive Verdict & Key Findings

**Replace Kinetic's inelastic, 4-sided-box-friction, fixed-30-Hz contact rows with a six-part physically grounded contact pipeline:**
1. **Velocity-dependent material-pair restitution** derived from series-compliance energetic mixing ($e_{\text{mix}}^2 = (c_1 e_1^2 + c_2 e_2^2)/(c_1 + c_2)$) with high-speed elastoplastic decay $(v/v_{\text{ref}})^{-\beta}$ and a $C^1$ plastic deadband above the gravitational substep floor ($v_{\text{dead}} = \max(2gh, 0.10\text{ m/s})$), solved in a **post-relax rigid restitution pass** (Family A) or **factored-$LDL^T$ post-step back-solve** (Family B) with a Poisson + energetic non-gain cap.
2. **Exact 2D circular/elliptic Coulomb friction cone** (replacing the 4-sided box cone's **$-29.9\%$ distance error** and **$16.9\text{ cm}$ lateral curve**), with **substep-frozen static/kinetic $\mu_s/\mu_k$ selection** from pre-gravity slip speed, **exact maximum-dissipation orthogonal ellipse projection** for anisotropic surfaces, **curved-only angular rolling resistance**, and **Hertz-patch torsional spin friction** coupled via the Contensou / Howe–Cutkosky 3D ellipsoid.
3. **Hybrid material-derived contact compliance** ($f = \min(f_{\text{mat}}, f_{\text{ceil}})$): keep stiff structural materials ($f_{\text{mat}} = 100\text{–}7{,}000\text{ Hz}$, far above 240 Hz Nyquist) clamped at the solver stability ceiling ($f_{\text{ceil}} = 45\text{ Hz}$ in `lone/` PGS — cutting static sag $2.3\times$ over today's 30 Hz without jitter — and $60\text{ Hz}$ in Family B direct $LDL^T$), while resolving genuinely soft contacts ($f_{\text{mat}} < f_{\text{ceil}}$, e.g. heavy loads on rubber pads or soil) directly from real material stiffness so redundant supports share load deterministically (#59).
4. **Zero-creep resting stability** via persistent sticking anchors ($\beta_t = 0.25/h$ with $1\text{ mm}$ detach hysteresis), $k \times k$ ($k \le 4$) symmetric manifold normal block solves, and clean sleep/wake boundaries (scaling angular sleep speed by body reach, ignoring speculative gaps in `wake_touched`, preserving warm starts across sleep).
5. **Deterministic two-tier anti-tunneling**: directional swept-AABB broad phase + substep-capped speculative contacts for slow/moderate bodies, plus **selective bilateral Conservative Advancement TOI** (`parry3d-f64::query::cast_shapes_nonlinear`, capped at 20 iterations, full manifold re-evaluation at $t_{\text{hit}}$, per-island deterministic TOI sub-clamping) whenever $\Delta_{\text{sub}} \ge 0.5\min(d_{\min,a}, d_{\min,b})$ (handles $100\text{ m/s}$ projectiles against $5\text{ mm}$ plates with 0% tunneling).
6. **Bit-identical 1-vs-$N$-thread execution** at **+8.2% hot-loop FLOPs** on flat resting piles (`Scene H`: $\sim 1.84 \to 1.99\text{ ms}$, budget $4.0\text{ ms}$), **0% restitution/rolling/CCD cost** on inactive manifolds via fast-path bitflags, and **$\sim 9\text{ }\mu\text{s/substep}$** folded wheel contacts in Family B (`Scene I`).

### Four Latent Bugs Discovered in the Current Codebase During Prototyping
1. **Mid-air speculative braking in the relax pass (`crates/kn-constraint/src/solve.rs:318-326`, `crates/kn-constraint/src/lone/solve.rs:247-261`):** Both solvers call `speculative(s1, h, false, ...)` in the relax pass, which sets `bias_v = s1 / h` for positive air gaps `s1 > 0`. A steel ball dropped from 1 m is braked **7.1 mm above the floor** one substep before touching, losing **80–85% of its impact energy in mid-air** before contact occurs (`proto1`: rebound collapses from $0.414\text{ m}$ to $0.084\text{ m}$ if unfixed). *Fix:* the relax pass must only act on touching contacts ($s_1 \le 10^{-5}\text{ m}$), never applying speculative braking across open air gaps.
2. **Tangent-frame warm-start flip (`crates/kn-contact/src/point.rs:27`, `crates/kn-constraint/src/rows.rs:194`):** `lambda_t: [f64; 2]` is stored in the arbitrary frame `n.any_orthonormal_vector()` without storing `t1`. When a contact normal tilts across $|n_x| = |n_z|$, `t1` jumps discontinuously by $90^\circ$, rotating the warm-start friction impulse $90^\circ$ into the wrong direction. *Fix:* store world-space `lambda_t_world: DVec3` and project onto the new step's tangent basis.
3. **Unscaled angular sleep speed (`crates/kn-articulation/src/rest.rs:18`) & speculative wakes (`crates/kn-physics/src/world/step.rs:148`):** `rest.rs` sums `v.length() + w.length()` directly without multiplying `w` by body radius `reach` (a 20 m boom tip moving at $0.8\text{ m/s}$ sleeps; a 5 mm nut moving at $0.15\text{ mm/s}$ stays awake), and `wake_touched` wakes sleeping islands on speculative non-touching pairs.
4. **Normal-friction lever-arm ratcheting on awake parked vehicles (`proto4` Test 4B):** A 5 t crane carrier parked on a $25^\circ$ slope under cyclic slewing torque creeps **$+81.0\text{ mm}$ in 60 s** under velocity-only PGS (2 biased + 1 relax) even with 29% static friction margin, because 1 relax pass updates friction after normals and leaves residual pitch velocity $\omega$. Persistent sticking anchors ($\beta_t = 0.25/h$) + 2 relax passes cut creep $28\times$ to bounded $2.9\text{ mm}$; Family B direct KKT cuts it $67{,}500\times$ to $0.001\text{ mm}$.

---

## 1. Restitution

### 1.1 Model

#### Compliance-Weighted Energetic Pair Mixing
Real coefficient of restitution $e$ is a **pair property**, not a single-body constant (Goldsmith 1960; Stronge 2000). Naive engine mixing rules (`max(e_a, e_b)` or `min(e_a, e_b)`) fail qualitatively: `max` makes a steel ball bounce 40 cm off mud; `min` makes a rubber ball stop dead on asphalt.

During normal impact between two bodies in series, both experience the same contact force $F(t)$, so total indentation splits in proportion to their **elastic surface compliances** $c_i = (1 - \nu_i^2) / E_i$ (Johnson 1985, §4.2). Consequently, compression work divides as $W_{c,i} / W_c = c_i / (c_1 + c_2)$. Under Stronge's energetic definition of restitution $e_*^2 = W_{\text{rec}} / W_c$ (Stronge 2000, Ch. 3), the elastic energy recovery fraction of the pair is the **compliance-weighted energetic mix**:
$$e_{\text{ref},ab} = \sqrt{\frac{c_a e_{\text{ref},a}^2 + c_b e_{\text{ref},b}^2}{c_a + c_b}}, \qquad \beta_{ab} = \frac{c_a \beta_a + c_b \beta_b}{c_a + c_b}, \qquad e_{\min,ab} = \sqrt{\frac{c_a e_{\min,a}^2 + c_b e_{\min,b}^2}{c_a + c_b}}, \qquad c_i = \frac{1 - \nu_i^2}{E_i}$$

This rule requires **zero magic constants** and immediately matches experimental physics across dissimilar pairs:
- **Rubber ($E=50\text{ MPa}$) on asphalt ($E=4\text{ GPa}$):** $c_{\text{rubber}} / (c_{\text{rubber}} + c_{\text{asphalt}}) = 0.990 \implies e_{\text{mix}} \approx e_{\text{rubber}} = 0.816$ (rubber governs the bounce).
- **Steel ($E=210\text{ GPa}$) on soil ($E=30\text{ MPa}$):** $c_{\text{soil}} / (c_{\text{steel}} + c_{\text{soil}}) = 0.9998 \implies e_{\text{mix}} \approx e_{\text{soil}} = 0.180$ (soil absorbs the impact).
- **Steel on concrete ($E=33\text{ GPa}$):** $c_{\text{conc}} / (c_{\text{steel}} + c_{\text{conc}}) = 0.870 \implies e_{\text{mix}} = 0.532$ (matches ASTM C805 / Goldsmith steel-on-concrete rebound).
- **Glass ($E=70\text{ GPa}$) on steel ($E=210\text{ GPa}$):** $c_{\text{glass}} / (c_{\text{steel}} + c_{\text{glass}}) = 0.758 \implies e_{\text{mix}} = 0.908$ (matches Sondergaard et al. 1990 / Goldsmith measured glass-on-steel).

An optional symmetric pair-override table (`MaterialPairTable`) may override specific pairs where brittle cracking or interface plasticity deviates from bulk compliance, falling back to the compliance-weighted rule for all custom/player-selected materials.

#### Velocity Dependence and Plastic Deadband
In elastoplastic impacts (Johnson 1985, eq. 11.45 & 11.48; Thornton 1997; Stronge 2000, §6.2; Kharaz & Gorham 2000), local yielding initiates at the Hertzian yield velocity:
$$v_y = \left(\frac{\pi^4}{40}\right)^{1/2} \frac{(1.6\,Y)^{5/2}}{\rho^{1/2} E^{*2}}$$
which for structural S355 steel ($Y = 355\text{ MPa}, E^* = 115.4\text{ GPa}, \rho = 7850\text{ kg/m}^3$) is just $v_y \approx 0.010\text{ m/s}$. Above $v_y$ (and cleanly into the elastoplastic regime for $v \gtrsim 50 v_y \approx 0.5\text{ m/s}$, Kharaz & Gorham 2000), $e$ decays as a weak inverse power law of normal impact speed $v_c = -v_n^- > 0$: ideal elastic-perfectly-plastic spheres scale as $v_c^{-1/4}$, while strain-hardening structural parts and flat/edge contacts decay somewhat more gently with $\beta \in [0.14, 0.18]$ (Goldsmith 1960, Fig. 142; Stronge 2000). Viscoelastic polymers (rubber) and brittle elastic glass exhibit gentler slopes ($\beta \approx 0.05\text{–}0.06$, Cross 1999; Falcon et al. 1998).

At the **low-velocity** end, a discrete time-stepper with substep $h$ injects gravitational free-fall velocity $g h$ ($0.0409\text{ m/s}$ at 240 Hz; $0.1634\text{ m/s}$ at 60 Hz) into every resting contact before the solver runs. To prevent Zeno micro-bouncing and resting jitter without killing real small drops (unlike a hard step at $1.0\text{ m/s}$, which kills a $4\text{ cm}$ drop of a steel spanner), we apply a **$C^1$ cubic Hermite ramp** between a deadband $v_{\text{dead}}$ and full-onset speed $v_{\text{full}}$:
$$v_{\text{dead}} = \max(2 g h,\; 0.10\text{ m/s}), \qquad v_{\text{full}} = \max(6 g h,\; 0.35\text{ m/s})$$
$$s(v_c) = \begin{cases} 0, & v_c \le v_{\text{dead}} \\ 3u^2 - 2u^3, & v_{\text{dead}} < v_c < v_{\text{full}},\; u = \dfrac{v_c - v_{\text{dead}}}{v_{\text{full}} - v_{\text{dead}}} \\ 1, & v_c \ge v_{\text{full}} \end{cases}$$
$$e_{\text{eff}}(v_c) = s(v_c) \cdot \operatorname{clamp}\!\left(e_{\text{ref},ab} \left(\frac{\max(v_c, v_{\text{ref}})}{v_{\text{ref}}}\right)^{-\beta_{ab}},\; e_{\min,ab},\; 0.98\right), \qquad v_{\text{ref}} = 1.0\text{ m/s}$$

At 240 Hz ($h = 1/240\text{ s}$): $2gh = 0.082\text{ m/s} \implies v_{\text{dead}} = 0.10\text{ m/s}$ (strictly $2.45\times$ the gravitational substep velocity and $2\times$ `SLEEP_SPEED`), $v_{\text{full}} = 0.35\text{ m/s}$ (corresponds to a $6.2\text{ mm}$ drop height).

### 1.2 Parameters and Cited Sources

#### Per-Material Intrinsic Restitution Parameters (Self-Pair at $v_{\text{ref}} = 1.0\text{ m/s}$)
| Material | $E$ (GPa) | $\nu$ | $e_{\text{ref}}$ ($1\text{ m/s}$) | $\beta$ | $e_{\min}$ | Primary Sources |
|---|---:|---:|---:|---:|---:|---|
| **Steel (S355)** | 210.0 | 0.30 | 0.80 | 0.15 | 0.25 | Goldsmith (1960), Ch. 6 & Fig. 142; Kharaz & Gorham (2000); Stronge (2000), §6.2 |
| **Aluminium (6061-T6)** | 68.9 | 0.33 | 0.72 | 0.16 | 0.20 | Goldsmith (1960), Table 16; Kharaz & Gorham (2000) |
| **Concrete (C30/37)** | 33.0 | 0.20 | 0.48 | 0.18 | 0.15 | Goldsmith (1960); Pfeiffer & Bowen (1989) rockfall concrete barrier data |
| **Asphalt** | 4.0 | 0.35 | 0.42 | 0.18 | 0.10 | Pfeiffer & Bowen (1989); Wong (2008) pavement modulus |
| **Wood (Spruce/Pine)** | 10.0 | 0.37 | 0.52 | 0.16 | 0.15 | Goldsmith (1960), Table 16; Wood Handbook FPL-GTR-190 |
| **Glass (Soda-Lime)** | 70.0 | 0.22 | 0.94 | 0.05 | 0.65 | Goldsmith (1960); Sondergaard, Chaney & Brennen (1990) |
| **Rubber (Natural/Solid)** | 0.05 | 0.49 | 0.82 | 0.06 | 0.50 | Cross (1999); Falcon et al. (1998); Goldsmith (1960) |
| **Soil (Packed Loam)** | 0.03 | 0.35 | 0.18 | 0.22 | 0.05 | Pfeiffer & Bowen (1989) (soil $e_n \in [0.10, 0.30]$); Wong (2008) |

#### Resulting Pair Values at Standard Impact Speeds (Computed via Energetic Compliance Mixing)
| Material Pair | $e(1.0\text{ m/s})$ | $e(4.43\text{ m/s})$ (1 m drop) | $e(14.0\text{ m/s})$ (10 m drop) | $e(100\text{ m/s})$ | Measured Handbook Range ($1\text{–}5\text{ m/s}$) |
|---|---:|---:|---:|---:|---|
| **Steel–Steel** | 0.800 | **0.640** ($H_1 = 0.41\text{ m}$) | 0.538 | 0.401 | 0.55–0.85 (Goldsmith 1960; Stronge 2000) |
| **Steel–Concrete** | 0.532 | **0.410** ($H_1 = 0.17\text{ m}$) | 0.335 | 0.236 | 0.35–0.55 (Goldsmith 1960; ASTM C805) |
| **Rubber–Asphalt** | 0.816 | **0.744** ($H_1 = 0.55\text{ m}$) | 0.692 | 0.614 | 0.65–0.85 (Cross 1999; Goldsmith 1960) |
| **Wood–Wood** | 0.520 | **0.410** ($H_1 = 0.17\text{ m}$) | 0.341 | 0.249 | 0.40–0.60 (Goldsmith 1960) |
| **Glass–Steel** | 0.908 | **0.813** ($H_1 = 0.66\text{ m}$) | 0.746 | 0.660 | 0.75–0.92 (Sondergaard et al. 1990) |
| **Steel–Soil** | 0.180 | **0.130** ($H_1 = 0.017\text{ m}$) | 0.101 | 0.065 | 0.10–0.30 (Pfeiffer & Bowen 1989) |

### 1.3 Solver Integration

#### Family A (Reduced-Coordinate PGS & Packed `lone/` Wide-SIMD Soft Step)
1. **Capture pre-impact closing velocity (before warm start):** In `Bundle::refresh` (`lone/bundle.rs`) and `Scene::contact_rows` (`rows.rs`), evaluate $v_{n,k}^- = J_{n,k} v_{\text{free}}$ (from post-free-motion, pre-warm-start velocities) and store it per point (`v_pre_n`). Set a bundle/island bitflag `has_impact |= (v_pre_n < -v_dead)`.
2. **Fix the relax-pass mid-air braking bug (`solve.rs:318-326`, `lone/solve.rs:247-261`):** In the relax pass (`bias == false`), **remove** the `if c > 0.0 { c / h }` branch. Only solve normal and friction rows where the post-position-integration separation satisfies $s_1 \le \epsilon_{\text{touch}}$ ($\epsilon_{\text{touch}} = 10^{-5}\text{ m}$). Open speculative gaps ($s_1 > \epsilon_{\text{touch}}$) are skipped completely in relax and restitution.
3. **Symmetric multi-point normal solve during biased & relax passes:** On flat face-on-face drops (2–4 corners), sequential PGS breaks corner symmetry and imparts up to $2.8\text{–}15^\circ$ of spurious tilt (`proto1` Test 1C). Use a small $k \times k$ ($k \le 4$) regularized Cholesky/LCP normal block solve per manifold (Box2D `b2BlockSolver` generalized to $k \le 4$, with $10^{-10}$ diagonal regularization for coplanar 4-corner redundancy) during the biased, relax, and restitution passes.
4. **Post-relax rigid restitution pass (`Stage::Restitution { colour }` inside the existing `Blocks::run` broadcast):**
   - **Skip entirely** if `!has_impact` (zero cost on 99.5% of bundles in resting piles).
   - For each touching point ($s_1 \le \epsilon_{\text{touch}}$) that actually compressed ($\lambda_{n,k}^{\text{comp}} > 0$) with $v_{n,k}^- < -v_{\text{dead}}$:
     - Compute $e_k = e_{\text{eff}}(-v_{n,k}^-)$ and target $v_{\text{target},k} = -e_k v_{n,k}^-$.
     - Solve normal-only rigid impulses $\Delta\lambda_{r,k}$ (friction frozen so restitution cannot inject tangential energy) via the $k \times k$ manifold normal block, subject to **Poisson's bound** $0 \le \Delta\lambda_{r,k} \le e_k \lambda_{n,k}^{\text{comp}}$.
     - **Energetic non-gain guard (Stronge 1990, 2000):** For eccentric oblique impacts with friction, check the pair's kinetic energy $T_{\text{pair}}(v^+) \le T_{\text{pair}}(v^-)$; if exceeded, scale $\Delta\boldsymbol{\lambda}_r$ down analytically along the quadratic energy root so $T^+ \le T^-$ unconditionally (eliminates Stronge's paradox!).
5. **Warm-start vs structural-load separation:**
   - **Structural stress (`record_impulses`, `substep.rs:170`):** Record $\lambda_{\text{total}} = \lambda_n^{\text{comp}} + \Delta\lambda_r$ so weld/member stresses see the real $(1 + e)$ impact peak (`docs/fidelity.md`).
   - **Warm-start storage (`store_impulses`, `lone_store`):** **Never** store $\Delta\lambda_r$ in `p.lambda_n`. When $\Delta\lambda_r > 0$, zero `p.lambda_n = 0.0` (the bodies are detaching) so the next substep does not receive a phantom repulsive warm start.

#### Family B (Maximal-Coordinate Direct Sparse $LDL^T$ + Implicit TR-BDF2 / BDF2)
- Loose-only manifolds run in the shared `lone/` solver identically to Family A.
- For articulated islands solved by sparse direct $LDL^T$:
  1. On any substep with at least one impacting contact ($v_n^- < -v_{\text{dead}}$), use 1-step Backward Euler / Moreau–Jean (as already recommended in `architecture-review.md` §2 Risk 2) for compression ($e = 0$) and position update.
  2. Immediately after the compression step, **reuse the already-factored sparse KKT $LDL^T$** (keeping all active bilateral joints, gear couplings, and closed loops rigid while placing impacting contact normals as active velocity rows with RHS $v_{\text{target}} = -e_{\text{eff}}(-v_n^-) v_n^-$) and run **one back-substitution** (plus 1–2 active-set drop checks if any contact wants $\Delta\lambda_r < 0$), subject to the same Poisson/energetic cap $\Delta\lambda_r \le e \lambda_c$ and warm-start zeroing.
  3. Because bilateral joints stay inside the same $LDL^T$ solve, an articulated boom or wheeled bogie rebounds **compatibly through all its pins and gears** with $< 10^{-14}\text{ m}$ joint error (`proto1` Test 1E).

### 1.4 Verification Tests (`contact-model/proto1_restitution.py`)
All tests run at 240 Hz ($h = 1/240\text{ s}$):
- **Test 1A (Mid-air braking audit vs fixed restitution, 1.0 m steel–steel sphere drop):**
  - Baseline today (30 Hz, $\zeta=10$, no restitution): $H_1 = 0.0000\text{ m}$.
  - Unfixed relax speculative bug + restitution: $H_1 = 0.0836\text{ m}$ (mid-air braking destroys 80% of rebound).
  - Fixed relax + post-relax restitution pass: **$H_1 = 0.4135\text{ m}$ vs hand value $e^2 H_0 = 0.4095\text{ m}$ ($0.97\%$ error)**; settles completely to $|v| = 3.5 \times 10^{-18}\text{ m/s}$ with zero jitter.
- **Test 1B (All 6 material pairs, 1.0 m drop):** Steel–steel ($0.4135$ vs $0.4095\text{ m}$, $0.97\%$), steel–concrete ($0.1694$ vs $0.1679\text{ m}$, $0.93\%$), rubber–asphalt ($0.5596$ vs $0.5537\text{ m}$, $1.07\%$), wood–wood ($0.1696$ vs $0.1680\text{ m}$, $0.95\%$), glass–steel ($0.6683$ vs $0.6614\text{ m}$, $1.05\%$), steel–soil ($0.0170$ vs $0.0169\text{ m}$, $0.88\%$). Acceptance tolerance: $\pm 2.5\%$ of $e_{\text{eff}}(\sqrt{2gH_0})^2 H_0$.
- **Test 1B-vel (Velocity dependence & plastic threshold, steel–steel):** $H_0 = 0.4\text{ mm}$ ($v = 0.09\text{ m/s} < v_{\text{dead}}$) $\implies e_{\text{meas}} = 0.000$ (purely plastic); $H_0 = 0.10\text{ m} \implies e = 0.774$; $H_0 = 1.0\text{ m} \implies e = 0.643$; $H_0 = 10.0\text{ m} \implies e = 0.539$ ($2.903\text{ m}$ vs $2.899\text{ m}$, $0.13\%$ error).
- **Test 1C (Flat multi-corner steel cube drop, 1.0 m):** With exact $2\times 2$ manifold normal block solve: **$H_1 = 0.4135\text{ m}$ ($0.97\%$ error), `max_tilt = 0.00e+00 deg`** (vs $2.85\text{–}15.1^\circ$ spurious tilt under sequential PGS!).
- **Test 1D (Stronge paradox energy-conservation sweep):** Over 1,800+ oblique frictional impact states on a slender steel rod ($1.0 \times 0.04\text{ m}, \mu = 0.9, e = 0.9$), coupled Newton restitution gains up to **$+26.07\%$ kinetic energy**; our Poisson + energetic-capped post-relax pass has $\max \Delta E / E = -0.064\% \le 0$ (**strictly dissipative**). Also passes Kinetic's `#60` tumbling bar geometry ($\Delta E/E \le -0.71\%$).
- **Test 1E (Family B hinged rod impact against floor):** Pin residual velocity $(0.0, -1.11 \times 10^{-15})\text{ m/s}$, tip rebound $3.900000\text{ m/s}$ vs exact $3.900000\text{ m/s}$, total impulse $33.000000\text{ N}\cdot\text{s}$ vs exact $33.000000\text{ N}\cdot\text{s}$.

### 1.5 Risks
- **Substep-rate dependence of the deadband:** At 60 Hz multirate islands (`architecture-review.md` §2 Alt. 5), $2gh = 0.327\text{ m/s}$, raising $v_{\text{dead}}$ above $0.10\text{ m/s}$ and suppressing micro-hops under $5\text{ mm}$. *Mitigation:* promote any island undergoing an impact with $|v_n^-| > 0.15\text{ m/s}$ to 240 Hz for 4 frames (already standard in multirate event refinement).
- **Simultaneous Newton's-cradle multi-body chains:** Single-pass PGS restitution in `lone/` transfers momentum imperfectly across 5 touching steel spheres simultaneously; Family B direct $LDL^T$ handles Newton's cradle exactly in 1 solve. *Mitigation:* run 2 colour sweeps of `Stage::Restitution` when `impact_count > 0` in `lone/` (negligible cost since impacts are sparse).

---

## 2. Friction

### 2.1 Model

#### Static & Kinetic Coulomb with Substep-Frozen Convexity
Each material pair provides both a **static friction coefficient** $\mu_s$ and a **kinetic (sliding) friction coefficient** $\mu_k \le \mu_s$, modified by the surface weather/film state (`Dry`, `Wet`, `Oiled`, `Snowy`, `Icy` per `docs/fidelity.md`).

**Critical multi-point PGS stability rule (discovered in `proto4` Test 4B):** Never switch a contact point from $\mu_s$ to $\mu_k$ inside the inner PGS iteration when an intermediate trial impulse exceeds $\mu_s \lambda_n$. On a multi-pad vehicle parked on a steep hill ($\mu_k < \tan\theta < \mu_s$), whichever corner is visited first in PGS momentarily sees the full chassis weight, trips $\mu_s \to \mu_k$, dumps load onto the next corner, and triggers a **domino runaway slide** ($252\text{ m}$ slide in `proto4` even with $29\%$ static margin!).

Instead, select each point's effective cone scale **once per substep** from its **start-of-substep, pre-gravity relative tangential slip speed** $v_{t,\text{start}} = \|J_t v_{\text{start}}\|_2$ (never post-gravity $v_{\text{free}}$, because gravity alone creates $g h \sin 30^\circ = 0.020\text{ m/s}$ on a stationary body at 240 Hz — `proto2` Catch #2!):
$$\mu_{\text{eff}}(v_{t,\text{start}}) = \begin{cases} \mu_s, & v_{t,\text{start}} \le v_{\text{stick}} \\ \mu_k + (\mu_s - \mu_k)\exp\!\left(-\left(\dfrac{v_{t,\text{start}} - v_{\text{stick}}}{v_{\text{stribeck}}}\right)^2\right), & v_{t,\text{start}} > v_{\text{stick}} \end{cases}$$
with $v_{\text{stick}} = 0.01\text{ m/s}$ and $v_{\text{stribeck}} = 0.03\text{ m/s}$ (or binary drop at $v_{\text{stick}}$ when exact sharp Coulomb breakaway is desired; smooth Stribeck also eliminates chattering at the breakaway threshold). Because $\mu_{\text{eff}}$ is fixed throughout the substep, the substep friction problem is **strictly convex** for both PGS and semismooth Newton.

#### Exact Isotropic & Anisotropic Elliptic Friction Cone (Maximum Dissipation)
Today's 4-sided box cone (`solve.rs:240`, `lone/solve.rs:136`) clamps $|\lambda_{t1}| \le \mu \lambda_n$ and $|\lambda_{t2}| \le \mu \lambda_n$ independently, inflating friction by **$\sqrt{2} = +41.4\%$** along $45^\circ$ diagonals, shortening stopping distance by **$-29.9\%$**, and curving straight sliding paths sideways by up to **$19.5^\circ$** (`proto2` Test 2A).

Replace it with the exact **elliptic second-order cone** in the contact tangent frame $(\mathbf{t}_1, \mathbf{t}_2)$ (Zmitrowicz 1989; Goyal, Ruina & Papadopoulos 1991; Moreau 1974):
$$\mathcal{C}(\lambda_n) = \left\{ (\lambda_{t1}, \lambda_{t2}) \in \mathbb{R}^2 \;:\; \left(\frac{\lambda_{t1}}{\mu_1 \lambda_n}\right)^2 + \left(\frac{\lambda_{t2}}{\mu_2 \lambda_n}\right)^2 \le 1 \right\}$$
- **Isotropic case ($\mu_1 = \mu_2 = \mu_{\text{eff}}$):** Exact circular cone $\|\boldsymbol{\lambda}_t\|_2 \le \mu_{\text{eff}} \lambda_n$. Align $\mathbf{t}_1$ with pre-solve slip direction $\hat{\mathbf{v}}_t^-$ when $\|\mathbf{v}_t^-\| > 10^{-6}\text{ m/s}$, falling back to a branch-free deterministic orthonormal basis (Duff et al. 2017) when resting.
- **Anisotropic case ($\mu_1 \ne \mu_2$, e.g., grousered rigid pads, steel skis/runners, grooved rails/plates):** Each anisotropic material/part specifies a body-local principal axis $\mathbf{a}$ and ratio $(\mu_1, \mu_2)$. Project $\mathbf{a}$ onto the tangent plane to form $\mathbf{t}_1 = \operatorname{normalize}(\mathbf{a} - (\mathbf{a}\cdot\mathbf{n})\mathbf{n})$, $\mathbf{t}_2 = \mathbf{n} \times \mathbf{t}_1$.
- **Exact orthogonal projection (NOT naive radial scaling!):** Naive radial scaling shrinks both axes equally and violates Moreau's Principle of Maximum Dissipation, causing $50\text{ cm}$ of spurious sideways slip on an anisotropic ski (`proto2` Test 2C). Instead, project the unconstrained trial impulse $\mathbf{y} = (\lambda_{t1}^{\text{trial}}, \lambda_{t2}^{\text{trial}})$ orthogonally onto $\mathcal{C}$ in the inverse-mass (Delassus) metric (or scaled Euclidean coordinates $\tilde{y}_i = y_i \sqrt{g_{ii}}$):
  - If $\mu_1 = \mu_2$ (99% of contacts): 1-step radial Euclidean projection $\boldsymbol{\lambda}_t = \mathbf{y} \cdot (\mu \lambda_n / \|\mathbf{y}\|_2)$ (exact when $g_{11} \approx g_{22}$).
  - If $\mu_1 \ne \mu_2$: solve the strictly decreasing convex 1D scalar equation for Lagrange multiplier $\tau > 0$:
    $$\left(\frac{r_1 y_1}{r_1^2 + \tau}\right)^2 + \left(\frac{r_2 y_2}{r_2^2 + \tau}\right)^2 = 1, \qquad r_i = \mu_i \lambda_n, \qquad \lambda_{ti} = \frac{r_i^2 y_i}{r_i^2 + \tau}$$
    Converges to $10^{-14}$ in **5–8 safeguarded Newton iterations** (~35 FLOPs, strictly deterministic, runs only on anisotropic contacts).

#### Rolling Resistance (Curved Contacts Only)
Hysteretic and micro-indentation asymmetry shifts the normal pressure resultant forward by eccentricity $e_{\text{roll}} = c_{\text{rr}} R_{\text{eff}}$, generating a pure resisting torque opposing rolling angular velocity (Johnson 1985, Ch. 8; Greenwood, Minshall & Tabor 1961; Wong 2008, Ch. 1):
$$J_{\text{roll}} v = (\boldsymbol{\omega}_b - \boldsymbol{\omega}_a) \cdot \mathbf{t}_k = 0, \qquad \|\boldsymbol{\lambda}_{\text{roll}}\|_2 \le c_{\text{rr}}\, R_{\text{eff}}\, \Lambda_n, \qquad \Lambda_n = \sum_{p \in \text{manifold}} \lambda_{n,p}$$
where $R_{\text{eff}} = (R_a^{-1} + R_b^{-1})^{-1}$ is the effective radius of curvature along the rolling direction.

**Zero double-counting activation rule:** A multi-point flat box face already resists rolling/tipping via its distributed normal contact points. Enable rolling resistance **only** about tangent axes $\mathbf{t}_k$ along which the manifold has **zero orthogonal geometric spread** ($w_\perp = \max_p (\mathbf{r}_p - \bar{\mathbf{r}})\cdot(\mathbf{n} \times \mathbf{t}_k) < 10^{-3} R_{\text{eff}}$):
- **Sphere / capsule cap (1 point):** 2D isotropic angular rolling cone in the tangent plane.
- **Cylinder / capsule barrel on its side (2 collinear points along axis $\mathbf{a}$):** 1D rolling resistance strictly about $\mathbf{a}$; zero extra torque about the pitching axis.
- **Box face / flat cylinder end (3–4 coplanar points):** 0 rolling rows (fast-path skipped).

#### Torsional (Spin) Friction over a Contact Patch & Contensou Coupling
Single-point curved contacts (spheres, capsule tips, rounded corners) produce **zero** torque about the contact normal $\mathbf{n}$ from point forces alone, allowing spinning spheres to spin forever. Over a circular Hertzian contact patch of radius $a$ under normal load $F_n = \lambda_n / h$, integrating Coulomb shear $\mu\, p(r)\, r\, dA$ with $p(r) = \frac{3 F_n}{2\pi a^2}\sqrt{1 - (r/a)^2}$ gives the exact pure-spin torsional torque limit (Johnson 1985, §7.4; Howe & Cutkosky 1996, eq. 3; Leine & Glocker 2003):
$$M_{n,\max}^{\text{Hertz}} = \frac{3\pi}{16}\,\mu_{\text{eff}}\, a\, F_n = \mu_{\text{eff}}\, r_{\text{spin}}\, F_n, \qquad a = \left(\frac{3 F_n R_{\text{eff}}}{4 E^*}\right)^{1/3}, \qquad r_{\text{spin}} = \frac{3\pi}{16}\, a \approx 0.589\, a$$
Active **only on single-point manifolds** (multi-point manifolds already generate normal-axis spin torque through their spaced tangential impulses $\sum_p (\mathbf{r}_p - \bar{\mathbf{r}}) \times \boldsymbol{\lambda}_{t,p} \cdot \mathbf{n}$).

When a single-point contact simultaneously translates and spins, linear traction and torsional moment share the same local shear stress ceiling (Contensou 1963; Howe & Cutkosky 1996). We couple them via the **3D ellipsoidal limit surface** (within 3% of the exact elliptic-integral limit surface):
$$\left(\frac{\lambda_{t1}}{\mu_1 \lambda_n}\right)^2 + \left(\frac{\lambda_{t2}}{\mu_2 \lambda_n}\right)^2 + \left(\frac{\lambda_{\text{spin}}}{\mu_{\text{eff}}\, r_{\text{spin}}\, \lambda_n}\right)^2 \le 1$$
projected in the inverse-inertia metric $G^{1/2}$ using the same 1D safeguarded Newton ellipsoid projection (`proto2` Test 2E).

### 2.2 Parameters and Cited Sources

#### Measured Static ($\mu_s$) and Kinetic ($\mu_k$) Friction Pair Table (Dry Baseline)
| Material Pair | $\mu_s$ (Dry) | $\mu_k$ (Dry) | Wet Scale $(\times\mu)$ | Icy Scale $(\times\mu)$ | Primary Sources |
|---|---:|---:|---:|---:|---|
| **Steel–Steel (structural S355)** | 0.65 | 0.48 | 0.55 (oiled: 0.20) | 0.05 | Blau (2008), App. A; Rabinowicz (1995); ASM Handbook Vol. 18 |
| **Steel–Concrete** | 0.57 | 0.45 | 0.85 | 0.12 | Rabbat & Russell (1985), *PCI Journal* (dry $\mu_s=0.57$, wet $0.50$) |
| **Steel–Aluminium** | 0.61 | 0.47 | 0.60 | 0.06 | ASM Handbook Vol. 18; Rabinowicz (1995) |
| **Rubber–Asphalt (bulk block)** | 0.90 | 0.75 | 0.65 | 0.17 | Wong (2008), Table 1.2; Gillespie (1992) (tyres separate) |
| **Rubber–Concrete (bulk block)** | 0.85 | 0.70 | 0.60 | 0.18 | Blau (2008); Engineering ToolBox |
| **Wood–Wood (parallel grain)** | 0.45 | 0.30 | 0.50 | 0.15 | Wood Handbook FPL-GTR-190; Blau (2008) |
| **Wood–Concrete** | 0.62 | 0.48 | 0.75 | 0.15 | Blau (2008); ACI friction tables |
| **Wood–Steel** | 0.50 | 0.35 | 0.55 | 0.10 | Blau (2008); Bowden & Tabor (1950) |
| **Glass–Glass (clean)** | 0.94 | 0.40 | 0.45 | 0.08 | Bowden & Tabor (1950); Blau (2008) |
| **Glass–Steel** | 0.60 | 0.35 | 0.50 | 0.06 | Blau (2008); Rabinowicz (1995) |
| **Steel–Soil (packed loam fallback)** | 0.50 | 0.38 | 0.60 | 0.15 | Wong (2008), Ch. 2 (interface angle $\delta \approx 21\text{–}27^\circ$) |

*Fallback mixing rule for unlisted pairs:* geometric mean $\mu_{s,ab} = \sqrt{\mu_{s,a}\mu_{s,b}}$, $\mu_{k,ab} = \sqrt{\mu_{k,a}\mu_{k,b}}$ (preserving Kinetic's existing convention in `narrow.rs:131`, now with separate static/kinetic channels). *Weather/surface states:* `Dry = 1.0`, `Wet`, `Oiled`, `Snowy`, `Icy` multipliers from Bowden & Hughes (1939) and Wong (2008).

#### Measured Rolling Resistance Coefficients ($c_{\text{rr}}$)
| Curved Contact Pair | $c_{\text{rr}}$ | Typical $e_{\text{roll}}$ ($R=0.3\text{ m}$) | Primary Sources |
|---|---:|---:|---|
| **Steel wheel / roller on steel rail** | 0.0015 | 0.45 mm | Marks' Handbook (11th ed.); Wong (2008), Table 1.7 ($0.001\text{–}0.002$) |
| **Steel roller / ball on concrete** | 0.0070 | 2.1 mm | Marks' Handbook; Johnson (1985), Ch. 8 |
| **Solid rubber wheel / roller on concrete/asphalt** | 0.0200 | 6.0 mm | Greenwood, Minshall & Tabor (1961); Wong (2008) |
| **Wood cylinder / log on concrete or wood** | 0.0150 | 4.5 mm | Marks' Handbook; Tabor (1955) |
| **Glass marble on steel / glass** | 0.0008 | 0.04 mm ($R=5\text{ cm}$) | Johnson (1985), §8.5 |
| **Steel cylinder on packed soil (rigid fallback)** | 0.0600 | 18 mm | Wong (2008), Table 1.7 (firm earth $0.04\text{–}0.08$; deformable uses Bekker) |

### 2.3 Solver Integration: Polyhedral vs Exact Cone in Both Families

**Why polyhedral friction cones are rejected for BOTH families:** An 8-sided friction pyramid (Stewart & Trinkle 1996; Anitescu & Potra 1997) still incurs $\sec(\pi/8) - 1 = 8.2\%$ directional error while quadrupling the number of scalar inequality variables per point (inflating memory, Delassus blocks, and active-set combinatorics). Exact second-order cone (SOC) methods are simultaneously **more accurate (0.0% directional error), smaller in memory, and faster**:

- **Family A (Reduced-Coordinate PGS & Wide-SIMD `lone/`):**
  - Replace the two independent scalar clamps (`friction_row` called twice in `lone/solve.rs:217-218` and `solve.rs:232-241`) with a **coupled 2-component tangent update** + exact cone projection:
    - Form the 2D unconstrained update $\mathbf{y} = \boldsymbol{\lambda}_t - M_t \mathbf{v}_t$ (using either diagonal masses $[m_{t1}, m_{t2}]$ or the exact $2\times 2$ Delassus inverse $G_{tt}^{-1}$ for eccentric slender bodies — 4 floats per point).
    - Project $\mathbf{y}$ onto the circular cone (isotropic fast path: 2 muls, 1 add, 1 `sqrt`, 1 div, 1 select across all 4 SIMD lanes in `lone/wide.rs`) or elliptic cone (`project_ellipse` 1D Newton, anisotropic path).
  - For curved manifolds (`has_rolling` / `has_spin` bitflags): append 1–2 angular-only rows **at the manifold level** (not per point!), with single-point spin coupled into the 3D Contensou ellipsoid.
- **Family B (Maximal-Coordinate Direct Sparse $LDL^T$ + Implicit DAE):**
  - Use **Alart–Curnier / proximal semismooth Newton** directly on the exact 2D/3D second-order cone (Macklin et al. 2019; Daviet 2020; Todorov 2014; Acary & Brogliato 2008):
    - **Ground / static contacts (folded directly into body $i$'s $6\times 6$ block $\tilde{M}_i$, zero extra KKT rows):**
      - Sticking ($\|\mathbf{z}\| \le \mu \lambda_n$): add symmetric $2\times 2$ tangent stiffness $J_t^T \Sigma_t^{-1} J_t$ to $\tilde{M}_i$.
      - Sliding ($\|\mathbf{z}\| > \mu \lambda_n$): add the exact symmetric positive-semidefinite **rank-1 cone-boundary Fréchet derivative** $\frac{\mu \lambda_n}{\|\mathbf{z}\|} J_t^T (I_2 - \hat{\mathbf{z}}\hat{\mathbf{z}}^T) J_t$ to $\tilde{M}_i$. This keeps $\tilde{M}_i$ strictly **symmetric positive definite** for $LDL^T$ while giving quadratic Newton convergence (**5 iterations to $8.88 \times 10^{-16}$** in `proto2` Test 2F)!
    - **Body-to-body articulated contacts:** Solve in the sparse KKT via the same Alart–Curnier proximal residual, symmetrizing the Newton Jacobian by lagging the tiny normal-to-tangent cone-radius coupling $\partial(\mu \lambda_n)/\partial \lambda_n$ across outer Newton iterations (standard in Todorov 2014 and Tasora & Anitescu 2011; preserves symmetric $LDL^T$ factorization).
    - **Rolling & spin rows:** Fold identically as angular-only $J_{\text{ang}}^T \Sigma_{\text{ang}}^{-1} J_{\text{ang}}$ terms into the body's $3\times 3$ rotational diagonal block of $\tilde{M}_i$.

### 2.4 Verification Tests (`contact-model/proto2_friction_rolling_spin.py`)
- **Test 2A (Sliding isotropy, $3.0\text{ m/s}$ on flat concrete $\mu_k = 0.48$, hand value $d = v_0^2/(2\mu_k g) = 0.9560\text{ m}$):**
  - Today's 4-sided box cone: $0^\circ \to 0.9497\text{ m}$ ($-0.65\%$); $15^\circ \to 0.8881\text{ m}$ ($-7.10\%$, **$16.9\text{ cm}$ lateral curve!**); $30^\circ \to 0.7497\text{ m}$ ($-21.58\%$, $15.2\text{ cm}$ curve); $45^\circ \to 0.6697\text{ m}$ (**$-29.94\%$ error!**).
  - Exact 2D cone: **$0.9497\text{ m}$ ($-0.65\%$ substep quantization floor) and $0.00000\text{ m}$ lateral drift at ALL angles $0^\circ, 15^\circ, 30^\circ, 45^\circ$**.
- **Test 2B (Static/kinetic ramp breakaway, steel–steel $\mu_s = 0.65, \mu_k = 0.48$ on $30^\circ$ slope, $\tan 30^\circ = 0.5774$):**
  - Released at rest: displacement **$0.00 \times 10^0\text{ m}$**, $v = 0.00\text{ m/s}$ over $5.0\text{ s}$ (holds!).
  - Nudged past breakaway ($v_0 = 0.05\text{ m/s}$): accelerates to $v(1\text{ s}) = \mathbf{0.8768\text{ m/s}}$ vs hand value $v_0 + g(\sin 30^\circ - 0.48\cos 30^\circ)\cdot 1 = \mathbf{0.8768\text{ m/s}}$ (**$0.00\%$ error**).
- **Test 2C (Anisotropic skid $\mu_1 = 0.15, \mu_2 = 0.90$ on $20^\circ$ slope at $45^\circ$ yaw):**
  - Naive radial scaling: $3.72\%$ longitudinal error and **$50.1\text{ cm}$** spurious lateral slip.
  - Exact orthogonal ellipse projection: **$v_1(1\text{ s}) = 1.0446\text{ m/s}$ vs exact $1.0471\text{ m/s}$ ($0.24\%$ error)**, reproducing the exact theoretical cross-slope ellipse-normal ratio $v_2/v_1 = (\mu_1/\mu_2)^2 (f_2/f_1) \approx 0.05$ ($2.21\text{ cm}$).
- **Test 2D (Rolling resistance down slope, hand value $a = \frac{g(\sin\theta - c_{\text{rr}}\cos\theta)}{1 + I/(mR^2)}$):**
  - Solid steel sphere ($I = \frac{2}{5}mR^2, c_{\text{rr}} = 0.0015$) on $5^\circ$ slope: $v(2\text{ s}) = \mathbf{1.20007\text{ m/s}}$ vs exact **$1.20007\text{ m/s}$ ($0.00\%$ error)**.
  - Solid rubber cylinder ($I = \frac{1}{2}mR^2, c_{\text{rr}} = 0.020$) on $5^\circ$ slope: $v(2\text{ s}) = \mathbf{0.87909\text{ m/s}}$ vs exact **$0.87909\text{ m/s}$ ($0.00\%$ error)**.
  - Same rubber cylinder on $0.5^\circ$ slope ($\tan 0.5^\circ = 0.0087 < 0.020$): **holds parked** ($x = -0.04\text{ mm}$, $v = 7\times 10^{-5}\text{ m/s}$).
- **Test 2E (Torsional Hertz-patch spin + Contensou coupling, $\omega_0 = 20\text{ rad/s}$ on concrete):**
  - Rubber ball ($10\text{ kg}, a_{\text{Hertz}} = 5.353\text{ mm}, M_{\max} = 0.2168\text{ N}\cdot\text{m}$): pure spin stops at **$6.938\text{ s}$ vs exact $6.937\text{ s}$ ($0.01\%$ error)**; simultaneously sliding at $5\text{ m/s}$ extends spin-down to **$7.621\text{ s}$** (real Contensou coupling!).
  - Steel ball ($10\text{ kg}, a_{\text{Hertz}} = 0.552\text{ mm}, M_{\max} = 0.0142\text{ N}\cdot\text{m}$): spins $18\times$ longer ($t_{\text{stop}} = 25.0\text{ s}$), matching real steel-on-concrete behavior.
- **Test 2F (Family B Alart–Curnier semismooth Newton):** Converges in **5 iterations** to residual **$8.88 \times 10^{-16}$**, exact friction-velocity anti-alignment error **$8.88 \times 10^{-16}$**, $\|\boldsymbol{\lambda}_t\|/(\mu\lambda_n) = 1.000000000000$.

### 2.5 Risks
- **Unphysical spin-up from mismatched `r_spin` on extreme loads:** Under huge impact spikes ($F_n = \lambda_n/h \gg mg$), $a_{\text{Hertz}} = (3 F_n R / (4 E^*))^{1/3}$ can exceed the body's radius $R$ on ultra-soft materials. *Mitigation:* clamp $a_{\text{Hertz}} \le 0.5\, R_{\text{eff}}$.
- **Anisotropic contact between two differently oriented anisotropic surfaces:** When both shapes carry distinct anisotropic axes, define the combined $2\times 2$ friction tensor in the tangent plane as the geometric/harmonic average of the two $2\times 2$ symmetric positive-definite matrices and extract its principal axes via closed-form 2×2 symmetric eigendecomposition (deterministic, ~20 FLOPs).

---

## 3. Contact Softness

### 3.1 Real Material Stiffness vs Fixed 30 Hz: Quantitative Analysis

For curved surfaces, Hertz theory (Johnson 1985, eq. 4.23) gives nonlinear stiffness $F_n = \frac{4}{3} E^* \sqrt{R_{\text{eff}}}\,\delta^{3/2}$ and tangent stiffness $k_{\text{Hertz}} = (6 E^{*2} R_{\text{eff}} F_n)^{1/3}$, where $E^{*-1} = (1-\nu_1^2)/E_1 + (1-\nu_2^2)/E_2$. For flat contact patches of area $A$ (equivalent punch radius $a = \sqrt{A/\pi}$) on a half-space in series with bulk axial compression of thickness $H_1$, Boussinesq punch theory (Johnson 1985, eq. 3.45) gives:
$$k_{\text{flat}} = \left(\frac{1}{2 E^* a} + \frac{H_1}{E_1 A} + \frac{H_2}{E_2 A}\right)^{-1}$$

Computing exact $k$, static deflection $\delta_{\text{eq}}$, and natural contact frequency $f_n = \frac{1}{2\pi}\sqrt{k/m_{\text{eff}}}$ across Kinetic's real material and part-size envelope (`crates/kn-body/src/material.rs`, `crates/kn-physics/src/limits.rs`, verified in `proto3_contact_softness.py` Test 3A):

| Real Contact Case | Law | $k_{\text{phys}}$ (N/m) | Static $\delta_{\text{eq}}$ (mm) | Natural $f_n$ (Hz) | Regime at 240 Hz (Nyquist 120 Hz) |
|---|---|---:|---:|---:|---|
| 5 mm steel ball on steel | Hertz | $1.00 \times 10^6$ | $0.00001$ | **7,046 Hz** | $59\times$ above Nyquist (rigid) |
| 10 mm steel ball on steel | Hertz | $2.52 \times 10^6$ | $0.00002$ | **3,945 Hz** | $33\times$ above Nyquist (rigid) |
| 0.1 m steel cube on steel | Flat | $8.04 \times 10^9$ | $0.00001$ | **5,093 Hz** | $42\times$ above Nyquist (rigid) |
| 1.0 m wood crate on concrete | Flat | $4.94 \times 10^9$ | $0.00089$ | **528 Hz** | $4.4\times$ above Nyquist (rigid) |
| 1.0 m steel block on concrete | Flat | $2.91 \times 10^{10}$ | $0.00265$ | **306 Hz** | $2.6\times$ above Nyquist (rigid) |
| 0.2 m rubber block on steel | Flat | $5.98 \times 10^6$ | $0.01221$ | **143 Hz** | $1.2\times$ above Nyquist (rigid) |
| 0.35 m steel wheel on steel rail (10 t) | Hertz | $8.82 \times 10^8$ | $0.04171$ | **94.5 Hz** | Above PGS ceiling (rigid) |
| **0.30 m rubber ball on concrete** | Hertz | $2.00 \times 10^6$ | **0.773** | **21.9 Hz** | **Resolved physically ($< 60\text{ Hz}$)** |
| **0.35 m soft rubber wheel (500 kg)** | Hertz | $1.21 \times 10^6$ | **6.067** | **7.8 Hz** | **Resolved physically ($< 60\text{ Hz}$)** |
| **10 t crane on 0.3 m rubber pad** | Flat | $5.35 \times 10^6$ | **4.579** | **7.4 Hz** | **Resolved physically ($< 60\text{ Hz}$)** |
| **50 t crane on 0.5 m soil pad** | Flat | $1.29 \times 10^7$ | **9.534** | **5.1 Hz** | **Resolved physically ($< 60\text{ Hz}$)** |

### 3.2 Engineering Decision: Hybrid Material-Derived Compliance with Solver Stability Ceiling

**Should contact compliance come from real materials?** **Yes, conditionally — via a clamped material-frequency law:**
$$f_{\text{contact}} = \min\!\left(f_{\text{mat}},\; f_{\text{ceil}}\right), \qquad f_{\text{mat}} = \frac{1}{2\pi}\sqrt{\frac{k_{\text{mat}}}{m_{\text{eff}}}}$$

**Why NOT unconstrained material stiffness for steel/concrete/wood?**
1. **Substep cost is prohibitive:** Resolving a $5\text{ mm}$ steel impact ($f_n = 7\text{–}15\text{ kHz}$, contact duration $t_c \approx 25\text{ }\mu\text{s}$) requires $h \le 1/(20 f_n) \approx 5\text{ }\mu\text{s}$ (**200 kHz** — $800\times$ more substeps than 240 Hz).
2. **Deflections are sub-pixel and sub-micron:** Real steel-on-concrete static indentation is $0.01\text{–}40\text{ }\mu\text{m}$ — physically indistinguishable from rigid at vehicle/machine scales, while elastoplastic impact energy loss is already captured cleanly by Section 1's velocity-dependent restitution.
3. **PGS explodes above $0.25/h = 60\text{ Hz}$ (`proto3` Test 3B-1):** On a 10-box stack at 240 Hz with 2 PGS passes, $f = 120\text{ Hz}$ jitters at $0.22\text{ m/s}$ and $f = 500\text{ Hz}$ blows up into $-75\text{ mm}$ separation at $1.51\text{ m/s}$ (Macklin et al. 2019; Catto 2024).

**Why YES for genuinely compliant contacts ($f_{\text{mat}} < f_{\text{ceil}}$) AND raising $f_{\text{ceil}}$ over today's 30 Hz?**
1. **Heavy loads on soft materials are naturally resolved at 240 Hz:** Rubber bumpers/outrigger pads ($f_{\text{mat}} = 7\text{–}22\text{ Hz}$) and packed-soil rigid fallbacks ($5\text{ Hz}$) have millimeter-scale real deflections and are **strictly more stable** (better conditioned) than $f_{\text{ceil}}$.
2. **Fixes redundant-support load indeterminacy (`SYNTHESIS.md` #59):** A 3- or 4-pad crane or 6-wheeled carrier on compliant rubber pads or ground acquires a **unique, physically exact static load split** (`proto3` Test 3C: `0.0000%` error across 3 redundant pads).
3. **Raising $f_{\text{ceil}}$ from 30 Hz $\to$ 45 Hz (Family A `lone/`) and 60 Hz (Family B direct $LDL^T$):** Under Catto's soft step, single-body static sag is exact: $|c_{\text{eq}}| = g / (2\pi f)^2$ (independent of $h$ and $\zeta$!). Today's $30\text{ Hz}$ gives $0.276\text{ mm}$ per unit weight ($26.1\text{ mm}$ on a 10-box PGS stack; $54.4\text{ mm}$ on a 100:1 pallet-under-block stack). Raising $f_{\text{ceil}}$ to **$45\text{ Hz}$ ($\zeta = 10$)** cuts sag **$2.3\times$** ($11.4\text{ mm}$ on 10-box stack, $23.9\text{ mm}$ on 100:1 stack) with identical stability at 240 Hz! Family B direct $LDL^T$ stays stable to $10^{-16}\text{ m/s}$ even at **$60\text{–}500\text{ Hz}$** ($3.45\text{ mm}$ sag on 10-box stack at 60 Hz; $0.05\text{ mm}$ at 500 Hz).

### 3.3 Parameters and Solver Integration

| Regime | Condition | Frequency $f$ | Damping $\zeta$ | Relax Pass Compliance |
|---|---|---:|---:|---|
| **Rigid ceiling — Family A (`lone/` & reduced PGS)** | $f_{\text{mat}} \ge f_{\text{ceil}}$ | $\min(45\text{ Hz},\; 0.25/h)$ | $10.0$ | Rigid (`Soft::RIGID`, touching only) |
| **Rigid ceiling — Family B (Direct Sparse $LDL^T$)** | $f_{\text{mat}} \ge f_{\text{ceil}}$ | $\min(60\text{ Hz},\; 0.25/h)$ (SPOOK $\tau \approx 2.6h$) | $10.0$ (or SPOOK $d = 1$) | Direct rigid relax solve |
| **Material-compliant (Rubber pads, elastomers, soil)** | $f_{\text{mat}} < f_{\text{ceil}}$ | $f_{\text{mat}} = \frac{1}{2\pi}\sqrt{k_{\text{mat}}/m_{\text{eff}}}$ | $\zeta_{\text{eff}} = \operatorname{lerp}(1.0, 10.0, (f/f_{\text{ceil}})^2) \ge 1.0$ | Keep material compliance $\gamma_{\text{mat}} = (h^2 k_{\text{mat}} + h c_{\text{mat}})^{-1}$, bias $= 0$ |

**Preventing double-bounce on compliant materials:** Keeping $\zeta_{\text{eff}} \ge 1.0$ (critically-to-overdamped) guarantees the normal spring **never rebounds on its own** while preserving exact static indentation $\delta_{\text{eq}} = F_n / k_{\text{mat}}$. Impact rebound is then handled cleanly and exclusively by Section 1's post-relax restitution pass — zero double-counting and zero energy gain.

**Solver integration:**
- **Family A:** Compute `Soft::new(f_contact, zeta_eff, h)` **once per step** per lane in `Bundle::prepare` (storing 3 `Wide` scalars `bias_rate, mass_scale, impulse_scale` per bundle instead of one world global `Soft`), and per manifold in `Part::prepare_row`. **Zero extra FLOPs** in the inner solve passes.
- **Family B:** Fold active ground-contact compliance directly into body $i$'s $6 \times 6$ diagonal block $\tilde{M}_i = M_i + \sum_c J_c^T (h^2 k_c + h c_c) J_c$ (Lacoursière 2007, Ch. 6; `architecture-review.md` §2 Alt. 3), adding zero KKT unknowns and zero fill-in.

### 3.4 Verification Tests (`contact-model/proto3_contact_softness.py`)
- **Test 3A (Physical stiffness & frequency survey):** Verified all 11 material/geometry combinations above; confirms sharp clean separation between structural solids ($95\text{–}7{,}046\text{ Hz}$) and soft heavy contacts ($5\text{–}22\text{ Hz}$).
- **Test 3B-1 (10-box equal stack, 240 Hz sweep):**
  - PGS (2 biased + 1 relax): $30\text{ Hz}$ top sag $26.15\text{ mm}$; **$45\text{ Hz}$ top sag $11.36\text{ mm}$ ($2.3\times$ tighter)**; $60\text{ Hz}$ top sag $6.24\text{ mm}$; $120\text{ Hz}$ jitters ($0.22\text{ m/s}$); $500\text{ Hz}$ explodes ($-75\text{ mm}$, $1.51\text{ m/s}$).
  - Direct $LDL^T$: **$30\text{ Hz} \to 13.12\text{ mm}$, $45\text{ Hz} \to 6.12\text{ mm}$, $60\text{ Hz} \to 3.45\text{ mm}$, $500\text{ Hz} \to 0.050\text{ mm}$, ALL settled to $\sim 10^{-16}\text{ m/s}$**.
- **Test 3B-2 (100:1 mass ratio — 10 kg pallet under 1,000 kg load):** PGS at 30 Hz sags $54.4\text{ mm}$; at 45 Hz sags $23.9\text{ mm}$; Direct $LDL^T$ at 60 Hz sags $6.9\text{ mm}$ and settles to $8.9 \times 10^{-16}\text{ m/s}$.
- **Test 3C (Redundant 3-pad 10 t beam on rubber pads, $k = 10^7\text{ N/m}$, #59):** Static sag **$3.2689\text{ mm}$ vs exact $3.2689\text{ mm}$**; pad loads **`[32688.8, 32688.8, 32688.8] N` vs exact `32688.8 N` (`0.0000%` error)**.

### 3.5 Risks
- **Contact area $A$ estimation for arbitrary convex flat faces:** When Parry emits a 3–4 point polygon manifold, compute $A$ directly as the exact 2D polygon area of the clipped contact points; for a 2-point cylinder edge, use line length $L$ with Hertzian cylinder-on-plane stiffness $k_{\text{cyl}} \approx \frac{\pi}{4} E^* L$ (Johnson 1985, §4.2, eq. 4.46 — nearly linear in load!).
- **High mass ratios ($> 100{:}1$) between loose bodies in `lone/`:** Because $k = (2\pi f_{\text{ceil}})^2 m_{\text{eff}}$ scales with the lighter body's mass $m_{\text{eff}}$, a $10\text{ kg}$ wooden pallet under a $50\text{ t}$ loose block ($5000{:}1$) still sags under fixed $f_{\text{ceil}}$ in PGS. *Mitigation:* detect islands with loose mass ratio $> 20{:}1$ and either promote the small touching group into Family B's direct KKT (`architecture-review.md` §2 Alt. 3) or raise $f_{\text{ceil}}$ to $60\text{ Hz}$ with `PUSHES = 4` on that island.

---

## 4. Resting Stability

### 4.1 Model

#### Stacking Stability (Zero Sway, Zero Bounce, 60 s Hold)
Four mechanisms work together so tall stacks settle quickly and stand indefinitely without jitter:
1. **Symmetric $k \times k$ ($k \le 4$) manifold normal block solve:** Eliminates the corner-order asymmetry that caused both Kinetic's issue #15 box sway and `proto1` Test 1C's flat-drop tilt.
2. **Deterministic 4-point area-maximizing manifold reduction (Ericson 2005; Coumans Bullet; Catto 2024):** Whenever a contact yields $> 4$ points, deterministically keep: (1) deepest penetration point, (2) farthest point from #1, (3) point maximizing signed triangle area with #1–#2, (4) point maximizing quad area with #1–#3, breaking all float ties by canonical `(features, local_a.to_bits())`.
3. **Adaptive island-local pass count (Family A `lone/`):** Keep `PUSHES = 2` default for normal scenes; automatically switch an awake island to `PUSHES = 4` (with alternating forward/backward colour order) when its contact-graph height exceeds 6 or its max touching mass ratio exceeds $10{:}1$ (no fake inertia / no shock propagation, preserving `docs/fidelity.md`). Family B direct $LDL^T$ needs no pass scaling.
4. **Restitution deadband isolation:** Because $v_{\text{dead}} = \max(2gh, 0.10\text{ m/s}) \ge 2 \cdot \text{SLEEP\_SPEED}$, resting stacks have strictly zero restitution triggers after initial landing (`proto4` Test 4A: 0 spurious bounces over 14,000 substeps).

#### Parked Machines on Steep Slopes (Zero Creep Even While Awake)
Kinetic already cancels the exact free-motion gravitational drift $\Delta x_{\text{free}} - h v_{\text{free}} = -\frac{1}{2} g h^2$ inside biased friction rows (`lone/solve.rs:135`, `project.rs:138`). However, `proto4` Test 4B revealed a **second creep mechanism** on multi-pad machines kept awake (e.g., an idling truck or slewing crane on a $25^\circ$ hill): normal–friction lever-arm coupling leaves residual angular velocity after 1 relax pass, ratcheting the vehicle **$+81.0\text{ mm}$ downhill in 60 s**!

**Fix — Persistent Sticking Anchor (Elasto-Plastic Micro-Displacement Return Mapping, Cundall & Strack 1979; Erleben 2004; Macklin et al. 2019):**
- Each `ContactPoint` maintains a sticking anchor pair `stick_a, stick_b` (body-local coordinates) and a 1-bit `was_sticking` flag.
- While sticking, compute tangential anchor error $\mathbf{c}_t = [(\mathbf{x}_b^{\text{stick}} - \mathbf{x}_a^{\text{stick}})\cdot\mathbf{t}_1,\; (\mathbf{x}_b^{\text{stick}} - \mathbf{x}_a^{\text{stick}})\cdot\mathbf{t}_2]$ and fold a clamped position-drift bias into the biased friction pass (zero in the relax pass!):
  $$\mathbf{b}_t = \operatorname{clamp}\!\left(\beta_t\,\mathbf{c}_t,\; -v_{\text{anchor\_max}},\; +v_{\text{anchor\_max}}\right), \qquad \beta_t = \frac{0.25}{h}, \qquad v_{\text{anchor\_max}} = 0.5\text{ m/s}$$
  clamped strictly inside the static friction cone $\|\boldsymbol{\lambda}_t\| \le \mu_s \lambda_n$ (so the anchor can **never** hold a body on a slope steeper than $\arctan\mu_s$!).
- **Hysteresis anchor reset rule:** Reset `stick_a, stick_b` to current `(local_a, local_b)` **only** when the contact genuinely detaches ($s_1 > 1.0\text{ mm}$) or genuinely slides ($\|J_t v\| > v_{\text{stick}} = 0.01\text{ m/s}$) — never on a $10\text{ }\mu\text{m}$ soft-normal micro-fluctuation!
- In Family A `lone/` / PGS, pair the sticking anchor with `RELAX_PASSES = 2` on awake articulated/multi-pad vehicles (cutting 60 s awake slope creep $28\times$ from $81\text{ mm}$ to a **permanently bounded $2.9\text{ mm}$** that does not grow over 600 s). In Family B direct KKT, simultaneous normal + sticking-anchor solution cuts 60 s creep to **$0.0012\text{ mm}$ ($1.2\text{ }\mu\text{m}$)**!

#### Sleeping Interaction Fixes
1. **Radius-scaled angular sleep threshold (`crates/kn-articulation/src/rest.rs:18`):** Replace `v.length() + w.length() >= SLEEP_SPEED` with true surface-speed metric:
   $$\|\mathbf{v}_{\text{com}}\|_2 + \|\boldsymbol{\omega}\|_2 \cdot \operatorname{clamp}(r_{\text{reach}},\; 0.05\text{ m},\; 20.0\text{ m}) \ge v_{\text{sleep}} = 0.05\text{ m/s}$$
   so long crane booms never fall asleep while moving at $0.8\text{ m/s}$ and $5\text{ mm}$ nuts do not stay awake forever.
2. **Touch-gated waking (`crates/kn-physics/src/world/step.rs:148`):** In `wake_touched`, only wake a sleeping tree if a pair actually overlaps ($s_0 \le 0$) or closes within the step ($s_0 + \Delta t \cdot v_n^- \le 0$), preventing falling crates 1.5 cm away from waking adjacent sleeping stacks.
3. **Warm-start preservation across sleep/wake:** Retain sleeping–sleeping manifolds and their `lambda_n, lambda_t_world, stick_a, stick_b` in `ContactSet` (bypassing narrow-phase re-evaluation for sleeping–sleeping pairs via an $O(1)$ copy-through or per-island sleep cache) so newly woken stacks experience **zero 1-frame droop**.
4. **Drive-independent sleeping (`SYNTHESIS.md` Stage 1 #6):** An idle motor/cylinder drive whose net velocity is below $v_{\text{sleep}}$ and whose setpoint has not changed must not hold its island awake forever.

### 4.2 Parameters and Cited Sources
- `SLEEP_SPEED = 0.05 m/s`, `SLEEP_TIME = 0.5 s`, `WAKE_SPEED = 0.10 m/s` (existing `kn-physics` / Box2D v3 / Catto 2024).
- `ANCHOR_BETA = 0.25 / h` ($60\text{ s}^{-1}$ at 240 Hz), `ANCHOR_DETACH_SLOP = 1.0e-3 m`, `v_stick = 0.01 m/s` (Cundall & Strack 1979; Macklin et al. 2019).
- `KEEP_DISTANCE = 0.01 m`, `KEEP_SLACK = 0.002 m` (existing `kn-contact/src/narrow.rs`, Coumans Bullet / Rouwe Jolt 2022).

### 4.3 Solver Integration
- **Family A:** Fold `anchor_bias` directly into `q.drift[1..2]` during `Bundle::refresh` (`lone/bundle.rs:254`) and `Scene::contact_rows` (`rows.rs:204`), requiring **zero extra arithmetic** in the hot inner solve loops! Store `stick_a, stick_b` in `ContactPoint` and update at step end in `lone_store` / `store_impulses`.
- **Family B:** Include `beta_t * c_t` directly in the sticking-contact tangential RHS of the sparse KKT (zero extra rows for folded ground contacts).

### 4.4 Verification Tests (`contact-model/proto4_resting_60s_and_slope.py`)
- **Test 4A (60 s vertical 10-box wooden stack, 14,400 substeps @ 240 Hz, restitution ON):**
  - Lands from $2\text{ mm}$ inter-box gaps and reaches sleep threshold in **$0.713\text{ s}$** (target $< 2.5\text{ s}$).
  - Kept forcibly awake from $2\text{ s}$ to $60\text{ s}$: total vertical drift over $58\text{ s}$ is **$3.17 \times 10^{-6}\text{ mm}$** (3.2 nanometers!), **0 spurious restitution triggers**.
- **Test 4B (60 s parked 5 t crane on $25^\circ$ slope, FORCED AWAKE + $\pm 25\text{ kN}\cdot\text{m}$ cyclic boom slewing torque):**
  - Velocity-only PGS (today): **$+81.00\text{ mm}$ creep** (grows unboundedly at $1.35\text{ mm/s}$!).
  - PGS + persistent sticking anchor ($\beta_t = 0.25/h$) + 2 relax passes: **$+2.90\text{ mm}$ bounded equilibrium** ($28\times$ reduction, stops growing).
  - Family B Direct KKT: **$-0.0012\text{ mm}$ ($1.2\text{ }\mu\text{m}$, $67{,}500\times$ reduction!)**.

### 4.5 Risks
- **Anchor "rubber-band" recoil on sudden slip:** If `stick_a, stick_b` is not reset promptly on slip, stopping a sliding crate could pull it backward. *Mitigation:* resetting `stick_a/b` whenever $\|v_t\| > 0.01\text{ m/s}$ guarantees $\|\mathbf{c}_t\| \le 0.04\text{ mm}$ at slip transition — completely invisible and zero spring-back.
- **Resting stack top-layer velocity residual (`0.5 g h` in PGS):** On a 10-box PGS stack, 1 relax pass leaves $v_{\text{top}} \approx \frac{1}{2}gh = 0.0204\text{ m/s}$ (`proto4` Test 4A), which is safely below `SLEEP_SPEED = 0.05 m/s` at 240 Hz, **but** at 60 Hz $\frac{1}{2}gh = 0.082\text{ m/s} > 0.05\text{ m/s}$ would block sleeping! *Mitigation:* either keep resting stacks at 240 Hz until asleep, or run 2 relax sweeps on tall stacks at 60 Hz (or use Family B direct relax, which leaves $8\times 10^{-17}\text{ m/s}$ at any rate).

---

## 5. Speculative and Continuous Contact (100 m/s Debris & 5 mm Thin Parts)

### 5.1 Model

At Kinetic's design envelope ($v_{\max} = 100\text{ m/s}$, $d_{\min} = 5\text{ mm}$ per `crates/kn-physics/src/limits.rs:22`), a flying splinter moves **$1.667\text{ m}$ per 60 Hz frame** ($333\times$ a $5\text{ mm}$ plate thickness) and **$0.417\text{ m}$ per 240 Hz substep** ($83\times$ thickness).

**Why speculative contacts alone fail at 100 m/s vs 5 mm:**
1. **Stale start-of-step normal / ghost collisions (`proto5` Test 5A):** Speculative contacts evaluate closest features at $t_0$ before motion. For a $5\text{ mm}$ cube flying at $100\text{ m/s}$ at a $15^\circ$ grazing angle into a $5\text{ mm}$ steel plate, the closest point at $t_0$ is the plate's **bottom edge** (normal $(-0.972, -0.237)$, off by $13.7^\circ$!) rather than its front face $(-1, 0)$ — producing ghost deflections or tunneling.
2. **Rotational tunneling:** A spinning $0.24\text{ m} \times 5\text{ mm}$ rod at $\omega = 150\text{ rad/s}$ swings its tip $75\text{ mm}$ ($15\times$ plate thickness) in one 240 Hz substep.
3. **Isotropic broad-phase explosion (`crates/kn-contact/src/broad.rs:270`):** Today's `broad.rs` grows AABBs symmetrically by `speed * dt` ($1.67\text{ m}$ in all 6 directions = $3.3\text{ m}$ cube per flying splinter), generating quadratic false pairs in collapses (`Scene G`).

#### Deterministic Two-Tier Anti-Tunneling Architecture
- **Tier 1 (Default — >99% of bodies): Directional Swept-AABB Broad Phase + Substep-Capped Speculative Contacts**
  - Replace symmetric `speed * dt` AABB inflation in `broad.rs:270` with the **tight directional swept AABB**:
    $$\text{AABB}_{\text{swept}} = \operatorname{hull}\!\big(\text{AABB}(p_0),\; \text{AABB}(p_0 + \mathbf{v}\Delta t)\big) \oplus \Big(0.5\,\text{MARGIN} + \min(\|\boldsymbol{\omega}\|\Delta t\, r_{\text{reach}},\; 2 r_{\text{reach}})\Big)$$
    cutting candidate volume $4\text{–}8\times$ for fast debris.
  - Cap speculative narrow-phase `prediction` at $\text{MARGIN} + \min(v_{\text{rel}} h,\; 0.25\text{ m})$ (using substep $h$, not frame $\Delta t$, for Tier 1 pairs).
  - **Tier 1 validity criterion:** A pair stays in Tier 1 whenever its relative surface displacement per substep is safely below half the thinner body's minimum thickness:
    $$\Delta_{\text{sub},ab} = \big(\|\mathbf{v}_b - \mathbf{v}_a\|_2 + \|\boldsymbol{\omega}_a\|_2 r_a + \|\boldsymbol{\omega}_b\|_2 r_b\big)\, h < 0.5\,\min(d_{\min,a},\; d_{\min,b})$$
    (For 20 cm boxes at 240 Hz, Tier 1 covers up to **$24\text{ m/s}$** with zero CCD overhead; for 5 mm plates, Tier 2 activates automatically above **$0.6\text{ m/s}$**.)

- **Tier 2 (Fast / Thin Deterministic CCD): Bilateral Conservative Advancement TOI + Per-Island Sub-Clamping**
  - Triggered strictly for candidate pairs violating the Tier 1 criterion ($\Delta_{\text{sub},ab} \ge 0.5\min(d_{\min,a}, d_{\min,b})$).
  - **Algorithm (Mirtich 1996, Ch. 2; Catto GDC 2013):**
    1. Run **Parry's `cast_shapes_nonlinear`** (Conservative Advancement, already in `parry3d-f64 0.31` with `enhanced-determinism`; fast-path linear `cast_shapes` when rotational tip speed $< 0.1\|\mathbf{v}_b - \mathbf{v}_a\|$) over $[0, h]$ in parallel across sorted Tier-2 pairs.
    2. Enforce deterministic termination bounds: `MAX_CA_ITERS = 20`, `target_distance = 0.0005 m` ($0.5\text{ mm} = 10\%$ of `SMALLEST_PART`).
    3. **Per-island deterministic TOI sub-clamping (NO global world rollback!):**
       - Group all pairs with a valid hit $t_{\text{hit}} \in [0, h]$ into connected islands via deterministic union-find (sorted by lowest body index). Static bodies do **not** merge islands, so a flying splinter hitting a static wall stays a 1-body island!
       - Within each CCD island, sort hits by the strict total order `(toi.to_bits(), pair.a, pair.b)` and select the earliest $t_{\text{hit}} = \max(\text{toi}_{\min},\; 0.02\, h)$ (time-progress floor prevents Zeno stalls).
       - **CRITICAL MANIFOLD RULE (proven in `proto5` Test 5A):** Advance the CCD island to $t_{\text{hit}}$ and **re-run `parry::contact_manifolds`** at the exact TOI poses $(p_a(t_{\text{hit}}), p_b(t_{\text{hit}}))$ with margin `0.001 m`! Resolving only the single GJK witness point of a flat-hitting $5\text{ mm}$ cube pushes one corner while the opposite corner + COM tunnel straight through the plate (`proto5` initial run: `vx_post = +43.96 m/s` through the wall!). Full manifold evaluation at $t_{\text{hit}}$ catches all face corners simultaneously and rebounds cleanly at `vx_post = -40.09 m/s`!
       - Solve the impact (normal + friction + velocity-dependent restitution) at $t_{\text{hit}}$ and advance the island over the remaining $h - t_{\text{hit}}$, repeating at most `MAX_TOI_EVENTS = 2` per 240 Hz substep (= up to **8 exact ricochets per 60 Hz frame**!).

### 5.2 Parameters and Cited Sources
- `SMALLEST_PART = 0.005 m` (`crates/kn-physics/src/limits.rs:22`), `CCD_TRIGGER_RATIO = 0.5` (Catto GDC 2013; Rouwe GDC 2022).
- `MAX_CA_ITERS = 20`, `CCD_TARGET_DIST = 0.0005 m` (Mirtich 1996, PhD thesis, UC Berkeley, Ch. 2; `parry3d-f64 0.31` `cast_shapes_nonlinear`).
- `MAX_TOI_EVENTS_PER_SUBSTEP = 2`, `MIN_TOI_PROGRESS = 0.02 * h` (Box2D v3 / Catto 2024 bounded TOI progress).

### 5.3 Solver Integration
- **Family A:** Tier 2 TOI sub-clamping runs per CCD island before the regular `lone_steps` / `general_substeps` commit; fast lone debris colliding with static walls or other loose debris executes entirely in 1–2 body mini-solves without touching the rest of the world's `lone/` graph colouring!
- **Family B:** Identical per-island TOI sub-clamping! If a fast splinter strikes an articulated mechanism, the impact substep splits at $t_{\text{hit}}$ for that island alone, injecting the TOI manifold directly into the Backward-Euler + post-step $LDL^T$ restitution solve so the struck structure receives exact impulse loads for real denting/breakage (`docs/fidelity.md`).

### 5.4 Verification Tests (`contact-model/proto5_ccd_100ms_5mm.py`)
All tests use a **$5\text{ mm}$ thick steel plate** at $x \in [0.9975, 1.0025]\text{ m}$ and $h = 1/240\text{ s}$:
- **Test 5A-1 ($5\text{ mm}$ steel cube at $100\text{ m/s}$ perpendicular):** Discrete 240 Hz **tunnels completely** ($x_{\text{end}} = 1.217\text{ m}$); CA-CCD finds exact TOI $t = 1.9475\text{ ms}$ in **2 iterations**, normal $(-1, 0)$, full manifold rebound at $e(100\text{ m/s}) = 0.401 \implies v_x^+ = \mathbf{-40.09\text{ m/s}}$, $x_{\text{end}} = 0.9058\text{ m}$, **0% tunneling**.
- **Test 5A-2 ($5\text{ mm}$ steel cube at $100\text{ m/s}$, $15^\circ$ grazing shot starting below plate edge):** Discrete **tunnels**; pure speculative at $t_0$ reports wrong edge normal **$(-0.972, -0.237)$ ($13.7^\circ$ error!)**; CA-CCD finds exact TOI $t = 2.0163\text{ ms}$ in **3 iterations** with exact front-face normal **$(-1.000, 0.000)$**, $v_x^+ = \mathbf{-38.93\text{ m/s}}$, **0% tunneling**.
- **Test 5B (Spinning $0.24\text{ m} \times 5\text{ mm}$ steel rod at $80\text{ m/s}$, $\omega = 150\text{ rad/s}$):** CA-CCD finds exact tip TOI $t = 1.8096\text{ ms}$ in **6 iterations**, exact normal $(-1, 0)$, **0% tunneling**.

### 5.5 Risks
- **Rotating slender rods grazing parallel to a wall (CA slow convergence):** Conservative advancement can take $> 20$ iterations if a spinning rod sweeps almost tangentially past a surface without hitting. *Mitigation:* `MAX_CA_ITERS = 20` hard cap + fallback to swept-bounding-sphere distance test; if still separated at iter 20, advance conservatively to the last safe $t$ and let the next substep resolve.
- **Collapse shatter burst (`Scene G`):** If 500 thin splinters fly at $100\text{ m/s}$ simultaneously, cap per-island TOI substeps at 2 and run `cast_shapes_nonlinear` in parallel chunks across all cores (each cast is $\sim 3\text{–}8\text{ }\mu\text{s}$ $\implies$ 500 casts / 10 cores $\approx 0.2\text{–}0.4\text{ ms}$).

---

## 6. Determinism (Bit-Identical on 1 and $N$ Threads)

### 6.1 Model & Invariants
Building on Kinetic's existing determinism foundation (`audit-determinism-safety.md`: IEEE 754 `f64`, zero FMA/`mul_add`, `libm` transcendentals, `kn_math::det::min`/`max`, `parry3d-f64` `enhanced-determinism`, `unsafe_code = "forbid"`, zero `HashMap`/`HashSet`), every new contact-model component enforces five strict invariants:

1. **Canonical Contact & Manifold Ordering:**
   - Pairs sorted by `(min(a, b), max(a, b))` (existing `broad.rs` / `set.rs`).
   - Within each pair, manifold points from Parry (or 4-point area-maximizing reduction) break all float ties deterministically by `(features.0, features.1, local_a.x.to_bits(), local_a.y.to_bits(), local_a.z.to_bits())`.
   - CCD TOI events per island sorted by `(toi.to_bits(), pair.a, pair.b)` (strict total order).
2. **Frame-Invariant World-Space Warm Starting:**
   - Replace `lambda_t: [f64; 2]` in `kn-contact/src/point.rs:27` with **`lambda_t_world: DVec3`** (world-space accumulated tangential impulse). At `Bundle::prepare` / `contact_rows`, project $\lambda_{t1} = \mathbf{p}_t \cdot \mathbf{t}_1$, $\lambda_{t2} = \mathbf{p}_t \cdot \mathbf{t}_2$. Eliminates the $90^\circ$ branch flip in `any_orthonormal_vector()` and guarantees smooth warm starts across rotating/slip-aligned/anisotropic tangent bases.
   - Replace `n.any_orthonormal_vector()` with Duff et al. (2017) branchless-sign `copysign` orthonormal basis (zero discontinuity on the hemisphere, purely IEEE 754 `add`/`mul`/`div`, zero transcendentals!).
3. **Thread-Count-Invariant Parallel Narrow Phase & Persistence:**
   - `narrow_phase` (`kn-contact/src/narrow.rs`) chunks sorted pairs, reads immutable previous `ContactSet`, writes thread-local `ContactSet` chunks, and joins in pair order (`ContactSet::join`). Adding `stick_a/b`, `was_sticking`, `lambda_roll`, `lambda_spin`, and sleeping-pair copy-through keeps chunk independence 100% intact.
   - Replace `kept()`'s `u64` bitmask with a fixed-size `[u64; 2]` (128-point safety margin for compound meshes) and continue tie-breaking via `f64::total_cmp`.
4. **Thread-Count-Invariant Solver Passes (Both Families):**
   - **Family A (`lone/` wide-SIMD PGS):** Greedy graph colouring runs sequentially in canonical pair order (`lone/constraint.rs:259`). All new passes — **exact 2D/3D cone projection, rolling/spin rows, $k \times k$ normal block solve, and `Stage::Restitution { colour }`** — execute strictly inside the **existing coloured stages** on disjoint body sets per colour! Lanes in `Wide` (`lone/wide.rs`) never mix and use `libm::sqrt` / IEEE `f64x2::sqrt` (IEEE 754 mandates correctly rounded `sqrt` to 0.5 ULP across x86_64 SSE2 and ARM64 NEON!).
   - **Family A (General Reduced Islands):** Disjoint islands run sequentially in canonical row order.
   - **Family B (Maximal Direct Sparse $LDL^T$):**
     - Folded ground contacts $\tilde{M}_i = M_i + \sum_{c \in i} J_c^T \Sigma_c^{-1} J_c$ MUST accumulate in **canonical `(pair.a, pair.b, point_idx)` order** (never atomic float add or arbitrary thread merge order!).
     - Nested Dissection elimination-tree fork-join accumulates children's frontal matrices in canonical child-index order (`architecture-review.md` §2 Alt. 3).
5. **Determinism Gate Hardening (`audit-determinism-safety.md` R1):**
   - Widen `one_thread_and_many_give_the_same_bits` (`crates/kn-physics/src/tests.rs:502`) to hash **all body poses, rotations, velocities, `ContactPoint` warm starts (`lambda_n`, `lambda_t_world`, `stick_a/b`), manifold rolling/spin impulses, and sleep timers** across 1, 4, and $N$ threads on a composite scene exercising restitution bounces, anisotropic skids, rolling spheres, spinning tops, a parked slope machine, and $100\text{ m/s}$ CCD impacts.

### 6.2 Parameters & Sources
- IEEE 754-2008 exact rounding for `+`, `-`, `*`, `/`, `sqrt` (identical bit results across ARM64 NEON and x86_64 SSE2 with `-C target-feature=-fma` / no `mul_add`).
- Duff, Burgess, Christensen, Hery, Kensler, Liani & Villemin, *"Building an Orthonormal Basis, Revisited"*, *JCGT* 6(1), 2017.
- Catto, *"Solver2D"* / Box2D v3 deterministic graph colouring & solver stages, 2024; `audit-determinism-safety.md`.

### 6.3 Verification Tests (`contact-model/proto4_resting_60s_and_slope.py`)
- **Test 4C (Graph-coloured bit-identity):** Ran a 40-body contact chain (with normal, friction, and rolling impulses) serially vs 4 randomized multi-thread block-claim schedules per colour; full SHA-256 over all velocities and warm-start impulses matched **bit-for-bit (`2d26f0de70091bbcb4556ffc...`, `ALL BIT-IDENTICAL = True`)**.

### 6.4 Risks
- **Platform-specific `powf` / `exp` in `e(v)` and Stribeck friction:** Never call `f64::powf` or `f64::exp` from `std`; route **all** calls through `libm::pow` / `libm::exp` (`kn_math::det`), or replace $(v/v_{\text{ref}})^{-\beta}$ with a deterministic `libm::exp(-beta * libm::log(v))` (already audited clean in `audit-determinism-safety.md`).
- **SIMD `sqrt` vs scalar `libm::sqrt`:** Hardware `fsqrt` (ARM64 `f64x2::sqrt` and x86_64 `sqrtpd`) is mandated IEEE 754 correctly rounded (exact same bits as `libm::sqrt`), unlike `rsqrt` (reciprocal square root approximation), which is **strictly forbidden**.

---

## 7. Performance (Per-Row Cost Against Today's Baseline)

### 7.1 Data Layout & Memory Cost Comparison

Today (`crates/kn-contact/src/point.rs`): `ContactPoint` is **136 bytes/point**, duplicating `normal` (24 B), `local_n` (24 B), and `friction` (8 B) across every point in a 4-point box manifold.

**Proposed Split Layout (`Manifold` header + lean `ContactPoint`):**
- **Per-Manifold Header (`Manifold`, 1 per 1–4 points, ~144 B = ~36 B/point amortized):**
  `normal: DVec3` (24), `local_n: DVec3` (24), `aniso_axis: DVec3` (24), `mu_s, mu_k, mu_ratio` (24), `e_ref, e_beta, e_min` (12 as `f32` or 24 as `f64`), `c_rr, r_eff, e_star` (24), `lambda_roll: [f64; 2]` (16), `lambda_spin: f64` (8), `flags: u32` (4) $\approx 160\text{ B/manifold}$ (**40 B/point** for 4-point faces).
- **Per-Point Record (`ContactPoint`, 144 B/point):**
  `local_a` (24), `local_b` (24), `stick_a` (24), `stick_b` (24), `lambda_t_world` (24), `lambda_n` (8), `features` (8), `flags` (4+4) = **144 B/point** (vs 136 B today).
- **Total storage:** ~184 B/point vs 136 B/point (+35%, i.e., **+1.9 MB for 40,000 points** in Scene H's 10,000-box pile — well inside Apple M4's 16 MB shared L2 cache).
- **Hot `Bundle` struct (`lone/bundle.rs`):** Adds per-lane `Soft` (`bias_rate, mass_scale, impulse_scale`: +96 B/bundle), `v_pre_n` (+128 B/bundle), and optional curved manifold side-array `BundleCurved` (allocated **only** for curved bundles — **0 B** added to box-pile bundles!).

### 7.2 Exact Per-Manifold FLOP Cost Breakdown (`contact-model/proto5_ccd_100ms_5mm.py`)

Baseline in `crates/kn-constraint/src/lone/solve.rs` for one 4-point manifold over one 240 Hz substep (`warm_start` 320 + `refresh` 280 + 2 biased passes + 1 relax pass @ 644 FLOPs/pass): **2,532 FLOPs/manifold/substep**.

| Contact Feature | $\Delta$FLOPs / 4-pt Manifold / Substep | % of Baseline | Active Scope | Fast-Path Gating |
|---|---:|---:|---|---|
| **Exact 2D circular cone projection** (vs 1D box clamps) | $+96$ | $+3.8\%$ | 100% of contacts | Inline SIMD `sqrt` across 4 lanes |
| **Static/kinetic $\mu_s/\mu_k$ selection** | $+40$ | $+1.6\%$ | 100% of contacts | Computed once/substep in `refresh` |
| **Persistent sticking anchor drift** | $+48$ | $+1.9\%$ | 100% of contacts | Folded into `q.drift[1..2]` in `refresh` (0 hot-pass FLOPs) |
| **World-space `lambda_t_world` re-projection** | $+24$ | $+0.9\%$ | 100% of contacts | Computed once/step in `prepare` |
| **Material compliance $f_{\text{mat}} \le f_{\text{ceil}}$** | $+0$ | $+0.0\%$ | 100% of contacts | Prepared once/step in `prepare` |
| **Post-relax restitution pass (resting pile)** | **$+0$** | **$+0.0\%$** | $\sim 0.5\%$ of bundles | Skipped via `has_impact` flag |
| **Post-relax restitution pass (active impact)** | $+380$ | $+15.0\%$ | Impacting bundles only | 1–2 normal-only passes / $k\times k$ block |
| **Anisotropic exact ellipse projection** | $+280$ | $+11.1\%$ | Anisotropic surfaces only | Skipped when $\mu_1 = \mu_2$ (`aniso` flag) |
| **Rolling + torsional spin (flat box piles)** | **$+0$** | **$+0.0\%$** | 0% of flat faces | Skipped via `has_curved` bitflag |
| **Rolling + torsional spin (curved/wheels)** | $+210$ | $+8.3\%$ | Spheres / cylinders only | 1–2 angular rows per manifold (not per point) |
| **Tier 2 CA-CCD (`cast_shapes_nonlinear`)** | **$+0$** | **$+0.0\%$** | Only $\Delta_{\text{sub}} \ge 0.5 d_{\min}$ | 0% cost on slow/moderate bodies |

### 7.3 Projected Wall-Clock Impact on Kinetic's Stress Scenes (Apple M4)

Anchored to measured Round-7 M4 profiles (`kernels-and-fleets.md`, `architecture-review.md`):

| Stress Scene | Current / Stage-1 Baseline | Added Contact Cost | Projected Wall-Clock | Budget | Status |
|---|---|---|---|---:|---|
| **Scene H (10,000 boxes, `lone/`)** | 1.84 ms/step | $+8.2\%$ hot-loop FLOPs (`has_impact=0`, `has_curved=0` after landing) | **~1.99 ms/step** | 4.0 ms | **Passes (2× margin)** |
| **Scene I (72 wagons, 288 wheels)** | Family A ($\Omega$-batched): ~1.5–2 ms/substep; Family B ($LDL^T$): ~0.35 ms/substep | Family A: $+16.5\%$ on wheel manifolds ($\sim +0.15\text{ ms}$); Family B: 288 wheels $\times 150$ FLOPs folded into $6\times 6$ $\tilde{M}_i$ = 43 kFLOPs (**~9 µs/substep**) | **Negligible (+1–3% frame)** | 8.0 ms | **Passes** |
| **Scene G (1,940-member collapse)** | 24.0 ms today; ~0.5 ms after weld merging | 0 ms pre-collapse; +0.2–0.6 ms during peak shatter for 50–150 fast/thin CA-CCD casts across 10 cores + active bounce | **~0.8–1.2 ms/frame** | 6.0 ms | **Passes (5× margin)** |
| **Scene A (Monster machine)** | 3.4 ms phys today; ~0.5 ms in Family B | Outrigger sticking anchors + compliant pads + occasional boom/load impact restitution: **< 0.05 ms/frame** | **~0.55 ms phys** | 1.0 ms | **On budget** |

### 7.4 Performance Verification & Risks
- **Verification test:** Benchmark Scene H (10,000-box pile) before/after enabling exact 2D cone + static/kinetic + sticking anchors + restitution gating; assert settling step time $\le 2.2\text{ ms}$ (within $+20\%$ of today's $1.84\text{ ms}$) and 0.0 ms once asleep.
- **Risk — Register pressure in `lone/solve.rs`:** `lone/solve.rs:8-12` notes that holding extra temporaries inside `Bundle::pass` caused register spills on Apple M4, adding 33% instruction overhead. *Mitigation:* keep `BundleCurved` (rolling/spin) in a separate post-loop branch after `e.store` or only load `inv_inertia` angular state when `has_curved` is set; keep `Stage::Restitution` as a separate lightweight function reading only normal terms (`AXES[0]`), preserving the exact tight register footprint of `Bundle::pass`.

---

## 8. Implementation Acceptance Test Matrix

Every test below maps directly to a hand calculation or published measurement and should be added to `crates/kn-physics/src/tests.rs` (running on both Family A and Family B):

| # | Test Name | Physics Verified | Hand / Reference Value | Tolerance | Prototype |
|---|---|---|---|---|---|
| T1 | `steel_sphere_1m_drop_rebounds_to_0_41m` | Velocity-dependent restitution + fixed relax pass | $e(4.43) = 0.640 \implies H_1 = 0.4095\text{ m}$ | $\pm 2.5\%$ | `proto1` (1A) |
| T2 | `six_material_pairs_1m_drop_rebound` | Compliance-weighted energetic mixing across 6 pairs | Steel–steel 0.41 m, steel–concrete 0.17 m, rubber–asphalt 0.55 m, wood 0.17 m, glass–steel 0.66 m, steel–soil 0.017 m | $\pm 3.0\%$ | `proto1` (1B) |
| T3 | `flat_steel_cube_1m_drop_rebounds_level` | $k\times k$ manifold normal block symmetry | $H_1 = 0.4095\text{ m}$, tilt $< 0.05^\circ$ | $\pm 2.5\%$, $< 0.05^\circ$ | `proto1` (1C) |
| T4 | `oblique_slender_rod_gains_no_energy` | Poisson + energetic non-gain guard (Stronge paradox) | $T^+ \le T^-$ across all angles & spins | $\Delta E \le 10^{-9}\text{ J}$ | `proto1` (1D) |
| T5 | `sliding_box_isotropic_at_all_headings` | Exact 2D circular cone vs 4-sided box cone | $d = v_0^2/(2\mu_k g)$ at $0^\circ, 15^\circ, 30^\circ, 45^\circ$; lateral drift $= 0$ | $\pm 1.5\%$, lat $< 1\text{ mm}$ | `proto2` (2A) |
| T6 | `steel_block_holds_then_accelerates_on_30deg_slope` | Static $\mu_s = 0.65$ vs kinetic $\mu_k = 0.48$ | Rest: $x < 0.1\text{ mm}$ in 5 s; nudged: $a = g(\sin 30^\circ - 0.48\cos 30^\circ)$ | $< 0.1\text{ mm}$, $\pm 1\%$ | `proto2` (2B) |
| T7 | `anisotropic_skid_holds_cross_slope` | Exact orthogonal maximum-dissipation ellipse projection | Longitudinal speed matches exact ellipse-normal solution | $\pm 1\%$ | `proto2` (2C) |
| T8 | `sphere_and_cylinder_roll_down_slope_with_crr` | Rolling resistance (and parking below $\arctan c_{\text{rr}}$) | $a = \frac{g(\sin\theta - c_{\text{rr}}\cos\theta)}{1 + I/(mR^2)}$; $0.5^\circ$ cylinder parks | $\pm 0.5\%$, $< 0.5\text{ mm}$ | `proto2` (2D) |
| T9 | `spinning_rubber_vs_steel_sphere_spin_down` | Hertz patch torsional friction + Contensou coupling | $t_{\text{stop}} = I\omega_0 / (\frac{3\pi}{16}\mu a mg)$; sliding slows spin decay | $\pm 1\%$ | `proto2` (2E) |
| T10 | `three_pad_table_on_rubber_splits_load_equally` | Material compliance resolves redundant support (#59) | $F_1 = F_2 = F_3 = Mg/3$, $\delta = Mg/(3k)$ | $\pm 0.5\%$ | `proto3` (3C) |
| T11 | `ten_box_wooden_stack_stands_for_60s` | Stacking stability with restitution ON + sleep | Sleeps $< 2.5\text{ s}$; forced-awake drift $2\text{ s}\to 60\text{ s} < 0.1\text{ mm}$; 0 bounces | $< 0.1\text{ mm}$, 0 bounces | `proto4` (4A) |
| T12 | `parked_crane_on_25deg_slope_60s_awake` | Sticking anchor vs normal–friction ratcheting | 60 s creep $< 5\text{ mm}$ (Family A) / $< 0.05\text{ mm}$ (Family B), bounded | Bounded $< 5\text{ mm}$ | `proto4` (4B) |
| T13 | `five_mm_cube_at_100ms_rebounds_off_5mm_plate` | Deterministic CA-CCD (perp, $15^\circ$ grazing, spinning rod) | 0% tunneling, exact face normal $(-1, 0)$, $v_x^+ = -e(100) v_x^-$ | 0 tunnels, $\pm 2\%$ | `proto5` (5A/5B) |
| T14 | `full_contact_state_bit_identical_1_vs_n_threads` | Full-state determinism gate (`audit-determinism-safety` R1) | Exact SHA-256 bit match across 1, 4, $N$ threads | 0 bit diffs | `proto4` (4C) |

---

## 9. Cited Public Sources

1. **Acary, V., & Brogliato, B.** *Numerical Methods for Nonsmooth Dynamical Systems: Applications in Mechanics and Electronics*. Lecture Notes in Applied and Computational Mechanics, Vol. 35, Springer, 2008.
2. **Anitescu, M., & Potra, F. A.** "Formulating Dynamic Multi-Rigid-Body Contact Problems with Friction as Solvable Linear Complementarity Problems." *Nonlinear Dynamics*, 14(3), 231–247, 1997.
3. **Baraff, D.** "Fast Contact Force Computation for Nonpenetrating Rigid Bodies." *Proc. ACM SIGGRAPH*, 23–34, 1994.
4. **Baraff, D.** "Linear-Time Dynamics using Lagrange Multipliers." *Proc. ACM SIGGRAPH*, 137–146, 1996.
5. **Blau, P. J.** *Friction Science and Technology: From Concepts to Applications* (2nd ed.). CRC Press, 2008; and *ASM Handbook, Vol. 18: Friction, Lubrication, and Wear Technology*, ASM International, 1992/2017.
6. **Bowden, F. P., & Hughes, T. P.** "The Mechanism of Sliding on Ice and Snow." *Proc. Royal Society of London A*, 172(949), 280–298, 1939.
7. **Bowden, F. P., & Tabor, D.** *The Friction and Lubrication of Solids*. Oxford University Press, 1950.
8. **Catto, E.** "Soft Constraints: Reinventing the Spring." *Game Developers Conference (GDC)*, 2011.
9. **Catto, E.** "Physics for Game Programmers: Continuous Collision." *Game Developers Conference (GDC)*, 2013.
10. **Catto, E.** "Solver2D" / Box2D v3 Soft Step Architecture and SIMD Solver Stages (MIT license), 2024.
11. **Chatterjee, A., & Ruina, A.** "A New Algebraic Rigid-Body Collision Law Based on Impulse Space Considerations." *ASME Journal of Applied Mechanics*, 65(4), 939–951, 1998.
12. **Cline, M. B., & Pai, D. K.** "Post-Stabilization for Rigid Body Simulation with Contact and Constraints." *Proc. IEEE ICRA*, 3744–3751, 2003.
13. **Contensou, P.** "Couplage entre frottement de glissement et frottement de pivotement dans la théorie de la toupie." *Kreiselprobleme / Gyrodynamics*, IUTAM Symposium Celerina, Springer, 201–216, 1963.
14. **Cross, R.** "The Bounce of a Ball." *American Journal of Physics*, 67(3), 222–227, 1999.
15. **Cundall, P. A., & Strack, O. D. L.** "A Discrete Numerical Model for Granular Assemblies." *Géotechnique*, 29(1), 47–65, 1979.
16. **Daviet, G.** "Simple and Scalable Frictional Contacts for Thin Nodal Objects." *ACM Transactions on Graphics (SIGGRAPH)*, 39(4), Article 61, 2020.
17. **Duff, T., Burgess, J., Christensen, P., Hery, C., Kensler, A., Liani, M., & Villemin, R.** "Building an Orthonormal Basis, Revisited." *Journal of Computer Graphics Techniques (JCGT)*, 6(1), 1–8, 2017.
18. **Ericson, C.** *Real-Time Collision Detection*. Morgan Kaufmann, 2005.
19. **Erleben, K.** *Stable, Robust, and Versatile Multibody Dynamics Animation*. PhD thesis, University of Copenhagen, 2004; and "Velocity-Based Shock Propagation for Multibody Dynamics Animation," *ACM TOG*, 26(2), 2007.
20. **Falcon, E., Laroche, C., Fauve, S., & Coste, C.** "Behavior of One Inelastic Ball Bouncing Repeatedly off the Ground." *European Physical Journal B*, 3(1), 45–57, 1998.
21. **Gillespie, T. D.** *Fundamentals of Vehicle Dynamics*. SAE International, 1992.
22. **Goldsmith, W.** *Impact: The Theory and Physical Behavior of Colliding Solids*. Edward Arnold, London, 1960 (Dover reprint 2001).
23. **Goyal, S., Ruina, A., & Papadopoulos, J.** "Planar Sliding with Dry Friction — Part 1: Limit Surface and Moment Function." *Wear*, 143(2), 307–330, 1991.
24. **Greenwood, J. A., Minshall, H., & Tabor, D.** "Hysteresis Losses in Rolling and Sliding Friction." *Proc. Royal Society of London A*, 259(1299), 480–507, 1961.
25. **Guendelman, E., Bridson, R., & Fedkiw, R.** "Nonconvex Rigid Bodies with Stacking." *ACM Transactions on Graphics (SIGGRAPH)*, 22(3), 871–878, 2003.
26. **Howe, R. D., & Cutkosky, M. R.** "Practical Force-Motion Models for Sliding Manipulation." *International Journal of Robotics Research (IJRR)*, 15(6), 557–572, 1996.
27. **Johnson, K. L.** *Contact Mechanics*. Cambridge University Press, 1985.
28. **Kharaz, A. H., & Gorham, D. A.** "A Study of the Restitution Coefficient in Elastic-Plastic Impact." *Philosophical Magazine Letters*, 80(8), 549–559, 2000.
29. **Lacoursière, C.** *Ghosts and Machines: Regularized Variational Methods for Interactive Simulations of Multibodies with Dry Frictional Contacts*. PhD thesis, Umeå University, 2007.
30. **Leine, R. I., & Glocker, C.** "A Set-Valued Force Law for Spatial Coulomb–Contensou Friction." *European Journal of Mechanics A/Solids*, 22(2), 193–216, 2003.
31. **Macklin, M., Storey, K., Lu, M., Terdiman, P., Chentanez, N., Jeschke, S., & Müller, M.** "Small Steps in Physics Simulation." *Proc. ACM SIGGRAPH / Eurographics Symposium on Computer Animation (SCA)*, 2019.
32. **Macklin, M., Erleben, K., Müller, M., Chentanez, N., Jeschke, S., & Makoviychuk, V.** "Non-Smooth Newton Methods for Deformable Multi-Body Dynamics." *ACM Transactions on Graphics*, 38(5), Article 20, 2019.
33. **Mirtich, B.** *Impulse-Based Dynamic Simulation of Rigid Body Systems*. PhD thesis, University of California, Berkeley, 1996.
34. **Moreau, J. J.** "On Unilateral Constraints, Friction and Plasticity." In *New Variational Techniques in Mathematical Physics*, CIME, Edizioni Cremonese, 173–322, 1974; and "Unilateral Contact and Dry Friction in Finite Freedom Dynamics," *CISM Courses and Lectures* 302, Springer, 1–82, 1988.
35. **Pfeiffer, T. J., & Bowen, T. D.** "Computer Simulation of Rockfalls." *Bulletin of the Association of Engineering Geologists*, 26(1), 135–146, 1989.
36. **Rabbat, B. G., & Russell, H. G.** "Friction Coefficient of Steel on Concrete or Grout." *Journal of Structural Engineering (ASCE)*, 111(3), 505–515, 1985.
37. **Rabinowicz, E.** *Friction and Wear of Materials* (2nd ed.). Wiley-Interscience, 1995.
38. **Rouwe, J.** "Architecting Jolt Physics for 'Horizon Forbidden West'." *Game Developers Conference (GDC)*, 2022 (Jolt Physics, MIT license).
39. **Sondergaard, R., Chaney, K., & Brennen, C. E.** "Measurements of Solid Spheres Bouncing off Flat Plates." *ASME Journal of Applied Mechanics*, 57(3), 694–699, 1990.
40. **Stewart, D. E., & Trinkle, J. C.** "An Implicit Time-Stepping Scheme for Rigid Body Dynamics with Inelastic Collisions and Coulomb Friction." *Int. J. Numer. Meth. Eng.*, 39(15), 2673–2691, 1996.
41. **Stronge, W. J.** "Rigid Body Collisions with Friction." *Proc. Royal Society of London A*, 431(1881), 169–181, 1990; and *Impact Mechanics* (1st ed. 2000; 2nd ed. 2018), Cambridge University Press.
42. **Tabor, D.** "The Mechanism of Rolling Friction II: The Elastic Range." *Proc. Royal Society of London A*, 229(1177), 198–220, 1955.
43. **Tasora, A., & Anitescu, M.** "A Matrix-Free Cone Complementarity Approach for Solving Large-Scale, Nonsmooth, Rigid Body Dynamics." *Computer Methods in Applied Mechanics and Engineering*, 200(5–8), 439–453, 2011.
44. **Thornton, C.** "Coefficient of Restitution for Collinear Collisions of Elastic–Perfectly Plastic Spheres." *ASME Journal of Applied Mechanics*, 64(2), 383–386, 1997.
45. **Todorov, E.** "Convex and Analytically-Invertible Dynamics with Contacts and Constraints: Theory and Implementation in MuJoCo." *Proc. IEEE ICRA*, 6054–6061, 2014 (Apache-2.0).
46. **USDA Forest Products Laboratory.** *Wood Handbook — Wood as an Engineering Material*, General Technical Report FPL-GTR-190, 2010/2021.
47. **Wong, J. Y.** *Theory of Ground Vehicles* (4th ed.). Wiley, 2008.
48. **Zmitrowicz, A.** "Mathematical Descriptions of Anisotropic Friction." *International Journal of Solids and Structures*, 25(8), 837–862, 1989.
49. **Avallone, E. A., Baumeister, T., & Sadegh, A. (eds.).** *Marks' Standard Handbook for Mechanical Engineers* (11th ed.). McGraw-Hill, 2007.
