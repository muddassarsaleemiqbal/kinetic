# Physics-source audit — kinetic-rebuild

Read-only audit of the simulation core against its cited sources. No code changed, no builds run. Numeric spot-checks were done with `env -u HOME nice -n 10 python3`.

**Scope.** `crates/kn-net-fluid`, `kn-net-core`, `kn-net-ac`, `kn-net-dc`, `kn-net-protection`, `kn-physics`, `kn-rope`, `kn-structure`, `kn-articulation`, `kn-constraint`, `kn-contact`, `kn-body`, `kn-sparse`. Read against the fidelity contract (`docs/fidelity.md`) and the plan's non-negotiables ("physics models cite public sources", "no magic", "real-world behaviour").

**Headline.** The core is unusually clean. Every model I checked cites a real source and, with two behavioural gaps and a handful of numerical-smoothing choices, the formula in the code matches the source in units, sign and regime. I found **no outright formula bugs**. All findings below are `risk` or `nit`; none is a correctness bug in a cited equation.

---

## Findings (severity: risk)

### R1 — Contacts are inelastic: there is no coefficient of restitution anywhere
- **file:** `crates/kn-constraint/src/rows.rs:124-125` (`CONTACT_HERTZ = 30.0`, `CONTACT_DAMPING = 10.0`), `crates/kn-constraint/src/solve.rs:17` (`MAX_PUSH = 3.0`), `crates/kn-constraint/src/lone/solve.rs`, `crates/kn-contact/src/point.rs` (the whole `ContactPoint`).
- **What it does:** contacts are solved as soft projected Gauss-Seidel — a spring-damper of frequency 30 Hz and damping ratio ζ = 10 (heavily overdamped), followed by a rigid relaxing pass. A `grep -rni "restitution"` over all crates returns nothing; `ContactPoint` has `friction`, `lambda_n`, `lambda_t` but no restitution coefficient.
- **What the source says:** a coefficient of restitution `e` in `v⁺ = −e v⁻` is the standard way real impact rebound is modelled (e.g. steel-on-steel `e ≈ 0.6–0.7`; a rubber tyre `e ≈ 0.7–0.9`). With ζ = 10 the normal impulse settles monotonically, so `e ≈ 0` for every material — a dropped steel part, a bounced tyre, or a rock does not rebound at all.
- **Error size:** a steel tool dropped from 1 m should rebound to roughly `e²·1 m ≈ 0.4 m` (`e ≈ 0.65`); the model rebounds 0 m. This is a *qualitative* loss, not a tuning error.
- **Severity:** risk. The fidelity contract forbids "a dent or break without a force" and requires real behaviour, and bounce is a real, material-dependent behaviour. It is a deliberate stability choice (the soft-constraint solver, Catto "Solver2D", 2024, is cited), but it is unrepresented.
- **Hand-calculation test:** drop a unit sphere of steel (`e = 0.65`) onto a steel floor from 1 m and record peak rebound height; expect ≈ 0.4 m, model gives 0. A test asserting `rebound > 0.1 m` would fail today.

---

## Findings (severity: nit)

### N1 — The orifice "laminar transition" is numerical smoothing, not a physical laminar law
- **file:** `crates/kn-net-fluid/src/orifice.rs:9-24`.
- **What it does:** `Q = Cd A √(2/ρ) · Δp / (Δp² + p_t²)^¼` with `p_t = TRANSITION = 2e4 Pa`. Near zero this is linear with conductance `g = Cd A √(2/(ρ p_t))`, and matches the square-root law to 0.25 % above `10 p_t` (verified: 0.248 % at `10 p_t`).
- **What the source says:** Merritt §3.2 gives the turbulent square-root orifice law; the *laminar* branch of a real orifice is viscosity- and geometry-dependent (e.g. Hagen–Poiseuille `Q = π d⁴ Δp/(128 μ L)` for a long constriction), so the low-`Δp` conductance scales as `1/μ` and with `L/d`. The code's transition pressure `2e4 Pa` is uncited and its linear conductance depends only on `ρ`, not `μ` or geometry.
- **Error size:** a 1 mm² sharp orifice on VG46 oil (`μ = 0.026 Pa·s`) has model conductance `2.07e-10 m³/(s·Pa)` vs `9.44e-10 m³/(s·Pa)` for a 1 mm-long laminar constriction — 4.5× under. For water (`μ = 1e-3`) the gap is ≈ 26×. The regime is small (`Δp < ~2 bar`), so it matters mainly at near-zero pressure drops.
- **Severity:** nit. It is explicitly documented as a smoothing so Newton's method is well-posed, not claimed to be physical. The phrase "laminar region" is slightly misleading.
- **Hand-calculation test:** flow a fixed orifice at `Δp = 0.1 bar` with the same geometry but two fluids (VG46 oil vs water). The model predicts nearly identical flow; a real laminar constriction differs by ≈ the viscosity ratio (26×).

### N2 — Entrained air in the bulk modulus is a single constant, not a model
- **file:** `crates/kn-net-fluid/src/liquid.rs:15-23` (`HYDRAULIC_OIL.bulk_modulus = 1.0e9`), `crates/kn-net-fluid/src/compress.rs`.
- **What it does:** each fluid has one fixed effective bulk modulus (1.0 GPa for the oil, "hoses' compliance and entrained air included"). `compress.rs` uses `ΔV = (V/β) p` uniformly above the vapour floor.
- **What the source says:** Merritt §2.3's effective bulk modulus is strongly pressure- and air-fraction-dependent — with even 0.5–1 % entrained air it collapses by an order of magnitude at low pressure (Merritt fig. 2.4). The code folds this into one constant and never varies it with pressure or air content.
- **Error size:** at 0.1 bar and 1 % air the true effective `β` can be ~1e8 Pa rather than 1e9 Pa, a 10× error in the fluid's compressibility at low pressure. At working pressures (100–300 bar) the constant is a fair value.
- **Severity:** nit. Honest and documented; standard practice at working pressure.
- **Hand-calculation test:** measure the pressure rise in a fixed chamber for a given inflow at 0.2 bar vs 200 bar; a pressure-dependent-`β` model gives a larger `dp` at low pressure, the constant model does not.

### N3 — Frame weld-load axial sign is inverted relative to the member convention (cosmetic)
- **file:** `crates/kn-structure/src/frame/solve.rs` (`Element::middle`, `JointLoad { force: -fb, moment: -(mb + (L/2) x̂ × fb) }`), `crates/kn-structure/src/member.rs` (`axial = load.force.x`, "positive is tension").
- **What it does:** `middle()` returns the force the a-half of the beam exerts on the b-half, `−f_b`, where `f_b` is the stiffness-derived end force (the force node `b` applies to the beam). In pure tension this is `−T x̂`, so `force.x < 0` for a stretched weld.
- **What the source says:** `member.rs` declares `force.x > 0` = tension. The articulated-body path and the frame path therefore report tension with opposite signs.
- **Error size:** none for breakage — `Section::stress` combines stresses via `axial.abs()`, `hypot(my,mz)` and `|moment.x|`, so `von_mises`, `utilisation` and `yielded` are sign-insensitive. Only a tension/compression readout would be inverted.
- **Severity:** nit. I could not fully confirm the intended orientation without the joint-frame definition, and it does not change any stress magnitude.
- **Hand-calculation test:** weld a bar end-to-end and pull it; assert the reported axial stress sign matches the member-joint path for the same pull.

### N4 — Diode tangent continuation at 10 kA is an arbitrary overflow guard
- **file:** `crates/kn-net-dc/src/diode.rs:13-15` (`LINEAR_ABOVE = 1e4`).
- **What it does:** past a forward current of 10 kA the Shockley exponential is continued along its tangent (`knee = n V_T ln(1e4/I_s + 1)`, ≈ 1.16 V for the rectifier), so the exponential is never asked for a value it can't hold.
- **What the source says:** SPICE's limiting (Nagel 1975 §4.4) is applied, correctly, elsewhere in the same file; this particular 10 kA tangent-continuation threshold is a modelling choice, not a source value, and is far above any physical diode's operating point.
- **Severity:** nit. Correct and safe as overflow protection; no physical effect in a game's current range.
- **Hand-calculation test:** none needed — verify the diode's `I(V)` equals the exponential for `V < knee` and is linear above; both are true by construction.

### N5 — Beam elements are Euler-Bernoulli (shear deformation neglected)
- **file:** `crates/kn-structure/src/frame.rs` (the 12×12 stiffness, `Element::new`), doc "straight Euler-Bernoulli beam".
- **What it does:** weld stiffness uses the Euler-Bernoulli 12×12 matrix (McGuire eq. 4.34) — axial `EA/L`, torsion `GJ/L`, bending `12EI/L³, 6EI/L², 4EI/L, 2EI/L` (all verified against the standard matrix, including the correct opposite sign between the two bending planes).
- **What the source says:** Euler-Bernoulli neglects transverse shear, accurate for slender members (`L/d ≳ 10`); short stubby welds connecting thick plates are better described by Timoshenko beam theory, which is more flexible.
- **Error size:** for a member with `L/d ≈ 2`, Euler-Bernoulli overestimates bending stiffness noticeably (the shear term `12EI/(L³(1+φ))` with `φ = 12EI/(GA_s L²)` becomes non-negligible). This overestimates weld stiffness, i.e. under-predicts the displacement of a short weld under load.
- **Severity:** nit. Explicitly documented; standard for frame analysis.
- **Hand-calculation test:** compare the mid-span deflection of a very short deep beam against a Timoshenko reference; the model is stiffer.

### N6 — Battery open-circuit voltage is linear in state of charge
- **file:** `crates/kn-net-dc/src/battery.rs` (`emf()`: `cells·(CELL_EMPTY + (CELL_FULL − CELL_EMPTY)·soc)`).
- **What it does:** the cell rest voltage is a straight line from 1.94 V (empty) to 2.12 V (full).
- **What the source says:** Linden & Reddy §23.3 give the SG + 0.84 V relation and note the actual discharge curve is *not* linear — it is flat over most of the range and drops near the end.
- **Severity:** nit. Cited and reasonable; the two endpoints are correct, only the shape is simplified.
- **Hand-calculation test:** discharge at constant current and record terminal voltage vs capacity; a real cell is flatter in the middle, the model is linear.

---

## Verified correct (no findings)

Every item below was checked formula-against-source; the code matches. Included so the reader knows these were inspected.

- **Orifice** `Q = Cd A √(2Δp/ρ)`, `Cd = 0.61`, sign preserved by `Δp/|Δp|^½`, derivative correct. "0.25 % above `10 p_t`" verified.
- **4/3 and sectional valves** spool openings, tandem-centre unload, motor-spool A/B-to-tank in centre, 0.1 % land leak, 60 ms stroke — correct.
- **Relief/check** override (rated flow at 10 % above cracking; check at +1 bar), `soft_positive` knee, seat leakages (0.3 mL/min @ 100 bar → `5e-16 m³/(s·Pa)` verified) — correct.
- **Hose** Darcy-Weisbach `Δp = f(L/d)ρv²/2`; laminar `f = 64/Re` ≡ Hagen-Poiseuille `128μLQ/(πd⁴)` (verified: Re 1065, 0.530 bar); Haaland `1/√f = −1.8 log₁₀((ε/d/3.7)^1.11 + 6.9/Re)` (verified 3.24 = 1.8²); `ε = 1.5 µm` drawn tube; Newton-on-Re safeguarded by bisection — correct.
- **Cylinder** `F = p_A A_A − p_B A_B`; backward-Euler "held oil" mass conservation (issue #13 fix) — correct and elegant.
- **Cavitation** `compress.rs`: softplus below `FLOOR = −101 325 + 5000 Pa`; `CAVITY = 5e-7` = 1 L per 2 kPa; `FAR = 40` (round 6: "no cavity 40 widths above the vapour floor", `e⁻⁴⁰ → 2e-21 m³`) — all verified, including the derivative `cap + CAVITY·slope`.
- **Pump/motor** `Q = D ω` (± leakage), `T = D Δp / η_hm` (pump) and `η_hm D Δp` (motor), `D` per radian; slip→leakage at rated point — correct.
- **Accumulator** `V_oil = V₀(1 − (p₀/p)^(1/n))`, `n = 1.4` adiabatic / 1 isothermal, absolute pressures, derivative correct — verified.
- **Diode** Shockley `I = I_s(e^{V/nV_T} − 1)`, `V_T = kT/q = 25.852 mV`, SPICE `vcrit = n V_T ln(n V_T/(√2 I_s))` — correct.
- **Lamp** tungsten `R ∝ T^1.2` (cold = 1/14.4 of hot, verified), `C dT/dt = V²/R − K(T⁴−T₀⁴)`, `C = 4 K T³ τ`, Rosenbrock trapezoid — sign of the Jacobian term verified (`c + 0.5 h·slope` is correct because `slope` is defined as `−∂heat/∂T`).
- **DC motor** `V = R i + L di/dt + kω`, backward-Euler `i = (V − kω + (L/Δt)i₀)/(R + L/Δt)`, `τ = k i` — correct.
- **Cable** copper `1.7241e-8 Ω·m` @ 20 °C, `α = 0.00393/K` (IEC 60028) — correct.
- **Relay** exact ZOH coil `i₁ = i₀ e + (V/R)(1−e)` — correct (2.35 ms time constant verified).
- **Chopper** buck CCM `i_out = (d v_in − v_out)/R`, `i_in = d i_out`, symmetric stamp — correct.
- **Fuse/breaker/protection** inverse-time `dθ/dt = ((I/In)^a − θ)/τ`, operate at `θ ≥ k^a`, `t = τ ln(m^a/(m^a − k^a))`; BLADE_FUSE (135 %→4.1 s, 200 %→0.98 s, 350 %→0.21 s, 600 %→0.054 s) and MCCB (1.30→332 s, 2→84 s, 6→7.8 s) all re-derived and match the doc comments exactly.
- **AC generator** `E = λ ω`, `X″d`/`R = 0.15 X″d` (IEC 60909-0), air-gap `P = Σ Re(E_k I_k*)`, `τ = −Σ Re(λ_k I_k*)` — correct (RMS phasors, star, sum over three phases).
- **Transformer Dyn11** `n = high/(low/√3)`, `Z = u_k U²/S`, `R = u_R U²/S`, `X = √(Z²−R²)`, reciprocal stamp, 30° lead — correct.
- **Line/load/fault/breaker** resistance with temperature, `|Z| = U²pf/P`, bolted short delta, thermal+magnetic trip — correct.
- **Featherstone** RBDA table 7.1 passes; joint spring-damper armature `h d + h² k` with bias `−k x − (d + h k) q̇` (backward-Euler-in-joint-space) — correct.
- **Geometric stiffness** (Andrews, Teichmann & Kry 2017): `K ≈ |F| r`, armature `max(0, h²K − I)`, taken from subtree weight only (constant, no parametric pump) — correct.
- **Ball joint** conditioning floor `1e-8`, closed-form articulated inertia — correct.
- **Rope** capstan `T_tight ≤ T_slack e^{μθ}`, stretch `EA/L₀`, Catto soft-constraint `β = hk/(c+hk)`, `γ = 1/(h(c+hk))` — correct.
- **Structure member** area, `I_y`, `I_z`, rectangle `J = ab³(1/3 − 0.21(b/a)(1 − b⁴/(12a⁴)))` (Roark 10.7 case 4), `τ_max = T(3a + 1.8b)/(a²b²)`, round/tube `Tr/J`, von Mises `√(σ² + 3τ²)` — correct.
- **Frame** direct-stiffness 12×12 Euler-Bernoulli (McGuire eq. 4.34), inertia relief (Nastran §7.3), RBE3 load spread — correct.
- **Materials** S355, 6061-T6, spruce, C30/37, rubber — values correct and cited.
- **Limits** density 1–22 600 kg/m³ (osmium), 10 000:1 mass ratio, 5 mm smallest part — correct.

---

## Counts

- **bug:** 0
- **risk:** 1 (R1 — no restitution / inelastic contacts)
- **nit:** 6 (N1 orifice laminar smoothing, N2 constant entrained-air β, N3 weld-load axial sign, N4 diode 10 kA continuation, N5 Euler-Bernoulli shear, N6 linear battery SOC)
