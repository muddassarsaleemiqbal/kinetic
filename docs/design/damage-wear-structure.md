# Structural failure, joints, welds and fatigue design

Detailed physical specification for Kinetic's structural stress, plasticity, buckling, fracture, fasteners, welds and
fatigue core (`kn-structure` extensions + `kn-fatigue`, Phase 1g; plan sections 5.1, 5.3a, 15.2, 17.1a, 17.6, 17.6a,
18.1a and 24; catalogues [`docs/catalogue/structure.md`](../catalogue/structure.md),
[`docs/catalogue/connections.md`](../catalogue/connections.md) and [`docs/catalogue/joints.md`](../catalogue/joints.md)).

See [`damage-wear.md`](damage-wear.md) for the master damage-and-wear architecture, multi-rate coupling pipeline,
renderer/sound/save seams, two-layer UI contract, monster scenes and budgets, determinism rules, crate layers and
interactive lab benches.

**Clean-room rule:** Every stress criterion, buckling curve, joint law, weld formula and fatigue rule below comes from
published structural mechanics textbooks and international standards (Gere & Goodno, Roark, McGuire–Gallagher–Ziemian,
EN 1993-1-1 / 1-3 / 1-5 / 1-8 / 1-9, EN 1999-1-1 / 1-3, AWS D1.1, VDI 2230, ASME BTH-1, ASTM E1049, ISO 898, ISO 5817).
Nothing is derived from any other game.

---

## 1. Existing foundation (`kn-structure` and `kn-physics`) and Phase 1g scope

`crates/kn-structure` and `crates/kn-physics/src/world/{readout,edit}.rs` already establish three core building blocks:
- **Exact solver-sourced loads:** Tree joint loads come from Featherstone's transmitted spatial force
  $\mathbf{f} = \mathbf{I}^A \mathbf{a} + \mathbf{p}^A$ (excluding gear-mesh impulse), loop joint loads come from
  exact constraint impulses $\boldsymbol{\lambda}/h$, and rigid-group external loads come from `World::body_loads`
  (joints + contacts). Nothing ever differentiates velocities, so `teleport` can never inject phantom loads.
- **Direct stiffness space frame (`kn_structure::Frame`):** Welded rigid groups solve $\mathbf{K}\mathbf{u} = \mathbf{f}$
  with Euler–Bernoulli 12-DOF beams (McGuire et al. 2000, eq. 4.34), MSC Nastran inertia relief (`Relief`), RBE3
  load spreading (`Frame::spread`), and 8-wide SIMD block triangular solves (`Frame::member_loads_many`).
- **Runtime body mutation:** `World::set_mass`, `World::remove_body`, and `World::break_joint` already mutate a
  running world without panics; Scene I (`decisions.md` §17) groups 100,080 parts in 3.8 ms and re-splits in 0.08 ms.

Phase 1g completes structural failure across every requirement in `PLAN.md` §17.6a and `docs/catalogue/structure.md`:

| Existing in `kn-structure` | Added in Phase 1g |
| --- | --- |
| 3 basic sections (`Rectangle`, `Round`, `Tube`) | Full catalogue section library: rolled `I`/`H`, `Channel`, `Angle`, `RHS`/`SHS`, `FabricatedBox`, `PlateStrip`, open-section warping torsion ($I_w$), and corrosion wall-thinning updates |
| Elastic von Mises + instant brittle break at `σ_vm ≥ σ_u` | Plastic section modulus $Z_p$, $M$–$N$–$V$–$T$ yield interaction, **plastic hinges** (permanent bending/twist with kinematic hardening), and ductile vs brittle fracture |
| No buckling | Euler/Johnson & EN 1993-1-1 column buckling curves, lateral-torsional buckling (LTB), local plate/wall class-4 effective-width buckling, and hydraulic cylinder rod buckling |
| Welds treated as member sections only | Explicit **bolted joints** (VDI 2230 preload, friction slip, bearing/shear-off, vibration loosening), **welds** (EN 1993-1-8 / AWS D1.1 directional throat stress, spot welds, Al HAZ softening), **pin lugs** (ASME BTH-1), and **rivets/bonds** |
| No fatigue | EN 1993-1-9 / EN 1999-1-3 S–N curves, Goodman mean-stress correction, Palmgren–Miner accumulation, **streaming 4-point ASTM E1049 rainflow counting**, and visible fatigue crack softening |
| Scene I stress computed for cost only (#56); welds checked as declared beam sections against $f_u$, no throat | Weld seams with throats (§4.2), physical loads (energy-equivalent impacts, modal response; §7.2), event-to-event breaking by Woodbury under a work-unit cap, exact parallel-axis mass split, exact velocity inheritance |

---

## 2. Cross-sections, member stress and warping torsion

### 2.1 Extended `Section` library

Every structural catalogue family (`beam_rolled`, `tube_structural`, `tube_drawn`, `section_formed`, `extrusion`,
`girder_fabricated`, `chassis_rail`, `body_member`, `plate`) maps deterministically onto one `Section` variant whose
properties are computed once at assembly (or after corrosion wall loss `Δt_corr`) from geometry alone:

- **`Rectangle { y, z }`**, **`Round { diameter }`**, **`Tube { outer_diameter, wall }`** *(existing)*
- **`HollowBox { y, z, wall_y, wall_z, corner_r }`** (`tube_structural` SHS/RHS, `girder_fabricated` box booms, boxed `chassis_rail`)
- **`ISection { depth, width, t_web, t_flange, root_r }`** (`beam_rolled` IPE/HEA/HEB/HEM, plate girders)
- **`Channel { depth, width, t_web, t_flange }`** (`beam_rolled` UPN/UPE, open `chassis_rail` C-rails, `section_formed`)
- **`Angle { leg_y, leg_z, wall }`** (`beam_rolled` L-sections, `lattice_section` chords/lacing)
- **`HatSection { depth, crown, lip, wall }`** (`body_member` sills/pillars, `section_formed` stiffeners)
- **`PlateStrip { width, thickness }`** (`plate`, `gusset`, `pin_lug` cheek sections)

From any `Section`, `SectionProps` caches 13 scalars (`104 B`, shared across identical catalogue instances):
area $A$, shear areas $(A_{vy}, A_{vz})$, elastic second moments $(I_y, I_z)$, elastic section moduli $(W_{el,y}, W_{el,z})$,
plastic section moduli $(W_{pl,y}, W_{pl,z})$, Saint-Venant torsion constant $J$, warping constant $I_w$, torsional
modulus $W_t$, and worst flat plate slenderness $(c/t)_{\max}$ for local buckling.

### 2.2 Combined stress and open-section warping torsion

Given a `JointLoad { force: (N, V_y, V_z), moment: (T, M_y, M_z) }` in the member's local frame (`x` axial):

1. **Normal stress (axial + biaxial bending + warping bimoment):**
   For closed sections (`Round`, `Tube`, `HollowBox`), Saint-Venant shear carries torsion (`τ_t = T / (2 A_m t_min)` via
   Bredt–Batho for thin-walled closed boxes, Gere & Goodno §3.10). For **open sections** (`ISection`, `Channel`,
   `Angle`, `HatSection`), Saint-Venant $J \approx \frac{1}{3}\sum b_i t_i^3$ is tiny; restrained ends develop a
   warping bimoment $B_\omega \approx T \cdot \frac{\tanh(\kappa L / 2)}{\kappa}$ with $\kappa = \sqrt{G J / (E I_w)}$
   (Timoshenko & Gere, *Theory of Elastic Stability*, ch. 5; EN 1993-1-1 §6.2.7), adding longitudinal flange-tip warping
   stress $\sigma_\omega = |B_\omega| \omega_{\max} / I_w$:
   ```text
   σ_max = |N| / A + |M_y| / W_el,y + |M_z| / W_el,z + σ_ω
   ```
   This reproduces why an open I-beam or C-channel ladder frame twists readily compared to a boxed rail of equal mass
   (`docs/catalogue/structure.md`). As built (decision §810): `Section::I` and `Section::Box` in `kn-structure`'s `member/steel.rs`;
   `Section::Channel`, `Angle` and `Hat` (decision §1210) in `member/folded.rs`, off their plates' middle line (`thin.rs`).
2. **Shear stress (transverse + torsional):**
   ```text
   τ_web = √( (V_y / A_vy)² + (V_z / A_vz)² ) + τ_t,web
   τ_fl  = τ_t,flange
   ```
3. **Von Mises equivalent stress (Gere & Goodno §7.4):**
   Checked at both the extreme bending fibre and the web/shear centre:
   ```text
   σ_vm = max( √(σ_max² + 3 τ_fl²),  √( (|N|/A)² + 3 τ_web² ) )
   ```
4. **Principal stress for brittle materials** (`CONCRETE`, grey cast iron `EN-GJL-250`, glass, ceramics):
   Rankine maximum principal tensile stress $\sigma_1 = \frac{1}{2}\sigma_x + \sqrt{(\frac{1}{2}\sigma_x)^2 + \tau^2}$
   governs tensile cracking (compression strength $f_{c} \gg f_{t}$ is tracked separately on `Material`).
   **As built** (decision §1173): `Material::crushes`, and `kn_structure::Section::stress` for both.

---

## 3. Yield, plastic hinges and buckling

### 3.1 Yield interaction surface and plastic hinges

A real steel boom, bumper or ladder rail does not stay perfectly straight up to $\sigma_u$ and then snap cleanly like
chalk — it **yields first** ($M_y = W_{el} f_y$), forms a **plastic hinge** at $M_p = W_{pl} f_y$, bends permanently,
strain-hardens, and tears only when plastic rotation exceeds its ductility capacity $\theta_u$.

- **Dimensionless interaction function $\Phi$ (EN 1993-1-1 §6.2.9; Orbison, McGuire & Abel 1982, *Comput. Methods Appl. Mech. Eng.* 33(1–3)):**
  Let $n = N / N_{pl}$ ($N_{pl} = A f_y$), $m_y = M_y / M_{pl,y}$, $m_z = M_z / M_{pl,z}$, $v = \sqrt{(V_y/V_{pl,y})^2 + (V_z/V_{pl,z})^2}$,
  and $t = T / T_{pl}$ ($V_{pl} = A_v f_y / \sqrt{3}$). Shear and torsion reduce the effective yield stress for bending/axial
  when $\rho_v = \max(0, 2\sqrt{v^2 + t^2} - 1)^2$ via $f_{y,\text{eff}} = (1 - \rho_v) f_y$ (EN 1993-1-1 §6.2.8). The smooth
  plastic yield surface is:
  ```text
  Φ(n, m_y, m_z) = 1.15 n² + m_y² + m_z⁴ + 3.67 n² m_y² + 3.0 n⁶ m_z² + 4.65 m_y⁴ m_z²  −  1.0
  ```
  (with simpler exact circular/rectangular forms for `Round`/`Rectangle`/`Tube` where analytical $n^2 + \sqrt{m_y^2 + m_z^2} = 1$ holds).
- **Kinematic-hardening plastic hinge law:**
  When $\Phi > 0$ at beam end $e \in \{a, b\}$ (or at an articulated member joint), the member develops an irreversible
  plastic deformation state $\mathbf{q}_p = (\delta_{p,x}, \theta_{p,x}, \theta_{p,y}, \theta_{p,z})$ and back-stress
  $\boldsymbol{\alpha}$ with hardening modulus $H_p = E_t / (1 - E_t / E)$ ($E_t / E \approx 0.015\text{–}0.03$ for structural
  steel S235–S460, $0.008$ for high-strength S960QL, $0.02$ for Al 6061-T6):
  1. **Inside `kn-structure::Frame` (welded rigid groups):** Rather than refactorising $\mathbf{K}$ on every plastic
     increment, a forming hinge is a **rank-1 Sherman–Morrison–Woodbury release** of the held factor (Hager 1989): one
     rotational release with the hinge-zone spring $k_h = H_p$-based hardening stiffness. It costs **one extra
     back-solve when the hinge forms**, after which every solve stays exact; unloading reverts the rank. The yielded
     member then carries $M_p + H_p \theta_p$ and excess load redistributes to parallel redundant members (e.g. a crane
     outrigger box or vehicle subframe). Hinges count toward the same rank budget as breaks (§6.1). The
     initial-stress / pseudo-force method (Zienkiewicz & Taylor, vol. 2, ch. 3) was rejected: on a statically
     indeterminate group it converges at $1 - k_{\text{structure}}/k_{\text{local}}$ an iteration, each a full
     back-solve, and a propped cantilever at 1.4× first hinge needed **128–7,100 solves** against Woodbury's 3
     (estimate, `docs/research/prevalidate-damage-wear.md` §2.2).
  2. **Permanent visible bend:** The accumulated plastic hinge angles $(\theta_{p,y}, \theta_{p,z})$ update the child
     sub-branch's rest offset in the group's visual/collision transform (and on articulated `JointKind::Fixed` joints,
     shift `frame_child` smoothly up to the fracture limit), so **a bent boom or twisted chassis rail visibly stays
     bent** after the load is removed! **Built** (`docs/decisions.md` §533): a joint's tough member
     (`World::set_joint_ductility`) turns on a real hinge that takes its plastic moment, and is a weld again where it
     stops; a group's own bends go in by `World::bend_joint`.
  3. **Ductile fracture criterion:** A plastic hinge fractures when either equivalent plastic strain reaches the
     material's uniform+necking fracture ductility $\varepsilon_f$ (mapped to ultimate plastic hinge rotation
     $\theta_u = \kappa_u L_p$, with plastic hinge length $L_p \approx 0.5 d$ and $\varepsilon_f \approx 0.18\text{–}0.22$
     for S355, $0.10$ for S960QL, $0.08\text{–}0.12$ for Al 6061-T6, $0.005$ for cast iron / brittle welds), **or**
     nominal stress exceeds $f_u$ on the net section.

### 3.2 Buckling (Euler, Johnson, Eurocode 3 curves, LTB and local buckling)

Compressive loads (`N < 0`) check buckling before material yield:

1. **Flexural column buckling (Euler / Johnson & EN 1993-1-1 §6.3.1.2):**
   For effective length $L_e = K L$ ($K = 1.0$ pinned–pinned lattice chord or hydraulic cylinder rod, $K = 0.7$
   fixed–pinned, $K = 0.5$ fixed–fixed welded portal, $K = 2.0$ free cantilever) and minimum radius of gyration
   $r_{\min} = \sqrt{I_{\min} / A}$:
   ```text
   Elastic Euler load:          N_cr = π² E I_min / L_e²
   Slenderness:                 λ    = L_e / r_min,      λ̄ = √(A f_y / N_cr)
   ```
   - *Pure analytical reference (Shigley §4.15):* Euler ($\lambda \ge \lambda_c = \sqrt{2\pi^2 E / f_y}$):
     $N_{\text{Euler}} = N_{cr}$; Johnson parabolic ($\lambda < \lambda_c$):
     $N_{\text{Johnson}} = A f_y [1 - f_y \lambda^2 / (4\pi^2 E)]$.
   - *Imperfection-aware Eurocode 3 buckling reduction $\chi$ (EN 1993-1-1 eq. 6.49, default for rolled/welded steel):*
     ```text
     φ = 0.5 · [1 + α (λ̄ − 0.2) + λ̄²],       χ = min(1.0,  1 / (φ + √(φ² − λ̄²)))
     N_b = χ · A · f_y
     ```
     with imperfection factor $\alpha$ selected by section type ($a_0 = 0.13$ high-strength S460+ hot-finished hollow;
     $a = 0.21$ hot-finished hollow / rolled I strong axis; $b = 0.34$ welded box / rolled I weak axis; $c = 0.49$
     cold-formed hollow & channels/angles; $d = 0.76$ heavy thick-flange welded sections).
   - **Post-buckling snap-through:** Once $-N > N_b$, the member does **not** disappear — it immediately seeds a
     transverse plastic buckle kink at mid-span ($\theta_{\text{buckle}}$) whose axial resistance drops rapidly along the
     Shanley / Murray post-buckling curve $N_{\text{post}}(\delta) = M_p / \max(\delta, e_0)$ (so a buckled crane jib
     lacing bar or hydraulic cylinder rod visibly kinks sideways and loses load capacity, transferring load to adjacent
     chords and triggering realistic progressive lattice collapse!).
2. **Lateral-torsional buckling (LTB, EN 1993-1-1 §6.3.2):**
   Open I/H/channel beams bent about their strong axis over unbraced length $L_b$ compute elastic critical moment
   $M_{cr} = C_1 \frac{\pi^2 E I_z}{L_b^2} \sqrt{\frac{I_w}{I_z} + \frac{L_b^2 G I_t}{\pi^2 E I_z}}$ (Timoshenko & Gere
   ch. 6; $C_1 = 1.0$ uniform moment, $1.13$ uniform load), giving $\bar{\lambda}_{LT} = \sqrt{W_{pl,y} f_y / M_{cr}}$
   and LTB reduction $\chi_{LT}$ with the same Perry–Robertson form.
3. **Local plate/wall buckling (EN 1993-1-5 §4.4 / EN 1993-1-3):**
   Thin-walled boxes, booms (`girder_fabricated`), cold-formed C-sections and chassis webs with flat width-to-thickness
   ratio $c/t$ exceeding Class 3 limits ($\bar{\lambda}_p = \frac{c/t}{28.4 \varepsilon \sqrt{k_\sigma}} > 0.673$,
   $\varepsilon = \sqrt{235\text{ MPa} / f_y}$, $k_\sigma = 4.0$ internal compression plate, $0.43$ outstand flange)
   reduce effective width by Winter's formula:
   ```text
   ρ = (λ̄_p − 0.055 (3 + ψ)) / λ̄_p²    ≤ 1.0
   ```
   reducing effective $A_{\text{eff}}$ and $W_{\text{eff}}$ directly (so a thin-walled fabricated boom without enough
   internal diaphragms buckles its compression flange early, exactly as `docs/catalogue/structure.md` states!).
4. **Hydraulic cylinder rod buckling (`cylinder_hydraulic`):**
   Uses exact stepped-column Euler–Hoblit formula (two moments of inertia: barrel $I_b$ over length $L_b$ and rod $I_r$
   over extended length $L_r$, pinned–pinned $K = 1.0$, ISO 3320) updated whenever rod extension changes by $> 2\%$.
   Buckling a rod bends it permanently and jams the cylinder seal inside the gland!
   **As built (`decisions.md` §622):** `Stepped` and `kn_couple_damage::RodColumn`, checked anew every 0.5 %.

**As built (plan 1.26, `decisions.md` §516).** `Lattice` builds a jib of tubes as a `Frame` and its members as `Struts`.
A strut past its resistance kinks at its middle, bows and carries `M_p / w`; its shortening `2 w² / L` is one more load
case on the frame's own factors, so its neighbours take what it sheds and nothing is factored again. `Struts::settle`
returns every member's load, or nothing once the frame cannot stand. STR-10's jib runs in `kn-structure`'s tests and
folds in `--lab damage`'s bench 1.

**As built (`decisions.md` §692).** `Unbraced` is item 2 (`C₁` 1.35 for a push at the middle), `effective_width` and `Profile::pressed` item 3 for even
pressing (`ψ = 1`). Two beams, one braced, stand on the bench's `tip` station.
In the world a tough member that says how far it runs unheld (`World::set_joint_unheld`, §1211) tips and turns on its rolled weak axis; seven stand on the `unheld` station.

---

## 4. Bolted joints, welds, pins, rivets and bonds

Every placed structural connection (`docs/catalogue/connections.md` §2) carries real failure physics rather than
inheriting an arbitrary joint threshold.

### 4.1 Bolted joints (`M-BOLT`, `M-HUB`, `M-FLANGE`) — VDI 2230-1 & EN 1993-1-8

Each bolt group of $n_b$ bolts (ISO 261 thread pitch $P$, pitch diameter $d_2$, tensile stress area $A_s$, ISO 898-1
property class 8.8 / 10.9 / 12.9 or ISO 3506 A2-70 / A4-80) stores its **actual preload force** $F_M$ (per bolt, set by
the builder's torque spec or the player's `wrench_set` torque wrench in the workshop!):

1. **Tightening torque to preload (VDI 2230 Part 1:2015 §5.4.2; Kellermann–Klein equation):**
   ```text
   M_A = F_M · ( P / (2 π) + 0.5774 · d_2 · μ_G + r_km · μ_K )
   ```
   where $\mu_G$ is thread friction (`0.12–0.16` steel oiled/dry; `0.25–0.40` unlubricated stainless — risking thread
   galling/seizure if $M_A$ exceeds the galling torque!), $\mu_K$ is under-head friction, and $r_{km} = (d_w + d_h)/4$
   is the mean bearing radius. Exceeding 90% proof stress combined with thread torsion yields/stretches the bolt permanently
   (reducing $F_M$ on re-use) or snaps it off during tightening. **As built** (decision §1173): `Nut::that_galls`, `Nut::twists_off`.
2. **Load sharing & joint separation (VDI 2230 §5.2):**
   With bolt resilience $\delta_S$ and clamped-plate resilience $\delta_P$, load factor $\Phi_n = \delta_P / (\delta_S + \delta_P)$
   (typically `0.15–0.35`). Under external axial tension $F_A$ per bolt:
   - While clamping force $F_K = F_M - (1 - \Phi_n) F_A > 0$, the joint remains closed and the bolt sees only
     $F_S = F_M + \Phi_n F_A$ (dramatically reducing bolt fatigue amplitude!).
   - Once $F_K \le 0$, the flange **gapes open** (visible gap + fluid flange weep on `F-FLANGE`!), and the bolt carries
     the full external load $F_S = F_A$ until tensile fracture at $F_{t,u} = A_s R_m$.
3. **Friction slip, bearing & shear-off (EN 1993-1-8 §3.6.1 Table 3.4 & §3.9):**
   - **Slip resistance** (Category B/C friction-grip & wheel hubs `M-HUB`): $F_{s,R} = \mu_f F_K$ ($\mu_f = 0.20\text{–}0.50$
     by surface finish: painted `0.20`, bare mill scale `0.30`, grit-blasted `0.50`).
   - Once transverse shear $F_V > F_{s,R}$, the joint **slips into hole clearance** (emitting a sharp metallic *crack/pop*
     sound and tiny permanent alignment shift) and loads the bolt shank in **shear** ($F_{v,u} = \alpha_v R_m A_s$ per
     shear plane, per EN 1993-1-8 Table 3.4: $\alpha_v = 0.60$ through the unthreaded shank (any class) or through the threads for 4.6/5.6/8.8, $0.50$ through the threads for 10.9) and
     the plate in **bearing/tear-out** ($F_{b,u} = k_1 \alpha_b f_{u,\text{plate}} d t$, accounting for edge distance $e_1$
     and pitch $p_1$).
   - **Combined tension + shear interaction (EN 1993-1-8 Table 3.4):**
     ```text
     F_v / F_v,u + F_t / (1.4 F_t,u) ≤ 1.0     and     F_t / F_t,u ≤ 1.0
     ```
4. **Vibration self-loosening (Junker 1969, SAE 690055; Pai & Hess 2002):**
   When an under-torqued bolt (low $F_M$, no prevailing-torque locknut ISO 7040 or threadlocker) experiences repeated
   transverse slip cycles ($F_V > \mu_f F_K$), each slip micro-cycle unwinds preload by
   $\Delta F_M = -k_{\text{Junker}} \frac{P}{2\pi r_{km}} (F_V - \mu_f F_K) / \delta_{\text{tot}}$ until the nut walks
   loose — reproducing loose wheel nuts (`M-HUB` wobbling wheel!) and loose chassis bolts naturally from under-torque!
   **As built (§691):** `Nut` turns back by `θ = k s / r_km` with the slip `s` itself, `k = 0.005` fitted to DIN 65151's curves; `WheelNuts` slips a wheel on its hub.
   **As built (`decisions.md` §678):** `kn_structure::Flange` weeps by its gasket (item 2) and `kn_couple_damage::FlangeLeak` drains its line.
5. **Shear bolts (`torque_limiter`, `pto.md`):**
   Modelled as a single un-preloaded precision bolt in double shear at known radius $r_{\text{pin}}$ with calibrated
   $\tau_{\text{shear}} = \alpha_v R_m$ (verified by `DT-07` in [`machines-drivetrain.md`](machines-drivetrain.md)); fitting
   a Class 10.9 bolt into a Class 8.8 shear-bolt slot raises release torque by ~30% and lets the PTO shock break the
   gearbox instead (`docs/catalogue/README.md`).

### 4.2 Welds (`M-WELD`) — Eurocode 3 (EN 1993-1-8), AWS D1.1 & EN 1999-1-1

1. **Fillet and partial-penetration butt welds (EN 1993-1-8 §4.5.3.2 directional method):**
   A weld seam of throat thickness $a$ and length $L_w$ resolves its transmitted force/moment into stress components on
   the throat plane: normal $\sigma_\perp$, transverse shear $\tau_\perp$, and longitudinal shear $\tau_\parallel$:
   ```text
   σ_w,eq = √( σ_⊥² + 3 (τ_⊥² + τ_∥²) )
   Failure (characteristic physical strength):   σ_w,eq ≥ f_u / β_w    or    |σ_⊥| ≥ 0.9 f_u
   ```
   with correlation factor $\beta_w = 0.80$ (S235), $0.85$ (S275), $0.90$ (S355), $1.00$ (S420–S460+); engineering-view
   design check displays the factored utilisation with $\gamma_{M2} = 1.25$ (EN 1993-1-8) or AWS D1.1 throat allowable
   $0.30 F_{EXX}$ (`E70XX`: $F_{EXX} = 480\text{ MPa}$), while real in-world physical fracture occurs at the unfactored
   **mean** strength, with per-part seeded scatter in career (`damage-wear.md` §9.2, decision 6; the characteristic
   minimum is only for the engineering view's design check) (multiplied by ISO 5817 quality factor: Level B `1.00`, Level C `0.90`, Level D `0.78`).
   - **From beam-end wrench to throat stresses.** A welded joint in a `Frame` is a beam from one part's centre to the
     other's, so **its stiffness comes from the parts** (each half-length uses its own part's section), and **its
     strength comes from the seam**. The beam-end wrench at the seam is resolved into $\sigma_\perp$, $\tau_\perp$ and
     $\tau_\parallel$ through the seam's line properties per unit throat (Blodgett 1966; Shigley table 9-2: $A_w$,
     $S_w = b d + d^2/3$ for a box all round, $J_w$), divided by its throat $a$, and checked at the seam's corners.
     Throat, ISO 5817 level and, for heat-treated aluminium, the HAZ check (item 2) all enter.
   - **What this changes.** An undersized weld then fails brittle before the member yields; a right-sized one lets the
     member hinge first. On an SHS 100×100×5 S355 cantilever 1 m long, welded all round, the weld breaks at about
     14.7 kN ($a = 3$ mm) and 19.6 kN ($a = 4$ mm), both before first yield at 20.35 kN; at $a = 5$ mm a hinge forms at
     24.05 kN and the weld goes after about 2.0 mrad of hinge rotation (the research's `cantilever.py`; validation case
     STR-11).
   - **Today's core is not this.** `kn-structure/src/member.rs` checks a weld as a beam of a declared section, at
     $\sigma_{vm}$ of the outer fibre against the material's ultimate strength: no throat, elastic until it snaps at
     $W_{el} f_u$, yield reported but changing nothing. Phase 1g replaces it.
2. **Aluminium weld HAZ softening (EN 1999-1-1 §6.1.6):**
   Heat-treated 6000/7000-series alloys (`6061-T6`, `6082-T6`) lose strength inside the 20–30 mm heat-affected zone
   adjacent to TIG/MIG welds ($\rho_{o,\text{haz}} = 0.50\text{–}0.65$, so `6082-T6` drops from $f_o = 260\text{ MPa}$ to
   $\sim 125\text{ MPa}$ at the weld toe). Non-heat-treated marine `5083` retains $\rho_{o,\text{haz}} \approx 0.95$.
   **As built (§692):** `Tempered`, by table 3.2b's strengths: 5083-O keeps all of its own, its hardened H116 falls to O's (0.58).
3. **Resistance spot welds (`body_member`, `panel_skin`):**
   Nugget diameter $d_n$ (4–7 mm) checked against coupled shear ($F_s$) and cross-tension/peel ($F_n$) elliptical
   criterion (Lin et al. 2002, *Int. J. Solids Struct.* 39(1)): $(F_s / F_{s,u})^2 + (F_n / F_{n,u})^2 \ge 1$ with peel strength
   $F_{n,u} \approx 0.25\text{–}0.40 F_{s,u}$ (so sheet-metal flanges unzip realistically in crashes!).

### 4.3 Pin lugs (`M-PIN`), rivets (`M-RIVET`) and structural bonds (`M-BOND`)

- **Pin lugs (`pin_lug`, ASME BTH-1:2020 §3-3.3):** Four explicit limit states evaluated from pin diameter $D_p$, hole
  diameter $D_h$, plate thickness $t$, net width $b_{\text{eff}}$ and end distance $a_e$: (1) net-section tension
  $P_t = 2 t b_{\text{eff}} f_u C_r$, (2) single-plane fracture beyond pin, (3) double-plane shear tear-out
  $P_v = 2 t (a_e + D_p/2 (1 - \cos\phi)) \cdot 0.70 f_u$, and (4) bearing/dishing $P_b = 1.8 D_p t f_y$.
- **Solid/blind rivets (`M-RIVET`, aircraft/boat skins & truck lockbolts):** Double/single shear + sheet bearing tear-out
  (MMPDS / EN 1999-1-1).
- **Structural adhesive bonds (`M-BOND`, windscreen urethane, composite skins):** Quadratic peel-and-shear criterion
  $(\sigma_{\text{peel}} / \sigma_{p,u})^2 + (\tau / \tau_u)^2 \ge 1$ with low peel strength ($\sigma_{p,u} \ll \tau_u$),
  plus thermal softening above glass transition $T_g$.

---

## 5. Fatigue (S–N curves, Miner's rule and ASTM E1049 rainflow counting)

Plan §17.6a explicitly requires **fatigue on every member, not only welds**, particularly for cranes, excavator booms,
chassis rails, slewing-ring bolts, and aircraft/boat structures.

### 5.1 S–N (Wöhler) curves and mean-stress correction

1. **Steel structural details & welds (EN 1993-1-9:2005 §7.1):**
   Each structural hot-spot carries a **detail category** $\Delta \sigma_C$ (nominal stress range at $N_C = 2 \times 10^6$
   cycles, e.g. `160 MPa` rolled base metal, `112 MPa` full-penetration ground butt weld, `90 MPa` drilled bolt hole,
   `100 MPa` continuous longitudinal fillet weld or boom box seam welded by hand (`125 MPa` automatic, `112 MPa`
   automatic with stop/start positions; EN 1993-1-9 Table 8.2), `80 MPa` intermittent longitudinal fillet weld,
   `56 MPa` transverse cover-plate end, `50 MPa` bolt threads in
   tension, `36 MPa` partial-penetration fillet weld in tension):
   ```text
   Constant-amplitude fatigue limit (CAFL) at N_D = 5 × 10⁶:   Δσ_D = Δσ_C · (2 / 5)^(1/3) = 0.737 · Δσ_C
   Cut-off limit at N_L = 10⁸:                                  Δσ_L = Δσ_D · (5 / 100)^(1/5) = 0.549 · Δσ_D

   Cycles to failure N(Δσ):
     Δσ ≥ Δσ_D:           N = 2 × 10⁶ · (Δσ_C / Δσ)³           (slope m₁ = 3)
     Δσ_L ≤ Δσ < Δσ_D:    N = 5 × 10⁶ · (Δσ_D / Δσ)⁵           (slope m₂ = 5)
     Δσ < Δσ_L:           N = ∞                                 (below cut-off: zero damage)
   ```
   (For shear stress ranges on welds/bolts, EN 1993-1-9 uses $m = 5$ up to $N_L = 10^8$.)
2. **Aluminium alloys (EN 1999-1-3):**
   EN 1999-1-3 gives aluminium details a constant-amplitude fatigue limit $\Delta\sigma_D$ at $5\times 10^6$ cycles and a
   **cut-off limit $\Delta\sigma_L$ at $N_L = 10^8$**, with slopes $m_1 = 3\text{–}4$ and $m_2 = m_1 + 2$ (for example
   $\Delta\sigma_C = 18$ MPa, $m_1 = 3.37$ gives $\Delta\sigma_L = 7.9$ MPa; TALAT 2402). Below $\Delta\sigma_L$ an
   aluminium detail takes no damage, exactly as a steel one does; the first design's "no cut-off" and its 2 MPa noise
   deadband are dropped (`docs/research/verified-reference-data-B.md` correction 2).
3. **Mean-stress correction:**
   - **As-welded joints:** High tensile residual stress from welding means stress ratio $R = \sigma_{\min}/\sigma_{\max}$
     is effectively high regardless of mean load; EN 1993-1-9 uses full range $\Delta\sigma$ directly (with a `0.6×`
     compression factor only for stress-relieved base metal).
   - **Unwelded base members, shafts, bolts and springs:** **Modified Goodman** relation (Shigley §6.12):
     ```text
     Δσ_eff = Δσ / max(0.1,  1 − max(0, σ_m) / f_u)
     ```
     (compressive mean stress $\sigma_m < 0$ is clamped to `0` so compression never artificially invents infinite life).

### 5.2 Streaming 4-point Rainflow Counting (ASTM E1049-85 §5.4.4)

Storing a full time-history of stresses per member would explode memory on 100,000-part machines. Instead, every tracked
fatigue hot-spot runs an **online, bounded-memory 4-point streaming rainflow counter** (Downing & Socie 1982,
*Int. J. Fatigue* 4(1); Amzallag et al. 1994). Its cycle counts are identical to ASTM E1049-85 §5.4.4 until the
32-slot stack flushes; that is rare, and a 400,000-sample narrow-band run that flushed 35 times was off by about
1e-5 of damage (research estimate, `docs/research/prevalidate-damage-wear.md` §2.3):

1. **Peak/valley filter with hysteresis deadband:** Only turning points separated by $|\sigma_{\text{new}} - \sigma_{\text{last}}| > \Delta\sigma_{\text{gate}}$
   (`0.25 · Δσ_L`, i.e., far below any damaging range) enter the fixed-size `stack: [f32; 32]` (`len: u8`).
2. **4-point extraction rule:** Whenever `len >= 4`, let the top four values be `(s0, s1, s2, s3)` and ranges
   `r1 = |s0 - s1|`, `r2 = |s1 - s2|`, `r3 = |s2 - s3|`. While `r2 <= r1 && r2 <= r3`:
   - Extract **1 full cycle** with range `Δσ = r2` and mean `σ_m = 0.5 * (s1 + s2)`;
   - Accumulate **Palmgren–Miner damage** $D \mathrel{+}= 1 / N(\Delta\sigma_{\text{eff}})$ (Miner 1945, *ASME J. Appl. Mech.* 12);
   - Pop `s1` and `s2` from the stack and repeat.
3. **Bounded stack:** Extracted interior reversals collapse, so the stack usually stays short, but narrow-band
   histories do fill it (35 flushes in 400,000 samples in the research run). If `len == 32`, the oldest pair is
   flushed as a half-cycle (`0.5 / N`) so memory is strictly $O(1)$ (`144 B` per active hot-spot). The Miner sum
   $D$ is **`f64`**: in `f32`, an increment of 1e-8 added to $D \ge 0.25$ adds nothing, and at $N = 3 \times 10^7$
   rounding counts 89–179 % of the damage, exactly in the high-cycle range that decides a crane's life.
4. **Which loads it reads.** The stress history comes from the group's **modal response** (§7.2), never from raw
   per-step contact peaks: a single 872 × ultimate one-step reading gives Miner $D = 6.7 \times 10^4$, and even a
   10 × spike gives 0.10. Fatigue reads the same physically filtered loads as fracture.
5. **Skip what cannot damage, defer the rest.** Each weld tracks a long-horizon bound on its stress range; below its
   cut-off $\Delta\sigma_L$ a steel detail takes no damage, exactly (EN 1993-1-9 §7.1), and an aluminium one likewise
   below its own $\Delta\sigma_L$ (EN 1999-1-3), so it is skipped. Everything else is evaluated off the critical path
   (§7.2).
6. **Accelerated-time & time-skip fatigue:** For repetitive duty cycles (e.g. a crane or pump running through a time skip
   or accelerated-year stress scene), each hot-spot records its rolling duty-cycle damage rate $\dot{D}_{\text{duty}}$
   over the last complete operating cycle so multi-day skips integrate $\Delta D = \dot{D}_{\text{duty}} \Delta t$
   analytically in $O(1)$!

### 5.3 Progressive visible crack growth ($D \in [0.75, 1.0]$)

Instead of an invisible counter snapping suddenly at $D = 1.0$:
- **$D < 0.75$:** Micro-crack initiation phase (invisible externally; readable in engineering view as remaining fatigue
  life fraction `1 - D` and cycle count).
- **$0.75 \le D < 1.0$:** Macro-crack propagation phase (Paris's law effective crack area ratio $a/a_c = ((D - 0.75)/0.25)^2$):
  1. A **visible fatigue crack decal** grows at the exact weld toe / bolt hole / boom hot-spot (visible during on-foot
     workshop inspection!).
  2. Effective section modulus and stiffness scale by $(1 - 0.5 (a/a_c))$ and residual static strength falls to
     $f_{u,\text{res}} = f_u (1 - 0.65 (a/a_c))$ — so a cracked crane boom creaks audibly, deflects more, and can now
     snap under a normal working lift!
     **As built** (decision §1174): `kn_couple_damage::cracked`.
- **$D \ge 1.0$:** Fatigue fracture triggers immediate member/weld separation.

**As built (plan 1.26, `decisions.md` §351).** `kn-fatigue` (damage, rank 12) holds the S–N curves (`Curve::steel`,
`shear`, `aluminium`), the three mean-stress corrections (`Mean::Welded`, `Relieved` at EN 1993-1-9 §7.2.1(2)'s 60 %
compressive share, `Goodman`), the streaming four-point `Rainflow` gated at a quarter of the cut-off, the `HotSpot`
with its `f64` Miner sum, its duty rate and `advance_calendar(elapsed, segments)`, and the crack `Stage` of §5.3. The
stack holds `f64` turning points, not `f32` (280 B a hot-spot): the workspace forbids `as` casts, and in `f64` the
stream matches the offline count exactly until the stack sheds. A segment of a skip is a duration and the share of it
spent on the recorded duty; Miner's sum is linear in cycles, so the skip is exact in any order, stops at fracture and
reports when the crack showed and when the hot-spot broke. STR-06, STR-07 and STR-10's fatigue year run in its tests;
the year is a hand-built lift history. STR-10's jib is §3.2's. In play a welded body's toes are fed by the world
(`kn_couple_damage::WeldFatigue`, `decisions.md` §519): every step, not at 60 Hz, its modes those of the group as it is held.

---

## 6. Hitch-free fracture and rigid-group re-splitting

Breaking a welded group inside a 100,000-part vehicle or a 2,000-member collapsing bridge must **never stall the 16.7 ms
frame** (`PLAN.md` §17.1a, §17.3; `decisions.md` §17 #56).

### 6.1 Incremental re-split algorithm

A welded rigid group `G` maintains:
- Its part list `nodes: Vec<PartNode>` (each with local `at`, `mass`, `inertia`, `shape_idx`);
- Its weld/bolt adjacency graph `edges: Vec<FrameEdge>` (each with `a, b, intact: bool, kind, damage`);
- Its factorised `kn_structure::Frame` (shared via `Arc<Frame>` across identical intact groups, cloned on first
  mutation).

When one or more edges fracture (`intact = false`) at step $k$:
1. **Local BFS / Union-Find split check ($O(\text{smaller component})$):**
   Start two alternating BFS waves from broken edge endpoints `a` and `b` simultaneously!
   - If the waves meet (redundant loop weld broke, structure still connected): **zero body split!** Mark edge broken,
     update the `Frame` stiffness via **Sherman–Morrison–Woodbury low-rank update** (Hager 1989). Its cost is the extra
     back-solves, one a rank column: a weld whose loop survives is rank 6 (a beam's 12 × 12 stiffness has rank 6); a
     part that detaches (two welds) is rank 18, and the detached piece must be grounded with 6 more columns or split
     into its own group. **Estimates** (research, priced from scene I's measured 1.17 thread-ms a chassis back-solve;
     `docs/research/prevalidate-damage-wear.md` §1.3):

     | Break in a group of | Woodbury (extra back-solves) | Refactor (numeric) |
     | --- | --- | --- |
     | 1,330 nodes (scene I chassis) | 6–18 solves = 7–21 thread-ms; **1.2–2.5 ms wall** on 6–10 threads | 86 ms: background only |
     | 300 nodes, plate-like | ~1.5–4 thread-ms | 9 ms |
     | 100 nodes, plate-like | ~0.3–1 thread-ms | 1.8 ms: in frame is fine |
     | lattice member group (tree or chain, ≤ 50 nodes) | — | µs; or tree statics, no factor |

     **Rank budget.** After $k$ breaks and hinges in one group, every later solve pays $2n(6k)$ extra flops; at about
     5–10 breaks (rank 30–60) that doubles the solve. Past that rank a **background refactor** starts and is taken up
     at a fixed step count (the existing 480-step rule), never by wall clock. Woodbury keeps **every weld checked** in
     between: no group is left unchecked while its refactor runs, which is exactly when a cascade would happen.
     **Keep groups small:** a welded group over about 300 plate-like nodes is split into substructures joined at
     interface nodes (Guyan 1965; Craig & Bampton 1968), so a break refactors one substructure and the small interface
     system.
   - If one wave exhausts first, it has identified the **smaller detached piece `S`** in time proportional strictly to
     $|S|$ (never scanning the 99,990 parts that remained attached!).
2. **Exact mass & inertia split ($O(|S|)$ via Steiner's parallel-axis theorem):**
   Compute `S`'s mass $m_S$, centre of mass $\mathbf{c}_S$, and inertia tensor $\mathbf{I}_S$ directly from `S`'s parts.
   Subtract `S`'s exact contribution from the parent group `P` using parallel-axis subtraction:
   ```text
   m_P' = m_P − m_S
   c_P' = (m_P c_P − m_S c_S) / m_P'
   I_P' = I_P + m_P (|d_P|² I − d_P d_Pᵀ) − [ I_S + m_S (|d_S|² I − d_S d_Sᵀ) ]
   ```
   (with $d_P = c_P - c_P'$ and $d_S = c_S - c_P'$; if $m_S / m_P > 0.35$, recompute `P` directly to avoid catastrophic
   cancellation!). `kn-structure` computes this split as plain data; `kn-physics::World` applies it (`set_mass`, the
   compound collider and the spawn below), because `kn-structure` (physics 11) sits below `kn-physics` (14) and never calls it.
3. **Exact momentum-conserving spawn of `S`:**
   Spawn `S` as a new dynamic rigid body in `kn-physics` at world pose `T_S = T_P ∘ Pose(c_S, R_S)` with exact inherited
   rigid velocity:
   ```text
   v_S = v_P + ω_P × (R_P (c_S − c_P)),      ω_S = ω_P
   ```
   - **Zero phantom impulse:** Any joint or contact attached to parts in `S` is migrated to `S`'s `BodyId` before the
     next narrow-phase pass.
   - **Zero energy injection:** Total linear momentum, angular momentum and kinetic energy are conserved to `< 1e-12`
     across the split!
   - **Floating/sinking/burning debris (`PLAN.md` §17.6a):** Because `S` is a full `kn-physics` body carrying its real
     part materials, shapes and `HydroMesh` triangles, broken wooden/foam/sealed pieces float and steel chunks sink
     automatically in `kn-hydro`!
4. **Event-to-event breaking under a work-unit cap:**
   Overstressed welds do **not** all break at once. Breaking every overloaded weld on the same step keeps load on
   welds whose load path the first break already cut: a chain of 10 welded parts spiked to 3 × ultimate at the root
   loses 7 welds into 8 bodies all at once, but exactly 1 weld event to event (research, `impulse_spike.py`). That is
   the 1,005 welds into 857 pieces of `decisions.md` §20. For each group on each check:
   1. break the weld with the highest utilisation past 1;
   2. re-solve by Woodbury (step 1);
   3. repeat while any weld is past 1, within the group's **deterministic work units** (never wall clock).

   What remains waits for the next step, in `(utilisation_quantised, group_id, weld_id)` order. A crack front then runs
   at most a few welds a step, which is physical for ductile tearing and harmless for brittle failure; a real cascade
   still happens, over a few steps. During a massive collapse (Scene DW1), a frame's budget after the rest of the scene
   buys about **2–3 chassis-size breaks or 30–60 breaks in 100-node groups** (estimate); background refactors of newly
   split sub-groups are prioritised by group kinetic energy + external load in `(priority_quantised, group_id)` order
   and taken up at fixed steps. Results are bit-identical at 1 and 10 threads: Woodbury columns are solved in sorted
   rank order and the small capacitance system in fixed order, as `solve_block` already is.

---

## 7. Data layout, solver interface and cadence

### 7.1 Cache-friendly SoA storage & hot-spot tiering

For a 100,000-part structure, tracking full rainflow stacks on unloaded trim clips or buried deck planks would waste RAM
and CPU. We use a **two-tier structural hot-spot layout**:

| Table | Record size | Who gets an entry | Memory for 100,000 parts |
| --- | --- | --- | --- |
| `MemberSpec` (shared immutable archetype) | `128 B` | Deduplicated by `(Section, Material, DetailCat)` | `< 256 KB` |
| `EdgeState` (flat `Vec`, indexed by `EdgeId`) | `48 B` | Every structural weld, bolt group, pin, member end: `member_spec: u32`, `conn_kind: u8`, `flags: u8`, `preload_kn: f32`, `plastic_rot: [f32; 3]`, `fatigue_damage: f64` (Miner sum; `f32` loses increments of 1e-8 at $D \ge 0.25$), `corr_loss_mm: f32`, `hotspot_idx: u32` (`u32::MAX` if inactive) | `~5.2 MB` for 100k edges |
| `FatigueHotspot` (lazy-allocated `Vec`) | `160 B` | Allocated **on demand** only when an edge's stress first exceeds `0.35 · Δσ_L` (`~10–20%` of edges in a working machine!) | `1.6–3.2 MB` for 10k–20k active hot-spots |
| `Frame` LU factors (`kn-sparse`) | **`~9.4 KB / node`** plate-like (scene I measured: 1.04 M entries × 12 B / 1,330 nodes); `~1–2 KB / node` lattice or chain | Cached & shared by `Arc<Frame>` across identical groups; only active/awake loaded groups solve; groups over ~300 plate-like nodes substructured (§6.1) | **`0.1–0.9 GB`** for 100k unique nodes (lattice to plate; estimate) unless groups are capped or substructured |
| Influence tables (fracture screen, §7.2) | welds × 8 components × modes, `f64` | Full tables only for shared shapes and groups with few ports; elsewhere the per-weld bound row (welds × modes) | `6.9 MB` a shared scene I chassis; `~270 MB` for 100k welds in unique groups (estimate) |

### 7.2 Solver cadence

- **Articulated tree & loop joints (`kn-physics`):** Read at **240 Hz** (inside `World::read_loads`). Their 240 Hz
  loads carry contact chatter, so fracture and rainflow read them through the same energy-equivalent impact rule and
  modal (or physically filtered) response as welds below, never raw per-step peaks. Their members' stresses need a
  section: `Member` exists for this.
- **Loads are physical, never one step's λ/h.** A contact's force read as its impulse over the step grows as $1/h$
  for a stiff impact, so the break decision would depend on the step, the substep count and the contact's tuning, not
  on the steel: 400 kg dropped 2 m on SHS 100×5 fixed–fixed over 2 m reads 5.6 × ultimate at 240 Hz and 22 × at
  960 Hz, against a physical 4.4 (research, `impulse_spike.py`). This is the signature of #59. So every check,
  fracture and fatigue alike, reads:
  1. **On impact,** the **energy-equivalent static load** $F = k_s \delta$ with
     $\delta = m_{\text{eff}} v_n / \sqrt{(m_{\text{eff}} + m_s) k_s}$, where $v_n$ and $m_{\text{eff}}$ come from the
     contact row and $k_s$, $m_s$ are the group's local stiffness and modal mass at the contact node, read once from
     the held factor (Gere & Goodno §2.8, with the shared-momentum correction). It does not depend on $h$.
  2. **Sustained loads** through the group's **modal response**: its 1–3 lowest modes, from a Lanczos or subspace solve
     on the held factor at build time, each a 2nd-order filter on its modal force integrated exactly (zero-order
     hold), damping 1–3 % for welded steel. Stress = static influence × loads + Σ $(q_k - q_{k,\text{static}})$ × the
     mode's stress shape; about one more influence column a mode. This also removes contact chatter physically.
     Without it, fatigue on road input is **6.5–11.4 times too low** for first modes at 25–6 Hz (research estimate),
     the band where chassis, booms and jibs have theirs.
  3. **Spawn at rest** on the ground (a static pre-solve), so loading a scene is not a drop, and wheels carry the real
     tyre's compliance.
- **Rigid-group `Frame` solves (`kn-structure`):**
  - **Asleep groups:** `0` solves (cost `0.00 ms`).
  - **Awake groups:** fracture checked at **60 Hz** (every 4th physics step) through **influence tables** over the
    group's load modes (scene I: 6 × 6 port wrenches + 6 centrifugal = 42 modes), screened by the triangle bound
    $\sum_j w_j |G_{bj}| \cdot |c|$ at **0.5 of ultimate** (sends about 11 % of welds to full evaluation). The
    Cauchy–Schwarz bound $\lVert G_b \rVert \lVert c \rVert$ is not used: the modes mix N, N·m and rad²/s², and it
    flags every weld. **Estimate: scene I's checks 8.4 ms (measured) → 0.6–1.8 ms** a frame. A contact at a node that
    is not a port (a crash, a rock under the frame) falls back to an LU back-solve for that group on that check.
  - **Impacts** promote the group to that 240 Hz step with the energy-equivalent load above, so crash fracture
    happens on the impact step.
  - **Fatigue is off the critical path.** Each awake group records its mode coefficients a check (336 B; about
    20 KB/s a group); a background job evaluates hot-spot stresses and rainflow and commits the damage at fixed step
    boundaries (every 240 steps). Deterministic, the same CPU off the frame, and a crack still appears within a second
    of its cause. **Estimate:** about 0.1 ms on the frame plus 0.2–3 ms of background CPU for scene I, to be measured;
    evaluated on the frame it would be 2.1–6.2 ms.

---

## 8. Validation cases (`STR-01` to `STR-16`) and edge cases

### 8.1 Validation table

| ID | Test case | Inputs | Hand / published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **STR-01** | Combined axial + bending on rolled `IPE 200` S355 | $A = 28.5\text{ cm}^2$, $I_y = 1943\text{ cm}^4$, $h = 200\text{ mm}$, $N = 100\text{ kN}$, $M_y = 50\text{ kN}\cdot\text{m}$ | Gere & Goodno §§1, 5, 7: $\sigma_N = 35.09\text{ MPa}$, $\sigma_b = 257.33\text{ MPa}$, $\sigma_{\max} = 292.42\text{ MPa}$ ($82.37\%$ yield) | `0.1%` | **CI** |
| **STR-02** | Plastic hinge & permanent bend on `SHS 100×100×5` S355 cantilever | $W_{el} = 57.32\text{ cm}^3$, $W_{pl} = 67.75\text{ cm}^3$, $f_y = 355\text{ MPa}$; loaded to $1.10\,M_p$ then unloaded | EN 1993-1-1 §6.2.5: elastic limit $M_y = 20.35\text{ kN}\cdot\text{m}$, plastic hinge $M_p = 24.05\text{ kN}\cdot\text{m}$ (shape factor $1.182$); permanent residual angle $\theta_p > 0$ retained after unload | `0.5%` on $M_y, M_p$; exact residual sign | **CI** |
| **STR-03** | Euler, Johnson & EN 1993-1-1 buckling of `CHS 60.3×3.2` S355 | $A = 5.740\text{ cm}^2$, $I = 23.468\text{ cm}^4$, $r = 20.22\text{ mm}$, $E = 210\text{ GPa}$, $K = 1.0$: (a) $L = 3.0\text{ m}$ ($\lambda = 148.4 > \lambda_c = 108.1$); (b) $L = 1.0\text{ m}$ ($\lambda = 49.5$, $\bar{\lambda} = 0.647$, curve $a$, $\alpha = 0.21$) | (a) $P_{\text{Euler}} = 54.05\text{ kN}$; (b) $P_{\text{Johnson}} = 182.44\text{ kN}$, EN 1993-1-1 $\chi = 0.8712 \Rightarrow N_b = 177.52\text{ kN}$; post-buckling kink drops load carrying capacity | `0.2%` | **CI** |
| **STR-04** | VDI 2230 bolted joint preload, friction slip & shear-off | M12 Class 10.9 ($P = 1.75\text{ mm}$, $d_2 = 10.863\text{ mm}$, $A_s = 84.3\text{ mm}^2$, $r_{km} = 7.525\text{ mm}$, $\mu_G = \mu_K = 0.14$, $F_M = 61.4\text{ kN}$, faying $\mu_f = 0.30$) | VDI 2230-1 §5.4.2 & EN 1993-1-8 Table 3.4: tightening torque $M_A = 135.70\text{ N}\cdot\text{m}$; friction slip at $F_s = 18.42\text{ kN}$; ultimate shear-off through the threads at $F_{v,u} = 0.50 \cdot 1040 \cdot 84.3 = 43.84\text{ kN}$ | `0.5%` | **CI** |
| **STR-05** | EN 1993-1-8 fillet weld directional throat stress | S355 ($\beta_w = 0.90$, $f_u = 470\text{ MPa}$), throat $a = 6\text{ mm}$, $L = 100\text{ mm}$, transverse shear $F = 120\text{ kN}$ & failure ramp | EN 1993-1-8 §4.5.3.2: $\sigma_\perp = \tau_\perp = 141.42\text{ MPa}$, $\sigma_{w,\text{eq}} = 282.84\text{ MPa}$; physical fracture at $F_u = 221.56\text{ kN}$ ($\sigma_{w,\text{eq}} = 522.22\text{ MPa}$) | `0.2%` | **CI** |
| **STR-06** | Two-block fatigue S–N & Palmgren–Miner life (EN 1993-1-9 Cat 80) | Detail Cat $\Delta\sigma_C = 80\text{ MPa}$ ($\Delta\sigma_D = 58.94$, $\Delta\sigma_L = 32.38\text{ MPa}$): $5\times 10^5$ cycles at $120\text{ MPa}$ + $2\times 10^6$ cycles at $50\text{ MPa}$ | EN 1993-1-9 §7.1: $N_1 = 592\,593$, $N_2 = 11\,385\,093 \Rightarrow D = 0.84375 + 0.17567 = 1.0194$ (fractures during block 2 at $1\,778\,900$ cycles!) | `0.1%` on $D$ & failure cycle | **CI** |
| **STR-07** | Streaming 4-point rainflow counting vs ASTM E1049-85 §5.4.4 | Standard ASTM E1049-85 Fig. 4 sequence `[-2, 1, -3, 5, -1, 3, -4, 4, -2]` (reproduced from memory: verify against the standard); plus 1,000 cycles at 120 MPa (Cat 80) giving $D = 1000/592\,593$ in `f64`, and streaming against offline rainflow on a 400,000-sample random history | Exact cycle count spectrum: `(range 3: 0.5, 4: 1.5, 6: 0.5, 8: 1.0, 9: 0.5)` | Exact (`0` diff); `1e-6` on $D$; `1e-4` streaming against offline | **CI** |
| **STR-08** | Open-section warping torsion (`IPE 200` vs `SHS 100×5`) | Cantilever $L = 2.0\text{ m}$ under tip torque $T = 1.0\text{ kN}\cdot\text{m}$ | Timoshenko & Gere ch. 5: `IPE 200` develops flange warping normal stress $\sigma_\omega$ & $> 20\times$ larger twist than closed `SHS 100×5` of smaller mass | `2%` vs analytical $\tanh(\kappa L/2)$ | **CI** |
| **STR-09** | Rigid-group fracture momentum & mass conservation | Spinning 10-part welded steel assembly ($v_0 = 10\text{ m/s}$, $\omega_0 = 5\text{ rad/s}$) split mid-flight by fracturing central weld | Parallel-axis mass sum $m_P' + m_S = m_0$, total linear & angular momentum and kinetic energy before vs after split | `1e-12` relative | **CI** |
| **STR-10** | Lattice jib progressive collapse & crane boom fatigue year | 12-bay Warren lattice jib compressed to 1st chord buckle + 60 t crane lifting 25,000 duty cycles over 1 simulated year | First diagonal buckles within `1%` of EN 1993-1-1 curve $c$, redistributes load via `Frame`, collapses stably with zero NaN; crane boss weld crack appears at $D = 0.75$ and fails at $D = 1.0$ | `1%` buckle; `0.5%` fatigue life | **Gate** |
| **STR-11** | Weld seam against member yield | `SHS 100×100×5` S355 cantilever, 1 m, all-round fillet $a = 3/4/5/6$ mm, EN 1993-1-8 ($\beta_w = 0.9$, $f_u = 470$ MPa) | Weld breaks at 14.72 / 19.63 / 24.54 / 29.45 kN (research's `cantilever.py`); at 3 and 4 mm before first yield (20.35 kN); at 5 mm after the hinge (24.05 kN) and ~2.0 mrad | `0.5%` on loads; exact event order | **CI** |
| **STR-12** | Plastic hinge by Woodbury | Propped cantilever, mid-span load 1.4 × first hinge, $E_t/E = 0.02$, rigid root | $\theta_p = (3PL/16 - M_p)/(3EI/L + k_h) = 4.69$ mrad; at most 3 back-solves | `1%` | **CI** |
| **STR-13** | Step and substep independence of the load | 400 kg dropped 2 m on `SHS 100×5`, fixed–fixed, 2 m span | Same utilisation at $h$ = 1/240, 1/480, 1/960 and at 1 or 4 substeps; within 10 % of a 1 µs two-mass reference (4.45 × ultimate, elastic) | `5%` between runs | **CI** |
| **STR-14** | Event-to-event breaking | Ten welded parts in a chain, spiked at the tip to 3 × ultimate at the root | Exactly 1 weld breaks | exact | **CI** |
| **STR-15** | Influence screen and Woodbury break | Scene I, influence against direct back-solve on 1,000 random and crash-like states; Woodbury break against refactor (interior weld, detaching corner part) | Agreement; the screen never passes over a weld above its threshold; checks ≤ 1.8 ms a frame; 1 and 10 threads bit-identical; deferred refactor taken up at the fixed step | `1e-10` (influence), `1e-9` (Woodbury) relative; zero misses | **Gate** |
| **STR-16** | Modal response | Harmonic load on a group's first mode | Dynamic load factor $1/\sqrt{(1-r^2)^2 + (2\zeta r)^2}$ (Clough & Penzien) | `1%` | **CI** |

### 8.2 Edge cases

- **Zero-length or degenerate welded parts:** `Element::new` already rejects $L \le 0$; closely coincident part centres
  ($L < 1\text{ mm}$) merge onto one shared structural node rather than generating $1/L^3$ ill-conditioned stiffnesses.
- **Singular sub-group after cascade fracture (mechanism / pin-jointed triangle lost):** If removing broken beams leaves
  a disconnected or kinematically unstable mechanism inside a rigid group, `kn_sparse::Lu::factor` detects a near-zero
  pivot (`< 1e-12` of diagonal) and immediately reports the floating/hinging sub-piece, which `kn-physics` turns into an articulated
  body/hinge rather than returning `SolveError::Singular` or NaN.
- **High-frequency contact chatter causing fake fatigue:** Contact-impulse spikes lasting 1 substep on resting wheels
  pass through the group's modal response (§7.2) before entering the rainflow counter: structure above its first modes
  does not respond, so chatter is filtered physically, while resonance near the first modes is kept (a fixed 30 Hz
  low-pass filters chatter but cannot add resonance, and leaves fatigue 6–11 times too low on rough roads).
- **Thermal stiffness events:** steel softening (EN 1993-1-2) changes $f_y$ and $E$; a temperature step over about
  50 K in a group is treated as a stiffness event (Woodbury update or refactor).
- **Parallel-axis mass subtraction cancellation:** Whenever a detached piece exceeds 35% of the parent group's mass,
  `P`'s new `MassProperties` is summed freshly from `P`'s remaining nodes instead of subtracting from `P`'s old tensor,
  guaranteeing strictly positive-definite principal inertias.

---

## 9. References

- Amzallag, C., Gerey, J. P., Robert, J. L., & Bahuaud, J. (1994). Standardization of the rainflow counting method for fatigue analysis. *International Journal of Fatigue*, 16(4), 287–293. DOI `10.1016/0142-1123(94)90343-3`.
- ASME BTH-1:2020. *Design of Below-the-Hook Lifting Devices* (§3-3.3 Pin-Connected Plates). ASME.
- ASTM E1049-85 (Reapproved 2023). *Standard Practices for Cycle Counting in Fatigue Analysis*. ASTM International.
- AWS D1.1/D1.1M:2020. *Structural Welding Code — Steel*. American Welding Society.
- Blodgett, O. W. (1966). *Design of Welded Structures*. James F. Lincoln Arc Welding Foundation.
- Clough, R. W., & Penzien, J. (1993). *Dynamics of Structures* (2nd ed.). McGraw-Hill.
- Craig, R. R., & Bampton, M. C. C. (1968). Coupling of substructures for dynamic analyses. *AIAA Journal*, 6(7), 1313–1319.
- Guyan, R. J. (1965). Reduction of stiffness and mass matrices. *AIAA Journal*, 3(2), 380.
- Hager, W. W. (1989). Updating the inverse of a matrix. *SIAM Review*, 31(2), 221–239.
- Budynas, R. G., & Nisbett, J. K. (2020). *Shigley's Mechanical Engineering Design* (11th ed.). McGraw-Hill. ISBN `978-0-07-339821-1`.
- Downing, S. D., & Socie, D. F. (1982). Simple rainflow counting algorithms. *International Journal of Fatigue*, 4(1), 31–40. DOI `10.1016/0142-1123(82)90018-4`.
- EN 1993-1-1:2005 (*Design of steel structures — General rules*), EN 1993-1-3 (*Cold-formed members*), EN 1993-1-5 (*Plated structural elements*), EN 1993-1-8 (*Design of joints*), EN 1993-1-9 (*Fatigue*). CEN.
- EN 1999-1-1:2007 & EN 1999-1-3:2007 (*Design of aluminium structures — General rules & Fatigue*). CEN.
- Gere, J. M., & Goodno, B. J. (2013). *Mechanics of Materials* (8th ed.). Cengage Learning. ISBN `978-1-111-57773-5`.
- ISO 898-1:2013 (*Mechanical properties of fasteners*) & ISO 5817:2023 (*Welding — Fusion-welded joints in steel — Quality levels for imperfections*).
- Junker, G. H. (1969). New criteria for self-loosening of fasteners under vibration. *SAE Transactions*, 78, 314–335 (SAE 690055).
- Lin, S.-H., Pan, J., Wu, S.-R., Tyan, T., & Wung, P. (2002). Failure loads of spot welds under combined opening and shear static loading conditions. *International Journal of Solids and Structures*, 39(1), 19–39.
- McGuire, W., Gallagher, R. H., & Ziemian, R. D. (2000). *Matrix Structural Analysis* (2nd ed.). Wiley. ISBN `978-0-471-12918-9`.
- Miner, M. A. (1945). Cumulative damage in fatigue. *ASME Journal of Applied Mechanics*, 12(3), A159–A164.
- Orbison, J. G., McGuire, W., & Abel, J. F. (1982). Yield surface applications in nonlinear steel frame analysis. *Computer Methods in Applied Mechanics and Engineering*, 33(1–3), 557–573.
- Timoshenko, S. P., & Gere, J. M. (1961). *Theory of Elastic Stability* (2nd ed.). McGraw-Hill.
- VDI 2230 Part 1:2015. *Systematic Calculation of Highly Stressed Bolted Joints — Joints with One Cylindrical Bolt*. Verein Deutscher Ingenieure.
- Young, W. C., & Budynas, R. G. (2002). *Roark's Formulas for Stress and Strain* (7th ed.). McGraw-Hill.
- Zienkiewicz, O. C., & Taylor, R. L. (2000). *The Finite Element Method, Vol. 2: Solid Mechanics* (5th ed.). Butterworth-Heinemann.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-damage-wear.md` (§5.4, items 1 and 3–11), applied here: Woodbury break
costs and the rank budget, substructuring over ~300 nodes, and no group left unchecked during a refactor (§6.1);
plastic hinges by rank-1 Woodbury instead of pseudo-force iteration (§3.1); the weld seam model, stiffness from the
parts and strength from the seam (§4.2); event-to-event breaking under a deterministic work-unit cap (§6.1, step 4);
physical loads, never one step's λ/h, with the energy-equivalent impact load and the modal response replacing the
30 Hz low-pass (§7.2, §8.2); influence tables with the triangle screen; fatigue deferred off the critical path and
skipped below the steel cut-off; an `f64` Miner sum; the bounded rainflow stack restated; factor memory 9.4 KB a
plate-like node (§7.1). New cases STR-11 to STR-16. Every cost figure from the research is an estimate priced from
the core's measured numbers, not a measurement; the stress bench confirms or replaces it.

Consistency pass (2026-12-12; `docs/research/verified-reference-data-B.md` corrections 1 and 2): a continuous
longitudinal fillet weld or box seam is EN 1993-1-9 category 100 by hand, 125 automatic and 112 with stop/starts; 80 is
the intermittent weld; aluminium has a cut-off at 10⁸ cycles (EN 1999-1-3) and is skipped below it exactly, with no
2 MPa deadband. Scene I's weld checks are scene I's own share, outside the shared G1 frame (`consistency.md` §3.1).
