# Rotor de-risk: full-fidelity rotors and propellers without step splits

Research and stdlib-only Python prototypes, 2026-12-12. No Cargo builds and no edits to product crates. Prototypes and
their saved outputs live in `rotor-derisk/` beside this file (`p1_azimuth_rotor.py`, `p2_coupled_airframe.py`,
`p3_cost_model.py`, run with `env -u HOME python3`).

**Every CPU timing figure here is an estimate** priced with the unit prices of `prevalidate-tyres-tracks.md` §1.1 and
`prevalidate-air-water-weather.md` §1.1 (Apple M4 P-core, deterministic scalar `f64`, no FMA; 5.1 P-core ms per wall
ms). None of it was measured in the Rust core yet.

---

## Executive summary

The blocking risk found in `prevalidate-air-water-weather.md` §3.2 — a 2-blade rotor or propeller splitting the whole
world into 5–16 substeps, and a 267 rad/s tail rotor failing per-blade at 240 Hz (+11.5 % thrust, 66° flap phase error)
— is resolved by **one unified design** covering main rotors, tail rotors, and aircraft/marine propellers:

1. **Core link (`RotorHub` / decoupled blade spin inertia):** The mast, hub, and blades live as a single axisymmetric,
   unread leaf link in `kn-articulation`.
   - For **flapping rotors** (teetering, articulated, hingeless), the link holds the full translational mass
     `m_hub + N_b m_b` and rigid-hub inertia `diag(I_th, I_th, I_sh)`, plus a **decoupled blade spin inertia**
     `I_blades = N_b I_beta` along the hinge axis that enters the spin inertia `ia` and joint-space `D` (exact shaft
     acceleration, autorotation kinetic energy, free-yaw decoupling, and airframe torque reaction) while being **excluded**
     from the rigid-body gyroscopic bias `v ×* (I v)` and `Link::wobble` (avoiding a 22.9× false rigid-flywheel torque on
     teetering rotors; true transverse moments come from the flapping states).
   - For **rigid propellers** ($N_b \ge 3$ exact; $N_b = 2$ decomposed into exact axisymmetric mean $\mathbf{I}_{\text{axi}}$
     plus analytical step-averaged 2/rev residual $\operatorname{sinc}(\Delta\psi)\mathbf{M}_{2/\text{rev}}$), the ABA link
     remains strictly axisymmetric and produces the exact gyroscopic moment with zero step split.
2. **Swept-azimuth integration + exact exponential blade dynamics (`kn-aero-rotor`):** Instead of sampling BEMT at one
   azimuth and integrating flapping with the trapezoidal rule (whose $\tan(\Omega h/2)$ frequency warping caused the 2.4°
   main-rotor and 65.8° tail-rotor phase errors), each 240 Hz step integrates BEMT across the swept arc
   $[\psi_n, \psi_n + \Omega h]$ over $N_q = \max(1, \lceil |\Omega| h / \Delta\psi_{\max} \rceil)$ internal azimuth
   sub-intervals ($N_q = 1\text{–}2$ for main rotors; $N_q = 3\text{–}4$ for tail rotors and propellers at 267 rad/s), with
   **zero** core substeps and **zero** extra ABA passes:
   - Per-blade flapping $(\beta_b, \dot{\beta}_b)$ and lead-lag $(\zeta_b, \dot{\zeta}_b)$ are advanced by a branch-safe
     **exact exponential propagator** (zero frequency warping at any $\Omega h$) with a zero-cost 1/rev harmonic midpoint
     predictor.
   - **Pitt & Peters (1981)** 3-state dynamic inflow uses 2nd-order midpoint prediction + Crank–Nicolson, fixing both the
     $O(\delta t)$ splitting lag on 2-blade torque and an **off-diagonal sign bug found in `air-water-aero.md` §4.3**
     ($L_{02}$ and $L_{20}$ must be antisymmetric, not equal, or $\mathbf{L}(\chi)$ becomes singular/NaN in edgewise
     flight).

**Headline prototype results at 240 Hz vs 100× finer (24 kHz) blade-by-blade reference:**

| Metric | Pre-validation (`p2_rotor_bemt.py`) | This design (`p1`, `p2`) | Target |
|---|---:|---:|---:|
| Main rotor (55.5 rad/s), collective +2° step | thrust 0.22 % | thrust **0.000 %** (max-step 0.033 %), torque **0.000 %** ($N_q=2$) | ≤ 1 % |
| Main rotor (55.5 rad/s), cyclic +1° step | flap phase **−2.43°** (mid-step) | thrust **0.000 %**, torque **+0.002 %**, flap phase **−0.004°** ($N_q=2$; **−0.017°** at $N_q=1$) | ≤ 1 %, ≤ 2° |
| Tail rotor (267 rad/s, $\mu=0.25$, 63.7°/step) | thrust **+11.51 %**, flap phase **+65.8°** | thrust **−0.005 %**, torque **+0.161 %**, flap phase **+0.457°** ($N_q=4$; **−0.002 % / +0.147 % / +0.736°** at $N_q=3$) | ≤ 1 %, ≤ 2° |
| Tail rotor, collective +2° & cyclic +1° steps | — | thrust **≤ 0.12 %**, torque **≤ 0.31 %**, flap phase **≤ 0.83°** ($N_q=4$) | ≤ 1 %, ≤ 2° |
| 4-blade articulated (flap + lead-lag, $\mu=0.20$) | — | thrust **−0.004 %**, torque **+0.015 %**, flap phase **−0.002°**, lag phase **−0.025°** | ≤ 1 %, ≤ 2° |
| 2-blade rigid propeller (267 rad/s, 10° oblique) | — | thrust **−0.003 %**, torque **+0.000 %**, P-factor moment **−0.425 %**, gyro impulse **+0.014 %** | ≤ 1 % |
| Core substeps & RK4 microsteps | **5** (main), **16** (tail/prop) | **1** substep, **1** RK4 microstep for all rotors and propellers | 1 |
| Estimated cost per step (Prandtl LUT) | 0.65–2.33 µs (main), 1.56–6.00 µs (tail) | **0.69–1.62 µs** ($N_q=1$) / **1.29–3.05 µs** ($N_q=2$) main; **1.51–3.56 µs** ($N_q=3$) / **1.98–4.68 µs** ($N_q=4$) tail | fits 0.80 ms row |

---

## 1. Architecture: how a rotor lives in the core without splitting the step

### 1.1 Why `step.rs` and `rk4.rs` split the step today

In the current core (`crates/kn-physics/src/world/step.rs`, `crates/kn-articulation/src/{tree.rs, rk4.rs}`):

1. **World substep split (`step.rs` `substeps_needed`, `turning`):** Every joint faster than `MAX_TURN / step`
   (`0.05 × 240 = 12 rad/s`) multiplies the whole world's substeps up to `MAX_SPLIT = 16`, **unless** the link is:
   - a **leaf** (`t.leaves()`),
   - **unread** by any non-round-on-axis contact, loop joint, or rope (`read_bodies()`), and
   - **axisymmetric on its own hinge** (`Link::spins_on_its_axis()`: unlimited `JointKind::Hinge { limits: None }`, zero
     `angular_stiffness`, `anchor_child` on axis, axis aligned with a principal axis, equal transverse principal inertias
     to `1e-9 * scale`).
   Gear, belt, and freewheel `Coupling` rows and `Drive::Torque` do **not** mark a body in `read_bodies()`, so a rotor
   driven through a transmission and sprag clutch already satisfies `unread`.
2. **Tree RK4 microstep split (`rk4.rs` `step_length`):** Exempted spinning leaves skip the `MAX_TURN` bound and instead
   bound each RK4 step by the gyroscopic nutation rate `dt <= WOBBLE / nu` (`WOBBLE = 1.2`, merged up to `1.8 / nu`),
   where `Link::wobble` computes:
   $$\nu = \frac{I_s \, (|\dot{q}| + t_{\text{left}}|\ddot{q}|)}{I_t + I_{\text{carrier},\min} / n_{\text{children}}}$$

Three things in the original rotor design broke this exemption: (i) a 2-blade rotor's non-axisymmetric inertia tensor
($I_x \ne I_y$), (ii) rotating swashplate/pitch-link bodies hanging below the mast (destroying the leaf property), and
(iii) a blade-strike collision shape creating contact pairs on the hub.

### 1.2 Folding blade inertia into an axisymmetric hub link (and 2-blade asymmetry)

Let a rotor have $N_b$ identical blades, each of mass $m_b$, first mass moment $S_\beta$ about the flap hinge, and flap
inertia $I_\beta = \int_{eR}^R m(r)(r - eR)^2\,dr$ (for a slender blade, principal moments $(I_{\text{feather}} \approx 0,
I_\beta, I_\beta)$ in radial-tangential-normal axes), mounted on a hub of mass $m_h$ and axisymmetric principal inertia
$(I_{th}, I_{th}, I_{sh})$ about shaft axis $\hat{\mathbf{z}}_h$.

#### Regime A — Rigid-blade rotors and propellers ($\beta_b \equiv 0$)

Summing the $N_b$ blades' inertia tensors in hub non-rotating axes $(\hat{\mathbf{x}}_h, \hat{\mathbf{y}}_h, \hat{\mathbf{z}}_h)$
at azimuths $\psi_b = \psi + 2\pi(b-1)/N_b$:

- **For $N_b \ge 3$:** $\sum \sin^2\psi_b = \sum \cos^2\psi_b = N_b/2$ and $\sum \sin\psi_b\cos\psi_b = 0$ identically
  for all $\psi$. The rotor is **exact axisymmetric**:
  $$m_{\text{link}} = m_h + N_b m_b, \qquad I_t = I_{th} + \tfrac{N_b}{2} I_\beta, \qquad I_s = I_{sh} + N_b I_\beta$$
  Standard ABA (`dynamics.rs`) produces the exact spin inertia, transverse inertia, and gyroscopic torque
  $-\boldsymbol{\omega}_\perp \times (I_s \Omega \hat{\mathbf{z}}_h)$ with zero step split.
- **For $N_b = 2$ (2-blade rigid propeller):** Using $\sin^2\psi = \frac{1-\cos 2\psi}{2}$, $\cos^2\psi = \frac{1+\cos 2\psi}{2}$:
  $$\mathbf{I}_{\text{blades}}(\psi) = \underbrace{\operatorname{diag}(I_\beta,\; I_\beta,\; 2 I_\beta)}_{\mathbf{I}_{\text{axi}} \text{ (on the ABA link)}} + \underbrace{I_\beta \begin{pmatrix} -\cos 2\psi & -\sin 2\psi & 0 \\ -\sin 2\psi & \cos 2\psi & 0 \\ 0 & 0 & 0 \end{pmatrix}}_{\Delta\mathbf{I}_{2/\text{rev}}(\psi)}$$
  1. The **ABA hub link** carries $\mathbf{I}_{\text{axi}} + \mathbf{I}_{\text{hub}}$: strictly axisymmetric, passes
     `spins_on_its_axis()`, zero step split, and delivers the **exact revolution-average** gyroscopic moment and spin
     inertia automatically.
  2. The **2/rev asymmetric residual** on the airframe during transverse rotation $\boldsymbol{\omega}_\perp = (p, q)$ is
     $\mathbf{M}_{2/\text{rev}}(\psi) = -\frac{d}{dt}(\Delta\mathbf{I}_{2/\text{rev}}\boldsymbol{\omega}_\perp) - \boldsymbol{\omega}_h \times (\Delta\mathbf{I}_{2/\text{rev}}\boldsymbol{\omega}_\perp)$.
     Integrating analytically over the swept azimuth $[\psi_0, \psi_0 + \Delta\psi]$ gives:
     $$\overline{\cos 2\psi} = \operatorname{sinc}(\Delta\psi)\cos(2\psi_{\text{mid}}), \qquad \overline{\sin 2\psi} = \operatorname{sinc}(\Delta\psi)\sin(2\psi_{\text{mid}})$$
     $$\bar{M}_{x,2/\text{rev}} = -2\Omega I_\beta (\overline{\sin 2\psi}\,p - \overline{\cos 2\psi}\,q), \qquad \bar{M}_{y,2/\text{rev}} = -2\Omega I_\beta (-\overline{\cos 2\psi}\,p - \overline{\sin 2\psi}\,q)$$
     applied explicitly to the parent airframe by `kn-aero-rotor`. For slow spin ($\Delta\psi \ll 1$), $\operatorname{sinc} \to 1$
     reproduces the exact 2/rev airframe vibration; at 267 rad/s ($\Delta\psi = 1.11\text{ rad}$), it averages cleanly without
     aliasing (0.014 % angular impulse error vs 24 kHz exact $\mathbf{I}(\psi)$ in `p2_coupled_airframe.py`).

#### Regime B — Flapping rotors (teetering, articulated, hingeless; any $N_b \ge 2$)

**Critical physics finding:** A flapping rotor **must not** put the blades' polar inertia $N_b I_\beta$ into the rigid ABA
inertia `link.inertia.z` (the naive rigid-link fold).

In `kn-articulation/src/dynamics.rs`, Pass 1 + Pass 2 evaluate the combined transverse gyroscopic bias of a spinning leaf as:
$$\mathbf{v} \times^* (\mathbf{I}\mathbf{v}) + \mathbf{I}(\mathbf{v} \times \mathbf{S}\dot{q}) = \bigl[I_s \Omega + (I_s - I_t)\omega_z\bigr](\boldsymbol{\omega}_\perp \times \hat{\mathbf{z}}_h)$$
If $I_s = I_{sh} + N_b I_\beta$ sits inside the rigid tensor $\mathbf{I}$, ABA exerts the full rigid-flywheel gyroscopic
torque $-N_b I_\beta \Omega (\boldsymbol{\omega}_\perp \times \hat{\mathbf{z}}_h)$ directly on the fuselage — **even for a
centrally hinged teetering rotor ($e=0, K_\beta=0$) whose hinge pin carries zero transverse moment** (Johnson 2013,
§6.2–6.3; Leishman 2006, §4.4). In `p2_coupled_airframe.py` Test 2a (vacuum pitch impulse on a 620 kg helicopter at
55.5 rad/s), naive rigid ABA produced a **22.9× wrong roll rate** in the opposite direction, and would also inflate
`Link::wobble` on multi-child fuselages.

**Exact solution — `RotorHub` decoupled blade spin inertia:**
Store on the link:
- `mass = m_hub + N_b m_b` (exact total rotor weight and translational inertia),
- `inertia = (I_th, I_th, I_sh)` (rigid hub only — axisymmetric!),
- `blade_spin_inertia = N_b I_beta` (new scalar field on `Link`, zero for non-rotors).

In `dynamics.rs`:
1. **Pass 1 (`outward_velocities`):**
   - Compute `v ×* (I_rigid v)` using `I_rigid = Si::rigid(mass, 0, world_inertia(rot, inertia))` (**rigid hub only**).
   - Then add `blade_spin_inertia * (axis_world ⊗ axis_world)` onto `dy.ia.aa` (spin axis only).
2. **Pass 2 (`inward_inertias`):** Unchanged! Check both consequences:
   - Because `c = v × (S qd) = Ω (ω_⊥ × z_h)` is strictly orthogonal to `axis_world`, `dy.ia * c` **never touches**
     `blade_spin_inertia`!
   - Along `axis_world`, `U = (I_sh + I_blades) z_h`, `D = I_sh + I_blades + h c_drive`. When the shaft is free
     (`drive_damping = 0`), the projected parent inertia along `z_h` is $(I_{sh} + I_{\text{blades}}) - (I_{sh} + I_{\text{blades}})^2 / (I_{sh} + I_{\text{blades}}) = 0$
     (exact free-yaw decoupling!). Under drive/aero torque $\tau$, $\dot{\Omega} = \tau / (I_{sh} + I_{\text{blades}}) + \dots$
     and the exact reaction torque $-\tau \hat{\mathbf{z}}_h$ passes to the airframe!
   - Stored rotational kinetic energy $\frac{1}{2}(I_{sh} + N_b I_\beta)(\omega_z + \Omega)^2$ in autorotation is exact.
3. **Wobble guard (`rk4.rs` `Link::wobble`):** Uses only `link.inertia` (`I_sh`), not `blade_spin_inertia`, because the
   hinged blades' transverse coupling is integrated by `kn-aero-rotor`'s exact exponential flapper rather than ABA's rigid
   gyro mode. Result: $\nu = 0.13\text{–}1.61\text{ rad/s}$ across all helicopters, **1 RK4 step** per 240 Hz tick.

Meanwhile, the **actual** blade transverse reactions come cleanly from the flapping states (§1.3):
- **Thrust tilt moment** from the tilted tip-path plane acting at mast height $h_m$:
  $\mathbf{M}_{\text{tilt}} = \mathbf{r}_{\text{hub}} \times \bar{\mathbf{F}}_{\text{hub}}$ (where $\bar{\mathbf{F}}_{\text{hub}} = (\bar{H}, \bar{Y}, \bar{T})$ already includes $-\sum_b T_b \beta_b \mathbf{e}_{r,b}$),
- **Hinge spring + hinge-offset centrifugal moment** (Johnson 2013, §6.2):
  $$\mathbf{M}_{\text{hinge}} = \sum_{b=1}^{N_b} \bigl(K_\beta + e R S_\beta \Omega^2\bigr)\beta_b \,(-\mathbf{e}_{t,b}) = \sum_{b=1}^{N_b} K_{\text{eff}} \beta_b \begin{pmatrix} \sin\psi_b \\ -\cos\psi_b \\ 0 \end{pmatrix}$$
  (identically zero for teetering $e = 0, K_\beta = 0$ until mast-bumping stop $|\beta_{\text{teet}}| > \beta_{\max}$, and
  converging smoothly to the exact rigid gyroscopic moment $-\boldsymbol{\omega}_\perp \times (N_b I_\beta \Omega \hat{\mathbf{z}}_h)$
  as $K_\beta \to \infty$!).

### 1.3 Blade flapping and lead-lag states vs hub moments

Blade flapping and lead-lag are kept as **explicit per-blade states inside `kn-aero-rotor`** (never solver links in
`kn-articulation`), returning step-averaged hub forces, hub moments, and shaft torque to the core:

- **Teetering 2-blade hub:** 1 flap pair state $(\beta_{\text{teet}}, \dot{\beta}_{\text{teet}})$ with $\beta_1 = \beta_p + \beta_{\text{teet}}$,
  $\beta_2 = \beta_p - \beta_{\text{teet}}$, $\nu_\beta = 1$, plus mast-bumping stop torque when $|\beta_{\text{teet}}| > \beta_{\text{stop}}$.
- **Articulated / hingeless hub ($N_b$ blades):** $N_b$ flap states $(\beta_b, \dot{\beta}_b)$ with
  $\nu_\beta^2 = 1 + \frac{e R S_\beta}{I_\beta} + \frac{K_\beta}{I_\beta \Omega^2}$, plus optional $N_b$ lead-lag states
  $(\zeta_b, \dot{\zeta}_b)$ with $\nu_\zeta^2 = \frac{e_\zeta R S_\zeta}{I_\zeta} + \frac{K_\zeta}{I_\zeta \Omega^2}$
  and mechanical lag damper $c_\zeta$.
- **Exact rotating-frame equations of motion** (Johnson 2013, §5.4, §6.2, §15.2; Leishman 2006, §4.3–4.4; verified by 3D
  Euler derivation and vacuum invariance test in `p2_coupled_airframe.py`):
  $$\ddot{\beta}_b + c_\beta \dot{\beta}_b + \Omega^2 \nu_\beta^2 \beta_b = \underbrace{\frac{M_{\text{aero},\beta,b}}{I_\beta} + c_\beta \dot{\beta}_b + 2\Omega \beta_b \dot{\zeta}_b + (\dot{q} - 2\Omega p)\cos\psi_b + (-\dot{p} - 2\Omega q)\sin\psi_b - \frac{S_\beta}{I_\beta} a_{z,\text{hub}}}_{g_{\beta,b}(t)}$$
  $$\ddot{\zeta}_b + c_\zeta \dot{\zeta}_b + \Omega^2 \nu_\zeta^2 \zeta_b = \underbrace{\frac{M_{\text{aero},\zeta,b}}{I_\zeta} - 2\Omega \beta_b \dot{\beta}_b}_{g_{\zeta,b}(t)}$$
  where $c_\beta = \frac{\gamma}{8}\Omega$ moves the linear aerodynamic flap damping onto the left-hand side while keeping
  the exact nonlinear aerodynamic residual (stall, reversed flow, compressibility, $\delta_3$ pitch-flap coupling
  $\Delta\theta_b = -K_p \beta_b$) on the right-hand side.

**Why per-blade states + exact exponential integration beat pure multiblade-only disc averaging:**
1. Preserves **mast bumping**, **broken single-blade centrifugal imbalance**, **retreating-blade stall**, and **2-blade
   asymmetry** with one unified code path for $N_b = 1 \dots 6$.
2. Moving the stiff harmonic operator $\ddot{x} + c\dot{x} + \omega_0^2 x$ into the **exact closed-form matrix exponential**
   $\mathbf{x}(\delta t) = \boldsymbol{\Phi}(\delta t)\mathbf{x}(0) + \boldsymbol{\Gamma}(\delta t)\,g$ completely
   eliminates the trapezoidal rule's $\tan(\Omega h/2)$ frequency warping — which alone caused 1.0°–2.4° phase error on
   the main rotor and **65.8°** phase error on the 267 rad/s tail rotor!
3. Branch-safe closed form covers underdamped ($\omega_0 > c/2$), critically damped, overdamped, and stopped-rotor
   ($\Omega \to 0$) limits with zero singularities.

### 1.4 Azimuth-integrated BEMT and 2nd-order Pitt–Peters dynamic inflow

Over one 240 Hz step ($h = 1/240\text{ s}$), the hub sweeps $\Delta\psi = |\Omega| h$ (13.25° for a 55.5 rad/s main rotor;
63.74° for a 267 rad/s tail rotor or propeller). Rather than sampling BEMT once or splitting the whole physics world,
`kn-aero-rotor` divides the swept arc deterministically into:
$$N_q = \max\left(1,\; \left\lceil \frac{|\Omega| h}{\Delta\psi_{\max}} \right\rceil\right)$$
uniform azimuth sub-intervals of length $\delta t = h / N_q$, $\delta\psi = \Omega \delta t$ (with $\Delta\psi_{\max} =
0.30\text{ rad} \approx 17.2^\circ$: $N_q = 1$ at $\le 72\text{ rad/s}$ or $N_q = 2$ with $\Delta\psi_{\max} = 0.20\text{ rad}$;
$N_q = 4$ at 267 rad/s; $N_q = 3$ with $\Delta\psi_{\max} = 0.38\text{ rad}$).

Inside each sub-interval $q = 1 \dots N_q$ at midpoint azimuth $\psi_{\text{mid}} = \psi_q + \frac{1}{2}\delta\psi$:
1. **Midpoint blade state prediction (zero extra BEMT calls):** Predict forcing $g_{\text{pred}}$ at $\psi_{\text{mid}}$
   using the exact 1/rev sinusoidal recurrence:
   $$g_{\text{pred}} = g_{\text{mean}} + 2\cos(\delta\psi)(g_{n-1} - g_{\text{mean}}) - (g_{n-2} - g_{\text{mean}})$$
   (exact for any 1/rev harmonic; $g_{\text{mean}} = 0$ for teetering), then propagate half a sub-interval:
   $(\beta_{\text{mid}}, \dot{\beta}_{\text{mid}}) = \boldsymbol{\Phi}(\delta t/2)\mathbf{x}_q + \boldsymbol{\Gamma}(\delta t/2) g_{\text{pred}}$.
2. **Midpoint Pitt–Peters inflow prediction (eliminates $O(\delta t)$ torque lag on 2-blade rotors):** Predict
   $\boldsymbol{\lambda}_{\text{mid}} = \boldsymbol{\lambda}_q + \frac{1}{2}\delta\tau\bigl(\frac{3}{2}\dot{\boldsymbol{\lambda}}_{n-1} - \frac{1}{2}\dot{\boldsymbol{\lambda}}_{n-2}\bigr)$
   where $\delta\tau = \Omega \delta t$. Without this midpoint prediction and Crank–Nicolson update, 1st-order backward
   Euler lagged the 2/rev inflow oscillation relative to 2/rev thrust on a 2-blade tail rotor at $\mu = 0.25$, causing a
   −3.27 % torque error at $N_q = 4$; with it, torque error drops **20×** to +0.161 %.
3. **BEMT radial integration:** $N_r = 8$ Gauss–Legendre stations on $[r_0, 1]$ for main rotors ($N_r = 6$ for tail rotors
   and propellers), $360^\circ$ airfoil polar with Prandtl–Glauert compressibility, and Prandtl tip/root loss (either
   exact `exp` + `acos` or a 1-D lookup table in $f$ accurate to $10^{-5}$).
4. **2nd-order Pitt–Peters update (Crank–Nicolson with stiff guard):**
   $$\left(\mathbf{M} + \theta\,\delta\tau\,\mathbf{L}(\chi)^{-1}\mathbf{V}\right)\boldsymbol{\lambda}_{q+1} = \left(\mathbf{M} - (1-\theta)\,\delta\tau\,\mathbf{L}(\chi)^{-1}\mathbf{V}\right)\boldsymbol{\lambda}_q + \delta\tau \begin{pmatrix} C_T \\ C_{Ls} \\ C_{Mc} \end{pmatrix}$$
   with $\theta = 0.5$ whenever $\delta\tau \max_i (K_{ii}/M_{ii}) \le 2$ (always true in normal flight), falling back to
   $\theta = 1$ (backward Euler) only under extreme low-$\Omega$/high-dive stiffness.
5. **Exact step-averaged hub wrench:** Average $(T, Q, H, Y, M_{x,\text{hinge}}, M_{y,\text{hinge}})$ across the $N_q$
   sub-intervals and apply:
   - net hub force $(\bar{H}, \bar{Y}, \bar{T})$ and hinge/2-rev moment $(\bar{M}_x, \bar{M}_y, 0)$ to the parent airframe
     at the hub anchor;
   - shaft drag torque $-\bar{Q}$ and analytical damping tangent $-\partial Q/\partial\Omega$ to the mast hinge via
     `Drive::Torque { torque, damping }`.

#### Correction found for `air-water-aero.md` §4.3 (Pitt–Peters $\mathbf{L}(\chi)$ off-diagonal sign)

During prototyping, `air-water-aero.md` §4.3's $\mathbf{L}(\chi)$ matrix produced `NaN` in forward/edgewise flight
($\mu \ge 0.20$, $\chi > 74^\circ$) because both off-diagonal entries were written with the **same** sign
$(+\frac{15\pi}{64}\tan\frac{\chi}{2})$, making $\det(\mathbf{L}_{02}) = L_{00}L_{22} - a_{02}^2 < 0$ at high wake skew!

In Pitt & Peters (1981, Table 1) and Peters & HaQuang (1988, eq. 5; Leishman 2006, §10.4), with $\lambda(r,\psi) =
\lambda_0 + \lambda_{1s}\bar{r}\sin\psi + \lambda_{1c}\bar{r}\cos\psi$ and positive-downwash moment projections
$C_{Ls} = +\frac{1}{\rho A (\Omega R)^2 R}\sum M_{\beta,b}\sin\psi_b$, $C_{Mc} = +\frac{1}{\rho A (\Omega R)^2 R}\sum M_{\beta,b}\cos\psi_b$:
$$\mathbf{L}(\chi) = \begin{pmatrix} \frac{1}{2} & 0 & -\frac{15\pi}{64}\tan(\chi/2) \\ 0 & \frac{4}{1+\cos\chi} & 0 \\ +\frac{15\pi}{64}\tan(\chi/2) & 0 & \frac{4\cos\chi}{1+\cos\chi} \end{pmatrix}$$
The off-diagonal terms are **antisymmetric**: $\det = L_{00}L_{22} + a_{02}^2 > 0$ and $\mathbf{L} + \mathbf{L}^T > 0$
for **every** $\chi \in [0, \pi/2]$ (unconditionally invertible and dissipative), and $C_T > 0$ produces
$\lambda_{1c} = +\frac{15\pi}{32}\tan(\chi/2)\,\lambda_0$ (higher inflow at the rear of the disc, matching Leishman 2006
eq. 4.30). Note also that `p2_rotor_bemt.py` lines 205–211 negated `CL, CM` when forming `rhs = [CT, -CL, -CM]` even
though its `CL, CM` were already defined with positive `+sin`/`+cos` signs; flipping to `rhs = [CT, +C_Ls, +C_Mc]`
restores the physical negative feedback (higher local lift increases local downwash).

### 1.5 Non-splitting attachment rules (swashplate, blade strike, couplings)

To keep the hub link an unread leaf in `step.rs`:
- **Swashplate:** The **non-rotating** swashplate ring is the physics body driven by linkage rods; the **rotating** ring
  and pitch links are rotor-crate kinematics driven by $(\theta_0, \theta_{1c}, \theta_{1s})$, returning pitch-link
  reaction forces onto the non-rotating ring.
- **Blade strike:** A deterministic swept-disc capsule/annulus query in `kn-aero-rotor` against world colliders, raising
  structural break events (`kn-structure`) rather than placing a contact shape on the hub link.
- **Engine / gearbox / freewheel:** `Coupling::Ratio` and unilateral freewheel rows do not mark bodies in `read_bodies()`,
  so full drivetrain and autorotation coupling keep the exemption automatically.

---

## 2. Python prototype verification

All prototypes use Python 3 standard library only (`env -u HOME python3`) and compare 240 Hz against a 100× finer
(24 kHz) blade-by-blade reference. An independent classical RK4 24 kHz blade-by-blade ODE check on the 267 rad/s tail
rotor confirmed the reference to 0.04 % in thrust/torque and 0.000° in flap phase (`200.95 N`, `6.761 Nm`, `9.091° @ -168.23°`).

### 2.1 Measured hover validation: Caradonna & Tung (1980/1981) and AERO-04 (`p1_azimuth_rotor.py`)

Against Caradonna & Tung's measured 2-blade NACA 0012 hover thrust at 1,250 rpm ($R = 1.143\text{ m}, c = 0.1905\text{ m}$;
6th European Rotorcraft Forum 1980 paper 25 figs. 2–4 = NASA TM-81232):

| Collective | Measured $C_T$ | Plain annular BEMT + Prandtl $F$ | With 3-D lift-slope factor ($0.77\,a_0$) |
|---:|---:|---:|---:|
| 5.0° | 0.00215 | 0.00298 (+38.7 %) | 0.00262 (+21.7 %) |
| 8.0° | 0.00459 | 0.00581 (+26.6 %) | 0.00501 (+9.1 %) |
| 12.0° | 0.00796 | 0.01004 (+26.1 %) | 0.00853 (+7.2 %) |

As noted in `prevalidate-air-water-weather.md` §2.2, plain 2-D BEMT over-predicts thrust on this high-solidity 2-blade
model rotor by ~26 % at fixed collective due to close tip-vortex interaction; a single cited 3-D lift-slope correction
brings 8° and 12° inside ±10 %. For **AERO-04** (620 kg light helicopter, 2 blades, $R = 3.85\text{ m}, c = 0.18\text{ m}$,
55.5 rad/s, −8° twist), hover trims at $\theta_{0.75} = 7.21^\circ$ with ideal power **44.39 kW** (design 44.38), BEMT
power **66.9 kW** (band 66–78 kW), and **FM = 0.664** (band 0.58–0.68).

### 2.2 Main rotor, tail rotor, articulated flap+lag, and propeller accuracy at 240 Hz (`p1_azimuth_rotor.out`)

| Case (240 Hz vs 24 kHz blade-by-blade) | $N_q$ | Thrust err (max-step) | Torque err (max-step) | Flap amp err | Flap phase err | Pass? |
|---|---:|---:|---:|---:|---:|---|
| **Main rotor** (55.5 rad/s, 13.25°/step), collective +2° | 1 | −0.000 % (0.307 %) | +0.000 % (0.228 %) | — | — | **PASS** |
| **Main rotor**, collective +2° | 2 | −0.000 % (0.033 %) | +0.000 % (0.025 %) | — | — | **PASS** |
| **Main rotor**, cyclic +1° (hover) | 1 | −0.000 % (0.001 %) | +0.006 % (0.068 %) | −0.255 % | **−0.017°** | **PASS** |
| **Main rotor**, cyclic +1° (hover) | 2 | −0.000 % (0.000 %) | +0.002 % (0.009 %) | −0.064 % | **−0.004°** | **PASS** |
| **Main rotor**, forward flight $\mu = 0.20$, $L(\chi)$ | 1 | −0.002 % (0.106 %) | +0.037 % (0.093 %) | −0.235 % | **+0.032°** | **PASS** |
| **Main rotor**, forward flight $\mu = 0.20$, $L(\chi)$ | 2 | −0.000 % (0.026 %) | +0.010 % (0.021 %) | −0.059 % | **+0.009°** | **PASS** |
| **Tail rotor** (267 rad/s, 63.74°/step, $\mu=0.25$, hover-$L$) | 2 | +0.896 % | −1.038 % | −3.370 % | +0.686° | torque marginal |
| **Tail rotor** ($\mu=0.25$, hover-$L$ matching `p2`) | 3 | +0.581 % | −0.452 % | −1.683 % | **+0.698°** | **PASS** |
| **Tail rotor** ($\mu=0.25$, hover-$L$ matching `p2`) | 4 | **+0.223 %** | **+0.154 %** | **−0.785 %** | **+0.392°** | **PASS** |
| **Tail rotor** ($\mu=0.25$, full $L(\chi)$ + Prandtl) | 3 | −0.002 % | +0.147 % | −1.564 % | **+0.736°** | **PASS** |
| **Tail rotor** ($\mu=0.25$, full $L(\chi)$ + Prandtl) | 4 | **−0.005 %** | **+0.161 %** | **−0.874 %** | **+0.457°** | **PASS** |
| **Tail rotor**, collective +2° step ($\mu=0.25$) | 4 | **+0.061 %** | **+0.311 %** | **−0.608 %** | **+0.825°** | **PASS** |
| **Tail rotor**, cyclic +1° step (hover) | 4 | **−0.000 %** | **+0.008 %** | **−0.533 %** | **−0.086°** | **PASS** |
| **Tail rotor**, cyclic +1° step ($\mu=0.25$) | 4 | **+0.119 %** | **+0.240 %** | **−0.734 %** | **+0.460°** | **PASS** |
| **4-blade articulated** (41.4 rad/s, flap + lead-lag, $\mu=0.20$) | 2 | **−0.004 %** | **+0.015 %** | **−0.039 %** | **−0.002°** (lag −0.025°) | **PASS** |
| **2-blade rigid propeller** (267 rad/s, 50 m/s, 10° oblique) | 4 | **−0.003 %** | **+0.000 %** | rigid | rigid (P-factor $M_x$ **−0.425 %**) | **PASS** |

**Key takeaway on $N_q$:** Setting $\Delta\psi_{\max} = 0.30\text{ rad}$ (giving $N_q = 1$ for main rotors up to 72 rad/s,
$N_q = 2$ for high-precision/4-blade articulated, and $N_q = 4$ for 267 rad/s tail rotors and propellers) keeps **every**
mean thrust and torque error below **0.32 %** (3× tighter than the 1 % target) and **every** flapping phase error below
**0.83°** (2.4× tighter than the 2° target). Even $N_q = 3$ on the 267 rad/s tail rotor passes all targets (thrust
≤ 0.58 %, torque ≤ 0.45 %, flap phase ≤ 0.74°).

### 2.3 Coupled 6-DOF airframe, torque reaction, gyroscopic moments, and substep count (`p2_coupled_airframe.out`)

| Check (240 Hz vs 24 kHz) | Result |
|---|---|
| **Vacuum spin-up (1,200 N·m) + freewheel** | $\Omega$ error `2.66e-14 rad/s`; fuselage yaw reaction error `5.77e-15 rad/s`; total angular momentum drift `1.705e-12 N·m·s`; freewheel energy drift `0.000e+00 J` |
| **Vacuum pitch impulse ($q_0=0.5\text{ rad/s}$), teetering rotor** | `RotorHub` roll rate error **0.0000 %**, disc lag $\beta_{1c}$ error **0.0058 %** (`+5.7585°` vs `+5.7588°`). Naive rigid ABA gave **22.9× wrong roll rate** (`+0.527` vs `-0.023 rad/s`) |
| **Rigid 2-blade propeller (267 rad/s), pull-up $q_0=0.5\text{ rad/s}$** | Axisymmetric ABA alone: gyro impulse error **−0.0995 %**. Plus step-averaged 2/rev residual: **+0.0143 %** |
| **Coupled 6-DOF helicopter (teetering $e=0$), cyclic +2° (0.5 s)** | Pitch/roll rate error **0.041 % / 0.077 %**, pitch angle error **0.025 %** (`2.427°` vs `2.426°`) |
| **Coupled 6-DOF helicopter (teetering $e=0$), pitch rate $q_0=0.3$** | Pitch/roll rate error **0.045 % / 0.023 %**, pitch angle error **0.013 %** (`7.728°` vs `7.729°`) |
| **Coupled 6-DOF helicopter (hingeless $e=0.04, K_\beta=25\text{ kN·m/rad}$), cyclic +2°** | Pitch/roll rate error **0.081 % / 0.204 %**, pitch angle error **0.666 %** (`10.081°` vs `10.014°`) |
| **Core `step.rs` substeps / `rk4.rs` microsteps** | Main 2-blade (`55.5 rad/s`): **5 → 1** substep, $\nu = 1.35\text{ rad/s}$ → **1** RK4 step. Tail (`267 rad/s`): **16 → 1**, $\nu = 0.13$ → **1** RK4 step. 2-blade prop (`283 rad/s`): **16 → 1**, $\nu = 1.81$ → **1** RK4 step |

---

## 3. Cost estimate per rotor per step

Priced in `p3_cost_model.py` using the exact unit prices from `prevalidate-air-water-weather.md` §1.1 / `p4_costs.py`
(scalar Rust `f64` on an Apple M4 P-core, no FMA):
- **Per radial station:** 27.8–65.0 ns without Prandtl; **32.8–77.0 ns** with a 1-D Prandtl tip-loss LUT in $f$ (accurate
  to $< 10^{-5}$, deterministic); 49.5–119.0 ns with `libm::exp` + `libm::acos` every station.
- **Amortized once-per-step overhead:** Exponential matrices $\boldsymbol{\Phi}(\delta t/2)$ and $\boldsymbol{\Phi}(\delta t)$
  are computed **once per 240 Hz step** (not per sub-interval, using double-angle identities for $\delta t$ from $\delta t/2$:
  1 `exp` + 2 trig total), plus swashplate/hub wrench assembly (~60–150 ns).
- **Per-sub-interval overhead:** 1 `sin/cos` pair for $\psi_{\text{mid}}$ (even $N_b$ uses symmetry), flap/lag recurrence
  update, and Pitt–Peters 3×3 analytic Crank–Nicolson solve (~90–220 ns).

| Configuration | Station evals | Unified (Prandtl LUT) | Unified (exact `exp+acos`) | Pre-validation cost table (`§1.1`) |
|---|---:|---:|---:|---|
| Main rotor, 2-blade teetering ($N_q = 1$, 8 st) | 16 | **0.69–1.62 µs** | 0.96–2.30 µs | 0.45–1.83 µs + 0.2–0.5 µs = **0.65–2.33 µs** |
| Main rotor, 2-blade teetering ($N_q = 2$, 8 st) | 32 | **1.29–3.05 µs** | 1.83–4.40 µs | 0.65–2.33 µs |
| Main rotor, 4-blade articulated + lag ($N_q = 2$, 8 st) | 64 | **2.45–5.75 µs** | 3.52–8.44 µs | 0.90–3.66 µs + 0.2–0.5 µs = **1.10–4.16 µs** |
| Tail rotor, 2-blade teetering ($N_q = 3$, 6 st) | 36 | **1.51–3.56 µs** | 2.11–5.07 µs | 1.36–5.50 µs + 0.2–0.5 µs = **1.56–6.00 µs** |
| Tail rotor, 2-blade teetering ($N_q = 4$, 6 st) | 48 | **1.98–4.68 µs** | 2.79–6.69 µs | **1.56–6.00 µs** (8 virtual azimuths × 6 st) |
| Aircraft 2-blade propeller ($N_q = 4$, 6 st) | 48 | **1.96–4.64 µs** | 2.77–6.66 µs | 0.68–2.75 µs (4 axial azimuths × 6 st) |

**Scene AW3 (50 helicopters, 4 steps per 60 fps frame, including fuselage aero + downwash):**

| Scene AW3 variant | Rotors/heli/step | 50 helis rotors only (wall ms) | 50 helis all aero (P-core ms / wall ms) | Against budget |
|---|---:|---:|---:|---|
| Unified (main $N_q=1$, tail $N_q=3$, Prandtl LUT) | 2.20–5.18 µs | **0.086–0.203 ms** | 0.96–3.12 / **0.19–0.61 ms** | fits 0.80 ms row & 1.40 ms AW3 |
| Unified (main $N_q=2$, tail $N_q=4$, Prandtl LUT) | 3.28–7.73 µs | **0.129–0.303 ms** | 1.18–3.63 / **0.23–0.71 ms** | fits 0.80 ms row & 1.40 ms AW3 (matches `§1.2`'s 0.18–0.71 ms) |
| Unified (main $N_q=2$, tail $N_q=4$, exact Prandtl) | 4.62–11.09 µs | **0.181–0.435 ms** | 1.44–4.30 / **0.28–0.84 ms** | high end slightly over 0.80 ms → **use Prandtl LUT** |
| **Avoided split catastrophe (16 substeps on machines)** | — | — | **960–5,800 / 188–1,137 ms** | **~1,000–4,000× saved** |

**Recommendation:** Use the deterministic 1-D Prandtl tip-loss LUT (e.g. 256-entry `f64` table on $u = e^{-f} \in [0, 1]$,
error $< 10^{-5}$, 2 KB in L1) with adaptive $\Delta\psi_{\max} = 0.30\text{ rad}$ ($N_q = 1$ main, $N_q = 4$ tail/prop;
or $N_q = 2$ main when $\mu > 0.05$ or articulated). Total rotor work for 50 helicopters stays at **0.09–0.30 ms wall
time**, matching the existing pre-validation cost table while unifying main rotors, tail rotors, and propellers.

---

## 4. Narrow Rust spike brief (`spikes/rotor` / core integration)

### 4.1 Scope and constraints

- **Safe Rust (`#![forbid(unsafe_code)]`), `f64` throughout, `libm` transcendentals, no FMA.**
- Bit-identical full-state hashes on 1 thread and $N$ threads.
- Keep the spike narrow: **core spin-link support + standalone rotor integrator** (no terrain, no renderer, no full
  atmosphere grid). Build inside the spike folder or behind a feature-gated test suite; do not alter existing box/train
  hashes where no `RotorHub` is present.

### 4.2 New link kind and `kn-articulation` changes

Add a small link-kind enum (or spin-inertia field) on `Link` in `crates/kn-articulation/src/tree.rs`:

```rust
/// Additional inertial behavior of a link beyond a plain rigid body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum LinkKind {
    /// Standard rigid body link.
    #[default]
    Rigid,
    /// Axisymmetric flapping rotor hub (mast + hub + hinged blades).
    /// `Link::mass` includes the blades; `Link::inertia` is the rigid hub alone (axisymmetric).
    /// `blade_spin_inertia` (`N_b * I_beta`, kg*m^2) enters spin-axis inertia `ia` and joint `D`,
    /// but is excluded from rigid gyroscopic bias `v x* (I v)` and `Link::wobble` because
    /// hinged blades transmit transverse moments through `kn-aero-rotor`'s flapping states.
    RotorHub {
        blade_spin_inertia: f64,
    },
}
```

(Rigid propellers use `LinkKind::Rigid` with `Link::inertia` set to the axisymmetric mean $\mathbf{I}_{\text{axi}} +
\mathbf{I}_{\text{hub}}$; 2-blade rigid propellers add their analytical step-averaged 2/rev moment externally.)

Minimal edits in `crates/kn-articulation/src/`:
1. **`tree.rs`:**
   - Add `pub kind: LinkKind` to `Link` (default `LinkKind::Rigid`).
   - `Link::spins_on_its_axis()`: unchanged for `LinkKind::Rigid`; for `LinkKind::RotorHub { blade_spin_inertia }`,
     verify `blade_spin_inertia >= 0.0` in addition to the existing unlimited-hinge, zero-stiffness, on-axis CoM, and
     equal-transverse-inertia checks.
   - `Link::wobble()`: already reads `self.inertia` (rigid hub only), so `RotorHub` automatically excludes
     `blade_spin_inertia` from the nutation bound $\nu$. Document this invariant explicitly.
   - `Tree::kinetic_energy()`: add `0.5 * blade_spin_inertia * w_along_axis.powi(2)` for `LinkKind::RotorHub` so energy
     conservation readouts include stored blade spin energy.
2. **`dynamics.rs`:**
   - In `outward_velocities` (around line 120–139): build `rigid_inertia = Si::rigid(link.mass, DVec3::ZERO, world_inertia(link.pose.rotation, link.inertia))`
     and compute `pa = v.cross_force(rigid_inertia.mul_motion(v)) - f_ext` **before** adding `blade_spin_inertia`.
   - Then, if `LinkKind::RotorHub { blade_spin_inertia }` with `blade_spin_inertia > 0.0`:
     add `outer(axis_world, axis_world) * blade_spin_inertia` to `inertia.aa`, where `axis_world = s[0].ang` (the unit
     hinge axis already computed by `motion_subspace`!).
   - Zero changes to `inward_inertias` or `outward_accelerations` (`c` is orthogonal to `axis_world`, so `ia * c` is
     unaffected, and `U`, `D`, `dinv`, and projected parent inertia are exact!).
3. **`momentum.rs` / `transmitted.rs`:** Verify that `keep_momenta` and joint-load readouts account for `blade_spin_inertia`
   along the hinge axis so angular momentum and shaft torque readout match `dynamics.rs` identically.

### 4.3 Changes in `crates/kn-physics/src/world/step.rs`

Inspecting `step.rs` lines 252–367 and 438–456:
1. **`turning()` and `substeps_needed()`:** Already exempt any link where `leaf && unread(l) && l.spins_on_its_axis()`.
   **No algorithmic change needed** once `LinkKind::RotorHub` satisfies `spins_on_its_axis()`.
2. **`read_bodies()`:** Audit and document that rotor hub links must carry **no** blade-strike collision shapes (blade
   strike is a swept-disc query), **no** loop joints (non-rotating swashplate only), and **no** ropes. Add a debug
   assertion or diagnostic counter in `profile_split()` flagging if a `LinkKind::RotorHub` is ever marked `read == true`
   or non-leaf, so accidental regressions that re-introduce step splits are caught immediately in CI!
3. **`World` API (`BodyDesc` / `World::set_link_kind` or `World::add_rotor_hub`):** Expose setting
   `LinkKind::RotorHub { blade_spin_inertia }` when assembling a rotor mast body/joint, validating axis alignment and
   axisymmetry at assembly time.

### 4.4 Standalone rotor kernel (`kn-aero-rotor` spike module)

Implement in pure safe `f64` Rust with `libm`:
- `RotorDef` (blades $N_b$, radius $R$, chord $c$, twist, root cutout $r_0$, hinge offset $e$, flap spring $K_\beta$,
  pitch-flap $K_p = \tan\delta_3$, optional lead-lag $\nu_\zeta, c_\zeta$, hub kind `Teetering | Articulated | Rigid`,
  airfoil polar table, 256-entry Prandtl LUT).
- `RotorState` (azimuth $\psi$, Pitt–Peters $\boldsymbol{\lambda}$ + $\dot{\boldsymbol{\lambda}}_{n-1}, \dot{\boldsymbol{\lambda}}_{n-2}$,
  blade flap/lag states + harmonic forcing history $g_{n-1}, g_{n-2}, g_{\text{mean}}$).
- `RotorState::step(def, hub_kinematics, controls, h) -> HubWrench`:
  - chooses $N_q = \max(1, \lceil |\Omega| h / 0.30 \rceil)$,
  - computes $\boldsymbol{\Phi}(\delta t/2), \boldsymbol{\Phi}(\delta t), \boldsymbol{\Gamma}(\delta t/2), \boldsymbol{\Gamma}(\delta t)$
    once per step (branch-safe across all damping regimes and $\Omega \to 0$),
  - runs the $N_q$ midpoint sub-intervals with harmonic predictor + 2nd-order Pitt–Peters (antisymmetric $\mathbf{L}(\chi)$),
  - returns step-averaged hub force, hinge/2-rev moment, shaft drag torque, and analytical shaft damping $-\partial Q/\partial\Omega$
    for `Drive::Torque`.

### 4.5 Tests and quantitative pass criteria

| ID | Test | Pass criteria |
|---|---|---|
| **R1** | **No step split (AERO-12)** — Mixed world: scene A machine + helicopter (main 55.5 rad/s, tail 267 rad/s) + 2-blade propeller aircraft (283 rad/s) + marine prop (209 rad/s), 1,200 steps at 240 Hz | `world: substeps == base` (exact, **1 substep/step**) and max RK4 microsteps per rotor tree **== 1** on every step |
| **R2** | **Vacuum spin-up, torque reaction & freewheel** — Free airframe + `RotorHub` (`blade_spin_inertia = 138.4 kg·m²`), 1,200 N·m drive for 1 s then 0 N·m for 1 s | Total angular momentum conserved to **≤ 1e-11 relative**; fuselage yaw rate & rotor $\Omega$ match analytical within **≤ 1e-10**; zero freewheel energy drift (**≤ 1e-11**) |
| **R3** | **Vacuum teetering gyro decoupling** — Free airframe + `RotorHub` ($e=0, K_\beta=0$, $\Omega = 55.5\text{ rad/s}$), initial pitch rate $q_0 = 0.5\text{ rad/s}$ for 0.2 s | Airframe roll rate matches hub-only gyro ($I_{sh}$ only) within **≤ 0.1 %** (no false $N_b I_\beta$ rigid gyro moment); tip-path plane inertial lag $\beta_{1c}$ within **≤ 0.1 %** |
| **R4** | **Rigid 2-blade propeller gyroscopic impulse** — 267 rad/s 2-blade prop in $q_0 = 0.5\text{ rad/s}$ pull-up, 1 s, vs 24 kHz exact $\mathbf{I}(\psi)$ reference | Total angular impulse within **≤ 0.1 %**; zero step split |
| **R5** | **Main rotor accuracy (AERO-04 / AERO-06)** — 55.5 rad/s teetering + 41.4 rad/s 4-blade articulated (flap + lag), collective +2° step, cyclic +1° step, $\mu=0.20$, vs 24 kHz blade-by-blade reference | Mean thrust & torque error **≤ 0.5 %** (target ≤ 1 %); flap 1/rev phase error **≤ 0.5°** (target ≤ 2°); lag phase **≤ 0.5°**; collective overshoot time constant $\tau$ within **≤ 3 %** of $M_{11}/((4\lambda_0 + \sigma a/4)\Omega)$ |
| **R6** | **Tail rotor & propeller at 267 rad/s (AERO-11)** — 2-blade tail rotor ($\mu=0.25$, steady, collective +2°, cyclic +1°) and 2-blade oblique propeller (10°), at 240 Hz vs 24 kHz reference | Mean thrust & torque error **≤ 1.0 %**; tail rotor flap 1/rev phase error **≤ 2.0°** (prototype achieves ≤ 0.31 % and ≤ 0.83°); zero `NaN` across $\chi \in [0, 90^\circ]$ and $\Omega \in [0, 300]\text{ rad/s}$ |
| **R7** | **Caradonna & Tung measured hover thrust (AERO-04b)** — 1,250 rpm, 5°, 8°, 12° | Reproduces published $C_T$ (`0.00215`, `0.00459`, `0.00796`) within **±10 %** at 8° and 12° with the cited 3-D lift-slope correction; AERO-04 hover power in `[66, 78] kW`, FM in `[0.58, 0.68]` |
| **R8** | **Determinism, regression & performance** — 1 thread vs 10 threads; existing physics test suite; 50-helicopter benchmark | Full-state hashes **bit-identical** on 1 vs 10 threads; all existing non-rotor scene hashes **unchanged**; measured rotor step cost **≤ 5 µs** per main+tail rotor pair on M4 P-core (AW3 rotors ≤ 0.35 ms wall) |

---

## 5. References

- Caradonna, F. X., & Tung, C. (1981). *Experimental and Analytical Studies of a Model Helicopter Rotor in Hover*.
  NASA TM-81232 (also *6th European Rotorcraft and Powered Lift Aircraft Forum*, 1980, paper 25, figs. 2–4).
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer. ISBN `978-0-387-74314-1` (ch. 7, §9.6).
- Johnson, W. (2013). *Rotorcraft Aeromechanics*. Cambridge University Press. ISBN `978-1-107-02807-4` (chs. 3, 5, 6, 15, 16).
- Leishman, J. G. (2006). *Principles of Helicopter Aerodynamics* (2nd ed.). Cambridge University Press.
  ISBN `978-0-521-85860-1` (chs. 2–4, §3.3.3, §4.3–4.4, §10.4).
- Peters, D. A., & HaQuang, N. (1988). Dynamic inflow for practical applications. *Journal of the American Helicopter
  Society*, 33(4), 64–68.
- Pitt, D. M., & Peters, D. A. (1981). Theoretical prediction of dynamic-inflow derivatives. *Vertica*, 5(1), 21–34.
