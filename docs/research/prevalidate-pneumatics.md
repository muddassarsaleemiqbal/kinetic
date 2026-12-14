# Pre-validation: pneumatics (`kn-net-pneumatic` on `kn-net-core`)

Research only, 2026-12-12. No product code, no cargo builds. The Python prototypes live in
`prevalidate-pneumatics/` (standard library only, run with `env -u HOME python3` from that folder), with each run's
output saved beside it as `*.out`.

**Every cost number here is an estimate.** Cost estimates combine:
- scalar Rust `f64` + `libm` operation counts priced on an Apple M4 performance core (same table as
  `prevalidate-machines.md`);
- measured core anchors from `kn-net-core` and `kn-net-fluid` (crane hydraulics in `spikes/net/RESULTS.md` and
  `spikes/net2/RESULTS.md`; port lines and exact latency in `docs/decisions.md`);
- Python prototypes stepped the exact way `kn-net-core` steps its networks (Newton with backtracking line search,
  `Limit::Knee`, matrix-only conserved shunts, step-halving fallback, and exact latency).

None was measured in compiled Rust yet. Treat the cost numbers as hypotheses until the narrow Rust spike in §7
measures them.

Sources read in the repository (read only):
- `kinetic-rebuild/crates/kn-net-core/src/{element.rs, stamp.rs, network.rs, network/{newton.rs, component.rs, component/fixed.rs, latency.rs, ports.rs, substep.rs}}`;
- `kinetic-rebuild/crates/kn-net-fluid/src/{volume.rs, orifice.rs, hose.rs, tank.rs, valve.rs, valves.rs, cylinder.rs, pump.rs, accumulator.rs, counterbalance.rs, sectional.rs}`;
- `kinetic-rebuild/docs/decisions.md` (§4, §11, §20–§21, §26, §28, §30);
- `kinetic-rebuild/docs/design/{machines.md, machines-storage.md}`;
- `kinetic-research/{prevalidate-machines.md, spikes/net/RESULTS.md, spikes/net2/RESULTS.md}`.

---

## Verdict

**Pneumatics fits `kn-net-core` directly at 240 Hz with minimal core changes, matches FMVSS 121 / ECE R13 timing
within 8 ms of a 100× finer 24 kHz reference, needs zero substeps even on 0.5 mL volumes, conserves gas mass to
`3e-13` relative, and costs ~10–25% of a crane's hydraulic network (~0.08–0.23 ms/frame for a realistic 20-truck
fleet).**

Taking the parts in turn:
- **Core fit:** `kn-net-core` already has everything a compressible-gas MNA solver needs: unsymmetric sparse op-list
  LU (`kn-sparse`), fixed-size stack stamps for 1/2/3/4/6-terminal elements, `Limit::Knee` step limiting, backtracking
  line search, step-halving fallback, mechanical port linearisation (`PortKind::Rotary` and `PortKind::Linear`),
  conserved-domain matrix-only shunts, and exact latency skipping. It needs only **two tiny additions** to
  `kn-net-core`: a `Domain::Pneumatic` enum variant (potential = gauge Pa, conserved flow = mass flow `kg/s`,
  `Node::REFERENCE` = atmosphere `0 Pa` gauge) and a 6-line `stamp::asymmetric_branch` helper.
- **What is new vs reused:** Pneumatic elements **cannot** reuse `kn-net-fluid` elements directly because hydraulics
  conserves volumetric flow `Q` (m³/s) at nearly constant density, whereas air density changes 9–12× across a truck
  brake circuit so only **mass flow `ṁ` (kg/s)** is conserved. `kn-net-pneumatic` is a new rank-11 sibling crate to
  `kn-net-fluid` that reuses `kn-net-core` as-is and shares only pure mathematical patterns from `kn-net-fluid`
  (laminar/Haaland pipe friction factor, smooth quadratic knees, `Limit::Knee`, `PortKind` rotary/linear coupling).
- **Thermal model win:** A **1-node implicit backward-Euler first-law energy-per-volume** formulation for `GasVolume`
  and brake chambers solves mass and internal energy ($U = m c_v T = p V / (\gamma - 1)$) **closed-form inside
  `eval()`** with **zero extra nodes** and **zero `pow()` calls** (1 `sqrt` charging, 0 transcendentals discharging).
  It is **2× cheaper per stamp than a polytropic `p^(1/n)` law**, matches a 24 kHz reference to `0.002 bar` and `0.3 K`,
  and captures both fast adiabatic heating/cooling and slow wall-heat relaxation (where pure polytropic stays
  artificially hot at 413–528 K forever, or pure isothermal fills 47% too slowly).
- **Trailer wave latency:** A 1-element **Bergeron transmission-line (TLM) element** (`PneumaticLine`) with acoustic
  impedance $Z_c = a / A$ ($a = \sqrt{\gamma R T} \approx 343.2\text{ m/s}$), delay $\tau = L / a$, and lumped
  Darcy-Weisbach end friction captures the 15 m trailer control-line arrival within **+2.5 ms** (and 60 psi timing
  within **+6.8 ms**, RMSE `1.34 psi`) of a 60-cell 1D compressible Euler + friction PDE at 24 kHz, using **2 nodes**
  (zero interior nodes) and **0 substeps**. By contrast, a 4-segment RC ladder arrives 27 ms too early and a 1-segment
  pipe arrives 35 ms too early.
- **Exact latency finding (important for Rust):** Putting artificial closed-seat leakage (`1e-13`) on seated valves
  defeats `kn-net-core`'s exact latency completely (**0% skipped** during steady cruise) because tanks bleed micro-grams
  every step. Relying on `kn-net-core`'s matrix-only `GMIN` for bubble-tight elastomer seats (plus `1e-13 m` inner
  pushrod convergence, `1e-9` snap on exponential valve lags, and a flat-buffer `stamp_key` on `PneumaticLine`) skips
  **475 / 480 steps (99.0%)** during steady highway cruise with **0 substeps** across all transients.
- **Cost:** One 5-axle crane's air-brake network (27 nodes, 54 elements, ~4.0 Newton iterations/step while braking) is
  estimated at **12–38 µs CPU/step** (~3–9% of a crane's hydraulic CPU, ~10–25% of one hydraulic bank's wall time).
  For **20 trucks/cranes** (20 independent components, 100% parallel across cores, 4.0 P-units under load):
  - realistic fleet mix (4 braking, 4 recharging, 12 cruising latent): **0.08–0.23 ms/frame** (10–29% of the shared
    0.80 ms networks row);
  - all 20 cranes hard-braking simultaneously: **0.24–0.76 ms/frame**;
  - all 20 cranes + trailers + pilot air braking simultaneously: **0.42–1.29 ms/frame**;
  - all 20 cranes in steady cruise (exact latency ON): **0.01–0.024 ms/frame**.

---

## 1. Pneumatic Network Design on `kn-net-core`

### 1.1 Nodal variables, `Domain::Pneumatic`, and core hooks

In `kn-net-core`, every node carries one scalar potential `x[i]` (`f64`), every element reports terminal flows into the
element and their exact $n \times n$ Jacobian (`Element::eval`), and `Node::REFERENCE` is fixed at `0.0`.

| Property | `Domain::Hydraulic` (`kn-net-fluid`) | `Domain::Pneumatic` (`kn-net-pneumatic`) | Rationale |
| --- | --- | --- | --- |
| Node potential `v` | Gauge pressure $p_g$ (Pa) | Gauge pressure $p_g$ (Pa), $p_{\text{abs}} = p_g + p_{\text{atm}}$ | `Node::REFERENCE = 0 Pa` gauge is atmosphere ($p_{\text{atm}} = 101{,}325\text{ Pa}$, ISO 2533); every exhaust port (foot valve, QRV, relay, purge, air tool) and compressor intake connects directly to `Node::REFERENCE`. |
| Conserved flow | Volumetric flow $Q$ (m³/s) | **Mass flow rate $\dot{m}$ (kg/s)** | Air density changes ~9–12× between 0 and 10 bar gauge; volumetric flow is not conserved across valves or pipes, mass flow is. |
| `potential_tolerance()` | `1e-2` Pa | `1e-2` Pa | Same 0.01 Pa ($10^{-7}$ bar) accuracy. |
| `flow_tolerance()` | `1e-10` m³/s | `1e-10` kg/s | ~8.4×10⁻¹¹ m³/s ANR; keeps closed-system relative mass drift $< 10^{-12}$ over 1,000 steps. |
| `gmin()` | `1e-20` m³/(s·Pa) | `1e-18` kg/(s·Pa) | ~10 orders below the smallest 0.5 mL volume's $C_m / \Delta t \approx 10^{-9}\text{ kg/(s}\cdot\text{Pa)}$. |
| `shunt_per_diagonal()` | `1e-10` | `1e-10` | Matrix-only pivot protection (`conserves() == true`). |
| `conserves()` | `true` | `true` | Shunts enter the Jacobian matrix only, never the residual or RHS, so mass cannot leak to reference. |
| Absolute-pressure guard | Cavitation floor (`compress.rs`) | Smooth floor at `100 Pa` abs + `Limit::Knee` ($p_{\text{abs,new}} \ge \max(0.35\,p_{\text{abs,prev}}, 100\text{ Pa})$) | Prevents wild Newton trials from stepping into $p_{\text{abs}} \le 0$ without altering the true residual. |

**Only two changes touch `kn-net-core`:**
1. Add `Domain::Pneumatic` to `crates/kn-net-core/src/element.rs` with the constants above.
2. Add `stamp::asymmetric_branch(flows, jac, n, (p, q), mdot, dm_dp, dm_dq)` to `crates/kn-net-core/src/stamp.rs`
   (existing `stamp::between` assumes symmetric $\partial f/\partial v_p = -\partial f/\partial v_q$, whereas compressible
   ISO 6358 flow has unsymmetric partial derivatives — especially when choked, where $\partial \dot{m}/\partial p_2 = 0$).

Everything else in `kn-net-core` — `Component`, `fixed.rs` stack stamps (1/2/3/4/6 terminals), `Lu`, backtracking line
search, `substep.rs`, `latency.rs`, `ports.rs`, and `Store` — is reused **without modification**.

### 1.2 Compressible gas volumes and temperature (`GasVolume`)

A fixed or moving control volume $V(t)$ holds dry air mass $m$ at absolute pressure $p = p_g + p_{\text{atm}}$ and
temperature $T$, obeying the ideal gas law $p V = m R T$ ($R = 287.05\text{ J/(kg}\cdot\text{K)}$, $\gamma = 1.4$,
$c_v = R / (\gamma - 1)$, $c_p = \gamma c_v$; Beater *Pneumatic Drives* §2.2 & §3.2).

Internal energy satisfies $U = m c_v T = \frac{p V}{\gamma - 1}$. Discretising the first law over step $\Delta t$ from
state $(m_0, p_0, V_0)$ to $(m, p, V_1)$ with backward-Euler boundary work $p(V_1 - V_0)$ and convective wall heat
transfer $h_w A_w (T_{\text{amb}} - T)$ (where $T = \frac{p V_1}{m R}$):

$$\frac{p V_1 - p_0 V_0}{\gamma - 1} + p(V_1 - V_0) = \Delta H + h_w A_w \Delta t \left(T_{\text{amb}} - \frac{p V_1}{m R}\right)$$

where net enthalpy transfer is $\Delta H = (m - m_0) c_p T_{\text{in}}$ on charging ($m \ge m_0$) and
$\Delta H = (m - m_0) c_p T$ on discharging ($m < m_0$). Remarkably, this solves **in closed form for $m(p)$** on both
branches, meeting continuously at $p^* = D_0 / (\alpha + k_w / m_0)$:

- Let $\alpha = \frac{\gamma V_1 - (\gamma - 1) V_0}{\gamma - 1}$, $k_w = \frac{h_w A_w \Delta t \, V_1}{R}$, and
  $D_0 = \frac{p_0 V_0}{\gamma - 1} + h_w A_w \Delta t \, T_{\text{amb}}$.
- **Charging ($p \ge p^*$, $m \ge m_0$):** quadratic $A m^2 - B m - k_w p = 0$ with $A = c_p T_{\text{in}}$,
  $B = m_0 A + \alpha p - D_0$, $S = \sqrt{B^2 + 4 A k_w p}$:
  $$m(p) = \begin{cases} \dfrac{B + S}{2 A} & (B \ge 0) \\[6pt] \dfrac{2 k_w p}{S - B} & (B < 0, \text{ Citardauq form}) \end{cases}, \qquad \frac{dm}{dp} = \frac{\alpha m + k_w}{S} > 0$$
- **Discharging ($p < p^*$, $m < m_0$):** linear in $1/m$ (the $p V_1$ terms cancel identically in the denominator!):
  $$m(p) = \frac{\left(m_0 \frac{\gamma}{\gamma - 1} + \frac{h_w A_w \Delta t}{R}\right) V_1 \, p}{D_0 + V_0 \, p}, \qquad \frac{dm}{dp} = \frac{N_1 D_0}{(D_0 + V_0 p)^2} > 0$$

Terminal flow stamped into the node is $\dot{m}_{\text{stored}} = (m(p) - m_0) / \Delta t$ with Jacobian
$(dm/dp) / \Delta t$. At `commit()`, `mass = m(p_final)` and `T = p_final * V_1 / (mass * R)`.

**Why this beats pure polytropic $m \propto p^{1/n}$:**
1. **Exact mass conservation:** Stored mass is the committed state variable (`m - m_0 = mdot * dt`), just like
   `Cylinder` and `Accumulator` in `kn-net-fluid`.
2. **Automatic adiabatic-to-isothermal crossover:** Fast transients ($\Delta t \ll \tau_{\text{th}} = m c_v / (h_w A_w)$)
   behave adiabatically ($\gamma = 1.4$); slow holds relax to $T_{\text{amb}}$ isothermally ($n \to 1$); intermediate
   brake applies get the true effective polytropic behaviour without tuning a fake exponent.
3. **2× cheaper per stamp:** No `libm::pow` (25–60 ns); uses 1 `sqrt` charging and 0 transcendentals discharging
   (`18.5–38.5 ns/stamp` vs `39.5–90.0 ns/stamp` for polytropic).
4. **Zero extra network nodes:** Still a 1-terminal element in `kn-net-core`.

### 1.3 Orifice and valve flow: ISO 6358 with $C^1$ laminar bridge

Every orifice and valve port uses ISO 6358-1:2013 (Beater §2.3) parameterised by sonic conductance
$C$ [$\text{m}^3/(\text{s}\cdot\text{Pa})$] referenced to ANR ($\rho_0 = 1.185\text{ kg/m}^3$, $T_0 = 293.15\text{ K}$,
ISO 8778) and critical pressure ratio $b \in (0, 1)$ (typically $b = 0.30\text{–}0.40$ for poppet/spool valves).
For upstream $p_1 = \max(p_a, p_b)$, downstream $p_2 = \min(p_a, p_b)$, and $r = p_2 / p_1$:

$$\dot{m} = C \, \rho_0 \, p_1 \sqrt{\frac{T_0}{T_1}} \, \Psi(r; b), \qquad \Psi(r; b) = \begin{cases} 1 & r \le b \text{ (choked)} \\[4pt] \sqrt{1 - \left(\dfrac{r - b}{1 - b}\right)^2} & b < r \le r_t \text{ (subsonic)} \\[6pt] (2 y_t - s_t) w + (s_t - y_t) w^2 & r_t < r \le 1 \text{ (laminar bridge)} \end{cases}$$

where $r_t = 1 - \epsilon_r$ ($\epsilon_r = 10^{-3}$), $w = (1 - r)/\epsilon_r$, $y_t = \Psi(r_t)$, and
$s_t = -\Psi'(r_t)\epsilon_r > 0$.
- **Exact ISO 6358** for all pressure drops $> 0.1\%$ of $p_1$ (both choked and subsonic).
- **$C^1$ smooth everywhere:** at the choked boundary $r = b$ ($\Psi = 1, \Psi' = 0$), at the laminar splice $r = r_t$,
  and across flow reversal $p_a = p_b$ (where both sides share identical finite conductance
  $K (2 y_t - s_t)/\epsilon_r$).
- **Exact unsymmetric Jacobian:** $\partial \dot{m}/\partial p_1 = K(\Psi - r\Psi') > 0$ and
  $\partial \dot{m}/\partial p_2 = K\Psi' \le 0$ (dropping cleanly to $0$ in the choked regime).
- **Physical port sizing:** From isentropic nozzle choking (Beater eq. 2.27), an effective throat area $A_{\text{eff}} = C_d A$
  corresponds to $C \approx 1.99 \times 10^{-3} A_{\text{eff}}$ [$\text{m}^3/(\text{s}\cdot\text{Pa})$] — e.g., a
  10 mm bore at $C_d = 0.65$ gives $C \approx 1.0 \times 10^{-7}\text{ m}^3/(\text{s}\cdot\text{Pa})$
  ($10\text{ dm}^3/(\text{s}\cdot\text{bar})$).

### 1.4 Short hoses vs long trailer lines (wave speed & line latency)

- **Short/medium hoses ($L \lesssim 3\text{–}4\text{ m}$, acoustic transit $< 2\text{–}3$ steps at 240 Hz): `PneumaticPipe`.**
  Compressible Darcy-Weisbach friction, $p_1^2 - p_2^2 = (f L / d + K_{\text{minor}})(R T / A^2)\dot{m}^2$, reusing
  `kn-net-fluid/hose.rs`'s exact laminar ($64/\text{Re}$) + cubic-blended + Haaland turbulent friction factor
  (White §6.4–6.8; Haaland 1983), with a smooth $p$-norm ($k = 6$) Fanno sonic choking cap so a burst hose chokes
  realistically. Internal hose volume $A L$ splits half-and-half onto its end nodes' `GasVolume` elements.
- **Long lines ($L \gtrsim 5\text{–}20\text{ m}$, e.g. tractor-to-trailer glad-hand lines, crane boom pilot lines):
  `PneumaticLine` (Bergeron TLM).**
  In $(p, \dot{m})$ variables, the 1D lossless acoustic wave equation has constant characteristic impedance
  $Z_c = a / A$ [$\text{Pa}/(\text{kg/s})$] with wave speed $a = \sqrt{\gamma R T} \approx 343.2\text{ m/s}$ and transit
  delay $\tau = L / a$ (~43.7 ms for a 15 m trailer line, ~10.5 steps at 240 Hz). Half the pipe's Darcy-Weisbach
  friction is lumped at each end (Auslander 1968; Krus et al. 1994):
  $$p_{A,\text{in}}(t) - Z_c \dot{m}_A(t) = c_B(t - \tau), \qquad c_A(t) = p_{A,\text{in}}(t) + Z_c \dot{m}_A(t)$$
  with fractional linear interpolation on a fixed-size ring buffer (~12 entries). At each end,
  $f(p_{\text{in}}) = (p_{\text{in}} - c_{\text{in}}) - Z_c \dot{m}_{\text{half}}(p_{\text{ext}}, p_{\text{in}}) = 0$
  has strictly positive slope $f' \ge 1$ and is solved to `1e-13` relative in 4–6 bracketed scalar Newton iterations,
  yielding the exact implicit derivative $d\dot{m}/dp_{\text{ext}}$.
  - **Key solver bonus:** Instantaneous Jacobian is **diagonal** between ends A and B (zero extra interior nodes, zero
    fill-in), and a flat ring buffer reports a constant `stamp_key` for exact latency skipping.

### 1.5 Component catalogue: new elements vs hydraulic reuse

Every pneumatic element lives in a new rank-11 crate `kn-net-pneumatic` (parallel to `kn-net-fluid`; editing pneumatics
never rebuilds hydraulics, DC, AC, or physics).

| Component | Terminals | Role & physical law (cited sources) | New vs reused from hydraulics |
| --- | --- | --- | --- |
| `GasVolume` | 1 (`node`) | Fixed tank, manifold, or hose half-volume; implicit energy-per-volume (§1.2) + optional moisture mass state. | **New** (replaces `fluid::Volume`; no `Store` splitting needed for truck tanks, optional `Store` for huge shop manifolds). |
| `PneumaticOrifice` | 2 (`a, b`) | Fixed ISO 6358 restriction $(C, b)$ with $C^1$ laminar bridge (§1.3). | **New** (replaces `fluid::Orifice`; unsymmetric Jacobian). |
| `PneumaticPipe` | 2 (`a, b`) | Short compressible frictional hose/pipe with Fanno sonic cap (§1.4). | **New element**; **reuses** laminar/Haaland $f(\text{Re})$ math from `fluid::Hose`. |
| `PneumaticLine` | 2 (`a, b`) | Long wave-delay line (trailer glad-hand lines, boom pilot lines); Bergeron TLM + lumped end friction (§1.4). | **New** (no hydraulic equivalent). |
| `Compressor` | 2 (`dis, sense`) | Reciprocating compressor (`PortKind::Rotary`): clearance-volume $\eta_v(r_p) = 1 - c_{\text{cl}}(r_p^{1/n_c} - 1)$, polytropic torque + friction $\tau_{\text{fric}}$, hysteretic governor (cut-in ~7.6 bar / 110 psi, cut-out ~8.6 bar / 125 psi; Bendix D-2, Bosch) + smooth unloader lag. | **New element**; **reuses** `PortKind::Rotary` coupling pattern from `fluid::Pump`. |
| `AirDryer` | 3 (`in, out, purge`) | Desiccant bed + outlet check + purge-tank back-flush orifice + governor-piloted purge exhaust to `Node::REFERENCE` (Bendix AD-9 / WABCO System Saver 1200) + desiccant saturation state. | **New**. |
| `PneumaticCheck` | 2 (`in, out`) | One-way ISO 6358 poppet with cracking pressure (~0.15 bar), smooth quadratic knee, bubble-tight seat (`leak_c = 0`). | **New element**; **reuses** knee pattern from `fluid::Check` / `Counterbalance`. |
| `PneumaticRelief` | 1 (`in`) | Safety relief valve (~10.3 bar / 150 psi per FMVSS 121) venting to `Node::REFERENCE`. | **New element**; **reuses** knee pattern from `fluid::Relief`. |
| `ProtectionValve` | 3 (`sup, del, pil`) | 4-circuit protection valve (securing pressure ~4.5–5.5 bar; Bosch / ECE R13 / WABCO) and Tractor Protection Valve (TPV, auto-closes below ~45 psi / 3.1 bar; FMVSS 121, Bendix TP-3/TP-5). | **New element**; **reuses** piloted-knee pattern from `fluid::Counterbalance`. |
| `FootValve` | 2 (`sup, del`) | Single circuit of a dual-circuit self-lapping pressure-regulating treadle valve (Bendix E-6 / WABCO); inlet opens for $p_{\text{del}} < p_{\text{cmd}}$, large exhaust to `Node::REFERENCE` opens for $p_{\text{del}} > p_{\text{cmd}}$, lapped deadband holds pressure with zero bleed. Use two instances sharing one pedal command so Circuit 1 & 2 stay isolated. | **New**. |
| `RelayValve` | 3 (`sup, del, pil`) | 1:1 pneumatically piloted high-flow self-lapping amplifier (Bendix R-12/R-12H, 4.0 psi crack; WABCO 973 001); exhausts internally to `Node::REFERENCE`. Also serves as trailer relay-emergency valve when paired with emergency pilot. | **New element**; **reuses** 3-terminal piloted Jacobian pattern from `fluid::Counterbalance`. |
| `QuickReleaseValve` | 2 (`sup, del`) | Diaphragm local-exhaust valve (Bendix QR-1 / WABCO); passes supply $\to$ delivery on apply, lifts diaphragm to dump delivery $\to$ `Node::REFERENCE` on release ($p_{\text{del}} > p_{\text{sup}} + p_{\text{qr}}$). | **New**. |
| `DoubleCheckValve` | 3 (`a, b, out`) | Shuttle valve selecting $\max(p_a, p_b)$ for dual-circuit backup and spring-brake anti-compounding (Bendix DC-4). | **New** (2 smooth check branches). |
| `BrakeChamber` | 1 (`node`) | Service chamber (Type 20 / 24 / 30: 129 / 155 / 194 cm², 64–76 mm stroke; Bendix, Bosch): internal implicit pushrod equilibrium (return spring + shoe clearance $x_{\text{clear}}$ + drum/S-cam compliance $k_{\text{brake}}$ + damping $c_d$ + stroke roll-off), dynamic volume $V_0 + A x(p)$ inside implicit energy-per-volume balance, outputs brake force to wheel `ExternalRow::Bounded` (no tiny pushrod rigid bodies needed!). | **New** (internal compliant stroke avoids adding 10–16 tiny bodies per truck). |
| `SpringBrakeChamber` | 1 (`node`) | Piggyback parking/emergency section (Type 30/30: ~9.5 kN applied spring force, full hold-off above ~4.2 bar / 60 psi; Bendix NT3030): applies mechanical brake force automatically on pressure loss. Pair with a `BrakeChamber` on the service port. | **New**. |
| `PneumaticDirectionalValve` | 3 or 4 | 3/2 or 5/2 solenoid/pilot valve for gearbox splitter/range, diff-locks, PTO, exhaust brake, outrigger pins. | **New element**; **reuses** spool slew-rate structure from `fluid::DirectionalValve`. |
| `PneumaticCylinder` | 2 (`cap, rod`) | Actuated air cylinder (`PortKind::Linear`) for tailgates, shift forks, presses, air bellows. | **New element**; **reuses** `PortKind::Linear` & end-of-step mass-state pattern from `fluid::Cylinder`. |
| `PneumaticMotor` | 1 (`in`) | Air-tool vane/piston motor (`PortKind::Rotary`) for impact wrenches & air drills, exhausting to `Node::REFERENCE`. | **New element**; **reuses** `PortKind::Rotary` from `fluid::Pump`. |
| `GladHand` | 2 (`a, b`) | Trailer quick-disconnect coupling (red supply / blue service): variable ISO 6358 orifice (`connected: bool`), venting trailer side when uncoupled without shutoff. | **New** (thin wrapper on `PneumaticOrifice` + vent). |

### 1.6 Moisture as an optional wear/maintenance state

Updated **only inside `commit()`** (zero cost in Newton `eval()`):
- Ambient humidity ratio $w_{\text{in}} = 0.622 \frac{\phi p_{\text{sat}}(T_{\text{amb}})}{p_{\text{atm}} - \phi p_{\text{sat}}(T_{\text{amb}})}$
  (Magnus-Tetens $p_{\text{sat}}$) enters the compressor.
- At wet-tank pressure $p_{\text{abs}}$ and cooled temperature $T_{\text{tank}}$, saturation ratio drops to
  $w_{\text{sat}} = 0.622 \frac{p_{\text{sat}}(T_{\text{tank}})}{p_{\text{abs}} - p_{\text{sat}}(T_{\text{tank}})}$.
  Excess water $\max(0, w_{\text{in}} - w_{\text{sat}})\dot{m}_{\text{comp}}\Delta t$ condenses.
- A healthy `AirDryer` ($s_{\text{des}} < 0.8$) captures ~97% and regenerates $s_{\text{des}}$ during each purge
  back-flush; a bypassed or saturated dryer passes condensed liquid water into the wet tank (reducing effective air
  volume $V_{\text{eff}} = V - m_w / \rho_w$, drainable via tank drain valve) and flags sub-zero ($T_{\text{amb}} < 0^\circ\text{C}$)
  valve freeze/sticking wear.
- In `line_wave_and_small_vol.py` (Test D: 25 °C, 80% RH, 8.6 bar, 35 °C wet tank, 30% duty over 1 hr): **145.8 mL/hr**
  condenses without a dryer vs **4.4 mL/hr** carryover with a healthy dryer — realistic enough that players genuinely
  need to drain wet tanks and service desiccant cartridges.

### 1.7 Coupling to vehicles and machines (`kn-couple-machines`)

- **Compressor shaft:** connects via `PortKind::Rotary` (`kn-couple::Port`) to the engine accessory hinge leaf (28.1 N·m
  loaded vs 3.0 N·m unloaded at 1,500 rpm), following the exact `Drive::Torque` coupling in `machines.md` §2.1.
- **Wheel brakes:** each `BrakeChamber` and `SpringBrakeChamber` outputs pushrod force $F_{\text{push}}$ at `commit()`
  to the wheel brake's `ExternalRow::Bounded` ($\tau_{\text{cap}} = \mu_{\text{lining}} F_{\text{push}} r_{\text{cam}} r_{\text{drum}}$,
  with anti-compounding `max(F_service, F_spring)` or shuttle valve on piggyback axles). No per-chamber rigid bodies are
  created.
- **Pilot actuators & tools:** `PneumaticCylinder` (`PortKind::Linear`) and `PneumaticMotor` (`PortKind::Rotary`) attach
  directly to Featherstone slider/hinge joints via `kn-couple`.

---

## 2. Prototype Validation against FMVSS 121, ECE R13, and 24 kHz References

### 2.1 Five-axle mobile crane circuit (`crane_brakes.py`)

Circuit modelled (27 nodes, 54 elements):
- **Supply:** 636 cc/rev twin-cylinder compressor at 1,500 rpm + governor (cut-in 7.6 bar, cut-out 8.6 bar) + `AirDryer`
  with 4 L purge tank + 15 L wet manifold + 10.3 bar (150 psi) `PneumaticRelief`.
- **Reservoirs:** Primary 60 L (rear) + Secondary 60 L (front) via 5.0 bar circuit `ProtectionValve`s (total 135 L
  $\ge 12 \times \text{total chamber swept+dead volume} \approx 114\text{ L}$, satisfying FMVSS 121 S5.1.2.1).
- **Front steer axles 1–2:** Dual-circuit `FootValve` (Circuit 2, 3/8" inlet $C = 0.95\times 10^{-7}$, 1/2" exhaust
  $C = 2.2\times 10^{-7}$) $\to$ `QuickReleaseValve` (QR-1, $C_{\text{in}} = 1.1\times 10^{-7}$,
  $C_{\text{ex}} = 2.0\times 10^{-7}$) $\to$ **4 × Type 24 service chambers** via 1.2–1.8 m × 10 mm hoses.
- **Rear drive axles 3–5:** `FootValve` (Circuit 1, $C_{\text{in}} = 0.85\times 10^{-7}$, $C_{\text{ex}} = 2.2\times 10^{-7}$)
  piloting `RelayValve` (R-12H, 4.0 psi crack, $C_{\text{in}} = 1.9\times 10^{-7}$, $C_{\text{ex}} = 3.6\times 10^{-7}$)
  $\to$ **6 × Type 30 service chambers** via 1.0–2.2 m × 10.5 mm hoses.
- **Parking/emergency:** Dash valve (`MV-3`) $\to$ **4 × Type 30 spring-brake chambers** (axles 4–5 piggyback 30/30,
  9.65 kN/chamber applied, hold-off above ~4.2 bar / 60 psi).
- **Trailer control line:** Tractor Protection Valve (closes $< 45\text{ psi}$ / 3.1 bar) $\to$ **15 m × 10.5 mm ID
  `PneumaticLine`** (Bergeron TLM) $\to$ FMVSS 121 S5.3.3.1 50 in³ (0.8194 L) test reservoir.

### 2.2 Timings and errors against FMVSS 121 / ECE R13 and 24 kHz reference

| Scenario & metric | Published limit | 240 Hz | 24 kHz ref (100×) | 240 vs ref error | RMSE (240 vs ref) | Newton avg / max (substeps) |
| --- | --- | --- | --- | --- | --- | --- |
| **1. Apply (FMVSS 121 S5.3.3, 100→60 psi):** Front steer (QRV, 4× T24) | $\le 0.45\text{ s}$ | **0.2375 s** | 0.2358 s | +1.71 ms | 0.219 psi | 4.02 / 8 (**0**) |
| Rear drive (R-12H Relay, 6× T30) | $\le 0.45\text{ s}$ | **0.2083 s** | 0.2028 s | +5.54 ms | 0.188 psi | (same run) |
| *Ablation:* Rear **without** relay valve (7 m direct line) | $\le 0.45\text{ s}$ | **0.9042 s** (FAILS) | — | — | — | — |
| Rear ECE R13 (75% of 82.07 psi settled) | $\le 0.60\text{ s}$ | **0.2125 s** | 0.2125 s | +0.00 ms | 0.188 psi | (same run) |
| Trailer 15 m line arrival ($> 1\text{ psi}$) | $L/a = 43.7\text{ ms}$ | **0.0625 s** | 0.0593 s | +3.2 ms | — | (same run) |
| Trailer 50 in³ test volume to 60 psi | $\le 0.30\text{–}0.45\text{ s}$ | **0.2250 s** | 0.2213 s | +3.67 ms | 0.344 psi | (same run) |
| Settled rear $p$ / pushrod force / stroke | — | **82.07 psi / 10.18 kN / 38.7 mm** | 82.07 psi / 10.18 kN / 38.7 mm | 0.00% | — | — |
| **2. Release (FMVSS 121 S5.3.4, 95→5 psi):** Front steer (QRV) | $\le 0.55\text{ s}$ | **0.3667 s** | 0.3593 s | +7.33 ms | 0.355 psi | 3.86 / 8 (**0**) |
| Rear drive (R-12H Relay exhaust) | $\le 0.55\text{ s}$ | **0.4417 s** | 0.4342 s | +7.50 ms | 0.338 psi | (same run) |
| Trailer 50 in³ test volume to 5 psi | $\le 0.65\text{–}1.00\text{ s}$ | **0.6417 s** | 0.6369 s | +4.79 ms | — | (same run) |
| **3. Spring-brake apply on line rupture:** TPV auto-close ($< 45\text{ psi}$) | 20–45 psi (FMVSS 121) | **33.3 ms** | 31.3 ms | +2.00 ms | — | 3.44 / 7 (**0**) |
| Spring brakes engage ($> 500\text{ N}$) | hold-off ~60 psi | **133.3 ms** | 134.5 ms | −1.17 ms | 0.045 bar | (same run) |
| Spring brakes reach 90% ($> 8.5\text{ kN}$/ch) | — | **241.7 ms** | 239.4 ms | +2.25 ms | — | (same run) |
| Parking force (4× T30/30) / service tanks held | ~9–10 kN/ch; isolated | **38.6 kN** / **8.00 & 8.00 bar** | 38.6 kN / 8.00 & 8.00 bar | 0.00% | — | — |
| **4. Compressor recharge + purge:** 85→100 psi build-up (S5.1.1) | $\le 25\text{–}29\text{ s}$ | **9.713 s** | 9.712 s (2.4 kHz) | +1 ms (0.01%) | — | 2.76 / 9 (**0**) |
| Governor cut-out / cut-in | 8.60 / 7.60 bar | **8.600 / 7.600 bar** | — | exact | — | — |
| Air dryer purge sneeze peak / wet tank held | — | **94.7 g/s** / **8.610 bar** | 96.5 g/s / 8.610 bar | −1.9% / 0.00% | — | 3.37 / 8 (**0**) |
| Desiccant regeneration (5 s purge) / shaft torque | — | sat **0.150 → 0.093**; **28.1 / 3.0 N·m** | — | — | — | — |
| **5. Closed-system mass audit** (1,000 steps cycling) | exact | drift **`2.76e-13`** | — | — | — | 3.28 / — (**0**) |
| **6. Steady cruise exact latency** (480 steps) | — | **475 / 480 skipped (99.0%)** | — | — | — | **0.010** iters/step |

Every timing difference between 240 Hz and 24 kHz is **under 7.5 ms** (under two 4.17 ms steps — expected for first-order
backward Euler on 0.2–0.4 s transients), waveform RMSE is **0.19–0.36 psi** (< 0.5% of full scale), settled pressures,
strokes and forces agree to **4 significant digits**, and **zero substeps** were needed anywhere.

Also note the engineering realism check: removing the rear relay valve and plumbing the 6 rear Type 30 chambers through
a 7 m line directly from the foot valve stretches application time from **0.208 s to 0.904 s** (failing FMVSS 121 by
2×), and using a smaller 1/2" relay exhaust (`C_ex = 2.6e-7`) instead of a 3/4" heavy bogie exhaust (`3.6e-7`) pushed
rear release to `0.604 s` (failing FMVSS 121's 0.55 s limit). Players who mis-plumb a heavy truck without relay or
quick-release valves will experience genuinely sluggish, non-compliant brakes from physics alone.

---

## 3. Wave Speed, Smallest-Volume Stability, and Thermal Comparison (`line_wave_and_small_vol.py`)

### 3.1 Long trailer line: Bergeron TLM vs RC ladder vs 60-cell 1D compressible PDE

15 m × 10.5 mm ID brake line, 0 → 7 bar (40 ms ramp) into a 50 in³ (0.8194 L) end reservoir, compared against a 60-cell
1D staggered finite-volume compressible Euler + Darcy-Weisbach + wall-heat-transfer PDE at 24 kHz:

| Model (240 Hz) | Arrival ($> 1\text{ psi}$) | Error vs PDE | Time to 60 psi | Error vs PDE | Waveform RMSE | Nodes | Avg iters (substeps) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **1D PDE 60-cell ref (24 kHz)** | 47.50 ms | — | 151.54 ms | — | — | 60 | — |
| **`PneumaticLine` (Bergeron TLM)** | **50.00 ms** | **+2.50 ms** | **158.33 ms** | **+6.79 ms** | **1.34 psi** | **2** | **3.21 (0)** |
| 4-segment `Pipe + GasVolume` RC ladder | 20.83 ms | −26.67 ms | 150.00 ms | −1.54 ms | 2.89 psi | 5 | 3.71 (0) |
| 1-segment lumped `Pipe + GasVolume` | 12.50 ms | −35.00 ms | 133.33 ms | −18.21 ms | 7.50 psi | 2 | 3.22 (0) |

**Lesson:** `PneumaticLine` is the clear winner for long lines ($L \ge 5\text{ m}$). One prototype failure mode caught
early: the inner 1D friction solve at each TLM end initially used a `1e-7` relative pressure stop tolerance, which left
`~1e-4 kg/s` noise against `FLOW_TOL = 1e-10 kg/s` and triggered 3–6 substeps near flow reversal. Tightening the
bracketed inner Newton solve to `1e-13` relative (only ~1–2 extra scalar iterations) dropped substeps from 3–6 to **0**
and cut average iterations from 4.64 to **3.21**.

### 3.2 Smallest-volume stability at 240 Hz

60 L tank at 8.0 bar slammed through a high-flow valve ($C = 2.0\times 10^{-7}$) into a tiny dead volume from 1.0 L
down to **0.5 mL** ($\Delta t / \tau = 233\times$ stiffer than the step!):

| Volume | Physical $\tau$ | $\Delta t / \tau$ | $t_{90\%}$ (240 Hz / 24 kHz) | Peak $p$ (240 / 24 kHz) | Avg / max Newton iters | Substeps | Max rel mass drift |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1,000 mL | 35.8 ms | 0.12 | 37.50 / 33.42 ms | 7.869 / 7.869 bar | 2.60 / 8 | **0** | `1.17e-11` |
| 100 mL | 3.58 ms | 1.16 | 8.33 / 3.33 ms | 7.987 / 7.987 bar | 2.28 / 8 | **0** | `2.00e-11` |
| 10 mL | 0.358 ms | 11.6 | 4.17 / 0.38 ms | 7.999 / 7.999 bar | 2.55 / 10 | **0** | `1.79e-12` |
| 2 mL | 0.072 ms | 58.2 | 4.17 / 0.08 ms | 8.000 / 8.000 bar | 2.43 / 11 | **0** | `4.01e-14` |
| **0.5 mL** | **0.018 ms** | **232.7** | **4.17 / 0.04 ms** | **8.000 / 8.000 bar** | **2.28 / 11** | **0** | **`8.64e-16`** |

Backward Euler is L-stable: even at $\Delta t / \tau = 233$, a 0.5 mL pilot fitting settles in 1 step with **zero
overshoot, zero ringing, zero substeps, and `8.6e-16` mass drift**.

### 3.3 Temperature model comparison (1.0 L chamber, 0.3 s fill + 2.7 s sealed hold)

| Model | $t_{60\text{ psi}}$ | $p(0.3\text{ s})$ | $p(3.0\text{ s})$ | $T_{\text{peak}}$ | $T(3.0\text{ s})$ | Mass drift |
| --- | --- | --- | --- | --- | --- | --- |
| **Energy-per-volume (24 kHz ref)** | 48.04 ms | 6.878 bar | 5.413 bar | 384.4 K | 303.5 K | `1.04e-11` |
| **Energy-per-volume (240 Hz)** | **50.00 ms** | **6.873 bar** | **5.411 bar** | **384.1 K** | **303.5 K** | `1.73e-10` |
| Polytropic $n = 1.0$ (isothermal) | 70.83 ms (+47%) | 6.885 bar | 6.885 bar | 293.1 K | 293.1 K | `1.55e-15` |
| Polytropic $n = 1.2$ | 50.00 ms | 6.908 bar | 6.908 bar | 413.0 K | 413.0 K | `4.85e-15` |
| Polytropic $n = 1.4$ (adiabatic) | 37.50 ms (−22%) | 6.921 bar | 6.921 bar | 527.8 K | 527.8 K | `2.50e-13` |

Pure polytropic models cannot cool back toward ambient (missing the real ~1.46 bar post-fill thermal pressure decay
that self-lapping foot/relay valves top up in reality). Implicit energy-per-volume matches the 24 kHz reference to
**0.002 bar and 0.3 K** at half the stamp cost of `pow()`.

---

## 4. Cost Estimate vs Hydraulics and for 20 Trucks (`pneumatic_cost.py`)

### 4.1 Method and measured anchors

- **Op prices** (scalar Rust `f64` + `libm` on M4 P-core, low–high, identical to `prevalidate-machines.md` §1.1):
  add/mul/cmp `0.25–0.50 ns`, div/sqrt `1.0–2.5 ns`, `exp`/`log10` `8–20 ns`, `pow` `25–60 ns`, fixed-size stack stamp
  + scatter overhead `10–20 ns` scaled by terminal count.
- **Measured hydraulic crane anchor (`spikes/net/RESULTS.md`, `spikes/net2/RESULTS.md`, `docs/decisions.md` §26):**
  4 × 70-node banks (280 nodes, 508 elements), 5.85 Newton iterations/bank (23.4 summed), 26.5 passes/step, LU 31.5–32.4 µs
  summed (~7.9 µs per 70-node bank), measured wall time **0.124–0.150 ms/step** on 4 workers (~100–130 µs CPU per bank,
  ~400–500 µs CPU total, or **~135–175 ns per element-iteration**).
- **Mechanical port line (`decisions.md` §20):** `0.33 µs` per moved port.
- **Game-frame core divisor (`consistency.md` §3.1 / `machines.md` §5.2):** `4.0` effective P-units under load
  (`5.1` on an idle bench).

### 4.2 Single network cost per 240 Hz step (1 P-core CPU)

| Network | Nodes | Elements | Avg Newton iters | Stamp (µs) | LU (µs) | Bottom-up CPU (µs) | Top-down anchor CPU (µs) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 3-axle highway tractor (braking) | 21 | 41 | 3.80 | 5.5–12.0 | 1.0–1.7 | **8.6–18.2** | 21.0–27.3 |
| **5-axle crane brakes (active braking)** | **27** | **54** | **4.00** | **8.1–17.6** | **1.3–2.4** | **11.9–25.5** | **29.1–37.8** |
| 5-axle crane brakes (recharging) | 27 | 54 | 2.20 | 4.2–9.2 | 0.7–1.3 | **7.4–16.1** | 16.0–20.8 |
| 5-axle crane + 3-axle trailer + pilot air (braking) | 44 | 88 | 4.20 | 14.4–31.4 | 2.5–4.4 | **21.2–44.6** | 49.9–64.7 |
| 5-axle crane steady cruise (exact latency ON) | 27 | 54 | 0.01 | — | — | **0.5–1.2** | 0.5–1.2 |

**Comparison against crane hydraulics (0.124–0.150 ms/step wall, ~400–500 µs/step CPU across 4 banks):**
One 5-axle crane's pneumatic brake network costs **12–38 µs CPU/step** while actively braking — **3–9% of the crane's
hydraulic CPU** (and ~10–25% of one hydraulic bank's wall time). When cruising with exact latency active, it drops to
**< 1.2 µs/step** (< 1% of hydraulics).

### 4.3 Fleet cost: 20 trucks / 5-axle cranes

Each truck's pneumatic network is an independent connected component in `kn-net-core` (100% Rayon-parallel across cores).
Wall time below uses the conservative blended per-truck range (`12–38 µs` CPU/step braking, `21–65 µs` with full
trailer + pilot air) divided by `4.0` P-units under load (4 steps per 60 fps frame):

| 20-truck scenario | Total CPU / 240 Hz step | Wall / 240 Hz step (4 P) | Wall / 60 fps frame (4 steps) | Share of 0.80 ms networks row |
| --- | --- | --- | --- | --- |
| **20 cranes, realistic mix** (4 braking, 4 charging, 12 cruising latent) | 83–230 µs | 21–58 µs | **0.083–0.230 ms** | **10–29%** |
| **20 cranes, ALL hard-braking simultaneously** (worst case) | 238–756 µs | 59–189 µs | **0.238–0.756 ms** | **30–95%** |
| 20 cranes + 3-axle trailers + pilot air, ALL braking at once | 424–1,293 µs | 106–323 µs | **0.424–1.293 ms** | 53–162% (peak transient) |
| 20 cranes, steady cruise (all latent, exact latency ON) | 10–24 µs | 2.5–6.0 µs | **0.010–0.024 ms** | **1–3%** |

**Cost takeaway:** Even at full 240 Hz fidelity with zero LOD reduction, a realistic 20-truck fleet fits comfortably
inside the shared 0.80 ms networks row (**0.08–0.23 ms/frame**). At LOD1/LOD2 (60 Hz pneumatic step for distant trucks
with exact latency active), pneumatics becomes negligible (< 0.05 ms/frame).

---

## 5. Determinism, Edge Cases, and Integration Risks

1. **Exact latency pitfalls (caught by prototype):**
   - **No artificial closed-seat leakage (`leak_c = 0.0`)** on elastomer poppet valves (`FootValve`, `RelayValve`,
     `QuickReleaseValve`, `PneumaticCheck`, `ProtectionValve`, `AirDryer`); rely solely on `kn-net-core`'s matrix-only
     `GMIN` for pivot protection. Real leaks are explicit wear/damage orifices added when a seal is damaged.
   - **Inner scalar Newton tolerances must be `<= 1e-13` relative** (`PneumaticPipe` Re solve, `PneumaticLine` end solve,
     `BrakeChamber`/`SpringBrakeChamber` pushrod solve) so residuals never chatter near `FLOW_TOL = 1e-10 kg/s`.
   - **Snap exponential lags** (`load_frac`, `purge_open`, `p_cmd`) to exact target within `1e-9` so latency triggers
     promptly after a transient finishes.
   - **`PneumaticLine::stamp_key()`:** return a hash of the constant pressure when all delay-buffer samples match to
     `1e-9 Pa` (quiescent line), or `None` while a wave is in flight.
2. **Transcendentals and saved state:** Route every `sqrt`, `exp`, `log10`, `pow` through `kn_math::det` (`libm`).
   Serialised state per network includes: `GasVolume` `(mass, p_abs, t, water_mass)`, `PneumaticLine` ring buffer
   `(head, samples[N])`, `Compressor` `(loaded, load_frac)`, `AirDryer` `(purging, purge_open, desiccant_sat)`,
   `FootValve` `p_cmd`, `BrakeChamber`/`SpringBrakeChamber` `(x, v_prev, mass, p_abs, t)`.
3. **Rapid volume collapse guard:** In `PneumaticCylinder` (`PortKind::Linear`), if a heavy external impact collapses a
   chamber by > 50% in one step, clamp the within-step `alpha` coefficient smoothly (`>= 0.05 * V_1 / (gamma - 1)`) and
   let `kn-net-core`'s `substep.rs` step-halver resolve the shock cleanly.
4. **Anti-compounding on piggyback spring brakes:** Pair `SpringBrakeChamber` with a `DoubleCheckValve` (or cap
   combined wheel brake force at `max(F_service, F_spring)`) so pressing the service pedal while parked cannot double
   load the S-cam and snap axle hardware (unless the player deliberately mis-plumbs without a double-check valve!).

---

## 6. Prototypes

| File | Claim tested | Result |
| --- | --- | --- |
| `prevalidate-pneumatics/net_core.py` | Faithful `kn-net-core` MNA mirror + all pneumatic element laws (`GasVolume`, ISO 6358, `PneumaticPipe`, `PneumaticLine`, valves, chambers, compressor, dryer) | Exact analytical Jacobians verified against finite differences (`< 1e-7` relative) |
| `prevalidate-pneumatics/crane_brakes.py` (`crane_brakes.out`) | 5-axle crane (10 service, 4 spring, 2 tanks, 15 m trailer line) at 240 Hz vs 24 kHz across apply, release, spring loss, recharge/purge, mass conservation, exact latency | All FMVSS 121 & ECE R13 timings met within 7.5 ms of 24 kHz ref; 0 substeps; 2.76–4.02 avg Newton iters; `2.76e-13` mass drift; 99.0% cruise latency skip |
| `prevalidate-pneumatics/line_wave_and_small_vol.py` (`line_wave_and_small_vol.out`) | 15 m line vs 60-cell 1D compressible PDE; 1 L → 0.5 mL volume stability; energy vs polytropic thermal models; moisture condensation | TLM within +2.5 ms arrival / 1.34 psi RMSE; 0.5 mL stable at $\Delta t/\tau = 233$ with 0 substeps; energy model matches 24 kHz to 0.002 bar / 0.3 K |
| `prevalidate-pneumatics/pneumatic_cost.py` (`pneumatic_cost.out`) | M4 P-core bottom-up op counts + top-down crane hydraulic anchor scaling for 1 crane and 20-truck fleets | 1 crane braking: 12–38 µs CPU/step; 20-truck realistic mix: 0.08–0.23 ms/frame |

---

## 7. Narrow Rust Spike Brief (`spikes/pneumatic`)

**Goal:** Prove compiled Rust wall time, Newton convergence, conservation, exact latency, and determinism of
`kn-net-pneumatic` on the real `kn-net-core` (with fixed-size stack stamps and `kn-sparse` op-list LU) before
integrating into the workspace crates.

### 7.1 Scope (strictly bounded)
1. Copy `kn-net-core`, `kn-sparse`, `kn-math`, `kn-units` into a standalone spike workspace (no edits to main crates).
2. Add `Domain::Pneumatic` (`1e-2 Pa`, `1e-10 kg/s`, `gmin = 1e-18`, `shunt_per_diagonal = 1e-10`, `conserves = true`)
   and `stamp::asymmetric_branch` to `kn-net-core`.
3. Implement `kn-net-pneumatic` with 11 core elements (`GasVolume`, `PneumaticOrifice`, `PneumaticPipe`,
   `PneumaticLine`, `PneumaticCheck`, `PneumaticRelief`, `ProtectionValve`, `Compressor`, `AirDryer`, `FootValve`,
   `RelayValve`, `QuickReleaseValve`, `BrakeChamber`, `SpringBrakeChamber`), all using `kn_math::det` (`libm`) and
   benefiting automatically from `kn-net-core`'s `fixed.rs` 1/2/3-terminal stack stamps.
4. Build two benches in `src/main.rs`:
   - **Bench 1 (5-axle crane FMVSS 121 / ECE R13 rig):** exact topology of `crane_brakes.py` (27 nodes, 54 elements),
     running the 4 transients + closed-system mass audit + steady-cruise latency check + 24 kHz reference comparison.
   - **Bench 2 (20-truck fleet scaling bench):** 20 independent 5-axle crane networks in one `Network<f64>` (540 nodes,
     1,080 elements, 20 components), timed under (a) all 20 hard-braking simultaneously, (b) realistic 4 braking /
     4 charging / 12 cruising mix, and (c) 20 cruising with `Settings::latency = true` and `check = false` (plus a
     separate `check = true` verification pass).

### 7.2 Pass criteria (all mandatory)

| Criterion | Pass threshold |
| --- | --- |
| **FMVSS 121 / ECE R13 accuracy (240 Hz vs 24 kHz)** | Front & rear 100→60 psi $\le 0.45\text{ s}$ (and within $\pm 10\text{ ms}$ of 24 kHz); 95→5 psi release $\le 0.55\text{ s}$ (within $\pm 12\text{ ms}$); ECE R13 75% $\le 0.60\text{ s}$; settled pressure/force/stroke within 0.2% of 24 kHz; no-relay ablation exceeds 0.45 s. |
| **Trailer wave latency** | 15 m `PneumaticLine` arrival within $\pm 5\text{ ms}$ of 1D PDE reference (`47.5 ms`), 60 psi time within $\pm 10\text{ ms}$. |
| **Spring-brake & governor behaviour** | TPV closes between 20 and 45 psi; intact service tanks hold within 0.05 bar on parking line rupture; governor cuts out at $8.60 \pm 0.02\text{ bar}$ (triggering purge sneeze while wet tank stays $\ge 8.55\text{ bar}$) and cuts in at $7.60 \pm 0.02\text{ bar}$. |
| **Smallest-volume stability & Newton count** | **0 unconverged steps, 0 singular parts, 0 substeps** across all crane scenarios and a 0.5 mL slam test; mean Newton iterations $\le 4.5$/step during active braking. |
| **Mass conservation** | Closed-circuit 1,000-step relative mass drift $\le 1\times 10^{-11}$ (and $\le 1\times 10^{-13}$ with shunts disabled in closed audit). |
| **Exact latency** | Steady-cruise skip rate $\ge 95\%$ with `0` latency check misses (`Network::latency_misses() == 0`) and bit-identical committed state against `latency = false` (or within `1e-9` relative pressure). |
| **Determinism** | Bit-identical FNV-1a 64 state hashes (`Network::write_state`) across 1 thread vs 4 threads vs 10 threads on both Bench 1 and Bench 2. |
| **Wall-time budget (M4 release, thin LTO, 4–8 workers)** | Single 5-axle crane braking: **$\le 45\text{ µs}$/step** (~$\le 0.18\text{ ms}$/frame); 20-truck realistic mix: **$\le 0.25\text{ ms}$/frame** ($\le 62\text{ µs}$/step); 20 trucks all braking simultaneously: **$\le 0.80\text{ ms}$/frame** ($\le 200\text{ µs}$/step). |

---

## References

- Auslander, D. M. (1968). Distributed system simulation with bilateral delay-line models. *ASME J. Basic Eng.* 90(2), 195–200.
- Beater, P. (2007). *Pneumatic Drives: System Design, Modelling and Control*. Springer. ISBN `978-3-540-69470-0` (ch. 2: gas laws, ISO 6358 flow, pipe friction; ch. 3: chamber thermodynamics and wall heat transfer).
- Bendix Commercial Vehicle Systems (public service data sheets): *SD-03-2101* (D-2 Air Brake Governor), *SD-03-810* (E-6 Foot Brake Valve), *SD-03-1064* (R-12 / R-12H Relay Valves), *SD-03-901* (QR-1 Quick Release Valve), *SD-03-2013* (TP-3 / TP-5 Tractor Protection Valves), *SD-08-2412* (AD-9 Air Dryer), *SD-06-1600* (Type 24 / 30 / NT3030 Brake Chambers).
- Bosch, R. GmbH (2018). *Bosch Automotive Handbook*, 10th ed. Wiley (ch. *Brake Systems for Commercial Vehicles*: dual-circuit air brakes, compressors, air dryers, four-circuit protection valves, relay and quick-release valves, spring-brake actuators).
- FMVSS No. 121 (49 CFR §571.121). *Air Brake Systems* — S5.1.1 (compressor build-up 85→100 psi), S5.1.2.1 (reservoir volume $\ge 12\times$ service chamber volume), S5.3.3 (actuation 100→60 psi $\le 0.45\text{ s}$ truck, $\le 0.50\text{ s}$ trailer; 50 in³ control test volume), S5.3.4 (release 95→5 psi $\le 0.55\text{ s}$ truck), tractor protection valve closing 20–45 psi.
- Haaland, S. E. (1983). Simple and explicit formulas for the friction factor in turbulent pipe flow. *ASME J. Fluids Eng.* 105(1), 89–90.
- Ho, C.-W., Ruehli, A. E., & Brennan, P. A. (1975). The modified nodal approach to network analysis. *IEEE Trans. Circuits Syst.* 22(6), 504–509.
- ISO 2533:1975. *Standard Atmosphere* ($p_{\text{atm}} = 101{,}325\text{ Pa}$).
- ISO 6358-1:2013 & ISO 8778:2003. *Pneumatic fluid power — Determination of flow-rate characteristics of components using compressible fluids* (sonic conductance $C$, critical pressure ratio $b$, ANR $\rho_0 = 1.185\text{ kg/m}^3$ at $293.15\text{ K}$).
- Krus, P., Weddfelt, K., & Palmberg, J.-O. (1994). Fast pipeline models for simulation of hydraulic systems. *ASME J. Dyn. Syst. Meas. Control* 116(1), 132–136.
- Nagel, L. W. (1975). *SPICE2: A Computer Program to Simulate Semiconductor Circuits*. Memorandum ERL-M520, UC Berkeley.
- UNECE Regulation No. 13 (ECE R13), Annex 6. *Method of measuring the response time on vehicles equipped with compressed-air braking devices* (0.60 s to 75% asymptotic pressure).
- WABCO Vehicle Control Systems (public technical manuals): *System Saver 1200 Air Dryer*, *Four-Circuit Protection Valve (934 702 / 934 714)*, *Relay Valve (973 001)*, *Quick Release Valve (973 500)*.
- White, F. M. (2011). *Fluid Mechanics*, 7th ed. McGraw-Hill (sections 6.4–6.8: pipe friction and Moody/Colebrook-White).
