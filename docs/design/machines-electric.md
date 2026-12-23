# Electric machines and power-electronic drives design

Detailed physical specification for Kinetic's electric machines and motor drives (`kn-electric-machine` plus
extensions to `kn-net-dc` and `kn-net-ac`, Phase 1e; plan sections 5.2, 17.6, 17.6a, 23.1 and 24; catalogues
[`docs/catalogue/electric-machines.md`](../catalogue/electric-machines.md),
[`docs/catalogue/ac-power.md`](../catalogue/ac-power.md) and
[`docs/catalogue/power-electronics.md`](../catalogue/power-electronics.md)).

See [`machines.md`](machines.md) for the master machines architecture, Featherstone shaft and `kn-net` coupling
pipeline, monster scenes (including 10,000 motors on one grid), determinism rules, crate layers and lab benches.

**Clean-room rule:** Every model, equivalent circuit and standard reference below comes from published electrical
machinery textbooks and IEC/IEEE standards (Chapman, Fitzgerald–Kingsley–Umans, Hughes & Drury, Kundur, Krause,
IEC 60034, IEC 60072, IEC 60909, IEC 61800, IEEE 421.5, IEEE 1547). Nothing is derived from any other game.

---

## 1. Existing foundation and what Phase 1e adds

`crates/kn-net-dc` and `crates/kn-net-ac` already provide two minimal machine elements coupled to `kn-physics` through
`kn-couple::Port` (`docs/decisions.md` #4):
- `kn_net_dc::DcMotor`: PM brushed motor (`V = R i + L di/dt + k ω`, `τ = k i`, backward-Euler `L`, implicit
  `c = k² / (R + L/Δt)`). Passes `DC-08` stall & no-load checks.
- `kn_net_ac::Generator`: 3-phase star-connected EMF behind constant `R + j X″_d` at a single fixed network frequency
  `ctx.omega`, zero rotor-angle dynamics, no AVR, no field decrement, no parallel synchronisation.

Phase 1e upgrades the machine layer to cover every electric machine and drive in `PLAN.md` §17.6a and §23.1 while
preserving the exact `Element<f64>` / `Element<Complex>` companion-stamp contract of `kn-net-core`:

| Machine family | Network domain | New physics added in Phase 1e |
| --- | --- | --- |
| **Brushed DC** (`motor_dc`, `starter_motor`) | `Network<f64>` | Series, shunt & compound field windings with magnetic saturation; brush voltage drop & wear; starter pinion mesh & solenoid drop-out |
| **Vehicle alternator** (`alternator_vehicle`) | `Network<f64>` | Claw-pole speed-dependent output & cut-in, 6-diode rectifier bridge, temperature-compensated voltage regulator, smart LIN trim |
| **Induction motor** (`motor_induction`, `soft_starter`, `vfd`) | `Network<Complex>` | Per-phase Steinmetz + deep-bar/double-cage rotor, positive/negative sequence (unbalanced & single-phasing), DOL, star–delta, soft-starter & VFD (`V/f` & vector) |
| **Synchronous generator** (`generator_synchronous`, `voltage_regulator`, `synchroniser`) | `Network<Complex>` | Dynamic rotor angle `δ`, `X″_d → X′_d → X_d` flux states, brushless exciter + AVR (shunt/aux/PMG fault survival & V/Hz roll-off), synchroscope & sync-check 25, out-of-phase closing torque, `P–f` & `Q–V` droop / isochronous sharing |
| **PMSM / BLDC + traction inverter** (`motor_pm`, `inverter_traction`, `motor_drive_lv`) | `Network<f64>` (DC link) + internal `d–q` | Interior/surface PM `d–q` model, MTPA, field weakening, MTPV, regenerative braking into DC link with overvoltage protection, IGBT/SiC losses, magnet demagnetisation |
| **Machine thermal** (all families) | `Network<f64>` (`kn-net-heat`) | 2-node (winding / core-frame) + 3rd magnet/rotor node for PM; IEC 60034-1 Class B/F/H rise & Montsinger insulation ageing |

---

## 2. Brushed DC machines and vehicle alternators

### 2.1 Permanent-magnet, series, shunt and compound DC motors

Every brushed DC machine obeys the armature circuit law (Hughes & Drury 2019, ch. 3; Fitzgerald et al. 2003, ch. 7)
with commutator brush drop `V_b(i_a) = V_b0 · tanh(i_a / i_b0)` (`V_b0 ≈ 0.5–1.0 V` per carbon brush pair) and
flux-per-pole saturation `Φ(i_f)` modelled by a smooth Fröhlich / `tanh` magnetisation curve:

```text
Armature loop:     V_a = R_a(T_w) · i_a + L_a · di_a/dt + V_b(i_a) + k_e · Φ(i_f) · ω
Electromagnetic:   τ_e = k_e · Φ(i_f) · i_a
```

- **Permanent-magnet (`PM`):** `Φ ≡ 1.0`, linear companion stamp in `kn-net-dc` (upgrading existing `DcMotor` with
  winding temperature `R_a(T_w) = R_a20 [1 + α_Cu (T_w − 20 °C)]`, brush drop and brush wear). Brush wear, heat and
  burst are `DcMachine`'s, of every kind (`decisions.md` §611).
- **Series-wound (`Series`, e.g., `starter_motor`, heavy 12/24 V winches):** Field winding `(R_f, L_f)` is in series
  with armature (`i_f = i_a`), giving high stall torque `τ ∝ i_a²` (saturating at high current) and dangerous no-load
  overspeed if mechanically unloaded! Magnetic saturation `Φ(i_a) = Φ_sat · tanh(|i_a| / i_sat) + Φ_res` keeps the
  Jacobian `∂i_a/∂V_a` smooth and strictly positive-definite in Newton's method.
- **Shunt-wound (`Shunt`):** Separate field terminal pair `(F+, F−)` (typically across supply `V_f = V_a`) with field
  time constant `L_f / R_f`; weakening `i_f` raises no-load speed. Loss of field excitation under light load causes
  runaway speed (real failure mode).
- **Compound:** Cumulative or differential sum `Φ(N_sh i_sh ± N_se i_a)`.
- **Exact exponential RL integration for fast electrical time constants:** As identified in `validation.md` §2.7 (`DC-05`),
  when `τ_e = L_a / R_a < 2 Δt` (typical small PM/starter motors have `τ_e ≈ 0.5–3 ms`), backward Euler introduces
  up to 50% step-1 current lag. Armature and field RL states use the exact zero-order-hold (ZOH) companion equivalent
  (Franklin, Powell & Workman §4.3):
  ```text
  α = exp(−R Δt / L),      i_new = α · i_old + ((1 − α) / R) · (V_eff)
  ```
  with Norton conductance `G_eq = (1 − α) / R` and exact implicit shaft damping `c = (k_e Φ)² · G_eq` handed to
  `kn-physics` via `PortDrive::Torque`.

### 2.2 Starter motor & vehicle claw-pole alternator

- **Starter motor (`starter_motor`):** Series-wound or PM-gear-reduction DC motor + solenoid pull-in/hold-in coil
  (`kn-net-dc` relay element) that engages its pinion (`M-GEAR`) onto the flywheel ring gear through an internal
  overrunning sprag (`clutch_overrunning`) so the firing engine cannot overspeed the starter armature. Below solenoid
  hold voltage (weak/cold battery), the solenoid chatters/clicks without closing the main contacts.
  - **The solenoid's plunger is a state** (pre-validation 2026-12-12), with a 10–30 ms mechanical time constant and
    pull-in/drop-out hysteresis. Its hold-in sags with the battery; a per-step voltage threshold instead flipped the
    solenoid at up to 120 Hz in the prototype, which is numerical, not the real click. The plunger position is saved
    state.
  - The battery–starter loop itself is benign at 240 Hz: the starter's `c h / J` is about 0.04 on its armature and the
    loop's `L/R` (about 2 ms) is under a step, so the exact ZOH stamp is required and sufficient. In the cold-start
    prototype (2.8 L diesel, 760 CCA battery, 45:1 series starter) cranking speed matched a 24 kHz reference within
    1.5 % and the battery minimum within 0.1 V.
  - **As built (decision §562):** `kn_net::dc::Solenoid`, two windings on one plunger of a place and a speed, its pull a
    gapped magnet's; `kn_stress::machines::ColdStart` cranks through it.
- **Vehicle alternator (`alternator_vehicle`):** Claw-pole synchronous generator feeding a 6-diode rectifier into the
  DC bus (`V_B+`), represented as a single nonlinear DC `Element<f64>` with an internal excitation state `i_f` driven
  by the voltage regulator (`V_reg = 14.4 V` at `25 °C` with `−4 mV/°C/cell` temperature compensation, or LIN-commanded):
  ```text
  E_rect(ω, i_f) = k_alt · Φ(i_f) · |ω| − 2 V_diode
  I_out          = max(0, (E_rect − V_B+) / Z_eff(ω)),      Z_eff(ω) = √(R_s² + (p ω L_s)²)
  ```
  Naturally reproduces zero output below cut-in speed (`E_rect ≤ V_B+`), internal synchronous-reactance current limiting
  (self-limiting at rated amps ~6,000 alternator rpm without blowing fuses), diode failure (shorted diode drains battery
  when stopped; open diode cuts output by 33% and adds ripple; built, `Alternator::ripple`, held to
  ngspice by DC-14, decisions §701), and mechanical drag torque `τ = −(V_B+ I_out + P_loss)/ω`
  back through the `M-BELT` pulley joint.

---

## 3. Three-phase induction machines and starting methods

### 3.1 Steinmetz equivalent circuit & unbalanced sequence decomposition

Three-phase squirrel-cage induction motors (`motor_induction`, IEC 60034 frames 56–355 plus rail traction motors) plug
directly into `kn-net-ac`'s three-phase complex phasor network (`Network<Complex>`).

Let synchronous electrical speed be `ω_e = ctx.omega` (from the AC island), pole pairs `p`, mechanical shaft speed `ω_m`,
and slip:
```text
s_+ = (ω_e − p ω_m) / max(ω_e, ω_min)       (positive sequence; forward rotating field)
s_− = 2 − s_+                               (negative sequence; backward rotating field)
```
To capture **both** balanced operation (`AC-04`–`AC-07`) and real-world **unbalanced supply / single-phasing** (e.g.,
one blown fuse causing heavy heating and lost starting torque, `electric-machines.md`), the motor stamps its exact
Fortescue symmetrical-component admittance matrix `Y_abc = A · diag(Y_0, Y_+, Y_−) · A⁻¹` into the 3 phase terminals
(plus optional star neutral node):
```text
Z_r(s)    = (R_2'(s) / s_eff(s)) + j X_2'(s)                      (deep-bar/double-cage: R_2' rises & X_2' drops with |s|)
Z_seq(s)  = R_1(T_w) + j X_1 + (j X_m ∥ R_c ∥ Z_r(s))
Y_+       = 1 / Z_seq(s_+),       Y_− = 1 / Z_seq(s_−),       Y_0 = 0 (ungrounded star/delta)
```
where `s_eff(s)` clamps `|s|` away from exact zero (`s_eff = sign(s) · max(|s|, 10⁻⁶)`) so `Y_+` smoothly reduces to
the magnetising branch `1 / (R_1 + j X_1 + (j X_m ∥ R_c))` at exact synchronous speed (`s = 0`).
- **Electromagnetic torque (Fitzgerald et al. §6.4; Chapman §7.4):**
  From the solved positive- and negative-sequence phase voltages `(V_+, V_−)` and rotor currents `(I_2+, I_2−)`:
  ```text
  τ_e = (3 p / ω_e) · [ |I_2+|² · (R_2'(s_+) / s_+) − |I_2−|² · (R_2'(s_−) / s_−) ]
  ```
  - Generates motoring torque for `0 < s_+ < 1`, regenerative braking for `s_+ < 0` (supersynchronous), and plugging
    braking for `s_+ > 1`.
  - Under single-phasing (`V_− = V_+` at standstill `s_+ = s_− = 1`), `τ_e = 0` — the motor hums, draws locked-rotor
    current and trips its thermal overload (`motor_protection`), exactly as a real three-phase motor does!
- **Rotor-flux transient above about 5 kW** (pre-validation 2026-12-12): the quasi-static Steinmetz circuit misses the
  "electromechanical transients and inrush" §17.6a asks for. Motors above about 5 kW add the **third-order (rotor-flux)
  model** (Kundur 1994 §7.2): one complex rotor-flux state a motor, stepped by exact ZOH. It governs re-acceleration
  after a voltage dip and a genset taking a motor block load. Smaller motors keep the steady circuit. In the prototype
  a 15 kW DOL run-up matched its reference within 1 % (0.508 s against 0.502 s), and a 0.37 kW motor (`c h / J` =
  0.95) ran up with one step of timing error.
- **Implicit shaft damping (`PortDrive::Torque`):**
  The network port linearisation computes `c_em = −∂τ_e/∂ω_m` analytically from `∂Y_+/∂s_+`, which is strictly positive
  on the normal operating slope (`s_+ < s_max`) and clamped to `max(0, c_em)` on the unstable pull-out side (`s_+ > s_max`)
  so `kn-physics` receives a unconditionally stabilising implicit drive (`Drive::Torque`).
- **Nameplate parameter estimator (`PLAN.md` §24.1):** When a player or maker enters datasheet nameplate ratings
  (`P_rated`, `V_LL`, `f`, `N_rated`, `η`, `cos φ`, `I_LRA/I_n`, `T_LRA/T_n`, `T_max/T_n`) in the engineering view, an
  offline/load-time algebraic solver fits `(R_1, X_1, R_2', X_2', X_m, R_c)` to IEC 60034 parameters within `±1%`.
  Built: `kn_net_ac::MotorPlate::fit`, with the second cage it needs (`MotorCircuit::outer`), `docs/decisions.md` §710; the
  smallest motors come within 5 to 12 %, and `miss` says so.

### 3.2 Starting methods (`DOL`, `Star-Delta`, `Soft Starter`, `VFD`)

Every starter is a real placed circuit or power-electronic module — no motor switches its own mode silently:

1. **Direct-On-Line (DOL):** Contactor connects motor terminals directly to bus; draws full `5–8× I_n` locked-rotor
   inrush, visibly dipping a diesel genset's terminal voltage and speed (`MECH-06` + `AC-04`).
2. **Star–Delta (`AC-05`):** Six-terminal motor (`U1,V1,W1,U2,V2,W2` wired as three independent phase branches inside
   `Network<Complex>`) switched by three real placed contactors (`Main`, `Star`, `Delta`) with timer interlock:
   - In star, phase voltage is `V_LL / √3`, so both line current and starting torque drop to **exact `1/3` of DOL**.
   - Open-transition dead time (`30–60 ms`) prevents phase-to-phase short; closing delta without adequate speed gives
     a real current spike.
3. **Soft starter (`soft_starter`, `AC-06`):** Placed 3-phase series element modelling thyristor phase-angle voltage
   control via effective RMS voltage gain `α_v ∈ [0.25, 1.0]` (voltage ramp or closed-loop current limit `I ≤ I_lim`,
   plus optional kick-start pulse and soft-stop ramp), bypassing via an internal contactor once `α_v = 1` and speed
   reaches `> 95%`. Current scales linearly with `α_v` and torque scales as `α_v²` (`I = α_v I_DOL`, `T = α_v² T_DOL`);
   thyristor conduction loss `3 · V_T0 · I_rms` heats its heatsink until bypassed.
4. **Variable-Frequency Drive (`vfd`, `AC-07`):** Decouples the supply-side AC network (`f_grid`) from a **motor-side
   variable-frequency sub-network** (`f_out ∈ [0.5, 400] Hz`) through an internal DC link (`V_dc` capacitor + active
   braking chopper & external `resistor_grid`):
   - **Constant-`V/f` mode:** Sets `V_out = V_boost + (V_rated − V_boost) · min(f_out / f_base, 1.0)`; motor reactances
     scale linearly with `f_out` (`X(f) = (f_out / f_base) X_base`), maintaining rated flux and full torque from near
     zero speed without DOL inrush!
   - **Scalar slip-compensation / flux-vector mode:** Regulates torque-producing current `I_q` directly up to overload
     limit (`150%` for 60 s). Built scalar: slip made up (`SlipCompensation`, §613) and the current held by folding the
     frequency back, with the overload trip (`drive::limit::CurrentLimit`, §702).
   - **Supply-side power conservation:** Draws real active power `P_in = (P_out + P_vfd_loss) / η_vfd` at rectifier power
     factor (`~0.95` displacement PF, flagging harmonic distortion index `THD_I` for generator/capacitor resonance
     checks). Braking energy flows into the DC link; without a braking resistor or regenerative front end, DC-link
     overvoltage trips the VFD (`OV trip`).

**As built** (`decisions.md` §1148): soft starters, drives and the e-axle's inverter have chips on a heat sink that dust or a dead pump leaves hot; they let
go of current and then trip. A single-phase motor has a run capacitor, the farm's generator burns behind stopped louvres or seizes a dry bearing, and
alternators wear their brushes. The starter's supply can stand unearthed, with a monitor on it (§1230).

---

## 4. Synchronous generators, AVR, synchronising and parallel load sharing

### 4.1 Multi-reactance phasor model and rotor-angle swing dynamics

Upgrading `kn_net_ac::Generator` to satisfy `PLAN.md` §17.6a, §23.1 and `validation.md` `AC-08`, `AC-09`, `MECH-06`
(Kundur 1994, chs. 3–5, 8, 11; Chapman ch. 4; IEC 60909-0):

Each synchronous generator tracks:
- Mechanical shaft angle `θ_m` and speed `ω_m` from `kn-physics` (`PortMotion::Turning`).
- Electrical rotor phase angle `δ_e` relative to the AC island's synchronous reference frame `θ_ref` (`dθ_ref/dt = ω_ref`):
  ```text
  δ_e = p · θ_m − θ_ref     (wrapped to (−π, π], with absolute turns tracked for pole-slip detection)
  ```
- Direct- and quadrature-axis flux-decay internal voltages `(E′_q, E″_q, E″_d)` integrated with exact exponential ZOH
  on open-circuit time constants `(T′_d0, T″_d0, T″_q0)` (Kundur §5.1):
  ```text
  T′_d0 · dE′_q/dt = E_fd − E′_q − (X_d − X′_d) · I_d
  T″_d0 · dE″_q/dt = E′_q − E″_q − (X′_d − X″_d) · I_d
  T″_q0 · dE″_d/dt = −E″_d + (X_q − X″_q) · I_q
  ```
  - **Steady state** (`d/dt = 0`): reduces **algebraically** to the classical steady-state synchronous impedance model
    `E_f = V_t + I (R_a + j X_d)` (round rotor) or two-reaction saliency `(X_d, X_q)` — matching `AC-08` within `< 0.1%`!
  - **Sub-transient fault instant** (`t = 0⁺`): `(E″_q, E″_d)` are continuous across the step, so initial bolted fault
    current is governed by `X″_d` — matching IEC 60909-0 (`AC-10`) within `< 0.5%`!
  - **Decrement:** Over `0.03–0.5 s` after a fault, `E″` decays to `E′` and then toward sustained short-circuit current
    set by the exciter type (shunt collapses on dead short; auxiliary winding or PMG sustains `~3× I_n` long enough for
    downstream breaker discrimination, `PLAN.md` §17.6a!).
- **Stamping into `Network<Complex>`:** Each phase `k ∈ {0, 1, 2}` stamps Norton source `I_src,k = E″_k / Z″` behind
  sub-transient impedance `Z″ = R_a(T_w) + j (ω_e / ω_rated) X″_d`, where `E″_k = (E″_q + j E″_d) · e^(j (δ_e − 2πk/3)) · (ω_m / ω_rated)`.
  - At every step, `E″` and `(I_d, I_q)` are aligned to the machine's own rotor angle `δ_e`, so two or more generators
    on the same bus exchange real synchronising power `P_sync ≈ (E_1 E_2 / X_tot) sin(δ_1 − δ_2)` naturally!
- **Air-gap electromagnetic torque & damping:**
  ```text
  τ_e = −(3 p / ω_e) · Re(Σ_k E″_k I_k*) − D_amort · (p ω_m − ω_ref)
  ```
  The damper-winding damping `D_amort` enters `kn-physics` implicitly via `Drive::Torque`. The **synchronising torque is
  explicit in `δ`**: a joint drive carries torque and damping only, so the first version's "optional angular spring
  stiffness across one step" does not exist and is deleted (pre-validation 2026-12-12). Explicit angle stiffness is
  stable for every realistic set: at `H` = 0.30 s the swing frequency matched the closed form within 1.3 % for
  `X` = 0.15–0.60 (`ω_n h` 0.12–0.25), and even a 10 kVA set with `H` = 0.1 s on a stiff bus has `ω_n h` ≈ 0.45. A
  120° out-of-phase closure gave its first torque peak at `E V / X″` exactly. Cross-machine synchronising torque
  (paralleled sets) is likewise explicit through the network solve. The `X″/X′/X` flux states step by exact ZOH.

### 4.2 Dynamic AC island frequency (`ω_ref`)

In `kn-net-ac`, each connected electrical island (already discovered by component union-find, `docs/decisions.md` #16)
tracks its own synchronous reference frequency `ω_ref` and reference angle `θ_ref`:
- **Single generator island:** `ω_ref = p ω_m` (exact shaft frequency; `δ_e = 0`).
- **Multi-generator parallel island:** Centre-of-inertia (COI) weighted frequency (Kundur §13.1):
  ```text
  ω_ref = (Σ_i J_i · p_i · ω_m,i) / (Σ_i J_i · p_i²),        θ_ref(t + Δt) = θ_ref(t) + ω_ref · Δt
  ```
- **Grid-tied island (infinite/utility bus):** `ω_ref = 2π · 50.0 Hz` (or `60.0 Hz`), stiffly anchored by the utility
  substation's inertia.
- **Zero-speed / dead island:** `ω_ref` floors cleanly at `10⁻³ rad/s` for impedance conditioning while EMF is strictly
  zero (`docs/decisions.md` #8 #22).

### 4.3 Excitation, AVR, synchronising and parallel load sharing

1. **Brushless exciter & AVR (`voltage_regulator`, IEEE 421.5 simplified AC1A/ST1A):**
   - Senses placed `E-TERM` voltage (`V_sense`; a broken sensing wire drives field to ceiling → real over-voltage trip!).
     Built (`Avr::step_sensing`, `protection::Bounds`, §703).
   - Under-frequency V/Hz roll-off knee (default `f_knee = 47.5 Hz` on 50 Hz sets): below `f_knee`, voltage reference
     drops proportionally with `f / f_knee` so the engine can recover from heavy block loads without saturating the core
     or stalling.
   - Reactive power droop (CT input): `V_ref,eff = V_set − k_Q · Q_pu` (`k_Q ≈ 0.03–0.05`) for stable reactive load
     sharing between paralleled sets.
   - **Fault survival (`PLAN.md` §17.6a):**
     - *Shunt AVR:* Powered from generator terminals; ceiling `E_fd,max ∝ V_t / V_rated`, so a bolted 3-phase fault
       collapses excitation after ~100 ms.
     - *PMG / Auxiliary-winding AVR:* Powered by an independent permanent-magnet pilot exciter on the shaft; ceiling
       `E_fd,max ∝ ω_m / ω_rated`, sustaining `300% I_n` short-circuit current for 10 s so protection relays discriminate.
   - Over-excitation limiter (OEL) thermal timer protects field windings from sustained ceiling current.
2. **Synchronising to a live bus (`synchroniser`, IEEE 1547 / ANSI 25):**
   - Compares incoming generator terminal phasor `V_gen ∠ θ_gen` and busbar phasor `V_bus ∠ θ_bus` from `Network<Complex>`.
   - Synchroscope angle `Δθ = θ_gen − θ_bus` rotates at slip frequency `Δf = f_gen − f_bus`.
   - Sync-check relay (25) permits breaker closure only inside `( |ΔV|/V_n ≤ 5%, |Δf| ≤ 0.2 Hz, |Δθ| ≤ 15° )` (configurable).
   - **Manual out-of-phase closure (bypassing 25):** Closing at `Δθ = 90°–180°` injects real circulating current
     `I_sync ≈ 2 E / (X″_d1 + X″_d2)`, producing a violent transient shaft torque spike (shearing flexible couplings,
     rocking engine mounts, slipping poles and tripping magnetic overcurrent/reverse-power protection!).
3. **Parallel active load sharing (`power_controller`):**
   - **Speed droop (`AC-09`):** Each set's governor follows `f_ref = f_0 − R_i · (P_i / P_rated,i)`. Two sets on the
     same bus lock to one frequency `f_bus`, sharing active load strictly in proportion to `(f_0 − f_bus) / R_i` with
     zero communication wires.
   - **Isochronous load sharing:** Placed analogue/CAN load-share bus averages per-unit load `p̄_pu = (1/N) Σ (P_i / P_rated,i)`
     and biases each governor `Δf_bias,i = K_ls (p̄_pu − P_i / P_rated,i)`, holding exact `50.00 Hz` across all loads; a
     severed share wire breaks symmetry and makes one set hunt or motor (`reverse power 32` trip). Built on bench 2 (§703).
4. **Protection (`synchronous::protection`, `docs/decisions.md` §592):** each set's relay opens its breaker on reverse power (32), a lost
   field (40), a slipped pole (78), and voltage (59, 27) or frequency (81) out of bounds for too long (§703).

---

## 5. PMSM / BLDC traction motors and inverters

### 5.1 Synchronous `d–q` electromagnetic model (`motor_pm`)

For traction, hybrid and auxiliary permanent-magnet synchronous motors (`10 W` fans to `400 kW` interior-PM e-axles,
Krause et al. 2013, ch. 6; Hughes & Drury ch. 9):
```text
v_d = R_s(T_w) · i_d + L_d · di_d/dt − ω_e · L_q · i_q
v_q = R_s(T_w) · i_q + L_q · di_q/dt + ω_e · (L_d · i_d + ψ_f(T_mag))
τ_e = (3 / 2) · p · [ ψ_f(T_mag) · i_q + (L_d − L_q) · i_d · i_q ]
```
- **Surface PM (`L_d = L_q`):** Reluctance term vanishes; pure `τ_e = (3/2) p ψ_f i_q`.
- **Interior PM (`L_q > L_d`):** Reluctance torque adds substantial efficiency and wide constant-power speed range.
- **Magnet thermal & demagnetisation:** Residual flux `ψ_f(T_mag) = ψ_f,20 · [1 + α_Br (T_mag − 20 °C)]`
  (`α_Br ≈ −0.0011 K⁻¹` for NdFeB). Above irreversible demagnetisation threshold `T_demag` (`120–180 °C` by grade)
  under heavy negative `i_d` or short-circuit current, `ψ_f,20` permanently decays! Built as the magnet's own coercivity against
  the field in it (`pmsm::magnet`, §590).
- **Spinning PM with inverter off:** Back-EMF `V_bemf,LL = √3 · ω_e · ψ_f / √2` persists whenever the rotor turns; if
  `V_bemf,peak > V_dc`, uncontrolled diode-rectifier braking pushes current back into the DC link (real EV towing hazard).
  Built from the circuit run beforehand (`pmsm::coasting`, §590).

### 5.2 Traction inverter FOC, MTPA, field weakening and DC-link coupling (`inverter_traction`)

At 240 Hz, the inner current loop (`f_bw ≈ 500–2,000 Hz`) is much faster than `Δt = 4.167 ms`, so `inverter_traction`
solves the exact **steady-state constrained optimal current locus** `(i_d*, i_q*)` subject to thermal-derated phase
current limit `I_max(T_j)` and DC-link voltage hexagon/circle limit `V_max = V_dc / √3` (SVPWM linear limit):

1. **Below base speed (MTPA — Maximum Torque Per Ampere):**
   Solves the closed-form quadratic for `i_d ≤ 0` maximising `τ_e` for minimum `i_d² + i_q²` (Morimoto et al. 1994):
   ```text
   i_d,mtpa = (ψ_f − √(ψ_f² + 8 (L_d − L_q)² I_s²)) / (4 (L_d − L_q))       (0 if L_d = L_q)
   ```
2. **Above base speed (Field Weakening & MTPV):**
   When `v_d² + v_q² > V_max²`, negative `i_d` is increased along the voltage ellipse `(L_d i_d + ψ_f)² + (L_q i_q)² = (V_max / ω_e)²`
   intersected with the current circle `i_d² + i_q² ≤ I_max²` (and MTPV hyperbola if `ψ_f / L_d < I_max`). Solved to
   machine precision in 3–4 guarded Newton iterations (`~0.15 µs`).
3. **Inverter losses & DC-link `Element<f64>` stamp:**
   ```text
   P_cond = 3 · (V_ce0 · I_avg + r_on(T_j) · I_rms²)        (IGBT / SiC MOSFET conduction)
   P_sw   = f_sw · (E_on + E_off + E_rr) · (V_dc / V_ref) · (I_rms / I_ref)
   P_dc   = P_mech + P_cu,motor + P_fe,motor + P_cond + P_sw
   I_dc   = P_dc / max(V_dc, V_min)
   ```
   - During **regenerative braking** (`P_mech < 0`), `P_dc < 0` injects current into the DC-link network (`kn-net-dc`).
     The element stamps its exact Norton linearisation `∂I_dc/∂V_dc = −P_dc / V_dc²` (clamped positive for Newton
     stability with an internal DC-link bus capacitance `C_dc` in `kn-net-dc`!).
   - If the battery BMS opens its contactor during regen, `V_dc` charges `C_dc` rapidly until the braking chopper fires
     or the inverter trips on DC-link overvoltage (`OV_fault`), dropping regen torque cleanly!

---

## 6. Thermal models and insulation ageing

Every electric machine and power-electronic module couples its losses (`P_cu`, `P_fe`, `P_mag`, `P_sw`, `P_mech_bear`)
into `kn-net-heat` using a compact 2- or 3-node lumped thermal network (IEC 60034-1; Mellor et al. 1991):

```text
  P_cu ──► [ Node 1: Stator Winding (C_w, T_w) ] ──(G_w-f)──► [ Node 2: Frame / Core (C_f, T_f) ] ──(G_cool)──► Air / Coolant
                                                                       ▲
  P_fe + P_bear ───────────────────────────────────────────────────────┘
  (PM machines add Node 3: Rotor/Magnet (C_r, T_mag) coupled via air-gap conductance G_gap(ω) to Node 1 & Node 2)
```

- **Cooling conductance `G_cool`:**
  - TEFC air-cooled (IC411): `G_cool(ω) = G_nat + G_fan · (|ω| / ω_rated)^0.8` — running an induction motor at full
    torque on a VFD at 10 Hz cuts shaft-fan cooling dramatically and overheats the windings unless an external blower
    (IC416) is placed!
  - Liquid-cooled (water jacket / oil spray): connects Node 2 directly via `kn-net-heat::Transport` to the placed
    coolant/oil circuit.
- **Insulation ageing (IEC 60085 / Montsinger 10 °C rule):**
  Relative thermal ageing rate `r_age = 2^((T_w − T_class) / 10 K)` (`T_class = 130 °C` B, `155 °C` F, `180 °C` H);
  sustained operation past `T_class + 30 K` triggers winding insulation short-circuit fault. Motors on a network carry it
  (`kn_couple_machines::MotorHeat`, §589).

---

## 7. Data layout, solver interface and crate boundaries

### 7.1 SoA data layout & memory at 10,000 motors

| Machine storage | Contents (SoA arrays) | Bytes / unit | 10,000 units |
| --- | --- | --- | --- |
| `DcMachineBank` | `(R_a, L_a, R_f, L_f, k_e, Φ_sat, i_a, i_f, T_w, brush_wear, ω, τ, c_em)` | 160 B | 1.6 MB |
| `InductionBank` | `(R_1, X_1, R_2', X_2', X_m, R_c, p, s_+, s_−, T_w, T_f, ω, τ, c_em)` | 192 B | 1.9 MB |
| `SyncGenBank` | `(X_d, X′_d, X″_d, X_q, X″_q, T′_d0, T″_d0, δ_e, E′_q, E″_q, E″_d, E_fd, AVR state, droop)` | 320 B | 3.2 MB |
| `PmsmInverterBank` | `(R_s, L_d, L_q, ψ_f, p, I_max, i_d, i_q, V_dc, T_w, T_mag, T_j, P_loss, ω, τ, c_em)` | 224 B | 2.2 MB |

*Memory footprint at 10,000 electric machines:* **~2.0–3.2 MB** for machine state (plus `kn-net` sparse graph ~18–25 MB;
far below the 6 GB ceiling).

### 7.2 Crate boundaries

- **`kn-electric-machine`** (new crate in `group machines`, rank 12): pure electromagnetic, FOC/MTPA/FW, AVR,
  synchroniser, deep-bar Steinmetz, and thermal-ageing math. Depends only on `foundation` (`kn-units`, `kn-math`).
- **`kn-net-dc`** & **`kn-net-ac`** (existing `group networks`, rank 12): host the thin `Element<f64>` /
  `Element<Complex>` adapters (series/shunt DC, vehicle alternator, induction motor, soft starter, VFD, multi-reactance
  synchronous generator, traction inverter DC-link port) calling pure math helpers or holding their own minimal state so
  `networks` never violates layer rules (see [`machines.md` §6](machines.md#6-crate-boundaries-and---lab-machines) for
  exact `layers.txt` placement).

---

## 8. Validation cases and edge cases

### 8.1 Validation cases (tied into `docs/design/validation.md`)

| ID | Description | Reference / Standard | Stated tolerance | Tier |
| --- | --- | --- | --- | --- |
| **`DC-08`** | PM DC motor stall torque (`3.02857 N·m`), no-load speed (`254.40 rad/s`), mechanical time constant `τ_m = 0.8400 s` | `validation.md` §2.1; Hughes & Drury §§3.2–3.4 | `0.01%` stall, `0.1%` no-load, `2%` at `t = τ_m` | **CI** |
| **`AC-04`** | 4-pole 400 V 50 Hz induction motor DOL: locked rotor (`128.8 A`, `89.51 N·m`), breakdown (`s = 0.1753`, `235.1 N·m`), full load (`22.05 A`, `82.37 N·m`, `cos φ = 0.880`) | `validation.md` §2.2; Fitzgerald et al. §6.4; Chapman §7.4 | `0.5%` current, torque & power | **CI** |
| **`AC-05`** | Star–delta starting: star `I_line` and `T_start` are exact `1/3` of DOL; delta transition converges to `AC-04` | `validation.md` §2.2; Hughes & Drury §7.4 | `0.5%` | **CI** |
| **`AC-06`** | Soft starter at 50% voltage (`I = 0.5 I_DOL`, `T = 0.25 T_DOL`) & 5 s ramp | `validation.md` §2.2; Hughes & Drury §7.4 | `0.5%` steady; `2%` ramp trace | **Gate** |
| **`AC-07`** | VFD constant-`V/f` at 25 Hz / 200 V (`708 rpm`, `I_1 = 21.42 A`, `T = 77.71 N·m`) | `validation.md` §2.2; Hughes & Drury §8.2 | `1%` | **CI** |
| **`AC-08`** | 100 kVA synchronous generator + PI AVR at `0.80 lag` (`|E_f| = 457.8 V`, `δ = 28.38°`) & unity PF (`365.2 V`, `δ = 49.36°`) | `validation.md` §2.2; Kundur §§3.4, 8.1 | `0.5%` `E_f, V_t`; `0.5°` `δ` | **CI** |
| **`AC-09`** | Two paralleled gensets (`100 kW` + `200 kW`, `210 kW` load): equal 4% droop (`70 / 140 kW`, `50.60 Hz`), unequal 3%/5% droop (`95.45 / 114.55 kW`, `50.068 Hz`), plus `Q–V` reactive droop | `validation.md` §2.2; Kundur §11.1.2 | `0.5%` `P_1, P_2`; `±0.02 Hz` `f` | **Gate** |
| **`THM-04`** | 15 kW IE3 motor winding rise at 100% (`ΔT = 79.8 K`, Class B) & 125% (`106.7 K`, warning before Class F `155 °C`) | `validation.md` §2.5; IEC 60034-1 Table 7 | `1%` steady `ΔT`; `2%` transient | **Gate** |
| **`EM-01`** | Series DC motor torque `∝ i²` (unsaturated) & starter cranking under sagging battery voltage | Fitzgerald et al. §7.5 | `1%` vs closed-form saturated curve | **CI** |
| **`EM-02`** | Induction motor single-phasing (one phase open): zero locked-rotor torque, positive/negative sequence current balance & thermal trip | Chapman §7.8 | `< 10⁻³ N·m` locked-rotor torque; exact sequence power | **CI** |
| **`EM-03`** | Synchronous generator bolted 3-phase fault: `X″_d` initial current (`AC-10`), PMG sustains `~3× I_n` while shunt exciter collapses | IEC 60909-0; Kundur §5.1 | `0.5%` initial `I″_k`; sustained current ratio within `5%` | **CI** |
| **`EM-04`** | Out-of-phase synchronising (`Δθ = 120°`) vs in-sync (`Δθ = 5°`): sync-check 25 blocks `120°`; forced close spikes torque `> 4× T_rated` & trips breaker | IEEE 1547; Kundur §12 | Exact relay block/pass; transient torque within `10%` of analytical `2 E / X″` | **CI** |
| **`EM-06`** | Induction motor re-acceleration after a 30 % voltage dip, and a genset taking a motor block load, with the third-order model | Kundur (1994) §7.2; a fine-step reference of the same model | Speed and current traces within 2 % of the reference; DOL run-up time within 1 % | **CI** |
| **`EM-07`** | Starter solenoid on a sagging battery | Plunger dynamics with hysteresis | One click per pull-in/drop-out; no sub-plunger-time-constant flipping | **CI** |
| **`EM-08`** | Twelve catalogue motors, 1.1 to 200 kW, found from their plates | ABB process performance motors catalogue (2016), IE2 and IE3 | Rated point, starting current and torque `0.1%` from 37 kW up, `3%` from 5.5 kW; efficiency at 75 % and 50 % load, not fitted, within 1.2 points | **CI** |
| **`EM-05`** | Interior PMSM (`L_d = 0.25 mH, L_q = 0.60 mH`) MTPA base torque, constant-power field weakening to `3× ω_base`, and regen trip on battery disconnect | Morimoto et al. (1994); Krause ch. 6 | `1%` vs exact MTPA/FW analytical envelope; zero NaN on DC-link OV trip | **CI** |

### 8.2 Edge cases

- **Unloaded series DC motor:** Friction + windage cap runaway speed below mechanical burst; above burst speed the
  armature throws windings and opens circuit.
- **Zero-frequency / stationary AC island:** When all generators on an island stop (`ω_m = 0`), EMF drops smoothly to
  zero and the `gmin + 10⁻¹⁰ diag` shunt (`docs/decisions.md` #8 #22) keeps the complex LU non-singular.
- **Pole slipping:** When a synchronised generator loses synchronism (`|δ_e| > 180°`), `δ_e` wraps continuously while
  pulsating torque reverses twice per slip cycle and triggers out-of-step / reverse-power protection instead of
  clamping artificially.
- **Towing a dead EV with PM traction motor:** Unpowered inverter conducts through freewheeling diodes once
  `V_bemf,peak > V_dc`, applying real braking drag and charging the DC link / tripping protection.
- **VFD at low speed on TEFC motor:** Reduced shaft-fan cooling raises winding temperature smoothly until thermal
  warning/trip.

---

## 9. References

- Chapman, S. J. (2012). *Electric Machinery Fundamentals*, 5th ed. McGraw-Hill. ISBN `978-0-07-352954-7`.
- Fitzgerald, A. E., Kingsley, C., & Umans, S. D. (2003). *Electric Machinery*, 6th ed. McGraw-Hill. ISBN `978-0-07-366009-7`.
- Franklin, G. F., Powell, J. D., & Workman, M. L. (1998). *Digital Control of Dynamic Systems*, 3rd ed. Addison-Wesley.
- Hughes, A., & Drury, B. (2019). *Electric Motors and Drives: Fundamentals, Types and Applications*, 5th ed. Newnes. ISBN `978-0-08-102615-1`.
- IEC 60034-1:2022 & IEC 60034-30-1:2014. *Rotating electrical machines — Rating, performance and efficiency classes*.
- IEC 60085:2007. *Electrical insulation — Thermal evaluation and designation*.
- IEC 60909-0:2016. *Short-circuit currents in three-phase a.c. systems — Calculation of currents*.
- IEC 61800-2 / IEC 60947-4-2. *Adjustable speed electrical power drive systems / AC semiconductor motor controllers and starters*.
- IEEE Std 421.5-2016. *IEEE Recommended Practice for Excitation System Models for Power System Stability Studies*.
- IEEE Std 1547-2018. *Standard for Interconnection and Interoperability of Distributed Energy Resources*.
- Krause, P. C., Wasynczuk, O., Sudhoff, S. D., & Pekarek, S. (2013). *Analysis of Electric Machinery and Drive Systems*, 3rd ed. Wiley-IEEE Press.
- Kundur, P. (1994). *Power System Stability and Control*. McGraw-Hill. ISBN `978-0-07-035958-1`.
- Mellor, P. H., Roberts, D., & Turner, D. R. (1991). Lumped parameter thermal model for electrical machines of TEFC design. *IEE Proc. B — Electric Power Applications* 138(5), 205–218.
- Morimoto, S., Sanada, M., & Takeda, Y. (1994). Wide-speed operation of interior permanent magnet synchronous motors with high-performance current regulator. *IEEE Trans. Ind. Appl.* 30(4), 920–926.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-machines.md` (§6.4, corrections 12–14). Prototype figures are estimates
against fine-step references of the same models; none is measured in the real core.
- §4.1: the "optional angular spring stiffness" deleted (`Drive` has none); synchronising torque explicit in `δ`,
  stable for realistic sets (`ω_n h` ≤ 0.45) (correction 12).
- §3.1: the third-order rotor-flux induction model for motors above about 5 kW (correction 13); EM-06 added.
- §2.2: the starter solenoid's plunger as a state with hysteresis (correction 14); EM-07 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the pre-validation report cited at `docs/research/` (N1); no other finding touches this file.
