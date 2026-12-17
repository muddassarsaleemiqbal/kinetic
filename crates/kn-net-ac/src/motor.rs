//! A three-phase squirrel-cage induction motor: Steinmetz's per-phase equivalent circuit in each sequence, its three
//! windings as independent branches so the same motor runs in star, in delta, or switched between them.
//!
//! - **Circuit** (Fitzgerald, Kingsley & Umans, *Electric Machinery*, 6th ed., §6.3–6.4; Chapman, *Electric
//!   Machinery Fundamentals*, 5th ed., §7.4): per winding `Z = R₁ + j X₁ + (j X_m ∥ R_c ∥ Z_r(s))` with the rotor
//!   branch `Z_r(s) = R₂'/s + j X₂'`, taken as its admittance `Y_r = s / (R₂' + j s X₂')`, which is smooth through
//!   synchronous speed (`s = 0`, the motor draws its magnetising current alone) and needs no clamp. Reactances scale
//!   with the network's frequency (`X = ω L`), so the same motor runs on a VFD's network at 25 Hz.
//! - **Sequences** (Fortescue, "Method of symmetrical co-ordinates applied to the solution of polyphase networks",
//!   *Trans. AIEE* 37, 1918; Chapman §7.8, single-phasing): the forward field sees slip `s₊ = (ω_e − p ω_m) / ω_e`,
//!   the backward field `s₋ = 2 − s₊`, so the windings' admittance is the circulant
//!   `Y_abc = A diag(Y₀, Y₊, Y₋) A⁻¹`. The zero sequence sees the stator's own `R₁ + j X₁` (Krause, Wasynczuk, Sudhoff
//!   & Pekarek, *Analysis of Electric Machinery and Drive Systems*, 3rd ed., §6.10: no air-gap field), which carries
//!   current only round a delta. A balanced supply gives AC-04's single-phase circuit exactly; an open phase gives
//!   equal forward and backward fields at standstill and no starting torque.
//! - **Torque:** the air-gap power of each field over the synchronous speed,
//!   `τ = (3 p / ω_e) (|E₊|² Re Y_r(s₊) − |E₋|² Re Y_r(s₋))`, `E` the air-gap voltage: positive motoring, negative
//!   above synchronous speed (generating) and past standstill backwards (plugging).
//! - **The shaft:** a mechanical port. At a fixed slip the motor is linear in its terminal voltages, so it stamps
//!   exactly and the network's own port linearisation gives its damping `−∂τ/∂ω` with the supply's answer in it.
//!
//! Not modelled: deep-bar or double-cage rotors (`R₂'` and `X₂'` fixed), saturation, and the rotor flux's transient
//! (the third-order model `machines-electric.md` §3.1 asks for above about 5 kW, EM-06; plan 1.19's).

use kn_math::Complex;
use kn_units::{Amps, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Watts};

use super::phase;
use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// Copper's temperature coefficient of resistance at 20 °C, /K (IEC 60028).
const COPPER_ALPHA: f64 = 0.003_93;
/// The lowest electrical frequency the slip is taken against, rad/s (`machines-electric.md` §4.2's dead island).
const OMEGA_FLOOR: f64 = 1e-3;

/// A motor's per-winding equivalent circuit at its rated frequency.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MotorCircuit {
    /// Stator resistance `R₁` at 20 °C.
    pub r1: Ohms,
    /// Stator leakage reactance `X₁`.
    pub x1: Ohms,
    /// Rotor resistance referred to the stator, `R₂'`.
    pub r2: Ohms,
    /// Rotor leakage reactance referred to the stator, `X₂'`.
    pub x2: Ohms,
    /// Magnetising reactance `X_m`.
    pub xm: Ohms,
    /// Core-loss resistance `R_c`; `None` neglects core loss.
    pub rc: Option<Ohms>,
    /// Poles (twice the pole pairs).
    pub poles: u8,
    /// The electrical frequency the reactances are given at.
    pub rated: RadiansPerSecond,
}

impl MotorCircuit {
    /// The same motor's windings for delta, from its star-equivalent circuit: each impedance three times.
    #[must_use]
    pub fn delta_from_star(self) -> Self {
        let k = |o: Ohms| Ohms::new(3.0 * o.value());
        Self {
            r1: k(self.r1),
            x1: k(self.x1),
            r2: k(self.r2),
            x2: k(self.x2),
            xm: k(self.xm),
            rc: self.rc.map(k),
            ..self
        }
    }
}

/// What one sequence's circuit carries.
#[derive(Clone, Copy, Debug, Default)]
struct Sequence {
    /// The winding admittance.
    y: Complex,
    /// The air-gap voltage per volt at the winding.
    gap: Complex,
    /// The rotor branch's admittance.
    rotor: Complex,
}

/// An induction motor. Terminals: U1, V1, W1 (the windings' starts), then U2, V2, W2 (their ends). In star the ends
/// share one node; in delta U2 joins V1, V2 joins W1 and W2 joins U1.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct InductionMotor {
    terminals: [Node; 6],
    circuit: MotorCircuit,
    /// The stator's resistance factor from its winding temperature (IEC 60028).
    hot: f64,
    rate: f64,
    angle: f64,
    currents: [Complex; 3],
    torque: f64,
    input: Complex,
    slip: f64,
    copper: f64,
    rotor_copper: f64,
    core: f64,
}

impl InductionMotor {
    /// A motor with `circuit` per winding, its windings between `terminals[k]` and `terminals[k + 3]`.
    #[must_use]
    pub fn new(terminals: [Node; 6], circuit: MotorCircuit) -> Self {
        Self {
            terminals,
            circuit,
            hot: 1.0,
            rate: 0.0,
            angle: 0.0,
            currents: [Complex::ZERO; 3],
            torque: 0.0,
            input: Complex::ZERO,
            slip: 1.0,
            copper: 0.0,
            rotor_copper: 0.0,
            core: 0.0,
        }
    }

    /// A star-connected motor: terminals a, b, c and its star point.
    #[must_use]
    pub fn star(terminals: [Node; 4], circuit: MotorCircuit) -> Self {
        let [a, b, c, n] = terminals;
        Self::new([a, b, c, n, n, n], circuit)
    }

    /// Its circuit.
    #[must_use]
    pub fn circuit(&self) -> MotorCircuit {
        self.circuit
    }

    /// Sets the stator winding's temperature, which sets its resistance.
    pub fn set_winding_temperature(&mut self, temperature: Kelvin) {
        self.hot = kn_math::det::max(1.0 + COPPER_ALPHA * (temperature.to_celsius() - 20.0), 0.1);
    }

    fn pole_pairs(&self) -> f64 {
        f64::from(self.circuit.poles) / 2.0
    }

    /// The forward field's slip at the network's frequency and the shaft's rate now.
    fn slip_at(&self, omega: f64) -> f64 {
        let w = kn_math::det::max(omega.abs(), OMEGA_FLOOR);
        (w - self.pole_pairs() * self.rate) / w
    }

    /// One sequence's circuit at slip `s` and electrical frequency `omega`.
    fn sequence(&self, s: f64, omega: f64) -> Sequence {
        let c = &self.circuit;
        let k = kn_math::det::max(omega.abs(), OMEGA_FLOOR) / kn_math::det::max(c.rated.value(), OMEGA_FLOOR);
        let stator = Complex::new(c.r1.value() * self.hot, k * c.x1.value());
        let rotor = Complex::real(s) / Complex::new(c.r2.value(), s * k * c.x2.value());
        let core = c.rc.map_or(0.0, |r| 1.0 / r.value());
        let shunt = Complex::new(core, -1.0 / (k * c.xm.value())) + rotor;
        // Z = Z₁ + 1/Y_shunt; the air gap carries 1/Y_shunt of Z's voltage.
        let gap_z = Complex::ONE / shunt;
        let z = stator + gap_z;
        Sequence { y: Complex::ONE / z, gap: gap_z / z, rotor }
    }

    /// The zero sequence's admittance: the stator's own impedance.
    fn zero(&self, omega: f64) -> Complex {
        let c = &self.circuit;
        let k = kn_math::det::max(omega.abs(), OMEGA_FLOOR) / kn_math::det::max(c.rated.value(), OMEGA_FLOOR);
        Complex::ONE / Complex::new(c.r1.value() * self.hot, k * c.x1.value())
    }

    /// The three sequences at the network's frequency: zero, forward, backward.
    fn sequences(&self, omega: f64) -> (Complex, Sequence, Sequence) {
        let s = self.slip_at(omega);
        (self.zero(omega), self.sequence(s, omega), self.sequence(2.0 - s, omega))
    }

    /// The circulant's three entries: `Y_abc[j][k] = c[(j − k) mod 3]`.
    fn circulant(&self, omega: f64) -> [Complex; 3] {
        let (y0, f, b) = self.sequences(omega);
        core::array::from_fn(|d| (y0 + f.y * phase(d) + b.y * phase(d).conj()).scale(1.0 / 3.0))
    }

    /// The winding voltages `U_k = v_k − v_{k+3}`.
    fn windings(v: &[Complex]) -> [Complex; 3] {
        core::array::from_fn(|k| at(v, k) - at(v, k + 3))
    }

    /// The forward and backward components of the winding voltages.
    fn components(u: &[Complex; 3]) -> (Complex, Complex) {
        let [a, b, c] = *u;
        let f = (a + b * phase(1).conj() + c * phase(2).conj()).scale(1.0 / 3.0);
        let r = (a + b * phase(1) + c * phase(2)).scale(1.0 / 3.0);
        (f, r)
    }

    /// The air-gap torque at winding voltages `u`.
    fn torque_at(&self, omega: f64, u: &[Complex; 3]) -> f64 {
        let (_, f, b) = self.sequences(omega);
        let (uf, ub) = Self::components(u);
        let gap = |seq: &Sequence, u: Complex| (u * seq.gap).norm_sqr() * seq.rotor.re;
        3.0 * self.pole_pairs() / kn_math::det::max(omega.abs(), OMEGA_FLOOR) * (gap(&f, uf) - gap(&b, ub))
    }

    /// Each winding's current (RMS), from its start to its end.
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each winding's current phasor.
    #[must_use]
    pub fn current_phasors(&self) -> [Complex; 3] {
        self.currents
    }

    /// The air-gap torque on its shaft at the last commit, positive motoring.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The forward field's slip at the last commit.
    #[must_use]
    pub fn slip(&self) -> f64 {
        self.slip
    }

    /// The complex power its windings draw, `Σ U I*`.
    #[must_use]
    pub fn input(&self) -> Complex {
        self.input
    }

    /// Stator copper, rotor copper and core loss at the last commit: what heats it.
    #[must_use]
    pub fn losses(&self) -> [Watts; 3] {
        [Watts::new(self.copper), Watts::new(self.rotor_copper), Watts::new(self.core)]
    }

    /// Its shaft's rate.
    #[must_use]
    pub fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    fn currents_at(&self, omega: f64, u: &[Complex; 3]) -> [Complex; 3] {
        let c = self.circulant(omega);
        core::array::from_fn(|j| (0..3).fold(Complex::ZERO, |s, k| s + at(&c, (j + 3 - k) % 3) * at(u.as_slice(), k)))
    }
}

impl Element<Complex> for InductionMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let omega = ctx.omega.value();
        let c = self.circulant(omega);
        let u = Self::windings(v);
        for j in 0..3 {
            let mut i = Complex::ZERO;
            for k in 0..3 {
                let y = at(&c, (j + 3 - k) % 3);
                i += y * at(u.as_slice(), k);
                // ∂i_j/∂v: +y at k's start, −y at its end; the flow at j's end is −i_j.
                add(jac, j * 6 + k, y);
                add(jac, j * 6 + k + 3, -y);
                add(jac, (j + 3) * 6 + k, -y);
                add(jac, (j + 3) * 6 + k + 3, y);
            }
            add(flows, j, i);
            add(flows, j + 3, -i);
        }
    }

    // Its commit is a function of its potentials, its rate and the step alone.
    fn steady(&self) -> bool {
        true
    }

    // Exact latency: its stamp reads its rate; its circuit is fixed between temperature changes.
    fn stamp_key(&self) -> Option<u64> {
        Some(self.rate.to_bits() ^ self.hot.to_bits().rotate_left(17))
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let omega = ctx.omega.value();
        let u = Self::windings(v);
        self.currents = self.currents_at(omega, &u);
        self.torque = self.torque_at(omega, &u);
        self.slip = self.slip_at(omega);
        self.input = u.iter().zip(&self.currents).fold(Complex::ZERO, |s, (&u, &i)| s + u * i.conj());
        let (_, f, b) = self.sequences(omega);
        let (uf, ub) = Self::components(&u);
        let r1 = self.circuit.r1.value() * self.hot;
        self.copper = self.currents.iter().map(|i| i.norm_sqr() * r1).sum();
        let rotor = |seq: &Sequence, u: Complex| {
            let e = u * seq.gap;
            3.0 * (e * seq.rotor).norm_sqr() * self.circuit.r2.value()
        };
        self.rotor_copper = rotor(&f, uf) + rotor(&b, ub);
        let rc = self.circuit.rc.map_or(0.0, |r| 1.0 / r.value());
        self.core = 3.0 * rc * ((uf * f.gap).norm_sqr() + (ub * b.gap).norm_sqr());
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.angle = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, ctx: &Ctx, v: &[Complex]) -> f64 {
        self.torque_at(ctx.omega.value(), &Self::windings(v))
    }
}
