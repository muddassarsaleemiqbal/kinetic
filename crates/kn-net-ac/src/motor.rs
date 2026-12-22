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
//! - **The rotor's flux** follows its circuit at once, or, for a motor above about 5 kW, is a state of its own
//!   ([`InductionMotor::with_rotor_flux`], `motor/flux.rs`; EM-06).
//!
//! - **A second cage** ([`MotorCircuit::outer`]): a rotor with a high-resistance cage near the air gap and a low-resistance one
//!   under it (or deep bars, whose current crowds to the top as the slip rises, and which the same two branches stand for) starts
//!   hard on the one and runs with little slip on the other. Its two branches lie in parallel, `Y_r = Σ s / (R + j s X)`, which is
//!   one branch whose resistance rises and whose reactance falls with the slip (Boldea & Nasar, *The Induction Machine
//!   Handbook*, ch. 9). `motor/plate.rs` fits both cages to a rating plate.
//!
//! Not modelled: saturation, the stator's own transient.

mod flux;
mod plate;

use kn_math::Complex;
use kn_units::{Amps, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Watts};

use super::phase;
use flux::Flux;
use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};
pub use plate::{FittedMotor, MotorPlate};

/// Copper's temperature coefficient of resistance at 20 °C, /K (IEC 60028), and a cast cage's aluminium's (IEC 60889).
const COPPER_ALPHA: f64 = 0.003_93;
const CAGE_ALPHA: f64 = 0.004_03;
/// The lowest electrical frequency the slip is taken against, rad/s (`machines-electric.md` §4.2's dead island).
pub(crate) const OMEGA_FLOOR: f64 = 1e-3;

/// A copper winding's resistance at `temperature`, a multiple of its resistance at 20 °C.
pub(crate) fn copper_factor(temperature: Kelvin) -> f64 {
    kn_math::det::max(1.0 + COPPER_ALPHA * (temperature.to_celsius() - 20.0), 0.1)
}

/// A cast cage's.
pub(crate) fn cage_factor(temperature: Kelvin) -> f64 {
    kn_math::det::max(1.0 + CAGE_ALPHA * (temperature.to_celsius() - 20.0), 0.1)
}

/// A rotor's cage referred to the stator.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cage {
    /// Its resistance at 20 °C.
    pub r: Ohms,
    /// Its leakage reactance at the rated frequency.
    pub x: Ohms,
}

/// A motor's per-winding equivalent circuit at its rated frequency.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MotorCircuit {
    /// Stator resistance `R₁` at 20 °C.
    pub r1: Ohms,
    /// Stator leakage reactance `X₁`.
    pub x1: Ohms,
    /// Rotor resistance referred to the stator, `R₂'`: the inner cage's, if it has two.
    pub r2: Ohms,
    /// Rotor leakage reactance referred to the stator, `X₂'`.
    pub x2: Ohms,
    /// The cage near the air gap that it starts on, if it has two or deep bars.
    #[serde(default)]
    pub outer: Option<Cage>,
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
            outer: self.outer.map(|c| Cage { r: k(c.r), x: k(c.x) }),
            xm: k(self.xm),
            rc: self.rc.map(k),
            ..self
        }
    }

    /// The rotor's resistance and reactance as one branch, Ω, its cages `hot` times their resistance at 20 °C and `slip` its
    /// currents' frequency over the rated one.
    pub(super) fn rotor(&self, slip: f64, hot: f64) -> (f64, f64) {
        let (ri, xi) = (self.r2.value() * hot, self.x2.value());
        let Some(outer) = self.outer else {
            return (ri, xi);
        };
        let (ro, xo) = (outer.r.value() * hot, outer.x.value());
        // (Rᵢ + j s Xᵢ)(Rₒ + j s Xₒ) / (Rᵢ + Rₒ + j s (Xᵢ + Xₒ)), its imaginary part over s so that it stands at s = 0.
        let (r, x, square) = (ri + ro, xi + xo, slip * slip);
        let (real, cross) = (ri * ro - square * xi * xo, ri * xo + ro * xi);
        let below = r * r + square * x * x;
        ((real * r + square * cross * x) / below, (cross * r - real * x) / below)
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
    /// The cage's, from its own.
    hot_cage: f64,
    rate: f64,
    angle: f64,
    currents: [Complex; 3],
    torque: f64,
    input: Complex,
    slip: f64,
    copper: f64,
    rotor_copper: f64,
    core: f64,
    /// Its rotor's flux, if it is a state.
    flux: Option<Flux>,
}

impl InductionMotor {
    /// A motor with `circuit` per winding, its windings between `terminals[k]` and `terminals[k + 3]`.
    #[must_use]
    pub fn new(terminals: [Node; 6], circuit: MotorCircuit) -> Self {
        Self {
            terminals,
            circuit,
            hot: 1.0,
            hot_cage: 1.0,
            rate: 0.0,
            angle: 0.0,
            currents: [Complex::ZERO; 3],
            torque: 0.0,
            input: Complex::ZERO,
            slip: 1.0,
            copper: 0.0,
            rotor_copper: 0.0,
            core: 0.0,
            flux: None,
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

    /// Its windings' starts: U1, V1 and W1.
    #[must_use]
    pub const fn starts(&self) -> [Node; 3] {
        let [u, v, w, ..] = self.terminals;
        [u, v, w]
    }

    /// Sets the stator winding's temperature, which sets its resistance.
    pub fn set_winding_temperature(&mut self, temperature: Kelvin) {
        self.hot = copper_factor(temperature);
    }

    /// Sets the cage's temperature, which sets its resistance: a hot motor slips more for the same torque.
    pub fn set_cage_temperature(&mut self, temperature: Kelvin) {
        self.hot_cage = cage_factor(temperature);
    }

    fn pole_pairs(&self) -> f64 {
        f64::from(self.circuit.poles) / 2.0
    }

    /// The forward field's slip at the network's frequency and the shaft's rate now.
    fn slip_at(&self, omega: f64) -> f64 {
        let w = kn_math::det::max(omega.abs(), OMEGA_FLOOR);
        (w - self.pole_pairs() * self.rate) / w
    }

    /// The electrical frequency `omega` over the rated one.
    fn per_unit(&self, omega: f64) -> f64 {
        kn_math::det::max(omega.abs(), OMEGA_FLOOR) / kn_math::det::max(self.circuit.rated.value(), OMEGA_FLOOR)
    }

    /// One sequence's circuit at slip `s` and electrical frequency `omega`.
    fn sequence(&self, s: f64, omega: f64) -> Sequence {
        let c = &self.circuit;
        let k = self.per_unit(omega);
        let stator = Complex::new(c.r1.value() * self.hot, k * c.x1.value());
        let (r2, x2) = c.rotor(s * k, self.hot_cage);
        let rotor = Complex::real(s) / Complex::new(r2, s * k * x2);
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
        let k = self.per_unit(omega);
        Complex::ONE / Complex::new(c.r1.value() * self.hot, k * c.x1.value())
    }

    /// The three sequences at the network's frequency: zero, forward, backward.
    fn sequences(&self, omega: f64) -> (Complex, Sequence, Sequence) {
        let s = self.slip_at(omega);
        (self.zero(omega), self.sequence(s, omega), self.sequence(2.0 - s, omega))
    }

    /// The windings' line: the admittance circulant's three entries, `Y_abc[j][k] = c[(j − k) mod 3]`, and the
    /// currents its rotor's flux drives by itself, from each winding's start to its end.
    fn line(&self, ctx: &Ctx) -> ([Complex; 3], [Complex; 3]) {
        let omega = ctx.omega.value();
        let circulant = |y0: Complex, f: Complex, b: Complex| {
            core::array::from_fn(|d| (y0 + f * phase(d) + b * phase(d).conj()).scale(1.0 / 3.0))
        };
        let Some(flux) = self.flux else {
            let (y0, f, b) = self.sequences(omega);
            return (circulant(y0, f.y, b.y), [Complex::ZERO; 3]);
        };
        let [f, b] = self.laws(ctx);
        let [from_f, from_b] = flux.parts();
        let y = |law: &flux::Law| law.carry(Complex::ZERO, Complex::ONE).stator;
        let (jf, jb) = (f.carry(from_f, Complex::ZERO).stator, b.carry(from_b, Complex::ZERO).stator);
        let driven = core::array::from_fn(|k| jf * phase(k) + jb * phase(k).conj());
        (circulant(self.zero(omega), y(&f), y(&b)), driven)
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

    /// The air-gap torque at winding voltages `u` (over the step, its mean).
    fn torque_at(&self, ctx: &Ctx, u: &[Complex; 3]) -> f64 {
        let (uf, ub) = Self::components(u);
        if let Some(flux) = self.flux {
            let ([f, b], [from_f, from_b]) = (self.laws(ctx), flux.parts());
            return 3.0 * self.pole_pairs() * (f.torque(from_f, uf) - b.torque(from_b, ub));
        }
        let omega = ctx.omega.value();
        let (_, f, b) = self.sequences(omega);
        let gap = |seq: &Sequence, u: Complex| (u * seq.gap).norm_sqr() * seq.rotor.re;
        3.0 * self.pole_pairs() / kn_math::det::max(omega.abs(), OMEGA_FLOOR) * (gap(&f, uf) - gap(&b, ub))
    }

    /// Commits the rotor's flux at winding voltages `u`, or finds its circuit's: the rotor copper's and the core's
    /// loss.
    fn turn_flux(&mut self, ctx: &Ctx, u: &[Complex; 3]) -> (f64, f64) {
        let (uf, ub) = Self::components(u);
        let (rotor, gap) = if let Some(flux) = self.flux {
            let ([f, b], [from_f, from_b]) = (self.laws(ctx), flux.parts());
            let (f, b) = (f.carry(from_f, uf), b.carry(from_b, ub));
            self.flux = Some(Flux::of([f.flux, b.flux]));
            ([f.rotor, b.rotor], [f.gap, b.gap])
        } else {
            let (_, f, b) = self.sequences(ctx.omega.value());
            let (ef, eb) = (uf * f.gap, ub * b.gap);
            ([ef * f.rotor, eb * b.rotor], [ef, eb])
        };
        let omega = ctx.omega.value();
        let (s, k) = (self.slip_at(omega), self.per_unit(omega));
        let [cage, back] = [s, 2.0 - s].map(|s| self.circuit.rotor(s * k, self.hot_cage).0);
        let ([rf, rb], [gf, gb]) = (rotor, gap);
        let core = self.circuit.rc.map_or(0.0, |r| 1.0 / r.value());
        (3.0 * (rf.norm_sqr() * cage + rb.norm_sqr() * back), 3.0 * (gf.norm_sqr() + gb.norm_sqr()) * core)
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

    fn currents_at(&self, ctx: &Ctx, u: &[Complex; 3]) -> [Complex; 3] {
        let (c, driven) = self.line(ctx);
        core::array::from_fn(|j| (0..3).fold(at(&driven, j), |s, k| s + at(&c, (j + 3 - k) % 3) * at(u.as_slice(), k)))
    }
}

impl Element<Complex> for InductionMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let (c, driven) = self.line(ctx);
        let u = Self::windings(v);
        for j in 0..3 {
            let mut i = at(&driven, j);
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

    // Its commit is a function of its potentials, its rate and the step alone, unless its flux is a state.
    fn steady(&self) -> bool {
        self.flux.is_none()
    }

    // Exact latency: its stamp reads its rate, and its flux if that is a state; its circuit is fixed between
    // temperature changes.
    fn stamp_key(&self) -> Option<u64> {
        self.flux
            .is_none()
            .then(|| self.rate.to_bits() ^ self.hot.to_bits().rotate_left(17) ^ self.hot_cage.to_bits().rotate_left(41))
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let u = Self::windings(v);
        self.currents = self.currents_at(ctx, &u);
        self.torque = self.torque_at(ctx, &u);
        self.slip = self.slip_at(ctx.omega.value());
        self.input = u.iter().zip(&self.currents).fold(Complex::ZERO, |s, (&u, &i)| s + u * i.conj());
        let r1 = self.circuit.r1.value() * self.hot;
        self.copper = self.currents.iter().map(|i| i.norm_sqr() * r1).sum();
        (self.rotor_copper, self.core) = self.turn_flux(ctx, &u);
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
        self.torque_at(ctx, &Self::windings(v))
    }
}
