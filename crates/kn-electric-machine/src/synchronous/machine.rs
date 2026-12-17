//! The synchronous machine: its rotor angle and its flux states, behind its sub-transient impedance.
//!
//! - **Flux states** (Kundur, *Power System Stability and Control*, 1994, §5.1 and §4.4; `machines-electric.md` §4.1),
//!   per unit at rated speed, with the field voltage `E_fd` from its exciter:
//!   ```text
//!   T′d0 dE′q/dt = E_fd − E′q − (X_d − X′_d) I_d
//!   T″d0 dE″q/dt = E′q − E″q − (X′_d − X″_d) I_d
//!   T″q0 dE″d/dt = −E″d + (X_q − X″_q) I_q
//!   ```
//!   With every rate zero they reduce to `E_f = V + I (R_a + j X_d)` (round rotor) or Blondel's two-reaction form, so the
//!   steady state is the classical one (AC-08); at a fault's instant the sub-transient EMFs are continuous, so the
//!   first current is `E″ / Z″` (IEC 60909-0, AC-10, EM-03); and they decay to the field's sustained current.
//!   The sub-transient reactance is taken equal on both axes (`X″_q = X″_d`), so the machine is one EMF behind one
//!   impedance in each phase (Kundur §5.1's usual simplification), which a network stamps as a source.
//! - **Stepping:** the states advance by their exact solution for a current held over the step (`E′q` and `E″q` are a
//!   cascade of two lags, solved in closed form). The current held is the step's end's, found from the network's
//!   solved current and its sensitivity to the machine's own EMF: the sub-transient q-axis mode is as fast as the step
//!   (`T″q = T″q0 X″/X_q`, about 4 ms), and holding the step's start's current over-shoots it, past stability for a
//!   round rotor with a high `X_q/X″`.
//! - **Rotor angle:** `δ = p θ_m − θ_ref`, the q-axis's electrical position against the island's reference frame
//!   (`sharing::reference`), so two machines on one bus exchange synchronising power through the network alone. The synchronising
//!   torque is explicit in `δ`; it is stable for real sets at 240 Hz (pre-validation 2026-12-12: `ω_n h` ≤ 0.45).
//! - **Speed:** EMFs scale with the electrical speed over rated (`ν`); the network's reactances with its frequency.
//! - **Torque:** the air-gap power over the shaft's speed, `τ = −Σ Re(E″_k I_k*) / ω_m`, taken from the EMFs per unit
//!   of speed so it is finite at standstill; plus the amortisseur's damping `−D (ω_e − ω_ref)` (per unit), which the
//!   multibody solver takes implicitly.
//!
//! The currents are taken by their forward-sequence part: the negative sequence's double-frequency torque and the
//! sub-cycle DC offset are not modelled (`validation.md` §5's stated limits). Saturation is not modelled.

use kn_math::Complex;
use kn_units::{
    Henries, NewtonMeterSecondsPerRadian, NewtonMeters, Ohms, Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts,
};

/// The phasor of phase `k` (0, 1, 2) of a balanced set: B lags A by 120°.
#[must_use]
pub fn phase(k: usize) -> Complex {
    let angle = match k {
        0 => 0.0,
        1 => -2.0 * core::f64::consts::FRAC_PI_3,
        _ => 2.0 * core::f64::consts::FRAC_PI_3,
    };
    Complex::polar(1.0, angle)
}

/// The forward-sequence part of three phase phasors.
#[must_use]
pub fn forward(x: &[Complex; 3]) -> Complex {
    let [a, b, c] = *x;
    (a + b * phase(1).conj() + c * phase(2).conj()).scale(1.0 / 3.0)
}

/// A synchronous machine's ratings and per-unit parameters on its own base.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SyncParams {
    /// Rated apparent power.
    pub rating: VoltAmperes,
    /// Rated line-to-line voltage.
    pub line: Volts,
    /// Poles.
    pub poles: u8,
    /// Rated electrical angular frequency.
    pub rated: RadiansPerSecond,
    /// Synchronous reactances `X_d`, `X_q`.
    pub xd: f64,
    /// See `xd`.
    pub xq: f64,
    /// Transient reactance `X′_d`.
    pub xd1: f64,
    /// Sub-transient reactance `X″_d` (`= X″_q`).
    pub xd2: f64,
    /// Stator resistance `R_a`.
    pub ra: f64,
    /// Open-circuit time constants `T′d0`, `T″d0`, `T″q0`.
    pub td0: Seconds,
    /// See `td0`.
    pub td0_2: Seconds,
    /// See `td0`.
    pub tq0_2: Seconds,
    /// The amortisseur's damping, per unit torque per unit speed.
    pub damping: f64,
}

impl SyncParams {
    /// The base phase voltage (RMS, line to neutral).
    #[must_use]
    pub fn phase_voltage(&self) -> f64 {
        self.line.value() / kn_math::det::sqrt(3.0)
    }

    /// The base impedance, `V_LL² / S`.
    #[must_use]
    pub fn base_impedance(&self) -> f64 {
        self.line.value() * self.line.value() / self.rating.value()
    }

    /// The base current (RMS), `S / (3 V_ph)`.
    #[must_use]
    pub fn base_current(&self) -> f64 {
        self.rating.value() / (3.0 * self.phase_voltage())
    }

    fn pole_pairs(&self) -> f64 {
        f64::from(self.poles) / 2.0
    }

    /// The base torque, `S p / ω_rated`.
    #[must_use]
    pub fn base_torque(&self) -> f64 {
        self.rating.value() * self.pole_pairs() / self.rated.value()
    }

    /// The rated shaft speed.
    #[must_use]
    pub fn rated_speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rated.value() / self.pole_pairs())
    }
}

/// A synchronous machine's state.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SyncMachine {
    params: SyncParams,
    /// `E′q`, `E″q`, `E″d`, per unit at rated speed.
    eq1: f64,
    eq2: f64,
    ed2: f64,
    rate: f64,
    angle: f64,
    delta: f64,
    reference: f64,
    /// The forward-sequence current in the rotor's frame (`I_d + j I_q`), per unit, at the last commit.
    current: Complex,
    torque: f64,
}

/// The drive a machine puts on its shaft over a step: `τ = torque − damping · ω`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftDrive {
    /// The torque at zero rate.
    pub torque: NewtonMeters,
    /// The fall in torque per unit of rate.
    pub damping: NewtonMeterSecondsPerRadian,
}

impl SyncMachine {
    /// A machine with its flux states at the open-circuit values for field voltage `efd` (per unit).
    #[must_use]
    pub fn new(params: SyncParams, efd: f64) -> Self {
        Self {
            params,
            eq1: efd,
            eq2: efd,
            ed2: 0.0,
            rate: 0.0,
            angle: 0.0,
            delta: 0.0,
            reference: 0.0,
            current: Complex::ZERO,
            torque: 0.0,
        }
    }

    /// Its parameters.
    #[must_use]
    pub fn params(&self) -> &SyncParams {
        &self.params
    }

    /// Sets the shaft's angle and rate and the island's reference angle and frequency, which give `δ`.
    pub fn set_motion(
        &mut self,
        angle: Radians,
        rate: RadiansPerSecond,
        reference: Radians,
        frequency: RadiansPerSecond,
    ) {
        self.angle = angle.value();
        self.rate = rate.value();
        self.delta = self.params.pole_pairs() * self.angle - reference.value();
        self.reference = frequency.value();
    }

    /// The rotor angle `δ` (unwrapped: whole slipped poles count).
    #[must_use]
    pub fn delta(&self) -> Radians {
        Radians::new(self.delta)
    }

    /// The electrical speed over rated.
    fn nu(&self) -> f64 {
        self.params.pole_pairs() * self.rate / self.params.rated.value()
    }

    /// The rotor frame: multiplying a rotor-frame phasor (`d + j q`) by it gives phase A's phasor.
    fn frame(&self) -> Complex {
        Complex::polar(1.0, self.delta - core::f64::consts::FRAC_PI_2)
    }

    /// Its sub-transient EMF in phase A per unit of speed, in volts.
    fn emf_per_speed(&self) -> Complex {
        Complex::new(self.ed2, self.eq2) * self.frame().scale(self.params.phase_voltage())
    }

    /// Each phase's EMF behind its sub-transient impedance now (RMS, volts): the source the network stamps.
    #[must_use]
    pub fn emf(&self) -> [Complex; 3] {
        let a = self.emf_per_speed().scale(self.nu());
        core::array::from_fn(|k| a * phase(k))
    }

    /// Its stator resistance and the inductance whose reactance at rated frequency is `X″_d`: the source's impedance.
    #[must_use]
    pub fn impedance(&self) -> (Ohms, Henries) {
        let z = self.params.base_impedance();
        (Ohms::new(self.params.ra * z), Henries::new(self.params.xd2 * z / self.params.rated.value()))
    }

    /// `E′q`, `E″q` and `E″d`, per unit at rated speed.
    #[must_use]
    pub fn flux(&self) -> (f64, f64, f64) {
        (self.eq1, self.eq2, self.ed2)
    }

    /// The forward-sequence current at the last commit in the rotor's frame, per unit: `(I_d, I_q)`.
    #[must_use]
    pub fn current_dq(&self) -> (f64, f64) {
        (self.current.re, self.current.im)
    }

    /// The air-gap torque on its shaft at the last commit (negative: it brakes its prime mover).
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Its drive on the shaft over the next step: the air-gap torque at the last commit, with the amortisseur's damping
    /// toward the island's frequency taken implicitly.
    #[must_use]
    pub fn drive(&self) -> ShaftDrive {
        let p = self.params.pole_pairs();
        let w = self.params.rated.value();
        // −D (p ω_m − ω_ref) / ω_rated per unit, of base torque S p / ω_rated.
        let c = self.params.damping * self.params.base_torque() * p / w;
        let at_zero = self.torque + c * self.reference / p;
        ShaftDrive { torque: NewtonMeters::new(at_zero), damping: NewtonMeterSecondsPerRadian::new(c) }
    }

    /// Advances its flux states over `dt` from the phase currents out of its terminals that the network solved with
    /// its EMFs (RMS phasors, amperes), its field held at `efd` (per unit). `sensitivity` is the change in its phase
    /// current per volt of change in its EMF with the rest of the network held (siemens; what the network's port
    /// linearisation gives, `1/Z″` on a stiff bus, nothing on an open one): the current the states are advanced with is
    /// the step's end's, implicitly, so the fast sub-transient modes stay stable at any step.
    pub fn commit(&mut self, currents: &[Complex; 3], efd: f64, dt: Seconds, sensitivity: Complex) {
        let p = self.params;
        let i0 = forward(currents).scale(1.0 / p.base_current()) * self.frame().conj();
        self.current = i0;
        let e1 = self.emf_per_speed();
        let air_gap = currents.iter().enumerate().fold(0.0, |s, (k, &ik)| s + (e1 * phase(k) * ik.conj()).re);
        // P / ω_m with the EMF per unit of speed: E = ν E₁, ω_m = ν ω_rated / p.
        self.torque = -air_gap * p.pole_pairs() / p.rated.value();
        let h = dt.value();
        let advance = |id: f64, iq: f64| {
            let u1 = efd - (p.xd - p.xd1) * id;
            let u2 = -(p.xd1 - p.xd2) * id;
            let (eq1, eq2) = cascade(self.eq1, self.eq2, u1, u2, p.td0.value(), p.td0_2.value(), h);
            (eq1, eq2, lag(self.ed2, (p.xq - p.xd2) * iq, p.tq0_2.value(), h))
        };
        // The states at the step's end are affine in the held current: `c + g I`.
        let c = advance(0.0, 0.0);
        let one = advance(1.0, 1.0);
        let g = (one.0 - c.0, one.1 - c.1, one.2 - c.2);
        // The current at the end: `I = I₀ + k ν (E″_end − E″_now)` in the rotor's frame, with `E″_end = c + g I`.
        let k = sensitivity.scale(p.base_impedance() * self.nu());
        let (dd, dq) = (c.2 - self.ed2, c.1 - self.eq2);
        let a = [[1.0 + k.im * g.1, -k.re * g.2], [-k.re * g.1, 1.0 - k.im * g.2]];
        let r = [i0.re + k.re * dd - k.im * dq, i0.im + k.im * dd + k.re * dq];
        let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
        let (id, iq) = if det.abs() > 1e-12 && det.is_finite() {
            ((r[0] * a[1][1] - a[0][1] * r[1]) / det, (a[0][0] * r[1] - a[1][0] * r[0]) / det)
        } else {
            (i0.re, i0.im)
        };
        self.eq1 = c.0 + g.0 * id;
        self.eq2 = c.1 + g.1 * id;
        self.ed2 = c.2 + g.2 * iq;
    }
}

/// One first-order lag `T dx/dt = u − x` over `h` with `u` held.
fn lag(x: f64, u: f64, t: f64, h: f64) -> f64 {
    if t <= 0.0 {
        return u;
    }
    u + (x - u) * kn_math::det::exp(-h / t)
}

/// Two lags in cascade over `h` with `u1`, `u2` held, exactly: `T₁ x₁' = u₁ − x₁`, `T₂ x₂' = x₁ + u₂ − x₂`.
fn cascade(x1: f64, x2: f64, u1: f64, u2: f64, t1: f64, t2: f64, h: f64) -> (f64, f64) {
    if t1 <= 0.0 || t2 <= 0.0 {
        let y1 = lag(x1, u1, t1, h);
        return (y1, lag(x2, y1 + u2, t2, h));
    }
    let a = x1 - u1;
    let (e1, e2) = (kn_math::det::exp(-h / t1), kn_math::det::exp(-h / t2));
    let y1 = u1 + a * e1;
    let steady = u1 + u2;
    let y2 = if (t1 - t2).abs() > 1e-9 * t1 {
        let c = a * t1 / (t1 - t2);
        steady + c * e1 + (x2 - steady - c) * e2
    } else {
        // Equal time constants: x₂ = steady + (x₂₀ − steady) e + a (h/T) e.
        steady + (x2 - steady) * e2 + a * (h / t2) * e2
    };
    (y1, y2)
}

#[cfg(test)]
mod tests {
    use super::cascade;

    /// The cascade's closed form against its own equations stepped finely by RK4.
    #[test]
    fn the_cascade_matches_its_equations() {
        let (t1, t2, u1, u2) = (1.3, 0.04, 1.7, -0.4);
        let (mut a, mut b) = (0.6, 0.9);
        let n = 100_000;
        let h = 0.05 / f64::from(n);
        let f = |a: f64, b: f64| ((u1 - a) / t1, (a + u2 - b) / t2);
        for _ in 0..n {
            let (k1a, k1b) = f(a, b);
            let (k2a, k2b) = f(a + 0.5 * h * k1a, b + 0.5 * h * k1b);
            let (k3a, k3b) = f(a + 0.5 * h * k2a, b + 0.5 * h * k2b);
            let (k4a, k4b) = f(a + h * k3a, b + h * k3b);
            a += h / 6.0 * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
            b += h / 6.0 * (k1b + 2.0 * k2b + 2.0 * k3b + k4b);
        }
        let (x, y) = cascade(0.6, 0.9, u1, u2, t1, t2, 0.05);
        assert!((x - a).abs() < 1e-12 && (y - b).abs() < 1e-12, "{x} {y} against {a} {b}");
        let (x, y) = cascade(0.6, 0.9, u1, u2, 0.2, 0.2, 0.05);
        let (mut a, mut b) = (0.6, 0.9);
        let f = |a: f64, b: f64| ((u1 - a) / 0.2, (a + u2 - b) / 0.2);
        for _ in 0..n {
            let (k1a, k1b) = f(a, b);
            let (k2a, k2b) = f(a + 0.5 * h * k1a, b + 0.5 * h * k1b);
            let (k3a, k3b) = f(a + 0.5 * h * k2a, b + 0.5 * h * k2b);
            let (k4a, k4b) = f(a + h * k3a, b + h * k3b);
            a += h / 6.0 * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
            b += h / 6.0 * (k1b + 2.0 * k2b + 2.0 * k3b + k4b);
        }
        assert!((x - a).abs() < 1e-12 && (y - b).abs() < 1e-12, "equal: {x} {y} against {a} {b}");
    }
}
