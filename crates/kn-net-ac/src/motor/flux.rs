//! The motor's rotor flux as a state: the third-order model (Kundur, *Power System Stability and Control*, 1994,
//! §7.2.4), which a motor above about 5 kW needs for its run-up, a voltage dip and its return.
//!
//! In a frame turning with the supply, each sequence's rotor winding is shorted, and the stator's own transient is
//! left out as in the rest of the phasor network:
//!
//! ```text
//! dλ/dt = −(R₂'/L_r + j s ω_e) λ + (R₂' L_m/L_r) i      L_r = L_m + L₂'
//! v = (R₁ + j X₁) i_s + e,   i_s = i + e/R_c,   e = j ω_e (L_m L₂'/L_r) i + j ω_e (L_m/L_r) λ
//! ```
//!
//! With `i` put out of the first by the second, `dλ/dt = −A λ + g v`, whose step at a held `v` is exact:
//! `λ' = e^(−A h) λ + g (1 − e^(−A h))/A v`. So the winding is a Norton element in `v` at any step length, and its
//! rest is Steinmetz's circuit to the last digit. The torque is the step's mean, in closed form from the same
//! exponential: a rotor starting from rest swings its flux through 75° a step, which its torque at the step's end
//! would sample, not carry.
//!
//! **Not for a motor on a VFD's low frequencies.** The stator's transient, left out, dies in `L'/R₁` (about 15 ms for
//! AC-04's motor), short of a turn of the field at 50 Hz but not under about 15 Hz, where leaving it out takes away
//! most of the motor's damping: from 2 Hz on a constant `V/f` the model swings the shaft between rest and twice its
//! synchronous speed, where the full fifth-order equations hunt some 6 rad/s either side. Such a motor keeps
//! Steinmetz's circuit.

use kn_math::Complex;
use kn_math::det::exp;

use super::{InductionMotor, OMEGA_FLOOR};
use kn_net_core::Ctx;

/// The rotor's flux linkage in each sequence's own frame, V·s (RMS, referred to the stator).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Flux {
    forward: Complex,
    backward: Complex,
}

impl Flux {
    /// The forward and backward linkages.
    pub(super) fn parts(self) -> [Complex; 2] {
        [self.forward, self.backward]
    }

    pub(super) fn of([forward, backward]: [Complex; 2]) -> Self {
        Self { forward, backward }
    }
}

/// One sequence's step.
#[derive(Clone, Copy, Debug)]
pub(super) struct Law {
    /// `A`, 1/s, and `g`, 1/s per volt-second.
    a: Complex,
    g: Complex,
    /// `e^(−A h)` and `(1 − e^(−A h)) / (A h)`.
    decay: Complex,
    mean: Complex,
    /// The mean of `|e^(−A t)|²` over the step.
    mean_square: f64,
    step: f64,
    /// `i = (v − back λ) / z`.
    back: Complex,
    z: Complex,
    /// `e = leak i + turn λ`.
    leak: Complex,
    turn: Complex,
    core: f64,
    magnetising: f64,
    rotor: f64,
}

/// What a sequence carries at the step's end.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Carried {
    pub flux: Complex,
    /// The stator's current.
    pub stator: Complex,
    /// The rotor's current.
    pub rotor: Complex,
    /// The air-gap voltage.
    pub gap: Complex,
}

impl Law {
    /// What it carries at the step's end from the flux `from` at the winding voltage `v`.
    pub(super) fn carry(&self, from: Complex, v: Complex) -> Carried {
        let flux = self.decay * from + self.g * self.mean.scale(self.step) * v;
        let i = (v - self.back * flux) / self.z;
        let gap = self.leak * i + self.turn * flux;
        let rotor = (flux - i.scale(self.magnetising)).scale(1.0 / self.rotor);
        Carried { flux, stator: i + gap.scale(self.core), rotor, gap }
    }

    /// The step's mean of `(L_m/L_r) Im(λ* i)`: the torque a phase and a pole pair.
    pub(super) fn torque(&self, from: Complex, v: Complex) -> f64 {
        let rest = self.g * v / self.a;
        let off = from - rest;
        let swing = off * self.mean;
        let flux = rest + swing;
        let square = rest.norm_sqr() + 2.0 * (rest.conj() * swing).re + off.norm_sqr() * self.mean_square;
        let pull = (flux.conj() * v / self.z).im - square * (self.back / self.z).im;
        pull * self.magnetising / self.rotor
    }
}

impl InductionMotor {
    /// The same motor with its rotor's flux as a state (the third-order model): for motors above about 5 kW, whose
    /// flux takes tens of milliseconds to follow a dip, a switching or a block load, on a supply near their rated
    /// frequency (not under a third of it: the module's note).
    #[must_use]
    pub fn with_rotor_flux(self) -> Self {
        Self { flux: Some(Flux::default()), ..self }
    }

    /// The forward and backward sequences' steps at the shaft's rate now.
    pub(super) fn laws(&self, ctx: &Ctx) -> [Law; 2] {
        let s = self.slip_at(ctx.omega.value());
        [self.law(s, ctx), self.law(2.0 - s, ctx)]
    }

    fn law(&self, s: f64, ctx: &Ctx) -> Law {
        let c = &self.circuit;
        let w = kn_math::det::max(ctx.omega.value().abs(), OMEGA_FLOOR);
        let base = kn_math::det::max(c.rated.value(), OMEGA_FLOOR);
        // Two cages, or deep bars, are taken at the slip's own frequency: their own currents settle in a few milliseconds.
        let (r2, x2) = c.rotor(s * w / base, self.hot_cage);
        let (lm, l2) = (c.xm.value() / base, x2 / base);
        let rotor = lm + l2;
        let core = c.rc.map_or(0.0, |r| 1.0 / r.value());
        let stator = Complex::new(c.r1.value() * self.hot, w * c.x1.value() / base);
        // The core's loss at the air gap raises what the stator sees of it.
        let raise = Complex::ONE + stator.scale(core);
        let leak = Complex::new(0.0, w * lm * l2 / rotor);
        let turn = Complex::new(0.0, w * lm / rotor);
        let z = stator + raise * leak;
        let back = raise * turn;
        let g = Complex::real(r2 * lm / rotor) / z;
        let a = Complex::new(r2 / rotor, s * w) + g * back;
        let step = ctx.dt.value();
        let decay = Complex::polar(exp(-a.re * step), -a.im * step);
        let (mean, mean_square) = if step > 0.0 {
            ((Complex::ONE - decay) / a.scale(step), (1.0 - decay.norm_sqr()) / (2.0 * a.re * step))
        } else {
            (Complex::ONE, 1.0)
        };
        Law { a, g, decay, mean, mean_square, step, back, z, leak, turn, core, magnetising: lm, rotor }
    }
}
