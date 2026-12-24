//! The bearing capacity factors and the capacity of a rectangular footing (Terzaghi, *Theoretical Soil Mechanics*,
//! Wiley, 1943; Vesić, "Analysis of ultimate loads of shallow foundations", *J. Soil Mech. Found. Div.* ASCE
//! 99(SM1), 1973; Das, *Principles of Foundation Engineering*, 7th ed., 2010, ch. 3):
//!
//! ```text
//! q_u = c N_c s_c + γ z N_q s_q + ½ γ b N_γ s_γ
//! N_q = e^(π tan φ) tan²(45° + φ/2),   N_c = (N_q − 1) cot φ,   N_γ = 2 (N_q + 1) tan φ
//! s_c = 1 + (b/l)(N_q/N_c),   s_q = 1 + (b/l) tan φ,   s_γ = 1 − 0.4 (b/l)
//! ```

use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// The three bearing capacity factors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Factors {
    /// The cohesion factor `N_c`.
    pub n_c: f64,
    /// The surcharge factor `N_q`.
    pub n_q: f64,
    /// The unit-weight factor `N_γ`.
    pub n_gamma: f64,
}

/// The factors at friction angle `φ`. At `φ = 0` the cohesion factor is Prandtl's limit `π + 2` (the formula's
/// `(N_q − 1) cot φ` is 0/0 there).
#[must_use]
pub fn factors(friction: Radians) -> Factors {
    let phi = friction.value().max(0.0);
    let t = libm::tan(phi);
    let half = libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * phi);
    let n_q = libm::exp(core::f64::consts::PI * t) * half * half;
    let n_c = if t > 1e-9 { (n_q - 1.0) / t } else { core::f64::consts::PI + 2.0 };
    Factors { n_c, n_q, n_gamma: 2.0 * (n_q + 1.0) * t }
}

/// A rectangular footing: a plate, a pad, a track's or tyre's patch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Footing {
    /// Its smaller side `b`.
    pub width: Meters,
    /// Its larger side `l`.
    pub length: Meters,
}

impl Footing {
    /// A footing of sides `a` and `c`, in either order.
    #[must_use]
    pub fn new(a: Meters, c: Meters) -> Self {
        if a.value() <= c.value() { Self { width: a, length: c } } else { Self { width: c, length: a } }
    }

    /// Its aspect `b / l`, in `[0, 1]`: 0 for a strip, 1 for a square.
    #[must_use]
    pub fn aspect(&self) -> f64 {
        let l = self.length.value();
        if l > 0.0 { (self.width.value() / l).clamp(0.0, 1.0) } else { 0.0 }
    }
}

/// The three shape factors (De Beer 1970, as Vesić 1973 and Das 2010 give them).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// `s_c`.
    pub s_c: f64,
    /// `s_q`.
    pub s_q: f64,
    /// `s_γ`.
    pub s_gamma: f64,
}

impl Shape {
    /// The shape factors of `footing` at friction angle `friction`.
    #[must_use]
    pub fn of(footing: &Footing, friction: Radians) -> Self {
        Self::with(footing, &factors(friction), friction)
    }

    /// The same where the [`factors`] `f` at that friction angle are known.
    fn with(footing: &Footing, f: &Factors, friction: Radians) -> Self {
        let r = footing.aspect();
        Self {
            s_c: 1.0 + r * f.n_q / f.n_c,
            s_q: 1.0 + r * libm::tan(friction.value().max(0.0)),
            s_gamma: 1.0 - 0.4 * r,
        }
    }
}

/// A footing on one soil: what its bearing capacity holds at every depth, worked out once for many depths to be asked of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Founded {
    factors: Factors,
    shape: Shape,
    cohesion: f64,
    unit_weight: f64,
    width: f64,
}

impl Founded {
    /// `footing` in soil of cohesion `cohesion`, friction angle `friction` and unit weight `unit_weight` (`γ = ρ g`, N/m³).
    #[must_use]
    pub fn new(footing: &Footing, cohesion: Pascals, friction: Radians, unit_weight: PascalsPerMeter) -> Self {
        let factors = factors(friction);
        let shape = Shape::with(footing, &factors, friction);
        let (cohesion, unit_weight) = (cohesion.value(), unit_weight.value());
        Self { factors, shape, cohesion, unit_weight, width: footing.width.value() }
    }

    /// The footing's smaller side.
    #[must_use]
    pub const fn width(&self) -> Meters {
        Meters::new(self.width)
    }

    /// Its ultimate bearing capacity at `depth`.
    #[must_use]
    pub fn capacity(&self, depth: Meters) -> Pascals {
        let (f, s) = (&self.factors, &self.shape);
        let (c, g, z, b) = (self.cohesion, self.unit_weight, depth.value().max(0.0), self.width);
        Pascals::new(c * f.n_c * s.s_c + g * z * f.n_q * s.s_q + 0.5 * g * b * f.n_gamma * s.s_gamma)
    }
}

/// The ultimate bearing capacity of `footing` at depth `depth` in soil of cohesion `cohesion`, friction angle
/// `friction` and unit weight `unit_weight` (`γ = ρ g`, N/m³).
#[must_use]
pub fn capacity(
    footing: &Footing,
    depth: Meters,
    cohesion: Pascals,
    friction: Radians,
    unit_weight: PascalsPerMeter,
) -> Pascals {
    Founded::new(footing, cohesion, friction, unit_weight).capacity(depth)
}

/// Terzaghi's reduced strength for local shear failure in loose or soft soil: `c' = ⅔ c`, `tan φ' = ⅔ tan φ`
/// (Terzaghi 1943; Das 2010, ch. 3).
#[must_use]
pub fn local_shear(cohesion: Pascals, friction: Radians) -> (Pascals, Radians) {
    let two_thirds = 2.0 / 3.0;
    (Pascals::new(two_thirds * cohesion.value()), Radians::new(libm::atan(two_thirds * libm::tan(friction.value()))))
}
