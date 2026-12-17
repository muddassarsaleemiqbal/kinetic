//! Polach's force for one contact.

use core::f64::consts::PI;

use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, RadiansPerMeter};
use libm::{atan, exp, log, sqrt};

use super::adhesion::Adhesion;
use super::kalker::kalker;

/// The shear modulus of wheel and rail steel, `E / (2(1 + ν))` with `E` 210 GPa and `ν` 0.28 (`rail.md` §2.3).
pub const STEEL_SHEAR: Pascals = Pascals::new(82.0e9);

/// Creepage scanned for the peak, from 10⁻⁴ to one in this many log steps.
const SCAN: f64 = 400.0;
/// Golden-section refinements of the peak.
const REFINE: u32 = 60;

/// One rolling contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rolling {
    /// The normal load.
    pub load: Newtons,
    /// The Hertz semi-axis in the rolling direction.
    pub along: Meters,
    /// The Hertz semi-axis across it.
    pub across: Meters,
    /// The rolling speed.
    pub speed: MetersPerSecond,
    /// The shear modulus of the pair.
    pub shear: Pascals,
}

/// The creepages of a contact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Creepage {
    /// `ξ_x`, the longitudinal slip velocity over the rolling speed.
    pub longitudinal: f64,
    /// `ξ_y`, the lateral.
    pub lateral: f64,
    /// `φ`, the spin about the contact normal over the rolling speed.
    pub spin: RadiansPerMeter,
}

/// The tangential force on the wheel, against its creepage.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Creep {
    /// Along the rolling direction.
    pub longitudinal: Newtons,
    /// Across it.
    pub lateral: Newtons,
}

/// Polach's creep force at `creepage` on `adhesion`; zero for a contact with no load or no patch.
#[must_use]
pub fn force(rolling: &Rolling, creepage: Creepage, adhesion: &Adhesion) -> Creep {
    let n = rolling.load.value();
    let (a, b) = (rolling.along.value(), rolling.across.value());
    let Some(c) = kalker(rolling.along, rolling.across) else { return Creep::default() };
    if n.is_nan() || n <= 0.0 {
        return Creep::default();
    }
    let (sx, sy) = (creepage.longitudinal, creepage.lateral);
    let w = rolling.speed.value() * sqrt(sx * sx + sy * sy);
    let mu = adhesion.at(MetersPerSecond::new(w));
    if mu.is_nan() || mu <= 0.0 {
        return Creep::default();
    }
    let lateral = sy + sqrt(a * b) * (c.c23 / c.c22) * creepage.spin.value();
    let scale = 0.25 * rolling.shear.value() * PI * a * b / (mu * n);
    let (ex, ey) = (scale * c.c11 * sx, scale * c.c22 * lateral);
    let e = sqrt(ex * ex + ey * ey);
    if e.is_nan() || e <= 0.0 {
        return Creep::default();
    }
    let (ka, ks) = (adhesion.stick, adhesion.slip);
    let f = 2.0 * mu * n / PI * (ka * e / (1.0 + (ka * e) * (ka * e)) + atan(ks * e));
    Creep { longitudinal: Newtons::new(-f * ex / e), lateral: Newtons::new(-f * ey / e) }
}

/// The longitudinal creepage at which the adhesion `|F_x| / N` peaks, and that peak; `None` for a contact with no load.
#[must_use]
pub fn peak(rolling: &Rolling, adhesion: &Adhesion) -> Option<(f64, f64)> {
    let n = rolling.load.value();
    if n.is_nan() || n <= 0.0 {
        return None;
    }
    let coefficient = |s: f64| {
        let creep = Creepage { longitudinal: s, ..Creepage::default() };
        -force(rolling, creep, adhesion).longitudinal.value() / n
    };
    let span = log(1e4);
    let at = |i: f64| exp(log(1e-4) + span * i / SCAN);
    let (mut best, mut i) = (0.0, 0.0);
    while i <= SCAN {
        if coefficient(at(i)) > coefficient(at(best)) {
            best = i;
        }
        i += 1.0;
    }
    // Golden section between the scanned neighbours of the best.
    let (mut lo, mut hi) = (at((best - 1.0).max(0.0)), at((best + 1.0).min(SCAN)));
    let ratio = (sqrt(5.0) - 1.0) / 2.0;
    for _ in 0..REFINE {
        let (p, q) = (hi - ratio * (hi - lo), lo + ratio * (hi - lo));
        if coefficient(p) < coefficient(q) {
            lo = p;
        } else {
            hi = q;
        }
    }
    let s = 0.5 * (lo + hi);
    Some((s, coefficient(s)))
}
