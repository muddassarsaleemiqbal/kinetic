//! The flat's geometry and its growth.

use kn_units::{Meters, Newtons, Pascals, Radians};
use libm::{asin, cos, sin, sqrt};

/// Bisection steps when growing the chord.
const STEPS: u32 = 60;

/// The steel volume, in m³, that sliding wears away: Archard's `k F s / H`.
#[must_use]
pub fn archard(load: Newtons, slid: Meters, coefficient: f64, hardness: Pascals) -> f64 {
    let h = hardness.value();
    if h.is_nan() || h <= 0.0 {
        return 0.0;
    }
    (coefficient * load.value().abs() * slid.value().abs() / h).max(0.0)
}

/// A flat on a wheel of rolling radius `radius`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flat {
    /// The wheel's radius.
    pub radius: Meters,
    /// The flat's chord.
    pub chord: Meters,
}

impl Flat {
    /// Half the angle the flat spans at the wheel's centre.
    fn half_angle(&self) -> f64 {
        let (r, l) = (self.radius.value(), self.chord.value());
        if r.is_nan() || r <= 0.0 { 0.0 } else { asin((0.5 * l / r).clamp(0.0, 1.0)) }
    }

    /// The flat's depth, the sagitta of its chord.
    #[must_use]
    pub fn depth(&self) -> Meters {
        let (r, l) = (self.radius.value(), self.chord.value());
        Meters::new(r - sqrt((r * r - 0.25 * l * l).max(0.0)))
    }

    /// How far the contact dips at angle `at` from the flat's middle: the gap between circle and chord.
    #[must_use]
    pub fn dip(&self, at: Radians) -> Meters {
        let (r, half) = (self.radius.value(), self.half_angle());
        let t = at.value();
        if t.abs() >= half {
            return Meters::new(0.0);
        }
        Meters::new(r - r * cos(half) / cos(t))
    }

    /// The circular segment's area, `r²(2α − sin 2α)/2` for half angle `α`.
    fn area(radius: f64, half: f64) -> f64 {
        0.5 * radius * radius * (2.0 * half - sin(2.0 * half))
    }

    /// Grows the flat by worn volume `volume` (m³) across a tread `width` wide.
    pub fn wear(&mut self, volume: f64, width: Meters) {
        let (r, w) = (self.radius.value(), width.value());
        if r.is_nan() || r <= 0.0 || w.is_nan() || w <= 0.0 || volume.is_nan() || volume <= 0.0 {
            return;
        }
        let want = Self::area(r, self.half_angle()) + volume / w;
        let (mut lo, mut hi) = (self.half_angle(), core::f64::consts::FRAC_PI_2);
        for _ in 0..STEPS {
            let mid = 0.5 * (lo + hi);
            if Self::area(r, mid) < want { lo = mid } else { hi = mid }
        }
        self.chord = Meters::new(2.0 * r * sin(0.5 * (lo + hi)));
    }
}
