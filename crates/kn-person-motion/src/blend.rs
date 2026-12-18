//! Inertialised blends: a jump in a reference pose decayed away instead of shown (§1's clip transitions).
//!
//! When the reference changes at once (a new clip, a new footfall, a grasp taking over an arm), the offset between
//! the old reference and the new, and its rate, are carried and decayed to zero by a quintic polynomial over a blend
//! time, its value, rate and acceleration matching at the start and all three zero at the end (Bollo,
//! "Inertialization: high-performance animation transitions in *Gears of War*", GDC 2018). The reference's velocity
//! stays continuous, and nothing is evaluated twice.

use kn_math::det;
use kn_units::Seconds;

/// The design's blend time, 0.15 s (§1).
pub const BLEND: Seconds = Seconds::new(0.15);

/// One coordinate's offset decaying to zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inertial {
    x0: f64,
    v0: f64,
    a0: f64,
    t1: f64,
    coefficients: [f64; 3],
}

impl Inertial {
    /// The decay of an offset `x0` moving at `v0` over `time`. A rate carrying the offset further away is taken
    /// as zero (the offset only decays), and the time is shortened so the polynomial does not overshoot zero
    /// (Bollo 2018).
    #[must_use]
    pub fn new(x0: f64, v0: f64, time: Seconds) -> Self {
        let v0 = if x0 * v0 > 0.0 { 0.0 } else { v0 };
        let mut t1 = det::max(time.value(), 1e-6);
        if v0 != 0.0 {
            let reach = -5.0 * x0 / v0;
            if reach > 0.0 {
                t1 = det::min(t1, reach);
            }
        }
        let a0 = if x0 >= 0.0 {
            det::max((-8.0 * v0 * t1 - 20.0 * x0) / (t1 * t1), 0.0)
        } else {
            det::min((-8.0 * v0 * t1 - 20.0 * x0) / (t1 * t1), 0.0)
        };
        let (t2, t3) = (t1 * t1, t1 * t1 * t1);
        let a = -(a0 * t2 + 6.0 * v0 * t1 + 12.0 * x0) / (2.0 * t3 * t2);
        let b = (3.0 * a0 * t2 + 16.0 * v0 * t1 + 30.0 * x0) / (2.0 * t2 * t2);
        let c = -(3.0 * a0 * t2 + 12.0 * v0 * t1 + 20.0 * x0) / (2.0 * t3);
        Self { x0, v0, a0, t1, coefficients: [a, b, c] }
    }

    /// The offset at time `t` after the jump: zero from the blend's end on.
    #[must_use]
    pub fn at(&self, t: Seconds) -> f64 {
        let t = det::clamp(t.value(), 0.0, self.t1);
        let [a, b, c] = self.coefficients;
        (((((a * t + b) * t + c) * t) + 0.5 * self.a0) * t + self.v0) * t + self.x0
    }

    /// The offset's rate at time `t`.
    #[must_use]
    pub fn rate(&self, t: Seconds) -> f64 {
        let t = det::clamp(t.value(), 0.0, self.t1);
        let [a, b, c] = self.coefficients;
        (((5.0 * a * t + 4.0 * b) * t + 3.0 * c) * t + self.a0) * t + self.v0
    }

    /// When the offset reaches zero.
    #[must_use]
    pub fn end(&self) -> Seconds {
        Seconds::new(self.t1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The decay starts at the offset and its rate, ends at zero with zero rate, and its rate never jumps.
    #[test]
    fn decays_smoothly_to_zero() {
        for (x0, v0) in [(0.2, 0.0), (0.2, -0.5), (-0.1, 0.3), (0.05, 0.4), (0.3, -10.0)] {
            let b = Inertial::new(x0, v0, BLEND);
            let v_start = if x0 * v0 > 0.0 { 0.0 } else { v0 };
            assert!((b.at(Seconds::new(0.0)) - x0).abs() < 1e-12);
            assert!((b.rate(Seconds::new(0.0)) - v_start).abs() < 1e-12);
            assert!(b.at(b.end()).abs() < 1e-9, "{x0} {v0}: {}", b.at(b.end()));
            assert!(b.rate(b.end()).abs() < 1e-9);
            // Never past zero: the offset keeps its sign.
            for k in 0..=150 {
                let t = Seconds::new(f64::from(k) * 1e-3);
                assert!(b.at(t) * x0 >= -1e-12, "{x0} {v0} at {k}: {}", b.at(t));
            }
        }
    }
}
