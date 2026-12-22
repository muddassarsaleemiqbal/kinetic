//! A hydraulic cylinder pushing with its rod out: a pin-ended column of two sections, its barrel and its rod
//! (`damage-wear-structure.md` §3.2, item 4; ISO/TS 13725 finds a cylinder's buckling load on the same column). Bent, each
//! part is a sine from its own pin, `y = a sin k x` with `k² = P / E I`; at the gland the two meet in place and slope, which
//! needs `tan (k₁ L₁) / k₁ + tan (k₂ L₂) / k₂ = 0` (Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed. 1961,
//! §2.14), and the least `P` that does it is the critical load. The rod's own squash load and EN 1993-1-1's reduction for a
//! solid round bar (curve c) then give what it carries.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, Newtons, Pascals};

use super::Curve;

/// A cylinder as a column.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stepped {
    /// The barrel's bore and outside diameter.
    pub barrel: [Meters; 2],
    /// The rod's diameter.
    pub rod: Meters,
    /// The barrel's length from its pin to the gland, and the rod's from the gland to its eye.
    pub lengths: [Meters; 2],
    /// Young's modulus.
    pub modulus: Pascals,
    /// The rod's yield strength.
    pub yield_strength: Pascals,
}

impl Stepped {
    /// Each part's bending stiffness, N·m²: the barrel's, the rod's.
    fn stiffness(&self) -> [f64; 2] {
        let fourth = |d: Meters| d.value() * d.value() * d.value() * d.value();
        let e = self.modulus.value() * PI / 64.0;
        [e * (fourth(self.barrel[1]) - fourth(self.barrel[0])), e * fourth(self.rod)]
    }

    /// Its length pin to eye.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.lengths[0] + self.lengths[1]
    }

    /// How far a load is from meeting the two sines at the gland: positive under the critical load, its sign changing
    /// there.
    fn meets(&self, load: f64) -> f64 {
        let [k1, k2] = self.stiffness().map(|s| det::sqrt(load / s));
        let [(s1, c1), (s2, c2)] =
            [k1 * self.lengths[0].value(), k2 * self.lengths[1].value()].map(|a| (libm::sin(a), libm::cos(a)));
        k2 * s1 * c2 + k1 * c1 * s2
    }

    /// The critical load: between Euler's for the whole of it as thin as its thinner part and as stout as its stouter.
    #[must_use]
    pub fn critical(&self) -> Newtons {
        let ([a, b], l) = (self.stiffness(), self.length().value());
        let euler = |s: f64| PI * PI * s / (l * l);
        let (mut low, most) = (euler(det::min(a, b)), euler(det::max(a, b)));
        if !(low > 0.0 && most.is_finite()) {
            return Newtons::ZERO;
        }
        // Up from the thinner's in steps too short to pass two roots, then halved between.
        let mut high = low;
        while high < most && self.meets(high) > 0.0 {
            low = high;
            high = det::min(1.1 * high, most);
        }
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            if self.meets(middle) > 0.0 {
                low = middle;
            } else {
                high = middle;
            }
        }
        Newtons::new(0.5 * (low + high))
    }

    /// The rod's squash load, its area at yield.
    fn squash(&self) -> f64 {
        0.25 * PI * self.rod.value() * self.rod.value() * self.yield_strength.value()
    }

    /// What it carries before it buckles: its rod's squash load reduced for its slenderness by curve c.
    #[must_use]
    pub fn resistance(&self) -> Newtons {
        let critical = self.critical().value();
        Newtons::new(self.squash() * super::reduction(self.squash(), critical, Curve::C))
    }

    /// What it carries once buckled at `buckled_at` and shortened by `shortened` since: its rod folds at a plastic hinge,
    /// `M_p = f_y d³ / 6`, bowed `w` off the pins' line, and carries `M_p / w`. It buckled bowed `w₀ = M_p / P_b`, and
    /// two straight halves shorten by `2 w² / L`, so `w = √(w₀² + s L / 2)`.
    #[must_use]
    pub fn after(&self, shortened: Meters, buckled_at: Newtons) -> Newtons {
        let (d, p) = (self.rod.value(), buckled_at.value());
        let plastic = self.yield_strength.value() * d * d * d / 6.0;
        if !(p > 0.0 && plastic > 0.0) {
            return Newtons::ZERO;
        }
        let first = plastic / p;
        let bow = det::sqrt(first * first + 0.5 * det::max(shortened.value(), 0.0) * self.length().value());
        Newtons::new(plastic / bow)
    }
}
