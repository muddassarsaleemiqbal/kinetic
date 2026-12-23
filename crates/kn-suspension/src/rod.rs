//! A round steel rod with a ball at each end, pushed till it bends: a tie rod, a drag link (`damage-wear-impacts.md` §6.3).
//!
//! Straight, it holds in a push what a column does: Euler's `π² E I / L²` where it is slender, and Johnson's parabola where its steel
//! yields first (Budynas & Nisbett, *Shigley's Mechanical Engineering Design*, 11th ed., 2020, §4-12, §4-13). A tie rod's outer end is
//! cranked round its wheel, so it is pushed off its middle by `e` from the first, and that grows as it gives, `e / (1 − P / P_E)`: a hinge
//! forms there at its fully plastic moment `M_p = σ_y d³ / 6`, at `P = M_p / (e + M_p / P_E)`. From then on it folds, and holds the less the further it
//! bows. Its balls come nearer by `L (1 − cos θ)`, and that much stays: a wheel's toe. Pulled hard enough it comes some of the way back.

use core::f64::consts::PI;

use kn_units::{Meters, Newtons, Pascals};

/// Steel's modulus, Pa.
const MODULUS: f64 = 2.06e11;

/// A rod.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rod {
    /// Between its balls, straight.
    pub length: Meters,
    /// Its shank's diameter.
    pub thick: Meters,
    /// Its steel's yield.
    pub yields: Pascals,
    /// How far its middle stands off the line between its balls as it was made.
    pub cranked: Meters,
    /// How much nearer its balls stand for its bow.
    pub shorter: Meters,
}

impl Rod {
    /// A straight one.
    #[must_use]
    pub const fn new(length: Meters, thick: Meters, yields: Pascals) -> Self {
        Self { length, thick, yields, cranked: Meters::new(0.0), shorter: Meters::new(0.0) }
    }

    /// Euler's load, and what squashes it, N.
    fn column(&self) -> [f64; 2] {
        let (d, l) = (self.thick.value(), self.length.value().max(1e-6));
        [PI * PI * MODULUS * (PI * d * d * d * d / 64.0) / (l * l), 0.25 * PI * d * d * self.yields.value()]
    }

    /// What it holds straight, pushed.
    #[must_use]
    pub fn buckles(&self) -> Newtons {
        let [euler, squashed] = self.column();
        Newtons::new(if euler < 0.5 * squashed { euler } else { squashed * (1.0 - squashed / (4.0 * euler)) })
    }

    /// How far its middle has bowed.
    #[must_use]
    pub fn bow(&self) -> Meters {
        let l = self.length.value().max(1e-6);
        let cos = (1.0 - self.shorter.value() / l).clamp(0.0, 1.0);
        Meters::new(0.5 * l * libm::sqrt(1.0 - cos * cos))
    }

    /// The most it holds, pushed and pulled, before it bends further or straightens.
    #[must_use]
    pub fn holds(&self) -> [Newtons; 2] {
        let ([euler, whole], d) = (self.column(), self.thick.value());
        let hinge = self.yields.value() * d * d * d / 6.0;
        let (off, gives) = ((self.bow() + self.cranked).value(), hinge / euler);
        let pushed = if off > 0.0 { hinge / (off + gives) } else { f64::INFINITY };
        let pulled = if off > gives { hinge / (off - gives) } else { f64::INFINITY };
        [Newtons::new(self.buckles().value().min(pushed)), Newtons::new(whole.min(pulled))]
    }

    /// Bends it on until its balls stand `by` nearer than they did, or straightens it by as much below nothing. It folds up at half its length.
    pub fn squeezed(&mut self, by: Meters) {
        let to = (self.shorter + by).value().clamp(0.0, 0.5 * self.length.value());
        self.shorter = Meters::new(to);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car's inner tie rod, 14 mm by 270 of steel that yields at 490 MPa. By hand: `I` = 1.886e-9 m⁴, Euler 52.6 kN, squashed 75.4, so
    /// Johnson's 75.4 (1 − 75.4 / 210.4) = 48.4 kN. Its hinge takes 224.1 N·m and `M_p / P_E` is 4.26 mm, so cranked by 5 mm it holds 24.2 kN.
    /// Three millimetres shorter, `cos θ` = 0.98889, its middle is 20.07 mm further out: 7.64 kN pushed and 10.8 pulled. A slender one, 8 mm by 600, goes at Euler's 1.135 kN.
    #[test]
    fn a_rod_bends_and_holds_less_for_it() {
        let mut r = Rod::new(Meters::new(0.27), Meters::new(0.014), Pascals::new(490e6));
        assert!((r.buckles().value() / 48.4e3 - 1.0).abs() < 5e-3, "{}", r.buckles());
        assert!((r.holds()[1].value() / 75.4e3 - 1.0).abs() < 2e-3);
        r.cranked = Meters::new(5e-3);
        assert!((r.holds()[0].value() / 24.2e3 - 1.0).abs() < 5e-3, "{}", r.holds()[0]);
        r.squeezed(Meters::new(3e-3));
        assert!((r.bow().value() / 20.07e-3 - 1.0).abs() < 2e-3, "{}", r.bow());
        let [pushed, pulled] = r.holds();
        assert!(
            (pushed.value() / 7.64e3 - 1.0).abs() < 5e-3 && (pulled.value() / 10.77e3 - 1.0).abs() < 5e-3,
            "{pushed} {pulled}"
        );
        r.squeezed(Meters::new(-1.0));
        assert_eq!(r, Rod { cranked: r.cranked, ..Rod::new(r.length, r.thick, r.yields) });
        let thin = Rod::new(Meters::new(0.6), Meters::new(0.008), Pascals::new(490e6));
        assert!((thin.buckles().value() / 1.1356e3 - 1.0).abs() < 2e-3, "{}", thin.buckles());
    }
}
