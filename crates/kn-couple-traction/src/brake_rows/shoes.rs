//! A drum brake worked by a wheel cylinder: two shoes pushed apart against the inside of a drum, as behind on a car and on a light truck.
//!
//! **A shoe helps itself or hinders itself.** Each turns on its heel. Its lining presses hardest where it moves most square to the drum, `p ∝ sin θ` from the heel,
//! and the friction along it has a moment about the heel of its own (Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed., §16-2):
//!
//! `F c = a ∫ sin²θ ∓ μ ∫ sin θ (r − a cos θ)` for `T = μ r (cos θ₁ − cos θ₂)`, both over the peak pressure and `b r`.
//!
//! Where the drum runs from the toe to the heel (a leading shoe) that moment presses the shoe on, and there is a friction at which it needs no push at all and grabs.
//!
//! - **Leading and trailing:** one of each, both on fixed heels; the same backward as forward.
//! - **Duo-servo:** the first shoe stands on nothing but the second, and passes it its push and its own drag, so both lead: a big torque for a light pedal. Friction
//!   that fades by a quarter takes a third of the one's and half of the other's, where a disc brake loses its quarter.
//!
//! **The drum grows with heat**, away from its shoes: what the cylinder must make good before they press is a longer pedal ([`Shoes::grows`]).

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

/// Cast iron's expansion, 1/K.
const SWELLS: f64 = 11e-6;

/// A shoe: where its lining begins and ends, from its heel round the drum's middle toward its toe.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shoe {
    /// The lining's near end.
    pub from: Radians,
    /// Its far end.
    pub to: Radians,
}

/// How the shoes stand.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Stands {
    /// Each on a heel of its own.
    Apart,
    /// The first on the second, and that on an anchor by the cylinder.
    Linked,
}

/// A drum brake's shoes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shoes {
    /// The drum's radius.
    pub drum: Meters,
    /// A heel's distance from the drum's middle.
    pub heel: Meters,
    /// The cylinder's.
    pub cylinder: Meters,
    /// The first shoe, that leads as the wheel rolls forward, and the second.
    pub shoes: [Shoe; 2],
    /// How they stand.
    pub stands: Stands,
}

impl Shoes {
    /// A car's rear drum of `diameter`, its parts in proportion (typical figures, not one maker's: 230 mm on a middling car).
    #[must_use]
    pub fn car(diameter: Meters, stands: Stands) -> Self {
        let r = 0.5 * diameter.value();
        let shoe = |to: f64| Shoe { from: Radians::new(25.0_f64.to_radians()), to: Radians::new(to.to_radians()) };
        Self {
            drum: Meters::new(r),
            heel: Meters::new(0.826 * r),
            cylinder: Meters::new(0.783 * r),
            // A duo-servo's first lining is the shorter.
            shoes: [shoe(if stands == Stands::Linked { 115.0 } else { 130.0 }), shoe(130.0)],
            stands,
        }
    }

    /// The torque it brakes with for each newton at its toe that `shoe` gives, m, at friction `mu`; none if it grabs.
    fn arm(&self, shoe: Shoe, mu: f64, leads: bool) -> Option<f64> {
        let (r, a) = (self.drum.value(), self.heel.value());
        let (from, to) = (shoe.from.value(), shoe.to.value());
        let [(s1, c1), (s2, c2)] = [from, to].map(det::sin_cos);
        let presses = a * (0.5 * (to - from) - 0.5 * (s2 * c2 - s1 * c1));
        let drags = mu * (r * (c1 - c2) - 0.5 * a * (s2 * s2 - s1 * s1));
        let left = if leads { presses - drags } else { presses + drags };
        (left > 0.0).then(|| (a + self.cylinder.value()) * mu * r * (c1 - c2) / left)
    }

    /// What it brakes its wheel with, its cylinder's pistons each pushing by `push`, its linings' friction `mu`, the wheel rolling forward or `back`. Infinite where a
    /// shoe grabs: the wheel stands still.
    #[must_use]
    pub fn torque(&self, push: Newtons, mu: f64, back: bool) -> NewtonMeters {
        let [mut first, mut second] = self.shoes;
        if back {
            core::mem::swap(&mut first, &mut second);
        }
        let arms = match self.stands {
            Stands::Apart => self.arm(first, mu, true).zip(self.arm(second, mu, false)).map(|(a, b)| a + b),
            // The second shoe is pushed at its toe by the first's heel: with the cylinder's push and the drum's drag on the first, about the drum's middle.
            Stands::Linked => self
                .arm(first, mu, true)
                .zip(self.arm(second, mu, true))
                .map(|(a, b)| a + b * (self.cylinder.value() + a) / self.heel.value()),
        };
        NewtonMeters::new(arms.map_or(f64::INFINITY, |arm| arm * push.value().max(0.0)))
    }

    /// How much farther each piston goes for shoes set to a cold drum, now `warmer` kelvin hotter than they are.
    #[must_use]
    pub fn grows(&self, warmer: f64) -> Meters {
        let gap = SWELLS * warmer.max(0.0) * self.drum.value();
        Meters::new(gap * (self.heel + self.cylinder).value() / self.heel.value())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Shigley's example 16-2: 300 mm of drum, heels 122.7 mm out, `F` 2.29 kN 212 mm from them, linings from the heel to 126° at 0.32: 366 N·m of the
    /// leading shoe and 162 of the trailing one.
    #[test]
    fn shoes_match_the_textbooks() {
        let shoe = Shoe { from: Radians::new(0.0), to: Radians::new(126.0_f64.to_radians()) };
        let mut shoes = Shoes {
            drum: Meters::new(0.150),
            heel: Meters::new(0.1227),
            cylinder: Meters::new(0.212 - 0.1227),
            shoes: [shoe; 2],
            stands: Stands::Apart,
        };
        let push = Newtons::new(2290.0);
        let both = shoes.torque(push, 0.32, false).value();
        assert!((both / 528.0 - 1.0).abs() < 0.01, "{both}");
        assert_eq!(shoes.torque(push, 0.32, true), shoes.torque(push, 0.32, false));
        // Linked they give several times that, and at a friction past 0.83 a leading shoe grabs.
        shoes.stands = Stands::Linked;
        assert!(shoes.torque(push, 0.32, false).value() > 2.0 * both);
        assert!(shoes.torque(push, 0.85, false).value().is_infinite());
        // 300 K more on it: half a millimetre of radius, and 0.86 mm more of each piston.
        assert!((shoes.grows(300.0).value() * 1e3 - 0.855).abs() < 0.01);
    }

    /// Faded from 0.40 to 0.30 a disc brake keeps three quarters, a car's drum two thirds and a duo-servo half.
    #[test]
    fn the_more_a_drum_helps_itself_the_more_it_fades() {
        let of = |stands: Stands, mu: f64| {
            Shoes::car(Meters::new(0.23), stands).torque(Newtons::new(1000.0), mu, false).value()
        };
        for (stands, full, keeps) in [(Stands::Apart, 2.36, 0.66), (Stands::Linked, 6.63, 0.49)] {
            assert!((of(stands, 0.4) / 115.0 - full).abs() < 0.05, "{stands:?}");
            assert!((of(stands, 0.3) / of(stands, 0.4) - keeps).abs() < 0.01, "{stands:?}");
        }
    }
}
