//! Lifting chain of grade 8 and the slings made of it (`docs/catalogue/lifting.md`, `chain_lifting`, `sling`; EN 818-2 and EN 818-4).
//!
//! A link carries its load on two bars. Its working load limit is 200 N/mm² there, its proof load 500 and its least breaking load 800, by when it is a fifth longer. So a chain warns: past
//! its proof load it stays longer, link by link, and a gauge that no longer drops over its pitch takes it out of use at 5 %, as wear of a tenth of its bars does.

use kn_math::det;
use kn_units::{Meters, Newtons, Radians};

/// Grade 8's stresses on a link's two bars, Pa: at its working load limit, its proof load and its breaking load, and how much longer it is by then.
const WORKS: f64 = 200e6;
const PROVED: f64 = 500e6;
const BREAKS: f64 = 800e6;
const LONGER: f64 = 0.2;
/// What takes it out of use: this much longer, or this much of its bars worn.
const DISCARD: (f64, f64) = (0.05, 0.10);

/// A length of chain.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Chain {
    /// Its links' bar.
    pub bar: Meters,
    /// The share of its length it has stretched for good.
    pub stretched: f64,
    /// The share of the bar worn away where the links bear on each other.
    pub worn: f64,
    broken: bool,
}

impl Chain {
    /// A new one.
    #[must_use]
    pub const fn new(bar: Meters) -> Self {
        Self { bar, stretched: 0.0, worn: 0.0, broken: false }
    }

    /// What stress `stress` on both bars, as they are worn, comes to, N.
    fn at(&self, stress: f64) -> f64 {
        let left = self.bar.value() * (1.0 - self.worn);
        stress * core::f64::consts::FRAC_PI_2 * left * left
    }

    /// Its working load limit, by its make and not by its wear.
    #[must_use]
    pub fn limit(&self) -> Newtons {
        Newtons::new(Self::new(self.bar).at(WORKS))
    }

    /// What it breaks at now.
    #[must_use]
    pub fn bears(&self) -> Newtons {
        Newtons::new(if self.broken { 0.0 } else { self.at(BREAKS) })
    }

    /// Pulls it with `pull`: past its proof load its links stay longer, and past its breaking load it parts. False once it has.
    pub fn pull(&mut self, pull: Newtons) -> bool {
        if pull.value() > self.at(BREAKS) {
            self.broken = true;
        }
        let past = (pull.value() - self.at(PROVED)) / (self.at(BREAKS) - self.at(PROVED));
        if past > 0.0 {
            // Its steel hardens: slowly at first, and runs away towards the end.
            self.stretched = det::max(self.stretched, LONGER * past * past);
        }
        !self.broken
    }

    /// Whether a gauge takes it out of use.
    #[must_use]
    pub fn is_spent(&self) -> bool {
        self.broken || self.stretched > DISCARD.0 || self.worn > DISCARD.1
    }
}

/// What a sling of `legs` chains may lift, by one chain's limit, its legs `lean` off the plumb. Past 60° it may lift nothing. Of four legs only three are counted on to bear.
#[must_use]
pub fn legs_lift(legs: u32, lean: Radians) -> f64 {
    let steep = lean.value().to_degrees();
    let bearing = match legs {
        0 => 0.0,
        1 => return if steep <= 7.0 { 1.0 } else { 0.0 },
        2 => 2.0,
        _ => 3.0,
    };
    // The standard's bands, each at its flattest.
    let cos = if steep <= 45.0 { core::f64::consts::FRAC_1_SQRT_2 } else { 0.5 };
    if steep <= 60.0 { bearing * cos } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use kn_units::{Meters, Newtons, Radians};

    use super::{Chain, legs_lift};

    /// EN 818-2's 8 mm chain: 2 t, 80.4 kN to break it. 60 kN leaves it 2.7 % longer and in use, 67 kN 6 % and out of it. EN 818-4's slings of it lift 2.8 and 2.0 t on
    /// two legs, 4.25 (4.2) and 3.0 on four.
    #[test]
    fn a_chain_stays_longer_before_it_breaks() {
        let mut chain = Chain::new(Meters::new(0.008));
        assert!((chain.limit().value() / 9.81 / 2000.0 - 1.0).abs() < 0.03);
        assert!((chain.bears().value() / 80.4e3 - 1.0).abs() < 0.01);
        assert!(chain.pull(Newtons::new(50e3)) && chain.stretched < 1e-12);
        assert!(chain.pull(Newtons::new(61.3e3)) && (chain.stretched - 0.0267).abs() < 0.003 && !chain.is_spent());
        assert!(chain.pull(Newtons::new(67e3)) && chain.is_spent());
        assert!(!chain.pull(Newtons::new(81e3)) && chain.bears().value() < 1.0);
        let lifts = |legs, lean: f64| legs_lift(legs, Radians::new(lean.to_radians())) * 2.0;
        for ((legs, lean), tonnes) in [((2, 40.0), 2.8), ((2, 55.0), 2.0), ((4, 40.0), 4.25), ((4, 55.0), 3.0)] {
            assert!((lifts(legs, lean) - tonnes).abs() < 0.04);
        }
        assert!(lifts(2, 65.0) < 1e-12);
    }
}
