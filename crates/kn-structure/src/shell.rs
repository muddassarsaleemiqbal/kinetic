//! A thin round shell with more pressure outside than in: a tank wagon emptied with its vent shut, a boiler left to cool.
//!
//! Pressure inside pulls such a shell round and it holds many atmospheres; pressure outside folds it into lobes at a small part of one.
//!
//! - **When a round one folds** is von Mises's sum of 1914 over the lobes round it, the least of them all: thinner by half, it holds a sixth; rings half as far apart, twice as much. Windenburg and Trilling's
//!   single formula (*Trans. ASME* 56, 1934), which the codes are built on, is a fit to it.
//! - **One that is out of round** bends from the first, more and more as it nears that pressure, until its wall yields: Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed.,
//!   section 7.5. A dent of a wall's thickness costs a third.
//! - **Once folded** it has nothing like the strength it had, and goes on folding at the pressure that carries a buckle along a pipe (DNV-ST-F101: `35 f_y (t/D)^2.5`): it is sucked flat in some hundredths of a second, as
//!   fast as its wall can be thrown in.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, Seconds};

/// A round shell between its rings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shell {
    /// Its diameter, and its wall.
    pub across: Meters,
    /// See `across`.
    pub wall: Meters,
    /// How far apart its rings or its ends are.
    pub bay: Meters,
    /// How far out of round it is, from its circle to its deepest dent.
    pub dent: Meters,
    /// Its metal's stiffness, Poisson's ratio, yield strength and density.
    pub modulus: Pascals,
    /// See `modulus`.
    pub poisson: f64,
    /// See `modulus`.
    pub yields: Pascals,
    /// See `modulus`.
    pub density: KilogramsPerCubicMeter,
}

/// The most lobes looked at.
const MOST: u32 = 60;

impl Shell {
    /// A round one of structural steel (S355).
    #[must_use]
    pub const fn steel(across: Meters, wall: Meters, bay: Meters) -> Self {
        Self {
            across,
            wall,
            bay,
            dent: Meters::new(0.0),
            modulus: Pascals::new(2.1e11),
            poisson: 0.3,
            yields: Pascals::new(3.55e8),
            density: KilogramsPerCubicMeter::new(7_850.0),
        }
    }

    /// The pressure, outside over inside, that folds it if it is truly round, and into how many lobes.
    #[must_use]
    pub fn rounds(&self) -> (Pascals, u32) {
        let (r, t, l) = (0.5 * self.across.value(), self.wall.value(), self.bay.value());
        let (e, nu) = (self.modulus.value(), self.poisson);
        let mut least = (f64::INFINITY, 2);
        for n in 2..=MOST {
            let n2 = f64::from(n) * f64::from(n);
            let z = 1.0 + n2 * (l / (core::f64::consts::PI * r)) * (l / (core::f64::consts::PI * r));
            let stretches = e * t / (r * (n2 - 1.0) * z * z);
            let bends = e * t * t * t / (12.0 * (1.0 - nu * nu) * r * r * r) * (n2 - 1.0 + (2.0 * n2 - 1.0 - nu) / z);
            if stretches + bends < least.0 {
                least = (stretches + bends, n);
            }
        }
        (Pascals::new(least.0), least.1)
    }

    /// The pressure, outside over inside, that folds it as it is.
    #[must_use]
    pub fn folds(&self) -> Pascals {
        let (r, t) = (0.5 * self.across.value(), self.wall.value());
        let round = self.rounds().0.value();
        let squeezes = self.yields.value() * t / r;
        let sum = squeezes + (1.0 + 6.0 * self.dent.value().abs() / t) * round;
        Pascals::new(0.5 * (sum - det::sqrt((sum * sum - 4.0 * squeezes * round).max(0.0))))
    }

    /// The pressure that goes on folding it once it has begun, never more than it began at.
    #[must_use]
    pub fn runs(&self) -> Pascals {
        let share = self.wall.value() / self.across.value();
        Pascals::new((35.0 * self.yields.value() * det::pow(share, 2.5)).min(self.folds().value()))
    }
}

/// How far a shell has been folded in.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Folded {
    /// How far its wall has come in, of its radius, 0 to [`Folded::FLAT`], and how fast, 1/s.
    pub into: f64,
    rate: f64,
    began: bool,
}

impl Folded {
    /// As far as its walls come in before they lie on each other.
    pub const FLAT: f64 = 0.9;

    /// Whether it has folded.
    #[must_use]
    pub const fn began(&self) -> bool {
        self.began
    }

    /// The share of its room that is gone.
    #[must_use]
    pub fn lost(&self) -> f64 {
        1.0 - (1.0 - self.into) * (1.0 - self.into)
    }

    /// Follows `shell` for `dt` with `over` more pressure outside than in.
    pub fn step(&mut self, shell: &Shell, over: Pascals, dt: Seconds) {
        self.began |= over.value() >= shell.folds().value();
        if !self.began {
            return;
        }
        // The wall's own mass on each square metre is what the pressure has to throw in; folds do not spring back.
        let mass = shell.density.value() * shell.wall.value() * 0.5 * shell.across.value();
        let pushes = (over.value() - shell.runs().value()) / mass;
        self.rate = (self.rate + pushes * dt.value()).max(0.0);
        // With no more outside than in, what way it still has goes into its folds.
        if over.value() <= 0.0 {
            self.rate = 0.0;
        }
        self.into += self.rate * dt.value();
        if self.into >= Self::FLAT {
            (self.into, self.rate) = (Self::FLAT, 0.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shell(across: f64, wall: f64, bay: f64) -> Shell {
        Shell::steel(Meters::new(across), Meters::new(wall), Meters::new(bay))
    }

    /// Von Mises's least sum against Windenburg and Trilling's `2.42 E (t/D)^2.5 / ((1 - ν²)^¾ (L/D - 0.45 √(t/D)))`, within a tenth for thin shells with rings a half to two diameters apart, and against
    /// Bresse's `2 E (t/D)³ / (1 - ν²)` for a pipe a hundred diameters long, in two lobes.
    #[test]
    fn a_round_shell_folds_where_the_formulas_have_it() {
        for (thin, long) in [(0.0024, 0.5), (0.0024, 1.2), (0.0024, 2.0), (0.006, 1.0), (0.001, 1.0)] {
            let s = shell(2.5, 2.5 * thin, 2.5 * long);
            let fit = 2.42 * 2.1e11 * f64::powf(thin, 2.5) / (f64::powf(0.91, 0.75) * (long - 0.45 * f64::sqrt(thin)));
            let (folds, lobes) = s.rounds();
            println!("t/D {thin} L/D {long}: {:.2} kPa in {lobes} lobes, W&T {:.2}", 1e-3 * folds.value(), 1e-3 * fit);
            assert!((folds.value() / fit - 1.0).abs() < 0.1);
        }
        let (folds, lobes) = shell(0.5, 0.005, 50.0).rounds();
        assert!(lobes == 2 && (folds.value() / (2.0 * 2.1e11 * 1e-6 / 0.91) - 1.0).abs() < 0.01);
    }

    /// Out of round by its wall's thickness, a 2.5 m barrel of 6 mm loses a third or so of what it held, by the root of `p² - (f_y t/r + (1 + 6u/t) p_c) p + f_y t/r p_c`; and a thick short one is squeezed, not folded, at `f_y t / r`.
    #[test]
    fn a_dent_costs_it_and_a_thick_one_is_crushed() {
        let mut s = shell(2.5, 0.006, 3.0);
        let round = s.folds().value();
        assert!((round / s.rounds().0.value() - 1.0).abs() < 1e-9);
        s.dent = Meters::new(0.006);
        let p = s.folds().value();
        let (c, q) = (s.rounds().0.value(), 3.55e8 * 0.006 / 1.25);
        println!("round {round:.0} Pa, dented {p:.0} Pa, runs {:.0} Pa", s.runs().value());
        assert!((p * p - (q + 7.0 * c) * p + q * c).abs() < 1e-6 * q * c && (0.62..0.72).contains(&(p / round)));
        let thick = shell(0.2, 0.02, 0.1);
        assert!((thick.folds().value() / (3.55e8 * 0.2) - 1.0).abs() < 1e-9);
    }
}
