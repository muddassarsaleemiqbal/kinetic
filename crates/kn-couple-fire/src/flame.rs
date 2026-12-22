//! A fire's flame and plume leaning in the wind (`damage-wear-impacts.md` §7.2), and what they put on a thing anywhere round
//! them.
//!
//! - **Lean.** The American Gas Association's correlation (1974, as the SFPE Handbook's ch. 66 gives it, from memory):
//!   `cos θ = 1` up to `u* = 1` and `1/√u*` past it, with `u* = u / (g ṁ″ D / ρ)^(1/3)`. The height along the leaning axis
//!   stays Heskestad's.
//! - **Gas.** On the axis [`Plume::gas`]; across it the excess falls as a Gaussian to a half at `0.12 √(T₀/T∞) (z − z₀)`
//!   (Heskestad), and no narrower than the pool.
//! - **Heat on a thing.** The gas round it by convection, the flame's own glow if it stands in it, and Modak's radiation
//!   from the flame's middle, never more than a black flame's.

use core::f64::consts::{LN_2, PI};

use kn_math::{DVec3, det};
use kn_units::{Kelvin, Watts};

use crate::plume::{FLAME_EXCESS, Plume, RADIANT};

/// Standard gravity, m/s², and air's density, kg/m³.
const G: f64 = 9.806_65;
const AIR: f64 = 1.2;
/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const SIGMA: f64 = 5.670_374e-8;
/// Hot gas's convection onto a thing in it, W/(m²·K) (EN 1991-1-2's 25).
const CONVECTS: f64 = 25.0;
/// How black a metre of sooty flame is, 1/m (Babrauskas's `kβ` for oils).
const SOOTY: f64 = 2.1;
/// The heat a kilogram of a hydrocarbon gives as it burns, J, to have a flame's fuel from its heat.
const GIVES: f64 = 34e6;

/// The most that any number of flames round a thing put on it, W/m²: it stands in black flame at a flame's own heat, and sees no more than that
/// however many stand behind the first.
#[must_use]
pub fn engulfed() -> f64 {
    let hottest = Kelvin::STANDARD_AMBIENT.value() + FLAME_EXCESS;
    SIGMA * hottest * hottest * hottest * hottest + CONVECTS * FLAME_EXCESS
}

/// A flame on its base in the wind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flame {
    /// Its base's middle, world.
    pub base: DVec3,
    /// Its heat and its base's diameter.
    pub plume: Plume,
    /// The way it leans, unit.
    axis: DVec3,
}

impl Flame {
    /// A flame of `heat` on a base `diameter` wide at `base` in `wind`.
    #[must_use]
    pub fn new(base: DVec3, heat: Watts, diameter: f64, wind: DVec3) -> Self {
        let along = DVec3::new(wind.x, 0.0, wind.z);
        let speed = along.length();
        let wide = diameter.max(0.05);
        let area = 0.25 * PI * wide * wide;
        let fuel = heat.value().max(0.0) / GIVES / area;
        let natural = det::pow(G * fuel * wide / AIR, 1.0 / 3.0);
        let star = speed / natural.max(1e-6);
        let axis = if star > 1.0 && heat.value() > 0.0 {
            let cos = 1.0 / det::sqrt(star);
            DVec3::Y * cos + along / speed * det::sqrt(1.0 - cos * cos)
        } else {
            DVec3::Y
        };
        Self { base, plume: Plume { heat, diameter }, axis }
    }

    /// Its tip.
    #[must_use]
    pub fn tip(&self) -> DVec3 {
        self.base + self.axis * self.plume.flame_height()
    }

    /// Where its heat shines from: the middle of its length.
    #[must_use]
    pub fn middle(&self) -> DVec3 {
        self.base + self.axis * (0.5 * self.plume.flame_height())
    }

    /// A point's place along its axis and off it, m.
    fn place(&self, p: DVec3) -> (f64, f64) {
        let from = p - self.base;
        let up = from.dot(self.axis);
        (up, (from - self.axis * up).length())
    }

    /// Whether flame reaches `p`, with `spare` metres' grace.
    #[must_use]
    pub fn touches(&self, p: DVec3, spare: f64) -> bool {
        if self.plume.heat.value() <= 0.0 {
            return false;
        }
        let (up, off) = self.place(p);
        let long = self.plume.flame_height().max(0.1);
        // It narrows to its tip.
        let half = 0.5 * self.plume.diameter * (1.0 - 0.7 * (up / long).clamp(0.0, 1.0));
        up >= -spare && up <= long + spare && off <= half + spare
    }

    /// The gas at `p`.
    #[must_use]
    pub fn gas(&self, p: DVec3) -> Kelvin {
        let ambient = Kelvin::STANDARD_AMBIENT.value();
        let (up, off) = self.place(p);
        let half_base = 0.5 * self.plume.diameter;
        if self.plume.heat.value() <= 0.0 || up < -0.1 {
            return Kelvin::STANDARD_AMBIENT;
        }
        let excess = self.plume.gas(up.max(0.0)).value() - ambient;
        let spread = 0.12 * det::sqrt((ambient + excess) / ambient) * (up - self.plume.origin()).max(0.0);
        let half = spread.max(half_base).max(0.05);
        let across = excess * det::exp(-LN_2 * (off / half) * (off / half));
        Kelvin::new(ambient + across).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The heat falling on a thing at `p`, on the side it turns to it, W/m²: what its surface would take in cold.
    #[must_use]
    pub fn flux(&self, p: DVec3) -> f64 {
        let heat = self.plume.heat.value();
        if heat <= 0.0 {
            return 0.0;
        }
        let black = |t: f64| SIGMA * t * t * t * t;
        let hottest = Kelvin::STANDARD_AMBIENT.value() + FLAME_EXCESS;
        let far = (p - self.middle()).length_squared().max(1e-6);
        let shines = (RADIANT * heat / (4.0 * PI * far)).min(black(hottest));
        let gas = self.gas(p).value();
        let mut on = CONVECTS * (gas - Kelvin::STANDARD_AMBIENT.value());
        if self.touches(p, 0.0) {
            let thick = 1.0 - det::exp(-SOOTY * self.plume.diameter);
            on += (thick * black(gas)).max(shines);
        } else {
            on += shines;
        }
        on
    }
}

#[cfg(test)]
mod tests;
