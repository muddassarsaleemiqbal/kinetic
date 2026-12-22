//! The profile a wheel wears to (`rail.md` §1.1's wear state).
//!
//! A wheel's creep on its rail wears its tread where it runs: conical when new, it goes hollow, fits its rail's head more
//! closely, and steers and hunts harder for it. How much steel comes off is read from the wear number, the work the
//! creep forces do for each metre rolled on each square metre of the patch, `T γ / A`, by the three regimes twin discs
//! of R8T wheel steel on 900A rail showed (Braghin, Lewis, Dwyer-Joyce and Bruni, "A mathematical model to predict
//! railway wheel profile evolution due to wear", *Wear* 261, 2006, pp. 1253–1264):
//!
//! | `T γ / A`, N/mm² | Steel off, µg for each metre rolled and mm² of patch |
//! | --- | --- |
//! | under 10.4 | 5.3 `T γ / A` |
//! | 10.4 to 77.2 | 55.1 |
//! | over 77.2 | 55.1 and 61.9 for each N/mm² over |
//!
//! *(The last is printed with an intercept, 4778.7, that has it start again from nothing at 77.2; the wear goes on here
//! from where the regime before it stood.)*

use core::f64::consts::PI;

use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, SquareMeters};
use libm::{asin, sqrt};

use crate::section::Section;
use crate::table::Pair;

/// Wheel steel's density.
pub const STEEL: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(7_850.0);

/// The strips a wheel's face is kept in, m wide.
const STRIP: f64 = 0.001;
/// How far either side of the first contact they reach, in strips: past the flange's tip and the tread's end.
const REACH: usize = 90;

/// The steel a wheel loses for each metre it rolls and each square metre of its contact patch, kg, at the wear number
/// `work`, `T γ / A`.
#[must_use]
pub fn rolled_off(work: Pascals) -> f64 {
    let i = work.value().abs() * 1e-6;
    let micrograms = if i < 10.4 { 5.3 * i } else { 55.1 + 61.9 * (i - 77.2).max(0.0) };
    // µg/(m mm²) in kg/(m m²).
    if micrograms.is_finite() { micrograms * 1e-3 } else { 0.0 }
}

/// What has worn off one wheel's face, against the distance out from the middle of its wheelset.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Worn {
    /// The middle of the first strip; nothing until the wheel first wears.
    from: f64,
    /// The radius gone from each strip.
    off: Vec<f64>,
    /// The radius the lathe has taken off the whole face.
    turned: f64,
}

impl Worn {
    /// Wears `area` off the wheel's section under a contact `across` from the wheelset's middle, `half` its half width
    /// along the axle: the most in its middle, as Hertz's pressure lies.
    pub fn rub(&mut self, across: Meters, half: Meters, area: SquareMeters) {
        let (x, b, area) = (across.value(), half.value(), area.value());
        if !x.is_finite() || !b.is_finite() || b <= 0.0 || !area.is_finite() || area <= 0.0 {
            return;
        }
        if self.off.is_empty() {
            self.from = x - STRIP * strips(REACH);
            self.off = vec![0.0; 2 * REACH + 1];
        }
        // The share of a half ellipse's area up to `t` half widths from its middle.
        let share = |t: f64| {
            let t = t.clamp(-1.0, 1.0);
            0.5 + (t * sqrt(1.0 - t * t) + asin(t)) / PI
        };
        let mut edge = self.from - 0.5 * STRIP;
        let mut before = share((edge - x) / b);
        for off in &mut self.off {
            edge += STRIP;
            let after = share((edge - x) / b);
            *off += area * (after - before) / STRIP;
            before = after;
        }
    }

    /// The radius gone `across` from the wheelset's middle: a smooth curve through the strips' (Catmull and Rom's cubic).
    #[must_use]
    pub fn depth(&self, across: Meters) -> Meters {
        let f = (across.value() - self.from) / STRIP;
        let base = f.floor();
        let at = |step: f64| crate::table::index(base + step).and_then(|i| self.off.get(i)).copied().unwrap_or(0.0);
        let [p, q, r, s] = [-1.0, 0.0, 1.0, 2.0].map(at);
        let t = f - base;
        let curve = q + 0.5 * t * (r - p + t * (2.0 * p - 5.0 * q + 4.0 * r - s + t * (3.0 * (q - r) + s - p)));
        Meters::new(self.turned + if curve.is_finite() { curve } else { 0.0 })
    }

    /// The deepest the face is worn below the lathe's last cut.
    #[must_use]
    pub fn hollow(&self) -> Meters {
        Meters::new(self.off.iter().copied().fold(0.0, f64::max))
    }

    /// The area worn off the section since the lathe's last cut.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        SquareMeters::new(self.off.iter().sum::<f64>() * STRIP)
    }

    /// Turns the wheel to its own profile again on a wheel lathe, `depth` smaller in radius all over; no less than its
    /// hollow, or the cut would leave some of it.
    pub fn turn(&mut self, depth: Meters) {
        self.turned += self.hollow().value().max(depth.value());
        self.off.clear();
    }

    /// The radius the lathe has taken off in all.
    #[must_use]
    pub const fn turned(&self) -> Meters {
        Meters::new(self.turned)
    }
}

impl Pair {
    /// The pair with its wheel worn by `depth` of radius at each distance out from the wheelset's middle.
    #[must_use]
    pub fn worn(&self, depth: impl Fn(Meters) -> Meters) -> Self {
        let off = |u: f64| depth(Meters::new(self.taping.value() + u)).value();
        let points = self.wheel.points().iter().map(|&[u, r]| [u, r - off(u)]).collect();
        Self { wheel: Section::through(points), ..self.clone() }
    }
}

/// `n` strips as an `f64`.
fn strips(n: usize) -> f64 {
    u32::try_from(n).map_or(0.0, f64::from)
}

#[cfg(test)]
mod tests;
