//! The wind on a tree's crown: drag on its frontal area, which folds together as the wind rises, by a fifth up to 10 m/s and by
//! three fifths from 20 m/s on, as conifers' crowns did in a wind tunnel (Raymer 1962; Walshe and Fraser 1963; the HWIND model's
//! rule between them; Rudnicki, Mitchell and Novak 2004 measured 36 to 54 % at 20 m/s).

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, SquareMeters};

use crate::Stem;

/// The winds a crown starts and ends folding between, m/s, and what is left of it at each.
const FOLDS: [f64; 2] = [10.0, 20.0];
const LEFT: [f64; 2] = [0.8, 0.4];

/// A crown.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Crown {
    /// Its frontal area in still air.
    pub area: SquareMeters,
    /// How high its area's middle stands over the ground, where the wind's push comes in.
    pub middle: Meters,
    /// Its drag coefficient.
    pub drag: f64,
}

impl Crown {
    /// The crown of the tree on `stem`: a cone's outline or an ellipse.
    #[must_use]
    pub fn of(stem: &Stem) -> Self {
        let (wood, tall) = (stem.species.wood(), stem.height.value());
        let (long, wide) = (wood.crown[0] * tall, wood.spread * stem.breast().value());
        let (share, up) = if wood.cone { (0.5, 1.0 / 3.0) } else { (0.25 * core::f64::consts::PI, 0.5) };
        Self {
            area: SquareMeters::new(share * long * wide),
            middle: Meters::new(tall - long * (1.0 - up)),
            drag: wood.drag,
        }
    }

    /// The share of its area left in a wind of `speed`.
    #[must_use]
    pub fn left(speed: MetersPerSecond) -> f64 {
        let along = det::clamp((speed.value().abs() - FOLDS[0]) / (FOLDS[1] - FOLDS[0]), 0.0, 1.0);
        LEFT[0] + (LEFT[1] - LEFT[0]) * along
    }

    /// The push of air of `density` that blows on it at `speed`.
    #[must_use]
    pub fn push(&self, density: KilogramsPerCubicMeter, speed: MetersPerSecond) -> Newtons {
        let v = speed.value();
        Newtons::new(0.5 * density.value() * self.drag * self.area.value() * Self::left(speed) * v * v.abs())
    }
}
