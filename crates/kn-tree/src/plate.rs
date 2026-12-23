//! The plate of roots and soil that a tree turns up with it as it goes over, and the hole that leaves: a bowl round its foot, half an ellipsoid.
//!
//! **How wide:** birches 19.8 cm at breast height brought up 2.12 m across on mineral soil and 20.4 cm ones 2.97 m on deep peat (Krišāns and others, *Sustainability*
//! 14(12):7332, 2022); 22.2 cm ones 2.10 m on dry soil and 22.4 cm ones 2.96 m on wet (Samariks and others, *Forests* 12(1):20, 2021, by their
//! radii): 4.9 stem widths to either side on drained soil, 6.6 on soaked, 7.3 on peat, and peaty soil between them. **How deep:** what the tree roots to; theirs were 0.52 to 0.74 m. The
//! bowls so are 1.28 and 2.51 m³ of soil where Samariks's were 1.28 and 2.40.

use kn_math::det;
use kn_units::{CubicMeters, Meters};

use crate::Bed;

/// How far it reaches over the stem's width, on drained and soaked soil and on peat.
const DRAINED: f64 = 4.9;
const SOAKED: f64 = 6.6;
const PEAT: f64 = 7.3;

/// A root plate.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plate {
    /// How far from the foot it reaches.
    pub reach: Meters,
    /// How deep under the foot.
    pub deep: Meters,
}

impl Plate {
    /// The plate of a tree `breast` wide at breast height that roots `deep` in `bed`, `soaked` as [`crate::Roots::new`] has it.
    #[must_use]
    pub fn new(breast: Meters, bed: Bed, deep: Meters, soaked: f64) -> Self {
        let times = match bed {
            Bed::Mineral => DRAINED + (SOAKED - DRAINED) * det::clamp(soaked, 0.0, 1.0),
            Bed::Peaty => 0.5 * (SOAKED + PEAT),
            Bed::Peat => PEAT,
        };
        Self { reach: breast * times, deep }
    }

    /// How deep the bowl is `off` from its foot.
    #[must_use]
    pub fn bowl(&self, off: Meters) -> Meters {
        let share = off.value() / det::max(self.reach.value(), 1e-9);
        self.deep * det::sqrt(det::max(1.0 - share * share, 0.0))
    }

    /// Its volume.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        let r = self.reach.value();
        CubicMeters::new(2.0 / 3.0 * core::f64::consts::PI * r * r * self.deep.value())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plate_is_as_big_as_those_pulled_up() {
        let plate = |breast: f64, bed, deep: f64, soaked| {
            Plate::new(Meters::new(breast), bed, Meters::new(deep), soaked).volume().value()
        };
        let [dry, wet] = [plate(0.222, Bed::Mineral, 0.52, 0.0), plate(0.224, Bed::Mineral, 0.52, 1.0)];
        assert!((dry / 1.28 - 1.0).abs() < 0.05 && (wet / 2.40 - 1.0).abs() < 0.05, "{dry} {wet}");
        // Krišāns's bowls were rounder than half an ellipsoid, by a quarter to a third.
        let [soil, peat] = [plate(0.198, Bed::Mineral, 0.71, 0.0), plate(0.204, Bed::Peat, 0.74, 0.0)];
        assert!((0.6..1.0).contains(&(soil / 2.17)) && (0.6..1.0).contains(&(peat / 4.50)), "{soil} {peat}");
        let p = Plate::new(Meters::new(0.2), Bed::Mineral, Meters::new(0.5), 0.0);
        assert!(p.bowl(Meters::ZERO) == p.deep && p.bowl(p.reach * 1.01) == Meters::ZERO);
    }
}
