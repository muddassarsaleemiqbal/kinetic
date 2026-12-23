//! Cutting edges, bucket teeth and tines: Rabinowicz's abrasion (Rabinowicz 1995, *Friction and Wear of
//! Materials*, 2nd ed., ch. 7), dh = K · f_quartz · (F_n / (A_edge H)) · ds, with the soil's quartz and rock share
//! scaling the dimensionless coefficient. The worn depth rounds the tip from its sharp radius toward its blunt one,
//! which the terrain's tool model reads as a wider bearing footprint (`damage-wear-wear-faults.md` §2.8).

use kn_units::{Meters, Newtons, Pascals, SquareMeters};

/// One Brinell hardness number, in pascals (1 kgf/mm²).
const BRINELL: f64 = 9.806_65e6;

/// A cutting edge or tooth.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Edge {
    /// The edge's contact area with the soil.
    pub area: SquareMeters,
    /// Its indentation hardness.
    pub hardness: Pascals,
    /// The dimensionless abrasion coefficient, K, for pure quartz.
    pub abrasion: f64,
    /// The tip radius when sharp.
    pub sharp: Meters,
    /// The tip radius when fully blunt.
    pub blunt: Meters,
    /// The depth worn so far, in metres.
    worn: f64,
}

impl Edge {
    /// A sharp edge.
    #[must_use]
    pub const fn new(area: SquareMeters, hardness: Pascals, abrasion: f64, (sharp, blunt): (Meters, Meters)) -> Self {
        Self { area, hardness, abrasion, sharp, blunt, worn: 0.0 }
    }

    /// A Brinell hardness as a pressure.
    #[must_use]
    pub const fn brinell(number: f64) -> Pascals {
        Pascals::new(number * BRINELL)
    }

    /// Cuts `slide` through soil under a normal force, with the soil's quartz share, and gives the depth worn.
    pub fn cut(&mut self, normal: Newtons, slide: Meters, quartz: f64) -> Meters {
        let depth = self.abrasion * quartz.max(0.0) * normal.value().abs() * slide.value().abs()
            / (self.area.value() * self.hardness.value());
        self.worn += depth;
        Meters::new(depth)
    }

    /// Takes `depth` more off it at once: an edge as it comes back from so much work.
    pub fn lose(&mut self, depth: Meters) {
        self.worn += depth.value().max(0.0);
    }

    /// Fits a new edge or tooth of the same kind: a service insert swapped.
    pub fn renew(&mut self) {
        self.worn = 0.0;
    }

    /// The depth worn so far.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// The tip radius now: the sharp radius grown by the depth worn, up to the blunt one.
    #[must_use]
    pub fn tip(&self) -> Meters {
        Meters::new((self.sharp.value() + self.worn).min(self.blunt.value()))
    }
}
