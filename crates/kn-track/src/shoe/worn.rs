//! The grousers' wear (`tracks.md` §4.2): the bars that bite the ground are ground down by it as the shoes slip.
//!
//! Rabinowicz's abrasion, `dh = K f F ds / (A H)`, as a digging tooth's (`kn-wear`'s edges; Rabinowicz, *Friction and Wear of Materials*, 2nd ed.,
//! 1995, ch. 7), `f` the share of the ground's grains that wear steel ([`kn_terrain_soil::grit`]) and `F ds` what the shoes on the ground
//! bear times what they slip. Every shoe of the chain takes its turn there, so `A` is the tips of all of them.
//!
//! What is lost is the grousers' height: their side walls' shear ([`super::Plate::strength`]) and the depth of soil the shoes push aside in a
//! turn go with it, until the plate is bare.

use kn_units::{Meters, Pascals};

use super::Plate;

/// A chain's grousers.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grousers {
    /// How long the chain is.
    pub chain: Meters,
    /// How thick the bars of one shoe are at their tips, all together, along the track.
    pub tip: Meters,
    /// Their steel's hardness.
    pub hardness: Pascals,
    /// The abrasion coefficient `K` for pure quartz.
    pub abrasion: f64,
}

impl Grousers {
    /// The height that `work`, N·m, the ground's push on the shoes times how far they slip under it, takes off the bars of shoes of `plate` on
    /// ground whose grit is `grit`.
    #[must_use]
    pub fn loss(&self, plate: &Plate, work: f64, grit: f64) -> Meters {
        let shoes = self.chain.value() / plate.pitch.value();
        let tips = shoes * plate.width.value() * self.tip.value();
        let taken = self.abrasion * grit.max(0.0) * work.max(0.0) / (tips * self.hardness.value());
        Meters::new(if taken.is_finite() { taken } else { 0.0 })
    }
}
