//! What the snow cover ahead of a contact costs to press down (`terrain.md` §3.6): the work of treading it to
//! [`TRODDEN`], Bekker's (1956) with Wong's snow (2008, Table 2.3), `b k z^(n+1) / (n + 1)` for a contact `b` wide, `z` how much
//! lower the trodden snow lies. Snow already trodden costs nothing, so a contact in its leader's track pays nothing.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, World};
use kn_units::{Meters, Newtons};

use crate::step::TRODDEN;

/// The drag of the snow on the cells `ahead` of a contact `width` wide: the mean of theirs.
#[must_use]
pub fn snow_ahead(world: &World, ahead: [CellPos; 4], width: Meters) -> Newtons {
    let law = SoilKind::Snow.params().sinkage;
    let each = |cell: CellPos| {
        let cover = world.snow(cell);
        if cover.mm == 0 {
            return 0.0;
        }
        let fall = (cover.depth() - cover.packed(TRODDEN).depth()).value();
        law.modulus(width) * libm::pow(fall, law.n + 1.0) / (law.n + 1.0)
    };
    Newtons::new(width.value() * ahead.map(each).iter().sum::<f64>() / 4.0)
}
