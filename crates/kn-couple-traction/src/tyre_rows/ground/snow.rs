//! A tyre in the weather's snow cover (`terrain.md` §3.6): it packs the snow under its tread to a hard track of the same
//! mass, and pays the work of it as a drag, Bekker's (1956) with Wong's snow (2008, Table 2.3), `b k z^(n+1) / (n + 1)`, `z` how
//! much lower the packed snow lies. A tyre in its leader's track pays nothing. The tyre stands on the ground under the
//! track, not on the track's few centimetres.

use kn_math::DVec3;
use kn_terrain::{Edit, TRODDEN, cell_middle};
use kn_terrain_contact::PatchQuery;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_units::Meters;

/// The drag of the snow at `ahead` of a tread `tread` wide, its lanes laid along `right`, N.
pub(super) fn drag(ground: &Ground, (ahead, right): (DVec3, DVec3), tread: Meters) -> f64 {
    let law = SoilKind::Snow.params().sinkage;
    // The lanes stand where the track is packed: over cells whose centres lie under the tread (`super::press`'s query).
    let spread = tread.value().min((tread.value() - CELL.value()).max(0.0) / 0.75);
    let lane = |r: f64| {
        let p = ahead + right * (r * spread);
        let cover = ground.snow(CellPos::under(Meters::new(p.x), Meters::new(p.z)));
        if cover.mm == 0 {
            return 0.0;
        }
        let fall = (cover.depth() - cover.packed(TRODDEN).depth()).value();
        tread.value() * law.modulus(tread) * libm::pow(fall, law.n + 1.0) / (law.n + 1.0)
    };
    [-0.375, -0.125, 0.125, 0.375].map(lane).iter().sum::<f64>() / 4.0
}

/// The snow under `patch`, packed: an edit for each covered cell whose centre lies under the tread.
pub(super) fn pack(ground: &Ground, patch: &PatchQuery) -> Vec<Edit> {
    let at = DVec3::from_array(patch.centre.map(|c| c.value()));
    let (forward, right) = (DVec3::from_array(patch.forward), DVec3::from_array(patch.right));
    let (half, side) = (0.5 * patch.length.value(), 0.5 * patch.width.value());
    let reach = half + side;
    let under = |x: f64, z: f64| CellPos::under(Meters::new(x), Meters::new(z));
    let (lo, hi) = (under(at.x - reach, at.z - reach), under(at.x + reach, at.z + reach));
    let mut out = Vec::new();
    for z in lo.z..=hi.z {
        for x in lo.x..=hi.x {
            let cell = CellPos::new(x, z);
            let cover = ground.snow(cell);
            if cover.mm == 0 || cover.packed(TRODDEN) == cover {
                continue;
            }
            let c = cell_middle(cell) - at;
            if c.dot(forward).abs() <= half && c.dot(right).abs() <= side {
                out.push(Edit::Pack { cell, density: TRODDEN });
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use kn_terrain::{Commit, Terrain, Weather};
    use kn_terrain_world::{MacroMap, SnowCover, Strata};
    use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeter, Seconds};

    use super::super::tests::rolled_over;
    use super::*;

    /// A light truck's tyre, 217 mm of tread, rolls over rock under 150 mm of snow at 100 kg/m³ (15 kg/m²) and leaves 27 mm at
    /// 550. By hand the snow falls 0.123 m and holds it back by `b k z^2.5 / 2.5` with `k = 6.5/b + 130 √(0.25/b)` kN/m^3.5 (Reece's
    /// width correction); the same tyre in its own track pays nothing.
    #[test]
    fn a_tyre_packs_the_snow_and_pays_for_it_once() {
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
        let cells = (0u32..).zip([(-16, 0), (16, 0), (48, 0), (-16, 16), (16, 16), (48, 16)]);
        let made =
            cells.map(|(sub, (x, z))| Commit { body: 0, sub, edit: Edit::Bank { cell: CellPos::new(x, z), units: 0 } });
        let _ = terrain.step(made.collect(), &Weather::default(), Seconds::new(1.0 / 240.0));
        let fresh = SnowCover::new(KilogramsPerSquareMeter::new(15.0), KilogramsPerCubicMeter::new(100.0));
        terrain.lay_weather(|key, patch| {
            let o = key.origin();
            (0..32).for_each(|x| (0..32).for_each(|z| patch.set_snow(CellPos::new(o.x + x, o.z + z), fresh)));
        });
        let (_, drag, tyre, ..) = rolled_over(3.5, 720, &mut terrain);
        let b = tyre.tyre().size().tread.value();
        let want = b * (6.5e3 / b + 130.0e3 * libm::sqrt(0.25 / b)) * libm::pow(0.123, 2.5) / 2.5;
        println!("{drag:.1} N for {want:.1} N, tread {b:.3} m");
        assert!((drag / want - 1.0).abs() < 0.02, "{drag} against {want}");
        let track = terrain.world().snow(CellPos::new(4, 4));
        assert_eq!((track.mm, terrain.world().snow(CellPos::new(4, 12)).mm), (27, 150));
        let (_, again, ..) = rolled_over(3.5, 600, &mut terrain);
        assert!(again < 0.01 * want, "{again}");
    }
}
