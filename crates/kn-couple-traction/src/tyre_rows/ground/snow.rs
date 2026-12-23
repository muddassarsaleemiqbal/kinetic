//! A tyre in the weather's snow cover (`terrain.md` §3.6): it packs the snow under its tread to a hard track of the same
//! mass, and pays the work of it as a drag, Bekker's (1956) with Wong's snow (2008, Table 2.3), `b k z^(n+1) / (n + 1)`, `z` how
//! much lower the packed snow lies. A tyre in its leader's track pays nothing. The tyre stands on the ground under the
//! track, not on the track's few centimetres.
//!
//! Its sliding warms the packed snow until the top of it melts and freezes again as ice: 80 kJ of friction on a square
//! metre ([`GLAZES`]) leaves `1/e` of it still snow. A locked wheel puts that down in about eleven passes and a spinning one in a
//! second, while one that rolls freely needs hundreds.

use kn_math::DVec3;
use kn_terrain::{Edit, TRODDEN, cell_middle, snow_ahead};
use kn_terrain_contact::PatchQuery;
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_units::{Meters, Seconds};

use super::super::wheel::State;

/// The friction's work that polishes `1 − 1/e` of packed snow to ice, J/m²: 0.26 mm of it melted. An estimate, with this to
/// check it: where cars without studs had driven, braked and set off 642 times on a test track at 0 °C, its packed snow
/// held 22 to 23 % less than where all had studs (M. Malmivuo and J. Luoma, *Eur. Transp. Res. Rev.* 9:2, 2017). A car's two wheels a side at
/// 1 % of slip and a tenth of their load in grip put down 26 kJ/m² in as many passes, which takes 18 % off snow's 0.40 here.
/// Snow well below freezing polishes slower; that is not told.
const GLAZES: f64 = 80e3;

/// How far the step's sliding polishes the snow under `patch`, as an exponent.
pub(super) fn polished(state: &State, patch: &PatchQuery, step: Seconds) -> f64 {
    let work = state.force[0].hypot(state.force[1]) * state.slip * step.value();
    let area = (patch.length.value() * patch.width.value()).max(CELL.value() * CELL.value());
    work / (area * GLAZES)
}

/// The steps of 255 `owed` comes to on snow `glazed` that far already, taken off it: less than a whole one waits, so a rolling
/// tyre's passes add up over the cells of its track.
pub(super) fn due(owed: &mut f64, glazed: f64) -> u8 {
    let left = 255.0 * (1.0 - glazed);
    if left < 1.0 {
        *owed = 0.0;
        return 0;
    }
    let mut steps = 0_u8;
    for bit in (0..8).rev() {
        let next = steps | (1 << bit);
        if f64::from(next) <= left * *owed {
            steps = next;
        }
    }
    *owed -= f64::from(steps) / left;
    steps
}

/// The drag of the snow at `ahead` of a tread `tread` wide, its lanes laid along `right`, N.
pub(super) fn drag(ground: &Ground, (ahead, right): (DVec3, DVec3), tread: Meters) -> f64 {
    // The lanes stand where the track is packed: over cells whose centres lie under the tread (`super::press`'s query).
    let spread = tread.value().min((tread.value() - CELL.value()).max(0.0) / 0.75);
    let lane = |r: f64| {
        let p = ahead + right * (r * spread);
        CellPos::under(Meters::new(p.x), Meters::new(p.z))
    };
    snow_ahead(ground, [-0.375, -0.125, 0.125, 0.375].map(lane), tread).value()
}

/// The snow under `patch`, packed and polished by `glaze` steps more: an edit for each covered cell whose centre lies under the
/// tread.
pub(super) fn pack(ground: &Ground, patch: &PatchQuery, glaze: u8) -> Vec<Edit> {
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
            if cover.mm == 0 || (glaze == 0 && cover.packed(TRODDEN) == cover) {
                continue;
            }
            let c = cell_middle(cell) - at;
            if c.dot(forward).abs() <= half && c.dot(right).abs() <= side {
                out.push(Edit::Pack { cell, density: TRODDEN, glaze });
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

    use super::super::tests::{LOAD, drawn, rolled_over};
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

    /// The same tyre at 1 m/s over trodden snow, its engine turning it 2 m/s faster than it rolls: 2 m of tread pass over
    /// each metre with the friction `F` it slides with, 0.8 to 1 of an all-season tyre's 0.35 on snow of its load, `2 F / b` on a square metre, and `1 − e^(−2 F / b G)`
    /// of the snow is ice behind it.
    /// Rolled freely over the snow it leaves hardly any.
    #[test]
    fn a_spinning_tyre_polishes_the_snow() {
        let glazed = |spins: bool| {
            let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
            let made = (0u32..).zip([-16, 16, 48]).map(|(sub, x)| {
                let edit = Edit::Bank { cell: CellPos::new(x, 0), units: 0 };
                Commit { body: 0, sub, edit }
            });
            let _ = terrain.step(made.collect(), &Weather::default(), Seconds::new(1.0 / 240.0));
            let trodden = SnowCover::new(KilogramsPerSquareMeter::new(15.0), TRODDEN);
            terrain.lay_weather(|key, patch| {
                let o = key.origin();
                (0..32).for_each(|x| (0..32).for_each(|z| patch.set_snow(CellPos::new(o.x + x, o.z + z), trodden)));
            });
            let (_, _, tyre, ..) = drawn(3.5, (1.0, spins.then_some(3.0 / 0.4), false), 960, &mut terrain);
            let lane = (16..24).map(|x| terrain.world().snow(CellPos::new(x, 4)).polished()).sum::<f64>() / 8.0;
            (lane, tyre)
        };
        let (ice, tyre) = glazed(true);
        let b = tyre.tyre().size().tread.value();
        let slid = 3.0 / 0.4 * tyre.tyre().size().free.value() - 1.0;
        let held = tyre.tyre().state.force[0].abs();
        assert!((0.8..1.0).contains(&(held / (0.35 * LOAD))), "{held} N");
        let want = 1.0 - libm::exp(-held * slid / (b * GLAZES));
        println!("{ice:.3} of it ice for {want:.3}, slid {slid:.2}");
        assert!((ice / want - 1.0).abs() < 0.1, "{ice} against {want}");
        assert!(glazed(false).0 < 0.02);
    }
}
