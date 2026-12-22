//! Ruts of the same shape on several soils under the same rain, and what does not heal.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, PatchKey, Strata};
use kn_units::KilogramsPerSquareMeter;

use crate::{Commit, Edit, Terrain, Weather};

/// Units in a metre.
const PER_METER: i64 = 25_000;

/// Flat ground of `kind` with a rut `deep` units deep and two cells wide along z, cut (its soil taken away) through the
/// middle of patch 0.
fn rutted(kind: SoilKind, deep: i32) -> Terrain {
    let mut ground = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)])));
    let cells = (-8..41).flat_map(|z| [15, 16].map(|x| CellPos::new(x, z)));
    let cut = |(n, cell): (u32, CellPos)| Commit { body: 1, sub: n, edit: Edit::Bank { cell, units: -deep } };
    let commits = (0..).zip(cells).map(cut).collect();
    let _ = ground.step(commits, &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
    ground
}

/// The rut's depth under the ground half a metre beside it, m, halfway along the patch.
fn depth(ground: &Terrain) -> f64 {
    let at = |x: i64| ground.world().surface(CellPos::new(x, 16));
    0.5 * (at(11) + at(20)) - 0.5 * (at(15) + at(16))
}

fn rain(ground: &mut Terrain, mm: f64) {
    ground.heal(PatchKey::of(CellPos::new(0, 0)), KilogramsPerSquareMeter::new(mm));
}

/// A rut 3 cm deep in sandy loam after its own `b` of rain, 215 mm over some weeks, is down to about 1/e; sand's is
/// shallower still, gravel's as it was; and the soil on the ground and dug from it stays the same to the tick.
#[test]
fn a_shallow_rut_fades_as_the_rain_adds_up() {
    let left = |kind: SoilKind| {
        let mut ground = rutted(kind, 750);
        let start = depth(&ground);
        for _ in 0..43 {
            rain(&mut ground, 5.0);
        }
        assert_eq!(ground.world().total().total(), ground.world().dug().unwrap().total() - cut_away(kind));
        depth(&ground) / start
    };
    let (loam, sand, gravel) = (left(SoilKind::Loam), left(SoilKind::Sand), left(SoilKind::Gravel));
    assert!((0.2..0.5).contains(&loam), "{loam}");
    assert!(sand < loam && gravel == 1.0, "{sand}, {gravel}");
}

/// The ticks the rut's cut took away with it.
fn cut_away(kind: SoilKind) -> u64 {
    rutted(kind, 750).world().dug().unwrap().total()
}

/// Rain at once or a little at a time comes to the same, to a tenth: a patch come back to after weeks catches up.
#[test]
fn a_patch_catches_up_on_the_rain_it_missed() {
    let (mut often, mut once) = (rutted(SoilKind::Loam, 750), rutted(SoilKind::Loam, 750));
    for _ in 0..40 {
        rain(&mut often, 5.0);
    }
    rain(&mut once, 200.0);
    let (a, b) = (depth(&often), depth(&once));
    assert!((a / b - 1.0).abs() < 0.1, "{a} {b}");
}

/// A rut 8 cm deep and the ground of a hillside stay as they are, whatever falls.
#[test]
fn deep_ruts_and_hillsides_stay() {
    let mut deep = rutted(SoilKind::Loam, 2000);
    let before = depth(&deep);
    rain(&mut deep, 500.0);
    assert!((depth(&deep) - before).abs() < 1e-9);
    // A slope of 1 in 5, cell by cell, over the patch and round it.
    let mut hill = rutted(SoilKind::Loam, 0);
    let cells = (-9..42).flat_map(|z| (-9..42).map(move |x| CellPos::new(x, z)));
    let slope = |(n, cell): (u32, CellPos)| {
        let units = i32::try_from(-625 * (cell.x + 9)).unwrap();
        Commit { body: 1, sub: n, edit: Edit::Bank { cell, units } }
    };
    let _ = hill.step((0..).zip(cells).map(slope).collect(), &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
    let total = hill.world().total();
    rain(&mut hill, 500.0);
    assert_eq!(hill.world().total(), total);
}
