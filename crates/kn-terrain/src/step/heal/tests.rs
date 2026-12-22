//! Ruts of the same shape on several soils under the same rain, and what does not heal.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, Depths, MacroMap, PatchKey, Strata};
use kn_units::{Kelvin, KilogramsPerSquareMeter, Pascals, Seconds};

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

/// Three hard freezes and thaws of a wet sandy loam against three spells of the same weather without frost: the rut is a
/// quarter shallower or more and its floor remembers less than half the pressure; gravel's rut stays, and so does one under
/// frost that has not thawed.
#[test]
fn a_winter_slumps_a_rut_and_loosens_its_floor() {
    let winter = |kind: SoilKind, spells: &[f64]| {
        let mut ground = rutted(kind, 750);
        let cell = CellPos::new(15, 16);
        let press = Edit::Press { cell, floor: -751, pressure: Pascals::new(1e5), berms: [cell; 2], right: 0 };
        let dt = Seconds::new(1.0 / 240.0);
        let _ = ground.step(vec![Commit { body: 1, sub: 0, edit: press }], &Weather::default(), dt);
        ground.lay_weather(|key, patch| {
            for cell in cells(key) {
                patch.set_ground(cell, 191, Depths::default());
            }
        });
        let start = depth(&ground);
        for &skin in spells {
            let weather = Weather { skin: Kelvin::new(skin), ..Weather::default() };
            // A tick, one step in 240, stands for 240 steps of 90 s: six hours, and each spell is two of them.
            for _ in 0..480 {
                let _ = ground.step(Vec::new(), &weather, Seconds::new(90.0));
            }
        }
        (depth(&ground) / start, ground.world().preconsolidation(cell).value())
    };
    let (frosts, mild) = ([263.15, 283.15].repeat(3), [283.15; 6]);
    let (left, holds) = winter(SoilKind::Loam, &frosts);
    let (same, held) = winter(SoilKind::Loam, &mild);
    println!("{left} {holds} {same} {held}");
    assert!((0.45..0.75).contains(&left) && holds < 0.5 * held && same == 1.0, "{left} {holds} {same} {held}");
    assert_eq!(winter(SoilKind::Gravel, &frosts).0, 1.0);
    assert_eq!(winter(SoilKind::Loam, &[263.15]).0, 1.0);
}

fn cells(key: PatchKey) -> impl Iterator<Item = CellPos> {
    let o = key.origin();
    (0..32).flat_map(move |z| (0..32).map(move |x| CellPos::new(o.x + x, o.z + z)))
}
