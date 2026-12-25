use kn_physics::Settings;
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

use super::super::tests::stepped;
use super::*;

/// Wet clay up to `x` = 6 m, a road's rock from there on, as level.
fn gate() -> Terrain {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 125_000)])).with_moisture(191);
    let road = map.add_strata(Strata::new(&[]));
    let mut tile = MacroTile::filled(MacroCell { base_moisture: 191, ..MacroCell::default() });
    for (i, j) in (3..128).flat_map(|i| (0..128).map(move |j| (i, j))) {
        tile.cell_mut(i, j).unwrap().strata = road;
    }
    map.set_tile(0, 0, tile);
    Terrain::new(map)
}

/// A light truck's tyre creeps out of a wet field: it takes clay with it, as its grooves fill, and leaves it on the road bit by bit, every tick of what it took off the field. There it lies in the wheel's track, and a tyre after it
/// has less grip.
#[test]
fn a_tyre_carries_clay_out_of_a_field_and_leaves_it_on_the_road() {
    let mut site = gate();
    let mut clods = Clods::new(77);
    let (mut most, mut full) = (0.0_f64, 0.0);
    let (.., tyre, _, _) =
        stepped(3.5, (4.0, None, false), (0.0, 1_200), &mut site, |_, tyre, terrain, mut commits| {
            commits.extend(clods.commits(tyre, terrain.world()));
            let _ = terrain.step(commits, &Weather::default(), Settings::default().step);
            for (id, mut soil) in terrain.take_cut() {
                assert!(clods.fill(id, &mut soil));
            }
            full = Clods::most(tyre).value();
            let holds = tyre.tyre().mud().packed() * full;
            assert!(
                (clods.carried().mass().value() - holds).abs() < 0.05 * full,
                "{} for {holds}",
                clods.carried().mass()
            );
            most = most.max(clods.carried().mass().value());
        });
    let world = site.world();
    let deep = |x: f64| {
        let cells =
            (0..4).map(|n| CellPos::under(Meters::new(x), Meters::new(0.5 + CELL.value() * (f64::from(n) - 1.5))));
        cells.map(|c| world.loose_deep(c).value()).sum::<f64>() / 4.0
    };
    let left = clods.carried().mass().value();
    println!(
        "{full:.1} kg when full, {most:.2} at the gate, {left:.2} at the end; {:.2}, {:.2} and {:.2} mm at 7, 12 and 18 m; grip {:.3}",
        deep(7.0) * 1e3,
        deep(12.0) * 1e3,
        deep(18.0) * 1e3,
        tyre.road_grip().unwrap_or(1.0)
    );
    assert!(most > 0.1 * full && left < 0.95 * most && deep(12.0) > 0.0 && deep(7.0) < 0.01);
    let (dug, mut lies) = (world.dug().unwrap(), world.total());
    assert!(lies.absorb(&mut clods.carried()));
    assert_eq!(dug.all(), lies.all());
}
