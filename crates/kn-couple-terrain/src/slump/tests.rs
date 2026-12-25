use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

use super::*;

const DT: Seconds = Seconds::new(1.0 / 240.0);
const FOOT: f64 = 40.0;

/// A clay bank 7 m high that falls 1.5 to 1 along x to the flat at 40 m, and the strip of it 14 m wide that may slip.
fn bank() -> (Terrain, Slump) {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 400_000)]));
    let mut tile = MacroTile::filled(MacroCell::default());
    for i in 0..128 {
        for j in 0..128 {
            let high = ((FOOT - 2.0 * f64::from(i32::try_from(i).unwrap())) / 1.5).clamp(0.0, 7.0);
            tile.cell_mut(i, j).unwrap().elevation_mm = format!("{:.0}", high * 1e3).parse().unwrap();
        }
    }
    map.set_tile(0, 0, tile);
    let soil = Holds { cohesion: 4_600.0, friction: 23.0_f64.to_radians().tan(), weight: 19_500.0 };
    let clay = Clay { soil, left: [0.3, 0.9], lets: MetersPerSecond::new(1e-7), pores: 0.05 };
    let strip = Strip {
        from: CellPos::new(48 * 8, 12 * 8),
        up: [-1, 0],
        long: 40 * 8,
        wide: 14 * 8,
        toes: [4.0, 9.0],
        heads: [18.0, 28.0],
        seeps: [8.0, 0.0],
    };
    (Terrain::new(map), Slump::new(7, clay, strip, Meters::new(0.0)))
}

/// Rain fills the ground behind it until it slips. Its head goes down by a man's height or so and its toe comes out over the flat, every tick of it, and it stops of itself.
#[test]
fn rain_brings_a_clay_bank_down_on_a_round_surface() {
    let (mut terrain, mut slump) = bank();
    let calm = Weather::default();
    let _ = slump.commits(terrain.world());
    let dry = slump.holds().unwrap();
    let mut hours = 0;
    while slump.going() == Going::Stands && hours < 2_000 {
        slump.rains(MetersPerSecond::new(0.05 / 86_400.0), Seconds::new(3_600.0));
        let _ = slump.commits(terrain.world());
        hours += 1;
    }
    let (circle, _) = slump.slips().unwrap();
    println!(
        "{dry:.2} dry, slips after {hours} h with {:.1} m of water at {:.3} on {circle:.1?}",
        slump.water,
        slump.holds().unwrap()
    );
    let before = slump.tops(terrain.world());
    let (mut time, mut most, mut last) = (0.0, 0.0_f64, Turn::default());
    while slump.going() != Going::Lies && time < 120.0 {
        slump.step(DT);
        let commits = slump.commits(terrain.world());
        let _ = terrain.step(commits, &calm, DT);
        for (id, mut soil) in terrain.take_cut() {
            assert!(slump.fill(id, &mut soil));
        }
        if let Some((_, turn)) = slump.slips() {
            last = turn;
            most = most.max(turn.rate * circle.radius);
            if time % 2.0 < DT.value() {
                println!(
                    "{time:.0} s: {:.1}°, {:.2} m/s, {:.1} t on the way",
                    turn.angle.to_degrees(),
                    turn.rate * circle.radius,
                    slump.carried().mass().value() / 1e3
                );
            }
        }
        time += DT.value();
    }
    let after = slump.tops(terrain.world());
    let by = |x: f64| between(&after, x) - between(&before, x);
    println!(
        "{time:.1} s, {most:.2} m/s: {:?}",
        (0..32).map(|n| format!("{:.2}", by(f64::from(n)))).collect::<Vec<_>>()
    );
    let head = by(circle.ends[1] - 1.0);
    assert!(dry > 1.05 && (20..1_500).contains(&hours) && slump.going() == Going::Lies && slump.carried().total() == 0);
    assert!((-3.5..-0.5).contains(&head) && by(circle.ends[0] + 1.0) > 0.2 && most < 3.0);
    // Its head has gone down as far as the clay on the circle has turned, but for the last twentieth of a second,
    // after which it lies: what each leaves of a unit is not lost, or it would be a millimetre and a half short.
    let at = circle.ends[1] - 1.0;
    let turned = last.lies(&circle, |x| between(&before, x), at) - between(&before, at);
    println!("its head {:.2} mm off where the turn has it", 1e3 * (head - turned));
    assert!((head - turned).abs() < 1e-3);
    // What was cut lies on it, to the last tick.
    assert_eq!(terrain.world().dug().unwrap().all(), terrain.world().total().all());
}

/// The rain that has not seeped out stands in the bank, and once as much does as comes down the water stands as high as Dupuit has it.
#[test]
fn the_water_in_the_bank_is_the_rain_that_fell_on_it() {
    let (terrain, mut slump) = bank();
    let long = slump.behind();
    let (rain, tops) = (0.01 / 86_400.0, slump.tops(terrain.world()));
    slump.clay.lets = MetersPerSecond::new(0.0);
    slump.rains(MetersPerSecond::new(rain), Seconds::new(10.0 * 86_400.0));
    // A tenth of a metre of rain, in the pores under its table.
    let stands = slump.section(&|x| between(&tops, x), |bank| {
        let of = |n: u32| (bank.table)(slump.strip.seeps[0] + long * (f64::from(n) + 0.5) / 1e4) - slump.strip.seeps[1];
        (0..10_000).map(of).sum::<f64>() / 1e4 * slump.clay.pores
    });
    assert!((stands - 0.1).abs() < 1e-5, "{stands} m stands of 0.1");
    slump.clay.lets = MetersPerSecond::new(1e-5);
    for _ in 0..24 * 400 {
        slump.rains(MetersPerSecond::new(rain), Seconds::new(3_600.0));
    }
    let steady = long * (rain / 1e-5).sqrt();
    assert!((slump.water / steady - 1.0).abs() < 1e-3, "{} of {steady}", slump.water);
}
