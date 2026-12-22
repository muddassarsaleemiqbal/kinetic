//! A field 24 m by 8 m under 150 mm of snow at 100 kg/m³, a lane 3.5 m wide cleared to its ground, and a wind of 15 m/s at
//! −10 °C, which carries 18.70 g/(m·s) (`kn_weather_surface::drift`'s test): 1.122 kg for each metre of lane in a minute.

use kn_terrain::Weather;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};

use super::*;

const FIELD: [i64; 2] = [192, 64];
const LANE: [i64; 2] = [80, 108];

/// The field with the lane along its short side, or along its long one.
fn field(along_wind: bool) -> Terrain {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 25_000)])));
    let mut commits = Vec::new();
    for (sub, (x, z)) in (0u32..).zip((0..FIELD[0] / 32).flat_map(|x| (0..FIELD[1] / 32).map(move |z| (x, z)))) {
        let cell = CellPos::new(x * 32 + 16, z * 32 + 16);
        commits.push(kn_terrain::Commit { body: 0, sub, edit: kn_terrain::Edit::Bank { cell, units: 0 } });
    }
    let _ = terrain.step(commits, &Weather::default(), Seconds::new(1.0 / 240.0));
    let snow = cover_of(15.0, 100.0);
    terrain.lay_weather(|key, patch| {
        let o = key.origin();
        for (x, z) in (0..32).flat_map(|x| (0..32).map(move |z| (o.x + x, o.z + z))) {
            let across = if along_wind { z - 18 } else { x - LANE[0] };
            let cleared = (0..LANE[1] - LANE[0]).contains(&across);
            patch.set_snow(CellPos::new(x, z), if cleared { SnowCover::default() } else { snow });
        }
    });
    terrain
}

/// The snow's mass over the cells whose places along x are in `x`, kg.
fn mass(terrain: &Terrain, x: [i64; 2]) -> f64 {
    let area = CELL.value() * CELL.value();
    let cells = (x[0]..x[1]).flat_map(|x| (0..FIELD[1]).map(move |z| CellPos::new(x, z)));
    cells.map(|c| terrain.world().snow(c).mass().value() * area).sum()
}

fn blown(terrain: &mut Terrain, wind: [f64; 2], minutes: u64) {
    let blow = Blow {
        wind: wind.map(MetersPerSecond::new),
        air: Kelvin::new(263.15).unwrap(),
        density: KilogramsPerCubicMeter::new(1.34),
        upwind: true,
    };
    for turn in 0..minutes {
        drift(terrain, &blow, EVERY, turn);
    }
}

/// In half an hour the lane across the wind catches what it carries, 33.7 kg a metre, but for the part of a
/// millimetre's fall still in the air each minute; in the end the snow in it stands on the
/// line falling one in thirty from its windward edge, to 5 mm; and at 7.9 m/s nothing moves.
#[test]
fn a_lane_across_the_wind_drifts_shut() {
    let mut terrain = field(false);
    let start = mass(&terrain, [0, FIELD[0]]);
    blown(&mut terrain, [7.9, 0.0], 60);
    assert!((mass(&terrain, [0, FIELD[0]]) - start).abs() < 1e-9);
    blown(&mut terrain, [15.0, 0.0], 30);
    let width = CELL.value() * 64.0;
    let caught = mass(&terrain, LANE) / width;
    println!("caught {caught:.2} kg/m");
    assert!((caught / 33.66 - 1.0).abs() < 0.03, "{caught}");
    blown(&mut terrain, [15.0, 0.0], 270);
    for x in (LANE[0]..LANE[1]).step_by(3) {
        let line = 150.0 - 1e3 * CELL.value() * real(x + 1 - LANE[0]) / RECOVERED;
        let depth = f64::from(terrain.world().snow(CellPos::new(x, 30)).mm);
        assert!((depth - line).abs() < 5.0, "{depth} mm for {line}");
    }
}

/// A lane along the wind stays open but for a cell's slip at its edges.
#[test]
fn a_lane_along_the_wind_stays_open() {
    let mut terrain = field(true);
    blown(&mut terrain, [15.0, 0.0], 60);
    let inside = (20..44).map(|z| terrain.world().snow(CellPos::new(100, z)).mm).max();
    assert_eq!(inside, Some(0));
}

/// A wind that slants across the cells moves as much over the same field, and what leaves the snow is what lands or blows
/// on: a lane at 30° to it catches what comes over its edge.
#[test]
fn a_slanting_wind_fills_it_too() {
    let mut terrain = field(false);
    let (s, c) = (0.5, 0.75_f64.sqrt());
    blown(&mut terrain, [15.0 * c, 15.0 * s], 30);
    let width = CELL.value() * 64.0;
    let caught = mass(&terrain, LANE) / width;
    println!("caught {caught:.2} kg/m");
    assert!((caught / (33.66 * c) - 1.0).abs() < 0.05, "{caught}");
}
