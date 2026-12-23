//! A river found on a map, a storm's flood down it, and what a ford holds before and after.

use super::*;
use kn_math::DVec3;
use kn_water_surface::{Plain, Station, Tide, Water, WaterKind, WaterQuery, sample_water};

/// A valley running south to the sea: its floor falls along the middle column, its sides rise 100 m a cell.
fn valley(size: usize) -> Vec<Ground> {
    let real = |n: usize| f64::from(u32::try_from(n).unwrap());
    let cell = |index: usize| {
        let (row, column) = (index / size, index % size);
        let side = (real(column) - real(size / 2)).abs();
        let coast = if row == 0 { -1.0 } else { 1000.0 };
        Ground { height: Meters::new(100.0 * side + 10.0 * real(row)), coast: Meters::new(coast) }
    };
    (0..size * size).map(cell).collect()
}

/// A stream 12 m wide with 1.5 m banks, over land that rises 1 in 50.
fn stream() -> Reach {
    let station = |n: u32| {
        let down = f64::from(n);
        let bed = Meters::new(20.0 - 2.0 * down);
        Station { at: [500.0 * down, 0.0], width: Meters::new(12.0), bed, surface: bed }
    };
    let plain = Plain { banks: Meters::new(1.5), rise: 0.02, roughness: 0.05 };
    Reach { stations: (0..5).map(station).collect(), roughness: 0.035, slope: 0.004, plain: Some(plain) }
}

/// All the valley above a row drains through its middle cell, and none of what lies below it; a cell on a side is the
/// top of its own.
#[test]
fn a_catchment_is_the_land_whose_water_comes_there() {
    let size = 9;
    let land = valley(size);
    let mouth = 3 * size + size / 2;
    let above = Catchment::draining(&land, size, mouth);
    assert!(above.cells().contains(&mouth) && above.cells().iter().all(|&c| c / size >= 3), "{above:?}");
    // Every cell of the rows above, and the third row's own two sides.
    assert!(above.cells().len() >= size * (size - 4), "{}", above.cells().len());
    let side = Catchment::draining(&land, size, 3 * size + size - 1);
    assert_eq!(side.cells().len(), 1);
}

/// A 12 h storm of 10 mm/h on 60 km²: the river runs from 2 m³/s to over 70, its crest hours after the rain began and
/// no sooner than it ended, over its banks and onto the land beside it, which is dry again three days later; and the
/// land and the reach hold just what fell less what ran out.
#[test]
fn a_storm_raises_the_river_and_floods_its_banks() {
    let basin = Basin::new(SquareMeters::new(60e6));
    let mut river = River::fed(Catchment { cells: vec![0] }, basin, stream(), CubicMetersPerSecond::new(2.0));
    // Halfway down, where the bed is at 18 m: across the stream, and on the bank 14 m beyond it.
    let ask = |river: &River, z: f64| {
        let over = (z.abs() - 6.0).max(0.0);
        let ground = if over > 0.0 { 18.0 + 1.5 + 0.02 * over } else { 18.0 };
        let (tide, rivers) =
            (Tide { m2: (Meters::new(0.0), 0.0), s2: (Meters::new(0.0), 0.0) }, std::slice::from_ref(river.reach()));
        let water = Water {
            sea_level: Meters::new(0.0),
            tide,
            ocean: None,
            current: DVec3::ZERO,
            lakes: &[],
            coast: None,
            inlets: &[],
            rivers,
        };
        let query = WaterQuery {
            pos: DVec3::new(500.0, ground, z),
            ground_y: Meters::new(ground),
            rises: [0.0; 2],
            puddle: Meters::new(0.0),
        };
        sample_water(&water, &query, Seconds::new(0.0))
    };
    let (ford, field) = (ask(&river, 0.0), ask(&river, 20.0));
    assert!(ford.kind == WaterKind::River && field.kind != WaterKind::River);
    let minute = Seconds::new(60.0);
    let before = river.holds();
    let (mut kept, mut crest, mut at, mut deepest) = (0.0, 0.0, 0.0, 0.0_f64);
    for n in 0..4 * 1440_u32 {
        let hours = f64::from(n) / 60.0;
        let rain = if hours < 12.0 { 10.0 / 3600.0 } else { 0.0 };
        river.take(KilogramsPerSquareMeterSecond::new(rain), minute);
        kept += (rain * 60e6 / 1000.0 - river.leaves().value()) * 60.0;
        if river.leaves().value() > crest {
            (crest, at) = (river.leaves().value(), hours);
            deepest = (ask(&river, 20.0).depth.value()).max(deepest);
        }
    }
    assert!(crest > 70.0 && (12.0..13.0).contains(&at), "{crest} m³/s at {at} h");
    assert!(deepest > 0.05, "{deepest}");
    assert!((river.holds() - before - kept).abs() < 1.0, "{} against {kept}", river.holds() - before);
    assert!(ask(&river, 20.0).kind != WaterKind::River);
}

/// Ten days of the seed's own weather, stepped as a skip steps it: the river's flow rises and falls with the rain, and
/// all of it is the rain and melt that ran off its land.
#[test]
fn the_weathers_own_rain_runs_the_river() {
    let ground = Ground { height: Meters::new(200.0), coast: Meters::new(30_000.0) };
    let settings = kn_weather_synoptic::Settings::default();
    let globe = kn_weather::Globe::default();
    let mut weather = WeatherWorld::new(settings, globe, 8, Meters::new(16_000.0), vec![ground; 64]);
    let land = Catchment::within(&weather, |east, _| east.value() < 32_000.0);
    assert_eq!(land.cells().len(), 16);
    let mut river = River::new(&weather, land, stream(), CubicMetersPerSecond::new(20.0));
    let stretch = Seconds::new(600.0);
    let (before, mut kept) = (river.holds(), 0.0);
    let (mut least, mut most) = (f64::MAX, 0.0_f64);
    for n in 1..=1440_u32 {
        let now = Seconds::new(600.0 * f64::from(n));
        weather.skip(now, 1);
        let fell = river.catchment().runs_off(&weather, &weather.sky(now)).value();
        river.step(&weather, now, stretch);
        kept += (fell * river.catchment().area(&weather).value() / 1000.0 - river.leaves().value()) * 600.0;
        (least, most) = (least.min(river.leaves().value()), most.max(river.leaves().value()));
    }
    assert!((river.holds() - before - kept).abs() < 1e-6 * river.holds(), "{} against {kept}", river.holds() - before);
    assert!(most > 3.0 * least, "{least} to {most}");
}
