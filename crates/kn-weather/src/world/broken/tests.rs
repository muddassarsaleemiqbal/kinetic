use kn_math::det;
use kn_weather_synoptic::climate::DAY;
use kn_weather_synoptic::{Ground, Settings};

use super::*;
use crate::Globe;

fn world() -> WeatherWorld {
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    WeatherWorld::new(Settings::default(), Globe::default(), 32, Meters::new(4_000.0), vec![ground; 1024])
}

/// A deck's ranks over 400 km by 400 km are spread evenly from 0 to 1: a cover of a tenth, a half or nine tenths covers that share of
/// the land, to 0.03.
#[test]
fn a_cover_covers_its_share_of_the_land() {
    let count = 200_u32;
    for deck in 0..3 {
        let mut ranks = Vec::new();
        for i in 0..count {
            for j in 0..count {
                ranks.push(rank(7, deck, (2_000.0 * f64::from(i), 2_000.0 * f64::from(j))));
            }
        }
        for cover in [0.1, 0.5, 0.9] {
            let under = ranks.iter().filter(|r| **r < cover).count();
            let share = f64::from(u32::try_from(under).unwrap()) / f64::from(count * count);
            assert!((share - cover).abs() < 0.03, "deck {deck}: {share} of {cover}");
        }
    }
}

/// Under broken cloud the sun comes and goes: along 100 km of one row of cells the beam is now the clear sky's through a gap, now
/// a cloud's few parts in a hundred of it, and its mean the grid's own, to 5 % of the clear beam.
#[test]
fn the_sun_comes_and_goes_and_its_mean_is_the_grids() {
    let mut world = world();
    let noon = Seconds::new(0.5 * DAY);
    world.skip(noon, 1);
    // One weather over the whole map, half of it under low cloud.
    let mut cells = world.grid.cells().to_vec();
    let mut one = cells[0];
    one.cloud = [0.5, 0.0, 0.0];
    cells.fill(one);
    assert!(world.grid.set_cells(cells));
    let (mut sum, mut mean, mut most, mut least) = (0.0, 0.0, 0.0_f64, f64::MAX);
    let n = 60_u32;
    for i in 0..n {
        for j in 0..n {
            let at = [i, j].map(|k| Meters::new(2_000.0 + 2_000.0 * f64::from(k)));
            let direct = world.sunlit(noon, at[0], at[1], Meters::new(0.0)).unwrap().sunlight.direct.value();
            sum += direct;
            mean += world.light(noon, at[0], at[1], Meters::new(0.0)).unwrap().sunlight.direct.value();
            (most, least) = (most.max(direct), least.min(direct));
        }
    }
    let n = f64::from(n * n);
    assert!((sum - mean).abs() / n < 0.05 * most, "{} {}", sum / n, mean / n);
    assert!(least < 0.01 * most, "{least} {most}");
}

/// The clouds drift with the wind: what stood over one place stands, an hour later, over the place 1.8 times the wind's way on.
#[test]
fn the_clouds_go_with_the_wind() {
    let mut world = world();
    world.drifted = [0.0; 2];
    let now = |w: &WeatherWorld, at: (f64, f64)| {
        (0..40).map(|k| w.stands(0, (at.0 + 500.0 * f64::from(k), at.1), 0.5)).collect::<Vec<_>>()
    };
    let before = now(&world, (10_000.0, 20_000.0));
    assert!(before.contains(&true) && before.contains(&false), "{before:?}");
    world.drifted = [36_000.0, -18_000.0];
    assert_eq!(now(&world, (10_000.0 + 1.8 * 36_000.0, 20_000.0 - 1.8 * 18_000.0)), before);
    let middle = Meters::new(64_000.0);
    let wind = world.weather(middle, middle).unwrap().wind;
    world.drift(Seconds::new(10.0));
    assert!((world.drifted[0] - 36_000.0 - 10.0 * wind.east.value()).abs() < 1e-9);
    assert!(det::hypot(wind.east.value(), wind.north.value()) > 0.0);
}

/// Table 26.1 of the same handbook: 0.841 344 7 under one standard deviation, 0.022 750 1 under minus two.
#[test]
fn a_normal_variables_ranks() {
    assert!((normal_rank(1.0) - 0.841_344_7).abs() < 2e-7);
    assert!((normal_rank(-2.0) - 0.022_750_1).abs() < 2e-7);
    assert!((normal_rank(0.0) - 0.5).abs() < 2e-7);
}
