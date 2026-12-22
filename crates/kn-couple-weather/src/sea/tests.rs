use super::*;
use kn_weather_synoptic::{Calendar, Ground, Settings, SynopticDriver};

/// Six hours of 20 m/s over open water, in minutes: `u*` = 0.849 m/s, so the coastal manual's
/// `5.23·10⁻³ (g t / u*)^(3/2) u*² / g` is 47.9 km, which JONSWAP makes 2.62 m of significant height; the ocean built from it
/// carries that height within 5 % (its spectrum is cut at 256 m waves and at its grids' ends).
#[test]
fn six_hours_of_a_gale_raise_the_sea_of_its_duration() {
    let mut sea = WindSea::calm();
    let wind = DVec3::new(0.0, 0.0, 20.0);
    for _ in 0..360 {
        sea.blow(wind, Meters::new(f64::INFINITY), Seconds::new(60.0));
    }
    let state = sea.state();
    assert!((state.fetch.value() / 47_894.0 - 1.0).abs() < 2e-3, "{} m", state.fetch.value());
    assert!((sea.height().value() - 2.622).abs() < 5e-3, "{} m", sea.height().value());
    assert!((state.heading.value() - core::f64::consts::FRAC_PI_2).abs() < 1e-3, "{}", state.heading.value());
    let ocean = kn_water_surface::Ocean::new(1, &state, None).significant_height().value();
    assert!((ocean / sea.height().value() - 1.0).abs() < 0.05, "{ocean} m");
}

/// Behind 10 km of water a steady 20 m/s stops at that fetch's sea, 1.10 m by JONSWAP's `α` and `ω_p`, however long it blows; when the wind falls to 5 m/s the waves it left run out past in hours, each no higher than the last, down to
/// that wind's 0.32 m.
#[test]
fn a_short_fetch_holds_the_sea_and_a_falling_wind_lets_it_go() {
    let (mut sea, upwind) = (WindSea::calm(), Meters::new(10_000.0));
    for _ in 0..24 * 60 {
        sea.blow(DVec3::X * 20.0, upwind, Seconds::new(60.0));
    }
    assert!((sea.height().value() - 1.0963).abs() < 1e-3, "{} m", sea.height().value());
    let mut last = sea.height().value();
    for _ in 0..12 * 60 {
        sea.blow(DVec3::X * 5.0, upwind, Seconds::new(60.0));
        let now = sea.height().value();
        assert!(now <= last + 1e-12, "{last} then {now} m");
        last = now;
    }
    assert!((last - 0.3207).abs() < 0.01, "{last} m");
}

/// A strait 8 km across between two 4 km shores, the map 16 km of 500 m cells: in its middle an east wind has blown over
/// the 4 km to the eastern shore, a north wind over open sea without end.
#[test]
fn the_fetch_runs_upwind_to_the_shore_or_out_to_sea() {
    let inland = |column: u32| if (8..24).contains(&column) { -1.0 } else { 1.0 };
    let grounds = (0..32 * 32u32)
        .map(|i| Ground { height: Meters::new(0.0), coast: Meters::new(1_000.0 * inland(i % 32)) })
        .collect();
    let settings = Settings { seed: 1, calendar: Calendar::default(), mild: true, world: Meters::new(16_000.0) };
    let driver = SynopticDriver::with_systems(settings, Vec::new());
    let grid = Grid::new(32, Meters::new(500.0), grounds, &driver);
    let middle = (Meters::new(8_000.0), Meters::new(8_000.0));
    // An east wind blows toward −x, a north wind toward +z.
    assert!((fetch(&grid, middle, -DVec3::X).value() - 4_000.0).abs() < 1.0);
    assert!(fetch(&grid, middle, DVec3::Z).value().is_infinite());
}
