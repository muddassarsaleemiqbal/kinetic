//! WTH-01 to WTH-05 against their hand values (`weather-synoptic.md` §7.1).

use kn_units::{
    JoulesPerKilogram, Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals,
    PascalsPerMeter, Radians, Seconds,
};
use kn_weather_radiation::moist::{dew_point, vapour};

use crate::moisture::{condensation, espy};
use crate::orographic::{flow, rain};
use crate::phase::classify;
use crate::visibility::{CLEAN_AIR, fog, haze, rain as in_rain, range};
use crate::wind::{coriolis, geostrophic, surface};
use crate::{Calendar, Climate, Gradient, Inflow, Land, Level, PrecipKind, Wind};

fn celsius(value: f64) -> Kelvin {
    Kelvin::from_celsius(value).unwrap()
}

fn per_hour(millimetres: f64) -> KilogramsPerSquareMeterSecond {
    KilogramsPerSquareMeterSecond::new(millimetres / 3_600.0)
}

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

/// WTH-01: at 50° N, f = 1.1172e-4 1/s; 2 hPa per 100 km falling to the north in air of 1.225 kg/m³ blows a
/// geostrophic 14.614 m/s toward the east, low on the left; over the sea the 10 m wind is 0.78 of it, 11.40 m/s,
/// backed 12° toward the low, so it blows toward 78°.
#[test]
fn wth_01_geostrophic_and_surface_wind() {
    let latitude = Radians::new(50.0_f64.to_radians());
    assert!(close(coriolis(latitude), 1.117_2e-4, 1e-4), "{}", coriolis(latitude));
    let gradient = Gradient { east: PascalsPerMeter::new(0.0), north: PascalsPerMeter::new(-0.002) };
    let aloft = geostrophic(gradient, KilogramsPerCubicMeter::new(1.225), latitude);
    assert!(close(aloft.speed().value(), 14.614, 1e-3) && aloft.north.value().abs() < 1e-12, "{aloft:?}");
    let low = surface(aloft, 1.0, latitude);
    assert!(close(low.speed().value(), 11.40, 1e-3), "{}", low.speed().value());
    assert!((low.toward().value().to_degrees() - 78.0).abs() < 0.05, "{}", low.toward().value().to_degrees());
}

/// WTH-02: air at 20 °C and 60 % has its dew point at 12.00 °C and saturates 1,002.3 m up by Bolton, 1,000 m by
/// Espy's rule.
#[test]
fn wth_02_lifting_condensation_level() {
    let air = celsius(20.0);
    let dew = dew_point(vapour(air, 0.6));
    assert!((dew.to_celsius() - 12.0).abs() < 0.01, "{}", dew.to_celsius());
    assert!(close(condensation(air, 0.6).height.value(), 1_002.3, 5e-3));
    assert!((espy(air, celsius(12.0)).value() - 1_000.0).abs() < 1e-9);
}

/// WTH-03: Marshall–Palmer rain of 2.5, 10 and 50 mm/h leaves 4,612 m, 1,926 m and 699 m of visibility; fog of
/// 0.15 g/m³ has β = 0.0272 1/m and about 110 m.
#[test]
fn wth_03_koschmieder_visibility_in_rain_and_fog() {
    for (rate, expected) in [(2.5, 4_612.0), (10.0, 1_926.0), (50.0, 699.0)] {
        let seen = range(in_rain(per_hour(rate))).value();
        assert!(close(seen, expected, 5e-3), "{rate} mm/h: {seen} m");
    }
    let beta = fog(KilogramsPerCubicMeter::new(0.15e-3)).value();
    assert!(close(beta, 0.027_2, 5e-3) && close(range(fog(KilogramsPerCubicMeter::new(0.15e-3))).value(), 110.1, 5e-3));
}

fn sounding(levels: &[(f64, f64)]) -> Vec<Level> {
    levels.iter().map(|&(height, t)| Level { height: Meters::new(height), temperature: celsius(t) }).collect()
}

fn falls(levels: &[(f64, f64)]) -> PrecipKind {
    let none = KilogramsPerSquareMeterSecond::new(0.0);
    classify(per_hour(2.0), none, JoulesPerKilogram::new(0.0), &sounding(levels), 0.9)
}

/// WTH-04: (a) with the standard −6.5 K/km lapse the surface sweep −8 to +6 °C goes dry snow, wet snow, rain in that
/// order; (b) a +3 °C warm nose at 800 m over a −2 °C ground (a 19 J/kg cold layer) gives freezing rain, and over a
/// −8 °C ground with the nose at 1,500 m (a 280 J/kg cold layer) sleet.
#[test]
fn wth_04_precipitation_phase() {
    let order = [PrecipKind::DrySnow, PrecipKind::WetSnow, PrecipKind::Rain];
    let mut seen = Vec::new();
    for step in 0..=28_u8 {
        let ground = -8.0 + 0.5 * f64::from(step);
        let kind = falls(&[(0.0, ground), (3_000.0, ground - 19.5)]);
        let rank = order.iter().position(|k| *k == kind).unwrap();
        assert!(seen.last().is_none_or(|&last| rank >= last), "{ground} °C: {kind:?} after {seen:?}");
        seen.push(rank);
    }
    assert!(seen.first() == Some(&0) && seen.contains(&1) && seen.last() == Some(&2), "{seen:?}");
    assert_eq!(falls(&[(0.0, -2.0), (800.0, 3.0), (3_000.0, -11.3)]), PrecipKind::FreezingRain);
    assert_eq!(falls(&[(0.0, -8.0), (1_500.0, 3.0), (3_000.0, -6.75)]), PrecipKind::Sleet);
}

/// WTH-05: a 12 m/s onshore wind at 10 °C and 85 % with 1 mm/h of background rain crosses a 1,200 m ridge (a Gaussian
/// 10 km wide): the windward slope gets at least twice the background, the lee under half of it, and the lee valley
/// is more than 1.5 K warmer than the inflow at the same height.
#[test]
fn wth_05_orographic_rain_and_rain_shadow() {
    let heights: Vec<Meters> = (0..320_u32)
        .map(|i| {
            let x = (f64::from(i) * 500.0 - 60_000.0) / 10_000.0;
            Meters::new(1_200.0 * (-x * x).exp())
        })
        .collect();
    let air = Inflow {
        temperature: celsius(10.0),
        humidity: 0.85,
        pressure: Pascals::new(100_000.0),
        wind: Wind { east: MetersPerSecond::new(12.0), north: MetersPerSecond::new(0.0) },
        background: per_hour(1.0),
    };
    let land = Land { heights: &heights, columns: 320, spacing: Meters::new(500.0) };
    let line = rain(&land, &[air; 320]);
    let rates: Vec<f64> = line.iter().map(|cell| (1.0 + cell.rate.value() * 3_600.0).max(0.0)).collect();
    let crest = 120;
    let windward = rates.iter().take(crest + 1).copied().fold(0.0, f64::max);
    let lee = rates.iter().skip(crest).copied().fold(f64::INFINITY, f64::min);
    assert!(windward >= 2.0 && lee < 0.5, "windward {windward}, lee {lee} mm/h");
    let valley = line.last().unwrap().foehn.value();
    assert!(valley > 1.5, "föhn {valley} K");
}

/// 1.5 m down in moist soil (α = 1.2 / 2.2e6 m²/s) the year's wave reaches d = √(α · 365.25 d / π) = 2.3408 m, so it is
/// down to exp(−0.6408) = 0.5269 of the coast's 6.5 K and 37.25 days late: warmest on day 28 + 182.625 + 37.25 = 247.9
/// of the year at 10.5 + 3.425 = 13.925 °C, and coldest half a year on at 7.075 °C.
#[test]
fn the_ground_keeps_the_season_late_and_dampened() {
    let (climate, calendar) = (Climate::default(), Calendar::default());
    let at = |day: f64| {
        let time = Seconds::new(day / 365.25 * calendar.year().value());
        climate.ground(&calendar, time, Meters::new(1.5), 0.0).to_celsius()
    };
    assert!((at(247.875) - 13.9246).abs() < 1e-3, "{}", at(247.875));
    assert!((at(247.875 + 182.625) - 7.0754).abs() < 1e-3, "{}", at(430.5));
}

/// Queney's bell of a mountain, 500 m high and 10 km to half its height, in 10 m/s: the wind changes by N H a x / (x² + a²), most
/// where x = ±a, by N H / 2 = 2.5 m/s, a quarter less up the windward side and a quarter more down the lee, and not at the crest.
/// Over 400 km of ground, 2 % for its cut-off ends. In 2 m/s the air crosses only its top 200 m, and the change is a half.
/// Haze by hand: 4.8e-5 (1 − 0.98)^−0.6 = 5.02e-4 1/m, which with clean air's 1.2e-5 lets one see 5.8 km, in the design's 3 to 8; at 40 % it is 6.52e-5 and 38.8 km.
#[test]
fn damp_air_is_hazy() {
    let sees = |humidity: f64| range(CLEAN_AIR + haze(humidity)).value();
    assert!(close(sees(0.98), 5_829.0, 1e-3) && close(sees(0.40), 38_800.0, 2e-3), "{} {}", sees(0.98), sees(0.40));
}

/// The sea's slab by hand: 50 m of 1,025 kg/m³ and 3,990 J/(kg·K) giving 35 W/(m²·K) lags by `τ` = 67.6 days, `ωτ` = 1.163, so the coast's 6.5 K swing
/// comes to 4.24 K, 50 days late: 14.74 °C on 17 September, day 260.7 of the year.
#[test]
fn the_sea_keeps_the_summer_into_september() {
    let (climate, calendar) = (Climate::default(), Calendar::default());
    let at = |day: f64| climate.sea(&calendar, Seconds::new(day / 365.25 * calendar.year().value())).to_celsius();
    assert!((at(260.7) - 14.74).abs() < 0.01 && (at(260.7 - 182.625) - 6.26).abs() < 0.01, "{}", at(260.7));
    assert!(at(230.0) < at(260.7) && at(290.0) < at(260.7));
}

#[test]
fn the_wind_comes_down_the_lee_faster() {
    let heights: Vec<Meters> = (0..401_u32)
        .map(|i| {
            let x = f64::from(i) - 200.0;
            Meters::new(500.0 / (1.0 + x * x / 100.0))
        })
        .collect();
    let land = Land { heights: &heights, columns: 401, spacing: Meters::new(1_000.0) };
    let blow = |speed: f64| {
        let wind = Wind { east: MetersPerSecond::new(speed), north: MetersPerSecond::new(0.0) };
        let all = flow(&land, &[wind; 401]);
        [190, 200, 210].map(|i| all[i])
    };
    for (speed, change) in [(10.0, 0.25), (2.0, 0.5)] {
        let [up, crest, lee] = blow(speed);
        assert!((up - 1.0 + change).abs() < 0.02 && (crest - 1.0).abs() < 1e-9, "{up} {crest}");
        assert!((lee - 1.0 - change).abs() < 0.02, "{lee}");
    }
}
