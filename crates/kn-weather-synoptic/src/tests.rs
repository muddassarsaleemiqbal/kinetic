//! WTH-01 to WTH-05 against their hand values (`weather-synoptic.md` §7.1).

use kn_units::{
    JoulesPerKilogram, Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals,
    PascalsPerMeter, Radians, Seconds,
};
use kn_weather_radiation::moist::{dew_point, vapour};

use crate::moisture::{condensation, espy};
use crate::orographic::along;
use crate::phase::classify;
use crate::visibility::{fog, rain, range};
use crate::wind::{coriolis, geostrophic, surface};
use crate::{Calendar, Climate, Gradient, Inflow, Level, PrecipKind};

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
        let seen = range(rain(per_hour(rate))).value();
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
    let inflow = Inflow {
        temperature: celsius(10.0),
        humidity: 0.85,
        pressure: Pascals::new(100_000.0),
        wind: MetersPerSecond::new(12.0),
        background: per_hour(1.0),
    };
    let line = along(&heights, Meters::new(500.0), &inflow);
    let rates: Vec<f64> = line.iter().map(|cell| cell.rate.value() * 3_600.0).collect();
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
