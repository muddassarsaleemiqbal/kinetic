//! The forecast against the weather that then comes, its error's growth, and what it is called.

use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals, Seconds};

use super::report::{metar, taf, trend};
use super::words::{beaufort, headline, line};
use super::{Forecast, LEADS, Skill};
use crate::driver::{Settings, SynopticDriver};
use crate::grid::{Grid, Ground, Sample};
use crate::{PrecipKind, Wind};

/// A hilly map of 32 cells a side 4 km across with its shore in the west, 6 h into its life.
fn island(seed: u64) -> (Grid, SynopticDriver, Seconds) {
    let now = Seconds::new(6.0 * 3_600.0 + 90.0);
    let mut driver = SynopticDriver::new(Settings { seed, ..Settings::default() });
    driver.advance_to(now);
    let cell = |i: u32| Ground {
        height: Meters::new(f64::from((i % 32) * (31 - i % 32)) * 4.0),
        coast: Meters::new(f64::from(i % 32) * 4_000.0 - 8_000.0),
    };
    (Grid::new(32, Meters::new(4_000.0), (0..32 * 32).map(cell).collect(), &driver), driver, now)
}

const PLACE: (Meters, Meters) = (Meters::new(66_000.0), Meters::new(62_000.0));

/// A forecaster who is never wrong gives, to the bit, the weather the grid then has, hills and shore and all; asked off the map
/// there is none.
#[test]
fn a_perfect_forecast_is_what_comes() {
    let (mut grid, mut driver, now) = island(7);
    let forecast = Forecast::issue(&grid, &driver, now, PLACE, &LEADS, Skill::PERFECT).unwrap();
    for outlook in &forecast.outlooks {
        let when = forecast.when(outlook);
        driver.advance_to(when);
        grid.evaluate(&driver, when, 1);
        assert_eq!(grid.cells()[15 * 32 + 16], outlook.weather, "{:?}", outlook.lead);
    }
    let off = (Meters::new(-1.0), Meters::new(0.0));
    assert!(Forecast::issue(&grid, &driver, now, off, &LEADS, Skill::PERFECT).is_none());
}

/// A good forecaster is right about now, and over 200 stations a metre apart misses the air three days out by 1.5 K and the wind by 3.6 m/s,
/// each less a day out; the same hour always gives the same forecast and the next hour another. The timing is nought here, so
/// what is measured is the one error.
#[test]
fn a_forecast_gets_surer_as_the_day_comes() {
    let skill = Skill { timing: Seconds::new(0.0), ..Skill::GOOD };
    let mut misses = [[0.0; 2]; 3];
    let (grid, driver, now) = island(3);
    let truth = Forecast::issue(&grid, &driver, now, PLACE, &[0.0, 24.0, 72.0], Skill::PERFECT).unwrap();
    for hour in 0..200_u32 {
        let place = (Meters::new(64_010.0 + f64::from(hour)), PLACE.1);
        let made = Forecast::issue(&grid, &driver, now, place, &[0.0, 24.0, 72.0], skill).unwrap();
        for ((sum, a), b) in misses.iter_mut().zip(&made.outlooks).zip(&truth.outlooks) {
            sum[0] += (a.weather.temperature.value() - b.weather.temperature.value()).powi(2) / 200.0;
            sum[1] += (a.weather.wind.speed().value() - b.weather.wind.speed().value()).powi(2) / 200.0;
        }
    }
    let [now_, day, three] = misses.map(|m| m.map(f64::sqrt));
    assert!(now_ == [0.0; 2], "{now_:?}");
    assert!((day[0] / 0.5 - 1.0).abs() < 0.15 && (three[0] / 1.5 - 1.0).abs() < 0.15, "{day:?} {three:?}");
    // The wind cannot fall under a calm, which cuts the weakest short.
    assert!(day[1] > 0.7 && day[1] < 1.4 && three[1] > 1.8 && three[1] < 4.2, "{day:?} {three:?}");
    let issue = |at: f64| Forecast::issue(&grid, &driver, Seconds::new(at), PLACE, &LEADS, Skill::GOOD).unwrap();
    let hour = now.value();
    assert_eq!(issue(hour), issue(hour));
    let three_days = |f: &Forecast| f.outlooks.last().unwrap().weather.temperature;
    assert!((three_days(&issue(hour)).value() - three_days(&issue(hour + 3_600.0)).value()).abs() > 0.0);
}

/// A gale of 18 m/s out of the south-west with 12 mm/h of rain at 12.4 °C over 10.6 °C, 998.7 hPa, seen 3,870 m through.
fn gale() -> Sample {
    Sample {
        pressure: Pascals::new(99_870.0),
        temperature: Kelvin::from_celsius(12.4).unwrap(),
        dew_point: Kelvin::from_celsius(10.6).unwrap(),
        humidity: 0.89,
        wind: Wind {
            east: MetersPerSecond::new(18.0 * 0.5_f64.sqrt()),
            north: MetersPerSecond::new(18.0 * 0.5_f64.sqrt()),
        },
        cloud: [1.0, 0.6, 0.0],
        rate: KilogramsPerSquareMeterSecond::new(12.0 / 3_600.0),
        kind: PrecipKind::Rain,
        visibility: Meters::new(3_870.0),
        ..Sample::default()
    }
}

/// The reports against ones written by hand: 18 m/s is 35 kt and force 8, gusting 1.54 of it, 54 kt; from 225°, given as 230
/// (or 220: the ten is halfway); the cloud's base by the lifting condensation level is 235 m, 700 ft; the barometer's 998.7 is
/// given as 998.
#[test]
fn the_gale_is_reported() {
    let calendar = crate::Calendar::default();
    let when = Seconds::new((13.0 * 24.0 + 14.0) * 3_600.0 + 20.0 * 60.0);
    let report = metar("KNBS", &calendar, when, &gale());
    assert!(
        report == "METAR KNBS 141420Z 23035G54KT 3800 +RA OVC007 BKN098 12/11 Q0998"
            || report == "METAR KNBS 141420Z 22035G54KT 3800 +RA OVC007 BKN098 12/11 Q0998",
        "{report}"
    );
    assert_eq!(beaufort(MetersPerSecond::new(18.0)), 8);
    assert_eq!(line(&gale()), "heavy rain, 12 °C, gale");
    let still = Sample {
        humidity: 0.5,
        wind: Wind::default(),
        cloud: [0.0; 3],
        rate: KilogramsPerSquareMeterSecond::new(0.0),
        kind: PrecipKind::None,
        temperature: Kelvin::from_celsius(-3.0).unwrap(),
        visibility: Meters::new(40_000.0),
        pressure: Pascals::new(100_290.0),
        ..gale()
    };
    let spread = Skill::PERFECT;
    let outlooks = [(0.0, still), (3.0, still), (6.0, still), (30.0, gale())]
        .map(|(h, weather)| super::Outlook { lead: Seconds::new(h * 3_600.0), weather, spread })
        .to_vec();
    let mut forecast = Forecast { issued: Seconds::new(8.0 * 3_600.0), place: PLACE, outlooks };
    assert_eq!(headline(&forecast, &calendar), "Gale and heavy rain from 14:00 tomorrow");
    let text = taf("KNBS", &calendar, &forecast);
    assert!(text.starts_with("TAF KNBS 010800Z 0108/0214 00000KT 9999 NSC\n  FM021400 "), "{text}");
    assert_eq!(text.lines().count(), 2);
    assert_eq!(trend(&forecast.outlooks).as_deref(), Some("steady"));
    // 3.7 hPa down in three hours.
    if let Some(later) = forecast.outlooks.get_mut(1) {
        later.weather.pressure = Pascals::new(99_920.0);
    }
    assert_eq!(trend(&forecast.outlooks).as_deref(), Some("falling quickly"));
    forecast.outlooks.truncate(1);
    assert_eq!(headline(&forecast, &calendar), "Nothing to stop work in the next days");
}
