//! A forecast as airfields and ships give it: the METAR and TAF of ICAO Annex 3 (its appendices 3 and 5) and the barometer's
//! trend of the marine bulletins.

use kn_units::{Meters, Pascals, Seconds};

use super::{Forecast, Outlook};
use crate::climate::{Calendar, DAY};
use crate::grid::Sample;
use crate::moisture::condensation;
use crate::phase::PrecipKind;
use crate::tower::towers;

/// Knots in one m/s, and feet in one metre.
const KNOTS: f64 = 1.943_844;
const FEET: f64 = 3.280_84;

/// The turbulence near the ground against the wind (MIL-F-8785C at 10 m: 0.1 / (0.177 + 0.0027 × 10)^0.4 of the wind 6 m up),
/// and how many of its deviations a gust is.
const TURBULENCE: f64 = 0.18;
const PEAK: f64 = 3.0;
/// A gust is reported from 10 kt over the mean wind.
const GUSTS: f64 = 10.0;

/// The bases of the middle and high decks, m (`weather-synoptic.md` §3.1).
const MIDDLE: Meters = Meters::new(3_000.0);
const HIGH: Meters = Meters::new(8_000.0);

/// The wind group: where it blows from to 10 degrees, its speed and its gusts in knots, `00000KT` in a calm.
#[must_use]
pub fn wind(weather: &Sample) -> String {
    let speed = weather.wind.speed().value() * KNOTS;
    if speed < 1.0 {
        return "00000KT".to_owned();
    }
    let from = (weather.wind.toward().value().to_degrees() + 180.0).rem_euclid(360.0);
    let tens = (from / 10.0).round() * 10.0;
    let from = if tens < 5.0 { 360.0 } else { tens };
    let gust = speed * (1.0 + PEAK * TURBULENCE);
    if gust - speed >= GUSTS {
        format!("{from:03.0}{speed:02.0}G{gust:02.0}KT")
    } else {
        format!("{from:03.0}{speed:02.0}KT")
    }
}

/// The visibility group, m: steps of 50 m under 800 m, 100 m under 5 km and 1 km under 10 km, then `9999`.
#[must_use]
pub fn visibility(weather: &Sample) -> String {
    let seen = weather.visibility.value();
    let step = match seen {
        s if s < 800.0 => 50.0,
        s if s < 5_000.0 => 100.0,
        s if s < 10_000.0 => 1_000.0,
        _ => return "9999".to_owned(),
    };
    format!("{:04.0}", (seen / step).floor() * step)
}

/// The present weather: what falls and how hard, or the fog or the mist.
#[must_use]
pub fn present(weather: &Sample) -> Option<String> {
    let rate = weather.rate.value() * 3_600.0;
    let snow = matches!(weather.kind, PrecipKind::WetSnow | PrecipKind::DrySnow);
    // Rain's bounds are 2.5 and 10 mm/h, and snow's 1 and 5 (WMO No. 8, Part I, ch. 14).
    let (light, heavy) = if snow { (1.0, 5.0) } else { (2.5, 10.0) };
    let strength = if rate < light {
        "-"
    } else if rate < heavy {
        ""
    } else {
        "+"
    };
    let thunder = if weather.energy.value() > 1_000.0 && rate > 0.0 { "TS" } else { "" };
    let kind = match weather.kind {
        PrecipKind::None if weather.visibility.value() < 1_000.0 => return Some("FG".to_owned()),
        PrecipKind::None if weather.visibility.value() < 5_000.0 => return Some("BR".to_owned()),
        PrecipKind::None => return None,
        PrecipKind::Drizzle => "DZ",
        PrecipKind::Rain => "RA",
        PrecipKind::FreezingRain => "FZRA",
        PrecipKind::Sleet => "PL",
        PrecipKind::WetSnow => "SNRA",
        PrecipKind::DrySnow => "SN",
        PrecipKind::Hail => "GR",
    };
    Some(format!("{strength}{thunder}{kind}"))
}

/// The cloud groups, lowest first: each deck's cover in eighths and its base in hundreds of feet, or `NSC`.
#[must_use]
pub fn cloud(weather: &Sample) -> String {
    let base = condensation(weather.temperature, weather.humidity).height;
    let decks = weather.cloud.iter().zip([base, MIDDLE, HIGH]);
    let mut groups = Vec::new();
    for (cover, base) in decks {
        let amount = match (cover * 8.0).round() {
            eighths if eighths < 1.0 => continue,
            eighths if eighths < 3.0 => "FEW",
            eighths if eighths < 5.0 => "SCT",
            eighths if eighths < 8.0 => "BKN",
            _ => "OVC",
        };
        groups.push(format!("{amount}{:03.0}", (base.value() * FEET / 100.0).floor()));
    }
    // Towers are told of by themselves: thunderclouds, or towering cumulus.
    if let Some(t) = towers(weather, base).filter(|t| t.top.value() > 4_000.0) {
        let amount = if t.cover * 8.0 < 3.0 { "FEW" } else { "SCT" };
        let kind = if t.top.value() > 6_000.0 { "CB" } else { "TCU" };
        groups.push(format!("{amount}{:03.0}{kind}", (base.value() * FEET / 100.0).floor()));
    }
    if groups.is_empty() { "NSC".to_owned() } else { groups.join(" ") }
}

/// A temperature as reports give it: whole degrees, `M` for those below zero.
fn degrees(celsius: f64) -> String {
    let whole = celsius.round();
    if whole < 0.0 || (whole == 0.0 && celsius < 0.0) {
        format!("M{:02.0}", whole.abs())
    } else {
        format!("{:02.0}", whole.abs())
    }
}

/// The wind, what is seen, what falls and the clouds: what a report and a forecast share.
fn body(weather: &Sample) -> String {
    let mut groups = vec![wind(weather), visibility(weather)];
    groups.extend(present(weather));
    groups.push(cloud(weather));
    groups.join(" ")
}

/// The day of the month and the time, the short year's day counted from 1 and given two digits.
fn stamp(calendar: &Calendar, time: Seconds) -> (f64, f64, f64) {
    let minutes = (calendar.hour(time) * 60.0).floor();
    let day = (time.value() / DAY).floor().rem_euclid(28.0) + 1.0;
    (day, (minutes / 60.0).floor(), minutes.rem_euclid(60.0))
}

/// The METAR of `station` at `time`.
#[must_use]
pub fn metar(station: &str, calendar: &Calendar, time: Seconds, weather: &Sample) -> String {
    let (day, hour, minute) = stamp(calendar, time);
    format!(
        "METAR {station} {day:02.0}{hour:02.0}{minute:02.0}Z {} {}/{} Q{:04.0}",
        body(weather),
        degrees(weather.temperature.to_celsius()),
        degrees(weather.dew_point.to_celsius()),
        (weather.pressure.value() / 100.0).floor(),
    )
}

/// The TAF of `station`: the weather at issue, then an `FM` group for each outlook whose groups differ from the last one's.
#[must_use]
pub fn taf(station: &str, calendar: &Calendar, forecast: &Forecast) -> String {
    let (day, hour, minute) = stamp(calendar, forecast.issued);
    let end = forecast.outlooks.last().map_or(forecast.issued, |last| forecast.when(last));
    let (last_day, last_hour, _) = stamp(calendar, end);
    let mut out = format!(
        "TAF {station} {day:02.0}{hour:02.0}{minute:02.0}Z {day:02.0}{hour:02.0}/{last_day:02.0}{last_hour:02.0}"
    );
    let mut before = String::new();
    for outlook in &forecast.outlooks {
        let now = body(&outlook.weather);
        if now == before {
            continue;
        }
        if before.is_empty() {
            out = format!("{out} {now}");
        } else {
            let (day, hour, minute) = stamp(calendar, forecast.when(outlook));
            out = format!("{out}\n  FM{day:02.0}{hour:02.0}{minute:02.0} {now}");
        }
        before = now;
    }
    out
}

/// What the barometer does over the outlooks' first three hours, as the marine bulletins word it (the Met Office's marine
/// glossary: to 1.5 hPa slowly, to 3.5 without a word more, to 6.0 quickly, and past that very rapidly).
#[must_use]
pub fn trend(outlooks: &[Outlook]) -> Option<String> {
    let first = outlooks.first()?;
    let later = outlooks.iter().find(|outlook| outlook.lead.value() >= first.lead.value() + 3.0 * 3_600.0)?;
    Some(tendency(first.weather.pressure, later.weather.pressure).to_owned())
}

/// The word for a change of pressure over three hours.
fn tendency(from: Pascals, to: Pascals) -> &'static str {
    let change = (to.value() - from.value()) / 100.0;
    match (change.abs(), change > 0.0) {
        (c, _) if c < 0.1 => "steady",
        (c, true) if c < 1.6 => "rising slowly",
        (c, false) if c < 1.6 => "falling slowly",
        (c, true) if c < 3.6 => "rising",
        (c, false) if c < 3.6 => "falling",
        (c, true) if c <= 6.0 => "rising quickly",
        (c, false) if c <= 6.0 => "falling quickly",
        (_, true) => "rising very rapidly",
        (_, false) => "falling very rapidly",
    }
}
