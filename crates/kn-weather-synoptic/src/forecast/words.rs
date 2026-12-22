//! A forecast in plain words: "Gale and heavy rain from 14:00 tomorrow".

use kn_units::{MetersPerSecond, Seconds};

use super::{Forecast, Outlook};
use crate::climate::{Calendar, DAY};
use crate::grid::Sample;
use crate::phase::PrecipKind;

/// Rain or snow is heavy from this many mm of water an hour (WMO No. 8, Part I, ch. 14: rain 10, snow 5).
const HEAVY_RAIN: f64 = 10.0;
const HEAVY_SNOW: f64 = 5.0;
/// Rain worth a warning to those who work in it, mm/h: moderate rain's least (the same).
const STEADY: f64 = 2.5;
/// Fog is a sight under a kilometre.
const FOG: f64 = 1_000.0;

/// The least 10 m wind of each Beaufort force from 1 up, m/s (WMO's scale).
const BEAUFORT: [f64; 12] = [0.3, 1.6, 3.4, 5.5, 8.0, 10.8, 13.9, 17.2, 20.8, 24.5, 28.5, 32.7];

/// The Beaufort force of a 10 m wind, 0 to 12.
#[must_use]
pub fn beaufort(wind: MetersPerSecond) -> u32 {
    let above = BEAUFORT.iter().take_while(|least| wind.value() >= **least).count();
    u32::try_from(above).unwrap_or(12)
}

/// What a Beaufort force is called.
#[must_use]
pub const fn force(beaufort: u32) -> &'static str {
    match beaufort {
        0 => "calm",
        1 => "light air",
        2 => "light breeze",
        3 => "gentle breeze",
        4 => "moderate breeze",
        5 => "fresh breeze",
        6 => "strong wind",
        7 => "near gale",
        8 => "gale",
        9 => "severe gale",
        10 => "storm",
        11 => "violent storm",
        _ => "hurricane force wind",
    }
}

/// What falls, with how hard, or nothing.
#[must_use]
pub fn falling(weather: &Sample) -> Option<&'static str> {
    let rate = weather.rate.value() * 3_600.0;
    let heavy = |least: f64| rate >= least;
    Some(match weather.kind {
        PrecipKind::None => return None,
        PrecipKind::Drizzle => "drizzle",
        PrecipKind::Rain if heavy(HEAVY_RAIN) => "heavy rain",
        PrecipKind::Rain if heavy(STEADY) => "rain",
        PrecipKind::Rain => "light rain",
        PrecipKind::FreezingRain => "freezing rain",
        PrecipKind::Sleet => "sleet",
        PrecipKind::WetSnow | PrecipKind::DrySnow if heavy(HEAVY_SNOW) => "heavy snow",
        PrecipKind::WetSnow | PrecipKind::DrySnow => "snow",
        PrecipKind::Hail => "hail",
    })
}

/// The sky when nothing falls.
#[must_use]
pub fn sky(weather: &Sample) -> &'static str {
    let cover = weather.cloud.iter().copied().fold(0.0, f64::max);
    if weather.visibility.value() < FOG {
        "fog"
    } else if cover > 0.8 {
        "overcast"
    } else if cover > 0.4 {
        "cloudy"
    } else {
        "clear"
    }
}

/// One outlook in a line: "rain, 8 °C, gale".
#[must_use]
pub fn line(weather: &Sample) -> String {
    let what = falling(weather).unwrap_or_else(|| sky(weather));
    format!("{what}, {:.0} °C, {}", weather.temperature.to_celsius(), force(beaufort(weather.wind.speed())))
}

/// How bad an outlook is, 0 for one that stops no work: the worst of its wind and of what falls.
fn badness(weather: &Sample) -> (u32, u32) {
    let blow = beaufort(weather.wind.speed()).saturating_sub(5);
    let fall = match falling(weather) {
        Some("hail" | "freezing rain") => 4,
        Some("heavy snow" | "heavy rain") => 3,
        Some("snow" | "sleet") => 2,
        Some("rain") => 1,
        _ if weather.visibility.value() < FOG => 2,
        _ => 0,
    };
    (blow, fall)
}

/// What an outlook warns of.
fn warning(weather: &Sample) -> String {
    let (blow, fall) = badness(weather);
    let wind = force(beaufort(weather.wind.speed()));
    let falls = falling(weather).unwrap_or("fog");
    match (blow > 0, fall > 0) {
        (true, true) => format!("{wind} and {falls}"),
        (true, false) => wind.to_owned(),
        _ => falls.to_owned(),
    }
}

/// The time of day an outlook is for, and the day if it is not the day of issue.
fn hour(calendar: &Calendar, issued: Seconds, when: Seconds) -> String {
    let minutes = (calendar.hour(when) * 60.0).round().rem_euclid(1_440.0);
    let clock = format!("{:02.0}:{:02.0}", (minutes / 60.0).floor(), minutes.rem_euclid(60.0));
    let days = (when.value() / DAY).floor() - (issued.value() / DAY).floor();
    if days < 1.0 {
        clock
    } else if days < 2.0 {
        format!("{clock} tomorrow")
    } else {
        format!("{clock} in {days:.0} days")
    }
}

/// The forecast's headline: the worst that is coming and when it starts, or that nothing will stop work.
#[must_use]
pub fn headline(forecast: &Forecast, calendar: &Calendar) -> String {
    let score = |outlook: &Outlook| {
        let (blow, fall) = badness(&outlook.weather);
        blow.saturating_add(fall)
    };
    let mut worst: Option<&Outlook> = None;
    for outlook in &forecast.outlooks {
        if score(outlook) > worst.map_or(0, score) {
            worst = Some(outlook);
        }
    }
    let Some(worst) = worst else {
        return "Nothing to stop work in the next days".to_owned();
    };
    let warned = warning(&worst.weather);
    let mut letters = warned.chars();
    let opened: String = letters.next().map(|c| c.to_uppercase().chain(letters).collect()).unwrap_or_default();
    if worst.lead.value() <= 0.0 {
        format!("{opened} now")
    } else {
        format!("{opened} from {}", hour(calendar, forecast.issued, forecast.when(worst)))
    }
}
