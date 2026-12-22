//! Bench 1's 72-hour forecast for the river's ford, issued each hour of the weather's clock and after a skip: its headline, an
//! outlook a line with how far it may miss, and the airfield's report of the weather now.

use bevy::prelude::*;
use kn_stress::weather::{Storm, WeatherBench};
use kn_units::{Meters, Seconds};
use kn_weather_synoptic::forecast::{Forecast, LEADS, Skill, report, words};

use crate::sim::Lab;

/// The forecast last issued, and the build and the hour it was issued for.
#[derive(Default)]
pub(crate) struct Issued {
    key: Option<(u32, u64)>,
}

/// Where it is for: the ford, halfway down the river.
fn place(storm: &Storm) -> Option<(Meters, Meters)> {
    let stations = &storm.river()?.reach().stations;
    let [x, z] = stations.get(stations.len() / 2)?.at;
    Some((Meters::new(x), Meters::new(-z)))
}

/// Issues the forecast again when the hour is over.
pub(crate) fn issue(mut lab: ResMut<Lab>, mut issued: Local<Issued>) {
    if lab.bench != WeatherBench::Map {
        issued.key = None;
        return;
    }
    let now = lab.storm.now();
    let key = Some((lab.build, (now.value() / 3_600.0).floor().to_bits()));
    if issued.key == key {
        return;
    }
    issued.key = key;
    let weather = lab.storm.weather();
    let made = place(&lab.storm)
        .and_then(|at| Forecast::issue(weather.grid(), weather.driver(), now, at, &LEADS, Skill::GOOD));
    lab.forecast = made;
}

/// The forecast, line by line.
pub(crate) fn lines(storm: &Storm, forecast: &Forecast) -> Vec<String> {
    let calendar = storm.weather().driver().settings().calendar;
    let mut out = vec![format!("72 h forecast for the ford: {}", words::headline(forecast, &calendar))];
    for outlook in &forecast.outlooks {
        let hours = outlook.lead.value() / 3_600.0;
        let spread = outlook.spread;
        let miss = if hours > 0.0 {
            format!(
                " (±{:.1} °C, ±{:.1} m/s, ±{:.0} min)",
                spread.temperature.value(),
                spread.wind.value(),
                spread.timing.value() / 60.0
            )
        } else {
            String::new()
        };
        out.push(format!("  +{hours:.0} h: {}{miss}", words::line(&outlook.weather)));
    }
    let (east, north) = forecast.place;
    if let Some(now) = storm.weather().weather(east, north) {
        out.push(report::metar("KNFD", &calendar, Seconds::new(storm.now().value()), &now));
    }
    if let Some(trend) = report::trend(&forecast.outlooks) {
        out.push(format!("barometer {trend}"));
    }
    out
}
