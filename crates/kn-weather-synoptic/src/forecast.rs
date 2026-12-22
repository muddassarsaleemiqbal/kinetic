//! The 72-hour forecast (`weather-synoptic.md` §5.2): the seeded driver copied and run on ahead, the weather read at a station's
//! own cell as the grid will read it when the time comes, hills and shore included, then made as unsure as a real forecast: an
//! error that is nothing for the hour of issue and grows with the lead. The error is only ever in the forecast.
//!
//! - [`Forecast::issue`]: the outlooks at a station for a row of leads.
//! - [`words`]: the same in plain words, for the player's weather screen.
//! - [`report`]: the same as airfields and ships give it: METAR, TAF, Beaufort and the barometer's trend.

use kn_math::noise::gaussian;
use kn_units::{DeltaKelvin, Kelvin, Meters, MetersPerSecond, Radians, Seconds};

use crate::climate::DAY;
use crate::driver::SynopticDriver;
use crate::grid::{Grid, Sample};

pub mod report;
pub mod words;

/// The leads a full outlook has, h (`weather-synoptic.md` §5.2).
pub const LEADS: [f64; 8] = [0.0, 1.0, 3.0, 6.0, 12.0, 24.0, 48.0, 72.0];

/// The keys that keep the forecast's draws apart from the weather's own and from each other.
const SALT: u64 = 0x_F0_4E_CA_57;
const TIMING: u64 = 0;
const WARMTH: u64 = 1;
const BLOW: u64 = 2;

/// A forecaster's skill: the standard deviation of its error a day ahead, growing in a straight line from none at the hour of
/// issue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skill {
    /// The temperature's.
    pub temperature: DeltaKelvin,
    /// The wind speed's.
    pub wind: MetersPerSecond,
    /// The hour's that a front or a low arrives.
    pub timing: Seconds,
}

impl Skill {
    /// A good forecaster's: 0.5 K, 1.2 m/s and 1 h for each day ahead.
    pub const GOOD: Self =
        Self { temperature: DeltaKelvin::new(0.5), wind: MetersPerSecond::new(1.2), timing: Seconds::new(3_600.0) };
    /// One who is never wrong.
    pub const PERFECT: Self =
        Self { temperature: DeltaKelvin::new(0.0), wind: MetersPerSecond::new(0.0), timing: Seconds::new(0.0) };
}

/// What is forecast for one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outlook {
    /// How far ahead of the hour of issue.
    pub lead: Seconds,
    /// The weather expected.
    pub weather: Sample,
    /// One standard deviation of what the temperature and the wind may miss by, and how early or late it may all come.
    pub spread: Skill,
}

/// A forecast at one station.
#[derive(Clone, Debug, PartialEq)]
pub struct Forecast {
    /// When it was issued.
    pub issued: Seconds,
    /// The station, east and north on the map.
    pub place: (Meters, Meters),
    /// The outlooks, by rising lead.
    pub outlooks: Vec<Outlook>,
}

impl Forecast {
    /// The forecast issued at `issued` (no earlier than the driver's last sub-step) for `place` on `grid`, at `leads` in hours,
    /// by a forecaster of `skill`. The same world, hour and place always give the same forecast; one hour's error is another's
    /// only by chance. `None` off the map.
    #[must_use]
    pub fn issue(
        grid: &Grid,
        driver: &SynopticDriver,
        issued: Seconds,
        place: (Meters, Meters),
        leads: &[f64],
        skill: Skill,
    ) -> Option<Self> {
        let mut leads: Vec<f64> = leads.iter().map(|hours| hours.max(0.0) * 3_600.0).collect();
        leads.sort_by(f64::total_cmp);
        let draws = Draws::new(driver.settings().seed, issued, place);
        // A front timed wrong comes early or late by a share of the lead, never before the hour of issue.
        let slip = (skill.timing.value() * draws.timing / DAY).max(-0.9);
        let times: Vec<Seconds> = leads.iter().map(|lead| Seconds::new(issued.value() + lead * (1.0 + slip))).collect();
        let coming = grid.ahead(driver, &times, place)?;
        let outlook = |(lead, weather): (f64, Sample)| {
            let days = lead / DAY;
            Outlook {
                lead: Seconds::new(lead),
                weather: missed(
                    &weather,
                    skill.temperature.value() * draws.warmth * days,
                    skill.wind.value() * draws.blow * days,
                ),
                spread: Skill {
                    temperature: DeltaKelvin::new(skill.temperature.value() * days),
                    wind: MetersPerSecond::new(skill.wind.value() * days),
                    timing: Seconds::new(skill.timing.value() * days),
                },
            }
        };
        Some(Self { issued, place, outlooks: leads.into_iter().zip(coming).map(outlook).collect() })
    }

    /// When an outlook is for.
    #[must_use]
    pub fn when(&self, outlook: &Outlook) -> Seconds {
        Seconds::new(self.issued.value() + outlook.lead.value())
    }
}

/// One issue's draws: how far out it is, in standard deviations.
struct Draws {
    timing: f64,
    warmth: f64,
    blow: f64,
}

impl Draws {
    /// The draws of the hour `issued` falls in: the timing is every station's alike, since a front late for one is late for the
    /// next, and the rest are the station's own.
    fn new(seed: u64, issued: Seconds, (east, north): (Meters, Meters)) -> Self {
        let hour = (issued.value() / 3_600.0).floor().to_bits();
        let station = east.value().to_bits() ^ north.value().to_bits().rotate_left(32);
        let seed = seed ^ SALT;
        Self {
            timing: gaussian(seed, 0, hour, TIMING),
            warmth: gaussian(seed, station, hour, WARMTH),
            blow: gaussian(seed, station, hour, BLOW),
        }
    }
}

/// `weather` forecast `warmer` K and `stronger` m/s out. The dew point misses as the air does, so its dampness, what falls and
/// how far one sees stay as they were.
fn missed(weather: &Sample, warmer: f64, stronger: f64) -> Sample {
    let shift = |t: Kelvin| Kelvin::new(t.value() + warmer).unwrap_or(t);
    let speed = weather.wind.speed().value();
    let scale = if speed > 0.0 { ((speed + stronger) / speed).max(0.0) } else { 1.0 };
    Sample {
        temperature: shift(weather.temperature),
        dew_point: shift(weather.dew_point),
        wind: weather.wind.turned(Radians::new(0.0), scale),
        ..*weather
    }
}

#[cfg(test)]
mod tests;
