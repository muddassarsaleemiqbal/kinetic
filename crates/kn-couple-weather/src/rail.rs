//! The weather on the rails (`rail.md` §3.1, `weather.md` §2; issue #149, plan 1.32): rain, dew, frost and the autumn's
//! leaves laid once a second on the rail heads a network keeps (`kn_rail_network::Heads`), where each wheelset grips by
//! what lies under it, takes some of it along and finds the sand the one before it laid.
//!
//! In every weather cell the track runs through a rail stands under the sky as the roads do ([`Surface`]): a plate of
//! steel ([`Column::rail`]) that the sun heats and a clear night cools below the dew point, so that rails sweat at dawn
//! where the road beside them is dry. A rail's running surface is polished steel with no texture to hold water below its
//! top ([`HEAD`]): a micrometre ([`WET`]) wets it, and less wets a share of it. Water that keeps coming covers again what
//! the wheels take off; what has dried or drained is gone from under all of them. Ice, frost and snow give the wet
//! friction too: a wheel's contact, at a gigapascal, melts them to a film under it, and `kn-rail` has no cited set for an
//! iced head (issue #113).
//!
//! Leaves fall where the line's owner says a wood stands by it ([`Wood`]), from October to mid-December.

use std::collections::BTreeMap;

use kn_math::det;
use kn_rail_network::{Edge, EdgeId, Network};
use kn_units::{Kelvin, Meters, Seconds};
use kn_weather::WeatherWorld;
use kn_weather::ground::Cover;
use kn_weather_radiation::ground::{Column, Surroundings};
use kn_weather_surface::{Film, Road};

use crate::roads::{STRETCH, Surface};

/// The water, or the ice or snow as water, that all covers a rail head, kg/m² (one micrometre of film).
const WET: f64 = 1e-3;
/// A rail head as a surface that drains: a crown 70 mm wide shedding to both sides over 35 mm, at the slope its 300 mm
/// radius has half way down. Dew and the last of the rain cling to it as beads that do not run, 10 to 20 µm of water
/// (an estimate: beads a tenth of a millimetre high over a fifth of it), as water stays in a road's texture.
const HEAD: Road = Road { texture: Meters::new(2e-5), drain_length: Meters::new(0.035), slope: 0.06 };
/// The wind at a rail, of what blows 2 m up: a rail stands 0.2 m over its ballast's stones, whose roughness is some 0.03 m, `ln(0.2 / 0.03) / ln(2 / 0.03)`
/// by the logarithmic wind over them (the roughness is an estimate from stones of 50 mm).
const LOW: f64 = 0.452;
/// How finely the track is asked which weather cell it runs in, m: the heads' own cells.
const FINE: f64 = 2.0;
/// When the leaves fall, days of the year: 1 October to 13 December, the season Network Rail prepares its lines for.
const FALL: [f64; 2] = [273.0, 347.0];
/// A day, s.
const DAY: f64 = 86_400.0;

/// Trees beside the line.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wood {
    /// The edge they stand by.
    pub edge: EdgeId,
    /// Where they begin and end along it.
    pub along: [Meters; 2],
    /// How thick they shed: the times over that a day at the height of the fall would cover the rail heads with the
    /// leaves that wheels crush onto them. Which leaves reach a railhead and stay is not known well enough for a law:
    /// 1 is a guess at a cutting full of sycamore, 0.1 at a hedge.
    pub shed: f64,
}

/// A length of an edge within one weather cell.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Run {
    edge: EdgeId,
    along: [Meters; 2],
    cell: (usize, usize),
}

/// A weather cell's rail, and what came down on its head and what was left there in the last step.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Rail {
    surface: Surface,
    /// The times over that the water that came down would cover the head.
    came: f64,
    /// The share of a head no wheel has passed that is wet.
    wet: f64,
}

/// The rails the weather is laid on.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rails {
    runs: Vec<Run>,
    woods: Vec<Wood>,
    /// The rail of each weather cell it runs through, from the first step after it was laid or the weather skipped.
    cells: BTreeMap<(usize, usize), Option<Rail>>,
    /// The time they have been stepped to.
    at: Seconds,
}

/// The share of a head covered once enough has fallen on it to cover it `over` times: it lands on bare and covered alike.
fn covered(share: f64, over: f64) -> f64 {
    1.0 - (1.0 - share) * det::exp(-over)
}

/// `around` as it is down at a rail.
fn low(around: Surroundings) -> Surroundings {
    Surroundings { wind: around.wind * LOW, ..around }
}

/// How much of the height of the leaves' fall there is on day `day` of the year: none outside [`FALL`], rising to 1 in
/// its middle, early in November.
fn falling(day: f64) -> f64 {
    let [from, to] = FALL;
    let through = ((day - from) / (to - from)).clamp(0.0, 1.0);
    let half = det::sin(core::f64::consts::PI * through);
    half * half
}

impl Rail {
    /// `dt` under `around`, on ground with `cover`.
    fn step(&mut self, dt: Seconds, around: &Surroundings, cover: &Cover) {
        let before = self.lying();
        self.surface.step(&HEAD, dt, &low(*around), cover.melting);
        // Rain that has run off again by the step's end wetted the head as it fell.
        let rained = (around.rain.value() + cover.melting.value()).max(0.0) * dt.value();
        // Snow drifts back over the head behind every train.
        let snowed = cover.snow.water.value();
        self.came = ((self.lying() - before).max(0.0) + rained + snowed) / WET;
        self.wet = ((self.lying() + snowed) / WET).min(1.0);
    }

    /// The water, ice and frost on it, kg/m².
    fn lying(&self) -> f64 {
        let film = self.surface.film();
        film.water.value() + film.ice.value() + self.surface.frost().value()
    }
}

impl Rails {
    /// No track yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Lays the weather on edge `edge`'s heads from now on, which `network` keeps from here on, clean and dry until the
    /// next step; `place` says where on the map, east and north, a point of the world is. False where there is no such
    /// edge or no map.
    pub fn keep(
        &mut self,
        (network, edge): (&mut Network, EdgeId),
        weather: &WeatherWorld,
        place: impl Fn([Meters; 3]) -> (Meters, Meters),
    ) -> bool {
        let Some(runs) = network.edge(edge).and_then(|laid| runs((edge, laid), weather, place)) else { return false };
        self.runs.retain(|r| r.edge != edge);
        for run in &runs {
            // A cell that another edge runs through already keeps its rail as the weather has left it.
            self.cells.entry(run.cell).or_insert(None);
        }
        self.runs.extend(runs);
        network.keep_heads(edge)
    }

    /// Plants `wood` by the line.
    pub fn plant(&mut self, wood: Wood) {
        self.woods.push(wood);
    }

    /// The rail where the line runs through the weather cell at (`east`, `north`), its temperature and what lies on its
    /// foot and head where no wheel has passed.
    #[must_use]
    pub fn at(&self, weather: &WeatherWorld, east: Meters, north: Meters) -> Option<&Surface> {
        self.cells.get(&weather.cell(east, north)?)?.as_ref().map(|rail| &rail.surface)
    }

    /// Steps the rails to `now` under `weather` and lays on `network`'s heads what came down on them. After a skip the
    /// rails are taken to have stood under the weather as it is.
    pub fn step(&mut self, network: &mut Network, weather: &WeatherWorld, now: Seconds) {
        let dt = now - self.at;
        self.at = now;
        let skipped = !(0.0..=STRETCH).contains(&dt.value());
        for (&cell, rail) in &mut self.cells {
            match rail {
                Some(rail) if !skipped => {
                    let (east, north) = weather.middle(cell);
                    let cover = weather.cover(east, north).unwrap_or_default();
                    if let Some(around) = weather.around(now, east, north) {
                        rail.step(dt, &around, &cover);
                    }
                }
                _ => *rail = Some(stood(weather, now, cell)),
            }
        }
        for run in &self.runs {
            let (Some(Some(rail)), Some(heads)) = (self.cells.get(&run.cell), network.heads_mut(run.edge)) else {
                continue;
            };
            heads.lay(run.along[0], run.along[1], |_, film| film.water = covered(film.water, rail.came).min(rail.wet));
        }
        let calendar = weather.driver().settings().calendar;
        let days = dt.value().max(0.0) / DAY * falling(calendar.day_of_year(now));
        if days > 0.0 {
            for wood in &self.woods {
                let Some(heads) = network.heads_mut(wood.edge) else { continue };
                let over = days * wood.shed.max(0.0);
                heads.lay(wood.along[0], wood.along[1], |_, film| film.leaves = covered(film.leaves, over));
            }
        }
    }
}

/// `edge`'s lengths in each weather cell it runs through.
fn runs(
    (edge, laid): (EdgeId, &Edge),
    weather: &WeatherWorld,
    place: impl Fn([Meters; 3]) -> (Meters, Meters),
) -> Option<Vec<Run>> {
    let cell = |station: Meters| {
        let (east, north) = place(laid.frame(station).position);
        weather.cell(east, north)
    };
    let end = laid.length();
    let mut run = Run { edge, along: [Meters::new(0.0); 2], cell: cell(Meters::new(0.5 * FINE))? };
    let mut runs = Vec::new();
    let mut from = 0.0;
    while from < end.value() {
        let here = cell(Meters::new((from + 0.5 * FINE).min(end.value())))?;
        if here != run.cell {
            runs.push(run);
            run = Run { edge, along: [Meters::new(from); 2], cell: here };
        }
        from += FINE;
        // Short of the next run's first stretch.
        run.along[1] = Meters::new((from - 0.5 * FINE).min(end.value()));
    }
    runs.push(run);
    Some(runs)
}

/// The rail of `cell` as it stands at `now` after two days under the weather as it is.
fn stood(weather: &WeatherWorld, now: Seconds, cell: (usize, usize)) -> Rail {
    let (east, north) = weather.middle(cell);
    let air = weather.weather(east, north).map_or(Kelvin::STANDARD_AMBIENT, |sample| sample.temperature);
    let mut surface = Surface::new(Column::rail(air), Film::default());
    surface.soak(weather, now, (east, north), &Film::default(), &HEAD, |_, around| low(around));
    let mut rail = Rail { surface, came: 0.0, wet: 0.0 };
    // What the two days left lies there whole.
    rail.came = rail.lying() / WET;
    rail.wet = rail.came.min(1.0);
    rail
}

#[cfg(test)]
mod tests;
