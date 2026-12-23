//! Bench 3's chart of a coast (`docs/decisions.md` §1184): 24 km by 16 of it at a thousandth of its size, the tide over it raised by the moon and the sun where they stand
//! ([`kn_couple_weather::Harbour`]), an hour to the second. A headland, an island with a narrow sound behind it and a bay with a small mouth shape the streams ([`kn_water_surface::Coast`]);
//! floats go with them, out and back by the tide, or away down the coast where a wind blows along it.

use kn_couple_weather::Harbour;
use kn_math::{DQuat, DVec3, det};
use kn_physics::Pose;
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, Radians, Seconds};
use kn_water_surface::Tide;
use kn_water_surface::water::{Coast, drift};
use kn_weather_radiation::moon::{Moon, equatorial, hour_angle};
use kn_weather_radiation::sun::{Place, julian_day};

/// The chart's cells, m, how many of them, and its corner of least `x` and `z`, m.
const CELL: f64 = 500.0;
const SIZE: [usize; 2] = [48, 32];
const CORNER: [f64; 2] = [-12_000.0, -8_000.0];
/// How much smaller the chart is than the coast, and its heights.
const SCALE: f64 = 1e-3;
const UPRIGHT: f64 = 0.05;
/// How much time goes by in a second, s.
const RUNS: f64 = 3600.0;
/// Where it is, and how its coast answers the moon and the sun (about Brest's figures).
const WHERE: (f64, f64) = (48.4, -4.5);
const ANSWERS: Harbour = Harbour {
    lunar: (Meters::new(2.05), Seconds::new(3.5 * 3600.0)),
    solar: (Meters::new(0.75), Seconds::new(4.7 * 3600.0)),
};
/// Two days in 2026, from its start: March's springs, two days after the new moon of the 19th, and the neaps a week on.
const DAYS: [f64; 2] = [78.5, 85.9];
/// The wind along the coast, m/s.
const WIND: f64 = 14.0;
/// The arrows stand every so many cells, and are so long for a stream of a metre a second, m on the chart.
const EVERY: usize = 2;
const ARROW: f64 = 1.1;
/// The places it reads the stream at: off the headland, in the sound behind the island and in the bay's mouth, m.
const READS: [(f64, f64); 3] = [(-5_250.0, -250.0), (5_250.0, -2_250.0), (250.0, -3_250.0)];
/// Where the floats are let go, m.
const FLOATS: [(f64, f64); 8] = [
    (-9_000.0, 1_000.0),
    (-6_500.0, 500.0),
    (-4_000.0, 1_500.0),
    (-1_000.0, 0.0),
    (1_000.0, 2_000.0),
    (3_000.0, -2_200.0),
    (6_000.0, 3_000.0),
    (400.0, -3_400.0),
];

/// What it is run in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Tides {
    /// Springs, in a calm.
    #[default]
    Springs,
    /// Neaps, in a calm.
    Neaps,
    /// Neaps, with a wind along the coast.
    Windy,
}

/// What it reads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Runs {
    /// The days gone in the year.
    pub day: f64,
    /// The tide over the mean sea level, m, and its rise, m an hour.
    pub tide: [f64; 2],
    /// The height the moon's tide and the sun's reach together, and apart, m.
    pub reach: [f64; 2],
    /// The share of the moon that is lit.
    pub lit: f64,
    /// The streams off the headland, in the sound and in the bay's mouth, m/s.
    pub streams: [f64; 3],
}

/// The chart.
pub struct Firth {
    /// What it is run in.
    pub run: Tides,
    coast: Coast,
    clock: f64,
    floats: Vec<DVec3>,
}

impl Default for Firth {
    fn default() -> Self {
        Self::new(Tides::Springs)
    }
}

/// The sea's depth at (`x`, `z`) of the coast, m; none on land. The shore runs along `x`, the land to `−z`.
fn deep(x: f64, z: f64) -> f64 {
    let (x, z) = (x * SCALE, z * SCALE);
    let within = |v: f64, a: f64, b: f64| v > a && v < b;
    let headland = within(x, -6.5, -4.0) && z < -0.5;
    let island = det::hypot((x - 5.5) / 3.0, (z + 0.5) / 1.3) < 1.0;
    let bay = within(x, -3.0, 6.5) && within(z, -7.5, -4.0) || within(x, 0.0, 1.0) && within(z, -4.5, -2.5);
    if headland || island || (z < -3.0 && !bay) {
        0.0
    } else if z < -3.0 {
        9.0
    } else {
        12.0 + 3.0 * (z + 3.0)
    }
}

fn place() -> Place {
    let (latitude, longitude) = WHERE;
    Place {
        latitude: Radians::new(latitude.to_radians()),
        longitude: Radians::new(longitude.to_radians()),
        pressure: Pascals::new(101_325.0),
        temperature: Kelvin::from_celsius(12.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
    }
}

impl Firth {
    /// The chart with its floats let go, run so.
    #[must_use]
    pub fn new(run: Tides) -> Self {
        let [springs, neaps] = DAYS;
        let day = if run == Tides::Springs { springs } else { neaps };
        let coast = Coast::new(CORNER.map(Meters::new), Meters::new(CELL), SIZE, deep);
        let floats = FLOATS.map(|(x, z)| DVec3::new(x, 0.0, z)).to_vec();
        Self { run, coast, clock: day * 86_400.0, floats }
    }

    /// The next way to run it.
    pub fn act(&mut self) {
        *self = Self::new(match self.run {
            Tides::Springs => Tides::Neaps,
            Tides::Neaps => Tides::Windy,
            Tides::Windy => Tides::Springs,
        });
    }

    fn tide(&self) -> Tide {
        ANSWERS.tide(Seconds::new(self.clock), &place())
    }

    /// The stream at a place with the tide rising at `rate`.
    fn stream(&self, at: (f64, f64), rate: MetersPerSecond) -> DVec3 {
        let wind = if self.run == Tides::Windy { DVec3::X * WIND } else { DVec3::ZERO };
        self.coast.current(at, rate, drift(wind, DVec3::X))
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = RUNS / 60.0;
        let rate = self.tide().rate(Seconds::new(self.clock));
        let [cx, cz] = CORNER;
        let gone = |p: DVec3| p.x < cx || p.z < cz || p.x > -cx || p.z > -cz;
        for n in 0..self.floats.len() {
            let Some(p) = self.floats.get(n).copied() else { continue };
            // By the stream half a step on (the midpoint rule); one that comes ashore stays where it is till the stream takes it off.
            let half = p + self.stream((p.x, p.z), rate) * (0.5 * dt);
            let next = p + self.stream((half.x, half.z), rate) * dt;
            let next = if gone(next) {
                FLOATS.get(n).map_or(p, |(x, z)| DVec3::new(*x, 0.0, *z))
            } else if deep(next.x, next.z) > 0.0 {
                next
            } else {
                p
            };
            if let Some(float) = self.floats.get_mut(n) {
                *float = next;
            }
        }
        self.clock += dt;
    }

    /// What it reads.
    #[must_use]
    pub fn reading(&self) -> Runs {
        let now = Seconds::new(self.clock);
        let tide = self.tide();
        let rate = tide.rate(now);
        let (moon, sun) = (tide.m2.0.value(), tide.s2.0.value());
        Runs {
            day: self.clock / 86_400.0,
            tide: [tide.level(now).value(), rate.value() * 3600.0],
            reach: [moon, sun],
            lit: Moon::at(now, &place()).illuminated,
            streams: READS.map(|at| self.stream(at, rate).length()),
        }
    }

    /// The water's height on the chart, m.
    #[must_use]
    pub fn level(&self) -> f64 {
        self.tide().level(Seconds::new(self.clock)).value() * UPRIGHT
    }

    /// Where the floats are, on the coast, m.
    #[must_use]
    pub fn floats(&self) -> &[DVec3] {
        &self.floats
    }

    /// The land, a row of it at a time, as boxes on the chart: size, m, and place.
    #[must_use]
    pub fn land() -> Vec<(DVec3, Pose)> {
        let [cx, cz] = CORNER;
        let tall = 1.0;
        let mut out = Vec::new();
        for row in 0..SIZE[1] {
            let z = cz + (count(row) + 0.5) * CELL;
            let mut from = None;
            for n in 0..=SIZE[0] {
                let x = cx + (count(n) + 0.5) * CELL;
                let dry = n < SIZE[0] && deep(x, z) <= 0.0;
                match (dry, from) {
                    (true, None) => from = Some(x),
                    (false, Some(first)) => {
                        let size = DVec3::new(x - first, 0.0, CELL) * SCALE + DVec3::Y * tall;
                        let middle = DVec3::new(0.5 * (first + x - CELL), 0.0, z) * SCALE;
                        // It stands 0.3 m over the mean sea.
                        out.push((size, Pose::at(middle + DVec3::Y * (0.3 - 0.5 * tall))));
                        from = None;
                    }
                    _ => {}
                }
            }
        }
        out
    }

    /// The streams as arrows' shafts and heads on the water, as boxes: size, m, and place.
    #[must_use]
    pub fn arrows(&self) -> Vec<(DVec3, Pose)> {
        let rate = self.tide().rate(Seconds::new(self.clock));
        let lies = self.level() + 0.02;
        let [cx, cz] = CORNER;
        let mut out = Vec::new();
        for row in (1..SIZE[1]).step_by(EVERY) {
            for n in (1..SIZE[0]).step_by(EVERY) {
                let (x, z) = (cx + (count(n) + 0.5) * CELL, cz + (count(row) + 0.5) * CELL);
                if deep(x, z) <= 0.0 {
                    continue;
                }
                let v = self.stream((x, z), rate);
                let long = det::clamp(v.length() * ARROW, 0.02, 1.4);
                let way = v.normalize_or(DVec3::X);
                let turn = DQuat::from_rotation_arc(DVec3::X, way);
                let at = DVec3::new(x * SCALE, lies, z * SCALE);
                out.push((DVec3::new(long, 0.015, 0.05), Pose::new(at, turn)));
                out.push((DVec3::new(0.12, 0.02, 0.12), Pose::new(at + way * (0.5 * long), turn)));
            }
        }
        out
    }

    /// The floats, as boxes on the chart: size, m, and place.
    #[must_use]
    pub fn buoys(&self) -> Vec<(DVec3, Pose)> {
        let lies = self.level() + 0.12;
        let on = |p: &DVec3| (DVec3::new(0.16, 0.3, 0.16), Pose::at(DVec3::new(p.x * SCALE, lies, p.z * SCALE)));
        self.floats.iter().map(on).collect()
    }

    /// Where the moon and the sun stand round the chart by their hour angles, on the chart, m, and the way the sun lights the moon.
    #[must_use]
    pub fn sky(&self) -> [DVec3; 2] {
        let place = place();
        let now = Seconds::new(self.clock);
        let julian = julian_day(now);
        let moon = equatorial(julian);
        let hours = [
            hour_angle(julian, place.longitude, moon.right_ascension),
            kn_weather_radiation::Sun::at(now, &place).hour_angle,
        ];
        // They rise over the east, +x, and are highest to the south.
        hours.map(|h| {
            let (sin, cos) = det::sin_cos(h.value());
            DVec3::new(-11.0 * sin, 8.0 * cos, 0.0)
        })
    }
}

/// A count as a number.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Thirteen hours of it an hour at a time, and where the floats got to at their farthest and at last, m.
    fn runs(run: Tides) -> ([f64; 3], f64, [f64; 2]) {
        let mut f = Firth::new(run);
        let (mut most, mut high) = ([0.0_f64; 3], 0.0_f64);
        let from = f.floats()[4];
        let mut farthest = 0.0_f64;
        for _ in 0..745 {
            f.frame();
            let r = f.reading();
            most = [0, 1, 2].map(|n| most[n].max(r.streams[n]));
            high = high.max(r.tide[0]);
            farthest = farthest.max((f.floats()[4] - from).length());
        }
        println!(
            "{run:?} {most:.2?} m/s, high {high:.2} m, float {farthest:.0} m, {:.0} at last, {:.2?}",
            (f.floats()[4] - from).length(),
            f.reading()
        );
        (most, high, [farthest, (f.floats()[4] - from).length()])
    }

    /// Springs run over twice as hard as neaps, hardest in the narrow places; a float goes out with the tide and back in a calm, and away down the coast in the wind.
    #[test]
    fn the_moon_drives_the_streams() {
        let [springs, neaps, windy] = [Tides::Springs, Tides::Neaps, Tides::Windy].map(runs);
        for n in 0..3 {
            assert!(springs.0[n] > 1.6 * neaps.0[n], "{springs:?} {neaps:?}");
        }
        assert!(springs.1 > 2.5 && neaps.1 < 1.8);
        assert!(springs.2[1] < 0.35 * springs.2[0] && windy.2[1] > 3_000.0, "{springs:?} {windy:?}");
    }
}
