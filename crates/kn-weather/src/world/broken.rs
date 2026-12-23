//! Where the clouds of a deck are, and where its gaps (`weather-synoptic.md` §3.2, `weather-radiation.md` §2.3). A grid cell knows what share of
//! its sky each deck covers. What stands under it is in the sun or in a cloud's shadow, and goes from one to the other as the clouds drift
//! over.
//!
//! Each deck is a field of clumps: the sum of [`WAVES`] cosines of random direction, phase and length, which is near enough a normal
//! variable at any place (the central limit theorem), so the place is under cloud where its rank `Φ(f)` is less than the cover, and over any stretch of
//! many clumps the covered share is the cover's. The clumps are a few kilometres across in the low deck, as a boundary layer's rolls and cells
//! are, two to three times its depth apart (R. B. Stull, *An Introduction to Boundary Layer Meteorology*, 1988, §11.2), and wider the
//! higher the deck: 2 to 6 km, 4 to 12 and 8 to 24, estimates. They keep their shape while they drift.
//!
//! Where the air is unstable the thick middles of the low deck's clumps stand up as towers ([`kn_weather_synoptic::tower`]), kilometres high: over
//! them the deck reaches to their top, and their shadow falls that much further from under them.
//!
//! They go with the wind of their deck, taken as the surface wind over the map's middle times 1.8 (the share of the wind aloft that open land
//! leaves at 10 m, 0.55) for the low deck, and 2.5 and 4 for those over it, estimates.

use kn_math::det;
use kn_units::{Meters, Seconds, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_synoptic::Sample;

use super::light::{LOW_TOP, Light, decks, towering};
use super::state::WeatherWorld;

/// The waves a deck's clumps are summed of.
const WAVES: u64 = 12;
/// The shortest and the longest of them in each deck, m.
const LENGTHS: [(f64, f64); 3] = [(2_000.0, 6_000.0), (4_000.0, 12_000.0), (8_000.0, 24_000.0)];
/// Each deck's drift over the surface wind.
const DRIFTS: [f64; 3] = [1.8, 2.5, 4.0];
/// The middle deck's base and top, m over the ground (`weather-synoptic.md` §3.2).
const MIDDLE: (f64, f64) = (2_500.0, 6_000.0);
/// The high deck's middle, m.
const HIGH: f64 = 9_000.0;
/// The sun's lowest stand that a cloud's shadow is followed at, radians from straight up.
const LOW_SUN: f64 = 1.45;

/// A deck of cloud over a place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Deck {
    /// Its base and its top over the ground.
    pub base: Meters,
    /// Its top.
    pub top: Meters,
    /// Its water path where its cloud stands, liquid and ice, kg/m².
    pub path: f64,
}

/// 64 random bits from `n` (Steele, Lea and Flood's SplitMix64, 2014).
fn mixed(n: u64) -> u64 {
    let z = n.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A number from 0 to 1 from `n`.
fn unit(n: u64) -> f64 {
    f64::from(u32::try_from(mixed(n) >> 32).unwrap_or(0)) / 4_294_967_296.0
}

/// The rank, 0 to 1, of the place (`east`, `north`) among deck `deck`'s, by the clouds of `seed`: evenly spread over them.
fn rank(seed: u64, deck: u64, (east, north): (f64, f64)) -> f64 {
    let (short, long) = usize::try_from(deck).ok().and_then(|d| LENGTHS.get(d).copied()).unwrap_or(LENGTHS[0]);
    let sum: f64 = (0..WAVES)
        .map(|wave| {
            let n = seed ^ mixed(deck * WAVES * 3 + wave * 3 + 1);
            let way = core::f64::consts::TAU * unit(n);
            let number = core::f64::consts::TAU / (short + (long - short) * unit(n.wrapping_add(1)));
            let phase = core::f64::consts::TAU * unit(n.wrapping_add(2));
            det::cos(number * (east * det::cos(way) + north * det::sin(way)) + phase)
        })
        .sum();
    let waves = f64::from(u32::try_from(WAVES).unwrap_or(12));
    // Each cosine's variance is a half.
    normal_rank(sum / det::sqrt(0.5 * waves))
}

/// The share of a normal variable's values under `x`, to 1e-7 (M. Abramowitz and I. A. Stegun, *Handbook of Mathematical Functions*, 1964,
/// eq. 26.2.17).
fn normal_rank(x: f64) -> f64 {
    let t = 1.0 / (1.0 + 0.231_641_9 * x.abs());
    let sum = [1.330_274_429, -1.821_255_978, 1.781_477_937, -0.356_563_782, 0.319_381_530]
        .iter()
        .fold(0.0, |sum, b| (sum + b) * t);
    let over = det::exp(-0.5 * x * x) / det::sqrt(core::f64::consts::TAU) * sum;
    if x < 0.0 { over } else { 1.0 - over }
}

/// The decks over ground under `weather`, low, middle and high.
fn layers(weather: &Sample) -> [Deck; 3] {
    let base = towering(weather).0;
    let spans = [(base.value(), LOW_TOP), MIDDLE, (HIGH, HIGH)];
    let mut out = [Deck::default(); 3];
    for ((deck, layer), (base, top)) in out.iter_mut().zip(decks(weather)).zip(spans) {
        *deck = Deck { base: Meters::new(base), top: Meters::new(top), path: layer.water.value() };
    }
    out
}

impl WeatherWorld {
    /// Lets the clouds drift for `dt` in the wind over the map's middle.
    pub(super) fn drift(&mut self, dt: Seconds) {
        let middle = Meters::new(0.5 * super::phases::real(self.grid.size()) * self.grid.spacing().value());
        if let Some(sample) = self.weather(middle, middle) {
            self.drifted[0] += sample.wind.east.value() * dt.value();
            self.drifted[1] += sample.wind.north.value() * dt.value();
        }
    }

    /// Whether deck `deck`'s cloud (0 the low, 1 the middle, 2 the high) stands straight over (`east`, `north`), where it covers `cover` of the sky.
    fn stands(&self, deck: usize, (east, north): (f64, f64), cover: f64) -> bool {
        let gone = DRIFTS.get(deck).copied().unwrap_or(1.0);
        let at = (east - gone * self.drifted[0], north - gone * self.drifted[1]);
        let n = u64::try_from(deck).unwrap_or(0);
        rank(self.driver.settings().seed, n, at) < cover
    }

    /// The decks whose cloud stands straight over (`east`, `north`) now, low, middle and high; none where a gap does.
    #[must_use]
    pub fn overhead(&self, east: Meters, north: Meters) -> [Option<Deck>; 3] {
        let Some(sample) = self.weather(east, north) else { return [None; 3] };
        let layers = layers(&sample);
        let mut out = [None; 3];
        for (k, (out, (deck, cover))) in out.iter_mut().zip(layers.into_iter().zip(sample.cloud)).enumerate() {
            *out = self.stands(k, (east.value(), north.value()), cover).then_some(deck);
        }
        if let (base, Some(t)) = towering(&sample)
            && self.stands(0, (east.value(), north.value()), t.cover)
        {
            out[0] = Some(Deck { base, top: t.top, path: t.water.value() });
        }
        out
    }

    /// The light at (`east`, `north`) and `height` at `time` as a thing there has it: [`Self::light`]'s, but for the sun's own beam, which
    /// each deck's cloud between it and the sun dims and its gaps let through whole. Over time or over many places it is
    /// [`Self::light`]'s.
    #[must_use]
    pub fn sunlit(&self, time: Seconds, east: Meters, north: Meters, height: Meters) -> Option<Light> {
        let light = self.light(time, east, north, height)?;
        let (zenith, sample) = (light.sun.zenith.value(), self.weather(east, north)?);
        if zenith >= LOW_SUN {
            return Some(light);
        }
        let (up, toward) = (det::cos(zenith), light.sun.azimuth.value());
        let slope = det::sin(zenith) / up;
        let (mut beam, mut mean) = (1.0, 1.0);
        let (base, towers) = towering(&sample);
        let tower = towers.map(|t| (0, Deck { base, top: t.top, path: t.water.value() }, t.cover));
        let decks = (0..).zip(layers(&sample)).zip(sample.cloud).map(|((k, deck), cover)| (k, deck, cover));
        for (k, deck, cover) in decks.chain(tower) {
            let cover = cover.clamp(0.0, 1.0);
            let passes = det::exp(
                -kn_weather_radiation::CloudLayer { cover, water: kn_units::KilogramsPerSquareMeter::new(deck.path) }
                    .depth()
                    / up,
            );
            mean *= 1.0 - cover + cover * passes;
            let off = slope * 0.5 * (deck.base.value() + deck.top.value());
            let at = (east.value() + off * det::sin(toward), north.value() + off * det::cos(toward));
            if self.stands(k, at, cover) {
                beam *= passes;
            }
        }
        let (was, diffuse) = (light.sunlight.direct.value(), light.sunlight.diffuse);
        let direct = if mean > 0.0 { was * beam / mean } else { was };
        let sunlight = Irradiance {
            direct: WattsPerSquareMeter::new(direct),
            global: WattsPerSquareMeter::new(diffuse.value() + direct * up),
            diffuse,
        };
        Some(Light { sunlight, ..light })
    }
}

#[cfg(test)]
mod tests;
