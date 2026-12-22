//! A gritter (`weather-precip.md` §2.4): a hopper of salt over a spinning disc that throws it in a band across the road, as much
//! to each square metre at any speed, as its controls feed the disc by the road gone over. What falls on a bridge's deck lies on
//! the deck ([`Spans`]) and what falls beside it on the ground's patches ([`Feed`]); none is lost: it is thrown
//! damped with brine, as gritters throw it so that it does not bounce off.

use kn_math::{DVec3, det};
use kn_physics::World;
use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, RadiansPerSecond};
use kn_weather::WeatherWorld;

use crate::{Feed, Spans};

/// The road a gritter goes over between two throws, m, and how far apart across its band what it throws is laid.
const THROW: f64 = 0.5;
const APART: f64 = 0.5;
/// Standard gravity, m/s².
const GRAVITY: f64 = 9.806_65;

/// A gritter's spreader.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gritter {
    /// The salt it is set to lay on each square metre: 10 to 20 g before a frost, 40 g before snow (UK Roads Liaison
    /// Group, *Well-maintained Highways*, 2005, appendix H).
    pub rate: KilogramsPerSquareMeter,
    /// How wide a band it throws.
    pub width: Meters,
    /// The salt left in its hopper.
    pub hopper: Kilograms,
    /// The road it has gone over since its last throw, m.
    #[serde(default)]
    gone: f64,
}

/// The road a gritter throws on.
pub struct Gritted<'a> {
    /// The weather over it.
    pub weather: &'a WeatherWorld,
    /// The ground's roads.
    pub feed: &'a mut Feed,
    /// The bridges' decks.
    pub spans: &'a mut Spans,
    /// The world the decks stand in.
    pub world: &'a World,
}

impl Gritter {
    /// A spreader set to `rate` over a band `width` wide, `hopper` of salt in it.
    #[must_use]
    pub const fn new(rate: KilogramsPerSquareMeter, width: Meters, hopper: Kilograms) -> Self {
        Self { rate, width, hopper, gone: 0.0 }
    }

    /// How fast a level disc of `radius`, `height` over the road, turns to throw to the edges of its band: what leaves its rim at
    /// `ω r` is in the air for `√(2 h / g)`, the air's own hold on the grains left out.
    #[must_use]
    pub fn spins(&self, radius: Meters, height: Meters) -> RadiansPerSecond {
        let reach = 0.5 * self.width.value();
        let falls = det::sqrt(2.0 * det::max(height.value(), 1e-3) / GRAVITY);
        RadiansPerSecond::new(reach / falls / det::max(radius.value(), 1e-3))
    }

    /// It goes `moved` on, the middle of its band on the road at `at` and lying along `across` (world, any length), and throws on
    /// `road`; the salt that left its hopper. An empty hopper throws none.
    pub fn go(&mut self, moved: Meters, (at, across): (DVec3, DVec3), road: &mut Gritted<'_>) -> Kilograms {
        self.gone += det::max(moved.value(), 0.0);
        if self.gone < THROW {
            return Kilograms::new(0.0);
        }
        let asked = self.rate.value() * self.width.value() * core::mem::take(&mut self.gone);
        let thrown = det::max(det::min(asked, self.hopper.value()), 0.0);
        if thrown <= 0.0 {
            return Kilograms::new(0.0);
        }
        let across = across.normalize_or_zero();
        let count = det::max((self.width.value() / APART).round(), 1.0);
        let (each, wide) = (thrown / count, self.width.value() / count);
        let mut laid = 0.0;
        let mut n = 0.5;
        while n < count {
            let point = at + across * ((n - 0.5 * count) * wide);
            if road.takes(point, Kilograms::new(each)) {
                laid += each;
            }
            n += 1.0;
        }
        self.hopper -= Kilograms::new(laid);
        Kilograms::new(laid)
    }
}

impl Gritted<'_> {
    /// `salt` lands at `at`: on the deck there, or else on the ground's patch. False off the weather's map.
    fn takes(&mut self, at: DVec3, salt: Kilograms) -> bool {
        match self.spans.under(self.world, at) {
            Some(deck) => self.spans.strew(self.weather, self.feed, (self.world, deck), salt),
            None => self.feed.strew(self.weather, (Meters::new(at.x), Meters::new(at.z)), salt),
        }
    }
}

#[cfg(test)]
mod tests;
