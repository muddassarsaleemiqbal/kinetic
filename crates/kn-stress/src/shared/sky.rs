//! The weather over the island and what it reaches on the site: the rain, the drying and the films on its ground each
//! second, the lightning on the town's lines, and the air the vehicles stand in (`weather.md` §6).

use kn_atmo::Air;
use kn_couple_machines::{IntakeAir, IntakeMouth, intake_air};
use kn_couple_weather::drift::{Blow, EVERY, drift};
use kn_couple_weather::{Feed, Gusts, GustsSaved, air_weather, terrain_weather};
use kn_math::DVec3;
use kn_units::{Meters, Seconds};
use kn_weather::{Saved, WeatherWorld};
use kn_weather_lightning::{LightningStrikeEvent, Target};
use kn_weather_synoptic::Sample;

use crate::terrain::Works;
use crate::weather::Scenario;
use crate::weather::scenario::{SIDE, SPACING, real};
use crate::weather::storm::{ground_at, still_air};

/// Steps a second, over which the weather's tick is spread.
const STEPS: u32 = 240;
/// The seed the weather is spun from.
const SEED: u64 = 0x5EED;
/// The weather: a low's warm sector on a summer afternoon, its showers and its thunderstorms.
const SCENARIO: Scenario = Scenario::Thunderstorm;
/// Where the site stands on the map, as a share of its width east and north: inland on the island's south-west
/// lowland, its ground 26 m up, 45 km from the mountain's top.
const PLACE: f64 = 0.25;
/// An engine's intake over the ground, m.
const MOUTH: f64 = 2.0;

/// What a save keeps of the sky.
pub(super) type Kept = (Saved, Feed, GustsSaved);

/// The weather over the site.
pub(super) struct Sky {
    weather: WeatherWorld,
    start: Seconds,
    at: (Meters, Meters),
    feed: Feed,
    gusts: Gusts,
    targets: Vec<Target>,
}

impl Sky {
    /// The weather over the site at its start.
    pub(super) fn new() -> Self {
        let place = Meters::new(PLACE * real(SIDE) * SPACING);
        let feed = Feed::new(Meters::new(-place.value()), place, kn_weather_surface::Road::default());
        Self {
            weather: SCENARIO.world(SIDE, SEED),
            start: SCENARIO.start(),
            at: (place, place),
            feed,
            gusts: Gusts::new(SEED, Meters::new(-place.value()), place),
            targets: Vec::new(),
        }
    }

    /// Where the site stands on the map, east and north.
    pub(super) const fn place(&self) -> (Meters, Meters) {
        self.at
    }

    /// The site's ground above the sea.
    pub(super) fn ground(&self) -> Meters {
        ground_at(&self.weather, self.at)
    }

    /// Lets the lightning strike `targets`, their tops above the ground raised to the map's heights.
    pub(super) fn aim(&mut self, targets: Vec<Target>) {
        let raised = |t: Target| Target { top: t.top + ground_at(&self.weather, (t.east, t.north)), ..t };
        self.targets = targets.into_iter().map(raised).collect();
        self.weather.set_targets(self.targets.clone());
    }

    /// The time at step `step` from the start.
    pub(super) fn time(&self, step: u64) -> Seconds {
        Seconds::new(self.start.value() + crate::time_of(step, crate::DT_COUPLED))
    }

    /// The weather's slice of the step ending at step `step`; each whole second its rain and drying over `works` and
    /// its films and snow on their ground. What it struck.
    pub(super) fn step(&mut self, step: u64, works: &mut Works) -> Vec<LightningStrikeEvent> {
        let now = self.time(step);
        self.weather.step(now, STEPS);
        self.gusts.step(&self.weather, now, self.at);
        if step.is_multiple_of(u64::from(STEPS)) {
            self.rain(now, works);
            self.feed.lay(&self.weather, now, works.terrain_mut());
        }
        let minute = u64::from(STEPS) * 60;
        if step.is_multiple_of(minute)
            && let Some(blow) = Blow::at(&self.weather, self.at.0, self.at.1)
        {
            drift(works.terrain_mut(), &blow, EVERY, step / minute);
        }
        self.weather.take_strikes()
    }

    /// The weather over the site, once each whole second.
    pub(super) fn sample(&self, step: u64) -> Option<Sample> {
        step.is_multiple_of(u64::from(STEPS)).then(|| self.weather.weather(self.at.0, self.at.1)).flatten()
    }

    /// Sets `works` under the weather at `now`.
    pub(super) fn rain(&self, now: Seconds, works: &mut Works) {
        if let Some(sample) = self.weather.weather(self.at.0, self.at.1) {
            works.set_weather(terrain_weather(&sample, &self.weather.sky(now)));
        }
    }

    /// The air over the site.
    pub(super) fn air(&self) -> Air<'_> {
        let mut air = still_air();
        if let Some(sample) = self.weather.weather(self.at.0, self.at.1) {
            air_weather(&sample, self.ground()).apply(&mut air);
        }
        self.gusts.apply(&mut air);
        air
    }

    /// The air the site's engines take in at step `step`, 2 m over its ground and out of the wind's push.
    pub(super) fn intake(&self, step: u64) -> IntakeAir {
        let ground = self.ground();
        let mouth = IntakeMouth::still(DVec3::Y * (ground.value() + MOUTH), DVec3::Y, ground);
        intake_air(&self.air(), &mouth, self.time(step))
    }

    /// What a save keeps.
    pub(super) fn kept(&self) -> Kept {
        (self.weather.save(), self.feed.clone(), self.gusts.saved())
    }

    /// Takes back what [`Sky::kept`] gave: the weather made afresh from its save over this map, its targets set again.
    pub(super) fn restore(&mut self, (weather, feed, gusts): Kept) {
        let grid = self.weather.grid();
        let (size, spacing, grounds) = (grid.size(), grid.spacing(), grid.grounds().to_vec());
        self.weather = WeatherWorld::restore(weather, size, spacing, grounds);
        self.weather.set_targets(self.targets.clone());
        self.feed = feed;
        self.gusts.restore(gusts);
    }

    /// Adds the weather's grid, driver and ground to a hash.
    pub(super) fn mix(&self, h: &mut crate::Hasher) {
        h.u64(self.weather.grid().digest());
        h.u64(self.weather.driver().digest());
        for cover in self.weather.covers() {
            for x in [cover.film.water, cover.film.ice, cover.film.salt, cover.snow.water] {
                h.f64(x.value());
            }
        }
    }
}
