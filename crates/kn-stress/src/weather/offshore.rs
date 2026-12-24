//! W5's boats and helicopters off the island's west coast (`weather.md` §5.1): AW6's craft on the sea the weather's wind
//! raises there and in its air. The sea starts as the wind at the start has it full grown, then grows, falls and turns
//! with the wind each second (`kn_couple_weather::WindSea`), its waves the same ones all along.

use kn_atmo::wind::sea_roughness;
use kn_couple_weather::{Gusts, GustsSaved, WindSea, air_weather, fetch, under_decks};
use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_water_surface::SeaState;
use kn_weather::WeatherWorld;

use super::storm::{BLOWS, still_air};
use crate::Hasher;
use crate::air_water::{AirWaterScene, Scene, Sea, offshore};
use crate::save::{Whole, part};

/// Whole seconds between two states of the sea handed to its waves: a gale's sea grows by under a part in a thousand
/// meanwhile.
const EVERY: u64 = 10;

/// The craft, where they are on the map and the sea under them.
pub struct Offshore {
    scene: Scene,
    at: (Meters, Meters),
    sea: WindSea,
    /// The state the scene's waves have now.
    waves: SeaState,
    /// The gusts the craft fly and sail in, the scene's middle at `at`.
    gusts: Gusts,
}

/// The wind at `at` over the sea, world axes.
fn wind(weather: &WeatherWorld, at: (Meters, Meters)) -> DVec3 {
    weather.weather(at.0, at.1).map_or(DVec3::ZERO, |s| air_weather(&s, Meters::new(0.0)).wind10)
}

impl Offshore {
    /// `scale` times AW6's boats and helicopters at `at` on the map, on the sea `weather` has raised there.
    #[must_use]
    pub fn new(weather: &WeatherWorld, at: (Meters, Meters), scale: u32) -> Self {
        let blows = wind(weather, at);
        let sea = WindSea::grown(blows, fetch(weather.grid(), at, blows));
        let waves = sea.state();
        let gusts = Gusts::new(BLOWS, Meters::new(-at.0.value()), at.1);
        Self { scene: offshore(scale, Sea::of(&waves)), at, sea, waves, gusts }
    }

    /// Whole second `n` of `weather` passes over the sea.
    pub(super) fn second(&mut self, weather: &WeatherWorld, n: u64) {
        let blows = wind(weather, self.at);
        self.sea.blow(blows, fetch(weather.grid(), self.at, blows), Seconds::new(1.0));
        if n.is_multiple_of(EVERY) {
            self.waves = self.sea.state();
            self.scene.follow(&self.waves);
        }
    }

    /// One 240 Hz step in the air of `weather`.
    pub(super) fn step(&mut self, weather: &WeatherWorld, now: Seconds) {
        let mut air = still_air();
        if let Some(sample) = weather.weather(self.at.0, self.at.1) {
            under_decks(air_weather(&sample, Meters::new(0.0)), weather, self.at, Meters::new(0.0)).apply(&mut air);
        }
        self.gusts.step(weather, now, self.at);
        self.gusts.apply(&mut air);
        air.roughness = sea_roughness(MetersPerSecond::new(air.wind10.length()));
        let _ = self.scene.step_in(Some(&air));
    }

    /// The sea its wind has raised.
    #[must_use]
    pub const fn sea(&self) -> &WindSea {
        &self.sea
    }

    /// Where on the map the craft are.
    pub(super) const fn at(&self) -> (Meters, Meters) {
        self.at
    }

    /// The craft's world.
    #[must_use]
    pub const fn scene(&self) -> &Scene {
        &self.scene
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&(Whole::save(&self.scene)?, self.sea, self.state(), self.gusts.saved()), "the craft offshore")
    }

    /// The state the waves have, as numbers.
    fn state(&self) -> [f64; 3] {
        [self.waves.wind.value(), self.waves.fetch.value(), self.waves.heading.value()]
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (scene, sea, [wind, fetch, heading], gusts): (Vec<u8>, WindSea, [f64; 3], GustsSaved) =
            part::read(bytes, "the craft offshore")?;
        self.sea = sea;
        self.gusts.restore(gusts);
        self.waves.wind = kn_units::MetersPerSecond::new(wind);
        self.waves.fetch = Meters::new(fetch);
        self.waves.heading = kn_units::Radians::new(heading);
        self.scene.follow(&self.waves);
        Whole::load(&mut self.scene, &scene)
    }

    pub(super) fn mix(&self, h: &mut Hasher) {
        h.u64(AirWaterScene::hash(&self.scene));
        h.f64(self.sea.height().value());
    }
}
