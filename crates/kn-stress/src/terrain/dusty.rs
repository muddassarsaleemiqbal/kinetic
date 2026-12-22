//! The dust a site's wheels and wind raise off its dry ground (`kn_couple_dust`), 60 times a second.

use kn_couple_dust::{Blows, Dust, Wheel};
use kn_dust::Cloud;
use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::Terrain;
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, Seconds};

use super::Machine;

/// How often the dust steps, s, and the air's density.
const EVERY: f64 = 1.0 / 60.0;
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.2);

/// The dust over a site, and the wind on it 10 m up.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Dusty {
    dust: Dust,
    pub(super) wind: DVec3,
    since: f64,
}

impl Dusty {
    pub(super) fn new(wind: DVec3) -> Self {
        Self { dust: Dust::default(), wind, since: 0.0 }
    }

    pub(super) const fn cloud(&self) -> &Cloud {
        self.dust.cloud()
    }

    /// `dt` of `machines` rolling on `terrain`, `rain` falling.
    pub(super) fn step(
        &mut self,
        terrain: &Terrain,
        machines: &[Box<dyn Machine>],
        world: &World,
        (rain, dt): (MetersPerSecond, Seconds),
    ) {
        self.since += dt.value();
        // Half a step short, so that rounding never puts one off to the next.
        if self.since + 0.5 * dt.value() < EVERY {
            return;
        }
        let rolling: Vec<Wheel> = machines.iter().flat_map(|m| m.rolling(world)).collect();
        let blows = Blows { wind: self.wind, density: AIR, rain, rotors: &[] };
        self.dust.step(terrain.world(), &blows, &rolling, Seconds::new(core::mem::take(&mut self.since)));
    }
}
