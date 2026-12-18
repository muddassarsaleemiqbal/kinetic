//! Saving and restoring the weather (`weather.md` §8.1): only the driver and the grid's tick are state, as the grid is
//! a pure function of the driver, the tick and the ground, so a restored world fills its grid again at that tick. A
//! world saved part way through a second's rows restores with every row at the last whole tick, and from the next
//! second on the two agree bit for bit.

use kn_units::{Meters, Seconds};
use kn_weather_synoptic::driver::PressureSystem;
use kn_weather_synoptic::{Ground, Settings, SynopticDriver};

use crate::world::{Globe, WeatherWorld};

/// The weather's saved state.
#[derive(Clone, Debug, PartialEq)]
pub struct Saved {
    /// What the driver was built from.
    pub settings: Settings,
    /// Where the map lies.
    pub globe: Globe,
    /// The driver's sub-steps since its spin-up began.
    pub steps: u64,
    /// The live systems.
    pub systems: Vec<PressureSystem>,
    /// The grid's last whole tick.
    pub tick: Seconds,
}

impl WeatherWorld {
    /// Its saved state.
    #[must_use]
    pub fn save(&self) -> Saved {
        Saved {
            settings: *self.driver.settings(),
            globe: self.globe,
            steps: self.driver.steps(),
            systems: self.driver.systems().to_vec(),
            tick: self.tick(),
        }
    }

    /// A world restored from `saved`, its grid of `size` × `size` cells `spacing` apart over `grounds` filled again.
    #[must_use]
    pub fn restore(saved: Saved, size: usize, spacing: Meters, grounds: Vec<Ground>) -> Self {
        let driver = SynopticDriver::from_parts(saved.settings, saved.steps, saved.systems);
        Self::from_driver(driver, saved.globe, saved.tick, (size, spacing, grounds))
    }
}
