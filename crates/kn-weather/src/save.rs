//! Saving and restoring the weather (`weather.md` §8.1): the driver, the grid's tick and the ground's cover are state,
//! and so are the grid's cells and the row it is filling: part way through a second the rows below that row hold the
//! new tick and the rest the last one, and the ground under each row has taken its pass or not. A save without them
//! (refilling the whole grid at the tick, as the first save did) parted from its original for good, since the cover
//! took a different second's weather in the rows not yet filled (decisions §486). A restored world goes on bit for
//! bit. The road, the lightning's targets, the storms' pace and strikes not yet
//! taken belong to the game, which sets them again.

use kn_units::{Meters, Seconds};
use kn_weather_synoptic::driver::PressureSystem;
use kn_weather_synoptic::{Ground, Settings, SynopticDriver};

use crate::ground::Cover;
use crate::world::{Burst, Globe, WeatherWorld};

/// The weather's saved state.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The ground's cover in every cell, row by row from the south-west.
    pub covers: Vec<Cover>,
    /// The time the cover has been stepped to.
    pub covered: Seconds,
    /// The next row of the grid to fill this second.
    pub row: usize,
    /// The downbursts blowing.
    pub bursts: Vec<Burst>,
    /// How far the clouds have drifted, m east and north.
    pub drifted: [f64; 2],
    /// The grid's cells as they stand, row by row from the south-west.
    pub cells: Vec<kn_weather_synoptic::Sample>,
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
            covers: self.covers().to_vec(),
            covered: self.covered,
            row: self.row,
            bursts: self.bursts.clone(),
            drifted: self.drifted,
            cells: self.grid.cells().to_vec(),
        }
    }

    /// A world restored from `saved`, its grid of `size` × `size` cells `spacing` apart over `grounds` filled again;
    /// a saved cover of another size is dropped for bare ground.
    #[must_use]
    pub fn restore(saved: Saved, size: usize, spacing: Meters, grounds: Vec<Ground>) -> Self {
        let driver = SynopticDriver::from_parts(saved.settings, saved.steps, saved.systems);
        let mut world = Self::from_driver(driver, saved.globe, saved.tick, (size, spacing, grounds));
        if saved.covers.len() == world.covers.len() {
            world.covers = saved.covers;
            world.covered = saved.covered;
        }
        (world.bursts, world.drifted) = (saved.bursts, saved.drifted);
        if world.grid.set_cells(saved.cells) {
            world.row = saved.row.min(world.grid.size());
        }
        world
    }
}
