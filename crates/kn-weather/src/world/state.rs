//! The world's weather and its cadence (`weather.md` §6, phases A to E; C and D are in [`super::phases`]). Phase A
//! takes the driver's 600 s sub-steps as the clock passes them; phase B spreads each second's grid tick over that
//! second's physics steps, a fixed slice of rows a step, all read at the tick's own time so the grid never mixes two
//! moments; a skip takes the same sub-steps, filling the grid at each, and last at its end.

use kn_units::{Meters, Radians, Seconds};
use kn_weather_lightning::{LightningStrikeEvent, Target};
use kn_weather_surface::Road;
use kn_weather_synoptic::{Grid, Ground, Sample, Settings, SynopticDriver};

use super::bursts::Burst;
use super::light::{Light, light};
use super::phases::Pass;
use crate::ground::Cover;

/// Where the map lies on the Earth.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Globe {
    /// The map's latitude.
    pub latitude: Radians,
    /// The map's longitude.
    pub longitude: Radians,
}

impl Default for Globe {
    fn default() -> Self {
        Self { latitude: Radians::new(50.0_f64.to_radians()), longitude: Radians::new(0.0) }
    }
}

/// The weather over one world.
#[derive(Clone, Debug, PartialEq)]
pub struct WeatherWorld {
    pub(crate) driver: SynopticDriver,
    pub(crate) grid: Grid,
    pub(crate) globe: Globe,
    /// The second whose tick the grid is filling, and the next row to fill.
    pub(crate) tick: Seconds,
    pub(crate) row: usize,
    /// The ground under each cell, row by row from the south-west, and the time it has been stepped to.
    pub(crate) covers: Vec<Cover>,
    pub(crate) covered: Seconds,
    /// The road the films drain as.
    pub(crate) road: Road,
    /// The downbursts blowing.
    pub(crate) bursts: Vec<Burst>,
    /// How far the wind over the map's middle has blown since the weather began, m east and north ([`super::broken`]).
    pub(crate) drifted: [f64; 2],
    /// What lightning can strike.
    pub(crate) targets: Vec<Target>,
    /// The storms' pace: their ground flashes come this many times as often (1 in play; a lab's or a bench's
    /// accelerated storm, `weather.md` §5.1).
    pub(crate) pace: f64,
    /// Strikes not yet taken.
    pub(crate) strikes: Vec<LightningStrikeEvent>,
}

impl WeatherWorld {
    /// A world's weather at time 0: a driver from `settings`, and a grid of `size` × `size` cells `spacing` apart
    /// over `grounds` (row by row from the south-west), filled.
    #[must_use]
    pub fn new(settings: Settings, globe: Globe, size: usize, spacing: Meters, grounds: Vec<Ground>) -> Self {
        let driver = SynopticDriver::new(settings);
        Self::from_driver(driver, globe, Seconds::new(0.0), (size, spacing, grounds))
    }

    /// A world's weather from a driver at `time` (its grid's last whole tick), the grid of `size` × `size` cells
    /// `spacing` apart over `grounds` filled at that tick.
    #[must_use]
    pub fn from_driver(
        driver: SynopticDriver,
        globe: Globe,
        time: Seconds,
        (size, spacing, grounds): (usize, Meters, Vec<Ground>),
    ) -> Self {
        let mut grid = Grid::new(size, spacing, grounds, &driver);
        let tick = Seconds::new(time.value().floor());
        if tick.value() > driver.time().value() {
            grid.evaluate(&driver, tick, 1);
        }
        let covers = vec![Cover::default(); size.saturating_mul(size)];
        Self {
            driver,
            grid,
            globe,
            tick,
            row: size,
            covers,
            covered: time,
            road: Road::default(),
            targets: Vec::new(),
            pace: 1.0,
            bursts: Vec::new(),
            drifted: [0.0; 2],
            strikes: Vec::new(),
        }
    }

    /// The time of the grid's last whole tick.
    #[must_use]
    pub fn tick(&self) -> Seconds {
        self.tick
    }

    /// The driver.
    #[must_use]
    pub fn driver(&self) -> &SynopticDriver {
        &self.driver
    }

    /// The grid.
    #[must_use]
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// One physics step ending at `time`, of `steps` a second: phase A, then this step's slice of phases B, C and D.
    pub fn step(&mut self, time: Seconds, steps: u32) {
        self.driver.advance_to(time);
        let second = Seconds::new(time.value().floor());
        if second.value() > self.tick.value() {
            self.tick = second;
            self.bursts.retain(|burst| burst.blows(second));
            self.row = 0;
            self.drift(Seconds::new(1.0));
        }
        let size = self.grid.size();
        let share = size.div_ceil(usize::try_from(steps.max(1)).unwrap_or(1));
        let end = self.row.saturating_add(share).min(size);
        if self.row < end {
            self.grid.evaluate_rows(&self.driver, self.tick, self.row, end);
            let pass = Pass { rows: (self.row, end), dt: Seconds::new(1.0), strike: true };
            self.ground_pass(self.tick, &pass);
            self.row = end;
        }
        self.covered = Seconds::new(self.covered.value().max(time.value()));
    }

    /// The weather at (`east`, `north`) on the map, from the grid.
    #[must_use]
    pub fn weather(&self, east: Meters, north: Meters) -> Option<Sample> {
        self.grid.at(east, north)
    }

    /// The light at (`east`, `north`) and `height` at `time`, under the grid's weather there.
    #[must_use]
    pub fn light(&self, time: Seconds, east: Meters, north: Meters, height: Meters) -> Option<Light> {
        let weather = self.weather(east, north)?;
        let calendar = &self.driver.settings().calendar;
        Some(light(calendar, time, self.globe.latitude, self.globe.longitude, height, &weather))
    }
}
