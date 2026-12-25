//! Rivers that rise with the weather (`weather-precip.md` §1.2, `air-water-hydro.md` §2.1): the rain and the snowmelt on
//! the land above a river reach it through the land's two stores ([`Basin`]), its flow goes down its [`Reach`] as a flood
//! wave does, and what its channel cannot hold lies over its banks. The reach is what `kn_water_surface::sample_water`
//! reads, so a ford is deeper and faster hours after the storm, a low road goes under and a hull floats off.
//!
//! **The land above** is found on the weather's own map: water leaves a cell for the lowest of its eight neighbours by
//! slope (O'Callaghan & Mark, *Computer Vision, Graphics, and Image Processing* 28, 1984), and a river's catchment is
//! every cell whose water comes to its mouth.
//!
//! What the air dries as it falls ([`drying`]) never reaches the river.

use kn_units::{CubicMetersPerSecond, KilogramsPerSquareMeterSecond, Meters, Seconds, SquareMeters};
use kn_water_surface::Reach;
use kn_weather::WeatherWorld;
use kn_weather::ground::{Cover, Sky, drying};
use kn_weather_surface::Basin;
use kn_weather_synoptic::{Ground, PrecipKind, Sample};

/// The land whose water comes to one place.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Catchment {
    /// Its cells in the weather's grid, in order.
    cells: Vec<usize>,
}

/// The cell each cell's water runs to on a square map `size` cells a side: its neighbour down the steepest slope, or
/// none for a hollow and for the sea.
fn downhill(grounds: &[Ground], size: usize) -> Vec<Option<usize>> {
    let height = |column: usize, row: usize| {
        let index = row.checked_mul(size)?.checked_add(column)?;
        (column < size).then(|| grounds.get(index).map(|g| (index, g.height.value())))?
    };
    let runs = |(index, ground): (usize, &Ground)| {
        if ground.coast.value() <= 0.0 {
            return None;
        }
        let (row, column) = (index.checked_div(size)?, index.checked_rem(size)?);
        let mut best = None;
        for (dc, dr, far) in AROUND {
            let (Some(c), Some(r)) = (column.checked_add_signed(dc), row.checked_add_signed(dr)) else { continue };
            let Some((there, low)) = height(c, r) else { continue };
            let slope = (ground.height.value() - low) / far;
            if slope > best.map_or(0.0, |(_, steepest)| steepest) {
                best = Some((there, slope));
            }
        }
        best.map(|(there, _)| there)
    };
    grounds.iter().enumerate().map(runs).collect()
}

/// A cell's eight neighbours, by column and row, and how far each is in cells.
const AROUND: [(isize, isize, f64); 8] = {
    const DIAGONAL: f64 = std::f64::consts::SQRT_2;
    [
        (1, 0, 1.0),
        (0, 1, 1.0),
        (-1, 0, 1.0),
        (0, -1, 1.0),
        (1, 1, DIAGONAL),
        (-1, 1, DIAGONAL),
        (-1, -1, DIAGONAL),
        (1, -1, DIAGONAL),
    ]
};

impl Catchment {
    /// The land above (`east`, `north`) on the weather's map, its own cell included.
    #[must_use]
    pub fn above(weather: &WeatherWorld, east: Meters, north: Meters) -> Option<Self> {
        let (column, row) = weather.cell(east, north)?;
        let size = weather.grid().size();
        let mouth = row.checked_mul(size)?.checked_add(column)?;
        Some(Self::draining(weather.grid().grounds(), size, mouth))
    }

    /// The cells of `weather`'s map whose middle, east and north, lies `inside`: a catchment the world gives, not one read
    /// off the map's own half-kilometre heights.
    #[must_use]
    pub fn within(weather: &WeatherWorld, inside: impl Fn(Meters, Meters) -> bool) -> Self {
        let size = weather.grid().size();
        let lies = |cell: usize| {
            let (row, column) = (cell.checked_div(size)?, cell.checked_rem(size)?);
            let (east, north) = weather.middle((column, row));
            inside(east, north).then_some(cell)
        };
        Self { cells: (0..weather.covers().len()).filter_map(lies).collect() }
    }

    /// The land whose water comes to cell `mouth`.
    fn draining(grounds: &[Ground], size: usize, mouth: usize) -> Self {
        let next = downhill(grounds, size);
        // Water only runs down, so a path ends within as many cells as there are.
        let comes = |start: usize| {
            let mut at = Some(start);
            while let Some(cell) = at {
                if cell == mouth {
                    return true;
                }
                at = next.get(cell).copied().flatten();
            }
            false
        };
        Self { cells: (0..grounds.len()).filter(|&cell| comes(cell)).collect() }
    }

    /// The weather's cells it covers, by their places in the grid.
    #[must_use]
    pub fn cells(&self) -> &[usize] {
        &self.cells
    }

    /// Its area on `weather`'s map.
    #[must_use]
    pub fn area(&self, weather: &WeatherWorld) -> SquareMeters {
        let side = weather.grid().spacing().value();
        let count = u32::try_from(self.cells.len()).unwrap_or(u32::MAX);
        SquareMeters::new(f64::from(count) * side * side)
    }

    /// The water running off it now under `sky`, on average over its area.
    #[must_use]
    pub fn runs_off(&self, weather: &WeatherWorld, sky: &Sky) -> KilogramsPerSquareMeterSecond {
        let (airs, covers) = (weather.grid().cells(), weather.covers());
        let both = self.cells.iter().filter_map(|&cell| airs.get(cell).zip(covers.get(cell)));
        let (sum, count) =
            both.fold((0.0, 0.0), |(sum, count), (air, cover)| (sum + excess(air, cover, sky).value(), count + 1.0));
        KilogramsPerSquareMeterSecond::new(if count > 0.0 { sum / count } else { 0.0 })
    }
}

/// The water a cell gives its river: its rain and its snow's melt, less what the air dries.
fn excess(air: &Sample, cover: &Cover, sky: &Sky) -> KilogramsPerSquareMeterSecond {
    let liquid = matches!(air.kind, PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain);
    let rain = if liquid { air.rate.value().max(0.0) } else { 0.0 };
    let comes = rain + cover.melting.value().max(0.0);
    let dried = if comes > 0.0 { drying(air, sky).value().max(0.0) } else { 0.0 };
    KilogramsPerSquareMeterSecond::new((comes - dried).max(0.0))
}

/// A river under the weather.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct River {
    /// The land above it.
    catchment: Catchment,
    /// The water on its way over and through that land.
    basin: Basin,
    /// Its channel and the water in it.
    reach: Reach,
    /// What leaves its last station.
    leaves: CubicMetersPerSecond,
}

impl River {
    /// A river running down `reach` at `steady` in settled weather, fed by `catchment` of `weather`'s map.
    #[must_use]
    pub fn new(weather: &WeatherWorld, catchment: Catchment, reach: Reach, steady: CubicMetersPerSecond) -> Self {
        let basin = Basin::new(catchment.area(weather));
        Self::fed(catchment, basin, reach, steady)
    }

    /// The river of a basin already sized.
    fn fed(catchment: Catchment, mut basin: Basin, mut reach: Reach, steady: CubicMetersPerSecond) -> Self {
        basin.settle(steady);
        reach.settle(steady);
        Self { catchment, basin, reach, leaves: steady }
    }

    /// `dt` of the weather over its catchment, the sky as it stands at `time`: once a minute in play, once each stretch
    /// of a skip.
    pub fn step(&mut self, weather: &WeatherWorld, time: Seconds, dt: Seconds) {
        self.take(self.catchment.runs_off(weather, &weather.sky(time)), dt);
    }

    /// `excess` off its land for `dt`: into the land's stores, and what they let go down the reach.
    pub fn take(&mut self, excess: KilogramsPerSquareMeterSecond, dt: Seconds) {
        let before = self.basin.held();
        self.basin.step(excess, dt);
        let came = excess.value() * self.basin.area.value() / 1000.0;
        // What left the stores over the step, so that the river gets the very water the land lost.
        let flow = came + (before - self.basin.held()) / dt.value().max(f64::MIN_POSITIVE);
        self.leaves = self.reach.route(CubicMetersPerSecond::new(flow.max(0.0)), dt);
    }

    /// Its channel, as the water query reads it.
    #[must_use]
    pub fn reach(&self) -> &Reach {
        &self.reach
    }

    /// The land above it.
    #[must_use]
    pub fn catchment(&self) -> &Catchment {
        &self.catchment
    }

    /// What its land gives it now.
    #[must_use]
    pub fn enters(&self) -> CubicMetersPerSecond {
        self.basin.discharge()
    }

    /// What leaves its last station.
    #[must_use]
    pub fn leaves(&self) -> CubicMetersPerSecond {
        self.leaves
    }

    /// The water in its land and its reach, m³.
    #[must_use]
    pub fn holds(&self) -> f64 {
        self.basin.held() + self.reach.volume()
    }
}

#[cfg(test)]
mod tests;
