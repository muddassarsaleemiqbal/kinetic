//! The weather grid over the playable map (`weather-synoptic.md` §1, §6): one [`Sample`] per cell centre, every cell
//! a pure function of the driver, the time, its own ground and what the map's relief did at the driver's last sub-step
//! ([`super::relief`]), so any split of the rows over threads gives the same bits. Reads between centres blend the four nearest.

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals, Seconds};

use super::air::{Ground, Sample, sample};
use super::relief::Relief;
use crate::driver::{Fnv, SynopticDriver};
use crate::wind::Wind;

/// A square grid of weather samples.
#[derive(Clone, Debug, PartialEq)]
pub struct Grid {
    size: usize,
    spacing: Meters,
    grounds: Vec<Ground>,
    relief: Relief,
    cells: Vec<Sample>,
}

impl Grid {
    /// A grid of `size` × `size` cells `spacing` apart over `grounds`, row by row from the south-west corner; missing
    /// grounds are open sea at sea level. Its cells are filled at the driver's time.
    #[must_use]
    pub fn new(size: usize, spacing: Meters, grounds: Vec<Ground>, driver: &SynopticDriver) -> Self {
        let sea = Ground { height: Meters::new(0.0), coast: Meters::new(0.0) };
        let count = size.saturating_mul(size);
        let mut grounds = grounds;
        grounds.resize(count, sea);
        let relief = Relief::new(size, spacing, &grounds);
        let mut grid = Self { size, spacing, grounds, relief, cells: Vec::new() };
        grid.evaluate(driver, driver.time(), 1);
        grid
    }

    /// The cells across.
    #[must_use]
    pub fn size(&self) -> usize {
        self.size
    }

    /// The cells, row by row from the south-west.
    #[must_use]
    pub fn cells(&self) -> &[Sample] {
        &self.cells
    }

    /// Puts back cells read from [`Grid::cells`] of a grid of this size (a save's): `false`, changing nothing, if
    /// there are not as many.
    pub fn set_cells(&mut self, cells: Vec<Sample>) -> bool {
        if cells.len() != self.cells.len() {
            return false;
        }
        self.cells = cells;
        true
    }

    /// The ground under each cell, row by row from the south-west.
    #[must_use]
    pub fn grounds(&self) -> &[Ground] {
        &self.grounds
    }

    /// The ground of the cell (`east`, `north`) lies in; none past the map's edge.
    #[must_use]
    pub fn ground(&self, east: Meters, north: Meters) -> Option<Ground> {
        let cell = |v: Meters| whole((v.value() / self.spacing.value()).floor()).filter(|c| *c < self.size);
        self.grounds.get(cell(north)?.checked_mul(self.size)?.checked_add(cell(east)?)?).copied()
    }

    /// The distance between cell centres.
    #[must_use]
    pub fn spacing(&self) -> Meters {
        self.spacing
    }

    /// The centre of cell (`column`, `row`).
    fn centre(&self, column: usize, row: usize) -> (Meters, Meters) {
        let at = |index: usize| {
            let index = f64::from(u32::try_from(index).unwrap_or(u32::MAX));
            Meters::new((index + 0.5) * self.spacing.value())
        };
        (at(column), at(row))
    }

    /// Fills every cell for `time` (no earlier than the driver's last sub-step), the rows split over `threads`.
    pub fn evaluate(&mut self, driver: &SynopticDriver, time: Seconds, threads: usize) {
        self.relief.follow(driver);
        let size = self.size.max(1);
        let rows_each = size.div_ceil(threads.clamp(1, size));
        let mut cells = Vec::with_capacity(self.grounds.len());
        let parts: Vec<Vec<Sample>> = std::thread::scope(|scope| {
            let handles: Vec<_> = self
                .grounds
                .chunks(rows_each.saturating_mul(size))
                .enumerate()
                .map(|(part, grounds)| {
                    let this = &*self;
                    scope.spawn(move || {
                        grounds
                            .iter()
                            .enumerate()
                            .map(|(index, ground)| {
                                let cell = part * rows_each * size + index;
                                let (column, row) = (cell % size, cell / size);
                                sample(driver, time, this.centre(column, row), *ground, &this.relief.at(column, row))
                            })
                            .collect()
                    })
                })
                .collect();
            handles.into_iter().map(|handle| handle.join().unwrap_or_default()).collect()
        });
        for part in parts {
            cells.extend(part);
        }
        self.cells = cells;
    }

    /// Fills rows `first` up to (not including) `end` for `time`, on this thread: one share of a tick spread over
    /// the physics steps.
    pub fn evaluate_rows(&mut self, driver: &SynopticDriver, time: Seconds, first: usize, end: usize) {
        self.relief.follow(driver);
        let size = self.size;
        if self.cells.len() != self.grounds.len() {
            self.cells.resize(self.grounds.len(), Sample::default());
        }
        for row in first..end.min(size) {
            for column in 0..size {
                let index = row * size + column;
                let (place, lie) = (self.centre(column, row), self.relief.at(column, row));
                if let (Some(ground), Some(cell)) = (self.grounds.get(index).copied(), self.cells.get_mut(index)) {
                    *cell = sample(driver, time, place, ground, &lie);
                }
            }
        }
    }

    /// The weather the cell under `place`, east and north, will have at each of `times` (rising, none before the driver's last
    /// sub-step), to the bit as the grid will fill it then: a copy of the driver and of the relief's marks run on ahead, the
    /// cells left alone. `None` off the map.
    #[must_use]
    pub fn ahead(&self, driver: &SynopticDriver, times: &[Seconds], place: (Meters, Meters)) -> Option<Vec<Sample>> {
        let ground = self.ground(place.0, place.1)?;
        let cell = |v: Meters| whole((v.value() / self.spacing.value()).floor());
        let (column, row) = (cell(place.0)?, cell(place.1)?);
        let (mut driver, mut relief) = (driver.clone(), self.relief.clone());
        let look = |time: &Seconds| {
            driver.advance_to(*time);
            relief.follow(&driver);
            sample(&driver, *time, self.centre(column, row), ground, &relief.at(column, row))
        };
        Some(times.iter().map(look).collect())
    }

    /// The weather at (`east`, `north`), blended from the four nearest cell centres (the kind from the nearest),
    /// clamped to the grid's edge.
    #[must_use]
    pub fn at(&self, east: Meters, north: Meters) -> Option<Sample> {
        let last = self.size.checked_sub(1)?;
        let top = f64::from(u32::try_from(last).ok()?);
        let x = (east.value() / self.spacing.value() - 0.5).clamp(0.0, top);
        let y = (north.value() / self.spacing.value() - 0.5).clamp(0.0, top);
        let (column, row) = (whole(x.floor())?, whole(y.floor())?);
        let (right, up) = ((column + 1).min(last), (row + 1).min(last));
        let (fx, fy) = (x - x.floor(), y - y.floor());
        let cell = |c: usize, r: usize| self.cells.get(r * self.size + c).copied();
        let south = blend(cell(column, row)?, cell(right, row)?, fx);
        let northern = blend(cell(column, up)?, cell(right, up)?, fx);
        Some(blend(south, northern, fy))
    }

    /// A hash of every bit of every cell, for checking that two runs agree exactly.
    #[must_use]
    pub fn digest(&self) -> u64 {
        let mut hash = Fnv::default();
        for cell in &self.cells {
            for value in [cell.pressure.value(), cell.temperature.value(), cell.dew_point.value(), cell.humidity] {
                hash.add(value.to_bits());
            }
            for value in [cell.wind.east.value(), cell.wind.north.value(), cell.gust, cell.rate.value()] {
                hash.add(value.to_bits());
            }
            for value in [cell.cloud[0], cell.cloud[1], cell.cloud[2], cell.visibility.value(), cell.energy.value()] {
                hash.add(value.to_bits());
            }
            hash.add(cell.pooled.0.value().to_bits());
            hash.add(cell.pooled.1.value().to_bits());
        }
        hash.0
    }
}

impl Default for Sample {
    fn default() -> Self {
        Self {
            pressure: Pascals::new(101_325.0),
            temperature: Kelvin::STANDARD_AMBIENT,
            dew_point: Kelvin::STANDARD_AMBIENT,
            humidity: 1.0,
            wind: Wind::default(),
            gust: 0.0,
            cloud: [0.0; 3],
            rate: KilogramsPerSquareMeterSecond::new(0.0),
            kind: crate::PrecipKind::None,
            visibility: Meters::new(0.0),
            energy: kn_units::JoulesPerKilogram::new(0.0),
            pooled: (DeltaKelvin::ZERO, Meters::ZERO),
        }
    }
}

/// A whole number below 2⁵² as an index: added to 2⁵², its value is its mantissa's bits.
fn whole(value: f64) -> Option<usize> {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    if value.is_nan() || !(0.0..TWO52).contains(&value) {
        return None;
    }
    usize::try_from((value + TWO52).to_bits() - TWO52.to_bits()).ok()
}

/// `a` and `b` blended with `share` of `b`; the kind of whichever is nearer.
fn blend(a: Sample, b: Sample, share: f64) -> Sample {
    let mix = |x: f64, y: f64| x + (y - x) * share;
    let kelvin = |x: Kelvin, y: Kelvin| x + DeltaKelvin::new(share * (y - x).value());
    Sample {
        pressure: Pascals::new(mix(a.pressure.value(), b.pressure.value())),
        temperature: kelvin(a.temperature, b.temperature),
        dew_point: kelvin(a.dew_point, b.dew_point),
        humidity: mix(a.humidity, b.humidity),
        wind: Wind {
            east: MetersPerSecond::new(mix(a.wind.east.value(), b.wind.east.value())),
            north: MetersPerSecond::new(mix(a.wind.north.value(), b.wind.north.value())),
        },
        gust: mix(a.gust, b.gust),
        cloud: [mix(a.cloud[0], b.cloud[0]), mix(a.cloud[1], b.cloud[1]), mix(a.cloud[2], b.cloud[2])],
        rate: KilogramsPerSquareMeterSecond::new(mix(a.rate.value(), b.rate.value())),
        kind: if share < 0.5 { a.kind } else { b.kind },
        visibility: Meters::new(mix(a.visibility.value(), b.visibility.value())),
        energy: kn_units::JoulesPerKilogram::new(mix(a.energy.value(), b.energy.value())),
        pooled: (
            DeltaKelvin::new(mix(a.pooled.0.value(), b.pooled.0.value())),
            Meters::new(mix(a.pooled.1.value(), b.pooled.1.value())),
        ),
    }
}
