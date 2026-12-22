//! What the map's own ground does to its weather (`weather-synoptic.md` §2.3 and §3.3): the hills' rain, föhn and lee wind, and which
//! way the sea lies, for the breezes. The hills are a sum over all the ground upwind of a cell, not a law of the cell alone, so
//! they are found for the whole map once a driver's sub-step, every ten minutes, from the driver as that sub-step left it: a
//! grid stepped second by second and one filled at once agree bit for bit. They are found on cells 2 km across, which a
//! mountain is wide against, and read between them.

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters};

use super::air::{Ground, Sample, sample};
use crate::climate::LAPSE;
use crate::driver::SynopticDriver;
use crate::orographic::{Inflow, Land, Orographic, flow, rain};
use crate::wind::Wind;

/// The least width of the cells the hills are found on, m.
const COARSE: f64 = 2_000.0;

/// What the ground round a place does to its air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lie {
    /// What the hills add to what falls there, or take from it.
    pub rain: KilogramsPerSquareMeterSecond,
    /// How much warmer the air comes down off them.
    pub foehn: DeltaKelvin,
    /// What they make of the wind's speed.
    pub flow: f64,
    /// The way inland, east and north, of length 1; none on ground with no shore about.
    pub inward: [f64; 2],
}

impl Default for Lie {
    /// Flat ground with no shore about.
    fn default() -> Self {
        let none = KilogramsPerSquareMeterSecond::new(0.0);
        Self { rain: none, foehn: DeltaKelvin::new(0.0), flow: 1.0, inward: [0.0; 2] }
    }
}

/// The map's relief and its mark on the weather at one of the driver's sub-steps.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Relief {
    /// How many of the grid's cells a coarse one is across, and the coarse cells across.
    stride: usize,
    across: usize,
    /// The coarse cells' ground, their middles and the way inland at each.
    grounds: Vec<Ground>,
    heights: Vec<Meters>,
    inward: Vec<[f64; 2]>,
    spacing: f64,
    /// The driver's sub-steps the marks below were found at.
    steps: Option<u64>,
    hills: Vec<Orographic>,
    flows: Vec<f64>,
}

/// A count as a double.
fn real(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

impl Relief {
    /// The relief of `grounds`, `size` cells a side `spacing` apart.
    pub(super) fn new(size: usize, spacing: Meters, grounds: &[Ground]) -> Self {
        let mut stride = 1_usize;
        while real(stride) * spacing.value() < COARSE && stride < size {
            stride = stride.saturating_add(1);
        }
        let across = size.div_ceil(stride);
        let mean = |index: usize| {
            let (column, row) = (index % across * stride, index / across * stride);
            let rows = row..(row + stride).min(size);
            let under = rows.flat_map(|r| (column..(column + stride).min(size)).map(move |c| r * size + c));
            let (mut height, mut coast, mut count) = (0.0, 0.0, 0.0);
            for ground in under.filter_map(|i| grounds.get(i)) {
                height += ground.height.value();
                coast += ground.coast.value();
                count += 1.0;
            }
            let share = 1.0 / f64::max(count, 1.0);
            Ground { height: Meters::new(height * share), coast: Meters::new(coast * share) }
        };
        let coarse: Vec<Ground> = (0..across * across).map(mean).collect();
        let coast = |column: usize, row: usize| coarse.get(row * across + column).map_or(0.0, |g| g.coast.value());
        let inward = |index: usize| {
            let (c, r) = (index % across, index / across);
            let last = across.saturating_sub(1);
            let east = coast((c + 1).min(last), r) - coast(c.saturating_sub(1), r);
            let north = coast(c, (r + 1).min(last)) - coast(c, r.saturating_sub(1));
            let steep = kn_math::det::hypot(east, north);
            if steep > 0.0 { [east / steep, north / steep] } else { [0.0; 2] }
        };
        Self {
            stride,
            across,
            heights: coarse.iter().map(|g| g.height).collect(),
            inward: (0..coarse.len()).map(inward).collect(),
            spacing: real(stride) * spacing.value(),
            grounds: coarse,
            ..Self::default()
        }
    }

    /// Finds the hills' marks again if `driver` has gone on a sub-step since.
    pub(super) fn follow(&mut self, driver: &SynopticDriver) {
        if self.steps == Some(driver.steps()) {
            return;
        }
        self.steps = Some(driver.steps());
        if self.heights.iter().all(|h| h.value() <= 0.0) {
            return;
        }
        let air = |(index, ground): (usize, &Ground)| {
            let at = |k: usize| Meters::new((real(k) + 0.5) * self.spacing);
            let (east, north) = (at(index % self.across), at(index / self.across));
            sample(driver, driver.time(), (east, north), *ground, &Lie::default())
        };
        let open: Vec<Sample> = self.grounds.iter().enumerate().map(air).collect();
        let winds: Vec<Wind> = open.iter().map(|s| s.wind).collect();
        let into = |(s, h): (&Sample, &Meters)| Inflow {
            temperature: Kelvin::new(s.temperature.value() + LAPSE * h.value()).unwrap_or(s.temperature),
            humidity: s.humidity,
            pressure: s.pressure,
            wind: s.wind,
            background: s.rate,
        };
        let inflow: Vec<Inflow> = open.iter().zip(&self.heights).map(into).collect();
        let land = Land { heights: &self.heights, columns: self.across, spacing: Meters::new(self.spacing) };
        self.hills = rain(&land, &inflow);
        self.flows = flow(&land, &winds);
    }

    /// What the ground does at the grid's cell (`column`, `row`), read between the four coarse cells round it.
    pub(super) fn at(&self, column: usize, row: usize) -> Lie {
        let stride = real(self.stride.max(1));
        let last = self.across.saturating_sub(1);
        // The coarse middles either side along one way, and how far on from the first.
        let sides = |fine: usize| {
            let x = (real(fine) + 0.5) / stride - 0.5;
            let half = fine / self.stride.max(1);
            let low = if x < real(half) { half.saturating_sub(1) } else { half };
            let on = (x - real(low)).clamp(0.0, 1.0);
            ([low.min(last), (low + 1).min(last)], [1.0 - on, on])
        };
        let ((columns, fx), (rows, fy)) = (sides(column), sides(row));
        let mut lie = Lie { flow: 0.0, ..Lie::default() };
        for (r, wy) in rows.into_iter().zip(fy) {
            for (c, wx) in columns.into_iter().zip(fx) {
                let (index, share) = (r * self.across + c, wx * wy);
                let hill = self.hills.get(index).copied().unwrap_or_default();
                lie.rain += hill.rate * share;
                lie.foehn = DeltaKelvin::new(lie.foehn.value() + share * hill.foehn.value());
                lie.flow += share * self.flows.get(index).copied().unwrap_or(1.0);
                let [east, north] = self.inward.get(index).copied().unwrap_or_default();
                lie.inward = [lie.inward[0] + share * east, lie.inward[1] + share * north];
            }
        }
        lie
    }
}
