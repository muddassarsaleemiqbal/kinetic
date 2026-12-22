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
    /// How far the place lies under the land on both sides of it: a valley's depth, nothing on open land or a slope.
    pub sunk: Meters,
}

impl Default for Lie {
    /// Flat ground with no shore about.
    fn default() -> Self {
        let none = KilogramsPerSquareMeterSecond::new(0.0);
        Self { rain: none, foehn: DeltaKelvin::new(0.0), flow: 1.0, inward: [0.0; 2], sunk: Meters::new(0.0) }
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
    /// How far each of the grid's own cells lies under the land on both sides of it, row by row, and how many there are across.
    sunk: Vec<Meters>,
    size: usize,
}

/// How far to each side the sides of a valley are looked for, m: from a glen's to a broad vale's.
const SIDES: [f64; 2] = [2_000.0, 4_000.0];

/// A count as a double.
fn real(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

/// The whole part of `x`, from 0 to 2³².
fn count(x: f64) -> usize {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    let whole = (x.floor().clamp(0.0, 4_294_967_295.0) + TWO52).to_bits() - TWO52.to_bits();
    usize::try_from(whole).unwrap_or(0)
}

/// Half the root of two: a step along a diagonal.
const DIAGONAL: f64 = core::f64::consts::FRAC_1_SQRT_2;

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
        let mut relief = Self {
            stride,
            across,
            heights: coarse.iter().map(|g| g.height).collect(),
            inward: (0..coarse.len()).map(inward).collect(),
            spacing: real(stride) * spacing.value(),
            grounds: coarse,
            size,
            ..Self::default()
        };
        relief.sunk = (0..size * size)
            .map(|i| {
                let ground = grounds.get(i).filter(|g| g.coast.value() > 0.0);
                ground.map_or(Meters::ZERO, |g| relief.under((i % size.max(1), i / size.max(1)), spacing, g.height))
            })
            .collect();
        relief
    }

    /// How far cell (`column`, `row`), its ground at `height`, lies under the lower of the two sides across it, the way across it they stand highest.
    fn under(&self, (column, row): (usize, usize), spacing: Meters, height: Meters) -> Meters {
        let mut deepest = 0.0_f64;
        for reach in SIDES {
            for (east, north) in [(1.0, 0.0), (0.0, 1.0), (DIAGONAL, DIAGONAL), (DIAGONAL, -DIAGONAL)] {
                let side = |way: f64| {
                    let off = way * reach / spacing.value();
                    let (x, y) = (real(column) + off * east, real(row) + off * north);
                    let shares = self.between(x, y);
                    shares.map(|(i, share)| share * self.heights.get(i).map_or(0.0, |h| h.value())).iter().sum::<f64>()
                };
                deepest = deepest.max(side(1.0).min(side(-1.0)) - height.value());
            }
        }
        Meters::new(deepest)
    }

    /// The four coarse cells round the point `x` columns and `y` rows of the grid's own on, and each one's share of what is read there.
    fn between(&self, x: f64, y: f64) -> [(usize, f64); 4] {
        let (stride, last) = (real(self.stride.max(1)), self.across.saturating_sub(1));
        // The coarse middles either side along one way, and how far on from the first.
        let sides = |fine: f64| {
            let x = ((fine + 0.5) / stride - 0.5).clamp(0.0, real(last));
            let low = count(x);
            let on = x - real(low);
            ([low.min(last), (low + 1).min(last)], [1.0 - on, on])
        };
        let (([c0, c1], [x0, x1]), ([r0, r1], [y0, y1])) = (sides(x), sides(y));
        let at = |r: usize, c: usize| r * self.across + c;
        [(at(r0, c0), y0 * x0), (at(r0, c1), y0 * x1), (at(r1, c0), y1 * x0), (at(r1, c1), y1 * x1)]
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
        let mut lie = Lie { flow: 0.0, ..Lie::default() };
        for (index, share) in self.between(real(column), real(row)) {
            let hill = self.hills.get(index).copied().unwrap_or_default();
            lie.rain += hill.rate * share;
            lie.foehn = DeltaKelvin::new(lie.foehn.value() + share * hill.foehn.value());
            lie.flow += share * self.flows.get(index).copied().unwrap_or(1.0);
            let [east, north] = self.inward.get(index).copied().unwrap_or_default();
            lie.inward = [lie.inward[0] + share * east, lie.inward[1] + share * north];
        }
        lie.sunk = self.sunk.get(row * self.size + column).copied().unwrap_or(Meters::ZERO);
        lie
    }
}
