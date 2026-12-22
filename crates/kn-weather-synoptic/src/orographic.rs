//! What hills do to the air that crosses them (`weather-synoptic.md` §3.3), over ground in square cells.
//!
//! **Rain** ([`rain`]). Air lifted up a slope past the height it saturates at condenses at S = C_w U · ∇h with
//! C_w = RH ρ_vs Γ_m / γ (Smith & Barstad 2004, *J. Atmos. Sci.* 61(12), eq. 2, the air taken saturated in the share RH of the
//! column); the condensate turns to falling water and falls out over two delays, τ_c and τ_f, each carried by the wind (their eqs. 3
//! and 4, solved upwind cell by cell), so rain falls downwind of the lift and some of it is carried over the crest. Descent evaporates
//! by the same law, so what a cell gets may be less than nothing, and takes from what the weather brings: P = max(P₀ + P_oro, 0) (their
//! eq. 5). Air that rained out its condensate descends drier and warmer than it rose: the föhn, the latent heat of the share that
//! fell, (Γ_d − Γ_m) times the saturated lift, times the share of the condensate that fell (Wallace & Hobbs 2006, §3.7; Roe
//! 2005, *Annu. Rev. Earth Planet. Sci.* 33).
//!
//! **Wind** ([`flow`]). A mountain wide enough for buoyancy to rule makes a wave that leans upwind, which slows the wind on the
//! windward slope and speeds it down the lee: in the linear theory of a hydrostatic mountain wave the ground's wind changes by N
//! times the Hilbert transform of the ground along the wind, u′(x) = (N / π) ∫ h(x′) / (x − x′) dx′ (Queney 1948, *Bull. Amer.
//! Meteor. Soc.* 29; Smith 1979, *Adv. Geophys.* 21). Slow air does not cross a high mountain but goes round its foot; only the top
//! U / N of it is crossed, that above the dividing streamline (Snyder et al. 1985, *J. Fluid Mech.* 152), and the ground is taken
//! lowered so.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters, Pascals};
use kn_weather_radiation::moist::saturation;

use crate::moisture::{DRY_LAPSE, condensation, moist_lapse};
use crate::wind::Wind;

/// The environment's lapse rate γ, K/m.
const ENVIRONMENT_LAPSE: f64 = 0.006_5;

/// The time to turn cloud into falling water and the time it takes to fall, s.
const CONVERSION: f64 = 600.0;
const FALLOUT: f64 = 600.0;

/// The gas constant of water vapour, J/(kg·K).
const VAPOUR_GAS: f64 = 461.5;

/// The lower air's buoyancy frequency N, 1/s: the usual figure for the troposphere (Wallace & Hobbs 2006, §3.6).
const BUOYANCY: f64 = 0.01;

/// Ground in square cells, row by row from the south-west.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Land<'a> {
    /// The cells' heights above the sea.
    pub heights: &'a [Meters],
    /// Cells from west to east.
    pub columns: usize,
    /// The distance between their middles.
    pub spacing: Meters,
}

/// The air over a cell as it would be with no hills.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inflow {
    /// Its temperature at sea level.
    pub temperature: Kelvin,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
    /// Its pressure.
    pub pressure: Pascals,
    /// Its wind.
    pub wind: Wind,
    /// The rate falling from the weather system, liquid equivalent.
    pub background: KilogramsPerSquareMeterSecond,
}

/// What a cell gets from the hills.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Orographic {
    /// What the hills add to the rate falling there, or take from it.
    pub rate: KilogramsPerSquareMeterSecond,
    /// How much warmer the air is than the inflow at the same height, past a crest that rained.
    pub foehn: DeltaKelvin,
}

/// What the wind carries from cell to cell.
#[derive(Clone, Copy, Debug, Default)]
struct Carried {
    /// Cloud and falling water, kg/m².
    cloud: f64,
    falling: f64,
    /// The highest ground it has crossed, m, and what it has condensed and let fall on the way, kg/m².
    crest: f64,
    condensed: f64,
    fallen: f64,
}

/// A cell's own terms.
struct Terms {
    /// The wind's rates of passage through it from the west or east and from the south or north, 1/s, and which way.
    passes: [f64; 2],
    from: [isize; 2],
    sensitivity: f64,
    saturates: f64,
    moist: f64,
    background: f64,
}

impl Land<'_> {
    /// The cell `by` columns and rows from (`column`, `row`), if the ground goes that far.
    fn beside(&self, (column, row): (usize, usize), by: [isize; 2]) -> Option<usize> {
        let [across, up] = by;
        let (c, r) = (column.checked_add_signed(across)?, row.checked_add_signed(up)?);
        let index = r.checked_mul(self.columns)?.checked_add(c)?;
        (c < self.columns && index < self.heights.len()).then_some(index)
    }

    fn height(&self, index: usize) -> f64 {
        self.heights.get(index).map_or(0.0, |h| h.value())
    }

    fn rows(&self) -> usize {
        self.heights.len() / self.columns.max(1)
    }
}

/// A cell's terms under `inflow`, its cells `dx` apart.
fn terms(inflow: &Inflow, dx: f64) -> Terms {
    let t = inflow.temperature;
    let density = inflow.humidity.clamp(0.0, 1.0) * saturation(t).value() / (VAPOUR_GAS * t.value());
    let moist = moist_lapse(t, inflow.pressure);
    let (u, v) = (inflow.wind.east.value(), inflow.wind.north.value());
    let upwind = |speed: f64| if speed >= 0.0 { -1 } else { 1 };
    Terms {
        passes: [u.abs() / dx, v.abs() / dx],
        from: [upwind(u), upwind(v)],
        sensitivity: density * moist / ENVIRONMENT_LAPSE,
        saturates: condensation(t, inflow.humidity).height.value(),
        moist,
        background: inflow.background.value(),
    }
}

/// The rain and föhn the hills of `land` make of `inflow`, a cell each.
#[must_use]
pub fn rain(land: &Land<'_>, inflow: &[Inflow]) -> Vec<Orographic> {
    let dx = land.spacing.value().max(1.0);
    let cells: Vec<Terms> = inflow.iter().take(land.heights.len()).map(|air| terms(air, dx)).collect();
    let mut carried: Vec<Carried> =
        land.heights.iter().map(|h| Carried { crest: h.value(), ..Carried::default() }).collect();
    // Each sweep settles every cell whose air comes from its own two sides; the four between them, all.
    for (east, north) in [(true, true), (false, true), (true, false), (false, false)] {
        for r in 0..land.rows() {
            let row = if north { r } else { land.rows() - 1 - r };
            for c in 0..land.columns {
                let column = if east { c } else { land.columns - 1 - c };
                let index = row * land.columns + column;
                if let Some(cell) = cells.get(index) {
                    let next = pass(land, cell, &carried, (column, row));
                    if let Some(here) = carried.get_mut(index) {
                        *here = next;
                    }
                }
            }
        }
    }
    let read = |((here, cell), h): ((&Carried, &Terms), &Meters)| {
        let efficiency = if here.condensed > 0.0 { (here.fallen / here.condensed).min(1.0) } else { 0.0 };
        let warming = (DRY_LAPSE - cell.moist) * (here.crest - cell.saturates).max(0.0) * efficiency;
        Orographic {
            rate: KilogramsPerSquareMeterSecond::new(here.falling / FALLOUT),
            foehn: DeltaKelvin::new(if h.value() < here.crest { warming } else { 0.0 }),
        }
    };
    carried.iter().zip(&cells).zip(land.heights).map(read).collect()
}

/// What `cell` at `place` holds once the air from its upwind sides, as `carried` has it, passes through.
fn pass(land: &Land<'_>, cell: &Terms, carried: &[Carried], place: (usize, usize)) -> Carried {
    let [west, south] = cell.from;
    let sides = [land.beside(place, [west, 0]), land.beside(place, [0, south])];
    let h = land.beside(place, [0, 0]).map_or(0.0, |i| land.height(i));
    let (mut through, mut source) = (0.0, 0.0);
    let mut sum = Carried::default();
    for (side, rate) in sides.into_iter().zip(cell.passes) {
        // Past the ground's edge the air comes in clear, over ground as high as here.
        let from = side.and_then(|i| carried.get(i).copied()).unwrap_or(Carried { crest: h, ..Carried::default() });
        let before = side.map_or(h, |i| land.height(i));
        through += rate;
        source += cell.sensitivity * rate * (h.max(cell.saturates) - before.max(cell.saturates));
        sum.cloud += rate * from.cloud;
        sum.falling += rate * from.falling;
        sum.crest += rate * from.crest;
        sum.condensed += rate * from.condensed;
        sum.fallen += rate * from.fallen;
    }
    let cloud = (sum.cloud + source) / (through + 1.0 / CONVERSION);
    let falling = (sum.falling + cloud / CONVERSION) / (through + 1.0 / FALLOUT);
    if through <= 0.0 {
        return Carried { crest: h, ..Carried::default() };
    }
    let fell = ((cell.background + falling / FALLOUT).max(0.0) - cell.background).max(0.0);
    Carried {
        cloud,
        falling,
        crest: h.max(sum.crest / through),
        condensed: (sum.condensed + source.max(0.0)) / through,
        fallen: (sum.fallen + fell) / through,
    }
}

/// The factor the hills of `land` put on the wind near the ground of each cell: under 1 on a windward slope, over 1 down a lee
/// one. `winds` is each cell's wind with no hills.
#[must_use]
pub fn flow(land: &Land<'_>, winds: &[Wind]) -> Vec<f64> {
    let top = land.heights.iter().map(|h| h.value()).fold(0.0, f64::max);
    let far = land.columns.max(land.rows());
    let one = |(index, wind): (usize, &Wind)| {
        let speed = wind.speed().value();
        if speed <= 0.0 || top <= 0.0 {
            return 1.0;
        }
        let (across, up) = (wind.east.value() / speed, wind.north.value() / speed);
        let (column, row) = (index % land.columns.max(1), index / land.columns.max(1));
        let at = |k: f64| ground(land, real(column) + k * across, real(row) + k * up);
        // The transform's principal value: each pair of places as far upwind as downwind.
        let mut sum = 0.0;
        for k in 1..=far {
            let k = real(k);
            sum += (at(-k) - at(k)) / k;
        }
        let crossed = (speed / (BUOYANCY * top)).min(1.0);
        (1.0 + BUOYANCY / speed * crossed * sum / core::f64::consts::PI).max(0.0)
    };
    winds.iter().enumerate().map(one).collect()
}

/// The ground's height between cells, `x` columns and `y` rows from the south-west; its edge's past its edge.
fn ground(land: &Land<'_>, x: f64, y: f64) -> f64 {
    let (last, top) = (real(land.columns.saturating_sub(1)), real(land.rows().saturating_sub(1)));
    let (x, y) = (det::clamp(x, 0.0, last), det::clamp(y, 0.0, top));
    let (column, row) = (whole(x), whole(y));
    let (fx, fy) = (x - real(column), y - real(row));
    let height = |across: isize, up: isize| {
        let index = land.beside((column, row), [across, up]);
        index.or_else(|| land.beside((column, row), [0, 0])).map_or(0.0, |i| land.height(i))
    };
    let low = height(0, 0) * (1.0 - fx) + height(1, 0) * fx;
    let high = height(0, 1) * (1.0 - fx) + height(1, 1) * fx;
    low * (1.0 - fy) + high * fy
}

/// A count as a double.
fn real(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

/// The whole part of a small number of cells, read from its bits past 2⁵².
fn whole(value: f64) -> usize {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    usize::try_from((value.max(0.0).floor() + TWO52).to_bits() - TWO52.to_bits()).unwrap_or(0)
}
