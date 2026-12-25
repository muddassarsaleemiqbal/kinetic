//! Reading the ocean's surface at a world point: bilinear lookup on each band's periodic grid, summed, with the
//! horizontal (Gerstner) displacement undone by Newton's method so the height is that of the water that has
//! moved over the point, not of the water that started there (Tessendorf 2001 §4.4).

use core::cell::Cell as Kept;

use kn_math::{DVec3, det};
use kn_units::Meters;
use wide::f64x2;

use super::band::Cell;
use super::shoal::{Shoaled, shoaled};
use super::shore::{Bed, turn};
use super::{Frame, Mean};

/// Half the span of the central differences that give the surface's slope, m: half the chop band's cell.
const SLOPE_STEP: f64 = 0.25;
/// How many of Newton's passes undo the horizontal displacement at most. In a Force 8 sea they leave 0.1 mm or less at 99 places in
/// a hundred, and 0.01 mm where each place is looked for from the last ([`Reader`]); four of the fixed point's left up to 10 mm.
const PASSES: usize = 3;
/// A step this short, m, is the last: Newton's error goes by the square of it. A choice, held by a test to what [`PASSES`] leave.
const CLOSE: f64 = 0.03;
/// How little of its width a patch of water may be left with for Newton's step to be taken: a choice.
const FOLDING: f64 = 0.2;

/// Both bands' surface fields at one time.
#[derive(Clone, Debug, PartialEq)]
pub struct OceanFrame {
    /// The swell band's and the chop band's fields.
    pub bands: [Frame; 2],
    /// Each band's mean wave, which its shoaling goes by.
    pub means: [Mean; 2],
    /// The still water's depth where the sea starts to break as it runs straight in, m.
    pub breaking: f64,
}

/// The ocean's surface over a world point, relative to the mean sea level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    /// Elevation above the mean, m.
    pub height: f64,
    /// The water's velocity at the surface, m/s.
    pub velocity: DVec3,
    /// The water's vertical acceleration at the surface, m/s².
    pub lift: f64,
    /// The share of the waves breaking, 0 in open water to 1 in the surf.
    pub broken: f64,
}

impl OceanFrame {
    /// The surface over world point `(x, z)` in the depth the sea was made for.
    #[must_use]
    pub fn surface(&self, x: f64, z: f64) -> Surface {
        self.surface_in(&Shoaled::OPEN, (x, z))
    }

    /// The surface over world point `(x, z)` over `bed`, a depth or a [`Bed`]: the waves shoaled, turned to the shore, broken
    /// and their water piled up as they are there ([`super::shoal`], [`super::shore`]). Less than no depth is the beach above
    /// the still water, which the set-up may yet cover.
    #[must_use]
    pub fn over(&self, x: f64, z: f64, bed: impl Into<Bed>) -> Surface {
        self.surface_in(&self.shoaled(&bed.into()), (x, z))
    }

    /// How far the mean level stands over the still water's over `bed`.
    #[must_use]
    pub fn setup(&self, bed: impl Into<Bed>) -> Meters {
        Meters::new(self.shoaled(&bed.into()).setup)
    }

    /// The sea's significant height over `bed`.
    #[must_use]
    pub fn height(&self, bed: impl Into<Bed>) -> Meters {
        let local = self.shoaled(&bed.into()).bands;
        let variance: f64 = self.means.iter().zip(local).map(|(m, l)| m.variance * l.height * l.height).sum();
        Meters::new(4.0 * kn_math::det::sqrt(variance))
    }

    /// How the water at the surface over `bed` runs on the whole, its waves apart: the breakers' rollers and the current they
    /// drive along the shore, m/s.
    #[must_use]
    pub fn drift(&self, bed: impl Into<Bed>) -> DVec3 {
        self.shoaled(&bed.into()).drift
    }

    fn shoaled(&self, bed: &Bed) -> Shoaled {
        shoaled(&self.means, self.breaking, bed)
    }

    fn grids(&self) -> [Grid<'_>; 2] {
        self.bands.each_ref().map(Grid::new)
    }

    /// Reads this sea's height at many places near one another, in the depth it was made for.
    #[must_use]
    pub fn reader(&self) -> Reader<'_> {
        Reader { grids: self.grids(), come: Kept::new((0.0, 0.0)) }
    }

    /// Each band where the water over `(x, z)` started from.
    fn origin(&self, sea: &Shoaled, at: (f64, f64)) -> [Near<'_>; 2] {
        origin(&self.grids(), sea, at, (0.0, 0.0)).0
    }

    /// The surface's height over world point `(x, z)` in the depth the sea was made for: [`OceanFrame::surface`]'s, and nothing else.
    #[must_use]
    pub fn level(&self, x: f64, z: f64) -> f64 {
        self.reader().level(x, z)
    }

    fn surface_in(&self, sea: &Shoaled, at: (f64, f64)) -> Surface {
        let origin = self.origin(sea, at);
        let (mut height, mut rise, mut lift, mut flow) = (0.0, 0.0, 0.0, [0.0; 2]);
        for (near, local) in origin.iter().zip(&sea.bands) {
            height += near.blend(|c| c.height) * local.height;
            rise += near.blend(|c| c.rise) * local.height;
            lift += near.blend(|c| c.lift) * local.height;
            let along = [near.blend(|c| c.flow[0]) * local.tilt, near.blend(|c| c.flow[1]) * local.tilt];
            flow.iter_mut().zip(turn(along, local.by)).for_each(|(sum, v)| *sum += v);
        }
        let [ux, uz] = flow;
        let velocity = DVec3::new(ux, rise, uz) + sea.drift;
        Surface { height: height + sea.setup, velocity, lift, broken: sea.broken }
    }

    /// The surface's upward unit normal over `(x, z)`, `(−∂η/∂x, 1, −∂η/∂z)` normalised, its slopes by central
    /// differences 0.5 m wide.
    #[must_use]
    pub fn normal(&self, x: f64, z: f64) -> DVec3 {
        self.normal_in(&Shoaled::OPEN, (x, z))
    }

    /// [`OceanFrame::normal`] over `bed`.
    #[must_use]
    pub fn normal_over(&self, x: f64, z: f64, bed: impl Into<Bed>) -> DVec3 {
        self.normal_in(&self.shoaled(&bed.into()), (x, z))
    }

    fn normal_in(&self, sea: &Shoaled, (x, z): (f64, f64)) -> DVec3 {
        let ends = |dx: f64, dz: f64| [1.0, -1.0].map(|way| self.origin(sea, (x + way * dx, z + way * dz)));
        let (across, along) = (ends(SLOPE_STEP, 0.0), ends(0.0, SLOPE_STEP));
        let mut slope = [0.0; 2];
        for (band, local) in sea.bands.iter().enumerate() {
            let fall = |ends: &[[Near; 2]; 2]| {
                let [ahead, behind] =
                    ends.each_ref().map(|end| end.get(band).map_or(0.0, |near| near.blend(|c| c.height)));
                (ahead - behind) * local.steep / (2.0 * SLOPE_STEP)
            };
            slope.iter_mut().zip(turn([fall(&across), fall(&along)], local.by)).for_each(|(sum, v)| *sum += v);
        }
        let [sx, sz] = slope;
        DVec3::new(-sx, 1.0, -sz).normalize_or(DVec3::Y)
    }
}

/// The sea's height at one place after another. The water over a place has come from about as far as that over the place read before,
/// so each is looked for from there, which takes a pass less than from the place itself.
pub struct Reader<'a> {
    grids: [Grid<'a>; 2],
    /// How far the water over the last place had come.
    come: Kept<(f64, f64)>,
}

impl Reader<'_> {
    /// The surface's height over world point `(x, z)`.
    #[must_use]
    pub fn level(&self, x: f64, z: f64) -> f64 {
        let sea = &Shoaled::OPEN;
        let (near, come) = origin(&self.grids, sea, (x, z), self.come.get());
        self.come.set(come);
        let bands = near.into_iter().zip(&sea.bands);
        bands.map(|(near, local)| near.blend(|c| c.height) * local.height).fold(0.0, |s, h| s + h) + sea.setup
    }
}

/// Each band of `grids` where the water over `(x, z)` started from, and how far it has come from there, looked for from `come`. The last
/// pass's step is taken within the cells it read, for the fields run straight there.
fn origin<'a>(
    grids: &[Grid<'a>; 2],
    sea: &Shoaled,
    (x, z): (f64, f64),
    come: (f64, f64),
) -> ([Near<'a>; 2], (f64, f64)) {
    let mut origin = (x - come.0, z - come.1);
    let mut near = grids.each_ref().map(|grid| grid.near(origin));
    for pass in 1..=PASSES {
        // How far the water from there has come past the point, and how that grows with the place it is from.
        let mut off = f64x2::from([origin.0 - x, origin.1 - z]);
        let (mut across, mut along) = (f64x2::from([1.0, 0.0]), f64x2::from([0.0, 1.0]));
        for (near, local) in near.iter().zip(&sea.bands) {
            let (shift, by) = near.shift();
            let tilt = f64x2::splat(local.tilt);
            off += shift * tilt;
            across += by[0] * tilt;
            along += by[1] * tilt;
        }
        let ([ox, oz], [a, c], [b, d]) = (off.to_array(), across.to_array(), along.to_array());
        // Where the water folds over itself the place is not single: the plain step then.
        let left = a * d - b * c;
        let step = if left > FOLDING { ((b * oz - d * ox) / left, (c * ox - a * oz) / left) } else { (-ox, -oz) };
        origin = (origin.0 + step.0, origin.1 + step.1);
        let last = pass == PASSES || step.0 * step.0 + step.1 * step.1 <= CLOSE * CLOSE;
        for (near, grid) in near.iter_mut().zip(grids) {
            if last || near.within(step) {
                near.go(step);
            } else {
                *near = grid.near(origin);
            }
        }
        if last {
            break;
        }
    }
    (near, (x - origin.0, z - origin.1))
}

/// The four cells of a band around a point, and each one's weight there.
struct Near<'a> {
    cells: [&'a Cell; 4],
    weight: [f64; 4],
    /// How far into its cell the point lies along each way, and how much of a cell a metre is.
    part: [f64; 2],
    cells_a_metre: f64,
}

/// What each of four cells brings to a point `x` and `z` of the way between them.
fn weight([x, z]: [f64; 2]) -> [f64; 4] {
    [(1.0 - x) * (1.0 - z), x * (1.0 - z), (1.0 - x) * z, x * z]
}

/// A band's cells, and what finds a place among them, worked out once for the places read together.
struct Grid<'a> {
    cells: &'a [Cell],
    side: usize,
    cells_a_metre: f64,
}

impl<'a> Grid<'a> {
    fn new(frame: &'a Frame) -> Self {
        let side = frame.side.max(1);
        Self { cells: &frame.cells, side, cells_a_metre: super::band::count(side) / frame.size }
    }

    /// The four cells around `(x, z)`.
    fn near(&self, (x, z): (f64, f64)) -> Near<'a> {
        const CALM: Cell = Cell { shift: [0.0; 2], height: 0.0, rise: 0.0, lift: 0.0, flow: [0.0; 2] };
        let n = self.side;
        let axis = |v: f64| {
            let (low, part) = cell(v * self.cells_a_metre, n);
            (low, if low + 1 < n { low + 1 } else { 0 }, part)
        };
        let ((i0, i1, fx), (j0, j1, fz)) = (axis(x), axis(z));
        let at = |i: usize| self.cells.get(i).unwrap_or(&CALM);
        let (near, far) = (n * j0, n * j1);
        Near {
            cells: [at(i0 + near), at(i1 + near), at(i0 + far), at(i1 + far)],
            weight: weight([fx, fz]),
            part: [fx, fz],
            cells_a_metre: self.cells_a_metre,
        }
    }
}

impl Near<'_> {
    /// Whether `(x, z)` metres on is still between its cells.
    fn within(&self, (x, z): (f64, f64)) -> bool {
        let [px, pz] = [self.part[0] + x * self.cells_a_metre, self.part[1] + z * self.cells_a_metre];
        (0.0..1.0).contains(&px) && (0.0..1.0).contains(&pz)
    }

    /// Goes `(x, z)` metres on, its cells' fields carried on straight, a cell past them at the furthest.
    fn go(&mut self, (x, z): (f64, f64)) {
        let on = |part: f64, by: f64| det::clamp(part + by * self.cells_a_metre, -1.0, 2.0);
        let [px, pz] = self.part;
        self.part = [on(px, x), on(pz, z)];
        self.weight = weight(self.part);
    }

    /// The water's shift there, along x and along z, and how both grow a metre along x and a metre along z.
    fn shift(&self) -> (f64x2, [f64x2; 2]) {
        let [a, b, c, d] = self.cells.map(|cell| f64x2::from(cell.shift));
        let ([wa, wb, wc, wd], [px, pz]) = (self.weight.map(f64x2::splat), self.part);
        let [px, qx, pz, qz] = [px, 1.0 - px, pz, 1.0 - pz].map(f64x2::splat);
        let (across, along) = ((b - a) * qz + (d - c) * pz, (c - a) * qx + (d - b) * px);
        let scale = f64x2::splat(self.cells_a_metre);
        (wa * a + wb * b + wc * c + wd * d, [across * scale, along * scale])
    }

    /// What `field` is there.
    fn blend(&self, field: impl Fn(&Cell) -> f64) -> f64 {
        let ([a, b, c, d], [wa, wb, wc, wd]) = (self.cells, self.weight);
        wa * field(a) + wb * field(b) + wc * field(c) + wd * field(d)
    }
}

/// Which of `n` cells that repeat for ever `g` lies in, and how far into it: `g` taken to the nearest whole number by adding
/// 1.5 · 2⁵², whose last bits are then that number's, and one less where that is past it. A `g` too large for that (or not a
/// number) lies in the first cell.
fn cell(g: f64, n: usize) -> (usize, f64) {
    const FAR: f64 = 6_755_399_441_055_744.0;
    let moved = g + FAR;
    let near = moved - FAR;
    // Not beyond 2⁵¹, where the sum's last bit is worth more than one.
    if g.is_nan() || g.abs() >= 2_251_799_813_685_248.0 {
        return (0, 0.0);
    }
    let whole = moved.to_bits().wrapping_sub(FAR.to_bits()).cast_signed();
    let (whole, floor) = if near > g { (whole - 1, near - 1.0) } else { (whole, near) };
    let cells = i64::try_from(n).unwrap_or(i64::MAX);
    let low = if n.is_power_of_two() { whole & (cells - 1) } else { whole.rem_euclid(cells) };
    (usize::try_from(low).unwrap_or(0), g - floor)
}

#[cfg(test)]
mod tests {
    use kn_units::{Meters, MetersPerSecond, Radians, Seconds};

    use super::{Grid, Near, OceanFrame, cell};
    use crate::{Ocean, SeaState};

    /// Each band's cells around `at`.
    fn near(frame: &OceanFrame, at: (f64, f64)) -> [Near<'_>; 2] {
        frame.bands.each_ref().map(|band| Grid::new(band).near(at))
    }

    /// Reads the storm at many places by [`OceanFrame::level`], and by plain steps taken until they stand still.
    #[test]
    fn the_sea_is_read_where_plain_steps_settle() {
        let state = SeaState {
            wind: MetersPerSecond::new(20.0),
            fetch: Meters::new(185_000.0),
            peakedness: 3.3,
            spreading: 10.0,
            heading: Radians::new(0.5),
        };
        let frame = Ocean::new(0xA111, &state, None).frame(Seconds::new(11.0));
        let plain = |x: f64, z: f64, passes: usize| {
            let mut at = (x, z);
            for _ in 0..passes {
                let shift = |k: usize| near(&frame, at).iter().map(|n| n.blend(|c| c.shift[k])).sum::<f64>();
                at = (x - shift(0), z - shift(1));
            }
            near(&frame, at).iter().map(|n| n.blend(|c| c.height)).sum::<f64>()
        };
        let (mut mine, mut four, mut run) = (Vec::new(), Vec::new(), Vec::new());
        let reader = frame.reader();
        for i in 0..20_000_u32 {
            let (x, z) = (f64::from(i) * 0.731, f64::from(i % 311) * 1.913);
            let there = plain(x, z, 60);
            mine.push((frame.level(x, z) - there).abs());
            run.push((reader.level(x, z) - there).abs());
            four.push((plain(x, z, 4) - there).abs());
        }
        mine.sort_by(f64::total_cmp);
        four.sort_by(f64::total_cmp);
        run.sort_by(f64::total_cmp);
        for k in [10_000, 18_000, 19_800, 19_980, 19_999] {
            println!("{k}: {:.6} m, one after another {:.6} m, four plain steps {:.6} m", mine[k], run[k], four[k]);
        }
        assert!(mine[19_800] < 2e-4 && mine[19_980] < four[19_980], "{} m", mine[19_800]);
        assert!(run[19_800] < 2e-5 && run[19_980] < mine[19_980], "{} m", run[19_800]);
    }

    #[test]
    fn a_place_lies_in_the_cell_its_floor_is() {
        for n in [1_usize, 7, 64, 256] {
            let cells = f64::from(u32::try_from(n).unwrap());
            for k in -4_000..4_000 {
                for g in [f64::from(k) * 0.125, f64::from(k) * 1.37, f64::from(k), f64::from(k) - 1e-12] {
                    let floor = libm::floor(g);
                    let low = floor - cells * libm::floor(floor / cells);
                    let (at, part) = cell(g, n);
                    assert_eq!((f64::from(u32::try_from(at).unwrap()), part), (low, g - floor), "{g} of {n}");
                }
            }
        }
        assert_eq!(cell(f64::NAN, 8), (0, 0.0));
        assert_eq!(cell(-0.0, 8), (0, 0.0));
    }
}
