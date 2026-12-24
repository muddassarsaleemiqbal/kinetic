//! Reading the ocean's surface at a world point: bilinear lookup on each band's periodic grid, summed, with the
//! horizontal (Gerstner) displacement undone by fixed-point iteration so the height is that of the water that has
//! moved over the point, not of the water that started there (Tessendorf 2001 §4.4).

use kn_math::DVec3;
use kn_units::Meters;

use super::band::Cell;
use super::shoal::{Shoaled, shoaled};
use super::shore::{Bed, turn};
use super::{Frame, Mean};

/// Half the span of the central differences that give the surface's slope, m: half the chop band's cell.
const SLOPE_STEP: f64 = 0.25;
/// How many fixed-point passes undo the horizontal displacement; each cuts the error by the surface's steepness.
const PASSES: usize = 4;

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

    /// Where the water over `(x, z)` started from.
    fn origin(&self, sea: &Shoaled, (x, z): (f64, f64)) -> (f64, f64) {
        let mut origin = (x, z);
        for _ in 0..PASSES {
            let mut shift = [0.0; 2];
            for (band, local) in self.bands.iter().zip(&sea.bands) {
                let near = Near::new(band, origin);
                shift[0] += near.blend(|c| c.shift[0]) * local.tilt;
                shift[1] += near.blend(|c| c.shift[1]) * local.tilt;
            }
            origin = (x - shift[0], z - shift[1]);
        }
        origin
    }

    /// The surface's height over world point `(x, z)` in the depth the sea was made for: [`OceanFrame::surface`]'s, and nothing else.
    #[must_use]
    pub fn level(&self, x: f64, z: f64) -> f64 {
        let sea = &Shoaled::OPEN;
        let origin = self.origin(sea, (x, z));
        let bands = self.bands.iter().zip(&sea.bands);
        bands.map(|(band, local)| Near::new(band, origin).blend(|c| c.height) * local.height).fold(0.0, |s, h| s + h)
            + sea.setup
    }

    fn surface_in(&self, sea: &Shoaled, at: (f64, f64)) -> Surface {
        let origin = self.origin(sea, at);
        let (mut height, mut rise, mut lift, mut flow) = (0.0, 0.0, 0.0, [0.0; 2]);
        for (band, local) in self.bands.iter().zip(&sea.bands) {
            let near = Near::new(band, origin);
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
        for (band, local) in self.bands.iter().zip(&sea.bands) {
            let fall = |[ahead, behind]: [(f64, f64); 2]| {
                let height = |at| Near::new(band, at).blend(|c| c.height);
                (height(ahead) - height(behind)) * local.steep / (2.0 * SLOPE_STEP)
            };
            slope.iter_mut().zip(turn([fall(across), fall(along)], local.by)).for_each(|(sum, v)| *sum += v);
        }
        let [sx, sz] = slope;
        DVec3::new(-sx, 1.0, -sz).normalize_or(DVec3::Y)
    }
}

/// The four cells of a band around a point, and each one's weight there.
struct Near<'a> {
    cells: [&'a Cell; 4],
    weight: [f64; 4],
}

impl<'a> Near<'a> {
    fn new(frame: &'a Frame, (x, z): (f64, f64)) -> Self {
        const CALM: Cell = Cell { shift: [0.0; 2], height: 0.0, rise: 0.0, lift: 0.0, flow: [0.0; 2] };
        let n = frame.side.max(1);
        let step = frame.size / super::band::count(n);
        let axis = |v: f64| {
            let (low, part) = cell(v / step, n);
            (low, if low + 1 < n { low + 1 } else { 0 }, part)
        };
        let ((i0, i1, fx), (j0, j1, fz)) = (axis(x), axis(z));
        let index = [i0 + n * j0, i1 + n * j0, i0 + n * j1, i1 + n * j1];
        Self {
            cells: index.map(|i| frame.cells.get(i).unwrap_or(&CALM)),
            weight: [(1.0 - fx) * (1.0 - fz), fx * (1.0 - fz), (1.0 - fx) * fz, fx * fz],
        }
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
    use super::cell;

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
