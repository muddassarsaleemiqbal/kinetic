//! Reading the ocean's surface at a world point: bilinear lookup on each band's periodic grid, summed, with the
//! horizontal (Gerstner) displacement undone by fixed-point iteration so the height is that of the water that has
//! moved over the point, not of the water that started there (Tessendorf 2001 §4.4).

use kn_math::DVec3;
use kn_units::Meters;

use super::shoal::{Local, Shoaled, shoaled};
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
            let [dx, dz] = self.read(sea, |l| l.tilt, origin, |f| [&f.shift[0], &f.shift[1]]);
            origin = (x - dx, z - dz);
        }
        origin
    }

    fn surface_in(&self, sea: &Shoaled, at: (f64, f64)) -> Surface {
        let origin = self.origin(sea, at);
        let [height, rise, lift] = self.read(sea, |l| l.height, origin, |f| [&f.height, &f.rise, &f.lift]);
        let mut flow = [0.0; 2];
        for (band, local) in self.bands.iter().zip(&sea.bands) {
            let cells = Cells::locate(band, origin);
            let along = band.flow.each_ref().map(|field| cells.blend(field) * local.tilt);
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
                let height = |at| Cells::locate(band, at).blend(&band.height);
                (height(ahead) - height(behind)) * local.steep / (2.0 * SLOPE_STEP)
            };
            slope.iter_mut().zip(turn([fall(across), fall(along)], local.by)).for_each(|(sum, v)| *sum += v);
        }
        let [sx, sz] = slope;
        DVec3::new(-sx, 1.0, -sz).normalize_or(DVec3::Y)
    }

    /// The bands' sum of the fields `pick` names, read at the undisplaced point `at`, each band's times what `scale`
    /// takes from what `sea` makes of it.
    fn read<const F: usize>(
        &self,
        sea: &Shoaled,
        scale: impl Fn(&Local) -> f64,
        at: (f64, f64),
        pick: impl Fn(&Frame) -> [&Vec<f64>; F],
    ) -> [f64; F] {
        let mut sum = [0.0; F];
        for (band, local) in self.bands.iter().zip(&sea.bands) {
            let (cells, scale) = (Cells::locate(band, at), scale(local));
            for (s, field) in sum.iter_mut().zip(pick(band)) {
                *s += cells.blend(field) * scale;
            }
        }
        sum
    }
}

/// The four cells around a point and their weights.
struct Cells {
    index: [usize; 4],
    weight: [f64; 4],
}

impl Cells {
    fn locate(frame: &Frame, (x, z): (f64, f64)) -> Self {
        let n = frame.cells.max(1);
        let step = frame.size / super::band::count(n);
        let axis = |v: f64| {
            let g = v / step;
            let floor = libm::floor(g);
            let nf = super::band::count(n);
            let low = index(floor - nf * libm::floor(floor / nf)).unwrap_or(0) % n;
            (low, (low + 1) % n, g - floor)
        };
        let ((i0, i1, fx), (j0, j1, fz)) = (axis(x), axis(z));
        Self {
            index: [i0 + n * j0, i1 + n * j0, i0 + n * j1, i1 + n * j1],
            weight: [(1.0 - fx) * (1.0 - fz), fx * (1.0 - fz), (1.0 - fx) * fz, fx * fz],
        }
    }

    fn blend(&self, field: &[f64]) -> f64 {
        self.index.iter().zip(self.weight).map(|(&i, w)| w * field.get(i).copied().unwrap_or(0.0)).sum()
    }
}

/// A whole number below 2⁵² as an index: added to 2⁵², its value is its mantissa's bits.
fn index(x: f64) -> Option<usize> {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    if x.is_nan() || !(0.0..TWO52).contains(&x) {
        return None;
    }
    usize::try_from((x + TWO52).to_bits() - TWO52.to_bits()).ok()
}
