//! Reading the ocean's surface at a world point: bilinear lookup on each band's periodic grid, summed, with the
//! horizontal (Gerstner) displacement undone by fixed-point iteration so the height is that of the water that has
//! moved over the point, not of the water that started there (Tessendorf 2001 §4.4).

use kn_math::DVec3;

use super::Frame;

/// Half the span of the central differences that give the surface's slope, m: half the chop band's cell.
const SLOPE_STEP: f64 = 0.25;
/// How many fixed-point passes undo the horizontal displacement; each cuts the error by the surface's steepness.
const PASSES: usize = 4;

/// Both bands' surface fields at one time.
#[derive(Clone, Debug, PartialEq)]
pub struct OceanFrame {
    /// The swell band's and the chop band's fields.
    pub bands: [Frame; 2],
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
}

impl OceanFrame {
    /// The surface over world point `(x, z)`.
    #[must_use]
    pub fn surface(&self, x: f64, z: f64) -> Surface {
        let mut origin = (x, z);
        for _ in 0..PASSES {
            let [dx, dz] = self.read(origin, |f| [&f.shift[0], &f.shift[1]]);
            origin = (x - dx, z - dz);
        }
        let [height, rise, lift, ux, uz] = self.read(origin, |f| [&f.height, &f.rise, &f.lift, &f.flow[0], &f.flow[1]]);
        Surface { height, velocity: DVec3::new(ux, rise, uz), lift }
    }

    /// The surface's upward unit normal over `(x, z)`, `(−∂η/∂x, 1, −∂η/∂z)` normalised, its slopes by central
    /// differences 0.5 m wide.
    #[must_use]
    pub fn normal(&self, x: f64, z: f64) -> DVec3 {
        let h = |dx: f64, dz: f64| self.surface(x + dx, z + dz).height;
        let span = 2.0 * SLOPE_STEP;
        let sx = (h(SLOPE_STEP, 0.0) - h(-SLOPE_STEP, 0.0)) / span;
        let sz = (h(0.0, SLOPE_STEP) - h(0.0, -SLOPE_STEP)) / span;
        DVec3::new(-sx, 1.0, -sz).normalize_or(DVec3::Y)
    }

    /// The bands' sum of the fields `pick` names, read at the undisplaced point `at`.
    fn read<const F: usize>(&self, at: (f64, f64), pick: impl Fn(&Frame) -> [&Vec<f64>; F]) -> [f64; F] {
        let mut sum = [0.0; F];
        for band in &self.bands {
            let cells = Cells::locate(band, at);
            for (s, field) in sum.iter_mut().zip(pick(band)) {
                *s += cells.blend(field);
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
