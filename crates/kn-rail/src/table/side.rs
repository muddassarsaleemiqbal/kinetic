//! One side: the rail's upper envelope, the wheel placed over it, and where they come nearest.

use libm::{atan, cos, sin, sqrt};

use crate::section::Section;

/// Bin width of the rail's envelope.
const BIN: f64 = 2.5e-5;
/// Neighbours either side for a contact's angle and curvature: half a millimetre at the usual sampling.
const REACH: usize = 10;
/// A second contact must lie at least this far across from the first.
pub(super) const APART: f64 = 0.003;
/// Samples either side for a contact's parabolic vertex.
const VERTEX: usize = 5;
/// Either way for the envelope's slope.
const SLOPE: f64 = 2.5e-4;
/// How steep a wheel's root rises before it is its flange: the slope of half a radian, about 29°, over every tread and
/// under every flange's face (EN 13715: 70° and more).
const FACE: f64 = 0.546;

/// The rail as its side sees it: outward `X` from the track's centre, height `H`.
pub(super) struct Rail {
    start: f64,
    heights: Vec<f64>,
    points: Vec<[f64; 2]>,
}

/// One wheel's points relative to its axle's centre: outward `Y`, down `Z = −r`, and the radius `r`.
pub(super) struct Wheel {
    points: Vec<[f64; 3]>,
}

/// Where a wheel comes nearest its rail.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Near {
    pub gap: f64,
    pub x: f64,
    pub angle: f64,
    pub radius: f64,
    pub curvature: f64,
}

impl Rail {
    pub(super) fn new(section: &Section, at: f64, incline: f64) -> Self {
        let (c, s) = (cos(incline), sin(incline));
        let points: Vec<[f64; 2]> =
            section.points().iter().map(|&[v, h]| [at + v * c - h * s, v * s + h * c]).collect();
        let lo = points.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        let hi = points.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let mut heights: Vec<f64> = Vec::new();
        if lo.is_finite() && hi.is_finite() {
            let mut x = lo;
            while x <= hi + BIN {
                heights.push(f64::NEG_INFINITY);
                x += BIN;
            }
        }
        // Each segment between samples fills every bin it spans: the envelope is the highest material over a bin.
        for pair in points.windows(2) {
            if let [[x0, h0], [x1, h1]] = pair {
                let (a, b) = if x0 <= x1 { ((*x0, *h0), (*x1, *h1)) } else { ((*x1, *h1), (*x0, *h0)) };
                let mut x = a.0;
                loop {
                    let f = if b.0 > a.0 { ((x - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) } else { 1.0 };
                    let h = a.1 + (b.1 - a.1) * f;
                    let slot = ((x - lo) / BIN).floor();
                    if let Some(cell) = usize_of(slot).and_then(|i| heights.get_mut(i)) {
                        *cell = cell.max(h);
                    }
                    if x >= b.0 {
                        break;
                    }
                    x = (x + BIN).min(b.0);
                }
            }
        }
        Rail { start: lo, heights, points }
    }

    /// The envelope's height at `x`, `None` off the rail.
    pub(super) fn height(&self, x: f64) -> Option<f64> {
        let f = (x - self.start) / BIN;
        let i = usize_of(f.floor())?;
        let h0 = *self.heights.get(i)?;
        let h1 = self.heights.get(i + 1).copied().unwrap_or(h0);
        if !h0.is_finite() || !h1.is_finite() {
            return None;
        }
        Some(h0 + (h1 - h0) * (f - f.floor()))
    }

    /// The envelope's slope at `x`, over a quarter of a millimetre either way: nought off the rail.
    pub(super) fn slope(&self, x: f64) -> f64 {
        let (a, b) = (x - SLOPE, x + SLOPE);
        match (self.height(a), self.height(x), self.height(b)) {
            (Some(p), _, Some(q)) => (q - p) / (2.0 * SLOPE),
            (None, Some(p), Some(q)) | (Some(p), Some(q), None) => (q - p) / SLOPE,
            _ => 0.0,
        }
    }
}

/// A non-negative whole number below 2⁵² as an index: added to 2⁵², its value is its mantissa's bits.
pub(crate) fn usize_of(x: f64) -> Option<usize> {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    let x = x.floor();
    if x.is_nan() || !(0.0..TWO52).contains(&x) {
        return None;
    }
    usize::try_from((x + TWO52).to_bits() - TWO52.to_bits()).ok()
}

impl Wheel {
    pub(super) fn new(section: &Section, taping: f64) -> Self {
        Wheel { points: section.points().iter().map(|&[u, r]| [taping + u, -r, r]).collect() }
    }

    /// How far out from the track's centre its flange's face begins, inward of its taping line at `taping`: the first
    /// place there as steep as [`FACE`]. `None` for a wheel with no flange.
    pub(super) fn root(&self, taping: f64) -> Option<f64> {
        let steep = |pair: &[[f64; 3]]| match pair {
            [a, b] if (a[0] - b[0]).abs() > 0.0 => (b[1] - a[1]) / (b[0] - a[0]) > FACE,
            _ => false,
        };
        let faces = self.points.windows(2).filter(|p| steep(p)).filter_map(|p| p.first()).map(|p| p[0]);
        faces.filter(|y| *y < taping).reduce(f64::max)
    }

    /// Its points, `(Y, r, dy)`, each with the width it stands for.
    pub(super) fn widths(&self) -> impl Iterator<Item = (f64, f64, f64)> + '_ {
        self.points.iter().enumerate().map(|(i, &[y, _, r])| {
            let at = |j: usize| self.points.get(j).map_or(y, |p| p[0]);
            (y, r, 0.5 * (at(i + 1) - at(i.saturating_sub(1))).abs())
        })
    }

    fn placed(&self, centre: f64, lift: f64, roll: f64) -> impl Iterator<Item = (f64, f64, f64)> + '_ {
        let (c, s) = (cos(roll), sin(roll));
        self.points.iter().map(move |&[y, z, r]| (centre + c * y - s * z, lift + s * y + c * z, r))
    }
}

/// The smallest gap of `wheel` over `rail` with its axle at `centre`, lifted `lift` and rolled `roll`.
pub(super) fn least(rail: &Rail, wheel: &Wheel, (centre, lift, roll): (f64, f64, f64)) -> f64 {
    wheel
        .placed(centre, lift, roll)
        .filter_map(|(x, h, _)| rail.height(x).map(|top| h - top))
        .fold(f64::INFINITY, f64::min)
}

/// The nearest place and the next separate one, with their angles, radii and curvatures.
pub(super) fn nearest(rail: &Rail, wheel: &Wheel, at: (f64, f64, f64)) -> (Near, Option<Near>) {
    let placed: Vec<(f64, f64, f64)> = wheel.placed(at.0, at.1, at.2).collect();
    let gaps: Vec<Option<f64>> = placed.iter().map(|&(x, h, _)| rail.height(x).map(|top| h - top)).collect();
    let mut first: Option<usize> = None;
    for (i, g) in gaps.iter().enumerate() {
        if let Some(g) = g
            && first.and_then(|f| gaps.get(f).copied().flatten()).is_none_or(|best| *g < best)
        {
            first = Some(i);
        }
    }
    let Some(i) = first else { return (Near::default(), None) };
    let primary = describe(rail, &placed, &gaps, i);
    // A separate local minimum, at least APART across, is the second contact's candidate.
    let mut second: Option<(usize, f64)> = None;
    for (j, g) in gaps.iter().enumerate() {
        let (Some(g), Some(&(x, _, _))) = (g, placed.get(j)) else { continue };
        if (x - primary.x).abs() < APART {
            continue;
        }
        let lower = |k: Option<usize>| k.and_then(|k| gaps.get(k).copied().flatten()).is_none_or(|n| *g <= n);
        if lower(j.checked_sub(REACH)) && lower(Some(j + REACH)) && second.is_none_or(|(_, b)| *g < b) {
            second = Some((j, *g));
        }
    }
    (primary, second.map(|(j, _)| describe(rail, &placed, &gaps, j)))
}

fn describe(rail: &Rail, placed: &[(f64, f64, f64)], gaps: &[Option<f64>], i: usize) -> Near {
    let here = placed.get(i).copied().unwrap_or_default();
    let before = placed.get(i.saturating_sub(REACH)).copied().unwrap_or(here);
    let after = placed.get(i + REACH).or(placed.last()).copied().unwrap_or(here);
    let (dx, dh) = (after.0 - before.0, after.1 - before.1);
    let angle = if dx.abs() > 0.0 { atan(dh / dx) } else { core::f64::consts::FRAC_PI_2 };
    // The wheel's underside is convex towards the rail when it bends up away from it.
    let wheel = bend([before.0, before.1], [here.0, here.1], [after.0, after.1]);
    let k = rail
        .points
        .iter()
        .enumerate()
        .map(|(j, p)| (j, (p[0] - here.0).powi(2) + (p[1] - here.1).powi(2)))
        .fold((0, f64::INFINITY), |best, c| if c.1 < best.1 { c } else { best })
        .0;
    let r = |j: usize| rail.points.get(j).copied().unwrap_or([here.0, here.1]);
    let rail_bend = -bend(r(k.saturating_sub(REACH)), r(k), r((k + REACH).min(rail.points.len().saturating_sub(1))));
    let (x, radius) = vertex(placed, gaps, i).unwrap_or((here.0, here.2));
    Near {
        gap: gaps.get(i).copied().flatten().unwrap_or(f64::INFINITY),
        x,
        angle,
        radius,
        curvature: wheel + rail_bend,
    }
}

/// The parabola's vertex through the gaps `VERTEX` samples either side of the nearest one: the contact's place and
/// radius found to a fraction of the sampling, which a minimum over samples alone leaves a whole step out.
fn vertex(placed: &[(f64, f64, f64)], gaps: &[Option<f64>], i: usize) -> Option<(f64, f64)> {
    let (b, a) = (i.checked_sub(VERTEX)?, i + VERTEX);
    let (g0, g1, g2) = (gaps.get(b).copied()??, gaps.get(i).copied()??, gaps.get(a).copied()??);
    let curve = g0 - 2.0 * g1 + g2;
    if curve.is_nan() || curve <= 0.0 {
        return None;
    }
    // The vertex in steps of VERTEX samples, from the middle one, kept within the three.
    let t = (0.5 * (g0 - g2) / curve).clamp(-1.0, 1.0);
    let here = placed.get(i)?;
    let to = if t < 0.0 { placed.get(b)? } else { placed.get(a)? };
    let f = t.abs();
    Some((here.0 + (to.0 - here.0) * f, here.2 + (to.2 - here.2) * f))
}

/// The signed curvature of the circle through three points, positive when the middle one lies below the chord (the
/// curve bends up on both sides).
fn bend(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    let (ab, bc, ca) = (dist(a, b), dist(b, c), dist(c, a));
    let area2 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if ab * bc * ca <= 0.0 {
        return 0.0;
    }
    let kappa = 2.0 * area2.abs() / (ab * bc * ca);
    // The chord's normal with an upward part; the middle point's side of it.
    let (tx, th) = (c[0] - a[0], c[1] - a[1]);
    let (nx, nh) = if tx >= 0.0 { (-th, tx) } else { (th, -tx) };
    let side = (b[0] - a[0]) * nx + (b[1] - a[1]) * nh;
    if side < 0.0 { kappa } else { -kappa }
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    sqrt((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2))
}
