//! A hull's hydrostatics over its draft (`lod-systems.md` §2.2, LOD2): at even drafts from the keel, the volume it
//! displaces, its waterplane's area, the volume's first moment above the keel and the waterplane's second moments
//! about its centre, athwartships and fore and aft. A far boat floats where its mass displaces its volume, its
//! metacentric heights `GM = KB + I/∇ − KG` from the same (Rawson & Tupper, *Basic Ship Theory*, 5th ed., 2001,
//! ch. 4). The volume and its moment are read as cubics whose slopes are the waterplane's area and its moment
//! (`d∇/dT = A_wp`, `d(∇ KB)/dT = A_wp T`), the second moments as the cubic through the four nearest drafts, so a
//! wall-sided or a V-sectioned hull is exact.

use kn_units::{CubicMeters, Kilograms, KilogramsPerCubicMeter, Meters, SquareMeters};

use crate::stat::count;

/// The hull at one draft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HullSlice {
    /// The volume below the waterline.
    pub volume: CubicMeters,
    /// The waterplane's area.
    pub waterplane: SquareMeters,
    /// The volume's centre's height above the keel.
    pub buoyancy: Meters,
    /// The waterplane's second moment about its centreline (athwartships), m⁴.
    pub transverse: f64,
    /// Its second moment about its centre's transverse axis (fore and aft), m⁴.
    pub longitudinal: f64,
}

/// A boat afloat on calm water by its table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Afloat {
    /// Its draft above the keel.
    pub draft: Meters,
    /// The volume it displaces.
    pub volume: CubicMeters,
    /// Its centre of buoyancy above the keel.
    pub buoyancy: Meters,
    /// Its transverse and longitudinal metacentric heights.
    pub gm: (Meters, Meters),
}

/// A hull's hydrostatic table.
#[derive(Clone, Debug, PartialEq)]
pub struct HullTable {
    step: f64,
    slices: Vec<HullSlice>,
}

impl HullTable {
    /// A table of `slices` at drafts `0, step, 2 step, …` above the keel (at least two). `None` if the step is not
    /// positive or there are too few.
    #[must_use]
    pub fn new(step: Meters, slices: Vec<HullSlice>) -> Option<Self> {
        (step.value() > 0.0 && slices.len() >= 2).then_some(Self { step: step.value(), slices })
    }

    /// Where a boat of `mass` floats in water of `density`, its centre of gravity `kg` above the keel. `None` if it
    /// sinks past the table's deepest draft.
    #[must_use]
    pub fn afloat(&self, mass: Kilograms, density: KilogramsPerCubicMeter, kg: Meters) -> Option<Afloat> {
        let want = mass.value() / density.value();
        let last = self.slices.last()?;
        if want > last.volume.value() || want < 0.0 {
            return None;
        }
        // The interval the volume falls in, then its cubic solved by bisection (it rises).
        let k = self.slices.partition_point(|s| s.volume.value() < want).max(1).min(self.slices.len() - 1);
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.volume_in(k - 1, mid) < want {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t = 0.5 * (lo + hi);
        let draft = self.step * (count(k - 1) + t);
        let (a, b) = (self.slices.get(k - 1)?, self.slices.get(k)?);
        let moment = hermite(
            (a.volume.value() * a.buoyancy.value(), b.volume.value() * b.buoyancy.value()),
            (a.waterplane.value() * self.step * count(k - 1), b.waterplane.value() * self.step * count(k)),
            self.step,
            t,
        );
        let volume = want.max(1e-12);
        let kb = moment / volume;
        let gm = |i: f64| Meters::new(kb + i / volume - kg.value());
        let transverse = self.cubic(draft, |s| s.transverse);
        let longitudinal = self.cubic(draft, |s| s.longitudinal);
        Some(Afloat {
            draft: Meters::new(draft),
            volume: CubicMeters::new(want),
            buoyancy: Meters::new(kb),
            gm: (gm(transverse), gm(longitudinal)),
        })
    }

    /// `of` at `draft`: the cubic through the four slices nearest it (Lagrange's form).
    fn cubic(&self, draft: f64, of: impl Fn(&HullSlice) -> f64) -> f64 {
        let n = self.slices.len();
        let at = self.slices.iter().enumerate().filter(|(i, _)| self.step * count(*i) <= draft).count();
        let first = at.saturating_sub(2).min(n.saturating_sub(4.min(n)));
        let points: Vec<(f64, f64)> = (first..(first + 4).min(n))
            .filter_map(|i| self.slices.get(i).map(|s| (self.step * count(i), of(s))))
            .collect();
        points
            .iter()
            .enumerate()
            .map(|(i, &(xi, yi))| {
                let w: f64 = points
                    .iter()
                    .enumerate()
                    .filter(|&(j, _)| j != i)
                    .map(|(_, &(xj, _))| (draft - xj) / (xi - xj))
                    .product();
                yi * w
            })
            .sum()
    }

    /// The volume a share `t` across the interval from slice `k` to the next.
    fn volume_in(&self, k: usize, t: f64) -> f64 {
        let (Some(a), Some(b)) = (self.slices.get(k), self.slices.get(k + 1)) else { return 0.0 };
        hermite((a.volume.value(), b.volume.value()), (a.waterplane.value(), b.waterplane.value()), self.step, t)
    }

    /// The deepest draft it holds.
    #[must_use]
    pub fn deepest(&self) -> Meters {
        Meters::new(self.step * count(self.slices.len().saturating_sub(1)))
    }

    /// Its slices.
    #[must_use]
    pub fn slices(&self) -> &[HullSlice] {
        &self.slices
    }
}

/// The cubic Hermite from `y0` to `y1` with slopes `d0`, `d1` over an interval of `h`, at a share `t` across.
fn hermite((y0, y1): (f64, f64), (d0, d1): (f64, f64), h: f64, t: f64) -> f64 {
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * y0 + (t3 - 2.0 * t2 + t) * h * d0 + (-2.0 * t3 + 3.0 * t2) * y1 + (t3 - t2) * h * d1
}
