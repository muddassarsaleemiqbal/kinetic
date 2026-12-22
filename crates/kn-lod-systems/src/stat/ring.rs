//! A closed route: a road's height sampled at even steps of its arc length, joined end to start (a ring road, or a
//! rail loop), with its grade between samples.

use kn_units::Meters;

/// A closed route of piecewise-linear height along its arc length.
#[derive(Clone, Debug, PartialEq)]
pub struct Ring {
    spacing: f64,
    heights: Vec<f64>,
    /// The height summed along the road up to each sample, m², and round to the start again.
    summed: Vec<f64>,
}

impl Ring {
    /// A ring of `heights` (at least two) `spacing` apart along the road, the last joined to the first. `None` if a
    /// step climbs as much as its length or the spacing is not positive.
    #[must_use]
    pub fn new(spacing: Meters, heights: &[Meters]) -> Option<Self> {
        let spacing = spacing.value();
        let heights: Vec<f64> = heights.iter().map(|h| h.value()).collect();
        let steep = heights.iter().zip(heights.iter().cycle().skip(1)).any(|(a, b)| (b - a).abs() >= spacing);
        if spacing <= 0.0 || heights.len() < 2 || steep {
            return None;
        }
        let mut summed = Vec::with_capacity(heights.len() + 1);
        let mut total = 0.0;
        summed.push(total);
        for (a, b) in heights.iter().zip(heights.iter().cycle().skip(1)) {
            total += 0.5 * (a + b) * spacing;
            summed.push(total);
        }
        Some(Self { spacing, heights, summed })
    }

    /// Its length round.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(self.span())
    }

    fn span(&self) -> f64 {
        self.spacing * count(self.heights.len())
    }

    /// A position brought into `[0, length)`.
    pub(crate) fn wrap(&self, s: f64) -> f64 {
        let span = self.span();
        let w = s - span * libm::floor(s / span);
        if w >= span { 0.0 } else { w }
    }

    /// Its height at arc length `s` (any, wrapped round).
    #[must_use]
    pub fn height(&self, s: Meters) -> Meters {
        Meters::new(self.height_at(s.value()))
    }

    fn height_at(&self, s: f64) -> f64 {
        let s = self.wrap(s);
        let k = libm::floor(s / self.spacing);
        let t = s / self.spacing - k;
        let n = self.heights.len();
        let i = index(k).unwrap_or(0) % n.max(1);
        let a = self.heights.get(i).copied().unwrap_or(0.0);
        let b = self.heights.get((i + 1) % n.max(1)).copied().unwrap_or(a);
        a + (b - a) * t
    }

    /// The height that a weight spread evenly over `length` behind `from` gains going on by `run` along the road (`run`
    /// may pass round the ring).
    pub(crate) fn climb(&self, from: f64, run: f64, length: f64) -> f64 {
        // Whole laps climb nothing.
        let span = self.span();
        let part = run - span * libm::trunc(run / span);
        if length <= 0.0 {
            return self.height_at(from + part) - self.height_at(from);
        }
        self.mean_height(from + part, length) - self.mean_height(from, length)
    }

    /// The mean height over the `length` of road behind `s`.
    fn mean_height(&self, s: f64, length: f64) -> f64 {
        (self.area(s) - self.area(s - length)) / length
    }

    /// The road's height summed along it from the ring's start to `s` (any side of it, laps counted), m²: exactly, its
    /// height being straight between samples.
    fn area(&self, s: f64) -> f64 {
        let span = self.span();
        let laps = libm::floor(s / span);
        let on = self.wrap(s);
        let k = libm::floor(on / self.spacing);
        let part = on - k * self.spacing;
        let i = index(k).unwrap_or(0).min(self.heights.len() - 1);
        let start = self.heights.get(i).copied().unwrap_or(0.0);
        let before = self.summed.get(i).copied().unwrap_or(0.0);
        laps * self.summed.last().copied().unwrap_or(0.0) + before + 0.5 * (start + self.height_at(on)) * part
    }
}

/// A whole number below 2⁵² as an index: added to 2⁵², its value is its mantissa's bits.
pub(crate) fn index(x: f64) -> Option<usize> {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    if x.is_nan() || !(0.0..TWO52).contains(&x) {
        return None;
    }
    usize::try_from((x + TWO52).to_bits() - TWO52.to_bits()).ok()
}

/// `n` as a float, exactly below 2⁵³.
pub(crate) fn count(n: usize) -> f64 {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    f64::from(u32::try_from(n >> 32).unwrap_or(u32::MAX)) * 4_294_967_296.0
        + f64::from(u32::try_from(n & 0xFFFF_FFFF).unwrap_or(0))
}
