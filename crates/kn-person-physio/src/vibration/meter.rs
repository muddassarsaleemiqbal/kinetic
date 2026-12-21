//! The seat's weighted acceleration, running over 10 s.

use kn_math::det;
use kn_units::{MetersPerSecondSquared, Seconds};

use super::{RATE, Weighting, WeightingFilter};

/// The running RMS's time constant: 10 s (`person-physiology-camera.md` §1.3).
const RUNNING: f64 = 10.0;
/// ISO 2631-1's multiplying factor for the horizontal axes in the health assessment (§7.2.3).
const HEALTH_HORIZONTAL: f64 = 1.4;

/// One sample of the seat's acceleration, in the seat's frame (ISO 2631-1's basicentric axes).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SeatAcceleration {
    /// Fore and aft, x.
    pub fore_aft: MetersPerSecondSquared,
    /// Side to side, y.
    pub lateral: MetersPerSecondSquared,
    /// Up and down, z.
    pub vertical: MetersPerSecondSquared,
}

/// The weighted acceleration on a seat: `W_d` on x and y, `W_k` on z, each squared into an exponential running mean
/// with a 10 s time constant (ISO 2631-1 §6.3.1's running RMS, its exponential form), sampled at 240 Hz. A mean square
/// is one number a axis, so the meter is the 15 biquads' state and three numbers.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RideMeter {
    x: WeightingFilter,
    y: WeightingFilter,
    z: WeightingFilter,
    mean_square: [f64; 3],
    keep: f64,
}

impl Default for RideMeter {
    fn default() -> Self {
        Self::new()
    }
}

impl RideMeter {
    /// A meter at rest.
    #[must_use]
    pub fn new() -> Self {
        Self {
            x: WeightingFilter::new(Weighting::Horizontal),
            y: WeightingFilter::new(Weighting::Horizontal),
            z: WeightingFilter::new(Weighting::Vertical),
            mean_square: [0.0; 3],
            keep: det::exp(-1.0 / (RATE * RUNNING)),
        }
    }

    /// The time between samples.
    #[must_use]
    pub fn period() -> Seconds {
        Seconds::new(1.0 / RATE)
    }

    /// Takes one 240 Hz sample.
    pub fn sample(&mut self, a: SeatAcceleration) {
        let weighted = [self.x.run(a.fore_aft.value()), self.y.run(a.lateral.value()), self.z.run(a.vertical.value())];
        let keep = self.keep;
        for (ms, aw) in self.mean_square.iter_mut().zip(weighted) {
            *ms = keep * *ms + (1.0 - keep) * aw * aw;
        }
    }

    /// The running weighted RMS of each axis, x, y and z.
    #[must_use]
    pub fn axes(&self) -> [MetersPerSecondSquared; 3] {
        self.mean_square.map(|ms| MetersPerSecondSquared::new(det::sqrt(ms.max(0.0))))
    }

    /// The comfort value: the root sum of squares of the three axes with unit factors (ISO 2631-1 §8.2.3), the
    /// `a_w` the engineering view plots.
    #[must_use]
    pub fn comfort(&self) -> MetersPerSecondSquared {
        MetersPerSecondSquared::new(det::sqrt(self.mean_square.iter().sum::<f64>().max(0.0)))
    }

    /// The health value: the largest axis, horizontal ones by 1.4 (ISO 2631-1 §7.2.2), as Directive 2002/44/EC's
    /// daily exposure compares with its 1.15 m/s² limit.
    #[must_use]
    pub fn health(&self) -> MetersPerSecondSquared {
        let [x, y, z] = self.axes().map(MetersPerSecondSquared::value);
        MetersPerSecondSquared::new(det::max(det::max(HEALTH_HORIZONTAL * x, HEALTH_HORIZONTAL * y), z))
    }
}
