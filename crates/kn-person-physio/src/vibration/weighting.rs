//! ISO 2631-1's frequency weightings `W_k` and `W_d` (ISO 2631-1:1997, Annex A).

use core::f64::consts::{FRAC_1_SQRT_2, PI};

use kn_math::Complex;

use super::Biquad;

/// The rate the weightings run at: the physics step, 240 Hz.
pub const RATE: f64 = 240.0;

/// Which weighting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Weighting {
    /// `W_k`, vertical (z) on the seat: band-limited 0.4–100 Hz, the acceleration–velocity transition at 12.5 Hz
    /// (`Q = 0.63`) and the upward step between 2.37 and 3.35 Hz (`Q = 0.91`).
    Vertical,
    /// `W_d`, horizontal (x and y) on the seat: band-limited 0.4–100 Hz and the transition at 2 Hz (`Q = 0.63`).
    Horizontal,
}

/// The high shelf restoring the bilinear transform's squeeze near 120 Hz, (corner Hz, gain dB, slope), fitted once
/// to bring the whole chain within 0.07 dB of Annex A's analogue weighting at every one-third-octave centre from 0.1
/// to 80 Hz (`docs/decisions.md` §463).
const SHELF_K: (f64, f64, f64) = (70.4, 4.51, 0.585);
/// The same for `W_d`.
const SHELF_D: (f64, f64, f64) = (85.8, 7.07, 0.423);

/// One weighting as a chain of five biquads.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WeightingFilter {
    sections: [Biquad; 5],
}

/// Annex A's angular corner, rad/s.
fn w(f: f64) -> f64 {
    2.0 * PI * f
}

impl WeightingFilter {
    /// The weighting's filter at [`RATE`].
    #[must_use]
    pub fn new(weighting: Weighting) -> Self {
        let (w1, w2) = (w(0.4), w(100.0));
        let q1 = FRAC_1_SQRT_2;
        // Band limiting: a high pass at 0.4 Hz and a low pass at 100 Hz, both Butterworth (eqs. A.1, A.2).
        let high = Biquad::bilinear([1.0, 0.0, 0.0], [1.0, w1 / q1, w1 * w1], 0.4, RATE);
        let low = Biquad::bilinear([0.0, 0.0, w2 * w2], [1.0, w2 / q1, w2 * w2], 100.0, RATE);
        let (f3, q4) = match weighting {
            Weighting::Vertical => (12.5, 0.63),
            Weighting::Horizontal => (2.0, 0.63),
        };
        // The acceleration–velocity transition (eq. A.3), f3 = f4.
        let (w3, w4) = (w(f3), w(f3));
        let transition = Biquad::bilinear([0.0, 1.0 / w3, 1.0], [1.0 / (w4 * w4), 1.0 / (q4 * w4), 1.0], f3, RATE);
        let (step, shelf) = match weighting {
            Weighting::Vertical => {
                // The upward step (eq. A.4): from (f5/f6)² at low frequency to 1 above.
                let (w5, w6, q) = (w(2.37), w(3.35), 0.91);
                (Biquad::bilinear([1.0, w5 / q, w5 * w5], [1.0, w6 / q, w6 * w6], 3.0, RATE), SHELF_K)
            }
            Weighting::Horizontal => (Biquad::IDENTITY, SHELF_D),
        };
        let shelf = Biquad::high_shelf(shelf.0, shelf.1, shelf.2, RATE);
        Self { sections: [high, low, transition, step, shelf] }
    }

    /// Filters one sample of acceleration, m/s², into its weighted value.
    pub fn run(&mut self, x: f64) -> f64 {
        self.sections.iter_mut().fold(x, |y, s| s.run(y))
    }

    /// The weighting's gain at `frequency` Hz.
    #[must_use]
    pub fn gain(&self, frequency: f64) -> f64 {
        self.sections.iter().fold(Complex::ONE, |h, s| h * s.response(frequency, RATE)).abs()
    }
}
