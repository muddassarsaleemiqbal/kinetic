//! The second-order memory filter: `K(s) = K₀ s / (s² + 2ζ ω_p s + ω_p²)`.
//!
//! Its impulse response starts at `K₀` and its real part peaks at `ω_p` at `K₀/(2ζ ω_p)`. The fit takes `K₀` from
//! the curve's area, exactly `K(0) = (2/π) ∫ B(ω) dω` (T. F. Ogilvie, "Recent progress toward the understanding and
//! prediction of ship motions", *5th Symposium on Naval Hydrodynamics*, 1964), and `ω_p` and `ζ` from its peak, so
//! the filter keeps the curve's total and its highest point. Its real part is never negative, so it never gives energy
//! back. Time-stepped by the trapezoid rule, which keeps that.

use core::f64::consts::PI;

/// The intervals of Simpson's rule over the curve.
const INTERVALS: u32 = 4096;

/// A memory filter (`K₀` in the curve's units per second, `ω_p` rad/s, `ζ`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kernel {
    /// `K₀`, the impulse response at its start.
    pub gain: f64,
    /// `ω_p`, where its damping peaks.
    pub peak: f64,
    /// `ζ`, the filter's damping ratio.
    pub ratio: f64,
}

impl Kernel {
    /// No memory.
    pub const NONE: Self = Self { gain: 0.0, peak: 0.0, ratio: 0.0 };

    /// The filter keeping the area and the peak of the damping `curve` over `0 ..= top` rad/s, where it is taken to
    /// have fallen to nothing.
    #[must_use]
    pub fn fit(curve: impl Fn(f64) -> f64, top: f64) -> Self {
        if top <= 0.0 {
            return Self::NONE;
        }
        let h = top / f64::from(INTERVALS);
        let (mut area, mut best, mut highest) = (0.0, 0_u32, f64::NEG_INFINITY);
        for i in 0..=INTERVALS {
            let b = curve(f64::from(i) * h);
            let weight = if i == 0 || i == INTERVALS {
                1.0
            } else if i.is_multiple_of(2) {
                2.0
            } else {
                4.0
            };
            area += weight * b;
            if b > highest {
                (best, highest) = (i, b);
            }
        }
        let gain = 2.0 / PI * area * h / 3.0;
        if gain <= 0.0 || highest <= 0.0 || best == 0 || best == INTERVALS {
            return Self::NONE;
        }
        // The parabola through the highest sample and its neighbours.
        let at = f64::from(best) * h;
        let (left, right) = (curve(at - h), curve(at + h));
        let bend = left - 2.0 * highest + right;
        let (peak, top_value) = if bend < 0.0 {
            let shift = 0.5 * (left - right) / bend;
            (at + shift * h, highest - 0.25 * (left - right) * shift)
        } else {
            (at, highest)
        };
        Self { gain, peak, ratio: gain / (2.0 * peak * top_value) }
    }

    /// `K(jω)`, real part (the damping) and imaginary part (`ω` times the added mass less its infinite-frequency
    /// value).
    #[must_use]
    pub fn response(self, omega: f64) -> (f64, f64) {
        let (a, b) = (self.peak * self.peak - omega * omega, 2.0 * self.ratio * self.peak * omega);
        let size = a * a + b * b;
        if size <= 0.0 {
            return (0.0, 0.0);
        }
        (self.gain * omega * b / size, self.gain * omega * a / size)
    }
}

/// A filter's two states: the companion form `ż₁ = z₂`, `ż₂ = −ω_p² z₁ − 2ζ ω_p z₂ + ν`, `μ = K₀ z₂`.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Memory {
    first: f64,
    second: f64,
}

impl Memory {
    /// Advances by `step` s with the motion's speed `input` held over it, and gives the memory's force (or moment)
    /// at its end; the force on the hull is its opposite.
    pub fn push(&mut self, kernel: Kernel, input: f64, step: f64) -> f64 {
        let (w, z, h) = (kernel.peak, kernel.ratio, step);
        let (r1, r2) = (
            self.first + 0.5 * h * self.second,
            -0.5 * h * w * w * self.first + (1.0 - h * z * w) * self.second + h * input,
        );
        let diagonal = 1.0 + h * z * w;
        let det = diagonal + 0.25 * h * h * w * w;
        if det <= 0.0 {
            return 0.0;
        }
        self.first = (r1 * diagonal + 0.5 * h * r2) / det;
        self.second = (r2 - 0.5 * h * w * w * r1) / det;
        kernel.gain * self.second
    }

    /// Forgets the past motion (a teleport, §9.2).
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}
