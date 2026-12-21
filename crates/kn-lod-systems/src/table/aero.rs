//! A built shape's aerodynamic polar (`lod-systems.md` §2.2, LOD2): its force and moment coefficients, `F / q` in
//! m² and `M / q` in m³ (`q = ½ ρ V²`), sampled over the relative wind's yaw all round and its pitch over a few
//! angles either side of level, and read bilinearly. The samples come from the shape's own panels (the coupling layer
//! sweeps them), so a sleek body keeps its low drag at distance and a box truck its high one.

use kn_math::DVec3;
use kn_units::KilogramsPerCubicMeter;

use crate::stat::{count, index};

/// A shape's polar.
#[derive(Clone, Debug, PartialEq)]
pub struct AeroPolar {
    yaws: usize,
    /// The pitches sampled, rad, rising.
    pitches: Vec<f64>,
    /// Force and moment coefficients, `[F/q; M/q]`, by pitch then yaw.
    coefficients: Vec<[DVec3; 2]>,
}

impl AeroPolar {
    /// A polar of `yaws` even yaws all round (from the air arriving from ahead, `−x`, turning toward `+z`) at each of
    /// the rising `pitches` (rad, the air arriving from above positive), and the coefficients `[F/q, M/q]` at each,
    /// pitch by pitch. `None` if the sizes disagree.
    #[must_use]
    pub fn new(yaws: usize, pitches: &[f64], coefficients: Vec<[DVec3; 2]>) -> Option<Self> {
        let rising = pitches.windows(2).all(|w| w.first() < w.get(1));
        let fits = yaws >= 4 && !pitches.is_empty() && coefficients.len() == yaws * pitches.len();
        (rising && fits).then(|| Self { yaws, pitches: pitches.to_vec(), coefficients })
    }

    /// The direction the air comes from as `(yaw, pitch)`, for relative air velocity `air` in body axes (`+x`
    /// forward, `+y` up): yaw 0 is air from ahead.
    #[must_use]
    pub fn angles(air: DVec3) -> (f64, f64) {
        let from = -air;
        let yaw = kn_math::det::atan2(from.z, from.x);
        let pitch = kn_math::det::atan2(from.y, kn_math::det::hypot(from.x, from.z));
        (yaw.rem_euclid(core::f64::consts::TAU), pitch)
    }

    /// The air's force and moment on the shape for relative air velocity `air` (body axes) at `density`.
    #[must_use]
    pub fn loads(&self, air: DVec3, density: KilogramsPerCubicMeter) -> (DVec3, DVec3) {
        let q = 0.5 * density.value() * air.length_squared();
        if q <= 0.0 {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let (yaw, pitch) = Self::angles(air);
        let step = core::f64::consts::TAU / count(self.yaws);
        let k = libm::floor(yaw / step);
        let u = yaw / step - k;
        let i = index(k).unwrap_or(0) % self.yaws;
        let j = (i + 1) % self.yaws;
        let (p, v) = self.pitch_place(pitch);
        let at = |pi: usize, yi: usize| self.coefficients.get(pi * self.yaws + yi).copied().unwrap_or([DVec3::ZERO; 2]);
        let mix = |a: [DVec3; 2], b: [DVec3; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let next = (p + 1).min(self.pitches.len() - 1);
        let row = |pi: usize| mix(at(pi, i), at(pi, j), u);
        let [f, m] = mix(row(p), row(next), v);
        (f * q, m * q)
    }

    /// The interval of `pitch` in the pitches and the fraction across it, held at the ends.
    fn pitch_place(&self, pitch: f64) -> (usize, f64) {
        let n = self.pitches.len();
        if n < 2 {
            return (0, 0.0);
        }
        let k = self.pitches.partition_point(|&p| p <= pitch).saturating_sub(1).min(n - 2);
        let (a, b) = (self.pitches.get(k).copied().unwrap_or(0.0), self.pitches.get(k + 1).copied().unwrap_or(1.0));
        (k, kn_math::det::clamp((pitch - a) / (b - a), 0.0, 1.0))
    }
}
