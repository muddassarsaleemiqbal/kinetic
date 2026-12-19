//! The ground's pitch along the walk (`docs/decisions.md` §428).
//!
//! The linear inverted pendulum over ground of pitch `k` with the centre of mass held at one height over it walks as
//! on level ground (Kajita et al., "The 3D linear inverted pendulum mode", *IROS* 2001: over the constraint plane
//! `z = k x + z_c` the horizontal motion is `ẍ = (g / z_c)(x − p)`). The walk's body does not hold one height over the
//! slope: its straight stance leg vaults it over each foot as on level ground, so the slope takes `g k` of its speed
//! along the heading each second, the pull of gravity along the incline. The capture point's law asks for its centre of
//! pressure that much further back (uphill) or forward (downhill): `ẍ = ω² (x − p) − g k = ω² (x − (p + g k / ω²))`.

use kn_math::{DVec3, det};

/// The steepest pitch the law takes: a 33° stair (180 mm on 280 mm) and a little over.
const STEEPEST: f64 = 0.8;
/// The least run along the heading over which a pitch is read, m: ankles nearer than this are taken as level.
const LEAST_RUN: f64 = 0.05;

/// The pitch, rise over run along `heading`, of the line from ankle `from` to ankle `to`; level when they stand less
/// than [`LEAST_RUN`] apart along it.
pub(crate) fn pitch(from: DVec3, to: DVec3, heading: DVec3) -> f64 {
    let run = (to - from).dot(heading);
    if run.abs() < LEAST_RUN { 0.0 } else { det::clamp((to.y - from.y) / run, -STEEPEST, STEEPEST) }
}

/// How far back the centre of pressure is moved over ground of pitch `pitch` for a pendulum of `omega`, m: `g k / ω²`.
pub(crate) fn slope_shift(pitch: f64, omega: f64) -> f64 {
    if omega > 0.0 { kn_person_balance::lipm::G * pitch / (omega * omega) } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 % grade's pitch read off two ankles 0.6 m apart, and the shift it asks of a pendulum at `ω = 3.16`.
    #[test]
    fn pitch_and_shift() {
        let k = pitch(DVec3::new(1.0, 0.1, 0.0), DVec3::new(1.6, 0.16, 0.0), DVec3::X);
        assert!((k - 0.1).abs() < 1e-12, "{k}");
        let shift = slope_shift(k, 3.16);
        assert!((shift - 9.80665 * 0.1 / (3.16 * 3.16)).abs() < 1e-12, "{shift}");
        assert_eq!(pitch(DVec3::ZERO, DVec3::new(0.02, 0.3, 0.0), DVec3::X), 0.0);
    }
}
