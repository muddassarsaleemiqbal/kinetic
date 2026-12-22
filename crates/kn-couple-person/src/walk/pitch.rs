//! The ground's pitch along the walk (`docs/decisions.md` §428).
//!
//! The linear inverted pendulum over ground of pitch `k` with the centre of mass held at one height over it walks as
//! on level ground (Kajita et al., "The 3D linear inverted pendulum mode", *IROS* 2001: over the constraint plane
//! `z = k x + z_c` the horizontal motion is `ẍ = (g / z_c)(x − p)`). The walk's body does not hold one height over the
//! slope: its straight stance leg vaults it over each foot as on level ground, so the slope takes `g k` of its speed
//! along the heading each second, the pull of gravity along the incline. The capture point's law asks for its centre of
//! pressure that much further back (uphill) or forward (downhill): `ẍ = ω² (x − p) − g k = ω² (x − (p + g k / ω²))`.
//!
//! Up steep ground the stance knee does the climb's work instead (`docs/decisions.md` §441, [`super::lift`]): it holds
//! the hip over the line to the next footfall, the case where the pendulum walks the slope as the level, so the pull is
//! taken only by the share of gentleness ([`super::lift::steepness`]). Taken whole, up a stair's 0.64 pitch it asked the
//! centre of pressure 0.6 m back and threw the body at the riser. Walking down likewise, the stance knee takes the fall's
//! work ([`super::down`]) and the pull is taken only on gentle ground, and down a stair's treads nearly whole
//! ([`super::treads`]).

use kn_math::{DVec3, det};

use super::down::Way;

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

/// How far back the centre of pressure is moved, m, walking from ankle `from` to ankle `to` along `heading` for a
/// pendulum of `omega`: `g k / ω²` over the pitch `k`, by its share of gentleness.
pub(crate) fn pull(from: DVec3, to: DVec3, heading: DVec3, omega: f64, way: &Way) -> f64 {
    let k = pitch(from, to, heading);
    slope_shift(k, omega) * (1.0 - if k > 0.0 { super::lift::steepness(k) } else { way.eased * super::down::share(k) })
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
        // Downhill, whole on gentle ground, none where the knee takes it.
        let down =
            |fall: f64| pull(DVec3::ZERO, DVec3::new(1.0, -fall, 0.0), DVec3::X, 3.16, &super::super::down::SLOPE);
        assert!((down(0.02) + slope_shift(0.02, 3.16)).abs() < 1e-12);
        assert_eq!(down(0.1), 0.0);
        // Uphill, by the share of gentleness: whole at 0.1, half at 0.16, none up a stair.
        let up = |rise: f64| pull(DVec3::ZERO, DVec3::new(1.0, rise, 0.0), DVec3::X, 3.16, &super::super::down::SLOPE);
        assert!((up(0.1) - slope_shift(0.1, 3.16)).abs() < 1e-12);
        assert!((up(0.16) - 0.5 * slope_shift(0.16, 3.16)).abs() < 1e-12);
        assert_eq!(pull(DVec3::ZERO, DVec3::new(0.28, 0.18, 0.0), DVec3::X, 3.16, &super::super::down::SLOPE), 0.0);
    }
}
