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
//! taken only by the share of gentleness ([`super::lift::Climb::steepness`]). Taken whole, up a stair's 0.64 pitch it asked the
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

/// How the body falls as it walks a slope.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Falls {
    /// The pendulum's rate, 1/s.
    pub(crate) omega: f64,
    /// The gravity it feels ([`crate::Person::gravity`]), m/s².
    pub(crate) gravity: f64,
    /// The speed walked at, m/s.
    pub(crate) speed: f64,
}

/// How far back the centre of pressure is moved, m, walking from ankle `from` to ankle `to` along `heading` for a body that
/// `falls` so: `g k / ω²` over the pitch `k`, by its share of gentleness ([`super::lift::Climb`]).
pub(crate) fn pull((from, to): (DVec3, DVec3), heading: DVec3, falls: &Falls, way: &Way) -> f64 {
    let k = pitch(from, to, heading);
    let shift = slope_shift(k, falls);
    if k > 0.0 {
        let climb = way.climbs;
        det::min(climb.pulls * shift, climb.farthest) * (1.0 - climb.steepness(k, falls.speed))
    } else {
        shift * (1.0 - way.eased * super::down::share(k))
    }
}

/// How far back the centre of pressure is moved over ground of pitch `pitch` for a body that `falls` so, m: `g k / ω²`.
pub(crate) fn slope_shift(pitch: f64, falls: &Falls) -> f64 {
    if falls.omega > 0.0 { falls.gravity * pitch / (falls.omega * falls.omega) } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 % grade's pitch read off two ankles 0.6 m apart, and the shift it asks of a pendulum at `ω = 3.16`.
    #[test]
    fn pitch_and_shift() {
        let k = pitch(DVec3::new(1.0, 0.1, 0.0), DVec3::new(1.6, 0.16, 0.0), DVec3::X);
        assert!((k - 0.1).abs() < 1e-12, "{k}");
        let falls = Falls { omega: 3.16, gravity: kn_person_balance::lipm::G, speed: 1.2 };
        let shift = slope_shift(k, &falls);
        assert!((shift - 9.80665 * 0.1 / (3.16 * 3.16)).abs() < 1e-12, "{shift}");
        assert_eq!(pitch(DVec3::ZERO, DVec3::new(0.02, 0.3, 0.0), DVec3::X), 0.0);
        let over = |to: DVec3| pull((DVec3::ZERO, to), DVec3::X, &falls, &super::super::down::SLOPE);
        // Downhill, whole on gentle ground, none where the knee takes it.
        let down = |fall: f64| over(DVec3::new(1.0, -fall, 0.0));
        assert!((down(0.02) + slope_shift(0.02, &falls)).abs() < 1e-12);
        assert_eq!(down(0.1), 0.0);
        // Uphill a little more than whole on gentle ground, never past the heel's reach, and none up a stair.
        let up = |rise: f64| over(DVec3::new(1.0, rise, 0.0));
        assert!((up(0.04) - 1.217 * slope_shift(0.04, &falls)).abs() < 1e-12);
        assert!((up(0.1695) - 0.5 * 0.084).abs() < 1e-12);
        assert_eq!(over(DVec3::new(0.28, 0.18, 0.0)), 0.0);
    }
}
