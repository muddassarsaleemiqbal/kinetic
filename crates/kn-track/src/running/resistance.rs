//! The running gear's internal resistance (`tracks.md` §3.3): the force the belt's own losses take from the sprocket,
//! acting between the sprocket and the track frame, never between the machine and the ground.
//!
//! - **The analytic belt** (the LOD tier) takes Bekker's empirical law for conventional steel tracks
//!   (Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; quoted in Wong, *Theory of Ground Vehicles*, 4th ed.,
//!   2008, ch. 4): `R_in = W (222 + 3 V)` newtons with `W` the machine's mass in tonnes and `V` its speed in km/h.
//! - **At full detail** the loss is the joints' own friction, and these two closed forms give it:
//!   - **pin articulation:** a pin joint under tension `T` turning on its pin of diameter `d` resists with the journal
//!     torque `μ T d / 2` (Meriam & Kraige, *Engineering Mechanics: Statics*, 7th ed., 2012, §6/8). Seating on a wheel
//!     of `z` teeth turns each joint by `2π / z` and leaving turns it back, so a joint dissipates `2π μ T d / z` a wheel
//!     and the belt, `1 / p` joints a metre, loses `2π μ T d / (z p)` a wheel;
//!   - **roller bearings:** a roller of diameter `D` on a shaft of diameter `d` under load `N` rolls against
//!     `μ N d / D`, the same journal torque over the roller's radius.
//!
//! The design's third term, sprocket mesh churning fitted to Bekker's `3 V`, has no source of its own and is left out
//! (`docs/decisions.md` §229).

use core::f64::consts::PI;

use kn_units::{Meters, MetersPerSecond, Newtons};

/// Standard gravity, for Bekker's mass in tonnes (ISO 80000-3).
const STANDARD_GRAVITY: f64 = 9.806_65;

/// Bekker's internal resistance `W (222 + 3 V)` of a machine weighing `weight` at speed `speed` (either sign).
#[must_use]
pub fn bekker_internal(weight: Newtons, speed: MetersPerSecond) -> Newtons {
    let tonnes = weight.value().max(0.0) / (1000.0 * STANDARD_GRAVITY);
    let kmh = speed.value().abs() * 3.6;
    Newtons::new(tonnes * (222.0 + 3.0 * kmh))
}

/// The belt's loss to pin friction over one wheel of `teeth` teeth: `2π μ T d / (z p)`, at the mean tension `tension`
/// in that wheel's wrap. Zero for fewer than three teeth or no pitch.
#[must_use]
pub fn pin_articulation(tension: Newtons, pin: Meters, pitch: Meters, teeth: u32, friction: f64) -> Newtons {
    if teeth < 3 || pitch.value().is_nan() || pitch.value() <= 0.0 {
        return Newtons::new(0.0);
    }
    let per_wheel = 2.0 * PI * friction * tension.value().abs() * pin.value() / (f64::from(teeth) * pitch.value());
    Newtons::new(per_wheel)
}

/// A roller's bearing drag `μ N d / D` under load `load`. Zero for a roller with no diameter.
#[must_use]
pub fn roller_bearing(load: Newtons, shaft: Meters, roller: Meters, friction: f64) -> Newtons {
    if roller.value().is_nan() || roller.value() <= 0.0 {
        return Newtons::new(0.0);
    }
    Newtons::new(friction * load.value().abs() * shaft.value() / roller.value())
}
