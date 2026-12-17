//! What holds a chain on a flanged wheel.
//!
//! The chain wrapped round an idler or sprocket presses its links onto the wheel's tread with the resultant of the two
//! runs' tensions, `2 T sin(θ/2)` over a wrap `θ` (`2T` for the half turn of an idler; Meriam & Kraige, *Engineering
//! Mechanics: Statics*, 7th ed., 2012, §2/6). A link's guide rail bearing on a flange at angle `δ` to the horizontal
//! slides up it, the link lifting off the tread, once the sideways load passes Nadal's limit (Nadal, "Locomotives à
//! vapeur", *Collection Encyclopédie Scientifique*, 1908; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 7, for
//! the wheel on a rail):
//!
//! ```text
//! Y / Q ≤ (tan δ − μ) / (1 + μ tan δ)
//! ```
//!
//! with `Q` the load pressing the link down and `μ` the friction between the link and the flange. A slack chain
//! presses lightly and comes off at a small sideways load; a deep steel flange (55–65°) holds more than a rubber
//! track's shallow guide lugs (35–45°), so a rubber track de-tracks at a smaller load by the same law. The angle and
//! the friction are the part's; this crate holds no table of them.

use kn_units::{Newtons, Radians};

/// The load the runs at tension `tension` press onto a wheel they wrap by `wrap`: `2 T sin(θ/2)`.
#[must_use]
pub fn wrap_load(tension: Newtons, wrap: Radians) -> Newtons {
    Newtons::new(2.0 * tension.value().max(0.0) * libm::sin(wrap.value().clamp(0.0, core::f64::consts::PI) / 2.0))
}

/// The most sideways load a flange at angle `flange` with friction `friction` holds against a link pressed down by
/// `pressed`: Nadal's `Q (tan δ − μ) / (1 + μ tan δ)`; zero for a flange too shallow to hold at that friction.
#[must_use]
pub fn held_on(pressed: Newtons, flange: Radians, friction: f64) -> Newtons {
    let t = libm::tan(flange.value());
    let mu = friction.max(0.0);
    let ratio = (t - mu) / (1.0 + mu * t);
    if ratio.is_nan() || ratio <= 0.0 {
        return Newtons::new(0.0);
    }
    Newtons::new(pressed.value().max(0.0) * ratio)
}
