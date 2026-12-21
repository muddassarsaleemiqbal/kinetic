//! The most a rolling tyre holds, and the static friction that gives it.
//!
//! A tyre test reports the highest friction a tyre reaches as it is braked or steered at a set speed. That is less
//! than its rubber's static friction `μ_0`: by the slip where the brush would reach `μ_0` the tread already slides at
//! a few metres a second, where Savkoor's law has fallen. The tyre's rows ([`crate::relax`]) carry the brush's force up
//! to the sliding friction, so at normalised slip `ψ` and speed `v`
//!
//! ```text
//! μ(ψ) = μ_0 min(1 − (1 − ψ)³, r(v_s)),    σ = 3 μ_0 ψ F_z / C,    v_s = v σ / (1 + σ)   braked
//!                                                                   v_s = v σ / √(1 + σ²)  steered
//! ```
//!
//! `r` Savkoor's ratio. The first term rises with `ψ` and the second falls, so the peak is where they meet, and
//! bisection finds it.

use kn_units::{MetersPerSecond, Newtons};

use super::{Brush, Savkoor};

/// The way a tyre is slipped to find its peak.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    /// Braked, along the wheel's plane.
    Along,
    /// Steered, across it.
    Across,
}

impl Axis {
    /// The tread's slip speed at theoretical slip `sigma`, the hub moving at `speed`.
    fn slip_speed(self, sigma: f64, speed: MetersPerSecond) -> MetersPerSecond {
        match self {
            Self::Along => speed * (sigma / (1.0 + sigma)),
            Self::Across => speed * (sigma / libm::sqrt(1.0 + sigma * sigma)),
        }
    }
}

/// The halvings of `ψ`'s range: to 1e-12 of it.
const HALVINGS: u32 = 40;

/// The brush's share of its static friction at normalised slip `psi`, `1 − (1 − ψ)³`.
fn share(psi: f64) -> f64 {
    let left = 1.0 - psi;
    1.0 - left * left * left
}

/// The share of the static friction held where the brush's rise meets the sliding law's fall, `sigma(ψ)` the slip at
/// each `ψ`.
fn meeting(sliding: &Savkoor, axis: Axis, speed: MetersPerSecond, sigma: impl Fn(f64) -> f64) -> f64 {
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..HALVINGS {
        let psi = 0.5 * (low + high);
        if sliding.ratio(axis.slip_speed(sigma(psi), speed)) > share(psi) {
            low = psi;
        } else {
            high = psi;
        }
    }
    share(high)
}

impl Brush {
    /// The highest friction this brush reaches along `axis` under `load`, rolling at `speed` over ground whose sliding
    /// law is `sliding`: the static friction's share left where the tread's rise meets the slide's fall. 0 where the
    /// load, the stiffness or the friction is not positive.
    #[must_use]
    pub fn peak(&self, load: Newtons, sliding: &Savkoor, speed: MetersPerSecond, axis: Axis) -> f64 {
        let ([along, across], fz) = (self.friction, load.value());
        let (mu, stiffness) = match axis {
            Axis::Along => (along, self.slip_stiffness.value()),
            Axis::Across => (across, self.cornering_stiffness.value()),
        };
        if !(mu > 0.0 && stiffness > 0.0 && fz > 0.0) {
            return 0.0;
        }
        mu * meeting(sliding, axis, speed.abs(), |psi| 3.0 * mu * psi * fz / stiffness)
    }
}

/// The static friction of a tyre whose measured peak along `axis` at `speed` is `peak`, its stiffness on that axis
/// `stiffness` times its load per unit slip: [`Brush::peak`] turned round. `peak` itself where the stiffness is not
/// positive.
#[must_use]
pub fn static_friction(peak: f64, stiffness: f64, sliding: &Savkoor, speed: MetersPerSecond, axis: Axis) -> f64 {
    if !(peak > 0.0 && stiffness > 0.0) {
        return peak;
    }
    // At the meeting the static friction is `peak / share(ψ)`; `ψ / share(ψ)` runs from 1/3 up to 1.
    peak / meeting(sliding, axis, speed.abs(), |psi| 3.0 * peak * psi / (share(psi) * stiffness))
}
