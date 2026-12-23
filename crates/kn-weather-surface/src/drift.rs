//! Snow the wind carries along the ground (`weather-precip.md` §2.2).
//!
//! Dry snow moves once the wind 10 m up passes u₁₀ₜ = 9.43 + 0.18 T + 0.0033 T² m/s, T in °C (Li & Pomeroy 1997, *J.
//! Applied Meteorology* 36(3):205–213). The friction velocity is the log law's over the roughness the hopping snow itself
//! makes, z₀ = 0.12 u*² / (2 g) (Tabler 1980). Hopping snow (saltation) then carries at most
//! Q = 0.68 (ρ / g) (u*ₜ / u*) (u*² − u*ₜ²) (Pomeroy & Gray 1990, *Water Resources Research* 26(7):1583–1594), and takes
//! it up over a fetch: dQ/dx = (3 / f) (Q_max − Q), f = 500 m, dropping at once what a weaker wind cannot carry (Liston &
//! Sturm 1998, *J. Glaciology* 44(148):498–516). What the wind lifts higher, as suspended snow, is not counted there: it passes
//! over a lane or a ditch a few metres wide, and carries more than the hopping snow in a gale.
//!
//! **A wall, a hedge or a snow fence across the wind** traps a drift of its own ([`Fence`]). The highway authorities' own guide to them
//! (*Snow Fence Guide*, SHRP-H-320, 1991, out of R. D. Tabler's work) gives what such a drift comes to: it reaches 30 to 35 heights
//! downwind, lies 1.0 to 1.2 heights deep at its deepest, holds about a seventh as much again upwind of the fence, and grows as the
//! 2.2 power of the fence's height, so a fence twice as tall holds 4.6 times the snow. A fence 40 to 50 % open traps most, with a gap of a
//! tenth of its height under it; a solid one makes a shorter, steeper drift with a scour behind it. The shape taken here, `1.1 H (1 − x/33H)³`,
//! is an estimate fitted to that depth and reach, and its area comes to 9.1 H² a metre of fence, near the 8.5 usually quoted.
//!
//! What it does is blind ([`suspended`], [`veil`]): over the hopping layer it thins with height as
//! `η = 0.8 exp[−1.546 (z_r^−0.544 − z^−0.544)]` kg/m³ from `z_r = 0.056 28 u*` (Pomeroy 1989, *Annals of Glaciology* 13, eqs. 6 to 9), and a
//! cloud of grains of mean radius `r` hides `β = 3 Q η c / (4 ρ_i r)` of the light a metre, `Q` 2 and `c` 0.833 for their spread of sizes (Pomeroy & Male
//! 1988, *J. Glaciology* 34(116)). Their mean radius falls from 100 µm at the surface to 40 µm at 2 m, put here as a power of the height through both.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerMeter, Meters, MetersPerSecond, PerMeter, Seconds};

use crate::ice::FREEZING;

/// Von Kármán's constant, standard gravity, m/s², and the height of the wind read, m.
const KARMAN: f64 = 0.4;
const GRAVITY: f64 = 9.806_65;
const TEN: f64 = 10.0;
/// A fence's drift: how deep at its deepest and how far back it reaches, in the fence's own heights, and the power of the height its store
/// grows by (SHRP-H-320's 30 to 35 heights, 1.0 to 1.2 deep, and its 2.2).
const DEEP: f64 = 1.1;
const REACH: f64 = 33.0;
const POWER: f64 = 2.2;
/// How much a fence holds upwind of itself, as a share of what it holds behind.
const AHEAD: f64 = 0.15;
/// How open a fence is at its best, and what a solid one loses of that store: it makes a shorter, steeper drift with a scour behind it (an
/// estimate; the guide gives the best openness, not the loss).
const OPENEST: [f64; 2] = [0.4, 0.5];
const SOLID: f64 = 0.65;

/// Liston and Sturm's fetch, m, and their scaling of it.
const FETCH: f64 = 500.0;
const SCALING: f64 = 3.0;
/// Pomeroy's reference height for a friction velocity, s, and the power his suspended snow thins by.
const HOPS: f64 = 0.056_28;
const SETTLES: f64 = 0.544;
/// Where a grain is 100 µm, m, and the power of the height that makes it 40 µm at 2 m: `ln 2.5 / ln 40`.
const GROUND: f64 = 0.05;
const THINS: f64 = 0.248;
/// Passes of the friction velocity's fixed point: each cuts its error about fivefold, so this is past a double's end.
const PASSES: u32 = 30;

/// The densest snow the wind moves (`weather-precip.md` §2.2): packed snow stays where it lies.
pub const LOOSE: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(220.0);

/// The wind 10 m up over which dry snow drifts in air at `air` (Li & Pomeroy 1997).
#[must_use]
pub fn threshold(air: Kelvin) -> MetersPerSecond {
    let t = (air.value() - FREEZING).min(0.0);
    MetersPerSecond::new(9.43 + 0.18 * t + 0.0033 * t * t)
}

/// The friction velocity of a `wind` 10 m up over snow it keeps hopping: u* = κ u₁₀ / ln(10 / z₀(u*)).
#[must_use]
pub fn friction(wind: MetersPerSecond) -> MetersPerSecond {
    let u = wind.value();
    if u.is_nan() || u <= 0.0 {
        return MetersPerSecond::new(0.0);
    }
    let mut star = 0.04 * u;
    for _ in 0..PASSES {
        let rough = 0.12 * star * star / (2.0 * GRAVITY);
        star = KARMAN * u / det::ln(TEN / rough);
    }
    MetersPerSecond::new(star)
}

/// The most snow a `wind` 10 m up carries hopping past each metre across it in `dt`, in air of `density` at `air`.
#[must_use]
pub fn carried(wind: MetersPerSecond, air: Kelvin, density: KilogramsPerCubicMeter, dt: Seconds) -> KilogramsPerMeter {
    let least = threshold(air);
    if wind.value().is_nan() || wind.value() <= least.value() {
        return KilogramsPerMeter::new(0.0);
    }
    let (star, start) = (friction(wind).value(), friction(least).value());
    let rate = 0.68 * density.value() / GRAVITY * (start / star) * (star * star - start * start);
    KilogramsPerMeter::new(rate * dt.value())
}

/// The snow hanging in the air `height` over loose dry snow in a `wind` 10 m up, in air at `air`: none under the wind that drifts it. As much as a long
/// fetch gives.
#[must_use]
pub fn suspended(wind: MetersPerSecond, air: Kelvin, height: Meters) -> KilogramsPerCubicMeter {
    if wind.value().is_nan() || wind.value() <= threshold(air).value() {
        return KilogramsPerCubicMeter::new(0.0);
    }
    let foot = HOPS * friction(wind).value();
    let up = |z: f64| det::pow(z, -SETTLES);
    let z = height.value().max(foot);
    KilogramsPerCubicMeter::new(0.8 * det::exp(-0.841_2 / SETTLES * (up(foot) - up(z))))
}

/// How much of the light a metre of air with `snow` hanging in it `height` up hides.
#[must_use]
pub fn veil(snow: KilogramsPerCubicMeter, height: Meters) -> PerMeter {
    let grain = 1.0e-4 * det::pow(height.value().max(GROUND) / GROUND, -THINS);
    PerMeter::new(3.0 * 2.0 * 0.833 * snow.value() / (4.0 * 917.0 * grain))
}

/// The share of what the wind could still carry that it takes up over `length` of loose snow.
#[must_use]
pub fn taken_up(length: Meters) -> f64 {
    1.0 - det::exp(-SCALING * length.value().max(0.0) / FETCH)
}

/// A wall, a hedge or a snow fence standing across the wind, and the drift it has trapped.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fence {
    /// How high it stands over the ground.
    pub height: Meters,
    /// How much of it is open, from 0 for a wall to 1 for nothing at all.
    pub open: f64,
    /// What it has trapped behind it, for each metre of its length.
    pub held: f64,
}

impl Fence {
    /// A fence `height` high and `open` open, with no snow at it yet.
    #[must_use]
    pub const fn new(height: Meters, open: f64) -> Self {
        Self { height, open, held: 0.0 }
    }

    /// The share of a fence at its best openness that this one holds: all of it where it is 40 to 50 % open, and less where it is solid or
    /// nearly gone.
    #[must_use]
    pub fn keeps(&self) -> f64 {
        let [least, most] = OPENEST;
        let open = det::clamp(self.open, 0.0, 1.0);
        if (least..=most).contains(&open) {
            1.0
        } else if open < least {
            SOLID + (1.0 - SOLID) * open / least
        } else {
            det::max((1.0 - open) / (1.0 - most), 0.0)
        }
    }

    /// How much snow it can hold behind it in the end, m³ for each metre of its length.
    #[must_use]
    pub fn capacity(&self) -> f64 {
        let height = det::max(self.height.value(), 0.0);
        DEEP * REACH / 4.0 * det::pow(height, POWER) * self.keeps()
    }

    /// How far back from it the drift reaches.
    #[must_use]
    pub fn reach(&self) -> Meters {
        Meters::new(REACH * det::max(self.height.value(), 0.0) * det::sqrt(self.filled()))
    }

    /// How full its drift is, from 0 to 1.
    #[must_use]
    pub fn filled(&self) -> f64 {
        let capacity = self.capacity();
        if capacity <= 0.0 { 1.0 } else { det::clamp(self.held / capacity, 0.0, 1.0) }
    }

    /// How deep the drift lies `back` behind it, as it stands: the shape is kept and the whole of it grows as it fills, which is an estimate.
    #[must_use]
    pub fn behind(&self, back: Meters) -> Meters {
        let height = det::max(self.height.value(), 0.0);
        let reach = REACH * height;
        let share = det::clamp(back.value() / det::max(reach, 1e-9), 0.0, 1.0);
        let along = (1.0 - share) * (1.0 - share) * (1.0 - share);
        Meters::new(DEEP * height * along * self.filled())
    }

    /// How deep it lies `ahead` of the fence, upwind: a drift a seventh of the one behind, over a seventh of its reach.
    #[must_use]
    pub fn ahead(&self, ahead: Meters) -> Meters {
        let reach = AHEAD * REACH * det::max(self.height.value(), 0.0);
        let share = det::clamp(ahead.value() / det::max(reach, 1e-9), 0.0, 1.0);
        let along = (1.0 - share) * (1.0 - share) * (1.0 - share);
        Meters::new(DEEP * det::max(self.height.value(), 0.0) * along * self.filled())
    }

    /// Snow comes to it, `brought` m³ for each metre of its length: what it can still hold it keeps, and it gives back what blows on over
    /// the drift, m³ a metre.
    pub fn traps(&mut self, brought: f64) -> f64 {
        let room = det::max(self.capacity() - self.held, 0.0);
        let kept = det::min(det::max(brought, 0.0), room);
        self.held += kept;
        det::max(brought, 0.0) - kept
    }
}

#[cfg(test)]
mod tests;
