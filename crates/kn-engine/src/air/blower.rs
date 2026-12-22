//! A supercharger (`machines-engines.md` §2.3, item 5): a compressor the crank drives by a belt, so its boost is there the
//! moment the throttle opens, and the crank pays for it.
//!
//! **Rotors** (Roots, twin-screw) carry a fixed volume a turn, `ṁ = η_v ρ₁ V n` less what slips back past their gaps, an
//! orifice under the pressure they raise. A turn's work is its indicator diagram's: the air is squeezed inside by the
//! rotors' built-in volume ratio `r`, then the plenum's own pressure meets it at the port and is pushed back out:
//!
//! ```text
//! W / V = p₁ (r^(γ−1) − 1) / (γ − 1) + p₂ / r − p₁,      T₂ = T₁ + W n / (ṁ c_p)
//! ```
//!
//! A Roots blower squeezes nothing (`r` 1, `W = V (p₂ − p₁)`), which is why it heats its air so (Stone, *Introduction to
//! Internal Combustion Engines*, 4th ed. 2012, ch. 9). **A wheel** is a turbocharger's compressor on a step-up drive, by the
//! same map: its boost goes with the square of the engine's speed.
//!
//! A flap round the rotors opens on the manifold's vacuum, so that a cruising engine turns it for little.

use core::f64::consts::TAU;

use kn_math::det;

use super::Compressor;
use crate::gas::{self, CP_AIR, GAMMA_AIR, R};

/// The vacuum in the manifold that has its flap wide open, Pa (this crate's estimate of an actuator's spring).
const FLAP: f64 = 2e4;

/// What moves the air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Moves {
    /// Two rotors.
    Rotors {
        /// The volume they carry a turn, m³.
        turn: f64,
        /// How full they fill.
        fills: f64,
        /// The gaps they leak back through, as an orifice, m².
        gaps: f64,
        /// Their built-in volume ratio: 1 for Roots, about 1.35 for a twin-screw.
        squeeze: f64,
    },
    /// A centrifugal wheel.
    Wheel(Compressor),
}

/// A supercharger on the crank's belt.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blower {
    /// Its rotors or wheel.
    pub moves: Moves,
    /// Its turns for one of the crank's.
    pub ratio: f64,
    /// The share of the crank's work that its belt and gears pass on.
    pub mechanical: f64,
    /// Its flap's orifice, open, m².
    pub bypass: f64,
}

/// What its rotors do at one point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Air through them, kg/s.
    pub flow: f64,
    /// The work on it, W.
    pub power: f64,
    /// Its temperature out of them, K.
    pub outlet: f64,
}

impl Blower {
    /// A Roots blower of `turn` m³ a turn at `ratio` turns of the crank's: 95 % full, its gaps 60 mm² for each litre a
    /// turn, 93 % of its drive passed on (estimates of a three-lobe automotive one's).
    #[must_use]
    pub const fn roots(turn: f64, ratio: f64) -> Self {
        let gaps = 0.06 * turn;
        let moves = Moves::Rotors { turn, fills: 0.95, gaps, squeeze: 1.0 };
        Self { moves, ratio, mechanical: 0.93, bypass: turn }
    }

    /// A twin-screw one the same size: closer rotors, which squeeze the air by 1.35 before they let it out.
    #[must_use]
    pub const fn screw(turn: f64, ratio: f64) -> Self {
        let moves = Moves::Rotors { turn, fills: 0.97, gaps: 0.03 * turn, squeeze: 1.35 };
        Self { moves, ratio, mechanical: 0.93, bypass: turn }
    }

    /// How far its flap is open with the manifold at `p_m` and its inlet at `p1`, 0 to 1.
    #[must_use]
    pub fn flap(p1: f64, p_m: f64) -> f64 {
        det::clamp((p1 - p_m) / FLAP, 0.0, 1.0)
    }

    /// Its rotors at `omega`, rad/s, from `(p1, t1)` up to `p2`; `None` for a wheel.
    #[must_use]
    pub fn rotors(&self, omega: f64, (p1, t1): (f64, f64), p2: f64) -> Option<Point> {
        let Moves::Rotors { turn, fills, gaps, squeeze } = self.moves else { return None };
        let turns = det::max(omega, 0.0) / TAU;
        let slips = gas::orifice(gaps, p2, t1, p1, t1, GAMMA_AIR);
        let flow = fills * p1 / (R * t1) * turn * turns - slips;
        let inside = p1 * (det::pow(squeeze, GAMMA_AIR - 1.0) - 1.0) / (GAMMA_AIR - 1.0);
        let power = turn * turns * (inside + p2 / squeeze - p1);
        // Held to a tenth of its fill where it only churns its own leak.
        let warmed = det::max(flow, 0.1 * fills * p1 / (R * t1) * turn * turns) * CP_AIR;
        Some(Point { flow, power, outlet: t1 + if warmed > 0.0 { det::max(power, 0.0) / warmed } else { 0.0 } })
    }

    /// The torque it takes from the crank turning at `omega`, rad/s, for `power` W of work on the air, N·m.
    #[must_use]
    pub fn takes(&self, power: f64, omega: f64) -> f64 {
        if omega > 1.0 { power / (omega * self.mechanical) } else { 0.0 }
    }
}
