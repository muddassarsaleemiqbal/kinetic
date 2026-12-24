//! A body's damping in the air, kept while the air past it stays as it was (decisions §1424).
//!
//! How the air's force goes with the body's motion costs six times the force itself to work out, and only says how the
//! force goes within the coming step, `F₀ − P (x₁ − x₀)`. A `P` that is off by a share `e` changes what the step does by
//! `e` of `h P / m`: nothing for a lorry, whose `h P / m` is a thousandth, and all of `e` for a sheet of card. So `P` is
//! worked out again when the air at the skin or at any strip has changed since by a share of its speed that would tell by
//! more than [`TELLS`], or after [`KEPT`] steps, for what no air tells: a flap that moves, ice, the road under the floor. The
//! force itself is worked out at every step.

use kn_math::{DVec3, det};
use kn_physics::MassProperties;
use kn_units::Seconds;

use super::Moving;
use crate::Split;

/// The share of a step's push that a change of the air may leave out.
const TELLS: f64 = 1e-3;
/// How far the air may have changed, a share of its speed past the body (or of 1 m/s where that is more): on the lightest body and
/// on the heaviest.
const CHANGED: [f64; 2] = [0.01, 0.2];
/// How many steps it serves at the most, the one it was worked out in among them.
const KEPT: u8 = 8;

/// A damping and the air it was worked out in, body axes.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Stiff {
    /// Its rows.
    damping: [[f64; 6]; 6],
    /// The steps it has served.
    served: u8,
    /// The air past the body's centre, its spin, m/s at the shape's length, and what else moves the air at the skin and at each strip.
    air: Vec<DVec3>,
    /// How far the air may change, a share of its speed.
    most: f64,
}

/// The air past the body, `air` at its centre as it turns at `spin`, a body of `length` m: what [`Stiff`] goes by.
pub(super) fn air_past(
    moving: &Moving<'_>,
    strips: &[Vec<DVec3>],
    (air, spin): (DVec3, DVec3),
    length: f64,
) -> Vec<DVec3> {
    let strips = strips.iter().flatten().copied();
    [air, spin * length].into_iter().chain(moving.skin.iter().map(|&(_, v)| v)).chain(strips).collect()
}

impl Stiff {
    /// `damping`, worked out in `air` ([`air_past`]) and serving its first step, of `step`, on a body of mass `own`.
    pub(super) fn new(damping: &Split, air: Vec<DVec3>, own: &MassProperties, step: Seconds) -> Self {
        let (m, [ix, iy, iz]) = (own.mass.value(), own.inertia.map(|i| i.value()));
        let least = det::min(det::min(ix, iy), iz);
        let each = |k: usize| damping.at(k, k) / det::max(if k < 3 { m } else { least }, 1e-12);
        let stiff = step.value() * (0..6).map(each).fold(0.0, det::max);
        let most = det::clamp(TELLS / det::max(stiff, 1e-12), CHANGED[0], CHANGED[1]);
        Self { damping: damping.rows(), served: 1, air, most }
    }

    /// It for a step in `air`, if it still serves.
    pub(super) fn serve(&mut self, air: &[DVec3]) -> Option<Split> {
        let speed = air.first().map_or(0.0, |v| v.length());
        let most = self.most * det::max(speed, 1.0);
        let near = |(a, b): (&DVec3, &DVec3)| (*a - *b).length_squared() <= most * most;
        if self.served >= KEPT || self.air.len() != air.len() || !self.air.iter().zip(air).all(near) {
            return None;
        }
        self.served += 1;
        Some(Split::from_rows(self.damping))
    }
}
