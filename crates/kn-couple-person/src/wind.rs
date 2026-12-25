//! Wind on a person (`person-body-balance.md` §7.2, "High-wind gusts"): each segment's drag in the air that passes it, and the lean into it.
//!
//! A segment is the cylinder that water meets it as ([`Piece`]), and air drags it by the same law at its own density: what blows square to it on its
//! side, what blows along it on its end. Clothes hang off a body and catch more than its own outline ([`COAT`]).
//!
//! **The lean.** A steady push `F` on a body of mass `m` asks for the lean that the ground's own acceleration `−F / m` would, `atan(F / m g)` into the
//! wind, so the balance law gets it as that ([`crate::Person::support_feed`]). A person feels it through their ankles, and not before it blows: it goes through the same gate
//! as a deck's acceleration does, and then the slower [`LAGS`]. What a gust has over it for that long the ankles, the hips and a step have to take.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_balance::water::{BODY_DENSITY, Piece};
use kn_physics::World;
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, Seconds};

use crate::rig::Person;

/// What loose clothes catch over the bare cylinders: with it the reference person's drag area is 0.72 m² facing the wind, the design's 1.1 × 0.65 (A. D. Penwarden, P. F. Grigg & R. Rayment,
/// "Measurements of wind drag on people standing in a wind tunnel", *Building and Environment* 13, 1978, found 0.4 to 0.9).
pub const COAT: f64 = 1.14;
/// How long a person takes to lean into a wind that has changed, s (an estimate: a sway or two).
const LAGS: f64 = 0.3;

/// How much slower a person walks into a wind, over the lean it asks, and the least share of the pace that is left (estimates, §1291: tried between 2 and 4.5; at their own pace all fell against 15 m/s, with 2.5 none does against 17.5).
const SLOWS: f64 = 2.5;
const LEAST: f64 = 0.3;

/// What a wind has asked of the lean so far.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Braced {
    gate: kn_person_balance::platform::Gate,
    /// The acceleration that the lean answers, world, m/s².
    leans: DVec3,
}

impl Person {
    /// Puts the air's drag on every segment for the next step of `world`, in air of `density` blowing at each point as `wind` says, world, m/s; how hard it pushes in all, N. To be called before the
    /// step's posture is asked for, so that the person leans into it.
    pub fn in_wind(
        &mut self,
        world: &mut World,
        wind: impl Fn(DVec3) -> DVec3,
        density: KilogramsPerCubicMeter,
    ) -> DVec3 {
        let mut all = DVec3::ZERO;
        let water = self.afloat(world);
        for (s, &body) in self.layout.segments.iter().zip(&self.bodies) {
            let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { continue };
            let piece = Piece::of(s, pose.position, pose.rotation, BODY_DENSITY);
            // The air meets what is not under water, and has no surface near: this one is far over it.
            let dry = water.map_or(1.0, |level| 1.0 - piece.submerged(level));
            let push = piece.drag(f64::from(u32::MAX), wind(pose.position) - v, density.value()) * (COAT * dry);
            world.apply_force(body, push, pose.position);
            all += push;
        }
        let dt = world.settings().step;
        let mass = self.layout.build.mass().value() + self.carried_mass();
        let asks = DVec3::new(-all.x, 0.0, -all.z) / det::max(mass, 1.0);
        let braced = &mut self.support.braced;
        let felt = braced.gate.push(world.steps(), asks, Seconds::new(dt.value()));
        braced.leans += (felt - braced.leans) * (1.0 - det::exp(-dt.value() / LAGS));
        self.support.drag += braced.leans;
        all
    }

    /// The speed walked along `heading` into the wind there is, of `speed` asked for: a body that leans carries its hips ahead of its feet, and the leg behind reaches less far.
    pub(crate) fn upwind(&self, heading: DVec3, speed: MetersPerSecond) -> MetersPerSecond {
        let lean = det::max(self.support.braced.leans.dot(heading), 0.0) / G;
        MetersPerSecond::new(speed.value() * det::max(1.0 - SLOWS * lean, LEAST))
    }
}
