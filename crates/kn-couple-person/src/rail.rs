//! Holding on to a rail while the ground under the feet speeds up and brakes (`person-body-balance.md` §2.2, P2's truck
//! beds; `docs/decisions.md` §636).
//!
//! Standing on a support that accelerates at `a`, a body balances only with its centre of mass `a / ω²` ahead of its
//! centre of pressure (§342): 0.3 m at 3 m/s², twice what the soles reach. Hands on a rail at height `h` that push it
//! along with `F` take `F h / W` of that, so the feet are left what they hold easily and the hands carry the rest, as a
//! standing passenger's do.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance, omega};
use kn_physics::World;

use crate::hands::Grasp;
use crate::rig::Person;

/// How far the feet alone carry the lean, m (estimate, §636): within the heels' reach behind the quiet-stance point.
const FEET: f64 = 0.04;
/// The most both hands together push or pull along, N (estimate, §636): a braced two-hand pull's sustained band
/// (`person-motion-interaction.md` §2.2).
const HANDS: f64 = 300.0;

impl Person {
    /// Shares the lean that the support's acceleration along `heading` asks between the feet and the hands that hold on
    /// by `grasps` (left, right), over the ground at `ground` (world height): what the hands take is off the standing
    /// law's equilibrium from the next step on. The hands' loads for the drives' static torques, left then right
    /// ([`crate::Posture::hands`]); with no hand holding, none, and the feet have it all again.
    pub fn hold_on(
        &mut self,
        world: &World,
        heading: DVec3,
        grasps: &[Option<Grasp>; 2],
        ground: f64,
    ) -> [Option<(DVec3, DVec3)>; 2] {
        let held = grasps.map(|g| g.and_then(|g| g.load(world, 0.0)).map(|(at, _)| at));
        let (sum, count) = held.iter().flatten().fold((0.0, 0.0), |(s, n), at| (s + at.y - ground, n + 1.0));
        let (c, _) = self.centre_of_mass(world);
        let weight = (Stance::of(&self.layout).mass.value() + self.carried_mass()) * G;
        if count == 0.0 || sum <= 0.0 || weight <= 0.0 {
            self.brace = 0.0;
            return [None; 2];
        }
        let height = sum / count;
        let w = omega(G, c.y - ground);
        let asked = self.support.feed.dot(heading) / (w * w);
        let push = det::clamp((asked - det::clamp(asked, -FEET, FEET)) * weight / height, -HANDS, HANDS);
        self.brace = -push * height / weight;
        held.map(|at| at.map(|at| (at, heading * (push / count))))
    }
}
