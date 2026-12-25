//! How firmly a leg's drives hold for what the leg does (`docs/decisions.md` §1500).
//!
//! The drives of [`crate::rig::gains`] are one set for a standing leg and one for a swinging one. What a walk and a catching step ask
//! beyond them is here: a hip that swings its leg a little stiffer and less damped, so that the foot is where its path has it
//! when it comes down; and the ankle of the leg that a walk goes over, which gives before the whole of its strength, so that the
//! body rolls over the foot. Whoever runs, climbs or comes up with their hands holds on by the sets as they are.

use kn_math::det;
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::hold::Posture;
use crate::rig::{Gain, Person};
use crate::step::Gait;

/// The share of its stiffness and of its damping ratio that the hip of a walk's swinging leg has (searched, §1500: with both whole 25 of 132
/// starts went wrong, 16 with these).
const WALKS: (f64, f64) = (1.1, 0.7);
/// The same for the leg of a step that catches the body, on dry ground: in water and on ice fewer fall with the drives as they are
/// (§1500, §1502).
const CATCHES: (f64, f64) = (1.2, 0.7);
/// The share of its strength that the ankle under a walk holds with (tried, §1505: of 400 walks of ten kinds 16 go wrong so, 31 at 0.7
/// and at 0.9).
const ROLLS: f64 = 0.8;
/// The share of its stiffness that the ankle under a lunge out of a lean has: the body goes on over that foot, and an ankle that
/// holds it where it is leaves it behind (searched, §1500: with it whole the 32.5° lean is lost).
const LUNGES: f64 = 0.3;
/// How far out of a sole's middle the load on it is counted on to go sideways, over the sole's width, and the least load, N (estimates).
const EDGE: f64 = 0.4;
const LEAST_LOAD: f64 = 80.0;

/// What the drives of the legs have of their own this step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Drives {
    /// The free hip's share of its stiffness and of its damping ratio.
    swings: (f64, f64),
    /// The standing ankle's share of its stiffness and of its strength.
    ankle: (f64, f64),
    /// Whether a sole's sideways torque is held to what the load on it carries now.
    loaded: bool,
}

impl Person {
    /// How firmly the legs hold for what they do now.
    pub(crate) fn drives(&self, world: &World) -> Drives {
        let (lunges, by_hands) = match self.gait {
            Gait::Lunging(l) => (Some(l.kind), l.uses_hands()),
            _ => (None, false),
        };
        let loaded = !self.is_running() && !self.is_climbing_over() && lunges.is_none();
        if self.is_running() || self.is_climbing_over() || by_hands {
            return Drives { swings: (1.0, 1.0), ankle: (1.0, 1.0), loaded };
        }
        let afloat = self.is_buoyed(world);
        let swings = match self.gait {
            Gait::Swinging(sw) if sw.plan.is_some() => WALKS,
            Gait::Swinging(_) | Gait::Lunging(_) if !afloat && !self.on_ice() => CATCHES,
            _ => (1.0, 1.0),
        };
        let walks = self.walk.is_some();
        let ankle = match lunges {
            Some(kind) if !kind.is_standing_step() => (LUNGES, 1.0),
            _ if walks => (1.0, ROLLS),
            _ => (1.0, 1.0),
        };
        Drives { swings, ankle, loaded: loaded && !(walks && afloat) }
    }

    /// `joint`'s drive at `share` of its stiffness and the damping ratio `ratio`, with what `drives` has for it.
    pub(crate) fn driven(
        &self,
        gain: Gain,
        (share, ratio): (f64, f64),
        drives: &Drives,
        (joint, posture): (Joint, &Posture),
    ) -> Gain {
        let free = |side: usize| posture.free.get(side).copied().unwrap_or(false);
        let ((stiffness, damping), strength) = match joint {
            Joint::HipLeft if free(0) => (drives.swings, 1.0),
            Joint::HipRight if free(1) => (drives.swings, 1.0),
            Joint::AnkleLeft if !free(0) => ((drives.ankle.0, 1.0), drives.ankle.1),
            Joint::AnkleRight if !free(1) => ((drives.ankle.0, 1.0), drives.ankle.1),
            _ => ((1.0, 1.0), 1.0),
        };
        gain.scaled(share * stiffness, ratio * damping).held_at(strength)
    }

    /// The torques the sole of `ankle`'s foot carries before it rocks, of the `sole` planned: toes up, toes down and sideways, N·m.
    /// Sideways the plan's load is not taken on trust: a foot that bears less than planned would roll over its edge.
    pub(crate) fn sole_carries(&self, world: &World, foot: Segment, sole: [f64; 3], drives: &Drives) -> [f64; 3] {
        let [up, down, side] = sole;
        if !drives.loaded {
            return sole;
        }
        let load = det::max(self.pushed_up(world, foot), LEAST_LOAD);
        [up, down, det::min(side, load * EDGE * self.layout.sole().1.value())]
    }
}
