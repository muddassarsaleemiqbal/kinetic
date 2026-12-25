//! What a joint is given besides its description, taken along where the joint is broken only to be made again: on a part
//! cut off its body (`reshape.rs`), or as its machine's parts come back (`swap.rs`).

use kn_articulation::Mount;

use super::World;
use super::bearing::Rubbing;
use super::swing::BallLimits;
use super::yielding::Yielding;

/// What a joint was given. Its lock is not among it: the joint is let go for the change.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Given {
    /// How its member is bent ([`World::set_joint_ductility`]).
    bent: Option<Yielding>,
    /// The bearing it rubs in ([`World::set_joint_bearing`]).
    rubs: Option<Rubbing>,
    /// How far a ball swings and twists ([`World::set_ball_limits`]).
    limits: Option<BallLimits>,
    /// How near it its bodies touch no more ([`World::set_joint_folding`]).
    folds: Option<f64>,
    /// The mounts it hangs on ([`World::add_mounting`]).
    mounts: Vec<Mount>,
}

impl World {
    /// What joint `ji`, by index, was given.
    pub(super) fn given_to(&self, ji: usize) -> Given {
        Given {
            bent: self.yielding.get(&ji).copied(),
            rubs: self.bearings.get(&ji).copied(),
            limits: self.ball_stops.get(&ji).map(super::swing::Stops::limits),
            folds: self.folding.get(&ji).copied(),
            mounts: self.mounts_of(ji),
        }
    }

    /// Gives joint `ji`, made again, what it had.
    pub(super) fn give_again(&mut self, ji: usize, given: Given) {
        let Given { bent, rubs, limits, folds, mounts } = given;
        if let Some(bent) = bent {
            self.yielding.insert(ji, bent);
        }
        if let Some(rubs) = rubs {
            self.bearings.insert(ji, rubs);
        }
        if let Some(limits) = limits {
            self.stop_ball(ji, limits);
        }
        if let Some(folds) = folds {
            self.folding.insert(ji, folds);
        }
        if !mounts.is_empty() {
            self.put_mounts(ji, &mounts);
        }
    }
}
