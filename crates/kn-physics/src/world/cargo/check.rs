//! The welds' check: each merged body's weld load against what its contact could hold, every step.

use kn_articulation::JointPlace;

use super::settings::CargoState;
use crate::World;

/// A patch's twist it can hold, as a share of `μ N` times its half-width: a square patch's mean lever about its
/// centre is about 0.77 of its half-width, a disc's two thirds (Johnson, *Contact Mechanics*, 1985, section 5.6);
/// the smaller is taken.
const TWIST: f64 = 2.0 / 3.0;

impl World {
    /// Cuts every weld whose load has left its margin: a pull (or no push) along its contact's normal, more shear than
    /// `margin μ` times the push, more tipping moment than `margin` times the push times the patch's half-width, or
    /// more twist than the patch's friction can hold. A weld broken some other way, or made this step (its load is
    /// not read yet), is passed over; one on a sleeping tree keeps the load it fell asleep with, which held.
    pub(super) fn cut_overloaded(&mut self, state: &mut CargoState) {
        let margin = state.settings.margin;
        let mut cut = Vec::new();
        state.welds.retain(|w| {
            let Some(e) = self.joints.get(w.joint) else { return false };
            if e.place == JointPlace::Broken {
                return false;
            }
            if self.steps <= w.made {
                return true;
            }
            let (f, m) = (e.load.force, e.load.moment);
            let push = f.x;
            let shear = kn_math::det::hypot(f.y, f.z);
            let tip = kn_math::det::hypot(m.y, m.z);
            let twist = m.x.abs();
            let holds = push > 0.0
                && shear <= margin * w.mu * push
                && tip <= margin * push * w.reach
                && twist <= margin * w.mu * push * w.reach * TWIST;
            if !holds {
                cut.push(w.joint);
            }
            holds
        });
        state.splits += u64::try_from(cut.len()).unwrap_or(u64::MAX);
        for j in cut {
            self.break_joint(j);
        }
    }
}
