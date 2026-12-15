//! The welds' check: each merged body's weld load against what its contact could hold, every step.

use kn_articulation::JointPlace;

use super::settings::CargoState;
use crate::World;

/// A patch's twist it can hold, as a share of `μ N` times its half-width: a square patch's mean lever about its
/// centre is about 0.77 of its half-width, a disc's two thirds (Johnson, *Contact Mechanics*, 1985, section 5.6);
/// the smaller is taken.
const TWIST: f64 = 2.0 / 3.0;

impl World {
    /// Cuts every weld that has let go. A pull (or no push) along its contact's normal cuts it at once. Sliding: its
    /// shear's share of `μ` times its push cuts it past `blow` at once, or past `margin` averaged over `react`, so a
    /// load that grows is let go while full detail still holds it (a box on a bed pushed ever harder starts to slide
    /// a step after full detail's). Rocking: its tipping moment past the push times the patch's half-width, and its
    /// twist past what the patch's friction holds, each as a force at the patch's edge, cut it once their impulse
    /// since the weld last held both would have set the load it carries (itself and all that rests on it, its push
    /// over `g`) moving at `slide` there. A bed's bounce lifts a stack's edge for an instant and full detail sets it
    /// down again (`examples/cargo_drift.rs`: the pickups' crates moved 1.1 mm at the median over 3 s of driving);
    /// cut at each such instant, the four-high stacks' bottom crates were merged and cut 3,400 times in 3 s. A weld
    /// broken some other way, or made this step (its load is not read yet), is passed over; one on a sleeping tree
    /// keeps the load it fell asleep with, which held.
    pub(super) fn cut_overloaded(&mut self, state: &mut CargoState) {
        let c = state.settings;
        let (dt, g) = (self.settings.step.value(), self.settings.gravity.length());
        let blend = (dt / c.react.value().max(f64::MIN_POSITIVE)).min(1.0);
        let mut cut = Vec::new();
        state.welds.retain_mut(|w| {
            let Some(e) = self.joints.get(w.joint) else { return false };
            if e.place == JointPlace::Broken {
                return false;
            }
            if self.steps <= w.made {
                return true;
            }
            let (f, m) = (e.load.force, e.load.moment);
            let push = f.x;
            let share = kn_math::det::hypot(f.y, f.z) / (w.mu * push);
            w.share += (share - w.share) * blend;
            let tip = kn_math::det::hypot(m.y, m.z) / w.reach - push;
            let twist = m.x.abs() / (w.reach * TWIST) - w.mu * push;
            let over = tip.max(twist);
            w.rock = if over > 0.0 { w.rock + over * dt } else { 0.0 };
            let carried = (push / g.max(f64::MIN_POSITIVE)).max(self.link_mass(w.body).unwrap_or(0.0));
            let holds = push > 0.0 && share <= c.blow && w.share <= c.margin && w.rock <= c.slide.value() * carried;
            if !holds {
                let why = if push <= 0.0 { "pull" } else if share > c.blow { "blow" } else if w.share > c.margin { "margin" } else { "rock" };
                kn_math::profile::count(&format!("diag: cargo cut {why}"), 1);
                kn_math::profile::count("diag: cargo weld age at cut", self.steps - w.made);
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
