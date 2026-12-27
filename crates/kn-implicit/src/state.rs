//! What a level of detail needs of the solver (`docs/design/lod-mechanical.md` §6, §7): its step changed as a tier
//! steps it more or less often, and its bodies' states read out when a vehicle goes far and put back into a solver
//! built afresh when it returns.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};

use crate::Solver;

/// A body's place and motion.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BodyState {
    /// Its position, m.
    pub at: DVec3,
    /// Its rotation.
    pub turn: DQuat,
    /// Its velocity at that position, m/s.
    pub velocity: DVec3,
    /// Its angular velocity, rad/s.
    pub spin: DVec3,
}

impl Solver {
    /// The step's length, s.
    #[must_use]
    pub const fn step_length(&self) -> f64 {
        self.settings.step
    }

    /// The most any point of its bodies sped up by over the last step, m/s². A shaft turning up about its own axle is as
    /// round at every angle and counts for nothing.
    #[must_use]
    pub fn quickening(&self) -> f64 {
        let moves = self.bodies.iter().zip(&self.axles).filter(|(b, _)| !b.fixed && !b.asleep);
        let most = moves.fold(0.0, |most, (b, &axle)| det::max(most, crate::motion::quickened((b, axle), most)));
        most / self.settings.step
    }

    /// Steps by `step` seconds from the next step on. The forces its contacts and ropes hold carry over: what is kept
    /// of the last step is impulses, which are scaled by the steps' ratio, so a load read before the next step is the
    /// load it was, and the next step starts from the same forces. Nothing changes for a step that is not positive.
    pub fn set_step(&mut self, step: f64) {
        if !(step > 0.0 && step.is_finite()) || step.to_bits() == self.settings.step.to_bits() {
            return;
        }
        let ratio = step / self.settings.step;
        for c in &mut self.contacts {
            c.impulse = c.impulse.map(|p| p * ratio);
        }
        for c in &mut self.pairs.contacts {
            c.impulse = c.impulse.map(|p| p * ratio);
        }
        for (p, l) in &mut self.pairs.kkt_impulses {
            (*p, *l) = (*p * ratio, *l * ratio);
        }
        for g in &mut self.given {
            g.impulse *= ratio;
        }
        for s in self.ropes.iter_mut().flat_map(|r| &mut r.spans) {
            s.impulse *= ratio;
        }
        self.settings.step = step;
    }

    /// Gives model body `i` another shape, its centre at `at` in the body's axes, once parts of it are gone: its mass
    /// and motion stay. `false`, and nothing changes, for a body welded with others or that collides with nothing.
    pub fn set_shape(&mut self, i: usize, shape: Shape, at: DVec3) -> bool {
        let Some(&m) = self.members.get(i) else { return false };
        let Some(b) = self.bodies.get_mut(m.group) else { return false };
        if !b.reshape(shape, m.at + m.rot * at) {
            return false;
        }
        (b.asleep, b.still) = (false, 0.0);
        self.pairs.rebuild_collider(m.group, &self.bodies);
        true
    }

    /// Model body `i`'s state.
    #[must_use]
    pub fn body_state(&self, i: usize) -> BodyState {
        let ((at, turn), (velocity, spin)) = (self.body_pose(i), self.body_velocity(i));
        BodyState { at, turn, velocity, spin }
    }

    /// Whether every body has a finite place and speed.
    #[must_use]
    pub fn whole(&self) -> bool {
        self.bodies.iter().all(|b| b.x.is_finite() && b.q.is_finite() && b.v.is_finite() && b.w.is_finite())
    }

    /// Puts model body `i` where `state` says, the joints' own books left as they are: for one whose place another keeper of
    /// it found, a hair from the solver's own.
    pub fn put_body(&mut self, i: usize, state: &BodyState) {
        let Some(&m) = self.members.get(i) else { return };
        let Some(b) = self.bodies.get_mut(m.group).filter(|b| !b.fixed) else { return };
        b.q = (state.turn * m.rot.inverse()).normalize();
        b.x = state.at - b.q * m.at;
        b.w = state.spin;
        b.v = state.velocity + state.spin.cross(b.x - state.at);
        (b.asleep, b.still) = (false, 0.0);
    }

    /// Puts joint `joint`'s free coordinate and its rate, as [`Solver::put_body`] puts a body.
    pub fn put_joint(&mut self, joint: usize, (q, qd): (f64, f64)) {
        if let Some(j) = self.joint_of.get(joint).copied().flatten().and_then(|j| self.joints.get_mut(j)) {
            (j.q, j.qd) = (q, qd);
        }
    }

    /// Puts model bodies where `states` says (a body and its state each), awake; a fixed body stays. The joints are
    /// measured again from where the bodies now are. The bodies of one welded group move as its last one given.
    pub fn set_body_states(&mut self, states: impl IntoIterator<Item = (usize, BodyState)>) {
        for (i, s) in states {
            let Some(&m) = self.members.get(i) else { continue };
            let Some(b) = self.bodies.get_mut(m.group) else { continue };
            if b.fixed {
                continue;
            }
            b.q = (s.turn * m.rot.inverse()).normalize();
            b.x = s.at - b.q * m.at;
            b.w = s.spin;
            b.v = s.velocity + s.spin.cross(b.x - s.at);
            (b.prev_v, b.prev_w) = (b.v, b.w);
            (b.asleep, b.still) = (false, 0.0);
        }
        let bodies = &self.bodies;
        for j in &mut self.joints {
            (j.q, j.qd) = j.measure(bodies);
            j.q_hold = j.q;
        }
    }
}

#[cfg(test)]
mod tests;
