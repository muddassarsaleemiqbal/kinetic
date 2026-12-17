//! A domain coupled to the world: what the step driver asks of it in each phase.

use kn_couple::Line;
use kn_physics::World;

/// A network (or any domain) coupled to the world through drive lines on its joints, stepped by [`crate::step`].
/// Each instance is solved on its own: no domain reads another's state within a step, so they may run on any thread
/// in any order and give the same results.
pub trait Domain: Send {
    /// How many joints it is coupled to.
    fn ports(&self) -> usize;
    /// Whether every one of its drives can be set without waking anything (`World::drive_awake`).
    fn drives_awake(&self, world: &World) -> bool;
    /// [`crate::Phase::Read`], before it reads its joints: what it adds to the world's structure for this step (a
    /// network's compliant couplings for the port groups it found at the last step: `kn-couple`, `Groups`), which a
    /// step's own solve must not change. Nothing by default.
    fn prepare(&mut self, _world: &mut World) {}
    /// [`crate::Phase::Read`]: it reads its joints at the step's start.
    fn sense(&mut self, world: &World);
    /// [`crate::Phase::Networks`]: it solves over the step `dt`, s.
    fn solve(&mut self, dt: f64);
    /// [`crate::Phase::Networks`]: its drive lines, added to `lines`.
    fn drive(&self, lines: &mut Vec<Line>);
    /// [`crate::Phase::Networks`], after its drive lines (`lines`, its own alone): what it has the world solve with
    /// its joints inside the step (a network's port groups as compliant couplings, `kn-couple`, `Groups`), its lines
    /// given up what that carries. Nothing by default.
    fn couple(&mut self, _world: &mut World, _lines: &mut [Line]) {}
    /// [`crate::Phase::Settle`]: it reads its joints' motion over the step `dt`, s.
    fn settle(&mut self, world: &World, dt: f64);
    /// [`crate::Phase::Settle`]: it commits its state.
    fn commit(&mut self);
}
