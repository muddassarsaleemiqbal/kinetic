//! A tool carried from place to place in a hand, and the person who carries it.

use kn_couple_person::Person;
use kn_couple_person::stoop::AtWork;
use kn_couple_person::tool::InHand;
use kn_math::{DQuat, DVec3, rotation_vector};
use kn_person::body::skeleton::Side;
use kn_person::interact::reach::Grip;
use kn_physics::{BodyId, Pose, World};

/// How fast a hand carries a tool, m/s, and turns it, rad/s (estimates: somebody at work, not hurrying).
const CARRIES: f64 = 0.4;
const TURNS: f64 = 1.5;
/// How far a tool is lifted out of what keeps it, m, and how near its place it is there.
const LIFTS: f64 = 0.10;
const THERE: f64 = 0.025;

/// A tool that a hand takes from where it is kept, carries round and puts back.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Carried {
    /// The tool.
    pub tool: BodyId,
    /// Where the palm goes on it, in its frame, and how the hand is turned to take it, from hanging at rest.
    handle: (DVec3, DQuat),
    right: bool,
    held: Option<InHand>,
    /// Where it is on its way, as the hand means it, and where it is lifted to first, out of what kept it.
    now: Option<Pose>,
    lift: Option<Pose>,
}

impl Carried {
    /// A `tool` for the right hand or the left one, taken at `at` in its frame by a hand turned as `hand`.
    pub(super) const fn new(tool: BodyId, (at, hand): (DVec3, DQuat), right: bool) -> Self {
        Self { tool, handle: (at, hand), right, held: None, now: None, lift: None }
    }

    /// Whether it is in the hand.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held.is_some()
    }

    /// Reaches for it where it is kept, by `hands`; whether the hand has it.
    pub(super) fn take(&mut self, world: &mut World, person: &Person, hands: &mut AtWork) -> bool {
        if self.held.is_some() {
            return true;
        }
        let side = if self.right { Side::Right } else { Side::Left };
        let (at, hand) = self.handle;
        self.held = person.pick_up(world, side, (self.tool, at)).ok().flatten();
        self.now = world.pose(self.tool);
        self.lift = self.now.map(|p| Pose { position: p.position + DVec3::Y * LIFTS, ..p });
        if let Some(now) = self.now {
            self.set(hands, Grip { point: now.transform_point(at), hand }, None);
        }
        self.held.is_some()
    }

    /// Carries it toward `to`, bearing `load` at its middle, N, by `hands`; whether it is there.
    pub(super) fn carry(&mut self, world: &World, (to, load): (Pose, DVec3), hands: &mut AtWork) -> bool {
        let (Some(held), Some(now)) = (self.held, self.now) else { return false };
        let h = world.settings().step.value();
        let to = self.lift.unwrap_or(to);
        let way = to.position - now.position;
        let turn = rotation_vector(to.rotation * now.rotation.inverse());
        let next = Pose {
            position: now.position + way.clamp_length_max(CARRIES * h),
            rotation: (DQuat::from_scaled_axis(turn.clamp_length_max(TURNS * h)) * now.rotation).normalize(),
        };
        self.now = Some(next);
        let weight = world.mass(held.tool).map_or(0.0, |m| m.mass.value()) * world.settings().gravity;
        let at = world.pose(held.tool).map_or(next.position, |p| p.position);
        self.set(hands, held.grip(next), Some((at, weight + load)));
        let off = world.pose(held.tool).map_or(f64::INFINITY, |p| (p.position - next.position).length());
        let there = way.length() < 1e-3 && turn.length() < 1e-2 && off < THERE;
        // Lifted clear, it goes on.
        there && self.lift.take().is_none()
    }

    /// Sets its hand's part of `hands`.
    fn set(&self, hands: &mut AtWork, grip: Grip, load: Option<(DVec3, DVec3)>) {
        let k = usize::from(self.right);
        if let (Some(g), Some(f), Some(l)) = (hands.grips.get_mut(k), hands.free.get_mut(k), hands.loads.get_mut(k)) {
            (*g, *f, *l) = (Some(grip), true, load);
        }
    }

    /// Lets go of it.
    pub(super) fn drop(&mut self, world: &mut World) {
        if let Some(held) = self.held.take() {
            held.put_down(world);
        }
        self.now = None;
    }
}
