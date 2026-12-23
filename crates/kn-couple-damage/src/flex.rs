//! How a frame and a boom are seen to give under what they carry (`damage-wear.md`, "sustained load, flexibility"; plan §17.2, `kn_structure`'s `flex.rs`): the world's bodies are rigid, and this
//! says where each of them is drawn.
//!
//! - **Every weld that holds a member bends** by the load the world's solve gave it, over the length between its two bodies' middles, and what hangs from it goes along. In a frame whose welds close
//!   loops those loads are the frame's own shares by its welds' stiffness (`kn_physics`, `shares.rs`), so that a ladder frame's rails and its cross members agree on where they meet.
//! - **A boom** that is one body ([`Boom`]) is drawn as a bow under all its joints' loads, its own weight and inertia spread along it ([`Bow`]), and what hangs from its tip goes along. Something that
//!   only rests on it, by contact, is counted with its weight.
//! - **Seen from what holds it** ([`Flex::new`]'s `stood`): the drawn frame is laid as nearly as it goes on the places of the bodies it stands or hangs by.
//!
//! **Drawn, not moved.** Nothing in the world reads it. A frame's own swing is quicker than anything it does, 5 to 30 Hz, so it follows its load, a twentieth of a second late: a blow's peak
//! that lasts one step bends no frame. What swings slowly and widely, a sprayer's boom, is made of bodies on sprung joints instead.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{BodyId, JointId, Member, Pose, World};
use kn_structure::{Bow, Gives, JointLoad, Pull};
use kn_units::{Meters, Seconds};

/// How far behind its load what is drawn follows, s.
const LAGS: f64 = 0.05;

/// A boom or an arm that is one body, of one section from end to end.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boom {
    /// Its body.
    pub body: BodyId,
    /// Its near end and its axes in the body's own: `x` along it, `y` and `z` its section's.
    pub near: Pose,
    /// Its length.
    pub length: Meters,
    /// Its section and material.
    pub member: Member,
    /// The two places along it that its pins hold where they are: its foot and its ram's.
    pub held: [Meters; 2],
}

/// A frame or a machine as it is drawn, giving under its loads.
#[derive(Clone, Debug, PartialEq)]
pub struct Flex {
    root: BodyId,
    welds: Vec<(JointId, Member)>,
    booms: Vec<Boom>,
    stood: Vec<BodyId>,
    /// The joints that what is below them only hangs by.
    hung: Vec<JointId>,
    /// How each weld and each boom stands, following its load.
    given: BTreeMap<usize, Gives>,
    bows: Vec<Bow>,
    /// Where each body is drawn.
    drawn: BTreeMap<BodyId, Pose>,
}

impl Flex {
    /// The machine that hangs together with `root` by its joints: `welds` and `booms` give, and it is seen from the bodies `stood`, or from `root` with none.
    #[must_use]
    pub fn new(root: BodyId, welds: Vec<(JointId, Member)>, booms: Vec<Boom>, stood: Vec<BodyId>) -> Self {
        let bows = vec![Bow::default(); booms.len()];
        Self { root, welds, booms, stood, hung: Vec::new(), given: BTreeMap::new(), bows, drawn: BTreeMap::new() }
    }

    /// `joints` on a boom that what is below them only hangs by, as a hook does: it goes along with the place, but is not turned by it.
    #[must_use]
    pub fn with_hung(mut self, joints: Vec<JointId>) -> Self {
        self.hung = joints;
        self
    }

    /// Where `body` is drawn; `None` for one that does not hang together with the machine.
    #[must_use]
    pub fn pose(&self, body: BodyId) -> Option<Pose> {
        self.drawn.get(&body).copied()
    }

    /// Each boom and its bow, in its own axes from its near end, to draw it bent: its body is at [`Flex::pose`].
    pub fn bows(&self) -> impl Iterator<Item = (&Boom, &Bow)> {
        self.booms.iter().zip(&self.bows)
    }

    /// Follows the loads of the last step, `step` after the one before.
    pub fn look(&mut self, world: &World, step: Seconds) {
        let part = step.value() / (LAGS + step.value());
        for (k, &(joint, member)) in self.welds.iter().enumerate() {
            let now = weld_gives(world, joint, &member).unwrap_or_default();
            let was = self.given.entry(k).or_default();
            *was = Gives { shift: was.shift.lerp(now.shift, part), turn: was.turn.lerp(now.turn, part) };
        }
        for (boom, bow) in self.booms.iter().zip(&mut self.bows) {
            let now = Bow::of(&boom.member, boom.length, boom.held, &pulls(world, boom));
            bow.follow(&now, part);
        }
        self.draw(world);
        self.stand(world);
    }

    /// Places every body from the root outward.
    fn draw(&mut self, world: &World) {
        self.drawn.clear();
        let Some(at) = world.pose(self.root) else { return };
        self.drawn.insert(self.root, at);
        let mut joined: BTreeMap<BodyId, Vec<(JointId, BodyId)>> = BTreeMap::new();
        for joint in world.joints().filter(|&j| !world.is_loop(j)) {
            if let Some((a, b)) = world.joint_bodies(joint) {
                joined.entry(a).or_default().push((joint, b));
                joined.entry(b).or_default().push((joint, a));
            }
        }
        let mut next = VecDeque::from([self.root]);
        let mut seen = BTreeSet::from([self.root]);
        while let Some(body) = next.pop_front() {
            let (Some(drawn), Some(own)) = (self.drawn.get(&body).copied(), world.pose(body)) else { continue };
            for &(joint, to) in joined.get(&body).map_or(&[][..], Vec::as_slice) {
                // The world's own ground is no part of it.
                let Some(there) = world.pose(to).filter(|_| world.mass(to).is_some()) else { continue };
                if !seen.insert(to) {
                    continue;
                }
                let bent = self.carried(world, (joint, body, to), there);
                self.drawn.insert(to, drawn.compose(&own.inverse().compose(&bent)));
                next.push_back(to);
            }
        }
    }

    /// Where the body `to`, which stands at `there`, goes as the joint between it and `from` gives, `from` where it is.
    fn carried(&self, world: &World, (joint, from, to): (JointId, BodyId, BodyId), there: Pose) -> Pose {
        let mut pose = there;
        if let Some(anchor) = world.joint_frame(joint).map(|f| f.position) {
            // On a boom it goes with the place it is pinned at; a boom itself stands by its own pins.
            if let Some((boom, bow)) = self.bows().find(|(b, _)| b.body == from) {
                let g = boom_gives(world, boom, bow, anchor);
                let turn = if self.hung.contains(&joint) { DVec3::ZERO } else { g.turn };
                pose = moved(pose, anchor, Gives { turn, ..g });
            }
            if let Some((boom, bow)) = self.bows().find(|(b, _)| b.body == to) {
                pose.position -= boom_gives(world, boom, bow, anchor).shift;
            }
        }
        let Some(k) = self.welds.iter().position(|w| w.0 == joint) else { return pose };
        let (Some(&g), Some((parent, child))) = (self.given.get(&k), world.joint_bodies(joint)) else { return pose };
        // A weld's give is its child's from its parent.
        let sign = if child == to && parent == from { 1.0 } else { -1.0 };
        let Some(child) = world.pose(child) else { return pose };
        moved(pose, child.position, Gives { shift: g.shift * sign, turn: g.turn * sign })
    }

    /// Lays the whole on the places of the bodies it stands by: the small turn and shift that leave the least of their misses, squared.
    fn stand(&mut self, world: &World) {
        let on: Vec<(DVec3, DVec3)> = self
            .stood
            .iter()
            .filter_map(|b| Some((self.drawn.get(b)?.position, world.pose(*b)?.position)))
            .map(|(drawn, own)| (own, drawn - own))
            .collect();
        if on.is_empty() {
            return;
        }
        let n = f64::from(u32::try_from(on.len()).unwrap_or(u32::MAX));
        let middle = on.iter().map(|p| p.0).sum::<DVec3>() / n;
        let off = on.iter().map(|p| p.1).sum::<DVec3>() / n;
        let (mut spread, mut turning) = (DMat3::ZERO, DVec3::ZERO);
        for (at, miss) in &on {
            let r = *at - middle;
            spread += DMat3::from_diagonal(DVec3::splat(r.length_squared())) - outer(r);
            turning += r.cross(*miss);
        }
        // About an axis they all lie on nothing turns it.
        let size = spread.x_axis.x + spread.y_axis.y + spread.z_axis.z;
        let turn = if size > 0.0 {
            (spread + DMat3::from_diagonal(DVec3::splat(1e-9 * size))).inverse() * -turning
        } else {
            DVec3::ZERO
        };
        for pose in self.drawn.values_mut() {
            *pose = moved(*pose, middle, Gives { shift: -off, turn });
        }
    }
}

/// `v vᵀ`.
fn outer(v: DVec3) -> DMat3 {
    DMat3::from_cols(v * v.x, v * v.y, v * v.z)
}

/// `pose` carried along with a place `at` that gives by `g`.
fn moved(pose: Pose, at: DVec3, g: Gives) -> Pose {
    let turn = DQuat::from_scaled_axis(g.turn);
    Pose::new(at + g.shift + turn * (pose.position - at), (turn * pose.rotation).normalize())
}

/// How a weld's child stands from its parent, world axes, at the child's middle.
fn weld_gives(world: &World, joint: JointId, member: &Member) -> Option<Gives> {
    let (parent, child) = world.joint_bodies(joint)?;
    let (frame, load) = (world.joint_frame(joint)?, world.joint_load(joint)?);
    let (from, to) = (world.pose(parent)?.position, world.pose(child)?.position);
    let along = frame.rotation * DVec3::X;
    // Its `x` runs the way of the child.
    let back = (to - from).dot(along) < 0.0;
    let axes = if back { frame.rotation * DQuat::from_rotation_y(core::f64::consts::PI) } else { frame.rotation };
    let own = |v: DVec3| axes.inverse() * (frame.rotation * v);
    let (length, at) = (axes.inverse() * (to - from), axes.inverse() * (frame.position - from));
    let load = JointLoad { force: own(load.force), moment: own(load.moment) };
    let g = member.gives(Meters::new(length.x), Meters::new(at.x.clamp(0.0, length.x)), &load);
    // The child's middle beside the member's line goes round with its end.
    let beside = DVec3::new(0.0, length.y, length.z);
    Some(Gives { shift: axes * (g.shift + g.turn.cross(beside)), turn: axes * g.turn })
}

/// What a boom's joints put on it, in its own axes.
fn pulls(world: &World, boom: &Boom) -> Vec<Pull> {
    let Some(near) = world.pose(boom.body).map(|p| p.compose(&boom.near)) else { return Vec::new() };
    let on = |joint: JointId| {
        let (parent, child) = world.joint_bodies(joint)?;
        let sign = if child == boom.body {
            1.0
        } else if parent == boom.body {
            -1.0
        } else {
            return None;
        };
        let (frame, load) = (world.joint_frame(joint)?, world.joint_load(joint)?);
        let place = near.inverse().transform_point(frame.position);
        let own = |v: DVec3| near.rotation.inverse() * (frame.rotation * v) * sign;
        let (force, moment) = (own(load.force), own(load.moment));
        // Beside its middle line, a force turns it as well.
        let beside = DVec3::new(0.0, place.y, place.z);
        let at = det::max(place.x, 0.0).min(boom.length.value());
        Some(Pull { at, force, moment: moment + beside.cross(force) })
    };
    world.joints().filter_map(on).collect()
}

/// How the place of a boom nearest `anchor` stands, world axes.
fn boom_gives(world: &World, boom: &Boom, bow: &Bow, anchor: DVec3) -> Gives {
    let Some(near) = world.pose(boom.body).map(|p| p.compose(&boom.near)) else { return Gives::default() };
    let place = near.inverse().transform_point(anchor);
    let g = bow.at(Meters::new(place.x));
    let beside = DVec3::new(0.0, place.y, place.z);
    Gives { shift: near.rotation * (g.shift + g.turn.cross(beside)), turn: near.rotation * g.turn }
}
