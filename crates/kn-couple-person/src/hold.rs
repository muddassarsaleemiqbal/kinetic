//! Holding a posture: each joint's drive rows set from its error each step.
//!
//! A joint's target is its child's rotation relative to its parent, `R_p · offset · rest`; its error is the rotation
//! vector of `R_c · R_target⁻¹`, world. Each drive row is a spring and damper on the error's part along one of the
//! joint's axes (flexion, abduction, twist, carried with the parent), clamped to the joint's strength that way. An
//! ankle may instead hold its shank at a world rotation, whatever the foot does: then its error is the rotation
//! vector of `R_shank,target · R_shank⁻¹` (the same error, with the target set by the shank).
//!
//! Each spring is offset by its joint's static torque ([`crate::statics`]), so it gives that torque on target and the
//! body does not sag under its own weight. A standing foot's ankle passes its balance torque from the shank straight
//! to the ground the foot stands on, through a row of its own, and leaves its pitch and twist drives slack: the ground
//! holds the foot.

use kn_math::{DQuat, DVec3, rotation_vector};
use kn_person_body::{Joint, Segment};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, Film, RowSide, World};

use crate::drives::Drives;
use crate::rig::{Person, RowSet, is_arm};
use crate::statics::Support;

/// What the drives hold this step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Posture {
    /// Each joint's offset from its rest, in its parent's frame, by [`Joint::index`].
    pub offsets: [DQuat; 14],
    /// The shanks' world rotations the ankles hold, left then right, where set.
    pub shanks: [Option<DQuat>; 2],
    /// Each foot's support, left then right: the torque its sole can carry about the ankle before its centre of
    /// pressure leaves it, N·m: toes up (flexion), toes down (extension), and sideways. The ankle's drive is clamped
    /// to it as well as to its strength, so it never rocks the foot.
    pub soles: [Option<[f64; 3]>; 2],
    /// The torque each stance ankle puts on its shank, left then right, world, N·m, where set: the balance
    /// controller's. It acts between the shank and the ground the foot stands on, and the ankle's own pitch drive
    /// goes slack meanwhile: the torque a real ankle passes through the foot to the ground, without spinning the light
    /// foot against its contact each step (which, at 240 Hz, slid and sank the foot). A foot touching nothing keeps
    /// its drive.
    pub ankle_torques: [Option<DVec3>; 2],
    /// Each foot's support, left then right, where it stands: its share of the weight through its centre of
    /// pressure, for the drives' static torques ([`crate::statics`]).
    pub feet: [Option<Support>; 2],
    /// A load on each hand, left then right, where one is held: the point it acts at and its force on the hand,
    /// world, N (a grasped control's or a carried item's, [`crate::hands::Grasp::load`]), fed forward to the arms'
    /// and the trunk's drives with gravity ([`crate::statics`]).
    pub hands: [Option<(DVec3, DVec3)>; 2],
    /// Whether each leg swings free, left then right: its hip, knee and ankle then move the leg alone, on the
    /// swing's gains ([`crate::Gain::swinging`]).
    pub free: [bool; 2],
    /// Whether each arm bears the body, left then right: its shoulder, elbow and wrist, and the lumbar with either,
    /// then hold on the bearing gains ([`crate::Gain::bearing`]).
    pub bearing: [bool; 2],
    /// Each leg's drives, left then right, where it yields under forces fed forward to it ([`crate::lunge`]): its hip's
    /// and knee's share of their standing stiffness, and their damping ratio.
    pub yielding: [Option<(f64, f64)>; 2],
    /// Each whole leg's the same, its hip's, knee's and ankle's, left then right, before [`Self::yielding`] ([`crate::run`]).
    pub giving: [Option<(f64, f64)>; 2],
    /// The gravity the drives' static torques are for, world, m/s²: the world's unless the body itself speeds up or falls.
    pub gravity: Option<DVec3>,
    /// The neck's share of its standing stiffness and its damping ratio, where it holds the head harder than the rest is held.
    pub neck: Option<(f64, f64)>,
    /// The arms' the same.
    pub arms: Option<(f64, f64)>,
    /// The drives' stiffness share of their own (1 standing; a braced fall's sixth).
    pub stiffness: f64,
    /// The drives' damping ratio.
    pub damping_ratio: f64,
}

impl Default for Posture {
    /// The rest posture at full stiffness, critically damped.
    fn default() -> Self {
        Self {
            offsets: [DQuat::IDENTITY; 14],
            shanks: [None; 2],
            soles: [None; 2],
            ankle_torques: [None; 2],
            feet: [None; 2],
            hands: [None; 2],
            free: [false; 2],
            bearing: [false; 2],
            yielding: [None; 2],
            giving: [None; 2],
            gravity: None,
            neck: None,
            arms: None,
            stiffness: 1.0,
            damping_ratio: 1.0,
        }
    }
}

impl Posture {
    /// The share and damping `joint`'s drive has as part of a leg that gives, if it is one.
    fn gives(&self, joint: Joint) -> Option<(f64, f64)> {
        let side = match joint {
            Joint::HipLeft | Joint::KneeLeft | Joint::AnkleLeft => 0,
            Joint::HipRight | Joint::KneeRight | Joint::AnkleRight => 1,
            _ => return None,
        };
        self.giving.get(side).copied().flatten()
    }

    /// Whether each foot carries at least [`BEARS`] of what both do.
    fn shares_the_weight(&self) -> bool {
        let loads = self.feet.map(|f| f.map_or(0.0, |s| s.force.y));
        let both: f64 = loads.iter().sum();
        loads.iter().all(|load| *load >= BEARS * both)
    }

    /// Sets `joint`'s offset.
    pub(crate) fn set(&mut self, joint: Joint, offset: DQuat) {
        if let Some(o) = self.offsets.get_mut(joint.index()) {
            *o = offset;
        }
    }
}

/// How far a row's carried position may stray from the joint's error before it is set again, rad: the row carries
/// its position with its own rate, which is the error's rate to first order.
const STRAY: f64 = 1e-3;
/// How far a ball's drive axis may turn with its parent before the row's axis is set again, rad.
const TURN: f64 = 1e-2;

/// The share a row's torque cap may move before the row is set again: a foot's caps follow its load, which changes a
/// little every step, and setting a row restarts its solve; a cap 5 % off changes no held posture, only how hard a
/// push the foot takes before it rolls (estimate).
const CAP: f64 = 0.05;

/// The share of the weight under which a foot does not hold the body's turn with the other (estimate, §1501).
const BEARS: f64 = 0.1;

/// How much more a muscle holds while it is drawn out than standing: 1.4 (Zajac, *Crit. Rev. Biomed. Eng.* 17, 1989).
pub(crate) const DRAWN: f64 = 1.4;

/// What a person's drives, and the soles of their boots, are set to for the coming step: worked out from the world as it
/// stands ([`Person::orders`]), each person's beside the others', and put on it in turn ([`Person::follow`]).
#[derive(Clone, Debug, PartialEq)]
pub struct Orders(Set);

/// How orders are given.
#[derive(Clone, Debug, PartialEq)]
enum Set {
    /// Each thing to be set, in turn.
    Each(Vec<Order>),
    /// A posture, whose drives are worked out only as it is held.
    Posture(Box<Posture>),
}

impl From<Posture> for Orders {
    /// To hold `posture` ([`Person::hold`]) once they are followed: for one whose world changes before that.
    fn from(posture: Posture) -> Self {
        Self(Set::Posture(Box::new(posture)))
    }
}

/// One thing to be set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Order {
    /// What is on a boot's sole.
    Film(BodyId, Film),
    /// A row's direction.
    Side(ExternalRowId, RowSide),
    /// A row's kind.
    Row(ExternalRowId, ExternalKind),
    /// The stance row of the left foot (0) or the right (1) against the ground it stands on.
    Stance(usize, BodyId, [RowSide; 2], ExternalKind),
}

impl Person {
    /// Sets every drive row for `posture`, from the bodies' poses now. A row is set again only when its gains or
    /// caps change, its axis has turned with the parent, or the position it carries has strayed from the error:
    /// setting a row restarts its solve, and setting all of them every step kept a standing body creeping.
    pub fn hold(&mut self, world: &mut World, posture: &Posture) {
        self.breathe(world);
        self.hold_the_edge(world);
        let orders = self.set_out(world, posture);
        self.set(world, orders);
    }

    /// What [`Person::hold`] would set for `posture`, the world not touched, for [`Person::follow`] to set: the two are
    /// the same as `hold`, bit for bit, whoever else's orders are worked out or followed in between (decisions §1380).
    /// One who is hauling themselves out of the water, whose hands take hold of the world as they go, only holds the
    /// posture later.
    pub fn orders(&mut self, world: &World, posture: Posture) -> Orders {
        if self.haul.is_some() {
            return posture.into();
        }
        self.breathe(world);
        Orders(Set::Each(self.set_out(world, &posture)))
    }

    /// Sets what [`Person::orders`] worked out.
    pub fn follow(&mut self, world: &mut World, orders: Orders) {
        match orders.0 {
            Set::Each(orders) => self.set(world, orders),
            Set::Posture(posture) => self.hold(world, &posture),
        }
    }

    /// Sets each of `orders`.
    fn set(&mut self, world: &mut World, orders: Vec<Order>) {
        for order in orders {
            match order {
                Order::Film(body, film) => {
                    world.set_film(body, film);
                }
                Order::Side(row, side) => {
                    world.set_external_row_sides(row, &[side]);
                }
                Order::Row(row, kind) => {
                    world.set_external_row(row, kind);
                }
                Order::Stance(side, ground, sides, kind) => self.stand_on(world, (side, ground), &sides, kind),
            }
        }
    }

    /// The drives, stops and soles for `posture`, as orders.
    fn set_out(&mut self, world: &World, posture: &Posture) -> Vec<Order> {
        self.at_one_look(world, |person| person.sets_out(world, posture))
    }

    fn sets_out(&mut self, world: &World, posture: &Posture) -> Vec<Order> {
        // A step's own: some ten rows, those of the feet above all.
        let mut orders = Vec::with_capacity(16);
        self.tread(world, &mut orders);
        let statics = {
            let g = posture.gravity.unwrap_or(world.settings().gravity);
            self.static_torques_under(world, &posture.feet, &posture.hands, g)
        };
        self.mark_stood(world);
        let grounds = [Segment::FootLeft, Segment::FootRight].map(|foot| self.stands_upon(world, foot));
        let drives = self.drives(world);
        for (joint, torque) in Joint::ALL.iter().zip(statics) {
            self.hold_joint((world, &mut orders), (*joint, torque), posture, (grounds, &drives));
        }
        self.hold_stops(world, &mut orders);
        orders
    }

    /// The error of `joint` from `posture`, world rotation vector.
    #[must_use]
    pub fn error(&self, world: &World, joint: Joint, posture: &Posture) -> Option<DVec3> {
        let i = joint.index();
        let pp = world.pose(*self.bodies.get(joint.parent().index())?)?;
        let pc = world.pose(*self.bodies.get(joint.child().index())?)?;
        let shank = match joint {
            Joint::AnkleLeft => posture.shanks.first().copied().flatten(),
            Joint::AnkleRight => posture.shanks.get(1).copied().flatten(),
            _ => None,
        };
        Some(match shank {
            Some(target) => rotation_vector(target * pp.rotation.inverse()),
            None => {
                let target = pp.rotation * *posture.offsets.get(i)? * *self.rest.get(i)?;
                rotation_vector(pc.rotation * target.inverse())
            }
        })
    }

    /// The drives `joint` holds on: a free leg's swing gains, a bearing arm's (and the lumbar with one) bearing gains,
    /// else the standing ones.
    fn gains_for(&self, joint: Joint, posture: &Posture) -> &[crate::Gain; 14] {
        let free = match joint {
            Joint::HipLeft | Joint::KneeLeft | Joint::AnkleLeft => posture.free.first().copied().unwrap_or(false),
            Joint::HipRight | Joint::KneeRight | Joint::AnkleRight => posture.free.get(1).copied().unwrap_or(false),
            _ => false,
        };
        let bearing = match joint {
            Joint::ShoulderLeft | Joint::ElbowLeft | Joint::WristLeft => {
                posture.bearing.first().copied().unwrap_or(false)
            }
            Joint::ShoulderRight | Joint::ElbowRight | Joint::WristRight => {
                posture.bearing.get(1).copied().unwrap_or(false)
            }
            Joint::Lumbar => posture.bearing.iter().any(|b| *b),
            _ => false,
        };
        if free {
            &self.swing_gains
        } else if bearing {
            &self.bearing_gains
        } else {
            &self.gains
        }
    }

    /// Orders `joint`'s rows for `posture` over its static torque, each foot on its ground in `grounds`, if it has one.
    fn hold_joint(
        &mut self,
        (world, orders): (&World, &mut Vec<Order>),
        (joint, statics): (Joint, DVec3),
        posture: &Posture,
        (grounds, drives): ([Option<BodyId>; 2], &Drives),
    ) {
        let i = joint.index();
        let gains = self.gains_for(joint, posture);
        let (Some(e), Some(rows), Some(axes), Some(gain), Some(&id), Some(&parent)) = (
            self.error(world, joint, posture),
            self.rows.get(i).copied(),
            self.axes.get(i).copied(),
            gains.get(i).copied(),
            self.joints.get(i),
            self.bodies.get(joint.parent().index()),
        ) else {
            return;
        };
        let Some(pp) = world.pose(parent) else { return };
        let own = match joint {
            Joint::Neck => posture.neck,
            j if is_arm(j) => posture.arms,
            j if posture.gives(j).is_some() => posture.gives(j),
            Joint::HipLeft | Joint::KneeLeft => posture.yielding.first().copied().flatten(),
            Joint::HipRight | Joint::KneeRight => posture.yielding.get(1).copied().flatten(),
            _ => None,
        };
        let own = own.unwrap_or((posture.stiffness, posture.damping_ratio));
        let g = self.driven(gain, own, drives, (joint, posture));
        let hinge = rows.get(1).is_some_and(Option::is_none);
        let sole = match joint {
            Joint::AnkleLeft => posture.soles.first().copied().flatten(),
            Joint::AnkleRight => posture.soles.get(1).copied().flatten(),
            _ => None,
        };
        let sole = sole.map(|s| self.sole_carries(world, joint.child(), s, drives));
        let standing = match joint {
            Joint::AnkleLeft => {
                self.stance(orders, 0, posture.ankle_torques.first().copied().flatten().zip(grounds[0]))
            }
            Joint::AnkleRight => {
                self.stance(orders, 1, posture.ankle_torques.get(1).copied().flatten().zip(grounds[1]))
            }
            _ => false,
        };
        // A twist spring is slack only while both feet stand, asked to and down: on one foot, the ground's grip alone
        // would let the swinging leg turn the body about the stance foot, as it did a foot still in the air after a
        // closing step (§375); nor while one of them hardly bears (§1501).
        let both = posture.ankle_torques.iter().all(Option::is_some)
            && grounds.iter().all(Option::is_some)
            && posture.shares_the_weight();
        let gives = posture.gives(joint).is_some();
        let turning = self
            .bodies
            .get(joint.child().index())
            .and_then(|c| Some(world.velocity(*c)?.1 - world.velocity(parent)?.1))
            .unwrap_or(DVec3::ZERO);
        for (k, (row, axis)) in rows.iter().zip(axes).enumerate() {
            let Some(row) = *row else { continue };
            let along = pp.rotation * axis;
            let (mut least, mut most) = g.caps(k);
            if gives {
                // A muscle being drawn out holds more than one that stands ([`DRAWN`]).
                let drawn = |push: f64| if push * turning.dot(along) < 0.0 { DRAWN } else { 1.0 };
                (least, most) = (least * drawn(-1.0), most * drawn(1.0));
            }
            if let Some([up, down, side]) = sole {
                let (lo, hi) = if k == 0 { (-down, up) } else { (-side, side) };
                least = least.max(lo);
                most = most.min(hi);
            }
            // The spring's position offset by the static torque, so it gives that torque on target: `F = −k x + τ`.
            let x = e.dot(along) - if g.stiffness > 0.0 { statics.dot(along) / g.stiffness } else { 0.0 };
            // A standing foot's pitch is the stance row's and its yaw the ground's: a twist spring there fights the
            // other foot's through the pelvis, and the preload walked the person 1.7 mm in 9 s on its friction.
            if standing && (k == 0 || (k == 2 && both)) {
                self.slacken(orders, (i, k), (row, along));
                continue;
            }
            let want = RowSet { axis: along, stiffness: g.stiffness, damping: g.damping, least, most };
            let last = self.set.get(i).and_then(|r| r.get(k)).copied().flatten();
            let carried = world.external_row_position(row).unwrap_or(f64::INFINITY);
            let turned = turned_axis(last, along, hinge);
            let changed = last.is_none_or(|l| {
                (l.stiffness, l.damping) != (want.stiffness, want.damping)
                    || moved_cap(l.least, want.least)
                    || moved_cap(l.most, want.most)
            });
            if !(turned || changed || (carried - x).abs() > STRAY) {
                continue;
            }
            if turned && !hinge {
                orders.push(Order::Side(row, RowSide::Joint { joint: id, j: along }));
            }
            let kind = ExternalKind::Compliant { stiffness: g.stiffness, damping: g.damping, position: x, least, most };
            orders.push(Order::Row(row, kind));
            if let Some(slot) = self.set.get_mut(i).and_then(|r| r.get_mut(k)) {
                *slot = Some(if turned || last.is_none() {
                    want
                } else {
                    RowSet { axis: last.map_or(along, |l| l.axis), ..want }
                });
            }
        }
    }
}

impl Person {
    /// Makes the drive row `row` (joint `i`'s `k`th) about `along` slack: a token spring held at no force.
    fn slacken(&mut self, orders: &mut Vec<Order>, (i, k): (usize, usize), (row, along): (ExternalRowId, DVec3)) {
        let loose = RowSet { axis: along, stiffness: f64::NAN, damping: 0.0, least: 0.0, most: 0.0 };
        let last = self.set.get(i).and_then(|r| r.get(k)).copied().flatten();
        if last.is_none_or(|l| l.most != 0.0 || !l.stiffness.is_nan()) {
            orders.push(Order::Row(row, slack()));
            if let Some(slot) = self.set.get_mut(i).and_then(|r| r.get_mut(k)) {
                *slot = Some(loose);
            }
        }
    }

    /// Orders foot `side`'s stance row to a torque on its shank against the ground it stands on, or slack if there is no
    /// torque or no ground. Whether the torque will be carried: a row on two bodies that touch is refused only for
    /// a torque that is no number.
    fn stance(&self, orders: &mut Vec<Order>, side: usize, torque: Option<(DVec3, BodyId)>) -> bool {
        let shank = if side == 0 { Segment::ShankLeft } else { Segment::ShankRight };
        let (Some((t, ground)), Some(shank)) = (torque, self.body(shank)) else {
            if let Some((row, _)) = self.stance_rows.get(side).copied().flatten() {
                orders.push(Order::Row(row, slack()));
            }
            return false;
        };
        let size = t.length();
        let axis = if size > 0.0 { t / size } else { DVec3::X };
        let sides = [
            RowSide::Body { body: shank, force: DVec3::ZERO, point: DVec3::ZERO, moment: axis },
            RowSide::Body { body: ground, force: DVec3::ZERO, point: DVec3::ZERO, moment: -axis },
        ];
        let kind = ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: size, most: size };
        orders.push(Order::Stance(side, ground, sides, kind));
        t.is_finite()
    }

    /// Sets foot `side`'s stance row on `ground`, making it if the ground is new.
    fn stand_on(
        &mut self,
        world: &mut World,
        (side, ground): (usize, BodyId),
        sides: &[RowSide; 2],
        kind: ExternalKind,
    ) {
        let row = match self.stance_rows.get(side).copied().flatten() {
            Some((row, on)) if on == ground => {
                world.set_external_row_sides(row, sides);
                world.set_external_row(row, kind);
                Some(row)
            }
            other => {
                if let Some((old, _)) = other {
                    world.remove_external_row(old);
                }
                world.add_external_row(sides, kind).ok()
            }
        };
        if let Some(slot) = self.stance_rows.get_mut(side) {
            *slot = row.map(|r| (r, ground));
        }
    }

    /// The body a foot stands on: the one its contacts press hardest, not one of the person's own.
    #[must_use]
    pub fn ground_under(&self, world: &World, foot: Segment) -> Option<BodyId> {
        if let (Some(look), Segment::FootLeft | Segment::FootRight) = (&self.look, foot) {
            let [left, right] = look.grounds;
            return if foot == Segment::FootRight { right } else { left };
        }
        let mut touches = Vec::new();
        world.touches(self.body(foot).filter(|_| self.may_touch(world, foot.index()))?, &mut touches);
        let mut best: Option<(BodyId, f64)> = None;
        for t in &touches {
            if self.bodies.contains(&t.other) {
                continue;
            }
            let push = t.force.dot(t.normal);
            let total = touches.iter().filter(|u| u.other == t.other).map(|u| u.force.dot(u.normal)).sum::<f64>();
            if push > 0.0 && best.is_none_or(|(_, b)| total > b) {
                best = Some((t.other, total));
            }
        }
        best.map(|(b, _)| b)
    }
}

/// Whether a cap, last set as `last`, has moved past [`CAP`] of itself to `now` (or crossed zero).
fn moved_cap(last: f64, now: f64) -> bool {
    (now - last).abs() > CAP * last.abs().max(now.abs()) || (last == 0.0) != (now == 0.0)
}

/// A row held at no force.
fn slack() -> ExternalKind {
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 }
}

/// Whether a row's axis, last set as `last`, has turned past [`TURN`] (a hinge's never does).
fn turned_axis(last: Option<RowSet>, along: DVec3, hinge: bool) -> bool {
    last.is_none_or(|l| !hinge && l.axis.angle_between(along) > TURN)
}
