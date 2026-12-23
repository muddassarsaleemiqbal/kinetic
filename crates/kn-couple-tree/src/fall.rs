//! How a tree goes: its stem snaps, its roots turn out, or it is sawn.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, JointMotion, Material, Pose, Shape, World};
use kn_units::Meters;

use crate::raise::{timber, turned};
use crate::tree::{Down, How, State, Tree};

/// The shortest stump worth a body, m.
const STUB: f64 = 0.03;
/// The hinge of a sawn tree: how far towards the fall of its middle it stands, over the stem's radius; and how far it
/// has fallen when its notch closes and tears it, rad (an open-face notch of some 70° closes near the ground; a common one of
/// 45° to 60° sooner).
const HINGE: f64 = 0.5;
const CLOSES: f64 = 1.05;
/// How far wedges lift the back of a sawn tree, m: a felling wedge is 2 to 3 cm thick at its head.
const LIFT: f64 = 0.015;

impl Tree {
    /// Its stem breaks `up` over its foot: what is above goes on as a log as it went, and what is below stands as a stump.
    pub(crate) fn snap(&mut self, world: &mut World, up: Meters) -> Option<How> {
        let State::Raised(raised) = &mut self.state else { return None };
        let (pose, (v, w)) = (world.pose(raised.body)?, world.velocity(raised.body)?);
        let (foot, way) =
            (pose.transform_point(raised.axes.position), pose.rotation * (raised.axes.rotation * DVec3::Y));
        let lean = raised.lean(world)?;
        raised.put_away(world);
        // Its bent foot springs nearly straight again.
        let from = if up.value() > STUB { up } else { Meters::new(0.0) };
        let made = timber(&self.planted.stem, from)?;
        let stands = Pose::new(foot, turned(lean));
        let mut like = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, stands);
        (like.velocity, like.angular_velocity) = (v + w.cross(foot - pose.position), w);
        let (log, frame) = world.add_assembly(&made, &like).ok()?;
        let stump = if from.value() > 0.0 { self.stump(world, from, way) } else { None };
        let how = How::Snapped(from);
        self.state = State::Down(Down { how, stump, from, log, axes: frame.inverse() });
        Some(how)
    }

    /// A stump `up` high that leans along `way`.
    fn stump(&self, world: &mut World, up: Meters, way: DVec3) -> Option<BodyId> {
        let radius = self.planted.stem.width(up * 0.5) * 0.5;
        let shape = Shape::Cylinder { half_length: up * 0.5, radius };
        let turn = DQuat::from_rotation_arc(DVec3::X, way);
        let at = Pose::new(self.planted.foot + way * (0.5 * up.value()), turn);
        world.add_body(&BodyDesc::fixed(shape, Material::WOOD, at)).ok()
    }

    /// It lies with its roots in the air: what held it is gone.
    pub(crate) fn uproot(&mut self, world: &mut World) -> Option<How> {
        let State::Raised(raised) = &mut self.state else { return None };
        raised.let_go(world);
        for row in raised.rows {
            let _ = world.remove_external_row(row);
        }
        let _ = world.break_joint_now(raised.ball);
        let _ = world.remove_body(raised.plate);
        self.state = State::Down(Down {
            how: How::Uprooted,
            stump: None,
            from: Meters::new(0.0),
            log: raised.body,
            axes: raised.axes,
        });
        Some(How::Uprooted)
    }

    /// Sawn `up` over its foot, notched towards `fall` and wedged over: it goes down that way over a hinge of its own wood, which
    /// tears as the notch closes; what that strip holds against its bending is small beside the tree's weight and left out. False where it is not standing or the world refused a part.
    pub fn fell(&mut self, world: &mut World, up: Meters, fall: DVec3) -> bool {
        if let State::Raised(raised) = &mut self.state {
            if raised.falls {
                return false;
            }
            raised.put_away(world);
        } else if matches!(self.state, State::Down(_)) {
            return false;
        }
        self.state = State::Still;
        let stem = self.planted.stem;
        let way = DVec3::new(fall.x, 0.0, fall.z).normalize_or_zero();
        let up = Meters::new(det::clamp(up.value(), STUB, 0.5 * stem.height.value()));
        let Some(made) = timber(&stem, up) else { return false };
        let Some(stump) = self.stump(world, up, DVec3::Y) else { return false };
        // Its weight stands behind the hinge until it is wedged past it.
        let radius = 0.5 * stem.width(up).value();
        let ahead = HINGE * radius;
        let hinge = self.planted.foot + DVec3::Y * up.value() + way * ahead;
        let over = det::atan2(ahead, made.centre.y - up.value()) + LIFT / (radius + ahead);
        let axis = DVec3::Y.cross(way);
        let turn = DQuat::from_axis_angle(axis, over);
        let foot = hinge + turn * (self.planted.foot - hinge);
        let like = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, Pose::new(foot, turn));
        let Ok((log, frame)) = world.add_assembly(&made, &like) else { return false };
        world.ignore_contacts(stump, log);
        let own = frame.rotation.conjugate() * (hinge - self.planted.foot - frame.position);
        let Some(post) = world.pose(stump) else { return false };
        // Its angle counts from upright.
        let level = DQuat::from_rotation_arc(DVec3::X, axis);
        let mut joint =
            JointDesc::new(JointKind::Hinge { limits: None }, post.inverse().transform_point(hinge), own, DVec3::X);
        joint.frame_parent = post.rotation.conjugate() * level;
        joint.frame_child = frame.rotation.conjugate() * level;
        let Ok(joint) = world.add_joint(stump, log, &joint) else { return false };
        self.state = State::Down(Down { how: How::Sawn(up), stump: Some(stump), from: up, log, axes: frame.inverse() });
        self.hinge = Some(joint);
        true
    }

    /// The hinge of a sawn tree tears once its notch has closed.
    pub(crate) fn closes(&mut self, world: &mut World) {
        let (Some(joint), State::Down(down)) = (self.hinge, &self.state) else { return };
        let turned = match world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, .. }) => angle.value().abs(),
            _ => CLOSES,
        };
        if turned >= CLOSES {
            let _ = world.break_joint_now(joint);
            if let Some(stump) = down.stump {
                world.allow_contacts(stump, down.log);
            }
            self.hinge = None;
        }
    }
}
