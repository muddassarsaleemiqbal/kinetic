//! A joint held at other places of its two bodies ([`World::hold_at`]): what a far vehicle's front wheels do on the
//! slides that stand in for their suspension, as its rack steers them (`docs/design/lod-mechanical.md` §5.2).

use kn_articulation::JointPlace;

use super::{JointId, World};
use crate::Pose;

impl World {
    /// Holds `joint` at `on_parent` and `on_child`, its frames in its two bodies' own axes, from now on: the child and
    /// all that hangs from it go where that puts them, the joint's own position as it was. It is a change of shape and
    /// no motion: every joint goes on at its own speed. `false`, and nothing changes, for a joint that closes a loop or
    /// is broken, or a frame that is no number.
    pub fn hold_at(&mut self, joint: JointId, on_parent: Pose, on_child: Pose) -> bool {
        let ji = self.joint_at(joint);
        let Some(child) = self.joints.get(ji).filter(|j| matches!(j.place, JointPlace::Tree { .. })).map(|j| j.child)
        else {
            return false;
        };
        if ![on_parent, on_child].iter().all(|p| p.position.is_finite() && p.rotation.is_normalized()) {
            return false;
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.explode_of(child);
        let Some(j) = self.joints.get_mut(ji) else { return false };
        let JointPlace::Tree { tree, link } = j.place else { return false };
        (j.desc.anchor_parent, j.desc.frame_parent) = (on_parent.position, on_parent.rotation);
        (j.desc.anchor_child, j.desc.frame_child) = (on_child.position, on_child.rotation);
        let desc = j.desc;
        let Some(t) = self.trees.get_mut(tree) else { return false };
        if let Some(l) = t.links.get_mut(link) {
            l.joint = Some((ji, desc));
        }
        t.forward_kinematics(&self.statics);
        t.sync_velocities(&self.statics);
        self.wake_joint(ji);
        true
    }
}

#[cfg(test)]
mod tests {
    use kn_math::{DQuat, DVec3};

    use crate::{BodyDesc, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

    /// A block on a slide 0.4 m off its middle, turned by 0.3 rad about the upright in ten steps as it slides, its
    /// slide 0.1 m farther out: it stands turned by 0.3, held at its place on the new line, and slides on at its speed.
    #[test]
    fn a_child_turns_on_its_slide() {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY)).unwrap();
        let mut block = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(DVec3::Z * 3.0));
        block.velocity = DVec3::X * 2.0;
        let block = w.add_body(&block).unwrap();
        let held = DVec3::Z * -0.4;
        let slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Z * 2.6, held, DVec3::X);
        let slide = w.add_joint(base, block, &slide).unwrap();
        for k in 1..=10 {
            w.step();
            let share = 0.1 * f64::from(k);
            let line = Pose::at(DVec3::Z * (2.6 + 0.1 * share));
            assert!(w.hold_at(slide, line, Pose::new(held, DQuat::from_rotation_y(-0.3 * share))));
        }
        let (pose, v) = (w.pose(block).unwrap(), w.velocity(block).unwrap().0);
        assert!((kn_math::angle_about(pose.rotation, DVec3::Y) - 0.3).abs() < 1e-9, "{pose:?}");
        let at = pose.transform_point(held);
        assert!((at - DVec3::new(20.0 / 240.0, 0.0, 2.7)).length() < 1e-6, "{at}");
        assert!((v - DVec3::X * 2.0).length() < 1e-9, "{v}");
    }
}
