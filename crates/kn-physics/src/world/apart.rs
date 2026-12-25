//! A machine alone in its world, a car or a crane of a town stepped each by itself, touches nothing: all its parts are in one
//! group, and bodies of one group do not touch. Its contact search, and the look ahead at what its drives do to its parts that
//! goes before it (`kicks.rs`), took a fifth of a far car's step to find nothing. Nor does anything touch in a world of shafts, whose
//! layers let none of them ([`super::ContactLayers::NONE`]).

use kn_body::Place;

use super::World;

impl World {
    /// Whether none of its bodies may touch another: all of them in one group, or none that moves touching anything by its layers,
    /// and nothing found between them before. Looked for when the world's structure has changed, which a body, a group and a joint's frame all do.
    pub(super) fn all_apart(&mut self) -> bool {
        let structure = self.structure();
        if let Some((at, apart)) = self.apart
            && at == structure
        {
            return apart;
        }
        let first = self.groups.first().copied().unwrap_or(0);
        let one = first != 0
            && self.groups.len() >= self.bodies.len()
            && self.groups.iter().take(self.bodies.len()).all(|&g| g == first);
        let loose = |(i, b): (usize, &kn_body::BodyEntry)| matches!(b.place, Place::Link { .. }) && !self.untouched(i);
        let apart = (one || !self.bodies.iter().enumerate().any(loose)) && self.contacts.pairs().is_empty();
        self.apart = Some((structure, apart));
        apart
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;

    use crate::{BodyDesc, BodyId, ContactLayers, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

    /// Two blocks hinged to a third, all in group 1, swinging through one another.
    fn swinging() -> (World, BodyId) {
        let mut world = World::new(Settings::default());
        let block = Shape::cuboid(DVec3::splat(0.2));
        let at = |x: f64| Pose { position: DVec3::X * x, ..Pose::IDENTITY };
        let beam = world.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::IDENTITY)).unwrap();
        world.set_group(beam, 1);
        let mut last = beam;
        for x in [-0.5, 0.5] {
            last = world.add_body(&BodyDesc::dynamic(block, Material::STEEL, at(x))).unwrap();
            world.set_group(last, 1);
            let hinge = JointKind::Hinge { limits: None };
            world.add_joint(beam, last, &JointDesc::new(hinge, DVec3::ZERO, DVec3::X * -x, DVec3::Z)).unwrap();
        }
        (world, last)
    }

    /// Alone it moves as it does beside a block far off, for whose sake its world looks for contacts; and a block of no group
    /// put in its way later is struck.
    #[test]
    fn a_machine_alone_looks_for_nothing_until_something_comes() {
        let ((mut alone, arm), (mut beside, same)) = (swinging(), swinging());
        let block = |x: f64, y: f64| {
            let at = Pose { position: DVec3::new(x, y, 0.0), ..Pose::IDENTITY };
            BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, at)
        };
        beside.add_body(&block(50.0, 0.0)).unwrap();
        for _ in 0..240 {
            alone.step();
            beside.step();
            assert_eq!(alone.pose(arm).unwrap(), beside.pose(same).unwrap());
        }
        assert!(alone.all_apart() && !beside.all_apart());
        // It swings to and fro under the hinge: a block at the bottom stops it.
        while alone.pose(arm).unwrap().position.x < 0.3 {
            alone.step();
        }
        alone.add_body(&block(0.0, -0.5)).unwrap();
        assert!(!alone.all_apart());
        for _ in 0..240 {
            alone.step();
            assert!(alone.pose(arm).unwrap().position.x > 0.05, "through the block");
        }
    }
    /// Parts of no group whose layers touch nothing look for nothing either, and move bit for bit as beside a block far off that may be
    /// touched; until one of them may touch again.
    #[test]
    fn parts_that_touch_nothing_look_for_nothing() {
        let shafts = || {
            let (mut world, arm) = swinging();
            for b in world.bodies().collect::<Vec<BodyId>>() {
                world.set_group(b, 0);
                world.set_contact_layers(b, ContactLayers::NONE);
            }
            (world, arm)
        };
        let ((mut alone, arm), (mut beside, same)) = (shafts(), shafts());
        let far = Pose { position: DVec3::X * 50.0, ..Pose::IDENTITY };
        beside.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, far)).unwrap();
        for _ in 0..240 {
            alone.step();
            beside.step();
            assert_eq!(alone.pose(arm).unwrap(), beside.pose(same).unwrap());
        }
        assert!(alone.all_apart() && !beside.all_apart());
        alone.set_contact_layers(arm, ContactLayers::DEFAULT);
        assert!(!alone.all_apart());
    }
}
