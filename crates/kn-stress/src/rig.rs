//! A small builder over the world: bodies placed in world coordinates, joints given by a world point and axis, and a
//! machine's collision group.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Shape, World};
use kn_units::Meters;

/// Builds into a world.
pub struct Rig<'a> {
    /// The world.
    pub world: &'a mut World,
    /// The group new structural bodies join (0: none).
    pub group: u32,
    /// Joints made, and how many of them close a loop.
    pub joints: usize,
    /// Loop-closing joints made.
    pub loops: usize,
    /// The velocity its new structural bodies start with, m/s.
    pub going: DVec3,
}

/// A box of full size `x`, `y`, `z`.
#[must_use]
pub fn cuboid(x: f64, y: f64, z: f64) -> Shape {
    Shape::cuboid(DVec3::new(x, y, z))
}

/// A cylinder along its x axis.
#[must_use]
pub fn cylinder(radius: f64, length: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(length / 2.0), radius: Meters::new(radius) }
}

/// A capsule along its x axis, `length` between its caps' centres.
#[must_use]
pub fn capsule(radius: f64, length: f64) -> Shape {
    Shape::Capsule { half_length: Meters::new(length / 2.0), radius: Meters::new(radius) }
}

/// The rotation taking x to `dir`.
#[must_use]
pub fn along(dir: DVec3) -> DQuat {
    DQuat::from_rotation_arc(DVec3::X, dir.normalize_or(DVec3::X))
}

impl<'a> Rig<'a> {
    /// A builder in `group`.
    pub fn new(world: &'a mut World, group: u32) -> Self {
        Self { world, group, joints: 0, loops: 0, going: DVec3::ZERO }
    }

    /// A dynamic body in the rig's group; none if the core refuses it (outside `kn_physics::limits`).
    pub fn part(&mut self, shape: Shape, material: Material, at: DVec3, turn: DQuat) -> Option<BodyId> {
        let desc = BodyDesc { velocity: self.going, ..BodyDesc::dynamic(shape, material, Pose::new(at, turn)) };
        let id = self.world.add_body(&desc).ok()?;
        self.world.set_group(id, self.group);
        Some(id)
    }

    /// A dynamic body in no group: it touches the rig's parts (a rope link, a load). None if refused.
    pub fn loose(&mut self, shape: Shape, material: Material, at: DVec3, turn: DQuat) -> Option<BodyId> {
        self.world.add_body(&BodyDesc::dynamic(shape, material, Pose::new(at, turn))).ok()
    }

    /// A joint's description at world point `at` with its x axis along world `axis`, from the bodies' poses now.
    #[must_use]
    pub fn desc(&self, kind: JointKind, parent: BodyId, child: BodyId, at: DVec3, axis: DVec3) -> Option<JointDesc> {
        let (pp, pc) = (self.world.pose(parent)?, self.world.pose(child)?);
        let frame = along(axis);
        let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        desc.anchor_parent = pp.inverse().transform_point(at);
        desc.frame_parent = pp.rotation.inverse() * frame;
        desc.anchor_child = pc.inverse().transform_point(at);
        desc.frame_child = pc.rotation.inverse() * frame;
        Some(desc)
    }

    /// Adds a joint from its description; counts it, and whether it closed a loop.
    pub fn add(&mut self, parent: BodyId, child: BodyId, desc: &JointDesc) -> Option<JointId> {
        let id = self.world.add_joint(parent, child, desc).ok()?;
        self.joints += 1;
        if self.world.is_loop(id) {
            self.loops += 1;
        }
        Some(id)
    }

    /// A joint at world point `at` along world `axis`.
    pub fn joint(&mut self, kind: JointKind, parent: BodyId, child: BodyId, at: DVec3, axis: DVec3) -> Option<JointId> {
        let desc = self.desc(kind, parent, child, at, axis)?;
        self.add(parent, child, &desc)
    }
}
