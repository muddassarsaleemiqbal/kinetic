//! Jointed structures: a rope bridge, a hinged door, a pendulum, a loaded boom and a beam that breaks (and the
//! cantilever that `failure` loads until it breaks).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointFriction, JointKind, Material, Member, Pose, Section, Shape};
use kn_units::{Meters, NewtonMeters, Radians};

use crate::look::Look;
use crate::sim::Lab;

/// A fixed body (a post, a wall); none if the core refuses it.
fn post(lab: &mut Lab, size: DVec3, material: Material, at: DVec3) -> Option<BodyId> {
    lab.add(BodyDesc::fixed(Shape::cuboid(size), material, Pose::at(at)), Look::Plain)
}

/// Fourteen wooden planks hinged edge to edge between two posts 6.5 m apart, with half a metre of slack so the
/// deck hangs in a sag; the last hinge closes the loop.
pub(super) fn bridge(lab: &mut Lab, at: DVec3) {
    const PLANKS: u32 = 14;
    const PITCH: f64 = 0.5;
    let span = 6.5;
    let Some(left) = post(lab, DVec3::new(0.5, 2.0, 1.6), Material::CONCRETE, at + DVec3::new(-3.5, 1.0, 0.0)) else {
        return;
    };
    let Some(right) = post(lab, DVec3::new(0.5, 2.0, 1.6), Material::CONCRETE, at + DVec3::new(3.5, 1.0, 0.0)) else {
        return;
    };
    // Each plank leans by φ_i = −a + 2a (i + ½)/N; find the a that makes the planks span the gap.
    let angle = |a: f64, i: u32| -a + 2.0 * a * (f64::from(i) + 0.5) / f64::from(PLANKS);
    let reach = |a: f64| (0..PLANKS).map(|i| PITCH * angle(a, i).cos()).sum::<f64>();
    let (mut lo, mut hi) = (0.0, 1.5);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if reach(mid) > span { lo = mid } else { hi = mid }
    }
    let a = 0.5 * (lo + hi);
    let start = at + DVec3::new(-span / 2.0, 1.975, 0.0);
    let mut point = start;
    let mut prev = (left, start - (at + DVec3::new(-3.5, 1.0, 0.0)));
    let plank = Shape::cuboid(DVec3::new(0.45, 0.05, 1.2));
    for i in 0..PLANKS {
        let phi = angle(a, i);
        let next = point + DVec3::new(phi.cos(), phi.sin(), 0.0) * PITCH;
        let pose = Pose::new((point + next) * 0.5, DQuat::from_rotation_z(phi));
        let Some(body) = lab.add(BodyDesc::dynamic(plank, Material::WOOD, pose), Look::Plain) else { return };
        let joint =
            JointDesc::new(JointKind::Hinge { limits: None }, prev.1, DVec3::new(-PITCH / 2.0, 0.0, 0.0), DVec3::Z);
        if lab.world.add_joint(prev.0, body, &joint).is_err() {
            return;
        }
        prev = (body, DVec3::new(PITCH / 2.0, 0.0, 0.0));
        point = next;
    }
    let end = point - (at + DVec3::new(3.5, 1.0, 0.0));
    let _ =
        lab.world.add_joint(prev.0, right, &JointDesc::new(JointKind::Hinge { limits: None }, prev.1, end, DVec3::Z));
}

/// A 0.9 × 2 m wooden door on a hinge at its edge, opening ±100°, with a little friction in the hinge.
pub(super) fn door(lab: &mut Lab, at: DVec3) {
    let Some(frame) = post(lab, DVec3::new(0.1, 2.2, 0.1), Material::STEEL, at + DVec3::new(-0.5, 1.1, 0.0)) else {
        return;
    };
    let pose = Pose::at(at + DVec3::new(0.01, 1.06, 0.0));
    let Some(leaf) =
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.9, 2.0, 0.04)), Material::WOOD, pose), Look::Plain)
    else {
        return;
    };
    let open = Radians::new(100_f64.to_radians());
    let hinge = JointDesc::new(
        JointKind::Hinge { limits: Some([-open, open]) },
        DVec3::new(0.06, -0.04, 0.0),
        DVec3::new(-0.45, 0.0, 0.0),
        DVec3::Y,
    )
    .with_friction(JointFriction { torque: NewtonMeters::new(2.0), ..JointFriction::default() });
    let _ = lab.world.add_joint(frame, leaf, &hinge);
}

/// A 1.5 m aluminium rod with a 0.12 m steel bob, hinged to a pivot and let go from 45°.
pub(super) fn pendulum(lab: &mut Lab, at: DVec3) {
    let pivot_at = at + DVec3::new(0.0, 3.4, 0.0);
    let Some(pivot) = post(lab, DVec3::splat(0.2), Material::STEEL, pivot_at) else { return };
    let tilt = DQuat::from_rotation_z(45_f64.to_radians());
    let rod_at = pivot_at + tilt * DVec3::new(0.0, -0.85, 0.0);
    let Some(rod) = lab.add(
        BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.04, 1.5, 0.04)), Material::ALUMINIUM, Pose::new(rod_at, tilt)),
        Look::Plain,
    ) else {
        return;
    };
    let bob_at = pivot_at + tilt * DVec3::new(0.0, -1.72, 0.0);
    let ball = Shape::Sphere { radius: Meters::new(0.12) };
    let Some(bob) = lab.add(BodyDesc::dynamic(ball, Material::STEEL, Pose::new(bob_at, tilt)), Look::Plain) else {
        return;
    };
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::new(0.0, 0.85, 0.0), DVec3::Z);
    let _ = lab.world.add_joint(pivot, rod, &hinge);
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, -0.75, 0.0), DVec3::new(0.0, 0.12, 0.0), DVec3::Z);
    let _ = lab.world.add_joint(rod, bob, &weld);
}

/// A cantilever beam welded to a post, with a block welded to its tip; its root joint holds the beam as a member,
/// so the solver reports its stress.
pub(super) struct Cantilever {
    /// Its length, m.
    pub(super) length: f64,
    /// Its section's width and depth, m.
    pub(super) section: [f64; 2],
    /// What it is made of.
    pub(super) material: Material,
    /// The side of the steel block welded to its tip, m.
    pub(super) tip: f64,
}

impl Cantilever {
    /// Builds it at `at`; returns the root joint, the beam and the beam's tip in the world.
    pub(super) fn build(&self, lab: &mut Lab, at: DVec3) -> Option<(kn_physics::JointId, BodyId, DVec3)> {
        let height = 2.6;
        let wall = post(lab, DVec3::new(0.6, height + 0.4, 0.6), Material::CONCRETE, at + DVec3::new(0.0, 1.5, 0.0))?;
        let [w, h] = self.section;
        let centre = at + DVec3::new(0.3 + self.length / 2.0, height, 0.0);
        let shape = Shape::cuboid(DVec3::new(self.length, h, w));
        let beam = lab.add(BodyDesc::dynamic(shape, self.material, Pose::at(centre)), Look::Plain)?;
        let section = Section::Rectangle { y: Meters::new(h), z: Meters::new(w) };
        let root = JointDesc::new(
            JointKind::Fixed,
            DVec3::new(0.3, height - 1.5, 0.0),
            DVec3::new(-self.length / 2.0, 0.0, 0.0),
            DVec3::X,
        )
        .with_member(Member { section, material: self.material });
        let root = lab.world.add_joint(wall, beam, &root).ok()?;
        let tip_at = centre + DVec3::new(self.length / 2.0, 0.0, 0.0);
        let block = lab.add(
            BodyDesc::dynamic(Shape::cuboid(DVec3::splat(self.tip)), Material::STEEL, Pose::at(tip_at)),
            Look::Plain,
        )?;
        let weld = JointDesc::new(JointKind::Fixed, DVec3::new(self.length / 2.0, 0.0, 0.0), DVec3::ZERO, DVec3::X);
        lab.world.add_joint(beam, block, &weld).ok()?;
        Some((root, beam, tip_at))
    }
}

/// A 3 m steel beam, 150 mm deep and 100 mm wide, carrying a 0.4 m steel block (502 kg) at its tip: about
/// 53 MPa at the root by M c / I.
pub(super) fn boom(lab: &mut Lab, at: DVec3) {
    let beam = Cantilever { length: 3.0, section: [0.1, 0.15], material: Material::STEEL, tip: 0.4 };
    if let Some((root, _, _)) = beam.build(lab, at) {
        lab.readouts.booms.push(root);
    }
}

/// A 2.5 m pine beam, 100 mm deep and 50 mm wide, holding a 0.2 m steel block (about 19 MPa at the root, 70 MPa
/// breaks it), and a 0.25 m steel ball (514 kg) dropped onto its tip from four metres.
pub(super) fn breaking(lab: &mut Lab, at: DVec3) {
    let beam = Cantilever { length: 2.5, section: [0.05, 0.1], material: Material::WOOD, tip: 0.2 };
    if let Some((root, _, tip)) = beam.build(lab, at) {
        lab.readouts.breakers.push(root);
        let ball = Shape::Sphere { radius: Meters::new(0.25) };
        lab.add(BodyDesc::dynamic(ball, Material::STEEL, Pose::at(tip + DVec3::new(0.0, 4.0, 0.0))), Look::Plain);
    }
}
