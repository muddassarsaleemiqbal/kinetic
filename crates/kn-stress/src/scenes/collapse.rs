//! Scene G: a welded steel structure of about 2,000 members, loaded until it breaks in a cascade.
//!
//! A mast of 20 steel boxes (0.4 m square, 1 m tall) carries, at each of its 20 levels, four cantilever arms of 24
//! members (0.25 m long, 80 mm square), every joint a weld that holds a member: the mast's welds 0.4 m square, the
//! arms' 50 mm square, steel (ultimate 400 MPa), breaking where the solver's own joint load passes it by von Mises'
//! criterion (`kn-structure`). From each arm's tip hangs a bucket on a rope, [`ROPE`] long, filling with water from
//! 1 s at its own seeded rate (50 to 250 N/s), so welds start to fail near the arms' roots within seconds and the
//! falling arms strike those below. A bucket that reaches the ground rests on it and no longer pulls its tip. (The
//! pull once grew without end, pressing each fallen tip into the ground with up to 5.8 kN, fifty times its arm
//! piece's weight: the pile under it never came to rest, `docs/decisions.md`, §25.) The world steps at 60 Hz with four
//! substeps. Scale `k` sets `k` masts side by side.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Member, Pose, Section, Shape, World};
use kn_units::Meters;

use crate::Stage;
use crate::composite::{Composite, Part};
use crate::rig::cuboid;
use crate::rng::Rng;

/// Mast levels, arms a level and members an arm.
const LEVELS: u32 = 20;
const ARMS: [DVec3; 4] = [DVec3::X, DVec3::NEG_X, DVec3::Z, DVec3::NEG_Z];
const MEMBERS: u32 = 24;
/// An arm member's length and depth, and its welds' section, m.
const PITCH: f64 = 0.25;
const DEPTH: f64 = 0.08;
const WELD: f64 = 0.05;
/// The rope and bucket below each tip, m: the bucket rests on the ground once its tip is lower than this.
const ROPE: f64 = 1.0;

/// The structure as a part: each arm's tip and how fast its load grows (N/s).
struct Collapse {
    tips: Vec<(BodyId, f64)>,
    welds: Vec<kn_physics::JointId>,
    members: usize,
}

/// A weld at world point `at` between two bodies, holding a square member of side `side`, its long axis `axis`.
fn weld(
    world: &mut World,
    parent: BodyId,
    child: BodyId,
    at: DVec3,
    axis: DVec3,
    side: f64,
) -> Option<kn_physics::JointId> {
    let (pp, pc) = (world.pose(parent)?, world.pose(child)?);
    let frame = kn_math::DQuat::from_rotation_arc(DVec3::X, axis);
    let mut desc = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(at);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(at);
    desc.frame_child = pc.rotation.inverse() * frame;
    let section = Section::Rectangle { y: Meters::new(side), z: Meters::new(side) };
    let desc = desc.with_member(Member { section, material: Material::STEEL });
    world.add_joint(parent, child, &desc).ok()
}

/// One mast at `x` with its arms.
fn mast(world: &mut World, rng: &mut Rng, x: f64, out: &mut Collapse) -> Option<()> {
    let base = world
        .add_body(&BodyDesc::fixed(cuboid(1.0, 0.5, 1.0), Material::CONCRETE, Pose::at(DVec3::new(x, 0.25, 0.0))))
        .ok()?;
    let mut below = base;
    for level in 0..LEVELS {
        let y = 0.5 + f64::from(level);
        let seg = world
            .add_body(&BodyDesc::dynamic(cuboid(0.4, 1.0, 0.4), Material::STEEL, Pose::at(DVec3::new(x, y + 0.5, 0.0))))
            .ok()?;
        out.welds.push(weld(world, below, seg, DVec3::new(x, y, 0.0), DVec3::Y, 0.4)?);
        out.members += 1;
        below = seg;
        for dir in ARMS {
            let mut prev = seg;
            let root = DVec3::new(x, y + 0.7, 0.0) + dir * 0.2;
            for m in 0..MEMBERS {
                let start = root + dir * (PITCH * f64::from(m));
                let shape = Shape::cuboid(DVec3::new(PITCH - 0.01, DEPTH, DEPTH));
                let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, dir);
                let member = world
                    .add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(start + dir * (PITCH / 2.0), turn)))
                    .ok()?;
                out.welds.push(weld(world, prev, member, start, dir, WELD)?);
                out.members += 1;
                prev = member;
            }
            out.tips.push((prev, rng.range(50.0, 250.0)));
        }
    }
    Some(())
}

impl Part for Collapse {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        let grow = kn_math::det::max(t - 1.0, 0.0);
        if grow <= 0.0 {
            return false;
        }
        for &(tip, rate) in &self.tips {
            if let Some(p) = stage.world.pose(tip).filter(|p| p.position.y > ROPE) {
                stage.world.apply_force(tip, DVec3::new(0.0, -rate * grow, 0.0), p.position);
            }
        }
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (self.members, self.welds.len(), 0, 0)
    }

    fn status(&self, stage: &Stage) -> String {
        let broken = self.welds.iter().filter(|&&j| stage.world.is_broken(j)).count();
        format!("{broken} of {} welds broken", self.welds.len())
    }
}

/// Scene G at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut world = World::default();
    // The ground is within every real-world range: nothing to refuse.
    let _ = world.add_body(&BodyDesc::fixed(
        cuboid(400.0, 1.0, 400.0),
        Material::CONCRETE,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ));
    let mut rng = Rng::new(seed ^ 0x6060);
    let mut part = Collapse { tips: Vec::new(), welds: Vec::new(), members: 0 };
    for n in 0..k.max(1) {
        // A missing mast leaves the scene smaller; the bench reports its size.
        let _ = mast(&mut world, &mut rng, f64::from(n) * 16.0, &mut part);
    }
    let dt = world.settings().step.value();
    Composite::new(Stage::new(world, dt), vec![Box::new(part)], 1)
}
