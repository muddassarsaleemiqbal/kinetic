//! Scene G: a welded steel structure of about 2,000 members, loaded until it breaks in a cascade.
//!
//! A mast of 20 steel boxes (0.4 m square, 1 m tall) carries, at each of its 20 levels, four cantilever arms of 24
//! members (0.25 m long, 80 mm square), every joint a weld that holds a member: the mast's welds 0.4 m square, the
//! arms' 50 mm square, steel (ultimate 400 MPa), breaking where the solver's own joint load passes it by von Mises'
//! criterion (`kn-structure`). From each arm's tip hangs a steel bucket on a 12 mm wire rope ([`ROPE`] long, clear of
//! the arm a level below), into which concrete is poured from 1 s at the arm's own seeded rate (50 to 250 N/s) until
//! it is full: welds start to fail near the arms' roots within seconds, and the falling arms, buckets and all, strike
//! those below. A bucket that reaches the ground rests on it and its rope goes slack. (The load was once a force on
//! each tip growing for good, and then one cut off below a height: neither a real load, and the first pressed a
//! fallen tip into the ground with up to 5.8 kN; `docs/decisions.md`, §25 and §26.) The world steps at the core's
//! default, 240 Hz with one substep, four steps a frame (60 Hz with four substeps until round 12). Scale `k` sets `k`
//! masts side by side.

use kn_math::DVec3;
use kn_physics::{
    Anchor, BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Member, Pose, RopeDesc, Section, Shape,
    World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Newtons, Seconds};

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
/// The rope from each tip to its bucket's top, m, and the bucket's width and height: its bottom hangs 0.1 m clear of
/// the arm a level (1 m) below.
const ROPE: f64 = 0.25;
const BUCKET: [f64; 2] = [0.4, 0.6];
/// The empty bucket: its sides and bottom of 4 mm steel sheet, kg.
const EMPTY: f64 = (BUCKET[0] * BUCKET[0] + 4.0 * BUCKET[0] * BUCKET[1]) * 0.004 * 7850.0;
/// Fresh concrete, kg/m³ (normal-weight concrete, EN 206: about 2,400).
const CONCRETE: f64 = 2400.0;
/// A 12 mm wire rope's `E A`: about 58 % of its circle steel at a rope modulus of about 100 GPa (Feyrer, *Wire
/// Ropes*, 2nd ed., 2015), N.
const ROPE_EA: f64 = 0.58 * core::f64::consts::PI * 0.006 * 0.006 * 1.0e11;

/// The structure as a part: each bucket and how fast concrete is poured into it (N/s of its weight).
struct Collapse {
    buckets: Vec<(BodyId, f64)>,
    welds: Vec<kn_physics::JointId>,
    members: usize,
}

/// A bucket's mass properties holding `fill` kg of concrete: the inertia of a solid of its outline and mass (its
/// centre of mass's rise as it fills, under a third of its height, is not followed).
fn bucket_mass(fill: f64) -> MassProperties {
    let m = EMPTY + fill;
    let [w, h] = BUCKET;
    let side = m * (w * w + h * h) / 12.0;
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [
            KilogramMetersSquared::new(side),
            KilogramMetersSquared::new(m * 2.0 * w * w / 12.0),
            KilogramMetersSquared::new(side),
        ],
        volume: CubicMeters::new(w * w * h),
    }
}

/// A bucket hung from arm tip `tip` (its free end at world `end`) on its rope, poured at `rate` N/s.
fn hang(world: &mut World, tip: BodyId, end: DVec3, rate: f64, out: &mut Collapse) -> Option<()> {
    let [w, h] = BUCKET;
    let centre = end - DVec3::Y * (ROPE + h / 2.0);
    let desc = BodyDesc::dynamic(cuboid(w, h, w), Material::STEEL, Pose::at(centre)).with_mass(bucket_mass(0.0));
    let bucket = world.add_body(&desc).ok()?;
    let local = world.pose(tip)?.inverse().transform_point(end);
    let g = world.settings().g().value();
    let rope = RopeDesc {
        start: (tip, Anchor::Point(local)),
        sheaves: Vec::new(),
        end: (bucket, DVec3::Y * (h / 2.0)),
        diameter: Meters::new(0.012),
        stiffness: Newtons::new(ROPE_EA),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(EMPTY * g),
    };
    world.add_rope(&rope).ok()?;
    out.buckets.push((bucket, rate));
    Some(())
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
            let end = root + dir * (PITCH * f64::from(MEMBERS) - 0.01);
            hang(world, prev, end, rng.range(50.0, 250.0), out)?;
        }
    }
    Some(())
}

impl Part for Collapse {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        let pouring = kn_math::det::max(t - 1.0, 0.0);
        if pouring <= 0.0 {
            return false;
        }
        let g = stage.world.settings().g().value();
        let [w, h] = BUCKET;
        let full = CONCRETE * w * w * h;
        for &(bucket, rate) in &self.buckets {
            // Poured until full: a full bucket's mass is left alone.
            let before = rate / g * (pouring - stage.dt);
            if before < full {
                stage.world.set_mass(bucket, bucket_mass(kn_math::det::min(rate / g * pouring, full)));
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
    // SPIKE: `KN_SWEEPS=n` caps the relaxing sweeps; `KN_HZ=120` steps at 120 Hz with two substeps, two a frame.
    let env = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<usize>().ok());
    let mut settings = kn_physics::Settings::default();
    if let Some(n) = env("KN_SWEEPS") {
        settings.contact_sweeps = n;
    }
    let mut per_frame: u32 = 4;
    if env("KN_HZ") == Some(120) {
        settings.step = Seconds::new(1.0 / 120.0);
        settings.substeps = 2;
        per_frame = 2;
    }
    let mut world = World::new(settings);
    // The ground is within every real-world range: nothing to refuse.
    let _ = world.add_body(&BodyDesc::fixed(
        cuboid(400.0, 1.0, 400.0),
        Material::CONCRETE,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ));
    let mut rng = Rng::new(seed ^ 0x6060);
    let mut part = Collapse { buckets: Vec::new(), welds: Vec::new(), members: 0 };
    for n in 0..k.max(1) {
        // A missing mast leaves the scene smaller; the bench reports its size.
        let _ = mast(&mut world, &mut rng, f64::from(n) * 16.0, &mut part);
    }
    Composite::new(Stage::new(world), vec![Box::new(part)], per_frame)
}
