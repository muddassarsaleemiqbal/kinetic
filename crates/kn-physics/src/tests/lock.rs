//! Joints locked while nothing moves them (`world/lock.rs`; `lod-mechanical.md` §4.1 and §9, LOD-01).

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use super::{ground, joint_here};
use crate::{BodyDesc, BodyId, Drive, Effort, JointFriction, JointId, JointKind, JointMotion, LockError, Material};
use crate::{Pose, Settings, Shape, World};

/// The friction that holds each kind of joint of the crane, a third past what its boom's weight asks.
const TORQUE: f64 = 4e5;
const FORCE: f64 = 4e4;

/// A 29 t carrier with a slewing platform, a boom of five steel sections on a luffing hinge and four telescoping
/// sliders, two stowed outriggers and a cab door, every joint held by dry friction alone; its bodies, the slew
/// first after the carrier, and its joints, the slew first.
pub(super) struct Crane {
    pub(super) bodies: Vec<BodyId>,
    sizes: Vec<DVec3>,
    pub(super) joints: Vec<JointId>,
}

impl Crane {
    /// The crane on the ground's top (`y = 0`), every body carried at `v` and turning at `spin` about the origin.
    pub(super) fn new(w: &mut World, v: DVec3, spin: DVec3) -> Self {
        let mut crane = Self { bodies: Vec::new(), sizes: Vec::new(), joints: Vec::new() };
        let lean = DQuat::from_rotation_z(0.5);
        let along = lean * DVec3::X;
        let foot = DVec3::new(-1.0, 0.8, 0.0);
        let mut add = |size: DVec3, at: DVec3, q: DQuat| {
            let mut d = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::new(at, q));
            d.velocity = v + spin.cross(at);
            d.angular_velocity = spin;
            crane.bodies.push(w.add_body(&d).unwrap());
            crane.sizes.push(size);
        };
        add(DVec3::new(6.0, 0.25, 2.5), DVec3::new(0.0, 0.125, 0.0), DQuat::IDENTITY);
        add(DVec3::new(2.0, 0.2, 2.0), DVec3::new(-1.0, 0.45, 0.0), DQuat::IDENTITY);
        for k in 0..5 {
            add(DVec3::new(2.4, 0.2, 0.2), foot + along * (1.25 + 2.5 * f64::from(k)), lean);
        }
        for side in [-1.0, 1.0] {
            add(DVec3::new(0.2, 0.2, 1.0), DVec3::new(2.5, 0.4, side * 0.6), DQuat::IDENTITY);
        }
        add(DVec3::new(0.8, 1.0, 0.03), DVec3::new(-1.0, 1.2, 0.9), DQuat::IDENTITY);
        let hinge = JointKind::Hinge { limits: None };
        let slider = JointKind::Slider { limits: Some([Meters::new(-0.5), Meters::new(0.5)]) };
        let mut join = |kind, parent: usize, child: usize, at: DVec3, axis: DVec3| {
            let friction = JointFriction { torque: NewtonMeters::new(TORQUE), force: Newtons::new(FORCE) };
            let d = joint_here(w, kind, crane.bodies[parent], crane.bodies[child], at, axis).with_friction(friction);
            crane.joints.push(w.add_joint(crane.bodies[parent], crane.bodies[child], &d).unwrap());
        };
        join(hinge, 0, 1, DVec3::new(-1.0, 0.3, 0.0), DVec3::Y);
        join(hinge, 1, 2, foot, DVec3::Z);
        for k in 0..4 {
            join(slider, 2 + k, 3 + k, foot + along * (2.5 * (1.0 + f64::from(u32::try_from(k).unwrap()))), along);
        }
        join(slider, 0, 7, DVec3::new(2.5, 0.3, -0.6), DVec3::Z);
        join(slider, 0, 8, DVec3::new(2.5, 0.3, 0.6), DVec3::Z);
        join(hinge, 1, 9, DVec3::new(-1.4, 1.2, 0.9), DVec3::Y);
        crane
    }

    /// Locks every joint, each held by its friction.
    fn lock(&self, w: &mut World) {
        for &j in &self.joints {
            let hold = match w.joint_motion(j).unwrap() {
                JointMotion::Turning { .. } => Effort::Torque(NewtonMeters::new(TORQUE)),
                JointMotion::Sliding { .. } => Effort::Force(Newtons::new(FORCE)),
            };
            w.lock_joint(j, hold).unwrap();
        }
    }

    /// Its linear and angular momentum about the origin.
    fn momentum(&self, w: &World) -> (DVec3, DVec3) {
        let mut out = (DVec3::ZERO, DVec3::ZERO);
        for (&b, &size) in self.bodies.iter().zip(&self.sizes) {
            let (pose, (v, spin)) = (w.pose(b).unwrap(), w.velocity(b).unwrap());
            let m = Material::STEEL.density.value() * size.x * size.y * size.z;
            let sq = size * size;
            let i = DVec3::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (m / 12.0);
            let r = DMat3::from_quat(pose.rotation);
            out.0 += v * m;
            out.1 += r * (i * (r.transpose() * spin)) + pose.position.cross(v * m);
        }
        out
    }
}

/// LOD-01's momentum: a crane tumbling free in no gravity, its boom swinging and telescoping, keeps its linear and
/// angular momentum to 1e-12 as all nine joints lock, one at a time, and as they are unlocked again; its energy
/// falls by what the joints' rates held (an inelastic impact) at the lock and stays at the unlock, and once locked
/// it turns as one rigid body.
#[test]
fn locking_and_unlocking_keeps_the_machines_momentum() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let crane = Crane::new(&mut w, DVec3::new(2.0, 1.0, -3.0), DVec3::new(0.2, 0.5, -0.3));
    // The boom's tip and an outrigger struck, so that the joints move.
    for _ in 0..5 {
        let at = w.pose(crane.bodies[6]).unwrap().position;
        w.apply_force(crane.bodies[6], DVec3::new(-3e5, 4e5, 2e5), at);
        w.step();
    }
    let rate = |w: &World, j: JointId| match w.joint_motion(j).unwrap() {
        JointMotion::Turning { rate, .. } => rate.value().abs(),
        JointMotion::Sliding { rate, .. } => rate.value().abs(),
    };
    assert!(crane.joints.iter().map(|&j| rate(&w, j)).fold(0.0, f64::max) > 0.1, "nothing moves");
    let apart = |a: (DVec3, DVec3), b: (DVec3, DVec3)| {
        ((a.0 - b.0).length() / b.0.length()).max((a.1 - b.1).length() / b.1.length())
    };
    let (before, energy) = (crane.momentum(&w), w.kinetic_energy().value());
    crane.lock(&mut w);
    let (locked, left) = (crane.momentum(&w), w.kinetic_energy().value());
    assert!(apart(locked, before) < 1e-12, "locking moved {:.1e}", apart(locked, before));
    assert!(left < energy && left > 0.9 * energy, "{energy} J, then {left} J");
    let spin = w.velocity(crane.bodies[0]).unwrap().1;
    let odd = crane.bodies.iter().map(|&b| (w.velocity(b).unwrap().1 - spin).length()).fold(0.0, f64::max);
    assert!(odd < 1e-12, "a part turns {odd:.1e} rad/s apart");
    for &j in &crane.joints {
        assert!(w.unlock_joint(j) && !w.is_locked(j) && rate(&w, j) == 0.0);
    }
    assert!(apart(crane.momentum(&w), locked) < 1e-12);
    assert!((w.kinetic_energy().value() / left - 1.0).abs() < 1e-12);
}

/// LOD-01's reaction: the crane free in no gravity, its carrier struck at its end by a 50 kN side pulse for a fifth
/// of a second, which throws and turns it. Its joints locked, the load at the slew ring in the first step is the hand
/// calculation's for the machine as one rigid body (Newton and Euler: `a = F / M` with 40.3 t, `I α = (p − c) × F`,
/// and the 10.24 t upper works moved with it), 4,518 N and 45,955 N·m, within 0.1 %; from the second step on it is
/// the unlocked twin's within 0.5 % at every step, and no joint lets go. The twin's own first step reads 5 % high:
/// its friction rows start from nothing.
///
/// Standing on the ground the locked crane keeps its slew's 203 kN·m within 0.1 % too, but for the lock's own steps:
/// its contacts' give goes by the mass that rests on them, one mass now in place of ten, and the moment is 1 % off
/// for a step.
#[test]
fn a_locked_crane_loads_its_slew_as_an_unlocked_one() {
    let run = |locked: bool| {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let crane = Crane::new(&mut w, DVec3::ZERO, DVec3::ZERO);
        w.step();
        if locked {
            crane.lock(&mut w);
        }
        let mut loads = Vec::new();
        for _ in 0..48 {
            let end = w.pose(crane.bodies[0]).unwrap().transform_point(DVec3::X * 3.0);
            w.apply_force(crane.bodies[0], DVec3::Z * 5e4, end);
            w.step();
            loads.push(w.joint_load(crane.joints[0]).unwrap());
        }
        assert_eq!(w.locked_joints().count(), if locked { 9 } else { 0 });
        assert_eq!(w.moving_parts(), if locked { (1, 0) } else { (10, 9) });
        loads
    };
    let (free, locked) = (run(false), run(true));
    // The joint's frame has its x axis up and its y axis backward.
    let (force, moment) = (DVec3::new(171.97, 138.09, 4512.78), DVec3::new(-41653.78, -19411.89, 97.64));
    let first = locked[0];
    assert!((first.force - force).length() < 0.001 * force.length(), "{} against {force} N", first.force);
    assert!((first.moment - moment).length() < 0.001 * moment.length(), "{} against {moment} N·m", first.moment);
    for (a, b) in free.iter().zip(&locked).skip(1) {
        assert!((a.force - b.force).length() < 0.005 * a.force.length(), "{} against {} N", b.force, a.force);
        assert!((a.moment - b.moment).length() < 0.005 * a.moment.length(), "{} against {} N·m", b.moment, a.moment);
    }

    let mut w = World::default();
    ground(&mut w);
    let crane = Crane::new(&mut w, DVec3::ZERO, DVec3::ZERO);
    for _ in 0..120 {
        w.step();
    }
    let moment = |w: &World| w.joint_load(crane.joints[0]).unwrap().moment;
    let stood = moment(&w);
    crane.lock(&mut w);
    for k in 0..60 {
        w.step();
        let off = (moment(&w) - stood).length() / stood.length();
        assert!(off < if k < 3 { 0.015 } else { 0.001 }, "{off} at step {k}");
    }
}

/// A 2 m, 100 kg-class arm level on a hinge to a post, held by friction: the effort holding it is its weight's
/// moment, `m g L / 2`; locked, it stays while a push down at its tip keeps that under 95 % of its hold, and in the
/// step after the push passes it the joint is free, its friction holding or slipping from there on as a twin's that
/// was never locked: the two arms fall together. A new drive unlocks a joint at once, and a joint standing on its
/// stop is held by it whatever pushes into it.
#[test]
fn a_locked_joint_lets_go_when_its_hold_is_passed() {
    let arm = |friction: f64, limits: Option<[Radians; 2]>| {
        let mut w = World::default();
        let post = Pose::new(DVec3::new(0.0, 3.0, 0.0), DQuat::IDENTITY);
        let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, post)).unwrap();
        let at = Pose::new(DVec3::new(1.0, 3.0, 0.3), DQuat::IDENTITY);
        let shape = Shape::cuboid(DVec3::new(2.0, 0.08, 0.08));
        let arm = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, at)).unwrap();
        let torque = NewtonMeters::new(friction);
        let d = joint_here(&w, JointKind::Hinge { limits }, post, arm, DVec3::new(0.0, 3.0, 0.3), DVec3::Z)
            .with_friction(JointFriction { torque, force: Newtons::ZERO });
        let hinge = w.add_joint(post, arm, &d).unwrap();
        for _ in 0..60 {
            w.step();
        }
        (w, arm, hinge)
    };
    let torque = |t: f64| Effort::Torque(NewtonMeters::new(t));
    let weight = Material::STEEL.density.value() * 2.0 * 0.08 * 0.08 * 9.806_65;
    let hold = 1.5 * weight;
    let holding = |w: &World, j| match w.holding_effort(j).unwrap() {
        Effort::Torque(t) => t.value(),
        Effort::Force(_) => f64::NAN,
    };
    let (mut w, bar, hinge) = arm(hold, None);
    let (mut twin, twin_bar, twin_hinge) = (w.clone(), bar, hinge);
    assert!((holding(&w, hinge) / weight - 1.0).abs() < 1e-3, "{} against {weight} N·m", holding(&w, hinge));
    assert_eq!(w.lock_joint(hinge, Effort::Force(Newtons::new(hold))), Err(LockError::BadHold));
    w.lock_joint(hinge, torque(hold)).unwrap();
    assert_eq!(w.lock_joint(hinge, torque(hold)), Err(LockError::Locked));
    let push = |w: &mut World, bar, share: f64| {
        let tip = w.pose(bar).unwrap().transform_point(DVec3::new(1.0, 0.0, 0.0));
        w.apply_force(bar, DVec3::new(0.0, -share * weight / 2.0, 0.0), tip);
        w.step();
    };
    // Its weight and the push ask 1.4 of the 1.5 it holds: 93 %.
    for _ in 0..30 {
        push(&mut w, bar, 0.4);
        push(&mut twin, twin_bar, 0.4);
        assert!(w.is_locked(hinge));
    }
    assert!((holding(&w, hinge) / weight - 1.4).abs() < 1e-3, "{}", holding(&w, hinge) / weight);
    for k in 0..60 {
        push(&mut w, bar, 1.0);
        push(&mut twin, twin_bar, 1.0);
        assert_eq!(w.is_locked(hinge), k == 0, "at step {k}");
    }
    let angle = |w: &World, j| match w.joint_motion(j).unwrap() {
        JointMotion::Turning { angle, .. } => angle.value(),
        JointMotion::Sliding { .. } => f64::NAN,
    };
    let (a, b) = (angle(&w, hinge), angle(&twin, twin_hinge));
    assert!(b < -0.05 && (a / b - 1.0).abs() < 0.05, "{a} against {b} rad");

    let (mut w, bar, hinge) = arm(0.0, Some([Radians::ZERO, Radians::new(1.0)]));
    w.lock_joint(hinge, torque(0.0)).unwrap();
    for _ in 0..30 {
        push(&mut w, bar, 5.0);
    }
    assert!(w.is_locked(hinge), "its stop holds it");
    let drive = Drive::Torque { torque: NewtonMeters::new(2.0 * weight), damping: Default::default() };
    w.set_joint_drive(hinge, drive);
    assert!(!w.is_locked(hinge));
    for _ in 0..60 {
        w.step();
    }
    assert!(angle(&w, hinge) > 0.1, "driven up to {}", angle(&w, hinge));
}
