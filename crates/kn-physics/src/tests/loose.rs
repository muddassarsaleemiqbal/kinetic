//! Joints with play (`world/loosened.rs`, `kn-constraint` `loose.rs`; plan 1.25): each against a hand calculation of a
//! pin free within its clearance and stopped, without rebound, at its bush's wall.

use kn_math::DVec3;
use kn_units::{Meters, NewtonMeters, Newtons};

use super::joint_here;
use crate::{
    BodyDesc, BodyId, Effort, JointFriction, JointId, JointKind, JointMotion, Material, Pose, Settings, Shape, World,
};

const G: f64 = 9.806_65;

fn cube(w: &mut World, side: f64, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).unwrap()
}

/// A steel cube (0.2 m, 62.8 kg) hung by its centre on a pin along `z` in a fixed post, or a ball, 2 mm loose.
fn hung(gravity: DVec3, kind: JointKind) -> (World, BodyId, JointId, f64) {
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let lump = cube(&mut w, 0.2, DVec3::ZERO);
    let desc = joint_here(&w, kind, post, lump, DVec3::ZERO, DVec3::Z);
    let pin = w.add_joint(post, lump, &desc).unwrap();
    assert!(w.set_joint_clearance(pin, Meters::new(2e-3)));
    (w, lump, pin, 0.2_f64.powi(3) * 7850.0)
}

/// A pin 2 mm loose, or a ball, falls its clearance and rests on the wall, the joint's load the weight it carries; its
/// anchors stand open by the clearance and no more.
#[test]
fn a_loose_joint_rests_its_clearance_down() {
    for kind in [JointKind::Hinge { limits: None }, JointKind::Ball] {
        let (mut w, lump, pin, mass) = hung(DVec3::NEG_Y * G, kind);
        for _ in 0..240 {
            w.step();
        }
        let at = w.pose(lump).unwrap().position;
        assert!((at - DVec3::NEG_Y * 2e-3).length() < 1e-9, "{kind:?}: {at}");
        let held = w.joint_load(pin).unwrap().force.length();
        assert!((held / (mass * G) - 1.0).abs() < 1e-6, "{kind:?}: {held} N");
        assert!(w.worst_loop_gap().unwrap().1.value() < 1e-9 && w.faults() == 0);
    }
}

/// The knock: in no gravity the lump is pressed on one wall by 500 N, and the push reversed. It crosses the 4 mm between
/// the walls in `t = √(2 · 2c · m / F)` = 31.7 ms, nothing on the pin meanwhile, and strikes at `v = F t / m`; the
/// wall takes its momentum `m v` within a step, and then the push.
#[test]
fn a_reversed_load_crosses_the_play_and_knocks() {
    let (mut w, lump, pin, mass) = hung(DVec3::ZERO, JointKind::Hinge { limits: None });
    let force = Newtons::new(500.0).value();
    let push = |w: &mut World, f: f64| {
        let at = w.pose(lump).unwrap().position;
        w.apply_force(lump, DVec3::X * f, at);
        w.step();
    };
    for _ in 0..120 {
        push(&mut w, -force);
    }
    assert!((w.pose(lump).unwrap().position.x + 2e-3).abs() < 1e-9);
    let step = w.settings().step.value();
    let cross = (2.0 * 4e-3 * mass / force).sqrt();
    let (mut loads, mut struck) = (Vec::new(), None);
    for k in 1..=60 {
        let before = w.velocity(lump).unwrap().0.x;
        push(&mut w, force);
        let load = w.joint_load(pin).unwrap().force.length();
        if load > 1.0 && struck.is_none() {
            struck = Some((f64::from(k) * step, before));
        }
        loads.push(load);
    }
    let (at, speed) = struck.unwrap();
    assert!((at - cross).abs() < 1.5 * step, "struck at {at} s, {cross} by hand");
    let hand = force * cross / mass;
    assert!((speed / hand - 1.0).abs() < 1.5 * step / cross, "at {speed} m/s, {hand} by hand");
    // The step it strikes in: the momentum it has, and the push that goes on.
    let peak = loads.iter().copied().fold(0.0, f64::max);
    let blow = mass * speed / step + force;
    assert!((peak / blow - 1.0).abs() < 0.15, "{peak} N, {blow} by hand");
    assert!((loads[59] / force - 1.0).abs() < 1e-6 && (w.pose(lump).unwrap().position.x - 2e-3).abs() < 1e-9);
}

/// Two cubes tumbling in space on a pin `clearance` loose, a third on a ball from the second, 4 s of it: the share of
/// their angular momentum it moved, and the farthest it stood through its wall. Their momentum stays, and their energy
/// falls but for the 2.3e-6 of it a step may find again.
fn tumbling(clearance: f64) -> (f64, f64) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut body = |x: f64, v: DVec3, spin: DVec3| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::X * x));
        (d.velocity, d.angular_velocity) = (v, spin);
        w.add_body(&d).unwrap()
    };
    let a = body(-0.3, DVec3::new(0.1, 1.0, 0.0), DVec3::new(0.3, 0.2, 4.0));
    let b = body(0.3, DVec3::new(-0.2, -0.5, 0.0), DVec3::new(0.0, 0.2, -3.0));
    let desc = joint_here(&w, JointKind::Hinge { limits: None }, a, b, DVec3::ZERO, DVec3::Z);
    let pin = w.add_joint(a, b, &desc).unwrap();
    let c = cube(&mut w, 0.2, DVec3::new(0.6, 0.3, 0.0));
    let ball = joint_here(&w, JointKind::Ball, b, c, DVec3::new(0.6, 0.0, 0.0), DVec3::Z);
    w.add_joint(b, c, &ball).unwrap();
    assert!(w.set_joint_clearance(pin, Meters::new(clearance)));
    let mass = 0.2_f64.powi(3) * 7850.0;
    let totals = |w: &World| {
        [a, b, c].iter().fold([DVec3::ZERO; 2], |[p, l], &x| {
            let (at, (v, s)) = (w.pose(x).unwrap().position, w.velocity(x).unwrap());
            [p + v * mass, l + at.cross(v * mass) + s * (mass * 0.04 / 6.0)]
        })
    };
    w.step();
    let ([p, l], mut energy) = (totals(&w), w.kinetic_energy().value());
    let mut widest = 0.0_f64;
    for _ in 0..960 {
        w.step();
        let now = w.kinetic_energy().value();
        assert!(now < energy * (1.0 + 1e-5), "{energy} J to {now} J");
        energy = now;
        widest = widest.max(w.worst_loop_gap().unwrap().1.value());
    }
    let [p_now, l_now] = totals(&w);
    assert!((p_now - p).length() < 1e-9 * mass, "{p} to {p_now}");
    ((l_now - l).length() / l.length(), widest)
}

/// Knocking about in flight, a pin 1 mm loose moves no angular momentum, nor does one with no play closing the same loop
/// (two cubes lost 4.3 % of it in 4 s before `flight.rs`), and it never stands 20 µm through its wall.
#[test]
fn a_knocking_pin_moves_no_momentum() {
    let ((tight, _), (loose, widest)) = (tumbling(0.0), tumbling(1e-3));
    assert!(loose < 1e-12 && tight < 1e-12, "{loose} of its angular momentum, {tight} with no play");
    assert!(widest < 2e-5, "the pin stood {widest} m through its wall");
}

/// A swinging hinge worn loose in mid swing goes on swinging: after a second its angle is within 0.03 rad of a tight
/// one's (measured 0.017, as much as the same hinge closing a loop with no play is off), and it keeps its id and its
/// load.
#[test]
fn a_hinge_worn_loose_goes_on_swinging() {
    let mut w = World::default();
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let lump = cube(&mut w, 0.2, DVec3::X);
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, post, lump, DVec3::ZERO, DVec3::Z);
    let hinge = w.add_joint(post, lump, &hinge).unwrap();
    for _ in 0..60 {
        w.step();
    }
    let mut tight = w.clone();
    assert!(w.set_joint_clearance(hinge, Meters::new(5e-4)) && w.is_loop(hinge));
    let angle = |w: &World| match w.joint_motion(hinge) {
        Some(JointMotion::Turning { angle, .. }) => angle.value(),
        other => panic!("{other:?}"),
    };
    let mut apart = 0.0_f64;
    for _ in 0..240 {
        w.step();
        tight.step();
        let off = angle(&w) - angle(&tight);
        apart = apart.max((off - core::f64::consts::TAU * (off / core::f64::consts::TAU).round()).abs());
    }
    assert!(apart < 0.03, "{apart} rad apart");
    assert!(w.worst_loop_gap().unwrap().1.value() < 1e-5 && w.joint_load(hinge).unwrap().force.length() > 10.0);
    // A joint with stops keeps them, and is refused.
    let b = cube(&mut w, 0.1, DVec3::new(5.0, 0.0, 0.0));
    let stops = JointKind::Hinge { limits: Some([kn_units::Radians::new(-1.0), kn_units::Radians::new(1.0)]) };
    let desc = joint_here(&w, stops, post, b, DVec3::new(4.0, 0.0, 0.0), DVec3::Z);
    let stopped = w.add_joint(post, b, &desc).unwrap();
    assert!(!w.set_joint_clearance(stopped, Meters::new(1e-3)) && w.refused() == 1);
}

/// A worn pin or ball rubs: 20 N·m of dry friction holds its lump against a couple of 15 for ten seconds without a creep,
/// and leaves 5 of a couple of 25 to turn it, `I α = 5`.
#[test]
fn a_loose_joint_rubs() {
    for kind in [JointKind::Hinge { limits: None }, JointKind::Ball] {
        for (couple, steps) in [(15.0, 2400), (25.0, 240)] {
            let (mut w, lump, pin, mass) = hung(DVec3::ZERO, kind);
            let torque = NewtonMeters::new(20.0);
            assert!(w.set_joint_friction(pin, JointFriction { torque, ..JointFriction::default() }));
            for _ in 0..steps {
                let at = w.pose(lump).unwrap().position;
                for s in [1.0, -1.0] {
                    w.apply_force(lump, DVec3::Y * (s * couple / 0.2), at + DVec3::X * (s * 0.1));
                }
                w.step();
            }
            let turning = w.velocity(lump).unwrap().1;
            if couple < 20.0 {
                let turned = kn_math::rotation_vector(w.pose(lump).unwrap().rotation).length();
                assert!(turning.length() < 1e-9 && turned < 1e-6, "{kind:?}: crept {turned} rad");
                let read = w.joint_load(pin).unwrap().moment.length();
                assert!((read / couple - 1.0).abs() < 1e-6, "{kind:?}: {read} N·m");
            } else {
                let rate = 5.0 / (mass * 0.04 / 6.0);
                assert!((turning.z / rate - 1.0).abs() < 1e-3, "{kind:?}: {turning} rad/s of {rate}");
            }
        }
    }
}

/// A locked hinge refused its play stays locked; given it, it is let go for it.
#[test]
fn a_locked_hinge_refused_its_play_stays_locked() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let small = Shape::cuboid(DVec3::splat(0.1));
    let post = w.add_body(&BodyDesc::fixed(small, Material::STEEL, Pose::IDENTITY)).unwrap();
    let door = cube(&mut w, 0.2, DVec3::X);
    let rubs = JointFriction { torque: NewtonMeters::new(1.0), force: Newtons::ZERO };
    let desc = joint_here(&w, JointKind::Hinge { limits: None }, post, door, DVec3::X * 0.5, DVec3::Y);
    let hinge = w.add_joint(post, door, &desc.with_friction(rubs)).unwrap();
    w.lock_joint(hinge, Effort::Torque(NewtonMeters::new(1.0))).unwrap();
    assert!(!w.set_joint_clearance(hinge, Meters::new(f64::NAN)) && w.is_locked(hinge));
    assert!(w.set_joint_clearance(hinge, Meters::new(1e-3)) && !w.is_locked(hinge) && w.is_loop(hinge));
}
