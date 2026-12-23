//! A tractor's drive shaft to its implement (`machines-drivetrain.md` §5.3): bent, telescoped, bottomed out and pulled
//! apart between two bodies, against the joints' own geometry and hand calculation.

use kn_drivetrain::Shaft;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape};
use kn_units::{Meters, NewtonMeters, Radians};

use super::rig::Rig;
use crate::{PtoEnd, PtoShaft, PtoShaftSpec, PtoState};

/// Where the stub's joint stands: well clear of the rig's own shafts.
const STUB: DVec3 = DVec3::new(0.0, 0.0, 10.0);

/// A category 4 shaft: 0.9 to 1.3 m joint to joint, 45 mm profile, 0.1 greased, twisted off at 2.7 kN·m.
fn spec() -> PtoShaftSpec {
    PtoShaftSpec {
        closed: Meters::new(0.9),
        open: Meters::new(1.3),
        profile: Meters::new(0.045),
        friction: 0.1,
        strength: NewtonMeters::new(2700.0),
        most: Radians::new(75.0_f64.to_radians()),
        rating: kn_wear::JointRating::farm(),
    }
}

struct Bench {
    rig: Rig,
    shaft: PtoShaft,
    /// The stub's shaft and the input's.
    ends: [Shaft; 2],
    implement: BodyId,
    /// The rail the implement slides on along the drive.
    rail: JointId,
}

/// The implement's joint at `offset` from the stub's, its input's axis along `axis`; the stub's shaft turning at `rate`
/// and the implement 500 kg free along x.
fn bench(offset: DVec3, axis: DVec3, rate: f64) -> Bench {
    let mut rig = Rig::new();
    let shafts = [rig.shaft(2.0, rate), rig.shaft(0.02, rate), rig.shaft(0.5, rate)];
    let shape = Shape::cuboid(DVec3::splat(0.4));
    let tractor = Pose::at(STUB - DVec3::X * 0.5);
    let tractor_body = rig.world.add_body(&BodyDesc::fixed(shape, Material::STEEL, tractor)).unwrap();
    let place = Pose::at(STUB + offset + DVec3::X * 0.5);
    let implement = rig.world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, place)).unwrap();
    let mut slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    slider.anchor_parent = place.position - tractor.position;
    let rail = rig.world.add_joint(tractor_body, implement, &slider).unwrap();
    let ends = [
        PtoEnd { body: tractor_body, at: DVec3::X * 0.5, axis: DVec3::X },
        PtoEnd { body: implement, at: DVec3::X * -0.5, axis },
    ];
    let shaft = PtoShaft::new(&mut rig.world, &mut rig.line, shafts, ends, spec()).unwrap();
    rig.link();
    Bench { rig, shaft, ends: [shafts[0], shafts[2]], implement, rail }
}

impl Bench {
    fn step(&mut self) {
        self.shaft.before(&mut self.rig.world, &mut self.rig.line);
        self.rig.step();
        self.shaft.after(&self.rig.world, &mut self.rig.line);
    }

    fn rates(&self) -> [f64; 2] {
        self.ends.map(|s| self.rig.rate(s))
    }

    /// The implement's speed along the drive, m/s.
    fn sliding(&self) -> f64 {
        self.rig.world.velocity(self.implement).unwrap().0.x
    }

    /// Pushes the implement along x with `force`, N.
    fn push(&mut self, force: f64) {
        let drive = kn_physics::Drive::Force {
            force: kn_units::Newtons::new(force),
            damping: kn_units::NewtonSecondsPerMeter::new(0.0),
        };
        self.rig.world.set_joint_drive(self.rail, drive);
    }
}

/// The angle a double cardan's output has turned, by its pins alone: each cross's two pins stand square to each other,
/// one across each shaft it joins, and the tube's two yokes lie in one plane.
fn pins(turned: f64, along: DVec3, axis: DVec3, last: f64) -> f64 {
    // At rest the stub's pin lies in the plane the first joint is bent in.
    let bend = DVec3::X.cross(along).normalize();
    let pin = DQuat::from_axis_angle(DVec3::X, turned) * bend;
    let tube = along.cross(pin).normalize();
    let out = axis.cross(tube).normalize();
    let zero = axis.any_orthonormal_vector();
    let angle = libm::atan2(axis.dot(zero.cross(out)), zero.dot(out));
    // A pin's line comes round every half turn: the one nearest to where it last was.
    angle + core::f64::consts::PI * ((last - angle) / core::f64::consts::PI).round()
}

/// The implement 0.4 m lower than the stub over 1 m, its input level: both joints are bent alike and the input turns as
/// the stub does. Its input then tipped 25° up and 15° aside, bent out of one plane, it runs uneven twice a turn, as the
/// pins of its crosses put it, to 2 mrad through five turns (the driveline takes each joint's ratio at the step's middle).
#[test]
fn a_shaft_bent_alike_at_both_ends_turns_evenly_and_bent_unlike_does_not() {
    let level = bench(DVec3::new(1.0, -0.4, 0.0), DVec3::X, 0.0);
    let tipped = DVec3::new(1.0, 0.466, 0.268).normalize();
    for (mut b, axis, uneven) in
        [(level, DVec3::X, false), (bench(DVec3::new(1.0, -0.4, 0.0), tipped, 0.0), tipped, true)]
    {
        b.rig.line.apply(b.ends[0], 400.0, 100.0);
        let along = DVec3::new(1.0, -0.4, 0.0).normalize();
        let start = pins(0.0, along, axis, 0.0);
        let (mut want, mut worst, mut most) = (start, 0.0_f64, 0.0_f64);
        while b.rig.angle(b.ends[0]) < 10.0 * core::f64::consts::PI {
            b.step();
            let turned = b.rig.angle(b.ends[0]);
            want = pins(turned, along, axis, start + b.rig.angle(b.ends[1]));
            worst = worst.max((b.rig.angle(b.ends[1]) - (want - start)).abs());
            most = most.max((b.rig.angle(b.ends[1]) - turned).abs());
        }
        let [a1, a2] = b.shaft.angles().map(|a| a.value().to_degrees());
        eprintln!(
            "bent {a1:.1}° and {a2:.1}°: off its pins by {worst:.2e} rad, off the stub by {most:.4} rad, at {want:.1}"
        );
        assert!(worst < 2e-3, "{worst} rad off its pins");
        assert!(if uneven { most > 0.05 } else { most < 1e-6 }, "{most} rad off the stub");
    }
}

/// Pushed together with 5 kN by its hitch the shaft bottoms out at 0.9 m and is a strut: it holds the implement there
/// with those 5 kN, through the bearings at both its ends.
#[test]
fn a_shaft_too_long_for_its_hitch_bottoms_out_and_pushes() {
    let mut b = bench(DVec3::X, DVec3::X, 0.0);
    b.push(-5000.0);
    for _ in 0..480 {
        b.step();
    }
    let (length, thrust) = (b.shaft.length().value(), b.shaft.thrust().value());
    eprintln!("{length:.6} m, {thrust:.1} N");
    assert!((length - 0.9).abs() < 1e-4 && (thrust / 5000.0 - 1.0).abs() < 1e-3);
    assert_eq!(b.shaft.state(), PtoState::Whole);
}

/// Carrying 900 N·m its tubes hold against sliding with `2 μ T / d` = 4 kN: pulled with 3.5 kN the implement stands, and
/// with 5 kN it is drawn along by the other 1 kN. Let go of the torque they slide on 3.5 kN freely.
#[test]
fn a_shaft_under_torque_holds_against_telescoping() {
    let mut b = bench(DVec3::X, DVec3::X, 50.0);
    let load = |b: &mut Bench, torque: f64| {
        // The stub held at 50 rad/s and the input loaded with `torque`.
        b.rig.line.apply(b.ends[0], 5e5, 1e4);
        b.rig.line.apply(b.ends[1], -torque, 0.0);
    };
    let mass = MassProperties::of(&Shape::cuboid(DVec3::splat(0.4)), &Material::STEEL).mass.value();
    load(&mut b, 900.0);
    for _ in 0..48 {
        b.step();
    }
    b.push(3500.0);
    for _ in 0..48 {
        b.step();
    }
    assert!((b.shaft.torque().value() - 900.0).abs() < 1.0, "{} N·m", b.shaft.torque().value());
    assert!(b.sliding().abs() < 1e-6, "it slides at {} m/s under 3.5 kN", b.sliding());
    b.push(5000.0);
    for _ in 0..48 {
        b.step();
    }
    let want = 1000.0 / mass * 0.2;
    eprintln!("drawn at {:.5} m/s, by hand {want:.5}", b.sliding());
    assert!((b.sliding() / want - 1.0).abs() < 0.01, "{} m/s against {want}", b.sliding());
    load(&mut b, 0.0);
    b.step();
    b.push(3500.0);
    let from = b.sliding();
    for _ in 0..24 {
        b.step();
    }
    let gained = (b.sliding() - from) / (3500.0 / mass * 0.1);
    assert!((gained - 1.0).abs() < 0.05, "unloaded it gains {gained} of what it is pulled with");
}

/// Drawn past 1.3 m its tubes part: the implement runs down alone and takes no torque, and it is driven again once it is
/// backed up and the shaft put on. Loaded past 2.7 kN·m a tube twists off, and no putting on mends that.
#[test]
fn a_shaft_drawn_too_far_parts_and_one_overloaded_breaks() {
    let mut b = bench(DVec3::X, DVec3::X, 50.0);
    b.rig.line.apply(b.ends[0], 5e5, 1e4);
    b.rig.line.apply(b.ends[1], 0.0, 0.2);
    b.push(4000.0);
    while b.shaft.state() == PtoState::Whole {
        b.step();
    }
    assert!((b.shaft.length().value() - 1.3).abs() < 0.02 && b.shaft.state() == PtoState::Apart);
    assert!(!b.shaft.put_on(), "it does not reach");
    b.push(-4000.0);
    while b.shaft.length().value() > 1.2 {
        b.step();
        assert_eq!(b.shaft.torque().value(), 0.0);
    }
    let [stub, input] = b.rates();
    eprintln!("apart: the stub at {stub:.2} rad/s, the input at {input:.2}");
    assert!((stub - 50.0).abs() < 0.01 && input < 47.0);
    assert!(b.shaft.put_on());
    b.rig.line.apply(b.ends[1], -3500.0, 0.0);
    for _ in 0..24 {
        b.step();
    }
    assert_eq!(b.shaft.state(), PtoState::Broken);
    assert!(!b.shaft.put_on());
}
