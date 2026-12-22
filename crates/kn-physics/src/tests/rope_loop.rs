//! A rope from a link of a closed loop that a drive turns: the loop's projection moves the rope's end every substep
//! after the rope's equation has put it there (#97; `spikes/soil/RESULTS.md`, defect 2).

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use super::joint_here;
use crate::{
    Anchor, BodyDesc, BodyId, Drive, Grip, JointKind, Material, Pose, RopeDesc, Sense, Settings, Shape, Sheave, World,
};

/// A steel bar from `a` to `b`, lifted to height `z`.
fn bar(w: &mut World, (a, b): (DVec3, DVec3), z: f64) -> BodyId {
    let d = b - a;
    let mut at = (a + b) * 0.5;
    at.z = z;
    let pose = Pose::new(at, DQuat::from_rotation_arc(DVec3::X, d.normalize()));
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(d.length(), 0.03, 0.03)), Material::STEEL, pose);
    w.add_body(&desc).unwrap()
}

/// A parallelogram four-bar (a 0.5 m crank and rocker 1 m apart, a 1 m coupler) driven at its crank: its world, its
/// coupler and the pin at its crank's end.
fn four_bar() -> (World, BodyId, DVec3) {
    let mut w = World::new(Settings::default());
    let ground = Pose::at(DVec3::new(0.5, -1.0, 0.0));
    let ground = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, ground)).unwrap();
    let tip = DVec3::new(0.6_f64.cos(), 0.6_f64.sin(), 0.0) * 0.5;
    let far = DVec3::X;
    let crank = bar(&mut w, (DVec3::ZERO, tip), 0.0);
    let coupler = bar(&mut w, (tip, far + tip), 0.1);
    let rocker = bar(&mut w, (far, far + tip), 0.0);
    let hinge = JointKind::Hinge { limits: None };
    let bars = [ground, crank, coupler, rocker];
    let hinges =
        [(ground, crank, DVec3::ZERO), (crank, coupler, tip), (coupler, rocker, far + tip), (ground, rocker, far)];
    let mut drive = None;
    for (a, b, at) in hinges {
        let j = w.add_joint(a, b, &joint_here(&w, hinge, a, b, at, DVec3::Z)).unwrap();
        drive = drive.or(Some(j));
    }
    for (i, &a) in bars.iter().enumerate() {
        for &b in bars.iter().skip(i + 1) {
            w.ignore_contacts(a, b);
        }
    }
    let torque = Drive::Torque { torque: NewtonMeters::new(2e6), damping: NewtonMeterSecondsPerRadian::new(1e6) };
    w.set_joint_drive(drive.unwrap(), torque);
    (w, coupler, tip)
}

/// The four-bar's coupler held by a rope of 40 mm and `ea` (N) with no damper from a fixed point 3.5 m above it. Over
/// steps 240 to 720, while the rope is taut, the largest share by which the rope's tension `T` differs from `k u`,
/// `k = EA / L₀` and `u` its stretch at the positions the bodies reached (the coupler's centre, where the rope is tied,
/// to the fixed point).
fn worst_share(ea: f64) -> f64 {
    let (mut w, coupler, tip) = four_bar();
    let far = DVec3::X;
    let top = tip + far * 0.5 + DVec3::new(0.0, 3.5, 0.1);
    let anchor =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(top))).unwrap();
    let rope = RopeDesc {
        start: (anchor, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![],
        end: (coupler, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: kn_units::KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(ea),
        retardation: Seconds::new(0.0),
        tension: Newtons::new(0.0),
    };
    let id = w.add_rope(&rope).unwrap();
    let mut worst: f64 = 0.0;
    for n in 0..720 {
        w.step();
        let t = w.rope_tension(id, 0).unwrap().value();
        let free = w.rope_free_length(id, 0).unwrap().value();
        let u = (w.pose(coupler).unwrap().position - top).length() - free;
        if n >= 240 && t > 1e3 {
            worst = worst.max((t - ea / free * u).abs() / t);
        }
    }
    worst
}

/// A stiff rope (20 MN, a wire rope of about 25 mm) on a driven four-bar's coupler carries its stretch's force at the
/// positions reached within 0.05 %: before #97 it read its spring where its equation had put the coupler, short of
/// where the loop's projection moved it, and carried 0.4 to 0.9 % less. A soft one (20 kN) moves the loop too little
/// to show it either way and holds it too.
#[test]
fn a_rope_on_a_driven_loop_carries_its_stretch() {
    for ea in [2e4, 2e7] {
        let worst = worst_share(ea);
        assert!(worst < 5e-4, "EA {ea:e} N: T differs from k u by up to {:.3} %", worst * 100.0);
    }
}

/// A rope from the coupler over a bar it slides on, 3.5 m above, to a 200 kg weight: the weight goes as the coupler does,
/// to the rope's stretch, 2 mm. Both its spans' pulls were set where the projection had moved the coupler, which left
/// nothing to slide: the weight's span kept its length and the coupler hauled on a rope that did not run.
#[test]
fn a_rope_from_a_driven_loop_runs_over_a_bar() {
    let (mut w, coupler, tip) = four_bar();
    let mid = tip + DVec3::X * 0.5 + DVec3::Z * 0.1;
    let radius = 0.12;
    let at = mid + DVec3::new(radius, 3.5, 0.0);
    let bar = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap();
    let side = (200.0 / Material::STEEL.density.value()).cbrt();
    let hangs = Pose::at(at + DVec3::new(radius, -2.0, 0.0));
    let weight = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, hangs)).unwrap();
    let rim = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(radius),
        sense: Sense::Negative,
        grip: Grip::Slides { friction: 0.02 },
        turns: 0,
    };
    let rope = RopeDesc {
        start: (coupler, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![(bar, rim)],
        end: (weight, DVec3::ZERO),
        diameter: Meters::new(0.02),
        mass: kn_units::KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(1e7),
        retardation: Seconds::new(0.01),
        tension: Newtons::new(200.0 * 9.81),
    };
    let id = w.add_rope(&rope).unwrap();
    let long = |w: &World| (0..2).map(|k| w.rope_span_length(id, k).unwrap().value()).sum::<f64>();
    let (whole, free) = (long(&w), w.rope_free_length(id, 1).unwrap().value());
    let (mut worst, mut ran) = (0.0_f64, 0.0_f64);
    for _ in 0..720 {
        w.step();
        worst = worst.max((long(&w) - whole).abs());
        ran = ran.max((w.rope_free_length(id, 1).unwrap().value() - free).abs());
    }
    println!("ran {ran:.3} m over the bar, its length off by {worst:.4} m");
    assert!(ran > 0.2 && worst < 0.05);
}
