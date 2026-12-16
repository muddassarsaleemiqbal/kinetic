use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::tests::body;
use crate::{JointDesc, Kind, Model, Settings, Solver};

/// A cart standing on flat ground: a 100 kg chassis hinged at either end to a 20 kg wheel block about the axle (z),
/// each block's underside on the ground, laid as a scene lays a vehicle: touching, unloaded. Bodies 1 and 2 are the
/// wheels, 3 the chassis.
fn cart() -> Solver {
    let mut m = Model::default();
    let mut ground = body(0.0, DVec3::new(0.0, -0.5, 0.0), true);
    ground.shape = Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) };
    ground.collides = true;
    m.bodies.push(ground);
    for x in [-0.4, 0.4] {
        let mut wheel = body(20.0, DVec3::new(x, 0.1, 0.0), false);
        wheel.shape = Shape::Box { half_extents: DVec3::splat(0.1) };
        wheel.inertia = DVec3::splat(20.0 * 0.04 / 6.0);
        wheel.collides = true;
        wheel.group = 1;
        m.bodies.push(wheel);
    }
    let mut chassis = body(100.0, DVec3::new(0.0, 0.3, 0.0), false);
    chassis.shape = Shape::Box { half_extents: DVec3::new(0.5, 0.05, 0.2) };
    chassis.inertia = DVec3::new(1.0, 8.4, 8.4);
    chassis.group = 1;
    m.bodies.push(chassis);
    let axle = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    for (wheel, x) in [(1, -0.4), (2, 0.4)] {
        m.joints.push(JointDesc {
            parent: 3,
            child: wheel,
            kind: Kind::Hinge,
            anchor_parent: DVec3::new(x, -0.2, 0.0),
            frame_parent: axle,
            anchor_child: DVec3::ZERO,
            frame_child: axle,
            stiffness: 0.0,
            damping: 0.0,
            friction: 0.0,
            limits: None,
            start: 0.0,
        });
    }
    let mut s = Solver::new(&m, Settings { sleep: false, ..Settings::default() });
    s.set_track_reactions(true);
    s
}

/// One step's vertical reactions: the ground's on the wheels and the axles' on the chassis (N).
fn reactions(s: &Solver) -> (f64, f64) {
    let index = s.reaction_index();
    let mut touches = Vec::new();
    let mut ground = 0.0;
    for wheel in [1, 2] {
        s.indexed_touches(&index, wheel, &mut touches);
        ground += touches.iter().map(|t| t.force.y).sum::<f64>();
    }
    let mut loads = Vec::new();
    s.indexed_loads(&index, 3, &mut loads);
    (ground, loads.iter().map(|l| l.force.y).sum())
}

/// Spawn at rest (`damage-wear-structure.md` §7.2 (3), #59): a cart laid touching the ground is settled before its
/// first step, so that step already reads the static reactions (statics, by hand: the ground carries the whole cart,
/// 140 kg × g, and the axles the chassis, 100 kg × g), stands still, and starts at time zero. Laid and stepped, it
/// sinks into its compliant contacts and rows over its first steps, its loads climbing from far below its weight:
/// a drop.
#[test]
fn a_cart_settled_before_its_first_step_starts_at_rest() {
    let mut s = cart();
    let g = s.gravity().length();
    s.settle(Solver::SETTLE_STEPS, Solver::STILL);
    assert!(s.time() == 0.0, "{}", s.time());
    s.step();
    let (ground, axles) = reactions(&s);
    assert!((ground / (140.0 * g) - 1.0).abs() < 0.005, "ground {ground} N against {}", 140.0 * g);
    assert!((axles / (100.0 * g) - 1.0).abs() < 0.005, "axles {axles} N against {}", 100.0 * g);
    for b in 1..4 {
        let (v, w) = s.body_velocity(b);
        assert!(v.length() < 1e-3 && w.length() < 1e-3, "body {b}: {v} m/s, {w} rad/s");
    }

    let mut dropped = cart();
    dropped.step();
    let (ground, _) = reactions(&dropped);
    assert!(ground < 0.9 * 140.0 * g, "dropped: ground {ground} N on its first step");
}
