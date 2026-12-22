//! A rope's own weight against a hand calculation.

use kn_math::DVec3;

use crate::tests::body;
use crate::{Model, RopeDesc, RopeNode, RopePlace, Settings, Solver};

/// A 100 kg body on 2 m of rope weighing 20 kg/m (40 kg) settles with the rope stretched by its mean tension,
/// `(m + w L / 2) g L / (E A)`: the tension grows from the body's weight at the bottom by the rope's weight to the top
/// (Irvine, *Cable Structures*, 1981, chapter 2), and a rope's stretch is its tension's integral over `E A`. Without
/// the rope's weight it stretches a sixth less. Tolerance 1 %.
#[test]
fn a_heavy_rope_stretches_by_its_mean_tension() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    m.bodies.push(body(100.0, DVec3::new(0.0, -2.0, 0.0), false));
    m.ropes.push(RopeDesc {
        spool: None,
        nodes: vec![
            RopeNode { body: 0, place: RopePlace::Point(DVec3::ZERO), off: false },
            RopeNode { body: 1, place: RopePlace::Point(DVec3::ZERO), off: false },
        ],
        free: vec![2.0],
        ends: vec![(DVec3::ZERO, DVec3::new(0.0, -2.0, 0.0))],
        stiffness: 1e6,
        retardation: 0.05,
        mass: 20.0,
    });
    let mut s = Solver::new(&m, Settings::default());
    for _ in 0..720 {
        s.step();
    }
    let stretch = -s.body_pose(1).0.y - 2.0;
    let ideal = (100.0 + 20.0) * 9.806_65 * 2.0 / 1e6;
    assert!((stretch / ideal - 1.0).abs() < 0.01, "stretched {stretch} m, expected {ideal} m");
}

/// A rope from a point up to a fixed wheel of 0.5 m, over its top and down to another: its line goes over the wheel, not
/// through it, and is as long as the two spans and the half turn.
#[test]
fn a_ropes_line_goes_over_its_wheel() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let at = |x: f64, y: f64| DVec3::new(x, y, 0.0);
    let node = |place| RopeNode { body: 0, place, off: false };
    let rim = RopePlace::Rim { centre: DVec3::ZERO, axis: DVec3::Z, radius: 0.5, slip_friction: None, sense: -1.0 };
    m.ropes.push(RopeDesc {
        spool: None,
        nodes: vec![node(RopePlace::Point(at(-0.5, -3.0))), node(rim), node(RopePlace::Point(at(0.5, -3.0)))],
        free: vec![3.0, 3.0],
        ends: vec![(at(-0.5, -3.0), at(-0.5, 0.0)), (at(0.5, 0.0), at(0.5, -3.0))],
        stiffness: 1e6,
        retardation: 0.05,
        mass: 0.0,
    });
    let line = Solver::new(&m, Settings::default()).rope_curves().remove(0);
    let long: f64 = line.array_windows().map(|[a, b]| (b - a).length()).sum();
    assert!((long - (6.0 + 0.5 * core::f64::consts::PI)).abs() < 0.01, "{long}: {line:?}");
    assert!(line.iter().all(|p| p.length() > 0.499) && line.iter().any(|p| p.y > 0.49), "{line:?}");
}
