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
