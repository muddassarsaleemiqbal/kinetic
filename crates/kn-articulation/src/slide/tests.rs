//! A bushing's springs are internal to its tree: a free tree's links' forces sum to no force (Newton's third law).

use kn_math::DVec3;

use crate::sparse::tests::bushed;

/// The net force on the whole tree, `Σ (Iᵢ aᵢ + vᵢ ×* Iᵢ vᵢ)` over its links (each link's own, at its reference point;
/// a force's linear part is the same about every point).
fn net_force(t: &crate::Tree) -> DVec3 {
    t.links
        .iter()
        .map(|l| {
            let inertia = l.central_inertia(l.pose.rotation);
            (inertia.mul_motion(l.dyn_.a) + l.v.cross_force(inertia.mul_motion(l.v))).lin
        })
        .sum()
}

/// With no gravity, the bushed tree (its bushing deflected 37 mm and turned 0.3 rad, its slide moving) accelerates
/// so that its links' forces sum to none, its springs bare and with their step's armature.
#[test]
fn a_bushings_springs_move_no_momentum_into_its_tree() {
    for steps in [(0.0, 0.0), (1.0 / 240.0, 1.0 / 240.0)] {
        let mut t = bushed();
        assert!(t.articulated_body_with(&[], DVec3::ZERO, steps, Some(0.0)));
        let scale: f64 = t.links.iter().map(|l| l.mass * l.dyn_.a.lin.length()).sum();
        let net = net_force(&t);
        assert!(net.length() <= 1e-12 * scale, "steps {steps:?}: net force {net} against {scale:.3e}");
    }
}
