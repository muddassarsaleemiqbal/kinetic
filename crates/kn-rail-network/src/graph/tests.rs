//! The track's frame by hand, and the network's check of its joints.

use core::f64::consts::PI;

use kn_align::{Piece, Plan, Pose, Ramp};
use kn_units::{Meters, Radians, RadiansPerMeter};

use super::*;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

pub(crate) fn straight(from: (f64, f64), heading: f64, length: f64) -> Edge {
    let pose = Pose { x: m(from.0), z: m(from.1), heading: Radians::new(heading) };
    Edge::level(Plan::new(pose, &[Piece::Line { length: m(length) }]).unwrap(), m(0.0), 0.0, m(1.435)).unwrap()
}

/// A 1:9 turnout's diverging leg: a 190 m arc from `from` heading +x, 30 m long.
pub(crate) fn diverging(from: (f64, f64)) -> Edge {
    let pose = Pose { x: m(from.0), z: m(from.1), heading: Radians::new(0.0) };
    let arc = Piece::Arc { length: m(30.0), curvature: RadiansPerMeter::new(1.0 / 190.0) };
    Edge::level(Plan::new(pose, &[arc]).unwrap(), m(0.0), 0.0, m(1.435)).unwrap()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b.iter()).map(|(p, q)| p * q).sum()
}

#[test]
fn the_frame_climbs_with_the_grade_and_rolls_with_the_cant() {
    // Level and straight along +x: the world's own axes.
    let f = straight((0.0, 0.0), 0.0, 10.0).frame(m(4.0));
    assert_eq!(f.tangent, [1.0, 0.0, 0.0]);
    assert_eq!(f.up, [0.0, 1.0, 0.0]);
    assert_eq!(f.lateral, [0.0, 0.0, 1.0]);
    // On a 1 % grade with 150 mm of cant over 1.5 m (asin 0.1) on a 300 m curve: an orthonormal frame whose up has
    // lost cos φ / √(1 + g²) of its height and leans sin φ towards the curve's centre.
    let pose = Pose::default();
    let plan = Plan::new(pose, &[Piece::Arc { length: m(100.0), curvature: RadiansPerMeter::new(1.0 / 300.0) }]);
    let mut edge = Edge::level(plan.unwrap(), m(20.0), 0.01, m(1.435)).unwrap();
    let phi = libm::asin(0.1);
    edge.cant = Ramp::constant(Radians::new(phi));
    let f = edge.frame(m(50.0));
    for (a, b, want) in [
        (f.tangent, f.tangent, 1.0),
        (f.up, f.up, 1.0),
        (f.lateral, f.lateral, 1.0),
        (f.tangent, f.up, 0.0),
        (f.tangent, f.lateral, 0.0),
        (f.up, f.lateral, 0.0),
    ] {
        assert!((dot(a, b) - want).abs() < 1e-14);
    }
    let [_, up_y, _] = f.up;
    assert!((up_y - libm::cos(phi) / libm::sqrt(1.0 + 1e-4)).abs() < 1e-14);
    // The centre is towards the plan normal at heading 50/300.
    let theta = 50.0 / 300.0;
    let towards = dot(f.up, [-libm::sin(theta), 0.0, libm::cos(theta)]);
    assert!((towards - libm::sin(phi)).abs() < 1e-14);
    assert!((f.position[1].value() - 20.5).abs() < 1e-12);
    assert!((f.curvature.value() - 1.0 / 300.0).abs() < 1e-15);
}

#[test]
fn the_check_finds_open_ends_gaps_and_kinks() {
    let mut net = Network::new();
    let approach = net.add(straight((0.0, 0.0), 0.0, 50.0));
    let normal = net.add(straight((50.0, 0.0), 0.0, 30.0));
    let reverse = net.add(diverging((50.0, 0.0)));
    let start = |edge| EdgeEnd { edge, end: End::Start };
    let finish = |edge| EdgeEnd { edge, end: End::Finish };
    net.turnout(finish(approach), start(normal), start(reverse));
    net.buffer(start(approach));
    net.buffer(finish(normal));
    assert_eq!(net.check(m(1e-9), 1e-9), vec![Fault::Open(finish(reverse))]);
    net.buffer(finish(reverse));
    assert!(net.check(m(1e-9), 1e-9).is_empty());
    // A straight 1 mm short leaves a gap; one laid 1° off leaves a kink.
    let short = net.add(straight((80.001, 0.0), 0.0, 10.0));
    let skew = net.add(straight((90.001, 0.0), PI / 180.0, 10.0));
    net.join(finish(normal), start(short));
    net.join(finish(short), start(skew));
    net.buffer(finish(skew));
    let faults = net.check(m(1e-6), 1e-6);
    assert!(faults.iter().any(|f| matches!(f, Fault::Gap(_, _, d) if (d.value() - 0.001).abs() < 1e-9)));
    assert!(faults.iter().any(|f| matches!(f, Fault::Kink(_, _, k) if (k - PI / 180.0).abs() < 1e-12)));
}
