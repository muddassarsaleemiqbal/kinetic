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

/// Over 60 km, class 4 track's profile strays from its line by the root of its spectrum's own area, `k A [−1/Ω − atan(Ω /
/// Ω_c) / Ω_c]` between its longest and shortest waves, and class 2's `10^(1/4)` times as far. It lies true at its ends.
#[test]
fn rough_track_strays_by_its_class() {
    let length = m(60_000.0);
    let strays = |class: u8| {
        let rough = Roughness::class(class, 7);
        let mut squares = 0.0;
        for i in 0..20_000 {
            let lie = |side| rough.lie(side, m(10.0 + 2.999 * f64::from(i)), length).down.value();
            let middle = 0.5 * (lie(Side::Inner) + lie(Side::Outer));
            squares += middle * middle / 20_000.0;
        }
        libm::sqrt(squares)
    };
    let surface = 2.0 * PI / 7.62;
    let up_to = |w: f64| -1.0 / w - libm::atan(w / surface) / surface;
    let area = 0.25 * 0.0339e-4 * libm::sqrt(10.0) * (up_to(2.0 * PI / 3.0) - up_to(2.0 * PI / 120.0));
    let (four, two) = (strays(4), strays(2));
    eprintln!("class 4 strays {:.2} mm against {:.2}, class 2 {:.2}", four * 1e3, libm::sqrt(area) * 1e3, two * 1e3);
    assert!((four / libm::sqrt(area) - 1.0).abs() < 0.05);
    assert!((two / four - libm::pow(10.0, 0.25)).abs() < 1e-3);
    let rough = Roughness::class(1, 7);
    for at in [0.0, 60_000.0] {
        assert_eq!(rough.lie(Side::Inner, m(at), length), Lie::default());
    }
}

/// A clean flange that rubs over two metres of full grease takes half of what passes under it and spreads it round its wheel, so the two
/// films hold together what the rail held, less the hundredth they squeeze out; and a flange as greasy as its rail changes nothing but that.
#[test]
fn a_flange_takes_half_the_grease_it_rolls_over() {
    let mut network = Network::new();
    let edge = network.add(straight((0.0, 0.0), 0.0, 40.0));
    assert!(network.keep_heads(edge));
    let heads = network.heads_mut(edge).unwrap();
    heads.lubricate(Side::Outer, m(5.0), 1.0);
    let mut flange = 0.0;
    for _ in 0..2_000 {
        flange = heads.rub(Side::Outer, m(5.0), m(1e-3), flange);
    }
    let rail = heads.grease(Side::Outer, m(5.0));
    // Both run toward one film: d/ds of their difference is −½ (1/2 + 1/2.9) of it, over 2 m.
    let apart = (-0.5 * (1.0 / 2.0 + 1.0 / 2.9) * 2.0_f64).exp();
    let held = 2.0 * rail + 2.9 * flange;
    println!("rail {rail:.4}, flange {flange:.4}, together {held:.4} of 2");
    assert!((rail - flange - apart).abs() < 0.01, "{rail} {flange} {apart}");
    assert!(held < 2.0 && held > 1.98, "{held}");
    assert_eq!(heads.grease(Side::Inner, m(5.0)), 0.0);
}

/// A 190 m curve leaves its straight by a gauge where `1 − cos θ = G / R`: the nose lies `R θ` = 23.36 m along the curve and
/// `R sin θ` = 23.31 m along the straight. A 41 mm flangeway crosses it there in `c / tan θ` = 0.33 m. The straight breaks its
/// rail on the curve's side and the curve its outer one, and each route's check rail lies beside its other rail.
#[test]
fn a_frog_lies_where_its_routes_stand_a_gauge_apart() {
    let mut net = Network::new();
    let approach = net.add(straight((0.0, 0.0), 0.0, 50.0));
    let normal = net.add(straight((50.0, 0.0), 0.0, 80.0));
    let pose = Pose { x: m(50.0), z: m(0.0), heading: Radians::new(0.0) };
    let lead = Piece::Arc { length: m(30.0), curvature: RadiansPerMeter::new(1.0 / 190.0) };
    let plan = Plan::new(pose, &[lead, Piece::Line { length: m(40.0) }]).unwrap();
    let reverse = net.add(Edge::level(plan, m(0.0), 0.0, m(1.435)).unwrap());
    let at = |edge, end| EdgeEnd { edge, end };
    let switch = net.turnout(at(approach, End::Finish), at(normal, End::Start), at(reverse, End::Start));
    assert!(net.frog(switch, m(0.041)));
    let theta = libm::acos(1.0 - 1.435 / 190.0);
    let throat = 0.041 / libm::tan(theta);
    let want = [(normal, 190.0 * libm::sin(theta), Side::Inner), (reverse, 190.0 * theta, Side::Outer)];
    for ((edge, nose, broken), (gap, check)) in want.into_iter().zip(net.crossings().iter().zip(net.checks())) {
        assert!(
            gap.edge == edge && gap.side == broken && check.edge == edge && check.side != broken,
            "{gap:?} {check:?}"
        );
        assert!((gap.to.value() - nose).abs() < 1e-6 && (gap.from.value() - nose + throat).abs() < 1e-6, "{gap:?}");
        // The wheel sinks 41 mm on a 1:40 tread midway, 1.0 mm, and is bent up by four times that over the gap.
        assert!((gap.sag(gap.middle()).value() - 0.041 / 40.0).abs() < 1e-12 && gap.sag(gap.to).value().abs() < 1e-12);
        assert!((gap.angle() - 0.1 * libm::tan(theta)).abs() < 1e-9);
        assert!(check.from < gap.from && check.to > gap.to);
        assert_eq!(check.gap_at(gap.to), m(0.041));
        assert_eq!(check.gap_at(check.from), m(0.041) + CheckRail::FLARED);
    }
    // Two routes that part too late to stand a gauge apart have no frog.
    let long = net.add(straight((50.0, 0.0), 0.001, 80.0));
    let close = net.turnout(at(approach, End::Finish), at(normal, End::Start), at(long, End::Start));
    assert!(!net.frog(close, m(0.041)) && net.crossings().len() == 2);
}

#[test]
fn a_slewed_track_lies_where_its_sleepers_do_and_a_broken_rail_lets_a_wheel_down() {
    let mut network = Network::new();
    let edge = network.add(straight((0.0, 0.0), 0.0, 60.0));
    assert!(network.lie(edge, Side::Inner, Meters::new(6.0)).is_none());
    let bow = |s: f64| 0.3 * libm::sin(s / 6.0);
    assert!(network.slew(edge, (0..=100).map(|n| Meters::new(bow(0.6 * f64::from(n))))));
    for s in [6.0, 7.7, 30.1, 41.95] {
        let lies = network.lie(edge, Side::Outer, Meters::new(s)).unwrap();
        assert!((lies.aside.value() - bow(s)).abs() < 2e-4 && lies.down == Meters::ZERO, "{s}: {lies:?}");
    }
    let at = (Side::Inner, Meters::new(20.0));
    for gap in [0.03, 0.06] {
        network.part(edge, at, Meters::new(gap), Meters::new(0.46));
    }
    let crossing = network.crossings()[0];
    assert_eq!(network.crossings().len(), 1);
    assert!((crossing.sag(at.1).value() - 0.06 * 0.06 / (8.0 * 0.46)).abs() < 1e-12);
}

/// Two straight tracks at 1 in 9, `α = 6.34°`: each has a common crossing `g cot(α/2) = 12.955 m` either side of the middle and an obtuse one `g tan(α/2) = 0.0397 m`, on opposite rails, each broken for
/// `c / sin α = 0.371 m`. Its check rails are cut there too, and between the end of the first obtuse gap's hold and the second's a wheelset goes unguided. At a right angle all four are
/// 717.5 mm from the middle and as wide as the flangeway.
#[test]
fn a_diamond_lies_where_the_rails_cross() {
    let (g, c) = (0.7175, 0.041);
    for angle in [(1.0_f64 / 9.0).atan(), PI / 2.0] {
        let mut net = Network::new();
        let a = net.add(straight((-50.0, 0.0), 0.0, 100.0));
        let b = net.add(straight((-60.0 * angle.cos(), -60.0 * angle.sin()), angle, 100.0));
        assert!(net.diamond(a, b, m(c)));
        for (edge, middle) in [(a, 50.0), (b, 60.0)] {
            let mut gaps: Vec<_> = net.crossings().iter().filter(|x| x.edge == edge).collect();
            gaps.sort_by(|p, q| p.from.value().total_cmp(&q.from.value()));
            assert_eq!(gaps.len(), 4);
            let (far, near) = (g / (0.5 * angle).tan(), g * (0.5 * angle).tan());
            // The noses: each gap's end that lies on the other track's rail.
            let mut noses = vec![-far, -near, near, far];
            noses.iter_mut().for_each(|x| *x += middle);
            for nose in noses {
                let met = |x: &&&Crossing| [x.from, x.to].iter().any(|e| (e.value() - nose).abs() < 1e-6);
                let gap = gaps.iter().find(met).unwrap_or_else(|| panic!("{nose}: {gaps:?}"));
                assert!(((gap.to - gap.from).value() - c / angle.sin()).abs() < 1e-6, "{gap:?}");
            }
            for side in [Side::Inner, Side::Outer] {
                assert_eq!(gaps.iter().filter(|x| x.side == side).count(), 2);
            }
            // Beside the first rail that is broken for the last time there is a check rail at the common crossing's nose.
            let last = gaps.last().unwrap();
            let held = net.checks_at(edge, last.to).any(|k| k.side != last.side && k.gap_at(last.to) == m(c));
            assert!(held, "{:?}", net.checks());
        }
    }
    // A curved track over a straight one: every nose still lies on both rails.
    let mut net = Network::new();
    let turned = 0.3_f64;
    let pose = Pose { x: m(-300.0 * turned.sin()), z: m(300.0 * (1.0 - turned.cos())), heading: Radians::new(-turned) };
    let arc = Piece::Arc { length: m(200.0), curvature: RadiansPerMeter::new(1.0 / 300.0) };
    let a = net.add(Edge::level(Plan::new(pose, &[arc]).unwrap(), m(0.0), 0.0, m(1.435)).unwrap());
    let b = net.add(straight((0.0, -90.0), PI / 2.0, 180.0));
    assert!(net.diamond(a, b, m(c)) && net.crossings().len() == 8);
    // Side by side they never cross.
    let mut net = Network::new();
    let (a, b) = (net.add(straight((0.0, 0.0), 0.0, 100.0)), net.add(straight((0.0, 4.0), 0.0, 100.0)));
    assert!(!net.diamond(a, b, m(c)) && net.crossings().is_empty());
}
