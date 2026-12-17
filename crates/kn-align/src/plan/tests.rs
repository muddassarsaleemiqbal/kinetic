//! WLD-01 (`world-roads.md` §7): a clothoid's end against a composite Simpson reference; arcs and straights against
//! their closed forms; continuity through the joins; a point's projection.

use core::f64::consts::PI;

use kn_units::{Meters, Radians, RadiansPerMeter};

use super::*;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

fn k(v: f64) -> RadiansPerMeter {
    RadiansPerMeter::new(v)
}

/// Composite Simpson with `n` (even) intervals.
fn simpson(f: impl Fn(f64) -> f64, a: f64, b: f64, n: u32) -> f64 {
    let h = (b - a) / f64::from(n);
    let mut sum = f(a) + f(b);
    for i in 1..n {
        let x = a + h * f64::from(i);
        sum += if i % 2 == 1 { 4.0 } else { 2.0 } * f(x);
    }
    sum * h / 3.0
}

#[test]
fn a_clothoid_ends_where_simpson_says() {
    // The unit clothoid (A = 1): κ = s over u ∈ [0, 4], so θ = s² / 2 and the end is (∫cos, ∫sin) of that.
    let plan = Plan::new(Pose::default(), &[Piece::Clothoid { length: m(4.0), start: k(0.0), end: k(4.0) }]).unwrap();
    let end = plan.end();
    let x = simpson(|s| libm::cos(s * s / 2.0), 0.0, 4.0, 100_000);
    let z = simpson(|s| libm::sin(s * s / 2.0), 0.0, 4.0, 100_000);
    assert!((end.x.value() - x).abs() <= 1e-9, "{} vs {x}", end.x.value());
    assert!((end.z.value() - z).abs() <= 1e-9, "{} vs {z}", end.z.value());
    assert!((end.heading.value() - 8.0).abs() <= 1e-10);
    // A clothoid split in two ends where the whole one does, from any start.
    let start = Pose { x: m(3.0), z: m(-2.0), heading: Radians::new(0.7) };
    let whole = Plan::new(start, &[Piece::Clothoid { length: m(30.0), start: k(-0.01), end: k(0.02) }]).unwrap();
    let split = Plan::new(
        start,
        &[
            Piece::Clothoid { length: m(13.0), start: k(-0.01), end: k(-0.01 + 0.03 * 13.0 / 30.0) },
            Piece::Clothoid { length: m(17.0), start: k(-0.01 + 0.03 * 13.0 / 30.0), end: k(0.02) },
        ],
    )
    .unwrap();
    let (a, b) = (whole.end(), split.end());
    assert!((a.x - b.x).value().abs() < 1e-12 && (a.z - b.z).value().abs() < 1e-12);
    assert!((a.heading - b.heading).value().abs() < 1e-14);
}

#[test]
fn arcs_and_straights_follow_their_closed_forms() {
    // A quarter circle of 50 m from the origin heading +x ends at (R, R) heading π/2.
    let quarter = Plan::new(Pose::default(), &[Piece::Arc { length: m(25.0 * PI), curvature: k(0.02) }]).unwrap();
    let end = quarter.end();
    assert!((end.x.value() - 50.0).abs() < 1e-12 && (end.z.value() - 50.0).abs() < 1e-12, "{end:?}");
    assert!((end.heading.value() - PI / 2.0).abs() < 1e-15);
    // A whole circle comes back to its start.
    let ring = Plan::new(Pose::default(), &[Piece::Arc { length: m(2.0 * PI * 190.0), curvature: k(1.0 / 190.0) }]);
    let end = ring.unwrap().end();
    assert!(end.x.value().abs() < 1e-11 && end.z.value().abs() < 1e-11, "{end:?}");
    // A straight at 30° goes where its heading points; a near-zero curvature does not lose digits.
    let line =
        Plan::new(Pose { heading: Radians::new(PI / 6.0), ..Pose::default() }, &[Piece::Line { length: m(10.0) }]);
    let end = line.unwrap().end();
    assert!((end.x.value() - 10.0 * libm::cos(PI / 6.0)).abs() < 1e-14 && (end.z.value() - 5.0).abs() < 1e-14);
    let faint = Plan::new(Pose::default(), &[Piece::Arc { length: m(100.0), curvature: k(1e-9) }]).unwrap().end();
    assert!((faint.z.value() - 1e-9 * 100.0 * 100.0 / 2.0).abs() < 1e-18, "{faint:?}");
    // Nothing of no length.
    assert!(Plan::new(Pose::default(), &[Piece::Line { length: m(0.0) }]).is_none());
    assert!(Plan::new(Pose::default(), &[]).is_none());
}

/// A 1:9 turnout's worth: straight, clothoid in, a 190 m arc, clothoid out, straight.
fn curve() -> Plan {
    let r = 1.0 / 190.0;
    Plan::new(
        Pose::default(),
        &[
            Piece::Line { length: m(20.0) },
            Piece::Clothoid { length: m(30.0), start: k(0.0), end: k(r) },
            Piece::Arc { length: m(40.0), curvature: k(r) },
            Piece::Clothoid { length: m(30.0), start: k(r), end: k(0.0) },
            Piece::Line { length: m(20.0) },
        ],
    )
    .unwrap()
}

#[test]
fn heading_and_curvature_run_on_through_the_joins() {
    let plan = curve();
    assert!(plan.curvature_jump() < 1e-15);
    assert!((plan.length().value() - 140.0).abs() < 1e-12);
    // Total turn: half of each clothoid plus the arc, (15 + 40 + 15) / 190.
    assert!((plan.turn().value() - 70.0 / 190.0).abs() < 1e-14);
    for join in plan.stations().skip(1) {
        let before = plan.sample(join - m(1e-9));
        let after = plan.sample(join + m(1e-9));
        let gap = (before.pose.x - after.pose.x).value().hypot((before.pose.z - after.pose.z).value());
        assert!(gap < 3e-9, "{gap} at {join}");
        // Over the 2 nm straddle the heading turns at most κ · 2e-9.
        assert!((before.pose.heading - after.pose.heading).value().abs() < 2e-9 / 190.0 + 1e-14);
    }
}

#[test]
fn a_point_projects_onto_its_foot() {
    let plan = curve();
    for station in [12.0, 37.5, 70.0, 101.0, 130.0] {
        for offset in [-1.435, 0.0, 2.0] {
            let at = plan.sample(m(station));
            let [nx, nz] = at.normal();
            let (x, z) = (at.pose.x + m(offset * nx), at.pose.z + m(offset * nz));
            let p = plan.project(x, z, m(station + 4.0));
            assert!((p.station.value() - station).abs() < 1e-9, "{} vs {station}", p.station.value());
            assert!((p.offset.value() - offset).abs() < 1e-9);
        }
    }
}
