//! A wagon pushed sideways across a crossing's gap, with and without its check rail (`rail.md` §6.2; issue #128).

use kn_align::{Piece, Plan, Pose as Place};
use kn_rail::creep::Railhead;
use kn_rail_network::{CheckRail, Crossing, Edge, Network, Side};
use kn_units::{Meters, Radians};

use super::climb::table;
use super::wagon::{BODY, SET, START, placed};
use crate::rail_rows::crossing::flange_shift;

/// 3 m/s.
const SPEED: f64 = 3.0;
/// The check rail's flangeway (EN 13232-3 gives 41 mm for standard gauge).
const FLANGEWAY: f64 = 0.041;

/// The wagon at `START` on straight track, pushed towards the inner rail by a sixth of its weight (as a strong side
/// wind would), over a crossing whose inner rail breaks for 4 m ahead of it, with a check rail on the outer rail if
/// `checked`, its wheelsets' back-to-back distance `back_to_back`. Returns whether any wheel picked the nose and the
/// most either wheelset shifted towards the inner rail.
fn across(checked: bool, back_to_back: f64) -> (bool, f64) {
    let mut network = Network::new();
    let origin = Place { x: Meters::new(0.0), z: Meters::new(0.0), heading: Radians::new(0.0) };
    let plan = Plan::new(origin, &[Piece::Line { length: Meters::new(2_000.0) }]).unwrap();
    let edge = network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap());
    let at = |s: f64| Meters::new(START + s);
    network.crossing(Crossing { edge, from: at(8.0), to: at(12.0), side: Side::Inner, dip: Meters::new(0.0) });
    if checked {
        let gap = Meters::new(FLANGEWAY);
        network.check_rail(CheckRail {
            edge,
            from: at(-10.0),
            to: at(30.0),
            side: Side::Outer,
            gap,
            flare: Meters::new(0.0),
            square: [false; 2],
        });
    }
    let mut w = placed(table(), (network, edge), (0.0, 0.0), SPEED, Railhead::Dry);
    for s in &mut w.sets {
        s.set_back_to_back(Meters::new(back_to_back));
    }
    let push = (BODY + 2.0 * SET) * 9.806_65 / 6.0;
    let mut most = 0.0_f64;
    // A wheel that has picked the nose has left its rails, and drops between the sleepers.
    while w.along() < START + 17.0 && !w.sets.iter().any(|s| s.picked_nose()) {
        let centre = w.world.pose(w.body).unwrap().position;
        w.world.apply_force(w.body, w.lateral * push, centre);
        w.step();
        for s in &w.sets {
            let f = w.network.edge(s.cursor().edge).unwrap().frame(s.cursor().station);
            let point = kn_math::DVec3::from(f.position.map(Meters::value));
            most = most.max((w.world.pose(s.axle().body).unwrap().position - point).dot(w.lateral));
        }
    }
    (w.sets.iter().any(|s| s.picked_nose()), most)
}

/// Pushed towards the broken rail, the wagon's wheelsets are held by the check rail at `c − (G − B_b) / 2` = 41 −
/// 37.5 = 3.5 mm (to within a millimetre of the rows' give) and no wheel picks the nose. With no check rail the flange
/// (7.7 mm out on this profile), held by nothing across the gap, passes the nose's gauge line and the wagon leaves the
/// rails. With the check rail but wheelsets 12 mm wide back to back (1,372 mm, out of gauge), the check rail lets
/// them shift 9.5 mm, past the nose's line less 6 mm.
#[test]
fn a_check_rail_keeps_a_wheel_off_the_crossing_nose() {
    let leap = flange_shift(&table(), 1.0);
    assert!(leap > 0.0035 + 0.001 && leap < 0.0095 + 0.006, "the profile's flange is {leap} m out");
    let (picked, most) = across(true, 1.360);
    assert!(!picked && most < 0.0035 + 1e-3, "checked: picked {picked}, shifted {most} m");
    let (picked, most) = across(false, 1.360);
    assert!(picked, "unchecked: shifted {most} m, the flange at {leap} m");
    let (picked, most) = across(true, 1.372);
    assert!(picked, "wide: shifted {most} m");
}
